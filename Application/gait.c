#include "gait.h"

#include <math.h>
#include <stddef.h>

#include "usart.h"

static Gait_Config_t gait_config;
static uint32_t gait_start_ms;
static uint32_t gait_startup_ms;
static uint8_t gait_next_motor;
static bool gait_running;
static bool gait_motion_started;
static bool gait_control_started;
static uint32_t gait_velocity_ms;
static Position gait_filtered_velocity_error;
static const float two_pi = 6.28318530717958647692f;
static const float gait_center_tolerance_m = 0.03f;
static const float gait_phase_blend_ratio = 0.12f;
static const uint32_t gait_feedback_timeout_ms = 20U;

typedef struct {
    Position position;
    Position velocity;
    float swing_blend;
} GaitSample_t;

static bool IsFinitePosition(Position position)
{
    return isfinite(position.x) && isfinite(position.y) && isfinite(position.z);
}

static bool IsAtCenter(Position position)
{
    float dx = position.x - gait_config.center_position.x;
    float dy = position.y - gait_config.center_position.y;
    float dz = position.z - gait_config.center_position.z;
    float distance_squared = dx * dx + dy * dy + dz * dz;
    return IsFinitePosition(position)
        && distance_squared <= gait_center_tolerance_m
            * gait_center_tolerance_m;
}

static bool FeedbackReady(const Motor6014_State_t *motors, const uint8_t ids[3])
{
    if (motors == NULL) {
        return false;
    }
    bool ready = true;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    uint32_t now_ms = HAL_GetTick();
    for (size_t i = 0U; i < 3U; ++i) {
        const volatile Motor6014_Data_t *data = &motors->data[ids[i]];
        if (!data->valid || data->error != 0U || data->timeout_triggered
            || (uint32_t)(now_ms - data->last_update_ms)
                > gait_feedback_timeout_ms) {
            ready = false;
            break;
        }
    }
    __DMB();
    __set_PRIMASK(mask);
    return ready;
}

static void SendStopForNextMotor(void)
{
    const uint8_t ids[3] = {
        gait_config.thigh_id, gait_config.calf_id, gait_config.hip_id
    };
    uint8_t id = ids[gait_next_motor];

    Motor6014_SetCommand(gait_config.uart, id, MOTOR6014_MODE_STOP,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false);
    Motor6014_SendCommand(gait_config.uart, id);
    gait_next_motor = (uint8_t)((gait_next_motor + 1U) % 3U);
}

static JointPositions_t LimitJointValues(JointPositions_t values, float limit)
{
    float peak = fmaxf(fabsf(values.thigh),
        fmaxf(fabsf(values.calf), fabsf(values.hip)));
    if (peak > limit) {
        float scale = limit / peak;
        values.thigh *= scale;
        values.calf *= scale;
        values.hip *= scale;
    }
    return values;
}

static float SmoothStep01(float value)
{
    float limited = fminf(1.0f, fmaxf(0.0f, value));
    return limited * limited * (3.0f - 2.0f * limited);
}

static float LimitRotorVelocity(float velocity)
{
    return fminf(200.0f, fmaxf(-200.0f, velocity));
}

static Position BlendPosition(Position from, Position to, float fraction)
{
    float remainder = 1.0f - fraction;
    return (Position){
        remainder * from.x + fraction * to.x,
        remainder * from.y + fraction * to.y,
        remainder * from.z + fraction * to.z
    };
}

static VMC_ImpedanceConfig_t InterpolateImpedance(float swing_blend)
{
    const VMC_ImpedanceConfig_t *stance = &gait_config.stance_impedance;
    const VMC_ImpedanceConfig_t *swing = &gait_config.swing_impedance;
    return (VMC_ImpedanceConfig_t){
        .kp = BlendPosition(stance->kp, swing->kp, swing_blend),
        .kd = BlendPosition(stance->kd, swing->kd, swing_blend),
        .bias = BlendPosition(stance->bias, swing->bias, swing_blend)
    };
}

static bool IsValidConfig(const Gait_Config_t *config)
{
    if (config == NULL || config->uart == NULL || config->period_ms == 0U
        || !IsFinitePosition(config->center_position)
        || !isfinite(config->step_length_m) || !isfinite(config->step_height_m)
        || !isfinite(config->duty_cycle) || config->step_length_m < 0.0f
        || config->step_height_m < 0.0f || config->duty_cycle <= 0.0f
        || config->duty_cycle >= 1.0f
        || (config->direction != GAIT_DIRECTION_FORWARD
            && config->direction != GAIT_DIRECTION_BACKWARD)
        || config->thigh_id < MOTOR6014_ID_MIN
        || config->thigh_id > MOTOR6014_ID_MAX
        || config->calf_id < MOTOR6014_ID_MIN
        || config->calf_id > MOTOR6014_ID_MAX
        || config->hip_id < MOTOR6014_ID_MIN
        || config->hip_id > MOTOR6014_ID_MAX
        || config->thigh_id == config->calf_id
        || config->thigh_id == config->hip_id
        || config->calf_id == config->hip_id
        || !isfinite(config->kp) || !isfinite(config->kd)
        || config->kp < 0.0f || config->kp > 2.559921875f
        || config->kd < 0.0f || config->kd > 0.63998046875f
        || !isfinite(config->vmc_force_scale)
        || config->vmc_force_scale < 0.0f
        || config->vmc_force_scale > 1.0f
        || !isfinite(config->max_feedforward_nm)
        || config->max_feedforward_nm < 0.0f
        || config->max_feedforward_nm > 12.79f
        || !VMC_IsValidImpedanceConfig(&config->stance_impedance)
        || !VMC_IsValidImpedanceConfig(&config->swing_impedance)) {
        return false;
    }
    return true;
}

void Gait_GetDefaultConfig(Gait_Config_t *config)
{
    if (config == NULL) {
        return;
    }
    *config = (Gait_Config_t){
        .uart = &huart3,
        .thigh_id = 1U,
        .calf_id = 2U,
        .hip_id = 3U,
        .center_position = {0.0f, 0.070f, 0.350f},
        .period_ms = 1000U,
        .step_length_m = 0.200f,
        .step_height_m = 0.080f,
        .duty_cycle = 0.6f,
        .direction = GAIT_DIRECTION_FORWARD,
        .kp = 0.2f,
        .kd = 0.05f,
        .vmc_force_scale = 1.0f,
        .max_feedforward_nm = 0.10f,
        .stance_impedance = {
            .kp = {80.0f, 120.0f, 80.0f},
            .kd = {4.0f, 6.0f, 4.0f},
            .bias = {0.0f, 0.0f, 0.0f}
        },
        .swing_impedance = {
            .kp = {50.0f, 80.0f, 50.0f},
            .kd = {3.0f, 4.0f, 3.0f},
            .bias = {0.0f, 0.0f, 0.0f}
        },
        .timeout_enable = true
    };
}

bool Gait_Start(const Gait_Config_t *config)
{
    if (!IsValidConfig(config)) {
        return false;
    }
    gait_config = *config;
    gait_start_ms = HAL_GetTick();
    gait_startup_ms = (uint32_t)((float)config->period_ms
        * config->duty_cycle * 0.5f);
    if (gait_startup_ms == 0U) {
        gait_startup_ms = 1U;
    }
    gait_next_motor = 0U;
    gait_motion_started = false;
    gait_control_started = false;
    gait_running = true;
    return true;
}

void Gait_Stop(void)
{
    gait_running = false;
}

bool Gait_IsRunning(void)
{
    return gait_running;
}

static GaitSample_t CycloidSample(uint32_t elapsed_ms)
{
    float travel = (float)gait_config.direction * gait_config.step_length_m;
    float half_travel = 0.5f * travel;
    GaitSample_t sample = {
        .position = gait_config.center_position,
        .velocity = {0.0f, 0.0f, 0.0f},
        .swing_blend = 0.0f
    };

    /* Start at the straight-line midpoint, then move backward by half a
     * step. The first normal cycle begins at the rear end of the stance
     * segment, so the swing trajectory continues without a position jump. */
    if (elapsed_ms < gait_startup_ms) {
        float startup_phase = (float)elapsed_ms / (float)gait_startup_ms;
        sample.position.y -= half_travel * startup_phase;
        sample.velocity.y = -half_travel * 1000.0f
            / (float)gait_startup_ms;
        return sample;
    }

    uint32_t cycle_elapsed_ms = elapsed_ms - gait_startup_ms;
    uint32_t phase_ms = cycle_elapsed_ms % gait_config.period_ms;
    float phase = gait_config.duty_cycle
        + (float)phase_ms / (float)gait_config.period_ms;
    if (phase >= 1.0f) {
        phase -= 1.0f;
    }

    if (phase < gait_config.duty_cycle) {
        float stance_phase = phase / gait_config.duty_cycle;
        sample.position.y += half_travel - travel * stance_phase;
        sample.velocity.y = -travel * 1000.0f
            / ((float)gait_config.period_ms * gait_config.duty_cycle);
        return sample;
    }

    float swing_phase = (phase - gait_config.duty_cycle)
        / (1.0f - gait_config.duty_cycle);
    float cycloid = swing_phase
        - sinf(two_pi * swing_phase) / two_pi;
    float swing_rate = 1000.0f
        / ((float)gait_config.period_ms * (1.0f - gait_config.duty_cycle));
    sample.position.y += -half_travel + travel * cycloid;
    sample.position.z -= 0.5f * gait_config.step_height_m
        * (1.0f - cosf(two_pi * swing_phase));
    sample.velocity.y = travel * (1.0f - cosf(two_pi * swing_phase))
        * swing_rate;
    sample.velocity.z = -0.5f * gait_config.step_height_m * two_pi
        * sinf(two_pi * swing_phase) * swing_rate;
    if (swing_phase < gait_phase_blend_ratio) {
        sample.swing_blend = SmoothStep01(
            swing_phase / gait_phase_blend_ratio);
    } else if (swing_phase > 1.0f - gait_phase_blend_ratio) {
        sample.swing_blend = 1.0f - SmoothStep01(
            (swing_phase - (1.0f - gait_phase_blend_ratio))
            / gait_phase_blend_ratio);
    } else {
        sample.swing_blend = 1.0f;
    }
    return sample;
}

bool Gait_TaskStep(const Motor6014_State_t *motors, uint32_t now_ms)
{
    Position target;
    Position target_velocity;
    Position measured_position;
    Position measured_velocity;
    Position force;
    float jacobian[3][3];
    float target_jacobian[3][3];
    JointPositions_t joint;
    JointPositions_t feedforward_torque;
    JointPositions_t command_velocity = {0.0f, 0.0f, 0.0f};
    GaitSample_t sample;
    VMC_ImpedanceConfig_t impedance;
    const uint8_t ids[3] = {
        gait_config.thigh_id, gait_config.calf_id, gait_config.hip_id
    };
    if (!gait_running || motors == NULL) {
        return false;
    }

    if (!FeedbackReady(motors, ids)) {
        gait_motion_started = false;
        gait_control_started = false;
        SendStopForNextMotor();
        return false;
    }

    sample = gait_motion_started
        ? CycloidSample(now_ms - gait_start_ms)
        : (GaitSample_t){
            .position = gait_config.center_position,
            .velocity = {0.0f, 0.0f, 0.0f},
            .swing_blend = 0.0f
        };
    target = sample.position;
    target_velocity = sample.velocity;
    joint = Kinematics_Inverse(
        target, gait_config.thigh_id, gait_config.calf_id,
        gait_config.hip_id, motors);
    if (!isfinite(joint.thigh) || !isfinite(joint.calf)
        || !isfinite(joint.hip)) {
        gait_motion_started = false;
        gait_control_started = false;
        SendStopForNextMotor();
        return false;
    }

    if (!Kinematics_CurrentState(
            gait_config.thigh_id, gait_config.calf_id,
            gait_config.hip_id, motors, &measured_position,
            &measured_velocity, jacobian)) {
        gait_motion_started = false;
        gait_control_started = false;
        SendStopForNextMotor();
        return false;
    }

    Position velocity_error = {
        target_velocity.x - measured_velocity.x,
        target_velocity.y - measured_velocity.y,
        target_velocity.z - measured_velocity.z
    };
    if (!gait_control_started) {
        gait_filtered_velocity_error = velocity_error;
    } else {
        uint32_t elapsed_ms = now_ms - gait_velocity_ms;
        float dt = (float)elapsed_ms * 0.001f;
        float alpha = dt > 0.0f && dt <= 0.1f
            ? dt / (0.01f + dt) : 1.0f;
        gait_filtered_velocity_error = BlendPosition(
            gait_filtered_velocity_error, velocity_error, alpha);
    }
    gait_velocity_ms = now_ms;
    gait_control_started = true;
    measured_velocity = (Position){
        target_velocity.x - gait_filtered_velocity_error.x,
        target_velocity.y - gait_filtered_velocity_error.y,
        target_velocity.z - gait_filtered_velocity_error.z
    };

    impedance = InterpolateImpedance(sample.swing_blend);
    if (!VMC_ComputeImpedanceForce(
            target, measured_position, target_velocity, measured_velocity,
            &impedance, &force)
        || !VMC_ForceToRotorTorque(
            jacobian, force, &feedforward_torque)) {
        gait_motion_started = false;
        gait_control_started = false;
        SendStopForNextMotor();
        return false;
    }
    feedforward_torque.thigh *= gait_config.vmc_force_scale;
    feedforward_torque.calf *= gait_config.vmc_force_scale;
    feedforward_torque.hip *= gait_config.vmc_force_scale;
    feedforward_torque = LimitJointValues(
        feedforward_torque, gait_config.max_feedforward_nm);

    if (Kinematics_JacobianFromRotorTarget(
            joint, gait_config.thigh_id, gait_config.calf_id,
            gait_config.hip_id, motors, target_jacobian)) {
        if (VMC_FootVelocityToRotorVelocity(
                target_jacobian, target_velocity, &command_velocity)) {
            command_velocity.thigh = LimitRotorVelocity(command_velocity.thigh);
            command_velocity.calf = LimitRotorVelocity(command_velocity.calf);
            command_velocity.hip = LimitRotorVelocity(command_velocity.hip);
        }
    }

    Motor6014_SetCommand(gait_config.uart, gait_config.thigh_id,
        MOTOR6014_MODE_FOC, joint.thigh, command_velocity.thigh,
        feedforward_torque.thigh,
        gait_config.kp, gait_config.kd, gait_config.timeout_enable);
    Motor6014_SetCommand(gait_config.uart, gait_config.calf_id,
        MOTOR6014_MODE_FOC, joint.calf, command_velocity.calf,
        feedforward_torque.calf,
        gait_config.kp, gait_config.kd, gait_config.timeout_enable);
    Motor6014_SetCommand(gait_config.uart, gait_config.hip_id,
        MOTOR6014_MODE_FOC, joint.hip, command_velocity.hip,
        feedforward_torque.hip,
        gait_config.kp, gait_config.kd, gait_config.timeout_enable);

    /* The 6014 driver permits one transaction per UART. Send one cached
     * command on each task step, so the three joints are serviced in turn. */
    Motor6014_SendCommand(gait_config.uart, ids[gait_next_motor]);
    gait_next_motor = (uint8_t)((gait_next_motor + 1U) % 3U);

    if (!gait_motion_started
        && IsAtCenter(measured_position)) {
        gait_start_ms = now_ms;
        gait_motion_started = true;
    }

    return true;
}
