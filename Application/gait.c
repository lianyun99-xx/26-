#include "gait.h"

#include <math.h>
#include <stddef.h>

#include "control.h"

static Gait_Config_t gait_config;
static uint32_t gait_start_ms;
static uint32_t gait_startup_ms;
static bool gait_running;
static bool gait_motion_started;
static const float two_pi = 6.28318530717958647692f;
static const float gait_center_tolerance_m = 0.03f;
static const float gait_phase_blend_ratio = 0.12f;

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

static float SmoothStep01(float value)
{
    float limited = fminf(1.0f, fmaxf(0.0f, value));
    return limited * limited * (3.0f - 2.0f * limited);
}

static bool IsValidConfig(const Gait_Config_t *config)
{
    if (config == NULL || config->leg_number == 0U
        || config->leg_number > LEG_COUNT || config->uart == NULL
        || config->period_ms == 0U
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

void Gait_GetDefaultConfig(Gait_Config_t *config, const Leg *binding)
{
    if (config == NULL || binding == NULL) {
        return;
    }
    *config = (Gait_Config_t){
        .leg_number = binding->leg_number,
        .uart = binding->uart,
        .thigh_id = binding->thigh_id,
        .calf_id = binding->calf_id,
        .hip_id = binding->hip_id,
        .center_position = binding->position_valid
            ? binding->position : (Position){NAN, NAN, NAN},
        .period_ms = 1000U,
        .step_length_m = 0.200f,
        .step_height_m = 0.080f,
        .duty_cycle = 0.6f,
        .direction = GAIT_DIRECTION_FORWARD,
        .kp = 0.4f,
        .kd = 0.1f,
        .vmc_force_scale = 1.0f,
        .max_feedforward_nm = 0.10f,
        .stance_impedance = {
            .kp = {1200.0f, 1800.0f, 1200.0f},
            .kd = {450.0f, 600.0f, 450.0f},
            .bias = {0.0f, 0.0f, 0.0f}
        },
        .swing_impedance = {
            .kp = {1000.0f, 1500.0f, 1000.0f},
            .kd = {300.0f, 500.0f, 300.0f},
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
    gait_motion_started = false;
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
    float unused_jacobian[3][3];
    GaitSample_t sample;
    if (!gait_running || motors == NULL) {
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
    if (!Control_SetFootTarget(gait_config.leg_number,
            target, target_velocity)) {
        return false;
    }

    if (!gait_motion_started) {
        if (!Kinematics_CurrentState(
                gait_config.thigh_id, gait_config.calf_id,
                gait_config.hip_id, motors, &measured_position,
                NULL, unused_jacobian)) {
            return false;
        }
        if (IsAtCenter(measured_position)) {
            gait_start_ms = now_ms;
            gait_motion_started = true;
        }
    }

    return true;
}
