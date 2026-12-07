#include "control.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "cmsis_os2.h"
#include "leg.h"
#include "motor6014.h"
#include "vmc.h"

#define CONTROL_INTERPOLATION_PERIOD_MS 2U
#define CONTROL_FEEDBACK_TIMEOUT_MS     20U
#define CONTROL_VMC_KP                  0.4f
#define CONTROL_VMC_KD                  0.05f
#define CONTROL_VMC_MAX_TORQUE_NM       5.0f

static const VMC_ImpedanceConfig_t control_impedance = {
    .kp = {2000.0f, 3000.0f, 2000.0f},
    .kd = {10.0f, 20.0f, 10.0f},
    .bias = {0.0f, 0.0f, 0.0f}
};

typedef struct {
    volatile bool active;
    volatile bool commands_valid;
    Position target;
    Position velocity;
} ControlTarget_t;

static ControlTarget_t control_targets[LEG_COUNT + 1U];
static uint8_t control_next_joint[LEG_COUNT + 1U];

static bool IsFinitePosition(Position value)
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static bool IsFiniteJointPositions(JointPositions_t value)
{
    return isfinite(value.thigh) && isfinite(value.calf)
        && isfinite(value.hip);
}

static bool IsDeadlineReached(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static void DelayMilliseconds(uint32_t delay_ms)
{
    if (delay_ms == 0U) {
        return;
    }

    if (osKernelGetState() == osKernelRunning) {
        (void)osDelay(delay_ms);
    } else {
        HAL_Delay(delay_ms);
    }
}

static Motor6014_Status_t GetSetStatus(const UART_HandleTypeDef *uart)
{
    if (uart == NULL || uart->Instance == NULL) {
        return MOTOR6014_INVALID_ARGUMENT;
    }

    if (uart->Instance == USART1) {
        return motor6014.Set_status_port1;
    }
    if (uart->Instance == USART2) {
        return motor6014.Set_status_port2;
    }
    if (uart->Instance == USART3) {
        return motor6014.Set_status_port3;
    }
    if (uart->Instance == UART4) {
        return motor6014.Set_status_port4;
    }
    if (uart->Instance == UART5) {
        return motor6014.Set_status_port5;
    }
    if (uart->Instance == USART6) {
        return motor6014.Set_status_port6;
    }
    if (uart->Instance == UART7) {
        return motor6014.Set_status_port7;
    }
    if (uart->Instance == UART8) {
        return motor6014.Set_status_port8;
    }

    return MOTOR6014_INVALID_ARGUMENT;
}

static bool IsValidBinding(const Leg *binding)
{
    if (binding == NULL || binding->uart == NULL) {
        return false;
    }

    if (binding->thigh_id < MOTOR6014_ID_MIN
        || binding->thigh_id > MOTOR6014_ID_MAX
        || binding->calf_id < MOTOR6014_ID_MIN
        || binding->calf_id > MOTOR6014_ID_MAX
        || binding->hip_id < MOTOR6014_ID_MIN
        || binding->hip_id > MOTOR6014_ID_MAX) {
        return false;
    }

    return binding->thigh_id != binding->calf_id
        && binding->thigh_id != binding->hip_id
        && binding->calf_id != binding->hip_id;
}

static bool FeedbackReady(
    const Leg *binding, const Motor6014_State_t *motors, uint32_t now_ms)
{
    const uint8_t ids[3] = {
        binding->thigh_id, binding->calf_id, binding->hip_id
    };

    if (motors == NULL) {
        return false;
    }

    for (size_t i = 0U; i < 3U; ++i) {
        Motor6014_Data_t feedback;
        if (Motor6014_GetDataSnapshot(ids[i], &feedback) != MOTOR6014_OK
            || !feedback.valid || feedback.timeout_triggered
            || feedback.error != 0U
            || (uint32_t)(now_ms - feedback.last_update_ms)
                > CONTROL_FEEDBACK_TIMEOUT_MS) {
            return false;
        }
    }
    return true;
}

static JointPositions_t LimitFeedforwardTorque(JointPositions_t torque)
{
    float peak = fmaxf(fabsf(torque.thigh),
        fmaxf(fabsf(torque.calf), fabsf(torque.hip)));

    if (peak > CONTROL_VMC_MAX_TORQUE_NM) {
        float scale = CONTROL_VMC_MAX_TORQUE_NM / peak;
        torque.thigh *= scale;
        torque.calf *= scale;
        torque.hip *= scale;
    }
    return torque;
}

static bool SetVmcMotorCommand(
    const Leg *binding, uint8_t motor_id, float position,
    float velocity, float torque)
{
    Motor6014_SetCommand(binding->uart, motor_id, MOTOR6014_MODE_FOC,
        position, velocity, torque, CONTROL_VMC_KP, CONTROL_VMC_KD, true);
    return GetSetStatus(binding->uart) == MOTOR6014_OK;
}

static bool UpdateVmcForLeg(
    uint8_t leg_number, const Motor6014_State_t *motors, uint32_t now_ms)
{
    const Leg *binding = &leg[leg_number];
    const ControlTarget_t *command = &control_targets[leg_number];
    Position measured_position;
    Position measured_velocity;
    float jacobian[3][3];
    float target_jacobian[3][3];
    Position force;
    JointPositions_t target_rotor;
    JointPositions_t feedforward_torque;
    JointPositions_t rotor_velocity = {0.0f, 0.0f, 0.0f};

    control_targets[leg_number].commands_valid = false;
    if (!command->active || !IsValidBinding(binding)
        || !FeedbackReady(binding, motors, now_ms)) {
        return false;
    }

    target_rotor = Kinematics_Inverse(command->target,
        binding->thigh_id, binding->calf_id, binding->hip_id, motors);
    if (!IsFiniteJointPositions(target_rotor)
        || !Kinematics_CurrentState(binding->thigh_id, binding->calf_id,
            binding->hip_id, motors, &measured_position, &measured_velocity,
            jacobian)
        || !VMC_ComputeImpedanceForce(command->target, measured_position,
            command->velocity, measured_velocity, &control_impedance, &force)
        || !VMC_ForceToRotorTorque(jacobian, force,
            &feedforward_torque)) {
        return false;
    }

    feedforward_torque = LimitFeedforwardTorque(feedforward_torque);
    if (Kinematics_JacobianFromRotorTarget(
            target_rotor, binding->thigh_id, binding->calf_id,
            binding->hip_id, motors, target_jacobian)
        && !VMC_FootVelocityToRotorVelocity(
            target_jacobian, command->velocity, &rotor_velocity)) {
        return false;
    }

    if (!SetVmcMotorCommand(binding, binding->thigh_id,
            target_rotor.thigh, rotor_velocity.thigh,
            feedforward_torque.thigh)
        || !SetVmcMotorCommand(binding, binding->calf_id,
            target_rotor.calf, rotor_velocity.calf,
            feedforward_torque.calf)
        || !SetVmcMotorCommand(binding, binding->hip_id,
            target_rotor.hip, rotor_velocity.hip,
            feedforward_torque.hip)) {
        control_targets[leg_number].commands_valid = false;
        return false;
    }

    __DMB();
    control_targets[leg_number].commands_valid = true;
    return true;
}

bool Control_SetFootTarget(
    uint8_t leg_number, Position target, Position target_velocity)
{
    if (leg_number == 0U || leg_number > LEG_COUNT
        || !IsFinitePosition(target) || !IsFinitePosition(target_velocity)
        || !IsValidBinding(&leg[leg_number])) {
        return false;
    }

    control_targets[leg_number] = (ControlTarget_t){
        .active = true,
        .commands_valid = false,
        .target = target,
        .velocity = target_velocity
    };
    return true;
}

bool Control_VMC_TaskStep(
    const Motor6014_State_t *motors, uint32_t now_ms)
{
    bool active = false;
    bool success = true;

    for (uint8_t leg_number = 1U; leg_number <= LEG_COUNT; ++leg_number) {
        if (!control_targets[leg_number].active) {
            continue;
        }
        active = true;
        if (!UpdateVmcForLeg(leg_number, motors, now_ms)) {
            control_targets[leg_number].commands_valid = false;
            success = false;
        }
    }

    return active && success;
}

void Control_SendActiveCommands(void)
{
    for (uint8_t leg_number = 1U; leg_number <= LEG_COUNT; ++leg_number) {
        const Leg *binding = &leg[leg_number];
        const ControlTarget_t *command = &control_targets[leg_number];
        const uint8_t ids[3] = {
            binding->thigh_id, binding->calf_id, binding->hip_id
        };

        if (!command->active || !command->commands_valid
            || !IsValidBinding(binding)) {
            continue;
        }
        Motor6014_SendCommand(binding->uart,
            ids[control_next_joint[leg_number]]);
        control_next_joint[leg_number] = (uint8_t)(
            (control_next_joint[leg_number] + 1U) % 3U);
    }
}

static Position InterpolatePosition(
    Position start, Position target, uint32_t step, uint32_t step_count)
{
    if (step >= step_count) {
        return target;
    }

    float fraction = (float)step / (float)step_count;
    return (Position){
        .x = start.x + (target.x - start.x) * fraction,
        .y = start.y + (target.y - start.y) * fraction,
        .z = start.z + (target.z - start.z) * fraction
    };
}

bool Control_MoveFootLinear(
    uint8_t leg_number, Position target, uint32_t duration_ms)
{
    Leg *binding;
    Position start;
    Position target_velocity;
    uint32_t step_count;
    uint32_t start_time;

    if (leg_number == 0U || leg_number > LEG_COUNT
        || duration_ms == 0U || !IsFinitePosition(target)) {
        return false;
    }

    binding = &leg[leg_number];
    if (!IsValidBinding(binding) || !Leg_UpdatePosition(leg_number)
        || !binding->position_valid) {
        return false;
    }
    start = binding->position;
    if (!IsFinitePosition(start)) {
        return false;
    }

    target_velocity = (Position){
        .x = (target.x - start.x) / ((float)duration_ms * 0.001f),
        .y = (target.y - start.y) / ((float)duration_ms * 0.001f),
        .z = (target.z - start.z) / ((float)duration_ms * 0.001f)
    };
    step_count = duration_ms / CONTROL_INTERPOLATION_PERIOD_MS;
    if ((duration_ms % CONTROL_INTERPOLATION_PERIOD_MS) != 0U) {
        ++step_count;
    }
    if (step_count == 0U) {
        step_count = 1U;
    }

    start_time = HAL_GetTick();
    for (uint32_t step = 0U; step <= step_count; ++step) {
        Position sample = InterpolatePosition(start, target, step, step_count);
        Position sample_velocity = step == step_count
            ? (Position){0.0f, 0.0f, 0.0f} : target_velocity;
        uint32_t scheduled_time = start_time
            + (uint32_t)(((uint64_t)duration_ms * step) / step_count);

        if (!Control_SetFootTarget(leg_number, sample, sample_velocity)
            || !Control_VMC_TaskStep(&motor6014, HAL_GetTick())) {
            return false;
        }

        while (!IsDeadlineReached(HAL_GetTick(), scheduled_time)) {
            uint32_t remaining = scheduled_time - HAL_GetTick();
            DelayMilliseconds(remaining > 1U ? 1U : remaining);
        }
    }

    return true;
}
