#include "vmc.h"

#include <math.h>
#include <stddef.h>

static bool IsFinitePositionValue(Position value)
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

bool VMC_IsValidImpedanceConfig(const VMC_ImpedanceConfig_t *config)
{
    return config != NULL && IsFinitePositionValue(config->kp)
        && IsFinitePositionValue(config->kd)
        && IsFinitePositionValue(config->bias)
        && config->kp.x >= 0.0f && config->kp.y >= 0.0f
        && config->kp.z >= 0.0f && config->kd.x >= 0.0f
        && config->kd.y >= 0.0f && config->kd.z >= 0.0f;
}

bool VMC_ComputeImpedanceForce(
    Position target_position,
    Position measured_position,
    Position target_velocity,
    Position measured_velocity,
    const VMC_ImpedanceConfig_t *config,
    Position *force)
{
    if (force == NULL || !VMC_IsValidImpedanceConfig(config)
        || !IsFinitePositionValue(target_position)
        || !IsFinitePositionValue(measured_position)
        || !IsFinitePositionValue(target_velocity)
        || !IsFinitePositionValue(measured_velocity)) {
        return false;
    }

    Position result = {
        .x = config->kp.x * (target_position.x - measured_position.x)
            + config->kd.x * (target_velocity.x - measured_velocity.x)
            + config->bias.x,
        .y = config->kp.y * (target_position.y - measured_position.y)
            + config->kd.y * (target_velocity.y - measured_velocity.y)
            + config->bias.y,
        .z = config->kp.z * (target_position.z - measured_position.z)
            + config->kd.z * (target_velocity.z - measured_velocity.z)
            + config->bias.z
    };
    if (!IsFinitePositionValue(result)) {
        return false;
    }
    *force = result;
    return true;
}

bool VMC_ForceToRotorTorque(
    const float jacobian[3][3],
    Position force,
    JointPositions_t *feedforward_torque)
{
    float torque[3];

    if (jacobian == NULL || feedforward_torque == NULL
        || !isfinite(force.x) || !isfinite(force.y)
        || !isfinite(force.z)) {
        return false;
    }

    for (size_t column = 0U; column < 3U; ++column) {
        if (!isfinite(jacobian[0][column])
            || !isfinite(jacobian[1][column])
            || !isfinite(jacobian[2][column])) {
            return false;
        }
        torque[column] = jacobian[0][column] * force.x
            + jacobian[1][column] * force.y
            + jacobian[2][column] * force.z;
        if (!isfinite(torque[column])) {
            return false;
        }
    }

    *feedforward_torque = (JointPositions_t){
        torque[0], torque[1], torque[2]
    };
    return true;
}

bool VMC_FootVelocityToRotorVelocity(
    const float jacobian[3][3],
    Position foot_velocity,
    JointPositions_t *rotor_velocity)
{
    float a00;
    float a01;
    float a02;
    float a10;
    float a11;
    float a12;
    float a20;
    float a21;
    float a22;
    float determinant;
    float cofactor00;
    float cofactor01;
    float cofactor02;
    float cofactor10;
    float cofactor11;
    float cofactor12;
    float cofactor20;
    float cofactor21;
    float cofactor22;

    if (jacobian == NULL || rotor_velocity == NULL
        || !IsFinitePositionValue(foot_velocity)) {
        return false;
    }
    for (size_t row = 0U; row < 3U; ++row) {
        for (size_t column = 0U; column < 3U; ++column) {
            if (!isfinite(jacobian[row][column])) {
                return false;
            }
        }
    }

    a00 = jacobian[0][0];
    a01 = jacobian[0][1];
    a02 = jacobian[0][2];
    a10 = jacobian[1][0];
    a11 = jacobian[1][1];
    a12 = jacobian[1][2];
    a20 = jacobian[2][0];
    a21 = jacobian[2][1];
    a22 = jacobian[2][2];

    cofactor00 = a11 * a22 - a12 * a21;
    cofactor01 = a12 * a20 - a10 * a22;
    cofactor02 = a10 * a21 - a11 * a20;
    cofactor10 = a02 * a21 - a01 * a22;
    cofactor11 = a00 * a22 - a02 * a20;
    cofactor12 = a01 * a20 - a00 * a21;
    cofactor20 = a01 * a12 - a02 * a11;
    cofactor21 = a02 * a10 - a00 * a12;
    cofactor22 = a00 * a11 - a01 * a10;
    determinant = a00 * cofactor00 + a01 * cofactor01
        + a02 * cofactor02;
    if (!isfinite(determinant) || fabsf(determinant) < 1.0e-8f) {
        return false;
    }

    JointPositions_t result = {
        (cofactor00 * foot_velocity.x + cofactor10 * foot_velocity.y
            + cofactor20 * foot_velocity.z) / determinant,
        (cofactor01 * foot_velocity.x + cofactor11 * foot_velocity.y
            + cofactor21 * foot_velocity.z) / determinant,
        (cofactor02 * foot_velocity.x + cofactor12 * foot_velocity.y
            + cofactor22 * foot_velocity.z) / determinant
    };
    if (!isfinite(result.thigh) || !isfinite(result.calf)
        || !isfinite(result.hip)) {
        return false;
    }
    *rotor_velocity = result;
    return true;
}
