#include "kinematics.h"

#include <math.h>
#include <stddef.h>
#include <float.h>
#include <string.h>

static const float hip_angle_offset = 0.45f;
static const float calf_link_angle_offset = 0.14f * (float)M_PI;
static LegZero_t leg_zeros[MOTOR6014_SLOT_COUNT];

static bool IsFiniteJointPositions(JointPositions_t positions)
{
    return isfinite(positions.thigh) && isfinite(positions.calf)
        && isfinite(positions.hip);
}

static bool IsFinitePositionValue(Position position)
{
    return isfinite(position.x) && isfinite(position.y)
        && isfinite(position.z);
}

static bool ReadRotorState(
    uint8_t thigh_id, uint8_t calf_id, uint8_t hip_id,
    const Motor6014_State_t *motors,
    JointPositions_t *current, JointPositions_t *zero,
    JointPositions_t *velocity)
{
    if (motors == NULL || current == NULL || zero == NULL
        || thigh_id < MOTOR6014_ID_MIN || thigh_id > MOTOR6014_ID_MAX
        || calf_id < MOTOR6014_ID_MIN || calf_id > MOTOR6014_ID_MAX
        || hip_id < MOTOR6014_ID_MIN || hip_id > MOTOR6014_ID_MAX
        || thigh_id == calf_id || thigh_id == hip_id || calf_id == hip_id) {
        return false;
    }

    const volatile Motor6014_Data_t *thigh = &motors->data[thigh_id];
    const volatile Motor6014_Data_t *calf = &motors->data[calf_id];
    const volatile Motor6014_Data_t *hip = &motors->data[hip_id];
    LegZero_t *leg_zero = &leg_zeros[hip_id];
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    __DMB();

    JointPositions_t rotor = {thigh->position, calf->position, hip->position};
    bool valid = thigh->valid && calf->valid && hip->valid
        && IsFiniteJointPositions(rotor);
    if (valid && velocity != NULL) {
        JointPositions_t rotor_velocity = {
            thigh->velocity, calf->velocity, hip->velocity
        };
        valid = IsFiniteJointPositions(rotor_velocity);
        if (valid) {
            *velocity = rotor_velocity;
        }
    }
    if (valid) {
        if (leg_zero->motors != motors || leg_zero->thigh_id != thigh_id
            || leg_zero->calf_id != calf_id) {
            *leg_zero = (LegZero_t){
                .motors = motors,
                .thigh_id = thigh_id,
                .calf_id = calf_id,
                .rotor_zero = rotor
            };
        }
        *current = rotor;
        *zero = leg_zero->rotor_zero;
    }

    __DMB();
    __set_PRIMASK(mask);
    return valid;
}

static bool ReadRotorPositions(
    uint8_t thigh_id, uint8_t calf_id, uint8_t hip_id,
    const Motor6014_State_t *motors,
    JointPositions_t *current, JointPositions_t *zero)
{
    return ReadRotorState(thigh_id, calf_id, hip_id, motors,
                          current, zero, NULL);
}

static JointPositions_t RotorToModelAngles(
    JointPositions_t rotor, JointPositions_t zero)
{
    return (JointPositions_t){
        .thigh = (rotor.thigh - zero.thigh) / MOTOR6014_GEAR_RATIO,
        .calf = (zero.calf - rotor.calf) / (2.0f * MOTOR6014_GEAR_RATIO),
        .hip = (rotor.hip - zero.hip) / MOTOR6014_GEAR_RATIO - hip_angle_offset
    };
}

static Position EvaluateFoot(JointPositions_t angles, float jacobian[3][3])
{
    float lower_leg_angle = angles.thigh + angles.calf + calf_link_angle_offset;
    float calf_y = calf_length * sinf(lower_leg_angle);
    float calf_z = calf_length * cosf(lower_leg_angle);
    float sagittal_y = thigh_length * sinf(angles.thigh) + calf_y;
    float sagittal_z = thigh_length * cosf(angles.thigh) + calf_z;
    float hip_sin = sinf(angles.hip);
    float hip_cos = cosf(angles.hip);

    Position foot = {
        .x = hip_offset * hip_cos + sagittal_z * hip_sin,
        .y = sagittal_y,
        .z = sagittal_z * hip_cos - hip_offset * hip_sin
    };

    if (jacobian != NULL) {
        float joint_per_rotor = 1.0f / MOTOR6014_GEAR_RATIO;
        float calf_per_rotor = -0.5f * joint_per_rotor;

        jacobian[0][0] = -sagittal_y * hip_sin * joint_per_rotor;
        jacobian[0][1] = -calf_y * hip_sin * calf_per_rotor;
        jacobian[0][2] = foot.z * joint_per_rotor;
        jacobian[1][0] = sagittal_z * joint_per_rotor;
        jacobian[1][1] = calf_z * calf_per_rotor;
        jacobian[1][2] = 0.0f;
        jacobian[2][0] = -sagittal_y * hip_cos * joint_per_rotor;
        jacobian[2][1] = -calf_y * hip_cos * calf_per_rotor;
        jacobian[2][2] = -foot.x * joint_per_rotor;
    }
    return foot;
}

Position Kinematics_Forward(
    uint8_t thigh_id, uint8_t calf_id, uint8_t hip_id,
    const Motor6014_State_t *motors)
{
    JointPositions_t rotor;
    JointPositions_t zero;
    if (!ReadRotorPositions(thigh_id, calf_id, hip_id, motors, &rotor, &zero)) {
        return (Position){NAN, NAN, NAN};
    }

    return EvaluateFoot(RotorToModelAngles(rotor, zero), NULL);
}

bool Kinematics_CurrentState(
    uint8_t thigh_id, uint8_t calf_id, uint8_t hip_id,
    const Motor6014_State_t *motors,
    Position *position,
    Position *foot_velocity,
    float jacobian[3][3])
{
    JointPositions_t rotor;
    JointPositions_t zero;
    JointPositions_t rotor_velocity;
    JointPositions_t angles;
    Position measured_position;
    float measured_jacobian[3][3];
    Position measured_velocity;

    if (position == NULL || jacobian == NULL
        || !ReadRotorState(thigh_id, calf_id, hip_id, motors,
                           &rotor, &zero,
                           foot_velocity != NULL ? &rotor_velocity : NULL)) {
        return false;
    }

    angles = RotorToModelAngles(rotor, zero);
    if (!IsFiniteJointPositions(angles)) {
        return false;
    }
    measured_position = EvaluateFoot(angles, measured_jacobian);
    if (!IsFinitePositionValue(measured_position)) {
        return false;
    }

    if (foot_velocity != NULL) {
        measured_velocity.x = measured_jacobian[0][0] * rotor_velocity.thigh
            + measured_jacobian[0][1] * rotor_velocity.calf
            + measured_jacobian[0][2] * rotor_velocity.hip;
        measured_velocity.y = measured_jacobian[1][0] * rotor_velocity.thigh
            + measured_jacobian[1][1] * rotor_velocity.calf
            + measured_jacobian[1][2] * rotor_velocity.hip;
        measured_velocity.z = measured_jacobian[2][0] * rotor_velocity.thigh
            + measured_jacobian[2][1] * rotor_velocity.calf
            + measured_jacobian[2][2] * rotor_velocity.hip;
        if (!IsFinitePositionValue(measured_velocity)) {
            return false;
        }
        *foot_velocity = measured_velocity;
    }

    *position = measured_position;
    memcpy(jacobian, measured_jacobian, sizeof(measured_jacobian));
    return true;
}

static float UnwrapNear(float angle, float reference)
{
    const float full_turn = 6.28318530717958647692f;
    return reference + remainderf(angle - reference, full_turn);
}

static JointPositions_t InvalidJointPositions(void)
{
    return (JointPositions_t){NAN, NAN, NAN};
}

JointPositions_t Kinematics_Inverse(
    Position target, uint8_t thigh_id, uint8_t calf_id, uint8_t hip_id,
    const Motor6014_State_t *motors)
{
    JointPositions_t rotor;
    JointPositions_t zero;
    if (!isfinite(target.x) || !isfinite(target.y) || !isfinite(target.z)
        || !ReadRotorPositions(thigh_id, calf_id, hip_id, motors, &rotor, &zero)) {
        return InvalidJointPositions();
    }

    JointPositions_t current = RotorToModelAngles(rotor, zero);

    float hip_radius_squared = target.x * target.x + target.z * target.z;
    float hip_offset_squared = hip_offset * hip_offset;
    float hip_radius_tolerance = 32.0f * FLT_EPSILON * hip_radius_squared;
    float hip_height_squared = hip_radius_squared - hip_offset_squared;
    if (hip_height_squared < -hip_radius_tolerance) {
        return InvalidJointPositions();
    }
    if (hip_height_squared < 0.0f) {
        hip_height_squared = 0.0f;
    }

    float hip_height = sqrtf(hip_height_squared);
    float link_min = fabsf(thigh_length - calf_length);
    float link_max = thigh_length + calf_length;
    float hip_direction = atan2f(target.x, target.z);
    float best_cost = INFINITY;
    JointPositions_t best_angles = InvalidJointPositions();

    for (int hip_branch = -1; hip_branch <= 1; hip_branch += 2) {
        float sagittal_z = (float)hip_branch * hip_height;
        float hip_angle = hip_direction - atan2f(hip_offset, sagittal_z);
        hip_angle = UnwrapNear(hip_angle, current.hip);

        float link_radius_squared = target.y * target.y + sagittal_z * sagittal_z;
        float link_radius = sqrtf(link_radius_squared);
        float reach_tolerance = 32.0f * FLT_EPSILON * fmaxf(link_max, link_radius);
        if (link_radius < link_min - reach_tolerance
            || link_radius > link_max + reach_tolerance) {
            continue;
        }

        float knee_cosine = (link_radius_squared
            - thigh_length * thigh_length - calf_length * calf_length)
            / (2.0f * thigh_length * calf_length);
        knee_cosine = fminf(1.0f, fmaxf(-1.0f, knee_cosine));
        float knee_magnitude = acosf(knee_cosine);

        for (int knee_branch = -1; knee_branch <= 1; knee_branch += 2) {
            float calf_link_angle = (float)knee_branch * knee_magnitude;
            float thigh_angle = atan2f(target.y, sagittal_z)
                - atan2f(calf_length * sinf(calf_link_angle),
                    thigh_length + calf_length * cosf(calf_link_angle));
            float calf_angle = calf_link_angle - calf_link_angle_offset;

            thigh_angle = UnwrapNear(thigh_angle, current.thigh);
            calf_angle = UnwrapNear(calf_angle, current.calf);
            float thigh_error = thigh_angle - current.thigh;
            float calf_error = calf_angle - current.calf;
            float hip_error = hip_angle - current.hip;
            float cost = thigh_error * thigh_error + calf_error * calf_error
                + hip_error * hip_error;

            if (cost < best_cost) {
                best_cost = cost;
                best_angles = (JointPositions_t){thigh_angle, calf_angle, hip_angle};
            }
        }
    }

    if (!isfinite(best_cost)) {
        return InvalidJointPositions();
    }

    return (JointPositions_t){
        zero.thigh + best_angles.thigh * MOTOR6014_GEAR_RATIO,
        zero.calf - best_angles.calf * MOTOR6014_GEAR_RATIO * 2.0f,
        zero.hip + (best_angles.hip + hip_angle_offset)
            * MOTOR6014_GEAR_RATIO
    };
}

bool Kinematics_JacobianFromRotorTarget(
    JointPositions_t target_rotor,
    uint8_t thigh_id, uint8_t calf_id, uint8_t hip_id,
    const Motor6014_State_t *motors,
    float jacobian[3][3])
{
    JointPositions_t current_rotor;
    JointPositions_t zero;
    float candidate[3][3];
    JointPositions_t target_angles;

    if (jacobian == NULL || !IsFiniteJointPositions(target_rotor)) {
        return false;
    }

    if (!ReadRotorPositions(thigh_id, calf_id, hip_id, motors,
                            &current_rotor, &zero)) {
        return false;
    }

    target_angles = RotorToModelAngles(target_rotor, zero);
    if (!IsFiniteJointPositions(target_angles)) {
        return false;
    }
    (void)EvaluateFoot(target_angles, candidate);

    for (size_t row = 0U; row < 3U; ++row) {
        for (size_t column = 0U; column < 3U; ++column) {
            if (!isfinite(candidate[row][column])) {
                return false;
            }
        }
    }

    for (size_t row = 0U; row < 3U; ++row) {
        for (size_t column = 0U; column < 3U; ++column) {
            jacobian[row][column] = candidate[row][column];
        }
    }
    return true;
}
