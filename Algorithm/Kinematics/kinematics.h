#ifndef KINEMATICS_H
#define KINEMATICS_H

#include "motor6014.h"
static const float thigh_length = 0.220f;
static const float calf_length = 0.180f;
//static const float hip_offset = 0.13625f;
static const float hip_offset = 0;
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;
    float y;
    float z;
} Position;

typedef struct {
    float thigh;
    float calf;
    float hip;
} JointPositions_t;

typedef struct {
    const Motor6014_State_t *motors;
    uint8_t thigh_id;
    uint8_t calf_id;
    JointPositions_t rotor_zero;
} LegZero_t;

Position Kinematics_Forward(
    uint8_t thigh_id, uint8_t calf_id, uint8_t hip_id,
    const Motor6014_State_t *motors);

/* target.xyz is in m. Return thigh/calf/hip rotor targets in rad for
 * Motor6014_SetCommand. Unreachable targets or invalid inputs return NAN. */
JointPositions_t Kinematics_Inverse(
    Position target, uint8_t thigh_id, uint8_t calf_id, uint8_t hip_id,
    const Motor6014_State_t *motors);

/* Calculate the foot-position Jacobian at a rotor-space target. Entries are
 * m/rad, rows are foot x/y/z, and columns are thigh/calf/hip rotor angles. */
bool Kinematics_JacobianFromRotorTarget(
    JointPositions_t target_rotor,
    uint8_t thigh_id, uint8_t calf_id, uint8_t hip_id,
    const Motor6014_State_t *motors,
    float jacobian[3][3]);

/* Return the measured foot position and the Jacobian at the measured rotor
 * position. The optional foot_velocity output uses measured rotor velocity. */
bool Kinematics_CurrentState(
    uint8_t thigh_id, uint8_t calf_id, uint8_t hip_id,
    const Motor6014_State_t *motors,
    Position *position,
    Position *foot_velocity,
    float jacobian[3][3]);

#ifdef __cplusplus
}
#endif

#endif /* KINEMATICS_H */
