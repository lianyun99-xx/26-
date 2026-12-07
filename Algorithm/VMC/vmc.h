#ifndef ALGORITHM_VMC_VMC_H
#define ALGORITHM_VMC_VMC_H

#include "kinematics.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    Position kp;
    Position kd;
    Position bias;
} VMC_ImpedanceConfig_t;

bool VMC_IsValidImpedanceConfig(const VMC_ImpedanceConfig_t *config);

/* Build a Cartesian impedance force. Position gains use N/m and velocity
 * gains use N.s/m. bias is a configured Cartesian feedforward force in N. */
bool VMC_ComputeImpedanceForce(
    Position target_position,
    Position measured_position,
    Position target_velocity,
    Position measured_velocity,
    const VMC_ImpedanceConfig_t *config,
    Position *force);

/* Convert force applied to the leg at the foot into rotor-shaft feedforward
 * torques. Force uses N, torque uses N.m. Jacobian rows are foot x/y/z and
 * columns are thigh/calf/hip rotor angles. */
bool VMC_ForceToRotorTorque(
    const float jacobian[3][3],
    Position force,
    JointPositions_t *feedforward_torque);

/* Solve J * rotor_velocity = foot_velocity for a nonsingular 3-by-3 J. */
bool VMC_FootVelocityToRotorVelocity(
    const float jacobian[3][3],
    Position foot_velocity,
    JointPositions_t *rotor_velocity);

#ifdef __cplusplus
}
#endif

#endif /* ALGORITHM_VMC_VMC_H */
