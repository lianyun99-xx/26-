#ifndef ALGORITHM_CONTROL_CONTROL_H
#define ALGORITHM_CONTROL_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "kinematics.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Set the Cartesian target and target velocity held by the continuous VMC. */
bool Control_SetFootTarget(
    uint8_t leg_number, Position target, Position target_velocity);

/* Recompute VMC and update the cached 6014 commands for every active leg.
 * Call this from the control task at a fixed period. The motor-send task can
 * then transmit the cached commands independently. */
bool Control_VMC_TaskStep(
    const Motor6014_State_t *motors, uint32_t now_ms);

/* Transmit the valid commands produced by Control_VMC_TaskStep(). */
void Control_SendActiveCommands(void);

/*
 * Move one leg's foot along a straight Cartesian line.
 *
 * target is expressed in metres. The function reads the current position
 * from the Leg binding, interpolates at the control period, converts every
 * sample to rotor positions, computes Cartesian VMC impedance force and
 * feedforward torque, and updates the same command cache used by the
 * continuous VMC. duration_ms is the requested motion time in milliseconds.
 * The final target remains active after the function returns.
 */
bool Control_MoveFootLinear(
    uint8_t leg_number, Position target, uint32_t duration_ms);

#ifdef __cplusplus
}
#endif

#endif /* ALGORITHM_CONTROL_CONTROL_H */
