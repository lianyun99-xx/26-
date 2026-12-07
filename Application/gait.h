#ifndef APPLICATION_GAIT_H
#define APPLICATION_GAIT_H

#include <stdbool.h>
#include <stdint.h>

#include "kinematics.h"
#include "leg.h"
#include "motor6014.h"
#include "vmc.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    GAIT_DIRECTION_BACKWARD = -1,
    GAIT_DIRECTION_FORWARD = 1
} Gait_Direction_t;

typedef struct {
    uint8_t leg_number;
    UART_HandleTypeDef *uart;
    uint8_t thigh_id;
    uint8_t calf_id;
    uint8_t hip_id;
    Position center_position;
    uint32_t period_ms;
    float step_length_m;
    float step_height_m;
    float duty_cycle;
    Gait_Direction_t direction;
    float kp; /* 6014 rotor position gain. */
    float kd; /* 6014 rotor velocity gain. */
    bool timeout_enable;
    float vmc_force_scale; /* Scale the Cartesian VMC torque contribution. */
    float max_feedforward_nm; /* Peak rotor-shaft feedforward across the leg. */
    /* Stance and swing Cartesian impedance gains and optional force biases. */
    VMC_ImpedanceConfig_t stance_impedance;
    VMC_ImpedanceConfig_t swing_impedance;
} Gait_Config_t;

/* Fill config with the default walking parameters and the supplied leg's
 * binding and measured foot position. Refresh the position before calling.
 * An invalid position leaves the center unset and Gait_Start() rejects it. */
void Gait_GetDefaultConfig(Gait_Config_t *config, const Leg *binding);

/* Start a configured cycloid gait. Parameters are copied by value. The first
 * valid steps hold center_position until the measured position is within the
 * center tolerance, then move backward by half a step and enter the cycle. */
bool Gait_Start(const Gait_Config_t *config);

/* Stop generating new gait commands. */
void Gait_Stop(void);

bool Gait_IsRunning(void);

/* Call periodically from an application/control task. now_ms is HAL_GetTick().
 * This updates the Cartesian target held by the continuous VMC controller.
 * Call Control_VMC_TaskStep() in the same control period to calculate and
 * cache the motor commands. */
bool Gait_TaskStep(const Motor6014_State_t *motors, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATION_GAIT_H */
