#ifndef MIDDLEWARE_LEG_H
#define MIDDLEWARE_LEG_H

#include <stdbool.h>
#include <stdint.h>

#include "kinematics.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LEG_COUNT 4U

typedef struct {
    uint8_t leg_number;
    uint8_t thigh_id;
    uint8_t calf_id;
    uint8_t hip_id;
    UART_HandleTypeDef *uart;
    Position position; /* Foot coordinates in meters. */
    bool position_valid; /* Validity at the last update. */
} Leg;

/* Hardware bindings use indices 1 through LEG_COUNT. */
extern Leg leg[LEG_COUNT + 1U];

/* Call once at startup after Motor_Init(). */
void Leg_Init(void);

/* Refresh position from feedback up to 20 ms old. Failure for a valid leg
 * index clears position_valid and sets all coordinates to NAN. */
bool Leg_UpdatePosition(uint8_t leg_number);

#ifdef __cplusplus
}
#endif

#endif /* MIDDLEWARE_LEG_H */
