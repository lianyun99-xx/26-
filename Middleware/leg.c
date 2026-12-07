#include "leg.h"

#include <math.h>
#include <stddef.h>

#include "motor6014.h"
#include "usart.h"

Leg leg[LEG_COUNT + 1U];

static const Position invalid_position = {NAN, NAN, NAN};
static const uint32_t feedback_timeout_ms = 20U;

void Leg_Init(void)
{
    leg[1] = (Leg){
        .leg_number = 1U,
        .thigh_id = 1U, .calf_id = 2U, .hip_id = 3U,
        .uart = &huart3
    };
    leg[2] = (Leg){
        .leg_number = 2U,
        .thigh_id = 4U, .calf_id = 5U, .hip_id = 6U,
        .uart = NULL
    };
    leg[3] = (Leg){
        .leg_number = 3U,
        .thigh_id = 7U, .calf_id = 8U, .hip_id = 9U,
        .uart = NULL
    };
    leg[4] = (Leg){
        .leg_number = 4U,
        .thigh_id = 10U, .calf_id = 11U, .hip_id = 12U,
        .uart = NULL
    };

    for (size_t i = 1U; i <= LEG_COUNT; ++i) {
        leg[i].position = invalid_position;
        leg[i].position_valid = false;
    }
}

static bool HasFreshFeedback(const Leg *binding)
{
    const uint8_t ids[3] = {binding->thigh_id, binding->calf_id, binding->hip_id};
    uint32_t last_update_ms[3];

    for (size_t i = 0U; i < 3U; ++i) {
        Motor6014_Data_t feedback;
        if (Motor6014_GetDataSnapshot(ids[i], &feedback) != MOTOR6014_OK) {
            return false;
        }
        last_update_ms[i] = feedback.last_update_ms;
    }

    uint32_t now_ms = HAL_GetTick();
    for (size_t i = 0U; i < 3U; ++i) {
        if ((uint32_t)(now_ms - last_update_ms[i]) > feedback_timeout_ms) {
            return false;
        }
    }
    return true;
}

bool Leg_UpdatePosition(uint8_t leg_number)
{
    if (leg_number == 0U || leg_number > LEG_COUNT) {
        return false;
    }

    Leg *binding = &leg[leg_number];
    Position position = invalid_position;
    if (binding->uart != NULL && HasFreshFeedback(binding)) {
        position = Kinematics_Forward(binding->thigh_id, binding->calf_id,
                                      binding->hip_id, &motor6014);
    }

    bool valid = isfinite(position.x) && isfinite(position.y) && isfinite(position.z);
    binding->position = valid ? position : invalid_position;
    binding->position_valid = valid;
    return valid;
}
