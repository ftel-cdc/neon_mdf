/**
 * @file gt32u2086_tim_core.c
 * @brief Shared TIM0 channel ownership arbitration between TIM and PWM drivers.
 */

#include "tim/platform/gt32u2086/gt32u2086_tim_core.h"
#include "neon_arch.h"

static uint32_t tim0_channel_owner[2];

neon_status_t gt32u2086_tim0_claim(uint8_t channel, gt32u2086_tim_owner_t owner) {
    if (channel > 1U || owner == GT32U2086_TIM_OWNER_NONE) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved = neon_irq_save();
    uint32_t current = tim0_channel_owner[channel];
    if (current != GT32U2086_TIM_OWNER_NONE && current != (uint32_t)owner) {
        neon_irq_restore(saved);
        return NEON_BUSY;
    }
    tim0_channel_owner[channel] = (uint32_t)owner;
    neon_irq_restore(saved);
    return NEON_OK;
}

void gt32u2086_tim0_release(uint8_t channel, gt32u2086_tim_owner_t owner) {
    if (channel > 1U) {
        return;
    }
    uint32_t saved = neon_irq_save();
    if (tim0_channel_owner[channel] == (uint32_t)owner) {
        tim0_channel_owner[channel] = GT32U2086_TIM_OWNER_NONE;
    }
    neon_irq_restore(saved);
}
