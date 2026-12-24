/**
 * @file gt32u2086_tim_core.c
 * @brief Shared timer channel ownership arbitration between TIM and PWM drivers.
 */

#include "tim/platform/gt32u2086/gt32u2086_tim_core.h"
#include "neon_arch.h"

#define GT32U2086_SHARED_TIM_COUNT 6U

/* TIM0, TIM1, TIM4..TIM7 have external PWM outputs and can be used by either TIM or PWM. */
static uint32_t tim_channel_owner[GT32U2086_SHARED_TIM_COUNT][2];

static int32_t tim_shared_slot(const TIM_TypeDef *instance) {
    if (instance == TIM0) {
        return 0;
    }
    if (instance == TIM1) {
        return 1;
    }
    if (instance == TIM4) {
        return 2;
    }
    if (instance == TIM5) {
        return 3;
    }
    if (instance == TIM6) {
        return 4;
    }
    if (instance == TIM7) {
        return 5;
    }
    return -1;
}

neon_status_t gt32u2086_tim_claim(const TIM_TypeDef *instance, uint8_t channel, gt32u2086_tim_owner_t owner) {
    if (channel > 1U || owner == GT32U2086_TIM_OWNER_NONE) {
        return NEON_INVALID_PARAM;
    }
    int32_t slot = tim_shared_slot(instance);
    if (slot < 0) {
        return NEON_OK;
    }
    uint32_t saved = neon_irq_save();
    uint32_t current = tim_channel_owner[slot][channel];
    if (current != GT32U2086_TIM_OWNER_NONE && current != (uint32_t)owner) {
        neon_irq_restore(saved);
        return NEON_BUSY;
    }
    tim_channel_owner[slot][channel] = (uint32_t)owner;
    neon_irq_restore(saved);
    return NEON_OK;
}

void gt32u2086_tim_release(const TIM_TypeDef *instance, uint8_t channel, gt32u2086_tim_owner_t owner) {
    if (channel > 1U) {
        return;
    }
    int32_t slot = tim_shared_slot(instance);
    if (slot < 0) {
        return;
    }
    uint32_t saved = neon_irq_save();
    if (tim_channel_owner[slot][channel] == (uint32_t)owner) {
        tim_channel_owner[slot][channel] = GT32U2086_TIM_OWNER_NONE;
    }
    neon_irq_restore(saved);
}
