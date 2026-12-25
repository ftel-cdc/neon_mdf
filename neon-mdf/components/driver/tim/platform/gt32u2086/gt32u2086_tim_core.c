/**
 * @file gt32u2086_tim_core.c
 * @brief Shared timer/PWM channel ownership arbitration and CRM clock-readiness checks.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "tim/platform/gt32u2086/gt32u2086_tim_core.h"
#include "neon_arch.h"

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define GT32U2086_SHARED_TIM_COUNT 8U

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
/* TIM0, TIM1, TIM4..TIM7, PWM0, and PWM1 can each be used by either neon_tim or neon_pwm. */
static const TIM_TypeDef *const tim_shared_instances[GT32U2086_SHARED_TIM_COUNT] = {
    TIM0, TIM1, TIM4, TIM5, TIM6, TIM7, PWM0, PWM1,
};

static uint32_t tim_channel_owner[GT32U2086_SHARED_TIM_COUNT][2];

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/
static int32_t tim_shared_slot(const TIM_TypeDef *instance) {
    for (uint32_t i = 0U; i < GT32U2086_SHARED_TIM_COUNT; ++i) {
        if (tim_shared_instances[i] == instance) {
            return (int32_t)i;
        }
    }
    return -1;
}

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/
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

neon_status_t gt32u2086_tim_check_owner(const TIM_TypeDef *instance, uint8_t channel, gt32u2086_tim_owner_t owner) {
    if (channel > 1U || owner == GT32U2086_TIM_OWNER_NONE) {
        return NEON_INVALID_PARAM;
    }
    int32_t slot = tim_shared_slot(instance);
    if (slot < 0) {
        return NEON_OK;
    }
    uint32_t current = tim_channel_owner[slot][channel];
    if (current != GT32U2086_TIM_OWNER_NONE && current != (uint32_t)owner) {
        return NEON_BUSY;
    }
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

uint32_t gt32u2086_tim_is_clock_ready(neon_crm_peripheral_t peripheral) {
    uint32_t clock_enabled = 0U;
    uint32_t reset_asserted = 1U;
    if (neon_crm_is_peripheral_clock_enabled(peripheral, &clock_enabled) != NEON_OK || clock_enabled == 0U) {
        return 0U;
    }
    if (neon_crm_is_peripheral_reset_asserted(peripheral, &reset_asserted) != NEON_OK || reset_asserted != 0U) {
        return 0U;
    }
    return 1U;
}
