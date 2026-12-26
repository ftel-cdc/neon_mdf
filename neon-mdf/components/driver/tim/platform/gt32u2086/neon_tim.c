/**
 * @file neon_tim.c
 * @brief GT32U2086 two-channel hardware timer driver implementation.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "tim/neon_tim.h"
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include "tim/platform/gt32u2086/gt32u2086_tim_core.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define TIM_INSTANCE_COUNT 10U
#define TIM_CTRL_FIELDS_MASK                                                                                           \
    (TIM_CTRL_CH0_TIMER_MODE_Msk | TIM_CTRL_CH0_DIRECTION_Msk | TIM_CTRL_CH0_UPDATE_DIS_Msk |                          \
     TIM_CTRL_CH0_AUTO_RELOAD_Msk | TIM_CTRL_CH0_CC1_EN_Msk | TIM_CTRL_CH0_CC2_EN_Msk | TIM_CTRL_CH0_CC3_EN_Msk |      \
     TIM_CTRL_CH0_CC4_EN_Msk | TIM_CTRL_CH0_ONE_PULSE_Msk | TIM_CTRL_CH0_CENTER_ALIGN_Msk)

/* Verify 1:1 bit alignment between public interrupt/flag masks and hardware INTR_EN/STT bits. */
_Static_assert(NEON_TIM_INTERRUPT_UPDATE == TIM_INTR_EN_CH0_UP_INTR_EN_Msk, "TIM UPDATE IRQ bit mismatch");
_Static_assert(NEON_TIM_INTERRUPT_CC1 == TIM_INTR_EN_CH0_CC1_INTR_EN_Msk, "TIM CC1 IRQ bit mismatch");
_Static_assert(NEON_TIM_INTERRUPT_CC2 == TIM_INTR_EN_CH0_CC2_INTR_EN_Msk, "TIM CC2 IRQ bit mismatch");
_Static_assert(NEON_TIM_INTERRUPT_CC3 == TIM_INTR_EN_CH0_CC3_INTR_EN_Msk, "TIM CC3 IRQ bit mismatch");
_Static_assert(NEON_TIM_INTERRUPT_CC4 == TIM_INTR_EN_CH0_CC4_INTR_EN_Msk, "TIM CC4 IRQ bit mismatch");
_Static_assert(NEON_TIM_INTERRUPT_BREAK == TIM_INTR_EN_CH0_BREAK_INTR_EN_Msk, "TIM BREAK IRQ bit mismatch");
_Static_assert(NEON_TIM_FLAG_UPDATE == TIM_STT_CH0_UP_FLAG_Msk, "TIM UPDATE flag bit mismatch");
_Static_assert(NEON_TIM_FLAG_CC1 == TIM_STT_CH0_CC1_FLAG_Msk, "TIM CC1 flag bit mismatch");
_Static_assert(NEON_TIM_FLAG_CC2 == TIM_STT_CH0_CC2_FLAG_Msk, "TIM CC2 flag bit mismatch");
_Static_assert(NEON_TIM_FLAG_CC3 == TIM_STT_CH0_CC3_FLAG_Msk, "TIM CC3 flag bit mismatch");
_Static_assert(NEON_TIM_FLAG_CC4 == TIM_STT_CH0_CC4_FLAG_Msk, "TIM CC4 flag bit mismatch");
_Static_assert(NEON_TIM_FLAG_BREAK == TIM_STT_CH0_BREAK_FLAG_Msk, "TIM BREAK flag bit mismatch");

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef struct {
    TIM_TypeDef *instance;
    neon_crm_peripheral_t crm_peripheral;
    IRQn_Type irqn;
} gt32u2086_tim_desc_t;

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static const gt32u2086_tim_desc_t tim_descriptors[TIM_INSTANCE_COUNT] = {
    {TIM0, NEON_CRM_PERIPHERAL_TIMER0, TIM0_IRQn},
    {TIM1, NEON_CRM_PERIPHERAL_TIMER1, TIM1_IRQn},
    {TIM2, NEON_CRM_PERIPHERAL_TIMER2, TIM2_3_IRQn},
    {TIM3, NEON_CRM_PERIPHERAL_TIMER3, TIM2_3_IRQn},
    {TIM4, NEON_CRM_PERIPHERAL_TIMER4, TIM4_5_IRQn},
    {TIM5, NEON_CRM_PERIPHERAL_TIMER5, TIM4_5_IRQn},
    {TIM6, NEON_CRM_PERIPHERAL_TIMER6, TIM6_7_IRQn},
    {TIM7, NEON_CRM_PERIPHERAL_TIMER7, TIM6_7_IRQn},
    {PWM0, NEON_CRM_PERIPHERAL_PWM0, PWM0_IRQn},
    {PWM1, NEON_CRM_PERIPHERAL_PWM1, PWM1_IRQn},
};

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static const gt32u2086_tim_desc_t *tim_find_desc(const TIM_TypeDef *instance);
static uint32_t tim_is_valid_compare_channel(uint8_t compare_channel);
static uint32_t tim_is_valid_mask(uint32_t mask, uint32_t allow_empty);
static uint32_t tim_compare_enable_mask(uint8_t compare_channel);
static neon_status_t tim_validate_runtime(const TIM_TypeDef *instance, uint8_t channel, uint32_t require_owner);
static neon_status_t tim_validate_stopped(TIM_TypeDef *instance, uint8_t channel);
static neon_status_t tim_validate_config(const neon_tim_config_t *config);
static neon_status_t tim_set_control_bit(TIM_TypeDef *instance, uint8_t channel, uint32_t mask, uint32_t enabled,
                                         uint32_t require_stopped);
static neon_status_t tim_get_control_bit(TIM_TypeDef *instance, uint8_t channel, uint32_t mask, uint32_t *enabled);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/
/** @copydoc neon_tim_get_default_config */
void neon_tim_get_default_config(neon_tim_config_t *config) {
    if (config == NULL) {
        return;
    }
    config->prescaler = 0U;
    config->auto_reload = 0U;
    config->mode = NEON_TIM_MODE_DISABLE;
    config->counter_mode = NEON_TIM_COUNTERMODE_UP;
    config->auto_reload_mode = NEON_TIM_AUTORELOAD_DISABLE;
    config->interrupts = 0U;
}

/** @copydoc neon_tim_init */
neon_status_t neon_tim_init(TIM_TypeDef *instance, uint8_t channel, const neon_tim_config_t *init) {
    const gt32u2086_tim_desc_t *desc = tim_find_desc(instance);
    if (desc == NULL || channel > NEON_TIM_CHANNEL_1) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_config(init);
    if (status != NEON_OK) {
        return status;
    }

    status = gt32u2086_tim_claim(instance, channel, GT32U2086_TIM_OWNER_TIM);
    if (status != NEON_OK) {
        return status;
    }

    status = neon_crm_peripheral_clock_enable(desc->crm_peripheral);
    if (status == NEON_OK) {
        /* Release reset without pulsing so the sibling channel is not disturbed. */
        status = neon_crm_peripheral_release_reset(desc->crm_peripheral);
    }
    if (status != NEON_OK) {
        gt32u2086_tim_release(instance, channel, GT32U2086_TIM_OWNER_TIM);
        return status;
    }

    uint32_t control_value = 0U;
    if (init->counter_mode == NEON_TIM_COUNTERMODE_DOWN) {
        control_value |= TIM_CTRL_CH0_DIRECTION_Msk;
    }
    if (init->auto_reload_mode == NEON_TIM_AUTORELOAD_ENABLE) {
        control_value |= TIM_CTRL_CH0_AUTO_RELOAD_Msk;
    }

    volatile uint32_t *control = gt32u2086_tim_ctrl_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    uint32_t reserved = *control & ~TIM_CTRL_FIELDS_MASK;
    *control = reserved;
    *gt32u2086_tim_intr_reg(instance, channel) = 0U;
    *gt32u2086_tim_prsc_reg(instance, channel) = init->prescaler;
    *gt32u2086_tim_chl_reg(instance, channel) = init->auto_reload;
    for (uint8_t cc = NEON_TIM_COMPARE_1; cc <= NEON_TIM_COMPARE_4; ++cc) {
        *gt32u2086_tim_ccr_reg(instance, channel, cc) = 0xFFFFFFFFU;
    }
    *control = reserved | (control_value & TIM_CTRL_FIELDS_MASK);
    *gt32u2086_tim_intr_reg(instance, channel) = init->interrupts & NEON_TIM_INTERRUPT_ALL;
    if (init->mode == NEON_TIM_MODE_NORMAL) {
        *control = reserved | ((control_value | ((uint32_t)NEON_TIM_MODE_NORMAL << TIM_CTRL_CH0_TIMER_MODE_Pos)) &
                               TIM_CTRL_FIELDS_MASK);
    }
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_tim_deinit */
neon_status_t neon_tim_deinit(TIM_TypeDef *instance, uint8_t channel) {
    const gt32u2086_tim_desc_t *desc = tim_find_desc(instance);
    if (desc == NULL || channel > NEON_TIM_CHANNEL_1) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = gt32u2086_tim_check_owner(instance, channel, GT32U2086_TIM_OWNER_TIM);
    if (status != NEON_OK) {
        return status;
    }

    if (gt32u2086_tim_is_clock_ready(desc->crm_peripheral) != 0U) {
        uint32_t primask = neon_irq_save();
        *gt32u2086_tim_intr_reg(instance, channel) = 0U;
        *gt32u2086_tim_ctrl_reg(instance, channel) &= ~TIM_CTRL_FIELDS_MASK;
        *gt32u2086_tim_prsc_reg(instance, channel) = 0U;
        *gt32u2086_tim_chl_reg(instance, channel) = 0U;
        for (uint8_t cc = NEON_TIM_COMPARE_1; cc <= NEON_TIM_COMPARE_4; ++cc) {
            *gt32u2086_tim_ccr_reg(instance, channel, cc) = 0xFFFFFFFFU;
        }
        neon_irq_restore(primask);
    }

    gt32u2086_tim_release(instance, channel, GT32U2086_TIM_OWNER_TIM);
    return NEON_OK;
}

/** @copydoc neon_tim_start */
neon_status_t neon_tim_start(TIM_TypeDef *instance, uint8_t channel) {
    return neon_tim_set_mode(instance, channel, NEON_TIM_MODE_NORMAL);
}

/** @copydoc neon_tim_stop */
neon_status_t neon_tim_stop(TIM_TypeDef *instance, uint8_t channel) {
    return neon_tim_set_mode(instance, channel, NEON_TIM_MODE_DISABLE);
}

/** @copydoc neon_tim_set_mode */
neon_status_t neon_tim_set_mode(TIM_TypeDef *instance, uint8_t channel, neon_tim_mode_t mode) {
    if (mode != NEON_TIM_MODE_DISABLE && mode != NEON_TIM_MODE_NORMAL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_runtime(instance, channel, 1U);
    if (status != NEON_OK) {
        return status;
    }

    volatile uint32_t *ctrl = gt32u2086_tim_ctrl_reg(instance, channel);
    volatile uint32_t *chl = gt32u2086_tim_chl_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    uint32_t reg_val = *ctrl;
    if (mode == NEON_TIM_MODE_NORMAL && (reg_val & TIM_CTRL_CH0_TIMER_MODE_Msk) == 0U) {
        /* Re-latch CHL while disabled so down-counting starts cleanly from the reload value. */
        uint32_t reload = *chl;
        *chl = reload;
    }
    *ctrl = (reg_val & ~TIM_CTRL_CH0_TIMER_MODE_Msk) |
            (((uint32_t)mode << TIM_CTRL_CH0_TIMER_MODE_Pos) & TIM_CTRL_CH0_TIMER_MODE_Msk);
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_tim_get_mode */
neon_status_t neon_tim_get_mode(TIM_TypeDef *instance, uint8_t channel, neon_tim_mode_t *mode) {
    if (mode == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_runtime(instance, channel, 0U);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t value = *gt32u2086_tim_ctrl_reg(instance, channel);
    *mode = (neon_tim_mode_t)((value & TIM_CTRL_CH0_TIMER_MODE_Msk) >> TIM_CTRL_CH0_TIMER_MODE_Pos);
    return NEON_OK;
}

/** @copydoc neon_tim_is_running */
neon_status_t neon_tim_is_running(TIM_TypeDef *instance, uint8_t channel, uint32_t *running) {
    if (running == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_runtime(instance, channel, 0U);
    if (status != NEON_OK) {
        return status;
    }
    *running = ((*gt32u2086_tim_ctrl_reg(instance, channel) & TIM_CTRL_CH0_TIMER_MODE_Msk) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_tim_set_prescaler */
neon_status_t neon_tim_set_prescaler(TIM_TypeDef *instance, uint8_t channel, uint32_t value) {
    neon_status_t status = tim_validate_stopped(instance, channel);
    if (status != NEON_OK) {
        return status;
    }
    *gt32u2086_tim_prsc_reg(instance, channel) = value;
    return NEON_OK;
}

/** @copydoc neon_tim_get_prescaler */
neon_status_t neon_tim_get_prescaler(TIM_TypeDef *instance, uint8_t channel, uint32_t *value) {
    if (value == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_runtime(instance, channel, 0U);
    if (status != NEON_OK) {
        return status;
    }
    *value = *gt32u2086_tim_prsc_reg(instance, channel);
    return NEON_OK;
}

/** @copydoc neon_tim_set_auto_reload */
neon_status_t neon_tim_set_auto_reload(TIM_TypeDef *instance, uint8_t channel, uint32_t value) {
    neon_status_t status = tim_validate_runtime(instance, channel, 1U);
    if (status != NEON_OK) {
        return status;
    }
    *gt32u2086_tim_chl_reg(instance, channel) = value;
    return NEON_OK;
}

/** @copydoc neon_tim_get_auto_reload */
neon_status_t neon_tim_get_auto_reload(TIM_TypeDef *instance, uint8_t channel, uint32_t *value) {
    if (value == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_runtime(instance, channel, 0U);
    if (status != NEON_OK) {
        return status;
    }
    *value = *gt32u2086_tim_chl_reg(instance, channel);
    return NEON_OK;
}

/** @copydoc neon_tim_get_counter */
neon_status_t neon_tim_get_counter(TIM_TypeDef *instance, uint8_t channel, uint32_t *value) {
    if (value == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_runtime(instance, channel, 0U);
    if (status != NEON_OK) {
        return status;
    }
    *value = *gt32u2086_tim_cnt_reg(instance, channel);
    return NEON_OK;
}

/** @copydoc neon_tim_set_counter_mode */
neon_status_t neon_tim_set_counter_mode(TIM_TypeDef *instance, uint8_t channel, neon_tim_counter_mode_t mode) {
    if (mode != NEON_TIM_COUNTERMODE_UP && mode != NEON_TIM_COUNTERMODE_DOWN) {
        return NEON_INVALID_PARAM;
    }
    return tim_set_control_bit(instance, channel, TIM_CTRL_CH0_DIRECTION_Msk,
                               (mode == NEON_TIM_COUNTERMODE_DOWN) ? 1U : 0U, 1U);
}

/** @copydoc neon_tim_get_counter_mode */
neon_status_t neon_tim_get_counter_mode(TIM_TypeDef *instance, uint8_t channel, neon_tim_counter_mode_t *mode) {
    if (mode == NULL) {
        return NEON_INVALID_PARAM;
    }
    uint32_t down = 0U;
    neon_status_t status = tim_get_control_bit(instance, channel, TIM_CTRL_CH0_DIRECTION_Msk, &down);
    if (status == NEON_OK) {
        *mode = (down != 0U) ? NEON_TIM_COUNTERMODE_DOWN : NEON_TIM_COUNTERMODE_UP;
    }
    return status;
}

/** @copydoc neon_tim_enable_update_event */
neon_status_t neon_tim_enable_update_event(TIM_TypeDef *instance, uint8_t channel) {
    /* UPDATE_DIS is active-high: 0 enables update events. */
    return tim_set_control_bit(instance, channel, TIM_CTRL_CH0_UPDATE_DIS_Msk, 0U, 0U);
}

/** @copydoc neon_tim_disable_update_event */
neon_status_t neon_tim_disable_update_event(TIM_TypeDef *instance, uint8_t channel) {
    return tim_set_control_bit(instance, channel, TIM_CTRL_CH0_UPDATE_DIS_Msk, 1U, 0U);
}

/** @copydoc neon_tim_is_update_event_enabled */
neon_status_t neon_tim_is_update_event_enabled(TIM_TypeDef *instance, uint8_t channel, uint32_t *enabled) {
    if (enabled == NULL) {
        return NEON_INVALID_PARAM;
    }
    uint32_t disabled = 0U;
    neon_status_t status = tim_get_control_bit(instance, channel, TIM_CTRL_CH0_UPDATE_DIS_Msk, &disabled);
    if (status == NEON_OK) {
        *enabled = (disabled == 0U) ? 1U : 0U;
    }
    return status;
}

/** @copydoc neon_tim_enable_auto_reload */
neon_status_t neon_tim_enable_auto_reload(TIM_TypeDef *instance, uint8_t channel) {
    return tim_set_control_bit(instance, channel, TIM_CTRL_CH0_AUTO_RELOAD_Msk, 1U, 0U);
}

/** @copydoc neon_tim_disable_auto_reload */
neon_status_t neon_tim_disable_auto_reload(TIM_TypeDef *instance, uint8_t channel) {
    return tim_set_control_bit(instance, channel, TIM_CTRL_CH0_AUTO_RELOAD_Msk, 0U, 0U);
}

/** @copydoc neon_tim_is_auto_reload_enabled */
neon_status_t neon_tim_is_auto_reload_enabled(TIM_TypeDef *instance, uint8_t channel, uint32_t *enabled) {
    return tim_get_control_bit(instance, channel, TIM_CTRL_CH0_AUTO_RELOAD_Msk, enabled);
}

/** @copydoc neon_tim_set_compare_value */
neon_status_t neon_tim_set_compare_value(TIM_TypeDef *instance, uint8_t channel, uint8_t compare_channel,
                                         uint32_t value) {
    if (tim_is_valid_compare_channel(compare_channel) == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_stopped(instance, channel);
    if (status != NEON_OK) {
        return status;
    }
    *gt32u2086_tim_ccr_reg(instance, channel, compare_channel) = value;
    return NEON_OK;
}

/** @copydoc neon_tim_get_compare_value */
neon_status_t neon_tim_get_compare_value(TIM_TypeDef *instance, uint8_t channel, uint8_t compare_channel,
                                         uint32_t *value) {
    if (tim_is_valid_compare_channel(compare_channel) == 0U || value == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_runtime(instance, channel, 0U);
    if (status != NEON_OK) {
        return status;
    }
    *value = *gt32u2086_tim_ccr_reg(instance, channel, compare_channel);
    return NEON_OK;
}

/** @copydoc neon_tim_enable_compare_channel */
neon_status_t neon_tim_enable_compare_channel(TIM_TypeDef *instance, uint8_t channel, uint8_t compare_channel) {
    if (tim_is_valid_compare_channel(compare_channel) == 0U) {
        return NEON_INVALID_PARAM;
    }
    return tim_set_control_bit(instance, channel, tim_compare_enable_mask(compare_channel), 1U, 1U);
}

/** @copydoc neon_tim_disable_compare_channel */
neon_status_t neon_tim_disable_compare_channel(TIM_TypeDef *instance, uint8_t channel, uint8_t compare_channel) {
    if (tim_is_valid_compare_channel(compare_channel) == 0U) {
        return NEON_INVALID_PARAM;
    }
    return tim_set_control_bit(instance, channel, tim_compare_enable_mask(compare_channel), 0U, 1U);
}

/** @copydoc neon_tim_is_compare_channel_enabled */
neon_status_t neon_tim_is_compare_channel_enabled(TIM_TypeDef *instance, uint8_t channel, uint8_t compare_channel,
                                                  uint32_t *enabled) {
    if (tim_is_valid_compare_channel(compare_channel) == 0U) {
        return NEON_INVALID_PARAM;
    }
    return tim_get_control_bit(instance, channel, tim_compare_enable_mask(compare_channel), enabled);
}

/** @copydoc neon_tim_enable_interrupt */
neon_status_t neon_tim_enable_interrupt(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts) {
    if (tim_is_valid_mask(interrupts, 0U) == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_runtime(instance, channel, 1U);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *reg = gt32u2086_tim_intr_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    *reg |= interrupts;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_tim_disable_interrupt */
neon_status_t neon_tim_disable_interrupt(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts) {
    if (tim_is_valid_mask(interrupts, 0U) == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_runtime(instance, channel, 1U);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *reg = gt32u2086_tim_intr_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    *reg &= ~interrupts;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_tim_is_interrupt_enabled */
neon_status_t neon_tim_is_interrupt_enabled(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts,
                                            uint32_t *enabled) {
    if (tim_is_valid_mask(interrupts, 0U) == 0U || enabled == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_runtime(instance, channel, 0U);
    if (status != NEON_OK) {
        return status;
    }
    *enabled = ((*gt32u2086_tim_intr_reg(instance, channel) & interrupts) == interrupts) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_tim_get_active_flags */
neon_status_t neon_tim_get_active_flags(TIM_TypeDef *instance, uint8_t channel, uint32_t *flags) {
    if (flags == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_runtime(instance, channel, 0U);
    if (status != NEON_OK) {
        return status;
    }
    /* STT reports live event levels; reading does not clear them. */
    *flags = *gt32u2086_tim_stt_reg(instance, channel) & NEON_TIM_FLAG_ALL;
    return NEON_OK;
}

/** @copydoc neon_tim_is_active_flag */
neon_status_t neon_tim_is_active_flag(TIM_TypeDef *instance, uint8_t channel, uint32_t flags, uint32_t *active) {
    if (tim_is_valid_mask(flags, 0U) == 0U || active == NULL) {
        return NEON_INVALID_PARAM;
    }
    uint32_t active_flags = 0U;
    neon_status_t status = neon_tim_get_active_flags(instance, channel, &active_flags);
    if (status == NEON_OK) {
        *active = ((active_flags & flags) == flags) ? 1U : 0U;
    }
    return status;
}

/** @copydoc neon_tim_get_pending_interrupts */
neon_status_t neon_tim_get_pending_interrupts(TIM_TypeDef *instance, uint8_t channel, uint32_t *pending) {
    const gt32u2086_tim_desc_t *desc = tim_find_desc(instance);
    if (desc == NULL || channel > NEON_TIM_CHANNEL_1 || pending == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_tim_is_clock_ready(desc->crm_peripheral) == 0U) {
        *pending = 0U;
        return NEON_OK;
    }
    uint32_t stt = *gt32u2086_tim_stt_reg(instance, channel);
    uint32_t en = *gt32u2086_tim_intr_reg(instance, channel);
    *pending = stt & en & NEON_TIM_FLAG_ALL;
    return NEON_OK;
}

/** @copydoc neon_tim_get_shared_irq_status */
neon_status_t neon_tim_get_shared_irq_status(TIM_TypeDef *first, TIM_TypeDef *second,
                                             neon_tim_shared_irq_status_t *status) {
    if (status == NULL) {
        return NEON_INVALID_PARAM;
    }
    uint32_t valid_pair = ((first == TIM2 && second == TIM3) || (first == TIM4 && second == TIM5) ||
                           (first == TIM6 && second == TIM7))
                              ? 1U
                              : 0U;
    if (valid_pair == 0U) {
        return NEON_INVALID_PARAM;
    }

    (void)neon_tim_get_pending_interrupts(first, NEON_TIM_CHANNEL_0, &status->first_ch0_flags);
    (void)neon_tim_get_pending_interrupts(first, NEON_TIM_CHANNEL_1, &status->first_ch1_flags);
    (void)neon_tim_get_pending_interrupts(second, NEON_TIM_CHANNEL_0, &status->second_ch0_flags);
    (void)neon_tim_get_pending_interrupts(second, NEON_TIM_CHANNEL_1, &status->second_ch1_flags);
    return NEON_OK;
}

/** @copydoc neon_tim_get_irqn */
neon_status_t neon_tim_get_irqn(const TIM_TypeDef *instance, IRQn_Type *irqn) {
    const gt32u2086_tim_desc_t *desc = tim_find_desc(instance);
    if (desc == NULL || irqn == NULL) {
        return NEON_INVALID_PARAM;
    }
    *irqn = desc->irqn;
    return NEON_OK;
}

/** @copydoc neon_tim_enable_standby_wakeup */
neon_status_t neon_tim_enable_standby_wakeup(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts) {
    if (tim_find_desc(instance) == NULL || channel > NEON_TIM_CHANNEL_1 || tim_is_valid_mask(interrupts, 0U) == 0U) {
        return NEON_INVALID_PARAM;
    }
    if (instance != TIM0) {
        return NEON_NOT_SUPPORTED;
    }
    neon_status_t status = neon_tim_enable_interrupt(instance, channel, interrupts);
    if (status != NEON_OK) {
        return status;
    }
    NVIC_EnableIRQ(TIM0_IRQn);
    return NEON_OK;
}

/** @copydoc neon_tim_get_clock_status */
neon_status_t neon_tim_get_clock_status(TIM_TypeDef *instance, neon_tim_clock_status_t *status) {
    const gt32u2086_tim_desc_t *desc = tim_find_desc(instance);
    if (desc == NULL || status == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_tim_is_clock_ready(desc->crm_peripheral) == 0U) {
        return NEON_ERROR;
    }
    uint32_t value = instance->CLKS;
    status->clock_failure = ((value & TIM_CLKS_CLK_FAILURE_Msk) != 0U) ? 1U : 0U;
    status->failed_command =
        ((value & TIM_CLKS_CMD_FAILURE_Msk) != 0U) ? NEON_TIM_FAILED_COMMAND_READ : NEON_TIM_FAILED_COMMAND_WRITE;
    status->failure_address = (uint16_t)((value & TIM_CLKS_ADDR_FAILURE_Msk) >> TIM_CLKS_ADDR_FAILURE_Pos);
    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/
static const gt32u2086_tim_desc_t *tim_find_desc(const TIM_TypeDef *instance) {
    for (uint32_t i = 0U; i < TIM_INSTANCE_COUNT; ++i) {
        if (tim_descriptors[i].instance == instance) {
            return &tim_descriptors[i];
        }
    }
    return NULL;
}

static uint32_t tim_is_valid_compare_channel(uint8_t compare_channel) {
    return (compare_channel >= NEON_TIM_COMPARE_1 && compare_channel <= NEON_TIM_COMPARE_4) ? 1U : 0U;
}

static uint32_t tim_is_valid_mask(uint32_t mask, uint32_t allow_empty) {
    if ((allow_empty == 0U && mask == 0U) || (mask & ~(uint32_t)NEON_TIM_INTERRUPT_ALL) != 0U) {
        return 0U;
    }
    return 1U;
}

static uint32_t tim_compare_enable_mask(uint8_t compare_channel) {
    switch (compare_channel) {
        case NEON_TIM_COMPARE_2:
            return TIM_CTRL_CH0_CC2_EN_Msk;
        case NEON_TIM_COMPARE_3:
            return TIM_CTRL_CH0_CC3_EN_Msk;
        case NEON_TIM_COMPARE_4:
            return TIM_CTRL_CH0_CC4_EN_Msk;
        default:
            return TIM_CTRL_CH0_CC1_EN_Msk;
    }
}

static neon_status_t tim_validate_runtime(const TIM_TypeDef *instance, uint8_t channel, uint32_t require_owner) {
    const gt32u2086_tim_desc_t *desc = tim_find_desc(instance);
    if (desc == NULL || channel > NEON_TIM_CHANNEL_1) {
        return NEON_INVALID_PARAM;
    }
    if (require_owner != 0U) {
        neon_status_t owner_status = gt32u2086_tim_check_owner(instance, channel, GT32U2086_TIM_OWNER_TIM);
        if (owner_status != NEON_OK) {
            return owner_status;
        }
    }
    if (gt32u2086_tim_is_clock_ready(desc->crm_peripheral) == 0U) {
        return NEON_ERROR;
    }
    return NEON_OK;
}

static neon_status_t tim_validate_stopped(TIM_TypeDef *instance, uint8_t channel) {
    neon_status_t status = tim_validate_runtime(instance, channel, 1U);
    if (status != NEON_OK) {
        return status;
    }
    if ((*gt32u2086_tim_ctrl_reg(instance, channel) & TIM_CTRL_CH0_TIMER_MODE_Msk) != 0U) {
        return NEON_BUSY;
    }
    return NEON_OK;
}

static neon_status_t tim_validate_config(const neon_tim_config_t *config) {
    if (config == NULL) {
        return NEON_INVALID_PARAM;
    }
    if ((config->mode != NEON_TIM_MODE_DISABLE && config->mode != NEON_TIM_MODE_NORMAL) ||
        (config->counter_mode != NEON_TIM_COUNTERMODE_UP && config->counter_mode != NEON_TIM_COUNTERMODE_DOWN) ||
        (config->auto_reload_mode != NEON_TIM_AUTORELOAD_DISABLE &&
         config->auto_reload_mode != NEON_TIM_AUTORELOAD_ENABLE) ||
        tim_is_valid_mask(config->interrupts, 1U) == 0U) {
        return NEON_INVALID_PARAM;
    }
    return NEON_OK;
}

static neon_status_t tim_set_control_bit(TIM_TypeDef *instance, uint8_t channel, uint32_t mask, uint32_t enabled,
                                         uint32_t require_stopped) {
    neon_status_t status =
        (require_stopped != 0U) ? tim_validate_stopped(instance, channel) : tim_validate_runtime(instance, channel, 1U);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *reg = gt32u2086_tim_ctrl_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    if (require_stopped != 0U && (*reg & TIM_CTRL_CH0_TIMER_MODE_Msk) != 0U) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    if (enabled != 0U) {
        *reg |= mask;
    } else {
        *reg &= ~mask;
    }
    neon_irq_restore(primask);
    return NEON_OK;
}

static neon_status_t tim_get_control_bit(TIM_TypeDef *instance, uint8_t channel, uint32_t mask, uint32_t *enabled) {
    if (enabled == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = tim_validate_runtime(instance, channel, 0U);
    if (status != NEON_OK) {
        return status;
    }
    *enabled = ((*gt32u2086_tim_ctrl_reg(instance, channel) & mask) != 0U) ? 1U : 0U;
    return NEON_OK;
}
