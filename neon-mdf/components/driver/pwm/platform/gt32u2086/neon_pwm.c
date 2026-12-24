/**
 * @file neon_pwm.c
 * @brief GT32U2086 two-channel PWM driver implementation.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "pwm/neon_pwm.h"
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include "syscsr/platform/gt32u2086/neon_syscsr_internal.h"
#include "tim/platform/gt32u2086/gt32u2086_tim_core.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define PWM_INSTANCE_COUNT 8U

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef struct {
    TIM_TypeDef *instance;
    neon_crm_peripheral_t crm_peripheral;
    gt32u2086_syscsr_pin_route_t route;
    uint32_t shares_jtag;
} gt32u2086_pwm_desc_t;

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static neon_pwm_mode_t pwm_mode[PWM_INSTANCE_COUNT][2];
static uint32_t pwm_initialized[PWM_INSTANCE_COUNT][2];
static gt32u2086_syscsr_pin_group_t pwm_pins[PWM_INSTANCE_COUNT];
static uint32_t pwm_auto_channels[PWM_INSTANCE_COUNT];
static uint32_t pwm_jtag_users;
static uint32_t pwm_jtag_was_enabled;

/* Product Package1 PWM routes (FU2 Spec v8.1 Table 14-1). */
static const gt32u2086_pwm_desc_t pwm_descriptors[PWM_INSTANCE_COUNT] = {
    {PWM0, NEON_CRM_PERIPHERAL_PWM0, {SYSCSR_PIN_72, SYSCSR_PIN_FUNCTION_PWM0}, 0U},
    {PWM1, NEON_CRM_PERIPHERAL_PWM1, {SYSCSR_PIN_73, SYSCSR_PIN_FUNCTION_PWM1}, 0U},
    {TIM0, NEON_CRM_PERIPHERAL_TIMER0, {SYSCSR_PIN_47, SYSCSR_PIN_FUNCTION_PWM_T0}, 0U},
    {TIM1, NEON_CRM_PERIPHERAL_TIMER1, {SYSCSR_PIN_48, SYSCSR_PIN_FUNCTION_PWM_T1}, 0U},
    {TIM4, NEON_CRM_PERIPHERAL_TIMER4, {SYSCSR_PIN_6, SYSCSR_PIN_FUNCTION_PWM_T4}, 1U},
    {TIM5, NEON_CRM_PERIPHERAL_TIMER5, {SYSCSR_PIN_10, SYSCSR_PIN_FUNCTION_PWM_T5}, 1U},
    {TIM6, NEON_CRM_PERIPHERAL_TIMER6, {SYSCSR_PIN_14, SYSCSR_PIN_FUNCTION_PWM_T6}, 0U},
    {TIM7, NEON_CRM_PERIPHERAL_TIMER7, {SYSCSR_PIN_15, SYSCSR_PIN_FUNCTION_PWM_T7}, 0U},
};

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/

static int32_t pwm_find_instance_index(const TIM_TypeDef *instance);
static uint8_t pwm_instance_index(const TIM_TypeDef *instance);
static uint8_t pwm_is_valid_instance(const TIM_TypeDef *instance);
static neon_status_t pwm_validate_access(const TIM_TypeDef *instance, uint8_t channel);
static uint32_t pwm_is_initialized(const TIM_TypeDef *instance, uint8_t channel);
static uint32_t pwm_interrupt_mask(uint32_t interrupts);
static neon_crm_peripheral_t pwm_crm_peripheral(const TIM_TypeDef *instance);
static neon_status_t pwm_claim_jtag_route(uint8_t index);
static void pwm_release_jtag_route(uint8_t index);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_pwm_get_default_config */
void neon_pwm_get_default_config(neon_pwm_config_t *config) {
    if (config == NULL) {
        return;
    }
    config->prescaler = 0U;
    config->period = 0xFFFFU;
    config->pulse = 0U;
    config->mode = NEON_PWM_MODE_0;
    config->counter_mode = NEON_PWM_COUNTERMODE_UP;
    config->one_pulse = 0U;
    config->center_aligned = 0U;
    config->interrupts = 0U;
    config->pin_config = NEON_PWM_PIN_CONFIG_AUTO;
}

/** @copydoc neon_pwm_init */
neon_status_t neon_pwm_init(TIM_TypeDef *instance, uint8_t channel, const neon_pwm_config_t *config) {
    if ((pwm_validate_access(instance, channel) != NEON_OK) || (config == NULL) || (config->period == 0U) ||
        (config->pulse > config->period) || ((config->mode != NEON_PWM_MODE_0) && (config->mode != NEON_PWM_MODE_1)) ||
        ((config->counter_mode != NEON_PWM_COUNTERMODE_UP) && (config->counter_mode != NEON_PWM_COUNTERMODE_DOWN)) ||
        (config->one_pulse > 1U) || (config->center_aligned > 1U) ||
        ((config->interrupts & ~NEON_PWM_INTERRUPT_ALL) != 0U) ||
        (uint32_t)config->pin_config > NEON_PWM_PIN_CONFIG_KEEP) {
        return NEON_INVALID_PARAM;
    }
    if (config->pin_config == NEON_PWM_PIN_CONFIG_AUTO && channel != NEON_PWM_CHANNEL_0) {
        return NEON_NOT_MAPPED;
    }

    uint8_t index = pwm_instance_index(instance);
    uint32_t was_initialized = pwm_initialized[index][channel];
    neon_status_t claim_status = gt32u2086_tim_claim(instance, channel, GT32U2086_TIM_OWNER_PWM);
    if (claim_status != NEON_OK) {
        return claim_status;
    }

    neon_crm_peripheral_t peripheral = pwm_crm_peripheral(instance);
    neon_status_t status = neon_crm_peripheral_clock_enable(peripheral);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_release_reset(peripheral);
    }
    if (status != NEON_OK) {
        if (was_initialized == 0U) {
            gt32u2086_tim_release(instance, channel, GT32U2086_TIM_OWNER_PWM);
        }
        return status;
    }

    /* CHL is the period boundary and CCR1 drives the PWM output. Keep mode zero
     * until Start so no partially configured waveform reaches the pin. */
    uint32_t control_value = TIM_CTRL_CH0_AUTO_RELOAD_Msk | TIM_CTRL_CH0_CC1_EN_Msk;
    if (config->counter_mode == NEON_PWM_COUNTERMODE_DOWN) {
        control_value |= TIM_CTRL_CH0_DIRECTION_Msk;
    }
    if (config->one_pulse != 0U) {
        control_value |= TIM_CTRL_CH0_ONE_PULSE_Msk;
    }
    if (config->center_aligned != 0U) {
        control_value |= TIM_CTRL_CH0_CENTER_ALIGN_Msk;
    }

    volatile uint32_t *control = gt32u2086_tim_ctrl_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    if (config->pin_config == NEON_PWM_PIN_CONFIG_AUTO) {
        status = pwm_claim_jtag_route(index);
        if (status == NEON_OK) {
            status = gt32u2086_syscsr_configure_pins(&pwm_pins[index], &pwm_descriptors[index].route, 1U, 0U);
            if (status != NEON_OK) {
                pwm_release_jtag_route(index);
            }
        }
        if (status != NEON_OK) {
            neon_irq_restore(primask);
            if (was_initialized == 0U) {
                gt32u2086_tim_release(instance, channel, GT32U2086_TIM_OWNER_PWM);
            }
            return status;
        }
        pwm_auto_channels[index] |= 1U << channel;
    } else {
        pwm_auto_channels[index] &= ~(1U << channel);
        if (pwm_auto_channels[index] == 0U) {
            gt32u2086_syscsr_release_pins(&pwm_pins[index]);
            pwm_release_jtag_route(index);
        }
    }
    *control = 0U;

    *gt32u2086_tim_intr_reg(instance, channel) = 0U;
    *gt32u2086_tim_prsc_reg(instance, channel) = config->prescaler;
    *gt32u2086_tim_chl_reg(instance, channel) = config->period;
    *gt32u2086_tim_ccr_reg(instance, channel, 1U) = config->pulse;
    for (uint8_t compare = 2U; compare <= 4U; ++compare) {
        *gt32u2086_tim_ccr_reg(instance, channel, compare) = 0xFFFFFFFFU;
    }
    *control = control_value;
    *gt32u2086_tim_intr_reg(instance, channel) = pwm_interrupt_mask(config->interrupts);
    pwm_mode[index][channel] = config->mode;
    pwm_initialized[index][channel] = 1U;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_deinit */
neon_status_t neon_pwm_deinit(TIM_TypeDef *instance, uint8_t channel) {
    if (pwm_validate_access(instance, channel) != NEON_OK) {
        return NEON_INVALID_PARAM;
    }
    neon_crm_peripheral_t peripheral = pwm_crm_peripheral(instance);
    neon_status_t status = neon_crm_peripheral_clock_enable(peripheral);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_release_reset(peripheral);
    }
    if (status != NEON_OK) {
        return status;
    }

    uint8_t index = pwm_instance_index(instance);
    uint32_t primask = neon_irq_save();
    *gt32u2086_tim_intr_reg(instance, channel) = 0U;
    *gt32u2086_tim_ctrl_reg(instance, channel) = 0U;
    *gt32u2086_tim_prsc_reg(instance, channel) = 0U;
    *gt32u2086_tim_chl_reg(instance, channel) = 0U;
    for (uint8_t compare = 1U; compare <= 4U; ++compare) {
        *gt32u2086_tim_ccr_reg(instance, channel, compare) = 0xFFFFFFFFU;
    }
    pwm_initialized[index][channel] = 0U;
    pwm_mode[index][channel] = NEON_PWM_MODE_0;
    pwm_auto_channels[index] &= ~(1U << channel);
    if (pwm_auto_channels[index] == 0U) {
        gt32u2086_syscsr_release_pins(&pwm_pins[index]);
        pwm_release_jtag_route(index);
    }
    neon_irq_restore(primask);

    gt32u2086_tim_release(instance, channel, GT32U2086_TIM_OWNER_PWM);
    return NEON_OK;
}

/** @copydoc neon_pwm_start */
neon_status_t neon_pwm_start(TIM_TypeDef *instance, uint8_t channel) {
    if (pwm_validate_access(instance, channel) != NEON_OK) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    uint8_t index = pwm_instance_index(instance);
    volatile uint32_t *control = gt32u2086_tim_ctrl_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    *control = (*control & ~TIM_CTRL_CH0_TIMER_MODE_Msk) |
               (((uint32_t)pwm_mode[index][channel] << TIM_CTRL_CH0_TIMER_MODE_Pos) & TIM_CTRL_CH0_TIMER_MODE_Msk);
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_stop */
neon_status_t neon_pwm_stop(TIM_TypeDef *instance, uint8_t channel) {
    if (pwm_validate_access(instance, channel) != NEON_OK) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    volatile uint32_t *control = gt32u2086_tim_ctrl_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    *control &= ~TIM_CTRL_CH0_TIMER_MODE_Msk;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_is_running */
neon_status_t neon_pwm_is_running(TIM_TypeDef *instance, uint8_t channel, uint32_t *running) {
    if ((pwm_validate_access(instance, channel) != NEON_OK) || (running == NULL)) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    uint32_t mode = (*gt32u2086_tim_ctrl_reg(instance, channel) & TIM_CTRL_CH0_TIMER_MODE_Msk) >>
                    TIM_CTRL_CH0_TIMER_MODE_Pos;
    *running = ((mode == (uint32_t)NEON_PWM_MODE_0) || (mode == (uint32_t)NEON_PWM_MODE_1)) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_pwm_set_period */
neon_status_t neon_pwm_set_period(TIM_TypeDef *instance, uint8_t channel, uint32_t period) {
    if ((pwm_validate_access(instance, channel) != NEON_OK) || (period == 0U)) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    uint32_t primask = neon_irq_save();
    if (*gt32u2086_tim_ccr_reg(instance, channel, 1U) > period) {
        neon_irq_restore(primask);
        return NEON_INVALID_PARAM;
    }
    *gt32u2086_tim_chl_reg(instance, channel) = period;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_get_period */
neon_status_t neon_pwm_get_period(TIM_TypeDef *instance, uint8_t channel, uint32_t *period) {
    if ((pwm_validate_access(instance, channel) != NEON_OK) || (period == NULL)) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    *period = *gt32u2086_tim_chl_reg(instance, channel);
    return NEON_OK;
}

/** @copydoc neon_pwm_set_pulse */
neon_status_t neon_pwm_set_pulse(TIM_TypeDef *instance, uint8_t channel, uint32_t pulse) {
    if (pwm_validate_access(instance, channel) != NEON_OK) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    uint32_t primask = neon_irq_save();
    if (pulse > *gt32u2086_tim_chl_reg(instance, channel)) {
        neon_irq_restore(primask);
        return NEON_INVALID_PARAM;
    }
    *gt32u2086_tim_ccr_reg(instance, channel, 1U) = pulse;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_get_pulse */
neon_status_t neon_pwm_get_pulse(TIM_TypeDef *instance, uint8_t channel, uint32_t *pulse) {
    if ((pwm_validate_access(instance, channel) != NEON_OK) || (pulse == NULL)) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    *pulse = *gt32u2086_tim_ccr_reg(instance, channel, 1U);
    return NEON_OK;
}

/** @copydoc neon_pwm_get_counter */
neon_status_t neon_pwm_get_counter(TIM_TypeDef *instance, uint8_t channel, uint32_t *counter) {
    if ((pwm_validate_access(instance, channel) != NEON_OK) || (counter == NULL)) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    *counter = *gt32u2086_tim_cnt_reg(instance, channel);
    return NEON_OK;
}

/** @copydoc neon_pwm_set_prescaler */
neon_status_t neon_pwm_set_prescaler(TIM_TypeDef *instance, uint8_t channel, uint32_t prescaler) {
    if (pwm_validate_access(instance, channel) != NEON_OK) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    *gt32u2086_tim_prsc_reg(instance, channel) = prescaler;
    return NEON_OK;
}

/** @copydoc neon_pwm_get_prescaler */
neon_status_t neon_pwm_get_prescaler(TIM_TypeDef *instance, uint8_t channel, uint32_t *prescaler) {
    if ((pwm_validate_access(instance, channel) != NEON_OK) || (prescaler == NULL)) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    *prescaler = *gt32u2086_tim_prsc_reg(instance, channel);
    return NEON_OK;
}

/** @copydoc neon_pwm_enable_interrupt */
neon_status_t neon_pwm_enable_interrupt(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts) {
    if ((pwm_validate_access(instance, channel) != NEON_OK) || (interrupts == 0U) ||
        ((interrupts & ~NEON_PWM_INTERRUPT_ALL) != 0U)) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    volatile uint32_t *reg = gt32u2086_tim_intr_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    *reg |= pwm_interrupt_mask(interrupts);
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_disable_interrupt */
neon_status_t neon_pwm_disable_interrupt(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts) {
    if ((pwm_validate_access(instance, channel) != NEON_OK) || (interrupts == 0U) ||
        ((interrupts & ~NEON_PWM_INTERRUPT_ALL) != 0U)) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    volatile uint32_t *reg = gt32u2086_tim_intr_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    *reg &= ~pwm_interrupt_mask(interrupts);
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_is_interrupt_enabled */
neon_status_t neon_pwm_is_interrupt_enabled(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts,
                                            uint32_t *enabled) {
    if ((pwm_validate_access(instance, channel) != NEON_OK) || (interrupts == 0U) ||
        ((interrupts & ~NEON_PWM_INTERRUPT_ALL) != 0U) || (enabled == NULL)) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    uint32_t mask = pwm_interrupt_mask(interrupts);
    *enabled = ((*gt32u2086_tim_intr_reg(instance, channel) & mask) == mask) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_pwm_get_active_flags */
neon_status_t neon_pwm_get_active_flags(TIM_TypeDef *instance, uint8_t channel, uint32_t *flags) {
    if ((pwm_validate_access(instance, channel) != NEON_OK) || (flags == NULL)) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    uint32_t value = *gt32u2086_tim_stt_reg(instance, channel);
    *flags = 0U;
    if ((value & TIM_STT_CH0_UP_FLAG_Msk) != 0U) {
        *flags |= NEON_PWM_FLAG_UPDATE;
    }
    if ((value & TIM_STT_CH0_CC1_FLAG_Msk) != 0U) {
        *flags |= NEON_PWM_FLAG_COMPARE;
    }
    return NEON_OK;
}

/** @copydoc neon_pwm_is_active_flag */
neon_status_t neon_pwm_is_active_flag(TIM_TypeDef *instance, uint8_t channel, uint32_t flags, uint32_t *active) {
    if ((flags == 0U) || ((flags & ~NEON_PWM_FLAG_ALL) != 0U) || (active == NULL)) {
        return NEON_INVALID_PARAM;
    }
    uint32_t active_flags = 0U;
    neon_status_t status = neon_pwm_get_active_flags(instance, channel, &active_flags);
    if (status == NEON_OK) {
        *active = ((active_flags & flags) == flags) ? 1U : 0U;
    }
    return status;
}

/** @copydoc neon_pwm_clear_flags */
neon_status_t neon_pwm_clear_flags(TIM_TypeDef *instance, uint8_t channel, uint32_t flags) {
    if ((pwm_validate_access(instance, channel) != NEON_OK) || (flags == 0U) || ((flags & ~NEON_PWM_FLAG_ALL) != 0U)) {
        return NEON_INVALID_PARAM;
    }
    if (pwm_is_initialized(instance, channel) == 0U) {
        return NEON_ERROR;
    }
    return NEON_NOT_SUPPORTED;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static int32_t pwm_find_instance_index(const TIM_TypeDef *instance) {
    for (uint32_t i = 0U; i < PWM_INSTANCE_COUNT; ++i) {
        if (pwm_descriptors[i].instance == instance) {
            return (int32_t)i;
        }
    }
    return -1;
}

static uint8_t pwm_instance_index(const TIM_TypeDef *instance) {
    int32_t index = pwm_find_instance_index(instance);
    return (index >= 0) ? (uint8_t)index : 0U;
}

static uint8_t pwm_is_valid_instance(const TIM_TypeDef *instance) {
    return (pwm_find_instance_index(instance) >= 0) ? 1U : 0U;
}

static neon_status_t pwm_validate_access(const TIM_TypeDef *instance, uint8_t channel) {
    return ((pwm_is_valid_instance(instance) != 0U) && (channel <= NEON_PWM_CHANNEL_1)) ? NEON_OK : NEON_INVALID_PARAM;
}

static uint32_t pwm_is_initialized(const TIM_TypeDef *instance, uint8_t channel) {
    return pwm_initialized[pwm_instance_index(instance)][channel];
}

static uint32_t pwm_interrupt_mask(uint32_t interrupts) {
    uint32_t mask = 0U;
    if ((interrupts & NEON_PWM_INTERRUPT_UPDATE) != 0U) {
        mask |= TIM_INTR_EN_CH0_UP_INTR_EN_Msk;
    }
    if ((interrupts & NEON_PWM_INTERRUPT_COMPARE) != 0U) {
        mask |= TIM_INTR_EN_CH0_CC1_INTR_EN_Msk;
    }
    return mask;
}

static neon_crm_peripheral_t pwm_crm_peripheral(const TIM_TypeDef *instance) {
    return pwm_descriptors[pwm_instance_index(instance)].crm_peripheral;
}

static neon_status_t pwm_claim_jtag_route(uint8_t index) {
    if (pwm_descriptors[index].shares_jtag == 0U) {
        return NEON_OK;
    }
    uint32_t user_bit = 1UL << index;
    if ((pwm_jtag_users & user_bit) != 0UL) {
        return neon_syscsr_set_jtag_mux(0U);
    }
    uint32_t prior_enabled = (pwm_jtag_users == 0UL) ? (uint32_t)neon_syscsr_is_jtag_mux_enabled() : pwm_jtag_was_enabled;
    neon_status_t status = neon_syscsr_set_jtag_mux(0U);
    if (status != NEON_OK) {
        return status;
    }
    pwm_jtag_was_enabled = prior_enabled;
    pwm_jtag_users |= user_bit;
    return NEON_OK;
}

static void pwm_release_jtag_route(uint8_t index) {
    if (pwm_descriptors[index].shares_jtag == 0U) {
        return;
    }
    uint32_t user_bit = 1UL << index;
    if ((pwm_jtag_users & user_bit) == 0UL) {
        return;
    }
    pwm_jtag_users &= ~user_bit;
    if ((pwm_jtag_users == 0UL) && (pwm_jtag_was_enabled != 0UL)) {
        (void)neon_syscsr_set_jtag_mux(1U);
        pwm_jtag_was_enabled = 0UL;
    }
}
