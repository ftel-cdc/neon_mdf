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
#define PWM_CTRL_REQUIRED_MASK (TIM_CTRL_CH0_AUTO_RELOAD_Msk | TIM_CTRL_CH0_CC1_EN_Msk)
#define PWM_CTRL_FIELDS_MASK                                                                                           \
    (TIM_CTRL_CH0_TIMER_MODE_Msk | TIM_CTRL_CH0_DIRECTION_Msk | TIM_CTRL_CH0_UPDATE_DIS_Msk |                          \
     TIM_CTRL_CH0_AUTO_RELOAD_Msk | TIM_CTRL_CH0_CC1_EN_Msk | TIM_CTRL_CH0_CC2_EN_Msk | TIM_CTRL_CH0_CC3_EN_Msk |      \
     TIM_CTRL_CH0_CC4_EN_Msk | TIM_CTRL_CH0_ONE_PULSE_Msk | TIM_CTRL_CH0_CENTER_ALIGN_Msk)

/* Verify 1:1 bit alignment between public interrupt/flag masks and hardware INTR_EN/STT bits. */
_Static_assert(NEON_PWM_INTERRUPT_UPDATE == TIM_INTR_EN_CH0_UP_INTR_EN_Msk, "PWM UPDATE IRQ bit mismatch");
_Static_assert(NEON_PWM_INTERRUPT_COMPARE == TIM_INTR_EN_CH0_CC1_INTR_EN_Msk, "PWM CC1 IRQ bit mismatch");
_Static_assert(NEON_PWM_INTERRUPT_CC2 == TIM_INTR_EN_CH0_CC2_INTR_EN_Msk, "PWM CC2 IRQ bit mismatch");
_Static_assert(NEON_PWM_INTERRUPT_CC3 == TIM_INTR_EN_CH0_CC3_INTR_EN_Msk, "PWM CC3 IRQ bit mismatch");
_Static_assert(NEON_PWM_INTERRUPT_CC4 == TIM_INTR_EN_CH0_CC4_INTR_EN_Msk, "PWM CC4 IRQ bit mismatch");
_Static_assert(NEON_PWM_INTERRUPT_BREAK == TIM_INTR_EN_CH0_BREAK_INTR_EN_Msk, "PWM BREAK IRQ bit mismatch");
_Static_assert(NEON_PWM_FLAG_UPDATE == TIM_STT_CH0_UP_FLAG_Msk, "PWM UPDATE flag bit mismatch");
_Static_assert(NEON_PWM_FLAG_COMPARE == TIM_STT_CH0_CC1_FLAG_Msk, "PWM CC1 flag bit mismatch");
_Static_assert(NEON_PWM_FLAG_CC2 == TIM_STT_CH0_CC2_FLAG_Msk, "PWM CC2 flag bit mismatch");
_Static_assert(NEON_PWM_FLAG_CC3 == TIM_STT_CH0_CC3_FLAG_Msk, "PWM CC3 flag bit mismatch");
_Static_assert(NEON_PWM_FLAG_CC4 == TIM_STT_CH0_CC4_FLAG_Msk, "PWM CC4 flag bit mismatch");
_Static_assert(NEON_PWM_FLAG_BREAK == TIM_STT_CH0_BREAK_FLAG_Msk, "PWM BREAK flag bit mismatch");

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef struct {
    TIM_TypeDef *instance;
    neon_crm_peripheral_t crm_peripheral;
    gt32u2086_syscsr_pin_route_t route;
    uint32_t shares_jtag_pin;
} gt32u2086_pwm_desc_t;

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static neon_pwm_mode_t pwm_mode[PWM_INSTANCE_COUNT][2];
static uint32_t pwm_initialized[PWM_INSTANCE_COUNT][2];
static gt32u2086_syscsr_pin_group_t pwm_pins[PWM_INSTANCE_COUNT];
static uint32_t pwm_auto_channels[PWM_INSTANCE_COUNT];

/* 80-QFN Base/Testchip PWM routes (Datasheet v1.0.1 / coordinated with SYSCSR). */
static const gt32u2086_pwm_desc_t pwm_descriptors[PWM_INSTANCE_COUNT] = {
    {PWM0, NEON_CRM_PERIPHERAL_PWM0, {SYSCSR_PIN_73, SYSCSR_PIN_FUNCTION_PWM0}, 0U},
    {PWM1, NEON_CRM_PERIPHERAL_PWM1, {SYSCSR_PIN_74, SYSCSR_PIN_FUNCTION_PWM1}, 0U},
    {TIM0, NEON_CRM_PERIPHERAL_TIMER0, {SYSCSR_PIN_48, SYSCSR_PIN_FUNCTION_PWM_T0}, 0U},
    {TIM1, NEON_CRM_PERIPHERAL_TIMER1, {SYSCSR_PIN_49, SYSCSR_PIN_FUNCTION_PWM_T1}, 0U},
    {TIM4, NEON_CRM_PERIPHERAL_TIMER4, {SYSCSR_PIN_6, SYSCSR_PIN_FUNCTION_PWM_T4}, 1U},
    {TIM5, NEON_CRM_PERIPHERAL_TIMER5, {SYSCSR_PIN_11, SYSCSR_PIN_FUNCTION_PWM_T5}, 1U},
    {TIM6, NEON_CRM_PERIPHERAL_TIMER6, {SYSCSR_PIN_15, SYSCSR_PIN_FUNCTION_PWM_T6}, 0U},
    {TIM7, NEON_CRM_PERIPHERAL_TIMER7, {SYSCSR_PIN_16, SYSCSR_PIN_FUNCTION_PWM_T7}, 0U},
};

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static int32_t pwm_find_index(const TIM_TypeDef *instance);
static uint32_t pwm_is_valid_pulse(uint32_t pulse, uint32_t period);
static uint32_t pwm_compare_enable_mask(neon_pwm_compare_channel_t compare_channel);
static neon_status_t pwm_validate_ready(TIM_TypeDef *instance, uint8_t channel, uint32_t *out_index);
static neon_status_t pwm_set_aux_compare_enable(TIM_TypeDef *instance, uint8_t channel,
                                                neon_pwm_compare_channel_t compare_channel, uint32_t enabled);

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
    config->allow_jtag_pins = 0U;
}

/** @copydoc neon_pwm_init */
neon_status_t neon_pwm_init(TIM_TypeDef *instance, uint8_t channel, const neon_pwm_config_t *config) {
    int32_t raw_index = pwm_find_index(instance);
    if (raw_index < 0 || channel > NEON_PWM_CHANNEL_1 || config == NULL || config->period == 0U ||
        pwm_is_valid_pulse(config->pulse, config->period) == 0U ||
        (config->mode != NEON_PWM_MODE_0 && config->mode != NEON_PWM_MODE_1) ||
        (config->counter_mode != NEON_PWM_COUNTERMODE_UP && config->counter_mode != NEON_PWM_COUNTERMODE_DOWN) ||
        config->one_pulse > 1U || config->center_aligned > 1U ||
        (config->interrupts & ~NEON_PWM_INTERRUPT_ALL) != 0U ||
        (uint32_t)config->pin_config > (uint32_t)NEON_PWM_PIN_CONFIG_KEEP || config->allow_jtag_pins > 1U) {
        return NEON_INVALID_PARAM;
    }

    uint32_t index = (uint32_t)raw_index;
    const gt32u2086_pwm_desc_t *desc = &pwm_descriptors[index];
    if (config->pin_config == NEON_PWM_PIN_CONFIG_AUTO && desc->shares_jtag_pin != 0U &&
        config->allow_jtag_pins == 0U) {
        return NEON_LOCKED;
    }

    uint32_t was_initialized = pwm_initialized[index][channel];
    neon_status_t status = gt32u2086_tim_claim(instance, channel, GT32U2086_TIM_OWNER_PWM);
    if (status != NEON_OK) {
        return status;
    }

    status = neon_crm_peripheral_clock_enable(desc->crm_peripheral);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_release_reset(desc->crm_peripheral);
    }
    if (status != NEON_OK) {
        if (was_initialized == 0U) {
            gt32u2086_tim_release(instance, channel, GT32U2086_TIM_OWNER_PWM);
        }
        return status;
    }

    uint32_t control_value = PWM_CTRL_REQUIRED_MASK;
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
        /* CH0 and CH1 share the instance's OR'd output pad; configure once while active. */
        if (pwm_auto_channels[index] == 0U) {
            status = gt32u2086_syscsr_configure_pins(&pwm_pins[index], &desc->route, 1U);
            if (status != NEON_OK) {
                neon_irq_restore(primask);
                if (was_initialized == 0U) {
                    gt32u2086_tim_release(instance, channel, GT32U2086_TIM_OWNER_PWM);
                }
                return status;
            }
        }
        pwm_auto_channels[index] |= (1U << channel);
    } else {
        pwm_auto_channels[index] &= ~(1U << channel);
        if (pwm_auto_channels[index] == 0U) {
            gt32u2086_syscsr_release_pins(&pwm_pins[index]);
        }
    }

    /* Keep TIMER_MODE = 0 until neon_pwm_start() so no partial waveform reaches the pin.
     * Preserve reserved bits [31:11] via RMW (TRM §10.4.10). */
    *control &= ~PWM_CTRL_FIELDS_MASK;
    *gt32u2086_tim_intr_reg(instance, channel) = 0U;
    *gt32u2086_tim_prsc_reg(instance, channel) = config->prescaler;
    *gt32u2086_tim_chl_reg(instance, channel) = config->period;
    *gt32u2086_tim_ccr_reg(instance, channel, 1U) = config->pulse;
    for (uint8_t cc = 2U; cc <= 4U; ++cc) {
        *gt32u2086_tim_ccr_reg(instance, channel, cc) = 0xFFFFFFFFU;
    }
    *control = (*control & ~PWM_CTRL_FIELDS_MASK) | (control_value & PWM_CTRL_FIELDS_MASK);
    *gt32u2086_tim_intr_reg(instance, channel) = config->interrupts & NEON_PWM_INTERRUPT_ALL;
    pwm_mode[index][channel] = config->mode;
    pwm_initialized[index][channel] = 1U;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_deinit */
neon_status_t neon_pwm_deinit(TIM_TypeDef *instance, uint8_t channel) {
    int32_t raw_index = pwm_find_index(instance);
    if (raw_index < 0 || channel > NEON_PWM_CHANNEL_1) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = gt32u2086_tim_check_owner(instance, channel, GT32U2086_TIM_OWNER_PWM);
    if (status != NEON_OK) {
        return status;
    }

    uint32_t index = (uint32_t)raw_index;
    const gt32u2086_pwm_desc_t *desc = &pwm_descriptors[index];
    uint32_t clock_ready = gt32u2086_tim_is_clock_ready(desc->crm_peripheral);

    uint32_t primask = neon_irq_save();
    if (clock_ready != 0U) {
        *gt32u2086_tim_intr_reg(instance, channel) = 0U;
        *gt32u2086_tim_ctrl_reg(instance, channel) &= ~PWM_CTRL_FIELDS_MASK;
        *gt32u2086_tim_prsc_reg(instance, channel) = 0U;
        *gt32u2086_tim_chl_reg(instance, channel) = 0U;
        for (uint8_t cc = 1U; cc <= 4U; ++cc) {
            *gt32u2086_tim_ccr_reg(instance, channel, cc) = 0xFFFFFFFFU;
        }
    }
    pwm_initialized[index][channel] = 0U;
    pwm_mode[index][channel] = NEON_PWM_MODE_0;
    pwm_auto_channels[index] &= ~(1U << channel);
    if (pwm_auto_channels[index] == 0U) {
        gt32u2086_syscsr_release_pins(&pwm_pins[index]);
    }
    neon_irq_restore(primask);

    gt32u2086_tim_release(instance, channel, GT32U2086_TIM_OWNER_PWM);
    return NEON_OK;
}

/** @copydoc neon_pwm_start */
neon_status_t neon_pwm_start(TIM_TypeDef *instance, uint8_t channel) {
    uint32_t index = 0U;
    neon_status_t status = pwm_validate_ready(instance, channel, &index);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *control = gt32u2086_tim_ctrl_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    *control = (*control & ~TIM_CTRL_CH0_TIMER_MODE_Msk) |
               (((uint32_t)pwm_mode[index][channel] << TIM_CTRL_CH0_TIMER_MODE_Pos) & TIM_CTRL_CH0_TIMER_MODE_Msk);
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_stop */
neon_status_t neon_pwm_stop(TIM_TypeDef *instance, uint8_t channel) {
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *control = gt32u2086_tim_ctrl_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    *control &= ~TIM_CTRL_CH0_TIMER_MODE_Msk;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_is_running */
neon_status_t neon_pwm_is_running(TIM_TypeDef *instance, uint8_t channel, uint32_t *running) {
    if (running == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t mode =
        (*gt32u2086_tim_ctrl_reg(instance, channel) & TIM_CTRL_CH0_TIMER_MODE_Msk) >> TIM_CTRL_CH0_TIMER_MODE_Pos;
    *running = (mode == (uint32_t)NEON_PWM_MODE_0 || mode == (uint32_t)NEON_PWM_MODE_1) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_pwm_set_period */
neon_status_t neon_pwm_set_period(TIM_TypeDef *instance, uint8_t channel, uint32_t period) {
    if (period == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t primask = neon_irq_save();
    uint32_t current_pulse = *gt32u2086_tim_ccr_reg(instance, channel, 1U);
    if (pwm_is_valid_pulse(current_pulse, period) == 0U) {
        neon_irq_restore(primask);
        return NEON_INVALID_PARAM;
    }
    *gt32u2086_tim_chl_reg(instance, channel) = period;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_get_period */
neon_status_t neon_pwm_get_period(TIM_TypeDef *instance, uint8_t channel, uint32_t *period) {
    if (period == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    *period = *gt32u2086_tim_chl_reg(instance, channel);
    return NEON_OK;
}

/** @copydoc neon_pwm_set_pulse */
neon_status_t neon_pwm_set_pulse(TIM_TypeDef *instance, uint8_t channel, uint32_t pulse) {
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t primask = neon_irq_save();
    uint32_t period = *gt32u2086_tim_chl_reg(instance, channel);
    if (pwm_is_valid_pulse(pulse, period) == 0U) {
        neon_irq_restore(primask);
        return NEON_INVALID_PARAM;
    }
    *gt32u2086_tim_ccr_reg(instance, channel, 1U) = pulse;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_set_duty_percent */
neon_status_t neon_pwm_set_duty_percent(TIM_TypeDef *instance, uint8_t channel, uint32_t percent) {
    if (percent > 100U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }

    uint32_t primask = neon_irq_save();
    uint32_t period = *gt32u2086_tim_chl_reg(instance, channel);
    uint32_t center_aligned = (*gt32u2086_tim_ctrl_reg(instance, channel) & TIM_CTRL_CH0_CENTER_ALIGN_Msk) != 0U;
    uint32_t pulse = 0U;
    if (percent == 0U) {
        pulse = 0U;
    } else if (center_aligned != 0U) {
        /* TRM §10.4.6: center-aligned period is 2 * HOT_RELOAD ticks, duty = CC_VALUE / HOT_RELOAD. */
        if (percent == 100U) {
            pulse = period;
        } else if (period <= (UINT32_MAX / 100U)) {
            pulse = (period * percent + 50U) / 100U;
        } else {
            uint32_t q = period / 100U;
            uint32_t r = period % 100U;
            pulse = (q * percent) + ((r * percent + 50U) / 100U);
        }
    } else if (percent == 100U) {
        pulse = (period < UINT32_MAX) ? (period + 1U) : UINT32_MAX;
    } else if (period <= (UINT32_MAX / 100U) - 1U) {
        pulse = ((period + 1U) * percent + 50U) / 100U;
    } else {
        /* Overflow-safe 32-bit scaled multiply for large period values (no 64-bit division). */
        uint32_t q = period / 100U;
        uint32_t r = period % 100U;
        pulse = (q * percent) + (((r + 1U) * percent + 50U) / 100U);
    }
    *gt32u2086_tim_ccr_reg(instance, channel, 1U) = pulse;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_get_pulse */
neon_status_t neon_pwm_get_pulse(TIM_TypeDef *instance, uint8_t channel, uint32_t *pulse) {
    if (pulse == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    *pulse = *gt32u2086_tim_ccr_reg(instance, channel, 1U);
    return NEON_OK;
}

/** @copydoc neon_pwm_get_counter */
neon_status_t neon_pwm_get_counter(TIM_TypeDef *instance, uint8_t channel, uint32_t *counter) {
    if (counter == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    *counter = *gt32u2086_tim_cnt_reg(instance, channel);
    return NEON_OK;
}

/** @copydoc neon_pwm_set_prescaler */
neon_status_t neon_pwm_set_prescaler(TIM_TypeDef *instance, uint8_t channel, uint32_t prescaler) {
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *ctrl = gt32u2086_tim_ctrl_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    /* TRM §10.4.10: disable the channel before changing prescaler settings. */
    uint32_t saved_ctrl = *ctrl;
    uint32_t active_mode = saved_ctrl & TIM_CTRL_CH0_TIMER_MODE_Msk;
    if (active_mode != 0U) {
        *ctrl = saved_ctrl & ~TIM_CTRL_CH0_TIMER_MODE_Msk;
    }
    *gt32u2086_tim_prsc_reg(instance, channel) = prescaler;
    if (active_mode != 0U) {
        *ctrl = saved_ctrl;
    }
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_get_prescaler */
neon_status_t neon_pwm_get_prescaler(TIM_TypeDef *instance, uint8_t channel, uint32_t *prescaler) {
    if (prescaler == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    *prescaler = *gt32u2086_tim_prsc_reg(instance, channel);
    return NEON_OK;
}

/** @copydoc neon_pwm_set_compare_value */
neon_status_t neon_pwm_set_compare_value(TIM_TypeDef *instance, uint8_t channel,
                                         neon_pwm_compare_channel_t compare_channel, uint32_t value) {
    if (compare_channel < NEON_PWM_COMPARE_2 || compare_channel > NEON_PWM_COMPARE_4) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    *gt32u2086_tim_ccr_reg(instance, channel, (uint8_t)compare_channel) = value;
    return NEON_OK;
}

/** @copydoc neon_pwm_get_compare_value */
neon_status_t neon_pwm_get_compare_value(TIM_TypeDef *instance, uint8_t channel,
                                         neon_pwm_compare_channel_t compare_channel, uint32_t *value) {
    if (compare_channel < NEON_PWM_COMPARE_1 || compare_channel > NEON_PWM_COMPARE_4 || value == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    *value = *gt32u2086_tim_ccr_reg(instance, channel, (uint8_t)compare_channel);
    return NEON_OK;
}

/** @copydoc neon_pwm_enable_compare_channel */
neon_status_t neon_pwm_enable_compare_channel(TIM_TypeDef *instance, uint8_t channel,
                                              neon_pwm_compare_channel_t compare_channel) {
    return pwm_set_aux_compare_enable(instance, channel, compare_channel, 1U);
}

/** @copydoc neon_pwm_disable_compare_channel */
neon_status_t neon_pwm_disable_compare_channel(TIM_TypeDef *instance, uint8_t channel,
                                               neon_pwm_compare_channel_t compare_channel) {
    return pwm_set_aux_compare_enable(instance, channel, compare_channel, 0U);
}

/** @copydoc neon_pwm_is_compare_channel_enabled */
neon_status_t neon_pwm_is_compare_channel_enabled(TIM_TypeDef *instance, uint8_t channel,
                                                  neon_pwm_compare_channel_t compare_channel, uint32_t *enabled) {
    if (compare_channel < NEON_PWM_COMPARE_1 || compare_channel > NEON_PWM_COMPARE_4 || enabled == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t mask = pwm_compare_enable_mask(compare_channel);
    *enabled = ((*gt32u2086_tim_ctrl_reg(instance, channel) & mask) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_pwm_enable_interrupt */
neon_status_t neon_pwm_enable_interrupt(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts) {
    if (interrupts == 0U || (interrupts & ~NEON_PWM_INTERRUPT_ALL) != 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *reg = gt32u2086_tim_intr_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    *reg |= interrupts;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_disable_interrupt */
neon_status_t neon_pwm_disable_interrupt(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts) {
    if (interrupts == 0U || (interrupts & ~NEON_PWM_INTERRUPT_ALL) != 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *reg = gt32u2086_tim_intr_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    *reg &= ~interrupts;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_pwm_is_interrupt_enabled */
neon_status_t neon_pwm_is_interrupt_enabled(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts,
                                            uint32_t *enabled) {
    if (interrupts == 0U || (interrupts & ~NEON_PWM_INTERRUPT_ALL) != 0U || enabled == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    *enabled = ((*gt32u2086_tim_intr_reg(instance, channel) & interrupts) == interrupts) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_pwm_get_active_flags */
neon_status_t neon_pwm_get_active_flags(TIM_TypeDef *instance, uint8_t channel, uint32_t *flags) {
    if (flags == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    *flags = *gt32u2086_tim_stt_reg(instance, channel) & NEON_PWM_FLAG_ALL;
    return NEON_OK;
}

/** @copydoc neon_pwm_is_active_flag */
neon_status_t neon_pwm_is_active_flag(TIM_TypeDef *instance, uint8_t channel, uint32_t flags, uint32_t *active) {
    if (flags == 0U || (flags & ~NEON_PWM_FLAG_ALL) != 0U || active == NULL) {
        return NEON_INVALID_PARAM;
    }
    uint32_t active_flags = 0U;
    neon_status_t status = neon_pwm_get_active_flags(instance, channel, &active_flags);
    if (status == NEON_OK) {
        *active = ((active_flags & flags) == flags) ? 1U : 0U;
    }
    return status;
}

/** @copydoc neon_pwm_is_break_active */
neon_status_t neon_pwm_is_break_active(TIM_TypeDef *instance, uint8_t channel, uint32_t *active) {
    return neon_pwm_is_active_flag(instance, channel, NEON_PWM_FLAG_BREAK, active);
}

/** @copydoc neon_pwm_get_clock_status */
neon_status_t neon_pwm_get_clock_status(TIM_TypeDef *instance, neon_pwm_clock_status_t *status) {
    int32_t raw_index = pwm_find_index(instance);
    if (raw_index < 0 || status == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_tim_is_clock_ready(pwm_descriptors[raw_index].crm_peripheral) == 0U) {
        return NEON_ERROR;
    }
    uint32_t value = instance->CLKS;
    status->clock_failure = ((value & TIM_CLKS_CLK_FAILURE_Msk) != 0U) ? 1U : 0U;
    status->failed_command =
        ((value & TIM_CLKS_CMD_FAILURE_Msk) != 0U) ? NEON_PWM_FAILED_COMMAND_READ : NEON_PWM_FAILED_COMMAND_WRITE;
    status->failure_address = (uint16_t)((value & TIM_CLKS_ADDR_FAILURE_Msk) >> TIM_CLKS_ADDR_FAILURE_Pos);
    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/
static int32_t pwm_find_index(const TIM_TypeDef *instance) {
    for (uint32_t i = 0U; i < PWM_INSTANCE_COUNT; ++i) {
        if (pwm_descriptors[i].instance == instance) {
            return (int32_t)i;
        }
    }
    return -1;
}

static uint32_t pwm_is_valid_pulse(uint32_t pulse, uint32_t period) {
    if (pulse <= period) {
        return 1U;
    }
    if (period < UINT32_MAX && pulse == period + 1U) {
        return 1U;
    }
    return 0U;
}

static uint32_t pwm_compare_enable_mask(neon_pwm_compare_channel_t compare_channel) {
    switch (compare_channel) {
        case NEON_PWM_COMPARE_2:
            return TIM_CTRL_CH0_CC2_EN_Msk;
        case NEON_PWM_COMPARE_3:
            return TIM_CTRL_CH0_CC3_EN_Msk;
        case NEON_PWM_COMPARE_4:
            return TIM_CTRL_CH0_CC4_EN_Msk;
        default:
            return TIM_CTRL_CH0_CC1_EN_Msk;
    }
}

static neon_status_t pwm_validate_ready(TIM_TypeDef *instance, uint8_t channel, uint32_t *out_index) {
    int32_t raw_index = pwm_find_index(instance);
    if (raw_index < 0 || channel > NEON_PWM_CHANNEL_1) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t owner_status = gt32u2086_tim_check_owner(instance, channel, GT32U2086_TIM_OWNER_PWM);
    if (owner_status != NEON_OK) {
        return owner_status;
    }

    uint32_t index = (uint32_t)raw_index;
    if (pwm_initialized[index][channel] == 0U) {
        return NEON_ERROR;
    }
    if (gt32u2086_tim_is_clock_ready(pwm_descriptors[index].crm_peripheral) == 0U) {
        return NEON_ERROR;
    }

    /* Detect external CRM peripheral reset that wiped hardware state while SRAM flag stayed set. */
    if ((*gt32u2086_tim_ctrl_reg(instance, channel) & PWM_CTRL_REQUIRED_MASK) != PWM_CTRL_REQUIRED_MASK ||
        *gt32u2086_tim_chl_reg(instance, channel) == 0U) {
        uint32_t primask = neon_irq_save();
        pwm_initialized[index][channel] = 0U;
        pwm_mode[index][channel] = NEON_PWM_MODE_0;
        neon_irq_restore(primask);
        gt32u2086_tim_release(instance, channel, GT32U2086_TIM_OWNER_PWM);
        return NEON_ERROR;
    }

    if (out_index != NULL) {
        *out_index = index;
    }
    return NEON_OK;
}

static neon_status_t pwm_set_aux_compare_enable(TIM_TypeDef *instance, uint8_t channel,
                                                neon_pwm_compare_channel_t compare_channel, uint32_t enabled) {
    if (compare_channel < NEON_PWM_COMPARE_2 || compare_channel > NEON_PWM_COMPARE_4) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = pwm_validate_ready(instance, channel, NULL);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t mask = pwm_compare_enable_mask(compare_channel);
    volatile uint32_t *ctrl = gt32u2086_tim_ctrl_reg(instance, channel);
    uint32_t primask = neon_irq_save();
    if (enabled != 0U) {
        *ctrl |= mask;
    } else {
        *ctrl &= ~mask;
    }
    neon_irq_restore(primask);
    return NEON_OK;
}
