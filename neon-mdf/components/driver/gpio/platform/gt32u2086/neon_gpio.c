/**
 * @file neon_gpio.c
 * @brief GT32U2086 GPIO driver implementation.
 * @details
 * Enforces the 38-GPIO 80-QFN Base/Testchip bonded pin masks (TRM Table 14-3),
 * rejects interrupts on GPIOE/GPIOF, guards CRM clock state on deinit, and provides
 * GPIOA Standby wake-up (EXTI0_Wakeup_IRQn) and DATA_ALL port access.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "gpio/neon_gpio.h"
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include "syscsr/platform/gt32u2086/neon_syscsr_internal.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define GPIO_PIN_MASK GPIO_OE_EN_Msk

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static uint32_t gpio_get_bonded_mask(GPIO_TypeDef const *instance);
static uint8_t gpio_port_supports_interrupt(GPIO_TypeDef const *instance);
static uint8_t gpio_is_valid_port_pin_mask(GPIO_TypeDef const *instance, uint32_t pin_mask);
static uint8_t gpio_is_valid_config(GPIO_TypeDef const *instance, const neon_gpio_config_t *config);
static neon_status_t gpio_get_crm_peripheral(GPIO_TypeDef const *instance, neon_crm_peripheral_t *peripheral);
static void gpio_make_pad_config(const neon_gpio_config_t *init, gt32u2086_syscsr_pad_config_t *pad_config);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_gpio_get_default_config */
void neon_gpio_get_default_config(neon_gpio_config_t *config) {
    if (config == NULL) {
        return;
    }

    config->pin = NEON_GPIO_PIN_ALL;
    config->mode = NEON_GPIO_MODE_INPUT;
    config->pull = NEON_GPIO_PULL_NONE;
    config->speed = NEON_GPIO_SPEED_LOW;
    config->schmitt = NEON_GPIO_SCHMITT_DISABLE;
    config->slew_rate = NEON_GPIO_SLEW_SLOW;
    config->input_sync = NEON_GPIO_INPUT_SYNC_DIRECT;
    config->interrupt = NEON_GPIO_INTERRUPT_DISABLE;
    config->initial_state = NEON_GPIO_PIN_RESET;
}

/** @copydoc neon_gpio_clock_enable */
neon_status_t neon_gpio_clock_enable(GPIO_TypeDef *instance) {
    neon_crm_peripheral_t peripheral;
    neon_status_t status = gpio_get_crm_peripheral(instance, &peripheral);
    if (status != NEON_OK) {
        return status;
    }

    status = neon_crm_peripheral_clock_enable(peripheral);
    if (status != NEON_OK) {
        return status;
    }

    /* Release reset where CRM supports it; GPIOE/GPIOF have no CRM reset bit. */
    status = neon_crm_peripheral_release_reset(peripheral);
    return (status == NEON_NOT_SUPPORTED) ? NEON_OK : status;
}

/** @copydoc neon_gpio_init */
neon_status_t neon_gpio_init(GPIO_TypeDef *instance, const neon_gpio_config_t *init) {
    if (gpio_is_valid_config(instance, init) == 0U) {
        return NEON_INVALID_PARAM;
    }

    if ((init->interrupt == NEON_GPIO_INTERRUPT_ENABLE) && (gpio_port_supports_interrupt(instance) == 0U)) {
        return NEON_NOT_SUPPORTED;
    }

    uint32_t pin_mask = init->pin;
    neon_status_t status = gt32u2086_syscsr_validate_gpio_pins(instance, pin_mask);
    if (status != NEON_OK) {
        return status;
    }

    status = neon_gpio_clock_enable(instance);
    if (status != NEON_OK) {
        return status;
    }

    gt32u2086_syscsr_pad_config_t pad_config;
    gpio_make_pad_config(init, &pad_config);

    /* Disable OE and IRQ before altering SYSCSR mux/pad; preload OUT for glitch-free output. */
    uint32_t primask = neon_irq_save();
    instance->OE &= ~(pin_mask & GPIO_OE_EN_Msk);
    if (gpio_port_supports_interrupt(instance) != 0U) {
        instance->INT_EN &= ~(pin_mask & GPIO_INT_EN_INTR_A_Msk);
    }
    if (init->mode == NEON_GPIO_MODE_OUTPUT) {
        if (init->initial_state == NEON_GPIO_PIN_SET) {
            instance->OUT |= pin_mask & GPIO_OUT_OUT_Msk;
        } else {
            instance->OUT &= ~(pin_mask & GPIO_OUT_OUT_Msk);
        }
    }
    neon_irq_restore(primask);

    status = gt32u2086_syscsr_configure_gpio_pads(instance, pin_mask, &pad_config);
    if (status != NEON_OK) {
        return status;
    }

    status = gt32u2086_syscsr_set_gpio_pins_function(instance, pin_mask);
    if (status != NEON_OK) {
        return status;
    }

    primask = neon_irq_save();

    if ((init->input_sync == NEON_GPIO_INPUT_SYNC_ENABLE) || (init->interrupt == NEON_GPIO_INTERRUPT_ENABLE)) {
        instance->CTL |= pin_mask & GPIO_CTL_SYNC_EN_Msk;
    } else {
        instance->CTL &= ~(pin_mask & GPIO_CTL_SYNC_EN_Msk);
    }

    if (init->interrupt == NEON_GPIO_INTERRUPT_ENABLE) {
        /* INT_STA = (RAW_INT | INT_INJ) & INT_EN. Clear stale sources before enabling IRQ. */
        instance->INT_INJ &= ~(pin_mask & GPIO_INT_INJ_INTR_A_Msk);
        instance->RAW_INT = pin_mask & GPIO_RAW_INT_INTR_A_Msk;
        instance->INT_EN |= pin_mask & GPIO_INT_EN_INTR_A_Msk;
    }

    if (init->mode == NEON_GPIO_MODE_OUTPUT) {
        instance->OE |= pin_mask & GPIO_OE_EN_Msk;
    }

    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_gpio_deinit */
neon_status_t neon_gpio_deinit(GPIO_TypeDef *instance, uint32_t pin_mask) {
    if (gpio_is_valid_port_pin_mask(instance, pin_mask) == 0U) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = gt32u2086_syscsr_validate_gpio_pins(instance, pin_mask);
    if (status != NEON_OK) {
        return status;
    }

    /* Verify CRM clock gate is enabled and reset released before touching GPIOA..D registers
     * to avoid stalling the system bus (TRM §14.3). */
    neon_crm_peripheral_t peripheral;
    uint32_t clock_enabled = 1U;
    uint32_t reset_asserted = 0U;
    status = gpio_get_crm_peripheral(instance, &peripheral);
    if (status != NEON_OK) {
        return status;
    }
    (void)neon_crm_is_peripheral_clock_enabled(peripheral, &clock_enabled);
    if (neon_crm_is_peripheral_reset_asserted(peripheral, &reset_asserted) == NEON_NOT_SUPPORTED) {
        reset_asserted = 0U;
    }

    if ((clock_enabled != 0U) && (reset_asserted == 0U)) {
        uint32_t primask = neon_irq_save();
        instance->OE &= ~(pin_mask & GPIO_OE_EN_Msk);
        instance->OUT &= ~(pin_mask & GPIO_OUT_OUT_Msk);
        instance->CTL &= ~(pin_mask & GPIO_CTL_SYNC_EN_Msk);
        if (gpio_port_supports_interrupt(instance) != 0U) {
            instance->INT_EN &= ~(pin_mask & GPIO_INT_EN_INTR_A_Msk);
            instance->INT_INJ &= ~(pin_mask & GPIO_INT_INJ_INTR_A_Msk);
        }
        neon_irq_restore(primask);

        if (gpio_port_supports_interrupt(instance) != 0U) {
            /* RAW_INT is W1C; never read-modify-write. */
            instance->RAW_INT = pin_mask & GPIO_RAW_INT_INTR_A_Msk;
        }
    }

    return gt32u2086_syscsr_reset_gpio_pins(instance, pin_mask);
}

/** @copydoc neon_gpio_write_pin */
void neon_gpio_write_pin(GPIO_TypeDef *instance, uint32_t pin_mask, uint8_t state) {
    uint32_t bonded = gpio_get_bonded_mask(instance);
    uint32_t selected_pins = pin_mask & bonded;
    if (selected_pins == 0UL) {
        return;
    }

    uint32_t primask = neon_irq_save();
    if (state != 0U) {
        instance->OUT |= selected_pins;
    } else {
        instance->OUT &= ~selected_pins;
    }
    neon_irq_restore(primask);
}

/** @copydoc neon_gpio_read_pin */
uint8_t neon_gpio_read_pin(GPIO_TypeDef *instance, uint32_t pin_mask) {
    uint32_t bonded = gpio_get_bonded_mask(instance);
    if (bonded == 0UL) {
        return 0U;
    }

    return ((instance->IN & pin_mask & bonded) != 0UL) ? 1U : 0U;
}

/** @copydoc neon_gpio_toggle_pin */
void neon_gpio_toggle_pin(GPIO_TypeDef *instance, uint32_t pin_mask) {
    uint32_t bonded = gpio_get_bonded_mask(instance);
    uint32_t selected_pins = pin_mask & bonded;
    if (selected_pins == 0UL) {
        return;
    }

    /* Preserve reserved OUT[31:8] bits per TRM Reg 3 (p. 495). */
    uint32_t primask = neon_irq_save();
    instance->OUT ^= selected_pins;
    neon_irq_restore(primask);
}

/** @copydoc neon_gpio_read_port */
uint32_t neon_gpio_read_port(GPIO_TypeDef *instance) {
    uint32_t bonded = gpio_get_bonded_mask(instance);
    if (bonded == 0UL) {
        return 0UL;
    }

    return instance->DATA_ALL & bonded;
}

/** @copydoc neon_gpio_write_port */
void neon_gpio_write_port(GPIO_TypeDef *instance, uint32_t value) {
    uint32_t bonded = gpio_get_bonded_mask(instance);
    if (bonded == 0UL) {
        return;
    }

    uint32_t primask = neon_irq_save();
    instance->DATA_ALL = (instance->DATA_ALL & ~bonded) | (value & bonded);
    neon_irq_restore(primask);
}

/** @copydoc neon_gpio_set_interrupt_enabled */
neon_status_t neon_gpio_set_interrupt_enabled(GPIO_TypeDef *instance, uint32_t pin_mask, uint8_t enable) {
    if ((gpio_get_bonded_mask(instance) == 0UL) || (enable > 1U)) {
        return NEON_INVALID_PARAM;
    }
    if (gpio_port_supports_interrupt(instance) == 0U) {
        return NEON_NOT_SUPPORTED;
    }
    if (gpio_is_valid_port_pin_mask(instance, pin_mask) == 0U) {
        return NEON_INVALID_PARAM;
    }

    uint32_t primask = neon_irq_save();
    if (enable != 0U) {
        /* Interrupt detection requires SYNC_EN. Clear stale sources before unmasking. */
        instance->CTL |= pin_mask & GPIO_CTL_SYNC_EN_Msk;
        instance->INT_INJ &= ~(pin_mask & GPIO_INT_INJ_INTR_A_Msk);
        instance->RAW_INT = pin_mask & GPIO_RAW_INT_INTR_A_Msk;
        instance->INT_EN |= pin_mask & GPIO_INT_EN_INTR_A_Msk;
    } else {
        instance->INT_EN &= ~(pin_mask & GPIO_INT_EN_INTR_A_Msk);
    }
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_gpio_get_raw_interrupt_status */
neon_status_t neon_gpio_get_raw_interrupt_status(GPIO_TypeDef *instance, uint32_t *status) {
    if ((gpio_get_bonded_mask(instance) == 0UL) || (status == NULL)) {
        return NEON_INVALID_PARAM;
    }
    if (gpio_port_supports_interrupt(instance) == 0U) {
        return NEON_NOT_SUPPORTED;
    }

    *status = instance->RAW_INT & GPIO_RAW_INT_INTR_A_Msk;
    return NEON_OK;
}

/** @copydoc neon_gpio_get_interrupt_status */
neon_status_t neon_gpio_get_interrupt_status(GPIO_TypeDef *instance, uint32_t *status) {
    if ((gpio_get_bonded_mask(instance) == 0UL) || (status == NULL)) {
        return NEON_INVALID_PARAM;
    }
    if (gpio_port_supports_interrupt(instance) == 0U) {
        return NEON_NOT_SUPPORTED;
    }

    *status = instance->INT_STA & GPIO_INT_STA_INTR_A_Msk;
    return NEON_OK;
}

/** @copydoc neon_gpio_clear_interrupt */
neon_status_t neon_gpio_clear_interrupt(GPIO_TypeDef *instance, uint32_t pin_mask) {
    if (gpio_get_bonded_mask(instance) == 0UL) {
        return NEON_INVALID_PARAM;
    }
    if (gpio_port_supports_interrupt(instance) == 0U) {
        return NEON_NOT_SUPPORTED;
    }
    if (gpio_is_valid_port_pin_mask(instance, pin_mask) == 0U) {
        return NEON_INVALID_PARAM;
    }

    uint32_t primask = neon_irq_save();
    instance->INT_INJ &= ~(pin_mask & GPIO_INT_INJ_INTR_A_Msk);
    instance->RAW_INT = pin_mask & GPIO_RAW_INT_INTR_A_Msk;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_gpio_set_interrupt_injection */
neon_status_t neon_gpio_set_interrupt_injection(GPIO_TypeDef *instance, uint32_t pin_mask, uint8_t enable) {
    if ((gpio_get_bonded_mask(instance) == 0UL) || (enable > 1U)) {
        return NEON_INVALID_PARAM;
    }
    if (gpio_port_supports_interrupt(instance) == 0U) {
        return NEON_NOT_SUPPORTED;
    }
    if (gpio_is_valid_port_pin_mask(instance, pin_mask) == 0U) {
        return NEON_INVALID_PARAM;
    }

    uint32_t primask = neon_irq_save();
    if (enable != 0U) {
        instance->INT_INJ |= pin_mask & GPIO_INT_INJ_INTR_A_Msk;
    } else {
        instance->INT_INJ &= ~(pin_mask & GPIO_INT_INJ_INTR_A_Msk);
    }
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_gpio_enable_standby_wakeup */
neon_status_t neon_gpio_enable_standby_wakeup(GPIO_TypeDef *instance, uint32_t pin_mask) {
    if (gpio_get_bonded_mask(instance) == 0UL) {
        return NEON_INVALID_PARAM;
    }
    if (instance != GPIOA) {
        return NEON_NOT_SUPPORTED;
    }
    if (gpio_is_valid_port_pin_mask(instance, pin_mask) == 0U) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_gpio_set_interrupt_enabled(GPIOA, pin_mask, 1U);
    if (status != NEON_OK) {
        return status;
    }

#if defined(__arm__)
    NVIC_ClearPendingIRQ(EXTI0_Wakeup_IRQn);
    NVIC_EnableIRQ(EXTI0_Wakeup_IRQn);
#endif
    return NEON_OK;
}

/** @copydoc neon_gpio_disable_standby_wakeup */
neon_status_t neon_gpio_disable_standby_wakeup(GPIO_TypeDef *instance, uint32_t pin_mask) {
    if (gpio_get_bonded_mask(instance) == 0UL) {
        return NEON_INVALID_PARAM;
    }
    if (instance != GPIOA) {
        return NEON_NOT_SUPPORTED;
    }
    if (gpio_is_valid_port_pin_mask(instance, pin_mask) == 0U) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_gpio_set_interrupt_enabled(GPIOA, pin_mask, 0U);
    if (status != NEON_OK) {
        return status;
    }

#if defined(__arm__)
    if ((GPIOA->INT_EN & GPIO_INT_EN_INTR_A_Msk) == 0UL) {
        NVIC_DisableIRQ(EXTI0_Wakeup_IRQn);
        NVIC_ClearPendingIRQ(EXTI0_Wakeup_IRQn);
    }
#endif
    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static uint32_t gpio_get_bonded_mask(GPIO_TypeDef const *instance) {
    if ((instance == GPIOA) || (instance == GPIOB) || (instance == GPIOC) || (instance == GPIOD)) {
        return GPIO_PIN_MASK;
    }
    if (instance == GPIOE) {
        return NEON_GPIOE_BONDED_MASK;
    }
    if (instance == GPIOF) {
        return NEON_GPIOF_BONDED_MASK;
    }
    return 0UL;
}

static uint8_t gpio_port_supports_interrupt(GPIO_TypeDef const *instance) {
    return ((instance == GPIOA) || (instance == GPIOB) || (instance == GPIOC) || (instance == GPIOD)) ? 1U : 0U;
}

static uint8_t gpio_is_valid_port_pin_mask(GPIO_TypeDef const *instance, uint32_t pin_mask) {
    uint32_t bonded = gpio_get_bonded_mask(instance);
    return ((bonded != 0UL) && (pin_mask != 0UL) && ((pin_mask & ~bonded) == 0UL)) ? 1U : 0U;
}

static uint8_t gpio_is_valid_config(GPIO_TypeDef const *instance, const neon_gpio_config_t *config) {
    if (config == NULL) {
        return 0U;
    }

    return ((gpio_is_valid_port_pin_mask(instance, config->pin) != 0U) && (config->mode <= NEON_GPIO_MODE_OUTPUT) &&
            (config->pull <= NEON_GPIO_PULL_DOWN) && (config->speed <= NEON_GPIO_SPEED_VERY_HIGH) &&
            (config->schmitt <= NEON_GPIO_SCHMITT_ENABLE) && (config->slew_rate <= NEON_GPIO_SLEW_FAST) &&
            (config->input_sync <= NEON_GPIO_INPUT_SYNC_ENABLE) && (config->interrupt <= NEON_GPIO_INTERRUPT_ENABLE) &&
            (config->initial_state <= NEON_GPIO_PIN_SET))
               ? 1U
               : 0U;
}

static neon_status_t gpio_get_crm_peripheral(GPIO_TypeDef const *instance, neon_crm_peripheral_t *peripheral) {
    if (peripheral == NULL) {
        return NEON_INVALID_PARAM;
    }

    if (instance == GPIOA) {
        *peripheral = NEON_CRM_PERIPHERAL_GPIOA;
    } else if (instance == GPIOB) {
        *peripheral = NEON_CRM_PERIPHERAL_GPIOB;
    } else if (instance == GPIOC) {
        *peripheral = NEON_CRM_PERIPHERAL_GPIOC;
    } else if (instance == GPIOD) {
        *peripheral = NEON_CRM_PERIPHERAL_GPIOD;
    } else if (instance == GPIOE) {
        *peripheral = NEON_CRM_PERIPHERAL_GPIOE;
    } else if (instance == GPIOF) {
        *peripheral = NEON_CRM_PERIPHERAL_GPIOF;
    } else {
        return NEON_INVALID_PARAM;
    }

    return NEON_OK;
}

static void gpio_make_pad_config(const neon_gpio_config_t *init, gt32u2086_syscsr_pad_config_t *pad_config) {
    pad_config->input_enable = 1U;

    switch (init->pull) {
        case NEON_GPIO_PULL_UP:
            pad_config->pull = SYSCSR_PULL_UP;
            break;
        case NEON_GPIO_PULL_DOWN:
            pad_config->pull = SYSCSR_PULL_DOWN;
            break;
        default:
            pad_config->pull = SYSCSR_PULL_NONE;
            break;
    }

    switch (init->speed) {
        case NEON_GPIO_SPEED_MEDIUM:
            pad_config->drive = SYSCSR_DRIVE_4MA;
            break;
        case NEON_GPIO_SPEED_HIGH:
            pad_config->drive = SYSCSR_DRIVE_8MA;
            break;
        case NEON_GPIO_SPEED_VERY_HIGH:
            pad_config->drive = SYSCSR_DRIVE_12MA;
            break;
        default:
            pad_config->drive = SYSCSR_DRIVE_2MA;
            break;
    }

    pad_config->schmitt_enable = (init->schmitt == NEON_GPIO_SCHMITT_ENABLE) ? 1U : 0U;
    pad_config->slew_rate = (init->slew_rate == NEON_GPIO_SLEW_FAST) ? SYSCSR_SLEW_FAST : SYSCSR_SLEW_SLOW;
}
