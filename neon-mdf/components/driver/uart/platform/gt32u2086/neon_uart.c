/**
 * @file neon_uart.c
 * @brief Implementation for UART (GT32U2086 UART0-UART4).
 * @details
 * Register behavior follows GT32U2086 TRM v1.0 Chapter 8 (DTI USART controller).
 * Pin routes follow the 80-QFN Base/Testchip 38-GPIO pinout.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "uart/neon_uart.h"
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include "syscsr/platform/gt32u2086/neon_syscsr_internal.h"
#include <stddef.h>
#include <string.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define UART_INSTANCE_COUNT 5U
#define UART_CONTEXT_PIN_AUTO (1U << 0)
#define UART_TEMT_WAIT_POLLS 1000000U
#define UART_MAX_BAUD_RATE 0x00FFFFFFU
#define UART_INTERRUPT_POLICY_MASK (NEON_UART_INTERRUPT_AUTO_CLEAR | NEON_UART_INTERRUPT_MANUAL_CLEAR)

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static uint32_t gt32u2086_uart_fcr_shadow[UART_INSTANCE_COUNT];
static neon_uart_handle_t *gt32u2086_uart_owner[UART_INSTANCE_COUNT];
static neon_uart_config_t uart_configs[UART_INSTANCE_COUNT];
static gt32u2086_syscsr_pin_group_t uart_pins[UART_INSTANCE_COUNT];
static uint32_t uart_dma_mask[UART_INSTANCE_COUNT];

/* 80-QFN Base/Testchip TX/RX pin routes for UART0-UART4. */
static const gt32u2086_syscsr_pin_route_t uart_pin_routes[UART_INSTANCE_COUNT][2] = {
    {{SYSCSR_PIN_51, SYSCSR_PIN_FUNCTION_UART0_TX}, {SYSCSR_PIN_52, SYSCSR_PIN_FUNCTION_UART0_RX}},
    {{SYSCSR_PIN_58, SYSCSR_PIN_FUNCTION_UART1_TX}, {SYSCSR_PIN_59, SYSCSR_PIN_FUNCTION_UART1_RX}},
    {{SYSCSR_PIN_12, SYSCSR_PIN_FUNCTION_UART2_TX}, {SYSCSR_PIN_13, SYSCSR_PIN_FUNCTION_UART2_RX}},
    {{SYSCSR_PIN_24, SYSCSR_PIN_FUNCTION_UART3_TX}, {SYSCSR_PIN_25, SYSCSR_PIN_FUNCTION_UART3_RX}},
    {{SYSCSR_PIN_26, SYSCSR_PIN_FUNCTION_UART4_TX}, {SYSCSR_PIN_48, SYSCSR_PIN_FUNCTION_UART4_RX}},
};

static const neon_crm_peripheral_t uart_crm_table[UART_INSTANCE_COUNT] = {
    NEON_CRM_PERIPHERAL_UART0, NEON_CRM_PERIPHERAL_UART1, NEON_CRM_PERIPHERAL_UART2,
    NEON_CRM_PERIPHERAL_UART3, NEON_CRM_PERIPHERAL_UART4,
};

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static uint32_t uart_is_valid_instance(const UART_TypeDef *instance);
static uint32_t uart_get_index(const UART_TypeDef *instance);
static neon_uart_config_t *uart_config(const neon_uart_handle_t *huart);
static neon_status_t uart_validate_config(const neon_uart_config_t *config);
static neon_status_t uart_compute_baud_divisor(uint32_t clock_frequency_hz, uint32_t baud_rate,
                                               neon_uart_over_sampling_t over_sampling, uint32_t *divisor_out,
                                               uint32_t *fraction_out);
static void uart_write_baud_divisor(UART_TypeDef *instance, uint32_t divisor, uint32_t fraction);
static neon_status_t uart_apply_config(neon_uart_handle_t *huart, const neon_uart_config_t *settings, uint32_t divisor,
                                       uint32_t fraction);
static neon_status_t uart_configure_pin_route(neon_uart_handle_t *huart);
static void uart_release_pin_route(neon_uart_handle_t *huart);
static uint32_t uart_word_length_bits(neon_uart_word_length_t word_length);
static uint32_t uart_parity_bits(neon_uart_parity_t parity);
static neon_status_t uart_acquire(neon_uart_handle_t *huart, neon_uart_state_t busy_state);
static void uart_release(neon_uart_handle_t *huart);
static void uart_release_owner(neon_uart_handle_t *huart);
static neon_status_t uart_wait_tx_ready(const neon_uart_handle_t *huart, uint32_t *timeout_polls);
static neon_status_t uart_wait_rx_ready(const neon_uart_handle_t *huart, uint32_t *timeout_polls,
                                        uint32_t *line_status_out);
static void uart_update_receive_errors(neon_uart_handle_t *huart, uint32_t line_status);
static neon_status_t uart_transmit_core(neon_uart_handle_t *huart, const uint16_t *words, const uint8_t *bytes,
                                        uint16_t size, uint32_t timeout_polls);
static neon_status_t uart_receive_core(neon_uart_handle_t *huart, uint16_t *words, uint8_t *bytes, uint16_t size,
                                       uint32_t timeout_polls);
static neon_status_t uart_clear_fifo(neon_uart_handle_t *huart, uint32_t clear_bit);
static neon_status_t uart_update_interrupts(neon_uart_handle_t *huart, uint32_t interrupts, uint32_t enable);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_uart_get_default_config */
void neon_uart_get_default_config(neon_uart_config_t *config) {
    if (config == NULL) {
        return;
    }

    *config = (neon_uart_config_t){0};
    config->baud_rate = 115200U;
    config->word_length = NEON_UART_WORD_LENGTH_8B;
    config->stop_bits = NEON_UART_STOP_BITS_1;
    config->parity = NEON_UART_PARITY_NONE;
    config->over_sampling = NEON_UART_OVERSAMPLING_16;
    config->fifo_state = NEON_UART_FIFO_DISABLE;
    config->hardware_flow_control = NEON_UART_HWCONTROL_NONE;
    config->pin_config = NEON_UART_PIN_CONFIG_AUTO;
    config->bit_order = NEON_UART_BIT_ORDER_LSB;
    config->loopback_enable = 0U;
}

/** @copydoc neon_uart_get_state */
neon_uart_state_t neon_uart_get_state(const neon_uart_handle_t *huart) {
    if (huart == NULL) {
        return NEON_UART_STATE_RESET;
    }
    if (huart->state == NEON_UART_STATE_READY && uart_is_valid_instance(huart->instance) != 0U) {
        uint32_t dma = uart_dma_mask[uart_get_index(huart->instance)];
        if ((dma & (1U << NEON_UART_DMA_RX)) != 0U) {
            return NEON_UART_STATE_BUSY_RX;
        }
        if ((dma & (1U << NEON_UART_DMA_TX)) != 0U) {
            return NEON_UART_STATE_BUSY_TX;
        }
    }
    return huart->state;
}

/** @copydoc neon_uart_get_error */
uint32_t neon_uart_get_error(const neon_uart_handle_t *huart) {
    return (huart == NULL) ? NEON_UART_ERROR_NONE : huart->error_code;
}

/** @copydoc neon_uart_clear_error */
void neon_uart_clear_error(neon_uart_handle_t *huart) {
    if (huart == NULL) {
        return;
    }
    uint32_t primask = neon_irq_save();
    huart->error_code = NEON_UART_ERROR_NONE;
    huart->clock_status = 0U;
    neon_irq_restore(primask);
}

/** @copydoc neon_uart_get_clock_status */
neon_status_t neon_uart_get_clock_status(neon_uart_handle_t *huart, neon_uart_clock_status_t *status) {
    if (huart == NULL || status == NULL || uart_is_valid_instance(huart->instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    uint32_t primask = neon_irq_save();
    if (gt32u2086_uart_owner[uart_get_index(huart->instance)] != huart || huart->state == NEON_UART_STATE_RESET) {
        neon_irq_restore(primask);
        return NEON_ERROR;
    }
    /* CLKS is read-to-clear; combine a fresh hardware read with any previously latched fault. */
    uint32_t raw = huart->instance->CLKS;
    if ((raw & UART_CLKS_CLK_FAILURE_Msk) != 0U) {
        huart->error_code |= NEON_UART_ERROR_CLOCK;
        huart->clock_status = raw;
    } else if (huart->clock_status != 0U) {
        raw = huart->clock_status;
    }
    neon_irq_restore(primask);

    status->clock_failure = ((raw & UART_CLKS_CLK_FAILURE_Msk) != 0U) ? 1U : 0U;
    status->failure_address = (raw & UART_CLKS_ADDR_FAILURE_Msk) >> UART_CLKS_ADDR_FAILURE_Pos;
    status->is_read = ((raw & UART_CLKS_CMD_FAILURE_Msk) != 0U) ? 1U : 0U;
    status->raw_value = raw;
    return NEON_OK;
}

/** @copydoc neon_uart_init */
neon_status_t neon_uart_init(neon_uart_handle_t *huart, neon_uart_t instance) {
    if (huart == NULL || uart_is_valid_instance(instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved = neon_irq_save();
    for (uint32_t index = 0U; index < UART_INSTANCE_COUNT; ++index) {
        if (gt32u2086_uart_owner[index] == huart) {
            neon_irq_restore(saved);
            return NEON_BUSY;
        }
    }
    if (gt32u2086_uart_owner[uart_get_index(instance)] != NULL) {
        neon_irq_restore(saved);
        return NEON_BUSY;
    }
    memset(huart, 0, sizeof(*huart));
    huart->instance = instance;
    huart->state = NEON_UART_STATE_INITIALIZED;
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_uart_set_config */
neon_status_t neon_uart_set_config(neon_uart_handle_t *huart, const neon_uart_config_t *config) {
    if (huart == NULL || config == NULL || uart_is_valid_instance(huart->instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = uart_validate_config(config);
    if (status != NEON_OK) {
        return status;
    }

    /* Validate baud divisor once before tearing down any active UART handle. */
    uint32_t clock_hz =
        (config->clock_frequency_hz != 0U) ? config->clock_frequency_hz : neon_crm_get_system_clock_frequency();
    uint32_t divisor = 0U;
    uint32_t fraction = 0U;
    status = uart_compute_baud_divisor(clock_hz, config->baud_rate, config->over_sampling, &divisor, &fraction);
    if (status != NEON_OK) {
        return status;
    }

    if (huart->state == NEON_UART_STATE_READY) {
        status = neon_uart_deinit(huart);
        if (status != NEON_OK) {
            return status;
        }
        huart->state = NEON_UART_STATE_INITIALIZED;
    }
    return uart_apply_config(huart, config, divisor, fraction);
}

/** @copydoc neon_uart_get_config */
neon_status_t neon_uart_get_config(const neon_uart_handle_t *huart, neon_uart_config_t *config) {
    if (huart == NULL || config == NULL || uart_is_valid_instance(huart->instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved = neon_irq_save();
    neon_status_t status = NEON_ERROR;
    if (gt32u2086_uart_owner[uart_get_index(huart->instance)] == huart) {
        status = NEON_BUSY;
        if (huart->state == NEON_UART_STATE_READY) {
            memcpy(config, uart_config(huart), sizeof(*config));
            status = NEON_OK;
        }
    }
    neon_irq_restore(saved);
    return status;
}

/** @copydoc neon_uart_get_instance */
neon_uart_t neon_uart_get_instance(const neon_uart_handle_t *huart) {
    return (huart == NULL) ? NULL : huart->instance;
}

/** @copydoc neon_uart_deinit */
neon_status_t neon_uart_deinit(neon_uart_handle_t *huart) {
    if (huart == NULL || uart_is_valid_instance(huart->instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    if (huart->state == NEON_UART_STATE_INITIALIZED) {
        huart->state = NEON_UART_STATE_RESET;
        return NEON_OK;
    }
    if (huart->state == NEON_UART_STATE_RESET) {
        return NEON_OK;
    }

    neon_status_t status = uart_acquire(huart, NEON_UART_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }

    uint32_t index = uart_get_index(huart->instance);
    neon_crm_peripheral_t peripheral = uart_crm_table[index];

    /* Mask interrupts before pulsing CRM reset, which restores all UART registers. */
    huart->instance->LCR &= ~UART_LCR_DLAB_Msk;
    huart->instance->IER_DLM = 0U;

    gt32u2086_uart_fcr_shadow[index] = 0U;
    status = neon_crm_peripheral_reset(peripheral);
    uart_release_pin_route(huart);
    neon_status_t clk_status = neon_crm_peripheral_clock_disable(peripheral);
    if (status == NEON_OK) {
        status = clk_status;
    }

    huart->error_code = NEON_UART_ERROR_NONE;
    huart->clock_status = 0U;
    uart_release_owner(huart);
    return status;
}

/** @copydoc neon_uart_set_baud_rate */
neon_status_t neon_uart_set_baud_rate(neon_uart_handle_t *huart, uint32_t baud_rate) {
    if (huart == NULL || uart_is_valid_instance(huart->instance) == 0U || baud_rate == 0U ||
        baud_rate > UART_MAX_BAUD_RATE) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = uart_acquire(huart, NEON_UART_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }

    neon_uart_config_t *cfg = uart_config(huart);
    uint32_t clock_hz =
        (cfg->clock_frequency_hz != 0U) ? cfg->clock_frequency_hz : neon_crm_get_system_clock_frequency();
    uint32_t divisor = 0U;
    uint32_t fraction = 0U;
    status = uart_compute_baud_divisor(clock_hz, baud_rate, cfg->over_sampling, &divisor, &fraction);
    if (status == NEON_OK) {
        /* Wait for transmitter shift register idle before changing baud divisor (TRM §8.4.4). */
        uint32_t remaining = UART_TEMT_WAIT_POLLS;
        while ((huart->instance->LSR & UART_LSR_TEMT_Msk) == 0U) {
            if (remaining-- == 0U) {
                uart_release(huart);
                return NEON_TIMEOUT;
            }
        }
        uart_write_baud_divisor(huart->instance, divisor, fraction);
        cfg->baud_rate = baud_rate;
    }
    uart_release(huart);
    return status;
}

/** @copydoc neon_uart_set_break */
neon_status_t neon_uart_set_break(neon_uart_handle_t *huart, uint8_t enable) {
    if (huart == NULL || uart_is_valid_instance(huart->instance) == 0U || enable > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = uart_acquire(huart, NEON_UART_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t primask = neon_irq_save();
    if (enable != 0U) {
        huart->instance->LCR |= UART_LCR_BC_Msk;
    } else {
        huart->instance->LCR &= ~UART_LCR_BC_Msk;
    }
    neon_irq_restore(primask);
    uart_release(huart);
    return NEON_OK;
}

/** @copydoc neon_uart_set_loopback */
neon_status_t neon_uart_set_loopback(neon_uart_handle_t *huart, uint8_t enable) {
    if (huart == NULL || uart_is_valid_instance(huart->instance) == 0U || enable > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = uart_acquire(huart, NEON_UART_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t primask = neon_irq_save();
    if (enable != 0U) {
        huart->instance->MCR |= UART_MCR_LOOP_Msk;
    } else {
        huart->instance->MCR &= ~UART_MCR_LOOP_Msk;
    }
    uart_config(huart)->loopback_enable = enable;
    neon_irq_restore(primask);
    uart_release(huart);
    return NEON_OK;
}

/** @copydoc neon_uart_configure_9bit_address */
neon_status_t neon_uart_configure_9bit_address(neon_uart_handle_t *huart, const neon_uart_address_config_t *config) {
    if (huart == NULL || config == NULL || uart_is_valid_instance(huart->instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    /* Load logical narrow fields as full 32-bit words for word-only SRAM compliance. */
    const volatile neon_uart_address_config_t *vcfg = config;
    uint32_t rx_addr = vcfg->rx_address;
    uint32_t tx_addr = vcfg->tx_address;
    uint32_t match_en = vcfg->address_match_enable;
    uint32_t tx_9bit = vcfg->transmit_9bit_thr;
    if (rx_addr > 0xFFU || tx_addr > 0xFFU || match_en > 1U || tx_9bit > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = uart_acquire(huart, NEON_UART_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    if (uart_config(huart)->word_length != NEON_UART_WORD_LENGTH_9B) {
        uart_release(huart);
        return NEON_NOT_SUPPORTED;
    }

    uint32_t lcr_ext = UART_LCR_EXT_DLS_E_Msk;
    if (match_en != 0U) {
        lcr_ext |= UART_LCR_EXT_ADDR_MATCH_Msk;
    }
    if (tx_9bit != 0U) {
        lcr_ext |= UART_LCR_EXT_TRANSMIT_MODE_Msk;
    }
    huart->instance->RAR = rx_addr;
    huart->instance->TAR = tx_addr;
    huart->instance->LCR_EXT = lcr_ext;
    uart_release(huart);
    return NEON_OK;
}

/** @copydoc neon_uart_send_9bit_address */
neon_status_t neon_uart_send_9bit_address(neon_uart_handle_t *huart, uint8_t address, uint32_t timeout_polls) {
    if (huart == NULL || uart_is_valid_instance(huart->instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = uart_acquire(huart, NEON_UART_STATE_BUSY_TX);
    if (status != NEON_OK) {
        return status;
    }
    if (uart_config(huart)->word_length != NEON_UART_WORD_LENGTH_9B ||
        (huart->instance->LCR_EXT & UART_LCR_EXT_TRANSMIT_MODE_Msk) != 0U) {
        uart_release(huart);
        return NEON_NOT_SUPPORTED;
    }

    huart->instance->TAR = (uint32_t)address & UART_TAR_ADDR_Msk;
    huart->instance->LCR_EXT |= UART_LCR_EXT_SEND_ADDR_Msk;
    while ((huart->instance->LCR_EXT & UART_LCR_EXT_SEND_ADDR_Msk) != 0U) {
        if (timeout_polls-- == 0U) {
            uart_release(huart);
            return NEON_TIMEOUT;
        }
    }
    uart_release(huart);
    return NEON_OK;
}

/** @copydoc neon_uart_transmit */
neon_status_t neon_uart_transmit(neon_uart_handle_t *huart, const uint8_t *data, uint16_t size,
                                 uint32_t timeout_polls) {
    if (huart == NULL || uart_is_valid_instance(huart->instance) == 0U || (data == NULL && size != 0U)) {
        return NEON_INVALID_PARAM;
    }
    return uart_transmit_core(huart, NULL, data, size, timeout_polls);
}

/** @copydoc neon_uart_receive */
neon_status_t neon_uart_receive(neon_uart_handle_t *huart, uint8_t *data, uint16_t size, uint32_t timeout_polls) {
    if (huart == NULL || uart_is_valid_instance(huart->instance) == 0U || (data == NULL && size != 0U)) {
        return NEON_INVALID_PARAM;
    }
    return uart_receive_core(huart, NULL, data, size, timeout_polls);
}

/** @copydoc neon_uart_try_receive */
neon_status_t neon_uart_try_receive(neon_uart_handle_t *huart, uint32_t *data) {
    if (huart == NULL || data == NULL || ((uintptr_t)data & 3U) != 0U ||
        uart_is_valid_instance(huart->instance) == 0U) {
        return NEON_INVALID_PARAM;
    }

    /* Serialize only this register snapshot/pop; TX may remain BUSY_TX while interrupted. */
    uint32_t saved = neon_irq_save();
    uint32_t index = uart_get_index(huart->instance);
    if (gt32u2086_uart_owner[index] != huart) {
        neon_irq_restore(saved);
        return NEON_ERROR;
    }
    if ((huart->state != NEON_UART_STATE_READY && huart->state != NEON_UART_STATE_BUSY_TX) ||
        (uart_dma_mask[index] & (1U << NEON_UART_DMA_RX)) != 0U ||
        (huart->instance->LCR & UART_LCR_DLAB_Msk) != 0U) {
        neon_irq_restore(saved);
        return NEON_BUSY;
    }

    huart->error_code = NEON_UART_ERROR_NONE;
    huart->clock_status = 0U;
    /* One LSR snapshot retains errors that a second status read may lose. */
    uint32_t line_status = huart->instance->LSR;
    uint32_t ready = line_status & UART_LSR_DR_Msk;
    uart_update_receive_errors(huart, line_status);

    neon_status_t status = NEON_TIMEOUT;
    if (huart->error_code != NEON_UART_ERROR_NONE) {
        if (ready != 0U) {
            (void)huart->instance->RBR_DLL_THR;
        }
        status = NEON_ERROR;
    } else if (ready != 0U) {
        *data = huart->instance->RBR_DLL_THR & UART_RBR_RDATA_Msk;
        status = NEON_OK;
    }
    neon_irq_restore(saved);
    return status;
}

/** @copydoc neon_uart_wait_tx_complete */
neon_status_t neon_uart_wait_tx_complete(neon_uart_handle_t *huart, uint32_t timeout_polls) {
    if (huart == NULL || uart_is_valid_instance(huart->instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = uart_acquire(huart, NEON_UART_STATE_BUSY_TX);
    if (status != NEON_OK) {
        return status;
    }
    while ((huart->instance->LSR & UART_LSR_TEMT_Msk) == 0U) {
        if (timeout_polls == 0U) {
            uart_release(huart);
            return NEON_TIMEOUT;
        }
        --timeout_polls;
    }
    uart_release(huart);
    return NEON_OK;
}

/** @copydoc neon_uart_set_dma */
neon_status_t neon_uart_set_dma(neon_uart_handle_t *huart, neon_uart_dma_direction_t direction, uint16_t count) {
    neon_uart_dma_config_t config = {
        .mode = NEON_UART_DMA_SINGLE,
        .burst_length = NEON_UART_DMA_BURST_2,
        .count = count,
    };
    return neon_uart_configure_dma(huart, direction, &config);
}

/** @copydoc neon_uart_configure_dma */
neon_status_t neon_uart_configure_dma(neon_uart_handle_t *huart, neon_uart_dma_direction_t direction,
                                      const neon_uart_dma_config_t *config) {
    if (huart == NULL || config == NULL || uart_is_valid_instance(huart->instance) == 0U ||
        (direction != NEON_UART_DMA_RX && direction != NEON_UART_DMA_TX)) {
        return NEON_INVALID_PARAM;
    }
    const volatile neon_uart_dma_config_t *vcfg = config;
    uint32_t mode = (uint32_t)vcfg->mode;
    uint32_t burst_length = (uint32_t)vcfg->burst_length;
    uint32_t count = vcfg->count;
    if (mode > (uint32_t)NEON_UART_DMA_BURST || burst_length > (uint32_t)NEON_UART_DMA_BURST_16 || count > 0xFFFFU) {
        return NEON_INVALID_PARAM;
    }

    uint32_t dir_bit = 1U << (uint32_t)direction;
    uint32_t saved = neon_irq_save();
    uint32_t index = uart_get_index(huart->instance);
    if (gt32u2086_uart_owner[index] != huart) {
        neon_irq_restore(saved);
        return NEON_ERROR;
    }
    if (huart->state != NEON_UART_STATE_READY || (count != 0U && (uart_dma_mask[index] & dir_bit) != 0U)) {
        neon_irq_restore(saved);
        return NEON_BUSY;
    }
    if (count != 0U && (uart_configs[index].fifo_state != NEON_UART_FIFO_ENABLE ||
                        uart_configs[index].word_length != NEON_UART_WORD_LENGTH_8B)) {
        neon_irq_restore(saved);
        return NEON_NOT_SUPPORTED;
    }

    /* DMA_RX and DMA_TX share identical field layouts on GT32U2086. */
    volatile uint32_t *control = (direction == NEON_UART_DMA_RX) ? &huart->instance->DMA_RX : &huart->instance->DMA_TX;
    uint32_t other_active = uart_dma_mask[index] & ~dir_bit;
    uint32_t was_active = uart_dma_mask[index] & dir_bit;
    uint32_t prev_ctrl = *control;
    *control = 0U;

    neon_status_t status = NEON_OK;
    if (count != 0U) {
        /* Avoid reading IIR when idle or while the opposite DMA direction is active,
         * since reading IIR clears both DMA TRAN_DONE flags and manual-clear errors. */
        if (other_active == 0U && (prev_ctrl & UART_DMA_RX_TRAN_DONE_Msk) != 0U) {
            (void)huart->instance->IIR_FCR;
        }
        if (other_active == 0U) {
            huart->error_code = NEON_UART_ERROR_NONE;
            huart->clock_status = 0U;
        }
        uart_dma_mask[index] |= dir_bit;
        neon_dmb();
        uint32_t reg_val = (count << UART_DMA_RX_TOTAL_BYTES_Pos) |
                           (burst_length << UART_DMA_RX_MAX_BURST_LEN_Pos) | UART_DMA_RX_ENABLE_Msk;
        if (mode == (uint32_t)NEON_UART_DMA_BURST) {
            reg_val |= UART_DMA_RX_BURST_MODE_Msk;
        }
        *control = reg_val;
    } else {
        if (was_active != 0U && direction == NEON_UART_DMA_RX) {
            uart_update_receive_errors(huart, huart->instance->LSR);
            if (huart->error_code != NEON_UART_ERROR_NONE) {
                status = NEON_ERROR;
            }
        }
        /* Acknowledge DMA_DONE via IIR only when this direction was active and the other is idle. */
        if (was_active != 0U && other_active == 0U) {
            (void)huart->instance->IIR_FCR;
        }
        uart_dma_mask[index] &= ~dir_bit;
        neon_dsb();
    }
    neon_irq_restore(saved);
    return status;
}

/** @copydoc neon_uart_is_dma_complete */
neon_status_t neon_uart_is_dma_complete(const neon_uart_handle_t *huart, neon_uart_dma_direction_t direction,
                                        uint32_t *complete) {
    if (huart == NULL || complete == NULL || uart_is_valid_instance(huart->instance) == 0U ||
        (direction != NEON_UART_DMA_RX && direction != NEON_UART_DMA_TX)) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_uart_owner[uart_get_index(huart->instance)] != huart || huart->state == NEON_UART_STATE_RESET) {
        return NEON_ERROR;
    }
    uint32_t control = (direction == NEON_UART_DMA_RX) ? huart->instance->DMA_RX : huart->instance->DMA_TX;
    *complete = ((control & UART_DMA_RX_TRAN_DONE_Msk) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_uart_transmit_words */
neon_status_t neon_uart_transmit_words(neon_uart_handle_t *huart, const uint16_t *data, uint16_t size,
                                       uint32_t timeout_polls) {
    if (huart == NULL || uart_is_valid_instance(huart->instance) == 0U || (data == NULL && size != 0U)) {
        return NEON_INVALID_PARAM;
    }
    return uart_transmit_core(huart, data, NULL, size, timeout_polls);
}

/** @copydoc neon_uart_receive_words */
neon_status_t neon_uart_receive_words(neon_uart_handle_t *huart, uint16_t *data, uint16_t size,
                                      uint32_t timeout_polls) {
    if (huart == NULL || uart_is_valid_instance(huart->instance) == 0U || (data == NULL && size != 0U)) {
        return NEON_INVALID_PARAM;
    }
    return uart_receive_core(huart, data, NULL, size, timeout_polls);
}

/** @copydoc neon_uart_enable_interrupt */
neon_status_t neon_uart_enable_interrupt(neon_uart_handle_t *huart, uint32_t interrupts) {
    return uart_update_interrupts(huart, interrupts, 1U);
}

/** @copydoc neon_uart_disable_interrupt */
neon_status_t neon_uart_disable_interrupt(neon_uart_handle_t *huart, uint32_t interrupts) {
    return uart_update_interrupts(huart, interrupts, 0U);
}

/** @copydoc neon_uart_get_interrupt_id */
neon_status_t neon_uart_get_interrupt_id(const neon_uart_handle_t *huart, neon_uart_interrupt_id_t *interrupt_id) {
    if (huart == NULL || interrupt_id == NULL || uart_is_valid_instance(huart->instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_uart_owner[uart_get_index(huart->instance)] != huart || huart->state == NEON_UART_STATE_RESET) {
        return NEON_ERROR;
    }

    /* One read also acknowledges manual-clear interrupts and DMA_DONE flags. */
    uint32_t iir = huart->instance->IIR_FCR;
    if ((iir & UART_IIR_IPEND_Msk) == 0U) {
        *interrupt_id = NEON_UART_INTERRUPT_ID_NONE;
        return NEON_OK;
    }
    uint32_t raw_id = (iir & UART_IIR_INTID_Msk) >> UART_IIR_INTID_Pos;
    switch (raw_id) {
        case NEON_UART_INTERRUPT_ID_NONE:
        case NEON_UART_INTERRUPT_ID_TX_FULL:
        case NEON_UART_INTERRUPT_ID_RX_READY:
        case NEON_UART_INTERRUPT_ID_LINE_ERROR:
        case NEON_UART_INTERRUPT_ID_BREAK:
        case NEON_UART_INTERRUPT_ID_DMA_TX_DONE:
        case NEON_UART_INTERRUPT_ID_DMA_RX_DONE:
            *interrupt_id = (neon_uart_interrupt_id_t)raw_id;
            break;
        default:
            *interrupt_id = NEON_UART_INTERRUPT_ID_UNKNOWN;
            break;
    }
    return NEON_OK;
}

/** @copydoc neon_uart_is_interrupt_pending */
neon_status_t neon_uart_is_interrupt_pending(const neon_uart_handle_t *huart, uint32_t *pending) {
    if (huart == NULL || pending == NULL || uart_is_valid_instance(huart->instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_uart_owner[uart_get_index(huart->instance)] != huart || huart->state == NEON_UART_STATE_RESET) {
        return NEON_ERROR;
    }
    *pending = ((huart->instance->IIR_FCR & UART_IIR_IPEND_Msk) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_uart_clear_rx_fifo */
neon_status_t neon_uart_clear_rx_fifo(neon_uart_handle_t *huart) {
    return uart_clear_fifo(huart, UART_FCR_RXCLR_Msk);
}

/** @copydoc neon_uart_clear_tx_fifo */
neon_status_t neon_uart_clear_tx_fifo(neon_uart_handle_t *huart) {
    return uart_clear_fifo(huart, UART_FCR_TXCLR_Msk);
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static uint32_t uart_is_valid_instance(const UART_TypeDef *instance) {
    return (instance == UART0 || instance == UART1 || instance == UART2 || instance == UART3 || instance == UART4) ? 1U
                                                                                                                   : 0U;
}

static uint32_t uart_get_index(const UART_TypeDef *instance) {
    if (instance == UART1) {
        return 1U;
    }
    if (instance == UART2) {
        return 2U;
    }
    if (instance == UART3) {
        return 3U;
    }
    if (instance == UART4) {
        return 4U;
    }
    return 0U;
}

static neon_uart_config_t *uart_config(const neon_uart_handle_t *huart) {
    return &uart_configs[uart_get_index(huart->instance)];
}

static neon_status_t uart_validate_config(const neon_uart_config_t *config) {
    if (config->baud_rate == 0U || config->baud_rate > UART_MAX_BAUD_RATE ||
        (uint32_t)config->word_length > NEON_UART_WORD_LENGTH_9B ||
        (uint32_t)config->stop_bits > NEON_UART_STOP_BITS_1_5 || (uint32_t)config->parity > NEON_UART_PARITY_SPACE ||
        (uint32_t)config->over_sampling > NEON_UART_OVERSAMPLING_8 ||
        (uint32_t)config->fifo_state > NEON_UART_FIFO_ENABLE ||
        (uint32_t)config->hardware_flow_control > NEON_UART_HWCONTROL_RTS_AUTO_FLOW ||
        (uint32_t)config->pin_config > NEON_UART_PIN_CONFIG_KEEP ||
        (uint32_t)config->bit_order > NEON_UART_BIT_ORDER_MSB || config->loopback_enable > 1U) {
        return NEON_INVALID_PARAM;
    }
    /* GT32U2086 TRM pp. 344/362: RTS/CTS pins are not bonded on any UART instance. */
    if (config->hardware_flow_control != NEON_UART_HWCONTROL_NONE) {
        return NEON_NOT_SUPPORTED;
    }
    /* TRM Table 8-5: STB=1 produces 1.5 stop bits for 5-bit frames and 2 stop bits otherwise. */
    if (config->word_length == NEON_UART_WORD_LENGTH_5B && config->stop_bits == NEON_UART_STOP_BITS_2) {
        return NEON_NOT_SUPPORTED;
    }
    if (config->word_length != NEON_UART_WORD_LENGTH_5B && config->stop_bits == NEON_UART_STOP_BITS_1_5) {
        return NEON_NOT_SUPPORTED;
    }
    return NEON_OK;
}

static neon_status_t uart_compute_baud_divisor(uint32_t clock_frequency_hz, uint32_t baud_rate,
                                               neon_uart_over_sampling_t over_sampling, uint32_t *divisor_out,
                                               uint32_t *fraction_out) {
    if (clock_frequency_hz == 0U || baud_rate == 0U || baud_rate > UART_MAX_BAUD_RATE) {
        return NEON_INVALID_PARAM;
    }

    uint32_t oversampling = (over_sampling == NEON_UART_OVERSAMPLING_8) ? 8U : 16U;
    uint32_t denominator = baud_rate * oversampling;
    if (denominator == 0U || clock_frequency_hz < denominator) {
        return NEON_INVALID_PARAM;
    }

    uint32_t divisor = clock_frequency_hz / denominator;
    uint32_t scaled_rem = clock_frequency_hz % denominator;
    uint32_t scaled_den = denominator;
    /* Scale down before multiplying by 16 to avoid 32-bit overflow without 64-bit libgcc division. */
    while (scaled_den >= 0x08000000U) {
        scaled_rem >>= 1U;
        scaled_den >>= 1U;
    }
    uint32_t fraction = ((scaled_rem * 16U) + (scaled_den / 2U)) / scaled_den;
    if (fraction >= 16U) {
        divisor++;
        fraction = 0U;
    }
    if (divisor == 0U || divisor > 0xFFFFU) {
        return NEON_INVALID_PARAM;
    }

    *divisor_out = divisor;
    *fraction_out = fraction;
    return NEON_OK;
}

static void uart_write_baud_divisor(UART_TypeDef *instance, uint32_t divisor, uint32_t fraction) {
    /* RBR/THR/DLL and IER/DLM share addresses; keep the DLAB window atomic against ISRs. */
    uint32_t primask = neon_irq_save();
    uint32_t lcr = instance->LCR;
    instance->LCR = lcr | UART_LCR_DLAB_Msk;
    instance->RBR_DLL_THR = divisor & UART_DLL_DLSB_Msk;
    instance->IER_DLM = (divisor >> 8U) & UART_DLM_DLSM_Msk;
    instance->DLF = (fraction << UART_DLF_DLF_Pos) & UART_DLF_DLF_Msk;
    instance->LCR = lcr & ~UART_LCR_DLAB_Msk;
    neon_irq_restore(primask);
}

static neon_status_t uart_apply_config(neon_uart_handle_t *huart, const neon_uart_config_t *settings, uint32_t divisor,
                                       uint32_t fraction) {
    uint32_t index = uart_get_index(huart->instance);
    uint32_t primask = neon_irq_save();
    if (huart->state != NEON_UART_STATE_INITIALIZED || gt32u2086_uart_owner[index] != NULL) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    gt32u2086_uart_owner[index] = huart;
    memcpy(&uart_configs[index], settings, sizeof(*settings));
    huart->state = NEON_UART_STATE_BUSY_CONFIG;
    neon_irq_restore(primask);

    huart->error_code = NEON_UART_ERROR_NONE;
    huart->clock_status = 0U;
    huart->private_context = 0U;

    neon_crm_peripheral_t peripheral = uart_crm_table[index];
    neon_status_t status = neon_crm_peripheral_clock_enable(peripheral);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(peripheral);
    }
    if (status != NEON_OK) {
        (void)neon_crm_peripheral_clock_disable(peripheral);
        uart_release_owner(huart);
        return status;
    }

    huart->instance->MDR = (settings->over_sampling == NEON_UART_OVERSAMPLING_8) ? UART_MDR_OSM_Msk : 0U;
    uart_write_baud_divisor(huart->instance, divisor, fraction);

    uint32_t lcr = uart_word_length_bits(settings->word_length) | uart_parity_bits(settings->parity);
    if (settings->stop_bits != NEON_UART_STOP_BITS_1) {
        lcr |= UART_LCR_STB_Msk;
    }
    huart->instance->LCR = lcr;
    huart->instance->LCR_EXT = (settings->word_length == NEON_UART_WORD_LENGTH_9B)
                                   ? (UART_LCR_EXT_DLS_E_Msk | UART_LCR_EXT_TRANSMIT_MODE_Msk)
                                   : 0U;

    /* FCR.FIFOEN is active-low (0=FIFO enabled, 1=non-FIFO). Clear FIFOEN before other FCR writes. */
    uint32_t fcr = (settings->fifo_state == NEON_UART_FIFO_ENABLE) ? 0U : UART_FCR_FIFOEN_Msk;
    gt32u2086_uart_fcr_shadow[index] = fcr;
    huart->instance->IIR_FCR = 0U;
    huart->instance->IIR_FCR = fcr;

    uint32_t mcr = 0U;
    if (settings->bit_order == NEON_UART_BIT_ORDER_MSB) {
        mcr |= UART_MCR_LSB_MSB_Msk;
    }
    if (settings->loopback_enable != 0U) {
        mcr |= UART_MCR_LOOP_Msk;
    }
    huart->instance->MCR = mcr;
    huart->instance->IER_DLM = 0U;

    status = uart_configure_pin_route(huart);
    if (status != NEON_OK) {
        (void)neon_crm_peripheral_reset(peripheral);
        uart_release_pin_route(huart);
        (void)neon_crm_peripheral_clock_disable(peripheral);
        uart_release_owner(huart);
        return status;
    }

    uart_release(huart);
    return NEON_OK;
}

static neon_status_t uart_configure_pin_route(neon_uart_handle_t *huart) {
    if (uart_config(huart)->pin_config == NEON_UART_PIN_CONFIG_KEEP) {
        return NEON_OK;
    }
    uint32_t index = uart_get_index(huart->instance);
    huart->private_context |= UART_CONTEXT_PIN_AUTO;
    return gt32u2086_syscsr_configure_pins(&uart_pins[index], uart_pin_routes[index], 2U);
}

static void uart_release_pin_route(neon_uart_handle_t *huart) {
    if ((huart->private_context & UART_CONTEXT_PIN_AUTO) != 0U) {
        gt32u2086_syscsr_release_pins(&uart_pins[uart_get_index(huart->instance)]);
    }
}

static uint32_t uart_word_length_bits(neon_uart_word_length_t word_length) {
    switch (word_length) {
        case NEON_UART_WORD_LENGTH_5B:
            return 0U;
        case NEON_UART_WORD_LENGTH_6B:
            return 1U << UART_LCR_WLS_Pos;
        case NEON_UART_WORD_LENGTH_7B:
            return 2U << UART_LCR_WLS_Pos;
        case NEON_UART_WORD_LENGTH_8B:
        case NEON_UART_WORD_LENGTH_9B:
        default:
            return 3U << UART_LCR_WLS_Pos;
    }
}

static uint32_t uart_parity_bits(neon_uart_parity_t parity) {
    switch (parity) {
        case NEON_UART_PARITY_ODD:
            return UART_LCR_PEN_Msk;
        case NEON_UART_PARITY_EVEN:
            return UART_LCR_PEN_Msk | UART_LCR_EPS_Msk;
        case NEON_UART_PARITY_MARK:
            return UART_LCR_PEN_Msk | UART_LCR_SP_Msk;
        case NEON_UART_PARITY_SPACE:
            return UART_LCR_PEN_Msk | UART_LCR_EPS_Msk | UART_LCR_SP_Msk;
        case NEON_UART_PARITY_NONE:
        default:
            return 0U;
    }
}

static neon_status_t uart_acquire(neon_uart_handle_t *huart, neon_uart_state_t busy_state) {
    uint32_t primask = neon_irq_save();
    uint32_t index = uart_get_index(huart->instance);
    if (gt32u2086_uart_owner[index] != huart || huart->state == NEON_UART_STATE_RESET) {
        neon_irq_restore(primask);
        return NEON_ERROR;
    }
    if (huart->state != NEON_UART_STATE_READY) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    uint32_t dma = uart_dma_mask[index];
    if ((busy_state == NEON_UART_STATE_BUSY_CONFIG && dma != 0U) ||
        (busy_state == NEON_UART_STATE_BUSY_TX && (dma & (1U << NEON_UART_DMA_TX)) != 0U) ||
        (busy_state == NEON_UART_STATE_BUSY_RX && (dma & (1U << NEON_UART_DMA_RX)) != 0U)) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    huart->state = busy_state;
    neon_irq_restore(primask);
    return NEON_OK;
}

static void uart_release(neon_uart_handle_t *huart) {
    uint32_t primask = neon_irq_save();
    huart->state = NEON_UART_STATE_READY;
    neon_irq_restore(primask);
}

static void uart_release_owner(neon_uart_handle_t *huart) {
    uint32_t primask = neon_irq_save();
    uint32_t index = uart_get_index(huart->instance);
    uart_dma_mask[index] = 0U;
    gt32u2086_uart_owner[index] = NULL;
    huart->private_context = 0U;
    huart->state = NEON_UART_STATE_RESET;
    neon_irq_restore(primask);
}

static neon_status_t uart_wait_tx_ready(const neon_uart_handle_t *huart, uint32_t *timeout_polls) {
    /* LSR.THRF=1 means TX holding/FIFO is full; write only when THRF=0. */
    while ((huart->instance->LSR & UART_LSR_THRF_Msk) != 0U) {
        if (*timeout_polls == 0U) {
            return NEON_TIMEOUT;
        }
        (*timeout_polls)--;
    }
    return NEON_OK;
}

static neon_status_t uart_wait_rx_ready(const neon_uart_handle_t *huart, uint32_t *timeout_polls,
                                        uint32_t *line_status_out) {
    for (;;) {
        uint32_t lsr = huart->instance->LSR;
        if ((lsr & UART_LSR_DR_Msk) != 0U) {
            if (line_status_out != NULL) {
                *line_status_out = lsr;
            }
            return NEON_OK;
        }
        if (*timeout_polls == 0U) {
            return NEON_TIMEOUT;
        }
        (*timeout_polls)--;
    }
}

static void uart_update_receive_errors(neon_uart_handle_t *huart, uint32_t line_status) {
    if ((line_status & UART_LSR_OE_Msk) != 0U) {
        huart->error_code |= NEON_UART_ERROR_OVERRUN;
    }
    if ((line_status & UART_LSR_PE_Msk) != 0U) {
        huart->error_code |= NEON_UART_ERROR_PARITY;
    }
    if ((line_status & UART_LSR_FE_Msk) != 0U) {
        huart->error_code |= NEON_UART_ERROR_FRAME;
    }
    if ((line_status & UART_LSR_BI_Msk) != 0U) {
        huart->error_code |= NEON_UART_ERROR_BREAK;
    }
    if ((line_status & UART_LSR_RXFIFOERR_Msk) != 0U) {
        huart->error_code |= NEON_UART_ERROR_RX_FIFO;
    }

    /* CLKS is read-to-clear; latch only when a clock failure actually occurred. */
    uint32_t clock_status = huart->instance->CLKS;
    if ((clock_status & UART_CLKS_CLK_FAILURE_Msk) != 0U) {
        huart->error_code |= NEON_UART_ERROR_CLOCK;
        huart->clock_status = clock_status;
    }
}

static neon_status_t uart_transmit_core(neon_uart_handle_t *huart, const uint16_t *words, const uint8_t *bytes,
                                        uint16_t size, uint32_t timeout_polls) {
    neon_status_t status = uart_acquire(huart, NEON_UART_STATE_BUSY_TX);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t is_9bit = (uart_config(huart)->word_length == NEON_UART_WORD_LENGTH_9B) ? 1U : 0U;
    uint32_t thr_9bit = (huart->instance->LCR_EXT & UART_LCR_EXT_TRANSMIT_MODE_Msk) != 0U;
    /* In 9-bit mode with TRANSMIT_MODE=0, THR is 8-bit data (byte API allowed); with TRANSMIT_MODE=1, use word API. */
    if ((words != NULL && is_9bit == 0U) || (words == NULL && is_9bit != 0U && thr_9bit != 0U)) {
        uart_release(huart);
        return NEON_NOT_SUPPORTED;
    }

    huart->instance->LCR &= ~UART_LCR_DLAB_Msk;
    for (uint16_t index = 0U; index < size; index++) {
        status = uart_wait_tx_ready(huart, &timeout_polls);
        if (status != NEON_OK) {
            uart_release(huart);
            return status;
        }
        uint32_t data = 0U;
        if (words != NULL) {
            memcpy(&data, &words[index], sizeof(words[index]));
        } else {
            memcpy(&data, &bytes[index], sizeof(bytes[index]));
        }
        huart->instance->RBR_DLL_THR = data & UART_THR_TDATA_Msk;
    }

    /* All data is queued; wire completion is a separate TEMT check. */
    uart_release(huart);
    return NEON_OK;
}

static neon_status_t uart_receive_core(neon_uart_handle_t *huart, uint16_t *words, uint8_t *bytes, uint16_t size,
                                       uint32_t timeout_polls) {
    const uint32_t line_error_mask =
        UART_LSR_OE_Msk | UART_LSR_PE_Msk | UART_LSR_FE_Msk | UART_LSR_BI_Msk | UART_LSR_RXFIFOERR_Msk;

    neon_status_t status = uart_acquire(huart, NEON_UART_STATE_BUSY_RX);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t is_9bit = (uart_config(huart)->word_length == NEON_UART_WORD_LENGTH_9B) ? 1U : 0U;
    if ((words != NULL && is_9bit == 0U) || (words == NULL && is_9bit != 0U)) {
        uart_release(huart);
        return NEON_NOT_SUPPORTED;
    }

    huart->error_code = NEON_UART_ERROR_NONE;
    huart->clock_status = 0U;
    huart->instance->LCR &= ~UART_LCR_DLAB_Msk;
    for (uint16_t index = 0U; index < size; index++) {
        uint32_t line_status = 0U;
        status = uart_wait_rx_ready(huart, &timeout_polls, &line_status);
        if (status != NEON_OK) {
            uart_release(huart);
            return status;
        }

        /* Reuse the single LSR snapshot from uart_wait_rx_ready so clear-on-read errors are preserved. */
        uart_update_receive_errors(huart, line_status);
        if ((line_status & line_error_mask) != 0U || huart->error_code != NEON_UART_ERROR_NONE) {
            /* Read RBR to discard the erroneous element before reporting error. */
            (void)huart->instance->RBR_DLL_THR;
            uart_release(huart);
            return NEON_ERROR;
        }

        const uint32_t data = huart->instance->RBR_DLL_THR & UART_RBR_RDATA_Msk;
        if (words != NULL) {
            memcpy(&words[index], &data, sizeof(words[index]));
        } else {
            memcpy(&bytes[index], &data, sizeof(bytes[index]));
        }
    }

    uart_release(huart);
    return NEON_OK;
}

static neon_status_t uart_clear_fifo(neon_uart_handle_t *huart, uint32_t clear_bit) {
    if (huart == NULL || uart_is_valid_instance(huart->instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = uart_acquire(huart, NEON_UART_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }

    uint32_t index = uart_get_index(huart->instance);
    uint32_t primask = neon_irq_save();
    uint32_t shadow = gt32u2086_uart_fcr_shadow[index];
    if ((shadow & UART_FCR_FIFOEN_Msk) != 0U) {
        /* Toggling non-FIFO mode would clear both directions, not just one. */
        neon_irq_restore(primask);
        uart_release(huart);
        return NEON_NOT_SUPPORTED;
    }
    huart->instance->IIR_FCR = shadow | clear_bit;
    huart->instance->IIR_FCR = shadow;
    neon_irq_restore(primask);
    uart_release(huart);
    return NEON_OK;
}

static neon_status_t uart_update_interrupts(neon_uart_handle_t *huart, uint32_t interrupts, uint32_t enable) {
    if (huart == NULL || uart_is_valid_instance(huart->instance) == 0U ||
        (interrupts & ~(NEON_UART_INTERRUPT_ALL | UART_INTERRUPT_POLICY_MASK)) != 0U ||
        (interrupts & UART_INTERRUPT_POLICY_MASK) == UART_INTERRUPT_POLICY_MASK) {
        return NEON_INVALID_PARAM;
    }

    uint32_t primask = neon_irq_save();
    if (gt32u2086_uart_owner[uart_get_index(huart->instance)] != huart || huart->state == NEON_UART_STATE_RESET) {
        neon_irq_restore(primask);
        return NEON_ERROR;
    }
    /* Never modify IER while a baud/config update holds DLAB or resets registers. */
    if (huart->state == NEON_UART_STATE_BUSY_CONFIG) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }

    huart->instance->LCR &= ~UART_LCR_DLAB_Msk;
    uint32_t ier = huart->instance->IER_DLM;
    if (enable != 0U) {
        ier |= interrupts & NEON_UART_INTERRUPT_ALL;
        if ((interrupts & NEON_UART_INTERRUPT_AUTO_CLEAR) != 0U) {
            ier &= ~UART_IER_AUCLR_Msk;
        }
        if ((interrupts & NEON_UART_INTERRUPT_MANUAL_CLEAR) != 0U) {
            ier |= UART_IER_AUCLR_Msk;
        }
    } else {
        ier &= ~(interrupts & NEON_UART_INTERRUPT_ALL);
        if ((interrupts & NEON_UART_INTERRUPT_AUTO_CLEAR) != 0U) {
            ier |= UART_IER_AUCLR_Msk;
        }
        if ((interrupts & NEON_UART_INTERRUPT_MANUAL_CLEAR) != 0U) {
            ier &= ~UART_IER_AUCLR_Msk;
        }
    }
    /* TRM §8.4.10 CAUTION: IER.AUCLR must be 1 whenever IER.ELSI is enabled;
     * otherwise a line-status/break interrupt stays level-asserted until the next start bit. */
    if (((ier & UART_IER_ELSI_Msk) != 0U) && ((ier & UART_IER_AUCLR_Msk) == 0U)) {
        neon_irq_restore(primask);
        return NEON_INVALID_PARAM;
    }
    huart->instance->IER_DLM = ier;
    neon_irq_restore(primask);
    return NEON_OK;
}
