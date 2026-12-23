/**
 * @file neon_qspi.c
 * @brief GT32U2086 QSPI SDR commands, FIFO polling and memory-mapped reads.
 * @details
 * Configuration is changed only while idle. CCR starts indirect commands;
 * AHB reads start mapped commands. Abort flushes the controller FIFOs.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "qspi/neon_qspi.h"
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include "syscsr/platform/gt32u2086/neon_syscsr_internal.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define QSPI_CCR_INSTRUCTION_Pos 0U
#define QSPI_CCR_IMODE_Pos 8U
#define QSPI_CCR_ADMODE_Pos 10U
#define QSPI_CCR_ADSIZE_Pos 12U
#define QSPI_CCR_ABMODE_Pos 14U
#define QSPI_CCR_ABSIZE_Pos 16U
#define QSPI_CCR_DCYC_Pos 18U
#define QSPI_CCR_DMODE_Pos 23U
#define QSPI_CCR_RECEIVE_EN_Pos 25U
#define QSPI_CCR_SIOO_Pos 26U
#define QSPI_CFG_FMODE_Pos 4U
#define QSPI_CFG_FMODE_Msk (3UL << QSPI_CFG_FMODE_Pos)
#define QSPI_CFG_DMA_EN_Msk (1UL << 7)
#define QSPI_CFG_TCEN_Msk (1UL << 8)
#define QSPI_CFG_SSHIFT_Msk (1UL << 13)
#define QSPI_CAR_ABORT_Msk (1UL << 0)
#define QSPI_STT_BUSY_Msk (1UL << 0)
#define QSPI_RISR_TCF_Msk (1UL << 1)
#define QSPI_RISR_TX_FULL_Msk (1UL << 2)
#define QSPI_RISR_RX_EMPTY_Msk (1UL << 5)
#define QSPI_RISR_CMD_FULL_Msk (1UL << 6)
#define QSPI_ICR_CLEAR_ALL_Msk 7UL
#define QSPI_SCLK_DIV_MASK 0x7U
#define QSPI_CFG_RESET_VALUE 0x00001C30U
#define QSPI_CFG_FMODE_INDIRECT (1U << QSPI_CFG_FMODE_Pos)
#define QSPI_CFG_FMODE_MAPPED (3U << QSPI_CFG_FMODE_Pos)

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static gt32u2086_syscsr_pin_group_t qspi_pins;
static const gt32u2086_syscsr_pin_route_t qspi_routes[] = {
    {SYSCSR_PIN_68, SYSCSR_PIN_FUNCTION_QSPI_SCK}, {SYSCSR_PIN_72, SYSCSR_PIN_FUNCTION_QSPI_SSN},
    {SYSCSR_PIN_71, SYSCSR_PIN_FUNCTION_QSPI_D0},  {SYSCSR_PIN_70, SYSCSR_PIN_FUNCTION_QSPI_D1},
    {SYSCSR_PIN_69, SYSCSR_PIN_FUNCTION_QSPI_D2},  {SYSCSR_PIN_64, SYSCSR_PIN_FUNCTION_QSPI_D3},
};

/* One command at a time; callers serialize task/interrupt access to this state. */
static uint32_t qspi_pending;
static uint32_t qspi_mapped;
static uint32_t qspi_receive;
static uint32_t qspi_bytes_remaining;
static uint32_t qspi_has_data;
static uint32_t qspi_seen_busy;
static uint32_t qspi_saved_clock;

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static neon_status_t qspi_build_command(const neon_qspi_command_t *cmd, uint32_t mapped, uint32_t *ccr);
static neon_status_t qspi_transfer_words(QSPI_TypeDef *instance, const uint32_t *tx_data, uint32_t *rx_data,
                                         uint32_t timeout_polls);
static NEON_RAMFUNC uint32_t qspi_unavailable(QSPI_TypeDef *instance);
static NEON_RAMFUNC void qspi_finish_command(QSPI_TypeDef *instance);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_qspi_get_default_config */
void neon_qspi_get_default_config(neon_qspi_config_t *config) {
    if (config != NULL) {
        *config = (neon_qspi_config_t){0};
        config->clock_divider = NEON_QSPI_CLK_DIV_2;
        config->pin_config = NEON_QSPI_PIN_CONFIG_AUTO;
    }
}

/** @copydoc neon_qspi_init */
NEON_RAMFUNC neon_status_t neon_qspi_init(QSPI_TypeDef *instance, const neon_qspi_config_t *init) {
    if (instance != QSPI_APB || init == NULL || init->clock_divider > QSPI_SCLK_DIV_MASK ||
        (uint32_t)init->pin_config > NEON_QSPI_PIN_CONFIG_KEEP ||
        (init->clock_mode != NEON_QSPI_CLOCK_MODE_0 && init->clock_mode != NEON_QSPI_CLOCK_MODE_3) ||
        (uint32_t)init->slave_select > NEON_QSPI_SLAVE_SELECT_1 || init->sample_shift > 1U ||
        init->timing.slave_select_to_clock > 0xFFFFU || init->timing.clock_to_slave_select > 0xFFFFU ||
        init->timing.between_commands > 0xFFFFU || init->timing.memory_mapped_timeout > 0xFFFFU) {
        return NEON_INVALID_PARAM;
    }
    if (init->slave_select == NEON_QSPI_SLAVE_SELECT_1 && init->pin_config == NEON_QSPI_PIN_CONFIG_AUTO) {
        return NEON_NOT_MAPPED;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_QSPI);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_release_reset(NEON_CRM_PERIPHERAL_QSPI);
    }
    if (status != NEON_OK) {
        return status;
    }

    uint32_t saved_state = neon_irq_save();
    if (qspi_unavailable(instance) || (instance->CFG & QSPI_CFG_DMA_EN_Msk) != 0U) {
        neon_irq_restore(saved_state);
        return NEON_BUSY;
    }
    if (init->pin_config == NEON_QSPI_PIN_CONFIG_AUTO) {
        status = gt32u2086_syscsr_configure_pins(&qspi_pins, qspi_routes, 6U, 0U);
    } else {
        gt32u2086_syscsr_release_pins(&qspi_pins);
    }
    if (status != NEON_OK) {
        neon_irq_restore(saved_state);
        return status;
    }

    instance->SCLK = init->clock_divider;
    instance->SSR = (init->slave_select == NEON_QSPI_SLAVE_SELECT_0) ? 2U : 1U;
    instance->TREG0 = init->timing.slave_select_to_clock | (init->timing.clock_to_slave_select << 16U);
    instance->TREG1 = init->timing.between_commands;
    /* Upper half contains an unused DLL field; preserve it. */
    instance->TREG2 = (instance->TREG2 & 0xFFFF0000U) | init->timing.memory_mapped_timeout;
    instance->IMR = 0U;
    instance->DMACTRL = 0U;
    instance->ICR = QSPI_ICR_CLEAR_ALL_Msk;
    instance->CFG = (QSPI_CFG_RESET_VALUE & ~QSPI_CFG_FMODE_Msk) | QSPI_CFG_FMODE_INDIRECT |
                    (uint32_t)init->clock_mode | ((init->sample_shift != 0U) ? QSPI_CFG_SSHIFT_Msk : 0U) |
                    ((init->timing.memory_mapped_timeout != 0U) ? QSPI_CFG_TCEN_Msk : 0U);
    neon_irq_restore(saved_state);
    return NEON_OK;
}

/** @copydoc neon_qspi_deinit */
NEON_RAMFUNC neon_status_t neon_qspi_deinit(QSPI_TypeDef *instance) {
    if (instance != QSPI_APB) {
        return NEON_INVALID_PARAM;
    }
    uint32_t clock_enabled = 0U;
    neon_status_t status = neon_crm_is_peripheral_clock_enabled(NEON_CRM_PERIPHERAL_QSPI, &clock_enabled);
    if (status != NEON_OK) {
        return status;
    }
    if (clock_enabled == 0U) {
        gt32u2086_syscsr_release_pins(&qspi_pins);
        return NEON_OK;
    }
    uint32_t saved_state = neon_irq_save();
    if (qspi_unavailable(instance) || (instance->CFG & QSPI_CFG_FMODE_Msk) != QSPI_CFG_FMODE_INDIRECT ||
        (instance->CFG & QSPI_CFG_DMA_EN_Msk) != 0U) {
        neon_irq_restore(saved_state);
        return NEON_BUSY;
    }
    status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_QSPI);
    if (status == NEON_OK) {
        gt32u2086_syscsr_release_pins(&qspi_pins);
    }
    neon_irq_restore(saved_state);
    return status;
}

/** @copydoc neon_qspi_send_command */
NEON_RAMFUNC neon_status_t neon_qspi_send_command(QSPI_TypeDef *instance, const neon_qspi_command_t *cmd) {
    uint32_t ccr;
    if (instance != QSPI_APB || qspi_build_command(cmd, 0U, &ccr) != NEON_OK) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved_state = neon_irq_save();
    if (qspi_unavailable(instance) || (instance->CFG & QSPI_CFG_FMODE_Msk) != QSPI_CFG_FMODE_INDIRECT ||
        (instance->RISR & (QSPI_RISR_CMD_FULL_Msk | QSPI_RISR_RX_EMPTY_Msk)) != QSPI_RISR_RX_EMPTY_Msk) {
        neon_irq_restore(saved_state);
        return NEON_BUSY;
    }
    if ((instance->CFG & QSPI_CFG_DMA_EN_Msk) != 0U) {
        neon_irq_restore(saved_state);
        return NEON_NOT_SUPPORTED;
    }

    instance->ICR = QSPI_RISR_TCF_Msk;
    instance->AR = cmd->address_lines ? cmd->address : 0U;
    instance->ABR = cmd->alternate_byte_lines ? cmd->alternate_bytes : 0U;
    instance->DLR = cmd->data_lines ? cmd->data_length - 1U : 0U;
    qspi_pending = 1U;
    qspi_receive = cmd->receive_enable;
    qspi_has_data = cmd->data_lines != NEON_QSPI_LINES_NONE;
    qspi_bytes_remaining = qspi_has_data ? cmd->data_length : 0U;
    qspi_saved_clock = instance->SCLK;
    if (!qspi_has_data && (qspi_saved_clock & QSPI_SCLK_DIV_MASK) < NEON_QSPI_CLK_DIV_32) {
        /* Keep the short command-only BUSY pulse observable to software. */
        instance->SCLK = (qspi_saved_clock & ~QSPI_SCLK_DIV_MASK) | NEON_QSPI_CLK_DIV_32;
    }
    instance->CCR = ccr;
    qspi_seen_busy = (instance->STT & QSPI_STT_BUSY_Msk) != 0U;
    neon_irq_restore(saved_state);

    if (!qspi_has_data) {
        uint32_t remaining = NEON_QSPI_COMMAND_START_TIMEOUT_POLLS;
        while (!qspi_seen_busy && (instance->RISR & QSPI_RISR_TCF_Msk) == 0U) {
            qspi_seen_busy = (instance->STT & QSPI_STT_BUSY_Msk) != 0U;
            if (qspi_seen_busy) {
                break;
            }
            if (remaining-- == 0U) {
                uint32_t cleanup_state = neon_irq_save();
                qspi_finish_command(instance);
                neon_irq_restore(cleanup_state);
                return NEON_TIMEOUT;
            }
        }
    }
    return NEON_OK;
}

/** @copydoc neon_qspi_write_data */
neon_status_t neon_qspi_write_data(QSPI_TypeDef *instance, uint32_t data) {
    if (instance != QSPI_APB) {
        return NEON_INVALID_PARAM;
    }
    if (!qspi_pending || qspi_receive || !qspi_bytes_remaining) {
        return NEON_ERROR;
    }
    if ((instance->RISR & QSPI_RISR_TX_FULL_Msk) != 0U) {
        return NEON_BUSY;
    }
    instance->TX = data;
    qspi_bytes_remaining -= (qspi_bytes_remaining > 4U) ? 4U : qspi_bytes_remaining;
    return NEON_OK;
}

/** @copydoc neon_qspi_try_read_data */
neon_status_t neon_qspi_try_read_data(QSPI_TypeDef *instance, uint32_t *data) {
    if (instance != QSPI_APB || data == NULL || ((uintptr_t)data & 3U) != 0U) {
        return NEON_INVALID_PARAM;
    }
    if (!qspi_pending || !qspi_receive || !qspi_bytes_remaining) {
        return NEON_ERROR;
    }
    if ((instance->RISR & QSPI_RISR_RX_EMPTY_Msk) != 0U) {
        return NEON_BUSY;
    }
    uint32_t value = instance->RX;
    if (qspi_bytes_remaining < 4U) {
        value &= (1U << (8U * qspi_bytes_remaining)) - 1U;
    }
    *data = value;
    qspi_bytes_remaining -= (qspi_bytes_remaining > 4U) ? 4U : qspi_bytes_remaining;
    return NEON_OK;
}

/** @copydoc neon_qspi_read_data */
uint32_t neon_qspi_read_data(QSPI_TypeDef *instance) {
    uint32_t data = 0U;
    (void)neon_qspi_try_read_data(instance, &data);
    return data;
}

/** @copydoc neon_qspi_transmit_words */
neon_status_t neon_qspi_transmit_words(QSPI_TypeDef *instance, const uint32_t *data, uint32_t timeout_polls) {
    return qspi_transfer_words(instance, data, NULL, timeout_polls);
}

/** @copydoc neon_qspi_receive_words */
neon_status_t neon_qspi_receive_words(QSPI_TypeDef *instance, uint32_t *data, uint32_t timeout_polls) {
    return qspi_transfer_words(instance, NULL, data, timeout_polls);
}

/** @copydoc neon_qspi_is_busy */
uint32_t neon_qspi_is_busy(QSPI_TypeDef *instance) {
    return (instance == QSPI_APB && (instance->STT & QSPI_STT_BUSY_Msk) != 0U) ? 1U : 0U;
}

/** @copydoc neon_qspi_wait_complete */
neon_status_t neon_qspi_wait_complete(QSPI_TypeDef *instance, uint32_t timeout_polls) {
    if (instance != QSPI_APB) {
        return NEON_INVALID_PARAM;
    }
    if (!qspi_pending) {
        return NEON_ERROR;
    }
    if (qspi_bytes_remaining != 0U) {
        return NEON_BUSY;
    }
    uint32_t remaining = timeout_polls;
    for (;;) {
        uint32_t flags = instance->RISR;
        uint32_t busy = instance->STT & QSPI_STT_BUSY_Msk;
        qspi_seen_busy |= busy;
        if (busy == 0U && ((flags & QSPI_RISR_TCF_Msk) != 0U || (!qspi_has_data && qspi_seen_busy != 0U))) {
            qspi_finish_command(instance);
            return NEON_OK;
        }
        if (remaining-- == 0U) {
            return NEON_TIMEOUT;
        }
    }
}

/** @copydoc neon_qspi_wait_ready */
neon_status_t neon_qspi_wait_ready(QSPI_TypeDef *instance, uint32_t timeout_polls) {
    if (instance != QSPI_APB) {
        return NEON_INVALID_PARAM;
    }
    if (qspi_pending != 0U) {
        return neon_qspi_wait_complete(instance, timeout_polls);
    }
    uint32_t remaining = timeout_polls;
    while ((instance->STT & QSPI_STT_BUSY_Msk) != 0U) {
        if (remaining-- == 0U) {
            return NEON_TIMEOUT;
        }
    }
    return NEON_OK;
}

/** @copydoc neon_qspi_enable_memory_mapped */
NEON_RAMFUNC neon_status_t neon_qspi_enable_memory_mapped(QSPI_TypeDef *instance, const neon_qspi_command_t *cmd) {
    uint32_t ccr;
    if (instance != QSPI_APB || qspi_build_command(cmd, 1U, &ccr) != NEON_OK) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved_state = neon_irq_save();
    if (qspi_unavailable(instance) || (instance->CFG & QSPI_CFG_FMODE_Msk) != QSPI_CFG_FMODE_INDIRECT ||
        (instance->RISR & (QSPI_RISR_CMD_FULL_Msk | QSPI_RISR_RX_EMPTY_Msk)) != QSPI_RISR_RX_EMPTY_Msk) {
        neon_irq_restore(saved_state);
        return NEON_BUSY;
    }
    if ((instance->CFG & QSPI_CFG_DMA_EN_Msk) != 0U) {
        neon_irq_restore(saved_state);
        return NEON_NOT_SUPPORTED;
    }
    instance->ICR = QSPI_RISR_TCF_Msk;
    instance->ABR = cmd->alternate_byte_lines ? cmd->alternate_bytes : 0U;
    /* Switch mode before CCR so this write cannot start an indirect transaction. */
    instance->CFG = (instance->CFG & ~QSPI_CFG_FMODE_Msk) | QSPI_CFG_FMODE_MAPPED;
    instance->CCR = ccr;
    qspi_mapped = 1U;
    neon_dsb();
    neon_isb();
    neon_irq_restore(saved_state);
    return NEON_OK;
}

/** @copydoc neon_qspi_abort */
NEON_RAMFUNC neon_status_t neon_qspi_abort(QSPI_TypeDef *instance, uint32_t timeout_polls) {
    if (instance != QSPI_APB) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved_state = neon_irq_save();
    if ((instance->CFG & QSPI_CFG_DMA_EN_Msk) != 0U) {
        neon_irq_restore(saved_state);
        return NEON_BUSY;
    }
    instance->CAR = QSPI_CAR_ABORT_Msk;
    uint32_t remaining = timeout_polls;
    while ((instance->CAR & QSPI_CAR_ABORT_Msk) != 0U || (instance->STT & QSPI_STT_BUSY_Msk) != 0U) {
        if (remaining-- == 0U) {
            neon_irq_restore(saved_state);
            return NEON_TIMEOUT;
        }
    }
    instance->CFG = (instance->CFG & ~QSPI_CFG_FMODE_Msk) | QSPI_CFG_FMODE_INDIRECT;
    if (qspi_pending != 0U) {
        qspi_finish_command(instance);
    }
    instance->ICR = QSPI_ICR_CLEAR_ALL_Msk;
    qspi_bytes_remaining = 0U;
    qspi_mapped = 0U;
    neon_dsb();
    neon_isb();
    neon_irq_restore(saved_state);
    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static neon_status_t qspi_transfer_words(QSPI_TypeDef *instance, const uint32_t *tx_data, uint32_t *rx_data,
                                         uint32_t timeout_polls) {
    uint32_t is_rx = (rx_data != NULL) ? 1U : 0U;
    const void *buffer = is_rx ? (const void *)rx_data : (const void *)tx_data;
    if (instance != QSPI_APB || buffer == NULL || ((uintptr_t)buffer & 3U) != 0U) {
        return NEON_INVALID_PARAM;
    }
    if (!qspi_pending || qspi_receive != is_rx || !qspi_bytes_remaining) {
        return NEON_ERROR;
    }
    uint32_t index = 0U;
    uint32_t remaining = timeout_polls;
    while (qspi_bytes_remaining != 0U) {
        neon_status_t status =
            is_rx ? neon_qspi_try_read_data(instance, &rx_data[index]) : neon_qspi_write_data(instance, tx_data[index]);
        if (status == NEON_OK) {
            ++index;
        } else if (status != NEON_BUSY) {
            return status;
        } else if (remaining-- == 0U) {
            return NEON_TIMEOUT;
        }
    }
    return NEON_OK;
}

static neon_status_t qspi_build_command(const neon_qspi_command_t *cmd, uint32_t mapped, uint32_t *ccr) {
    if (cmd == NULL || cmd->instruction > 0xFFU || cmd->instruction_lines > NEON_QSPI_LINES_4 ||
        cmd->address_lines > NEON_QSPI_LINES_4 || cmd->alternate_byte_lines > NEON_QSPI_LINES_4 ||
        cmd->data_lines > NEON_QSPI_LINES_4 || cmd->dummy_cycles > 31U || cmd->receive_enable > 1U ||
        cmd->instruction_once > 1U || cmd->address_size > 4U || cmd->alternate_byte_size > 4U ||
        (!cmd->instruction_lines && !cmd->address_lines && !cmd->alternate_byte_lines && !cmd->data_lines) ||
        (mapped && (!cmd->receive_enable || !cmd->data_lines)) ||
        (!mapped && (cmd->instruction_once || (cmd->data_lines && !cmd->data_length))) ||
        (!cmd->data_lines && cmd->receive_enable)) {
        return NEON_INVALID_PARAM;
    }
    uint32_t address_size = cmd->address_size ? cmd->address_size : 3U;
    uint32_t alternate_size = cmd->alternate_byte_size ? cmd->alternate_byte_size : 1U;
    if ((!mapped && cmd->address_lines && address_size < 4U && (cmd->address >> (8U * address_size)) != 0U) ||
        (cmd->alternate_byte_lines && alternate_size < 4U && (cmd->alternate_bytes >> (8U * alternate_size)) != 0U)) {
        return NEON_INVALID_PARAM;
    }
    *ccr = ((uint32_t)cmd->instruction << QSPI_CCR_INSTRUCTION_Pos) |
           (cmd->instruction_lines << QSPI_CCR_IMODE_Pos) |
           (cmd->address_lines << QSPI_CCR_ADMODE_Pos) |
           (cmd->address_lines ? ((address_size - 1U) << QSPI_CCR_ADSIZE_Pos) : 0U) |
           (cmd->alternate_byte_lines << QSPI_CCR_ABMODE_Pos) |
           (cmd->alternate_byte_lines ? ((alternate_size - 1U) << QSPI_CCR_ABSIZE_Pos) : 0U) |
           (cmd->dummy_cycles << QSPI_CCR_DCYC_Pos) |
           (cmd->data_lines << QSPI_CCR_DMODE_Pos) |
           ((uint32_t)cmd->receive_enable << QSPI_CCR_RECEIVE_EN_Pos) |
           ((uint32_t)cmd->instruction_once << QSPI_CCR_SIOO_Pos);
    return NEON_OK;
}

static NEON_RAMFUNC uint32_t qspi_unavailable(QSPI_TypeDef *instance) {
    return qspi_pending || qspi_mapped || (instance->STT & QSPI_STT_BUSY_Msk) != 0U ||
           (instance->CAR & QSPI_CAR_ABORT_Msk) != 0U;
}

static NEON_RAMFUNC void qspi_finish_command(QSPI_TypeDef *instance) {
    instance->ICR = QSPI_RISR_TCF_Msk;
    if (!qspi_has_data) {
        instance->SCLK = qspi_saved_clock;
    }
    qspi_pending = 0U;
}
