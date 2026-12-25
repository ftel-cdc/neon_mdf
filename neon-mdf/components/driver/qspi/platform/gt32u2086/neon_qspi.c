/**
 * @file neon_qspi.c
 * @brief GT32U2086 QSPI SDR/DDR commands, auto-polling, FIFO, interrupts, and XIP reads.
 * @details
 * Register bitfields come directly from GT32U2086.h (TRM v1.0 Chapter 7).
 * Mode transitions, command launch/completion, and abort execute from SRAM
 * via NEON_RAMFUNC so XIP callers can safely enter/leave memory-mapped mode.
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
#define QSPI_FMODE_INDIRECT (1UL << QSPI_CFG_FMODE_Pos)
#define QSPI_FMODE_AUTO_POLL (2UL << QSPI_CFG_FMODE_Pos)
#define QSPI_FMODE_MAPPED (3UL << QSPI_CFG_FMODE_Pos)
#define QSPI_WRAP_CONTINUOUS_HW (4UL << QSPI_CFG_WRAP_Pos)
#define QSPI_SSR_SS0_ACTIVE_LOW 2UL
#define QSPI_ICR_CLEAR_ALL (QSPI_ICR_SMIC_Msk | QSPI_ICR_TCIC_Msk | QSPI_ICR_DMADIC_Msk)

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static gt32u2086_syscsr_pin_group_t qspi_pins;

/* Kept in SRAM (.data) so NEON_RAMFUNC init never reads .rodata from QSPI XIP.
 * 80-QFN Base/Testchip pins: D3=67, SCK=68, D2=69, D1=70, D0=71, SSN=72. */
static gt32u2086_syscsr_pin_route_t qspi_routes[6] = {
    {SYSCSR_PIN_67, SYSCSR_PIN_FUNCTION_QSPI_D3},  {SYSCSR_PIN_68, SYSCSR_PIN_FUNCTION_QSPI_SCK},
    {SYSCSR_PIN_69, SYSCSR_PIN_FUNCTION_QSPI_D2},  {SYSCSR_PIN_70, SYSCSR_PIN_FUNCTION_QSPI_D1},
    {SYSCSR_PIN_71, SYSCSR_PIN_FUNCTION_QSPI_D0},  {SYSCSR_PIN_72, SYSCSR_PIN_FUNCTION_QSPI_SSN},
};

/* One active operation at a time; callers serialize task/interrupt access. */
static uint32_t qspi_pending;
static uint32_t qspi_mapped;
static uint32_t qspi_polling;
static uint32_t qspi_receive;
static uint32_t qspi_bytes_remaining;
static uint32_t qspi_has_data;
static uint32_t qspi_seen_busy;
static uint32_t qspi_saved_clock;

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static NEON_RAMFUNC neon_status_t qspi_build_command(const neon_qspi_command_t *cmd, uint32_t mapped, uint32_t *ccr);
static NEON_RAMFUNC uint32_t qspi_unavailable(QSPI_TypeDef *instance);
static NEON_RAMFUNC void qspi_finish_command(QSPI_TypeDef *instance);
static NEON_RAMFUNC uint32_t qspi_wrap_encoding(neon_qspi_wrap_size_t wrap_size);
static uint32_t qspi_interrupts_to_imr(uint32_t logical_mask);
static neon_status_t qspi_transfer_words(QSPI_TypeDef *instance, const uint32_t *tx_data, uint32_t *rx_data,
                                         uint32_t timeout_polls);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_qspi_get_default_config */
void neon_qspi_get_default_config(neon_qspi_config_t *config) {
    if (config == NULL) {
        return;
    }
    *config = (neon_qspi_config_t){0};
    config->clock_divider = NEON_QSPI_CLK_DIV_2;
    config->pin_config = NEON_QSPI_PIN_CONFIG_AUTO;
    config->clock_mode = NEON_QSPI_CLOCK_MODE_0;
    config->slave_select = NEON_QSPI_SLAVE_SELECT_0;
    config->ddr_mode = NEON_QSPI_DDR_NONE;
    config->wrap_size = NEON_QSPI_WRAP_CONTINUOUS;
}

/** @copydoc neon_qspi_init */
NEON_RAMFUNC neon_status_t neon_qspi_init(QSPI_TypeDef *instance, const neon_qspi_config_t *init) {
    if (instance != QSPI_APB || init == NULL || init->clock_divider > QSPI_SCLK_DIV_Msk ||
        (uint32_t)init->pin_config > NEON_QSPI_PIN_CONFIG_KEEP ||
        (init->clock_mode != NEON_QSPI_CLOCK_MODE_0 && init->clock_mode != NEON_QSPI_CLOCK_MODE_3) ||
        init->slave_select != NEON_QSPI_SLAVE_SELECT_0 || init->sample_shift > 1U ||
        (init->ddr_mode != NEON_QSPI_DDR_NONE && init->ddr_mode != NEON_QSPI_DDR_DATA_ONLY &&
         init->ddr_mode != NEON_QSPI_DDR_ALL) ||
        (init->ddr_mode != NEON_QSPI_DDR_NONE && init->sample_shift != 0U) || init->ddr_sample_shift > 3U ||
        (uint32_t)init->wrap_size > NEON_QSPI_WRAP_64B ||
        (init->cs_boundary != 0U && (init->cs_boundary < 3U || init->cs_boundary > 31U)) ||
        init->timing.slave_select_to_clock > 0xFFFFU || init->timing.clock_to_slave_select > 0xFFFFU ||
        init->timing.between_commands > 0xFFFFU || init->timing.memory_mapped_timeout > 0xFFFFU) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_QSPI);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_release_reset(NEON_CRM_PERIPHERAL_QSPI);
    }
    if (status != NEON_OK) {
        return status;
    }

    uint32_t saved_state = neon_irq_save();
    if (qspi_unavailable(instance)) {
        neon_irq_restore(saved_state);
        return NEON_BUSY;
    }
    if (init->pin_config == NEON_QSPI_PIN_CONFIG_AUTO) {
        status = gt32u2086_syscsr_configure_pins(&qspi_pins, qspi_routes, 6U);
    } else {
        gt32u2086_syscsr_release_pins(&qspi_pins);
    }
    if (status != NEON_OK) {
        neon_irq_restore(saved_state);
        return status;
    }

    instance->SCLK = init->clock_divider & QSPI_SCLK_DIV_Msk;
    instance->SSR = QSPI_SSR_SS0_ACTIVE_LOW;
    instance->TREG0 = ((uint32_t)init->timing.slave_select_to_clock << QSPI_TREG0_T_SS2CK_Pos) |
                      ((uint32_t)init->timing.clock_to_slave_select << QSPI_TREG0_T_CK2SS_Pos);
    instance->TREG1 = (uint32_t)init->timing.between_commands << QSPI_TREG1_T_CMD2CMD_Pos;
    /* Preserve any upper reserved/DLL bits in TREG2 while updating T_TIMEOUT. */
    instance->TREG2 = (instance->TREG2 & ~QSPI_TREG2_T_TIMEOUT_Msk) |
                      ((uint32_t)init->timing.memory_mapped_timeout << QSPI_TREG2_T_TIMEOUT_Pos);
    instance->IMR = 0U;
    instance->DMACTRL = 0U;
    instance->ICR = QSPI_ICR_CLEAR_ALL;

    uint32_t cfg = QSPI_FMODE_INDIRECT | ((uint32_t)init->ddr_mode << QSPI_CFG_DDR_Pos) |
                   qspi_wrap_encoding(init->wrap_size) | ((uint32_t)init->ddr_sample_shift << QSPI_CFG_DDR_SSHIFT_Pos) |
                   ((uint32_t)init->cs_boundary << QSPI_CFG_CSBOUND_Pos);
    if (init->clock_mode == NEON_QSPI_CLOCK_MODE_3) {
        cfg |= QSPI_CFG_CPOL_Msk | QSPI_CFG_CPHA_Msk;
    }
    if (init->sample_shift != 0U) {
        cfg |= QSPI_CFG_SSHIFT_Msk;
    }
    if (init->timing.memory_mapped_timeout != 0U) {
        cfg |= QSPI_CFG_TC_EN_Msk;
    }
    instance->CFG = cfg;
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
    /* A freshly reset idle QSPI has CFG.FMODE=11 (mapped) with BUSY=0 and qspi_mapped=0;
     * qspi_unavailable() accurately distinguishes active operations from idle reset state. */
    if (qspi_unavailable(instance)) {
        neon_irq_restore(saved_state);
        return NEON_BUSY;
    }
    status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_QSPI);
    if (status == NEON_OK) {
        gt32u2086_syscsr_release_pins(&qspi_pins);
        status = neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_QSPI);
    }
    neon_irq_restore(saved_state);
    return status;
}

/** @copydoc neon_qspi_send_command */
NEON_RAMFUNC neon_status_t neon_qspi_send_command(QSPI_TypeDef *instance, const neon_qspi_command_t *cmd) {
    uint32_t ccr = 0U;
    if (instance != QSPI_APB || qspi_build_command(cmd, 0U, &ccr) != NEON_OK) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved_state = neon_irq_save();
    if (qspi_unavailable(instance) || (instance->CFG & QSPI_CFG_FMODE_Msk) != QSPI_FMODE_INDIRECT ||
        (instance->RISR & (QSPI_RISR_CMDFF_FULL_RIS_Msk | QSPI_RISR_RXFF_EMPTY_RIS_Msk)) !=
            QSPI_RISR_RXFF_EMPTY_RIS_Msk) {
        neon_irq_restore(saved_state);
        return NEON_BUSY;
    }

    instance->ICR = QSPI_ICR_TCIC_Msk;
    instance->AR = (cmd->address_lines != NEON_QSPI_LINES_NONE) ? cmd->address : 0U;
    instance->ABR = (cmd->alternate_byte_lines != NEON_QSPI_LINES_NONE) ? cmd->alternate_bytes : 0U;
    instance->DLR = (cmd->data_lines != NEON_QSPI_LINES_NONE) ? (cmd->data_length - 1U) : 0U;
    qspi_pending = 1U;
    qspi_receive = cmd->receive_enable;
    qspi_has_data = (cmd->data_lines != NEON_QSPI_LINES_NONE) ? 1U : 0U;
    qspi_bytes_remaining = (qspi_has_data != 0U) ? cmd->data_length : 0U;
    qspi_saved_clock = instance->SCLK;
    if (qspi_has_data == 0U && (qspi_saved_clock & QSPI_SCLK_DIV_Msk) < NEON_QSPI_CLK_DIV_32) {
        /* Slow command-only frames so the short BUSY pulse remains observable to software. */
        instance->SCLK = (qspi_saved_clock & ~QSPI_SCLK_DIV_Msk) | NEON_QSPI_CLK_DIV_32;
    }
    instance->CCR = ccr;
    qspi_seen_busy = ((instance->STT & QSPI_STT_BUSY_Msk) != 0U) ? 1U : 0U;
    neon_irq_restore(saved_state);

    if (qspi_has_data == 0U) {
        uint32_t remaining = NEON_QSPI_COMMAND_START_TIMEOUT_POLLS;
        while (qspi_seen_busy == 0U && (instance->RISR & QSPI_RISR_TCRIS_Msk) == 0U) {
            if ((instance->STT & QSPI_STT_BUSY_Msk) != 0U) {
                qspi_seen_busy = 1U;
                break;
            }
            if (remaining-- == 0U) {
                uint32_t cleanup_state = neon_irq_save();
                /* Never modify SCLK while controller is BUSY; caller must abort if still busy. */
                if ((instance->STT & QSPI_STT_BUSY_Msk) == 0U) {
                    qspi_finish_command(instance);
                }
                neon_irq_restore(cleanup_state);
                return NEON_TIMEOUT;
            }
        }
    }
    return NEON_OK;
}

/** @copydoc neon_qspi_start_auto_polling */
NEON_RAMFUNC neon_status_t neon_qspi_start_auto_polling(QSPI_TypeDef *instance, const neon_qspi_command_t *cmd,
                                                        const neon_qspi_auto_polling_config_t *poll_cfg) {
    uint32_t ccr = 0U;
    if (instance != QSPI_APB || cmd == NULL || poll_cfg == NULL) {
        return NEON_INVALID_PARAM;
    }
    const volatile neon_qspi_auto_polling_config_t *vpoll = poll_cfg;
    uint32_t mask = vpoll->mask;
    uint32_t match = vpoll->match;
    uint32_t interval = vpoll->interval;
    uint32_t match_mode = (uint32_t)vpoll->match_mode;
    if (cmd->receive_enable == 0U || cmd->data_lines == NEON_QSPI_LINES_NONE || cmd->data_length == 0U ||
        cmd->data_length > 2U || mask > 0xFFFFU || match > 0xFFFFU || interval > 0xFFFFU ||
        match_mode > (uint32_t)NEON_QSPI_MATCH_OR || qspi_build_command(cmd, 0U, &ccr) != NEON_OK) {
        return NEON_INVALID_PARAM;
    }

    uint32_t saved_state = neon_irq_save();
    if (qspi_unavailable(instance) || (instance->CFG & QSPI_CFG_FMODE_Msk) != QSPI_FMODE_INDIRECT) {
        neon_irq_restore(saved_state);
        return NEON_BUSY;
    }

    instance->ICR = QSPI_ICR_SMIC_Msk | QSPI_ICR_TCIC_Msk;
    instance->SMR = mask;
    instance->SMPR = match;
    instance->TREG1 = (instance->TREG1 & ~QSPI_TREG1_T_POLLING_RATE_Msk) | (interval << QSPI_TREG1_T_POLLING_RATE_Pos);
    instance->AR = (cmd->address_lines != NEON_QSPI_LINES_NONE) ? cmd->address : 0U;
    instance->ABR = (cmd->alternate_byte_lines != NEON_QSPI_LINES_NONE) ? cmd->alternate_bytes : 0U;
    instance->DLR = cmd->data_length - 1U;

    uint32_t cfg = (instance->CFG & ~(QSPI_CFG_FMODE_Msk | QSPI_CFG_STATUS_MMODE_Msk)) | QSPI_FMODE_AUTO_POLL;
    if (match_mode == (uint32_t)NEON_QSPI_MATCH_OR) {
        cfg |= QSPI_CFG_STATUS_MMODE_Msk;
    }
    instance->CFG = cfg;
    qspi_polling = 1U;
    instance->CCR = ccr;
    neon_irq_restore(saved_state);
    return NEON_OK;
}

/** @copydoc neon_qspi_wait_auto_polling */
NEON_RAMFUNC neon_status_t neon_qspi_wait_auto_polling(QSPI_TypeDef *instance, uint32_t timeout_polls) {
    if (instance != QSPI_APB) {
        return NEON_INVALID_PARAM;
    }
    if (qspi_polling == 0U) {
        return NEON_ERROR;
    }
    uint32_t remaining = timeout_polls;
    for (;;) {
        if ((instance->RISR & QSPI_RISR_SMRIS_Msk) != 0U && (instance->STT & QSPI_STT_BUSY_Msk) == 0U) {
            uint32_t saved_state = neon_irq_save();
            instance->ICR = QSPI_ICR_SMIC_Msk;
            instance->CFG = (instance->CFG & ~QSPI_CFG_FMODE_Msk) | QSPI_FMODE_INDIRECT;
            qspi_polling = 0U;
            neon_irq_restore(saved_state);
            return NEON_OK;
        }
        if (remaining-- == 0U) {
            return NEON_TIMEOUT;
        }
    }
}

/** @copydoc neon_qspi_write_data */
neon_status_t neon_qspi_write_data(QSPI_TypeDef *instance, uint32_t data) {
    if (instance != QSPI_APB) {
        return NEON_INVALID_PARAM;
    }
    if (qspi_pending == 0U || qspi_receive != 0U || qspi_bytes_remaining == 0U) {
        return NEON_ERROR;
    }
    if ((instance->RISR & QSPI_RISR_TXFF_FULL_RIS_Msk) != 0U) {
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
    if (qspi_pending == 0U || qspi_receive == 0U || qspi_bytes_remaining == 0U) {
        return NEON_ERROR;
    }
    if ((instance->RISR & QSPI_RISR_RXFF_EMPTY_RIS_Msk) != 0U) {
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
NEON_RAMFUNC neon_status_t neon_qspi_wait_complete(QSPI_TypeDef *instance, uint32_t timeout_polls) {
    if (instance != QSPI_APB) {
        return NEON_INVALID_PARAM;
    }
    if (qspi_pending == 0U) {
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
        if (busy == 0U && ((flags & QSPI_RISR_TCRIS_Msk) != 0U || (qspi_has_data == 0U && qspi_seen_busy != 0U))) {
            qspi_finish_command(instance);
            return NEON_OK;
        }
        if (remaining-- == 0U) {
            return NEON_TIMEOUT;
        }
    }
}

/** @copydoc neon_qspi_wait_ready */
NEON_RAMFUNC neon_status_t neon_qspi_wait_ready(QSPI_TypeDef *instance, uint32_t timeout_polls) {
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
    uint32_t ccr = 0U;
    if (instance != QSPI_APB || qspi_build_command(cmd, 1U, &ccr) != NEON_OK) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved_state = neon_irq_save();
    if (qspi_unavailable(instance) || (instance->CFG & QSPI_CFG_FMODE_Msk) != QSPI_FMODE_INDIRECT ||
        (instance->RISR & (QSPI_RISR_CMDFF_FULL_RIS_Msk | QSPI_RISR_RXFF_EMPTY_RIS_Msk)) !=
            QSPI_RISR_RXFF_EMPTY_RIS_Msk) {
        neon_irq_restore(saved_state);
        return NEON_BUSY;
    }
    instance->ICR = QSPI_ICR_TCIC_Msk;
    instance->ABR = (cmd->alternate_byte_lines != NEON_QSPI_LINES_NONE) ? cmd->alternate_bytes : 0U;
    /* Switch mode before CCR so this write cannot start an indirect transaction. */
    instance->CFG = (instance->CFG & ~QSPI_CFG_FMODE_Msk) | QSPI_FMODE_MAPPED;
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
    instance->CAR = QSPI_CAR_ABORT_Msk;
    uint32_t remaining = timeout_polls;
    while ((instance->CAR & QSPI_CAR_ABORT_Msk) != 0U || (instance->STT & QSPI_STT_BUSY_Msk) != 0U) {
        if (remaining-- == 0U) {
            neon_irq_restore(saved_state);
            return NEON_TIMEOUT;
        }
    }
    instance->CFG = (instance->CFG & ~QSPI_CFG_FMODE_Msk) | QSPI_FMODE_INDIRECT;
    if (qspi_pending != 0U) {
        qspi_finish_command(instance);
    }
    instance->ICR = QSPI_ICR_CLEAR_ALL;
    qspi_bytes_remaining = 0U;
    qspi_mapped = 0U;
    qspi_polling = 0U;
    neon_dsb();
    neon_isb();
    neon_irq_restore(saved_state);
    return NEON_OK;
}

/** @copydoc neon_qspi_set_fifo_levels */
neon_status_t neon_qspi_set_fifo_levels(QSPI_TypeDef *instance, const neon_qspi_fifo_config_t *config) {
    if (instance != QSPI_APB || config == NULL || config->tx_full_level > 0x7FU || config->tx_empty_level > 0x7FU ||
        config->rx_full_level > 0x7FU || config->rx_empty_level > 0x7FU || config->cmd_full_level > 0x3U ||
        config->cmd_empty_level > 0x3U) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved_state = neon_irq_save();
    if (qspi_unavailable(instance)) {
        neon_irq_restore(saved_state);
        return NEON_BUSY;
    }
    instance->FIFO = ((uint32_t)config->tx_full_level << QSPI_FIFO_TXFF_PROG_FLVL_Pos) |
                     ((uint32_t)config->tx_empty_level << QSPI_FIFO_TXFF_PROG_ELVL_Pos) |
                     ((uint32_t)config->rx_full_level << QSPI_FIFO_RXFF_PROG_FLVL_Pos) |
                     ((uint32_t)config->rx_empty_level << QSPI_FIFO_RXFF_PROG_ELVL_Pos) |
                     ((uint32_t)config->cmd_full_level << QSPI_FIFO_CMDFF_PROG_FLVL_Pos) |
                     ((uint32_t)config->cmd_empty_level << QSPI_FIFO_CMDFF_PROG_ELVL_Pos);
    neon_irq_restore(saved_state);
    return NEON_OK;
}

/** @copydoc neon_qspi_enable_interrupts */
neon_status_t neon_qspi_enable_interrupts(QSPI_TypeDef *instance, uint32_t interrupts) {
    if (instance != QSPI_APB || interrupts == 0U || (interrupts & ~NEON_QSPI_INTERRUPT_ALL) != 0U) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved_state = neon_irq_save();
    instance->IMR |= qspi_interrupts_to_imr(interrupts);
    neon_irq_restore(saved_state);
    return NEON_OK;
}

/** @copydoc neon_qspi_disable_interrupts */
neon_status_t neon_qspi_disable_interrupts(QSPI_TypeDef *instance, uint32_t interrupts) {
    if (instance != QSPI_APB || interrupts == 0U || (interrupts & ~NEON_QSPI_INTERRUPT_ALL) != 0U) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved_state = neon_irq_save();
    instance->IMR &= ~qspi_interrupts_to_imr(interrupts);
    neon_irq_restore(saved_state);
    return NEON_OK;
}

/** @copydoc neon_qspi_get_raw_interrupt_status */
neon_status_t neon_qspi_get_raw_interrupt_status(QSPI_TypeDef *instance, uint32_t *status) {
    if (instance != QSPI_APB || status == NULL || ((uintptr_t)status & 3U) != 0U) {
        return NEON_INVALID_PARAM;
    }
    *status = instance->RISR & NEON_QSPI_INTERRUPT_ALL;
    return NEON_OK;
}

/** @copydoc neon_qspi_get_masked_interrupt_status */
neon_status_t neon_qspi_get_masked_interrupt_status(QSPI_TypeDef *instance, uint32_t *status) {
    if (instance != QSPI_APB || status == NULL || ((uintptr_t)status & 3U) != 0U) {
        return NEON_INVALID_PARAM;
    }
    *status = instance->MISR & NEON_QSPI_INTERRUPT_ALL;
    return NEON_OK;
}

/** @copydoc neon_qspi_clear_interrupts */
neon_status_t neon_qspi_clear_interrupts(QSPI_TypeDef *instance, uint32_t interrupts) {
    const uint32_t clearable = NEON_QSPI_INTERRUPT_STATUS_MATCH | NEON_QSPI_INTERRUPT_TRANSFER_COMPLETE;
    if (instance != QSPI_APB || interrupts == 0U || (interrupts & ~clearable) != 0U) {
        return NEON_INVALID_PARAM;
    }
    uint32_t icr = 0U;
    if ((interrupts & NEON_QSPI_INTERRUPT_STATUS_MATCH) != 0U) {
        icr |= QSPI_ICR_SMIC_Msk;
    }
    if ((interrupts & NEON_QSPI_INTERRUPT_TRANSFER_COMPLETE) != 0U) {
        icr |= QSPI_ICR_TCIC_Msk;
    }
    instance->ICR = icr;
    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static uint32_t qspi_interrupts_to_imr(uint32_t logical_mask) {
    /* TRM p. 270: IMR bit 2 is reserved; FIFO masks shift up by 1 relative to RISR/MISR. */
    return (logical_mask & 0x3U) | ((logical_mask & 0x3FFCU) << 1U);
}

static NEON_RAMFUNC uint32_t qspi_wrap_encoding(neon_qspi_wrap_size_t wrap_size) {
    if (wrap_size == NEON_QSPI_WRAP_CONTINUOUS) {
        return QSPI_WRAP_CONTINUOUS_HW;
    }
    return ((uint32_t)wrap_size - 1U) << QSPI_CFG_WRAP_Pos;
}

static neon_status_t qspi_transfer_words(QSPI_TypeDef *instance, const uint32_t *tx_data, uint32_t *rx_data,
                                         uint32_t timeout_polls) {
    uint32_t is_rx = (rx_data != NULL) ? 1U : 0U;
    const void *buffer = (is_rx != 0U) ? (const void *)rx_data : (const void *)tx_data;
    if (instance != QSPI_APB || buffer == NULL || ((uintptr_t)buffer & 3U) != 0U) {
        return NEON_INVALID_PARAM;
    }
    if (qspi_pending == 0U || qspi_receive != is_rx || qspi_bytes_remaining == 0U) {
        return NEON_ERROR;
    }
    uint32_t index = 0U;
    uint32_t remaining = timeout_polls;
    while (qspi_bytes_remaining != 0U) {
        neon_status_t status = (is_rx != 0U) ? neon_qspi_try_read_data(instance, &rx_data[index])
                                             : neon_qspi_write_data(instance, tx_data[index]);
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

static NEON_RAMFUNC neon_status_t qspi_build_command(const neon_qspi_command_t *cmd, uint32_t mapped, uint32_t *ccr) {
    if (cmd == NULL || cmd->instruction > 0xFFU || cmd->instruction_lines > NEON_QSPI_LINES_4 ||
        cmd->address_lines > NEON_QSPI_LINES_4 || cmd->alternate_byte_lines > NEON_QSPI_LINES_4 ||
        cmd->data_lines > NEON_QSPI_LINES_4 || cmd->dummy_cycles > 31U || cmd->receive_enable > 1U ||
        cmd->instruction_once > 1U || cmd->address_size > 4U || cmd->alternate_byte_size > 4U ||
        (cmd->instruction_lines == 0U && cmd->address_lines == 0U && cmd->alternate_byte_lines == 0U &&
         cmd->data_lines == 0U) ||
        (mapped != 0U && (cmd->receive_enable == 0U || cmd->data_lines == 0U)) ||
        (mapped == 0U && (cmd->instruction_once != 0U || (cmd->data_lines != 0U && cmd->data_length == 0U))) ||
        (cmd->data_lines == 0U && cmd->receive_enable != 0U)) {
        return NEON_INVALID_PARAM;
    }
    uint32_t address_size = (cmd->address_size != 0U) ? cmd->address_size : 3U;
    uint32_t alternate_size = (cmd->alternate_byte_size != 0U) ? cmd->alternate_byte_size : 1U;
    if ((mapped == 0U && cmd->address_lines != 0U && address_size < 4U &&
         (cmd->address >> (8U * address_size)) != 0U) ||
        (cmd->alternate_byte_lines != 0U && alternate_size < 4U &&
         (cmd->alternate_bytes >> (8U * alternate_size)) != 0U)) {
        return NEON_INVALID_PARAM;
    }
    *ccr = ((uint32_t)cmd->instruction << QSPI_CCR_INST_Pos) | (cmd->instruction_lines << QSPI_CCR_INST_MODE_Pos) |
           (cmd->address_lines << QSPI_CCR_ADDR_MODE_Pos) |
           ((cmd->address_lines != 0U) ? ((address_size - 1U) << QSPI_CCR_ADSIZE_Pos) : 0U) |
           (cmd->alternate_byte_lines << QSPI_CCR_ALT_MODE_Pos) |
           ((cmd->alternate_byte_lines != 0U) ? ((alternate_size - 1U) << QSPI_CCR_ABSIZE_Pos) : 0U) |
           (cmd->dummy_cycles << QSPI_CCR_DCYC_Pos) | (cmd->data_lines << QSPI_CCR_DATA_MODE_Pos) |
           ((uint32_t)cmd->receive_enable << QSPI_CCR_RX_EN_Pos) |
           ((uint32_t)cmd->instruction_once << QSPI_CCR_SIOO_Pos);
    return NEON_OK;
}

static NEON_RAMFUNC uint32_t qspi_unavailable(QSPI_TypeDef *instance) {
    return (qspi_pending != 0U || qspi_mapped != 0U || qspi_polling != 0U ||
            (instance->STT & QSPI_STT_BUSY_Msk) != 0U || (instance->CAR & QSPI_CAR_ABORT_Msk) != 0U)
               ? 1U
               : 0U;
}

static NEON_RAMFUNC void qspi_finish_command(QSPI_TypeDef *instance) {
    instance->ICR = QSPI_ICR_TCIC_Msk;
    if (qspi_has_data == 0U) {
        instance->SCLK = qspi_saved_clock;
    }
    qspi_pending = 0U;
}
