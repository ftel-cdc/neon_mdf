/**
 * @file neon_spi.c
 * @brief Implementation for SPI (GT32U2086 SPI0 and SPI1).
 * @details
 * Register behavior follows GT32U2086 TRM v1.0 Chapter 16 (DTI SPI controller).
 * Pin routes follow the 80-QFN Base/Testchip 38-GPIO pinout.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "spi/neon_spi.h"
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include "syscsr/platform/gt32u2086/neon_syscsr_internal.h"
#include <stddef.h>
#include <string.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define SPI_INSTANCE_COUNT 2U
#define SPI_SLAVE_MIN_DIVIDER 2U
#define SPI_GUARD_CYCLES_PER_ITER 8U

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef enum {
    GT32U2086_SPI_TRANSFER_TX = 0,
    GT32U2086_SPI_TRANSFER_RX,
    GT32U2086_SPI_TRANSFER_TX_RX,
} gt32u2086_spi_transfer_t;

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static volatile uint32_t gt32u2086_spi_busy[SPI_INSTANCE_COUNT];
static volatile uint32_t gt32u2086_spi_initialized[SPI_INSTANCE_COUNT];
static volatile uint32_t gt32u2086_spi_faulted[SPI_INSTANCE_COUNT];
static gt32u2086_syscsr_pin_group_t spi_pins[SPI_INSTANCE_COUNT];
static neon_spi_pin_config_t spi_pin_policy[SPI_INSTANCE_COUNT];
static neon_spi_timing_t spi_timing[SPI_INSTANCE_COUNT];

/* 80-QFN Base/Testchip SPI0/SPI1 pin routes. */
static const gt32u2086_syscsr_pin_route_t spi_pin_routes[SPI_INSTANCE_COUNT][4] = {
    {{SYSCSR_PIN_60, SYSCSR_PIN_FUNCTION_SPI0_SCK},
     {SYSCSR_PIN_61, SYSCSR_PIN_FUNCTION_SPI0_MISO},
     {SYSCSR_PIN_62, SYSCSR_PIN_FUNCTION_SPI0_MOSI},
     {SYSCSR_PIN_63, SYSCSR_PIN_FUNCTION_SPI0_SSN}},
    {{SYSCSR_PIN_17, SYSCSR_PIN_FUNCTION_SPI1_SCK},
     {SYSCSR_PIN_21, SYSCSR_PIN_FUNCTION_SPI1_MISO},
     {SYSCSR_PIN_22, SYSCSR_PIN_FUNCTION_SPI1_MOSI},
     {SYSCSR_PIN_23, SYSCSR_PIN_FUNCTION_SPI1_SSN}},
};

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static uint32_t spi_is_valid_instance(const SPI_TypeDef *instance);
static uint32_t spi_index(const SPI_TypeDef *instance);
static neon_crm_peripheral_t spi_crm_peripheral(const SPI_TypeDef *instance);
static neon_status_t spi_configure_pins(SPI_TypeDef *instance, neon_spi_mode_t mode, neon_spi_slave_select_t select);
static uint32_t spi_is_valid_data_width(neon_spi_data_width_t width);
static uint32_t spi_is_valid_fifo_config(const neon_spi_fifo_config_t *config);
static uint32_t spi_is_valid_timing(const neon_spi_timing_t *timing);
static uint32_t spi_is_valid_config(const neon_spi_config_t *config);
static neon_status_t spi_acquire(SPI_TypeDef *instance);
static void spi_release(SPI_TypeDef *instance);
static uint32_t spi_data_width_encoding(neon_spi_data_width_t width);
static uint32_t spi_slave_select_encoding(neon_spi_slave_select_t slave);
static uint32_t spi_fifo_encoding(const volatile neon_spi_fifo_config_t *config);
static uint32_t spi_treg0_encoding(const volatile neon_spi_timing_t *timing);
static uint32_t spi_treg1_encoding(const volatile neon_spi_timing_t *timing, uint32_t divider);
static neon_status_t spi_require_tx_empty(const SPI_TypeDef *instance);
static neon_status_t spi_wait_tx_empty(const SPI_TypeDef *instance, uint32_t *timeout_polls);
static neon_status_t spi_wait_frame_complete(const SPI_TypeDef *instance, uint32_t received, uint32_t *timeout_polls);
static neon_status_t spi_end_transfer(SPI_TypeDef *instance, neon_status_t status);
static void spi_drain_rx_fifo(SPI_TypeDef *instance);
static uint32_t spi_current_data_mask(const SPI_TypeDef *instance);
static neon_status_t spi_transfer_core(SPI_TypeDef *instance, const uint32_t *tx_words, const uint8_t *tx_bytes,
                                       uint32_t *rx_words, uint8_t *rx_bytes, uint32_t count, uint32_t dummy_data,
                                       uint32_t timeout_polls, gt32u2086_spi_transfer_t transfer, uint32_t byte_api);
static uint32_t spi_is_valid_dma_config(const neon_spi_dma_config_t *config);
static uint32_t spi_dma_burst_encoding(neon_spi_dma_burst_length_t burst);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_spi_get_default_config */
void neon_spi_get_default_config(neon_spi_config_t *config) {
    if (config == NULL) {
        return;
    }

    *config = (neon_spi_config_t){0};
    config->mode = NEON_SPI_MODE_MASTER;
    config->clock_polarity = NEON_SPI_POLARITY_LOW;
    config->clock_phase = NEON_SPI_PHASE_1EDGE;
    config->first_bit = NEON_SPI_FIRSTBIT_MSB;
    config->data_width = NEON_SPI_DATA_WIDTH_8BIT;
    /* Default DIV=2 satisfies TRM §16.4.3 slave requirement (DIV > 1) as well as safe master speeds. */
    config->clock_divider = SPI_SLAVE_MIN_DIVIDER;
    config->slave_select = NEON_SPI_SLAVE_SELECT_NONE;
    config->slave_select_mode = NEON_SPI_SS_MODE_NORMAL;
    config->slave_select_force = NEON_SPI_SS_FORCE_HOLD;
    config->slave_select_long = NEON_SPI_SS_LONG_DISABLE;
    config->interrupt_state = NEON_SPI_INTERRUPT_DISABLE;
    config->fifo.tx_full_level = 0xFFU;
    config->fifo.rx_full_level = 0xFFU;
    config->timing.between_frames = NEON_SPI_GT32U2086_B2B_SCK_CYCLES;
    config->timing.between_frames_unit = NEON_SPI_B2B_SCK_CYCLES;
    config->pin_config = NEON_SPI_PIN_CONFIG_AUTO;
}

/** @copydoc neon_spi_init */
neon_status_t neon_spi_init(SPI_TypeDef *instance, const neon_spi_config_t *init) {
    if (spi_is_valid_instance(instance) == 0U || spi_is_valid_config(init) == 0U) {
        return NEON_INVALID_PARAM;
    }

    uint32_t index = spi_index(instance);
    uint32_t primask = neon_irq_save();
    if (gt32u2086_spi_busy[index] != 0U) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    if (gt32u2086_spi_initialized[index] != 0U && gt32u2086_spi_faulted[index] == 0U &&
        spi_require_tx_empty(instance) != NEON_OK) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    gt32u2086_spi_busy[index] = 1U;
    gt32u2086_spi_initialized[index] = 0U;
    neon_irq_restore(primask);

    neon_crm_peripheral_t peripheral = spi_crm_peripheral(instance);
    neon_status_t status = neon_crm_peripheral_clock_enable(peripheral);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(peripheral);
    }
    if (status == NEON_OK) {
        if (init->pin_config == NEON_SPI_PIN_CONFIG_AUTO) {
            status = spi_configure_pins(instance, init->mode, init->slave_select);
        } else {
            gt32u2086_syscsr_release_pins(&spi_pins[index]);
        }
    }
    if (status != NEON_OK) {
        (void)neon_crm_peripheral_clock_disable(peripheral);
        gt32u2086_syscsr_release_pins(&spi_pins[index]);
        primask = neon_irq_save();
        gt32u2086_spi_busy[index] = 0U;
        neon_irq_restore(primask);
        return status;
    }

    spi_pin_policy[index] = init->pin_config;
    uint32_t ctrl = ((uint32_t)init->mode << SPI_CTRL_SPI_MODE_Pos) & SPI_CTRL_SPI_MODE_Msk;
    if (init->clock_polarity == NEON_SPI_POLARITY_HIGH) {
        ctrl |= SPI_CTRL_CPOL_Msk;
    }
    if (init->clock_phase == NEON_SPI_PHASE_2EDGE) {
        ctrl |= SPI_CTRL_CPHA_Msk;
    }
    if (init->first_bit == NEON_SPI_FIRSTBIT_LSB) {
        ctrl |= SPI_CTRL_LSB_Msk;
    }
    if (init->interrupt_state == NEON_SPI_INTERRUPT_ENABLE) {
        ctrl |= SPI_CTRL_INT_EN_Msk;
    }
    if (init->slave_select_mode == NEON_SPI_SS_MODE_MANUAL) {
        ctrl |= SPI_CTRL_SS_MODE_Msk;
    }
    if (init->slave_select_force == NEON_SPI_SS_FORCE_RELEASE) {
        ctrl |= SPI_CTRL_SS_FORCE_Msk;
    }
    if (init->slave_select_long == NEON_SPI_SS_LONG_ENABLE) {
        ctrl |= SPI_CTRL_SS_LONG_Msk;
    }

    uint32_t divider = ((const volatile neon_spi_config_t *)init)->clock_divider;
    instance->FIFO = spi_fifo_encoding(&init->fifo);
    instance->CTRL = ctrl;
    instance->CLK = (divider << SPI_CLK_DIV_Pos) & SPI_CLK_DIV_Msk;
    instance->CMDCONF =
        spi_data_width_encoding(init->data_width) | SPI_CMDCONF_RD_Msk | spi_slave_select_encoding(init->slave_select);
    instance->TREG0 = spi_treg0_encoding(&init->timing);
    instance->TREG1 = spi_treg1_encoding(&init->timing, divider);
    instance->TREG2 = ((const volatile neon_spi_timing_t *)&init->timing)->cmd_to_cmd;
    spi_timing[index] = init->timing;
    instance->CTRL_RX = 0U;
    instance->CTRL_TX = 0U;

    primask = neon_irq_save();
    gt32u2086_spi_initialized[index] = 1U;
    gt32u2086_spi_faulted[index] = 0U;
    gt32u2086_spi_busy[index] = 0U;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_spi_deinit */
neon_status_t neon_spi_deinit(SPI_TypeDef *instance) {
    if (spi_is_valid_instance(instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    uint32_t index = spi_index(instance);
    uint32_t primask = neon_irq_save();
    if (gt32u2086_spi_busy[index] != 0U) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    if (gt32u2086_spi_initialized[index] == 0U) {
        neon_irq_restore(primask);
        return NEON_OK;
    }
    /* Require TX FIFO and DMA idle before tearing down a healthy controller. */
    if (gt32u2086_spi_faulted[index] == 0U && spi_require_tx_empty(instance) != NEON_OK) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    gt32u2086_spi_busy[index] = 1U;
    neon_irq_restore(primask);

    instance->CTRL &= ~(SPI_CTRL_INT_EN_Msk | SPI_CTRL_DMA_ENABLE_Msk);
    instance->CTRL_RX = 0U;
    instance->CTRL_TX = 0U;

    neon_crm_peripheral_t peripheral = spi_crm_peripheral(instance);
    neon_status_t status = neon_crm_peripheral_reset(peripheral);
    gt32u2086_syscsr_release_pins(&spi_pins[index]);
    neon_status_t clock_status = neon_crm_peripheral_clock_disable(peripheral);
    if (status == NEON_OK) {
        status = clock_status;
    }

    primask = neon_irq_save();
    gt32u2086_spi_initialized[index] = 0U;
    gt32u2086_spi_faulted[index] = 0U;
    gt32u2086_spi_busy[index] = 0U;
    neon_irq_restore(primask);
    return status;
}

/** @copydoc neon_spi_set_clock_divider */
neon_status_t neon_spi_set_clock_divider(SPI_TypeDef *instance, uint32_t divider) {
    if (divider > (SPI_CLK_DIV_Msk >> SPI_CLK_DIV_Pos)) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t mode = (instance->CTRL & SPI_CTRL_SPI_MODE_Msk) >> SPI_CTRL_SPI_MODE_Pos;
    if (mode == (uint32_t)NEON_SPI_MODE_SLAVE && divider < SPI_SLAVE_MIN_DIVIDER) {
        spi_release(instance);
        return NEON_INVALID_PARAM;
    }
    status = spi_require_tx_empty(instance);
    if (status == NEON_OK) {
        const neon_spi_timing_t *timing = &spi_timing[spi_index(instance)];
        instance->CLK = (instance->CLK & ~SPI_CLK_DIV_Msk) | ((divider << SPI_CLK_DIV_Pos) & SPI_CLK_DIV_Msk);
        instance->TREG1 = spi_treg1_encoding(timing, divider);
    }
    spi_release(instance);
    return status;
}

/** @copydoc neon_spi_get_clock_frequency */
neon_status_t neon_spi_get_clock_frequency(SPI_TypeDef *instance, uint32_t *frequency) {
    if (spi_is_valid_instance(instance) == 0U || frequency == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_spi_initialized[spi_index(instance)] == 0U) {
        return NEON_ERROR;
    }
    uint32_t mode = (instance->CTRL & SPI_CTRL_SPI_MODE_Msk) >> SPI_CTRL_SPI_MODE_Pos;
    if (mode == (uint32_t)NEON_SPI_MODE_SLAVE) {
        return NEON_NOT_SUPPORTED;
    }
    uint32_t divider = (instance->CLK & SPI_CLK_DIV_Msk) >> SPI_CLK_DIV_Pos;
    *frequency = neon_crm_get_system_clock_frequency() / (2U * (divider + 1U));
    return NEON_OK;
}

/** @copydoc neon_spi_set_data_width */
neon_status_t neon_spi_set_data_width(SPI_TypeDef *instance, neon_spi_data_width_t width) {
    if (spi_is_valid_data_width(width) == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t mode = (instance->CTRL & SPI_CTRL_SPI_MODE_Msk) >> SPI_CTRL_SPI_MODE_Pos;
    if (mode > (uint32_t)NEON_SPI_MODE_MASTER ||
        (mode == (uint32_t)NEON_SPI_MODE_SLAVE && width != NEON_SPI_DATA_WIDTH_8BIT)) {
        spi_release(instance);
        return NEON_NOT_SUPPORTED;
    }
    status = spi_require_tx_empty(instance);
    if (status == NEON_OK) {
        instance->CMDCONF = (instance->CMDCONF & ~SPI_CMDCONF_LEN_Msk) | spi_data_width_encoding(width);
    }
    spi_release(instance);
    return status;
}

/** @copydoc neon_spi_set_slave_select */
neon_status_t neon_spi_set_slave_select(SPI_TypeDef *instance, neon_spi_slave_select_t slave) {
    if ((uint32_t)slave > NEON_SPI_SLAVE_SELECT_0) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }
    status = spi_require_tx_empty(instance);
    if (status == NEON_OK && spi_pin_policy[spi_index(instance)] == NEON_SPI_PIN_CONFIG_AUTO) {
        neon_spi_mode_t mode = (neon_spi_mode_t)((instance->CTRL & SPI_CTRL_SPI_MODE_Msk) >> SPI_CTRL_SPI_MODE_Pos);
        status = spi_configure_pins(instance, mode, slave);
    }
    if (status == NEON_OK) {
        instance->CMDCONF = (instance->CMDCONF & ~SPI_CMDCONF_SLAVE_EN_Msk) | spi_slave_select_encoding(slave);
    }
    spi_release(instance);
    return status;
}

/** @copydoc neon_spi_set_receive_capture */
neon_status_t neon_spi_set_receive_capture(SPI_TypeDef *instance, uint8_t enable) {
    if (enable > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }
    status = spi_require_tx_empty(instance);
    if (status == NEON_OK) {
        if (enable != 0U) {
            instance->CMDCONF |= SPI_CMDCONF_RD_Msk;
        } else {
            instance->CMDCONF &= ~SPI_CMDCONF_RD_Msk;
        }
    }
    spi_release(instance);
    return status;
}

/** @copydoc neon_spi_set_slave_select_control */
neon_status_t neon_spi_set_slave_select_control(SPI_TypeDef *instance, neon_spi_slave_select_mode_t mode,
                                                neon_spi_slave_select_force_t force,
                                                neon_spi_slave_select_long_t long_access) {
    if ((uint32_t)mode > NEON_SPI_SS_MODE_MANUAL || (uint32_t)force > NEON_SPI_SS_FORCE_RELEASE ||
        (uint32_t)long_access > NEON_SPI_SS_LONG_ENABLE) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }

    uint32_t value = 0U;
    if (mode == NEON_SPI_SS_MODE_MANUAL) {
        value |= SPI_CTRL_SS_MODE_Msk;
    }
    if (force == NEON_SPI_SS_FORCE_RELEASE) {
        value |= SPI_CTRL_SS_FORCE_Msk;
    }
    if (long_access == NEON_SPI_SS_LONG_ENABLE) {
        value |= SPI_CTRL_SS_LONG_Msk;
    }

    uint32_t mask = SPI_CTRL_SS_MODE_Msk | SPI_CTRL_SS_FORCE_Msk | SPI_CTRL_SS_LONG_Msk;
    uint32_t ctrl = instance->CTRL;
    /* SS_FORCE may change while active; SS_MODE/SS_LONG require idle TX and inactive DMA. */
    if (((ctrl ^ value) & (SPI_CTRL_SS_MODE_Msk | SPI_CTRL_SS_LONG_Msk)) != 0U) {
        status = spi_require_tx_empty(instance);
    }
    if (status == NEON_OK) {
        instance->CTRL = (ctrl & ~mask) | value;
    }
    spi_release(instance);
    return status;
}

/** @copydoc neon_spi_set_fifo_config */
neon_status_t neon_spi_set_fifo_config(SPI_TypeDef *instance, const neon_spi_fifo_config_t *config) {
    if (spi_is_valid_fifo_config(config) == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }
    status = spi_require_tx_empty(instance);
    if (status == NEON_OK) {
        instance->FIFO = spi_fifo_encoding(config);
    }
    spi_release(instance);
    return status;
}

/** @copydoc neon_spi_set_timing */
neon_status_t neon_spi_set_timing(SPI_TypeDef *instance, const neon_spi_timing_t *timing) {
    if (spi_is_valid_timing(timing) == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }
    status = spi_require_tx_empty(instance);
    if (status == NEON_OK) {
        uint32_t divider = (instance->CLK & SPI_CLK_DIV_Msk) >> SPI_CLK_DIV_Pos;
        instance->TREG0 = spi_treg0_encoding(timing);
        instance->TREG1 = spi_treg1_encoding(timing, divider);
        instance->TREG2 = ((const volatile neon_spi_timing_t *)timing)->cmd_to_cmd;
        spi_timing[spi_index(instance)] = *timing;
    }
    spi_release(instance);
    return status;
}

/** @copydoc neon_spi_set_cmd_to_cmd_delay */
neon_status_t neon_spi_set_cmd_to_cmd_delay(SPI_TypeDef *instance, uint16_t cycles) {
    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }
    status = spi_require_tx_empty(instance);
    if (status == NEON_OK) {
        instance->TREG2 = ((uint32_t)cycles << SPI_TREG2_T_CMD2CMD_Pos) & SPI_TREG2_T_CMD2CMD_Msk;
        spi_timing[spi_index(instance)].cmd_to_cmd = cycles;
    }
    spi_release(instance);
    return status;
}

/** @copydoc neon_spi_send_extended_command */
neon_status_t neon_spi_send_extended_command(SPI_TypeDef *instance, const neon_spi_ext_command_t *cmd) {
    if (cmd == NULL ||
        (cmd->ddr_mode != NEON_SPI_DDR_NONE && cmd->ddr_mode != NEON_SPI_DDR_DATA_ONLY &&
         cmd->ddr_mode != NEON_SPI_DDR_ALL) ||
        cmd->instruction > 0xFFU || cmd->instruction_enable > 1U || cmd->is_read > 1U || cmd->address_enable > 1U ||
        cmd->alternate_enable > 1U || cmd->dummy_cycles > 31U || cmd->data_enable > 1U ||
        (cmd->address_enable != 0U && (cmd->address_size == 0U || cmd->address_size > 4U)) ||
        (cmd->alternate_enable != 0U && (cmd->alternate_size == 0U || cmd->alternate_size > 4U)) ||
        (cmd->instruction_enable == 0U && cmd->address_enable == 0U && cmd->alternate_enable == 0U &&
         cmd->data_enable == 0U)) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t mode = (instance->CTRL & SPI_CTRL_SPI_MODE_Msk) >> SPI_CTRL_SPI_MODE_Pos;
    if (mode != (uint32_t)NEON_SPI_MODE_EXTENDED) {
        spi_release(instance);
        return NEON_NOT_SUPPORTED;
    }
    status = spi_require_tx_empty(instance);
    if (status != NEON_OK) {
        spi_release(instance);
        return status;
    }

    uint32_t confcmd = ((uint32_t)cmd->ddr_mode << SPI_CONFCMD_DDR_Pos) |
                       ((uint32_t)cmd->instruction << SPI_CONFCMD_INST_Pos) |
                       ((uint32_t)cmd->dummy_cycles << SPI_CONFCMD_DCYC_Pos);
    if (cmd->instruction_enable != 0U) {
        confcmd |= SPI_CONFCMD_INST_EN_Msk;
    }
    if (cmd->is_read != 0U) {
        confcmd |= SPI_CONFCMD_DIRECTION_Msk;
    }
    if (cmd->address_enable != 0U) {
        confcmd |= SPI_CONFCMD_ADDR_EN_Msk | (((uint32_t)cmd->address_size - 1U) << SPI_CONFCMD_ADSIZE_Pos);
    }
    if (cmd->alternate_enable != 0U) {
        confcmd |= SPI_CONFCMD_ALT_EN_Msk | (((uint32_t)cmd->alternate_size - 1U) << SPI_CONFCMD_ABSIZE_Pos);
    }
    if (cmd->data_enable != 0U) {
        confcmd |= SPI_CONFCMD_DATA_EN_Msk;
    }

    /* TRM §16.4.8: write DLR, AR, ABR before CONFCMD; writing CONFCMD launches the command. */
    instance->DLR = (cmd->data_enable != 0U) ? cmd->data_length : 0U;
    instance->AR = (cmd->address_enable != 0U) ? cmd->address : 0U;
    instance->ABR = (cmd->alternate_enable != 0U) ? cmd->alternate_bytes : 0U;
    instance->CONFCMD = confcmd;

    spi_release(instance);
    return NEON_OK;
}

/** @copydoc neon_spi_transmit */
neon_status_t neon_spi_transmit(SPI_TypeDef *instance, const uint8_t *data, uint16_t size, uint32_t timeout_polls) {
    return spi_transfer_core(instance, NULL, data, NULL, NULL, size, 0U, timeout_polls, GT32U2086_SPI_TRANSFER_TX, 1U);
}

/** @copydoc neon_spi_receive */
neon_status_t neon_spi_receive(SPI_TypeDef *instance, uint8_t *data, uint16_t size, uint32_t timeout_polls) {
    return spi_transfer_core(instance, NULL, NULL, NULL, data, size, 0xFFU, timeout_polls, GT32U2086_SPI_TRANSFER_RX,
                             1U);
}

/** @copydoc neon_spi_transmit_receive */
neon_status_t neon_spi_transmit_receive(SPI_TypeDef *instance, const uint8_t *tx_data, uint8_t *rx_data, uint16_t size,
                                        uint32_t timeout_polls) {
    return spi_transfer_core(instance, NULL, tx_data, NULL, rx_data, size, 0U, timeout_polls,
                             GT32U2086_SPI_TRANSFER_TX_RX, 1U);
}

/** @copydoc neon_spi_transmit_words */
neon_status_t neon_spi_transmit_words(SPI_TypeDef *instance, const uint32_t *data, uint16_t count,
                                      uint32_t timeout_polls) {
    return spi_transfer_core(instance, data, NULL, NULL, NULL, count, 0U, timeout_polls, GT32U2086_SPI_TRANSFER_TX, 0U);
}

/** @copydoc neon_spi_receive_words */
neon_status_t neon_spi_receive_words(SPI_TypeDef *instance, uint32_t *data, uint16_t count, uint32_t dummy_data,
                                     uint32_t timeout_polls) {
    return spi_transfer_core(instance, NULL, NULL, data, NULL, count, dummy_data, timeout_polls,
                             GT32U2086_SPI_TRANSFER_RX, 0U);
}

/** @copydoc neon_spi_transmit_receive_words */
neon_status_t neon_spi_transmit_receive_words(SPI_TypeDef *instance, const uint32_t *tx_data, uint32_t *rx_data,
                                              uint16_t count, uint32_t timeout_polls) {
    return spi_transfer_core(instance, tx_data, NULL, rx_data, NULL, count, 0U, timeout_polls,
                             GT32U2086_SPI_TRANSFER_TX_RX, 0U);
}

/** @copydoc neon_spi_try_write */
neon_status_t neon_spi_try_write(SPI_TypeDef *instance, uint32_t data) {
    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }
    if ((instance->CTRL & SPI_CTRL_DMA_ENABLE_Msk) != 0U || (instance->STT & SPI_STT_INT_TXFF_FULL_Msk) != 0U) {
        spi_release(instance);
        return NEON_BUSY;
    }
    uint32_t mode = (instance->CTRL & SPI_CTRL_SPI_MODE_Msk) >> SPI_CTRL_SPI_MODE_Pos;
    instance->TX = (mode == (uint32_t)NEON_SPI_MODE_EXTENDED) ? data : (data & spi_current_data_mask(instance));
    spi_release(instance);
    return NEON_OK;
}

/** @copydoc neon_spi_try_read */
neon_status_t neon_spi_try_read(SPI_TypeDef *instance, uint32_t *data) {
    if (data == NULL || ((uintptr_t)data & 3U) != 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }
    if ((instance->CTRL & SPI_CTRL_DMA_ENABLE_Msk) != 0U || (instance->STT & SPI_STT_INT_RXFF_EMPTY_Msk) != 0U) {
        spi_release(instance);
        return NEON_BUSY;
    }
    uint32_t mode = (instance->CTRL & SPI_CTRL_SPI_MODE_Msk) >> SPI_CTRL_SPI_MODE_Pos;
    *data = (mode == (uint32_t)NEON_SPI_MODE_EXTENDED) ? instance->RX
                                                       : (instance->RX & spi_current_data_mask(instance));
    spi_release(instance);
    return NEON_OK;
}

/** @copydoc neon_spi_enable_interrupt */
neon_status_t neon_spi_enable_interrupt(SPI_TypeDef *instance) {
    neon_status_t status = spi_acquire(instance);
    if (status == NEON_OK) {
        instance->CTRL |= SPI_CTRL_INT_EN_Msk;
        spi_release(instance);
    }
    return status;
}

/** @copydoc neon_spi_disable_interrupt */
neon_status_t neon_spi_disable_interrupt(SPI_TypeDef *instance) {
    neon_status_t status = spi_acquire(instance);
    if (status == NEON_OK) {
        instance->CTRL &= ~SPI_CTRL_INT_EN_Msk;
        spi_release(instance);
    }
    return status;
}

/** @copydoc neon_spi_is_interrupt_enabled */
neon_status_t neon_spi_is_interrupt_enabled(SPI_TypeDef *instance, uint32_t *enabled) {
    if (spi_is_valid_instance(instance) == 0U || enabled == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_spi_initialized[spi_index(instance)] == 0U) {
        return NEON_ERROR;
    }
    *enabled = ((instance->CTRL & SPI_CTRL_INT_EN_Msk) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_spi_get_active_flags */
neon_status_t neon_spi_get_active_flags(SPI_TypeDef *instance, uint32_t *flags) {
    if (spi_is_valid_instance(instance) == 0U || flags == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_spi_initialized[spi_index(instance)] == 0U) {
        return NEON_ERROR;
    }
    *flags = instance->STT & (uint32_t)NEON_SPI_FLAG_ALL;
    return NEON_OK;
}

/** @copydoc neon_spi_is_active_flag */
neon_status_t neon_spi_is_active_flag(SPI_TypeDef *instance, uint32_t flags, uint32_t *active) {
    if (flags == 0U || (flags & ~(uint32_t)NEON_SPI_FLAG_ALL) != 0U || active == NULL) {
        return NEON_INVALID_PARAM;
    }
    uint32_t current = 0U;
    neon_status_t status = neon_spi_get_active_flags(instance, &current);
    if (status == NEON_OK) {
        *active = ((current & flags) == flags) ? 1U : 0U;
    }
    return status;
}

/** @copydoc neon_spi_get_clock_status */
neon_status_t neon_spi_get_clock_status(SPI_TypeDef *instance, neon_spi_clock_status_t *status) {
    if (spi_is_valid_instance(instance) == 0U || status == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_spi_initialized[spi_index(instance)] == 0U) {
        return NEON_ERROR;
    }
    uint32_t value = instance->CLKS;
    status->clock_failure = ((value & SPI_CLKS_CLK_FAILURE_Msk) != 0U) ? 1U : 0U;
    status->failure_address = (value & SPI_CLKS_ADDR_FAILURE_Msk) >> SPI_CLKS_ADDR_FAILURE_Pos;
    status->failed_command =
        ((value & SPI_CLKS_CMD_FAILURE_Msk) != 0U) ? NEON_SPI_FAILED_COMMAND_READ : NEON_SPI_FAILED_COMMAND_WRITE;
    return NEON_OK;
}

/** @copydoc neon_spi_wait_tx_complete */
neon_status_t neon_spi_wait_tx_complete(SPI_TypeDef *instance, uint32_t timeout_polls) {
    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }
    if (((instance->CTRL & SPI_CTRL_SPI_MODE_Msk) >> SPI_CTRL_SPI_MODE_Pos) != (uint32_t)NEON_SPI_MODE_MASTER) {
        spi_release(instance);
        return NEON_NOT_SUPPORTED;
    }
    if ((instance->CTRL & SPI_CTRL_DMA_ENABLE_Msk) != 0U && (instance->CTRL_TX & SPI_CTRL_TX_ENABLE_Msk) != 0U) {
        while ((instance->STT_DMA & SPI_STT_DMA_TRAN_DONE_TX_Msk) == 0U) {
            if (timeout_polls == 0U) {
                return spi_end_transfer(instance, NEON_TIMEOUT);
            }
            --timeout_polls;
        }
    }
    status = spi_wait_tx_empty(instance, &timeout_polls);
    if (status == NEON_OK) {
        status = spi_wait_frame_complete(instance, 0U, &timeout_polls);
    }
    return spi_end_transfer(instance, status);
}

/** @copydoc neon_spi_configure_dma */
neon_status_t neon_spi_configure_dma(SPI_TypeDef *instance, neon_spi_dma_direction_t direction,
                                     const neon_spi_dma_config_t *config) {
    if ((direction != NEON_SPI_DMA_RX && direction != NEON_SPI_DMA_TX) || spi_is_valid_dma_config(config) == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }

    volatile uint32_t *channel_reg = (direction == NEON_SPI_DMA_RX) ? &instance->CTRL_RX : &instance->CTRL_TX;
    /* TRM pp. 554/556: CTRL_RX and CTRL_TX must be written while CTRL.DMA_ENABLE == 0. */
    if (config->state == NEON_SPI_DMA_DISABLE) {
        instance->CTRL &= ~SPI_CTRL_DMA_ENABLE_Msk;
        *channel_reg &= ~SPI_CTRL_RX_ENABLE_Msk;
        if (((instance->CTRL_RX | instance->CTRL_TX) & SPI_CTRL_RX_ENABLE_Msk) != 0U) {
            instance->CTRL |= SPI_CTRL_DMA_ENABLE_Msk;
        }
        spi_release(instance);
        return NEON_OK;
    }

    /* TRM §16.4.5 / §16.4.11: SPI DMA requires 32-bit frame width (CMDCONF.LEN == 31). */
    if (((instance->CMDCONF & SPI_CMDCONF_LEN_Msk) >> SPI_CMDCONF_LEN_Pos) != ((uint32_t)NEON_SPI_DATA_WIDTH_32BIT - 1U)) {
        spi_release(instance);
        return NEON_INVALID_PARAM;
    }

    if ((instance->STT & SPI_STT_INT_TXFF_EMPTY_Msk) == 0U) {
        spi_release(instance);
        return NEON_BUSY;
    }
    uint32_t done_mask = (direction == NEON_SPI_DMA_RX) ? SPI_STT_DMA_TRAN_DONE_RX_Msk : SPI_STT_DMA_TRAN_DONE_TX_Msk;
    uint32_t channel_control = *channel_reg;
    if ((channel_control & SPI_CTRL_RX_ENABLE_Msk) != 0U && (instance->STT_DMA & done_mask) == 0U) {
        spi_release(instance);
        return NEON_BUSY;
    }

    /* CTRL_RX and CTRL_TX share identical field layouts on GT32U2086. */
    uint32_t burst = spi_dma_burst_encoding(config->burst_length);
    uint32_t value = ((burst << SPI_CTRL_RX_MAX_BURST_LEN_Pos) & SPI_CTRL_RX_MAX_BURST_LEN_Msk) |
                     ((config->total_bytes << SPI_CTRL_RX_TOTAL_BYTES_Pos) & SPI_CTRL_RX_TOTAL_BYTES_Msk) |
                     SPI_CTRL_RX_ENABLE_Msk;
    if (config->circular_mode != 0U) {
        value |= SPI_CTRL_RX_CIRCULAR_MODE_Msk;
    }
    if (config->transfer_mode == NEON_SPI_DMA_BURST) {
        value |= SPI_CTRL_RX_BURST_MODE_Msk;
        if (direction == NEON_SPI_DMA_RX) {
            uint32_t threshold = (uint32_t)config->burst_length - 1U;
            instance->FIFO = (instance->FIFO & ~SPI_FIFO_RXFF_PROG_FLVL_Msk) |
                             ((threshold << SPI_FIFO_RXFF_PROG_FLVL_Pos) & SPI_FIFO_RXFF_PROG_FLVL_Msk);
        } else {
            uint32_t threshold = NEON_SPI_FIFO_DEPTH - (uint32_t)config->burst_length + 1U;
            instance->FIFO = (instance->FIFO & ~SPI_FIFO_TXFF_PROG_ELVL_Msk) |
                             ((threshold << SPI_FIFO_TXFF_PROG_ELVL_Pos) & SPI_FIFO_TXFF_PROG_ELVL_Msk);
        }
    }

    /* Clear DMA_ENABLE before programming CTRL_RX/CTRL_TX, pulse CLEAR, arm, then re-enable DMA_ENABLE. */
    instance->CTRL &= ~SPI_CTRL_DMA_ENABLE_Msk;
    *channel_reg = channel_control & ~SPI_CTRL_RX_ENABLE_Msk;
    *channel_reg = value & ~SPI_CTRL_RX_ENABLE_Msk;
    *channel_reg = (value & ~SPI_CTRL_RX_ENABLE_Msk) | SPI_CTRL_RX_CLEAR_Msk;
    *channel_reg = value;
    instance->CTRL |= SPI_CTRL_DMA_ENABLE_Msk;

    spi_release(instance);
    return NEON_OK;
}

/** @copydoc neon_spi_enable_dma */
neon_status_t neon_spi_enable_dma(SPI_TypeDef *instance) {
    neon_status_t status = spi_acquire(instance);
    if (status == NEON_OK) {
        instance->CTRL |= SPI_CTRL_DMA_ENABLE_Msk;
        spi_release(instance);
    }
    return status;
}

/** @copydoc neon_spi_disable_dma */
neon_status_t neon_spi_disable_dma(SPI_TypeDef *instance) {
    neon_status_t status = spi_acquire(instance);
    if (status == NEON_OK) {
        instance->CTRL &= ~SPI_CTRL_DMA_ENABLE_Msk;
        instance->CTRL_RX &= ~SPI_CTRL_RX_ENABLE_Msk;
        instance->CTRL_TX &= ~SPI_CTRL_TX_ENABLE_Msk;
        spi_release(instance);
    }
    return status;
}

/** @copydoc neon_spi_is_dma_enabled */
neon_status_t neon_spi_is_dma_enabled(SPI_TypeDef *instance, uint32_t *enabled) {
    if (spi_is_valid_instance(instance) == 0U || enabled == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_spi_initialized[spi_index(instance)] == 0U) {
        return NEON_ERROR;
    }
    *enabled = ((instance->CTRL & SPI_CTRL_DMA_ENABLE_Msk) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_spi_is_dma_complete */
neon_status_t neon_spi_is_dma_complete(SPI_TypeDef *instance, neon_spi_dma_direction_t direction, uint32_t *complete) {
    if (spi_is_valid_instance(instance) == 0U || (direction != NEON_SPI_DMA_RX && direction != NEON_SPI_DMA_TX) ||
        complete == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_spi_initialized[spi_index(instance)] == 0U) {
        return NEON_ERROR;
    }
    uint32_t mask = (direction == NEON_SPI_DMA_RX) ? SPI_STT_DMA_TRAN_DONE_RX_Msk : SPI_STT_DMA_TRAN_DONE_TX_Msk;
    *complete = ((instance->STT_DMA & mask) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_spi_is_dma_ready_for_reconfig */
neon_status_t neon_spi_is_dma_ready_for_reconfig(SPI_TypeDef *instance, neon_spi_dma_direction_t direction,
                                                 uint32_t *ready) {
    if (spi_is_valid_instance(instance) == 0U || (direction != NEON_SPI_DMA_RX && direction != NEON_SPI_DMA_TX) ||
        ready == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_spi_initialized[spi_index(instance)] == 0U) {
        return NEON_ERROR;
    }
    uint32_t mask = (direction == NEON_SPI_DMA_RX) ? SPI_STT_DMA_DMA_BUSY_RX_Msk : SPI_STT_DMA_DMA_BUSY_TX_Msk;
    *ready = ((instance->STT_DMA & mask) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static neon_status_t spi_configure_pins(SPI_TypeDef *instance, neon_spi_mode_t mode, neon_spi_slave_select_t select) {
    uint32_t index = spi_index(instance);
    uint32_t count = (mode == NEON_SPI_MODE_SLAVE || select == NEON_SPI_SLAVE_SELECT_0) ? 4U : 3U;
    return gt32u2086_syscsr_configure_pins(&spi_pins[index], spi_pin_routes[index], count);
}

static uint32_t spi_is_valid_instance(const SPI_TypeDef *instance) {
    return (instance == SPI0 || instance == SPI1) ? 1U : 0U;
}

static uint32_t spi_index(const SPI_TypeDef *instance) {
    return (instance == SPI1) ? 1U : 0U;
}

static neon_crm_peripheral_t spi_crm_peripheral(const SPI_TypeDef *instance) {
    return (instance == SPI1) ? NEON_CRM_PERIPHERAL_SPI1 : NEON_CRM_PERIPHERAL_SPI0;
}

static uint32_t spi_is_valid_data_width(neon_spi_data_width_t width) {
    return (width == NEON_SPI_DATA_WIDTH_8BIT || width == NEON_SPI_DATA_WIDTH_16BIT ||
            width == NEON_SPI_DATA_WIDTH_24BIT || width == NEON_SPI_DATA_WIDTH_32BIT)
               ? 1U
               : 0U;
}

static uint32_t spi_is_valid_fifo_config(const neon_spi_fifo_config_t *config) {
    return (config != NULL && config->tx_full_level <= 0xFFU && config->tx_empty_level <= 0xFFU &&
            config->rx_full_level <= 0xFFU && config->rx_empty_level <= 0xFFU)
               ? 1U
               : 0U;
}

static uint32_t spi_is_valid_timing(const neon_spi_timing_t *timing) {
    return (timing != NULL && timing->slave_select_to_clock <= 0xFFFFU && timing->clock_to_slave_select <= 0xFFFFU &&
            timing->between_frames <= 0xFFFFU && timing->slave_select_timeout <= 0xFFFFU &&
            timing->cmd_to_cmd <= 0xFFFFU && (uint32_t)timing->between_frames_unit <= NEON_SPI_B2B_SCK_CYCLES)
               ? 1U
               : 0U;
}

static uint32_t spi_is_valid_config(const neon_spi_config_t *config) {
    if (config == NULL) {
        return 0U;
    }
    /* Keep full 32-bit word load for word-only SRAM compliance. */
    uint32_t divider = ((const volatile neon_spi_config_t *)config)->clock_divider;
    if ((uint32_t)config->mode > NEON_SPI_MODE_EXTENDED || (uint32_t)config->clock_polarity > NEON_SPI_POLARITY_HIGH ||
        (uint32_t)config->clock_phase > NEON_SPI_PHASE_2EDGE || (uint32_t)config->first_bit > NEON_SPI_FIRSTBIT_LSB ||
        spi_is_valid_data_width(config->data_width) == 0U || (uint32_t)config->pin_config > NEON_SPI_PIN_CONFIG_KEEP ||
        divider > (SPI_CLK_DIV_Msk >> SPI_CLK_DIV_Pos) || (uint32_t)config->slave_select > NEON_SPI_SLAVE_SELECT_0 ||
        (uint32_t)config->slave_select_mode > NEON_SPI_SS_MODE_MANUAL ||
        (uint32_t)config->slave_select_force > NEON_SPI_SS_FORCE_RELEASE ||
        (uint32_t)config->slave_select_long > NEON_SPI_SS_LONG_ENABLE ||
        (uint32_t)config->interrupt_state > NEON_SPI_INTERRUPT_ENABLE ||
        spi_is_valid_fifo_config(&config->fifo) == 0U || spi_is_valid_timing(&config->timing) == 0U) {
        return 0U;
    }
    /* TRM §16.4.3: slave mode is fixed to 8-bit frames and requires CLK.DIV > 1. */
    if (config->mode == NEON_SPI_MODE_SLAVE &&
        (config->data_width != NEON_SPI_DATA_WIDTH_8BIT || divider < SPI_SLAVE_MIN_DIVIDER)) {
        return 0U;
    }
    return 1U;
}

static neon_status_t spi_acquire(SPI_TypeDef *instance) {
    if (spi_is_valid_instance(instance) == 0U) {
        return NEON_INVALID_PARAM;
    }
    uint32_t index = spi_index(instance);
    uint32_t primask = neon_irq_save();
    if (gt32u2086_spi_initialized[index] == 0U || gt32u2086_spi_faulted[index] != 0U) {
        neon_irq_restore(primask);
        return NEON_ERROR;
    }
    if (gt32u2086_spi_busy[index] != 0U) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    gt32u2086_spi_busy[index] = 1U;
    neon_irq_restore(primask);
    return NEON_OK;
}

static void spi_release(SPI_TypeDef *instance) {
    uint32_t primask = neon_irq_save();
    gt32u2086_spi_busy[spi_index(instance)] = 0U;
    neon_irq_restore(primask);
}

static uint32_t spi_data_width_encoding(neon_spi_data_width_t width) {
    return (((uint32_t)width - 1U) << SPI_CMDCONF_LEN_Pos) & SPI_CMDCONF_LEN_Msk;
}

static uint32_t spi_slave_select_encoding(neon_spi_slave_select_t slave) {
    return (slave == NEON_SPI_SLAVE_SELECT_0) ? (1U << SPI_CMDCONF_SLAVE_EN_Pos) : 0U;
}

static uint32_t spi_fifo_encoding(const volatile neon_spi_fifo_config_t *config) {
    return (((uint32_t)config->tx_full_level << SPI_FIFO_TXFF_PROG_FLVL_Pos) & SPI_FIFO_TXFF_PROG_FLVL_Msk) |
           (((uint32_t)config->tx_empty_level << SPI_FIFO_TXFF_PROG_ELVL_Pos) & SPI_FIFO_TXFF_PROG_ELVL_Msk) |
           (((uint32_t)config->rx_full_level << SPI_FIFO_RXFF_PROG_FLVL_Pos) & SPI_FIFO_RXFF_PROG_FLVL_Msk) |
           (((uint32_t)config->rx_empty_level << SPI_FIFO_RXFF_PROG_ELVL_Pos) & SPI_FIFO_RXFF_PROG_ELVL_Msk);
}

static uint32_t spi_treg0_encoding(const volatile neon_spi_timing_t *timing) {
    return (((uint32_t)timing->slave_select_to_clock << SPI_TREG0_T_SS2CK_Pos) & SPI_TREG0_T_SS2CK_Msk) |
           (((uint32_t)timing->clock_to_slave_select << SPI_TREG0_T_CK2SS_Pos) & SPI_TREG0_T_CK2SS_Msk);
}

static uint32_t spi_treg1_encoding(const volatile neon_spi_timing_t *timing, uint32_t divider) {
    uint32_t gap = timing->between_frames;
    if (timing->between_frames_unit == NEON_SPI_B2B_SCK_CYCLES && gap != 0U) {
        uint32_t sck_cycles = 2U * (divider + 1U);
        /* Clamp safely to the 16-bit T_B2B field so large dividers never fail init/reconfig. */
        gap = (gap > (0xFFFFU / sck_cycles)) ? 0xFFFFU : (gap * sck_cycles);
    }
    return ((gap << SPI_TREG1_T_B2B_Pos) & SPI_TREG1_T_B2B_Msk) |
           (((uint32_t)timing->slave_select_timeout << SPI_TREG1_T_SS_TIMEOUT_Pos) & SPI_TREG1_T_SS_TIMEOUT_Msk);
}

static neon_status_t spi_require_tx_empty(const SPI_TypeDef *instance) {
    if ((instance->CTRL & SPI_CTRL_DMA_ENABLE_Msk) != 0U &&
        ((instance->CTRL_RX | instance->CTRL_TX) & SPI_CTRL_RX_ENABLE_Msk) != 0U) {
        return NEON_BUSY;
    }
    return ((instance->STT & SPI_STT_INT_TXFF_EMPTY_Msk) != 0U) ? NEON_OK : NEON_BUSY;
}

static neon_status_t spi_wait_tx_empty(const SPI_TypeDef *instance, uint32_t *timeout_polls) {
    while ((instance->STT & SPI_STT_INT_TXFF_EMPTY_Msk) == 0U) {
        if (*timeout_polls == 0U) {
            return NEON_TIMEOUT;
        }
        (*timeout_polls)--;
    }
    return NEON_OK;
}

static neon_status_t spi_wait_frame_complete(const SPI_TypeDef *instance, uint32_t received,
                                             uint32_t *timeout_polls) {
    /* Hardware exposes no shifter-BUSY flag; wait conservatively for the final frame on wire.
     * Each loop executes 4 NOPs + decrement/branch (>= 8 core cycles on Cortex-M0),
     * preventing 8-10x over-waits and false timeouts at high clock dividers. */
    uint32_t period = 2U * (((instance->CLK & SPI_CLK_DIV_Msk) >> SPI_CLK_DIV_Pos) + 1U);
    uint32_t bits = ((instance->CMDCONF & SPI_CMDCONF_LEN_Msk) >> SPI_CMDCONF_LEN_Pos) + 1U;
    uint32_t setup = (instance->TREG0 & SPI_TREG0_T_SS2CK_Msk) >> SPI_TREG0_T_SS2CK_Pos;
    uint32_t hold = (instance->TREG0 & SPI_TREG0_T_CK2SS_Msk) >> SPI_TREG0_T_CK2SS_Pos;
    uint32_t gap = (instance->TREG1 & SPI_TREG1_T_B2B_Msk) >> SPI_TREG1_T_B2B_Pos;

    /* TRM §16.4.10: wait one SCK period plus T_B2B and T_CK2SS before concluding the frame. */
    uint32_t cycles = period + gap + hold;
    if (received == 0U) {
        cycles += setup + (bits * period) + (((bits + 7U) / 8U) * gap);
    }
    uint32_t ctrl = instance->CTRL;
    if ((ctrl & SPI_CTRL_SS_MODE_Msk) != 0U && (ctrl & SPI_CTRL_SS_FORCE_Msk) != 0U) {
        cycles += (instance->TREG1 & SPI_TREG1_T_SS_TIMEOUT_Msk) >> SPI_TREG1_T_SS_TIMEOUT_Pos;
    }

    uint32_t iters = (cycles + SPI_GUARD_CYCLES_PER_ITER - 1U) / SPI_GUARD_CYCLES_PER_ITER;
    while (iters != 0U) {
        if (*timeout_polls == 0U) {
            return NEON_TIMEOUT;
        }
        --*timeout_polls;
        --iters;
        neon_nop();
        neon_nop();
        neon_nop();
        neon_nop();
    }
    return NEON_OK;
}

static neon_status_t spi_end_transfer(SPI_TypeDef *instance, neon_status_t status) {
    if (status == NEON_TIMEOUT) {
        gt32u2086_spi_faulted[spi_index(instance)] = 1U;
    }
    spi_release(instance);
    return status;
}

static void spi_drain_rx_fifo(SPI_TypeDef *instance) {
    uint32_t count = NEON_SPI_FIFO_DEPTH;
    while ((instance->STT & SPI_STT_INT_RXFF_EMPTY_Msk) == 0U && count-- != 0U) {
        (void)instance->RX;
    }
}

static uint32_t spi_current_data_mask(const SPI_TypeDef *instance) {
    uint32_t length = ((instance->CMDCONF & SPI_CMDCONF_LEN_Msk) >> SPI_CMDCONF_LEN_Pos) + 1U;
    return (length >= 32U) ? 0xFFFFFFFFU : ((1U << length) - 1U);
}

static neon_status_t spi_transfer_core(SPI_TypeDef *instance, const uint32_t *tx_words, const uint8_t *tx_bytes,
                                       uint32_t *rx_words, uint8_t *rx_bytes, uint32_t count, uint32_t dummy_data,
                                       uint32_t timeout_polls, gt32u2086_spi_transfer_t transfer, uint32_t byte_api) {
    if (spi_is_valid_instance(instance) == 0U ||
        (transfer != GT32U2086_SPI_TRANSFER_RX && count != 0U && tx_words == NULL && tx_bytes == NULL) ||
        (transfer != GT32U2086_SPI_TRANSFER_TX && count != 0U && rx_words == NULL && rx_bytes == NULL) ||
        (tx_words != NULL && ((uintptr_t)tx_words & 3U) != 0U) ||
        (rx_words != NULL && ((uintptr_t)rx_words & 3U) != 0U)) {
        return NEON_INVALID_PARAM;
    }
    if (count == 0U) {
        return NEON_OK;
    }

    neon_status_t status = spi_acquire(instance);
    if (status != NEON_OK) {
        return status;
    }
    if (byte_api != 0U && ((instance->CMDCONF & SPI_CMDCONF_LEN_Msk) >> SPI_CMDCONF_LEN_Pos) != 7U) {
        spi_release(instance);
        return NEON_NOT_SUPPORTED;
    }
    if ((instance->CTRL & SPI_CTRL_DMA_ENABLE_Msk) != 0U) {
        spi_release(instance);
        return NEON_BUSY;
    }

    uint32_t mode = (instance->CTRL & SPI_CTRL_SPI_MODE_Msk) >> SPI_CTRL_SPI_MODE_Pos;
    if (mode > (uint32_t)NEON_SPI_MODE_MASTER) {
        spi_release(instance);
        return NEON_NOT_SUPPORTED;
    }
    uint32_t master = (mode == (uint32_t)NEON_SPI_MODE_MASTER) ? 1U : 0U;
    uint32_t need_tx = (master != 0U || transfer != GT32U2086_SPI_TRANSFER_RX) ? 1U : 0U;
    uint32_t need_rx = (transfer != GT32U2086_SPI_TRANSFER_TX) ? 1U : 0U;

    if (need_tx != 0U) {
        status = spi_wait_tx_empty(instance, &timeout_polls);
        if (status != NEON_OK) {
            return spi_end_transfer(instance, status);
        }
    }

    if (master != 0U) {
        if (transfer == GT32U2086_SPI_TRANSFER_TX) {
            instance->CMDCONF &= ~SPI_CMDCONF_RD_Msk;
        } else {
            instance->CMDCONF |= SPI_CMDCONF_RD_Msk;
            spi_drain_rx_fifo(instance);
        }
    } else if (need_rx != 0U) {
        spi_drain_rx_fifo(instance);
    }

    /* Pipeline up to NEON_SPI_FIFO_DEPTH words in flight so TX FIFO stays fed
     * (preserving SS_LONG=1 across multi-word frames) without overflowing RX FIFO. */
    uint32_t data_mask = spi_current_data_mask(instance);
    uint32_t tx_index = (need_tx != 0U) ? 0U : count;
    uint32_t rx_index = (need_rx != 0U) ? 0U : count;

    while (tx_index < count || rx_index < count) {
        uint32_t progressed = 0U;

        while (tx_index < count && (need_rx == 0U || (tx_index - rx_index) < NEON_SPI_FIFO_DEPTH) &&
               (instance->STT & SPI_STT_INT_TXFF_FULL_Msk) == 0U) {
            uint32_t tx_value = dummy_data;
            if (transfer != GT32U2086_SPI_TRANSFER_RX) {
                if (tx_words != NULL) {
                    tx_value = tx_words[tx_index];
                } else {
                    tx_value = 0U;
                    memcpy(&tx_value, &tx_bytes[tx_index], 1U);
                }
            }
            instance->TX = tx_value & data_mask;
            tx_index++;
            progressed = 1U;
        }

        while (rx_index < count && (instance->STT & SPI_STT_INT_RXFF_EMPTY_Msk) == 0U) {
            const uint32_t rx_value = instance->RX & data_mask;
            if (rx_words != NULL) {
                rx_words[rx_index] = rx_value;
            } else {
                memcpy(&rx_bytes[rx_index], &rx_value, 1U);
            }
            rx_index++;
            progressed = 1U;
        }

        if (progressed == 0U) {
            if (timeout_polls == 0U) {
                return spi_end_transfer(instance, NEON_TIMEOUT);
            }
            timeout_polls--;
        }
    }

    if (need_tx != 0U) {
        status = spi_wait_tx_empty(instance, &timeout_polls);
    }
    if (status == NEON_OK && master != 0U) {
        status = spi_wait_frame_complete(instance, need_rx, &timeout_polls);
    }
    return spi_end_transfer(instance, status);
}

static uint32_t spi_is_valid_dma_config(const neon_spi_dma_config_t *config) {
    if (config == NULL || (uint32_t)config->state > NEON_SPI_DMA_ENABLE) {
        return 0U;
    }
    if (config->state == NEON_SPI_DMA_DISABLE) {
        return 1U;
    }
    if ((uint32_t)config->transfer_mode > NEON_SPI_DMA_BURST ||
        (config->burst_length != NEON_SPI_DMA_BURST_2 && config->burst_length != NEON_SPI_DMA_BURST_4 &&
         config->burst_length != NEON_SPI_DMA_BURST_8) ||
        config->circular_mode > 1U || config->total_bytes == 0U || config->total_bytes > 0xFFFFU ||
        (config->total_bytes & 3U) != 0U) {
        return 0U;
    }
    return 1U;
}

static uint32_t spi_dma_burst_encoding(neon_spi_dma_burst_length_t burst) {
    if (burst == NEON_SPI_DMA_BURST_4) {
        return 1U;
    }
    if (burst == NEON_SPI_DMA_BURST_8) {
        return 2U;
    }
    return 0U;
}
