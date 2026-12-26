/**
 * @file neon_dma.c
 * @brief GT32U2086 hardware DMA driver implementation.
 * @details
 * Implements TRM Chapter 5 single-command transfers, explicit CHn_AXI_ATTR=0 clearing,
 * clean completion teardown, granular error reporting, CORE_STATUS IRQ dispatch,
 * 8/16-bit peripheral bursts with 32-bit on-chip memory enforcement, END_SWAP,
 * high-priority channel arbitration, and software peripheral requests.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "dma/neon_dma.h"
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define DMA_CONTROLLER_COUNT 2U
#define DMA_CHANNEL_STRIDE 0x100UL
#define DMA_DEFAULT_BURST_SIZE 4UL
#define DMA_DEFAULT_TOKEN_COUNT 1UL
#define DMA_DEFAULT_OUTSTANDING_LIMIT 4UL
#define DMA_PERIPH_SLOT_MAX (DMA_CH0_PERIPHERAL_CONFIG_RD_PERIPH_NUM_Msk >> DMA_CH0_PERIPHERAL_CONFIG_RD_PERIPH_NUM_Pos)
#define DMA_PERIPH_ANY_MASK (DMA_CH0_PERIPHERAL_CONFIG_RD_PERIPH_NUM_Msk | DMA_CH0_PERIPHERAL_CONFIG_WR_PERIPH_NUM_Msk)
#define DMA_OUTSTANDING_MASK                                                                                           \
    (DMA_CH0_OUTSTANDING_STATUS_AR_ACCEPTED_PENDING_Msk | DMA_CH0_OUTSTANDING_STATUS_AW_ACCEPTED_PENDING_Msk)
#define DMA_ACTIVE_MASK (DMA_CH0_ACTIVE_STATUS_READ_ACTIVE_Msk | DMA_CH0_ACTIVE_STATUS_WRITE_ACTIVE_Msk)
/* Read-only non-volatile space (BOOT_ROM, FLASH_NVR, FLASH): single 32-bit DMA reads only (TRM §4.4.4). */
#define DMA_NONVOLATILE_RO_END 0x00FFFFFFUL
/* On-chip word-only memory space: BOOT_ROM (0x00000000), FLASH_NVR, FLASH, SRAM (..0x0101FFFF). */
#define DMA_ONCHIP_WORD_ONLY_END 0x0101FFFFUL
#define DMA_PRIORITY_ENABLE_BIT 0x8UL

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef struct {
    neon_dma_callback_t callback;
    void *context;
} dma_channel_cb_t;

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static dma_channel_cb_t g_dma_callbacks[DMA_CONTROLLER_COUNT][NEON_DMA_CHANNEL_COUNT];

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static uint32_t dma_controller_index(const DMA_TypeDef *instance);
static uint32_t dma_valid_instance(const DMA_TypeDef *instance);
static neon_crm_peripheral_t dma_crm_peripheral(const DMA_TypeDef *instance);
static volatile uint32_t *dma_channel_reg(DMA_TypeDef *instance, uint32_t channel, size_t offset);
static uint32_t dma_channel_is_busy(DMA_TypeDef *instance, uint32_t channel);
static uint32_t dma_is_onchip_word_only(uint32_t address);
static uint32_t dma_endpoint_burst_valid(uint32_t address, uint32_t burst_size, uint32_t byte_count,
                                         uint32_t is_write);
static uint32_t dma_build_read_config(uint32_t burst_size, uint32_t increment);
static uint32_t dma_build_write_config(uint32_t burst_size, uint32_t increment);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_dma_init */
neon_status_t neon_dma_init(DMA_TypeDef *instance) {
    if (!dma_valid_instance(instance)) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(dma_crm_peripheral(instance));
    if (status != NEON_OK) {
        return status;
    }

    uint32_t reset_asserted = 0U;
    status = neon_crm_is_peripheral_reset_asserted(dma_crm_peripheral(instance), &reset_asserted);
    if ((status == NEON_OK) && (reset_asserted == 0U)) {
        /* Refuse to reset another active user if any channel has in-flight bus ops. */
        status = neon_dma_deinit(instance);
        if (status != NEON_OK) {
            return status;
        }
    }

    uint32_t ctrl_idx = dma_controller_index(instance);
    for (uint32_t ch = 0U; ch < NEON_DMA_CHANNEL_COUNT; ++ch) {
        g_dma_callbacks[ctrl_idx][ch].callback = NULL;
        g_dma_callbacks[ctrl_idx][ch].context = NULL;
    }

    return neon_crm_peripheral_reset(dma_crm_peripheral(instance));
}

/** @copydoc neon_dma_deinit */
neon_status_t neon_dma_deinit(DMA_TypeDef *instance) {
    if (!dma_valid_instance(instance)) {
        return NEON_INVALID_PARAM;
    }

    uint32_t saved = neon_irq_save();
    /* A disabled active channel is parked, not aborted: require all bus ops retired first. */
    for (uint32_t channel = 0U; channel < NEON_DMA_CHANNEL_COUNT; ++channel) {
        if (dma_channel_is_busy(instance, channel) != 0U) {
            neon_irq_restore(saved);
            return NEON_BUSY;
        }
    }

    uint32_t ctrl_idx = dma_controller_index(instance);
    for (uint32_t channel = 0U; channel < NEON_DMA_CHANNEL_COUNT; ++channel) {
        *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_ENABLE)) = 0UL;
        *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_ENABLE)) = 0UL;
        *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_CLEAR)) = NEON_DMA_FLAG_ALL_MASK;
        g_dma_callbacks[ctrl_idx][channel].callback = NULL;
        g_dma_callbacks[ctrl_idx][channel].context = NULL;
    }
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_park_channel */
neon_status_t neon_dma_park_channel(DMA_TypeDef *instance, uint8_t channel) {
    if (!dma_valid_instance(instance) || (channel >= NEON_DMA_CHANNEL_COUNT)) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved = neon_irq_save();
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_ENABLE)) = 0UL;
    neon_dsb();
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_stop_channel */
neon_status_t neon_dma_stop_channel(DMA_TypeDef *instance, uint8_t channel, uint32_t timeout_polls) {
    if (!dma_valid_instance(instance) || (channel >= NEON_DMA_CHANNEL_COUNT)) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_dma_park_channel(instance, channel);
    if (status != NEON_OK) {
        return status;
    }

    uint32_t remaining = timeout_polls;
    while (dma_channel_is_busy(instance, channel) != 0U) {
        if (remaining == 0UL) {
            return NEON_TIMEOUT;
        }
        --remaining;
    }

    uint32_t saved = neon_irq_save();
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_ENABLE)) = 0UL;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_CLEAR)) = NEON_DMA_FLAG_ALL_MASK;
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_start_transfer */
neon_status_t neon_dma_start_transfer(DMA_TypeDef *instance, const neon_dma_transfer_t *transfer) {
    if (!dma_valid_instance(instance) || (transfer == NULL) || (transfer->channel >= NEON_DMA_CHANNEL_COUNT) ||
        ((uint32_t)transfer->direction > (uint32_t)NEON_DMA_DIR_PERIPH_TO_MEM) ||
        ((uint32_t)transfer->end_swap > (uint32_t)NEON_DMA_END_SWAP_32BIT) || (transfer->byte_count == 0UL) ||
        (transfer->byte_count > NEON_DMA_MAX_TRANSFER_SIZE) ||
        ((transfer->interrupt_mask & ~NEON_DMA_FLAG_ALL_MASK) != 0UL)) {
        return NEON_INVALID_PARAM;
    }

    if ((transfer->direction != NEON_DMA_DIR_MEM_TO_MEM) &&
        ((transfer->peripheral_slot == 0UL) || (transfer->peripheral_slot > DMA_PERIPH_SLOT_MAX))) {
        return NEON_INVALID_PARAM;
    }

    uint32_t rd_burst = (transfer->read_burst_size == 0UL) ? DMA_DEFAULT_BURST_SIZE : transfer->read_burst_size;
    uint32_t wr_burst = (transfer->write_burst_size == 0UL) ? DMA_DEFAULT_BURST_SIZE : transfer->write_burst_size;
    if ((dma_endpoint_burst_valid(transfer->src_addr, rd_burst, transfer->byte_count, 0U) == 0U) ||
        (dma_endpoint_burst_valid(transfer->dst_addr, wr_burst, transfer->byte_count, 1U) == 0U)) {
        return NEON_INVALID_PARAM;
    }

    uint32_t rd_inc = (transfer->direction != NEON_DMA_DIR_PERIPH_TO_MEM) ? 1U : 0U;
    uint32_t wr_inc = (transfer->direction != NEON_DMA_DIR_MEM_TO_PERIPH) ? 1U : 0U;
    uint32_t read_cfg = dma_build_read_config(rd_burst, rd_inc);
    uint32_t write_cfg = dma_build_write_config(wr_burst, wr_inc);
    uint32_t cmd_ctrl = DMA_CH0_CMD_CONTROL_CMD_LAST_Msk | DMA_CH0_CMD_CONTROL_CMD_SET_INT_Msk;
    uint32_t mode_cfg = ((uint32_t)transfer->end_swap << DMA_CH0_MODE_CONFIG_END_SWAP_Pos) &
                        DMA_CH0_MODE_CONFIG_END_SWAP_Msk;
    uint32_t periph_cfg = 0UL;

    if (transfer->direction == NEON_DMA_DIR_MEM_TO_PERIPH) {
        periph_cfg = (transfer->peripheral_slot << DMA_CH0_PERIPHERAL_CONFIG_WR_PERIPH_NUM_Pos) &
                     DMA_CH0_PERIPHERAL_CONFIG_WR_PERIPH_NUM_Msk;
    } else if (transfer->direction == NEON_DMA_DIR_PERIPH_TO_MEM) {
        periph_cfg = (transfer->peripheral_slot << DMA_CH0_PERIPHERAL_CONFIG_RD_PERIPH_NUM_Pos) &
                     DMA_CH0_PERIPHERAL_CONFIG_RD_PERIPH_NUM_Msk;
    }

    uint32_t channel = transfer->channel;
    uint32_t saved = neon_irq_save();
    if (dma_channel_is_busy(instance, channel) != 0U) {
        neon_irq_restore(saved);
        return NEON_BUSY;
    }

    /* Follow TRM Table 5-5 / Table 5-7 Steps 3-6, including explicit CHn_AXI_ATTR = 0. */
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_ENABLE)) = 0UL;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_ENABLE)) = 0UL;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_CLEAR)) = NEON_DMA_FLAG_ALL_MASK;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_CMD_READ_ADDR)) = transfer->src_addr;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_CMD_WRITE_ADDR)) = transfer->dst_addr;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_CMD_TRANSFER_SIZE)) = transfer->byte_count;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_CMD_CONTROL)) = cmd_ctrl;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_READ_CONFIG)) = read_cfg;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_WRITE_CONFIG)) = write_cfg;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_MODE_CONFIG)) = mode_cfg;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_PERIPHERAL_CONFIG)) = periph_cfg;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_AXI_ATTR)) = 0UL;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_ENABLE)) = transfer->interrupt_mask;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_ENABLE)) = DMA_CH0_ENABLE_EN_Msk;
    neon_dsb();
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_START)) = DMA_CH0_START_START_Msk;
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_poll_channel */
neon_status_t neon_dma_poll_channel(DMA_TypeDef *instance, uint8_t channel) {
    if (!dma_valid_instance(instance) || (channel >= NEON_DMA_CHANNEL_COUNT)) {
        return NEON_INVALID_PARAM;
    }

    uint32_t error_mask = NEON_DMA_FLAG_ERROR_MASK;
    if ((*dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_PERIPHERAL_CONFIG)) & DMA_PERIPH_ANY_MASK) !=
        0UL) {
        /* Peripheral-paced channels may legitimately wait longer than the DMA watchdog window. */
        error_mask &= ~NEON_DMA_FLAG_WATCHDOG;
    }

    uint32_t status = *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_RAW_STATUS));
    if ((status & error_mask) != 0UL) {
        return NEON_ERROR;
    }

    if (((status & NEON_DMA_FLAG_CMD_DONE) != 0UL) && (dma_channel_is_busy(instance, channel) == 0U)) {
        if ((*dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_RAW_STATUS)) & error_mask) != 0UL) {
            return NEON_ERROR;
        }
        /* Per TRM Table 5-7 Step 8: clear CMD_DONE and EN on error-free completion. */
        *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_CLEAR)) = NEON_DMA_FLAG_CMD_DONE;
        *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_ENABLE)) = 0UL;
        neon_dmb();
        return NEON_OK;
    }

    return NEON_BUSY;
}

/** @copydoc neon_dma_wait_channel */
neon_status_t neon_dma_wait_channel(DMA_TypeDef *instance, uint8_t channel, uint32_t timeout_polls) {
    if (!dma_valid_instance(instance) || (channel >= NEON_DMA_CHANNEL_COUNT)) {
        return NEON_INVALID_PARAM;
    }

    for (;;) {
        neon_status_t status = neon_dma_poll_channel(instance, channel);
        if (status != NEON_BUSY) {
            return status;
        }
        if (timeout_polls-- == 0UL) {
            return NEON_TIMEOUT;
        }
    }
}

/** @copydoc neon_dma_get_channel_error_flags */
neon_status_t neon_dma_get_channel_error_flags(DMA_TypeDef *instance, uint8_t channel, uint32_t *error_flags) {
    if (!dma_valid_instance(instance) || (channel >= NEON_DMA_CHANNEL_COUNT) || (error_flags == NULL)) {
        return NEON_INVALID_PARAM;
    }

    *error_flags =
        *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_RAW_STATUS)) & NEON_DMA_FLAG_ERROR_MASK;
    return NEON_OK;
}

/** @copydoc neon_dma_register_callback */
neon_status_t neon_dma_register_callback(DMA_TypeDef *instance, uint8_t channel, neon_dma_callback_t callback,
                                         void *context) {
    if (!dma_valid_instance(instance) || (channel >= NEON_DMA_CHANNEL_COUNT)) {
        return NEON_INVALID_PARAM;
    }

    uint32_t ctrl_idx = dma_controller_index(instance);
    uint32_t saved = neon_irq_save();
    g_dma_callbacks[ctrl_idx][channel].callback = callback;
    g_dma_callbacks[ctrl_idx][channel].context = context;
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_enable_channel_interrupt */
neon_status_t neon_dma_enable_channel_interrupt(DMA_TypeDef *instance, uint8_t channel, uint32_t interrupt_mask) {
    if (!dma_valid_instance(instance) || (channel >= NEON_DMA_CHANNEL_COUNT) || (interrupt_mask == 0UL) ||
        ((interrupt_mask & ~NEON_DMA_FLAG_ALL_MASK) != 0UL)) {
        return NEON_INVALID_PARAM;
    }

    uint32_t saved = neon_irq_save();
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_ENABLE)) |= interrupt_mask;
#if defined(__arm__)
    NVIC_EnableIRQ((instance == DMA1) ? DMA1_IRQn : DMA0_IRQn);
#endif
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_disable_channel_interrupt */
neon_status_t neon_dma_disable_channel_interrupt(DMA_TypeDef *instance, uint8_t channel, uint32_t interrupt_mask) {
    if (!dma_valid_instance(instance) || (channel >= NEON_DMA_CHANNEL_COUNT) || (interrupt_mask == 0UL) ||
        ((interrupt_mask & ~NEON_DMA_FLAG_ALL_MASK) != 0UL)) {
        return NEON_INVALID_PARAM;
    }

    uint32_t saved = neon_irq_save();
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_ENABLE)) &= ~interrupt_mask;
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_irq_handler */
void neon_dma_irq_handler(DMA_TypeDef *instance) {
    if (!dma_valid_instance(instance)) {
        return;
    }

    uint32_t ctrl_idx = dma_controller_index(instance);
    uint32_t bitmap = (instance->CORE_STATUS & DMA_CORE_STATUS_CHANNEL_INTERRUPT_BITMAP_Msk) >>
                      DMA_CORE_STATUS_CHANNEL_INTERRUPT_BITMAP_Pos;

    for (uint32_t ch = 0U; ch < NEON_DMA_CHANNEL_COUNT; ++ch) {
        if ((bitmap & (1UL << ch)) == 0UL) {
            continue;
        }

        uint32_t status = *dma_channel_reg(instance, ch, offsetof(DMA_TypeDef, CH0_INT_STATUS)) & NEON_DMA_FLAG_ALL_MASK;
        if (status == 0UL) {
            continue;
        }

        *dma_channel_reg(instance, ch, offsetof(DMA_TypeDef, CH0_INT_CLEAR)) = status;
        if (((status & NEON_DMA_FLAG_CMD_DONE) != 0UL) && ((status & NEON_DMA_FLAG_ERROR_MASK) == 0UL) &&
            (dma_channel_is_busy(instance, ch) == 0U)) {
            *dma_channel_reg(instance, ch, offsetof(DMA_TypeDef, CH0_ENABLE)) = 0UL;
        }

        neon_dma_callback_t cb = g_dma_callbacks[ctrl_idx][ch].callback;
        void *ctx = g_dma_callbacks[ctrl_idx][ch].context;
        if (cb != NULL) {
            cb(instance, (uint8_t)ch, status, ctx);
        }
    }
}

/** @copydoc neon_dma_set_high_priority */
neon_status_t neon_dma_set_high_priority(DMA_TypeDef *instance, uint32_t read_channel, uint32_t read_enable,
                                         uint32_t write_channel, uint32_t write_enable) {
    if (!dma_valid_instance(instance) || (read_channel >= NEON_DMA_CHANNEL_COUNT) ||
        (write_channel >= NEON_DMA_CHANNEL_COUNT) || (read_enable > 1UL) || (write_enable > 1UL)) {
        return NEON_INVALID_PARAM;
    }

    uint32_t rd_field = (read_enable != 0UL) ? (DMA_PRIORITY_ENABLE_BIT | read_channel) : 0UL;
    uint32_t wr_field = (write_enable != 0UL) ? (DMA_PRIORITY_ENABLE_BIT | write_channel) : 0UL;

    uint32_t saved = neon_irq_save();
    uint32_t reg = instance->CORE_PRIORITY_CONFIG;
    reg &= ~(DMA_CORE_PRIORITY_CONFIG_READ_HIGH_Msk | DMA_CORE_PRIORITY_CONFIG_WRITE_HIGH_Msk);
    reg |= (rd_field << DMA_CORE_PRIORITY_CONFIG_READ_HIGH_Pos) & DMA_CORE_PRIORITY_CONFIG_READ_HIGH_Msk;
    reg |= (wr_field << DMA_CORE_PRIORITY_CONFIG_WRITE_HIGH_Pos) & DMA_CORE_PRIORITY_CONFIG_WRITE_HIGH_Msk;
    instance->CORE_PRIORITY_CONFIG = reg;
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_trigger_software_request */
neon_status_t neon_dma_trigger_software_request(DMA_TypeDef *instance, uint32_t peripheral_slot, uint8_t is_tx) {
    if (!dma_valid_instance(instance) || (peripheral_slot == 0UL) || (peripheral_slot > DMA_PERIPH_SLOT_MAX) ||
        (is_tx > 1U)) {
        return NEON_INVALID_PARAM;
    }

    uint32_t bit = 1UL << peripheral_slot;
    uint32_t saved = neon_irq_save();
    if (is_tx != 0U) {
        instance->PERIPHERAL_TX_REQUEST |= bit;
    } else {
        instance->PERIPHERAL_RX_REQUEST |= bit;
    }
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_memcpy */
neon_status_t neon_dma_memcpy(DMA_TypeDef *instance, uint8_t channel, uint32_t dst, uint32_t src, uint32_t byte_count,
                              uint32_t timeout_polls) {
    if (((src | dst | byte_count) & 3UL) != 0UL) {
        return NEON_INVALID_PARAM;
    }

    neon_dma_transfer_t transfer = {
        .src_addr = src,
        .dst_addr = dst,
        .byte_count = byte_count,
        .channel = channel,
        .direction = NEON_DMA_DIR_MEM_TO_MEM,
        .peripheral_slot = 0UL,
        .read_burst_size = DMA_DEFAULT_BURST_SIZE,
        .write_burst_size = DMA_DEFAULT_BURST_SIZE,
        .end_swap = NEON_DMA_END_SWAP_NONE,
        .interrupt_mask = 0UL,
    };

    neon_status_t status = neon_dma_start_transfer(instance, &transfer);
    return (status == NEON_OK) ? neon_dma_wait_channel(instance, channel, timeout_polls) : status;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static uint32_t dma_controller_index(const DMA_TypeDef *instance) {
    return (instance == DMA1) ? 1U : 0U;
}

static uint32_t dma_valid_instance(const DMA_TypeDef *instance) {
    return ((instance == DMA0) || (instance == DMA1)) ? 1U : 0U;
}

static neon_crm_peripheral_t dma_crm_peripheral(const DMA_TypeDef *instance) {
    return (instance == DMA1) ? NEON_CRM_PERIPHERAL_DMA1 : NEON_CRM_PERIPHERAL_DMA0;
}

static volatile uint32_t *dma_channel_reg(DMA_TypeDef *instance, uint32_t channel, size_t offset) {
    return (volatile uint32_t *)((uintptr_t)instance + (size_t)channel * DMA_CHANNEL_STRIDE + offset);
}

static uint32_t dma_channel_is_busy(DMA_TypeDef *instance, uint32_t channel) {
    uint32_t active = *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_ACTIVE_STATUS)) & DMA_ACTIVE_MASK;
    uint32_t outstanding =
        *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_OUTSTANDING_STATUS)) & DMA_OUTSTANDING_MASK;
    return ((active != 0UL) || (outstanding != 0UL)) ? 1U : 0U;
}

static uint32_t dma_is_onchip_word_only(uint32_t address) {
    return (address <= DMA_ONCHIP_WORD_ONLY_END) ? 1U : 0U;
}

static uint32_t dma_endpoint_burst_valid(uint32_t address, uint32_t burst_size, uint32_t byte_count,
                                         uint32_t is_write) {
    if ((burst_size == 0UL) || (burst_size > NEON_DMA_MAX_BURST_SIZE)) {
        return 0U;
    }

    if (address <= DMA_NONVOLATILE_RO_END) {
        /* TRM §4.4.4: BOOT_ROM, FLASH_NVR, and FLASH are read-only for DMA and require
         * single (non-burst) 32-bit reads (burst_size == 4). */
        if ((is_write != 0U) || (burst_size != 4UL)) {
            return 0U;
        }
    }

    if (dma_is_onchip_word_only(address) != 0U) {
        /* TRM §5.4.3: on-chip ROM/Flash/SRAM require 32-bit aligned addresses,
         * word-multiple byte counts, and word-multiple bursts. */
        if (((address | byte_count | burst_size) & 3UL) != 0UL) {
            return 0U;
        }
        return 1U;
    }

    /* Peripheral endpoints allow 1-byte (8-bit), 2-byte (16-bit), or 4-byte-multiple bursts. */
    if (burst_size == 1UL) {
        return 1U;
    }
    if (burst_size == 2UL) {
        return (((address | byte_count) & 1UL) == 0UL) ? 1U : 0U;
    }
    return (((address | burst_size) & 3UL) == 0UL) ? 1U : 0U;
}

static uint32_t dma_build_read_config(uint32_t burst_size, uint32_t increment) {
    uint32_t cfg = ((burst_size << DMA_CH0_READ_CONFIG_BURST_SIZE_Pos) & DMA_CH0_READ_CONFIG_BURST_SIZE_Msk) |
                   ((DMA_DEFAULT_TOKEN_COUNT << DMA_CH0_READ_CONFIG_TOKEN_COUNT_Pos) &
                    DMA_CH0_READ_CONFIG_TOKEN_COUNT_Msk) |
                   ((DMA_DEFAULT_OUTSTANDING_LIMIT << DMA_CH0_READ_CONFIG_OUTSTANDING_LIMIT_Pos) &
                    DMA_CH0_READ_CONFIG_OUTSTANDING_LIMIT_Msk);
    if (increment != 0U) {
        cfg |= DMA_CH0_READ_CONFIG_ADDR_INC_Msk;
    }
    return cfg;
}

static uint32_t dma_build_write_config(uint32_t burst_size, uint32_t increment) {
    uint32_t cfg = ((burst_size << DMA_CH0_WRITE_CONFIG_BURST_SIZE_Pos) & DMA_CH0_WRITE_CONFIG_BURST_SIZE_Msk) |
                   ((DMA_DEFAULT_TOKEN_COUNT << DMA_CH0_WRITE_CONFIG_TOKEN_COUNT_Pos) &
                    DMA_CH0_WRITE_CONFIG_TOKEN_COUNT_Msk) |
                   ((DMA_DEFAULT_OUTSTANDING_LIMIT << DMA_CH0_WRITE_CONFIG_OUTSTANDING_LIMIT_Pos) &
                    DMA_CH0_WRITE_CONFIG_OUTSTANDING_LIMIT_Msk);
    if (increment != 0U) {
        cfg |= DMA_CH0_WRITE_CONFIG_ADDR_INC_Msk;
    }
    return cfg;
}
