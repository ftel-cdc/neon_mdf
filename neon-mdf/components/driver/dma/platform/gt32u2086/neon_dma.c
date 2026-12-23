/**
 * @file neon_dma.c
 * @brief GT32U2086 hardware DMA driver implementation.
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
#define DMA_CHANNEL_COUNT 8U
#define DMA_CHANNEL_STRIDE 0x100UL
#define DMA_INTERRUPT_MASK 0x1FFFUL
#define DMA_OUTSTANDING_MASK 0x00000F0FUL
#define DMA_PERIPH_SLOT_MASK 0x1FUL
#define DMA_PERIPH_DST_SHIFT 16U
#define DMA_PERIPH_ANY_MASK (DMA_PERIPH_SLOT_MASK | (DMA_PERIPH_SLOT_MASK << DMA_PERIPH_DST_SHIFT))

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/

static uint32_t dma_valid_instance(const DMA_TypeDef *instance);
static neon_crm_peripheral_t dma_crm_peripheral(const DMA_TypeDef *instance);
static volatile uint32_t *dma_channel_reg(DMA_TypeDef *instance, uint32_t channel, size_t offset);
static uint32_t dma_channel_is_busy(DMA_TypeDef *instance, uint32_t channel);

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
    if (status == NEON_OK && reset_asserted == 0U) {
        /* Refuse to reset another active user if any channel has in-flight bus ops. */
        status = neon_dma_deinit(instance);
        if (status != NEON_OK) {
            return status;
        }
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
    for (uint32_t channel = 0U; channel < DMA_CHANNEL_COUNT; ++channel) {
        if (dma_channel_is_busy(instance, channel) != 0U) {
            neon_irq_restore(saved);
            return NEON_BUSY;
        }
    }
    for (uint32_t channel = 0U; channel < DMA_CHANNEL_COUNT; ++channel) {
        *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_ENABLE)) = 0U;
        *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_ENABLE)) = 0U;
        *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_CLEAR)) = DMA_INTERRUPT_MASK;
    }
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_park_channel */
neon_status_t neon_dma_park_channel(DMA_TypeDef *instance, uint8_t channel) {
    if (!dma_valid_instance(instance) || channel >= DMA_CHANNEL_COUNT) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved = neon_irq_save();
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_ENABLE)) = 0U;
    neon_dsb();
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_fire_channel */
neon_status_t neon_dma_fire_channel(DMA_TypeDef *instance, uint8_t channel) {
    if (!dma_valid_instance(instance) || channel >= DMA_CHANNEL_COUNT) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved = neon_irq_save();
    if (dma_channel_is_busy(instance, channel) != 0U) {
        neon_irq_restore(saved);
        return NEON_BUSY;
    }
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_CLEAR)) = DMA_INTERRUPT_MASK;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_ENABLE)) = DMA_CH0_ENABLE_EN_Msk;
    neon_dsb();
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_START)) = DMA_CH0_START_START_Msk;
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_start_transfer */
neon_status_t neon_dma_start_transfer(DMA_TypeDef *instance, const neon_dma_transfer_t *transfer) {
    if (transfer == NULL || (uint32_t)transfer->direction > NEON_DMA_DIR_PERIPH_TO_MEM) {
        return NEON_INVALID_PARAM;
    }
    if (transfer->direction != NEON_DMA_DIR_MEM_TO_MEM &&
        (transfer->peripheral_slot == 0U || transfer->peripheral_slot > DMA_PERIPH_SLOT_MASK)) {
        return NEON_INVALID_PARAM;
    }

    neon_dma_config_t config = {
        .src_addr = transfer->src_addr,
        .dst_addr = transfer->dst_addr,
        .transfer_size = transfer->byte_count,
        .channel = transfer->channel,
        .read_config = NEON_DMA_CONFIG_M2M_WORD,
        .write_config = NEON_DMA_CONFIG_M2M_WORD,
        .control = NEON_DMA_CONTROL_M2M,
        .peripheral_config = 0U,
    };
    if (transfer->direction == NEON_DMA_DIR_MEM_TO_PERIPH) {
        config.write_config = NEON_DMA_CONFIG_FIXED_WORD;
        config.peripheral_config = transfer->peripheral_slot << DMA_PERIPH_DST_SHIFT;
    } else if (transfer->direction == NEON_DMA_DIR_PERIPH_TO_MEM) {
        config.read_config = NEON_DMA_CONFIG_FIXED_WORD;
        config.peripheral_config = transfer->peripheral_slot;
    }
    return neon_dma_start_channel(instance, &config);
}

/** @copydoc neon_dma_start_channel */
neon_status_t neon_dma_start_channel(DMA_TypeDef *instance, const neon_dma_config_t *config) {
    if (!dma_valid_instance(instance) || config == NULL || config->channel >= DMA_CHANNEL_COUNT ||
        config->transfer_size == 0U || config->transfer_size > NEON_DMA_MAX_TRANSFER_SIZE ||
        ((config->src_addr | config->dst_addr | config->transfer_size | config->read_config | config->write_config) &
         3U) != 0U ||
        (config->read_config & DMA_CH0_READ_CONFIG_BURST_SIZE_Msk) == 0U ||
        (config->write_config & DMA_CH0_READ_CONFIG_BURST_SIZE_Msk) == 0U) {
        return NEON_INVALID_PARAM;
    }

    uint32_t channel = config->channel;
    uint32_t saved = neon_irq_save();
    if (dma_channel_is_busy(instance, channel) != 0U) {
        neon_irq_restore(saved);
        return NEON_BUSY;
    }
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_ENABLE)) = 0U;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_ENABLE)) = 0U;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_CMD_READ_ADDR)) = config->src_addr;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_CMD_WRITE_ADDR)) = config->dst_addr;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_CMD_TRANSFER_SIZE)) = config->transfer_size;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_CMD_CONTROL)) = config->control;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_READ_CONFIG)) = config->read_config;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_WRITE_CONFIG)) = config->write_config;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_MODE_CONFIG)) = 0U;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_PERIPHERAL_CONFIG)) = config->peripheral_config;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_CLEAR)) = DMA_INTERRUPT_MASK;
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_ENABLE)) = DMA_CH0_ENABLE_EN_Msk;
    neon_dsb();
    *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_START)) = DMA_CH0_START_START_Msk;
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_dma_poll_channel */
neon_status_t neon_dma_poll_channel(DMA_TypeDef *instance, uint8_t channel) {
    if (!dma_valid_instance(instance) || channel >= DMA_CHANNEL_COUNT) {
        return NEON_INVALID_PARAM;
    }
    uint32_t error_mask = DMA_INTERRUPT_MASK & ~DMA_CH0_INT_RAW_STATUS_CMD_DONE_Msk;
    if ((*dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_PERIPHERAL_CONFIG)) & DMA_PERIPH_ANY_MASK) !=
        0U) {
        /* Peripheral-paced channels may legitimately wait longer than the DMA watchdog window. */
        error_mask &= ~DMA_CH0_INT_RAW_STATUS_WATCHDOG_Msk;
    }
    uint32_t status = *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_RAW_STATUS));
    if ((status & error_mask) != 0U) {
        return NEON_ERROR;
    }
    if ((status & DMA_CH0_INT_RAW_STATUS_CMD_DONE_Msk) != 0U && dma_channel_is_busy(instance, channel) == 0U) {
        if ((*dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_INT_RAW_STATUS)) & error_mask) != 0U) {
            return NEON_ERROR;
        }
        neon_dmb();
        return NEON_OK;
    }
    return NEON_BUSY;
}

/** @copydoc neon_dma_wait_channel */
neon_status_t neon_dma_wait_channel(DMA_TypeDef *instance, uint8_t channel, uint32_t timeout_polls) {
    if (!dma_valid_instance(instance) || channel >= DMA_CHANNEL_COUNT) {
        return NEON_INVALID_PARAM;
    }
    for (;;) {
        neon_status_t status = neon_dma_poll_channel(instance, channel);
        if (status != NEON_BUSY) {
            return status;
        }
        if (timeout_polls-- == 0U) {
            return NEON_TIMEOUT;
        }
    }
}

/** @copydoc neon_dma_memcpy */
neon_status_t neon_dma_memcpy(DMA_TypeDef *instance, uint8_t channel, uint32_t dst, uint32_t src, uint32_t byte_count,
                              uint32_t timeout_polls) {
    if (((src | dst | byte_count) & 3U) != 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_dma_transfer_t transfer = {
        .src_addr = src,
        .dst_addr = dst,
        .byte_count = byte_count,
        .channel = channel,
        .direction = NEON_DMA_DIR_MEM_TO_MEM,
        .peripheral_slot = 0U,
    };
    neon_status_t status = neon_dma_start_transfer(instance, &transfer);
    return (status == NEON_OK) ? neon_dma_wait_channel(instance, channel, timeout_polls) : status;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static uint32_t dma_valid_instance(const DMA_TypeDef *instance) {
    return (instance == DMA0 || instance == DMA1) ? 1U : 0U;
}

static neon_crm_peripheral_t dma_crm_peripheral(const DMA_TypeDef *instance) {
    return (instance == DMA1) ? NEON_CRM_PERIPHERAL_DMA1 : NEON_CRM_PERIPHERAL_DMA0;
}

static volatile uint32_t *dma_channel_reg(DMA_TypeDef *instance, uint32_t channel, size_t offset) {
    return (volatile uint32_t *)((uintptr_t)instance + (size_t)channel * DMA_CHANNEL_STRIDE + offset);
}

static uint32_t dma_channel_is_busy(DMA_TypeDef *instance, uint32_t channel) {
    uint32_t active = *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_ACTIVE_STATUS));
    uint32_t outstanding =
        *dma_channel_reg(instance, channel, offsetof(DMA_TypeDef, CH0_OUTSTANDING_STATUS)) & DMA_OUTSTANDING_MASK;
    return (active != 0U || outstanding != 0U) ? 1U : 0U;
}
