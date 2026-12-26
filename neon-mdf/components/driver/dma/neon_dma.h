/**
 * @file neon_dma.h
 * @brief Public declarations for the GT32U2086 hardware DMA driver (DMA0 / DMA1).
 * @details
 * Multi-channel (8 channels per controller) DMA driver supporting memory-to-memory
 * and peripheral-paced transfers, interrupt callbacks, granular error flags, endian
 * byte swapping, channel priorities, and software peripheral requests (TRM Chapter 5).
 *
 * On-chip memory endpoints (BOOT_ROM, FLASH_NVR, FLASH, SRAM: 0x00000000..0x0101FFFF)
 * strictly enforce 32-bit aligned addresses, word-multiple byte counts (4..1020), and
 * word-multiple bursts. Non-volatile memory (0x00000000..0x00FFFFFF) is read-only for
 * DMA and requires single 32-bit reads (read_burst_size == 4, TRM §4.4.4). Peripheral
 * endpoints allow 8-bit, 16-bit, or 32-bit bursts up to NEON_DMA_MAX_BURST_SIZE (64 bytes).
 * @note Blocking polling/configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral;
 * timeout values are polling budgets, not milliseconds.
 */

#ifndef __NEON_DMA_H__
#define __NEON_DMA_H__

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "neon_types.h"
#include "mcu_device.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define NEON_DMA_CHANNEL_COUNT 8U
#define NEON_DMA_MAX_TRANSFER_SIZE 1020UL
#define NEON_DMA_MAX_BURST_SIZE 64UL

/* Hardware request-line indices per TRM Table 5-4 (p. 203).
 * Note: Request-line indices identify physical SoC wires; CHn_PERIPHERAL_CONFIG uses
 * 1-based peripheral selector IDs (NEON_DMA*_SLOT_*) where 0 selects memory. */
#define NEON_DMA0_REQ_SPI0_TX 0U
#define NEON_DMA0_REQ_SPI0_RX 1U
#define NEON_DMA0_REQ_UART0_TX 2U
#define NEON_DMA0_REQ_UART0_RX 3U
#define NEON_DMA0_REQ_UART1_TX 4U
#define NEON_DMA0_REQ_UART1_RX 5U
#define NEON_DMA0_REQ_UART2_TX 6U
#define NEON_DMA0_REQ_UART2_RX 7U

#define NEON_DMA1_REQ_UART3_TX 0U
#define NEON_DMA1_REQ_UART3_RX 1U
#define NEON_DMA1_REQ_UART4_TX 2U
#define NEON_DMA1_REQ_UART4_RX 3U
#define NEON_DMA1_REQ_I2C0_TX 4U
#define NEON_DMA1_REQ_I2C0_RX 5U
#define NEON_DMA1_REQ_SPI1_TX 6U
#define NEON_DMA1_REQ_SPI1_RX 7U

/* 1-based peripheral selector IDs for CHn_PERIPHERAL_CONFIG.{RD,WR}_PERIPH_NUM
 * (TRM §5.4.4, Table 5-4, and Table 8-8; 0 = memory). */
typedef enum {
    NEON_DMA_SLOT_MEMORY = 0U,
    NEON_DMA0_SLOT_SPI0 = 1U,
    NEON_DMA0_SLOT_UART0 = 2U,
    NEON_DMA0_SLOT_UART1 = 3U,
    NEON_DMA0_SLOT_UART2 = 4U,
} neon_dma0_slot_t;

typedef enum {
    NEON_DMA1_SLOT_MEMORY = 0U,
    NEON_DMA1_SLOT_UART3 = 1U,
    NEON_DMA1_SLOT_UART4 = 2U,
    NEON_DMA1_SLOT_I2C0 = 3U,
    NEON_DMA1_SLOT_SPI1 = 4U,
} neon_dma1_slot_t;

/* Channel interrupt & error status flags (TRM Reg 20-23, CHn_INT_*). */
#define NEON_DMA_FLAG_CMD_DONE DMA_CH0_INT_RAW_STATUS_CMD_DONE_Msk
#define NEON_DMA_FLAG_RD_SLVERR DMA_CH0_INT_RAW_STATUS_RD_SLVERR_Msk
#define NEON_DMA_FLAG_WR_SLVERR DMA_CH0_INT_RAW_STATUS_WR_SLVERR_Msk
#define NEON_DMA_FLAG_RD_DECERR DMA_CH0_INT_RAW_STATUS_RD_DECERR_Msk
#define NEON_DMA_FLAG_WR_DECERR DMA_CH0_INT_RAW_STATUS_WR_DECERR_Msk
#define NEON_DMA_FLAG_FIFO_OVF DMA_CH0_INT_RAW_STATUS_FIFO_OVF_Msk
#define NEON_DMA_FLAG_FIFO_UNF DMA_CH0_INT_RAW_STATUS_FIFO_UNF_Msk
#define NEON_DMA_FLAG_RD_DATA_TO DMA_CH0_INT_RAW_STATUS_RD_DATA_TO_Msk
#define NEON_DMA_FLAG_RD_ADDR_TO DMA_CH0_INT_RAW_STATUS_RD_ADDR_TO_Msk
#define NEON_DMA_FLAG_WR_RESP_TO DMA_CH0_INT_RAW_STATUS_WR_RESP_TO_Msk
#define NEON_DMA_FLAG_WR_DATA_TO DMA_CH0_INT_RAW_STATUS_WR_DATA_TO_Msk
#define NEON_DMA_FLAG_WR_ADDR_TO DMA_CH0_INT_RAW_STATUS_WR_ADDR_TO_Msk
#define NEON_DMA_FLAG_WATCHDOG DMA_CH0_INT_RAW_STATUS_WATCHDOG_Msk

#define NEON_DMA_FLAG_ERROR_MASK                                                                                       \
    (NEON_DMA_FLAG_RD_SLVERR | NEON_DMA_FLAG_WR_SLVERR | NEON_DMA_FLAG_RD_DECERR | NEON_DMA_FLAG_WR_DECERR |           \
     NEON_DMA_FLAG_FIFO_OVF | NEON_DMA_FLAG_FIFO_UNF | NEON_DMA_FLAG_RD_DATA_TO | NEON_DMA_FLAG_RD_ADDR_TO |           \
     NEON_DMA_FLAG_WR_RESP_TO | NEON_DMA_FLAG_WR_DATA_TO | NEON_DMA_FLAG_WR_ADDR_TO | NEON_DMA_FLAG_WATCHDOG)

#define NEON_DMA_FLAG_ALL_MASK (NEON_DMA_FLAG_CMD_DONE | NEON_DMA_FLAG_ERROR_MASK)

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef enum {
    NEON_DMA_DIR_MEM_TO_MEM = 0,
    NEON_DMA_DIR_MEM_TO_PERIPH = 1,
    NEON_DMA_DIR_PERIPH_TO_MEM = 2,
} neon_dma_direction_t;

typedef enum {
    NEON_DMA_END_SWAP_NONE = 0,  /* No byte swap (TRM CHn_MODE_CONFIG.END_SWAP = 00). */
    NEON_DMA_END_SWAP_16BIT = 1, /* Swap bytes within each 16-bit halfword (01). */
    NEON_DMA_END_SWAP_32BIT = 2, /* Swap bytes within each 32-bit word (10). */
} neon_dma_end_swap_t;

/**
 * @brief Logical DMA transfer descriptor.
 * @details
 * Zero-initialized optional fields (read_burst_size, write_burst_size, end_swap,
 * interrupt_mask) default to 4-byte bursts, no byte swap, and polling mode.
 */
typedef struct {
    uint32_t src_addr;
    uint32_t dst_addr;
    uint32_t byte_count; /* 1..NEON_DMA_MAX_TRANSFER_SIZE (must be multiple of 4 if on-chip memory involved). */
    uint32_t channel;    /* 0..7. */
    neon_dma_direction_t direction;
    uint32_t peripheral_slot;      /* 1..31 peripheral ID (ignored for MEM_TO_MEM). */
    uint32_t read_burst_size;      /* 0 = default 4 bytes; otherwise 1..64 (multiple of 4 for on-chip memory). */
    uint32_t write_burst_size;     /* 0 = default 4 bytes; otherwise 1..64 (multiple of 4 for on-chip memory). */
    neon_dma_end_swap_t end_swap;  /* Endian swap control. */
    uint32_t interrupt_mask;       /* Bitmask of NEON_DMA_FLAG_* to enable on start (0 = polling). */
} neon_dma_transfer_t;

/**
 * @brief Channel interrupt callback invoked from neon_dma_irq_handler().
 */
typedef void (*neon_dma_callback_t)(DMA_TypeDef *instance, uint8_t channel, uint32_t status_flags, void *context);

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Initialize a DMA controller (verifies all channels idle, clears callbacks, and resets).
 * @param[in] instance Peripheral register instance (DMA0 or DMA1).
 * @return NEON_OK on success, NEON_BUSY if any channel is active, or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_init(DMA_TypeDef *instance);

/**
 * @brief Deinitialize a DMA controller after all channels have retired.
 * @param[in] instance Peripheral register instance (DMA0 or DMA1).
 * @return NEON_OK on success, NEON_BUSY if any channel is active or has outstanding bus ops.
 */
neon_status_t neon_dma_deinit(DMA_TypeDef *instance);

/**
 * @brief Park (disable) a channel without waiting for already-accepted AXI transactions.
 * @param[in] instance Peripheral register instance.
 * @param[in] channel Channel index (0..7).
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_park_channel(DMA_TypeDef *instance, uint8_t channel);

/**
 * @brief Park a channel, wait for outstanding bus transactions to retire, and clear status.
 * @param[in] instance Peripheral register instance.
 * @param[in] channel Channel index (0..7).
 * @param[in] timeout_polls Polling iteration budget while waiting for idle; 0 checks once.
 * @return NEON_OK when fully idle and cleared, NEON_TIMEOUT if bus ops remain pending,
 *         or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_stop_channel(DMA_TypeDef *instance, uint8_t channel, uint32_t timeout_polls);

/**
 * @brief Configure and start a DMA channel using a logical transfer descriptor.
 * @param[in] instance Peripheral register instance.
 * @param[in] transfer Logical transfer parameters.
 * @return NEON_OK on success, NEON_BUSY if the channel is active, or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_start_transfer(DMA_TypeDef *instance, const neon_dma_transfer_t *transfer);

/**
 * @brief Check channel completion without blocking.
 * @param[in] instance Peripheral register instance.
 * @param[in] channel Channel index (0..7).
 * @return NEON_OK when done, idle, and retired (clears CMD_DONE & EN per TRM Table 5-7 Step 8);
 *         NEON_BUSY while in flight; NEON_ERROR on error flags (retains flags for inspection);
 *         or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_poll_channel(DMA_TypeDef *instance, uint8_t channel);

/**
 * @brief Wait for a channel command to complete within a finite polling budget.
 * @param[in] instance Peripheral register instance.
 * @param[in] channel Channel index (0..7).
 * @param[in] timeout_polls Polling iteration budget; 0 performs one completion check.
 * @return NEON_OK on completion, NEON_TIMEOUT, NEON_ERROR, or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_wait_channel(DMA_TypeDef *instance, uint8_t channel, uint32_t timeout_polls);

/**
 * @brief Read granular 12-bit error flags from CHn_INT_RAW_STATUS (excluding CMD_DONE).
 * @param[in] instance Peripheral register instance.
 * @param[in] channel Channel index (0..7).
 * @param[out] error_flags Receives bitmask of NEON_DMA_FLAG_* error flags.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_get_channel_error_flags(DMA_TypeDef *instance, uint8_t channel, uint32_t *error_flags);

/**
 * @brief Register or clear an interrupt callback for a DMA channel.
 * @param[in] instance Peripheral register instance (DMA0 or DMA1).
 * @param[in] channel Channel index (0..7).
 * @param[in] callback Callback function pointer (NULL to unregister).
 * @param[in] context User context pointer passed to @p callback.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_register_callback(DMA_TypeDef *instance, uint8_t channel, neon_dma_callback_t callback,
                                         void *context);

/**
 * @brief Enable selected interrupt events on a DMA channel (and arm controller NVIC IRQ).
 * @param[in] instance Peripheral register instance (DMA0 or DMA1).
 * @param[in] channel Channel index (0..7).
 * @param[in] interrupt_mask Bitmask of NEON_DMA_FLAG_* events to enable.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_enable_channel_interrupt(DMA_TypeDef *instance, uint8_t channel, uint32_t interrupt_mask);

/**
 * @brief Disable selected interrupt events on a DMA channel.
 * @param[in] instance Peripheral register instance (DMA0 or DMA1).
 * @param[in] channel Channel index (0..7).
 * @param[in] interrupt_mask Bitmask of NEON_DMA_FLAG_* events to disable.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_disable_channel_interrupt(DMA_TypeDef *instance, uint8_t channel, uint32_t interrupt_mask);

/**
 * @brief Dispatch pending DMA channel interrupts via CORE_STATUS (call from DMA0/DMA1 IRQ handler).
 * @param[in] instance Peripheral register instance (DMA0 or DMA1).
 */
void neon_dma_irq_handler(DMA_TypeDef *instance);

/**
 * @brief Configure high-priority read and write channels in CORE_PRIORITY_CONFIG (TRM p. 247).
 * @param[in] instance Peripheral register instance (DMA0 or DMA1).
 * @param[in] read_channel High-priority read channel index (0..7).
 * @param[in] read_enable Nonzero to enable read high priority, 0 to disable.
 * @param[in] write_channel High-priority write channel index (0..7).
 * @param[in] write_enable Nonzero to enable write high priority, 0 to disable.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_set_high_priority(DMA_TypeDef *instance, uint32_t read_channel, uint32_t read_enable,
                                         uint32_t write_channel, uint32_t write_enable);

/**
 * @brief Assert a software peripheral request on PERIPHERAL_TX_REQUEST or PERIPHERAL_RX_REQUEST.
 * @param[in] instance Peripheral register instance (DMA0 or DMA1).
 * @param[in] peripheral_slot Peripheral selector ID (1..31).
 * @param[in] is_tx Nonzero for PERIPHERAL_TX_REQUEST, 0 for PERIPHERAL_RX_REQUEST.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_trigger_software_request(DMA_TypeDef *instance, uint32_t peripheral_slot, uint8_t is_tx);

/**
 * @brief Perform a blocking 32-bit aligned memory-to-memory copy via DMA.
 * @param[in] instance Peripheral register instance.
 * @param[in] channel Channel index (0..7).
 * @param[in] dst Aligned destination address.
 * @param[in] src Aligned source address.
 * @param[in] byte_count Byte count (divisible by 4, 4..NEON_DMA_MAX_TRANSFER_SIZE).
 * @param[in] timeout_polls Polling iteration budget; 0 checks completion once.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_dma_memcpy(DMA_TypeDef *instance, uint8_t channel, uint32_t dst, uint32_t src, uint32_t byte_count,
                              uint32_t timeout_polls);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_DMA_H__ */
