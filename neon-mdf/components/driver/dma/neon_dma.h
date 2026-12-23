/**
 * @file neon_dma.h
 * @brief Public declarations for the hardware DMA driver.
 * @details
 * Multi-channel 32-bit DMA controller supporting memory-to-memory and peripheral-paced
 * transfers. Blocking polling/configuration operations are intended for task context.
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
#define NEON_DMA_CONFIG_M2M_WORD 0x84010004UL
#define NEON_DMA_CONFIG_FIXED_WORD 0x04010004UL
#define NEON_DMA_CONTROL_M2M 0x3UL
#define NEON_DMA_MAX_TRANSFER_SIZE 1020UL

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef enum {
    NEON_DMA_DIR_MEM_TO_MEM = 0,
    NEON_DMA_DIR_MEM_TO_PERIPH = 1,
    NEON_DMA_DIR_PERIPH_TO_MEM = 2,
} neon_dma_direction_t;

/**
 * @brief Portable logical DMA transfer descriptor (32-bit aligned word transfers).
 */
typedef struct {
    uint32_t src_addr;
    uint32_t dst_addr;
    uint32_t byte_count; /* Bytes, divisible by 4, 4..NEON_DMA_MAX_TRANSFER_SIZE. */
    uint32_t channel;    /* 0..7. */
    neon_dma_direction_t direction;
    uint32_t peripheral_slot; /* Hardware request slot (ignored for MEM_TO_MEM). */
} neon_dma_transfer_t;

/**
 * @brief Low-level channel register configuration (for advanced/custom burst layouts).
 */
typedef struct {
    uint32_t src_addr;
    uint32_t dst_addr;
    uint32_t transfer_size; /* Bytes, divisible by 4, 4..NEON_DMA_MAX_TRANSFER_SIZE. */
    uint32_t channel;       /* 0..7. */
    uint32_t read_config;   /* Burst size in bytes must be divisible by 4. */
    uint32_t write_config;
    uint32_t control;
    uint32_t peripheral_config;
} neon_dma_config_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Initialize a DMA controller (verifies all channels idle, enables clock, and resets).
 * @param[in] instance Peripheral register instance (DMA0 or DMA1).
 * @return NEON_OK on success, NEON_BUSY if any channel is active, or an error code.
 */
neon_status_t neon_dma_init(DMA_TypeDef *instance);

/**
 * @brief Deinitialize a DMA controller after all channels have retired.
 * @param[in] instance Peripheral register instance.
 * @return NEON_OK on success, NEON_BUSY if any channel is active or has outstanding bus ops.
 */
neon_status_t neon_dma_deinit(DMA_TypeDef *instance);

/**
 * @brief Park (disable) a channel without aborting already-accepted AXI transactions.
 * @param[in] instance Peripheral register instance.
 * @param[in] channel Channel index (0..7).
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_park_channel(DMA_TypeDef *instance, uint8_t channel);

/**
 * @brief Configure and start a DMA channel using a portable logical transfer descriptor.
 * @param[in] instance Peripheral register instance.
 * @param[in] transfer Logical transfer parameters.
 * @return NEON_OK on success, NEON_BUSY if the channel is active, or an error code.
 */
neon_status_t neon_dma_start_transfer(DMA_TypeDef *instance, const neon_dma_transfer_t *transfer);

/**
 * @brief Configure and start a DMA channel using low-level register settings.
 * @param[in] instance Peripheral register instance.
 * @param[in] config Channel configuration.
 * @return NEON_OK on success, NEON_BUSY if the channel is active, or an error code.
 */
neon_status_t neon_dma_start_channel(DMA_TypeDef *instance, const neon_dma_config_t *config);

/**
 * @brief Wait for a channel command to complete within a finite polling budget.
 * @param[in] instance Peripheral register instance.
 * @param[in] channel Channel index (0..7).
 * @param[in] timeout_polls Polling iteration budget; zero performs one completion check.
 * @return NEON_OK on completion, NEON_TIMEOUT, or an error code.
 */
neon_status_t neon_dma_wait_channel(DMA_TypeDef *instance, uint8_t channel, uint32_t timeout_polls);

/**
 * @brief Check channel completion without waiting.
 * @param[in] instance Peripheral register instance.
 * @param[in] channel Channel index (0..7).
 * @return NEON_OK when done, idle, and all AXI transactions have retired;
 *         NEON_BUSY while in flight; or an error code.
 */
neon_status_t neon_dma_poll_channel(DMA_TypeDef *instance, uint8_t channel);

/**
 * @brief Start a previously configured channel.
 * @param[in] instance Peripheral register instance.
 * @param[in] channel Channel index (0..7).
 * @return NEON_OK on success, NEON_BUSY, or NEON_INVALID_PARAM.
 */
neon_status_t neon_dma_fire_channel(DMA_TypeDef *instance, uint8_t channel);

/**
 * @brief Perform a blocking 32-bit aligned memory-to-memory copy via DMA.
 * @param[in] instance Peripheral register instance.
 * @param[in] channel Channel index (0..7).
 * @param[in] dst Aligned destination address.
 * @param[in] src Aligned source address.
 * @param[in] byte_count Byte count (divisible by 4, <= NEON_DMA_MAX_TRANSFER_SIZE).
 * @param[in] timeout_polls Polling iteration budget; zero checks completion once.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_dma_memcpy(DMA_TypeDef *instance, uint8_t channel, uint32_t dst, uint32_t src, uint32_t byte_count,
                              uint32_t timeout_polls);

#ifdef __cplusplus
}
#endif
#endif /* __NEON_DMA_H__ */
