/**
 * @file neon_aes.h
 * @brief Public declarations for the GT32U2086 native AES-128 cryptographic engine.
 * @details
 * Supports all five hardware block modes (TRM Table 6-3): ECB, CBC, CFB (with configurable
 * segment size via `CTR0[3:0]`, Table 6-4), OFB, and CTR; multi-block chaining via
 * `CTRL.CHAIN_EN`; blocking and interrupt/async (`AES_IRQn`, IRQ 7) operation; and
 * unconditional key/IV/counter/data zeroization on teardown.
 *
 * **FIPS-197 Data Word Order (TRM §6.4.5):**
 * Every 128-bit quantity (`key`, `iv`, `ctr`, `in`, `out`) is passed as four 32-bit words
 * in native low-word-first register order:
 * - `word[0]` -> `KEY0/IV0/CTR0/DIN0/DOUT0` = bits `[31:0]`  (FIPS-197 bytes `12..15`, big-endian)
 * - `word[1]` -> `KEY1/IV1/CTR1/DIN1/DOUT1` = bits `[63:32]` (FIPS-197 bytes `8..11`)
 * - `word[2]` -> `KEY2/IV2/CTR2/DIN2/DOUT2` = bits `[95:64]` (FIPS-197 bytes `4..7`)
 * - `word[3]` -> `KEY3/IV3/CTR3/DIN3/DOUT3` = bits `[127:96]` (FIPS-197 bytes `0..3`, MSB first)
 * Example (FIPS-197 App. C.1 key `00010203 04050607 08090a0b 0c0d0e0f`):
 * `key[0]=0x0C0D0E0F, key[1]=0x08090A0B, key[2]=0x04050607, key[3]=0x00010203`.
 *
 * @note Blocking polling/configuration operations are intended for task context.
 * Serialize access to the single AES instance when sharing it across tasks;
 * `timeout_polls` values are polling budgets, not milliseconds.
 */

#ifndef __NEON_AES_H__
#define __NEON_AES_H__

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
/** @brief Hardware AES operating modes matching `CTRL.MODE[5:3]` directly (TRM Table 6-3). */
#define NEON_AES_MODE_ECB 0x0U
#define NEON_AES_MODE_CBC 0x1U
#define NEON_AES_MODE_CFB 0x2U
#define NEON_AES_MODE_OFB 0x3U
#define NEON_AES_MODE_CTR 0x4U

#define NEON_AES_DIRECTION_ENCRYPT 0x0U
#define NEON_AES_DIRECTION_DECRYPT (1U << 3)

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
/** @brief CFB segment size encoding for `CTR0[3:0]` (TRM Table 6-4, NIST SP 800-38A). */
typedef enum {
    NEON_AES_CFB_SEGMENT_1 = 0U,   /* CFB-1   */
    NEON_AES_CFB_SEGMENT_2 = 1U,   /* CFB-2   */
    NEON_AES_CFB_SEGMENT_4 = 2U,   /* CFB-4   */
    NEON_AES_CFB_SEGMENT_8 = 3U,   /* CFB-8   */
    NEON_AES_CFB_SEGMENT_16 = 4U,  /* CFB-16  */
    NEON_AES_CFB_SEGMENT_32 = 5U,  /* CFB-32  */
    NEON_AES_CFB_SEGMENT_64 = 6U,  /* CFB-64  */
    NEON_AES_CFB_SEGMENT_128 = 7U, /* CFB-128 */
} neon_aes_cfb_segment_t;

typedef struct {
    uint32_t mode;                           /* NEON_AES_MODE_* (ECB, CBC, CFB, OFB, CTR). */
    uint32_t direction;                      /* NEON_AES_DIRECTION_ENCRYPT or NEON_AES_DIRECTION_DECRYPT. */
    neon_aes_cfb_segment_t cfb_segment_size; /* Used only in NEON_AES_MODE_CFB (0..7). */
} neon_aes_config_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill a default AES-128 configuration (ECB, encrypt, CFB-128).
 * @param[out] config Destination configuration struct.
 */
void neon_aes_get_default_config(neon_aes_config_t *config);

/**
 * @brief Initialize the AES-128 engine and configure mode and direction.
 * @param[in] instance Peripheral register instance (`AES`).
 * @param[in] init Initialization configuration.
 * @return NEON_OK on success, NEON_BUSY if an operation is in progress, or a status error code.
 * @details
 * Resets chaining state (`CHAIN_EN = 0`) so the next block loads `IV0..3` or `CTR0..3`.
 * In `NEON_AES_MODE_CFB`, also programs `CTR0[3:0]` with `init->cfb_segment_size`.
 */
neon_status_t neon_aes_init(AES_TypeDef *instance, const neon_aes_config_t *init);

/**
 * @brief Unconditionally zeroize AES key/IV/counter/input registers, reset, and gate clock.
 * @param[in] instance Peripheral register instance (`AES`).
 * @return NEON_OK on success, or a CRM status error code.
 * @details
 * Always scrubs `KEY0..3`, `IV0..3`, `CTR0..3`, and `DIN0..3` and pulses CRM reset even if
 * the engine was busy, timed out, or uninitialized, preventing key material leakage.
 */
neon_status_t neon_aes_deinit(AES_TypeDef *instance);

/**
 * @brief Load a 128-bit AES key in native register order (`KEY0` = bits `[31:0]`).
 * @param[in] instance Peripheral register instance (`AES`).
 * @param[in] key Four 32-bit key words.
 * @return NEON_OK on success, NEON_BUSY if engine is busy, or a status error code.
 */
neon_status_t neon_aes_set_key128(AES_TypeDef *instance, const uint32_t key[4]);

/**
 * @brief Load the 128-bit IV (CBC/CFB/OFB) or initial counter (CTR) and reset chaining state.
 * @param[in] instance Peripheral register instance (`AES`).
 * @param[in] iv Four 32-bit IV/counter words in native register order.
 * @return NEON_OK on success, NEON_BUSY if engine is busy, or a status error code.
 * @details
 * Writes `CTR0..3` only in `NEON_AES_MODE_CTR`, and writes `IV0..3` only in `CBC`/`CFB`/`OFB`
 * (never clobbering `CTR0[3:0]` CFB segment configuration).
 */
neon_status_t neon_aes_set_iv(AES_TypeDef *instance, const uint32_t iv[4]);

/**
 * @brief Explicitly load the 128-bit CTR counter registers (`CTR0..CTR3`) and reset chaining state.
 * @param[in] instance Peripheral register instance (`AES`).
 * @param[in] counter Four 32-bit counter words in native register order.
 * @return NEON_OK on success, NEON_BUSY if engine is busy, or a status error code.
 */
neon_status_t neon_aes_set_counter(AES_TypeDef *instance, const uint32_t counter[4]);

/**
 * @brief Set the CFB segment size in `CTR0[3:0]` (TRM §6.4.2, Table 6-4).
 * @param[in] instance Peripheral register instance (`AES`).
 * @param[in] segment_size Segment width (`NEON_AES_CFB_SEGMENT_1`..`NEON_AES_CFB_SEGMENT_128`).
 * @return NEON_OK on success, NEON_BUSY if engine is busy, or a status error code.
 */
neon_status_t neon_aes_set_cfb_segment_size(AES_TypeDef *instance, neon_aes_cfb_segment_t segment_size);

/**
 * @brief Reset multi-block chaining state so the next block reloads `IV0..3` / `CTR0..3` (`CHAIN_EN = 0`).
 * @param[in] instance Peripheral register instance (`AES`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_aes_reset_chain(AES_TypeDef *instance);

/**
 * @brief Process one 128-bit block (automatically chains subsequent blocks in CBC/CFB/OFB/CTR).
 * @param[in] instance Peripheral register instance (`AES`).
 * @param[in] in Four 32-bit input words in native register order.
 * @param[out] out Four 32-bit output words in native register order.
 * @param[in] timeout_polls Polling iteration budget per wait stage; not milliseconds.
 * @return NEON_OK on success, NEON_TIMEOUT on expiry, or a status error code.
 * @details
 * Uses `CTRL.CHAIN_EN = 0` for the first block after init/set_iv/set_counter/reset_chain,
 * and `CTRL.CHAIN_EN = 1` for subsequent blocks in non-ECB modes (TRM §6.4.3).
 */
neon_status_t neon_aes_process_block(AES_TypeDef *instance, const uint32_t in[4], uint32_t out[4],
                                     uint32_t timeout_polls);

/**
 * @brief Process multiple contiguous 128-bit blocks with hardware chaining (`CTRL.CHAIN_EN`).
 * @param[in] instance Peripheral register instance (`AES`).
 * @param[in] in Pointer to `4 * block_count` 32-bit input words.
 * @param[out] out Pointer to `4 * block_count` 32-bit output words (may alias @p in).
 * @param[in] block_count Number of 128-bit blocks (`>= 1`).
 * @param[in] timeout_polls Polling iteration budget per block stage; not milliseconds.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_aes_process_blocks(AES_TypeDef *instance, const uint32_t *in, uint32_t *out, uint32_t block_count,
                                      uint32_t timeout_polls);

/**
 * @brief Start a single 128-bit block asynchronously without polling for completion.
 * @param[in] instance Peripheral register instance (`AES`).
 * @param[in] in Four 32-bit input words in native register order.
 * @return NEON_OK if started, NEON_BUSY if engine is busy, or a status error code.
 * @details
 * Wait for `AES_IRQn` (IRQ 7) or poll neon_aes_is_done(), then read results with neon_aes_read_output().
 */
neon_status_t neon_aes_start_block_async(AES_TypeDef *instance, const uint32_t in[4]);

/**
 * @brief Read output words (`DOUT0..DOUT3`) after an asynchronous block completes.
 * @param[in] instance Peripheral register instance (`AES`).
 * @param[out] out Receives four 32-bit output words.
 * @return NEON_OK on success, NEON_BUSY if processing is not yet complete, or a status error code.
 */
neon_status_t neon_aes_read_output(AES_TypeDef *instance, uint32_t out[4]);

/**
 * @brief Query whether the AES engine is idle/ready (`STATUS.READY`).
 * @param[in] instance Peripheral register instance (`AES`).
 * @param[out] ready Receives 1 if ready, 0 if busy.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_aes_is_ready(AES_TypeDef *instance, uint32_t *ready);

/**
 * @brief Query whether the last AES operation completed (`STATUS.DONE_INT`).
 * @param[in] instance Peripheral register instance (`AES`).
 * @param[out] done Receives 1 if done, 0 otherwise.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_aes_is_done(AES_TypeDef *instance, uint32_t *done);

/**
 * @brief Enable `AES_IRQn` (IRQ 7, level-sensitive) in the NVIC (TRM §6.4.4).
 * @note Keep `AES_IRQn` disabled in the NVIC when polling `STATUS.DONE_INT`.
 * @param[in] instance Peripheral register instance (`AES`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_aes_enable_interrupt(AES_TypeDef *instance);

/**
 * @brief Disable `AES_IRQn` (IRQ 7) in the NVIC.
 * @param[in] instance Peripheral register instance (`AES`).
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_aes_disable_interrupt(AES_TypeDef *instance);

/**
 * @brief Read the AES IP revision register (`AES->VERSION`).
 * @param[in] instance Peripheral register instance (`AES`).
 * @param[out] version Receives the 32-bit hardware revision number.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_aes_get_version(AES_TypeDef *instance, uint32_t *version);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_AES_H__ */
