/**
 * @file neon_trng.h
 * @brief Public declarations for the GT32U2086 hardware TRNG driver.
 * @details
 * Supports normal entropy generation with configurable warm-up (`TREG.TWARM`), start/stop
 * control, multi-word and word-safe byte-buffer fill with software repetition-count health
 * checking, digital LFSR BIST with configurable `LFSR0..4` lengths, and `RNG_IRQn` (IRQ 11)
 * interrupt control (TRM Ch. 13).
 *
 * @note Blocking polling/configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral;
 * `timeout_polls` values are polling budgets, not milliseconds.
 */

#ifndef __NEON_TRNG_H__
#define __NEON_TRNG_H__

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
#define NEON_TRNG_WARMUP_DEFAULT 0x00AU /* Default warm-up period count (10 cycles) */
#define NEON_TRNG_WARMUP_MAX 0x3FFU     /* Maximum 10-bit TREG.TWARM field value */

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef struct {
    uint32_t warmup_cycles; /* TREG.TWARM [9:0], range 0..NEON_TRNG_WARMUP_MAX. */
} neon_trng_config_t;

typedef struct {
    uint32_t lfsr0_len; /* LFSR0 [5:0], 0..0x3F */
    uint32_t lfsr1_len; /* LFSR1 [6:0], 0..0x7F */
    uint32_t lfsr2_len; /* LFSR2 [8:0], 0..0x1FF */
    uint32_t lfsr3_len; /* LFSR3 [9:0], 0..0x3FF */
    uint32_t lfsr4_len; /* LFSR4 [31:0] */
} neon_trng_bist_config_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill a default TRNG configuration (`warmup_cycles = NEON_TRNG_WARMUP_DEFAULT`).
 * @param[out] config Destination configuration struct.
 */
void neon_trng_get_default_config(neon_trng_config_t *config);

/**
 * @brief Fill a default LFSR BIST configuration (TRM Table 13-5 defaults).
 * @param[out] config Destination BIST configuration struct.
 */
void neon_trng_get_default_bist_config(neon_trng_bist_config_t *config);

/**
 * @brief Initialize TRNG with default warm-up (enables clock, resets block, starts normal mode).
 * @param[in] instance Peripheral register instance (`RNG`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_trng_init(RNG_TypeDef *instance);

/**
 * @brief Initialize TRNG with custom warm-up timing (`TREG.TWARM`) and start normal mode.
 * @param[in] instance Peripheral register instance (`RNG`).
 * @param[in] config TRNG configuration.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_trng_init_with_config(RNG_TypeDef *instance, const neon_trng_config_t *config);

/**
 * @brief Deinitialize TRNG, mask `RNG_IRQn`, reset the block, and disable its peripheral clock.
 * @param[in] instance Peripheral register instance (`RNG`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_trng_deinit(RNG_TypeDef *instance);

/**
 * @brief Start the TRNG engine in normal random generation mode (`REC.MODE=0, REC.EN=1`).
 * @param[in] instance Peripheral register instance (`RNG`).
 * @return NEON_OK on success, NEON_ERROR if clock is gated, or NEON_INVALID_PARAM.
 */
neon_status_t neon_trng_start(RNG_TypeDef *instance);

/**
 * @brief Stop the TRNG engine (`REC.EN=0`).
 * @param[in] instance Peripheral register instance (`RNG`).
 * @return NEON_OK on success, NEON_ERROR if clock is gated, or NEON_INVALID_PARAM.
 */
neon_status_t neon_trng_stop(RNG_TypeDef *instance);

/**
 * @brief Query non-blocking random-data availability (`VLD.RNUM`).
 * @param[in] instance Peripheral register instance (`RNG`).
 * @param[out] valid Receives 1 if a 32-bit word is ready in `DAT`, 0 otherwise.
 * @return NEON_OK on success, NEON_ERROR if clock is gated, or NEON_INVALID_PARAM.
 */
neon_status_t neon_trng_is_data_valid(RNG_TypeDef *instance, uint32_t *valid);

/**
 * @brief Read one 32-bit random word in normal mode (clears `REC.EN=0` on timeout per TRM §13.4.3).
 * @param[in] instance Peripheral register instance (`RNG`).
 * @param[out] p_value Receives the 32-bit random word.
 * @param[in] timeout_polls Polling iteration budget; not milliseconds.
 * @return NEON_OK on success, NEON_ERROR if clock gated, stopped, or repetition health check failed,
 *         NEON_TIMEOUT on expiry, or NEON_INVALID_PARAM.
 */
neon_status_t neon_trng_get_random_number(RNG_TypeDef *instance, uint32_t *p_value, uint32_t timeout_polls);

/**
 * @brief Fill an array of 32-bit words from TRNG with software repetition-count health checking.
 * @param[in] instance Peripheral register instance (`RNG`).
 * @param[out] words Destination word array.
 * @param[in] word_count Number of 32-bit words (`>= 1`).
 * @param[in] timeout_polls Per-word polling iteration budget; not milliseconds.
 * @return NEON_OK on success, NEON_TIMEOUT on expiry, NEON_ERROR on health failure/not running,
 *         or NEON_INVALID_PARAM.
 */
neon_status_t neon_trng_fill_words(RNG_TypeDef *instance, uint32_t *words, uint32_t word_count,
                                   uint32_t timeout_polls);

/**
 * @brief Fill a byte buffer from TRNG using GT32U2086 word-only SRAM safe 32-bit writes.
 * @param[in] instance Peripheral register instance (`RNG`).
 * @param[out] buffer Destination byte buffer (any alignment, any length `>= 1`).
 * @param[in] length Number of bytes to fill (`>= 1`).
 * @param[in] timeout_polls Per-word polling iteration budget; not milliseconds.
 * @return NEON_OK on success, NEON_TIMEOUT on expiry, NEON_ERROR on health failure/not running,
 *         or NEON_INVALID_PARAM.
 */
neon_status_t neon_trng_fill_bytes(RNG_TypeDef *instance, uint8_t *buffer, uint32_t length, uint32_t timeout_polls);

/**
 * @brief Run the digital LFSR built-in self-test (BIST) with default lengths.
 * @param[in] instance Peripheral register instance (`RNG`).
 * @param[out] error_bits Optional pointer receiving raw LFSR BIST error bits (0 means pass).
 * @param[out] sample_out Optional pointer receiving the BIST output word from `DAT`.
 * @param[in] timeout_polls Polling iteration budget; not milliseconds.
 * @return NEON_OK if BIST passed, NEON_ERROR on BIST failure, NEON_TIMEOUT on expiry,
 *         or NEON_INVALID_PARAM.
 * @details
 * Leaves the engine stopped (`REC = 0`) on return; call neon_trng_init() or neon_trng_start()
 * to resume normal random generation.
 */
neon_status_t neon_trng_run_bist(RNG_TypeDef *instance, uint32_t *error_bits, uint32_t *sample_out,
                                 uint32_t timeout_polls);

/**
 * @brief Run the digital LFSR BIST with caller-specified `LFSR0..LFSR4` test lengths.
 * @param[in] instance Peripheral register instance (`RNG`).
 * @param[in] config LFSR length configuration.
 * @param[out] error_bits Optional pointer receiving raw LFSR BIST error bits (0 means pass).
 * @param[out] sample_out Optional pointer receiving the BIST output word from `DAT`.
 * @param[in] timeout_polls Polling iteration budget; not milliseconds.
 * @return NEON_OK if BIST passed, NEON_ERROR on BIST failure, NEON_TIMEOUT on expiry,
 *         or NEON_INVALID_PARAM.
 */
neon_status_t neon_trng_run_bist_with_config(RNG_TypeDef *instance, const neon_trng_bist_config_t *config,
                                             uint32_t *error_bits, uint32_t *sample_out, uint32_t timeout_polls);

/**
 * @brief Enable `RNG_IRQn` (IRQ 11) in the NVIC.
 * @param[in] instance Peripheral register instance (`RNG`).
 * @return NEON_OK on success, NEON_ERROR if clock is gated, or NEON_INVALID_PARAM.
 */
neon_status_t neon_trng_enable_interrupt(RNG_TypeDef *instance);

/**
 * @brief Disable `RNG_IRQn` (IRQ 11) in the NVIC.
 * @param[in] instance Peripheral register instance (`RNG`).
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_trng_disable_interrupt(RNG_TypeDef *instance);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_TRNG_H__ */
