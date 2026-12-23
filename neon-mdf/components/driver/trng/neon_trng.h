/**
 * @file neon_trng.h
 * @brief Public declarations for TRNG.
 * @details
 * Hardware True Random Number Generator (TRNG) driver interface.
 * @note Blocking polling/configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral;
 * timeout_polls values are polling budgets, not milliseconds.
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

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Initialize TRNG (enables peripheral clock, resets block, and starts normal mode).
 * @param[in] instance Peripheral register instance.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_trng_init(RNG_TypeDef *instance);

/**
 * @brief Deinitialize TRNG and disable its peripheral clock.
 * @param[in] instance Peripheral register instance.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_trng_deinit(RNG_TypeDef *instance);

/**
 * @brief Read a 32-bit random word in normal mode.
 * @param[in] instance Peripheral register instance.
 * @param[out] p_value Receives the 32-bit random word.
 * @param[in] timeout_polls Polling iteration budget; this value is not milliseconds.
 * @return NEON_OK on success, NEON_ERROR if not enabled in normal mode, NEON_TIMEOUT, or NEON_INVALID_PARAM.
 */
neon_status_t neon_trng_get_random_number(RNG_TypeDef *instance, uint32_t *p_value, uint32_t timeout_polls);

/**
 * @brief Run the digital LFSR built-in self-test (BIST).
 * @param[in] instance Peripheral register instance.
 * @param[out] error_bits Optional pointer receiving raw LFSR BIST error bits (0 means pass).
 * @param[out] sample_out Optional pointer receiving the BIST output word from DAT.
 * @param[in] timeout_polls Polling iteration budget; this value is not milliseconds.
 * @return NEON_OK if BIST completed with zero error bits, NEON_ERROR on BIST failure,
 *         NEON_TIMEOUT on timeout, or NEON_INVALID_PARAM.
 */
neon_status_t neon_trng_run_bist(RNG_TypeDef *instance, uint32_t *error_bits, uint32_t *sample_out,
                                 uint32_t timeout_polls);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_TRNG_H__ */
