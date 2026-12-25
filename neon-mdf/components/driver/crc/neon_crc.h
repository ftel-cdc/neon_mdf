/**
 * @file neon_crc.h
 * @brief Public declarations for the GT32U2086 hardware CRC-8 driver.
 * @details
 * **Hardware Algorithm Parameters (TRM Table 15-3, p. 446):**
 * The GT32U2086 CRC accelerator strictly implements **CRC-8** with fixed parameters:
 * - Width: 8 bits
 * - Polynomial: programmable 8-bit `GEN_POLY.VALUE` (without the `x^8` term)
 * - Initial value (`Init`): fixed `0x00`
 * - Input order: 32-bit words, MSB first (bit 31 first); `RefIn = false`
 * - Output: `RESULT.VALUE`; `RefOut = false`, `XorOut = 0x00`
 * - Hardware single-pass block length: `1..255` 32-bit words (`CTRL.DATA_LENGTH`)
 *
 * Only standards matching `Init=0x00, RefIn=false, RefOut=false, XorOut=0x00` (such as
 * `CRC-8/SMBUS`, polynomial `0x07`) match hardware output directly. Standards requiring
 * reflection or non-zero Init/XorOut (such as CRC-8/MAXIM or CRC-8/SAE-J1850) cannot be
 * computed directly by this peripheral without software adaptation.
 *
 * @note Blocking polling operations are intended for task context.
 * Serialize access with other users of the same peripheral;
 * `timeout_polls` values are polling budgets, not milliseconds.
 */

#ifndef __NEON_CRC_H__
#define __NEON_CRC_H__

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
/** @brief CRC-8/SMBUS polynomial (`x^8 + x^2 + x + 1`; Init=0x00, RefIn=false, RefOut=false, XorOut=0x00). */
#define NEON_CRC_POLY_SMBUS 0x07U

/** @brief Maximum single-pass 32-bit word count (`CTRL.DATA_LENGTH [15:8]`). */
#define NEON_CRC_DATA_LENGTH_MAX 255U

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef struct {
    neon_field16_t major;
    neon_field16_t minor;
    uint32_t raw_value;
} neon_crc_version_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Initialize the CRC block (enables CRM clock, pulses reset, clears pending flags).
 * @param[in] instance Peripheral register instance (`CRC`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_crc_init(CRC_TypeDef *instance);

/**
 * @brief Deinitialize the CRC block (masks `CRC_IRQn`, pulses reset, disables CRM clock).
 * @param[in] instance Peripheral register instance (`CRC`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_crc_deinit(CRC_TypeDef *instance);

/**
 * @brief Calculate CRC-8 over a single hardware block of `1..255` 32-bit words.
 * @param[in] instance Peripheral register instance (`CRC`).
 * @param[in] polynomial 8-bit generator polynomial (`0x00..0xFF`, e.g. `NEON_CRC_POLY_SMBUS`).
 * @param[in] p_data Input array of 32-bit words (processed MSB first).
 * @param[in] length Number of 32-bit words (`1..NEON_CRC_DATA_LENGTH_MAX`).
 * @param[out] p_result Receives the 8-bit CRC result in bits `[7:0]`.
 * @param[in] timeout_polls Per-stage polling iteration budget (FIFO wait and DONE wait); not milliseconds.
 * @return NEON_OK on success, NEON_BUSY if already active, NEON_TIMEOUT on expiry (resets CRC FIFO),
 *         or a status error code.
 */
neon_status_t neon_crc_calculate(CRC_TypeDef *instance, uint32_t polynomial, const uint32_t *p_data, uint32_t length,
                                 uint32_t *p_result, uint32_t timeout_polls);

/**
 * @brief Calculate CRC-8 over an arbitrary-length array of 32-bit words (including `> 255` words).
 * @param[in] instance Peripheral register instance (`CRC`).
 * @param[in] polynomial 8-bit generator polynomial (`0x00..0xFF`).
 * @param[in] p_data Input array of 32-bit words (`length >= 1`).
 * @param[in] length Total number of 32-bit words (`>= 1`; chained automatically in 255-word chunks).
 * @param[out] p_result Receives the 8-bit CRC result in bits `[7:0]`.
 * @param[in] timeout_polls Per-stage polling iteration budget; not milliseconds.
 * @return NEON_OK on success, or a status error code.
 * @details
 * Exploits GF(2) linearity of MSB-first CRC-8 (`Init=0, RefIn=false, RefOut=false, XorOut=0`):
 * each subsequent chunk XORs the prior chunk's 8-bit remainder into bits `[31:24]` of its first
 * input word, producing the exact bit-identical CRC-8 of the entire contiguous word stream without
 * modifying @p p_data.
 */
neon_status_t neon_crc_calculate_chained(CRC_TypeDef *instance, uint32_t polynomial, const uint32_t *p_data,
                                         uint32_t length, uint32_t *p_result, uint32_t timeout_polls);

/**
 * @brief Read the CRC IP revision register (`CRC->VERSION`).
 * @param[in] instance Peripheral register instance (`CRC`).
 * @param[out] version Receives major/minor revision fields.
 * @return NEON_OK on success, NEON_ERROR if clock is gated, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crc_get_version(CRC_TypeDef *instance, neon_crc_version_t *version);

/**
 * @brief Enable CRC completion interrupt (`INT_EN.CRC_DONE = 1` and `CRC_IRQn` IRQ 12 in NVIC).
 * @param[in] instance Peripheral register instance (`CRC`).
 * @return NEON_OK on success, NEON_ERROR if clock is gated, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crc_enable_interrupt(CRC_TypeDef *instance);

/**
 * @brief Disable CRC completion interrupt (`INT_EN.CRC_DONE = 0` and `CRC_IRQn` in NVIC).
 * @param[in] instance Peripheral register instance (`CRC`).
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crc_disable_interrupt(CRC_TypeDef *instance);

/**
 * @brief Query raw (`INT_RAW`) and masked (`INT_STA`) CRC completion interrupt flags.
 * @param[in] instance Peripheral register instance (`CRC`).
 * @param[out] raw_pending Optional pointer receiving `INT_RAW.CRC_DONE` (0 or 1).
 * @param[out] masked_pending Optional pointer receiving `INT_STA.CRC_DONE` (0 or 1).
 * @return NEON_OK on success, NEON_ERROR if clock is gated, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crc_get_interrupt_status(CRC_TypeDef *instance, uint32_t *raw_pending, uint32_t *masked_pending);

/**
 * @brief Clear the CRC completion interrupt flag (`INT_RAW.CRC_DONE` W1C).
 * @param[in] instance Peripheral register instance (`CRC`).
 * @return NEON_OK on success, NEON_ERROR if clock is gated, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crc_clear_interrupt(CRC_TypeDef *instance);

/**
 * @brief Inject or release the CRC completion interrupt via `INT_INJ` for ISR self-test (TRM §15.4.4).
 * @param[in] instance Peripheral register instance (`CRC`).
 * @param[in] enable 1 to inject `CRC_DONE` interrupt, 0 to clear injection.
 * @return NEON_OK on success, NEON_ERROR if clock is gated, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crc_inject_interrupt(CRC_TypeDef *instance, uint32_t enable);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_CRC_H__ */
