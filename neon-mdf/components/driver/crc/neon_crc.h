/**
 * @file neon_crc.h
 * @brief Public declarations for the hardware CRC-8 driver.
 * @note Blocking polling operations are intended for task context.
 * Serialize access with other users of the same peripheral;
 * timeout_polls values are polling budgets, not milliseconds.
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
#define NEON_CRC_POLY_SMBUS 0x07U     /* CRC-8/SMBUS (CRC-8/ITU) */
#define NEON_CRC_POLY_MAXIM 0x31U     /* CRC-8/MAXIM */
#define NEON_CRC_POLY_SAE_J1850 0x1DU /* CRC-8/SAE-J1850 */

#define NEON_CRC_DATA_LENGTH_MAX 255U /* Hardware CTRL.DATA_LENGTH [15:8] limit */

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Calculate CRC-8 over an array of 32-bit words.
 * @param[in] instance Peripheral register instance.
 * @param[in] polynomial 8-bit generator polynomial (0x00..0xFF).
 * @param[in] p_data Input 32-bit words.
 * @param[in] length Number of 32-bit words (1..NEON_CRC_DATA_LENGTH_MAX).
 * @param[out] p_result Receives the 8-bit CRC result in bits [7:0].
 * @param[in] timeout_polls Shared polling iteration budget; not milliseconds.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_crc_calculate(CRC_TypeDef *instance, uint32_t polynomial, const uint32_t *p_data, uint32_t length,
                                 uint32_t *p_result, uint32_t timeout_polls);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_CRC_H__ */
