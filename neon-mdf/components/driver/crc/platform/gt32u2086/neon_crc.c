/**
 * @file neon_crc.c
 * @brief GT32U2086 hardware CRC-8 driver implementation.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "crc/neon_crc.h"
#include "crm/neon_crm.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define CRC_CTRL_EN_Msk (1UL << 0)
#define CRC_CTRL_DATA_LENGTH_Pos 8U
#define CRC_CTRL_DATA_LENGTH_Msk (0xFFUL << CRC_CTRL_DATA_LENGTH_Pos)
#define CRC_GEN_POLY_VALUE_Msk 0xFFUL
#define CRC_STATUS_FIFO_FULL_Msk (1UL << 0)
#define CRC_STATUS_CRC_DONE_Msk (1UL << 4)
#define CRC_INT_RAW_CRC_DONE_Msk (1UL << 0)
#define CRC_RESULT_VALUE_Msk 0xFFUL

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_crc_calculate */
neon_status_t neon_crc_calculate(CRC_TypeDef *instance, uint32_t polynomial, const uint32_t *p_data, uint32_t length,
                                 uint32_t *p_result, uint32_t timeout_polls) {
    if (instance != CRC || p_data == NULL || p_result == NULL || polynomial > CRC_GEN_POLY_VALUE_Msk ||
        length == 0U || length > NEON_CRC_DATA_LENGTH_MAX) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_CRC);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_release_reset(NEON_CRM_PERIPHERAL_CRC);
    }
    if (status != NEON_OK) {
        return status;
    }

    instance->CTRL = 0U;
    instance->INT_RAW = CRC_INT_RAW_CRC_DONE_Msk;
    instance->GEN_POLY = polynomial & CRC_GEN_POLY_VALUE_Msk;
    instance->CTRL = ((length << CRC_CTRL_DATA_LENGTH_Pos) & CRC_CTRL_DATA_LENGTH_Msk) | CRC_CTRL_EN_Msk;

    for (uint32_t i = 0U; i < length; ++i) {
        while ((instance->STATUS & CRC_STATUS_FIFO_FULL_Msk) != 0U) {
            if (timeout_polls-- == 0U) {
                instance->CTRL = 0U;
                return NEON_TIMEOUT;
            }
        }
        instance->DATAIN = p_data[i];
    }

    while ((instance->STATUS & CRC_STATUS_CRC_DONE_Msk) == 0U) {
        if (timeout_polls-- == 0U) {
            instance->CTRL = 0U;
            return NEON_TIMEOUT;
        }
    }

    *p_result = instance->RESULT & CRC_RESULT_VALUE_Msk;
    instance->INT_RAW = CRC_INT_RAW_CRC_DONE_Msk;
    instance->CTRL = 0U;
    return NEON_OK;
}
