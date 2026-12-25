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
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static uint32_t crc_is_clock_ready(void);
static neon_status_t crc_validate_runtime(const CRC_TypeDef *instance);
static neon_status_t crc_ensure_ready(void);
static neon_status_t crc_run_chunk(CRC_TypeDef *instance, uint32_t polynomial, const uint32_t *p_data, uint32_t length,
                                   uint32_t seed_crc, uint32_t *p_result, uint32_t timeout_polls);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/
/** @copydoc neon_crc_init */
neon_status_t neon_crc_init(CRC_TypeDef *instance) {
    if (instance != CRC) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_CRC);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_CRC);
    }
    if (status != NEON_OK) {
        return status;
    }

    instance->INT_EN = 0U;
    instance->INT_INJ = 0U;
    instance->INT_RAW = CRC_INT_RAW_CRC_DONE_Msk;
    return NEON_OK;
}

/** @copydoc neon_crc_deinit */
neon_status_t neon_crc_deinit(CRC_TypeDef *instance) {
    if (instance != CRC) {
        return NEON_INVALID_PARAM;
    }

    NVIC_DisableIRQ(CRC_IRQn);
    if (crc_is_clock_ready() != 0U) {
        instance->INT_EN = 0U;
        instance->INT_INJ = 0U;
        instance->CTRL = 0U;
    }

    neon_status_t status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_CRC);
    neon_status_t clock_status = neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_CRC);
    return (status != NEON_OK) ? status : clock_status;
}

/** @copydoc neon_crc_calculate */
neon_status_t neon_crc_calculate(CRC_TypeDef *instance, uint32_t polynomial, const uint32_t *p_data, uint32_t length,
                                 uint32_t *p_result, uint32_t timeout_polls) {
    if (instance != CRC || p_data == NULL || p_result == NULL || polynomial > CRC_GEN_POLY_VALUE_Msk ||
        length == 0U || length > NEON_CRC_DATA_LENGTH_MAX) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = crc_ensure_ready();
    if (status != NEON_OK) {
        return status;
    }
    return crc_run_chunk(instance, polynomial, p_data, length, 0U, p_result, timeout_polls);
}

/** @copydoc neon_crc_calculate_chained */
neon_status_t neon_crc_calculate_chained(CRC_TypeDef *instance, uint32_t polynomial, const uint32_t *p_data,
                                         uint32_t length, uint32_t *p_result, uint32_t timeout_polls) {
    if (instance != CRC || p_data == NULL || p_result == NULL || polynomial > CRC_GEN_POLY_VALUE_Msk ||
        length == 0U) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = crc_ensure_ready();
    if (status != NEON_OK) {
        return status;
    }

    uint32_t crc = 0U;
    uint32_t offset = 0U;
    while (offset < length) {
        uint32_t chunk = length - offset;
        if (chunk > NEON_CRC_DATA_LENGTH_MAX) {
            chunk = NEON_CRC_DATA_LENGTH_MAX;
        }
        status = crc_run_chunk(instance, polynomial, &p_data[offset], chunk, crc, &crc, timeout_polls);
        if (status != NEON_OK) {
            return status;
        }
        offset += chunk;
    }
    *p_result = crc;
    return NEON_OK;
}

/** @copydoc neon_crc_get_version */
neon_status_t neon_crc_get_version(CRC_TypeDef *instance, neon_crc_version_t *version) {
    if (version == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = crc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t raw = instance->VERSION;
    version->major = (neon_field16_t)((raw & CRC_VERSION_MAJOR_Msk) >> CRC_VERSION_MAJOR_Pos);
    version->minor = (neon_field16_t)((raw & CRC_VERSION_MINOR_Msk) >> CRC_VERSION_MINOR_Pos);
    version->raw_value = raw;
    return NEON_OK;
}

/** @copydoc neon_crc_enable_interrupt */
neon_status_t neon_crc_enable_interrupt(CRC_TypeDef *instance) {
    neon_status_t status = crc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    instance->INT_RAW = CRC_INT_RAW_CRC_DONE_Msk;
    instance->INT_EN = CRC_INT_EN_CRC_DONE_Msk;
    NVIC_EnableIRQ(CRC_IRQn);
    return NEON_OK;
}

/** @copydoc neon_crc_disable_interrupt */
neon_status_t neon_crc_disable_interrupt(CRC_TypeDef *instance) {
    if (instance != CRC) {
        return NEON_INVALID_PARAM;
    }
    NVIC_DisableIRQ(CRC_IRQn);
    if (crc_is_clock_ready() != 0U) {
        instance->INT_EN = 0U;
    }
    return NEON_OK;
}

/** @copydoc neon_crc_get_interrupt_status */
neon_status_t neon_crc_get_interrupt_status(CRC_TypeDef *instance, uint32_t *raw_pending, uint32_t *masked_pending) {
    if (raw_pending == NULL && masked_pending == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = crc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    if (raw_pending != NULL) {
        *raw_pending = ((instance->INT_RAW & CRC_INT_RAW_CRC_DONE_Msk) != 0U) ? 1U : 0U;
    }
    if (masked_pending != NULL) {
        *masked_pending = ((instance->INT_STA & CRC_INT_STA_CRC_DONE_Msk) != 0U) ? 1U : 0U;
    }
    return NEON_OK;
}

/** @copydoc neon_crc_clear_interrupt */
neon_status_t neon_crc_clear_interrupt(CRC_TypeDef *instance) {
    neon_status_t status = crc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    instance->INT_RAW = CRC_INT_RAW_CRC_DONE_Msk;
    return NEON_OK;
}

/** @copydoc neon_crc_inject_interrupt */
neon_status_t neon_crc_inject_interrupt(CRC_TypeDef *instance, uint32_t enable) {
    if (enable > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = crc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    instance->INT_INJ = (enable != 0U) ? CRC_INT_INJ_CRC_DONE_Msk : 0U;
    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/
static uint32_t crc_is_clock_ready(void) {
    uint32_t clock_enabled = 0U;
    uint32_t reset_asserted = 1U;
    if (neon_crm_is_peripheral_clock_enabled(NEON_CRM_PERIPHERAL_CRC, &clock_enabled) != NEON_OK ||
        clock_enabled == 0U) {
        return 0U;
    }
    if (neon_crm_is_peripheral_reset_asserted(NEON_CRM_PERIPHERAL_CRC, &reset_asserted) != NEON_OK ||
        reset_asserted != 0U) {
        return 0U;
    }
    return 1U;
}

static neon_status_t crc_validate_runtime(const CRC_TypeDef *instance) {
    if (instance != CRC) {
        return NEON_INVALID_PARAM;
    }
    if (crc_is_clock_ready() == 0U) {
        return NEON_ERROR;
    }
    return NEON_OK;
}

static neon_status_t crc_ensure_ready(void) {
    if (crc_is_clock_ready() != 0U) {
        return NEON_OK;
    }
    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_CRC);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_release_reset(NEON_CRM_PERIPHERAL_CRC);
    }
    return status;
}

static neon_status_t crc_run_chunk(CRC_TypeDef *instance, uint32_t polynomial, const uint32_t *p_data, uint32_t length,
                                   uint32_t seed_crc, uint32_t *p_result, uint32_t timeout_polls) {
    if ((instance->CTRL & CRC_CTRL_EN_Msk) != 0U) {
        return NEON_BUSY;
    }

    instance->INT_RAW = CRC_INT_RAW_CRC_DONE_Msk;
    instance->GEN_POLY = polynomial & CRC_GEN_POLY_VALUE_Msk;
    instance->CTRL = ((length << CRC_CTRL_DATA_LENGTH_Pos) & CRC_CTRL_DATA_LENGTH_Msk) | CRC_CTRL_EN_Msk;

    for (uint32_t i = 0U; i < length; ++i) {
        uint32_t fifo_polls = timeout_polls;
        while ((instance->STATUS & CRC_STATUS_FIFO_FULL_Msk) != 0U) {
            if (fifo_polls-- == 0U) {
                /* Pulse CRM reset to flush partial FIFO words before returning. */
                (void)neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_CRC);
                return NEON_TIMEOUT;
            }
        }
        /* GF(2) chaining: XOR previous 8-bit remainder into MSB byte [31:24] of first word. */
        uint32_t word = p_data[i];
        if (i == 0U && seed_crc != 0U) {
            word ^= (seed_crc & CRC_RESULT_VALUE_Msk) << 24U;
        }
        instance->DATAIN = word;
    }

    uint32_t done_polls = timeout_polls;
    while ((instance->STATUS & CRC_STATUS_CRC_DONE_Msk) == 0U) {
        if (done_polls-- == 0U) {
            (void)neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_CRC);
            return NEON_TIMEOUT;
        }
    }

    *p_result = instance->RESULT & CRC_RESULT_VALUE_Msk;
    instance->INT_RAW = CRC_INT_RAW_CRC_DONE_Msk;
    instance->CTRL = 0U;
    return NEON_OK;
}
