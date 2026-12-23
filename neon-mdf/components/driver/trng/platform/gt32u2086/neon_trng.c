/**
 * @file neon_trng.c
 * @brief GT32U2086 hardware TRNG driver implementation.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "trng/neon_trng.h"
#include "crm/neon_crm.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define RNG_REC_EN_Msk (1UL << 0)
#define RNG_REC_MODE_Msk (1UL << 1)
#define RNG_TREG_TWARM_Pos 0U
#define RNG_TREG_TWARM_Msk (0x3FFUL << RNG_TREG_TWARM_Pos)
#define RNG_VLD_RNUM_Msk (1UL << 0)
#define RNG_LFSRSTT_DONE_Msk (1UL << 0)
#define RNG_LFSRSTT_ERROR_Pos 1U
#define RNG_LFSRSTT_ERROR_Msk (0x1FUL << RNG_LFSRSTT_ERROR_Pos)
#define TRNG_BIST_LFSR0_LEN 0x3FU
#define TRNG_BIST_LFSR1_LEN 0x7FU
#define TRNG_BIST_LFSR2_LEN 0x1FFU
#define TRNG_BIST_LFSR3_LEN 0x3FFU
#define TRNG_BIST_LFSR4_LEN 0x0FFFU

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_trng_init */
neon_status_t neon_trng_init(RNG_TypeDef *instance) {
    if (instance != RNG) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_TRNG);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_TRNG);
    }
    if (status != NEON_OK) {
        return status;
    }

    instance->REC &= ~RNG_REC_EN_Msk;
    instance->TREG = (instance->TREG & ~RNG_TREG_TWARM_Msk) |
                     ((NEON_TRNG_WARMUP_DEFAULT << RNG_TREG_TWARM_Pos) & RNG_TREG_TWARM_Msk);
    instance->REC = RNG_REC_EN_Msk;
    return NEON_OK;
}

/** @copydoc neon_trng_deinit */
neon_status_t neon_trng_deinit(RNG_TypeDef *instance) {
    if (instance != RNG) {
        return NEON_INVALID_PARAM;
    }
    instance->REC = 0U;
    instance->TREG = NEON_TRNG_WARMUP_DEFAULT;
    neon_status_t status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_TRNG);
    neon_status_t clock_status = neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_TRNG);
    return (status != NEON_OK) ? status : clock_status;
}

/** @copydoc neon_trng_get_random_number */
neon_status_t neon_trng_get_random_number(RNG_TypeDef *instance, uint32_t *p_value, uint32_t timeout_polls) {
    if (instance != RNG || p_value == NULL) {
        return NEON_INVALID_PARAM;
    }
    if ((instance->REC & (RNG_REC_EN_Msk | RNG_REC_MODE_Msk)) != RNG_REC_EN_Msk) {
        return NEON_ERROR;
    }

    uint32_t remaining = timeout_polls;
    while ((instance->VLD & RNG_VLD_RNUM_Msk) == 0U) {
        if (remaining-- == 0U) {
            return NEON_TIMEOUT;
        }
    }

    *p_value = instance->DAT;
    return NEON_OK;
}

/** @copydoc neon_trng_run_bist */
neon_status_t neon_trng_run_bist(RNG_TypeDef *instance, uint32_t *error_bits, uint32_t *sample_out,
                                 uint32_t timeout_polls) {
    if (instance != RNG) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_TRNG);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_TRNG);
    }
    if (status != NEON_OK) {
        return status;
    }

    instance->REC = 0U;
    instance->LFSR0 = TRNG_BIST_LFSR0_LEN;
    instance->LFSR1 = TRNG_BIST_LFSR1_LEN;
    instance->LFSR2 = TRNG_BIST_LFSR2_LEN;
    instance->LFSR3 = TRNG_BIST_LFSR3_LEN;
    instance->LFSR4 = TRNG_BIST_LFSR4_LEN;
    instance->REC = RNG_REC_MODE_Msk | RNG_REC_EN_Msk;

    uint32_t remaining = timeout_polls;
    uint32_t stt = 0U;
    for (;;) {
        stt = instance->LFSRSTT;
        if ((stt & RNG_LFSRSTT_DONE_Msk) != 0U) {
            break;
        }
        if (remaining-- == 0U) {
            instance->REC = 0U;
            return NEON_TIMEOUT;
        }
    }

    uint32_t err = (stt & RNG_LFSRSTT_ERROR_Msk) >> RNG_LFSRSTT_ERROR_Pos;
    if (error_bits != NULL) {
        *error_bits = err;
    }
    if (sample_out != NULL) {
        *sample_out = instance->DAT;
    }
    instance->REC = 0U;
    return (err == 0U) ? NEON_OK : NEON_ERROR;
}
