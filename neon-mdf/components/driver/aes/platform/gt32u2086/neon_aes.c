/**
 * @file neon_aes.c
 * @brief GT32U2086 AES-128 block cipher driver implementation.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "aes/neon_aes.h"
#include "crm/neon_crm.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define AES_CTRL_START_ENCRYPT_Msk (1UL << 0)
#define AES_CTRL_START_DECRYPT_Msk (1UL << 1)
#define AES_CTRL_CHAIN_Msk (1UL << 2)
#define AES_CTRL_MODE_Pos 3U
#define AES_CTRL_MODE_Msk (0x7UL << AES_CTRL_MODE_Pos)
#define AES_STATUS_READY_Msk (1UL << 0)
#define AES_STATUS_DONE_Msk (1UL << 1)
#define AES_NATIVE_MODE_CTR 4U
#define AES_CTRL_MODE_CHAIN_MASK (AES_CTRL_MODE_Msk | AES_CTRL_CHAIN_Msk)

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
/* Direction is software state because hardware start bits auto-clear. */
static uint32_t gt32u2086_aes_start_command = AES_CTRL_START_ENCRYPT_Msk;
static uint32_t gt32u2086_aes_initialized;

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_aes_init */
neon_status_t neon_aes_init(AES_TypeDef *instance, const neon_aes_config_t *init) {
    if (instance != AES || init == NULL || init->mode > NEON_AES_MODE_CTR ||
        (init->direction != NEON_AES_DIRECTION_ENCRYPT && init->direction != NEON_AES_DIRECTION_DECRYPT)) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_AES);
    if (status != NEON_OK) {
        return status;
    }
    if (gt32u2086_aes_initialized == 0U) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_AES);
        if (status != NEON_OK) {
            return status;
        }
    }
    if ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
        return NEON_BUSY;
    }

    /* Public mode constants are logical; native CTR mode encoding is 4. */
    uint32_t mode = (init->mode == NEON_AES_MODE_CTR) ? AES_NATIVE_MODE_CTR : init->mode;
    instance->CTRL = (mode << AES_CTRL_MODE_Pos) & AES_CTRL_MODE_Msk;
    gt32u2086_aes_start_command =
        (init->direction == NEON_AES_DIRECTION_DECRYPT) ? AES_CTRL_START_DECRYPT_Msk : AES_CTRL_START_ENCRYPT_Msk;
    gt32u2086_aes_initialized = 1U;
    return NEON_OK;
}

/** @copydoc neon_aes_deinit */
neon_status_t neon_aes_deinit(AES_TypeDef *instance) {
    if (instance != AES) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_aes_initialized == 0U) {
        return NEON_OK;
    }
    if ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
        return NEON_BUSY;
    }

    instance->CTRL = 0U;
    instance->KEY0 = instance->KEY1 = instance->KEY2 = instance->KEY3 = 0U;
    instance->IV0 = instance->IV1 = instance->IV2 = instance->IV3 = 0U;
    instance->CTR0 = instance->CTR1 = instance->CTR2 = instance->CTR3 = 0U;
    instance->DIN0 = instance->DIN1 = instance->DIN2 = instance->DIN3 = 0U;
    gt32u2086_aes_start_command = AES_CTRL_START_ENCRYPT_Msk;
    gt32u2086_aes_initialized = 0U;

    neon_status_t status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_AES);
    neon_status_t clock_status = neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_AES);
    return (status != NEON_OK) ? status : clock_status;
}

/** @copydoc neon_aes_set_key128 */
neon_status_t neon_aes_set_key128(AES_TypeDef *instance, const uint32_t key[4]) {
    if (instance != AES || key == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_aes_initialized == 0U) {
        return NEON_ERROR;
    }
    if ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
        return NEON_BUSY;
    }
    instance->KEY0 = key[0];
    instance->KEY1 = key[1];
    instance->KEY2 = key[2];
    instance->KEY3 = key[3];
    return NEON_OK;
}

/** @copydoc neon_aes_set_iv */
neon_status_t neon_aes_set_iv(AES_TypeDef *instance, const uint32_t iv[4]) {
    if (instance != AES || iv == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_aes_initialized == 0U) {
        return NEON_ERROR;
    }
    if ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
        return NEON_BUSY;
    }
    instance->IV0 = iv[0];
    instance->IV1 = iv[1];
    instance->IV2 = iv[2];
    instance->IV3 = iv[3];
    /* CTR uses its own initial-counter register bank on the native IP. */
    instance->CTR0 = iv[0];
    instance->CTR1 = iv[1];
    instance->CTR2 = iv[2];
    instance->CTR3 = iv[3];
    return NEON_OK;
}

/** @copydoc neon_aes_process_block */
neon_status_t neon_aes_process_block(AES_TypeDef *instance, const uint32_t in[4], uint32_t out[4],
                                     uint32_t timeout_polls) {
    if (instance != AES || in == NULL || out == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_aes_initialized == 0U) {
        return NEON_ERROR;
    }

    uint32_t remaining = timeout_polls;
    while ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
        if (remaining-- == 0U) {
            return NEON_TIMEOUT;
        }
    }

    instance->DIN0 = in[0];
    instance->DIN1 = in[1];
    instance->DIN2 = in[2];
    instance->DIN3 = in[3];
    instance->CTRL = (instance->CTRL & AES_CTRL_MODE_CHAIN_MASK) | gt32u2086_aes_start_command;

    while ((instance->STATUS & (AES_STATUS_READY_Msk | AES_STATUS_DONE_Msk)) !=
           (AES_STATUS_READY_Msk | AES_STATUS_DONE_Msk)) {
        if (remaining-- == 0U) {
            return NEON_TIMEOUT;
        }
    }

    out[0] = instance->DOUT0;
    out[1] = instance->DOUT1;
    out[2] = instance->DOUT2;
    out[3] = instance->DOUT3;
    return NEON_OK;
}
