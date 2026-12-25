/**
 * @file neon_aes.c
 * @brief GT32U2086 AES-128 block cipher driver implementation.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "aes/neon_aes.h"
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define AES_DONE_READY_MASK (AES_STATUS_READY_Msk | AES_STATUS_DONE_INT_Msk)

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
/* Hardware start bits are self-clearing, so direction, mode, and chain state live in SRAM. */
static uint32_t gt32u2086_aes_start_command = AES_CTRL_CIPHER_EN_Msk;
static uint32_t gt32u2086_aes_mode = NEON_AES_MODE_ECB;
static uint32_t gt32u2086_aes_chain_active;
static uint32_t gt32u2086_aes_initialized;

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static uint32_t aes_is_clock_ready(void);
static neon_status_t aes_validate_ready_state(const AES_TypeDef *instance);
static void aes_zeroize_registers(AES_TypeDef *instance);
static void aes_trigger_block(AES_TypeDef *instance, const uint32_t in[4]);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/
/** @copydoc neon_aes_get_default_config */
void neon_aes_get_default_config(neon_aes_config_t *config) {
    if (config == NULL) {
        return;
    }
    config->mode = NEON_AES_MODE_ECB;
    config->direction = NEON_AES_DIRECTION_ENCRYPT;
    config->cfb_segment_size = NEON_AES_CFB_SEGMENT_128;
}

/** @copydoc neon_aes_init */
neon_status_t neon_aes_init(AES_TypeDef *instance, const neon_aes_config_t *init) {
    if (instance != AES || init == NULL || init->mode > NEON_AES_MODE_CTR ||
        (init->direction != NEON_AES_DIRECTION_ENCRYPT && init->direction != NEON_AES_DIRECTION_DECRYPT) ||
        (init->mode == NEON_AES_MODE_CFB && init->cfb_segment_size > NEON_AES_CFB_SEGMENT_128)) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_AES);
    if (status != NEON_OK) {
        return status;
    }
    if (gt32u2086_aes_initialized == 0U || aes_is_clock_ready() == 0U) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_AES);
        if (status != NEON_OK) {
            return status;
        }
    }
    if ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
        return NEON_BUSY;
    }

    instance->CTRL = (init->mode << AES_CTRL_MODE_Pos) & AES_CTRL_MODE_Msk;
    if (init->mode == NEON_AES_MODE_CFB) {
        instance->CTR0 = (uint32_t)init->cfb_segment_size;
    }
    gt32u2086_aes_mode = init->mode;
    gt32u2086_aes_start_command =
        (init->direction == NEON_AES_DIRECTION_DECRYPT) ? AES_CTRL_DECIPHER_EN_Msk : AES_CTRL_CIPHER_EN_Msk;
    gt32u2086_aes_chain_active = 0U;
    gt32u2086_aes_initialized = 1U;
    return NEON_OK;
}

/** @copydoc neon_aes_deinit */
neon_status_t neon_aes_deinit(AES_TypeDef *instance) {
    if (instance != AES) {
        return NEON_INVALID_PARAM;
    }

    NVIC_DisableIRQ(AES_IRQn);

    /* Ensure the block is clocked and idle before unconditionally scrubbing sensitive registers. */
    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_AES);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_release_reset(NEON_CRM_PERIPHERAL_AES);
    }
    if (status == NEON_OK) {
        if ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
            /* Abort any stuck/in-flight operation so register writes succeed. */
            (void)neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_AES);
        }
        aes_zeroize_registers(instance);
    }

    gt32u2086_aes_start_command = AES_CTRL_CIPHER_EN_Msk;
    gt32u2086_aes_mode = NEON_AES_MODE_ECB;
    gt32u2086_aes_chain_active = 0U;
    gt32u2086_aes_initialized = 0U;

    neon_status_t reset_status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_AES);
    neon_status_t clock_status = neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_AES);
    if (status != NEON_OK) {
        return status;
    }
    return (reset_status != NEON_OK) ? reset_status : clock_status;
}

/** @copydoc neon_aes_set_key128 */
neon_status_t neon_aes_set_key128(AES_TypeDef *instance, const uint32_t key[4]) {
    if (key == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = aes_validate_ready_state(instance);
    if (status != NEON_OK) {
        return status;
    }
    if ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
        return NEON_BUSY;
    }
    instance->KEY0 = key[0];
    instance->KEY1 = key[1];
    instance->KEY2 = key[2];
    instance->KEY3 = key[3];
    gt32u2086_aes_chain_active = 0U;
    return NEON_OK;
}

/** @copydoc neon_aes_set_iv */
neon_status_t neon_aes_set_iv(AES_TypeDef *instance, const uint32_t iv[4]) {
    if (iv == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = aes_validate_ready_state(instance);
    if (status != NEON_OK) {
        return status;
    }
    if ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
        return NEON_BUSY;
    }
    if (gt32u2086_aes_mode == NEON_AES_MODE_CTR) {
        /* CTR mode uses CTR0..CTR3; do not touch IV0..IV3. */
        instance->CTR0 = iv[0];
        instance->CTR1 = iv[1];
        instance->CTR2 = iv[2];
        instance->CTR3 = iv[3];
    } else {
        /* CBC/CFB/OFB use IV0..IV3; preserve CTR0[3:0] CFB segment size. */
        instance->IV0 = iv[0];
        instance->IV1 = iv[1];
        instance->IV2 = iv[2];
        instance->IV3 = iv[3];
    }
    gt32u2086_aes_chain_active = 0U;
    return NEON_OK;
}

/** @copydoc neon_aes_set_counter */
neon_status_t neon_aes_set_counter(AES_TypeDef *instance, const uint32_t counter[4]) {
    if (counter == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = aes_validate_ready_state(instance);
    if (status != NEON_OK) {
        return status;
    }
    if ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
        return NEON_BUSY;
    }
    instance->CTR0 = counter[0];
    instance->CTR1 = counter[1];
    instance->CTR2 = counter[2];
    instance->CTR3 = counter[3];
    gt32u2086_aes_chain_active = 0U;
    return NEON_OK;
}

/** @copydoc neon_aes_set_cfb_segment_size */
neon_status_t neon_aes_set_cfb_segment_size(AES_TypeDef *instance, neon_aes_cfb_segment_t segment_size) {
    if (segment_size > NEON_AES_CFB_SEGMENT_128) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = aes_validate_ready_state(instance);
    if (status != NEON_OK) {
        return status;
    }
    if ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
        return NEON_BUSY;
    }
    instance->CTR0 = (uint32_t)segment_size;
    gt32u2086_aes_chain_active = 0U;
    return NEON_OK;
}

/** @copydoc neon_aes_reset_chain */
neon_status_t neon_aes_reset_chain(AES_TypeDef *instance) {
    neon_status_t status = aes_validate_ready_state(instance);
    if (status != NEON_OK) {
        return status;
    }
    gt32u2086_aes_chain_active = 0U;
    return NEON_OK;
}

/** @copydoc neon_aes_process_block */
neon_status_t neon_aes_process_block(AES_TypeDef *instance, const uint32_t in[4], uint32_t out[4],
                                     uint32_t timeout_polls) {
    if (in == NULL || out == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = aes_validate_ready_state(instance);
    if (status != NEON_OK) {
        return status;
    }

    uint32_t wait_ready = timeout_polls;
    while ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
        if (wait_ready-- == 0U) {
            return NEON_TIMEOUT;
        }
    }

    aes_trigger_block(instance, in);

    uint32_t wait_done = timeout_polls;
    while ((instance->STATUS & AES_DONE_READY_MASK) != AES_DONE_READY_MASK) {
        if (wait_done-- == 0U) {
            return NEON_TIMEOUT;
        }
    }

    out[0] = instance->DOUT0;
    out[1] = instance->DOUT1;
    out[2] = instance->DOUT2;
    out[3] = instance->DOUT3;
    if (gt32u2086_aes_mode != NEON_AES_MODE_ECB) {
        gt32u2086_aes_chain_active = 1U;
    }
    return NEON_OK;
}

/** @copydoc neon_aes_process_blocks */
neon_status_t neon_aes_process_blocks(AES_TypeDef *instance, const uint32_t *in, uint32_t *out, uint32_t block_count,
                                      uint32_t timeout_polls) {
    if (in == NULL || out == NULL || block_count == 0U) {
        return NEON_INVALID_PARAM;
    }
    for (uint32_t block = 0U; block < block_count; ++block) {
        const uint32_t *in_block = &in[block * 4U];
        uint32_t *out_block = &out[block * 4U];
        neon_status_t status = neon_aes_process_block(instance, in_block, out_block, timeout_polls);
        if (status != NEON_OK) {
            return status;
        }
    }
    return NEON_OK;
}

/** @copydoc neon_aes_start_block_async */
neon_status_t neon_aes_start_block_async(AES_TypeDef *instance, const uint32_t in[4]) {
    if (in == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = aes_validate_ready_state(instance);
    if (status != NEON_OK) {
        return status;
    }
    if ((instance->STATUS & AES_STATUS_READY_Msk) == 0U) {
        return NEON_BUSY;
    }
    aes_trigger_block(instance, in);
    if (gt32u2086_aes_mode != NEON_AES_MODE_ECB) {
        gt32u2086_aes_chain_active = 1U;
    }
    return NEON_OK;
}

/** @copydoc neon_aes_read_output */
neon_status_t neon_aes_read_output(AES_TypeDef *instance, uint32_t out[4]) {
    if (out == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = aes_validate_ready_state(instance);
    if (status != NEON_OK) {
        return status;
    }
    if ((instance->STATUS & AES_DONE_READY_MASK) != AES_DONE_READY_MASK) {
        return NEON_BUSY;
    }
    out[0] = instance->DOUT0;
    out[1] = instance->DOUT1;
    out[2] = instance->DOUT2;
    out[3] = instance->DOUT3;
    return NEON_OK;
}

/** @copydoc neon_aes_is_ready */
neon_status_t neon_aes_is_ready(AES_TypeDef *instance, uint32_t *ready) {
    if (ready == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = aes_validate_ready_state(instance);
    if (status != NEON_OK) {
        return status;
    }
    *ready = ((instance->STATUS & AES_STATUS_READY_Msk) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_aes_is_done */
neon_status_t neon_aes_is_done(AES_TypeDef *instance, uint32_t *done) {
    if (done == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = aes_validate_ready_state(instance);
    if (status != NEON_OK) {
        return status;
    }
    *done = ((instance->STATUS & AES_STATUS_DONE_INT_Msk) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_aes_enable_interrupt */
neon_status_t neon_aes_enable_interrupt(AES_TypeDef *instance) {
    neon_status_t status = aes_validate_ready_state(instance);
    if (status != NEON_OK) {
        return status;
    }
    NVIC_EnableIRQ(AES_IRQn);
    return NEON_OK;
}

/** @copydoc neon_aes_disable_interrupt */
neon_status_t neon_aes_disable_interrupt(AES_TypeDef *instance) {
    if (instance != AES) {
        return NEON_INVALID_PARAM;
    }
    NVIC_DisableIRQ(AES_IRQn);
    return NEON_OK;
}

/** @copydoc neon_aes_get_version */
neon_status_t neon_aes_get_version(AES_TypeDef *instance, uint32_t *version) {
    if (instance != AES || version == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (aes_is_clock_ready() == 0U) {
        return NEON_ERROR;
    }
    *version = instance->VERSION & AES_VERSION_VERSION_Msk;
    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/
static uint32_t aes_is_clock_ready(void) {
    uint32_t clock_enabled = 0U;
    uint32_t reset_asserted = 1U;
    if (neon_crm_is_peripheral_clock_enabled(NEON_CRM_PERIPHERAL_AES, &clock_enabled) != NEON_OK ||
        clock_enabled == 0U) {
        return 0U;
    }
    if (neon_crm_is_peripheral_reset_asserted(NEON_CRM_PERIPHERAL_AES, &reset_asserted) != NEON_OK ||
        reset_asserted != 0U) {
        return 0U;
    }
    return 1U;
}

static neon_status_t aes_validate_ready_state(const AES_TypeDef *instance) {
    if (instance != AES) {
        return NEON_INVALID_PARAM;
    }
    if (gt32u2086_aes_initialized == 0U || aes_is_clock_ready() == 0U) {
        return NEON_ERROR;
    }
    return NEON_OK;
}

static void aes_zeroize_registers(AES_TypeDef *instance) {
    /* Separate statements avoid read-back on write-only DIN0..DIN3 registers. */
    instance->CTRL = 0U;
    instance->KEY0 = 0U;
    instance->KEY1 = 0U;
    instance->KEY2 = 0U;
    instance->KEY3 = 0U;
    instance->IV0 = 0U;
    instance->IV1 = 0U;
    instance->IV2 = 0U;
    instance->IV3 = 0U;
    instance->CTR0 = 0U;
    instance->CTR1 = 0U;
    instance->CTR2 = 0U;
    instance->CTR3 = 0U;
    instance->DIN0 = 0U;
    instance->DIN1 = 0U;
    instance->DIN2 = 0U;
    instance->DIN3 = 0U;
}

static void aes_trigger_block(AES_TypeDef *instance, const uint32_t in[4]) {
    uint32_t ctrl = ((gt32u2086_aes_mode << AES_CTRL_MODE_Pos) & AES_CTRL_MODE_Msk) | gt32u2086_aes_start_command;
    if (gt32u2086_aes_mode != NEON_AES_MODE_ECB && gt32u2086_aes_chain_active != 0U) {
        ctrl |= AES_CTRL_CHAIN_EN_Msk;
    }

    instance->DIN0 = in[0];
    instance->DIN1 = in[1];
    instance->DIN2 = in[2];
    instance->DIN3 = in[3];
    instance->CTRL = ctrl;
    /* Ensure CTRL start write reaches the AES engine before polling STATUS.READY. */
    neon_dsb();
}
