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
#include <stdint.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define TRNG_BIST_LFSR0_LEN 0x3FU
#define TRNG_BIST_LFSR1_LEN 0x7FU
#define TRNG_BIST_LFSR2_LEN 0x1FFU
#define TRNG_BIST_LFSR3_LEN 0x3FFU
#define TRNG_BIST_LFSR4_LEN 0x0FFFU

/* Software repetition-count / stuck-output health check threshold (consecutive identical 32-bit words). */
#define TRNG_HEALTH_REPEAT_LIMIT 4U

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static uint32_t trng_health_has_prev;
static uint32_t trng_health_prev_word;
static uint32_t trng_health_repeat_count;

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static uint32_t trng_is_clock_ready(void);
static neon_status_t trng_validate_runtime(const RNG_TypeDef *instance);
static void trng_health_reset(void);
static uint32_t trng_health_check_word(uint32_t word);
static void trng_write_byte_word_safe(uint8_t *dst, uint32_t byte_val);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/
/** @copydoc neon_trng_get_default_config */
void neon_trng_get_default_config(neon_trng_config_t *config) {
    if (config == NULL) {
        return;
    }
    config->warmup_cycles = NEON_TRNG_WARMUP_DEFAULT;
}

/** @copydoc neon_trng_get_default_bist_config */
void neon_trng_get_default_bist_config(neon_trng_bist_config_t *config) {
    if (config == NULL) {
        return;
    }
    config->lfsr0_len = TRNG_BIST_LFSR0_LEN;
    config->lfsr1_len = TRNG_BIST_LFSR1_LEN;
    config->lfsr2_len = TRNG_BIST_LFSR2_LEN;
    config->lfsr3_len = TRNG_BIST_LFSR3_LEN;
    config->lfsr4_len = TRNG_BIST_LFSR4_LEN;
}

/** @copydoc neon_trng_init */
neon_status_t neon_trng_init(RNG_TypeDef *instance) {
    neon_trng_config_t config;
    neon_trng_get_default_config(&config);
    return neon_trng_init_with_config(instance, &config);
}

/** @copydoc neon_trng_init_with_config */
neon_status_t neon_trng_init_with_config(RNG_TypeDef *instance, const neon_trng_config_t *config) {
    if (instance != RNG || config == NULL || config->warmup_cycles > NEON_TRNG_WARMUP_MAX) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_TRNG);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_TRNG);
    }
    if (status != NEON_OK) {
        return status;
    }

    /* Reset already cleared REC; program warm-up count before enabling normal mode. */
    instance->TREG = (config->warmup_cycles << RNG_TREG_TWARM_Pos) & RNG_TREG_TWARM_Msk;
    instance->REC = RNG_REC_EN_Msk;
    trng_health_reset();
    return NEON_OK;
}

/** @copydoc neon_trng_deinit */
neon_status_t neon_trng_deinit(RNG_TypeDef *instance) {
    if (instance != RNG) {
        return NEON_INVALID_PARAM;
    }

    NVIC_DisableIRQ(RNG_IRQn);
    if (trng_is_clock_ready() != 0U) {
        instance->REC = 0U;
    }
    trng_health_reset();

    neon_status_t status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_TRNG);
    neon_status_t clock_status = neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_TRNG);
    return (status != NEON_OK) ? status : clock_status;
}

/** @copydoc neon_trng_start */
neon_status_t neon_trng_start(RNG_TypeDef *instance) {
    neon_status_t status = trng_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    instance->REC = RNG_REC_EN_Msk;
    trng_health_reset();
    return NEON_OK;
}

/** @copydoc neon_trng_stop */
neon_status_t neon_trng_stop(RNG_TypeDef *instance) {
    neon_status_t status = trng_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    instance->REC = 0U;
    return NEON_OK;
}

/** @copydoc neon_trng_is_data_valid */
neon_status_t neon_trng_is_data_valid(RNG_TypeDef *instance, uint32_t *valid) {
    if (valid == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = trng_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    *valid = ((instance->VLD & RNG_VLD_RNUM_Msk) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_trng_get_random_number */
neon_status_t neon_trng_get_random_number(RNG_TypeDef *instance, uint32_t *p_value, uint32_t timeout_polls) {
    if (p_value == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = trng_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    if ((instance->REC & (RNG_REC_EN_Msk | RNG_REC_MODE_Msk)) != RNG_REC_EN_Msk) {
        return NEON_ERROR;
    }

    uint32_t remaining = timeout_polls;
    while ((instance->VLD & RNG_VLD_RNUM_Msk) == 0U) {
        if (remaining-- == 0U) {
            /* TRM §13.4.3: always clear REC.EN on polling timeout. */
            instance->REC = 0U;
            return NEON_TIMEOUT;
        }
    }

    uint32_t word = instance->DAT;
    if (trng_health_check_word(word) == 0U) {
        instance->REC = 0U;
        return NEON_ERROR;
    }
    *p_value = word;
    return NEON_OK;
}

/** @copydoc neon_trng_fill_words */
neon_status_t neon_trng_fill_words(RNG_TypeDef *instance, uint32_t *words, uint32_t word_count,
                                   uint32_t timeout_polls) {
    if (words == NULL || word_count == 0U) {
        return NEON_INVALID_PARAM;
    }
    for (uint32_t i = 0U; i < word_count; ++i) {
        neon_status_t status = neon_trng_get_random_number(instance, &words[i], timeout_polls);
        if (status != NEON_OK) {
            return status;
        }
    }
    return NEON_OK;
}

/** @copydoc neon_trng_fill_bytes */
neon_status_t neon_trng_fill_bytes(RNG_TypeDef *instance, uint8_t *buffer, uint32_t length, uint32_t timeout_polls) {
    if (buffer == NULL || length == 0U) {
        return NEON_INVALID_PARAM;
    }

    uint32_t offset = 0U;
    while (offset < length) {
        uint32_t word = 0U;
        neon_status_t status = neon_trng_get_random_number(instance, &word, timeout_polls);
        if (status != NEON_OK) {
            return status;
        }
        uint32_t chunk = length - offset;
        if (chunk > 4U) {
            chunk = 4U;
        }
        for (uint32_t b = 0U; b < chunk; ++b) {
            trng_write_byte_word_safe(&buffer[offset + b], (word >> (b * 8U)) & 0xFFU);
        }
        offset += chunk;
    }
    return NEON_OK;
}

/** @copydoc neon_trng_run_bist */
neon_status_t neon_trng_run_bist(RNG_TypeDef *instance, uint32_t *error_bits, uint32_t *sample_out,
                                 uint32_t timeout_polls) {
    neon_trng_bist_config_t config;
    neon_trng_get_default_bist_config(&config);
    return neon_trng_run_bist_with_config(instance, &config, error_bits, sample_out, timeout_polls);
}

/** @copydoc neon_trng_run_bist_with_config */
neon_status_t neon_trng_run_bist_with_config(RNG_TypeDef *instance, const neon_trng_bist_config_t *config,
                                             uint32_t *error_bits, uint32_t *sample_out, uint32_t timeout_polls) {
    if (instance != RNG || config == NULL || config->lfsr0_len > RNG_LFSR0_LEN_Msk ||
        config->lfsr1_len > RNG_LFSR1_LEN_Msk || config->lfsr2_len > RNG_LFSR2_LEN_Msk ||
        config->lfsr3_len > RNG_LFSR3_LEN_Msk) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_TRNG);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_TRNG);
    }
    if (status != NEON_OK) {
        return status;
    }

    trng_health_reset();
    instance->LFSR0 = config->lfsr0_len;
    instance->LFSR1 = config->lfsr1_len;
    instance->LFSR2 = config->lfsr2_len;
    instance->LFSR3 = config->lfsr3_len;
    instance->LFSR4 = config->lfsr4_len;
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

/** @copydoc neon_trng_enable_interrupt */
neon_status_t neon_trng_enable_interrupt(RNG_TypeDef *instance) {
    neon_status_t status = trng_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    NVIC_EnableIRQ(RNG_IRQn);
    return NEON_OK;
}

/** @copydoc neon_trng_disable_interrupt */
neon_status_t neon_trng_disable_interrupt(RNG_TypeDef *instance) {
    if (instance != RNG) {
        return NEON_INVALID_PARAM;
    }
    NVIC_DisableIRQ(RNG_IRQn);
    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/
static uint32_t trng_is_clock_ready(void) {
    uint32_t clock_enabled = 0U;
    uint32_t reset_asserted = 1U;
    if (neon_crm_is_peripheral_clock_enabled(NEON_CRM_PERIPHERAL_TRNG, &clock_enabled) != NEON_OK ||
        clock_enabled == 0U) {
        return 0U;
    }
    if (neon_crm_is_peripheral_reset_asserted(NEON_CRM_PERIPHERAL_TRNG, &reset_asserted) != NEON_OK ||
        reset_asserted != 0U) {
        return 0U;
    }
    return 1U;
}

static neon_status_t trng_validate_runtime(const RNG_TypeDef *instance) {
    if (instance != RNG) {
        return NEON_INVALID_PARAM;
    }
    if (trng_is_clock_ready() == 0U) {
        return NEON_ERROR;
    }
    return NEON_OK;
}

static void trng_health_reset(void) {
    trng_health_has_prev = 0U;
    trng_health_prev_word = 0U;
    trng_health_repeat_count = 0U;
}

static uint32_t trng_health_check_word(uint32_t word) {
    if (trng_health_has_prev != 0U && word == trng_health_prev_word) {
        trng_health_repeat_count += 1U;
        if (trng_health_repeat_count >= TRNG_HEALTH_REPEAT_LIMIT) {
            return 0U;
        }
    } else {
        trng_health_has_prev = 1U;
        trng_health_prev_word = word;
        trng_health_repeat_count = 1U;
    }
    return 1U;
}

static void trng_write_byte_word_safe(uint8_t *dst, uint32_t byte_val) {
    /* GT32U2086 word-only SRAM forbids STRB; use volatile 32-bit aligned read-modify-write. */
    uintptr_t addr = (uintptr_t)dst;
    uint32_t shift = (uint32_t)(addr & 3U) * 8U;
    volatile uint32_t *word_ptr = (volatile uint32_t *)(addr & ~(uintptr_t)3U);
    uint32_t cur = *word_ptr;
    *word_ptr = (cur & ~(0xFFUL << shift)) | ((byte_val & 0xFFUL) << shift);
}
