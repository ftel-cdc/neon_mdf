/**
 * @file neon_adc.c
 * @brief GT32U2086 12-bit ADC driver implementation.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "adc/neon_adc.h"
#include "crm/neon_crm.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define ADC_FALLBACK_CLOCK_HZ 20000000UL
#define ADC_MIN_SAMPCLK_LOW 12U
#define ADC_MIN_SAMPCLK_HIGH 4U
#define ADC_MIN_SETUP_WAIT 32U
#define ADC_TIMING_FIELD_MAX 255U
#define ADC_INIT_IDLE_TIMEOUT_POLLS 100000U
#define ADC_READY_MASK (ADC_STATUS_DONE_Msk | ADC_STATUS_READY_Msk)

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
/* Saved hardware configuration so stuck-BUSY timeout recovery can restore registers after reset. */
static uint32_t adc_saved_cfg;
static uint32_t adc_saved_timing;
static uint32_t adc_saved_sample_cfg;
static uint32_t adc_config_valid;

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static uint32_t adc_clamp_u32(uint32_t value, uint32_t min_val, uint32_t max_val);
static uint32_t adc_is_clock_ready(void);
static neon_status_t adc_validate_runtime(const ADC_TypeDef *instance);
static void adc_recover_timeout(ADC_TypeDef *instance);
static neon_status_t adc_wait_complete(ADC_TypeDef *instance, uint32_t timeout_polls);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/
/** @copydoc neon_adc_compute_timing */
void neon_adc_compute_timing(uint32_t core_clock_hz, neon_adc_config_t *config) {
    if (config == NULL) {
        return;
    }

    uint32_t freq_hz = (core_clock_hz != 0U) ? core_clock_hz : SystemCoreClock;
    if (freq_hz == 0U) {
        freq_hz = ADC_FALLBACK_CLOCK_HZ;
    }

    /* Datasheet Table 3-19: TSU >= 2 us, TSMP >= 1 us, TCONV >= 10 us (<= 100 kS/s). */
    uint32_t setup_wait = adc_clamp_u32((freq_hz + 499999U) / 500000U, ADC_MIN_SETUP_WAIT, ADC_TIMING_FIELD_MAX);
    uint32_t min_high = adc_clamp_u32((freq_hz + 999999U) / 1000000U, ADC_MIN_SAMPCLK_HIGH, ADC_TIMING_FIELD_MAX);
    uint32_t target_conv = (freq_hz + 99999U) / 100000U;

    uint32_t high = min_high;
    uint32_t low = ADC_MIN_SAMPCLK_LOW;
    if (target_conv >= (2U * ADC_TIMING_FIELD_MAX)) {
        /* 8-bit field hardware ceiling: 255 + 255 = 510 cycles (8.5 us @ 60 MHz). */
        high = ADC_TIMING_FIELD_MAX;
        low = ADC_TIMING_FIELD_MAX;
    } else if (target_conv > (min_high + ADC_TIMING_FIELD_MAX)) {
        low = ADC_TIMING_FIELD_MAX;
        high = target_conv - ADC_TIMING_FIELD_MAX;
    } else if (target_conv > min_high) {
        low = adc_clamp_u32(target_conv - min_high, ADC_MIN_SAMPCLK_LOW, ADC_TIMING_FIELD_MAX);
    }

    config->setup_wait = setup_wait;
    config->sample_clock_high = high;
    config->sample_clock_low = low;
}

/** @copydoc neon_adc_get_default_config */
void neon_adc_get_default_config(neon_adc_config_t *config) {
    if (config == NULL) {
        return;
    }
    config->channel = NEON_ADC_CHANNEL_0;
    config->sample_source = 1U;
    config->sample_count = 1U;
    neon_adc_compute_timing(0U, config);
}

/** @copydoc neon_adc_init */
neon_status_t neon_adc_init(ADC_TypeDef *instance, const neon_adc_config_t *init) {
    if (instance != ADC || init == NULL || init->channel > NEON_ADC_CHANNEL_MAX || init->sample_source > 1U ||
        init->sample_count < 1U || init->sample_count > NEON_ADC_SAMPLE_SLOTS_MAX) {
        return NEON_INVALID_PARAM;
    }

    neon_adc_config_t resolved = *init;
    if (resolved.sample_clock_low == 0U && resolved.sample_clock_high == 0U && resolved.setup_wait == 0U) {
        neon_adc_compute_timing(0U, &resolved);
    } else if (resolved.sample_clock_low < ADC_MIN_SAMPCLK_LOW || resolved.sample_clock_low > ADC_TIMING_FIELD_MAX ||
               resolved.sample_clock_high < ADC_MIN_SAMPCLK_HIGH ||
               resolved.sample_clock_high > ADC_TIMING_FIELD_MAX || resolved.setup_wait < ADC_MIN_SETUP_WAIT ||
               resolved.setup_wait > ADC_TIMING_FIELD_MAX) {
        return NEON_INVALID_PARAM;
    }

    /* TRM §18.4.10 / Table 18-6: wait for BUSY == 0 before reconfiguring if already clocked. */
    if (adc_is_clock_ready() != 0U) {
        uint32_t polls = ADC_INIT_IDLE_TIMEOUT_POLLS;
        while ((instance->STATUS & ADC_STATUS_BUSY_Msk) != 0U) {
            if (polls-- == 0U) {
                instance->CTRL = 0U;
                break;
            }
        }
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_ADC);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_ADC);
    }
    if (status != NEON_OK) {
        return status;
    }

    uint32_t cfg = (resolved.channel << ADC_CFG_CHANNEL_Pos) | (resolved.sample_source << ADC_CFG_SAMP_SEL_Pos);
    uint32_t timing = (resolved.sample_clock_low << ADC_TIMING_SAMPCLK_LOW_Pos) |
                      (resolved.sample_clock_high << ADC_TIMING_SAMPCLK_HIGH_Pos) |
                      (resolved.setup_wait << ADC_TIMING_SETUP_WAIT_Pos);

    instance->CTRL = 0U;
    instance->CFG = cfg;
    instance->TIMING = timing;
    instance->SAMPLE_CFG = resolved.sample_count;

    adc_saved_cfg = cfg;
    adc_saved_timing = timing;
    adc_saved_sample_cfg = resolved.sample_count;
    adc_config_valid = 1U;
    return NEON_OK;
}

/** @copydoc neon_adc_deinit */
neon_status_t neon_adc_deinit(ADC_TypeDef *instance) {
    if (instance != ADC) {
        return NEON_INVALID_PARAM;
    }
    NVIC_DisableIRQ(ADC0_IRQn);
    if (adc_is_clock_ready() != 0U) {
        /* Clear ADC_EN to deassert any active conversion or level-sensitive IRQ before reset. */
        instance->CTRL = 0U;
    }
    adc_config_valid = 0U;
    neon_status_t status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_ADC);
    neon_status_t clock_status = neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_ADC);
    return (status != NEON_OK) ? status : clock_status;
}

/** @copydoc neon_adc_start_conversion */
neon_status_t neon_adc_start_conversion(ADC_TypeDef *instance) {
    neon_status_t status = adc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    if ((instance->STATUS & ADC_STATUS_BUSY_Msk) != 0U) {
        return NEON_BUSY;
    }
    instance->CTRL = 0U;
    instance->CTRL = ADC_CTRL_ADC_EN_Msk;
    return NEON_OK;
}

/** @copydoc neon_adc_read_samples */
neon_status_t neon_adc_read_samples(ADC_TypeDef *instance, uint32_t *data, uint32_t length, uint32_t timeout_polls) {
    if (data == NULL || length == 0U || length > NEON_ADC_SAMPLE_SLOTS_MAX) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = adc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    if (length > (instance->SAMPLE_CFG & ADC_SAMPLE_CFG_SAMPLE_COUNT_Msk)) {
        return NEON_INVALID_PARAM;
    }

    status = adc_wait_complete(instance, timeout_polls);
    if (status != NEON_OK) {
        return status;
    }

    const volatile uint32_t *sample_slots = &instance->SAMPLE0;
    for (uint32_t index = 0U; index < length; ++index) {
        data[index] = sample_slots[index] & ADC_SAMPLE0_VALUE_Msk;
    }
    instance->CTRL = 0U;
    return NEON_OK;
}

/** @copydoc neon_adc_read_average */
neon_status_t neon_adc_read_average(ADC_TypeDef *instance, uint32_t *value, uint32_t timeout_polls) {
    if (value == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = adc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    status = adc_wait_complete(instance, timeout_polls);
    if (status != NEON_OK) {
        return status;
    }
    *value = instance->DATA & ADC_DATA_VALUE_Msk;
    instance->CTRL = 0U;
    return NEON_OK;
}

/** @copydoc neon_adc_read_single */
neon_status_t neon_adc_read_single(ADC_TypeDef *instance, uint32_t *value, uint32_t timeout_polls) {
    if (value == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = neon_adc_start_conversion(instance);
    if (status != NEON_OK) {
        return status;
    }
    return neon_adc_read_average(instance, value, timeout_polls);
}

/** @copydoc neon_adc_get_status */
neon_status_t neon_adc_get_status(ADC_TypeDef *instance, neon_adc_status_t *status) {
    if (status == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t ready = adc_validate_runtime(instance);
    if (ready != NEON_OK) {
        return ready;
    }
    uint32_t raw = instance->STATUS;
    status->busy = ((raw & ADC_STATUS_BUSY_Msk) != 0U) ? 1U : 0U;
    status->done = ((raw & ADC_STATUS_DONE_Msk) != 0U) ? 1U : 0U;
    status->ready = ((raw & ADC_STATUS_READY_Msk) != 0U) ? 1U : 0U;
    status->raw_value = raw;
    return NEON_OK;
}

/** @copydoc neon_adc_enable_interrupt */
neon_status_t neon_adc_enable_interrupt(ADC_TypeDef *instance) {
    neon_status_t ready = adc_validate_runtime(instance);
    if (ready != NEON_OK) {
        return ready;
    }
    NVIC_EnableIRQ(ADC0_IRQn);
    return NEON_OK;
}

/** @copydoc neon_adc_disable_interrupt */
neon_status_t neon_adc_disable_interrupt(ADC_TypeDef *instance) {
    if (instance != ADC) {
        return NEON_INVALID_PARAM;
    }
    NVIC_DisableIRQ(ADC0_IRQn);
    return NEON_OK;
}

/** @copydoc neon_adc_get_version */
neon_status_t neon_adc_get_version(ADC_TypeDef *instance, neon_adc_version_t *version) {
    if (version == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t ready = adc_validate_runtime(instance);
    if (ready != NEON_OK) {
        return ready;
    }
    uint32_t raw = instance->VERSION;
    version->major = (neon_field16_t)((raw & ADC_VERSION_MAJOR_Msk) >> ADC_VERSION_MAJOR_Pos);
    version->minor = (neon_field16_t)((raw & ADC_VERSION_MINOR_Msk) >> ADC_VERSION_MINOR_Pos);
    version->raw_value = raw;
    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/
static uint32_t adc_clamp_u32(uint32_t value, uint32_t min_val, uint32_t max_val) {
    if (value < min_val) {
        return min_val;
    }
    if (value > max_val) {
        return max_val;
    }
    return value;
}

static uint32_t adc_is_clock_ready(void) {
    uint32_t clock_enabled = 0U;
    uint32_t reset_asserted = 1U;
    if (neon_crm_is_peripheral_clock_enabled(NEON_CRM_PERIPHERAL_ADC, &clock_enabled) != NEON_OK ||
        clock_enabled == 0U) {
        return 0U;
    }
    if (neon_crm_is_peripheral_reset_asserted(NEON_CRM_PERIPHERAL_ADC, &reset_asserted) != NEON_OK ||
        reset_asserted != 0U) {
        return 0U;
    }
    return 1U;
}

static neon_status_t adc_validate_runtime(const ADC_TypeDef *instance) {
    if (instance != ADC) {
        return NEON_INVALID_PARAM;
    }
    if (adc_is_clock_ready() == 0U) {
        return NEON_ERROR;
    }
    return NEON_OK;
}

static void adc_recover_timeout(ADC_TypeDef *instance) {
    /* TRM §18.4.10: clear ADC_EN, re-check BUSY, and pulse CRM ADC reset if stuck. */
    instance->CTRL = 0U;
    if ((instance->STATUS & ADC_STATUS_BUSY_Msk) != 0U) {
        if (neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_ADC) == NEON_OK && adc_config_valid != 0U) {
            instance->CTRL = 0U;
            instance->CFG = adc_saved_cfg;
            instance->TIMING = adc_saved_timing;
            instance->SAMPLE_CFG = adc_saved_sample_cfg;
        }
    }
}

static neon_status_t adc_wait_complete(ADC_TypeDef *instance, uint32_t timeout_polls) {
    while ((instance->STATUS & ADC_READY_MASK) != ADC_READY_MASK) {
        if (timeout_polls-- == 0U) {
            adc_recover_timeout(instance);
            return NEON_TIMEOUT;
        }
    }
    return NEON_OK;
}
