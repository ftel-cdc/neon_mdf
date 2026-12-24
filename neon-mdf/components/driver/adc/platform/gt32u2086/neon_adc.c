/**
 * @file neon_adc.c
 * @brief GT32U2086 ADC driver implementation.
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
#define ADC_CHANNEL_MAX 15U
#define ADC_SAMPLE_SLOTS_MAX 16U
#define ADC_SAMPLE_VALUE_MASK ADC_SAMPLE0_VALUE_Msk
#define ADC_DEFAULT_SAMPCLK_LOW 12U
#define ADC_DEFAULT_SAMPCLK_HIGH 4U
#define ADC_DEFAULT_SETUP_WAIT 32U
#define ADC_DEFAULT_TIMING                                                                                             \
    ((ADC_DEFAULT_SAMPCLK_LOW << ADC_TIMING_SAMPCLK_LOW_Pos) |                                                         \
     (ADC_DEFAULT_SAMPCLK_HIGH << ADC_TIMING_SAMPCLK_HIGH_Pos) |                                                       \
     (ADC_DEFAULT_SETUP_WAIT << ADC_TIMING_SETUP_WAIT_Pos))

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_adc_get_default_config */
void neon_adc_get_default_config(neon_adc_config_t *config) {
    if (config == NULL) {
        return;
    }
    config->channel = 0U;
    config->sample_source = 1U;
    config->sample_count = 1U;
    config->sample_clock_low = ADC_DEFAULT_SAMPCLK_LOW;
    config->sample_clock_high = ADC_DEFAULT_SAMPCLK_HIGH;
    config->setup_wait = ADC_DEFAULT_SETUP_WAIT;
}

/** @copydoc neon_adc_init */
neon_status_t neon_adc_init(ADC_TypeDef *instance, const neon_adc_config_t *init) {
    if (instance != ADC || init == NULL || init->channel > ADC_CHANNEL_MAX || init->sample_source > 1U ||
        init->sample_count < 1U || init->sample_count > ADC_SAMPLE_SLOTS_MAX ||
        init->sample_clock_low < ADC_DEFAULT_SAMPCLK_LOW || init->sample_clock_low > 255U ||
        init->sample_clock_high < ADC_DEFAULT_SAMPCLK_HIGH || init->sample_clock_high > 255U ||
        init->setup_wait < ADC_DEFAULT_SETUP_WAIT || init->setup_wait > 255U) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_ADC);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_ADC);
    }
    if (status != NEON_OK) {
        return status;
    }

    instance->CTRL = 0U;
    instance->CFG = (init->channel << ADC_CFG_CHANNEL_Pos) | (init->sample_source << ADC_CFG_SAMP_SEL_Pos);
    instance->TIMING = (init->sample_clock_low << ADC_TIMING_SAMPCLK_LOW_Pos) |
                       (init->sample_clock_high << ADC_TIMING_SAMPCLK_HIGH_Pos) |
                       (init->setup_wait << ADC_TIMING_SETUP_WAIT_Pos);
    instance->SAMPLE_CFG = init->sample_count;
    return NEON_OK;
}

/** @copydoc neon_adc_deinit */
neon_status_t neon_adc_deinit(ADC_TypeDef *instance) {
    if (instance != ADC) {
        return NEON_INVALID_PARAM;
    }
    instance->CTRL = 0U; /* Clearing ADC_EN clears completion/IRQ in the GT32U2086 controller. */
    instance->CFG = ADC_CFG_SAMP_SEL_Msk;
    instance->TIMING = ADC_DEFAULT_TIMING;
    instance->SAMPLE_CFG = 1U;
    neon_status_t status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_ADC);
    neon_status_t clock_status = neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_ADC);
    return (status != NEON_OK) ? status : clock_status;
}

/** @copydoc neon_adc_start_conversion */
neon_status_t neon_adc_start_conversion(ADC_TypeDef *instance) {
    if (instance != ADC) {
        return NEON_INVALID_PARAM;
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
    if (instance != ADC || data == NULL || length == 0U || length > ADC_SAMPLE_SLOTS_MAX ||
        length > (instance->SAMPLE_CFG & ADC_SAMPLE_CFG_SAMPLE_COUNT_Msk)) {
        return NEON_INVALID_PARAM;
    }
    while ((instance->STATUS & (ADC_STATUS_DONE_Msk | ADC_STATUS_READY_Msk)) !=
           (ADC_STATUS_DONE_Msk | ADC_STATUS_READY_Msk)) {
        if (timeout_polls-- == 0U) {
            instance->CTRL = 0U;
            return NEON_TIMEOUT;
        }
    }
    const volatile uint32_t *sample_slots = &instance->SAMPLE0;
    for (uint32_t index = 0U; index < length; ++index) {
        data[index] = sample_slots[index] & ADC_SAMPLE_VALUE_MASK;
    }
    instance->CTRL = 0U;
    return NEON_OK;
}
