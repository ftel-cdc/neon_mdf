/**
 * @file adc_sampling.c
 * @brief ADC batch sampling and range checks.
 * @details
 * Samples remain in aligned word storage throughout CPU processing.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "adc_sampling.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "adc/neon_adc.h"
/* GT32U2086-TEST_0.1 connects potentiometer VR2 to ADC_IN0 (pin 45, jumper J16). */
#ifndef ADC_SAMPLING_CHANNEL
#define ADC_SAMPLING_CHANNEL NEON_ADC_CHANNEL_0
#endif

#define ADC_SAMPLING_SAMPLE_SLOTS 16U
#define ADC_SAMPLING_TIMEOUT_POLLS 1000000U

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

static bool adc_read_batch(uint32_t length, uint32_t *samples) {
    neon_adc_config_t config;
    neon_status_t status;
    uint32_t min_value = 0xFFFFU;
    uint32_t max_value = 0U;
    uint32_t sum = 0U;

    neon_adc_get_default_config(&config);
    config.channel = ADC_SAMPLING_CHANNEL;
    config.sample_count = ADC_SAMPLING_SAMPLE_SLOTS;

    status = neon_adc_init(ADC, &config);
    if (status != NEON_OK) {
        printf("[ADC][FAIL] init failed: status=%d\n", (int)status);
        return false;
    }

    status = neon_adc_start_conversion(ADC);
    if (status != NEON_OK) {
        printf("[ADC][FAIL] start conversion failed: status=%d\n", (int)status);
        (void)neon_adc_deinit(ADC);
        return false;
    }

    status = neon_adc_read_samples(ADC, samples, length, ADC_SAMPLING_TIMEOUT_POLLS);
    if (status != NEON_OK) {
        printf("[ADC][FAIL] read batch of %lu sample(s): status=%d\n", (unsigned long)length, (int)status);
        (void)neon_adc_deinit(ADC);
        return false;
    }

    printf("[ADC] channel=%u, batch=%lu: ", (unsigned int)config.channel, (unsigned long)length);
    for (uint32_t i = 0U; i < length; ++i) {
        const uint32_t value = samples[i];

        printf("%u%s", (unsigned int)value, (i + 1U == length) ? "" : ", ");
        if (value > 4095U) {
            printf("\n[ADC][FAIL] sample[%lu]=%u is outside 12-bit range.\n", (unsigned long)i, (unsigned int)value);
            (void)neon_adc_deinit(ADC);
            return false;
        }
        if (value < min_value) {
            min_value = value;
        }
        if (value > max_value) {
            max_value = value;
        }
        sum += value;
    }
    printf("\n[ADC] min=%u max=%u average=%lu\n", (unsigned int)min_value, (unsigned int)max_value,
           (unsigned long)(sum / length));

    status = neon_adc_deinit(ADC);
    if (status != NEON_OK) {
        printf("[ADC][FAIL] deinit failed: status=%d\n", (int)status);
        return false;
    }
    return true;
}

void adc_sampling_run(void) {
    /* Each ADC sample is stored in a dedicated 32-bit word for word-only SRAM safety. */
    uint32_t sample_storage[ADC_SAMPLING_SAMPLE_SLOTS] = {0U};
    static const uint32_t batch_lengths[] = {1U, 4U, 16U};
    const uint32_t batch_count = (uint32_t)(sizeof(batch_lengths) / sizeof(batch_lengths[0]));
    bool passed = true;

    printf("\n=== ADC Sampling Test ===\n");
    printf("Channel=%u (ADC_IN0 = VR2 pot on J16), result range=0..4095, timeout=%lu polls\n",
           (unsigned int)ADC_SAMPLING_CHANNEL, (unsigned long)ADC_SAMPLING_TIMEOUT_POLLS);

    for (uint32_t i = 0U; i < batch_count; ++i) {
        if (!adc_read_batch(batch_lengths[i], sample_storage)) {
            passed = false;
            break;
        }
    }

    if (passed) {
        neon_adc_config_t config;
        uint32_t hw_average = 0U;
        neon_adc_get_default_config(&config);
        config.channel = ADC_SAMPLING_CHANNEL;
        config.sample_count = ADC_SAMPLING_SAMPLE_SLOTS;
        neon_status_t status = neon_adc_init(ADC, &config);
        if (status == NEON_OK) {
            status = neon_adc_read_single(ADC, &hw_average, ADC_SAMPLING_TIMEOUT_POLLS);
            (void)neon_adc_deinit(ADC);
        }
        if (status != NEON_OK || hw_average > 4095U) {
            printf("[ADC][FAIL] hardware-averaged read failed: status=%d value=%lu\n", (int)status,
                   (unsigned long)hw_average);
            passed = false;
        } else {
            printf("[ADC] hardware-averaged batch (ADC->DATA)=%lu\n", (unsigned long)hw_average);
        }
    }

    printf("%s\n", passed ? "[ADC][PASS] all sample batches completed." : "[ADC][FAIL] sampling test failed.");
}
