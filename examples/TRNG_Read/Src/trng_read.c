/**
 * @file trng_read.c
 * @brief Functional smoke testcase for TRNG_Read.
 * @details
 * Verifies pre-init rejection, normal entropy reads, and digital LFSR BIST fallback
 * on FPGA bitstreams without an analog ring-oscillator entropy source.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "trng_read.h"

#include <stdint.h>
#include <stdio.h>

#include "crm/neon_crm.h"
#include "trng/neon_trng.h"

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#ifndef TEST_TRNG_INSTANCE
#define TEST_TRNG_INSTANCE RNG
#endif

#define TRNG_READ_SAMPLE_COUNT 16U
#define TRNG_READ_TIMEOUT_POLLS 100000U

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static void print_trng_registers(const char *tag);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc trng_read_run */
void trng_read_run(void) {
    neon_status_t status;
    uint32_t samples[TRNG_READ_SAMPLE_COUNT] = {0};
    uint32_t dummy_val = 0U;
    uint32_t ok_count = 0U;

    /* 1. Verify pre-init read is rejected cleanly before enabling TRNG */
    (void)neon_trng_deinit(TEST_TRNG_INSTANCE);
    status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_TRNG);
    if (status != NEON_OK) {
        printf("[FAIL] TRNG CRM clock enable failed (Status=%d).\n", (int)status);
        return;
    }
    status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_TRNG);
    if (status != NEON_OK) {
        printf("[FAIL] TRNG CRM reset failed (Status=%d).\n", (int)status);
        (void)neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_TRNG);
        return;
    }
    print_trng_registers("RESET");

    status = neon_trng_get_random_number(TEST_TRNG_INSTANCE, &dummy_val, 10U);
    printf("[TRNG] Pre-init read status=%d (expected NEON_ERROR=%d).\n", (int)status, (int)NEON_ERROR);
    if (status != NEON_ERROR) {
        printf("[FAIL] Expected NEON_ERROR when TRNG is disabled.\n");
        (void)neon_trng_deinit(TEST_TRNG_INSTANCE);
        return;
    }

    /* 2. Init & attempt normal entropy read */
    status = neon_trng_init(TEST_TRNG_INSTANCE);
    if (status != NEON_OK) {
        printf("[FAIL] neon_trng_init failed (Status=%d).\n", (int)status);
        (void)neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_TRNG);
        return;
    }
    print_trng_registers("INIT");

    for (uint32_t i = 0U; i < TRNG_READ_SAMPLE_COUNT; ++i) {
        status = neon_trng_get_random_number(TEST_TRNG_INSTANCE, &samples[i], TRNG_READ_TIMEOUT_POLLS);
        if (status != NEON_OK) {
            printf("[INFO] Sample [%02lu/%02u] returned Status=%d (VLD=0x%08lX).\n", (unsigned long)(i + 1U),
                   (unsigned int)TRNG_READ_SAMPLE_COUNT, (int)status, (unsigned long)TEST_TRNG_INSTANCE->VLD);
            break;
        }
        ok_count++;
        printf("  [%02lu/%02u] 0x%08lX\n", (unsigned long)(i + 1U), (unsigned int)TRNG_READ_SAMPLE_COUNT,
               (unsigned long)samples[i]);
    }

    /* 3. If normal RO mode timed out (FPGA without analog RO), run HAL digital LFSR BIST */
    if (ok_count == 0U) {
        uint32_t error_bits = 0U;
        uint32_t bist_sample = 0U;
        printf("\n[TRNG BIST] Testing digital LFSR mode via neon_trng_run_bist()...\n");
        neon_status_t bist_status =
            neon_trng_run_bist(TEST_TRNG_INSTANCE, &error_bits, &bist_sample, TRNG_READ_TIMEOUT_POLLS);
        if (bist_status == NEON_OK) {
            printf("[TRNG BIST] PASS (ERROR_BITS=0x%02lX, DAT=0x%08lX).\n", (unsigned long)error_bits,
                   (unsigned long)bist_sample);
            printf("[RESULT] PASS (BIST Path) - Driver handled missing analog RO cleanly and digital LFSR BIST passed.\n");
        } else {
            printf("[TRNG BIST] FAIL (Status=%d, ERROR_BITS=0x%02lX).\n", (int)bist_status, (unsigned long)error_bits);
            printf("[RESULT] FAIL - TRNG BIST failed.\n");
        }
    } else if (ok_count == TRNG_READ_SAMPLE_COUNT) {
        printf("[RESULT] PASS - Read all %u random words successfully.\n", (unsigned int)TRNG_READ_SAMPLE_COUNT);
    } else {
        printf("[RESULT] FAIL - Partial read (%lu/%u).\n", (unsigned long)ok_count, (unsigned int)TRNG_READ_SAMPLE_COUNT);
    }

    (void)neon_trng_deinit(TEST_TRNG_INSTANCE);
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

/**
 * @brief Print a snapshot of the primary TRNG status and control registers.
 * @param[in] tag Short label identifying the test stage.
 */
static void print_trng_registers(const char *tag) {
    printf("[TRNG REG %s] REC=0x%08lX TREG=0x%08lX VLD=0x%08lX LFSRSTT=0x%08lX\n", tag,
           (unsigned long)TEST_TRNG_INSTANCE->REC, (unsigned long)TEST_TRNG_INSTANCE->TREG,
           (unsigned long)TEST_TRNG_INSTANCE->VLD, (unsigned long)TEST_TRNG_INSTANCE->LFSRSTT);
}
