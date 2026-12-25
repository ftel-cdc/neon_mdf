/**
 * @file pwm_output.c
 * @brief Implementation for PWM output.
 * @details
 * Implements module behavior and target-specific integration.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "pwm_output.h"
#include <stdio.h>
#include <stdbool.h>
#include "pwm/neon_pwm.h"
#include "sdkconfig.h"

#ifndef NEON_MAX_DELAY

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define NEON_MAX_DELAY 0xFFFFFFFFU
#endif

#ifdef CONFIG_PWM_OUTPUT_TEST_PERIOD
#define TEST_PWM_PERIOD_TICKS ((uint32_t)CONFIG_PWM_OUTPUT_TEST_PERIOD)
#else
#define TEST_PWM_PERIOD_TICKS 1000U
#endif

#ifdef CONFIG_PWM_OUTPUT_TEST_PRESCALER
#define TEST_PWM_PRESCALER ((uint32_t)CONFIG_PWM_OUTPUT_TEST_PRESCALER)
#else
#define TEST_PWM_PRESCALER 15U
#endif

#define TEST_PWM_INSTANCE TIM0
#define TEST_PWM_CHANNEL NEON_PWM_CHANNEL_0

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/

static void pwm_output_print_pwm_menu(void);
static void pwm_output_verify_hardware_readback(void);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc pwm_output_run */
void pwm_output_run(neon_uart_handle_t *uart) {
    neon_status_t status;
    neon_pwm_config_t pwm_config;

    printf("\n[INFO] Starting PWM Output Testcase (TIM0 channel 0)...\n");

    /* 1. Initialize PWM */
    neon_pwm_get_default_config(&pwm_config);
    pwm_config.period = TEST_PWM_PERIOD_TICKS;
    pwm_config.pulse = 0U;
    pwm_config.prescaler = TEST_PWM_PRESCALER;
    pwm_config.mode = NEON_PWM_MODE_0;
    pwm_config.counter_mode = NEON_PWM_COUNTERMODE_UP;

    status = neon_pwm_init(TEST_PWM_INSTANCE, TEST_PWM_CHANNEL, &pwm_config);
    if (status != NEON_OK) {
        printf("[ERROR] neon_pwm_init failed (Status = %d)\n", (int)status);
        return;
    }

    status = neon_pwm_start(TEST_PWM_INSTANCE, TEST_PWM_CHANNEL);
    if (status != NEON_OK) {
        printf("[ERROR] neon_pwm_start failed (Status = %d)\n", (int)status);
        neon_pwm_deinit(TEST_PWM_INSTANCE, TEST_PWM_CHANNEL);
        return;
    }

    printf("[SUCCESS] PWM Initialized & Started successfully on TIM0_CH0 (PB6, pin 48).\n");
    pwm_output_verify_hardware_readback();

    /* Print the menu once at startup */
    pwm_output_print_pwm_menu();

    /* 2. Interactive loop */
    bool running_test = true;
    while (running_test) {
        printf("Select option > ");

        uint32_t rx_word = 0U;
        status = neon_uart_receive(uart, (uint8_t *)&rx_word, 1U, NEON_MAX_DELAY);
        if (status != NEON_OK) {
            continue;
        }

        uint8_t rx_byte = (uint8_t)(rx_word & 0xFFU);

        /* Ignore line-feed and carriage-return characters */
        if (rx_byte == '\r' || rx_byte == '\n') {
            printf("\n");
            continue;
        }

        printf("%c\n", rx_byte);

        switch (rx_byte) {
            case '0':
            case '1':
            case '2':
            case '3':
            case '4': {
                const uint32_t quarter = (uint32_t)(rx_byte - '0');
                const uint32_t percent = quarter * 25U;
                status = neon_pwm_set_duty_percent(TEST_PWM_INSTANCE, TEST_PWM_CHANNEL, percent);
                if (status == NEON_OK) {
                    uint32_t pulse = 0U;
                    (void)neon_pwm_get_pulse(TEST_PWM_INSTANCE, TEST_PWM_CHANNEL, &pulse);
                    printf("[ACTION] Set Duty Cycle -> %lu%% (pulse=%lu)\n", (unsigned long)percent,
                           (unsigned long)pulse);
                    pwm_output_verify_hardware_readback();
                } else {
                    printf("[ERROR] neon_pwm_set_duty_percent(%lu) failed (Status=%d)\n", (unsigned long)percent,
                           (int)status);
                }
                break;
            }

            case 's':
            case 'S':
                status = neon_pwm_stop(TEST_PWM_INSTANCE, TEST_PWM_CHANNEL);
                if (status == NEON_OK) {
                    printf("[ACTION] Stopped PWM Output.\n");
                    pwm_output_verify_hardware_readback();
                } else {
                    printf("[ERROR] neon_pwm_stop failed (Status=%d)\n", (int)status);
                }
                break;

            case 'r':
            case 'R':
                status = neon_pwm_start(TEST_PWM_INSTANCE, TEST_PWM_CHANNEL);
                if (status == NEON_OK) {
                    printf("[ACTION] Resumed/Started PWM Output.\n");
                    pwm_output_verify_hardware_readback();
                } else {
                    printf("[ERROR] neon_pwm_start failed (Status=%d)\n", (int)status);
                }
                break;

            case 'q':
            case 'Q':
            case 0x03:
                printf("[ACTION] Exiting PWM Testcase...\n");
                running_test = false;
                break;

            default:
                printf("[WARN] Invalid option '%c'. Please select [0-4, s, r, q].\n\n", rx_byte);
                break;
        }
    }

    /* 3. Cleanup */
    neon_pwm_stop(TEST_PWM_INSTANCE, TEST_PWM_CHANNEL);
    neon_pwm_deinit(TEST_PWM_INSTANCE, TEST_PWM_CHANNEL);
    printf("[INFO] PWM DeInitialized. TIM0_CH0 is released safely.\n\n");
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

/**
 * @brief Print the PWM duty-cycle and start/stop commands.
 */
static void pwm_output_print_pwm_menu(void) {
    printf("\n=================== PWM OUTPUT TEST MENU ===================\n");
    printf("  [0] Set Duty 0%%   (pulse = 0, Force LOW)\n");
    printf("  [1] Set Duty 25%%  (pulse = %lu)\n", (unsigned long)(TEST_PWM_PERIOD_TICKS / 4U));
    printf("  [2] Set Duty 50%%  (pulse = %lu)\n", (unsigned long)(TEST_PWM_PERIOD_TICKS / 2U));
    printf("  [3] Set Duty 75%%  (pulse = %lu)\n", (unsigned long)((TEST_PWM_PERIOD_TICKS * 3U) / 4U));
    printf("  [4] Set Duty 100%% (pulse = %lu, Force HIGH)\n", (unsigned long)(TEST_PWM_PERIOD_TICKS + 1U));
    printf("  [s] Stop PWM Output (Check Inactive state)\n");
    printf("  [r] Start/Resume PWM Output\n");
    printf("  [q] Quit Testcase (Stop & DeInit)\n");
    printf("============================================================\n");
}

/**
 * @brief Read and print TIM0 channel-0 registers and the calculated duty cycle.
 */
static void pwm_output_verify_hardware_readback(void) {
    uint32_t raw_chl = TIM0->CHL_CH0;   /* Actual period register */
    uint32_t raw_ccr1 = TIM0->CCR1_CH0; /* Actual pulse comparison register */
    uint32_t raw_prsc = TIM0->PRSC_CH0; /* Actual prescaler register */
    uint32_t raw_cnt = TIM0->CNT_CH0;   /* Current running counter value */
    uint32_t raw_ctrl = TIM0->CTRL_CH0; /* Actual CTRL control register */

    uint32_t mode_bits = raw_ctrl & TIM_CTRL_CH0_TIMER_MODE_Msk;
    bool is_hw_running = (mode_bits == ((uint32_t)NEON_PWM_MODE_0 << TIM_CTRL_CH0_TIMER_MODE_Pos)) ||
                         (mode_bits == ((uint32_t)NEON_PWM_MODE_1 << TIM_CTRL_CH0_TIMER_MODE_Pos));

    uint32_t period_ticks = raw_chl + 1U;
    uint32_t duty_calc = (period_ticks > 0U) ? ((raw_ccr1 * 100U) / period_ticks) : 0U;

    printf("\n[RAW HW REG AUDIT]\n");
    printf("  -> TIM0->CTRL_CH0  = 0x%08lX (HW mode Bit: %s)\n", (unsigned long)raw_ctrl,
           is_hw_running ? "RUNNING" : "STOPPED");
    printf("  -> TIM0->CHL_CH0   = %lu (RAW period Register)\n", (unsigned long)raw_chl);
    printf("  -> TIM0->CCR1_CH0  = %lu (RAW pulse Register)\n", (unsigned long)raw_ccr1);
    printf("  -> TIM0->PRSC_CH0  = %lu (RAW prescaler Register)\n", (unsigned long)raw_prsc);
    printf("  -> TIM0->CNT_CH0   = %lu (RAW Live Counter)\n", (unsigned long)raw_cnt);
    printf("  -> Physical Duty   = %lu%%\n\n", (unsigned long)duty_calc);
}