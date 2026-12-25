/**
 * @file clock_pll_60mhz.c
 * @brief 20 MHz HSI bypass <-> 60 MHz PLL switching with UART0 re-sync and TIM0 verification.
 * @details
 * Uses neon_crm_configure_system_clock_hz() (which coordinates SRAM-resident Flash
 * wait-state updates), SystemCoreClockUpdate(), neon_uart_wait_tx_complete(),
 * neon_uart_set_baud_rate(), and TIM0 CH0 timing verification.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "clock_pll_60mhz.h"

#include <stdint.h>
#include <stdio.h>

#include "console/neon_console.h"
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include "sdkconfig.h"
#include "tim/neon_tim.h"

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#ifndef CONFIG_NEON_MDF_DRIVER_TIM
#error "Clock_PLL_60MHz requires CONFIG_NEON_MDF_DRIVER_TIM=y"
#endif

#define CLOCK_HSI_TARGET_HZ NEON_CRM_HSI_HZ
#define CLOCK_PLL_TARGET_HZ NEON_CRM_MAX_SYSTEM_CLOCK_HZ
#define CLOCK_UART_FLUSH_POLLS 1000000U
#define CLOCK_TIM_POLL_LIMIT 50000000U

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static void clock_print_status(void);
static void clock_verify_tim0(void);
#ifndef GT32U2086_FPGA_FIXED_CLOCK_HZ
static neon_status_t clock_switch_frequency(neon_uart_handle_t *uart, uint32_t target_hz);
static void clock_print_menu(void);
#endif

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc clock_pll_60mhz_run */
void clock_pll_60mhz_run(neon_uart_handle_t *uart) {
    if (uart == NULL) {
        printf("[FAIL] UART handle is NULL.\n");
        return;
    }

    clock_print_status();

#ifdef GT32U2086_FPGA_FIXED_CLOCK_HZ
    printf("[INFO] Fixed-clock FPGA override active (GT32U2086_FPGA_FIXED_CLOCK_HZ=%lu Hz).\n",
           (unsigned long)GT32U2086_FPGA_FIXED_CLOCK_HZ);
    printf("[INFO] Silicon PLL switching is skipped in fixed-clock builds; running TIM0 check only.\n");
    clock_verify_tim0();
    return;
#else
    /* Initial automatic smoke check: verify 20 MHz, switch to 60 MHz PLL, verify TIM0. */
    printf("[STEP 1] Baseline TIM0 verification at current clock...\n");
    clock_verify_tim0();

    printf("[STEP 2] Switching to 60 MHz PLL (with SRAM Flash timing coordination + UART0 re-sync)...\n");
    if (clock_switch_frequency(uart, CLOCK_PLL_TARGET_HZ) == NEON_OK) {
        clock_print_status();
        clock_verify_tim0();
    }

    clock_print_menu();
    for (;;) {
        uint32_t key = 0U;
        if (neon_uart_try_receive(uart, &key) != NEON_OK) {
            continue;
        }
        if (key == '\r' || key == '\n') {
            continue;
        }
        if (key == 'q' || key == 'Q' || key == 3U) {
            break;
        }

        switch (key) {
            case '6':
                if (clock_switch_frequency(uart, CLOCK_PLL_TARGET_HZ) == NEON_OK) {
                    clock_print_status();
                    clock_verify_tim0();
                }
                break;
            case '2':
                if (clock_switch_frequency(uart, CLOCK_HSI_TARGET_HZ) == NEON_OK) {
                    clock_print_status();
                    clock_verify_tim0();
                }
                break;
            case 't':
            case 'T':
                clock_verify_tim0();
                break;
            case 'i':
            case 'I':
                clock_print_status();
                break;
            case 'h':
            case '?':
                clock_print_menu();
                break;
            default:
                printf("[WARN] Unknown key '%c'. Press 6, 2, t, i, h, or q.\n", (int)key);
                break;
        }
        printf("[MENU] 6=60 MHz PLL | 2=20 MHz HSI | t=TIM0 check | i=status | h=help | q=exit\n");
    }

    if (SystemCoreClock != CLOCK_HSI_TARGET_HZ) {
        printf("[INFO] Restoring 20 MHz HSI clock before returning to prompt...\n");
        (void)clock_switch_frequency(uart, CLOCK_HSI_TARGET_HZ);
    }
    printf("[INFO] Clock_PLL_60MHz stopped (SystemCoreClock=%lu Hz).\n", (unsigned long)SystemCoreClock);
#endif
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

/**
 * @brief Print active SystemCoreClock, CRM configuration, and PLL lock status.
 */
static void clock_print_status(void) {
    neon_crm_config_t cfg;
    uint32_t live_hz = neon_crm_get_system_clock_frequency();
    neon_status_t status = neon_crm_get_config(&cfg);
    if (status != NEON_OK) {
        printf("[CRM][FAIL] neon_crm_get_config failed: status=%d\n", (int)status);
        return;
    }

    printf("[CRM] SystemCoreClock=%lu Hz (live=%lu Hz) source=%s PLL=%s lock=%u\n", (unsigned long)SystemCoreClock,
           (unsigned long)live_hz, (cfg.clock_source == NEON_CRM_CLOCK_SOURCE_PLL) ? "PLL" : "HSI",
           (cfg.pll_state == NEON_CRM_PLL_ENABLE) ? "ON" : "OFF", (unsigned int)neon_crm_is_pll_ready());
    printf("[CRM] M=%u N=%u OD=%u (div=%u) bypass=%u clk_div=%lu\n", (unsigned int)cfg.pllm_divider,
           (unsigned int)cfg.plln_divider, (unsigned int)cfg.pll_output_divider,
           (unsigned int)(1U << cfg.pll_output_divider), (unsigned int)cfg.pll_bypass,
           (unsigned long)cfg.clock_divider);
}

/**
 * @brief Verify TIM0 CH0 reaches a 1 kHz down-count boundary cleanly at the active clock.
 */
static void clock_verify_tim0(void) {
    if (SystemCoreClock < 1000U) {
        printf("[TIM0][FAIL] SystemCoreClock=%lu Hz is too low for 1 kHz tick.\n", (unsigned long)SystemCoreClock);
        return;
    }

    neon_tim_config_t tim_cfg;
    neon_tim_get_default_config(&tim_cfg);
    tim_cfg.prescaler = (SystemCoreClock / 1000U) - 1U;
    tim_cfg.auto_reload = (uint32_t)CONFIG_CLOCK_PLL_VERIFY_MS;
    tim_cfg.counter_mode = NEON_TIM_COUNTERMODE_UP;
    tim_cfg.auto_reload_mode = NEON_TIM_AUTORELOAD_ENABLE;

    /* Reset TIM0 via CRM so read-only CNT_CH0 always starts from 0 across repeated runs. */
    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_TIMER0);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_TIMER0);
    }
    if (status == NEON_OK) {
        status = neon_tim_init(TIM0, NEON_TIM_CHANNEL_0, &tim_cfg);
    }
    if (status != NEON_OK) {
        printf("[TIM0][FAIL] neon_tim_init failed: status=%d\n", (int)status);
        return;
    }
    status = neon_tim_start(TIM0, NEON_TIM_CHANNEL_0);
    if (status != NEON_OK) {
        printf("[TIM0][FAIL] neon_tim_start failed: status=%d\n", (int)status);
        (void)neon_tim_deinit(TIM0, NEON_TIM_CHANNEL_0);
        return;
    }

    uint32_t loops = 0U;
    uint32_t counter = 0U;
    uint32_t target = (uint32_t)CONFIG_CLOCK_PLL_VERIFY_MS;
    while (loops < CLOCK_TIM_POLL_LIMIT) {
        status = neon_tim_get_counter(TIM0, NEON_TIM_CHANNEL_0, &counter);
        if (status != NEON_OK || counter >= target) {
            break;
        }
        ++loops;
    }

    (void)neon_tim_stop(TIM0, NEON_TIM_CHANNEL_0);
    (void)neon_tim_deinit(TIM0, NEON_TIM_CHANNEL_0);

    if (status == NEON_OK && counter >= target) {
        printf("[TIM0][PASS] %u ms elapsed at %lu Hz (PSC=%lu, CPU poll loops=%lu)\n", (unsigned int)target,
               (unsigned long)SystemCoreClock, (unsigned long)tim_cfg.prescaler, (unsigned long)loops);
    } else {
        printf("[TIM0][FAIL] Timer verification timed out (status=%d, CNT=%lu/%u)\n", (int)status,
               (unsigned long)counter, (unsigned int)target);
    }
}

#ifndef GT32U2086_FPGA_FIXED_CLOCK_HZ
/**
 * @brief Drain UART0, switch system clock via CRM, update SystemCoreClock, and re-sync UART0 baud.
 * @param[in,out] uart Console UART handle.
 * @param[in] target_hz Desired system clock frequency in Hz.
 * @return NEON_OK on success, or an error code.
 */
static neon_status_t clock_switch_frequency(neon_uart_handle_t *uart, uint32_t target_hz) {
    /* Wait for all queued log characters to leave the wire before changing the clock. */
    neon_status_t status = neon_uart_wait_tx_complete(uart, CLOCK_UART_FLUSH_POLLS);
    if (status != NEON_OK) {
        printf("[CRM][FAIL] UART0 TX drain timed out before clock switch: status=%d\n", (int)status);
        return status;
    }

    status = neon_crm_configure_system_clock_hz(target_hz);
    SystemCoreClockUpdate();
    /* Always re-sync UART0 baud divisor to the active CRM clock so output stays legible. */
    neon_status_t baud_status = neon_uart_set_baud_rate(uart, NEON_CONSOLE_DEFAULT_BAUD_RATE);
    if (status != NEON_OK) {
        printf("[CRM][FAIL] neon_crm_configure_system_clock_hz(%lu) failed: status=%d (baud_status=%d)\n",
               (unsigned long)target_hz, (int)status, (int)baud_status);
        return status;
    }
    if (baud_status != NEON_OK) {
        printf("[UART][FAIL] neon_uart_set_baud_rate(%u) failed after clock switch: status=%d\n",
               (unsigned int)NEON_CONSOLE_DEFAULT_BAUD_RATE, (int)baud_status);
        return baud_status;
    }

    printf("[CRM][PASS] Switched system clock to %lu Hz and re-synced UART0 to %u baud.\n",
           (unsigned long)SystemCoreClock, (unsigned int)NEON_CONSOLE_DEFAULT_BAUD_RATE);
    return NEON_OK;
}

/**
 * @brief Print the Clock_PLL_60MHz menu.
 */
static void clock_print_menu(void) {
    printf("\n================= CLOCK PLL 60 MHZ MENU =================\n");
    printf("  [6] Switch to 60 MHz PLL + re-sync UART0 + TIM0 check\n");
    printf("  [2] Switch to 20 MHz HSI bypass + re-sync UART0 + TIM0 check\n");
    printf("  [t] Run TIM0 %u ms clock verification at current clock\n", (unsigned int)CONFIG_CLOCK_PLL_VERIFY_MS);
    printf("  [i] Print CRM / PLL / SystemCoreClock status\n");
    printf("  [h] Show menu\n");
    printf("  [q] Restore 20 MHz HSI and exit to gt32u2086:>>\n");
    printf("=========================================================\n");
}
#endif
