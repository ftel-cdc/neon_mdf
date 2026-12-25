/**
 * @file watchdog_reset.c
 * @brief Hardware watchdog feed, interrupt-then-reset, and reset-trigger example.
 * @details
 * Uses neon_wdt with pause_on_debug=1, WDT_IRQHandler (IRQ 6), clock-status
 * diagnostics, and CRM reset-source inspection.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "watchdog_reset.h"

#include <stdint.h>
#include <stdio.h>

#include "crm/neon_crm.h"
#include "neon_arch.h"
#include "sdkconfig.h"
#include "wdt/neon_wdt.h"

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#ifndef CONFIG_NEON_MDF_DRIVER_WDT
#error "Watchdog_Reset requires CONFIG_NEON_MDF_DRIVER_WDT=y"
#endif

#define WDT_FEED_ITERATIONS 5U
#define WDT_IRQ_TARGET_COUNT 2U
#define WDT_RESET_PULSE_LEN 16U
#define WDT_UART_FLUSH_POLLS 1000000U

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static volatile uint32_t g_wdt_irq_count;
static volatile uint32_t g_wdt_irq_active;

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static uint32_t wdt_ms_to_ticks(uint32_t ms);
static void wdt_busy_delay_ms(uint32_t ms);
static void wdt_print_reset_source(void);
static void wdt_print_clock_status(void);
static void wdt_run_periodic_feed(void);
static void wdt_run_interrupt_mode(void);
static void wdt_trigger_reset(neon_uart_handle_t *uart);
static void wdt_print_menu(void);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/**
 * @brief Handle the WDT interrupt (IRQ 6) in interrupt-then-reset mode.
 * @details
 * Acknowledges the interrupt and refreshes the counter so the second timeout
 * does not assert a hardware reset during the interrupt-mode test.
 */
void WDT_IRQHandler(void) {
    uint32_t pending = 0U;
    if (g_wdt_irq_active == 0U) {
        return;
    }
    if (neon_wdt_is_interrupt_pending(WDT, &pending) == NEON_OK && pending != 0U) {
        (void)neon_wdt_clear_interrupt(WDT);
        (void)neon_wdt_refresh(WDT);
        ++g_wdt_irq_count;
    }
    neon_dsb();
}

/** @copydoc watchdog_reset_run */
void watchdog_reset_run(neon_uart_handle_t *uart) {
    if (uart == NULL) {
        printf("[FAIL] UART handle is NULL.\n");
        return;
    }

    printf("[WDT] SystemCoreClock=%lu Hz, configured timeout=%u ms.\n", (unsigned long)SystemCoreClock,
           (unsigned int)CONFIG_WATCHDOG_RESET_TIMEOUT_MS);
    wdt_print_reset_source();
    wdt_print_menu();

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
            case '1':
                wdt_run_periodic_feed();
                break;
            case '2':
                wdt_run_interrupt_mode();
                break;
            case '3':
                wdt_trigger_reset(uart);
                break;
            case 's':
            case 'S':
                wdt_print_reset_source();
                break;
            case 'h':
            case '?':
                wdt_print_menu();
                break;
            default:
                printf("[WARN] Unknown key '%c'. Press 1, 2, 3, s, h, or q.\n", (int)key);
                break;
        }
        printf("[MENU] 1=feed | 2=IRQ mode | 3=trigger reset | s=reset source | h=help | q=exit\n");
    }

    printf("[INFO] Watchdog_Reset stopped.\n");
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

/**
 * @brief Convert milliseconds to approximate WDT down-counter ticks.
 * @param[in] ms Duration in milliseconds.
 * @return Non-zero 32-bit tick count.
 */
static uint32_t wdt_ms_to_ticks(uint32_t ms) {
    uint32_t ticks_per_ms = SystemCoreClock / 1000U;
    if (ticks_per_ms == 0U) {
        ticks_per_ms = 1000U;
    }
    if (ms > (0xFFFFFFFFU / ticks_per_ms)) {
        return 0xFFFFFFFFU;
    }
    uint32_t ticks = ticks_per_ms * ms;
    return (ticks != 0U) ? ticks : 1000U;
}

/**
 * @brief Uncalibrated busy delay for periodic feed spacing.
 * @param[in] ms Approximate duration in milliseconds.
 */
static void wdt_busy_delay_ms(uint32_t ms) {
    uint32_t loops_per_ms = SystemCoreClock / 8000U;
    if (loops_per_ms == 0U) {
        loops_per_ms = 100U;
    }
    for (uint32_t i = 0U; i < ms; ++i) {
        for (volatile uint32_t j = loops_per_ms; j != 0U; --j) {
            neon_nop();
        }
    }
}

/**
 * @brief Print latched CRM reset-source flags.
 */
static void wdt_print_reset_source(void) {
    uint32_t src = neon_crm_get_reset_source();
    printf("[CRM] Reset source=0x%08lX (GLOBAL=%u SYSTEM=%u WATCHDOG=%u CPU=%u)\n", (unsigned long)src,
           ((src & NEON_CRM_RESET_SOURCE_GLOBAL) != 0U) ? 1U : 0U,
           ((src & NEON_CRM_RESET_SOURCE_SYSTEM) != 0U) ? 1U : 0U,
           ((src & NEON_CRM_RESET_SOURCE_WATCHDOG) != 0U) ? 1U : 0U,
           ((src & NEON_CRM_RESET_SOURCE_CPU) != 0U) ? 1U : 0U);
}

/**
 * @brief Query and print WDT clock-failure diagnostics (WDT->CLKS).
 */
static void wdt_print_clock_status(void) {
    neon_wdt_clock_status_t clks = {0};
    neon_status_t status = neon_wdt_get_clock_status(WDT, &clks);
    if (status != NEON_OK) {
        printf("[WDT][FAIL] neon_wdt_get_clock_status failed: status=%d\n", (int)status);
        return;
    }
    printf("[WDT] CLKS=0x%08lX (failure=%u addr=0x%02X cmd=%u)\n", (unsigned long)clks.raw_value,
           (unsigned int)clks.clock_failure, (unsigned int)clks.failed_address, (unsigned int)clks.failed_command);
}

/**
 * @brief Run a periodic refresh loop without triggering a reset.
 */
static void wdt_run_periodic_feed(void) {
    neon_wdt_config_t config;
    neon_wdt_get_default_config(&config);
    config.timeout_range = wdt_ms_to_ticks((uint32_t)CONFIG_WATCHDOG_RESET_TIMEOUT_MS);
    config.reset_pulse_length = WDT_RESET_PULSE_LEN;
    config.response = NEON_WDT_RESPONSE_RESET;
    config.pause_on_debug = 1U;

    printf("\n[WDT] Starting periodic feed test (TORR=%lu, pause_on_debug=1)...\n",
           (unsigned long)config.timeout_range);
    neon_status_t status = neon_wdt_init(WDT, &config);
    if (status != NEON_OK) {
        printf("[WDT][FAIL] neon_wdt_init failed: status=%d\n", (int)status);
        return;
    }

    uint32_t feed_interval_ms = (uint32_t)CONFIG_WATCHDOG_RESET_TIMEOUT_MS / 4U;
    if (feed_interval_ms < 25U) {
        feed_interval_ms = 25U;
    }

    uint32_t passed = 1U;
    for (uint32_t i = 0U; i < WDT_FEED_ITERATIONS; ++i) {
        uint32_t before_cnt = 0U;
        uint32_t after_cnt = 0U;
        wdt_busy_delay_ms(feed_interval_ms);
        if (neon_wdt_get_counter(WDT, &before_cnt) != NEON_OK || neon_wdt_refresh(WDT) != NEON_OK ||
            neon_wdt_get_counter(WDT, &after_cnt) != NEON_OK) {
            printf("[WDT][FAIL] Feed iteration %lu failed.\n", (unsigned long)(i + 1U));
            passed = 0U;
            break;
        }
        printf("  [FEED %lu/%u] CCVR before=%lu -> after=%lu\n", (unsigned long)(i + 1U),
               (unsigned int)WDT_FEED_ITERATIONS, (unsigned long)before_cnt, (unsigned long)after_cnt);
    }

    wdt_print_clock_status();
    if (neon_wdt_deinit(WDT) != NEON_OK) {
        printf("[WDT][FAIL] neon_wdt_deinit failed.\n");
        passed = 0U;
    }
    printf("%s\n", (passed != 0U) ? "[WDT][PASS] Periodic feed loop completed without reset."
                                  : "[WDT][FAIL] Periodic feed test failed.");
}

/**
 * @brief Verify interrupt-then-reset mode using WDT_IRQHandler (IRQ 6).
 */
static void wdt_run_interrupt_mode(void) {
    uint32_t saved_primask = neon_irq_save();
    neon_wdt_config_t config;
    neon_wdt_get_default_config(&config);
    /* Use a shorter timeout so two IRQ events complete quickly. */
    uint32_t irq_timeout_ms = (uint32_t)CONFIG_WATCHDOG_RESET_TIMEOUT_MS / 4U;
    if (irq_timeout_ms < 100U) {
        irq_timeout_ms = 100U;
    }
    config.timeout_range = wdt_ms_to_ticks(irq_timeout_ms);
    config.reset_pulse_length = WDT_RESET_PULSE_LEN;
    config.response = NEON_WDT_RESPONSE_INTERRUPT;
    config.pause_on_debug = 1U;

    g_wdt_irq_count = 0U;
    g_wdt_irq_active = 1U;
    NVIC_DisableIRQ(WDT_IRQn);
    NVIC_ClearPendingIRQ(WDT_IRQn);

    neon_status_t status = neon_wdt_init(WDT, &config);
    if (status != NEON_OK) {
        g_wdt_irq_active = 0U;
        neon_irq_restore(saved_primask);
        printf("[WDT][FAIL] neon_wdt_init (IRQ mode) failed: status=%d\n", (int)status);
        return;
    }

    NVIC_ClearPendingIRQ(WDT_IRQn);
    NVIC_EnableIRQ(WDT_IRQn);
    /* BootROM v5 enters the app with PRIMASK=1; unmask IRQs after setup. */
    __enable_irq();

    printf("\n[WDT] Waiting for %u WDT_IRQn (IRQ 6) interrupts (TORR=%lu)...\n", (unsigned int)WDT_IRQ_TARGET_COUNT,
           (unsigned long)config.timeout_range);

    uint32_t last_seen = 0U;
    uint32_t polls = 0U;
    while (g_wdt_irq_count < WDT_IRQ_TARGET_COUNT && polls < (uint32_t)CONFIG_WATCHDOG_RESET_POLL_BUDGET) {
        uint32_t current = g_wdt_irq_count;
        if (current != last_seen) {
            uint32_t counter = 0U;
            (void)neon_wdt_get_counter(WDT, &counter);
            printf("  [WDT IRQ] count=%lu CCVR=%lu\n", (unsigned long)current, (unsigned long)counter);
            last_seen = current;
        }
        ++polls;
    }

    NVIC_DisableIRQ(WDT_IRQn);
    g_wdt_irq_active = 0U;
    NVIC_ClearPendingIRQ(WDT_IRQn);
    wdt_print_clock_status();
    (void)neon_wdt_deinit(WDT);
    neon_irq_restore(saved_primask);

    if (g_wdt_irq_count >= WDT_IRQ_TARGET_COUNT) {
        printf("[WDT][PASS] Observed %lu WDT interrupts and restored cleanly.\n", (unsigned long)g_wdt_irq_count);
    } else {
        printf("[WDT][FAIL] Timed out waiting for WDT interrupts (observed=%lu).\n", (unsigned long)g_wdt_irq_count);
    }
}

/**
 * @brief Optionally arm WDT in direct-reset mode and starve it to trigger a reset.
 * @param[in,out] uart Console UART used for explicit confirmation.
 */
static void wdt_trigger_reset(neon_uart_handle_t *uart) {
    printf("\n[WARN] Triggering a hardware watchdog reset will reboot GT32U2086.\n");
    printf("Press 'y' to confirm, or any other key to cancel: ");
    uint32_t key = 0U;
    while (neon_uart_try_receive(uart, &key) != NEON_OK) {
    }
    printf("%c\n", (int)(key & 0xFFU));
    if (key != 'y' && key != 'Y') {
        printf("[INFO] Watchdog reset cancelled.\n");
        return;
    }

    neon_wdt_config_t config;
    neon_wdt_get_default_config(&config);
    config.timeout_range = wdt_ms_to_ticks(250U);
    config.reset_pulse_length = WDT_RESET_PULSE_LEN;
    config.response = NEON_WDT_RESPONSE_RESET;
    config.pause_on_debug = 1U;

    printf("[WDT] Arming direct reset (~250 ms, pause_on_debug=1) and halting refresh...\n");
    (void)neon_uart_wait_tx_complete(uart, WDT_UART_FLUSH_POLLS);
    if (neon_wdt_init(WDT, &config) != NEON_OK) {
        printf("[WDT][FAIL] Could not arm watchdog reset.\n");
        return;
    }

    for (;;) {
        neon_nop();
    }
}

/**
 * @brief Print the Watchdog_Reset menu.
 */
static void wdt_print_menu(void) {
    printf("\n================= WATCHDOG RESET MENU =================\n");
    printf("  [1] Periodic feed loop (5 refreshes, no reset)\n");
    printf("  [2] Interrupt-then-reset mode (WDT_IRQn / IRQ 6)\n");
    printf("  [3] Trigger intentional hardware watchdog reset\n");
    printf("  [s] Print CRM reset source flags\n");
    printf("  [h] Show menu\n");
    printf("  [q] Exit to gt32u2086:>>\n");
    printf("=======================================================\n");
}
