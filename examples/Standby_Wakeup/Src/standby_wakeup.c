/**
 * @file standby_wakeup.c
 * @brief Standby entry and wake-up demonstration via TIM0, RTC alarm, or GPIOA.
 * @details
 * Uses neon_syscsr_enter_standby() (WICENREQ/WICENACK + WFI) with selectable
 * wake-up sources per TRM §3.4.11:
 * - TIM0 (TIM0_IRQn, IRQ 1) via neon_tim_enable_standby_wakeup()
 * - RTC Alarm 0 (RTC_IRQn, IRQ 2)
 * - GPIOA PA7 (EXTI0_Wakeup_IRQn, IRQ 4, pin 17, JTAG-safe) via neon_gpio_enable_standby_wakeup()
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "standby_wakeup.h"

#include <stdint.h>
#include <stdio.h>

#include "crm/neon_crm.h"
#include "gpio/neon_gpio.h"
#include "neon_arch.h"
#include "rtc/neon_rtc.h"
#include "sdkconfig.h"
#include "syscsr/neon_syscsr.h"
#include "tim/neon_tim.h"

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#if !defined(CONFIG_NEON_MDF_DRIVER_TIM) || !defined(CONFIG_NEON_MDF_DRIVER_RTC)
#error "Standby_Wakeup requires CONFIG_NEON_MDF_DRIVER_TIM=y and CONFIG_NEON_MDF_DRIVER_RTC=y"
#endif

#define STANDBY_WAKEUP_NONE 0U
#define STANDBY_WAKEUP_TIM0 1U
#define STANDBY_WAKEUP_RTC 2U
#define STANDBY_WAKEUP_GPIOA 3U

/* PA7 (pin 17) is JTAG-safe (PA0..PA4 are JTAG, PA5..PA6 are I2C0 EEPROM). */
#define STANDBY_GPIOA_PIN NEON_GPIO_PIN_7
#define STANDBY_UART_FLUSH_POLLS 1000000U

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static volatile uint32_t g_last_wakeup_source;
static volatile uint32_t g_wakeup_count;

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static void standby_print_cpu_status(void);
static void standby_wake_by_tim0(neon_uart_handle_t *uart);
static void standby_wake_by_rtc(neon_uart_handle_t *uart);
static void standby_wake_by_gpioa(neon_uart_handle_t *uart);
static void standby_print_menu(void);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/**
 * @brief Handle TIM0 Standby wake-up interrupt (IRQ 1).
 * @details
 * Disables TIM0 CH0 interrupt and stops counting immediately so the live
 * level-sensitive UPDATE flag clears cleanly.
 */
void TIM0_IRQHandler(void) {
    uint32_t pending = 0U;
    if (neon_tim_get_pending_interrupts(TIM0, NEON_TIM_CHANNEL_0, &pending) == NEON_OK &&
        (pending & NEON_TIM_FLAG_UPDATE) != 0U) {
        (void)neon_tim_disable_interrupt(TIM0, NEON_TIM_CHANNEL_0, NEON_TIM_INTERRUPT_ALL);
        (void)neon_tim_stop(TIM0, NEON_TIM_CHANNEL_0);
        g_last_wakeup_source = STANDBY_WAKEUP_TIM0;
        ++g_wakeup_count;
    }
    neon_dsb();
}

/**
 * @brief Handle RTC Alarm Standby wake-up interrupt (IRQ 2).
 * @details
 * Masks RTC_IRQn in the ISR; thread context disables the alarm with CDC sync
 * immediately upon waking from neon_syscsr_enter_standby().
 */
void RTC_IRQHandler(void) {
    NVIC_DisableIRQ(RTC_IRQn);
    g_last_wakeup_source = STANDBY_WAKEUP_RTC;
    ++g_wakeup_count;
    neon_dsb();
}

/**
 * @brief Handle GPIOA Standby wake-up interrupt (EXTI0_Wakeup_IRQn, IRQ 4).
 */
void EXTI0_Wakeup_IRQHandler(void) {
    uint32_t pending = 0U;
    if (neon_gpio_get_interrupt_status(GPIOA, &pending) == NEON_OK && (pending & STANDBY_GPIOA_PIN) != 0U) {
        (void)neon_gpio_clear_interrupt(GPIOA, STANDBY_GPIOA_PIN);
        g_last_wakeup_source = STANDBY_WAKEUP_GPIOA;
        ++g_wakeup_count;
    }
    neon_dsb();
}

/** @copydoc standby_wakeup_run */
void standby_wakeup_run(neon_uart_handle_t *uart) {
    if (uart == NULL) {
        printf("[FAIL] UART handle is NULL.\n");
        return;
    }

    standby_print_cpu_status();
    standby_print_menu();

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
                standby_wake_by_tim0(uart);
                break;
            case '2':
                standby_wake_by_rtc(uart);
                break;
            case '3':
                standby_wake_by_gpioa(uart);
                break;
            case 's':
            case 'S':
                standby_print_cpu_status();
                break;
            case 'h':
            case '?':
                standby_print_menu();
                break;
            default:
                printf("[WARN] Unknown key '%c'. Press 1, 2, 3, s, h, or q.\n", (int)key);
                break;
        }
        printf("[MENU] 1=TIM0 wake | 2=RTC wake | 3=GPIOA(PA7) wake | s=status | h=help | q=exit\n");
    }

    printf("[INFO] Standby_Wakeup stopped.\n");
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

/**
 * @brief Print SYSCSR boot mode and CPU sleep/WIC status.
 */
static void standby_print_cpu_status(void) {
    neon_syscsr_cpu_status_t cpu = {0};
    neon_syscsr_boot_mode_t boot_mode = neon_syscsr_get_boot_mode();
    if (neon_syscsr_get_cpu_status(&cpu) != NEON_OK) {
        printf("[SYSCSR][FAIL] Could not read CPU status.\n");
        return;
    }
    printf("[SYSCSR] boot_mode=%u CPU_CTRL=0x%08lX (WIC_REQ=%u WIC_ACK=%u WAKEUP=%u SLEEPDEEP=%u)\n",
           (unsigned int)boot_mode, (unsigned long)cpu.raw_value, (unsigned int)cpu.wic_request,
           (unsigned int)cpu.wic_acknowledge, (unsigned int)cpu.wakeup, (unsigned int)cpu.sleep_deep);
}

/**
 * @brief Enter Standby and wake up using TIM0 CH0 UPDATE interrupt (IRQ 1).
 * @param[in,out] uart Console UART handle flushed prior to Standby.
 */
static void standby_wake_by_tim0(neon_uart_handle_t *uart) {
    if (SystemCoreClock < 1000U) {
        printf("[TIM0][FAIL] SystemCoreClock=%lu Hz is too low for 1 kHz tick.\n", (unsigned long)SystemCoreClock);
        return;
    }

    uint32_t saved_primask = neon_irq_save();
    g_last_wakeup_source = STANDBY_WAKEUP_NONE;
    NVIC_DisableIRQ(TIM0_IRQn);
    NVIC_ClearPendingIRQ(TIM0_IRQn);

    neon_tim_config_t tim_cfg;
    neon_tim_get_default_config(&tim_cfg);
    tim_cfg.prescaler = (SystemCoreClock / 1000U) - 1U;
    tim_cfg.auto_reload = (uint32_t)CONFIG_STANDBY_WAKEUP_TIM0_DELAY_MS - 1U;
    tim_cfg.counter_mode = NEON_TIM_COUNTERMODE_DOWN;
    tim_cfg.auto_reload_mode = NEON_TIM_AUTORELOAD_ENABLE;

    /* Reset TIM0 via CRM so read-only CNT_CH0/STT_CH0 do not carry over from a prior wake-up. */
    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_TIMER0);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_TIMER0);
    }
    if (status == NEON_OK) {
        status = neon_tim_init(TIM0, NEON_TIM_CHANNEL_0, &tim_cfg);
    }
    if (status == NEON_OK) {
        status = neon_tim_enable_standby_wakeup(TIM0, NEON_TIM_CHANNEL_0, NEON_TIM_INTERRUPT_UPDATE);
    }
    if (status != NEON_OK) {
        (void)neon_tim_deinit(TIM0, NEON_TIM_CHANNEL_0);
        neon_irq_restore(saved_primask);
        printf("[TIM0][FAIL] Standby wake-up setup failed: status=%d\n", (int)status);
        return;
    }

    printf("\n[STANDBY] Entering Standby; TIM0 (IRQ 1) will wake in ~%u ms...\n",
           (unsigned int)CONFIG_STANDBY_WAKEUP_TIM0_DELAY_MS);
    (void)neon_uart_wait_tx_complete(uart, STANDBY_UART_FLUSH_POLLS);

    status = neon_tim_start(TIM0, NEON_TIM_CHANNEL_0);
    if (status == NEON_OK) {
        NVIC_ClearPendingIRQ(TIM0_IRQn);
        /* BootROM v5 enters the app with PRIMASK=1; unmask global IRQs before Standby WFI. */
        __enable_irq();
        status = neon_syscsr_enter_standby(NEON_SYSCSR_DEFAULT_WIC_TIMEOUT);
    }

    NVIC_DisableIRQ(TIM0_IRQn);
    (void)neon_tim_stop(TIM0, NEON_TIM_CHANNEL_0);
    (void)neon_tim_disable_interrupt(TIM0, NEON_TIM_CHANNEL_0, NEON_TIM_INTERRUPT_ALL);
    NVIC_ClearPendingIRQ(TIM0_IRQn);
    (void)neon_tim_deinit(TIM0, NEON_TIM_CHANNEL_0);
    neon_irq_restore(saved_primask);

    if (status == NEON_OK && g_last_wakeup_source == STANDBY_WAKEUP_TIM0) {
        printf("[WAKE][PASS] Woke from Standby via TIM0 (total wakeups=%lu).\n", (unsigned long)g_wakeup_count);
    } else {
        printf("[WAKE][FAIL] Standby exit status=%d source=%lu.\n", (int)status, (unsigned long)g_last_wakeup_source);
    }
    standby_print_cpu_status();
}

/**
 * @brief Enter Standby and wake up using RTC Alarm 0 (IRQ 2).
 * @param[in,out] uart Console UART handle flushed prior to Standby.
 */
static void standby_wake_by_rtc(neon_uart_handle_t *uart) {
    uint32_t saved_primask = neon_irq_save();
    g_last_wakeup_source = STANDBY_WAKEUP_NONE;
    NVIC_DisableIRQ(RTC_IRQn);
    NVIC_ClearPendingIRQ(RTC_IRQn);

    neon_rtc_config_t rtc_cfg;
    neon_rtc_get_default_config(&rtc_cfg);
    neon_status_t status = neon_rtc_init(RTC, &rtc_cfg);

    const neon_rtc_time_t start_time = {.hour = 0U, .minute = 0U, .second = 0U};
    const neon_rtc_alarm_config_t alarm_cfg = {
        .hour = 0U,
        .minute = 0U,
        .second = (uint8_t)CONFIG_STANDBY_WAKEUP_RTC_DELAY_SEC,
        .enable = 1U,
    };

    if (status == NEON_OK) {
        status = neon_rtc_set_time(RTC, &start_time);
    }
    if (status == NEON_OK) {
        status = neon_rtc_set_alarm_duration(RTC, 1U);
    }
    if (status == NEON_OK) {
        status = neon_rtc_set_alarm(RTC, NEON_RTC_ALARM_0, &alarm_cfg);
    }
    if (status != NEON_OK) {
        (void)neon_rtc_deinit(RTC);
        neon_irq_restore(saved_primask);
        printf("[RTC][FAIL] Standby alarm setup failed: status=%d\n", (int)status);
        return;
    }

    printf("\n[STANDBY] Entering Standby; RTC Alarm 0 (IRQ 2) will wake in ~%u s...\n",
           (unsigned int)CONFIG_STANDBY_WAKEUP_RTC_DELAY_SEC);
    (void)neon_uart_wait_tx_complete(uart, STANDBY_UART_FLUSH_POLLS);

    NVIC_ClearPendingIRQ(RTC_IRQn);
    NVIC_EnableIRQ(RTC_IRQn);
    __enable_irq();
    status = neon_syscsr_enter_standby(NEON_SYSCSR_DEFAULT_WIC_TIMEOUT);

    NVIC_DisableIRQ(RTC_IRQn);
    (void)neon_rtc_disable_alarm(RTC, NEON_RTC_ALARM_0);
    NVIC_ClearPendingIRQ(RTC_IRQn);
    neon_rtc_time_t wake_time = {0};
    (void)neon_rtc_get_time(RTC, &wake_time);
    (void)neon_rtc_deinit(RTC);
    neon_irq_restore(saved_primask);

    if (status == NEON_OK && g_last_wakeup_source == STANDBY_WAKEUP_RTC) {
        printf("[WAKE][PASS] Woke from Standby via RTC Alarm at %02lu:%02lu:%02lu.%02lu (total wakeups=%lu).\n",
               (unsigned long)wake_time.hour, (unsigned long)wake_time.minute, (unsigned long)wake_time.second,
               (unsigned long)wake_time.hundredths, (unsigned long)g_wakeup_count);
    } else {
        printf("[WAKE][FAIL] Standby exit status=%d source=%lu.\n", (int)status, (unsigned long)g_last_wakeup_source);
    }
    standby_print_cpu_status();
}

/**
 * @brief Enter Standby and wake up using GPIOA PA7 (EXTI0_Wakeup_IRQn, IRQ 4).
 * @param[in,out] uart Console UART handle flushed prior to Standby.
 */
static void standby_wake_by_gpioa(neon_uart_handle_t *uart) {
    uint32_t saved_primask = neon_irq_save();
    g_last_wakeup_source = STANDBY_WAKEUP_NONE;
    NVIC_DisableIRQ(EXTI0_Wakeup_IRQn);
    NVIC_ClearPendingIRQ(EXTI0_Wakeup_IRQn);

    /* PA7 (pin 17) is on selector 21 (no internal PAD_CTRL pull resistor); use external pull/edge. */
    neon_gpio_config_t gpio_cfg;
    neon_gpio_get_default_config(&gpio_cfg);
    gpio_cfg.pin = STANDBY_GPIOA_PIN;
    gpio_cfg.mode = NEON_GPIO_MODE_INPUT;
    gpio_cfg.pull = NEON_GPIO_PULL_NONE;
    gpio_cfg.input_sync = NEON_GPIO_INPUT_SYNC_ENABLE;

    neon_status_t status = neon_gpio_init(GPIOA, &gpio_cfg);
    if (status == NEON_OK) {
        (void)neon_gpio_clear_interrupt(GPIOA, STANDBY_GPIOA_PIN);
        status = neon_gpio_enable_standby_wakeup(GPIOA, STANDBY_GPIOA_PIN);
    }
    if (status != NEON_OK) {
        (void)neon_gpio_deinit(GPIOA, STANDBY_GPIOA_PIN);
        neon_irq_restore(saved_primask);
        printf("[GPIOA][FAIL] Standby wake-up setup failed: status=%d\n", (int)status);
        return;
    }

    printf("\n[STANDBY] Entering Standby; apply a rising edge on PA7 (pin 17, EXTI0_Wakeup_IRQn IRQ 4) to wake...\n");
    (void)neon_uart_wait_tx_complete(uart, STANDBY_UART_FLUSH_POLLS);

    NVIC_ClearPendingIRQ(EXTI0_Wakeup_IRQn);
    __enable_irq();
    status = neon_syscsr_enter_standby(NEON_SYSCSR_DEFAULT_WIC_TIMEOUT);

    (void)neon_gpio_disable_standby_wakeup(GPIOA, STANDBY_GPIOA_PIN);
    (void)neon_gpio_clear_interrupt(GPIOA, STANDBY_GPIOA_PIN);
    NVIC_ClearPendingIRQ(EXTI0_Wakeup_IRQn);
    (void)neon_gpio_deinit(GPIOA, STANDBY_GPIOA_PIN);
    neon_irq_restore(saved_primask);

    if (status == NEON_OK && g_last_wakeup_source == STANDBY_WAKEUP_GPIOA) {
        printf("[WAKE][PASS] Woke from Standby via GPIOA PA7 (total wakeups=%lu).\n", (unsigned long)g_wakeup_count);
    } else {
        printf("[WAKE][FAIL] Standby exit status=%d source=%lu.\n", (int)status, (unsigned long)g_last_wakeup_source);
    }
    standby_print_cpu_status();
}

/**
 * @brief Print the Standby_Wakeup menu.
 */
static void standby_print_menu(void) {
    printf("\n================= STANDBY WAKE-UP MENU =================\n");
    printf("  [1] Enter Standby -> wake via TIM0 (IRQ 1, ~%u ms)\n",
           (unsigned int)CONFIG_STANDBY_WAKEUP_TIM0_DELAY_MS);
    printf("  [2] Enter Standby -> wake via RTC Alarm 0 (IRQ 2, ~%u s)\n",
           (unsigned int)CONFIG_STANDBY_WAKEUP_RTC_DELAY_SEC);
    printf("  [3] Enter Standby -> wake via GPIOA PA7 (IRQ 4, pin 17, JTAG-safe)\n");
    printf("  [s] Print SYSCSR boot mode and CPU sleep/WIC status\n");
    printf("  [h] Show menu\n");
    printf("  [q] Exit to gt32u2086:>>\n");
    printf("========================================================\n");
}
