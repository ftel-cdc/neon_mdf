/**
 * @file uart_rx_interrupt.c
 * @brief PC -> UART FIFO -> ISR -> ring buffer -> main -> echo.
 * @details
 * Move bytes from UART0 RX FIFO to a software ring buffer in the ISR.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "uart_rx_interrupt.h"

#include <stdio.h>

#include "neon_arch.h"
#include "sdkconfig.h"

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define RX_BUFFER_SIZE CONFIG_UART_RX_INTERRUPT_RING_BUF_SIZE
#define TX_TIMEOUT CONFIG_UART_RX_INTERRUPT_TX_TIMEOUT_POLLS

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
/* GT32U2086 saves each byte in a 32-bit word. */
static uint32_t g_rx_buffer[RX_BUFFER_SIZE];
static volatile uint32_t g_rx_head;
static volatile uint32_t g_rx_tail;
static volatile uint32_t g_rx_count;
static volatile uint32_t g_stop_requested;
static volatile uint32_t g_main_work;
static neon_uart_handle_t *volatile g_active_uart_handle;

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/**
 * @brief Drain UART0 RX FIFO into the ring buffer and record Ctrl+C.
 */
void USART0_IRQHandler(void) {
    neon_uart_handle_t *uart = g_active_uart_handle;
    if (uart == NULL) {
        return;
    }

    uint32_t value = 0U;
    /* Drain existing bytes in FIFO without waiting for new ones. */
    while (neon_uart_try_receive(uart, &value) == NEON_OK) {
        if (value == 3U) { /* Ctrl+C is always accepted even when the ring is full. */
            g_stop_requested = 1U;
            continue;
        }
        if (g_stop_requested == 0U && g_rx_count < RX_BUFFER_SIZE) {
            g_rx_buffer[g_rx_head] = value;
            g_rx_head = (g_rx_head + 1U) % RX_BUFFER_SIZE;
            ++g_rx_count;
        }
    }
    neon_dsb();
}

/** @copydoc uart_rx_interrupt_run */
void uart_rx_interrupt_run(neon_uart_handle_t *uart) {
    if (uart == NULL) {
        printf("[FAIL] UART handle is NULL.\n");
        return;
    }

    neon_uart_config_t saved_config;
    neon_uart_config_t config;
    if (neon_uart_get_config(uart, &saved_config) != NEON_OK) {
        printf("[FAIL] Could not read current UART configuration.\n");
        return;
    }

    uint32_t saved_irq = neon_irq_save();
    config = saved_config;
    config.fifo_state = NEON_UART_FIFO_ENABLE;

    (void)neon_uart_wait_tx_complete(uart, TX_TIMEOUT);
    NVIC_DisableIRQ(USART0_IRQn);
    if (neon_uart_set_config(uart, &config) != NEON_OK) {
        neon_irq_restore(saved_irq);
        printf("[FAIL] Could not enable UART FIFO mode.\n");
        return;
    }
    (void)neon_uart_clear_rx_fifo(uart);

    g_rx_head = 0U;
    g_rx_tail = 0U;
    g_rx_count = 0U;
    g_stop_requested = 0U;
    g_main_work = 0U;
    g_active_uart_handle = uart;

    if (neon_uart_enable_interrupt(uart, NEON_UART_INTERRUPT_RX_READY | NEON_UART_INTERRUPT_AUTO_CLEAR) != NEON_OK) {
        g_active_uart_handle = NULL;
        (void)neon_uart_set_config(uart, &saved_config);
        neon_irq_restore(saved_irq);
        printf("[FAIL] Could not enable UART RX interrupt.\n");
        return;
    }

    NVIC_ClearPendingIRQ(USART0_IRQn);
    NVIC_EnableIRQ(USART0_IRQn);
    /* BootROM v5 enters the app with PRIMASK=1; unmask global IRQs after setup. */
    __enable_irq();
    printf("[READY] UART RX interrupt. Type to echo; Ctrl+C returns.\n");

    while (g_stop_requested == 0U || g_rx_count != 0U) {
        ++g_main_work;
        uint32_t value = 0U;
        uint32_t has_data = 0U;

        uint32_t key = neon_irq_save();
        if (g_rx_count != 0U) {
            value = g_rx_buffer[g_rx_tail];
            g_rx_tail = (g_rx_tail + 1U) % RX_BUFFER_SIZE;
            --g_rx_count;
            has_data = 1U;
        }
        neon_irq_restore(key);

        if (has_data == 0U) {
            continue;
        }
        int display = (value >= 0x20U && value <= 0x7EU) ? (int)value : '.';
        printf("[PC -> GT32U2086] '%c' (0x%02X)\n", display, (unsigned int)value);
        printf("[GT32U2086 -> PC] ");
        if (neon_uart_transmit(uart, (const uint8_t *)&value, 1U, TX_TIMEOUT) != NEON_OK) {
            printf("<TX FAIL>");
        }
        printf("  (0x%02X)\n", (unsigned int)value);
    }

    NVIC_DisableIRQ(USART0_IRQn);
    (void)neon_uart_disable_interrupt(uart, NEON_UART_INTERRUPT_RX_READY | NEON_UART_INTERRUPT_AUTO_CLEAR);
    g_active_uart_handle = NULL;
    (void)neon_uart_wait_tx_complete(uart, TX_TIMEOUT);
    (void)neon_uart_set_config(uart, &saved_config);
    NVIC_ClearPendingIRQ(USART0_IRQn);
    neon_irq_restore(saved_irq);
    printf("\n[INFO] UART RX interrupt stopped.\n");
}
