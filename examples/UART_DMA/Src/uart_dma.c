/**
 * @file uart_dma.c
 * @brief UART0 TX/RX DMA using fixed patterns and a working main loop.
 * @details
 * UART0 fixed-pattern TX/RX tests with DMA0 and bounded polling.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "uart_dma.h"

#include <stdio.h>

#include "dma/neon_dma.h"
#include "sdkconfig.h"

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#ifndef CONFIG_NEON_MDF_DRIVER_DMA
#error "UART_DMA requires CONFIG_NEON_MDF_DRIVER_DMA=y"
#endif

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc uart_dma_run */
void uart_dma_run(neon_uart_handle_t *uart) {
    static const uint32_t pattern[16] = {'0', '1', '2', '3', '4', '5', '6', '7',
                                         '8', '9', 'A', 'B', 'C', 'D', 'E', 'F'};
    /* GT32U2086 uses word accesses: one UART character per uint32_t, not packed bytes. */
    static uint32_t tx[64];
    static uint32_t rx[16];
    neon_uart_config_t saved;
    neon_uart_config_t config;

    if (uart == NULL || neon_uart_get_instance(uart) != NEON_UART0 || neon_uart_get_config(uart, &saved) != NEON_OK) {
        printf("[FAIL] UART DMA needs UART0.\n");
        return;
    }
    if (neon_uart_wait_tx_complete(uart, CONFIG_UART_DMA_TIMEOUT_POLLS) != NEON_OK) {
        return;
    }
    if (neon_dma_init(DMA0) != NEON_OK) {
        printf("[FAIL] DMA0 is busy or could not be initialized.\n");
        return;
    }

    config = saved;
    config.fifo_state = NEON_UART_FIFO_ENABLE;
    if (neon_uart_set_config(uart, &config) != NEON_OK) {
        goto restore;
    }
    for (uint32_t i = 0U; i < 64U; ++i) {
        tx[i] = pattern[i % 16U];
    }

    printf("[UART DMA] UART0, DMA0 channel 0, request slot %u.\n", (unsigned int)NEON_UART0_DMA_PERIPHERAL_ID);
    printf(" t: TX 64 characters | r: RX 0123456789ABCDEF | q/Ctrl+C: exit\n");
    printf(" Press one key, no Enter. RX waits for all 16 characters or the polling timeout.\n");

    for (;;) {
        uint32_t key = 0U;
        if (neon_uart_try_receive(uart, &key) != NEON_OK) {
            continue;
        }
        if (key == 'q' || key == 'Q' || key == 3U) {
            break;
        }
        if (key != 't' && key != 'r') {
            continue;
        }

        uint32_t receiving = (key == 'r') ? 1U : 0U;
        uint32_t count = (receiving != 0U) ? 16U : 64U;
        uint32_t fifo_address = (uint32_t)(uintptr_t)&uart->instance->RBR_DLL_THR;
        neon_uart_dma_direction_t direction = (receiving != 0U) ? NEON_UART_DMA_RX : NEON_UART_DMA_TX;
        for (uint32_t i = 0U; i < 16U; ++i) {
            rx[i] = 0U;
        }

        neon_dma_transfer_t transfer = {
            .src_addr = (receiving != 0U) ? fifo_address : (uint32_t)(uintptr_t)tx,
            .dst_addr = (receiving != 0U) ? (uint32_t)(uintptr_t)rx : fifo_address,
            .byte_count = count * (uint32_t)sizeof(uint32_t),
            .channel = 0U,
            .direction = (receiving != 0U) ? NEON_DMA_DIR_PERIPH_TO_MEM : NEON_DMA_DIR_MEM_TO_PERIPH,
            .peripheral_slot = NEON_UART0_DMA_PERIPHERAL_ID,
        };

        if (receiving == 0U) {
            printf("[GT32U2086 -> PC] DMA TX 64: <");
        }
        if (neon_uart_wait_tx_complete(uart, CONFIG_UART_DMA_TIMEOUT_POLLS) != NEON_OK) {
            break;
        }
        if (receiving != 0U && neon_uart_clear_rx_fifo(uart) != NEON_OK) {
            break;
        }

        neon_uart_dma_config_t uart_dma_start = {
            .mode = NEON_UART_DMA_SINGLE,
            .burst_length = NEON_UART_DMA_BURST_2,
            .count = count,
        };
        neon_uart_dma_config_t uart_dma_stop = {
            .mode = NEON_UART_DMA_SINGLE,
            .burst_length = NEON_UART_DMA_BURST_2,
            .count = 0U,
        };
        neon_status_t status = neon_uart_configure_dma(uart, direction, &uart_dma_start);
        if (status == NEON_OK) {
            status = neon_dma_start_transfer(DMA0, &transfer);
        }

        uint32_t work = 0U;
        if (status == NEON_OK) {
            /* Arm RX before printing READY; CPU does not read RBR during DMA. */
            if (receiving != 0U) {
                printf("[READY] PC -> GT32U2086: send 0123456789ABCDEF, no Enter.\n");
            }
            do {
                ++work;
                status = neon_dma_poll_channel(DMA0, 0U);
                if (status == NEON_OK) {
                    uint32_t uart_done = 0U;
                    neon_status_t done_status = neon_uart_is_dma_complete(uart, direction, &uart_done);
                    if (done_status != NEON_OK) {
                        status = done_status;
                    } else if (uart_done == 0U) {
                        status = NEON_BUSY;
                    }
                }
            } while (status == NEON_BUSY && work < CONFIG_UART_DMA_TIMEOUT_POLLS);
            if (status == NEON_BUSY) {
                status = NEON_TIMEOUT;
            }
        }

        neon_status_t stopped = neon_uart_configure_dma(uart, direction, &uart_dma_stop);
        if (status != NEON_OK) {
            if (neon_dma_stop_channel(DMA0, 0U, CONFIG_UART_DMA_TIMEOUT_POLLS) != NEON_OK) {
                printf("[FAIL] DMA0 channel 0 stop failed.\n");
                break;
            }
        }
        if (neon_uart_wait_tx_complete(uart, CONFIG_UART_DMA_TIMEOUT_POLLS) != NEON_OK) {
            break;
        }
        if (receiving == 0U) {
            printf(">\n");
        }
        if (status != NEON_OK || stopped != NEON_OK) {
            printf("[FAIL] DMA status=%lu UART status=%lu; main iterations=%lu.\n", (unsigned long)status,
                   (unsigned long)stopped, (unsigned long)work);
            continue;
        }
        if (receiving != 0U) {
            uint32_t matches = 1U;
            printf("[PC -> GT32U2086] RX16: ");
            for (uint32_t i = 0U; i < 16U; ++i) {
                printf("%c", (int)(rx[i] & 0xFFU));
                if (rx[i] != pattern[i]) {
                    matches = 0U;
                }
            }
            printf(" %s\n", (matches != 0U) ? "[PASS]" : "[FAIL] expected 0123456789ABCDEF");
        } else {
            printf("[TX] DMA and UART completed; compare the 64 characters above on PC.\n");
        }
        printf("[MAIN] iterations while DMA active: %lu\n", (unsigned long)work);
    }

restore:
    (void)neon_dma_deinit(DMA0);
    (void)neon_uart_wait_tx_complete(uart, CONFIG_UART_DMA_TIMEOUT_POLLS);
    if (neon_uart_set_config(uart, &saved) != NEON_OK) {
        printf("[FAIL] UART0 restore failed.\n");
    }
}
