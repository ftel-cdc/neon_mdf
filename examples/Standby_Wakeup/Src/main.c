/**
 * @file main.c
 * @brief UART terminal entry point for Standby_Wakeup.
 * @details
 * Initialize the UART console and run Standby_Wakeup when r is pressed.
 * Enter starts a new line and prints the gt32u2086:>> prompt.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include <stdio.h>
#include "console/neon_console.h"
#include "mcu_device.h"
#include "standby_wakeup.h"

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/**
 * @brief Initialize the UART console and dispatch the example.
 * @return This function does not return.
 */
int main(void) {
    printf("\nGT32U2086 Standby_Wakeup\n");
    neon_uart_handle_t *uart = neon_console_get_uart();
    if (uart == NULL) {
        printf("[FAIL] UART0 initialization failed.\n");
        for (;;) {
            __WFI();
        }
    }

    printf("Press r to run Standby_Wakeup (no Enter).\n");
    printf("gt32u2086:>> ");
    uint32_t skip_lf = 0U;
    for (;;) {
        uint32_t key = 0U;
        if (neon_uart_try_receive(uart, &key) != NEON_OK) {
            continue;
        }
        /* Treat CRLF as one Enter; CR and LF also work on their own. */
        if (key == '\n' && skip_lf != 0U) {
            skip_lf = 0U;
            continue;
        }
        skip_lf = (key == '\r') ? 1U : 0U;
        if (key == '\r' || key == '\n') {
            printf("\ngt32u2086:>> ");
            continue;
        }
        if (key == 'r') {
            printf("r\n");
            printf("[RUN] Standby_Wakeup\n");
            standby_wakeup_run(uart);
            printf("gt32u2086:>> ");
        }
    }
}
