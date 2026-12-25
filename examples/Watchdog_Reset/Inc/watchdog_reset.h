/**
 * @file watchdog_reset.h
 * @brief Public declarations for Watchdog_Reset example.
 * @details
 * Demonstrates neon_wdt initialization with pause_on_debug, periodic refresh,
 * interrupt-then-reset mode (WDT_IRQHandler), clock-failure diagnostics, and
 * optional hardware watchdog reset trigger.
 */

#ifndef GT32U2086_EXAMPLE_WATCHDOG_RESET_H
#define GT32U2086_EXAMPLE_WATCHDOG_RESET_H

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "uart/neon_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Run the interactive watchdog menu.
 * @param[in,out] uart Initialized console UART handle; ownership remains with the caller.
 */
void watchdog_reset_run(neon_uart_handle_t *uart);

#ifdef __cplusplus
}
#endif

#endif /* GT32U2086_EXAMPLE_WATCHDOG_RESET_H */
