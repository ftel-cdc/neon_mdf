/**
 * @file clock_pll_60mhz.h
 * @brief Public declarations for Clock_PLL_60MHz example.
 * @details
 * Demonstrates switching between 20 MHz HSI bypass and 60 MHz PLL using
 * neon_crm_configure_system_clock_hz(), UART0 baud re-synchronization, and
 * TIM0 clock verification.
 */

#ifndef GT32U2086_EXAMPLE_CLOCK_PLL_60MHZ_H
#define GT32U2086_EXAMPLE_CLOCK_PLL_60MHZ_H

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
 * @brief Run the interactive 20 MHz / 60 MHz PLL clock switching example.
 * @param[in,out] uart Initialized console UART handle; ownership remains with the caller.
 */
void clock_pll_60mhz_run(neon_uart_handle_t *uart);

#ifdef __cplusplus
}
#endif

#endif /* GT32U2086_EXAMPLE_CLOCK_PLL_60MHZ_H */
