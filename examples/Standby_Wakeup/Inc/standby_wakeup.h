/**
 * @file standby_wakeup.h
 * @brief Public declarations for Standby_Wakeup example.
 * @details
 * Demonstrates entering Standby mode via neon_syscsr_enter_standby() with
 * selectable wake-up sources: TIM0 (IRQ 1), RTC alarm (IRQ 2), or GPIOA
 * (EXTI0_Wakeup_IRQn, IRQ 4 on JTAG-safe PA7).
 */

#ifndef GT32U2086_EXAMPLE_STANDBY_WAKEUP_H
#define GT32U2086_EXAMPLE_STANDBY_WAKEUP_H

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
 * @brief Run the interactive Standby wake-up menu.
 * @param[in,out] uart Initialized console UART handle; ownership remains with the caller.
 */
void standby_wakeup_run(neon_uart_handle_t *uart);

#ifdef __cplusplus
}
#endif

#endif /* GT32U2086_EXAMPLE_STANDBY_WAKEUP_H */
