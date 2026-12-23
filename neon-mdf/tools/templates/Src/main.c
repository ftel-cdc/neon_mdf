/**
 * @file main.c
 * @brief Bare-metal application entry point for __APP_NAME__.
 * @details
 * Prints a periodic heartbeat message over the default console UART.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include <stdint.h>
#include <stdio.h>

#include "neon_arch.h"

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static void delay_busy(volatile uint32_t count);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/**
 * @brief Initialize the application and run its main loop.
 * @return This function does not return under normal operation.
 */
int main(void) {
    for (;;) {
        printf("__APP_NAME__ is running\n");
        delay_busy(2000000U);
    }
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

/**
 * @brief Delay using an uncalibrated busy-wait loop.
 * @param[in] count Number of loop iterations.
 */
static void delay_busy(volatile uint32_t count) {
    while (count > 0U) {
        --count;
        neon_nop();
    }
}
