/**
 * @file main.c
 * @brief Minimal bare-metal GPIO LED blink example.
 * @details
 * Configures GPIOB pin 0 (PB0, active-high Group A LED on jumper J15 on
 * GT32U2086-TEST_0.1, JTAG-safe) as an output and toggles it periodically using
 * a Kconfig-controlled busy-wait delay loop.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "gpio/neon_gpio.h"
#include "mcu_device.h"
#include "neon_arch.h"
#include "sdkconfig.h"

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define LED_INSTANCE GPIOB
#define LED_PIN NEON_GPIO_PIN_0

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static void blinky_delay_busy(volatile uint32_t count);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/**
 * @brief Initialize GPIO and run the periodic LED blink loop.
 * @return This function does not return under normal operation.
 */
int main(void) {
    neon_gpio_config_t led_init = {
        .pin = LED_PIN,
        .mode = NEON_GPIO_MODE_OUTPUT,
    };

    if (neon_gpio_init(LED_INSTANCE, &led_init) != NEON_OK) {
        for (;;) {
            neon_wfi();
        }
    }

    for (;;) {
        (void)neon_gpio_toggle_pin(LED_INSTANCE, LED_PIN);
        blinky_delay_busy(CONFIG_BLINKY_DELAY_LOOPS);
    }
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

/**
 * @brief Delay using an uncalibrated busy-wait loop.
 * @param[in] count Number of loop iterations.
 */
static void blinky_delay_busy(volatile uint32_t count) {
    while (count > 0U) {
        --count;
        neon_nop();
    }
}
