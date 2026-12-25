/**
 * @file main.c
 * @brief Dual-task FreeRTOS GPIO LED blink example.
 * @details
 * Configures GPIOB pins 0 and 1 (PB0 and PB1, active-high Group A LEDs on
 * jumper J15 on GT32U2086-TEST_0.1, JTAG-safe) as outputs and spawns two
 * periodic FreeRTOS tasks blinking at 200 ms and 500 ms intervals.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "FreeRTOS.h"
#include "task.h"

#include "gpio/neon_gpio.h"
#include "mcu_device.h"
#include "neon_arch.h"

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define LED_INSTANCE GPIOB
#define LED0_PIN NEON_GPIO_PIN_0
#define LED1_PIN NEON_GPIO_PIN_1

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static void blinky_halt(void);
static void freertos_blinky_led0_task(void *pvParameters);
static void freertos_blinky_led1_task(void *pvParameters);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/**
 * @brief Initialize GPIO, create the LED tasks, and start the FreeRTOS scheduler.
 * @return This function does not return under normal operation.
 */
int main(void) {
    neon_gpio_config_t leds_init = {
        .pin = LED0_PIN | LED1_PIN,
        .mode = NEON_GPIO_MODE_OUTPUT,
    };

    if (neon_gpio_init(LED_INSTANCE, &leds_init) != NEON_OK) {
        blinky_halt();
    }

    if (xTaskCreate(freertos_blinky_led0_task, "led0", configMINIMAL_STACK_SIZE, NULL, tskIDLE_PRIORITY + 1U, NULL) !=
        pdPASS) {
        blinky_halt();
    }
    if (xTaskCreate(freertos_blinky_led1_task, "led1", configMINIMAL_STACK_SIZE, NULL, tskIDLE_PRIORITY + 1U, NULL) !=
        pdPASS) {
        blinky_halt();
    }

    vTaskStartScheduler();
    blinky_halt();
    return 0;
}

/**
 * @brief FreeRTOS stack overflow hook.
 * @param[in] xTask Handle of the offending task.
 * @param[in] pcTaskName Name of the offending task.
 * @details
 * Required when configCHECK_FOR_STACK_OVERFLOW == 2 in FreeRTOSConfig.h.
 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

/**
 * @brief Halt execution in a low-power wait loop on fatal startup failure.
 */
static void blinky_halt(void) {
    for (;;) {
        neon_wfi();
    }
}

/**
 * @brief Run the first periodic LED task (200 ms period).
 * @param[in] pvParameters Unused task context.
 */
static void freertos_blinky_led0_task(void *pvParameters) {
    (void)pvParameters;
    for (;;) {
        (void)neon_gpio_toggle_pin(LED_INSTANCE, LED0_PIN);
        vTaskDelay(pdMS_TO_TICKS(200U));
    }
}

/**
 * @brief Run the second periodic LED task (500 ms period).
 * @param[in] pvParameters Unused task context.
 */
static void freertos_blinky_led1_task(void *pvParameters) {
    (void)pvParameters;
    for (;;) {
        (void)neon_gpio_toggle_pin(LED_INSTANCE, LED1_PIN);
        vTaskDelay(pdMS_TO_TICKS(500U));
    }
}
