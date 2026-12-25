/**
 * @file main.c
 * @brief FreeRTOS application entry point for __APP_NAME__.
 * @details
 * Spawns a single FreeRTOS task that prints a heartbeat message every second.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"

#include "mcu_device.h"
#include "neon_arch.h"

#define MAIN_TASK_STACK_WORDS 384U

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static void main_task(void *pvParameters);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/**
 * @brief Create the main FreeRTOS task and start the scheduler.
 * @return This function does not return under normal operation.
 */
int main(void) {
    if (xTaskCreate(main_task, "main", MAIN_TASK_STACK_WORDS, NULL, tskIDLE_PRIORITY + 1U, NULL) == pdPASS) {
        vTaskStartScheduler();
    }

    for (;;) {
        neon_wfi();
    }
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
 * @brief Run the periodic application heartbeat task.
 * @param[in] pvParameters Unused task context.
 */
static void main_task(void *pvParameters) {
    (void)pvParameters;
    for (;;) {
        printf("__APP_NAME__ is running\n");
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
}
