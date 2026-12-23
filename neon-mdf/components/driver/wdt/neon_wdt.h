/**
 * @file neon_wdt.h
 * @brief Public declarations for watchdog.
 * @details
 * Hardware watchdog driver: timeout range, reset/interrupt response, and refresh.
 * @note Blocking configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral.
 */

#ifndef __NEON_WDT_H__
#define __NEON_WDT_H__

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "neon_types.h"
#include "mcu_device.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef enum {
    NEON_WDT_RESPONSE_RESET = 0,
    NEON_WDT_RESPONSE_INTERRUPT = 1,
} neon_wdt_response_t;

typedef struct {
    uint32_t timeout_range;      /* Raw TORR.TOP (must be non-zero). */
    uint32_t reset_pulse_length; /* CR.RPL, 0..255. */
    neon_wdt_response_t response;
} neon_wdt_config_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill the default configuration for watchdog.
 * @param[out] config Module configuration.
 */
void neon_wdt_get_default_config(neon_wdt_config_t *config);

/**
 * @brief Initialize and start the watchdog.
 * @param[in] instance Peripheral register instance.
 * @param[in] config Module configuration.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_wdt_init(WDT_TypeDef *instance, const neon_wdt_config_t *config);

/**
 * @brief Reset and disable the watchdog peripheral clock.
 * @param[in] instance Peripheral register instance.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_wdt_deinit(WDT_TypeDef *instance);

/**
 * @brief Refresh (kick) the watchdog counter.
 * @param[in] instance Peripheral register instance.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_wdt_refresh(WDT_TypeDef *instance);

/**
 * @brief Read current watchdog counter value.
 * @param[in] instance Peripheral register instance.
 * @param[out] counter Receives the current counter value.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_wdt_get_counter(WDT_TypeDef *instance, uint32_t *counter);

/**
 * @brief Check whether a watchdog interrupt is pending.
 * @param[in] instance Peripheral register instance.
 * @param[out] pending Receives 1 if pending, otherwise 0.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_wdt_is_interrupt_pending(WDT_TypeDef *instance, uint32_t *pending);

/**
 * @brief Acknowledge and clear a pending watchdog interrupt.
 * @param[in] instance Peripheral register instance.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_wdt_clear_interrupt(WDT_TypeDef *instance);

#ifdef __cplusplus
}
#endif
#endif /* __NEON_WDT_H__ */
