/**
 * @file neon_syscsr.h
 * @brief Public declarations for SYSCSR.
 * @details
 * NEON_SYSCSR - HAL for GT32U2086 System Control and Status Registers.
 *
 * SYSCSR is a single block in the SoC, so the API does not accept instance pointers.
 * Internal pinmux/pad helpers are exposed to sibling drivers via neon_syscsr_internal.h.
 * @note Blocking polling/configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral;
 * timeout_polls values are polling budgets, not milliseconds, where applicable.
 */

#ifndef __NEON_SYSCSR_H__
#define __NEON_SYSCSR_H__

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "neon_arch.h"
#include "neon_types.h"
#include "mcu_device.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define NEON_SYSCSR_DEFAULT_WIC_TIMEOUT 100000UL

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef struct {
    neon_field16_t major;
    neon_field16_t minor;
    uint32_t raw_value;
} neon_syscsr_version_t;

/**
 * @brief 3-bit boot mode decoded from STATUS {MODE_1, MODE_0, BOOT} (TRM Table 3-12).
 */
typedef enum {
    NEON_SYSCSR_BOOT_MODE_NORMAL = 0U,
    NEON_SYSCSR_BOOT_MODE_BOOT_USART = 4U,
    NEON_SYSCSR_BOOT_MODE_BOOT_QSPI = 5U,
    NEON_SYSCSR_BOOT_MODE_QSPI_XIP = 7U,
} neon_syscsr_boot_mode_t;

typedef struct {
    neon_field8_t boot_pin;
    neon_field8_t mode0_pin;
    neon_field8_t mode1_pin;
    neon_field8_t test_mode_pin;
    neon_field8_t test_mode_select_pin;
    neon_syscsr_boot_mode_t mode; /* 3-bit value: (MODE_1 << 2) | (MODE_0 << 1) | BOOT. */
    uint32_t raw_value;
} neon_syscsr_boot_config_t;

typedef enum {
    NEON_SYSCSR_EDGE_LEFT = 0,
    NEON_SYSCSR_EDGE_BOTTOM = 1,
    NEON_SYSCSR_EDGE_RIGHT = 2,
    NEON_SYSCSR_EDGE_TOP = 3,
} neon_syscsr_edge_t;

typedef enum {
    NEON_SYSCSR_COARSE_DRIVE_LOW = 0,
    NEON_SYSCSR_COARSE_DRIVE_HIGH = 1,
} neon_syscsr_coarse_drive_t;

typedef struct {
    neon_field8_t debug_watchdog_freeze;
    neon_field8_t wic_request;
    neon_field8_t wic_acknowledge;
    neon_field8_t wakeup;
    neon_field8_t wic_sense;
    neon_field8_t sleep_hold_requested;
    neon_field8_t sleep_hold_acknowledge;
    neon_field8_t sleeping;
    neon_field8_t sleep_deep;
    neon_field8_t tx_event;
    neon_field8_t system_reset_request;
    neon_field8_t lockup;
    uint32_t raw_value;
} neon_syscsr_cpu_status_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Read SYSCSR hardware version.
 * @param[out] version Destination for version fields.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_syscsr_get_version(neon_syscsr_version_t *version);

/**
 * @brief Read latched boot strap pins and decoded 3-bit boot mode.
 * @param[out] config Destination for boot configuration snapshot.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_syscsr_get_boot_config(neon_syscsr_boot_config_t *config);

/**
 * @brief Read decoded 3-bit boot mode {MODE_1, MODE_0, BOOT} (TRM Table 3-12).
 * @return Decoded boot mode code.
 */
neon_syscsr_boot_mode_t neon_syscsr_get_boot_mode(void);

/**
 * @brief Read processor sleep, wake-up, and debug status from CPU_CTRL.
 * @param[out] status Destination for the status snapshot.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_syscsr_get_cpu_status(neon_syscsr_cpu_status_t *status);

/**
 * @brief Set the 10-ms SysTick calibration value in CPU_SYSTICK.TENMS.
 * @param[in] ten_ms_ticks 24-bit calibration tick count.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_syscsr_set_sys_tick_calibration(uint32_t ten_ms_ticks);

/**
 * @brief Read the 10-ms SysTick calibration value from CPU_SYSTICK.TENMS.
 * @return Current 24-bit TENMS value.
 */
uint32_t neon_syscsr_get_sys_tick_calibration(void);

/**
 * @brief Enable or disable watchdog freeze while the CPU is halted in debug.
 * @param[in] enable 1 to freeze watchdog in debug, 0 to disable.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_syscsr_set_debug_watchdog_freeze(uint8_t enable);

/**
 * @brief Set or clear CPU_CTRL.WICENREQ.
 * @param[in] enable 1 to request WIC enable, 0 to clear request.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_syscsr_set_wic_request(uint8_t enable);

/**
 * @brief Assert or release the active-low CPU_CTRL.SLEEPHOLDREQN handshake.
 * @param[in] hold 1 to assert sleep hold (writes 0), 0 to release (writes 1).
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_syscsr_set_sleep_hold(uint8_t hold);

/**
 * @brief Enter Standby via WIC handshake (WICENREQ/WICENACK) and WFI (TRM §3.4.13, §3.4.17).
 * @param[in] wic_timeout_polls Polling budget while waiting for WICENACK; 0 checks once.
 * @return NEON_OK after waking from Standby, or NEON_TIMEOUT if WICENACK did not assert.
 * @details
 * Configure and enable at least one Standby wake-up source (GPIOA via EXTI0_Wakeup_IRQn,
 * TIM0, RTC, UART0, or debug port) before calling. Clears WICENREQ upon wake-up.
 */
neon_status_t neon_syscsr_enter_standby(uint32_t wic_timeout_polls);

/**
 * @brief Set coarse drive strength (PAD_CTRL1.DS) for bonded GPIO pins with pad controls.
 * @param[in] gpio GPIO port instance (GPIOA..GPIOF).
 * @param[in] pin_mask Bitmask of bonded pins on @p gpio.
 * @param[in] drive Coarse drive selection (low or high).
 * @return NEON_OK on success, NEON_NOT_SUPPORTED if any selected pin lacks PAD_CTRL1,
 *         or NEON_INVALID_PARAM.
 */
neon_status_t neon_syscsr_set_gpio_coarse_drive(GPIO_TypeDef *gpio, uint32_t pin_mask,
                                                neon_syscsr_coarse_drive_t drive);

/**
 * @brief Read coarse drive strength (PAD_CTRL1.DS) for a single bonded GPIO pin.
 * @param[in] gpio GPIO port instance (GPIOA..GPIOF).
 * @param[in] pin_mask Single-bit pin mask on @p gpio.
 * @param[out] drive Receives the pin's coarse drive setting.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED if the pin lacks PAD_CTRL1,
 *         or NEON_INVALID_PARAM.
 */
neon_status_t neon_syscsr_get_gpio_coarse_drive(GPIO_TypeDef *gpio, uint32_t pin_mask,
                                                neon_syscsr_coarse_drive_t *drive);

/**
 * @brief Select or deselect the SYS_CTRL.JTAGMUX_SEL debug path.
 * @note TRM §3.4.10 / SYS_CTRL (p. 138): keep the reset value in normal operation.
 * @param[in] enable 1 to enable JTAG mux selection, 0 to clear.
 * @return NEON_OK on success, NEON_LOCKED if blocked by hardware, or NEON_INVALID_PARAM.
 */
neon_status_t neon_syscsr_set_jtag_mux(uint8_t enable);

/**
 * @brief Check whether SYS_CTRL.JTAGMUX_SEL is set.
 * @return 1 if set, 0 otherwise.
 */
uint8_t neon_syscsr_is_jtag_mux_enabled(void);

/**
 * @brief Request a subsystem software reset and reinitialize Flash from SRAM.
 * @return NEON_OK on success, or NEON_TIMEOUT.
 */
neon_status_t neon_syscsr_request_subsystem_reset(void);

/**
 * @brief Request a global system reset; this function does not return.
 */
NEON_NORETURN void neon_syscsr_request_global_reset(void);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_SYSCSR_H__ */
