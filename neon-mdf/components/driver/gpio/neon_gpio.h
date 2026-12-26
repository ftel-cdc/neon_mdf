/**
 * @file neon_gpio.h
 * @brief Public declarations for GPIO.
 * @details
 * NEON GPIO - HAL GPIO driver for GT32U2086 (38 bonded GPIOs on 80-QFN Base/Testchip:
 * GPIOA[7:0], GPIOB[7:0], GPIOC[7:0], GPIOD[7:0], GPIOE[0,1,2,4], GPIOF[2,3]).
 *
 * The API uses logical pin concepts (direction, pull, drive, slew, Schmitt, sync, IRQ).
 * neon_gpio_init() configures both GPIO registers and the SYSCSR pinmux/pad backend.
 * @note Blocking polling/configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral.
 */

#ifndef __NEON_GPIO_H__
#define __NEON_GPIO_H__

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "neon_types.h"
#include "mcu_device.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define NEON_GPIO_PIN_0 (1UL << 0U)
#define NEON_GPIO_PIN_1 (1UL << 1U)
#define NEON_GPIO_PIN_2 (1UL << 2U)
#define NEON_GPIO_PIN_3 (1UL << 3U)
#define NEON_GPIO_PIN_4 (1UL << 4U)
#define NEON_GPIO_PIN_5 (1UL << 5U)
#define NEON_GPIO_PIN_6 (1UL << 6U)
#define NEON_GPIO_PIN_7 (1UL << 7U)

/* All 8 pins on full ports (GPIOA..GPIOD). GPIOE bonds 0,1,2,4; GPIOF bonds 2,3. */
#define NEON_GPIO_PIN_ALL (0xFFUL)
#define NEON_GPIOE_BONDED_MASK (NEON_GPIO_PIN_0 | NEON_GPIO_PIN_1 | NEON_GPIO_PIN_2 | NEON_GPIO_PIN_4)
#define NEON_GPIOF_BONDED_MASK (NEON_GPIO_PIN_2 | NEON_GPIO_PIN_3)

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef enum {
    NEON_GPIO_MODE_INPUT = 0,
    NEON_GPIO_MODE_OUTPUT = 1,
} neon_gpio_mode_t;

typedef enum {
    NEON_GPIO_PULL_NONE = 0,
    NEON_GPIO_PULL_UP = 1,
    NEON_GPIO_PULL_DOWN = 2,
} neon_gpio_pull_t;

typedef enum {
    NEON_GPIO_SPEED_LOW = 0,
    NEON_GPIO_SPEED_MEDIUM = 1,
    NEON_GPIO_SPEED_HIGH = 2,
    NEON_GPIO_SPEED_VERY_HIGH = 3,
} neon_gpio_speed_t;

typedef enum {
    NEON_GPIO_SCHMITT_DISABLE = 0,
    NEON_GPIO_SCHMITT_ENABLE = 1,
} neon_gpio_schmitt_t;

typedef enum {
    NEON_GPIO_SLEW_SLOW = 0,
    NEON_GPIO_SLEW_FAST = 1,
} neon_gpio_slew_rate_t;

typedef enum {
    NEON_GPIO_INPUT_SYNC_DIRECT = 0,
    NEON_GPIO_INPUT_SYNC_ENABLE = 1,
} neon_gpio_input_sync_t;

typedef enum {
    NEON_GPIO_INTERRUPT_DISABLE = 0,
    /* GT32U2086 triggers pin interrupts on synchronized input transitions (GPIOA..GPIOD only). */
    NEON_GPIO_INTERRUPT_ENABLE = 1,
} neon_gpio_interrupt_t;

typedef enum {
    NEON_GPIO_PIN_RESET = 0,
    NEON_GPIO_PIN_SET = 1,
} neon_gpio_pin_state_t;

typedef struct {
    uint32_t pin;                        /* Bitmask of bonded pins to configure. */
    neon_gpio_mode_t mode;               /* Input or output direction. */
    neon_gpio_pull_t pull;               /* No pull, pull-up, or pull-down. */
    neon_gpio_speed_t speed;             /* Relative pad drive strength (2/4/8/12 mA). */
    neon_gpio_schmitt_t schmitt;         /* Schmitt trigger input buffer control. */
    neon_gpio_slew_rate_t slew_rate;     /* Output slew rate control. */
    neon_gpio_input_sync_t input_sync;   /* Input synchronizer (forced on when interrupt enabled). */
    neon_gpio_interrupt_t interrupt;     /* Pin interrupt enable (GPIOA..GPIOD only). */
    neon_gpio_pin_state_t initial_state; /* Preloaded output latch before OE is enabled. */
} neon_gpio_config_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill the default safe GPIO configuration.
 * @param[out] config Module configuration (all pins, input, no-pull, low drive,
 *                    Schmitt off, slow slew, direct input, interrupt off, initial low).
 */
void neon_gpio_get_default_config(neon_gpio_config_t *config);

/**
 * @brief Enable the GPIO peripheral clock and release software reset where applicable.
 * @param[in] instance Peripheral register instance (GPIOA..GPIOF).
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_gpio_clock_enable(GPIO_TypeDef *instance);

/**
 * @brief Configure GPIO direction, SYSCSR pin routing, and pad electrical properties.
 * @param[in] instance Peripheral register instance (GPIOA..GPIOF).
 * @param[in] init Initialization settings.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED if interrupts are requested on GPIOE/GPIOF,
 *         or NEON_INVALID_PARAM for unbonded pins or invalid settings.
 * @details
 * Per TRM §3.4.10 and §14.4.3, this function does NOT modify SYSCSR->SYS_CTRL.
 * WARNING: PA0..PA4 default to JTAG after reset; configuring any of PA0..PA4 as GPIO
 * switches its SYSCSR mux away from JTAG and disconnects an attached debugger.
 *
 * Pins on selectors 0..11 update PAD_CTRL0..4; pins on selectors 12..23 and fixed-GPIO
 * pins (GPIOF_2, GPIOF_3) retain their reset pad settings and succeed cleanly.
 */
neon_status_t neon_gpio_init(GPIO_TypeDef *instance, const neon_gpio_config_t *init);

/**
 * @brief Reset selected GPIO pins and restore their SYSCSR mux/pad defaults.
 * @param[in] instance Peripheral register instance (GPIOA..GPIOF).
 * @param[in] pin_mask Bitmask of bonded pins to deinitialize.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_gpio_deinit(GPIO_TypeDef *instance, uint32_t pin_mask);

/**
 * @brief Set or clear the output latch for selected pins.
 * @param[in] instance Peripheral register instance.
 * @param[in] pin_mask Bitmask of pins to update.
 * @param[in] state Nonzero to drive high, zero to drive low.
 */
void neon_gpio_write_pin(GPIO_TypeDef *instance, uint32_t pin_mask, uint8_t state);

/**
 * @brief Sample the input state of selected pins.
 * @param[in] instance Peripheral register instance.
 * @param[in] pin_mask Bitmask of pins to read.
 * @return 1 if any selected pin reads high, 0 otherwise.
 */
uint8_t neon_gpio_read_pin(GPIO_TypeDef *instance, uint32_t pin_mask);

/**
 * @brief Toggle the output latch for selected pins while preserving OUT[31:8].
 * @param[in] instance Peripheral register instance.
 * @param[in] pin_mask Bitmask of pins to toggle.
 */
void neon_gpio_toggle_pin(GPIO_TypeDef *instance, uint32_t pin_mask);

/**
 * @brief Read all bonded pins of a port via the DATA_ALL alias (TRM §14.4.7).
 * @param[in] instance Peripheral register instance (GPIOA..GPIOF).
 * @return 8-bit port data masked to the port's bonded pins (0 if invalid instance).
 */
uint32_t neon_gpio_read_port(GPIO_TypeDef *instance);

/**
 * @brief Write all bonded pins of a port via the DATA_ALL alias (TRM §14.4.7).
 * @param[in] instance Peripheral register instance (GPIOA..GPIOF).
 * @param[in] value Output value in bits [7:0]; unbonded bits and bits [31:8] are preserved.
 */
void neon_gpio_write_port(GPIO_TypeDef *instance, uint32_t value);

/**
 * @brief Enable or disable pin interrupts on GPIOA..GPIOD.
 * @param[in] instance Peripheral register instance (GPIOA..GPIOD only).
 * @param[in] pin_mask Bitmask of bonded pins.
 * @param[in] enable 1 to enable, 0 to disable.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED on GPIOE/GPIOF, or NEON_INVALID_PARAM.
 */
neon_status_t neon_gpio_set_interrupt_enabled(GPIO_TypeDef *instance, uint32_t pin_mask, uint8_t enable);

/**
 * @brief Read raw (unmasked) pin interrupt flags on GPIOA..GPIOD.
 * @param[in] instance Peripheral register instance (GPIOA..GPIOD only).
 * @param[out] status Receives raw interrupt bitmask.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED on GPIOE/GPIOF, or NEON_INVALID_PARAM.
 */
neon_status_t neon_gpio_get_raw_interrupt_status(GPIO_TypeDef *instance, uint32_t *status);

/**
 * @brief Read masked (enabled and pending) pin interrupt flags on GPIOA..GPIOD.
 * @param[in] instance Peripheral register instance (GPIOA..GPIOD only).
 * @param[out] status Receives masked interrupt bitmask.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED on GPIOE/GPIOF, or NEON_INVALID_PARAM.
 */
neon_status_t neon_gpio_get_interrupt_status(GPIO_TypeDef *instance, uint32_t *status);

/**
 * @brief Clear raw interrupt flags and software injection for selected pins on GPIOA..GPIOD.
 * @param[in] instance Peripheral register instance (GPIOA..GPIOD only).
 * @param[in] pin_mask Bitmask of bonded pins.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED on GPIOE/GPIOF, or NEON_INVALID_PARAM.
 */
neon_status_t neon_gpio_clear_interrupt(GPIO_TypeDef *instance, uint32_t pin_mask);

/**
 * @brief Enable or disable software interrupt injection on GPIOA..GPIOD.
 * @param[in] instance Peripheral register instance (GPIOA..GPIOD only).
 * @param[in] pin_mask Bitmask of bonded pins.
 * @param[in] enable 1 to assert injection, 0 to clear.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED on GPIOE/GPIOF, or NEON_INVALID_PARAM.
 */
neon_status_t neon_gpio_set_interrupt_injection(GPIO_TypeDef *instance, uint32_t pin_mask, uint8_t enable);

/**
 * @brief Arm selected GPIOA pins as Standby wake-up sources via EXTI0_Wakeup_IRQn (IRQ 4).
 * @param[in] instance Must be GPIOA (only GPIOA has a Standby wake-up line, TRM §14.3).
 * @param[in] pin_mask Bitmask of GPIOA pins to arm for Standby wake-up.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED for non-GPIOA ports, or NEON_INVALID_PARAM.
 */
neon_status_t neon_gpio_enable_standby_wakeup(GPIO_TypeDef *instance, uint32_t pin_mask);

/**
 * @brief Disarm selected GPIOA Standby wake-up pins and disable EXTI0_Wakeup_IRQn when none remain.
 * @param[in] instance Must be GPIOA.
 * @param[in] pin_mask Bitmask of GPIOA pins to disarm.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED for non-GPIOA ports, or NEON_INVALID_PARAM.
 */
neon_status_t neon_gpio_disable_standby_wakeup(GPIO_TypeDef *instance, uint32_t pin_mask);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_GPIO_H__ */
