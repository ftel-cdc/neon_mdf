/**
 * @file neon_pwm.h
 * @brief Public declarations for the GT32U2086 hardware PWM driver.
 * @details
 * Supports dedicated PWM0/PWM1 and timer-shared TIM0/TIM1/TIM4..TIM7 instances (TRM Ch. 9 & 10).
 * Each instance has two channels (CH0 and CH1) sharing the instance's OR'd output pad on the
 * 80-QFN Base/Testchip package:
 * - PWM0: pin 73 (PD6, PWM_0)
 * - PWM1: pin 74 (PD7, PWM_1)
 * - TIM0: pin 48 (PB6, PWM_T0)
 * - TIM1: pin 49 (PB7, PWM_T1)
 * - TIM4: pin 6  (PA0, PWM_T4 — shared with JTAG TDI; requires allow_jtag_pins=1 for AUTO)
 * - TIM5: pin 11 (PA1, PWM_T5 — shared with JTAG TSM; requires allow_jtag_pins=1 for AUTO)
 * - TIM6: pin 15 (PA5, PWM_T6)
 * - TIM7: pin 16 (PA6, PWM_T7)
 *
 * @note Blocking configuration operations are intended for task context.
 * Serialize configuration and teardown with other users of the same peripheral.
 */

#ifndef __NEON_PWM_H__
#define __NEON_PWM_H__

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
    NEON_PWM_CHANNEL_0 = 0,
    NEON_PWM_CHANNEL_1 = 1,
} neon_pwm_channel_t;

typedef enum {
    NEON_PWM_COMPARE_1 = 1, /* Primary PWM duty compare register (CCR1). */
    NEON_PWM_COMPARE_2 = 2, /* Auxiliary compare register (CCR2). */
    NEON_PWM_COMPARE_3 = 3, /* Auxiliary compare register (CCR3). */
    NEON_PWM_COMPARE_4 = 4, /* Auxiliary compare register (CCR4). */
} neon_pwm_compare_channel_t;

typedef enum {
    NEON_PWM_PIN_CONFIG_AUTO = 0,
    NEON_PWM_PIN_CONFIG_KEEP = 1,
} neon_pwm_pin_config_t;

typedef enum {
    NEON_PWM_MODE_0 = 2, /* Output active while CNT < CCR1. */
    NEON_PWM_MODE_1 = 3, /* Output active while CNT >= CCR1. */
} neon_pwm_mode_t;

typedef enum {
    NEON_PWM_COUNTERMODE_UP = 0,
    NEON_PWM_COUNTERMODE_DOWN = 1,
} neon_pwm_counter_mode_t;

typedef uint32_t neon_pwm_interrupt_t;
#define NEON_PWM_INTERRUPT_UPDATE ((1U << 0))
#define NEON_PWM_INTERRUPT_COMPARE ((1U << 1))
#define NEON_PWM_INTERRUPT_CC1 ((1U << 1))
#define NEON_PWM_INTERRUPT_CC2 ((1U << 2))
#define NEON_PWM_INTERRUPT_CC3 ((1U << 3))
#define NEON_PWM_INTERRUPT_CC4 ((1U << 4))
#define NEON_PWM_INTERRUPT_BREAK ((1U << 5))
#define NEON_PWM_INTERRUPT_ALL (0x3FU)

typedef uint32_t neon_pwm_flag_t;
#define NEON_PWM_FLAG_UPDATE ((1U << 0))
#define NEON_PWM_FLAG_COMPARE ((1U << 1))
#define NEON_PWM_FLAG_CC1 ((1U << 1))
#define NEON_PWM_FLAG_CC2 ((1U << 2))
#define NEON_PWM_FLAG_CC3 ((1U << 3))
#define NEON_PWM_FLAG_CC4 ((1U << 4))
#define NEON_PWM_FLAG_BREAK ((1U << 5))
#define NEON_PWM_FLAG_ALL (0x3FU)

typedef enum {
    NEON_PWM_FAILED_COMMAND_WRITE = 0,
    NEON_PWM_FAILED_COMMAND_READ = 1,
} neon_pwm_failed_command_t;

typedef struct {
    neon_field8_t clock_failure;
    neon_pwm_failed_command_t failed_command; /* Valid only when clock_failure == 1. */
    neon_field16_t failure_address;           /* CLKS.ADDR_FAILURE[9:1], shifted to bit 0. */
} neon_pwm_clock_status_t;

typedef struct {
    uint32_t prescaler; /* PWM tick = peripheral clock / (prescaler + 1). */
    uint32_t period;    /* CHL reload value (>= 1); edge period = CHL + 1 ticks. */
    uint32_t pulse;     /* CCR1 compare value (0..period + 1; 0 = 0%, period + 1 = 100% in MODE_0). */
    neon_pwm_mode_t mode;
    neon_pwm_counter_mode_t counter_mode;
    neon_field8_t one_pulse;
    neon_field8_t center_aligned;
    uint32_t interrupts; /* Bitmask of NEON_PWM_INTERRUPT_* values. */
    /* AUTO configures the 80-QFN package pin for both CH0 and CH1 (shared OR'd output pad):
     * PWM0/1 -> pins 73/74 (PD6/PD7), TIM0/1 -> pins 48/49 (PB6/PB7),
     * TIM4/5/6/7 -> pins 6/11/15/16 (PA0/PA1/PA5/PA6). KEEP leaves pinmux untouched. */
    neon_pwm_pin_config_t pin_config;
    /* Must be set to 1 to allow AUTO pinmux on TIM4 (PA0/JTAG TDI) or TIM5 (PA1/JTAG TSM).
     * Default 0 rejects AUTO on JTAG pins with NEON_LOCKED to protect debugger attachment. */
    neon_field8_t allow_jtag_pins;
} neon_pwm_config_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill a PWM configuration struct with safe defaults.
 * @param[out] config Destination configuration struct.
 */
void neon_pwm_get_default_config(neon_pwm_config_t *config);

/**
 * @brief Initialize a PWM channel.
 * @param[in] instance Peripheral register block (PWM0, PWM1, TIM0, TIM1, or TIM4..TIM7).
 * @param[in] channel Channel index (NEON_PWM_CHANNEL_0 or NEON_PWM_CHANNEL_1).
 * @param[in] config PWM configuration.
 * @return NEON_OK on success, NEON_BUSY if owned by neon_tim, NEON_LOCKED if AUTO targets
 *         TIM4/TIM5 without allow_jtag_pins=1, or a status error code.
 * @details
 * Enables the peripheral clock, releases reset, configures the pin route when pin_config is AUTO,
 * and leaves the channel stopped until neon_pwm_start() is called.
 */
neon_status_t neon_pwm_init(TIM_TypeDef *instance, uint8_t channel, const neon_pwm_config_t *config);

/**
 * @brief Deinitialize a PWM channel, release its pin route if unused, and release ownership.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @return NEON_OK on success, NEON_BUSY if owned by neon_tim, or NEON_INVALID_PARAM.
 */
neon_status_t neon_pwm_deinit(TIM_TypeDef *instance, uint8_t channel);

/**
 * @brief Start PWM output on the selected channel.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_start(TIM_TypeDef *instance, uint8_t channel);

/**
 * @brief Stop PWM output on the selected channel (`TIMER_MODE = 0`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_stop(TIM_TypeDef *instance, uint8_t channel);

/**
 * @brief Check whether a PWM channel is currently running.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] running Receives 1 if running, 0 if stopped.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_is_running(TIM_TypeDef *instance, uint8_t channel, uint32_t *running);

/**
 * @brief Set PWM period (`CHL_CHx`, must be >= 1 and compatible with current `CCR1` pulse).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] period Reload value (edge period = period + 1 ticks).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_set_period(TIM_TypeDef *instance, uint8_t channel, uint32_t period);

/**
 * @brief Read PWM period (`CHL_CHx`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] period Receives the current CHL value.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_get_period(TIM_TypeDef *instance, uint8_t channel, uint32_t *period);

/**
 * @brief Set PWM pulse width (`CCR1_CHx`, valid range 0..period + 1 with UINT32_MAX guard).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] pulse Compare value (0 = 0% duty, period + 1 = 100% duty in MODE_0).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_set_pulse(TIM_TypeDef *instance, uint8_t channel, uint32_t pulse);

/**
 * @brief Set PWM duty cycle as an integer percentage (`0..100`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] percent Duty cycle percentage (`0` maps to `CCR1 = 0`, `100` maps to `CCR1 = period + 1`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_set_duty_percent(TIM_TypeDef *instance, uint8_t channel, uint32_t percent);

/**
 * @brief Read PWM pulse width (`CCR1_CHx`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] pulse Receives the current CCR1 value.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_get_pulse(TIM_TypeDef *instance, uint8_t channel, uint32_t *pulse);

/**
 * @brief Read live channel counter (`CNT_CHx`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] counter Receives the current counter value.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_get_counter(TIM_TypeDef *instance, uint8_t channel, uint32_t *counter);

/**
 * @brief Set PWM prescaler (temporarily disables the channel while updating `PRSC_CHx`, TRM §10.4.13).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] prescaler 32-bit prescaler value; tick = clock / (prescaler + 1).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_set_prescaler(TIM_TypeDef *instance, uint8_t channel, uint32_t prescaler);

/**
 * @brief Read PWM prescaler (`PRSC_CHx`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] prescaler Receives the current prescaler value.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_get_prescaler(TIM_TypeDef *instance, uint8_t channel, uint32_t *prescaler);

/**
 * @brief Set auxiliary compare register value (`CCR2..CCR4`, TRM §10.4.10).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] compare_channel Compare slot (`NEON_PWM_COMPARE_2`..`NEON_PWM_COMPARE_4`).
 * @param[in] value 32-bit compare threshold.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_set_compare_value(TIM_TypeDef *instance, uint8_t channel,
                                         neon_pwm_compare_channel_t compare_channel, uint32_t value);

/**
 * @brief Read compare register value (`CCR1..CCR4`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] compare_channel Compare slot (`NEON_PWM_COMPARE_1`..`NEON_PWM_COMPARE_4`).
 * @param[out] value Receives the 32-bit compare value.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_get_compare_value(TIM_TypeDef *instance, uint8_t channel,
                                         neon_pwm_compare_channel_t compare_channel, uint32_t *value);

/**
 * @brief Enable auxiliary compare channel (`CC2..CC4`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] compare_channel Compare slot (`NEON_PWM_COMPARE_2`..`NEON_PWM_COMPARE_4`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_enable_compare_channel(TIM_TypeDef *instance, uint8_t channel,
                                              neon_pwm_compare_channel_t compare_channel);

/**
 * @brief Disable auxiliary compare channel (`CC2..CC4`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] compare_channel Compare slot (`NEON_PWM_COMPARE_2`..`NEON_PWM_COMPARE_4`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_disable_compare_channel(TIM_TypeDef *instance, uint8_t channel,
                                               neon_pwm_compare_channel_t compare_channel);

/**
 * @brief Check whether a compare channel (`CC1..CC4`) is enabled.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] compare_channel Compare slot (`NEON_PWM_COMPARE_1`..`NEON_PWM_COMPARE_4`).
 * @param[out] enabled Receives 1 if enabled, 0 otherwise.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_is_compare_channel_enabled(TIM_TypeDef *instance, uint8_t channel,
                                                  neon_pwm_compare_channel_t compare_channel, uint32_t *enabled);

/**
 * @brief Enable PWM interrupt sources in `INTR_EN_CHx` (including `NEON_PWM_INTERRUPT_BREAK`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] interrupts Non-zero bitmask of `NEON_PWM_INTERRUPT_*` flags.
 * @return NEON_OK on success, or a status error code.
 * @details
 * Note (TRM §10.4.12): `NEON_PWM_INTERRUPT_BREAK` enables break-event interrupt reporting only;
 * it does not force the PWM output inactive.
 */
neon_status_t neon_pwm_enable_interrupt(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts);

/**
 * @brief Disable PWM interrupt sources in `INTR_EN_CHx`.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] interrupts Non-zero bitmask of `NEON_PWM_INTERRUPT_*` flags.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_disable_interrupt(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts);

/**
 * @brief Check whether all requested PWM interrupt sources are enabled.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] interrupts Non-zero bitmask of `NEON_PWM_INTERRUPT_*` flags.
 * @param[out] enabled Receives 1 if all specified interrupts are enabled, 0 otherwise.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_is_interrupt_enabled(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts,
                                            uint32_t *enabled);

/**
 * @brief Read live active event flags from `STT_CHx`.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] flags Receives a bitmask of active `NEON_PWM_FLAG_*` bits.
 * @return NEON_OK on success, or a status error code.
 * @details
 * `STT_CHx` is read-only and reflects live event levels; reading does not clear flags or IRQs.
 */
neon_status_t neon_pwm_get_active_flags(TIM_TypeDef *instance, uint8_t channel, uint32_t *flags);

/**
 * @brief Check whether all specified live PWM flags are currently active.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] flags Non-zero bitmask of `NEON_PWM_FLAG_*` flags.
 * @param[out] active Receives 1 if all requested flags are active, 0 otherwise.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_is_active_flag(TIM_TypeDef *instance, uint8_t channel, uint32_t flags, uint32_t *active);

/**
 * @brief Query the emergency-stop break flag (`STT_CHx.BREAK_FLAG`, TRM §10.4.12).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] active Receives 1 if a break event is currently active, 0 otherwise.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_pwm_is_break_active(TIM_TypeDef *instance, uint8_t channel, uint32_t *active);

/**
 * @brief Read clock-failure status from `CLKS` (shared by both channels; read-to-clear).
 * @param[in] instance Peripheral register block.
 * @param[out] status Receives the clock-failure snapshot.
 * @return NEON_OK on success, NEON_ERROR if clock is disabled, or NEON_INVALID_PARAM.
 */
neon_status_t neon_pwm_get_clock_status(TIM_TypeDef *instance, neon_pwm_clock_status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_PWM_H__ */
