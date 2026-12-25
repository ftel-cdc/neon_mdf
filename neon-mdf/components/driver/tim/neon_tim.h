/**
 * @file neon_tim.h
 * @brief Public declarations for the GT32U2086 hardware timer (TIM) driver.
 * @details
 * Supports TIM0..TIM7 as well as PWM0/PWM1 in normal timer mode (TRM §9.4 & §10.4.3).
 * Each instance contains two independent 32-bit counting channels (CH0 and CH1), each with
 * a prescaler, reload register (CHL), four compare registers (CCR1..CCR4), control register,
 * interrupt enable register, and read-only live status register (STT).
 *
 * Shared instances (TIM0, TIM1, TIM4..TIM7, PWM0, PWM1) arbitrate channel ownership with
 * neon_pwm; deinitialize a channel before switching between TIM and PWM APIs.
 *
 * @note Blocking configuration operations are intended for task context.
 * Serialize configuration and teardown with other users of the same peripheral.
 */

#ifndef __NEON_TIM_H__
#define __NEON_TIM_H__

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
    NEON_TIM_CHANNEL_0 = 0,
    NEON_TIM_CHANNEL_1 = 1,
} neon_tim_channel_t;

typedef enum {
    NEON_TIM_COMPARE_1 = 1,
    NEON_TIM_COMPARE_2 = 2,
    NEON_TIM_COMPARE_3 = 3,
    NEON_TIM_COMPARE_4 = 4,
} neon_tim_compare_channel_t;

typedef enum {
    NEON_TIM_MODE_DISABLE = 0,
    NEON_TIM_MODE_NORMAL = 1,
} neon_tim_mode_t;

typedef enum {
    NEON_TIM_COUNTERMODE_UP = 0,
    NEON_TIM_COUNTERMODE_DOWN = 1,
} neon_tim_counter_mode_t;

typedef enum {
    NEON_TIM_AUTORELOAD_DISABLE = 0,
    NEON_TIM_AUTORELOAD_ENABLE = 1,
} neon_tim_auto_reload_t;

typedef uint32_t neon_tim_interrupt_t;
#define NEON_TIM_INTERRUPT_UPDATE ((1U << 0))
#define NEON_TIM_INTERRUPT_CC1 ((1U << 1))
#define NEON_TIM_INTERRUPT_CC2 ((1U << 2))
#define NEON_TIM_INTERRUPT_CC3 ((1U << 3))
#define NEON_TIM_INTERRUPT_CC4 ((1U << 4))
#define NEON_TIM_INTERRUPT_BREAK ((1U << 5))
#define NEON_TIM_INTERRUPT_ALL (0x3FU)

typedef uint32_t neon_tim_flag_t;
#define NEON_TIM_FLAG_UPDATE ((1U << 0))
#define NEON_TIM_FLAG_CC1 ((1U << 1))
#define NEON_TIM_FLAG_CC2 ((1U << 2))
#define NEON_TIM_FLAG_CC3 ((1U << 3))
#define NEON_TIM_FLAG_CC4 ((1U << 4))
#define NEON_TIM_FLAG_BREAK ((1U << 5))
#define NEON_TIM_FLAG_ALL (0x3FU)

typedef enum {
    NEON_TIM_FAILED_COMMAND_WRITE = 0,
    NEON_TIM_FAILED_COMMAND_READ = 1,
} neon_tim_failed_command_t;

typedef struct {
    uint32_t prescaler;                      /* Count clock = peripheral clock / (prescaler + 1). */
    uint32_t auto_reload;                    /* 32-bit CHL_CHx reload boundary. */
    neon_tim_mode_t mode;                    /* NEON_TIM_MODE_DISABLE or NEON_TIM_MODE_NORMAL. */
    neon_tim_counter_mode_t counter_mode;    /* Up-counting or down-counting. */
    neon_tim_auto_reload_t auto_reload_mode; /* Enables CHL reload preloading. */
    uint32_t interrupts;                     /* Bitmask of NEON_TIM_INTERRUPT_* values. */
} neon_tim_config_t;

typedef struct {
    neon_field8_t clock_failure;
    neon_tim_failed_command_t failed_command; /* Valid only when clock_failure == 1. */
    neon_field16_t failure_address;           /* CLKS.ADDR_FAILURE[9:1], shifted to bit 0. */
} neon_tim_clock_status_t;

/** @brief Pending enabled interrupt flags for a shared IRQ pair (TIM2/3, TIM4/5, or TIM6/7). */
typedef struct {
    uint32_t first_ch0_flags;  /* STT_CH0 & INTR_EN_CH0 of the first instance (0 if clock gated). */
    uint32_t first_ch1_flags;  /* STT_CH1 & INTR_EN_CH1 of the first instance (0 if clock gated). */
    uint32_t second_ch0_flags; /* STT_CH0 & INTR_EN_CH0 of the second instance (0 if clock gated). */
    uint32_t second_ch1_flags; /* STT_CH1 & INTR_EN_CH1 of the second instance (0 if clock gated). */
} neon_tim_shared_irq_status_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill a timer configuration struct with hardware reset defaults.
 * @param[out] config Destination configuration struct.
 * @details
 * Sets prescaler=0, auto_reload=0, mode=NEON_TIM_MODE_DISABLE, counter_mode=UP,
 * auto_reload_mode=DISABLE, and interrupts=0.
 */
void neon_tim_get_default_config(neon_tim_config_t *config);

/**
 * @brief Initialize a timer channel on TIM0..TIM7 or PWM0/PWM1.
 * @param[in] instance Peripheral register block (TIM0..TIM7, PWM0, or PWM1).
 * @param[in] channel Channel index (NEON_TIM_CHANNEL_0 or NEON_TIM_CHANNEL_1).
 * @param[in] init Initialization configuration.
 * @return NEON_OK on success, NEON_BUSY if owned by neon_pwm, or a status error code.
 * @details
 * Enables the peripheral clock and releases reset without pulsing a full peripheral reset,
 * preserving the sibling channel's configuration.
 */
neon_status_t neon_tim_init(TIM_TypeDef *instance, uint8_t channel, const neon_tim_config_t *init);

/**
 * @brief Deinitialize a timer channel and release ownership.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @return NEON_OK on success, NEON_BUSY if owned by neon_pwm, or NEON_INVALID_PARAM.
 * @details
 * Restores only the selected channel's registers to hardware reset defaults without
 * disabling the peripheral clock or disturbing the sibling channel.
 */
neon_status_t neon_tim_deinit(TIM_TypeDef *instance, uint8_t channel);

/**
 * @brief Start counting on a timer channel in normal mode.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @return NEON_OK on success, NEON_BUSY if owned by neon_pwm, NEON_ERROR if clock is disabled,
 *         or NEON_INVALID_PARAM.
 * @details
 * When starting from the disabled state, re-latches CHL_CHx before asserting TIMER_MODE=NORMAL
 * so down-counting and user-defined reload configurations start cleanly from the reload boundary.
 */
neon_status_t neon_tim_start(TIM_TypeDef *instance, uint8_t channel);

/**
 * @brief Stop counting on a timer channel (sets TIMER_MODE to DISABLE).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_stop(TIM_TypeDef *instance, uint8_t channel);

/**
 * @brief Set timer operating mode (DISABLE or NORMAL).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] mode Target operating mode.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_set_mode(TIM_TypeDef *instance, uint8_t channel, neon_tim_mode_t mode);

/**
 * @brief Read the current operating mode of a timer channel.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] mode Receives the current mode.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_get_mode(TIM_TypeDef *instance, uint8_t channel, neon_tim_mode_t *mode);

/**
 * @brief Check whether a timer channel is currently running.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] running Receives 1 if running, 0 if stopped.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_is_running(TIM_TypeDef *instance, uint8_t channel, uint32_t *running);

/**
 * @brief Set channel prescaler (must be stopped per TRM §9.4.6).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] value 32-bit prescaler value; tick frequency = clock / (value + 1).
 * @return NEON_OK on success, NEON_BUSY if the channel is running or owned by neon_pwm,
 *         or a status error code.
 */
neon_status_t neon_tim_set_prescaler(TIM_TypeDef *instance, uint8_t channel, uint32_t value);

/**
 * @brief Read channel prescaler value.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] value Receives the 32-bit prescaler value.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_get_prescaler(TIM_TypeDef *instance, uint8_t channel, uint32_t *value);

/**
 * @brief Set channel hot-reload value (`CHL_CHx`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] value 32-bit reload value.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_set_auto_reload(TIM_TypeDef *instance, uint8_t channel, uint32_t value);

/**
 * @brief Read channel hot-reload value (`CHL_CHx`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] value Receives the 32-bit reload value.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_get_auto_reload(TIM_TypeDef *instance, uint8_t channel, uint32_t *value);

/**
 * @brief Read the live 32-bit counter register (`CNT_CHx`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] value Receives the current counter value.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_get_counter(TIM_TypeDef *instance, uint8_t channel, uint32_t *value);

/**
 * @brief Set counting direction (UP or DOWN; channel must be stopped per TRM §9.4.6).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] mode Counting direction.
 * @return NEON_OK on success, NEON_BUSY if running or owned by neon_pwm, or a status error code.
 */
neon_status_t neon_tim_set_counter_mode(TIM_TypeDef *instance, uint8_t channel, neon_tim_counter_mode_t mode);

/**
 * @brief Read counting direction (UP or DOWN).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] mode Receives the current counting direction.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_get_counter_mode(TIM_TypeDef *instance, uint8_t channel, neon_tim_counter_mode_t *mode);

/**
 * @brief Enable update events (clears `CTRL_CHx.UPDATE_DIS`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_enable_update_event(TIM_TypeDef *instance, uint8_t channel);

/**
 * @brief Disable update events (sets `CTRL_CHx.UPDATE_DIS`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_disable_update_event(TIM_TypeDef *instance, uint8_t channel);

/**
 * @brief Check whether update events are enabled.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] enabled Receives 1 if enabled, 0 if disabled.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_is_update_event_enabled(TIM_TypeDef *instance, uint8_t channel, uint32_t *enabled);

/**
 * @brief Enable auto-reload preloading (`CTRL_CHx.AUTO_RELOAD = 1`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_enable_auto_reload(TIM_TypeDef *instance, uint8_t channel);

/**
 * @brief Disable auto-reload preloading (`CTRL_CHx.AUTO_RELOAD = 0`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_disable_auto_reload(TIM_TypeDef *instance, uint8_t channel);

/**
 * @brief Check whether auto-reload preloading is enabled.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] enabled Receives 1 if enabled, 0 if disabled.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_is_auto_reload_enabled(TIM_TypeDef *instance, uint8_t channel, uint32_t *enabled);

/**
 * @brief Set compare register value `CCR1..CCR4` (channel must be stopped per TRM §9.4.6).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] compare_channel Compare slot (NEON_TIM_COMPARE_1..NEON_TIM_COMPARE_4).
 * @param[in] value 32-bit compare threshold.
 * @return NEON_OK on success, NEON_BUSY if running or owned by neon_pwm, or a status error code.
 */
neon_status_t neon_tim_set_compare_value(TIM_TypeDef *instance, uint8_t channel, uint8_t compare_channel,
                                         uint32_t value);

/**
 * @brief Read compare register value `CCR1..CCR4`.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] compare_channel Compare slot (NEON_TIM_COMPARE_1..NEON_TIM_COMPARE_4).
 * @param[out] value Receives the 32-bit compare threshold.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_get_compare_value(TIM_TypeDef *instance, uint8_t channel, uint8_t compare_channel,
                                         uint32_t *value);

/**
 * @brief Enable compare slot `CC1..CC4` (channel must be stopped per TRM §9.4.6).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] compare_channel Compare slot (NEON_TIM_COMPARE_1..NEON_TIM_COMPARE_4).
 * @return NEON_OK on success, NEON_BUSY if running or owned by neon_pwm, or a status error code.
 */
neon_status_t neon_tim_enable_compare_channel(TIM_TypeDef *instance, uint8_t channel, uint8_t compare_channel);

/**
 * @brief Disable compare slot `CC1..CC4` (channel must be stopped per TRM §9.4.6).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] compare_channel Compare slot (NEON_TIM_COMPARE_1..NEON_TIM_COMPARE_4).
 * @return NEON_OK on success, NEON_BUSY if running or owned by neon_pwm, or a status error code.
 */
neon_status_t neon_tim_disable_compare_channel(TIM_TypeDef *instance, uint8_t channel, uint8_t compare_channel);

/**
 * @brief Check whether compare slot `CC1..CC4` is enabled.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] compare_channel Compare slot (NEON_TIM_COMPARE_1..NEON_TIM_COMPARE_4).
 * @param[out] enabled Receives 1 if enabled, 0 if disabled.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_is_compare_channel_enabled(TIM_TypeDef *instance, uint8_t channel, uint8_t compare_channel,
                                                  uint32_t *enabled);

/**
 * @brief Enable interrupt sources in `INTR_EN_CHx`.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] interrupts Non-zero bitmask of `NEON_TIM_INTERRUPT_*` flags.
 * @return NEON_OK on success, or a status error code.
 * @details
 * Configures peripheral-level interrupt enables only. The application must also enable
 * the corresponding NVIC IRQ (use neon_tim_get_irqn() to obtain the exact IRQn).
 */
neon_status_t neon_tim_enable_interrupt(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts);

/**
 * @brief Disable interrupt sources in `INTR_EN_CHx`.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] interrupts Non-zero bitmask of `NEON_TIM_INTERRUPT_*` flags.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_disable_interrupt(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts);

/**
 * @brief Check whether all selected interrupt sources are enabled in `INTR_EN_CHx`.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] interrupts Non-zero bitmask of `NEON_TIM_INTERRUPT_*` flags.
 * @param[out] enabled Receives 1 if all specified interrupts are enabled, 0 otherwise.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_is_interrupt_enabled(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts,
                                            uint32_t *enabled);

/**
 * @brief Read live active event flags from `STT_CHx`.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] flags Receives a bitmask of active `NEON_TIM_FLAG_*` bits.
 * @return NEON_OK on success, or a status error code.
 * @details
 * `STT_CHx` is read-only and reflects live event levels (not latched). Reading does not
 * clear flags or acknowledge an IRQ; flags deassert automatically when the counter advances
 * past the event point. Mask the interrupt enable to silence a level-sensitive request if needed.
 */
neon_status_t neon_tim_get_active_flags(TIM_TypeDef *instance, uint8_t channel, uint32_t *flags);

/**
 * @brief Check whether all specified live event flags are currently active.
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] flags Non-zero bitmask of `NEON_TIM_FLAG_*` flags.
 * @param[out] active Receives 1 if all requested flags are active, 0 otherwise.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_tim_is_active_flag(TIM_TypeDef *instance, uint8_t channel, uint32_t flags, uint32_t *active);

/**
 * @brief Read enabled and currently active interrupt flags (`STT_CHx & INTR_EN_CHx`).
 * @param[in] instance Peripheral register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[out] pending Receives pending enabled `NEON_TIM_FLAG_*` bits (0 if clock is gated).
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_tim_get_pending_interrupts(TIM_TypeDef *instance, uint8_t channel, uint32_t *pending);

/**
 * @brief Inspect pending enabled interrupts across a shared-IRQ timer pair (TRM §9.4.11).
 * @param[in] first First instance of the shared pair (TIM2, TIM4, or TIM6).
 * @param[in] second Second instance of the shared pair (TIM3, TIM5, or TIM7).
 * @param[out] status Receives pending enabled flags for both channels of both instances.
 * @return NEON_OK on success, or NEON_INVALID_PARAM if not a valid shared pair.
 * @details
 * Designed for `TIM2_3_IRQHandler`, `TIM4_5_IRQHandler`, and `TIM6_7_IRQHandler`.
 * Safely reports 0 for an instance whose CRM clock is currently disabled without bus stalls.
 */
neon_status_t neon_tim_get_shared_irq_status(TIM_TypeDef *first, TIM_TypeDef *second,
                                             neon_tim_shared_irq_status_t *status);

/**
 * @brief Return the NVIC IRQ number associated with a timer/PWM instance.
 * @param[in] instance Peripheral register block (TIM0..TIM7, PWM0, or PWM1).
 * @param[out] irqn Receives the corresponding `IRQn_Type`.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_tim_get_irqn(const TIM_TypeDef *instance, IRQn_Type *irqn);

/**
 * @brief Configure TIM0 channel interrupt for Standby wake-up (TRM §9.4.13).
 * @param[in] instance Must be `TIM0` (only TIM0 is wired to the Standby wake-up controller).
 * @param[in] channel Channel index (0 or 1).
 * @param[in] interrupts Non-zero bitmask of `NEON_TIM_INTERRUPT_*` wake-up sources.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED for instances other than TIM0,
 *         NEON_BUSY if owned by neon_pwm, NEON_ERROR if TIM0 clock is disabled, or NEON_INVALID_PARAM.
 * @details
 * Enables the requested channel event interrupts in `TIM0->INTR_EN_CHx` and enables
 * `TIM0_IRQn` (IRQ 1) in the NVIC. Keep TIM0's CRM clock enabled and start the channel
 * before entering Standby mode (`WICENREQ` + `WFI`).
 */
neon_status_t neon_tim_enable_standby_wakeup(TIM_TypeDef *instance, uint8_t channel, uint32_t interrupts);

/**
 * @brief Read clock-failure status from `CLKS` (shared by both channels; read-to-clear).
 * @param[in] instance Peripheral register block.
 * @param[out] status Receives the clock-failure snapshot.
 * @return NEON_OK on success, NEON_ERROR if clock is disabled, or NEON_INVALID_PARAM.
 */
neon_status_t neon_tim_get_clock_status(TIM_TypeDef *instance, neon_tim_clock_status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_TIM_H__ */
