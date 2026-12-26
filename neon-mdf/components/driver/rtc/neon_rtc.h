/**
 * @file neon_rtc.h
 * @brief Public declarations for the GT32U2086 hardware RTC driver.
 * @details
 * Calendar date/time, fractional prescaler (CPSR.DLF), time alarms (ALAR0/ALAR1_INS0..1),
 * event interrupts (INTR_INS0..1), stopwatch (CSTW/RSTW/CTSTW/TSTW), and CDC write
 * synchronization (`STT.INT_TXFF_FULL`/`INT_TXFF_EMPTY`, TSYNC <= 61 us, TRM Ch. 12).
 *
 * Public calendar/time APIs use decimal values; the backend converts to/from hardware BCD.
 *
 * @note Blocking configuration operations are intended for task context.
 * Serialize configuration and teardown with other users of the same peripheral.
 */

#ifndef __NEON_RTC_H__
#define __NEON_RTC_H__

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
/** @brief Default external RTC crystal frequency on GT32U2086 (32.768 kHz). */
#define NEON_RTC_DEFAULT_CLOCK_HZ 32768U
/** @brief Integer divisor for 32.768 kHz -> 100 Hz count clock (floor(32768 / 100) = 327). */
#define NEON_RTC_DEFAULT_PRESCALER 327U
/** @brief 1/16 fractional divisor for 32.768 kHz -> 100 Hz (round(0.68 * 16) = 11 -> 327.6875, -23 ppm). */
#define NEON_RTC_DEFAULT_DLF_VALUE 11U
/** @brief Default polling budget for 32.768 kHz CDC write synchronization (TSYNC <= 61 us). */
#define NEON_RTC_DEFAULT_SYNC_TIMEOUT_POLLS 100000U

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef struct {
    /** RTC input clock in Hz (e.g. 32768), or 0 to use prescaler/dlf_enable/dlf_value directly. */
    uint32_t clock_frequency_hz;
    /** Raw CPSR.DIV [25:0] divisor used when clock_frequency_hz == 0. */
    uint32_t prescaler;
    /** Raw CPSR.DLF_EN (0 or 1) used when clock_frequency_hz == 0. */
    neon_field8_t dlf_enable;
    /** Raw CPSR.DLF_VALUE (0..15, units of 1/16) used when clock_frequency_hz == 0 and dlf_enable == 1. */
    neon_field8_t dlf_value;
    /** When 1, if RTC is already running (CPSR.RTC_EN == 1), attach without halting or modifying CPSR. */
    neon_field8_t preserve_running;
} neon_rtc_config_t;

typedef struct {
    neon_field8_t hour;       /* 0..23 */
    neon_field8_t minute;     /* 0..59 */
    neon_field8_t second;     /* 0..59 */
    neon_field8_t hundredths; /* 0..99 (RTIME.MILLISECOND, read-only; reset to 0 on set_time). */
} neon_rtc_time_t;

typedef struct {
    neon_field16_t year; /* 0..9999 (TRM Table 12-3 BCD 0000-9999). */
    neon_field8_t month; /* 1..12 */
    neon_field8_t date;  /* 1..31 */
    neon_field8_t day;   /* 1..7 (Monday..Sunday), read-only (computed by hardware on set_date). */
} neon_rtc_date_t;

typedef enum {
    NEON_RTC_ALARM_0 = 0, /* ALAR1_INS0 */
    NEON_RTC_ALARM_1 = 1, /* ALAR1_INS1 */
} neon_rtc_alarm_channel_t;

typedef struct {
    neon_field8_t hour;   /* 0..23 */
    neon_field8_t minute; /* 0..59 */
    neon_field8_t second; /* 0..59 */
    neon_field8_t enable; /* 0 = disabled, 1 = enabled */
} neon_rtc_alarm_config_t;

typedef enum {
    NEON_RTC_EVENT_0 = 0, /* INTR_INS0 */
    NEON_RTC_EVENT_1 = 1, /* INTR_INS1 */
} neon_rtc_event_channel_t;

typedef struct {
    neon_field8_t hour;   /* 0..23 (encoded as BCD into INTR_INSx.INT_HOUR) */
    neon_field8_t minute; /* 0..59 (encoded as BCD into INTR_INSx.INT_MINUTE) */
    neon_field8_t second; /* 0..59 (encoded as BCD into INTR_INSx.INT_SECOND) */
    neon_field8_t enable; /* 0 = disabled, 1 = enabled */
} neon_rtc_event_config_t;

typedef struct {
    neon_field8_t hour;       /* 0..99 (TSTW.HOUR BCD 00-99) */
    neon_field8_t minute;     /* 0..59 (TSTW.MINUTE BCD 00-59) */
    neon_field8_t second;     /* 0..59 (TSTW.SECOND BCD 00-59) */
    neon_field8_t hundredths; /* 0..99 (TSTW.MILLISECOND BCD 00-99) */
} neon_rtc_stopwatch_time_t;

typedef enum {
    NEON_RTC_FAILED_COMMAND_WRITE = 0,
    NEON_RTC_FAILED_COMMAND_READ = 1,
} neon_rtc_failed_command_t;

typedef struct {
    neon_field8_t clock_failure;
    neon_rtc_failed_command_t failed_command; /* Valid only when clock_failure == 1. */
    neon_field8_t failure_address;            /* CLKS.ADDR_FAILURE[8:1], shifted to bit 0. */
} neon_rtc_clock_status_t;

typedef struct {
    neon_field8_t tx_fifo_full;  /* STT.INT_TXFF_FULL: 1 when CDC write FIFO is full. */
    neon_field8_t tx_fifo_empty; /* STT.INT_TXFF_EMPTY: 1 when all writes reached the RTC domain. */
} neon_rtc_status_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill an RTC configuration struct with 32.768 kHz crystal defaults (DIV=327, DLF=11/16).
 * @param[out] config Destination configuration struct.
 */
void neon_rtc_get_default_config(neon_rtc_config_t *config);

/**
 * @brief Initialize and start (or warm-attach to) the RTC counter.
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[in] init Initialization configuration.
 * @return NEON_OK on success, NEON_TIMEOUT if CDC write synchronization times out,
 *         or a status error code.
 * @details
 * When `init->clock_frequency_hz != 0`, computes both the integer divisor (`CPSR.DIV`)
 * and 1/16 fractional adjustment (`CPSR.DLF_EN` / `CPSR.DLF_VALUE`) automatically.
 * When `init->preserve_running != 0` and `CPSR.RTC_EN` is already set, attaches without
 * stopping or rewriting the prescaler (for Standby wake-up).
 */
neon_status_t neon_rtc_init(RTC_TypeDef *instance, const neon_rtc_config_t *init);

/**
 * @brief Stop the RTC and restore hardware reset defaults with CDC write synchronization.
 * @param[in] instance Peripheral register instance (`RTC`).
 * @return NEON_OK on success, NEON_TIMEOUT on CDC sync timeout, or a status error code.
 * @details
 * Restores `CPSR = 0x00002710` and `CSTW = 0x00000002` (TRM Table 12-5) and clears all
 * alarm, event, and stopwatch control registers.
 */
neon_status_t neon_rtc_deinit(RTC_TypeDef *instance);

/**
 * @brief Set RTC time (decimal hour/minute/second); resets hundredths to 00.
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[in] time RTC time fields (`hundredths` is ignored on write).
 * @return NEON_OK on success, NEON_TIMEOUT on CDC sync timeout, or a status error code.
 */
neon_status_t neon_rtc_set_time(RTC_TypeDef *instance, const neon_rtc_time_t *time);

/**
 * @brief Read RTC time (decimal hour/minute/second/hundredths).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[out] time Receives decoded time fields.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_get_time(RTC_TypeDef *instance, neon_rtc_time_t *time);

/**
 * @brief Set RTC calendar date (validates year 0..9999, month length, and leap years).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[in] date RTC calendar fields (`day` is computed automatically by hardware).
 * @return NEON_OK on success, NEON_TIMEOUT on CDC sync timeout, or a status error code.
 */
neon_status_t neon_rtc_set_date(RTC_TypeDef *instance, const neon_rtc_date_t *date);

/**
 * @brief Read RTC calendar date.
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[out] date Receives decoded calendar fields.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_get_date(RTC_TypeDef *instance, neon_rtc_date_t *date);

/**
 * @brief Read RTC date and time atomically across midnight rollovers.
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[out] date Receives decoded calendar fields.
 * @param[out] time Receives decoded time fields (including hundredths).
 * @return NEON_OK on success, or NEON_ERROR if a consistent snapshot cannot be captured.
 */
neon_status_t neon_rtc_get_datetime(RTC_TypeDef *instance, neon_rtc_date_t *date, neon_rtc_time_t *time);

/**
 * @brief Configure alarm active duration in seconds (`ALAR0 = (seconds - 1) * CPSR.DIV`, TRM §12.4.3).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[in] duration_seconds Active duration in seconds (>= 1; product must fit in 16 bits).
 * @return NEON_OK on success, NEON_INVALID_PARAM if out of range, or a status error code.
 */
neon_status_t neon_rtc_set_alarm_duration(RTC_TypeDef *instance, uint32_t duration_seconds);

/**
 * @brief Write raw 16-bit `ALAR0.ALARM_TIME` duration register.
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[in] alarm_time_ticks Raw 16-bit value (`0..0xFFFF`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_set_alarm_duration_raw(RTC_TypeDef *instance, uint32_t alarm_time_ticks);

/**
 * @brief Configure and optionally enable time alarm channel 0 or 1 (`ALAR1_INS0`/`ALAR1_INS1`).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[in] channel Alarm channel (`NEON_RTC_ALARM_0` or `NEON_RTC_ALARM_1`).
 * @param[in] alarm Alarm time and enable configuration.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_set_alarm(RTC_TypeDef *instance, neon_rtc_alarm_channel_t channel,
                                 const neon_rtc_alarm_config_t *alarm);

/**
 * @brief Disable time alarm channel 0 or 1 (clears `ALARM_EN` and deasserts active alarm).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[in] channel Alarm channel (`NEON_RTC_ALARM_0` or `NEON_RTC_ALARM_1`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_disable_alarm(RTC_TypeDef *instance, neon_rtc_alarm_channel_t channel);

/**
 * @brief Query whether an alarm channel is currently active (`ALAR1_INSx.ALARM_ON`).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[in] channel Alarm channel (`NEON_RTC_ALARM_0` or `NEON_RTC_ALARM_1`).
 * @param[out] active Receives 1 if active, 0 otherwise.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_is_alarm_active(RTC_TypeDef *instance, neon_rtc_alarm_channel_t channel, uint32_t *active);

/**
 * @brief Configure event interrupt channel 0 or 1 (`INTR_INS0`/`INTR_INS1`, TRM §12.4.4).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[in] channel Event channel (`NEON_RTC_EVENT_0` or `NEON_RTC_EVENT_1`).
 * @param[in] event Event time and enable configuration.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_set_event_interrupt(RTC_TypeDef *instance, neon_rtc_event_channel_t channel,
                                           const neon_rtc_event_config_t *event);

/**
 * @brief Disable event interrupt channel 0 or 1.
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[in] channel Event channel (`NEON_RTC_EVENT_0` or `NEON_RTC_EVENT_1`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_disable_event_interrupt(RTC_TypeDef *instance, neon_rtc_event_channel_t channel);

/**
 * @brief Start the RTC stopwatch (`CSTW.ENABLE = 1`, TRM §12.4.6).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[in] auto_save 1 to update `TSTW` continuously; 0 to update only on neon_rtc_stopwatch_capture().
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_stopwatch_start(RTC_TypeDef *instance, uint32_t auto_save);

/**
 * @brief Stop the RTC stopwatch (`CSTW.ENABLE = 0`).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_stopwatch_stop(RTC_TypeDef *instance);

/**
 * @brief Reset the RTC stopwatch counter to zero (`RSTW.RESET = 1`).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_stopwatch_reset(RTC_TypeDef *instance);

/**
 * @brief Latch the current stopwatch value into `TSTW` when `auto_save == 0` (`CTSTW.CAPTURE = 1`).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_stopwatch_capture(RTC_TypeDef *instance);

/**
 * @brief Read the decoded stopwatch time from `TSTW`.
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[out] time Receives decoded stopwatch hours (0..99), minutes, seconds, and hundredths.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_stopwatch_get_time(RTC_TypeDef *instance, neon_rtc_stopwatch_time_t *time);

/**
 * @brief Read RTC clock-failure status from `CLKS` (read-to-clear, TRM §12.4.7).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[out] status Receives the clock-failure snapshot.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_get_clock_status(RTC_TypeDef *instance, neon_rtc_clock_status_t *status);

/**
 * @brief Read RTC CDC write-buffer status from `STT` (TRM p. 464).
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[out] status Receives `tx_fifo_full` and `tx_fifo_empty`.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_rtc_get_status(RTC_TypeDef *instance, neon_rtc_status_t *status);

/**
 * @brief Wait until all pending RTC register writes have reached the 32.768 kHz domain.
 * @param[in] instance Peripheral register instance (`RTC`).
 * @param[in] timeout_polls Polling iteration budget (0 checks once).
 * @return NEON_OK when `STT.INT_TXFF_EMPTY == 1`, NEON_TIMEOUT on expiry, or a status error code.
 */
neon_status_t neon_rtc_sync(RTC_TypeDef *instance, uint32_t timeout_polls);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_RTC_H__ */
