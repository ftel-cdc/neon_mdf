/**
 * @file neon_rtc.h
 * @brief Public declarations for the hardware RTC driver.
 * @details
 * Calendar date/time API using decimal fields; the backend translates to/from hardware BCD.
 * @note Blocking configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral.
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
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef struct {
    uint32_t clock_frequency_hz; /* RTC clock frequency in Hz, or 0 to use prescaler directly. */
    uint32_t prescaler;          /* Raw CPSR.DIV [25:0] when clock_frequency_hz == 0. */
} neon_rtc_config_t;

typedef struct {
    neon_field8_t hour;   /* 0..23 */
    neon_field8_t minute; /* 0..59 */
    neon_field8_t second; /* 0..59 */
} neon_rtc_time_t;

typedef struct {
    neon_field16_t year; /* 1..9999 */
    neon_field8_t month; /* 1..12 */
    neon_field8_t date;  /* 1..31 */
    neon_field8_t day;   /* 1..7, read-only (hardware computes day of week on set_date). */
} neon_rtc_date_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Initialize and start the RTC counter.
 * @param[in] instance Peripheral register instance.
 * @param[in] init Initialization settings.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_rtc_init(RTC_TypeDef *instance, const neon_rtc_config_t *init);

/**
 * @brief Stop and reset the RTC configuration.
 * @param[in] instance Peripheral register instance.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_rtc_deinit(RTC_TypeDef *instance);

/**
 * @brief Set RTC time (decimal hour/minute/second).
 * @param[in] instance Peripheral register instance.
 * @param[in] time RTC time fields.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_rtc_set_time(RTC_TypeDef *instance, const neon_rtc_time_t *time);

/**
 * @brief Read RTC time (decimal hour/minute/second).
 * @param[in] instance Peripheral register instance.
 * @param[out] time RTC time fields.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_rtc_get_time(RTC_TypeDef *instance, neon_rtc_time_t *time);

/**
 * @brief Set RTC calendar date (validates month length and leap years).
 * @param[in] instance Peripheral register instance.
 * @param[in] date RTC calendar fields.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_rtc_set_date(RTC_TypeDef *instance, const neon_rtc_date_t *date);

/**
 * @brief Read RTC calendar date.
 * @param[in] instance Peripheral register instance.
 * @param[out] date RTC calendar fields.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_rtc_get_date(RTC_TypeDef *instance, neon_rtc_date_t *date);

/**
 * @brief Read RTC date and time atomically across midnight rollovers.
 * @param[in] instance Peripheral register instance.
 * @param[out] date RTC calendar fields.
 * @param[out] time RTC time fields.
 * @return NEON_OK on success, or NEON_ERROR if a consistent snapshot cannot be captured.
 */
neon_status_t neon_rtc_get_datetime(RTC_TypeDef *instance, neon_rtc_date_t *date, neon_rtc_time_t *time);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_RTC_H__ */
