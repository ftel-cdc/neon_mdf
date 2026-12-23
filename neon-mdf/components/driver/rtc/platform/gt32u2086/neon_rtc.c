/**
 * @file neon_rtc.c
 * @brief GT32U2086 hardware RTC driver implementation.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "rtc/neon_rtc.h"
#include "crm/neon_crm.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define RTC_CPSR_DIV_Msk 0x03FFFFFFUL
#define RTC_CPSR_RTC_EN_Msk (1UL << 31)
#define RTC_TIMECFG_SECOND_Pos 0U
#define RTC_TIMECFG_SECOND_Msk (0x7FUL << RTC_TIMECFG_SECOND_Pos)
#define RTC_TIMECFG_MINUTE_Pos 7U
#define RTC_TIMECFG_MINUTE_Msk (0x7FUL << RTC_TIMECFG_MINUTE_Pos)
#define RTC_TIMECFG_HOUR_Pos 14U
#define RTC_TIMECFG_HOUR_Msk (0x3FUL << RTC_TIMECFG_HOUR_Pos)
#define RTC_RTIME_SECOND_Pos 8U
#define RTC_RTIME_SECOND_Msk (0x7FUL << RTC_RTIME_SECOND_Pos)
#define RTC_RTIME_MINUTE_Pos 15U
#define RTC_RTIME_MINUTE_Msk (0x7FUL << RTC_RTIME_MINUTE_Pos)
#define RTC_RTIME_HOUR_Pos 22U
#define RTC_RTIME_HOUR_Msk (0x3FUL << RTC_RTIME_HOUR_Pos)
#define RTC_DATECFG_DATE_Pos 0U
#define RTC_DATECFG_DATE_Msk (0x3FUL << RTC_DATECFG_DATE_Pos)
#define RTC_DATECFG_MONTH_Pos 6U
#define RTC_DATECFG_MONTH_Msk (0x1FUL << RTC_DATECFG_MONTH_Pos)
#define RTC_DATECFG_YEAR_Pos 11U
#define RTC_DATECFG_YEAR_Msk (0xFFFFUL << RTC_DATECFG_YEAR_Pos)
#define RTC_RDATE_DATE_Pos 0U
#define RTC_RDATE_DATE_Msk (0x3FUL << RTC_RDATE_DATE_Pos)
#define RTC_RDATE_DAY_Pos 6U
#define RTC_RDATE_DAY_Msk (0xFUL << RTC_RDATE_DAY_Pos)
#define RTC_RDATE_MONTH_Pos 10U
#define RTC_RDATE_MONTH_Msk (0x1FUL << RTC_RDATE_MONTH_Pos)
#define RTC_RDATE_YEAR_Pos 15U
#define RTC_RDATE_YEAR_Msk (0xFFFFUL << RTC_RDATE_YEAR_Pos)
#define RTC_SNAPSHOT_RETRIES 4U

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/

static neon_status_t rtc_bcd_to_decimal(uint32_t bcd, uint32_t *decimal);
static uint32_t rtc_decimal_to_bcd(uint32_t value);
static neon_status_t rtc_decode_time(uint32_t raw, neon_rtc_time_t *time);
static neon_status_t rtc_decode_date(uint32_t raw, neon_rtc_date_t *date);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_rtc_init */
neon_status_t neon_rtc_init(RTC_TypeDef *instance, const neon_rtc_config_t *init) {
    if (instance != RTC || init == NULL) {
        return NEON_INVALID_PARAM;
    }

    uint32_t prescaler = (init->clock_frequency_hz != 0U) ? (init->clock_frequency_hz / 100U) : init->prescaler;
    if (prescaler == 0U || prescaler > RTC_CPSR_DIV_Msk) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_RTC);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_release_reset(NEON_CRM_PERIPHERAL_RTC);
    }
    if (status != NEON_OK) {
        return status;
    }

    /* Program prescaler with RTC_EN=0 before enabling the counter. */
    instance->CPSR = prescaler & RTC_CPSR_DIV_Msk;
    instance->CPSR |= RTC_CPSR_RTC_EN_Msk;
    return NEON_OK;
}

/** @copydoc neon_rtc_deinit */
neon_status_t neon_rtc_deinit(RTC_TypeDef *instance) {
    if (instance != RTC) {
        return NEON_INVALID_PARAM;
    }

    instance->CPSR &= ~RTC_CPSR_RTC_EN_Msk;
    instance->TIMECFG = 0U;
    instance->DATECFG = 0U;
    instance->CPSR = 0U;
    instance->ALAR0 = 0U;
    instance->ALAR1_INS0 = 0U;
    instance->ALAR1_INS1 = 0U;
    instance->INTR_INS0 = 0U;
    instance->INTR_INS1 = 0U;
    instance->CSTW = 0U;
    instance->RSTW = 0U;
    instance->CTSTW = 0U;
    return NEON_OK;
}

/** @copydoc neon_rtc_set_time */
neon_status_t neon_rtc_set_time(RTC_TypeDef *instance, const neon_rtc_time_t *time) {
    if (instance != RTC || time == NULL || time->hour > 23U || time->minute > 59U || time->second > 59U) {
        return NEON_INVALID_PARAM;
    }

    instance->TIMECFG = ((rtc_decimal_to_bcd(time->hour) << RTC_TIMECFG_HOUR_Pos) & RTC_TIMECFG_HOUR_Msk) |
                        ((rtc_decimal_to_bcd(time->minute) << RTC_TIMECFG_MINUTE_Pos) & RTC_TIMECFG_MINUTE_Msk) |
                        ((rtc_decimal_to_bcd(time->second) << RTC_TIMECFG_SECOND_Pos) & RTC_TIMECFG_SECOND_Msk);
    return NEON_OK;
}

/** @copydoc neon_rtc_get_time */
neon_status_t neon_rtc_get_time(RTC_TypeDef *instance, neon_rtc_time_t *time) {
    if (instance != RTC || time == NULL) {
        return NEON_INVALID_PARAM;
    }
    return rtc_decode_time(instance->RTIME, time);
}

/** @copydoc neon_rtc_set_date */
neon_status_t neon_rtc_set_date(RTC_TypeDef *instance, const neon_rtc_date_t *date) {
    static const uint32_t days_in_month[12] = {31U, 28U, 31U, 30U, 31U, 30U, 31U, 31U, 30U, 31U, 30U, 31U};

    if (instance != RTC || date == NULL || date->year < 1U || date->year > 9999U || date->month < 1U ||
        date->month > 12U || date->date < 1U) {
        return NEON_INVALID_PARAM;
    }
    uint32_t days = days_in_month[date->month - 1U];
    if (date->month == 2U && (date->year % 4U) == 0U && ((date->year % 100U) != 0U || (date->year % 400U) == 0U)) {
        days = 29U;
    }
    if (date->date > days) {
        return NEON_INVALID_PARAM;
    }

    /* Day-of-week is auto-computed by hardware when DATECFG is written. */
    instance->DATECFG = ((rtc_decimal_to_bcd(date->year) << RTC_DATECFG_YEAR_Pos) & RTC_DATECFG_YEAR_Msk) |
                        ((rtc_decimal_to_bcd(date->month) << RTC_DATECFG_MONTH_Pos) & RTC_DATECFG_MONTH_Msk) |
                        ((rtc_decimal_to_bcd(date->date) << RTC_DATECFG_DATE_Pos) & RTC_DATECFG_DATE_Msk);
    return NEON_OK;
}

/** @copydoc neon_rtc_get_date */
neon_status_t neon_rtc_get_date(RTC_TypeDef *instance, neon_rtc_date_t *date) {
    if (instance != RTC || date == NULL) {
        return NEON_INVALID_PARAM;
    }
    return rtc_decode_date(instance->RDATE, date);
}

/** @copydoc neon_rtc_get_datetime */
neon_status_t neon_rtc_get_datetime(RTC_TypeDef *instance, neon_rtc_date_t *date, neon_rtc_time_t *time) {
    if (instance != RTC || date == NULL || time == NULL) {
        return NEON_INVALID_PARAM;
    }

    for (uint32_t attempt = 0U; attempt < RTC_SNAPSHOT_RETRIES; ++attempt) {
        uint32_t date_before = instance->RDATE;
        uint32_t time_raw = instance->RTIME;
        uint32_t date_after = instance->RDATE;
        if (date_before == date_after) {
            neon_status_t status = rtc_decode_date(date_before, date);
            if (status != NEON_OK) {
                return status;
            }
            return rtc_decode_time(time_raw, time);
        }
    }
    return NEON_ERROR;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static neon_status_t rtc_bcd_to_decimal(uint32_t bcd, uint32_t *decimal) {
    uint32_t result = 0U;
    uint32_t multiplier = 1U;
    while (bcd != 0U) {
        uint32_t nibble = bcd & 0xFU;
        if (nibble > 9U) {
            return NEON_ERROR;
        }
        result += nibble * multiplier;
        multiplier *= 10U;
        bcd >>= 4U;
    }
    *decimal = result;
    return NEON_OK;
}

static uint32_t rtc_decimal_to_bcd(uint32_t value) {
    uint32_t result = 0U;
    uint32_t shift = 0U;
    while (value != 0U) {
        result |= (value % 10U) << shift;
        value /= 10U;
        shift += 4U;
    }
    return result;
}

static neon_status_t rtc_decode_time(uint32_t raw, neon_rtc_time_t *time) {
    uint32_t hour = 0U;
    uint32_t minute = 0U;
    uint32_t second = 0U;
    if (rtc_bcd_to_decimal((raw & RTC_RTIME_HOUR_Msk) >> RTC_RTIME_HOUR_Pos, &hour) != NEON_OK ||
        rtc_bcd_to_decimal((raw & RTC_RTIME_MINUTE_Msk) >> RTC_RTIME_MINUTE_Pos, &minute) != NEON_OK ||
        rtc_bcd_to_decimal((raw & RTC_RTIME_SECOND_Msk) >> RTC_RTIME_SECOND_Pos, &second) != NEON_OK) {
        return NEON_ERROR;
    }
    time->hour = (uint8_t)hour;
    time->minute = (uint8_t)minute;
    time->second = (uint8_t)second;
    return NEON_OK;
}

static neon_status_t rtc_decode_date(uint32_t raw, neon_rtc_date_t *date) {
    uint32_t year = 0U;
    uint32_t month = 0U;
    uint32_t day_of_month = 0U;
    if (rtc_bcd_to_decimal((raw & RTC_RDATE_YEAR_Msk) >> RTC_RDATE_YEAR_Pos, &year) != NEON_OK ||
        rtc_bcd_to_decimal((raw & RTC_RDATE_MONTH_Msk) >> RTC_RDATE_MONTH_Pos, &month) != NEON_OK ||
        rtc_bcd_to_decimal((raw & RTC_RDATE_DATE_Msk) >> RTC_RDATE_DATE_Pos, &day_of_month) != NEON_OK) {
        return NEON_ERROR;
    }
    date->year = (uint16_t)year;
    date->month = (uint8_t)month;
    date->date = (uint8_t)day_of_month;
    date->day = (uint8_t)((raw & RTC_RDATE_DAY_Msk) >> RTC_RDATE_DAY_Pos);
    return NEON_OK;
}
