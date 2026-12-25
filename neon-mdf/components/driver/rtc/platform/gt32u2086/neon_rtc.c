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
#define RTC_SNAPSHOT_RETRIES 4U
#define RTC_CPSR_RESET_DEFAULT 0x00002710U /* TRM Table 12-5: DIV = 10000, RTC_EN = 0 */
#define RTC_CSTW_RESET_DEFAULT 0x00000002U /* TRM Table 12-5: AUTO_SAVE = 1, ENABLE = 0 */
#define RTC_DLF_MAX 15U
#define RTC_ALAR0_MAX 0xFFFFU

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static uint32_t rtc_is_clock_ready(void);
static neon_status_t rtc_validate_runtime(const RTC_TypeDef *instance);
static neon_status_t rtc_wait_tx_not_full(RTC_TypeDef *instance, uint32_t timeout_polls);
static neon_status_t rtc_wait_tx_empty(RTC_TypeDef *instance, uint32_t timeout_polls);
static neon_status_t rtc_write_reg(RTC_TypeDef *instance, volatile uint32_t *reg, uint32_t value);
static neon_status_t rtc_write_reg_sync(RTC_TypeDef *instance, volatile uint32_t *reg, uint32_t value);
static neon_status_t rtc_bcd_to_decimal(uint32_t bcd, uint32_t *decimal);
static uint32_t rtc_decimal_to_bcd(uint32_t value);
static neon_status_t rtc_decode_time(uint32_t raw, neon_rtc_time_t *time);
static neon_status_t rtc_decode_date(uint32_t raw, neon_rtc_date_t *date);
static volatile uint32_t *rtc_alarm_reg(RTC_TypeDef *instance, neon_rtc_alarm_channel_t channel);
static volatile uint32_t *rtc_event_reg(RTC_TypeDef *instance, neon_rtc_event_channel_t channel);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/
/** @copydoc neon_rtc_get_default_config */
void neon_rtc_get_default_config(neon_rtc_config_t *config) {
    if (config == NULL) {
        return;
    }
    config->clock_frequency_hz = NEON_RTC_DEFAULT_CLOCK_HZ;
    config->prescaler = NEON_RTC_DEFAULT_PRESCALER;
    config->dlf_enable = 1U;
    config->dlf_value = NEON_RTC_DEFAULT_DLF_VALUE;
    config->preserve_running = 0U;
}

/** @copydoc neon_rtc_init */
neon_status_t neon_rtc_init(RTC_TypeDef *instance, const neon_rtc_config_t *init) {
    if (instance != RTC || init == NULL || init->preserve_running > 1U) {
        return NEON_INVALID_PARAM;
    }

    uint32_t div = 0U;
    uint32_t dlf_en = 0U;
    uint32_t dlf_val = 0U;
    if (init->clock_frequency_hz != 0U) {
        /* 100 Hz count clock with 1/16 fractional adjustment: DIV + DLF_VALUE / 16. */
        div = init->clock_frequency_hz / 100U;
        uint32_t rem = init->clock_frequency_hz % 100U;
        uint32_t frac = (rem * 16U + 50U) / 100U;
        if (frac >= 16U) {
            div += 1U;
            frac = 0U;
        }
        dlf_val = frac;
        dlf_en = (frac != 0U) ? 1U : 0U;
    } else {
        if (init->dlf_enable > 1U || (init->dlf_enable != 0U && init->dlf_value > RTC_DLF_MAX)) {
            return NEON_INVALID_PARAM;
        }
        div = init->prescaler;
        dlf_en = init->dlf_enable;
        dlf_val = (dlf_en != 0U) ? init->dlf_value : 0U;
    }

    if (div == 0U || div > (RTC_CPSR_DIV_Msk >> RTC_CPSR_DIV_Pos)) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_RTC);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_release_reset(NEON_CRM_PERIPHERAL_RTC);
    }
    if (status != NEON_OK) {
        return status;
    }

    /* Warm-attach: preserve an already-running RTC counter (e.g. after Standby wake-up). */
    if (init->preserve_running != 0U && (instance->CPSR & RTC_CPSR_RTC_EN_Msk) != 0U) {
        return rtc_wait_tx_empty(instance, NEON_RTC_DEFAULT_SYNC_TIMEOUT_POLLS);
    }

    uint32_t cpsr = ((div << RTC_CPSR_DIV_Pos) & RTC_CPSR_DIV_Msk) |
                    ((dlf_val << RTC_CPSR_DLF_VALUE_Pos) & RTC_CPSR_DLF_VALUE_Msk) |
                    ((dlf_en != 0U) ? RTC_CPSR_DLF_EN_Msk : 0U);

    /* Program prescaler with RTC_EN=0 before starting the counter (CDC-synchronized). */
    status = rtc_write_reg(instance, &instance->CPSR, cpsr);
    if (status != NEON_OK) {
        return status;
    }
    return rtc_write_reg_sync(instance, &instance->CPSR, cpsr | RTC_CPSR_RTC_EN_Msk);
}

/** @copydoc neon_rtc_deinit */
neon_status_t neon_rtc_deinit(RTC_TypeDef *instance) {
    if (instance != RTC) {
        return NEON_INVALID_PARAM;
    }
    if (rtc_is_clock_ready() == 0U) {
        return NEON_OK;
    }

    /* Stop counter first, then restore hardware reset defaults via CDC-safe writes. */
    neon_status_t status = rtc_write_reg(instance, &instance->CPSR, instance->CPSR & ~RTC_CPSR_RTC_EN_Msk);
    if (status == NEON_OK) {
        status = rtc_write_reg(instance, &instance->ALAR1_INS0, 0U);
    }
    if (status == NEON_OK) {
        status = rtc_write_reg(instance, &instance->ALAR1_INS1, 0U);
    }
    if (status == NEON_OK) {
        status = rtc_write_reg(instance, &instance->ALAR0, 0U);
    }
    if (status == NEON_OK) {
        status = rtc_write_reg(instance, &instance->INTR_INS0, 0U);
    }
    if (status == NEON_OK) {
        status = rtc_write_reg(instance, &instance->INTR_INS1, 0U);
    }
    if (status == NEON_OK) {
        status = rtc_write_reg(instance, &instance->CSTW, RTC_CSTW_RESET_DEFAULT);
    }
    if (status == NEON_OK) {
        status = rtc_write_reg(instance, &instance->RSTW, 0U);
    }
    if (status == NEON_OK) {
        status = rtc_write_reg(instance, &instance->CTSTW, 0U);
    }
    if (status == NEON_OK) {
        status = rtc_write_reg(instance, &instance->TIMECFG, 0U);
    }
    if (status == NEON_OK) {
        status = rtc_write_reg(instance, &instance->DATECFG, 0U);
    }
    if (status == NEON_OK) {
        status = rtc_write_reg_sync(instance, &instance->CPSR, RTC_CPSR_RESET_DEFAULT);
    }
    return status;
}

/** @copydoc neon_rtc_set_time */
neon_status_t neon_rtc_set_time(RTC_TypeDef *instance, const neon_rtc_time_t *time) {
    if (instance != RTC || time == NULL || time->hour > 23U || time->minute > 59U || time->second > 59U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }

    uint32_t raw = ((rtc_decimal_to_bcd(time->hour) << RTC_TIMECFG_HOUR_Pos) & RTC_TIMECFG_HOUR_Msk) |
                   ((rtc_decimal_to_bcd(time->minute) << RTC_TIMECFG_MINUTE_Pos) & RTC_TIMECFG_MINUTE_Msk) |
                   ((rtc_decimal_to_bcd(time->second) << RTC_TIMECFG_SECOND_Pos) & RTC_TIMECFG_SECOND_Msk);
    return rtc_write_reg_sync(instance, &instance->TIMECFG, raw);
}

/** @copydoc neon_rtc_get_time */
neon_status_t neon_rtc_get_time(RTC_TypeDef *instance, neon_rtc_time_t *time) {
    if (time == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    return rtc_decode_time(instance->RTIME, time);
}

/** @copydoc neon_rtc_set_date */
neon_status_t neon_rtc_set_date(RTC_TypeDef *instance, const neon_rtc_date_t *date) {
    static const uint32_t days_in_month[12] = {31U, 28U, 31U, 30U, 31U, 30U, 31U, 31U, 30U, 31U, 30U, 31U};

    if (instance != RTC || date == NULL || date->year > 9999U || date->month < 1U || date->month > 12U ||
        date->date < 1U) {
        return NEON_INVALID_PARAM;
    }
    uint32_t days = days_in_month[date->month - 1U];
    if (date->month == 2U && (date->year % 4U) == 0U && ((date->year % 100U) != 0U || (date->year % 400U) == 0U)) {
        days = 29U;
    }
    if (date->date > days) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }

    /* Day-of-week is computed automatically by hardware when DATECFG reaches the RTC domain. */
    uint32_t raw = ((rtc_decimal_to_bcd(date->year) << RTC_DATECFG_YEAR_Pos) & RTC_DATECFG_YEAR_Msk) |
                   ((rtc_decimal_to_bcd(date->month) << RTC_DATECFG_MONTH_Pos) & RTC_DATECFG_MONTH_Msk) |
                   ((rtc_decimal_to_bcd(date->date) << RTC_DATECFG_DATE_Pos) & RTC_DATECFG_DATE_Msk);
    return rtc_write_reg_sync(instance, &instance->DATECFG, raw);
}

/** @copydoc neon_rtc_get_date */
neon_status_t neon_rtc_get_date(RTC_TypeDef *instance, neon_rtc_date_t *date) {
    if (date == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    return rtc_decode_date(instance->RDATE, date);
}

/** @copydoc neon_rtc_get_datetime */
neon_status_t neon_rtc_get_datetime(RTC_TypeDef *instance, neon_rtc_date_t *date, neon_rtc_time_t *time) {
    if (date == NULL || time == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }

    for (uint32_t attempt = 0U; attempt < RTC_SNAPSHOT_RETRIES; ++attempt) {
        uint32_t date_before = instance->RDATE;
        uint32_t time_raw = instance->RTIME;
        uint32_t date_after = instance->RDATE;
        if (date_before == date_after) {
            status = rtc_decode_date(date_before, date);
            if (status != NEON_OK) {
                return status;
            }
            return rtc_decode_time(time_raw, time);
        }
    }
    return NEON_ERROR;
}

/** @copydoc neon_rtc_set_alarm_duration */
neon_status_t neon_rtc_set_alarm_duration(RTC_TypeDef *instance, uint32_t duration_seconds) {
    if (duration_seconds == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t div = (instance->CPSR & RTC_CPSR_DIV_Msk) >> RTC_CPSR_DIV_Pos;
    if (div == 0U) {
        return NEON_ERROR;
    }
    uint32_t seconds_minus_one = duration_seconds - 1U;
    if (seconds_minus_one > (RTC_ALAR0_MAX / div)) {
        return NEON_INVALID_PARAM;
    }
    return rtc_write_reg_sync(instance, &instance->ALAR0, seconds_minus_one * div);
}

/** @copydoc neon_rtc_set_alarm_duration_raw */
neon_status_t neon_rtc_set_alarm_duration_raw(RTC_TypeDef *instance, uint32_t alarm_time_ticks) {
    if (alarm_time_ticks > RTC_ALAR0_MAX) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    return rtc_write_reg_sync(instance, &instance->ALAR0, alarm_time_ticks & RTC_ALAR0_ALARM_TIME_Msk);
}

/** @copydoc neon_rtc_set_alarm */
neon_status_t neon_rtc_set_alarm(RTC_TypeDef *instance, neon_rtc_alarm_channel_t channel,
                                 const neon_rtc_alarm_config_t *alarm) {
    if (alarm == NULL || alarm->hour > 23U || alarm->minute > 59U || alarm->second > 59U || alarm->enable > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *reg = rtc_alarm_reg(instance, channel);
    if (reg == NULL) {
        return NEON_INVALID_PARAM;
    }

    uint32_t raw = ((rtc_decimal_to_bcd(alarm->hour) << RTC_ALAR1_INS0_ALARM_HOUR_Pos) &
                    RTC_ALAR1_INS0_ALARM_HOUR_Msk) |
                   ((rtc_decimal_to_bcd(alarm->minute) << RTC_ALAR1_INS0_ALARM_MINUTE_Pos) &
                    RTC_ALAR1_INS0_ALARM_MINUTE_Msk) |
                   ((rtc_decimal_to_bcd(alarm->second) << RTC_ALAR1_INS0_ALARM_SECOND_Pos) &
                    RTC_ALAR1_INS0_ALARM_SECOND_Msk) |
                   ((alarm->enable != 0U) ? RTC_ALAR1_INS0_ALARM_EN_Msk : 0U);
    return rtc_write_reg_sync(instance, reg, raw);
}

/** @copydoc neon_rtc_disable_alarm */
neon_status_t neon_rtc_disable_alarm(RTC_TypeDef *instance, neon_rtc_alarm_channel_t channel) {
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *reg = rtc_alarm_reg(instance, channel);
    if (reg == NULL) {
        return NEON_INVALID_PARAM;
    }
    return rtc_write_reg_sync(instance, reg, *reg & ~RTC_ALAR1_INS0_ALARM_EN_Msk);
}

/** @copydoc neon_rtc_is_alarm_active */
neon_status_t neon_rtc_is_alarm_active(RTC_TypeDef *instance, neon_rtc_alarm_channel_t channel, uint32_t *active) {
    if (active == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *reg = rtc_alarm_reg(instance, channel);
    if (reg == NULL) {
        return NEON_INVALID_PARAM;
    }
    *active = ((*reg & RTC_ALAR1_INS0_ALARM_ON_Msk) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_rtc_set_event_interrupt */
neon_status_t neon_rtc_set_event_interrupt(RTC_TypeDef *instance, neon_rtc_event_channel_t channel,
                                           const neon_rtc_event_config_t *event) {
    if (event == NULL || event->hour > 23U || event->minute > 59U || event->second > 59U || event->enable > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *reg = rtc_event_reg(instance, channel);
    if (reg == NULL) {
        return NEON_INVALID_PARAM;
    }

    uint32_t raw = ((rtc_decimal_to_bcd(event->hour) << RTC_INTR_INS0_INT_HOUR_Pos) & RTC_INTR_INS0_INT_HOUR_Msk) |
                   ((rtc_decimal_to_bcd(event->minute) << RTC_INTR_INS0_INT_MINUTE_Pos) &
                    RTC_INTR_INS0_INT_MINUTE_Msk) |
                   ((rtc_decimal_to_bcd(event->second) << RTC_INTR_INS0_INT_SECOND_Pos) &
                    RTC_INTR_INS0_INT_SECOND_Msk) |
                   ((event->enable != 0U) ? RTC_INTR_INS0_INTERRUPT_EN_Msk : 0U);
    return rtc_write_reg_sync(instance, reg, raw);
}

/** @copydoc neon_rtc_disable_event_interrupt */
neon_status_t neon_rtc_disable_event_interrupt(RTC_TypeDef *instance, neon_rtc_event_channel_t channel) {
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    volatile uint32_t *reg = rtc_event_reg(instance, channel);
    if (reg == NULL) {
        return NEON_INVALID_PARAM;
    }
    return rtc_write_reg_sync(instance, reg, *reg & ~RTC_INTR_INS0_INTERRUPT_EN_Msk);
}

/** @copydoc neon_rtc_stopwatch_start */
neon_status_t neon_rtc_stopwatch_start(RTC_TypeDef *instance, uint32_t auto_save) {
    if (auto_save > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    uint32_t cstw = RTC_CSTW_ENABLE_Msk | ((auto_save != 0U) ? RTC_CSTW_AUTO_SAVE_Msk : 0U);
    return rtc_write_reg_sync(instance, &instance->CSTW, cstw);
}

/** @copydoc neon_rtc_stopwatch_stop */
neon_status_t neon_rtc_stopwatch_stop(RTC_TypeDef *instance) {
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    return rtc_write_reg_sync(instance, &instance->CSTW, instance->CSTW & ~RTC_CSTW_ENABLE_Msk);
}

/** @copydoc neon_rtc_stopwatch_reset */
neon_status_t neon_rtc_stopwatch_reset(RTC_TypeDef *instance) {
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    return rtc_write_reg_sync(instance, &instance->RSTW, RTC_RSTW_RESET_Msk);
}

/** @copydoc neon_rtc_stopwatch_capture */
neon_status_t neon_rtc_stopwatch_capture(RTC_TypeDef *instance) {
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }
    return rtc_write_reg_sync(instance, &instance->CTSTW, RTC_CTSTW_CAPTURE_Msk);
}

/** @copydoc neon_rtc_stopwatch_get_time */
neon_status_t neon_rtc_stopwatch_get_time(RTC_TypeDef *instance, neon_rtc_stopwatch_time_t *time) {
    if (time == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = rtc_validate_runtime(instance);
    if (status != NEON_OK) {
        return status;
    }

    uint32_t raw = instance->TSTW;
    uint32_t hour = 0U;
    uint32_t minute = 0U;
    uint32_t second = 0U;
    uint32_t hundredths = 0U;
    if (rtc_bcd_to_decimal((raw & RTC_TSTW_HOUR_Msk) >> RTC_TSTW_HOUR_Pos, &hour) != NEON_OK ||
        rtc_bcd_to_decimal((raw & RTC_TSTW_MINUTE_Msk) >> RTC_TSTW_MINUTE_Pos, &minute) != NEON_OK ||
        rtc_bcd_to_decimal((raw & RTC_TSTW_SECOND_Msk) >> RTC_TSTW_SECOND_Pos, &second) != NEON_OK ||
        rtc_bcd_to_decimal((raw & RTC_TSTW_MILLISECOND_Msk) >> RTC_TSTW_MILLISECOND_Pos, &hundredths) != NEON_OK) {
        return NEON_ERROR;
    }
    time->hour = (neon_field8_t)hour;
    time->minute = (neon_field8_t)minute;
    time->second = (neon_field8_t)second;
    time->hundredths = (neon_field8_t)hundredths;
    return NEON_OK;
}

/** @copydoc neon_rtc_get_clock_status */
neon_status_t neon_rtc_get_clock_status(RTC_TypeDef *instance, neon_rtc_clock_status_t *status) {
    if (status == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t ready = rtc_validate_runtime(instance);
    if (ready != NEON_OK) {
        return ready;
    }
    /* Reading CLKS clears it; snapshot once to keep fields consistent. */
    uint32_t raw = instance->CLKS;
    status->clock_failure = ((raw & RTC_CLKS_CLK_FAILURE_Msk) != 0U) ? 1U : 0U;
    status->failed_command =
        ((raw & RTC_CLKS_CMD_FAILURE_Msk) != 0U) ? NEON_RTC_FAILED_COMMAND_READ : NEON_RTC_FAILED_COMMAND_WRITE;
    status->failure_address = (neon_field8_t)((raw & RTC_CLKS_ADDR_FAILURE_Msk) >> RTC_CLKS_ADDR_FAILURE_Pos);
    return NEON_OK;
}

/** @copydoc neon_rtc_get_status */
neon_status_t neon_rtc_get_status(RTC_TypeDef *instance, neon_rtc_status_t *status) {
    if (status == NULL) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t ready = rtc_validate_runtime(instance);
    if (ready != NEON_OK) {
        return ready;
    }
    uint32_t raw = instance->STT;
    status->tx_fifo_full = ((raw & RTC_STT_INT_TXFF_FULL_Msk) != 0U) ? 1U : 0U;
    status->tx_fifo_empty = ((raw & RTC_STT_INT_TXFF_EMPTY_Msk) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_rtc_sync */
neon_status_t neon_rtc_sync(RTC_TypeDef *instance, uint32_t timeout_polls) {
    neon_status_t ready = rtc_validate_runtime(instance);
    if (ready != NEON_OK) {
        return ready;
    }
    return rtc_wait_tx_empty(instance, timeout_polls);
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/
static uint32_t rtc_is_clock_ready(void) {
    uint32_t clock_enabled = 0U;
    uint32_t reset_asserted = 1U;
    if (neon_crm_is_peripheral_clock_enabled(NEON_CRM_PERIPHERAL_RTC, &clock_enabled) != NEON_OK ||
        clock_enabled == 0U) {
        return 0U;
    }
    if (neon_crm_is_peripheral_reset_asserted(NEON_CRM_PERIPHERAL_RTC, &reset_asserted) != NEON_OK ||
        reset_asserted != 0U) {
        return 0U;
    }
    return 1U;
}

static neon_status_t rtc_validate_runtime(const RTC_TypeDef *instance) {
    if (instance != RTC) {
        return NEON_INVALID_PARAM;
    }
    if (rtc_is_clock_ready() == 0U) {
        return NEON_ERROR;
    }
    return NEON_OK;
}

static neon_status_t rtc_wait_tx_not_full(RTC_TypeDef *instance, uint32_t timeout_polls) {
    while ((instance->STT & RTC_STT_INT_TXFF_FULL_Msk) != 0U) {
        if (timeout_polls-- == 0U) {
            return NEON_TIMEOUT;
        }
    }
    return NEON_OK;
}

static neon_status_t rtc_wait_tx_empty(RTC_TypeDef *instance, uint32_t timeout_polls) {
    while ((instance->STT & RTC_STT_INT_TXFF_EMPTY_Msk) == 0U) {
        if (timeout_polls-- == 0U) {
            return NEON_TIMEOUT;
        }
    }
    return NEON_OK;
}

static neon_status_t rtc_write_reg(RTC_TypeDef *instance, volatile uint32_t *reg, uint32_t value) {
    neon_status_t status = rtc_wait_tx_not_full(instance, NEON_RTC_DEFAULT_SYNC_TIMEOUT_POLLS);
    if (status != NEON_OK) {
        return status;
    }
    *reg = value;
    return NEON_OK;
}

static neon_status_t rtc_write_reg_sync(RTC_TypeDef *instance, volatile uint32_t *reg, uint32_t value) {
    neon_status_t status = rtc_write_reg(instance, reg, value);
    if (status != NEON_OK) {
        return status;
    }
    return rtc_wait_tx_empty(instance, NEON_RTC_DEFAULT_SYNC_TIMEOUT_POLLS);
}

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
    uint32_t hundredths = 0U;
    if (rtc_bcd_to_decimal((raw & RTC_RTIME_HOUR_Msk) >> RTC_RTIME_HOUR_Pos, &hour) != NEON_OK ||
        rtc_bcd_to_decimal((raw & RTC_RTIME_MINUTE_Msk) >> RTC_RTIME_MINUTE_Pos, &minute) != NEON_OK ||
        rtc_bcd_to_decimal((raw & RTC_RTIME_SECOND_Msk) >> RTC_RTIME_SECOND_Pos, &second) != NEON_OK ||
        rtc_bcd_to_decimal((raw & RTC_RTIME_MILLISECOND_Msk) >> RTC_RTIME_MILLISECOND_Pos, &hundredths) != NEON_OK) {
        return NEON_ERROR;
    }
    time->hour = (neon_field8_t)hour;
    time->minute = (neon_field8_t)minute;
    time->second = (neon_field8_t)second;
    time->hundredths = (neon_field8_t)hundredths;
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
    date->year = (neon_field16_t)year;
    date->month = (neon_field8_t)month;
    date->date = (neon_field8_t)day_of_month;
    date->day = (neon_field8_t)((raw & RTC_RDATE_DAY_Msk) >> RTC_RDATE_DAY_Pos);
    return NEON_OK;
}

static volatile uint32_t *rtc_alarm_reg(RTC_TypeDef *instance, neon_rtc_alarm_channel_t channel) {
    if (channel == NEON_RTC_ALARM_0) {
        return &instance->ALAR1_INS0;
    }
    if (channel == NEON_RTC_ALARM_1) {
        return &instance->ALAR1_INS1;
    }
    return NULL;
}

static volatile uint32_t *rtc_event_reg(RTC_TypeDef *instance, neon_rtc_event_channel_t channel) {
    if (channel == NEON_RTC_EVENT_0) {
        return &instance->INTR_INS0;
    }
    if (channel == NEON_RTC_EVENT_1) {
        return &instance->INTR_INS1;
    }
    return NULL;
}
