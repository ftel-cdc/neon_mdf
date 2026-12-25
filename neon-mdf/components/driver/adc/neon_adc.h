/**
 * @file neon_adc.h
 * @brief Public declarations for the GT32U2086 12-bit ADC driver.
 * @details
 * Supports the two bonded analog input channels (`ADC_IN0` = channel 0, `ADC_IN1` = channel 1),
 * 1..16 sample batch capture (`SAMPLE0..SAMPLE15`), hardware-averaged batch readout (`DATA`),
 * automatic clock-scaled `TIMING` computation, and `ADC0_IRQn` (IRQ 28) interrupt support
 * (TRM Ch. 18 & Datasheet Table 3-19).
 *
 * **Hardware Timing Limit (8-bit `ADC->TIMING` fields):**
 * Datasheet Table 3-19 specifies `TSU(ADC) >= 2 us`, `TSMP >= 1 us`, and `TCONV >= 10 us`
 * (max 100 kS/s). Because `SAMPCLK_HIGH` and `SAMPCLK_LOW` are 8-bit fields (`0..255` each),
 * the maximum programmable conversion period is `255 + 255 = 510` system clock cycles:
 * - For `fSYS <= 51 MHz` (e.g. 20 MHz crystal), `neon_adc_get_default_config()` and
 *   `neon_adc_compute_timing()` satisfy all three datasheet minimums (`TCONV >= 10 us`).
 * - For `fSYS > 51 MHz` (e.g. 60 MHz PLL), `SAMPCLK_HIGH + SAMPCLK_LOW` clamps to
 *   `255 + 255 = 510` cycles (`8.5 us` at 60 MHz, ~117.6 kS/s). Applications requiring strict
 *   `<= 100 kS/s` datasheet timing should run `fSYS <= 51 MHz` during ADC capture.
 *
 * @note Blocking polling/configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral;
 * `timeout_polls` values are polling budgets, not milliseconds.
 */

#ifndef __NEON_ADC_H__
#define __NEON_ADC_H__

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
/** @brief Bonded analog input channels on GT32U2086 (80-QFN pins 45 and 46). */
#define NEON_ADC_CHANNEL_0 0U
#define NEON_ADC_CHANNEL_1 1U
#define NEON_ADC_CHANNEL_MAX 1U

/** @brief Maximum number of sample slots per conversion batch (`SAMPLE0..SAMPLE15`). */
#define NEON_ADC_SAMPLE_SLOTS_MAX 16U

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef struct {
    uint32_t channel;           /* Bonded analog channel: NEON_ADC_CHANNEL_0 (0) or NEON_ADC_CHANNEL_1 (1). */
    uint32_t sample_source;     /* CFG.SAMP_SEL: 0 or 1 (default 1). */
    uint32_t sample_count;      /* Number of samples per batch: 1..16. */
    uint32_t sample_clock_low;  /* TIMING.SAMPCLK_LOW: 12..255 cycles (or all three timing fields 0 for auto). */
    uint32_t sample_clock_high; /* TIMING.SAMPCLK_HIGH: 4..255 cycles. */
    uint32_t setup_wait;        /* TIMING.SETUP_WAIT: 32..255 cycles. */
} neon_adc_config_t;

typedef struct {
    neon_field16_t major;
    neon_field16_t minor;
    uint32_t raw_value;
} neon_adc_version_t;

typedef struct {
    neon_field8_t busy;  /* STATUS.BUSY: 1 while conversion batch is in progress. */
    neon_field8_t done;  /* STATUS.DONE: 1 when conversion batch completed. */
    neon_field8_t ready; /* STATUS.READY: 1 when result registers are ready to read. */
    uint32_t raw_value;
} neon_adc_status_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Compute datasheet-compliant `TIMING` cycles for a given system clock frequency.
 * @param[in] core_clock_hz System clock frequency in Hz (0 uses live `SystemCoreClock`).
 * @param[in,out] config Destination configuration whose `setup_wait`, `sample_clock_high`,
 *                       and `sample_clock_low` fields are populated.
 * @details
 * Targets `TSU >= 2 us`, `TSMP >= 1 us`, and `TCONV >= 10 us`, clamping `SAMPCLK_HIGH + SAMPCLK_LOW`
 * to `255 + 255 = 510` cycles when `core_clock_hz > 51 MHz`.
 */
void neon_adc_compute_timing(uint32_t core_clock_hz, neon_adc_config_t *config);

/**
 * @brief Fill a default ADC configuration with timing derived from live `SystemCoreClock`.
 * @param[out] config Destination configuration struct.
 */
void neon_adc_get_default_config(neon_adc_config_t *config);

/**
 * @brief Initialize ADC (enables clock, waits idle, resets block, and programs configuration).
 * @param[in] instance Peripheral register instance (`ADC`).
 * @param[in] init Initialization configuration (channels 0..1 only).
 * @return NEON_OK on success, or a status error code.
 * @details
 * If `sample_clock_low`, `sample_clock_high`, and `setup_wait` are all 0, timing is computed
 * automatically from live `SystemCoreClock`.
 */
neon_status_t neon_adc_init(ADC_TypeDef *instance, const neon_adc_config_t *init);

/**
 * @brief Deinitialize ADC, mask `ADC0_IRQn`, pulse CRM reset, and gate its peripheral clock.
 * @param[in] instance Peripheral register instance (`ADC`).
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_adc_deinit(ADC_TypeDef *instance);

/**
 * @brief Start a configured ADC conversion batch (`CTRL.ADC_EN = 0` then `1`).
 * @param[in] instance Peripheral register instance (`ADC`).
 * @return NEON_OK on success, NEON_BUSY if already converting, NEON_ERROR if clock is gated,
 *         or NEON_INVALID_PARAM.
 */
neon_status_t neon_adc_start_conversion(ADC_TypeDef *instance);

/**
 * @brief Wait for completion and read individual 12-bit samples (`SAMPLE0..SAMPLE15`).
 * @param[in] instance Peripheral register instance (`ADC`).
 * @param[out] data Output array receiving one 12-bit sample (`0..4095`) per element.
 * @param[in] length Number of samples to read (`1..sample_count`).
 * @param[in] timeout_polls Polling iteration budget; `0` checks readiness once (non-blocking / ISR-safe).
 * @return NEON_OK on success, NEON_TIMEOUT on expiry (with stuck-BUSY CRM reset recovery),
 *         or a status error code.
 */
neon_status_t neon_adc_read_samples(ADC_TypeDef *instance, uint32_t *data, uint32_t length, uint32_t timeout_polls);

/**
 * @brief Wait for completion and read the hardware-averaged 12-bit batch result (`ADC->DATA`, TRM §18.4.5).
 * @param[in] instance Peripheral register instance (`ADC`).
 * @param[out] value Receives the 12-bit averaged result (`0..4095`).
 * @param[in] timeout_polls Polling iteration budget; `0` checks readiness once (non-blocking / ISR-safe).
 * @return NEON_OK on success, NEON_TIMEOUT on expiry (with recovery), or a status error code.
 */
neon_status_t neon_adc_read_average(ADC_TypeDef *instance, uint32_t *value, uint32_t timeout_polls);

/**
 * @brief Single-shot convenience helper: start a batch and return the hardware-averaged result.
 * @param[in] instance Peripheral register instance (`ADC`).
 * @param[out] value Receives the 12-bit result (`0..4095`).
 * @param[in] timeout_polls Polling iteration budget.
 * @return NEON_OK on success, or a status error code.
 */
neon_status_t neon_adc_read_single(ADC_TypeDef *instance, uint32_t *value, uint32_t timeout_polls);

/**
 * @brief Query non-blocking ADC status (`BUSY`, `DONE`, `READY`).
 * @param[in] instance Peripheral register instance (`ADC`).
 * @param[out] status Receives the decoded `STATUS` snapshot.
 * @return NEON_OK on success, NEON_ERROR if clock is gated, or NEON_INVALID_PARAM.
 */
neon_status_t neon_adc_get_status(ADC_TypeDef *instance, neon_adc_status_t *status);

/**
 * @brief Enable `ADC0_IRQn` (IRQ 28) in the NVIC for interrupt-driven batch completion.
 * @param[in] instance Peripheral register instance (`ADC`).
 * @return NEON_OK on success, NEON_ERROR if clock is gated, or NEON_INVALID_PARAM.
 * @details
 * Per TRM §18.4.8, the ADC has no peripheral-level IRQ mask or clear register; IRQ 28 is
 * active-high level-sensitive and is cleared when software reads results via
 * neon_adc_read_samples() or neon_adc_read_average() (which clears `CTRL.ADC_EN`).
 */
neon_status_t neon_adc_enable_interrupt(ADC_TypeDef *instance);

/**
 * @brief Disable `ADC0_IRQn` (IRQ 28) in the NVIC.
 * @param[in] instance Peripheral register instance (`ADC`).
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_adc_disable_interrupt(ADC_TypeDef *instance);

/**
 * @brief Read the ADC IP revision register (`ADC->VERSION`).
 * @param[in] instance Peripheral register instance (`ADC`).
 * @param[out] version Receives major/minor revision fields.
 * @return NEON_OK on success, NEON_ERROR if clock is gated, or NEON_INVALID_PARAM.
 */
neon_status_t neon_adc_get_version(ADC_TypeDef *instance, neon_adc_version_t *version);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_ADC_H__ */
