/**
 * @file neon_crm.h
 * @brief Public declarations for CRM (Clock and Reset Module).
 * @details
 * NEON_CRM - HAL clock management, PLL configuration, peripheral clock gating,
 * software reset control, and CRM interrupt helpers for GT32U2086 (TRM Chapter 2).
 *
 * The public API uses logical clock sources and peripheral identifiers rather than
 * hardware register groupings (CLK_GATE_0/1, SW_RST_N_0/1/2).
 * @note Blocking polling/configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral;
 * timeout_polls values are polling budgets, not milliseconds, where applicable.
 */

#ifndef __NEON_CRM_H__
#define __NEON_CRM_H__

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
#define NEON_CRM_HSI_HZ 20000000UL
#define NEON_CRM_MAX_SYSTEM_CLOCK_HZ 60000000UL
#define NEON_CRM_DEFAULT_PLL_TIMEOUT 1000000UL

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef enum {
    NEON_CRM_PLL_DISABLE = 0,
    NEON_CRM_PLL_ENABLE = 1,
} neon_crm_pll_state_t;

typedef enum {
    NEON_CRM_CLOCK_SOURCE_HSI = 0,
    NEON_CRM_CLOCK_SOURCE_PLL = 1,
} neon_crm_clock_source_t;

/**
 * @brief PLL lock detection mode (PLL_CTRL.LOCK_TYPE, TRM §2.4.2).
 */
typedef enum {
    NEON_CRM_PLL_LOCK_HARDWARE = 0, /* LOCK follows the hardware PLL lock detector signal. */
    NEON_CRM_PLL_LOCK_COUNT = 1,    /* LOCK asserts after pll_lock_count oscillator cycles (reset default). */
} neon_crm_pll_lock_type_t;

typedef struct {
    neon_crm_pll_state_t pll_state;
    neon_field8_t pll_output_divider; /* Raw OD field (0..3): output divisor is 2^OD (1, 2, 4, or 8). */
    neon_field8_t pllm_divider;       /* Direct PLL M feedback divider (2..63; VCO Fin*M/N must be 80..120 MHz). */
    neon_field8_t plln_divider;       /* Direct PLL N reference divider (1..63; PFD Fin/N must be 4..16 MHz). */
    neon_field8_t pll_bypass;         /* 0: Fout = Fin * M / N / 2^OD; 1: Fout = Fin / N. */
    neon_field16_t pll_lock_count;    /* Raw PLL_CTRL.COUNT field (used when pll_lock_type == LOCK_COUNT). */
    neon_crm_pll_lock_type_t pll_lock_type;
    neon_crm_clock_source_t clock_source;
    uint32_t clock_divider; /* 0 = bypass; n > 0 divides selected clock by 2 * n. */
    uint32_t pll_timeout_polls;
} neon_crm_config_t;

/* Peripheral identifiers independent of hardware clock/reset register grouping.
 * FLASH is exposed for Flash driver clock management; never disable or reset FLASH
 * while executing instructions from the internal Flash array. */
typedef enum {
    NEON_CRM_PERIPHERAL_AES = 0,
    NEON_CRM_PERIPHERAL_QSPI = 1,
    NEON_CRM_PERIPHERAL_FLASH = 2,
    NEON_CRM_PERIPHERAL_CRC = 3,
    NEON_CRM_PERIPHERAL_TRNG = 4,
    NEON_CRM_PERIPHERAL_WDT = 5,
    NEON_CRM_PERIPHERAL_ADC = 6,
    NEON_CRM_PERIPHERAL_TIMER0 = 7,
    NEON_CRM_PERIPHERAL_TIMER1 = 8,
    NEON_CRM_PERIPHERAL_TIMER2 = 9,
    NEON_CRM_PERIPHERAL_TIMER3 = 10,
    NEON_CRM_PERIPHERAL_TIMER4 = 11,
    NEON_CRM_PERIPHERAL_TIMER5 = 12,
    NEON_CRM_PERIPHERAL_TIMER6 = 13,
    NEON_CRM_PERIPHERAL_TIMER7 = 14,
    NEON_CRM_PERIPHERAL_PWM0 = 15,
    NEON_CRM_PERIPHERAL_PWM1 = 16,
    NEON_CRM_PERIPHERAL_SPI0 = 17,
    NEON_CRM_PERIPHERAL_SPI1 = 18,
    NEON_CRM_PERIPHERAL_UART0 = 19,
    NEON_CRM_PERIPHERAL_UART1 = 20,
    NEON_CRM_PERIPHERAL_UART2 = 21,
    NEON_CRM_PERIPHERAL_UART3 = 22,
    NEON_CRM_PERIPHERAL_UART4 = 23,
    NEON_CRM_PERIPHERAL_I2C0 = 24,
    NEON_CRM_PERIPHERAL_GPIOA = 25,
    NEON_CRM_PERIPHERAL_GPIOB = 26,
    NEON_CRM_PERIPHERAL_GPIOC = 27,
    NEON_CRM_PERIPHERAL_GPIOD = 28,
    NEON_CRM_PERIPHERAL_GPIOE = 29,
    NEON_CRM_PERIPHERAL_GPIOF = 30,
    NEON_CRM_PERIPHERAL_RTC = 31,
    NEON_CRM_PERIPHERAL_DMA0 = 32,
    NEON_CRM_PERIPHERAL_DMA1 = 33,
    NEON_CRM_PERIPHERAL_COUNT = 34,
} neon_crm_peripheral_t;

typedef uint32_t neon_crm_reset_source_t;
#define NEON_CRM_RESET_SOURCE_NONE (0U)
#define NEON_CRM_RESET_SOURCE_GLOBAL ((1U << 0))
#define NEON_CRM_RESET_SOURCE_SYSTEM ((1U << 1))
#define NEON_CRM_RESET_SOURCE_WATCHDOG ((1U << 2))
#define NEON_CRM_RESET_SOURCE_CPU ((1U << 3))

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill the default CRM configuration matching hardware reset defaults.
 * @param[out] config Module configuration (HSI 20 MHz, PLL disabled, OD=3, M=10, N=1,
 *                    lock_count=404, LOCK_COUNT mode, clock_divider=0).
 */
void neon_crm_get_default_config(neon_crm_config_t *config);

/**
 * @brief Configure the system clock source, PLL, and divider (capped at 60 MHz per TRM §2.4.1).
 * @param[in] config Module configuration.
 * @return NEON_OK on success, NEON_INVALID_PARAM if out of range or > 60 MHz, or NEON_TIMEOUT.
 * @note On FPGA fixed-clock builds (GT32U2086_FPGA_FIXED_CLOCK_HZ), validates @p config and
 *       updates SystemCoreClock without modifying silicon PLL or clock mux registers.
 */
neon_status_t neon_crm_init(const neon_crm_config_t *config);

/**
 * @brief Configure the system clock to an exact target frequency (up to 60 MHz) with Flash timing coordination.
 * @param[in] target_hz Desired system clock frequency in Hz (e.g., 20000000 for HSI, 60000000 for PLL).
 * @return NEON_OK on success, NEON_INVALID_PARAM if unreachable or > 60 MHz, or NEON_TIMEOUT.
 * @details
 * Automatically adjusts embedded Flash timing registers from SRAM (TRM §4.4.3) before increasing
 * frequency or after decreasing frequency so Flash instruction fetches remain valid.
 */
neon_status_t neon_crm_configure_system_clock_hz(uint32_t target_hz);

/**
 * @brief Deinitialize CRM back to the default 20 MHz HSI configuration.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_crm_deinit(void);

/**
 * @brief Read the active CRM clock and PLL configuration from hardware registers.
 * @param[out] config Destination configuration struct.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crm_get_config(neon_crm_config_t *config);

/**
 * @brief Update and return the active system clock frequency in Hz.
 * @return Active system clock frequency in Hz.
 */
uint32_t neon_crm_get_system_clock_frequency(void);

/**
 * @brief Read CRM hardware version register.
 * @return CRM->VERSION raw value.
 */
uint32_t neon_crm_get_version(void);

/**
 * @brief Read latched system reset source bitmask.
 * @return Bitmask of NEON_CRM_RESET_SOURCE_* flags.
 */
uint32_t neon_crm_get_reset_source(void);

/**
 * @brief Check whether the PLL lock indicator (CRM->PLL.LOCK) is set.
 * @return 1 if locked, 0 otherwise.
 */
uint8_t neon_crm_is_pll_ready(void);

/**
 * @brief Check whether the CRM interrupt output (CRM->CRM.INT, NVIC IRQ 5) is active.
 * @return 1 if active, 0 otherwise.
 */
uint8_t neon_crm_is_interrupt_pending(void);

/**
 * @brief Check whether the raw CRM interrupt flag (CRM->CRM.INT_RAW) is set.
 * @return 1 if set, 0 otherwise.
 */
uint8_t neon_crm_is_raw_interrupt_pending(void);

/**
 * @brief Clear the raw CRM interrupt flag (W1C on CRM->CRM.INT_RAW).
 */
void neon_crm_clear_interrupt(void);

/**
 * @brief Enable a peripheral's clock gate (always-on peripherals return NEON_OK).
 * @param[in] peripheral Peripheral identifier.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crm_peripheral_clock_enable(neon_crm_peripheral_t peripheral);

/**
 * @brief Disable a peripheral's clock gate (always-on peripherals return NEON_OK).
 * @param[in] peripheral Peripheral identifier.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crm_peripheral_clock_disable(neon_crm_peripheral_t peripheral);

/**
 * @brief Check whether a peripheral clock is enabled.
 * @param[in] peripheral Peripheral identifier.
 * @param[out] enabled Receives 1 if enabled, 0 if disabled.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crm_is_peripheral_clock_enabled(neon_crm_peripheral_t peripheral, uint32_t *enabled);

/**
 * @brief Assert a peripheral's active-low software reset.
 * @param[in] peripheral Peripheral identifier.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED if unresettable, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crm_peripheral_force_reset(neon_crm_peripheral_t peripheral);

/**
 * @brief Release a peripheral's active-low software reset.
 * @param[in] peripheral Peripheral identifier.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED if unresettable, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crm_peripheral_release_reset(neon_crm_peripheral_t peripheral);

/**
 * @brief Pulse a peripheral's software reset with a clock-scaled synchronization hold.
 * @param[in] peripheral Peripheral identifier.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED if unresettable, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crm_peripheral_reset(neon_crm_peripheral_t peripheral);

/**
 * @brief Check whether a peripheral software reset is currently asserted.
 * @param[in] peripheral Peripheral identifier.
 * @param[out] asserted Receives 1 if reset is asserted, 0 if released.
 * @return NEON_OK on success, NEON_NOT_SUPPORTED if unresettable, or NEON_INVALID_PARAM.
 */
neon_status_t neon_crm_is_peripheral_reset_asserted(neon_crm_peripheral_t peripheral, uint32_t *asserted);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_CRM_H__ */
