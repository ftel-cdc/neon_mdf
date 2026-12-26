/**
 * @file neon_crm.c
 * @brief GT32U2086 CRM (Clock and Reset Module) driver implementation.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define CRM_PLL_OD_MAX (CRM_PLL_OD_Msk >> CRM_PLL_OD_Pos)
#define CRM_PLL_M_DIV_MIN 2UL
#define CRM_PLL_M_DIV_MAX (CRM_PLL_M_DIV_Msk >> CRM_PLL_M_DIV_Pos)
#define CRM_PLL_N_DIV_MIN 1UL
#define CRM_PLL_N_DIV_MAX (CRM_PLL_N_DIV_Msk >> CRM_PLL_N_DIV_Pos)
#define CRM_PLL_PFD_MIN_HZ 4000000UL
#define CRM_PLL_PFD_MAX_HZ 16000000UL
#define CRM_PLL_VCO_MIN_HZ 80000000UL
#define CRM_PLL_VCO_MAX_HZ 120000000UL
#define CRM_PLL_LOCK_COUNT_MAX (CRM_PLL_CTRL_COUNT_Msk >> CRM_PLL_CTRL_COUNT_Pos)
#define CRM_CLOCK_DIVIDER_MAX (CRM_CLK_DIV_Msk >> CRM_CLK_DIV_Pos)
#define CRM_FLASH_IDLE_TIMEOUT 1000000UL
/* CRM_TypeDef names offset 0x58 "CRM", which collides with the #define CRM peripheral macro. */
#define CRM_INT_REG_OFFSET 0x58UL
#define CRM_INT_REG (*(volatile uint32_t *)(CRM_BASE + CRM_INT_REG_OFFSET))

_Static_assert(sizeof(CRM_TypeDef) == (CRM_INT_REG_OFFSET + sizeof(uint32_t)),
               "CRM interrupt register offset mismatch");

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef enum {
    GT32U2086_CRM_CLOCK_REGISTER_NONE = 0,
    GT32U2086_CRM_CLOCK_REGISTER_GATE_0,
    GT32U2086_CRM_CLOCK_REGISTER_GATE_1,
} gt32u2086_crm_clock_register_t;

typedef enum {
    GT32U2086_CRM_RESET_REGISTER_NONE = 0,
    GT32U2086_CRM_RESET_REGISTER_GROUP_0,
    GT32U2086_CRM_RESET_REGISTER_GROUP_1,
    GT32U2086_CRM_RESET_REGISTER_GROUP_2,
} gt32u2086_crm_reset_register_t;

typedef struct {
    uint32_t clock_register;
    uint32_t reset_register;
    uint32_t clock_mask;
    uint32_t reset_mask;
} gt32u2086_crm_peripheral_map_t;

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static const gt32u2086_crm_peripheral_map_t gt32u2086_crm_peripheral_map[NEON_CRM_PERIPHERAL_COUNT] = {
    [NEON_CRM_PERIPHERAL_AES] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_0, GT32U2086_CRM_RESET_REGISTER_GROUP_0,
                                 CRM_CLK_GATE_0_AES_CLK_EN_Msk, CRM_SW_RST_N_0_AES_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_QSPI] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_0, GT32U2086_CRM_RESET_REGISTER_GROUP_0,
                                  CRM_CLK_GATE_0_QSPI_CLK_EN_Msk, CRM_SW_RST_N_0_QSPI_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_FLASH] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_0, GT32U2086_CRM_RESET_REGISTER_GROUP_0,
                                   CRM_CLK_GATE_0_FLASH_CLK_EN_Msk, CRM_SW_RST_N_0_FLASH_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_CRC] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_0, GT32U2086_CRM_RESET_REGISTER_GROUP_0,
                                 CRM_CLK_GATE_0_CRC_CLK_EN_Msk, CRM_SW_RST_N_0_CRC_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_TRNG] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_0, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                  CRM_CLK_GATE_0_RNG_CLK_EN_Msk, CRM_SW_RST_N_2_RNG_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_WDT] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_0, GT32U2086_CRM_RESET_REGISTER_GROUP_0,
                                 CRM_CLK_GATE_0_WDT_CLK_EN_Msk, CRM_SW_RST_N_0_WDT_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_ADC] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_0, GT32U2086_CRM_RESET_REGISTER_GROUP_0,
                                 CRM_CLK_GATE_0_ADC_CLK_EN_Msk, CRM_SW_RST_N_0_ADC_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_TIMER0] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_1,
                                    CRM_CLK_GATE_1_TIMER0_CLK_EN_Msk, CRM_SW_RST_N_1_TIMER0_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_TIMER1] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_1,
                                    CRM_CLK_GATE_1_TIMER1_CLK_EN_Msk, CRM_SW_RST_N_1_TIMER1_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_TIMER2] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_1,
                                    CRM_CLK_GATE_1_TIMER2_CLK_EN_Msk, CRM_SW_RST_N_1_TIMER2_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_TIMER3] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_1,
                                    CRM_CLK_GATE_1_TIMER3_CLK_EN_Msk, CRM_SW_RST_N_1_TIMER3_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_TIMER4] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_1,
                                    CRM_CLK_GATE_1_TIMER4_CLK_EN_Msk, CRM_SW_RST_N_1_TIMER4_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_TIMER5] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_1,
                                    CRM_CLK_GATE_1_TIMER5_CLK_EN_Msk, CRM_SW_RST_N_1_TIMER5_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_TIMER6] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_1,
                                    CRM_CLK_GATE_1_TIMER6_CLK_EN_Msk, CRM_SW_RST_N_1_TIMER6_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_TIMER7] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_1,
                                    CRM_CLK_GATE_1_TIMER7_CLK_EN_Msk, CRM_SW_RST_N_1_TIMER7_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_PWM0] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_1,
                                  CRM_CLK_GATE_1_PWM0_CLK_EN_Msk, CRM_SW_RST_N_1_PWM0_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_PWM1] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_1,
                                  CRM_CLK_GATE_1_PWM1_CLK_EN_Msk, CRM_SW_RST_N_1_PWM1_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_SPI0] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                  CRM_CLK_GATE_1_SPI0_CLK_EN_Msk, CRM_SW_RST_N_2_SPI0_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_SPI1] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                  CRM_CLK_GATE_1_SPI1_CLK_EN_Msk, CRM_SW_RST_N_2_SPI1_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_UART0] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                   CRM_CLK_GATE_1_USART0_CLK_EN_Msk, CRM_SW_RST_N_2_USART0_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_UART1] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                   CRM_CLK_GATE_1_USART1_CLK_EN_Msk, CRM_SW_RST_N_2_USART1_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_UART2] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                   CRM_CLK_GATE_1_USART2_CLK_EN_Msk, CRM_SW_RST_N_2_USART2_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_UART3] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                   CRM_CLK_GATE_1_USART3_CLK_EN_Msk, CRM_SW_RST_N_2_USART3_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_UART4] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                   CRM_CLK_GATE_1_USART4_CLK_EN_Msk, CRM_SW_RST_N_2_USART4_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_I2C0] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                  CRM_CLK_GATE_1_I2C0_CLK_EN_Msk, CRM_SW_RST_N_2_I2C0_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_GPIOA] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                   CRM_CLK_GATE_1_GPIO0_OSC_CLK_EN_Msk, CRM_SW_RST_N_2_GPIO0_OSC_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_GPIOB] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                   CRM_CLK_GATE_1_GPIO1_OSC_CLK_EN_Msk, CRM_SW_RST_N_2_GPIO1_OSC_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_GPIOC] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                   CRM_CLK_GATE_1_GPIO2_OSC_CLK_EN_Msk, CRM_SW_RST_N_2_GPIO2_OSC_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_GPIOD] = {GT32U2086_CRM_CLOCK_REGISTER_GATE_1, GT32U2086_CRM_RESET_REGISTER_GROUP_2,
                                   CRM_CLK_GATE_1_GPIO3_OSC_CLK_EN_Msk, CRM_SW_RST_N_2_GPIO3_OSC_CLK_SWRST_Msk},
    /* GPIOE and GPIOF have no dedicated clock gate or reset bit in CRM (TRM §2.4.4). */
    [NEON_CRM_PERIPHERAL_GPIOE] = {GT32U2086_CRM_CLOCK_REGISTER_NONE, GT32U2086_CRM_RESET_REGISTER_NONE, 0U, 0U},
    [NEON_CRM_PERIPHERAL_GPIOF] = {GT32U2086_CRM_CLOCK_REGISTER_NONE, GT32U2086_CRM_RESET_REGISTER_NONE, 0U, 0U},
    [NEON_CRM_PERIPHERAL_RTC] = {GT32U2086_CRM_CLOCK_REGISTER_NONE, GT32U2086_CRM_RESET_REGISTER_GROUP_1, 0U,
                                 CRM_SW_RST_N_1_RTC_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_DMA0] = {GT32U2086_CRM_CLOCK_REGISTER_NONE, GT32U2086_CRM_RESET_REGISTER_GROUP_2, 0U,
                                  CRM_SW_RST_N_2_DMA0_CLK_SWRST_Msk},
    [NEON_CRM_PERIPHERAL_DMA1] = {GT32U2086_CRM_CLOCK_REGISTER_NONE, GT32U2086_CRM_RESET_REGISTER_GROUP_2, 0U,
                                  CRM_SW_RST_N_2_DMA1_CLK_SWRST_Msk},
};

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static const gt32u2086_crm_peripheral_map_t *crm_get_peripheral_map(neon_crm_peripheral_t peripheral);
static volatile uint32_t *crm_get_clock_register(uint32_t selector);
static volatile uint32_t *crm_get_reset_register(uint32_t selector);
static uint32_t crm_compute_system_clock_hz(const neon_crm_config_t *config);
static uint8_t crm_config_is_valid(const neon_crm_config_t *config);
static neon_status_t crm_solve_clock_config(uint32_t target_hz, neon_crm_config_t *config);
#ifndef GT32U2086_FPGA_FIXED_CLOCK_HZ
static NEON_RAMFUNC neon_status_t crm_apply_flash_timing_for_clock(uint32_t sysclk_hz);
#endif

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_crm_get_default_config */
void neon_crm_get_default_config(neon_crm_config_t *config) {
    if (config == NULL) {
        return;
    }

    config->pll_state = NEON_CRM_PLL_DISABLE;
    config->pll_output_divider = 3U;
    config->pllm_divider = 10U;
    config->plln_divider = 1U;
    config->pll_bypass = 0U;
    config->pll_lock_count = 404U;
    config->pll_lock_type = NEON_CRM_PLL_LOCK_COUNT;
    config->clock_source = NEON_CRM_CLOCK_SOURCE_HSI;
    config->clock_divider = 0U;
    config->pll_timeout_polls = NEON_CRM_DEFAULT_PLL_TIMEOUT;
}

/** @copydoc neon_crm_init */
neon_status_t neon_crm_init(const neon_crm_config_t *config) {
    if (crm_config_is_valid(config) == 0U) {
        return NEON_INVALID_PARAM;
    }

#ifdef GT32U2086_FPGA_FIXED_CLOCK_HZ
    /* FPGA fixed-clock builds supply the clock externally; do not touch silicon PLL/mux. */
    SystemCoreClockUpdate();
    return NEON_OK;
#else
    uint32_t saved = neon_irq_save();

    /* Always switch back to HSI before changing or disabling PLL so the CPU never loses clock. */
    CRM->CLK_1 &= ~CRM_CLK_1_SEL_Msk;
    CRM->CLK_0 &= ~CRM_CLK_0_SEL_Msk;

    CRM->PLL_CTRL |= CRM_PLL_CTRL_POWERDOWN_Msk;
    CRM->PLL = (((uint32_t)config->pll_output_divider << CRM_PLL_OD_Pos) & CRM_PLL_OD_Msk) |
               (((uint32_t)config->pllm_divider << CRM_PLL_M_DIV_Pos) & CRM_PLL_M_DIV_Msk) |
               (((uint32_t)config->plln_divider << CRM_PLL_N_DIV_Pos) & CRM_PLL_N_DIV_Msk);
    CRM->PLL_CTRL = (CRM->PLL_CTRL & ~(CRM_PLL_CTRL_BYPASS_Msk | CRM_PLL_CTRL_LKEN_Msk | CRM_PLL_CTRL_LOCK_TYPE_Msk |
                                       CRM_PLL_CTRL_COUNT_Msk | CRM_PLL_CTRL_OE_Msk)) |
                    ((config->pll_bypass != 0U) ? CRM_PLL_CTRL_BYPASS_Msk : 0UL) |
                    ((config->pll_lock_type == NEON_CRM_PLL_LOCK_COUNT) ? CRM_PLL_CTRL_LOCK_TYPE_Msk : 0UL) |
                    (((uint32_t)config->pll_lock_count << CRM_PLL_CTRL_COUNT_Pos) & CRM_PLL_CTRL_COUNT_Msk);

    if (config->pll_state == NEON_CRM_PLL_ENABLE) {
        CRM->PLL_CTRL &= ~CRM_PLL_CTRL_POWERDOWN_Msk;

        if (config->pll_bypass == 0U) {
            uint32_t timeout_polls = config->pll_timeout_polls;
            while (((CRM->PLL & CRM_PLL_LOCK_Msk) == 0UL) && (timeout_polls > 0U)) {
                timeout_polls--;
            }

            if ((CRM->PLL & CRM_PLL_LOCK_Msk) == 0UL) {
                CRM->PLL_CTRL |= CRM_PLL_CTRL_POWERDOWN_Msk;
                CRM->PLL_CTRL &= ~CRM_PLL_CTRL_OE_Msk;
                SystemCoreClockUpdate();
                neon_irq_restore(saved);
                return NEON_TIMEOUT;
            }
        }
        /* Assert PLL output enable only after lock (or immediately when bypassed). */
        CRM->PLL_CTRL |= CRM_PLL_CTRL_OE_Msk;
    }

    CRM->CLK = (CRM->CLK & ~CRM_CLK_DIV_Msk) | ((config->clock_divider << CRM_CLK_DIV_Pos) & CRM_CLK_DIV_Msk);

    if (config->clock_source == NEON_CRM_CLOCK_SOURCE_PLL) {
        CRM->CLK_0 |= CRM_CLK_0_SEL_Msk;
        CRM->CLK_1 |= CRM_CLK_1_SEL_Msk;
    }

    SystemCoreClockUpdate();
    neon_irq_restore(saved);
    return NEON_OK;
#endif
}

/** @copydoc neon_crm_configure_system_clock_hz */
neon_status_t neon_crm_configure_system_clock_hz(uint32_t target_hz) {
    neon_crm_config_t config;
    neon_status_t status = crm_solve_clock_config(target_hz, &config);
    if (status != NEON_OK) {
        return status;
    }

#ifdef GT32U2086_FPGA_FIXED_CLOCK_HZ
    SystemCoreClockUpdate();
    return NEON_OK;
#else
    uint32_t current_hz = neon_crm_get_system_clock_frequency();

    /* When raising clock speed, apply slower Flash wait states from SRAM before switching clock. */
    if (target_hz > current_hz) {
        status = crm_apply_flash_timing_for_clock(target_hz);
        if (status != NEON_OK) {
            return status;
        }
    }

    status = neon_crm_init(&config);
    if (status != NEON_OK) {
        if (target_hz > current_hz) {
            (void)crm_apply_flash_timing_for_clock(current_hz);
        }
        return status;
    }

    /* When lowering clock speed, tighten Flash timings only after the slower clock is active. */
    if (target_hz < current_hz) {
        status = crm_apply_flash_timing_for_clock(target_hz);
    }

    return status;
#endif
}

/** @copydoc neon_crm_deinit */
neon_status_t neon_crm_deinit(void) {
    neon_crm_config_t config;
    neon_crm_get_default_config(&config);
    return neon_crm_init(&config);
}

/** @copydoc neon_crm_get_config */
neon_status_t neon_crm_get_config(neon_crm_config_t *config) {
    if (config == NULL) {
        return NEON_INVALID_PARAM;
    }

    config->pll_state =
        (((CRM->PLL_CTRL & CRM_PLL_CTRL_POWERDOWN_Msk) == 0UL) && ((CRM->PLL_CTRL & CRM_PLL_CTRL_OE_Msk) != 0UL))
            ? NEON_CRM_PLL_ENABLE
            : NEON_CRM_PLL_DISABLE;
    config->pll_output_divider = (uint8_t)((CRM->PLL & CRM_PLL_OD_Msk) >> CRM_PLL_OD_Pos);
    config->pllm_divider = (uint8_t)((CRM->PLL & CRM_PLL_M_DIV_Msk) >> CRM_PLL_M_DIV_Pos);
    config->plln_divider = (uint8_t)((CRM->PLL & CRM_PLL_N_DIV_Msk) >> CRM_PLL_N_DIV_Pos);
    config->pll_bypass = ((CRM->PLL_CTRL & CRM_PLL_CTRL_BYPASS_Msk) != 0UL) ? 1U : 0U;
    config->pll_lock_count = (uint16_t)((CRM->PLL_CTRL & CRM_PLL_CTRL_COUNT_Msk) >> CRM_PLL_CTRL_COUNT_Pos);
    config->pll_lock_type = ((CRM->PLL_CTRL & CRM_PLL_CTRL_LOCK_TYPE_Msk) != 0UL) ? NEON_CRM_PLL_LOCK_COUNT
                                                                                  : NEON_CRM_PLL_LOCK_HARDWARE;
    config->clock_source =
        (((CRM->CLK_1 & CRM_CLK_1_SEL_Msk) != 0UL) && ((CRM->CLK_0 & CRM_CLK_0_SEL_Msk) != 0UL))
            ? NEON_CRM_CLOCK_SOURCE_PLL
            : NEON_CRM_CLOCK_SOURCE_HSI;
    config->clock_divider = (CRM->CLK & CRM_CLK_DIV_Msk) >> CRM_CLK_DIV_Pos;
    config->pll_timeout_polls = NEON_CRM_DEFAULT_PLL_TIMEOUT;

    return NEON_OK;
}

/** @copydoc neon_crm_get_system_clock_frequency */
uint32_t neon_crm_get_system_clock_frequency(void) {
    SystemCoreClockUpdate();
    return SystemCoreClock;
}

/** @copydoc neon_crm_get_version */
uint32_t neon_crm_get_version(void) {
    return CRM->VERSION;
}

/** @copydoc neon_crm_get_reset_source */
uint32_t neon_crm_get_reset_source(void) {
    uint32_t source = NEON_CRM_RESET_SOURCE_NONE;
    uint32_t value = CRM->SW_RESET_REQ;

    if ((value & CRM_SW_RESET_REQ_GLOBAL_Msk) != 0UL) {
        source |= NEON_CRM_RESET_SOURCE_GLOBAL;
    }
    if ((value & CRM_SW_RESET_REQ_SYSTEM_Msk) != 0UL) {
        source |= NEON_CRM_RESET_SOURCE_SYSTEM;
    }
    if ((value & CRM_SW_RESET_REQ_WATCHDOG_Msk) != 0UL) {
        source |= NEON_CRM_RESET_SOURCE_WATCHDOG;
    }
    if ((value & CRM_SW_RESET_REQ_SYSRESETREQ_Msk) != 0UL) {
        source |= NEON_CRM_RESET_SOURCE_CPU;
    }

    return source;
}

/** @copydoc neon_crm_is_pll_ready */
uint8_t neon_crm_is_pll_ready(void) {
    return ((CRM->PLL & CRM_PLL_LOCK_Msk) != 0UL) ? 1U : 0U;
}

/** @copydoc neon_crm_is_interrupt_pending */
uint8_t neon_crm_is_interrupt_pending(void) {
    return ((CRM_INT_REG & CRM_CRM_INT_Msk) != 0UL) ? 1U : 0U;
}

/** @copydoc neon_crm_is_raw_interrupt_pending */
uint8_t neon_crm_is_raw_interrupt_pending(void) {
    return ((CRM_INT_REG & CRM_CRM_INT_RAW_Msk) != 0UL) ? 1U : 0U;
}

/** @copydoc neon_crm_clear_interrupt */
void neon_crm_clear_interrupt(void) {
    /* TRM §2.4.7: INT_RAW is cleared by writing 1; preserve other bits. */
    uint32_t primask = neon_irq_save();
    CRM_INT_REG |= CRM_CRM_INT_RAW_Msk;
    neon_irq_restore(primask);
}

/** @copydoc neon_crm_peripheral_clock_enable */
neon_status_t neon_crm_peripheral_clock_enable(neon_crm_peripheral_t peripheral) {
    const gt32u2086_crm_peripheral_map_t *map = crm_get_peripheral_map(peripheral);
    if (map == NULL) {
        return NEON_INVALID_PARAM;
    }

    volatile uint32_t *reg = crm_get_clock_register(map->clock_register);
    if (reg == NULL) {
        return NEON_OK;
    }

    uint32_t primask = neon_irq_save();
    *reg |= map->clock_mask;
    (void)*reg;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_crm_peripheral_clock_disable */
neon_status_t neon_crm_peripheral_clock_disable(neon_crm_peripheral_t peripheral) {
    const gt32u2086_crm_peripheral_map_t *map = crm_get_peripheral_map(peripheral);
    if (map == NULL) {
        return NEON_INVALID_PARAM;
    }

    volatile uint32_t *reg = crm_get_clock_register(map->clock_register);
    if (reg == NULL) {
        return NEON_OK;
    }

    uint32_t primask = neon_irq_save();
    *reg &= ~map->clock_mask;
    (void)*reg;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_crm_is_peripheral_clock_enabled */
neon_status_t neon_crm_is_peripheral_clock_enabled(neon_crm_peripheral_t peripheral, uint32_t *enabled) {
    const gt32u2086_crm_peripheral_map_t *map = crm_get_peripheral_map(peripheral);
    if ((map == NULL) || (enabled == NULL)) {
        return NEON_INVALID_PARAM;
    }

    volatile uint32_t *reg = crm_get_clock_register(map->clock_register);
    if (reg == NULL) {
        *enabled = 1U;
        return NEON_OK;
    }

    *enabled = ((*reg & map->clock_mask) == map->clock_mask) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_crm_peripheral_force_reset */
neon_status_t neon_crm_peripheral_force_reset(neon_crm_peripheral_t peripheral) {
    const gt32u2086_crm_peripheral_map_t *map = crm_get_peripheral_map(peripheral);
    if (map == NULL) {
        return NEON_INVALID_PARAM;
    }

    volatile uint32_t *reg = crm_get_reset_register(map->reset_register);
    if (reg == NULL) {
        return NEON_NOT_SUPPORTED;
    }

    uint32_t primask = neon_irq_save();
    *reg &= ~map->reset_mask;
    (void)*reg;
    neon_dsb();
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_crm_peripheral_release_reset */
neon_status_t neon_crm_peripheral_release_reset(neon_crm_peripheral_t peripheral) {
    const gt32u2086_crm_peripheral_map_t *map = crm_get_peripheral_map(peripheral);
    if (map == NULL) {
        return NEON_INVALID_PARAM;
    }

    volatile uint32_t *reg = crm_get_reset_register(map->reset_register);
    if (reg == NULL) {
        return NEON_NOT_SUPPORTED;
    }

    uint32_t primask = neon_irq_save();
    *reg |= map->reset_mask;
    (void)*reg;
    neon_dsb();
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_crm_peripheral_reset */
neon_status_t neon_crm_peripheral_reset(neon_crm_peripheral_t peripheral) {
    neon_status_t status = neon_crm_peripheral_force_reset(peripheral);
    if (status != NEON_OK) {
        return status;
    }

    /*
     * Scale reset pulse width with active SystemCoreClock so slow clock domains
     * (e.g. 32.768 kHz RTC where 1 cycle is ~30.5 us) reliably capture reset edges
     * across RST_SYNC at both 20 MHz and 60 MHz.
     */
    uint32_t sysclk_mhz = (SystemCoreClock >= 1000000UL) ? (SystemCoreClock / 1000000UL) : 1UL;
    uint32_t hold_cycles = (peripheral == NEON_CRM_PERIPHERAL_RTC) ? (sysclk_mhz * 250UL) : (sysclk_mhz * 4UL);
    if (hold_cycles < 64UL) {
        hold_cycles = 64UL;
    }

    for (volatile uint32_t i = 0UL; i < hold_cycles; ++i) {
        neon_nop();
    }

    status = neon_crm_peripheral_release_reset(peripheral);
    if (status != NEON_OK) {
        return status;
    }

    for (volatile uint32_t i = 0UL; i < hold_cycles; ++i) {
        neon_nop();
    }

    return NEON_OK;
}

/** @copydoc neon_crm_is_peripheral_reset_asserted */
neon_status_t neon_crm_is_peripheral_reset_asserted(neon_crm_peripheral_t peripheral, uint32_t *asserted) {
    const gt32u2086_crm_peripheral_map_t *map = crm_get_peripheral_map(peripheral);
    if ((map == NULL) || (asserted == NULL)) {
        return NEON_INVALID_PARAM;
    }

    volatile uint32_t *reg = crm_get_reset_register(map->reset_register);
    if (reg == NULL) {
        return NEON_NOT_SUPPORTED;
    }

    *asserted = ((*reg & map->reset_mask) == 0UL) ? 1U : 0U;
    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static const gt32u2086_crm_peripheral_map_t *crm_get_peripheral_map(neon_crm_peripheral_t peripheral) {
    if ((uint32_t)peripheral >= (uint32_t)NEON_CRM_PERIPHERAL_COUNT) {
        return NULL;
    }

    return &gt32u2086_crm_peripheral_map[(uint32_t)peripheral];
}

static volatile uint32_t *crm_get_clock_register(uint32_t selector) {
    switch ((gt32u2086_crm_clock_register_t)selector) {
        case GT32U2086_CRM_CLOCK_REGISTER_GATE_0:
            return &CRM->CLK_GATE_0;
        case GT32U2086_CRM_CLOCK_REGISTER_GATE_1:
            return &CRM->CLK_GATE_1;
        default:
            return NULL;
    }
}

static volatile uint32_t *crm_get_reset_register(uint32_t selector) {
    switch ((gt32u2086_crm_reset_register_t)selector) {
        case GT32U2086_CRM_RESET_REGISTER_GROUP_0:
            return &CRM->SW_RST_N_0;
        case GT32U2086_CRM_RESET_REGISTER_GROUP_1:
            return &CRM->SW_RST_N_1;
        case GT32U2086_CRM_RESET_REGISTER_GROUP_2:
            return &CRM->SW_RST_N_2;
        default:
            return NULL;
    }
}

static uint32_t crm_compute_system_clock_hz(const neon_crm_config_t *config) {
    uint32_t clock = NEON_CRM_HSI_HZ;

    if (config->clock_source == NEON_CRM_CLOCK_SOURCE_PLL) {
        if (config->pll_bypass != 0U) {
            clock = NEON_CRM_HSI_HZ / (uint32_t)config->plln_divider;
        } else {
            /* M_DIV <= 63: 20,000,000 * 63 = 1,260,000,000 < UINT32_MAX. */
            clock = (NEON_CRM_HSI_HZ * (uint32_t)config->pllm_divider) /
                    ((uint32_t)config->plln_divider << (uint32_t)config->pll_output_divider);
        }
    }

    return (config->clock_divider == 0UL) ? clock : (clock / (2UL * config->clock_divider));
}

static uint8_t crm_config_is_valid(const neon_crm_config_t *config) {
    if ((config == NULL) ||
        ((config->pll_state != NEON_CRM_PLL_DISABLE) && (config->pll_state != NEON_CRM_PLL_ENABLE)) ||
        ((config->clock_source != NEON_CRM_CLOCK_SOURCE_HSI) && (config->clock_source != NEON_CRM_CLOCK_SOURCE_PLL)) ||
        ((config->pll_lock_type != NEON_CRM_PLL_LOCK_HARDWARE) && (config->pll_lock_type != NEON_CRM_PLL_LOCK_COUNT)) ||
        (config->pll_output_divider > CRM_PLL_OD_MAX) || (config->pllm_divider > CRM_PLL_M_DIV_MAX) ||
        (config->plln_divider > CRM_PLL_N_DIV_MAX) || (config->pll_lock_count > CRM_PLL_LOCK_COUNT_MAX) ||
        (config->pll_bypass > 1U) || (config->clock_divider > CRM_CLOCK_DIVIDER_MAX)) {
        return 0U;
    }

    if ((config->clock_source == NEON_CRM_CLOCK_SOURCE_PLL) && (config->pll_state != NEON_CRM_PLL_ENABLE)) {
        return 0U;
    }

    if (config->pll_state == NEON_CRM_PLL_ENABLE) {
        uint32_t n = (uint32_t)config->plln_divider;
        uint32_t m = (uint32_t)config->pllm_divider;
        if ((n < CRM_PLL_N_DIV_MIN) || (config->pll_timeout_polls == 0UL)) {
            return 0U;
        }
        if (config->pll_bypass == 0U) {
            /* TRM §2.4.2 / Table 2-4: M_DIV in [2..63], PFD Fin/N in [4..16 MHz], VCO Fin*M/N in [80..120 MHz]. */
            if ((m < CRM_PLL_M_DIV_MIN) || ((n * CRM_PLL_PFD_MIN_HZ) > NEON_CRM_HSI_HZ) ||
                ((n * CRM_PLL_PFD_MAX_HZ) < NEON_CRM_HSI_HZ)) {
                return 0U;
            }
            uint32_t fin_mul_m = NEON_CRM_HSI_HZ * m;
            if ((fin_mul_m < (CRM_PLL_VCO_MIN_HZ * n)) || (fin_mul_m > (CRM_PLL_VCO_MAX_HZ * n))) {
                return 0U;
            }
        }
    }

    /* Enforce TRM §2.4.1 maximum system clock limit (60 MHz). */
    uint32_t sysclk_hz = crm_compute_system_clock_hz(config);
    if ((sysclk_hz == 0UL) || (sysclk_hz > NEON_CRM_MAX_SYSTEM_CLOCK_HZ)) {
        return 0U;
    }

    return 1U;
}

static neon_status_t crm_solve_clock_config(uint32_t target_hz, neon_crm_config_t *config) {
    if ((config == NULL) || (target_hz == 0UL) || (target_hz > NEON_CRM_MAX_SYSTEM_CLOCK_HZ)) {
        return NEON_INVALID_PARAM;
    }

    neon_crm_get_default_config(config);

    /* Direct 20 MHz HSI path. */
    if (target_hz == NEON_CRM_HSI_HZ) {
        return NEON_OK;
    }

    /* Sub-20 MHz exact even divisor from HSI without engaging PLL. */
    if ((target_hz < NEON_CRM_HSI_HZ) && ((NEON_CRM_HSI_HZ % (2UL * target_hz)) == 0UL)) {
        uint32_t div = NEON_CRM_HSI_HZ / (2UL * target_hz);
        if ((div >= 1UL) && (div <= CRM_CLOCK_DIVIDER_MAX)) {
            config->clock_divider = div;
            return NEON_OK;
        }
    }

    /* Search exact PLL parameters within TRM §2.4.2 operating limits:
     *   PFD Fin/N in [4..16 MHz], VCO Fin*M/N in [80..120 MHz], M in [2..63].
     * Scanning smallest valid N first reproduces TRM Table 2-5 presets
     * (60 MHz: N=2,M=12,OD=1; 50 MHz: N=2,M=10,OD=1; 48 MHz: N=5,M=24,OD=1; 40 MHz: N=2,M=8,OD=1). */
    for (uint32_t n = CRM_PLL_N_DIV_MIN; n <= CRM_PLL_N_DIV_MAX; ++n) {
        if (((n * CRM_PLL_PFD_MIN_HZ) > NEON_CRM_HSI_HZ) || ((n * CRM_PLL_PFD_MAX_HZ) < NEON_CRM_HSI_HZ)) {
            continue;
        }
        uint32_t vco_min = CRM_PLL_VCO_MIN_HZ * n;
        uint32_t vco_max = CRM_PLL_VCO_MAX_HZ * n;
        for (int32_t od = (int32_t)CRM_PLL_OD_MAX; od >= 0; --od) {
            uint32_t denom = n << (uint32_t)od;
            for (uint32_t m = CRM_PLL_M_DIV_MIN; m <= CRM_PLL_M_DIV_MAX; ++m) {
                uint32_t fin_mul_m = NEON_CRM_HSI_HZ * m;
                if ((fin_mul_m < vco_min) || (fin_mul_m > vco_max)) {
                    continue;
                }
                if ((fin_mul_m % denom) != 0UL) {
                    continue;
                }
                if ((fin_mul_m / denom) == target_hz) {
                    config->pll_state = NEON_CRM_PLL_ENABLE;
                    config->pll_output_divider = (uint8_t)od;
                    config->pllm_divider = (uint8_t)m;
                    config->plln_divider = (uint8_t)n;
                    config->pll_bypass = 0U;
                    config->clock_source = NEON_CRM_CLOCK_SOURCE_PLL;
                    config->clock_divider = 0UL;
                    return NEON_OK;
                }
            }
        }
    }

    return NEON_INVALID_PARAM;
}

#ifndef GT32U2086_FPGA_FIXED_CLOCK_HZ
static NEON_RAMFUNC neon_status_t crm_apply_flash_timing_for_clock(uint32_t sysclk_hz) {
    /* Only update Flash timings if Flash clock is enabled and out of reset. */
    if (((CRM->CLK_GATE_0 & CRM_CLK_GATE_0_FLASH_CLK_EN_Msk) == 0UL) ||
        ((CRM->SW_RST_N_0 & CRM_SW_RST_N_0_FLASH_CLK_SWRST_Msk) == 0UL)) {
        return NEON_OK;
    }

    uint32_t primask = neon_irq_save();
    uint32_t idle = 0U;
    for (uint32_t poll = 0UL; poll < CRM_FLASH_IDLE_TIMEOUT; ++poll) {
        if (((FLASH_CTRL->STATUS & FLASH_STATUS_BUSY_Msk) == 0UL) &&
            ((FLASH_CTRL->COMMAND & FLASH_COMMAND_START_Msk) == 0UL) &&
            ((FLASH_CTRL->SLOT_COMMAND & FLASH_SLOT_COMMAND_START_Msk) == 0UL)) {
            idle = 1U;
            break;
        }
    }
    if (idle == 0U) {
        neon_irq_restore(primask);
        return NEON_TIMEOUT;
    }

    /* Apply TRM Table 4-11 defaults: SET0 values for <= 20 MHz, SET1 values for > 20..60 MHz.
     * Both register sets are programmed so Flash timing is valid regardless of clock mux bank. */
    if (sysclk_hz <= NEON_CRM_HSI_HZ) {
        FLASH_CTRL->SET0_RD_TIMING = 0x00002224UL;
        FLASH_CTRL->SET0_CFG_TIMING = 0x00000222UL;
        FLASH_CTRL->SET0_PROG_TIMING0 = 0x0078008AUL;
        FLASH_CTRL->SET0_PROG_TIMING1 = 0x0222008FUL;
        FLASH_CTRL->SET0_PROG_TIMING2 = 0x0000F803UL;
        FLASH_CTRL->SET0_ERASE_TIMING0 = 0x00000003UL;
        FLASH_CTRL->SET0_SECTOR_ERASE_TIMING = 0x26B182B8UL;
        FLASH_CTRL->SET0_CHIP_RCV = 0x00001356UL;
        FLASH_CTRL->SET0_CHIP_ERASE = 0x000BBFD0UL;
        FLASH_CTRL->SET0_DPSTB_TIMING = 0x00000050UL;

        FLASH_CTRL->SET1_RD_TIMING = 0x00002224UL;
        FLASH_CTRL->SET1_CFG_TIMING = 0x00000222UL;
        FLASH_CTRL->SET1_PROG_TIMING0 = 0x0078008AUL;
        FLASH_CTRL->SET1_PROG_TIMING1 = 0x0222008FUL;
        FLASH_CTRL->SET1_PROG_TIMING2 = 0x0000F803UL;
        FLASH_CTRL->SET1_ERASE_TIMING0 = 0x00000003UL;
        FLASH_CTRL->SET1_SECTOR_ERASE_TIMING = 0x26B182B8UL;
        FLASH_CTRL->SET1_CHIP_RCV = 0x00001356UL;
        FLASH_CTRL->SET1_CHIP_ERASE = 0x000BBFD0UL;
        FLASH_CTRL->SET1_DPSTB_TIMING = 0x00000050UL;
    } else {
        FLASH_CTRL->SET0_RD_TIMING = 0x00003334UL;
        FLASH_CTRL->SET0_CFG_TIMING = 0x00000444UL;
        FLASH_CTRL->SET0_PROG_TIMING0 = 0x01E001F4UL;
        FLASH_CTRL->SET0_PROG_TIMING1 = 0x02220208UL;
        FLASH_CTRL->SET0_PROG_TIMING2 = 0x00038409UL;
        FLASH_CTRL->SET0_ERASE_TIMING0 = 0x00000009UL;
        FLASH_CTRL->SET0_SECTOR_ERASE_TIMING = 0x8CA57E40UL;
        FLASH_CTRL->SET0_CHIP_RCV = 0x00004650UL;
        FLASH_CTRL->SET0_CHIP_ERASE = 0x002AB980UL;
        FLASH_CTRL->SET0_DPSTB_TIMING = 0x00000122UL;

        FLASH_CTRL->SET1_RD_TIMING = 0x00003334UL;
        FLASH_CTRL->SET1_CFG_TIMING = 0x00000444UL;
        FLASH_CTRL->SET1_PROG_TIMING0 = 0x01E001F4UL;
        FLASH_CTRL->SET1_PROG_TIMING1 = 0x02220208UL;
        FLASH_CTRL->SET1_PROG_TIMING2 = 0x00038409UL;
        FLASH_CTRL->SET1_ERASE_TIMING0 = 0x00000009UL;
        FLASH_CTRL->SET1_SECTOR_ERASE_TIMING = 0x8CA57E40UL;
        FLASH_CTRL->SET1_CHIP_RCV = 0x00004650UL;
        FLASH_CTRL->SET1_CHIP_ERASE = 0x002AB980UL;
        FLASH_CTRL->SET1_DPSTB_TIMING = 0x00000122UL;
    }

    neon_dsb();
    neon_isb();
    neon_irq_restore(primask);
    return NEON_OK;
}
#endif
