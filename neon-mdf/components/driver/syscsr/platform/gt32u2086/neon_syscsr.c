/**
 * @file neon_syscsr.c
 * @brief GT32U2086 SYSCSR driver implementation.
 * @details
 * Implements SYSCSR system status/control, Standby WIC handshake, coarse pad drive,
 * and the internal 38-GPIO 80-QFN Base/Testchip pinmux/pad backend per GT32U2086 TRM v1.0.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "syscsr/neon_syscsr.h"
#include "syscsr/platform/gt32u2086/neon_syscsr_internal.h"
#include "neon_arch.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define SYSCSR_MUX_VALUE_MASK 0x3UL
#define SYSCSR_PDRV_VALUE_MASK 0x3UL
#define SYSCSR_GPIO_PIN_MASK 0xFFUL
/* Sentinel pad_index for fixed-GPIO pins (GPIOF_2, GPIOF_3) that have no IO_CFG mux field. */
#define SYSCSR_PAD_INDEX_FIXED 0xFFU
/* Per TRM §3.4.8-3.4.9, PAD_CTRL0..4 cover selectors 0..11 on each side; selectors 12..23 and
 * fixed-GPIO pins (GPIOF_2/3) keep their reset pad settings and PAD_CTRL5..7 are preserved. */
#define SYSCSR_PAD_CTRL_COUNT 12UL
#define SYSCSR_EDGE_COUNT 4UL
#define SYSCSR_RESET_ATTEMPTS 64UL
#define SYSCSR_RESET_POLLS 20000UL
#define SYSCSR_FLASH_INIT_OPCODE ((1UL << FLASH_COMMAND_CMD_OPCODE_Pos) & FLASH_COMMAND_CMD_OPCODE_Msk)
#define SYSCSR_ARRAY_LEN(arr) (sizeof(arr) / sizeof((arr)[0]))

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef struct {
    volatile uint32_t *io_config;
    volatile uint32_t *pad_control0;
    volatile uint32_t *pad_control1;
    volatile uint32_t *pad_control2;
    volatile uint32_t *pad_control3;
    volatile uint32_t *pad_control4;
    volatile uint32_t *io_config_extended;
} gt32u2086_syscsr_register_set_t;

typedef struct {
    uint32_t pad_control0;
    uint32_t pad_control1;
    uint32_t pad_control2;
    uint32_t pad_control3;
    uint32_t pad_control4;
} gt32u2086_syscsr_pad_reset_t;

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static const gt32u2086_syscsr_register_set_t gt32u2086_syscsr_edge_regs[SYSCSR_EDGE_COUNT] = {
    [SYSCSR_REGISTER_GROUP_LEFT] =
        {
            &SYSCSR->LEFT_IO_CFG,
            &SYSCSR->LEFT_PAD_CTRL0,
            &SYSCSR->LEFT_PAD_CTRL1,
            &SYSCSR->LEFT_PAD_CTRL2,
            &SYSCSR->LEFT_PAD_CTRL3,
            &SYSCSR->LEFT_PAD_CTRL4,
            &SYSCSR->LEFT_IO_CFG_EXT,
        },
    [SYSCSR_REGISTER_GROUP_BOTTOM] =
        {
            &SYSCSR->BOT_IO_CFG,
            &SYSCSR->BOT_PAD_CTRL0,
            &SYSCSR->BOT_PAD_CTRL1,
            &SYSCSR->BOT_PAD_CTRL2,
            &SYSCSR->BOT_PAD_CTRL3,
            &SYSCSR->BOT_PAD_CTRL4,
            &SYSCSR->BOT_IO_CFG_EXT,
        },
    [SYSCSR_REGISTER_GROUP_RIGHT] =
        {
            &SYSCSR->RIGHT_IO_CFG,
            &SYSCSR->RIGHT_PAD_CTRL0,
            &SYSCSR->RIGHT_PAD_CTRL1,
            &SYSCSR->RIGHT_PAD_CTRL2,
            &SYSCSR->RIGHT_PAD_CTRL3,
            &SYSCSR->RIGHT_PAD_CTRL4,
            &SYSCSR->RIGHT_IO_CFG_EXT,
        },
    [SYSCSR_REGISTER_GROUP_TOP] =
        {
            &SYSCSR->TOP_IO_CFG,
            &SYSCSR->TOP_PAD_CTRL0,
            &SYSCSR->TOP_PAD_CTRL1,
            &SYSCSR->TOP_PAD_CTRL2,
            &SYSCSR->TOP_PAD_CTRL3,
            &SYSCSR->TOP_PAD_CTRL4,
            &SYSCSR->TOP_IO_CFG_EXT,
        },
};

/* Pad control register reset values per GT32U2086 TRM Table 3-15 (pp. 84-86). */
static const gt32u2086_syscsr_pad_reset_t gt32u2086_syscsr_pad_reset[SYSCSR_EDGE_COUNT] = {
    [SYSCSR_REGISTER_GROUP_LEFT] = {0x00F86C3FUL, 0x00FFFFFFUL, 0UL, 0UL, 0UL},
    [SYSCSR_REGISTER_GROUP_BOTTOM] = {0x00C5007FUL, 0x00FFFFFFUL, 0UL, 0UL, 0UL},
    [SYSCSR_REGISTER_GROUP_RIGHT] = {0x00F80580UL, 0x00FFFFFFUL, 0UL, 0UL, 0UL},
    [SYSCSR_REGISTER_GROUP_TOP] = {0x00E16E0FUL, 0x00FFFFFFUL, 0UL, 0UL, 0UL},
};

#define SYSCSR_PAD_MAP(pin, group, index) {SYSCSR_PIN_##pin, SYSCSR_REGISTER_GROUP_##group, index}

/* 80-QFN Base/Testchip pin -> die edge and 0..23 selector index (TRM Tables 3-5..3-8, 38 pins). */
static const gt32u2086_syscsr_physical_pad_map_t gt32u2086_syscsr_physical_pad_map[] = {
    /* Left edge (Table 3-4): PA0..PA7 */
    SYSCSR_PAD_MAP(6, LEFT, 5),
    SYSCSR_PAD_MAP(11, LEFT, 11),
    SYSCSR_PAD_MAP(12, LEFT, 12),
    SYSCSR_PAD_MAP(13, LEFT, 13),
    SYSCSR_PAD_MAP(14, LEFT, 14),
    SYSCSR_PAD_MAP(15, LEFT, 19),
    SYSCSR_PAD_MAP(16, LEFT, 20),
    SYSCSR_PAD_MAP(17, LEFT, 21),
    /* Bottom edge (Table 3-5): PB0..PB5, PE4, PF2..PF3 */
    SYSCSR_PAD_MAP(21, BOTTOM, 0),
    SYSCSR_PAD_MAP(22, BOTTOM, 1),
    SYSCSR_PAD_MAP(23, BOTTOM, 2),
    SYSCSR_PAD_MAP(24, BOTTOM, 3),
    SYSCSR_PAD_MAP(25, BOTTOM, 4),
    SYSCSR_PAD_MAP(26, BOTTOM, 5),
    SYSCSR_PAD_MAP(27, BOTTOM, 6),
    SYSCSR_PAD_MAP(28, BOTTOM, SYSCSR_PAD_INDEX_FIXED),
    SYSCSR_PAD_MAP(29, BOTTOM, SYSCSR_PAD_INDEX_FIXED),
    /* Right edge (Table 3-6): PB6..PB7, PC0..PC4 */
    SYSCSR_PAD_MAP(48, RIGHT, 7),
    SYSCSR_PAD_MAP(49, RIGHT, 8),
    SYSCSR_PAD_MAP(51, RIGHT, 9),
    SYSCSR_PAD_MAP(52, RIGHT, 10),
    SYSCSR_PAD_MAP(58, RIGHT, 19),
    SYSCSR_PAD_MAP(59, RIGHT, 20),
    SYSCSR_PAD_MAP(60, RIGHT, 21),
    /* Top edge (Table 3-7): PC5..PC7, PD0..PD7, PE0..PE2 */
    SYSCSR_PAD_MAP(61, TOP, 0),
    SYSCSR_PAD_MAP(62, TOP, 1),
    SYSCSR_PAD_MAP(63, TOP, 2),
    SYSCSR_PAD_MAP(67, TOP, 3),
    SYSCSR_PAD_MAP(68, TOP, 8),
    SYSCSR_PAD_MAP(69, TOP, 9),
    SYSCSR_PAD_MAP(70, TOP, 10),
    SYSCSR_PAD_MAP(71, TOP, 11),
    SYSCSR_PAD_MAP(72, TOP, 12),
    SYSCSR_PAD_MAP(73, TOP, 13),
    SYSCSR_PAD_MAP(74, TOP, 14),
    SYSCSR_PAD_MAP(75, TOP, 15),
    SYSCSR_PAD_MAP(76, TOP, 16),
    SYSCSR_PAD_MAP(80, TOP, 21),
};

#undef SYSCSR_PAD_MAP

#define SYSCSR_MUX_MAP(pin, mux0, mux1, mux2, mux3)                                                                    \
    {                                                                                                                  \
        SYSCSR_PIN_##pin, {                                                                                            \
            SYSCSR_PIN_FUNCTION_##mux0, SYSCSR_PIN_FUNCTION_##mux1, SYSCSR_PIN_FUNCTION_##mux2,                        \
                SYSCSR_PIN_FUNCTION_##mux3                                                                             \
        }                                                                                                              \
    }

/* Alternate-function mux table for all 38 bonded pins (TRM Tables 3-5..3-8). */
static const gt32u2086_syscsr_pin_function_map_t gt32u2086_syscsr_function_map[] = {
    /* Left */
    SYSCSR_MUX_MAP(6, JTAG_TDI, GPIO, PWM_T4, NONE),
    SYSCSR_MUX_MAP(11, JTAG_TSM, GPIO, PWM_T5, NONE),
    SYSCSR_MUX_MAP(12, JTAG_TDO, GPIO, UART2_TX, NONE),
    SYSCSR_MUX_MAP(13, JTAG_TRSTN, GPIO, UART2_RX, NONE),
    SYSCSR_MUX_MAP(14, JTAG_TCLK, GPIO, NONE, NONE),
    SYSCSR_MUX_MAP(15, GPIO, I2C0_SDA, PWM_T6, NONE),
    SYSCSR_MUX_MAP(16, GPIO, I2C0_SCL, PWM_T7, NONE),
    SYSCSR_MUX_MAP(17, GPIO, SPI1_SCK, NONE, NONE),
    /* Bottom */
    SYSCSR_MUX_MAP(21, GPIO, SPI1_MISO, NONE, NONE),
    SYSCSR_MUX_MAP(22, GPIO, SPI1_MOSI, NONE, NONE),
    SYSCSR_MUX_MAP(23, GPIO, SPI1_SSN, NONE, NONE),
    SYSCSR_MUX_MAP(24, GPIO, UART3_TX, NONE, NONE),
    SYSCSR_MUX_MAP(25, GPIO, UART3_RX, NONE, NONE),
    SYSCSR_MUX_MAP(26, GPIO, UART4_TX, NONE, NONE),
    SYSCSR_MUX_MAP(27, GPIO, NONE, NONE, NONE),
    SYSCSR_MUX_MAP(28, GPIO, NONE, NONE, NONE),
    SYSCSR_MUX_MAP(29, GPIO, NONE, NONE, NONE),
    /* Right */
    SYSCSR_MUX_MAP(48, GPIO, UART4_RX, PWM_T0, NONE),
    SYSCSR_MUX_MAP(49, GPIO, PWM_T1, NONE, NONE),
    SYSCSR_MUX_MAP(51, UART0_TX, GPIO, NONE, NONE),
    SYSCSR_MUX_MAP(52, UART0_RX, GPIO, NONE, NONE),
    SYSCSR_MUX_MAP(58, GPIO, UART1_TX, NONE, NONE),
    SYSCSR_MUX_MAP(59, GPIO, UART1_RX, NONE, NONE),
    SYSCSR_MUX_MAP(60, GPIO, SPI0_SCK, NONE, NONE),
    /* Top */
    SYSCSR_MUX_MAP(61, GPIO, SPI0_MISO, NONE, NONE),
    SYSCSR_MUX_MAP(62, GPIO, SPI0_MOSI, NONE, NONE),
    SYSCSR_MUX_MAP(63, GPIO, SPI0_SSN, NONE, NONE),
    SYSCSR_MUX_MAP(67, QSPI_D3, GPIO, NONE, NONE),
    SYSCSR_MUX_MAP(68, QSPI_SCK, GPIO, NONE, NONE),
    SYSCSR_MUX_MAP(69, QSPI_D2, GPIO, NONE, NONE),
    SYSCSR_MUX_MAP(70, QSPI_D1, GPIO, NONE, NONE),
    SYSCSR_MUX_MAP(71, QSPI_D0, GPIO, NONE, NONE),
    SYSCSR_MUX_MAP(72, QSPI_SSN, GPIO, NONE, NONE),
    SYSCSR_MUX_MAP(73, GPIO, PWM0, NONE, NONE),
    SYSCSR_MUX_MAP(74, GPIO, PWM1, NONE, NONE),
    SYSCSR_MUX_MAP(75, PLL_CLOCK_OUT, GPIO, NONE, NONE),
    SYSCSR_MUX_MAP(76, GPIO, OSC32_CLOCK_FAULT, NONE, NONE),
    SYSCSR_MUX_MAP(80, GPIO, NONE, NONE, NONE),
};

#undef SYSCSR_MUX_MAP

#define SYSCSR_GPIO_MAP(port, bit, pin) {GPIO##port, bit, SYSCSR_PIN_##pin}

/* 38 bonded GPIOs on 80-QFN Base/Testchip (A0..7, B0..7, C0..7, D0..7, E0..2/E4, F2..3). */
static const gt32u2086_syscsr_gpio_map_t gt32u2086_syscsr_gpio_map[] = {
    SYSCSR_GPIO_MAP(A, 0, PA0), SYSCSR_GPIO_MAP(A, 1, PA1), SYSCSR_GPIO_MAP(A, 2, PA2), SYSCSR_GPIO_MAP(A, 3, PA3),
    SYSCSR_GPIO_MAP(A, 4, PA4), SYSCSR_GPIO_MAP(A, 5, PA5), SYSCSR_GPIO_MAP(A, 6, PA6), SYSCSR_GPIO_MAP(A, 7, PA7),
    SYSCSR_GPIO_MAP(B, 0, PB0), SYSCSR_GPIO_MAP(B, 1, PB1), SYSCSR_GPIO_MAP(B, 2, PB2), SYSCSR_GPIO_MAP(B, 3, PB3),
    SYSCSR_GPIO_MAP(B, 4, PB4), SYSCSR_GPIO_MAP(B, 5, PB5), SYSCSR_GPIO_MAP(B, 6, PB6), SYSCSR_GPIO_MAP(B, 7, PB7),
    SYSCSR_GPIO_MAP(C, 0, PC0), SYSCSR_GPIO_MAP(C, 1, PC1), SYSCSR_GPIO_MAP(C, 2, PC2), SYSCSR_GPIO_MAP(C, 3, PC3),
    SYSCSR_GPIO_MAP(C, 4, PC4), SYSCSR_GPIO_MAP(C, 5, PC5), SYSCSR_GPIO_MAP(C, 6, PC6), SYSCSR_GPIO_MAP(C, 7, PC7),
    SYSCSR_GPIO_MAP(D, 0, PD0), SYSCSR_GPIO_MAP(D, 1, PD1), SYSCSR_GPIO_MAP(D, 2, PD2), SYSCSR_GPIO_MAP(D, 3, PD3),
    SYSCSR_GPIO_MAP(D, 4, PD4), SYSCSR_GPIO_MAP(D, 5, PD5), SYSCSR_GPIO_MAP(D, 6, PD6), SYSCSR_GPIO_MAP(D, 7, PD7),
    SYSCSR_GPIO_MAP(E, 0, PE0), SYSCSR_GPIO_MAP(E, 1, PE1), SYSCSR_GPIO_MAP(E, 2, PE2), SYSCSR_GPIO_MAP(E, 4, PE4),
    SYSCSR_GPIO_MAP(F, 2, PF2), SYSCSR_GPIO_MAP(F, 3, PF3),
};

#undef SYSCSR_GPIO_MAP

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static uint8_t syscsr_is_valid_physical_pin(gt32u2086_syscsr_physical_pin_t physical_pin);
static uint8_t syscsr_is_valid_gpio(GPIO_TypeDef const *gpio);
static uint8_t syscsr_is_valid_pad_config(const gt32u2086_syscsr_pad_config_t *config);
static const gt32u2086_syscsr_physical_pad_map_t *syscsr_find_physical_pad(
    gt32u2086_syscsr_physical_pin_t physical_pin);
static const gt32u2086_syscsr_pin_function_map_t *syscsr_find_function_map(
    gt32u2086_syscsr_physical_pin_t physical_pin);
static const gt32u2086_syscsr_gpio_map_t *syscsr_find_gpio_map(GPIO_TypeDef const *gpio, uint32_t pin_index);
static neon_status_t syscsr_get_gpio_physical_pin(GPIO_TypeDef const *gpio, uint32_t pin_index,
                                                  gt32u2086_syscsr_physical_pin_t *physical_pin);
static neon_status_t syscsr_resolve_pad(gt32u2086_syscsr_physical_pin_t physical_pin,
                                        const gt32u2086_syscsr_physical_pad_map_t **pad,
                                        const gt32u2086_syscsr_register_set_t **registers);
static neon_status_t syscsr_get_mux_value(gt32u2086_syscsr_physical_pin_t physical_pin,
                                          gt32u2086_syscsr_pin_function_t function, uint32_t *mux_value);
static void syscsr_write_mux(const gt32u2086_syscsr_physical_pad_map_t *pad,
                             const gt32u2086_syscsr_register_set_t *registers, uint32_t mux_value);
static void syscsr_write_pad(const gt32u2086_syscsr_physical_pad_map_t *pad,
                             const gt32u2086_syscsr_register_set_t *registers,
                             const gt32u2086_syscsr_pad_config_t *config);
static void syscsr_reset_resolved_pin(const gt32u2086_syscsr_physical_pad_map_t *pad,
                                      const gt32u2086_syscsr_register_set_t *registers);
static neon_status_t syscsr_write_boolean_field(volatile uint32_t *reg, uint32_t mask, uint8_t enable);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc gt32u2086_syscsr_release_pins */
void gt32u2086_syscsr_release_pins(gt32u2086_syscsr_pin_group_t *group) {
    if (group == NULL) {
        return;
    }

    uint32_t primask = neon_irq_save();
    for (uint32_t i = group->count; i != 0U; --i) {
        gt32u2086_syscsr_saved_pin_t *saved = &group->pins[i - 1U];
        const gt32u2086_syscsr_physical_pad_map_t *pad;
        const gt32u2086_syscsr_register_set_t *regs;
        if ((syscsr_resolve_pad(saved->pin, &pad, &regs) != NEON_OK) || (pad->pad_index == SYSCSR_PAD_INDEX_FIXED)) {
            continue;
        }
        syscsr_write_mux(pad, regs, saved->mux);
        if ((uint32_t)pad->pad_index < SYSCSR_PAD_CTRL_COUNT) {
            uint32_t bit = 1UL << pad->pad_index;
            *regs->pad_control0 = (*regs->pad_control0 & ~bit) | saved->input_enable;
        }
    }
    group->count = 0U;
    neon_irq_restore(primask);
}

/** @copydoc gt32u2086_syscsr_configure_pins */
neon_status_t gt32u2086_syscsr_configure_pins(gt32u2086_syscsr_pin_group_t *group,
                                              const gt32u2086_syscsr_pin_route_t *routes, uint32_t count) {
    const gt32u2086_syscsr_physical_pad_map_t *pads[GT32U2086_SYSCSR_MAX_ROUTE_PINS];
    const gt32u2086_syscsr_register_set_t *regs[GT32U2086_SYSCSR_MAX_ROUTE_PINS];
    uint32_t mux[GT32U2086_SYSCSR_MAX_ROUTE_PINS];

    if (group == NULL || routes == NULL || count == 0U || count > GT32U2086_SYSCSR_MAX_ROUTE_PINS) {
        return NEON_INVALID_PARAM;
    }

    for (uint32_t i = 0U; i < count; ++i) {
        neon_status_t status = syscsr_resolve_pad(routes[i].pin, &pads[i], &regs[i]);
        if ((status == NEON_OK) && (pads[i]->pad_index == SYSCSR_PAD_INDEX_FIXED)) {
            return NEON_NOT_SUPPORTED;
        }
        if (status == NEON_OK) {
            status = syscsr_get_mux_value(routes[i].pin, routes[i].function, &mux[i]);
        }
        if (status != NEON_OK) {
            return status;
        }
        for (uint32_t j = 0U; j < i; ++j) {
            if (routes[i].pin == routes[j].pin) {
                return NEON_INVALID_PARAM;
            }
        }
    }

    uint32_t primask = neon_irq_save();
    uint32_t same = (group->count == count) ? 1U : 0U;
    for (uint32_t i = 0U; (same != 0U) && (i < count); ++i) {
        same = (group->pins[i].pin == routes[i].pin) ? 1U : 0U;
    }
    if (same == 0U) {
        gt32u2086_syscsr_release_pins(group);
    }

    for (uint32_t i = 0U; i < count; ++i) {
        uint32_t index = (uint32_t)pads[i]->pad_index;
        uint32_t has_pad_ctrl = (index < SYSCSR_PAD_CTRL_COUNT) ? 1U : 0U;
        uint32_t bit = (has_pad_ctrl != 0U) ? (1UL << index) : 0UL;
        if (same == 0U) {
            gt32u2086_syscsr_saved_pin_t *saved = &group->pins[i];
            saved->pin = routes[i].pin;
            saved->input_enable = (has_pad_ctrl != 0U) ? (*regs[i]->pad_control0 & bit) : 0UL;
            if (index < 16U) {
                saved->mux = (*regs[i]->io_config >> (index * 2U)) & SYSCSR_MUX_VALUE_MASK;
            } else {
                saved->mux = (*regs[i]->io_config_extended >> ((index - 16U) * 2U)) & SYSCSR_MUX_VALUE_MASK;
            }
        }
        /* Per TRM §3.4.8-3.4.9: only selectors 0..11 have IE in PAD_CTRL0[11:0];
         * selectors 12..23 retain reset pad settings and PAD_CTRL5..7 are preserved. */
        if (has_pad_ctrl != 0U) {
            *regs[i]->pad_control0 |= bit;
        }
        syscsr_write_mux(pads[i], regs[i], mux[i]);
    }
    group->count = count;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_syscsr_set_sys_tick_calibration */
neon_status_t neon_syscsr_set_sys_tick_calibration(uint32_t ten_ms_ticks) {
    if (ten_ms_ticks > (SYSCSR_CPU_SYSTICK_TENMS_Msk >> SYSCSR_CPU_SYSTICK_TENMS_Pos)) {
        return NEON_INVALID_PARAM;
    }

    SYSCSR->CPU_SYSTICK = (ten_ms_ticks << SYSCSR_CPU_SYSTICK_TENMS_Pos) & SYSCSR_CPU_SYSTICK_TENMS_Msk;
    return NEON_OK;
}

/** @copydoc neon_syscsr_get_sys_tick_calibration */
uint32_t neon_syscsr_get_sys_tick_calibration(void) {
    return (SYSCSR->CPU_SYSTICK & SYSCSR_CPU_SYSTICK_TENMS_Msk) >> SYSCSR_CPU_SYSTICK_TENMS_Pos;
}

/** @copydoc gt32u2086_syscsr_set_gpio_pins_function */
neon_status_t gt32u2086_syscsr_set_gpio_pins_function(GPIO_TypeDef *gpio, uint32_t pin_mask) {
    const gt32u2086_syscsr_physical_pad_map_t *pads[8];
    const gt32u2086_syscsr_register_set_t *regs[8];
    uint32_t mux_values[8];

    if ((syscsr_is_valid_gpio(gpio) == 0U) || (pin_mask == 0UL) || ((pin_mask & ~SYSCSR_GPIO_PIN_MASK) != 0UL)) {
        return NEON_INVALID_PARAM;
    }

    for (uint32_t bit = 0UL; bit < 8UL; ++bit) {
        if ((pin_mask & (1UL << bit)) == 0UL) {
            continue;
        }

        gt32u2086_syscsr_physical_pin_t physical_pin;
        neon_status_t status = syscsr_get_gpio_physical_pin(gpio, bit, &physical_pin);
        if (status != NEON_OK) {
            return status;
        }
        status = syscsr_resolve_pad(physical_pin, &pads[bit], &regs[bit]);
        if (status != NEON_OK) {
            return status;
        }
        status = syscsr_get_mux_value(physical_pin, SYSCSR_PIN_FUNCTION_GPIO, &mux_values[bit]);
        if (status != NEON_OK) {
            return status;
        }
    }

    uint32_t primask = neon_irq_save();
    for (uint32_t bit = 0UL; bit < 8UL; ++bit) {
        if ((pin_mask & (1UL << bit)) != 0UL) {
            syscsr_write_mux(pads[bit], regs[bit], mux_values[bit]);
        }
    }
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc gt32u2086_syscsr_configure_gpio_pads */
neon_status_t gt32u2086_syscsr_configure_gpio_pads(GPIO_TypeDef *gpio, uint32_t pin_mask,
                                                   const gt32u2086_syscsr_pad_config_t *config) {
    const gt32u2086_syscsr_physical_pad_map_t *pads[8];
    const gt32u2086_syscsr_register_set_t *regs[8];

    if ((syscsr_is_valid_gpio(gpio) == 0U) || (pin_mask == 0UL) || ((pin_mask & ~SYSCSR_GPIO_PIN_MASK) != 0UL) ||
        (syscsr_is_valid_pad_config(config) == 0U)) {
        return NEON_INVALID_PARAM;
    }

    for (uint32_t bit = 0UL; bit < 8UL; ++bit) {
        if ((pin_mask & (1UL << bit)) == 0UL) {
            continue;
        }

        gt32u2086_syscsr_physical_pin_t physical_pin;
        neon_status_t status = syscsr_get_gpio_physical_pin(gpio, bit, &physical_pin);
        if (status != NEON_OK) {
            return status;
        }
        status = syscsr_resolve_pad(physical_pin, &pads[bit], &regs[bit]);
        if (status != NEON_OK) {
            return status;
        }
    }

    uint32_t primask = neon_irq_save();
    for (uint32_t bit = 0UL; bit < 8UL; ++bit) {
        if (((pin_mask & (1UL << bit)) != 0UL) && ((uint32_t)pads[bit]->pad_index < SYSCSR_PAD_CTRL_COUNT)) {
            syscsr_write_pad(pads[bit], regs[bit], config);
        }
    }
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc gt32u2086_syscsr_validate_gpio_pins */
neon_status_t gt32u2086_syscsr_validate_gpio_pins(GPIO_TypeDef *gpio, uint32_t pin_mask) {
    if ((syscsr_is_valid_gpio(gpio) == 0U) || (pin_mask == 0UL) || ((pin_mask & ~SYSCSR_GPIO_PIN_MASK) != 0UL)) {
        return NEON_INVALID_PARAM;
    }

    for (uint32_t bit = 0UL; bit < 8UL; ++bit) {
        if ((pin_mask & (1UL << bit)) == 0UL) {
            continue;
        }

        gt32u2086_syscsr_physical_pin_t physical_pin;
        const gt32u2086_syscsr_physical_pad_map_t *pad;
        const gt32u2086_syscsr_register_set_t *regs;
        uint32_t mux_value;

        neon_status_t status = syscsr_get_gpio_physical_pin(gpio, bit, &physical_pin);
        if (status != NEON_OK) {
            return status;
        }
        status = syscsr_resolve_pad(physical_pin, &pad, &regs);
        if (status != NEON_OK) {
            return status;
        }
        status = syscsr_get_mux_value(physical_pin, SYSCSR_PIN_FUNCTION_GPIO, &mux_value);
        if (status != NEON_OK) {
            return status;
        }
    }

    return NEON_OK;
}

/** @copydoc gt32u2086_syscsr_reset_gpio_pins */
neon_status_t gt32u2086_syscsr_reset_gpio_pins(GPIO_TypeDef *gpio, uint32_t pin_mask) {
    const gt32u2086_syscsr_physical_pad_map_t *pads[8];
    const gt32u2086_syscsr_register_set_t *regs[8];

    if ((syscsr_is_valid_gpio(gpio) == 0U) || (pin_mask == 0UL) || ((pin_mask & ~SYSCSR_GPIO_PIN_MASK) != 0UL)) {
        return NEON_INVALID_PARAM;
    }

    for (uint32_t bit = 0UL; bit < 8UL; ++bit) {
        if ((pin_mask & (1UL << bit)) == 0UL) {
            continue;
        }

        gt32u2086_syscsr_physical_pin_t physical_pin;
        uint32_t mux_value;
        neon_status_t status = syscsr_get_gpio_physical_pin(gpio, bit, &physical_pin);
        if (status != NEON_OK) {
            return status;
        }
        status = syscsr_resolve_pad(physical_pin, &pads[bit], &regs[bit]);
        if (status != NEON_OK) {
            return status;
        }
        status = syscsr_get_mux_value(physical_pin, SYSCSR_PIN_FUNCTION_GPIO, &mux_value);
        if (status != NEON_OK) {
            return status;
        }
    }

    uint32_t primask = neon_irq_save();
    for (uint32_t bit = 0UL; bit < 8UL; ++bit) {
        if ((pin_mask & (1UL << bit)) != 0UL) {
            syscsr_reset_resolved_pin(pads[bit], regs[bit]);
        }
    }
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_syscsr_get_version */
neon_status_t neon_syscsr_get_version(neon_syscsr_version_t *version) {
    if (version == NULL) {
        return NEON_INVALID_PARAM;
    }

    uint32_t raw = SYSCSR->VERSION;
    version->major = (uint16_t)((raw & SYSCSR_VERSION_MAJOR_Msk) >> SYSCSR_VERSION_MAJOR_Pos);
    version->minor = (uint16_t)((raw & SYSCSR_VERSION_MINOR_Msk) >> SYSCSR_VERSION_MINOR_Pos);
    version->raw_value = raw;
    return NEON_OK;
}

/** @copydoc neon_syscsr_get_boot_config */
neon_status_t neon_syscsr_get_boot_config(neon_syscsr_boot_config_t *config) {
    if (config == NULL) {
        return NEON_INVALID_PARAM;
    }

    uint32_t raw = SYSCSR->STATUS;
    uint32_t boot_pin = ((raw & SYSCSR_STATUS_BOOT_Msk) != 0UL) ? 1U : 0U;
    uint32_t mode0_pin = ((raw & SYSCSR_STATUS_MODE_0_Msk) != 0UL) ? 1U : 0U;
    uint32_t mode1_pin = ((raw & SYSCSR_STATUS_MODE_1_Msk) != 0UL) ? 1U : 0U;

    config->boot_pin = boot_pin;
    config->mode0_pin = mode0_pin;
    config->mode1_pin = mode1_pin;
    config->test_mode_pin = ((raw & SYSCSR_STATUS_TEST_MODE_Msk) != 0UL) ? 1U : 0U;
    config->test_mode_select_pin = ((raw & SYSCSR_STATUS_TEST_MODE_SEL_Msk) != 0UL) ? 1U : 0U;
    /* TRM Table 3-12 orders the 3-bit boot mode as {MODE_1, MODE_0, BOOT}. */
    config->mode = (neon_syscsr_boot_mode_t)((mode1_pin << 2U) | (mode0_pin << 1U) | boot_pin);
    config->raw_value = raw;
    return NEON_OK;
}

/** @copydoc neon_syscsr_get_boot_mode */
neon_syscsr_boot_mode_t neon_syscsr_get_boot_mode(void) {
    uint32_t raw = SYSCSR->STATUS;
    uint32_t boot_pin = ((raw & SYSCSR_STATUS_BOOT_Msk) != 0UL) ? 1U : 0U;
    uint32_t mode0_pin = ((raw & SYSCSR_STATUS_MODE_0_Msk) != 0UL) ? 1U : 0U;
    uint32_t mode1_pin = ((raw & SYSCSR_STATUS_MODE_1_Msk) != 0UL) ? 1U : 0U;
    return (neon_syscsr_boot_mode_t)((mode1_pin << 2U) | (mode0_pin << 1U) | boot_pin);
}

/** @copydoc neon_syscsr_get_cpu_status */
neon_status_t neon_syscsr_get_cpu_status(neon_syscsr_cpu_status_t *status) {
    if (status == NULL) {
        return NEON_INVALID_PARAM;
    }

    uint32_t raw = SYSCSR->CPU_CTRL;
    status->debug_watchdog_freeze = ((raw & SYSCSR_CPU_CTRL_CPU_DEBUG_Msk) != 0UL) ? 1U : 0U;
    status->wic_request = ((raw & SYSCSR_CPU_CTRL_WICENREQ_Msk) != 0UL) ? 1U : 0U;
    status->wic_acknowledge = ((raw & SYSCSR_CPU_CTRL_WICENACK_Msk) != 0UL) ? 1U : 0U;
    status->wakeup = ((raw & SYSCSR_CPU_CTRL_WAKEUP_Msk) != 0UL) ? 1U : 0U;
    status->wic_sense = (uint8_t)((raw & SYSCSR_CPU_CTRL_WICSENSE_Msk) >> SYSCSR_CPU_CTRL_WICSENSE_Pos);
    status->sleep_hold_requested = ((raw & SYSCSR_CPU_CTRL_SLEEPHOLDREQN_Msk) == 0UL) ? 1U : 0U;
    status->sleep_hold_acknowledge = ((raw & SYSCSR_CPU_CTRL_SLEEPHOLDACKN_Msk) == 0UL) ? 1U : 0U;
    status->sleeping = ((raw & SYSCSR_CPU_CTRL_SLEEPING_Msk) != 0UL) ? 1U : 0U;
    status->sleep_deep = ((raw & SYSCSR_CPU_CTRL_SLEEPDEEP_Msk) != 0UL) ? 1U : 0U;
    status->tx_event = ((raw & SYSCSR_CPU_CTRL_TXEV_Msk) != 0UL) ? 1U : 0U;
    status->system_reset_request = ((raw & SYSCSR_CPU_CTRL_SYSRESETREQ_Msk) != 0UL) ? 1U : 0U;
    status->lockup = ((raw & SYSCSR_CPU_CTRL_LOCKUP_Msk) != 0UL) ? 1U : 0U;
    status->raw_value = raw;
    return NEON_OK;
}

/** @copydoc neon_syscsr_set_debug_watchdog_freeze */
neon_status_t neon_syscsr_set_debug_watchdog_freeze(uint8_t enable) {
    return syscsr_write_boolean_field(&SYSCSR->CPU_CTRL, SYSCSR_CPU_CTRL_CPU_DEBUG_Msk, enable);
}

/** @copydoc neon_syscsr_set_wic_request */
neon_status_t neon_syscsr_set_wic_request(uint8_t enable) {
    return syscsr_write_boolean_field(&SYSCSR->CPU_CTRL, SYSCSR_CPU_CTRL_WICENREQ_Msk, enable);
}

/** @copydoc neon_syscsr_set_sleep_hold */
neon_status_t neon_syscsr_set_sleep_hold(uint8_t hold) {
    if (hold > 1U) {
        return NEON_INVALID_PARAM;
    }

    /* SLEEPHOLDREQN is active low: hold=1 writes 0, hold=0 writes 1. */
    return syscsr_write_boolean_field(&SYSCSR->CPU_CTRL, SYSCSR_CPU_CTRL_SLEEPHOLDREQN_Msk, (hold == 0U) ? 1U : 0U);
}

/** @copydoc neon_syscsr_enter_standby */
neon_status_t neon_syscsr_enter_standby(uint32_t wic_timeout_polls) {
    neon_status_t status = neon_syscsr_set_wic_request(1U);
    if (status != NEON_OK) {
        return status;
    }

    uint32_t remaining = wic_timeout_polls;
    while ((SYSCSR->CPU_CTRL & SYSCSR_CPU_CTRL_WICENACK_Msk) == 0UL) {
        if (remaining == 0U) {
            (void)neon_syscsr_set_wic_request(0U);
            return NEON_TIMEOUT;
        }
        --remaining;
    }

    neon_dsb();
    neon_wfi();
    neon_isb();

    (void)neon_syscsr_set_wic_request(0U);
    return NEON_OK;
}

/** @copydoc neon_syscsr_set_gpio_coarse_drive */
neon_status_t neon_syscsr_set_gpio_coarse_drive(GPIO_TypeDef *gpio, uint32_t pin_mask,
                                                neon_syscsr_coarse_drive_t drive) {
    const gt32u2086_syscsr_physical_pad_map_t *pads[8];
    const gt32u2086_syscsr_register_set_t *regs[8];

    if ((syscsr_is_valid_gpio(gpio) == 0U) || (pin_mask == 0UL) || ((pin_mask & ~SYSCSR_GPIO_PIN_MASK) != 0UL) ||
        (drive > NEON_SYSCSR_COARSE_DRIVE_HIGH)) {
        return NEON_INVALID_PARAM;
    }

    for (uint32_t bit = 0UL; bit < 8UL; ++bit) {
        if ((pin_mask & (1UL << bit)) == 0UL) {
            continue;
        }

        gt32u2086_syscsr_physical_pin_t physical_pin;
        neon_status_t status = syscsr_get_gpio_physical_pin(gpio, bit, &physical_pin);
        if (status != NEON_OK) {
            return status;
        }
        status = syscsr_resolve_pad(physical_pin, &pads[bit], &regs[bit]);
        if (status != NEON_OK) {
            return status;
        }
        if ((uint32_t)pads[bit]->pad_index >= SYSCSR_PAD_CTRL_COUNT) {
            return NEON_NOT_SUPPORTED;
        }
    }

    uint32_t primask = neon_irq_save();
    for (uint32_t bit = 0UL; bit < 8UL; ++bit) {
        if ((pin_mask & (1UL << bit)) != 0UL) {
            uint32_t pin_bit = 1UL << pads[bit]->pad_index;
            if (drive == NEON_SYSCSR_COARSE_DRIVE_HIGH) {
                *regs[bit]->pad_control1 |= pin_bit;
            } else {
                *regs[bit]->pad_control1 &= ~pin_bit;
            }
        }
    }
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_syscsr_get_gpio_coarse_drive */
neon_status_t neon_syscsr_get_gpio_coarse_drive(GPIO_TypeDef *gpio, uint32_t pin_mask,
                                                neon_syscsr_coarse_drive_t *drive) {
    if ((syscsr_is_valid_gpio(gpio) == 0U) || (drive == NULL) || (pin_mask == 0UL) ||
        ((pin_mask & ~SYSCSR_GPIO_PIN_MASK) != 0UL) || ((pin_mask & (pin_mask - 1UL)) != 0UL)) {
        return NEON_INVALID_PARAM;
    }

    uint32_t bit = 0UL;
    while (((pin_mask >> bit) & 1UL) == 0UL) {
        ++bit;
    }

    gt32u2086_syscsr_physical_pin_t physical_pin;
    const gt32u2086_syscsr_physical_pad_map_t *pad;
    const gt32u2086_syscsr_register_set_t *regs;
    neon_status_t status = syscsr_get_gpio_physical_pin(gpio, bit, &physical_pin);
    if (status != NEON_OK) {
        return status;
    }
    status = syscsr_resolve_pad(physical_pin, &pad, &regs);
    if (status != NEON_OK) {
        return status;
    }
    if ((uint32_t)pad->pad_index >= SYSCSR_PAD_CTRL_COUNT) {
        return NEON_NOT_SUPPORTED;
    }

    uint32_t pin_bit = 1UL << pad->pad_index;
    *drive = ((*regs->pad_control1 & pin_bit) != 0UL) ? NEON_SYSCSR_COARSE_DRIVE_HIGH : NEON_SYSCSR_COARSE_DRIVE_LOW;
    return NEON_OK;
}

/** @copydoc neon_syscsr_set_jtag_mux */
neon_status_t neon_syscsr_set_jtag_mux(uint8_t enable) {
    if (enable > 1U) {
        return NEON_INVALID_PARAM;
    }

    uint32_t primask = neon_irq_save();
    uint32_t sys_ctrl = SYSCSR->SYS_CTRL;
    uint32_t desired = (enable != 0U) ? SYSCSR_SYS_CTRL_JTAGMUX_SEL_Msk : 0UL;
    if (((sys_ctrl & SYSCSR_SYS_CTRL_JTAGMUX_BLOCK_Msk) != 0UL) &&
        ((sys_ctrl & SYSCSR_SYS_CTRL_JTAGMUX_SEL_Msk) != desired)) {
        neon_irq_restore(primask);
        return NEON_LOCKED;
    }
    SYSCSR->SYS_CTRL = (sys_ctrl & ~SYSCSR_SYS_CTRL_JTAGMUX_SEL_Msk) | desired;
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_syscsr_is_jtag_mux_enabled */
uint8_t neon_syscsr_is_jtag_mux_enabled(void) {
    return ((SYSCSR->SYS_CTRL & SYSCSR_SYS_CTRL_JTAGMUX_SEL_Msk) != 0UL) ? 1U : 0U;
}

/** @copydoc neon_syscsr_request_subsystem_reset */
NEON_RAMFUNC_SECTION("syscsr_reset") neon_status_t neon_syscsr_request_subsystem_reset(void) {
    uint32_t primask = neon_irq_save();

    SYSCSR->SYS_CTRL |= SYSCSR_SYS_CTRL_SW_RESET_REQ_Msk;
    neon_dsb();

    /* Per TRM §4.4.5 and Table 4-10: wait until FLASH_CTRL is idle before issuing
     * the two-write INIT sequence (START=0 -> DSB -> START=1). */
    for (uint32_t attempt = 0UL; attempt < SYSCSR_RESET_ATTEMPTS; ++attempt) {
        uint32_t idle = 0U;
        for (uint32_t poll = 0UL; poll < SYSCSR_RESET_POLLS; ++poll) {
            if (((FLASH_CTRL->STATUS & FLASH_STATUS_BUSY_Msk) == 0UL) &&
                ((FLASH_CTRL->COMMAND & FLASH_COMMAND_START_Msk) == 0UL) &&
                ((FLASH_CTRL->SLOT_COMMAND & FLASH_SLOT_COMMAND_START_Msk) == 0UL)) {
                idle = 1U;
                break;
            }
        }
        if (idle == 0U) {
            continue;
        }

        FLASH_CTRL->COMMAND = SYSCSR_FLASH_INIT_OPCODE;
        neon_dsb();
        FLASH_CTRL->COMMAND = SYSCSR_FLASH_INIT_OPCODE | FLASH_COMMAND_START_Msk;

        for (uint32_t poll = 0UL; poll < SYSCSR_RESET_POLLS; ++poll) {
            if (((FLASH_CTRL->COMMAND & FLASH_COMMAND_START_Msk) == 0UL) &&
                ((FLASH_CTRL->SLOT_COMMAND & FLASH_SLOT_COMMAND_START_Msk) == 0UL) &&
                ((FLASH_CTRL->STATUS & FLASH_STATUS_BUSY_Msk) == 0UL) &&
                ((FLASH_CTRL->STATUS & FLASH_STATUS_INIT_DONE_Msk) != 0UL)) {
                neon_irq_restore(primask);
                return NEON_OK;
            }
        }
    }

    neon_irq_restore(primask);
    return NEON_TIMEOUT;
}

/** @copydoc neon_syscsr_request_global_reset */
NEON_NORETURN void neon_syscsr_request_global_reset(void) {
    (void)neon_irq_save();
    SYSCSR->SYS_CTRL |= SYSCSR_SYS_CTRL_SW_GLOBAL_RST_REQ_Msk;
    neon_dsb();
    for (;;) {
        neon_wfi();
    }
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static neon_status_t syscsr_get_gpio_physical_pin(GPIO_TypeDef const *gpio, uint32_t pin_index,
                                                  gt32u2086_syscsr_physical_pin_t *physical_pin) {
    if ((physical_pin == NULL) || (syscsr_is_valid_gpio(gpio) == 0U) || (pin_index >= 8UL)) {
        return NEON_INVALID_PARAM;
    }

    const gt32u2086_syscsr_gpio_map_t *map = syscsr_find_gpio_map(gpio, pin_index);
    if ((map == NULL) || (map->physical_pin == SYSCSR_PIN_INVALID)) {
        return NEON_NOT_SUPPORTED;
    }

    *physical_pin = map->physical_pin;
    return NEON_OK;
}

static uint8_t syscsr_is_valid_physical_pin(gt32u2086_syscsr_physical_pin_t physical_pin) {
    return ((physical_pin >= SYSCSR_PIN_1) && (physical_pin <= SYSCSR_PIN_80)) ? 1U : 0U;
}

static uint8_t syscsr_is_valid_gpio(GPIO_TypeDef const *gpio) {
    return ((gpio == GPIOA) || (gpio == GPIOB) || (gpio == GPIOC) || (gpio == GPIOD) || (gpio == GPIOE) ||
            (gpio == GPIOF))
               ? 1U
               : 0U;
}

static uint8_t syscsr_is_valid_pad_config(const gt32u2086_syscsr_pad_config_t *config) {
    if (config == NULL) {
        return 0U;
    }

    return ((config->input_enable <= 1U) && (config->pull <= SYSCSR_PULL_DOWN) &&
            (config->drive <= SYSCSR_DRIVE_12MA) && (config->schmitt_enable <= 1U) &&
            (config->slew_rate <= SYSCSR_SLEW_FAST))
               ? 1U
               : 0U;
}

static const gt32u2086_syscsr_physical_pad_map_t *syscsr_find_physical_pad(
    gt32u2086_syscsr_physical_pin_t physical_pin) {
    for (size_t index = 0U; index < SYSCSR_ARRAY_LEN(gt32u2086_syscsr_physical_pad_map); ++index) {
        if (gt32u2086_syscsr_physical_pad_map[index].physical_pin == physical_pin) {
            return &gt32u2086_syscsr_physical_pad_map[index];
        }
    }
    return NULL;
}

static const gt32u2086_syscsr_pin_function_map_t *syscsr_find_function_map(
    gt32u2086_syscsr_physical_pin_t physical_pin) {
    for (size_t index = 0U; index < SYSCSR_ARRAY_LEN(gt32u2086_syscsr_function_map); ++index) {
        if (gt32u2086_syscsr_function_map[index].physical_pin == physical_pin) {
            return &gt32u2086_syscsr_function_map[index];
        }
    }
    return NULL;
}

static const gt32u2086_syscsr_gpio_map_t *syscsr_find_gpio_map(GPIO_TypeDef const *gpio, uint32_t pin_index) {
    for (size_t index = 0U; index < SYSCSR_ARRAY_LEN(gt32u2086_syscsr_gpio_map); ++index) {
        if ((gt32u2086_syscsr_gpio_map[index].gpio_port == gpio) &&
            ((uint32_t)gt32u2086_syscsr_gpio_map[index].gpio_pin_index == pin_index)) {
            return &gt32u2086_syscsr_gpio_map[index];
        }
    }
    return NULL;
}

static neon_status_t syscsr_resolve_pad(gt32u2086_syscsr_physical_pin_t physical_pin,
                                        const gt32u2086_syscsr_physical_pad_map_t **pad,
                                        const gt32u2086_syscsr_register_set_t **registers) {
    if ((pad == NULL) || (registers == NULL) || (syscsr_is_valid_physical_pin(physical_pin) == 0U)) {
        return NEON_INVALID_PARAM;
    }

    *pad = syscsr_find_physical_pad(physical_pin);
    if (*pad == NULL) {
        return NEON_NOT_MAPPED;
    }

    uint32_t group = (uint32_t)(*pad)->register_group;
    if (group >= SYSCSR_EDGE_COUNT) {
        return NEON_NOT_MAPPED;
    }

    *registers = &gt32u2086_syscsr_edge_regs[group];
    return NEON_OK;
}

static neon_status_t syscsr_get_mux_value(gt32u2086_syscsr_physical_pin_t physical_pin,
                                          gt32u2086_syscsr_pin_function_t function, uint32_t *mux_value) {
    if ((mux_value == NULL) || (function <= SYSCSR_PIN_FUNCTION_NONE) || (function >= SYSCSR_PIN_FUNCTION_COUNT)) {
        return NEON_INVALID_PARAM;
    }

    const gt32u2086_syscsr_pin_function_map_t *map = syscsr_find_function_map(physical_pin);
    if (map == NULL) {
        return NEON_NOT_SUPPORTED;
    }

    for (uint32_t mux = 0UL; mux <= SYSCSR_MUX_VALUE_MASK; ++mux) {
        if (map->mux_function[mux] == function) {
            *mux_value = mux;
            return NEON_OK;
        }
    }

    return NEON_NOT_SUPPORTED;
}

static void syscsr_write_mux(const gt32u2086_syscsr_physical_pad_map_t *pad,
                             const gt32u2086_syscsr_register_set_t *registers, uint32_t mux_value) {
    uint32_t mux_index = (uint32_t)pad->pad_index;
    if (mux_index == SYSCSR_PAD_INDEX_FIXED) {
        /* Fixed-GPIO pins (GPIOF_2, GPIOF_3) have no IO_CFG mux field. */
        return;
    }

    volatile uint32_t *io_config;
    uint32_t position;
    if (mux_index < 16UL) {
        io_config = registers->io_config;
        position = mux_index * 2UL;
    } else {
        io_config = registers->io_config_extended;
        position = (mux_index - 16UL) * 2UL;
    }

    uint32_t mask = SYSCSR_MUX_VALUE_MASK << position;
    uint32_t value = *io_config;
    *io_config = (value & ~mask) | ((mux_value & SYSCSR_MUX_VALUE_MASK) << position);
}

static void syscsr_write_pad(const gt32u2086_syscsr_physical_pad_map_t *pad,
                             const gt32u2086_syscsr_register_set_t *registers,
                             const gt32u2086_syscsr_pad_config_t *config) {
    uint32_t index = (uint32_t)pad->pad_index;
    uint32_t pin_bit = 1UL << index;
    uint32_t upper_pin_bit = 1UL << (12UL + index);
    uint32_t pdrv_position = index * 2UL;
    uint32_t pdrv_mask = SYSCSR_PDRV_VALUE_MASK << pdrv_position;

    uint32_t ctrl0 = *registers->pad_control0;
    uint32_t ctrl2 = *registers->pad_control2;
    uint32_t ctrl3 = *registers->pad_control3;
    uint32_t ctrl4 = *registers->pad_control4;

    if (config->input_enable != 0U) {
        ctrl0 |= pin_bit;
    } else {
        ctrl0 &= ~pin_bit;
    }

    if (config->slew_rate == SYSCSR_SLEW_FAST) {
        ctrl2 |= pin_bit;
    } else {
        ctrl2 &= ~pin_bit;
    }

    if (config->schmitt_enable != 0U) {
        ctrl2 |= upper_pin_bit;
    } else {
        ctrl2 &= ~upper_pin_bit;
    }

    ctrl3 &= ~(pin_bit | upper_pin_bit);
    if (config->pull == SYSCSR_PULL_UP) {
        ctrl3 |= upper_pin_bit;
    } else if (config->pull == SYSCSR_PULL_DOWN) {
        ctrl3 |= pin_bit;
    }

    ctrl4 = (ctrl4 & ~pdrv_mask) | (((uint32_t)config->drive & SYSCSR_PDRV_VALUE_MASK) << pdrv_position);

    /* Per TRM §3.4.8 / Table 3-14 Steps 3-5: disable pull cell (PE=1) before changing
     * PD/PU in PAD_CTRL3, then enable pull cell (PE=0) last if pull is active. */
    *registers->pad_control0 = ctrl0 | upper_pin_bit;
    *registers->pad_control2 = ctrl2;
    *registers->pad_control3 = ctrl3;
    *registers->pad_control4 = ctrl4;
    if (config->pull != SYSCSR_PULL_NONE) {
        *registers->pad_control0 = ctrl0 & ~upper_pin_bit;
    }
}

static void syscsr_reset_resolved_pin(const gt32u2086_syscsr_physical_pad_map_t *pad,
                                      const gt32u2086_syscsr_register_set_t *registers) {
    syscsr_write_mux(pad, registers, 0UL);
    if ((uint32_t)pad->pad_index >= SYSCSR_PAD_CTRL_COUNT) {
        return;
    }

    uint32_t index = (uint32_t)pad->pad_index;
    uint32_t pin_bit = 1UL << index;
    uint32_t upper_pin_bit = 1UL << (12UL + index);
    uint32_t pdrv_position = index * 2UL;
    uint32_t pdrv_mask = SYSCSR_PDRV_VALUE_MASK << pdrv_position;
    uint32_t ctrl_pair_mask = pin_bit | upper_pin_bit;
    const gt32u2086_syscsr_pad_reset_t *reset = &gt32u2086_syscsr_pad_reset[(uint32_t)pad->register_group];

    /* Per TRM §3.4.8: disable pull cell (PE=1) before restoring PD/PU, then restore PE/IE last. */
    *registers->pad_control0 |= upper_pin_bit;
    *registers->pad_control1 = (*registers->pad_control1 & ~pin_bit) | (reset->pad_control1 & pin_bit);
    *registers->pad_control2 = (*registers->pad_control2 & ~ctrl_pair_mask) | (reset->pad_control2 & ctrl_pair_mask);
    *registers->pad_control3 = (*registers->pad_control3 & ~ctrl_pair_mask) | (reset->pad_control3 & ctrl_pair_mask);
    *registers->pad_control4 = (*registers->pad_control4 & ~pdrv_mask) | (reset->pad_control4 & pdrv_mask);
    *registers->pad_control0 = (*registers->pad_control0 & ~ctrl_pair_mask) | (reset->pad_control0 & ctrl_pair_mask);
}

static neon_status_t syscsr_write_boolean_field(volatile uint32_t *reg, uint32_t mask, uint8_t enable) {
    if ((reg == NULL) || (enable > 1U)) {
        return NEON_INVALID_PARAM;
    }

    uint32_t primask = neon_irq_save();
    if (enable != 0U) {
        *reg |= mask;
    } else {
        *reg &= ~mask;
    }
    neon_irq_restore(primask);
    return NEON_OK;
}
