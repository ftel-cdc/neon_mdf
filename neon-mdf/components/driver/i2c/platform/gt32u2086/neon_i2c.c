/**
 * @file neon_i2c.c
 * @brief Implementation for I2C (GT32U2086 I2C0).
 * @details
 * Register behavior follows GT32U2086 TRM v1.0 Chapter 17 (DTI I2C controller).
 * Pin routes follow the 80-QFN Base/Testchip 38-GPIO pinout (SDA=15, SCL=16).
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "i2c/neon_i2c.h"
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include "syscsr/platform/gt32u2086/neon_syscsr_internal.h"
#include <stddef.h>
#include <string.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define I2C_CONTEXT_PIN_AUTO (1U << 0)
#define I2C_CONTEXT_RESTORE_IRQ (1U << 1)
#define I2C_CONTEXT_HOLD_BUS (1U << 2)
#define I2C_RECOVERY_POLLS 10000U
#define I2C_DMA_BUSY_MASK (I2C_ISR_DMA_BUSY_TX_Msk | I2C_ISR_DMA_BUSY_RX_Msk)
#define I2C_INTERRUPT_MASK ((uint32_t)NEON_I2C_INTERRUPT_ALL)
#define I2C_FLAG_MASK ((uint32_t)NEON_I2C_FLAG_ALL)
#define I2C_MAX_CLOCK_HZ 60000000U
#define I2C_MAX_SCL_HZ 5000000U
#define I2C_STD_MAX_HZ 100000U
#define I2C_FAST_MAX_HZ 400000U
#define I2C_FAST_PLUS_MAX_HZ 1000000U
#define I2C_HS_MAX_HZ 3400000U
#define I2C_STUCK_LOW_TARGET_MS 25U

#define I2C_TRANSFER_ERROR_FLAGS (I2C_ISR_ARB_LOST_Msk | I2C_ISR_SCL_STUCK_LOW_Msk | I2C_ISR_SDA_STUCK_LOW_Msk)

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static neon_i2c_handle_t *gt32u2086_i2c_owner;
static neon_i2c_config_t i2c_active_config;
static gt32u2086_syscsr_pin_group_t i2c_pins;

/* 80-QFN Base/Testchip I2C0 pin routes: SDA=pin 15 (PA5), SCL=pin 16 (PA6). */
static const gt32u2086_syscsr_pin_route_t i2c_pin_routes[2] = {
    {SYSCSR_PIN_15, SYSCSR_PIN_FUNCTION_I2C0_SDA},
    {SYSCSR_PIN_16, SYSCSR_PIN_FUNCTION_I2C0_SCL},
};

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static uint32_t i2c_ns_to_cycles(uint32_t clock_khz, uint32_t ns);
static void i2c_compute_scl_counts(uint32_t clock_hz, uint32_t khz, uint32_t scl_hz, uint32_t min_low_ns,
                                   uint32_t min_high_ns, uint32_t min_low_cyc, uint32_t sync_overhead,
                                   uint32_t *low_out, uint32_t *high_out);
static neon_status_t i2c_apply_config(neon_i2c_handle_t *hi2c, const neon_i2c_config_t *settings);
static uint32_t i2c_is_valid_handle(const neon_i2c_handle_t *hi2c);
static uint32_t i2c_is_valid_address(uint16_t address);
static uint32_t i2c_is_valid_config(const neon_i2c_config_t *config);
static void i2c_pulse_interrupt_clear(I2C_TypeDef *instance, uint32_t interrupts);
static uint32_t i2c_logical_flags(const I2C_TypeDef *instance);
static neon_status_t i2c_check_transfer_error(neon_i2c_handle_t *hi2c);
static void i2c_abort_master(neon_i2c_handle_t *hi2c, uint32_t transfer_started);
static void i2c_mark_fault(neon_i2c_handle_t *hi2c);
static void i2c_restore_polling_irq(neon_i2c_handle_t *hi2c, uint32_t saved_interrupts, uint32_t irq_enabled,
                                    uint32_t irq_pending);
static neon_status_t i2c_consume_timeout(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls);
static neon_status_t i2c_wait_bus_idle(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls, uint32_t check_error);
static neon_status_t i2c_wait_start_consumed(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls);
static neon_status_t i2c_wait_tx_space(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls);
static neon_status_t i2c_wait_rx_data(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls, uint32_t *transfer_started);
static neon_status_t i2c_wait_transfer_done(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls);
static neon_status_t i2c_stop_master(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls, uint32_t *transfer_started);
static neon_status_t i2c_acquire(neon_i2c_handle_t *hi2c, neon_i2c_state_t state);
static void i2c_release(neon_i2c_handle_t *hi2c);
static void i2c_flush_fifos(I2C_TypeDef *instance);
static neon_status_t i2c_prepare_master(neon_i2c_handle_t *hi2c, uint32_t address, uint32_t size,
                                        neon_i2c_direction_t direction, uint32_t use_sub_address, uint32_t sub_address,
                                        uint32_t repeated_start, uint32_t *timeout_polls, uint32_t *saved_interrupts);
static neon_status_t i2c_finish_polling_transfer(neon_i2c_handle_t *hi2c, uint32_t send_stop, uint32_t *timeout_polls,
                                                 uint32_t *transfer_started);
static neon_status_t i2c_master_write_phase(neon_i2c_handle_t *hi2c, uint32_t address, uint32_t prefix_valid,
                                            uint32_t prefix, const uint8_t *data, uint32_t data_size,
                                            uint32_t send_stop, uint32_t *timeout_polls, uint32_t *transfer_started,
                                            uint32_t *saved_interrupts);
static neon_status_t i2c_master_read_phase(neon_i2c_handle_t *hi2c, uint32_t address, uint32_t use_sub_address,
                                           uint32_t sub_address, uint8_t *data, uint32_t size, uint32_t repeated_start,
                                           uint32_t *timeout_polls, uint32_t *transfer_started,
                                           uint32_t *saved_interrupts);
static neon_status_t i2c_master_write_core(neon_i2c_handle_t *hi2c, uint32_t address, uint32_t prefix_valid,
                                           uint32_t prefix, const uint8_t *data, uint32_t data_size, uint32_t send_stop,
                                           uint32_t timeout_polls);
static neon_status_t i2c_master_read_core(neon_i2c_handle_t *hi2c, uint32_t address, uint32_t use_sub_address,
                                          uint32_t sub_address, uint8_t *data, uint32_t size, uint32_t timeout_polls);
static void i2c_prepare_slave(neon_i2c_handle_t *hi2c, uint32_t *saved_interrupts);
static neon_status_t i2c_finish_slave(neon_i2c_handle_t *hi2c);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_i2c_get_default_config */
void neon_i2c_get_default_config(neon_i2c_config_t *config) {
    if (config == NULL) {
        return;
    }

    *config = (neon_i2c_config_t){0};
    config->mode = NEON_I2C_MODE_MASTER;
    config->speed_mode = NEON_I2C_SPEED_STANDARD_FAST;
    config->addressing_mode = NEON_I2C_ADDRESSING_7BIT;
    config->clock_stretch = NEON_I2C_CLOCK_STRETCH_DISABLE;
    config->pin_config = NEON_I2C_PIN_CONFIG_AUTO;
    config->bus_speed_hz = I2C_STD_MAX_HZ;
    /* Leave timing zeroed so neon_i2c_set_config() always computes counts for the
     * active bus_speed_hz and live SystemCoreClock unless the caller supplies custom counts. */
}

/** @copydoc neon_i2c_calculate_timing */
neon_status_t neon_i2c_calculate_timing(uint32_t i2c_clock_hz, uint32_t scl_hz, neon_i2c_timing_t *timing) {
    if (timing == NULL || i2c_clock_hz == 0U || i2c_clock_hz > I2C_MAX_CLOCK_HZ || scl_hz == 0U ||
        scl_hz > I2C_MAX_SCL_HZ) {
        return NEON_INVALID_PARAM;
    }

    uint32_t khz = (i2c_clock_hz + 999U) / 1000U;
    uint32_t low = 0U;
    uint32_t high = 0U;
    uint32_t hs_mc_low = 0U;
    uint32_t hs_mc_high = 0U;
    neon_i2c_timing_t result = {0};

    if (scl_hz <= I2C_STD_MAX_HZ) {
        /* Standard mode (<= 100 kHz): spike=1, sync=2 -> min low 24 cycles, 6-cycle high overhead. */
        i2c_compute_scl_counts(i2c_clock_hz, khz, scl_hz, 4700U, 4000U, 24U, 6U, &low, &high);
        result.spike_count = 1U;
        result.start_setup_count = i2c_ns_to_cycles(khz, 9500U);
        result.start_hold_count = i2c_ns_to_cycles(khz, 8100U);
        result.stop_setup_count = i2c_ns_to_cycles(khz, 8100U);
        result.sda_hold_count = i2c_ns_to_cycles(khz, 300U);
        result.bus_free_count = i2c_ns_to_cycles(khz, 9500U);
    } else if (scl_hz <= I2C_FAST_MAX_HZ) {
        /* Fast mode (<= 400 kHz). */
        i2c_compute_scl_counts(i2c_clock_hz, khz, scl_hz, 1300U, 600U, 24U, 6U, &low, &high);
        result.spike_count = 1U;
        result.start_setup_count = i2c_ns_to_cycles(khz, 1300U);
        result.start_hold_count = i2c_ns_to_cycles(khz, 1300U);
        result.stop_setup_count = i2c_ns_to_cycles(khz, 1300U);
        result.sda_hold_count = i2c_ns_to_cycles(khz, 300U);
        result.bus_free_count = i2c_ns_to_cycles(khz, 2700U);
    } else if (scl_hz <= I2C_FAST_PLUS_MAX_HZ) {
        /* Fast-Plus mode (<= 1 MHz): TRM §17.4.7 / Table 17-5 require SCL_LOW_CNT >= 24 when SPIKE_CNT = 1. */
        i2c_compute_scl_counts(i2c_clock_hz, khz, scl_hz, 500U, 260U, 24U, 6U, &low, &high);
        result.spike_count = 1U;
        result.start_setup_count = i2c_ns_to_cycles(khz, 260U);
        result.start_hold_count = i2c_ns_to_cycles(khz, 260U);
        result.stop_setup_count = i2c_ns_to_cycles(khz, 260U);
        result.sda_hold_count = i2c_ns_to_cycles(khz, 100U);
        result.bus_free_count = i2c_ns_to_cycles(khz, 500U);
    } else if (scl_hz <= I2C_HS_MAX_HZ) {
        /* High-Speed mode (<= 3.4 MHz): SCL_*_CNT holds HS phase; SCL_*_CNT_HS holds 400 kHz master-code phase. */
        i2c_compute_scl_counts(i2c_clock_hz, khz, scl_hz, 160U, 60U, 4U, 3U, &low, &high);
        i2c_compute_scl_counts(i2c_clock_hz, khz, I2C_FAST_MAX_HZ, 1300U, 600U, 24U, 3U, &hs_mc_low, &hs_mc_high);
        result.spike_count = 0U;
        result.start_setup_count = i2c_ns_to_cycles(khz, 160U);
        result.start_hold_count = i2c_ns_to_cycles(khz, 160U);
        result.stop_setup_count = i2c_ns_to_cycles(khz, 160U);
        result.sda_hold_count = i2c_ns_to_cycles(khz, 20U);
        result.bus_free_count = i2c_ns_to_cycles(khz, 160U);
    } else {
        /* Ultra-Fast mode (<= 5 MHz, push-pull write-only). */
        i2c_compute_scl_counts(i2c_clock_hz, khz, scl_hz, 50U, 50U, 3U, 3U, &low, &high);
        result.spike_count = 0U;
        result.start_setup_count = i2c_ns_to_cycles(khz, 50U);
        result.start_hold_count = i2c_ns_to_cycles(khz, 50U);
        result.stop_setup_count = i2c_ns_to_cycles(khz, 50U);
        result.sda_hold_count = i2c_ns_to_cycles(khz, 20U);
        result.bus_free_count = i2c_ns_to_cycles(khz, 80U);
    }

    if (low == 0U || high == 0U || low > 0xFFFFU || high > 0xFFFFU || hs_mc_low > 0xFFFFU || hs_mc_high > 0xFFFFU) {
        return NEON_INVALID_PARAM;
    }

    /* Scale stuck-low detection to ~25 ms, clamped to the 16-bit hardware counter ceiling (0xFFFF). */
    uint32_t stuck_low = (khz > (0xFFFFU / I2C_STUCK_LOW_TARGET_MS)) ? 0xFFFFU : (khz * I2C_STUCK_LOW_TARGET_MS);
    if (stuck_low == 0U) {
        stuck_low = 1U;
    }

    result.scl_low_count = low;
    result.scl_high_count = high;
    result.scl_low_count_high_speed = hs_mc_low;
    result.scl_high_count_high_speed = hs_mc_high;
    result.scl_stuck_low_count = stuck_low;
    result.sda_stuck_low_count = stuck_low;
    memcpy(timing, &result, sizeof(result));
    return NEON_OK;
}

/** @copydoc neon_i2c_get_state */
neon_i2c_state_t neon_i2c_get_state(const neon_i2c_handle_t *hi2c) {
    return (hi2c == NULL) ? NEON_I2C_STATE_RESET : hi2c->state;
}

/** @copydoc neon_i2c_get_error */
uint32_t neon_i2c_get_error(const neon_i2c_handle_t *hi2c) {
    return (hi2c == NULL) ? NEON_I2C_ERROR_NONE : hi2c->error_code;
}

/** @copydoc neon_i2c_clear_error */
void neon_i2c_clear_error(neon_i2c_handle_t *hi2c) {
    uint32_t primask = neon_irq_save();
    if (hi2c != NULL && hi2c->state == NEON_I2C_STATE_READY) {
        hi2c->error_code = NEON_I2C_ERROR_NONE;
    }
    neon_irq_restore(primask);
}

/** @copydoc neon_i2c_init */
neon_status_t neon_i2c_init(neon_i2c_handle_t *hi2c, neon_i2c_t instance) {
    if (hi2c == NULL || instance != I2C0) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved = neon_irq_save();
    if (gt32u2086_i2c_owner != NULL) {
        neon_irq_restore(saved);
        return NEON_BUSY;
    }
    memset(hi2c, 0, sizeof(*hi2c));
    hi2c->instance = instance;
    hi2c->state = NEON_I2C_STATE_INITIALIZED;
    neon_irq_restore(saved);
    return NEON_OK;
}

/** @copydoc neon_i2c_set_config */
neon_status_t neon_i2c_set_config(neon_i2c_handle_t *hi2c, const neon_i2c_config_t *config) {
    if (i2c_is_valid_handle(hi2c) == 0U || config == NULL) {
        return NEON_INVALID_PARAM;
    }
    if (config->speed_mode == NEON_I2C_SPEED_ULTRA_FAST && config->mode == NEON_I2C_MODE_SLAVE) {
        return NEON_NOT_SUPPORTED;
    }

    neon_i2c_config_t resolved = *config;
    if (resolved.bus_speed_hz != 0U && resolved.timing.scl_low_count == 0U && resolved.timing.scl_high_count == 0U) {
        uint32_t clk_hz = neon_crm_get_system_clock_frequency();
        neon_status_t timing_status = neon_i2c_calculate_timing(clk_hz, resolved.bus_speed_hz, &resolved.timing);
        if (timing_status != NEON_OK) {
            return timing_status;
        }
        /* Ensure High-Speed master-code counts are populated even if caller chose a lower HS bus_speed_hz. */
        if (resolved.speed_mode == NEON_I2C_SPEED_HIGH &&
            (resolved.timing.scl_low_count_high_speed == 0U || resolved.timing.scl_high_count_high_speed == 0U)) {
            uint32_t khz = (clk_hz + 999U) / 1000U;
            uint32_t mc_low = 0U;
            uint32_t mc_high = 0U;
            i2c_compute_scl_counts(clk_hz, khz, I2C_FAST_MAX_HZ, 1300U, 600U, 24U, 6U, &mc_low, &mc_high);
            resolved.timing.scl_low_count_high_speed = mc_low;
            resolved.timing.scl_high_count_high_speed = mc_high;
        }
    }
    if (i2c_is_valid_config(&resolved) == 0U) {
        return NEON_INVALID_PARAM;
    }
    if (hi2c->state == NEON_I2C_STATE_READY || hi2c->state == NEON_I2C_STATE_FAULT) {
        neon_status_t status = neon_i2c_deinit(hi2c);
        if (status != NEON_OK) {
            return status;
        }
        hi2c->state = NEON_I2C_STATE_INITIALIZED;
    }
    return i2c_apply_config(hi2c, &resolved);
}

/** @copydoc neon_i2c_get_config */
neon_status_t neon_i2c_get_config(const neon_i2c_handle_t *hi2c, neon_i2c_config_t *config) {
    if (i2c_is_valid_handle(hi2c) == 0U || config == NULL) {
        return NEON_INVALID_PARAM;
    }
    uint32_t saved = neon_irq_save();
    neon_status_t status = NEON_ERROR;
    if (gt32u2086_i2c_owner == hi2c) {
        status = NEON_BUSY;
        if (hi2c->state == NEON_I2C_STATE_READY) {
            memcpy(config, &i2c_active_config, sizeof(*config));
            status = NEON_OK;
        }
    }
    neon_irq_restore(saved);
    return status;
}

/** @copydoc neon_i2c_get_instance */
neon_i2c_t neon_i2c_get_instance(const neon_i2c_handle_t *hi2c) {
    return (hi2c == NULL) ? NULL : hi2c->instance;
}

/** @copydoc neon_i2c_deinit */
neon_status_t neon_i2c_deinit(neon_i2c_handle_t *hi2c) {
    if (i2c_is_valid_handle(hi2c) == 0U) {
        return NEON_INVALID_PARAM;
    }
    if (hi2c->state == NEON_I2C_STATE_INITIALIZED) {
        hi2c->state = NEON_I2C_STATE_RESET;
        return NEON_OK;
    }

    uint32_t primask = neon_irq_save();
    if (gt32u2086_i2c_owner != hi2c) {
        neon_irq_restore(primask);
        return NEON_ERROR;
    }
    if (hi2c->state != NEON_I2C_STATE_READY && hi2c->state != NEON_I2C_STATE_FAULT) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    /* Request disable alone does not retire outstanding DMAC accesses. */
    if ((hi2c->instance->ISR & I2C_DMA_BUSY_MASK) != 0U ||
        ((hi2c->instance->IDTR | hi2c->instance->IDRR) & I2C_IDTR_ENABLE_Msk) != 0U ||
        (hi2c->state == NEON_I2C_STATE_READY && (hi2c->private_context & I2C_CONTEXT_HOLD_BUS) == 0U &&
         (((hi2c->instance->ISR & I2C_ISR_BUS_BUSY_Msk) != 0U) ||
          ((hi2c->instance->ICTLR & (I2C_ICTLR_START_Msk | I2C_ICTLR_STOP_Msk)) != 0U)))) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    hi2c->state = NEON_I2C_STATE_BUSY_CONFIG;
    neon_irq_restore(primask);

    hi2c->instance->IER = 0U;
    neon_status_t status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_I2C0);
    if (status != NEON_OK) {
        i2c_mark_fault(hi2c);
        return status;
    }
    if ((hi2c->private_context & I2C_CONTEXT_PIN_AUTO) != 0U) {
        gt32u2086_syscsr_release_pins(&i2c_pins);
    }
    status = neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_I2C0);

    if ((hi2c->private_context & I2C_CONTEXT_RESTORE_IRQ) != 0U) {
        NVIC_ClearPendingIRQ(I2C0_IRQn);
        NVIC_EnableIRQ(I2C0_IRQn);
    }
    primask = neon_irq_save();
    gt32u2086_i2c_owner = NULL;
    hi2c->state = NEON_I2C_STATE_RESET;
    hi2c->error_code = NEON_I2C_ERROR_NONE;
    hi2c->private_context = 0U;
    neon_irq_restore(primask);
    return status;
}

/** @copydoc neon_i2c_master_transmit */
neon_status_t neon_i2c_master_transmit(neon_i2c_handle_t *hi2c, uint16_t dev_address, const uint8_t *data,
                                       uint16_t size, uint32_t timeout_polls) {
    if (i2c_is_valid_handle(hi2c) == 0U || data == NULL || size == 0U || size > NEON_I2C_MAX_TRANSFER_SIZE) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_TX);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_MASTER) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    if (i2c_is_valid_address(dev_address) == 0U) {
        i2c_release(hi2c);
        return NEON_INVALID_PARAM;
    }
    hi2c->error_code = NEON_I2C_ERROR_NONE;
    status = i2c_master_write_core(hi2c, dev_address, 0U, 0U, data, size, 1U, timeout_polls);
    i2c_release(hi2c);
    return status;
}

/** @copydoc neon_i2c_master_transmit_nostop */
neon_status_t neon_i2c_master_transmit_nostop(neon_i2c_handle_t *hi2c, uint16_t dev_address, const uint8_t *data,
                                              uint16_t size, uint32_t timeout_polls) {
    if (i2c_is_valid_handle(hi2c) == 0U || data == NULL || size == 0U || size > NEON_I2C_MAX_TRANSFER_SIZE) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_TX);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_MASTER) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    if (i2c_is_valid_address(dev_address) == 0U) {
        i2c_release(hi2c);
        return NEON_INVALID_PARAM;
    }
    hi2c->error_code = NEON_I2C_ERROR_NONE;
    status = i2c_master_write_core(hi2c, dev_address, 0U, 0U, data, size, 0U, timeout_polls);
    i2c_release(hi2c);
    return status;
}

/** @copydoc neon_i2c_master_receive */
neon_status_t neon_i2c_master_receive(neon_i2c_handle_t *hi2c, uint16_t dev_address, uint8_t *data, uint16_t size,
                                      uint32_t timeout_polls) {
    if (i2c_is_valid_handle(hi2c) == 0U || data == NULL || size == 0U || size > NEON_I2C_MAX_TRANSFER_SIZE) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_RX);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_MASTER || i2c_active_config.speed_mode == NEON_I2C_SPEED_ULTRA_FAST) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    if (i2c_is_valid_address(dev_address) == 0U) {
        i2c_release(hi2c);
        return NEON_INVALID_PARAM;
    }
    hi2c->error_code = NEON_I2C_ERROR_NONE;
    status = i2c_master_read_core(hi2c, dev_address, 0U, 0U, data, size, timeout_polls);
    i2c_release(hi2c);
    return status;
}

/** @copydoc neon_i2c_master_transmit_receive */
neon_status_t neon_i2c_master_transmit_receive(neon_i2c_handle_t *hi2c, uint16_t dev_address, const uint8_t *tx_data,
                                               neon_field16_t tx_size, uint8_t *rx_data, neon_field16_t rx_size,
                                               uint32_t timeout_polls) {
    if (i2c_is_valid_handle(hi2c) == 0U || tx_data == NULL || rx_data == NULL || tx_size == 0U || rx_size == 0U ||
        tx_size > NEON_I2C_MAX_TRANSFER_SIZE || rx_size > NEON_I2C_MAX_TRANSFER_SIZE) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_TX);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_MASTER || i2c_active_config.speed_mode == NEON_I2C_SPEED_ULTRA_FAST) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    if (i2c_is_valid_address(dev_address) == 0U) {
        i2c_release(hi2c);
        return NEON_INVALID_PARAM;
    }

    uint32_t saved_interrupts = hi2c->instance->IIER;
    uint32_t saved_auto_end = hi2c->instance->ICFGR & I2C_ICFGR_HW_AUTO_END_Msk;
    uint32_t irq_enabled = NVIC_GetEnableIRQ(I2C0_IRQn);
    uint32_t irq_pending = NVIC_GetPendingIRQ(I2C0_IRQn);
    NVIC_DisableIRQ(I2C0_IRQn);

    hi2c->error_code = NEON_I2C_ERROR_NONE;
    uint32_t transfer_started = 0U;
    status = i2c_master_write_phase(hi2c, dev_address, 0U, 0U, tx_data, tx_size, 0U, &timeout_polls, &transfer_started,
                                    &saved_interrupts);
    if (status == NEON_OK) {
        uint32_t unused_saved = 0U;
        status = i2c_master_read_phase(hi2c, dev_address, 0U, 0U, rx_data, rx_size, 1U, &timeout_polls,
                                       &transfer_started, &unused_saved);
    }
    if (status != NEON_OK) {
        i2c_abort_master(hi2c, transfer_started);
    }
    hi2c->private_context &= ~I2C_CONTEXT_HOLD_BUS;
    if (hi2c->state != NEON_I2C_STATE_FAULT) {
        hi2c->instance->ICFGR = (hi2c->instance->ICFGR & ~I2C_ICFGR_HW_AUTO_END_Msk) | saved_auto_end;
    }
    i2c_restore_polling_irq(hi2c, saved_interrupts, irq_enabled, irq_pending);
    i2c_release(hi2c);
    return status;
}

/** @copydoc neon_i2c_mem_read */
neon_status_t neon_i2c_mem_read(neon_i2c_handle_t *hi2c, uint16_t dev_address, uint8_t register_address, uint8_t *data,
                                neon_field16_t data_size, uint32_t timeout_polls) {
    if (i2c_is_valid_handle(hi2c) == 0U || data == NULL || data_size == 0U || data_size > NEON_I2C_MAX_TRANSFER_SIZE) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_RX);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_MASTER || i2c_active_config.speed_mode == NEON_I2C_SPEED_ULTRA_FAST) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    if (i2c_is_valid_address(dev_address) == 0U) {
        i2c_release(hi2c);
        return NEON_INVALID_PARAM;
    }
    hi2c->error_code = NEON_I2C_ERROR_NONE;
    status = i2c_master_read_core(hi2c, dev_address, 1U, register_address, data, data_size, timeout_polls);
    i2c_release(hi2c);
    return status;
}

/** @copydoc neon_i2c_mem_write */
neon_status_t neon_i2c_mem_write(neon_i2c_handle_t *hi2c, uint16_t dev_address, uint8_t register_address,
                                 const uint8_t *data, neon_field16_t data_size, uint32_t timeout_polls) {
    /* 1-byte register prefix + data_size must not exceed 255 bytes (IBCR 1..255). */
    if (i2c_is_valid_handle(hi2c) == 0U || (data == NULL && data_size != 0U) ||
        data_size > (NEON_I2C_MAX_TRANSFER_SIZE - 1U)) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_TX);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_MASTER) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    if (i2c_is_valid_address(dev_address) == 0U) {
        i2c_release(hi2c);
        return NEON_INVALID_PARAM;
    }
    hi2c->error_code = NEON_I2C_ERROR_NONE;
    status = i2c_master_write_core(hi2c, dev_address, 1U, register_address, data, data_size, 1U, timeout_polls);
    i2c_release(hi2c);
    return status;
}

/** @copydoc neon_i2c_slave_transmit */
neon_status_t neon_i2c_slave_transmit(neon_i2c_handle_t *hi2c, const uint8_t *data, uint16_t size,
                                      uint32_t timeout_polls) {
    if (i2c_is_valid_handle(hi2c) == 0U || data == NULL || size == 0U || size > NEON_I2C_MAX_TRANSFER_SIZE) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_TX);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_SLAVE) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    /* The master must wait until this blocking operation has been armed. */
    if ((hi2c->instance->ISR & I2C_ISR_BUS_BUSY_Msk) != 0U) {
        i2c_release(hi2c);
        return NEON_BUSY;
    }

    uint32_t irq_enabled = NVIC_GetEnableIRQ(I2C0_IRQn);
    uint32_t irq_pending = NVIC_GetPendingIRQ(I2C0_IRQn);
    NVIC_DisableIRQ(I2C0_IRQn);
    uint32_t saved_interrupts = 0U;
    hi2c->error_code = NEON_I2C_ERROR_NONE;
    i2c_prepare_slave(hi2c, &saved_interrupts);

    uint32_t queued = 0U;
    uint32_t stop_settled = 0U;
    uint32_t dir_checked = 0U;
    for (;;) {
        status = i2c_check_transfer_error(hi2c);
        if (status != NEON_OK) {
            break;
        }
        uint32_t iitr = hi2c->instance->IITR;
        uint32_t flags = hi2c->instance->ISR;
        if (dir_checked == 0U && (iitr & I2C_IITR_ADD_MATCH_Msk) != 0U) {
            dir_checked = 1U;
            i2c_pulse_interrupt_clear(hi2c->instance, I2C_IICR_ADD_MATCH_CLR_Msk);
            /* Master must be reading (SLAVE_DIR == 1) for slave transmit. */
            if ((flags & I2C_ISR_SLAVE_DIR_Msk) == 0U) {
                hi2c->error_code |= NEON_I2C_ERROR_DIRECTION_MISMATCH;
                status = NEON_ERROR;
                break;
            }
        }
        if ((iitr & I2C_IITR_STOP_DEC_Msk) != 0U) {
            /* Allow the FIFO read pointer to cross its clock boundary after STOP. */
            if (++stop_settled >= 8U) {
                if (queued < size || (flags & I2C_ISR_TXFF_EMPTY_Msk) == 0U) {
                    hi2c->error_code |= NEON_I2C_ERROR_SHORT_TRANSFER;
                    status = NEON_ERROR;
                }
                break;
            }
        } else if (queued < size && (flags & I2C_ISR_TXFF_FULL_Msk) == 0U) {
            uint32_t word = 0U;
            memcpy(&word, &data[queued++], 1U);
            hi2c->instance->ITDR = word;
        }
        status = i2c_consume_timeout(hi2c, &timeout_polls);
        if (status != NEON_OK) {
            break;
        }
    }

    neon_status_t cleanup = i2c_finish_slave(hi2c);
    if (status == NEON_OK) {
        status = cleanup;
    }
    i2c_restore_polling_irq(hi2c, saved_interrupts, irq_enabled, irq_pending);
    i2c_release(hi2c);
    return status;
}

/** @copydoc neon_i2c_slave_receive */
neon_status_t neon_i2c_slave_receive(neon_i2c_handle_t *hi2c, uint8_t *data, uint16_t size, uint32_t timeout_polls) {
    uint32_t received = 0U;
    return neon_i2c_slave_receive_ex(hi2c, data, size, &received, timeout_polls);
}

/** @copydoc neon_i2c_slave_receive_ex */
neon_status_t neon_i2c_slave_receive_ex(neon_i2c_handle_t *hi2c, uint8_t *data, uint16_t size, uint32_t *received_count,
                                        uint32_t timeout_polls) {
    if (i2c_is_valid_handle(hi2c) == 0U || data == NULL || size == 0U || size > NEON_I2C_MAX_TRANSFER_SIZE ||
        received_count == NULL) {
        return NEON_INVALID_PARAM;
    }
    *received_count = 0U;
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_RX);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_SLAVE) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    if ((hi2c->instance->ISR & I2C_ISR_BUS_BUSY_Msk) != 0U) {
        i2c_release(hi2c);
        return NEON_BUSY;
    }

    uint32_t irq_enabled = NVIC_GetEnableIRQ(I2C0_IRQn);
    uint32_t irq_pending = NVIC_GetPendingIRQ(I2C0_IRQn);
    NVIC_DisableIRQ(I2C0_IRQn);
    uint32_t saved_interrupts = 0U;
    hi2c->error_code = NEON_I2C_ERROR_NONE;
    i2c_prepare_slave(hi2c, &saved_interrupts);

    uint32_t received = 0U;
    uint32_t stop_settled = 0U;
    uint32_t dir_checked = 0U;
    for (;;) {
        status = i2c_check_transfer_error(hi2c);
        if (status != NEON_OK) {
            break;
        }
        uint32_t iitr = hi2c->instance->IITR;
        uint32_t flags = hi2c->instance->ISR;
        if (dir_checked == 0U && (iitr & I2C_IITR_ADD_MATCH_Msk) != 0U) {
            dir_checked = 1U;
            i2c_pulse_interrupt_clear(hi2c->instance, I2C_IICR_ADD_MATCH_CLR_Msk);
            /* Master must be writing (SLAVE_DIR == 0) for slave receive. */
            if ((flags & I2C_ISR_SLAVE_DIR_Msk) != 0U) {
                hi2c->error_code |= NEON_I2C_ERROR_DIRECTION_MISMATCH;
                status = NEON_ERROR;
                break;
            }
        }
        if ((flags & I2C_ISR_RXFF_EMPTY_Msk) == 0U) {
            const uint32_t word = hi2c->instance->IRDR & I2C_IRDR_RX_DATA_Msk;
            if (received < size) {
                memcpy(&data[received++], &word, 1U);
            } else {
                hi2c->error_code |= NEON_I2C_ERROR_RX_OVERFLOW;
            }
            stop_settled = 0U;
        } else if ((iitr & I2C_IITR_STOP_DEC_Msk) != 0U && ++stop_settled >= 8U) {
            if (received < size) {
                hi2c->error_code |= NEON_I2C_ERROR_SHORT_TRANSFER;
            }
            if (hi2c->error_code != NEON_I2C_ERROR_NONE) {
                status = NEON_ERROR;
            }
            break;
        }
        status = i2c_consume_timeout(hi2c, &timeout_polls);
        if (status != NEON_OK) {
            break;
        }
    }

    *received_count = received;
    neon_status_t cleanup = i2c_finish_slave(hi2c);
    if (status == NEON_OK) {
        status = cleanup;
    }
    i2c_restore_polling_irq(hi2c, saved_interrupts, irq_enabled, irq_pending);
    i2c_release(hi2c);
    return status;
}

/** @copydoc neon_i2c_slave_set_nack */
neon_status_t neon_i2c_slave_set_nack(neon_i2c_handle_t *hi2c, uint8_t enable) {
    if (enable > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_SLAVE) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    if (enable != 0U) {
        hi2c->instance->ICTLR |= I2C_ICTLR_NACK_Msk;
    } else {
        hi2c->instance->ICTLR &= ~I2C_ICTLR_NACK_Msk;
    }
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_write_data */
neon_status_t neon_i2c_write_data(neon_i2c_handle_t *hi2c, uint8_t data) {
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_TX);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_SLAVE) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    if ((hi2c->instance->ISR & I2C_ISR_TXFF_FULL_Msk) != 0U) {
        status = NEON_BUSY;
    } else {
        hi2c->instance->ITDR = data;
    }
    i2c_release(hi2c);
    return status;
}

/** @copydoc neon_i2c_read_data */
neon_status_t neon_i2c_read_data(neon_i2c_handle_t *hi2c, uint32_t *data) {
    if (data == NULL || ((uintptr_t)data & 3U) != 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_RX);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_SLAVE) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    if ((hi2c->instance->ISR & I2C_ISR_RXFF_EMPTY_Msk) != 0U) {
        status = NEON_BUSY;
    } else {
        *data = hi2c->instance->IRDR & I2C_IRDR_RX_DATA_Msk;
    }
    i2c_release(hi2c);
    return status;
}

/** @copydoc neon_i2c_get_slave_status */
neon_status_t neon_i2c_get_slave_status(const neon_i2c_handle_t *hi2c, neon_i2c_slave_status_t *status) {
    if (i2c_is_valid_handle(hi2c) == 0U || status == NULL || gt32u2086_i2c_owner != hi2c ||
        hi2c->state == NEON_I2C_STATE_RESET) {
        return NEON_INVALID_PARAM;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_SLAVE) {
        return NEON_NOT_SUPPORTED;
    }

    uint32_t snapshot = hi2c->instance->ISR;
    status->matched_address = (snapshot & I2C_ISR_ADDR_MATCH_Msk) >> I2C_ISR_ADDR_MATCH_Pos;
    status->direction = ((snapshot & I2C_ISR_SLAVE_DIR_Msk) != 0U) ? NEON_I2C_DIRECTION_READ : NEON_I2C_DIRECTION_WRITE;
    status->pec = (snapshot & I2C_ISR_PEC_DATA_Msk) >> I2C_ISR_PEC_DATA_Pos;
    return NEON_OK;
}

/** @copydoc neon_i2c_enable_interrupts */
neon_status_t neon_i2c_enable_interrupts(neon_i2c_handle_t *hi2c, uint32_t interrupts) {
    if (interrupts == 0U || (interrupts & ~I2C_INTERRUPT_MASK) != 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    hi2c->instance->IIER |= interrupts;
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_disable_interrupts */
neon_status_t neon_i2c_disable_interrupts(neon_i2c_handle_t *hi2c, uint32_t interrupts) {
    if (interrupts == 0U || (interrupts & ~I2C_INTERRUPT_MASK) != 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    hi2c->instance->IIER &= ~interrupts;
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_get_interrupt_status */
neon_status_t neon_i2c_get_interrupt_status(const neon_i2c_handle_t *hi2c, uint32_t *interrupts) {
    if (i2c_is_valid_handle(hi2c) == 0U || interrupts == NULL || gt32u2086_i2c_owner != hi2c ||
        hi2c->state == NEON_I2C_STATE_RESET) {
        return NEON_INVALID_PARAM;
    }
    *interrupts = hi2c->instance->IITR & I2C_INTERRUPT_MASK;
    return NEON_OK;
}

/** @copydoc neon_i2c_clear_interrupts */
neon_status_t neon_i2c_clear_interrupts(neon_i2c_handle_t *hi2c, uint32_t interrupts) {
    if (interrupts == 0U || (interrupts & ~I2C_INTERRUPT_MASK) != 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    i2c_pulse_interrupt_clear(hi2c->instance, interrupts);
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_get_flags */
neon_status_t neon_i2c_get_flags(const neon_i2c_handle_t *hi2c, uint32_t *flags) {
    if (i2c_is_valid_handle(hi2c) == 0U || flags == NULL || gt32u2086_i2c_owner != hi2c ||
        hi2c->state == NEON_I2C_STATE_RESET) {
        return NEON_INVALID_PARAM;
    }
    *flags = i2c_logical_flags(hi2c->instance);
    return NEON_OK;
}

/** @copydoc neon_i2c_is_active_flag */
neon_status_t neon_i2c_is_active_flag(const neon_i2c_handle_t *hi2c, uint32_t flags, uint32_t *active) {
    if (i2c_is_valid_handle(hi2c) == 0U || active == NULL || flags == 0U || (flags & ~I2C_FLAG_MASK) != 0U ||
        gt32u2086_i2c_owner != hi2c || hi2c->state == NEON_I2C_STATE_RESET) {
        return NEON_INVALID_PARAM;
    }
    *active = ((i2c_logical_flags(hi2c->instance) & flags) == flags) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_i2c_set_dma_config */
neon_status_t neon_i2c_set_dma_config(neon_i2c_handle_t *hi2c, neon_i2c_dma_direction_t direction,
                                      const neon_i2c_dma_config_t *config) {
    if ((uint32_t)direction > NEON_I2C_DMA_RX || config == NULL || (uint32_t)config->mode > NEON_I2C_DMA_BURST ||
        (uint32_t)config->burst_length > NEON_I2C_DMA_BURST_16 || config->total_bytes == 0U ||
        config->total_bytes > NEON_I2C_MAX_TRANSFER_SIZE) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    I2C_TypeDef *instance = hi2c->instance;
    if ((instance->ISR & (I2C_ISR_BUS_BUSY_Msk | I2C_DMA_BUSY_MASK)) != 0U ||
        (instance->ICTLR & (I2C_ICTLR_START_Msk | I2C_ICTLR_STOP_Msk)) != 0U ||
        ((instance->IDTR | instance->IDRR) & I2C_IDTR_ENABLE_Msk) != 0U) {
        i2c_release(hi2c);
        return NEON_BUSY;
    }
    volatile uint32_t *control = (direction == NEON_I2C_DMA_TX) ? &instance->IDTR : &instance->IDRR;
    /* IDTR and IDRR share identical field layouts; keep requests disabled until DMA1 is armed. */
    *control = ((uint32_t)config->burst_length << I2C_IDTR_MAX_BURST_LEN_Pos) |
               ((uint32_t)config->mode << I2C_IDTR_BURST_MODE_Pos) |
               ((uint32_t)config->total_bytes << I2C_IDTR_TOTAL_BYTES_Pos);
    i2c_pulse_interrupt_clear(
        instance, (direction == NEON_I2C_DMA_TX) ? NEON_I2C_INTERRUPT_DMA_TX_DONE : NEON_I2C_INTERRUPT_DMA_RX_DONE);
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_configure_dma */
neon_status_t neon_i2c_configure_dma(neon_i2c_handle_t *hi2c, neon_i2c_dma_direction_t direction, uint8_t enable) {
    if ((uint32_t)direction > NEON_I2C_DMA_RX || enable > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    I2C_TypeDef *instance = hi2c->instance;
    volatile uint32_t *control = (direction == NEON_I2C_DMA_TX) ? &instance->IDTR : &instance->IDRR;
    if (enable != 0U) {
        if ((*control & I2C_IDTR_TOTAL_BYTES_Msk) == 0U) {
            i2c_release(hi2c);
            return NEON_INVALID_PARAM;
        }
        if ((*control & I2C_IDTR_ENABLE_Msk) != 0U ||
            (instance->ISR & (I2C_ISR_BUS_BUSY_Msk | I2C_DMA_BUSY_MASK)) != 0U ||
            (instance->ICTLR & (I2C_ICTLR_START_Msk | I2C_ICTLR_STOP_Msk)) != 0U) {
            i2c_release(hi2c);
            return NEON_BUSY;
        }
        uint32_t done =
            (direction == NEON_I2C_DMA_TX) ? NEON_I2C_INTERRUPT_DMA_TX_DONE : NEON_I2C_INTERRUPT_DMA_RX_DONE;
        i2c_pulse_interrupt_clear(instance, done);
        instance->IIER |= done;
        *control |= I2C_IDTR_ENABLE_Msk;
        neon_dmb();
    } else {
        *control &= ~I2C_IDTR_ENABLE_Msk;
    }
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_is_dma_complete */
neon_status_t neon_i2c_is_dma_complete(const neon_i2c_handle_t *hi2c, neon_i2c_dma_direction_t direction,
                                       uint32_t *complete) {
    if (i2c_is_valid_handle(hi2c) == 0U || gt32u2086_i2c_owner != hi2c || complete == NULL ||
        (uint32_t)direction > NEON_I2C_DMA_RX) {
        return NEON_INVALID_PARAM;
    }
    uint32_t done = (direction == NEON_I2C_DMA_TX) ? NEON_I2C_INTERRUPT_DMA_TX_DONE : NEON_I2C_INTERRUPT_DMA_RX_DONE;
    uint32_t busy = (direction == NEON_I2C_DMA_TX) ? I2C_ISR_DMA_BUSY_TX_Msk : I2C_ISR_DMA_BUSY_RX_Msk;
    *complete = ((hi2c->instance->IITR & done) != 0U && (hi2c->instance->ISR & busy) == 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_i2c_prepare_dma_transfer */
neon_status_t neon_i2c_prepare_dma_transfer(neon_i2c_handle_t *hi2c, uint16_t dev_address,
                                            neon_i2c_dma_direction_t direction, const uint8_t *prefix,
                                            uint32_t prefix_size, const neon_i2c_dma_config_t *dma_config) {
    if ((uint32_t)direction > NEON_I2C_DMA_RX || dma_config == NULL ||
        (uint32_t)dma_config->mode > NEON_I2C_DMA_BURST ||
        (uint32_t)dma_config->burst_length > NEON_I2C_DMA_BURST_16 || dma_config->total_bytes == 0U ||
        dma_config->total_bytes > NEON_I2C_MAX_TRANSFER_SIZE ||
        (prefix_size != 0U && (prefix == NULL || direction == NEON_I2C_DMA_RX)) ||
        prefix_size > NEON_I2C_FIFO_DEPTH || (dma_config->total_bytes + prefix_size) > NEON_I2C_MAX_TRANSFER_SIZE) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_MASTER ||
        (direction == NEON_I2C_DMA_RX && i2c_active_config.speed_mode == NEON_I2C_SPEED_ULTRA_FAST)) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    if (i2c_is_valid_address(dev_address) == 0U) {
        i2c_release(hi2c);
        return NEON_INVALID_PARAM;
    }

    I2C_TypeDef *instance = hi2c->instance;
    if ((instance->ISR & (I2C_ISR_BUS_BUSY_Msk | I2C_DMA_BUSY_MASK)) != 0U ||
        (instance->ICTLR & (I2C_ICTLR_START_Msk | I2C_ICTLR_STOP_Msk)) != 0U ||
        ((instance->IDTR | instance->IDRR) & I2C_IDTR_ENABLE_Msk) != 0U) {
        i2c_release(hi2c);
        return NEON_BUSY;
    }

    instance->IBCER = 0U;
    i2c_flush_fifos(instance);
    i2c_pulse_interrupt_clear(instance, NEON_I2C_INTERRUPT_ALL);

    /* TRM §17.4.11: program IDTR/IDRR with ENABLE=0; caller starts DMA1 first,
     * then calls neon_i2c_enable_dma_request() and neon_i2c_trigger_start(). */
    volatile uint32_t *control = (direction == NEON_I2C_DMA_TX) ? &instance->IDTR : &instance->IDRR;
    *control = ((uint32_t)dma_config->burst_length << I2C_IDTR_MAX_BURST_LEN_Pos) |
               ((uint32_t)dma_config->mode << I2C_IDTR_BURST_MODE_Pos) |
               ((uint32_t)dma_config->total_bytes << I2C_IDTR_TOTAL_BYTES_Pos);

    instance->ITSAR = ((uint32_t)dev_address << I2C_ITSAR_SLAVE_ADDR_Pos) & I2C_ITSAR_SLAVE_ADDR_Msk;
    instance->IBCR = (dma_config->total_bytes + prefix_size) & I2C_IBCR_BYTE_COUNT_Msk;
    uint32_t cfg =
        instance->ICFGR & ~(I2C_ICFGR_READ_WRITE_Msk | I2C_ICFGR_SUB_ADDR_EN_Msk | I2C_ICFGR_HW_AUTO_END_Msk);
    if (direction == NEON_I2C_DMA_RX) {
        cfg |= I2C_ICFGR_READ_WRITE_Msk;
    }
    if (i2c_active_config.hw_auto_end != 0U) {
        cfg |= I2C_ICFGR_HW_AUTO_END_Msk;
    }
    instance->ICFGR = cfg;

    for (uint32_t i = 0U; i < prefix_size; ++i) {
        uint32_t word = 0U;
        memcpy(&word, &prefix[i], 1U);
        instance->ITDR = word;
    }

    uint32_t done_irq =
        (direction == NEON_I2C_DMA_TX) ? NEON_I2C_INTERRUPT_DMA_TX_DONE : NEON_I2C_INTERRUPT_DMA_RX_DONE;
    instance->IIER |=
        NEON_I2C_INTERRUPT_TRANSFER_DONE | NEON_I2C_INTERRUPT_ADDRESS_NACK | NEON_I2C_INTERRUPT_DATA_NACK | done_irq;
    neon_dmb();

    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_enable_dma_request */
neon_status_t neon_i2c_enable_dma_request(neon_i2c_handle_t *hi2c, neon_i2c_dma_direction_t direction) {
    return neon_i2c_configure_dma(hi2c, direction, 1U);
}

/** @copydoc neon_i2c_trigger_start */
neon_status_t neon_i2c_trigger_start(neon_i2c_handle_t *hi2c) {
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_MASTER) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    hi2c->instance->ICTLR |= I2C_ICTLR_START_Msk;
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_wait_bus_idle */
neon_status_t neon_i2c_wait_bus_idle(const neon_i2c_handle_t *hi2c, uint32_t timeout_polls) {
    if (i2c_is_valid_handle(hi2c) == 0U || gt32u2086_i2c_owner != hi2c || hi2c->state == NEON_I2C_STATE_RESET) {
        return NEON_INVALID_PARAM;
    }
    for (;;) {
        if ((hi2c->instance->ICTLR & (I2C_ICTLR_START_Msk | I2C_ICTLR_STOP_Msk)) == 0U &&
            (hi2c->instance->ISR & I2C_ISR_BUS_BUSY_Msk) == 0U) {
            return NEON_OK;
        }
        if (timeout_polls-- == 0U) {
            return NEON_TIMEOUT;
        }
    }
}

/** @copydoc neon_i2c_request_bus_clear */
neon_status_t neon_i2c_request_bus_clear(neon_i2c_handle_t *hi2c) {
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_MASTER) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    hi2c->instance->IBCER |= I2C_IBCER_BUS_CLR_Msk;
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_clear_bus_clear */
neon_status_t neon_i2c_clear_bus_clear(neon_i2c_handle_t *hi2c) {
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_MASTER) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    hi2c->instance->IBCER &= ~I2C_IBCER_BUS_CLR_Msk;
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_generate_stop */
neon_status_t neon_i2c_generate_stop(neon_i2c_handle_t *hi2c) {
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_MASTER) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    hi2c->private_context &= ~I2C_CONTEXT_HOLD_BUS;
    hi2c->instance->ICTLR |= I2C_ICTLR_STOP_Msk;
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_configure_smbus */
neon_status_t neon_i2c_configure_smbus(neon_i2c_handle_t *hi2c, const neon_i2c_smbus_config_t *config) {
    if (config == NULL || config->enable > 1U || config->pec_enable > 1U || config->spike_filter_enable > 1U ||
        config->quick_command_enable > 1U || config->alert_enable > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }

    uint32_t value = 0U;
    if (config->enable != 0U) {
        value |= I2C_ISMBR_SMB_EN_Msk;
    }
    if (config->pec_enable != 0U) {
        value |= I2C_ISMBR_PEC_EN_Msk;
    }
    if (config->spike_filter_enable != 0U) {
        value |= I2C_ISMBR_SF_EN_Msk;
    }
    if (config->quick_command_enable != 0U) {
        value |= I2C_ISMBR_QCMD_EN_Msk;
    }
    if (config->alert_enable != 0U) {
        value |= I2C_ISMBR_ALERT_EN_Msk;
    }
    hi2c->instance->ISMBR = value;
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_clear_smbus_flags */
neon_status_t neon_i2c_clear_smbus_flags(neon_i2c_handle_t *hi2c, uint8_t clear_alert, uint8_t clear_pec) {
    if (clear_alert > 1U || clear_pec > 1U || (clear_alert == 0U && clear_pec == 0U)) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }

    uint32_t smbr_clear = 0U;
    uint32_t iicr_clear = 0U;
    if (clear_alert != 0U) {
        smbr_clear |= I2C_ISMBR_ALERT_DEC_CLR_Msk;
        iicr_clear |= I2C_IICR_ALERT_DEC_CLR_Msk;
    }
    if (clear_pec != 0U) {
        smbr_clear |= I2C_ISMBR_PEC_ERR_CLR_Msk;
        iicr_clear |= I2C_IICR_PEC_ERR_CLR_Msk;
    }
    uint32_t base = hi2c->instance->ISMBR & ~(I2C_ISMBR_ALERT_DEC_CLR_Msk | I2C_ISMBR_PEC_ERR_CLR_Msk);
    hi2c->instance->ISMBR = base | smbr_clear;
    hi2c->instance->ISMBR = base;
    i2c_pulse_interrupt_clear(hi2c->instance, iicr_clear);
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_set_device_id */
neon_status_t neon_i2c_set_device_id(neon_i2c_handle_t *hi2c, uint32_t device_id) {
    if ((device_id & ~I2C_ISDIR_DEV_ID_Msk) != 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_SLAVE) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    hi2c->instance->ISDIR = device_id & I2C_ISDIR_DEV_ID_Msk;
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_enable_device_id_read */
neon_status_t neon_i2c_enable_device_id_read(neon_i2c_handle_t *hi2c, uint8_t enable) {
    if (enable > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    if (i2c_active_config.mode != NEON_I2C_MODE_MASTER) {
        i2c_release(hi2c);
        return NEON_NOT_SUPPORTED;
    }
    hi2c->instance->IDIER = (enable != 0U) ? I2C_IDIER_DEV_ID_Msk : 0U;
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_enable_general_call_reset */
neon_status_t neon_i2c_enable_general_call_reset(neon_i2c_handle_t *hi2c, uint8_t enable) {
    if (enable > 1U) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = i2c_acquire(hi2c, NEON_I2C_STATE_BUSY_CONFIG);
    if (status != NEON_OK) {
        return status;
    }
    hi2c->instance->ISRER = (enable != 0U) ? I2C_ISRER_SW_RESET_Msk : 0U;
    i2c_release(hi2c);
    return NEON_OK;
}

/** @copydoc neon_i2c_get_clock_status */
neon_status_t neon_i2c_get_clock_status(neon_i2c_handle_t *hi2c, neon_i2c_clock_status_t *status) {
    if (i2c_is_valid_handle(hi2c) == 0U || status == NULL || gt32u2086_i2c_owner != hi2c ||
        hi2c->state == NEON_I2C_STATE_RESET) {
        return NEON_INVALID_PARAM;
    }

    uint32_t snapshot = hi2c->instance->ICLFT;
    status->clock_failure = ((snapshot & I2C_ICLFT_CLK_FAILURE_Msk) != 0U) ? 1U : 0U;
    status->failure_address = (snapshot & I2C_ICLFT_ADDR_FAILURE_Msk) >> I2C_ICLFT_ADDR_FAILURE_Pos;
    status->failed_direction =
        ((snapshot & I2C_ICLFT_CMD_FAILURE_Msk) != 0U) ? NEON_I2C_DIRECTION_READ : NEON_I2C_DIRECTION_WRITE;
    if (status->clock_failure != 0U) {
        hi2c->error_code |= NEON_I2C_ERROR_CLOCK;
    }
    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

/* Largest product is 60000 kHz * 9500 ns = 5.7e8, which fits in 32 bits. */
static uint32_t i2c_ns_to_cycles(uint32_t clock_khz, uint32_t ns) {
    return (clock_khz * ns + 999999U) / 1000000U;
}

static void i2c_compute_scl_counts(uint32_t clock_hz, uint32_t khz, uint32_t scl_hz, uint32_t min_low_ns,
                                   uint32_t min_high_ns, uint32_t min_low_cyc, uint32_t sync_overhead,
                                   uint32_t *low_out, uint32_t *high_out) {
    uint32_t period = (clock_hz + scl_hz - 1U) / scl_hz;
    uint32_t low = (period + 1U) / 2U;
    uint32_t min_low = i2c_ns_to_cycles(khz, min_low_ns);
    if (min_low < min_low_cyc) {
        min_low = min_low_cyc;
    }
    if (low < min_low) {
        low = min_low;
    }

    uint32_t high = (period > low) ? (period - low) : 0U;
    uint32_t min_high = i2c_ns_to_cycles(khz, min_high_ns);
    if (min_high <= sync_overhead) {
        min_high = sync_overhead + 1U;
    }
    if (high < min_high) {
        high = min_high;
    }

    *low_out = low;
    *high_out = high - sync_overhead;
}

static neon_status_t i2c_apply_config(neon_i2c_handle_t *hi2c, const neon_i2c_config_t *settings) {
    uint32_t primask = neon_irq_save();
    if (gt32u2086_i2c_owner != NULL || hi2c->state != NEON_I2C_STATE_INITIALIZED) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    gt32u2086_i2c_owner = hi2c;
    memcpy(&i2c_active_config, settings, sizeof(*settings));
    hi2c->state = NEON_I2C_STATE_BUSY_CONFIG;
    hi2c->error_code = NEON_I2C_ERROR_NONE;
    hi2c->private_context = 0U;
    neon_irq_restore(primask);

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_I2C0);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_I2C0);
    }
    if (status == NEON_OK && settings->pin_config == NEON_I2C_PIN_CONFIG_AUTO) {
        status = gt32u2086_syscsr_configure_pins(&i2c_pins, i2c_pin_routes, 2U);
        if (status == NEON_OK) {
            hi2c->private_context |= I2C_CONTEXT_PIN_AUTO;
        }
    }
    if (status != NEON_OK) {
        (void)neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_I2C0);
        primask = neon_irq_save();
        gt32u2086_i2c_owner = NULL;
        hi2c->state = NEON_I2C_STATE_RESET;
        neon_irq_restore(primask);
        return status;
    }

    I2C_TypeDef *instance = hi2c->instance;
    instance->IER = 0U;

    uint32_t cfg = ((uint32_t)settings->speed_mode << I2C_ICFGR_SPEED_MODE_Pos) & I2C_ICFGR_SPEED_MODE_Msk;
    if (settings->mode == NEON_I2C_MODE_MASTER) {
        cfg |= I2C_ICFGR_MASTER_SLAVE_Msk;
    }
    if (settings->addressing_mode == NEON_I2C_ADDRESSING_10BIT) {
        cfg |= I2C_ICFGR_ADDR_MODE_Msk;
    }
    if (settings->clock_stretch == NEON_I2C_CLOCK_STRETCH_ENABLE) {
        cfg |= I2C_ICFGR_STRETCH_EN_Msk;
    }
    if (settings->hw_auto_end != 0U) {
        cfg |= I2C_ICFGR_HW_AUTO_END_Msk;
    }
    instance->ICFGR = cfg;
    instance->ITSAR = ((uint32_t)settings->own_address << I2C_ITSAR_SLAVE_ADDR_Pos) & I2C_ITSAR_SLAVE_ADDR_Msk;
    instance->ISPTR = settings->timing.spike_count;
    instance->ISLTR = ((uint32_t)settings->timing.scl_low_count << I2C_ISLTR_SCL_LOW_CNT_Pos) |
                      ((uint32_t)settings->timing.scl_low_count_high_speed << I2C_ISLTR_SCL_LOW_CNT_HS_Pos);
    instance->ISHTR = ((uint32_t)settings->timing.scl_high_count << I2C_ISHTR_SCL_HIGH_CNT_Pos) |
                      ((uint32_t)settings->timing.scl_high_count_high_speed << I2C_ISHTR_SCL_HIGH_CNT_HS_Pos);
    instance->ISSTR = settings->timing.start_setup_count;
    instance->ISTHTR = settings->timing.start_hold_count;
    instance->ISPSTR = settings->timing.stop_setup_count;
    instance->ISDHTR = settings->timing.sda_hold_count;
    instance->ITTR = settings->timing.bus_free_count;
    instance->ISCSLTR = settings->timing.scl_stuck_low_count;
    instance->ISDSLTR = settings->timing.sda_stuck_low_count;
    instance->ITFTLR = ((uint32_t)settings->fifo.tx_full_level << I2C_ITFTLR_PROG_FLVL_Pos) |
                       ((uint32_t)settings->fifo.tx_empty_level << I2C_ITFTLR_PROG_ELVL_Pos);
    instance->IRFTLR = ((uint32_t)settings->fifo.rx_full_level << I2C_IRFTLR_PROG_FLVL_Pos) |
                       ((uint32_t)settings->fifo.rx_empty_level << I2C_IRFTLR_PROG_ELVL_Pos);
    instance->IER = I2C_IER_ENABLE_Msk;

    primask = neon_irq_save();
    hi2c->state = NEON_I2C_STATE_READY;
    neon_irq_restore(primask);
    return NEON_OK;
}

static uint32_t i2c_is_valid_handle(const neon_i2c_handle_t *hi2c) {
    return (hi2c != NULL && hi2c->instance == I2C0) ? 1U : 0U;
}

static uint32_t i2c_is_valid_address(uint16_t address) {
    uint32_t max_addr = (i2c_active_config.addressing_mode == NEON_I2C_ADDRESSING_10BIT) ? 0x03FFU : 0x007FU;
    return (address <= max_addr) ? 1U : 0U;
}

static uint32_t i2c_is_valid_config(const neon_i2c_config_t *config) {
    if ((uint32_t)config->mode > NEON_I2C_MODE_MASTER || (uint32_t)config->speed_mode > NEON_I2C_SPEED_ULTRA_FAST ||
        (uint32_t)config->addressing_mode > NEON_I2C_ADDRESSING_10BIT ||
        (uint32_t)config->clock_stretch > NEON_I2C_CLOCK_STRETCH_ENABLE ||
        (uint32_t)config->pin_config > NEON_I2C_PIN_CONFIG_KEEP || config->hw_auto_end > 1U ||
        config->timing.scl_low_count == 0U || config->timing.scl_high_count == 0U ||
        config->timing.scl_low_count > 0xFFFFU || config->timing.scl_high_count > 0xFFFFU ||
        config->timing.scl_low_count_high_speed > 0xFFFFU || config->timing.scl_high_count_high_speed > 0xFFFFU ||
        config->timing.spike_count > 0xFFFFU || config->timing.start_setup_count > 0xFFFFU ||
        config->timing.start_hold_count > 0xFFFFU || config->timing.stop_setup_count > 0xFFFFU ||
        config->timing.sda_hold_count > 0xFFFFU || config->timing.bus_free_count > 0xFFFFU ||
        config->timing.scl_stuck_low_count > 0xFFFFU || config->timing.sda_stuck_low_count > 0xFFFFU ||
        config->fifo.tx_full_level > 0x0FU || config->fifo.tx_empty_level > 0x0FU ||
        config->fifo.rx_full_level > 0x0FU || config->fifo.rx_empty_level > 0x0FU) {
        return 0U;
    }

    if (config->mode == NEON_I2C_MODE_SLAVE) {
        uint32_t max_own = (config->addressing_mode == NEON_I2C_ADDRESSING_10BIT) ? 0x03FFU : 0x007FU;
        if (config->own_address > max_own) {
            return 0U;
        }
    }
    if (config->timing.spike_count == 1U && config->timing.scl_low_count < 24U) {
        return 0U;
    }
    if (config->speed_mode == NEON_I2C_SPEED_HIGH &&
        (config->timing.scl_low_count_high_speed == 0U || config->timing.scl_high_count_high_speed == 0U)) {
        return 0U;
    }
    return 1U;
}

static void i2c_pulse_interrupt_clear(I2C_TypeDef *instance, uint32_t interrupts) {
    uint32_t primask = neon_irq_save();
    /* DTI IICR requires a 1 -> 0 clear pulse. */
    instance->IICR = interrupts & I2C_INTERRUPT_MASK;
    instance->IICR = 0U;
    neon_irq_restore(primask);
}

static uint32_t i2c_logical_flags(const I2C_TypeDef *instance) {
    uint32_t raw = instance->ISR;
    uint32_t interrupt = instance->IITR;
    uint32_t flags = (raw & 7U) | ((raw & 0x3FF8U) << 2);
    if ((interrupt & I2C_IITR_TRANSFER_DONE_Msk) != 0U) {
        flags |= NEON_I2C_FLAG_TRANSFER_DONE;
    }
    if ((interrupt & I2C_IITR_ADDR_NACK_Msk) != 0U) {
        flags |= NEON_I2C_FLAG_ADDRESS_NACK;
    }
    if ((interrupt & I2C_IITR_DATA_NACK_Msk) != 0U) {
        flags |= NEON_I2C_FLAG_DATA_NACK;
    }
    return flags;
}

static neon_status_t i2c_check_transfer_error(neon_i2c_handle_t *hi2c) {
    uint32_t status = hi2c->instance->ISR & I2C_TRANSFER_ERROR_FLAGS;
    uint32_t interrupt = hi2c->instance->IITR;
    uint32_t code = NEON_I2C_ERROR_NONE;
    uint32_t clear = 0U;

    if ((status & I2C_ISR_ARB_LOST_Msk) != 0U) {
        code |= NEON_I2C_ERROR_ARBITRATION_LOST;
        clear |= I2C_IICR_ARB_LOST_CLR_Msk;
    }
    if ((status & I2C_ISR_SCL_STUCK_LOW_Msk) != 0U) {
        code |= NEON_I2C_ERROR_SCL_STUCK_LOW;
        clear |= I2C_IICR_SCL_STUCK_LOW_CLR_Msk;
    }
    if ((status & I2C_ISR_SDA_STUCK_LOW_Msk) != 0U) {
        code |= NEON_I2C_ERROR_SDA_STUCK_LOW;
        clear |= I2C_IICR_SDA_STUCK_LOW_CLR_Msk;
    }
    if ((interrupt & I2C_IITR_ADDR_NACK_Msk) != 0U) {
        code |= NEON_I2C_ERROR_ADDRESS_NACK;
        clear |= I2C_IICR_ADDR_NACK_CLR_Msk;
    }
    if ((interrupt & I2C_IITR_DATA_NACK_Msk) != 0U) {
        code |= NEON_I2C_ERROR_DATA_NACK;
        clear |= I2C_IICR_DATA_NACK_CLR_Msk;
    }
    if ((interrupt & I2C_IITR_PEC_ERR_Msk) != 0U) {
        code |= NEON_I2C_ERROR_PEC;
        clear |= I2C_IICR_PEC_ERR_CLR_Msk;
    }
    if (code == NEON_I2C_ERROR_NONE) {
        return NEON_OK;
    }
    hi2c->error_code |= code;
    i2c_pulse_interrupt_clear(hi2c->instance, clear);
    return NEON_ERROR;
}

static void i2c_abort_master(neon_i2c_handle_t *hi2c, uint32_t transfer_started) {
    /* Never send STOP to a bus owned by a different master. */
    if (transfer_started != 0U && (hi2c->error_code & NEON_I2C_ERROR_ARBITRATION_LOST) == 0U) {
        hi2c->instance->ICTLR |= I2C_ICTLR_STOP_Msk;
        uint32_t recovery = I2C_RECOVERY_POLLS;
        while ((hi2c->instance->ICTLR & (I2C_ICTLR_START_Msk | I2C_ICTLR_STOP_Msk)) != 0U ||
               (hi2c->instance->ISR & I2C_ISR_BUS_BUSY_Msk) != 0U) {
            if (recovery-- == 0U) {
                i2c_mark_fault(hi2c);
                return;
            }
        }
        i2c_flush_fifos(hi2c->instance);
    } else if ((hi2c->instance->ICTLR & (I2C_ICTLR_START_Msk | I2C_ICTLR_STOP_Msk)) != 0U) {
        i2c_mark_fault(hi2c);
    }
}

static void i2c_mark_fault(neon_i2c_handle_t *hi2c) {
    hi2c->error_code |= NEON_I2C_ERROR_RECOVERY_REQUIRED;
    hi2c->state = NEON_I2C_STATE_FAULT;
    hi2c->instance->IIER = 0U;
    if (NVIC_GetEnableIRQ(I2C0_IRQn) != 0U) {
        hi2c->private_context |= I2C_CONTEXT_RESTORE_IRQ;
    }
    NVIC_DisableIRQ(I2C0_IRQn);
}

static void i2c_restore_polling_irq(neon_i2c_handle_t *hi2c, uint32_t saved_interrupts, uint32_t irq_enabled,
                                    uint32_t irq_pending) {
    if (hi2c->state == NEON_I2C_STATE_FAULT) {
        if (irq_enabled != 0U) {
            hi2c->private_context |= I2C_CONTEXT_RESTORE_IRQ;
        }
        return;
    }
    hi2c->instance->IIER = saved_interrupts;
    if (irq_pending == 0U) {
        NVIC_ClearPendingIRQ(I2C0_IRQn);
    }
    if (irq_enabled != 0U) {
        NVIC_EnableIRQ(I2C0_IRQn);
    }
}

static neon_status_t i2c_consume_timeout(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls) {
    if (*timeout_polls == 0U) {
        hi2c->error_code |= NEON_I2C_ERROR_TIMEOUT;
        return NEON_TIMEOUT;
    }
    (*timeout_polls)--;
    return NEON_OK;
}

static neon_status_t i2c_wait_bus_idle(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls, uint32_t check_error) {
    while ((hi2c->instance->ISR & I2C_ISR_BUS_BUSY_Msk) != 0U) {
        if (check_error != 0U) {
            neon_status_t status = i2c_check_transfer_error(hi2c);
            if (status != NEON_OK) {
                return status;
            }
        }
        neon_status_t status = i2c_consume_timeout(hi2c, timeout_polls);
        if (status != NEON_OK) {
            return status;
        }
    }
    return (check_error != 0U) ? i2c_check_transfer_error(hi2c) : NEON_OK;
}

static neon_status_t i2c_wait_start_consumed(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls) {
    while ((hi2c->instance->ICTLR & I2C_ICTLR_START_Msk) != 0U) {
        neon_status_t status = i2c_check_transfer_error(hi2c);
        if (status != NEON_OK) {
            return status;
        }
        status = i2c_consume_timeout(hi2c, timeout_polls);
        if (status != NEON_OK) {
            return status;
        }
    }
    return i2c_check_transfer_error(hi2c);
}

static neon_status_t i2c_wait_tx_space(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls) {
    while ((hi2c->instance->ISR & I2C_ISR_TXFF_FULL_Msk) != 0U) {
        neon_status_t status = i2c_check_transfer_error(hi2c);
        if (status != NEON_OK) {
            return status;
        }
        status = i2c_consume_timeout(hi2c, timeout_polls);
        if (status != NEON_OK) {
            return status;
        }
    }
    return i2c_check_transfer_error(hi2c);
}

static neon_status_t i2c_wait_rx_data(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls, uint32_t *transfer_started) {
    for (;;) {
        neon_status_t status = i2c_check_transfer_error(hi2c);
        if (status != NEON_OK) {
            return status;
        }
        /* Release SCL promptly on DONE; STOP preserves unread RX FIFO bytes (TRM §17.4.4). */
        if (*transfer_started != 0U && ((hi2c->instance->ISR & I2C_ISR_TRANSFER_DONE_Msk) != 0U ||
                                        (hi2c->instance->IITR & I2C_IITR_TRANSFER_DONE_Msk) != 0U)) {
            status = i2c_stop_master(hi2c, timeout_polls, transfer_started);
            if (status != NEON_OK) {
                return status;
            }
        }
        if ((hi2c->instance->ISR & I2C_ISR_RXFF_EMPTY_Msk) == 0U) {
            return NEON_OK;
        }
        status = i2c_consume_timeout(hi2c, timeout_polls);
        if (status != NEON_OK) {
            return status;
        }
    }
}

static neon_status_t i2c_wait_transfer_done(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls) {
    while ((hi2c->instance->ISR & I2C_ISR_TRANSFER_DONE_Msk) == 0U &&
           (hi2c->instance->IITR & I2C_IITR_TRANSFER_DONE_Msk) == 0U) {
        neon_status_t status = i2c_check_transfer_error(hi2c);
        if (status != NEON_OK) {
            return status;
        }
        status = i2c_consume_timeout(hi2c, timeout_polls);
        if (status != NEON_OK) {
            return status;
        }
    }
    return i2c_check_transfer_error(hi2c);
}

static neon_status_t i2c_acquire(neon_i2c_handle_t *hi2c, neon_i2c_state_t state) {
    if (i2c_is_valid_handle(hi2c) == 0U) {
        return NEON_INVALID_PARAM;
    }
    uint32_t primask = neon_irq_save();
    if (gt32u2086_i2c_owner != hi2c || hi2c->state == NEON_I2C_STATE_FAULT) {
        neon_irq_restore(primask);
        return NEON_ERROR;
    }
    if (hi2c->state != NEON_I2C_STATE_READY) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    /* DMA requests must be disabled before software touches the FIFOs. */
    if ((state == NEON_I2C_STATE_BUSY_TX || state == NEON_I2C_STATE_BUSY_RX) &&
        (((hi2c->instance->IDTR | hi2c->instance->IDRR) & I2C_IDTR_ENABLE_Msk) != 0U ||
         (hi2c->instance->ISR & I2C_DMA_BUSY_MASK) != 0U)) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }
    hi2c->state = state;
    neon_irq_restore(primask);
    return NEON_OK;
}

static void i2c_release(neon_i2c_handle_t *hi2c) {
    uint32_t primask = neon_irq_save();
    if (hi2c->state != NEON_I2C_STATE_FAULT) {
        hi2c->state = NEON_I2C_STATE_READY;
    }
    neon_irq_restore(primask);
}

static void i2c_flush_fifos(I2C_TypeDef *instance) {
    /* Clearing IER.ENABLE resets both TX and RX FIFO pointers (TRM §17.4.9). */
    instance->IER &= ~I2C_IER_ENABLE_Msk;
    instance->IER |= I2C_IER_ENABLE_Msk;
}

static neon_status_t i2c_prepare_master(neon_i2c_handle_t *hi2c, uint32_t address, uint32_t size,
                                        neon_i2c_direction_t direction, uint32_t use_sub_address, uint32_t sub_address,
                                        uint32_t repeated_start, uint32_t *timeout_polls, uint32_t *saved_interrupts) {
    while ((hi2c->instance->ICTLR & (I2C_ICTLR_START_Msk | I2C_ICTLR_STOP_Msk)) != 0U) {
        neon_status_t status = i2c_consume_timeout(hi2c, timeout_polls);
        if (status != NEON_OK) {
            return status;
        }
    }
    if (repeated_start == 0U) {
        neon_status_t status = i2c_wait_bus_idle(hi2c, timeout_polls, 0U);
        if (status != NEON_OK) {
            return status;
        }
        /* Clear any prior bus-clear request and reset FIFOs while bus is idle. */
        hi2c->instance->IBCER = 0U;
        i2c_flush_fifos(hi2c->instance);
    }

    i2c_pulse_interrupt_clear(hi2c->instance, NEON_I2C_INTERRUPT_ALL);
    if (repeated_start == 0U) {
        *saved_interrupts = hi2c->instance->IIER;
    }
    hi2c->instance->IIER |= I2C_IIER_TRANSFER_DONE_EN_Msk | I2C_IIER_ADDR_NACK_EN_Msk | I2C_IIER_DATA_NACK_EN_Msk;
    if ((hi2c->instance->ISMBR & I2C_ISMBR_PEC_EN_Msk) != 0U) {
        hi2c->instance->IIER |= I2C_IIER_PEC_ERR_EN_Msk;
    }

    hi2c->instance->ITSAR = (address << I2C_ITSAR_SLAVE_ADDR_Pos) & I2C_ITSAR_SLAVE_ADDR_Msk;
    hi2c->instance->IBCR = size & I2C_IBCR_BYTE_COUNT_Msk;
    if (use_sub_address != 0U) {
        volatile uint32_t sub_reg = sub_address;
        hi2c->instance->ISRAR = (sub_reg << I2C_ISRAR_SLAVE_REG_ADDR_Pos) & I2C_ISRAR_SLAVE_REG_ADDR_Msk;
    }

    uint32_t cfg = hi2c->instance->ICFGR & ~(I2C_ICFGR_READ_WRITE_Msk | I2C_ICFGR_SUB_ADDR_EN_Msk);
    if (direction == NEON_I2C_DIRECTION_READ) {
        cfg |= I2C_ICFGR_READ_WRITE_Msk;
    }
    if (use_sub_address != 0U) {
        cfg |= I2C_ICFGR_SUB_ADDR_EN_Msk;
    }
    hi2c->instance->ICFGR = cfg & ~I2C_ICFGR_HW_AUTO_END_Msk;
    return NEON_OK;
}

static neon_status_t i2c_stop_master(neon_i2c_handle_t *hi2c, uint32_t *timeout_polls, uint32_t *transfer_started) {
    hi2c->instance->ICTLR |= I2C_ICTLR_STOP_Msk;
    while ((hi2c->instance->ICTLR & I2C_ICTLR_STOP_Msk) != 0U) {
        neon_status_t status = i2c_consume_timeout(hi2c, timeout_polls);
        if (status != NEON_OK) {
            return status;
        }
    }
    *transfer_started = 0U;
    hi2c->private_context &= ~I2C_CONTEXT_HOLD_BUS;
    return i2c_wait_bus_idle(hi2c, timeout_polls, 1U);
}

static neon_status_t i2c_finish_polling_transfer(neon_i2c_handle_t *hi2c, uint32_t send_stop, uint32_t *timeout_polls,
                                                 uint32_t *transfer_started) {
    neon_status_t status = NEON_OK;
    if (*transfer_started != 0U) {
        status = i2c_wait_transfer_done(hi2c, timeout_polls);
        if (status == NEON_OK) {
            if (send_stop != 0U) {
                status = i2c_stop_master(hi2c, timeout_polls, transfer_started);
            } else {
                hi2c->private_context |= I2C_CONTEXT_HOLD_BUS;
            }
        }
    }
    i2c_pulse_interrupt_clear(hi2c->instance, I2C_IICR_TRANSFER_DONE_CLR_Msk);
    return status;
}

static neon_status_t i2c_master_write_phase(neon_i2c_handle_t *hi2c, uint32_t address, uint32_t prefix_valid,
                                            uint32_t prefix, const uint8_t *data, uint32_t data_size,
                                            uint32_t send_stop, uint32_t *timeout_polls, uint32_t *transfer_started,
                                            uint32_t *saved_interrupts) {
    uint32_t repeated_start = ((hi2c->private_context & I2C_CONTEXT_HOLD_BUS) != 0U) ? 1U : 0U;
    uint32_t total_size = data_size + ((prefix_valid != 0U) ? 1U : 0U);
    neon_status_t status = i2c_prepare_master(hi2c, address, total_size, NEON_I2C_DIRECTION_WRITE, 0U, 0U,
                                              repeated_start, timeout_polls, saved_interrupts);
    if (status == NEON_OK && prefix_valid != 0U) {
        status = i2c_wait_tx_space(hi2c, timeout_polls);
        if (status == NEON_OK) {
            hi2c->instance->ITDR = prefix;
        }
    }

    uint32_t prefill_size = NEON_I2C_FIFO_DEPTH - ((prefix_valid != 0U) ? 1U : 0U);
    if (prefill_size > data_size) {
        prefill_size = data_size;
    }
    uint32_t index = 0U;
    for (; index < prefill_size && status == NEON_OK; index++) {
        status = i2c_wait_tx_space(hi2c, timeout_polls);
        if (status == NEON_OK) {
            uint32_t word = 0U;
            memcpy(&word, &data[index], 1U);
            hi2c->instance->ITDR = word;
        }
    }
    if (status == NEON_OK) {
        hi2c->instance->ICTLR |= I2C_ICTLR_START_Msk;
        *transfer_started = 1U;
        status = i2c_wait_start_consumed(hi2c, timeout_polls);
    }
    for (; index < data_size && status == NEON_OK; index++) {
        status = i2c_wait_tx_space(hi2c, timeout_polls);
        if (status == NEON_OK) {
            uint32_t word = 0U;
            memcpy(&word, &data[index], 1U);
            hi2c->instance->ITDR = word;
        }
    }
    if (status == NEON_OK) {
        status = i2c_finish_polling_transfer(hi2c, send_stop, timeout_polls, transfer_started);
    }
    return status;
}

static neon_status_t i2c_master_read_phase(neon_i2c_handle_t *hi2c, uint32_t address, uint32_t use_sub_address,
                                           uint32_t sub_address, uint8_t *data, uint32_t size, uint32_t repeated_start,
                                           uint32_t *timeout_polls, uint32_t *transfer_started,
                                           uint32_t *saved_interrupts) {
    neon_status_t status = i2c_prepare_master(hi2c, address, size, NEON_I2C_DIRECTION_READ, use_sub_address,
                                              sub_address, repeated_start, timeout_polls, saved_interrupts);
    if (status == NEON_OK) {
        hi2c->instance->ICTLR |= I2C_ICTLR_START_Msk;
        *transfer_started = 1U;
        status = i2c_wait_start_consumed(hi2c, timeout_polls);
    }
    uint32_t index = 0U;
    while (index < size && status == NEON_OK) {
        status = i2c_wait_rx_data(hi2c, timeout_polls, transfer_started);
        if (status == NEON_OK) {
            const uint32_t word = hi2c->instance->IRDR & I2C_IRDR_RX_DATA_Msk;
            memcpy(&data[index], &word, 1U);
            ++index;
        }
    }
    if (status == NEON_OK) {
        status = i2c_finish_polling_transfer(hi2c, 1U, timeout_polls, transfer_started);
    }
    return status;
}

static neon_status_t i2c_master_write_core(neon_i2c_handle_t *hi2c, uint32_t address, uint32_t prefix_valid,
                                           uint32_t prefix, const uint8_t *data, uint32_t data_size, uint32_t send_stop,
                                           uint32_t timeout_polls) {
    uint32_t saved_interrupts = hi2c->instance->IIER;
    uint32_t saved_auto_end = hi2c->instance->ICFGR & I2C_ICFGR_HW_AUTO_END_Msk;
    uint32_t irq_enabled = NVIC_GetEnableIRQ(I2C0_IRQn);
    uint32_t irq_pending = NVIC_GetPendingIRQ(I2C0_IRQn);
    NVIC_DisableIRQ(I2C0_IRQn);

    uint32_t transfer_started = ((hi2c->private_context & I2C_CONTEXT_HOLD_BUS) != 0U) ? 1U : 0U;
    neon_status_t status = i2c_master_write_phase(hi2c, address, prefix_valid, prefix, data, data_size, send_stop,
                                                  &timeout_polls, &transfer_started,
                                                  &saved_interrupts);
    if (status != NEON_OK) {
        hi2c->private_context &= ~I2C_CONTEXT_HOLD_BUS;
        i2c_abort_master(hi2c, transfer_started);
    }
    if (hi2c->state != NEON_I2C_STATE_FAULT) {
        hi2c->instance->ICFGR = (hi2c->instance->ICFGR & ~I2C_ICFGR_HW_AUTO_END_Msk) | saved_auto_end;
    }
    i2c_restore_polling_irq(hi2c, saved_interrupts, irq_enabled, irq_pending);
    return status;
}

static neon_status_t i2c_master_read_core(neon_i2c_handle_t *hi2c, uint32_t address, uint32_t use_sub_address,
                                          uint32_t sub_address, uint8_t *data, uint32_t size, uint32_t timeout_polls) {
    uint32_t saved_interrupts = hi2c->instance->IIER;
    uint32_t saved_auto_end = hi2c->instance->ICFGR & I2C_ICFGR_HW_AUTO_END_Msk;
    uint32_t irq_enabled = NVIC_GetEnableIRQ(I2C0_IRQn);
    uint32_t irq_pending = NVIC_GetPendingIRQ(I2C0_IRQn);
    NVIC_DisableIRQ(I2C0_IRQn);

    uint32_t repeated_start = ((hi2c->private_context & I2C_CONTEXT_HOLD_BUS) != 0U) ? 1U : 0U;
    uint32_t transfer_started = repeated_start;
    neon_status_t status = i2c_master_read_phase(hi2c, address, use_sub_address, sub_address, data, size,
                                                 repeated_start, &timeout_polls, &transfer_started,
                                                 &saved_interrupts);
    if (status != NEON_OK) {
        hi2c->private_context &= ~I2C_CONTEXT_HOLD_BUS;
        i2c_abort_master(hi2c, transfer_started);
    }
    if (hi2c->state != NEON_I2C_STATE_FAULT) {
        hi2c->instance->ICFGR = (hi2c->instance->ICFGR & ~I2C_ICFGR_HW_AUTO_END_Msk) | saved_auto_end;
    }
    i2c_restore_polling_irq(hi2c, saved_interrupts, irq_enabled, irq_pending);
    return status;
}

static void i2c_prepare_slave(neon_i2c_handle_t *hi2c, uint32_t *saved_interrupts) {
    i2c_flush_fifos(hi2c->instance);
    i2c_pulse_interrupt_clear(hi2c->instance, NEON_I2C_INTERRUPT_ALL);
    *saved_interrupts = hi2c->instance->IIER;
    hi2c->instance->IIER = *saved_interrupts | I2C_IIER_STOP_DEC_EN_Msk | I2C_IIER_ADD_MATCH_EN_Msk;
    if ((hi2c->instance->ISMBR & I2C_ISMBR_PEC_EN_Msk) != 0U) {
        hi2c->instance->IIER |= I2C_IIER_PEC_ERR_EN_Msk;
    }
}

/* A slave cannot issue STOP; only reset/reconfigure can recover a stuck active bus. */
static neon_status_t i2c_finish_slave(neon_i2c_handle_t *hi2c) {
    uint32_t recovery = I2C_RECOVERY_POLLS;
    while ((hi2c->instance->ISR & I2C_ISR_BUS_BUSY_Msk) != 0U) {
        if (recovery-- == 0U) {
            hi2c->error_code |= NEON_I2C_ERROR_TIMEOUT;
            i2c_mark_fault(hi2c);
            return NEON_TIMEOUT;
        }
    }
    i2c_flush_fifos(hi2c->instance);
    i2c_pulse_interrupt_clear(hi2c->instance, I2C_IICR_STOP_DEC_CLR_Msk | I2C_IICR_ADD_MATCH_CLR_Msk);
    return NEON_OK;
}
