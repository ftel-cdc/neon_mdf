/**
 * @file neon_i2c.h
 * @brief Public declarations for I2C.
 * @details
 * NEON_I2C - HAL for GT32U2086's DTI I2C controller (I2C0).
 *
 * The public API uses unshifted 7/10-bit addresses and logical values. The backend
 * manages CRM clock/reset, SYSCSR pinmux, FIFO operations, and GT32U2086 IICR
 * clear pulses.
 * @note Blocking polling/configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral;
 * timeout_polls values are polling budgets, not milliseconds, where applicable.
 */

#ifndef __NEON_I2C_H__
#define __NEON_I2C_H__

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "mcu_device.h"
#include "neon_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#if defined(I2C0)
#define NEON_I2C0 I2C0
#endif
#define NEON_I2C_FIFO_DEPTH 32U
/* TRM §17.4.3 / §17.4.11: valid IBCR byte counts are 1..255 (never write 0). */
#define NEON_I2C_MAX_TRANSFER_SIZE 255U

/* 1-based DMA1 peripheral selector ID for neon_dma_transfer_t.peripheral_slot
 * (CHn_PERIPHERAL_CONFIG.{RD,WR}_PERIPH_NUM; TRM §5.4.4, same ID for TX and RX). */
#define NEON_I2C0_DMA_PERIPHERAL_ID 3U
#define NEON_I2C0_DMA_SLOT NEON_I2C0_DMA_PERIPHERAL_ID

/* Hardware DMA1 request-line indices (TRM Table 5-4, 0..7).
 * Do NOT pass *_REQ values to neon_dma_transfer_t.peripheral_slot (use NEON_I2C0_DMA_PERIPHERAL_ID). */
#define NEON_I2C0_DMA_TX_REQ 4U
#define NEON_I2C0_DMA_RX_REQ 5U

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
/** @brief Device I2C register instance pointer alias. */
typedef I2C_TypeDef *neon_i2c_t;

typedef enum {
    NEON_I2C_MODE_SLAVE = 0,
    NEON_I2C_MODE_MASTER = 1,
} neon_i2c_mode_t;

typedef enum {
    NEON_I2C_SPEED_STANDARD_FAST = 0,
    NEON_I2C_SPEED_FAST_PLUS = 1,
    NEON_I2C_SPEED_HIGH = 2,
    /* Unidirectional push-pull master write mode (up to 5 MHz). */
    NEON_I2C_SPEED_ULTRA_FAST = 3,
} neon_i2c_speed_mode_t;

typedef enum {
    NEON_I2C_ADDRESSING_7BIT = 0,
    NEON_I2C_ADDRESSING_10BIT = 1,
} neon_i2c_addressing_mode_t;

typedef enum {
    NEON_I2C_CLOCK_STRETCH_DISABLE = 0,
    NEON_I2C_CLOCK_STRETCH_ENABLE = 1,
} neon_i2c_clock_stretch_t;

typedef enum {
    /* GT32U2086 80-QFN Base/Testchip: SDA=pin 15 (PA5), SCL=pin 16 (PA6).
     * Selectors 19/20 do not expose PAD_CTRL0..4 open-drain controls; external
     * bus pull-up resistors are required. DeInit restores saved mux bits. */
    NEON_I2C_PIN_CONFIG_AUTO = 0,
    /* Preserve pin routing configured by the board/boot firmware. */
    NEON_I2C_PIN_CONFIG_KEEP = 1,
} neon_i2c_pin_config_t;

typedef enum {
    NEON_I2C_STATE_RESET = 0,
    NEON_I2C_STATE_READY = 1,
    NEON_I2C_STATE_BUSY_TX = 2,
    NEON_I2C_STATE_BUSY_RX = 3,
    NEON_I2C_STATE_BUSY_CONFIG = 4,
    NEON_I2C_STATE_INITIALIZED = 5,
    /* STOP/bus recovery failed. Call set_config again after fixing the bus. */
    NEON_I2C_STATE_FAULT = 6,
} neon_i2c_state_t;

typedef enum {
    NEON_I2C_DIRECTION_WRITE = 0,
    NEON_I2C_DIRECTION_READ = 1,
} neon_i2c_direction_t;

typedef enum {
    NEON_I2C_DMA_TX = 0,
    NEON_I2C_DMA_RX = 1,
} neon_i2c_dma_direction_t;

typedef enum {
    NEON_I2C_DMA_SINGLE = 0,
    NEON_I2C_DMA_BURST = 1,
} neon_i2c_dma_mode_t;

typedef enum {
    NEON_I2C_DMA_BURST_2 = 0,
    NEON_I2C_DMA_BURST_4 = 1,
    NEON_I2C_DMA_BURST_8 = 2,
    NEON_I2C_DMA_BURST_16 = 3,
} neon_i2c_dma_burst_t;

typedef struct {
    neon_i2c_dma_mode_t mode;
    neon_i2c_dma_burst_t burst_length;
    neon_field16_t total_bytes; /* 1..255; zero encoding is not used. */
} neon_i2c_dma_config_t;

/* Logical flags; the backend combines ISR with address/data NACK from IITR. */
typedef uint32_t neon_i2c_flag_t;
#define NEON_I2C_FLAG_BUS_BUSY ((1U << 0))
#define NEON_I2C_FLAG_TRANSFER_DONE ((1U << 1))
#define NEON_I2C_FLAG_ARBITRATION_LOST ((1U << 2))
#define NEON_I2C_FLAG_ADDRESS_NACK ((1U << 3))
#define NEON_I2C_FLAG_DATA_NACK ((1U << 4))
#define NEON_I2C_FLAG_TX_FIFO_FULL ((1U << 5))
#define NEON_I2C_FLAG_TX_FIFO_EMPTY ((1U << 6))
#define NEON_I2C_FLAG_TX_FIFO_PROG_FULL ((1U << 7))
#define NEON_I2C_FLAG_TX_FIFO_PROG_EMPTY ((1U << 8))
#define NEON_I2C_FLAG_RX_FIFO_FULL ((1U << 9))
#define NEON_I2C_FLAG_RX_FIFO_EMPTY ((1U << 10))
#define NEON_I2C_FLAG_RX_FIFO_PROG_FULL ((1U << 11))
#define NEON_I2C_FLAG_RX_FIFO_PROG_EMPTY ((1U << 12))
#define NEON_I2C_FLAG_SCL_STUCK_LOW ((1U << 13))
#define NEON_I2C_FLAG_SDA_STUCK_LOW ((1U << 14))
#define NEON_I2C_FLAG_ALERT_DETECTED ((1U << 15))
#define NEON_I2C_FLAG_ALL (0x0000FFFFU)

/* Interrupt bit positions match IIER/IICR/IITR, not ISR flag positions. */
typedef uint32_t neon_i2c_interrupt_t;
#define NEON_I2C_INTERRUPT_TRANSFER_DONE ((1U << 0))
#define NEON_I2C_INTERRUPT_ADDRESS_NACK ((1U << 1))
#define NEON_I2C_INTERRUPT_DATA_NACK ((1U << 2))
#define NEON_I2C_INTERRUPT_TX_FIFO_FULL ((1U << 3))
#define NEON_I2C_INTERRUPT_TX_FIFO_EMPTY ((1U << 4))
#define NEON_I2C_INTERRUPT_TX_FIFO_PROG_FULL ((1U << 5))
#define NEON_I2C_INTERRUPT_TX_FIFO_PROG_EMPTY ((1U << 6))
#define NEON_I2C_INTERRUPT_RX_FIFO_FULL ((1U << 7))
#define NEON_I2C_INTERRUPT_RX_FIFO_EMPTY ((1U << 8))
#define NEON_I2C_INTERRUPT_RX_FIFO_PROG_FULL ((1U << 9))
#define NEON_I2C_INTERRUPT_RX_FIFO_PROG_EMPTY ((1U << 10))
#define NEON_I2C_INTERRUPT_SCL_STUCK_LOW ((1U << 11))
#define NEON_I2C_INTERRUPT_SDA_STUCK_LOW ((1U << 12))
#define NEON_I2C_INTERRUPT_PEC_ERROR ((1U << 13))
#define NEON_I2C_INTERRUPT_ADDRESS_MATCH ((1U << 14))
#define NEON_I2C_INTERRUPT_ARBITRATION_LOST ((1U << 15))
#define NEON_I2C_INTERRUPT_ALERT_DETECTED ((1U << 16))
#define NEON_I2C_INTERRUPT_STOP_DETECTED ((1U << 17))
#define NEON_I2C_INTERRUPT_DMA_TX_DONE ((1U << 18))
#define NEON_I2C_INTERRUPT_DMA_RX_DONE ((1U << 19))
#define NEON_I2C_INTERRUPT_ALL (0x000FFFFFU)

#define NEON_I2C_ERROR_NONE 0x00000000U
#define NEON_I2C_ERROR_ADDRESS_NACK 0x00000001U
#define NEON_I2C_ERROR_DATA_NACK 0x00000002U
#define NEON_I2C_ERROR_ARBITRATION_LOST 0x00000004U
#define NEON_I2C_ERROR_SCL_STUCK_LOW 0x00000008U
#define NEON_I2C_ERROR_SDA_STUCK_LOW 0x00000010U
#define NEON_I2C_ERROR_PEC 0x00000020U
#define NEON_I2C_ERROR_CLOCK 0x00000040U
#define NEON_I2C_ERROR_TIMEOUT 0x00000080U
#define NEON_I2C_ERROR_RECOVERY_REQUIRED 0x00000100U
#define NEON_I2C_ERROR_SHORT_TRANSFER 0x00000200U
#define NEON_I2C_ERROR_RX_OVERFLOW 0x00000400U
#define NEON_I2C_ERROR_DIRECTION_MISMATCH 0x00000800U

typedef struct {
    /* Raw i2c_clk counts. scl_high_count excludes input synchronization/filter latency.
     * In High-Speed mode, scl_*_count_high_speed holds the master-code phase counts (TRM pp. 583-584). */
    neon_field16_t scl_low_count;
    neon_field16_t scl_high_count;
    neon_field16_t scl_low_count_high_speed;
    neon_field16_t scl_high_count_high_speed;
    neon_field16_t spike_count;
    neon_field16_t start_setup_count;
    neon_field16_t start_hold_count;
    neon_field16_t stop_setup_count;
    neon_field16_t sda_hold_count;
    neon_field16_t bus_free_count;
    /* 16-bit stuck-low counters in i2c_clk cycles (max 0xFFFF = 1.09 ms @ 60 MHz). */
    neon_field16_t scl_stuck_low_count;
    neon_field16_t sda_stuck_low_count;
} neon_i2c_timing_t;

typedef struct {
    /* GT32U2086 integrates a 32-byte FIFO with 4-bit watermark fields (0..15). */
    neon_field8_t tx_full_level;
    neon_field8_t tx_empty_level;
    neon_field8_t rx_full_level;
    neon_field8_t rx_empty_level;
} neon_i2c_fifo_config_t;

typedef struct {
    neon_field8_t enable;
    neon_field8_t pec_enable;
    neon_field8_t spike_filter_enable;
    neon_field8_t quick_command_enable;
    neon_field8_t alert_enable;
} neon_i2c_smbus_config_t;

typedef struct {
    neon_i2c_mode_t mode;
    neon_i2c_speed_mode_t speed_mode;
    neon_i2c_addressing_mode_t addressing_mode;
    neon_i2c_clock_stretch_t clock_stretch;
    /* Address in slave mode; ignored in master mode. */
    neon_field16_t own_address;
    neon_i2c_pin_config_t pin_config;
    /* Target SCL frequency in Hz (1..5000000). When nonzero and timing.scl_low_count == 0
     * and timing.scl_high_count == 0, set_config() auto-computes timing from live CRM clock. */
    uint32_t bus_speed_hz;
    neon_i2c_timing_t timing;
    neon_i2c_fifo_config_t fifo;
    /* Nonzero enables ICFGR.HW_AUTO_END (automatic STOP after byte count completes). */
    neon_field8_t hw_auto_end;
} neon_i2c_config_t;

typedef struct {
    neon_field8_t clock_failure;
    neon_field16_t failure_address;
    neon_i2c_direction_t failed_direction;
} neon_i2c_clock_status_t;

typedef struct {
    neon_field8_t matched_address;
    neon_i2c_direction_t direction;
    neon_field8_t pec;
} neon_i2c_slave_status_t;

typedef struct neon_i2c_handle_s {
    /* Driver-owned runtime fields; use the public APIs to inspect or update. */
    neon_i2c_t instance;
    volatile neon_i2c_state_t state;
    volatile uint32_t error_code;
    uint32_t private_context; /* Backend-private; do not modify directly. */
} neon_i2c_handle_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill the default configuration for I2C.
 * @param[out] config Module configuration.
 * @details
 * Defaults to master, Standard/Fast mode, 7-bit addressing, AUTO pins (pins 15/16),
 * bus_speed_hz = 100 kHz, and zeroed timing so neon_i2c_set_config() automatically
 * computes register counts from the live CRM clock for whatever bus_speed_hz is selected.
 */
void neon_i2c_get_default_config(neon_i2c_config_t *config);

/**
 * @brief Calculate conservative I2C timing for GT32U2086 (Standard, Fast, Fast-Plus, HS, UFS).
 * @param[in] i2c_clock_hz Actual I2C input clock, 1..60000000 Hz.
 * @param[in] scl_hz Requested SCL, 1..5000000 Hz. Actual SCL may be slower due to integer division.
 * @param[out] timing Register counts including synchronizer/filter compensation. Unchanged on error.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_i2c_calculate_timing(uint32_t i2c_clock_hz, uint32_t scl_hz, neon_i2c_timing_t *timing);

/**
 * @brief Initialize a caller-owned I2C runtime handle without configuring hardware.
 * @param[out] hi2c Handle storage; it need not be preinitialized.
 * @param[in] instance Device instance, for example NEON_I2C0.
 * @return NEON_OK, NEON_INVALID_PARAM, or NEON_BUSY if the instance is owned.
 */
neon_status_t neon_i2c_init(neon_i2c_handle_t *hi2c, neon_i2c_t instance);

/**
 * @brief Apply configuration and acquire exclusive ownership of the peripheral.
 * @param[in,out] hi2c Initialized handle.
 * @param[in] config Configuration copied by the driver; valid until return.
 * @return NEON_OK, a validation error, NEON_BUSY, or a hardware error.
 * @details Supports Standard/Fast, Fast-Plus (1 MHz), High-Speed (3.4 MHz), and
 * Ultra-Fast (5 MHz master write-only). A FAULT handle can be reconfigured after
 * fixing the bus and quiescing any external DMAC.
 */
neon_status_t neon_i2c_set_config(neon_i2c_handle_t *hi2c, const neon_i2c_config_t *config);

/**
 * @brief Read the active driver-owned configuration.
 * @param[in] hi2c Configured handle.
 * @param[out] config Destination for a configuration snapshot.
 * @return NEON_OK, NEON_INVALID_PARAM, NEON_ERROR if unconfigured, or NEON_BUSY.
 */
neon_status_t neon_i2c_get_config(const neon_i2c_handle_t *hi2c, neon_i2c_config_t *config);

/**
 * @brief Read the peripheral bound to a handle.
 * @param[in] hi2c Initialized handle, or NULL.
 * @return Device instance, or NULL for a NULL handle.
 */
neon_i2c_t neon_i2c_get_instance(const neon_i2c_handle_t *hi2c);

/**
 * @brief Deinitialize I2C, reset hardware, release pins, and disable CRM clock.
 * @param[in,out] hi2c I2C handle and runtime state.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_i2c_deinit(neon_i2c_handle_t *hi2c);

/**
 * @brief Blocking master transmit (1..255 bytes) ending with STOP.
 * @param[in,out] hi2c Configured master handle.
 * @param[in] dev_address Unshifted 7-bit or 10-bit target address.
 * @param[in] data Transfer data; GT32U2086 RAM buffers must own their complete aligned 32-bit words.
 * @param[in] size Number of bytes to transmit (1..255).
 * @param[in] timeout_polls Polling iteration budget, not milliseconds.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_i2c_master_transmit(neon_i2c_handle_t *hi2c, uint16_t dev_address, const uint8_t *data,
                                       uint16_t size, uint32_t timeout_polls);

/**
 * @brief Blocking master transmit (1..255 bytes) WITHOUT issuing STOP (holds bus for repeated START).
 * @param[in,out] hi2c Configured master handle.
 * @param[in] dev_address Unshifted 7-bit or 10-bit target address.
 * @param[in] data Transfer data; GT32U2086 RAM buffers must own their complete aligned 32-bit words.
 * @param[in] size Number of bytes to transmit (1..255).
 * @param[in] timeout_polls Polling iteration budget, not milliseconds.
 * @return NEON_OK on success (bus held), or an error code (STOP issued on error).
 * @details Follow with neon_i2c_master_receive(), neon_i2c_master_transmit(), or neon_i2c_generate_stop().
 */
neon_status_t neon_i2c_master_transmit_nostop(neon_i2c_handle_t *hi2c, uint16_t dev_address, const uint8_t *data,
                                              uint16_t size, uint32_t timeout_polls);

/**
 * @brief Blocking master receive (1..255 bytes) ending with STOP.
 * @param[in,out] hi2c Configured master handle (supports repeated START after master_transmit_nostop).
 * @param[in] dev_address Unshifted 7-bit or 10-bit target address.
 * @param[out] data Receive buffer; GT32U2086 RAM buffers must own their complete aligned 32-bit words.
 * @param[in] size Number of bytes to receive (1..255).
 * @param[in] timeout_polls Polling iteration budget, not milliseconds.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_i2c_master_receive(neon_i2c_handle_t *hi2c, uint16_t dev_address, uint8_t *data, uint16_t size,
                                      uint32_t timeout_polls);

/**
 * @brief Atomic combined master write + repeated START + master read + STOP.
 * @param[in,out] hi2c Configured master handle.
 * @param[in] dev_address Unshifted 7-bit or 10-bit target address.
 * @param[in] tx_data Transmit payload (e.g., 16-bit memory pointer or command bytes).
 * @param[in] tx_size Number of transmit bytes (1..255).
 * @param[out] rx_data Receive buffer.
 * @param[in] rx_size Number of receive bytes (1..255).
 * @param[in] timeout_polls Shared polling iteration budget.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_i2c_master_transmit_receive(neon_i2c_handle_t *hi2c, uint16_t dev_address, const uint8_t *tx_data,
                                               neon_field16_t tx_size, uint8_t *rx_data, neon_field16_t rx_size,
                                               uint32_t timeout_polls);

/**
 * @brief Master register read using hardware 8-bit subaddress and repeated START.
 * @param[in,out] hi2c Configured master handle.
 * @param[in] dev_address Unshifted 7-bit or 10-bit device address.
 * @param[in] register_address 8-bit register subaddress.
 * @param[out] data Receive buffer.
 * @param[in] data_size Number of payload bytes (1..255).
 * @param[in] timeout_polls Polling iteration budget.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_i2c_mem_read(neon_i2c_handle_t *hi2c, uint16_t dev_address, uint8_t register_address, uint8_t *data,
                                neon_field16_t data_size, uint32_t timeout_polls);

/**
 * @brief Master register write (8-bit register subaddress prefix + 0..254 payload bytes).
 * @param[in,out] hi2c Configured master handle.
 * @param[in] dev_address Unshifted 7-bit or 10-bit device address.
 * @param[in] register_address 8-bit register subaddress (sent as first byte).
 * @param[in] data Payload bytes (may be NULL when data_size == 0).
 * @param[in] data_size Number of payload bytes (0..254; total transaction 1..255 bytes).
 * @param[in] timeout_polls Polling iteration budget.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_i2c_mem_write(neon_i2c_handle_t *hi2c, uint16_t dev_address, uint8_t register_address,
                                 const uint8_t *data, neon_field16_t data_size, uint32_t timeout_polls);

/**
 * @brief Blocking slave transmit (verifies master read direction via ISR.SLAVE_DIR).
 * @param[in,out] hi2c Configured slave handle.
 * @param[in] data Bytes to send to the master.
 * @param[in] size Number of bytes (1..255).
 * @param[in] timeout_polls Polling iteration budget.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_i2c_slave_transmit(neon_i2c_handle_t *hi2c, const uint8_t *data, uint16_t size,
                                      uint32_t timeout_polls);

/**
 * @brief Blocking slave receive (verifies master write direction via ISR.SLAVE_DIR).
 * @param[in,out] hi2c Configured slave handle.
 * @param[out] data Buffer for received bytes.
 * @param[in] size Expected number of bytes (1..255).
 * @param[in] timeout_polls Polling iteration budget.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_i2c_slave_receive(neon_i2c_handle_t *hi2c, uint8_t *data, uint16_t size, uint32_t timeout_polls);

/**
 * @brief Receive one slave transaction and report bytes copied before STOP/timeout.
 * @param[in,out] hi2c Configured slave handle.
 * @param[out] data Buffer for received bytes.
 * @param[in] size Buffer capacity (1..255).
 * @param[out] received_count Actual bytes stored (at most size).
 * @param[in] timeout_polls Polling iteration budget.
 * @return NEON_OK on exact match, or NEON_ERROR / NEON_TIMEOUT.
 */
neon_status_t neon_i2c_slave_receive_ex(neon_i2c_handle_t *hi2c, uint8_t *data, uint16_t size, uint32_t *received_count,
                                        uint32_t timeout_polls);

/**
 * @brief Request or clear a slave NACK response (ICTLR.NACK, TRM §17.4.5).
 * @param[in,out] hi2c Configured slave handle.
 * @param[in] enable Nonzero to assert ICTLR.NACK, zero to clear it.
 * @return NEON_OK, NEON_NOT_SUPPORTED in master mode, or an error code.
 */
neon_status_t neon_i2c_slave_set_nack(neon_i2c_handle_t *hi2c, uint8_t enable);

/**
 * @brief Non-blocking write of one byte to TX FIFO in slave mode.
 */
neon_status_t neon_i2c_write_data(neon_i2c_handle_t *hi2c, uint8_t data);

/**
 * @brief Non-blocking read of one byte from RX FIFO in slave mode.
 */
neon_status_t neon_i2c_read_data(neon_i2c_handle_t *hi2c, uint32_t *data);

/**
 * @brief Read slave address-match, direction, and PEC status snapshot.
 */
neon_status_t neon_i2c_get_slave_status(const neon_i2c_handle_t *hi2c, neon_i2c_slave_status_t *status);

/**
 * @brief Enable selected I2C interrupt sources (IIER).
 */
neon_status_t neon_i2c_enable_interrupts(neon_i2c_handle_t *hi2c, uint32_t interrupts);

/**
 * @brief Disable selected I2C interrupt sources (IIER).
 */
neon_status_t neon_i2c_disable_interrupts(neon_i2c_handle_t *hi2c, uint32_t interrupts);

/**
 * @brief Read pending enabled I2C interrupt flags (IITR).
 */
neon_status_t neon_i2c_get_interrupt_status(const neon_i2c_handle_t *hi2c, uint32_t *interrupts);

/**
 * @brief Clear selected I2C interrupt flags via the required IICR 1->0 pulse.
 */
neon_status_t neon_i2c_clear_interrupts(neon_i2c_handle_t *hi2c, uint32_t interrupts);

/**
 * @brief Read logical I2C status flags (combines ISR and IITR).
 */
neon_status_t neon_i2c_get_flags(const neon_i2c_handle_t *hi2c, uint32_t *flags);

/**
 * @brief Check whether all selected logical status flags are active.
 */
neon_status_t neon_i2c_is_active_flag(const neon_i2c_handle_t *hi2c, uint32_t flags, uint32_t *active);

/**
 * @brief Enable or disable I2C DMA requests (IDTR/IDRR.ENABLE).
 */
neon_status_t neon_i2c_configure_dma(neon_i2c_handle_t *hi2c, neon_i2c_dma_direction_t direction, uint8_t enable);

/**
 * @brief Program a disabled I2C DMA request channel while the bus is idle.
 */
neon_status_t neon_i2c_set_dma_config(neon_i2c_handle_t *hi2c, neon_i2c_dma_direction_t direction,
                                      const neon_i2c_dma_config_t *config);

/**
 * @brief Check whether peripheral DMA DONE is asserted and no handshake is active.
 */
neon_status_t neon_i2c_is_dma_complete(const neon_i2c_handle_t *hi2c, neon_i2c_dma_direction_t direction,
                                       uint32_t *complete);

/**
 * @brief Prepare a master I2C frame for DMA transfer (flushes FIFOs, programs IDTR/IDRR with ENABLE=0).
 * @param[in,out] hi2c Configured master I2C handle.
 * @param[in] dev_address Unshifted 7-bit or 10-bit device address.
 * @param[in] direction TX or RX DMA direction.
 * @param[in] prefix Optional leading bytes preloaded into TX FIFO before DMA (TX only; NULL if prefix_size == 0).
 * @param[in] prefix_size Number of prefix bytes (0..NEON_I2C_FIFO_DEPTH; must be 0 for RX).
 * @param[in] dma_config DMA request configuration (total_bytes + prefix_size <= 255).
 * @return NEON_OK on success, or an error code.
 * @details TRM §17.4.11 / Table 17-8 sequence:
 * 1. Call neon_i2c_prepare_dma_transfer() (leaves IDTR/IDRR.ENABLE = 0).
 * 2. Configure and start the DMA1 channel (peripheral_slot = NEON_I2C0_DMA_PERIPHERAL_ID).
 * 3. Call neon_i2c_enable_dma_request() to arm IDTR/IDRR.ENABLE = 1.
 * 4. Call neon_i2c_trigger_start() to begin the I2C bus transaction.
 */
neon_status_t neon_i2c_prepare_dma_transfer(neon_i2c_handle_t *hi2c, uint16_t dev_address,
                                            neon_i2c_dma_direction_t direction, const uint8_t *prefix,
                                            uint32_t prefix_size, const neon_i2c_dma_config_t *dma_config);

/**
 * @brief Arm IDTR.ENABLE or IDRR.ENABLE after the DMA1 channel has been started (TRM §17.4.11).
 * @param[in,out] hi2c Configured I2C handle prepared with neon_i2c_prepare_dma_transfer().
 * @param[in] direction TX or RX DMA direction.
 * @return NEON_OK on success, NEON_BUSY, or an error code.
 */
neon_status_t neon_i2c_enable_dma_request(neon_i2c_handle_t *hi2c, neon_i2c_dma_direction_t direction);

/**
 * @brief Trigger START on a prepared master DMA transaction.
 */
neon_status_t neon_i2c_trigger_start(neon_i2c_handle_t *hi2c);

/**
 * @brief Wait until START/STOP commands finish and the I2C bus is idle.
 */
neon_status_t neon_i2c_wait_bus_idle(const neon_i2c_handle_t *hi2c, uint32_t timeout_polls);

/**
 * @brief Assert IBCER.BUS_CLR to initiate the hardware bus-clear procedure.
 */
neon_status_t neon_i2c_request_bus_clear(neon_i2c_handle_t *hi2c);

/**
 * @brief Deassert IBCER.BUS_CLR after bus-clear recovery completes.
 */
neon_status_t neon_i2c_clear_bus_clear(neon_i2c_handle_t *hi2c);

/**
 * @brief Generate a STOP condition in master mode.
 */
neon_status_t neon_i2c_generate_stop(neon_i2c_handle_t *hi2c);

/**
 * @brief Configure SMBus options (ISMBR).
 */
neon_status_t neon_i2c_configure_smbus(neon_i2c_handle_t *hi2c, const neon_i2c_smbus_config_t *config);

/**
 * @brief Clear SMBus alert and/or PEC error flags.
 */
neon_status_t neon_i2c_clear_smbus_flags(neon_i2c_handle_t *hi2c, uint8_t clear_alert, uint8_t clear_pec);

/**
 * @brief Set the 24-bit slave device ID (ISDIR).
 */
neon_status_t neon_i2c_set_device_id(neon_i2c_handle_t *hi2c, uint32_t device_id);

/**
 * @brief Enable or disable master device-ID read mode (IDIER).
 */
neon_status_t neon_i2c_enable_device_id_read(neon_i2c_handle_t *hi2c, uint8_t enable);

/**
 * @brief Enable or disable general-call software reset (ISRER).
 */
neon_status_t neon_i2c_enable_general_call_reset(neon_i2c_handle_t *hi2c, uint8_t enable);

/**
 * @brief Snapshot and decode I2C clock-failure status (ICLFT, read-to-clear).
 */
neon_status_t neon_i2c_get_clock_status(neon_i2c_handle_t *hi2c, neon_i2c_clock_status_t *status);

/**
 * @brief Read current I2C handle state.
 */
neon_i2c_state_t neon_i2c_get_state(const neon_i2c_handle_t *hi2c);

/**
 * @brief Read latched I2C error bitmask.
 */
uint32_t neon_i2c_get_error(const neon_i2c_handle_t *hi2c);

/**
 * @brief Clear software I2C error bitmask (effective only when READY).
 */
void neon_i2c_clear_error(neon_i2c_handle_t *hi2c);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_I2C_H__ */
