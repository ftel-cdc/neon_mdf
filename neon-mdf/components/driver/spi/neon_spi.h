/**
 * @file neon_spi.h
 * @brief Public declarations for SPI.
 * @details
 * NEON_SPI - HAL for GT32U2086's DTI SPI controllers (SPI0, SPI1).
 *
 * Register map follows GT32U2086 TRM v1.0 Chapter 16 (legacy Master/Slave SPI
 * and Extended Command mode with optional DDR phases). Master supports
 * 8/16/24/32-bit frames; slave supports 8-bit frames with CLK.DIV >= 2.
 * @note Blocking polling/configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral;
 * timeout_polls values are polling budgets, not milliseconds, where applicable.
 */

#ifndef __NEON_SPI_H__
#define __NEON_SPI_H__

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
#define NEON_SPI_FIFO_DEPTH 8U

/* Default pause between bytes in SCK periods (0 = hardware reset default, safe at any divider). */
#ifndef NEON_SPI_GT32U2086_B2B_SCK_CYCLES
#define NEON_SPI_GT32U2086_B2B_SCK_CYCLES 0U
#endif

/* 1-based DMA peripheral selector IDs for neon_dma_transfer_t.peripheral_slot
 * (CHn_PERIPHERAL_CONFIG.{RD,WR}_PERIPH_NUM; TRM §5.4.4).
 * Same selector ID applies to both TX and RX: SPI0 on DMA0, SPI1 on DMA1. */
#define NEON_SPI0_DMA_PERIPHERAL_ID 1U
#define NEON_SPI1_DMA_PERIPHERAL_ID 4U
#define NEON_SPI0_DMA_SLOT NEON_SPI0_DMA_PERIPHERAL_ID
#define NEON_SPI1_DMA_SLOT NEON_SPI1_DMA_PERIPHERAL_ID

/* Hardware DMA request-line indices (TRM Table 5-4, 0..7).
 * Do NOT pass *_REQ values to neon_dma_transfer_t.peripheral_slot (use *_DMA_PERIPHERAL_ID). */
#define NEON_SPI0_DMA_TX_REQ 0U
#define NEON_SPI0_DMA_RX_REQ 1U
#define NEON_SPI1_DMA_TX_REQ 6U
#define NEON_SPI1_DMA_RX_REQ 7U

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef enum {
    NEON_SPI_MODE_SLAVE = 0,
    NEON_SPI_MODE_MASTER = 1,
    /* Master extended command mode (CTRL.SPI_MODE = 10, TRM §16.4.8). */
    NEON_SPI_MODE_EXTENDED = 2,
} neon_spi_mode_t;

typedef enum {
    /* GT32U2086 80-QFN Base/Testchip:
     * SPI0: SCK=60, MISO=61, MOSI=62, SSN=63
     * SPI1: SCK=17, MISO=21, MOSI=22, SSN=23 */
    NEON_SPI_PIN_CONFIG_AUTO = 0,
    NEON_SPI_PIN_CONFIG_KEEP = 1,
} neon_spi_pin_config_t;

typedef enum {
    NEON_SPI_POLARITY_LOW = 0,
    NEON_SPI_POLARITY_HIGH = 1,
} neon_spi_clock_polarity_t;

typedef enum {
    NEON_SPI_PHASE_1EDGE = 0,
    NEON_SPI_PHASE_2EDGE = 1,
} neon_spi_clock_phase_t;

typedef enum {
    NEON_SPI_FIRSTBIT_MSB = 0,
    NEON_SPI_FIRSTBIT_LSB = 1,
} neon_spi_first_bit_t;

typedef enum {
    NEON_SPI_DATA_WIDTH_8BIT = 8,
    NEON_SPI_DATA_WIDTH_16BIT = 16,
    NEON_SPI_DATA_WIDTH_24BIT = 24,
    NEON_SPI_DATA_WIDTH_32BIT = 32,
} neon_spi_data_width_t;

typedef enum {
    /* Software-managed CS (no hardware SS output enabled). */
    NEON_SPI_SLAVE_SELECT_NONE = 0,
    /* Bonded hardware chip-select output SS0 (SSN). */
    NEON_SPI_SLAVE_SELECT_0 = 1,
} neon_spi_slave_select_t;

typedef enum {
    /* Release SS after each frame. */
    NEON_SPI_SS_MODE_NORMAL = 0,
    /* Manual SS control governed by SS_FORCE, SS_LONG, and T_SS_TIMEOUT. */
    NEON_SPI_SS_MODE_MANUAL = 1,
} neon_spi_slave_select_mode_t;

typedef enum {
    /* In manual mode, keep SS asserted across transfers. */
    NEON_SPI_SS_FORCE_HOLD = 0,
    /* Allow hardware to release SS when timing conditions are satisfied. */
    NEON_SPI_SS_FORCE_RELEASE = 1,
} neon_spi_slave_select_force_t;

typedef enum {
    NEON_SPI_SS_LONG_DISABLE = 0,
    /* Keep SS active until TX FIFO becomes empty. */
    NEON_SPI_SS_LONG_ENABLE = 1,
} neon_spi_slave_select_long_t;

typedef enum {
    NEON_SPI_INTERRUPT_DISABLE = 0,
    /* GT32U2086 gates the combined FIFO interrupt output with CTRL.INT_EN. */
    NEON_SPI_INTERRUPT_ENABLE = 1,
} neon_spi_interrupt_state_t;

typedef enum {
    NEON_SPI_DMA_RX = 0,
    NEON_SPI_DMA_TX = 1,
} neon_spi_dma_direction_t;

typedef enum {
    NEON_SPI_DMA_SINGLE = 0,
    NEON_SPI_DMA_BURST = 1,
} neon_spi_dma_transfer_mode_t;

typedef enum {
    /* GT32U2086 SPI FIFO depth is 8 words; max usable burst is 8 transfers. */
    NEON_SPI_DMA_BURST_2 = 2,
    NEON_SPI_DMA_BURST_4 = 4,
    NEON_SPI_DMA_BURST_8 = 8,
} neon_spi_dma_burst_length_t;

typedef enum {
    NEON_SPI_DMA_DISABLE = 0,
    NEON_SPI_DMA_ENABLE = 1,
} neon_spi_dma_state_t;

typedef enum {
    NEON_SPI_DDR_NONE = 0,
    NEON_SPI_DDR_DATA_ONLY = 1,
    NEON_SPI_DDR_ALL = 3,
} neon_spi_ddr_mode_t;

typedef enum {
    NEON_SPI_FAILED_COMMAND_WRITE = 0,
    NEON_SPI_FAILED_COMMAND_READ = 1,
} neon_spi_failed_command_t;

typedef uint32_t neon_spi_flag_t;
#define NEON_SPI_FLAG_TX_FIFO_FULL ((1U << 0))
#define NEON_SPI_FLAG_TX_FIFO_EMPTY ((1U << 1))
#define NEON_SPI_FLAG_RX_FIFO_FULL ((1U << 2))
#define NEON_SPI_FLAG_RX_FIFO_EMPTY ((1U << 3))
#define NEON_SPI_FLAG_TX_FIFO_PROG_FULL ((1U << 4))
#define NEON_SPI_FLAG_TX_FIFO_PROG_EMPTY ((1U << 5))
#define NEON_SPI_FLAG_RX_FIFO_PROG_FULL ((1U << 6))
#define NEON_SPI_FLAG_RX_FIFO_PROG_EMPTY ((1U << 7))
#define NEON_SPI_FLAG_ALL (0xFFU)

typedef struct {
    neon_field8_t tx_full_level;
    neon_field8_t tx_empty_level;
    neon_field8_t rx_full_level;
    neon_field8_t rx_empty_level;
} neon_spi_fifo_config_t;

typedef enum {
    NEON_SPI_B2B_CORE_CYCLES = 0,
    NEON_SPI_B2B_SCK_CYCLES = 1,
} neon_spi_b2b_unit_t;

typedef struct {
    /* SS setup/hold and timeout use core-clock cycles. */
    neon_field16_t slave_select_to_clock;
    neon_field16_t clock_to_slave_select;
    /* Pause between bytes, including bytes inside a 16/24/32-bit word. */
    neon_field16_t between_frames;
    /* 0 disables the hardware SS timeout. */
    neon_field16_t slave_select_timeout;
    /* SCK units follow divider changes (clamped to 0xFFFF core cycles); CORE units write T_B2B directly. */
    neon_spi_b2b_unit_t between_frames_unit;
    /* Inter-command delay in core-clock cycles for Extended Command mode (TREG2.T_CMD2CMD). */
    neon_field16_t cmd_to_cmd;
} neon_spi_timing_t;

typedef struct {
    neon_spi_mode_t mode;
    neon_spi_clock_polarity_t clock_polarity;
    neon_spi_clock_phase_t clock_phase;
    neon_spi_first_bit_t first_bit;
    neon_spi_data_width_t data_width;
    /* Master/Extended: fSCLK = fCORE / (2 * (clock_divider + 1)), 0..65535.
     * Slave: must be >= 2 (TRM §16.4.3 / CLK.DIV > 1). */
    uint32_t clock_divider;
    neon_spi_slave_select_t slave_select;
    neon_spi_slave_select_mode_t slave_select_mode;
    neon_spi_slave_select_force_t slave_select_force;
    neon_spi_slave_select_long_t slave_select_long;
    neon_spi_interrupt_state_t interrupt_state;
    neon_spi_fifo_config_t fifo;
    neon_spi_timing_t timing;
    neon_spi_pin_config_t pin_config;
} neon_spi_config_t;

typedef struct {
    neon_spi_dma_state_t state;
    neon_spi_dma_transfer_mode_t transfer_mode;
    neon_spi_dma_burst_length_t burst_length;
    /* DTI DMA datapath is 32 bits wide: must be nonzero, <= 65535, and divisible by 4. */
    uint32_t total_bytes;
    /* 0 = one-shot transfer; 1 = continuous circular mode (CTRL_RX/TX.CIRCULAR_MODE). */
    neon_field8_t circular_mode;
} neon_spi_dma_config_t;

typedef struct {
    neon_spi_ddr_mode_t ddr_mode;
    neon_field8_t instruction;
    neon_field8_t instruction_enable;
    /* 0 = write, 1 = read. */
    neon_field8_t is_read;
    neon_field8_t address_enable;
    /* Address length in bytes: 1..4 (used when address_enable != 0). */
    neon_field8_t address_size;
    uint32_t address;
    neon_field8_t alternate_enable;
    /* Alternate-byte length in bytes: 1..4 (used when alternate_enable != 0). */
    neon_field8_t alternate_size;
    uint32_t alternate_bytes;
    /* Dummy cycles: 0..31. */
    neon_field8_t dummy_cycles;
    neon_field8_t data_enable;
    /* Number of data bytes (written to DLR when data_enable != 0). */
    uint32_t data_length;
} neon_spi_ext_command_t;

typedef struct {
    neon_field8_t clock_failure;
    neon_field8_t failure_address;
    neon_spi_failed_command_t failed_command;
} neon_spi_clock_status_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill the default configuration for SPI.
 * @param[out] config Module configuration.
 * @details
 * Defaults to master, mode 0, MSB-first, 8-bit, clock_divider = 2 (valid for both
 * master and slave), SS none, B2B = 0, FIFO full=0xFF / empty=0, and AUTO pin routing.
 */
void neon_spi_get_default_config(neon_spi_config_t *config);

/**
 * @brief Initialize SPI (enables CRM clock, resets peripheral, configures pins and registers).
 * @param[in] instance Peripheral register instance (SPI0 or SPI1).
 * @param[in] init Initialization settings.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_spi_init(SPI_TypeDef *instance, const neon_spi_config_t *init);

/**
 * @brief Deinitialize SPI after verifying TX FIFO and DMA are idle (unless faulted).
 * @param[in] instance Peripheral register instance.
 * @return NEON_OK, NEON_BUSY while TX/DMA active, or an error code.
 */
neon_status_t neon_spi_deinit(SPI_TypeDef *instance);

/**
 * @brief Set SPI clock divider (slave mode requires divider >= 2 per TRM §16.4.3).
 * @param[in] instance Peripheral register instance.
 * @param[in] divider Divider value (0..65535; >= 2 in slave mode).
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_spi_set_clock_divider(SPI_TypeDef *instance, uint32_t divider);

/**
 * @brief Read master/extended SPI serial clock frequency in Hz.
 */
neon_status_t neon_spi_get_clock_frequency(SPI_TypeDef *instance, uint32_t *frequency);

/**
 * @brief Change legacy SPI frame width (8/16/24/32-bit in master; 8-bit only in slave).
 */
neon_status_t neon_spi_set_data_width(SPI_TypeDef *instance, neon_spi_data_width_t width);

/**
 * @brief Select hardware slave-select output (NONE or SS0).
 */
neon_status_t neon_spi_set_slave_select(SPI_TypeDef *instance, neon_spi_slave_select_t slave);

/**
 * @brief Control CMDCONF.RD capture into RX FIFO for DMA/raw streaming.
 */
neon_status_t neon_spi_set_receive_capture(SPI_TypeDef *instance, uint8_t enable);

/**
 * @brief Configure hardware slave-select mode, force, and long-access behavior.
 */
neon_status_t neon_spi_set_slave_select_control(SPI_TypeDef *instance, neon_spi_slave_select_mode_t mode,
                                                neon_spi_slave_select_force_t force,
                                                neon_spi_slave_select_long_t long_access);

/**
 * @brief Configure TX/RX programmable FIFO watermark levels.
 */
neon_status_t neon_spi_set_fifo_config(SPI_TypeDef *instance, const neon_spi_fifo_config_t *config);

/**
 * @brief Update SPI timing registers (TREG0, TREG1, and TREG2.T_CMD2CMD).
 */
neon_status_t neon_spi_set_timing(SPI_TypeDef *instance, const neon_spi_timing_t *timing);

/**
 * @brief Set Extended Command mode inter-command delay (TREG2.T_CMD2CMD).
 */
neon_status_t neon_spi_set_cmd_to_cmd_delay(SPI_TypeDef *instance, uint16_t cycles);

/**
 * @brief Launch a command in Extended Command mode (SPI_MODE = 10, TRM §16.4.8).
 * @param[in] instance Peripheral register instance configured with NEON_SPI_MODE_EXTENDED.
 * @param[in] cmd Extended command phases (writes DLR, AR, ABR, then CONFCMD).
 * @return NEON_OK, NEON_NOT_SUPPORTED if not in Extended mode, NEON_BUSY, or NEON_INVALID_PARAM.
 * @details After NEON_OK, transfer data-phase words via neon_spi_try_write()/try_read() or DMA.
 */
neon_status_t neon_spi_send_extended_command(SPI_TypeDef *instance, const neon_spi_ext_command_t *cmd);

/**
 * @brief Blocking 8-bit SPI transmit (pipelines up to 8 words to preserve SS_LONG).
 */
neon_status_t neon_spi_transmit(SPI_TypeDef *instance, const uint8_t *data, uint16_t size, uint32_t timeout_polls);

/**
 * @brief Blocking 8-bit SPI receive (pipelines up to 8 words to preserve SS_LONG).
 */
neon_status_t neon_spi_receive(SPI_TypeDef *instance, uint8_t *data, uint16_t size, uint32_t timeout_polls);

/**
 * @brief Blocking 8-bit full-duplex SPI transfer (supports both Master and Slave).
 */
neon_status_t neon_spi_transmit_receive(SPI_TypeDef *instance, const uint8_t *tx_data, uint8_t *rx_data, uint16_t size,
                                        uint32_t timeout_polls);

/**
 * @brief Blocking word-aligned SPI transmit (8/16/24/32-bit frames).
 */
neon_status_t neon_spi_transmit_words(SPI_TypeDef *instance, const uint32_t *data, uint16_t count,
                                      uint32_t timeout_polls);

/**
 * @brief Blocking word-aligned SPI receive (8/16/24/32-bit frames).
 */
neon_status_t neon_spi_receive_words(SPI_TypeDef *instance, uint32_t *data, uint16_t count, uint32_t dummy_data,
                                     uint32_t timeout_polls);

/**
 * @brief Blocking word-aligned full-duplex SPI transfer (supports Master and Slave).
 */
neon_status_t neon_spi_transmit_receive_words(SPI_TypeDef *instance, const uint32_t *tx_data, uint32_t *rx_data,
                                              uint16_t count, uint32_t timeout_polls);

/**
 * @brief Non-blocking write of one word to SPI TX FIFO.
 * @param[in] instance Initialized SPI instance.
 * @param[in] data Word to push (masked to current frame width in legacy mode).
 * @return NEON_OK, NEON_BUSY if TX FIFO full or DMA active, or an error code.
 */
neon_status_t neon_spi_try_write(SPI_TypeDef *instance, uint32_t data);

/**
 * @brief Non-blocking read of one word from SPI RX FIFO.
 * @param[in] instance Initialized SPI instance.
 * @param[out] data Word-aligned output buffer.
 * @return NEON_OK, NEON_BUSY if RX FIFO empty or DMA active, or an error code.
 */
neon_status_t neon_spi_try_read(SPI_TypeDef *instance, uint32_t *data);

/**
 * @brief Wait for the final legacy-master SPI frame to leave the wire.
 */
neon_status_t neon_spi_wait_tx_complete(SPI_TypeDef *instance, uint32_t timeout_polls);

/**
 * @brief Enable SPI global FIFO interrupt output (CTRL.INT_EN).
 */
neon_status_t neon_spi_enable_interrupt(SPI_TypeDef *instance);

/**
 * @brief Disable SPI global FIFO interrupt output (CTRL.INT_EN).
 */
neon_status_t neon_spi_disable_interrupt(SPI_TypeDef *instance);

/**
 * @brief Check whether CTRL.INT_EN is enabled.
 */
neon_status_t neon_spi_is_interrupt_enabled(SPI_TypeDef *instance, uint32_t *enabled);

/**
 * @brief Read active SPI FIFO status flags (STT).
 */
neon_status_t neon_spi_get_active_flags(SPI_TypeDef *instance, uint32_t *flags);

/**
 * @brief Check whether all selected SPI FIFO status flags are active.
 */
neon_status_t neon_spi_is_active_flag(SPI_TypeDef *instance, uint32_t flags, uint32_t *active);

/**
 * @brief Snapshot and decode SPI clock-failure status (CLKS, read-to-clear).
 */
neon_status_t neon_spi_get_clock_status(SPI_TypeDef *instance, neon_spi_clock_status_t *status);

/**
 * @brief Configure SPI DMA channel (clears CTRL.DMA_ENABLE while writing CTRL_RX/TX per TRM).
 * @param[in] instance Peripheral register instance.
 * @param[in] direction RX or TX direction.
 * @param[in] config DMA mode, burst (2/4/8), total_bytes, and optional circular_mode.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_spi_configure_dma(SPI_TypeDef *instance, neon_spi_dma_direction_t direction,
                                     const neon_spi_dma_config_t *config);

/**
 * @brief Enable global SPI DMA interface (CTRL.DMA_ENABLE).
 */
neon_status_t neon_spi_enable_dma(SPI_TypeDef *instance);

/**
 * @brief Disable global SPI DMA interface and both RX/TX request channels.
 */
neon_status_t neon_spi_disable_dma(SPI_TypeDef *instance);

/**
 * @brief Check whether CTRL.DMA_ENABLE is set.
 */
neon_status_t neon_spi_is_dma_enabled(SPI_TypeDef *instance, uint32_t *enabled);

/**
 * @brief Check whether SPI DMA transfer-done flag is set for the given direction.
 */
neon_status_t neon_spi_is_dma_complete(SPI_TypeDef *instance, neon_spi_dma_direction_t direction, uint32_t *complete);

/**
 * @brief Check whether circular DMA reconfiguration is currently permitted (STT_DMA.DMA_BUSY_RX/TX).
 * @param[in] instance Initialized SPI instance.
 * @param[in] direction RX or TX direction.
 * @param[out] ready Receives 1 when circular reconfiguration is allowed, 0 otherwise.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_spi_is_dma_ready_for_reconfig(SPI_TypeDef *instance, neon_spi_dma_direction_t direction,
                                                 uint32_t *ready);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_SPI_H__ */
