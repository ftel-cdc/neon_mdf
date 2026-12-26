/**
 * @file neon_qspi.h
 * @brief QSPI SDR/DDR command, auto-polling, FIFO, interrupt, and memory-mapped XIP APIs.
 * @details
 * Supports Single/Dual/Quad phases in Indirect, Automatic Status-Polling, and
 * Memory-Mapped XIP modes (GT32U2086 TRM v1.0 Chapter 7). Flash-specific
 * commands (write-enable, erase, program, Quad Enable) belong to the caller.
 * Per TRM §5.4.4, QSPI is not connected to DMA0 or DMA1 on GT32U2086.
 * @note Serialize operations on the peripheral. Polling budgets are not milliseconds.
 * Code and constants must reside outside the QSPI XIP window while configuring,
 * polling, or aborting the controller.
 */

#ifndef __NEON_QSPI_H__
#define __NEON_QSPI_H__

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
/* GT32U2086 memory-mapped QSPI XIP window size (TRM §7.4.5: 256 KB). */
#define NEON_QSPI_XIP_SIZE (256U * 1024U)

/* SCK = QSPI input clock / 2^(divider + 1). */
#define NEON_QSPI_CLK_DIV_2 0U
#define NEON_QSPI_CLK_DIV_4 1U
#define NEON_QSPI_CLK_DIV_8 2U
#define NEON_QSPI_CLK_DIV_16 3U
#define NEON_QSPI_CLK_DIV_32 4U
#define NEON_QSPI_CLK_DIV_64 5U
#define NEON_QSPI_CLK_DIV_128 6U
#define NEON_QSPI_CLK_DIV_256 7U

#define NEON_QSPI_LINES_NONE 0U
#define NEON_QSPI_LINES_1 1U
#define NEON_QSPI_LINES_2 2U
#define NEON_QSPI_LINES_4 3U

/* Bounded start observation for command-only frames, which may not generate TC. */
#ifndef NEON_QSPI_COMMAND_START_TIMEOUT_POLLS
#define NEON_QSPI_COMMAND_START_TIMEOUT_POLLS 100000U
#endif

/* Logical interrupt bitmask matching RISR/MISR bit positions (bits 0..13).
 * The driver automatically translates bit 2+ across the reserved bit-2 gap in IMR. */
typedef uint32_t neon_qspi_interrupt_t;
#define NEON_QSPI_INTERRUPT_STATUS_MATCH (1U << 0)
#define NEON_QSPI_INTERRUPT_TRANSFER_COMPLETE (1U << 1)
#define NEON_QSPI_INTERRUPT_TX_FULL (1U << 2)
#define NEON_QSPI_INTERRUPT_TX_EMPTY (1U << 3)
#define NEON_QSPI_INTERRUPT_RX_FULL (1U << 4)
#define NEON_QSPI_INTERRUPT_RX_EMPTY (1U << 5)
#define NEON_QSPI_INTERRUPT_CMD_FULL (1U << 6)
#define NEON_QSPI_INTERRUPT_CMD_EMPTY (1U << 7)
#define NEON_QSPI_INTERRUPT_TX_PROG_FULL (1U << 8)
#define NEON_QSPI_INTERRUPT_TX_PROG_EMPTY (1U << 9)
#define NEON_QSPI_INTERRUPT_RX_PROG_FULL (1U << 10)
#define NEON_QSPI_INTERRUPT_RX_PROG_EMPTY (1U << 11)
#define NEON_QSPI_INTERRUPT_CMD_PROG_FULL (1U << 12)
#define NEON_QSPI_INTERRUPT_CMD_PROG_EMPTY (1U << 13)
#define NEON_QSPI_INTERRUPT_ALL (0x3FFFU)

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef enum {
    /* GT32U2086 80-QFN Base/Testchip: D3=67, SCK=68, D2=69, D1=70, D0=71, SSN=72. */
    NEON_QSPI_PIN_CONFIG_AUTO = 0,
    NEON_QSPI_PIN_CONFIG_KEEP = 1,
} neon_qspi_pin_config_t;

typedef enum {
    NEON_QSPI_CLOCK_MODE_0 = 0,
    NEON_QSPI_CLOCK_MODE_3 = 3,
} neon_qspi_clock_mode_t;

typedef enum {
    /* Only SS0 (QSSN, pin 72) is bonded on GT32U2086. */
    NEON_QSPI_SLAVE_SELECT_0 = 0,
} neon_qspi_slave_select_t;

typedef enum {
    /* TRM Table 7-6: CFG.DDR encoding (0b10 is reserved). */
    NEON_QSPI_DDR_NONE = 0,
    NEON_QSPI_DDR_DATA_ONLY = 1,
    NEON_QSPI_DDR_ALL = 3,
} neon_qspi_ddr_mode_t;

typedef enum {
    /* External memory wrap length for memory-mapped transfers (CFG.WRAP). */
    NEON_QSPI_WRAP_CONTINUOUS = 0,
    NEON_QSPI_WRAP_8B = 1,
    NEON_QSPI_WRAP_16B = 2,
    NEON_QSPI_WRAP_32B = 3,
    NEON_QSPI_WRAP_64B = 4,
} neon_qspi_wrap_size_t;

typedef enum {
    /* Automatic status-polling comparison mode (CFG.STATUS_MMODE). */
    NEON_QSPI_MATCH_AND = 0,
    NEON_QSPI_MATCH_OR = 1,
} neon_qspi_match_mode_t;

typedef struct {
    neon_field16_t slave_select_to_clock;
    neon_field16_t clock_to_slave_select;
    neon_field16_t between_commands;
    /* Controller clock cycles after the mapped RX FIFO fills; zero disables timeout. */
    neon_field16_t memory_mapped_timeout;
} neon_qspi_timing_t;

typedef struct {
    uint32_t clock_divider;
    neon_qspi_pin_config_t pin_config;
    neon_qspi_clock_mode_t clock_mode;
    neon_qspi_slave_select_t slave_select;
    neon_qspi_timing_t timing;
    /* Delay SDR input sampling by half an SCK period (must be 0 in DDR mode). */
    neon_field8_t sample_shift;
    neon_qspi_ddr_mode_t ddr_mode;
    /* DDR receive sample shift in half SCK cycles (0..3, CFG.DDR_SSHIFT). */
    neon_field8_t ddr_sample_shift;
    neon_qspi_wrap_size_t wrap_size;
    /* Chip-select boundary in memory-mapped mode: 0=disabled, 3..31 = 2^N bytes (CFG.CSBOUND). */
    neon_field8_t cs_boundary;
} neon_qspi_config_t;

typedef struct {
    neon_field8_t instruction;
    uint32_t instruction_lines;
    uint32_t address_lines;
    uint32_t address; /* Indirect address; mapped reads use the AHB access address. */
    uint32_t dummy_cycles; /* 0..31 complete SCK periods. */
    uint32_t data_lines;
    uint32_t data_length; /* Logical byte count; driver writes count - 1 to DLR. */
    neon_field8_t receive_enable;
    /* Sizes are byte counts (1..4). Zero keeps defaults: address=3, alternate=1. */
    uint32_t address_size;
    uint32_t alternate_byte_lines;
    uint32_t alternate_byte_size;
    uint32_t alternate_bytes;
    /* Only for memory-mapped reads; the flash must support continuous read (SIOO). */
    neon_field8_t instruction_once;
} neon_qspi_command_t;

typedef struct {
    /* Bitmask selecting received status bits compared against match (SMR, 16-bit). */
    neon_field16_t mask;
    /* Expected bit values for selected bits (SMPR, 16-bit). */
    neon_field16_t match;
    /* Interval between status reads in controller clock cycles (TREG1.T_POLLING_RATE). */
    neon_field16_t interval;
    neon_qspi_match_mode_t match_mode;
} neon_qspi_auto_polling_config_t;

typedef struct {
    /* TX/RX programmable levels: 0..127; CMD programmable levels: 0..3 (FIFO register). */
    neon_field8_t tx_full_level;
    neon_field8_t tx_empty_level;
    neon_field8_t rx_full_level;
    neon_field8_t rx_empty_level;
    neon_field8_t cmd_full_level;
    neon_field8_t cmd_empty_level;
} neon_qspi_fifo_config_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill mode-0 SDR defaults, divider /2, SS0, continuous wrap, and automatic pin routing.
 * @param[out] config Configuration to initialize.
 */
void neon_qspi_get_default_config(neon_qspi_config_t *config);

/**
 * @brief Configure an idle QSPI controller for indirect transfers.
 * @param[in] instance QSPI_APB.
 * @param[in] init Configuration initialized with defaults or zero initialization.
 * @return NEON_OK, NEON_BUSY, NEON_INVALID_PARAM, or a clock/pin configuration error.
 */
neon_status_t neon_qspi_init(QSPI_TypeDef *instance, const neon_qspi_config_t *init);

/**
 * @brief Reset an idle controller, restore automatic pin routing, and disable CRM clock.
 * @param[in] instance QSPI_APB.
 * @return NEON_OK, NEON_INVALID_PARAM, NEON_BUSY while active/mapped/polling, or reset error.
 */
neon_status_t neon_qspi_deinit(QSPI_TypeDef *instance);

/**
 * @brief Start an indirect command, writing CCR after all other frame registers.
 * @param[in] instance QSPI_APB.
 * @param[in] cmd Frame configuration; data_length must be nonzero for a data phase.
 * @return NEON_OK when started, NEON_BUSY, NEON_INVALID_PARAM, or NEON_TIMEOUT.
 */
neon_status_t neon_qspi_send_command(QSPI_TypeDef *instance, const neon_qspi_command_t *cmd);

/**
 * @brief Start hardware automatic status-polling mode (FMODE=10, TRM §7.4.4).
 * @param[in] instance QSPI_APB.
 * @param[in] cmd Status-read command (receive_enable=1, data_lines!=NONE, data_length 1..2).
 * @param[in] poll_cfg Status mask, expected match, polling interval, and AND/OR match mode.
 * @return NEON_OK when polling starts, NEON_BUSY, or NEON_INVALID_PARAM.
 */
neon_status_t neon_qspi_start_auto_polling(QSPI_TypeDef *instance, const neon_qspi_command_t *cmd,
                                           const neon_qspi_auto_polling_config_t *poll_cfg);

/**
 * @brief Wait for automatic status-polling match (RISR.SMRIS) and return to indirect mode.
 * @param[in] instance QSPI_APB.
 * @param[in] timeout_polls Polling budget; zero performs one check.
 * @return NEON_OK on match, NEON_TIMEOUT (call abort to stop), or NEON_ERROR if not polling.
 */
neon_status_t neon_qspi_wait_auto_polling(QSPI_TypeDef *instance, uint32_t timeout_polls);

/**
 * @brief Queue one packed word for the pending write command.
 */
neon_status_t neon_qspi_write_data(QSPI_TypeDef *instance, uint32_t data);

/**
 * @brief Retrieve one packed word from the pending read command.
 * @param[in] instance QSPI_APB.
 * @param[out] data Word-aligned output buffer; low received byte in bits [7:0].
 * @return NEON_OK, NEON_BUSY for an empty FIFO, or an argument/state error.
 */
neon_status_t neon_qspi_try_read_data(QSPI_TypeDef *instance, uint32_t *data);

/**
 * @brief Queue all remaining words of a pending write command, waiting for FIFO space.
 */
neon_status_t neon_qspi_transmit_words(QSPI_TypeDef *instance, const uint32_t *data, uint32_t timeout_polls);

/**
 * @brief Drain all remaining words of a pending read command, waiting for received data.
 */
neon_status_t neon_qspi_receive_words(QSPI_TypeDef *instance, uint32_t *data, uint32_t timeout_polls);

/**
 * @brief Read the hardware BUSY bit (STT.BUSY).
 */
uint32_t neon_qspi_is_busy(QSPI_TypeDef *instance);

/**
 * @brief Finish a pending indirect command after software has serviced all data words.
 */
neon_status_t neon_qspi_wait_complete(QSPI_TypeDef *instance, uint32_t timeout_polls);

/**
 * @brief Finish a pending command, or wait for an otherwise idle controller.
 */
neon_status_t neon_qspi_wait_ready(QSPI_TypeDef *instance, uint32_t timeout_polls);

/**
 * @brief Configure memory-mapped XIP reads; the first AHB read starts the frame.
 */
neon_status_t neon_qspi_enable_memory_mapped(QSPI_TypeDef *instance, const neon_qspi_command_t *cmd);

/**
 * @brief Abort the current operation (indirect, auto-polling, or mapped), flush FIFOs,
 * and return to indirect mode.
 */
neon_status_t neon_qspi_abort(QSPI_TypeDef *instance, uint32_t timeout_polls);

/**
 * @brief Configure TX, RX, and Command FIFO programmable watermark levels (FIFO register).
 */
neon_status_t neon_qspi_set_fifo_levels(QSPI_TypeDef *instance, const neon_qspi_fifo_config_t *config);

/**
 * @brief Enable selected QSPI interrupts in IMR (handles reserved bit-2 shift automatically).
 */
neon_status_t neon_qspi_enable_interrupts(QSPI_TypeDef *instance, uint32_t interrupts);

/**
 * @brief Disable selected QSPI interrupts in IMR.
 */
neon_status_t neon_qspi_disable_interrupts(QSPI_TypeDef *instance, uint32_t interrupts);

/**
 * @brief Read raw interrupt status (RISR, logical NEON_QSPI_INTERRUPT_* bitmask).
 */
neon_status_t neon_qspi_get_raw_interrupt_status(QSPI_TypeDef *instance, uint32_t *status);

/**
 * @brief Read masked interrupt status (MISR, logical NEON_QSPI_INTERRUPT_* bitmask).
 */
neon_status_t neon_qspi_get_masked_interrupt_status(QSPI_TypeDef *instance, uint32_t *status);

/**
 * @brief Clear latched QSPI interrupts via ICR (STATUS_MATCH and/or TRANSFER_COMPLETE).
 */
neon_status_t neon_qspi_clear_interrupts(QSPI_TypeDef *instance, uint32_t interrupts);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_QSPI_H__ */
