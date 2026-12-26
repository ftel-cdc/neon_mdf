/**
 * @file neon_uart.h
 * @brief Public declarations for UART.
 * @details
 * NEON_UART - HAL UART for GT32U2086 (UART0-UART4, DTI USART controller).
 *
 * Public configuration uses logical values; the backend maps them to device
 * registers, CRM clock/reset, and SYSCSR pin routing. Newly added config fields
 * default to 0 so zero-initialized configs retain 8-N-1, x16 oversampling,
 * LSB-first, no loopback, no FIFO, and no flow control.
 * @note Blocking polling/configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral;
 * timeout_polls values are polling budgets, not milliseconds, where applicable.
 */

#ifndef __NEON_UART_H__
#define __NEON_UART_H__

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
#if defined(UART0)
#define NEON_UART0 UART0
#elif defined(USART1)
#define NEON_UART0 USART1
#endif
#if defined(UART1)
#define NEON_UART1 UART1
#endif
#if defined(UART2)
#define NEON_UART2 UART2
#endif
#if defined(UART3)
#define NEON_UART3 UART3
#endif
#if defined(UART4)
#define NEON_UART4 UART4
#endif

/* 1-based DMA peripheral selector IDs for neon_dma_transfer_t.peripheral_slot
 * (CHn_PERIPHERAL_CONFIG.{RD,WR}_PERIPH_NUM; TRM §5.4.4 & Table 8-8).
 * Same selector ID applies to both TX and RX: UART0-UART2 on DMA0, UART3-UART4 on DMA1. */
#define NEON_UART0_DMA_PERIPHERAL_ID 2U
#define NEON_UART1_DMA_PERIPHERAL_ID 3U
#define NEON_UART2_DMA_PERIPHERAL_ID 4U
#define NEON_UART3_DMA_PERIPHERAL_ID 1U
#define NEON_UART4_DMA_PERIPHERAL_ID 2U

/* Hardware DMA request-line indices (TRM Table 5-4, 0..7).
 * Do NOT pass *_REQ values to neon_dma_transfer_t.peripheral_slot (use *_DMA_PERIPHERAL_ID). */
#define NEON_UART0_DMA_TX_REQ 2U
#define NEON_UART0_DMA_RX_REQ 3U
#define NEON_UART1_DMA_TX_REQ 4U
#define NEON_UART1_DMA_RX_REQ 5U
#define NEON_UART2_DMA_TX_REQ 6U
#define NEON_UART2_DMA_RX_REQ 7U
#define NEON_UART3_DMA_TX_REQ 0U
#define NEON_UART3_DMA_RX_REQ 1U
#define NEON_UART4_DMA_TX_REQ 2U
#define NEON_UART4_DMA_RX_REQ 3U

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
/** @brief Device UART register instance pointer alias. */
typedef UART_TypeDef *neon_uart_t;

typedef enum {
    NEON_UART_WORD_LENGTH_8B = 0,
    NEON_UART_WORD_LENGTH_5B = 1,
    NEON_UART_WORD_LENGTH_6B = 2,
    NEON_UART_WORD_LENGTH_7B = 3,
    NEON_UART_WORD_LENGTH_9B = 4,
} neon_uart_word_length_t;

typedef enum {
    NEON_UART_STOP_BITS_1 = 0,
    NEON_UART_STOP_BITS_2 = 1,
    /* Valid only with NEON_UART_WORD_LENGTH_5B (LCR.STB = 1). */
    NEON_UART_STOP_BITS_1_5 = 2,
} neon_uart_stop_bits_t;

typedef enum {
    NEON_UART_PARITY_NONE = 0,
    NEON_UART_PARITY_ODD = 1,
    NEON_UART_PARITY_EVEN = 2,
    /* Stick parity: constant 1 (MARK) or constant 0 (SPACE). */
    NEON_UART_PARITY_MARK = 3,
    NEON_UART_PARITY_SPACE = 4,
} neon_uart_parity_t;

typedef enum {
    NEON_UART_OVERSAMPLING_16 = 0,
    NEON_UART_OVERSAMPLING_8 = 1,
} neon_uart_over_sampling_t;

typedef enum {
    NEON_UART_BIT_ORDER_LSB = 0,
    NEON_UART_BIT_ORDER_MSB = 1,
} neon_uart_bit_order_t;

typedef enum {
    NEON_UART_FIFO_DISABLE = 0,
    NEON_UART_FIFO_ENABLE = 1,
} neon_uart_fifo_state_t;

typedef enum {
    /* GT32U2086 does not bond RTS/CTS pins; only NONE is supported. */
    NEON_UART_HWCONTROL_NONE = 0,
    NEON_UART_HWCONTROL_RTS = 1,
    NEON_UART_HWCONTROL_AUTO_FLOW = 2,
    NEON_UART_HWCONTROL_RTS_AUTO_FLOW = 3,
} neon_uart_hardware_flow_control_t;

typedef enum {
    /* GT32U2086 configures TX/RX pad/mux automatically; DeInit restores saved bits. */
    NEON_UART_PIN_CONFIG_AUTO = 0,
    /* Preserve pinmux/pad settings configured by board or boot firmware. */
    NEON_UART_PIN_CONFIG_KEEP = 1,
} neon_uart_pin_config_t;

typedef enum {
    NEON_UART_STATE_RESET = 0,
    NEON_UART_STATE_READY = 1,
    NEON_UART_STATE_BUSY_TX = 2,
    NEON_UART_STATE_BUSY_RX = 3,
    NEON_UART_STATE_BUSY_CONFIG = 4,
    NEON_UART_STATE_INITIALIZED = 5,
} neon_uart_state_t;

typedef uint32_t neon_uart_interrupt_t;
#define NEON_UART_INTERRUPT_RX_READY ((1U << 0))
#define NEON_UART_INTERRUPT_TX_FULL ((1U << 1))
#define NEON_UART_INTERRUPT_LINE_ERROR ((1U << 2))
/* Logical policy flags: AUTO clears IER.AUCLR, MANUAL sets it on GT32U2086.
 * TRM §8.4.10 CAUTION: NEON_UART_INTERRUPT_LINE_ERROR (IER.ELSI) requires
 * NEON_UART_INTERRUPT_MANUAL_CLEAR (IER.AUCLR=1); otherwise line-status/break
 * interrupts remain level-asserted until the next start bit. */
#define NEON_UART_INTERRUPT_AUTO_CLEAR ((1U << 4))
#define NEON_UART_INTERRUPT_MANUAL_CLEAR ((1U << 5))
/* Modem status (EDSSI) is excluded because modem signals are unbonded on GT32U2086. */
#define NEON_UART_INTERRUPT_ALL                                                                                        \
    (NEON_UART_INTERRUPT_RX_READY | NEON_UART_INTERRUPT_TX_FULL | NEON_UART_INTERRUPT_LINE_ERROR)

typedef enum {
    NEON_UART_INTERRUPT_ID_NONE = 0,
    NEON_UART_INTERRUPT_ID_TX_FULL = 1,
    NEON_UART_INTERRUPT_ID_RX_READY = 2,
    NEON_UART_INTERRUPT_ID_LINE_ERROR = 3,
    /* GT32U2086 TRM Table 8-7 / IIR: INTID=4 is Break Detected (no RX timeout IRQ). */
    NEON_UART_INTERRUPT_ID_BREAK = 4,
    NEON_UART_INTERRUPT_ID_DMA_TX_DONE = 5,
    NEON_UART_INTERRUPT_ID_DMA_RX_DONE = 6,
    NEON_UART_INTERRUPT_ID_UNKNOWN = 0xFF,
} neon_uart_interrupt_id_t;

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define NEON_UART_ERROR_NONE 0x00000000U
#define NEON_UART_ERROR_OVERRUN 0x00000001U
#define NEON_UART_ERROR_PARITY 0x00000002U
#define NEON_UART_ERROR_FRAME 0x00000004U
#define NEON_UART_ERROR_BREAK 0x00000008U
#define NEON_UART_ERROR_RX_FIFO 0x00000010U
#define NEON_UART_ERROR_CLOCK 0x00000020U

typedef struct {
    uint32_t baud_rate;
    /* 0: query live system clock from CRM. Nonzero: explicit UART input clock in Hz. */
    uint32_t clock_frequency_hz;
    neon_uart_word_length_t word_length;
    neon_uart_stop_bits_t stop_bits;
    neon_uart_parity_t parity;
    neon_uart_over_sampling_t over_sampling;
    neon_uart_fifo_state_t fifo_state;
    neon_uart_hardware_flow_control_t hardware_flow_control;
    neon_uart_pin_config_t pin_config;
    neon_uart_bit_order_t bit_order;
    /* Nonzero enables internal TX-to-RX loopback (MCR.LOOP). */
    neon_field8_t loopback_enable;
} neon_uart_config_t;

typedef struct {
    neon_field8_t rx_address;
    neon_field8_t tx_address;
    /* Nonzero enables hardware RX address matching against rx_address (LCR_EXT.ADDR_MATCH). */
    neon_field8_t address_match_enable;
    /* Nonzero: 9-bit THR mode (LCR_EXT.TRANSMIT_MODE=1). Zero: 8-bit THR with send_9bit_address(). */
    neon_field8_t transmit_9bit_thr;
} neon_uart_address_config_t;

typedef struct {
    neon_field8_t clock_failure;
    neon_field16_t failure_address;
    /* 1 if the failed APB access was a read, 0 if write. */
    neon_field8_t is_read;
    uint32_t raw_value;
} neon_uart_clock_status_t;

typedef enum {
    NEON_UART_DMA_RX = 0,
    NEON_UART_DMA_TX = 1,
} neon_uart_dma_direction_t;

typedef enum {
    NEON_UART_DMA_SINGLE = 0,
    NEON_UART_DMA_BURST = 1,
} neon_uart_dma_mode_t;

typedef enum {
    NEON_UART_DMA_BURST_2 = 0,
    NEON_UART_DMA_BURST_4 = 1,
    NEON_UART_DMA_BURST_8 = 2,
    NEON_UART_DMA_BURST_16 = 3,
} neon_uart_dma_burst_t;

typedef struct {
    neon_uart_dma_mode_t mode;
    neon_uart_dma_burst_t burst_length;
    /* Number of UART characters; 0 disables that DMA direction. */
    neon_field16_t count;
} neon_uart_dma_config_t;

typedef struct neon_uart_handle_s {
    /* Driver-owned runtime fields; use the public APIs to inspect or update. */
    neon_uart_t instance;
    volatile neon_uart_state_t state;
    volatile uint32_t error_code;
    /* Last GT32U2086 CLKS fault snapshot: bit 0 flag, [12:1] address, bit 13 R/W.
     * CLKS is read-to-clear; this snapshot remains until the next receive/init
     * or ClearError. */
    volatile uint32_t clock_status;
    uint32_t private_context; /* Backend-private; do not modify directly. */
} neon_uart_handle_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill the default configuration for UART.
 * @param[out] config Module configuration.
 * @details
 * Defaults to 115200 bps, 8-N-1, x16 oversampling, LSB-first, loopback off,
 * FIFO off, no flow control, and automatic pin configuration.
 */
void neon_uart_get_default_config(neon_uart_config_t *config);

/**
 * @brief Initialize a caller-owned UART runtime handle without configuring hardware.
 * @param[out] huart Handle storage; it need not be preinitialized.
 * @param[in] instance Device instance, for example NEON_UART0.
 * @return NEON_OK, NEON_INVALID_PARAM, or NEON_BUSY if the instance is owned.
 * @details Call neon_uart_set_config() before transfers. The driver owns all
 * handle fields. Initialization and configuration are task-context operations.
 */
neon_status_t neon_uart_init(neon_uart_handle_t *huart, neon_uart_t instance);

/**
 * @brief Apply configuration and acquire exclusive ownership of the peripheral.
 * @param[in,out] huart Initialized handle.
 * @param[in] config Configuration copied by the driver; valid until return.
 * @return NEON_OK, a validation error, NEON_BUSY, or a hardware error.
 * @details On a ready handle this operation deinitializes and reconfigures the
 * peripheral. Serialize configuration/teardown with other users of this handle.
 * A successful configuration owns the instance until neon_uart_deinit().
 * GT32U2086 AUTO configures pin routing; KEEP preserves board-provided routing.
 */
neon_status_t neon_uart_set_config(neon_uart_handle_t *huart, const neon_uart_config_t *config);

/**
 * @brief Read the active driver-owned configuration.
 * @param[in] huart Configured handle.
 * @param[out] config Destination for a configuration snapshot.
 * @return NEON_OK, NEON_INVALID_PARAM, NEON_ERROR if unconfigured, or NEON_BUSY.
 */
neon_status_t neon_uart_get_config(const neon_uart_handle_t *huart, neon_uart_config_t *config);

/**
 * @brief Read the peripheral bound to a handle.
 * @param[in] huart Initialized handle, or NULL.
 * @return Device instance, or NULL for a NULL handle.
 */
neon_uart_t neon_uart_get_instance(const neon_uart_handle_t *huart);

/**
 * @brief Deinitialize UART, reset hardware, release pins, and gate peripheral clock.
 * @param[in,out] huart UART handle and runtime state.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_uart_deinit(neon_uart_handle_t *huart);

/**
 * @brief Update UART baud rate after waiting for transmitter shift register idle (TEMT).
 * @param[in,out] huart UART handle and runtime state.
 * @param[in] baud_rate Requested UART baud rate in bits per second.
 * @return NEON_OK, NEON_TIMEOUT if transmitter remains busy, or an error code.
 */
neon_status_t neon_uart_set_baud_rate(neon_uart_handle_t *huart, uint32_t baud_rate);

/**
 * @brief Control UART break transmission (LCR.BC).
 * @param[in,out] huart Configured UART handle.
 * @param[in] enable Nonzero to hold TX low (break), zero to resume normal operation.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_uart_set_break(neon_uart_handle_t *huart, uint8_t enable);

/**
 * @brief Enable or disable internal TX-to-RX loopback (MCR.LOOP).
 * @param[in,out] huart Configured UART handle.
 * @param[in] enable Nonzero to enable loopback, zero for normal pin operation.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_uart_set_loopback(neon_uart_handle_t *huart, uint8_t enable);

/**
 * @brief Configure 9-bit multi-drop address matching and TX address mode (RAR/TAR/LCR_EXT).
 * @param[in,out] huart Configured UART handle in 9-bit word length mode.
 * @param[in] config Address matching configuration.
 * @return NEON_OK, NEON_NOT_SUPPORTED if not in 9-bit mode, or an error code.
 */
neon_status_t neon_uart_configure_9bit_address(neon_uart_handle_t *huart, const neon_uart_address_config_t *config);

/**
 * @brief Transmit a 9-bit address character via TAR and LCR_EXT.SEND_ADDR.
 * @param[in,out] huart Configured 9-bit UART handle with transmit_9bit_thr == 0.
 * @param[in] address 8-bit target address (transmitted with 9th bit = 1).
 * @param[in] timeout_polls Polling budget while waiting for SEND_ADDR to self-clear.
 * @return NEON_OK, NEON_TIMEOUT, NEON_NOT_SUPPORTED, or an error code.
 */
neon_status_t neon_uart_send_9bit_address(neon_uart_handle_t *huart, uint8_t address, uint32_t timeout_polls);

/**
 * @brief Poll the UART transmitter until the requested bytes have been queued.
 * @param[in,out] huart UART handle and runtime state.
 * @param[in] data Transfer data; GT32U2086 RAM buffers must own their complete aligned 32-bit words.
 * @param[in] size Number of transfer elements.
 * @param[in] timeout_polls Polling iteration budget; this value is not milliseconds.
 * @return NEON_OK on success, or a module error/status code.
 * @details
 * GT32U2086 TX returns after enqueueing all data through THR using LSR[5] THRF=0;
 * it does not wait for the last byte to finish on the wire (LSR[6] TEMT).
 * Drain TEMT before resetting/reconfiguring the UART or changing its pins.
 */
neon_status_t neon_uart_transmit(neon_uart_handle_t *huart, const uint8_t *data, uint16_t size, uint32_t timeout_polls);

/**
 * @brief Poll the UART receiver until the requested bytes have been read.
 * @param[in,out] huart UART handle and runtime state.
 * @param[out] data Transfer data; GT32U2086 RAM buffers must own their complete aligned 32-bit words.
 * @param[in] size Number of transfer elements.
 * @param[in] timeout_polls Polling iteration budget; this value is not milliseconds.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_uart_receive(neon_uart_handle_t *huart, uint8_t *data, uint16_t size, uint32_t timeout_polls);

/**
 * @brief Read one available RX element without waiting (GT32U2086).
 * @param[in,out] huart Configured UART handle.
 * @param[out] data Complete aligned 32-bit word; updated only on NEON_OK.
 * @return NEON_OK, NEON_TIMEOUT if empty, NEON_ERROR on a hardware error,
 * NEON_BUSY during RX/configuration, or NEON_NOT_SUPPORTED on other backends.
 * @details Safe in the UART ISR, including while polling TX owns the handle.
 * Does not change the transfer state or acknowledge IIR. Use a single RX
 * consumer; do not mix ISR reads with polling RX.
 */
neon_status_t neon_uart_try_receive(neon_uart_handle_t *huart, uint32_t *data);

/**
 * @brief Wait for the last queued TX element to leave the wire (LSR.TEMT == 1).
 * @param[in,out] huart Configured UART handle.
 * @param[in] timeout_polls Polling budget, not milliseconds.
 * @return NEON_OK, NEON_TIMEOUT, or a handle error.
 * @details Task-context operation. Call before resetting/reconfiguring UART.
 */
neon_status_t neon_uart_wait_tx_complete(neon_uart_handle_t *huart, uint32_t timeout_polls);

/**
 * @brief Transmit 9-bit UART words (each element uses its low 9 bits).
 * @param[in,out] huart UART handle and runtime state.
 * @param[in] data Transfer data; GT32U2086 RAM buffers must own their complete aligned 32-bit words.
 * @param[in] size Number of transfer elements.
 * @param[in] timeout_polls Polling iteration budget; this value is not milliseconds.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_uart_transmit_words(neon_uart_handle_t *huart, const uint16_t *data, uint16_t size,
                                       uint32_t timeout_polls);

/**
 * @brief Receive 9-bit UART words (each element receives its low 9 bits).
 * @param[in,out] huart UART handle and runtime state.
 * @param[out] data Transfer data; GT32U2086 RAM buffers must own their complete aligned 32-bit words.
 * @param[in] size Number of transfer elements.
 * @param[in] timeout_polls Polling iteration budget; this value is not milliseconds.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_uart_receive_words(neon_uart_handle_t *huart, uint16_t *data, uint16_t size, uint32_t timeout_polls);

/**
 * @brief Enable UART interrupt sources and optionally set clear policy (IER).
 * @param[in,out] huart UART handle and runtime state.
 * @param[in] interrupts Interrupt-source bitmask and optional AUTO_CLEAR/MANUAL_CLEAR policy.
 * @return NEON_OK, NEON_BUSY while reconfiguring, or an error code.
 */
neon_status_t neon_uart_enable_interrupt(neon_uart_handle_t *huart, uint32_t interrupts);

/**
 * @brief Disable UART interrupt sources and optionally update clear policy (IER).
 * @param[in,out] huart UART handle and runtime state.
 * @param[in] interrupts Interrupt-source bitmask and optional AUTO_CLEAR/MANUAL_CLEAR policy.
 * @return NEON_OK, NEON_BUSY while reconfiguring, or an error code.
 */
neon_status_t neon_uart_disable_interrupt(neon_uart_handle_t *huart, uint32_t interrupts);

/**
 * @brief Read and decode UART interrupt identification (IIR).
 * @param[in] huart UART handle and runtime state.
 * @param[out] interrupt_id Receives the decoded interrupt source.
 * @return NEON_OK on success, or a module error/status code.
 * @details Reading IIR acknowledges manual-clear line/break and DMA-done interrupts.
 * Call GetInterruptID once and check NEON_UART_INTERRUPT_ID_NONE rather than
 * calling IsInterruptPending followed by GetInterruptID for the same event.
 */
neon_status_t neon_uart_get_interrupt_id(const neon_uart_handle_t *huart, neon_uart_interrupt_id_t *interrupt_id);

/**
 * @brief Check whether a UART interrupt is pending (reads IIR).
 * @param[in] huart UART handle and runtime state.
 * @param[out] pending Receives 1 if pending, otherwise 0.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_uart_is_interrupt_pending(const neon_uart_handle_t *huart, uint32_t *pending);

/**
 * @brief Clear UART RX FIFO (requires FIFO mode).
 * @param[in,out] huart UART handle and runtime state.
 * @return NEON_OK, NEON_NOT_SUPPORTED in non-FIFO mode, or an error code.
 */
neon_status_t neon_uart_clear_rx_fifo(neon_uart_handle_t *huart);

/**
 * @brief Clear UART TX FIFO (requires FIFO mode).
 * @param[in,out] huart UART handle and runtime state.
 * @return NEON_OK, NEON_NOT_SUPPORTED in non-FIFO mode, or an error code.
 */
neon_status_t neon_uart_clear_tx_fifo(neon_uart_handle_t *huart);

/**
 * @brief Read UART handle state.
 * @param[in] huart UART handle and runtime state.
 * @return Current UART handle state.
 */
neon_uart_state_t neon_uart_get_state(const neon_uart_handle_t *huart);

/**
 * @brief Read latched UART error bitmask.
 * @param[in] huart UART handle and runtime state.
 * @return Module error bitmask.
 */
uint32_t neon_uart_get_error(const neon_uart_handle_t *huart);

/**
 * @brief Snapshot and decode UART clock-failure status (CLKS, read-to-clear).
 * @param[in,out] huart Configured UART handle.
 * @param[out] status Receives clock-failure flag, address, direction, and raw register value.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_uart_get_clock_status(neon_uart_handle_t *huart, neon_uart_clock_status_t *status);

/**
 * @brief Configure single-request UART DMA handshaking (supports concurrent TX and RX).
 * @param[in,out] huart Configured 8-bit UART in FIFO mode.
 * @param[in] direction RX or TX.
 * @param[in] count UART characters; zero disables that direction.
 * @return NEON_OK, NEON_BUSY, NEON_INVALID_PARAM, NEON_NOT_SUPPORTED or NEON_ERROR.
 */
neon_status_t neon_uart_set_dma(neon_uart_handle_t *huart, neon_uart_dma_direction_t direction, uint16_t count);

/**
 * @brief Configure single or burst UART DMA handshaking (supports concurrent TX and RX).
 * @param[in,out] huart Configured 8-bit UART in FIFO mode.
 * @param[in] direction RX or TX.
 * @param[in] config DMA mode, burst length, and character count (count=0 disables).
 * @return NEON_OK, NEON_BUSY, NEON_INVALID_PARAM, NEON_NOT_SUPPORTED or NEON_ERROR.
 */
neon_status_t neon_uart_configure_dma(neon_uart_handle_t *huart, neon_uart_dma_direction_t direction,
                                      const neon_uart_dma_config_t *config);

/**
 * @brief Check whether the UART hardware DMA transfer counter has completed.
 * @param[in] huart Configured UART handle.
 * @param[in] direction RX or TX.
 * @param[out] complete Receives 1 when transfer done flag is set, otherwise 0.
 * @return NEON_OK on success, or an error code.
 */
neon_status_t neon_uart_is_dma_complete(const neon_uart_handle_t *huart, neon_uart_dma_direction_t direction,
                                        uint32_t *complete);

/**
 * @brief Clear software UART error and clock-status snapshots.
 * @param[in,out] huart UART handle and runtime state.
 * @details
 * Clears software error_code/clock_status only. In manual-clear mode, hardware
 * line-error flags are acknowledged by reading IIR through GetInterruptID.
 */
void neon_uart_clear_error(neon_uart_handle_t *huart);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_UART_H__ */
