/**
 * @file neon_console.h
 * @brief Public declarations for the portable UART console backend.
 */

#ifndef __NEON_CONSOLE_H__
#define __NEON_CONSOLE_H__

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "uart/neon_uart.h"

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define NEON_CONSOLE_DEFAULT_BAUD_RATE 115200U
#define NEON_CONSOLE_DEFAULT_TIMEOUT_POLLS 1000000U

#ifdef __cplusplus
extern "C" {
#endif

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Attach an initialized, caller-owned UART to the console.
 * @param[in,out] uart Initialized UART handle; ownership remains with the caller.
 * @param[in] timeout_polls Polling iteration budget per byte; this value is not milliseconds.
 * @return NEON_OK on success, or a module error/status code.
 * @details
 * CONFIG_NEON_MDF_CONSOLE (enabled by default when CONFIG_NEON_MDF_DRIVER_UART is set)
 * compiles printf/vprintf/puts/putchar and _write without newlib stdio heap or buffering.
 * The first output lazily initializes NEON_UART0 at NEON_CONSOLE_DEFAULT_BAUD_RATE,
 * 8N1, querying the live CRM system clock (clock_frequency_hz = 0).
 * Concurrent/reentrant attach/detach calls return NEON_BUSY; concurrent/reentrant
 * output calls return -1 (or EOF for putchar) without clobbering neon_console_get_status().
 * Do not use printf in an ISR or reconfigure/deinit the UART while attached.
 */
neon_status_t neon_console_attach_uart(neon_uart_handle_t *uart, uint32_t timeout_polls);

/**
 * @brief Detach the console UART and restore lazy default-UART initialization.
 * @return NEON_OK on success, NEON_BUSY if console output is in flight, or a UART deinit error.
 * @details If the console is currently using its lazily initialized internal UART0 handle,
 * detaching deinitializes that handle so the application can claim NEON_UART0.
 */
neon_status_t neon_console_detach_uart(void);

/**
 * @brief Return the status recorded by the most recent non-reentrant console operation.
 * @return NEON_OK on success, or a module error/status code.
 * @details Rejected reentrant calls leave the in-flight owner's status intact.
 */
neon_status_t neon_console_get_status(void);

/**
 * @brief Borrow the currently attached console UART without transferring ownership.
 * @return Attached handle, or NULL before initialization or after detach.
 */
neon_uart_handle_t *neon_console_get_uart(void);

/**
 * @brief Write stdout or stderr bytes through the console UART.
 * @param[in] file Standard output (1) or standard error (2) descriptor.
 * @param[in] data Byte buffer to transmit.
 * @param[in] length Number of bytes to transmit.
 * @return Bytes consumed, a partial count on failure after progress, or -1 before progress.
 */
int _write(int file, char *data, int length);

/* Supported format specifiers: %% %c %s %d %i %u %o %x %X %p, flags -+ #0,
 * width/precision (literal or *), integer lengths hh/h/l/ll/z. Width/precision <= 1024.
 * Unsupported conversions (including float and %n) return -1; neon_console_get_status()
 * reports failure details. LF translates to CRLF unless already preceded by CR.
 */

#ifdef __cplusplus
}
#endif
#endif /* __NEON_CONSOLE_H__ */
