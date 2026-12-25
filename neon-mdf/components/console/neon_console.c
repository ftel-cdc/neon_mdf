/**
 * @file neon_console.c
 * @brief Portable bare-metal UART console and integer printf backend.
 * @details
 * Uses word-safe memory copies so it works identically on word-only SRAM buses
 * (such as GT32U2086) and standard byte-addressable MCUs without pulling newlib stdio.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/

#include "console/neon_console.h"
#include "neon_arch.h"
#include <limits.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define CONSOLE_FIELD_LIMIT 1024U
#define CONSOLE_FLAG_LEFT 1U
#define CONSOLE_FLAG_PLUS 2U
#define CONSOLE_FLAG_SPACE 4U
#define CONSOLE_FLAG_ALT 8U
#define CONSOLE_FLAG_ZERO 16U

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef enum {
    CONSOLE_LEN_DEFAULT = 0U,
    CONSOLE_LEN_SHORT,
    CONSOLE_LEN_CHAR,
    CONSOLE_LEN_LONG,
    CONSOLE_LEN_LONG_LONG,
    CONSOLE_LEN_SIZE,
} console_length_t;

typedef struct {
    uint32_t flags;
    uint32_t width;
    int precision;
    console_length_t length;
} console_spec_t;

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static neon_uart_handle_t *console_uart;
static neon_uart_handle_t default_uart;
static uint32_t default_uart_dirty;
static uint32_t console_timeout;
static volatile uint32_t console_busy;
static neon_status_t console_status = NEON_ERROR;
static uint32_t previous_char;

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/

static int console_acquire(void);
static void console_release(void);
static int console_ensure_uart(void);
static int console_transmit_byte(uint32_t value);
static int console_write_locked(const char *data, int length);
static int console_emit(uint32_t value, int *count);
static int console_repeat(uint32_t value, uint32_t length, int *count);
static uint32_t console_read_char(const char *text);
static int console_read_field(const char **cursor, uint32_t *value);
static int console_print_text(const char *text, uint32_t length, uint32_t width, uint32_t flags, int *count);
static uint32_t console_divide_small(uint64_t *number, uint32_t base);
static int console_print_number(uint64_t number, uint32_t negative, uint32_t base, uint32_t upper,
                                const console_spec_t *spec, uint32_t pointer, int *count);
static uint32_t console_parse_flags(const char **cursor);
static console_length_t console_parse_length(const char **cursor);
static int console_format_string(const console_spec_t *spec, va_list *args, int *count);
static int console_format_char(const console_spec_t *spec, va_list *args, int *count);
static int console_format_integer(uint32_t conv, const console_spec_t *spec, va_list *args, int *count);
static int console_format(const char *cursor, va_list args);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_console_attach_uart */
neon_status_t neon_console_attach_uart(neon_uart_handle_t *uart, uint32_t timeout_polls) {
    if (uart == NULL || timeout_polls == 0U) {
        return NEON_INVALID_PARAM;
    }
    neon_uart_config_t config;
    neon_status_t config_status = neon_uart_get_config(uart, &config);
    if (config_status != NEON_OK) {
        return config_status;
    }
    if (config.word_length != NEON_UART_WORD_LENGTH_8B) {
        return NEON_NOT_SUPPORTED;
    }
    if (!console_acquire()) {
        return NEON_BUSY;
    }
    neon_status_t result = NEON_OK;
    if (neon_uart_get_state(uart) != NEON_UART_STATE_READY) {
        result = NEON_BUSY;
    } else {
        if (console_uart == &default_uart && uart != &default_uart) {
            result = neon_uart_deinit(&default_uart);
            if (result == NEON_OK) {
                default_uart_dirty = 0U;
            }
        }
        if (result == NEON_OK) {
            console_uart = uart;
            console_timeout = timeout_polls;
            if (uart != &default_uart && neon_uart_get_instance(uart) == NEON_UART0) {
                default_uart_dirty = 1U;
            }
            previous_char = 0U;
        }
    }
    console_status = result;
    console_release();
    return result;
}

/** @copydoc neon_console_detach_uart */
neon_status_t neon_console_detach_uart(void) {
    if (!console_acquire()) {
        return NEON_BUSY;
    }
    neon_status_t result = NEON_OK;
    if (console_uart == &default_uart) {
        result = neon_uart_deinit(&default_uart);
        if (result == NEON_OK) {
            default_uart_dirty = 0U;
        }
    }
    if (result == NEON_OK) {
        console_uart = NULL;
        previous_char = 0U;
    }
    console_status = result;
    console_release();
    return result;
}

/** @copydoc neon_console_get_status */
neon_status_t neon_console_get_status(void) {
    return console_status;
}

/** @copydoc neon_console_get_uart */
neon_uart_handle_t *neon_console_get_uart(void) {
    return console_uart;
}

/** @copydoc _write */
int _write(int file, char *data, int length) {
    if ((file != 1 && file != 2) || length < 0 || (data == NULL && length != 0)) {
        return -1;
    }
    if (length == 0) {
        return 0;
    }
    if (!console_acquire()) {
        return -1;
    }
    int result = console_write_locked(data, length);
    console_release();
    return result;
}

/**
 * @brief Write a formatted console message from a variable-argument list.
 * @param[in] text Format string.
 * @param[in] args Variable arguments.
 * @return Logical character count on success, or -1 on error.
 */
int vprintf(const char *text, va_list args) {
    if (!console_acquire()) {
        return -1;
    }
    int result = -1;
    if (text == NULL) {
        console_status = NEON_INVALID_PARAM;
    } else {
        va_list copy;
        va_copy(copy, args);
        result = console_format(text, copy);
        va_end(copy);
    }
    console_release();
    return result;
}

/**
 * @brief Format and write supported conversions through the console.
 * @param[in] text Format string.
 * @return Logical character count on success, or -1 on error.
 */
int printf(const char *text, ...) {
    va_list args;
    va_start(args, text);
    int result = vprintf(text, args);
    va_end(args);
    return result;
}

/**
 * @brief Write one character through the console.
 * @param[in] character Character to emit.
 * @return Written unsigned character on success, or EOF on error.
 */
int putchar(int character) {
    if (!console_acquire()) {
        return EOF;
    }
    int count = 0;
    int result = EOF;
    if (console_emit((uint32_t)character & 0xFFU, &count)) {
        result = (unsigned char)character;
    }
    console_release();
    return result;
}

/**
 * @brief Write a string and a newline through the console.
 * @param[in] text Null-terminated string.
 * @return Logical character count on success, or -1 on error.
 */
int puts(const char *text) {
    static const char pattern[8] __attribute__((aligned(4))) = "%s\n";
    return printf(pattern, text);
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static int console_acquire(void) {
    uint32_t saved = neon_irq_save();
    if (console_busy != 0U) {
        /* Never clobber console_status while another owner is in flight. */
        neon_irq_restore(saved);
        return 0;
    }
    console_busy = 1U;
    neon_irq_restore(saved);
    console_status = NEON_OK;
    return 1;
}

static void console_release(void) {
    uint32_t saved = neon_irq_save();
    console_busy = 0U;
    neon_irq_restore(saved);
}

static int console_write_locked(const char *data, int length) {
    int written = 0;
    if (console_ensure_uart()) {
        for (; written < length; ++written) {
            uint32_t value = 0U;
            memcpy(&value, data + written, 1U);
            if (value == '\n' && previous_char != '\r') {
                if (!console_transmit_byte('\r')) {
                    break;
                }
                previous_char = '\r';
            }
            if (!console_transmit_byte(value)) {
                break;
            }
            previous_char = value;
        }
    }
    return written != 0 || console_status == NEON_OK ? written : -1;
}

static int console_ensure_uart(void) {
    if (console_uart != NULL) {
        return 1;
    }
    if (default_uart_dirty != 0U && neon_uart_get_state(&default_uart) == NEON_UART_STATE_READY) {
        console_status = neon_uart_deinit(&default_uart);
        if (console_status != NEON_OK) {
            return 0;
        }
    }
    /* Query the live CRM clock (clock_frequency_hz = 0) so lazy init matches
     * any runtime PLL/clock switch. */
    if (neon_uart_get_state(&default_uart) != NEON_UART_STATE_READY) {
        neon_uart_config_t config;
        neon_uart_get_default_config(&config);
        config.baud_rate = NEON_CONSOLE_DEFAULT_BAUD_RATE;
        config.clock_frequency_hz = 0U;
        console_status = neon_uart_init(&default_uart, NEON_UART0);
        if (console_status == NEON_OK) {
            console_status = neon_uart_set_config(&default_uart, &config);
        }
        if (console_status != NEON_OK) {
            return 0;
        }
    }
    console_uart = &default_uart;
    default_uart_dirty = 0U;
    console_timeout = NEON_CONSOLE_DEFAULT_TIMEOUT_POLLS;
    return 1;
}

static int console_transmit_byte(uint32_t value) {
    /* Own a complete aligned word; never place a single char on the stack. */
    uint32_t word = value & 0xFFU;
    console_status = neon_uart_transmit(console_uart, (const uint8_t *)&word, 1U, console_timeout);
    return console_status == NEON_OK;
}

static int console_emit(uint32_t value, int *count) {
    if (*count == INT_MAX) {
        console_status = NEON_ERROR;
        return 0;
    }
    uint32_t word = value & 0xFFU;
    if (console_write_locked((const char *)&word, 1) != 1) {
        return 0;
    }
    ++*count;
    return 1;
}

static int console_repeat(uint32_t value, uint32_t length, int *count) {
    while (length-- != 0U) {
        if (!console_emit(value, count)) {
            return 0;
        }
    }
    return 1;
}

static uint32_t console_read_char(const char *text) {
    uint32_t value = 0U;
    memcpy(&value, text, 1U);
    return value;
}

static int console_read_field(const char **cursor, uint32_t *value) {
    *value = 0U;
    while (console_read_char(*cursor) >= '0' && console_read_char(*cursor) <= '9') {
        *value = *value * 10U + console_read_char((*cursor)++) - '0';
        if (*value > CONSOLE_FIELD_LIMIT) {
            console_status = NEON_INVALID_PARAM;
            return 0;
        }
    }
    return 1;
}

static int console_print_text(const char *text, uint32_t length, uint32_t width, uint32_t flags, int *count) {
    uint32_t padding = width > length ? width - length : 0U;
    if ((flags & CONSOLE_FLAG_LEFT) == 0U && !console_repeat(' ', padding, count)) {
        return 0;
    }
    for (uint32_t i = 0U; i < length; ++i) {
        if (!console_emit(console_read_char(text + i), count)) {
            return 0;
        }
    }
    return (flags & CONSOLE_FLAG_LEFT) == 0U || console_repeat(' ', padding, count);
}

/* Avoid libgcc's 64-bit divide whose CLZ lookup table can read bytes from Flash.
 * A word-only restoring division suffices for bases 8, 10, and 16. */
static uint32_t console_divide_small(uint64_t *number, uint32_t base) {
    uint32_t high = (uint32_t)(*number >> 32U);
    uint32_t low = (uint32_t)*number;
    uint32_t quotient_high = 0U;
    uint32_t quotient_low = 0U;
    uint32_t remainder = 0U;
    for (uint32_t bit = 0U; bit < 64U; ++bit) {
        remainder = (remainder << 1U) | (high >> 31U);
        high = (high << 1U) | (low >> 31U);
        low <<= 1U;
        quotient_high = (quotient_high << 1U) | (quotient_low >> 31U);
        quotient_low <<= 1U;
        if (remainder >= base) {
            remainder -= base;
            quotient_low |= 1U;
        }
    }
    *number = ((uint64_t)quotient_high << 32U) | quotient_low;
    return remainder;
}

static int console_print_number(uint64_t number, uint32_t negative, uint32_t base, uint32_t upper,
                                const console_spec_t *spec, uint32_t pointer, int *count) {
    /* Max 64-bit octal is 22 digits; 24 words keeps stack usage tight on Cortex-M0. */
    uint32_t digits[24];
    uint32_t length = 0U;
    uint32_t nonzero = number != 0U;
    uint32_t flags = spec->flags;
    if (number != 0U || spec->precision != 0) {
        do {
            uint32_t digit = console_divide_small(&number, base);
            digits[length++] = digit < 10U ? '0' + digit : (upper != 0U ? 'A' : 'a') + digit - 10U;
        } while (number != 0U);
    }

    uint32_t sign = 0U;
    if (negative != 0U) {
        sign = '-';
    } else if ((flags & CONSOLE_FLAG_PLUS) != 0U) {
        sign = '+';
    } else if ((flags & CONSOLE_FLAG_SPACE) != 0U) {
        sign = ' ';
    }

    uint32_t prefix = pointer != 0U || (base == 16U && nonzero != 0U && (flags & CONSOLE_FLAG_ALT) != 0U);
    uint32_t zeros = spec->precision > (int)length ? (uint32_t)spec->precision - length : 0U;
    if (base == 8U && (flags & CONSOLE_FLAG_ALT) != 0U && zeros == 0U &&
        (length == 0U || digits[length - 1U] != '0')) {
        zeros = 1U;
    }
    uint32_t total = length + zeros + (sign != 0U) + 2U * prefix;
    uint32_t padding = spec->width > total ? spec->width - total : 0U;
    uint32_t zero_pad = (flags & CONSOLE_FLAG_ZERO) != 0U && (flags & CONSOLE_FLAG_LEFT) == 0U && spec->precision < 0;

    if ((flags & CONSOLE_FLAG_LEFT) == 0U && zero_pad == 0U && !console_repeat(' ', padding, count)) {
        return 0;
    }
    if (sign != 0U && !console_emit(sign, count)) {
        return 0;
    }
    if (prefix != 0U && (!console_emit('0', count) || !console_emit(upper != 0U ? 'X' : 'x', count))) {
        return 0;
    }
    if (!console_repeat('0', zeros + (zero_pad != 0U ? padding : 0U), count)) {
        return 0;
    }
    while (length != 0U) {
        if (!console_emit(digits[--length], count)) {
            return 0;
        }
    }
    return (flags & CONSOLE_FLAG_LEFT) == 0U || console_repeat(' ', padding, count);
}

static uint32_t console_parse_flags(const char **cursor) {
    uint32_t flags = 0U;
    for (;;) {
        uint32_t ch = console_read_char(*cursor);
        uint32_t flag = 0U;
        if (ch == '-') {
            flag = CONSOLE_FLAG_LEFT;
        } else if (ch == '+') {
            flag = CONSOLE_FLAG_PLUS;
        } else if (ch == ' ') {
            flag = CONSOLE_FLAG_SPACE;
        } else if (ch == '#') {
            flag = CONSOLE_FLAG_ALT;
        } else if (ch == '0') {
            flag = CONSOLE_FLAG_ZERO;
        } else {
            break;
        }
        flags |= flag;
        ++(*cursor);
    }
    return flags;
}

static console_length_t console_parse_length(const char **cursor) {
    uint32_t ch = console_read_char(*cursor);
    if (ch == 'h') {
        ++(*cursor);
        if (console_read_char(*cursor) == 'h') {
            ++(*cursor);
            return CONSOLE_LEN_CHAR;
        }
        return CONSOLE_LEN_SHORT;
    }
    if (ch == 'l') {
        ++(*cursor);
        if (console_read_char(*cursor) == 'l') {
            ++(*cursor);
            return CONSOLE_LEN_LONG_LONG;
        }
        return CONSOLE_LEN_LONG;
    }
    if (ch == 'z') {
        ++(*cursor);
        return CONSOLE_LEN_SIZE;
    }
    return CONSOLE_LEN_DEFAULT;
}

static int console_format_string(const console_spec_t *spec, va_list *args, int *count) {
    static const char null_text[8] __attribute__((aligned(4))) = "(null)";
    const char *text = va_arg(*args, const char *);
    if (text == NULL) {
        text = null_text;
    }
    uint32_t size = 0U;
    while ((spec->precision < 0 || size < (uint32_t)spec->precision) && console_read_char(text + size) != 0U) {
        if (size == INT_MAX) {
            console_status = NEON_ERROR;
            return 0;
        }
        ++size;
    }
    return console_print_text(text, size, spec->width, spec->flags, count);
}

static int console_format_char(const console_spec_t *spec, va_list *args, int *count) {
    uint32_t value = (uint32_t)va_arg(*args, int) & 0xFFU;
    uint32_t padding = spec->width > 1U ? spec->width - 1U : 0U;
    if ((spec->flags & CONSOLE_FLAG_LEFT) == 0U && !console_repeat(' ', padding, count)) {
        return 0;
    }
    if (!console_emit(value, count)) {
        return 0;
    }
    return (spec->flags & CONSOLE_FLAG_LEFT) == 0U || console_repeat(' ', padding, count);
}

static int console_format_integer(uint32_t conv, const console_spec_t *spec, va_list *args, int *count) {
    console_spec_t local_spec = *spec;
    uint64_t number = 0U;
    uint32_t negative = 0U;
    uint32_t base = 10U;
    if (conv == 'o') {
        base = 8U;
    } else if (conv == 'x' || conv == 'X' || conv == 'p') {
        base = 16U;
    }

    if (conv == 'd' || conv == 'i') {
        int64_t value;
        if (local_spec.length == CONSOLE_LEN_LONG_LONG) {
            value = va_arg(*args, long long);
        } else if (local_spec.length == CONSOLE_LEN_LONG) {
            value = va_arg(*args, long);
        } else if (local_spec.length == CONSOLE_LEN_SIZE) {
            value = va_arg(*args, ptrdiff_t);
        } else {
            int promoted = va_arg(*args, int);
            if (local_spec.length == CONSOLE_LEN_CHAR) {
                value = (int8_t)promoted;
            } else if (local_spec.length == CONSOLE_LEN_SHORT) {
                value = (int16_t)promoted;
            } else {
                value = promoted;
            }
        }
        negative = value < 0;
        number = negative != 0U ? 0ULL - (uint64_t)value : (uint64_t)value;
    } else {
        local_spec.flags &= ~(CONSOLE_FLAG_PLUS | CONSOLE_FLAG_SPACE);
        if (conv == 'p') {
            number = (uintptr_t)va_arg(*args, void *);
        } else if (local_spec.length == CONSOLE_LEN_LONG_LONG) {
            number = va_arg(*args, unsigned long long);
        } else if (local_spec.length == CONSOLE_LEN_LONG) {
            number = va_arg(*args, unsigned long);
        } else if (local_spec.length == CONSOLE_LEN_SIZE) {
            number = va_arg(*args, size_t);
        } else {
            number = va_arg(*args, unsigned int);
            if (local_spec.length == CONSOLE_LEN_SHORT) {
                number &= 0xFFFFU;
            } else if (local_spec.length == CONSOLE_LEN_CHAR) {
                number &= 0xFFU;
            }
        }
    }

    return console_print_number(number, negative, base, conv == 'X', &local_spec, conv == 'p', count);
}

static int console_format(const char *cursor, va_list args) {
    int count = 0;
    while (console_read_char(cursor) != 0U) {
        uint32_t ch = console_read_char(cursor++);
        if (ch != '%') {
            if (!console_emit(ch, &count)) {
                return -1;
            }
            continue;
        }
        if (console_read_char(cursor) == '%') {
            ++cursor;
            if (!console_emit('%', &count)) {
                return -1;
            }
            continue;
        }

        console_spec_t spec = {0U, 0U, -1, CONSOLE_LEN_DEFAULT};
        spec.flags = console_parse_flags(&cursor);

        if (console_read_char(cursor) == '*') {
            int value = va_arg(args, int);
            ++cursor;
            if (value < 0) {
                spec.flags |= CONSOLE_FLAG_LEFT;
                spec.width = 0U - (uint32_t)value;
            } else {
                spec.width = (uint32_t)value;
            }
        } else if (!console_read_field(&cursor, &spec.width)) {
            return -1;
        }

        if (console_read_char(cursor) == '.') {
            ++cursor;
            if (console_read_char(cursor) == '*') {
                spec.precision = va_arg(args, int);
                ++cursor;
                if (spec.precision < 0) {
                    spec.precision = -1;
                }
            } else {
                uint32_t field = 0U;
                if (!console_read_field(&cursor, &field)) {
                    return -1;
                }
                spec.precision = (int)field;
            }
        }

        if (spec.width > CONSOLE_FIELD_LIMIT || spec.precision > (int)CONSOLE_FIELD_LIMIT) {
            console_status = NEON_INVALID_PARAM;
            return -1;
        }

        spec.length = console_parse_length(&cursor);
        ch = console_read_char(cursor);
        if (ch == 0U) {
            console_status = NEON_NOT_SUPPORTED;
            return -1;
        }
        ++cursor;

        if (ch == 's' && spec.length == CONSOLE_LEN_DEFAULT) {
            if (!console_format_string(&spec, &args, &count)) {
                return -1;
            }
        } else if (ch == 'c' && spec.length == CONSOLE_LEN_DEFAULT) {
            if (!console_format_char(&spec, &args, &count)) {
                return -1;
            }
        } else if (ch == 'd' || ch == 'i' || ch == 'u' || ch == 'o' || ch == 'x' || ch == 'X' ||
                   (ch == 'p' && spec.length == CONSOLE_LEN_DEFAULT)) {
            if (!console_format_integer(ch, &spec, &args, &count)) {
                return -1;
            }
        } else {
            console_status = NEON_NOT_SUPPORTED;
            return -1;
        }
    }
    return count;
}
