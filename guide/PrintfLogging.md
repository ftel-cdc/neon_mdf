# Console Output (`printf` and `_write`)

NEON-MDF includes a compact, target-independent console backend at `neon-mdf/components/console/neon_console.{h,c}` providing `printf`, `vprintf`, `puts`, `putchar`, and `_write` without newlib's stdio buffering or heap. All SRAM accesses use aligned 32-bit words, making it safe on `NEON_WORD_ONLY_SRAM` targets such as GT32U2086.

Enabling `CONFIG_NEON_MDF_DRIVER_UART=y` automatically compiles both the UART driver and the console backend — there is no separate printf Kconfig flag. Disabling UART excludes both from `neon_mdf_driver`.

## 1. Quick Usage

Include `<stdio.h>` and call `printf()`. On first output, the console lazily initializes `NEON_UART0` at **115200 baud, 8N1** (`NEON_CONSOLE_DEFAULT_BAUD_RATE`) using `SystemCoreClock`:

```c
#include <stdio.h>

int main(void) {
    if (printf("[INFO] counter=%u status=0x%08lX\n", 1U, 0x1234UL) < 0) {
        /* Inspect neon_console_get_status() on error. */
    }
    for (;;) {
    }
}
```

Ensure the board clock setting matches your physical hardware (`NEON_PRINTF_FIXED_CLOCK_HZ` for `Printf_Log`, `CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` for FPGA examples, or `NEON_APP_FIXED_CLOCK_HZ` for templates) so baud division is accurate.

### Using a Custom UART or Baud Rate

Include `console/neon_console.h`, initialize a caller-owned `static` UART handle, and attach it before printing:

```c
#include "console/neon_console.h"

static neon_uart_handle_t app_uart;
/* After neon_uart_init(&app_uart, ...) and neon_uart_set_config(&app_uart, ...): */
neon_console_attach_uart(&app_uart, NEON_CONSOLE_DEFAULT_TIMEOUT_POLLS);
```

- `neon_console_attach_uart()` accepts only a `READY` 8-bit UART handle and a non-zero `timeout_polls` budget. Ownership stays with the caller.
- Call `neon_console_detach_uart()` before reconfiguring or deinitializing the attached handle; subsequent output falls back to lazy default `NEON_UART0` initialization.
- `neon_console_get_uart()` borrows the currently attached handle (or returns `NULL` before init / after detach).
- `neon_console_get_status()` returns the `neon_status_t` recorded by the most recent console operation.

## 2. How It Works

```text
printf / puts / putchar  →  vprintf (word-safe formatter)  →  _write(1|2, buf, len)  →  HAL UART (neon_uart)
```

- Applications link with `-nostdlib`, so `<stdio.h>` declarations resolve directly to `neon_console.c` in `neon_mdf_driver`.
- `stdout` (`fd = 1`) and `stderr` (`fd = 2`) share the same console output.
- Each `\n` (LF) is automatically translated to `\r\n` (CRLF) unless already preceded by `\r`.
- Output is transmitted immediately via UART polling; `fflush()` and `setvbuf()` are neither needed nor provided.
- Direct `_write()` returns bytes consumed, a partial count if UART fails mid-transfer, or `-1` on failure before progress (check `neon_console_get_status()`).

## 3. Supported Format Specifiers

| Category | Supported |
|---|---|
| Characters & strings | `%c`, `%s`, `%%` |
| Signed & unsigned integers | `%d`, `%i`, `%u` |
| Hexadecimal & octal | `%x`, `%X`, `%o` (e.g. `%08lX`, `%#x`) |
| Pointers | `%p` (always prefixed with `0x`, including `NULL`) |
| Length modifiers | `hh`, `h`, `l`, `ll`, `z` |
| Flags | `-`, `+`, space, `#`, `0` |
| Width & precision | Literal or `*` (e.g. `%8.3s`, `%*.*d`), maximum 1024 |

**Not supported:** floating point (`%f`, `%e`, `%g`, `%a`), `%n`, wide characters, positional arguments (`%1$d`), and other stdio functions (`fprintf`, `snprintf`, `scanf`). Unsupported conversions return `-1` and record `NEON_NOT_SUPPORTED` in `neon_console_get_status()`. Do not link newlib stdio on GT32U2086 because newlib's formatter performs byte/halfword SRAM accesses.

## 4. Concurrency, ISR, and Buffer Rules

- **No ISR calls**: Do not call `printf` or `_write` from an ISR or before `SystemInit()` completes. Pass events to task/main context instead.
- **No automatic locking**: Concurrent or reentrant calls are rejected immediately with `NEON_BUSY` (no spin-wait). In FreeRTOS applications, serialize multi-task logging with a mutex or dedicated logging task.
- **Polling budget**: `timeout_polls` applies per transmitted byte, not to the entire formatted string.
- **Word-only SRAM buffers**: On GT32U2086 (`NEON_WORD_ONLY_SRAM`), format strings, `%s` arguments, and buffers passed to `_write()` in SRAM must own the complete aligned 32-bit words covering their bytes and NUL terminator. Flash string literals are read via aligned word loads automatically.

## 5. Viewing Output

See [examples/Printf_Log](../examples/Printf_Log/README.md) for a minimal working project. View logs using the `monitor` (or `serial_monitor`) CMake target, `neon_mdf.py monitor`, the VS Code Serial Monitor, or `pyserial`:

```sh
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 NEON_MDF_MONITOR_BAUD=115200 \
  cmake --build --preset GT32U2086 --target monitor
```

Or with `pyserial` miniterm (`Ctrl+]` to exit):

```sh
python3 -m serial.tools.miniterm /dev/ttyUSB0 115200
```
