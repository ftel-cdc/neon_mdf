# Clock_PLL_60MHz

System clock switching between 20 MHz HSI crystal bypass and 60 MHz PLL with Flash wait-state coordination, UART0 baud re-synchronization, and `TIM0` verification.

This is an independent GT32U2086 firmware. Its UART terminal waits at boot; press `r` without Enter
to start the example at the `gt32u2086:>>` prompt.
Console: UART0 (`TX=51/PC0, RX=52/PC1`), 115200 baud, 8N1. 20 MHz main crystal by default (set `GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` for a fixed-clock FPGA bitstream).

Source files are in `Src/`, with the terminal entry in `Src/main.c`. Example headers are in `Inc/`.

## Build and load

```sh
cd examples/Clock_PLL_60MHz
cmake --preset GT32U2086
cmake --build --preset GT32U2086
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 NEON_MDF_SERIAL_BAUD=115200 \
  cmake --build --preset GT32U2086 --target flash
```

Load `build/GT32U2086/gt32u2086_clock_pll_60mhz_image.bin` when selecting an image manually. This file includes the GT32U2086
128-byte image header; `gt32u2086_clock_pll_60mhz.bin` is the raw payload. Open a serial monitor after the loader
releases the port. Use the board's UART-download/normal-boot straps as described in
[GT32U2086 build and boot](../../guide/targets/gt32u2086/Overview.md).

## Run

At `gt32u2086:>>`, press `r`:

1. On real silicon (`CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ=0`), the example verifies `TIM0` at the 20 MHz baseline, drains UART0 TX (`neon_uart_wait_tx_complete`), calls `neon_crm_configure_system_clock_hz(60000000U)` (which automatically coordinates SRAM-resident Flash timing `SET1`), updates `SystemCoreClockUpdate()`, re-syncs UART0 to 115200 baud via `neon_uart_set_baud_rate()`, and re-verifies `TIM0` at 60 MHz (notice ~3x CPU poll loops over the same 100 ms timer window!).
2. If `CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` is non-zero (fixed-clock FPGA bitstream), silicon PLL switching is skipped cleanly and only the `TIM0` verification runs.

Interactive menu keys on silicon:

| Key | Operation |
|---|---|
| `6` | Switch to 60 MHz PLL, re-sync UART0, and verify `TIM0` |
| `2` | Switch back to 20 MHz HSI bypass, re-sync UART0, and verify `TIM0` |
| `t` | Run `TIM0` CH0 verification at the active clock |
| `i` | Print CRM/PLL registers and `SystemCoreClock` |
| `h` / `?` | Show menu |
| `q` / Ctrl+C | Restore 20 MHz HSI and return to `gt32u2086:>>` |

When the run function completes or its stop key is pressed, the application returns to its
UART terminal. Press `r` again to repeat the example. While the run function is active, its own
menu/data keys apply; `r` only starts a run when the application is at `gt32u2086:>>`.
At this prompt, Enter starts a new line and prints `gt32u2086:>>` again. CR, LF and CRLF are
supported; CRLF produces only one new prompt.
Configure with `cmake --build --preset GT32U2086 --target menuconfig`, then build again; changes to `sdkconfig` are applied automatically.
Set `CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` to `0` for the 20 MHz crystal/CRM clock, or to the exact fixed clock frequency for an FPGA bitstream.
