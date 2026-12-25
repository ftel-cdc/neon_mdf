# Watchdog_Reset

Hardware watchdog timer (`WDT`) feed, interrupt-then-reset, diagnostics, and reset-trigger example.

This is an independent GT32U2086 firmware. Its UART terminal waits at boot; press `r` without Enter
to start the example at the `gt32u2086:>>` prompt.
Console: UART0 (`TX=51/PC0, RX=52/PC1`), 115200 baud, 8N1. 20 MHz main crystal by default (set `GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` for a fixed-clock FPGA bitstream).

Source files are in `Src/`, with the terminal entry in `Src/main.c`. Example headers are in `Inc/`.

## Build and load

```sh
cd examples/Watchdog_Reset
cmake --preset GT32U2086
cmake --build --preset GT32U2086
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 NEON_MDF_SERIAL_BAUD=115200 \
  cmake --build --preset GT32U2086 --target flash
```

Load `build/GT32U2086/gt32u2086_watchdog_reset_image.bin` when selecting an image manually. This file includes the GT32U2086
128-byte image header; `gt32u2086_watchdog_reset.bin` is the raw payload. Open a serial monitor after the loader
releases the port. Use the board's UART-download/normal-boot straps as described in
[GT32U2086 build and boot](../../guide/targets/gt32u2086/Overview.md).

## Run

At `gt32u2086:>>`, press `r` to open the Watchdog menu:

| Key | Operation |
|---|---|
| `1` | Initialize WDT (`pause_on_debug=1`), refresh 5 times, print `CCVR` and `CLKS`, and deinitialize |
| `2` | Enable interrupt-then-reset mode (`WDT_IRQn`, IRQ 6), handle 2 interrupts in `WDT_IRQHandler`, and deinitialize |
| `3` | Confirm with `y` to arm WDT in direct-reset mode and trigger a hardware reset (`NEON_CRM_RESET_SOURCE_WATCHDOG` is reported after reboot) |
| `s` | Print latched CRM reset-source flags (`neon_crm_get_reset_source()`) |
| `h` / `?` | Print the menu |
| `q` / Ctrl+C | Return to `gt32u2086:>>` |

When the run function completes or its stop key is pressed, the application returns to its
UART terminal. Press `r` again to repeat the example. While the run function is active, its own
menu/data keys apply; `r` only starts a run when the application is at `gt32u2086:>>`.
At this prompt, Enter starts a new line and prints `gt32u2086:>>` again. CR, LF and CRLF are
supported; CRLF produces only one new prompt.
Configure with `cmake --build --preset GT32U2086 --target menuconfig`, then build again; changes to `sdkconfig` are applied automatically.
Set `CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` to `0` for the 20 MHz crystal/CRM clock, or to the exact fixed clock frequency for an FPGA bitstream. Timeout values ending in
`_POLL_BUDGET` are polling budgets, not milliseconds.
