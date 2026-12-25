# SPI_W5500

SPI0 register and SRAM checks with a W5500 module.

This is an independent GT32U2086 firmware. Its UART terminal waits at boot; press `r` without Enter
to start the example at the `gt32u2086:>>` prompt.
Console: UART0 (`TX=51/PC0, RX=52/PC1`), 115200 baud, 8N1. 20 MHz main crystal by default (set `GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` for a fixed-clock FPGA bitstream).

Source files are in `Src/`, with the terminal entry in `Src/main.c`. Example headers are in `Inc/`.

## Build and load

```sh
cd examples/SPI_W5500
cmake --preset GT32U2086
cmake --build --preset GT32U2086
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 NEON_MDF_SERIAL_BAUD=115200 \
  NEON_MDF_UART_BYTE_GAP_MS=2 NEON_MDF_UART_LOG=full \
  cmake --build --preset GT32U2086 --target flash_uart_gt32u2086
```

Load `build/GT32U2086/gt32u2086_spi_w5500_image.bin` when selecting an image manually. This file includes the GT32U2086
128-byte image header; `gt32u2086_spi_w5500.bin` is the raw payload. Open a serial monitor after the loader
releases the port. Use the board's UART-download/normal-boot straps as described in
[GT32U2086 build and boot](../../guide/targets/gt32u2086/Overview.md).

## Run

Press `r` at the terminal to open the single-key menu. LAN configuration and sockets are not used. Ctrl+C or q stops.

When the run function completes or its stop key is pressed, the application returns to its
UART terminal. Press `r` again to repeat the example. While the run function is active, its own
menu/data keys apply; `r` only starts a run when the application is at `gt32u2086:>>`.
At this prompt, Enter starts a new line and prints `gt32u2086:>>` again. CR, LF and CRLF are
supported; CRLF produces only one new prompt.
Configure with `cmake --build --preset GT32U2086 --target menuconfig`, then build again; changes to `sdkconfig` are applied automatically.
Set `CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` to `0` for the 20 MHz crystal/CRM clock, or to the exact fixed clock frequency for an FPGA bitstream. Timeout values ending in
`_POLLS` are polling budgets, not milliseconds.

## Wiring (`GT32U2086-TEST_0.1`)

| SPI0 signal | GPIO | GT32U2086 package pin | SYSCSR pad |
|---|---|---|---|
| `SCK` | `PC4` | 60 | `right[21]` |
| `MISO` | `PC5` | 61 | `top[0]` |
| `MOSI` | `PC6` | 62 | `top[1]` |
| `CS` (`SSN`) | `PC7` | 63 | `top[2]` |

Connect common GND and power the module according to its board requirements (remove Group B LED
jumper `J19` if `PC4..PC7` LEDs load the bus). `RSTn` needs its pull-up/reset circuit. The driver
configures the SPI0 mux/pads automatically; this example does not control `RSTn` through GPIO.

## Keys

| Key | Operation |
|---|---|
| i | Wait for startup, check VERSION and perform software reset |
| s | Stop auto and attempt software reset through MR, without a VERSION precheck |
| t | Read VERSION, MR, PHYCFGR, RTR, RCR and link state |
| p | Write/read RCR with 55/AA, then restore its previous value |
| r | Read 32 bytes of socket 0 TX SRAM |
| d | Read-only probes: modes 0/3 at 1 MHz and 100 kHz |
| b | Stop auto; B2B sweep in modes 0/3 at exact 1/3/5/10 MHz |
| 0..4 | Mode 0: 100/500/1000/2500/5000 kHz; run ping/pong and enable auto |
| 5..9 | Mode 3 at the same five speeds |
| a | Toggle automatic ping/pong every 3 seconds |
| h / ? | Help |
| q / Ctrl+C | Stop the example |

VERSIONR at 0039 must read 04. A zero MR read alone does not confirm software reset: the reset
command also requires VERSION=04. The driver default B2B pause is 0 SCK periods; the `b` sweep tests
gaps `10..0` SCK periods between bytes, including bytes inside a 32-bit transfer.
The B2B sweep checks VERSION and CRC32 repeatability of SRAM without writing it. Only exact
achievable SCK rates are tested (for example, at core=20 MHz, 3 MHz is skipped). Repeatable SRAM data
is not proof of a known memory pattern. Pin/register debug commands and the experimental
pre-RX 1 ms delay are not part of this example.
