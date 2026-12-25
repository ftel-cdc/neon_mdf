# I2C_DMA

Independent GT32U2086 firmware for I2C0 DMA communication with the onboard `M24256-BRMN6TP` (or compatible `AT24C256`) EEPROM.

This is an independent GT32U2086 firmware. Its UART terminal waits at boot; press `r` without Enter
to start the example at the `gt32u2086:>>` prompt.
Console: UART0 (`TX=51/PC0, RX=52/PC1`), 115200 baud, 8N1. 20 MHz main crystal by default (set `GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` for a fixed-clock FPGA bitstream); target SCL: 100 kHz.

Source files are in `Src/`, with the terminal entry in `Src/main.c`. Example headers are in `Inc/`.

## Wiring (`GT32U2086-TEST_0.1`)

| GT32U2086 signal | EEPROM (`M24256-BRMN6TP`) signal |
|---|---|
| `PA5` / package pin 15 (`I2C0_SDA`) | `SDA`, pin 5 (2k pull-up) |
| `PA6` / package pin 16 (`I2C0_SCL`) | `SCL`, pin 6 (2k pull-up) |
| Board GND | `VSS`, pin 4 (`E0..E2 = 0`, `WC = 0`) |
| 3.3 V (`VDDH`) | `VCC`, pin 8 |

On `GT32U2086-TEST_0.1`, the onboard `M24256-BRMN6TP` is wired with 2 kOhm pull-ups on `PA5`/`PA6`,
`E0..E2 = 0` (default 7-bit address **`0x50`**), and `WC = 0` (writes enabled). Set `CONFIG_I2C_DMA_ADDRESS`
for other `0x50..0x57` EEPROMs. I2C0 TX/RX DMA uses **DMA1, peripheral selector `3` (`NEON_I2C0_DMA_PERIPHERAL_ID`)**.

## Build and load

```sh
cd examples/I2C_DMA
cmake --preset GT32U2086
cmake --build --preset GT32U2086
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 NEON_MDF_SERIAL_BAUD=115200 \
  NEON_MDF_UART_BYTE_GAP_MS=2 NEON_MDF_UART_LOG=full \
  cmake --build --preset GT32U2086 --target flash_uart_gt32u2086
```

Load `build/GT32U2086/gt32u2086_i2c_dma_image.bin` when selecting an image manually. This file includes the GT32U2086
128-byte image header; `gt32u2086_i2c_dma.bin` is the raw payload. Open a serial monitor after the loader
releases the port. Use the board's UART-download/normal-boot straps as described in
[GT32U2086 build and boot](../../guide/targets/gt32u2086/Overview.md).

## Run

Press `r` at `gt32u2086:>>` to run one test:

1. Send EEPROM offset `00 00`, then write the 16-byte pattern `00 01 ... 0F` using TX DMA.
2. Wait at least 6 ms for the EEPROM write cycle.
3. Set the EEPROM read pointer to `0000` using a polling transfer.
4. Read 16 bytes using RX DMA, print them and compare against the pattern.

**Each run overwrites EEPROM bytes `0000..000F` without restoring their previous contents.**
The write fits within one AT24C256 64-byte page. No EEPROM access occurs before `r` is pressed.

A successful run ends with:

```text
[DMA TX] 16 bytes sent; EEPROM write delay complete.
[DMA RX] 00 01 02 03 04 05 06 07 08 09 0A 0B 0C 0D 0E 0F
[VERIFY] 16/16 bytes matched [PASS]
gt32u2086:>>
```

DMA1 channel 0 moves TX data and channel 1 moves RX data in SINGLE mode (`NEON_I2C0_DMA_PERIPHERAL_ID = 3`). Each aligned RAM word
holds one I2C byte in bits `[7:0]`; 16 wire bytes require 64 DMA memory bytes. Per TRM §17.4.10, each
transfer calls `neon_i2c_prepare_dma_transfer()` (flushing FIFOs, preloading the two EEPROM address bytes
on TX, and leaving `IDTR`/`IDRR.ENABLE=0`), starts the DMA1 channel with `neon_dma_start_transfer()`,
arms the I2C DMA request via `neon_i2c_enable_dma_request()`, and triggers START via `neon_i2c_trigger_start()`.
I2C events are polled without an interrupt handler.
Success requires DMAC completion, peripheral DMA completion, I2C byte-count completion and STOP.

Timeouts and NACKs print the failed stage and I2C status registers. Check the EEPROM address,
pull-ups, WC/WP, and wiring. If a DMA command or bus cleanup remains incomplete, the example
retains its buffers and requires a GT32U2086 reset before another run; disabling a DMA channel does
not acknowledge cancellation of outstanding bus accesses.

When the run function completes, the application returns to its UART terminal.
Press `r` again to repeat the example. This is a bounded one-shot test with no inner menu.
At this prompt, Enter starts a new line and prints `gt32u2086:>>` again. CR, LF and CRLF are
supported; CRLF produces only one new prompt.
Configure with `cmake --build --preset GT32U2086 --target menuconfig`, then build again; changes to `sdkconfig` are applied automatically.
Set `CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` to `0` for the 20 MHz crystal/CRM clock (or the exact fixed clock frequency for an FPGA bitstream) so I2C timing and the write
delay are accurate. `CONFIG_I2C_DMA_TIMEOUT_POLLS` is a polling budget, not milliseconds.
Enable both `CONFIG_NEON_MDF_DRIVER_I2C` and `CONFIG_NEON_MDF_DRIVER_DMA`.

Building verifies compilation and image packaging. Physical EEPROM behavior, pin routing and DMA
handshakes still require testing on GT32U2086 hardware.
