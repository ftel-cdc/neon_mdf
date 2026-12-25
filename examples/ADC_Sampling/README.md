# ADC_Sampling

ADC batch sampling and range checks.

This is an independent GT32U2086 firmware. Its UART terminal waits at boot; press `r` without Enter
to start the example at the `gt32u2086:>>` prompt.
Console: UART0 (`TX=51/PC0, RX=52/PC1`), 115200 baud, 8N1. 20 MHz main crystal by default (set `GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` for a fixed-clock FPGA bitstream).

Source files are in `Src/`, with the terminal entry in `Src/main.c`. Example headers are in `Inc/`.

## Build and load

```sh
cd examples/ADC_Sampling
cmake --preset GT32U2086
cmake --build --preset GT32U2086
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 NEON_MDF_SERIAL_BAUD=115200 \
  NEON_MDF_UART_BYTE_GAP_MS=2 NEON_MDF_UART_LOG=full \
  cmake --build --preset GT32U2086 --target flash_uart_gt32u2086
```

Load `build/GT32U2086/gt32u2086_adc_sampling_image.bin` when selecting an image manually. This file includes the GT32U2086
128-byte image header; `gt32u2086_adc_sampling.bin` is the raw payload. Open a serial monitor after the loader
releases the port. Use the board's UART-download/normal-boot straps as described in
[GT32U2086 build and boot](../../guide/targets/gt32u2086/Overview.md).

## Run

Press `r` to read batches of 1, 4 and 16 samples from `ADC_IN0` (channel 0, onboard potentiometer
`VR2` on pin 45 via jumper `J16` on `GT32U2086-TEST_0.1`), plus a hardware-averaged `ADC->DATA`
readout via `neon_adc_read_single()`. Each batch reports its values, minimum, maximum and average,
checks the 12-bit range (`0..4095`), then deinitializes the ADC. Successful completion prints
`[ADC][PASS] all sample batches completed.`
GT32U2086 bonds two analog channels (`NEON_ADC_CHANNEL_0` = pin 45, `NEON_ADC_CHANNEL_1` = pin 46);
`neon_adc_get_default_config()` computes clock-scaled timing automatically from `SystemCoreClock`.
The CPU extracts sample slots from aligned `uint32_t` storage; do not dereference a `uint16_t *` in application code.

When the run function completes or its stop key is pressed, the application returns to its
UART terminal. Press `r` again to repeat the example. While the run function is active, its own
menu/data keys apply; `r` only starts a run when the application is at `gt32u2086:>>`.
At this prompt, Enter starts a new line and prints `gt32u2086:>>` again. CR, LF and CRLF are
supported; CRLF produces only one new prompt.
Configure with `cmake --build --preset GT32U2086 --target menuconfig`, then build again; changes to `sdkconfig` are applied automatically.
Set `CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` to `0` for the 20 MHz crystal/CRM clock, or to the exact fixed clock frequency for an FPGA bitstream. Timeout values ending in
`_POLLS` are polling budgets, not milliseconds.
