# Testing and Debugging

The primary debug workflow on GT32U2086 is **build → inspect image/map → flash over UART → observe UART logs and logic-analyzer/oscilloscope measurements**.

`neon-mdf/cmake/openocd/GT32U2086_openocd.cfg` provides a documented JTAG attach starting configuration, which still requires board-specific adapter and reset verification before use on hardware.

## 1. Offline Image and Map Validation

Inspect the packaged BootROM image before touching hardware:

```sh
cd examples/Printf_Log
cmake --preset GT32U2086
cmake --build --preset GT32U2086
python3 ../../neon-mdf/tools/gt32u2086_image.py info build/GT32U2086/printf_log_image.bin
python3 ../../neon-mdf/tools/gt32u2086_flash.py --image build/GT32U2086/printf_log_image.bin --check-only
```

Verify:

- Normal image base `0x00020000`, 128-byte header, and application vector base `0x00020080` (or `0x30000000` / `0x30000080` for `xip`).
- Valid header/payload CRCs and initial stack pointer (`0x01020000`).
- Linker map (`build/GT32U2086/<app>.map`) places `.data`/`.bss` in `0x01001000`–`0x0101FFFF`, leaving the 4 KB SRAM IRQ relay untouched.

See [Boot and Flashing](targets/gt32u2086/BootAndFlashing.md) for image details.

## 2. UART Logs and Runtime Diagnostics

- Open the serial monitor at the application baud rate (115200, 8N1 by default) via `cmake --build --preset GT32U2086 --target monitor` (or `serial_monitor`), or pass `--monitor` directly to `gt32u2086_flash.py` so early boot output is not lost.
- If no output appears:
  1. Check `CONFIG_NEON_MDF_DRIVER_UART=y` in `sdkconfig` and verify your board clock setting (`CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ`, `NEON_PRINTF_FIXED_CLOCK_HZ`, or `NEON_APP_FIXED_CLOCK_HZ`).
  2. Verify TX/RX crossover, GND, logic voltage, and monitor baud.
  3. Interactive peripheral examples wait at the `gt32u2086:>> ` prompt in `Src/main.c` until you press `r`.
- If polling works but interrupts never fire in a bare-metal app, verify that your code calls `__enable_irq()` after configuring peripherals and NVIC (BootROM v5 enters `Reset_Handler` with `PRIMASK = 1`). See [GT32U2086 Overview](targets/gt32u2086/Overview.md#1-memory-map-and-profiles).
- Use an oscilloscope or logic analyzer to verify UART bit timing, SPI/I2C/QSPI waveforms, and TIM/PWM periods on the physical board.

## 3. Preparing JTAG / OpenOCD Attach

When bringing up a board-specific JTAG probe (`PA0..PA4` pins 6, 11–14; **maximum JTAG clock 16 MHz**):

1. Prepare an OpenOCD script verified for your adapter, transport, target reset, and Flash algorithm.
2. Remember that GT32U2086 BootROM requires the 128-byte image header at `0x00020000` ahead of the ELF vectors at `0x00020080`; any JTAG flasher must preserve the complete `_image.bin` layout rather than writing only the raw ELF payload.
3. Attach GDB or launch Cortex-Debug via VS Code (see [VS Code Debug](VSCode.md#4-debug-cortex-debug-attach)). The generated `<build>/generated/GT32U2086/GT32U2086.svd` provides peripheral register views in Cortex-Debug.
