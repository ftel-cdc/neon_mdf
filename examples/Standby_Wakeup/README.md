# Standby_Wakeup

Standby low-power mode entry (`neon_syscsr_enter_standby()`) with selectable wake-up sources: `TIM0` (IRQ 1), `RTC` alarm (IRQ 2), or `GPIOA` (`EXTI0_Wakeup_IRQn`, IRQ 4 on JTAG-safe `PA7`).

This is an independent GT32U2086 firmware. Its UART terminal waits at boot; press `r` without Enter
to start the example at the `gt32u2086:>>` prompt.
Console: UART0 (`TX=51/PC0, RX=52/PC1`), 115200 baud, 8N1. 20 MHz main crystal by default (set `GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` for a fixed-clock FPGA bitstream).

Source files are in `Src/`, with the terminal entry in `Src/main.c`. Example headers are in `Inc/`.

## Build and load

```sh
cd examples/Standby_Wakeup
cmake --preset GT32U2086
cmake --build --preset GT32U2086
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 NEON_MDF_SERIAL_BAUD=115200 \
  cmake --build --preset GT32U2086 --target flash
```

Load `build/GT32U2086/gt32u2086_standby_wakeup_image.bin` when selecting an image manually. This file includes the GT32U2086
128-byte image header; `gt32u2086_standby_wakeup.bin` is the raw payload. Open a serial monitor after the loader
releases the port. Use the board's UART-download/normal-boot straps as described in
[GT32U2086 build and boot](../../guide/targets/gt32u2086/Overview.md).

## Run

At `gt32u2086:>>`, press `r` to open the Standby Wake-Up menu:

| Key | Operation |
|---|---|
| `1` | Arm `TIM0` CH0 via `neon_tim_enable_standby_wakeup()` (`TIM0_IRQn`, IRQ 1), flush UART0, and enter Standby (`~2 s` default wake-up) |
| `2` | Arm `RTC` Alarm 0 (`RTC_IRQn`, IRQ 2, 32.768 kHz `X2` crystal), flush UART0, and enter Standby (`~3 s` default wake-up) |
| `3` | Arm `PA7` (pin 17, JTAG-safe) via `neon_gpio_enable_standby_wakeup()` (`EXTI0_Wakeup_IRQn`, IRQ 4), flush UART0, and enter Standby until an external rising edge on `PA7` |
| `s` | Print SYSCSR boot mode and `CPU_CTRL` sleep/WIC status |
| `h` / `?` | Show menu |
| `q` / Ctrl+C | Return to `gt32u2086:>>` |

`PA7` (pin 17) is chosen for `GPIOA` wake-up so JTAG (`PA0..PA4`) and I2C0 EEPROM (`PA5`/`PA6`) remain undisturbed. On `GT32U2086-TEST_0.1`, remove Group B LED jumper `J19` if using an external trigger on `PA7` (selector 21 has no internal pull resistor; apply a clean external rising edge).

When the run function completes or its stop key is pressed, the application returns to its
UART terminal. Press `r` again to repeat the example. While the run function is active, its own
menu/data keys apply; `r` only starts a run when the application is at `gt32u2086:>>`.
At this prompt, Enter starts a new line and prints `gt32u2086:>>` again. CR, LF and CRLF are
supported; CRLF produces only one new prompt.
Configure with `cmake --build --preset GT32U2086 --target menuconfig`, then build again; changes to `sdkconfig` are applied automatically.
Set `CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` to `0` for the 20 MHz crystal/CRM clock, or to the exact fixed clock frequency for an FPGA bitstream.
