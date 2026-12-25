# NEON-MDF Examples

Each of the 26 subdirectories under `examples/` is a self-contained CMake project with its own `CMakeLists.txt`, `CMakePresets.json` (including `../../neon-mdf/cmake/presets/targets.json`), `Kconfig` (when needed), `sdkconfig`, and `Src/main.c`.

All examples are aligned to the **`GT32U2086-TEST_0.1`** evaluation board (80-QFN 38-GPIO Base/Testchip, `X1 = 20 MHz`, `X2 = 32.768 kHz`, `CH343P` USB-UART on `UART0` `TX=51/PC0, RX=52/PC1`, onboard `M24256-BRMN6TP` EEPROM at `0x50` on `PA5/PA6`, onboard `W25Q80DVSNIG` QSPI Flash on `PD0..PD5`, `KEY1=PF2`, `KEY2=PF3`, `VR2=ADC_IN0`, JTAG-safe Group A LEDs on jumper `J15`: `PB0..PB5, PB7, PD6..PD7, PE1..PE2, PE4`).

## 1. Quick-Start Examples

These applications start running immediately at boot without waiting for the `gt32u2086:>>` prompt:

| Example | Description |
|---|---|
| [Printf_Log](Printf_Log/README.md) | First build and continuous UART0 logging via `printf` (115200 baud, 8N1) |
| [Blinky](Blinky/README.md) | Minimal GPIO toggle on JTAG-safe Group A LED `PB0` (`J15`) |
| [FreeRTOS_Blinky](FreeRTOS_Blinky/README.md) | Two FreeRTOS GPIO tasks on JTAG-safe Group A LEDs `PB0`/`PB1` (`J15`); see [FreeRTOS Port](../guide/FreeRTOSPort.md) |

## 2. Interactive Peripheral, Power & RTOS Examples

All 23 examples below boot to the `gt32u2086:>>` UART0 prompt (115200 baud, 8N1). Press `r` (without Enter) to execute the example; when it completes or you press its stop key, it returns to `gt32u2086:>>`.

| Example | Board Pins / Hardware (`GT32U2086-TEST_0.1`) | CMake Target |
|---|---|---|
| [ADC_Sampling](ADC_Sampling/README.md) | `ADC_IN0` (pin 45, pot `VR2` via `J16`), batch + `ADC->DATA` average | `gt32u2086_adc_sampling` |
| [AES_Known_Vector](AES_Known_Vector/README.md) | On-chip AES-128 ECB FIPS-197 App. C.1 known-answer test | `gt32u2086_aes_known_vector` |
| [Clock_PLL_60MHz](Clock_PLL_60MHz/README.md) | `20 MHz` HSI <-> `60 MHz` PLL + Flash timing + UART0 re-sync + `TIM0` | `gt32u2086_clock_pll_60mhz` |
| [CRC_Known_Vector](CRC_Known_Vector/README.md) | On-chip CRC-8/SMBUS (`0x07`) known vectors & length checks | `gt32u2086_crc_known_vector` |
| [Flash_Read_Write](Flash_Read_Write/README.md) | Internal Flash reserved scratch sector `0x0009FE00..0x0009FFFF` | `gt32u2086_flash_read_write` |
| [FreeRTOS_Peripheral_Queue](FreeRTOS_Peripheral_Queue/README.md) | `UART0` RX ISR + periodic task -> queue -> Group A LED `PB7` (`J15`) | `gt32u2086_freertos_peripheral_queue` |
| [GPIO_Input_Output](GPIO_Input_Output/README.md) | Onboard `KEY1` (`PF2`, pin 28, active-low) -> Group A LED `PB7` (`J15`) | `gt32u2086_gpio_input_output` |
| [GPIO_Interrupt](GPIO_Interrupt/README.md) | `PB5` rising-edge IRQ (`EXTI1_IRQn`, IRQ 20) + `'i'` software injection | `gt32u2086_gpio_interrupt` |
| [I2C_DMA](I2C_DMA/README.md) | Onboard `M24256` EEPROM `@ 0x50` on `PA5/PA6` (pins 15/16), `DMA1` slot `3` | `gt32u2086_i2c_dma` |
| [I2C_EEPROM](I2C_EEPROM/README.md) | Onboard `M24256` EEPROM `@ 0x50` on `PA5/PA6` (pins 15/16), polling | `gt32u2086_i2c_eeprom` |
| [PWM_Output](PWM_Output/README.md) | `TIM0_CH0` PWM on `PB6` (pin 48), `0..100%` duty (`neon_pwm_set_duty_percent`) | `gt32u2086_pwm_output` |
| [QSPI_Flash_Read_Write](QSPI_Flash_Read_Write/README.md) | Onboard `W25Q80DVSNIG` on `PD0..PD5` (pins 67..72), indirect Single/Dual/Quad | `gt32u2086_qspi_flash_read_write` |
| [QSPI_XIP_Read](QSPI_XIP_Read/README.md) | Onboard `W25Q80DVSNIG` on `PD0..PD5` (pins 67..72), memory-mapped XIP reads | `gt32u2086_qspi_xip_read` |
| [RTC_Calendar](RTC_Calendar/README.md) | 32.768 kHz `X2` (`DIV=327`, `DLF=11/16`), calendar/rollover + hundredths | `gt32u2086_rtc_calendar` |
| [SPI_DMA](SPI_DMA/README.md) | `SPI0` (`PC4..PC7`, pins 60..63) + `DMA0` slot `1` with external W5500 | `gt32u2086_spi_dma` |
| [SPI_W5500](SPI_W5500/README.md) | `SPI0` (`PC4..PC7`, pins 60..63) polling register/SRAM checks with W5500 | `gt32u2086_spi_w5500` |
| [Standby_Wakeup](Standby_Wakeup/README.md) | `neon_syscsr_enter_standby()` with `TIM0` (IRQ 1), `RTC` (IRQ 2), `PA7` (IRQ 4) | `gt32u2086_standby_wakeup` |
| [TIM_Periodic_Interrupt](TIM_Periodic_Interrupt/README.md) | `TIM1` CH0 (`TIM1_IRQn`, IRQ 13) toggling Group A LED `PB7` (`J15`) at 1 Hz | `gt32u2086_tim_periodic_interrupt` |
| [TRNG_Read](TRNG_Read/README.md) | On-chip TRNG entropy read + digital LFSR BIST fallback | `gt32u2086_trng_read` |
| [UART_DMA](UART_DMA/README.md) | `UART0` (`PC0/PC1`, pins 51/52) + `DMA0` slot `2` TX/RX transfer | `gt32u2086_uart_dma` |
| [UART_ECHO_Polling](UART_ECHO_Polling/README.md) | `UART0` (`PC0/PC1`, pins 51/52) blocking polling echo | `gt32u2086_uart_echo_polling` |
| [UART_RX_Interrupt](UART_RX_Interrupt/README.md) | `UART0` (`PC0/PC1`, pins 51/52) RX FIFO ISR (`USART0_IRQHandler`) ring buffer | `gt32u2086_uart_rx_interrupt` |
| [Watchdog_Reset](Watchdog_Reset/README.md) | On-chip `WDT` (`pause_on_debug`, feed loop, `WDT_IRQn` IRQ 6, reset trigger) | `gt32u2086_watchdog_reset` |

`Flash_Read_Write` accesses a reserved internal Flash scratch sector (`0x0009FE00`–`0x0009FFFF` via its local `flash_read_write.ld`). `QSPI_Flash_Read_Write` and `QSPI_XIP_Read` both execute from internal Flash (`normal` profile) and use a reserved external NOR sector (`0x0003C000`–`0x0003CFFF`).

## 3. Build and Configure

Complete [Environment Setup](../guide/Setup.md) first, then build any example from its directory:

```sh
cd examples/SPI_W5500
cmake --preset GT32U2086
cmake --build --preset GT32U2086
```

This generates `build/GT32U2086/<target>` (ELF), `<target>.bin` (raw payload), and `<target>_image.bin` (128-byte BootROM header + payload).

To change drivers, options, or override the board clock (`CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ`, defaulting to `0` for the 20 MHz main crystal / CRM clock detection):

```sh
cmake --build --preset GT32U2086 --target menuconfig
cmake --build --preset GT32U2086
```

Set `CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` to `0` on GT32U2086 silicon, or to the exact fixed clock frequency for an FPGA bitstream (for `Printf_Log`, set `-DNEON_PRINTF_FIXED_CLOCK_HZ=<Hz>`).

## 4. Flash and Run

Close any open serial monitor, select boot mode **`100`**, run the `flash` target (or legacy `flash_uart_gt32u2086`), and press **RESET** when prompted:

```sh
cmake -E env \
  NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 \
  NEON_MDF_SERIAL_BAUD=115200 \
  cmake --build --preset GT32U2086 --target flash
```

Or run build, flash, and monitor with `neon_mdf.py` (after `. neon-mdf/export.sh` from the repo root):

```sh
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" -p /dev/ttyUSB0 -b 115200 --monitor-baud 115200 build flash-uart-gt32u2086 monitor
```

Switch boot mode to **`000`** for future resets. At the `gt32u2086:>>` prompt, press `r` (without Enter) to start the example. Enter (CR, LF, or CRLF) reprints the prompt; while an example is active, its own menu keys apply.

See [GT32U2086 Boot & Flashing](../guide/targets/gt32u2086/BootAndFlashing.md) for boot straps and troubleshooting, and [Hardware Validation](../guide/HardwareValidation.md) for board acceptance checklists and known hardware limits.
