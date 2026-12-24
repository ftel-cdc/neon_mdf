# NEON-MDF Examples

Each of the 23 subdirectories under `examples/` is a self-contained CMake project with its own `CMakeLists.txt`, `CMakePresets.json` (including `../../neon-mdf/cmake/presets/targets.json`), `Kconfig` (when needed), `sdkconfig`, and `Src/main.c`.

## 1. Quick-Start Examples

These applications start running immediately at boot without waiting for the `fpga:>>` prompt:

| Example | Description |
|---|---|
| [Printf_Log](Printf_Log/README.md) | First build and continuous UART logging via `printf` |
| [Blinky](Blinky/README.md) | Minimal GPIO toggle (verify LED pin mapping for your board) |
| [FreeRTOS_Blinky](FreeRTOS_Blinky/README.md) | Two FreeRTOS GPIO tasks; see [FreeRTOS Port](../guide/FreeRTOSPort.md) |

## 2. Interactive Peripheral & RTOS Examples

All examples below boot to the `fpga:>>` UART prompt (19200 baud, 8N1). Press `r` (without Enter) to execute the example; when it completes or you press its stop key, it returns to `fpga:>>`.

| Example | Status | CMake Target |
|---|---|---|
| [ADC_Sampling](ADC_Sampling/README.md) | Implemented; board verification required | `gt32u2086_adc_sampling` |
| [AES_Known_Vector](AES_Known_Vector/README.md) | Implemented; board verification required | `gt32u2086_aes_known_vector` |
| [CRC_Known_Vector](CRC_Known_Vector/README.md) | Implemented; board verification required | `gt32u2086_crc_known_vector` |
| [Flash_Read_Write](Flash_Read_Write/README.md) | Implemented | `gt32u2086_flash_read_write` |
| [FreeRTOS_Peripheral_Queue](FreeRTOS_Peripheral_Queue/README.md) | Implemented | `gt32u2086_freertos_peripheral_queue` |
| [GPIO_Input_Output](GPIO_Input_Output/README.md) | Implemented | `gt32u2086_gpio_input_output` |
| [GPIO_Interrupt](GPIO_Interrupt/README.md) | Implemented | `gt32u2086_gpio_interrupt` |
| [I2C_DMA](I2C_DMA/README.md) | Implemented | `gt32u2086_i2c_dma` |
| [I2C_EEPROM](I2C_EEPROM/README.md) | Implemented | `gt32u2086_i2c_eeprom` |
| [PWM_Output](PWM_Output/README.md) | Implemented | `gt32u2086_pwm_output` |
| [QSPI_Flash_Read_Write](QSPI_Flash_Read_Write/README.md) | Implemented | `gt32u2086_qspi_flash_read_write` |
| [QSPI_XIP_Read](QSPI_XIP_Read/README.md) | Implemented | `gt32u2086_qspi_xip_read` |
| [RTC_Calendar](RTC_Calendar/README.md) | Implemented; board verification required | `gt32u2086_rtc_calendar` |
| [SPI_DMA](SPI_DMA/README.md) | Implemented | `gt32u2086_spi_dma` |
| [SPI_W5500](SPI_W5500/README.md) | Implemented | `gt32u2086_spi_w5500` |
| [TIM_Periodic_Interrupt](TIM_Periodic_Interrupt/README.md) | Implemented | `gt32u2086_tim_periodic_interrupt` |
| [TRNG_Read](TRNG_Read/README.md) | Implemented; board verification required | `gt32u2086_trng_read` |
| [UART_DMA](UART_DMA/README.md) | Implemented | `gt32u2086_uart_dma` |
| [UART_ECHO_Polling](UART_ECHO_Polling/README.md) | Implemented | `gt32u2086_uart_echo_polling` |
| [UART_RX_Interrupt](UART_RX_Interrupt/README.md) | Implemented | `gt32u2086_uart_rx_interrupt` |

Examples marked *board verification required* print their test status when started with `r`. `Flash_Read_Write` accesses a reserved internal Flash scratch sector (`0x0009FE00`–`0x0009FFFF` via its local `flash_read_write.ld`). `QSPI_Flash_Read_Write` and `QSPI_XIP_Read` both execute from internal Flash (`normal` profile) and use a reserved external NOR sector (`0x0003C000`–`0x0003CFFF`).

## 3. Build and Configure

Complete [Environment Setup](../guide/Setup.md) first, then build any example from its directory:

```sh
cd examples/SPI_W5500
cmake --preset GT32U2086
cmake --build --preset GT32U2086
```

This generates `build/GT32U2086/<target>` (ELF), `<target>.bin` (raw payload), and `<target>_image.bin` (128-byte BootROM header + payload).

To change drivers, options, or override the board clock (`CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ`, defaulting to `0` for real-chip CRM clock detection):

```sh
cmake --build --preset GT32U2086 --target menuconfig
cmake --build --preset GT32U2086
```

Ensure the configured clock frequency matches your physical bitstream/board clock (for `Printf_Log`, set `-DNEON_PRINTF_FIXED_CLOCK_HZ=<Hz>`).

## 4. Flash and Run

Close any open serial monitor, select boot mode **`100`**, run the `flash` target (or legacy `flash_uart_gt32u2086`), and press **RESET** when prompted:

```sh
cmake -E env \
  NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 \
  NEON_MDF_SERIAL_BAUD=19200 \
  cmake --build --preset GT32U2086 --target flash
```

Or run build, flash, and monitor with `neon_mdf.py` (after `. neon-mdf/export.sh` from the repo root):

```sh
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" -p /dev/ttyUSB0 -b 19200 --monitor-baud 19200 build flash-uart-gt32u2086 monitor
```

Switch boot mode to **`000`** for future resets. At the `fpga:>>` prompt, press `r` (without Enter) to start the example. Enter (CR, LF, or CRLF) reprints the prompt; while an example is active, its own menu keys apply.

See [GT32U2086 Boot & Flashing](../guide/targets/gt32u2086/BootAndFlashing.md) for boot straps and troubleshooting, and [Hardware Validation](../guide/HardwareValidation.md) for board acceptance checklists and known hardware limits.
