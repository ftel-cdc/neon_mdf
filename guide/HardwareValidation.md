# Hardware Validation and Automated Checks

Host compilation, image validation, and static instruction audits verify build integrity, but **hardware acceptance always requires measurements on the target board (`GT32U2086-TEST_0.1` or FPGA bitstream)**. Record results alongside the firmware revision.

## 1. Peripheral Acceptance Matrix (GT32U2086)

| Module | Example / API | Hardware Acceptance Criteria & Known Limits |
|---|---|---|
| Clock / PLL | `Clock_PLL_60MHz` | Switch 20 MHz (`X1`) → 60 MHz PLL with Flash wait-state/timing (`SET1_*`), verify UART baud and timer period |
| Standby / Low-Power | `Standby_Wakeup` | Enter Standby (`WICENREQ`/`WICENACK` + `WFI`), verify wake-up from `GPIOA` (`EXTI0`), `TIM0`, `RTC`, or `UART0` |
| GPIO | `Blinky`, `GPIO_Input_Output`, `GPIO_Interrupt` | `Blinky` on `PB0` (JTAG-safe Group A); `GPIO_Input_Output` `KEY1=PF2` (pin 28, active-low) → LED `PB7`; `GPIO_Interrupt` on `PB5`/`PB7` (`GPIOF` has no NVIC IRQ) |
| UART / Console | `Printf_Log`, `UART_ECHO_Polling`, `UART_RX_Interrupt` | `CH343P` on `UART0` (`PC0` pin 51 TX / `PC1` pin 52 RX), `gt32u2086:>> ` prompt, baud/frame timing, TX/RX integrity, break/line errors, `__enable_irq()`, and TX idle (`TEMT`) |
| UART DMA | `UART_DMA` | Concurrent TX/RX DMA capability, word-per-character peripheral profile, and timeout recovery |
| I2C | `I2C_EEPROM`, `I2C_DMA`, slave APIs | Onboard `M24256` EEPROM `@ 0x50` on `PA5` (pin 15 SDA) / `PA6` (pin 16 SCL), unshifted addressing, `bus_speed_hz` auto-timing, repeated START, NACK handling, DMAC1 ordering |
| SPI | `SPI_W5500`, `SPI_DMA` | `VERSIONR` (`0x04`), register pattern restore, 32-byte SRAM verify, `SS_LONG` CS hold, B2B sweep, slave `DIV > 1`, and DMA handshakes |
| TIM / PWM | `TIM_Periodic_Interrupt`, `PWM_Output` | `TIM0` (`PWM_T0/1` pins 48/49) channel ownership guard (`gt32u2086_tim_core`), dedicated `PWM0/1` (pins 73/74), live RO `STT` status |
| ADC | `ADC_Sampling` | `VR2` pot on `ADC_IN0` (pin 45 / `J16`), 2 bonded channels (`ADC_IN0`/`ADC_IN1`), clock-aware timing, 12-bit samples + `ADC->DATA` average + IRQ; note 8-bit `TIMING` max `8.5 µs` at 60 MHz (`fSYS <= 51 MHz` for `<= 100 kS/s`) |
| RTC | `RTC_Calendar` | `X2 = 32.768 kHz` (`prescaler = 327` + fractional `DLF`), CDC FIFO sync (`STT.INT_TXFF_*`), atomic `neon_rtc_get_datetime()`, alarms, stopwatch, leap-year rollover |
| CRC | `CRC_Known_Vector` | Hardware CRC-8 (`Init=0x00, RefIn=false, RefOut=false, XorOut=0x00`), polynomial `0x07`, 32-bit MSB-first words, timeout recovery |
| AES | `AES_Known_Vector` | FIPS-197 ECB/CBC/CTR/CFB/OFB, multi-block `CHAIN_EN`, secure key zeroization on `deinit()` |
| TRNG | `TRNG_Read` | Entropy polling, timeout `REC.EN=0` cleanup, and digital LFSR BIST (`neon_trng_run_bist()`) |
| Internal Flash | `Flash_Read_Write` | Reserved scratch sector `0x0009FE00`–`0x0009FFFF` erase/program/readback, `SLOT_COMMAND` idle checks, `.ramfunc` safety; NVR provisioning is separate |
| QSPI | `QSPI_Flash_Read_Write`, `QSPI_XIP_Read` | Onboard `W25Q80DV` on `PD0..PD5` (pins 67–72), JEDEC ID, QE/status, scratch sector `0x0003C000`–`0x0003CFFF`, memory-mapped AHB readback; DDR, DMA, and auto status polling unsupported |
| WDT | `Watchdog_Reset` | Safe `CR.EN` / `CRR = 0x76` init, periodic refresh, debug halt (`CR.DEBUG`), and deliberate timeout interrupt/reset |
| FreeRTOS | `FreeRTOS_Blinky`, `FreeRTOS_Peripheral_Queue` | `PB0`/`PB1` LEDs (JTAG-safe), tick period, preemption, SRAM IRQ relay forwarding, stack/heap watermarks (`>= 384` words for `printf`), queue ownership |
| JTAG / OpenOCD | Attach point | `PA0..PA4` (pins 6, 11–14), max JTAG clock **16 MHz**; `GT32U2086_openocd.cfg` requires board-specific adapter/reset verification |

See the [Examples Index](../examples/README.md) for the exact list of example directories and CMake executable names.

## 2. Recording a Board Test Result

For every hardware test report, record:

- SDK git commit, board (`GT32U2086-TEST_0.1`, noting `VDDH = 3.3 V`) or FPGA bitstream revision, toolchain version, build profile (`normal`/`xip`), clock source/frequency setting, `sdkconfig`, firmware image version/hash, boot mode, wiring/voltage, UART logs, and oscilloscope/logic-analyzer captures.
- For DMA tests, confirm transfer completion and bus retirement (`neon_dma_poll_channel()`) before reusing buffers. Note that `neon_dma_park_channel()` disables a channel without aborting already-accepted AXI transactions; reset the peripheral after timeout before starting a new transfer.

## 3. Automated Checks

Install `neon-mdf/tools/requirements.txt` (includes `cryptography`), then run from the repository root:

```sh
python3 .github/scripts/validate_sdk.py
```

The CI validation runner (`.github/workflows/sdk.yml`) copies applications into a temporary work directory (`--work-dir` to customize) and checks:

- **Generated-snapshot sync**: Verifies that in-tree `GT32U2086.h`, `mcu_device.h`, `startup_GT32U2086.s`, `GT32U2086_FLASH.ld`, `GT32U2086.svd`, and `GT32U2086_image.cmake` match `generate.py --device GT32U2086 --profile normal`.
- **Image & Secure Boot tool unit checks**: Verifies `gt32u2086_image.py` (`genkey`, `image`, `info --key` with both PEM public and private keys, rejection of `nvr --secure-mode 1` without `--key`, valid `nvr --secure-mode 1 --key`, rejection of non-P-256 keys, `--audit-word-access`) and `gt32u2086_secure_image.py` (requires explicit `--key`).
- **All bundled examples in BOTH `Debug` and `Release` (`-O3`)** (dynamically discovered, including `Watchdog_Reset`, `Clock_PLL_60MHz`, and `Standby_Wakeup`), plus both application templates (`templates`, `templates_freertos`).
- **BootROM image & ephemeral Secure Boot signing**: Validates headers, sizes, CRCs, vector placement, and signs using an ephemeral P-256 key (`-DNEON_MDF_SIGNING_KEY=<tmp_key>`), then verifies the signed image with its PEM public key.
- **Concurrent `normal`/`xip` builds** and CMake/CLI `sdkconfig` refresh.
- **Word-only instruction audit**: Scans compiled firmware object files (including FreeRTOS-Kernel) and linked ELFs in both `Debug` and `Release` for forbidden narrow loads/stores (`ldrb`/`strb`/`ldrh`/`strh`/`ldrsb`/`ldrsh`).
- **VS Code extension**: TypeScript typecheck (`npm run typecheck`) and bundle build (`npm run compile`).
