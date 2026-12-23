# Hardware Validation and Automated Checks

Host compilation, image validation, and static instruction audits verify build integrity, but **hardware acceptance always requires measurements on the target board and bitstream**. Record results alongside the firmware revision.

## 1. Peripheral Acceptance Matrix (GT32U2086)

| Module | Example / API | Hardware Acceptance Criteria & Known Limits |
|---|---|---|
| GPIO | `GPIO_Input_Output`, `GPIO_Interrupt` | PB5/PB7 routing, pull-up, edge counting, and debounce |
| UART / Console | `Printf_Log`, `UART_ECHO_Polling`, `UART_RX_Interrupt` | Baud/frame timing, TX/RX integrity, line errors, and TX idle (`TEMT`) |
| UART DMA | `UART_DMA` | Word-per-character peripheral profile and timeout recovery remain subject to board USART DMA verification |
| I2C | `I2C_EEPROM`, `I2C_DMA`, slave APIs | Unshifted addressing, repeated START, NACK handling, external pull-ups, DMA requests; no standalone slave example |
| SPI | `SPI_W5500`, `SPI_DMA` | `VERSIONR` (`0x04`), register pattern restore, 32-byte SRAM verify, CS hold, B2B sweep, and DMA handshakes |
| TIM / PWM | `TIM_Periodic_Interrupt`, `PWM_Output` | Output period, TIM0 channel ownership guard (`gt32u2086_tim_core`), live `STT` duration; software flag clear unsupported on FPGA backend |
| ADC | `ADC_Sampling` | Input range, channel routing, 1/4/16-sample batches into `uint32_t` slots, and saturation |
| RTC | `RTC_Calendar` | Atomic `neon_rtc_get_datetime()`, 5 s tick increments, minute/leap-day/year rollover, invalid input rejection, RTC prescaler |
| CRC | `CRC_Known_Vector` | CRC-8 polynomial `0x07`, 32-bit MSB-first words, word-length count, boundary vectors |
| AES | `AES_Known_Vector` | FIPS-197 ECB encrypt/decrypt and native word order; CBC/CTR require protocol vectors |
| TRNG | `TRNG_Read` | Entropy polling and digital LFSR BIST (`neon_trng_run_bist()`); FPGA BIST does not certify silicon entropy quality |
| Internal Flash | `Flash_Read_Write` | Reserved scratch sector erase/program/readback and overlap guard; NVR provisioning is separate |
| QSPI | `QSPI_Flash_Read_Write`, `QSPI_XIP_Read` | JEDEC ID, QE/status, scratch sector R/W, memory-mapped AHB readback; DDR, DMA, and auto status polling unsupported |
| WDT | `neon_wdt.h` | Refresh and deliberate timeout reset/interrupt; no dedicated standalone example |
| FreeRTOS | `FreeRTOS_Blinky`, `FreeRTOS_Peripheral_Queue` | Tick period, preemption, SRAM IRQ relay forwarding, stack/heap watermarks, queue ownership |
| JTAG / OpenOCD | Attach point | `GT32U2086_openocd.cfg` is a placeholder; requires board-verified adapter/target script |

See the [Examples Index](../examples/README.md) for the exact list of example directories and CMake executable names.

## 2. Recording a Board Test Result

For every hardware test report, record:

- SDK git commit, board/FPGA bitstream revision, toolchain version, build profile (`normal`/`xip`), clock source/frequency setting, `sdkconfig`, firmware image version/hash, boot mode, wiring/voltage, UART logs, and oscilloscope/logic-analyzer captures.
- For DMA tests, confirm transfer completion and bus retirement (`neon_dma_poll_channel()`) before reusing buffers. Note that `neon_dma_park_channel()` disables a channel without aborting already-accepted AXI transactions; reset the peripheral after timeout before starting a new transfer.

## 3. Automated Checks

Install `neon-mdf/tools/requirements.txt` plus `cryptography`, then run from the repository root:

```sh
python3 .github/scripts/validate_sdk.py
```

The CI validation runner (`.github/workflows/sdk.yml`) copies applications into a temporary work directory (`--work-dir` to customize) and checks:

- All bundled examples and both application templates (`templates`, `templates_freertos`).
- BootROM image headers, sizes, CRCs, vector placement, and ECDSA P-256 signing.
- Selected `Release` builds, concurrent `normal`/`xip` build directories, and CMake/CLI configuration refresh.
- **Word-only instruction audit**: Scans compiled firmware object files (including FreeRTOS-Kernel) and flags unexpected byte/halfword load/store instructions (`ldrb`/`strb`/`ldrh`/`strh`). Note that this static audit does not inspect prebuilt toolchain libraries or prove dynamic pointer ranges.
- VS Code extension TypeScript typecheck and bundle build.
