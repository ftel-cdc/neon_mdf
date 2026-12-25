# GT32U2086 Target Overview

The target name, CMake preset, and device macro are `GT32U2086` (Arm Cortex-M0, up to 60 MHz, 512 KB internal Flash, 7 KB NVR, 128 KB SRAM, 8 KB ROM, 256 KB QSPI XIP, 38 GPIOs on the 80-QFN Base/Testchip package). All GT32U2086 applications target the RTL BootROM v5 contract; there is no legacy raw-slot build.

> **Naming note:** `FU2` is an older product code, not a CMake preset or CLI target. Only the BootROM signing domain string `FU2-IMAGE-V1` retains that spelling as a fixed protocol constant.

## 1. Memory Map and Profiles

Physical Flash and RAM addresses are fixed in `neon-mdf/mcu-description/devices/GT32U2086.yaml`. Build profiles (`-DNEON_MDF_PROFILE=normal|xip`) carve out the 128-byte BootROM header and the 4 KB SRAM IRQ relay:

| Resource | Profile `normal` (Internal Flash) | Profile `xip` (QSPI XIP) |
|---|---|---|
| Complete boot image base | `0x00020000` | `0x30000000` |
| BootROM header size | `0x80` (128 bytes) | `0x80` (128 bytes) |
| Application vector table base | `0x00020080` | `0x30000080` |
| Maximum payload size | `0x7FF80` (~512 KB) | `0x3FF80` (~256 KB) |
| SRAM IRQ relay (reserved) | `0x01000000`–`0x01000FFF` | `0x01000000`–`0x01000FFF` |
| Application RAM | `0x01001000`–`0x0101FFFF` | `0x01001000`–`0x0101FFFF` |
| Initial stack top (`MSP`) | `0x01020000` | `0x01020000` |

### Interrupt Relay and Handover State

Cortex-M0 has no `VTOR`. BootROM v5 writes the active vector base and exclusive payload end into the first two words of SRAM (`0x01000000`–`0x01000007`) and forwards exceptions through the SRAM relay. Generated startup code copies only application `.data` and clears only application `.bss`, leaving the first 4 KB of SRAM intact.

BootROM v5 transfers control with `PRIMASK = 1` and all NVIC sources disabled/cleared. Bare-metal applications using interrupts must call `__enable_irq()` after initializing peripherals and NVIC; calling `NVIC_EnableIRQ()` alone does not unmask global interrupts. Peripheral drivers preserve `PRIMASK` across critical sections via `neon_irq_save()` / `neon_irq_restore()` in `neon-mdf/arch/include/neon_arch.h`.

## 2. Word-Only SRAM Contract

GT32U2086 SRAM requires **aligned 32-bit word accesses** (`NEON_WORD_ONLY_SRAM` is defined by `neon-mdf/cmake/targets/gt32u2086.cmake`). Sub-word loads or stores (`ldrb`/`strb`/`ldrh`/`strh`/`ldrsb`/`ldrsh`) to SRAM cause hardware faults or data corruption.

The GT32U2086 target adapter enforces this policy across the firmware, drivers, and FreeRTOS:

- **Compiler policy**: `Debug` builds add `-O2` alongside `-g` (preventing unoptimized stack-spilled byte accesses); `Release` builds keep `-O3 -DNDEBUG`. Both apply `-fno-short-enums -fno-builtin -fno-tree-switch-conversion`.
- **Word-only C runtime**: `arch/CortexM/CMSIS/Device/GT32U2086/Source/gt32u2086_runtime.c` (backed by private `arch/CortexM/CMSIS/Device/GT32U2086/Source/gt32u2086_memory.h`) provides word-only implementations of `memcpy`, `memmove`, `memset`, `memcmp`, `memchr`, `strlen`, `strcmp`, `strncmp`, `strcpy`, `strncpy`, `strcat`, `strncat`, `strchr`, `strrchr`, `strstr`, `strspn`, `strcspn`, `strpbrk`, ARM EABI `__aeabi_memcpy*`/`__aeabi_memset*`/`__aeabi_memclr*`/`__aeabi_memmove*`, and `__clzsi2` (forced before `libgcc` via `-u,__clzsi2`).
- **Buffer ownership rule**: Every byte/string buffer in SRAM must own the complete aligned 32-bit words covering its bytes and NUL terminator (for example, allocate `uint32_t storage[16]` and pass `(char *)storage`).
- **HAL ABI rule**: Narrow struct fields use `neon_field8_t`/`neon_field16_t` (32-bit under `#if defined(NEON_WORD_ONLY_SRAM)`), and HAL flag/small output parameters use `uint32_t *`.
- **MMIO rule**: Always access peripheral registers with explicit `volatile uint32_t` loads/stores (or HAL APIs). Never pass MMIO addresses or active DMA buffers to `<string.h>` routines.
- **Rebuild after ABI changes**: Always rebuild all objects (including FreeRTOS) when switching targets or modifying shared headers.

## 3. Board Clock Configuration

GT32U2086 silicon supports up to **60 MHz** (20 MHz external crystal `X1` + PLL with `Fout = Fin * M / N / 2^OD`), while FPGA bitstreams commonly supply a fixed external clock (typically 10 MHz). An incorrect `SystemCoreClock` breaks UART baud rates, I2C/SPI/QSPI clocks, ADC timing, timer periods, and the FreeRTOS tick.

| Application Type | Clock Setting | Default | Notes |
|---|---|---|---|
| Interactive peripheral examples | `CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` (`menuconfig`/`sdkconfig`) | `0` (CRM auto) | Set non-zero Hz (e.g. `10000000`) only for a fixed-clock FPGA bitstream |
| `Printf_Log` | CMake `-DNEON_PRINTF_FIXED_CLOCK_HZ=<Hz>` | `0` (CRM auto) | Set non-zero Hz only for a fixed-clock FPGA bitstream |
| Project templates (`templates/`, `templates_freertos/`) | CMake `-DNEON_APP_FIXED_CLOCK_HZ=<Hz>` | `0` (CRM auto) | Pass `-DNEON_APP_FIXED_CLOCK_HZ=10000000` only for a 10 MHz FPGA |
| `Blinky`, `FreeRTOS_Blinky`, custom apps | Normal CRM clock detection | CRM auto | Define `GT32U2086_FPGA_FIXED_CLOCK_HZ=<Hz>UL` on `${NEON_MDF_DEVICE_TARGET}` for a fixed FPGA clock |

Example for a template project on a 10 MHz FPGA:

```sh
cmake --preset GT32U2086 -DNEON_APP_FIXED_CLOCK_HZ=10000000
cmake --build --preset GT32U2086
```

Assigning a fixed clock frequency describes the clock physically supplied by your board/bitstream — it does not reprogram an external FPGA oscillator. Verify UART baud timing, timer/PWM periods, and the FreeRTOS tick on hardware whenever changing bitstreams.

## 4. Pin Routing, 38-GPIO 80-QFN Pinout, and Board Reference

UART, I2C, SPI, QSPI, and PWM drivers automatically configure their default SYSCSR pad/mux routes (`PIN_CONFIG_AUTO`, the zero default) and restore the saved snapshot on `deinit()`. Use `PIN_CONFIG_KEEP` when board code manages pin routing.

### 4.1 Default Peripheral Package Pins (80-QFN Base/Testchip, TRM v1.0)

| Peripheral | Default Package Pins (`AUTO`) | Notes |
|---|---|---|
| `UART0` | TX=51 (`PC0`), RX=52 (`PC1`) | Default console (115200 baud, 8N1); BootROM UART update |
| `UART1` | TX=58 (`PC2`), RX=59 (`PC3`) | |
| `UART2` | TX=12 (`PA2`), RX=13 (`PA3`) | Shares JTAG `TDO`/`TRSTN`; releases and restores JTAG mux |
| `UART3` | TX=24 (`PB3`), RX=25 (`PB4`) | |
| `UART4` | TX=26 (`PB5`), RX=48 (`PB6`) | Shares pin 48 (`PB6`) with `TIM0` `PWM_T0` |
| `I2C0` | SDA=15 (`PA5`), SCL=16 (`PA6`) | Open-drain; requires external pull-up resistors (no internal SYSCSR pad pull) |
| `SPI0` | SCK=60 (`PC4`), MISO=61 (`PC5`), MOSI=62 (`PC6`), SS0=63 (`PC7`) | `SLAVE_SELECT_NONE` leaves external GPIO CS untouched |
| `SPI1` | SCK=17 (`PA7`), MISO=21 (`PB0`), MOSI=22 (`PB1`), SS0=23 (`PB2`) | Only SS0 is bonded on 80-QFN |
| `QSPI` | SCK=68 (`PD1`), CS0=72 (`PD5`), D0=71 (`PD4`), D1=70 (`PD3`), D2=69 (`PD2`), D3=67 (`PD0`) | Only CS0 is bonded on 80-QFN |
| `TIM0` (Timer PWM) | `PWM_T0`=48 (`PB6`), `PWM_T1`=49 (`PB7`) | Shared `TIM0` core; channel ownership locked with `neon_tim` |
| `PWM0` / `PWM1` | `PWM_0`=73 (`PD6`), `PWM_1`=74 (`PD7`) | Dedicated standalone PWM peripherals (`IRQ 14` / `IRQ 15`), separate from `TIM0` |
| `ADC` | `ADC_IN0`=45, `ADC_IN1`=46 | 2 analog input channels only |
| `JTAG` | `TDI`=6 (`PA0`), `TSM`=11 (`PA1`), `TDO`=12 (`PA2`), `TRSTN`=13 (`PA3`), `TCLK`=14 (`PA4`) | Maximum JTAG clock **16 MHz**; remapping `PA0..PA4` disables JTAG |

Drivers sharing a physical pin must be deinitialized before another driver claims it.

### 4.2 Full 38-GPIO 80-QFN Base/Testchip Pinout (TRM Tables 3-4..3-7 & 14-3, Datasheet Table 2-2)

The 80-QFN Base/Testchip package bonds exactly **38 GPIOs** across ports `GPIOA`–`GPIOF`:

| Port | Available Pins | Package Pins | AF0 (Reset) / Alternate Functions | NVIC IRQ / Notes |
|---|---|---|---|---|
| `GPIOA` (8) | `PA0`..`PA7` | 6, 11, 12, 13, 14, 15, 16, 17 | `PA0..4`: JTAG (`TDI`/`TSM`/`TDO`/`TRSTN`/`TCLK`) at reset; `PA0/1` AF2=`PWM_T4/T5`; `PA2/3` AF2=`TXD_2/RXD_2`; `PA5/6` AF1=`SDA_0/SCL_0`, AF2=`PWM_T6/T7`; `PA7` AF1=`SCK_1` | `EXTI0` (`IRQ 19`) + **Standby wake-up** (`EXTI0_Wakeup`, `IRQ 4`) |
| `GPIOB` (8) | `PB0`..`PB7` | 21, 22, 23, 24, 25, 26, 48, 49 | `PB0..2` AF1=`MISO_1/MOSI_1/SSN_1`; `PB3/4` AF1=`TXD_3/RXD_3`; `PB5` AF1=`TXD_4`; `PB6` AF1=`RXD_4`, AF2=`PWM_T0`; `PB7` AF1=`PWM_T1` | `EXTI1` (`IRQ 20`) |
| `GPIOC` (8) | `PC0`..`PC7` | 51, 52, 58, 59, 60, 61, 62, 63 | `PC0/1` AF0=`TXD_0/RXD_0`, AF1=`PC0/1`; `PC2/3` AF1=`TXD_1/RXD_1`; `PC4..7` AF1=`SCK_0/MISO_0/MOSI_0/SSN_0` | `EXTI2` (`IRQ 21`) |
| `GPIOD` (8) | `PD0`..`PD7` | 67, 68, 69, 70, 71, 72, 73, 74 | `PD0..5` AF0=`QSD_3/QSCK/QSD_2/QSD_1/QSD_0/QSSN`, AF1=`PD0..5`; `PD6/7` AF1=`PWM_0/PWM_1` | `EXTI3` (`IRQ 22`) |
| `GPIOE` (4) | `PE0`, `PE1`, `PE2`, `PE4` | 75, 76, 80, 27 | `PE0` AF0=`PLL_CLK_OUT`, AF1=`PE0`; `PE1` AF1=`OSC32_CKFTL`; `PE2`/`PE4` GPIO only (`PE3` is **not bonded**) | **No NVIC IRQ** |
| `GPIOF` (2) | `PF2`, `PF3` | 28, 29 | Fixed GPIO only (`PF0, PF1, PF4..PF7` are **not bonded**) | **No NVIC IRQ**, **no SYSCSR mux**, **no internal pad pull/IE control** |

### 4.3 `GT32U2086-TEST_0.1` Board Reference

The bundled examples default to the onboard hardware on **`GT32U2086-TEST_0.1`**:

| Board Resource | Device / Value | Connected Pins | Notes |
|---|---|---|---|
| Main crystal (`X1`) | `20 MHz` | `XIN` / `XOUT` | HSE input to CRM / PLL (up to 60 MHz) |
| RTC crystal (`X2`) | `32.768 kHz` | `XIN32` / `XOUT32` | LSE clock for RTC (`prescaler = 327` + fractional `DLF`) |
| USB–UART bridge | `CH343P` | `UART0` (`PC0` pin 51 TX, `PC1` pin 52 RX) | Used for BootROM mode `100` flashing (115200 baud) and console |
| I2C EEPROM | `M24256` (`@ 0x50`) | `I2C0` (`PA5` pin 15 SDA, `PA6` pin 16 SCL) | `E0..E2 = 0`, `WC = 0` |
| QSPI NOR Flash | `W25Q80DV` (1 MB) | `QSPI` (`PD0..PD5`, pins 67–72) | Used by `QSPI_Flash_Read_Write`, `QSPI_XIP_Read`, boot modes `101`/`111` |
| User buttons | `KEY1`, `KEY2` | `KEY1 = PF2` (pin 28), `KEY2 = PF3` (pin 29) | Active-low with external 10 kΩ pull-ups (`PULL_NONE`; `GPIOF` has no IRQ) |
| Potentiometer | `VR2` | `ADC_IN0` (pin 45 / `J16`) | Variable analog input for `ADC_Sampling` |
| LED Group A (`J15`) | 12 active-high LEDs | `PB0..PB5`, `PE4`, `PB7`, `PE1`, `PE2`, `PD6`, `PD7` | **JTAG-safe** (`Blinky` uses `PB0`; `FreeRTOS_Blinky` uses `PB0`/`PB1`; `GPIO_Input_Output` uses `PB7`) |
| LED Group B (`J19`) | 13 active-high LEDs | `PA0..PA4`, `PA7`, `PB6`, `PC2..PC7` | Driving `PA0..PA4` overrides JTAG |
| Power rail (`VDDH`) | **`3.3 V` on test board** | `VDDH` | **Test-board note:** `GT32U2086-TEST_0.1` supplies `VDDH = 3.3 V`, whereas Datasheet v1.0.1 specifies `4.5–5.5 V` nominal for `VDDH`. Verify analog/IO margins against silicon bring-up notes. |

### 4.4 Destructive Example Storage Reservations

- **Internal Flash (`Flash_Read_Write`)**: Reserves scratch sector `0x0009FE00`–`0x0009FFFF`.
- **External QSPI NOR (`QSPI_Flash_Read_Write`, `QSPI_XIP_Read`)**: Default scratch sector `0x0003C000`–`0x0003CFFF` on onboard `W25Q80DV` (both examples execute from internal Flash under profile `normal`).

## 5. Peripheral Contracts and Hardware Notes

All peripheral drivers automatically enable their CRM clock and release reset during `init()` / `set_config()`.

- **CRM & Flash 60 MHz / Standby (`neon_crm.h`, `neon_flash.h`, `neon_syscsr.h`)**:
  - CRM enforces the 60 MHz silicon limit (`Fout = Fin * M / N / 2^OD`) and provides 60 MHz PLL configuration helpers alongside Flash timing setup (`SET0_*` at 20 MHz vs `SET1_*` at 60 MHz) — see `Clock_PLL_60MHz`.
  - Low-power Standby uses `WICENREQ`/`WICENACK` + `WFI` with wake-up from `GPIOA` (`EXTI0_Wakeup_IRQn`), `TIM0`, `RTC`, or `UART0` — see `Standby_Wakeup`.
- **UART (`neon_uart.h`)**:
  - Polling TX returns once bytes are queued in THR (`LSR[5] THRF=0`); call `neon_uart_wait_tx_complete()` (`LSR[6] TEMT`) before resetting, changing baud, or switching pins.
  - `neon_uart_try_receive()` is ISR-safe even while polling TX is active; do not mix ISR RX with polling RX.
  - `neon_uart_is_dma_complete()` checks the UART hardware DMA transfer-done flag; TX and RX DMA can operate concurrently.
  - In manual-clear interrupt mode, read `neon_uart_get_interrupt_id()` once (reading `IIR` acknowledges the interrupt); `IIR.INTID = 4` indicates **Break detected** (there is no hardware RX timeout interrupt).
  - Hardware RTS/CTS requires `NEON_UART_PIN_CONFIG_KEEP`. 5-bit data with 2 stop bits is rejected (hardware generates 1.5 stop bits).
- **I2C (`neon_i2c.h`)**:
  - Addresses are unshifted 7-bit or 10-bit values. Changing `config.bus_speed_hz` recalculates SCL timing from the active clock; call `neon_i2c_calculate_timing()` to inspect computed dividers.
  - Master DMA flow: arm DMAC1 channel → enable I2C DMA request (`IDTR`/`IDRR`) → trigger START → poll completion → generate STOP / wait bus idle.
  - On bus fault (`NEON_I2C_STATE_FAULT`), clear the bus, quiesce DMA, and call `neon_i2c_set_config()` to recover.
- **DMA (`neon_dma.h`)**:
  - Native 8-channel 32-bit word DMA controller (`DMA0`: SPI0, UART0–2; `DMA1`: UART3–4, I2C0, SPI1). QSPI is **not** connected to DMA.
  - Source/destination SRAM addresses must be 4-byte aligned; `byte_count` must be a multiple of 4 up to `NEON_DMA_MAX_TRANSFER_SIZE` (1020 bytes).
  - Call `neon_dma_init()`, `neon_dma_start_transfer()` with a portable `neon_dma_transfer_t` descriptor, `neon_dma_wait_channel()` / `neon_dma_poll_channel()`, and `neon_dma_park_channel()` to disable a channel without aborting already-accepted AXI transactions. `timeout_polls == 0` performs a single completion check.
- **SPI (`neon_spi.h`)**:
  - Follows DTI SPI rev1.1 register offsets (`TX=0x00`, `CTRL=0x04`, `FIFO=0x18`, `RX=0x30`, `STT=0x38`). Supports 8/16/24/32-bit master and 8-bit slave polling (`DIV > 1` in slave mode per TRM §16.4.3) plus one-shot DMA.
- **QSPI (`neon_qspi.h`)**:
  - SDR mode 0/3, Single/Dual/Quad phases, 1–4-byte addresses, alternate bytes, and memory-mapped XIP window (`neon_qspi_enable_memory_mapped()`). Flash commands (WREN, erase, program, WIP polling, QE) belong to the caller (see `QSPI_Flash_Read_Write` and `QSPI_XIP_Read`).
  - Code and constants must not execute from QSPI while configuring or aborting QSPI. Automatic status polling, DDR, and DMA are not implemented.
- **TIM & PWM (`neon_tim.h`, `neon_pwm.h`, `gt32u2086_tim_core.h`)**:
  - `TIM0` channels are guarded by `gt32u2086_tim_core` so `neon_tim` and `neon_pwm` cannot collide on the same channel.
  - Hardware `STT_CH0` (`0x4C`) and `STT_CH1` (`0x50`) are read-only live status bits (cannot be cleared by software).
- **ADC (`neon_adc.h`)**:
  - Supports the 2 bonded channels (`ADC_IN0` pin 45, `ADC_IN1` pin 46), clock-aware default timing, 12-bit samples into `uint32_t *` slots, hardware averaged `ADC->DATA`, and `ADC0_IRQn` interrupt mode.
  - **60 MHz 8-bit timing limit (Datasheet Table 3-19 / TRM §18.4.6):** Because `ADC->TIMING` `SAMPCLK_HIGH` and `SAMPCLK_LOW` are 8-bit fields (`0..255`), the maximum conversion period is `255 + 255 = 510` cycles = **`8.5 µs` at 60 MHz** (short of the Datasheet `TCONV >= 10 µs` / `<= 100 kS/s` minimum unless `fSYS <= 51 MHz` or an undocumented internal prescaler is present). Keep `fSYS <= 51 MHz` when strict `<= 100 kS/s` Datasheet compliance is required.
- **RTC (`neon_rtc.h`), CRC (`neon_crc.h`), TRNG (`neon_trng.h`), AES (`neon_aes.h`), WDT (`neon_wdt.h`)**:
  - `neon_rtc` synchronizes register writes across the 32.768 kHz CDC FIFO (`STT.INT_TXFF_FULL`/`EMPTY`), supports fractional `CPSR.DLF` calibration for 32.768 kHz (`327` + fractional divider), atomic `neon_rtc_get_datetime()`, alarms, and stopwatch.
  - `neon_crc_calculate()` operates on 32-bit words and writes the 8-bit CRC into `uint32_t *`. Hardware CRC-8 uses fixed `Init = 0x00, RefIn = false, RefOut = false, XorOut = 0x00` (so reflected/inverted standards like CRC-8/MAXIM or SAE-J1850 do not match raw hardware output).
  - `neon_trng_run_bist()` executes the digital LFSR built-in self-test.
  - `neon_aes` supports ECB, CBC, CTR, CFB, and OFB with multi-block `CHAIN_EN` support (serialize access to the singleton engine across tasks).
  - `neon_wdt` provides watchdog refresh, timeout interrupt/reset, debug halt (`CR.DEBUG`), and `Watchdog_Reset` example coverage.
  - Security records live in internal Flash NVR (accessed via `neon_flash`); there is no eFuse/OTP peripheral on GT32U2086.

## Related Guides

- [Boot Modes and Flashing](BootAndFlashing.md) — BootROM v5 modes, image formats, UART flashing, and monitor
- [Secure Boot](SecureBoot.md) — ECDSA P-256 firmware signing and NVR policy
- [Hardware Validation](../../HardwareValidation.md) — Board acceptance criteria and CI checks
