# GT32U2086 Target Overview

The target name, CMake preset, and device macro are `GT32U2086` (Arm Cortex-M0, up to 60 MHz, 512 KB internal Flash, 128 KB SRAM). All GT32U2086 applications target the RTL BootROM v5 contract; there is no legacy raw-slot build.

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

GT32U2086 SRAM requires **aligned 32-bit word accesses** (`NEON_WORD_ONLY_SRAM` is defined by `neon-mdf/cmake/targets/gt32u2086.cmake`). Sub-word loads or stores (`ldrb`/`strb`/`ldrh`/`strh`) to SRAM cause hardware faults or data corruption.

The GT32U2086 target adapter enforces this policy across the firmware, drivers, and FreeRTOS:

- **Compiler policy**: `Debug` builds add `-O2` alongside `-g` (preventing unoptimized stack-spilled byte accesses); `Release` builds keep `-O3 -DNDEBUG`. Both apply `-fno-short-enums -fno-builtin -fno-tree-switch-conversion`.
- **Word-only C runtime**: `arch/CortexM/CMSIS/Device/GT32U2086/Source/gt32u2086_runtime.c` (backed by private `arch/CortexM/CMSIS/Device/GT32U2086/Source/gt32u2086_memory.h`) provides word-only implementations of `memcpy`, `memmove`, `memset`, `memcmp`, `memchr`, `strlen`, `strcmp`, `strncmp`, `strcpy`, `strncpy`, `strcat`, `strncat`, `strchr`, `strrchr`, `strstr`, `strspn`, `strcspn`, `strpbrk`, and `__clzsi2` (forced before `libgcc` via `-u,__clzsi2`).
- **Buffer ownership rule**: Every byte/string buffer in SRAM must own the complete aligned 32-bit words covering its bytes and NUL terminator (for example, allocate `uint32_t storage[16]` and pass `(char *)storage`).
- **HAL ABI rule**: Narrow struct fields use `neon_field8_t`/`neon_field16_t` (32-bit under `#if defined(NEON_WORD_ONLY_SRAM)`), and HAL flag/small output parameters use `uint32_t *`.
- **MMIO rule**: Always access peripheral registers with explicit `volatile uint32_t` loads/stores (or HAL APIs). Never pass MMIO addresses or active DMA buffers to `<string.h>` routines.
- **Rebuild after ABI changes**: Always rebuild all objects (including FreeRTOS) when switching targets or modifying shared headers.

## 3. Board Clock Configuration

GT32U2086 silicon supports up to 60 MHz, while FPGA bitstreams commonly supply a fixed external clock (typically 10 MHz). An incorrect `SystemCoreClock` breaks UART baud rates, I2C/SPI/QSPI clocks, timer periods, and the FreeRTOS tick.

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

## 4. Pin Routing and Storage Reservations

UART, I2C, SPI, QSPI, and PWM drivers automatically configure their default SYSCSR pad/mux routes (`PIN_CONFIG_AUTO`, the zero default) and restore the saved snapshot on `deinit()`. Use `PIN_CONFIG_KEEP` when board code manages pin routing.

| Peripheral | Default Package Pins (`AUTO`) | Notes |
|---|---|---|
| `UART0` | TX=50, RX=51 | Default console (19200 baud, 8N1) |
| `UART1` | TX=58, RX=59 | |
| `UART2` | TX=12, RX=13 | Releases and restores JTAG mux automatically |
| `UART3` | TX=24, RX=25 | |
| `UART4` | TX=26, RX=48 | Shares pin 48 with TIM0 PWM |
| `I2C0` | SDA=18, SCL=19 | Open-drain; requires external pull-up resistors |
| `SPI0` | SCK=60, MISO=61, MOSI=62, SS0=63 | `SLAVE_SELECT_NONE` leaves external GPIO CS untouched |
| `SPI1` | SCK=20, MISO=21, MOSI=22, SS0=23 | SS1..SS3 require `KEEP` (`AUTO` returns `NEON_NOT_MAPPED`) |
| `QSPI` | SCK=68, CS0=72, D0=71, D1=70, D2=69, D3=64 | SS1 requires `KEEP` |
| `PWM` (TIM0) | PWM_T0=48 (PB6); PWM0/1=73/74 | TIM0 CH1 requires `KEEP`; TIM0 CH0/CH1 ownership is locked with `neon_tim` |

Default package pin numbers do not define FPGA/PMOD header wiring — always verify against your board schematic. Drivers sharing a physical pin must be deinitialized before another driver claims it.

### Destructive Example Storage Reservations

- **Internal Flash (`Flash_Read_Write`)**: Reserves scratch sector `0x0009FE00`–`0x0009FFFF`.
- **External QSPI NOR (`QSPI_Flash_Read_Write`, `QSPI_XIP_Read`)**: Default scratch sector `0x0003C000`–`0x0003CFFF` on external NOR (both examples execute from internal Flash under profile `normal`).

## 5. Peripheral Contracts and Hardware Notes

All peripheral drivers automatically enable their CRM clock and release reset during `init()` / `set_config()`.

- **UART (`neon_uart.h`)**:
  - Polling TX returns once bytes are queued in THR (`LSR[5] THRF=0`); call `neon_uart_wait_tx_complete()` (`LSR[6] TEMT`) before resetting, changing baud, or switching pins.
  - `neon_uart_try_receive()` is ISR-safe even while polling TX is active; do not mix ISR RX with polling RX.
  - `neon_uart_is_dma_complete()` checks the UART hardware DMA transfer-done flag.
  - In manual-clear interrupt mode, read `neon_uart_get_interrupt_id()` once (reading `IIR` acknowledges the interrupt); check `NEON_UART_INTERRUPT_ID_NONE`.
  - Hardware RTS/CTS requires `NEON_UART_PIN_CONFIG_KEEP`. 5-bit data with 2 stop bits is rejected (hardware generates 1.5 stop bits).
- **I2C (`neon_i2c.h`)**:
  - Addresses are unshifted 7-bit or 10-bit values. Set `config.bus_speed_hz` (with `timing.scl_low_count == 0`) to auto-calculate timing from the current clock, or call `neon_i2c_calculate_timing()`.
  - Master DMA helper flow: `neon_i2c_prepare_dma_transfer()` → start DMAC channel → `neon_i2c_trigger_start()` → poll completion → `neon_i2c_generate_stop()` / `neon_i2c_wait_bus_idle()`.
  - On bus fault (`NEON_I2C_STATE_FAULT`), fix the bus, quiesce DMA, and call `neon_i2c_set_config()` to recover.
- **DMA (`neon_dma.h`)**:
  - Native 8-channel 32-bit word DMA controller (`DMA0`, `DMA1`). Source/destination must be 4-byte aligned; `byte_count` must be a multiple of 4 up to `NEON_DMA_MAX_TRANSFER_SIZE` (1020 bytes).
  - Call `neon_dma_init()` before use, `neon_dma_start_transfer()` with a portable `neon_dma_transfer_t` descriptor (or `neon_dma_start_channel()` for raw register control), `neon_dma_wait_channel()` / `neon_dma_poll_channel()`, and `neon_dma_park_channel()` to disable a channel without aborting already-accepted AXI transactions. `timeout_polls == 0` performs a single completion check.
- **SPI (`neon_spi.h`)**:
  - Follows DTI SPI rev1.1 register offsets (`TX=0x00`, `CTRL=0x04`, `FIFO=0x18`, `RX=0x30`, `STT=0x38`). Supports legacy 8/16/24/32-bit master and 8-bit slave polling plus one-shot DMA.
  - Defaults to 10 SCK cycles inter-byte pause (`NEON_SPI_GT32U2086_B2B_SCK_CYCLES`), adjustable via `timing.between_frames_unit`.
- **QSPI (`neon_qspi.h`)**:
  - SDR mode 0/3, Single/Dual/Quad phases, 1–4-byte addresses, alternate bytes, and memory-mapped XIP window (`neon_qspi_enable_memory_mapped()`). Flash commands (WREN, erase, program, WIP polling, QE) belong to the caller (see `QSPI_Flash_Read_Write` and `QSPI_XIP_Read`).
  - Code and constants must not execute from QSPI while configuring or aborting QSPI. Automatic status polling, DDR, and DMA are not implemented.
- **TIM & PWM (`neon_tim.h`, `neon_pwm.h`, `gt32u2086_tim_core.h`)**:
  - `TIM0` channels are guarded by `gt32u2086_tim_core` so `neon_tim` and `neon_pwm` cannot collide on the same channel.
  - Hardware `STT_CH0` (`0x4C`) and `STT_CH1` (`0x50`) are read-only live status bits; `neon_tim_clear_flag()` and `neon_pwm_clear_flags()` return `NEON_NOT_SUPPORTED`.
- **ADC (`neon_adc.h`), CRC (`neon_crc.h`), RTC (`neon_rtc.h`), TRNG (`neon_trng.h`), AES (`neon_aes.h`), WDT (`neon_wdt.h`)**:
  - `neon_adc_read_samples()` writes 12-bit samples into `uint32_t *` slots.
  - `neon_crc_calculate()` operates on 32-bit words and writes the 8-bit CRC into `uint32_t *`.
  - `neon_rtc_get_datetime()` reads date and time atomically across midnight rollovers; years cover 1–9999 with leap-year validation.
  - `neon_trng_run_bist()` executes the digital LFSR built-in self-test.
  - `neon_aes` supports ECB/CBC/CTR polling (serialize access to the singleton engine across tasks).
  - Security records live in internal Flash NVR (accessed via `neon_flash`); there is no eFuse/OTP peripheral on GT32U2086.

## Related Guides

- [Boot Modes and Flashing](BootAndFlashing.md) — BootROM v5 modes, image formats, UART flashing, and monitor
- [Secure Boot](SecureBoot.md) — ECDSA P-256 firmware signing and NVR policy
- [Hardware Validation](../../HardwareValidation.md) — Board acceptance criteria and CI checks
