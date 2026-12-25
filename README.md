# NEON-MDF — GTINX Microcontroller Development Framework

NEON-MDF is a modular, multi-architecture CMake/Ninja firmware development framework shipping **GT32U2086** (Arm Cortex-M0, up to 60 MHz, 512 KB internal Flash, 128 KB SRAM, 38-GPIO 80-QFN Base/Testchip, aligned to the `GT32U2086-TEST_0.1` board), with an extensible data-driven seam for additional Cortex-M (M0/M0+/M3/M4/M7/M23/M33) and RISC-V targets.

Each application is an independent CMake project. At configure time, the SDK generates build-local device headers, startup code, linker scripts, SVD, and image parameters from `mcu-description/devices/<TARGET>.yaml`, compiles selected HAL drivers and FreeRTOS, and packages BootROM v5 firmware images for UART programming.

[Environment Setup](guide/Setup.md) · [Your First Application](guide/FirstApp.md) · [Examples](examples/README.md) · [Documentation Index](guide/README.md)

## Features

- **Convention-based HAL drivers**: GPIO, CRM, SYSCSR, Flash, UART, I2C, SPI, DMA, ADC, TIM/PWM (shared TIM0 core), RTC, WDT, QSPI, CRC, TRNG, and AES — automatically resolved by family via `neon_mdf_driver_add_family_module()`, each managing its own CRM clock and reset in `init()`.
- **Multi-arch & target seams**: Portable `neon-mdf/arch/include/neon_arch.h`, `cmake/arch/{cortex-m,riscv}.cmake`, and target adapters (`cmake/targets/gt32u2086.cmake`).
- **YAML-driven device generation**: `neon-mdf/mcu-description/devices/GT32U2086.yaml` generates CMSIS headers, startup vectors, linker scripts, SVD, and `GT32U2086_image.cmake` per build directory for isolated `normal` and `xip` builds while preserving default in-tree reference snapshots.
- **Kconfig (`menuconfig` / `sdkconfig`)**: Select optional drivers (`CONFIG_NEON_MDF_DRIVER_*`) and application options in one unified menu.
- **Portable word-safe console**: Target-independent `printf`/`vprintf`/`puts`/`putchar`/`_write` backend over UART, plus UART flashing and serial monitor tools.
- **FreeRTOS integration**: Dynamic port mapping (`GCC_ARM_CM0` + `heap_4` on GT32U2086) with word-only SRAM support.
- **CLI & VS Code extension**: `neon-mdf/tools/neon_mdf.py` (`build`, `flash`, `monitor`, `menuconfig`, `clean`, `size`) and **NEON-MDF Tools** (`vscode-extension/`) for recursive presets, build type (`Debug`/`Release`) and profile (`normal`/`xip`) selection, incremental build, generic `flash`, monitor, `menuconfig`, clean & reconfigure, and debug attach.
- **Board-aligned examples**: Full bare-metal and FreeRTOS examples targeting `GT32U2086-TEST_0.1` (`CH343P` UART0, `M24256` EEPROM `@ 0x50`, `W25Q80DV` QSPI NOR, `KEY1=PF2`, `VR2=ADC_IN0`, JTAG-safe Group A LEDs), including `Watchdog_Reset`, `Clock_PLL_60MHz`, and `Standby_Wakeup`.

For hardware details, memory map, word-only SRAM rules, and BootROM formats, see the [GT32U2086 Target Overview](guide/targets/gt32u2086/Overview.md).

## Quick Start

### 1. Install Prerequisites

| Tool | Requirement |
|---|---|
| Git | Clone the SDK |
| Arm GNU Toolchain | `arm-none-eabi-gcc`, binutils, and newlib (`nano.specs`, `nosys.specs`) |
| CMake | **3.25 or later** |
| Ninja | Build generator |
| Python | **3.10 or later**, with `neon-mdf/tools/requirements.txt` |
| USB–UART adapter & GT32U2086 board | Required for flashing/running; not required for building |

Follow the [Setup Guide](guide/Setup.md) for Linux, macOS, or Windows, then verify:

```sh
arm-none-eabi-gcc --version
cmake --version
ninja --version
python3 --version
```

### 2. Clone and Prepare Python `.venv`

```sh
git clone https://github.com/ftel-cdc/neon_mdf.git
cd neon_mdf
python3 -m venv .venv
```

Activate `.venv` (`. .venv/bin/activate` on Linux/macOS; `.\.venv\Scripts\Activate.ps1` in PowerShell; `.venv\Scripts\activate.bat` in CMD), then install packages:

```sh
python -m pip install -r neon-mdf/tools/requirements.txt
```

### 3. Build an Example

```sh
cd examples/Printf_Log
cmake --preset GT32U2086
cmake --build --preset GT32U2086
```

This builds `build/GT32U2086/printf_log_image.bin` (128-byte BootROM header + payload).

### 4. Flash and Monitor over UART

On `GT32U2086-TEST_0.1`, connect the onboard `CH343P` USB–UART port (`UART0` pins 51/52) — or connect external adapter TX → board RX, adapter RX → board TX, and common GND — and close other serial monitors. Replace `/dev/ttyUSB0` with your port (`COM3` on Windows, `/dev/cu.usbserial-*` on macOS). Programming and monitor baud both default to **`115200`** (override via `NEON_MDF_SERIAL_BAUD` / `NEON_MDF_MONITOR_BAUD`).

Run on one line from `examples/Printf_Log/`:

```sh
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 cmake --build --preset GT32U2086 --target flash
```

1. Select **boot mode `100`** on the board.
2. Wait for `[WAIT] UART is ready`, then press **RESET**.
3. After `[PASS] Image transfer completed`, open the serial monitor:

```sh
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 cmake --build --preset GT32U2086 --target monitor
```

Legacy aliases `flash_uart_gt32u2086` and `serial_monitor` remain available. Or run build, flash, and monitor with `neon_mdf.py` (after `. neon-mdf/export.sh` from the repo root):

```sh
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" -p /dev/ttyUSB0 build flash monitor
```

Switch boot mode to **`000`** for subsequent resets. Press `Ctrl+C` to exit the monitor. See [GT32U2086 Boot & Flashing](guide/targets/gt32u2086/BootAndFlashing.md) for troubleshooting, and [Secure Boot](guide/targets/gt32u2086/SecureBoot.md) for ECDSA P-256 signing with an explicit `-DNEON_MDF_SIGNING_KEY`.

## Next Steps

| Goal | Guide |
|---|---|
| Explore all peripheral & RTOS examples | [Examples Index](examples/README.md) |
| Create your own bare-metal or FreeRTOS app | [Your First Application](guide/FirstApp.md) |
| Work in VS Code | [VS Code Guide](guide/VSCode.md) |
| Configure drivers and options | [MenuConfig](guide/MenuConfig.md) |
| Use FreeRTOS tasks and queues | [FreeRTOS Port](guide/FreeRTOSPort.md) |
| Sign internal Flash images (ECDSA P-256) | [Secure Boot](guide/targets/gt32u2086/SecureBoot.md) |
| Contribute drivers or inspect SDK internals | [Documentation Index](guide/README.md) |
