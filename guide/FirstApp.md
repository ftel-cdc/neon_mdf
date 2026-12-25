# Your First NEON-MDF Application

Complete [Environment Setup](Setup.md) and activate `.venv` before starting. You can scaffold a new project from VS Code or from a terminal using the SDK templates.

## 1. Create a Project

### From VS Code

Open the repository (or an existing example) and run **NEON-MDF: Create New App...** from the Command Palette. Enter a project name, choose **bare-metal** or **FreeRTOS**, and pick the destination folder. See [VS Code](VSCode.md).

### From a Terminal

Run this Python snippet from the repository root (using `.venv`) to create `examples/MyApp` from the bare-metal template (`neon-mdf/tools/templates/`):

```python
from pathlib import Path
import shutil

source = Path("neon-mdf/tools/templates")
destination = Path("examples/MyApp")
shutil.copytree(source, destination)
for path in destination.rglob("*"):
    if path.is_file():
        text = path.read_text(encoding="utf-8")
        text = text.replace("__APP_NAME__", "MyApp")
        text = text.replace("__NEON_MDF_RELATIVE_PATH__", "../../neon-mdf")
        path.write_text(text, encoding="utf-8")
```

For a FreeRTOS project, replace `neon-mdf/tools/templates` with `neon-mdf/tools/templates_freertos`. For a project stored outside the repository, replace `../../neon-mdf` with the relative path to `neon-mdf/` (or set `NEON_MDF_PATH`).

## 2. Project Layout

```text
MyApp/
├── CMakeLists.txt         # Project name, SDK include, and source list
├── CMakePresets.json      # Includes neon-mdf/cmake/presets/targets.json
├── Kconfig                # Optional application-specific Kconfig options
├── sdkconfig              # Saved Kconfig values (commit this; ignore build/)
├── Src/main.c             # Application entry point
└── Inc/FreeRTOSConfig.h   # FreeRTOS template only
```

A minimal `CMakeLists.txt` calls `project()` before including `project.cmake`:

```cmake
cmake_minimum_required(VERSION 3.25)
project(MyApp C ASM)

include($ENV{NEON_MDF_PATH}/tools/cmake/project.cmake)
neon_mdf_add_executable(MyApp Src/main.c)
```

Templates already include relative SDK path discovery fallback if `NEON_MDF_PATH` is not set. Add additional `.c` files to `neon_mdf_add_executable()` and include directories via `target_include_directories(MyApp PRIVATE Inc)`.

## 3. Configure Clock and Build

```sh
cd examples/MyApp
cmake --preset GT32U2086
cmake --build --preset GT32U2086
```

- **Board clock**: Templates default to `NEON_APP_FIXED_CLOCK_HZ=0` (CRM auto detection). For a fixed 10 MHz FPGA bitstream, configure with `cmake --preset GT32U2086 -DNEON_APP_FIXED_CLOCK_HZ=10000000`. See [GT32U2086 Overview](targets/gt32u2086/Overview.md#3-board-clock-configuration).
- **Console output**: `CONFIG_NEON_MDF_DRIVER_UART=y` is enabled by default, providing `printf()` over UART0.
- **Outputs**: `build/GT32U2086/MyApp_image.bin` (BootROM header + payload), `MyApp.bin` (raw payload), `MyApp` (ELF), and `MyApp.map` (linker map).

## 4. Flash and Monitor

```sh
# Flash via generic CMake target (select boot mode 100, then press RESET when prompted)
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 NEON_MDF_SERIAL_BAUD=115200 \
  cmake --build --preset GT32U2086 --target flash

# Open serial monitor (Ctrl+C to exit)
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 NEON_MDF_MONITOR_BAUD=115200 \
  cmake --build --preset GT32U2086 --target monitor
```

Legacy aliases `flash_uart_gt32u2086` and `serial_monitor` remain available. Or run build, flash, and monitor via `neon_mdf.py` (after sourcing `neon-mdf/export.sh`):

```sh
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" -p /dev/ttyUSB0 -b 115200 build flash-uart-gt32u2086 monitor
```

Available `neon_mdf.py` actions: `build`, `flash-uart-gt32u2086`, `monitor`, `menuconfig`, and `set-target` (plus `--version` and `--monitor-baud`).

The template prints `MyApp is running` over UART0. Switch boot mode to **`000`** for subsequent resets.

> **Bare-metal interrupt note:** BootROM v5 hands off with `PRIMASK = 1`. After configuring peripherals and NVIC in bare-metal apps, call `__enable_irq()` explicitly. FreeRTOS apps unmask interrupts automatically when `vTaskStartScheduler()` runs (see [FreeRTOS Port](FreeRTOSPort.md)).
