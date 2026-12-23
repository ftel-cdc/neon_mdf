# NEON-MDF Documentation

Start with the [README](../README.md) to set up your environment and run your first firmware, then use the guides below.

## Getting Started & Application Development

| Guide | Contents |
|---|---|
| [Environment Setup](Setup.md) | Linux/macOS/Windows toolchain, Python `.venv`, `NEON_MDF_PATH`, verification |
| [Your First Application](FirstApp.md) | Create bare-metal or FreeRTOS projects, configure clocks, build, flash, and monitor |
| [VS Code](VSCode.md) | Install NEON-MDF Tools, recursive presets, select target/port, build, flash, clean & reconfigure, monitor, debug |
| [Examples Index](../examples/README.md) | All standalone examples, shared helpers, and interactive terminal usage |
| [MenuConfig](MenuConfig.md) | Driver selection (`CONFIG_NEON_MDF_DRIVER_*`), FPGA clock option, and custom app Kconfig |
| [Console (`printf` / `_write`)](PrintfLogging.md) | Portable word-safe UART console, supported specifiers, and attach/detach APIs |
| [FreeRTOS Port](FreeRTOSPort.md) | Dynamic FreeRTOS port mapping, SRAM IRQ relay rules, heap/stack, and queues |
| [Debugging](Debugging.md) | Offline image/map inspection, UART diagnostics, and JTAG/OpenOCD attach status |
| [Hardware Validation](HardwareValidation.md) | Peripheral acceptance criteria, known limits, and automated CI checks |

## Target Guides — GT32U2086

| Guide | Contents |
|---|---|
| [GT32U2086 Overview](targets/gt32u2086/Overview.md) | Memory map, word-only SRAM contract (`NEON_WORD_ONLY_SRAM`), board clock, default pin routing, peripheral notes |
| [Boot Modes & Flashing](targets/gt32u2086/BootAndFlashing.md) | BootROM v5 modes (`000`/`100`/`101`/`111`), `normal`/`xip` images, UART flashing & monitor |
| [Secure Boot](targets/gt32u2086/SecureBoot.md) | ECDSA P-256 signing (`FU2-IMAGE-V1`), NVR policy, dev vs production keys |

## SDK Architecture & Contribution

| Guide | Contents |
|---|---|
| [Architecture](Architecture.md) | SDK layers, `neon_arch.h` & arch seams (`cortex-m.cmake`/`riscv.cmake`), target modules (`cmake/targets/`), CMake target graph, source walkthrough |
| [Build System](BuildSystem.md) | Shared presets, configure pipeline, `flash`/`monitor`/`menuconfig` targets, `neon_mdf.py` CLI |
| [Device YAML](DeviceYAML.md) | Per-device YAML schema, dynamic metadata loading, reference snapshots, and build-local generation |
| [Driver Implementation](DriverImplement.md) | Convention-based family backends (`neon_mdf_driver_add_family_module`), `neon_arch.h`, shared cores, and hardware rules |
| [Coding Convention](CodingConvention.md) | `.clang-format` rules, naming, include guards, `neon_status_t`, word-safe APIs, and templates |
