# NEON-MDF Build System

Each NEON-MDF application is an independent CMake project configured with Ninja and the Arm GNU Toolchain. Applications include `neon-mdf/cmake/presets/targets.json` from their `CMakePresets.json` to inherit shared device presets (such as `GT32U2086`, which outputs to `build/GT32U2086`).

## 1. Configure Pipeline

When you run `cmake --preset <TARGET>` inside an application directory:

1. `project(<name> C ASM)` activates the preset's cross-compiler toolchain (`neon-mdf/cmake/toolchain/arm-none-eabi.cmake`).
2. `neon-mdf/tools/cmake/project.cmake` resolves `NEON_MDF_PATH` and `NEON_MDF_TARGET`, adds the SDK via `add_subdirectory(${NEON_MDF_PATH} neon-mdf-build)`, and includes the active target module (`cmake/targets/<family>.cmake`).
3. `neon-mdf/cmake/mcu_variants.cmake` runs `mcu-description/tools/generate.py --device <TARGET> --profile ${NEON_MDF_PROFILE} --output-dir <build>/generated/<TARGET>`, reads `family`/`arch`/`core`/`fpu_present` dynamically from `mcu-description/devices/<TARGET>.yaml`, creates `neon_mdf_device_<TARGET>`, applies `cmake/arch/cortex-m.cmake` (or `cmake/arch/riscv.cmake`), and invokes `neon_mdf_target_configure_device()`.
4. `neon-mdf/cmake/kconfig.cmake` runs `tools/kconfig/gen_config_header.py` to generate `<build>/config/sdkconfig.h` and `sdkconfig.cmake`.
5. `components/driver/CMakeLists.txt` adds enabled backends automatically via `neon_mdf_driver_add_family_module()`, and `components/console` adds `neon_console.c` when `CONFIG_NEON_MDF_DRIVER_UART` is enabled.
6. The application calls `neon_mdf_add_executable()` (and optionally `neon_mdf_add_freertos()`).

CMake registers `CMAKE_CONFIGURE_DEPENDS` on `<TARGET>.yaml`, generator scripts, `sdkconfig`, and all sourced Kconfig files, so edits trigger automatic reconfiguration on the next build.

## 2. Build Types, Linking, and Packaging

- `neon_mdf_add_executable()` links `<app>` against `neon_mdf_driver`, `neon_mdf_device_<TARGET>`, and `libgcc` with `-nostdlib`, the generated linker script (`<build>/generated/<TARGET>/<TARGET>_FLASH.ld`), and `-Wl,-Map=...`.
- For GT32U2086 (`cmake/targets/gt32u2086.cmake`):
  - Defines `GT32U2086` and `NEON_WORD_ONLY_SRAM`.
  - `Debug` builds add `-O2` alongside `-g` to avoid stack-spilled narrow SRAM loads/stores; `Release` preserves `-O3 -DNDEBUG`. Both apply `-fno-short-enums -fno-builtin -fno-tree-switch-conversion`.
  - `neon_mdf_target_link_executable()` forces `-u,__clzsi2` so the word-only runtime helper is resolved before `libgcc`.
  - `neon_mdf_target_package_executable()` invokes `cmake/gt32u2086_image.cmake`, running `objcopy`, `size`, and `tools/gt32u2086_image.py` (plus `tools/gt32u2086_secure_image.py` when `-DNEON_MDF_SECURE_BOOT=ON`).

| Output Artifact | Purpose |
|---|---|
| `<app>` | ELF executable with debug symbols |
| `<app>.map` | Linker memory map |
| `<app>.bin` (or `<app>_xip.bin`) | Raw vector table + code/data payload |
| `<app>_image.bin` (or `<app>_image_xip.bin`) | 128-byte BootROM header + payload |
| `<app>_image_signed.bin` | ECDSA P-256 signed BootROM image (`NEON_MDF_SECURE_BOOT=ON`) |

## 3. Common CMake Targets

Run from the application directory:

```sh
cmake --preset GT32U2086                             # Configure
cmake --build --preset GT32U2086                     # Build & package firmware
cmake --build --preset GT32U2086 --target menuconfig # Interactive Kconfig UI
cmake --build --preset GT32U2086 --target flash      # Build & program over UART
cmake --build --preset GT32U2086 --target monitor    # Open serial monitor
```

Target aliases: `flash_uart_gt32u2086` (legacy alias for `flash`), `<app>_flash_uart_gt32u2086` (select a specific image in multi-executable projects), and `serial_monitor` (legacy alias for `monitor`).

Serial settings (`NEON_MDF_SERIAL_PORT`, `NEON_MDF_SERIAL_BAUD`, `NEON_MDF_MONITOR_BAUD`, `NEON_MDF_UART_BYTE_GAP_MS`, `NEON_MDF_UART_LOG`) are read at **execution time** via `cmake -E env`; changing them never requires reconfiguring CMake.

## 4. `neon_mdf.py` CLI

`neon-mdf/tools/neon_mdf.py` wraps CMake build, flash, monitor, menuconfig, clean, and ELF size inspection from an application directory (recursively discovering presets from `CMakePresets.json` and its `include` fragments such as `cmake/presets/targets.json`; both programming and monitor baud default to `115200`):

```sh
# From an application directory (with NEON_MDF_PATH set):
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" --version
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" -t GT32U2086 set-target
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" build size
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" -p /dev/ttyUSB0 build flash monitor
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" menuconfig
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" clean
```

Available actions: `build`, `flash`, `flash-uart-gt32u2086` (legacy alias), `monitor`, `menuconfig`, `clean`, `size`, and `set-target`.

## 5. Concurrent Profiles and Fresh Reconfiguration

Because CMake generates device files into `<build>/generated/<TARGET>/`, separate profiles can be built concurrently in separate build directories without modifying tracked source-tree snapshots:

```sh
cmake --preset GT32U2086 -B build/GT32U2086-xip -DNEON_MDF_PROFILE=xip
cmake --build build/GT32U2086-xip
```

Use `cmake --preset GT32U2086 --fresh` after switching toolchains, Python interpreters, or repository checkout paths.

## Related Guides

- [Architecture](Architecture.md) — Target dependency graph and layers
- [MenuConfig](MenuConfig.md) — Kconfig options and `sdkconfig`
- [GT32U2086 Boot & Flashing](targets/gt32u2086/BootAndFlashing.md) — BootROM image formats and UART programming
- [Hardware Validation](HardwareValidation.md#3-automated-checks) — Automated SDK CI checks
