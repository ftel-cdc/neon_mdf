# NEON-MDF Architecture

NEON-MDF is a modular, multi-architecture microcontroller development framework currently shipping **GT32U2086** (Arm Cortex-M0), with a clean data-driven seam for additional Cortex-M (M0/M0+/M3/M4/M7/M23/M33) and RISC-V targets. Each application is an independent CMake project that pulls in the SDK as a subdirectory; never configure `neon-mdf/` standalone.

## 1. System Layers

```text
Application (Src/, Inc/, Kconfig, sdkconfig, CMakeLists.txt, CMakePresets.json)
        │
        ├── HAL Drivers (components/driver/)  +  Portable Console (components/console/)
        ├── FreeRTOS (optional, cmake/freertos.cmake + rtos/FreeRTOS-Kernel/)
        │
        ▼
Architecture Seam (arch/include/neon_arch.h + cmake/arch/{cortex-m,riscv}.cmake)
        │
        ▼
Target Adapter & Device Layer (cmake/targets/<family>.cmake + neon_mdf_device_<TARGET>)
  ├── Build-local generated files (build/<TARGET>/generated/<TARGET>/)
  │     <TARGET>.h, mcu_device.h, startup_<TARGET>.s, <TARGET>_FLASH.ld, SVD, image fragment
  └── Hand-written target runtime (arch/CortexM/CMSIS/Device/<TARGET>/Source/)
        │
        ▼
Hardware / BootROM
```

## 2. Repository Layout

| Path | Responsibility |
|---|---|
| `neon-mdf/mcu-description/devices/<TARGET>.yaml` | Per-device memory map, registers, IRQs, and `normal`/`xip` profiles |
| `neon-mdf/mcu-description/tools/` | YAML loader/validator and code-generation backend (`generate.py`) |
| `neon-mdf/mcu-description/generated/` | Tracked reference snapshots of `GT32U2086.svd` and `GT32U2086_image.cmake` |
| `neon-mdf/arch/include/neon_arch.h` | Portable CPU primitives (`neon_irq_save/restore`, barriers, `NEON_RAMFUNC`, `NEON_NORETURN`) across Cortex-M and RISC-V |
| `neon-mdf/arch/CortexM/CMSIS/CMSIS_5/` | Vendored CMSIS-Core subset (`core_cm0.h` and compiler headers) |
| `neon-mdf/arch/CortexM/CMSIS/Device/GT32U2086/` | Hand-written `system_GT32U2086.{c,h}`, `gt32u2086_runtime.c`, `gt32u2086_memory.h`, plus tracked reference snapshots (`Include/GT32U2086.h`, `Include/mcu_device.h`, `Source/gcc/startup_GT32U2086.s`, `Source/gcc/linker/GT32U2086_FLASH.ld`) |
| `neon-mdf/components/driver/` | Public HAL headers (`neon_<mod>.h`), convention-resolved family backends (`platform/<family>/neon_<mod>.c`), `neon.h`, `neon_types.h` |
| `neon-mdf/components/console/` | Target-independent `printf`/`vprintf`/`puts`/`putchar`/`_write` UART console (`neon_console.{h,c}`) |
| `neon-mdf/cmake/` | Toolchain, `mcu_variants.cmake`, arch seams (`arch/cortex-m.cmake`, `arch/riscv.cmake`), target adapters (`targets/gt32u2086.cmake`), `kconfig.cmake`, `freertos.cmake`, image/flash helpers, shared presets (`presets/targets.json`) |
| `neon-mdf/tools/` | `neon_mdf.py` CLI, GT32U2086 image/signing/UART flashing tools, and application templates |
| `neon-mdf/rtos/` | Vendored FreeRTOS-Kernel subset (`GCC_ARM_CM0`, `heap_4`) |
| `examples/` | Self-contained firmware applications |
| `vscode-extension/` | VS Code extension for project creation, build, flash, monitor, `menuconfig`, clean & reconfigure, and debug |
| `guide/` | SDK and target documentation |

## 3. Device Description and Build-Local Generation

`neon-mdf/mcu-description/devices/<TARGET>.yaml` defines each MCU's core, registers, interrupts, physical memory, and build profiles. While tracked default-profile reference snapshots exist in the source tree (`Device/GT32U2086/` and `mcu-description/generated/`), CMake runs `mcu-description/tools/generate.py --output-dir <build>/generated/<TARGET>` at configure time so every build directory owns isolated generated files:

- `include/<TARGET>.h` and `include/mcu_device.h`
- `startup_<TARGET>.s`
- `<TARGET>_FLASH.ld`
- `<TARGET>.svd`
- `GT32U2086_image.cmake` (for GT32U2086)

`cmake/mcu_variants.cmake` also reads `family`, `arch`, `cpu.core`, and `cpu.fpu_present` dynamically from `<TARGET>.yaml` so adding a new device requires no hardcoded target lists. Concurrent `normal` and `xip` builds in separate directories never collide or touch tracked files. See [DeviceYAML](DeviceYAML.md).

## 4. Architecture Seam and Target Isolation

- **`neon-mdf/arch/include/neon_arch.h`** provides portable always-inline primitives for interrupt masking (`neon_irq_save()`, `neon_irq_restore()`), memory/instruction barriers (`neon_dmb()`, `neon_dsb()`, `neon_isb()`, `neon_nop()`, `neon_wfi()`), and attributes (`NEON_RAMFUNC`, `NEON_RAMFUNC_SECTION`, `NEON_NORETURN`, `NEON_FORCE_INLINE`) across Cortex-M (`PRIMASK`/CMSIS) and RISC-V (`mstatus.MIE`/fence).
- **`neon-mdf/cmake/arch/cortex-m.cmake`** applies `-mcpu`, `-mthumb`, and soft/hard FPU flags for Cortex-M0, M0+, M3, M4, M7, M23, and M33.
- **`neon-mdf/cmake/arch/riscv.cmake`** provides `-march`/`-mabi` compiler and linker flags for RISC-V targets.
- **`neon-mdf/cmake/targets/gt32u2086.cmake`** isolates all GT32U2086-specific policy:
  - Adds hand-written `system_GT32U2086.c` and `gt32u2086_runtime.c`.
  - Defines `GT32U2086` and `NEON_WORD_ONLY_SRAM`.
  - Enforces word-only SRAM compiler options (`Debug` adds `-O2` alongside `-g`; `Release` keeps `-O3 -DNDEBUG`; both add `-fno-short-enums -fno-builtin -fno-tree-switch-conversion`).
  - Hooks linking (`-u,__clzsi2` before `libgcc`) and post-build BootROM image packaging + flash/monitor custom targets.

## 5. CMake Target Dependency Graph

```text
<app> (registered via neon_mdf_add_executable)
 ├── neon_mdf_driver
 │    ├── neon_mdf_device_<TARGET>
 │    └── neon_mdf_kconfig
 ├── neon_mdf_device_<TARGET> + gcc
 └── freertos_kernel (optional, via neon_mdf_add_freertos)
      ├── freertos_kernel_include → freertos_config → neon_mdf_device_<TARGET>
      ├── freertos_kernel_port_headers
      └── freertos_kernel_port (OBJECT)
```

| CMake Target | Provides |
|---|---|
| `neon_mdf_device_<TARGET>` | Generated startup assembly, target adapter sources (`system_GT32U2086.c`, `gt32u2086_runtime.c`), CMSIS & generated includes, `arch/include`, arch & target compile flags |
| `neon_mdf_kconfig` | Include path for build-local `config/sdkconfig.h` |
| `neon_mdf_driver` | Convention-resolved peripheral backends (`components/driver/`) and portable console (`components/console/neon_console.c` when `CONFIG_NEON_MDF_DRIVER_UART=y`) |
| `freertos_config` | Application `Inc/FreeRTOSConfig.h` linked to `neon_mdf_device_<TARGET>` so the kernel inherits target flags |
| `freertos_kernel` | FreeRTOS kernel, `heap_4`, and port selected dynamically from `NEON_MDF_TARGET_CORE` / `NEON_MDF_TARGET_ARCH_FAMILY` |

Host custom targets (`flash`, `monitor`, `menuconfig`, plus GT32U2086 aliases `flash_uart_gt32u2086`, `<app>_flash_uart_gt32u2086`, `serial_monitor`) are attached automatically and are not firmware libraries.

## 6. Convention-Based Drivers, Shared Cores, and Console

- **Zero-boilerplate driver dispatch**: `components/driver/CMakeLists.txt` calls `neon_mdf_driver_add_family_module()` (from `components/cmake/driver_helpers.cmake`) to resolve `<peripheral>/platform/<family>/neon_<peripheral>.c` automatically from `NEON_MDF_TARGET_FAMILY` — no per-peripheral `CMakeLists.txt` files are required.
- **Direct Kconfig umbrella header (`neon.h`)**: Reads `CONFIG_NEON_MDF_DRIVER_*` directly from `sdkconfig.h` without an intermediate target configuration header.
- **Self-contained initialization**: Peripheral drivers enable their CRM clock and release reset inside `init()` (or `set_config()` for handle-based drivers) so applications do not manually toggle CRM clocks.
- **Shared peripheral cores**: `tim/platform/gt32u2086/gt32u2086_tim_core.{h,c}` coordinates TIM0 channel ownership and register access between `neon_tim` and `neon_pwm`.
- **Target-independent console**: `components/console/neon_console.c` implements a word-safe `printf`/`vprintf`/`puts`/`putchar` formatter and `_write` hook purely on top of `neon_uart` and `neon_arch.h`.

## 7. Source Walkthrough

Use a compact example such as `examples/Printf_Log` or `examples/GPIO_Input_Output` to trace the full stack:

1. **Reset to `main`**:
   - Generated `build/<TARGET>/generated/<TARGET>/startup_<TARGET>.s` provides the vector table and `Reset_Handler`, copies `.data`, zeroes `.bss`, and calls `SystemInit()` then `main()`.
   - `arch/CortexM/CMSIS/Device/GT32U2086/Source/system_GT32U2086.c` configures clocks and updates `SystemCoreClock` (honoring `GT32U2086_FPGA_FIXED_CLOCK_HZ` when defined).
   - `gt32u2086_runtime.c` supplies word-only `<string.h>` and `__clzsi2` routines backed by private `arch/CortexM/CMSIS/Device/GT32U2086/Source/gt32u2086_memory.h`.
2. **Application to hardware**:
   - `examples/<App>/Src/main.c` initializes application logic (or starts the `gt32u2086:>> ` UART prompt) and calls HAL APIs.
   - Public contracts live in `neon-mdf/components/driver/<peripheral>/neon_<peripheral>.h`.
   - Register, clock, reset, and pinmux implementations live in `platform/<family>/neon_<peripheral>.c`.
   - Register offsets and bitfields trace directly back to `neon-mdf/mcu-description/devices/<TARGET>.yaml`.
3. **Build to flashing**:
   - `tools/cmake/project.cmake` → `neon-mdf/CMakeLists.txt` → `cmake/mcu_variants.cmake` → `mcu-description/tools/generate.py` → `cmake/kconfig.cmake` → `cmake/targets/gt32u2086.cmake` → `cmake/gt32u2086_image.cmake` → `tools/gt32u2086_image.py` → `cmake/gt32u2086_flash.cmake` → `tools/gt32u2086_flash.py` / `tools/gt32u2086_uart.py`.

## Related Guides

- [Build System](BuildSystem.md) — CMake presets, targets, and CLI usage
- [Device YAML](DeviceYAML.md) — Hardware description schema and code generation
- [Driver Implementation](DriverImplement.md) — Writing and testing HAL drivers
- [GT32U2086 Overview](targets/gt32u2086/Overview.md) — Memory map, word-only SRAM, clocks, and peripheral notes
