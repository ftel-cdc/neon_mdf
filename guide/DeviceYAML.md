# MCU Description in YAML (`mcu-description`)

Each supported MCU is defined in `neon-mdf/mcu-description/devices/<DEVICE>.yaml` (currently `GT32U2086.yaml`). `neon-mdf/mcu-description/tools/generate.py` validates the YAML and generates the CMSIS header, `mcu_device.h` alias, startup assembly, linker script, SVD, and image CMake fragment.

Reference schemas live in `neon-mdf/mcu-description/schema/`; executable validation lives in `neon-mdf/mcu-description/tools/mcu_desc/loader.py` and `memory_layout.py`.

## 1. Device and CPU Section

```yaml
device: GT32U2086
vendor: FPTTelecom
family: GT32U2086
arch: cortex-m0
cpu:
  core: cortex-m0
  revision: r0p0
  max_freq_hz: 60000000
  nvic_priority_bits: 2
  num_irq: 32
  vtor_supported: false
```

- `cmake/mcu_variants.cmake` reads `family`, `arch`, `cpu.core`, and `cpu.fpu_present` dynamically from `<TARGET>.yaml` to select the architecture CMake module (`arch/cortex-m.cmake` or `arch/riscv.cmake`), the target adapter (`cmake/targets/<family>.cmake`), the driver backend family, and the FreeRTOS port.
- `max_freq_hz` documents the CPU rating; runtime clocks are managed by `system_<DEVICE>.c` and board clock configuration.
- `cpu` fields drive CMSIS macros and NVIC vector table generation.

## 2. Memory Regions and Profiles

`memory` declares physical `flash`, `ram`, and `rom` regions (`name`, `kind`, `address`, `size`). `profile_param` maps named profiles (`normal`, `xip`) onto those physical regions without altering physical addresses:

- Each profile defines `flash` and `ram` mappings referencing a `region` and a non-overlapping `layout` list (`name`, `offset`, `size` or `remaining`, `usage`).
- Both mappings require an `application` entry with `usage: allocatable`.
- For GT32U2086, `image_header` (128 bytes in Flash) and `irq_relay` (first 4 KB of SRAM) are reserved for BootROM v5:

| Profile | Image Base | Vector Base | Application RAM |
|---|---|---|---|
| `normal` | `0x00020000` | `0x00020080` | `0x01001000`–`0x0101FFFF` |
| `xip` | `0x30000000` | `0x30000080` | `0x01001000`–`0x0101FFFF` |

## 3. Peripherals and Registers

Each peripheral entry defines `name`, `base`, `registers`, and optional `type` and `description`. Each register specifies `name`, `offset`, `size`, `access` (`ro`, `wo`, `rw`), `reset`, and optional `fields` / `aliases`. Instances sharing a `type` must have compatible register layouts.

```yaml
registers:
  - name: CTRL
    offset: 0x00
    size: 32
    access: rw
    reset: 0x00000000
    fields:
      - {name: ENABLE, bit_offset: 0, bit_width: 1}
```

`aliases` describe overlapping register views at one offset (for example, mode-dependent UART registers). Generated headers emit register structs, reserved padding, and bitfield masks/shifts.

## 4. Interrupts

Each entry in `interrupts` declares `number`, `name`, and `description`:

- `number` is the NVIC IRQ index (`0` to `cpu.num_irq - 1`).
- Vectors are placed at slot `16 + number` regardless of YAML ordering; undeclared slots remain reserved.
- Generates `<name>_IRQn` and weak `<name>_IRQHandler` symbols. Duplicates or out-of-range numbers fail validation.

## 5. Generated Outputs and Reference Snapshots

Tracked default-profile (`normal`) reference snapshots are preserved in the source tree:

- `neon-mdf/arch/CortexM/CMSIS/Device/GT32U2086/Include/GT32U2086.h`
- `neon-mdf/arch/CortexM/CMSIS/Device/GT32U2086/Include/mcu_device.h`
- `neon-mdf/arch/CortexM/CMSIS/Device/GT32U2086/Source/gcc/startup_GT32U2086.s`
- `neon-mdf/arch/CortexM/CMSIS/Device/GT32U2086/Source/gcc/linker/GT32U2086_FLASH.ld`
- `neon-mdf/mcu-description/generated/GT32U2086.svd`
- `neon-mdf/mcu-description/generated/GT32U2086_image.cmake`

During CMake configuration, `cmake/mcu_variants.cmake` invokes `generate.py --output-dir <build>/generated/<TARGET>` so each build directory owns isolated generated files (`include/<TARGET>.h`, `include/mcu_device.h`, `startup_<TARGET>.s`, `<TARGET>_FLASH.ld`, `<TARGET>.svd`, `GT32U2086_image.cmake`). This allows concurrent `normal` and `xip` builds without modifying tracked files.

## 6. Manual Generation and Verification

To run the generator manually from the repository root (defaults to `build/generated/<device>/<profile>`; pass `--output-dir` to override):

```sh
python3 neon-mdf/mcu-description/tools/generate.py --device GT32U2086 --profile normal
```

Then configure and build an application (for example `examples/Printf_Log`) to verify headers, startup, linker script, and image packaging. See [Build System](BuildSystem.md) and [GT32U2086 Overview](targets/gt32u2086/Overview.md).
