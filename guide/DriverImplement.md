# Driver Implementation Guide

NEON-MDF separates public HAL headers from family-specific register backends under `neon-mdf/components/driver/`:

```text
neon-mdf/components/driver/
├── CMakeLists.txt           # Builds neon_mdf_driver via neon_mdf_driver_add_family_module()
├── Kconfig                  # CONFIG_NEON_MDF_DRIVER_* options
├── neon.h                   # Optional umbrella header reading sdkconfig.h directly
├── neon_types.h             # neon_status_t, neon_field8_t, neon_field16_t
└── <peripheral>/
    ├── neon_<peripheral>.h  # Public HAL contract (standalone-includable)
    └── platform/
        └── <family>/
            └── neon_<peripheral>.c # Family backend (auto-discovered by convention)
```

There are no per-peripheral `CMakeLists.txt` files; `components/driver/CMakeLists.txt` uses `neon_mdf_driver_add_family_module()` (from `components/cmake/driver_helpers.cmake`) to resolve `<peripheral>/platform/<family>/neon_<peripheral>.c` automatically from `NEON_MDF_TARGET_FAMILY`.

## 1. Adding or Updating a Peripheral Driver

1. **Verify hardware registers**: Confirm base addresses, offsets, access types, and bitfields in `neon-mdf/mcu-description/devices/<TARGET>.yaml`. Update the YAML first if any register definition is missing or inaccurate.
2. **Design the public header (`neon_<peripheral>.h`)**:
   - Follow [CodingConvention.md](CodingConvention.md) (`NEON_<MODULE>_H` include guard, `extern "C"` after `#include`s, `snake_case` APIs, Doxygen comments).
   - Keep device instance aliases (e.g. `NEON_UART0`, `NEON_I2C0`) inside the module's public header rather than separate `*_device.h` headers.
   - Use `neon_status_t` for failable return values.
   - Use `uint32_t *` for all flag and small output parameters so the ABI stays word-safe on `NEON_WORD_ONLY_SRAM` targets.
   - Use `neon_field8_t` / `neon_field16_t` for narrow struct fields.
   - Provide `neon_<peripheral>_get_default_config()` where a configuration struct exists.
3. **Implement the backend (`platform/<family>/neon_<peripheral>.c`)**:
   - Enable the peripheral's CRM clock and release reset inside `init()` (or `set_config()` for handle-based drivers) so callers never manually enable CRM clocks.
   - Configure default SYSCSR pad/mux routes when `pin_config == AUTO` (saving and restoring prior bits on `deinit()`), and honor `KEEP`.
   - Use `neon_arch.h` (`neon_irq_save()` / `neon_irq_restore()`, `neon_dmb()`, `NEON_RAMFUNC`) instead of raw CMSIS or assembly.
   - When two HAL modules share a hardware block, factor ownership locking and shared register access into a family-private core (for example `tim/platform/gt32u2086/gt32u2086_tim_core.{h,c}` shared by `tim` and `pwm`).
4. **Wire CMake and Kconfig**:
   - Core/platform drivers (`crm`, `syscsr`, `gpio`) are always built when present for the active family.
   - Optional drivers (`flash`, `uart`, `i2c`, `crc`, `adc`, `dma`, `spi`, `pwm`, `tim`, `rtc`, `trng`, `aes`, `qspi`, `wdt`) are gated by `CONFIG_NEON_MDF_DRIVER_<MODULE>` in `components/driver/Kconfig`.
   - To add a new optional peripheral, add its `config NEON_MDF_DRIVER_<NAME>` to `components/driver/Kconfig`, add `<name>` to the `foreach` loop in `components/driver/CMakeLists.txt`, and add its conditional `#include` to `neon.h`:

```cmake
foreach(_p flash uart i2c crc adc dma spi pwm tim rtc trng aes qspi wdt)
  string(TOUPPER "${_p}" _p_upper)
  if(CONFIG_NEON_MDF_DRIVER_${_p_upper})
    neon_mdf_driver_add_family_module(TARGET neon_mdf_driver PERIPHERAL ${_p} REQUIRED)
  endif()
endforeach()
```

Enabling `CONFIG_NEON_MDF_DRIVER_UART` also builds the target-independent console (`components/console/neon_console.c`).

## 2. HAL API Design Patterns

NEON-MDF uses two driver patterns depending on whether runtime state/ownership tracking is required:

- **Handle-based (`uart`, `i2c`)**: Caller allocates `neon_<mod>_handle_t` (fields remain driver-owned). Lifecycle is `get_default_config()` → `init(&handle, INSTANCE)` → `set_config(&handle, &config)` → transfers → `deinit(&handle)`.
- **Instance-based (`dma`, `spi`, `qspi`, `adc`, `tim`, `pwm`, `rtc`, `trng`, `aes`, `crc`, `flash`, `wdt`, `gpio`)**: Caller passes the peripheral instance (`DMA0`, `SPI0`, `RTC`, etc.) directly to `init()`, operation functions, and `deinit()`.

### Reference HAL Patterns

- **Portable DMA (`neon_dma.h`)**: `neon_dma_init()` → `neon_dma_start_transfer(DMA0, &transfer)` using `neon_dma_transfer_t` → `neon_dma_wait_channel()` / `neon_dma_poll_channel()`, with `neon_dma_park_channel()` for safe channel disable.
- **I2C Timing & DMA (`neon_i2c.h`)**: Set `config.bus_speed_hz` for automatic timing calculation; use `neon_i2c_prepare_dma_transfer()`, `neon_i2c_trigger_start()`, `neon_i2c_wait_bus_idle()`.
- **UART DMA completion (`neon_uart.h`)**: `neon_uart_is_dma_complete()`.
- **Atomic RTC snapshot (`neon_rtc.h`)**: `neon_rtc_get_datetime()` prevents midnight-rollover skew.
- **TRNG self-test (`neon_trng.h`)**: `neon_trng_run_bist()`.

## 3. Mandatory Hardware Rules

- **Word-only SRAM**: On `NEON_WORD_ONLY_SRAM` targets, never emit sub-word SRAM accesses. Use `<string.h>` for normal RAM buffers (ensuring callers own complete aligned 32-bit words) and explicit `volatile uint32_t` reads/writes for MMIO.
- **Interrupt safety**: Preserve prior interrupt state via `neon_irq_save()` / `neon_irq_restore()` from `neon_arch.h`. Never perform blocking polling waits inside an ISR.
- **Polling budgets**: `timeout_polls` always counts polling iterations, never milliseconds. Document exact behavior for `timeout_polls == 0`.
- **Clock accuracy**: Compute divisors and timing from `SystemCoreClock` / CRM clock queries rather than assuming maximum rated silicon frequency.

## 4. Verification

1. Build examples with the driver enabled and verify link failure/size reduction when disabled via `sdkconfig`.
2. Run `python3 .github/scripts/validate_sdk.py` to check all examples, templates, images, and the word-only instruction audit.
3. Verify physical timing, interrupts, FIFOs, DMA handshakes, and timeout recovery on real hardware (see [HardwareValidation.md](HardwareValidation.md)).
