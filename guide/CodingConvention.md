# NEON-MDF Coding Convention

This document defines source layout, naming, formatting, Doxygen, and HAL API design rules for all hand-written C code in NEON-MDF (`neon-mdf/`, templates, and `examples/`).

Third-party vendored sources (`neon-mdf/rtos/FreeRTOS-Kernel/`, `neon-mdf/arch/CortexM/CMSIS/CMSIS_5/`), build directories (`**/build/**`), and generated device outputs (`neon-mdf/arch/**/Device/**/Include/**`, `neon-mdf/arch/**/Device/**/Source/gcc/**`) are excluded from batch reformatting by `.clang-format-ignore`.

## 1. Formatting (`.clang-format`)

The repository root `.clang-format` file is the authoritative style specification:

| Rule | Setting |
|---|---|
| Base style | `LLVM` |
| Indentation | 4 spaces (`UseTab: Never`, `IndentWidth: 4`, `ContinuationIndentWidth: 4`) |
| Braces | K&R / attached opening brace (`BreakBeforeBraces: Attach`) |
| Mandatory braces | Always use `{ ... }` for every `if`, `else`, `for`, and `while` (`InsertBraces: true`) |
| Single-line control/blocks | Disallowed (`AllowShortIfStatementsOnASingleLine: Never`, `AllowShortLoopsOnASingleLine: false`, `AllowShortBlocksOnASingleLine: Never`, `AllowShortFunctionsOnASingleLine: None`) |
| Line length | `ColumnLimit: 120` |
| Switch labels | Indented one level (`IndentCaseLabels: true`) |
| Include ordering | Preserved as written (`SortIncludes: Never`) |
| Definition spacing | Blank line between definition blocks (`SeparateDefinitionBlocks: Always`) |

## 2. Directory and File Layout

Use lowercase `snake_case` for all hand-written SDK filenames. Existing example directory names (such as `UART_RX_Interrupt` and `CRC_Known_Vector`) retain their established names.

| Artifact | Path / Pattern |
|---|---|
| Portable CPU primitives | `neon-mdf/arch/include/neon_arch.h` |
| Optional umbrella header | `neon-mdf/components/driver/neon.h` |
| Common status & ABI types | `neon-mdf/components/driver/neon_types.h` |
| Public HAL header | `neon-mdf/components/driver/<module>/neon_<module>.h` |
| Target HAL backend | `neon-mdf/components/driver/<module>/platform/<family>/neon_<module>.c` |
| Target-private helper | `neon-mdf/components/driver/<module>/platform/<family>/<family>_<name>.{h,c}` |
| GT32U2086 private word-memory helper | `neon-mdf/arch/CortexM/CMSIS/Device/GT32U2086/Source/gt32u2086_memory.h` |
| Portable console | `neon-mdf/components/console/neon_console.{h,c}` |
| Example entry points | Self-contained `examples/<App>/Src/main.c` + module sources under `Src/` |

Driver backends are discovered automatically by convention (`<module>/platform/<family>/neon_<module>.c`) via `neon_mdf_driver_add_family_module()` in `neon-mdf/components/driver/CMakeLists.txt`; never `#include` a `.c` file.

## 3. Naming Rules

Use lowercase `snake_case` for functions, variables, fields, parameters, and file names. Do **not** use Hungarian prefixes (`p_`, `u32`, `b`, `sz`) or uppercase mode suffixes (`_IT`, `_DMA`) in new identifiers; use plain `snake_case` names such as `config`, `count`, `neon_dma_start_transfer()`, or `neon_i2c_prepare_dma_transfer()`.

| Item | Pattern | Example |
|---|---|---|
| Public HAL function | `neon_<module>_<action>()` | `neon_uart_transmit()`, `neon_dma_start_transfer()` |
| Private `static` function | `<module>_<action>()` (no `static_` prefix) | `uart_wait_tx_ready()` |
| Platform-private shared function | `<family>_<module>_<action>()` | `gt32u2086_tim0_claim()` |
| Handle type | `neon_<module>_handle_t` | `neon_uart_handle_t` |
| Configuration type | `neon_<module>_config_t` | `neon_i2c_config_t` |
| Other public struct/enum | `neon_<module>_<name>_t` | `neon_dma_transfer_t`, `neon_uart_state_t` |
| Named struct tag (when needed) | `neon_<module>_<name>_s` | `struct neon_uart_handle_s` |
| Cross-module type | `neon_<name>_t` | `neon_status_t`, `neon_field8_t`, `neon_field16_t` |
| Callback typedef | `neon_<module>_<event>_callback_t` | `neon_uart_event_callback_t` |
| Public macro / enum value | `NEON_<MODULE>_<NAME>` | `NEON_UART_STATE_READY`, `NEON_I2C_FIFO_DEPTH` |
| Private macro | `<MODULE>_<NAME>` | `UART_CONTEXT_PIN_AUTO` |
| Parameter / local / field | `snake_case` with unit when helpful | `baud_rate`, `bus_speed_hz`, `timeout_polls` |
| Header include guard | `NEON_<MODULE>_H` (no leading underscores) | `NEON_ARCH_H`, `NEON_H` |

Platform/CMSIS contracts keep their upstream names: device register structs (`UART_TypeDef`), `SystemInit`, `SystemCoreClock`, startup/ISR symbols (`USART0_IRQHandler`), syscall hooks (`_write`), and FreeRTOS hooks.

### 3.1 Include Guards

Never use leading double underscores (`__NEON_*_H__`) or `_` followed by an uppercase letter in new headers — those identifiers are reserved by ISO C and C++. Use `NEON_<MODULE>_H` for public/shared headers (for example, `NEON_ARCH_H`, `NEON_H`) and `<FAMILY>_<MODULE>_H` for target-internal headers (for example, `GT32U2086_TIM_CORE_H`, `GT32U2086_MEMORY_H`). Existing legacy headers using `__NEON_*_H__` should be migrated when touched.

### 3.2 Standard Verbs

| Verb | Meaning | Example |
|---|---|---|
| `init` / `deinit` | Initialize/teardown driver context, clock, and reset | `neon_dma_init()`, `neon_uart_deinit()` |
| `get_default_config` | Populate safe default configuration struct | `neon_i2c_get_default_config()` |
| `set_config` / `get_config` | Apply or inspect peripheral configuration | `neon_uart_set_config()` |
| `enable` / `disable` | Toggle peripheral feature or interrupt | `neon_i2c_enable_interrupts()` |
| `start` / `stop` | Begin or halt active operation | `neon_tim_start()`, `neon_pwm_stop()` |
| `read` / `write` | Register, memory, or device access | `neon_flash_write_word()` |
| `transmit` / `receive` | Streaming bus transfer | `neon_uart_transmit()` |
| `get_state` / `get_error` | Inspect runtime handle state or error bitmask | `neon_i2c_get_error()` |

Avoid mixing synonyms (such as `send` and `transmit`) inside one module.

## 4. Common Status Codes and Word-Safe Types

All failable public HAL APIs return `neon_status_t`, defined in `neon-mdf/components/driver/neon_types.h`:

```c
typedef enum {
    NEON_OK = 0x00,
    NEON_ERROR = 0x01,
    NEON_BUSY = 0x02,
    NEON_TIMEOUT = 0x03,
    NEON_INVALID_PARAM = 0x04,
    NEON_NOT_SUPPORTED = 0x05,
    NEON_LOCKED = 0x06,
    NEON_NOT_MAPPED = 0x07,
} neon_status_t;
```

### Word-Safe ABI and Portable CPU Primitives

Targets that define `NEON_WORD_ONLY_SRAM` (such as GT32U2086) require aligned 32-bit SRAM bus transactions:

- **HAL out-parameters for flags and small outputs** must use `uint32_t *` (not `uint8_t *` or `bool *`) so callers never risk sub-word SRAM stores. Examples: `neon_uart_is_dma_complete(..., uint32_t *complete)`, `neon_i2c_is_active_flag(..., uint32_t *active)`, `neon_crc_calculate(..., uint32_t *p_result)`, `neon_adc_read_samples(..., uint32_t *data, ...)`.
- **Struct narrow fields** use `neon_field8_t` and `neon_field16_t` (mapped to `uint32_t` under `#if defined(NEON_WORD_ONLY_SRAM)`, and to `uint8_t`/`uint16_t` otherwise).
- **Portable CPU primitives** must come from `neon-mdf/arch/include/neon_arch.h` rather than raw CMSIS/CSR assembly:
  - `neon_irq_save()` / `neon_irq_restore()` (preserves prior `PRIMASK` on Cortex-M or `mstatus.MIE` on RISC-V)
  - `neon_dmb()`, `neon_dsb()`, `neon_isb()`, `neon_nop()`, `neon_wfi()`
  - `NEON_RAMFUNC`, `NEON_RAMFUNC_SECTION(name)`, `NEON_NORETURN`, `NEON_FORCE_INLINE`
- **Polling budgets**: Parameters named `timeout_polls` count loop iterations, not milliseconds. Do not mix millisecond semantics into `timeout_polls`.
- **Pointer qualifiers & literals**: Mark unmodified pointer parameters `const`. Suffix unsigned integer literals with `U`, `UL`, or `ULL`. Use `enum` for mutually exclusive choices and unsigned bitmask macros for combinable flags.

## 5. Header File Template

Place `#ifdef __cplusplus extern "C" { #endif` **after** `#include` directives so included C++ or standard headers are never wrapped in `extern "C"` linkage. Every public header must compile standalone without requiring application headers.

```c
/**
 * @file neon_example.h
 * @brief Public declarations for the example peripheral driver.
 * @details Describes ownership, context constraints, and hardware contracts.
 */

#ifndef NEON_EXAMPLE_H
#define NEON_EXAMPLE_H

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include <stdint.h>
#include "neon_types.h"
#include "mcu_device.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define NEON_EXAMPLE_DEFAULT_TIMEOUT_POLLS 100000U

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef enum {
    NEON_EXAMPLE_MODE_IDLE = 0,
    NEON_EXAMPLE_MODE_ACTIVE = 1,
} neon_example_mode_t;

typedef struct {
    uint32_t clock_hz;
    neon_example_mode_t mode;
} neon_example_config_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Initialize the example peripheral (enables clock and releases reset).
 * @param[in] instance Peripheral register instance.
 * @param[in] config Configuration parameters copied by the driver.
 * @return NEON_OK on success, NEON_INVALID_PARAM, or a hardware error status.
 */
neon_status_t neon_example_init(EXAMPLE_TypeDef *instance, const neon_example_config_t *config);

/**
 * @brief Check whether the example peripheral is busy.
 * @param[in] instance Peripheral register instance.
 * @param[out] busy Receives 1 when busy, 0 when idle.
 * @return NEON_OK on success, or NEON_INVALID_PARAM.
 */
neon_status_t neon_example_is_busy(const EXAMPLE_TypeDef *instance, uint32_t *busy);

#ifdef __cplusplus
}
#endif

#endif /* NEON_EXAMPLE_H */
```

## 6. Source File Template

Include the module's own public header first (using its module-relative path such as `"uart/neon_uart.h"` from `platform/<family>/`), followed by internal/arch headers and standard headers. Omit empty section banners. Do not wrap `.c` files in `extern "C"`.

```c
/**
 * @file neon_example.c
 * @brief GT32U2086 implementation of the example peripheral driver.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "example/neon_example.h"
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include <stddef.h>

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static neon_status_t example_validate_instance(const EXAMPLE_TypeDef *instance);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/
/** @copydoc neon_example_init */
neon_status_t neon_example_init(EXAMPLE_TypeDef *instance, const neon_example_config_t *config) {
    neon_status_t status = example_validate_instance(instance);
    if (status != NEON_OK || config == NULL) {
        return NEON_INVALID_PARAM;
    }

    return NEON_OK;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/
static neon_status_t example_validate_instance(const EXAMPLE_TypeDef *instance) {
    if (instance == NULL) {
        return NEON_INVALID_PARAM;
    }

    return NEON_OK;
}
```

## 7. Doxygen and Comments

- Document every file with `@file` and `@brief` (plus `@internal` for private headers).
- Document every public function in its header with `@brief`, `@param[in]` / `[out]` / `[in,out]`, and `@return` (omit `@return` for `void`, and never write `@param None`).
- Document blocking behavior, ISR safety, thread/ownership requirements, and hardware quirks (read-to-clear, W1C, pinmux side effects) with `@details` or `@note`.
- In `.c` files, reference header docs with `/** @copydoc neon_<module>_<action> */`.
- Write inline comments to explain *why* (hardware errata, ordering constraints, bus rules), not *what* the syntax does.

## 8. Kconfig-Driven Umbrella Header (`neon.h`)

`neon-mdf/components/driver/neon.h` reads Kconfig macros (`CONFIG_NEON_MDF_DRIVER_*`) directly from `sdkconfig.h` and includes only enabled driver headers:

```c
#include "sdkconfig.h"

#if defined(CONFIG_NEON_MDF_DRIVER_UART)
#include "uart/neon_uart.h"
#endif
```

Individual module headers (`uart/neon_uart.h`, `i2c/neon_i2c.h`, etc.) remain independently includable. Always update Kconfig (`sdkconfig`) to enable or disable compilation of a driver backend. See [MenuConfig](MenuConfig.md).

## 9. Driver Review Checklist

1. Public API uses `neon_<module>_<action>()` in `snake_case`, returns `neon_status_t` where failable, and uses `uint32_t *` for small/flag out-parameters.
2. Header guard is `NEON_<MODULE>_H`, `extern "C"` appears after `#include`s, and header compiles standalone.
3. `init()` enables the peripheral CRM clock and releases reset cleanly; `deinit()` leaves hardware quiesced.
4. Critical sections use `neon_irq_save()` / `neon_irq_restore()` from `neon_arch.h` (never unconditional `__enable_irq()`).
5. Memory buffers and structs obey `NEON_WORD_ONLY_SRAM` alignment/ownership rules; MMIO uses explicit volatile word accesses only.
6. Code conforms to `.clang-format` and builds cleanly across affected examples.
