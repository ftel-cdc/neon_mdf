# Configuration with `menuconfig` and `sdkconfig`

NEON-MDF uses standard Kconfig (powered by `kconfiglib`) to configure SDK drivers and optional application parameters in one unified menu and one `sdkconfig` file per application.

## 1. How It Works

```text
neon-mdf/Kconfig                      # SDK root menu (rsource components)
  ├── components/driver/Kconfig       # CONFIG_NEON_MDF_DRIVER_* options
  └── osource "$(NEON_MDF_APP_KCONFIG)"  # Optional <app>/Kconfig merged automatically

<app>/sdkconfig                       # Application configuration (committed to VCS)
        │  cmake/kconfig.cmake → tools/kconfig/gen_config_header.py (at configure time)
        ▼
<build>/config/sdkconfig.h            # #define CONFIG_* macros for C code
<build>/config/sdkconfig.cmake        # set(CONFIG_* ...) variables for CMake
```

## 2. Built-In SDK Driver Options

Core/platform drivers (`crm`, `syscsr`, `gpio`) are compiled automatically when implemented for the active family. All optional drivers are selectable in `neon-mdf/components/driver/Kconfig` via `CONFIG_NEON_MDF_DRIVER_*` (default `y`):

`FLASH`, `UART` (also compiles the portable `printf`/`_write` console), `I2C`, `CRC`, `ADC`, `DMA`, `SPI`, `PWM`, `TIM`, `RTC`, `TRNG`, `AES`, `QSPI`, and `WDT`.

Disabling a driver excludes its `.c` backend from `neon_mdf_driver` and omits its `#include` from `neon.h`. Calling a disabled driver produces a clear linker error rather than silent runtime failure.

Interactive peripheral examples also expose `CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` (default `0` for real-chip CRM clock detection) through their `<app>/Kconfig`.

## 3. Declaring Application Options in Kconfig

To add application-specific options, create `<app>/Kconfig` next to `<app>/CMakeLists.txt` — no changes to `CMakeLists.txt` are needed because `neon-mdf/Kconfig` includes it via `osource`:

```kconfig
menu "MyApp Configuration"

config MY_APP_ENABLE_FEATURE
    bool "Enable example feature"
    default y
    help
        Enables the optional example feature in MyApp.

config MY_APP_POLL_BUDGET
    int "Polling iteration budget"
    range 1 100000000
    default 100000
    help
        Maximum polling iterations before reporting a timeout.

endmenu
```

| Kconfig Type | Default Syntax | Generated in `sdkconfig.h` | Generated in `sdkconfig.cmake` |
|---|---|---|---|
| `bool` | `default y` / `default n` | `#define CONFIG_FOO 1` if `y`; omitted if `n` (test with `#ifdef`) | `set(CONFIG_FOO ON)` / `OFF` |
| `int` | `default 100000` | `#define CONFIG_FOO 100000` | `set(CONFIG_FOO 100000)` |
| `hex` | `default 0x1000` | `#define CONFIG_FOO 0x1000` | `set(CONFIG_FOO 0x1000)` |
| `string` | `default "abc"` | `#define CONFIG_FOO "abc"` | `set(CONFIG_FOO "abc")` |

Do not include the `CONFIG_` prefix in Kconfig symbol names — `kconfiglib` adds `CONFIG_` automatically. Prefix SDK-wide symbols with `NEON_MDF_` to avoid colliding with application symbols (for example `BLINKY_DELAY_LOOPS` in `examples/Blinky/Kconfig`).

## 4. Using Options in C and CMake

### In C Source Files

`neon_mdf_kconfig` is linked `PUBLIC` to `neon_mdf_driver`, so any application can include `sdkconfig.h` directly:

```c
#include "sdkconfig.h"

#ifdef CONFIG_NEON_MDF_DRIVER_UART
/* Compiled only when UART is enabled. */
#endif

uint32_t loops = CONFIG_BLINKY_DELAY_LOOPS;
```

### In `CMakeLists.txt`

`CONFIG_*` variables are exported to CMake after `neon_mdf_process_kconfig()` runs (`components/driver/CMakeLists.txt` uses them directly with `neon_mdf_driver_add_family_module()`):

```cmake
if(CONFIG_NEON_MDF_DRIVER_FLASH)
  neon_mdf_driver_add_family_module(TARGET neon_mdf_driver PERIPHERAL flash REQUIRED)
endif()
```

## 5. Opening `menuconfig` and Applying Changes

Run any of the following from the application directory:

```sh
# Via CMake
cmake --build --preset GT32U2086 --target menuconfig
cmake --build --preset GT32U2086

# Via neon_mdf.py CLI
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" menuconfig build
```

Or run **NEON-MDF: menuconfig** from VS Code.

Because `cmake/kconfig.cmake` registers `sdkconfig` and all sourced Kconfig files in `CMAKE_CONFIGURE_DEPENDS`, saving in `menuconfig` (or editing `<app>/sdkconfig` directly, e.g. `# CONFIG_NEON_MDF_DRIVER_UART is not set`) triggers automatic CMake reconfiguration on the next build.

## 6. Adding a New SDK Option Checklist

1. Add the symbol to `neon-mdf/components/driver/Kconfig` (or add a new component `Kconfig` and `rsource` it from `neon-mdf/Kconfig`).
2. Choose the appropriate type (`bool`, `int`, `hex`, `string`) and a sensible `default`.
3. Gate conditional driver registration in `components/driver/CMakeLists.txt` and add a `#if defined(CONFIG_...)` include in `components/driver/neon.h` if it is a public driver module.
4. Build with the option both enabled and disabled to verify clean compilation and linking.
