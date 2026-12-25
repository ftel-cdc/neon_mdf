# Developing in VS Code

The **NEON-MDF Tools** extension (`vscode-extension/`) integrates project scaffolding, recursive preset/target discovery, build type & memory profile selection, serial port selection, incremental building, clean & reconfigure, generic UART flashing, interactive serial monitoring, `menuconfig`, and Cortex-Debug attach workflows inside VS Code.

Complete [Environment Setup](Setup.md) before running build tasks in VS Code.

## 1. Install or Build the Extension

A pre-packaged VSIX (`vscode-extension/neon-mdf-tools-1.0.0.vsix`) is included in the repository. Install it via Extensions → `…` → **Install from VSIX...**.

To rebuild from source (requires Node.js and `npm`):

```sh
cd vscode-extension
npm ci
npm run typecheck
npm run compile
npm run vsix
```

Install the generated `neon-mdf-tools-<version>.vsix` via **Install from VSIX...**, or press `F5` inside `vscode-extension/` to launch an Extension Development Host.

- **Remote SSH**: Install the VSIX from inside the connected Remote SSH window so build and serial tasks execute on the remote host. Verify it appears under **SSH: Installed** and reload the window if prompted.
- **Recommended companion extensions**: Microsoft C/C++ and CMake Tools for IntelliSense and CMake navigation.

## 2. Opening a Workspace and Selecting a Target

1. Open the repository root or an individual application directory (such as `examples/GPIO_Input_Output`).
2. Click the **NEON-MDF** icon in the Activity Bar to open **Board Tools** (or run **NEON-MDF: Open Board Tools** from the Command Palette).
3. In the **Project** section:
   - Click **Application** (`neonMdf.selectApp`) to pick the active application in a multi-app workspace.
   - Click **Target** (`neonMdf.selectTarget`) to pick from presets discovered recursively across `CMakePresets.json` and its `include` chain (with cycle protection, e.g. `neon-mdf/cmake/presets/targets.json`).
   - Click **Build Type** (`neonMdf.selectBuildType`) to switch between `Debug` (`-g -O2`) and `Release` (`-O3 -DNDEBUG`).
   - Click **Profile** (`neonMdf.selectProfile`) to switch between `normal` (internal Flash `0x00020000`) and `xip` (external QSPI XIP `0x30000000`).
   - Click **SDK Path** (`neonMdf.selectSdkPath`) to browse for a host SDK checkout or reset to **Auto**.
4. Use **NEON-MDF: Create New App...** (`neonMdf.createApp`) to scaffold a bare-metal or FreeRTOS project from the SDK templates.

## 3. Build, Clean / Reconfigure, Flash, and Monitor

1. Select your board's UART port under **Device → Serial Port** (`neonMdf.selectPort`).
2. Run **Build** (`neonMdf.build`) to build the active target preset. Normal builds reuse an existing CMake build directory (only reconfiguring when unconfigured or when Build Type, Profile, or SDK Path changed; Ninja automatically tracks `sdkconfig`, `Kconfig`, and YAML changes).
3. Run **Clean / Reconfigure** (`neonMdf.cleanReconfigure`) when you need a full `cmake --preset <target> --fresh` reconfigure; user cache options — including `CMAKE_BUILD_TYPE`, `NEON_MDF_PROFILE`, `NEON_MDF_SECURE_BOOT`, `NEON_MDF_SIGNING_KEY`, and `Python3_EXECUTABLE` — are preserved automatically.
4. Run **Flash** (`neonMdf.flash`) to build and execute the generic CMake `flash` target using your selected port, `neonMdf.gt32u2086FlashBaudRate` (default `115200`), and `neonMdf.gt32u2086UartByteGapMs` (default `2` ms):
   - Select boot mode **`100`** on the board and press **RESET** when the task terminal prints `[WAIT] UART is ready`.
   - Any open Serial Monitor session is released automatically before flashing and restored upon success.
5. Run **Build + Flash + Log** (`neonMdf.buildFlashMonitor`) to build, flash, and open the Serial Monitor automatically afterward.
6. Run **Serial Monitor** (`neonMdf.openMonitor`) to open the interactive UART terminal at `neonMdf.baudRate` (type characters such as `r` and Enter at the `gt32u2086:>> ` prompt).
7. Run **Menuconfig** (`neonMdf.menuconfig`) to edit `sdkconfig` in the terminal Kconfig UI; configuration refreshes automatically upon exit without discarding your CMake cache.

### Extension Settings

| Setting | Default | Purpose |
|---|---|---|
| `neonMdf.buildType` | `"Debug"` | CMake build type (`Debug` or `Release`) |
| `neonMdf.profile` | `"normal"` | GT32U2086 memory profile (`normal` or `xip`) |
| `neonMdf.gt32u2086FlashBaudRate` | `115200` | GT32U2086 ROMCODE UART programming baud rate (default; override if board ROMCODE differs) |
| `neonMdf.gt32u2086UartByteGapMs` | `2` | Inter-byte delay in ms within each 4-byte UART flash response (`NEON_MDF_UART_BYTE_GAP_MS`; `0` sends a complete word) |
| `neonMdf.baudRate` | `115200` | Application UART / Serial Monitor baud rate |
| `neonMdf.sdkPath` | `""` | Optional SDK path override (blank uses automatic detection) |
| `neonMdf.target` | `"GT32U2086"` | Active target device preset |
| `neonMdf.transport` | `"uart"` | Programming transport (`uart`) |

When no Python interpreter is explicitly configured, the extension checks for `.venv` in the application, workspace, and SDK directories before falling back to system Python. For signed firmware builds, configure `-DNEON_MDF_SECURE_BOOT=ON -DNEON_MDF_SIGNING_KEY=/abs/path/to/key.pem` as described in [Secure Boot](targets/gt32u2086/SecureBoot.md); the `flash` target selects `<app>_image_signed.bin` automatically.

## 4. Debug (Cortex-Debug Attach)

Install [Cortex-Debug](https://github.com/Marus/cortex-debug) and verify your OpenOCD adapter/target configuration (JTAG pins `PA0..PA4`, max JTAG clock **16 MHz**; `neon-mdf/cmake/openocd/GT32U2086_openocd.cfg` provides a starting attach config that still requires board-specific adapter verification).

Build and flash matching firmware first, then add an attach configuration in `.vscode/launch.json`:

```json
{
  "version": 0.2.0,
  "configurations": [
    {
      "name": "GT32U2086: Attach",
      "type": "cortex-debug",
      "request": "attach",
      "servertype": "openocd",
      "cwd": "${workspaceFolder}",
      "executable": "${workspaceFolder}/build/GT32U2086/gt32u2086_gpio_input_output",
      "configFiles": ["${workspaceFolder}/board-gt32u2086.cfg"]
    }
  ]
}
```

Click **Debug** (`neonMdf.debug`) from the status bar or Command Palette to launch the attach session. See [Debugging](Debugging.md) for JTAG integration notes.
