# Developing in VS Code

The **NEON-MDF Tools** extension (`vscode-extension/`) integrates project scaffolding, preset/target discovery, serial port selection, building, UART flashing, interactive serial monitoring, `menuconfig`, and Cortex-Debug attach workflows inside VS Code.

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
   - Click **Target** (`neonMdf.selectTarget`) to pick from presets discovered in `CMakePresets.json` and its direct `include` targets (such as `neon-mdf/cmake/presets/targets.json`).
   - Click **SDK Path** (`neonMdf.selectSdkPath`) to browse for a host SDK checkout or reset to **Auto**.
4. Use **NEON-MDF: Create New App...** (`neonMdf.createApp`) to scaffold a bare-metal or FreeRTOS project from the SDK templates.

## 3. Build, Flash, and Monitor

1. Select your board's UART port under **Device → Serial Port** (`neonMdf.selectPort`).
2. Run **Build** (`neonMdf.build`) to configure and build the active target preset.
3. Run **Flash** (`neonMdf.flash`) to build and execute `flash_uart_gt32u2086` using your selected port and `neonMdf.gt32u2086FlashBaudRate`:
   - Select boot mode **`100`** on the board and press **RESET** when the task terminal prints `[WAIT] UART is ready`.
   - Any open Serial Monitor session is released automatically before flashing and restored upon success.
4. Run **Build + Flash + Log** (`neonMdf.buildFlashMonitor`) to build, flash, and open the Serial Monitor automatically afterward.
5. Run **Serial Monitor** (`neonMdf.openMonitor`) to open the interactive UART terminal at `neonMdf.baudRate` (type characters such as `r` and Enter directly into the monitor).
6. Run **Menuconfig** (`neonMdf.menuconfig`) to edit `sdkconfig` in the terminal Kconfig UI; the next build applies saved changes automatically.

### Extension Settings

| Setting | Default | Purpose |
|---|---|---|
| `neonMdf.gt32u2086FlashBaudRate` | `19200` | GT32U2086 ROMCODE UART programming baud rate (must match board ROMCODE) |
| `neonMdf.baudRate` | `19200` | Application UART / Serial Monitor baud rate |
| `neonMdf.sdkPath` | `""` | Optional SDK path override (blank uses automatic detection) |
| `neonMdf.target` | `"GT32U2086"` | Active target device preset |
| `neonMdf.transport` | `"uart"` | Programming transport (`uart`) |

When no Python interpreter is explicitly configured, the extension checks for `.venv` in the application, workspace, and SDK directories before falling back to system Python. For signed firmware builds, configure `NEON_MDF_SECURE_BOOT=ON` as described in [Secure Boot](targets/gt32u2086/SecureBoot.md); `flash_uart_gt32u2086` selects `<app>_image_signed.bin` automatically.

## 4. Debug (Cortex-Debug Attach)

Install [Cortex-Debug](https://github.com/Marus/cortex-debug) and provide a verified OpenOCD configuration for your board (the SDK's `neon-mdf/cmake/openocd/GT32U2086_openocd.cfg` is a placeholder).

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
