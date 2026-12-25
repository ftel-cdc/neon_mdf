import * as vscode from "vscode";
import { findApplications, selectApplication } from "./application";
import { configure, ConfigureOptions, runBuild } from "./cmakeRunner";
import { createAppCommand } from "./commands/createApp";
import { debugCommand } from "./commands/debug";
import { selectPortCommand } from "./commands/selectPort";
import { selectSdkPathCommand } from "./commands/selectSdkPath";
import { selectTargetCommand } from "./commands/selectTarget";
import { selectTransportCommand } from "./commands/selectTransport";
import { NeonMdfSerialMonitor } from "./serialMonitor/monitor";
import { BuildProfile, BuildType, NeonMdfState } from "./state";
import { registerStatusBar } from "./statusBar";
import { registerSidebar } from "./sidebar";

export async function activate(context: vscode.ExtensionContext): Promise<void> {
  const state = new NeonMdfState(context);
  const monitor = new NeonMdfSerialMonitor();
  let busy = false;
  context.subscriptions.push(state, monitor);

  function register(name: string, action: () => Promise<void>): void {
    context.subscriptions.push(vscode.commands.registerCommand(`neonMdf.${name}`, async () => {
      if (busy) {
        vscode.window.showInformationMessage("NEON-MDF: Wait for the current operation to finish or stop its task.");
        return;
      }
      busy = true;
      try {
        await action();
      } catch (error) {
        vscode.window.showErrorMessage(`NEON-MDF: ${error instanceof Error ? error.message : String(error)}`);
      } finally {
        busy = false;
      }
    }));
  }

  function configureOptions(): ConfigureOptions {
    return {
      target: state.target,
      sdkPathOverride: state.sdkPathOverride,
      buildType: state.explicitBuildType,
      profile: state.explicitProfile,
    };
  }

  async function getPort(): Promise<string | undefined> {
    if (!state.port) {
      await selectPortCommand(state);
    }
    return state.port;
  }

  register("selectPort", async () => {
    const previous = state.port;
    await selectPortCommand(state);
    if (monitor.isOpen && state.port && state.port !== previous) {
      await monitor.open(state.port, state.baudRate);
    }
  });
  register("openMonitor", async () => {
    const port = await getPort();
    if (port) {
      await monitor.open(port, state.baudRate);
    }
  });
  register("selectApp", async () => {
    await selectApplication(state, true);
  });
  register("selectBuildType", async () => {
    const picked = await vscode.window.showQuickPick<vscode.QuickPickItem & { value: BuildType }>(
      [
        { label: "Debug", description: "Debug symbols with -O2 (word-only safe)", value: "Debug" },
        { label: "Release", description: "Optimized -O3 -DNDEBUG", value: "Release" },
      ],
      { placeHolder: `Select CMake build type (current: ${state.buildType})` },
    );
    if (picked) {
      await state.setBuildType(picked.value);
    }
  });
  register("selectProfile", async () => {
    const picked = await vscode.window.showQuickPick<vscode.QuickPickItem & { value: BuildProfile }>(
      [
        { label: "normal", description: "Internal Flash image at 0x00020000", value: "normal" },
        { label: "xip", description: "External QSPI XIP image at 0x30000000", value: "xip" },
      ],
      { placeHolder: `Select memory profile (current: ${state.profile})` },
    );
    if (picked) {
      await state.setProfile(picked.value);
    }
  });
  register("build", async () => {
    const app = await selectApplication(state);
    if (app) {
      const opts = configureOptions();
      await configure(app, "ensure", opts);
      await runBuild(app, "Build", opts);
    }
  });
  register("cleanReconfigure", async () => {
    const app = await selectApplication(state);
    if (app) {
      await configure(app, "fresh", configureOptions());
    }
  });
  async function flash(openMonitor: boolean): Promise<void> {
    const app = await selectApplication(state);
    if (!app) {
      return;
    }
    const port = await getPort();
    if (!port) {
      return;
    }
    const baudRate = state.flashBaudRate;
    if (!Number.isInteger(baudRate) || baudRate <= 0) {
      throw new Error("Set neonMdf.gt32u2086FlashBaudRate to a positive integer matching ROMCODE.");
    }
    const byteGapMs = state.uartByteGapMs;
    if (!Number.isFinite(byteGapMs) || byteGapMs < 0 || byteGapMs * 3 >= 100) {
      throw new Error("Set neonMdf.gt32u2086UartByteGapMs to a non-negative number below 33.3 ms.");
    }
    const reopenMonitor = openMonitor || monitor.isOpen;
    const opts = configureOptions();
    state.setFlashStatus("Preparing");
    try {
      await configure(app, "ensure", opts);
      await monitor.close();
      state.setFlashStatus("Running UART upload");
      await runBuild(app, "Flash via UART", opts, "flash", {
        NEON_MDF_SERIAL_PORT: port,
        NEON_MDF_SERIAL_BAUD: String(baudRate),
        NEON_MDF_UART_BYTE_GAP_MS: String(byteGapMs),
        NEON_MDF_UART_LOG: "progress",
      });
      state.setFlashStatus("Complete");
    } catch (error) {
      state.setFlashStatus("Failed or cancelled");
      throw error;
    }
    if (reopenMonitor) {
      await monitor.open(port, state.baudRate);
    }
  }
  register("flash", () => flash(false));
  register("buildFlashMonitor", () => flash(true));
  register("createApp", () => createAppCommand(state.sdkPathOverride));
  register("selectSdkPath", () => selectSdkPathCommand(state));
  register("selectTarget", () => selectTargetCommand(state));
  register("selectTransport", () => selectTransportCommand(state));
  register("menuconfig", async () => {
    const app = await selectApplication(state);
    if (app) {
      const opts = configureOptions();
      await configure(app, "ensure", opts);
      await runBuild(app, "Menuconfig", opts, "menuconfig");
      await configure(app, "refresh", opts);
    }
  });
  register("debug", async () => {
    const app = await selectApplication(state);
    if (app) {
      await debugCommand(app);
    }
  });

  registerSidebar(context, state);
  context.subscriptions.push(vscode.commands.registerCommand("neonMdf.openBoardTools", () =>
    vscode.commands.executeCommand("neonMdf.controlPanel.focus"),
  ));
  if ((await findApplications()).length > 0) {
    registerStatusBar(context, state);
  }
}
