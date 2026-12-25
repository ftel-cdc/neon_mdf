import * as vscode from "vscode";

const PORT_STATE_KEY = "neonMdf.selectedPort";
const SDK_PATH_STATE_KEY = "neonMdf.workspaceSdkPath";
const APPLICATION_STATE_KEY = "neonMdf.selectedApplication";

export type BuildType = "Debug" | "Release";
export type BuildProfile = "normal" | "xip";

function explicitSetting<T>(key: string): T | undefined {
  const inspected = vscode.workspace.getConfiguration("neonMdf").inspect<T>(key);
  return inspected?.workspaceFolderValue ?? inspected?.workspaceValue ?? inspected?.globalValue;
}

export class NeonMdfState implements vscode.Disposable {
  private readonly change = new vscode.EventEmitter<void>();
  readonly onDidChange = this.change.event;
  private uploadStatus = "Idle";

  constructor(private readonly context: vscode.ExtensionContext) {}

  get selectedApplication(): string | undefined {
    return this.context.workspaceState.get<string>(APPLICATION_STATE_KEY);
  }

  async setApplication(uri: vscode.Uri): Promise<void> {
    await this.context.workspaceState.update(APPLICATION_STATE_KEY, uri.toString());
    this.change.fire();
  }

  get sdkPathOverride(): string | undefined {
    return this.context.workspaceState.get<string>(SDK_PATH_STATE_KEY);
  }

  async setSdkPath(path: string): Promise<void> {
    await this.context.workspaceState.update(SDK_PATH_STATE_KEY, path);
    this.change.fire();
  }

  get flashStatus(): string {
    return this.uploadStatus;
  }

  setFlashStatus(status: string): void {
    this.uploadStatus = status;
    this.change.fire();
  }

  get target(): string {
    return vscode.workspace.getConfiguration("neonMdf").get("target", "GT32U2086");
  }

  async setTarget(target: string): Promise<void> {
    await vscode.workspace.getConfiguration("neonMdf").update("target", target, vscode.ConfigurationTarget.Workspace);
    this.change.fire();
  }

  get buildType(): BuildType {
    return vscode.workspace.getConfiguration("neonMdf").get<BuildType>("buildType", "Debug");
  }

  get explicitBuildType(): BuildType | undefined {
    return explicitSetting<BuildType>("buildType");
  }

  async setBuildType(buildType: BuildType): Promise<void> {
    await vscode.workspace.getConfiguration("neonMdf").update("buildType", buildType, vscode.ConfigurationTarget.Workspace);
    this.change.fire();
  }

  get profile(): BuildProfile {
    return vscode.workspace.getConfiguration("neonMdf").get<BuildProfile>("profile", "normal");
  }

  get explicitProfile(): BuildProfile | undefined {
    return explicitSetting<BuildProfile>("profile");
  }

  async setProfile(profile: BuildProfile): Promise<void> {
    await vscode.workspace.getConfiguration("neonMdf").update("profile", profile, vscode.ConfigurationTarget.Workspace);
    this.change.fire();
  }

  get transport(): "uart" {
    return "uart";
  }

  async setTransport(transport: "uart"): Promise<void> {
    await vscode.workspace.getConfiguration("neonMdf").update("transport", transport, vscode.ConfigurationTarget.Workspace);
    this.change.fire();
  }

  get baudRate(): number {
    return vscode.workspace.getConfiguration("neonMdf").get("baudRate", 115200);
  }

  get flashBaudRate(): number {
    return vscode.workspace.getConfiguration("neonMdf").get("gt32u2086FlashBaudRate", 115200);
  }

  get uartByteGapMs(): number {
    return vscode.workspace.getConfiguration("neonMdf").get("gt32u2086UartByteGapMs", 2);
  }

  get port(): string | undefined {
    return this.context.workspaceState.get<string>(PORT_STATE_KEY);
  }

  async setPort(port: string): Promise<void> {
    await this.context.workspaceState.update(PORT_STATE_KEY, port);
    this.change.fire();
  }

  dispose(): void {
    this.change.dispose();
  }
}
