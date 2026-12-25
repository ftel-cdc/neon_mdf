import { randomUUID } from "node:crypto";
import { resolve } from "node:path";
import * as vscode from "vscode";
import { Application } from "./application";
import { resolveSdkPath, validateSdkPath } from "./sdkPath";
import { BuildProfile, BuildType } from "./state";

const DEFAULT_PRESET = "GT32U2086";

export interface ConfigureOptions {
  target?: string;
  sdkPathOverride?: string;
  buildType?: BuildType;
  profile?: BuildProfile;
}

interface ResolvedSdk {
  uri: vscode.Uri;
  automatic: boolean;
}

function runTask(
  app: Application,
  name: string,
  args: string[],
  sdkDir?: vscode.Uri,
  env: Record<string, string> = {},
): Promise<number | undefined> {
  const id = randomUUID();
  // When the application must resolve its own SDK, do not forward a stale
  // NEON_MDF_PATH inherited from the task environment.
  const taskArgs = sdkDir ? args : ["-E", "env", "--unset=NEON_MDF_PATH", "cmake", ...args];
  const task = new vscode.Task(
    { type: "neon-mdf", id },
    app.folder,
    name,
    "NEON-MDF",
    new vscode.ProcessExecution("cmake", taskArgs, {
      cwd: app.uri.fsPath,
      env: { ...env, ...(sdkDir ? { NEON_MDF_PATH: sdkDir.fsPath } : {}) },
    }),
    [],
  );
  task.presentationOptions = {
    reveal: vscode.TaskRevealKind.Always,
    panel: vscode.TaskPanelKind.Dedicated,
  };

  return new Promise((resolvePromise, reject) => {
    const processEnd = vscode.tasks.onDidEndTaskProcess((event) => {
      if (event.execution.task.definition.id === id) {
        cleanup();
        resolvePromise(event.exitCode);
      }
    });
    const taskEnd = vscode.tasks.onDidEndTask((event) => {
      if (event.execution.task.definition.id === id) {
        cleanup();
        resolvePromise(undefined);
      }
    });

    function cleanup() {
      processEnd.dispose();
      taskEnd.dispose();
    }

    vscode.tasks.executeTask(task).then(undefined, (error) => {
      cleanup();
      reject(error);
    });
  });
}

// Restore user options that must survive a fresh configure. CMake regenerates
// compiler detection, paths derived from the preset and other internal entries.
const preservedOptions = new Set([
  "CMAKE_BUILD_TYPE",
  "Python3_EXECUTABLE",
  "NEON_MDF_PATH",
  "NEON_MDF_PROFILE",
  "NEON_MDF_SECURE_BOOT",
  "NEON_MDF_SIGNING_KEY",
  "NEON_MDF_GT32U2086_APP_VERSION",
  "NEON_APP_FIXED_CLOCK_HZ",
  "NEON_PRINTF_FIXED_CLOCK_HZ",
]);

async function readCacheEntries(cache: vscode.Uri): Promise<Map<string, string> | undefined> {
  try {
    const content = Buffer.from(await vscode.workspace.fs.readFile(cache)).toString("utf8");
    const entries = new Map<string, string>();
    for (const line of content.split(/\r?\n/)) {
      const entry = /^([A-Za-z0-9_]+):([^=]+)=(.*)$/.exec(line);
      if (entry && entry[2] !== "INTERNAL") {
        entries.set(entry[1], entry[3]);
      }
    }
    return entries;
  } catch (error) {
    if (error instanceof vscode.FileSystemError && error.code === "FileNotFound") {
      return undefined;
    }
    throw error;
  }
}

async function collectFreshOptions(
  app: Application,
  entries: Map<string, string> | undefined,
  resolvedSdk?: ResolvedSdk,
  overrides?: { buildType?: BuildType; profile?: BuildProfile },
): Promise<string[]> {
  const sdkDir = resolvedSdk?.uri;
  const options = new Map<string, string>();
  if (entries) {
    for (const [name, value] of entries) {
      if (!preservedOptions.has(name)) {
        continue;
      }
      if (name === "NEON_MDF_PATH" && (sdkDir || !(await validateSdkPath(app.uri, value)))) {
        continue;
      }
      options.set(name, value);
    }
  }
  if (resolvedSdk && !resolvedSdk.automatic) {
    options.set("NEON_MDF_PATH", resolvedSdk.uri.fsPath);
  }
  if (overrides?.buildType) {
    options.set("CMAKE_BUILD_TYPE", overrides.buildType);
  }
  if (overrides?.profile) {
    options.set("NEON_MDF_PROFILE", overrides.profile);
  }
  if (!options.has("Python3_EXECUTABLE")) {
    const python = await findVirtualEnvPython(app, sdkDir);
    if (python) {
      options.set("Python3_EXECUTABLE", python);
    }
  }
  return Array.from(options, ([key, value]) => `-D${key}=${value}`);
}

function sdkPathChanged(entries: Map<string, string>, resolvedSdk?: ResolvedSdk): boolean {
  if (!resolvedSdk) {
    return false;
  }
  const cachedSdk = entries.get("NEON_MDF_PATH");
  if (cachedSdk) {
    return resolve(cachedSdk) !== resolve(resolvedSdk.uri.fsPath);
  }
  // Normal preset builds do not write NEON_MDF_PATH to CMakeCache.txt; only treat
  // an absent cache entry as a mismatch when the user configured a manual SDK override.
  return !resolvedSdk.automatic;
}

function cacheNeedsReconfigure(entries: Map<string, string>, options: ConfigureOptions): boolean {
  if (options.buildType && entries.get("CMAKE_BUILD_TYPE") !== options.buildType) {
    return true;
  }
  if (options.profile && entries.get("NEON_MDF_PROFILE") !== options.profile) {
    return true;
  }
  return false;
}

export async function configure(
  app: Application,
  mode: "ensure" | "refresh" | "fresh",
  options: ConfigureOptions = {},
): Promise<void> {
  const preset = options.target || DEFAULT_PRESET;
  const cache = vscode.Uri.joinPath(app.uri, "build", preset, "CMakeCache.txt");
  const resolvedSdk = await resolveSdkPath(app.uri, options.sdkPathOverride);
  const sdkDir = resolvedSdk?.uri;
  const entries = await readCacheEntries(cache);
  const args = ["--preset", preset];

  const forceFreshForSdk = Boolean(entries && sdkPathChanged(entries, resolvedSdk));
  if (mode === "fresh" || forceFreshForSdk) {
    const fresh = await collectFreshOptions(app, entries, resolvedSdk, {
      buildType: options.buildType,
      profile: options.profile,
    });
    args.push(...fresh, "--fresh");
    const taskName = mode === "fresh" ? "Clean / Reconfigure" : "Configure";
    await requireSuccess(runTask(app, taskName, args, sdkDir), "Configuration");
    return;
  }

  if (mode === "ensure" && entries && !cacheNeedsReconfigure(entries, options)) {
    return;
  }

  // Explicitly pass cached CMAKE_BUILD_TYPE / NEON_MDF_PROFILE when not overridden so
  // `cmake --preset` does not reset a CLI-configured Release/XIP build back to preset defaults.
  const effectiveBuildType = options.buildType ?? entries?.get("CMAKE_BUILD_TYPE");
  const effectiveProfile = options.profile ?? entries?.get("NEON_MDF_PROFILE");
  if (effectiveBuildType) {
    args.push(`-DCMAKE_BUILD_TYPE=${effectiveBuildType}`);
  }
  if (effectiveProfile) {
    args.push(`-DNEON_MDF_PROFILE=${effectiveProfile}`);
  }
  if (resolvedSdk && !resolvedSdk.automatic) {
    args.push(`-DNEON_MDF_PATH=${resolvedSdk.uri.fsPath}`);
  }
  if (!entries) {
    const python = await findVirtualEnvPython(app, sdkDir);
    if (python) {
      args.push(`-DPython3_EXECUTABLE=${python}`);
    }
  }
  await requireSuccess(runTask(app, "Configure", args, sdkDir), "Configuration");
}

async function findVirtualEnvPython(app: Application, sdkDir?: vscode.Uri): Promise<string | undefined> {
  const roots = [app.uri, app.folder.uri];
  if (sdkDir) {
    roots.push(vscode.Uri.joinPath(sdkDir, ".."));
  }
  const executable = process.platform === "win32" ? ["Scripts", "python.exe"] : ["bin", "python"];
  for (const root of roots) {
    const candidate = vscode.Uri.joinPath(root, ".venv", ...executable);
    try {
      const stat = await vscode.workspace.fs.stat(candidate);
      if ((stat.type & vscode.FileType.File) !== 0) {
        return candidate.fsPath;
      }
    } catch (error) {
      if (!(error instanceof vscode.FileSystemError) || error.code !== "FileNotFound") {
        throw error;
      }
    }
  }
}

export async function runBuild(
  app: Application,
  name: string,
  options: { target?: string; sdkPathOverride?: string } = {},
  target?: string,
  env?: Record<string, string>,
): Promise<void> {
  const preset = options.target || DEFAULT_PRESET;
  const args = ["--build", "--preset", preset];
  if (target) {
    args.push("--target", target);
  }
  const sdkDir = (await resolveSdkPath(app.uri, options.sdkPathOverride))?.uri;
  await requireSuccess(runTask(app, name, args, sdkDir, env), name);
}

async function requireSuccess(result: Promise<number | undefined>, action: string): Promise<void> {
  const exitCode = await result;
  if (exitCode !== 0) {
    throw new Error(exitCode === undefined
      ? `${action} ended without a result. Check the task terminal.`
      : `${action} failed (exit code ${exitCode}). Check the task terminal.`);
  }
}
