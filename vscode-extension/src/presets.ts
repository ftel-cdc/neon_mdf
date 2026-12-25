// Read preset names recursively from CMakePresets.json and its include graph.
// CMake evaluates preset inheritance and conditions when running a command.
import { dirname, resolve } from "node:path";
import * as vscode from "vscode";

export interface TargetInfo {
  name: string;
  displayName: string;
}

interface CMakeConfigurePreset {
  name: string;
  displayName?: string;
  hidden?: boolean;
}

interface CMakePresetsFile {
  include?: string[];
  configurePresets?: CMakeConfigurePreset[];
}

async function readJsonFile(uri: vscode.Uri): Promise<CMakePresetsFile | undefined> {
  try {
    const bytes = await vscode.workspace.fs.readFile(uri);
    const text = Buffer.from(bytes).toString("utf8");
    return JSON.parse(text) as CMakePresetsFile;
  } catch {
    return undefined;
  }
}

async function loadPresetTree(
  fileUri: vscode.Uri,
  visited: Set<string>,
  files: CMakePresetsFile[],
): Promise<void> {
  const key = resolve(fileUri.fsPath);
  if (visited.has(key)) {
    return;
  }
  visited.add(key);

  const file = await readJsonFile(fileUri);
  if (!file) {
    return;
  }
  files.push(file);

  const baseDir = vscode.Uri.file(dirname(fileUri.fsPath));
  for (const rel of file.include ?? []) {
    const includeUri = vscode.Uri.joinPath(baseDir, rel);
    await loadPresetTree(includeUri, visited, files);
  }
}

function collectTargets(files: CMakePresetsFile[]): TargetInfo[] {
  const seen = new Set<string>();
  const targets: TargetInfo[] = [];
  for (const file of files) {
    for (const preset of file.configurePresets ?? []) {
      if (preset.hidden || seen.has(preset.name)) {
        continue;
      }
      seen.add(preset.name);
      targets.push({ name: preset.name, displayName: preset.displayName ?? preset.name });
    }
  }
  return targets;
}

/** Return the application's visible configure presets across recursive includes. */
export async function discoverTargets(workspaceFolder: vscode.Uri): Promise<TargetInfo[]> {
  const rootUri = vscode.Uri.joinPath(workspaceFolder, "CMakePresets.json");
  const files: CMakePresetsFile[] = [];
  await loadPresetTree(rootUri, new Set<string>(), files);
  return collectTargets(files);
}
