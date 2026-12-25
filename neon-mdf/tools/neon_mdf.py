#!/usr/bin/env python3
"""Build, flash, inspect and monitor NEON-MDF applications.

Run from a directory containing CMakePresets.json:
    python3 /path/to/neon-mdf/tools/neon_mdf.py build
    python3 /path/to/neon-mdf/tools/neon_mdf.py -p /dev/ttyUSB0 build flash monitor

For GT32U2086 UART update, select boot mode 100 and press RESET after the
loader is ready. Both programming baud and monitor baud default to 115200 and
can be overridden with -b/--baud and --monitor-baud. Ctrl+C exits the monitor.
"""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

TARGET_STATE_FILE = "build/.neon_mdf_target"
DEFAULT_SERIAL_BAUD = 115200
NON_ELF_SUFFIXES = frozenset({
    ".bin", ".map", ".hex", ".log", ".cmake", ".txt", ".json", ".ninja", ".a", ".o", ".obj",
})
ALL_ACTIONS = [
    "build",
    "flash",
    "flash-uart-gt32u2086",
    "monitor",
    "menuconfig",
    "clean",
    "size",
    "set-target",
]


def sdk_version() -> str:
    version_file = Path(__file__).resolve().parents[1] / "VERSION"
    try:
        return version_file.read_text(encoding="utf-8").strip() or "unknown"
    except (OSError, UnicodeError):
        return "unknown"


def project_root() -> Path:
    return Path.cwd()


def _collect_presets(presets_file: Path, visited: set, names: list) -> None:
    resolved = presets_file.resolve()
    if resolved in visited or not resolved.exists():
        return
    visited.add(resolved)
    with open(resolved, encoding="utf-8") as f:
        data = json.load(f)
    for preset in data.get("configurePresets", []):
        if not preset.get("hidden") and preset["name"] not in names:
            names.append(preset["name"])
    for rel in data.get("include", []):
        _collect_presets(resolved.parent / rel, visited, names)


def load_presets() -> list:
    presets_file = project_root() / "CMakePresets.json"
    if not presets_file.exists():
        print(
            f"error: not found {presets_file} - please run this command from the PROJECT folder "
            "(e.g. examples/Blinky/), not the repository root directory.",
            file=sys.stderr,
        )
        sys.exit(1)

    names = []
    _collect_presets(presets_file, set(), names)
    return names


def resolve_target(cli_target) -> str:
    presets = load_presets()
    if cli_target:
        if cli_target not in presets:
            print(
                f"error: target '{cli_target}' is not in CMakePresets.json "
                f"(available: {', '.join(presets)})",
                file=sys.stderr,
            )
            sys.exit(1)
        return cli_target

    state_file = project_root() / TARGET_STATE_FILE
    if state_file.exists():
        saved = state_file.read_text(encoding="utf-8").strip()
        if saved in presets:
            return saved
        print(
            f"error: saved target '{saved}' is not in CMakePresets.json "
            f"(available: {', '.join(presets)}); select a valid target with -t/--target.",
            file=sys.stderr,
        )
        sys.exit(1)

    if len(presets) == 1:
        return presets[0]

    print(
        f"error: no target selected - use -t/--target (available: {', '.join(presets)}) "
        "or run 'neon_mdf.py -t <name> set-target' first.",
        file=sys.stderr,
    )
    sys.exit(1)


def save_target(target: str) -> None:
    presets = load_presets()
    if target not in presets:
        print(
            f"error: target '{target}' is not in CMakePresets.json "
            f"(available: {', '.join(presets)})",
            file=sys.stderr,
        )
        sys.exit(1)
    state_file = project_root() / TARGET_STATE_FILE
    state_file.parent.mkdir(parents=True, exist_ok=True)
    state_file.write_text(target, encoding="utf-8")
    print(f"saved default target: {target}")


def run(cmd, **kwargs) -> None:
    print(f"$ {' '.join(str(part) for part in cmd)}")
    result = subprocess.run([str(part) for part in cmd], **kwargs)
    if result.returncode != 0:
        sys.exit(result.returncode)


def build_dir_for(target: str) -> Path:
    return project_root() / "build" / target


def ensure_configured(target: str) -> None:
    if not (build_dir_for(target) / "CMakeCache.txt").exists():
        run(["cmake", "--preset", target])


def resolve_baud(cli_baud, parser: argparse.ArgumentParser) -> int:
    if cli_baud is not None:
        baud = cli_baud
    else:
        env_baud = os.environ.get("NEON_MDF_SERIAL_BAUD", "").strip()
        if not env_baud:
            baud = DEFAULT_SERIAL_BAUD
        else:
            try:
                baud = int(env_baud)
            except ValueError:
                parser.error(f"invalid NEON_MDF_SERIAL_BAUD value: {env_baud!r}")
    if baud <= 0:
        parser.error("baud must be a positive integer")
    return baud


def detect_port_simple():
    """Select the only USB serial port, without sending probe bytes."""
    try:
        import serial.tools.list_ports
    except ImportError:
        # Explicit -p/NEON_MDF_SERIAL_PORT remains dependency-free on POSIX.
        return None

    candidates = [p.device for p in serial.tools.list_ports.comports() if p.vid is not None]
    return candidates[0] if len(candidates) == 1 else None


def resolve_port(cli_port) -> str:
    if cli_port:
        return cli_port
    if os.environ.get("NEON_MDF_SERIAL_PORT"):
        return os.environ["NEON_MDF_SERIAL_PORT"]

    port = detect_port_simple()
    if not port:
        print(
            "error: cannot select a unique serial port; pass -p/--port or NEON_MDF_SERIAL_PORT.",
            file=sys.stderr,
        )
        sys.exit(1)
    print(f"use serial port: {port}")
    return port


def find_cmake_size(build_dir: Path) -> str:
    cache_file = build_dir / "CMakeCache.txt"
    if cache_file.exists():
        for line in cache_file.read_text(encoding="utf-8", errors="replace").splitlines():
            if line.startswith("CMAKE_SIZE:"):
                value = line.split("=", 1)[1].strip()
                if value and not value.endswith("-NOTFOUND"):
                    return value
    return "arm-none-eabi-size"


def find_linked_elfs(build_dir: Path) -> list:
    elfs = []
    if not build_dir.exists():
        return elfs
    for path in sorted(build_dir.iterdir()):
        if not path.is_file() or path.suffix in NON_ELF_SUFFIXES:
            continue
        with path.open("rb") as f:
            if f.read(4) == b"\x7fELF":
                elfs.append(path)
    return elfs


def action_build(target: str) -> None:
    ensure_configured(target)
    run(["cmake", "--build", "--preset", target])


def action_flash(target: str, resolved_port: str, baud: int, cmake_target: str = "flash") -> None:
    ensure_configured(target)
    env = dict(
        os.environ,
        NEON_MDF_SERIAL_PORT=resolved_port,
        NEON_MDF_SERIAL_BAUD=str(baud),
    )
    run(["cmake", "--build", "--preset", target, "--target", cmake_target], env=env)


def action_monitor(target: str, resolved_port: str, monitor_baud=None) -> None:
    ensure_configured(target)
    env = dict(os.environ, NEON_MDF_SERIAL_PORT=resolved_port)
    if monitor_baud is not None:
        env["NEON_MDF_MONITOR_BAUD"] = str(monitor_baud)
    run(["cmake", "--build", "--preset", target, "--target", "monitor"], env=env)


def action_menuconfig(target: str) -> None:
    ensure_configured(target)
    run(["cmake", "--build", "--preset", target, "--target", "menuconfig"])


def action_clean(target: str) -> None:
    build_dir = build_dir_for(target)
    if not (build_dir / "CMakeCache.txt").exists():
        print(f"build/{target} is not configured; nothing to clean.")
        return
    run(["cmake", "--build", "--preset", target, "--target", "clean"])


def action_size(target: str) -> None:
    build_dir = build_dir_for(target)
    elfs = find_linked_elfs(build_dir)
    if not elfs:
        action_build(target)
        elfs = find_linked_elfs(build_dir)
    if not elfs:
        print(f"error: no linked ELF found in {build_dir}", file=sys.stderr)
        sys.exit(1)
    size_tool = find_cmake_size(build_dir)
    for elf in elfs:
        run([size_tool, elf])


def main() -> None:
    parser = argparse.ArgumentParser(
        description="neon-mdf CLI, similar to idf.py: build/flash/monitor/menuconfig/clean/size.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("--version", action="version", version=f"NEON-MDF SDK {sdk_version()}")
    parser.add_argument("-t", "--target", help="Device preset from CMakePresets.json (e.g. GT32U2086).")
    parser.add_argument("-p", "--port", help="Serial port, e.g. /dev/ttyUSB0 or COM3.")
    parser.add_argument(
        "-b", "--baud", type=int,
        help=f"Programming baud matching ROMCODE (default: {DEFAULT_SERIAL_BAUD}, or NEON_MDF_SERIAL_BAUD).",
    )
    parser.add_argument(
        "--monitor-baud", type=int,
        help=f"Application UART baud (default: {DEFAULT_SERIAL_BAUD}), independent of programming baud.",
    )
    parser.add_argument(
        "actions", nargs="+", choices=ALL_ACTIONS,
        help="action(s) to run sequentially.",
    )
    args = parser.parse_args()

    if "set-target" in args.actions:
        if not args.target:
            print(
                "error: 'set-target' requires -t/--target, e.g. neon_mdf.py -t GT32U2086 set-target",
                file=sys.stderr,
            )
            sys.exit(1)
        save_target(args.target)
        args.actions = [a for a in args.actions if a != "set-target"]
        if not args.actions:
            return

    target = resolve_target(args.target)

    if args.monitor_baud is not None and args.monitor_baud <= 0:
        parser.error("monitor-baud must be a positive integer")

    needs_flash = any(a in args.actions for a in ("flash", "flash-uart-gt32u2086"))
    baud = resolve_baud(args.baud, parser) if needs_flash else None

    needs_port = needs_flash or "monitor" in args.actions
    resolved_port = resolve_port(args.port) if needs_port else None

    for action in args.actions:
        if action == "build":
            action_build(target)
        elif action == "flash":
            action_flash(target, resolved_port, baud, cmake_target="flash")
        elif action == "flash-uart-gt32u2086":
            action_flash(target, resolved_port, baud, cmake_target="flash_uart_gt32u2086")
        elif action == "monitor":
            action_monitor(target, resolved_port, args.monitor_baud)
        elif action == "menuconfig":
            action_menuconfig(target)
        elif action == "clean":
            action_clean(target)
        elif action == "size":
            action_size(target)


if __name__ == "__main__":
    main()
