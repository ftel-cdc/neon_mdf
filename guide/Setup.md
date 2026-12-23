# Development Environment Setup

This guide prepares the build and flashing tools for NEON-MDF on Linux, macOS, and Windows. Afterward, return to the [README](../README.md) or [Your First Application](FirstApp.md) to build and run firmware.

## 1. Required Tools

| Tool | Requirement |
|---|---|
| Arm GNU Toolchain | `arm-none-eabi-gcc`, `g++`, `objcopy`, `objdump`, `size`, and newlib (`nano.specs`, `nosys.specs`) |
| CMake | **3.25 or later** (required for CMakePresets v6 `include`) |
| Ninja | Available in `PATH` |
| Python | **3.10 or later**, with `venv` and `pip` |
| Git | Clone the repository |

CMSIS-Core and FreeRTOS-Kernel are vendored in the repository. Python packages from `neon-mdf/tools/requirements.txt` provide YAML parsing (`PyYAML`), Kconfig (`kconfiglib`), and serial port access (`pyserial`, required on Windows and for auto port detection; Linux/macOS UART flashing uses POSIX `termios` when the port is specified explicitly).

## 2. Install Host Tools

### Linux (Ubuntu / Debian)

```sh
sudo apt update
sudo apt install git cmake ninja-build python3 python3-venv python3-pip \
  gcc-arm-none-eabi libnewlib-arm-none-eabi
```

If your distro provides CMake older than 3.25, install a newer release from [cmake.org/download](https://cmake.org/download/) and place it in `PATH`. For other distributions, install equivalent packages or download [Arm GNU Toolchain](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads) (`arm-none-eabi`).

Grant serial port access (log out and back in afterward):

```sh
sudo usermod -aG dialout "$USER"
```

### macOS

Using [Homebrew](https://brew.sh/):

```sh
brew install git cmake ninja python
brew install --cask gcc-arm-embedded
```

USB–UART adapters appear as `/dev/cu.usbserial-*` or `/dev/cu.usbmodem*`.

### Windows (PowerShell or CMD)

Install each tool and add it to `PATH`:

1. [Git for Windows](https://git-scm.com/downloads/win)
2. [Python 3.10+](https://www.python.org/downloads/windows/) (with `pip` and `venv`)
3. [CMake 3.25+](https://cmake.org/download/)
4. [Ninja](https://github.com/ninja-build/ninja/releases) (`ninja.exe` in `PATH`)
5. [Arm GNU Toolchain](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads) (`arm-none-eabi` for Windows, with newlib)

Open a new terminal after installation. Serial ports appear as `COMx` in Device Manager.

## 3. Create the Python Virtual Environment

From the repository root:

```sh
python3 -m venv .venv
```

Activate `.venv`:

| Shell | Command |
|---|---|
| Linux / macOS (Bash, Zsh) | `. .venv/bin/activate` |
| Windows PowerShell | `.\.venv\Scripts\Activate.ps1` |
| Windows CMD | `.venv\Scripts\activate.bat` |

Install SDK Python dependencies and verify imports:

```sh
python -m pip install -r neon-mdf/tools/requirements.txt
python -c "import yaml, kconfiglib, serial; print('Python dependencies: OK')"
```

For signed firmware builds (`NEON_MDF_SECURE_BOOT=ON`), also install `cryptography`:

```sh
python -m pip install cryptography
```

If you ran CMake before activating `.venv`, reconfigure with `--fresh` or specify `-DPython3_EXECUTABLE=/abs/path/to/.venv/bin/python` (on Windows, `.../Scripts/python.exe`).

## 4. Verify the Toolchain and First Build

```sh
arm-none-eabi-gcc --version
arm-none-eabi-gcc -print-file-name=nano.specs
arm-none-eabi-gcc -print-file-name=nosys.specs
cmake --version
ninja --version
python --version
```

Both `-print-file-name` checks must print full file paths (not just `nano.specs` / `nosys.specs`). Then verify a full build:

```sh
cd examples/Printf_Log
cmake --preset GT32U2086
cmake --build --preset GT32U2086
```

This produces `build/GT32U2086/printf_log_image.bin`. Continue with [GT32U2086 Boot and Flashing](targets/gt32u2086/BootAndFlashing.md) to program a board.

## 5. Setting `NEON_MDF_PATH`

Bundled examples locate the SDK automatically at `../../neon-mdf`. For standalone projects outside the repository or when running `neon_mdf.py`, export `NEON_MDF_PATH`:

```sh
# Bash / Zsh (from repo root — must be sourced)
. neon-mdf/export.sh
```

```powershell
# PowerShell (from repo root)
$env:NEON_MDF_PATH = (Resolve-Path .\neon-mdf).Path
```

You can also pass `-DNEON_MDF_PATH=/abs/path/to/neon-mdf` directly to CMake.

## 6. VS Code (Optional)

Install [VS Code](https://code.visualstudio.com/) with Microsoft C/C++ and CMake Tools, plus the **NEON-MDF Tools** extension. Node.js (`npm`) is only required if building the extension from source. See [VS Code Guide](VSCode.md).
