# GT32U2086 Boot Modes, Packaging, and UART Flashing

After power-on or reset, GT32U2086 executes BootROM v5 first. BootROM samples `SYSCSR_STATUS[2:0]` (set by physical pins/jumpers/switches on your board) to choose the boot path. Host software cannot change boot strap pins.

## 1. Boot Modes

| `STATUS[2:0]` | `MODE[1:0]` | `BOOT` | Boot Mode | Image Profile | Execution Location |
|---|---|---|---|---|---|
| `000` | `00` | `0` | Internal Flash | `normal` (`0x00020000`) | Internal Flash |
| `100` | `10` | `0` | USART update | `normal` (`0x00020000`) | Programs Internal Flash, then runs it |
| `101` | `10` | `1` | QSPI indirect update | `normal` (`0x00020000`) | Copies external QSPI to Internal Flash, then runs it |
| `111` | `11` | `1` | QSPI XIP | `xip` (`0x30000000`) | Runs directly from external QSPI Flash |

Other codes (`001`, `010`, `011`, `110`) are invalid; BootROM loops back to reset sampling. Keep boot straps stable across reset. BootROM does not fall back to another boot source when an image check fails, and does not send NACK/error codes over UART.

## 2. Firmware Image Format and Profiles

`neon_mdf_add_executable()` packages every GT32U2086 target automatically via `neon-mdf/cmake/targets/gt32u2086.cmake`, `neon-mdf/cmake/gt32u2086_image.cmake`, and `neon-mdf/tools/gt32u2086_image.py`:

```text
[128-byte BootROM v5 header][Application vector table][Application code & rodata/data init]
```

| Artifact | Profile `normal` (`-DNEON_MDF_PROFILE=normal`) | Profile `xip` (`-DNEON_MDF_PROFILE=xip`) |
|---|---|---|
| Raw payload | `<app>.bin` | `<app>_xip.bin` |
| Packaged BootROM image | `<app>_image.bin` | `<app>_image_xip.bin` |
| Signed image (`NEON_MDF_SECURE_BOOT=ON`) | `<app>_image_signed.bin` | Not supported by BootROM v5 |
| Image base / Vector base | `0x00020000` / `0x00020080` | `0x30000000` / `0x30000080` |
| Max size (header + payload) | `0x80000` (512 KB) | `0x40000` (256 KB XIP window) |

Always flash the packaged `*_image*.bin` file, never the raw `<app>.bin` or ELF. Set firmware version with `-DNEON_MDF_GT32U2086_APP_VERSION=1.2.3` (default `0.0.1`).

### Building `normal` vs `xip`

```sh
# Normal profile (Internal Flash, modes 000 / 100 / 101)
cmake --preset GT32U2086
cmake --build --preset GT32U2086

# XIP profile (External QSPI XIP, mode 111) in a separate build directory
cmake --preset GT32U2086 -B build/GT32U2086-xip -DNEON_MDF_PROFILE=xip
cmake --build build/GT32U2086-xip
```

The linked address must match the image header; never rewrite the header base of a `normal` image to turn it into an XIP image. Inspect or validate any image offline without opening a serial port:

```sh
python3 neon-mdf/tools/gt32u2086_image.py info /path/to/app_image.bin
python3 neon-mdf/tools/gt32u2086_flash.py --image /path/to/app_image.bin --check-only
```

## 3. UART Flashing (Mode `100`)

`neon-mdf/tools/gt32u2086_flash.py` (with `neon-mdf/tools/gt32u2086_uart.py`) implements the BootROM v5 USART update protocol (8N1, no flow control). OpenOCD is not required.

- **Linux/macOS**: Uses POSIX `termios`/`select` from the Python standard library when the serial port is specified explicitly (no `pyserial` required).
- **Windows / auto port detection**: Uses `pyserial` (installed via `neon-mdf/tools/requirements.txt`).

### Wiring and Preparation

1. On `GT32U2086-TEST_0.1`, connect the onboard `CH343P` USB–UART port (wired to `UART0`: `PC0` pin 51 TX, `PC1` pin 52 RX). With an external adapter, connect adapter TX → board RX, adapter RX → board TX, and common GND at the board's logic voltage.
2. Close any other serial monitor holding the port.
3. Select boot mode **`100`** on the board.
4. Ensure board NVR policy matches whether you are flashing an unsigned or signed image (see [Secure Boot](SecureBoot.md)).

### Flash via CMake

Serial port and baud are passed at **execution time** (not stored in CMake cache). Programming baud defaults to **`115200`** and can be overridden via `NEON_MDF_SERIAL_BAUD` (for example `19200` if your board ROMCODE uses 19200):

```sh
# From an application directory such as examples/Printf_Log/
cmake -E env \
  NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 \
  cmake --build --preset GT32U2086 --target flash
```

On Windows PowerShell/CMD, enter the command on one line with `COMx` (e.g., `NEON_MDF_SERIAL_PORT=COM3`). Pass `NEON_MDF_SERIAL_BAUD=<baud>` if your board/FPGA bitstream uses a non-default BootROM baud rate.

- `flash` is the generic target (`flash_uart_gt32u2086` and `<app>_flash_uart_gt32u2086` remain available; use `<app>_flash_uart_gt32u2086` when a project defines multiple executables).
- When the tool prints `[WAIT] UART is ready. Press Ctrl+C to cancel.`, press **RESET** on the board.
- BootROM requests 4-byte offsets sequentially, erases/programs Internal Flash, verifies CRC/signature/vectors, writes the header, and sends `0xFFFFFFFF`.
- Upon `[PASS] Image transfer completed`, BootROM immediately hands off to the newly flashed application. Switch straps to **`000`** before future resets so the board boots from Internal Flash directly.

### Flash and Monitor via `neon_mdf.py` CLI or Direct Tool

Using `neon_mdf.py` from the application directory (runs `build`, `flash`, and `monitor` sequentially; baud defaults to `115200`, legacy `flash-uart-gt32u2086` remains supported, and `clean`/`size` actions are also available):

```sh
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" -p /dev/ttyUSB0 build flash monitor
```

To override programming or monitor baud explicitly:

```sh
python3 "$NEON_MDF_PATH/tools/neon_mdf.py" -p /dev/ttyUSB0 -b 115200 --monitor-baud 115200 build flash monitor
```

To keep the serial port open seamlessly across BootROM handoff so early boot logs are not missed, pass `--monitor` directly to `gt32u2086_flash.py`:

```sh
python3 neon-mdf/tools/gt32u2086_flash.py \
  --port /dev/ttyUSB0 \
  --image /path/to/app_image.bin \
  --monitor
```

### Standalone Serial Monitor

```sh
cmake -E env \
  NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 \
  NEON_MDF_MONITOR_BAUD=115200 \
  cmake --build --preset GT32U2086 --target monitor
```

`serial_monitor` is also provided as an alias for `monitor`. Press `Ctrl+C` to exit. Application UART baud is independent of ROMCODE flashing baud.

### Runtime Tuning Parameters

| Environment Variable | `gt32u2086_flash.py` Flag | Default | Purpose |
|---|---|---|---|
| `NEON_MDF_SERIAL_PORT` | `--port` | — | Serial device (`/dev/ttyUSB0`, `COM3`, `/dev/cu.usbserial-*`) |
| `NEON_MDF_SERIAL_BAUD` | `--baud` | `115200` | ROMCODE UART baud rate (default; override e.g. to `19200` if board ROMCODE differs) |
| `NEON_MDF_MONITOR_BAUD` | `--monitor-baud` | `115200` | Application UART monitor baud rate |
| `NEON_MDF_UART_BYTE_GAP_MS` | `--byte-gap-ms` | `2` | Inter-byte delay in ms within each 4-byte response (`0` sends full word at once; revert to `2` if retries occur) |
| `NEON_MDF_UART_LOG` | `--log-mode` | `full` | `full` logs every RX/TX word; `progress` shows percentage only |

Additional direct CLI options on `gt32u2086_flash.py`: `--version`, `--list-boot-modes`, `--check-only`, `--monitor`, `--monitor-only`, `--timeout` (default 300 s per request to cover Flash erase), `--wait-timeout`, and `--hex-format byte|word` (for `.hex`/`.mem` token files; not Intel HEX).

## 4. Other Boot Modes (`000`, `101`, `111`)

- **Mode `000` (Internal Flash)**: Select `000` and reset. BootROM validates the image at `0x00020000` (header, CRC, vectors, NVR policy) and jumps to the application. Do not run the UART flasher in mode `000`.
- **Mode `101` (QSPI Indirect Copy to Internal Flash)**: Build with profile **`normal`**, program `<app>_image.bin` at offset `0` of the external QSPI NOR using an external programmer, select `101`, and reset. BootROM copies and validates the image into Internal Flash and runs it. Switch to `000` afterwards to avoid recopying on every reset.
- **Mode `111` (QSPI XIP)**: Build with profile **`xip`**, program `<app>_image_xip.bin` at offset `0` of the external QSPI NOR (`0x30000000` is the CPU AHB mapping, not the flash chip offset), select `111`, and reset. Keep `111` for subsequent boots. Note that BootROM v5 does **not** perform NVR signature authentication on XIP images, and the UART loader rejects XIP images before opening the port.

## 5. Troubleshooting

| Symptom | What to Check |
|---|---|
| Missing port error | Pass `NEON_MDF_SERIAL_PORT` (or `-p` to `neon_mdf.py`); override `NEON_MDF_SERIAL_BAUD` if ROMCODE differs from `115200` |
| Cannot open serial port | Verify device path, permissions (`dialout` group on Linux), and close other serial monitors |
| Waiting after RESET, no `[RX]` | Confirm boot mode `100`, TX/RX crossover and GND, ROMCODE baud rate, and reset pulse |
| Repeated `[RETRY]` messages | Check signal integrity/baud and keep `NEON_MDF_UART_BYTE_GAP_MS=2` |
| Timeout after header or at 100% | BootROM rejected CRC, signature, vectors, or NVR policy (BootROM does not send NACKs) |
| XIP image rejected by flasher | USART update writes Internal Flash only; use an external programmer for QSPI XIP (`111`) |
| No application logs after flash | Confirm `CONFIG_NEON_MDF_DRIVER_UART=y`, actual clock setting (`CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ` / `NEON_PRINTF_FIXED_CLOCK_HZ` / `NEON_APP_FIXED_CLOCK_HZ`), and monitor baud |
