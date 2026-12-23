# GT32U2086 Secure Boot

BootROM v5 authenticates internal Flash images (`normal` profile at `0x00020000`) using **ECDSA P-256 (SECP256R1)** with the fixed signing domain **`FU2-IMAGE-V1`** against the public key and security policy provisioned in internal Flash NVR.

> **Important scope notes:**
> - BootROM v5 does **not** authenticate QSPI XIP images (`0x30000000`); CMake rejects `NEON_MDF_SECURE_BOOT=ON` when `NEON_MDF_PROFILE=xip`.
> - Security records live in Flash NVR, not legacy eFuse/OTP addresses.
> - Provisioning the NVR public key and secure-mode policy on a chip is a separate factory operation; the flashing tool does not modify NVR.

## 1. Prerequisites

Install the optional `cryptography` package in the Python environment used by CMake:

```sh
python -m pip install cryptography
```

## 2. Building Signed Firmware

From an application directory (for example `examples/Printf_Log/`):

```sh
cmake --preset GT32U2086 -DNEON_MDF_SECURE_BOOT=ON
cmake --build --preset GT32U2086
```

This produces:

- `<app>.bin` — raw payload
- `<app>_image.bin` — unsigned BootROM image
- `<app>_image_signed.bin` — ECDSA P-256 signed BootROM image

When `NEON_MDF_SECURE_BOOT=ON`, the `flash` target (and its `flash_uart_gt32u2086` alias) automatically selects `<app>_image_signed.bin`. Reconfigure with `-DNEON_MDF_SECURE_BOOT=OFF` to return to unsigned images.

## 3. Signing Key Management

| Environment | Key Setting | Notes |
|---|---|---|
| Development / evaluation | Default (`neon-mdf/tools/key.pem`) | Shared in-repo development key; **never** use for production devices |
| Production | `-DNEON_MDF_SIGNING_KEY=/abs/path/to/prod_key.pem` | Supply an externally managed ECDSA P-256 PEM private key matching the device NVR public key |

To clear a cached key override and fall back to the default development key, reconfigure with `-DNEON_MDF_SIGNING_KEY=`.

## 4. Standalone Signing and NVR Generation

Sign an existing unsigned internal Flash image directly:

```sh
python3 neon-mdf/tools/gt32u2086_secure_image.py \
  build/GT32U2086/printf_log_image.bin \
  --key /path/to/key.pem \
  -o build/GT32U2086/printf_log_image_signed.bin
```

`gt32u2086_secure_image.py` verifies the ECDSA P-256 signature against the key's public key before atomically writing the output file.

To generate an NVR binary image for factory provisioning or simulation:

```sh
python3 neon-mdf/tools/gt32u2086_image.py nvr --secure-mode 0 -o nvr.bin
```

Pass `--key /path/to/key.pem` and `--secure-mode 1` when generating a secure-boot NVR image (run `gt32u2086_image.py nvr --help` for full options).

## 5. Verification Limits

`gt32u2086_flash.py --check-only` verifies the 128-byte header, size, payload CRC, and vector placement, and reports whether a signature is present. It cannot read the target chip's NVR public key; only on-device BootROM v5 execution establishes that a board authenticates the image.
