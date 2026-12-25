# GT32U2086 Secure Boot

BootROM v5 authenticates internal Flash images (`normal` profile at `0x00020000`) using **ECDSA P-256 (SECP256R1)** with the fixed signing domain **`FU2-IMAGE-V1`** against the public key and security policy provisioned in internal Flash NVR.

> **Important scope notes:**
> - BootROM v5 does **not** authenticate QSPI XIP images (`0x30000000`); CMake rejects `NEON_MDF_SECURE_BOOT=ON` when `NEON_MDF_PROFILE=xip`.
> - Security records live in Flash NVR, not legacy eFuse/OTP addresses.
> - Provisioning the NVR public key and secure-mode policy on a chip is a separate factory operation; the flashing tool does not modify NVR.

## 1. Prerequisites

`cryptography` is included in `neon-mdf/tools/requirements.txt`. Install the Python requirements in the environment used by CMake:

```sh
python -m pip install -r neon-mdf/tools/requirements.txt
```

## 2. Generate a Signing Key

Never commit private signing keys to source control. Generate a local NIST P-256 (`SECP256R1`) private key outside your repository:

```sh
python3 neon-mdf/tools/gt32u2086_image.py genkey -o /path/to/gt32u2086_signing_key.pem
```

To export a standalone PEM public key for offline signature verification or CI artifacts:

```sh
openssl pkey -in /path/to/gt32u2086_signing_key.pem -pubout -out /path/to/gt32u2086_public_key.pem
```

## 3. Building Signed Firmware

When `NEON_MDF_SECURE_BOOT=ON`, you **must** pass `-DNEON_MDF_SIGNING_KEY` explicitly (there is no silent fallback to an in-repo default key). From an application directory (for example `examples/Printf_Log/`):

```sh
cmake --preset GT32U2086 \
  -DNEON_MDF_SECURE_BOOT=ON \
  -DNEON_MDF_SIGNING_KEY=/abs/path/to/gt32u2086_signing_key.pem
cmake --build --preset GT32U2086
```

This produces:

- `<app>.bin` — raw payload
- `<app>_image.bin` — unsigned BootROM image
- `<app>_image_signed.bin` — ECDSA P-256 signed BootROM image

When `NEON_MDF_SECURE_BOOT=ON`, the `flash` target (and its `flash_uart_gt32u2086` alias) automatically selects `<app>_image_signed.bin`. Reconfigure with `-DNEON_MDF_SECURE_BOOT=OFF` to return to unsigned images.

## 4. Standalone Signing, Verification, and NVR Generation

Sign an existing unsigned internal Flash image directly (`--key` is required):

```sh
python3 neon-mdf/tools/gt32u2086_secure_image.py \
  build/GT32U2086/printf_log_image.bin \
  --key /abs/path/to/gt32u2086_signing_key.pem \
  -o build/GT32U2086/printf_log_image_signed.bin
```

`gt32u2086_secure_image.py` validates that the key is NIST P-256 and verifies the ECDSA signature before atomically writing the output file.

Verify a signed image offline with either a **PEM public key** or a PEM private key:

```sh
python3 neon-mdf/tools/gt32u2086_image.py info \
  build/GT32U2086/printf_log_image_signed.bin \
  --key /abs/path/to/gt32u2086_public_key.pem
```

Generate an NVR binary image (slot 0 policy + slot 1 key, 1024 bytes) for factory provisioning or simulation:

```sh
# Non-secure policy (secure_mode = 0)
python3 neon-mdf/tools/gt32u2086_image.py nvr --secure-mode 0 -o nvr_open.bin

# Secure-boot policy (secure_mode = 1): --key is REQUIRED (accepts PEM public or private P-256 key)
python3 neon-mdf/tools/gt32u2086_image.py nvr \
  --secure-mode 1 \
  --key /abs/path/to/gt32u2086_public_key.pem \
  -o nvr_secure.bin
```

> **Brick protection:** `gt32u2086_image.py nvr` rejects `--secure-mode 1` without `--key` and rejects non-P-256 keys so you can never accidentally generate a locked all-`0xFF` key slot.

## 5. Verification Limits

`gt32u2086_flash.py --check-only` verifies the 128-byte header, size, payload CRC, and vector placement, and reports whether a signature is present. `gt32u2086_image.py info --key <pub.pem>` verifies the signature cryptographically on the host against a supplied public key, but neither tool reads the target chip's NVR; only on-device BootROM v5 execution establishes that a board authenticates the image against its programmed NVR key.
