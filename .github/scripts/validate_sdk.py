#!/usr/bin/env python3
"""Build and validate the SDK without changing example configurations or using a board."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile

REPO = Path(__file__).resolve().parents[2]
SDK = REPO / "neon-mdf"
sys.path.insert(0, str(SDK / "tools"))

import gt32u2086_image  # noqa: E402

NON_ELF_SUFFIXES = frozenset({
    ".bin", ".map", ".hex", ".log", ".cmake", ".txt", ".json", ".ninja",
})

SNAPSHOT_FILES = (
    (
        "include/GT32U2086.h",
        SDK / "arch/CortexM/CMSIS/Device/GT32U2086/Include/GT32U2086.h",
    ),
    (
        "include/mcu_device.h",
        SDK / "arch/CortexM/CMSIS/Device/GT32U2086/Include/mcu_device.h",
    ),
    (
        "startup_GT32U2086.s",
        SDK / "arch/CortexM/CMSIS/Device/GT32U2086/Source/gcc/startup_GT32U2086.s",
    ),
    (
        "GT32U2086_FLASH.ld",
        SDK / "arch/CortexM/CMSIS/Device/GT32U2086/Source/gcc/linker/GT32U2086_FLASH.ld",
    ),
    (
        "GT32U2086.svd",
        SDK / "mcu-description/generated/GT32U2086.svd",
    ),
    (
        "GT32U2086_image.cmake",
        SDK / "mcu-description/generated/GT32U2086_image.cmake",
    ),
)


def audit_object(path, objdump="arm-none-eabi-objdump"):
    return gt32u2086_image.audit_word_access(path, objdump)


def find_linked_elfs(output):
    elfs = []
    for path in sorted(output.iterdir()):
        if not path.is_file() or path.suffix in NON_ELF_SUFFIXES:
            continue
        with path.open("rb") as f:
            if f.read(4) == b"\x7fELF":
                elfs.append(path)
    return elfs


def run(command, cwd, log, expect=0):
    result = subprocess.run(
        [str(x) for x in command],
        cwd=cwd,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    with log.open("a", encoding="utf-8") as out:
        out.write("$ " + " ".join(str(x) for x in command) + "\n" + result.stdout)
    if result.returncode != expect:
        raise RuntimeError(
            f"{command[0]} exited {result.returncode}, expected {expect}: {log}\n"
            f"{result.stdout[-4000:]}"
        )
    return result.stdout


def prepare(source, destination):
    shutil.copytree(
        source,
        destination,
        ignore=shutil.ignore_patterns("build", "sdkconfig.old", "__pycache__"),
    )
    presets_path = destination / "CMakePresets.json"
    if presets_path.exists():
        # Preserve each example's real CMakePresets.json while rebasing relative SDK paths.
        rel_sdk = os.path.relpath(SDK, destination).replace("\\", "/")
        text = presets_path.read_text(encoding="utf-8")
        text = text.replace("../../neon-mdf", rel_sdk)
        presets_path.write_text(text, encoding="utf-8")


def check_generated_snapshots(root):
    """Verify tracked GT32U2086 snapshots match generate.py --profile normal."""
    gen_dir = root / "snapshot-sync"
    log = root / "snapshot-sync.log"
    run(
        [
            sys.executable,
            SDK / "mcu-description/tools/generate.py",
            "--device",
            "GT32U2086",
            "--profile",
            "normal",
            "--output-dir",
            gen_dir,
        ],
        REPO,
        log,
    )
    mismatches = []
    for rel_generated, tracked in SNAPSHOT_FILES:
        generated = gen_dir / rel_generated
        if not generated.exists():
            mismatches.append(f"missing generated file: {rel_generated}")
            continue
        if not tracked.exists():
            mismatches.append(f"missing tracked snapshot: {tracked.relative_to(REPO)}")
            continue
        if generated.read_bytes() != tracked.read_bytes():
            mismatches.append(str(tracked.relative_to(REPO)))
    if mismatches:
        raise RuntimeError(
            "In-tree generated snapshots are out of sync with generate.py --profile normal:\n"
            + "\n".join(f"  - {item}" for item in mismatches)
        )
    print(f"[PASS] generated-snapshot sync ({len(SNAPSHOT_FILES)} files match generate.py)", flush=True)


def run_image_tool_unit_checks(root, probe_obj, skip_signed=False):
    """Lightweight CLI and helper checks for gt32u2086_image.py and gt32u2086_secure_image.py."""
    unit_dir = root / "image-tool-tests"
    unit_dir.mkdir(parents=True, exist_ok=True)
    log = root / "image-tool-tests.log"
    image_tool = SDK / "tools/gt32u2086_image.py"
    secure_tool = SDK / "tools/gt32u2086_secure_image.py"

    # 1. Word-access audit CLI must reject the known halfword-load probe.
    run([sys.executable, image_tool, "--audit-word-access", probe_obj], unit_dir, log, expect=1)

    # 2. NVR: secure-mode 1 without --key must be rejected (prevents bricking).
    nvr_bad = unit_dir / "nvr_bad.bin"
    run(
        [sys.executable, image_tool, "nvr", "--secure-mode", "1", "-o", nvr_bad],
        unit_dir,
        log,
        expect=1,
    )
    if nvr_bad.exists():
        raise RuntimeError("nvr --secure-mode 1 without --key created an output file")

    # 3. NVR: secure-mode 0 without --key succeeds and produces two 512-byte slots.
    nvr_open = unit_dir / "nvr_open.bin"
    run(
        [sys.executable, image_tool, "nvr", "--secure-mode", "0", "-o", nvr_open],
        unit_dir,
        log,
    )
    if nvr_open.stat().st_size != 2 * gt32u2086_image.NVR_SLOT_SIZE:
        raise RuntimeError(f"Unexpected NVR size: {nvr_open.stat().st_size}")

    # 4. Build a minimal valid payload and verify describe() rejects Reset_Handler inside vector table.
    vector_base = gt32u2086_image.FLASH_IMAGE_BASE + gt32u2086_image.HEADER_SIZE
    valid_reset = (vector_base + gt32u2086_image.PAYLOAD_MIN) | 1
    payload = struct.pack("<II", gt32u2086_image.APP_RAM_END, valid_reset)
    payload += b"\x00" * (gt32u2086_image.PAYLOAD_MIN - len(payload))
    payload += struct.pack("<II", 0xBF30E7FE, 0x46C046C0)
    payload_bin = unit_dir / "dummy.bin"
    payload_bin.write_bytes(payload)

    unsigned_img = unit_dir / "dummy_image.bin"
    run(
        [sys.executable, image_tool, "image", "-i", payload_bin, "-o", unsigned_img],
        unit_dir,
        log,
    )
    run([sys.executable, image_tool, "info", unsigned_img], unit_dir, log)

    # Corrupt Reset_Handler to point inside the vector table (below vector_base + PAYLOAD_MIN).
    bad_reset_img = bytearray(unsigned_img.read_bytes())
    struct.pack_into("<I", bad_reset_img, gt32u2086_image.HEADER_SIZE + 4, (vector_base + 8) | 1)
    _, problems = gt32u2086_image.describe(bytes(bad_reset_img))
    if not any("Reset_Handler" in p for p in problems):
        raise RuntimeError("describe() failed to reject Reset_Handler inside the vector table")

    # 5. gt32u2086_secure_image.py must require explicit --key.
    run(
        [sys.executable, secure_tool, unsigned_img, "-o", unit_dir / "missing_key_signed.bin"],
        unit_dir,
        log,
        expect=2,
    )

    if skip_signed:
        print("[PASS] gt32u2086_image.py unit checks (crypto checks skipped)", flush=True)
        return None

    from cryptography.hazmat.primitives import serialization
    from cryptography.hazmat.primitives.asymmetric import ec

    # 6. Ephemeral P-256 key generation, signing, public/private key verify, and NVR secure-mode 1.
    key_pem = unit_dir / "ephemeral_p256.pem"
    pub_pem = unit_dir / "ephemeral_p256_pub.pem"
    other_pub_pem = unit_dir / "other_p256_pub.pem"
    p384_pem = unit_dir / "wrong_curve_p384.pem"

    run([sys.executable, image_tool, "genkey", "-o", key_pem], unit_dir, log)
    priv = gt32u2086_image.load_private_key(key_pem)
    pub_pem.write_bytes(
        priv.public_key().public_bytes(
            serialization.Encoding.PEM,
            serialization.PublicFormat.SubjectPublicKeyInfo,
        )
    )
    other_pub_pem.write_bytes(
        ec.generate_private_key(ec.SECP256R1()).public_key().public_bytes(
            serialization.Encoding.PEM,
            serialization.PublicFormat.SubjectPublicKeyInfo,
        )
    )
    p384_pem.write_bytes(
        ec.generate_private_key(ec.SECP384R1()).private_bytes(
            serialization.Encoding.PEM,
            serialization.PrivateFormat.PKCS8,
            serialization.NoEncryption(),
        )
    )

    signed_img = unit_dir / "dummy_image_signed.bin"
    run(
        [sys.executable, secure_tool, unsigned_img, "--key", key_pem, "-o", signed_img],
        unit_dir,
        log,
    )
    # Verify with BOTH PEM public key and PEM private key; reject mismatched public key.
    run([sys.executable, image_tool, "info", signed_img, "--key", pub_pem], unit_dir, log)
    run([sys.executable, image_tool, "info", signed_img, "--key", key_pem], unit_dir, log)
    run([sys.executable, image_tool, "info", signed_img, "--key", other_pub_pem], unit_dir, log, expect=1)

    # NVR secure-mode 1 succeeds with valid P-256 private or public key, rejects P-384 key.
    nvr_sec_priv = unit_dir / "nvr_sec_priv.bin"
    nvr_sec_pub = unit_dir / "nvr_sec_pub.bin"
    run(
        [sys.executable, image_tool, "nvr", "--secure-mode", "1", "--key", key_pem, "-o", nvr_sec_priv],
        unit_dir,
        log,
    )
    run(
        [sys.executable, image_tool, "nvr", "--secure-mode", "1", "--key", pub_pem, "-o", nvr_sec_pub],
        unit_dir,
        log,
    )
    if nvr_sec_priv.read_bytes() != nvr_sec_pub.read_bytes():
        raise RuntimeError("NVR output differed between P-256 private and public key inputs")
    run(
        [sys.executable, image_tool, "nvr", "--secure-mode", "1", "--key", p384_pem, "-o", unit_dir / "nvr_p384.bin"],
        unit_dir,
        log,
        expect=1,
    )

    print("[PASS] gt32u2086_image.py & gt32u2086_secure_image.py unit checks", flush=True)
    return key_pem, pub_pem


def build(app, output, profile="normal", build_type="Debug", signed=False,
          signing_key=None, pass_sdk_path=True):
    log = output.parent / (output.name + ".log")
    cmd = [
        "cmake", "--preset", "GT32U2086", "-B", output,
        f"-DPython3_EXECUTABLE={sys.executable}",
        f"-DNEON_MDF_PROFILE={profile}",
        f"-DCMAKE_BUILD_TYPE={build_type}",
        f"-DNEON_MDF_SECURE_BOOT={'ON' if signed else 'OFF'}",
    ]
    if signed and signing_key is not None:
        cmd.append(f"-DNEON_MDF_SIGNING_KEY={signing_key}")
    if pass_sdk_path:
        cmd.append(f"-DNEON_MDF_PATH={SDK}")
    run(cmd, app, log)
    run(["cmake", "--build", output, "-j", "4"], app, log)

    objects = sorted(set(output.rglob("*.obj")) | set(output.rglob("*.o")))
    objects = [p for p in objects if any(part.endswith(".dir") for part in p.parts)]
    if not objects:
        raise RuntimeError(f"No firmware objects found in {output}")
    elfs = find_linked_elfs(output)
    if not elfs:
        raise RuntimeError(f"No linked ELF found in {output}")

    findings = [finding for obj in objects for finding in audit_object(obj)]
    findings += [finding for elf in elfs for finding in audit_object(elf)]
    with log.open("a", encoding="utf-8") as out:
        out.write(
            "\n".join(findings)
            if findings
            else f"[PASS] word-access audit: {len(objects)} objects + {len(elfs)} ELF\n"
        )
    if findings:
        raise RuntimeError("Narrow-access instruction candidates:\n" + "\n".join(findings))

    pattern = "*_image_signed.bin" if signed else "*_image_xip.bin" if profile == "xip" else "*_image.bin"
    images = sorted(output.glob(pattern))
    if len(images) != 1:
        raise RuntimeError(f"Expected one boot image in {output}, found {images}")
    run([sys.executable, SDK / "tools/gt32u2086_flash.py", "--image", images[0], "--check-only"], app, log)
    print(f"[PASS] {app.name}: {build_type}/{profile}{'/signed' if signed else ''}", flush=True)
    return images[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work-dir", type=Path, help="Keep build outputs/logs here (must be empty)")
    parser.add_argument("--skip-signed", action="store_true", help="Skip Secure Boot signing tests when cryptography is unavailable")
    args = parser.parse_args()

    root = args.work_dir.resolve() if args.work_dir else Path(tempfile.mkdtemp(prefix="neon-sdk-check-"))
    root.mkdir(parents=True, exist_ok=True)
    if any(root.iterdir()):
        parser.error("--work-dir must be empty")
    print(f"Validation outputs: {root}", flush=True)

    # Verify in-tree generated snapshots match generate.py --profile normal.
    check_generated_snapshots(root)

    # Prove the word-access guard detects an actual narrow SRAM access.
    probe = root / "narrow_probe.c"
    probe.write_text("#include <stdint.h>\nvolatile uint16_t sample;\nuint32_t read_sample(void) { return sample; }\n")
    probe_obj = root / "narrow_probe.o"
    run(
        ["arm-none-eabi-gcc", "-mcpu=cortex-m0", "-mthumb", "-O2", "-c", probe, "-o", probe_obj],
        root,
        root / "audit-probe.log",
    )
    if not audit_object(probe_obj):
        raise RuntimeError("Word-access audit missed the negative probe")
    print("[PASS] audit rejects a known halfword SRAM load", flush=True)

    # Unit checks for gt32u2086_image.py and gt32u2086_secure_image.py.
    signing_keys = run_image_tool_unit_checks(root, probe_obj, skip_signed=args.skip_signed)

    # Dynamically discover and build ALL examples in Debug.
    apps = {}
    for source in sorted((REPO / "examples").iterdir()):
        if (source / "CMakePresets.json").exists():
            app = root / source.name
            prepare(source, app)
            apps[source.name] = app
            build(app, app / "build/GT32U2086")

    # Regression: CLI and direct CMake builds must both see changed sdkconfig.
    app = apps["Printf_Log"]
    config = app / "sdkconfig"
    original_cfg = config.read_text(encoding="utf-8")
    if "# CONFIG_NEON_MDF_DRIVER_ADC is not set" in original_cfg:
        toggled_on = original_cfg.replace("# CONFIG_NEON_MDF_DRIVER_ADC is not set", "CONFIG_NEON_MDF_DRIVER_ADC=y")
        toggled_off = original_cfg
    else:
        toggled_on = original_cfg + "\nCONFIG_NEON_MDF_DRIVER_ADC=y\n"
        toggled_off = original_cfg
    log = root / "config-refresh.log"
    config.write_text(toggled_on, encoding="utf-8")
    run([sys.executable, SDK / "tools/neon_mdf.py", "build"], app, log)
    header = app / "build/GT32U2086/config/sdkconfig.h"
    if "#define CONFIG_NEON_MDF_DRIVER_ADC 1" not in header.read_text(encoding="utf-8"):
        raise RuntimeError("CLI build retained a stale sdkconfig.h")
    config.write_text(toggled_off, encoding="utf-8")
    run(["cmake", "--build", "--preset", "GT32U2086"], app, log)
    if "#define CONFIG_NEON_MDF_DRIVER_ADC 1" in header.read_text(encoding="utf-8"):
        raise RuntimeError("CMake build retained a stale sdkconfig.h")
    print("[PASS] CLI and CMake apply sdkconfig edits", flush=True)

    # Separate build directories may configure/build profiles concurrently.
    with ThreadPoolExecutor(max_workers=2) as pool:
        normal = pool.submit(build, app, app / "build/normal-isolated", "normal")
        xip = pool.submit(build, app, app / "build/xip-isolated", "xip")
        normal.result()
        xip.result()

    # Secure Boot validation using an ephemeral P-256 key in temp dir.
    if not args.skip_signed:
        key_pem, pub_pem = signing_keys
        signed_image = build(app, app / "build/signed", signed=True, signing_key=key_pem)
        run(
            [sys.executable, SDK / "tools/gt32u2086_image.py", "info", signed_image, "--key", pub_pem],
            app,
            root / "signed-verify.log",
        )
        print("[PASS] signed image verified with PEM public key", flush=True)

    # Release (-O3) word-access audit across ALL discovered examples.
    for name in sorted(apps):
        build(apps[name], apps[name] / "build/release", build_type="Release")

    # Both project templates must build after normal token replacement (without -DNEON_MDF_PATH override).
    for template in ("templates", "templates_freertos"):
        tpl_app = root / template
        prepare(SDK / "tools" / template, tpl_app)
        rel_sdk = os.path.relpath(SDK, tpl_app).replace("\\", "/")
        for path in tpl_app.rglob("*"):
            if path.is_file():
                path.write_text(
                    path.read_text(encoding="utf-8")
                    .replace("__APP_NAME__", template)
                    .replace("__NEON_MDF_RELATIVE_PATH__", rel_sdk),
                    encoding="utf-8",
                )
        build(tpl_app, tpl_app / "build/GT32U2086", pass_sdk_path=False)

    print(
        f"[PASS] {len(apps)} examples (Debug + Release), templates, snapshot sync, "
        "image tool tests, configuration refresh, concurrent profiles and signing."
    )


if __name__ == "__main__":
    main()
