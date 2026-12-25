"""Load + sanity-check a devices/*.yaml file into the model.Device dataclass.

No jsonschema dependency on purpose (see schema/*.yaml for the documented
shape) - just enough validation here to fail loudly and clearly on the
mistakes that would otherwise silently produce a broken header/linker
script (duplicate addresses, duplicate IRQ numbers, missing fields).
"""
import re

import yaml

from . import model


_VALID_ACCESS = ("ro", "wo", "rw")
_VALID_REGISTER_SIZES = (8, 16, 32)
_VALID_MODIFIED_WRITE = (
    "",
    "oneToClear",
    "oneToSet",
    "oneToToggle",
    "zeroToClear",
    "zeroToSet",
    "zeroToToggle",
    "clear",
    "set",
    "modify",
)


class DeviceDescriptionError(ValueError):
    pass


def _require(d: dict, key: str, ctx: str):
    if key not in d:
        raise DeviceDescriptionError(f"Missing required field '{key}' in {ctx}")
    return d[key]


def _validate_access(access, ctx: str, allow_empty: bool = False):
    if allow_empty and access == "":
        return ""
    if access not in _VALID_ACCESS:
        raise DeviceDescriptionError(
            f"{ctx}: invalid access '{access}'; expected one of {', '.join(_VALID_ACCESS)}"
        )
    return access


def _validate_modified_write(value, ctx: str):
    if value not in _VALID_MODIFIED_WRITE:
        raise DeviceDescriptionError(
            f"{ctx}: invalid modified_write '{value}'; expected CMSIS-SVD modifiedWriteValues"
        )
    return value


def _validate_reset(reset, size: int, ctx: str):
    if type(reset) is not int or reset < 0 or reset >= (1 << size):
        raise DeviceDescriptionError(
            f"{ctx}: reset value {reset!r} does not fit in {size}-bit register"
        )
    return reset


def _load_fields(raw_fields, reg_size: int, fields_ctx: str):
    fields = []
    field_bits = 0
    field_names = set()
    for k, fl in enumerate(raw_fields):
        fctx = f"{fields_ctx}[{k}]"
        fname = _require(fl, "name", fctx)
        bit_offset = _require(fl, "bit_offset", fctx)
        bit_width = _require(fl, "bit_width", fctx)
        fctx = f"{fields_ctx}[{k}] ({fname})"
        if fname in field_names:
            raise DeviceDescriptionError(f"{fields_ctx}: duplicate field '{fname}'")
        field_names.add(fname)
        if type(bit_offset) is not int or type(bit_width) is not int or bit_offset < 0 or bit_width <= 0:
            raise DeviceDescriptionError(f"{fctx}: bit_offset must be >= 0 and bit_width must be > 0")
        if bit_offset + bit_width > reg_size:
            raise DeviceDescriptionError(f"{fctx}: bitfield exceeds {reg_size}-bit register width")
        fld_mask = ((1 << bit_width) - 1) << bit_offset
        if field_bits & fld_mask:
            raise DeviceDescriptionError(f"{fctx}: bitfield overlaps a preceding field")
        field_bits |= fld_mask
        fields.append(model.Field(
            name=fname,
            bit_offset=bit_offset,
            bit_width=bit_width,
            description=fl.get("description", ""),
            access=_validate_access(fl.get("access", ""), fctx, allow_empty=True),
            modified_write=_validate_modified_write(fl.get("modified_write", ""), fctx),
        ))
    return fields


def load_device(path: str, profile: str = "normal") -> model.Device:
    with open(path, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)

    device = _require(raw, "device", "root")
    vendor = _require(raw, "vendor", "root")
    family = _require(raw, "family", "root")
    arch = _require(raw, "arch", "root")
    if (device, family, arch) != ("GT32U2086", "GT32U2086", "cortex-m0"):
        raise DeviceDescriptionError("Only GT32U2086 / cortex-m0 is supported")
    description = raw.get("description", "")

    cpu_raw = dict(_require(raw, "cpu", "root"))
    core = _require(cpu_raw, "core", "cpu")
    revision = cpu_raw.pop("revision", "unknown")
    max_freq_hz = _require(cpu_raw, "max_freq_hz", "cpu")
    cpu_raw.pop("core", None)
    cpu_raw.pop("max_freq_hz", None)
    cpu = model.Cpu(core=core, revision=revision, max_freq_hz=max_freq_hz, extra=cpu_raw)

    memory = []
    for i, m in enumerate(raw.get("memory", [])):
        ctx = f"memory[{i}]"
        memory.append(model.MemoryRegion(
            name=_require(m, "name", ctx),
            kind=_require(m, "kind", ctx),
            address=_require(m, "address", ctx),
            size=_require(m, "size", ctx),
        ))
    _check_no_overlap(memory)

    peripherals = []
    seen_periph_base = {}
    for i, p in enumerate(raw.get("peripherals", [])):
        ctx = f"peripherals[{i}] ({p.get('name', '?')})"
        name = _require(p, "name", ctx)
        base = _require(p, "base", ctx)
        if base in seen_periph_base:
            raise DeviceDescriptionError(
                f"Peripheral '{name}' has duplicate base address 0x{base:08X} (already used by '{seen_periph_base[base]}')"
            )
        seen_periph_base[base] = name

        registers = []
        seen_offsets = {}
        for j, r in enumerate(p.get("registers", [])):
            rctx = f"{ctx}.registers[{j}]"
            rname = _require(r, "name", rctx)
            offset = _require(r, "offset", rctx)
            if type(offset) is not int or offset < 0 or (offset % 4) != 0:
                raise DeviceDescriptionError(
                    f"Peripheral '{name}': register '{rname}' offset 0x{offset:X} must be a non-negative 4-byte aligned integer"
                    if isinstance(offset, int) else
                    f"Peripheral '{name}': register '{rname}' offset {offset!r} must be a 4-byte aligned integer"
                )
            if offset in seen_offsets:
                raise DeviceDescriptionError(
                    f"Peripheral '{name}': register '{rname}' duplicates offset 0x{offset:X} (already used by '{seen_offsets[offset]}')"
                )
            seen_offsets[offset] = rname

            reg_size = r.get("size", 32)
            if reg_size not in _VALID_REGISTER_SIZES:
                raise DeviceDescriptionError(
                    f"{rctx} ({rname}): invalid register size {reg_size!r}; expected one of {_VALID_REGISTER_SIZES}"
                )
            reg_access = _validate_access(r.get("access", "rw"), f"{rctx} ({rname})")
            reg_reset = _validate_reset(r.get("reset", 0), reg_size, f"{rctx} ({rname})")
            reg_mod_write = _validate_modified_write(r.get("modified_write", ""), f"{rctx} ({rname})")
            fields_ = _load_fields(r.get("fields", []), reg_size, f"{rctx}.fields")

            aliases = []
            alias_names = set()
            for k, alias in enumerate(r.get("aliases", [])):
                actx = f"{rctx}.aliases[{k}]"
                alias_name = _require(alias, "name", actx)
                if alias_name in alias_names:
                    raise DeviceDescriptionError(
                        f"{rctx}: duplicate register alias '{alias_name}'"
                    )
                alias_names.add(alias_name)
                alias_access = _validate_access(alias.get("access", reg_access), f"{actx} ({alias_name})")
                alias_reset = _validate_reset(alias.get("reset", reg_reset), reg_size, f"{actx} ({alias_name})")
                alias_mod_write = _validate_modified_write(
                    alias.get("modified_write", reg_mod_write), f"{actx} ({alias_name})"
                )
                aliases.append(model.RegisterAlias(
                    name=alias_name,
                    access=alias_access,
                    reset=alias_reset,
                    description=alias.get("description", ""),
                    fields=_load_fields(alias.get("fields", []), reg_size, f"{actx}.fields"),
                    modified_write=alias_mod_write,
                ))
            registers.append(model.Register(
                name=rname,
                offset=offset,
                size=reg_size,
                access=reg_access,
                reset=reg_reset,
                description=r.get("description", ""),
                fields=fields_,
                aliases=aliases,
                modified_write=reg_mod_write,
            ))
        registers.sort(key=lambda r: r.offset)
        peripherals.append(model.Peripheral(
            name=name, base=base, description=p.get("description", ""), registers=registers,
            type=p.get("type", name),
        ))

    _check_shared_type_register_layout(peripherals)

    interrupts = []
    seen_irq_numbers = {}
    for i, irq in enumerate(raw.get("interrupts", [])):
        ctx = f"interrupts[{i}]"
        number = _require(irq, "number", ctx)
        name = _require(irq, "name", ctx)
        if number in seen_irq_numbers:
            raise DeviceDescriptionError(
                f"Duplicate IRQ number {number} between '{name}' and '{seen_irq_numbers[number]}'"
            )
        seen_irq_numbers[number] = name
        interrupts.append(model.Interrupt(
            number=number,
            name=name,
            description=irq.get("description", ""),
            peripheral=irq.get("peripheral", ""),
        ))
    interrupts.sort(key=lambda i: i.number)

    num_irq = cpu.extra.get("num_irq")
    if num_irq is not None and interrupts and interrupts[-1].number >= num_irq:
        raise DeviceDescriptionError(
            f"Interrupt number {interrupts[-1].number} exceeds cpu.num_irq={num_irq}"
        )

    profiles = _load_profiles(raw, memory)
    if profile not in profiles:
        raise DeviceDescriptionError(f"Unknown profile '{profile}'; supported: {', '.join(profiles)}")
    result = model.Device(
        device=device, vendor=vendor, family=family, arch=arch, description=description,
        cpu=cpu, memory=memory, peripherals=peripherals, interrupts=interrupts,
        profile=profiles[profile],
    )
    from dataclasses import replace
    from .memory_layout import validate_profile
    for params in profiles.values():
        candidate = replace(result, profile=params)
        try:
            validate_profile(candidate)
        except ValueError as exc:
            raise DeviceDescriptionError(f"profile '{params.name}': {exc}") from exc
    return result


def _load_profiles(raw, memory):
    # Devices without explicit profiles retain their normal memory selection.
    if "profile_param" not in raw:
        return {"normal": model.ProfileParam()}
    entries = raw["profile_param"]
    if not isinstance(entries, list) or not entries:
        raise DeviceDescriptionError("profile_param must be a nonempty list")
    profiles = {}
    for entry in entries:
        if not isinstance(entry, dict):
            raise DeviceDescriptionError("profile_param entries must be mappings")
        allowed = {"name", "flash", "ram"}
        if entry.keys() - allowed:
            raise DeviceDescriptionError(f"profile_param: unknown fields {sorted(entry.keys() - allowed)}")
        name = _require(entry, "name", "profile_param")
        if not isinstance(name, str) or name not in ("normal", "xip"):
            raise DeviceDescriptionError(f"Unknown profile '{name}'; supported: normal, xip")
        if name in profiles:
            raise DeviceDescriptionError(f"Duplicate profile '{name}'")
        regions = {}
        for kind in ("flash", "ram"):
            block = _require(entry, kind, f"profile '{name}'")
            regions[kind] = _load_profile_memory(block, kind, memory, f"profile '{name}'.{kind}")
        profiles[name] = model.ProfileParam(name=name, **regions)
    return profiles


def _load_profile_memory(block, kind, memory, ctx):
    if not isinstance(block, dict) or block.keys() - {"region", "description", "layout"}:
        raise DeviceDescriptionError(f"{ctx}: expected region, description, layout")
    region_name = _require(block, "region", ctx)
    regions = [m for m in memory if m.name == region_name and m.kind == kind]
    if not isinstance(region_name, str) or len(regions) != 1:
        raise DeviceDescriptionError(f"{ctx}.region: must name one {kind} region")
    region = regions[0]
    description = block.get("description", "")
    if not isinstance(description, str):
        raise DeviceDescriptionError(f"{ctx}.description must be a string")
    raw_entries = _require(block, "layout", ctx)
    if not isinstance(raw_entries, list) or not raw_entries:
        raise DeviceDescriptionError(f"{ctx}.layout must be a nonempty list")
    entries, names = [], set()
    for raw_entry in raw_entries:
        if not isinstance(raw_entry, dict) or raw_entry.keys() - {"name", "offset", "size", "usage", "description"}:
            raise DeviceDescriptionError(f"{ctx}.layout: expected name, offset, size, usage, description")
        name = _require(raw_entry, "name", ctx)
        if not isinstance(name, str) or not re.fullmatch(r"[a-z][a-z0-9_]*", name):
            raise DeviceDescriptionError(f"{ctx}.layout.name must be a lowercase identifier")
        if name in names:
            raise DeviceDescriptionError(f"{ctx}.layout: duplicate name '{name}'")
        names.add(name)
        entry_ctx = f"{ctx}.layout.{name}"
        offset = _require(raw_entry, "offset", entry_ctx)
        size = _require(raw_entry, "size", entry_ctx)
        usage = _require(raw_entry, "usage", entry_ctx)
        if type(offset) is not int or offset < 0:
            raise DeviceDescriptionError(f"{entry_ctx}.offset must be a nonnegative integer")
        if size == "remaining":
            size = region.size - offset
        if type(size) is not int or size <= 0:
            raise DeviceDescriptionError(f"{entry_ctx}.size must be positive bytes or 'remaining'")
        if offset + size > region.size:
            raise DeviceDescriptionError(f"{entry_ctx}: range exceeds region {region.name}")
        if usage not in ("reserved", "allocatable"):
            raise DeviceDescriptionError(f"{entry_ctx}.usage must be reserved or allocatable")
        desc = raw_entry.get("description", "")
        if not isinstance(desc, str):
            raise DeviceDescriptionError(f"{entry_ctx}.description must be a string")
        if name == "application" and usage != "allocatable":
            raise DeviceDescriptionError(f"{entry_ctx}: application must be allocatable")
        if name in ("image_header", "irq_relay"):
            expected_kind = "flash" if name == "image_header" else "ram"
            if kind != expected_kind or usage != "reserved":
                raise DeviceDescriptionError(f"{entry_ctx}: must be reserved in {expected_kind}")
        entries.append(model.LayoutEntry(name, offset, size, usage, desc))
    if "application" not in names:
        raise DeviceDescriptionError(f"{ctx}.layout must contain an allocatable 'application' entry")
    entries.sort(key=lambda entry: entry.offset)
    for left, right in zip(entries, entries[1:]):
        if left.offset + left.size > right.offset:
            raise DeviceDescriptionError(f"{ctx}.layout: '{left.name}' overlaps '{right.name}'")
    return model.ProfileMemory(region_name, entries, description)


def _check_no_overlap(regions):
    sorted_regions = sorted(regions, key=lambda m: m.address)
    for a, b in zip(sorted_regions, sorted_regions[1:]):
        if a.address + a.size > b.address:
            raise DeviceDescriptionError(
                f"Memory region '{a.name}' (0x{a.address:08X}+0x{a.size:X}) overlaps '{b.name}' (0x{b.address:08X})"
            )


def _register_signature(registers):
    """(name, offset, size, access) each register - enough to match layouts between instances of the same
    type, ignoring description/reset (no image influenced by C struct shape)."""
    return tuple((r.name, r.offset, r.size, r.access) for r in registers)


def _check_shared_type_register_layout(peripherals):
    """Peripheral with `type` (e.g. UART0..UART4 -> type UART) generates COMMON 1 C struct (see
    gen_cmsis_header.py) - if register layout deviates between instances, the generated struct will
    be wrong for at least 1 instance. Early blocking is seen here because bugs are silently revealed
    when building/running."""
    by_type = {}
    for p in peripherals:
        by_type.setdefault(p.type, []).append(p)

    for type_name, group in by_type.items():
        if len(group) < 2:
            continue
        first = group[0]
        first_sig = _register_signature(first.registers)
        for other in group[1:]:
            if _register_signature(other.registers) != first_sig:
                raise DeviceDescriptionError(
                    f"Peripherals '{other.name}' and '{first.name}' share type='{type_name}' "
                    f"but have different register layouts; share a YAML anchor so they match the single C struct."
                )
