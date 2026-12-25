"""Generate CMSIS-SVD (.svd) file from model.Device for debugger peripheral views."""
from xml.sax.saxutils import escape

_ACCESS_SVD = {"rw": "read-write", "ro": "read-only", "wo": "write-only"}
_CORE_TO_SVD_CPU = {
    "cortex-m0": "CM0",
    "cortex-m0plus": "CM0PLUS",
    "cortex-m3": "CM3",
    "cortex-m4": "CM4",
    "cortex-m7": "CM7",
    "cortex-m33": "CM33",
}
_PERIPHERAL_WINDOW_SIZE = 0x10000


def _svd_bool(value) -> str:
    return "true" if value else "false"


def _select_canonical_bases(peripherals):
    """Choose one canonical base peripheral per shared type (preferring *0 or *A)."""
    groups = {}
    for p in peripherals:
        groups.setdefault(p.type, []).append(p)

    canonical = {}
    for ptype, members in groups.items():
        if len(members) < 2:
            continue
        preferred = next(
            (m for m in members if m.name == f"{ptype}0" or m.name == f"{ptype}A"),
            members[0],
        )
        canonical[ptype] = preferred.name
    return canonical


def _order_peripherals(peripherals, canonical_bases):
    """Emit canonical base peripherals before any peripheral derived from them."""
    emitted = set()
    by_name = {p.name: p for p in peripherals}
    ordered = []
    for p in peripherals:
        base_name = canonical_bases.get(p.type)
        if base_name and base_name != p.name and base_name not in emitted:
            ordered.append(by_name[base_name])
            emitted.add(base_name)
        if p.name not in emitted:
            ordered.append(p)
            emitted.add(p.name)
    return ordered


def _map_interrupts(device):
    """Group device interrupts by their owning peripheral name."""
    periph_names = {p.name for p in device.peripherals}
    by_peripheral = {}
    for irq in device.interrupts:
        owner = irq.peripheral
        if not owner:
            if irq.name in periph_names:
                owner = irq.name
            elif irq.name.startswith("USART") and f"UART{irq.name[5:]}" in periph_names:
                owner = f"UART{irq.name[5:]}"
        if owner and owner in periph_names:
            by_peripheral.setdefault(owner, []).append(irq)
    return by_peripheral


def _emit_cpu(lines, cpu):
    cpu_name = _CORE_TO_SVD_CPU.get(cpu.core, cpu.core.upper())
    prio_bits = cpu.extra.get("nvic_priority_bits", 2)
    mpu_present = _svd_bool(cpu.extra.get("mpu_present", False))
    fpu_present = _svd_bool(cpu.extra.get("fpu_present", False))
    lines.extend([
        "  <cpu>",
        f"    <name>{escape(cpu_name)}</name>",
        f"    <revision>{escape(cpu.revision)}</revision>",
        "    <endian>little</endian>",
        f"    <mpuPresent>{mpu_present}</mpuPresent>",
        f"    <fpuPresent>{fpu_present}</fpuPresent>",
        f"    <nvicPrioBits>{prio_bits}</nvicPrioBits>",
        "    <vendorSystickConfig>false</vendorSystickConfig>",
        "  </cpu>",
    ])


def _emit_interrupts(lines, irqs):
    for irq in irqs:
        lines.append("      <interrupt>")
        lines.append(f"        <name>{escape(irq.name)}</name>")
        desc = " ".join(irq.description.split())
        if desc:
            lines.append(f"        <description>{escape(desc)}</description>")
        lines.append(f"        <value>{irq.number}</value>")
        lines.append("      </interrupt>")


def _emit_registers(lines, registers):
    lines.append("      <registers>")
    for physical_register in registers:
        register_views = physical_register.aliases if physical_register.aliases else [physical_register]
        for r in register_views:
            lines.append("        <register>")
            lines.append(f"          <name>{escape(r.name)}</name>")
            if r.description:
                lines.append(f"          <description>{escape(r.description)}</description>")
            if physical_register.aliases:
                lines.append(f"          <alternateGroup>{escape(physical_register.name)}</alternateGroup>")
            lines.append(f"          <addressOffset>0x{physical_register.offset:X}</addressOffset>")
            lines.append(f"          <size>{physical_register.size}</size>")
            lines.append(f"          <access>{_ACCESS_SVD.get(r.access, 'read-write')}</access>")
            lines.append(f"          <resetValue>0x{r.reset:08X}</resetValue>")
            if r.modified_write:
                lines.append(f"          <modifiedWriteValues>{escape(r.modified_write)}</modifiedWriteValues>")
            if r.fields:
                lines.append("          <fields>")
                for fld in r.fields:
                    lines.append("            <field>")
                    lines.append(f"              <name>{escape(fld.name)}</name>")
                    if fld.description:
                        lines.append(f"              <description>{escape(fld.description)}</description>")
                    lines.append(f"              <bitOffset>{fld.bit_offset}</bitOffset>")
                    lines.append(f"              <bitWidth>{fld.bit_width}</bitWidth>")
                    if fld.access and fld.access != r.access:
                        lines.append(f"              <access>{_ACCESS_SVD[fld.access]}</access>")
                    if fld.modified_write and fld.modified_write != r.modified_write:
                        lines.append(
                            f"              <modifiedWriteValues>{escape(fld.modified_write)}</modifiedWriteValues>"
                        )
                    lines.append("            </field>")
                lines.append("          </fields>")
            lines.append("        </register>")
    lines.append("      </registers>")


def generate(device, out_path: str):
    lines = [
        '<?xml version="1.0" encoding="utf-8"?>',
        '<device schemaVersion="1.1" xmlns:xs="http://www.w3.org/2001/XMLSchema-instance" xs:noNamespaceSchemaLocation="CMSIS-SVD.xsd">',
        f"  <vendor>{escape(device.vendor)}</vendor>",
        f"  <name>{escape(device.device)}</name>",
        f"  <description>{escape(device.description.strip())}</description>",
    ]
    _emit_cpu(lines, device.cpu)
    lines.extend([
        "  <addressUnitBits>8</addressUnitBits>",
        "  <width>32</width>",
        "  <size>32</size>",
        "  <access>read-write</access>",
        "  <resetValue>0x00000000</resetValue>",
        "  <resetMask>0xFFFFFFFF</resetMask>",
        "  <peripherals>",
    ])

    canonical_bases = _select_canonical_bases(device.peripherals)
    ordered_peripherals = _order_peripherals(device.peripherals, canonical_bases)
    irqs_by_periph = _map_interrupts(device)

    for p in ordered_peripherals:
        base_name = canonical_bases.get(p.type)
        is_derived = base_name is not None and base_name != p.name
        if is_derived:
            lines.append(f'    <peripheral derivedFrom="{escape(base_name)}">')
        else:
            lines.append("    <peripheral>")
        lines.append(f"      <name>{escape(p.name)}</name>")
        if p.description:
            lines.append(f"      <description>{escape(p.description.strip())}</description>")
        lines.append(f"      <baseAddress>0x{p.base:08X}</baseAddress>")
        if not is_derived:
            block_size = max([_PERIPHERAL_WINDOW_SIZE] + [r.offset + r.size // 8 for r in p.registers])
            lines.extend([
                "      <addressBlock>",
                "        <offset>0</offset>",
                f"        <size>0x{block_size:X}</size>",
                "        <usage>registers</usage>",
                "      </addressBlock>",
            ])
        _emit_interrupts(lines, irqs_by_periph.get(p.name, ()))
        if not is_derived:
            _emit_registers(lines, p.registers)
        lines.append("    </peripheral>")

    lines.append("  </peripherals>")
    lines.append("</device>")

    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
