#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""
Clean-room static and binary Devicetree contract validator for Malibu
(arch/arm64/boot/dts/exynos/google/mbu.dtsi), Aurora DSP overlays
(drivers/soc/google/gxp/dts/*.dtso), and the google,gxp-aurora binding
(Documentation/devicetree/bindings/soc/google/google,gxp-aurora.yaml).

Uses only the Python standard library; when dtc / fdtoverlay are available,
also verifies strict DTB compilation and binary overlay application.

Copyright (C) 2026 FreeSilicon Contributors
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

PAGE_SIZE = 4096
SCRATCHPAD_MIN_SIZE = 32 * 1024
SCRATCHPAD_MAX_SIZE = 16 * 1024 * 1024

EXPECTED_SMMU_TBU_COUNTS = {
    "amb_smmu": 7,
    "disp_smmu": 3,
    "gpu_smmu": 3,
    "tpu_smmu": 2,
    "aurdsp_smmu": 3,
    "med_smmu": 10,
}

# Fixed-address DRAM carveouts: name -> (base, size). Losing or moving any of
# these hands firmware-owned memory (EL3, secure OS, AoC, ...) to Linux.
EXPECTED_RMEM = {
    "pkvm-guest-firmware": (0x8AF00000, 0xC8000),
    "cpu-stats-carveout": (0x8B20F000, 0x1000),
    "gdmc-tracepoint-dma-buff": (0x8B400000, 0x10000),
    "goog-mba-gdmc-iface-dma-region": (0x8B420000, 0x4000),
    "goog-bl31-mem-log-buff": (0x8B600000, 0x200000),
    "cdd-log-reserved": (0x90700000, 0x10000),
    "debug-kinfo-reserved": (0x90714000, 0x4000),
    "cdd": (0x91200000, 0x400000),
    "cdd-header": (0x951F8000, 0x8000),
    "bldr-log-reserved": (0x95600000, 0x100000),
    "xhci-dma-dram": (0x97000000, 0x3F4000),
    "xhci-dma-buffer": (0x973F4000, 0xC000),
    "tpu-fw": (0xA0000000, 0xA00000),
    "guest0-tpu-fw": (0xA0A00000, 0x200000),
    "guest1-tpu-fw": (0xA0C00000, 0x200000),
    "guest2-tpu-fw": (0xA0E00000, 0x200000),
    "vpu-fw": (0xA1000000, 0x100000),
    "iif-wait-table": (0xA1360000, 0x20000),
    "iif-signal-table": (0xA1380000, 0x20000),
    "gxp-secure-data": (0xA1400000, 0x900000),
    "gxp-fw": (0xA1D00000, 0x300000),
    "gxp-mcu-fw": (0xA2000000, 0x400000),
    "gsa-gme": (0xA2400000, 0x7B8000),
    "gsa-reserved-log": (0xA2BB8000, 0x4000),
    "gpu-fw": (0xB9F00000, 0x2100000),
    "abl": (0xBE000000, 0x1000000),
    "aoc": (0xEB000000, 0x4000000),
    "gc-rmem": (0xF6FCE000, 0x32000),
    "sec-dram": (0xF7000000, 0x8000000),
    "bl31-dram": (0xFF000000, 0x168000),
}

# gpu_pf_state windows: PFSM CTRL/TRIGGER/STATUS, then the "gpu" IRM client
# window, whose vote trigger is at +0x24 (Laguna: +0x40, span 0x44).
EXPECTED_PF_STATE_REGS = [(0x34812000, 0xC), (0x0EB61500, 0x28)]

# SMMUs whose stage-1 table walks do not snoop. Mainline uses dma-coherent for
# queues and walks alike, so setting it would skip PTE cache maintenance.
NON_COHERENT_WALK_SMMUS = ("disp_smmu", "tpu_smmu", "med_smmu")

EXPECTED_TPU_GUEST_MBOX_REGS = {
    "tpu_guest0_mbox": [(0x36514000, 0x2000), (0x36516000, 0x2000)],
    "tpu_guest1_mbox": [(0x36518000, 0x2000), (0x3651A000, 0x2000)],
    "tpu_guest2_mbox": [(0x3651C000, 0x2000), (0x3651E000, 0x2000)],
}

EXPECTED_GSA_MBA_REGS = {
    "gsa_mba_syscon": [(0x05A00000, 0x1000)],
    "gsa_ap_0_mba": [(0x05A10000, 0x1000)],
}


class ValidationError(Exception):
    """Raised when a Devicetree, overlay, or binding contract check fails."""


@dataclass
class DtNode:
    name: str
    unit_addr: str | None = None
    label: str | None = None
    props: dict[str, str | None] = field(default_factory=dict)
    children: list["DtNode"] = field(default_factory=list)

    @property
    def full_name(self) -> str:
        if self.unit_addr is not None:
            return f"{self.name}@{self.unit_addr}"
        return self.name

    def child_by_name(self, name: str) -> "DtNode | None":
        for child in self.children:
            if child.name == name:
                return child
        return None

    def walk(self):
        yield self
        for child in self.children:
            yield from child.walk()


def strip_dts_comments(text: str) -> str:
    """Strip C/C++ comments from DTS text while preserving quoted strings."""
    out: list[str] = []
    i = 0
    n = len(text)
    in_str = False
    while i < n:
        ch = text[i]
        if in_str:
            out.append(ch)
            if ch == "\\" and i + 1 < n:
                out.append(text[i + 1])
                i += 2
                continue
            if ch == '"':
                in_str = False
            i += 1
            continue
        if ch == '"':
            in_str = True
            out.append(ch)
            i += 1
        elif ch == "/" and i + 1 < n and text[i + 1] == "/":
            i += 2
            while i < n and text[i] != "\n":
                i += 1
        elif ch == "/" and i + 1 < n and text[i + 1] == "*":
            end = text.find("*/", i + 2)
            if end < 0:
                raise ValidationError("unterminated block comment in DTS")
            out.append(" ")
            i = end + 2
        else:
            out.append(ch)
            i += 1
    if in_str:
        raise ValidationError("unterminated string literal in DTS")
    return "".join(out)


def _skip_ws(text: str, pos: int) -> int:
    n = len(text)
    while pos < n and text[pos].isspace():
        pos += 1
    return pos


def _read_until(text: str, pos: int, stop_chars: str) -> tuple[str, int]:
    """Read until an unquoted stop char (respecting quotes and <> nesting)."""
    start = pos
    n = len(text)
    in_str = False
    angle = 0
    while pos < n:
        ch = text[pos]
        if in_str:
            if ch == "\\" and pos + 1 < n:
                pos += 2
                continue
            if ch == '"':
                in_str = False
            pos += 1
            continue
        if ch == '"':
            in_str = True
            pos += 1
            continue
        if ch == "<":
            angle += 1
            pos += 1
            continue
        if ch == ">":
            if angle <= 0:
                raise ValidationError("unmatched '>' in DTS")
            angle -= 1
            pos += 1
            continue
        if angle == 0 and ch in stop_chars:
            return text[start:pos], pos
        pos += 1
    raise ValidationError(f"unexpected EOF while scanning for {stop_chars!r}")


def _parse_node_header(header: str) -> tuple[str | None, str, str | None]:
    header = header.strip()
    if not header:
        raise ValidationError("empty DTS node header")
    if header == "/":
        return None, "/", None

    label = None
    if ":" in header:
        parts = header.split(":", 1)
        label = parts[0].strip()
        if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", label):
            raise ValidationError(f"invalid DTS label {label!r}")
        header = parts[1].strip()

    if "@" in header:
        name, unit = header.split("@", 1)
        name = name.strip()
        unit = unit.strip()
        if not name or not unit:
            raise ValidationError(f"malformed node@unit header {header!r}")
        return label, name, unit
    return label, header, None


def _parse_node_body(text: str, pos: int, node: DtNode) -> int:
    n = len(text)
    while True:
        pos = _skip_ws(text, pos)
        if pos >= n:
            raise ValidationError(f"unterminated node {node.full_name!r}")
        if text[pos] == "}":
            pos += 1
            pos = _skip_ws(text, pos)
            if pos >= n or text[pos] != ";":
                raise ValidationError(
                    f"missing ';' after closing brace of {node.full_name!r}"
                )
            return pos + 1

        token, next_pos = _read_until(text, pos, "{;=")
        delim = text[next_pos]
        if delim == "{":
            label, name, unit = _parse_node_header(token)
            child = DtNode(name=name, unit_addr=unit, label=label)
            pos = _parse_node_body(text, next_pos + 1, child)
            node.children.append(child)
        elif delim == ";":
            prop_name = token.strip()
            if not prop_name:
                pos = next_pos + 1
                continue
            if prop_name in node.props:
                raise ValidationError(
                    f"{node.full_name}: duplicate property {prop_name!r}"
                )
            node.props[prop_name] = None
            pos = next_pos + 1
        elif delim == "=":
            prop_name = token.strip()
            if not prop_name:
                raise ValidationError(
                    f"missing property name in {node.full_name!r}"
                )
            if prop_name in node.props:
                raise ValidationError(
                    f"{node.full_name}: duplicate property {prop_name!r}"
                )
            val, end_pos = _read_until(text, next_pos + 1, ";")
            node.props[prop_name] = val.strip()
            pos = end_pos + 1


def parse_dts(text: str) -> tuple[list[str], DtNode]:
    """Parse a DTS/DTSI/DTSO document into (directives, root_node)."""
    clean = strip_dts_comments(text)
    directives: list[str] = []
    pos = 0
    n = len(clean)
    root: DtNode | None = None

    while True:
        pos = _skip_ws(clean, pos)
        if pos >= n:
            break
        if clean.startswith("/dts-v1/", pos) or clean.startswith("/plugin/", pos):
            semi = clean.find(";", pos)
            if semi < 0:
                raise ValidationError("unterminated top-level DTS directive")
            directives.append(clean[pos:semi].strip())
            pos = semi + 1
            continue
        header, brace_pos = _read_until(clean, pos, "{")
        label, name, unit = _parse_node_header(header)
        if name != "/":
            raise ValidationError(f"expected root '/' node, got {name!r}")
        if root is not None:
            raise ValidationError("multiple root '/' nodes found")
        root = DtNode(name=name, unit_addr=unit, label=label)
        pos = _parse_node_body(clean, brace_pos + 1, root)

    if root is None:
        raise ValidationError("no root '/' node found in DTS")
    return directives, root


def parse_cell_groups(raw: str | None) -> list[list[str]]:
    if raw is None:
        raise ValidationError("expected cell property value, got boolean")
    groups = re.findall(r"<([^>]*)>", raw)
    if not groups:
        raise ValidationError(f"no <...> cell group in {raw!r}")
    return [g.split() for g in groups]


def parse_u32_cells(raw: str | None) -> list[int]:
    groups = parse_cell_groups(raw)
    vals: list[int] = []
    for g in groups:
        for tok in g:
            try:
                val = int(tok, 0)
            except ValueError as exc:
                raise ValidationError(f"non-integer cell {tok!r} in {raw!r}") from exc
            if val < 0 or val > 0xFFFFFFFF:
                raise ValidationError(f"u32 cell out of range {tok!r} in {raw!r}")
            vals.append(val)
    return vals


def parse_reg_4cell(node: DtNode) -> list[tuple[int, int]]:
    """Parse 4-cell (2 addr + 2 size) reg property into [(base, size), ...]."""
    if "reg" not in node.props:
        raise ValidationError(f"{node.full_name}: missing reg property")
    cells = parse_u32_cells(node.props["reg"])
    if not cells or len(cells) % 4 != 0:
        raise ValidationError(
            f"{node.full_name}: reg has {len(cells)} cells (expected multiple of 4)"
        )
    out: list[tuple[int, int]] = []
    for i in range(0, len(cells), 4):
        base = (cells[i] << 32) | cells[i + 1]
        size = (cells[i + 2] << 32) | cells[i + 3]
        if size == 0:
            raise ValidationError(f"{node.full_name}: zero-sized reg tuple")
        out.append((base, size))
    return out


def parse_string_list(raw: str | None) -> list[str]:
    if raw is None:
        raise ValidationError("expected string property value, got boolean")
    strs = re.findall(r'"([^"]*)"', raw)
    if not strs:
        raise ValidationError(f"no string literal found in {raw!r}")
    return strs


def extract_phandle_refs(raw: str | None) -> list[str]:
    if raw is None:
        return []
    return re.findall(r"&([A-Za-z_][A-Za-z0-9_]*)", raw)


def ranges_overlap(a_base: int, a_size: int, b_base: int, b_size: int) -> bool:
    return a_base < (b_base + b_size) and b_base < (a_base + a_size)


def check_unit_addr_matches(node: DtNode, expected_base: int) -> None:
    if node.unit_addr is None:
        raise ValidationError(f"{node.full_name}: missing @unit-address")
    try:
        parsed_ua = int(node.unit_addr, 16)
    except ValueError as exc:
        raise ValidationError(
            f"{node.full_name}: invalid hex unit-address {node.unit_addr!r}"
        ) from exc
    if parsed_ua != expected_base:
        raise ValidationError(
            f"{node.full_name}: unit-address {parsed_ua:#x} != reg base {expected_base:#x}"
        )


def check_reg_windows(
    labels: dict[str, DtNode], label: str, expected: list[tuple[int, int]]
) -> None:
    node = labels.get(label)
    if node is None:
        raise ValidationError(f"mbu.dtsi: missing {label} node")
    got = parse_reg_4cell(node)
    if got != expected:
        raise ValidationError(
            f"mbu.dtsi: {label} reg is {[(hex(b), hex(s)) for b, s in got]}, "
            f"expected {[(hex(b), hex(s)) for b, s in expected]}"
        )


def validate_mbu_dtsi(mbu_text: str) -> dict[str, object]:
    """Validate arch/arm64/boot/dts/exynos/google/mbu.dtsi invariants."""
    _, root = parse_dts(mbu_text)

    if parse_string_list(root.props.get("compatible")) != ["google,mbu"]:
        raise ValidationError("mbu.dtsi: root compatible must be 'google,mbu'")
    if parse_u32_cells(root.props.get("#address-cells")) != [2]:
        raise ValidationError("mbu.dtsi: root #address-cells must be <2>")
    if parse_u32_cells(root.props.get("#size-cells")) != [2]:
        raise ValidationError("mbu.dtsi: root #size-cells must be <2>")

    # Collect labels and check all phandle references resolve.
    labels: dict[str, DtNode] = {}
    for node in root.walk():
        if node.label:
            if node.label in labels:
                raise ValidationError(f"mbu.dtsi: duplicate label {node.label!r}")
            labels[node.label] = node
    for node in root.walk():
        for prop_name, prop_val in node.props.items():
            for ref in extract_phandle_refs(prop_val):
                if ref not in labels:
                    raise ValidationError(
                        f"mbu.dtsi: {node.full_name}.{prop_name} references unknown label &{ref}"
                    )

    # Validate /reserved-memory carveouts.
    rmem = root.child_by_name("reserved-memory")
    if rmem is None:
        raise ValidationError("mbu.dtsi: missing /reserved-memory node")
    if parse_u32_cells(rmem.props.get("#address-cells")) != [2]:
        raise ValidationError("mbu.dtsi: /reserved-memory #address-cells must be <2>")
    if parse_u32_cells(rmem.props.get("#size-cells")) != [2]:
        raise ValidationError("mbu.dtsi: /reserved-memory #size-cells must be <2>")
    if "ranges" not in rmem.props:
        raise ValidationError("mbu.dtsi: /reserved-memory missing ranges property")

    rmem_ranges: list[tuple[str, int, int]] = []
    prev_end = 0
    for child in rmem.children:
        regs = parse_reg_4cell(child)
        if len(regs) != 1:
            raise ValidationError(
                f"mbu.dtsi: /reserved-memory/{child.full_name} must have 1 reg tuple"
            )
        base, size = regs[0]
        check_unit_addr_matches(child, base)
        if "no-map" not in child.props:
            raise ValidationError(
                f"mbu.dtsi: /reserved-memory/{child.full_name} missing no-map"
            )
        if (base % PAGE_SIZE) != 0 or (size % PAGE_SIZE) != 0:
            raise ValidationError(
                f"mbu.dtsi: /reserved-memory/{child.full_name} not 4 KiB aligned"
            )
        if prev_end and base < prev_end:
            raise ValidationError(
                f"mbu.dtsi: /reserved-memory/{child.full_name} overlaps or is out of order "
                f"(base {base:#x} < prev end {prev_end:#x})"
            )
        prev_end = base + size
        rmem_ranges.append((child.full_name, base, size))

    found_rmem_names = {c.name for c in rmem.children}
    missing_rmem = set(EXPECTED_RMEM) - found_rmem_names
    if missing_rmem:
        raise ValidationError(
            f"mbu.dtsi: missing expected /reserved-memory nodes: {sorted(missing_rmem)}"
        )
    for child in rmem.children:
        expected = EXPECTED_RMEM.get(child.name)
        got = parse_reg_4cell(child)[0]
        if expected is not None and got != expected:
            raise ValidationError(
                f"mbu.dtsi: /reserved-memory/{child.full_name} is "
                f"{got[0]:#x}+{got[1]:#x}, expected {expected[0]:#x}+{expected[1]:#x}"
            )

    # Validate /gsa stub is disabled.
    gsa = root.child_by_name("gsa")
    if gsa is None:
        raise ValidationError("mbu.dtsi: missing /gsa node")
    if parse_string_list(gsa.props.get("status")) != ["disabled"]:
        raise ValidationError("mbu.dtsi: /gsa Stage 2 stub must stay status = 'disabled'")

    # Validate /soc children.
    soc = root.child_by_name("soc")
    if soc is None:
        raise ValidationError("mbu.dtsi: missing /soc node")
    if parse_string_list(soc.props.get("compatible")) != ["simple-bus"]:
        raise ValidationError("mbu.dtsi: /soc compatible must be 'simple-bus'")
    if parse_u32_cells(soc.props.get("#address-cells")) != [2]:
        raise ValidationError("mbu.dtsi: /soc #address-cells must be <2>")
    if parse_u32_cells(soc.props.get("#size-cells")) != [2]:
        raise ValidationError("mbu.dtsi: /soc #size-cells must be <2>")
    if "ranges" not in soc.props:
        raise ValidationError("mbu.dtsi: /soc missing ranges property")

    prev_ua = -1
    smmu_nodes: dict[str, tuple[int, int]] = {}
    pmcg_nodes: list[tuple[DtNode, list[tuple[int, int]]]] = []

    for child in soc.children:
        regs = parse_reg_4cell(child)
        first_base = regs[0][0]
        check_unit_addr_matches(child, first_base)
        if first_base <= prev_ua:
            raise ValidationError(
                f"mbu.dtsi: /soc/{child.full_name} not in strictly monotonic unit-address order "
                f"({first_base:#x} <= {prev_ua:#x})"
            )
        prev_ua = first_base

        if "status" not in child.props or parse_string_list(child.props["status"]) != ["disabled"]:
            raise ValidationError(
                f"mbu.dtsi: /soc/{child.full_name} Stage 2 stub must stay status = 'disabled'"
            )

        compat = parse_string_list(child.props["compatible"]) if "compatible" in child.props else []
        if compat == ["arm,smmu-v3"]:
            if len(regs) != 1 or regs[0][1] != 0x20000:
                raise ValidationError(
                    f"mbu.dtsi: SMMU {child.full_name} must have single 0x20000 window"
                )
            if parse_u32_cells(child.props.get("#iommu-cells")) != [1]:
                raise ValidationError(
                    f"mbu.dtsi: SMMU {child.full_name} must set #iommu-cells = <1>"
                )
            if not child.label:
                raise ValidationError(f"mbu.dtsi: SMMU {child.full_name} missing label")
            smmu_nodes[child.label] = regs[0]
        elif compat == ["arm,smmu-v3-pmcg"]:
            if len(regs) != 2 or regs[0][1] != 0x1000 or regs[1][1] != 0x1000:
                raise ValidationError(
                    f"mbu.dtsi: PMCG {child.full_name} must have two 0x1000 reg pages"
                )
            pmcg_nodes.append((child, regs))

    # Validate SMMU and MMU-700 TCU + TBU PMCG address map invariants.
    if set(smmu_nodes.keys()) != set(EXPECTED_SMMU_TBU_COUNTS.keys()):
        raise ValidationError(
            f"mbu.dtsi: SMMU set mismatch: got {sorted(smmu_nodes.keys())}, "
            f"expected {sorted(EXPECTED_SMMU_TBU_COUNTS.keys())}"
        )

    for label in NON_COHERENT_WALK_SMMUS:
        if "dma-coherent" in labels[label].props:
            raise ValidationError(
                f"mbu.dtsi: {label} must not set dma-coherent (non-coherent stage-1 walks)"
            )

    matched_pmcgs: set[str] = set()
    pmcg_page_ranges: list[tuple[str, int, int]] = []
    for node, regs in pmcg_nodes:
        for idx, (base, size) in enumerate(regs):
            pmcg_page_ranges.append((f"{node.full_name}[{idx}]", base, size))
    pmcg_page_ranges.sort(key=lambda item: item[1])
    for i in range(1, len(pmcg_page_ranges)):
        prev_name, prev_base, prev_size = pmcg_page_ranges[i - 1]
        cur_name, cur_base, cur_size = pmcg_page_ranges[i]
        if ranges_overlap(prev_base, prev_size, cur_base, cur_size):
            raise ValidationError(
                f"mbu.dtsi: overlapping PMCG register pages {prev_name} and {cur_name}"
            )

    tcu_count = 0
    tbu_count = 0
    for smmu_label, expected_tbus in EXPECTED_SMMU_TBU_COUNTS.items():
        smmu_base, _ = smmu_nodes[smmu_label]
        tcu_matches = [
            (n, r) for n, r in pmcg_nodes if r[0][0] == smmu_base + 0x2000
        ]
        if len(tcu_matches) != 1:
            raise ValidationError(
                f"mbu.dtsi: {smmu_label} expected 1 TCU PMCG at {smmu_base + 0x2000:#x}, "
                f"found {len(tcu_matches)}"
            )
        tcu_node, tcu_regs = tcu_matches[0]
        if tcu_regs[1][0] != smmu_base + 0x22000:
            raise ValidationError(
                f"mbu.dtsi: TCU PMCG {tcu_node.full_name} page 1 must be at "
                f"SMMU+0x22000 ({smmu_base + 0x22000:#x}), got {tcu_regs[1][0]:#x}"
            )
        matched_pmcgs.add(tcu_node.full_name)
        tcu_count += 1

        for idx in range(expected_tbus):
            tbu_base = smmu_base + 0x40000 + idx * 0x20000
            exp_p0 = tbu_base + 0x2000
            exp_p1 = tbu_base + 0x12000
            tbu_matches = [(n, r) for n, r in pmcg_nodes if r[0][0] == exp_p0]
            if len(tbu_matches) != 1:
                raise ValidationError(
                    f"mbu.dtsi: {smmu_label} TBU{idx} PMCG missing at {exp_p0:#x}"
                )
            tbu_node, tbu_regs = tbu_matches[0]
            if tbu_regs[1][0] != exp_p1:
                raise ValidationError(
                    f"mbu.dtsi: TBU PMCG {tbu_node.full_name} page 1 must be at "
                    f"TBU+0x12000 ({exp_p1:#x}), got {tbu_regs[1][0]:#x}"
                )
            matched_pmcgs.add(tbu_node.full_name)
            tbu_count += 1

    unmatched = {n.full_name for n, _ in pmcg_nodes} - matched_pmcgs
    if unmatched:
        raise ValidationError(f"mbu.dtsi: unexpected PMCG nodes: {sorted(unmatched)}")

    # Validate key accelerator nodes (gxp, santafe, gpu0, gpu_pf_state).
    gxp = labels.get("gxp")
    if gxp is None:
        raise ValidationError("mbu.dtsi: missing gxp node")
    if parse_string_list(gxp.props.get("compatible")) != ["google,gxp-mbu"]:
        raise ValidationError("mbu.dtsi: gxp compatible must be 'google,gxp-mbu'")
    if "google,allow-retail-direct-mode" in gxp.props:
        raise ValidationError(
            "mbu.dtsi: base gxp node must not set google,allow-retail-direct-mode"
        )
    gxp_regs = parse_reg_4cell(gxp)
    gxp_reg_names = parse_string_list(gxp.props.get("reg-names"))
    if len(gxp_regs) != 7 or len(gxp_reg_names) != 7:
        raise ValidationError("mbu.dtsi: gxp must declare 7 reg entries and 7 reg-names")
    rmem_labels = {c.label for c in rmem.children if c.label}
    for rmem_prop in (
        "gxp-fw-region",
        "gxp-secure-data-region",
        "gxp-mcu-fw-region",
    ):
        refs = extract_phandle_refs(gxp.props.get(rmem_prop))
        if len(refs) != 1 or refs[0] not in rmem_labels:
            raise ValidationError(
                f"mbu.dtsi: gxp.{rmem_prop} must reference a /reserved-memory child"
            )
    for req_prop in ("iommus", "operating-points-v2"):
        if req_prop not in gxp.props:
            raise ValidationError(f"mbu.dtsi: gxp missing {req_prop}")

    santafe = labels.get("santafe")
    if santafe is None:
        raise ValidationError("mbu.dtsi: missing santafe node")
    if parse_string_list(santafe.props.get("compatible")) != ["google,edgetpu-malibu"]:
        raise ValidationError("mbu.dtsi: santafe compatible must be 'google,edgetpu-malibu'")
    sf_regs = parse_reg_4cell(santafe)
    sf_names = parse_string_list(santafe.props.get("reg-names"))
    if len(sf_regs) != 5 or len(sf_names) != 5:
        raise ValidationError("mbu.dtsi: santafe must declare 5 reg entries and 5 reg-names")
    if len(parse_cell_groups(santafe.props.get("iommus"))) != 5:
        raise ValidationError("mbu.dtsi: santafe must declare 5 host iommus entries")
    if "gcip-dma-window" not in santafe.props:
        raise ValidationError("mbu.dtsi: santafe missing gcip-dma-window")

    gpu0 = labels.get("gpu0")
    if gpu0 is None:
        raise ValidationError("mbu.dtsi: missing gpu0 node")
    if len(parse_reg_4cell(gpu0)) != 3 or len(parse_string_list(gpu0.props.get("reg-names"))) != 3:
        raise ValidationError("mbu.dtsi: gpu0 must declare 3 reg entries and 3 reg-names")

    pf_state = labels.get("gpu_pf_state")
    if pf_state is None:
        raise ValidationError("mbu.dtsi: missing gpu_pf_state node")
    if parse_string_list(pf_state.props.get("reg-names")) != ["pfsm-ns", "fabric_vote"]:
        raise ValidationError("mbu.dtsi: gpu_pf_state reg-names mismatch")
    if parse_u32_cells(pf_state.props.get("#clock-cells")) != [0]:
        raise ValidationError("mbu.dtsi: gpu_pf_state must set #clock-cells = <0>")
    check_reg_windows(labels, "gpu_pf_state", EXPECTED_PF_STATE_REGS)

    for label, expected_regs in EXPECTED_GSA_MBA_REGS.items():
        check_reg_windows(labels, label, expected_regs)
    for label, expected_regs in EXPECTED_TPU_GUEST_MBOX_REGS.items():
        check_reg_windows(labels, label, expected_regs)
        if parse_string_list(labels[label].props.get("reg-names")) != [
            "kci_mailbox",
            "vii_mailbox",
        ]:
            raise ValidationError(f"mbu.dtsi: {label} reg-names mismatch")

    return {
        "labels": set(labels.keys()),
        "rmem_ranges": rmem_ranges,
        "soc_children": len(soc.children),
        "smmu_count": len(smmu_nodes),
        "tcu_pmcg_count": tcu_count,
        "tbu_pmcg_count": tbu_count,
        "gxp_node": gxp,
        "gxp_reg_names": gxp_reg_names,
    }


def validate_direct_scratchpad_overlay(
    dtso_text: str, mbu_info: dict[str, object]
) -> dict[str, object]:
    """Validate gxp-direct-scratchpad.dtso against cell and disjointness rules."""
    directives, root = parse_dts(dtso_text)
    if "/dts-v1/" not in directives or "/plugin/" not in directives:
        raise ValidationError(
            "gxp-direct-scratchpad.dtso: must declare /dts-v1/; and /plugin/;"
        )

    for node in root.walk():
        for forbidden in ("#address-cells", "#size-cells"):
            if forbidden in node.props:
                raise ValidationError(
                    f"gxp-direct-scratchpad.dtso: {node.full_name} must not set {forbidden}"
                )

    rmem_overlay: DtNode | None = None
    gxp_overlay: DtNode | None = None
    for frag in root.children:
        ov = frag.child_by_name("__overlay__")
        if ov is None:
            raise ValidationError(
                f"gxp-direct-scratchpad.dtso: fragment {frag.full_name} missing __overlay__"
            )
        if "target-path" in frag.props:
            if parse_string_list(frag.props["target-path"]) == ["/reserved-memory"]:
                rmem_overlay = ov
        elif "target" in frag.props:
            refs = extract_phandle_refs(frag.props["target"])
            if refs == ["gxp"]:
                gxp_overlay = ov

    if rmem_overlay is None:
        raise ValidationError(
            "gxp-direct-scratchpad.dtso: missing fragment targeting /reserved-memory"
        )
    if gxp_overlay is None:
        raise ValidationError(
            "gxp-direct-scratchpad.dtso: missing fragment targeting <&gxp>"
        )
    if "gxp" not in mbu_info["labels"]:
        raise ValidationError("gxp-direct-scratchpad.dtso: target &gxp missing from mbu.dtsi")

    if len(rmem_overlay.children) != 1:
        raise ValidationError(
            "gxp-direct-scratchpad.dtso: expected exactly 1 child in /reserved-memory overlay"
        )
    sp = rmem_overlay.children[0]
    regs = parse_reg_4cell(sp)
    if len(regs) != 1:
        raise ValidationError(
            "gxp-direct-scratchpad.dtso: scratchpad node must have 1 4-cell reg tuple"
        )
    sp_base, sp_size = regs[0]
    check_unit_addr_matches(sp, sp_base)
    if "no-map" not in sp.props:
        raise ValidationError("gxp-direct-scratchpad.dtso: scratchpad node missing no-map")
    if (sp_base % PAGE_SIZE) != 0 or (sp_size % PAGE_SIZE) != 0:
        raise ValidationError("gxp-direct-scratchpad.dtso: scratchpad reg not page-aligned")
    if not (SCRATCHPAD_MIN_SIZE <= sp_size <= SCRATCHPAD_MAX_SIZE):
        raise ValidationError(
            f"gxp-direct-scratchpad.dtso: scratchpad size {sp_size:#x} out of bounds"
        )

    # Must be strictly disjoint from every carveout in mbu.dtsi.
    for name, base, size in mbu_info["rmem_ranges"]:
        if ranges_overlap(sp_base, sp_size, base, size):
            raise ValidationError(
                f"gxp-direct-scratchpad.dtso: scratchpad [{sp_base:#x}, {sp_base + sp_size:#x}) "
                f"overlaps mbu.dtsi /reserved-memory/{name} [{base:#x}, {base + size:#x})"
            )

    if not sp.label:
        raise ValidationError("gxp-direct-scratchpad.dtso: scratchpad node missing label")
    if extract_phandle_refs(gxp_overlay.props.get("gxp-scratchpad-region")) != [sp.label]:
        raise ValidationError(
            "gxp-direct-scratchpad.dtso: gxp-scratchpad-region must reference scratchpad label"
        )
    if "google,allow-retail-direct-mode" in gxp_overlay.props:
        raise ValidationError(
            "gxp-direct-scratchpad.dtso: must not implicitly set google,allow-retail-direct-mode"
        )
    if "status" in gxp_overlay.props:
        raise ValidationError(
            "gxp-direct-scratchpad.dtso: must not override gxp status"
        )

    return {
        "scratchpad_node": sp.full_name,
        "scratchpad_base": sp_base,
        "scratchpad_size": sp_size,
        "gxp_overlay_props": set(gxp_overlay.props.keys()),
    }


def validate_retail_optin_overlay(
    dtso_text: str, mbu_info: dict[str, object]
) -> dict[str, object]:
    """Validate gxp-retail-direct-optin.dtso contract."""
    directives, root = parse_dts(dtso_text)
    if "/dts-v1/" not in directives or "/plugin/" not in directives:
        raise ValidationError(
            "gxp-retail-direct-optin.dtso: must declare /dts-v1/; and /plugin/;"
        )

    for node in root.walk():
        for forbidden in ("#address-cells", "#size-cells", "status"):
            if forbidden in node.props:
                raise ValidationError(
                    f"gxp-retail-direct-optin.dtso: {node.full_name} must not set {forbidden}"
                )

    if len(root.children) != 1:
        raise ValidationError(
            "gxp-retail-direct-optin.dtso: expected exactly 1 overlay fragment"
        )
    frag = root.children[0]
    if "target-path" in frag.props:
        raise ValidationError(
            "gxp-retail-direct-optin.dtso: must target <&gxp>, not target-path"
        )
    if extract_phandle_refs(frag.props.get("target")) != ["gxp"]:
        raise ValidationError(
            "gxp-retail-direct-optin.dtso: fragment must target <&gxp>"
        )
    if "gxp" not in mbu_info["labels"]:
        raise ValidationError("gxp-retail-direct-optin.dtso: target &gxp missing from mbu.dtsi")

    ov = frag.child_by_name("__overlay__")
    if ov is None:
        raise ValidationError("gxp-retail-direct-optin.dtso: missing __overlay__")
    if ov.children:
        raise ValidationError("gxp-retail-direct-optin.dtso: unexpected child nodes in __overlay__")
    if "google,allow-retail-direct-mode" not in ov.props:
        raise ValidationError(
            "gxp-retail-direct-optin.dtso: missing google,allow-retail-direct-mode property"
        )
    if ov.props["google,allow-retail-direct-mode"] is not None:
        raise ValidationError(
            "gxp-retail-direct-optin.dtso: google,allow-retail-direct-mode must be boolean"
        )
    if set(ov.props.keys()) != {"google,allow-retail-direct-mode"}:
        raise ValidationError(
            f"gxp-retail-direct-optin.dtso: unexpected properties {sorted(ov.props.keys())}"
        )

    return {"gxp_overlay_props": set(ov.props.keys())}


def _parse_gxp_binding_yaml(yaml_text: str) -> dict[str, object]:
    """Minimal stdlib-only extractor for google,gxp-aurora.yaml schema sections."""
    lines = yaml_text.splitlines()
    props: dict[str, list[str]] = {}
    in_props = False
    cur_prop: str | None = None
    additional_false = False
    example_lines: list[str] = []
    in_example = False
    example_indent: int | None = None

    for line in lines:
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            if in_example:
                example_lines.append("")
            continue

        indent = len(line) - len(line.lstrip(" "))

        if indent == 0:
            in_props = stripped == "properties:"
            cur_prop = None
            if stripped == "additionalProperties: false":
                additional_false = True
            if stripped == "examples:":
                in_example = True
                example_indent = None
            elif in_example and not stripped.startswith("-"):
                in_example = False
            continue

        if in_props:
            if indent == 2 and stripped.endswith(":"):
                cur_prop = stripped[:-1].strip().strip('"').strip("'")
                props[cur_prop] = []
            elif indent == 2 and ":" in stripped:
                key, rest = stripped.split(":", 1)
                cur_prop = key.strip().strip('"').strip("'")
                props[cur_prop] = [rest.strip()]
            elif cur_prop is not None and indent >= 4:
                props[cur_prop].append(stripped)
            continue

        if in_example:
            if stripped.startswith("- |"):
                continue
            if example_indent is None:
                example_indent = indent
            if indent >= example_indent:
                example_lines.append(line[example_indent:])

    compat_enum: list[str] = []
    for item in props.get("compatible", []):
        if item.startswith("- "):
            compat_enum.append(item[2:].strip())

    reg_min = None
    reg_max = None
    for item in props.get("reg", []):
        if item.startswith("minItems:"):
            reg_min = int(item.split(":", 1)[1].strip())
        elif item.startswith("maxItems:"):
            reg_max = int(item.split(":", 1)[1].strip())

    reg_names_items: list[str] = []
    for item in props.get("reg-names", []):
        m = re.match(r"-\s*const:\s*(\S+)", item)
        if m:
            reg_names_items.append(m.group(1))

    return {
        "properties": set(props.keys()),
        "compatible_enum": compat_enum,
        "reg_min": reg_min,
        "reg_max": reg_max,
        "reg_names_items": reg_names_items,
        "additional_properties_false": additional_false,
        "example_dts": "\n".join(example_lines),
    }


def validate_gxp_binding(
    yaml_text: str,
    mbu_info: dict[str, object],
    direct_info: dict[str, object],
    optin_info: dict[str, object],
) -> None:
    """Validate google,gxp-aurora.yaml alignment with mbu.dtsi and overlays."""
    schema = _parse_gxp_binding_yaml(yaml_text)
    if not schema["additional_properties_false"]:
        raise ValidationError(
            "google,gxp-aurora.yaml: expected additionalProperties: false"
        )
    if "google,gxp-mbu" not in schema["compatible_enum"]:
        raise ValidationError(
            "google,gxp-aurora.yaml: compatible enum missing google,gxp-mbu"
        )
    if "google,gxp-aurora" not in schema["compatible_enum"]:
        raise ValidationError(
            "google,gxp-aurora.yaml: compatible enum missing google,gxp-aurora"
        )

    mbu_reg_names = mbu_info["gxp_reg_names"]
    if schema["reg_names_items"] != mbu_reg_names:
        raise ValidationError(
            f"google,gxp-aurora.yaml: reg-names {schema['reg_names_items']} != "
            f"mbu.dtsi gxp reg-names {mbu_reg_names}"
        )
    if schema["reg_min"] is None or schema["reg_max"] is None:
        raise ValidationError("google,gxp-aurora.yaml: reg missing minItems/maxItems")
    if not (schema["reg_min"] <= len(mbu_reg_names) <= schema["reg_max"]):
        raise ValidationError(
            f"google,gxp-aurora.yaml: reg bounds [{schema['reg_min']}, {schema['reg_max']}] "
            f"do not cover {len(mbu_reg_names)} entries"
        )

    gxp_node: DtNode = mbu_info["gxp_node"]
    used_props = (
        (set(gxp_node.props.keys()) - {"status"})
        | set(direct_info["gxp_overlay_props"])
        | set(optin_info["gxp_overlay_props"])
    )
    undeclared = used_props - set(schema["properties"])
    if undeclared:
        raise ValidationError(
            f"google,gxp-aurora.yaml: properties used by mbu.dtsi/overlays not in schema: "
            f"{sorted(undeclared)}"
        )

    # Validate the binding example's /reserved-memory regions are no-map and disjoint.
    example_lines = [
        ln for ln in str(schema["example_dts"]).splitlines()
        if not ln.lstrip().startswith("#include")
    ]
    _, ex_root = parse_dts("/ {\n" + "\n".join(example_lines) + "\n};")
    ex_rmem = ex_root.child_by_name("reserved-memory")
    if ex_rmem is None:
        raise ValidationError("google,gxp-aurora.yaml: example missing reserved-memory")
    ex_ranges: list[tuple[str, int, int]] = []
    for child in ex_rmem.children:
        regs = parse_reg_4cell(child)
        if len(regs) != 1:
            raise ValidationError(
                f"google,gxp-aurora.yaml: example {child.full_name} must have 1 reg tuple"
            )
        base, size = regs[0]
        check_unit_addr_matches(child, base)
        if "no-map" not in child.props:
            raise ValidationError(
                f"google,gxp-aurora.yaml: example {child.full_name} missing no-map"
            )
        ex_ranges.append((child.full_name, base, size))
    ex_ranges.sort(key=lambda item: item[1])
    for i in range(1, len(ex_ranges)):
        p_name, p_base, p_size = ex_ranges[i - 1]
        c_name, c_base, c_size = ex_ranges[i]
        if ranges_overlap(p_base, p_size, c_base, c_size):
            raise ValidationError(
                f"google,gxp-aurora.yaml: example regions {p_name} and {c_name} overlap"
            )


def run_dtc_roundtrip(
    dtc_bin: str,
    fdtoverlay_bin: str | None,
    mbu_path: Path,
    direct_path: Path,
    optin_path: Path,
) -> str:
    """Compile mbu.dtsi + overlays with dtc, and apply overlays if fdtoverlay exists."""
    with tempfile.TemporaryDirectory() as tmp:
        tmp_dir = Path(tmp)
        mbu_wrap = tmp_dir / "mbu_wrap.dts"
        mbu_wrap.write_text("/dts-v1/;\n" + mbu_path.read_text(encoding="utf-8"), encoding="utf-8")
        mbu_dtb = tmp_dir / "mbu.dtb"
        direct_dtbo = tmp_dir / "direct.dtbo"
        optin_dtbo = tmp_dir / "optin.dtbo"

        res = subprocess.run(
            [
                dtc_bin,
                "-I",
                "dts",
                "-O",
                "dtb",
                "-@",
                "-Wnode_name_chars_strict",
                "-Wproperty_name_chars_strict",
                "-Wunique_unit_address_if_enabled",
                "-o",
                str(mbu_dtb),
                str(mbu_wrap),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if res.returncode != 0 or res.stderr.strip():
            raise ValidationError(
                f"dtc failed or warned on mbu.dtsi (rc={res.returncode}): {res.stderr.strip()}"
            )

        # Standalone compilation of gxp-direct-scratchpad.dtso emits benign default-cell
        # warnings because /reserved-memory cell widths live in the base DT.
        res = subprocess.run(
            [dtc_bin, "-I", "dts", "-O", "dtb", "-@", "-o", str(direct_dtbo), str(direct_path)],
            capture_output=True,
            text=True,
            check=False,
        )
        if res.returncode != 0:
            raise ValidationError(
                f"dtc failed on {direct_path.name}: {res.stderr.strip()}"
            )

        res = subprocess.run(
            [dtc_bin, "-I", "dts", "-O", "dtb", "-@", "-o", str(optin_dtbo), str(optin_path)],
            capture_output=True,
            text=True,
            check=False,
        )
        if res.returncode != 0 or res.stderr.strip():
            raise ValidationError(
                f"dtc failed or warned on {optin_path.name} (rc={res.returncode}): "
                f"{res.stderr.strip()}"
            )

        if not fdtoverlay_bin:
            return "dtc=ok (fdtoverlay skipped)"

        merged_dtb = tmp_dir / "mbu_merged.dtb"
        res = subprocess.run(
            [
                fdtoverlay_bin,
                "-i",
                str(mbu_dtb),
                "-o",
                str(merged_dtb),
                str(direct_dtbo),
                str(optin_dtbo),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if res.returncode != 0:
            raise ValidationError(
                f"fdtoverlay failed applying overlays onto mbu.dtb: {res.stderr.strip()}"
            )

        res = subprocess.run(
            [dtc_bin, "-I", "dtb", "-O", "dts", str(merged_dtb)],
            capture_output=True,
            text=True,
            check=False,
        )
        if res.returncode != 0:
            raise ValidationError(
                f"dtc decompile failed on merged DTB: {res.stderr.strip()}"
            )

        _, merged_root = parse_dts(res.stdout)
        rmem = merged_root.child_by_name("reserved-memory")
        soc = merged_root.child_by_name("soc")
        if rmem is None or soc is None:
            raise ValidationError("merged DTB missing /reserved-memory or /soc")
        if parse_u32_cells(rmem.props.get("#address-cells")) != [2] or parse_u32_cells(
            rmem.props.get("#size-cells")
        ) != [2]:
            raise ValidationError("merged DTB corrupted /reserved-memory cell widths")

        sp = rmem.child_by_name("gxp-scratchpad")
        gxp = soc.child_by_name("gxp")
        if sp is None or gxp is None:
            raise ValidationError("merged DTB missing gxp-scratchpad or /soc/gxp")
        if "no-map" not in sp.props or parse_reg_4cell(sp) != [(0xA1300000, 0x60000)]:
            raise ValidationError("merged DTB gxp-scratchpad reg/no-map mismatch")
        check_unit_addr_matches(sp, 0xA1300000)
        sp_phandle = parse_u32_cells(sp.props.get("phandle"))
        gxp_sp_ref = parse_u32_cells(gxp.props.get("gxp-scratchpad-region"))
        if sp_phandle != gxp_sp_ref:
            raise ValidationError(
                f"merged DTB gxp-scratchpad-region phandle {gxp_sp_ref} != {sp_phandle}"
            )
        if "google,allow-retail-direct-mode" not in gxp.props:
            raise ValidationError("merged DTB missing google,allow-retail-direct-mode on gxp")
        if parse_string_list(gxp.props.get("status")) != ["disabled"]:
            raise ValidationError("merged DTB unexpectedly changed gxp status")
        return "dtc+fdtoverlay=ok"


def run_all_checks(
    mbu_text: str, direct_text: str, optin_text: str, binding_text: str
) -> dict[str, object]:
    mbu_info = validate_mbu_dtsi(mbu_text)
    direct_info = validate_direct_scratchpad_overlay(direct_text, mbu_info)
    optin_info = validate_retail_optin_overlay(optin_text, mbu_info)
    validate_gxp_binding(binding_text, mbu_info, direct_info, optin_info)
    return {
        "mbu": mbu_info,
        "direct": direct_info,
        "optin": optin_info,
    }


def _expect_fail(label: str, fn) -> None:
    try:
        fn()
    except ValidationError:
        return
    raise AssertionError(f"negative self-test did NOT reject mutation: {label}")


def drop_dts_node(text: str, label: str) -> str:
    """Remove a childless labelled node from DTS text."""
    return re.sub(rf"\b{label}: [^{{]*{{[^}}]*}};", "", text)


def run_self_tests(
    mbu_text: str, direct_text: str, optin_text: str, binding_text: str
) -> int:
    """Run negative mutation tests proving every key guardrail fails closed."""
    mutations: list[tuple[str, tuple[str, str, str, str]]] = [
        (
            "scratchpad-overlaps-iif-wait-table",
            (
                mbu_text,
                direct_text.replace("0x00060000", "0x00061000"),
                optin_text,
                binding_text,
            ),
        ),
        (
            "overlay-overwrites-address-cells",
            (
                mbu_text,
                direct_text.replace(
                    "__overlay__ {",
                    "__overlay__ {\n\t\t\t#address-cells = <2>;",
                    1,
                ),
                optin_text,
                binding_text,
            ),
        ),
        (
            "overlay-drops-no-map",
            (
                mbu_text,
                direct_text.replace("\t\t\t\tno-map;\n", ""),
                optin_text,
                binding_text,
            ),
        ),
        (
            "tcu-pmcg-page1-regressed-to-12000",
            (
                mbu_text.replace("0x041b2000", "0x041a2000", 1),
                direct_text,
                optin_text,
                binding_text,
            ),
        ),
        (
            "tbu-pmcg-page1-drifted",
            (
                mbu_text.replace("0x041e2000", "0x041f2000", 1),
                direct_text,
                optin_text,
                binding_text,
            ),
        ),
        (
            "stage2-stub-enabled",
            (
                mbu_text.replace('status = "disabled";', 'status = "okay";', 1),
                direct_text,
                optin_text,
                binding_text,
            ),
        ),
        (
            "unresolved-phandle",
            (
                mbu_text.replace("<&aurdsp_smmu 0x0>", "<&missing_smmu 0x0>", 1),
                direct_text,
                optin_text,
                binding_text,
            ),
        ),
        (
            "non-monotonic-soc-unit-address",
            (
                mbu_text.replace("pmu@3d2f2000", "pmu@3d2c2000", 1).replace(
                    "0x3d2f2000", "0x3d2c2000", 1
                ),
                direct_text,
                optin_text,
                binding_text,
            ),
        ),
        (
            "base-mbu-enables-retail-direct-mode",
            (
                mbu_text.replace(
                    'compatible = "google,gxp-mbu";',
                    'compatible = "google,gxp-mbu";\n\t\t\tgoogle,allow-retail-direct-mode;',
                    1,
                ),
                direct_text,
                optin_text,
                binding_text,
            ),
        ),
        (
            "optin-overlay-missing-property",
            (
                mbu_text,
                direct_text,
                optin_text.replace("google,allow-retail-direct-mode;", ""),
                binding_text,
            ),
        ),
        (
            "binding-reg-names-drift",
            (
                mbu_text,
                direct_text,
                optin_text,
                binding_text.replace("- const: iif_mailbox", "- const: stale_mbx", 1),
            ),
        ),
        (
            "binding-missing-declared-property",
            (
                mbu_text,
                direct_text,
                optin_text,
                binding_text.replace("  operating-points-v2: true\n", ""),
            ),
        ),
        (
            "duplicate-property-in-node",
            (
                mbu_text.replace(
                    'status = "disabled";',
                    'status = "okay";\n\t\tstatus = "disabled";',
                    1,
                ),
                direct_text,
                optin_text,
                binding_text,
            ),
        ),
    ]

    # Mutations that only touch mbu.dtsi.
    mbu_mutations: list[tuple[str, str]] = [
        ("gpu-pf-state-stale-node-name-base", mbu_text.replace("34812000", "34809000")),
        (
            "gpu-pf-state-laguna-vote-span",
            mbu_text.replace("0x0eb61500 0x0 0x28", "0x0eb61500 0x0 0x44"),
        ),
        ("bl31-dram-truncated", mbu_text.replace("0xff000000 0x0 0x168000", "0xff000000 0x0 0x100000")),
        ("sec-dram-dropped", drop_dts_node(mbu_text, "sec_dram")),
        ("aoc-dropped", drop_dts_node(mbu_text, "aoc_rmem")),
        (
            "sec-dram-overlaps-bl31-dram",
            mbu_text.replace("0xf7000000 0x0 0x8000000", "0xf7000000 0x0 0x8001000"),
        ),
        ("gsa-syscon-span-regressed", mbu_text.replace("0x05a00000 0x0 0x1000", "0x05a00000 0x0 0x30")),
        (
            "tpu-guest-mailbox-merged",
            mbu_text.replace("0x36514000 0x0 0x2000", "0x36514000 0x0 0x4000"),
        ),
    ]
    for label in NON_COHERENT_WALK_SMMUS:
        mbu_mutations.append(
            (
                f"{label}-dma-coherent",
                re.sub(rf"(\b{label}: [^{{]*{{)", r"\1\n\t\t\tdma-coherent;", mbu_text),
            )
        )
    mutations.extend(
        (name, (text, direct_text, optin_text, binding_text)) for name, text in mbu_mutations
    )

    for name, (mbu_m, dir_m, opt_m, bnd_m) in mutations:
        _expect_fail(name, lambda: run_all_checks(mbu_m, dir_m, opt_m, bnd_m))
    return len(mutations)


def main() -> int:
    repo_root = Path(__file__).resolve().parents[5]
    parser = argparse.ArgumentParser(
        description="Validate Malibu DT, GXP overlays, and google,gxp-aurora binding contracts."
    )
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=repo_root,
        help="Path to the kernel repository root",
    )
    parser.add_argument(
        "--dtc",
        default=None,
        help="Optional path to dtc binary (auto-detected from PATH if omitted)",
    )
    parser.add_argument(
        "--fdtoverlay",
        default=None,
        help="Optional path to fdtoverlay binary (auto-detected from PATH if omitted)",
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Also run negative mutation self-tests",
    )
    args = parser.parse_args()

    root = args.repo_root.resolve()
    mbu_path = root / "arch/arm64/boot/dts/exynos/google/mbu.dtsi"
    direct_path = root / "drivers/soc/google/gxp/dts/gxp-direct-scratchpad.dtso"
    optin_path = root / "drivers/soc/google/gxp/dts/gxp-retail-direct-optin.dtso"
    binding_path = (
        root / "Documentation/devicetree/bindings/soc/google/google,gxp-aurora.yaml"
    )

    mbu_text = mbu_path.read_text(encoding="utf-8")
    direct_text = direct_path.read_text(encoding="utf-8")
    optin_text = optin_path.read_text(encoding="utf-8")
    binding_text = binding_path.read_text(encoding="utf-8")

    summary = run_all_checks(mbu_text, direct_text, optin_text, binding_text)

    dtc_bin = args.dtc or shutil.which("dtc")
    fdtoverlay_bin = args.fdtoverlay or shutil.which("fdtoverlay")
    binary_status = "dtc=skipped"
    if dtc_bin:
        binary_status = run_dtc_roundtrip(
            dtc_bin, fdtoverlay_bin, mbu_path, direct_path, optin_path
        )

    self_test_status = ""
    if args.self_test:
        n_mut = run_self_tests(mbu_text, direct_text, optin_text, binding_text)
        self_test_status = f", self_tests={n_mut}/{n_mut}"

    mbu_info = summary["mbu"]
    print(
        "GXP_DT_CONTRACT_VERIFY PASS: "
        f"rmem={len(mbu_info['rmem_ranges'])}, "
        f"soc={mbu_info['soc_children']}, "
        f"smmu={mbu_info['smmu_count']}, "
        f"pmcg={mbu_info['tcu_pmcg_count']}tcu+{mbu_info['tbu_pmcg_count']}tbu, "
        f"overlays=2, binding=ok, {binary_status}{self_test_status}"
    )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except ValidationError as exc:
        print(f"GXP_DT_CONTRACT_VERIFY FAIL: {exc}", file=sys.stderr)
        raise SystemExit(1)
