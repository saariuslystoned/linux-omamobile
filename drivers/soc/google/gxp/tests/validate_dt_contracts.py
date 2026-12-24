#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""
Clean-room static and binary Devicetree contract validator for Malibu
(arch/arm64/boot/dts/exynos/google/mbu.dtsi and mbu-kodiak.dts), Aurora DSP overlays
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

# Fabric, MEMSS and GMC level that goes with each GPU level. 0 is the fastest.
EXPECTED_PF_STATE_VOTES = [
    [0, 0, 0], [1, 1, 1], [2, 1, 2], [3, 2, 3], [3, 2, 4],
    [3, 3, 5], [4, 3, 6], [4, 4, 7], [4, 4, 8], [5, 5, 9],
    [5, 5, 10], [6, 6, 11], [7, 7, 13], [7, 7, 13], [7, 7, 13],
]
EXPECTED_GPU_CORE_LOGIC_REGS = [(0x3480A004, 0x4)]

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

# GIC specifier cells, as in dt-bindings/interrupt-controller/{arm-gic,irq}.h.
GIC_SPI, GIC_PPI = 0, 1
LEVEL_HIGH, LEVEL_LOW = 4, 8

EXPECTED_GSA_MBA_IRQ = [GIC_SPI, 336, LEVEL_HIGH, 0]
EXPECTED_GSA_REGS = [(0x0E010000, 0x1000)]

# The register window of the CPM's global block stops before the client windows.
EXPECTED_CPM_SYSCON_REGS = [(0x0EA50000, 0x50)]
# CPM mailbox -> (base, SPI, index in the global block, queue slots). The driver
# expects the channels in this order: all requests first, then all responses.
CPM_MBOX_SIZE = 0x1000
CPM_MSG_WORDS = 4
EXPECTED_CPM_MBOXES = {
    "cpm_req_mba": (0x0EA60000, 15, 0, 8),
    "cpm_resp_mba": (0x0EA61000, 16, 1, 4),
}

# The only /soc nodes that may be live. Everything else stays disabled.
LIVE_SOC_LABELS = {"gic"}

# CPU label -> (MPIDR affinity, capacity, cluster domain, CPU idle state).
EXPECTED_CPUS = {
    "cpu0": (0x000, 779, "cluster_0_pd", "cpu_sleep_0"),
    "cpu1": (0x100, 779, "cluster_0_pd", "cpu_sleep_0"),
    "cpu2": (0x200, 780, "cluster_1_pd", "cpu_sleep_1"),
    "cpu3": (0x300, 780, "cluster_1_pd", "cpu_sleep_1"),
    "cpu4": (0x400, 780, "cluster_1_pd", "cpu_sleep_1"),
    "cpu5": (0x500, 780, "cluster_1_pd", "cpu_sleep_1"),
    "cpu6": (0x600, 1024, "cluster_2_pd", "cpu_sleep_2"),
}

# PSCI domain -> (parent domain, idle states).
EXPECTED_CLUSTER_DOMAINS = {
    "cluster_0_pd": (["top_cluster_pd"], ["cluster0_c3"]),
    "cluster_1_pd": (["top_cluster_pd"], ["cluster1_c3"]),
    "cluster_2_pd": (["top_cluster_pd"], ["cluster2_c3"]),
    "top_cluster_pd": ([], ["cluster_c4_lite", "cluster_c4_deep"]),
}

# Idle state -> (PSCI suspend parameter, entry, exit, minimum residency in us).
EXPECTED_IDLE_STATES = {
    "cpu_sleep_0": (0x40000003, 120, 300, 1800),
    "cpu_sleep_1": (0x40000003, 120, 300, 1600),
    "cpu_sleep_2": (0x40000003, 80, 400, 1300),
    "cluster0_c3": (0x40010033, 800, 700, 5000),
    "cluster1_c3": (0x40010033, 1000, 600, 5500),
    "cluster2_c3": (0x40010033, 500, 1000, 3000),
    "cluster_c4_lite": (0x40020133, 1800, 2000, 10000),
    "cluster_c4_deep": (0x40020333, 2100, 2300, 12000),
}

EXPECTED_GIC_REGS = [(0x09228000, 0x10000), (0x092A8000, 0x200000)]

BOOT_UART = "lsios_uart3"
EXPECTED_UART_REGS = [(0x3BDD6000, 0x100)]

# Watchdogs next to the CPUs: label -> (base, timeout in s, expiry action).
WATCHDOG_SIZE = 0x1000
WATCHDOG_CLOCK_HZ = 38400000
EXPECTED_WATCHDOGS = {
    "wdt0": (0x200C4000, 24, 0),
    "wdt1": (0x200C5000, 30, 1),
}

# What a first-boot board file may enable: nothing that needs the CPM firmware.
BOARD_DEVICES = {BOOT_UART, *EXPECTED_WATCHDOGS}

# SGIA interrupt aggregators: label -> (type, base, parent, lines). With parent
# None the summary interrupt is a GIC SPI, else it is a line of that aggregator.
SGIA_SIZE = 0x20
SGIA_LINES = 32
SGIA_MAX_DEPTH = 3
EXPECTED_SGIAS = {
    "fabstby_pulse_aggr_0": ("pulse", 0x04371000, None, [244]),
    "pcie_pulse_aggr_2": ("pulse", 0x049B0000, "pcie_level_aggr_1", [0]),
    "pcie_level_aggr_1": ("level", 0x049B00A0, None, [476]),
    "gsa_pulse_aggr_2": ("pulse", 0x05A1A000, "gsa_level_aggr_1", [0]),
    "gsa_level_aggr_1": ("level", 0x05A1A040, None, [344]),
    "cpuacc_pulse_aggr_0": ("pulse", 0x091C2000, None, [554]),
    "hsion_pulse_aggr_2": ("pulse", 0x0A1CD000, "hsion_level_aggr_1", [1]),
    "hsion_level_aggr_1": ("level", 0x0A1CD0A0, None, [356]),
    "aoss_pg_pulse_aggr_0": (
        "pulse", 0x0D856000, "aoss_aon_multicast_aggr_8", [0, 1, 2, 3, 4, 5, 6],
    ),
    "aoss_aon_multicast_aggr_8": ("level", 0x0E6020A0, "aoss_aon_level_aggr_1", [3]),
    "aoss_aon_level_aggr_1": ("level", 0x0E6020C0, None, [23]),
    "fabdisp_pulse_aggr_0": ("pulse", 0x0F371000, None, [232]),
    "dpu_multicast_aggr_2": ("level", 0x0F46E040, "dpu_level_aggr_0", [1]),
    "dpu_multicast_aggr_3": ("level", 0x0F46E060, "dpu_level_aggr_0", [2]),
    "dpu_level_aggr_0": ("level", 0x0F46E080, None, [229]),
    "dpu_pulse_aggr_3": ("pulse", 0x0F78F100, "dpu_multicast_aggr_2", [31]),
    "dpu_pulse_aggr_7": ("pulse", 0x0F78F180, "dpu_multicast_aggr_3", [3]),
    "g2d_multicast_aggr_0": ("level", 0x0F822000, None, [250]),
    "g2d_pulse_aggr_3": ("pulse", 0x0F9D00A0, "g2d_multicast_aggr_0", [14]),
    "gpu_pulse_aggr_1": ("pulse", 0x34896000, "gpu_multicast_aggr_5", [13]),
    "gpu_multicast_aggr_5": ("level", 0x34896020, None, [334]),
    "tpu_pulse_aggr_0": ("pulse", 0x36311000, "tpu_level_aggr_0", [0]),
    "tpu_level_aggr_0": ("level", 0x36311040, None, [525]),
    "aurora_pulse_aggr_0": ("pulse", 0x38061000, None, [123]),
    "hsios_pulse_aggr_2": ("pulse", 0x3C272000, None, [376]),
    "fabmed_pulse_aggr_0": ("pulse", 0x3D371000, None, [239]),
    "ispbe_multicast_aggr_2": ("level", 0x3D412000, None, [385]),
    "ispbe_pulse_aggr_14": ("pulse", 0x3D637060, "ispbe_multicast_aggr_2", [26]),
    "ispbe_pulse_aggr_15": ("pulse", 0x3D637160, "ispbe_multicast_aggr_2", [27]),
    "ispbe_pulse_aggr_16": ("pulse", 0x3D637260, "ispbe_multicast_aggr_2", [28]),
    "gcv_multicast_aggr_2": ("level", 0x3D812000, None, [254]),
    "gcv_pulse_aggr_9": ("pulse", 0x3D8A4060, "gcv_multicast_aggr_2", [18]),
    "gcv_pulse_aggr_10": ("pulse", 0x3D8A4160, "gcv_multicast_aggr_2", [19]),
    "codec_3p_multicast_aggr_0": ("level", 0x3DA6A000, None, [144]),
    "codec_3p_pulse_aggr_3": ("pulse", 0x3DA700C0, "codec_3p_multicast_aggr_0", [3]),
    "codec_3p_pulse_aggr_7": ("pulse", 0x3DA700E0, "codec_3p_multicast_aggr_0", [7]),
    "ispfe_multicast_aggr_4": ("level", 0x3E063000, "ispfe_level_aggr_1", [1]),
    "ispfe_level_aggr_1": ("level", 0x3E063040, None, [392]),
    "ispfe_pulse_aggr_9": ("pulse", 0x3E3A0120, "ispfe_multicast_aggr_4", [11]),
    "ispfe_pulse_aggr_10": ("pulse", 0x3E3A0140, "ispfe_multicast_aggr_4", [15]),
    "ispfe_pulse_aggr_11": ("pulse", 0x3E3A0160, "ispfe_multicast_aggr_4", [19]),
}

# SMMU -> aggregator and its lines for eventq, gerror and priq.
EXPECTED_SMMU_IRQS = {
    "amb_smmu": ("fabstby_pulse_aggr_0", [15, 17, 22]),
    "disp_smmu": ("fabdisp_pulse_aggr_0", [7, 9, 14]),
    "gpu_smmu": ("gpu_pulse_aggr_1", [19, 17, 16]),
    "tpu_smmu": ("tpu_pulse_aggr_0", [15, 13, 12]),
    "aurdsp_smmu": ("aurora_pulse_aggr_0", [24, 22, 21]),
    "med_smmu": ("fabmed_pulse_aggr_0", [9, 11, 16]),
}

# PMCG -> aggregator line. The stock DT gives the gpca TBU no interrupt.
EXPECTED_PMCG_IRQS = {
    "amb_smmu_pmcg": ("fabstby_pulse_aggr_0", 21),
    "amb_aoss_tbu_pmcg": ("aoss_pg_pulse_aggr_0", 3),
    "amb_gsa_tbu_pmcg": ("gsa_pulse_aggr_2", 0),
    "amb_gpca_tbu_pmcg": None,
    "amb_cpuacc_tbu_pmcg": ("cpuacc_pulse_aggr_0", 7),
    "amb_hsios_ufs_tbu_pmcg": ("hsios_pulse_aggr_2", 25),
    "amb_usbdp_tbu_pmcg": ("hsion_pulse_aggr_2", 28),
    "amb_pcie_tbu_pmcg": ("pcie_pulse_aggr_2", 18),
    "disp_smmu_pmcg": ("fabdisp_pulse_aggr_0", 13),
    "disp_dpu2_tbu_pmcg": ("dpu_pulse_aggr_7", 0),
    "disp_dpu1_tbu_pmcg": ("dpu_pulse_aggr_3", 0),
    "disp_g2d_tbu_pmcg": ("g2d_pulse_aggr_3", 0),
    "gpu_smmu_pmcg": ("gpu_pulse_aggr_1", 15),
    "gpu_tbu0_pmcg": ("gpu_pulse_aggr_1", 3),
    "gpu_tbu1_pmcg": ("gpu_pulse_aggr_1", 7),
    "gpu_tbu2_pmcg": ("gpu_pulse_aggr_1", 11),
    "tpu_smmu_pmcg": ("tpu_pulse_aggr_0", 11),
    "tpu_tbu0_pmcg": ("tpu_pulse_aggr_0", 3),
    "tpu_tbu1_pmcg": ("tpu_pulse_aggr_0", 7),
    "aurdsp_smmu_pmcg": ("aurora_pulse_aggr_0", 20),
    "aurdsp_tbu0_pmcg": ("aurora_pulse_aggr_0", 8),
    "aurdsp_tbu1_pmcg": ("aurora_pulse_aggr_0", 12),
    "aurdsp_tbu2_pmcg": ("aurora_pulse_aggr_0", 16),
    "med_smmu_pmcg": ("fabmed_pulse_aggr_0", 15),
    "med_ispfe0_tbu_pmcg": ("ispfe_pulse_aggr_9", 0),
    "med_ispfe1_tbu_pmcg": ("ispfe_pulse_aggr_10", 0),
    "med_ispfe2_tbu_pmcg": ("ispfe_pulse_aggr_11", 0),
    "med_ispbe0_tbu_pmcg": ("ispbe_pulse_aggr_14", 0),
    "med_ispbe1_tbu_pmcg": ("ispbe_pulse_aggr_15", 0),
    "med_ispbe2_tbu_pmcg": ("ispbe_pulse_aggr_16", 0),
    "med_gcv0_tbu_pmcg": ("gcv_pulse_aggr_9", 0),
    "med_gcv1_tbu_pmcg": ("gcv_pulse_aggr_10", 0),
    "med_c3p0_tbu_pmcg": ("codec_3p_pulse_aggr_3", 0),
    "med_c3p1_tbu_pmcg": ("codec_3p_pulse_aggr_7", 0),
}

# CPM power domain -> (the firmware's number, the nodes in it), as in the stock
# DT. gpu0 is also in the core logic domain.
EXPECTED_CPM_DOMAINS = {
    "aurdsp": (0x03, [
        "gxp", "aurdsp_smmu", "aurdsp_smmu_pmcg", "aurdsp_tbu0_pmcg", "aurdsp_tbu1_pmcg",
        "aurdsp_tbu2_pmcg", "aurora_pulse_aggr_0",
    ]),
    "codec_3p": (0x05, [
        "codec_3p_multicast_aggr_0", "codec_3p_pulse_aggr_3", "codec_3p_pulse_aggr_7",
    ]),
    "dpu": (0x08, [
        "disp_smmu", "dpu_level_aggr_0", "dpu_multicast_aggr_2", "dpu_multicast_aggr_3",
        "dpu_pulse_aggr_3", "dpu_pulse_aggr_7",
    ]),
    "g2d": (0x0E, ["g2d_multicast_aggr_0", "g2d_pulse_aggr_3"]),
    "gcv": (0x0F, ["gcv_multicast_aggr_2", "gcv_pulse_aggr_9", "gcv_pulse_aggr_10"]),
    "gpu": (0x17, [
        "gpu0", "gpu_core_logic_pd", "gpu_pf_state", "gpu_smmu", "gpu_smmu_pmcg",
        "gpu_tbu0_pmcg", "gpu_tbu1_pmcg", "gpu_tbu2_pmcg", "gpu_multicast_aggr_5",
        "gpu_pulse_aggr_1",
    ]),
    "hsio_n": (0x19, ["hsion_level_aggr_1", "hsion_pulse_aggr_2"]),
    "hsio_s": (0x1A, ["hsios_pulse_aggr_2"]),
    "ispbe": (0x1B, [
        "ispbe_multicast_aggr_2", "ispbe_pulse_aggr_14", "ispbe_pulse_aggr_15",
        "ispbe_pulse_aggr_16",
    ]),
    "ispfe": (0x1C, [
        "ispfe_level_aggr_1", "ispfe_multicast_aggr_4", "ispfe_pulse_aggr_9",
        "ispfe_pulse_aggr_10", "ispfe_pulse_aggr_11",
    ]),
    "pcie": (0x20, ["pcie_level_aggr_1", "pcie_pulse_aggr_2"]),
    "tpu": (0x21, [
        "santafe", "tpu_smmu", "tpu_smmu_pmcg", "tpu_tbu0_pmcg", "tpu_tbu1_pmcg",
        "tpu_level_aggr_0", "tpu_pulse_aggr_0",
    ]),
}

RAMOOPS_REGION = (0x95200000, 0x400000)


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


def load_binding_macros(repo_root: Path, header: str, macros: dict[str, str]) -> None:
    """Collect the integer #defines of a dt-bindings header and its includes."""
    text = (repo_root / "include" / header).read_text(encoding="utf-8")
    for nested in re.findall(r"^\s*#include <(dt-bindings/[^>]+)>", text, re.M):
        load_binding_macros(repo_root, nested, macros)
    for name, value in re.findall(
        r"^#define[ \t]+(\w+)[ \t]+(0[xX][0-9a-fA-F]+|\d+)[ \t]*$", text, re.M
    ):
        macros[name] = value


def preprocess_dts(path: Path, repo_root: Path) -> str:
    """Do what cpp does for these files: inline includes and expand macros.

    Handles only #include and integer macros. Anything else is left in the text
    and makes the parser fail.
    """
    macros: dict[str, str] = {}

    def include(match: re.Match[str]) -> str:
        if match.group(1):
            load_binding_macros(repo_root, match.group(1), macros)
            return ""
        return preprocess_dts(path.parent / match.group(2), repo_root)

    text = re.sub(
        r'^#include (?:<(dt-bindings/[^>]+)>|"([^"]+)")[ \t]*$',
        include,
        path.read_text(encoding="utf-8"),
        flags=re.M,
    )
    if macros:
        text = re.sub(rf"\b({'|'.join(macros)})\b", lambda m: macros[m.group(1)], text)
    return text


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


def parse_dts(
    text: str, refs: dict[str, DtNode] | None = None
) -> tuple[list[str], DtNode]:
    """Parse a DTS/DTSI/DTSO document into (directives, root_node).

    With refs, also accept top-level "&label { ... };" blocks and store them there.
    """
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
        if refs is not None and name.startswith("&"):
            if name[1:] in refs:
                raise ValidationError(f"multiple {name} blocks found")
            refs[name[1:]] = DtNode(name=name)
            pos = _parse_node_body(clean, brace_pos + 1, refs[name[1:]])
            continue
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


def expect_prop(node: DtNode, prop: str, expected: object) -> None:
    """Check a property: list of str or int, or None for a boolean property."""
    if prop not in node.props:
        raise ValidationError(f"{node.full_name}: missing {prop}")
    raw = node.props[prop]
    if expected is None:
        got: object = raw
    elif isinstance(expected, list) and expected and isinstance(expected[0], str):
        got = parse_string_list(raw)
    else:
        got = parse_u32_cells(raw)
    if got != expected:
        raise ValidationError(f"{node.full_name}: {prop} is {got}, expected {expected}")


def expect_refs(node: DtNode, prop: str, expected: list[str]) -> None:
    got = extract_phandle_refs(node.props.get(prop))
    if got != expected:
        raise ValidationError(f"{node.full_name}: {prop} is {got}, expected {expected}")


def get_label(labels: dict[str, DtNode], label: str) -> DtNode:
    node = labels.get(label)
    if node is None:
        raise ValidationError(f"mbu.dtsi: missing {label} node")
    return node


def validate_boot_nodes(root: DtNode, labels: dict[str, DtNode]) -> None:
    """Validate the CPUs, PSCI domains and idle states, timer, GIC and boot UART."""
    expect_refs(root, "interrupt-parent", ["gic"])

    cpus = root.child_by_name("cpus")
    if cpus is None:
        raise ValidationError("mbu.dtsi: missing /cpus node")
    got_cpus = [c.label for c in cpus.children if c.name == "cpu"]
    if got_cpus != list(EXPECTED_CPUS):
        raise ValidationError(f"mbu.dtsi: /cpus has {got_cpus}")
    for label, (mpidr, capacity, cluster, idle) in EXPECTED_CPUS.items():
        cpu = get_label(labels, label)
        check_unit_addr_matches(cpu, mpidr)
        expect_prop(cpu, "reg", [mpidr])
        expect_prop(cpu, "compatible", ["arm,armv8"])
        expect_prop(cpu, "device_type", ["cpu"])
        expect_prop(cpu, "enable-method", ["psci"])
        expect_prop(cpu, "capacity-dmips-mhz", [capacity])
        expect_refs(cpu, "power-domains", [f"{label}_pd"])
        expect_prop(cpu, "power-domain-names", ["psci"])
        domain = get_label(labels, f"{label}_pd")
        expect_prop(domain, "#power-domain-cells", [0])
        expect_refs(domain, "power-domains", [cluster])
        expect_refs(domain, "domain-idle-states", [idle])
    for label, (parents, states) in EXPECTED_CLUSTER_DOMAINS.items():
        domain = get_label(labels, label)
        expect_prop(domain, "#power-domain-cells", [0])
        expect_refs(domain, "power-domains", parents)
        expect_refs(domain, "domain-idle-states", states)
    for label, (param, entry, exit_us, residency) in EXPECTED_IDLE_STATES.items():
        state = get_label(labels, label)
        is_cpu = label.startswith("cpu_")
        expect_prop(
            state, "compatible", ["arm,idle-state" if is_cpu else "domain-idle-state"]
        )
        expect_prop(state, "arm,psci-suspend-param", [param])
        expect_prop(state, "entry-latency-us", [entry])
        expect_prop(state, "exit-latency-us", [exit_us])
        expect_prop(state, "min-residency-us", [residency])
        if is_cpu:
            expect_prop(state, "local-timer-stop", None)

    psci = root.child_by_name("psci")
    if psci is None:
        raise ValidationError("mbu.dtsi: missing /psci node")
    expect_prop(psci, "compatible", ["arm,psci-1.0"])
    expect_prop(psci, "method", ["smc"])

    timer = root.child_by_name("timer")
    if timer is None:
        raise ValidationError("mbu.dtsi: missing /timer node")
    expect_prop(timer, "compatible", ["arm,armv8-timer"])
    expect_prop(
        timer,
        "interrupts",
        [cell for ppi in (13, 14, 11, 10) for cell in (GIC_PPI, ppi, LEVEL_LOW, 0)],
    )

    gic = get_label(labels, "gic")
    expect_prop(gic, "compatible", ["arm,gic-v3"])
    expect_prop(gic, "#interrupt-cells", [4])
    expect_prop(gic, "interrupt-controller", None)
    expect_prop(gic, "interrupts", [GIC_PPI, 9, LEVEL_HIGH, 0])
    check_reg_windows(labels, "gic", EXPECTED_GIC_REGS)
    if gic.children:
        raise ValidationError("mbu.dtsi: gic must have no children (Malibu has no ITS)")

    uart = get_label(labels, BOOT_UART)
    expect_prop(uart, "compatible", ["google,lga-uart", "snps,dw-apb-uart"])
    check_reg_windows(labels, BOOT_UART, EXPECTED_UART_REGS)
    expect_prop(uart, "interrupts", [GIC_SPI, 400, LEVEL_HIGH, 0])
    expect_prop(uart, "clock-frequency", [200000000])
    expect_prop(uart, "reg-shift", [2])
    expect_prop(uart, "reg-io-width", [4])
    for prop in ("clocks", "resets", "power-domains"):
        if prop in uart.props:
            raise ValidationError(
                f"mbu.dtsi: {BOOT_UART} must not set {prop}: its provider is "
                "disabled or has no driver, so the UART would never probe"
            )


def validate_watchdogs(labels: dict[str, DtNode]) -> None:
    """Validate the watchdogs and the clock they count."""
    clock = get_label(labels, "gtc_osc")
    expect_prop(clock, "compatible", ["fixed-clock"])
    expect_prop(clock, "#clock-cells", [0])
    expect_prop(clock, "clock-frequency", [WATCHDOG_CLOCK_HZ])
    for label, (base, timeout, action) in EXPECTED_WATCHDOGS.items():
        check_reg_windows(labels, label, [(base, WATCHDOG_SIZE)])
        wdt = labels[label]
        expect_prop(wdt, "compatible", ["google,mbu-wdt"])
        expect_refs(wdt, "clocks", ["gtc_osc"])
        expect_prop(wdt, "timeout-sec", [timeout])
        expect_prop(wdt, "google,expiry-action", [action])


def parse_line_refs(node: DtNode, prop: str) -> list[tuple[str, int]]:
    """Parse <&aggregator line>, ... into [(label, line), ...]."""
    out: list[tuple[str, int]] = []
    for group in parse_cell_groups(node.props.get(prop)):
        if len(group) != 2 or not group[0].startswith("&"):
            raise ValidationError(f"{node.full_name}: malformed {prop} entry {group}")
        out.append((group[0][1:], int(group[1], 0)))
    return out


def validate_sgia_wiring(soc: DtNode, labels: dict[str, DtNode]) -> int:
    """Validate the SGIA aggregators and every SMMU and PMCG line through them."""
    found = {
        c.label
        for c in soc.children
        if any("sgia" in x for x in re.findall(r'"([^"]*)"', c.props.get("compatible") or ""))
    }
    if found != set(EXPECTED_SGIAS):
        raise ValidationError(
            f"mbu.dtsi: SGIA set mismatch: {sorted(found ^ set(EXPECTED_SGIAS), key=str)}"
        )

    # (aggregator, line) -> the node that drives it.
    used: dict[tuple[str, int], str] = {}

    def claim(aggr: str, line: int, user: DtNode) -> None:
        if aggr not in EXPECTED_SGIAS or not 0 <= line < SGIA_LINES:
            raise ValidationError(f"{user.full_name}: no such SGIA line {aggr}:{line}")
        if (aggr, line) in used:
            raise ValidationError(
                f"{user.full_name}: {aggr}:{line} is already used by {used[(aggr, line)]}"
            )
        used[(aggr, line)] = user.full_name

    for label, (kind, base, parent, lines) in EXPECTED_SGIAS.items():
        node = labels[label]
        expect_prop(node, "compatible", [f"google,{kind}-sgia"])
        check_reg_windows(labels, label, [(base, SGIA_SIZE)])
        expect_prop(node, "interrupt-controller", None)
        expect_prop(node, "#interrupt-cells", [1])
        if parent is None:
            if "interrupt-parent" in node.props:
                raise ValidationError(f"{node.full_name}: must use the GIC")
            expect_prop(node, "interrupts", [GIC_SPI, lines[0], LEVEL_HIGH, 0])
        else:
            expect_refs(node, "interrupt-parent", [parent])
            expect_prop(node, "interrupts", lines)
            for line in lines:
                claim(parent, line, node)

        depth = 1
        while parent is not None:
            depth += 1
            if depth > SGIA_MAX_DEPTH:
                raise ValidationError(f"{node.full_name}: SGIA chain is too deep")
            parent = EXPECTED_SGIAS[parent][2]

    for label, (aggr, lines) in EXPECTED_SMMU_IRQS.items():
        node = labels[label]
        expect_prop(node, "interrupt-names", ["eventq", "gerror", "priq"])
        if parse_line_refs(node, "interrupts-extended") != [(aggr, n) for n in lines]:
            raise ValidationError(f"mbu.dtsi: {label} interrupts must be {aggr} {lines}")
        for line in lines:
            claim(aggr, line, node)

    pmcgs = {c.label for c in soc.children if c.name == "pmu"}
    if pmcgs != set(EXPECTED_PMCG_IRQS):
        raise ValidationError(
            f"mbu.dtsi: PMCG label mismatch: {sorted(pmcgs ^ set(EXPECTED_PMCG_IRQS), key=str)}"
        )
    for label, expected in EXPECTED_PMCG_IRQS.items():
        node = labels[label]
        if expected is None:
            if "interrupts-extended" in node.props or "interrupts" in node.props:
                raise ValidationError(f"mbu.dtsi: {label} must have no interrupt")
            continue
        if parse_line_refs(node, "interrupts-extended") != [expected]:
            raise ValidationError(f"mbu.dtsi: {label} interrupt must be {expected}")
        claim(*expected, node)

    # SMMU and PMCG interrupts are pulses, which a level-sgia would lose.
    for aggr, _ in [*EXPECTED_SMMU_IRQS.values(), *filter(None, EXPECTED_PMCG_IRQS.values())]:
        if EXPECTED_SGIAS[aggr][0] != "pulse":
            raise ValidationError(f"mbu.dtsi: {aggr} must be a pulse-sgia")
    # An aggregator that nothing uses is a wiring mistake.
    unused = set(EXPECTED_SGIAS) - {aggr for aggr, _ in used}
    if unused:
        raise ValidationError(f"mbu.dtsi: SGIA without inputs: {sorted(unused)}")
    return len(found)


def validate_firmware_mailboxes(root: DtNode, labels: dict[str, DtNode]) -> None:
    """Validate the GSA and CPM firmware nodes and their MBA mailboxes."""
    check_reg_windows(labels, "gsa", EXPECTED_GSA_REGS)
    gsa = get_label(labels, "gsa")
    expect_prop(gsa, "compatible", ["google,mbu-gsa"])
    for prop, target, arg in (("mboxes", "gsa_ap_0_mba", "0"), ("iommus", "amb_smmu", "0x8701")):
        if parse_cell_groups(gsa.props.get(prop)) != [[f"&{target}", arg]]:
            raise ValidationError(f"mbu.dtsi: gsa.{prop} must be <&{target} {arg}>")

    gsa_mbox = get_label(labels, "gsa_ap_0_mba")
    expect_prop(gsa_mbox, "compatible", ["google,mba-ctrl"])
    expect_prop(gsa_mbox, "interrupts", EXPECTED_GSA_MBA_IRQ)
    if "queue-mode" in gsa_mbox.props:
        raise ValidationError("mbu.dtsi: the GSA mailbox holds one message, not a queue")

    check_reg_windows(labels, "cpm_mba_syscon", EXPECTED_CPM_SYSCON_REGS)
    channels = []
    for label, (base, spi, client, slots) in EXPECTED_CPM_MBOXES.items():
        check_reg_windows(labels, label, [(base, CPM_MBOX_SIZE)])
        mbox = labels[label]
        expect_prop(mbox, "compatible", ["google,mba-ctrl"])
        expect_prop(mbox, "interrupts", [GIC_SPI, spi, LEVEL_HIGH, 0])
        expect_prop(mbox, "#mbox-cells", [1])
        expect_prop(mbox, "queue-mode", None)
        expect_prop(mbox, "payload-size", [CPM_MSG_WORDS])
        expect_prop(mbox, "mba-ip-version", [3, 0])
        if parse_cell_groups(mbox.props.get("google,syscon-phandle")) != [
            ["&cpm_mba_syscon", str(client)]
        ]:
            raise ValidationError(f"mbu.dtsi: {label} must be client {client} of cpm_mba_syscon")
        channels += [[f"&{label}", str(slot)] for slot in range(slots)]

    cpm = root.child_by_name("cpm")
    if cpm is None or cpm.label != "cpm":
        raise ValidationError("mbu.dtsi: missing /cpm node")
    # "google,cpm" is the charging policy manager in the stock DT.
    expect_prop(cpm, "compatible", ["google,mbu-cpm"])
    expect_prop(cpm, "status", ["disabled"])
    if parse_cell_groups(cpm.props.get("mboxes")) != channels:
        raise ValidationError("mbu.dtsi: cpm.mboxes must list every queue slot in order")


def validate_cpm_power_domains(root: DtNode, soc: DtNode, labels: dict[str, DtNode]) -> int:
    """Validate which CPM power domain each node is in. Return how many are."""
    expect_prop(get_label(labels, "cpm"), "#power-domain-cells", [1])

    expected = {}
    for sid, users in EXPECTED_CPM_DOMAINS.values():
        for label in users:
            expected[label] = [("cpm", sid)]
    expected["gpu0"].append(("gpu_core_logic_pd", None))

    for label in expected:
        get_label(labels, label)
    for node in soc.walk():
        want = expected.get(node.label or "", [])
        got = []
        if "power-domains" in node.props:
            for group in parse_cell_groups(node.props["power-domains"]):
                if len(group) not in (1, 2) or not group[0].startswith("&"):
                    raise ValidationError(f"{node.full_name}: malformed power domain {group}")
                got.append((group[0][1:], int(group[1], 0) if len(group) == 2 else None))
        if got != want:
            raise ValidationError(f"{node.full_name}: power domains are {got}, expected {want}")
        # Access while the domain is off is fatal.
        if want:
            expect_prop(node, "status", ["disabled"])

    for node in root.walk():
        if "power-domains" in node.props and node.label not in expected:
            if "cpm" in extract_phandle_refs(node.props["power-domains"]):
                raise ValidationError(f"{node.full_name}: must not depend on the CPM")
    return len(expected)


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

        if child.label in LIVE_SOC_LABELS:
            if "status" in child.props:
                raise ValidationError(f"mbu.dtsi: /soc/{child.full_name} must not set status")
        elif "status" not in child.props or parse_string_list(child.props["status"]) != ["disabled"]:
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
    expect_refs(pf_state, "google,cpm", ["cpm"])
    votes = parse_cell_groups(pf_state.props.get("google,pf-state-rates"))
    if [[int(cell, 0) for cell in row] for row in votes] != EXPECTED_PF_STATE_VOTES:
        raise ValidationError("mbu.dtsi: gpu_pf_state votes do not match the GPU levels")

    check_reg_windows(labels, "gpu_core_logic_pd", EXPECTED_GPU_CORE_LOGIC_REGS)
    core_logic = labels["gpu_core_logic_pd"]
    expect_prop(core_logic, "compatible", ["google,mbu-gpu-core-logic-pd"])
    expect_prop(core_logic, "#power-domain-cells", [0])

    for label, expected_regs in EXPECTED_GSA_MBA_REGS.items():
        check_reg_windows(labels, label, expected_regs)
    for label, expected_regs in EXPECTED_TPU_GUEST_MBOX_REGS.items():
        check_reg_windows(labels, label, expected_regs)
        if parse_string_list(labels[label].props.get("reg-names")) != [
            "kci_mailbox",
            "vii_mailbox",
        ]:
            raise ValidationError(f"mbu.dtsi: {label} reg-names mismatch")
    validate_firmware_mailboxes(root, labels)
    validate_boot_nodes(root, labels)
    validate_watchdogs(labels)
    cpm_pd_count = validate_cpm_power_domains(root, soc, labels)
    sgia_count = validate_sgia_wiring(soc, labels)

    return {
        "labels": set(labels.keys()),
        "rmem_ranges": rmem_ranges,
        "soc_children": len(soc.children),
        "smmu_count": len(smmu_nodes),
        "tcu_pmcg_count": tcu_count,
        "tbu_pmcg_count": tbu_count,
        "sgia_count": sgia_count,
        "cpm_pd_count": cpm_pd_count,
        "gxp_node": gxp,
        "gxp_reg_names": gxp_reg_names,
    }


def validate_kodiak_board(board_text: str, mbu_info: dict[str, object]) -> None:
    """Validate mbu-kodiak.dts, given without the mbu.dtsi it includes."""
    refs: dict[str, DtNode] = {}
    directives, root = parse_dts(board_text, refs)
    if directives != ["/dts-v1/"]:
        raise ValidationError("mbu-kodiak.dts: must declare /dts-v1/; only")
    expect_prop(root, "compatible", ["google,mbu-kodiak", "google,mbu"])

    # Only these devices have everything they need described.
    if set(refs) != BOARD_DEVICES:
        raise ValidationError(
            f"mbu-kodiak.dts: must enable {sorted(BOARD_DEVICES)}, got {sorted(refs)}"
        )
    for label, ref in refs.items():
        if ref.children or ref.props != {"status": '"okay"'}:
            raise ValidationError(f"mbu-kodiak.dts: &{label} may only set status = \"okay\"")

    nodes = {c.full_name: c for c in root.children}
    expected_nodes = {
        "aliases", "chosen", "dpm", "memory@80000000", "reserved-memory", "soc_compatible",
    }
    if set(nodes) != expected_nodes:
        raise ValidationError(
            f"mbu-kodiak.dts: root node mismatch: {sorted(set(nodes) ^ expected_nodes)}"
        )

    expect_refs(nodes["aliases"], "serial0", [BOOT_UART])
    if not parse_string_list(nodes["chosen"].props.get("stdout-path"))[0].startswith("serial0"):
        raise ValidationError("mbu-kodiak.dts: stdout-path must be serial0")
    bootargs = parse_string_list(nodes["chosen"].props.get("bootargs"))[0].split()
    if "earlycon" not in bootargs or "arm64.nomte" not in bootargs:
        raise ValidationError("mbu-kodiak.dts: bootargs must have earlycon and arm64.nomte")

    # Zero-sized, so that DRAM comes from the bootloader alone.
    expect_prop(nodes["memory@80000000"], "device_type", ["memory"])
    expect_prop(nodes["memory@80000000"], "reg", [0, 0x80000000, 0, 0])

    if len(nodes["reserved-memory"].children) != 1:
        raise ValidationError("mbu-kodiak.dts: only ramoops belongs in /reserved-memory")
    ramoops = nodes["reserved-memory"].children[0]
    expect_prop(ramoops, "compatible", ["ramoops"])
    expect_prop(ramoops, "no-map", None)
    expect_prop(ramoops, "console-size", [0x200000])
    expect_prop(ramoops, "pmsg-size", [0x200000])
    if parse_reg_4cell(ramoops) != [RAMOOPS_REGION]:
        raise ValidationError("mbu-kodiak.dts: ramoops reg mismatch")
    check_unit_addr_matches(ramoops, RAMOOPS_REGION[0])
    for name, base, size in mbu_info["rmem_ranges"]:
        if ranges_overlap(*RAMOOPS_REGION, base, size):
            raise ValidationError(f"mbu-kodiak.dts: ramoops overlaps /reserved-memory/{name}")

    children = nodes["soc_compatible"].children
    if len(children) != 1:
        raise ValidationError("mbu-kodiak.dts: soc_compatible must have one child")
    for prop, value in (("product_id", 6), ("major", 1), ("minor", 0), ("pkg_mode", 0)):
        expect_prop(children[0], prop, [value])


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


def check_kodiak_dtb(dtc_bin: str, kodiak_text: str, tmp_dir: Path) -> None:
    """Compile mbu-kodiak.dts and check what ends up enabled in the DTB."""
    kodiak_dts = tmp_dir / "mbu-kodiak.dts"
    kodiak_dts.write_text(kodiak_text, encoding="utf-8")
    kodiak_dtb = tmp_dir / "mbu-kodiak.dtb"
    # No strict name checks: the bootloader dictates soc_compatible's names.
    for args in (
        ["-I", "dts", "-O", "dtb", "-@", "-o", str(kodiak_dtb), str(kodiak_dts)],
        ["-I", "dtb", "-O", "dts", "-q", str(kodiak_dtb)],
    ):
        res = subprocess.run([dtc_bin, *args], capture_output=True, text=True, check=False)
        if res.returncode != 0 or res.stderr.strip():
            raise ValidationError(
                f"dtc failed or warned on mbu-kodiak.dts (rc={res.returncode}): "
                f"{res.stderr.strip()}"
            )
    _, root = parse_dts(re.sub(r"^/memreserve/.*$", "", res.stdout, flags=re.M))
    live = {
        node.full_name
        for top in root.children
        if top.name in ("soc", "cpm")
        for node in (top.children or [top])
        if parse_string_list(node.props.get("status", '"okay"')) == ["okay"]
    }
    if live != {
        "interrupt-controller@9228000",
        "serial@3bdd6000",
        "watchdog@200c4000",
        "watchdog@200c5000",
    }:
        raise ValidationError(f"mbu-kodiak.dtb: unexpected set of live devices {sorted(live)}")


def run_dtc_roundtrip(
    dtc_bin: str,
    fdtoverlay_bin: str | None,
    mbu_text: str,
    kodiak_text: str,
    direct_path: Path,
    optin_path: Path,
) -> str:
    """Compile mbu.dtsi, mbu-kodiak.dts and the overlays, and apply the overlays.

    The two DT texts must be preprocessed; the overlays use no macros.
    """
    with tempfile.TemporaryDirectory() as tmp:
        tmp_dir = Path(tmp)
        mbu_wrap = tmp_dir / "mbu_wrap.dts"
        mbu_wrap.write_text("/dts-v1/;\n" + mbu_text, encoding="utf-8")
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

        check_kodiak_dtb(dtc_bin, kodiak_text, tmp_dir)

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
    mbu_text: str,
    direct_text: str,
    optin_text: str,
    binding_text: str,
    board_text: str,
) -> dict[str, object]:
    mbu_info = validate_mbu_dtsi(mbu_text)
    validate_kodiak_board(board_text, mbu_info)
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
    mbu_text: str,
    direct_text: str,
    optin_text: str,
    binding_text: str,
    board_text: str,
) -> int:
    """Run negative mutation tests proving every key guardrail fails closed."""
    # Without comments, so that no mutation lands in one.
    mbu_text = strip_dts_comments(mbu_text)
    board_text = strip_dts_comments(board_text)
    gpu_domains = "<&cpm 0x17>,\n\t\t\t\t\t<&gpu_core_logic_pd>"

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
        (
            "wdt-clock-drift",
            mbu_text.replace("clock-frequency = <38400000>", "clock-frequency = <24576000>"),
        ),
        ("wdt-address-drift", mbu_text.replace("0x200c4000 0x0 0x1000", "0x200c4000 0x0 0x2000")),
        (
            "wdt-expiry-action-swapped",
            mbu_text.replace("google,expiry-action = <1>", "google,expiry-action = <0>"),
        ),
        ("wdt-timeout-dropped", mbu_text.replace("timeout-sec = <24>;", "")),
        ("wdt1-dropped", drop_dts_node(mbu_text, "wdt1")),
        (
            "wdt-live-in-soc",
            re.sub(r'(\bwdt0: [^}]*)"disabled"', r'\1"okay"', mbu_text),
        ),
    ]
    for label in NON_COHERENT_WALK_SMMUS:
        mbu_mutations.append(
            (
                f"{label}-dma-coherent",
                re.sub(rf"(\b{label}: [^{{]*{{)", r"\1\n\t\t\tdma-coherent;", mbu_text),
            )
        )

    # Boot nodes and interrupt wiring: (name, old text, new text).
    for name, old, new in (
        ("cpu-gem5-compatible", '"arm,armv8"', '"gem5,armv8"'),
        ("cpu-mpidr-drift", "reg = <0x600>", "reg = <0x700>"),
        ("cpu-capacity-drift", "<1024>", "<1023>"),
        ("cpu-wrong-cluster", "power-domains = <&cluster_2_pd>", "power-domains = <&cluster_1_pd>"),
        ("cpu-idle-param-drift", "<0x40000003>", "<0x40000004>"),
        ("top-idle-state-dropped", "<&cluster_c4_lite>,", ""),
        ("psci-hvc", 'method = "smc"', 'method = "hvc"'),
        ("timer-active-high", "<1 13 8 0>", "<1 13 4 0>"),
        ("gic-3-cells", "#interrupt-cells = <4>", "#interrupt-cells = <3>"),
        ("gic-redistributor-moved", "0x092a8000", "0x09288000"),
        ("gic-disabled", "#interrupt-cells = <4>;", '#interrupt-cells = <4>; status = "disabled";'),
        ("root-interrupt-parent-dropped", "interrupt-parent = <&gic>;", ""),
        ("gsa-mailbox-irq-drift", "<0 336 4 0>", "<0 337 4 0>"),
        ("gsa-moved", "reg = <0x0 0x0e010000", "reg = <0x0 0x0e011000"),
        ("gsa-samsung-compatible", '"google,mbu-gsa"', '"google,gs201-gsa"'),
        ("gsa-laguna-stream-id", "<&amb_smmu 0x8701>", "<&amb_smmu 0x8201>"),
        ("gsa-mailbox-queue-mode", "<&gsa_mba_syscon 0>;", "<&gsa_mba_syscon 0>; queue-mode;"),
        ("cpm-syscon-span", "0x0ea50000 0x0 0x50", "0x0ea50000 0x0 0x1000"),
        ("cpm-request-mailbox-moved", "reg = <0x0 0x0ea60000", "reg = <0x0 0x0ea62000"),
        ("cpm-request-irq-drift", "<0 15 4 0>", "<0 17 4 0>"),
        ("cpm-response-irq-drift", "<0 16 4 0>", "<0 15 4 0>"),
        ("cpm-response-wrong-client", "<&cpm_mba_syscon 1>", "<&cpm_mba_syscon 0>"),
        ("cpm-queue-mode-dropped", "queue-mode;", ""),
        ("cpm-message-size-drift", "payload-size = <4>", "payload-size = <8>"),
        ("cpm-ip-version-drift", "mba-ip-version = <3 0>", "mba-ip-version = <2 0>"),
        ("cpm-charging-policy-compatible", '"google,mbu-cpm"', '"google,cpm"'),
        ("cpm-slots-swapped", "<&cpm_req_mba 0>, <&cpm_req_mba 1>",
         "<&cpm_req_mba 1>, <&cpm_req_mba 0>"),
        ("cpm-slot-dropped", "<&cpm_resp_mba 2>, <&cpm_resp_mba 3>", "<&cpm_resp_mba 2>"),
        ("cpm-enabled", '#power-domain-cells = <1>;\n\t\tstatus = "disabled"',
         '#power-domain-cells = <1>;\n\t\tstatus = "okay"'),
        ("cpm-not-a-power-domain-provider", "#power-domain-cells = <1>;", ""),
        ("cpm-power-domain-cells-drift", "#power-domain-cells = <1>", "#power-domain-cells = <0>"),
        (
            "uart-in-cpm-domain",
            "clock-frequency = <200000000>;",
            "clock-frequency = <200000000>; power-domains = <&cpm 0x1a>;",
        ),
        ("cpu-in-cpm-domain", "power-domains = <&cpu6_pd>", "power-domains = <&cpm 0x17>"),
        ("tpu-domain-drift", "power-domains = <&cpm 0x21>", "power-domains = <&cpm 0x20>"),
        ("sgia-domain-dropped", "power-domains = <&cpm 0x1b>;", ""),
        ("gpu-without-cpm-domain", gpu_domains, "<&gpu_core_logic_pd>"),
        ("gpu-without-core-logic", gpu_domains, "<&cpm 0x17>"),
        ("gpu-domains-swapped", gpu_domains, "<&gpu_core_logic_pd>, <&cpm 0x17>"),
        (
            "gsa-pmcg-invented-domain",
            "<&gsa_pulse_aggr_2 0>;",
            "<&gsa_pulse_aggr_2 0>; power-domains = <&cpm 0x17>;",
        ),
        ("gpu-pf-state-no-cpm", "google,cpm = <&cpm>;", ""),
        ("gpu-pf-state-vote-drift", "<4 3 6>", "<4 3 5>"),
        ("gpu-pf-state-vote-row-dropped", "<7 7 13>, <7 7 13>, <7 7 13>", "<7 7 13>, <7 7 13>"),
        ("gpu-core-logic-moved", "reg = <0x0 0x3480a004", "reg = <0x0 0x3480a008"),
        (
            "uart-waits-for-cpm-clock",
            "clock-frequency = <200000000>;",
            "clock-frequency = <200000000>; clocks = <&gpu_pf_state>;",
        ),
        ("uart-spi-drift", "<0 400 4 0>", "<0 401 4 0>"),
        ("uart-enabled-in-dtsi", 'reg-shift = <2>;\n\t\t\tstatus = "disabled"',
         'reg-shift = <2>;\n\t\t\tstatus = "okay"'),
        ("sgia-type-swapped", "google,pulse-sgia", "google,level-sgia"),
        ("sgia-base-drift", "0x36311040 0x0 0x20", "0x36311040 0x0 0x40"),
        ("sgia-spi-drift", "<0 525 4 0>", "<0 524 4 0>"),
        (
            "sgia-self-parent",
            "interrupt-parent = <&aoss_aon_level_aggr_1>",
            "interrupt-parent = <&aoss_aon_multicast_aggr_8>",
        ),
        ("sgia-parent-line-dropped", "<5>, <6>;", "<5>;"),
        ("smmu-irqs-swapped", "<&tpu_pulse_aggr_0 15>", "<&tpu_pulse_aggr_0 13>"),
        ("smmu-irq-names-dropped", 'interrupt-names = "eventq", "gerror", "priq";', ""),
        ("pmcg-line-drift", "<&gpu_pulse_aggr_1 11>", "<&gpu_pulse_aggr_1 12>"),
        ("pmcg-line-dropped", "interrupts-extended = <&codec_3p_pulse_aggr_7 0>;", ""),
        (
            "gpca-pmcg-invented-irq",
            "<0x0 0x04222000 0x0 0x1000>;",
            "<0x0 0x04222000 0x0 0x1000>; interrupts-extended = <&fabstby_pulse_aggr_0 0>;",
        ),
    ):
        mbu_mutations.append((name, mbu_text.replace(old, new, 1)))
    # The first "<&cpm 0x17>;" of these nodes is their own.
    for label in ("gpu_core_logic_pd", "gpu_pf_state"):
        head, body = mbu_text.split(f"{label}: ", 1)
        mbu_mutations += [
            (f"{label}-without-domain",
             f"{head}{label}: " + body.replace("power-domains = <&cpm 0x17>;", "", 1)),
            (f"{label}-enabled",
             f"{head}{label}: " + body.replace('status = "disabled"', 'status = "okay"', 1)),
        ]
    mbu_mutations.append(("sgia-dropped", drop_dts_node(mbu_text, "hsios_pulse_aggr_2")))

    all_mutations = [(name, (*texts, board_text)) for name, texts in mutations]
    all_mutations.extend(
        (name, (text, direct_text, optin_text, binding_text, board_text))
        for name, text in mbu_mutations
    )
    # Mutations that only touch mbu-kodiak.dts.
    for name, old, new in (
        ("board-compatible-drift", '"google,mbu-kodiak"', '"google,mbu-other"'),
        (
            "board-enables-smmu",
            "&lsios_uart3 {",
            '&tpu_smmu {\n\tstatus = "okay";\n};\n\n&lsios_uart3 {',
        ),
        ("board-uart-left-disabled", 'status = "okay"', 'status = "disabled"'),
        ("board-watchdog-left-out", '&wdt1 {\n\tstatus = "okay";\n};\n', ""),
        (
            "board-changes-watchdog",
            '&wdt0 {\n\tstatus = "okay";',
            '&wdt0 {\n\ttimeout-sec = <1>;\n\tstatus = "okay";',
        ),
        ("board-guesses-dram-size", "0x80000000 0x0 0x0>", "0x80000000 0x0 0x80000000>"),
        ("board-memory-dropped", "memory@80000000", "memory@90000000"),
        ("ramoops-overlaps-bootloader-log", "0x95200000 0x0 0x400000", "0x95200000 0x0 0x500000"),
        ("ramoops-mapped", "no-map;", ""),
        ("board-soc-revision-drift", "major = <0x1>", "major = <0x0>"),
        ("board-allows-mte", "arm64.nomte", ""),
    ):
        all_mutations.append(
            (
                name,
                (mbu_text, direct_text, optin_text, binding_text, board_text.replace(old, new, 1)),
            )
        )

    baseline = (mbu_text, direct_text, optin_text, binding_text, board_text)
    for name, texts in all_mutations:
        if texts == baseline:
            raise AssertionError(f"negative self-test changes nothing: {name}")
        _expect_fail(name, lambda: run_all_checks(*texts))
    return len(all_mutations)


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
    kodiak_path = root / "arch/arm64/boot/dts/exynos/google/mbu-kodiak.dts"
    direct_path = root / "drivers/soc/google/gxp/dts/gxp-direct-scratchpad.dtso"
    optin_path = root / "drivers/soc/google/gxp/dts/gxp-retail-direct-optin.dtso"
    binding_path = (
        root / "Documentation/devicetree/bindings/soc/google/google,gxp-aurora.yaml"
    )

    mbu_text = preprocess_dts(mbu_path, root)
    kodiak_text = preprocess_dts(kodiak_path, root)
    board_text, n_includes = re.subn(
        r'^#include "mbu\.dtsi"$', "", kodiak_path.read_text(encoding="utf-8"), flags=re.M
    )
    if n_includes != 1:
        raise ValidationError("mbu-kodiak.dts: must include mbu.dtsi")
    direct_text = direct_path.read_text(encoding="utf-8")
    optin_text = optin_path.read_text(encoding="utf-8")
    binding_text = binding_path.read_text(encoding="utf-8")

    texts = (mbu_text, direct_text, optin_text, binding_text, board_text)
    summary = run_all_checks(*texts)

    dtc_bin = args.dtc or shutil.which("dtc")
    fdtoverlay_bin = args.fdtoverlay or shutil.which("fdtoverlay")
    binary_status = "dtc=skipped"
    if dtc_bin:
        binary_status = run_dtc_roundtrip(
            dtc_bin, fdtoverlay_bin, mbu_text, kodiak_text, direct_path, optin_path
        )

    self_test_status = ""
    if args.self_test:
        n_mut = run_self_tests(*texts)
        self_test_status = f", self_tests={n_mut}/{n_mut}"

    mbu_info = summary["mbu"]
    print(
        "GXP_DT_CONTRACT_VERIFY PASS: "
        f"rmem={len(mbu_info['rmem_ranges'])}, "
        f"soc={mbu_info['soc_children']}, "
        f"smmu={mbu_info['smmu_count']}, "
        f"pmcg={mbu_info['tcu_pmcg_count']}tcu+{mbu_info['tbu_pmcg_count']}tbu, "
        f"sgia={mbu_info['sgia_count']}, "
        f"cpm_domain_users={mbu_info['cpm_pd_count']}, board=mbu-kodiak, "
        f"overlays=2, binding=ok, {binary_status}{self_test_status}"
    )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except ValidationError as exc:
        print(f"GXP_DT_CONTRACT_VERIFY FAIL: {exc}", file=sys.stderr)
        raise SystemExit(1)
