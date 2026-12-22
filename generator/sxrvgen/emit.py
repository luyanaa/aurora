"""Emit: the write side of the generator.

Two products, both derived from a single ``DesignPoint``:

* ``rtl/sxrv/sxrv_config.svh`` — the structural parameters the RTL elaborates on.
  Hand-written RTL includes it instead of repeating literals, so the sequencer's
  VIQ depth and the analyzer's VIQ depth cannot drift apart.
* ``reports/generated/*`` — the study tables, one markdown file per study plus CSV.

Everything here is deterministic: the same design point must produce byte-identical
output, which is what makes ``check`` a plain comparison instead of a diff heuristic.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

from .schema import DesignPoint
from .tables import Table

HEADER_PATH = "rtl/sxrv/sxrv_config.svh"
REPORT_DIR = "reports/generated"
GENERATED_BY = "generator/sxrvgen (python -m sxrvgen emit)"


def _digest(dp: DesignPoint) -> str:
    """Stable fingerprint of the design point, embedded in the header banner."""
    canon = json.dumps(dp.to_dict(), sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(canon.encode()).hexdigest()[:16]


def _macros(dp: DesignPoint) -> list[tuple[str, int, str]]:
    """(name, value, comment) triples. Comments carry the unit and the derivation."""
    m = dp.metrics()
    cfg = dp.to_config()
    issue_width = cfg.scalar.eff_issue_width()
    vl_elems = dp.vlen_bits // 64
    per_lane = vl_elems // dp.lanes
    return [
        ("XLEN", 64, "scalar width"),
        ("CORES", dp.cores, "SX-RV vector cores on the die"),
        ("LANES", dp.lanes, "lanes per core"),
        ("VLEN_BITS", dp.vlen_bits, "one architectural vector register"),
        # The register is a fixed number of *bits*; how many elements that is depends on the
        # element width, so both views are emitted and the RTL derives one from the other.
        ("VRF_REG_BITS", dp.vlen_bits // dp.lanes,
         "bits per architectural vector register, per lane"),
        ("ELEN", 64, "widest element the datapath carries (vsew)"),
        ("VL_ELEMS", vl_elems, "64-bit elements per architectural vector register"),
        ("ELEMS_PER_LANE", per_lane, "elements a lane holds at ELEN=64; one pass of the VFU"),
        ("FREQ_MHZ", int(round(m.freq_ghz * 1000)), "derated target clock"),
        ("VIQ_DEPTH", dp.viq_depth, "vector issue queue entries"),
        ("DISP_PORTS", dp.vec_ports, "vector issue ports (1i-2p)"),
        ("SCALAR_ISSUE_WIDTH", issue_width, "CVA6 stays single issue"),
        ("ARCH_VREGS", dp.arch_vreg, "architectural vector registers"),
        ("PHYS_VREGS", dp.phys_vreg, "physical vector registers (rename width)"),
        ("LLC_KB", int(round(dp.llc_mb * 1024)), "shared last-level cache"),
        ("MEM_UNITS", dp.mem_units, f"{dp.mem_gen} channels/units"),
        ("ID_W", 8, "CV-X-IF transaction id width"),
        ("DMA_TAGS", 8, "async 2D DMA completion tags"),
        # One completion channel per enumerator of fu_e, not per implemented unit: the
        # reserved MXU/PERM slots must have a channel to hand a fault back on.
        ("NUM_FU", 8, "VFU, MXU, SFU, HBLSU, HOLSU, DMA, PERM, reserved"),
        ("TLB_ENTRIES", 64, "shared L2 TLB entries (128 when the die allows)"),
        ("TLB_WAYS", 4, "shared L2 TLB associativity"),
        ("PTW_PORTS", 3, "page-table walker arbitration ports"),
        ("SFU_MODE", 1 if dp.sfu_mode == "micro" else 0,
         "SFU implementation: 0 = PWL (path B), 1 = micro-sequenced (path A)"),
    ]


def config_header(dp: DesignPoint) -> str:
    """Render ``sxrv_config.svh``. No timestamps: output depends only on ``dp``."""
    m = dp.metrics()
    width = max(len("SXRV_CFG_" + n) for n, _, _ in _macros(dp))
    lines = [
        "// Copyright 2025 Aurora / SX-RV contributors",
        "// SPDX-License-Identifier: SHL-2.0",
        "//",
        "// GENERATED FILE — DO NOT EDIT.",
        f"// Produced by {GENERATED_BY} from generator/config/baseline.json.",
        f"// Design point {dp.name!r}, fingerprint {_digest(dp)}.",
        "//",
        f"//   node {dp.node}, {dp.cores} cores x {dp.lanes} lanes, "
        f"VLEN {dp.vlen_bits} ({dp.vlen_bits // 64} x 64-bit elements)",
        f"//   {m.freq_ghz:.2f} GHz derated, {m.area_total:.1f} mm², {m.power_total:.1f} W, "
        f"{m.peak_gflops:.1f} GF peak",
        "//",
        "// Change the design point, not this file: `make generator` rewrites it and",
        "// `make check` fails when the checked-in copy is stale.",
        "",
        "`ifndef SXRV_CONFIG_SVH",
        "`define SXRV_CONFIG_SVH",
        "",
    ]
    for name, value, comment in _macros(dp):
        key = "SXRV_CFG_" + name
        lines.append(f"`define {key.ljust(width)} {str(value):<8} // {comment}")
    lines += [
        "",
        "`endif // SXRV_CONFIG_SVH",
        "",
    ]
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# Reports
# ---------------------------------------------------------------------------
STUDY_TITLES = {
    "anchors": "Anchor backtest",
    "baseline": "Baseline design point",
    "node-sweep": "Node sweep under a power budget",
    "memory-sweep": "Memory generations at a fixed arithmetic ratio",
    "pareto": "Pareto front",
    "sensitivity": "Coefficient sensitivity",
}

STUDY_ORDER = ["anchors", "baseline", "node-sweep", "memory-sweep", "pareto",
               "sensitivity"]


def _preamble(title: str, dp: DesignPoint) -> str:
    return (
        f"# {title}\n\n"
        "> GENERATED FILE — DO NOT EDIT. Regenerate with `make generator`, which runs\n"
        f"> `{GENERATED_BY}` from `generator/config/baseline.json`\n"
        f"> (design point {dp.name!r}, fingerprint `{_digest(dp)}`).\n\n"
        "Numbers come from the vendored quantitative model in `generator/engine`; see\n"
        "`generator/engine/PROVENANCE.md` for its sources and known limitations.\n"
    )


def report_name(study: str) -> str:
    return f"{study}.md"


def render_report(study: str, tables: list[Table], dp: DesignPoint) -> str:
    """One markdown file per study: preamble, then each table as a section."""
    title = STUDY_TITLES.get(study, study.replace("-", " ").title())
    parts = [_preamble(title, dp)]
    for t in tables:
        md = t.to_markdown()
        if md.startswith("### "):          # tables are sections, not subsections
            md = "## " + md[4:]
        parts.append(md)
    return "\n".join(parts).rstrip() + "\n"


def _csv_dir(outdir: Path) -> Path:
    return outdir / "csv"


def write_study(outdir: Path, study: str, tables: list[Table],
                dp: DesignPoint) -> list[Path]:
    outdir.mkdir(parents=True, exist_ok=True)
    written = []
    md = outdir / report_name(study)
    md.write_text(render_report(study, tables, dp))
    written.append(md)
    csvdir = _csv_dir(outdir)
    csvdir.mkdir(exist_ok=True)
    for t in tables:
        path = csvdir / f"{t.name}.csv"
        path.write_text(t.to_csv())
        written.append(path)
    return written


def write_index(outdir: Path, studies: dict[str, list[Table]], failures: list[str],
                dp: DesignPoint) -> Path:
    """Human entry point for the generated tree."""
    lines = [_preamble("Generated reports", dp), ""]
    if failures:
        lines += ["## Anchor failures", ""]
        lines += [f"- {f}" for f in failures]
        lines += [""]
    else:
        lines += ["## Anchor status", "",
                  "All anchors reproduce inside their tolerance.", ""]
    lines += ["## Files", "", "| study | markdown | tables |", "|---|---|---|"]
    for study in STUDY_ORDER:
        if study not in studies:
            continue
        tables = studies[study]
        names = ", ".join(f"`csv/{t.name}.csv`" for t in tables)
        lines.append(f"| {study} | [`{report_name(study)}`]({report_name(study)}) | {names} |")
    lines += ["", "## Key figures", "",
              "| quantity | value |", "|---|---|"]
    m = dp.metrics()
    lines += [
        f"| die area | {m.area_total:.1f} mm² |",
        f"| die power | {m.power_total:.1f} W |",
        f"| peak | {m.peak_gflops:.1f} GF |",
        f"| achieved | {m.achieved_gflops:.1f} GF |",
        f"| B/FLOP | {m.b_per_flop:.2f} |",
        f"| frequency | {m.freq_ghz:.2f} GHz |",
        "",
    ]
    path = outdir / "README.md"
    path.write_text("\n".join(lines))
    return path


def write_summary_json(outdir: Path, studies: dict[str, list[Table]],
                       failures: list[str], dp: DesignPoint) -> Path:
    m = dp.metrics()
    data = {
        "generated_by": GENERATED_BY,
        "design_point": dp.to_dict(),
        "fingerprint": _digest(dp),
        "metrics": {
            "area_mm2": round(m.area_total, 3),
            "power_w": round(m.power_total, 3),
            "freq_ghz": round(m.freq_ghz, 3),
            "peak_gflops": round(m.peak_gflops, 2),
            "achieved_gflops": round(m.achieved_gflops, 2),
            "b_per_flop": round(m.b_per_flop, 3),
            "die_yield": round(m.die_yield, 3),
            "cost_usd": round(m.cost_usd, 3),
        },
        "anchors_ok": not failures,
        "anchor_failures": failures,
        "studies": {k: [t.name for t in v] for k, v in studies.items()},
    }
    path = outdir / "summary.json"
    path.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")
    return path


# ---------------------------------------------------------------------------
# Drift
# ---------------------------------------------------------------------------
def check_header(path: Path, dp: DesignPoint) -> list[str]:
    """Compare the checked-in header with what the design point would produce."""
    want = config_header(dp)
    if not path.exists():
        return [f"{path} is missing; run `make generator`"]
    have = path.read_text()
    if have == want:
        return []
    want_lines, have_lines = want.splitlines(), have.splitlines()
    problems = []
    for i, (a, b) in enumerate(zip(have_lines, want_lines), start=1):
        if a != b:
            problems.append(f"{path}:{i}: expected {a!r}, found {b!r}")
            break
    if not problems:
        problems.append(f"{path} differs in length from the generated header")
    return problems


def check_reports(outdir: Path, studies: dict[str, list[Table]], dp: DesignPoint,
                  failures: list[str]) -> list[str]:
    problems = []
    for study, tables in studies.items():
        path = outdir / report_name(study)
        want = render_report(study, tables, dp)
        if not path.exists():
            problems.append(f"{path} is missing; run `make generator`")
        elif path.read_text() != want:
            problems.append(f"{path} is stale; run `make generator`")
        for t in tables:
            cpath = _csv_dir(outdir) / f"{t.name}.csv"
            if not cpath.exists():
                problems.append(f"{cpath} is missing; run `make generator`")
            elif cpath.read_text() != t.to_csv():
                problems.append(f"{cpath} is stale; run `make generator`")
    idx = outdir / "README.md"
    if not idx.exists():
        problems.append(f"{idx} is missing; run `make generator`")
    if failures:
        problems.append(f"{len(failures)} anchor failure(s): " + "; ".join(failures))
    return problems
