#!/usr/bin/env python3
"""FPGA PPA of the SX-RV RTL blocks on Xilinx 7-series, in two stages.

Stage 1 — synthesis (`synth_xilinx`), runs in the **native** IIC-OSIC-TOOLS container:
fast, no device database needed, and it is the number that matters for "does this fit".

Stage 2 — place and route (`nextpnr-xilinx`), runs in the **regymm/OpenXC7** container:
the open Xilinx 7-series flow. That image ships nextpnr-xilinx, the prjxray database and
`bbaexport.py`, but no prebuilt chip database, and this host is aarch64 while the image
is amd64, so everything in it runs under qemu emulation. Because of that, stage 2 is
opt-in (`--pnr`) and refuses to start without a chipdb it can find.

Usage:
    python3 ppa/flows/fpga_ppa.py                       # synthesis, all blocks
    python3 ppa/flows/fpga_ppa.py --device xc7a100t     # fit against a bigger part
    python3 ppa/flows/fpga_ppa.py --pnr --chipdb path/to/xc7a100t.bin
"""
from __future__ import annotations

import argparse
import csv
import os
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
BUILD = ROOT / "build" / "ppa"
LOGS = ROOT / "ppa" / "logs"
RESULTS = ROOT / "ppa" / "results"

# Logic capacity of the parts the flow knows about (Xilinx DS180/DS181).
DEVICES = {
    "xc7a35t": {"lut": 20800, "ff": 41600, "bram36": 50, "dsp": 90},
    "xc7a50t": {"lut": 32600, "ff": 65200, "bram36": 75, "dsp": 120},
    "xc7a100t": {"lut": 63400, "ff": 126800, "bram36": 135, "dsp": 240},
    "xc7a200t": {"lut": 134600, "ff": 269200, "bram36": 365, "dsp": 740},
}

BLOCKS = {
    "sxrv_rat": ["rtl/sxrv/sxrv_rat.sv"],
    "sxrv_viq": ["rtl/sxrv/sxrv_viq.sv"],
    "sxrv_sequencer": ["rtl/sxrv/sxrv_rat.sv", "rtl/sxrv/sxrv_viq.sv",
                       "rtl/sxrv/sxrv_sequencer.sv"],
    "sxrv_l2tlb": ["rtl/sxrv/sxrv_l2tlb.sv"],
    "sxrv_macrofusion": ["rtl/sxrv/sxrv_macrofusion.sv"],
    "sxrv_vtype_cache": ["rtl/sxrv/sxrv_vtype_cache.sv"],
    "sxrv_store_gate": ["rtl/sxrv/sxrv_store_gate.sv"],
}

CELLS = {
    "lut": re.compile(r"LUT[1-6]$"),
    "ff": re.compile(r"FD(RE|CE|PE|SE|RE_1)?$"),
    "carry": re.compile(r"CARRY4$"),
    "bram": re.compile(r"RAMB(18|36)E1$"),
    "dsp": re.compile(r"DSP48E1$"),
    "muxf": re.compile(r"MUXF[78]$"),
}
FMAX = re.compile(r"Max frequency for clock\s+'([^']+)':\s+([0-9.]+) MHz")


def run(backend: str, cmd: str) -> str:
    """backend is one of host / iic / xc7, dispatched by ppa/tools/run.sh."""
    proc = subprocess.run([str(ROOT / "ppa/tools/run.sh"), backend, cmd],
                          cwd=ROOT, capture_output=True, text=True)
    text = proc.stdout + proc.stderr
    return "\n".join(l for l in text.splitlines() if not l.startswith("[INFO]"))


def parse_counts(text: str) -> dict:
    """Cell counts from `stat`, per section, keeping the largest section.

    yosys prints a table per module section and the same types again in a later section,
    so summing the whole log double counts. Each `=== name ===` section is a self-
    contained table; the largest one is the whole design.
    """
    sections: list[list[str]] = [[]]
    for line in text.splitlines():
        if line.startswith("=== "):
            sections.append([])
        sections[-1].append(line)

    best = {k: 0 for k in CELLS}
    best["io"] = 0
    best_total = -1
    for sec in sections:
        counts = {k: 0 for k in CELLS}
        counts["io"] = 0
        for line in sec:
            m = re.match(r"^\s+(\d+)\s+([A-Za-z_][\w$]*)\s*$", line)
            if not m:
                continue
            n, name = int(m.group(1)), m.group(2)
            if re.match(r"(IBUF|OBUF)", name):
                counts["io"] += n
                continue
            for key, rx in CELLS.items():
                if rx.search(name):
                    counts[key] += n
        total = counts["lut"] + counts["ff"]
        if total > best_total:
            best, best_total = counts, total
    return best


def resolve_toolchain(requested: str) -> str:
    if requested in ("host", "docker"):
        return requested
    suite = pathlib.Path(os.environ.get("SXRV_OSS_CAD_SUITE",
                                        pathlib.Path.home() / "oss-cad-suite"))
    return "host" if (suite / "bin" / "yosys").exists() else "docker"


def synth(block: str, sources: list[str], device: str,
          toolchain: str = "docker") -> tuple[dict, str]:
    files = " ".join(sources)
    cmd = (f"yosys -p \"read_slang -Irtl/sxrv --top {block} rtl/sxrv/sxrv_pkg.sv rtl/sxrv/sxrv_int_pkg.sv {files}; "
           f"synth_xilinx -family xc7 -top {block} -flatten; stat; "
           f"write_json -compat-int build/ppa/{block}_xc7.json\" 2>&1")
    out = run("host" if toolchain == "host" else "iic", cmd)
    (LOGS / f"fpga_synth_{block}.{toolchain}.log").write_text(out)
    return parse_counts(out), out


def pnr(block: str, device: str, chipdb: pathlib.Path, period_ns: float) -> dict:
    """Place and route one block; returns Fmax and utilisation or an error string."""
    netlist = BUILD / f"{block}_xc7.json"
    if not netlist.exists():
        return {"fmax_mhz": 0.0, "note": "run synthesis first"}
    xdc = ROOT / "ppa" / "constraints" / "sxrv_fpga.xdc"
    out = run("xc7",
              f"nextpnr-xilinx --chipdb /work/{chipdb} --xdc /work/{xdc} "
              f"--json /work/{netlist} --fasm /work/build/ppa/{block}.fasm "
              f"--timing-allow-fail --freq {1000 / period_ns:.1f} 2>&1")
    (LOGS / f"fpga_pnr_{block}.log").write_text(out)
    m = FMAX.search(out)
    return {"fmax_mhz": float(m.group(2)) if m else 0.0,
            "note": "ok" if m else "no timing report"}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--device", default="xc7a100t", choices=sorted(DEVICES))
    ap.add_argument("--block", action="append", choices=sorted(BLOCKS))
    ap.add_argument("--pnr", action="store_true")
    ap.add_argument("--chipdb", type=pathlib.Path)
    ap.add_argument("--period-ns", type=float, default=6.7, help="150 MHz default")
    ap.add_argument("--toolchain", default="auto", choices=["auto", "host", "docker"])
    ap.add_argument("--from-logs", action="store_true",
                    help="re-parse ppa/logs/fpga_synth_* instead of re-synthesising")
    args = ap.parse_args(argv)

    BUILD.mkdir(parents=True, exist_ok=True)
    LOGS.mkdir(parents=True, exist_ok=True)
    RESULTS.mkdir(parents=True, exist_ok=True)
    cap = DEVICES[args.device]
    blocks = args.block or list(BLOCKS)
    toolchain = resolve_toolchain(args.toolchain)

    if args.pnr and not args.chipdb:
        print("--pnr needs --chipdb; the image ships no prebuilt database.\n"
              "Generate one with the two commands in ppa/README.md (one-off, hours "
              "under emulation).", file=sys.stderr)
        return 2

    rows = []
    for block in blocks:
        if args.from_logs:
            log = LOGS / f"fpga_synth_{block}.{toolchain}.log"
            if not log.exists():
                print(f"  {block}: no log; run without --from-logs first", flush=True)
                continue
            counts = parse_counts(log.read_text())
        else:
            counts, _ = synth(block, BLOCKS[block], args.device, toolchain)
        row = {"block": block, "device": args.device, "tool": toolchain, **counts,
               "lut_pct": round(100 * counts["lut"] / cap["lut"], 1),
               "ff_pct": round(100 * counts["ff"] / cap["ff"], 1),
               "fmax_mhz": 0.0, "note": "synthesis only"}
        if args.pnr and args.chipdb:
            res = pnr(block, args.device, args.chipdb, args.period_ns)
            row["fmax_mhz"], row["note"] = res["fmax_mhz"], res["note"]
        print(f"  {block}: {counts['lut']} LUT, {counts['ff']} FF, "
              f"{counts['carry']} CARRY4, {counts['bram']} BRAM "
              f"({row['lut_pct']}% of {args.device})" +
              (f", Fmax {row['fmax_mhz']:.1f} MHz" if row["fmax_mhz"] else ""), flush=True)
        rows.append(row)

    out = RESULTS / f"fpga_ppa_{args.device}.csv"
    merged: dict[tuple[str, str, str], dict] = {}
    if out.exists():                       # keep the other toolchain's rows
        with out.open() as fh:
            for row in csv.DictReader(fh):
                key = (row["block"], row["device"], row.get("tool") or "docker")
                row["tool"] = key[2]
                merged[key] = row
    for row in rows:
        merged[(row["block"], row["device"], row["tool"])] = {k: str(v) for k, v in row.items()}
    with out.open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows([merged[k] for k in sorted(merged)])
    print(f"wrote {out.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
