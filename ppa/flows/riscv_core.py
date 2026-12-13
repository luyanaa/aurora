#!/usr/bin/env python3
"""RISC-V core registry and core-level PPA.

The scalar core is the part of the SX-RV budget (`rtl/area/area_budget.csv`) with the
weakest evidence: 904 kGE for CVA6, labelled *extrapolated*. This flow exists to replace
that with numbers, one core at a time, from the same three-stage pipeline the SX-RV
blocks use:

    fetch or generate RTL  ->  yosys synth  ->  map to a PDK library  ->  kGE

`cores.json` is the registry: where each core's RTL comes from, what generates it, and
how far this repository has actually got with it. Nothing here invents a core; it records
the command and runs it.

Usage:
    python3 ppa/flows/riscv_core.py --list
    python3 ppa/flows/riscv_core.py --synth picorv32 --pdk sky130
"""
from __future__ import annotations

import argparse
import csv
import json
import pathlib
import re
import shutil
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
CORES = ROOT / "ppa" / "cores" / "cores.json"
WORK = ROOT / "build" / "cores"
RESULTS = ROOT / "ppa" / "results"
LOGS = ROOT / "ppa" / "logs"
sys.path.insert(0, str(ROOT / "ppa" / "flows"))
from asic_ppa import (PDKS, lib_path, parse_stat, resolve_toolchain,  # noqa: E402
                      run_in_container)

STAT_AREA = re.compile(r"Chip area for module '[\\]?(\w+)':\s+([0-9.]+)")


def load() -> list[dict]:
    return json.loads(CORES.read_text())["cores"]


def fetch(core: dict) -> pathlib.Path:
    dest = WORK / core["name"]
    if dest.exists():
        return dest
    if core["kind"] == "in-tree":
        return ROOT / core["path"]
    if core["kind"] == "generator":
        raise SystemExit(f"{core['name']} is a generator; run:\n  {core['generator']}\n"
                         f"inside the IIC-OSIC-TOOLS container, then synthesise the output")
    dest.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(["git", "clone", "--depth", "1", core["repo"], str(dest)], check=True)
    return dest


def synth(core: dict, pdk_name: str, delay_ps: int | None,
          toolchain: str = "docker") -> dict:
    pdk = PDKS[pdk_name]
    lib = lib_path(pdk, toolchain)
    delay = delay_ps or pdk["delay_ps"]
    base = fetch(core)
    rel = base.relative_to(ROOT)
    files = " ".join(str(rel / f) for f in core["files"])
    # read_slang takes --top; read_verilog does not (hierarchy -top handles it).
    if core.get("language") == "systemverilog":
        reads = f"read_slang --top {core['top']}"
    else:
        reads = "read_verilog -sv"
    script = ROOT / "build" / "ppa" / f"core_{core['name']}_{pdk_name}.ys"
    script.parent.mkdir(parents=True, exist_ok=True)
    script.write_text("\n".join([
        f"{reads} {files}",
        f"hierarchy -top {core['top']}",
        f"synth -top {core['top']} -flatten",
        "memory_map",
        f"dfflibmap -liberty {lib}",
        f"abc -liberty {lib} -D {delay}",
        "setundef -zero",
        "opt_clean -purge",
        f"stat -liberty {lib}",
        "",
    ]))
    log = LOGS / f"core_{core['name']}_{pdk_name}.{toolchain}.log"
    out = run_in_container(f"yosys -s {script.relative_to(ROOT)} 2>&1 | tee {log.relative_to(ROOT)}",
                           check=False, toolchain=toolchain)
    st = parse_stat(out)
    n2_out = run_in_container(
        f"python3 ppa/tools/library_area.py {lib} {pdk['nand2']}",
        check=False, toolchain=toolchain)
    m = re.search(r"^([0-9]+\.[0-9]+)\s*$", n2_out, re.M)
    n2 = float(m.group(1)) if m else 0.0
    ge = st["area_um2"] / n2 if n2 else 0.0
    return {"core": core["name"], "pdk": pdk_name, "clock_mhz": round(1e6 / delay, 1),
            "cells": st["cells"], "dff_cells": st["dff_cells"],
            "area_um2": round(st["area_um2"], 1), "kge": round(ge / 1000, 1),
            "status": "ok" if st["area_um2"] else "failed"}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--synth")
    ap.add_argument("--pdk", default="sky130", choices=sorted(PDKS))
    ap.add_argument("--delay-ps", type=int)
    ap.add_argument("--toolchain", default="auto", choices=["auto", "host", "docker"])
    args = ap.parse_args(argv)

    cores = load()
    if args.list or not args.synth:
        for c in cores:
            print(f"{c['name']:<10} {c['kind']:<9} {c['status']:<28} {c['note'][:60]}")
        return 0

    core = next((c for c in cores if c["name"] == args.synth), None)
    if core is None:
        raise SystemExit(f"unknown core {args.synth!r}; see --list")
    LOGS.mkdir(parents=True, exist_ok=True)
    RESULTS.mkdir(parents=True, exist_ok=True)
    toolchain = resolve_toolchain(args.toolchain)
    row = synth(core, args.pdk, args.delay_ps, toolchain)
    row["tool"] = toolchain
    print(f"{row['core']} on {row['pdk']} at {row['clock_mhz']} MHz: "
          f"{row['cells']} cells, {row['dff_cells']} FF, {row['area_um2']} µm², "
          f"{row['kge']} kGE [{row['status']}]")
    with (RESULTS / "riscv_cores.csv").open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(row))
        w.writeheader()
        w.writerow(row)
    return 0 if row["status"] == "ok" else 1


if __name__ == "__main__":
    raise SystemExit(main())
