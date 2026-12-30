#!/usr/bin/env python3
"""Generic-gate synthesis breakdown for the LMUL=8 rename/RAW structures.

This is the technology-independent companion to `asic_ppa.py` for the RAT and VIQ
slices whose full liberty-mapped ABC run is long on the 16-entry queue.  It runs
the same `read_slang` front end, `techmap`s to Yosys generic gates, and reports
the cell count, flip-flop count and longest topological path (generic levels).

    python3 ppa/flows/rename_group_generic.py

Results go to `ppa/results/rename_group_generic.csv`; logs to
`ppa/logs/rename_group_<name>.log`.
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

# name -> (sources, extra read_slang arguments)
BLOCKS = {
    "sxrv_rat": (["rtl/sxrv/sxrv_rat.sv"], []),
    "rat_lookup_alloc_wrap": (["rtl/sxrv/sxrv_rat.sv",
                               "verif/formal/rat_lookup_alloc_wrap.sv"], []),
    "rat_free_flush_wrap": (["rtl/sxrv/sxrv_rat.sv",
                             "verif/formal/rat_free_flush_wrap.sv"], []),
    "group_overlap_wrap": (["verif/formal/group_overlap_wrap.sv"], []),
    "viq_ready_wrap_d4": (["rtl/sxrv/sxrv_viq.sv",
                           "verif/formal/viq_ready_wrap.sv"], ["-G", "DEPTH=4"]),
    "viq_ready_wrap_d16": (["rtl/sxrv/sxrv_viq.sv",
                            "verif/formal/viq_ready_wrap.sv"], []),
    # The die-scale rename width: the dependency bitmaps are 192 bits per entry
    # instead of the Phase-1 64.  Measured as its own row so the 64-bit rows
    # stay comparable with their own baseline.
    "viq_ready_wrap_d16_p192": (["rtl/sxrv/sxrv_viq.sv",
                                 "verif/formal/viq_ready_wrap.sv"], ["-G", "PHYS=192"]),
}

CELL_LINE = re.compile(r"^\s+(\d+)\s+cells$", re.M)
FF_LINE = re.compile(r"^\s+(\d+)\s+(\$_DFF\w*)$", re.M)
LTP_LINE = re.compile(r"Longest topological path in .*\(length=(\d+)\)")


def find_yosys() -> str:
    candidates = []
    if os.environ.get("SXRV_YOSYS"):
        candidates.append(os.environ["SXRV_YOSYS"])
    if os.environ.get("SXRV_OSS_CAD_SUITE"):
        candidates.append(str(pathlib.Path(os.environ["SXRV_OSS_CAD_SUITE"]) / "bin" / "yosys"))
    candidates += [str(pathlib.Path.home() / "oss-cad-suite" / "bin" / "yosys"),
                   "/opt/oss-cad-suite/bin/yosys", "yosys"]
    for candidate in candidates:
        if candidate == "yosys" or pathlib.Path(candidate).is_file():
            return candidate
    return "yosys"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--from-logs", action="store_true",
                    help="re-parse existing ppa/logs/rename_group_<block>.log files")
    args = ap.parse_args(argv)
    BUILD.mkdir(parents=True, exist_ok=True)
    LOGS.mkdir(parents=True, exist_ok=True)
    RESULTS.mkdir(parents=True, exist_ok=True)
    yosys = find_yosys()
    rows = []
    for name, (sources, extra) in BLOCKS.items():
        top = "viq_ready_wrap" if name.startswith("viq_ready_wrap") else name
        reads = " ".join(sources)
        g = " ".join(extra)
        script = "\n".join([
            f"read_slang --allow-use-before-declare --unroll-limit=100000 -DSXRV_SYNTH -Irtl/sxrv "
            f"{g} --top {top} rtl/sxrv/sxrv_pkg.sv rtl/sxrv/sxrv_int_pkg.sv {reads}",
            f"hierarchy -top {top}",
            "proc",
            "flatten",
            "opt -fast",
            "memory",
            "techmap",
            "opt -fast",
            "stat",
            "ltp -noff",
            "",
        ])
        ys = BUILD / f"rename_group_{name}.ys"
        log = LOGS / f"rename_group_{name}.log"
        ys.write_text(script)
        if args.from_logs:
            if not log.exists():
                print(f"missing log: {log.relative_to(ROOT)}", file=sys.stderr)
                return 1
            text = log.read_text()
        else:
            proc = subprocess.run([yosys, "-q", "-s", str(ys), "-l", str(log)],
                                  cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  text=True)
            text = log.read_text() if log.exists() else proc.stdout
            if proc.returncode != 0:
                sys.stderr.write(f"FAIL {name}: yosys exit {proc.returncode}\n{text[-2000:]}\n")
                return 1
        cells = CELL_LINE.findall(text)
        ffs = sum(int(m[0]) for m in FF_LINE.findall(text))
        ltp = LTP_LINE.search(text)
        row = {
            "block": name,
            "cell_count": int(cells[-1]) if cells else "",
            "ff_count": ffs,
            "logic_levels": int(ltp.group(1)) if ltp else "",
        }
        print(f"{name:<24} cells={row['cell_count']:>7} ff={row['ff_count']:>4} "
              f"levels={row['logic_levels']:>5}", flush=True)
        rows.append(row)
    out = RESULTS / "rename_group_generic.csv"
    with out.open("w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=["block", "cell_count", "ff_count", "logic_levels"],
                                lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(f"wrote {out.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
