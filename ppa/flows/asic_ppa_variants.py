#!/usr/bin/env python3
"""The implementation-variant sweep: one row per (block, PDK, parameter) point.

The committed `results/asic_ppa.csv` holds one row per (block, PDK) at the default
geometry, because that is the mapping the rest of the repository quotes.  A variant
sweep is a different question: *what does each implementation choice cost?*  Here that
is the two SFU datapaths (path B PWL vs path A micro-sequencer), the two multiplier
structures (segmented vs shared-CSA), the shared coefficient ROM, the group-score block
and the register file at a reduced register count.  Its rows are an experiment, so they
live in their own file, `asic_ppa_variants.csv`, with the parameter override in a `param`
column.

The sweep is reproducible in two steps:

    # 1. measure every point (each one writes its own log under ppa/logs/)
    SXRV_OSS_CAD_SUITE=/opt/oss-cad-suite \
    python3 ppa/flows/asic_ppa_variants.py --measure --csv /tmp/opencode/variants.csv

    # 2. assemble the rows from the logs (no re-synthesis)
    python3 ppa/flows/asic_ppa_variants.py --csv ppa/results/asic_ppa_variants.csv

Step 2 is the one that writes the committed file, and it reads the logs rather than the
synthesiser, so a sweep that has already been measured can be re-assembled without
spending another hour of synthesis.  The logs themselves are not in the repository
(`.gitignore` keeps `ppa/logs/*.log` out, as it does for every other flow), so the
committed CSV is the sweep's evidence: a clone that wants to check a number re-measures
the point, and a clone that wants the table reads the CSV.
"""

from __future__ import annotations

import argparse
import csv
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ppa" / "flows"))

import asic_ppa  # noqa: E402  (the flow is a sibling script, not an installed package)

# (block, pdk, param) triples; param is None for the default geometry.  Four block
# points - eight rows - are the ones that do not map: the coefficient
# ROM, the full register file (default and REGS=8) and the matrix unit.  They are not
# skipped - a point that does not map is a row with `status = failed`, and the row is
# kept - but a measurement of them has to be capped, because "the mapper does not finish"
# is only a statement about a run that was stopped.  The cap is the caller's `timeout`
# wrapper (this repository's sweep used 1 200 s for the full register file, 1 800 s for
# the reduced one and for the coefficient ROM, 5 400 s for the matrix unit); the flow
# itself has no time limit of its own.  `sxrv_lane` maps with its register file and FP
# macro black-boxed (see asic_ppa.BLACKBOX_MODULES).
POINTS = (
    ("sxrv_sfu_lane_pwl", "sky130", None),
    ("sxrv_sfu_lane_pwl", "ihp-sg13g2", None),
    ("sxrv_sfu_lane_micro", "sky130", None),
    ("sxrv_sfu_lane_micro", "ihp-sg13g2", None),
    ("sxrv_sfu_coeff", "sky130", None),
    ("sxrv_sfu_coeff", "ihp-sg13g2", None),
    ("sxrv_int_pipe", "sky130", "MUL_IMPL=0"),
    ("sxrv_int_pipe", "sky130", "MUL_IMPL=1"),
    ("sxrv_int_pipe", "ihp-sg13g2", "MUL_IMPL=0"),
    ("sxrv_int_pipe", "ihp-sg13g2", "MUL_IMPL=1"),
    ("sxrv_int_mul", "sky130", None),
    ("sxrv_int_mul", "ihp-sg13g2", None),
    ("int_mul_csa_leaf_wrap", "sky130", None),
    ("int_mul_csa_leaf_wrap", "ihp-sg13g2", None),
    ("sxrv_groupscore", "sky130", None),
    ("sxrv_groupscore", "ihp-sg13g2", None),
    ("sxrv_vrf", "sky130", "REGS=8"),
    ("sxrv_vrf", "ihp-sg13g2", "REGS=8"),
    ("sxrv_vrf", "sky130", None),
    ("sxrv_vrf", "ihp-sg13g2", None),
    ("sxrv_mxu", "sky130", None),
    ("sxrv_mxu", "ihp-sg13g2", None),
    ("sxrv_lane", "sky130", None),
    ("sxrv_lane", "ihp-sg13g2", None),
)

PDKS = tuple(dict.fromkeys(p[1] for p in POINTS))
BLOCKS = tuple(dict.fromkeys(p[0] for p in POINTS))

FIELDS = ["block", "pdk", "param", "clock_mhz", "cells", "dff_cells", "area_um2",
          "nand2_um2", "ge", "kge", "tool", "budget_row", "caveat", "status"]

def point_rows(pdk: str, block: str, param: str | None, toolchain: str,
               from_logs: bool, out_csv: pathlib.Path) -> list[dict]:
    """Measure (or re-read) one point and return its row."""
    tag = param.replace("=", "") if param else "default"
    tmp = out_csv.with_suffix(f".{pdk}.{block}.{tag}.tmp.csv")
    argv = ["--pdk", pdk, "--block", block, "--toolchain", toolchain,
            "--no-merge", "--csv", str(tmp)]
    if param:
        argv += ["--param", param]
    if from_logs:
        argv.append("--from-logs")
    asic_ppa.main(argv)
    if not tmp.exists():
        return []
    with tmp.open() as fh:
        rows = list(csv.DictReader(fh))
    tmp.unlink(missing_ok=True)
    return rows


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--csv", metavar="PATH", required=True,
                    help="where to write the merged variant table")
    ap.add_argument("--pdk", action="append", choices=PDKS)
    ap.add_argument("--block", action="append", choices=BLOCKS)
    ap.add_argument("--toolchain", default="host", choices=["host", "docker"],
                    help="which synthesis backend the logs came from")
    ap.add_argument("--measure", action="store_true",
                    help="re-synthesise every point instead of re-reading the logs")
    args = ap.parse_args(argv)

    out_csv = pathlib.Path(args.csv)
    out_csv.parent.mkdir(parents=True, exist_ok=True)

    rows: list[dict] = []
    missing: list[str] = []
    for block, pdk, param in POINTS:
        if args.pdk and pdk not in args.pdk:
            continue
        if args.block and block not in args.block:
            continue
        got = point_rows(pdk, block, param, args.toolchain, not args.measure, out_csv)
        if not got:
            missing.append(f"{pdk}/{block}/{param or 'default'}")
            continue
        rows.extend(got)

    with out_csv.open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {out_csv} ({len(rows)} rows)")
    if missing:
        print("no log for: " + ", ".join(missing), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
