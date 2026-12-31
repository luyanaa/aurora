#!/usr/bin/env python3
"""The geometry sweep: one row per (block, PDK, physical-register-count) point.

The committed `results/asic_ppa.csv` holds one row per (block, PDK) at the default
geometry, because that is the mapping the rest of the repository quotes.  A geometry
sweep is a different question: *how does the block scale when the rename window grows?*
Its rows are an experiment, so they live in their own file, `asic_ppa_geometry.csv`,
with the parameter override in a `param` column.

The sweep is reproducible in two steps:

    # 1. measure every point (each one writes its own log under ppa/logs/)
    for pdk in sky130 ihp-sg13g2; do
      for blk in sxrv_rat sxrv_viq; do
        for n in 64 96 128 192; do
          python3 ppa/flows/asic_ppa.py --pdk $pdk --block $blk --param PHYS=$n \
              --toolchain host --no-merge
        done
      done
    done

    # 2. assemble the rows from the logs (no re-synthesis)
    python3 ppa/flows/asic_ppa_geometry.py --csv ppa/results/asic_ppa_geometry.csv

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

PDKS = ("sky130", "ihp-sg13g2")
BLOCKS = ("sxrv_rat", "sxrv_viq")
PHYS = (64, 96, 128, 192)

FIELDS = ["block", "pdk", "param", "clock_mhz", "cells", "dff_cells", "area_um2",
          "nand2_um2", "ge", "kge", "tool", "budget_row", "caveat", "status"]


def point_rows(pdk: str, block: str, phys: int, toolchain: str,
               from_logs: bool, out_csv: pathlib.Path) -> list[dict]:
    """Measure (or re-read) one point and return its row."""
    tmp = out_csv.with_suffix(f".{pdk}.{block}.PHYS{phys}.tmp.csv")
    argv = ["--pdk", pdk, "--block", block, "--param", f"PHYS={phys}",
            "--toolchain", toolchain, "--no-merge", "--csv", str(tmp)]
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
                    help="where to write the merged geometry table")
    ap.add_argument("--pdk", action="append", choices=PDKS)
    ap.add_argument("--block", action="append", choices=BLOCKS)
    ap.add_argument("--phys", action="append", type=int, choices=PHYS)
    ap.add_argument("--toolchain", default="host", choices=["host", "docker"],
                    help="which synthesis backend the logs came from")
    ap.add_argument("--measure", action="store_true",
                    help="re-synthesise every point instead of re-reading the logs")
    args = ap.parse_args(argv)

    pdks = args.pdk or list(PDKS)
    blocks = args.block or list(BLOCKS)
    physs = args.phys or list(PHYS)
    out_csv = pathlib.Path(args.csv)
    out_csv.parent.mkdir(parents=True, exist_ok=True)

    rows: list[dict] = []
    missing: list[str] = []
    for pdk in pdks:
        for block in blocks:
            for phys in physs:
                got = point_rows(pdk, block, phys, args.toolchain,
                                 not args.measure, out_csv)
                if not got:
                    missing.append(f"{pdk}/{block}/PHYS={phys}")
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
