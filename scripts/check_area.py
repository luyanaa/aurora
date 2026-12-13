#!/usr/bin/env python3
"""Check the SX-RV integration area budget against the CVA6 red line.

Reads rtl/area/area_budget.csv and asserts:
  * CVA6-side delta  <= 146 kGE   (904 + 146 = 1050 kGE = 1.05 MGE)
  * SX-RV-side total within 10% of the 520 kGE planning figure
  * no block has an unknown confidence label
Exit code 0 on success, 1 on any violation.
"""
from __future__ import annotations

import csv
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
CSV = ROOT / "rtl" / "area" / "area_budget.csv"

CVA6_BASE_KGE = 904.0
CVA6_LIMIT_KGE = 1050.0          # 1.05 MGE red line
SX_BUDGET_KGE = 520.0
SX_TOLERANCE = 0.10
LABELS = {"measured", "published", "interpolated", "extrapolated", "assumed"}


def main() -> int:
    rows = []
    with CSV.open() as fh:
        for row in csv.DictReader(
            line for line in fh if line.strip() and not line.startswith("#")
        ):
            rows.append(row)

    errors = []
    totals = {"cva6": 0.0, "sxrv": 0.0}
    for row in rows:
        side = row["side"].strip()
        kge = float(row["kge"])
        conf = row["confidence"].strip()
        if side not in totals:
            errors.append(f"unknown side {side!r} in {row['block']}")
            continue
        if conf not in LABELS:
            errors.append(f"unknown confidence {conf!r} in {row['block']}")
        totals[side] += kge

    cva6_total = CVA6_BASE_KGE + totals["cva6"]
    sx_total = totals["sxrv"]

    print(f"{'side':6} {'kGE':>8}")
    print(f"{'cva6':6} {totals['cva6']:8.1f}  (base {CVA6_BASE_KGE:.0f} -> {cva6_total:.0f})")
    print(f"{'sxrv':6} {sx_total:8.1f}  (budget {SX_BUDGET_KGE:.0f})")
    print()

    if cva6_total > CVA6_LIMIT_KGE:
        errors.append(
            f"CVA6 total {cva6_total:.0f} kGE exceeds the {CVA6_LIMIT_KGE:.0f} kGE red line"
        )
    if abs(sx_total - SX_BUDGET_KGE) > SX_TOLERANCE * SX_BUDGET_KGE:
        errors.append(
            f"SX-RV total {sx_total:.0f} kGE is outside +/-{SX_TOLERANCE:.0%} of {SX_BUDGET_KGE:.0f}"
        )

    if errors:
        for e in errors:
            print(f"FAIL {e}")
        return 1

    headroom = CVA6_LIMIT_KGE - cva6_total
    print(f"PASS area budget: CVA6 leaves {headroom:.0f} kGE of headroom, SX-RV at {sx_total:.0f} kGE")
    return 0


if __name__ == "__main__":
    sys.exit(main())
