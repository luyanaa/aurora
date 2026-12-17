#!/usr/bin/env python3
"""Check the SX-RV integration area budget against the CVA6 red line.

Reads rtl/area/area_budget.csv and asserts three separate things, because they are
three different kinds of claim:

  * CVA6-side delta <= 146 kGE   (904 + 146 = 1050 kGE = 1.05 MGE)
  * SX-RV *integration* total    within 10% of the 520 kGE planning figure
  * SX-RV *execution* total      at the default lane count <= 1200 kGE

The split into integration and execution is what Phase 1 forced. The 520 kGE figure
was always a budget for the fixed part of the design: rename, issue queue, dispatch,
retire, the fence/CSR block, the shared TLB and the DMA queue. Those do not care how
many lanes exist. The lanes do: each one is a register file plus a datapath, and the
`count` column says how many of them a row stands for. Averaging the two into one
total is how a 4-lane design and an 8-lane design end up quoting the same number.

The execution ceiling is a planning figure, not a measurement, and it is set per
configuration rather than per lane so that a wider design has to argue for itself:
8 lanes is over 2000 kGE and fails this check, which is the intended outcome (reports/13
section 13.9 and reports/14 section 14.7).

The ceiling moved from 1000 to 1200 kGE when the Phase 2 operand collector landed, and the
reason is recorded rather than hidden: the lane needed three more read ports on every bank,
which is 312 kGE across four lanes, and it bought a 2.3x element rate (1.31 -> 0.56 cycles
per element of the vector). That is a trade worth making, but it is a trade, and the number
in this file is the record of it.

The 520 was tested in reports/15 section 15.48, when the issue queue was synthesised for the
first time since the chaining work: the queue and its dispatcher cost 163.6 kGE together
against the 123 the two rows guessed, so the integration total is 552 - six percent over the
plan and inside this check's band, but no longer with any slack. Two things about that number
are worth keeping. It is the *instantiated* cost: a standalone VIQ synthesises to 183.1,
which is 47 kGE higher because flattening into its parent drops the pins and propagates the
constants, so a block measured on its own is an upper bound and the ledger should carry what
the block costs where it sits. And the queue is now the block to argue about rather than the
TLB or the DMA queue - the first reduction is already in (comparing vl through a saturated
12-bit key instead of the 64-bit field, worth 15.4 kGE), and replacing the 16 x 16 dependency
matrix with a per-register last-writer table is the candidate after that.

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
SX_BUDGET_KGE = 520.0            # integration only
SX_TOLERANCE = 0.10
EXEC_LIMIT_KGE = 1200.0          # execution at the default lane count
LABELS = {"measured", "published", "interpolated", "extrapolated", "assumed"}
CLASSES = {"integration", "execution"}


def main() -> int:
    rows = []
    with CSV.open() as fh:
        for row in csv.DictReader(
            line for line in fh if line.strip() and not line.startswith("#")
        ):
            rows.append(row)

    errors = []
    totals = {"cva6": 0.0, "sxrv_integration": 0.0, "sxrv_execution": 0.0}
    lane_count = 0
    for row in rows:
        side = row["side"].strip()
        block = row["block"].strip()
        kge = float(row["kge"])
        count = int(row.get("count") or 1)
        cls = (row.get("class") or "integration").strip()
        conf = row["confidence"].strip()
        if side not in ("cva6", "sxrv"):
            errors.append(f"unknown side {side!r} in {block}")
            continue
        if conf not in LABELS:
            errors.append(f"unknown confidence {conf!r} in {block}")
        if cls not in CLASSES:
            errors.append(f"unknown class {cls!r} in {block}")
            continue
        if count < 1:
            errors.append(f"count {count} is not positive in {block}")
            continue
        if side == "cva6":
            totals["cva6"] += kge * count
        elif cls == "integration":
            totals["sxrv_integration"] += kge * count
        else:
            totals["sxrv_execution"] += kge * count
            if block.startswith("vrf_per_lane") or block.startswith("lane_datapath"):
                lane_count = max(lane_count, count)

    cva6_total = CVA6_BASE_KGE + totals["cva6"]
    integration = totals["sxrv_integration"]
    execution = totals["sxrv_execution"]

    # A second total, with the rows that have actually been synthesised taken from the PPA results
    # instead of the ledger (reports/15 sections 15.56-15.58). It is printed, not checked: the ledger
    # is a budget and the measurement is evidence, and a gate that silently swaps one for the other
    # would either move the ceiling or hide a regression depending on which way the wind blew. The
    # comparison is by budget row name, so a measured block counts once and only where it exists.
    ledger = {
        row["block"].strip(): (float(row["kge"]), int(row.get("count") or 1))
        for row in rows
        if row["side"].strip() == "sxrv" and (row.get("class") or "integration").strip() == "execution"
    }
    measured = {}
    results = ROOT / "ppa" / "results" / "asic_ppa.csv"
    if results.exists():
        for row in csv.DictReader(results.open()):
            if (row.get("status") or "").strip() != "ok":
                continue
            for name in (row.get("budget_row") or "").split("+"):
                name = name.strip().split("/")[-1]      # "sxrv/hblsu" -> "hblsu"
                if name in ledger:
                    measured[name] = max(measured.get(name, 0.0), float(row["kge"]))
    exec_measured = execution
    for name, kge_measured in measured.items():
        _budget, count = ledger[name]
        exec_measured += (kge_measured - _budget) * count

    print(f"{'group':22} {'kGE':>8}")
    print(f"{'cva6 delta':22} {totals['cva6']:8.1f}  (base {CVA6_BASE_KGE:.0f} -> {cva6_total:.0f})")
    print(f"{'sxrv integration':22} {integration:8.1f}  (budget {SX_BUDGET_KGE:.0f})")
    print(f"{'sxrv execution':22} {execution:8.1f}  ({lane_count} lanes, limit {EXEC_LIMIT_KGE:.0f})")
    if measured:
        covered = ", ".join(f"{n} {ledger[n][0]:.0f}->{v:.1f}" for n, v in sorted(measured.items()))
        print(f"{'  measured rows':22} {exec_measured:8.1f}  ({covered})")
    print(f"{'sxrv total':22} {integration + execution:8.1f}")
    print()

    if cva6_total > CVA6_LIMIT_KGE:
        errors.append(
            f"CVA6 total {cva6_total:.0f} kGE exceeds the {CVA6_LIMIT_KGE:.0f} kGE red line"
        )
    if abs(integration - SX_BUDGET_KGE) > SX_TOLERANCE * SX_BUDGET_KGE:
        errors.append(
            f"SX-RV integration total {integration:.0f} kGE is outside "
            f"+/-{SX_TOLERANCE:.0%} of {SX_BUDGET_KGE:.0f}"
        )
    if execution > EXEC_LIMIT_KGE:
        errors.append(
            f"SX-RV execution total {execution:.0f} kGE at {lane_count} lanes exceeds "
            f"the {EXEC_LIMIT_KGE:.0f} kGE planning ceiling"
        )

    if errors:
        for e in errors:
            print(f"FAIL {e}")
        return 1

    headroom = CVA6_LIMIT_KGE - cva6_total
    print(
        f"PASS area budget: CVA6 leaves {headroom:.0f} kGE of headroom, "
        f"SX-RV {integration:.0f} integration + {execution:.0f} execution kGE "
        f"({lane_count} lanes)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
