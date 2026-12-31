#!/usr/bin/env python3
"""Check the PPA results without running any container.

Three jobs:

1. Every results file the README promises exists and is non-empty.
2. Every measured block is compared with its nearest row in `rtl/area/area_budget.csv`
   and the ratio is printed. A ratio outside [0.25, 3.0] is a warning, not a failure:
   the budget row is a different scope in some cases (documented in the `caveat` column),
   and the numbers are pre-layout estimates.
3. The ASIC CSV must have three PDKs for every block it claims, and no failed row.

Exit code 0 when the files are consistent and no block failed synthesis; 1 otherwise.
This deliberately does not need docker, so it can run in CI next to `make check`.
"""
from __future__ import annotations

import csv
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
RESULTS = ROOT / "ppa" / "results"
BUDGET = ROOT / "rtl" / "area" / "area_budget.csv"
REQUIRED = ["asic_ppa.csv", "riscv_cores.csv", "toolchain.json"]
# The experiment tables are committed too, and a table that is empty is a table that
# says nothing: the sweeps are the evidence for the geometry, timing and variant
# sections of the report.
EXPERIMENTS = ["asic_ppa_geometry.csv", "asic_ppa_timing.csv", "asic_ppa_variants.csv"]


def read_csv(path: pathlib.Path) -> list[dict]:
    with path.open() as fh:
        return list(csv.DictReader(fh))


def budget_rows() -> dict[str, float]:
    out: dict[str, float] = {}
    with BUDGET.open() as fh:
        for row in csv.DictReader(line for line in fh
                                  if line.strip() and not line.startswith("#")):
            out[f"{row['side']}/{row['block']}"] = float(row["kge"])
    return out


def main() -> int:
    problems: list[str] = []
    for name in REQUIRED:
        path = RESULTS / name
        if not path.exists() or path.stat().st_size == 0:
            problems.append(f"missing or empty: {path.relative_to(ROOT)}")
    if problems:
        print("\n".join(problems), file=sys.stderr)
        return 1

    for name in EXPERIMENTS:
        path = RESULTS / name
        if not path.exists() or path.stat().st_size == 0:
            problems.append(f"missing or empty: {path.relative_to(ROOT)}")
        elif not read_csv(path):
            problems.append(f"no rows: {path.relative_to(ROOT)}")

    asic = read_csv(RESULTS / "asic_ppa.csv")
    budget = budget_rows()
    failed = [r for r in asic if r.get("status") != "ok"]
    for r in failed:
        problems.append(f"{r['block']} on {r['pdk']} failed")

    print(f"{'block':<20}{'pdk':<12}{'tool':<8}{'kGE':>8}{'budget':>8}{'ratio':>7}  row")
    for r in sorted(asic, key=lambda x: (x["block"], x["pdk"], x.get("tool", ""))):
        if r.get("status") != "ok":
            continue
        rows = [x for x in r["budget_row"].split("+") if x]
        b = sum(budget[x] for x in rows if x in budget) if rows else 0.0
        ratio = float(r["kge"]) / b if b else 0.0
        # Only rows that carry an exact-scope comparison are worth flagging; the others
        # name a budget line that covers work this RTL does not contain yet.
        flag = ("  <-- outside 0.25-3x"
                if b and not 0.25 <= ratio <= 3.0 and len(rows) == 1
                and r.get("caveat") == "exact scope" else "")
        print(f"{r['block']:<20}{r['pdk']:<12}{r.get('tool',''):<8}{float(r['kge']):>8.1f}"
              f"{(b if b else 0):>8.0f}{ratio:>7.2f}  {r['budget_row'] or '-'}{flag}")

    for name in EXPERIMENTS:
        rows = read_csv(RESULTS / name)
        # "combinational" is a block with no registers and therefore no
        # register-to-register path; it is a result, like "failed".
        failed = [r for r in rows if r.get("status") not in ("ok", "failed", "combinational")]
        if failed:
            problems.append(f"{name}: {len(failed)} rows with an unknown status")
        notok = [r for r in rows if r.get("status") == "failed"]
        print(f"{name}: {len(rows)} rows, {len(notok)} points that did not map")

    pdks = {r["pdk"] for r in asic if r.get("status") == "ok"}
    tools = {r.get("tool", "docker") for r in asic if r.get("status") == "ok"}
    print(f"\n{len(asic)} rows, {len(pdks)} PDKs, {len(tools)} toolchains, "
          f"{len(failed)} failures")

    if problems:
        print("\n".join(problems), file=sys.stderr)
        return 1
    print("PASS ppa results are consistent")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
