#!/usr/bin/env python3
"""Area of the vector register file as a function of its geometry, in the host yosys flow.

The block flow (`asic_ppa.py`) deliberately does not measure `sxrv_vrf`: at the baseline geometry one
lane is 16 KiB of registers behind four read ports and a bank hash, and ABC does not finish it in a
sitting. That leaves the largest single structure in the core with a *formula* in the area ledger and
no measurement, which is the wrong way round for the one decision the ledger is used for - flops
versus an SRAM macro.

So this flow measures the same RTL at geometries small enough to map, sweeps the three things that
can vary independently (bits, banks, read ports), fits

    kGE = a * bits + b * banks + c * ports + d

by least squares and prints the fit against the baseline. The fit is an extrapolation and is labelled
as one: a flop-based register file at 131 kbit per lane is 65x the largest point measured here, and
ABC's mapping is not linear in the presence of the output muxes. What the fit is good for is the
*ratio* - how much of the file is storage and how much is ports - because that is what an SRAM macro
replaces and what it does not.

Usage:
    python3 ppa/flows/vrf_area.py                  # the sweep, sky130, host yosys
    python3 ppa/flows/vrf_area.py --pdk gf180      # another library
    python3 ppa/flows/vrf_area.py --from-logs      # re-parse without re-synthesising
"""
from __future__ import annotations

import argparse
import csv
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from asic_ppa import (  # noqa: E402  (same package, same helpers - one implementation)
    BUILD, LOGS, PDKS, RESULTS, ROOT, nand2_area, parse_stat, resolve_toolchain, run_in_container,
    yosys_script,
)

# Every point respects the module's elaboration checks: ELEMS/EPW divisible by BANKS, FILL_GRANS a
# multiple of EPW that divides ELEMS. EPW is 2 at 128-bit words and 64-bit elements.
# The sweep separates the three things the area can turn on: how many bits, how many read ports and how
# many banks. Storage is small enough that `synth` finishes - the largest point is 16 kbit, and beyond
# that yosys does not complete on two cores, which is exactly why the block flow has never measured this
# module. The cost of the storage itself is a library property and does not need fitting: one sky130
# `dfxtp_1` is 20.0192 um2 against a NAND2's 3.7536, i.e. 5.33 GE per stored bit, so a measured array
# splits into "the flops" and "everything that makes them a register file".
POINTS = [
    # name                 REGS  ELEMS  BANKS  RD  FILL
    ("r4e8b2p4",            4,    8,     2,     4,  2),
    ("r4e8b4p1",            4,    8,     4,     1,  2),
    ("r4e8b4p2",            4,    8,     4,     2,  2),
    ("r4e8b4p4",            4,    8,     4,     4,  2),
    ("r8e8b4p4",            8,    8,     4,     4,  2),
    ("r4e16b4p4",           4,   16,     4,     4,  2),
    ("r8e16b8p4",           8,   16,     8,     4,  2),
    ("r16e16b8p4",         16,   16,     8,     4,  2),
]

# The baseline and the rename experiment, per lane (the module is one lane's slice).
BASELINE = {"regs": 64, "elems": 32, "banks": 8, "ports": 4}
WIDE     = {"regs": 192, "elems": 32, "banks": 8, "ports": 4}


def solve(xs: list[list[float]], ys: list[float]) -> list[float]:
    """Least squares for a small over-determined system, via the normal equations."""
    n = len(xs[0])
    ata = [[sum(r[i] * r[j] for r in xs) for j in range(n)] for i in range(n)]
    atb = [sum(r[i] * y for r, y in zip(xs, ys)) for i in range(n)]
    # Gauss-Jordan on the augmented matrix.
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(ata[r][col]))
        ata[col], ata[piv] = ata[piv], ata[col]
        atb[col], atb[piv] = atb[piv], atb[col]
        if ata[col][col] == 0.0:
            raise SystemExit("singular fit: the sweep does not separate the variables")
        for r in range(n):
            if r == col:
                continue
            f = ata[r][col] / ata[col][col]
            for c in range(col, n):
                ata[r][c] -= f * ata[col][c]
            atb[r] -= f * atb[col]
    return [atb[i] / ata[i][i] for i in range(n)]


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--pdk", default="sky130", choices=sorted(PDKS))
    ap.add_argument("--toolchain", default="auto", choices=["auto", "host", "docker"])
    ap.add_argument("--from-logs", action="store_true")
    args = ap.parse_args(argv)

    toolchain = resolve_toolchain(args.toolchain)
    if toolchain == "host" and not (ROOT / "build" / "pdk" / "sky130.lib").exists():
        raise SystemExit("host toolchain needs the PDK Liberty files: run ppa/tools/fetch_pdks.sh")
    pdk = dict(PDKS[args.pdk])
    delay = pdk["delay_ps"]
    n2 = nand2_area(pdk, measure=not args.from_logs, toolchain=toolchain)
    BUILD.mkdir(parents=True, exist_ok=True)
    LOGS.mkdir(parents=True, exist_ok=True)
    RESULTS.mkdir(parents=True, exist_ok=True)
    print(f"{args.pdk}: NAND2 = {n2:.4f} um2, ABC target {delay} ps", flush=True)

    rows = []
    for name, regs, elems, banks, ports, fill in POINTS:
        bits = regs * elems * 64
        log = LOGS / f"vrf_{name}_{args.pdk}.{toolchain}.log"
        if args.from_logs:
            if not log.exists():
                print(f"  {name}: no log; skipped", flush=True)
                continue
            out = log.read_text()
        else:
            params = [f"REGS={regs}", f"ELEMS={elems}", f"BANKS={banks}",
                      f"RD_PORTS={ports}", f"FILL_GRANS={fill}",
                      f"DRAIN_PORT={0 if ports == 1 else 3}"]
            script = BUILD / f"vrf_{name}_{args.pdk}.ys"
            script.write_text(yosys_script("sxrv_vrf", ["rtl/sxrv/sxrv_vrf.sv", "rtl/sxrv/sxrv_sram.sv"], pdk, delay,
                                           toolchain, params))
            out = run_in_container(f"yosys -s {script.relative_to(ROOT)} 2>&1 | "
                                   f"tee {log.relative_to(ROOT)}", check=False,
                                   toolchain=toolchain)
        st = parse_stat(out)
        if st["area_um2"] == 0.0:
            print(f"  {name} ({bits} bit): FAILED, see {log.relative_to(ROOT)}", flush=True)
            rows.append({"point": name, "pdk": args.pdk, "regs": regs, "elems": elems,
                         "banks": banks, "ports": ports, "bits": bits, "dff_cells": 0,
                         "ge": 0, "kge": 0.0, "kge_per_kbit": 0.0, "status": "failed"})
            continue
        ge = st["area_um2"] / n2
        kge = ge / 1000.0
        print(f"  {name}: {regs}x{elems}x64 = {bits} bit, {banks} banks, {ports} ports: "
              f"{st['cells']} cells, {st['dff_cells']} FF, {kge:.1f} kGE "
              f"({kge / (bits / 1024.0):.1f} kGE/kbit)", flush=True)
        rows.append({"point": name, "pdk": args.pdk, "regs": regs, "elems": elems,
                     "banks": banks, "ports": ports, "bits": bits,
                     "dff_cells": st["dff_cells"], "ge": round(ge), "kge": round(kge, 1),
                     "kge_per_kbit": round(kge / (bits / 1024.0), 3), "status": "ok"})

    ok = [r for r in rows if r["status"] == "ok"]
    out_csv = RESULTS / f"vrf_area_{args.pdk}.csv"
    if rows:
        with out_csv.open("w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print(f"wrote {out_csv.relative_to(ROOT)}")
    if len(ok) < 4:
        print("not enough points to fit")
        return 1

    # Fit: kGE = a*bits + b*banks + c*ports + d. Bits in kbit so the coefficients are readable.
    xs = [[r["bits"] / 1024.0, float(r["banks"]), float(r["ports"]), 1.0] for r in ok]
    ys = [r["kge"] for r in ok]
    a, b, c, d = solve(xs, ys)
    print("")
    print(f"fit: kGE = {a:.3f} * kbit + {b:.3f} * banks + {c:.3f} * ports {d:+.3f}")
    worst = 0.0
    for r, x in zip(ok, xs):
        pred = sum(coef * xi for coef, xi in zip([a, b, c, d], x))
        err = (pred - r["kge"]) / r["kge"] * 100.0
        worst = max(worst, abs(err))
        print(f"  {r['point']:<12} measured {r['kge']:6.1f} kGE, fit {pred:6.1f} ({err:+.1f}%)")
    print(f"  worst fit error {worst:.1f}%")
    print("")
    for label, g in (("baseline 64 regs/lane", BASELINE), ("192 regs/lane", WIDE)):
        kbit = g["regs"] * g["elems"] * 64 / 1024.0
        pred = a * kbit + b * g["banks"] + c * g["ports"] + d
        print(f"  {label}: {g['regs']}x{g['elems']}x64 = {kbit:.0f} kbit, "
              f"{g['banks']} banks, {g['ports']} ports -> {pred:.0f} kGE "
              f"({pred / kbit:.1f} kGE/kbit) [extrapolated from {max(r['bits'] for r in ok) / 1024.0:.0f} kbit]")
    print("")
    print("Extrapolation, not a measurement: the largest point here is "
          f"{max(r['bits'] for r in ok) / 1024.0:.0f} kbit and the baseline is "
          f"{BASELINE['regs'] * BASELINE['elems'] * 64 / 1024.0:.0f} kbit per lane.")
    return 0 if len(ok) == len(POINTS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
