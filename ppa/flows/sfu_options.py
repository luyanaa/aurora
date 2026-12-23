#!/usr/bin/env python3
"""SFU integration PPA/architecture evaluation (host-generated sky130 small-point data).

This flow answers the two PPA questions that the SFU subsystem opened and that
are independent of simulation:

  1. VRF port configuration V0..V4.  The baseline lane VRF (64 physical regs x
     32 granules x 64 bits = 128 kbit per lane, 8 banks, 16 KiB) does not map
     through Yosys/ABC in a sitting, so the small-geometry point 4 regs x 8 elems
     x 64 bits (2 kbit, 4 banks, 128-bit words) is synthesised in three RTL
     wrappers: V0 (4R/2W with SFU write tied off), V1 (+1 read port), V2 (+wr2,
     the shipped configuration) and V3 (one existing read/write port shared by
     an external 2:1 mux).  The measured deltas are then labelled as lower
     bounds at the baseline depth; `vrf_area.py` / reports/15 section 15.81
     supplies the existing extrapolation fit and SRAM-ledger comparison.
     Conflict/arbitration numbers come from an exact Python model of the bank
     hash and the fixed-priority port rule in rtl/sxrv/sxrv_vrf.sv.

  2. SFU coefficient ROM options.  The generated ROM is now 3456 entries x 64
     bits (27 KiB; originally 2688 entries = 21 KiB) in
     rtl/sxrv/sxrv_sfu_coeff.sv.  Standard-cell synthesis of the full table is
     unnecessary to compare options: small random-entry slices 32/64/128/256
     entries, 32/64-bit entry width, and 1/2/4 lookup ports are synthesised in
     sky130 with the same flow, and the measured per-entry/per-port cost is
     linearly extrapolated (clearly labelled) to the real table size.  Nominal
     SRAM storage is exact arithmetic.

Usage:
    python3 ppa/flows/sfu_options.py
"""
from __future__ import annotations
import csv
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
VRF_CSV = ROOT / "ppa" / "results" / "sfu_vrf_small_sky130.csv"
ROM_CSV = ROOT / "ppa" / "results" / "sfu_rom_small_sky130.csv"
NAND2_SKY130_UM2 = 3.7536


def read_csv(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def conflict_model():
    """Exact bank-hash arbitration model for the shipped VRF (BANKS=8, EPW=2)."""
    banks, epw, words_per_reg = 8, 2, 16

    def bank(reg, elem):
        eword = elem // epw
        return (reg + reg // banks + eword) % banks

    # V2 read ports: VFU p0,p1,p2 (priorities 2,3,4), drain p3 (0), SFU p4 (1).
    def grants(reqs):
        out = []
        for i, (prio, b) in enumerate(reqs):
            if not any(p2 < prio and b2 == b for j, (p2, b2) in enumerate(reqs) if j != i):
                out.append(i)
        return out

    import random
    rng = random.Random(1)
    denied = sfu_denied = all4 = total = 0
    for _ in range(1000):
        regs = [rng.randrange(64) for _ in range(4)]
        for e in range(32):
            ar = [(2, bank(regs[0], e)), (3, bank(regs[1], e)),
                  (4, bank(regs[2], e)), (1, bank(regs[3], e))]
            g = grants(ar)
            total += 1
            if len(g) < 4:
                denied += 1
            if 3 not in g:
                sfu_denied += 1
            if len(g) == 4:
                all4 += 1

    # VFU-only (V0) conflict rate at the same illegal random-register population.
    rng = random.Random(0)
    vfu_den = vfu_total = vfu_all = 0
    for _ in range(1000):
        regs = [rng.randrange(64) for _ in range(3)]
        for e in range(32):
            ar = [(2, bank(regs[0], e)), (3, bank(regs[1], e)), (4, bank(regs[2], e))]
            g = grants(ar)
            vfu_total += 1
            if len(g) < 3:
                vfu_den += 1
            if len(g) == 3:
                vfu_all += 1

    # Writes: fill (wr1) covers 4 consecutive banks; wr2 SFU has priority over
    # VFU wr0, but fill wins over both.  Enumerate all bank placements.
    both = w0_ok = w2_ok = n = 0
    for w0 in range(8):
        for w2 in range(8):
            for fs in range(8):
                fill = {(fs + i) % 8 for i in range(4)}
                ok2 = w2 not in fill
                ok0 = (w0 not in fill) and (w0 != w2)
                n += 1
                both += int(ok2 and ok0)
                w0_ok += int(ok0)
                w2_ok += int(ok2)
    return {
        "vfu_any_denied_pct": 100.0 * vfu_den / vfu_total,
        "vfu_all_granted_pct": 100.0 * vfu_all / vfu_total,
        "v2_any_denied_pct": 100.0 * denied / total,
        "v2_sfu_denied_pct": 100.0 * sfu_denied / total,
        "v2_all_four_granted_pct": 100.0 * all4 / total,
        "write_fill_active_both_pct": 100.0 * both / n,
        "write_fill_active_wr2_pct": 100.0 * w2_ok / n,
        "write_fill_active_wr0_pct": 100.0 * w0_ok / n,
        "write_fill_idle_both_pct": 87.5,
    }


def fit_line(xs, ys):
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    den = sum((x - mx) ** 2 for x in xs)
    a = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / den
    b = my - a * mx
    return a, b


def main() -> int:
    vrf = read_csv(VRF_CSV)
    rom = read_csv(ROM_CSV)
    print("== VRF port configuration, measured small point 4x8x64 (2048 bit, 4 banks) ==")
    for r in vrf:
        print(f"  {r['variant']} {r['configuration']:<44} "
              f"{int(r['rd_ports'])}R/{int(r['wr_ports'])}W  {float(r['kge']):6.1f} kGE")
    by = {r['variant']: r for r in vrf}
    v0 = float(by['V0']['ge'])
    v1 = float(by['V1']['ge'])
    v2 = float(by['V2']['ge'])
    v3 = float(by['V3']['ge'])
    print(f"  V1-V0 (SFU read port):  +{v1-v0:6.1f} GE  ({(v1-v0)/v0*100:+.1f}% of V0)")
    print(f"  V2-V1 (SFU write port): +{v2-v1:6.1f} GE  ({(v2-v1)/v0*100:+.1f}% of V0)")
    print(f"  V3-V0 (port reuse):     {v3-v0:+7.1f} GE  (mapping noise; no extra port)")
    print("  Baseline per-lane (128 kbit, 8 banks, 16 KiB): existing fit "
          "20.295*kbit - 0.381*banks + 4.881*ports - 15.699")
    kbit = 128.0
    for label, ports in (("V0 4R", 4), ("V1 5R", 5)):
        kge = 20.295 * kbit - 0.381 * 8 + 4.881 * ports - 15.699
        print(f"    {label}: {kge:7.1f} kGE/lane (flop lower-bound extrapolation, 4 lanes {4*kge:.0f} kGE)")
    print("  V2 adds the measured small-point write-port delta as a lower bound; "
          "depth scaling (4 -> 128 words/bank) makes the real flop port mux much larger.")
    print("  V4 SRAM banking + operand FIFO:")
    print("    8 banks x 2 KiB 1R1W macro / lane (128 words x 128 bits); 16 KiB/lane,")
    print("    64 KiB across 4 lanes; standard-cell mux is outside the macro.")
    print("    Ledger macro row 196 kGE/lane (4R basis); +1R SFU decoder ~26 kGE/lane")
    print("    + 4-entry x 64-bit granule FIFO = 256 flops/lane ~1.4 kGE/lane")
    print("    + measured SFU write-mux delta as lower bound ~4.7 kGE/lane => ~228 kGE/lane.")
    c = conflict_model()
    print("  Conflict / arbitration model (shipped hash, 1000 random reg triples x 32 elems):")
    print(f"    VFU-only (V0): any denied {c['vfu_any_denied_pct']:.1f}% cycles, all3 {c['vfu_all_granted_pct']:.1f}%")
    print(f"    V2 with SFU read: any denied {c['v2_any_denied_pct']:.1f}%, all4 {c['v2_all_four_granted_pct']:.1f}%, "
          f"SFU denied {c['v2_sfu_denied_pct']:.1f}% (drain idle)")
    print(f"    Writes, fill active: wr2(SFU) ready {c['write_fill_active_wr2_pct']:.1f}%, "
          f"wr0(VFU) ready {c['write_fill_active_wr0_pct']:.1f}%, both accepted {c['write_fill_active_both_pct']:.1f}%")
    print(f"    Writes, fill idle: both accepted {c['write_fill_idle_both_pct']:.1f}% "
          "(same-bank wr2 wins, wr0 retries)")
    print("    Same-cycle dual producer: accepted in different banks; fill > SFU(wr2) > VFU(wr0) priority.")
    print("")
    print("== SFU coefficient ROM measured slices (sky130, random-entry constants) ==")
    for r in rom:
        print(f"  N={int(r['entries']):3d} W={int(r['entry_bits']):2d}b P={int(r['lookup_ports'])} "
              f"{float(r['area_um2']):9.2f} um2 = {float(r['ge']):7.1f} GE ({float(r['kge']):5.3f} kGE)")
    # Fit single-port N sweep at W=64 and W=32.
    w64 = sorted((int(r['entries']), float(r['ge'])) for r in rom
                 if int(r['entry_bits']) == 64 and int(r['lookup_ports']) == 1)
    w32 = sorted((int(r['entries']), float(r['ge'])) for r in rom
                 if int(r['entry_bits']) == 32 and int(r['lookup_ports']) == 1)
    a64, b64 = fit_line([x for x, _ in w64], [y for _, y in w64])
    a32, b32 = fit_line([x for x, _ in w32], [y for _, y in w32])
    p128 = [float(r['ge']) for r in rom if int(r['entries']) == 128 and int(r['entry_bits']) == 64]
    print(f"  linear fits: W64 = {a64:.2f}*N + {b64:.1f} GE;  W32 = {a32:.2f}*N + {b32:.1f} GE")
    if len(p128) >= 3:
        port_inc = (p128[2] - p128[0]) / 3.0
        print(f"  extra lookup port at N=128 W64: ~{port_inc:.1f} GE/port (linear in ports: "
              f"P1 {p128[0]:.0f}, P2 {p128[1]:.0f}, P4 {p128[2]:.0f})")
    else:
        port_inc = 0.0
    print("  Nominal storage (arithmetic):")
    for label, entries, width in (("original 2688", 2688, 64), ("current 3456", 3456, 64),
                                  ("current narrowed 32b", 3456, 32)):
        kib = entries * width / 8 / 1024.0
        print(f"    {label:<21}: {entries} x {width:2d} b = {kib:5.1f} KiB/copy; "
              f"16 copies = {16*kib:6.1f} KiB")
    print("  Options at 3456 entries (extrapolated from measured slices; actual arithmetic "
          "full-table std-cell area is smaller/data-dependent):")
    est64 = lambda n_ports: (a64 * 3456 + b64) * n_ports
    est32 = lambda n_ports: (a32 * 3456 + b32) * n_ports
    for label, fn, copies in (
        ("shared combinational, 16 lookups/cycle", est64(16), 1),
        ("shared combinational, 1 lookup/cycle", est64(1), 1),
        ("narrowed 32b combinational, 16 lookups", est32(16), 1),
        ("replicated 16 single-port copies", est64(1) * 16, 16),
        ("replicated 8 two-port lane copies", est64(2) * 8, 8),
    ):
        kib = 3456 * (32 if "32b" in label else 64) / 8 / 1024.0 * copies
        print(f"    {label:<42}: {fn/1000:7.1f} kGE logic, {kib:6.1f} KiB nominal")
    print("    single-lookup shared SRAM 1R1W: 27 KiB; 1 lookup/cycle (16x serialization for 8 lanes x2)")
    print("    shared 16-lookup SRAM is not a standard 1R1W macro: needs 16 copies = 432 KiB upper bound")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
