#!/usr/bin/env python3
"""DRAM-physics pattern validation driver (T34-T36).

Runs tb_sxrv_mem_dram against the open-row, closed-row and dense-refresh DDR4
configs and validates the end-to-end physics:

  in-bench (per run):   hit/miss latency ratios, tRC-limited same-bank streams,
                        bank-parallel activation, write/read turnaround — the
                        bench prints PASS/FAIL per check plus a MEAS line
  cross-run (here):     refresh visibility — the dense-refresh config must slow
                        the same hit stream measurably against standard density

Usage: python3 scripts/mem_dram_patterns.py --bin build/obj_memdram/sim_memdram
"""
import argparse
import re
import subprocess
import sys
import tempfile
import os

RUNS = [
    ("open",   "verif/mem/configs/ddr4_test_openrow.yaml",         []),
    ("closed", "verif/mem/configs/ddr4_test_closedrow.yaml",       ["+rowmode_closed"]),
    ("refi",   "verif/mem/configs/ddr4_test_openrow_refi2048.yaml", []),
]

CHECKS_RE = re.compile(r"checks=(\d+) errors=(\d+)")
MEAS_RE = re.compile(r"MEAS hit_lat=(\d+) miss_lat=(\d+) hit_tput=(\d+) miss_tput=(\d+) "
                     r"par_tput=(\d+) alt_lat=(\d+) long_hit=(\d+)")


def run(binary, name, cfg, extra):
    args = [binary, "+mem_mode=ramu", f"+mem_dram_cfg={cfg}"] + extra
    fd, logpath = tempfile.mkstemp(prefix=f"memdram-{name}-", suffix=".log")
    os.close(fd)
    with open(logpath, "w") as lf:
        proc = subprocess.run(args, stdout=lf, stderr=subprocess.STDOUT,
                              timeout=1200, cwd=os.getcwd())
    text = open(logpath).read()
    cm = CHECKS_RE.search(text)
    mm = MEAS_RE.search(text)
    meas = {}
    if mm:
        meas = {k: int(v) for k, v in zip(
            ("hit_lat", "miss_lat", "hit_tput", "miss_tput", "par_tput", "alt_lat", "long_hit"),
            mm.groups())}
    return {
        "name": name, "log": logpath, "rc": proc.returncode,
        "checks": int(cm.group(1)) if cm else 0,
        "errors": int(cm.group(2)) if cm else -1,
        "meas": meas, "text": text,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    args = ap.parse_args()

    results = {}
    total_errors = 0
    for name, cfg, extra in RUNS:
        r = run(args.bin, name, cfg, extra)
        results[name] = r
        print(f"[{name}] checks={r['checks']} errors={r['errors']} log={r['log']}")
        for line in r["text"].splitlines():
            if line.startswith(("PASS", "FAIL", "  P", "MEAS")):
                print("   ", line)
        total_errors += max(r["errors"], 0)

    # cross-run: refresh visibility. Dense refresh at nREFI 2048 occupies 576/2048 = 28%
    # of DRAM time; the hit stream under it must be at least 20% slower per access than
    # under standard density (looser than 28%: refresh can overlap some queueing).
    o, d = results["open"]["meas"], results["refi"]["meas"]
    if o and d:
        print(f"refresh cross-run: short hit {o['hit_tput']} -> {d['hit_tput']}, "
              f"long hit {o['long_hit']} -> {d['long_hit']} cyc/access")
        if d["long_hit"] * 100 >= o["long_hit"] * 120:
            print("PASS refresh density visible end-to-end")
        else:
            print("FAIL refresh density invisible or too weak")
            total_errors += 1
        # sanity: same bench, same overhead — the miss stream should barely move (it is
        # tRC-bound, refresh hides inside), while the hit stream is bus-bound and must move
        print(f"  (control: miss stream {o['miss_tput']} -> {d['miss_tput']})")
    else:
        print("FAIL missing MEAS lines")
        total_errors += 1

    print(f"dram-patterns: total errors {total_errors}")
    sys.exit(1 if total_errors else 0)


if __name__ == "__main__":
    main()
