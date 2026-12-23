#!/usr/bin/env python3
"""T32/T33 memory-sensitivity sweep driver (verif/mem/DESIGN.md).

Runs the core32 bench against the layered memory model at a matrix of plusarg operating
points - latency x bandwidth x outstanding - in parallel, parses the T30/T31/T32 performance
lines and the pass/fail summary out of each log, and emits a markdown report.

Usage:
  python3 scripts/mem_sweep.py --bin build/obj_core32mem/sim_core32mem \
      --out reports/generated/mem_sweep.md [--jobs 16] [--quick]

The operating points are run-time plusargs of verif/mem/sxrv_soc_mem.sv; one build covers
the whole matrix. Every run must report errors=0 for a cell to be valid - a sweep point
that corrupts data says something about the memory model, not the core, and is flagged.
"""

import argparse
import concurrent.futures
import json
import os
import re
import subprocess
import sys
import tempfile

# generic key=value tail parser: the T30 random-BP line carries an extra stall=<n>
# field the clean line does not, so a rigid positional regex silently drops it.
PERF_RE = re.compile(r"^(?:\s+)(T3[012]) (\S+)[^:\n]*: (.*)$", re.M)
KV_RE = re.compile(r"(wall|steady|block_cycles|dma_busy|mxu_busy|overlap|overlap_pct|"
                   r"feed_stall|stall|dma_bytes|fedp)[ =](\d+)(?: cycles| cycles/block|%| bytes)?", re.I)
CHECKS_RE = re.compile(r"checks=(\d+) errors=(\d+)")
CFG_RE = re.compile(r"sxrv_soc_mem\(layered\): lat=(\d+) osd=(\d+) bslots=(\d+) bw=(\d+)B/cyc turn=(\d+)")


def run_point(binary, lat, osd, bw, turn):
    args = [
        binary,
        f"+mem_lat={lat}", f"+mem_osd={osd}", f"+mem_bw={bw}", f"+mem_turn={turn}",
        "+mem_report",
    ]
    env = dict(os.environ)
    fd, logpath = tempfile.mkstemp(prefix=f"memsweep-l{lat}-o{osd}-b{bw}-t{turn}-", suffix=".log")
    os.close(fd)
    try:
        with open(logpath, "w") as log:
            proc = subprocess.run(args, stdout=log, stderr=subprocess.STDOUT, timeout=3600, env=env)
        text = open(logpath).read()
    except subprocess.TimeoutExpired:
        return {"lat": lat, "osd": osd, "bw": bw, "turn": turn, "timeout": True, "log": logpath}

    point = {"lat": lat, "osd": osd, "bw": bw, "turn": turn, "rc": proc.returncode,
             "log": logpath, "tests": {}, "timeout": False}
    m = CHECKS_RE.search(text)
    if m:
        point["checks"], point["errors"] = int(m.group(1)), int(m.group(2))
    else:
        point["checks"], point["errors"] = 0, -1  # never reached the summary: count as failure
    for pm in PERF_RE.finditer(text):
        # T30 has two subtests ("clean", "random-BP"); distinguish by name prefix
        key = pm.group(1)
        if key == "T30":
            key = "T30cle" if pm.group(2).lower().startswith("clean") else "T30ran"
        fields = {}
        for kv in KV_RE.finditer(pm.group(3)):
            fields[kv.group(1).lower()] = int(kv.group(2))
        fields["overlap_pct"] = fields.get("overlap_pct", fields.get("overlap", 0))
        if "overlap" in pm.group(3) and "%" in pm.group(3):
            mpct = re.search(r"overlap=\d+ \((\d+)%\)", pm.group(3))
            if mpct:
                fields["overlap_pct"] = int(mpct.group(1))
        fields.setdefault("feed_stall", 0)
        fields.setdefault("dma_bytes", 0)
        point["tests"][key] = fields
    rm = re.search(r"pipe: busy=(\d+) latwait=(\d+) turn=(\d+) committed_bytes=(\d+)", text)
    if rm:
        point["pipe"] = {"busy": int(rm.group(1)), "latwait": int(rm.group(2)),
                         "turn": int(rm.group(3)), "committed_bytes": int(rm.group(4))}
    return point


def matrix(quick):
    lats = [4, 40] if quick else [4, 40, 80]
    osds = [4, 16]
    bws = [64, 32] if quick else [64, 32, 16]
    return [(lat, osd, bw, 0) for lat in lats for osd in osds for bw in bws]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--jobs", type=int, default=16)
    ap.add_argument("--quick", action="store_true", help="reduced matrix for smoke testing")
    ap.add_argument("--json", default=None, help="also dump raw results json here")
    args = ap.parse_args()

    binary = os.path.abspath(args.bin)
    if not os.path.isfile(binary):
        sys.exit(f"missing binary: {binary} (build with make -f verif/mem/Makefile.mem sim-core32-mem)")

    points = matrix(args.quick)
    print(f"mem_sweep: {len(points)} operating points x {args.jobs} jobs")
    results = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as ex:
        futs = {ex.submit(run_point, binary, *pt): pt for pt in points}
        for fut in concurrent.futures.as_completed(futs):
            r = fut.result()
            results.append(r)
            tag = "TIMEOUT" if r.get("timeout") else f"errors={r.get('errors')}"
            t31 = r.get("tests", {}).get("T31", {})
            print(f"  lat={r['lat']:>3} osd={r['osd']:>2} bw={r['bw']:>2}: {tag} "
                  f"T31 steady={t31.get('steady', '-')}")

    results.sort(key=lambda r: (r["lat"], r["osd"], r["bw"]))
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)

    base = next((r for r in results if (r["lat"], r["osd"], r["bw"]) == (4, 4, 64)), None)
    lines = []
    lines.append("# T32/T33 memory-sensitivity sweep (layered memory model)\n")
    lines.append("Binary: `%s`  \n" % os.path.relpath(binary))
    lines.append("Model: `verif/mem/sxrv_soc_mem.sv` - shared strictly-in-order completion pipe, "
                 "run-time +mem_lat/+mem_osd/+mem_bw/+mem_turn.\n")
    lines.append("Every cell is one full core32 run (T28-T32); a cell is only valid when "
                 "`errors=0`. Steady is cycles per 256-byte block in the packed double-buffer "
                 "loop; lower is better. The byte-exactness checks are the correctness oracle; "
                 "the cycle numbers are the sensitivity measurement.\n")

    bad = [r for r in results if r.get("timeout") or r.get("errors") != 0]
    if bad:
        lines.append("**WARNING: %d cell(s) did not pass cleanly - inspect before trusting "
                     "any number in this table.**\n" % len(bad))

    for test in ("T31", "T32", "T30cle", "T30ran"):
        lines.append("\n## %s packed/clean double-buffer\n" % test)
        lines.append("| lat | osd | bw B/cyc | steady cyc/blk | wall | dma_busy | overlap%% | feed_stall | errors |")
        lines.append("|-----|-----|----------|----------------|------|----------|----------|------------|--------|")
        for r in results:
            t = r.get("tests", {}).get(test)
            if t is None:
                continue
            err = r.get("errors", "?")
            lines.append("| %d | %d | %d | %d | %d | %d | %d%% | %d | %s |" % (
                r["lat"], r["osd"], r["bw"], t["steady"], t["wall"], t["dma_busy"],
                t["overlap_pct"], t["feed_stall"], err))
    lines.append("")
    if base and "T31" in base.get("tests", {}):
        b = base["tests"]["T31"]
        lines.append("Reference cell (lat=4, osd=4, bw=64): T31 steady=%d cycles/block, "
                     "wall=%d. The legacy per-port-independent memory model is not directly "
                     "comparable - it had no shared bandwidth resource at all; this cell is the "
                     "closest operating point.\n" % (b["steady"], b["wall"]))
    out = "\n".join(lines) + "\n"
    open(args.out, "w").write(out)
    print(f"mem_sweep: wrote {args.out}")
    if args.json:
        json.dump(results, open(args.json, "w"), indent=1)
    if bad:
        sys.exit(1)


if __name__ == "__main__":
    main()
