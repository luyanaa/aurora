#!/usr/bin/env python3
"""SPM-mode (banked on-chip scratchpad) sweep for the layered memory platform.

Runs the full core32 bench against `sim_core32mem` over a matrix of banked-SPM
operating points (banks x width x latency), in parallel, markdown + JSON out:

  python3 scripts/mem_spm_sweep.py --bin build/obj_core32mem/sim_core32mem \
      --out reports/generated/mem_spm_sweep.md --json reports/generated/mem_spm_sweep.json

A cell is named b<nb>w<width>l<lat>; the default matrix is the parallelism
sweep at fixed fast timing. Byte-exactness is required for a number to mean
anything. See reports/17-layered-memory.md section 17.8.
"""
import argparse
import json
import os
import re
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor

PERF_RE = re.compile(r"^(?:\s+)(T3[012]) (\S+)[^:\n]*: (.*)$", re.M)
KV_RE = re.compile(r"(wall|steady|block_cycles|dma_busy|mxu_busy|overlap|"
                   r"feed_stall|stall|dma_bytes|fedp)[ =](\d+)(?: cycles| cycles/block| bytes)?", re.I)
CHECKS_RE = re.compile(r"checks=(\d+) errors=(\d+)")
SPM_RE = re.compile(r"spm: rd=(\d+) wr=(\d+) events=(\d+) send-stalls=(\d+)")

# name -> (banks, width, latency); width in bits, occupancy = 512/width cycles per window
DEFAULT_CELLS = {
    "b4w512l2":  (4, 512, 2),   # reference: wide banks, fast
    "b1w512l2":  (1, 512, 2),   # single bank, wide: bank-count floor
    "b2w512l2":  (2, 512, 2),
    "b8w512l2":  (8, 512, 2),
    "b4w128l2":  (4, 128, 2),   # narrow banks: occ 4, same aggregate width
    "b4w64l2":   (4, 64, 2),    # occ 8: heavy same-bank serialisation
    "b8w128l2":  (8, 128, 2),   # narrow but many banks
    "b4w512l8":  (4, 512, 8),   # slower array, wide banks
    "b4w512l16": (4, 512, 16),  # slow array: latency exposure
}


def run_cell(binary, name, nb, width, lat):
    args = [binary, "+mem_mode=spm", "+mem_report",
            f"+mem_spm_nb={nb}", f"+mem_spm_w={width}", f"+mem_spm_lat={lat}"]
    fd, logpath = tempfile.mkstemp(prefix=f"memspm-{name}-", suffix=".log")
    os.close(fd)
    with open(logpath, "w") as lf:
        proc = subprocess.run(args, stdout=lf, stderr=subprocess.STDOUT,
                              timeout=1800, cwd=os.getcwd())
    text = open(logpath).read()
    cm = CHECKS_RE.search(text)
    sm = SPM_RE.search(text)
    point = {
        "cell": name, "banks": nb, "width": width, "lat": lat,
        "log": logpath, "rc": proc.returncode,
        "checks": int(cm.group(1)) if cm else 0,
        "errors": int(cm.group(2)) if cm else -1,
        "tests": {},
    }
    if sm:
        point["spm"] = {"rd": int(sm.group(1)), "wr": int(sm.group(2)),
                        "events": int(sm.group(3)), "send_stalls": int(sm.group(4))}
    for pm in PERF_RE.finditer(text):
        key = pm.group(1)
        if key == "T30":
            key = "T30cle" if "clean" in pm.group(2) else "T30ran"
        vals = {}
        for km in KV_RE.finditer(pm.group(3)):
            vals[km.group(1)] = int(km.group(2))
        if "overlap" in vals and vals.get("dma_busy"):
            vals["overlap_pct"] = round(100.0 * vals["overlap"] / vals["dma_busy"])
        point["tests"][key] = vals
    return point


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--out", default="reports/generated/mem_spm_sweep.md")
    ap.add_argument("--json", default="reports/generated/mem_spm_sweep.json")
    ap.add_argument("--jobs", type=int, default=9)
    ap.add_argument("--cells", default=None,
                    help="comma list of name=nb:width:lat triples; default is the built-in matrix")
    args = ap.parse_args()

    cells = dict(DEFAULT_CELLS)
    if args.cells:
        cells = {}
        for item in args.cells.split(","):
            name, spec = item.split("=", 1)
            nb, width, lat = (int(x) for x in spec.replace(":", ",").split(","))
            cells[name] = (nb, width, lat)

    print(f"mem_spm_sweep: {len(cells)} operating points x {args.jobs} jobs")
    with ThreadPoolExecutor(max_workers=args.jobs) as ex:
        results = list(ex.map(lambda c: run_cell(args.bin, c[0], *c[1]), sorted(cells.items())))

    results.sort(key=lambda r: r["cell"])
    lines = []
    lines.append(f"# SPM-mode banked scratchpad sweep, layered memory\n")
    lines.append(f"\nBinary: `{args.bin}`  \n")
    lines.append("SPM: banks interleaved at 64B windows, width in bits, occupancy 512/width cycles "
                 "per window, fixed access latency in core cycles. Every cell is the full "
                 "core32 bench (T28-T32, 67 checks); steady is cycles per block.\n\n")
    lines.append("| cell | banks | width | lat | T30cle | T30ran | T31 | T32 | send-stalls | errors |\n")
    lines.append("|------|-------|-------|-----|--------|--------|-----|-----|-------------|--------|\n")
    for r in results:
        t = r["tests"]
        def g(k, kk):
            return str(t.get(k, {}).get(kk, "?"))
        lines.append(f"| {r['cell']} | {r['banks']} | {r['width']} | {r['lat']} | "
                     f"{g('T30cle','steady')} | {g('T30ran','steady')} | {g('T31','steady')} | "
                     f"{g('T32','steady')} | {r.get('spm',{}).get('send_stalls','?')} | {r['errors']} |\n")
    lines.append("\n")
    open(args.out, "w").write("".join(lines))
    json.dump(results, open(args.json, "w"), indent=1)
    print(f"mem_spm_sweep: wrote {args.out}")
    for r in results:
        t = r["tests"]
        print(f"  {r['cell']:10s}: errors={r['errors']} "
              f"T31 steady={t.get('T31',{}).get('steady','?')}")


if __name__ == "__main__":
    main()
