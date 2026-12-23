#!/usr/bin/env python3
"""Ramu-mode (Ramulator DDR4 oracle) sweep for the layered memory platform.

Runs the full core32 bench against `sim_core32mem` for a matrix of
(oracle config, clock ratio) operating points, in parallel, and writes a
markdown table plus JSON. Usage:

  python3 scripts/mem_ramu_sweep.py --bin build/obj_core32mem/sim_core32mem \
      --out reports/generated/mem_ramu.md --json reports/generated/mem_ramu.json

Every cell records byte-exactness (errors must be 0 for a number to mean
anything), the T30/T31/T32 steady-state cycles per block, and the oracle's own
mean read latency in DRAM cycles. See reports/17-layered-memory.md section 17.6.
"""
import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

DEFAULT_CONFIGS = {
    "closed-row": "verif/mem/configs/ddr4_3200_1ch.yaml",
    "open-row":   "verif/mem/configs/ddr4_3200_1ch_openrow.yaml",
}
DEFAULT_RATIOS = [1, 2, 4]

PERF_RE = re.compile(r"^(?:\s+)(T3[012]) (\S+)[^:\n]*: (.*)$", re.M)
KV_RE = re.compile(r"(wall|steady|block_cycles|dma_busy|mxu_busy|overlap|"
                   r"feed_stall|stall|dma_bytes|fedp)[ =](\d+)(?: cycles| cycles/block| bytes)?", re.I)
CHECKS_RE = re.compile(r"checks=(\d+) errors=(\d+)")
ORACLE_RE = re.compile(r"oracle: rd=(\d+) wr=(\d+) events=(\d+) retries=(\d+) avg_rd_lat=(\d+)\.(\d+)")


def run_cell(binary, policy, ratio, cfgpath):
    args = [binary, "+mem_mode=ramu", "+mem_report",
            f"+mem_dram_cfg={cfgpath}", f"+mem_ratio_num={ratio}"]
    fd, logpath = tempfile.mkstemp(prefix=f"memramu-{policy[:3]}-r{ratio}-", suffix=".log")
    os.close(fd)
    with open(logpath, "w") as lf:
        proc = subprocess.run(args, stdout=lf, stderr=subprocess.STDOUT,
                              timeout=1800, cwd=os.getcwd())
    text = open(logpath).read()
    cm = CHECKS_RE.search(text)
    om = ORACLE_RE.search(text)
    point = {
        "policy": policy, "ratio": ratio, "log": logpath, "rc": proc.returncode,
        "checks": int(cm.group(1)) if cm else 0,
        "errors": int(cm.group(2)) if cm else -1,
        "tests": {},
    }
    if om:
        point["oracle"] = {"rd": int(om.group(1)), "wr": int(om.group(2)),
                           "events": int(om.group(3)), "retries": int(om.group(4)),
                           "avg_rd_lat": int(om.group(5)) + int(om.group(6)) / 100.0}
    for pm in PERF_RE.finditer(text):
        key = pm.group(1)
        if key == "T30":
            key = "T30cle" if pm.group(2).lower().startswith("clean") else "T30ran"
        fields = {}
        for kv in KV_RE.finditer(pm.group(3)):
            fields[kv.group(1).lower()] = int(kv.group(2))
        mpct = re.search(r"overlap=\d+ \((\d+)%\)", pm.group(3))
        fields["overlap_pct"] = int(mpct.group(1)) if mpct else 0
        point["tests"][key] = fields
    return point


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--out", default="reports/generated/mem_ramu.md")
    ap.add_argument("--json", default="reports/generated/mem_ramu.json")
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--configs", default=None,
                    help="comma list of name=path pairs; default is the DDR4 closed/open pair")
    ap.add_argument("--ratios", default=None, help="comma list of oracle/core ratios, default 1,2,4")
    args = ap.parse_args()

    if args.configs:
        configs = {}
        for item in args.configs.split(","):
            name, path = item.split("=", 1)
            configs[name] = path
    else:
        configs = DEFAULT_CONFIGS
    ratios = [int(x) for x in args.ratios.split(",")] if args.ratios else DEFAULT_RATIOS

    cells = [(p, r, configs[p]) for p in configs for r in ratios]
    print(f"mem_ramu_sweep: {len(cells)} operating points x {args.jobs} jobs")
    with ThreadPoolExecutor(max_workers=args.jobs) as ex:
        results = list(ex.map(lambda c: run_cell(args.bin, c[0], c[1], c[2]), cells))

    results.sort(key=lambda r: (r["policy"], r["ratio"]))
    for r in results:
        t31 = r["tests"].get("T31", {})
        print(f"  {r['policy']:>10s} ratio={r['ratio']}/1: errors={r['errors']} "
              f"T31 steady={t31.get('steady', '?')}")

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    lines = []
    cfgnames = ",".join(sorted(configs))
    lines.append(f"# Ramu-mode oracle sweep ({cfgnames}), layered memory L2\n")
    lines.append("Binary: `%s`  " % args.bin)
    lines.append("Oracle: Ramulator 2.0 DDR4-3200AA single channel, FRFCFS, closed/open row"
                 " policy, ratio = oracle cycles per core cycle. Every cell is the full"
                 " core32 bench (T28-T32, 67 checks); steady is cycles per block.\n")
    lines.append("| policy | ratio | T30cle | T30ran | T31 | T32 | oracle avg_rd_lat | retries | errors |")
    lines.append("|--------|-------|--------|--------|-----|-----|-------------------|---------|--------|")
    for r in results:
        t = r["tests"]
        orc = r.get("oracle", {})
        lines.append("| %s | %d/1 | %s | %s | %s | %s | %.2f | %s | %s |" % (
            r["policy"], r["ratio"],
            t.get("T30cle", {}).get("steady", "?"), t.get("T30ran", {}).get("steady", "?"),
            t.get("T31", {}).get("steady", "?"), t.get("T32", {}).get("steady", "?"),
            orc.get("avg_rd_lat", 0.0), orc.get("retries", "?"), r["errors"]))
    lines.append("")
    open(args.out, "w").write("\n".join(lines) + "\n")
    json.dump(results, open(args.json, "w"), indent=1)
    print(f"mem_ramu_sweep: wrote {args.out}")
    bad = [r for r in results if r["errors"] != 0]
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
