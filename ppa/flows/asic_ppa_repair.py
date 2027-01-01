#!/usr/bin/env python3
"""High-fanout net repair, placement and post-placement STA in OpenROAD.

The timing flow (`asic_ppa_timing.py`) maps a block to standard cells and times the
mapped netlist with OpenSTA.  That answers whether the logic is deep, but it does not
answer what the timing report of §21.59 showed us: a mapped netlist has no buffers
sized for its fanout, and a net that drives thousands of inputs can dominate a path
whose logic depth is only ~80 levels.  This flow adds the missing physical stage:

    1. map the block at the requested parameter point with the ordinary flow
       (`asic_ppa.py`) and rewrite the netlist to OpenSTA's structural dialect;
    2. rank the high-fanout nets in the netlist (load count and pin capacitance);
    3. time the netlist before repair and list the `max_capacitance` / `max_slew`
       violation counts;
    4. run OpenROAD `repair_design`, which inserts buffer trees (fanout violations)
       and resizes drivers (capacitance/slew violations);
    5. time it again (before/after repair, same zero-wire/Zero wire-load conditions);
    6. floorplan, place pins, run global and detailed placement, estimate wire
       parasitics from the placement, and time the placed netlist;
    7. record both violation sets at each stage and the worst path's level count and
       maximum load.

The output is one row per `(block, pdk, parameter)` point in
`ppa/results/asic_ppa_repair.csv`; the OpenROAD log and the high-fanout ranking are
under `ppa/logs/repair/`.

Scope and honesty
-----------------
* The PDK libraries are the two open 130/180 nm libraries used by §21.57-§21.60;
  these are not target-node sign-off numbers.  The clock is still the mapper's target
  period (`PDKS[pdk]["delay_ps"]`), not a frequency the design achieves.
* Before placement the analysis is cell-only (with the library's Zero wire-load model
  when present).  After `estimate_parasitics -placement` it uses OpenROAD's
  placement-based wire estimate (`set_wire_rc` from the routing layers), which is
  still an estimate, not routed extraction.
* The VIQ P128 row is the one the review named; other rows are the mapped blocks in
  the tree that fit the OpenROAD floorplan, so the comparison is not a single point.
* `repair_design` is not a timing optimisation flow (`repair_timing`): it fixes design
  rule violations (fanout, max capacitance, max slew) and does not claim to close
  setup slack.  The before/after WNS is reported because the removed load also moves
  the critical path, not because the block is signed off.

Usage:
    python3 ppa/flows/asic_ppa_repair.py --pdk ihp-sg13g2 --block sxrv_viq --param PHYS=128
    python3 ppa/flows/asic_ppa_repair.py --csv ppa/results/asic_ppa_repair.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ppa" / "flows"))

import asic_ppa  # noqa: E402
import asic_ppa_timing as timing  # noqa: E402

BUILD = ROOT / "build" / "ppa" / "repair"
NETL = ROOT / "build" / "ppa" / "repair_nl"
LOGS = ROOT / "ppa" / "logs" / "repair"
RESULTS = ROOT / "ppa" / "results"

FIELDS = [
    "block", "pdk", "param", "period_ns",
    "top_net", "top_loads", "top_load_pf", "top_internal_net", "top_internal_loads",
    "pre_wns_ns", "pre_cap_viol", "pre_slew_viol", "pre_max_cap_pf", "pre_max_slew_ns",
    "pre_path_levels", "pre_path_ns",
    "post_wns_ns", "post_cap_viol", "post_slew_viol", "post_max_cap_pf", "post_max_slew_ns",
    "post_path_levels", "post_path_ns",
    "placed_wns_ns", "placed_cap_viol", "placed_slew_viol", "placed_max_cap_pf",
    "placed_max_slew_ns", "placed_path_levels", "placed_path_ns",
    "buffers_added", "nets_repaired", "resized", "die_area_um2", "placed_util",
    "tool", "status", "log",
]

# OpenROAD (IIC image) PDK settings.  The stack LEF files are in the container's
# /foss/pdk tree, the same libraries the host timing flow reads from build/pdk.
OPENROAD_PDKS = {
    "ihp-sg13g2": {
        "lef_tech": [
            "/foss/pdks/ihp-sg13g2/libs.ref/sg13g2_stdcell/lef/sg13g2_tech.lef",
            "/foss/pdks/ihp-sg13g2/libs.ref/sg13g2_stdcell/lef/sg13g2_stdcell.lef",
        ],
        "site": "CoreSite",
        "make_tracks": True,
        "hor_layers": "Metal3",
        "ver_layers": "Metal4",
        "signal_layer": "Metal3",
        "clock_layer": "Metal5",
        "wire_load": "Zero",
    },
}

# A mapped netlist instance line: `celltype instname (` followed by connection lines.
INSTANCE = re.compile(
    r"^\s*([A-Za-z_]\w*)\s+([A-Za-z_]\w*)\s*\((.*?)\)\s*;", re.M | re.S)
CONN = re.compile(r"\.([A-Za-z0-9_]+)\s*\(\s*([^)]+?)\s*\)")
STAGE = re.compile(r"^STAGE_(\w+)_BEGIN$")
WNS_LINE = re.compile(r"^(PRE|POST|PLACED)_WNS\s+(-?[0-9.]+|INF)")
VIOL_LINE = re.compile(
    r"^\s*(\S+)\s+([0-9.]+)\s+([0-9.]+)\s+(-?[0-9.]+)\s+\(VIOLATED\)")
REPAIR_BUF = re.compile(r"\[INFO RSZ-0038\] Inserted (\d+) buffers in (\d+) nets")
REPAIR_RESIZE = re.compile(r"\[INFO RSZ-0039\] Resized (\d+) instances")
PLACED_UTIL = re.compile(r"\[INFO DPL-0009\] Utilization: ([0-9.]+)%")
DIE_AREA = re.compile(r"\[INFO IFP-0100\] Die BBox:\s+\([^)]*\)\s+\(\s*([0-9.]+)\s+([0-9.]+)\s*\)")
PATH_LINE = re.compile(
    r"^\s*(\d+)\s+([0-9.]+)\s+([0-9.]+)\s+([0-9.]+)\s+([0-9.]+)\s+[v^]\s+(\S+)\s+\(([^)]+)\)\s*$")
SEQ_SUFFIX = ("dfrbpq", "dfrtp", "dfxtp", "dfstp", "edfxtp", "sdfxtp", "dfrbp")


def liberty_pin_tables(lib: pathlib.Path) -> tuple[dict[str, dict[str, tuple[str, float]]], set[str]]:
    """Per-cell pin direction and input-pin capacitance from a Liberty file.

    `timing.liberty_caps` sums all input pins of a cell and is enough for its power
    bound, but the fanout ranking needs the *pin* that each instance connects to.
    The liberty is read once and the mapping is kept in memory for the run.
    """
    cells: dict[str, dict[str, tuple[str, float]]] = {}
    text = lib.read_text(errors="ignore")
    cell = None
    pin = None
    direction = None
    cap_seen = False
    for line in text.splitlines():
        m = re.match(r"\s*cell\s*\(\s*\"?([A-Za-z_]\w*)\"?\s*\)\s*\{", line)
        if m:
            cell = m.group(1)
            cells.setdefault(cell, {})
            pin = direction = None
            continue
        m = re.match(r"\s*pin\s*\(\s*\"?([A-Za-z_]\w*)\"?\s*\)\s*\{", line)
        if m:
            pin = m.group(1)
            direction = None
            cap_seen = False
            continue
        if cell is None or pin is None:
            continue
        m = re.search(r"direction\s*:\s*\"([a-z_]+)\"", line)
        if m:
            direction = m.group(1)
        m = re.match(r"\s*capacitance\s*:\s*([0-9.]+)\s*;", line)
        if m and direction == "input" and not cap_seen:
            cells[cell][pin] = (direction, float(m.group(1)))
            cap_seen = True
        elif direction == "output" and pin not in cells[cell]:
            cells[cell][pin] = ("output", 0.0)
    known = {c for c in cells if cells[c]}
    return cells, known


def rank_fanout(netlist: pathlib.Path, pins: dict[str, dict[str, tuple[str, float]]],
                top: int = 20) -> list[dict]:
    """Rank nets by load count and input-pin capacitance.

    The netlist is the mapped structural Verilog after `simple_lhs`; each instance
    names a library cell and its connections are `.PIN(net)`.  A net's driver is its
    output pin when one exists (or a tie/primary input when it does not); its load is
    every instance input pin connected to it.
    """
    text = netlist.read_text(errors="ignore")
    loads: dict[str, int] = {}
    load_pf: dict[str, float] = {}
    drivers: dict[str, list[tuple[str, str, str]]] = {}
    for m in INSTANCE.finditer(text):
        cell, inst, body = m.group(1), m.group(2), m.group(3)
        pinfo = pins.get(cell)
        if pinfo is None:
            continue
        for cm in CONN.finditer(body):
            pin, net = cm.group(1), cm.group(2).strip()
            if not net or " " in net:
                continue
            info = pinfo.get(pin)
            if info is None:
                continue
            if info[0] == "output":
                drivers.setdefault(net, []).append((cell, inst, pin))
            else:
                loads[net] = loads.get(net, 0) + 1
                load_pf[net] = load_pf.get(net, 0.0) + info[1]
    rows = []
    for net, n in loads.items():
        drv = drivers.get(net)
        if not drv:
            driver = "tie/input"
        else:
            c, i, p = drv[0]
            driver = f"{i}/{p} ({c})"
        rows.append({"net": net, "loads": n, "load_pf": round(load_pf.get(net, 0.0), 3),
                     "driver": driver, "internal": bool(drv)})
    rows.sort(key=lambda r: (-r["loads"], r["net"]))
    return rows


def openroad_available() -> bool:
    if not shutil.which("docker"):
        return False
    return subprocess.run(["docker", "image", "inspect", "hpretl/iic-osic-tools:latest"],
                          capture_output=True).returncode == 0


def run_openroad(tcl: pathlib.Path, log: pathlib.Path, timeout_s: int) -> tuple[int, str]:
    """Run OpenROAD natively in the IIC image and keep the full output in `log`."""
    cmd = [
        "docker", "run", "--rm",
        "-v", f"{ROOT}:/work", "-w", "/work",
        "--entrypoint", "bash", "hpretl/iic-osic-tools:latest",
        "-lc", f"/foss/tools/bin/openroad -no_init -exit /work/{tcl.relative_to(ROOT)}",
    ]
    try:
        proc = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True,
                              timeout=timeout_s)
        out = proc.stdout + proc.stderr
        rc = proc.returncode
    except subprocess.TimeoutExpired as exc:
        out = (exc.stdout or "") + (exc.stderr or "")
        if isinstance(out, bytes):
            out = out.decode(errors="ignore")
        out += f"\nTIMEOUT after {timeout_s}s\n"
        rc = 124
    log.write_text(out)
    return rc, out


def openroad_script(top: str, block: str, pdk: str, period_ns: float,
                    simple: pathlib.Path, util: float, density: float,
                    repair_util: float) -> str:
    """The OpenROAD Tcl for one point.  Stage markers make the log parseable."""
    cfg = OPENROAD_PDKS[pdk]
    lefs = "\n".join(f"read_lef {p}" for p in cfg["lef_tech"])
    lib = "/work/" + str(pathlib.Path(asic_ppa.lib_path(asic_ppa.PDKS[pdk], "host"))
                         .relative_to(ROOT))
    tracks = "make_tracks\n" if cfg["make_tracks"] else ""
    wire = (f"set_wire_load_model -name {cfg['wire_load']}\n"
            if cfg.get("wire_load") else "")
    return f"""\
{lefs}
read_liberty {lib}
read_verilog /work/{simple.relative_to(ROOT)}
link_design {top}
create_clock -name clk -period {period_ns:.4f} [get_ports clk_i]
{wire}puts "STAGE_PRE_BEGIN"
puts "PRE_WNS [sta::worst_slack -max]"
report_worst_slack -digits 3
report_checks -path_delay max -digits 3 -fields {{slew cap fanout}}
report_check_types -max_capacitance -violators -digits 3
report_check_types -max_slew -violators -digits 3
puts "STAGE_PRE_END"
repair_design -max_utilization {repair_util:.2f}
puts "STAGE_POST_BEGIN"
puts "POST_WNS [sta::worst_slack -max]"
report_worst_slack -digits 3
report_checks -path_delay max -digits 3 -fields {{slew cap fanout}}
report_check_types -max_capacitance -violators -digits 3
report_check_types -max_slew -violators -digits 3
puts "STAGE_POST_END"
initialize_floorplan -utilization {int(round(util * 100))} -aspect_ratio 1.0 -core_space 2.0 -site {cfg['site']}
{tracks}place_pins -hor_layers {cfg['hor_layers']} -ver_layers {cfg['ver_layers']}
global_placement -density {density:.2f}
detailed_placement
set_wire_rc -signal -layer {cfg['signal_layer']}
set_wire_rc -clock -layer {cfg['clock_layer']}
estimate_parasitics -placement
puts "STAGE_PLACED_BEGIN"
puts "PLACED_WNS [sta::worst_slack -max]"
report_worst_slack -digits 3
report_checks -path_delay max -digits 3 -fields {{slew cap fanout}}
report_check_types -max_capacitance -violators -digits 3
report_check_types -max_slew -violators -digits 3
puts "STAGE_PLACED_END"
exit
"""


def parse_log(text: str, period_ns: float) -> dict:
    """Parse stage WNS, DRV counts/worst values, path levels and repair counters."""
    out: dict[str, object] = {}
    lines = text.splitlines()
    stages: dict[str, list[str]] = {}
    current = None
    for line in lines:
        m = STAGE.match(line)
        if m:
            current = m.group(1).lower()
            stages[current] = []
            continue
        if current:
            stages[current].append(line)
        m = WNS_LINE.match(line)
        if m:
            out[f"{m.group(1).lower()}_wns_ns"] = m.group(2)
        m = REPAIR_BUF.search(line)
        if m:
            out["buffers_added"] = int(m.group(1))
            out["nets_repaired"] = int(m.group(2))
        m = REPAIR_RESIZE.search(line)
        if m:
            out["resized"] = int(m.group(1))
        m = PLACED_UTIL.search(line)
        if m:
            out["placed_util"] = float(m.group(1))
        m = DIE_AREA.search(line)
        if m:
            out["die_area_um2"] = round(float(m.group(1)) * float(m.group(2)), 1)

    for stage, body in stages.items():
        mode = None
        cap = []
        slew = []
        for line in body:
            if line.strip() == "max capacitance":
                mode = "cap"
                continue
            if line.strip() == "max slew":
                mode = "slew"
                continue
            m = VIOL_LINE.match(line)
            if m:
                rec = (m.group(1), float(m.group(2)), float(m.group(3)), float(m.group(4)))
                if mode == "cap":
                    cap.append(rec)
                elif mode == "slew":
                    slew.append(rec)
        out[f"{stage}_cap_viol"] = len(cap)
        out[f"{stage}_slew_viol"] = len(slew)
        if cap:
            worst = min(cap, key=lambda r: r[3])
            out[f"{stage}_max_cap_pf"] = worst[2]
        if slew:
            worst = min(slew, key=lambda r: r[3])
            out[f"{stage}_max_slew_ns"] = worst[2]
        # The path report in the same stage: count non-sequential cells between the
        # startpoint and endpoint, and take the largest load on the path.
        levels = 0
        max_cap = 0.0
        saw_path = False
        for line in body:
            m = PATH_LINE.match(line)
            if not m:
                continue
            saw_path = True
            cell = m.group(7)
            max_cap = max(max_cap, float(m.group(2)))
            if not any(s in cell for s in SEQ_SUFFIX):
                levels += 1
        out[f"{stage}_path_levels"] = levels if saw_path else ""
        out[f"{stage}_path_max_cap_pf"] = round(max_cap, 3) if saw_path else ""
        wns = out.get(f"{stage}_wns_ns")
        if wns not in (None, "", "INF"):
            out[f"{stage}_path_ns"] = round(period_ns - float(wns), 3)
        else:
            out[f"{stage}_path_ns"] = ""
    return out


def ensure_netlist(pdk: str, block: str, param: str | None) -> tuple[pathlib.Path | None, str]:
    """Return a mapped netlist for this point, mapping it if absent or stale."""
    name = asic_ppa.netlist_name(block, param, pdk)
    # The area/timing flow already writes points to build/ppa/timing_nl; reuse one of
    # those when its sidecar says it is this point, same PDK and same RTL.
    for cand in (NETL / name, ROOT / "build" / "ppa" / "timing_nl" / name):
        meta = asic_ppa.read_point_meta(cand)
        if (cand.exists() and meta
                and meta.get("block") == block and meta.get("pdk") == pdk
                and meta.get("param") == (param or "")
                and meta.get("rtl_commit") == asic_ppa.rtl_commit()):
            return cand, "ok"
    netlist = NETL / name
    # The host Yosys is the fast way to map a block; the container synthesises under
    # qemu when the toolchain resolves to docker, which costs an order of magnitude.
    os.environ.update(timing.host_env())
    toolchain = "host"
    NETL.mkdir(parents=True, exist_ok=True)
    LOGS.mkdir(parents=True, exist_ok=True)
    argv = ["--pdk", pdk, "--block", block, "--toolchain", toolchain,
            "--no-merge", "--log-dir", str(LOGS), "--netlist-dir", str(NETL)]
    if param:
        argv += ["--param", param]
    with tempfile.NamedTemporaryFile(suffix=".csv", delete=False) as tmp:
        tmp_csv = pathlib.Path(tmp.name)
    try:
        asic_ppa.main(argv + ["--csv", str(tmp_csv)])
        rows = []
        if tmp_csv.exists():
            with tmp_csv.open() as fh:
                rows = list(csv.DictReader(fh))
    finally:
        tmp_csv.unlink(missing_ok=True)
    if not rows or rows[0].get("status") != "ok" or not netlist.exists():
        return None, "map_failed"
    return netlist, "ok"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--pdk", action="append", choices=sorted(OPENROAD_PDKS))
    ap.add_argument("--block", action="append")
    ap.add_argument("--param", action="append", default=[],
                    help="a module parameter override, repeatable")
    ap.add_argument("--csv", default=str(RESULTS / "asic_ppa_repair.csv"))
    ap.add_argument("--util", type=float, default=0.55,
                    help="floorplan utilization and repair_design max utilization")
    ap.add_argument("--density", type=float, default=0.65,
                    help="global_placement target density")
    ap.add_argument("--top", type=int, default=20,
                    help="number of high-fanout nets to rank")
    ap.add_argument("--timeout", type=int, default=1800,
                    help="OpenROAD wall-clock limit per point, seconds")
    args = ap.parse_args(argv)

    if not openroad_available():
        raise SystemExit("OpenROAD flow needs the IIC image with OpenROAD (hpretl/iic-osic-tools)")

    pdks = args.pdk or ["ihp-sg13g2"]
    # `sxrv_rat` is left out of the default list: its remap in this flow enters the
    # standard ABC pass and did not return in 50 min on the host (the `--timeout` guard
    # bounds only OpenROAD, not the synthesis step), so the measured points are named
    # explicitly and a target run cannot stall on an unmapped block.  Pass `--block
    # sxrv_rat` explicitly to retry it.
    blocks = args.block or ["sxrv_viq", "sxrv_groupscore", "sxrv_lane",
                            "sxrv_sfu_lane_pwl", "sxrv_int_pipe"]
    params = args.param or [None]
    BUILD.mkdir(parents=True, exist_ok=True)
    LOGS.mkdir(parents=True, exist_ok=True)
    RESULTS.mkdir(parents=True, exist_ok=True)
    rows: list[dict] = []

    for pdk in pdks:
        lib = pathlib.Path(asic_ppa.lib_path(asic_ppa.PDKS[pdk], "host"))
        pins, known = liberty_pin_tables(lib)
        for block in blocks:
            for param in params:
                tag = ("_" + "_".join(p.replace("=", "") for p in (args.param or [])
                                      if p)) if param else ""
                stem = f"{block}{tag}_{pdk}"
                period_ns = asic_ppa.PDKS[pdk]["delay_ps"] / 1000.0
                print(f"=== {pdk} {block} {param or '(default)'} ===", flush=True)
                row = {k: "" for k in FIELDS}
                row.update({"block": block, "pdk": pdk, "param": param or "",
                            "period_ns": period_ns, "tool": "openroad", "status": "failed"})
                netlist, status = ensure_netlist(pdk, block, param)
                if netlist is None:
                    print(f"  {block}: map failed", flush=True)
                    rows.append(row)
                    continue
                simple = BUILD / f"{stem}_simple.v"
                if not timing.simple_lhs(netlist, simple, known):
                    print(f"  {block}: simple_lhs failed", flush=True)
                    rows.append(row)
                    continue
                fan = rank_fanout(simple, pins, args.top)
                fan_log = LOGS / f"{stem}.fanout.txt"
                lines = [f"# high-fanout nets in {stem} (simple structural netlist; loads = input pins)",
                         "# rank  loads  load_pF  driver  net"]
                for i, f in enumerate(fan, 1):
                    lines.append(f"{i:4d}  {f['loads']:6d}  {f['load_pf']:8.3f}  "
                                 f"{f['driver']}  {f['net']}")
                fan_log.write_text("\n".join(lines) + "\n")
                if fan:
                    row["top_net"] = fan[0]["net"]
                    row["top_loads"] = fan[0]["loads"]
                    row["top_load_pf"] = fan[0]["load_pf"]
                    internal = next((f for f in fan if f["internal"]), None)
                    if internal:
                        row["top_internal_net"] = internal["net"]
                        row["top_internal_loads"] = internal["loads"]
                print(f"  top fanout: {fan[0]['net']} = {fan[0]['loads']} loads"
                      if fan else "  no loads found", flush=True)
                tcl = BUILD / f"{stem}.tcl"
                tcl.write_text(openroad_script(block, block, pdk, period_ns, simple,
                                               args.util, args.density, args.util))
                log = LOGS / f"{stem}.openroad.log"
                rc, out = run_openroad(tcl, log, args.timeout)
                parsed = parse_log(out, period_ns)
                row.update({k: str(v) for k, v in parsed.items() if k in row})
                row["log"] = str(log.relative_to(ROOT))
                if rc == 0 and parsed.get("pre_wns_ns") is not None:
                    row["status"] = "ok"
                    print(f"  pre={parsed.get('pre_wns_ns')} ns "
                          f"post={parsed.get('post_wns_ns')} ns "
                          f"placed={parsed.get('placed_wns_ns')} ns; "
                          f"cap {parsed.get('pre_cap_viol')}->{parsed.get('post_cap_viol')}"
                          f"->{parsed.get('placed_cap_viol')}, "
                          f"slew {parsed.get('pre_slew_viol')}->{parsed.get('post_slew_viol')}"
                          f"->{parsed.get('placed_slew_viol')}, "
                          f"buffers={parsed.get('buffers_added')}", flush=True)
                else:
                    print(f"  FAILED rc={rc} (see {log.relative_to(ROOT)})", flush=True)
                rows.append(row)

    out_csv = pathlib.Path(args.csv)
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    # Merge rows into an existing table by (block, pdk, param) so a single-point
    # reproduction does not destroy the other rows.
    merged: dict[tuple[str, str, str], dict] = {}
    if out_csv.exists():
        with out_csv.open() as fh:
            for r in csv.DictReader(fh):
                merged[(r["block"], r["pdk"], r.get("param", ""))] = r
    for r in rows:
        merged[(r["block"], r["pdk"], r.get("param", ""))] = {k: str(v) for k, v in r.items()}
    with out_csv.open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        w.writeheader()
        for key in sorted(merged):
            w.writerow({k: merged[key].get(k, "") for k in FIELDS})
    try:
        shown = out_csv.relative_to(ROOT)
    except ValueError:
        shown = out_csv
    print(f"wrote {shown} ({len(rows)} point(s))")
    return 1 if any(r["status"] != "ok" for r in rows) else 0


if __name__ == "__main__":
    raise SystemExit(main())
