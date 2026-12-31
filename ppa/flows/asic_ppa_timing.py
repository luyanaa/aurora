#!/usr/bin/env python3
"""Static timing on the mapped netlists: one row per (block, PDK, parameter) point.

The area flow (`asic_ppa.py`) maps a block to a standard-cell netlist and reports its
area.  That netlist also carries a timing answer, and it is worth having, because the
area number alone hides the thing a reader actually wants to know: whether the block's
logic depth is compatible with the period the mapper was asked to hit.

What this flow does, per point:

    1. map the block with the ordinary flow (`asic_ppa.py --no-merge`), which writes
       `build/ppa/<block>_<pdk>_<libcell>.v`;
    2. rewrite that netlist with `write_verilog -simple-lhs`, because OpenSTA's
       structural Verilog reader cannot parse a concatenation on the left of an
       `assign` and the mapper emits several; instances of cell types that are not in the
       library - the black-boxed macros of a block such as `sxrv_lane` - are deleted in
       the same step, so the paths are the mapped logic between the macros and a path
       that begins or ends at a macro pin is not timed;
    3. constrain one clock - `create_clock` on `clk_i` at the period the mapper was
       given (the PDK's ABC delay target) - and analyse the netlist with OpenSTA;
    4. record the worst slack, the total negative slack and the length of the worst
       path.

What the numbers are, precisely:

  * The period is **the ABC delay target of the open PDK**, 5 000 ps for sky130 and
    3 300 ps for IHP sg13g2.  It is the period the mapper was asked to hit, which is
    what makes the slack meaningful: a positive slack means the mapper met its own
    target, a negative one means it could not.  It is **not** a frequency the design
    achieves anywhere, and it is not a target-node frequency.
  * Only the clock is constrained.  The input and output paths are unconstrained, so
    the reported paths are register-to-register paths and the slack is the internal
    logic depth.  Nothing here models a wire load, a clock tree, a derate or an
    uncertainty.
  * The netlist is a synthesis result, not a placed-and-routed one: every delay is a
    cell delay with zero interconnect.  The numbers are therefore lower bounds on what
    a real implementation would show, and the *ranking* between blocks and between
    PDKs is the durable part.
  * There is no target-node Liberty, no SRAM macro model and no SDC in this
    repository, so this is not the target-node sign-off: it is a structural trend on
    two open libraries.

Reproduce one point:

    python3 ppa/flows/asic_ppa_timing.py --pdk sky130 --block sxrv_rat --param PHYS=64

and the whole table:

    python3 ppa/flows/asic_ppa_timing.py --csv ppa/results/asic_ppa_timing.csv
"""

from __future__ import annotations

import argparse
import csv
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ppa" / "flows"))

import asic_ppa  # noqa: E402  (the flow is a sibling script, not an installed package)

BUILD = ROOT / "build" / "ppa" / "timing"
# The timing flow maps its own points, into its own directory.  The area flow writes
# the same file names into `build/ppa`, and two flows mapping the same block at the
# same time would write the same file; a separate directory makes the two runs
# independent instead of a race.
NETL = ROOT / "build" / "ppa" / "timing_nl"
LOGS = ROOT / "ppa" / "logs"
STA = "sta"          # OpenSTA; `which sta` must find it, or pass --sta PATH

FIELDS = ["block", "pdk", "param", "period_ns", "wns_ns", "tns_ns", "path_cells",
          "path_levels", "path_ns", "path_max_cap_pf", "path_start", "path_end",
          "cap_ff", "mw_per_mhz", "tool", "status"]

WORST_SLACK = re.compile(r"^worst slack\s+(-?[0-9.]+|INF)", re.M)
TNS = re.compile(r"^tns\s+(-?[0-9.]+)", re.M)
# One line of the full path report: delay, time (and, with the fields requested
# below, the capacitance and the slew), the edge, then instance/pin (cell).
# The first number on a path line is the capacitance the driver sees (pF), then the
# slew, the delay and the arrival time, then the edge, then instance/pin (cell).
PATH_CELL = re.compile(r"^\s*([0-9.]+)\s+(?:[0-9.]+\s+){2,4}[v^]\s+(\S+)\s+\((\S+)\)\s*$")
STARTPOINT = re.compile(r"^Startpoint:\s+(\S+)", re.M)
ENDPOINT = re.compile(r"^Endpoint:\s+(\S+)", re.M)
SEQ_CELLS = ("dfrtp", "dfxtp", "dfstp", "dfrtpb", "edfxtp", "sdfxtp")

# A Liberty cell block, and the input-pin capacitance inside it.
LIB_CELL = re.compile(r"\bcell\s*\(\s*\"?([A-Za-z_][\w]*)\"?\s*\)\s*\{")
LIB_PIN = re.compile(r"\bpin\s*\(\s*\"?([A-Za-z_][\w]*)\"?\s*\)\s*\{")
LIB_CAP = re.compile(r"\bcapacitance\s*:\s*([0-9.]+)\s*;")
LIB_VOLTAGE = re.compile(r"\bvoltage\s*:\s*([0-9.]+)\s*;")
# A cell instance in a mapped netlist: the type, then the instance name, then '('.
NET_CELL = re.compile(r"^\s*([A-Za-z_][\w]*)\s+([A-Za-z_][\w\[\]$]*)\s*\(\s*$")


def sta_binary(explicit: str | None) -> str:
    if explicit:
        return explicit
    found = shutil.which("sta")
    if not found:
        raise SystemExit("OpenSTA not found: install it or pass --sta PATH")
    return found


def host_env() -> dict:
    """The environment the host toolchain needs.

    `ppa/tools/run.sh host` finds the synthesiser through `SXRV_OSS_CAD_SUITE`, the
    same variable the area flow's `resolve_toolchain` looks at, and the flow's own
    default is `~/oss-cad-suite`.  A caller that has not exported it gets a failed
    run rather than an error, so the variable is filled in here when it is missing
    and a suite is on the machine.
    """
    env = dict(os.environ)
    if not env.get("SXRV_OSS_CAD_SUITE"):
        for candidate in (pathlib.Path.home() / "oss-cad-suite",
                          pathlib.Path("/opt/oss-cad-suite")):
            if (candidate / "bin" / "yosys").exists():
                env["SXRV_OSS_CAD_SUITE"] = str(candidate)
                break
    suite = env.get("SXRV_OSS_CAD_SUITE")
    if suite:
        env["PATH"] = f"{suite}/bin:" + env.get("PATH", "")
    return env


def map_block(pdk: str, block: str, param: str | None, toolchain: str,
              reuse: bool = False) -> tuple[pathlib.Path | None, str]:
    """Map one point with the ordinary flow and return its netlist (or None).

    With `reuse`, a netlist the area flow has already produced for this exact point is
    used as it stands and nothing is re-synthesised.  That is worth having because ABC
    is the expensive part of the measurement (minutes to half an hour per point).
    The reuse is only sound when the netlist really is the netlist of this point and
    was mapped from the RTL that is in the tree now, so the sidecar the area flow
    writes beside each netlist is checked: block, PDK, parameter point and the RTL
    commit all have to match, and a netlist without a sidecar is never reused.
    """
    netlist = NETL / asic_ppa.netlist_name(block, param, pdk)
    if reuse and netlist.exists():
        meta = asic_ppa.read_point_meta(netlist)
        if (meta
                and meta.get("block") == block
                and meta.get("pdk") == pdk
                and meta.get("param") == (param or "")
                and meta.get("rtl_commit") == asic_ppa.rtl_commit()):
            return netlist, "ok"
    argv = ["--pdk", pdk, "--block", block, "--toolchain", toolchain, "--no-merge",
            # The timing flow re-maps the points the geometry sweep already mapped, so it
            # writes its logs somewhere else: the same log filename would replace the
            # geometry sweep's evidence with the timing run's, and the geometry table is
            # assembled from those logs.
            "--log-dir", str(LOGS / "timing"),
            "--netlist-dir", str(NETL)]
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
    if not rows or rows[0].get("status") != "ok":
        return None, "failed"
    # The flow names the netlist after the block, the parameter point and the library cell
    # family; `asic_ppa.netlist_name` is the single definition of that name.
    if not netlist.exists():
        return None, "failed"
    return netlist, "ok"


def simple_lhs(netlist: pathlib.Path, out: pathlib.Path,
               known_cells: set[str] | None = None) -> bool:
    """Rewrite the netlist without left-hand-side concatenations.

    OpenSTA's structural Verilog reader stops at `assign { a[3:0], b[1:0] } = ...`,
    and the mapper emits exactly that for the constant-driven output ports.  Reading
    the netlist back into yosys and writing it with `-simple-lhs` is the cheapest
    fix that does not touch the mapping flow.

    With `known_cells` (the liberty cell names), instances of any other cell type are
    deleted before the write.  Those are the black boxes of a block whose macros are
    not mapped: a unit with no timing model cannot be traversed, and leaving the
    instance in the file makes OpenSTA either refuse the parameterised instance or
    report an unconstrained endpoint as -INF.  Deleting the instance makes the
    boundary explicit - the path stops at the logic, the macro is outside the
    measurement - and the report says so.
    """
    script = f"read_verilog {netlist.relative_to(ROOT)}; "
    if known_cells:
        unknown = sorted(netlist_cell_types(netlist) - known_cells)
        if unknown:
            script += "delete " + " ".join(f"t:{t}" for t in unknown) + "; "
    script += f"write_verilog -noattr -noexpr -simple-lhs {out.relative_to(ROOT)}"
    yosys = shutil.which("yosys")
    if not yosys:
        raise SystemExit("yosys not found on PATH")
    proc = subprocess.run([yosys, "-p", script], cwd=ROOT, capture_output=True, text=True,
                          env=host_env())
    return proc.returncode == 0 and out.exists()


def netlist_cell_types(netlist: pathlib.Path) -> set[str]:
    """Every cell type instantiated in a mapped netlist, parameterised ones included."""
    types: set[str] = set()
    for line in netlist.read_text(errors="ignore").splitlines():
        m = re.match(r"^  ([A-Za-z_]\w*)\s+(?:#\(|[\w\\\[\]$]+\s*\()", line)
        if m:
            types.add(m.group(1))
    return types


def liberty_caps(lib: pathlib.Path) -> tuple[dict[str, float], float]:
    """The input-pin capacitance of every cell in the library, and its voltage.

    The capacitance is the *load* a cell's driver has to charge, so the sum over a
    netlist's instances is the capacitance that would be switched if every node
    toggled every cycle.  That is the alpha = 1 bound, and it is the only power
    statement this repository can make without a switching-activity model.
    """
    text = lib.read_text(errors="ignore")
    caps: dict[str, float] = {}
    cell = None
    pin = None
    for line in text.splitlines():
        m = LIB_CELL.search(line)
        if m:
            cell, pin = m.group(1), None
            caps.setdefault(cell, 0.0)
            continue
        m = LIB_PIN.search(line)
        if m:
            pin = m.group(1)
            continue
        if "direction" in line and "input" in line and cell is not None:
            caps.setdefault(cell, 0.0)
            continue
        m = LIB_CAP.search(line)
        if m and cell is not None:
            caps[cell] = caps.get(cell, 0.0) + float(m.group(1))
    voltage = 1.0
    m = LIB_VOLTAGE.search(text)
    if m:
        voltage = float(m.group(1))
    return caps, voltage


def netlist_cells(netlist: pathlib.Path) -> dict[str, int]:
    """How many instances of each cell type the mapped netlist holds."""
    counts: dict[str, int] = {}
    for line in netlist.read_text(errors="ignore").splitlines():
        m = NET_CELL.match(line)
        if not m:
            continue
        counts[m.group(1)] = counts.get(m.group(1), 0) + 1
    return counts


def switched_capacitance(netlist: pathlib.Path, caps: dict[str, float]) -> tuple[float, int]:
    """Total switched capacitance in femtofarads, and the number of cells."""
    total_ff = 0.0
    cells = 0
    for cell, n in netlist_cells(netlist).items():
        total_ff += n * caps.get(cell, 0.0)
        cells += n
    return total_ff, cells


def analyse(netlist: pathlib.Path, top: str, pdk: dict, period_ns: float, sta: str,
            workdir: pathlib.Path,
            known_cells: set[str] | None = None) -> tuple[dict, str]:
    """Run OpenSTA on one netlist and parse the numbers it reports."""
    simple = workdir / f"{netlist.stem}_simple.v"
    if not simple_lhs(netlist, simple, known_cells):
        return {}, "failed"
    sdc = workdir / f"{netlist.stem}.sdc"
    sdc.write_text(
        "# The only constraint: the period the mapper was asked to hit.\n"
        f"create_clock -name clk -period {period_ns:.4f} [get_ports clk_i]\n")
    tcl = workdir / f"{netlist.stem}.tcl"
    tcl.write_text(
        f"read_liberty {asic_ppa.lib_path(pdk, 'host')}\n"
        f"read_verilog {simple.relative_to(ROOT)}\n"
        f"link_design {top}\n"
        f"read_sdc {sdc.relative_to(ROOT)}\n"
        "report_worst_slack -digits 4\n"
        "report_tns -digits 4\n"
        "report_checks -path_delay max -digits 4 -format full_clock_expanded "
        "-fields {slew cap} -group_count 1 -endpoint_count 1\n")
    proc = subprocess.run([sta, "-no_splash", "-exit", str(tcl.relative_to(ROOT))],
                          cwd=ROOT, capture_output=True, text=True)
    out = proc.stdout + proc.stderr
    if proc.returncode != 0 or "worst slack" not in out:
        return {}, "failed"
    wns_raw = WORST_SLACK.search(out).group(1)
    if wns_raw == "INF":
        # A block with no registers has no register-to-register path, and OpenSTA
        # reports an infinite slack and no path.  That is a measurement of the block
        # (it is combinational), not a failure of the flow.
        return {"wns_ns": "", "tns_ns": "", "path_cells": 0, "path_levels": 0,
                "path_ns": "", "path_max_cap_pf": "", "path_start": "", "path_end": ""}, "combinational"
    wns = float(wns_raw)
    tns = float(TNS.search(out).group(1))
    cells = levels = 0
    max_cap = 0.0
    for line in out.splitlines():
        m = PATH_CELL.match(line)
        if not m:
            continue
        cap = float(m.group(1))
        cell = m.group(3)
        cells += 1
        max_cap = max(max_cap, cap)
        if not any(k in cell for k in SEQ_CELLS):
            levels += 1
    start = STARTPOINT.search(out)
    end = ENDPOINT.search(out)
    return {"wns_ns": wns, "tns_ns": tns, "path_cells": cells, "path_levels": levels,
            "path_ns": round(period_ns - wns, 4),
            # The largest load on the worst path.  It is the number that says how much
            # of the delay is the load of an unbuffered net rather than the logic:
            # a synthesis netlist has no wire model, so a net that drives hundreds of
            # inputs shows the driver's delay at that load.
            "path_max_cap_pf": round(max_cap, 4),
            "path_start": start.group(1) if start else "",
            "path_end": end.group(1) if end else ""}, "ok"


PDK_ORDER = {"sky130": 0, "ihp-sg13g2": 1, "gf180": 2}


def _row_order(row: dict) -> tuple:
    """Sort the merged table by PDK, block and parameter point.

    The parameter points are named `KEY=VALUE` and the values are numbers, so the
    order has to be numeric: sorting `PHYS=128` before `PHYS=64` as text would put
    the narrowest queue last in a table that is read by width.
    """
    pdk = row.get("pdk", "")
    param = row.get("param", "") or ""
    key, _, value = param.partition("=")
    try:
        value_key = (0, float(value))
    except ValueError:
        value_key = (1, value)
    return (PDK_ORDER.get(pdk, 9), pdk, row.get("block", ""), key, value_key)


def merge_fragments(parts: pathlib.Path, out_csv: pathlib.Path) -> int:
    """Merge the per-point CSV fragments of a parallel sweep into one table.

    The sweep maps one point per process, because ABC is the whole cost of a point and
    it is single-threaded, and each process writes its own fragment so that two
    processes never write the same file.  The fragments are merged here in a fixed
    order - PDK, then block, then the parameter point - so that the table is the same
    whatever order the points finished in.
    """
    rows: list[dict] = []
    for frag in sorted(parts.glob("*.csv")):
        with frag.open() as fh:
            rows.extend(csv.DictReader(fh))
    rows.sort(key=_row_order)
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {out_csv} ({len(rows)} rows)")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--csv", metavar="PATH", default=str(ROOT / "ppa" / "results" / "asic_ppa_timing.csv"))
    ap.add_argument("--pdk", action="append", choices=list(asic_ppa.PDKS))
    ap.add_argument("--block", action="append")
    ap.add_argument("--param", action="append", default=[],
                    help="a parameter override, repeatable; the same string the area flow takes")
    ap.add_argument("--toolchain", default="host", choices=["host", "docker"])
    ap.add_argument("--sta", default=None, help="path to the OpenSTA binary")
    ap.add_argument("--append", action="store_true",
                    help="add the rows to the CSV instead of replacing it")
    ap.add_argument("--keep", action="store_true", help="keep the intermediate netlists")
    ap.add_argument("--reuse", action="store_true",
                    help="analyse the netlist the area flow already produced for a point instead of "
                         "re-synthesising it; only sound when the RTL has not moved since it was written")
    ap.add_argument("--merge-fragments", metavar="DIR", default=None,
                    help="merge the per-point CSV fragments in DIR into the output CSV and stop; "
                         "this is how a sweep that maps several points at once is assembled")
    args = ap.parse_args(argv)

    if args.merge_fragments:
        return merge_fragments(pathlib.Path(args.merge_fragments), pathlib.Path(args.csv))

    pdks = args.pdk or list(asic_ppa.PDKS)
    points: list[tuple[str, str, str | None]] = []
    for pdk in pdks:
        for block in (args.block or ["sxrv_rat", "sxrv_viq"]):
            for param in (args.param or [None]):
                points.append((pdk, block, param))

    sta = sta_binary(args.sta)
    os.environ.update(host_env())
    BUILD.mkdir(parents=True, exist_ok=True)
    NETL.mkdir(parents=True, exist_ok=True)
    LOGS.mkdir(parents=True, exist_ok=True)
    out_csv = pathlib.Path(args.csv)
    out_csv.parent.mkdir(parents=True, exist_ok=True)

    rows: list[dict] = []
    for pdk, block, param in points:
        period_ns = asic_ppa.PDKS[pdk]["delay_ps"] / 1000.0
        tag = ("_" + "_".join(p.replace("=", "") for p in args.param)) if args.param else ""
        print(f"=== {pdk} {block} {param or '(default)'} ===", flush=True)
        netlist, status = map_block(pdk, block, param, args.toolchain, reuse=args.reuse)
        row = {"block": block, "pdk": pdk, "param": param or "", "period_ns": period_ns,
               "wns_ns": "", "tns_ns": "", "path_cells": "", "path_levels": "", "path_ns": "",
               "path_max_cap_pf": "", "path_start": "", "path_end": "", "cap_ff": "",
               "mw_per_mhz": "",
               "tool": args.toolchain, "status": status}
        if netlist is not None:
            work = BUILD
            work.mkdir(parents=True, exist_ok=True)
            caps, voltage = liberty_caps(pathlib.Path(asic_ppa.lib_path(asic_ppa.PDKS[pdk], "host")))
            got, status = analyse(netlist, block, asic_ppa.PDKS[pdk], period_ns, sta, work,
                                  set(caps))
            row.update({k: v for k, v in got.items()})
            row["status"] = status
            cap_ff, n_cells = switched_capacitance(netlist, caps)
            row["cap_ff"] = round(cap_ff, 1)
            # P = alpha * C * V^2 * f, with alpha = 1 (every node toggling every cycle)
            # and f = 1 MHz: the bound per megahertz of clock, in milliwatts.
            row["mw_per_mhz"] = round(cap_ff * 1e-15 * voltage * voltage * 1e6 * 1e3, 4)
            print(f"  {row['status']}: wns={row['wns_ns']} tns={row['tns_ns']} "
                  f"path={row['path_ns']} ns cells={row['path_cells']} "
                  f"cap={row['cap_ff']} fF ({n_cells} cells)", flush=True)
            if not args.keep:
                for f in work.glob(f"{netlist.stem}*"):
                    f.unlink(missing_ok=True)
        rows.append(row)

    with out_csv.open("a" if args.append else "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        if not args.append or not out_csv.exists() or out_csv.stat().st_size == 0:
            w.writeheader()
        w.writerows(rows)
    print(f"wrote {out_csv} ({len(rows)} rows)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
