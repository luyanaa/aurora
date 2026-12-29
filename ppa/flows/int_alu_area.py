#!/usr/bin/env python3
"""Gate counts and logic depth for the integer datapath leaves, and the comparison
between the adder structures.

The three adder structures in `sxrv_int_adder` are alternatives for the same function, and
the choice between them is an area decision, so it needs an area answer rather than an
opinion. This flow maps each of them with the host yosys and counts the cells.

Three things about the measurement are stated here because a cell count without them is
misleading:

  * The mapping is technology-independent. There is no Liberty file and no ABC delay model,
    so the numbers are generic gates (`$_AND_`, `$_XOR_`, `$_MUX_`, ...) and not a sky130 area.
    That is enough for the question this flow answers - "is the expanded adder with one
    guard bit per element smaller than the per-element adders?" - and it is not enough
    for "how many square microns does the lane cost?". The PDK flow
    (`ppa/flows/asic_ppa.py`) is the one that answers that, and it needs docker and the
    open PDKs.

  * The count is per *granule*, and the lane instantiates one leaf per granule slot. A lane
    holds ELEMS_PER_LANE granules of storage, but its datapath is one 64-bit granule wide:
    `sxrv_lane` contains one `sxrv_int_alu` instance (which contains one adder and one
    shifter), and that one instance walks the lane's granules one per cycle. The per-lane
    number is therefore the per-granule number itself, not that number times
    ELEMS_PER_LANE; the machine-wide number is the per-lane number times LANES. This was
    corrected in the round that added the static-layout shifter: the earlier flow multiplied
    by 32 and overstated the ALU by a factor of 32.

  * A width-fixed row is measured through a wrapper that ties the element width, and the
    design is *flattened* before the mapping. Without the flattening the constant does not
    reach the body of the leaf: the leaf is elaborated once, generically, and the wrapper
    only ties a port, so every width would report the width-multiplexed structure and the
    per-width rows would all be the same number. Flattening propagates the constant, the
    unused element slots fold away, and the row measures the width it claims to measure.

Usage:
    python3 ppa/flows/int_alu_area.py
"""
from __future__ import annotations

import csv
import json
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
BUILD = ROOT / "build" / "ppa"
RESULTS = ROOT / "ppa" / "results"
REPORTS = ROOT / "reports" / "generated"

# The machine's lane count. ELEMS_PER_LANE is the number of 64-bit granules of storage a
# lane holds; it is NOT a multiplier for the leaf count, because one lane has one ALU
# instance (one adder, one shifter) that walks those granules one at a time.
LANES = 8
ELEMS_PER_LANE = 32


def run_yosys(script: str, log: pathlib.Path) -> str:
    BUILD.mkdir(parents=True, exist_ok=True)
    log.parent.mkdir(parents=True, exist_ok=True)
    script_path = BUILD / "int_alu_area.ys"
    script_path.write_text(script)
    proc = subprocess.run(["yosys", "-s", str(script_path)], cwd=ROOT,
                          capture_output=True, text=True)
    out = proc.stdout + proc.stderr
    log.write_text(out)
    if proc.returncode != 0:
        raise SystemExit(f"yosys failed, see {log.relative_to(ROOT)}")
    return out


def parse_stat(text: str) -> dict:
    """The cell counts out of a yosys `stat` report.

    The report has a section per module with lines like

        $_AND_    123

    and the numbers are counted in the "Number of cells" block. The last block in the
    output is the whole design, which is what is wanted here: one top module per run.
    """
    blocks = text.split("=== ")
    best = {}
    for block in blocks:
        if "Number of cells" not in block:
            continue
        cells = {}
        for line in block.splitlines():
            m = re.match(r"\s+(\$?\S+)\s+(\d+)\s*$", line)
            if m and not m.group(1).startswith("Number"):
                cells[m.group(1)] = int(m.group(2))
        if cells:
            best = cells
    total = sum(best.values())
    return {"cells": cells, "total": total}


def parse_depth(text: str) -> int:
    """The length of the longest topological path, in logic levels.

    This is the delay proxy: with generic gates there is no timing model, but the number
    of levels a signal crosses is what the critical path is made of, and it is comparable
    between the three adder structures because they are mapped the same way.
    """
    m = re.search(r"Longest topological path.*\(length=(\d+)\)", text)
    return int(m.group(1)) if m else 0


def measure(name: str, top: str, sources: list[str], chparam: list[str] | None = None) -> dict:
    # The parameter overrides go on `chparam`, not on `read_verilog`: yosys has no -G for
    # the reader, and the override has to reach the elaborated top module.
    cp = ""
    if chparam:
        cp = "chparam " + " ".join("-set %s %s" % (chparam[i], chparam[i + 1])
                                   for i in range(0, len(chparam), 2)) + f" {top}\n"
    script = "\n".join([
        f"read_verilog -sv {' '.join(sources)}",
        cp + f"hierarchy -top {top}",
        "proc",
        "opt",
        # The flattening is what makes a width-fixed row measure its own width: it lets the
        # tied constant reach the body of the leaf, so the unused element slots fold away.
        "flatten",
        "opt",
        "techmap",
        "opt",
        "stat",
        "ltp",
        "",
    ])
    out = run_yosys(script, ROOT / "ppa" / "logs" / f"int_alu_{name}.log")
    st = parse_stat(out)
    st["name"] = name
    st["top"] = top
    st["params"] = chparam or []
    st["depth"] = parse_depth(out)
    return st


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] in ("-h", "--help"):
        print(__doc__)
        return 0

    # The ALU's port type comes from the integer package, which the yosys front end
    # cannot read (it imports the machine's package), so the flow uses the shim the
    # generator writes. It is the same enumeration.
    shim = BUILD / "int_alu_area_shim.sv"
    BUILD.mkdir(parents=True, exist_ok=True)
    gen = subprocess.run([sys.executable, str(ROOT / "scripts" / "gen_alu_shim.py"),
                          str(ROOT / "rtl" / "sxrv" / "sxrv_int_pkg.sv"), str(shim),
                          "sxrv_int_pkg"],
                         capture_output=True, text=True)
    if gen.returncode != 0:
        print(gen.stderr.strip(), file=sys.stderr)
        return 1

    adder_srcs = [str(shim.relative_to(ROOT)), "rtl/sxrv/sxrv_int_adder.sv",
                  "verif/formal/int_fixed_width.sv"]
    # The ALU composes the adder *and* the shifter, so both are in its source list: a leaf
    # that is left out of the list is read as a black box, and the row then counts the
    # leaf's own cells and none of the composed one's.
    alu_srcs = [str(shim.relative_to(ROOT)), "rtl/sxrv/sxrv_int_adder.sv",
                "rtl/sxrv/sxrv_int_alu.sv", "rtl/sxrv/sxrv_int_shift.sv",
                "rtl/sxrv/sxrv_int_mul.sv", "rtl/sxrv/sxrv_int_fixed.sv",
                "verif/formal/int_fixed_width.sv"]
    shift_srcs = [str(shim.relative_to(ROOT)), "rtl/sxrv/sxrv_int_shift.sv",
                  "verif/formal/int_fixed_width.sv"]

    rows = []
    # The widths, as the RVV vsew codes.
    widths = ((0, 8), (1, 16), (2, 32), (3, 64))
    for mode, label in ((0, "A0 per-element"), (1, "A1 guard72"), (2, "A2 wide80")):
        for code, bits in widths:
            st = measure(f"adder_mode{mode}_w{bits}", "int_adder_fixed", adder_srcs,
                         ["MODE", str(mode), "EW", f"3'b{code:03b}"])
            rows.append({"module": "sxrv_int_adder", "variant": label, "mode": mode,
                         "sew": bits, "cells": st["total"], "depth": st["depth"],
                         "per_lane": st["total"], "machine": st["total"] * LANES,
                         "breakdown": st["cells"]})
            print(f"  sxrv_int_adder {label:<16} SEW {bits:<3}: {st['total']:6d} cells "
                  f"per granule, {st['depth']:3d} levels, "
                  f"{st['total']:7d} per lane, {st['total'] * LANES:8d} machine", flush=True)

    for code, bits in widths:
        st = measure(f"int_alu_w{bits}", "int_alu_fixed", alu_srcs,
                     ["EW", f"3'b{code:03b}"])
        rows.append({"module": "sxrv_int_alu", "variant": "the ALU leaf", "mode": "",
                     "sew": bits, "cells": st["total"], "depth": st["depth"],
                     "per_lane": st["total"], "machine": st["total"] * LANES,
                     "breakdown": st["cells"]})
        print(f"  sxrv_int_alu     {'the ALU leaf':<16} SEW {bits:<3}: {st['total']:6d} cells "
              f"per granule, {st['depth']:3d} levels, "
              f"{st['total']:7d} per lane, {st['total'] * LANES:8d} machine", flush=True)

    # The width-generic form, which is what the lane instantiates: all four widths and
    # the selection between them. The ALU composes the adder, so this row is also where
    # the adder's structure is chosen - the three rows below are the same leaf with the
    # three candidate structures inside it, which is the comparison the lane actually
    # faces.
    for mode, label in ((0, "A0 per-element"), (1, "A1 guard72"), (2, "A2 wide80")):
        st = measure(f"int_alu_generic_m{mode}", "sxrv_int_alu", alu_srcs,
                     ["ADDER_MODE", str(mode)])
        rows.append({"module": "sxrv_int_alu", "variant": f"the generic leaf, {label}",
                     "mode": mode, "sew": "all", "cells": st["total"], "depth": st["depth"],
                     "per_lane": st["total"], "machine": st["total"] * LANES,
                     "breakdown": st["cells"]})
        print(f"  sxrv_int_alu     {('the generic leaf, ' + label):<16} all: "
              f"{st['total']:6d} cells per granule, {st['depth']:3d} levels, "
              f"{st['total']:7d} per lane, {st['total'] * LANES:8d} machine", flush=True)

    # The multiplier measured on its own and the ALU without it: the total ALU row above
    # includes the multiplier leaf through black-box-free flattening, so these two rows
    # separate the arithmetic structures instead of attributing the whole growth to MUL.
    for mode, label in ((0, "A0 per-element"), (1, "A1 guard72"), (2, "A2 wide80")):
        st = measure(f"int_alu_generic_nomul_m{mode}", "sxrv_int_alu", alu_srcs,
                     ["ADDER_MODE", str(mode), "INCLUDE_MUL", "0"])
        rows.append({"module": "sxrv_int_alu", "variant": f"ALU excluding MUL, {label}",
                     "mode": mode, "sew": "all", "cells": st["total"], "depth": st["depth"],
                     "per_lane": st["total"], "machine": st["total"] * LANES,
                     "breakdown": st["cells"]})
        print(f"  sxrv_int_alu     {('ALU excluding MUL, ' + label):<22} all: "
              f"{st['total']:6d} cells per granule, {st['depth']:3d} levels", flush=True)

    leaf_specs = [
        ("sxrv_int_mul", "the multiplier leaf", ["rtl/sxrv/sxrv_int_mul.sv"], None),
        ("sxrv_int_fixed", "the fixed-point leaf", ["rtl/sxrv/sxrv_int_fixed.sv"], None),
        ("sxrv_int_narrow", "the narrowing leaf", ["rtl/sxrv/sxrv_int_narrow.sv"], None),
        ("sxrv_int_widen", "the widening leaf", ["rtl/sxrv/sxrv_int_widen.sv"], None),
        ("sxrv_int_div", "the iterative divider leaf", ["rtl/sxrv/sxrv_int_div.sv"], None),
        ("int_mul_mac_wrap", "MUL + MAC path",
         ["rtl/sxrv/sxrv_int_mul.sv", "rtl/sxrv/sxrv_int_adder.sv",
          "verif/formal/int_mul_mac_wrap.sv"], None),
        ("int_mul_csa_leaf_wrap", "shared-CSA MUL candidate",
         ["rtl/sxrv/sxrv_int_mul_csa.sv",
          "verif/formal/int_mul_csa_leaf_wrap.sv"], None),
        ("int_mac_csa_wrap", "shared-CSA MUL+MAC candidate",
         ["rtl/sxrv/sxrv_int_mul_csa.sv",
          "verif/formal/int_mac_csa_wrap.sv"], None),
    ]
    for top, variant, srcs, params in leaf_specs:
        st = measure(f"leaf_{top}", top, [str((ROOT / s).relative_to(ROOT)) for s in srcs], params)
        rows.append({"module": top, "variant": variant, "mode": "", "sew": "all",
                     "cells": st["total"], "depth": st["depth"],
                     "per_lane": st["total"], "machine": st["total"] * LANES,
                     "breakdown": st["cells"]})
        print(f"  {top:<17} {variant:<22} all: {st['total']:6d} cells, "
              f"{st['depth']:3d} levels", flush=True)

    # The shifter, on its own: the partitioned barrel shifter is a leaf of its own, and
    # the width-generic row is the one that says what it costs at a runtime width.
    for code, bits in widths:
        st = measure(f"int_shift_w{bits}", "int_shift_fixed", shift_srcs,
                     ["EW", f"3'b{code:03b}"])
        rows.append({"module": "sxrv_int_shift", "variant": "the shifter leaf", "mode": "",
                     "sew": bits, "cells": st["total"], "depth": st["depth"],
                     "per_lane": st["total"], "machine": st["total"] * LANES,
                     "breakdown": st["cells"]})
        print(f"  sxrv_int_shift   {'the shifter leaf':<16} SEW {bits:<3}: {st['total']:6d} "
              f"cells per granule, {st['depth']:3d} levels, "
              f"{st['total']:7d} per lane, {st['total'] * LANES:8d} machine", flush=True)

    st = measure("int_shift_generic", "sxrv_int_shift", shift_srcs)
    rows.append({"module": "sxrv_int_shift", "variant": "the generic leaf", "mode": "",
                 "sew": "all", "cells": st["total"], "depth": st["depth"],
                 "per_lane": st["total"], "machine": st["total"] * LANES,
                 "breakdown": st["cells"]})
    print(f"  sxrv_int_shift   {'the generic leaf':<16} all: {st['total']:6d} cells "
          f"per granule, {st['depth']:3d} levels, "
          f"{st['total']:7d} per lane, {st['total'] * LANES:8d} machine", flush=True)

    RESULTS.mkdir(parents=True, exist_ok=True)
    csv_path = RESULTS / "int_alu_area.csv"
    with csv_path.open("w", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(["module", "variant", "mode", "sew", "cells_per_granule",
                    "logic_levels", "cells_per_lane", "cells_machine"])
        for r in rows:
            w.writerow([r["module"], r["variant"], r["mode"], r["sew"], r["cells"],
                        r["depth"], r["per_lane"], r["machine"]])
    print(f"wrote {csv_path.relative_to(ROOT)}")

    REPORTS.mkdir(parents=True, exist_ok=True)
    md_path = REPORTS / "int_alu_area.md"
    lines = [
        "# The integer datapath leaves, by gate count",
        "",
        "Generated by `ppa/flows/int_alu_area.py` (host yosys, technology-independent mapping).",
        "",
        "| module | variant | SEW | cells per granule | logic levels | cells per lane | cells per machine |",
        "|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        lines.append(f"| {r['module']} | {r['variant']} | {r['sew']} | {r['cells']} | "
                     f"{r['depth']} | {r['per_lane']} | {r['machine']} |")
    lines += [
        "",
        f"A lane has one leaf instance (one ALU, which holds one adder and one shifter) on a",
        f"64-bit granule datapath; it walks its {ELEMS_PER_LANE} granules of storage one per cycle.",
        "The per-lane column is therefore the per-granule count itself, not a multiple of it,",
        f"and the machine-wide column is that times the {LANES} lanes.",
        "",
        "The rows with one SEW are measured through a wrapper that ties the width, so the",
        "synthesis keeps one width's arithmetic. The three rows labelled 'the generic leaf'",
        "(the last three ALU rows) are the width-generic form the lane actually instantiates:",
        "all four widths and the selection between them.",
        "",
        "The logic level is the length of the longest topological path: with generic gates",
        "there is no timing model, but the number of levels a signal crosses is what the",
        "critical path is made of.",
        "",
        "The mapping is generic gates, not a PDK area: the number answers the question of",
        "which adder structure is smaller, and not the question of what the lane costs in",
        "square microns. `ppa/flows/asic_ppa.py` is the flow that answers the second one.",
        "",
    ]
    md_path.write_text("\n".join(lines))
    print(f"wrote {md_path.relative_to(ROOT)}")

    (REPORTS / "int_alu_area.json").write_text(json.dumps(
        [{"module": r["module"], "variant": r["variant"], "mode": r["mode"], "sew": r["sew"],
          "cells_per_granule": r["cells"], "logic_levels": r["depth"],
          "cells_per_lane": r["per_lane"], "cells_machine": r["machine"],
          "breakdown": r["breakdown"]} for r in rows],
        indent=2) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
