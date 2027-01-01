#!/usr/bin/env python3
"""ASIC PPA of the SX-RV RTL blocks, measured in the IIC-OSIC-TOOLS container.

Flow per block and PDK:

    read_slang  ->  synth (generic)  ->  dfflibmap  ->  abc -liberty  ->  stat -liberty

Two things about this flow are deliberate and worth knowing before reading the numbers:

* **`read_slang`, not `read_verilog -sv`.** Yosys 0.68's native SystemVerilog frontend
  cannot parse the package functions in `sxrv_pkg.sv`: it rejects `return` inside a
  package function and rejects writes to packed-struct members. The slang frontend in
  the same image parses the file unchanged. That is why the flow names the frontend
  explicitly instead of relying on yosys defaults.
* **The clock is a sanity clock, not the architecture clock.** These PDKs are 130 and
  180 nm; the baseline in `generator/config/baseline.json` is 16/14 nm at 1.41 GHz.
  Area is compared in GE (area / NAND2 area of the same library), which is
  technology-normalised; the clock only fixes the area-versus-speed point.

Usage:
    python3 ppa/flows/asic_ppa.py                # sky130 + gf180 + ihp, all blocks
    python3 ppa/flows/asic_ppa.py --pdk sky130   # one PDK
    python3 ppa/flows/asic_ppa.py --block sxrv_viq --pdk sky130 --delay-ps 2000
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
BUILD = ROOT / "build" / "ppa"
LOGS = ROOT / "ppa" / "logs"
RESULTS = ROOT / "ppa" / "results"

PDKS = {
    "sky130": {
        "lib": "/foss/pdks/sky130A/libs.ref/sky130_fd_sc_hd/lib/sky130_fd_sc_hd__tt_025C_1v80.lib",
        "nand2": "sky130_fd_sc_hd__nand2_1",
        "delay_ps": 5000,          # 200 MHz, a comfortable 130 nm point
        "nand2_um2": 3.7536,
        "local": "sky130.lib",
        "node_um": 0.13,
    },
    "gf180": {
        "lib": "/foss/pdks/gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/lib/"
               "gf180mcu_fd_sc_mcu7t5v0__tt_025C_5v00.lib",
        "nand2": "gf180mcu_fd_sc_mcu7t5v0__nand2_1",
        "delay_ps": 6700,          # 150 MHz
        "nand2_um2": 10.976,
        "local": "gf180.lib",
        "node_um": 0.18,
    },
    "ihp-sg13g2": {
        "lib": "/foss/pdks/ihp-sg13g2/libs.ref/sg13g2_stdcell/lib/sg13g2_stdcell_typ_1p20V_25C.lib",
        "nand2": "sg13g2_nand2_1",
        "delay_ps": 3300,          # 300 MHz
        "nand2_um2": 7.2576,
        "local": "ihp-sg13g2.lib",
        "node_um": 0.13,
    },
}

# top -> (sources, rows in rtl/area/area_budget.csv it should be compared with, caveat).
# The comparison is the *sum* of the listed rows, because a synthesised top can span
# several budget lines (the sequencer is rename + queue + dispatcher). An empty list means
# the budget row covers integration work that this RTL does not contain yet, so no ratio
# is reported rather than a misleading one.
BLOCKS = {
    "sxrv_rat": (["rtl/sxrv/sxrv_rat.sv"], ["sxrv/rename_file"], "exact scope"),
    "sxrv_viq": (["rtl/sxrv/sxrv_viq.sv"], ["sxrv/issue_queue_and_dispatch"],
                 "the queue alone; the budget row covers the queue and its dispatcher, so the ratio is a lower bound"),
    "sxrv_sequencer": (["rtl/sxrv/sxrv_rat.sv", "rtl/sxrv/sxrv_viq.sv",
                        "rtl/sxrv/sxrv_vcsr.sv", "rtl/sxrv/sxrv_sequencer.sv"],
                       ["sxrv/rename_file", "sxrv/issue_queue_and_dispatch"],
                       "the top instantiates rat + viq, so the budget is the sum"),
    # Group-rename slices requested for the LMUL=8 review: one top for the RAT
    # lookup/allocation cone, one for commit/free/flush recovery, and one for the
    # VIQ group-RAW scan plus ready selection with the queue state live.
    "rat_lookup_alloc_wrap": (["rtl/sxrv/sxrv_rat.sv",
                               "verif/formal/rat_lookup_alloc_wrap.sv"], [],
                              "RAT lookup/allocation/remap slice; commit/free/flush tied off"),
    "rat_free_flush_wrap": (["rtl/sxrv/sxrv_rat.sv",
                             "verif/formal/rat_free_flush_wrap.sv"], [],
                            "RAT commit/free/flush recovery slice; lookup/remap tied off"),
    "viq_ready_wrap": (["rtl/sxrv/sxrv_viq.sv",
                        "verif/formal/viq_ready_wrap.sv"], [],
                       "VIQ group-RAW dependency scan and ready selection with dispatch outputs observed"),
    "sxrv_l2tlb": (["rtl/sxrv/sxrv_l2tlb.sv"], ["sxrv/shared_l2tlb"], "exact scope"),
    "sxrv_macrofusion": (["rtl/sxrv/sxrv_macrofusion.sv"], [],
                         "budget row covers the CVA6-side integration, not this matcher"),
    "sxrv_vtype_cache": (["rtl/sxrv/sxrv_vtype_cache.sv"], [],
                         "budget row covers the CVM/queue wiring, not this cache"),
    "sxrv_store_gate": (["rtl/sxrv/sxrv_store_gate.sv"], [],
                        "budget row covers the LSU edit, not this comparator"),
    # The execution side, which the ledger has only ever *modelled* (reports/15 section 15.56).
    #
    # `sxrv_lane` is measurable with its two macros black-boxed (see BLACKBOX_MODULES below):
    # the register file is an SRAM macro on a target node and the FP arithmetic is a vendor
    # cell, so black-boxing them is the honest boundary, and what is measured is the lane's
    # own standard-cell logic.  Two execution-side blocks needed flow work rather than a silent
    # absence:
    #   * `sxrv_vfu` - the vector functional unit, the lane plus the permutation, mask, conversion
    #     and FP8 units - now elaborates: `sxrv_sfu_reduce.sv`'s loops are bounded and the debug
    #     `$error` blocks in `sxrv_cvt.sv` / `sxrv_vfu.sv` are guarded by `ifndef SXRV_SYNTH`.
    #     A full standard-cell mapping is still pending: with the three macro boundaries
    #     (`sxrv_fp_macro`, `sxrv_vrf`, `sxrv_sfu_coeff`) black-boxed it grows past the flow's
    #     one-hour budget in flatten/opt_expr on host memory, so no number is claimed for it here.
    #   * `sxrv_vrf` does elaborate, and the flop array does not map: one lane's 16 KiB of
    #     registers with its read muxes is past what the mapper finishes in a sitting. That is the
    #     same argument the budget row makes in the other direction - a register file wants an
    #     SRAM macro, not flops - and the SRAM-backed `MEM_IMPL=1/2` configurations are measured
    #     with the macro wrappers black-boxed instead.
    # (`sxrv_hblsu` was a third: its ANSI port list referred to localparams declared below it,
    # which Verilator tolerates and slang does not.  The geometry moved into the parameter
    # list, where a port can see it, and the unit is measured below.)
    "sxrv_groupscore": (["rtl/sxrv/sxrv_groupscore.sv"], ["sxrv/lane_datapath_per_lane"],
                        "the element-readiness frontier alone, which is part of the lane-datapath "
                        "row it is compared with, so the ratio is a lower bound"),
    "sxrv_hblsu": (["rtl/sxrv/sxrv_mask_unit.sv", "rtl/sxrv/sxrv_hblsu.sv"], ["sxrv/hblsu"],
                   "exact scope: one unit-stride memory unit, without the AXI interconnect it is "
                   "behind or the second master the machine plans"),
    # Integer-datapath split measurements: ALU with/without the multiplier, multiplier only,
    # fixed-point only, narrowing/widening leaves and the MUL+MAC path.  These are experiment
    # tops; keep the default ADDER_MODE=1 unless --param overrides it.
    "sxrv_int_alu": (["rtl/sxrv/sxrv_int_adder.sv", "rtl/sxrv/sxrv_int_shift.sv",
                      "rtl/sxrv/sxrv_int_mul.sv", "rtl/sxrv/sxrv_int_fixed.sv",
                      "rtl/sxrv/sxrv_int_alu.sv"], [],
                     "composed integer ALU leaf; use --param ADDER_MODE=0/1/2 and INCLUDE_MUL=0/1"),
    "sxrv_int_pipe": (["rtl/sxrv/sxrv_int_adder.sv", "rtl/sxrv/sxrv_int_shift.sv",
                       "rtl/sxrv/sxrv_int_mul.sv", "rtl/sxrv/sxrv_int_mul_csa.sv",
                       "rtl/sxrv/sxrv_int_fixed.sv", "rtl/sxrv/sxrv_int_div.sv",
                       "rtl/sxrv/sxrv_int_pipe.sv"], [],
                      "two-stage pipelined integer ALU used by the lane (stage-1/2 registers; "
                      "MUL_IMPL=0 segmented, 1 shared-CSA)"),
    "sxrv_int_mul": (["rtl/sxrv/sxrv_int_mul.sv"], [], "multiplier leaf only"),
    "sxrv_int_fixed": (["rtl/sxrv/sxrv_int_fixed.sv"], [], "fixed-point leaf only"),
    "sxrv_int_narrow": (["rtl/sxrv/sxrv_int_narrow.sv"], [], "narrowing arithmetic leaf only"),
    "sxrv_int_widen": (["rtl/sxrv/sxrv_int_widen.sv"], [], "widening arithmetic leaf only"),
    "sxrv_int_div": (["rtl/sxrv/sxrv_int_div.sv"], [], "iterative divide/remainder leaf only"),
    "int_mul_mac_wrap": (["rtl/sxrv/sxrv_int_mul.sv", "rtl/sxrv/sxrv_int_adder.sv",
                          "verif/formal/int_mul_mac_wrap.sv"], [],
                         "MUL + MAC composition: multiplier, adder and 2-way select"),
    "int_mul_csa_leaf_wrap": (["rtl/sxrv/sxrv_int_mul_csa.sv",
                               "verif/formal/int_mul_csa_leaf_wrap.sv"], [],
                              "shared-CSA multiplier candidate (full product)"),
    "int_mac_csa_wrap": (["rtl/sxrv/sxrv_int_mul_csa.sv",
                          "verif/formal/int_mac_csa_wrap.sv"], [],
                         "shared-CSA multiply-add candidate (fused tree, low result)"),
    # Implementation-variant sweep: the SFU's two datapath options (path B PWL vs path A
    # micro-sequencer), the shared coefficient ROM, the group-score block and the register
    # file.  SFU_MODE=0/1 selects the lane datapath; REGS overrides the register count.
    "sxrv_sfu_lane": (["rtl/sxrv/sxrv_sfu_lane.sv", "rtl/sxrv/sxrv_sfu_range.sv",
                       "rtl/sxrv/sxrv_sfu_pwl.sv", "rtl/sxrv/sxrv_sfu_pkg.sv"], [],
                      "one lane's SFU datapath: path B's PWL arithmetic or path A's micro-sequencer; "
                      "the shared coefficient ROM and the shared FP macro are outside this top"),
    # The wrapper above picks its implementation with the enum parameter SFU_MODE, which
    # slang cannot override with an integer; the two implementations are separate module
    # names in the same file, so each is measured directly as its own top.
    "sxrv_sfu_lane_pwl": (["rtl/sxrv/sxrv_sfu_lane.sv", "rtl/sxrv/sxrv_sfu_range.sv",
                            "rtl/sxrv/sxrv_sfu_pwl.sv", "rtl/sxrv/sxrv_sfu_pkg.sv"], [],
                           "path B (PWL) of one lane's SFU: the table arithmetic, the range checks "
                           "and the address generation; the shared coefficient ROM and the shared "
                           "FP macro are outside this top"),
    "sxrv_sfu_lane_micro": (["rtl/sxrv/sxrv_sfu_lane.sv", "rtl/sxrv/sxrv_sfu_range.sv",
                              "rtl/sxrv/sxrv_sfu_pwl.sv", "rtl/sxrv/sxrv_sfu_pkg.sv"], [],
                             "path A (micro-sequenced) of one lane's SFU: the sequencer, the range "
                             "checks and the shared-FP-macro interface; the FP macro itself is "
                             "outside this top"),
    "sxrv_sfu_coeff": (["rtl/sxrv/sxrv_sfu_coeff.sv", "rtl/sxrv/sxrv_sfu_pkg.sv"], [],
                       "the shared coefficient ROM, 3456 entries of 64 bit; a memory macro in any "
                       "real implementation"),
    "sxrv_vrf": (["rtl/sxrv/sxrv_vrf.sv", "rtl/sxrv/sxrv_sram.sv"], [],
                 "one lane's register file as standard cells; a real implementation is an SRAM macro"),
    # The matrix unit, for the concurrency estimate: the operand buffers, the tile map, the
    # compute array and the accumulator pool, without the stream engine that feeds it.
    "sxrv_mxu": (["rtl/sxrv/sxrv_mxu.sv", "rtl/sxrv/sxrv_mx_pkg.sv",
                  "rtl/sxrv/sxrv_mx_operand.sv", "rtl/sxrv/sxrv_mx_tilemap.sv",
                  "rtl/sxrv/sxrv_mx_block.sv", "rtl/sxrv/sxrv_mx_pe.sv",
                  "rtl/sxrv/sxrv_mx_acc.sv", "rtl/sxrv/sxrv_mx_acc_pool.sv",
                  "rtl/sxrv/sxrv_mx_group.sv", "rtl/sxrv/sxrv_mx_bridge.sv",
                  "rtl/sxrv/sxrv_pkg.sv"], [],
                 "the matrix unit: the operand buffers, the tile map, the compute array and the "
                 "accumulator pool, without the DMA engine that feeds it; mapped with the explicit "
                 "no-share/fast-ABC flow (FAST_ABC_BLOCKS)"),
    # One lane's datapath, which could not be mapped before, for two reasons that are both facts
    # about a target node rather than about this flow:
    #   * `sxrv_fp_macro` is the behavioural FP model, written on `real`, which slang refuses to
    #     elaborate.  On a target node the FP arithmetic is a vendor cell, so it is mapped here
    #     as a black box and the lane's own logic is what is measured.
    #   * `sxrv_vrf` is 128 kbit of registers per lane with its decoders and output muxing, and
    #     ABC does not finish it.  On a target node the register file is an SRAM macro, so it is
    #     mapped here as a black box for the same reason.
    # `sxrv_sfu_coeff` - the 3456 x 64-bit coefficient ROM - is instantiated by `sxrv_vfu`, not
    # by the lane, so it does not appear in this block's scope.
    "sxrv_lane": (["rtl/sxrv/sxrv_lane.sv", "rtl/sxrv/sxrv_vrf.sv",
                   "rtl/sxrv/sxrv_sram.sv",
                   "rtl/sxrv/sxrv_groupscore.sv", "rtl/sxrv/sxrv_elem_policy.sv",
                   "rtl/sxrv/sxrv_sfu_pkg.sv", "rtl/sxrv/sxrv_sfu_lane.sv",
                   "rtl/sxrv/sxrv_sfu_range.sv", "rtl/sxrv/sxrv_sfu_pwl.sv",
                   "rtl/sxrv/sxrv_int_pipe.sv", "rtl/sxrv/sxrv_int_adder.sv",
                   "rtl/sxrv/sxrv_int_alu.sv", "rtl/sxrv/sxrv_int_shift.sv",
                   "rtl/sxrv/sxrv_int_mul.sv", "rtl/sxrv/sxrv_int_mul_csa.sv",
                   "rtl/sxrv/sxrv_int_fixed.sv", "rtl/sxrv/sxrv_int_div.sv",
                   "rtl/sxrv/sxrv_int_narrow.sv", "rtl/sxrv/sxrv_int_widen.sv",
                   "rtl/sxrv/sxrv_fp_macro.sv"], [],
                  "one lane's datapath: the integer pipe, the SFU lane and the FP interface, "
                  "with the register file and the FP arithmetic black-boxed as macros"),
}

# The parts of a top that are macros on a target node and are therefore mapped as black boxes
# here.  The stub is generated from the real module's header at run time, so the port list can
# never drift away from the RTL it stands in for.
BLACKBOX_MODULES = {
    "sxrv_lane": ["sxrv_fp_macro", "sxrv_vrf"],
    # The register file's SRAM-bank configurations (`MEM_IMPL` = 1 or 2) instantiate the
    # bank wrappers; they are compiled macros on a target node, so the std-cell mapping
    # keeps the real interface and excludes the array.  Macro area is added separately
    # from the target library (reports/21 section 21.62).
    "sxrv_vrf": ["sxrv_sram_1rw", "sxrv_sram_1r1w"],
}

# Blocks whose size makes yosys `synth`'s SAT-based `share` pass and default ABC run
# exceed the flow's wall-clock limit.  They use the explicit pass list from `synth` with
# `share` omitted, and the fast ABC script (`&dch`/`&nf`) instead of the default script;
# the mapped cell count and FF area are the same obligations as every other block.
FAST_ABC_BLOCKS = {"sxrv_mxu"}

STAT_AREA = re.compile(r"Chip area for module '\\?(\w+)':\s+([0-9.]+)")
# yosys stat -liberty prints "   <count>   <area>   <cell>" per type, area in scientific
# notation. Parse all three so the CSV can carry the flop share rather than just area.
CELL_LINE = re.compile(r"^\s+(\d+)\s+[0-9.]+E?[+\-]?\d*\s+([A-Za-z_][\w$]*)\s*$")


def resolve_toolchain(requested: str) -> str:
    """auto -> host when ~/oss-cad-suite is present, else docker."""
    if requested in ("host", "docker"):
        return requested
    suite = pathlib.Path(os.environ.get("SXRV_OSS_CAD_SUITE",
                                        pathlib.Path.home() / "oss-cad-suite"))
    return "host" if (suite / "bin" / "yosys").exists() else "docker"


def lib_path(pdk: dict, toolchain: str) -> str:
    """Liberty path as seen by the toolchain: local copy for host, /foss for docker.

    The container's IIC image ships its Liberty files compressed (`*.lib.gz`) while the
    PDK table names plain `.lib` paths, so the path in the table does not exist inside
    the image any more.  The repository's own extracted copy under `build/pdk` is the
    same library, and the repository is mounted at `/work` in the container, so the
    container path of that copy is used when it is present; otherwise the table's path
    is kept, which is what an image with uncompressed libraries wants.
    """
    if toolchain == "host":
        return str(ROOT / "build" / "pdk" / pdk["local"])
    local = ROOT / "build" / "pdk" / pdk["local"]
    if local.exists():
        return "/work/" + str(local.relative_to(ROOT))
    return pdk["lib"]


def module_header(path: pathlib.Path, name: str) -> str:
    """The module declaration of `name` in `path`: parameters and port list, no body."""
    text = path.read_text()
    m = re.search(rf"^module\s+{re.escape(name)}\b", text, re.M)
    if not m:
        raise SystemExit(f"asic_ppa: no module {name} in {path}")
    end = re.search(r"^\);", text[m.start():], re.M)
    if not end:
        raise SystemExit(f"asic_ppa: cannot find the end of {name}'s port list in {path}")
    return text[m.start(): m.start() + end.end()]


def write_blackbox_stubs(mods: list[str], sources: list[str], out_dir: pathlib.Path
                         ) -> tuple[pathlib.Path, list[str]]:
    """Write a black-box stub for each module and drop its real file from the read.

    A stub carries the real module's header - the parameters and the port list - and
    nothing else, and it is marked `blackbox`, so the elaborator instantiates it as an
    opaque cell with the real interface.  The real file is dropped from the read because
    the elaborator takes one definition of a module and the stub has to be that one; the
    header is copied from the real file at run time, so the port list cannot drift away
    from the RTL the stub stands in for.
    """
    out_dir.mkdir(parents=True, exist_ok=True)
    dropped: list[str] = []
    for name in mods:
        owner = None
        for src in sources:
            if re.search(rf"^module\s+{re.escape(name)}\b", (ROOT / src).read_text(), re.M):
                owner = src
                break
        if owner is None:
            raise SystemExit(f"asic_ppa: no source in this block defines {name}")
        (out_dir / f"{name}.sv").write_text(
            f"// Generated by ppa/flows/asic_ppa.py: a black-box stand-in for {name},\n"
            f"// taken from {owner}'s header so the port list cannot drift.\n"
            "(* blackbox *)\n" + module_header(ROOT / owner, name) + "\nendmodule\n")
        dropped.append(owner)
    return out_dir, [s for s in sources if s not in dropped]


def yosys_script(top: str, sources: list[str], pdk: dict, delay_ps: int,
                 toolchain: str = "docker", params: list[str] | None = None,
                 netlist_dir: str = "build/ppa", libdir: str | None = None) -> str:
    reads = " ".join(sources)
    # -G overrides a module parameter for the measurement, which is how a structural question - how
    # much of the frontier is its query count, how much of the memory unit is its beat buffer - gets
    # an area answer without editing the RTL. A run with overrides is an experiment and says so in
    # the report; the committed CSV keeps the default-geometry rows.
    g = "".join(f" -G {p}" for p in (params or []) if p)
    lib = lib_path(pdk, toolchain)
    # A block with black-boxed parts is read with `--libdir`: the elaborator looks there for
    # the modules it cannot find in the block's own sources, and finds the stub.
    ld = f" --libdir {libdir}" if libdir else ""
    # The netlist is named after the point it belongs to, so two parameter points of the same
    # block do not overwrite each other's netlist: the geometry sweep measures PHYS=64..192 of
    # one block, and the timing flow maps the same points again.
    tag = ""
    if params:
        tag = "_" + "_".join(p.replace("=", "") for p in params if p)
    read_block = [
        # --allow-use-before-declare: three files in the RTL declare an identifier below its first
        # use, which Verilator accepts and SystemVerilog does not. Two of them (the lane and the FP
        # macro) were cheap to fix and were fixed; the memory unit's are fifteen state signals
        # declared next to the logic that owns them, and rewriting that layout to satisfy a linter
        # is a bigger change than this measurement needs. The relaxation is stated here rather than
        # hidden, and it is the only one the flow uses.
        f"read_slang{ld} --allow-use-before-declare --unroll-limit=100000 -DSXRV_SYNTH -Irtl/sxrv{g} --top {top} "
        f"rtl/sxrv/sxrv_pkg.sv rtl/sxrv/sxrv_int_pkg.sv "
        f"{reads}",
        f"hierarchy -top {top}",
    ]
    tail = [
        f"dfflibmap -liberty {lib}",
    ]
    if top in FAST_ABC_BLOCKS:
        # `synth`'s `share` pass is SAT-based and does not finish on these tops; the pass
        # list below is `synth`'s own sequence with `share` omitted, and ABC uses the
        # structural script instead of the delay-driven default.  `memory_map` follows
        # `memory -nomap` the same way `synth` orders them.
        body = [
            "proc", "flatten", "opt_expr", "opt_clean", "opt -nodffe -nosdff", "fsm", "opt",
            "wreduce", "peepopt", "opt_clean", "alumacc", "opt", "memory -nomap", "opt_clean",
            "opt -fast -full", "memory_map", "opt -full", "techmap -map +/techmap.v", "opt -fast",
        ]
        tail = [
            f"dfflibmap -liberty {lib}",
            f"abc -liberty {lib} -D {delay_ps} -script \"+strash; &get -n; &dch -f; &nf {{D}}; &put\"",
        ]
    else:
        body = [f"synth -top {top} -flatten", "memory_map"]
        tail.append(f"abc -liberty {lib} -D {delay_ps}")
    return "\n".join(read_block + body + tail + [
        "setundef -zero",
        "opt_clean -purge",
        f"stat -liberty {lib}",
        f"write_verilog -noattr -noexpr {netlist_dir}/{netlist_name(top, params, pdk)}",
        "",
    ])


def param_tag(param: str | list[str] | None) -> str:
    """Filename suffix for a parameter point: `PHYS=128` -> `PHYS128`; a list is joined."""
    if not param:
        return ""
    items = [param] if isinstance(param, str) else list(param)
    return "_".join(p.replace("=", "") for p in items if p)


def param_key(param: str | list[str] | None) -> str:
    """Sidecar value of a parameter point; a list is stored comma-separated."""
    if not param:
        return ""
    items = [param] if isinstance(param, str) else list(param)
    return ",".join(p for p in items if p)


def netlist_name(top: str, param: str | list[str] | None, pdk: dict | str) -> str:
    """The file name of the mapped netlist for one (block, parameter, PDK) point.

    Both the area flow and the timing flow need to agree on this, and both need the
    parameter point in the name: one block is mapped at several geometries, and the
    netlists of two points of the same block would otherwise overwrite each other.
    """
    if isinstance(pdk, str):
        pdk = PDKS[pdk]
    tag = param_tag(param)
    tag = ("_" + tag) if tag else ""
    lib = pdk["nand2"].split("__")[0]
    return f"{top}{tag}_{lib}.v"


def rtl_commit() -> str:
    """The commit the RTL is at, with a `-dirty` marker when it is not.

    The netlist of a point is only evidence for that point if the RTL it was mapped
    from is the RTL the report is about.  The marker is what the timing flow's
    `--reuse` checks before it takes a netlist that already exists instead of
    mapping the point again.
    """
    try:
        head = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True,
                               text=True, check=False).stdout.strip()
        dirty = subprocess.run(["git", "status", "--porcelain", "rtl/"], cwd=ROOT,
                               capture_output=True, text=True, check=False).stdout.strip()
    except OSError:
        return "unknown"
    return f"{head}-dirty" if dirty else head


def write_point_meta(netlist: pathlib.Path, block: str, pdk: str, param: str | None,
                     cells: int, dff_cells: int, area_um2: float, toolchain: str) -> None:
    """Record beside a netlist which point it is the netlist of.

    Without this, a netlist on disk is a filename and a guess: the same block at two
    parameter points has two files, but a file left over from an earlier run of a
    different flow says nothing about which point it holds.  The sidecar answers the
    question the timing flow needs - "is this netlist the one for this point, mapped
    from this RTL?" - with data rather than with a convention.
    """
    meta = {
        "block": block,
        "pdk": pdk,
        "param": param or "",
        "cells": cells,
        "dff_cells": dff_cells,
        "area_um2": area_um2,
        "toolchain": toolchain,
        "rtl_commit": rtl_commit(),
    }
    netlist.with_suffix(netlist.suffix + ".point.json").write_text(json.dumps(meta, indent=2) + "\n")


def read_point_meta(netlist: pathlib.Path) -> dict | None:
    """The sidecar of a netlist, or None when it has none."""
    path = netlist.with_suffix(netlist.suffix + ".point.json")
    if not path.exists():
        return None
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def nand2_area(pdk: dict, measure: bool = True, toolchain: str = "docker") -> float:
    """Area of the library's NAND2, read out of the Liberty the mapping used.

    Delegated to `ppa/tools/library_area.py` inside the container: Liberty quoting and
    indentation vary per PDK, and a range-based shell extraction fails silently.
    """
    if not measure and pdk.get("nand2_um2"):
        return pdk["nand2_um2"]
    if toolchain == "host":
        out = subprocess.run(
            [sys.executable, str(ROOT / "ppa/tools/library_area.py"),
             lib_path(pdk, "host"), pdk["nand2"]],
            capture_output=True, text=True).stdout.strip()
    else:
        out = run_in_container(
            f"python3 ppa/tools/library_area.py {lib_path(pdk, toolchain)} {pdk['nand2']}",
            check=False)
    m = re.search(r"^([0-9]+\.[0-9]+)\s*$", out, re.M)
    if m:
        return float(m.group(1))
    raise SystemExit(f"cannot find area of {pdk['nand2']} in {pdk['lib']}")


def run_in_container(cmd: str, check: bool = True, toolchain: str = "docker") -> str:
    backend = "host" if toolchain == "host" else "iic"
    proc = subprocess.run(
        [str(ROOT / "ppa/tools/run.sh"), backend, cmd],
        cwd=ROOT, capture_output=True, text=True)
    if check and proc.returncode != 0:
        sys.stderr.write(proc.stdout[-3000:] + proc.stderr[-3000:])
        raise SystemExit(f"container command failed: {cmd}")
    text = proc.stdout + proc.stderr
    # The IIC image prints a PATH/PYTHONPATH banner on every login shell; it carries
    # version strings that look like numbers ("python3.12") and confuses naive parsing.
    return "\n".join(l for l in text.splitlines() if not l.startswith("[INFO]"))


def parse_stat(text: str) -> dict:
    cells = dff = 0
    for line in text.splitlines():
        m = CELL_LINE.match(line)
        if not m:
            continue
        n, name = int(m.group(1)), m.group(2)
        # yosys's cell table is preceded by a summary line ("17653 1.11E+05 cells")
        # that has the same shape as a cell row.  It is a total, not a cell type,
        # and counting it doubled the cell count of every row this flow has ever
        # written.
        if name == "cells":
            continue
        cells += n
        if re.search(r"(df|dlat|latch)", name):   # dfxtp, edfxtp, dfrtp, dlxtp, ...
            dff += n
    m = STAT_AREA.search(text)
    area = float(m.group(2)) if m else 0.0
    return {"cells": cells, "dff_cells": dff, "area_um2": area}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--pdk", action="append", choices=sorted(PDKS))
    ap.add_argument("--block", action="append", choices=sorted(BLOCKS))
    ap.add_argument("--delay-ps", type=int, default=None, help="override the ABC target")
    ap.add_argument("--param", action="append", metavar="NAME=VALUE",
                    help="override a module parameter for this measurement (repeatable)")
    ap.add_argument("--toolchain", default="auto", choices=["auto", "host", "docker"],
                    help="yosys backend: oss-cad-suite on the host, or the IIC container")
    ap.add_argument("--from-logs", action="store_true",
                    help="re-parse ppa/logs/asic_* instead of re-synthesising")
    ap.add_argument("--no-merge", action="store_true",
                    help="do not write this run's rows into results/asic_ppa.csv (use with --param: an "
                         "override is an experiment, and the committed CSV keeps the default geometry)")
    ap.add_argument("--log-dir", metavar="PATH", default=None,
                    help="where the per-point logs go (default ppa/logs). A run that measures the "
                         "same block and parameter as an earlier one overwrites that run's log, so "
                         "a second flow that needs the first one's log has to write somewhere else")
    ap.add_argument("--csv", metavar="PATH", default=None,
                    help="write this run's rows to PATH as a CSV with the parameter overrides in a "
                         "'param' column. A geometry sweep has one row per parameter point, and the "
                         "committed results/asic_ppa.csv keeps one row per block and PDK, so the "
                         "experiment rows go to their own file")
    ap.add_argument("--netlist-dir", metavar="PATH", default="build/ppa",
                    help="where the mapped netlist goes (default build/ppa). Two flows that map the "
                         "same block at the same time write the same file name, so a flow that runs "
                         "beside another one gives itself its own directory")
    args = ap.parse_args(argv)

    toolchain = resolve_toolchain(args.toolchain)
    if toolchain == "host" and not (ROOT / "build" / "pdk" / "sky130.lib").exists():
        raise SystemExit("host toolchain needs thePDK Liberty files: run "
                         "ppa/tools/fetch_pdks.sh first")
    pdks = args.pdk or list(PDKS)
    blocks = args.block or list(BLOCKS)
    BUILD.mkdir(parents=True, exist_ok=True)
    log_dir = pathlib.Path(args.log_dir) if args.log_dir else LOGS
    log_dir.mkdir(parents=True, exist_ok=True)
    RESULTS.mkdir(parents=True, exist_ok=True)

    rows = []
    for pname in pdks:
        pdk = dict(PDKS[pname])
        delay = args.delay_ps or pdk["delay_ps"]
        n2 = nand2_area(pdk, measure=not args.from_logs, toolchain=toolchain)
        print(f"{pname}: NAND2 = {n2:.4f} µm², ABC target {delay} ps", flush=True)
        for top in blocks:
            sources, budget_rows, caveat = BLOCKS[top]
            if top == "sxrv_vrf" and args.param:
                impl = next((p.split("=", 1)[1] for p in args.param
                             if p.startswith("MEM_IMPL=")), None)
                if impl in ("1", "2"):
                    caveat = ("SRAM banks black-boxed: the row is the standard-cell "
                              "arbitration/decode/byte-strobe logic only; the macro area is "
                              "reported separately (reports/21 section 21.62)")
            budget_row = "+".join(budget_rows)
            # A block whose parts are macros on a target node is measured with those parts
            # blackboxed: the stub is generated from the real module's header and the real
            # file is dropped from the read, so the elaborated design has the macro's real
            # interface and nothing of its interior.
            libdir = None
            if top in BLACKBOX_MODULES:
                stub_dir, sources = write_blackbox_stubs(BLACKBOX_MODULES[top], sources,
                                                          BUILD / "stubs")
                libdir = str(stub_dir.relative_to(ROOT))
            # Parameter overrides are experiments: give each one its own script and log so
            # multiple candidate mappings can run side by side without overwriting evidence.
            tag = ""
            if args.param:
                tag = "_" + "_".join(p.replace("=", "") for p in args.param)
            log = log_dir / f"asic_{pname}_{top}{tag}.{toolchain}.log"
            if args.from_logs:
                if not log.exists():
                    print(f"  {top}: no log for {pname}; skipped", flush=True)
                    continue
                out = log.read_text()
            else:
                script = BUILD / f"{top}{tag}_{pname}.ys"
                script.write_text(yosys_script(top, sources, pdk, delay, toolchain, args.param,
                                              str(args.netlist_dir), libdir))
                out = run_in_container(
                    f"yosys -s {script.relative_to(ROOT)} 2>&1 | tee {log.relative_to(ROOT)}",
                    check=False, toolchain=toolchain)
            st = parse_stat(out)
            if st["area_um2"] == 0.0:
                print(f"  {top}: FAILED (see {log.relative_to(ROOT)})", flush=True)
                rows.append({"block": top, "pdk": pname, "clock_mhz": round(1e6 / delay, 1),
                             "cells": 0, "dff_cells": 0, "area_um2": 0.0, "nand2_um2": n2,
                             "ge": 0, "kge": 0.0, "tool": toolchain,
                                 "budget_row": budget_row, "caveat": caveat,
                             "status": "failed"})
                continue
            ge = st["area_um2"] / n2          # GE = area / area of one NAND2
            kge = ge / 1000.0
            print(f"  {top}: {st['cells']} cells, {st['dff_cells']} FF, "
                  f"{st['area_um2']:.1f} µm² = {ge:.0f} GE = {kge:.1f} kGE", flush=True)
            # The netlist of this point, with a sidecar that says which point it is.
            netlist = pathlib.Path(args.netlist_dir) / netlist_name(
                top, args.param, pdk)
            if netlist.exists():
                write_point_meta(netlist, top, pname, param_key(args.param),
                                 st["cells"], st["dff_cells"], st["area_um2"], toolchain)
            rows.append({"block": top, "pdk": pname, "clock_mhz": round(1e6 / delay, 1),
                         "cells": st["cells"], "dff_cells": st["dff_cells"],
                         "area_um2": round(st["area_um2"], 1), "nand2_um2": n2,
                         "ge": round(ge), "kge": round(kge, 1), "tool": toolchain,
                         "budget_row": budget_row, "caveat": caveat,
                         "status": "ok"})

    if args.csv:
        # The experiment rows: one row per (block, PDK, parameter) point, with the
        # parameter override as its own column so a sweep is one file rather than
        # one file per point.
        path = pathlib.Path(args.csv)
        path.parent.mkdir(parents=True, exist_ok=True)
        fields = ["block", "pdk", "param", "clock_mhz", "cells", "dff_cells", "area_um2",
                  "nand2_um2", "ge", "kge", "tool", "budget_row", "caveat", "status"]
        with path.open("w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=fields)
            w.writeheader()
            for r in rows:
                w.writerow({**r, "param": ";".join(args.param or [])})
        print(f"wrote {path}")
    if args.no_merge:
        print("--no-merge: results/asic_ppa.csv left untouched")
        bad = [r for r in rows if r["status"] != "ok"]
        return 1 if bad else 0
    out_csv = RESULTS / "asic_ppa.csv"
    merged: dict[tuple[str, str, str], dict] = {}
    if out_csv.exists():
        with out_csv.open() as fh:
            for row in csv.DictReader(fh):
                key = (row["block"], row["pdk"], row.get("tool") or "docker")
                row["tool"] = key[2]
                merged[key] = row
    for row in rows:                       # a fresh run replaces its own rows
        merged[(row["block"], row["pdk"], row["tool"])] = {k: str(v) for k, v in row.items()}
    ordered = [merged[k] for k in sorted(merged)]
    with out_csv.open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(ordered)
    print(f"wrote {out_csv.relative_to(ROOT)}")
    bad = [r for r in rows if r["status"] != "ok"]
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
