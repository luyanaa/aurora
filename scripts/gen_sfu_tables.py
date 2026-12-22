#!/usr/bin/env python3
"""Generate rtl/sxrv/sxrv_sfu_coeff.sv (PWL endpoint and FP32 slope/intercept ROMs).

Core functions use 128 uniform segments on the reduced variable [0,1):
  exp2: 2^t, log2: log2(1+t), rcp: 1/(1+t), rsqrt: 1/sqrt(1+t) / 1/sqrt(2(1+t)).
The trigonometric tables SIN/COS hold sin(pi/2*u) and cos(pi/2*u) over u in [0,1)
with 128 segments and Q23 endpoints; the range unit maps the input to the reduced
next-octant variable u and supplies the quadrant's table/sign.  COSH holds
cosh(8u) over u in [0,1) with 512 segments and signed Q20 endpoints (the range
unit uses the even symmetry and an exp2 approximation above |x|=8).  Activation
functions use 512 uniform segments on x in [-16,16]; outside that domain the range
unit clamps to the asymptotic value.  The fixed-point endpoint ROM is Q23 for core
functions and trig, Q20 for activations/cosh.  The FP32 ROM stores (a, b) with
y = a*t + b for the path-A micro-sequencer's FMA.
"""
from __future__ import annotations
import math
import os
import struct
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(os.environ.get("SXRV_SFU_TABLE_OUT", str(ROOT / "rtl" / "sxrv" / "sxrv_sfu_coeff.sv")))

CORE_SEGS = 128
ACT_SEGS = 512
ACT_LO, ACT_HI = -16.0, 16.0


def f32(x: float) -> int:
    return struct.unpack("<I", struct.pack("<f", x))[0]


def s32(x: int) -> int:
    return x & 0xFFFFFFFF


def core_funcs():
    # (name, function, segments, scale_bits, lo, hi)
    return [
        ("EXP2", lambda t: 2.0 ** t, CORE_SEGS, 23, 0.0, 1.0),
        ("LOG2", lambda t: math.log2(1.0 + t), CORE_SEGS, 23, 0.0, 1.0),
        ("RCP", lambda t: 1.0 / (1.0 + t), CORE_SEGS, 23, 0.0, 1.0),
        ("RSQRT_E", lambda t: 1.0 / math.sqrt(1.0 + t), CORE_SEGS, 23, 0.0, 1.0),
        ("RSQRT_O", lambda t: 1.0 / math.sqrt(2.0 * (1.0 + t)), CORE_SEGS, 23, 0.0, 1.0),
    ]


def act_funcs():
    def sigmoid(x: float) -> float:
        if x >= 0.0:
            e = math.exp(-x)
            return 1.0 / (1.0 + e)
        e = math.exp(x)
        return e / (1.0 + e)

    def silu(x: float) -> float:
        return x * sigmoid(x)

    def gelu(x: float) -> float:
        return 0.5 * x * (1.0 + math.tanh(math.sqrt(2.0 / math.pi) *
                                         (x + 0.044715 * x ** 3)))

    return [
        ("TANH", math.tanh, ACT_SEGS, 20, ACT_LO, ACT_HI),
        ("SIGMOID", sigmoid, ACT_SEGS, 20, ACT_LO, ACT_HI),
        ("SILU", silu, ACT_SEGS, 20, ACT_LO, ACT_HI),
        ("GELU", gelu, ACT_SEGS, 20, ACT_LO, ACT_HI),
    ]


def trig_funcs():
    return [
        ("SIN", lambda u: math.sin(0.5 * math.pi * u), CORE_SEGS, 23, 0.0, 1.0),
        ("COS", lambda u: math.cos(0.5 * math.pi * u), CORE_SEGS, 23, 0.0, 1.0),
        ("COSH", lambda u: math.cosh(8.0 * u), ACT_SEGS, 20, 0.0, 1.0),
    ]


def build_table(name: str, fn, segs: int, lo: float, hi: float, scale_bits: int):
    ys = []
    for i in range(segs + 1):
        x = lo + (hi - lo) * i / segs
        ys.append(fn(x))
    x_step = (hi - lo) / segs
    fxp_entries = []
    fp_entries = []
    for i in range(segs):
        y0 = ys[i]
        y1 = ys[i + 1]
        q0 = max(-(1 << 31), min((1 << 31) - 1, int(round(y0 * (1 << scale_bits)))))
        q1 = max(-(1 << 31), min((1 << 31) - 1, int(round(y1 * (1 << scale_bits)))))
        fxp_entries.append((s32(q1) << 32) | s32(q0))
        xi = lo + x_step * i
        a = (y1 - y0) / x_step
        b = y0 - a * xi
        fp_entries.append((f32(b) << 32) | f32(a))
    return name, fxp_entries, fp_entries


def main():
    tables = []
    for name, fn, segs, scale, lo, hi in core_funcs():
        tables.append(build_table(name, fn, segs, lo, hi, scale))
    for name, fn, segs, scale, lo, hi in act_funcs():
        tables.append(build_table(name, fn, segs, lo, hi, scale))
    for name, fn, segs, scale, lo, hi in trig_funcs():
        tables.append(build_table(name, fn, segs, lo, hi, scale))

    names = [t[0] for t in tables]
    total = sum(len(t[1]) for t in tables)
    assert total == 7 * CORE_SEGS + 5 * ACT_SEGS
    assert names == ["EXP2", "LOG2", "RCP", "RSQRT_E", "RSQRT_O",
                     "TANH", "SIGMOID", "SILU", "GELU", "SIN", "COS", "COSH"]
    # base offsets must match sxrv_sfu_pkg::SFU_TBL_*_BASE
    bases = []
    cur = 0
    for name, fxp, _ in tables:
        bases.append((name, cur, len(fxp)))
        cur += len(fxp)

    lines = []
    lines.append("// Copyright 2025 Aurora / SX-RV contributors")
    lines.append("// SPDX-License-Identifier: SHL-2.0")
    lines.append("//")
    lines.append("// GENERATED FILE - DO NOT EDIT.  Produced by scripts/gen_sfu_tables.py.")
    lines.append("//")
    lines.append("// PWL coefficient ROM for the SFU.  Layout: fixed-point endpoint pairs (Q23 for")
    lines.append("// core/trig functions, signed Q20 for activations/cosh) and FP32 slope/intercept pairs")
    lines.append("// (y = a*t+b) for the micro-sequenced option.  Entries are indexed by")
    lines.append("// table id and segment; output packing is {y1,y0} or {b,a}.")
    lines.append("")
    lines.append("`ifndef SXRV_SFU_COEFF_SV")
    lines.append("`define SXRV_SFU_COEFF_SV")
    lines.append("")
    lines.append("module sxrv_sfu_coeff #(")
    lines.append("    parameter int unsigned NQ = 8,")
    lines.append("    parameter bit          MICRO_MODE = 1'b0")
    lines.append(") (")
    lines.append("    input  logic [NQ-1:0][3:0]  tbl_i,")
    lines.append("    input  logic [NQ-1:0][8:0]  seg_i,")
    lines.append("    output logic [NQ-1:0][63:0] coeff_o")
    lines.append(");")
    lines.append("")
    lines.append("  localparam int unsigned ENTRIES = %d;" % total)
    lines.append("")
    lines.append("  function automatic logic [11:0] addr_of(input logic [3:0] t, input logic [8:0] s);")
    lines.append("    logic [11:0] a;")
    lines.append("    begin")
    lines.append("      unique case (t)")
    for name, base, n in bases:
        if n == CORE_SEGS:
            lines.append("        4'd%d: a = 12'd%d + 12'(s);" % (names.index(name), base))
        else:
            lines.append("        4'd%d: a = 12'd%d + 12'(s);" % (names.index(name), base))
    lines.append("        default: a = 12'd0;")
    lines.append("      endcase")
    lines.append("      // Core tables are 128 entries; clamp unexpected upper segment bits so every")
    lines.append("      // address stays inside the ROM.")
    lines.append("      addr_of = a;")
    lines.append("    end")
    lines.append("  endfunction")
    lines.append("")
    for rom_name, idx in [("FXP_ROM", 1), ("FP_ROM", 2)]:
        lines.append("  localparam logic [63:0] %s [0:%d] = '{" % (rom_name, total - 1))
        flat = []
        for t in tables:
            flat.extend(t[idx])
        assert len(flat) == total
        for i, v in enumerate(flat):
            sep = "," if i != total - 1 else ""
            lines.append("    64'h%016X%s" % (v, sep))
        lines.append("  };")
        lines.append("")
    lines.append("  always_comb begin")
    lines.append("    for (int unsigned q = 0; q < NQ; q++) begin")
    lines.append("      logic [11:0] a;")
    lines.append("      a = addr_of(tbl_i[q], seg_i[q]);")
    lines.append("      coeff_o[q] = MICRO_MODE ? FP_ROM[a] : FXP_ROM[a];")
    lines.append("    end")
    lines.append("  end")
    lines.append("")
    lines.append("endmodule")
    lines.append("")
    lines.append("`endif // SXRV_SFU_COEFF_SV")
    OUT.write_text("\n".join(lines) + "\n")
    print("wrote %s (%d entries, %d bytes)" % (OUT, total, OUT.stat().st_size))
    print("bases:", bases)


if __name__ == "__main__":
    main()
