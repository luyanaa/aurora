#!/usr/bin/env python3
"""Generate directed + sampled FP32 golden vectors for the SFU math bench."""
from __future__ import annotations
import math, os, random, struct
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(os.environ.get("SXRV_SFU_VECTOR_OUT", str(ROOT / "verif" / "sfu_vectors.svh")))

OPS = {
    0: "EXP", 1: "EXP2", 2: "LOG2", 3: "RCP", 4: "RSQRT",
    5: "SIN", 6: "COS", 7: "TANH", 8: "COSH",
    9: "SIGMOID", 10: "SILU", 11: "GELU",
}

def f32bits(x: float) -> int:
    if math.isnan(x):
        return 0x7FC00000
    if math.isinf(x):
        return 0xFF800000 if x < 0 else 0x7F800000
    return struct.unpack("<I", struct.pack("<f", x))[0]

def bits_to_f32(b: int) -> float:
    return struct.unpack("<f", struct.pack("<I", b & 0xFFFFFFFF))[0]

def sigmoid(x: float) -> float:
    if x >= 0.0:
        e = math.exp(-x)
        return 1.0 / (1.0 + e)
    e = math.exp(x)
    return e / (1.0 + e)

def gelu(x: float) -> float:
    return 0.5 * x * (1.0 + math.tanh(math.sqrt(2.0 / math.pi) * (x + 0.044715 * x ** 3)))

FUN = {
    "EXP": lambda x: math.exp(x),
    "EXP2": lambda x: 2.0 ** x,
    "LOG2": lambda x: math.log2(x) if x > 0 else float("-inf"),
    "RCP": lambda x: 1.0 / x if x != 0 else math.copysign(math.inf, x),
    "RSQRT": lambda x: 1.0 / math.sqrt(x) if x > 0 else (float("nan") if x < 0 else math.copysign(math.inf, x)),
    "SIN": math.sin,
    "COS": math.cos,
    "COSH": math.cosh,
    "TANH": math.tanh,
    "SIGMOID": sigmoid,
    "SILU": lambda x: x * sigmoid(x),
    "GELU": gelu,
}
# Ordered tuples, not sets: Python randomises set iteration per process, which
# would make the generated vector file and its row count non-deterministic.
ACT = ("TANH", "SIGMOID", "SILU", "GELU")
CORE = ("EXP", "EXP2", "LOG2", "RCP", "RSQRT")

# flags bits {NV,DZ,OF,UF,NX}
FL_NX, FL_UF, FL_OF, FL_DZ, FL_NV = 1 << 0, 1 << 1, 1 << 2, 1 << 3, 1 << 4

vectors = []

def add(opname, xbits, exact, refbits, flags=None, mask=0x1F, bound_kind=None):
    op = [k for k, v in OPS.items() if v == opname][0]
    vectors.append((op, xbits & 0xFFFFFFFF, 1 if exact else 0, refbits & 0xFFFFFFFF,
                    (flags or 0) & 0x1F, mask & 0x1F))

def add_bound(opname, x):
    xb = f32bits(x)
    # use exact input bits (round-trip x to f32 first)
    xv = bits_to_f32(xb)
    y = FUN[opname](xv)
    if math.isnan(y) or math.isinf(y):
        return False
    yb = f32bits(y)
    yv = bits_to_f32(yb)
    if not math.isfinite(yv):
        return False
    # RTL will special-case overflow/underflow to the contract boundaries; only
    # keep bound rows whose mathematical result is a normal FP32 (or modest).
    if abs(y) >= 3.4e38 or (abs(y) != 0.0 and abs(y) < 1.1754944e-38):
        return False
    # Exceptional small domain cases whose reference is exact-ish but table path
    # may special-case: keep bound rows away from special thresholds and zero.
    if opname in ACT and (xv >= 16.0 or xv <= -16.0):
        return False
    if opname == "EXP2" and (xv >= 128.0 or xv < -126.0):
        return False
    if opname == "EXP" and (xv >= 88.0 or xv < -87.0):
        return False
    if opname in ("SIN", "COS") and abs(xv) >= 256.0:
        return False
    if opname == "COSH" and (xv >= 89.0 or xv <= -89.0):
        return False
    add(opname, xb, False, yb, flags=FL_NX, mask=0x1F)
    return True

# Directed + sampled bound rows
rng = random.Random(0x5F0C0DE)
for opname in CORE:
    xs = []
    if opname in ("EXP2", "EXP"):
        xs = [-100.0, -80.0, -16.0, -5.5, -1.0, -0.5, -0.25, 0.0, 0.25, 0.5, 1.0, 2.0, 8.0, 16.0, 64.0]
        if opname == "EXP2":
            xs += [-125.0, -64.5, -10.25, 10.5, 126.0, 127.5]
        else:
            xs += [-87.0, -50.25, 10.5, 40.0, 80.5, 87.5]
        for _ in range(120):
            xs.append(rng.uniform(-87.0, 88.0) if opname == "EXP" else rng.uniform(-126.0, 127.0))
    elif opname == "LOG2":
        xs = [0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 3.0, 4.0, 10.0, 1e6, 1e-6]
        for _ in range(140):
            e = rng.uniform(-126, 127)
            m = rng.uniform(1.0, 2.0)
            xs.append(math.ldexp(m, int(round(e))))
    elif opname == "RCP":
        xs = [0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 4.0, 16.0, 1e6, -1.0, -3.0, -10.0]
        for _ in range(140):
            e = rng.uniform(-126, 127)
            m = rng.uniform(1.0, 2.0)
            x = math.ldexp(m, int(round(e)))
            xs.append(-x if rng.random() < 0.5 else x)
    elif opname == "RSQRT":
        xs = [1.0, 2.0, 4.0, 1.5, 3.0, 0.5, 0.25, 1e6, 1e-6]
        for _ in range(140):
            e = rng.uniform(-126, 127)
            m = rng.uniform(1.0, 2.0)
            xs.append(math.ldexp(m, int(round(e))))
    for x in xs:
        add_bound(opname, x)

for opname in ACT:
    xs = [-15.9, -15.5, -12.0, -8.0, -4.0, -2.0, -1.0, -0.5, -0.03, 0.0,
          0.03, 0.5, 1.0, 2.0, 4.0, 8.0, 12.0, 15.5, 15.9]
    for _ in range(180):
        xs.append(rng.uniform(-15.9, 15.9))
    for x in xs:
        add_bound(opname, x)

# Trigonometric and hyperbolic bound rows
for opname in ("SIN", "COS"):
    xs = [-250.0, -200.0, -128.0, -100.0, -10.0, -math.pi, -math.pi/2, -1.0,
          -0.5, -1e-3, 0.0, 1e-3, 0.5, 1.0, math.pi/2, math.pi, 10.0, 100.0,
          128.0, 200.0, 250.0]
    for _ in range(180):
        xs.append(rng.uniform(-250.0, 250.0))
    for x in xs:
        add_bound(opname, x)
    # a few values close to quadrant boundaries to exercise the reduction
    for q in range(-80, 81):
        add_bound(opname, q * math.pi / 2 + 1e-5 if q % 2 else q * math.pi / 2 - 1e-5)

xs = [-40.0, -20.0, -12.0, -9.0, -8.5, -8.0, -7.99, -4.0, -1.0, -0.1,
      0.0, 0.1, 1.0, 4.0, 7.99, 8.0, 8.5, 9.0, 12.0, 20.0, 40.0, 80.0]
for _ in range(180):
    xs.append(rng.uniform(-80.0, 80.0))
for x in xs:
    add_bound("COSH", x)

# Exact special rows
def add_special(opname, xbits, refbits, flags):
    add(opname, xbits, True, refbits, flags=flags, mask=0x1F)

PINF, NINF, QNAN = 0x7F800000, 0xFF800000, 0x7FC00000
PZERO, NZERO, ONE, NONE = 0x00000000, 0x80000000, 0x3F800000, 0xBF800000
SUBN = 0x00000001
SUBNN = 0x80000001

for op in ("EXP", "EXP2"):
    add_special(op, PINF, PINF, 0)
    add_special(op, NINF, PZERO, 0)
    add_special(op, QNAN, QNAN, 0)
    add_special(op, PZERO, ONE, 0)
    add_special(op, NZERO, ONE, 0)
    add_special(op, SUBN, ONE, FL_NX)  # subnormal input FTZ -> 0 -> 1
# overflow/underflow thresholds
add_special("EXP2", f32bits(128.0), PINF, FL_OF | FL_NX)
add_special("EXP2", f32bits(-127.0), PZERO, FL_UF | FL_NX)
add_special("EXP", f32bits(128.0), PINF, FL_OF | FL_NX)
add_special("EXP", f32bits(-128.0), PZERO, FL_UF | FL_NX)
add_special("LOG2", PZERO, NINF, FL_DZ)
add_special("LOG2", NZERO, NINF, FL_DZ)
add_special("LOG2", PINF, PINF, 0)
add_special("LOG2", NINF, QNAN, FL_NV)
add_special("LOG2", f32bits(-2.0), QNAN, FL_NV)
add_special("LOG2", QNAN, QNAN, 0)
add_special("LOG2", SUBN, NINF, FL_DZ | FL_NX)
add_special("RCP", PZERO, PINF, FL_DZ)
add_special("RCP", NZERO, NINF, FL_DZ)
add_special("RCP", PINF, PZERO, 0)
add_special("RCP", NINF, NZERO, 0)
add_special("RCP", QNAN, QNAN, 0)
add_special("RCP", SUBN, PINF, FL_DZ | FL_NX)
add_special("RSQRT", PZERO, PINF, FL_DZ)
add_special("RSQRT", NZERO, NINF, FL_DZ)
add_special("RSQRT", PINF, PZERO, 0)
add_special("RSQRT", NINF, QNAN, FL_NV)
add_special("RSQRT", f32bits(-1.0), QNAN, FL_NV)
add_special("RSQRT", QNAN, QNAN, 0)
add_special("RSQRT", SUBN, PINF, FL_DZ | FL_NX)
# activations special rows
for op in ACT:
    add_special(op, QNAN, QNAN, 0)
    add_special(op, PINF, PINF if op in ("SILU", "GELU") else ONE, 0)
    if op == "TANH":
        add_special(op, NINF, NONE, 0)
        add_special(op, PZERO, PZERO, 0)
        add_special(op, NZERO, NZERO, 0)
    elif op == "SIGMOID":
        add_special(op, NINF, PZERO, 0)
        add_special(op, PZERO, 0x3F000000, 0)
        add_special(op, NZERO, 0x3F000000, 0)
    else:
        add_special(op, NINF, PZERO, 0)
        add_special(op, PZERO, PZERO, 0)
        add_special(op, NZERO, NZERO, 0)
    add_special(op, f32bits(16.0), f32bits(16.0) if op in ("SILU", "GELU") else ONE, 0)
    add_special(op, f32bits(-16.0), PZERO if op != "TANH" else NONE, 0)

# trig / cosh special rows
for op in ("SIN", "COS"):
    if op == "SIN":
        add_special(op, PZERO, PZERO, 0)
        add_special(op, NZERO, NZERO, 0)
        add_special(op, SUBN, PZERO, FL_NX)
        add_special(op, SUBNN, NZERO, FL_NX)
    else:
        add_special(op, PZERO, ONE, 0)
        add_special(op, NZERO, ONE, 0)
        add_special(op, SUBN, ONE, FL_NX)
        add_special(op, SUBNN, ONE, FL_NX)
    add_special(op, PINF, QNAN, FL_NV)
    add_special(op, NINF, QNAN, FL_NV)
    add_special(op, QNAN, QNAN, 0)
    add_special(op, f32bits(256.0), QNAN, FL_NV)
    add_special(op, f32bits(-256.0), QNAN, FL_NV)
add_special("COSH", PZERO, ONE, 0)
add_special("COSH", NZERO, ONE, 0)
add_special("COSH", PINF, PINF, 0)
add_special("COSH", NINF, PINF, 0)
add_special("COSH", QNAN, QNAN, 0)
add_special("COSH", SUBN, ONE, FL_NX)
add_special("COSH", SUBNN, ONE, FL_NX)
add_special("COSH", f32bits(90.0), PINF, FL_OF | FL_NX)
add_special("COSH", f32bits(-90.0), PINF, FL_OF | FL_NX)

# De-duplicate identical (op,x) rows where the first is a special or bound row;
# special checks should win.  Keep last? Build dict preferring exact rows.
seen = {}
for v in vectors:
    key = (v[0], v[1])
    if key not in seen or v[2] == 1:
        seen[key] = v
vectors = list(seen.values())
# sort by op, x for deterministic output
vectors.sort(key=lambda v: (v[0], v[1]))

lines = [
    "// GENERATED by scripts/gen_sfu_vectors.py - do not edit.",
    f"localparam int unsigned SFU_NVEC = {len(vectors)};",
    "logic [3:0]  v_op   [0:SFU_NVEC-1];",
    "logic [31:0] v_x    [0:SFU_NVEC-1];",
    "logic [31:0] v_ref  [0:SFU_NVEC-1];",
    "logic        v_exact[0:SFU_NVEC-1];",
    "logic [4:0]  v_flags[0:SFU_NVEC-1];",
    "logic [4:0]  v_mask [0:SFU_NVEC-1];",
    "task automatic load_sfu_vectors();",
    "  begin",
]
for i, (op, xb, ex, rb, fl, mk) in enumerate(vectors):
    lines.append(f"    v_op[{i}] = 4'd{op}; v_x[{i}] = 32'h{xb:08X}; v_ref[{i}] = 32'h{rb:08X}; v_exact[{i}] = 1'b{ex}; v_flags[{i}] = 5'd{fl}; v_mask[{i}] = 5'd{mk};")
lines += ["  end", "endtask", ""]
OUT.write_text("\n".join(lines))
print("wrote", OUT, "vectors", len(vectors))
