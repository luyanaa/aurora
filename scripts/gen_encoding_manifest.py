#!/usr/bin/env python3
"""Generate the instruction encoding manifest and the standard-conflict test.

The standard entries are parsed from the vendored, unmodified riscv-opcodes
extension files under verif/opcodes/ (pinned commit recorded in PROVENANCE.md).
The SX custom entries are parsed from verif/opcodes/sxrv_custom.opcodes.

Outputs (overridable through SXRV_ENC_MANIFEST_OUT / SXRV_ENC_TB_OUT):
  reports/generated/encoding_manifest.json
  verif/tb_sxrv_encoding_manifest.sv

The generated testbench checks, from the independent standard data:
  * no SX custom encoding intersects any standard extension mask/match;
  * no standard representative instruction word decodes as an SX FP8 conversion
    or is routed to OP_VSFU;
  * every SX custom manifest entry decodes to the op/fu named in its source line;
  * no OP-V word in any funct3/funct6 is an SX FP8 conversion or OP_VSFU.
"""
from __future__ import annotations

import json
import os
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OPCDIR = ROOT / "verif" / "opcodes"
MANIFEST_OUT = Path(
    os.environ.get("SXRV_ENC_MANIFEST_OUT", str(ROOT / "reports" / "generated" / "encoding_manifest.json"))
)
TB_OUT = Path(
    os.environ.get("SXRV_ENC_TB_OUT", str(ROOT / "verif" / "tb_sxrv_encoding_manifest.sv"))
)

PROVENANCE_COMMIT = "a97ddb2afb310d34f681ef0e41845a4130b5decb"

# Field positions from riscv-opcodes arg_lut.csv, for the occasional named
# constraint in a line (arg=value). None occur in the vendored vector files,
# but base-ISA files use fs2=fs1 style equality constraints; those are
# field-equality constraints, not fixed bits, and are ignored here.
FIELD_RANGES = {
    "rd": (11, 7), "fd": (11, 7), "vd": (11, 7), "vs3": (11, 7),
    "rs1": (19, 15), "fs1": (19, 15), "vs1": (19, 15), "rs2": (24, 20),
    "fs2": (24, 20), "vs2": (24, 20), "vm": (25, 25), "nf": (31, 29),
    "rs3": (31, 27), "simm5": (19, 15), "zimm5": (19, 15),
    "zimm10": (29, 20), "zimm11": (30, 20), "zimm6hi": (31, 27),
    "zimm6lo": (26, 20),
}


@dataclass
class Entry:
    name: str
    mask: int
    match: int
    source: str
    op: str = ""
    fu: str = ""
    fields: list[str] = field(default_factory=list)

    def as_json(self) -> dict:
        d = {
            "name": self.name,
            "mask": f"0x{self.mask:08X}",
            "match": f"0x{self.match:08X}",
            "source": self.source,
        }
        if self.op:
            d["op"] = self.op
        if self.fu:
            d["fu"] = self.fu
        if self.fields:
            d["fields"] = self.fields
        return d


def parse_value(text: str, line: str) -> int:
    try:
        return int(text, 0)
    except ValueError:
        raise SystemExit(f"encoding manifest: bad value {text!r} in: {line}")


def add_bits(mask: int, match: int, hi: int, lo: int, value: int, line: str) -> tuple[int, int]:
    if hi < lo or lo < 0 or hi > 31:
        raise SystemExit(f"encoding manifest: bad bit range {hi}..{lo} in: {line}")
    width = hi - lo + 1
    if value < 0 or value >= (1 << width):
        raise SystemExit(f"encoding manifest: value {value} exceeds {width} bits in: {line}")
    fmask = ((1 << width) - 1) << lo
    if mask & fmask:
        raise SystemExit(f"encoding manifest: overlapping fixed bits in: {line}")
    mask |= fmask
    match |= (value << lo) & fmask
    return mask, match


def parse_line(line: str, source: str, custom: bool) -> Entry | None:
    s = line.strip()
    if not s or s.startswith("#") or s.startswith("$"):
        return None
    tokens = s.split()
    name = tokens[0]
    rest = tokens[1:]

    expect: list[str] = []
    if "->" in rest:
        arrow = rest.index("->")
        expect = rest[arrow + 1:]
        rest = rest[:arrow]

    mask = 0
    match = 0
    fields = []
    for tok in rest:
        if "=" not in tok:
            fields.append(tok)
            continue
        lhs, rhs = tok.split("=", 1)
        if not re.match(r"^\d+(\.\.\d+)?$", lhs):
            # Named field constraint. Fixed numeric constraints do not appear in the
            # vendored files; equality constraints such as fs2=fs1 constrain variable
            # fields and contribute no fixed bits to mask/match.
            continue
        if ".." in lhs:
            hi_s, lo_s = lhs.split("..")
            hi, lo = int(hi_s), int(lo_s)
        else:
            hi = lo = int(lhs)
        mask, match = add_bits(mask, match, hi, lo, parse_value(rhs, line), line)

    if mask == 0:
        raise SystemExit(f"encoding manifest: no fixed bits in: {line}")

    if custom:
        if len(expect) < 1:
            raise SystemExit(f"encoding manifest: custom line needs `-> OP` in: {line}")
        if len(expect) > 2:
            raise SystemExit(f"encoding manifest: custom line has too many expectations in: {line}")
        op = expect[0]
        fu = expect[1] if len(expect) == 2 else ""
        return Entry(name, mask, match, source, op, fu, fields)

    return Entry(name, mask, match, source, fields=fields)


def load_standard() -> list[Entry]:
    files = sorted(OPCDIR.glob("*.opcodes"))
    sources = [p for p in files if p.name != "sxrv_custom.opcodes"]
    entries: list[Entry] = []
    for p in sources:
        for line in p.read_text(encoding="utf-8").splitlines():
            e = parse_line(line, p.name, custom=False)
            if e is not None:
                entries.append(e)
    return entries


def load_custom() -> list[Entry]:
    p = OPCDIR / "sxrv_custom.opcodes"
    entries: list[Entry] = []
    for line in p.read_text(encoding="utf-8").splitlines():
        e = parse_line(line, p.name, custom=True)
        if e is not None:
            entries.append(e)
    return entries


def intersects(a: Entry, b: Entry) -> bool:
    both = a.mask & b.mask
    return ((a.match ^ b.match) & both) == 0


def check_expectations(std: list[Entry]) -> None:
    """Guard the parser against a truncated or mis-read vendored source."""
    names = {e.name: e for e in std}
    required = {
        "vfwadd.vv": 0x30, "vfwredusum.vs": 0x31, "vfwsub.vv": 0x32,
        "vfwredosum.vs": 0x33, "vfwadd.wv": 0x34, "vfwsub.wv": 0x36,
        "vfwmul.vv": 0x38, "vfwmacc.vv": 0x3C, "vfwnmacc.vv": 0x3D,
        "vfwmsac.vv": 0x3E, "vfwnmsac.vv": 0x3F, "vfwmaccbf16.vv": 0x3B,
    }
    for name, f6 in required.items():
        if name not in names:
            raise SystemExit(f"encoding manifest: standard source is missing {name}")
        match_f6 = (names[name].match >> 26) & 0x3F
        if (names[name].mask & 0xFC000000) != 0xFC000000 or match_f6 != f6:
            raise SystemExit(
                f"encoding manifest: standard {name} funct6 is not 0x{f6:02X} "
                f"(mask=0x{names[name].mask:08X} match=0x{names[name].match:08X})"
            )
    if len(std) < 400:
        raise SystemExit(f"encoding manifest: only {len(std)} standard entries parsed")
    # Configuration words: opcode 0x57 and funct3 7 must be fixed bits.
    for name in ("vsetvli", "vsetvl", "vsetivli"):
        e = names[name]
        if (e.mask & 0x7F) != 0x7F or (e.match & 0x7F) != 0x57 or ((e.match >> 12) & 7) != 7:
            raise SystemExit(f"encoding manifest: standard {name} opcode/funct3 mis-parsed")


def opfvv_map(std: list[Entry]) -> dict[str, list[str]]:
    """All standard instructions fixing OP-V OPFVV (opcode 0x57, funct3 001)."""
    out: dict[str, list[str]] = {}
    for e in std:
        if (e.mask & 0x707F) == 0x707F and (e.match & 0x707F) == (0x57 | (1 << 12)) and \
           (e.mask & 0xFC000000) == 0xFC000000:
            f6 = (e.match >> 26) & 0x3F
            out.setdefault(f"{f6:02X}", []).append(e.name)
    return dict(sorted(out.items()))


OLD_OPFVV_FUNCT6 = {
    0x33: "vf8cvtw.f16",
    0x34: "vf8cvtw.bf16",
    0x35: "vf8cvtw.f32",
    0x36: "vf8cvtn.f32",
    0x37: "vf8cvtn.f16",
    0x3E: "vf8cvtn.bf16",
}
OLD_OPFVV_MASK = 0xFC00707F  # opcode 0x57, funct3 001, funct6 fixed


def historical_old_conflicts(std: list[Entry]) -> list[dict]:
    """Negative control for the conflict checker: the old OPFVV placement.

    The previous revision put the six conversions at OPFVV funct6 codes
    0x33/0x34/0x35/0x36/0x37/0x3E. Against the independent standard source that
    placement intersects four standard instructions. A checker that cannot see
    these is not a conflict test.
    """
    out = []
    for f6, name in OLD_OPFVV_FUNCT6.items():
        match = (f6 << 26) | (1 << 12) | 0x57
        for s in std:
            if ((match ^ s.match) & (OLD_OPFVV_MASK & s.mask)) == 0:
                out.append({"old": name, "old_funct6": f"0x{f6:02X}", "standard": s.name})
    return out


def gen_tb(std: list[Entry], cust: list[Entry]) -> str:
    n_std = len(std)
    n_cus = len(cust)
    lines: list[str] = []
    a = lines.append

    a("// Generated by scripts/gen_encoding_manifest.py -- do not edit by hand.")
    a("//")
    a("// Sources:")
    a(f"//   standard: vendored riscv/riscv-opcodes @ {PROVENANCE_COMMIT}")
    a("//   custom:   verif/opcodes/sxrv_custom.opcodes")
    a("//")
    a("// The generated test checks encoding disjointness from the independent")
    a("// standard source and checks the RTL decoder does not route any standard")
    a("// word to the SX FP8 conversion path or to the SFU.")
    a("`ifndef TB_SXRV_ENCODING_MANIFEST_SV")
    a("`define TB_SXRV_ENCODING_MANIFEST_SV")
    a("module tb_sxrv_encoding_manifest;")
    a("")
    a("  import sxrv_pkg::*;")
    a("")
    a(f"  localparam int unsigned N_STD    = {n_std};")
    a(f"  localparam int unsigned N_CUSTOM = {n_cus};")
    a("")
    a("  logic [31:0] std_mask  [0:N_STD-1];")
    a("  logic [31:0] std_match [0:N_STD-1];")
    a("  logic [31:0] cus_mask  [0:N_CUSTOM-1];")
    a("  logic [31:0] cus_match [0:N_CUSTOM-1];")
    a("  string       std_name  [0:N_STD-1];")
    a("  string       cus_name  [0:N_CUSTOM-1];")
    a("")
    a("  int unsigned checks = 0;")
    a("  int unsigned errors = 0;")
    a("  task automatic check(input string name, input bit cond);")
    a("    checks++;")
    a("    if (!cond) begin")
    a("      errors++;")
    a('      $display("FAIL %0s", name);')
    a("    end")
    a("  endtask")
    a("")
    a("  initial begin")
    a("    int unsigned conflicts;")
    a("    bit opv_fp8_hit;")
    a("    bit bad_word;")
    a("    logic [5:0] sw_f6;")
    a("    logic [2:0] sw_f3;")
    a("    logic [31:0] sw;")
    a("")
    a("    // Standard manifest arrays.")
    for i, e in enumerate(std):
        a(f"    std_mask[{i}]  = 32'h{e.mask:08X};  std_match[{i}] = 32'h{e.match:08X};  std_name[{i}] = \"{e.name}\";")
    a("")
    a("    // SX custom manifest arrays.")
    for i, e in enumerate(cust):
        a(f"    cus_mask[{i}]  = 32'h{e.mask:08X};  cus_match[{i}] = 32'h{e.match:08X};  cus_name[{i}] = \"{e.name}\";")
    a("")
    a("    // 1. Intersection: every SX custom mask/match against every standard mask/match.")
    a("    conflicts = 0;")
    a("    for (int unsigned i = 0; i < N_STD; i++) begin")
    a("      for (int unsigned j = 0; j < N_CUSTOM; j++) begin")
    a("        if ((((std_match[i] ^ cus_match[j]) & (std_mask[i] & cus_mask[j])) == 32'd0)) begin")
    a("          conflicts++;")
    a('          $display("CONFLICT standard %0s (mask=%08h match=%08h) vs custom %0s (mask=%08h match=%08h)",')
    a("                   std_name[i], std_mask[i], std_match[i],")
    a("                   cus_name[j], cus_mask[j], cus_match[j]);")
    a("        end")
    a("      end")
    a("    end")
    a('    check("no SX custom encoding intersects any standard mask/match", conflicts == 0);')
    a("")
    a("    // 2. Every custom manifest entry decodes to the op/fu its source line names.")
    for e in cust:
        cond = [
            "(sxrv_decode(32'h%08X).valid)" % e.match,
            "(sxrv_decode(32'h%08X).op == sxrv_pkg::%s)" % (e.match, e.op),
        ]
        if e.fu:
            cond.append("(sxrv_decode(32'h%08X).fu == sxrv_pkg::%s)" % (e.match, e.fu))
        a('    check("custom %s decodes to %s%s",' % (e.name, e.op, ("/" + e.fu) if e.fu else ""))
        a("          " + " && ".join(cond) + ");")
    a("")
    a("    // 3. Every standard manifest entry's representative words (all free bits 0 and all 1)")
    a("    //    never decode as an SX FP8 conversion and never route to OP_VSFU.")
    for e in std:
        w0 = e.match
        w1 = e.match | ((~e.mask) & 0xFFFFFFFF)
        a('    bad_word = sxrv_is_fp8cvt(32\'h%08X) || sxrv_is_fp8cvt(32\'h%08X) ||' % (w0, w1))
        a("               (sxrv_decode(32'h%08X).op == sxrv_pkg::OP_VSFU) ||" % w0)
        a("               (sxrv_decode(32'h%08X).op == sxrv_pkg::OP_VSFU);" % w1)
        a('    check("standard %s : no FP8/SFU route on representative words", !bad_word);' % e.name)
    a("")
    a("    // 4. Exhaustive OP-V check: no funct3/funct6 combination is an FP8 conversion or")
    a("    //    routes to OP_VSFU. The FP8 group lives only in custom-2 (0x5B)/funct3 001.")
    a("    opv_fp8_hit = 1'b0;")
    a("    for (int unsigned i = 0; i < 64; i++) begin")
    a("      for (int unsigned j = 0; j < 8; j++) begin")
    a("        sw_f6 = 6'(i);")
    a("        sw_f3 = 3'(j);")
    a("        sw = {sw_f6, 1'b0, 5'd2, 5'd0, sw_f3, 5'd1, sxrv_pkg::OPC_OP_V};")
    a("        if (sxrv_is_fp8cvt(sw) || (sxrv_decode(sw).op == sxrv_pkg::OP_VSFU)) begin")
    a("          opv_fp8_hit = 1'b1;")
    a('          $display("OPV HIT funct6=%02h funct3=%0d word=%08h", sw_f6, sw_f3, sw);')
    a("        end")
    a("      end")
    a("    end")
    a('    check("no OP-V word in any funct3/funct6 is FP8 conversion or OP_VSFU", !opv_fp8_hit);')
    a("")
    a("    // 5. Exact standard OPFVV map checks for the formerly colliding positions.")
    for name, f6, word in [
        ("vfwadd.vv", 0x30, None), ("vfwredusum.vs", 0x31, None),
        ("vfwsub.vv", 0x32, None), ("vfwredosum.vs", 0x33, None),
        ("vfwadd.wv", 0x34, None), ("vfwsub.wv", 0x36, None),
        ("vfwmul.vv", 0x38, None), ("vfwmacc.vv", 0x3C, None),
        ("vfwnmacc.vv", 0x3D, None), ("vfwmsac.vv", 0x3E, None),
        ("vfwnmsac.vv", 0x3F, None), ("vfwmaccbf16.vv", 0x3B, None),
    ]:
        # vm=1, vs2=2, vs1=3, vd=1: a legal OPFVV word with this funct6.
        w = (f6 << 26) | (1 << 25) | (2 << 20) | (3 << 15) | (1 << 12) | (1 << 7) | 0x57
        exp_op = "OP_VALU"
        extra = ""
        if name in ("vfwredusum.vs", "vfwredosum.vs"):
            exp = "XOP_RED_FP"
            extra = f" && (sxrv_cross_op(32'h{w:08X}) == sxrv_pkg::XOP_RED_FP) && sxrv_is_widening_red(32'h{w:08X})"
        else:
            extra = f" && (sxrv_cross_op(32'h{w:08X}) == sxrv_pkg::XOP_NONE)"
        a('    check("OPFVV %02X %s is standard %s, not FP8",' % (f6, name, exp_op))
        a("          (sxrv_decode(32'h%08X).op == sxrv_pkg::%s)%s && !sxrv_is_fp8cvt(32'h%08X));"
          % (w, exp_op, extra, w))
    a("")
    a("    // 6. The six FP8 conversion sub-ops are custom-2 (0x5B), funct3 = 001, and are")
    a("    //    not recognised at the old OPFVV positions.")
    for f6, name in [
        (0x33, "vf8cvtw.f16"), (0x34, "vf8cvtw.bf16"), (0x36, "vf8cvtn.f32"),
        (0x3E, "vf8cvtn.bf16"),
    ]:
        w_old = (f6 << 26) | (1 << 25) | (2 << 20) | (3 << 15) | (1 << 12) | (1 << 7) | 0x57
        a('    check("old OPFVV position %02X (%s) is not recognised as a conversion",' % (f6, name))
        a("          !sxrv_is_fp8cvt(32'h%08X) && !sxrv_is_fp8cvt_widen(32'h%08X) &&" % (w_old, w_old))
        a("          (sxrv_decode(32'h%08X).op != sxrv_pkg::OP_VSFU));" % w_old)
    a("")
    a('    $display("tb_sxrv_encoding_manifest: checks=%0d errors=%0d", checks, errors);')
    a("    if (errors == 0) $display(\"PASS tb_sxrv_encoding_manifest\");")
    a("    else $display(\"FAIL tb_sxrv_encoding_manifest\");")
    a("    $finish;")
    a("  end")
    a("")
    a("endmodule")
    a("`endif // TB_SXRV_ENCODING_MANIFEST_SV")
    return "\n".join(lines) + "\n"


def main() -> int:
    std = load_standard()
    cust = load_custom()
    check_expectations(std)

    if len({e.name for e in cust}) != len(cust):
        raise SystemExit("encoding manifest: duplicate names in sxrv_custom.opcodes")

    custom_opcodes = {0x0B, 0x2B, 0x5B}
    for e in cust:
        if (e.mask & 0x7F) != 0x7F:
            raise SystemExit(f"encoding manifest: custom {e.name} must fix all 7 opcode bits")
        if (e.match & 0x7F) not in custom_opcodes:
            raise SystemExit(
                f"encoding manifest: custom {e.name} opcode 0x{e.match & 0x7F:02X} is not a custom major opcode"
            )

    conflicts = []
    for c in cust:
        for s in std:
            if intersects(c, s):
                conflicts.append({"custom": c.name, "standard": s.name})
    if conflicts:
        print("encoding manifest: CONFLICTS FOUND", file=sys.stderr)
        for c in conflicts[:20]:
            print(f"  {c['custom']} vs {c['standard']}", file=sys.stderr)
        return 1

    old_conflicts = historical_old_conflicts(std)
    if len(old_conflicts) != 4:
        print(
            "encoding manifest: negative control failed: expected 4 old OPFVV collisions, "
            f"found {len(old_conflicts)}",
            file=sys.stderr,
        )
        for c in old_conflicts:
            print(f"  old {c['old']} ({c['old_funct6']}) vs {c['standard']}", file=sys.stderr)
        return 1

    manifest = {
        "generated_by": "scripts/gen_encoding_manifest.py",
        "provenance": {
            "project": "riscv/riscv-opcodes",
            "commit": PROVENANCE_COMMIT,
            "source_url": "https://github.com/riscv/riscv-opcodes",
            "license": "BSD-3-Clause (see verif/opcodes/LICENSE.riscv-opcodes)",
            "files": sorted(p.name for p in OPCDIR.glob("*.opcodes") if p.name != "sxrv_custom.opcodes"),
        },
        "standard_count": len(std),
        "custom_count": len(cust),
        "custom_major_opcodes": ["0x0B", "0x2B", "0x5B"],
        "opfvv_funct6_map": opfvv_map(std),
        "conflicts": conflicts,
        "historical_negative_control": {
            "old_opfvv_funct6": {f"0x{k:02X}": v for k, v in OLD_OPFVV_FUNCT6.items()},
            "old_opfvv_intersections": old_conflicts,
        },
        "standard": [e.as_json() for e in std],
        "sx_custom": [e.as_json() for e in cust],
    }

    MANIFEST_OUT.parent.mkdir(parents=True, exist_ok=True)
    TB_OUT.parent.mkdir(parents=True, exist_ok=True)
    MANIFEST_OUT.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    TB_OUT.write_text(gen_tb(std, cust), encoding="utf-8")

    print(
        f"encoding manifest: {len(std)} standard entries, {len(cust)} SX custom entries, "
        f"{len(conflicts)} intersections; negative control: old OPFVV placement has "
        f"{len(old_conflicts)} standard intersections"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
