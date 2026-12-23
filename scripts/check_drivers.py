#!/usr/bin/env python3
"""Check that every signal in the SX-RV RTL has exactly one driver.

Why this exists. Two `always_ff` blocks assigning the same register is a race in the
language and a broken netlist after synthesis, and none of the tools in this flow say a
word about it: Verilator 5.032 accepts it silently even under `-Wall` (it is not a lint
rule it implements), and the simulation only appears to work because the two blocks happen
to write the same value on the shared paths. The HBLSU grew exactly that shape when the
mask capture, the completion engine and the main control FSM each took ownership of part
of the same state.

The rule this enforces is the one the review asked for: **one sequential owner per state
register**. Concretely, for each module:

  * a signal assigned with `<=` in two or more `always_ff` blocks is an error;
  * a signal assigned with `<=` in one `always_ff` block and `=` in an `always_comb` block is
       an error (a flop and a latch cannot be the same bit);
  * a signal assigned with `=` in two or more `always_comb` blocks is an error;
  * a signal assigned procedurally and also by a continuous `assign` is an error.

The `<=` of a *comparison* is not an assignment, and the text matcher cannot tell the two
apart inside an expression: `p_k_steps8 <= 8'd8` is a comparison and reads as a
non-blocking assignment to the same matcher that reads `q <= d` as one. The block kind
separates them, because a `<=` inside an `always_comb` is a comparison by construction -
a non-blocking assignment in a combinational block is the style error, not the driver
conflict - while a `<=` inside an `always_ff` is a flop. The rules that speak of a flop
therefore read only the `always_ff` assignments.

Local variables declared inside a block are attributed to that block only, so two blocks
may each have their own `logic w;` loop temporary. Everything is matched by text, which is
enough because this RTL writes one statement per line and one block per `always`.

Exit code 0 when clean, 1 on any violation.
"""
from __future__ import annotations

import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
RTL = ROOT / "rtl" / "sxrv"

BLOCK_START = re.compile(r"^\s*(always_ff|always_comb|always_latch|always)\b")
# A local declaration inside a block body: `automatic logic x;`, `int unsigned i;`, ...
DECL = re.compile(
    r"^\s*(?:automatic\s+|static\s+)?"
    r"(?:logic|bit|reg|int|integer|byte|shortint|longint)\b"
    r"(?:\s+(?:unsigned|signed))?"
    r"(?:\s*\[[^\]]*\])*"
    r"\s+([A-Za-z_]\w*)"
)
# Loop variables declared in a `for` header are invisible to DECL: `for (int unsigned l = 0; ...)`.
FOR_DECL = re.compile(r"\bfor\s*\(\s*(?:automatic\s+|static\s+)?"
                      r"(?:logic|bit|reg|int|integer|byte|shortint|longint)\b"
                      r"(?:\s+(?:unsigned|signed))?\s+(?:[\w\[\]:]+\s+)?([A-Za-z_]\w*)")
# `name <= expr` (non-blocking), including `name[3] <= ...`. A name preceded by `.` is a struct
# field of some other signal (`disp_req_o[p].gen = ...` is not a driver of `gen`).
NBA = re.compile(r"(?<![.\w])([A-Za-z_]\w*)\s*(?:\[[^\]]*\]\s*)*<=")
# `name = expr` (blocking), not `<=`, `==`, `>=`, `!=`, `=>`.
BLK = re.compile(r"(?<![.=<>!:\w])([A-Za-z_]\w*)\s*(?:\[[^\]]*\]\s*)*(?<![=<>!])=(?![=>])")
ASSIGN = re.compile(r"^\s*assign\s+([A-Za-z_]\w*)\s*(?:\[[^\]]*\]\s*)*=")
# Assertions compare with `<=` and `=` too - `assert (barrier_age <= age[i])` is not a driver.
NOT_A_DRIVER = re.compile(r"\b(assert|assume|cover)\b|\$fatal|\$error|\$display|\$write")

KEYWORDS = {
    "if", "else", "for", "while", "case", "casez", "casex", "begin", "end", "return",
    "assign", "default", "unique", "priority", "always_ff", "always_comb", "always",
    "always_latch", "posedge", "negedge", "or", "and", "logic", "bit", "int", "unsigned",
    "signed", "localparam", "parameter", "automatic", "static", "output", "input", "inout",
}


def blocks_of(text: str) -> list[tuple[str, int, int]]:
    """(kind, first_line, last_line) for every always block, 0-based, inclusive."""
    lines = text.splitlines()
    out: list[tuple[str, int, int]] = []
    i = 0
    while i < len(lines):
        m = BLOCK_START.match(lines[i])
        if not m:
            i += 1
            continue
        kind = m.group(1)
        start = i
        # Walk forward to the end of the block. Depth counting on `begin`/`end` handles the
        # nested blocks; the `@(posedge ...)` header sits before the first `begin`.
        depth = 0
        seen_begin = False
        while i < len(lines):
            code = lines[i].split("//", 1)[0]
            for tok in re.findall(r"\b(begin|end)\b", code):
                if tok == "begin":
                    depth += 1
                    seen_begin = True
                else:
                    depth -= 1
            if seen_begin and depth == 0:
                break
            if not seen_begin and ";" in code:
                # A single-statement block: the statement ends here. The header line itself
                # carries it (`always_comb q = y;`), and a header without a `;` is followed
                # by the statement on the next line. Stopping at the *first* `;` matters:
                # the old scan looked for a `;` only on a later line, so two consecutive
                # single-statement blocks were read as one and a real double driver in the
                # second of them was not reported.
                break
            i += 1
        else:
            # The file ended inside the block: the last always block is a single statement
            # whose `;` is on its own line. Stop at the last line rather than reading past
            # the end of the file.
            i = len(lines) - 1
        out.append((kind, start, i))
        i += 1
    return out


MODULE = re.compile(r"^\s*module\s+([A-Za-z_]\w*)")


def module_spans(lines: list[str]) -> list[tuple[str, int, int]]:
    """(name, first_line, last_line) per module, so two modules in one file do not collide."""
    out: list[tuple[str, int, int]] = []
    cur: tuple[str, int] | None = None
    for ln, line in enumerate(lines):
        m = MODULE.match(line)
        if m:
            cur = (m.group(1), ln)
        elif line.lstrip().startswith("endmodule") and cur is not None:
            out.append((cur[0], cur[1], ln))
            cur = None
    return out


def check_file(path: pathlib.Path) -> list[str]:
    text = path.read_text()
    lines = text.splitlines()
    problems: list[str] = []

    nba_owner: dict[str, list[int]] = {}
    blk_owner: dict[str, list[int]] = {}
    cont_drive: dict[str, int] = {}

    spans = module_spans(lines)

    def module_of(ln: int) -> str:
        for name, lo, hi in spans:
            if lo <= ln <= hi:
                return name
        return "?"

    for kind, lo, hi in blocks_of(text):
        locals_here: set[str] = set()
        nba_here: set[str] = set()
        blk_here: set[str] = set()
        for ln in range(lo, hi + 1):
            code = lines[ln].split("//", 1)[0]
            if NOT_A_DRIVER.search(code):
                continue
            dm = DECL.match(code)
            if dm:
                # One declaration may name several signals: `int unsigned a, b, c;`
                names = [dm.group(1)]
                tail = code[dm.end(1):]
                for extra in re.findall(r",\s*([A-Za-z_]\w*)", tail.split(";", 1)[0]):
                    names.append(extra)
                for nm in names:
                    if nm not in ("begin",):
                        locals_here.add(nm)
            for fm in FOR_DECL.finditer(code):
                locals_here.add(fm.group(1))
            for name in NBA.findall(code):
                if name in KEYWORDS:
                    continue
                # A `<=` in a clocked block is a flop; a `<=` in a combinational block is
                # a comparison, and only the former is a driver for the rules below.
                if kind == "always_ff":
                    nba_here.add(name)
            if kind != "always_ff":
                for name in BLK.findall(code):
                    if name not in KEYWORDS:
                        blk_here.add(name)
        mod = module_of(lo)
        for name in nba_here - locals_here:
            nba_owner.setdefault(f"{mod}::{name}", []).append(lo + 1)
        for name in blk_here - locals_here:
            blk_owner.setdefault(f"{mod}::{name}", []).append(lo + 1)

    for ln, line in enumerate(lines, start=1):
        code = line.split("//", 1)[0]
        if NOT_A_DRIVER.search(code):
            continue
        m = ASSIGN.match(code)
        if m:
            cont_drive.setdefault(f"{module_of(ln - 1)}::{m.group(1)}", ln)

    def short(key: str) -> str:
        mod, _, sig = key.partition("::")
        return f"{path.name} ({mod}): `{sig}`"

    for name, where in sorted(nba_owner.items()):
        if len(where) > 1:
            problems.append(
                f"{short(name)} is assigned with <= in {len(where)} always_ff blocks "
                f"(lines {', '.join(str(w) for w in where)})"
            )
    for name, where in sorted(blk_owner.items()):
        if len(where) > 1:
            problems.append(
                f"{short(name)} is assigned with = in {len(where)} always_comb blocks "
                f"(lines {', '.join(str(w) for w in where)})"
            )
    for name, wff in sorted(nba_owner.items()):
        if name in blk_owner:
            problems.append(
                f"{short(name)} is both a flop (<= at line {wff[0]}) and a "
                f"combinational assignment (= at line {blk_owner[name][0]})"
            )
    for name, wff in sorted(nba_owner.items()):
        if name in cont_drive:
            problems.append(
                f"{short(name)} is both procedural (<= at line {wff[0]}) and "
                f"continuously assigned (assign at line {cont_drive[name]})"
            )
    return problems


def main() -> int:
    files = sorted(p for p in RTL.glob("*.sv") if p.name != "sxrv_config.svh")
    problems: list[str] = []
    for f in files:
        problems.extend(check_file(f))

    if problems:
        print("driver consistency: violations found")
        for p in problems:
            print(f"  {p}")
        return 1

    print(f"PASS driver consistency: {len(files)} modules, one driver per signal")
    return 0


if __name__ == "__main__":
    sys.exit(main())
