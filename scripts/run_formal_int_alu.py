#!/usr/bin/env python3
"""Run the integer ALU formal proof one function at a time.

The full combinational ALU contains four width slices of a signed multiplier plus the
fixed-point leaf.  A single SAT problem over every function at every width is far too
large for a host SAT solver, so this driver specializes `fv_int_alu` at elaboration time:
the function code (and, for the fractional multiply, the element width) is a constant,
which prunes the unused datapaths before SAT.  Every implemented function code is proved;
for vsmul the four widths are proved separately because the width-free solve for the
signed multiply is the only one that does not finish quickly.
"""
from __future__ import annotations

import concurrent.futures
import os
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
BUILD = ROOT / "build" / "formal"
LOG = BUILD / "logs"
SRC = ROOT / "verif" / "formal" / "fv_int_alu.sv"

PRE = [
    "build/formal/sxrv_alu_shim.sv",
    "rtl/sxrv/sxrv_int_adder.sv",
    "rtl/sxrv/sxrv_int_alu.sv",
    "rtl/sxrv/sxrv_int_shift.sv",
    "rtl/sxrv/sxrv_int_mul.sv",
    "rtl/sxrv/sxrv_int_fixed.sv",
]

# Implemented function codes in sxrv_int_pkg::alu_func_e.  14..17 are floating-point
# placeholders in the enumeration that the integer ALU treats as unimplemented; 42..45
# are the narrowing functions executed by the cross-lane sxrv_narrow engine instead.
IMPLEMENTED = list(range(0, 14)) + list(range(18, 42))


def make_sv(code: int, ew: int | None, dst: pathlib.Path) -> None:
    s = SRC.read_text()
    if ew is None:
        ew_decl = ""
    else:
        s = s.replace(
            "    input logic [2:0]  ew,      // the RVV vsew code: 000 = 8, 001 = 16, 010 = 32, 011 = 64\n",
            "",
        )
        ew_decl = f"  localparam logic [2:0] ew = 3'b{ew:03b};\n"
    s = s.replace(
        "    input logic [5:0]  func,    // mirrors sxrv_int_pkg::alu_func_e\n", ""
    )
    marker = ");\n\n  localparam logic [5:0] F_NONE"
    repl = f");\n{ew_decl}  localparam logic [5:0] func = 6'd{code};\n\n  localparam logic [5:0] F_NONE"
    if marker not in s:
        raise SystemExit("run_formal_int_alu: harness marker not found")
    dst.write_text(s.replace(marker, repl, 1))


def run_one(job: tuple[int, int | None]) -> tuple[int, int | None, bool, str]:
    code, ew = job
    tag = f"f{code:02d}" + ("" if ew is None else f"_w{ew}")
    sv = BUILD / f"fv_int_alu_{tag}.sv"
    log = LOG / f"{tag}.log"
    log.parent.mkdir(parents=True, exist_ok=True)
    make_sv(code, ew, sv)
    script = (
        "read_verilog -sv " + " ".join(PRE + [str(sv.relative_to(ROOT))]) + "; "
        "prep -top fv_int_alu -flatten; chformal -lower -assert; "
        "sat -verify -prove-asserts"
    )
    try:
        p = subprocess.run(["yosys", "-p", script], cwd=ROOT, capture_output=True,
                           text=True, timeout=300)
        out = p.stdout + p.stderr
        log.write_text(out)
        ok = (p.returncode == 0) and ("SAT proof finished - no model found: SUCCESS!" in out)
        tail = "" if ok else out.splitlines()[-1] if out.splitlines() else "no output"
    except subprocess.TimeoutExpired:
        ok = False
        tail = "timeout"
    return code, ew, ok, tail


def main() -> int:
    BUILD.mkdir(parents=True, exist_ok=True)
    LOG.mkdir(parents=True, exist_ok=True)
    gen = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / "gen_alu_shim.py"),
         str(ROOT / "rtl" / "sxrv" / "sxrv_int_pkg.sv"),
         str(BUILD / "sxrv_alu_shim.sv"), "sxrv_int_pkg"],
        capture_output=True, text=True,
    )
    if gen.returncode != 0:
        print(gen.stderr, file=sys.stderr)
        return 1

    jobs: list[tuple[int, int | None]] = []
    for c in IMPLEMENTED:
        if c == 34:  # AF_SMUL: prove each fixed width separately
            jobs += [(c, w) for w in (0, 1, 2, 3)]
        else:
            jobs.append((c, None))

    workers = int(os.environ.get("FORMAL_JOBS", min(12, os.cpu_count() or 4)))
    jobs_done = 0
    failed = 0
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as ex:
        for code, ew, ok, tail in ex.map(run_one, jobs):
            jobs_done += 1
            if not ok:
                failed += 1
                print(f"  FAIL func={code} ew={ew}: {tail}", flush=True)
            else:
                print(f"  ok   func={code} ew={ew if ew is not None else 'all'}", flush=True)
    print(f"formal-int-alu: {jobs_done - failed}/{jobs_done} function proofs SUCCESS")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
