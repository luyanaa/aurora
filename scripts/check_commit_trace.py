#!/usr/bin/env python3
"""Per-retired-instruction differential: the SoC's retire trace against Spike's commit log.

`make sim-diff` compares the *final arrays* a kernel leaves in memory, which catches a wrong result
but not a wrong path: a program that ends with the right array through the wrong instructions
passes. This compares the stream itself - every PC in order, from the first fetch to the last
retire, and the value written to every integer register.

Two files are compared.

  * The testbench writes `build/ctrace.log` under `+ctrace`, one line per retired instruction, both
    commit ports in program order:

        <cycle> <pc> <fu> <rd> <result>

  * Spike writes its commit log under `--log-commits`:

        core   0: 3 0x0000000080000000 (0x000002b7) x5  0x0000000000080000

    The `3` is the privilege mode, the parenthesised word is the instruction, and what follows is
    the architectural state the instruction committed: `x5 0x...` for an x-register, `v3 0x...` for
    a whole vector register, `c1_fflags 0x...` for a CSR, `mem 0x...` for an address a load or a
    store touched.

Spike's log begins with the ROM it runs before jumping to the payload, so the comparison starts at
the payload's first PC and not at the first line of either file.

`mstatus.FS`/`mstatus.VS`, and why the two sides do not run byte-identical images
--------------------------------------------------------------------------------
The ISA says an FP or vector instruction with `mstatus.VS = 0` raises an illegal-instruction
exception, and Spike enforces it; its reset value is 0. The SoC images in `verif/toolchain/soc/` do
not set those fields and run to completion anyway: CVA6 carries `mstatus.VS` in its CSR read and
write masks but nothing in its pipeline raises an exception on it, and the vector instructions
arrive through the CV-X-IF shim, where no legality check reads it either. That is a compliance gap
on the DUT side, recorded in reports/15 section 15.85; it is not something to paper over here.

So the reference is built from the *same source* with a four-instruction prelude in front of it:

        _spike_entry:  li t0, (3 << 13) | (3 << 9)
                       csrs mstatus, t0
                       j  _start

The prelude is linked *after* the payload, so the payload keeps its addresses and its bytes - this
script compares the reference's payload against the committed image the testbench loaded, and
refuses to compare anything if they differ - and the entry point starts at the prelude and falls
into `_start`. The extra commits are skipped by the same alignment that skips Spike's ROM. The
prelude clobbers `t0`, which is why it runs before the payload: every program in
`verif/toolchain/soc/` begins by loading `t0`.

VLEN, and the two programs this is run on
-----------------------------------------
The same source is built at two vector lengths, because Spike cannot reach Aurora's VLMAX: its
`zvl` handling rejects a VLEN above 4096 bits (`Spike does not support VLEN > 4096`), which is 64
elements at SEW=64 against Aurora's 256. `vsetvli` returns min(AVL, VLMAX), so the two machines
disagree on `vl` - and every scalar the program derives from it - unless the program asks for a
length both can honor.

  * `soc_len_vl64` asks for 64, which is VLMAX on both sides, so every retired instruction and every
    integer writeback is compared. This is the full differential.
  * `soc_stream` asks for 256, which only Aurora has, so only the PC stream is compared
    (`--pcs-only`). The loop still runs four strips on both sides, so the control flow has to agree
    instruction for instruction even though the values cannot.

What is compared, and what is deliberately not
----------------------------------------------
  * **PCs, always.** A divergence in the stream is the failure this exists to catch.
  * **Integer writebacks** (`x N`): index and value, masked to 64 bits. A writeback Spike records
    for `x N` where the trace says another `rd` retired is a mismatch, not a skip.
  * **Not vector or FP register values.** Spike logs `v N`/`f N` writes; the probe bus the
    testbench reads does not carry vector register data, so a vector instruction is compared by PC
    and by both sides retiring one there. They are counted in the summary so the gap is visible.
  * **Not CSR writes** (`c N`): `vl`, `vstart`, `fflags` reach the trace from the vector CSR file
    but not through the same bus. `make sim-diff`'s CSR coverage is what covers them.
  * **Not memory.** Spike logs `mem <addr>` for every address a load or a store touched; the array
    comparison in `make sim-diff` covers what was read and written there.

Usage:
    python3 scripts/check_commit_trace.py --src verif/toolchain/soc/soc_stream.S \\
        --hex verif/toolchain/golden/soc_stream.hex --pcs-only --dut build/ctrace.log

    python3 scripts/check_commit_trace.py --src verif/toolchain/soc/soc_len.S \\
        --cflags "-DVL=64 -DNSTRIP=16" --hex verif/toolchain/golden/soc_len_vl64.hex \\
        --isa rv64gcv_zvl4096b --dut build/ctrace.log
"""
from __future__ import annotations

import argparse
import os
import pathlib
import re
import shutil
import subprocess
import tempfile

# core   0: 3 0x0000000080000000 (0x000002b7) x5  0x0000000000080000
SPIKE_LINE = re.compile(
    r"^core\s+(?P<core>\d+):\s+(?P<priv>\d+)\s+(?P<pc>0x[0-9a-fA-F]+)\s+"
    r"\((?P<instr>0x[0-9a-fA-F]+)\)(?P<rest>.*)$")
X_WRITE = re.compile(r"^x(\d+)$")
V_WRITE = re.compile(r"^v(\d+)$")
F_WRITE = re.compile(r"^f(\d+)$")
C_WRITE = re.compile(r"^c\d+_")

PRELUDE = """\
    .section .text
    .globl _spike_entry
_spike_entry:
    li      t0, (3 << 13) | (3 << 9)
    csrs    mstatus, t0
    j       _start
"""


def find_tool(explicit: str | None, default: str) -> str | None:
    for cand in ([explicit] if explicit else []) + [default]:
        if not cand:
            continue
        path = shutil.which(cand) or (cand if os.access(cand, os.X_OK) else None)
        if path:
            return path
    return None


def text_bytes(elf: pathlib.Path, objcopy: str) -> bytes:
    """The .text of an ELF, which is what the image holds at 0x8000_0000."""
    cmd = [objcopy, "-O", "binary", "--only-section=.text", str(elf), "/dev/stdout"]
    return subprocess.run(cmd, capture_output=True, check=True).stdout


def image_bytes(path: pathlib.Path) -> bytes:
    """The image the testbench preloads: one 64-bit word per line, as build_soc_prog.sh writes it.

    That conversion pads the last word with zeros when the text does not end on an 8-byte boundary.
    The padding is unreachable - the program ends in a loop inside its own text - and it is stripped
    here so that it does not read as a difference against a reference that has no padding.
    """
    words = [int(line, 16) for line in path.read_text().split()]
    return b"".join(w.to_bytes(8, "little") for w in words).rstrip(b"\0")


def build_reference(args, work: pathlib.Path) -> pathlib.Path:
    """Link the payload source with the mstatus prelude in front of it."""
    prelude = work / "spike_prelude.S"
    prelude.write_text(PRELUDE)
    ref = work / "spike_ref.elf"
    cmd = [args.gcc, "-march=rv64gcv", "-mabi=lp64d", "-nostdlib", "-nostartfiles",
           *args.cflags.split(), "-Wl,--no-warn-rwx-segments", "-Wl,-Ttext=0x80000000",
           "-Wl,-e,_spike_entry", "-o", str(ref), str(args.src), str(prelude)]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        raise SystemExit(f"FAIL cannot build the Spike reference from {args.src}:\n{proc.stderr}")
    return ref


def parse_spike_line(line: str) -> dict | None:
    """One commit record, or None for a line that is not a commit."""
    m = SPIKE_LINE.match(line.strip())
    if not m:
        return None
    rec = {"pc": int(m.group("pc"), 16), "instr": int(m.group("instr"), 16),
           "xidx": None, "xval": None, "has_v": False, "has_f": False, "has_c": False,
           "has_mem": False}
    # The tail is a flat sequence of `<tag> <value>` pairs, tags being x5, v3, c1_fflags, mem (with
    # an address as its value), and the vector execution context tags e64/m1/l64 with no value.
    tokens = m.group("rest").split()
    prev = ""
    for tok in tokens:
        if tok.startswith("0x"):
            if X_WRITE.match(prev):
                rec["xidx"] = int(X_WRITE.match(prev).group(1))
                rec["xval"] = int(tok, 16)
            elif V_WRITE.match(prev):
                rec["has_v"] = True
            elif F_WRITE.match(prev):
                rec["has_f"] = True
            elif C_WRITE.match(prev):
                rec["has_c"] = True
            elif prev == "mem":
                rec["has_mem"] = True
            prev = ""
        else:
            prev = tok
    return rec


def spike_commits(args, elf: pathlib.Path, count: int, work: pathlib.Path) -> list[dict]:
    """Run Spike in debug mode for `count` instructions and parse its commit log.

    Debug mode, not a plain run: every one of these programs ends in a spin, and a plain run is
    killed by a timeout in the middle of that spin, which leaves the log truncated at whatever the
    stdio buffer happened to flush. `run <count>` stops on an instruction count and exits with
    status 0.
    """
    cmds = work / "spike.cmds"
    cmds.write_text(f"run {count}\nquit\n")
    log = work / "spike.log"
    cmd = [args.spike, f"--isa={args.isa}", f"-m{args.mem}", "-d", f"--debug-cmd={cmds}",
           "--log-commits", f"--log={log}", str(elf)]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    if not log.exists():
        raise SystemExit(f"FAIL Spike wrote no log (rc={proc.returncode}): "
                         f"{proc.stdout}{proc.stderr}")
    out = []
    for line in log.read_text(errors="replace").splitlines():
        rec = parse_spike_line(line)
        if rec is not None:
            out.append(rec)
    return out


def dut_records(path: pathlib.Path) -> list[dict]:
    out = []
    for line in path.read_text().splitlines():
        f = line.split()
        if len(f) != 5:
            continue
        out.append({"cycle": int(f[0]), "pc": int(f[1], 16), "fu": int(f[2]),
                    "rd": int(f[3]), "result": int(f[4], 16)})
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--dut", required=True, type=pathlib.Path, help="the testbench's ctrace.log")
    ap.add_argument("--src", required=True, type=pathlib.Path,
                    help="the program source the DUT ran")
    ap.add_argument("--hex", required=True, type=pathlib.Path,
                    help="the committed image the testbench loaded, for the payload check")
    ap.add_argument("--cflags", default="",
                    help="the -D flags build_soc_prog.sh built the image with, space separated")
    ap.add_argument("--spike", default="/opt/riscv-spike/bin/spike")
    ap.add_argument("--gcc", default="riscv64-unknown-elf-gcc")
    ap.add_argument("--objcopy", default="riscv64-unknown-elf-objcopy")
    ap.add_argument("--isa", default="rv64gcv")
    ap.add_argument("--mem", default="0x7ffff000:0x1000,0x80000000:0x1000000")
    ap.add_argument("--limit", type=int, default=0, help="compare at most N retires")
    ap.add_argument("--pcs-only", action="store_true",
                    help="compare the PC stream and skip writeback values: for a program whose VL "
                         "Spike cannot reach (its VLEN ceiling is 4096 bits)")
    args = ap.parse_args(argv)

    args.spike = find_tool(args.spike, "/opt/riscv-spike/bin/spike")
    args.gcc = find_tool(args.gcc, "riscv64-unknown-elf-gcc")
    args.objcopy = find_tool(args.objcopy, "riscv64-unknown-elf-objcopy")
    missing = [n for n, v in (("spike", args.spike), ("riscv64-unknown-elf-gcc", args.gcc),
                              ("riscv64-unknown-elf-objcopy", args.objcopy)) if not v]
    if missing:
        print(f"SKIP commit differential: {', '.join(missing)} not found")
        return 0
    if not args.src.exists():
        print(f"SKIP commit differential: {args.src} does not exist")
        return 0

    dut = dut_records(args.dut)
    if not dut:
        print(f"FAIL {args.dut} has no retire records (did the run pass +ctrace?)")
        return 1
    if args.limit:
        dut = dut[:args.limit]

    work = pathlib.Path(tempfile.mkdtemp(prefix="sxrv_diff_"))
    ref = build_reference(args, work)
    # The reference has to run the image the testbench loaded, or the two streams are two programs.
    # The prelude is appended after the payload, so the payload's bytes come first and in order.
    image = image_bytes(args.hex)
    ref_text = text_bytes(ref, args.objcopy)
    if len(ref_text) < len(image):
        print(f"FAIL the reference is {len(ref_text)} bytes but {args.hex} is {len(image)}")
        print("     they were built from different sources or with different -D flags")
        return 1
    if ref_text[:len(image)] != image:
        bad = next(i for i, (a, b) in enumerate(zip(ref_text, image)) if a != b)
        print(f"FAIL byte {bad} (pc 0x{0x80000000 + bad:016x}) differs: "
              f"reference 0x{ref_text[bad]:02x}, {args.hex} 0x{image[bad]:02x}")
        return 1

    # Enough commits for Spike's ROM, the prelude and the payload, plus slack for the spin the DUT
    # stops in at the end of the program.
    commits = spike_commits(args, ref, len(dut) + 64, work)
    start = next((i for i, c in enumerate(commits) if c["pc"] == dut[0]["pc"]), None)
    if start is None:
        print(f"FAIL Spike never reached the testbench's first PC 0x{dut[0]['pc']:016x}")
        return 1
    commits = commits[start:start + len(dut)]
    if len(commits) < len(dut):
        print(f"FAIL Spike retired only {len(commits)} of the {len(dut)} instructions the "
              f"testbench saw")
        return 1

    errors = 0
    compared = 0
    int_writes = 0
    skipped = 0
    fp_writes = 0
    csr_writes = 0
    mem_ops = 0
    first_bad = None
    for i, (d, s) in enumerate(zip(dut, commits)):
        compared += 1
        what = None
        if d["pc"] != s["pc"]:
            what = "pc"
        elif s["xidx"] is not None and args.pcs_only:
            skipped += 1
        elif s["xidx"] is not None:
            # Spike wrote x<idx> here, so the instruction retires into that register. A different
            # `rd` in the trace is a divergence in its own right, not a reason to skip the value.
            if d["rd"] != s["xidx"]:
                what = "rd"
            else:
                int_writes += 1
                if (d["result"] & 0xFFFF_FFFF_FFFF_FFFF) != (s["xval"] & 0xFFFF_FFFF_FFFF_FFFF):
                    what = "value"
        # Counted whether or not the commit also wrote a register, so the summary says how much of
        # the architectural state was left to other checks.
        if s["has_v"] or s["has_f"]:
            fp_writes += 1
        if s["has_c"]:
            csr_writes += 1
        if s["has_mem"]:
            mem_ops += 1
        if what is not None:
            errors += 1
            if first_bad is None:
                first_bad = (i, d, s, what)
            if errors > 8:
                break

    if first_bad is not None:
        i, d, s, what = first_bad
        print(f"  first mismatch at retire {i} ({what}):")
        print(f"    dut   cycle={d['cycle']} pc=0x{d['pc']:016x} fu={d['fu']} "
              f"rd={d['rd']} result=0x{d['result']:016x}")
        if s["xidx"] is not None:
            wb = f"x{s['xidx']}=0x{(s['xval'] or 0):016x}"
        else:
            wb = "vector" if (s["has_v"] or s["has_f"]) else ("csr" if s["has_c"] else "none")
        print(f"    spike pc=0x{s['pc']:016x} instr=0x{s['instr']:08x} write={wb}")
    print(f"differential: {compared} instructions compared, {int_writes} integer writebacks, "
          f"{skipped} not compared, {errors} mismatch(es)")
    print(f"  of the retires: {fp_writes} carried an FP/vector writeback, "
          f"{csr_writes} a CSR write, {mem_ops} a memory access")
    if errors:
        print("FAIL the retire stream does not match Spike")
        return 1
    if args.pcs_only:
        print("PASS the PC stream matches Spike (values not compared)")
    else:
        print("PASS every retired instruction matches Spike")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
