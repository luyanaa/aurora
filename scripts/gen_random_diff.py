#!/usr/bin/env python3
# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# Generate one random vector program, compile it with the RISC-V GNU toolchain, run it in Spike,
# and write everything the differential testbench needs:
#
#   rand.S        the program (source, for the record)
#   rand.elf      the linked image Spike runs
#   loop.hex      the loop body's vector instructions, one 32-bit word per line
#   a.hex b.hex c.hex   the 64-bit memory images of the three arrays before the run
#   golden.hex    the C array after Spike ran the program (64-bit words, byte order of memory)
#   args          one line of plusargs for tb_sxrv_diff's random section
#
# The generator picks an element width and operation family from `--seed`, an element count above
# Aurora's vlmax and not a multiple of 64 (so the strip-mined loop runs several strips with a
# partial last strip on both machines), three arrays of random values, and a sequence of two to
# four vector operations whose last one writes the stored register.  Values are chosen so the answer is exact in the element format:
# integers are full-range integers for the integer families, and small nonzero integers for the
# floating-point families (products and sums of a handful of small integers are exact in binary32
# and binary64, so the byte comparison needs no tolerance).
#
# The program fills nothing at run time: the arrays live in the ELF's .data segment placed at
# the same addresses the testbench preloads (A at 0x80010000, B at 0x80020000, C at 0x80030000).
# Spike loads the ELF and dumps C through its interactive `mem` command; the testbench writes the
# same A/B/C images through its back door and compares the C memory after the RTL run against
# golden.hex, byte for byte.
#
# Environment overrides: CROSS (a toolchain prefix; tried: riscv64-unknown-elf-, riscv64-linux-gnu-)
# and SPIKE (a spike binary; tried: /opt/riscv-spike/bin/spike, then `spike`).  `dtc` must also be
# on PATH because Spike invokes it to compile its device tree.

import argparse
import os
import pathlib
import random
import re
import shutil
import struct
import subprocess
import sys

A_BASE = 0x80010000
B_BASE = 0x80020000
C_BASE = 0x80030000

# Family: (element size in bytes, ops in assembly form)
FAMILIES = [
    ("e32-int", 4, ["vadd.vv", "vsub.vv", "vand.vv", "vor.vv", "vxor.vv", "vmul.vv"]),
    ("e32-fp",  4, ["vfadd.vv", "vfsub.vv", "vfmul.vv", "vfmacc.vv"]),
    ("e64-int", 8, ["vadd.vv", "vsub.vv", "vand.vv", "vor.vv", "vxor.vv", "vmul.vv"]),
    ("e64-fp",  8, ["vfadd.vv", "vfsub.vv", "vfmul.vv", "vfmacc.vv"]),
]


def resolve_cross():
    if os.environ.get("CROSS"):
        prefix = os.environ["CROSS"]
        if shutil.which(prefix + "gcc"):
            return prefix
        sys.exit("gen_random_diff: CROSS=%s does not resolve to a gcc" % prefix)
    for prefix in ("riscv64-unknown-elf-", "riscv64-linux-gnu-"):
        if shutil.which(prefix + "gcc"):
            return prefix
    sys.exit("gen_random_diff: no RISC-V toolchain found (set CROSS=...)")


def resolve_spike():
    if os.environ.get("SPIKE"):
        if shutil.which(os.environ["SPIKE"]) or os.access(os.environ["SPIKE"], os.X_OK):
            return os.environ["SPIKE"]
        sys.exit("gen_random_diff: SPIKE=%s is not executable" % os.environ["SPIKE"])
    for cand in ("/opt/riscv-spike/bin/spike", "spike"):
        if shutil.which(cand):
            return shutil.which(cand) if "/" not in cand else cand
    sys.exit("gen_random_diff: no spike found (set SPIKE=...)")


def element_words(rng, family, n):
    """The N elements of one array as 32-bit (int) or float bit patterns, packed to 64-bit words."""
    esize = family[1]
    fp = family[0].endswith("fp")
    bits32 = []
    words = []
    if esize == 4 and fp:
        for _ in range(n):
            v = float(rng.choice([x for x in range(-7, 8) if x != 0]))
            bits32.append(struct.unpack("<I", struct.pack("<f", v))[0])
        words = [(bits32[2 * i + 1] << 32) | bits32[2 * i] for i in range(n // 2)]
    elif esize == 4:
        for _ in range(n):
            bits32.append(rng.getrandbits(32))
        words = [(bits32[2 * i + 1] << 32) | bits32[2 * i] for i in range(n // 2)]
    elif esize == 8 and fp:
        for _ in range(n):
            v = float(rng.choice([x for x in range(-7, 8) if x != 0]))
            words.append(struct.unpack("<Q", struct.pack("<d", v))[0])
    else:
        for _ in range(n):
            words.append(rng.getrandbits(64))
    return words


def emit_data_section(lines, name, words, offset):
    lines.append("")
    lines.append(".org 0x%x" % offset)
    lines.append("%s:" % name)
    for i in range(0, len(words), 4):
        chunk = words[i:i + 4]
        lines.append("    .quad " + ", ".join("0x%016x" % w for w in chunk))


def build_program(path, family, n, ops, data):
    esize = family[1]
    load = "vle%d.v" % (esize * 8)
    store = "vse%d.v" % (esize * 8)
    shift = 2 if esize == 4 else 3
    e = "e%d" % (esize * 8)
    lines = []
    lines.append(".option norvc")
    lines.append(".equ A_BASE, 0x%x" % A_BASE)
    lines.append(".equ B_BASE, 0x%x" % B_BASE)
    lines.append(".equ C_BASE, 0x%x" % C_BASE)
    lines.append('.section .text.start, "ax"')
    lines.append(".globl _start")
    lines.append("_start:")
    lines.append("    li      t0, (3 << 13) | (3 << 9)")
    lines.append("    csrs    mstatus, t0")
    lines.append("    li      a0, %d" % n)
    lines.append("    li      a1, A_BASE")
    lines.append("    li      a2, B_BASE")
    lines.append("    li      a3, C_BASE")
    lines.append("loop:")
    lines.append("    beqz    a0, done")
    lines.append("    vsetvli t0, a0, %s, m1, ta, ma" % e)
    lines.append("    %s v1, (a1)" % load)
    lines.append("    %s v2, (a2)" % load)
    lines.append("    %s v3, (a3)" % load)
    for (mn, vd, vs2, vs1) in ops:
        lines.append("    %s v%d, v%d, v%d" % (mn, vd, vs2, vs1))
    lines.append("    %s v3, (a3)" % store)
    lines.append("    sub     a0, a0, t0")
    lines.append("    slli    t5, t0, %d" % shift)
    lines.append("    add     a1, a1, t5")
    lines.append("    add     a2, a2, t5")
    lines.append("    add     a3, a3, t5")
    lines.append("    j       loop")
    lines.append("done:")
    lines.append("    j       done")
    lines.append(".section .data")
    emit_data_section(lines, "A", data["A"], 0)
    emit_data_section(lines, "B", data["B"], 0x10000)
    emit_data_section(lines, "C", data["C"], 0x20000)
    path.write_text("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser(description="Generate one random RVV program and its Spike golden")
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--out-dir", type=pathlib.Path, default=None)
    ap.add_argument("--family", default=None,
                    choices=[f[0] for f in FAMILIES],
                    help="force the element family instead of seed mod 4")
    args = ap.parse_args()

    seed = args.seed
    rng = random.Random(seed * 0x9E3779B1 + 0x5A17)
    family = FAMILIES[seed % len(FAMILIES)] if args.family is None else \
        next(f for f in FAMILIES if f[0] == args.family)
    outdir = args.out_dir or pathlib.Path("build/rand_diff") / ("seed%d" % seed)
    outdir.mkdir(parents=True, exist_ok=True)

    esize = family[1]
    # N is chosen above Aurora's vlmax (256 at e64, 512 at e32) so the strip-mined loop runs at
    # least two strips in the RTL as well as in Spike (whose vlmax is smaller), and it is not a
    # multiple of 64 so the last strip is partial on both but at different lengths.  N is even for
    # the 32-bit families so an element pair is a whole 64-bit image word.
    if esize == 4:
        n = rng.randrange(513, 641)
        if n % 2:
            n += 1
        while n % 64 == 0:
            n += 2
    else:
        n = rng.randrange(257, 321)
        while n % 64 == 0:
            n += 1

    ops = []
    n_ops = rng.randint(2, 4)
    for k in range(n_ops):
        mn = rng.choice(family[2])
        vd = 3 if k == n_ops - 1 else rng.randint(1, 3)
        vs2 = rng.randint(1, 3)
        vs1 = rng.randint(1, 3)
        ops.append((mn, vd, vs2, vs1))

    data = {name: element_words(rng, family, n) for name in ("A", "B", "C")}

    src = outdir / "rand.S"
    build_program(src, family, n, ops, data)

    cross = resolve_cross()
    spike = resolve_spike()

    elf = outdir / "rand.elf"
    subprocess.run(
        [cross + "gcc", "-march=rv64gcv", "-mabi=lp64d", "-nostdlib", "-nostartfiles",
         "-fno-pic", "-fno-pie", "-no-pie", "-Wl,--build-id=none",
         "-Wl,--no-warn-rwx-segments", "-Wl,-Ttext-segment=0x80000000",
         "-Wl,--section-start=.data=0x80010000", "-Wl,-e,_start",
         "-o", str(elf), str(src)],
        check=True, capture_output=True, text=True)

    nm = subprocess.run([cross + "nm", str(elf)], check=True, capture_output=True, text=True).stdout
    syms = {}
    for line in nm.splitlines():
        parts = line.split()
        if len(parts) == 3:
            syms[parts[2]] = parts[0]
    if "loop" not in syms or "done" not in syms:
        sys.exit("gen_random_diff: loop/done labels missing from the ELF symbol table")
    for name, want in (("A", A_BASE), ("B", B_BASE), ("C", C_BASE)):
        got = int(syms.get(name, "0"), 16)
        if got != want:
            sys.exit("gen_random_diff: %s linked at 0x%x, not 0x%x" % (name, got, want))

    # Loop body instruction words, filtered to the vector fetch/load/store space.
    dis = subprocess.run(
        [cross + "objdump", "-d", "--start-address=0x" + syms["loop"],
         "--stop-address=0x" + syms["done"], str(elf)],
        check=True, capture_output=True, text=True).stdout
    words = []
    for line in dis.splitlines():
        m = re.match(r"^\s*[0-9a-f]+:\s+([0-9a-f]{8})\s", line)
        if not m:
            continue
        w = int(m.group(1), 16)
        opcode = w & 0x7f
        funct3 = (w >> 12) & 0x7
        want_load_f3 = 6 if esize == 4 else 7
        if opcode == 0x57 or (opcode in (0x07, 0x27) and funct3 == want_load_f3):
            words.append(w)
    want_words = 5 + len(ops)   # vsetvli + 3 loads + ops + 1 store
    if len(words) != want_words:
        sys.exit("gen_random_diff: extracted %d vector words, expected %d" %
                 (len(words), want_words))
    (outdir / "loop.hex").write_text("".join("%08x\n" % w for w in words))

    # Input images and the pre-run C image.
    for name in ("A", "B", "C"):
        (outdir / (name.lower() + ".hex")).write_text(
            "".join("%016x\n" % w for w in data[name]))

    nwords = n * esize // 8
    cmds = outdir / "spike.cmds"
    with cmds.open("w") as f:
        f.write("until pc 0 0x%s\n" % syms["done"])
        for i in range(nwords):
            f.write("mem 0x%x\n" % (C_BASE + 8 * i))
        f.write("quit\n")
    env = os.environ.copy()
    if not shutil.which("dtc"):
        # Spike shells out to dtc.  Put the usual local build directories on PATH before giving up.
        for cand in ("/tmp/opencode/bin",):
            if os.path.isfile(os.path.join(cand, "dtc")):
                env["PATH"] = cand + ":" + env.get("PATH", "")
                break
    sp = subprocess.run([spike, "--isa=rv64gcv", "-d", "--debug-cmd=" + str(cmds), str(elf)],
                        capture_output=True, text=True, env=env, check=False)
    log = outdir / "spike.log"
    log_text = sp.stdout + sp.stderr
    log.write_text(log_text)
    if "Failed to run dtc" in log_text:
        sys.exit("gen_random_diff: spike could not run dtc (put dtc on PATH)")
    golden = [m.group(1) for m in
              (re.match(r"^0x([0-9a-f]{16})$", l) for l in log_text.splitlines()) if m]
    golden = [g.lower() for g in golden][:nwords]
    if len(golden) != nwords:
        sys.exit("gen_random_diff: expected %d words of C from Spike, got %d (see %s)" %
                 (nwords, len(golden), log))
    (outdir / "golden.hex").write_text("".join(g + "\n" for g in golden))

    argsfile = outdir / "args"
    argsfile.write_text(
        "+rand=1 +rand_seed=%d +rand_n=%d +rand_elem=%d "
        "+rand_a=%s +rand_b=%s +rand_c=%s +rand_gold=%s +rand_loop=%s\n" %
        (seed, n, esize,
         outdir / "a.hex", outdir / "b.hex", outdir / "c.hex",
         outdir / "golden.hex", outdir / "loop.hex"))
    opstr = " ".join("%s v%d,v%d,v%d" % o for o in ops)
    print("seed=%d family=%s n=%d elem=%d ops=%s words=%d dir=%s" %
          (seed, family[0], n, esize, opstr, len(words), outdir))


if __name__ == "__main__":
    main()
