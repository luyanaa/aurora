# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# A STREAM-triad-shaped vector kernel, written to be run in Spike and, instruction for
# instruction, on the SX-RV RTL. It is the first program in this repository that is not a
# directed test: it is compiled by a real toolchain, uses the real encodings, and its result is
# whatever the machine computes.
#
#   for i in [0, N):  C[i] = A[i] * B[i] + C[i]
#
# with A[i] = i, B[i] = 3, C[i] = 2i as IEEE-754 binary64, so the answer is 5i - exactly
# representable, which means the comparison between Spike and the RTL is exact and does not need
# a tolerance. The fill loop converts integers with fcvt.d.l rather than storing the integers: a
# 64-bit pattern of 3 is not 3.0 to a floating-point datapath, it is a denormal, and vfmacc then
# underflows the product to zero. The first version of this file made exactly that mistake.
#
# Three properties are deliberate:
#
#   * Strip-mined. The loop asks vsetvli for the whole remaining length and steps by whatever vl
#     it gets, so the result does not depend on VLEN. Spike's default VLEN is 128 bits (two
#     elements); SX-RV's is 16384 (256). The same binary must produce the same array in both,
#     and that is the whole point of a differential run.
#   * N = 300 is not a multiple of either vlmax, so the final iteration is a partial one: the
#     path where a lane ends inside a beat and the store has to be strobed byte-exactly.
#   * Only .vv forms. vfmacc.vf would be the natural way to write DAXPY with a scalar, but the
#     lane datapath here implements the .vv forms only, and B as a vector keeps the program
#     inside the subset that actually exists. A binary that needs .vf should trap, not be
#     silently approximated.
#
# The program never returns: it spins at `done`, and scripts/run_spike_golden.sh advances Spike
# to that label and dumps C. There is no tohost handshake because the harness needs the array,
# not an exit code.

.equ N,      300
.equ A_BASE, 0x80010000
.equ B_BASE, 0x80020000
.equ C_BASE, 0x80030000

        .section .text.start, "ax"
        .globl _start
_start:
        # mstatus.FS and mstatus.VS must be non-zero before any FP or vector instruction:
        # architectural state that is off traps. Spike enforces it; a machine that quietly
        # ignored it would hide the omission until the first real hart ran the binary.
        li      t0, (3 << 13) | (3 << 9)
        csrs    mstatus, t0
        li      t0, A_BASE
        li      t1, B_BASE
        li      t2, C_BASE
        li      t3, 0                     # i
        li      t4, N
        li      a7, 3
        fcvt.d.l fs1, a7                  # 3.0
fill:
        slli    t5, t3, 3                 # byte offset
        fcvt.d.l fs0, t3                  # (double)i
        add     t6, t0, t5
        fsd     fs0, 0(t6)                # A[i] = i
        add     t6, t1, t5
        fsd     fs1, 0(t6)                # B[i] = 3
        slli    t5, t3, 1                 # 2i
        fcvt.d.l fs0, t5                  # (double)(2i)
        slli    t5, t3, 3
        add     t6, t2, t5
        fsd     fs0, 0(t6)                # C[i] = 2i
        addi    t3, t3, 1
        blt     t3, t4, fill

        li      a0, N                     # AVL: everything left
        li      a1, A_BASE
        li      a2, B_BASE
        li      a3, C_BASE
loop:
        beqz    a0, done
        vsetvli t0, a0, e64, m1, ta, ma
        vle64.v v1, (a1)
        vle64.v v2, (a2)
        vle64.v v3, (a3)
        vfmacc.vv v3, v1, v2              # v3 = v1 * v2 + v3
        vse64.v v3, (a3)
        sub     a0, a0, t0
        slli    t5, t0, 3
        add     a1, a1, t5
        add     a2, a2, t5
        add     a3, a3, t5
        j       loop
done:
        j       done
