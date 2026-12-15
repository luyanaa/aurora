# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# The same shape as rvv_triad.S, one element width down: a strip-mined 32-bit integer add that
# runs in Spike and, instruction for instruction, on the SX-RV RTL.
#
#   for i in [0, N):  C[i] = A[i] + B[i]
#
# with A[i] = i and B[i] = 3 as int32, so C[i] = i + 3 exactly, with no rounding and no tolerance.
#
# Why integers rather than binary32: the lane datapath has no packed binary32 datapath yet, and a
# program it cannot execute would test the fault path rather than the width. The property under
# test is the *element width* - four-byte loads, stores and ALU lanes - and integer arithmetic
# exercises exactly that.
#
# What this program is for, in one sentence: it is the first time a 4-byte element travels from a
# toolchain-encoded instruction through the decoder, the loader, the lane, the store and back to
# memory, with a second implementation of the ISA saying what the answer should be.
#
# N = 300 is not a multiple of either machine's vlmax, so the last iteration is partial - the case
# where a lane ends in the middle of a granule and the store has to be strobed byte-exactly.
#
# The program never returns: it spins at `done`, and scripts/run_spike_golden32.sh advances Spike to
# that label and dumps C.

.equ N,      300
.equ A_BASE, 0x80010000
.equ B_BASE, 0x80020000
.equ C_BASE, 0x80030000

        .section .text.start, "ax"
        .globl _start
_start:
        # mstatus.VS must be non-zero before any vector instruction: architectural state that is
        # off traps. Spike enforces it, and a machine that ignored it would hide the omission.
        li      t0, (3 << 13) | (3 << 9)
        csrs    mstatus, t0
        li      t0, A_BASE
        li      t1, B_BASE
        li      t2, C_BASE
        li      t3, 0                     # i
        li      t4, N
        li      t6, 3
fill:
        slli    t5, t3, 2                 # byte offset: four bytes per element
        add     a4, t0, t5
        sw      t3, 0(a4)                 # A[i] = i
        add     a4, t1, t5
        sw      t6, 0(a4)                 # B[i] = 3
        slli    a5, t3, 1                 # 2i
        add     a4, t2, t5
        sw      a5, 0(a4)                 # C[i] = 2i
        addi    t3, t3, 1
        blt     t3, t4, fill

        li      a0, N                     # AVL: everything left
        li      a1, A_BASE
        li      a2, B_BASE
        li      a3, C_BASE
loop:
        beqz    a0, done
        vsetvli t0, a0, e32, m1, ta, ma
        vle32.v v1, (a1)
        vle32.v v2, (a2)
        vadd.vv v3, v1, v2
        vse32.v v3, (a3)
        sub     a0, a0, t0
        slli    t5, t0, 2
        add     a1, a1, t5
        add     a2, a2, t5
        add     a3, a3, t5
        j       loop
done:
        j       done
