# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# soc_chain.S - the dependent chain, which is the one benchmark every other kernel in this report
# avoids on purpose.
#
# Every kernel measured so far overlaps independent work: `stream` has two loads and an add that do
# not depend on each other, `pipe` schedules a strip's store behind the next strip's loads, and the
# gather's only serial part is the index. That means none of them can tell the difference between a
# machine that starts an operation as soon as its *operands' elements* are ready and one that waits
# for the whole producing instruction to retire - reports/15 section 15.86 found zero refused
# element reads because those kernels never ask for an element early.
#
# This kernel asks. Each strip is
#
#       v1 = A            v2 = B
#       v1 = v1 + v2      (K times, each depending on the one before)
#       C  = v1
#
# so the strip's time is set by the dependent latency of the vector add and by whether operation k+1
# can start while operation k is still writing elements. Fully chained, the strip costs the datapath
# depth of one operation (64 elements per lane at four lanes) plus (K-1) times the per-element
# latency; unchained, it costs K times the datapath depth plus a producer-completion wait each time.
# The two are far apart and the run tells them apart by its cycle count alone.
#
# K is 8, and the data make the result checkable: with A[i] = i and B[i] = 2i, C[i] = (1 + 2K) i =
# 17 i, exact in binary64 for every element here. The testbench's `chain` kernel branch checks that
# against the same three arrays the other kernels use, so nothing new is needed to compare it.

.option norvc
.section .text
.globl _start

.equ DONE_ADDR,  0x80001000
.equ FAIL_ADDR,  0x80001008
.equ A_ADDR,     0x80002000
.equ B_ADDR,     0x80004000
.equ C_ADDR,     0x80006000
.equ SCRATCH,    0x80009000
.equ DONE_MAGIC, 0x600D1EAF

.equ VL,         256                 # elements per strip: VLMAX at SEW64/LMUL1
.equ NSTRIP,     4                   # 4 * 256 = 1024 elements
.equ K,          8                   # dependent adds per strip

.equ FAIL_SCALAR, 1
.equ FAIL_VSET,   2

_start:
    # The ISA says an FP or vector instruction raises an illegal-instruction exception while
    # `mstatus.FS` or `mstatus.VS` is Off, and both fields reset to Off. An operating system sets
    # them when it allocates floating-point or vector state to a thread; a bare-metal program has to
    # set them itself, which these images did not do until report 15 section 15.92. Dirty (3) for
    # both is legal, needs no further maintenance, and is what the differential's Spike reference
    # used to need in a prelude of its own.
    li      t0, (3 << 13) | (3 << 9)
    csrs    mstatus, t0
    # A scalar sentinel first: if this fails, nothing after it is measuring the vector unit.
    li      t0, SCRATCH
    li      t1, 0x1234ABCD5678
    sd      t1, 0(t0)
    ld      t2, 0(t0)
    bne     t1, t2, fail_scalar

    li      t0, A_ADDR
    li      t1, B_ADDR
    li      t2, C_ADDR
    li      t3, NSTRIP
    li      t4, VL

1:
    vsetvli t5, t4, e64, m1, ta, ma
    beqz    t5, fail_vset
    vle64.v  v1, (t0)                # A
    vle64.v  v2, (t1)                # B
    # K dependent adds. Each one's destination is its own source, so operation k+1 cannot begin
    # until element i of operation k exists - which is exactly the chaining question.
    vfadd.vv v1, v1, v2
    vfadd.vv v1, v1, v2
    vfadd.vv v1, v1, v2
    vfadd.vv v1, v1, v2
    vfadd.vv v1, v1, v2
    vfadd.vv v1, v1, v2
    vfadd.vv v1, v1, v2
    vfadd.vv v1, v1, v2
    vse64.v  v1, (t2)

    slli    t6, t5, 3
    add     t0, t0, t6
    add     t1, t1, t6
    add     t2, t2, t6
    addi    t3, t3, -1
    bnez    t3, 1b

    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    fence.i
2:  j       2b

fail_scalar:
    li      a0, FAIL_SCALAR
    j       fail
fail_vset:
    li      a0, FAIL_VSET
fail:
    li      t0, FAIL_ADDR
    sd      a0, 0(t0)
    j       fail
