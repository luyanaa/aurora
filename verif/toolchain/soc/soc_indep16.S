# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# soc_indep16.S - soc_indep.S with sixteen independent adds a strip instead of eight, which is how the
# per-operation cost is separated from a per-strip one: if a strip costs twice as much, the cost is
# per operation and nothing is being amortized (report 15 section 15.96).
#
# Every kernel measured so far overlaps independent work: `stream` has two loads and an add that do
# not depend on each other, `pipe` schedules a strip's store behind the next strip's loads, and the
# gather's only serial part is the index. That means none of them can tell the difference between a
# machine that starts an operation as soon as its *operands' elements* are ready and one that waits
# for the whole producing instruction to retire - reports/15 section 15.86 found zero refused
# element reads because those kernels never ask for an element early.
#
# Each strip here is
#
#       v1 = A     v2 = B
#       v3 .. v10 = v1 + v2   (eight adds, eight destinations, no dependency between them)
#       C  = v10
#
# The datapath work is identical to soc_chain.S - eight vector adds of a full strip each, 64 elements
# per lane - and the result is A + B = 3i, which is the same expectation `stream` uses. The difference
# is that no add reads what another writes. Comparing the two cycles per strip separates "the
# datapath is the limit" from "the dependency is the limit": if both cost the same, the chain is
# overlapped and a dependent add costs what an independent one does.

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
.equ K,          16                  # independent adds per strip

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
    # Eight adds that read the same two registers and write eight different ones, so none of them
    # depends on any other. Same datapath work as the chain, no dependency.
    vfadd.vv v3,  v1, v2
    vfadd.vv v4,  v1, v2
    vfadd.vv v5,  v1, v2
    vfadd.vv v6,  v1, v2
    vfadd.vv v7,  v1, v2
    vfadd.vv v8,  v1, v2
    vfadd.vv v9,  v1, v2
    vfadd.vv v10, v1, v2
    vfadd.vv v11, v1, v2
    vfadd.vv v12, v1, v2
    vfadd.vv v13, v1, v2
    vfadd.vv v14, v1, v2
    vfadd.vv v15, v1, v2
    vfadd.vv v16, v1, v2
    vfadd.vv v17, v1, v2
    vfadd.vv v18, v1, v2
    vse64.v  v18, (t2)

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
