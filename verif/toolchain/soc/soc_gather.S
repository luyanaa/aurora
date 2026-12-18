# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# The first kernel in this repository that uses both memory units: C[i] = A[idx[i]] + B[i].
#
# Every kernel before this one is unit-stride from end to end, which means every one of them is a
# measurement of the HBLSU alone; the HOLSU is dispatched by nothing and the mutual exclusion between
# the two units (sxrv_backend's `unit_ready`, reports/15 section 15.87) never costs a cycle because only
# one of them ever wants the bus. This kernel wants both in the same strip:
#
#     vle64.v     v3, (idx)      the offsets, unit-stride        -> HBLSU
#     vle64.v     v2, (b)        the right-hand side, unit-stride -> HBLSU
#     vluxei64.v  v1, (a), v3    the gather                       -> HOLSU
#     vfadd.vv    v1, v1, v2
#     vse64.v     v1, (c)
#
# so the two units are asked for work in every one of the NSTRIP strips and the exclusion shows up as
# time rather than as an argument.
#
# Three deliberate choices:
#
#   * The gather's base register (a) is *not* advanced between strips. A[ ] is one 8 KiB array of 1024
#     binary64 values and the offsets are absolute within it, so each strip gathers from the whole array
#     - a random pattern with no spatial locality to coalesce, which is the hard case for the unit and
#     the one a CSR SpMV-shaped kernel actually presents. Advancing the base would make each strip's
#     gather a permuted window over a fresh 2 KiB, which is a different and easier measurement.
#   * The offsets are *byte* offsets, which is what the ISA defines for an indexed load, and they are
#     multiples of eight so no element is misaligned. The testbench fills them.
#   * The index vector is loaded first, in the same strip, so the gather depends on a load that was
#     issued two instructions earlier. That dependency is the point: it is where the two memory units
#     have to hand work to each other, and where an ordering bug between them would show.
#
# The expected result, with A[j] = j and B[i] = 1.0 filled by the testbench, is C[i] = idx[i] + 1.0.
# idx[i] = (7 i) mod 1024 is not monotonic, is not a multiple of the strip length, and hits every
# element of A exactly seven times over the whole kernel, so a lane permutation or a coalescer that
# collapses two addresses into one cannot land on the right answer by accident.

.option norvc
.section .text
.globl _start

.equ DONE_ADDR,  0x80001000
.equ FAIL_ADDR,  0x80001008
.equ SCRATCH,    0x80001800
.equ DONE_MAGIC, 0x600D1EAF

#ifndef VL
#define VL      256
#endif
#ifndef NSTRIP
#define NSTRIP  4
#endif
#ifndef A_ADDR
#define A_ADDR  0x80002000
#endif
#ifndef B_ADDR
#define B_ADDR  0x80004000
#endif
#ifndef C_ADDR
#define C_ADDR  0x80006000
#endif
#ifndef IDX_ADDR
#define IDX_ADDR 0x80008000
#endif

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

    li      s0, IDX_ADDR
    li      t0, A_ADDR              # gather base, held for the whole kernel
    li      t1, B_ADDR
    li      t2, C_ADDR
    li      t3, NSTRIP
    li      t4, VL

1:
    vsetvli t5, t4, e64, m1, ta, ma
    beqz    t5, fail_vset
    vle64.v      v3, (s0)           # byte offsets for this strip's elements
    vle64.v      v2, (t1)           # B
    vluxei64.v   v1, (t0), v3       # A[idx]
    vfadd.vv     v1, v1, v2
    vse64.v      v1, (t2)

    # Every pointer except the gather's base advances by the *active* length vsetvli returned.
    slli    t6, t5, 3
    add     s0, s0, t6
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
    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    fence.i
3:  j       3b
