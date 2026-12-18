# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# soc_dual - two independent output streams from the same two inputs.
#
# C[i] = A[i] + B[i]   and   D[i] = A[i] - B[i], 1024 binary64 elements each.
#
# Why a second kernel. soc_stream is a single chain - load, load, add, store - and chains a
# dependent sequence: the store cannot be dispatched until the add before it is, and the add
# cannot run before the loads' groups arrive. `dual` is therefore zero in that kernel no matter
# how well the dispatch rule behaves, and the 1i-2p design it is supposed to measure is never
# exercised. This kernel puts a *compute* and a *store* in reach of the two ports at the same
# time: both outputs depend on the same two loads, so once the loads' first groups are in, the
# subtract is ready while the add's store is still draining. The measurement it produces is the
# one the architecture argument rests on.
#
# The values are chosen to be exact in binary64 (A[i] = i, B[i] = 2i, so C[i] = 3i and D[i] = -i)
# and distinct per element, so an off-by-one strip, a swapped array or a permuted lane fails a
# comparison rather than landing on the right answer by luck.
#
#   A at 0x8000_2000, B at 0x8000_4000, C at 0x8000_6000, D at 0x8000_A000, 8 KiB each.
#   D is not at 0x8000_8000 because the scratch word the sentinel uses lives at 0x8000_9000 and
#   an 8 KiB D starting there would overlap it - which the first run caught as one wrong element.
#
# VL is VLMAX on purpose: below ELEMS_PER_LANE an operation never leaves lane 0 (reports/15
# section 15.43 measured what that costs).

.option norvc
.section .text
.globl _start

.equ DONE_ADDR,  0x80001000
.equ FAIL_ADDR,  0x80001008
.equ A_ADDR,     0x80002000
.equ B_ADDR,     0x80004000
.equ C_ADDR,     0x80006000
.equ D_ADDR,     0x8000A000
.equ SCRATCH,    0x80009000
.equ DONE_MAGIC, 0x600D1EAF

.equ VL,         256                 # elements per strip: VLMAX at SEW64/LMUL1
.equ NSTRIP,     4                   # 4 * 256 = 1024 elements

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
    li      t0, SCRATCH
    li      t1, 0x1234ABCD5678
    sd      t1, 0(t0)
    ld      t2, 0(t0)
    bne     t1, t2, fail_scalar

    li      t0, A_ADDR
    li      t1, B_ADDR
    li      t2, C_ADDR
    li      s0, D_ADDR
    li      t3, NSTRIP
    li      t4, VL

    # vsetvli stays inside the loop: it is the only instruction that writes vector state, it runs
    # once per strip with the same vtype, and the speculative vtype cache is what has to keep up.
1:
    vsetvli t5, t4, e64, m1, ta, ma
    beqz    t5, fail_vset
    vle64.v v1, (t0)
    vle64.v v2, (t1)
    vfadd.vv v3, v1, v2
    vfsub.vv v4, v1, v2
    # The two stores are in program order behind the two computes, but nothing in the second
    # store depends on the first: the queue may dispatch vse64 v3 to the memory unit while vfsub
    # v4 still occupies the compute unit, which is the overlap this kernel exists to measure.
    vse64.v v3, (t2)
    vse64.v v4, (s0)

    slli    t6, t5, 3
    add     t0, t0, t6
    add     t1, t1, t6
    add     t2, t2, t6
    add     s0, s0, t6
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
