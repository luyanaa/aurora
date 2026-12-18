# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# soc_pipe.S - soc_stream.S's arithmetic, software-pipelined and two operations deep, to put two
# different functional units in reach of the two dispatch ports in the same cycle.
#
# soc_stream.S is a chain: load A, load B, add, store, advance. Every operation waits for the one
# before it, so a strip costs 38 + 38 + 133 + 47 = 256 cycles of which 133 are computation, and the
# memory unit is idle while the lanes work while the lanes are idle while memory works. Report 15
# section 15.54 measured exactly that (197 to 259 cycles per strip against 133 of arithmetic) and
# named it as the next factor of two.
#
# This kernel changes the *schedule*, not the arithmetic:
#
#   strip n:   C[n] = A[n] + B[n]        (the computation)
#              load A[n+1], load B[n+1]  (younger than the computation, older than its store)
#              store C[n]                (older than the next strip's loads)
#
# so that, when the store of strip n finally becomes the oldest entry in the queue and dispatches,
# the computation of strip n+1 is already eligible: it reads the loads of strip n+1, which have
# completed by then, and it is on a different unit (the vector ALU) than the store (HBLSU). That is
# precisely the pairing the second dispatch port exists for, and `dual` has counted zero of them on
# every kernel so far.
#
# The store of strip n is placed *after* the two loads of strip n+1 for a reason that is a
# property of this machine and not of the program: the queue lets a store dispatch only when it is
# the oldest entry (report 15 section 15.47), and it lets a memory operation pass an older
# undispatched memory operation only if that older one has been dispatched. Ordering the loads
# before the store is therefore the only order in which the loads and the store are both reached
# while the lanes are still working.
#
# Destination registers alternate (v3, v6, v9, v12) rather than being reused, because a
# store dispatching in the same cycle as a computation is refused when the store reads the same
# architectural register the computation writes: the rule that keeps an operand read from moving
# past a write. With alternating registers the pairing is legal, and the alternation is free.
#
# Four strips of 256 binary64 elements, fully unrolled: a loop would have to rotate four register
# sets and pay a vsetvli per iteration for no gain in what is being measured, and the last strip has
# no successor to load, which an unrolled body expresses without a bound check.
#
# Data are laid out exactly as in soc_stream.S: A at +0x2000, B at +0x4000, C at +0x6000, 8 KiB
# each, A[i] = i and B[i] = 2i, so C[i] = 3i and the testbench's expectation is the same one.
#
# What it measures, and what it does not. The schedule removes the strip's serialization: a strip is
# 128 cycles here against 197 to 259 in soc_stream.S, the kernel runs 1 046 cycles against 1 340, and
# the vector side is never idle inside the loop (report 15 section 15.55). What it does *not* buy is
# a paired dispatch: the second port never fires on this kernel, and the section shows from the
# dispatch trace that it cannot - whenever a load is eligible the computation behind it is not yet
# eligible, and whenever a computation is eligible the store that could pair with it is still gated
# on the older chain completing. A second port needs a second unit to be free at the same moment as
# a second operation is ready, and with one memory context and one vector ALU the two never coincide.
# The kernel is kept because the schedule is worth 22% on its own, and because it is the instrument
# that turns `dual = 0` from an unexplained count into a structural statement.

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
.equ STRIDE,     2048                # VL * 8: one strip of binary64 elements, in bytes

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

    # One base register per strip per array, because a unit-stride load's only address is its
    # base: RVV has no displacement form. Twelve registers, computed once, so that no scalar
    # instruction sits between a computation and the store it is meant to overlap.
    li      s0,  A_ADDR
    li      s1,  A_ADDR + STRIDE
    li      s2,  A_ADDR + 2 * STRIDE
    li      s3,  A_ADDR + 3 * STRIDE
    li      s4,  B_ADDR
    li      s5,  B_ADDR + STRIDE
    li      s6,  B_ADDR + 2 * STRIDE
    li      s7,  B_ADDR + 3 * STRIDE
    li      s8,  C_ADDR
    li      s9,  C_ADDR + STRIDE
    li      s10, C_ADDR + 2 * STRIDE
    li      s11, C_ADDR + 3 * STRIDE

    li      t4, VL
    vsetvli t5, t4, e64, m1, ta, ma
    beqz    t5, fail_vset

    # Prologue: the first strip's inputs, so that the body has a computation to overlap with.
    vle64.v  v1, (s0)
    vle64.v  v2, (s4)

    # Strip 0: compute, then its successor's inputs, then its own store.
    vfadd.vv v3, v1, v2
    vle64.v  v4, (s1)
    vle64.v  v5, (s5)
    vse64.v  v3, (s8)

    # Strip 1.
    vfadd.vv v6, v4, v5
    vle64.v  v7, (s2)
    vle64.v  v8, (s6)
    vse64.v  v6, (s9)

    # Strip 2.
    vfadd.vv v9, v7, v8
    vle64.v  v10, (s3)
    vle64.v  v11, (s7)
    vse64.v  v9, (s10)

    # Strip 3: nothing left to prefetch.
    vfadd.vv v12, v10, v11
    vse64.v  v12, (s11)

#ifdef REPEAT2
    # A second pass over the same four strips (report 15 section 15.91). The image's purpose is to
    # measure a cadence, and four store completions do not settle one: the last strip has nothing to
    # prefetch and its successor is the epilogue. The second pass repeats the addresses, which keeps
    # the arrays and the testbench's check unchanged and adds a write-after-write against data the
    # first pass may still be draining - the result is the same values, so the check still holds.
    vle64.v  v13, (s0)
    vle64.v  v14, (s4)
    vfadd.vv v15, v13, v14
    vle64.v  v16, (s1)
    vle64.v  v17, (s5)
    vse64.v  v15, (s8)

    vfadd.vv v18, v16, v17
    vle64.v  v19, (s2)
    vle64.v  v20, (s6)
    vse64.v  v18, (s9)

    vfadd.vv v21, v19, v20
    vle64.v  v22, (s3)
    vle64.v  v23, (s7)
    vse64.v  v21, (s10)

    vfadd.vv v24, v22, v23
    vse64.v  v24, (s11)
#endif

    # Done. fence.i flushes the write-back D$ so the testbench's back-door read of the flag sees
    # it; it is an end-of-program barrier in this configuration (DcacheFlushOnFenceI = 1) rather
    # than a delay.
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
