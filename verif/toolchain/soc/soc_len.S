# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# soc_len.S - the same loop kernel, parameterised by length.
#
# soc_stream.S is kept exactly as it was measured with, because its cycle count is an anchor that
# earlier sections of reports/15 quote. This file is that program with the four constants a length
# sweep varies lifted into preprocessor macros, so 1K / 4K / 16K / 64K come from one source with
# nothing differing between them but the numbers. Built with no -D it must reproduce
# soc_stream.hex byte for byte; the Makefile target that builds it checks that.
#
# soc_stream.S - the first *loop* that runs on CVA6 + Aurora.
#
# soc_smoke.S proved that one vector instruction issued by a real core produces the right bytes.
# It could not prove anything about a loop, and a loop is where the two things this project cares
# about actually appear:
#
#   * strip-mining. vl is set by vsetvli from a scalar register, once per strip, and the pointers
#     are advanced by vl * sizeof(elem) - not by a constant. A machine that ignores vl, or that
#     advances by the vector length instead of the active length, produces the first strip
#     correctly and everything after it wrong.
#   * the lifetime of a physical register across an unknown number of iterations. Each strip
#     allocates three (v1, v2, v3) and gives them back when it retires. Four strips is 12
#     allocations against a free list of 32, so a register that is not returned, or returned
#     twice, still ends the run within a few strips - which is what report 15 section 15.39 found
#     in the twelve-instruction program and could not have found without a loop.
#   * the lane geometry. VL is VLMAX here on purpose: with ELEMS_PER_LANE = 64 and a strip of 64
#     elements the whole operation fits in lane 0's slice and three quarters of the machine never
#     runs. reports/15 section 15.43 measured that as 4468 cycles; the full-length strip is 1870.
#
# The kernel is STREAM's "add": C[i] = A[i] + B[i] over 1024 binary64 elements. It is not the
# Triad form (a[i] = b[i] + scalar*c[i]) because that needs a scalar broadcast into a vector
# register - vfmv.v.f or the .vf forms of the arithmetic - and neither is in the datapath yet.
# What the Triad form would add is one more source operand class; what it would not add is another
# way to exercise the loop, the strip-mine or the rename.
#
# Data are placed so that the three arrays do not share a page: A at +0x0000, B at +0x2000,
# C at +0x4000, 8 KiB each. The values are chosen to be exact in binary64 (A[i] = i, B[i] = 2i,
# so C[i] = 3i for every i below 2^51) and to be distinguishable from each other element by
# element, so an off-by-one strip, a swapped array or a lane permutation all fail the comparison
# rather than landing on the right answer.
#
# The scalar core never touches A, B or C. That is deliberate: the D$ is write-back and the
# vector unit is a separate bus master, so a scalar store to a line the vector unit reads is not
# visible (report 15 section 15.38). The arrays come in through the testbench's back door and go
# out the same way. What this program measures is therefore the interaction the hardware actually
# has: CVA6 as an instruction and address generator, and the vector backend as the data path.

.option norvc
.section .text
.globl _start

.equ DONE_ADDR,  0x80001000
.equ FAIL_ADDR,  0x80001008
.equ SCRATCH,    0x80009000
.equ DONE_MAGIC, 0x600D1EAF

# The four things a length sweep varies, as preprocessor macros so one source builds every point:
# the strip count (and so the element count, VL x NSTRIP), the elements per strip, and where the
# three arrays live. The defaults are the 1024-element program, and building with no -D must
# produce the same image as soc_stream.S - `make soc-prog-len` checks that by comparing the hex.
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
#ifdef UMODE
    # Long user-mode stream: M-mode grants PMP permission for all memory, points mepc at the
    # loop with MPP = U and mrets.  The same scalar sentinel and the same strip-mined loop then
    # run with the privilege level at U for the whole kernel; any non-delegated trap is caught
    # by u_trap and records (mcause << 32) | FAIL_TRAP_U before stopping.
    li      t0, -1
    csrw    pmpaddr0, t0
    li      t0, 0x0F
    csrw    pmpcfg0, t0
    la      t0, u_trap
    csrw    mtvec, t0
    la      t0, umode_start
    csrw    mepc, t0
    csrr    t0, mstatus
    li      t1, ~(3 << 11)
    and     t0, t0, t1
    csrw    mstatus, t0
    mret
    .balign 4
u_trap:
    csrr    t0, mcause
    slli    t0, t0, 32
    ori     t0, t0, 4
    li      t1, FAIL_ADDR
    sd      t0, 0(t1)
    li      t1, DONE_ADDR
    li      t2, DONE_MAGIC
    sd      t2, 0(t1)
    fence.i
u_trap_spin:
    j       u_trap_spin
umode_start:
#endif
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

    # One strip per iteration. vsetvli stays inside the loop on purpose: it is the only
    # instruction that writes vector state, it is executed sixteen times with the same vtype, and
    # the speculative vtype cache on the CVA6 side is exactly the thing that has to keep up.
1:
    vsetvli t5, t4, e64, m1, ta, ma
    beqz    t5, fail_vset
    vle64.v v1, (t0)
    vle64.v v2, (t1)
    vfadd.vv v3, v1, v2
    vse64.v v3, (t2)

    # Advance by the *active* length, which vsetvli returned in t5, not by VL and not by VLMAX.
    slli    t6, t5, 3
    add     t0, t0, t6
    add     t1, t1, t6
    add     t2, t2, t6
    addi    t3, t3, -1
    bnez    t3, 1b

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
