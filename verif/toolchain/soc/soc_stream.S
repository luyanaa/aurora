# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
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
.equ A_ADDR,     0x80002000
.equ B_ADDR,     0x80004000
.equ C_ADDR,     0x80006000
#ifdef SMODE
# The scalar sentinel needs a word the S-mode page table maps, and SCRATCH (page 9) deliberately
# is not one. Park it next to SSTAT in the flag page instead of mapping another page.
.equ SCRATCH,    0x80001018
#else
.equ SCRATCH,    0x80009000
#endif
.equ DONE_MAGIC, 0x600D1EAF

.equ VL,         256                 # elements per strip: VLMAX at SEW64/LMUL1, so every lane works
.equ NSTRIP,     4                   # 4 * 256 = 1024 elements

.equ FAIL_SCALAR, 1
.equ FAIL_VSET,   2

# The S-mode image's own words. SSTAT is the page-fault record the testbench reads back: the two
# causes the program expects to see and how many traps it took. The three page tables are 4 KiB
# each and sit past the arrays, inside the 16 MiB the memory model answers for.
.equ SSTAT,      0x80001010
.equ PT_L0,      0x8000A000
.equ PT_L1,      0x8000B000
.equ PT_ROOT,    0x8000C000
.equ FAIL_SMODE, 5                   # the page faults the controls require did not happen
.equ FAIL_TRAP,  6                   # a trap that is not a load or store page fault

_start:
    # The ISA says an FP or vector instruction raises an illegal-instruction exception while
    # `mstatus.FS` or `mstatus.VS` is Off, and both fields reset to Off. An operating system sets
    # them when it allocates floating-point or vector state to a thread; a bare-metal program has to
    # set them itself, which these images did not do until report 15 section 15.92. Dirty (3) for
    # both is legal, needs no further maintenance, and is what the differential's Spike reference
    # used to need in a prelude of its own.
    li      t0, (3 << 13) | (3 << 9)
    csrs    mstatus, t0
#ifdef SET_SATP
    # Report 15 section 15.94: ask the machine for Sv39 paging *without* a page table. A machine that
    # honours satp would page-fault on the first access; this image is how the DUT's silence on the
    # subject is demonstrated rather than asserted. MODE = 8 (Sv39), PPN = 0x80000, ASID = 0.
    li      t0, (8 << 60) | (0x80000 << 0)
    csrw    satp, t0
#endif
#ifdef SMODE
    # Report 15 section 15.100.1: the matrix row that says "S-mode, Sv39, invalid PTE -> page
    # fault", plus the control that makes the rest of the run mean something.
    #
    # A page table that maps the program's own 4 KiB text page and the flag page, and nothing
    # of the arrays. One scalar load and one scalar store are aimed at unmapped array pages and
    # both must fault; then a vector load of unmapped page 3 must also raise a page fault through
    # the shared translation fabric. After that the S-mode program maps the array pages and runs
    # the vector loop through translated addresses. A machine that ignores `satp` fails the scalar
    # controls; a machine that translates scalars but bypasses vector translation fails the vector
    # control; a machine that faults everything fails to finish the loop.
    #
    # PMP first. The specification denies an S-mode access that matches no PMP entry, so a machine
    # with PMP entries that are all zero would report an access fault here for every access and the
    # run would be measuring that instead of translation. One TOR entry over the whole space.
    li      t0, -1
    csrw    pmpaddr0, t0
    li      t0, 0x0F                    # TOR (A = 01), R, W, X
    csrw    pmpcfg0, t0
    # Zero the three tables rather than trust the memory model's initial contents, then walk them.
    li      s0, PT_L0
    li      t0, 0
    li      t1, 3 * 512
1:  sd      t0, 0(s0)
    addi    s0, s0, 8
    addi    t1, t1, -1
    bnez    t1, 1b
    # root[2] -> L1: VA 0x8000_0000 has VPN2 = 2, VPN1 = 0, VPN0 = 0.
    li      s0, PT_ROOT
    li      t0, PT_L1
    srli    t0, t0, 12
    slli    t0, t0, 10
    ori     t0, t0, 0x01                # V, a pointer, not a leaf
    sd      t0, 16(s0)                  # index 2
    li      s0, PT_L1
    li      t0, PT_L0
    srli    t0, t0, 12
    slli    t0, t0, 10
    ori     t0, t0, 0x01
    sd      t0, 0(s0)                   # index 0
    # Two 4 KiB leaves: page 0 is the text, page 1 is DONE, FAIL and SSTAT. Page 10 is the L0
    # table itself (S-mode rewrites entries 2, 4 and 6 after the controls). Arrays are pages 2, 4
    # and 6, and SCRATCH is page 9, so the scalar sentinel below must move out of SCRATCH's way.
    # V | R | W | X | A | D. The A and D bits are not optional here: this core does not update them
    # in hardware, it raises a page fault when A is clear and a store page fault when D is clear. A
    # first version of this image left them zero and produced a fetch fault whose handler was itself
    # unreachable - a trap loop that looks from the outside like a frontend storm.
    li      s0, PT_L0
    li      t0, (0x80000 << 10) | 0xCF  # PPN 0x80000
    sd      t0, 0(s0)
    li      t0, (0x80001 << 10) | 0xCF
    sd      t0, 8(s0)
    # Page 10 is PT_L0 at 0x8000A000: S-mode reads and writes its own L0 page after the scalar
    # controls to install the array leaves, so the page must be mapped for S-mode stores.
    li      t0, (0x8000A << 10) | 0xC7
    sd      t0, (10 * 8)(s0)
    # The D-cache is write-back and the hardware page-table walker reads memory, not the cache, so
    # the entries written above are invisible to it until the cache is flushed. `fence.i` is the
    # flush in this configuration (`DcacheFlushOnFenceI`, report 15 section 15.90 measured that it
    # waits for the acknowledgement). Without it the first S-mode fetch walks into a table of
    # zeroes, takes an instruction page fault, and - because that cause is the one trap the handler
    # cannot fix by skipping - the run becomes a fetch storm rather than a measurement.
    fence rw, rw
    fence.i
    # Delegate the page and access faults to supervisor mode, which is what an operating system does
    # and
    # what makes `stvec`/`scause`/`sret` the path under test. Without it a page fault taken in
    # S-mode is handled in M-mode through `mtvec`, and this image would be measuring the wrong trap
    # path while still printing the right numbers - the fault count would be identical.
    # causes 1/5/7 are access faults and 12/13/15 are page faults; all six can arise from a wrong
    # PTE, and all six belong to the supervisor in an operating-system configuration.
    li      t0, (1 << 1) | (1 << 5) | (1 << 7) | (1 << 12) | (1 << 13) | (1 << 15)
    csrw    medeleg, t0
    # Into supervisor mode. MPP = 01, and the handler is in the mapped text page.
    la      t0, s_trap
    csrw    stvec, t0
    # Anything not delegated lands here and is recorded with its cause instead of jumping to a
    # zero `mtvec`, which is what a fetch storm looks like from the outside.
    la      t0, m_trap
    csrw    mtvec, t0
    la      t0, s_entry
    csrw    mepc, t0
    csrr    t0, mstatus
    li      t1, ~(3 << 11)
    and     t0, t0, t1
    li      t1, (1 << 11)
    or      t0, t0, t1
    csrw    mstatus, t0
    mret

s_entry:
    # Sv39, root table at PT_ROOT. Writing satp from S-mode is legal while mstatus.TVM is clear,
    # and sfence.vma orders the new table against the accesses that follow it.
    li      t0, (8 << 60)
    li      t1, PT_ROOT
    srli    t1, t1, 12
    or      t0, t0, t1
    csrw    satp, t0
    sfence.vma
    li      s1, 0                       # traps taken
    li      s2, 0                       # first cause
    li      s3, 0                       # second cause
    li      s4, 0                       # third cause
    li      t0, A_ADDR
    ld      t1, 0(t0)                   # must fault: cause 13, load page fault
    li      t0, C_ADDR
    sd      t1, 0(t0)                   # must fault: cause 15, store page fault
    li      t5, 2
    bne     s1, t5, fail_smode
    li      t5, 13
    bne     s2, t5, fail_smode
    li      t5, 15
    bne     s3, t5, fail_smode
    # Vector translation control: an unmapped page (page 3) accessed by a vector load must
    # raise a load page fault through the shared translation fabric; the handler logs it and
    # skips the instruction. Page 3 never gets mapped, so the fault is not a stale translation.
    li      t5, 8
    vsetvli t6, t5, e64, m1, ta, ma
    li      t0, 0x80003000
    vle64.v v4, (t0)                    # must fault: cause 13
    li      t5, 3
    bne     s1, t5, fail_smode
    li      t5, 13
    bne     s4, t5, fail_smode
    # Now map the array pages 2..7 (S-mode U=0 RWAD leaves): each 8 KiB array covers two 4 KiB
    # pages (A pages 2+3, B pages 4+5, C pages 6+7), so the vector loop runs entirely through the
    # translated path rather than the old physical bypass.
    li      s0, PT_L0
    li      t0, (0x80002 << 10) | 0xC7
    sd      t0, (2 * 8)(s0)
    li      t0, (0x80003 << 10) | 0xC7
    sd      t0, (3 * 8)(s0)
    li      t0, (0x80004 << 10) | 0xC7
    sd      t0, (4 * 8)(s0)
    li      t0, (0x80005 << 10) | 0xC7
    sd      t0, (5 * 8)(s0)
    li      t0, (0x80006 << 10) | 0xC7
    sd      t0, (6 * 8)(s0)
    li      t0, (0x80007 << 10) | 0xC7
    sd      t0, (7 * 8)(s0)
    fence   rw, rw
    fence.i
    sfence.vma
    li      t0, SSTAT
    slli    t1, s2, 8
    slli    t2, s3, 16
    slli    t3, s4, 24
    or      t1, t1, t2
    or      t1, t1, t3
    ori     t1, t1, 3
    sd      t1, 0(t0)
    j       stream_body
fail_smode:
    li      a0, FAIL_SMODE
    j       fail
#endif

stream_body:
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

#ifdef SMODE
# The supervisor handler. Only the three page faults the controls ask for are expected; anything
# Otherwise it is a failure, because a machine that traps with a different cause is not
# the machine under test. The handler uses s4-s7 only: the streaming loop keeps its pointers and vl in t0-t6, so a
# trap taken inside the loop must not clobber them (the old handler reused t5, the vsetvli result,
# and a vector fault turned the next pointer increment into an out-of-range address).
# `sepc += 4` skips the faulting access - every instruction in this image is 4 bytes, `.option
# norvc` at the top of the file - and `sret` resumes in S-mode where the fault was taken.
    .balign 4
s_trap:
    csrr    s5, scause
    li      s7, 13
    beq     s5, s7, 1f
    li      s7, 15
    beq     s5, s7, 1f
    slli    a0, s5, 32
    ori     a0, a0, FAIL_TRAP
    j       fail
1:
    addi    s1, s1, 1
    li      s7, 1
    bne     s1, s7, 2f
    mv      s2, s5
    j       4f
2:
    li      s7, 2
    bne     s1, s7, 3f
    mv      s3, s5
    j       4f
3:
    li      s7, 3
    bne     s1, s7, 5f
    mv      s4, s5
    j       4f
5:
    li      a0, FAIL_TRAP
    j       fail
4:
    csrr    s6, sepc
    addi    s6, s6, 4
    csrw    sepc, s6
    sret
# The machine-mode handler: reached only by a trap that was not delegated. It records the cause in
# the top half of the failure word and stops, because resuming from an exception this image did not
# plan for would only move the failure somewhere harder to read.
    .balign 4
m_trap:
    csrr    t0, mcause
    slli    t0, t0, 32
    ori     t0, t0, 7
    li      t1, FAIL_ADDR
    sd      t0, 0(t1)
    li      t1, DONE_ADDR
    li      t2, DONE_MAGIC
    sd      t2, 0(t1)
    fence.i
1:  j       1b
#endif

