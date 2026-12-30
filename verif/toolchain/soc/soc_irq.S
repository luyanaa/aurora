# soc_irq.S -- precise ordering of vector faults against asynchronous interrupts
# (external machine timer/software? here MEIP), speculative VIQ kill on a scalar
# trap, and survival of an older vector across a mispredicted indirect branch.
#
# Section 1: MEIP is already pending when the faulting vector load at vec_irq1
# is decoded.  The decoder attaches the interrupt to that instruction; because
# the instruction is a vector op the interrupt must still win (mepc = vec_irq1)
# and the load must not be sent to the sequencer.  The handler records the
# interrupt and returns to the same PC; once the testbench drops MEIP the load
# executes, faults at element 128 (cause 5, tval = 0x81000000, vstart = 128),
# the handler redirects the base and the retry completes from vstart = 128.
#
# Section 2: a faulting vector load (v2) is already in the VIQ when the
# testbench raises MEIP on its accept.  The interrupt is attached to a younger
# instruction but commit order puts the vector load first: cause 5 is logged
# before the interrupt.  The handler returns to vec_irq2 with vstart = 128 and
# MEIP still pending; the retry is then interrupted at vec_irq2 (cause = MEI,
# mepc = vec_irq2, vstart = 128); after the testbench drops MEIP the load
# retries from vstart = 128 and succeeds.
#
# Section 3: four older 256-element loads (the last is V0), a rejected illegal
# scalar instruction and a younger independent VFU add (V1) into v5, seeded with
# the OLD sentinel.  With the memory latency used by `make soc-irq` V1 completes
# behind V0 and is ready at the VIQ head on the edge the scalar trap commits;
# the trap must kill it so its mapping never becomes architectural.  The handler
# checks vl is still 256, stores v5 to SCRATCH to witness the old sentinel, and
# returns past the illegal word so V1 re-executes.
#
# Section 4: a JALR mispredict while a vector load is in flight.  The older
# vector load must survive the redirect (only speculative entries younger than
# the branch may go), and a wrong-path vector store after the JALR must not
# execute.  The target stores the older load to OUT3.

.option norvc
.section .text
.globl _start

.equ DONE_ADDR,    0x80001000
.equ FAIL_ADDR,    0x80001008
.equ TSTAT_ADDR,   0x80001010
.equ TLOG_ADDR,    0x80001040
.equ OLD_ADDR,     0x80002000
.equ NEW_ADDR,     0x80002800
.equ OUT1_ADDR,    0x80004000
.equ OUT2_ADDR,    0x80004800
.equ OUT3_ADDR,    0x80005000
.equ WRONG_ADDR,   0x80005C00
.equ SCRATCH_ADDR, 0x80007000
.equ DONE_MAGIC,   0x600D1EAF
.equ PASS_MAGIC,   0x004952515F4F4B00
.equ BASE_FAULT,   0x80FFFC00
.equ BASE_NEW,     0x80002400
.equ MEI_CAUSE,    0x800000000000000B

.equ FAIL_CNT1,      11
.equ FAIL_VSTART1,   12
.equ FAIL_ORDER,     13
.equ FAIL_MEPC,      14
.equ FAIL_TVAL,      15
.equ FAIL_VSTART,    16
.equ FAIL_UNEXPECT,  17
.equ FAIL_SPEC,      18
.equ FAIL_VSET,      19
.equ FAIL_OUT,       20
.equ FAIL_TRAPCNT,   21

_start:
    # mstatus.VS = Initial so every vector op and vector CSR access is legal.
    li      t0, 0x200
    csrs    mstatus, t0
    la      t0, trap_handler
    csrw    mtvec, t0
    li      s8, TLOG_ADDR
    li      s9, 0

    # Seed v1/v2 with OLD so prestart elements survive the faulting loads.
    li      t1, 256
    vsetvli t0, t1, e64, m1, ta, ma
    li      t1, OLD_ADDR
    vle64.v v1, (t1)
    vle64.v v2, (t1)
    csrw    vstart, zero

    # ---------------- section 1: pending interrupt before a faulting load ---
    li      a0, BASE_FAULT
    li      t0, 1 << 11          # mie.MEIE
    csrw    mie, t0
    li      t0, 8                # mstatus.MIE
    csrs    mstatus, t0
vec_irq1:
    vle64.v v1, (a0)             # interrupted at decode, then faults on retry
    csrr    t0, vstart
    bnez    t0, fail_vstart1
    li      t1, OUT1_ADDR
    vse64.v v1, (t1)

    # ---------------- section 2: interrupt while faulting load in flight ----
    li      t1, OLD_ADDR
    vle64.v v2, (t1)
    li      a0, BASE_FAULT
    csrw    vstart, zero
vec_irq2:
    vle64.v v2, (a0)             # TB raises MEIP when this is accepted
    .rept   16
    nop
    .endr
    csrr    t0, vstart
    bnez    t0, fail_vstart
    li      t1, OUT2_ADDR
    vse64.v v2, (t1)

    # ---------------- section 3: scalar trap kills a speculative VIQ entry --
    # v5 is seeded with OLD as a sentinel.  V0 is a 256-element load, slow
    # enough that V1 (an independent VFU add into v5) completes behind it and
    # sits at the head ready to retire on the same edge the scalar illegal trap
    # commits.  The immediate trap flush must drop V1 so its mapping never
    # becomes architectural; the handler stores v5 to SCRATCH to witness that.
    li      t1, OLD_ADDR
    vle64.v v5, (t1)
    vle64.v v1, (t1)
    vle64.v v2, (t1)
    vle64.v v3, (t1)             # V0: long HBLSU load in flight
    .balign 8
scalar_trap:
    .word   0x00000000           # illegal scalar: must trap before V1 retires
    nop
    .balign 8
spec_vadd:
    vadd.vv v5, v1, v2           # V1: completed behind V0, must be killed
    # Restore VL=256 for section 4 (vadd above runs at 256 already).
    li      t1, 256
    vsetvli t0, t1, e64, m1, ta, ma

    # ---------------- section 4: mispredicted redirect keeps older vector ---
    li      t1, OLD_ADDR
    vle64.v v4, (t1)             # older vector load in flight across the branch
    li      t3, WRONG_ADDR
    la      t0, redirect_target
    jalr    x0, 0(t0)            # first execution: BTB cold -> mispredict
    .balign 8
wrong_path_vec:
    vse64.v v1, (t3)             # wrong path: must not enter the VIQ
    .balign 8
redirect_target:
    li      t3, OUT3_ADDR
    vse64.v v4, (t3)             # older load's result must survive the redirect

    # ---------------- self-check the trap log and finish -------------------
    li      t0, 5
    bne     s9, t0, fail_trapcnt
    li      s0, TLOG_ADDR

    # entry 0: interrupt at vec_irq1, vstart 0
    ld      t1, 0(s0)
    li      t2, MEI_CAUSE
    bne     t1, t2, fail_order
    ld      t1, 8(s0)
    la      t2, vec_irq1
    bne     t1, t2, fail_mepc
    ld      t1, 16(s0)
    bnez    t1, fail_tval
    ld      t1, 24(s0)
    bnez    t1, fail_vstart

    # entry 1: vector load fault at vec_irq1, vstart 128
    ld      t1, 32(s0)
    li      t2, 5
    bne     t1, t2, fail_order
    ld      t1, 40(s0)
    la      t2, vec_irq1
    bne     t1, t2, fail_mepc
    ld      t1, 48(s0)
    li      t2, 0x81000000
    bne     t1, t2, fail_tval
    ld      t1, 56(s0)
    li      t2, 128
    bne     t1, t2, fail_vstart

    # entry 2: vector load fault at vec_irq2, vstart 128 (comes first)
    ld      t1, 64(s0)
    li      t2, 5
    bne     t1, t2, fail_order
    ld      t1, 72(s0)
    la      t2, vec_irq2
    bne     t1, t2, fail_mepc
    ld      t1, 80(s0)
    li      t2, 0x81000000
    bne     t1, t2, fail_tval
    ld      t1, 88(s0)
    li      t2, 128
    bne     t1, t2, fail_vstart

    # entry 3: interrupt at vec_irq2 after the fault; vstart still 128
    ld      t1, 96(s0)
    li      t2, MEI_CAUSE
    bne     t1, t2, fail_order
    ld      t1, 104(s0)
    la      t2, vec_irq2
    bne     t1, t2, fail_mepc
    ld      t1, 112(s0)
    bnez    t1, fail_tval
    ld      t1, 120(s0)
    li      t2, 128
    bne     t1, t2, fail_vstart

    # entry 4: scalar illegal trap at scalar_trap, vstart 0
    ld      t1, 128(s0)
    li      t2, 2
    bne     t1, t2, fail_order
    ld      t1, 136(s0)
    la      t2, scalar_trap
    bne     t1, t2, fail_mepc
    ld      t1, 144(s0)
    bnez    t1, fail_tval
    ld      t1, 152(s0)
    bnez    t1, fail_vstart

    li      t0, TSTAT_ADDR
    li      t1, PASS_MAGIC
    sd      t1, 0(t0)
    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    fence.i
done_loop:
    j       done_loop

# --- trap handler -----------------------------------------------------------
# Record {mcause, mepc, mtval, vstart} at s8.  Interrupts just return (the
# testbench drops MEIP on the interrupt trap).  A load access fault redirects
# a0 to the base that makes the remaining elements of the retry valid.  An
# illegal scalar is skipped by 4 bytes after checking that the younger
# speculative vsetvli did not change vl.
.align 2
trap_handler:
    csrr    t0, mcause
    csrr    t1, mepc
    csrr    t2, mtval
    csrr    t3, vstart
    sd      t0, 0(s8)
    sd      t1, 8(s8)
    sd      t2, 16(s8)
    sd      t3, 24(s8)
    addi    s8, s8, 32
    addi    s9, s9, 1
    bgez    t0, sync_trap
    mret
sync_trap:
    li      t4, 5
    beq     t0, t4, handle_vfault
    li      t4, 2
    beq     t0, t4, handle_illegal
    li      a0, FAIL_UNEXPECT
    j       fail
handle_vfault:
    li      a0, BASE_NEW
    mret
handle_illegal:
    csrr    t4, vl
    li      t5, 256
    bne     t4, t5, fail_spec
    li      t4, SCRATCH_ADDR
    vse64.v v5, (t4)             # witness the architectural v5 mapping
    addi    t1, t1, 4
    csrw    mepc, t1
    mret

fail_vstart1:
    li      a0, FAIL_VSTART1
    j       fail
fail_vstart:
    li      a0, FAIL_VSTART
    j       fail
fail_spec:
    li      a0, FAIL_SPEC
    j       fail
fail_order:
    li      a0, FAIL_ORDER
    j       fail
fail_mepc:
    li      a0, FAIL_MEPC
    j       fail
fail_tval:
    li      a0, FAIL_TVAL
    j       fail
fail_trapcnt:
    li      a0, FAIL_TRAPCNT
    j       fail
fail_cnt1:
    li      a0, FAIL_CNT1
fail:
    li      t0, FAIL_ADDR
    sd      a0, 0(t0)
    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    fence.i
1:  j       1b
