# soc_trap.S -- precise vector-fault trap, nonzero-vstart re-execution and
# scalar-exception ordering on CVA6 + Aurora.
#
# The vector load uses a base one KiB before the end of the SoC memory model:
# lanes 0 and 1 sit inside the array, lane 2 starts exactly at the end and gets
# a DECERR R beat.  HBLSU turns that into a precise load access fault
# (cause 5, tval = 0x8100_0000, vstart = 128); the commit-stage fault gate
# traps on the instruction's own PC.  The handler records the trap, moves the
# base register so the re-executed load's lanes 2/3 address valid NEW data, and
# returns to the same PC.  The hardware resumes at vstart = 128: elements
# 0..127 keep the OLD destination and 128..255 come from the new base.
#
# Section 1 puts an illegal scalar instruction immediately behind the faulting
# vector load: the vector fault must be taken first, then the scalar trap after
# the retried load succeeds.  Section 2 puts an illegal scalar instruction
# before a second faulting vector load: the scalar trap must be taken first and
# the younger vector trap must not escape or corrupt the order.
#
# The trap log at TLOG_ADDR holds four 32-byte entries (mcause, mepc, mtval,
# vstart).  The testbench reads the final vector register v1 at OUT_ADDR.

.option norvc
.section .text
.globl _start

.equ DONE_ADDR,    0x80001000
.equ FAIL_ADDR,    0x80001008
.equ TSTAT_ADDR,   0x80001010
.equ TLOG_ADDR,    0x80001040
.equ OLD_ADDR,     0x80002000
.equ NEW_ADDR,     0x80002800
.equ OUT_ADDR,     0x80004000
.equ DONE_MAGIC,   0x600D1EAF
.equ PASS_MAGIC,   0x545241505F4F4B
.equ BASE_FAULT,   0x80FFFC00
.equ BASE_NEW,     0x80002400

.equ FAIL_CNT1,      11
.equ FAIL_VSTART1,   12
.equ FAIL_CNT,       13
.equ FAIL_ORDER,     14
.equ FAIL_MEPC,      15
.equ FAIL_TVAL,      16
.equ FAIL_VSTART,    17
.equ FAIL_UNEXPECT,  18

_start:
    # mstatus.VS = Initial (mstatus bit 9..10 encoding 01) so vector ops are legal.
    li      t0, 0x200
    csrs    mstatus, t0
    la      t0, trap_handler
    csrw    mtvec, t0
    li      s8, TLOG_ADDR
    li      s9, 0

    li      t1, 256
    vsetvli t0, t1, e64, m1, ta, ma
    li      t1, OLD_ADDR
    vle64.v v1, (t1)
    csrw    vstart, zero

    # ---- section 1: vector load fault, younger illegal scalar behind it ----
    li      a0, BASE_FAULT
vec_fault1:
    vle64.v v1, (a0)
    csrr    t0, vstart
    bnez    t0, fail_vstart1

scalar_young:
    .word   0x00000000          # illegal instruction: must trap after the vector fault
after_young:
    li      t0, 2
    bne     s9, t0, fail_cnt1

    # ---- section 2: older illegal scalar before a second vector load fault ----
    li      a0, BASE_FAULT
    csrw    vstart, zero
scalar_old:
    .word   0x00000000
vec_fault2:
    vle64.v v1, (a0)
    csrr    t0, vstart
    bnez    t0, fail_vstart

    li      t1, OUT_ADDR
    vse64.v v1, (t1)

    # ---- self-check the four-entry trap log ----
    li      t0, 4
    bne     s9, t0, fail_cnt
    li      s0, TLOG_ADDR

    # entry 0: cause 5, mepc = vec_fault1, tval = 0x81000000, vstart = 128
    ld      t1, 0(s0)
    li      t2, 5
    bne     t1, t2, fail_order
    ld      t1, 8(s0)
    la      t2, vec_fault1
    bne     t1, t2, fail_mepc
    ld      t1, 16(s0)
    li      t2, 0x81000000
    bne     t1, t2, fail_tval
    ld      t1, 24(s0)
    li      t2, 128
    bne     t1, t2, fail_vstart

    # entry 1: cause 2 (younger illegal), mepc = scalar_young
    ld      t1, 32(s0)
    li      t2, 2
    bne     t1, t2, fail_order
    ld      t1, 40(s0)
    la      t2, scalar_young
    bne     t1, t2, fail_mepc

    # entry 2: cause 2 (older illegal), mepc = scalar_old
    ld      t1, 64(s0)
    li      t2, 2
    bne     t1, t2, fail_order
    ld      t1, 72(s0)
    la      t2, scalar_old
    bne     t1, t2, fail_mepc

    # entry 3: cause 5, mepc = vec_fault2, tval = 0x81000000, vstart = 128
    ld      t1, 96(s0)
    li      t2, 5
    bne     t1, t2, fail_order
    ld      t1, 104(s0)
    la      t2, vec_fault2
    bne     t1, t2, fail_mepc
    ld      t1, 112(s0)
    li      t2, 0x81000000
    bne     t1, t2, fail_tval
    ld      t1, 120(s0)
    li      t2, 128
    bne     t1, t2, fail_vstart

    # ---- done ----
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
# Record {mcause, mepc, mtval, vstart} at s8, then either retry the vector load
# from the base that makes the remaining elements valid or skip the illegal
# scalar instruction.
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
    addi    t1, t1, 4
    csrw    mepc, t1
    mret

# --- failure paths ----------------------------------------------------------
fail_vstart1:
    li      a0, FAIL_VSTART1
    j       fail
fail_cnt1:
    li      a0, FAIL_CNT1
    j       fail
fail_cnt:
    li      a0, FAIL_CNT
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
fail_vstart:
    li      a0, FAIL_VSTART
fail:
    li      t0, FAIL_ADDR
    sd      a0, 0(t0)
    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    fence.i
1:  j       1b
