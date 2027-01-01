# soc_ctx.S -- user-mode vector context switch and user-mode task stress for the CVA6 + Aurora SoC.
#
# Two tasks run in U-mode, each with its own vector register state and its own vl (task A: e64
# m1 vl=8; task B: e64 m1 vl=4) and its own scalar a0..a4.  Each task yields with an ecall; the
# M-mode trap handler saves the calling task's scalar a0..a4, vl, v1..v4 and resume PC into its
# 0x200-byte context, selects the other task, restores that task's context (setting its vl with
# vsetvli and loading its v1..v4) and mrets back to U-mode at the saved resume PC.  When both tasks
# have run their iterations and stored their two output arrays, the handler jumps to M-mode
# after_tasks, which writes the pass/done words.
#
# Task A: 16 iterations of v3 += A, v4 += B, vl=8, then stores v3/v4 to OUTA1/OUTA2.
# Task B: 24 iterations of v3 += B, v4 += A, vl=4, then stores v3/v4 to OUTB1/OUTB2.
# Expected (A[i]=0x10+i, B[i]=0x100+i): A v3=16*A, v4=16*B over 8 elems; B v3=24*B, v4=24*A
# over 4 elems, with B output words 4..7 left untouched (witness for restored vl=4).
#
# Data is preloaded at DATA_ADDR from soc_ctx.data.hex (A at +0, B at +64).

.option norvc
.section .text
.globl _start

.equ DONE_ADDR,   0x80001000
.equ FAIL_ADDR,   0x80001008
.equ STAT_ADDR,   0x80001020
.equ DATA_ADDR,   0x80002000
.equ CTX_A,       0x80003000
.equ CTX_B,       0x80003200
.equ OUTA1,       0x80003400
.equ OUTA2,       0x80003440
.equ OUTB1,       0x80003480
.equ OUTB2,       0x800034C0
.equ DONE_MAGIC,  0x600D1EAF
.equ PASS_MAGIC,  0x000056535F4F4B

_start:
    la      t0, trap_entry
    csrw    mtvec, t0

    # PMP all of memory for U-mode.
    li      t0, -1
    csrw    pmpaddr0, t0
    li      t0, 0x0F
    csrw    pmpcfg0, t0

    # mstatus.VS = Initial (0x200); the first vector instruction in each task sets Dirty.
    li      t0, 0x600
    csrc    mstatus, t0
    li      t0, 0x200
    csrs    mstatus, t0

    # Contexts: resume PCs and done flags only; the tasks initialise their own scalar/vector state.
    li      t0, CTX_A
    la      t1, task_a_start
    sd      t1, 0(t0)
    sd      zero, 0x38(t0)
    li      t0, CTX_B
    la      t1, task_b_start
    sd      t1, 0(t0)
    sd      zero, 0x38(t0)

    li      s11, CTX_A           # current task context pointer (tasks do not use s11/s10)
    li      s10, CTX_B

    la      t0, task_a_start
    csrw    mepc, t0
    li      t0, 0x1800
    csrc    mstatus, t0          # MPP=U
    mret

# ---------------------------------------------------------------------------
# U-mode task A: vl=8, 16 iterations, saves v3/v4
# ---------------------------------------------------------------------------
.align 2
task_a_start:
    li      a0, 0
    li      a1, 16
    li      a2, OUTA1
    li      a3, OUTA2
    li      a4, DATA_ADDR
    li      a5, DATA_ADDR + 64
    li      t0, 8
    vsetvli t1, t0, e64, m1, ta, ma
    nop
    vle64.v v1, (a4)
    vle64.v v2, (a5)
    vsub.vv v3, v1, v1
    vsub.vv v4, v1, v1
task_a_loop:
    vadd.vv v3, v3, v1
    vadd.vv v4, v4, v2
    li      a7, 0
    csrr    t0, vl
    ecall
task_a_after:
    addi    a0, a0, 1
    blt     a0, a1, task_a_loop
    vse64.v v3, (a2)
    vse64.v v4, (a3)
    li      a7, 1
    csrr    t0, vl
    ecall
task_a_spin:
    j       task_a_spin

# ---------------------------------------------------------------------------
# U-mode task B: vl=4, 24 iterations, saves v3/v4
# ---------------------------------------------------------------------------
.align 2
task_b_start:
    li      a0, 0
    li      a1, 24
    li      a2, OUTB1
    li      a3, OUTB2
    li      a4, DATA_ADDR
    li      a5, DATA_ADDR + 64
    li      t0, 4
    vsetvli t1, t0, e64, m1, ta, ma
    nop
    vle64.v v1, (a5)
    vle64.v v2, (a4)
    vsub.vv v3, v1, v1
    vsub.vv v4, v1, v1
task_b_loop:
    vadd.vv v3, v3, v1
    vadd.vv v4, v4, v2
    li      a7, 0
    csrr    t0, vl
    ecall
task_b_after:
    addi    a0, a0, 1
    blt     a0, a1, task_b_loop
    vse64.v v3, (a2)
    vse64.v v4, (a3)
    li      a7, 1
    csrr    t0, vl
    ecall
task_b_spin:
    j       task_b_spin

# ---------------------------------------------------------------------------
# M-mode context-switch trap handler
# ---------------------------------------------------------------------------
# Context layout (0x200 bytes per task):
#   0x00 resume pc        0x140 saved vl
#   0x08 a0               0x148 saved vtype
#   0x10 a1               0x40  saved v1 (8 x 64-bit, vl=8 window)
#   0x18 a2               0x80  saved v2
#   0x20 a3               0xC0  saved v3
#   0x28 a4               0x100 saved v4
#   0x30 a7 (not restored) 0x38 done flag
.align 2
trap_entry:
    csrr    t0, mepc
    csrr    t1, mcause
    li      t2, 8                # ecall from U-mode
    bne     t1, t2, bad_trap
    addi    t0, t0, 4
    sd      t0, 0(s11)
    sd      a0, 8(s11)
    sd      a1, 0x10(s11)
    sd      a2, 0x18(s11)
    sd      a3, 0x20(s11)
    sd      a4, 0x28(s11)
    sd      a7, 0x30(s11)
    sd      a5, 0x150(s11)

    # Save the calling task's vector state at its own active vl.
    csrr    t2, vl
    sd      t2, 0x140(s11)
    csrr    t3, vtype
    sd      t3, 0x148(s11)
    addi    t4, s11, 0x40
    vse64.v v1, (t4)
    addi    t4, s11, 0x80
    vse64.v v2, (t4)
    addi    t4, s11, 0xC0
    vse64.v v3, (t4)
    addi    t4, s11, 0x100
    vse64.v v4, (t4)

    # a7==1 marks this task done.
    li      t2, 1
    bne     a7, t2, 1f
    sd      t2, 0x38(s11)
1:
    # If both contexts are done, finish in M-mode.  Otherwise switch only if the other
    # task is not done: a finished task must not be resumed into its spin loop.
    ld      t4, 0x38(s11)
    li      t5, CTX_A
    beq     s11, t5, 2f
    li      t6, CTX_A
    j       3f
2:
    li      t6, CTX_B
3:
    ld      t5, 0x38(t6)          # other task's done flag
    li      t2, 1
    and     t3, t4, t5
    bnez    t3, after_tasks       # both done
    bnez    t5, restore_task      # other done, current not: stay on current

switch_task:
    li      t5, CTX_A
    beq     s11, t5, 5f
    li      s11, CTX_A
    j       6f
5:
    li      s11, CTX_B
6:
restore_task:
    # Restore the selected task's vector configuration and registers.
    ld      t0, 0x140(s11)
    vsetvli t1, t0, e64, m1, ta, ma
    addi    t4, s11, 0x40
    vle64.v v1, (t4)
    addi    t4, s11, 0x80
    vle64.v v2, (t4)
    addi    t4, s11, 0xC0
    vle64.v v3, (t4)
    addi    t4, s11, 0x100
    vle64.v v4, (t4)
    # Restore scalar state and resume pc.
    ld      a0, 8(s11)
    ld      a1, 0x10(s11)
    ld      a2, 0x18(s11)
    ld      a3, 0x20(s11)
    ld      a4, 0x28(s11)
    ld      a5, 0x150(s11)
    ld      t0, 0(s11)
    csrw    mepc, t0
    li      t1, 0x1800
    csrc    mstatus, t1           # MPP=U
    mret

bad_trap:
    li      t0, FAIL_ADDR
    li      t1, 2
    sd      t1, 0(t0)
    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    fence.i
bad_spin:
    j       bad_spin

after_tasks:
    li      t0, STAT_ADDR
    li      t1, PASS_MAGIC
    sd      t1, 0(t0)
    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    fence.i
done_spin:
    j       done_spin
