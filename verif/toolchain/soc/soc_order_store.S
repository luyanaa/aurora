# soc_order_store.S -- memory-only isolation of the younger-vector-store bug.
#
# Same Sv39 late page fault and address layout as soc_order.S, but the only
# younger vector instruction is a vse64 to ST_ADDR (no vadd in front of it, so
# the store reaches the VIQ head and the unit while the older scalar load is
# still walking).  On the defective machine the sequencer's pre-retire store
# commit grant is unconditional, so the store drains and writes bytes before
# the scalar page fault is taken.  The trap handler witnesses v9 to WIT_ADDR
# and skips the store; the testbench checks WIT_ADDR is the sentinel and
# ST_ADDR is untouched.  Run with the same +kernel=order bench path.

.option norvc
.section .text
.globl _start

.equ DONE_ADDR,   0x80001000
.equ FAIL_ADDR,   0x80001008
.equ TSTAT_ADDR,  0x80001010
.equ TLOG_ADDR,   0x80001040
.equ OLD_ADDR,    0x80002000
.equ WIT_ADDR,    0x80003000
.equ BAD_ADDR,    0x80004000
.equ ST_ADDR,     0x80005000
.equ PT_L0,       0x8000A000
.equ PT_L1,       0x8000B000
.equ PT_ROOT,     0x8000C000
.equ DONE_MAGIC,  0x600D1EAF
.equ PASS_MAGIC,  0x4F524445525F4F4B

.equ FAIL_CNT,    21
.equ FAIL_CAUSE,  22
.equ FAIL_EPC,    23
.equ FAIL_TVAL,   24
.equ FAIL_TRAPT,  25

_start:
    li      t0, (3 << 13) | (3 << 9)
    csrs    mstatus, t0

    li      t0, -1
    csrw    pmpaddr0, t0
    li      t0, 0x0F
    csrw    pmpcfg0, t0

    # Tables are zero at time 0; install root[2] -> L1, L1[0] -> L0 and map
    # text (page 0) and the flag page (page 1). Page 4 (BAD_ADDR) stays unmapped.
    li      s0, PT_ROOT
    li      t0, PT_L1
    srli    t0, t0, 12
    slli    t0, t0, 10
    ori     t0, t0, 0x01
    sd      t0, 16(s0)

    li      s0, PT_L1
    li      t0, PT_L0
    srli    t0, t0, 12
    slli    t0, t0, 10
    ori     t0, t0, 0x01
    sd      t0, 0(s0)

    li      s0, PT_L0
    li      t0, (0x80000 << 10) | 0xCF
    sd      t0, 0(s0)
    li      t0, (0x80001 << 10) | 0xCF
    sd      t0, 8(s0)
    # Pages the vector instructions and their trap witness use: OLD data (page 2),
    # witness (page 3), younger store target (page 5). The shared translation fabric
    # now translates the vector path too, so these must be mapped; page 4 stays unmapped.
    li      t0, (0x80002 << 10) | 0xCF
    sd      t0, 16(s0)
    li      t0, (0x80003 << 10) | 0xCF
    sd      t0, 24(s0)
    li      t0, (0x80005 << 10) | 0xCF
    sd      t0, 40(s0)

    fence   rw, rw
    fence.i

    li      t0, (1 << 1) | (1 << 5) | (1 << 7) | (1 << 12) | (1 << 13) | (1 << 15)
    csrw    medeleg, t0
    la      t0, s_trap
    csrw    stvec, t0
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
    li      t0, (8 << 60)
    li      t1, PT_ROOT
    srli    t1, t1, 12
    or      t0, t0, t1
    csrw    satp, t0
    sfence.vma

    li      s8, TLOG_ADDR
    li      s9, 0

    li      t1, 8
    vsetvli t6, t1, e64, m1, ta, ma

    # Older vector sentinel load; it commits before the faulting scalar load.
    li      s1, OLD_ADDR
    vle64.v v9, (s1)

    li      s2, ST_ADDR
    li      s3, BAD_ADDR

bad_load:
    ld      t0, 0(s3)

    # Youngest instruction: the only vector operation in the VIQ behind the
    # scalar load, so it reaches the head and asks for the store commit grant
    # while the page walk is still running.
young_store:
    vse64.v v9, (s2)
after_young:
    li      t0, 1
    bne     s9, t0, fail_cnt
    li      s0, TLOG_ADDR
    ld      t0, 0(s0)
    li      t1, 13
    bne     t0, t1, fail_cause
    ld      t0, 8(s0)
    la      t1, bad_load
    bne     t0, t1, fail_epc
    ld      t0, 16(s0)
    li      t1, BAD_ADDR
    bne     t0, t1, fail_tval

    li      t0, TSTAT_ADDR
    li      t1, PASS_MAGIC
    sd      t1, 0(t0)
    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    fence.i
done_loop:
    j       done_loop

.align 2
s_trap:
    csrr    t0, scause
    csrr    t1, sepc
    csrr    t2, stval
    sd      t0, 0(s8)
    sd      t1, 8(s8)
    sd      t2, 16(s8)
    sd      zero, 24(s8)
    addi    s8, s8, 32
    addi    s9, s9, 1
    li      t4, 13
    bne     t0, t4, s_fail
    li      t3, WIT_ADDR
    vse64.v v9, (t3)
    la      t0, after_young
    csrw    sepc, t0
    sret

.align 2
m_trap:
    csrr    t0, mcause
    slli    t0, t0, 32
    ori     t0, t0, FAIL_TRAPT
    li      t1, FAIL_ADDR
    sd      t0, 0(t1)
    li      t1, DONE_ADDR
    li      t2, DONE_MAGIC
    sd      t2, 0(t1)
    fence.i
2:  j       2b

s_fail:
    li      t0, FAIL_ADDR
    li      t1, FAIL_TRAPT
    sd      t1, 0(t0)
    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    fence.i
3:  j       3b

fail_cnt:
    li      a0, FAIL_CNT
    j       fail
fail_cause:
    li      a0, FAIL_CAUSE
    j       fail
fail_epc:
    li      a0, FAIL_EPC
    j       fail
fail_tval:
    li      a0, FAIL_TVAL
fail:
    li      t0, FAIL_ADDR
    sd      a0, 0(t0)
    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    fence.i
4:  j       4b
