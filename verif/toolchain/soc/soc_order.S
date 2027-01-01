# soc_order.S -- no younger vector instruction may publish before every older
# scalar instruction has committed without faulting.
#
# The scenario is the P0 ordering defect: an older scalar load takes a slow
# page-table walk to an unmapped Sv39 page (so its fault resolves late), while
# a younger vector vadd and vse are already in the sequencer and complete in the
# meantime.  On the defective machine:
#   * the younger vadd retires and commits its destination mapping while the
#     scalar load is still walking, so after the scalar page fault the
#     architectural v9 holds the doubled value, not the sentinel;
#   * the younger vector store takes the sequencer's pre-retire commit grant
#     and puts its bytes into memory before the same page fault is taken.
#
# The supervisor trap handler records the trap, stores the architectural v9 at
# trap entry to WIT_ADDR (a vector store, so the scalar witness in memory is the
# register state the trap left behind), then skips both younger instructions so
# they are never re-executed.  The testbench checks WIT_ADDR (must hold the
# original sentinel 0x1000+i) and ST_ADDR (must remain zero: the younger store
# must never have written memory).
#
# Sv39 page tables map only the text page and the flag page.  The scalar load at
# BAD_ADDR (page 4) therefore walks root -> L1 -> L0 and faults at the zero leaf.
# The shared translation fabric translates the vector path as well; OLD_ADDR
# (page 2), WIT_ADDR (page 3) and ST_ADDR (page 5) are identity-mapped so the
# vector instructions reach those physical pages, while BAD_ADDR (page 4) stays
# an unmapped leaf for the scalar load fault.  `+lat=128` makes each page-table
# walk read slow enough that the younger vector instructions complete first.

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
    # mstatus.FS = Dirty, mstatus.VS = Dirty: vector operations and the
    # trap handler's witness store are legal.
    li      t0, (3 << 13) | (3 << 9)
    csrs    mstatus, t0

    # PMP: one TOR entry over the whole address space, or S-mode accesses are
    # denied before translation (same setup as the S-mode stream image).
    li      t0, -1
    csrw    pmpaddr0, t0
    li      t0, 0x0F
    csrw    pmpcfg0, t0

    # The three Sv39 tables are zero in the memory model at time 0; only the
    # three pointer/leaf entries this test needs are written below.

    # root[2] -> L1 (VA 0x8000_0000 has VPN2 = 2)
    li      s0, PT_ROOT
    li      t0, PT_L1
    srli    t0, t0, 12
    slli    t0, t0, 10
    ori     t0, t0, 0x01
    sd      t0, 16(s0)

    # L1[0] -> L0 (VPN1 = 0)
    li      s0, PT_L1
    li      t0, PT_L0
    srli    t0, t0, 12
    slli    t0, t0, 10
    ori     t0, t0, 0x01
    sd      t0, 0(s0)

    # Map text (page 0) and the flag page (page 1). Page 2 holds the OLD data
    # the vector load reads; page 4 (BAD_ADDR) is deliberately left unmapped.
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

    # The hardware walker reads memory, not the write-back D$. Please flush.
    fence   rw, rw
    fence.i

    # Delegate the page/access faults to S-mode.
    li      t0, (1 << 1) | (1 << 5) | (1 << 7) | (1 << 12) | (1 << 13) | (1 << 15)
    csrw    medeleg, t0
    la      t0, s_trap
    csrw    stvec, t0
    la      t0, m_trap
    csrw    mtvec, t0

    # Enter S-mode: MPP = S.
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
    # Sv39, root at PT_ROOT.
    li      t0, (8 << 60)
    li      t1, PT_ROOT
    srli    t1, t1, 12
    or      t0, t0, t1
    csrw    satp, t0
    sfence.vma

    li      s8, TLOG_ADDR
    li      s9, 0

    # VL = 8 elements of SEW=64, one register group.
    li      t1, 8
    vsetvli t6, t1, e64, m1, ta, ma

    # Seed v9 with the OLD sentinel 0x1000 + i from the preloaded data image.
    # This load is older than the faulting scalar load and commits before it.
    li      s1, OLD_ADDR
    vle64.v v9, (s1)

    # Address for the younger vector store (set by an older scalar instruction).
    li      s2, ST_ADDR
    li      s3, BAD_ADDR

    # The older scalar instruction that faults late: Sv39 walk to an unmapped
    # leaf, resolved through the memory model's latency (+lat).
bad_load:
    ld      t0, 0(s3)

    # Younger vector work.  On a correct machine these must not become visible
    # before bad_load's page fault has been taken; the handler skips them so
    # they are not re-executed after the trap either.
young_vadd:
    vadd.vv v9, v9, v9
young_store:
    vse64.v v9, (s2)
after_young:
    # Self-check the single trap record: cause 13 (load page fault),
    # sepc = bad_load, stval = BAD_ADDR.
    li      t0, 1
    bne     s9, t0, fail_cnt
    # s8 points past the single entry; reload the log base.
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

# --- supervisor trap handler -------------------------------------------------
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
    # Witness the architectural v9 at the moment the trap is taken.
    li      t3, WIT_ADDR
    vse64.v v9, (t3)
    # Skip the faulting load AND the two younger vector instructions.
    la      t0, after_young
    csrw    sepc, t0
    sret

# --- machine trap handler (anything not delegated) ---------------------------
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
