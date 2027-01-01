# soc_urecov.S -- Linux-shaped exception recovery on CVA6 + Aurora.
#
# The kernel sets up Sv39 identity page tables in M-mode, delegates page and access
# faults to S-mode, and enters U-mode.  Three faults then happen from U-mode and are
# recovered by the S-mode handler, which walks the page table it owns:
#
#   1. scalar load from an unmapped 4 KiB page (VA 0x80004000) -> cause 13 (load page
#      fault); the handler writes the leaf PTE for VPN0=4 and resumes at the same PC.
#      The retried load reads the sentinel the testbench placed in that page.
#   2. scalar store to an unmapped page (VA 0x80006F00) -> cause 15 (store page fault);
#      the handler writes the leaf PTE for VPN0=6 and resumes; the store completes.
#   3. vector load with base 0x80FFFC00 -> elements 0..127 live in a 2 MiB leaf that
#      maps 0x80E00000..0x80FFFFFF; element 128 starts at 0x81000000, whose L1 entry
#      is invalid, so it is a Sv39 load page fault (cause 13, tval=0x81000000) with
#      vstart = 128.  The handler changes the base register to 0x80002400 and resumes
#      at the same PC.  The hardware continues at vstart=128, so elements 0..127 keep
#      the OLD data and 128..255 read NEW.
#
# The handler runs in S-mode from a separate 4 KiB page (0x80008000) with U=0; the
# user text page (0x80000000) has U=1.  It flushes the write-back D$ and issues
# sfence.vma after writing a PTE, so the hardware page-table walker sees the entry.
# Every trap is appended to the kernel log at 0x80005000 as {cause, epc, tval, vstart}.
#
# The bench preloads OLD/NEW and the unmapped-page sentinel through the back door,
# checks the log, the two PTEs, the probe store, the vector output and the final
# U-mode status word.

.option norvc
.section .text
.globl _start

.equ DONE_ADDR,    0x80001000
.equ FAIL_ADDR,    0x80001008
.equ STAT_ADDR,    0x80001010
.equ OLD_ADDR,     0x80002000
.equ NEW_ADDR,     0x80002800
.equ BASE_NEW,     0x80002400
.equ PROBE_LOAD,   0x80004000
.equ TLOG_ADDR,    0x80005000
.equ PROBE_STORE,  0x80006F00
.equ OUT_ADDR,     0x80006000
.equ PT_L0,        0x8000A000
.equ PT_L1,        0x8000B000
.equ PT_ROOT,      0x8000C000
.equ DONE_MAGIC,   0x600D1EAF
.equ UREC_PASS,    0x555245434F565F4B

.equ FAIL_LOAD,    1
.equ FAIL_VSTART,  2
.equ FAIL_S_TRAP,  3
.equ FAIL_M_TRAP,  4
.equ FAIL_U_TRAP,  5

_start:
    li      t0, (3 << 13) | (3 << 9)     # mstatus.FS = mstatus.VS = Dirty
    csrs    mstatus, t0
    # PMP: one TOR entry over all memory with R/W/X, so U-mode accesses are allowed and
    # the traps below come from translation, not from PMP.
    li      t0, -1
    csrw    pmpaddr0, t0
    li      t0, 0x0F
    csrw    pmpcfg0, t0

    # Zero the three page-table pages (root, L1, L0).
    li      s0, PT_L0
    li      t0, 0
    li      t1, 1536
1:  sd      t0, 0(s0)
    addi    s0, s0, 8
    addi    t1, t1, -1
    bnez    t1, 1b

    # root[2] -> L1, L1[0] -> L0 (VA 0x80000000 has VPN2=2, VPN1=0).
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

    # L1[7] is a 2 MiB leaf covering VA 0x80E00000..0x80FFFFFF (identity PA 0x80E00000),
    # so the first 128 elements of the vector access at 0x80FFFC00 translate through a
    # superpage and the fault falls on the next 4 KiB page at 0x81000000.
    li      s0, PT_L1
    li      t0, (0x80E00 << 10) | 0xD7
    sd      t0, (7 * 8)(s0)

    # L0 leaves.  Page 0 (user text) U|R|W|X|A|D = 0xDF.  Pages 1 (flags) and 2 (OLD/NEW)
    # U|R|W|A|D = 0xD7.  Page 5 (trap log), page 8 (S handler text, U=0), page 10 (the L0
    # page itself, so the S handler can store the new PTE) are kernel pages (U=0).
    # Pages 4 and 6 are deliberately left invalid for demand paging.
    li      s0, PT_L0
    li      t0, (0x80000 << 10) | 0xDF
    sd      t0, 0(s0)
    li      t0, (0x80001 << 10) | 0xD7
    sd      t0, 8(s0)
    li      t0, (0x80002 << 10) | 0xD7
    sd      t0, 16(s0)
    li      t0, (0x80005 << 10) | 0xC7
    sd      t0, (5 * 8)(s0)
    li      t0, (0x80008 << 10) | 0xCF
    sd      t0, (8 * 8)(s0)
    li      t0, (0x8000A << 10) | 0xC7
    sd      t0, (10 * 8)(s0)

    # Trap log cursor; kernel-private s8/s9.
    li      s8, TLOG_ADDR
    li      s9, 0

    # Delegate page faults and access faults to S-mode.
    li      t0, (1 << 1) | (1 << 5) | (1 << 7) | (1 << 12) | (1 << 13) | (1 << 15)
    csrw    medeleg, t0
    la      t0, urecov_handler
    csrw    stvec, t0
    la      t0, m_trap
    csrw    mtvec, t0

    # Let S-mode read/write U=1 pages on the failure path (SUM); normal handler accesses
    # are kernel pages U=0.
    li      t0, (1 << 18)
    csrs    mstatus, t0

    # Publish the tables to the page walker before turning translation on.
    fence rw, rw
    fence.i
    li      t0, (8 << 60)
    li      t1, PT_ROOT
    srli    t1, t1, 12
    or      t0, t0, t1
    csrw    satp, t0
    sfence.vma

    # Enter U-mode at u_entry.
    la      t0, u_entry
    csrw    mepc, t0
    csrr    t0, mstatus
    li      t1, ~(3 << 11)
    and     t0, t0, t1
    csrw    mstatus, t0
    mret

# ---------------------------------------------------------------------------
# U-mode program
# ---------------------------------------------------------------------------
u_entry:
    # (1) load from an unmapped page: cause 13, handler maps it, load is retried.
    li      a1, PROBE_LOAD
probe_load:
    ld      a2, 0(a1)
    li      a3, 0x123456789ABCDEF0
    bne     a2, a3, fail_load

    # (2) store to an unmapped page: cause 15, handler maps it, store is retried.
    li      a1, PROBE_STORE
    li      a2, 0x55AA55AA55AA55AA
probe_store:
    sd      a2, 0(a1)

    # (3) vector load over an unmapped page: Sv39 page fault cause 13 at tval=0x81000000,
    # vstart = 128.  The handler sets a0 = BASE_NEW and returns; the retry resumes at
    # element 128.
    li      a4, 256
    vsetvli a5, a4, e64, m1, ta, ma
    li      a1, OLD_ADDR
    vle64.v v1, (a1)
    csrw    vstart, zero
    li      a0, 0x80FFFC00
vec_fault:
    vle64.v v1, (a0)
    csrr    a3, vstart
    bnez    a3, fail_vstart

    li      a1, OUT_ADDR
    vse64.v v1, (a1)
    li      a1, STAT_ADDR
    li      a2, UREC_PASS
    sd      a2, 0(a1)
    li      a1, DONE_ADDR
    li      a2, DONE_MAGIC
    sd      a2, 0(a1)
    fence rw, rw
    fence.i
    j       u_spin

fail_load:
    li      a0, FAIL_LOAD
    j       u_fail
fail_vstart:
    li      a0, FAIL_VSTART
u_fail:
    li      a1, FAIL_ADDR
    sd      a0, 0(a1)
    li      a1, DONE_ADDR
    li      a2, DONE_MAGIC
    sd      a2, 0(a1)
    fence rw, rw
    fence.i
u_spin:
    j       u_spin

# ---------------------------------------------------------------------------
# Kernel pages: everything from here lives in the U=0 page 0x80008000.
# ---------------------------------------------------------------------------
.org 0x8000
urecov_handler:
    csrr    t0, scause
    csrr    t1, sepc
    csrr    t2, stval
    csrr    t3, vstart
    sd      t0, 0(s8)
    sd      t1, 8(s8)
    sd      t2, 16(s8)
    sd      t3, 24(s8)
    addi    s8, s8, 32
    addi    s9, s9, 1
    li      t4, 13
    beq     t0, t4, handle_pf
    li      t4, 15
    beq     t0, t4, handle_pf
    li      t4, 5
    beq     t0, t4, handle_vfault
    li      a0, FAIL_S_TRAP
    j       s_fail

handle_pf:
    # The vector recovery trap is a page fault at the first element of the unmapped
    # second page (0x81000000): rewrite the base instead of demand-mapping the page.
    li      t4, 0x81000000
    beq     t2, t4, handle_vfault
    # Map the faulting page with a 4 KiB leaf whose PPN is stval>>12 and U|R|W|A|D.
    # VPN0 is bits 20:12 of the faulting virtual address.
    srli    t4, t2, 12
    andi    t4, t4, 0x1FF
    slli    t4, t4, 3
    li      t5, PT_L0
    add     t5, t5, t4
    srli    t6, t2, 12
    slli    t6, t6, 10
    ori     t6, t6, 0xD7
    sd      t6, 0(t5)
    fence rw, rw
    fence.i
    sfence.vma
    sret

handle_vfault:
    li      a0, BASE_NEW
    sret

s_fail:
    li      t5, FAIL_ADDR
    sd      a0, 0(t5)
    li      t5, DONE_ADDR
    li      t6, DONE_MAGIC
    sd      t6, 0(t5)
    fence rw, rw
    fence.i
s_fail_spin:
    j       s_fail_spin

    .balign 4
m_trap:
    csrr    t0, mcause
    slli    t0, t0, 32
    ori     t0, t0, FAIL_M_TRAP
    li      t1, FAIL_ADDR
    sd      t0, 0(t1)
    li      t1, DONE_ADDR
    li      t2, DONE_MAGIC
    sd      t2, 0(t1)
    fence rw, rw
    fence.i
m_trap_spin:
    j       m_trap_spin
