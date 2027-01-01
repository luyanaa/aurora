# soc_xlate.S -- first-phase vector translation integration tests on CVA6 + Aurora.
#
# The kernel sets up two Sv39 roots that differ in one shared virtual page and runs
# a U-mode program under M-mode trap control. It checks, in one boot:
#
#   1. same VA, different ASID, different PA: root A (ASID 1) maps 0x80020000 to
#      physical 0x80012000, root B (ASID 2) maps it to 0x80013000. A vector load in
#      ASID 1 gets A's data; switching satp to ASID 2 without an sfence keeps the
#      TLB entry isolated by ASID and gets B's data; switching back to ASID 1 gets A
#      again. If the TLB ignored ASID this last load would read the B entry.
#   2. U-mode access to a supervisor page: a page mapped U=0 must raise causes 13
#      (load) and 15 (store) with the exact virtual address in mtval. The handler
#      logs the two traps and skips the faulting instruction.
#   3. cross-page vector load/store with non-contiguous physical pages: the source
#      pages appear adjacent in VA (0x80040000 / 0x80041000) but live at physical
#      0x80040000 / 0x80048000; the destination pages appear adjacent in VA
#      (0x80042000 / 0x80043000) but live at 0x80050000 / 0x80058000. A 16-element
#      load overlaps the page boundary at +0xFC0 and a 16-element store crosses the
#      destination boundary, so every beat on the second page must be translated.
#   4. masked-off elements must not fault: a 16-element masked load from base
#      0x80060FC0 has its second page (0x80061000) unmapped, and the mask selects
#      only elements 0..7. The load completes, writes the mapped elements, and logs
#      no trap.
#   5. sfence.vma invalidates old translations: 0x80064000 is first mapped to
#      physical 0x80064000 (OLD). After both a vector load and a scalar load cache
#      the translation, the handler rewrites the leaf to 0x80065000 (NEW), flushes
#      and executes sfence.vma. The retried loads must read NEW on both paths.
#   6. store prestart does not duplicate device side effects: a translated alias
#      0x80068000 -> physical device window 0x70000000 takes a 256-element vector
#      store across four lanes with vstart=8. Each lane owns 64 elements = 8 beats
#      of eight 64-bit elements; the first beat of lane 0 (elements 0..7) is wholly
#      below vstart and is trimmed, so 31 beats in four lane bursts may reach the
#      device. The HBLSU must see the physical address in the non-idempotent window
#      (st_aw_nonidem) and the four device bursts must serialize: no address phase
#      while a previous device B is pending.
#
# The trap log at 0x80006000 holds {cause, epc, tval, vstart} for every fault; the
# two supervisor-page faults are the only entries. M-mode handler records commands
# from U-mode through a7 (1 = switch to root B/ASID2, 2 = switch to root A/ASID1,
# 3 = rewrite 0x80064000's leaf and sfence).

.option norvc
.section .text
.globl _start

.equ DONE_ADDR,    0x80001000
.equ FAIL_ADDR,    0x80001008
.equ STAT_ADDR,    0x80001010
.equ LOG_ADDR,     0x80006000
.equ DONE_MAGIC,   0x600D1EAF
.equ XLATE_PASS,   0x584C4154455F4F4B

.equ PT_ROOT_A,    0x80070000
.equ PT_ROOT_B,    0x80071000
.equ PT_L1_A,      0x80072000
.equ PT_L1_B,      0x80073000
.equ PT_L0_A,      0x80074000
.equ PT_L0_B,      0x80075000

.equ VA_SHARED,    0x80020000
.equ PA_ASID_A,    0x80012000
.equ PA_ASID_B,    0x80013000
.equ OUT_A1,       0x80080000
.equ OUT_A2,       0x80081000
.equ OUT_A3,       0x80082000

.equ VA_SLOAD,     0x80028000
.equ VA_SSTORE,    0x80029000

.equ VA_CROSS_L,   0x80040000
.equ VA_CROSS_R,   0x80041000
.equ PA_CROSS_R,   0x80048000
.equ VA_STORE_L,   0x80042000
.equ VA_STORE_R,   0x80043000
.equ PA_STORE_L,   0x80050000
.equ PA_STORE_R,   0x80058000

.equ VA_MASK_L,    0x80060000
.equ VA_MASK_R,    0x80061000
.equ VA_MASK_SRC,  0x80062000
.equ VA_MASK_OUT,  0x80063000

.equ VA_REMAP,     0x80064000
.equ PA_OLD,       0x80064000
.equ PA_NEW,       0x80065000
.equ OUT_RM1,      0x80083000
.equ OUT_RM2,      0x80084000

.equ VA_DEV,       0x80068000
.equ DEV_SRC,      0x80069000

.equ FAIL_UNEXPECT, 0x0BAD

_start:
    li      t0, (3 << 13) | (3 << 9)       # mstatus.FS = mstatus.VS = Dirty
    csrs    mstatus, t0
    li      t0, -1
    csrw    pmpaddr0, t0
    li      t0, 0x0F
    csrw    pmpcfg0, t0

    # Zero all six page-table pages: [PT_ROOT_A .. PT_L0_B] is 0x80070000..0x80075FFF.
    li      s0, PT_ROOT_A
    li      t0, 0
    li      t1, 3072
1:  sd      t0, 0(s0)
    addi    s0, s0, 8
    addi    t1, t1, -1
    bnez    t1, 1b

    # root[2] -> L1, L1[0] -> L0 (VA 0x80000000 has VPN2 = 2, VPN1 = 0).
    li      s0, PT_ROOT_A
    li      t0, (PT_L1_A >> 12)
    slli    t0, t0, 10
    ori     t0, t0, 0x01
    sd      t0, 16(s0)
    li      s0, PT_L1_A
    li      t0, (PT_L0_A >> 12)
    slli    t0, t0, 10
    ori     t0, t0, 0x01
    sd      t0, 0(s0)

    li      s0, PT_ROOT_B
    li      t0, (PT_L1_B >> 12)
    slli    t0, t0, 10
    ori     t0, t0, 0x01
    sd      t0, 16(s0)
    li      s0, PT_L1_B
    li      t0, (PT_L0_B >> 12)
    slli    t0, t0, 10
    ori     t0, t0, 0x01
    sd      t0, 0(s0)

    # L0_A leaves. Code and flag pages 0..15 are U-mode executable and writable.
    li      s0, PT_L0_A
    li      t0, (0x80000 << 10) | 0xDF
    li      t1, 16
2:  sd      t0, 0(s0)
    addi    s0, s0, 8
    li      t2, 1 << 10
    add     t0, t0, t2
    addi    t1, t1, -1
    bnez    t1, 2b

    # Result pages 0x80..0x84 are U=1 RWAD identity leaves.
    li      s0, PT_L0_A
    li      t0, (0x80080 << 10) | 0xD7
    li      t1, 5
    li      s1, (0x80 * 8)
    add     s0, s0, s1
3:  sd      t0, 0(s0)
    addi    s0, s0, 8
    li      t2, 1 << 10
    add     t0, t0, t2
    addi    t1, t1, -1
    bnez    t1, 3b

    # The shared page: ASID 1 root maps VA 0x80020000 -> PA 0x80012000.
    li      s0, PT_L0_A
    li      t0, (0x80012 << 10) | 0xD7
    sd      t0, (0x20 * 8)(s0)
    # Supervisor-only pages U=0 for the U-mode fault controls.
    li      t0, (0x80028 << 10) | 0xC7
    sd      t0, (0x28 * 8)(s0)
    li      t0, (0x80029 << 10) | 0xC7
    sd      t0, (0x29 * 8)(s0)
    # Cross-page vector pages: non-contiguous physical for the second page of each.
    li      t0, (0x80040 << 10) | 0xD7
    sd      t0, (0x40 * 8)(s0)
    li      t0, (0x80048 << 10) | 0xD7
    sd      t0, (0x41 * 8)(s0)
    li      t0, (0x80050 << 10) | 0xD7
    sd      t0, (0x42 * 8)(s0)
    li      t0, (0x80058 << 10) | 0xD7
    sd      t0, (0x43 * 8)(s0)
    # Masked load pages: 0x60 mapped, 0x61 deliberately unmapped.
    li      t0, (0x80060 << 10) | 0xD7
    sd      t0, (0x60 * 8)(s0)
    li      t0, (0x80062 << 10) | 0xD7
    sd      t0, (0x62 * 8)(s0)
    li      t0, (0x80063 << 10) | 0xD7
    sd      t0, (0x63 * 8)(s0)
    # Remap page starts mapped to PA_OLD.
    li      t0, (0x80064 << 10) | 0xD7
    sd      t0, (0x64 * 8)(s0)
    # Device alias VA 0x80068000 -> physical device window 0x70000000.
    li      t0, (0x70000 << 10) | 0xD7
    sd      t0, (0x68 * 8)(s0)
    li      t0, (0x80069 << 10) | 0xD7
    sd      t0, (0x69 * 8)(s0)

    # Copy the L0_A mapping into L0_B, then point the shared VA at PA_ASID_B.
    li      s0, PT_L0_A
    li      s1, PT_L0_B
    li      t0, 512
4:  ld      t1, 0(s0)
    sd      t1, 0(s1)
    addi    s0, s0, 8
    addi    s1, s1, 8
    addi    t0, t0, -1
    bnez    t0, 4b
    li      s0, PT_L0_B
    li      t0, (0x80013 << 10) | 0xD7
    sd      t0, (0x20 * 8)(s0)

    # Trap log cursor and count in kernel-private s8/s9. The U-mode code below
    # uses only t/a registers, so the handler may use s5..s11 without clobbering it.
    li      s8, LOG_ADDR
    li      s9, 0

    # All traps go to M-mode: the handler itself decides what is expected.
    csrw    medeleg, zero
    la      t0, m_handler
    csrw    mtvec, t0

    # Publish the tables, turn on Sv39 with root A and ASID 1, then enter U-mode.
    fence   rw, rw
    fence.i
    li      t0, (8 << 60) | (1 << 44)
    li      t1, (PT_ROOT_A >> 12)
    or      t0, t0, t1
    csrw    satp, t0
    sfence.vma

    la      t0, u_entry
    csrw    mepc, t0
    csrr    t0, mstatus
    li      t1, ~(3 << 11)
    and     t0, t0, t1
    csrw    mstatus, t0
    mret

# ---------------------------------------------------------------------------
# U-mode test program
# ---------------------------------------------------------------------------
u_entry:
    # ---- (1) same VA, different ASID.
    li      a4, 16
    vsetvli a5, a4, e64, m1, ta, ma
    csrw    vstart, zero
    li      a1, VA_SHARED
    vle64.v v1, (a1)
    li      a2, OUT_A1
    vse64.v v1, (a2)

    li      a7, 1                    # switch to root B / ASID 2, no sfence
    ecall

    vsetvli a5, a4, e64, m1, ta, ma
    csrw    vstart, zero
    li      a1, VA_SHARED
    vle64.v v1, (a1)
    li      a2, OUT_A2
    vse64.v v1, (a2)

    li      a7, 2                    # switch back to root A / ASID 1, no sfence
    ecall

    vsetvli a5, a4, e64, m1, ta, ma
    csrw    vstart, zero
    li      a1, VA_SHARED
    vle64.v v1, (a1)
    li      a2, OUT_A3
    vse64.v v1, (a2)

    # ---- (2) U-mode scalar access to supervisor pages: causes 13 and 15.
    li      a1, VA_SLOAD
    ld      a2, 0(a1)                # fault 13, handler logs and skips
    li      a1, VA_SSTORE
    sd      a2, 0(a1)                # fault 15, handler logs and skips

    # ---- (3) cross-page vector load and store, non-contiguous physical pages.
    li      a4, 16
    vsetvli a5, a4, e64, m1, ta, ma
    csrw    vstart, zero
    li      a1, VA_CROSS_L + 0xFC0
    vle64.v v2, (a1)
    li      a2, VA_STORE_L + 0xFC0
    vse64.v v2, (a2)

    # ---- (4) masked-off elements into an unmapped page must not fault.
    vsetvli a5, a4, e64, m1, ta, ma
    csrw    vstart, zero
    li      a1, VA_MASK_SRC
    vle64.v v4, (a1)
    li      a2, 7
    vmsleu.vx v0, v4, a2             # v0 selects elements whose input value <= 7
    li      a1, VA_MASK_L + 0xFC0
    vle64.v v3, (a1), v0.t
    li      a2, VA_MASK_OUT
    vse64.v v3, (a2)

    # ---- (5) sfence.vma invalidates old translations after a leaf rewrite.
    li      a4, 4
    vsetvli a5, a4, e64, m1, ta, ma
    csrw    vstart, zero
    li      a1, VA_REMAP
    vle64.v v1, (a1)                 # caches OLD in the vector TLB
    li      a2, OUT_RM1
    vse64.v v1, (a2)
    ld      a3, 0(a1)                # caches OLD in the scalar TLB
    sd      a3, 0x100(a2)

    li      a7, 3                    # rewrite leaf to PA_NEW and sfence.vma
    ecall

    vsetvli a5, a4, e64, m1, ta, ma
    csrw    vstart, zero
    li      a1, VA_REMAP
    vle64.v v1, (a1)                 # must read NEW after the fence
    li      a2, OUT_RM2
    vse64.v v1, (a2)
    ld      a3, 0(a1)                # scalar path must also read NEW
    sd      a3, 0x100(a2)

    # ---- (6) translated device-window store with prestart = 8.
    # 64 elements cross lane 0/1, so the non-idempotent unit issues two serialized
    # device bursts; the beat wholly below vstart is trimmed, so 7 beats may reach
    # the device instead of the 8 of an unfiltered store.
    li      a4, 256
    vsetvli a5, a4, e64, m1, ta, ma
    csrw    vstart, zero
    li      a1, DEV_SRC
    vle64.v v5, (a1)
    li      a2, 8
    csrw    vstart, a2
    li      a1, VA_DEV
    vse64.v v5, (a1)
    csrw    vstart, zero

    # ---- pass status and stop in a one-instruction loop.
    li      a1, STAT_ADDR
    li      a2, XLATE_PASS
    sd      a2, 0(a1)
    li      a1, DONE_ADDR
    li      a2, DONE_MAGIC
    sd      a2, 0(a1)
    fence   rw, rw
    fence.i
u_spin:
    j       u_spin

# ---------------------------------------------------------------------------
# M-mode trap handler
# ---------------------------------------------------------------------------
    .balign 4
m_handler:
    csrr    s5, mcause
    csrr    s6, mepc
    csrr    s7, mtval

    # System calls from U-mode are the context-switch / remap commands, not faults.
    li      s10, 8
    beq     s5, s10, do_ecall

    # Log the fault entry {cause, epc, tval, vstart}.
    csrr    s11, vstart
    sd      s5, 0(s8)
    sd      s6, 8(s8)
    sd      s7, 16(s8)
    sd      s11, 24(s8)
    addi    s8, s8, 32
    addi    s9, s9, 1

    # Only the two supervisor-page controls are expected faults.
    li      s10, 13
    bne     s5, s10, chk_store_fault
    li      s10, VA_SLOAD
    beq     s7, s10, skip_instr
    j       unexpected

chk_store_fault:
    li      s10, 15
    bne     s5, s10, unexpected
    li      s10, VA_SSTORE
    beq     s7, s10, skip_instr

unexpected:
    li      s10, FAIL_ADDR
    li      s11, FAIL_UNEXPECT
    sd      s11, 0(s10)
    addi    s6, s6, 4
    csrw    mepc, s6
    mret

skip_instr:
    addi    s6, s6, 4
    csrw    mepc, s6
    mret

do_ecall:
    li      s10, 1
    beq     a7, s10, switch_b
    li      s10, 2
    beq     a7, s10, switch_a
    li      s10, 3
    beq     a7, s10, remap
    j       unexpected

switch_b:
    # Sv39, ASID 2, root B; no sfence so ASID-tag isolation is tested.
    li      s10, (8 << 60) | (2 << 44)
    li      s11, (PT_ROOT_B >> 12)
    or      s10, s10, s11
    csrw    satp, s10
    addi    s6, s6, 4
    csrw    mepc, s6
    mret

switch_a:
    li      s10, (8 << 60) | (1 << 44)
    li      s11, (PT_ROOT_A >> 12)
    or      s10, s10, s11
    csrw    satp, s10
    addi    s6, s6, 4
    csrw    mepc, s6
    mret

remap:
    # Rewrite VPN0=0x64 in both roots to PA_NEW and invalidate every stale entry.
    li      s10, PT_L0_A
    li      s11, (0x80065 << 10) | 0xD7
    sd      s11, (0x64 * 8)(s10)
    li      s10, PT_L0_B
    sd      s11, (0x64 * 8)(s10)
    fence   rw, rw
    fence.i
    sfence.vma
    addi    s6, s6, 4
    csrw    mepc, s6
    mret
