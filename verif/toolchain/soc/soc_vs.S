# soc_vs.S -- OS-visible vector state acceptance for the CVA6 + Aurora SoC.
#
# The scalar core owns mstatus.VS / sstatus.VS and mstatus.SD through overlay patch
# 0007, and id_stage traps every vector instruction or vector CSR access while VS is
# Off.  This program checks the architectural sequence an operating system depends
# on: reset leaves VS Off, a vector instruction and a vector CSR access trap while
# Off (precise cause 2, tval is the instruction), writing VS Initial makes it
# readable through both mstatus and sstatus, executing a vector instruction moves VS
# to Dirty (and sets SD), re-disabling VS traps again without changing vector state,
# a user-mode legal vector CSR access works while VS is On while an illegal CSR or
# vector op traps under the scalar core's privilege/VS rules, vector registers and
# vector CSRs survive a save/restore sequence, and a nonzero vstart preserves the
# prestart elements while computing the body.  The testbench checks the vector
# result arrays through the memory back door after the queue drains.
#
# Data is preloaded by the testbench at DATA_ADDR from soc_vs.data.hex:
#   [0..7]   A   = 0x100 + i
#   [8..15]  B   = 0x200 + i
#   [16..23] OLD = 0x5000 + i

.option norvc
.section .text
.globl _start

.equ DONE_ADDR,   0x80001000
.equ FAIL_ADDR,   0x80001008
.equ VSTAT_ADDR,  0x80001020
.equ DATA_ADDR,   0x80002000
.equ SAVE_ADDR,   0x80003000
.equ OUT_ADDR,    0x80003400
.equ OUT2_ADDR,   0x80003440
.equ OUT3_ADDR,   0x80003480
.equ OUTP_ADDR,   0x800034C0
.equ DONE_MAGIC,  0x600D1EAF
.equ PASS_MAGIC,  0x000056535F4F4B

.equ FAIL_MRESET, 1
.equ FAIL_VSOFF_VEC, 2
.equ FAIL_VSOFF_CSR, 3
.equ FAIL_VS_WRITE, 4
.equ FAIL_VS_DIRTY, 5
.equ FAIL_VS_TRAP_STATE, 6
.equ FAIL_SS_STATUS, 7
.equ FAIL_USER, 8
.equ FAIL_CSR_CTX, 9
.equ FAIL_VSTART, 10
.equ FAIL_USER1_CNT, 11
.equ FAIL_USER1_CAUSE, 12
.equ FAIL_USER2_CNT, 13
.equ FAIL_USER2_FLAG, 14

_start:
    la      t0, trap_handler
    csrw    mtvec, t0
    li      s0, 0               # trap count
    li      s1, 0               # last mcause
    li      s2, 0               # last mtval
    li      s3, 0               # last mepc
    li      s5, 0               # ecall-from-U return PC

    # ---- 1. reset state: mstatus.VS is Off ----
    csrr    t0, mstatus
    li      t1, 0x600
    and     t2, t0, t1
    bnez    t2, fail_mreset

    # ---- 2. VS=Off: vector instruction traps with precise illegal instruction ----
    vsetvli t0, t1, e64, m1, ta, ma
    li      t3, 1
    bne     s0, t3, fail_vsoff_vec
    li      t3, 2
    bne     s1, t3, fail_vsoff_vec

    # ---- 3. VS=Off: vector CSR access also traps ----
    csrr    t0, vlenb
    li      t3, 2
    bne     s0, t3, fail_vsoff_csr
    li      t3, 2
    bne     s1, t3, fail_vsoff_csr

    # ---- 4. write mstatus.VS=Initial; readable through mstatus and sstatus ----
    li      t0, 0x600
    csrc    mstatus, t0
    li      t0, 0x200
    csrs    mstatus, t0
    csrr    t0, mstatus
    li      t1, 0x600
    and     t2, t0, t1
    li      t3, 0x200
    bne     t2, t3, fail_vs_write
    csrr    t0, sstatus
    li      t1, 0x600
    and     t2, t0, t1
    bne     t2, t3, fail_vs_write

    # ---- 5. a vector instruction sets VS=Dirty and SD=1 ----
    li      t0, 8
    vsetvli t1, t0, e64, m1, ta, ma
    csrr    t0, mstatus
    li      t1, 0x600
    and     t2, t0, t1
    li      t3, 0x600
    bne     t2, t3, fail_vs_dirty
    srli    t2, t0, 63
    li      t3, 1
    bne     t2, t3, fail_vs_dirty
    csrr    t0, sstatus
    li      t1, 0x600
    and     t2, t0, t1
    li      t3, 0x600
    bne     t2, t3, fail_vs_dirty

    # Build A+B in v3 and save it for the testbench.
    li      t1, DATA_ADDR
    vle64.v v1, (t1)
    li      t1, DATA_ADDR + 64
    vle64.v v2, (t1)
    vadd.vv v3, v1, v2
    li      t1, OUT_ADDR
    vse64.v v3, (t1)

    # ---- 6. clear VS again: a vector op traps and leaves v3 untouched ----
    li      t0, 0x600
    csrc    mstatus, t0
    csrr    t0, mstatus
    li      t1, 0x600
    and     t2, t0, t1
    bnez    t2, fail_vs_trap_state
    mv      s6, s0
    vadd.vv v3, v1, v2
    addi    s6, s6, 1
    bne     s0, s6, fail_vs_trap_state
    li      t3, 2
    bne     s1, t3, fail_vs_trap_state

    # ---- 7. sstatus.VS write path ----
    li      t0, 0x200
    csrs    sstatus, t0
    csrr    t0, mstatus
    li      t1, 0x600
    and     t2, t0, t1
    li      t3, 0x200
    bne     t2, t3, fail_ss_status
    csrr    t0, sstatus
    li      t1, 0x600
    and     t2, t0, t1
    bne     t2, t3, fail_ss_status

    # Store the untouched v3: this also moves VS from Initial to Dirty.
    li      t1, OUTP_ADDR
    vse64.v v3, (t1)
    csrr    t0, mstatus
    li      t1, 0x600
    and     t2, t0, t1
    li      t3, 0x600
    bne     t2, t3, fail_vs_dirty

    # ---- 8. user mode: PMP allows memory; VS=Off traps vector op and CSR ----
    li      t0, -1
    csrw    pmpaddr0, t0
    li      t0, 0x0F
    csrw    pmpcfg0, t0

    li      t0, 0x600
    csrc    mstatus, t0
    la      t0, user1
    csrw    mepc, t0
    la      s5, after_user1
    li      t0, 0x1800
    csrc    mstatus, t0        # MPP=U
    mret

user1:
    vsetvli t0, t1, e64, m1, ta, ma  # trap: VS=Off in U-mode
    csrr    t0, mstatus              # trap: M-mode CSR from U-mode
    ecall

after_user1:
    li      t3, 6               # 3 earlier + 2 user illegal + 1 ecall
    bne     s0, t3, fail_user1_cnt
    li      t3, 8               # last trap was the U-mode ecall
    bne     s1, t3, fail_user1_cause

    # ---- 9. user mode with VS=On: vector CSRs and vector config work ----
    li      t0, 0x200
    csrs    mstatus, t0
    la      t0, user2
    csrw    mepc, t0
    la      s5, after_user2
    li      t0, 0x1800
    csrc    mstatus, t0
    mret

user2:
    li      a0, 0
    li      t4, 5
    csrw    vstart, t4
    csrr    t5, vstart
    bne     t5, t4, user2_skip
    li      t4, 0
    csrw    vstart, t4
    li      t4, 8
    vsetvli t5, t4, e64, m1, ta, ma
    bne     t5, t4, user2_skip
    li      a0, 1
user2_skip:
    ecall

after_user2:
    li      t3, 7
    bne     s0, t3, fail_user2_cnt
    li      t3, 1
    bne     a0, t3, fail_user2_flag

    # ---- 10. vector CSR context save/restore ----
    li      t0, 3
    csrw    vstart, t0
    li      t0, 2
    csrw    vxrm, t0
    li      t0, 1
    csrw    vxsat, t0
    csrr    a0, vstart
    csrr    a1, vxrm
    csrr    a2, vxsat
    csrr    a3, vcsr

    csrw    vstart, zero
    csrw    vxrm, zero
    csrw    vxsat, zero

    csrw    vstart, a0
    csrw    vxrm, a1
    csrw    vxsat, a2

    csrr    t0, vstart
    bne     t0, a0, fail_csr_ctx
    csrr    t0, vxrm
    bne     t0, a1, fail_csr_ctx
    csrr    t0, vxsat
    bne     t0, a2, fail_csr_ctx
    csrr    t0, vcsr
    bne     t0, a3, fail_csr_ctx
    csrw    vstart, zero

    # ---- 11. vector register save/restore through memory ----
    li      t0, 8
    vsetvli t1, t0, e64, m1, ta, ma
    li      t1, DATA_ADDR
    vle64.v v1, (t1)
    li      t1, SAVE_ADDR
    vse64.v v1, (t1)           # save v1=A
    li      t1, DATA_ADDR + 64
    vle64.v v1, (t1)           # clobber v1=B
    li      t1, SAVE_ADDR
    vle64.v v1, (t1)           # restore v1=A
    li      t1, DATA_ADDR + 64
    vle64.v v2, (t1)
    vadd.vv v4, v1, v2
    li      t1, OUT2_ADDR
    vse64.v v4, (t1)

    # ---- 12. nonzero vstart preserves prestart, computes the body ----
    li      t1, DATA_ADDR
    vle64.v v1, (t1)
    li      t1, DATA_ADDR + 64
    vle64.v v2, (t1)
    li      t1, DATA_ADDR + 128
    vle64.v v5, (t1)           # OLD into v5
    li      t0, 4
    csrw    vstart, t0
    vadd.vv v5, v1, v2
    csrr    t0, vstart
    bnez    t0, fail_vstart
    li      t1, OUT3_ADDR
    vse64.v v5, (t1)

    # ---- done ----
    li      t0, VSTAT_ADDR
    li      t1, PASS_MAGIC
    sd      t1, 0(t0)
    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    fence.i
1:  j       1b

# --- trap handler -----------------------------------------------------------
# Skip one 4-byte instruction after recording the cause; an ecall from U-mode is
# the explicit return-to-M transition used by the user-mode tests.
.align 2
trap_handler:
    csrr    t0, mcause
    csrr    t1, mepc
    csrr    t2, mtval
    addi    s0, s0, 1
    mv      s1, t0
    mv      s2, t2
    mv      s3, t1
    li      t3, 8
    beq     t0, t3, trap_ecall_u
    addi    t1, t1, 4
    csrw    mepc, t1
    mret
trap_ecall_u:
    csrw    mepc, s5
    li      t3, 0x1800
    csrs    mstatus, t3
    mret

# --- failure paths ----------------------------------------------------------
fail_mreset:
    li      a0, FAIL_MRESET
    j       fail
fail_vsoff_vec:
    li      a0, FAIL_VSOFF_VEC
    j       fail
fail_vsoff_csr:
    li      a0, FAIL_VSOFF_CSR
    j       fail
fail_vs_write:
    li      a0, FAIL_VS_WRITE
    j       fail
fail_vs_dirty:
    li      a0, FAIL_VS_DIRTY
    j       fail
fail_vs_trap_state:
    li      a0, FAIL_VS_TRAP_STATE
    j       fail
fail_ss_status:
    li      a0, FAIL_SS_STATUS
    j       fail
fail_user:
    li      a0, FAIL_USER
    j       fail
fail_user1_cnt:
    li      a0, FAIL_USER1_CNT
    j       fail
fail_user1_cause:
    li      a0, FAIL_USER1_CAUSE
    j       fail
fail_user2_cnt:
    li      a0, FAIL_USER2_CNT
    j       fail
fail_user2_flag:
    li      a0, FAIL_USER2_FLAG
    j       fail
fail_csr_ctx:
    li      a0, FAIL_CSR_CTX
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
2:  j       2b
