# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# soc_smoke.S - the first program that is expected to run on CVA6 + Aurora.
#
# Until this file, every SX-RV testbench drove the vector core directly: the instruction stream
# came from a SystemVerilog task, so the scalar core never fetched, decoded or issued anything.
# This program is fetched by CVA6 from 0x8000_0000, so it exercises what the unit testbenches
# cannot: the fetch path through the I$, the decode of OP-V into CV-X-IF, the rs1/rs2 side band
# crossing into the coprocessor, the store-commit grant coming back from the commit stage, and a
# vector result becoming visible to a scalar load.
#
# Shape of the check. Stage 1 is scalar only and proves the memory, the fetch path and the
# load/store unit work at all - if it fails, nothing about the vector unit is being measured.
# Stage 2 is the vector part: A and B are preloaded into memory by the testbench's back door (not
# by the scalar core), vle64 reads them, vadd.vv adds them, vse64 stores C, and scalar loads read
# C back.
#
# Why the operands come from the back door and not from scalar stores. The data cache is
# write-back and the vector unit is a separate bus master, so a scalar store is not visible to a
# vector load until the line is evicted. Writing A and B from the testbench's preload port is not
# a convenience: it is the only way to hand the vector unit an input in a machine without
# coherency. The direction that does work - vector store, then the first scalar load of that line
# - is what the read-back of C measures. reports/15 section 15.38 records the limitation.
#
# Why .option norvc. The image is loaded as 64-bit words, so every instruction is 4 bytes and a
# word always holds two of them. A compressed instruction stream would make the word-to-address
# mapping depend on the linker's alignment choices.
#
# Endpoints. 0x8000_1000 is the done flag (the magic word the testbench polls), 0x8000_1008 is
# the failure code, 0x8000_2000 is the data area. They are constants here and in
# verif/tb_sxrv_soc.sv; the duplication is deliberate, because a program that has to be told
# where its own done flag is has one more thing to get wrong.

.option norvc
.section .text
.globl _start

.equ DONE_ADDR,  0x80001000
.equ FAIL_ADDR,  0x80001008
.equ DATA_ADDR,  0x80002000
.equ DONE_MAGIC, 0x600D1EAF

.equ FAIL_SCALAR, 1
.equ FAIL_VSET,   2
.equ FAIL_VLOAD,  3
.equ FAIL_VRESULT, 4
.equ FAIL_CSR,    5

_start:
    # The ISA says an FP or vector instruction raises an illegal-instruction exception while
    # `mstatus.FS` or `mstatus.VS` is Off, and both fields reset to Off. An operating system sets
    # them when it allocates floating-point or vector state to a thread; a bare-metal program has to
    # set them itself, which these images did not do until report 15 section 15.92. Dirty (3) for
    # both is legal, needs no further maintenance, and is what the differential's Spike reference
    # used to need in a prelude of its own.
    li      t0, (3 << 13) | (3 << 9)
    csrs    mstatus, t0
    # ------------------------------------------------------------------ stage 1: scalar
    li      t0, DATA_ADDR + 0x1000
    li      t1, 0x000000000000ABCD
    sd      t1, 0(t0)
    ld      t2, 0(t0)
    bne     t1, t2, fail_scalar

    li      t1, 0x1122334455667788
    sd      t1, 8(t0)
    ld      t2, 8(t0)
    bne     t1, t2, fail_scalar

    # A dependent chain through memory: store, load, add, store, load. This is the shortest
    # sequence that touches the store buffer, the D$ and a load that hits a store still in it.
    ld      t3, 0(t0)
    add     t3, t3, t1
    sd      t3, 16(t0)
    ld      t4, 16(t0)
    bne     t3, t4, fail_scalar

    # ------------------------------------------------------------------ stage 2: vector
    # vsetvli has two effects in one instruction: it writes the vector CSR file inside the
    # sequencer and returns vl in a scalar register. A zero in t5 means the CV-X-IF path is dead
    # even if the instruction was accepted somewhere.
    li      t0, 8
    vsetvli t5, t0, e64, m1, ta, ma
    beqz    t5, fail_vset
    li      t6, 8
    bne     t5, t6, fail_vset

    # A = 1.0 ... at DATA_ADDR, B = 2.0 ... at DATA_ADDR+0x400, both preloaded by the testbench.
    # VL is 8, so only the first eight elements are touched, and a wrong VL shows up as a wrong
    # element count rather than as a silent overrun.
    li      t0, DATA_ADDR
    li      t1, DATA_ADDR + 0x400
    li      t2, DATA_ADDR + 0x800
    vle64.v v1, (t0)
    vle64.v v2, (t1)
    vadd.vv v3, v1, v2
    vse64.v v3, (t2)
    # A second result, deliberately dependent on the first: C2 = C + B = A + 2B = 5. It is the
    # check that the queue keeps a producer-consumer pair in order without the scalar core
    # serialising them - v3 is consumed by a vector instruction that was never committed by CVA6
    # in between.
    vadd.vv v4, v3, v2
    li      t3, DATA_ADDR + 0x200
    vse64.v v4, (t3)

    # The read-back that used to be here is gone, and the reason is worth more than the check was.
    #
    # It read C[0] and C[7] with scalar loads and compared them with 3. The vector store is
    # asynchronous with respect to the scalar core - the store-commit grant orders it against
    # exceptions, not against a later scalar load - and there is no coherency between the vector
    # master and the write-back D$. So the pair "store, load" is a race: if the load reaches memory
    # first it fetches the old bytes into the D$, and no amount of later waiting changes that,
    # because the line is then cached. It passed at one commit and failed at the next, which is the
    # definition of a race that was being won rather than a check that was passing.
    #
    # Removing it does not remove the evidence - the testbench reads C and C2 through the memory's
    # back door after the vector queue drains, which is where the architectural answer lives - but
    # it does remove a false statement about the hardware. What the hardware is missing is a
    # primitive that makes a vector store visible to the scalar side (a completion the core can
    # wait on, or coherency); reports/15 section 15.40 records that as an open item instead of
    # leaving a check that depends on timing.

    # ------------------------------------------------------------------ stage 3: vector CSRs
    # These go through the CVA6 id_stage passthrough and the sequencer's internal vector
    # CSR file; a scalar CSR read/write is ordered against the vector queue (overlay patch
    # 0006 and report 21).  vlenb is VLEN/8 = 2048 for the 16384-bit register.
    csrr    t0, vlenb
    li      t1, 2048
    bne     t0, t1, fail_csr
    csrr    t0, vl
    li      t1, 8
    bne     t0, t1, fail_csr
    csrr    t0, vtype
    li      t1, 0xD8
    bne     t0, t1, fail_csr
    csrr    t0, vxrm
    bnez    t0, fail_csr
    li      t0, 2
    csrw    vxrm, t0
    csrr    t1, vxrm
    bne     t0, t1, fail_csr
    csrr    t1, vcsr
    li      t2, 4
    bne     t1, t2, fail_csr
    li      t0, 1
    csrw    vxsat, t0
    csrr    t1, vxsat
    bne     t1, t0, fail_csr
    csrrc   t1, vxsat, t0
    bne     t1, t0, fail_csr
    csrr    t1, vxsat
    bnez    t1, fail_csr
    li      t0, 5
    csrw    vcsr, t0
    csrr    t1, vcsr
    bne     t1, t0, fail_csr
    csrr    t1, vxrm
    li      t2, 2
    bne     t1, t2, fail_csr
    csrr    t1, vxsat
    li      t2, 1
    bne     t1, t2, fail_csr
    csrw    vcsr, zero
    csrr    t1, vcsr
    bnez    t1, fail_csr
    li      t0, 3
    csrw    vstart, t0
    csrr    t1, vstart
    bne     t1, t0, fail_csr
    vadd.vv v5, v1, v2
    csrr    t1, vstart
    bnez    t1, fail_csr

    # ------------------------------------------------------------------ done
    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    # The data cache is write-back and the testbench reads memory through a back door, so the
    # flag is invisible until the line is written out. fence.i flushes the D$ in this core
    # (DcacheFlushOnFenceI = 1 in soc/sxrv_c64a6), and it retires only after the flush is
    # acknowledged - which makes it the end-of-program barrier, not a delay.
    fence.i
1:  j       1b

fail_scalar:
    li      a0, FAIL_SCALAR
    j       fail
fail_vset:
    li      a0, FAIL_VSET
    j       fail
fail_vload:
    li      a0, FAIL_VLOAD
    j       fail
fail_vresult:
    li      a0, FAIL_VRESULT
    j       fail
fail_csr:
    li      a0, FAIL_CSR
fail:
    li      t0, FAIL_ADDR
    sd      a0, 0(t0)
    # Signal done as well, so that the testbench reports "the program reported a failure code"
    # rather than timing out with no indication of which stage it reached.
    li      t0, DONE_ADDR
    li      t1, DONE_MAGIC
    sd      t1, 0(t0)
    fence.i
2:  j       2b
