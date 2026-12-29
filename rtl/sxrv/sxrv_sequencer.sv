// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// SX-RV sequencer: the coprocessor end of CVA6's CV-X-IF, and the whole reason the
// scalar core stays single-issue.
//
//   CVA6 issue stage  --1 instruction/cycle-->  [ sequencer ]  --2/cycle-->  6 units
//                                                  |  RAT 32 -> 192
//                                                  |  16-entry VIQ
//                                                  |  result / fault / commit
//
// Contract with CVA6 (wiring table in reports/09):
//   * X_ISSUE_REGISTER_SPLIT = 0, i.e. issue and register transactions are synchronous;
//     rs1/rs2 are captured on the accept cycle.
//   * issue_ready never rises when a physical register cannot be allocated, so the
//     scalar pipeline stalls instead of dropping an instruction.
//   * issue-as-commit: a non-writing operation frees its CVA6 scoreboard slot as soon
//     as its unit completes (the overlay releases it); a writing operation holds until
//     its result is delivered, so scalar writes stay in program order.
//   * kill_valid_i is a conservative full flush: CV-X-IF ids are allocated in issue
//     order, so killing id X implies dropping X and everything younger.

`ifndef SXRV_SEQUENCER_SV
`define SXRV_SEQUENCER_SV

module sxrv_sequencer #(
    parameter int unsigned DISP_PORTS = sxrv_pkg::DISP_PORTS,
    parameter int unsigned NUM_FU     = sxrv_pkg::NUM_FU,
    // Physical registers the renamer may allocate. The die point is 192
    // (sxrv_pkg::PHYS_VREGS), but the per-lane register file of Phase 1 holds 64
    // (sxrv_pkg::VRF_REGS), and a RAT that hands out a tag the lane cannot store would
    // alias two live values into one slot. The tag width stays PR_BITS so the queue
    // entries, the completion protocol and the CV-X-IF ids do not change when the
    // storage grows in Phase 2 - only this number does.
    parameter int unsigned PHYS        = sxrv_pkg::VRF_PHYS_SIM,
    // The architectural vector length of *this* instance, in elements. Defaults to the die's,
    // but the core passes N_LANES x ELEMS so a narrow instantiation cannot advertise a VLMAX
    // wider than the lanes can address - the vector CSRs and the `vsetvl` clamp both read it
    // from here rather than from the package.
    parameter int unsigned VL_ELEMS    = sxrv_pkg::VL_ELEMS
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // ---------------------------------------------------------------- CV-X-IF issue
    input  logic                        issue_valid_i,
    output logic                        issue_ready_o,
    input  logic [31:0]                 issue_instr_i,
    input  logic [sxrv_pkg::ID_W-1:0]   issue_id_i,
    output logic                        issue_accept_o,   // -> x_issue_resp.accept
    input  logic [63:0]                 issue_rs1_i,
    input  logic [63:0]                 issue_rs2_i,
    input  logic                        issue_rs_valid_i,
    // Hold: the CV-X-IF responder still has a result of its own to deliver, so an accept this
    // cycle would either be dropped or collide with it. One result per transaction and one
    // outstanding transaction at a time is the protocol; this is the sequencer's side of it.
    input  logic                        hold_i,
    // Vector state sideband, captured with the instruction.
    input  logic [63:0]                 vl_i,
    input  logic [63:0]                 vtype_i,
    input  logic                        vl_valid_i,
    // Architectural vstart sideband (scalar CSR owner supplies it with each instruction).
    input  logic [15:0]                 vstart_i,
    // ---------------------------------------------------------------- kill / flush
    input  logic                        kill_valid_i,
    input  logic [sxrv_pkg::ID_W-1:0]   kill_id_i,
    input  logic                        flush_i,
    // ---------------------------------------------------------------- result
    output logic                        result_valid_o,
    input  logic                        result_ready_i,
    output logic [sxrv_pkg::ID_W-1:0]   result_id_o,
    output logic [63:0]                 result_data_o,
    output logic [4:0]                  result_rd_o,
    output logic                        result_we_o,
    // Precise fault, surfaced one cycle before the retire that would commit it.
    output logic                        fault_valid_o,
    output logic [sxrv_pkg::ID_W-1:0]   fault_id_o,
    output logic [63:0]                 fault_tval_o,
    // The cause the unit reported (0 none, 2 illegal, 5/7 access, 13/15 page). It travels with the
    // fault rather than being reconstructed at retirement, because only the unit knows whether the
    // walk failed (5/7) or the mapping refused (13/15) - see reports/15 section 15.116.
    output logic [3:0]                  fault_cause_o,
    // vstart: the element a restart must resume at. Zero for a fault raised before the operation
    // moved anything, which is every fault except a memory unit's late one.
    output logic [15:0]                 fault_vstart_o,
    // ---------------------------------------------------------------- dispatch
    output logic [DISP_PORTS-1:0]       disp_valid_o,
    input  logic [DISP_PORTS-1:0]       disp_ready_i,
    output sxrv_pkg::disp_req_t         disp_req_o [DISP_PORTS],
    output logic [DISP_PORTS-1:0]       disp_fire_o,
    // ---------------------------------------------------------------- completion
    input  logic [NUM_FU-1:0]           done_valid_i,
    input  sxrv_pkg::done_t             done_i [NUM_FU],
    input  logic [sxrv_pkg::DMA_TAGS-1:0] dma_done_i,
    input  logic [sxrv_pkg::DMA_TAGS-1:0] dma_fault_i,
    input  logic [sxrv_pkg::DMA_TAGS-1:0] dma_kind_i,
    input  sxrv_pkg::mxstream_status_t mxstream_status_i [sxrv_pkg::DMA_TAGS],
    output logic [sxrv_pkg::DMA_TAGS-1:0] dma_ack_o,
    output logic [sxrv_pkg::DMA_TAGS-1:0] mxwait_ack_o,
    // Matrix-stream retirement observation. A successful `vmmacc.s` retirement consumes one
    // logical block; a faulting stream instruction aborts the group slot so software does not
    // have to recover it with an instruction that does not exist in this first version.
    output logic                        ret_stream_valid_o,
    output logic                        ret_stream_abort_o,
    output logic [2:0]                  ret_stream_tag_o,
    // ---------------------------------------------------------------- status
    // FP exception flags accumulated since the last clear, {NV, DZ, OF, UF, NX}, sticky. RVV
    // keeps these in the scalar `fflags` CSR, which the integrated machine owns: the vector side
    // exports the accumulation rather than a second copy that could disagree with it.
    output logic [4:0]                  fflags_o,
    input  logic                        fflags_clear_i,
    // Fixed-point saturate flag accumulated since the last clear (sticky at retire).
    output logic                        vxsat_o,
    input  logic                        vxsat_clear_i,
    // The one kill every piece of execution state has to honour, exported rather than
    // reconstructed downstream: it is flush_i, kill_valid_i *and* the sequencer's own fault
    // recovery, and a unit that only sees flush_i keeps running through a fault. The core
    // forwards this to every unit and closes its VRF ports with it in the kill cycle.
    output logic                        flush_o,
    // The committed map's image, one bit per physical register. The lanes' readiness frontier needs
    // it for the same reason the free list does: a kill makes every register outside this set
    // undefined, and inside it the architectural contents are still there. `p < ARCH_VREGS` is only
    // the same set before the first rename.
    output logic [PHYS-1:0]             arch_bm_o,
    // A store, accumulator-tile write, or DMA launch may write state the pipeline cannot undo.
    // High while the oldest entry in the queue is such an operation and it has not completed; the
    // memory units latch it against the idx/xid of the operation they hold, and the DMA launch is
    // gated by the same (idx, xid) pair before the descriptor is accepted. A stale grant cannot
    // reach a younger operation and a grant for a killed operation cannot arrive at all (the flush
    // empties the queue on the same edge).
    output logic                        st_commit_valid_o,
    output logic [sxrv_pkg::IDX_W-1:0]  st_commit_idx_o,
    output logic [sxrv_pkg::XID_W-1:0]  st_commit_xid_o,
    // Post-retire publication for an accumulator tile: this instruction has retired in program
    // order and its result becomes architectural. It is deliberately separate from the pre-retire
    // grant above - the grant releases a store, this moves the accumulator tile map's committed
    // location (reports/16 section 16.19.3), and a unit must not wait for retirement to report
    // done. Retirement is not cancelled by a younger kill, so this is not gated by flush_all.
    output logic                        ret_commit_valid_o,
    output logic [sxrv_pkg::IDX_W-1:0]  ret_commit_idx_o,
    output logic [sxrv_pkg::XID_W-1:0]  ret_commit_xid_o,
    output logic                        busy_o,
    output logic                        empty_o,
    output logic                        full_o,
    output logic [4:0]                  count_o,
    output logic [7:0]                  free_pr_o,
    // Physical-register lifecycle events for the mask cache invalidation.
    output logic                        pr_free_valid_o,
    output logic [sxrv_pkg::PR_BITS-1:0] pr_free_id_o,
    output logic                        pr_alloc_valid_o,
    output logic [sxrv_pkg::PR_BITS-1:0] pr_alloc_id_o,
    output logic                        barrier_o,
    output logic [31:0]                 perf_accept_o,
    output logic [31:0]                 perf_dispatch_o,
    output logic [31:0]                 perf_dual_o,
    output logic [31:0]                 perf_fence_stall_o
);

  // ---------------------------------------------------------------------------
  // Declarations first: no implicit nets, and the RAT/VIQ instances reference these.
  // ---------------------------------------------------------------------------
  sxrv_pkg::decoded_t   dec;
  logic                 flush_all;
  logic                 commit_valid;
  logic [sxrv_pkg::IDX_W-1:0] commit_idx;
  logic [sxrv_pkg::XID_W-1:0] commit_xid;

  logic [sxrv_pkg::AR_BITS-1:0] lookup_arch [5];
  logic [sxrv_pkg::PR_BITS-1:0] lookup_pr   [5];
  logic [sxrv_pkg::PR_BITS-1:0] alloc_pr;
  logic                         alloc_ok;
  logic                         alloc_req;

  logic                 accept_fire;
  logic                 push_ready;
  logic                 viq_full;
  logic                 viq_empty;
  logic [4:0]           viq_count;
  logic                 barrier_int;

  logic                 retire_valid;
  sxrv_pkg::viq_entry_t retire_entry;
  logic [63:0]          retire_data;
  logic                 retire_fault;
  logic [4:0]           retire_flags;
  logic                 retire_vxsat;
  logic                 vxsat_q;
  // Sticky FP exception accumulator. RVV puts these in the scalar `fflags` CSR, which the
  // integrated machine owns; the vector unit therefore exports the accumulation and lets the
  // integration decide where it lands, instead of keeping a second copy that can disagree.
  logic [4:0]           fflags_q;
  logic [63:0]          retire_tval;
  logic [3:0]           retire_cause;
  logic [15:0]          retire_vstart;
  logic                 retire_ack;
  logic                 retire_fire;

  logic                 perf_dual_pulse;
  logic [5:0]           seq_cnt;

  sxrv_pkg::viq_entry_t entry_in;

  assign dec       = sxrv_pkg::sxrv_decode(issue_instr_i);

  // ---------------------------------------------------------------------------
  // Fault recovery: one transaction, not a per-register patch
  //
  // A trapped instruction retires without committing, and everything younger than it is
  // wrong by construction - a trap must not be followed by a partially executed tail. The
  // recovery is therefore a whole-queue flush one cycle after the faulting instruction
  // retires: the queue drops every younger entry, the rename file restores spec <= arch and
  // rebuilds the free bitmap from the committed map, which returns every register the
  // discarded instructions had allocated as well as the faulting instruction's own
  // destination. Issue is held for both cycles, so nothing slips into the gap.
  //
  // Rolling back only the faulting instruction's own mapping - which is what the previous
  // version did - leaves the younger allocations in place: consider vadd v1 (faults),
  // vadd v1, vmacc v2, v1. After a single-register rollback the architectural map of v1 is
  // back at its pre-fault value while the queue still holds a dependent instruction that
  // will read the *speculative* mapping of v1. The dependencies are then consistent with a
  // map that no longer exists.
  //
  // What this does not do yet is quiesce the units: an operation dispatched in the fault
  // cycle still runs to completion, and its writeback is dropped by the queue's incarnation
  // tag. CVA6's exception port is what turns that into a full pipeline redirect; until the
  // interrupt interface is wired (reports/15, M1) this is the sequencer's whole recovery.
  // ---------------------------------------------------------------------------
  logic fault_recover_q;
  logic fault_recover;

  assign fault_recover = retire_fire && retire_fault;
  assign flush_all     = flush_i | kill_valid_i | fault_recover_q;
  // fault_recover is included for the same reason it gates issue_ready_o: the cycle the fault
  // retires is already too late to accept another instruction, so it is already too late to
  // let a lane keep filling or a memory unit keep draining.
  assign flush_o       = flush_all | fault_recover;
  assign st_commit_valid_o = commit_valid && !flush_all && !fault_recover;
  assign st_commit_idx_o   = commit_idx;
  assign st_commit_xid_o   = commit_xid;
  // A retired accumulator is architectural: the tile map publishes the pending version named by
  // the same (idx, xid) the pre-retire grant used. A faulting instruction publishes nothing.
  assign ret_commit_valid_o = retire_fire && !retire_fault &&
                              sxrv_pkg::sxrv_commits_tile(retire_entry.op);
  assign ret_commit_idx_o   = commit_idx;
  assign ret_commit_xid_o   = commit_xid;
  assign ret_stream_valid_o = retire_fire && !retire_fault &&
                              (retire_entry.op == sxrv_pkg::OP_VMMACC) &&
                              retire_entry.instr[31];
  assign ret_stream_abort_o = retire_fire && retire_fault &&
                              (((retire_entry.op == sxrv_pkg::OP_VMMACC) &&
                                retire_entry.instr[31]) || retire_entry.is_mxwait);
  assign ret_stream_tag_o   = retire_entry.is_mxwait ? retire_entry.dma_tag :
                              retire_entry.instr[30:28];

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) fault_recover_q <= 1'b0;
    else         fault_recover_q <= fault_recover;
  end

  // ---------------------------------------------------------------------------
  // Vector configuration: vtype / vl
  //
  // The CSR file owns the state; this module owns the arithmetic and the timing. A
  // configuration instruction is resolved combinationally at accept - so the very next
  // instruction to enter the queue reads the vl it established - and the value it computed
  // travels with its entry, which is what retirement commits. Committing the *speculative*
  // value instead would be wrong as soon as two vsetvls are in flight.
  //
  // The side-band (vl_i, vtype_i, vl_valid_i) is the CVA6 overlay's early copy of the same
  // two registers, and it wins when it is asserted: that is a forwarding path, not a second
  // source of truth. When it is not asserted the CSR file is the source, which is the case
  // for every test that does not model the overlay.
  // ---------------------------------------------------------------------------
  sxrv_pkg::vset_kind_e vset_kind;
  logic [63:0]          vset_vtypei;
  logic [63:0]          vset_avl;
  logic [63:0]          vset_vtype_next;
  logic [63:0]          vset_vl_next;
  logic [63:0]          csr_vl;
  logic [63:0]          csr_vtype;
  logic [63:0]          csr_vl_arch;
  logic [63:0]          csr_vtype_arch;
  logic [63:0]          csr_vstart;
  logic [63:0]          csr_vlenb;
  logic [63:0]          vl_src;
  logic [63:0]          vtype_src;
  logic [63:0]          vstart_src;
  logic                 vstart_active;

  assign vset_kind       = sxrv_pkg::sxrv_vset_kind(issue_instr_i);
  assign vset_vtypei     = sxrv_pkg::sxrv_vset_vtypei(issue_instr_i, issue_rs2_i);
  assign vset_avl        = sxrv_pkg::sxrv_vset_avl(issue_instr_i, issue_rs1_i, vl_src);
  assign vset_vtype_next = sxrv_pkg::sxrv_vtype_resolve(vset_vtypei);
  // The clamp takes the register width in bits, because VLMAX is VLEN/SEW and SEW is part of the
  // vtype being configured - a 32-bit element doubles the element count in the same registers.
  assign vset_vl_next    = sxrv_pkg::sxrv_vset_vl(vset_vtype_next, vset_avl,
                                                  VL_ELEMS * sxrv_pkg::ELEN_BITS);

  // The overlay's copy when it drives one, the file's own speculative value otherwise.
  assign vl_src    = vl_valid_i ? vl_i    : csr_vl;
  assign vtype_src = vl_valid_i ? vtype_i : csr_vtype;
  // vstart is owned by the scalar CSR file (it is written by traps and CSR instructions);
  // the sideband is the architectural value seen by the instruction being accepted.
  assign vstart_src    = {48'd0, vstart_i};
  assign vstart_active = (vstart_i != 16'd0) && (vstart_src < vl_src);

  sxrv_vcsr #(
      .VL_ELEMS (VL_ELEMS),
      // vlenb is the register width in bytes, so it follows the element count for the same
      // reason: VL_ELEMS x ELEN is what the lanes hold.
      .VLEN_BITS(VL_ELEMS * sxrv_pkg::ELEN_BITS)
  ) i_vcsr (
      .clk_i         (clk_i),
      .rst_ni        (rst_ni),
      .flush_i       (flush_all),
      .set_valid_i   (accept_fire && (vset_kind != sxrv_pkg::VSET_NONE)),
      .set_vtype_i   (vset_vtype_next),
      .set_vl_i      (vset_vl_next),
      .commit_valid_i(retire_fire && retire_entry.is_vsetvl),
      .commit_vtype_i(retire_entry.vtype),
      .commit_vl_i   (retire_entry.vl),
      .vtype_spec_o  (csr_vtype),
      .vl_spec_o     (csr_vl),
      .vtype_arch_o  (csr_vtype_arch),
      .vl_arch_o     (csr_vl_arch),
      .vstart_o      (csr_vstart),
      .vlenb_o       (csr_vlenb)
  );

  // ---------------------------------------------------------------------------
  // Rename: four read ports (vs1, vs2, vd, and v0 for a masked operation) and one allocate port.
  // ---------------------------------------------------------------------------
  assign lookup_arch[0] = dec.vs1;
  assign lookup_arch[1] = dec.vs2;
  assign lookup_arch[2] = dec.vd;
  // v0, the mask. Architectural index zero is a constant, so this port costs one map read and
  // no extra decode; it is looked up for every instruction and used only where uses_mask is set.
  assign lookup_arch[3] = '0;
  // The high half of an EMUL=2 source group for narrowing instructions; every other
  // operation maps this port to vs2 itself so the queue sees no new dependency.
  assign lookup_arch[4] = sxrv_pkg::sxrv_is_narrowing(issue_instr_i)
                          ? sxrv_pkg::AR_BITS'(dec.vs2 + 5'd1) : dec.vs2;
  // A physical register is consumed only when the instruction is *enqueued*. Gating this
  // with issue_valid alone leaks one register per cycle whenever the VIQ is full and the
  // upstream keeps issue_valid high - the leak is invisible until the free list empties and
  // every later instruction stalls in issue_ready. accept_fire is the only event that both
  // pushes the entry and remaps the architectural name, so it is the only event that may
  // change the free bitmap.
  // ---------------------------------------------------------------------------
  // A vector operation that moves no element writes no register
  // ---------------------------------------------------------------------------
  // vl = 0 is legal RVV and means "nothing", but under renaming the destination is a fresh
  // physical register: allocating one and committing it makes the architectural name point at
  // a register that no unit will ever write. The old contents of the destination are then
  // gone - an empty load would have destroyed the value of its own destination, which is the
  // purest form of the tail-merge problem (reports/15, sections 15.8 and 15.12).
  //
  // The fix at this boundary is the single zero-length policy in
  // sxrv_pkg::sxrv_vl0_is_noop: every operation that writes a vector register from vl and
  // whose architectural effect is empty at vl = 0 -- loads, gathers, VALU, VSFU and the
  // other unary/compute forms -- allocates nothing, commits nothing and frees nothing, so
  // the architectural map keeps pointing where it did.  OP_VMREAD is retained because its
  // transfer length is the matrix half-tile, independent of vl.
  //
  // Units that receive a legal zero-length operation still see writes_vreg = 0: the VFU
  // and SFU treat it as a no-op completion (after their own legality/rounding checks) and
  // never start the lanes, while the load/gather units naturally move no element.
  //
  // This covers vl = 0 exactly. The general case - vl > 0 with a tail that has to be preserved
  // from the old mapping - is a copy of the tail through the VRF, and is not this.
  logic eff_writes_vreg;

  always_comb begin
    eff_writes_vreg = dec.writes_vreg;
    // RVV: vstart >= vl (including vl = 0) means no destination element is updated, not
    // even an agnostic tail.  Treat it as the same no-allocation no-op as vl = 0.
    if (dec.writes_vreg && sxrv_pkg::sxrv_vl0_is_noop(dec.op) &&
        ((vl_src == 64'd0) || (vstart_src >= vl_src)))
      eff_writes_vreg = 1'b0;
  end

  // The allocation request is the accept, not a superset of it. `issue_valid && push_ready` was
  // the first form, and it is wrong in every cycle in which the port is *not* taking the
  // instruction although the queue has room: `hold_i` (the CV-X-IF shim raises it for the cycle
  // after each acknowledgement), `fault_recover`, and `!alloc_ok`. In those cycles the RAT
  // consumed a free bit for an instruction that was never enqueued, so the register was gone for
  // the rest of the program - a leak that does not break anything visibly, it just empties the
  // free list, and the SoC run found it as two registers missing after six vector operations.
  // `accept_fire` already implies push_ready, !flush_all, !fault_recover, !hold_i and alloc_ok,
  // so this can only ever allocate less than the old expression. It is also the same signal the
  // rename below uses, which is the property worth having: one definition of "this operation
  // happened", used by the allocator and by the map it updates.
  assign alloc_req      = accept_fire && eff_writes_vreg;

  // The mask cache invalidates when a physical register is released or reallocated.
  assign pr_free_valid_o  = retire_fire && retire_entry.writes_vreg;
  assign pr_free_id_o     = retire_fault ? retire_entry.pr_dst : retire_entry.pr_old;
  assign pr_alloc_valid_o = accept_fire && eff_writes_vreg;
  assign pr_alloc_id_o    = alloc_pr;

  sxrv_rat #(
      .ARCH (sxrv_pkg::ARCH_VREGS),
      .PHYS (PHYS)
  ) i_rat (
      .clk_i         (clk_i),
      .rst_ni        (rst_ni),
      .flush_i       (flush_all),
      .alloc_valid_i (alloc_req),
      .alloc_arch_i  (dec.vd),
      .alloc_pr_o    (alloc_pr),
      .alloc_ok_o    (alloc_ok),
      .remap_valid_i (accept_fire && eff_writes_vreg),
      .remap_arch_i  (dec.vd),
      .remap_pr_i    (alloc_pr),
      // A faulted instruction retires without committing anything: its mapping never
      // reaches the architectural map, the register it allocated goes straight back to the
      // free list, and the map it overwrote is restored. Committing a faulted op would make
      // the architectural name point at a register no unit will ever write - every later
      // read of that name then returns whatever the register happened to contain.
      .commit_valid_i(retire_fire && retire_entry.writes_vreg && !retire_fault),
      .commit_arch_i (retire_entry.vd_arch),
      .commit_pr_i   (retire_entry.pr_dst),
      .free_valid_i  (retire_fire && retire_entry.writes_vreg),
      .free_pr_i     (retire_fault ? retire_entry.pr_dst : retire_entry.pr_old),
      .rollback_valid_i(retire_fire && retire_entry.writes_vreg && retire_fault),
      .rollback_arch_i (retire_entry.vd_arch),
      .rollback_pr_i   (retire_entry.pr_old),
      .lookup_arch_i (lookup_arch),
      .lookup_pr_o   (lookup_pr),
      .arch_bm_o     (arch_bm_o),
      .free_count_o  (free_pr_o)
  );

  // ---------------------------------------------------------------------------
  // Issue handshake
  // ---------------------------------------------------------------------------
  // fault_recover as well as flush_all: the cycle the fault retires is the last cycle in
  // which accepting an instruction would be pointless, and the cycle after it is the flush.
  assign issue_ready_o  = !flush_all && !fault_recover && push_ready && !hold_i &&
                          (!eff_writes_vreg || alloc_ok);
  // CV-X-IF: accept tells the core the instruction has been taken. Asserting it merely
  // because the instruction decodes would lose it whenever the queue is full or a
  // physical register cannot be allocated, so it is gated by the same readiness that
  // makes the entry stick.
  assign issue_accept_o = dec.valid && issue_ready_o;
  assign accept_fire    = issue_valid_i && issue_ready_o && dec.valid;

  // ---------------------------------------------------------------------------
  // Entry construction
  // ---------------------------------------------------------------------------
  always_comb begin
    entry_in              = '0;
    entry_in.valid        = 1'b1;
    entry_in.instr        = issue_instr_i;
    entry_in.id           = issue_id_i;
    entry_in.fu           = dec.fu;
    entry_in.op           = dec.op;
    entry_in.vd_arch      = dec.vd;
    entry_in.vs1_arch     = dec.vs1;
    entry_in.vs2_arch     = dec.vs2;
    entry_in.pr_dst       = alloc_pr;
    entry_in.pr_old       = lookup_pr[2];
    entry_in.pr_src1      = lookup_pr[0];
    entry_in.pr_src2      = lookup_pr[1];
    entry_in.pr_src2_hi   = lookup_pr[4];
    // The mask is always v0, so its architectural index is a constant and only the physical
    // mapping has to be looked up.
    entry_in.pr_mask      = lookup_pr[3];
    entry_in.uses_mask    = dec.uses_mask;
    entry_in.has_pr_dst   = eff_writes_vreg;
    entry_in.wb           = dec.wb;
    entry_in.rd           = dec.rd;
    entry_in.writes_vreg  = eff_writes_vreg;
    // vd is a source, not just a destination, in two cases: a read-modify-write operation
    // (the fused multiply-add), and *any* operation writing a vector register under
    // vta = 0, because the lane merges the tail of the operation from the old vd. The
    // second case is the one that used to be missing: a short vadd could dispatch while the
    // load that owns the tail of its destination was still in flight, and the merge then
    // read a register that had not been written yet. vta is bit 6 of vtype (vma is 7).
    entry_in.reads_vd     = sxrv_pkg::sxrv_reads_vd(issue_instr_i, vtype_src[6], dec,
                                                     vtype_src[7], vstart_active);
    // vsetvl is *not* a fence. It has no unit to dispatch to - the VIQ keeps it ineligible for
    // that reason alone - and when this line was written the vector CSR file did not exist, so
    // the only honest behaviour was to accept the instruction, retire it in order and leave
    // vl/vtype alone. Marking it a fence also made it the queue's barrier, and reports/15
    // section 15.73 measured what that costs: nothing younger may dispatch while it waits, so a
    // strip-mined loop cannot start its next strip until its predecessor has drained - 463 of
    // `stream`'s 620 dependent cycles and 38% of the kernel, for a barrier the CSR file does
    // not need. What the file does instead is split the state: `vl`/`vtype` advance at accept, so
    // the instruction behind a pending vsetvl already reads the configuration it establishes,
    // and the value a vsetvl commits travels in its own entry, so two in flight are ordered by
    // retirement and a kill restores the committed copy. `fence.v` stays a fence: it is the only
    // instruction that orders anything.
    entry_in.is_fence     = (dec.op == sxrv_pkg::OP_FENCE_V);
    entry_in.is_vsetvl    = (dec.op == sxrv_pkg::OP_VSETVL);
    entry_in.is_dmawait   = (dec.op == sxrv_pkg::OP_DMA_WAIT) && !issue_instr_i[31];
    entry_in.is_mxwait    = (dec.op == sxrv_pkg::OP_DMA_WAIT) &&  issue_instr_i[31];
    // vill: a vector instruction issued under a configuration this datapath rejected is an illegal
    // instruction, and RVV says so at execution rather than at configuration. Only vsetvl can clear
    // vill, and a fence or a dma.wait touches no vector state, so those three are exempt. The check
    // reads the *same* vtype the instruction was issued with, which is the one in the entry.
    // vsetvl needs its own exemption now that it is no longer a fence: a vsetvli issued under a
    // vill configuration is the instruction that clears it, not one that faults.
    entry_in.fault_imm    = sxrv_pkg::sxrv_vtype_vill(vtype_src) && dec.valid &&
                            !entry_in.is_fence && !entry_in.is_vsetvl && !entry_in.is_dmawait &&
                            !entry_in.is_mxwait;
    entry_in.dma_tag      = entry_in.is_mxwait ? issue_instr_i[30:28] : dec.dma_tag;
    entry_in.rs1          = issue_rs1_i;
    entry_in.rs2          = issue_rs2_i;
    entry_in.vl           = vl_src;
    entry_in.vtype        = vtype_src;
    entry_in.vstart       = vstart_i;
    entry_in.seq          = seq_cnt;
    // A configuration instruction carries the state it *establishes*, not the state it read:
    // that is what retirement commits, and what a younger instruction in the same queue must
    // be able to see in its own entry.
    if (dec.op == sxrv_pkg::OP_VSETVL) begin
      entry_in.vtype = vset_vtype_next;
      entry_in.vl    = vset_vl_next;
      entry_in.vstart = 16'd0;   // vset{i}vl{i} resets vstart
    end
  end

  // ---------------------------------------------------------------------------
  // VIQ
  // ---------------------------------------------------------------------------
  sxrv_viq #(
      .DEPTH (sxrv_pkg::VIQ_DEPTH),
      .PORTS (DISP_PORTS)
  ) i_viq (
      .clk_i          (clk_i),
      .rst_ni         (rst_ni),
      .flush_i        (flush_all),
      .push_valid_i   (accept_fire),
      .push_ready_o   (push_ready),
      .push_entry_i   (entry_in),
      .disp_valid_o   (disp_valid_o),
      .disp_ready_i   (disp_ready_i),
      .disp_req_o     (disp_req_o),
      .disp_fire_o    (disp_fire_o),
      .done_valid_i   (done_valid_i),
      .done_i         (done_i),
      .dma_done_i     (dma_done_i),
      .dma_fault_i    (dma_fault_i),
      .dma_kind_i     (dma_kind_i),
      .mxstream_status_i(mxstream_status_i),
      .dma_ack_o      (dma_ack_o),
      .mxwait_ack_o   (mxwait_ack_o),
      .retire_valid_o (retire_valid),
      .retire_ack_i   (retire_ack),
      .retire_entry_o (retire_entry),
      .retire_data_o  (retire_data),
      .retire_fault_o (retire_fault),
      .retire_flags_o (retire_flags),
      .retire_vxsat_o (retire_vxsat),
      .retire_tval_o  (retire_tval),
      .retire_vstart_o(retire_vstart),
      .retire_cause_o (retire_cause),
      .commit_valid_o (commit_valid),
      .commit_idx_o   (commit_idx),
      .commit_xid_o   (commit_xid),
      .empty_o        (viq_empty),
      .full_o         (viq_full),
      .count_o        (viq_count),
      .barrier_o      (barrier_int),
      .dual_dispatch_o(perf_dual_pulse)
  );

  // ---------------------------------------------------------------------------
  // Retire / result / fault
  // ---------------------------------------------------------------------------
  // A kill has priority over retirement. On any cycle where the queue is being flushed (external
  // flush, kill_valid or the fault-recovery cycle), the head entry is dropped rather than retired:
  // no scalar result is presented, no fault/commit/publication pulse is generated and no CSR or
  // flag update occurs. Every downstream effect is derived from `retire_fire`, so this one gate is
  // the rule they all share.
  assign retire_ack     = retire_valid && !flush_all &&
                          (!retire_entry.wb || result_ready_i);
  assign retire_fire    = retire_valid && retire_ack;

  assign result_valid_o = retire_valid && retire_entry.wb && !flush_all;
  assign result_id_o    = retire_entry.id;
  assign result_data_o  = retire_data;
  assign result_rd_o    = retire_entry.rd;
  // A faulting operation never writes a scalar register, even when its encoding has an rd
  // (dma.wait with rd != x0). It still returns a result transaction so the core can release
  // the scoreboard entry, with we = 0, and the precise fault leaves on the fault channel.
  assign result_we_o    = retire_entry.wb && !retire_fault;

  // The fault pulse belongs to the retirement edge, for writing and non-writing operations
  // alike. Gating it on !wb lost the trap for a faulting dma.wait with a destination register.
  assign fault_valid_o  = retire_fire && retire_fault;
  assign fault_id_o     = retire_entry.id;
  // An immediate fault has no unit to report a tval, so the instruction word is the tval - the same
  // value a unit fault carries, which is what makes the two indistinguishable to software.
  assign fault_tval_o   = retire_entry.fault_imm ? {32'h0, retire_entry.instr} : retire_tval;
  // An immediate fault (the decoder's, or a unit's own admission) is an illegal instruction unless
  // the unit said otherwise; a fault raised by the unit's completion carries its own cause.
  assign fault_cause_o  = retire_entry.fault_imm
                          ? 4'd2
                          : (retire_cause != 4'd0 ? retire_cause : 4'd13);
  // vstart is the unit's, not the sequencer's: only the unit knows which element it stopped at, and
  // an immediate fault stopped before element zero.
  assign fault_vstart_o = retire_entry.fault_imm ? 16'd0 : retire_vstart;

  assign fflags_o       = fflags_q;
  assign vxsat_o        = vxsat_q;

`ifdef SXRV_TRACE
  // A rename trace rather than an instruction trace: the fields that decide a physical register's
  // lifetime are pr_dst (taken at accept, given back only if the operation faults), pr_old (the
  // mapping the operation displaced, given back at retire) and writes_vreg (whether either
  // applies). free= is the free list as it stands *before* this retire returns anything, so a
  // leak shows up as the count failing to return to where it started.
  always_ff @(posedge clk_i)
    if (retire_fire)
      $display("TRACE %0t seq retire op=%0d flags=%b acc=%b fault=%0b wr=%0b dst=%0d old=%0d free=%0d",
               $time, retire_entry.op, retire_flags, fflags_q, retire_fault,
               retire_entry.writes_vreg, retire_entry.pr_dst, retire_entry.pr_old, free_pr_o);
`endif
  assign empty_o        = viq_empty;
  assign full_o         = viq_full;
  assign count_o        = viq_count;
  assign barrier_o      = barrier_int;
  assign busy_o         = !viq_empty;

  // Sticky accumulator: a retiring instruction ORs its flags in, software clears them.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)                 fflags_q <= '0;
    else if (fflags_clear_i)     fflags_q <= '0;
    else if (retire_fire && !retire_fault) fflags_q <= fflags_q | retire_flags;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)                 vxsat_q <= 1'b0;
    else if (vxsat_clear_i)      vxsat_q <= 1'b0;
    else if (retire_fire && !retire_fault) vxsat_q <= vxsat_q | retire_vxsat;
  end

  // ---------------------------------------------------------------------------
  // Sequence counter and performance counters
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      seq_cnt            <= '0;
      perf_accept_o      <= '0;
      perf_dispatch_o    <= '0;
      perf_dual_o        <= '0;
      perf_fence_stall_o <= '0;
    end else if (flush_all) begin
      seq_cnt <= '0;
    end else begin
      if (accept_fire) seq_cnt <= 6'(seq_cnt + 1'b1);
      if (accept_fire) perf_accept_o <= perf_accept_o + 32'd1;
      // One addend for both ports. Two separate nonblocking assignments onto the same
      // register in one always_ff look like they increment twice; they do not - the second
      // wins - so a cycle with two dispatches used to move the counter by one and made
      // every dispatch-per-cycle figure in the reports slightly wrong.
      perf_dispatch_o <= perf_dispatch_o + 32'(disp_fire_o[0]) + 32'(disp_fire_o[1]);
      if (perf_dual_pulse) perf_dual_o <= perf_dual_o + 32'd1;
      if (barrier_int && !viq_empty && !disp_fire_o[0] && !disp_fire_o[1])
        perf_fence_stall_o <= perf_fence_stall_o + 32'd1;
    end
  end

  // ---------------------------------------------------------------------------
  // Interface signals not consumed in v0 (kept explicit so a lint run tracks them)
  // ---------------------------------------------------------------------------
  logic unused_ok;
  assign unused_ok = &{1'b0, issue_rs_valid_i, kill_id_i[0],
                       csr_vtype_arch, csr_vl_arch, csr_vstart, csr_vlenb};

endmodule

`endif
