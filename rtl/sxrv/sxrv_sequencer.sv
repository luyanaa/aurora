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
    parameter int unsigned VL_ELEMS    = sxrv_pkg::VL_ELEMS,
    // When strict internal CSR ownership is selected the sequencer owns vxrm/vstart/
    // vxsat/vcsr and executes vector CSR instructions itself, serialised with the VIQ.
    // The standalone core keeps the external scalar-CSR sideband (default 0); the CVA6
    // shim selects 1 so software can program the vector CSRs through CSR instructions.
    parameter bit CSR_INTERNAL = 1'b0,
    // Architectural publication order. When 1, the sequencer retires an entry (RAT
    // commit, physical free, result/fault/done, accumulator publication) and releases a
    // store/DMA commit grant only while the external commit head is this entry's CVXIF
    // transaction: every older scalar instruction has committed without faulting. The
    // standalone core has no scalar pipeline and keeps this off (the external order is
    // empty); the CVA6 shim turns it on (overlay/patches/0011-*).
    parameter bit COMMIT_HEAD_GATE = 1'b0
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
    // External commit head (CVA6 commit stage, see COMMIT_HEAD_GATE): the oldest
    // uncommitted instruction when it is a CVXIF entry, and its transaction id.
    input  logic                        commit_head_cvxif_i,
    input  logic [sxrv_pkg::ID_W-1:0]   commit_head_id_i,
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
    // Successful retirement, paired with the fault channel. The CVA6 commit gate holds a
    // coprocessor instruction until this or fault_valid names its transaction id, so the
    // scalar commit point and the sequencer's architectural retirement coincide.
    output logic                        retire_done_valid_o,
    output logic [sxrv_pkg::ID_W-1:0]   retire_done_id_o,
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
    // Current architectural vxrm (2-bit fixed-point rounding mode). In the integrated
    // CVA6 machine this is the software-programmable CSR value exported to the backend.
    output logic [1:0]                  vxrm_o,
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
    output logic [31:0]                 perf_fence_stall_o,
    output logic [31:0]                 perf_viq_raw_stall_o
);

  // ---------------------------------------------------------------------------
  // Declarations first: no implicit nets, and the RAT/VIQ instances reference these.
  // ---------------------------------------------------------------------------
  sxrv_pkg::decoded_t   dec;
  logic                 flush_all;
  logic                 commit_valid;
  logic [sxrv_pkg::IDX_W-1:0] commit_idx;
  logic [sxrv_pkg::XID_W-1:0] commit_xid;

  logic [sxrv_pkg::AR_BITS-1:0] lookup_base [3];
  sxrv_pkg::pr_group_t          lookup_g [3];
  logic [sxrv_pkg::PR_BITS-1:0] lookup_mask_pr;
  sxrv_pkg::pr_group_t          alloc_g;
  logic                         alloc_ok;
  logic                         alloc_req;
  logic                         widening_now, group_illegal;
  logic                         dst_pair_now, src2_pair_now;
  sxrv_pkg::instr_groups_t      instr_groups;
  logic [3:0]                   dst_n_now, src1_n_now, src2_n_now;
  logic [63:0]                  vtype_src_safe;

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
  logic                 retire_fault_viq;
  logic                 csr_illegal;
  logic                 vcsr_pending;
  logic [15:0]          vstart_arch_q;
  logic [15:0]          vstart_spec_q;
  logic [1:0]           vxrm_q;
  logic [11:0]          csr_addr;
  logic [2:0]           csr_f3;
  logic                 csr_is_imm;
  logic [63:0]          csr_operand;
  logic                 csr_write_req;
  logic                 csr_readonly_addr;
  logic [63:0]          csr_old, csr_new_raw, csr_new, csr_mask;
  logic                 csr_vstart_we, csr_vxsat_we, csr_vxrm_we;
  logic                 retire_sat_ev;
  logic                 vxsat_after_ev;
  // Sticky FP exception accumulator. RVV puts these in the scalar `fflags` CSR, which the
  // integrated machine owns; the vector unit therefore exports the accumulation and lets the
  // integration decide where it lands, instead of keeping a second copy that can disagree.
  logic [4:0]           fflags_q;
  logic [63:0]          retire_tval;
  logic [3:0]           retire_cause;
  logic [15:0]          retire_vstart;
  logic                 retire_ack;
  logic                 retire_fire;
  // Publication gate: 1 when the sequencer's head entry may become architectural
  // (retire) or release an irreversible side effect (store/DMA commit grant).
  logic                 publish_ok;

  logic                 perf_dual_pulse;
  logic [5:0]           seq_cnt;

  sxrv_pkg::viq_entry_t entry_in;

  assign dec       = sxrv_pkg::sxrv_decode(issue_instr_i);
  assign widening_now  = sxrv_pkg::sxrv_is_widening(issue_instr_i);
  // General LMUL/EMUL group legality is evaluated once, against the vtype the instruction
  // will run under, before any allocation or map update.  A reserved group alignment,
  // range or overlap is a precise fault at retirement.
  assign group_illegal = !sxrv_pkg::sxrv_instr_group_ok(issue_instr_i, vtype_src_safe);
  always_comb begin
    instr_groups = sxrv_pkg::sxrv_instr_groups(issue_instr_i, vtype_src_safe);
    dst_n_now  = (instr_groups.dst_n  == 4'd0) ? 4'd1 : instr_groups.dst_n;
    src1_n_now = instr_groups.src1_n;
    src2_n_now = instr_groups.src2_n;
    if (dst_n_now > 4'd8) dst_n_now = 4'd8;
    if (src1_n_now > 4'd8) src1_n_now = 4'd8;
    if (src2_n_now > 4'd8) src2_n_now = 4'd8;
  end
  assign dst_pair_now  = (dst_n_now > 4'd1);
  assign src2_pair_now = (src2_n_now > 4'd1);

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
  // Only the oldest VIQ entry may publish, and only once the scalar commit head is that
  // entry's CVXIF transaction. In the CVA6 machine the commit stage is in order, so the
  // match means every older scalar instruction has committed without faulting; an older
  // scalar trap flushes this queue on the same edge and no effect escapes. The grant is
  // gated by the same condition because a store's W beats (and the HOLSU's AW/W) are
  // released by it: bytes must not reach memory for a younger store either.
  assign publish_ok = !COMMIT_HEAD_GATE ||
                      (commit_head_cvxif_i && (commit_head_id_i == retire_entry.id));
  assign st_commit_valid_o = commit_valid && !flush_all && !fault_recover && publish_ok;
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
  assign vtype_src_safe = vtype_src;
  // vstart is owned by the scalar CSR file (it is written by traps and CSR instructions);
  // the sideband is the architectural value seen by the instruction being accepted.  In
  // internal-CSR mode the sequencer's own speculative copy is the architectural value, so a
  // vector instruction resets it for younger work and a fault commits the reported restart
  // element back into the CSR.
  assign vstart_src    = CSR_INTERNAL ? {48'd0, vstart_spec_q} : {48'd0, vstart_i};
  assign vstart_active = (vstart_src != 64'd0) && (vstart_src < vl_src);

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
  // Rename: three architectural group bases (vs1, vs2, old vd) plus the single mask v0.
  // Each group base expands to up to eight physical lookups inside sxrv_rat; the group
  // sizes from sxrv_instr_groups bound how many entries the entry and VIQ use.
  // ---------------------------------------------------------------------------
  assign lookup_base[0] = dec.vs1;
  assign lookup_base[1] = dec.vs2;
  assign lookup_base[2] = dec.vd;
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
    // A reserved register-group encoding (alignment, range or overlap) faults precisely
    // before renaming gets a chance to touch an out-of-range or misaligned group.
    if (group_illegal) eff_writes_vreg = 1'b0;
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

  // The mask cache invalidates when a physical register is released or reallocated.  For a
  // pair, the low register is the one that can carry architectural v0 (widening vd is
  // aligned even, so v0 is always the low slot); the high slot is reported only through the
  // RAT free bitmap and the group-aware entry bookkeeping.
  assign pr_free_valid_o  = retire_fire && retire_entry.writes_vreg;
  assign pr_free_id_o     = retire_fault ? retire_entry.pr_dst_g.r[0] : retire_entry.pr_old_g.r[0];
  assign pr_alloc_valid_o = accept_fire && eff_writes_vreg;
  assign pr_alloc_id_o    = alloc_g.r[0];

  sxrv_rat #(
      .ARCH (sxrv_pkg::ARCH_VREGS),
      .PHYS (PHYS)
  ) i_rat (
      .clk_i         (clk_i),
      .rst_ni        (rst_ni),
      .flush_i       (flush_all),
      .alloc_valid_i (alloc_req),
      .alloc_nregs_i (dst_n_now),
      .alloc_g_o     (alloc_g),
      .alloc_ok_o    (alloc_ok),
      .remap_valid_i (accept_fire && eff_writes_vreg),
      .remap_nregs_i (dst_n_now),
      .remap_arch_i  (dec.vd),
      .remap_g_i     (alloc_g),
      // A faulted instruction retires without committing anything: its mapping never
      // reaches the architectural map, the register(s) it allocated go straight back to the
      // free list, and the map it overwrote is restored. Committing a faulted op would make
      // the architectural name point at a register no unit will ever write - every later
      // read of that name then returns whatever the register happened to contain.
      .commit_valid_i(retire_fire && retire_entry.writes_vreg && !retire_fault),
      .commit_nregs_i(retire_entry.pr_dst_g.n),
      .commit_arch_i (retire_entry.vd_arch),
      .commit_g_i    (retire_entry.pr_dst_g),
      .free_valid_i  (retire_fire && retire_entry.writes_vreg),
      .free_nregs_i  (retire_fault ? retire_entry.pr_dst_g.n : retire_entry.pr_old_g.n),
      .free_g_i      (retire_fault ? retire_entry.pr_dst_g : retire_entry.pr_old_g),
      .rollback_valid_i(retire_fire && retire_entry.writes_vreg && retire_fault),
      .rollback_nregs_i(retire_entry.pr_dst_g.n),
      .rollback_arch_i (retire_entry.vd_arch),
      .rollback_g_i    (retire_entry.pr_old_g),
      .lookup_base_i (lookup_base),
      .lookup_g_o    (lookup_g),
      .lookup_mask_pr_o(lookup_mask_pr),
      .arch_bm_o     (arch_bm_o),
      .free_count_o  (free_pr_o)
  );

  // ---------------------------------------------------------------------------
  // Issue handshake
  // ---------------------------------------------------------------------------
  // fault_recover as well as flush_all: the cycle the fault retires is the last cycle in
  // which accepting an instruction would be pointless, and the cycle after it is the flush.
  assign issue_ready_o  = !flush_all && !fault_recover && push_ready && !hold_i &&
                          !vcsr_pending && (!eff_writes_vreg || alloc_ok);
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
    entry_in.pr_dst_g     = alloc_g;
    entry_in.pr_dst_g.n   = dst_n_now;
    entry_in.pr_old_g     = lookup_g[2];
    entry_in.pr_old_g.n   = dst_n_now;
    entry_in.pr_src1_g    = lookup_g[0];
    entry_in.pr_src1_g.n  = src1_n_now;
    entry_in.pr_src1      = lookup_g[0].r[0];
    entry_in.pr_src2_g    = lookup_g[1];
    entry_in.pr_src2_g.n  = src2_n_now;
    entry_in.dst_pair     = dst_pair_now;
    entry_in.src2_pair    = src2_pair_now;
    // The mask is always architectural v0, mapped by the RAT at index zero.
    entry_in.pr_mask      = lookup_mask_pr;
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
    entry_in.fault_imm    = group_illegal ||
                            (sxrv_pkg::sxrv_vtype_vill(vtype_src) && dec.valid &&
                             !entry_in.is_fence && !entry_in.is_vsetvl &&
                             (dec.op != sxrv_pkg::OP_VCSR) &&
                             !entry_in.is_dmawait && !entry_in.is_mxwait);
    entry_in.dma_tag      = entry_in.is_mxwait ? issue_instr_i[30:28] : dec.dma_tag;
    entry_in.rs1          = issue_rs1_i;
    entry_in.rs2          = issue_rs2_i;
    entry_in.vl           = vl_src;
    entry_in.vtype        = vtype_src;
    entry_in.vstart       = vstart_src[15:0];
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
      .PORTS (DISP_PORTS),
      .PHYS  (PHYS)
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
      .retire_fault_o (retire_fault_viq),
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
      .dual_dispatch_o(perf_dual_pulse),
      .vcsr_pending_o (vcsr_pending),
      .perf_raw_stall_o(perf_viq_raw_stall_o)
  );

  // ---------------------------------------------------------------------------
  // Retire / result / fault
  // ---------------------------------------------------------------------------
  // A kill has priority over retirement. On any cycle where the queue is being flushed (external
  // flush, kill_valid or the fault-recovery cycle), the head entry is dropped rather than retired:
  // no scalar result is presented, no fault/commit/publication pulse is generated and no CSR or
  // flag update occurs. Every downstream effect is derived from `retire_fire`, so this one gate is
  // the rule they all share.
  assign retire_ack     = retire_valid && !flush_all && publish_ok &&
                          (!retire_entry.wb || result_ready_i);
  assign retire_fire    = retire_valid && retire_ack;

  // A vector CSR instruction's read value is the architectural state before any write it
  // performs; a write to a read-only configuration CSR is an illegal instruction.  This
  // decode is purely combinational on the retiring entry - all older instructions have
  // already retired, so the architectural state here is what software must observe.
  always_comb begin
    csr_addr = retire_entry.instr[31:20];
    csr_f3   = retire_entry.instr[14:12];
    csr_is_imm = csr_f3[2];
    csr_operand = csr_is_imm ? {59'd0, retire_entry.instr[19:15]} : retire_entry.rs1;
    case (csr_f3)
      3'b001, 3'b101: csr_write_req = 1'b1;                 // CSRRW / CSRRWI
      3'b010, 3'b110: csr_write_req = (retire_entry.instr[19:15] != 5'd0);
      3'b011, 3'b111: csr_write_req = (retire_entry.instr[19:15] != 5'd0);
      default:        csr_write_req = 1'b0;
    endcase
    csr_readonly_addr = (csr_addr == sxrv_pkg::CSR_VL) ||
                        (csr_addr == sxrv_pkg::CSR_VTYPE) ||
                        (csr_addr == sxrv_pkg::CSR_VLENB);
    csr_illegal = (retire_entry.op == sxrv_pkg::OP_VCSR) &&
                  csr_write_req && csr_readonly_addr;
    csr_old  = 64'd0;
    csr_mask = 64'd0;
    case (csr_addr)
      sxrv_pkg::CSR_VSTART: begin
        csr_old  = {48'd0, vstart_arch_q};
        csr_mask = 64'h0000_0000_0000_FFFF;
      end
      sxrv_pkg::CSR_VXSAT: begin
        csr_old  = {63'd0, vxsat_q};
        csr_mask = 64'h1;
      end
      sxrv_pkg::CSR_VXRM: begin
        csr_old  = {62'd0, vxrm_q};
        csr_mask = 64'h3;
      end
      sxrv_pkg::CSR_VCSR: begin
        csr_old  = {61'd0, vxrm_q, vxsat_q};
        csr_mask = 64'h7;
      end
      sxrv_pkg::CSR_VL:    csr_old = csr_vl_arch;
      sxrv_pkg::CSR_VTYPE: csr_old = csr_vtype_arch;
      sxrv_pkg::CSR_VLENB: csr_old = csr_vlenb;
      default:             csr_old = 64'd0;
    endcase
    case (csr_f3)
      3'b001, 3'b101: csr_new_raw = csr_operand;
      3'b010, 3'b110: csr_new_raw = csr_old | csr_operand;
      3'b011, 3'b111: csr_new_raw = csr_old & ~csr_operand;
      default:        csr_new_raw = csr_old;
    endcase
    csr_new = csr_new_raw & csr_mask;
  end

  assign csr_vstart_we = retire_fire && !retire_fault &&
                         (retire_entry.op == sxrv_pkg::OP_VCSR) && csr_write_req &&
                         (csr_addr == sxrv_pkg::CSR_VSTART);
  assign csr_vxsat_we  = retire_fire && !retire_fault &&
                         (retire_entry.op == sxrv_pkg::OP_VCSR) && csr_write_req &&
                         ((csr_addr == sxrv_pkg::CSR_VXSAT) ||
                          (csr_addr == sxrv_pkg::CSR_VCSR));
  assign csr_vxrm_we   = retire_fire && !retire_fault &&
                         (retire_entry.op == sxrv_pkg::OP_VCSR) && csr_write_req &&
                         ((csr_addr == sxrv_pkg::CSR_VXRM) ||
                          (csr_addr == sxrv_pkg::CSR_VCSR));

  // A faulting operation never writes a scalar register, even when its encoding has an rd
  // (dma.wait with rd != x0). It still returns a result transaction so the core can release
  // the scoreboard entry, with we = 0, and the precise fault leaves on the fault channel.
  assign retire_fault   = retire_fault_viq | csr_illegal;
  // A writing vector instruction's result is part of its architectural publication: hold
  // it until publish_ok too, so a younger vsetvl/vcsr result cannot mark the scalar
  // scoreboard ready or be consumed before the older scalar instruction has committed.
  assign result_valid_o = retire_valid && retire_entry.wb && !flush_all && publish_ok;
  assign result_id_o    = retire_entry.id;
  assign result_data_o  = retire_entry.is_vsetvl ? retire_entry.vl :
                          ((retire_entry.op == sxrv_pkg::OP_VCSR) ? csr_old : retire_data);
  assign result_rd_o    = retire_entry.rd;
  assign result_we_o    = retire_entry.wb && !retire_fault;

  // The fault pulse belongs to the retirement edge, for writing and non-writing operations
  // alike. Gating it on !wb lost the trap for a faulting dma.wait with a destination register.
  assign fault_valid_o  = retire_fire && retire_fault;
  assign fault_id_o     = retire_entry.id;
  assign retire_done_valid_o = retire_fire && !retire_fault;
  assign retire_done_id_o    = retire_entry.id;
  // An immediate fault has no unit to report a tval, so the instruction word is the tval - the same
  // value a unit fault carries, which is what makes the two indistinguishable to software.
  assign fault_tval_o   = (retire_entry.fault_imm || csr_illegal)
                          ? {32'h0, retire_entry.instr} : retire_tval;
  // An immediate fault (the decoder's, or a unit's own admission) is an illegal instruction unless
  // the unit said otherwise; a fault raised by the unit's completion carries its own cause.
  assign fault_cause_o  = (retire_entry.fault_imm || csr_illegal)
                          ? 4'd2
                          : (retire_cause != 4'd0 ? retire_cause : 4'd13);
  // vstart is the unit's, not the sequencer's: only the unit knows which element it stopped at, and
  // an immediate fault stopped before element zero.
  assign fault_vstart_o = (retire_entry.fault_imm || csr_illegal) ? 16'd0 : retire_vstart;

  assign fflags_o       = fflags_q;
  assign vxsat_o        = vxsat_q;
  assign vxrm_o         = vxrm_q;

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
               retire_entry.writes_vreg, retire_entry.pr_dst_g.r[0], retire_entry.pr_old_g.r[0], free_pr_o);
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

  // Sticky vxsat.  A CSR write is ordered by the queue (the CSR entry retires at the head,
  // after every older vector instruction); a simultaneous legacy clear pulse and retiring
  // saturation event must not lose the new event, so the clear applies to the old state and
  // the retirement event ORs in on top.
  assign retire_sat_ev   = retire_fire && !retire_fault && retire_vxsat;
  assign vxsat_after_ev  = (vxsat_q & ~vxsat_clear_i) | retire_sat_ev;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)                 vxsat_q <= 1'b0;
    else if (csr_vxsat_we)       vxsat_q <= csr_new[0];
    else                         vxsat_q <= vxsat_after_ev;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)           vxrm_q <= 2'b00;
    else if (csr_vxrm_we)  vxrm_q <= (csr_addr == sxrv_pkg::CSR_VCSR)
                                     ? csr_new[2:1] : csr_new[1:0];
  end

  // Speculative and architectural vstart.  The speculative copy is what the next accepted
  // vector instruction captures; a normally completing vector instruction resets it to zero
  // for younger work, while a fault commits the reported restart index so the handler and
  // the re-executed instruction see it.  A flush (external kill or fault recovery) drops
  // the speculative copy back to the committed one.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      vstart_arch_q <= 16'd0;
      vstart_spec_q <= 16'd0;
    end else begin
      // Architectural copy
      if (csr_vstart_we)
        vstart_arch_q <= csr_new[15:0];
      else if (retire_fire && retire_fault)
        vstart_arch_q <= fault_vstart_o;
      else if (retire_fire && sxrv_pkg::sxrv_resets_vstart(retire_entry.op))
        vstart_arch_q <= 16'd0;

      // Speculative copy
      if (flush_all)
        vstart_spec_q <= vstart_arch_q;
      else if (csr_vstart_we)
        vstart_spec_q <= csr_new[15:0];
      else if (retire_fire && retire_fault)
        vstart_spec_q <= fault_vstart_o;
      else if (accept_fire && sxrv_pkg::sxrv_resets_vstart(dec.op))
        vstart_spec_q <= 16'd0;
      else if (retire_fire && sxrv_pkg::sxrv_resets_vstart(retire_entry.op))
        vstart_spec_q <= 16'd0;
    end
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
