// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// CV-X-IF shim: the only file that knows both CVA6's packed struct types and the
// sequencer's flat port list. It is compiled inside the CVA6 context (Bender/FuseSoC),
// never standalone, which is why it lives in overlay/ rather than rtl/sxrv/.
//
// Boundary 1 in one sentence: CVA6 sees a single-issue coprocessor; the sequencer sees
// one instruction per cycle, a 16-entry queue and two dispatch ports.
//
// Protocol assumptions (see reports/09):
//   * X_ISSUE_REGISTER_SPLIT = 0: the register transaction carries the same id as the
//     issue transaction and arrives in the same cycle, so rs1/rs2 are captured directly.
//   * X_DUALWRITE = 0: one result word per transaction.
//   * X_NUM_RS = 2.
//   * The shim never deasserts issue_ready for an instruction it cannot decode; it
//     accepts and rejects, which turns an unknown encoding into an illegal instruction
//     instead of a hang.

`ifndef SXRV_CVXIF_SHIM_SV
`define SXRV_CVXIF_SHIM_SV

module sxrv_cvxif_shim #(
    parameter int unsigned DISP_PORTS = sxrv_pkg::DISP_PORTS,
    // The CVA6 commit-head publication gate (patches/0011). On by default for the
    // integrated machine; the standalone shim bench can turn it off to drive the
    // sequencer without a scalar commit stage.
    parameter bit COMMIT_HEAD_GATE = 1'b1,
    // CVA6 typedefs, passed through from cva6.sv
    parameter type x_issue_req_t  = logic,
    parameter type x_issue_resp_t = logic,
    parameter type x_register_t   = logic,
    parameter type x_commit_t     = logic,
    parameter type x_result_t     = logic,
    parameter type cvxif_req_t    = logic,
    parameter type cvxif_resp_t   = logic
) (
    input  logic                      clk_i,
    input  logic                      rst_ni,

    // ------------------------------------------------------------------ CVA6 side
    input  cvxif_req_t                cvxif_req_i,
    output cvxif_resp_t               cvxif_resp_o,

    // Vector state from the SX-RV CSR block (vsetvli is decoded here, not in CVA6)
    input  logic [63:0]               vl_i,
    input  logic [63:0]               vtype_i,
    input  logic                      vl_valid_i,

    // Global flush from the controller (branch mispredict, trap, fencei)
    input  logic                      flush_i,

    // Scalar commit head from CVA6 (patches/0011): the oldest uncommitted
    // instruction when it is a CVXIF entry (no decode exception), and its
    // transaction id. The sequencer publishes an entry only when this names it.
    input  logic                      commit_head_cvxif_i,
    input  logic [sxrv_pkg::ID_W-1:0] commit_head_id_i,

    // ------------------------------------------------------------------ dispatch
    output logic [DISP_PORTS-1:0]     disp_valid_o,
    input  logic [DISP_PORTS-1:0]     disp_ready_i,
    output sxrv_pkg::disp_req_t       disp_req_o [DISP_PORTS],
    output logic [DISP_PORTS-1:0]     disp_fire_o,
    input  logic [sxrv_pkg::NUM_FU-1:0] done_valid_i,
    input  sxrv_pkg::done_t           done_i [sxrv_pkg::NUM_FU],
    input  logic [sxrv_pkg::DMA_TAGS-1:0] dma_done_i,

    // ------------------------------------------------------------- store commit
    // The store-commit grant, passed straight out of the sequencer. A vector store is the only
    // architectural side effect the rename file cannot undo: once the bytes are in memory a
    // fault cannot restore them, so a store is not allowed to start until the instruction is
    // the retirement head with no older exception. The units latch this against their own
    // (slot, generation) and only then release the write channel. It is exported because the
    // units are the SoC's, not the shim's.
    output logic                      st_commit_valid_o,
    output logic [3:0]                st_commit_idx_o,
    output logic [sxrv_pkg::XID_W-1:0] st_commit_xid_o,
    // Post-retire publication for the accumulator tile map (reports/16 section 16.19.3): the
    // retired instruction's version becomes architectural. Separate from the pre-retire grant
    // above, and exported for the same reason - the tile map lives with the units outside
    // the shim.
    output logic                      ret_commit_valid_o,
    output logic [sxrv_pkg::IDX_W-1:0] ret_commit_idx_o,
    output logic [sxrv_pkg::XID_W-1:0] ret_commit_xid_o,

    // ------------------------------------------------------------------ precise fault
    // The sequencer's fault channel, exported. A precise vector fault has no encoding on
    // the CV-X-IF result channel, so it leaves through here: the commit-stage gate (B3,
    // Phase 2) takes these three, raises the exception with this id and kills the
    // transaction. They are also the only way to observe the sequencer's fault path from
    // outside the shim, which is what the P1 fault test needs.
    output logic                      fault_valid_o,
    output logic [sxrv_pkg::ID_W-1:0] fault_id_o,
    output logic [63:0]               fault_tval_o,
    // The cause the faulting unit reported (0/2/5/7/13/15). A precise vector fault has no encoding
    // on the CV-X-IF result channel, so the cause has to be a port like the valid and the tval it
    // belongs with - otherwise the SoC would know that something faulted and not why.
    output logic [3:0]                fault_cause_o,
    output logic [15:0]               fault_vstart_o,
    // Successful architectural retirement, paired with the fault channel. The commit-stage
    // gate holds a CVXIF instruction until this pulse names its transaction id.
    output logic                      retire_done_valid_o,
    output logic [sxrv_pkg::ID_W-1:0] retire_done_id_o,

    // ------------------------------------------------------------------ status
    output logic                      busy_o,
    output logic                      empty_o,
    output logic [4:0]                count_o,
    output logic [7:0]                free_pr_o,
    // Physical-register lifecycle for the mask cache, and the sequencer kill for the
    // external units. All are sequencer outputs carried across the shim unchanged.
    output logic                      pr_free_valid_o,
    output logic [sxrv_pkg::PR_BITS-1:0] pr_free_id_o,
    output logic                      pr_alloc_valid_o,
    output logic [sxrv_pkg::PR_BITS-1:0] pr_alloc_id_o,
    output logic                      kill_o,
    output logic [sxrv_pkg::VRF_PHYS_SIM-1:0] arch_bm_o,
    output logic [31:0]               perf_accept_o,
    output logic [31:0]               perf_dispatch_o,
    output logic [31:0]               perf_dual_o,
    // Software-programmable fixed-point rounding mode and sticky saturation flag
    // from the sequencer's vector CSR file (CSR_INTERNAL).
    output logic [1:0]                vxrm_o,
    output logic                      vxsat_o
);

  // ---------------------------------------------------------------------------
  // Unpack the request bundle
  // ---------------------------------------------------------------------------
  logic                      issue_valid;
  logic                      issue_ready;
  logic                      issue_accept;
  logic [31:0]               issue_instr;
  logic [sxrv_pkg::ID_W-1:0] issue_id;
  logic [63:0]               issue_rs1, issue_rs2;
  // One bit per source operand, straight from the register transaction. Not collapsed to a
  // single bit: the issue transaction is presented whether or not the source reads have
  // completed, so the operand values are only meaningful where these bits are set.
  logic [$bits(cvxif_req_i.register.rs_valid)-1:0] issue_rs_valid;

  logic                      result_valid, result_ready;
  logic [sxrv_pkg::ID_W-1:0] result_id;
  logic [63:0]               result_data;
  logic [4:0]                result_rd;
  logic                      result_we;

  assign issue_valid    = cvxif_req_i.issue_valid;
  assign issue_instr    = cvxif_req_i.issue_req.instr;
  assign issue_id       = cvxif_req_i.issue_req.id;
  assign issue_rs_valid = cvxif_req_i.register.rs_valid;
  assign issue_rs1      = cvxif_req_i.register.rs[0];
  assign issue_rs2      = cvxif_req_i.register.rs[1];
  assign result_ready   = cvxif_req_i.result_ready;

  // ---------------------------------------------------------------------------
  // Completion acknowledgement
  //
  // CV-X-IF has one result per accepted transaction, and CVA6's scoreboard marks an entry valid
  // only when that result arrives (scoreboard.sv sets sbe.valid on writeback). The sequencer
  // produces a result for the operations that write a scalar register - the vset* family and
  // dma.wait - and retires everything else inside the VIQ with no x-result at all. Without a
  // second source the head of the ROB stalls forever on the first vector add, which is exactly
  // what the SoC run showed: an accepted vle64 whose entry never became valid.
  //
  // So the shim acknowledges every accepted transaction that will not produce a result, one cycle
  // after the accept, with we = 0. That is the issue-as-commit decision placed at the protocol
  // layer, where it belongs: the scalar core is told the transaction is finished, the entry
  // becomes committable, and the ROB never waits on the vector unit. The operation itself is
  // still tracked by the VIQ, ordered by the barrier/fence path, and its faults leave through
  // fault_valid_o rather than through the result channel.
  //
  // Only one acknowledgement is outstanding at a time. issue_ready is gated on there being room,
  // so an accept cannot be dropped and an id cannot be reused before its result has been taken.
  // ---------------------------------------------------------------------------
  logic                      ack_valid_q;
  logic [sxrv_pkg::ID_W-1:0] ack_id_q;
  logic                      seq_res_pending;
  logic                      seq_issue_ready;
  logic                      issue_nonwriting;
  logic                      issue_sources_valid;
  logic                      issue_fire;

  assign seq_res_pending  = result_valid;                       // a result the core has not taken
  assign issue_nonwriting = !sxrv_pkg::sxrv_writes_scalar(issue_instr);
  // The hold goes into the sequencer, not around it: issue_accept_o is computed there from its own
  // ready, so gating ready at this level would let the queue take an instruction the core was told
  // to keep presenting. With one issue port and one result port this is the only serialisation
  // point there is.
  // The issue transaction is offered as soon as the instruction is in ID, and CVA6 guarantees only
  // that the register transaction carries the same id in the same cycle - not that the source
  // reads have finished. Accepting while a source is stalled captures the *previous*
  // instruction's operand, which is how the first SoC run dispatched a vle64 with rs1 =
  // 0x8000_00a0 instead of 0x8000_2000 and tripped the HBLSU's own alignment assertion. So the
  // handshake waits for every source: ready low means "hold the instruction", which is exactly
  // what the core does with a coprocessor that is not ready.
  // The gate must sit on the transaction offered to the sequencer as well as on the response.
  // issue_ready only tells the core to wait; the sequencer's accept_fire is
  // issue_valid_i && issue_ready_o && dec.valid, so leaving issue_valid_i ungated let it enqueue
  // the same instruction every cycle a source (for example the ld feeding vsetvli's rs1) was
  // forwarding, while the core, correctly seeing ready low, kept presenting it. Ten copies of a
  // single vsetvli then filled the VIQ. Feed the sequencer only a transaction whose sources the
  // core's register file has supplied, and derive the acknowledgement from that same event.
  assign issue_sources_valid = &issue_rs_valid;
  assign issue_ready         = seq_issue_ready && issue_sources_valid;
  assign issue_fire          = issue_valid && issue_accept && issue_ready;

  // There used to be an issue_held_q here that latched on issue_accept and cleared only when the
  // master dropped issue_valid, and it was ORed into the sequencer's hold. It deadlocked the SoC:
  // the bit gates issue_ready low and it is cleared by issue_valid going low, which is exactly the
  // thing a master waiting for ready never does. Two transactions were accepted and the third was
  // refused forever, with the queue empty and the core's commit stage pinned.
  //
  // The duplicate it was written to prevent is prevented by the response window below: CV-X-IF
  // gives the core one result per accepted transaction and the core cannot present the next
  // transaction before that result has been taken, so a valid that persists across the
  // acknowledgement is the same transaction, and holding ready for the cycle the acknowledgement is
  // outstanding is enough. What must not be added is a condition a stalled master can keep true by
  // waiting.

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ack_valid_q <= 1'b0;
      ack_id_q    <= '0;
    end else if (ack_valid_q) begin
      // The sequencer result wins the single result port; a pending ack waits until no
      // sequencer result is being offered. result_ready only retires the ack when it was
      // actually the transaction on the port (the sequencer already consumed its own
      // result when result_valid was high).
      if (!result_valid && result_ready) ack_valid_q <= 1'b0;
    end else if (issue_fire && issue_nonwriting) begin
      ack_valid_q <= 1'b1;
      ack_id_q    <= issue_id;
    end
  end

  // This first matrix-stream version is exercised by the standalone SX-RV core bench. The CVA6
  // shim has no path to the backend's stream group manager yet, so it presents all-zero status:
  // ordinary instructions behave exactly as before and a stream instruction that reaches this
  // shim resolves its vmmacc stream state as an invalid group rather than reading an X.
  sxrv_pkg::mxstream_status_t mxstream_status_zero [sxrv_pkg::DMA_TAGS];
  for (genvar z = 0; z < sxrv_pkg::DMA_TAGS; z++) begin : gen_mxzero
    assign mxstream_status_zero[z] = '0;
  end

  // ---------------------------------------------------------------------------
  // Sequencer
  // ---------------------------------------------------------------------------
  sxrv_sequencer #(
      .DISP_PORTS  (DISP_PORTS),
      // In the integrated CVA6 machine the sequencer owns vstart/vxrm/vxsat/vcsr: CSR
      // instructions targeting the vector CSR group are decoded into OP_VCSR entries and
      // serialised with the vector queue, so software programming them is ordered against
      // every unretired vector instruction.
      .CSR_INTERNAL(1'b1),
      // Hold retirement and the pre-retire store grant until CVA6's in-order
      // commit head names the entry (overlay/patches/0011).
      .COMMIT_HEAD_GATE(COMMIT_HEAD_GATE)
  ) i_seq (
      .clk_i             (clk_i),
      .rst_ni            (rst_ni),
      .issue_valid_i     (issue_valid && issue_sources_valid),
      .issue_ready_o     (seq_issue_ready),
      .issue_instr_i     (issue_instr),
      .issue_id_i        (issue_id),
      .issue_accept_o    (issue_accept),
      .issue_rs1_i       (issue_rs1),
      .issue_rs2_i       (issue_rs2),
      .issue_rs_valid_i  (&issue_rs_valid),
      .commit_head_cvxif_i(commit_head_cvxif_i),
      .commit_head_id_i  (commit_head_id_i),
      .hold_i            (ack_valid_q || seq_res_pending),
      .vl_i              (vl_i),
      .vtype_i           (vtype_i),
      .vstart_i          (16'd0),
      .vl_valid_i        (vl_valid_i),
      .kill_valid_i      (cvxif_req_i.commit.commit_kill),
      .kill_id_i         (cvxif_req_i.commit.id),
      .flush_i           (flush_i),
      .flush_o           (kill_o),
      .result_valid_o    (result_valid),
      .result_ready_i    (result_ready),
      .result_id_o       (result_id),
      .result_data_o     (result_data),
      .result_rd_o       (result_rd),
      .result_we_o       (result_we),
      .fault_valid_o     (fault_valid_o),
      .fault_id_o        (fault_id_o),
      .fault_tval_o      (fault_tval_o),
      .fault_cause_o     (fault_cause_o),
      .fault_vstart_o    (fault_vstart_o),
      .retire_done_valid_o(retire_done_valid_o),
      .retire_done_id_o  (retire_done_id_o),
      .disp_valid_o      (disp_valid_o),
      .disp_ready_i      (disp_ready_i),
      .disp_req_o        (disp_req_o),
      .disp_fire_o       (disp_fire_o),
      .done_valid_i      (done_valid_i),
      .done_i            (done_i),
      .dma_done_i        (dma_done_i),
      // The shim has no DMA unit of its own: the SoC's copy engine (when it has one) lives in the
      // backend, and the two signals that describe *how* a transfer failed have no source here. They
      // are tied rather than left floating, because an `x` on the wait's completion condition is a
      // trap that happens or not depending on the day.
      .dma_fault_i       ('0),
      .dma_kind_i        ('0),
      .mxstream_status_i (mxstream_status_zero),
      .dma_ack_o         (),
      .ret_stream_valid_o(),
      .ret_stream_abort_o(),
      .ret_stream_tag_o  (),
      .st_commit_valid_o (st_commit_valid_o),
      .st_commit_idx_o   (st_commit_idx_o),
      .st_commit_xid_o   (st_commit_xid_o),
      .ret_commit_valid_o(ret_commit_valid_o),
      .ret_commit_idx_o  (ret_commit_idx_o),
      .ret_commit_xid_o  (ret_commit_xid_o),
      .fflags_o          (),
      .fflags_clear_i    (1'b0),
      .vxsat_o           (vxsat_o),
      .vxsat_clear_i     (1'b0),
      .vxrm_o            (vxrm_o),
      .busy_o            (busy_o),
      .empty_o           (empty_o),
      .full_o            (),
      .count_o           (count_o),
      .free_pr_o         (free_pr_o),
      .pr_free_valid_o   (pr_free_valid_o),
      .pr_free_id_o      (pr_free_id_o),
      .pr_alloc_valid_o  (pr_alloc_valid_o),
      .pr_alloc_id_o     (pr_alloc_id_o),
      .arch_bm_o         (arch_bm_o),
      .barrier_o         (),
      .perf_accept_o     (perf_accept_o),
      .perf_dispatch_o   (perf_dispatch_o),
      .perf_dual_o       (perf_dual_o),
      .perf_fence_stall_o()
  );

  // ---------------------------------------------------------------------------
  // Pack the response bundle
  // ---------------------------------------------------------------------------
  assign cvxif_resp_o.compressed_ready        = 1'b1;
  assign cvxif_resp_o.compressed_resp.instr   = cvxif_req_i.compressed_req.instr;
  assign cvxif_resp_o.compressed_resp.accept  = 1'b0;   // no compressed offload
  assign cvxif_resp_o.issue_ready             = issue_ready;
  assign cvxif_resp_o.issue_resp.accept       = issue_accept;
  assign cvxif_resp_o.issue_resp.writeback    = 1'b1;   // accepted ops may write rd
  assign cvxif_resp_o.issue_resp.register_read = '1;   // rs1/rs2 always read
  assign cvxif_resp_o.register_ready          = issue_ready;
  // The sequencer result wins the single result port. issue_ready is gated on hold, but a
  // retire result is only published once the commit head names its entry, so a younger
  // non-writing accept (the ack latched one cycle after issue) can coincide with an older
  // writing instruction's result. Selecting the result preserves its id/rd/we; the ack stays
  // latched and is delivered on the next free cycle. Dropping the sequencer result instead
  // leaves a writing vset* entry with valid=0 in the core scoreboard forever while the
  // sequencer has already consumed its result_ready handshake.
  assign cvxif_resp_o.result_valid            = result_valid | ack_valid_q;
  assign cvxif_resp_o.result.hartid           = cvxif_req_i.issue_req.hartid;
  assign cvxif_resp_o.result.id               = result_valid ? result_id : ack_id_q;
  assign cvxif_resp_o.result.data             = result_valid ? result_data : 64'h0;
  assign cvxif_resp_o.result.rd               = result_valid ? result_rd : 5'h0;
  assign cvxif_resp_o.result.we               = result_valid ? result_we : 1'b0;

endmodule

`endif
