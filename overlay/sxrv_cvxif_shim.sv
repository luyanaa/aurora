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

    // ------------------------------------------------------------------ dispatch
    output logic [DISP_PORTS-1:0]     disp_valid_o,
    input  logic [DISP_PORTS-1:0]     disp_ready_i,
    output sxrv_pkg::disp_req_t       disp_req_o [DISP_PORTS],
    output logic [DISP_PORTS-1:0]     disp_fire_o,
    input  logic [sxrv_pkg::NUM_FU-1:0] done_valid_i,
    input  sxrv_pkg::done_t           done_i [sxrv_pkg::NUM_FU],
    input  logic [sxrv_pkg::DMA_TAGS-1:0] dma_done_i,

    // ------------------------------------------------------------------ status
    output logic                      busy_o,
    output logic                      empty_o,
    output logic [4:0]                count_o,
    output logic [7:0]                free_pr_o,
    output logic [31:0]               perf_accept_o,
    output logic [31:0]               perf_dispatch_o,
    output logic [31:0]               perf_dual_o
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
  logic                      issue_rs_valid;

  logic                      result_valid, result_ready;
  logic [sxrv_pkg::ID_W-1:0] result_id;
  logic [63:0]               result_data;
  logic [4:0]                result_rd;
  logic                      result_we;

  logic                      fault_valid;
  logic [sxrv_pkg::ID_W-1:0] fault_id;
  logic [63:0]               fault_tval;

  assign issue_valid    = cvxif_req_i.issue_valid;
  assign issue_instr    = cvxif_req_i.issue_req.instr;
  assign issue_id       = cvxif_req_i.issue_req.id;
  assign issue_rs_valid = cvxif_req_i.register.rs_valid[0];
  assign issue_rs1      = cvxif_req_i.register.rs[0];
  assign issue_rs2      = cvxif_req_i.register.rs[1];
  assign result_ready   = cvxif_req_i.result_ready;

  // ---------------------------------------------------------------------------
  // Sequencer
  // ---------------------------------------------------------------------------
  sxrv_sequencer #(
      .DISP_PORTS (DISP_PORTS)
  ) i_seq (
      .clk_i             (clk_i),
      .rst_ni            (rst_ni),
      .issue_valid_i     (issue_valid),
      .issue_ready_o     (issue_ready),
      .issue_instr_i     (issue_instr),
      .issue_id_i        (issue_id),
      .issue_accept_o    (issue_accept),
      .issue_rs1_i       (issue_rs1),
      .issue_rs2_i       (issue_rs2),
      .issue_rs_valid_i  (issue_rs_valid),
      .vl_i              (vl_i),
      .vtype_i           (vtype_i),
      .vl_valid_i        (vl_valid_i),
      .kill_valid_i      (cvxif_req_i.commit.commit_kill),
      .kill_id_i         (cvxif_req_i.commit.id),
      .flush_i           (flush_i),
      .result_valid_o    (result_valid),
      .result_ready_i    (result_ready),
      .result_id_o       (result_id),
      .result_data_o     (result_data),
      .result_rd_o       (result_rd),
      .result_we_o       (result_we),
      .fault_valid_o     (fault_valid),
      .fault_id_o        (fault_id),
      .fault_tval_o      (fault_tval),
      .disp_valid_o      (disp_valid_o),
      .disp_ready_i      (disp_ready_i),
      .disp_req_o        (disp_req_o),
      .disp_fire_o       (disp_fire_o),
      .done_valid_i      (done_valid_i),
      .done_i            (done_i),
      .dma_done_i        (dma_done_i),
      .busy_o            (busy_o),
      .empty_o           (empty_o),
      .full_o            (),
      .count_o           (count_o),
      .free_pr_o         (free_pr_o),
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
  assign cvxif_resp_o.result_valid            = result_valid;
  assign cvxif_resp_o.result.hartid           = cvxif_req_i.issue_req.hartid;
  assign cvxif_resp_o.result.id               = result_id;
  assign cvxif_resp_o.result.data             = result_data;
  assign cvxif_resp_o.result.rd               = result_rd;
  assign cvxif_resp_o.result.we               = {result_we};

  // ---------------------------------------------------------------------------
  // Fault reporting
  //
  // A precise vector fault cannot ride the CV-X-IF result channel (it has no trap
  // encoding), so it is exported to the commit-stage gate, which raises the exception
  // with the trapped id and kills the transaction. See boundary B3.
  // ---------------------------------------------------------------------------
  logic                      sxrv_fault_valid;
  logic [sxrv_pkg::ID_W-1:0] sxrv_fault_id;
  logic [63:0]               sxrv_fault_tval;
  assign sxrv_fault_valid = fault_valid;
  assign sxrv_fault_id    = fault_id;
  assign sxrv_fault_tval  = fault_tval;

endmodule

`endif
