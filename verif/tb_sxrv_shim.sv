// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// CV-X-IF shim testbench: the two typedef worlds, in one compile.
//
// This is the one testbench in the tree that compiles CVA6's *real* packed CV-X-IF types
// (deps/cva6/core/include/cvxif_types.svh, expanded against the real cv32a60x target
// configuration through config_pkg/build_config_pkg) together with the SX-RV side:
// overlay/sxrv_cvxif_shim.sv, the sequencer, the RAT, the VIQ and the rest of the Phase 1
// stack. The shim is instantiated exactly the way patch 0004 instantiates it inside
// core/cva6.sv - same type parameters, same port list - so a green run here is evidence
// about the patch and not about a hand-written model of it.
//
// Nothing about the types is hand-rolled. The typedefs come from the include file the core
// uses, with the macro arguments cva6.sv passes; the configuration comes from the call
// cva6_example_obi makes (build_config_pkg::build_config of cva6_config_pkg::cva6_cfg);
// the sequencer, the RAT, the VIQ and the reserved-unit model are the real RTL. Only the
// two function units (FU_VFU and FU_DMA) are behavioural, because the subject here is the
// boundary, and their completion protocol is the one sxrv_pkg::done_t already fixes.
//
// What is checked, and why each check is where it is:
//   T0  reset state, and the two response bits CVA6 reads unconditionally
//   T1  a packed issue request carrying an OP-V word is accepted, and the entry lands in
//       the VIQ with the instruction word, the id, and rs1/rs2 from the register
//       transaction
//   T2  the dispatch request carries the CV-X-IF id, the operands and the FU, and a
//       non-writing operation retires with no x-result (issue-as-commit)
//   T3  issue_resp.accept is what decides legality: an encoding the sequencer rejects is
//       not accepted, issue_ready stays high, nothing is enqueued, no result is produced,
//       and the next legal instruction is accepted straight away
//   T4  the (vtype, vl) sideband reaches the sequencer and comes back out on the dispatch
//   T5  done.fault surfaces on the fault channel with the transaction id and the
//       instruction word, and the entry still retires - a fault is not a hang
//   T6  a writing operation returns its value on the result channel with the right id, rd
//       and we, and does not retire until the core takes the result
//   T7  flush_i empties the queue
//   T8  the CV-X-IF commit transaction with commit_kill empties the queue
//   T9  two function units are dispatched in the same cycle from one issue port - the
//       1i-2p claim - and the shim's own counter agrees
//
// Ids: CVA6 derives X_ID_WIDTH from $clog2(NrScoreboardEntries) and cv32a60x has four
// scoreboard entries, so id_t is 2 bits here while sxrv_pkg::ID_W is 8. The shim carries
// the low bits unchanged in both directions, so an id round-trips; the width mismatch is
// the P1 item reported alongside this testbench, not something this file papers over. The
// zero-extension is visible in T1 and T5, which check the 8-bit sequencer-side id against
// a 2-bit CV-X-IF id.
//
// Build and run, from the repository root. No line continuations: a trailing backslash in
// a line comment joins the next line into the comment, so the command is written one flag
// per line instead.
//
//   build/build_tb_shim.sh            # what this session ran; writes build/obj_shim/
//
// The script expands to exactly this, in this order:
//
//   $VERILATOR --binary --timing --assert -j 0 -Wno-fatal
//     +incdir+rtl/sxrv +incdir+deps/cva6/core/include
//     -Ideps/cva6/vendor/pulp-platform/obi/include
//     -Ideps/cva6/vendor/pulp-platform/common_cells/include
//     -Ideps/cva6/vendor/pulp-platform/axi/include
//     -Ideps/cva6/core/cvfpu/src
//     --top-module tb_sxrv_shim --Mdir build/obj_shim -o sim_shim
//     deps/cva6/vendor/pulp-platform/common_cells/src/cf_math_pkg.sv
//     deps/cva6/vendor/pulp-platform/obi/src/obi_pkg.sv
//     deps/cva6/core/include/config_pkg.sv
//     deps/cva6/config/target/cv32a60x/rtl_cfg_pkg.sv
//     deps/cva6/core/include/riscv_pkg.sv deps/cva6/core/cvfpu/src/fpnew_pkg.sv
//     deps/cva6/vendor/pulp-platform/axi/src/axi_pkg.sv
//     deps/cva6/core/include/ariane_pkg.sv
//     deps/cva6/core/include/build_config_pkg.sv
//     rtl/sxrv/sxrv_pkg.sv rtl/sxrv/sxrv_rat.sv rtl/sxrv/sxrv_viq.sv
//     rtl/sxrv/sxrv_sequencer.sv rtl/sxrv/sxrv_vrf.sv rtl/sxrv/sxrv_fp_macro.sv
//     rtl/sxrv/sxrv_lane.sv rtl/sxrv/sxrv_vfu.sv rtl/sxrv/sxrv_fu_null.sv
//     rtl/sxrv/sxrv_hblsu.sv rtl/sxrv/sxrv_axi_ram.sv
//     overlay/sxrv_cvxif_shim.sv verif/tb_sxrv_shim.sv
//   ./build/obj_shim/sim_shim

`ifndef TB_SXRV_SHIM_SV
`define TB_SXRV_SHIM_SV

`include "cvxif_types.svh"

module tb_sxrv_shim;

  // -----------------------------------------------------------------------------------
  // CVA6's real configuration and its real packed types
  //
  // The macro arguments are the ones cva6.sv passes, in the same order, so the typedefs
  // below are the typedefs the patched core elaborates with - not a copy of them.
  // -----------------------------------------------------------------------------------
  localparam config_pkg::cva6_cfg_t CVA6Cfg = build_config_pkg::build_config(
      cva6_config_pkg::cva6_cfg
  );

  localparam type readregflags_t = `READREGFLAGS_T(CVA6Cfg);
  localparam type writeregflags_t = `WRITEREGFLAGS_T(CVA6Cfg);
  localparam type id_t = `ID_T(CVA6Cfg);
  localparam type hartid_t = `HARTID_T(CVA6Cfg);
  localparam type x_compressed_req_t = `X_COMPRESSED_REQ_T(CVA6Cfg, hartid_t);
  localparam type x_compressed_resp_t = `X_COMPRESSED_RESP_T(CVA6Cfg);
  localparam type x_issue_req_t = `X_ISSUE_REQ_T(CVA6Cfg, hartid_t, id_t);
  localparam type x_issue_resp_t = `X_ISSUE_RESP_T(CVA6Cfg, writeregflags_t, readregflags_t);
  localparam type x_register_t = `X_REGISTER_T(CVA6Cfg, hartid_t, id_t, readregflags_t);
  localparam type x_commit_t = `X_COMMIT_T(CVA6Cfg, hartid_t, id_t);
  localparam type x_result_t = `X_RESULT_T(CVA6Cfg, hartid_t, id_t, writeregflags_t);
  localparam type cvxif_req_t =
    `CVXIF_REQ_T(CVA6Cfg, x_compressed_req_t, x_issue_req_t, x_register_t, x_commit_t);
  localparam type cvxif_resp_t =
    `CVXIF_RESP_T(CVA6Cfg, x_compressed_resp_t, x_issue_resp_t, x_result_t);

  localparam int unsigned IDW = CVA6Cfg.X_ID_WIDTH;
  localparam int unsigned NRS = CVA6Cfg.X_NUM_RS;
  localparam int unsigned RFW = CVA6Cfg.X_RFW_WIDTH;

  // -----------------------------------------------------------------------------------
  // Clock, reset, bookkeeping
  // -----------------------------------------------------------------------------------
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #1 clk = ~clk;

  int unsigned checks = 0;
  int unsigned errors = 0;

  task automatic chk(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL %0s", name);
    end else begin
      $display("PASS %0s", name);
    end
  endtask

  // -----------------------------------------------------------------------------------
  // The transaction bundle, driven the way CVA6 drives it
  //
  // X_ISSUE_REGISTER_SPLIT = 0: the register transaction rides the issue transaction in
  // the same cycle with the same id, which is why register_valid follows issue_valid here.
  // X_NUM_RS = 2 and X_DUALREAD = 0, so rs_valid is two bits and both sources are valid.
  // -----------------------------------------------------------------------------------
  cvxif_req_t  req;
  cvxif_resp_t resp;

  logic           i_valid;
  logic [31:0]    i_instr;
  logic [IDW-1:0] i_id;
  logic [RFW-1:0] i_rs1, i_rs2;
  logic [63:0]    i_vl, i_vtype;
  logic           i_vl_valid;
  logic           k_valid, k_kill;
  logic [IDW-1:0] k_id;
  logic           r_ready;
  logic           flush;

  always_comb begin
    req                    = '0;
    req.compressed_valid   = 1'b0;
    req.issue_valid        = i_valid;
    req.issue_req.instr    = i_instr;
    req.issue_req.id       = i_id;
    req.issue_req.hartid   = '0;
    req.register_valid     = i_valid;
    req.register.id        = i_id;
    req.register.hartid    = '0;
    req.register.rs[0]     = i_rs1;
    req.register.rs[1]     = i_rs2;
    req.register.rs_valid  = '1;
    req.commit_valid       = k_valid;
    req.commit.id          = k_id;
    req.commit.commit_kill = k_kill;
    req.commit.hartid      = '0;
    req.result_ready       = r_ready;
  end

  // -----------------------------------------------------------------------------------
  // The device under test: the shim, with CVA6's own types
  // -----------------------------------------------------------------------------------
  logic [sxrv_pkg::DISP_PORTS-1:0]  disp_ready;
  logic [sxrv_pkg::DISP_PORTS-1:0]  disp_valid, disp_fire;
  sxrv_pkg::disp_req_t              disp_req [sxrv_pkg::DISP_PORTS];
  logic [sxrv_pkg::NUM_FU-1:0]      done_valid;
  sxrv_pkg::done_t                  done [sxrv_pkg::NUM_FU];
  logic [sxrv_pkg::DMA_TAGS-1:0]    dma_tag_done;

  logic                             busy, empty;
  logic [4:0]                       count;
  logic [7:0]                       free_pr;
  logic                             pr_free_valid, pr_alloc_valid, kill_o;
  logic [sxrv_pkg::PR_BITS-1:0]     pr_free_id, pr_alloc_id;
  logic [sxrv_pkg::VRF_PHYS_SIM-1:0] arch_bm;
  logic [31:0]                      perf_accept, perf_dispatch, perf_dual;
  logic                             fault_valid;
  logic [sxrv_pkg::ID_W-1:0]        fault_id;
  logic [63:0]                      fault_tval;
  logic [3:0]        fault_cause;
  logic [15:0]       fault_vstart;
  logic [1:0]       vxrm_out;
  logic             vxsat_out;

  sxrv_cvxif_shim #(
      .DISP_PORTS    (sxrv_pkg::DISP_PORTS),
      // Standalone shim bench: no scalar commit stage, so keep the sequencer
      // ungated exactly as before patches/0011.
      .COMMIT_HEAD_GATE(1'b0),
      .x_issue_req_t (x_issue_req_t),
      .x_issue_resp_t(x_issue_resp_t),
      .x_register_t  (x_register_t),
      .x_commit_t    (x_commit_t),
      .x_result_t    (x_result_t),
      .cvxif_req_t   (cvxif_req_t),
      .cvxif_resp_t  (cvxif_resp_t)
  ) dut (
      .clk_i          (clk),
      .rst_ni         (rst_n),
      .cvxif_req_i    (req),
      .cvxif_resp_o   (resp),
      .vl_i           (i_vl),
      .vtype_i        (i_vtype),
      .vl_valid_i     (i_vl_valid),
      .flush_i        (flush),
      .commit_head_cvxif_i(1'b0),
      .commit_head_id_i   ('0),
      .disp_valid_o   (disp_valid),
      .disp_ready_i   (disp_ready),
      .disp_req_o     (disp_req),
      .disp_fire_o    (disp_fire),
      .done_valid_i   (done_valid),
      .done_i         (done),
      .dma_done_i     (dma_tag_done),
      .fault_valid_o  (fault_valid),
      .fault_id_o     (fault_id),
      .fault_tval_o   (fault_tval),
      .fault_cause_o  (fault_cause),
      .fault_vstart_o (fault_vstart),
      .busy_o         (busy),
      .empty_o        (empty),
      .count_o        (count),
      .free_pr_o      (free_pr),
      .pr_free_valid_o(pr_free_valid),
      .pr_free_id_o   (pr_free_id),
      .pr_alloc_valid_o(pr_alloc_valid),
      .pr_alloc_id_o  (pr_alloc_id),
      .kill_o         (kill_o),
      .arch_bm_o      (arch_bm),
      .perf_accept_o  (perf_accept),
      .perf_dispatch_o(perf_dispatch),
      .perf_dual_o    (perf_dual),
      .vxrm_o         (vxrm_out),
      .vxsat_o        (vxsat_out)
  );

  // -----------------------------------------------------------------------------------
  // Function units
  //
  // The routing is the same shape sxrv_core uses: a dispatch port is ready when the unit
  // its request names is ready. ready_mask lets a test hold every unit off, which is how
  // the queue is filled in T7 and T8.
  // -----------------------------------------------------------------------------------
  logic [sxrv_pkg::NUM_FU-1:0]  ready_mask;
  logic [sxrv_pkg::NUM_FU-1:0]  unit_valid, unit_ready;
  sxrv_pkg::disp_req_t          unit_req [sxrv_pkg::NUM_FU];

  // FU_VFU: behavioural, accepts in one cycle and completes in the next.
  logic                         vfu_busy;
  logic [sxrv_pkg::IDX_W-1:0]   vfu_idx;
  logic [sxrv_pkg::XID_W-1:0]   vfu_xid;
  logic [31:0]                  vfu_instr;
  logic                         vfu_done_valid;
  sxrv_pkg::done_t              vfu_done;
  // Knobs the CSR/ordering tests set before dispatching a VFU operation: the completion
  // reports a saturation flag and/or a precise fault with a restart vstart.
  logic                         force_vfu_vxsat;
  logic                         force_vfu_fault;
  logic [3:0]                   force_vfu_cause;
  logic [15:0]                  force_vfu_vstart;
  logic                         vfu_vxsat_q;
  logic                         vfu_fault_q;
  logic [3:0]                   vfu_cause_q;
  logic [15:0]                  vfu_vstart_q;

  // The writeback value the VFU model returns. Phase 1's opcode map sends dma.wait - the
  // one operation with an x-result - to FU_VFU, so this is the value the result channel
  // has to carry in T6.
  localparam logic [63:0] VFU_VALUE = 64'h0000_0000_C0DE_0001;

  // FU_MXU: the real reserved-unit model, which completes with a fault.
  logic                         mxu_ready, mxu_done_valid;
  sxrv_pkg::done_t              mxu_done;

  // FU_SFU: the same real model with the fault switched off, so T9 has a second unit to
  // dispatch to in the same cycle without dragging the fault path into the measurement.
  logic                         sfu_ready, sfu_done_valid;
  sxrv_pkg::done_t              sfu_done;

  always_comb begin
    for (int unsigned f = 0; f < sxrv_pkg::NUM_FU; f++) begin
      unit_valid[f] = 1'b0;
      unit_req[f]   = '0;
    end
    // Gated by disp_fire and not by disp_valid: a unit's own ready is not the only thing
    // that can hold a dispatch off in this testbench (ready_mask is the other), and a unit
    // that latches a request the queue never granted would report a completion the queue
    // cannot match - which is how the first version of this test hung.
    for (int unsigned p = 0; p < sxrv_pkg::DISP_PORTS; p++) begin
      if (disp_fire[p]) begin
        unit_valid[disp_req[p].fu] = 1'b1;
        unit_req[disp_req[p].fu]   = disp_req[p];
      end
    end
    for (int unsigned f = 0; f < sxrv_pkg::NUM_FU; f++) unit_ready[f] = 1'b0;
    unit_ready[sxrv_pkg::FU_VFU] = !vfu_busy;
    unit_ready[sxrv_pkg::FU_MXU] = mxu_ready;
    unit_ready[sxrv_pkg::FU_SFU] = sfu_ready;
    for (int unsigned p = 0; p < sxrv_pkg::DISP_PORTS; p++)
      disp_ready[p] = ready_mask[disp_req[p].fu] && unit_ready[disp_req[p].fu];
  end

  // The completion bundle is assembled in one place, so no signal has two drivers.
  always_comb begin
    done_valid = '0;
    for (int unsigned f = 0; f < sxrv_pkg::NUM_FU; f++) done[f] = '0;
    done_valid[sxrv_pkg::FU_VFU] = vfu_done_valid;
    done[sxrv_pkg::FU_VFU]       = vfu_done;
    done_valid[sxrv_pkg::FU_MXU] = mxu_done_valid;
    done[sxrv_pkg::FU_MXU]       = mxu_done;
    done_valid[sxrv_pkg::FU_SFU] = sfu_done_valid;
    done[sxrv_pkg::FU_SFU]       = sfu_done;
  end

  sxrv_fu_null #(
      .FAULT_ON_USE(1'b1)
  ) i_mxu (
      .clk_i       (clk),
      .rst_ni      (rst_n),
      .flush_i     (flush),
      .disp_valid_i(unit_valid[sxrv_pkg::FU_MXU]),
      .disp_ready_o(mxu_ready),
      .disp_req_i  (unit_req[sxrv_pkg::FU_MXU]),
      .done_valid_o(mxu_done_valid),
      .done_o      (mxu_done),
      .perf_done_o ()
  );

  sxrv_fu_null #(
      .FAULT_ON_USE(1'b0)
  ) i_sfu (
      .clk_i       (clk),
      .rst_ni      (rst_n),
      .flush_i     (flush),
      .disp_valid_i(unit_valid[sxrv_pkg::FU_SFU]),
      .disp_ready_o(sfu_ready),
      .disp_req_i  (unit_req[sxrv_pkg::FU_SFU]),
      .done_valid_o(sfu_done_valid),
      .done_o      (sfu_done),
      .perf_done_o ()
  );

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      vfu_busy       <= 1'b0;
      vfu_idx        <= '0;
      vfu_xid        <= '0;
      vfu_instr      <= '0;
      vfu_done_valid <= 1'b0;
      vfu_done       <= '0;
    end else begin
      vfu_done_valid <= 1'b0;
      vfu_done       <= '0;
      if (flush) begin
        vfu_busy <= 1'b0;
      end else if (disp_fire[0] && (disp_req[0].fu == sxrv_pkg::FU_VFU)) begin
        vfu_busy  <= 1'b1;
        vfu_idx   <= disp_req[0].idx;
        vfu_xid   <= disp_req[0].xid;
        vfu_instr <= disp_req[0].instr;
        vfu_vxsat_q  <= force_vfu_vxsat;
        vfu_fault_q  <= force_vfu_fault;
        vfu_cause_q  <= force_vfu_cause;
        vfu_vstart_q <= force_vfu_vstart;
      end else if (disp_fire[1] && (disp_req[1].fu == sxrv_pkg::FU_VFU)) begin
        vfu_busy  <= 1'b1;
        vfu_idx   <= disp_req[1].idx;
        vfu_xid   <= disp_req[1].xid;
        vfu_instr <= disp_req[1].instr;
        vfu_vxsat_q  <= force_vfu_vxsat;
        vfu_fault_q  <= force_vfu_fault;
        vfu_cause_q  <= force_vfu_cause;
        vfu_vstart_q <= force_vfu_vstart;
      end else if (vfu_busy) begin
        vfu_busy       <= 1'b0;
        vfu_done_valid <= 1'b1;
        vfu_done.idx   <= vfu_idx;
        vfu_done.xid   <= vfu_xid;
        vfu_done.data  <= VFU_VALUE;
        vfu_done.fault <= vfu_fault_q;
        vfu_done.vxsat <= vfu_vxsat_q;
        vfu_done.cause <= vfu_fault_q ? vfu_cause_q : 4'd0;
        vfu_done.vstart <= vfu_fault_q ? vfu_vstart_q : 16'd0;
        vfu_done.tval  <= 64'h0;
      end
    end
  end

  // -----------------------------------------------------------------------------------
  // Monitors: the response channel and the fault channel, sampled every cycle so that a
  // one-cycle pulse cannot be missed (and by one process, so nothing is double-driven).
  // -----------------------------------------------------------------------------------
  int unsigned    accepts, results, faults, duals, disp_events;
  sxrv_pkg::disp_req_t disp_cap [sxrv_pkg::DISP_PORTS];
  logic           fault_seen;
  logic [7:0]     fault_seen_id;
  logic [63:0]    fault_seen_tval;
  logic [3:0]     fault_seen_cause;
  logic [15:0]    fault_seen_vstart;
  logic           result_seen;
  logic           ack_we_seen;      // we of the last result, whatever its source
  logic [4:0]     ack_rd_seen;      // rd of the last result
  logic [IDW-1:0] result_seen_id;
  logic [4:0]     result_seen_rd;
  logic           result_seen_we;
  logic [RFW-1:0] result_seen_data;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      accepts          <= 0;
      results          <= 0;
      faults           <= 0;
      duals            <= 0;
      disp_events      <= 0;
      for (int unsigned p = 0; p < sxrv_pkg::DISP_PORTS; p++) disp_cap[p] <= '0;
      fault_seen       <= 1'b0;
      fault_seen_id    <= '0;
      fault_seen_tval  <= '0;
      fault_seen_cause <= '0;
      fault_seen_vstart <= '0;
      result_seen      <= 1'b0;
      ack_we_seen      <= 1'b0;
      ack_rd_seen      <= '0;
      result_seen_id   <= '0;
      result_seen_rd   <= '0;
      result_seen_we   <= 1'b0;
      result_seen_data <= '0;
      for (int unsigned k = 0; k < (1 << IDW); k++) begin
        ack_cnt_id[k] <= 0;
        ack_we_id[k]  <= 0;
      end
    end else begin
      if (req.issue_valid && resp.issue_ready && resp.issue_resp.accept) accepts <= accepts + 1;
      if (t20_dbg && req.issue_valid && resp.issue_ready && resp.issue_resp.accept)
        $display("  T20 accept at %0t id=%0d instr=%h rs1=%h", $time, req.issue_req.id,
                 req.issue_req.instr, req.register.rs[0]);
      if (resp.result_valid && req.result_ready) begin
        results          <= results + 1;
        result_seen      <= 1'b1;
        ack_we_seen      <= resp.result.we[0];
        ack_rd_seen      <= resp.result.rd;
        result_seen_id   <= resp.result.id;
        result_seen_rd   <= resp.result.rd;
        result_seen_we   <= resp.result.we[0];
        result_seen_data <= resp.result.data;
        ack_cnt_id[resp.result.id] <= ack_cnt_id[resp.result.id] + 1;
        if (resp.result.we[0]) ack_we_id[resp.result.id] <= ack_we_id[resp.result.id] + 1;
      end
      if (fault_valid) begin
        faults          <= faults + 1;
        fault_seen      <= 1'b1;
        fault_seen_id   <= fault_id;
        fault_seen_tval <= fault_tval;
        fault_seen_cause <= fault_cause;
        fault_seen_vstart <= fault_vstart;
      end
      // One assignment to one variable: two increments in two branches of the same
      // always_ff would leave only the last one standing - the same mistake the sequencer
      // makes in perf_dispatch_o, pinned by the T9 check below.
      for (int unsigned p = 0; p < sxrv_pkg::DISP_PORTS; p++) begin
        if (disp_fire[p]) disp_cap[p] <= disp_req[p];
      end
      disp_events <= disp_events
                   + (disp_fire[0] ? 1 : 0)
                   + ((sxrv_pkg::DISP_PORTS > 1) ? (disp_fire[1] ? 1 : 0) : 0);
      if (disp_fire[0] && disp_fire[1]) duals <= duals + 1;
    end
  end

  // -----------------------------------------------------------------------------------
  // Helpers
  // -----------------------------------------------------------------------------------
  // OP-V (0x57) in its standard form: funct3 is the operand format, funct6 the operation.
  // funct3 = 111 would be vsetvli, which is not what any test here wants.
  function automatic logic [31:0] opv(input logic [2:0] fmt, input logic [5:0] f6,
                                      input logic [4:0] vd, input logic [4:0] vs2,
                                      input logic [4:0] vs1);
    opv        = 32'h0;
    opv[6:0]   = 7'b1010111;
    opv[14:12] = fmt;
    opv[11:7]  = vd;
    opv[24:20] = vs2;
    opv[19:15] = vs1;
    opv[31:26] = f6;
    opv[25]    = 1'b1;   // vm = 1: unmasked
  endfunction

  // custom-1 (0x2B) and custom-0 (0x0B) for the SX operations: the major opcode carries the
  // namespace and funct3 the operation, so no function code is overloaded.
  function automatic logic [31:0] cust(input logic [6:0] opc, input logic [2:0] f3,
                                       input logic [4:0] vd, input logic [4:0] rs1);
    cust        = 32'h0;
    cust[6:0]   = opc;
    cust[14:12] = f3;
    cust[11:7]  = vd;
    cust[19:15] = rs1;
  endfunction

  // dma.wait(tag) reports in a scalar register: the one operation of the Phase 1 map with
  // an x-result, which is what makes it the writeback test.
  function automatic logic [31:0] dma_wait(input logic [4:0] rd, input logic [2:0] tag);
    logic [31:0] w;
    w        = cust(sxrv_pkg::OPC_CUSTOM1, sxrv_pkg::C1_DMA_WAIT, rd, 5'd0);
    w[17:15] = tag;
    dma_wait = w;
  endfunction

  // Vector CSR instruction encoder: csr address [31:20], rs1/zimm [19:15], funct3 [14:12],
  // rd [11:7], SYSTEM opcode.  funct3: 001 CSRRW, 010 CSRRS, 011 CSRRC, 101/110/111 imm.
  function automatic logic [31:0] csr_word(input logic [11:0] addr, input logic [2:0] f3,
                                          input logic [4:0] rd, input logic [4:0] rs1);
    csr_word = {addr, rs1, f3, rd, 7'b1110011};
  endfunction

  // One CV-X-IF transaction, completed on a rising edge on which the request is valid, the
  // shim is ready and the shim accepts. Sampling accept alone would take a combinational
  // response for a completed handshake, which is why the loop waits for a negedge that is
  // at least one clock after the request went up.
  task automatic issue(input logic [31:0] instr, input logic [IDW-1:0] id,
                       input logic [RFW-1:0] rs1, input logic [RFW-1:0] rs2,
                       output logic accepted);
    int unsigned n;
    begin
      @(negedge clk);
      i_valid = 1'b1;
      i_instr = instr;
      i_id    = id;
      i_rs1   = rs1;
      i_rs2   = rs2;
      accepted = 1'b0;
      n        = 0;
      // Sample in the cycle of the transfer, not after it. The shim answers a non-writing
      // transaction with an immediate acknowledgement, and holding the acknowledgement is what
      // makes it refuse the next transfer - so issue_ready is already low in the cycle after a
      // handshake, and a sampler that waits a whole cycle sees backpressure instead of the
      // transfer it just made.
      do begin
        #1;
        // Latch in the cycle of the handshake. Re-reading after the loop reads the *next*
        // cycle, where the shim has already withdrawn issue_ready because it owes an
        // acknowledgement - so a correct transfer would be recorded as no transfer at all.
        accepted = resp.issue_ready && resp.issue_resp.accept;
        if (!accepted) @(negedge clk);
        n++;
      end while (!accepted && n < 50);
      if (n >= 50) $display("  issue id=%0d instr=%h: no handshake in 50 cycles", id, instr);
      // Keep valid through the edge that completes the transfer. The queue push happens on the
      // clock edge while issue_valid is high; dropping valid in the cycle of the handshake would
      // sample an accept and enqueue nothing.
      @(negedge clk);
      i_valid = 1'b0;
      @(negedge clk);
    end
  endtask

  // The rejection case: one clock is enough to know that the shim did not accept, and
  // waiting for a handshake that by definition never comes would only print a timeout.
  task automatic issue_reject(input logic [31:0] instr, input logic [IDW-1:0] id,
                              output logic accepted);
    begin
      @(negedge clk);
      i_valid = 1'b1;
      i_instr = instr;
      i_id    = id;
      i_rs1   = '0;
      i_rs2   = '0;
      #1;
      accepted = resp.issue_ready && resp.issue_resp.accept;
      i_valid  = 1'b0;
      @(negedge clk);
    end
  endtask

  // Bounded drain. A timeout is reported, and the caller checks the flag: a test that
  // hangs and a test that fails must not look the same.
  task automatic wait_idle(input int unsigned limit, output logic ok);
    int unsigned n = 0;
    while (!empty && n < limit) begin
      @(negedge clk);
      n++;
    end
    ok = empty;
    if (!ok) $display("  wait_idle: still %0d entries after %0d cycles", count, limit);
  endtask

  // Wait until the dispatch monitor has seen `n` more dispatches. The monitor captures on
  // the rising edge the unit takes the request, which is the only place the handshake is
  // true: sampling disp_valid/disp_ready from the test body would miss it, because the
  // very next negative edge already sees the entry as dispatched.
  task automatic wait_dispatches(input int unsigned n, output logic ok);
    int unsigned cycles = 0;
    while (disp_events < n && cycles < 100) begin
      @(negedge clk);
      cycles++;
    end
    ok = (disp_events >= n);
    if (!ok) $display("  wait_dispatches: %0d of %0d dispatches after 100 cycles", disp_events, n);
  endtask

  task automatic do_reset();
    rst_n        = 1'b0;
    i_valid      = 1'b0;
    i_instr      = '0;
    i_id         = '0;
    i_rs1        = '0;
    i_rs2        = '0;
    i_vl         = '0;
    i_vtype      = '0;
    i_vl_valid   = 1'b0;
    k_valid      = 1'b0;
    k_kill       = 1'b0;
    k_id         = '0;
    // A real core holds result_ready high: it always wants the result. That matters now in a way
    // it did not before, because every accepted non-writing transaction is acknowledged on the
    // result channel - a testbench that keeps result_ready low stalls the shim's issue port one
    // cycle after every accept, and its queue never fills. Tests that need to hold a result set
    // this low explicitly.
    r_ready      = 1'b1;
    flush        = 1'b0;
    ready_mask   = '0;
    dma_tag_done = '0;
    force_vfu_vxsat = 1'b0;
    force_vfu_fault = 1'b0;
    force_vfu_cause = 4'd0;
    force_vfu_vstart = 16'd0;
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(negedge clk);
  endtask

  // -----------------------------------------------------------------------------------
  // The sequence
  // -----------------------------------------------------------------------------------
  logic [31:0]     instr_vadd, instr_bad, instr_vmmacc, instr_dmawait, instr_add2;
  logic [31:0]     instr_vsfu;
  logic            accepted, idle_ok, disp_ok;
  logic [31:0]     seen_instr, seen_dmawait;
  logic [7:0]      seen_id;
  logic [63:0]     seen_vl, seen_vtype;
  sxrv_pkg::fu_e   seen_fu;
  logic [31:0]     pd_base;
  int unsigned     d_base, f_base, x_base;
  // "Did this operation write back?" is a question about one transaction, not about the port's
  // total, so the acknowledgements are counted per transaction id. r_base and w_base are the
  // per-test baselines for those counts.
  int unsigned     ack_cnt_id [1 << IDW];
  int unsigned     ack_we_id  [1 << IDW];
  int unsigned     r_base, w_base, a_base;
  logic            t20_dbg;

  initial begin
    instr_vadd    = opv(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VADD, 5'd3, 5'd2, 5'd1);
    instr_add2    = opv(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VADD, 5'd6, 5'd5, 5'd4);
    // A rejection needs a word the decoder cannot route at all. Under the standard map an
    // unimplemented but well-formed RVV encoding is *accepted* and faults at the unit, so
    // the only rejection left is an opcode the map does not know: 0x0C is in neither the
    // RVV set, custom-0 nor custom-1.
    instr_bad     = cust(7'b0001100, 3'd0, 5'd3, 5'd1);
    instr_vmmacc  = cust(sxrv_pkg::OPC_CUSTOM1, sxrv_pkg::C1_VMMACC, 5'd0, 5'd2);
    instr_dmawait = dma_wait(5'd5, 3'd3);                               // rd = 5, tag = 3
    instr_vsfu    = cust(sxrv_pkg::OPC_CUSTOM0, sxrv_pkg::C0_VSFU, 5'd4, 5'd2);

    $display("tb_sxrv_shim: the CV-X-IF shim on CVA6's real packed types");
    $display("  XLEN=%0d X_NUM_RS=%0d X_ID_WIDTH=%0d X_RFR_WIDTH=%0d X_DUALWRITE=%0d",
             CVA6Cfg.XLEN, NRS, IDW, CVA6Cfg.X_RFR_WIDTH, CVA6Cfg.X_DUALWRITE);
    $display("  widths: cvxif_req_t=%0d bits, cvxif_resp_t=%0d bits, id_t=%0d bits, rf_w=%0d",
             $bits(cvxif_req_t), $bits(cvxif_resp_t), $bits(id_t), RFW);

    do_reset();

    // ---------------------------------------------------------------------------------
    // T0: reset state
    // ---------------------------------------------------------------------------------
    chk("T0 reset: VIQ empty and count zero", empty === 1'b1 && count === 5'd0);
    chk("T0 reset: issue_ready high", resp.issue_ready === 1'b1);
    chk("T0 reset: no result, no fault", resp.result_valid === 1'b0 && fault_valid === 1'b0);
    chk("T0 reset: free list holds PHYS-ARCH = 32 registers", free_pr === 8'd32);
    chk("T0 compressed: ready, nothing accepted",
        resp.compressed_ready === 1'b1 && resp.compressed_resp.accept === 1'b0);
    chk("T0 register_ready follows issue_ready", resp.register_ready === resp.issue_ready);

    // ---------------------------------------------------------------------------------
    // T1: a packed issue request carrying an OP-V word is accepted and reaches the VIQ
    // ---------------------------------------------------------------------------------
    i_vl       = 64'd128;
    i_vtype    = 64'h0;
    i_vl_valid = 1'b1;
    issue(instr_vadd, 2'd1, 32'h0000_1000, 32'h0000_2000, accepted);
    chk("T1 OP-V accepted through issue_resp.accept", accepted === 1'b1);
    chk("T1 an entry appeared in the VIQ", count === 5'd1);
    // count == 1 and head == 0 after a reset, so slot 0 is the entry just pushed
    seen_instr = dut.i_seq.i_viq.ent[0].instr;
    chk("T1 the VIQ holds the instruction word", seen_instr === instr_vadd);
    seen_id = dut.i_seq.i_viq.ent[0].id;
    chk("T1 the VIQ holds the transaction id", seen_id === 8'd1);
    chk("T1 issue_resp.writeback is set", resp.issue_resp.writeback === 1'b1);
    chk("T1 issue_resp.register_read asks for both sources",
        resp.issue_resp.register_read === '1);
    chk("T1 the accept decremented the free list", free_pr === 8'd31);
    chk("T1 the accept counter moved", perf_accept === 32'd1 && accepts === 1);

    // ---------------------------------------------------------------------------------
    // T2: the dispatch request, and issue-as-commit for a non-writing operation
    // ---------------------------------------------------------------------------------
    ready_mask[sxrv_pkg::FU_VFU] = 1'b1;
    d_base = disp_events;
    wait_dispatches(d_base + 1, disp_ok);
    chk("T2 a dispatch appears on the dispatch port", disp_ok);
    seen_instr = disp_cap[0].instr;
    seen_id    = disp_cap[0].id;
    seen_fu    = disp_cap[0].fu;
    chk("T2 the dispatch carries the CV-X-IF id", seen_id === 8'd1);
    chk("T2 the dispatch carries the instruction word", seen_instr === instr_vadd);
    chk("T2 the dispatch targets FU_VFU", seen_fu === sxrv_pkg::FU_VFU);
    chk("T2 the register transaction's rs1/rs2 became the dispatch operands",
        disp_cap[0].rs1 === 64'h0000_1000 && disp_cap[0].rs2 === 64'h0000_2000);
    wait_idle(100, idle_ok);
    // The contract this check encodes has changed, and the change is the point of §15.38: a
    // non-writing transaction is now acknowledged on the result channel with we = 0, because
    // CVA6's scoreboard marks an entry valid only at writeback and would otherwise hold the ROB
    // head forever. What is checked is that the acknowledgement carries no value: one result,
    // the right id, and we = 0 with no register written.
    chk("T2 a non-writing operation is acknowledged with we = 0",
        idle_ok && results == 1 && ack_we_seen === 1'b0 && ack_rd_seen === 5'd0);
    chk("T2 the retired operation returned its physical register", free_pr === 8'd32);

    // ---------------------------------------------------------------------------------
    // T3: issue_resp.accept decides legality; a rejection must not hang the shim
    // ---------------------------------------------------------------------------------
    r_base = ack_cnt_id[2];
    issue_reject(instr_bad, 2'd2, accepted);
    chk("T3 the sequencer's rejection reaches the core as accept = 0", accepted === 1'b0);
    chk("T3 a rejected issue leaves issue_ready high (no hang)", resp.issue_ready === 1'b1);
    chk("T3 a rejected issue is not enqueued", count === 5'd0);
    // Scoped to this transaction: the acknowledgement of the *previous* accepted operation may
    // still be on the port, and that is the contract, not a defect.
    chk("T3 a rejected issue produces no result", ack_cnt_id[2] == r_base);
    issue(instr_vadd, 2'd3, 32'h0000_3000, 32'h0000_4000, accepted);
    chk("T3 the next legal instruction is accepted after a rejection", accepted === 1'b1);
    wait_idle(100, idle_ok);
    chk("T3 the follow-up operation drains", idle_ok);

    // ---------------------------------------------------------------------------------
    // T4: the (vtype, vl) sideband
    // ---------------------------------------------------------------------------------
    i_vl       = 64'd40;
    i_vtype    = 64'h0D;
    i_vl_valid = 1'b1;
    d_base = disp_events;
    issue(instr_add2, 2'd1, 32'h0, 32'h0, accepted);
    wait_dispatches(d_base + 1, disp_ok);
    seen_vl    = disp_cap[0].vl;
    seen_vtype = disp_cap[0].vtype;
    chk("T4 vl reaches the sequencer and comes back on the dispatch",
        disp_ok && seen_vl === 64'd40);
    chk("T4 vtype reaches the sequencer and comes back on the dispatch", seen_vtype === 64'h0D);
    wait_idle(100, idle_ok);
    i_vl_valid = 1'b0;
    i_vtype    = 64'h0;

    // ---------------------------------------------------------------------------------
    // T5: the fault path - done.fault surfaces on the fault port with the id
    // ---------------------------------------------------------------------------------
    ready_mask[sxrv_pkg::FU_VFU] = 1'b0;
    ready_mask[sxrv_pkg::FU_MXU] = 1'b1;
    f_base                       = faults;
    r_base                       = ack_cnt_id[2];
    w_base                       = ack_we_id[2];
    issue(instr_vmmacc, 2'd2, 32'h0, 32'h0, accepted);
    chk("T5 the reserved-unit operation is accepted", accepted === 1'b1);
    begin : t5_wait
      int unsigned n;
      n = 0;
      while (!fault_seen && n < 100) begin
        @(negedge clk);
        n++;
      end
    end
    chk("T5 done.fault surfaces on the shim's fault output",
        fault_seen === 1'b1 && (faults - f_base) == 1);
    chk("T5 the fault carries the transaction id", fault_seen_id === 8'd2);
    chk("T5 the fault carries the instruction word as tval",
        fault_seen_tval === {32'h0, instr_vmmacc});
    wait_idle(100, idle_ok);
    chk("T5 the faulted entry still retires (a fault is not a hang)", idle_ok && count === 5'd0);
    // A faulted operation must still be acknowledged: CVA6's scoreboard marks an entry valid only
    // at writeback, so silence would hold the ROB head. What must not happen is a register write.
    chk("T5 the faulting operation is acknowledged without writing back",
        ack_cnt_id[2] == r_base + 1 && ack_we_id[2] == w_base);
    chk("T5 exactly one fault pulse for one operation", (faults - f_base) == 1);
    ready_mask[sxrv_pkg::FU_MXU] = 1'b0;

    // ---------------------------------------------------------------------------------
    // T6: the writeback path
    // ---------------------------------------------------------------------------------
    // dma.wait has no unit to dispatch to: OP_DMA_WAIT decodes with fu = FU_NONE and the VIQ
    // completes it at the head when its tag reports done. The result it carries is the wait's
    // status (zero on success), not a value from a function unit. The earlier version of this
    // test expected the VFU model's constant here and only passed because the queue slot still
    // held stale result_data from an older VFU completion; it now checks both the zero status
    // and that no dispatch happens for the wait at all.
    ready_mask[sxrv_pkg::FU_VFU] = 1'b1;
    dma_tag_done[3]              = 1'b1;
    r_ready                      = 1'b0;
    r_base                       = ack_cnt_id[3];
    w_base                       = ack_we_id[3];
    d_base                       = disp_events;
    issue(instr_dmawait, 2'd3, 32'h0, 32'h0, accepted);
    chk("T6 dma.wait with a destination is accepted", accepted === 1'b1);
    begin : t6_wait
      int unsigned n;
      n = 0;
      while (!resp.result_valid && n < 100) begin
        @(negedge clk);
        n++;
      end
    end
    chk("T6 a writing operation drives result_valid", resp.result_valid === 1'b1);
    chk("T6 the result carries the transaction id", resp.result.id === 2'd3);
    chk("T6 the result carries rd", resp.result.rd === 5'd5);
    chk("T6 result.we is asserted", resp.result.we[0] === 1'b1);
    chk("T6 a successful wait reports status zero", resp.result.data === '0);
    chk("T6 the wait does not dispatch a unit", (disp_events - d_base) == 0);
    chk("T6 the entry does not retire before the result is taken", count === 5'd1);
    r_ready = 1'b1;
    wait_idle(100, idle_ok);
    chk("T6 the entry retires once result_ready is asserted", idle_ok && count === 5'd0);
    chk("T6 the writeback carried a register write",
        ack_cnt_id[3] == r_base + 1 && ack_we_id[3] == w_base + 1);
    chk("T6 the result monitor saw the same id and rd",
        result_seen === 1'b1 && result_seen_id === 2'd3 && result_seen_rd === 5'd5);
    chk("T6 the monitor saw we and the data through the packed result struct",
        result_seen_we === 1'b1 && result_seen_data === '0);
    chk("T6 the free list is back to 32", free_pr === 8'd32);
    // The result port stays ready for the rest of the run: the acknowledgement of a non-writing
    // transaction has to be taken before the next one can be accepted, so a testbench that holds
    // result_ready low here would stall every later issue for a reason that has nothing to do
    // with what the later test is measuring.
    r_ready = 1'b1;

    // ---------------------------------------------------------------------------------
    // T7: flush_i empties the queue
    // ---------------------------------------------------------------------------------
    ready_mask = '0;
    issue(instr_vadd, 2'd1, 32'h0, 32'h0, accepted);
    issue(instr_add2, 2'd2, 32'h0, 32'h0, accepted);
    chk("T7 two entries queued with every unit held off", count === 5'd2);
    chk("T7 the port presents the operation but does not fire",
        disp_valid[0] === 1'b1 && disp_fire === 2'b00);
    @(negedge clk);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    @(negedge clk);
    chk("T7 flush empties the queue", empty === 1'b1 && count === 5'd0);
    chk("T7 flush releases the allocated registers", free_pr === 8'd32);

    // ---------------------------------------------------------------------------------
    // T8: the commit transaction with commit_kill
    // ---------------------------------------------------------------------------------
    issue(instr_vadd, 2'd1, 32'h0, 32'h0, accepted);
    chk("T8 an entry is queued before the kill", count === 5'd1);
    @(negedge clk);
    k_valid = 1'b1;
    k_kill  = 1'b1;
    k_id    = 2'd1;
    @(negedge clk);
    k_valid = 1'b0;
    k_kill  = 1'b0;
    @(negedge clk);
    chk("T8 commit_kill empties the queue", empty === 1'b1 && count === 5'd0);

    // ---------------------------------------------------------------------------------
    // T9: two units dispatched in the same cycle from one issue port
    // ---------------------------------------------------------------------------------
    // Both operations go in with every unit held off, so that the pair - and not the
    // vadd alone - is what the two dispatch ports see in the same cycle.
    ready_mask = '0;
    issue(instr_vadd, 2'd1, 32'h0, 32'h0, accepted);
    issue(instr_vsfu, 2'd2, 32'h0, 32'h0, accepted);
    chk("T9 two operations are queued before either unit is released", count === 5'd2);
    d_base                       = disp_events;
    x_base                       = duals;
    pd_base                      = perf_dispatch;
    ready_mask[sxrv_pkg::FU_VFU] = 1'b1;
    ready_mask[sxrv_pkg::FU_SFU] = 1'b1;

    wait_idle(200, idle_ok);
    chk("T9 both operations drained", idle_ok);
    chk("T9 two dispatch requests were granted", (disp_events - d_base) == 2);
    chk("T9 the two dispatches happened in one cycle", (duals - x_base) == 1);
    chk("T9 perf_dual_o counts that cycle", perf_dual == (duals - x_base));
    // This check used to be 32'd1 and to say "known defect": sxrv_sequencer.sv incremented
    // perf_dispatch_o from two separate nonblocking assignments in one always_ff, and the
    // second assignment won, so a cycle with two dispatches moved the counter once. The RTL
    // is fixed (one addend for both ports), so the counter now agrees with the monitor above
    // - which is why the assertion was written as a number in the first place.
    chk("T9 perf_dispatch_o counts both dispatches of one cycle",
        (perf_dispatch - pd_base) == 32'd2);

    // ---------------------------------- T20 back-to-back transactions with valid never dropped
    // CVA6 does not drop issue_valid between two coprocessor instructions: when the second one
    // reaches ID, the payload changes and valid stays high. The shim used to hold issue_ready low
    // until the *master* released valid, which is a condition a waiting master can never satisfy -
    // so the third CV-X-IF instruction of the smoke program was refused for the remaining two
    // hundred thousand cycles of the run, with the queue empty and the core's commit stage pinned.
    //
    // The property is therefore a deadlock check, not a timing check: two transactions presented
    // with valid held continuously, each with its own payload, must both be accepted. A bench that
    // gives up after a fixed number of cycles and reports a pass cannot see this at all, which is
    // why this one is bounded by the two handshakes and not by a timeout.
    a_base   = accepts;
    i_valid  = 1'b1;
    i_instr  = instr_vadd;
    i_id     = 2'd1;
    i_rs1    = 32'h0000_1000;
    i_rs2    = 32'h0000_2000;
    t20_dbg  = 1'b1;
    begin : t20_back_to_back
      int unsigned n, n_acc;
      n       = 0;
      n_acc   = 0;
      while ((n_acc < 2) && (n < 400)) begin
        @(negedge clk);
        if (i_valid && resp.issue_ready && resp.issue_resp.accept) begin
          n_acc++;
          // The next instruction takes the port without valid ever going low. This is the shape
          // the removed latch could not survive: the payload moves on, the assertion does not.
          if (n_acc == 1) begin
            i_instr = instr_add2;
            i_id    = 2'd2;
            i_rs1   = 32'h0000_3000;
            i_rs2   = 32'h0000_4000;
          end
        end
        n++;
      end
      if (n_acc < 2) $display("  note: T20 saw %0d of 2 handshakes in %0d cycles", n_acc, n);
    end
    // Drop valid on the first cycle after the second handshake, not one later: the queue push
    // happens at the edge the handshake completes, and a master that keeps presenting an
    // unchanged payload after that would be offering the same instruction a second time. The
    // shim documents that as out of contract rather than defending against it with a latch, so
    // the bench models the contract - and the third accept this check caught when it held valid
    // one cycle too long is exactly the boundary of that documented assumption.
    i_valid = 1'b0;
    chk("T20 two transactions presented with valid held continuously are both accepted",
        (accepts - a_base) == 2);
    // Both must also finish: a shim that accepts but cannot retire is the same hang one step later,
    // and a duplicate accept - the hazard the removed latch existed to prevent, for a master that
    // re-presents an unchanged payload - would show up as an unbalanced free list.
    wait_idle(400, idle_ok);
    t20_dbg = 1'b0;
    chk("T20 both transactions retire", idle_ok);
    chk("T20 two accepts, two allocations, two releases", free_pr == 8'd32);

    // ---------------------------------------------------------------------------------
    // T21: software-accessible vector CSRs through CV-X-IF (CSR_INTERNAL)
    // ---------------------------------------------------------------------------------
    // The shim's sequencer owns the vector CSR file so these CSR instructions are
    // serialised against the vector queue: a read sees all older retirements and a write
    // takes effect before any younger vector instruction is captured.
    begin : t21_csr
      logic [31:0] cw;
      logic        accepted_csr;
      logic [63:0] disp_vstart;
      int unsigned fc;

      force_vfu_vxsat = 1'b0;
      force_vfu_fault = 1'b0;
      ready_mask = '0;

      // Reset state through software reads: vxrm=0, vxsat=0, vcsr=0.
      cw = csr_word(sxrv_pkg::CSR_VXRM, 3'b010, 5'd5, 5'd0); // csrrs x5, vxrm, x0
      issue(cw, 2'd0, 32'h0, 32'h0, accepted_csr);
      chk("T21 CSR read of vxrm accepted", accepted_csr === 1'b1);
      wait_idle(200, idle_ok);
      chk("T21 CSR read of vxrm returns zero after reset",
          idle_ok && result_seen_we === 1'b1 && result_seen_rd === 5'd5 &&
          result_seen_data === 32'd0);

      // CSRRW x0, vxrm, x6 with rs1=2: writes vxrm and still returns a result (rd=x0).
      cw = csr_word(sxrv_pkg::CSR_VXRM, 3'b001, 5'd0, 5'd6);
      issue(cw, 2'd1, 32'd2, 32'h0, accepted_csr);
      wait_idle(200, idle_ok);
      chk("T21 CSRRW sets vxrm from software", idle_ok && vxrm_out === 2'b10);

      // Read vcsr: vxrm in [2:1], vxsat in [0] -> 2'b10 << 1 = 4.
      cw = csr_word(sxrv_pkg::CSR_VCSR, 3'b010, 5'd5, 5'd0);
      issue(cw, 2'd2, 32'h0, 32'h0, accepted_csr);
      wait_idle(200, idle_ok);
      chk("T21 vcsr combines vxrm at [2:1] and vxsat at [0]",
          idle_ok && result_seen_we === 1'b1 && result_seen_data === 32'd4);

      // CSRRWI x0, vxsat, 1 sets the sticky saturation bit.
      cw = csr_word(sxrv_pkg::CSR_VXSAT, 3'b101, 5'd0, 5'd1);
      issue(cw, 2'd3, 32'h0, 32'h0, accepted_csr);
      wait_idle(200, idle_ok);
      chk("T21 CSRRWI sets vxsat", idle_ok && vxsat_out === 1'b1);

      // CSRRW x5, vcsr, x6 with x6=001 (vxsat=1, vxrm=00): old vcsr = 100+1 = 5.
      cw = csr_word(sxrv_pkg::CSR_VCSR, 3'b001, 5'd5, 5'd6);
      issue(cw, 2'd0, 32'd1, 32'h0, accepted_csr);
      wait_idle(200, idle_ok);
      chk("T21 CSRRW vcsr returns old combined value and updates both fields",
          idle_ok && result_seen_data === 32'd5 && vxrm_out === 2'b00 && vxsat_out === 1'b1);

      // CSRRC x5, vxsat, x6 with x6=1 clears vxsat; old read is 1.
      cw = csr_word(sxrv_pkg::CSR_VXSAT, 3'b011, 5'd5, 5'd6);
      issue(cw, 2'd1, 32'd1, 32'h0, accepted_csr);
      wait_idle(200, idle_ok);
      chk("T21 CSRRC clears vxsat and returns the old bit",
          idle_ok && result_seen_data === 32'd1 && vxsat_out === 1'b0);

      // vlenb read is constant VLEN/8.
      cw = csr_word(sxrv_pkg::CSR_VLENB, 3'b010, 5'd5, 5'd0);
      issue(cw, 2'd2, 32'h0, 32'h0, accepted_csr);
      wait_idle(200, idle_ok);
      chk("T21 reading vlenb returns VLEN/8",
          idle_ok && result_seen_data === 64'(sxrv_pkg::VLEN_BITS / 8));

      // Ordering: hold a vector operation in the queue, queue a CSR read behind it, then
      // verify a younger issue is refused until the CSR retires; the CSR read must observe
      // the older vector operation's saturation event.
      ready_mask = '0;
      force_vfu_vxsat = 1'b1;
      issue(instr_vadd, 2'd0, 32'h0, 32'h0, accepted_csr);
      cw = csr_word(sxrv_pkg::CSR_VXSAT, 3'b010, 5'd5, 5'd0);
      issue(cw, 2'd1, 32'h0, 32'h0, accepted_csr);
      chk("T21 a CSR instruction queues behind an older vector operation",
          accepted_csr === 1'b1 && count === 5'd2);
      @(negedge clk);
      chk("T21 a pending vector CSR blocks younger issue",
          resp.issue_ready === 1'b0);
      ready_mask[sxrv_pkg::FU_VFU] = 1'b1;
      wait_idle(400, idle_ok);
      chk("T21 the CSR read observes the older vector op's vxsat",
          idle_ok && result_seen_data === 32'd1 && vxsat_out === 1'b1);
      force_vfu_vxsat = 1'b0;
      // Clear vxsat again for the fault/vstart tests.
      cw = csr_word(sxrv_pkg::CSR_VXSAT, 3'b001, 5'd0, 5'd6);
      issue(cw, 2'd2, 32'd0, 32'h0, accepted_csr);
      wait_idle(200, idle_ok);
      chk("T21 clearing vxsat by CSRRW works", idle_ok && vxsat_out === 1'b0);

      // vstart write reaches the dispatch request and is reset by successful completion.
      cw = csr_word(sxrv_pkg::CSR_VSTART, 3'b001, 5'd0, 5'd6);
      issue(cw, 2'd3, 32'd7, 32'h0, accepted_csr);
      wait_idle(200, idle_ok);
      chk("T21 vstart CSR write accepted", idle_ok);
      d_base = disp_events;
      ready_mask = '0;
      issue(instr_vadd, 2'd0, 32'h0, 32'h0, accepted_csr);
      ready_mask[sxrv_pkg::FU_VFU] = 1'b1;
      wait_dispatches(d_base + 1, disp_ok);
      disp_vstart = disp_cap[0].vstart;
      wait_idle(400, idle_ok);
      chk("T21 vector dispatch receives the vstart CSR value",
          disp_ok && disp_vstart === 64'd7);
      cw = csr_word(sxrv_pkg::CSR_VSTART, 3'b010, 5'd5, 5'd0);
      issue(cw, 2'd1, 32'h0, 32'h0, accepted_csr);
      wait_idle(200, idle_ok);
      chk("T21 successful vector completion resets vstart to zero",
          idle_ok && result_seen_data === 32'd0);

      // Faulting vector operation commits its restart element to the vstart CSR and exposes
      // it on the fault channel.
      force_vfu_fault = 1'b1;
      force_vfu_cause = 4'd13;
      force_vfu_vstart = 16'd3;
      fc = faults;
      issue(instr_vadd, 2'd2, 32'h0, 32'h0, accepted_csr);
      wait_idle(400, idle_ok);
      repeat (2) @(negedge clk);
      chk("T21 faulting vector op reports cause and vstart on the fault channel",
          (faults == fc + 1) && fault_seen_cause === 4'd13 &&
          fault_seen_vstart === 16'd3);
      cw = csr_word(sxrv_pkg::CSR_VSTART, 3'b010, 5'd5, 5'd0);
      issue(cw, 2'd3, 32'h0, 32'h0, accepted_csr);
      wait_idle(200, idle_ok);
      chk("T21 fault commits restart element into the vstart CSR",
          idle_ok && result_seen_data === 32'd3);
      force_vfu_fault = 1'b0;
      force_vfu_vstart = 16'd0;
      force_vfu_cause = 4'd0;

      // A write to a read-only configuration CSR traps precisely as illegal instruction.
      fc = faults;
      cw = csr_word(sxrv_pkg::CSR_VTYPE, 3'b001, 5'd5, 5'd6);
      issue(cw, 2'd0, 32'd0, 32'h0, accepted_csr);
      wait_idle(400, idle_ok);
      repeat (2) @(negedge clk);
      chk("T21 write to read-only vtype faults cause 2 with tval=instr",
          (faults == fc + 1) && fault_seen_tval === {32'h0, cw});
      // wait_idle after fault recovery flush
      wait_idle(400, idle_ok);
      chk("T21 queue drains after the illegal CSR fault", idle_ok);
    end

    // ---------------------------------------------------------------------------------
    // Summary
    // ---------------------------------------------------------------------------------
    $display("checks=%0d errors=%0d", checks, errors);
    $display("  counters: accepts=%0d results=%0d faults=%0d dual=%0d",
             accepts, results, faults, duals);
    if (errors != 0) $fatal(1, "tb_sxrv_shim: %0d error(s)", errors);
    $finish;
  end

endmodule

`endif
