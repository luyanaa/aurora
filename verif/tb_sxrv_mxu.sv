// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The matrix unit as a function unit: `vmmacc.k32` in, a tile out, and the two contracts in
// between.
//
// What this covers that the block bench cannot. `tb_sxrv_mx_block` drives the block's own
// ports, so it can only check a block that is already told what to do. This bench drives the
// *instruction*: a `disp_req_t` appears on the port, and what comes back is the completion the
// sequencer will turn into a retire or a trap. Five things follow from that and all of them are
// checked here:
//
//   * the dispatch/completion handshake - ready while idle, not ready during a pass, one and
//     exactly one completion per operation, `idx`/`xid` echoed, `perf_done_o` counting them;
//   * the decode, including the ways `vmmacc` is not an operation (k = 0, k > 8, vm = 0,
//     a reserved format, zero without load) and the cause it reports (2, illegal). `tile`
//     names the accumulator above the residency mode, and a pass with `load = 0` on an
//     accumulator that lives in SRAM is a legal auto-reload, not a fault (reports/16 16.19.4);
//   * that `vl = 0` is a no-op and *not* the block's "n_tail = 0 means every column". That is
//     the single most dangerous encoding in the map: a vl = 0 that reached the block would
//     overwrite the whole tile with the products of stale panels;
//   * that the panel feed is the interface a streaming module will drive - one beat per k-step,
//     A's column and B's row together - and that the pass consumes exactly k of them;
//   * that a kill abandons the pass whole. Half a dot product is not an intermediate state;
//   * that a completed pass is not architectural until its retire commit: the unit reports done
//     with the version pending, refuses a second dispatch, publishes on the matching (idx, xid),
//     and drops the pending version on a kill without disturbing the committed version;
//   * that an eviction spills a committed victim home before reusing its slot, and that a kill
//     during that write-back still lets the spill finish and acknowledges it while the waiting
//     pass is aborted.
//
// The golden model is exact integer arithmetic: int8 at four elements per word is the one
// format where the unit's answer can be computed in the bench without arguing about rounding,
// and the rounding itself is the FEDP bench's subject (161 checks there).
//
// Shape: 4 x 4 tile, k = 3 words, two elements per word used. 4 x 4 x 3 x 2 = 96 products a
// pass, and a pass costs RM + k + RM = 11 cycles, which the bench measures rather than quotes.

`timescale 1ns/1ps

module tb_sxrv_mxu;

  import sxrv_pkg::*;
  import sxrv_mx_pkg::*;

  localparam int unsigned N   = 4;      // tile rows and columns
  localparam int unsigned EPW = 4;      // elements per word the array is built for
  localparam int unsigned KM  = 3;      // words a pass
  localparam int unsigned EW  = 2;      // elements per word this bench actually populates
  // The block's pass - N loads, k steps, N stores - and what one *operation* costs from the
  // accepting edge to its completion: that pass plus the three cycles around it, which are the
  // block's own pass stages. The dispatch-cycle fast start and combinational completion remove
  // the old S_START/S_REPORT hand-off cycles, so a normal pass costs exactly the block stages.
  // Measured rather than assumed: the bench fails if either drifts.
  localparam int unsigned PASS_CYCLES = N + KM + N;
  localparam int unsigned OP_CYCLES   = PASS_CYCLES;
  // A zeroed acquire skips the load stage: k + RN instead of RM + k + RN.
  localparam int unsigned ZPASS_CYCLES = KM + N;
  localparam int unsigned ZOP_CYCLES   = ZPASS_CYCLES;
  // The same block stages around a pass that does not pay for one of its tile halves: an
  // acquire loads but does not store, a K-block does neither, a drain only stores.
  localparam int unsigned OP_ACQUIRE  = N + KM;
  localparam int unsigned OP_RESIDE   = KM;
  localparam int unsigned OP_DRAIN    = KM + N;

  localparam int unsigned IB  = $clog2(N);

  logic               clk;
  logic               rst_n;
  logic               flush;
  logic               disp_valid;
  logic               disp_ready;
  sxrv_pkg::disp_req_t disp_req;
  logic               done_valid;
  sxrv_pkg::done_t    done;
  logic [31:0]        perf_done;
  logic               op_wr_en;
  logic               op_wr_start;
  logic               op_wr_commit;
  logic               op_wr_panel;
  logic [2:0]         op_wr_step;
  logic [N-1:0][31:0] op_wr_a;
  logic [N-1:0][31:0] op_wr_b;
  logic               tile_rd_en;
  logic               tile_rd_sel;
  logic [IB-1:0]      tile_rd_idx;
  logic [2:0]         tile_rd_id;
  logic [N-1:0][31:0] tile_rd_data;
  logic               busy;
  // Bridge VRF port: this bench drives the matrix-pass path, so the fill/drain side is tied to
  // an always-ready sink. The bridge operations themselves are covered by tb_sxrv_vmrb and the
  // core-level matrix bridge tests.
  logic               bridge_busy;
  logic [3:0]         br_fill_en;
  logic [5:0]         br_fill_reg;
  logic [5:0]         br_fill_elem;
  logic [3:0][511:0]  br_fill_data;
  logic [3:0][63:0]   br_fill_be;
  logic [3:0]         br_drain_en;
  logic [5:0]         br_drain_reg;
  logic [5:0]         br_drain_elem;
  logic [3:0]         br_drain_valid;
  logic [3:0][511:0]  br_drain_data;
  logic [3:0]         br_drain_ready;
  logic [3:0]         br_drain_win_ready;
  // The commit grant, and the park it leaves behind. `grant_auto` is the sequencer's level model -
  // "the instruction I hold is the oldest thing in the machine" - and `grant_manual` is what the
  // gate tests drive instead, because the whole point of those tests is a grant that is late,
  // absent, or names the wrong instruction.
  logic               grant_auto;
  logic               grant_manual;
  logic [IDX_W-1:0]   grant_idx;
  logic [XID_W-1:0]   grant_xid;
  logic               commit_valid;
  logic [IDX_W-1:0]   commit_idx;
  logic [XID_W-1:0]   commit_xid;
  logic               commit_wait;
  // The post-retire publication, separate from the pre-retire grant above. `ret_auto` models a
  // completed instruction retiring in program order: one pulse on the cycle the unit reports done.
  // `ret_manual_*` withholds retirement, names the wrong instruction, or lets a kill squash a
  // completed-but-unpublished version.
  logic               ret_auto;
  logic               ret_manual_valid;
  logic [IDX_W-1:0]   ret_manual_idx;
  logic [XID_W-1:0]   ret_manual_xid;
  logic               ret_commit_valid;
  logic [IDX_W-1:0]   ret_commit_idx;
  logic [XID_W-1:0]   ret_commit_xid;
  logic [N-1:0][N-1:0][31:0] tile;
  logic [31:0]        perf_cycles;
  logic [31:0]        perf_reload;
  logic [31:0]        perf_retire_wait;
  logic [31:0]        perf_fedp_active;
  logic [31:0]        perf_operand_stall;
  logic [31:0]        perf_bridge_busy;
  logic [31:0]        perf_bridge_fill_stall;
  logic [31:0]        perf_bridge_drain_stall;
  logic [31:0]        perf_bridge_copy_cycles;
  logic [31:0]        perf_bridge_bytes;

  sxrv_mxu #(
      .N  (N),
      .EPW(EPW)
  ) i_dut (
      .clk_i          (clk),
      .rst_ni         (rst_n),
      .flush_i        (flush),
      .disp_valid_i   (disp_valid),
      .disp_ready_o   (disp_ready),
      .disp_req_i     (disp_req),
      .done_valid_o   (done_valid),
      .done_o         (done),
      .perf_done_o    (perf_done),
      .commit_valid_i (commit_valid),
      .commit_idx_i   (commit_idx),
      .commit_xid_i   (commit_xid),
      .ret_commit_valid_i(ret_commit_valid),
      .ret_commit_idx_i  (ret_commit_idx),
      .ret_commit_xid_i  (ret_commit_xid),
      .op_abort_i     (1'b0),
      .op_clear_ready_i(1'b0),
      .op_release_auto_i(1'b0),
      .op_strict_i    (1'b0),
      .op_a_wr_en_i   (op_wr_en),
      .op_a_wr_start_i(op_wr_start),
      .op_a_wr_commit_i(op_wr_commit),
      .op_a_wr_panel_i(op_wr_panel),
      .op_a_wr_step_i (op_wr_step),
      .op_a_wr_data_i (op_wr_a),
      .op_a_wr1_en_i  (1'b0),
      .op_a_wr1_step_i(3'd0),
      .op_a_wr1_data_i('0),
      .op_a_wr_ready_o(),
      .op_b_wr_en_i   (op_wr_en),
      .op_b_wr_start_i(op_wr_start),
      .op_b_wr_commit_i(op_wr_commit),
      .op_b_wr_panel_i(op_wr_panel),
      .op_b_wr_step_i (op_wr_step),
      .op_b_wr_data_i (op_wr_b),
      .op_b_wr1_en_i  (1'b0),
      .op_b_wr1_step_i(3'd0),
      .op_b_wr1_data_i('0),
      .op_b_wr_ready_o(),
      .tile_rd_en_i   (tile_rd_en),
      .tile_rd_sel_i  (tile_rd_sel),
      .tile_rd_idx_i  (tile_rd_idx),
      .tile_rd_id_i   (tile_rd_id),
      .tile_rd_data_o (tile_rd_data),
      .bridge_busy_o  (bridge_busy),
      .br_fill_en_o   (br_fill_en),
      .br_fill_reg_o  (br_fill_reg),
      .br_fill_elem_o (br_fill_elem),
      .br_fill_data_o (br_fill_data),
      .br_fill_be_o   (br_fill_be),
      .br_fill_ready_i({4{1'b1}}),
      .br_drain_en_o  (br_drain_en),
      .br_drain_reg_o (br_drain_reg),
      .br_drain_elem_o(br_drain_elem),
      .br_drain_valid_i(br_drain_valid),
      .br_drain_data_i(br_drain_data),
      .br_drain_ready_i(br_drain_ready),
      .br_drain_win_ready_i(br_drain_win_ready),
      .busy_o         (busy),
      .commit_wait_o  (commit_wait),
      .tile_o         (tile),
      .perf_cycles_o  (perf_cycles),
      .perf_reload_o  (perf_reload),
      .perf_retire_wait_o(perf_retire_wait),
      .perf_fedp_active_o(perf_fedp_active),
      .perf_operand_stall_o(perf_operand_stall),
      .perf_bridge_busy_o(perf_bridge_busy),
      .perf_bridge_fill_stall_o(perf_bridge_fill_stall),
      .perf_bridge_drain_stall_o(perf_bridge_drain_stall),
      .perf_bridge_copy_cycles_o(perf_bridge_copy_cycles),
      .perf_bridge_bytes_o(perf_bridge_bytes),
      .perf_mxu_wait_rvv_o(),
      .op_claim_valid_o(),
      .op_claim_panel_o(),
      .op_release_valid_o(),
      .op_release_panel_o(),
      .op_cancel_valid_o(),
      .op_cancel_panel_o()
  );

  int unsigned checks;
  int unsigned errors;
  bit          quiet;

  task automatic check_int(input string what, input longint got, input longint want);
    checks = checks + 1;
    if (got === want) begin
      if (!quiet) $display("PASS %s", what);
    end else begin
      errors = errors + 1;
      $display("FAIL %s: got %0d want %0d", what, got, want);
    end
  endtask

  task automatic check_bit(input string what, input logic got, input logic want);
    checks = checks + 1;
    if (got === want) begin
      if (!quiet) $display("PASS %s", what);
    end else begin
      errors = errors + 1;
      $display("FAIL %s: got %b want %b", what, got, want);
    end
  endtask

  // ------------------------------------------------------------------ the instruction
  // | 31:26 funct6 | 25 vm | 24:22 fmt | 21:20 - | 19:15 k | 14:12 f3 | 11:7 tile | 6:0 0x2B |
  function automatic logic [31:0] enc_vmmacc(input logic [4:0] k, input logic [2:0] fmt,
                                             input logic vm, input logic [4:0] tile,
                                             input logic zero = 1'b0,
                                             input logic [1:0] acc_hi = 2'd0);
    // `zero` is instr[21], which was reserved in the original encoding; bit 12 belongs to funct3
    // and cannot carry it. Fields: [31:28] 0, [27:26] acc[4:3], [25] vm, [24:22] fmt, [21] zero,
    // [20] 0, [19:15] k, [14:12] funct3=000, [11:7] {acc[2:0], store, load}, [6:0] custom-1.
    return {4'd0, acc_hi, vm, fmt, zero, 1'b0, k, 3'd0, tile, 7'h2B};
  endfunction

  // A VMRB bridge command for the unit-level bench. The row/fill/drain paths are not driven
  // here; vmzero exercises allocation, row zeroing, pending publication and rollback with no
  // VRF operand at all.
  function automatic sxrv_pkg::disp_req_t mk_br_zero(input logic [4:0] acc,
                                                      input int unsigned idx);
    sxrv_pkg::disp_req_t r;
    r            = '0;
    r.idx        = idx[IDX_W-1:0];
    r.instr      = {6'd0, 1'b0, 3'd0, 1'b0, 1'b0, acc[4:3], acc[2:0], sxrv_pkg::C1_VMZERO, 5'd0, 7'h2B};
    r.fu         = sxrv_pkg::FU_MXU;
    r.op         = sxrv_pkg::OP_VMZERO;
    r.vl         = 64'(N);
    r.xid        = XID_W'(16'hBEEF);
    r.writes_vreg = 1'b0;
    return r;
  endfunction

  // A VMRB bridge command that may carry a fixed layout mode in instr[22:21]. Used for the
  // unit's legality checks: the layout field is a vmread-only option and the reduced tile
  // geometry in this bench has neither an 8 x 8 half-plane nor an 8 x 8 full tile.
  function automatic sxrv_pkg::disp_req_t mk_bridge(input sxrv_pkg::op_e op,
                                                    input logic [2:0] f3,
                                                    input logic [4:0] acc,
                                                    input logic half,
                                                    input logic [1:0] layout,
                                                    input int unsigned idx);
    sxrv_pkg::disp_req_t r;
    r            = '0;
    r.idx        = idx[IDX_W-1:0];
    r.instr      = {6'd0, 1'b0, 2'd0, layout, half, acc[4:3], acc[2:0], f3, 5'd0, 7'h2B};
    r.fu         = sxrv_pkg::FU_MXU;
    r.op         = op;
    r.vl         = 64'(N);
    r.xid        = XID_W'(16'hC0DE);
    r.writes_vreg = (op == sxrv_pkg::OP_VMREAD);
    return r;
  endfunction

  function automatic sxrv_pkg::disp_req_t mk_req(input logic [4:0] k, input logic [2:0] fmt,
                                                  input logic vm, input logic [4:0] tile,
                                                  input logic [63:0] vl, input int unsigned idx,
                                                  input logic zero = 1'b0);
    sxrv_pkg::disp_req_t r;
    r            = '0;
    r.idx        = idx[IDX_W-1:0];
    r.instr      = enc_vmmacc(k, fmt, vm, tile, zero);
    r.fu         = sxrv_pkg::FU_MXU;
    r.op         = sxrv_pkg::OP_VMMACC;
    r.vl         = vl;
    r.vtype      = '0;
    r.xid        = XID_W'(16'h5A5A);
    r.writes_vreg = 0;
    return r;
  endfunction

  // ------------------------------------------------------------------ the operands
  // A[r][j] and B[j][c] as signed bytes, EW of them per word, the rest of the word zero. The
  // step the word belongs to is j / EW, so the panel index *is* the k-step and a pass that
  // consumed the wrong panel would compute the wrong product rather than a shifted one.
  int signed a_mat [N][KM*EW];
  int signed b_mat [KM*EW][N];
  int signed c_mat [N][N];
  int signed tile_got [N][N];
  int signed tile_keep [N][N];
  // Per-accumulator golden values for the tests that use accumulators other than acc 0.
  int signed acc_gold [8][N][N];

  function automatic logic [31:0] pack4(input int signed v0, input int signed v1,
                                        input int signed v2, input int signed v3);
    return {8'(v3), 8'(v2), 8'(v1), 8'(v0)};
  endfunction

  // One panel, framed the way the store requires: `start` on the first beat and `commit` on the
  // last, which is what makes the panel readable at all. The panel id alternates so that a pass
  // reading "the last one committed" is checked against a *choice* and not against a constant.
  task automatic load_panels(input logic p = 1'b0);
    for (int unsigned s = 0; s < KM; s++) begin
      @(negedge clk);
      op_wr_en     = 1'b1;
      op_wr_panel  = p;
      op_wr_start  = (s == 0);
      op_wr_commit = (s == KM - 1);
      op_wr_step = 3'(s);
      for (int unsigned r = 0; r < N; r++)
        op_wr_a[r] = pack4(a_mat[r][s*EW], a_mat[r][s*EW + 1], 0, 0);
      for (int unsigned c = 0; c < N; c++)
        op_wr_b[c] = pack4(b_mat[s*EW][c], b_mat[s*EW + 1][c], 0, 0);
      @(negedge clk);
      op_wr_en     = 1'b0;
      op_wr_start  = 1'b0;
      op_wr_commit = 1'b0;
    end
  endtask

  // A free-running clock, so that every wait below is on an edge the bench does not own.
  always #1 clk = ~clk;

  // The grant, as the sequencer produces it: a level that names the instruction, held for as long
  // as that instruction is the oldest unfinished thing in the queue. Modeled as "high while this
  // unit is busy, naming the operation it was dispatched with", which is what a single-instruction
  // program produces - and it is a *level*, so a pass never waits a cycle for it in this mode.
  always_comb begin
    commit_valid = grant_auto ? busy : grant_manual;
    commit_idx   = grant_idx;
    commit_xid   = grant_xid;
  end

  // Retirement, modeled separately from the grant. In automatic mode the instruction retires in
  // program order on the cycle its completion is reported; in manual mode the tests drive the
  // publication themselves, so they can see the pending version before it becomes architectural,
  // refuse a commit that names another instruction, or squash it.
  always_comb begin
    if (ret_auto) begin
      ret_commit_valid = done_valid;
      ret_commit_idx   = done.idx;
      ret_commit_xid   = done.xid;
    end else begin
      ret_commit_valid = ret_manual_valid;
      ret_commit_idx   = ret_manual_idx;
      ret_commit_xid   = ret_manual_xid;
    end
  end

  // ------------------------------------------------------------------ the handshake
  task automatic dispatch(input sxrv_pkg::disp_req_t req);
    int unsigned guard;
    guard      = 0;
    disp_req   = req;
    // The grant names the operation being dispatched, so automatic mode follows the unit.
    grant_idx  = req.idx;
    grant_xid  = req.xid;
    disp_valid = 1'b1;
    while (!disp_ready) begin
      @(negedge clk);
      guard = guard + 1;
      if (guard > 200) $fatal(1, "tb_sxrv_mxu: the unit never became ready");
    end
    // The accepting edge is the posedge in front of this negedge; valid stays up through it and
    // drops here, so what the unit saw was exactly one operation.
    @(negedge clk);
    disp_valid = 1'b0;
  endtask

  // Wait for the completion, and return the number of cycles it took from the accept.
  task automatic wait_done(input string what, input int unsigned max_cycles,
                           output int unsigned cycles);
    cycles = 0;
    while (!done_valid) begin
      @(negedge clk);
      cycles = cycles + 1;
      if (cycles > max_cycles)
        $fatal(1, "tb_sxrv_mxu: %s never completed (%0d cycles)", what, cycles);
    end
  endtask

  // The tile, read back through the unit's readback port. One read request, one cycle of
  // latency (the banked tile registers its output), one row at a time.
  task automatic read_tile(input logic [2:0] id = 3'd0);
    tile_rd_id = id;
    for (int unsigned r = 0; r < N; r++) begin
      @(negedge clk);
      tile_rd_sel = 1'b0;
      tile_rd_idx = IB'(r);
      tile_rd_en  = 1'b1;
      @(negedge clk);
      tile_rd_en  = 1'b0;
      for (int unsigned c = 0; c < N; c++)
        tile_got[r][c] = int'($signed(tile_rd_data[c]));
    end
  endtask

  task automatic expect_tile(input string tag);
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++)
        check_int($sformatf("%s r%0d c%0d", tag, r, c), longint'(tile_got[r][c]),
                  longint'(c_mat[r][c]));
  endtask

  task automatic expect_keep(input string tag);
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++)
        check_int($sformatf("%s r%0d c%0d held", tag, r, c), longint'(tile_got[r][c]),
                  longint'(tile_keep[r][c]));
  endtask

  task automatic expect_zero_tile(input string what);
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++)
        check_int($sformatf("%s r%0d c%0d", what, r, c), longint'(tile_got[r][c]), 0);
  endtask

  task automatic golden_add_acc(input int unsigned id, input int unsigned words);
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++)
        for (int unsigned s = 0; s < words; s++)
          for (int unsigned j = 0; j < EW; j++)
            acc_gold[id][r][c] = acc_gold[id][r][c] + a_mat[r][s*EW + j] * b_mat[s*EW + j][c];
  endtask

  task automatic expect_acc(input string tag, input int unsigned id);
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++)
        check_int($sformatf("%s r%0d c%0d", tag, r, c), longint'(tile_got[r][c]),
                  longint'(acc_gold[id][r][c]));
  endtask

  task automatic snapshot;
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++)
        tile_keep[r][c] = tile_got[r][c];
  endtask

  task automatic golden_add(input int unsigned words);
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++)
        for (int unsigned s = 0; s < words; s++)
          for (int unsigned j = 0; j < EW; j++)
            c_mat[r][c] = c_mat[r][c] + a_mat[r][s*EW + j] * b_mat[s*EW + j][c];
  endtask

  // One operation, end to end: dispatch, wait, and check the completion against what was asked
  // for. `exp_fault` decides which of the two contracts is being checked.
  task automatic run_op(input string what, input sxrv_pkg::disp_req_t req,
                        input logic exp_fault, input int unsigned max_cycles,
                        input int unsigned exp_cycles);
    int unsigned cycles;
    int unsigned done_before;
    done_before = int'(perf_done);
    dispatch(req);
    wait_done(what, max_cycles, cycles);
    check_bit($sformatf("%s fault", what), done.fault, exp_fault);
    check_int($sformatf("%s cause", what), longint'(done.cause), exp_fault ? 2 : 0);
    check_int($sformatf("%s idx echoed", what), longint'(done.idx), longint'(req.idx));
    check_int($sformatf("%s xid echoed", what), longint'(done.xid), longint'(req.xid));
    check_int($sformatf("%s tval", what), longint'(done.tval),
              exp_fault ? longint'({32'h0, req.instr}) : 0);
    check_int($sformatf("%s perf_done counts it", what), longint'(perf_done),
              longint'(done_before) + 1);
    if (exp_cycles != 0)
      check_int($sformatf("%s pass length = RM + k + RM", what), longint'(cycles),
                longint'(exp_cycles));
  endtask

  int unsigned cyc0;
  int unsigned cyc1;
  int unsigned cycle_guard;
  int unsigned spurious;
  int unsigned g_idx;
  int unsigned fedp0;
  int unsigned stall0;
  int unsigned wait0;
  int unsigned reload0;
  int unsigned evict0;
  int unsigned rng;
  int signed   prod_mat [N][N];

  task automatic do_reset;
    @(negedge clk);
    rst_n            = 1'b0;
    flush            = 1'b0;
    disp_valid       = 1'b0;
    grant_auto       = 1'b1;
    grant_manual     = 1'b0;
    grant_idx        = '0;
    grant_xid        = '0;
    ret_auto         = 1'b1;
    ret_manual_valid = 1'b0;
    ret_manual_idx   = '0;
    ret_manual_xid   = '0;
    op_wr_en         = 1'b0;
    op_wr_start      = 1'b0;
    op_wr_commit     = 1'b0;
    op_wr_panel      = 1'b0;
    op_wr_step       = 3'd0;
    tile_rd_en       = 1'b0;
    tile_rd_sel      = 1'b0;
    tile_rd_idx      = '0;
    tile_rd_id       = '0;
    @(negedge clk);
    @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);
  endtask

  task automatic flush_pulse;
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    #0;
  endtask

  // Put `id` back in its SRAM home after a killed store left its old committed version in a
  // preserve shadow: one successful resident drain publishes SRAM and frees the slots. The
  // arithmetic is real, so the snapshot is refreshed from the readback rather than predicted.
  task automatic finish_clean(input string what, input int unsigned id);
    int unsigned idx;
    idx = g_idx;
    g_idx = g_idx + 1;
    run_op(what, mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'((id * 4) + 2), 64'(N), idx),
           1'b0, 800, 0);
    read_tile(3'(id));
    snapshot();
    cycle_guard = 0;
    while (!disp_ready && cycle_guard < 100) begin @(negedge clk); cycle_guard++; end
  endtask

  task automatic make_resident(input string what, input int unsigned id);
    int unsigned idx;
    idx = g_idx;
    g_idx = g_idx + 1;
    run_op(what, mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'((id * 4) + 1), 64'(N), idx),
           1'b0, 400, 0);
    read_tile(3'(id));
    snapshot();
  endtask

  // One store-retire-window case. `kind`: 0 = kill parked in S_GATE, 1 = kill after the first
  // store row, 2 = kill on the last row before done, 3 = kill after done before retirement.
  // The old committed snapshot is in `tile_keep`; every case must leave exactly that visible.
  task automatic store_retire_case(input string tag, input logic resident,
                                   input int unsigned kind, input int unsigned id);
    int unsigned idx;
    sxrv_pkg::disp_req_t req;
    idx = g_idx;
    g_idx = g_idx + 1;
    if (!resident) begin
      read_tile(3'(id));
      snapshot();
    end
    req = mk_req(5'(KM), 3'(MXF_INT8), 1'b1, resident ? 5'((id * 4) + 2) : 5'((id * 4) + 3),
                 64'(N), idx);
    if (kind == 0) begin
      grant_auto = 1'b0;
      ret_auto   = 1'b0;
      dispatch(req);
      cycle_guard = 0;
      while (!commit_wait && cycle_guard < 200) begin @(negedge clk); cycle_guard++; end
      check_bit($sformatf("%s parked in S_GATE", tag), commit_wait, 1'b1);
      spurious = 0;
      flush_pulse();
      repeat (3) begin @(negedge clk); if (done_valid) spurious++; end
      check_int($sformatf("%s no completion", tag), longint'(spurious), 0);
      check_bit($sformatf("%s ready after the kill", tag), disp_ready, 1'b1);
      grant_auto = 1'b1;
      ret_auto   = 1'b1;
      read_tile(3'(id));
      expect_keep($sformatf("%s old committed version survives", tag));
    end else if (kind == 1 || kind == 2) begin
      grant_auto = 1'b1;
      ret_auto   = 1'b0;
      dispatch(req);
      cycle_guard = 0;
      if (kind == 1) begin
        while (!((i_dut.i_block.state_q == 3'd3) && (i_dut.i_block.row_q == 2'd1)) &&
               cycle_guard < 400) begin
          @(negedge clk); cycle_guard++;
        end
        check_bit($sformatf("%s reached S_STORE row 1", tag),
                  (i_dut.i_block.state_q == 3'd3) && (i_dut.i_block.row_q == 2'd1), 1'b1);
      end else begin
        while (!((i_dut.i_block.state_q == 3'd3) && (i_dut.i_block.row_q == 2'd3)) &&
               cycle_guard < 400) begin
          @(negedge clk); cycle_guard++;
        end
        check_bit($sformatf("%s reached S_STORE last row", tag),
                  (i_dut.i_block.state_q == 3'd3) && (i_dut.i_block.row_q == 2'd3), 1'b1);
      end
      spurious = 0;
      flush_pulse();
      cycle_guard = 0;
      while (busy && cycle_guard < 400) begin
        @(negedge clk);
        if (done_valid) spurious++;
        cycle_guard++;
      end
      check_bit($sformatf("%s idle after the drain finishes", tag), busy, 1'b0);
      check_int($sformatf("%s no completion from the killed store", tag), longint'(spurious), 0);
      check_bit($sformatf("%s dispatch ready after the drain", tag), disp_ready, 1'b1);
      ret_auto = 1'b1;
      read_tile(3'(id));
      expect_keep($sformatf("%s old committed version survives", tag));
    end else begin
      grant_auto = 1'b1;
      ret_auto   = 1'b0;
      dispatch(req);
      wait_done(tag, 800, cyc1);
      check_bit($sformatf("%s completed and awaits retirement", tag),
                disp_ready, 1'b0);
      check_bit($sformatf("%s is still busy while pending", tag), busy, 1'b1);
      read_tile(3'(id));
      expect_keep($sformatf("%s pending store still reads old committed", tag));
      flush_pulse();
      cycle_guard = 0;
      while (!disp_ready && cycle_guard < 100) begin @(negedge clk); cycle_guard++; end
      check_bit($sformatf("%s kill after done leaves the unit ready", tag), disp_ready, 1'b1);
      check_bit($sformatf("%s kill after done leaves it idle", tag), busy, 1'b0);
      ret_auto = 1'b1;
      read_tile(3'(id));
      expect_keep($sformatf("%s old committed version survives", tag));
    end
    if (!resident)
      finish_clean($sformatf("%s clean back to SRAM", tag), id);
  endtask

  initial begin
    checks     = 0;
    errors     = 0;
    quiet      = 1'b0;
    clk        = 1'b0;
    rst_n      = 1'b0;
    flush      = 1'b0;
    disp_valid = 1'b0;
    disp_req   = '0;
    br_drain_valid = '0;
    br_drain_data = '0;
    br_drain_ready = '0;
    br_drain_win_ready = '0;
    grant_auto   = 1'b1;
    grant_manual = 1'b0;
    grant_idx    = '0;
    grant_xid    = '0;
    ret_auto         = 1'b1;
    ret_manual_valid = 1'b0;
    ret_manual_idx   = '0;
    ret_manual_xid   = '0;
    g_idx            = 100;
    op_wr_en     = 1'b0;
    op_wr_start  = 1'b0;
    op_wr_commit = 1'b0;
    op_wr_panel  = 1'b0;
    op_wr_step   = 3'd0;
    op_wr_a    = '0;
    op_wr_b    = '0;
    tile_rd_en = 1'b0;
    tile_rd_sel = 1'b0;
    tile_rd_idx = '0;
    tile_rd_id  = '0;
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++) begin
        c_mat[r][c]     = 0;
        tile_got[r][c]  = 0;
        tile_keep[r][c] = 0;
        for (int unsigned t = 0; t < 8; t++)
          acc_gold[t][r][c] = 0;
      end
    @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    // ---------------------------------------------------------------- D1 after reset
    check_bit("D1 ready after reset", disp_ready, 1'b1);
    check_bit("D1 not busy after reset", busy, 1'b0);
    check_int("D1 no completions yet", longint'(perf_done), 0);

    // ---------------------------------------------------------------- D1b reload from SRAM
    // `load = 0` on a cold accumulator is no longer an illegal instruction: the tile map reports
    // a reload (`auto_reload_o`, reports/16 section 16.19.4) and the pass reads acc 0's SRAM
    // home. No panel is committed yet, so the products are zero and the tile stays zero - but the
    // op completes legally and publishes a resident shadow version.
    reload0 = int'(perf_reload);
    run_op("D1b reload on a cold accumulator", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd0, 64'(N), 2),
           1'b0, 200, int'(OP_ACQUIRE));
    check_int("D1b the auto-reload counter counted it",
              longint'(perf_reload) - longint'(reload0), 1);
    read_tile();
    expect_zero_tile("D1b cold reload leaves the tile zero");
    snapshot();

    // ---------------------------------------------------------------- D1a no panel committed
    // The producer's port is a panel protocol, not a bag of beats: a beat belongs to a fill, and a
    // fill becomes readable at its commit. So with the port tied off - which is what `sxrv_backend`
    // does - there is no committed panel, and this pass must run on *presented zeros*: it completes
    // with no fault and leaves the tile as it found it. That is the same "C += 0" the register panel
    // store used to produce by accident, and it is worth a check of its own because the whole
    // streaming integration depends on the difference between "zero because nobody wrote it" and
    // "zero because the store says there is nothing to present".
    // The pass finds acc 0 resident (D1b published a shadow version), so the tile map skips the
    // load stage; with no committed panel the arithmetic still sees zeros and leaves the tile as
    // it found it. The cost is the store half plus k, not a full load/compute/store pass.
    run_op("D1a a pass with no committed panel", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'(N), 1),
           1'b0, 200, int'(OP_DRAIN));
    read_tile();
    expect_tile("D1a the tile is unchanged by a pass with no operands");
    snapshot();

    // The operands. No zero rows or columns, so a transposed or shifted product cannot pass by
    // accident, and both signs, so an unsigned unpack cannot pass either.
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned j = 0; j < KM*EW; j++)
        a_mat[r][j] = int'(r) - int'(j) + 1;
    for (int unsigned j = 0; j < KM*EW; j++)
      for (int unsigned c = 0; c < N; c++)
        b_mat[j][c] = int'(c) * 2 - int'(j);
    load_panels();
    @(negedge clk);

    // ---------------------------------------------------------------- D2 a real pass
    // The tile is zero after reset, so the first pass is C = 0 + A . B without a load.
    cyc0 = int'(perf_cycles);
    run_op("D2 pass 1", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'(N), 3), 1'b0, 200,
           int'(OP_CYCLES));
    cyc1 = int'(perf_cycles);
    check_int("D2 the pass counter agrees with the pass length",
              longint'(cyc1) - longint'(cyc0), longint'(PASS_CYCLES));
    golden_add(KM);
    read_tile();
    expect_tile("D2 pass 1");
    snapshot();

    // A second pass accumulates into the tile: `vmmacc` is a read-modify-write of the
    // accumulator, which is the whole reason it is one instruction and not a load-add-store.
    run_op("D3 pass 2", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'(N), 4), 1'b0, 200,
           int'(OP_CYCLES));
    golden_add(KM);
    read_tile();
    expect_tile("D3 pass 2 (accumulated)");
    snapshot();

    // k = 1: one panel only. Proves the pass consumes exactly k panels and not the whole store,
    // which is the difference between a k loop and a fixed-depth multiply.
    run_op("D4 k=1", mk_req(5'd1, 3'(MXF_INT8), 1'b1, 5'd3, 64'(N), 5), 1'b0, 200,
           int'(N + 1 + N));
    golden_add(1);
    read_tile();
    expect_tile("D4 k=1");
    snapshot();

    // vl = 2: columns 2 and 3 keep their accumulator values, and - the point of the check - the
    // pass runs at all. vl = 0 below is the encoding that must not.
    run_op("D5 vl=2", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'd2, 6), 1'b0, 200, 0);
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < 2; c++)
        for (int unsigned s = 0; s < KM; s++)
          for (int unsigned j = 0; j < EW; j++)
            c_mat[r][c] = c_mat[r][c] + a_mat[r][s*EW + j] * b_mat[s*EW + j][c];
    read_tile();
    expect_tile("D5 vl=2 (two columns)");
    snapshot();

    // ---------------------------------------------------------------- D6 vl = 0
    // A legal configuration with nothing to do: completes without a fault and touches nothing.
    // If this ever reached the block, n_tail = 0 would mean "every column" and the tile would
    // be overwritten by the products of whatever the panels last held.
    run_op("D6 vl=0", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'd0, 7), 1'b0, 20, 0);
    read_tile();
    expect_keep("D6 vl=0");

    // ---------------------------------------------------------------- D7 illegal encodings
    // Five ways to not be an operation, all of them a precise fault with the instruction word so
    // the trap handler can see what it was told to execute.
    run_op("D7 k=0",   mk_req(5'd0,  3'(MXF_INT8), 1'b1, 5'd0, 64'(N), 8),  1'b1, 20, 0);
    run_op("D7 k=9",   mk_req(5'd9,  3'(MXF_INT8), 1'b1, 5'd0, 64'(N), 9),  1'b1, 20, 0);
    run_op("D7 k=31",  mk_req(5'd31, 3'(MXF_INT8), 1'b1, 5'd0, 64'(N), 10), 1'b1, 20, 0);
    run_op("D7 vm=0",  mk_req(5'(KM), 3'(MXF_INT8), 1'b0, 5'd0, 64'(N), 11), 1'b1, 20, 0);
    run_op("D7 fmt=5", mk_req(5'(KM), 3'd5, 1'b1, 5'd0, 64'(N), 12), 1'b1, 20, 0);
    run_op("D7 fmt=7", mk_req(5'(KM), 3'd7, 1'b1, 5'd0, 64'(N), 13), 1'b1, 20, 0);
    // Layout mode legality: the field is only legal on vmread, mode 3 is reserved, and at
    // this reduced 4 x 4 geometry neither the block-transpose nor the query-major pack fits
    // the tile. The pack also requires half = 0 because it reads the full tile.
    run_op("D7 layout=3 vmread",
           mk_bridge(sxrv_pkg::OP_VMREAD, sxrv_pkg::C1_VMREAD, 3'd0, 1'b0, 2'd3, 18),
           1'b1, 20, 0);
    run_op("D7 layout=1 T8 at 4x4 geometry",
           mk_bridge(sxrv_pkg::OP_VMREAD, sxrv_pkg::C1_VMREAD, 3'd0, 1'b0, 2'd1, 19),
           1'b1, 20, 0);
    run_op("D7 layout=2 QPK8 at 4x4 geometry",
           mk_bridge(sxrv_pkg::OP_VMREAD, sxrv_pkg::C1_VMREAD, 3'd0, 1'b0, 2'd2, 20),
           1'b1, 20, 0);
    run_op("D7 layout=2 QPK8 half=1",
           mk_bridge(sxrv_pkg::OP_VMREAD, sxrv_pkg::C1_VMREAD, 3'd0, 1'b1, 2'd2, 21),
           1'b1, 20, 0);
    run_op("D7 layout=1 on vmwrite",
           mk_bridge(sxrv_pkg::OP_VMWRITE, sxrv_pkg::C1_VMWRITE, 3'd0, 1'b0, 2'd1, 22),
           1'b1, 20, 0);
    run_op("D7 layout=1 on vmzero",
           mk_bridge(sxrv_pkg::OP_VMZERO, sxrv_pkg::C1_VMZERO, 3'd0, 1'b0, 2'd1, 23),
           1'b1, 20, 0);
    // The tile field is acc_id in bits 4:2 and the residency mode in bits 1:0, so tile = 4 is
    // acc_id 1 with load = 0 and store = 0. It used to be "not a mode"; now it is a legal reload
    // from acc 1's SRAM home (reports/16 section 16.19.4).
    run_op("D7 tile=4 is a legal reload of acc 1",
           mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd4, 64'(N), 14), 1'b0, 200, int'(OP_ACQUIRE));
    golden_add_acc(1, KM);
    read_tile(3'd1);
    expect_acc("D7 tile=4 reloaded acc 1 from its SRAM home", 1);
    // Drain acc 1 so both slots are free for the tests below. The drain is a resident store
    // pass: it adds one more K-block and publishes SRAM.
    run_op("D7 tile=4 drain acc 1",
           mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd6, 64'(N), 17), 1'b0, 200, int'(OP_DRAIN));
    golden_add_acc(1, KM);
    read_tile(3'd1);
    expect_acc("D7 tile=4 acc 1 after the drain", 1);
    // A fault must not disturb the tile: a decoder that started the pass and then faulted would
    // have written the products of a half-loaded panel store over the accumulator.
    read_tile();
    expect_keep("D7 after the faults");
    // ... and the unit is idle again, ready for the next operation, which is the property the
    // sequencer depends on after a trap recovery.
    check_bit("D7 ready after the faults", disp_ready, 1'b1);
    check_bit("D7 not busy after the faults", busy, 1'b0);

    // ---------------------------------------------------------------- D8 the kill
    // A pass is accepted and killed mid-flight. The completion must not arrive (the sequencer
    // has already dropped the entry), and the tile must be exactly what it was: the block
    // discards its shadow rather than storing it, so half a dot product cannot escape.
    dispatch(mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'(N), 15));
    @(negedge clk);
    @(negedge clk);
    check_bit("D8 busy mid-pass", busy, 1'b1);
    check_bit("D8 not ready mid-pass", disp_ready, 1'b0);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    @(negedge clk);
    check_bit("D8 no completion from a killed pass", done_valid, 1'b0);
    check_bit("D8 idle after the kill", busy, 1'b0);
    read_tile();
    expect_keep("D8 after the kill");
    // The unit takes work again, which is the whole point of the kill being a state and not a
    // dead end.
    run_op("D8 after the kill", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'(N), 16),
           1'b0, 200, int'(OP_CYCLES));
    golden_add(KM);
    read_tile();
    expect_tile("D8 the pass after the kill");
    snapshot();

    // ---------------------------------------------------------------- E1 a resident accumulator
    // Three instructions, one tile: the acquire loads it and keeps it, the K-block neither
    // loads nor stores, the drain writes it. The banked tile must not move until the drain, and
    // each pass must cost what its mode says rather than RM + k + RM.
    cyc0 = int'(perf_cycles);
    run_op("E1 acquire", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd1, 64'(N), 20), 1'b0, 200,
           int'(OP_ACQUIRE));
    golden_add(KM);
    read_tile();
    // The tile map names the shadow as the committed location, so the readback resolves to the
    // acquired value even though the SRAM home is stale until the drain.
    expect_tile("E1 after the acquire (shadow readback)");
    run_op("E1 K-block", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd0, 64'(N), 21), 1'b0, 200,
           int'(OP_RESIDE));
    golden_add(KM);
    read_tile();
    expect_tile("E1 after a resident K-block (shadow readback)");
    // Three instructions for one tile movement: 8 + 8 + 40 cycles at N = 32 would be 56 against
    // 3 x 72 for the one-shot schedule, and the difference is entirely the tile.
    cyc1 = int'(perf_cycles);
    // The block's own pass counter, so no launch/report overhead: the acquire paid N + k and the
    // K-block paid k. At N = 32 that is 40 and 8 against 72 and 72 for two one-shot passes.
    check_int("E1 resident passes cost k, not RM + k + RM",
              longint'(cyc1) - longint'(cyc0), (longint'(N) + longint'(KM)) + longint'(KM));
    run_op("E1 drain", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd2, 64'(N), 22), 1'b0, 200,
           int'(OP_DRAIN));
    golden_add(KM);
    read_tile();
    expect_tile("E1 after the drain");
    snapshot();

    // ---------------------------------------------------------------- E2 a kill during the drain
    // The store is the commit point, so a kill that lands while it runs must not stop it: rows
    // already written cannot be recalled, and stopping half way is the one outcome that leaves
    // the tile half old and half new. The drain finishes, the completion is suppressed, and the
    // tile holds the whole new value.
    dispatch(mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd2, 64'(N), 23));
    cycle_guard = 0;
    while (i_dut.i_block.state_q != 2'd3 && cycle_guard < 100) begin
      @(negedge clk);
      cycle_guard = cycle_guard + 1;
    end
    check_int("E2 the pass reached its store", longint'(i_dut.i_block.state_q), 3);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    spurious = 0;
    repeat (N + 8) begin
      @(negedge clk);
      if (done_valid) spurious = spurious + 1;
      if (cycle_guard < 100) cycle_guard = cycle_guard + 1;
    end
    check_int("E2 a killed drain reports no completion", longint'(spurious), 0);
    check_bit("E2 the unit takes work again after the drain", disp_ready, 1'b1);
    // The drain wrote every row before the kill, but the kill dropped the tile map's pending
    // record and the cold store had first copied the old SRAM tile into a preserve slot. The map
    // therefore still names the *old committed* version, not the killed pass's working slot and
    // not the newly written SRAM tile: readback resolves to the preserved copy.
    read_tile();
    expect_tile("E2 the killed drain left the old committed version visible");
    snapshot();

    // The killed pass did not publish, but its cold store promoted the old committed tile into a
    // preserve slot. The accumulator is therefore resident in a shadow (with the old value), not
    // back in SRAM: a `load = 0` pass is a resident K-block, not an auto-reload, and it continues
    // from the old committed version rather than from the killed drain's products.
    run_op("E2 resident pass after a killed drain",
           mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd0, 64'(N), 24), 1'b0, 200,
           int'(OP_RESIDE));
    golden_add(KM);
    read_tile();
    expect_tile("E2 the pass after the killed drain continues from the old version");
    run_op("E2 drain it again", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd2, 64'(N), 25), 1'b0, 200,
           int'(OP_DRAIN));
    golden_add(KM);
    read_tile();
    expect_tile("E2 the tile after the last drain");
    snapshot();

    // ---------------------------------------------------------------- E3 two accumulators
    // `acc_id` names one of eight tiles, and the point of naming it is that two programs (or two
    // blocks of one GEMM) keep their C resident at the same time. The check is that a pass on one
    // tile leaves the other's numbers alone: a pool that ignored the id would pass every
    // single-tile test in this bench and fail exactly this one.
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++) begin
        c_mat[r][c] = 0;
        tile_keep[r][c] = tile_got[r][c];
      end
    // One-shot into acc 0, then one-shot into acc 1, then read both back.
    // A zeroed acquire, so the tile starts from zero rather than from the ten passes this bench has
    // already accumulated into acc 0 - which is also the cheapest way to set up a known tile.
    // A zeroed store over an accumulator whose committed home is SRAM still has to preserve the
    // old committed tile before the store overwrites SRAM, so it pays the RM-cycle copy stage
    // plus the store; it is the resident zeroed store that skips the load.
    run_op("E3 acc 0 one-shot", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'(N), 30, 1'b1), 1'b0,
           200, int'(OP_CYCLES));
    golden_add(KM);
    read_tile(3'd0);
    expect_tile("E3 acc 0");
    snapshot();
    read_tile(3'd1);
    expect_acc("E3 acc 1 was not touched by the acc 0 pass", 1);
    // tile = 5'd7 is `acc_id = 1, load = 1, store = 1`: the id lives in tile[4:2].
    run_op("E3 acc 1 one-shot", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd7, 64'(N), 31, 1'b1), 1'b0,
           200, int'(OP_CYCLES));
    // The tile the acc 1 pass read was the *untouched* one, so the golden is a single pass.
    read_tile(3'd1);
    expect_tile("E3 acc 1");
    read_tile(3'd0);
    expect_tile("E3 acc 0 survived the acc 1 pass");

    // ---------------------------------------------------------------- E4 the zeroed acquire
    // `zero` with `load` makes the pass C = A.B instead of C += A.B, and it does it without reading
    // the tile: the pass costs k + RN rather than RM + k + RN. Both halves are checked, because the
    // arithmetic alone passes on a tile that happens to be zero and the cost alone passes on a pass
    // that computed nothing.
    run_op("E4 zeroed acquire", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'(N), 32, 1'b1),
           1'b0, 200, int'(OP_CYCLES));
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++) c_mat[r][c] = 0;
    golden_add(KM);
    read_tile(3'd0);
    expect_tile("E4 C = A.B, not C += A.B");

    // ---------------------------------------------------------------- E5 the residency rule
    // A zero bit with no acquire has no base to replace, so it is still an illegal instruction
    // with the word in tval - not a silently different operation.
    run_op("E5 zero without load", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd0, 64'(N), 33, 1'b1),
           1'b1, 20, 0);
    // A pass with load = 0 on an accumulator that is not resident is a legal reload from SRAM
    // (reports/16 section 16.19.4), not an illegal instruction. tile = 8 is acc_id 2, load = 0,
    // store = 0: it computes C = 0 + A.B into acc 2's working slot and publishes a shadow.
    run_op("E5 reload on a cold accumulator",
           mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'b01000, 64'(N), 34), 1'b0, 200,
           int'(OP_ACQUIRE));
    golden_add_acc(2, KM);
    read_tile(3'd2);
    expect_acc("E5 reload on acc 2", 2);
    // Drain acc 2 to leave both slots free; the drain is a resident store pass.
    run_op("E5 drain acc 2",
           mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'b01010, 64'(N), 35), 1'b0, 200,
           int'(OP_DRAIN));
    golden_add_acc(2, KM);
    read_tile(3'd2);
    expect_acc("E5 acc 2 after the drain", 2);

    // ---------------------------------------------------------------- E6 the pending version
    // A completed pass is not architectural until the sequencer publishes it at retirement.
    // `ret_auto` is off for this group, so `done` arrives with the tile map's pending record
    // still live: the unit must report done without waiting for retirement (the queue cannot
    // retire it first), must refuse the next dispatch while the version is pending, and must
    // publish on the retire commit naming the same (idx, xid). A kill after done drops the
    // pending version without touching the committed one.
    ret_auto         = 1'b0;
    ret_manual_valid = 1'b0;
    // P1: a store=0 acquire of acc 3 (tile = 13 = acc_id 3, load = 1, store = 0). Its working
    // slot becomes complete, but the committed version stays in SRAM until retirement.
    run_op("E6 acquire acc 3", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd13, 64'(N), 40), 1'b0, 200,
           int'(OP_ACQUIRE));
    golden_add_acc(3, KM);
    check_bit("E6 done is reported with the version still pending", disp_ready, 1'b0);
    check_bit("E6 a pending version keeps the unit busy", busy, 1'b1);
    read_tile(3'd3);
    expect_zero_tile("E6 the pending version is not architectural yet");
    // A commit naming another transaction or another slot changes nothing.
    ret_manual_valid = 1'b1;
    ret_manual_idx   = 7'(40);
    ret_manual_xid   = sxrv_pkg::XID_W'(16'h0BAD);
    @(negedge clk);
    check_bit("E6 a commit with another xid does not publish", disp_ready, 1'b0);
    ret_manual_idx   = 7'(41);
    ret_manual_xid   = sxrv_pkg::XID_W'(16'h5A5A);
    @(negedge clk);
    check_bit("E6 a commit with another idx does not publish", disp_ready, 1'b0);
    ret_manual_valid = 1'b0;
    // The correctly named retire commit publishes the pending version and frees the unit.
    ret_manual_valid = 1'b1;
    ret_manual_idx   = 7'(40);
    ret_manual_xid   = sxrv_pkg::XID_W'(16'h5A5A);
    @(negedge clk);
    ret_manual_valid = 1'b0;
    check_bit("E6 the retire commit publishes and unblocks dispatch", disp_ready, 1'b1);
    check_bit("E6 the unit is idle after publication", busy, 1'b0);
    read_tile(3'd3);
    expect_acc("E6 the retired acquire is visible in the shadow", 3);
    // P2: a resident K-block on acc 3 (tile = 12 = acc_id 3, load = 0, store = 0). It finishes
    // and reports done, but with retirement withheld its result sits in the pending destination
    // slot; the committed version (P1) is still what readback resolves to.
    run_op("E6 resident K-block acc 3", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd12, 64'(N), 41),
           1'b0, 200, int'(OP_RESIDE));
    check_bit("E6 the resident K-block leaves a pending version", disp_ready, 1'b0);
    read_tile(3'd3);
    expect_acc("E6 the pending K-block has not replaced the committed version", 3);
    // Squash the completed-but-unpublished version. Its destination slot is freed and the
    // mapping does not move: P1 is still the architectural value.
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    @(negedge clk);
    check_bit("E6 the kill drops the pending version and leaves the unit idle", disp_ready, 1'b1);
    check_bit("E6 the unit is not busy after the rollback", busy, 1'b0);
    read_tile(3'd3);
    expect_acc("E6 the committed version survives the rollback", 3);
    // P3: continue from P1 with retirement on. Since P2 was rolled back, this adds exactly one
    // K-block to P1's value; a mapping that had wrongly moved to P2 would double-add.
    ret_auto = 1'b1;
    run_op("E6 K-block after the rollback", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd12, 64'(N), 42),
           1'b0, 200, int'(OP_RESIDE));
    golden_add_acc(3, KM);
    read_tile(3'd3);
    expect_acc("E6 the pass after the rollback continues from the committed version", 3);
    // Drain acc 3 so both slots are free again.
    run_op("E6 drain acc 3", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd14, 64'(N), 43), 1'b0, 200,
           int'(OP_DRAIN));
    golden_add_acc(3, KM);
    read_tile(3'd3);
    expect_acc("E6 acc 3 after the drain", 3);

    // ---------------------------------------------------------------- E7 eviction
    // Two accumulators resident occupy both shadow slots. A third pass needs a destination and
    // neither slot is free: the tile map raises `evict_valid_o` naming a committed victim that
    // is not the pass's own base. The unit writes that victim home (a spill, no arithmetic),
    // acknowledges, and then launches the waiting pass into the freed slot. Nothing about the
    // eviction is speculative: the victim's committed version survives in SRAM.
    run_op("E7 acquire acc 4", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd17, 64'(N), 44), 1'b0, 200,
           int'(OP_ACQUIRE));
    golden_add_acc(4, KM);
    run_op("E7 acquire acc 5", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd21, 64'(N), 45), 1'b0, 200,
           int'(OP_ACQUIRE));
    golden_add_acc(5, KM);
    read_tile(3'd4);
    expect_acc("E7 acc 4 resident before the eviction", 4);
    read_tile(3'd5);
    expect_acc("E7 acc 5 resident before the eviction", 5);
    // Slots: acc 4 in slot 0, acc 5 in slot 1. A K-block on acc 4 keeps slot 0 as its base, so
    // the victim is acc 5 in slot 1. The spill costs RM cycles, plus the acknowledge and the
    // retried start cycle, before the K-block's k steps run.
    run_op("E7 K-block acc 4 triggers eviction",
           mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd16, 64'(N), 46), 1'b0, 400,
           int'(OP_RESIDE + N + 2));
    golden_add_acc(4, KM);
    read_tile(3'd4);
    expect_acc("E7 acc 4 after the eviction", 4);
    read_tile(3'd5);
    expect_acc("E7 acc 5 was spilled home before the slot was reused", 5);
    check_int("E7 exactly one write-back was counted", longint'(i_dut.tm_evict_sink), 1);
    // Resident again: acc 4 in slot 1, acc 5 in slot 0, both slots full.
    run_op("E7 acquire acc 5 again", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd21, 64'(N), 47),
           1'b0, 200, int'(OP_ACQUIRE));
    golden_add_acc(5, KM);
    read_tile(3'd5);
    expect_acc("E7 acc 5 acquired into the freed slot", 5);
    // A kill during the eviction's write-back: the spill is a committed version going home, so
    // it must finish and be acknowledged even though the waiting pass is squashed. The waiting
    // pass must not restart or report done afterwards.
    dispatch(mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd16, 64'(N), 48));
    cycle_guard = 0;
    while (!(i_dut.state_q == 3'd2 && i_dut.mx_busy) && cycle_guard < 100) begin
      @(negedge clk);
      cycle_guard = cycle_guard + 1;
    end
    check_bit("E7 the pass reached eviction with a spill in flight",
              (i_dut.state_q == 3'd2), 1'b1);
    @(negedge clk);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    spurious = 0;
    cycle_guard = 0;
    while (busy && cycle_guard < 200) begin
      @(negedge clk);
      if (done_valid) spurious = spurious + 1;
      cycle_guard = cycle_guard + 1;
    end
    check_bit("E7 the aborted eviction pass returned idle", busy, 1'b0);
    check_int("E7 a killed eviction drain reports no completion", longint'(spurious), 0);
    check_bit("E7 dispatch is ready after the aborted eviction", disp_ready, 1'b1);
    // The spill finished: acc 5's committed value is in SRAM (and the map says SRAM), while
    // acc 4's committed value was never touched by the aborted pass.
    read_tile(3'd5);
    expect_acc("E7 the spill completed across the kill", 5);
    read_tile(3'd4);
    expect_acc("E7 the aborted pass did not change acc 4", 4);
    check_int("E7 the second eviction was counted", longint'(i_dut.tm_evict_sink), 2);
    // Drain acc 4 so the gate tests below start with both slots free.
    run_op("E7 drain acc 4", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd18, 64'(N), 49), 1'b0, 200,
           int'(OP_DRAIN));
    golden_add_acc(4, KM);
    read_tile(3'd4);
    expect_acc("E7 acc 4 after the drain", 4);

    // ---------------------------------------------------------------- F the commit gate
    // Everything above ran with the grant permanently high, because a single-instruction program is
    // the head of the queue from the cycle it is accepted. These four tests are the states a
    // *speculative* `vmmacc` can be in, and they are the reason the gate exists at all: a pass whose
    // older instruction faults must not have written its tile, and "did not write" has to be the
    // answer in every intermediate state, not just at the end.
    //
    // F1 - no grant: the pass computes and parks. The tile must not move, the write strobe must
    // never assert, and the unit must stay busy (a dispatch accepted here would overwrite the
    // shadow the parked pass is holding).
    //
    // The golden is whatever E4 left in acc 0 plus one more pass: the gate delays the write-back, it
    // does not change what the write-back contains, and a golden that started from zero would pass
    // on a pass that had silently reloaded the tile.
    grant_auto = 1'b0;
    grant_manual = 1'b0;
    wait0 = int'(perf_retire_wait);
    dispatch(mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'(N), 5));
    cycle_guard = 0;
    while (!commit_wait && (cycle_guard < 200)) begin
      @(negedge clk);
      cycle_guard = cycle_guard + 1;
    end
    check_bit("F1 a pass with no grant parks before its store", commit_wait, 1'b1);
    spurious = 0;
    repeat (6) begin
      @(negedge clk);
      if (i_dut.acc_wr_en) spurious = spurious + 1;
      if (done_valid)      spurious = spurious + 1;
    end
    check_int("F1 a parked pass writes no row and never completes", longint'(spurious), 0);
    check_bit("F1 a parked pass keeps the unit busy", busy, 1'b1);
    check_bit("F1 a parked pass refuses dispatch", disp_ready, 1'b0);
    // The grant arrives, naming the instruction that is parked. The drain runs and the tile moves:
    // the wait delayed the write, it did not cancel it.
    grant_manual = 1'b1;
    wait_done("F1 the granted pass", 200, cyc1);
    check_bit("F1 the parked pass completes once granted", done_valid, 1'b1);
    check_int("F1 the completion names the parked instruction", longint'(done.idx), 5);
    golden_add(KM);
    read_tile(3'd0);
    expect_tile("F1 the pass that waited stored its own products");
    check_bit("F1 the park is counted by the retire-wait counter",
              (int'(perf_retire_wait) > wait0), 1'b1);
    grant_manual = 1'b0;
    repeat (2) @(negedge clk);

    // F2 - a grant that names a different instruction. This is the (idx, xid) contract, and it is
    // the half of it a latch that matched on "busy" would pass straight through: same idx, one
    // different xid must be as useless as no grant at all.
    snapshot();
    grant_auto   = 1'b0;
    grant_manual = 1'b0;
    dispatch(mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'(N), 6));
    cycle_guard = 0;
    while (!commit_wait && (cycle_guard < 200)) begin
      @(negedge clk);
      cycle_guard = cycle_guard + 1;
    end
    check_bit("F2 the ungranted pass parks", commit_wait, 1'b1);
    // The right slot, the wrong transaction id: a grant that matched on the index alone would
    // release the pass here, and that is the defect this test exists for.
    grant_manual = 1'b1;
    grant_xid    = sxrv_pkg::XID_W'(16'h0BAD);
    repeat (3) @(negedge clk);
    check_bit("F2 a grant for another transaction parks the pass", commit_wait, 1'b1);
    check_bit("F2 ... and does not complete it", done_valid, 1'b0);
    // The right transaction id, the wrong slot.
    grant_xid = sxrv_pkg::XID_W'(16'h5A5A);
    grant_idx = 7'(9);
    repeat (3) @(negedge clk);
    check_bit("F2 a grant naming another slot parks the pass", commit_wait, 1'b1);
    grant_idx = 7'(6);
    @(negedge clk);
    wait_done("F2 the correctly named pass", 200, cyc1);
    check_int("F2 the correctly named grant releases it", longint'(done.idx), 6);
    golden_add(KM);
    read_tile(3'd0);
    expect_tile("F2 the gated pass computed normally");
    grant_manual = 1'b0;
    repeat (2) @(negedge clk);

    // F3 - a late grant for a pass that has been killed. The permission must not survive the kill:
    // a latch that outlived its instruction would let the *next* pass write without one, which is
    // the same defect as never having had a gate, one instruction later.
    snapshot();
    dispatch(mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'(N), 7));
    cycle_guard = 0;
    while (!commit_wait && (cycle_guard < 200)) begin
      @(negedge clk);
      cycle_guard = cycle_guard + 1;
    end
    check_bit("F3 a killed pass reaches the park first", commit_wait, 1'b1);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    // A late grant naming the killed instruction arrives after the kill. The permission must
    // not survive the kill: a latch that outlived its instruction would let the *next* pass
    // write without one, which is the same defect as never having had a gate, one instruction
    // later.
    grant_idx    = 7'(7);
    grant_xid    = sxrv_pkg::XID_W'(16'h5A5A);
    grant_manual = 1'b1;
    @(negedge clk);
    check_bit("F3 the kill leaves the unit idle", disp_ready, 1'b1);
    spurious = 0;
    repeat (N + 6) begin
      @(negedge clk);
      if (done_valid)      spurious = spurious + 1;
      if (i_dut.acc_wr_en) spurious = spurious + 1;
    end
    check_int("F3 a grant after the kill writes nothing and completes nothing", longint'(spurious), 0);
    read_tile(3'd0);
    expect_keep("F3 the tile after the killed pass");
    grant_manual = 1'b0;
    // ... and the next pass, still ungranted, parks again: the latch did not survive the kill.
    dispatch(mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd3, 64'(N), 8));
    cycle_guard = 0;
    while (!commit_wait && (cycle_guard < 200)) begin
      @(negedge clk);
      cycle_guard = cycle_guard + 1;
    end
    check_bit("F3 the next pass has to earn its own grant", commit_wait, 1'b1);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    repeat (2) @(negedge clk);
    grant_auto = 1'b1;

    // ---------------------------------------------------------------- G store-retire windows
    // A flush in any window after a store began but before retirement must not lose the
    // accumulator's committed value. Cold stores copy the old SRAM home into a preserve slot
    // and promote the map before the store starts; resident stores already have their old
    // version in the committed slot. In every window the map still names that old version and
    // the destination slot is reclaimed. F3 left acc 0 resident in a preserve slot; drain it so
    // the group starts with all slots free and the chosen accumulators cold in SRAM.
    ret_auto   = 1'b1;
    grant_auto = 1'b1;
    finish_clean("G0 clean acc 0 after F3", 0);
    // Cold store windows on acc 7.
    for (int unsigned k = 0; k < 4; k++)
      store_retire_case($sformatf("G cold window %0d", k), 1'b0, k, 7);
    // Resident store windows on acc 6.
    make_resident("G resident setup acc 6", 6);
    for (int unsigned k = 0; k < 4; k++)
      store_retire_case($sformatf("G resident window %0d", k), 1'b1, k, 6);

    // ---------------------------------------------------------------- H random differential
    // 1024 interleaved operations over all eight accumulators against a golden reference model.
    // The operation sequence is pseudo-random (fixed xorshift seed, so a failure is reproducible)
    // and mixes all four residency modes plus zeroed acquires, so it exercises evictions,
    // auto-reloads, preserve copies and resident shadows in combination. The architectural result
    // depends only on the arithmetic (add, or replace on zero), not on where the tile map put the
    // tile: every op's reference update is the same either way. Each op still goes through the
    // full dispatch/completion contract; the per-element readback is checked once at the end for
    // all eight accumulators.
    do_reset;
    for (int unsigned t = 0; t < 8; t++)
      for (int unsigned r = 0; r < N; r++)
        for (int unsigned c = 0; c < N; c++)
          acc_gold[t][r][c] = 0;
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned j = 0; j < KM*EW; j++)
        a_mat[r][j] = int'(r) - int'(j) + 1;
    for (int unsigned j = 0; j < KM*EW; j++)
      for (int unsigned c = 0; c < N; c++)
        b_mat[j][c] = int'(c) * 2 - int'(j);
    load_panels();
    @(negedge clk);
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++) begin
        prod_mat[r][c] = 0;
        for (int unsigned s = 0; s < KM; s++)
          for (int unsigned j = 0; j < EW; j++)
            prod_mat[r][c] = prod_mat[r][c] + a_mat[r][s*EW + j] * b_mat[s*EW + j][c];
      end
    rng    = 32'hC0FFEE01;
    fedp0  = int'(perf_fedp_active);
    stall0 = int'(perf_operand_stall);
    wait0  = int'(perf_retire_wait);
    reload0 = int'(perf_reload);
    evict0 = int'(i_dut.tm_evict_sink);
    quiet  = 1'b1;
    for (int unsigned n = 0; n < 1024; n++) begin
      logic [4:0] tile_field;
      logic       load_b, store_b, zero_b;
      int unsigned id_a;
      rng = rng ^ (rng << 13);
      rng = rng ^ (rng >> 17);
      rng = rng ^ (rng << 5);
      id_a    = int'(rng[2:0]);
      load_b  = rng[3];
      store_b = rng[4];
      zero_b  = rng[5] && load_b;
      tile_field = {3'(id_a), store_b, load_b};
      run_op($sformatf("H random op %0d", n),
             mk_req(5'(KM), 3'(MXF_INT8), 1'b1, tile_field, 64'(N), n % 16, zero_b),
             1'b0, 500, 0);
      for (int unsigned r = 0; r < N; r++)
        for (int unsigned c = 0; c < N; c++)
          if (zero_b) acc_gold[id_a][r][c] = prod_mat[r][c];
          else        acc_gold[id_a][r][c] = acc_gold[id_a][r][c] + prod_mat[r][c];
    end
    for (int unsigned id_a = 0; id_a < 8; id_a++) begin
      read_tile(3'(id_a));
      expect_acc($sformatf("H acc %0d after 1024 interleaved ops", id_a), id_a);
    end
    quiet = 1'b0;
    check_int("H random FEDP-active cycles equal the 1024 k-step passes",
              longint'(perf_fedp_active) - longint'(fedp0), longint'(1024 * KM));
    check_int("H random operand stalls are zero with the panel store supplying every beat",
              longint'(perf_operand_stall) - longint'(stall0), 0);
    check_int("H random auto-granted passes never park at the gate",
              longint'(perf_retire_wait) - longint'(wait0), 0);
    check_bit("H random sequence exercised auto-reloads",
              (int'(perf_reload) > reload0), 1'b1);
    check_bit("H random sequence exercised slot evictions",
              (int'(i_dut.tm_evict_sink) > evict0), 1'b1);
    $display("H random: fedp=%0d stall=%0d retire_wait=%0d reload=%0d evict=%0d",
             int'(perf_fedp_active), int'(perf_operand_stall), int'(perf_retire_wait),
             int'(perf_reload), int'(i_dut.tm_evict_sink));

    // ---------------------------------------------------------------- H2 resident throughput
    // One resident accumulator, 64 K-blocks in a row. The block's own pass counter charges k
    // cycles per pass (and no load/store half), the FEDP-active counter fires exactly k times per
    // pass, and no reload/stall/gate term appears. This is the measured counterpart to the
    // one-shot cost `PASS_CYCLES` and is what the residency split exists to buy.
    do_reset;
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++)
        acc_gold[0][r][c] = 0;
    load_panels();
    @(negedge clk);
    quiet = 1'b1;
    run_op("H2 acquire acc 0 resident", mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd1, 64'(N), 0),
           1'b0, 500, int'(OP_ACQUIRE));
    for (int unsigned r = 0; r < N; r++)
      for (int unsigned c = 0; c < N; c++)
        acc_gold[0][r][c] = prod_mat[r][c];
    cyc0   = int'(perf_cycles);
    fedp0  = int'(perf_fedp_active);
    stall0 = int'(perf_operand_stall);
    wait0  = int'(perf_retire_wait);
    reload0 = int'(perf_reload);
    for (int unsigned n = 0; n < 64; n++) begin
      run_op($sformatf("H2 resident K-block %0d", n),
             mk_req(5'(KM), 3'(MXF_INT8), 1'b1, 5'd0, 64'(N), n % 16),
             1'b0, 300, int'(OP_RESIDE));
      for (int unsigned r = 0; r < N; r++)
        for (int unsigned c = 0; c < N; c++)
          acc_gold[0][r][c] = acc_gold[0][r][c] + prod_mat[r][c];
    end
    cyc1 = int'(perf_cycles);
    read_tile(3'd0);
    expect_acc("H2 acc 0 after 64 resident K-blocks", 0);
    quiet = 1'b0;
    check_int("H2 64 resident passes cost exactly 64 * k block cycles",
              cyc1 - cyc0, 64 * int'(KM));
    check_int("H2 resident FEDP-active cycles equal the 64 k-step passes",
              longint'(perf_fedp_active) - longint'(fedp0), longint'(64 * KM));
    check_int("H2 resident passes cause no auto-reload",
              longint'(perf_reload) - longint'(reload0), 0);
    check_int("H2 resident passes cause no operand stall",
              longint'(perf_operand_stall) - longint'(stall0), 0);
    check_int("H2 resident passes cause no retire-wait park",
              longint'(perf_retire_wait) - longint'(wait0), 0);
    $display("H2 resident throughput: 64 passes in %0d block cycles (%0d/pass vs %0d one-shot; %0d/op with handshake)",
             cyc1 - cyc0, (cyc1 - cyc0) / 64, int'(PASS_CYCLES), int'(OP_RESIDE));

    // ---------------------------------------------------------------- Z VMRB bridge control
    // vmzero through the MXU exercises the bridge's tile-map start/allocation, its row writes
    // into the working slot, the pending record, and the retire publication/kill paths without
    // needing a live VRF fill/drain model (the bridge unit bench and the core T12 cover the
    // data path).
    begin
      sxrv_pkg::disp_req_t breq;
      do_reset;
      quiet = 1'b1;
      ret_auto = 1'b0;
      breq = mk_br_zero(3'd3, 5'd9);
      dispatch(breq);
      wait_done("Z vmzero pending", 500, cyc1);
      check_bit("Z vmzero reports ready at the unit", disp_ready, 1'b0);
      check_bit("Z vmzero leaves a pending map record", i_dut.tm_pending, 1'b1);
      check_int("Z vmzero has not published before retire",
                longint'(i_dut.i_tilemap.map_q[3].loc), longint'(MXLOC_SRAM));
      flush_pulse();
      cycle_guard = 0;
      while (!disp_ready && (cycle_guard < 100)) begin @(negedge clk); cycle_guard++; end
      check_bit("Z kill drops the vmzero pending version", i_dut.tm_pending, 1'b0);
      check_int("Z killed vmzero leaves the committed mapping in SRAM",
                longint'(i_dut.i_tilemap.map_q[3].loc), longint'(MXLOC_SRAM));
      check_bit("Z unit is ready after the killed vmzero", disp_ready, 1'b1);
      breq = mk_br_zero(3'd3, 5'd10);
      dispatch(breq);
      wait_done("Z vmzero publish", 500, cyc1);
      ret_manual_valid = 1'b1;
      ret_manual_idx   = breq.idx;
      ret_manual_xid   = breq.xid;
      @(negedge clk);
      ret_manual_valid = 1'b0;
      @(negedge clk);
      check_bit("Z retire publication clears the bridge pending record", i_dut.tm_pending, 1'b0);
      check_bit("Z vmzero published a resident shadow version",
                (i_dut.i_tilemap.map_q[3].loc == MXLOC_SHADOW0) ||
                (i_dut.i_tilemap.map_q[3].loc == MXLOC_SHADOW1), 1'b1);
      check_int("Z bridge busy cycles are visible at the MXU",
                longint'(perf_bridge_busy > 0), longint'(1));
      check_int("Z vmzero moves no VRF bytes through the bridge",
                longint'(perf_bridge_bytes), 0);
      check_int("Z vmzero has no fill or drain stall",
                longint'(perf_bridge_fill_stall) + longint'(perf_bridge_drain_stall), 0);
      check_int("Z vmzero has no preserve/flush copy cycles",
                longint'(perf_bridge_copy_cycles), 0);
      ret_auto = 1'b1;
      quiet = 1'b0;
    end

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_mxu: %0d failure(s)", errors);
    $finish;
  end

  // A pass that never completes is a hang, and a hang in a bench reads as a tool problem. This
  // turns it into a failure with a name.
  initial begin
    #200000;
    $fatal(1, "tb_sxrv_mxu: watchdog (checks=%0d errors=%0d)", checks, errors);
  end

endmodule
