// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Standalone unit bench for sxrv_sfu: the mask prefetch capture hold, the
// shared mask-cache hit/miss paths, and the external descriptor fetch with its
// orphaned-beat drain after a kill.  The lane array, the shared drain port and
// the descriptor AXI read port are stubbed here so the liveness boundaries are
// directly reachable.
`timescale 1ns/1ps
module tb_sxrv_sfu_unit;
  import sxrv_sfu_pkg::*;
  localparam int unsigned N_LANES = sxrv_pkg::SIM_LANES;
  localparam int unsigned ELEMS   = sxrv_pkg::ELEMS_PER_LANE;
  localparam int unsigned CW      = $clog2(2*ELEMS + 1);
  localparam int unsigned REG_W_L = $clog2(sxrv_pkg::VRF_REGS);
  localparam int unsigned ELEM_W_L = $clog2(ELEMS);
  localparam int unsigned PASS_MASK_BITS  = N_LANES * 2 * ELEMS;
  localparam int unsigned SFU_MASK_BITS   = 16 * PASS_MASK_BITS;
  localparam int unsigned SFU_MASK_WORDS  = (SFU_MASK_BITS + 63) / 64;
  localparam int unsigned SFU_MASK_PAD    = SFU_MASK_WORDS * 64;
  localparam int unsigned FILL_BITS       = sxrv_pkg::VRF_FILL_GRANS * sxrv_pkg::ELEN_BITS;

  logic clk = 1'b0, rst_n = 1'b0;
  always #5 clk = ~clk;

  logic flush = 1'b0;

  // Dispatch interface.
  logic disp_valid = 1'b0;
  logic disp_ready;
  sxrv_pkg::disp_req_t disp_req = '0;
  logic done_valid;
  sxrv_pkg::done_t done;
  logic busy, busy_cvt;

  // Lane sideband stub.
  logic lane_start;
  sfu_op_e lane_op;
  logic [N_LANES-1:0][CW-1:0] lane_elems;
  logic lane_vta, lane_vma;
  logic [N_LANES-1:0][CW-1:0] lane_vstart;
  logic [N_LANES-1:0][2*ELEMS-1:0] lane_mask;
  logic [32*N_LANES*ELEMS-1:0] lane_mask_bits;
  logic lane_mask_en;
  logic [15:0] lane_vstart_g;
  logic [sxrv_pkg::PR_BITS-1:0] lane_src;
  sxrv_pkg::pr_group_t lane_src_g;
  logic [2:0] lane_pass;
  logic [sxrv_pkg::PR_BITS-1:0] lane_dst, lane_acc;
  logic [63:0] lane_vl;
  logic lane_altfmt;
  logic [31:0] lane_scalar;
  logic [N_LANES-1:0] lane_busy = '0, lane_done = '0;
  logic [N_LANES-1:0][4:0] lane_flags = '0;
  logic [4:0] cvt_flags = '0;
  logic [31:0] perf_done;

  // Mask prefetch drain stub.
  logic mk_busy;
  logic [N_LANES-1:0] mk_drain_en;
  logic [N_LANES-1:0][REG_W_L-1:0] mk_drain_reg;
  logic [N_LANES-1:0][ELEM_W_L-1:0] mk_drain_elem;
  logic mk_drain_gnt;
  logic [N_LANES-1:0] drain_valid = '0;
  logic [N_LANES-1:0][FILL_BITS-1:0] drain_data = '0;

  // Descriptor AXI read stub.
  logic tbl_busy, desc_arvalid, desc_arready = 1'b0;
  logic [31:0] desc_araddr;
  logic desc_rvalid = 1'b0;
  logic [63:0] desc_rdata = '0;
  logic [1:0] desc_rresp = '0;
  logic desc_rlast = 1'b0;
  logic desc_rready;

  // Mask-cache client (port 1) and a port-0 emulation for the VFU's fill.
  logic [sxrv_pkg::PR_BITS-1:0] mc_req_pr, mc_fill_pr;
  logic [1:0] mc_req_epg, mc_fill_epg;
  logic mc_hit;
  logic [PASS_MASK_BITS-1:0] mc_data;
  logic mc_fill_valid;
  logic [PASS_MASK_BITS-1:0] mc_fill_data;
  logic [sxrv_pkg::PR_BITS-1:0] c0_req_pr = '0, c0_fill_pr = '0;
  logic [1:0] c0_req_epg = '0, c0_fill_epg = '0;
  logic c0_hit, c0_fill_valid = 1'b0, c0_inval;
  logic [PASS_MASK_BITS-1:0] c0_data, c0_fill_data = '0;

  int checks = 0, errors = 0;
  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL %s", name);
    end
  endtask

  sxrv_sfu #(
      .N_LANES(N_LANES),
      .ELEMS  (ELEMS),
      .SFU_MODE(SFU_IMPL_PWL)
  ) dut (
      .clk_i        (clk),
      .rst_ni       (rst_n),
      .flush_i      (flush),
      .disp_valid_i (disp_valid),
      .disp_ready_o (disp_ready),
      .disp_req_i   (disp_req),
      .done_valid_o (done_valid),
      .done_o       (done),
      .busy_o       (busy),
      .busy_cvt_o   (busy_cvt),
      .lane_start_o (lane_start),
      .lane_op_o    (lane_op),
      .lane_elems_o (lane_elems),
      .lane_vta_o   (lane_vta),
      .lane_vma_o   (lane_vma),
      .lane_vstart_o(lane_vstart),
      .lane_mask_o  (lane_mask),
      .lane_mask_bits_o(lane_mask_bits),
      .lane_mask_en_o(lane_mask_en),
      .lane_vstart_g_o(lane_vstart_g),
      .lane_src_o   (lane_src),
      .lane_src_g_o (lane_src_g),
      .lane_pass_o  (lane_pass),
      .lane_dst_o   (lane_dst),
      .lane_acc_o   (lane_acc),
      .lane_vl_o    (lane_vl),
      .lane_altfmt_o(lane_altfmt),
      .lane_scalar_o(lane_scalar),
      .lane_busy_i  (lane_busy),
      .lane_done_i  (lane_done),
      .lane_flags_i (lane_flags),
      .cvt_flags_i  (cvt_flags),
      .perf_done_o  (perf_done),
      .perf_wait_cycles_o(),
      .mk_busy_o    (mk_busy),
      .mk_drain_en_o (mk_drain_en),
      .mk_drain_reg_o(mk_drain_reg),
      .mk_drain_elem_o(mk_drain_elem),
      .mk_drain_gnt_i(mk_drain_gnt),
      .drain_valid_i(drain_valid),
      .drain_data_i (drain_data),
      .mc_req_pr_o  (mc_req_pr),
      .mc_req_epg_o (mc_req_epg),
      .mc_hit_i     (mc_hit),
      .mc_data_i    (mc_data),
      .mc_fill_valid_o(mc_fill_valid),
      .mc_fill_pr_o (mc_fill_pr),
      .mc_fill_epg_o(mc_fill_epg),
      .mc_fill_data_o(mc_fill_data),
      .tbl_busy_o   (tbl_busy),
      .desc_arvalid_o(desc_arvalid),
      .desc_arready_i(desc_arready),
      .desc_araddr_o (desc_araddr),
      .desc_rvalid_i (desc_rvalid),
      .desc_rdata_i  (desc_rdata),
      .desc_rresp_i  (desc_rresp),
      .desc_rlast_i  (desc_rlast),
      .desc_rready_o (desc_rready)
  );

  sxrv_mask_cache #(
      .DATA_BITS(PASS_MASK_BITS),
      .PR_BITS  (sxrv_pkg::PR_BITS),
      .EPG_BITS (2),
      .VER_BITS (8)
  ) u_cache (
      .clk_i       (clk),
      .rst_ni      (rst_n),
      .flush_i     (flush),
      .free_valid_i(1'b0),
      .free_pr_i   ('0),
      .alloc_valid_i(1'b0),
      .alloc_pr_i  ('0),
      .req_pr_i    (c0_req_pr),
      .req_epg_i   (c0_req_epg),
      .hit_o       (c0_hit),
      .data_o      (c0_data),
      .req2_pr_i   (mc_req_pr),
      .req2_epg_i  (mc_req_epg),
      .hit2_o      (mc_hit),
      .data2_o     (mc_data),
      .fill_valid_i(c0_fill_valid),
      .fill_pr_i   (c0_fill_pr),
      .fill_epg_i  (c0_fill_epg),
      .fill_data_i (c0_fill_data),
      .fill2_valid_i(mc_fill_valid),
      .fill2_pr_i  (mc_fill_pr),
      .fill2_epg_i (mc_fill_epg),
      .fill2_data_i(mc_fill_data),
      .inval_o     (c0_inval)
  );

  // ---------------------------------------------------------------------------
  // Lane stub: a start makes all lanes busy for one cycle, then done.
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      lane_busy <= '0;
      lane_done <= '0;
    end else if (flush) begin
      lane_busy <= '0;
      lane_done <= '0;
    end else begin
      lane_done <= '0;
      if (lane_start) begin
        lane_busy <= {N_LANES{1'b1}};
      end else if (|lane_busy) begin
        lane_busy <= '0;
        lane_done <= {N_LANES{1'b1}};
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Drain port stub: a granted request returns a beat after drain_latency cycles.
  // ---------------------------------------------------------------------------
  logic [SFU_MASK_PAD-1:0] source_bits = '0;
  int drain_latency = 0;
  logic drain_pend_q = 1'b0;
  int unsigned drain_pend_lane_q = 0;
  int unsigned drain_pend_dly_q = 0;
  logic [FILL_BITS-1:0] drain_pend_data_q = '0;
  int unsigned req_lane_c;

  always_comb begin
    req_lane_c = 0;
    for (int unsigned l = 0; l < N_LANES; l++)
      if (mk_drain_en[l]) req_lane_c = l;
  end

  function automatic logic [FILL_BITS-1:0] beat_at(input int unsigned lane,
                                                  input int unsigned elem);
    logic [FILL_BITS-1:0] d;
    d = '0;
    for (int unsigned g = 0; g < sxrv_pkg::VRF_FILL_GRANS; g++) begin
      int unsigned w;
      w = lane * ELEMS + elem + g;
      if (w < SFU_MASK_WORDS)
        d[g*64 +: 64] = source_bits[w*64 +: 64];
    end
    return d;
  endfunction

  assign mk_drain_gnt = (|mk_drain_en) && !flush;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      drain_valid <= '0;
      drain_data <= '0;
      drain_pend_q <= 1'b0;
    end else begin
      drain_valid <= '0;
      if (drain_pend_q) begin
        if (drain_pend_dly_q == 0) begin
          drain_valid <= N_LANES'(1) << drain_pend_lane_q;
          drain_data[drain_pend_lane_q] <= drain_pend_data_q;
          drain_pend_q <= 1'b0;
        end else begin
          drain_pend_dly_q <= drain_pend_dly_q - 1;
        end
      end
      if ((|mk_drain_en) && mk_drain_gnt) begin
        drain_pend_q <= 1'b1;
        drain_pend_lane_q <= req_lane_c;
        drain_pend_dly_q <= drain_latency;
        drain_pend_data_q <= beat_at(req_lane_c, int'(mk_drain_elem[req_lane_c]));
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Helpers
  // ---------------------------------------------------------------------------
  int unsigned ar_count = 0;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) ar_count <= 0;
    else if (desc_arvalid && desc_arready) ar_count <= ar_count + 1;
  end

  function automatic logic [31:0] sfu_instr(input logic [5:0] funct6,
                                            input logic [4:0] vd,
                                            input logic vm);
    logic [31:0] i;
    i = '0;
    i[31:26] = funct6;
    i[25]    = vm;
    i[24:20] = 5'd2;
    i[19:15] = 5'd0;
    i[14:12] = sxrv_pkg::C0_VSFU;
    i[11:7]  = vd;
    i[6:0]   = 7'h0B;
    return i;
  endfunction

  function automatic sxrv_pkg::disp_req_t base_req(input logic [31:0] instr);
    sxrv_pkg::disp_req_t r;
    r = '0;
    r.idx = '0;
    r.xid = '0;
    r.instr = instr;
    r.fu = sxrv_pkg::FU_SFU;
    r.op = sxrv_pkg::OP_VSFU;
    r.vtype = 64'h0000_0000_0000_0010; // SEW=32, LMUL=1
    r.vl = 64'd16;
    r.vstart = 16'd0;
    return r;
  endfunction

  function automatic sxrv_pkg::disp_req_t masked_req(input logic [7:0] pr);
    sxrv_pkg::disp_req_t r;
    r = base_req(sfu_instr(6'd0, 5'd1, 1'b0)); // SFU_EXP, vm=0
    r.uses_mask = 1'b1;
    r.pr_mask = pr;
    r.writes_vreg = 1'b1;
    r.pr_dst_g.r[0] = 8'd1;
    r.pr_src2_g.r[0] = 8'd2;
    r.pr_old_g.r[0] = 8'd3;
    r.vd_arch = 5'd1;
    return r;
  endfunction

  function automatic sxrv_pkg::disp_req_t tbl_load_req(input logic [31:0] addr);
    sxrv_pkg::disp_req_t r;
    r = base_req(sfu_instr(6'd13, 5'd1, 1'b1)); // SFU_TBL_LOAD, vm=1
    r.rs1 = {32'd0, addr};
    r.writes_vreg = 1'b0;
    r.uses_mask = 1'b0;
    return r;
  endfunction

  task automatic flush_pulse();
    begin
      @(negedge clk);
      flush = 1'b1;
      @(posedge clk);
      @(negedge clk);
      flush = 1'b0;
    end
  endtask

  task automatic port0_fill(input logic [7:0] pr,
                            input logic [PASS_MASK_BITS-1:0] d);
    begin
      @(negedge clk);
      c0_fill_valid = 1'b1;
      c0_fill_pr = pr;
      c0_fill_epg = 2'd1;
      c0_fill_data = d;
      @(posedge clk);
      @(negedge clk);
      c0_fill_valid = 1'b0;
    end
  endtask

  task automatic run_masked(input logic [7:0] pr,
                            output int unsigned drain_reqs,
                            output int unsigned start_cycles,
                            output logic seen_start,
                            output logic seen_en,
                            output logic [N_LANES-1:0][2*ELEMS-1:0] seen_mask,
                            output sxrv_pkg::done_t done_obs);
    sxrv_pkg::disp_req_t r;
    int unsigned guard;
    begin
      r = masked_req(pr);
      @(negedge clk);
      while (!disp_ready) @(negedge clk);
      disp_req = r;
      disp_valid = 1'b1;
      @(posedge clk);
      @(negedge clk);
      disp_valid = 1'b0;
      drain_reqs = 0;
      guard = 0;
      while (!lane_start && guard < 400) begin
        if (|mk_drain_en) drain_reqs++;
        @(negedge clk);
        guard++;
      end
      seen_start = lane_start;
      start_cycles = guard;
      seen_en = lane_mask_en;
      for (int unsigned l = 0; l < N_LANES; l++) seen_mask[l] = lane_mask[l];
      while (!done_valid && guard < 1000) begin
        if (|mk_drain_en) drain_reqs++;
        @(negedge clk);
        guard++;
      end
      done_obs = done;
      if (!done_valid) begin
        errors++;
        $display("FAIL masked operation timed out waiting for done");
      end
      @(negedge clk);
    end
  endtask

  function automatic bit lanes_match(input logic [N_LANES-1:0][2*ELEMS-1:0] got,
                                     input logic [PASS_MASK_BITS-1:0] exp);
    bit ok;
    ok = 1'b1;
    for (int unsigned l = 0; l < N_LANES; l++)
      if (got[l] !== exp[l*(2*ELEMS) +: (2*ELEMS)]) ok = 1'b0;
    return ok;
  endfunction

  logic [PASS_MASK_BITS-1:0] pat_a, pat_b, pat_c;
  int unsigned dr, sc;
  logic seen_start, seen_en;
  logic [N_LANES-1:0][2*ELEMS-1:0] seen_mask, seen_mask2;
  sxrv_pkg::done_t done_obs;
  int unsigned guard;
  int unsigned ar_base;
  sxrv_pkg::disp_req_t req_tmp;
  logic [63:0] desc_word;

  initial begin
    for (int unsigned i = 0; i < PASS_MASK_BITS; i++) begin
      pat_a[i] = (i % 2 == 0) ^ (i % 7 == 0);
      pat_b[i] = ((i % 5) < 2) ^ (i % 3 == 0);
      pat_c[i] = ~pat_a[i];
    end
    desc_word = {32'h5354_3031, 8'h01, 4'd3, 4'd2, 16'h0000}; // slot 3, table 2

    repeat (3) @(posedge clk);
    rst_n = 1'b1;
    @(negedge clk);
    check("T01 reset leaves the SFU idle with the drain port quiet",
          !busy && !tbl_busy && !(|mk_drain_en) && !mk_busy);

    // ------------------------------------------------------------------
    // Normal external descriptor fetch: AR then R, descriptor binds.
    // ------------------------------------------------------------------
    req_tmp = tbl_load_req(32'h0000_2000);
    ar_base = ar_count;
    @(negedge clk);
    while (!disp_ready) @(negedge clk);
    disp_req = req_tmp;
    disp_valid = 1'b1;
    @(posedge clk);
    @(negedge clk);
    disp_valid = 1'b0;
    check("T02 table-load dispatch raises tbl_busy and AR valid at rs1",
          tbl_busy && desc_arvalid && desc_araddr == 32'h0000_2000);
    desc_arready = 1'b1;
    @(posedge clk);
    @(negedge clk);
    desc_arready = 1'b0;
    check("T03 AR handshake enters TBL_R with RREADY asserted",
          !desc_arvalid && desc_rready && tbl_busy);
    check("T04 exactly one AR was issued for the fetch", ar_count == ar_base + 1);
    desc_rvalid = 1'b1;
    desc_rdata = desc_word;
    desc_rresp = 2'b00;
    desc_rlast = 1'b1;
    @(posedge clk);
    @(negedge clk);
    desc_rvalid = 1'b0;
    check("T05 descriptor response binds the slot and table id",
          dut.tbl_loaded_q[3] && dut.tbl_slot_q[3] == 4'd2);
    check("T06 descriptor FSM returns to idle and drops tbl_busy",
          !tbl_busy && !desc_rready && !desc_arvalid);
    guard = 0;
    while (!done_valid && guard < 100) begin @(negedge clk); guard++; end
    check("T07 table-load completes without fault",
          done_valid && !done.fault);
    @(negedge clk);

    // ------------------------------------------------------------------
    // Kill with an outstanding descriptor read: TBL_DRAIN holds the shared
    // read master until the orphaned beat is consumed; no second AR.
    // ------------------------------------------------------------------
    req_tmp = tbl_load_req(32'h0000_3000);
    ar_base = ar_count;
    @(negedge clk);
    while (!disp_ready) @(negedge clk);
    disp_req = req_tmp;
    disp_valid = 1'b1;
    @(posedge clk);
    @(negedge clk);
    disp_valid = 1'b0;
    desc_arready = 1'b1;
    @(posedge clk);
    @(negedge clk);
    desc_arready = 1'b0;
    check("T08 AR accepts and enters TBL_R before the kill",
          tbl_busy && desc_rready && ar_count == ar_base + 1);
    flush = 1'b1;
    @(posedge clk);
    @(negedge clk);
    check("T09 kill while TBL_R keeps tbl_busy and rready asserted",
          tbl_busy && desc_rready && !desc_arvalid && ar_count == ar_base + 1);
    @(posedge clk);
    @(negedge clk);
    check("T10 drain state holds under a continued kill",
          tbl_busy && desc_rready && !desc_arvalid && ar_count == ar_base + 1);
    flush = 1'b0;
    @(posedge clk);
    @(negedge clk);
    check("T11 drain state holds after the kill ends",
          tbl_busy && desc_rready && !desc_arvalid && ar_count == ar_base + 1);
    desc_rvalid = 1'b1;
    desc_rdata = desc_word;
    desc_rresp = 2'b00;
    desc_rlast = 1'b1;
    @(posedge clk);
    @(negedge clk);
    desc_rvalid = 1'b0;
    check("T12 orphaned beat handshake drops tbl_busy and rready",
          !tbl_busy && !desc_rready && !desc_arvalid);
    check("T13 no second AR is issued after the kill",
          ar_count == ar_base + 1);

    // ------------------------------------------------------------------
    // Mask prefetch capture hold: an item-4 fix.  A granted window whose
    // beat arrives several cycles late must still be captured and reach the
    // lane mask outputs.
    // ------------------------------------------------------------------
    source_bits = '0;
    source_bits[PASS_MASK_BITS-1:0] = pat_a;
    drain_latency = 4;
    run_masked(8'd9, dr, sc, seen_start, seen_en, seen_mask, done_obs);
    check("T14 late drain beat is captured and the mask reaches the lanes",
          seen_start && seen_en && lanes_match(seen_mask, pat_a));
    check("T15 late beat delays the start, not loses the window",
          dr == 1 && sc >= 4 && !done_obs.fault);
    c0_req_pr = 8'd9;
    c0_req_epg = 2'd1;
    #1;
    check("T16 SFU prefetch fills the cache and port 0 sees the vector",
          c0_hit && c0_data == pat_a);
    c0_req_pr = '0;
    c0_req_epg = '0;

    // ------------------------------------------------------------------
    // Cache hit: same operation, same v0, no drain request at all.
    // ------------------------------------------------------------------
    drain_latency = 0;
    source_bits = '0; // a fetch here would produce a zero mask
    run_masked(8'd9, dr, sc, seen_start, seen_en, seen_mask, done_obs);
    check("T17 masked operation that hits the cache issues no drain request",
          seen_start && dr == 0);
    check("T18 cache hit applies the cached predicate",
          seen_en && lanes_match(seen_mask, pat_a));
    check("T19 cache-hit operation completes without fault", !done_obs.fault);

    // ------------------------------------------------------------------
    // Same operation on miss vs hit: miss fetches and gives the predicate;
    // after the fill the hit gives the same predicate with no fetch.
    // ------------------------------------------------------------------
    source_bits = '0;
    source_bits[PASS_MASK_BITS-1:0] = pat_b;
    drain_latency = 0;
    run_masked(8'd11, dr, sc, seen_start, seen_en, seen_mask, done_obs);
    check("T20 cache miss issues a drain request for the v0 window",
          seen_start && dr == 1);
    check("T21 cache-miss predicate matches v0",
          seen_en && lanes_match(seen_mask, pat_b) && !done_obs.fault);
    source_bits = '0;
    run_masked(8'd11, dr, sc, seen_start, seen_en, seen_mask2, done_obs);
    check("T22 subsequent hit of the same operation issues no drain request",
          seen_start && dr == 0);
    check("T23 hit predicate equals the miss predicate",
          seen_en && lanes_match(seen_mask2, pat_b) && seen_mask2 == seen_mask);

    // ------------------------------------------------------------------
    // The vector the VFU fetched (port 0 fill) serves the SFU lookup (port 1).
    // ------------------------------------------------------------------
    flush_pulse();
    source_bits = '0; // proves the hit uses the cached vector, not a fetch
    port0_fill(8'd13, pat_c);
    drain_latency = 0;
    run_masked(8'd13, dr, sc, seen_start, seen_en, seen_mask, done_obs);
    check("T24 VFU-filled cache entry serves the SFU hit with no drain request",
          seen_start && dr == 0);
    check("T25 VFU-filled predicate reaches the SFU lane mask outputs",
          seen_en && lanes_match(seen_mask, pat_c) && !done_obs.fault);

    $display("");
    $display("sfu-unit: checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_sfu_unit");
    else             $display("FAIL tb_sxrv_sfu_unit");
    $finish;
  end
endmodule
