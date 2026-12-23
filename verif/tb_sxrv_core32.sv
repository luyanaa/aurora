// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Full 32 x 32 core-level end-to-end tests (reports/16 T28, T29 and T30).
//
// This is the die geometry, not the reduced 8 x 8 simulation tile: eight lanes, ELEMS = 32
// (VLEN = 16 384 bits), and the matrix unit built with MX_N = 32. The bench runs three programs:
//
//   T28 expanded DMA -> A/B panels -> one 32 x 32 INT8 GEMM -> two RVV half-tile epilogues ->
//       two vse32 stores, with all 1 024 result words checked against an independent matmul;
//   T29 the same 32 x 32 GEMM from packed INT8 byte streams in the +0x1000 panel window,
//       differentially compared against the expanded path and with the DMA byte reduction
//       measured (128 B per packed operand instead of 512 B);
//   T30 sixteen resident K-blocks with A/B panel 0/1 double buffering, first clean and then
//       under pseudo-random AXI backpressure on both ports, checking the steady T_block
//       interval, DMA/MXU overlap, zero feed stalls, panel recycling and all 1 024 words.
//
// Kept outside `make check` like `sim-fpu` and `mx-elab`: the 1 024-FEDP array is hundreds of MB
// of generated C++ and is the reason the ordinary benches run the 8 x 8 shape.

`ifndef TB_SXRV_CORE32_SV
`define TB_SXRV_CORE32_SV

module tb_sxrv_core32;

  localparam int unsigned LANES  = 8;
  localparam int unsigned ELEMS  = sxrv_pkg::VL_ELEMS / LANES;  // 32
  localparam int unsigned VL32   = 2 * LANES * ELEMS;           // 512 SEW-32 elements
  localparam int unsigned MX     = 32;
  localparam int unsigned AXI_W  = 512;
  localparam int unsigned AXI_ID = 4;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #1 clk = ~clk;

  int unsigned cyc;
  always_ff @(posedge clk) if (!rst_n) cyc <= 0; else cyc <= cyc + 1;

  int unsigned checks = 0;
  int unsigned errors = 0;

  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL %0s", name);
    end else begin
      $display("PASS %0s", name);
    end
  endtask

  // ------------------------------------------------------------------ CV-X-IF issue port
  logic             i_valid, i_ready, i_accept;
  logic [31:0]      i_instr;
  logic [7:0]       i_id;
  logic [63:0]      i_rs1, i_vl, i_vtype;
  logic             r_valid, r_ready, r_we;
  logic [7:0]       r_id;
  logic [63:0]      r_data;
  logic [4:0]       r_rd;
  logic             f_valid;
  logic [7:0]       f_id;
  logic [63:0]      f_tval;
  logic [3:0]       f_cause;
  logic [15:0]      f_vstart;

  logic             busy, empty, barrier, viq_full;
  logic [4:0]       viq_count;
  logic [7:0]       free_pr;
  logic [31:0]      perf_accept, perf_dispatch, perf_dual, perf_elem, perf_compute, perf_stall;
  logic [31:0]      perf_fence_stall;
  logic [31:0]      perf_bridge_busy, perf_bridge_fill_stall, perf_bridge_drain_stall;
  logic [31:0]      perf_bridge_copy_cycles, perf_bridge_lsu_conflict, perf_bridge_bytes;
  logic [sxrv_pkg::DMA_TAGS-1:0] dma_done, dma_fault;
  logic [2:0]       frm = 3'b000;
  logic [4:0]       fflags;

  // ------------------------------------------------------------------ AXI masters
  logic [AXI_ID-1:0] arid, awid, rid, bid;
  logic [31:0]       araddr, awaddr;
  logic [7:0]        arlen, awlen;
  logic [2:0]        arsize, awsize;
  logic [1:0]        arburst, awburst, rresp, bresp;
  logic              arvalid, arready, rvalid, rready, rlast;
  logic [AXI_W-1:0]  rdata;
  logic              awvalid, awready, wvalid, wready, wlast, bvalid, bready;
  logic [AXI_W-1:0]  wdata;
  logic [AXI_W/8-1:0] wstrb;

  logic [AXI_ID-1:0] dma_arid, dma_awid, dma_rid, dma_bid;
  logic [31:0]       dma_araddr, dma_awaddr;
  logic [7:0]        dma_arlen, dma_awlen;
  logic [2:0]        dma_arsize, dma_awsize;
  logic [1:0]        dma_arburst, dma_awburst, dma_rresp, dma_bresp;
  logic              dma_arvalid, dma_arready, dma_rvalid, dma_rready, dma_rlast;
  logic              dma_awvalid, dma_awready, dma_wvalid, dma_wready, dma_wlast, dma_bvalid, dma_bready;
  logic [AXI_W-1:0]  dma_rdata, dma_wdata;
  logic [AXI_W/8-1:0] dma_wstrb;

  sxrv_core #(
      .N_LANES    (LANES),
      .ELEMS      (ELEMS),
      .AXI_DATA_W (AXI_W),
      .AXI_ID_W   (AXI_ID),
      .MX_N       (MX),
      .MX_EPW     (4)
  ) dut (
      .clk_i           (clk),
      .rst_ni          (rst_n),
      .issue_valid_i   (i_valid),
      .issue_ready_o   (i_ready),
      .issue_instr_i   (i_instr),
      .issue_id_i      (i_id),
      .issue_accept_o  (i_accept),
      .issue_rs1_i     (i_rs1),
      .issue_rs2_i     (64'd0),
      .vl_i            (i_vl),
      .vtype_i         (i_vtype),
      .kill_valid_i    (1'b0),
      .kill_id_i       (8'h0),
      .flush_i         (1'b0),
      .result_valid_o  (r_valid),
      .result_ready_i  (1'b1),
      .result_id_o     (r_id),
      .result_data_o   (r_data),
      .result_rd_o     (r_rd),
      .result_we_o     (r_we),
      .fault_valid_o   (f_valid),
      .fault_id_o      (f_id),
      .fault_tval_o    (f_tval),
      .fault_cause_o   (f_cause),
      .fault_vstart_o  (f_vstart),
      .axi_arid_o      (arid),
      .axi_araddr_o    (araddr),
      .axi_arlen_o     (arlen),
      .axi_arsize_o    (arsize),
      .axi_arburst_o   (arburst),
      .axi_arvalid_o   (arvalid),
      .axi_arready_i   (arready),
      .axi_rid_i       (rid),
      .axi_rdata_i     (rdata),
      .axi_rresp_i     (rresp),
      .axi_rlast_i     (rlast),
      .axi_rvalid_i    (rvalid),
      .axi_rready_o    (rready),
      .axi_awid_o      (awid),
      .axi_awaddr_o    (awaddr),
      .axi_awlen_o     (awlen),
      .axi_awsize_o    (awsize),
      .axi_awburst_o   (awburst),
      .axi_awvalid_o   (awvalid),
      .axi_awready_i   (awready),
      .axi_wdata_o     (wdata),
      .axi_wstrb_o     (wstrb),
      .axi_wlast_o     (wlast),
      .axi_wvalid_o    (wvalid),
      .axi_wready_i    (wready),
      .axi_bid_i       (bid),
      .axi_bresp_i     (bresp),
      .axi_bvalid_i    (bvalid),
      .axi_bready_o    (bready),
      .dma_arid_o      (dma_arid),
      .dma_araddr_o    (dma_araddr),
      .dma_arlen_o     (dma_arlen),
      .dma_arsize_o    (dma_arsize),
      .dma_arburst_o   (dma_arburst),
      .dma_arvalid_o   (dma_arvalid),
      .dma_arready_i   (dma_arready),
      .dma_rid_i       (dma_rid),
      .dma_rdata_i     (dma_rdata),
      .dma_rresp_i     (dma_rresp),
      .dma_rlast_i     (dma_rlast),
      .dma_rvalid_i    (dma_rvalid),
      .dma_rready_o    (dma_rready),
      .dma_awid_o      (dma_awid),
      .dma_awaddr_o    (dma_awaddr),
      .dma_awlen_o     (dma_awlen),
      .dma_awsize_o    (dma_awsize),
      .dma_awburst_o   (dma_awburst),
      .dma_awvalid_o   (dma_awvalid),
      .dma_awready_i   (dma_awready),
      .dma_wdata_o     (dma_wdata),
      .dma_wstrb_o     (dma_wstrb),
      .dma_wlast_o     (dma_wlast),
      .dma_wvalid_o    (dma_wvalid),
      .dma_wready_i    (dma_wready),
      .dma_bid_i       (dma_bid),
      .dma_bresp_i     (dma_bresp),
      .dma_bvalid_i    (dma_bvalid),
      .dma_bready_o    (dma_bready),
      .dma_done_o      (dma_done),
      .dma_fault_o     (dma_fault),
      .busy_o          (busy),
      .frm_i           (frm),
      .fflags_o        (fflags),
      .fflags_clear_i  (1'b0),
      .empty_o         (empty),
      .viq_count_o     (viq_count),
      .free_pr_o       (free_pr),
      .barrier_o       (barrier),
      .viq_full_o      (viq_full),
      .perf_fence_stall_o(perf_fence_stall),
      .perf_accept_o   (perf_accept),
      .perf_dispatch_o (perf_dispatch),
      .perf_dual_o     (perf_dual),
      .perf_elem_o     (perf_elem),
      .perf_compute_o  (perf_compute),
      .perf_stall_o    (perf_stall),
      .perf_bridge_busy_o(perf_bridge_busy),
      .perf_bridge_fill_stall_o(perf_bridge_fill_stall),
      .perf_bridge_drain_stall_o(perf_bridge_drain_stall),
      .perf_bridge_copy_cycles_o(perf_bridge_copy_cycles),
      .perf_bridge_lsu_conflict_o(perf_bridge_lsu_conflict),
      .perf_bridge_bytes_o(perf_bridge_bytes)
  );

  // ------------------------------------------------------------------ optional random AXI backpressure
  // T30's second phase drives both AXI ports through independent pseudo-random channel enables.
  // With the knob low every enable is one and the shared memory sees the ordinary handshake.
  logic        bp_rand_en = 1'b0;
  logic [31:0] bp_rng_q;
  logic        bp0_ar_a, bp0_r_a, bp0_aw_a, bp0_w_a, bp0_b_a;
  logic        bp1_ar_a, bp1_r_a, bp1_aw_a, bp1_w_a, bp1_b_a;
  logic        m0_arvalid, m0_arready, m0_rvalid, m0_rready, m0_awvalid, m0_awready;
  logic        m0_wvalid, m0_wready, m0_bvalid, m0_bready;
  logic        m1_arvalid, m1_arready, m1_rvalid, m1_rready, m1_awvalid, m1_awready;
  logic        m1_wvalid, m1_wready, m1_bvalid, m1_bready;
  logic [AXI_ID-1:0] m0_rid, m0_bid, m1_rid, m1_bid;
  logic [AXI_W-1:0]  m0_rdata, m1_rdata;
  logic [1:0]        m0_rresp, m0_bresp, m1_rresp, m1_bresp;
  logic              m0_rlast, m1_rlast;
  logic              bp_stall_c;
  int unsigned       bp_stall_q;

  always_comb begin
    if (!bp_rand_en) begin
      bp0_ar_a = 1'b1; bp0_r_a = 1'b1; bp0_aw_a = 1'b1; bp0_w_a = 1'b1; bp0_b_a = 1'b1;
      bp1_ar_a = 1'b1; bp1_r_a = 1'b1; bp1_aw_a = 1'b1; bp1_w_a = 1'b1; bp1_b_a = 1'b1;
    end else begin
      bp0_ar_a = bp_rng_q[0] | bp_rng_q[1];
      bp0_r_a  = bp_rng_q[2] | bp_rng_q[3];
      bp0_aw_a = bp_rng_q[4] | bp_rng_q[5];
      bp0_w_a  = bp_rng_q[6] | bp_rng_q[7];
      bp0_b_a  = bp_rng_q[8] | bp_rng_q[9];
      bp1_ar_a = bp_rng_q[10] | bp_rng_q[11];
      bp1_r_a  = bp_rng_q[12] | bp_rng_q[13];
      bp1_aw_a = bp_rng_q[14] | bp_rng_q[15];
      bp1_w_a  = bp_rng_q[16] | bp_rng_q[17];
      bp1_b_a  = bp_rng_q[18] | bp_rng_q[19];
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) bp_rng_q <= 32'hACE1_1234;
    else if (bp_rand_en) bp_rng_q <= {bp_rng_q[30:0],
        bp_rng_q[31] ^ bp_rng_q[21] ^ bp_rng_q[1] ^ bp_rng_q[0]};
  end

  always_comb begin
    bp_stall_c = bp_rand_en && (
      (m0_arready && arvalid && !bp0_ar_a) ||
      (m0_rvalid  && !bp0_r_a) ||
      (m0_awready && awvalid && !bp0_aw_a) ||
      (m0_wready  && wvalid && !bp0_w_a) ||
      (m0_bvalid  && !bp0_b_a) ||
      (m1_arready && dma_arvalid && !bp1_ar_a) ||
      (m1_rvalid  && !bp1_r_a) ||
      (m1_awready && dma_awvalid && !bp1_aw_a) ||
      (m1_wready  && dma_wvalid && !bp1_w_a) ||
      (m1_bvalid  && !bp1_b_a));
  end
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) bp_stall_q <= 0;
    else if (bp_stall_c) bp_stall_q <= bp_stall_q + 1;
  end

  // ------------------------------------------------------------------ shared vector/DMA memory
  logic        ram_we;
  logic [31:0] ram_addr;
  logic [63:0] ram_wdata, ram_rdata;

  sxrv_soc_mem #(
      .P0_DATA_W(AXI_W),
      .P0_ID_W  (AXI_ID),
      .P1_DATA_W(AXI_W),
      .P1_ID_W  (AXI_ID),
      .ADDR_W   (32),
      .BASE     (64'h0),
      .WORDS    (32768),
      .P0_RD_SLOTS(4),
      .P1_RD_SLOTS(4)
  ) i_ram (
      .clk_i       (clk),
      .rst_ni      (rst_n),
      .lat_i       (16'd4),
      .osd_i       (5'd4),
      .bslots_i    (4'd4),
      .p0_ar_id    (arid),
      .p0_ar_addr  (araddr),
      .p0_ar_len   (arlen),
      .p0_ar_size  (arsize),
      .p0_ar_burst (arburst),
      .p0_ar_valid (m0_arvalid),
      .p0_ar_ready (m0_arready),
      .p0_r_id     (m0_rid),
      .p0_r_data   (m0_rdata),
      .p0_r_resp   (m0_rresp),
      .p0_r_last   (m0_rlast),
      .p0_r_valid  (m0_rvalid),
      .p0_r_ready  (m0_rready),
      .p0_aw_id    (awid),
      .p0_aw_addr  (awaddr),
      .p0_aw_len   (awlen),
      .p0_aw_size  (awsize),
      .p0_aw_burst (awburst),
      .p0_aw_valid (m0_awvalid),
      .p0_aw_ready (m0_awready),
      .p0_w_data   (wdata),
      .p0_w_strb   (wstrb),
      .p0_w_last   (wlast),
      .p0_w_valid  (m0_wvalid),
      .p0_w_ready  (m0_wready),
      .p0_b_id     (m0_bid),
      .p0_b_resp   (m0_bresp),
      .p0_b_valid  (m0_bvalid),
      .p0_b_ready  (m0_bready),
      .p1_ar_id    (dma_arid),
      .p1_ar_addr  (dma_araddr),
      .p1_ar_len   (dma_arlen),
      .p1_ar_size  (dma_arsize),
      .p1_ar_burst (dma_arburst),
      .p1_ar_valid (m1_arvalid),
      .p1_ar_ready (m1_arready),
      .p1_r_id     (m1_rid),
      .p1_r_data   (m1_rdata),
      .p1_r_resp   (m1_rresp),
      .p1_r_last   (m1_rlast),
      .p1_r_valid  (m1_rvalid),
      .p1_r_ready  (m1_rready),
      .p1_aw_id    (dma_awid),
      .p1_aw_addr  (dma_awaddr),
      .p1_aw_len   (dma_awlen),
      .p1_aw_size  (dma_awsize),
      .p1_aw_burst (dma_awburst),
      .p1_aw_valid (m1_awvalid),
      .p1_aw_ready (m1_awready),
      .p1_w_data   (dma_wdata),
      .p1_w_strb   (dma_wstrb),
      .p1_w_last   (dma_wlast),
      .p1_w_valid  (m1_wvalid),
      .p1_w_ready  (m1_wready),
      .p1_b_id     (m1_bid),
      .p1_b_resp   (m1_bresp),
      .p1_b_valid  (m1_bvalid),
      .p1_b_ready  (m1_bready),
      .pre_we_i    (ram_we),
      .pre_addr_i  (ram_addr),
      .pre_data_i  (ram_wdata),
      .peek_addr_i (ram_addr),
      .peek_data_o(ram_rdata)
  );

  // Gated handshakes back to the masters. The enable masks both the request into the memory and
  // the acknowledgement back to the master, so neither side advances a beat the other did not
  // handshake; with `bp_rand_en` low both are direct wires.
  assign m0_arvalid = arvalid && bp0_ar_a;
  assign arready    = m0_arready && bp0_ar_a;
  assign m0_rready  = rready && bp0_r_a;
  assign rvalid     = m0_rvalid && bp0_r_a;
  assign rid        = m0_rid;
  assign rdata      = m0_rdata;
  assign rresp      = m0_rresp;
  assign rlast      = m0_rlast;
  assign m0_awvalid = awvalid && bp0_aw_a;
  assign awready    = m0_awready && bp0_aw_a;
  assign m0_wvalid  = wvalid && bp0_w_a;
  assign wready     = m0_wready && bp0_w_a;
  assign m0_bready  = bready && bp0_b_a;
  assign bvalid     = m0_bvalid && bp0_b_a;
  assign bid        = m0_bid;
  assign bresp      = m0_bresp;
  assign m1_arvalid = dma_arvalid && bp1_ar_a;
  assign dma_arready= m1_arready && bp1_ar_a;
  assign m1_rready  = dma_rready && bp1_r_a;
  assign dma_rvalid = m1_rvalid && bp1_r_a;
  assign dma_rid    = m1_rid;
  assign dma_rdata  = m1_rdata;
  assign dma_rresp  = m1_rresp;
  assign dma_rlast  = m1_rlast;
  assign m1_awvalid = dma_awvalid && bp1_aw_a;
  assign dma_awready= m1_awready && bp1_aw_a;
  assign m1_wvalid  = dma_wvalid && bp1_w_a;
  assign dma_wready = m1_wready && bp1_w_a;
  assign m1_bready  = dma_bready && bp1_b_a;
  assign dma_bvalid = m1_bvalid && bp1_b_a;
  assign dma_bid    = m1_bid;
  assign dma_bresp  = m1_bresp;

  // ------------------------------------------------------------------ fault capture
  int unsigned fault_cnt;
  logic [63:0] last_fault_tval;
  logic [3:0]  last_fault_cause;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fault_cnt        <= 0;
      last_fault_tval  <= '0;
      last_fault_cause <= 4'd0;
    end else if (f_valid) begin
      fault_cnt        <= fault_cnt + 1;
      last_fault_tval  <= f_tval;
      last_fault_cause <= f_cause;
    end
  end

  // ------------------------------------------------------------------ global DMA/MXU monitors
  int unsigned dma_mxu_overlap_q;
  int unsigned dma_busy_cycles_q, mxu_busy_cycles_q;
  int unsigned mxu_done_seq_q;
  int unsigned mxu_done_cyc_q [0:1023];
  logic        mxu_done_prev_q;
  logic        mxu_done_now;
  assign mxu_done_now = dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.done_valid_o;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      dma_mxu_overlap_q <= 0;
      dma_busy_cycles_q <= 0;
      mxu_busy_cycles_q <= 0;
      mxu_done_seq_q    <= 0;
      mxu_done_prev_q   <= 1'b0;
    end else begin
      if (dut.i_backend.gen_reserved[5].gen_dma.dma_busy)
        dma_busy_cycles_q <= dma_busy_cycles_q + 1;
      if (dut.i_backend.mxu_busy_sink)
        mxu_busy_cycles_q <= mxu_busy_cycles_q + 1;
      if (dut.i_backend.gen_reserved[5].gen_dma.dma_busy &&
          dut.i_backend.mxu_busy_sink)
        dma_mxu_overlap_q <= dma_mxu_overlap_q + 1;
      mxu_done_prev_q <= mxu_done_now;
      if (mxu_done_now && !mxu_done_prev_q) begin
        if (mxu_done_seq_q < 1024)
          mxu_done_cyc_q[mxu_done_seq_q] <= cyc;
        mxu_done_seq_q <= mxu_done_seq_q + 1;
      end
    end
  end

  // ------------------------------------------------------------------ instruction encoders
  function automatic logic [31:0] enc_dma2d(input logic [4:0] rs1);
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'b0, rs1, sxrv_pkg::C1_DMA2D, 5'b0,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_dmawait(input logic [2:0] tag, input logic [4:0] rd);
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'b0, 2'b0, tag, sxrv_pkg::C1_DMA_WAIT, rd,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_mmacc_tile(input logic [4:0] k, input logic [2:0] acc,
                                                 input logic store, input logic load,
                                                 input logic panel = 1'b0);
    return {sxrv_pkg::F6_CUSTOM, 1'b1, 3'(sxrv_mx_pkg::MXF_INT8), 1'b0, panel, k,
            sxrv_pkg::C1_VMMACC, {acc, store, load}, sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_fence();
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'b0, 5'b0, sxrv_pkg::C0_FENCE_V, 5'b0,
            sxrv_pkg::OPC_CUSTOM0};
  endfunction

  function automatic logic [31:0] enc_bridge(input logic [2:0] f3, input logic [4:0] vreg,
                                             input logic [2:0] acc, input logic half);
    return {6'd0, 1'b0, 3'd0, 1'b0, half, 2'd0, acc, f3, vreg, 7'h2B};
  endfunction

  function automatic logic [31:0] enc_vld32(input logic [4:0] vd, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_32, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  function automatic logic [31:0] enc_vst32(input logic [4:0] vs3, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_32, vs3, sxrv_pkg::OPC_STORE_FP};
  endfunction

  function automatic logic [31:0] enc_opv(input logic [5:0] f6, input logic [2:0] f3,
                                          input logic [4:0] vd, input logic [4:0] vs1,
                                          input logic [4:0] vs2);
    logic [2:0] fmt;
    if (f6 == sxrv_pkg::F6_VGATHER)
      return {3'b000, 1'b0, sxrv_pkg::MOP_INDEXED, 1'b1, vs2, vs1, sxrv_pkg::WIDTH_64, vd,
              sxrv_pkg::OPC_LOAD_FP};
    case (f6)
      sxrv_pkg::F6_VFMACC, sxrv_pkg::F6_VFMUL, sxrv_pkg::F6_VFDIV: fmt = sxrv_pkg::F3_OPFVV;
      sxrv_pkg::F6_VMUL:                                          fmt = sxrv_pkg::F3_OPMVV;
      default:                                                    fmt = sxrv_pkg::F3_OPIVV;
    endcase
    return {f6, 1'b1, vs2, vs1, fmt, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  // ------------------------------------------------------------------ memory back door
  task automatic poke64(input int unsigned addr, input logic [63:0] data);
    begin
      @(negedge clk);
      ram_we    = 1'b1;
      ram_addr  = addr & 32'hFFFF_FFF8;
      ram_wdata = data;
      @(negedge clk);
      ram_we = 1'b0;
    end
  endtask

  task automatic pk32(input int unsigned addr, output logic [63:0] data);
    begin
      @(negedge clk);
      ram_addr = addr & 32'hFFFF_FFF8;
      @(negedge clk);
      data = {32'd0, ((addr & 32'd4) != 0) ? ram_rdata[63:32] : ram_rdata[31:0]};
    end
  endtask

  task automatic make_desc_dma(input int unsigned a, input logic [63:0] src, input logic [63:0] dst,
                               input logic [31:0] sstr, input logic [31:0] dstr,
                               input logic [15:0] rows, input logic [15:0] cols,
                               input logic [2:0] elem, input logic [2:0] tag);
    poke64(a,      src);
    poke64(a + 8,  dst);
    poke64(a + 16, {dstr, sstr});
    poke64(a + 24, {8'd0, {5'd0, tag}, 8'd0, {5'd0, elem}, cols, rows});
  endtask

  // ------------------------------------------------------------------ issue and drain
  int unsigned timeouts;
  task automatic issue(input logic [31:0] instr, input logic [7:0] id,
                       input logic [63:0] rs1, input logic [63:0] vl,
                       input logic [63:0] vtype = 64'h0);
    begin
      @(negedge clk);
      i_valid = 1'b1;
      i_instr = instr;
      i_id    = id;
      i_rs1   = rs1;
      i_vl    = vl;
      i_vtype = vtype;
      timeouts = 0;
      do begin
        @(negedge clk);
        timeouts++;
      end while (!(i_accept && i_ready) && timeouts < 2000);
      if (timeouts >= 2000)
        $display("  issue id=%0d: not accepted in 2000 cycles", id);
      i_valid = 1'b0;
      i_vtype = 64'h0;
      @(negedge clk);
    end
  endtask

  task automatic wait_idle(input int unsigned limit);
    int unsigned n = 0;
    while ((!empty || busy) && n < limit) begin
      @(negedge clk);
      n++;
    end
    if (n >= limit) begin
      $display("  wait_idle: timed out after %0d cycles", limit);
      $display("  busy=%b empty=%b viq=%0d mxu_state=%0d mxu_busy=%b",
               busy, empty, viq_count,
               dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.state_q,
               dut.i_backend.mxu_busy_sink);
    end
  endtask

  // ------------------------------------------------------------------ matrices
  int signed mx_a_mat [MX][4];
  int signed mx_b_mat [4][MX];
  int signed mx_c_mat [MX][MX];
  int signed mx_seq_c [MX][MX];
  int signed mx_seq8_c [MX][MX];

  function automatic int signed seq_a(input int unsigned bi, input int unsigned m,
                                     input int unsigned s);
    return int'((m * 3 + 2 * s + 2 * bi) % 7) - 3;
  endfunction

  function automatic int signed seq_b(input int unsigned bi, input int unsigned s,
                                     input int unsigned c);
    return int'((c * 5 + 3 * s + 3 * bi) % 7) - 3;
  endfunction

  initial begin
    logic [63:0] vt32, gotv;
    logic [63:0] bytes0, busy0;
    int unsigned fc0, bad;
    bit ok;

    i_valid  = 1'b0;
    bp_rand_en = 1'b0;
    i_instr  = '0;
    i_id     = '0;
    i_rs1    = '0;
    i_vl     = '0;
    i_vtype  = '0;
    ram_we   = 1'b0;
    ram_addr = '0;
    ram_wdata= '0;
    vt32     = 64'h0000_0000_0000_0010;   // SEW=32, LMUL=1

    repeat (4) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    check("T28 core32 idle after reset", empty && !busy && (viq_count == 0));

    // Independent reference matmul: A is 32 x 4, B is 4 x 32, C = A.B.
    for (int unsigned m = 0; m < MX; m++)
      for (int unsigned s = 0; s < 4; s++)
        mx_a_mat[m][s] = int'((m * 3 + 2 * s) % 7) - 3;
    for (int unsigned s = 0; s < 4; s++)
      for (int unsigned c = 0; c < MX; c++)
        mx_b_mat[s][c] = int'((c * 5 + 3 * s) % 7) - 3;
    for (int unsigned m = 0; m < MX; m++)
      for (int unsigned c = 0; c < MX; c++) begin
        int signed acc;
        acc = 0;
        for (int unsigned s = 0; s < 4; s++)
          acc = acc + mx_a_mat[m][s] * mx_b_mat[s][c];
        mx_c_mat[m][c] = acc;
      end

    // Panel source rows: four K-steps of 32 words (128 B) per operand. The row is 128 B, so at
    // the 64 B AXI beat the feed sees two beats per row and assembles it through its row buffer;
    // the source stride is 128 B so the rows are contiguous in memory.
    for (int unsigned s = 0; s < 4; s++)
      for (int unsigned m = 0; m < MX; m += 2) begin
        logic [31:0] w0, w1;
        w0 = {24'd0, 8'(mx_a_mat[m][s])};
        w1 = {24'd0, 8'(mx_a_mat[m+1][s])};
        poke64(32'h10000 + s * 128 + m * 4, {w1, w0});
      end
    for (int unsigned s = 0; s < 4; s++)
      for (int unsigned c = 0; c < MX; c += 2) begin
        logic [31:0] w0, w1;
        w0 = {24'd0, 8'(mx_b_mat[s][c])};
        w1 = {24'd0, 8'(mx_b_mat[s][c+1])};
        poke64(32'h10200 + s * 128 + c * 4, {w1, w0});
      end

    make_desc_dma(32'h10400, 64'h10000, 64'h40000000, 32'd128, 32'd128,
                  16'd4, 16'd32, 3'd2, 3'd1);
    make_desc_dma(32'h10440, 64'h10200, 64'h40000800, 32'd128, 32'd128,
                  16'd4, 16'd32, 3'd2, 3'd2);

    // Epilogue vector of 512 SEW-32 words (2 KiB = one full register at VLEN 16 384).
    for (int unsigned j = 0; j < 256; j++)
      poke64(32'h18000 + j * 8, {32'd5, 32'd5});
    // Sentinel in the output halves, so an unwritten element cannot pass by looking like zero.
    for (int unsigned j = 0; j < 512; j++)
      poke64(32'h1A000 + j * 8, 64'hDEAD_BEEF_DEAD_BEEF);

    fc0 = fault_cnt;

    // 1. Zeroed acquire of accumulator 0, so C = A.B is independent of reset contents.
    issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd0, 1'b0),
          8'd1, 64'd0, 64'(VL32), vt32);
    wait_idle(80000);
    repeat (3) @(negedge clk);
    check("T28 core32 vmzero acquired accumulator 0", fault_cnt == fc0);

    // 2. DMA A and B panel fills into the expanded operand window.
    issue(enc_dma2d(5'd0), 8'd2, 64'h10400, 64'd0, 64'h0);
    issue(enc_dmawait(3'd1, 5'd0), 8'd3, 64'd0, 64'd0, 64'h0);
    wait_idle(120000);
    issue(enc_dma2d(5'd0), 8'd4, 64'h10440, 64'd0, 64'h0);
    issue(enc_dmawait(3'd2, 5'd0), 8'd5, 64'd0, 64'd0, 64'h0);
    wait_idle(120000);
    repeat (3) @(negedge clk);
    check("T28 core32 A and B panels committed READY",
          (dut.i_backend.mx_feed_panel_state[0] == 3'd2) &&
          (dut.i_backend.mx_feed_panel_state[2] == 3'd2) &&
          (dut.i_backend.mx_feed_commits == 32'd2));

    // 3. One 32 x 32 INT8 pass, four K-steps, load + store residency.
    issue(enc_mmacc_tile(5'd4, 3'd0, 1'b1, 1'b1, 1'b0),
          8'd6, 64'd0, 64'(MX), vt32);
    wait_idle(120000);
    repeat (3) @(negedge clk);
    check("T28 core32 vmmacc completed without fault", fault_cnt == fc0);
    check("T28 core32 panels released at retirement",
          (dut.i_backend.mx_feed_panel_state[0] == 3'd0) &&
          (dut.i_backend.mx_feed_panel_state[2] == 3'd0));
    check("T28 core32 vmmacc ran four FEDP-active cycles",
          dut.i_backend.mxu_fedp_sink == 32'd4);

    // 4. RVV epilogue: load the 512-word constant once, read both 2 KiB half-tiles, add and store.
    bytes0 = 64'(perf_bridge_bytes);
    busy0  = 64'(perf_bridge_busy);
    issue(enc_vld32(5'd20, 5'd0), 8'd7, 64'h18000, 64'(VL32), vt32);
    issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd0, 1'b0),
          8'd8, 64'd0, 64'(VL32), vt32);
    issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd0, 1'b1),
          8'd9, 64'd0, 64'(VL32), vt32);
    wait_idle(160000);
    check("T28 core32 two full-register vmread fills moved 4096 bytes",
          (64'(perf_bridge_bytes) - bytes0) == 64'd4096);
    check("T28 core32 bridge busy cycles observed", 64'(perf_bridge_busy) > busy0);

    issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
          8'd10, 64'd0, 64'(VL32), vt32);
    issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
          8'd11, 64'd0, 64'(VL32), vt32);
    wait_idle(160000);
    issue(enc_vst32(5'd23, 5'd0), 8'd12, 64'h1A000, 64'(VL32), vt32);
    issue(enc_vst32(5'd24, 5'd0), 8'd13, 64'h1A800, 64'(VL32), vt32);
    wait_idle(160000);
    repeat (5) @(negedge clk);

    // 6. Compare every one of the 1024 SEW-32 result words.
    bad = 0;
    for (int unsigned m = 0; m < MX; m++)
      for (int unsigned c = 0; c < MX; c++) begin
        int unsigned addr;
        addr = ((m < 16) ? 32'h1A000 : 32'h1A800) +
               (((m % 16) * MX + c) * 4);
        pk32(addr, gotv);
        if (gotv[31:0] !== 32'(mx_c_mat[m][c] + 5)) begin
          bad++;
          if (bad <= 4)
            $display("  T28 C[%0d][%0d] at %h got %h want %h", m, c, addr,
                     gotv[31:0], 32'(mx_c_mat[m][c] + 5));
        end
      end
    check("T28 core32 full 32x32 GEMM + RVV epilogue stored all 1024 words", bad == 0);
    check("T28 core32 complete path did not fault", fault_cnt == fc0);
    check("T28 core32 bridge counters observed",
          (64'(perf_bridge_busy) > busy0) && (perf_bridge_bytes == 32'd4096));

    $display("  T28 core32: cycles=%0d, bridge_busy=%0d, bridge_bytes=%0d, copy=%0d, dispatch=%0d, elem=%0d",
             cyc, perf_bridge_busy, perf_bridge_bytes, perf_bridge_copy_cycles,
             perf_dispatch, perf_elem);

    // --------------------------- T29 32 x 32 packed INT8 vs expanded differential
    // The packed window (+0x1000) is a contiguous byte stream per operand: four K-steps x 32 rows
    // = 128 B, which the feed expands into four 32-word panel steps. The expanded path is
    // 4 rows x 128 B = 512 B per operand, so the DMA byte count should fall 4x while both GEMMs
    // produce the same 1 024-word result.
    begin
      logic [63:0] got;
      logic [63:0] pack_a, pack_b;
      int unsigned fc0, commits0, aborts0, db0, db_exp, db_pack, bytes0;
      int unsigned bad_exp, bad_pack;
      fc0 = fault_cnt;
      commits0 = dut.i_backend.mx_feed_commits;
      aborts0  = dut.i_backend.mx_feed_aborts;

      for (int unsigned s = 0; s < 4; s++)
        for (int unsigned g = 0; g < 4; g++) begin
          for (int unsigned b = 0; b < 8; b++) begin
            pack_a[b*8 +: 8] = 8'(mx_a_mat[g*8 + b][s]);
            pack_b[b*8 +: 8] = 8'(mx_b_mat[s][g*8 + b]);
          end
          poke64(32'h10500 + s * 32 + g * 8, pack_a);
          poke64(32'h10580 + s * 32 + g * 8, pack_b);
        end
      make_desc_dma(32'h10600, 64'h10000, 64'h40000000, 32'd128, 32'd128,
                    16'd4, 16'd32, 3'd2, 3'd3);
      make_desc_dma(32'h10640, 64'h10200, 64'h40000800, 32'd128, 32'd128,
                    16'd4, 16'd32, 3'd2, 3'd4);
      make_desc_dma(32'h10680, 64'h10500, 64'h40001000, 32'd0, 32'd0,
                    16'd1, 16'd128, 3'd0, 3'd3);
      make_desc_dma(32'h106C0, 64'h10580, 64'h40001800, 32'd0, 32'd0,
                    16'd1, 16'd128, 3'd0, 3'd4);

      // Expanded reference GEMM on accumulator 1.
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd1, 1'b0),
            8'd14, 64'd0, 64'(VL32), vt32);
      wait_idle(80000);
      db0 = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes;
      issue(enc_dma2d(5'd0), 8'd15, 64'h10600, 64'd0, 64'h0);
      issue(enc_dmawait(3'd3, 5'd0), 8'd16, 64'd0, 64'd0, 64'h0);
      issue(enc_dma2d(5'd0), 8'd17, 64'h10640, 64'd0, 64'h0);
      issue(enc_dmawait(3'd4, 5'd0), 8'd18, 64'd0, 64'd0, 64'h0);
      wait_idle(80000);
      db_exp = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes - db0;
      repeat (3) @(negedge clk);
      check("T29 expanded panels committed READY",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd2) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd2) &&
            (dut.i_backend.mx_feed_commits == commits0 + 32'd2) &&
            (dut.i_backend.mx_feed_aborts == aborts0));
      issue(enc_mmacc_tile(5'd4, 3'd1, 1'b1, 1'b1, 1'b0),
            8'd19, 64'd0, 64'(MX), vt32);
      wait_idle(80000);
      repeat (3) @(negedge clk);
      check("T29 expanded GEMM completed without fault", fault_cnt == fc0);
      check("T29 expanded panels released at retirement",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd0));

      bytes0 = perf_bridge_bytes;
      issue(enc_vld32(5'd20, 5'd0), 8'd20, 64'h18000, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd1, 1'b0),
            8'd21, 64'd0, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd1, 1'b1),
            8'd22, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      check("T29 expanded vmread fills moved 4096 bytes",
            (perf_bridge_bytes - bytes0) == 32'd4096);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
            8'd23, 64'd0, 64'(VL32), vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
            8'd24, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      issue(enc_vst32(5'd23, 5'd0), 8'd25, 64'h1C000, 64'(VL32), vt32);
      issue(enc_vst32(5'd24, 5'd0), 8'd26, 64'h1C800, 64'(VL32), vt32);
      wait_idle(160000);
      repeat (5) @(negedge clk);
      bad_exp = 0;
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int unsigned addr;
          addr = ((m < 16) ? 32'h1C000 : 32'h1C800) +
                 (((m % 16) * MX + c) * 4);
          pk32(addr, got);
          if (got[31:0] !== 32'(mx_c_mat[m][c] + 5)) bad_exp++;
        end
      check("T29 expanded 32x32 result matches reference", bad_exp == 0);

      // Packed GEMM on accumulator 2.
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd2, 1'b0),
            8'd27, 64'd0, 64'(VL32), vt32);
      wait_idle(80000);
      db0 = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes;
      issue(enc_dma2d(5'd0), 8'd28, 64'h10680, 64'd0, 64'h0);
      issue(enc_dmawait(3'd3, 5'd0), 8'd29, 64'd0, 64'd0, 64'h0);
      issue(enc_dma2d(5'd0), 8'd30, 64'h106C0, 64'd0, 64'h0);
      issue(enc_dmawait(3'd4, 5'd0), 8'd31, 64'd0, 64'd0, 64'h0);
      wait_idle(80000);
      db_pack = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes - db0;
      repeat (3) @(negedge clk);
      check("T29 packed panels committed READY",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd2) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd2) &&
            (dut.i_backend.mx_feed_commits == commits0 + 32'd4) &&
            (dut.i_backend.mx_feed_aborts == aborts0));
      issue(enc_mmacc_tile(5'd4, 3'd2, 1'b1, 1'b1, 1'b0),
            8'd32, 64'd0, 64'(MX), vt32);
      wait_idle(80000);
      repeat (3) @(negedge clk);
      check("T29 packed GEMM completed without fault", fault_cnt == fc0);
      check("T29 packed panels released at retirement",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd0));

      bytes0 = perf_bridge_bytes;
      issue(enc_vld32(5'd20, 5'd0), 8'd33, 64'h18000, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd2, 1'b0),
            8'd34, 64'd0, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd2, 1'b1),
            8'd35, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      check("T29 packed vmread fills moved 4096 bytes",
            (perf_bridge_bytes - bytes0) == 32'd4096);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
            8'd36, 64'd0, 64'(VL32), vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
            8'd37, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      issue(enc_vst32(5'd23, 5'd0), 8'd38, 64'h1D000, 64'(VL32), vt32);
      issue(enc_vst32(5'd24, 5'd0), 8'd39, 64'h1D800, 64'(VL32), vt32);
      wait_idle(160000);
      repeat (5) @(negedge clk);
      bad_pack = 0;
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int unsigned addr;
          addr = ((m < 16) ? 32'h1D000 : 32'h1D800) +
                 (((m % 16) * MX + c) * 4);
          pk32(addr, got);
          if (got[31:0] !== 32'(mx_c_mat[m][c] + 5)) bad_pack++;
        end
      check("T29 packed 32x32 result matches reference and expanded path", bad_pack == 0);
      check("T29 packed INT8 delivery reduced DMA bytes 4x",
            (db_exp == 32'd1024) && (db_pack == 32'd256));
      check("T29 packed path remained fault-free", fault_cnt == fc0);
      $display("  T29 packed INT8: expanded DMA=%0d bytes, packed DMA=%0d bytes, bad_exp=%0d, bad_pack=%0d",
               db_exp, db_pack, bad_exp, bad_pack);
    end

    // --------------------------- T30 32 x 32 A/B double-buffer steady ping-pong
    // Sixteen resident store=0 K-blocks use alternating panel 0/1; the program issues the next
    // block's A/B descriptor pair before the current vmmacc, waits for that pair's B completion
    // and fences before the next pass. Clean and random-AXI-backpressure phases both check all
    // 1 024 words against sum_{i=0..15} A_i B_i.
    begin
      int unsigned fc0, d0, t0, fedp0, reload0, cyc0, stalls0, dbytes0, ov0;
      int unsigned dma_busy0, mxu_busy0;
      int unsigned fedp_delta, reload_delta, block_cycles, stalls_delta, dbytes_delta;
      int unsigned ov_delta, dma_busy_delta, mxu_busy_delta, wall_cycles, steady_interval;
      int unsigned bad, base;
      logic [63:0] got;
      int unsigned stall0;

      // Build the 16-block reference C = sum A_i B_i.
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int signed acc;
          acc = 0;
          for (int unsigned bi = 0; bi < 16; bi++)
            for (int unsigned s = 0; s < 4; s++)
              acc = acc + seq_a(bi, m, s) * seq_b(bi, s, c);
          mx_seq_c[m][c] = acc;
        end

      // Source matrices for all 16 blocks and their alternating-panel descriptors.
      for (int unsigned bi = 0; bi < 16; bi++) begin
        for (int unsigned s = 0; s < 4; s++) begin
          for (int unsigned m = 0; m < MX; m += 2) begin
            logic [31:0] w0, w1;
            w0 = {24'd0, 8'(seq_a(bi, m, s))};
            w1 = {24'd0, 8'(seq_a(bi, m + 1, s))};
            poke64(32'h20000 + bi * 512 + s * 128 + m * 4, {w1, w0});
          end
          for (int unsigned c = 0; c < MX; c += 2) begin
            logic [31:0] w0, w1;
            w0 = {24'd0, 8'(seq_b(bi, s, c))};
            w1 = {24'd0, 8'(seq_b(bi, s, c + 1))};
            poke64(32'h24000 + bi * 512 + s * 128 + c * 4, {w1, w0});
          end
        end
        make_desc_dma(32'h28000 + bi * 128, 64'(32'h20000 + bi * 512),
                      ((bi & 1) != 0) ? 64'h40000400 : 64'h40000000,
                      32'd128, 32'd128, 16'd4, 16'd32, 3'd2, 3'd0);
        make_desc_dma(32'h28040 + bi * 128, 64'(32'h24000 + bi * 512),
                      ((bi & 1) != 0) ? 64'h40000C00 : 64'h40000800,
                      32'd128, 32'd128, 16'd4, 16'd32, 3'd2, 3'd1);
      end

      // Clean steady phase.
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
            8'd60, 64'd0, 64'(VL32), vt32);
      wait_idle(80000);
      repeat (3) @(negedge clk);
      fc0 = fault_cnt;
      d0 = mxu_done_seq_q;
      t0 = cyc;
      fedp0 = dut.i_backend.mxu_fedp_sink;
      reload0 = dut.i_backend.mxu_reload_sink;
      cyc0 = dut.i_backend.mxu_cycles_sink;
      stalls0 = dut.i_backend.mx_feed_stalls;
      dbytes0 = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes;
      ov0 = dma_mxu_overlap_q;
      dma_busy0 = dma_busy_cycles_q;
      mxu_busy0 = mxu_busy_cycles_q;
      issue(enc_dma2d(5'd0), 8'd61, 64'h28000, 64'd0, 64'h0);
      issue(enc_dma2d(5'd0), 8'd62, 64'h28040, 64'd0, 64'h0);
      issue(enc_dmawait(3'd0, 5'd0), 8'd63, 64'd0, 64'd0, 64'h0);
      issue(enc_dmawait(3'd1, 5'd0), 8'd64, 64'd0, 64'd0, 64'h0);
      issue(enc_fence(), 8'd65, 64'd0, 64'd0, 64'h0);
      for (int unsigned bi = 0; bi < 16; bi++) begin
        base = 66 + bi * 6;
        if (bi < 15) begin
          issue(enc_dma2d(5'd0), 8'(base), 64'h28000 + ((64'(bi) + 64'd1) * 64'd128), 64'd0, 64'h0);
          issue(enc_dma2d(5'd0), 8'(base + 1), 64'h28040 + ((64'(bi) + 64'd1) * 64'd128), 64'd0, 64'h0);
        end
        issue(enc_mmacc_tile(5'd4, 3'd3, 1'b0, (bi == 0), 1'(bi & 1)),
              8'(base + 2), 64'd0, 64'(MX), vt32);
        if (bi < 15) begin
          issue(enc_dmawait(3'd0, 5'd0), 8'(base + 3), 64'd0, 64'd0, 64'h0);
          issue(enc_dmawait(3'd1, 5'd0), 8'(base + 4), 64'd0, 64'd0, 64'h0);
          issue(enc_fence(), 8'(base + 5), 64'd0, 64'd0, 64'h0);
        end
      end
      wait_idle(80000);
      repeat (3) @(negedge clk);
      fedp_delta = dut.i_backend.mxu_fedp_sink - fedp0;
      reload_delta = dut.i_backend.mxu_reload_sink - reload0;
      block_cycles = dut.i_backend.mxu_cycles_sink - cyc0;
      stalls_delta = dut.i_backend.mx_feed_stalls - stalls0;
      dbytes_delta = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes - dbytes0;
      ov_delta = dma_mxu_overlap_q - ov0;
      dma_busy_delta = dma_busy_cycles_q - dma_busy0;
      mxu_busy_delta = mxu_busy_cycles_q - mxu_busy0;
      wall_cycles = cyc - t0;
      steady_interval = (mxu_done_cyc_q[d0 + 15] - mxu_done_cyc_q[d0 + 2]) / 13;
      check("T30 clean 16-block ping-pong raised no fault", fault_cnt == fc0);
      check("T30 clean sixteen explicit-panel vmmaccs completed",
            mxu_done_seq_q >= d0 + 16);
      check("T30 clean FEDP active cycles are 16 x k=4", fedp_delta == 64);
      check("T30 clean resident ping-pong caused no auto-reload", reload_delta == 0);
      check("T30 clean panel ping-pong freed all four buffers",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[1] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[3] == 3'd0));
      check("T30 clean feed stalls stayed zero", stalls_delta == 0);
      check("T30 clean panel delivery bytes are 16 x 1024", dbytes_delta == 16 * 1024);
      check("T30 clean DMA and MXU overlapped", ov_delta > 0);
      check("T30 clean overlap covers meaningful MXU busy time",
            (mxu_busy_delta != 0) && (ov_delta * 2 >= mxu_busy_delta));

      issue(enc_vld32(5'd20, 5'd0), 8'd160, 64'h18000, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd3, 1'b0),
            8'd161, 64'd0, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd3, 1'b1),
            8'd162, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
            8'd163, 64'd0, 64'(VL32), vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
            8'd164, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      issue(enc_vst32(5'd23, 5'd0), 8'd165, 64'h30000, 64'(VL32), vt32);
      issue(enc_vst32(5'd24, 5'd0), 8'd166, 64'h30800, 64'(VL32), vt32);
      wait_idle(160000);
      repeat (5) @(negedge clk);
      bad = 0;
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int unsigned addr;
          addr = ((m < 16) ? 32'h30000 : 32'h30800) +
                 (((m % 16) * MX + c) * 4);
          pk32(addr, got);
          if (got[31:0] !== 32'(mx_seq_c[m][c] + 5)) bad++;
        end
      check("T30 clean 16-block result matches reference", bad == 0);
      check("T30 clean block cycles are 16 x k=4", block_cycles == 64);
      $display("  T30 clean double-buffer: wall=%0d cycles, steady=%0d cycles/block, block_cycles=%0d, dma_busy=%0d, mxu_busy=%0d, overlap=%0d (%0d%%), feed_stall=%0d, DMA bytes=%0d, FEDP=%0d",
               wall_cycles, steady_interval, block_cycles, dma_busy_delta, mxu_busy_delta,
               ov_delta, (mxu_busy_delta != 0) ? (ov_delta * 100 / mxu_busy_delta) : 0,
               stalls_delta, dbytes_delta, fedp_delta);

      // Random-backpressure phase: same 16 blocks, both AXI ports gated pseudo-randomly.
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
            8'd0, 64'd0, 64'(VL32), vt32);
      wait_idle(80000);
      repeat (3) @(negedge clk);
      fc0 = fault_cnt;
      d0 = mxu_done_seq_q;
      t0 = cyc;
      fedp0 = dut.i_backend.mxu_fedp_sink;
      reload0 = dut.i_backend.mxu_reload_sink;
      cyc0 = dut.i_backend.mxu_cycles_sink;
      stalls0 = dut.i_backend.mx_feed_stalls;
      dbytes0 = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes;
      ov0 = dma_mxu_overlap_q;
      dma_busy0 = dma_busy_cycles_q;
      mxu_busy0 = mxu_busy_cycles_q;
      stall0 = bp_stall_q;
      bp_rand_en = 1'b1;
      issue(enc_dma2d(5'd0), 8'd1, 64'h28000, 64'd0, 64'h0);
      issue(enc_dma2d(5'd0), 8'd2, 64'h28040, 64'd0, 64'h0);
      issue(enc_dmawait(3'd0, 5'd0), 8'd3, 64'd0, 64'd0, 64'h0);
      issue(enc_dmawait(3'd1, 5'd0), 8'd4, 64'd0, 64'd0, 64'h0);
      issue(enc_fence(), 8'd5, 64'd0, 64'd0, 64'h0);
      for (int unsigned bi = 0; bi < 16; bi++) begin
        base = 6 + bi * 6;
        if (bi < 15) begin
          issue(enc_dma2d(5'd0), 8'(base), 64'h28000 + ((64'(bi) + 64'd1) * 64'd128), 64'd0, 64'h0);
          issue(enc_dma2d(5'd0), 8'(base + 1), 64'h28040 + ((64'(bi) + 64'd1) * 64'd128), 64'd0, 64'h0);
        end
        issue(enc_mmacc_tile(5'd4, 3'd3, 1'b0, (bi == 0), 1'(bi & 1)),
              8'(base + 2), 64'd0, 64'(MX), vt32);
        if (bi < 15) begin
          issue(enc_dmawait(3'd0, 5'd0), 8'(base + 3), 64'd0, 64'd0, 64'h0);
          issue(enc_dmawait(3'd1, 5'd0), 8'(base + 4), 64'd0, 64'd0, 64'h0);
          issue(enc_fence(), 8'(base + 5), 64'd0, 64'd0, 64'h0);
        end
      end
      wait_idle(160000);
      repeat (3) @(negedge clk);
      fedp_delta = dut.i_backend.mxu_fedp_sink - fedp0;
      reload_delta = dut.i_backend.mxu_reload_sink - reload0;
      block_cycles = dut.i_backend.mxu_cycles_sink - cyc0;
      stalls_delta = dut.i_backend.mx_feed_stalls - stalls0;
      dbytes_delta = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes - dbytes0;
      ov_delta = dma_mxu_overlap_q - ov0;
      dma_busy_delta = dma_busy_cycles_q - dma_busy0;
      mxu_busy_delta = mxu_busy_cycles_q - mxu_busy0;
      wall_cycles = cyc - t0;
      steady_interval = (mxu_done_cyc_q[d0 + 15] - mxu_done_cyc_q[d0 + 2]) / 13;
      check("T30 random-BP sixteen-block ping-pong raised no fault", fault_cnt == fc0);
      check("T30 random-BP sixteen explicit-panel vmmaccs completed",
            mxu_done_seq_q >= d0 + 16);
      check("T30 random-BP FEDP active cycles are 16 x k=4", fedp_delta == 64);
      check("T30 random-BP resident ping-pong caused no auto-reload", reload_delta == 0);
      check("T30 random-BP panels were all freed",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[1] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[3] == 3'd0));
      check("T30 random-BP panel delivery bytes are 16 x 1024",
            dbytes_delta == 16 * 1024);
      check("T30 random-BP DMA and MXU overlapped", ov_delta > 0);

      issue(enc_vld32(5'd20, 5'd0), 8'd100, 64'h18000, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd3, 1'b0),
            8'd101, 64'd0, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd3, 1'b1),
            8'd102, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
            8'd103, 64'd0, 64'(VL32), vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
            8'd104, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      issue(enc_vst32(5'd23, 5'd0), 8'd105, 64'h31000, 64'(VL32), vt32);
      issue(enc_vst32(5'd24, 5'd0), 8'd106, 64'h31800, 64'(VL32), vt32);
      wait_idle(160000);
      repeat (5) @(negedge clk);
      bp_rand_en = 1'b0;
      repeat (5) @(negedge clk);
      check("T30 random-BP backpressure blocked at least one channel cycle",
            bp_stall_q > stall0);
      bad = 0;
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int unsigned addr;
          addr = ((m < 16) ? 32'h31000 : 32'h31800) +
                 (((m % 16) * MX + c) * 4);
          pk32(addr, got);
          if (got[31:0] !== 32'(mx_seq_c[m][c] + 5)) bad++;
        end
      check("T30 random-BP 16-block result matches reference", bad == 0);
      check("T30 random-BP complete path remained fault-free", fault_cnt == fc0);
      check("T30 random-BP block cycles are 16 x k=4", block_cycles == 64);
      $display("  T30 random-BP double-buffer: wall=%0d cycles, steady=%0d cycles/block, block_cycles=%0d, stall=%0d, dma_busy=%0d, mxu_busy=%0d, overlap=%0d, feed_stall=%0d, DMA bytes=%0d, FEDP=%0d",
               wall_cycles, steady_interval, block_cycles, bp_stall_q - stall0,
               dma_busy_delta, mxu_busy_delta, ov_delta, stalls_delta,
               dbytes_delta, fedp_delta);
    end

    // --------------------------- T31 32 x 32 packed A/B double-buffer ping-pong
    // The sustained double-buffer loop again alternates panel 0/1 over 16 blocks, but every
    // block's A and B operand is delivered as a 128 B packed byte stream in the +0x1000 window
    // and expanded by the feed. This is the combination the two delivery features have to
    // sustain in production: packed refill of the idle panel while the active panel computes,
    // with all 1 024 result words checked against the same sum_{i=0..15} A_i B_i reference.
    begin
      logic [63:0] got, pack_a, pack_b;
      int unsigned fc0, d0, t0, fedp0, reload0, cyc0, stalls0, dbytes0, ov0;
      int unsigned dma_busy0, mxu_busy0;
      int unsigned fedp_delta, reload_delta, block_cycles, stalls_delta, dbytes_delta;
      int unsigned ov_delta, dma_busy_delta, mxu_busy_delta, wall_cycles, steady_interval;
      int unsigned bad, base;

      // Packed sources: 16 blocks x (4 K-steps x 32 bytes) = 2 KiB per operand; descriptors use
      // the +0x1000 window with alternating panel 0/1 destinations.
      for (int unsigned bi = 0; bi < 16; bi++) begin
        for (int unsigned s = 0; s < 4; s++)
          for (int unsigned g = 0; g < 4; g++) begin
            for (int unsigned b = 0; b < 8; b++) begin
              pack_a[b*8 +: 8] = 8'(seq_a(bi, g*8 + b, s));
              pack_b[b*8 +: 8] = 8'(seq_b(bi, s, g*8 + b));
            end
            poke64(32'h22000 + bi * 128 + s * 32 + g * 8, pack_a);
            poke64(32'h26000 + bi * 128 + s * 32 + g * 8, pack_b);
          end
        make_desc_dma(32'h28800 + bi * 128, 64'(32'h22000 + bi * 128),
                      ((bi & 1) != 0) ? 64'h40001400 : 64'h40001000,
                      32'd0, 32'd0, 16'd1, 16'd128, 3'd0, 3'd0);
        make_desc_dma(32'h28840 + bi * 128, 64'(32'h26000 + bi * 128),
                      ((bi & 1) != 0) ? 64'h40001C00 : 64'h40001800,
                      32'd0, 32'd0, 16'd1, 16'd128, 3'd0, 3'd1);
      end

      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
            8'd110, 64'd0, 64'(VL32), vt32);
      wait_idle(80000);
      repeat (3) @(negedge clk);
      fc0 = fault_cnt;
      d0 = mxu_done_seq_q;
      t0 = cyc;
      fedp0 = dut.i_backend.mxu_fedp_sink;
      reload0 = dut.i_backend.mxu_reload_sink;
      cyc0 = dut.i_backend.mxu_cycles_sink;
      stalls0 = dut.i_backend.mx_feed_stalls;
      dbytes0 = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes;
      ov0 = dma_mxu_overlap_q;
      dma_busy0 = dma_busy_cycles_q;
      mxu_busy0 = mxu_busy_cycles_q;
      issue(enc_dma2d(5'd0), 8'd111, 64'h28800, 64'd0, 64'h0);
      issue(enc_dma2d(5'd0), 8'd112, 64'h28840, 64'd0, 64'h0);
      issue(enc_dmawait(3'd0, 5'd0), 8'd113, 64'd0, 64'd0, 64'h0);
      issue(enc_dmawait(3'd1, 5'd0), 8'd114, 64'd0, 64'd0, 64'h0);
      issue(enc_fence(), 8'd115, 64'd0, 64'd0, 64'h0);
      for (int unsigned bi = 0; bi < 16; bi++) begin
        base = 116 + bi * 6;
        if (bi < 15) begin
          issue(enc_dma2d(5'd0), 8'(base), 64'h28800 + ((64'(bi) + 64'd1) * 64'd128), 64'd0, 64'h0);
          issue(enc_dma2d(5'd0), 8'(base + 1), 64'h28840 + ((64'(bi) + 64'd1) * 64'd128), 64'd0, 64'h0);
        end
        issue(enc_mmacc_tile(5'd4, 3'd3, 1'b0, (bi == 0), 1'(bi & 1)),
              8'(base + 2), 64'd0, 64'(MX), vt32);
        if (bi < 15) begin
          issue(enc_dmawait(3'd0, 5'd0), 8'(base + 3), 64'd0, 64'd0, 64'h0);
          issue(enc_dmawait(3'd1, 5'd0), 8'(base + 4), 64'd0, 64'd0, 64'h0);
          issue(enc_fence(), 8'(base + 5), 64'd0, 64'd0, 64'h0);
        end
      end
      wait_idle(80000);
      repeat (3) @(negedge clk);
      fedp_delta = dut.i_backend.mxu_fedp_sink - fedp0;
      reload_delta = dut.i_backend.mxu_reload_sink - reload0;
      block_cycles = dut.i_backend.mxu_cycles_sink - cyc0;
      stalls_delta = dut.i_backend.mx_feed_stalls - stalls0;
      dbytes_delta = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes - dbytes0;
      ov_delta = dma_mxu_overlap_q - ov0;
      dma_busy_delta = dma_busy_cycles_q - dma_busy0;
      mxu_busy_delta = mxu_busy_cycles_q - mxu_busy0;
      wall_cycles = cyc - t0;
      steady_interval = (mxu_done_cyc_q[d0 + 15] - mxu_done_cyc_q[d0 + 2]) / 13;
      check("T31 packed double-buffer 16-block ping-pong raised no fault", fault_cnt == fc0);
      check("T31 packed double-buffer sixteen explicit-panel vmmaccs completed",
            mxu_done_seq_q >= d0 + 16);
      check("T31 packed double-buffer FEDP active cycles are 16 x k=4", fedp_delta == 64);
      check("T31 packed double-buffer resident ping-pong caused no auto-reload", reload_delta == 0);
      check("T31 packed double-buffer freed all four panel buffers",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[1] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[3] == 3'd0));
      check("T31 packed double-buffer delivered 16 x 256 DMA bytes",
            dbytes_delta == 16 * 256);
      check("T31 packed double-buffer DMA and MXU overlapped", ov_delta > 0);
      check("T31 packed double-buffer overlap covers meaningful MXU busy time",
            (mxu_busy_delta != 0) && (ov_delta * 2 >= mxu_busy_delta));
      check("T31 packed double-buffer block cycles are 16 x k=4", block_cycles == 64);

      issue(enc_vld32(5'd20, 5'd0), 8'd210, 64'h18000, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd3, 1'b0),
            8'd211, 64'd0, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd3, 1'b1),
            8'd212, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
            8'd213, 64'd0, 64'(VL32), vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
            8'd214, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      issue(enc_vst32(5'd23, 5'd0), 8'd215, 64'h32000, 64'(VL32), vt32);
      issue(enc_vst32(5'd24, 5'd0), 8'd216, 64'h32800, 64'(VL32), vt32);
      wait_idle(160000);
      repeat (5) @(negedge clk);
      bad = 0;
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int unsigned addr;
          addr = ((m < 16) ? 32'h32000 : 32'h32800) +
                 (((m % 16) * MX + c) * 4);
          pk32(addr, got);
          if (got[31:0] !== 32'(mx_seq_c[m][c] + 5)) bad++;
        end
      check("T31 packed double-buffer 16-block result matches reference", bad == 0);
      check("T31 packed double-buffer complete path remained fault-free", fault_cnt == fc0);
      $display("  T31 packed double-buffer: wall=%0d cycles, steady=%0d cycles/block, block_cycles=%0d, dma_busy=%0d, mxu_busy=%0d, overlap=%0d (%0d%%), feed_stall=%0d, DMA bytes=%0d, FEDP=%0d",
               wall_cycles, steady_interval, block_cycles, dma_busy_delta, mxu_busy_delta,
               ov_delta, (mxu_busy_delta != 0) ? (ov_delta * 100 / mxu_busy_delta) : 0,
               stalls_delta, dbytes_delta, fedp_delta);
    end

    // --------------------------- T32 K=8 comparison of the 32 x 32 packed double-buffer loop
    // Same sixteen-block packed ping-pong as T31, with k = 8 words instead of 4 (256 B per
    // operand, 512 B per pair). This is the first two-point measurement of the fixed per-K-block
    // control/descriptor overhead against the ideal 64 B/cycle packed load rate.
    begin
      logic [63:0] got, pack_a, pack_b;
      int unsigned fc0, d0, t0, fedp0, reload0, cyc0, stalls0, dbytes0, ov0;
      int unsigned dma_busy0, mxu_busy0;
      int unsigned fedp_delta, reload_delta, block_cycles, stalls_delta, dbytes_delta;
      int unsigned ov_delta, dma_busy_delta, mxu_busy_delta, wall_cycles, steady_interval;
      int unsigned bad, base;

      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int signed acc;
          acc = 0;
          for (int unsigned bi = 0; bi < 16; bi++)
            for (int unsigned s = 0; s < 8; s++)
              acc = acc + seq_a(bi, m, s) * seq_b(bi, s, c);
          mx_seq8_c[m][c] = acc;
        end

      // Packed K=8 sources: 16 blocks x (8 K-steps x 32 bytes) = 4 KiB per operand. Descriptors
      // occupy 64 B slots at 0x2C000; the source and descriptor regions are disjoint from T31.
      for (int unsigned bi = 0; bi < 16; bi++) begin
        for (int unsigned s = 0; s < 8; s++)
          for (int unsigned g = 0; g < 4; g++) begin
            for (int unsigned b = 0; b < 8; b++) begin
              pack_a[b*8 +: 8] = 8'(seq_a(bi, g*8 + b, s));
              pack_b[b*8 +: 8] = 8'(seq_b(bi, s, g*8 + b));
            end
            poke64(32'h2A000 + bi * 256 + s * 32 + g * 8, pack_a);
            poke64(32'h2B000 + bi * 256 + s * 32 + g * 8, pack_b);
          end
        make_desc_dma(32'h2C000 + bi * 128, 64'(32'h2A000 + bi * 256),
                      ((bi & 1) != 0) ? 64'h40001400 : 64'h40001000,
                      32'd0, 32'd0, 16'd1, 16'd256, 3'd0, 3'd0);
        make_desc_dma(32'h2C040 + bi * 128, 64'(32'h2B000 + bi * 256),
                      ((bi & 1) != 0) ? 64'h40001C00 : 64'h40001800,
                      32'd0, 32'd0, 16'd1, 16'd256, 3'd0, 3'd1);
      end

      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
            8'd0, 64'd0, 64'(VL32), vt32);
      wait_idle(80000);
      repeat (3) @(negedge clk);
      fc0 = fault_cnt;
      d0 = mxu_done_seq_q;
      t0 = cyc;
      fedp0 = dut.i_backend.mxu_fedp_sink;
      reload0 = dut.i_backend.mxu_reload_sink;
      cyc0 = dut.i_backend.mxu_cycles_sink;
      stalls0 = dut.i_backend.mx_feed_stalls;
      dbytes0 = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes;
      ov0 = dma_mxu_overlap_q;
      dma_busy0 = dma_busy_cycles_q;
      mxu_busy0 = mxu_busy_cycles_q;
      issue(enc_dma2d(5'd0), 8'd1, 64'h2C000, 64'd0, 64'h0);
      issue(enc_dma2d(5'd0), 8'd2, 64'h2C040, 64'd0, 64'h0);
      issue(enc_dmawait(3'd0, 5'd0), 8'd3, 64'd0, 64'd0, 64'h0);
      issue(enc_dmawait(3'd1, 5'd0), 8'd4, 64'd0, 64'd0, 64'h0);
      issue(enc_fence(), 8'd5, 64'd0, 64'd0, 64'h0);
      for (int unsigned bi = 0; bi < 16; bi++) begin
        base = 6 + bi * 6;
        if (bi < 15) begin
          issue(enc_dma2d(5'd0), 8'(base), 64'h2C000 + ((64'(bi) + 64'd1) * 64'd128), 64'd0, 64'h0);
          issue(enc_dma2d(5'd0), 8'(base + 1), 64'h2C040 + ((64'(bi) + 64'd1) * 64'd128), 64'd0, 64'h0);
        end
        issue(enc_mmacc_tile(5'd8, 3'd3, 1'b0, (bi == 0), 1'(bi & 1)),
              8'(base + 2), 64'd0, 64'(MX), vt32);
        if (bi < 15) begin
          issue(enc_dmawait(3'd0, 5'd0), 8'(base + 3), 64'd0, 64'd0, 64'h0);
          issue(enc_dmawait(3'd1, 5'd0), 8'(base + 4), 64'd0, 64'd0, 64'h0);
          issue(enc_fence(), 8'(base + 5), 64'd0, 64'd0, 64'h0);
        end
      end
      wait_idle(80000);
      repeat (3) @(negedge clk);
      fedp_delta = dut.i_backend.mxu_fedp_sink - fedp0;
      reload_delta = dut.i_backend.mxu_reload_sink - reload0;
      block_cycles = dut.i_backend.mxu_cycles_sink - cyc0;
      stalls_delta = dut.i_backend.mx_feed_stalls - stalls0;
      dbytes_delta = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes - dbytes0;
      ov_delta = dma_mxu_overlap_q - ov0;
      dma_busy_delta = dma_busy_cycles_q - dma_busy0;
      mxu_busy_delta = mxu_busy_cycles_q - mxu_busy0;
      wall_cycles = cyc - t0;
      steady_interval = (mxu_done_cyc_q[d0 + 15] - mxu_done_cyc_q[d0 + 2]) / 13;
      check("T32 K=8 packed double-buffer raised no fault", fault_cnt == fc0);
      check("T32 K=8 sixteen explicit-panel vmmaccs completed",
            mxu_done_seq_q >= d0 + 16);
      check("T32 K=8 FEDP active cycles are 16 x k=8", fedp_delta == 128);
      check("T32 K=8 resident ping-pong caused no auto-reload", reload_delta == 0);
      check("T32 K=8 freed all four panel buffers",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[1] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[3] == 3'd0));
      check("T32 K=8 delivered 16 x 512 DMA bytes", dbytes_delta == 16 * 512);
      check("T32 K=8 DMA and MXU overlapped", ov_delta > 0);
      check("T32 K=8 overlap covers meaningful MXU busy time",
            (mxu_busy_delta != 0) && (ov_delta * 2 >= mxu_busy_delta));
      check("T32 K=8 block cycles are 16 x k=8", block_cycles == 128);

      issue(enc_vld32(5'd20, 5'd0), 8'd100, 64'h18000, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd3, 1'b0),
            8'd101, 64'd0, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd3, 1'b1),
            8'd102, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
            8'd103, 64'd0, 64'(VL32), vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
            8'd104, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      issue(enc_vst32(5'd23, 5'd0), 8'd105, 64'h2D000, 64'(VL32), vt32);
      issue(enc_vst32(5'd24, 5'd0), 8'd106, 64'h2D800, 64'(VL32), vt32);
      wait_idle(160000);
      repeat (5) @(negedge clk);
      bad = 0;
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int unsigned addr;
          addr = ((m < 16) ? 32'h2D000 : 32'h2D800) +
                 (((m % 16) * MX + c) * 4);
          pk32(addr, got);
          if (got[31:0] !== 32'(mx_seq8_c[m][c] + 5)) bad++;
        end
      check("T32 K=8 packed double-buffer 16-block result matches reference", bad == 0);
      check("T32 K=8 packed double-buffer complete path remained fault-free", fault_cnt == fc0);
      $display("  T32 packed K=8 double-buffer: wall=%0d cycles, steady=%0d cycles/block, block_cycles=%0d, dma_busy=%0d, mxu_busy=%0d, overlap=%0d (%0d%%), feed_stall=%0d, DMA bytes=%0d, FEDP=%0d",
               wall_cycles, steady_interval, block_cycles, dma_busy_delta, mxu_busy_delta,
               ov_delta, (mxu_busy_delta != 0) ? (ov_delta * 100 / mxu_busy_delta) : 0,
               stalls_delta, dbytes_delta, fedp_delta);
    end

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_core32: %0d failure(s)", errors);
    $finish;
  end

endmodule

`endif // TB_SXRV_CORE32_SV
