// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Full 32 x 32 core-level end-to-end tests (reports/16 T28-T46).
//
// This is the die geometry, not the reduced 8 x 8 simulation tile: eight lanes, ELEMS = 32
// (VLEN = 16 384 bits), and the matrix unit built with MX_N = 32. T28-T32 cover the explicit
// DMA/panel double-buffer programs:
//
//   T28 expanded DMA -> A/B panels -> one 32 x 32 INT8 GEMM -> RVV epilogue -> stores;
//   T29 packed INT8 differential against expanded delivery;
//   T30 sixteen resident blocks with explicit A/B panel double buffering, clean and random AXI BP;
//   T31 packed INT8 double-buffer loop;
//   T32 the K = 8 packed point and the K = 4/K = 8 fixed-overhead fit.
//
// T33-T46 cover the first matrix-stream architecture: one descriptor drives alternating
// hardware-managed A/B panel production, software issues `vmmacc.s` per logical block and one
// `mxstream.wait`, the group manager gates readiness at the VIQ, advances consume_seq only on
// retirement, and faults precisely on K/format mismatch, overconsume, early/incomplete waits,
// occupied-tag starts, descriptor errors, A/B bus faults and tag reuse. T38 recurs a killed
// consumer, T45 checks wait ACK-on-retirement and kill retention, T46 runs RVV work concurrently.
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
  logic             tb_flush = 1'b0;
  logic             result_ready = 1'b1;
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
      .xlat_en_i         (1'b0),
      .xlat_asid_i       (9'd0),
      .xlat_priv_i       (2'b01),
      .xlat_sum_i        (1'b0),
      .xlat_mxr_i        (1'b0),
      .xlat_satp_ppn_i   (44'd0),
      .xlat_mode_sv39_i  (1'b0),
      .sfence_valid_i    (1'b0),
      .sfence_asid_i     (9'd0),
      .sfence_all_asids_i(1'b0),
      .sfence_vaddr_i    (1'b0),
      .sfence_page_i     (64'd0),
      .issue_valid_i   (i_valid),
      .issue_ready_o   (i_ready),
      .issue_instr_i   (i_instr),
      .issue_id_i      (i_id),
      .issue_accept_o  (i_accept),
      .issue_rs1_i     (i_rs1),
      .issue_rs2_i     (64'd0),
      .vl_i            (i_vl),
      .vtype_i         (i_vtype),
      .vstart_i        (16'd0),
      .kill_valid_i    (1'b0),
      .kill_id_i       (8'h0),
      .flush_i         (tb_flush),
      .result_valid_o  (r_valid),
      .result_ready_i  (result_ready),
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
      .vxrm_i           (2'b00),
      .vxsat_o          (),
      .vxsat_clear_i    (1'b0),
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
      .perf_bridge_bytes_o(perf_bridge_bytes),
      .perf_mask_ops_o           (),
      .perf_mask_hits_o          (),
      .perf_mask_windows_o       (),
      .perf_mask_busy_o          (),
      .perf_mask_inval_o         (),
      .perf_mask_drain_conflict_o     (),
      .perf_mask_drain_mem_conflict_o (),
      .perf_mask_dispatch_stall_o     (),
      .perf_engine_sfu_conflict_o     (),
      .perf_narrow_sfu_conflict_o     (),
      .perf_issued_granules_o(),
      .perf_masked_elem_o(),
      .perf_tail_cycles_o(),
      .perf_reduce_cycles_o(),
      .perf_perm_cycles_o(),
      .perf_viq_raw_stall_o(),
      .perf_sfu_wait_cycles_o(),
      .perf_mxu_wait_rvv_o()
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
  logic [7:0]  last_fault_id;
  logic [63:0] last_fault_tval;
  logic [3:0]  last_fault_cause;
  int unsigned mxstream_prod_events;
  int unsigned mxstream_consume_events;
  int unsigned mxstream_prod_fault_events;
  logic [2:0]  last_mx_prod_fault_tag;
  logic [15:0] last_mx_prod_fault_seq;
  logic        last_mx_prod_fault_operand;
  logic [3:0]  last_mx_prod_fault_cause;
  logic [31:0] last_mx_prod_fault_addr;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fault_cnt          <= 0;
      last_fault_id      <= '0;
      last_fault_tval    <= '0;
      last_fault_cause   <= 4'd0;
      mxstream_prod_events <= 0;
      mxstream_consume_events <= 0;
      mxstream_prod_fault_events <= 0;
      last_mx_prod_fault_tag <= '0;
      last_mx_prod_fault_seq <= '0;
      last_mx_prod_fault_operand <= 1'b0;
      last_mx_prod_fault_cause <= 4'd0;
      last_mx_prod_fault_addr <= '0;
    end else begin
      if (f_valid) begin
        fault_cnt        <= fault_cnt + 1;
        last_fault_id    <= f_id;
        last_fault_tval  <= f_tval;
        last_fault_cause <= f_cause;
      end
      if (dut.i_backend.mx_prod_block_valid)
        mxstream_prod_events <= mxstream_prod_events + 1;
      if (dut.ret_stream_valid)
        mxstream_consume_events <= mxstream_consume_events + 1;
      if (dut.i_backend.mx_prod_fault_valid) begin
        mxstream_prod_fault_events <= mxstream_prod_fault_events + 1;
        last_mx_prod_fault_tag     <= dut.i_backend.mx_prod_fault_tag;
        last_mx_prod_fault_seq     <= dut.i_backend.mx_prod_fault_seq;
        last_mx_prod_fault_operand <= dut.i_backend.mx_prod_fault_operand;
        last_mx_prod_fault_cause   <= dut.i_backend.mx_prod_fault_cause;
        last_mx_prod_fault_addr    <= dut.i_backend.mx_prod_fault_addr;
      end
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

  // Matrix-stream instruction encodings (the C1 family with bit 31 set and the group tag in
  // bits [30:28]). The stream consumer keeps the normal vmmacc shape; the VIQ replaces its
  // explicit-panel bit 20 with the panel selected by the group's consume sequence.
  function automatic logic [31:0] enc_mxstart(input logic [2:0] tag, input logic [4:0] rs1);
    return {1'b1, tag, 2'b00, 1'b0, 5'b0, rs1, sxrv_pkg::C1_DMA2D, 5'b0,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_mxwait(input logic [2:0] tag, input logic [4:0] rd);
    return {1'b1, tag, 2'b00, 1'b0, 5'b0, 5'b0, sxrv_pkg::C1_DMA_WAIT, rd,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_mxvmmacc(input logic [2:0] tag, input logic [4:0] k,
                                               input logic [2:0] acc, input logic store,
                                               input logic load,
                                               input logic [2:0] fmt = 3'(sxrv_mx_pkg::MXF_INT8));
    return {1'b1, tag, 2'b00, 1'b1, fmt, 1'b0, 1'b0, k, sxrv_pkg::C1_VMMACC,
            {acc, store, load}, sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_mmacc_tile(input logic [4:0] k, input logic [4:0] acc,
                                                 input logic store, input logic load,
                                                 input logic panel = 1'b0);
    // Logical acc[4:3] in [27:26], acc[2:0] in tile[4:2]; zero for legacy 3-bit ids.
    return {sxrv_pkg::F6_CUSTOM[5:2], acc[4:3], 1'b1, 3'(sxrv_mx_pkg::MXF_INT8), 1'b0, panel, k,
            sxrv_pkg::C1_VMMACC, {acc[2:0], store, load}, sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_fence();
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'b0, 5'b0, sxrv_pkg::C0_FENCE_V, 5'b0,
            sxrv_pkg::OPC_CUSTOM0};
  endfunction

  function automatic logic [31:0] enc_bridge(input logic [2:0] f3, input logic [4:0] vreg,
                                             input logic [4:0] acc, input logic half);
    // acc[4:3] in [19:18], acc[2:0] in [17:15]; zero for legacy 3-bit ids.
    return {6'd0, 1'b0, 3'd0, 1'b0, half, acc[4:3], acc[2:0], f3, vreg, 7'h2B};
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

  // Matrix-stream descriptor: the same 32-byte memory slot reinterpreted as one stream
  // (a_base, b_base, a_stride, b_stride, blocks, k_steps, k_last, format, flags, tag, first_panel).
  task automatic make_desc_stream(input int unsigned a, input logic [63:0] abase,
                                  input logic [63:0] bbase,
                                  input logic [31:0] astride, input logic [31:0] bstride,
                                  input logic [15:0] blocks, input logic [7:0] ksteps,
                                  input logic [7:0] klast, input logic [2:0] fmt,
                                  input logic [2:0] tag, input logic first_panel,
                                  input logic [7:0] flags = 8'd0);
    poke64(a,      abase);
    poke64(a + 8,  bbase);
    poke64(a + 16, {bstride, astride});
    poke64(a + 24, {{7'd0, first_panel}, {5'd0, tag}, flags, {5'd0, fmt},
                    klast, ksteps, blocks});
  endtask

  // Read an accumulator through the RVV half-tile epilogue (+5) into two 2 KiB stores.
  task automatic stream_epilogue(input logic [2:0] acc, input int unsigned out_base);
    begin
      issue(enc_vld32(5'd20, 5'd0), 8'd240, 64'h18000, 64'(VL32), 64'h10);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, acc, 1'b0),
            8'd241, 64'd0, 64'(VL32), 64'h10);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, acc, 1'b1),
            8'd242, 64'd0, 64'(VL32), 64'h10);
      wait_idle(160000);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
            8'd243, 64'd0, 64'(VL32), 64'h10);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
            8'd244, 64'd0, 64'(VL32), 64'h10);
      wait_idle(160000);
      issue(enc_vst32(5'd23, 5'd0), 8'd245, 64'(out_base), 64'(VL32), 64'h10);
      issue(enc_vst32(5'd24, 5'd0), 8'd246, 64'(out_base + 32'h800), 64'(VL32), 64'h10);
      wait_idle(160000);
      repeat (5) @(negedge clk);
    end
  endtask

  // Compare the 1024 words written by `stream_epilogue` against mx_seq_c + 5.
  task automatic compare_stream_result(input int unsigned out_base);
    logic [63:0] got;
    begin
      stream_bad_words = 0;
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int unsigned addr;
          addr = ((m < 16) ? out_base : (out_base + 32'h800)) +
                 (((m % 16) * MX + c) * 4);
          pk32(addr, got);
          if (got[31:0] !== 32'(mx_seq_c[m][c] + 5)) stream_bad_words++;
        end
    end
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

  task automatic wait_stream_clean(input int unsigned limit);
    int unsigned n = 0;
    while (busy || !empty || dut.i_backend.mx_group_any ||
           dut.i_backend.mx_stream_busy_sink ||
           (dut.i_backend.mx_feed_panel_state != '0) ||
           dut.i_backend.i_mx_group.cleanup_q) begin
      if (n >= limit) begin
        $display("  wait_stream_clean: timed out after %0d cycles busy=%b empty=%b group=%b stream=%b panels=%b cleanup=%b",
                 limit, busy, empty, dut.i_backend.mx_group_any,
                 dut.i_backend.mx_stream_busy_sink,
                 dut.i_backend.mx_feed_panel_state,
                 dut.i_backend.i_mx_group.cleanup_q);
        break;
      end
      @(negedge clk);
      n++;
    end
  endtask

  // ------------------------------------------------------------------ matrices
  int signed mx_a_mat [MX][4];
  int signed mx_b_mat [4][MX];
  int signed mx_c_mat [MX][MX];
  int signed mx_seq_c [MX][MX];
  int signed mx_seq8_c [MX][MX];
  int unsigned stream_k4_steady, stream_k4_wall;
  int unsigned stream_bad_words;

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

    // ================================================================== T33..T46 matrix-stream
    // --------------------------- T33 matrix stream basic: start, 16 x vmmacc.s, wait
    // One stream descriptor owns all 16 packed A/B blocks. Software launches it once, issues one
    // vmmacc.s per logical block with no per-block wait or fence, and synchronises the whole stream
    // at the end with mxstream.wait. The hardware alternates the two physical panel pairs and the
    // group manager advances consume_seq only on each consumer's successful retirement.
    begin
      logic [63:0] got, pack_a, pack_b;
      int unsigned fc0, d0, t0, fedp0, reload0, cyc0, stalls0, dbytes0, ov0;
      int unsigned dma_busy0, mxu_busy0, prod0, gen0;
      int unsigned fedp_delta, reload_delta, block_cycles, stalls_delta, dbytes_delta;
      int unsigned ov_delta, dma_busy_delta, mxu_busy_delta, wall_cycles, steady_interval;
      int unsigned bad;

      // 16 blocks x 128 B packed K-major A/B operands in a fresh region, and one stream descriptor.
      for (int unsigned bi = 0; bi < 16; bi++) begin
        for (int unsigned s = 0; s < 4; s++)
          for (int unsigned g = 0; g < 4; g++) begin
            for (int unsigned b = 0; b < 8; b++) begin
              pack_a[b*8 +: 8] = 8'(seq_a(bi, g*8 + b, s));
              pack_b[b*8 +: 8] = 8'(seq_b(bi, s, g*8 + b));
            end
            poke64(32'h34000 + bi * 128 + s * 32 + g * 8, pack_a);
            poke64(32'h34800 + bi * 128 + s * 32 + g * 8, pack_b);
          end
      end
      make_desc_stream(32'h36000, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd16, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd0, 1'b0);

      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
            8'd40, 64'd0, 64'(VL32), vt32);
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
      prod0 = mxstream_prod_events;
      gen0 = dut.i_backend.i_mx_group.generation_q[0];

      issue(enc_mxstart(3'd0, 5'd0), 8'd41, 64'h36000, 64'd0, 64'h0);
      for (int unsigned bi = 0; bi < 16; bi++)
        issue(enc_mxvmmacc(3'd0, 5'd4, 3'd3, 1'b0, (bi == 0)),
              8'(42 + bi), 64'd0, 64'(MX), vt32);
      issue(enc_mxwait(3'd0, 5'd0), 8'd60, 64'd0, 64'd0, 64'h0);
      wait_idle(80000);
      wait_stream_clean(4000);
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
      check("T33 matrix stream raised no fault", fault_cnt == fc0);
      check("T33 sixteen stream vmmacc.s completed", mxu_done_seq_q >= d0 + 16);
      check("T33 sixteen logical blocks were produced",
            (mxstream_prod_events - prod0) == 16);
      check("T33 FEDP active cycles are 16 x k=4", fedp_delta == 64);
      check("T33 resident stream consumed caused no auto-reload", reload_delta == 0);
      check("T33 stream delivered 16 x 256 packed DMA bytes", dbytes_delta == 4096);
      check("T33 stream DMA and MXU overlapped", ov_delta > 0);
      check("T33 stream overlap covers meaningful MXU busy time",
            (mxu_busy_delta != 0) && (ov_delta * 2 >= mxu_busy_delta));
      check("T33 group slot cleaned and generation advanced",
            (!dut.i_backend.mx_group_any) &&
            (!dut.i_backend.i_mx_group.cleanup_q) &&
            (dut.i_backend.i_mx_group.generation_q[0] == 8'(gen0 + 1)) &&
            (dut.i_backend.mx_feed_panel_state === '0));

      // Read out accumulator 3 through the RVV epilogue (+5 per word) and check all 1024 words.
      issue(enc_vld32(5'd20, 5'd0), 8'd61, 64'h18000, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd3, 1'b0),
            8'd62, 64'd0, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd3, 1'b1),
            8'd63, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
            8'd64, 64'd0, 64'(VL32), vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
            8'd65, 64'd0, 64'(VL32), vt32);
      wait_idle(160000);
      issue(enc_vst32(5'd23, 5'd0), 8'd66, 64'h38000, 64'(VL32), vt32);
      issue(enc_vst32(5'd24, 5'd0), 8'd67, 64'h38800, 64'(VL32), vt32);
      wait_idle(160000);
      repeat (5) @(negedge clk);
      bad = 0;
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int unsigned addr;
          addr = ((m < 16) ? 32'h38000 : 32'h38800) +
                 (((m % 16) * MX + c) * 4);
          pk32(addr, got);
          if (got[31:0] !== 32'(mx_seq_c[m][c] + 5)) bad++;
        end
      check("T33 matrix stream 16-block result matches reference", bad == 0);
      check("T33 K4 stream steady interval is at most 20 cycles/block",
            steady_interval <= 20);
      stream_k4_steady = steady_interval;
      stream_k4_wall = wall_cycles;
      $display("  T33 matrix stream: wall=%0d cycles, steady=%0d cycles/block, block_cycles=%0d, dma_busy=%0d, mxu_busy=%0d, overlap=%0d (%0d%%), feed_stall=%0d, DMA bytes=%0d, FEDP=%0d",
               wall_cycles, steady_interval, block_cycles, dma_busy_delta, mxu_busy_delta,
               ov_delta, (mxu_busy_delta != 0) ? (ov_delta * 100 / mxu_busy_delta) : 0,
               stalls_delta, dbytes_delta, fedp_delta);
    end

    // --------------------------- T34 stream first_panel=1 and shorter final block (k_last)
    begin
      logic [63:0] got;
      int unsigned fc0, prod0, cons0, fedp0, dbytes0, gen0, bad;
      int unsigned fedp_delta, dbytes_delta, wall;
      logic [63:0] instr0;
      // Reference: 3 blocks of k=4 followed by a final block of k=2.
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int signed acc;
          acc = 0;
          for (int unsigned bi = 0; bi < 4; bi++)
            for (int unsigned s = 0; s < ((bi == 3) ? 2 : 4); s++)
              acc = acc + seq_a(bi, m, s) * seq_b(bi, s, c);
          mx_seq_c[m][c] = acc;
        end
      make_desc_stream(32'h36480, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd4, 8'd4, 8'd2, 3'(sxrv_mx_pkg::MXF_INT8), 3'd2, 1'b1);
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
            8'd80, 64'd0, 64'(VL32), vt32);
      wait_idle(80000);
      repeat (3) @(negedge clk);
      fc0 = fault_cnt;
      prod0 = mxstream_prod_events;
      cons0 = mxstream_consume_events;
      fedp0 = dut.i_backend.mxu_fedp_sink;
      dbytes0 = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes;
      gen0 = dut.i_backend.i_mx_group.generation_q[2];
      wall = cyc;
      issue(enc_mxstart(3'd2, 5'd0), 8'd81, 64'h36480, 64'd0, 64'h0);
      for (int unsigned bi = 0; bi < 4; bi++)
        issue(enc_mxvmmacc(3'd2, (bi == 3) ? 5'd2 : 5'd4, 3'd3, 1'b0, (bi == 0)),
              8'(82 + bi), 64'd0, 64'(MX), vt32);
      issue(enc_mxwait(3'd2, 5'd0), 8'd86, 64'd0, 64'd0, 64'h0);
      wait_idle(80000);
      wait_stream_clean(4000);
      repeat (3) @(negedge clk);
      wall = cyc - wall;
      fedp_delta = dut.i_backend.mxu_fedp_sink - fedp0;
      dbytes_delta = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes - dbytes0;
      check("T34 first_panel/k_last stream raised no fault", fault_cnt == fc0);
      check("T34 four logical blocks were produced",
            (mxstream_prod_events - prod0) == 4);
      check("T34 four stream consumer retirements consumed the group",
            (mxstream_consume_events - cons0) == 4);
      check("T34 FEDP active cycles are 3x4 + 2", fedp_delta == 14);
      check("T34 DMA bytes are 3x256 + 128", dbytes_delta == 896);
      check("T34 descriptor first_panel=1 and k_last=2 were parsed",
            dut.i_backend.i_mx_stream.first_panel_q &&
            (dut.i_backend.i_mx_stream.k_last_q == 4'd2) &&
            (dut.i_backend.i_mx_group.generation_q[2] == 8'(gen0 + 1)));
      check("T34 group cleaned and all panels free",
            (!dut.i_backend.mx_group_any) &&
            (!dut.i_backend.i_mx_group.cleanup_q) &&
            (dut.i_backend.mx_feed_panel_state === '0));
      stream_epilogue(3'd3, 32'h37000);
      compare_stream_result(32'h37000);
      bad = stream_bad_words;
      check("T34 first_panel=1 stream result matches reference", bad == 0);
      $display("  T34 stream first_panel=1: wall=%0d, FEDP=%0d, DMA bytes=%0d, bad=%0d",
               wall, fedp_delta, dbytes_delta, bad);
    end

    // --------------------------- T35 matrix stream K=8 steady measurement and fixed-overhead fit
    begin
      logic [63:0] pack_a, pack_b;
      int unsigned fc0, d0, t0, fedp0, reload0, cyc0, stalls0, dbytes0, ov0;
      int unsigned dma_busy0, mxu_busy0, prod0, cons0, gen0, bad;
      int unsigned fedp_delta, reload_delta, block_cycles, stalls_delta, dbytes_delta;
      int unsigned ov_delta, dma_busy_delta, mxu_busy_delta, wall_cycles, steady_interval;
      int unsigned fixed_est;
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int signed acc;
          acc = 0;
          for (int unsigned bi = 0; bi < 16; bi++)
            for (int unsigned s = 0; s < 8; s++)
              acc = acc + seq_a(bi, m, s) * seq_b(bi, s, c);
          mx_seq_c[m][c] = acc;
        end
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
      end
      make_desc_stream(32'h36040, 64'h2A000, 64'h2B000, 32'd256, 32'd256,
                       16'd16, 8'd8, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd0, 1'b0);
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
            8'd90, 64'd0, 64'(VL32), vt32);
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
      prod0 = mxstream_prod_events;
      cons0 = mxstream_consume_events;
      gen0 = dut.i_backend.i_mx_group.generation_q[0];
      issue(enc_mxstart(3'd0, 5'd0), 8'd91, 64'h36040, 64'd0, 64'h0);
      for (int unsigned bi = 0; bi < 16; bi++)
        issue(enc_mxvmmacc(3'd0, 5'd8, 3'd3, 1'b0, (bi == 0)),
              8'(92 + bi), 64'd0, 64'(MX), vt32);
      issue(enc_mxwait(3'd0, 5'd0), 8'd110, 64'd0, 64'd0, 64'h0);
      wait_idle(80000);
      wait_stream_clean(4000);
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
      fixed_est = (2 * stream_k4_steady > steady_interval) ?
                  (2 * stream_k4_steady - steady_interval) : 0;
      check("T35 K=8 stream raised no fault", fault_cnt == fc0);
      check("T35 sixteen K=8 stream vmmacc.s completed", mxu_done_seq_q >= d0 + 16);
      check("T35 sixteen K=8 logical blocks produced and consumed",
            ((mxstream_prod_events - prod0) == 16) &&
            ((mxstream_consume_events - cons0) == 16));
      check("T35 K=8 FEDP active cycles are 16 x 8", fedp_delta == 128);
      check("T35 K=8 resident stream caused no auto-reload", reload_delta == 0);
      check("T35 K=8 packed payload is 16 x 512 bytes", dbytes_delta == 8192);
      check("T35 K=8 DMA and MXU overlapped",
            (ov_delta > 0) && (mxu_busy_delta != 0) &&
            (ov_delta * 2 >= mxu_busy_delta));
      check("T35 K=8 stream group cleaned and generation advanced",
            (!dut.i_backend.mx_group_any) &&
            (!dut.i_backend.i_mx_group.cleanup_q) &&
            (dut.i_backend.i_mx_group.generation_q[0] == 8'(gen0 + 1)) &&
            (dut.i_backend.mx_feed_panel_state === '0));
      check("T35 K8 stream steady interval is at most 28 cycles/block",
            steady_interval <= 28);
      check("T35 stream fixed overhead is at most 8 cycles/block",
            (fixed_est > 0) && (fixed_est <= 8));
      check("T35 effective packed delivery is at least 32 B/cycle",
            (steady_interval >= stream_k4_steady) &&
            ((steady_interval - stream_k4_steady) <= 8));
      check("T35 K8 FEDP utilization is at least 28%",
            (steady_interval != 0) && (steady_interval * 28 <= 8 * 100));
      stream_epilogue(3'd3, 32'h39000);
      compare_stream_result(32'h39000);
      bad = stream_bad_words;
      check("T35 K=8 stream result matches reference", bad == 0);
      $display("  T35 stream K=8: wall=%0d cycles, steady=%0d cycles/block, fixed_est=%0d (K4 steady=%0d), block_cycles=%0d, dma_busy=%0d, mxu_busy=%0d, overlap=%0d, feed_stall=%0d, DMA bytes=%0d, FEDP=%0d",
               wall_cycles, steady_interval, fixed_est, stream_k4_steady, block_cycles,
               dma_busy_delta, mxu_busy_delta, ov_delta, stalls_delta, dbytes_delta, fedp_delta);
    end

    // --------------------------- T36 matrix stream under random AXI backpressure
    begin
      int unsigned fc0, prod0, cons0, stalls0, stall_delta, bad, guard;
      int unsigned wall0;
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int signed acc;
          acc = 0;
          for (int unsigned bi = 0; bi < 8; bi++)
            for (int unsigned s = 0; s < 4; s++)
              acc = acc + seq_a(bi, m, s) * seq_b(bi, s, c);
          mx_seq_c[m][c] = acc;
        end
      make_desc_stream(32'h36080, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd8, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd1, 1'b0);
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
            8'd120, 64'd0, 64'(VL32), vt32);
      wait_idle(80000);
      repeat (3) @(negedge clk);
      fc0 = fault_cnt;
      prod0 = mxstream_prod_events;
      cons0 = mxstream_consume_events;
      stalls0 = bp_stall_q;
      wall0 = cyc;
      bp_rand_en = 1'b1;
      issue(enc_mxstart(3'd1, 5'd0), 8'd121, 64'h36080, 64'd0, 64'h0);
      for (int unsigned bi = 0; bi < 8; bi++)
        issue(enc_mxvmmacc(3'd1, 5'd4, 3'd3, 1'b0, (bi == 0)),
              8'(122 + bi), 64'd0, 64'(MX), vt32);
      issue(enc_mxwait(3'd1, 5'd0), 8'd130, 64'd0, 64'd0, 64'h0);
      wait_idle(120000);
      wait_stream_clean(8000);
      bp_rand_en = 1'b0;
      repeat (3) @(negedge clk);
      stall_delta = bp_stall_q - stalls0;
      check("T36 random-backpressure stream raised no fault", fault_cnt == fc0);
      check("T36 eight logical blocks produced and consumed under backpressure",
            ((mxstream_prod_events - prod0) == 8) &&
            ((mxstream_consume_events - cons0) == 8));
      check("T36 random backpressure blocked at least one AXI channel cycle",
            stall_delta > 0);
      check("T36 stream group cleaned and panels free after backpressure",
            (!dut.i_backend.mx_group_any) &&
            (!dut.i_backend.i_mx_group.cleanup_q) &&
            (dut.i_backend.mx_feed_panel_state === '0));
      stream_epilogue(3'd3, 32'h3A000);
      compare_stream_result(32'h3A000);
      bad = stream_bad_words;
      check("T36 random-backpressure stream result matches reference", bad == 0);
      $display("  T36 stream random BP: wall=%0d, stall=%0d, bad=%0d",
               cyc - wall0, stall_delta, bad);
    end

    // --------------------------- T37 early/incomplete mxstream.wait faults (no deadlock)
    begin
      int unsigned fc0, cons0, guard;
      logic [63:0] w_instr;
      make_desc_stream(32'h360C0, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd2, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd2, 1'b0);
      fc0 = fault_cnt;
      cons0 = mxstream_consume_events;
      w_instr = {32'd0, enc_mxwait(3'd2, 5'd0)};
      issue(enc_mxstart(3'd2, 5'd0), 8'd140, 64'h360C0, 64'd0, 64'h0);
      issue(enc_mxwait(3'd2, 5'd0), 8'd141, 64'd0, 64'd0, 64'h0);
      guard = 0;
      while ((fault_cnt == fc0) && (guard < 6000)) begin
        @(negedge clk); guard++;
      end
      check("T37 early wait reached its precise INCOMPLETE_GROUP fault",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd141) &&
            (last_fault_cause == 4'd2) && (last_fault_tval[2:0] == 3'd2));
      wait_idle(4000);
      wait_stream_clean(6000);
      check("T37 early wait did not consume a block", (mxstream_consume_events == cons0));
      check("T37 early wait did not deadlock and cleaned the group",
            empty && !busy && !dut.i_backend.mx_group_any &&
            !dut.i_backend.i_mx_group.cleanup_q &&
            (dut.i_backend.mx_feed_panel_state === '0));
    end

    // --------------------------- T38 killed stream consumer replays without consuming
    begin
      int unsigned fc0, cons0, guard, gen0, bad;
      logic [63:0] got;
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int signed acc;
          acc = 0;
          for (int unsigned bi = 0; bi < 2; bi++)
            for (int unsigned s = 0; s < 4; s++)
              acc = acc + seq_a(bi, m, s) * seq_b(bi, s, c);
          mx_seq_c[m][c] = acc;
        end
      make_desc_stream(32'h36100, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd2, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd3, 1'b0);
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
            8'd150, 64'd0, 64'(VL32), vt32);
      wait_idle(80000);
      fc0 = fault_cnt;
      cons0 = mxstream_consume_events;
      gen0 = dut.i_backend.i_mx_group.generation_q[3];
      issue(enc_mxstart(3'd3, 5'd0), 8'd151, 64'h36100, 64'd0, 64'h0);
      issue(enc_mxvmmacc(3'd3, 5'd4, 3'd3, 1'b0, 1'b1),
            8'd152, 64'd0, 64'(MX), vt32);
      guard = 0;
      while (!((dut.i_backend.mx_feed_panel_state[0] == 3'd3) &&
               (dut.i_backend.mx_feed_panel_state[2] == 3'd3)) && (guard < 6000)) begin
        @(negedge clk); guard++;
      end
      check("T38 stream consumer claimed panel 0 before the kill",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd3) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd3));
      tb_flush = 1'b1;
      @(negedge clk);
      tb_flush = 1'b0;
      wait_idle(4000);
      repeat (3) @(negedge clk);
      check("T38 kill returned the active panel pair to READY",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd2) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd2));
      check("T38 kill did not consume a block or clear the group",
            (fault_cnt == fc0) &&
            (mxstream_consume_events == cons0) &&
            (dut.i_backend.i_mx_group.allocated_q[3] == 1'b1) &&
            (dut.i_backend.i_mx_group.consume_q[3] == 16'd0) &&
            (dut.i_backend.i_mx_group.generation_q[3] == 8'(gen0 + 1)));
      issue(enc_mxvmmacc(3'd3, 5'd4, 3'd3, 1'b0, 1'b1),
            8'd153, 64'd0, 64'(MX), vt32);
      issue(enc_mxvmmacc(3'd3, 5'd4, 3'd3, 1'b0, 1'b0),
            8'd154, 64'd0, 64'(MX), vt32);
      issue(enc_mxwait(3'd3, 5'd0), 8'd155, 64'd0, 64'd0, 64'h0);
      wait_idle(80000);
      wait_stream_clean(4000);
      repeat (3) @(negedge clk);
      check("T38 replay plus second block completed without fault",
            (fault_cnt == fc0) &&
            ((mxstream_consume_events - cons0) == 2) &&
            empty && !busy && (dut.i_backend.mx_feed_panel_state === '0));
      stream_epilogue(3'd3, 32'h3B000);
      compare_stream_result(32'h3B000);
      bad = stream_bad_words;
      check("T38 replay consumed the preserved panel data correctly", bad == 0);
    end

    // --------------------------- T39 K and format mismatch fault precisely before dispatch
    begin
      int unsigned fc0, cons0, guard;
      logic [31:0] badinstr;
      // (a) consumer k does not match the descriptor's expected k
      make_desc_stream(32'h36140, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd2, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd4, 1'b0);
      fc0 = fault_cnt;
      cons0 = mxstream_consume_events;
      badinstr = enc_mxvmmacc(3'd4, 5'd3, 3'd3, 1'b0, 1'b1);
      issue(enc_mxstart(3'd4, 5'd0), 8'd160, 64'h36140, 64'd0, 64'h0);
      issue(badinstr, 8'd161, 64'd0, 64'(MX), vt32);
      guard = 0;
      while ((fault_cnt == fc0) && (guard < 6000)) begin
        @(negedge clk); guard++;
      end
      check("T39 k mismatch faults precisely at the stream consumer",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd161) &&
            (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === badinstr));
      wait_idle(4000);
      wait_stream_clean(6000);
      check("T39 k mismatch fault consumed nothing and cleaned up",
            (mxstream_consume_events == cons0) &&
            !dut.i_backend.mx_group_any &&
            !dut.i_backend.i_mx_group.cleanup_q &&
            (dut.i_backend.mx_feed_panel_state === '0));
      // (b) consumer format does not match the stream descriptor
      make_desc_stream(32'h36180, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd1, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd4, 1'b0);
      fc0 = fault_cnt;
      badinstr = enc_mxvmmacc(3'd4, 5'd4, 3'd3, 1'b0, 1'b1, 3'd3);
      issue(enc_mxstart(3'd4, 5'd0), 8'd162, 64'h36180, 64'd0, 64'h0);
      issue(badinstr, 8'd163, 64'd0, 64'(MX), vt32);
      guard = 0;
      while ((fault_cnt == fc0) && (guard < 6000)) begin
        @(negedge clk); guard++;
      end
      check("T39 format mismatch faults precisely at the stream consumer",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd163) &&
            (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === badinstr));
      wait_idle(4000);
      wait_stream_clean(6000);
      check("T39 format mismatch fault cleaned up without consuming",
            (mxstream_consume_events == cons0) &&
            !dut.i_backend.mx_group_any &&
            !dut.i_backend.i_mx_group.cleanup_q &&
            (dut.i_backend.mx_feed_panel_state === '0));
    end

    // --------------------------- T40 overconsume: one extra vmmacc.s faults precisely
    begin
      int unsigned fc0, cons0, guard;
      logic [31:0] extra;
      make_desc_stream(32'h361C0, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd2, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd5, 1'b0);
      fc0 = fault_cnt;
      cons0 = mxstream_consume_events;
      extra = enc_mxvmmacc(3'd5, 5'd4, 3'd3, 1'b0, 1'b1);
      issue(enc_mxstart(3'd5, 5'd0), 8'd170, 64'h361C0, 64'd0, 64'h0);
      issue(enc_mxvmmacc(3'd5, 5'd4, 3'd3, 1'b0, 1'b1),
            8'd171, 64'd0, 64'(MX), vt32);
      issue(enc_mxvmmacc(3'd5, 5'd4, 3'd3, 1'b0, 1'b0),
            8'd172, 64'd0, 64'(MX), vt32);
      issue(extra, 8'd173, 64'd0, 64'(MX), vt32);
      guard = 0;
      while ((fault_cnt == fc0) && (guard < 12000)) begin
        @(negedge clk); guard++;
      end
      check("T40 overconsume faults precisely at the extra consumer",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd173) &&
            (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === extra));
      wait_idle(4000);
      wait_stream_clean(6000);
      check("T40 two valid blocks retired before the overconsume fault",
            (mxstream_consume_events - cons0) == 2);
      check("T40 overconsume fault cleaned the group and panels",
            !dut.i_backend.mx_group_any &&
            !dut.i_backend.i_mx_group.cleanup_q &&
            (dut.i_backend.mx_feed_panel_state === '0));
    end

    // --------------------------- T41 start on occupied tag / busy, descriptor validation
    begin
      int unsigned fc0, guard, gen0;
      logic [31:0] ins;
      // (a) an unaligned stream descriptor pointer faults at stream start, before allocation.
      ins = enc_mxstart(3'd1, 5'd0);
      fc0 = fault_cnt;
      issue(ins, 8'd180, 64'h36201, 64'd0, 64'h0);
      guard = 0;
      while ((fault_cnt == fc0) && (guard < 3000)) begin @(negedge clk); guard++; end
      check("T41 unaligned stream descriptor pointer faults precisely at start",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd180) &&
            (last_fault_cause == 4'd2) && (last_fault_tval[31:0] === ins));
      wait_idle(2000);
      check("T41 refused start allocated no group slot",
            !dut.i_backend.mx_group_any &&
            !dut.i_backend.i_mx_group.cleanup_q &&
            (dut.i_backend.mx_feed_panel_state === '0));
      // (b) a second start on an occupied group tag faults while the first stream stays alive.
      make_desc_stream(32'h36200, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd1, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd1, 1'b0);
      fc0 = fault_cnt;
      gen0 = dut.i_backend.i_mx_group.generation_q[1];
      issue(enc_mxstart(3'd1, 5'd0), 8'd181, 64'h36200, 64'd0, 64'h0);
      guard = 0;
      while (!dut.i_backend.i_mx_group.desc_ok_q[1] && (guard < 4000)) begin
        @(negedge clk); guard++;
      end
      check("T41 first stream acquired its group and descriptor",
            dut.i_backend.mx_group_any && dut.i_backend.i_mx_group.desc_ok_q[1]);
      ins = enc_mxstart(3'd1, 5'd0);
      issue(ins, 8'd182, 64'h36200, 64'd0, 64'h0);
      guard = 0;
      while ((fault_cnt == fc0) && (guard < 3000)) begin @(negedge clk); guard++; end
      check("T41 occupied-tag start faults instead of waiting",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd182) &&
            (last_fault_cause == 4'd2) && (last_fault_tval[31:0] === ins));
      wait_idle(2000);
      check("T41 occupied start fault left the active stream intact",
            (dut.i_backend.mx_group_any) &&
            dut.i_backend.i_mx_group.allocated_q[1] &&
            (dut.i_backend.i_mx_group.generation_q[1] == 8'(gen0 + 1)));
      issue(enc_mxvmmacc(3'd1, 5'd4, 3'd3, 1'b0, 1'b1),
            8'd183, 64'd0, 64'(MX), vt32);
      issue(enc_mxwait(3'd1, 5'd0), 8'd184, 64'd0, 64'd0, 64'h0);
      wait_idle(40000);
      wait_stream_clean(4000);
      check("T41 active stream completed after the occupied start fault",
            (fault_cnt == fc0 + 1) &&
            !dut.i_backend.mx_group_any &&
            (dut.i_backend.mx_feed_panel_state === '0));
      // (c) descriptor tag mismatch: failed group faults the wait with cause 2.
      make_desc_stream(32'h36240, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd1, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd2, 1'b0);
      fc0 = fault_cnt;
      issue(enc_mxstart(3'd1, 5'd0), 8'd185, 64'h36240, 64'd0, 64'h0);
      issue(enc_mxwait(3'd1, 5'd0), 8'd186, 64'd0, 64'd0, 64'h0);
      guard = 0;
      while ((fault_cnt == fc0) && (guard < 6000)) begin @(negedge clk); guard++; end
      check("T41 descriptor tag mismatch faults the wait precisely",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd186) &&
            (last_fault_cause == 4'd2) && (last_fault_tval[2:0] == 3'd1));
      wait_idle(4000);
      wait_stream_clean(4000);
      // (d) nonzero descriptor flags: refused for forward compatibility, faults the wait.
      make_desc_stream(32'h36280, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd1, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd1, 1'b0, 8'h01);
      fc0 = fault_cnt;
      issue(enc_mxstart(3'd1, 5'd0), 8'd187, 64'h36280, 64'd0, 64'h0);
      issue(enc_mxwait(3'd1, 5'd0), 8'd188, 64'd0, 64'd0, 64'h0);
      guard = 0;
      while ((fault_cnt == fc0) && (guard < 6000)) begin @(negedge clk); guard++; end
      check("T41 nonzero stream descriptor flags fault the wait precisely",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd188) &&
            (last_fault_cause == 4'd2) && (last_fault_tval[2:0] == 3'd1));
      wait_idle(4000);
      wait_stream_clean(4000);
      check("T41 refused descriptor streams left no panels or group",
            !dut.i_backend.mx_group_any &&
            !dut.i_backend.i_mx_group.cleanup_q &&
            (dut.i_backend.mx_feed_panel_state === '0));
    end

    // --------------------------- T42 tag reuse, generation and back-to-back start after wait
    begin
      logic [63:0] pack_a, pack_b;
      int unsigned fc0, cons0, gen0, bad;
      for (int unsigned bi = 0; bi < 2; bi++) begin
        for (int unsigned s = 0; s < 4; s++)
          for (int unsigned g = 0; g < 4; g++) begin
            for (int unsigned b = 0; b < 8; b++) begin
              pack_a[b*8 +: 8] = 8'((((g*8 + b) * 2 + bi * 3 + s + 1) % 7) + 1);
              pack_b[b*8 +: 8] = 8'((((g*8 + b) * 3 + s * 2 + bi + 2) % 7) + 1);
            end
            poke64(32'h33000 + bi * 128 + s * 32 + g * 8, pack_a);
            poke64(32'h33400 + bi * 128 + s * 32 + g * 8, pack_b);
          end
      end
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int signed acc;
          acc = 0;
          for (int unsigned bi = 0; bi < 2; bi++)
            for (int unsigned s = 0; s < 4; s++)
              acc = acc + int'((((m * 2 + bi * 3 + s + 1) % 7) + 1)) *
                          int'((((c * 3 + s * 2 + bi + 2) % 7) + 1));
          mx_seq_c[m][c] = acc;
        end
      make_desc_stream(32'h362C0, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd2, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd0, 1'b0);
      make_desc_stream(32'h36300, 64'h33000, 64'h33400, 32'd128, 32'd128,
                       16'd2, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd0, 1'b1);
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd1, 1'b0),
            8'd190, 64'd0, 64'(VL32), vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
            8'd191, 64'd0, 64'(VL32), vt32);
      wait_idle(80000);
      fc0 = fault_cnt;
      cons0 = mxstream_consume_events;
      gen0 = dut.i_backend.i_mx_group.generation_q[0];
      // First tag-0 stream on accumulator 1; its wait is followed immediately by the reuse start
      // so the new start is already queued behind the retiring wait.
      issue(enc_mxstart(3'd0, 5'd0), 8'd192, 64'h362C0, 64'd0, 64'h0);
      issue(enc_mxvmmacc(3'd0, 5'd4, 3'd1, 1'b0, 1'b1),
            8'd193, 64'd0, 64'(MX), vt32);
      issue(enc_mxvmmacc(3'd0, 5'd4, 3'd1, 1'b0, 1'b0),
            8'd194, 64'd0, 64'(MX), vt32);
      issue(enc_mxwait(3'd0, 5'd0), 8'd195, 64'd0, 64'd0, 64'h0);
      issue(enc_mxstart(3'd0, 5'd0), 8'd196, 64'h36300, 64'd0, 64'h0);
      issue(enc_mxvmmacc(3'd0, 5'd4, 3'd3, 1'b0, 1'b1),
            8'd197, 64'd0, 64'(MX), vt32);
      issue(enc_mxvmmacc(3'd0, 5'd4, 3'd3, 1'b0, 1'b0),
            8'd198, 64'd0, 64'(MX), vt32);
      issue(enc_mxwait(3'd0, 5'd0), 8'd199, 64'd0, 64'd0, 64'h0);
      wait_idle(80000);
      wait_stream_clean(6000);
      repeat (3) @(negedge clk);
      check("T42 back-to-back same-tag stream reuse raised no fault", fault_cnt == fc0);
      check("T42 both tag-0 streams produced and consumed their blocks",
            ((mxstream_consume_events - cons0) == 4) &&
            (!dut.i_backend.mx_group_any) &&
            (dut.i_backend.mx_feed_panel_state === '0));
      check("T42 generation advanced once per stream allocation",
            (dut.i_backend.i_mx_group.generation_q[0] == 8'(gen0 + 2)) &&
            (dut.i_backend.i_mx_stream.first_panel_q == 1'b1));
      stream_epilogue(3'd3, 32'h3B000);
      compare_stream_result(32'h3B000);
      bad = stream_bad_words;
      check("T42 reused tag consumed the second stream's data, not stale panels", bad == 0);
    end

    // --------------------------- T43 A-side operand fill read fault is precise
    begin
      int unsigned fc0, cons0, prod0, guard;
      logic [31:0] cinstr;
      make_desc_stream(32'h36340, 64'h40000, 64'h33000, 32'd128, 32'd128,
                       16'd2, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd4, 1'b0);
      fc0 = fault_cnt;
      cons0 = mxstream_consume_events;
      prod0 = mxstream_prod_fault_events;
      cinstr = enc_mxvmmacc(3'd4, 5'd4, 3'd3, 1'b0, 1'b1);
      issue(enc_mxstart(3'd4, 5'd0), 8'd200, 64'h36340, 64'd0, 64'h0);
      issue(cinstr, 8'd201, 64'd0, 64'(MX), vt32);
      guard = 0;
      while ((fault_cnt == fc0) && (guard < 8000)) begin @(negedge clk); guard++; end
      check("T43 A-side panel fault traps the stream consumer with cause 7",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd201) &&
            (last_fault_cause == 4'd7) &&
            (last_fault_tval[31:0] === cinstr));
      check("T43 producer recorded an A operand fault at seq 0",
            ((mxstream_prod_fault_events - prod0) == 1) &&
            (last_mx_prod_fault_tag == 3'd4) &&
            (last_mx_prod_fault_seq == 16'd0) &&
            (last_mx_prod_fault_operand == 1'b0) &&
            (last_mx_prod_fault_cause == 4'd7) &&
            (last_mx_prod_fault_addr == 32'h40000));
      wait_idle(4000);
      wait_stream_clean(8000);
      check("T43 A-side fault consumed nothing and cleaned up",
            (mxstream_consume_events == cons0) &&
            !dut.i_backend.mx_group_any &&
            !dut.i_backend.i_mx_group.cleanup_q &&
            (dut.i_backend.mx_feed_panel_state === '0));
    end

    // --------------------------- T44 B-side fault at seq 1 after seq 0 consumed
    begin
      int unsigned fc0, cons0, prod0, guard;
      logic [31:0] cinstr0, cinstr1;
      // B block 0 fits at 0x3FF80..0x3FFFF; B block 1 at 0x40000 is out of memory and errors.
      make_desc_stream(32'h36380, 64'h33000, 64'h3FF80, 32'd128, 32'd128,
                       16'd2, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd5, 1'b0);
      fc0 = fault_cnt;
      cons0 = mxstream_consume_events;
      prod0 = mxstream_prod_fault_events;
      cinstr0 = enc_mxvmmacc(3'd5, 5'd4, 3'd3, 1'b0, 1'b1);
      cinstr1 = enc_mxvmmacc(3'd5, 5'd4, 3'd3, 1'b0, 1'b0);
      issue(enc_mxstart(3'd5, 5'd0), 8'd210, 64'h36380, 64'd0, 64'h0);
      issue(cinstr0, 8'd211, 64'd0, 64'(MX), vt32);
      issue(cinstr1, 8'd212, 64'd0, 64'(MX), vt32);
      guard = 0;
      while ((fault_cnt == fc0) && (guard < 12000)) begin @(negedge clk); guard++; end
      check("T44 B-side fault at seq 1 traps the second consumer with cause 7",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd212) &&
            (last_fault_cause == 4'd7) &&
            (last_fault_tval[31:0] === cinstr1));
      check("T44 first block retired before the B fault",
            (mxstream_consume_events - cons0) == 1);
      if (!(((mxstream_prod_fault_events - prod0) == 1) &&
            (last_mx_prod_fault_tag == 3'd5) &&
            (last_mx_prod_fault_seq == 16'd1) &&
            (last_mx_prod_fault_operand == 1'b1) &&
            (last_mx_prod_fault_cause == 4'd7) &&
            (last_mx_prod_fault_addr == 32'h40000)))
        $display("  T44 prod fault: delta=%0d tag=%0d seq=%0d operand=%0b cause=%0d addr=%h",
                 mxstream_prod_fault_events - prod0, last_mx_prod_fault_tag,
                 last_mx_prod_fault_seq, last_mx_prod_fault_operand,
                 last_mx_prod_fault_cause, last_mx_prod_fault_addr);
      check("T44 producer recorded a B operand fault at seq 1",
            ((mxstream_prod_fault_events - prod0) == 1) &&
            (last_mx_prod_fault_tag == 3'd5) &&
            (last_mx_prod_fault_seq == 16'd1) &&
            (last_mx_prod_fault_operand == 1'b1) &&
            (last_mx_prod_fault_cause == 4'd7) &&
            (last_mx_prod_fault_addr == 32'h40000));
      wait_idle(4000);
      wait_stream_clean(8000);
      check("T44 B-side fault cleaned group and panels",
            !dut.i_backend.mx_group_any &&
            !dut.i_backend.i_mx_group.cleanup_q &&
            (dut.i_backend.mx_feed_panel_state === '0));
    end

    // --------------------------- T45 killed wait does not ACK, and failed wait reports cause 7
    begin
      int unsigned fc0, cons0, pf0, guard;
      // (a) A completed wait held before retirement by result backpressure; a kill must not ACK
      // or clear its group, and a reissued wait still completes.
      make_desc_stream(32'h363C0, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd1, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd6, 1'b0);
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
            8'd220, 64'd0, 64'(VL32), vt32);
      wait_idle(80000);
      fc0 = fault_cnt;
      cons0 = mxstream_consume_events;
      issue(enc_mxstart(3'd6, 5'd0), 8'd221, 64'h363C0, 64'd0, 64'h0);
      issue(enc_mxvmmacc(3'd6, 5'd4, 3'd3, 1'b0, 1'b1),
            8'd222, 64'd0, 64'(MX), vt32);
      result_ready = 1'b0;
      issue(enc_mxwait(3'd6, 5'd8), 8'd223, 64'd0, 64'd0, 64'h0);
      guard = 0;
      while (!r_valid && (guard < 8000)) begin @(negedge clk); guard++; end
      check("T45 wait completed at head and held for retirement",
            r_valid && (fault_cnt == fc0));
      check("T45 completed-but-unretired wait has not cleared its group",
            dut.i_backend.i_mx_group.allocated_q[6] &&
            (mxstream_consume_events - cons0) == 1);
      tb_flush = 1'b1;
      @(negedge clk);
      tb_flush = 1'b0;
      result_ready = 1'b1;
      repeat (3) @(negedge clk);
      check("T45 kill of completed wait does not clear the group",
            (fault_cnt == fc0) &&
            dut.i_backend.i_mx_group.allocated_q[6] &&
            !r_valid);
      issue(enc_mxwait(3'd6, 5'd0), 8'd224, 64'd0, 64'd0, 64'h0);
      wait_idle(4000);
      wait_stream_clean(4000);
      check("T45 reissued wait retired and cleared the group",
            (fault_cnt == fc0) &&
            !dut.i_backend.mx_group_any &&
            !dut.i_backend.i_mx_group.cleanup_q &&
            (dut.i_backend.mx_feed_panel_state === '0));
      // (b) A producer bus error faults an mxstream.wait with the group's cause 7.
      make_desc_stream(32'h36400, 64'h40000, 64'h33000, 32'd128, 32'd128,
                       16'd1, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd5, 1'b0);
      fc0 = fault_cnt;
      pf0 = mxstream_prod_fault_events;
      issue(enc_mxstart(3'd5, 5'd0), 8'd225, 64'h36400, 64'd0, 64'h0);
      guard = 0;
      while ((mxstream_prod_fault_events == pf0) && (guard < 8000)) begin
        @(negedge clk); guard++;
      end
      check("T45 failing group stayed active before its wait",
            (fault_cnt == fc0) && dut.i_backend.mx_group_any &&
            (mxstream_prod_fault_events == pf0 + 1));
      issue(enc_mxwait(3'd5, 5'd0), 8'd226, 64'd0, 64'd0, 64'h0);
      guard = 0;
      while ((fault_cnt == fc0) && (guard < 6000)) begin @(negedge clk); guard++; end
      check("T45 wait on a failed group faults with the producer cause 7",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd226) &&
            (last_fault_cause == 4'd7) && (last_fault_tval[2:0] == 3'd5));
      wait_idle(4000);
      wait_stream_clean(6000);
      check("T45 failed wait cleaned up the group and panels",
            !dut.i_backend.mx_group_any &&
            !dut.i_backend.i_mx_group.cleanup_q &&
            (dut.i_backend.mx_feed_panel_state === '0));
    end

    // --------------------------- T46 RVV vector work concurrent with the matrix stream
    begin
      logic [63:0] got;
      int unsigned fc0, dual0, dual_delta, prod0, cons0, elem0, elem_delta, badv, bad;
      for (int unsigned m = 0; m < MX; m++)
        for (int unsigned c = 0; c < MX; c++) begin
          int signed acc;
          acc = 0;
          for (int unsigned bi = 0; bi < 8; bi++)
            for (int unsigned s = 0; s < 4; s++)
              acc = acc + seq_a(bi, m, s) * seq_b(bi, s, c);
          mx_seq_c[m][c] = acc;
        end
      make_desc_stream(32'h36440, 64'h34000, 64'h34800, 32'd128, 32'd128,
                       16'd8, 8'd4, 8'd0, 3'(sxrv_mx_pkg::MXF_INT8), 3'd7, 1'b0);
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
            8'd230, 64'd0, 64'(VL32), vt32);
      wait_idle(80000);
      repeat (3) @(negedge clk);
      fc0 = fault_cnt;
      dual0 = perf_dual;
      elem0 = perf_elem;
      prod0 = mxstream_prod_events;
      cons0 = mxstream_consume_events;
      issue(enc_mxstart(3'd7, 5'd0), 8'd231, 64'h36440, 64'd0, 64'h0);
      issue(enc_vld32(5'd20, 5'd0), 8'd232, 64'h18000, 64'(VL32), vt32);
      for (int unsigned bi = 0; bi < 8; bi++) begin
        issue(enc_mxvmmacc(3'd7, 5'd4, 3'd3, 1'b0, (bi == 0)),
              8'(233 + bi), 64'd0, 64'(MX), vt32);
        // A dependent RVV add chain runs alongside the stream: v26 = v20 (5) doubled and then
        // incremented by v20 once per block, so the final vector word is 5 * (8 + 1) = 45.
        if (bi == 0)
          issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd26, 5'd20, 5'd20),
                8'(241 + bi), 64'd0, 64'(VL32), vt32);
        else
          issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd26, 5'd26, 5'd20),
                8'(241 + bi), 64'd0, 64'(VL32), vt32);
      end
      issue(enc_vst32(5'd26, 5'd0), 8'd249, 64'h3C000, 64'(VL32), vt32);
      issue(enc_mxwait(3'd7, 5'd0), 8'd250, 64'd0, 64'd0, 64'h0);
      wait_idle(120000);
      wait_stream_clean(6000);
      repeat (3) @(negedge clk);
      dual_delta = perf_dual - dual0;
      elem_delta = perf_elem - elem0;
      check("T46 RVV and matrix stream raised no fault", fault_cnt == fc0);
      check("T46 stream produced and consumed eight blocks alongside RVV",
            ((mxstream_prod_events - prod0) == 8) &&
            ((mxstream_consume_events - cons0) == 8));
      check("T46 concurrent RVV operations executed while the stream ran",
            elem_delta > 0);
      check("T46 group and panels cleaned after concurrent run",
            !dut.i_backend.mx_group_any &&
            !dut.i_backend.i_mx_group.cleanup_q &&
            (dut.i_backend.mx_feed_panel_state === '0));
      badv = 0;
      for (int unsigned j = 0; j < 512; j++) begin
        pk32(32'h3C000 + j * 4, got);
        if (got[31:0] !== 32'd45) badv++;
      end
      check("T46 concurrent RVV vadd result is correct", badv == 0);
      stream_epilogue(3'd3, 32'h3D000);
      compare_stream_result(32'h3D000);
      bad = stream_bad_words;
      check("T46 matrix stream result matches reference", bad == 0);
      $display("  T46 RVV+stream: elem_delta=%0d, dual_dispatches=%0d, vector_bad=%0d, stream_bad=%0d",
               elem_delta, dual_delta, badv, bad);
    end

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_core32: %0d failure(s)", errors);
    $finish;
  end

endmodule

`endif // TB_SXRV_CORE32_SV
