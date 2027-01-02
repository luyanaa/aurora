// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// VRF -> matrix operand panel bypass (vmpanel.v) on the MXU + RVV core.
//
// What this bench proves, in one program on the reduced 8 x 8 tile:
//
//   1. the operand panel goes FREE -> FILL -> READY through the feed's lifecycle and the
//      operand store holds, bit for bit, the 32-bit words that were in the source vector
//      register;
//   2. a vmmacc on the bypassed panel produces the exact TF32 product of the same operands;
//      the identical panel delivered by DMA gives the same tile, and both match the
//      hand-computed integer reference;
//   3. the bypass issues zero AXI read or write beats to the P region or the panel window;
//   4. the arbitration rules hold: a DMA descriptor aimed at a panel the bypass owns is
//      stalled without corrupting it, and a vmpanel aimed at a panel that is not FREE is
//      refused with a precise illegal-instruction fault and writes nothing;
//   5. a transfer killed mid-fill leaves no READY/FILL panel and no operand-store FILL, so no
//      vmmacc can claim a half-filled panel, and the panel is reusable afterwards;
//   6. the custom-2 decode and the unit's reserved-bit check agree: the legal word dispatches
//      on FU_MXU with the documented fields, funct3 != 0 is not decoded, and a reserved-bit
//      word reaches the unit and faults with cause 2 and the instruction word in tval.
//
// Geometry matches tb_sxrv_mx_attn: eight lanes, ELEMS = 32, MX_N = 8. The panel is KM = 8
// steps of N = 8 words = 64 SEW-32 elements, which is lane 0's full register slice at
// VLEN = 16384 and the first 64 words of the register in the block-interleaved layout. The
// source register is loaded from a contiguous 64-word memory image so the words are known
// without going through the bridge.

`ifndef TB_SXRV_MX_V2P_SV
`define TB_SXRV_MX_V2P_SV

module tb_sxrv_mx_v2p;

  localparam int unsigned LANES  = 8;
  localparam int unsigned ELEMS  = sxrv_pkg::VL_ELEMS / LANES;  // 32
  localparam int unsigned VL32   = 2 * LANES * ELEMS;           // 512 SEW-32 elements
  localparam int unsigned MX     = 8;                            // the tile is 8 x 8
  localparam int unsigned AXI_W  = 512;
  localparam int unsigned AXI_ID = 4;
  localparam int unsigned KM     = 8;
  localparam int unsigned PANEL_WORDS = KM * MX;                 // 64 words

  // Memory map. All blocks are 64-byte aligned. The P region is only monitored: no
  // instruction in this bench writes it or makes the DMA read it.
  localparam int unsigned SRC_A     = 32'h0000_0200;  // 64 contiguous 32-bit words (VRF image)
  localparam int unsigned SRC_B     = 32'h0000_0400;  // 64 contiguous 32-bit words
  localparam int unsigned STRD_A    = 32'h0000_0600;  // 8 rows x 64 B, 8 words per row
  localparam int unsigned STRD_B    = 32'h0000_0800;
  localparam int unsigned STRD_A2   = 32'h0000_0A00;  // a distinct image for the stalled DMA
  localparam int unsigned SCRATCH   = 32'h0000_0C00;  // vst self-test (proves the write monitor)
  localparam int unsigned DESC_BASE = 32'h0000_1200;
  localparam int unsigned P_BASE    = 32'h0000_2000;  // monitored P region, 0x200 B
  localparam int unsigned P_SPAN    = 32'h200;

  // Four panel buffers and the feed'state indices. The feed's buffer index is
  // {operand, panel}: A0=0, A1=1, B0=2, B1=3.
  localparam logic [31:0] PAN_A0 = 32'h4000_0000;
  localparam logic [31:0] PAN_A1 = 32'h4000_0400;
  localparam logic [31:0] PAN_B0 = 32'h4000_0800;
  localparam logic [31:0] PAN_B1 = 32'h4000_0C00;
  localparam int unsigned PS_A0 = 0;
  localparam int unsigned PS_A1 = 1;
  localparam int unsigned PS_B0 = 2;
  localparam int unsigned PS_B1 = 3;

  localparam logic [63:0] VTYPE32 = 64'h10;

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

  // ------------------------------------------------------------------ issue port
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
  logic              dma_awvalid, dma_awready, dma_wvalid, dma_wready, dma_wlast;
  logic              dma_bvalid, dma_bready;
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
      .vxrm_i          (2'b00),
      .vxsat_o         (),
      .vxsat_clear_i   (1'b0),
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

  // ------------------------------------------------------------------ shared memory
  logic        ram_we;
  logic [31:0] ram_addr;
  logic [63:0] ram_wdata, ram_rdata;

  logic        m0_arvalid, m0_arready, m0_rvalid, m0_rready, m0_awvalid, m0_awready;
  logic        m0_wvalid, m0_wready, m0_bvalid, m0_bready;
  logic        m1_arvalid, m1_arready, m1_rvalid, m1_rready, m1_awvalid, m1_awready;
  logic        m1_wvalid, m1_wready, m1_bvalid, m1_bready;
  logic [AXI_ID-1:0] m0_rid, m0_bid, m1_rid, m1_bid;
  logic [AXI_W-1:0]  m0_rdata, m1_rdata;
  logic [1:0]        m0_rresp, m0_bresp, m1_rresp, m1_bresp;
  logic              m0_rlast, m1_rlast;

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
      .p1_b_id     (dma_bid),
      .p1_b_resp   (dma_bresp),
      .p1_b_valid  (m1_bvalid),
      .p1_b_ready  (m1_bready),
      .pre_we_i    (ram_we),
      .pre_addr_i  (ram_addr),
      .pre_data_i  (ram_wdata),
      .peek_addr_i (ram_addr),
      .peek_data_o (ram_rdata)
  );

  assign m0_arvalid = arvalid;
  assign arready    = m0_arready;
  assign m0_rready  = rready;
  assign rvalid     = m0_rvalid;
  assign rid        = m0_rid;
  assign rdata      = m0_rdata;
  assign rresp      = m0_rresp;
  assign rlast      = m0_rlast;
  assign m0_awvalid = awvalid;
  assign awready    = m0_awready;
  assign m0_wvalid  = wvalid;
  assign wready     = m0_wready;
  assign m0_bready  = bready;
  assign bvalid     = m0_bvalid;
  assign bid        = m0_bid;
  assign bresp      = m0_bresp;
  assign m1_arvalid = dma_arvalid;
  assign dma_arready= m1_arready;
  assign m1_rready  = dma_rready;
  assign dma_rvalid = m1_rvalid;
  assign dma_rid    = m1_rid;
  assign dma_rdata  = m1_rdata;
  assign dma_rresp  = m1_rresp;
  assign dma_rlast  = m1_rlast;
  assign m1_awvalid = dma_awvalid;
  assign dma_awready= m1_awready;
  assign m1_wvalid  = dma_wvalid;
  assign dma_wready = m1_wready;
  assign m1_bready  = dma_bready;
  assign dma_bvalid = m1_bvalid;
  assign dma_bid    = m1_bid;
  assign dma_bresp  = m1_bresp;

  // ------------------------------------------------------------------ fault capture
  int unsigned fault_cnt;
  logic [7:0]  last_fault_id;
  logic [63:0] last_fault_tval;
  logic [3:0]  last_fault_cause;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fault_cnt        <= 0;
      last_fault_id    <= '0;
      last_fault_tval  <= '0;
      last_fault_cause <= 4'd0;
    end else if (f_valid) begin
      fault_cnt        <= fault_cnt + 1;
      last_fault_id    <= f_id;
      last_fault_tval  <= f_tval;
      last_fault_cause <= f_cause;
    end
  end

  // ------------------------------------------------------------------ panel / transfer monitors
  // Sticky FILL observation for the first bypass fill, plus a count of engine-busy cycles so
  // the bench can report the measured cost of an eight-step panel.
  logic saw_fill_a0, saw_fill_b0, saw_pfill_a0, saw_pfill_b0;
  int unsigned v2p_busy_cycles_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      saw_fill_a0       <= 1'b0;
      saw_fill_b0       <= 1'b0;
      saw_pfill_a0      <= 1'b0;
      saw_pfill_b0      <= 1'b0;
      v2p_busy_cycles_q <= 0;
    end else begin
      if (dut.i_backend.mx_feed_panel_state[PS_A0] == 3'd1) saw_fill_a0 <= 1'b1;
      if (dut.i_backend.mx_feed_panel_state[PS_B0] == 3'd1) saw_fill_b0 <= 1'b1;
      if (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_a.pstate_q[0] == 2'd1)
        saw_pfill_a0 <= 1'b1;
      if (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_b.pstate_q[0] == 2'd1)
        saw_pfill_b0 <= 1'b1;
      if (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.v2p_busy)
        v2p_busy_cycles_q <= v2p_busy_cycles_q + 1;
    end
  end

  // ------------------------------------------------------------------ AXI P-region monitor
  // Count every read/write beat on both AXI masters and, separately, every beat whose burst
  // lies in the P region [P_BASE, P_BASE+P_SPAN) or the panel destination window
  // [0x4000_0000, 0x4000_2000). Panel-destination writes are diverted inside `sxrv_dma_axi`,
  // so the panel window must never appear on AXI either.
  function automatic bit in_watched(input logic [31:0] a);
    return ((a >= P_BASE) && (a < (P_BASE + P_SPAN))) ||
           ((a >= 32'h4000_0000) && (a < 32'h4000_2000));
  endfunction

  int unsigned axi_rd_all_q, axi_wr_all_q, axi_rd_watch_q, axi_wr_watch_q;
  logic rd0_watch_q, rd1_watch_q, wr0_watch_q, wr1_watch_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd0_watch_q  <= 1'b0;
      rd1_watch_q  <= 1'b0;
      wr0_watch_q  <= 1'b0;
      wr1_watch_q  <= 1'b0;
      axi_rd_all_q <= 0;
      axi_wr_all_q <= 0;
      axi_rd_watch_q <= 0;
      axi_wr_watch_q <= 0;
    end else begin
      if (arvalid && arready)         rd0_watch_q <= in_watched(araddr);
      else if (rvalid && rready && rlast) rd0_watch_q <= 1'b0;
      if (dma_arvalid && dma_arready) rd1_watch_q <= in_watched(dma_araddr);
      else if (dma_rvalid && dma_rready && dma_rlast) rd1_watch_q <= 1'b0;
      if (awvalid && awready)         wr0_watch_q <= in_watched(awaddr);
      else if (wvalid && wready && wlast) wr0_watch_q <= 1'b0;
      if (dma_awvalid && dma_awready) wr1_watch_q <= in_watched(dma_awaddr);
      else if (dma_wvalid && dma_wready && dma_wlast) wr1_watch_q <= 1'b0;

      axi_rd_all_q <= axi_rd_all_q +
                      32'(rvalid && rready) + 32'(dma_rvalid && dma_rready);
      axi_wr_all_q <= axi_wr_all_q +
                      32'(wvalid && wready) + 32'(dma_wvalid && dma_wready);
      axi_rd_watch_q <= axi_rd_watch_q +
                      32'(rvalid && rready && rd0_watch_q) +
                      32'(dma_rvalid && dma_rready && rd1_watch_q);
      axi_wr_watch_q <= axi_wr_watch_q +
                      32'(wvalid && wready && wr0_watch_q) +
                      32'(dma_wvalid && dma_wready && wr1_watch_q);
    end
  end

  // ------------------------------------------------------------------ instruction encoders
  function automatic logic [31:0] enc_dma2d(input logic [4:0] rs1);
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'd0, rs1, sxrv_pkg::C1_DMA2D, 5'd0,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_dmawait(input logic [2:0] tag, input logic [4:0] rd);
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'd0, 2'd0, tag, sxrv_pkg::C1_DMA_WAIT, rd,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

  // vmmacc: k in [19:15], fmt in [24:22], panel in [20], residency {acc, store, load} in
  // [11:7], vm in [25]. TF32 is format 0.
  function automatic logic [31:0] enc_mmacc(input logic [4:0] k, input logic [4:0] acc,
                                             input logic store, input logic load,
                                             input logic panel);
    return {sxrv_pkg::F6_CUSTOM[5:2], acc[4:3], 1'b1, 3'(sxrv_mx_pkg::MXF_TF32), 1'b0, panel, k,
            sxrv_pkg::C1_VMMACC, {acc[2:0], store, load}, sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_fence();
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'd0, 5'd0, sxrv_pkg::C0_FENCE_V, 5'd0,
            sxrv_pkg::OPC_CUSTOM0};
  endfunction

  // vmpanel: custom-2, funct3 = C2_VMPANEL, source register in [11:7], operand in [21]
  // (0 = A, 1 = B) and panel in [20].
  function automatic logic [31:0] enc_vmpanel(input logic [4:0] vreg, input logic operand,
                                              input logic panel);
    return {10'd0, operand, panel, 5'd0, sxrv_pkg::C2_VMPANEL, vreg, sxrv_pkg::OPC_CUSTOM2};
  endfunction

  function automatic logic [31:0] enc_vld32(input logic [4:0] vd, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_32, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  function automatic logic [31:0] enc_vst32(input logic [4:0] vs3, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_32, vs3, sxrv_pkg::OPC_STORE_FP};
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

  task automatic pk64(input int unsigned addr, output logic [63:0] data);
    begin
      @(negedge clk);
      ram_addr = addr & 32'hFFFF_FFF8;
      @(negedge clk);
      data = ram_rdata;
    end
  endtask

  task automatic poke32(input int unsigned addr, input logic [31:0] val);
    logic [63:0] w;
    begin
      pk64(addr, w);
      if ((addr & 32'h4) != 0) w[63:32] = val; else w[31:0] = val;
      poke64(addr, w);
    end
  endtask

  function automatic logic [31:0] f32_of(input int signed v);
    return sxrv_pkg::sxrv_real_to_f32(real'(v));
  endfunction

  // A panel descriptor: eight rows of 32 bytes (eight TF32 words), a 64-byte source stride,
  // a 32-byte destination stride and eight rows.
  task automatic make_desc(input int unsigned a, input logic [63:0] src,
                            input logic [31:0] dst, input logic [2:0] tag);
    poke64(a,      src);
    poke64(a + 8,  dst);
    poke64(a + 16, {32'd32, 32'd64});
    poke64(a + 24, {8'd0, {5'd0, tag}, 8'd0, {5'd0, 3'd2}, 16'd8, 16'd8});
  endtask

  // ------------------------------------------------------------------ issue and drain
  int unsigned id_ctr;
  int unsigned timeouts;
  int unsigned issue_timeouts;

  task automatic issue(input logic [31:0] instr, input logic [63:0] rs1,
                       input logic [63:0] vl = 64'd0, input logic [63:0] vtype = 64'h0);
    begin
      @(negedge clk);
      id_ctr = id_ctr + 1;
      i_valid = 1'b1;
      i_instr = instr;
      i_id    = id_ctr[7:0];
      i_rs1   = rs1;
      i_vl    = vl;
      i_vtype = vtype;
      timeouts = 0;
      do begin
        @(negedge clk);
        timeouts++;
      end while (!(i_accept && i_ready) && timeouts < 20000);
      if (timeouts >= 20000) begin
        issue_timeouts++;
        $display("  issue %h: not accepted in 20000 cycles", instr);
      end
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
    if (n >= limit)
      $display("  wait_idle: timed out after %0d cycles (busy=%b empty=%b)",
               limit, busy, empty);
  endtask

  task automatic do_fence();
    issue(enc_fence(), 64'd0, 64'd0, 64'h0);
  endtask

  task automatic wait_panel(input int unsigned idx, input logic [2:0] want);
    int unsigned n = 0;
    while ((dut.i_backend.mx_feed_panel_state[idx] != want) && n < 20000) begin
      @(negedge clk);
      n++;
    end
    if (n >= 20000)
      $display("  panel %0d never reached state %0d (it is %0d)", idx, want,
               dut.i_backend.mx_feed_panel_state[idx]);
  endtask

  // ------------------------------------------------------------------ test data
  // Small integers are exact in TF32, so the matrix product is an exact integer sum in
  // binary32 and the reference needs no tolerance.
  localparam logic [4:0] R_A = 5'd10;  // VRF source for the A panel
  localparam logic [4:0] R_B = 5'd11;  // VRF source for the B panel
  localparam logic [4:0] R_T = 5'd12;  // VRF scratch for the vst self-test

  function automatic int signed aval(input int unsigned s, input int unsigned r);
    int unsigned t;
    t = (s * 7 + r * 3 + 1) % 9;
    return int'(t) - 4;
  endfunction

  function automatic int signed bval(input int unsigned s, input int unsigned c);
    int unsigned t;
    t = (s * 5 + c * 11 + 2) % 7;
    return int'(t) - 3;
  endfunction

  function automatic int signed aval2(input int unsigned s, input int unsigned r);
    int unsigned t;
    t = (s * 3 + r * 5 + 3) % 11;
    return int'(t) - 5;
  endfunction

  int signed ref_c [0:MX-1][0:MX-1];
  logic [31:0] tile0 [0:MX-1][0:MX-1];
  logic [31:0] tile1 [0:MX-1][0:MX-1];

  task automatic build_ref();
    int signed acc;
    begin
      for (int unsigned r = 0; r < MX; r++)
        for (int unsigned c = 0; c < MX; c++) begin
          acc = 0;
          for (int unsigned s = 0; s < KM; s++)
            acc = acc + aval(s, r) * bval(s, c);
          ref_c[r][c] = acc;
        end
    end
  endtask

  // ------------------------------------------------------------------ memory image and monitors
  int unsigned fc0;
  int unsigned fc_before, fc_before2;
  int unsigned bad_words_a0, bad_words_b0, bad_words_a1, bad_words_dma_a0;
  int unsigned bad_tile0, bad_tile1, bad_tile_eq;
  int unsigned ref_nonzero;
  int unsigned v2p_busy_before, v2p_busy_after;
  int unsigned stalls_before, commits_before, aborts_before;
  logic [31:0] gotw;
  logic [31:0] illegal_word;
  logic [1:0] epoch_a1_before;

  task automatic check_panel_words_a0(input bit use_a2);
    logic [31:0] want;
    begin
      bad_words_dma_a0 = 0;
      for (int unsigned ss = 0; ss < KM; ss++)
        for (int unsigned rr = 0; rr < MX; rr++) begin
          want = use_a2 ? f32_of(aval2(ss, rr)) : f32_of(aval(ss, rr));
          gotw = dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_a.mem_q[0][ss][rr];
          if (gotw !== want) begin
            bad_words_dma_a0++;
            if (bad_words_dma_a0 <= 4)
              $display("  A0 step %0d word %0d got %h want %h", ss, rr, gotw, want);
          end
        end
    end
  endtask

  initial begin
    i_valid = 1'b0;
    i_instr = 32'd0;
    i_id    = 8'd0;
    i_rs1   = 64'd0;
    i_vl    = 64'd0;
    i_vtype = 64'h0;
    id_ctr = 0;
    timeouts = 0;
    issue_timeouts = 0;
    tb_flush = 1'b0;
    ram_we = 1'b0;
    ram_addr = 32'd0;
    ram_wdata = 64'd0;

    // ---------------------------------------------------------------- memory image
    for (int unsigned ss = 0; ss < KM; ss++)
      for (int unsigned rr = 0; rr < MX; rr++) begin
        poke32(SRC_A + (ss * MX + rr) * 4, f32_of(aval(ss, rr)));
        poke32(SRC_B + (ss * MX + rr) * 4, f32_of(bval(ss, rr)));
        poke32(STRD_A + ss * 64 + rr * 4, f32_of(aval(ss, rr)));
        poke32(STRD_B + ss * 64 + rr * 4, f32_of(bval(ss, rr)));
        poke32(STRD_A2 + ss * 64 + rr * 4, f32_of(aval2(ss, rr)));
      end

    // Descriptors: A1/B1 for the DMA comparison panel (identical words to SRC_A/B), and
    // A0 for the stalled-DMA arbitration test (distinct words so a write would be visible).
    make_desc(DESC_BASE + 0 * 64, 64'(STRD_A),  PAN_A1, 3'd0);
    make_desc(DESC_BASE + 1 * 64, 64'(STRD_B),  PAN_B1, 3'd1);
    make_desc(DESC_BASE + 2 * 64, 64'(STRD_A2), PAN_A0, 3'd2);

    build_ref();
    ref_nonzero = 0;
    for (int unsigned rr = 0; rr < MX; rr++)
      for (int unsigned cc = 0; cc < MX; cc++)
        if (ref_c[rr][cc] != 0) ref_nonzero++;

    // ---------------------------------------------------------------- reset
    rst_n = 1'b0;
    repeat (8) @(negedge clk);
    rst_n = 1'b1;
    repeat (4) @(negedge clk);

    fc0 = fault_cnt;
    check("V the core is idle after reset", empty && !busy && (viq_count == 0));

    // ---------------------------------------------------------------- vst self-test
    // A store to a non-watched address proves the write channel monitor is live before the
    // real zero-traffic check starts; it also loads the two source registers.
    issue(enc_vld32(R_T, 5'd0), 64'(SRC_A), 64'd8, VTYPE32);
    do_fence();
    wait_idle(200000);
    issue(enc_vst32(R_T, 5'd0), 64'(SCRATCH), 64'd8, VTYPE32);
    do_fence();
    wait_idle(200000);
    check("V the AXI write monitor observed the scratch store while the watched regions stayed 0",
          (axi_wr_all_q > 0) && (axi_wr_watch_q == 0) && (axi_rd_watch_q == 0));

    issue(enc_vld32(R_A, 5'd0), 64'(SRC_A), 64'd64, VTYPE32);
    issue(enc_vld32(R_B, 5'd0), 64'(SRC_B), 64'd64, VTYPE32);
    do_fence();
    wait_idle(200000);
    check("V the source registers loaded cleanly", fault_cnt == fc0);

    // ---------------------------------------------------------------- 1. bypass fill
    check("V panel 0 is FREE before the bypass fill",
          (dut.i_backend.mx_feed_panel_state[PS_A0] == 3'd0) &&
          (dut.i_backend.mx_feed_panel_state[PS_B0] == 3'd0));

    v2p_busy_before = v2p_busy_cycles_q;
    issue(enc_vmpanel(R_A, 1'b0, 1'b0), 64'd0, 64'd64, VTYPE32);
    do_fence();
    wait_idle(200000);
    v2p_busy_after = v2p_busy_cycles_q;
    $display("  V: vmpanel engine busy cycles for one 8-step panel = %0d",
             v2p_busy_after - v2p_busy_before);

    issue(enc_vmpanel(R_B, 1'b1, 1'b0), 64'd0, 64'd64, VTYPE32);
    do_fence();
    wait_idle(200000);

    check("V the bypassed A/B panels reached READY through FILL",
          (dut.i_backend.mx_feed_panel_state[PS_A0] == 3'd2) &&
          (dut.i_backend.mx_feed_panel_state[PS_B0] == 3'd2) &&
          saw_fill_a0 && saw_fill_b0 &&
          saw_pfill_a0 && saw_pfill_b0);
    check("V the bypass panel commit is a single panel-lifecycle commit",
          (fault_cnt == fc0) &&
          (dut.i_backend.mx_feed_commits >= 32'd2));

    bad_words_a0 = 0;
    bad_words_b0 = 0;
    for (int unsigned ss = 0; ss < KM; ss++)
      for (int unsigned rr = 0; rr < MX; rr++) begin
        gotw = dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_a.mem_q[0][ss][rr];
        if (gotw !== f32_of(aval(ss, rr))) begin
          bad_words_a0++;
          if (bad_words_a0 <= 4)
            $display("  A0 step %0d word %0d got %h want %h", ss, rr, gotw,
                     f32_of(aval(ss, rr)));
        end
        gotw = dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_b.mem_q[0][ss][rr];
        if (gotw !== f32_of(bval(ss, rr))) begin
          bad_words_b0++;
          if (bad_words_b0 <= 4)
            $display("  B0 step %0d word %0d got %h want %h", ss, rr, gotw,
                     f32_of(bval(ss, rr)));
        end
      end
    check("V the operand store holds the VRF words bit for bit",
          (bad_words_a0 == 0) && (bad_words_b0 == 0));

    // ---------------------------------------------------------------- 2. vmmacc product
    // First accumulator (acc 0) from the bypassed panel 0.
    issue(enc_mmacc(5'd8, 3'd0, 1'b0, 1'b1, 1'b0), 64'd0, 64'(MX), VTYPE32);
    do_fence();
    wait_idle(200000);
    for (int unsigned rr = 0; rr < MX; rr++)
      for (int unsigned cc = 0; cc < MX; cc++)
        tile0[rr][cc] = dut.i_backend.mxu_tile_sink[rr][cc];

    bad_tile0 = 0;
    for (int unsigned rr = 0; rr < MX; rr++)
      for (int unsigned cc = 0; cc < MX; cc++) begin
        gotw = tile0[rr][cc];
        if (gotw !== f32_of(ref_c[rr][cc])) begin
          bad_tile0++;
          if (bad_tile0 <= 4)
            $display("  bypass tile[%0d][%0d] got %h (%f) want %h (%0d)",
                     rr, cc, gotw, sxrv_pkg::sxrv_f32_to_real(gotw),
                     f32_of(ref_c[rr][cc]), ref_c[rr][cc]);
        end
      end
    check("V the vmmacc on the bypassed panel matches the hand-computed reference",
          (bad_tile0 == 0) && (ref_nonzero == MX * MX));

    // The same panel delivered by DMA into panel 1, on a second accumulator.
    issue(enc_dma2d(5'd0), 64'(DESC_BASE + 0 * 64), 64'd0, 64'h0);
    issue(enc_dma2d(5'd0), 64'(DESC_BASE + 1 * 64), 64'd0, 64'h0);
    wait_panel(PS_A1, 3'd2);
    wait_panel(PS_B1, 3'd2);
    issue(enc_dmawait(3'd0, 5'd0), 64'd0, 64'd0, 64'h0);
    issue(enc_dmawait(3'd1, 5'd0), 64'd0, 64'd0, 64'h0);
    do_fence();
    wait_idle(200000);
    check("V the DMA-filled comparison panels reached READY",
          (dut.i_backend.mx_feed_panel_state[PS_A1] == 3'd2) &&
          (dut.i_backend.mx_feed_panel_state[PS_B1] == 3'd2));

    issue(enc_mmacc(5'd8, 3'd1, 1'b0, 1'b1, 1'b1), 64'd0, 64'(MX), VTYPE32);
    do_fence();
    wait_idle(200000);
    for (int unsigned rr = 0; rr < MX; rr++)
      for (int unsigned cc = 0; cc < MX; cc++)
        tile1[rr][cc] = dut.i_backend.mxu_tile_sink[rr][cc];

    bad_tile1 = 0;
    bad_tile_eq = 0;
    for (int unsigned rr = 0; rr < MX; rr++)
      for (int unsigned cc = 0; cc < MX; cc++) begin
        if (tile1[rr][cc] !== f32_of(ref_c[rr][cc])) bad_tile1++;
        if (tile1[rr][cc] !== tile0[rr][cc]) bad_tile_eq++;
      end
    check("V the DMA-filled panel produces the same product as the bypassed one",
          (bad_tile1 == 0) && (bad_tile_eq == 0));

    // ---------------------------------------------------------------- 3. zero AXI traffic
    check("V zero AXI beats fell in the P region or the panel window during the bypass",
          (axi_rd_watch_q == 0) && (axi_wr_watch_q == 0) &&
          (axi_rd_all_q > 0));

    // ---------------------------------------------------------------- 4a. DMA vs bypass
    // Fill panel 0 again by bypass, then aim a DMA descriptor at it while it is READY.
    issue(enc_vmpanel(R_A, 1'b0, 1'b0), 64'd0, 64'd64, VTYPE32);
    issue(enc_vmpanel(R_B, 1'b1, 1'b0), 64'd0, 64'd64, VTYPE32);
    do_fence();
    wait_idle(200000);
    check("V the second bypass fill made panel 0 READY",
          (dut.i_backend.mx_feed_panel_state[PS_A0] == 3'd2) &&
          (dut.i_backend.mx_feed_panel_state[PS_B0] == 3'd2));

    stalls_before = dut.i_backend.mx_feed_stalls;
    issue(enc_dma2d(5'd0), 64'(DESC_BASE + 2 * 64), 64'd0, 64'h0);
    repeat (150) @(negedge clk);
    check("V the DMA descriptor aimed at the bypass-owned panel was stalled",
          (dut.i_backend.mx_feed_stalls > stalls_before) &&
          (dut.i_backend.mx_feed_panel_state[PS_A0] == 3'd2));
    check_panel_words_a0(1'b0);
    check("V the stalled DMA did not corrupt the bypass-owned panel",
          (bad_words_dma_a0 == 0));

    // Consume panel 0 to release it: this is the vmmacc the ready panel is for. Its
    // accumulator is resident on acc 0, so load = 0 continues it; the tile map may evict
    // the other committed shadow slot, which the unit handles itself.
    issue(enc_mmacc(5'd8, 3'd0, 1'b0, 1'b0, 1'b0), 64'd0, 64'(MX), VTYPE32);
    do_fence();
    wait_idle(200000);
    // The blocked DMA now completes into panel A0 with its own source image.
    wait_panel(PS_A0, 3'd2);
    issue(enc_dmawait(3'd2, 5'd0), 64'd0, 64'd0, 64'h0);
    do_fence();
    wait_idle(200000);

    check_panel_words_a0(1'b1);
    check("V the stalled DMA resumed into the freed panel with its own words",
          (bad_words_dma_a0 == 0));

    // ---------------------------------------------------------------- 4b. refused bypass
    // Panel 0 A is READY (owned by the DMA data). A vmpanel aimed at it must be refused
    // with a precise illegal-instruction fault, leaving the panel untouched.
    fc_before = fault_cnt;
    issue(enc_vmpanel(R_A, 1'b0, 1'b0), 64'd0, 64'd64, VTYPE32);
    wait_idle(200000);
    repeat (4) @(negedge clk);
    check("V the bypass aimed at a non-FREE panel was refused with cause 2 and tval",
          (fault_cnt == fc_before + 1) && (last_fault_cause == 4'd2) &&
          (last_fault_tval[31:0] == enc_vmpanel(R_A, 1'b0, 1'b0)));
    check("V the refused bypass left the panel READY and its words intact",
          (dut.i_backend.mx_feed_panel_state[PS_A0] == 3'd2) &&
          (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_a.pstate_q[0] == 2'd2));
    check_panel_words_a0(1'b1);
    check("V the refused bypass did not overwrite the panel", bad_words_dma_a0 == 0);

    // ---------------------------------------------------------------- 5. killed transfer
    check("V panel 1 is FREE before the kill test",
          (dut.i_backend.mx_feed_panel_state[PS_A1] == 3'd0) &&
          (dut.i_backend.mx_feed_panel_state[PS_B1] == 3'd0));
    epoch_a1_before = dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_a.epoch_q[1];

    // Issue the transfer, wait until the operand store has opened the FILL, then kill it.
    issue(enc_vmpanel(R_A, 1'b0, 1'b1), 64'd0, 64'd64, VTYPE32);
    begin : kill_wait
      int unsigned kw = 0;
      while ((dut.i_backend.mx_feed_panel_state[PS_A1] != 3'd1) && kw < 5000) begin
        @(negedge clk);
        kw++;
      end
      if (kw >= 5000) $display("  kill_wait: panel A1 never entered FILL");
    end
    check("V the killed transfer had opened a FILL before the kill",
          dut.i_backend.mx_feed_panel_state[PS_A1] == 3'd1);
    tb_flush = 1'b1;
    @(negedge clk);
    tb_flush = 1'b0;
    repeat (6) @(negedge clk);
    wait_idle(200000);

    check("V the killed transfer left the feed buffer and operand store FREE/IDLE",
          (dut.i_backend.mx_feed_panel_state[PS_A1] == 3'd0) &&
          (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_a.pstate_q[1] == 2'd0) &&
          (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_a.ready_o[1] == 1'b0));
    check("V the killed transfer left no owned fill and did not bump the epoch",
          (dut.i_backend.i_mx_feed.byp_own_q == 4'd0) &&
          (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_a.epoch_q[1] == epoch_a1_before));
    check("V a vmmacc cannot claim the killed half-filled panel",
          (dut.i_backend.mx_feed_panel_state[PS_A1] != 3'd2) &&
          (dut.i_backend.mx_feed_panel_state[PS_A1] != 3'd3));

    // The panel must be reusable: a fresh bypass into panel 1 succeeds and is bit-exact.
    issue(enc_vmpanel(R_A, 1'b0, 1'b1), 64'd0, 64'd64, VTYPE32);
    do_fence();
    wait_idle(200000);
    bad_words_a1 = 0;
    for (int unsigned ss = 0; ss < KM; ss++)
      for (int unsigned rr = 0; rr < MX; rr++) begin
        gotw = dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_a.mem_q[1][ss][rr];
        if (gotw !== f32_of(aval(ss, rr))) begin
          bad_words_a1++;
          if (bad_words_a1 <= 4)
            $display("  A1 step %0d word %0d got %h want %h", ss, rr, gotw,
                     f32_of(aval(ss, rr)));
        end
      end
    check("V the panel was reusable after the kill and holds the VRF words",
          (bad_words_a1 == 0) &&
          (dut.i_backend.mx_feed_panel_state[PS_A1] == 3'd2) &&
          (dut.i_backend.mx_feed_commits == 32'd8));

    // ---------------------------------------------------------------- 6. decode/dispatch
    begin : decode_checks
      sxrv_pkg::decoded_t d;
      d = sxrv_pkg::sxrv_decode(enc_vmpanel(R_A, 1'b0, 1'b1));
      check("V decode: vmpanel.v -> OP_VMPANEL on FU_MXU, no vreg write, source in vd",
            d.valid && (d.op == sxrv_pkg::OP_VMPANEL) && (d.fu == sxrv_pkg::FU_MXU) &&
            !d.writes_vreg && (d.vd == R_A) &&
            !sxrv_pkg::sxrv_uses_vrf_sources(sxrv_pkg::OP_VMPANEL) &&
            sxrv_pkg::sxrv_reads_vd(enc_vmpanel(R_A, 1'b0, 1'b1), 1'b1, '0, 1'b1));
      // funct3 = 001 is the FP8 conversion group since the encoding fix; an
      // undecoded custom-2 funct3 (010) must still be rejected.
      check("V decode: custom-2 with funct3 = 010 is rejected as invalid",
            !sxrv_pkg::sxrv_decode({10'd0, 1'b0, 1'b0, 5'd0, 3'd2, 5'd0,
                                    sxrv_pkg::OPC_CUSTOM2}).valid);
    end

    // A reserved bit set on the same shape reaches the unit and must fault with cause 2 and
    // the instruction word in tval, leaving the target panel FREE.
    illegal_word = enc_vmpanel(R_A, 1'b1, 1'b1) | 32'h0000_8000;  // bit 15 reserved
    fc_before2 = fault_cnt;
    issue(illegal_word, 64'd0, 64'd64, VTYPE32);
    wait_idle(200000);
    repeat (4) @(negedge clk);
    check("V the illegal reserved-bit encoding faulted with cause 2 and the word in tval",
          (fault_cnt == fc_before2 + 1) && (last_fault_cause == 4'd2) &&
          (last_fault_tval[31:0] == illegal_word));
    check("V the illegal encoding wrote no panel",
          (dut.i_backend.mx_feed_panel_state[PS_B1] == 3'd0) &&
          (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_b.pstate_q[1] == 2'd0));

    // ---------------------------------------------------------------- summary
    check("V no instruction timed out in issue", issue_timeouts == 0);
    check("V the panel frontend aborted no fills", dut.i_backend.mx_feed_aborts == 32'd0);
    check("V zero AXI beats touched the P/panel region over the whole run",
          (axi_rd_watch_q == 0) && (axi_wr_watch_q == 0));

    $display("  V: cycles=%0d, v2p_busy=%0d, feed_commits=%0d, feed_stalls=%0d, axi_rd=%0d, axi_wr=%0d",
             cyc, v2p_busy_cycles_q, dut.i_backend.mx_feed_commits,
             dut.i_backend.mx_feed_stalls, axi_rd_all_q, axi_wr_all_q);
    $display("  V: %0d checks, %0d errors", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_mx_v2p: %0d failure(s)", errors);
    $finish;
  end

endmodule

`endif // TB_SXRV_MX_V2P_SV
