// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// End-to-end testbench for the Phase 1 SX-RV core: CV-X-IF issue, sequencer, lane array,
// unit-stride loader/storer, AXI4 memory model.
//
// It drives the core the way CVA6 will: one instruction per cycle on the issue port, with
// rs1 carrying the base address and vl/vtype on the sideband. The building blocks are
// therefore the real things - a load fills the vector register file through the HBLSU, an
// ALU or FMA operation consumes it in the lanes, a store drains it back - and every check
// is made against memory that the testbench itself wrote and read through the hierarchy of
// the AXI model, not against an internal signal.
//
// Memory map (byte addresses into the RAM model):
//   0x1000 A   0x2000 B   0x3000 C      integer vectors, 128 elements of 64 bits
//   0x4000 X   0x5000 Y   0x6000 Z      FP64 vectors, 128 elements of 64 bits
//
// The test programs:
//   T2  C = A + B                       integer add through the memory path
//   T3  Z = X*Y + Z                     the DAXPY-shaped kernel, FP64 fused multiply-add
//   T4  C = A + B with vl = 40          a short VFU operation must not touch the tail
//   T5  vmmacc.k32                       a malformed matrix op must raise a precise fault
//   T6  vadd, fence.v, vadd              the barrier orders them and both results are right
//   T7  two independent operations       the two dispatch ports must be used together
//   T9  vgather of 128 permuted addresses  the indexed path, through the same AXI port
//   T8  the same add on N_LANES = 8      one parameter, twice the lanes, same answer

`ifndef TB_SXRV_CORE_SV
`define TB_SXRV_CORE_SV

module tb_sxrv_core #(
    // 0 = SFU path B (PWL), 1 = SFU path A (micro-sequenced through lane FP macro).
    // Overridable at Verilator compile time with -GSFU_MODE_MICRO=1.
    parameter bit SFU_MODE_MICRO = 1'b0
);

  localparam int unsigned L4     = 4;
  localparam int unsigned L8     = 8;
  localparam int unsigned ELEMS  = sxrv_pkg::ELEMS_PER_LANE;
  localparam int unsigned VL4    = L4 * ELEMS;   // 128
  localparam int unsigned VL8    = L8 * ELEMS;   // 256
  localparam int unsigned AXI_W  = 512;
  localparam int unsigned AXI_ID = 4;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #1 clk = ~clk;

  // Cycle counter. A vector core's first-order performance number is elements per cycle,
  // and it is the only way to state honestly how far the Phase 1 element cadence is from
  // the 32-elements-per-cycle target: every element costs a register-file read per
  // operand, which is the operand collector's job (Phase 2).
  int unsigned cyc;
  always_ff @(posedge clk) if (!rst_n) cyc <= 0; else cyc <= cyc + 1;

  int unsigned checks = 0;
  int unsigned errors = 0;

  // binary64 conversion for the expected-value side, so the testbench does not have to
  // hand-write 128 constants.
  function automatic logic [63:0] f64(input real v);
    f64 = $realtobits(v);
  endfunction

  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL %0s", name);
    end else begin
      $display("PASS %0s", name);
    end
  endtask

  // ---------------------------------------------------------------------------------
  // Two cores: four lanes (the simulation default) and eight lanes (the parameter proof)
  // ---------------------------------------------------------------------------------
  // CV-X-IF issue
  logic             i_valid, i_ready, i_accept;
  logic [31:0]      i_instr;
  logic [7:0]       i_id;
  logic [63:0]      i_rs1, i_rs2, i_vl, i_vtype;
  logic [15:0]      i_vstart;

  // Result / fault
  logic             r_valid, r_ready, r_we;
  logic [7:0]       r_id;
  logic [63:0]      r_data;
  logic [4:0]       r_rd;
  logic             f_valid;
  logic [7:0]       f_id;
  logic [63:0]      f_tval;
  logic [3:0]       f_cause;

  // Status
  logic             busy, empty, barrier;
  logic [4:0]       viq_count;
  logic [7:0]       free_pr;
  logic [31:0]      perf_accept, perf_dispatch, perf_dual, perf_elem, perf_compute, perf_stall;
  logic [31:0]      perf_bridge_busy, perf_bridge_fill_stall, perf_bridge_drain_stall;
  logic [31:0]      perf_bridge_copy_cycles, perf_bridge_lsu_conflict, perf_bridge_bytes;

  // AXI master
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

  // The DMA's own AXI4 master and its memory. Two ports and two models rather than one shared
  // fabric, because this bench is about the instruction path and not about arbitration: what it has
  // to show is that a copy runs to completion while the core does nothing, that `dma.wait` is what
  // orders it, and that a refused descriptor traps at the wait.
  logic [AXI_ID-1:0] dma_arid, dma_awid, dma_rid, dma_bid;
  logic [31:0]       dma_araddr, dma_awaddr;
  logic [7:0]        dma_arlen, dma_awlen;
  logic [2:0]        dma_arsize, dma_awsize;
  logic [1:0]        dma_arburst, dma_awburst, dma_rresp, dma_bresp;
  logic              dma_arvalid, dma_arready, dma_rvalid, dma_rready, dma_rlast;
  logic              dma_awvalid, dma_awready, dma_wvalid, dma_wready, dma_wlast, dma_bvalid, dma_bready;
  logic [AXI_W-1:0]  dma_rdata, dma_wdata;
  logic [AXI_W/8-1:0] dma_wstrb;
  logic [sxrv_pkg::DMA_TAGS-1:0] dma_done, dma_fault;
  logic [2:0]        frm = 3'b000;    // rounding mode side band, as the overlay will drive it
  logic [4:0]        fflags;          // sticky FP flags out of the sequencer
  logic              fflags_clear;    // software's fflags write, pulsed by T4c
  logic [1:0]        vxrm = 2'b00;    // fixed-point rounding mode sideband
  logic              vxsat;           // sticky fixed-point saturation flag
  logic              vxsat_clear = 1'b0;
  logic              tb_flush;        // the redirect CVA6 would drive: a kill with no fault behind it
  logic [31:0]       perf_mask_ops, perf_mask_hits, perf_mask_windows;
  logic [31:0]       perf_mask_busy, perf_mask_inval;
  logic [31:0]       perf_mask_drain_conflict, perf_mask_drain_mem_conflict;
  logic [31:0]       perf_mask_dispatch_stall, perf_engine_sfu_conflict;
  logic [31:0]       perf_narrow_sfu_conflict;

  sxrv_core #(
      .N_LANES    (L4),
      .ELEMS      (ELEMS),
      .AXI_DATA_W (AXI_W),
      .AXI_ID_W   (AXI_ID),
      .SFU_MODE   (SFU_MODE_MICRO ? sxrv_sfu_pkg::SFU_IMPL_MICRO : sxrv_sfu_pkg::SFU_IMPL_PWL)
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
      .issue_rs2_i     (i_rs2),
      .vl_i            (i_vl),
      .vtype_i         (i_vtype),
      .vstart_i        (i_vstart),
      .kill_valid_i    (1'b0),
      .kill_id_i       (8'h0),
      .flush_i         (tb_flush),
      .result_valid_o  (r_valid),
      .result_ready_i  (r_ready),
      .result_id_o     (r_id),
      .result_data_o   (r_data),
      .result_rd_o     (r_rd),
      .result_we_o     (r_we),
      .fault_valid_o   (f_valid),
      .fault_id_o      (f_id),
      .fault_tval_o    (f_tval),
      .fault_cause_o   (f_cause),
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
      .fflags_clear_i  (fflags_clear),
      .vxrm_i          (vxrm),
      .vxsat_o         (vxsat),
      .vxsat_clear_i   (vxsat_clear),
      .empty_o         (empty),
      .viq_count_o     (viq_count),
      .free_pr_o       (free_pr),
      .barrier_o       (barrier),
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
      .perf_mask_ops_o  (perf_mask_ops),
      .perf_mask_hits_o (perf_mask_hits),
      .perf_mask_windows_o(perf_mask_windows),
      .perf_mask_busy_o (perf_mask_busy),
      .perf_mask_inval_o(perf_mask_inval),
      .perf_mask_drain_conflict_o(perf_mask_drain_conflict),
      .perf_mask_drain_mem_conflict_o(perf_mask_drain_mem_conflict),
      .perf_mask_dispatch_stall_o(perf_mask_dispatch_stall),
      .perf_engine_sfu_conflict_o(perf_engine_sfu_conflict),
      .perf_narrow_sfu_conflict_o(perf_narrow_sfu_conflict),
      .perf_issued_granules_o(),
      .perf_masked_elem_o(),
      .perf_tail_cycles_o(),
      .perf_reduce_cycles_o(),
      .perf_perm_cycles_o(),
      .perf_viq_raw_stall_o(),
      .perf_sfu_wait_cycles_o(),
      .perf_mxu_wait_rvv_o()
  );

  // Optional random AXI backpressure for T28: both ports pass through channel enables that are
  // independent pseudo-random bits while `bp_rand_en` is high. With the knob low every enable is
  // one and all other tests see the plain shared memory.
  logic        bp_rand_en;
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
  logic [AXI_ID-1:0] m0_arid, m0_awid, m1_arid, m1_awid;
  logic [31:0]       m0_araddr, m0_awaddr, m1_araddr, m1_awaddr;
  logic [7:0]        m0_arlen, m0_awlen, m1_arlen, m1_awlen;
  logic [2:0]        m0_arsize, m0_awsize, m1_arsize, m1_awsize;
  logic [1:0]        m0_arburst, m0_awburst, m1_arburst, m1_awburst;
  logic [AXI_W-1:0]  m0_wdata, m1_wdata;
  logic [AXI_W/8-1:0] m0_wstrb, m1_wstrb;
  logic              m0_wlast, m1_wlast;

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

  // One backing memory shared by the vector LSU (port 0) and the DMA (port 1). Stage 1 of the
  // operand-streaming work: a DMA write is visible to a vector load and a vector store is visible
  // to the DMA without a cache-coherence layer, while the two masters may run concurrently. The
  // back door (`ram_*`) is the 64-bit preload/inspection port.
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
      .clk_i     (clk),
      .rst_ni    (rst_n),
      .lat_i     (16'd4),
      .osd_i     (5'd4),
      .bslots_i  (4'd4),
      .p0_ar_id  (arid),
      .p0_ar_addr(64'(araddr)),
      .p0_ar_len (arlen),
      .p0_ar_size(arsize),
      .p0_ar_burst(arburst),
      .p0_ar_valid(m0_arvalid),
      .p0_ar_ready(m0_arready),
      .p0_r_id   (m0_rid),
      .p0_r_data (m0_rdata),
      .p0_r_resp (m0_rresp),
      .p0_r_last (m0_rlast),
      .p0_r_valid(m0_rvalid),
      .p0_r_ready (m0_rready),
      .p0_aw_id  (awid),
      .p0_aw_addr(64'(awaddr)),
      .p0_aw_len (awlen),
      .p0_aw_size(awsize),
      .p0_aw_burst(awburst),
      .p0_aw_valid(m0_awvalid),
      .p0_aw_ready(m0_awready),
      .p0_w_data (wdata),
      .p0_w_strb (wstrb),
      .p0_w_last (wlast),
      .p0_w_valid(m0_wvalid),
      .p0_w_ready(m0_wready),
      .p0_b_id   (m0_bid),
      .p0_b_resp (m0_bresp),
      .p0_b_valid(m0_bvalid),
      .p0_b_ready(m0_bready),
      .p1_ar_id  (dma_arid),
      .p1_ar_addr(64'(dma_araddr)),
      .p1_ar_len (dma_arlen),
      .p1_ar_size(dma_arsize),
      .p1_ar_burst(dma_arburst),
      .p1_ar_valid(m1_arvalid),
      .p1_ar_ready(m1_arready),
      .p1_r_id   (m1_rid),
      .p1_r_data (m1_rdata),
      .p1_r_resp (m1_rresp),
      .p1_r_last (m1_rlast),
      .p1_r_valid(m1_rvalid),
      .p1_r_ready (m1_rready),
      .p1_aw_id  (dma_awid),
      .p1_aw_addr(64'(dma_awaddr)),
      .p1_aw_len (dma_awlen),
      .p1_aw_size(dma_awsize),
      .p1_aw_burst(dma_awburst),
      .p1_aw_valid(m1_awvalid),
      .p1_aw_ready(m1_awready),
      .p1_w_data (dma_wdata),
      .p1_w_strb (dma_wstrb),
      .p1_w_last (dma_wlast),
      .p1_w_valid(m1_wvalid),
      .p1_w_ready(m1_wready),
      .p1_b_id   (m1_bid),
      .p1_b_resp (m1_bresp),
      .p1_b_valid(m1_bvalid),
      .p1_b_ready(m1_bready),
      .pre_we_i  (ram_we),
      .pre_addr_i(ram_addr),
      .pre_data_i(ram_wdata),
      .peek_addr_i(ram_addr),
      .peek_data_o(ram_rdata)
  );

  // Gated connections back to the two masters. Each channel's valid is removed from the slave and
  // ready/response from the master under the same enable, so neither side advances a beat the
  // other did not handshake.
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

  // The 8-lane proof uses its own core and its own memory so the two never interact.
  logic             i8_valid, i8_ready, i8_accept;
  logic [31:0]      i8_instr;
  logic [7:0]       i8_id;
  logic [63:0]      i8_rs1, i8_vl;
  logic             r8_valid, f8_valid;
  logic [7:0]       f8_id;
  logic [63:0]      f8_tval;
  logic [AXI_ID-1:0] arid8, awid8, rid8, bid8;
  logic [31:0]       araddr8, awaddr8;
  logic [7:0]        arlen8, awlen8;
  logic [2:0]        arsize8, awsize8;
  logic [1:0]        arburst8, awburst8, rresp8, bresp8;
  logic              arvalid8, arready8, rvalid8, rready8, rlast8;
  logic [AXI_W-1:0]  rdata8;
  logic              awvalid8, awready8, wvalid8, wready8, wlast8, bvalid8, bready8;
  logic [AXI_W-1:0]  wdata8;
  logic [AXI_W/8-1:0] wstrb8;

  sxrv_core #(
      .N_LANES    (L8),
      .ELEMS      (ELEMS),
      .AXI_DATA_W (AXI_W),
      .AXI_ID_W   (AXI_ID),
      .SFU_MODE   (SFU_MODE_MICRO ? sxrv_sfu_pkg::SFU_IMPL_MICRO : sxrv_sfu_pkg::SFU_IMPL_PWL)
  ) dut8 (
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
      .issue_valid_i   (i8_valid),
      .issue_ready_o   (i8_ready),
      .issue_instr_i   (i8_instr),
      .issue_id_i      (i8_id),
      .issue_accept_o  (i8_accept),
      .issue_rs1_i     (i8_rs1),
      .issue_rs2_i     ('0),
      .vl_i            (i8_vl),
      .vtype_i         (64'h18),
      .vstart_i       (16'd0),
      .kill_valid_i    (1'b0),
      .kill_id_i       (8'h0),
      .flush_i         (1'b0),
      .result_valid_o  (r8_valid),
      .result_ready_i  (1'b1),
      .result_id_o     (),
      .result_data_o   (),
      .result_rd_o     (),
      .result_we_o     (),
      .fault_valid_o   (f8_valid),
      .fault_id_o      (f8_id),
      .fault_tval_o    (f8_tval),
      .axi_arid_o      (arid8),
      .axi_araddr_o    (araddr8),
      .axi_arlen_o     (arlen8),
      .axi_arsize_o    (arsize8),
      .axi_arburst_o   (arburst8),
      .axi_arvalid_o   (arvalid8),
      .axi_arready_i   (arready8),
      .axi_rid_i       (rid8),
      .axi_rdata_i     (rdata8),
      .axi_rresp_i     (rresp8),
      .axi_rlast_i     (rlast8),
      .axi_rvalid_i    (rvalid8),
      .axi_rready_o    (rready8),
      .axi_awid_o      (awid8),
      .axi_awaddr_o    (awaddr8),
      .axi_awlen_o     (awlen8),
      .axi_awsize_o    (awsize8),
      .axi_awburst_o   (awburst8),
      .axi_awvalid_o   (awvalid8),
      .axi_awready_i   (awready8),
      .axi_wdata_o     (wdata8),
      .axi_wstrb_o     (wstrb8),
      .axi_wlast_o     (wlast8),
      .axi_wvalid_o    (wvalid8),
      .axi_wready_i    (wready8),
      .axi_bid_i       (bid8),
      .axi_bresp_i     (bresp8),
      .axi_bvalid_i    (bvalid8),
      .axi_bready_o    (bready8),
      // No DMA client in the eight-lane proof: it exists to show the parameter reaches the
      // datapath, and the copy engine's port is tied idle for that reason.
      .dma_arid_o      (), .dma_araddr_o  (), .dma_arlen_o  (), .dma_arsize_o  (),
      .dma_arburst_o   (), .dma_arvalid_o (), .dma_arready_i (1'b0),
      .dma_rid_i       ('0), .dma_rdata_i  ('0), .dma_rresp_i (2'b00), .dma_rlast_i (1'b0),
      .dma_rvalid_i    (1'b0), .dma_rready_o (),
      .dma_awid_o      (), .dma_awaddr_o  (), .dma_awlen_o   (), .dma_awsize_o  (),
      .dma_awburst_o   (), .dma_awvalid_o (), .dma_awready_i (1'b0),
      .dma_wdata_o     (), .dma_wstrb_o   (), .dma_wlast_o   (), .dma_wvalid_o  (),
      .dma_wready_i    (1'b0), .dma_bid_i  ('0), .dma_bresp_i (2'b00), .dma_bvalid_i (1'b0),
      .dma_bready_o    (), .dma_done_o    (), .dma_fault_o   (),
      .busy_o          (),
      .frm_i           (3'b000),
      .fflags_o        (),
      .fflags_clear_i  (1'b0),
      .vxrm_i          (2'b00),
      .vxsat_o         (),
      .vxsat_clear_i   (1'b0),
      .empty_o         (),
      .viq_count_o     (),
      .free_pr_o       (),
      .barrier_o       (),
      .perf_accept_o   (),
      .perf_dispatch_o (),
      .perf_dual_o     (),
      .perf_elem_o     (),
      .perf_bridge_busy_o        (),
      .perf_bridge_fill_stall_o  (),
      .perf_bridge_drain_stall_o (),
      .perf_bridge_copy_cycles_o (),
      .perf_bridge_lsu_conflict_o(),
      .perf_bridge_bytes_o       (),
      .perf_mask_ops_o           (),
      .perf_mask_hits_o          (),
      .perf_mask_windows_o       (),
      .perf_mask_busy_o          (),
      .perf_mask_inval_o         (),
      .perf_mask_drain_conflict_o      (),
      .perf_mask_drain_mem_conflict_o  (),
      .perf_mask_dispatch_stall_o      (),
      .perf_engine_sfu_conflict_o      (),
      .perf_narrow_sfu_conflict_o      (),
      .perf_issued_granules_o(),
      .perf_masked_elem_o(),
      .perf_tail_cycles_o(),
      .perf_reduce_cycles_o(),
      .perf_perm_cycles_o(),
      .perf_viq_raw_stall_o(),
      .perf_sfu_wait_cycles_o(),
      .perf_mxu_wait_rvv_o()
  );

  sxrv_axi_ram #(
      .DATA_W  (AXI_W),
      .ID_W    (AXI_ID),
      .LATENCY (4)
  ) i_ram8 (
      .clk_i     (clk),
      .rst_ni    (rst_n),
      .arid_i    (arid8),
      .araddr_i  (araddr8),
      .arlen_i   (arlen8),
      .arsize_i  (arsize8),
      .arburst_i (arburst8),
      .arvalid_i (arvalid8),
      .arready_o (arready8),
      .rid_o     (rid8),
      .rdata_o   (rdata8),
      .rresp_o   (rresp8),
      .rlast_o   (rlast8),
      .rvalid_o  (rvalid8),
      .rready_i  (rready8),
      .awid_i    (awid8),
      .awaddr_i  (awaddr8),
      .awlen_i   (awlen8),
      .awsize_i  (awsize8),
      .awburst_i (awburst8),
      .awvalid_i (awvalid8),
      .awready_o (awready8),
      .wdata_i   (wdata8),
      .wstrb_i   (wstrb8),
      .wlast_i   (wlast8),
      .wvalid_i  (wvalid8),
      .wready_o  (wready8),
      .bid_o     (bid8),
      .bresp_o   (bresp8),
      .bvalid_o  (bvalid8),
      .bready_i  (bready8),
      .tb_we_i   (ram8_we),
      .tb_addr_i (ram8_addr),
      .tb_data_i (ram8_wdata),
      .tb_rdata_o(ram8_rdata)
  );

  // ---------------------------------------------------------------------------------
  // Instruction encoders for the standard map (sxrv_pkg; report 15 section 15.3 has the
  // field tables)
  // ---------------------------------------------------------------------------------
  // vle64.v vd, (rs1): nf = 0, mew = 0, mop = 00, vm = 1, lumop = 00000, width = 111.
  // vle32.v / vse32.v: same shape as the 64-bit forms with the width field set to 32 bits.
  // The datapath takes the element width from vtype, so the encoding and the configuration have
  // to agree - which is exactly the illegal pairing RVV forbids and a test should therefore not
  // get away with by accident.
  function automatic logic [31:0] enc_vld32(input logic [4:0] vd, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_32, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  function automatic logic [31:0] enc_vst32(input logic [4:0] vs3, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_32, vs3, sxrv_pkg::OPC_STORE_FP};
  endfunction

  function automatic logic [31:0] enc_vld(input logic [4:0] vd, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_64, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  // Masked unit-stride load: vm = 0 selects v0 as the predicate.
  function automatic logic [31:0] enc_vld_mask(input logic [4:0] vd, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b0, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_64, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  // vse64.v vs3, (rs1). The data register is vs3, bits [11:7]; bits [24:20] are the store
  // sub-opcode (sumop = 00000) and hold no register at all. The argument keeps its old name
  // and meaning at the call sites; the unit takes the renamed value from pr_acc, which is
  // the mapping of that field.
  function automatic logic [31:0] enc_vst(input logic [4:0] vs3, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_64, vs3, sxrv_pkg::OPC_STORE_FP};
  endfunction

  // SEW16/SEW8 unit-stride forms, same shape with the width field at 101/000.
  function automatic logic [31:0] enc_vld16(input logic [4:0] vd, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_16, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  function automatic logic [31:0] enc_vst16(input logic [4:0] vs3, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_16, vs3, sxrv_pkg::OPC_STORE_FP};
  endfunction

  function automatic logic [31:0] enc_vld8(input logic [4:0] vd, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_8, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  function automatic logic [31:0] enc_vst8(input logic [4:0] vs3, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_8, vs3, sxrv_pkg::OPC_STORE_FP};
  endfunction

  // Masked SEW16 unit-stride forms for the T42 load/store checks (vm = 0 selects v0).
  function automatic logic [31:0] enc_widen(input logic [5:0] f6, input logic [2:0] f3,
                                            input logic [4:0] vd, input logic [4:0] vs2,
                                            input logic [4:0] vs1);
    return {f6, 1'b1, vs2, vs1, f3, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_vld16_mask(input logic [4:0] vd, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b0, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_16, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  function automatic logic [31:0] enc_vst16_mask(input logic [4:0] vs3, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b0, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_16, vs3, sxrv_pkg::OPC_STORE_FP};
  endfunction

  // OP-V arithmetic, .vv and unmasked. The funct3 argument is ignored: the format follows
  // from funct6, and the old 3'b111 at the call sites would now mean vsetvli. vfadd and
  // vfsub share funct6 with vadd and vsub, so a test that needs them has to state OPFVV
  // itself - the FP test below does. F6_VGATHER emits the standard indexed load.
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

  // The compare group: vd[i] = (vs2[i] <op> vs1[i]). The operands are the ones the
  // architecture names, so the reference below compares vs2 against vs1 and not the other
  // way round: the group is not symmetric the way an equality test is.
  function automatic logic [31:0] enc_vcmp(input logic [5:0] f6, input logic [4:0] vd,
                                            input logic [4:0] vs1, input logic [4:0] vs2);
    return {f6, 1'b1, vs2, vs1, sxrv_pkg::F3_OPIVV, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  // The vector-vector integer operations with the format stated.
  //
  // The funct6 space is not global: vsll and vmul have the *same* funct6 (100101) and
  // they are told apart by the format alone. enc_opv picks the format from the funct6,
  // so a shift cannot be encoded through it - it would come out as a multiply, which is
  // what a first version of the shift test did. This encoder says which format it means.
  function automatic logic [31:0] enc_ivv(input logic [5:0] f6, input logic [4:0] vd,
                                          input logic [4:0] vs1, input logic [4:0] vs2);
    return {f6, 1'b1, vs2, vs1, sxrv_pkg::F3_OPIVV, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  // The .vx and .vi forms of the shift group. The .vx form names a scalar register in the
  // rs1 field and takes the *value* of that register from the side band; the .vi form puts
  // the immediate in the same field. The vs2 field still names the source vector in both
  // forms - the immediate replaces the *second* source, not the first - so it is a real
  // operand here and not a zero.
  function automatic logic [31:0] enc_vx(input logic [5:0] f6, input logic [4:0] vd,
                                          input logic [4:0] vs2, input logic [4:0] rs1);
    return {f6, 1'b1, vs2, rs1, sxrv_pkg::F3_OPIVX, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_vi(input logic [5:0] f6, input logic [4:0] vd,
                                          input logic [4:0] vs2, input logic [4:0] imm);
    return {f6, 1'b1, vs2, imm, sxrv_pkg::F3_OPIVI, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  // The FP arithmetic the shared funct6 values cannot express through enc_opv: OPFVV with
  // an explicit funct6.
  function automatic logic [31:0] enc_opv_fp(input logic [5:0] f6, input logic [4:0] vd,
                                             input logic [4:0] vs1, input logic [4:0] vs2);
    return {f6, 1'b1, vs2, vs1, sxrv_pkg::F3_OPFVV, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  // Masked (vm = 0) forms for the P0 unified masked arithmetic work. The mask is always v0;
  // bit 25 is the vm field and clearing it selects the masked path.
  function automatic logic [31:0] enc_opv_m(input logic [5:0] f6, input logic [2:0] f3,
                                            input logic [4:0] vd, input logic [4:0] vs1,
                                            input logic [4:0] vs2);
    logic [2:0] fmt;
    case (f6)
      sxrv_pkg::F6_VMUL: fmt = sxrv_pkg::F3_OPMVV;
      default:           fmt = sxrv_pkg::F3_OPIVV;
    endcase
    return {f6, 1'b0, vs2, vs1, fmt, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_vx_m(input logic [5:0] f6, input logic [4:0] vd,
                                           input logic [4:0] vs2, input logic [4:0] rs1);
    return {f6, 1'b0, vs2, rs1, sxrv_pkg::F3_OPIVX, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_vcmp_m(input logic [5:0] f6, input logic [4:0] vd,
                                             input logic [4:0] vs1, input logic [4:0] vs2);
    return {f6, 1'b0, vs2, vs1, sxrv_pkg::F3_OPIVV, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_opv_fp_m(input logic [5:0] f6, input logic [4:0] vd,
                                               input logic [4:0] vs1, input logic [4:0] vs2);
    return {f6, 1'b0, vs2, vs1, sxrv_pkg::F3_OPFVV, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  // Format-explicit encoders for the fixed-point and multiply groups. Architectural
  // operand order is (vd, vs2, vs1/rs1/uimm); the encoding puts vs2 in bits [24:20] and
  // the second source in [19:15].
  function automatic logic [31:0] enc_vvv(input logic [5:0] f6, input logic [2:0] f3,
                                           input logic [4:0] vd, input logic [4:0] vs2,
                                           input logic [4:0] vs1);
    return {f6, 1'b1, vs2, vs1, f3, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_vvv_m(input logic [5:0] f6, input logic [2:0] f3,
                                             input logic [4:0] vd, input logic [4:0] vs2,
                                             input logic [4:0] vs1);
    return {f6, 1'b0, vs2, vs1, f3, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_vvx(input logic [5:0] f6, input logic [2:0] f3,
                                           input logic [4:0] vd, input logic [4:0] vs2,
                                           input logic [4:0] rs1);
    return {f6, 1'b1, vs2, rs1, f3, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_vvi(input logic [5:0] f6, input logic [2:0] f3,
                                           input logic [4:0] vd, input logic [4:0] vs2,
                                           input logic [4:0] imm);
    return {f6, 1'b1, vs2, imm, f3, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [63:0] t49_val(input int unsigned w, input int unsigned i,
                                          input int unsigned sel);
    logic [63:0] mask, v;
    begin
      mask = (w == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << w) - 64'd1);
      case (sel)
        0: case (i % 8)
             0: v = mask;
             1: v = 64'd1 << (w-1);
             2: v = (64'd1 << (w-1)) - 64'd1;
             3: v = 64'd0;
             4: v = {8{8'h55}};
             5: v = {8{8'hAA}};
             6: v = 64'd1;
             default: v = 64'(i * 37 + 17);
           endcase
        1: case (i % 8)
             0: v = 64'd1;
             1: v = 64'd1 << (w-1);
             2: v = {8{8'h80}};
             3: v = mask;
             4: v = 64'd3;
             5: v = 64'd7;
             6: v = {8{8'h7F}};
             default: v = 64'(i * 51 + 5);
           endcase
        default: case (i % 8)
             0: v = 64'd0;
             1: v = {8{8'h11}};
             2: v = {8{8'h80}};
             3: v = {8{8'h7F}};
             4: v = 64'd1;
             default: v = 64'(i * 29 + 9);
           endcase
      endcase
      t49_val = v & mask;
    end
  endfunction

  function automatic logic t49_fx_inc(input logic g, input logic st,
                                      input logic lsb, input logic [1:0] rm);
    begin
      case (rm)
        2'b00:   t49_fx_inc = g;
        2'b01:   t49_fx_inc = g && (st || lsb);
        2'b10:   t49_fx_inc = 1'b0;
        default: t49_fx_inc = !lsb && (g || st);
      endcase
    end
  endfunction

  // One-element scalar reference for the fixed-point and multiply groups:
  // {sat, result[63:0]}.  a is vs2, b is the second source (already truncated to SEW),
  // acc is the old destination.
  function automatic logic [64:0] t49_elem(
      input logic [63:0] av, input logic [63:0] bv, input logic [63:0] accv,
      input int unsigned w, input sxrv_int_pkg::alu_func_e f,
      input logic [1:0] rm);
    logic [63:0] mask, ea, eb, ec, er, ea_ext, eb_ext;
    logic [63:0] sum;
    logic [64:0] u65, v65, shifted;
    logic signed [64:0] ssum, sdiff, smax, smin, sval, srounded;
    logic signed [127:0] prod;
    logic [127:0] pbits, stmask;
    logic [6:0] sh;
    logic g, st, lsb, inc, ov;
    begin
      mask = (w == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << w) - 64'd1);
      ea = av & mask; eb = bv & mask; ec = accv & mask;
      ea_ext = ea[w-1] ? (ea | ~mask) : ea;
      eb_ext = eb[w-1] ? (eb | ~mask) : eb;
      er = '0; ov = 1'b0;
      smax = $signed((65'd1 << (w-1)) - 65'd1);
      smin = -$signed(65'd1 << (w-1));
      case (f)
        sxrv_int_pkg::AF_VSADDU: begin
          u65 = {1'b0, ea} + {1'b0, eb};
          if (u65 > {1'b0, mask}) begin er = mask; ov = 1'b1; end
          else er = u65[63:0] & mask;
        end
        sxrv_int_pkg::AF_VSADD: begin
          ssum = $signed({{1{ea[w-1]}}, ea_ext}) + $signed({{1{eb[w-1]}}, eb_ext});
          if (ssum > smax) begin er = 64'(smax) & mask; ov = 1'b1; end
          else if (ssum < smin) begin er = 64'(smin) & mask; ov = 1'b1; end
          else er = 64'(ssum) & mask;
        end
        sxrv_int_pkg::AF_VSSUBU: begin
          if (ea < eb) begin er = 64'd0; ov = 1'b1; end else er = (ea - eb) & mask;
        end
        sxrv_int_pkg::AF_VSSUB: begin
          sdiff = $signed({{1{ea[w-1]}}, ea_ext}) - $signed({{1{eb[w-1]}}, eb_ext});
          if (sdiff > smax) begin er = 64'(smax) & mask; ov = 1'b1; end
          else if (sdiff < smin) begin er = 64'(smin) & mask; ov = 1'b1; end
          else er = 64'(sdiff) & mask;
        end
        sxrv_int_pkg::AF_AADDU, sxrv_int_pkg::AF_ASUBU: begin
          if (f == sxrv_int_pkg::AF_AADDU) v65 = {1'b0, ea} + {1'b0, eb};
          else                             v65 = {1'b0, ea} - {1'b0, eb};
          g = v65[0]; lsb = v65[1]; inc = t49_fx_inc(g, 1'b0, lsb, rm);
          shifted = (v65 >> 1) + {64'd0, inc};
          er = shifted[63:0] & mask;
        end
        sxrv_int_pkg::AF_AADD, sxrv_int_pkg::AF_ASUB: begin
          if (f == sxrv_int_pkg::AF_AADD)
            ssum = $signed({{1{ea[w-1]}}, ea_ext}) + $signed({{1{eb[w-1]}}, eb_ext});
          else
            ssum = $signed({{1{ea[w-1]}}, ea_ext}) - $signed({{1{eb[w-1]}}, eb_ext});
          g = ssum[0]; lsb = ssum[1]; inc = t49_fx_inc(g, 1'b0, lsb, rm);
          srounded = ($signed(ssum) >>> 1) + $signed({64'd0, inc});
          er = 64'(srounded) & mask;
        end
        sxrv_int_pkg::AF_SSRL, sxrv_int_pkg::AF_SSRA: begin
          sh = 7'(eb & (64'(w) - 64'd1));
          if (sh == 0) er = ea;
          else begin
            g = ea[sh-1];
            st = |(ea & ((64'd1 << (sh-1)) - 64'd1));
            if (f == sxrv_int_pkg::AF_SSRL) v65 = {1'b0, (ea >> sh)};
            else v65 = {1'b0, 64'($signed(ea_ext) >>> sh)};
            lsb = v65[0]; inc = t49_fx_inc(g, st, lsb, rm);
            er = (v65[63:0] + {63'd0, inc}) & mask;
          end
        end
        sxrv_int_pkg::AF_SMUL: begin
          prod = $signed({{64{ea_ext[63]}}, ea_ext}) * $signed({{64{eb_ext[63]}}, eb_ext});
          pbits = prod;
          g = pbits[w-2];
          stmask = (128'd1 << (w-2)) - 128'd1;
          st = |(pbits & stmask);
          lsb = pbits[w-1];
          inc = t49_fx_inc(g, st, lsb, rm);
          sval = $signed(prod >>> (w-1));
          sval = sval + $signed({64'd0, inc});
          if (sval > smax) begin er = 64'(smax) & mask; ov = 1'b1; end
          else if (sval < smin) begin er = 64'(smin) & mask; ov = 1'b1; end
          else er = 64'(sval) & mask;
        end
        sxrv_int_pkg::AF_MUL: er = (ea * eb) & mask;
        sxrv_int_pkg::AF_MULHU: begin
          prod = $signed({64'd0, ea}) * $signed({64'd0, eb});
          pbits = prod; er = (pbits >> w) & mask;
        end
        sxrv_int_pkg::AF_MULH: begin
          prod = $signed({{64{ea_ext[63]}}, ea_ext}) * $signed({{64{eb_ext[63]}}, eb_ext});
          pbits = prod; er = (pbits >> w) & mask;
        end
        sxrv_int_pkg::AF_MULHSU: begin
          prod = $signed({{64{ea_ext[63]}}, ea_ext}) * $signed({64'd0, eb});
          pbits = prod; er = (pbits >> w) & mask;
        end
        sxrv_int_pkg::AF_MACC:  er = (ec + ((ea * eb) & mask)) & mask;
        sxrv_int_pkg::AF_NMSAC: er = (ec - ((ea * eb) & mask)) & mask;
        sxrv_int_pkg::AF_MADD:  er = (ea + ((ec * eb) & mask)) & mask;
        sxrv_int_pkg::AF_NMSUB: er = (ea - ((ec * eb) & mask)) & mask;
        default: er = ea;
      endcase
      t49_elem = {ov, er};
    end
  endfunction

  // ---------------------------------------------------------------------------------
  // The reference for the compare group
  //
  // The reference is written here, in the bench, from the architecture's definition of the
  // group - and not from the hardware's answer. The operands are named the way the
  // architecture names them: the predicate is a question about vs2 against vs1.
  //
  // The signed comparison is written out rather than leaned on: the sign bit decides which
  // of the two unsigned orderings holds, and when the two signs agree the unsigned
  // comparison of the low bits is the signed one.
  // ---------------------------------------------------------------------------------
  // The operands of T42. Element i of A is i, element i of B is A's element moved by one
  // in one direction or the other, and one element is put into the sign bit so that the
  // signed and the unsigned comparison disagree about it.
  function automatic logic [63:0] t42_a(input int unsigned idx);
    t42_a = (idx == 100) ? 64'h8000_0000_0000_0000 : 64'(idx);
  endfunction

  function automatic logic [63:0] t42_b(input int unsigned idx);
    if (idx == 100) return 64'd0;
    case (idx % 3)
      0:       return t42_a(idx);          // equal
      1:       return t42_a(idx) + 64'd1;  // B above A
      default: return t42_a(idx) - 64'd1;  // B below A
    endcase
  endfunction

  // x < y, signed and unsigned, on 64-bit elements.
  function automatic bit t42_lt_s(input logic [63:0] x, input logic [63:0] y);
    t42_lt_s = (x[63] != y[63]) ? x[63] : (x[63:0] < y[63:0]);
  endfunction

  function automatic bit t42_lt_u(input logic [63:0] x, input logic [63:0] y);
    t42_lt_u = (x[63:0] < y[63:0]);
  endfunction

  // The predicate of element idx for the compare named by kind: 0 = seq, 1 = sne,
  // 2 = slt, 3 = sltu, 4 = sle, 5 = sleu. The question is always asked of vs2 against vs1.
  function automatic bit t42_pred(input int unsigned kind, input int unsigned idx);
    logic [63:0] x, y;
    x = t42_b(idx);   // vs2
    y = t42_a(idx);   // vs1
    case (kind)
      0:    t42_pred = (x == y);
      1:    t42_pred = (x != y);
      2:    t42_pred = t42_lt_s(x, y);
      3:    t42_pred = t42_lt_u(x, y);
      4:    t42_pred = t42_lt_s(x, y) || (x == y);
      default: t42_pred = t42_lt_u(x, y) || (x == y);
    endcase
  endfunction

  // ---------------------------------------------------------------------------------
  // The reference for the mask destination at SEW 16 and SEW 8 (T46)
  //
  // The compare group's mask layout is width-independent: element i is bit i of the
  // register. The operands are still width-specific: each element is the low 16 or 8 bits
  // of the storage slot, and the signed members interpret that width's sign bit. The
  // element values are A[i] and B[i] with the same equal / above / below pattern as T42,
  // and one element sits in the sign bit so the signed and unsigned answers differ.
  // ---------------------------------------------------------------------------------
  function automatic logic [15:0] t46_a16(input int unsigned idx);
    return (idx == 100) ? 16'h8000 : 16'(idx);
  endfunction

  function automatic logic [15:0] t46_b16(input int unsigned idx);
    if (idx == 100) return 16'h0000;
    case (idx % 3)
      0:       return t46_a16(idx);
      1:       return t46_a16(idx) + 16'd1;
      default: return t46_a16(idx) - 16'd1;
    endcase
  endfunction

  function automatic bit t46_lt_s16(input logic [15:0] x, input logic [15:0] y);
    t46_lt_s16 = (x[15] != y[15]) ? x[15] : (x < y);
  endfunction

  function automatic bit t46_pred16(input int unsigned kind, input int unsigned idx);
    logic [15:0] x, y;
    x = t46_b16(idx);   // vs2
    y = t46_a16(idx);   // vs1
    case (kind)
      0:    t46_pred16 = (x == y);
      1:    t46_pred16 = (x != y);
      2:    t46_pred16 = t46_lt_s16(x, y);
      3:    t46_pred16 = (x < y);
      4:    t46_pred16 = t46_lt_s16(x, y) || (x == y);
      default: t46_pred16 = (x < y) || (x == y);
    endcase
  endfunction

  function automatic logic [7:0] t46_a8(input int unsigned idx);
    return (idx == 100) ? 8'h80 : 8'(idx);
  endfunction

  function automatic logic [7:0] t46_b8(input int unsigned idx);
    if (idx == 100) return 8'h00;
    case (idx % 3)
      0:       return t46_a8(idx);
      1:       return t46_a8(idx) + 8'd1;
      default: return t46_a8(idx) - 8'd1;
    endcase
  endfunction

  function automatic bit t46_lt_s8(input logic [7:0] x, input logic [7:0] y);
    t46_lt_s8 = (x[7] != y[7]) ? x[7] : (x < y);
  endfunction

  function automatic bit t46_pred8(input int unsigned kind, input int unsigned idx);
    logic [7:0] x, y;
    x = t46_b8(idx);   // vs2
    y = t46_a8(idx);   // vs1
    case (kind)
      0:    t46_pred8 = (x == y);
      1:    t46_pred8 = (x != y);
      2:    t46_pred8 = t46_lt_s8(x, y);
      3:    t46_pred8 = (x < y);
      4:    t46_pred8 = t46_lt_s8(x, y) || (x == y);
      default: t46_pred8 = (x < y) || (x == y);
    endcase
  endfunction

  // ---------------------------------------------------------------------------------
  // The reference for the unified masked arithmetic and masked compare work (T47)
  //
  // The arithmetic operands are deterministic functions of the element index and width, chosen
  // so that the results wrap inside the element width.  The old destination is a different
  // pattern so preserved slots, agnostic slots and computed slots are all distinguishable.
  // The compare reference uses the same equal / above / below construction as T42 at each width,
  // and reads the predicate as an unsigned-agnostic signed compare.  The mask and old-destination
  // bit patterns are simple periodic functions with both zeroes and ones so every policy edge is
  // exercised in every width.
  // ---------------------------------------------------------------------------------
  function automatic logic [63:0] t47_wmask(input int unsigned sew);
    case (sew)
      64:      t47_wmask = 64'hFFFF_FFFF_FFFF_FFFF;
      32:      t47_wmask = 64'h0000_0000_FFFF_FFFF;
      16:      t47_wmask = 64'h0000_0000_0000_FFFF;
      default: t47_wmask = 64'h0000_0000_0000_00FF;
    endcase
  endfunction

  function automatic logic [63:0] t47_a(input int unsigned sew, input int unsigned i);
    t47_a = (64'(i) * 64'h9E37_79B9_7F4A_7C15 + 64'h1234_5678_9ABC_DEF0) & t47_wmask(sew);
  endfunction

  function automatic logic [63:0] t47_b(input int unsigned sew, input int unsigned i);
    t47_b = (64'(i) * 64'hD1B5_4A32_D192_ED03 + 64'h0FED_CBA9_8765_4321) & t47_wmask(sew);
  endfunction

  function automatic logic [63:0] t47_old(input int unsigned sew, input int unsigned i);
    t47_old = (t47_a(sew, i) ^ (64'(i) * 64'h0123_4567_89AB_CDEF) ^
               64'hA5A5_A5A5_A5A5_A5A5) & t47_wmask(sew);
  endfunction

  function automatic logic [63:0] t47_cmp_a(input int unsigned sew, input int unsigned i);
    logic [63:0] v;
    if (i == 100) begin
      case (sew)
        64:      v = 64'h8000_0000_0000_0000;
        32:      v = 64'h0000_0000_8000_0000;
        16:      v = 64'h0000_0000_0000_8000;
        default: v = 64'h80;
      endcase
    end else begin
      v = 64'(i);
    end
    t47_cmp_a = v & t47_wmask(sew);
  endfunction

  function automatic logic [63:0] t47_cmp_b(input int unsigned sew, input int unsigned i);
    logic [63:0] wm, a;
    wm = t47_wmask(sew);
    a  = t47_cmp_a(sew, i);
    case (i % 3)
      0:       t47_cmp_b = a;
      1:       t47_cmp_b = (a + 64'd1) & wm;
      default: t47_cmp_b = (a + wm) & wm;
    endcase
  endfunction

  function automatic bit t47_lt_s(input int unsigned sew, input logic [63:0] x,
                                  input logic [63:0] y);
    case (sew)
      64:      t47_lt_s = (x[63] != y[63]) ? x[63] : (x < y);
      32:      t47_lt_s = (x[31] != y[31]) ? x[31] : (x[31:0] < y[31:0]);
      16:      t47_lt_s = (x[15] != y[15]) ? x[15] : (x[15:0] < y[15:0]);
      default: t47_lt_s = (x[7] != y[7]) ? x[7] : (x[7:0] < y[7:0]);
    endcase
  endfunction

  function automatic bit t47_pred(input int unsigned sew, input int unsigned i);
    t47_pred = t47_lt_s(sew, t47_cmp_b(sew, i), t47_cmp_a(sew, i));
  endfunction

  function automatic bit t47_mask_bit(input int unsigned i);
    t47_mask_bit = ((i % 3) != 1);
  endfunction

  function automatic bit t47_oldmask_bit(input int unsigned i);
    t47_oldmask_bit = ((i % 4) == 0) || ((i % 4) == 3);
  endfunction

  // ---------------------------------------------------------------------------------
  // The reference for the shift group
  //
  // The shift group is the one group where the *order* of the two operands is easy to get
  // wrong and where a mistake is silent: a shift by the wrong amount is a number, not a
  // fault. The architecture's order is `vsll.vv vd, vs2, vs1` - the value is vs2 and the
  // amount is vs1 - and the reference below keeps that order.
  //
  // The amount is masked to log2(SEW) bits, so at SEW 64 an amount of 64 is a shift by zero.
  // The values put the sign bit up on half the elements, so a logical right shift and an
  // arithmetic one cannot be confused with each other.
  // ---------------------------------------------------------------------------------
  function automatic logic [63:0] t43_val(input int unsigned idx);
    t43_val = (idx % 2 == 0) ? 64'(idx) : (64'h8000_0000_0000_0000 | 64'(idx));
  endfunction

  // The per-element shift amount: 0 to 64, so the masking of the amount is exercised too.
  function automatic logic [63:0] t43_amt(input int unsigned idx);
    t43_amt = 64'(idx % 65);
  endfunction

  // The expected element: kind 0 = left, 1 = logical right, 2 = arithmetic right.
  function automatic logic [63:0] t43_ref(input int unsigned kind, input int unsigned idx,
                                          input logic [63:0] amt);
    logic [63:0] v;
    logic [5:0]  s;
    v = t43_val(idx);
    s = amt[5:0];
    case (kind)
      0:       t43_ref = v << s;
      1:       t43_ref = v >> s;
      default: t43_ref = $signed(v) >>> s;
    endcase
  endfunction

  // ---------------------------------------------------------------------------------
  // The reference for the compare group's scalar and immediate forms
  //
  // The compare group has three forms, and the second and the third are the interesting
  // ones: their second operand is not another vector but a scalar or an immediate, and a
  // mistake in the operand order or in the sign of the immediate is a wrong mask rather
  // than a fault. The questions below are the questions the vector-vector form asks, with
  // the second value supplied instead of read.
  //
  // The element is always the vector one - the group asks "vs2 against vs1" - and the
  // second value is the scalar or the immediate, which is the vs1 side.
  //
  // The immediate is the *signed* five-bit one the specification gives every vector
  // immediate, so 31 is -1 and 15 is 15. The unsigned member reads the same bits as an
  // unsigned value, which is how vmsleu.vi reaches the range 2^SEW-16 to 2^SEW-1.
  // ---------------------------------------------------------------------------------
  function automatic logic [63:0] t44_val(input int unsigned idx);
    t44_val = (idx == 100) ? 64'h8000_0000_0000_0000 : 64'(idx);
  endfunction

  function automatic logic [63:0] t44_imm(input logic [4:0] imm);
    t44_imm = {{59{imm[4]}}, imm};
  endfunction

  // The predicate for the member named by kind: 0 = seq, 1 = sne, 2 = slt, 3 = sltu,
  // 4 = sle, 5 = sleu - the same numbering T42 uses.
  function automatic bit t44_pred(input int unsigned kind, input int unsigned idx,
                                  input logic [63:0] second);
    logic [63:0] x;
    x = t44_val(idx);
    case (kind)
      0:    t44_pred = (x == second);
      1:    t44_pred = (x != second);
      2:    t44_pred = t42_lt_s(x, second);
      3:    t44_pred = t42_lt_u(x, second);
      4:    t44_pred = t42_lt_s(x, second) || (x == second);
      default: t44_pred = t42_lt_u(x, second) || (x == second);
    endcase
  endfunction

  // vmmacc.k32: custom-1, funct3 = 000, k in [19:15], fmt in [24:22], vm = inst[25].
  // The encoding below is deliberately *not* an operation: k = 32 truncates to 0 (no words to
  // run) and vm = 0 (the masked form, which the unit does not implement). Since the matrix unit
  // became real - `sxrv_mxu` answers FU_MXU now, not `sxrv_fu_null` - this test checks the
  // unit's own illegal-instruction path rather than a placeholder's, which is a better test than
  // the one it replaced and needs no change of its own (reports/16 section 16.6).
  function automatic logic [31:0] enc_mmacc(input logic [4:0] vd, input logic [5:0] k);
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'b0, k[4:0], sxrv_pkg::C1_VMMACC, vd,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

  // The same instruction, well formed: vm = 1, fmt = MXF_INT8 (001), and `tile` = 5'd3, which is
  // `acc_id = 0, store = 1, load = 1` - a one-shot pass on accumulator 0. Used by T5d, which is the
  // only test in this bench that asks the matrix unit to *complete* rather than to fault.
  function automatic logic [31:0] enc_mmacc_ok(input logic [4:0] k);
    return {sxrv_pkg::F6_CUSTOM, 1'b1, 3'(sxrv_mx_pkg::MXF_INT8), 2'd0, k,
            sxrv_pkg::C1_VMMACC, 5'd3, sxrv_pkg::OPC_CUSTOM1};
  endfunction

  // A vmmacc pass on an explicit accumulator with load/store residency bits.
  function automatic logic [31:0] enc_mmacc_tile(input logic [4:0] k, input logic [4:0] acc,
                                                 input logic store, input logic load,
                                                 input logic panel = 1'b0);
    // Logical acc[4:3] in [27:26], acc[2:0] in tile[4:2]; zero for legacy 3-bit ids.
    return {sxrv_pkg::F6_CUSTOM[5:2], acc[4:3], 1'b1, 3'(sxrv_mx_pkg::MXF_INT8), 1'b0, panel, k,
            sxrv_pkg::C1_VMMACC, {acc[2:0], store, load}, sxrv_pkg::OPC_CUSTOM1};
  endfunction

  // VMRB bridge instruction: custom-1, funct3 selects the operation, vreg in [11:7],
  // accumulator id in [17:15], half-tile select in bit 12, reserved bits 0.
  function automatic logic [31:0] enc_bridge(input logic [2:0] f3, input logic [4:0] vreg,
                                             input logic [4:0] acc, input logic half);
    // acc[4:3] in [19:18], acc[2:0] in [17:15]; zero for legacy 3-bit ids.
    return {6'd0, 1'b0, 3'd0, 1'b0, half, acc[4:3], acc[2:0], f3, vreg, 7'h2B};
  endfunction

  // fence.v: custom-0, funct3 = 111.
  function automatic logic [31:0] enc_fence();
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'b0, 5'b0, sxrv_pkg::C0_FENCE_V, 5'b0,
            sxrv_pkg::OPC_CUSTOM0};
  endfunction

  // vsfu: custom-0, funct3 = 100, funct6 = sub-op, operand in vs2, vm in bit 25.
  function automatic logic [31:0] enc_vsfu(input logic [5:0] subop, input logic vm,
                                           input logic [4:0] vd, input logic [4:0] vs2);
    return {subop, vm, vs2, 5'b0, sxrv_pkg::C0_VSFU, vd, sxrv_pkg::OPC_CUSTOM0};
  endfunction

  // FP8 conversion group: custom-2, funct3 = 001, sub-op in bits [31:26], operand
  // in vs2, vm in bit 25, reserved-zero vs1 in [19:15].
  function automatic logic [31:0] enc_fp8cvt(input logic [5:0] subop, input logic vm,
                                             input logic [4:0] vd, input logic [4:0] vs2,
                                             input logic [4:0] vs1 = 5'd0);
    return {subop, vm, vs2, vs1, sxrv_pkg::C2_FP8CVT, vd, sxrv_pkg::OPC_CUSTOM2};
  endfunction

  // ---------------------------------------------------------------------------------
  // Memory helpers: the testbench owns the RAM model through its own tasks
  // ---------------------------------------------------------------------------------
  // The RAM model exposes a byte port (tb_we/tb_addr/tb_data/tb_rdata) instead of tasks.
  // The reason is a tool limitation, not a style choice: the simulator resolves
  // hierarchical *signals* but not hierarchical task calls, so a port is the only thing a
  // testbench can actually drive or sample.
  logic        ram_we, ram8_we;
  logic [31:0] ram_addr, ram8_addr;
  logic [63:0] ram_wdata;
  logic [7:0]  ram8_wdata;
  logic [63:0] ram_rdata;
  logic [7:0]  ram8_rdata;

  // The DMA and the vector LSU share one backing store now, so the DMA helpers target the same
  // preload/inspection port as the vector helpers.
  task automatic poke64dma(input int unsigned addr, input logic [63:0] data);
    begin
      @(negedge clk);
      ram_we    = 1'b1;
      ram_addr  = addr & 32'hFFFF_FFF8;
      ram_wdata = data;
      @(negedge clk);
      ram_we = 1'b0;
    end
  endtask

  task automatic peek64dma(input int unsigned addr, output logic [63:0] data);
    begin
      @(negedge clk);
      ram_addr = addr & 32'hFFFF_FFF8;
      @(negedge clk);
      data = ram_rdata;
    end
  endtask

  // The 32-byte descriptor, field by field, exactly as `sxrv_dma`'s header table lays it out.
  task automatic make_desc_dma(input int unsigned a, input logic [63:0] src, input logic [63:0] dst,
                               input logic [31:0] sstr, input logic [31:0] dstr,
                               input logic [15:0] rows, input logic [15:0] cols,
                               input logic [2:0] elem, input logic [2:0] tag);
    poke64dma(a,      src);
    poke64dma(a + 8,  dst);
    // bytes 16..23: the source stride and then the destination stride, four bytes each
    poke64dma(a + 16, {dstr, sstr});
    // bytes 24..31: rows, cols, elem, flags, tag, reserved - eight bits each, which is why the
    // three-bit tag is widened before it is concatenated: a 59-bit concatenation is legal, and it
    // silently shifts every field after it.
    poke64dma(a + 24, {8'd0, {5'd0, tag}, 8'd0, {5'd0, elem}, cols, rows});
  endtask

  // The byte pattern the copy test uses: eight bytes that depend on the row *and* the offset, so a
  // row written at the wrong destination or shifted by a beat is visible rather than plausible.
  function automatic logic [63:0] dpat(input int unsigned r, input int unsigned j);
    logic [63:0] v;
    for (int unsigned b = 0; b < 8; b++)
      v[b*8 +: 8] = 8'((r * 131 + j + b) & 8'hFF);
    return v;
  endfunction

  // dma.2d rs1: custom-1, funct3 = 001. The descriptor address is an operand, not a field.
  function automatic logic [31:0] enc_dma2d(input logic [4:0] rs1);
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'b0, rs1, sxrv_pkg::C1_DMA2D, 5'b0,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

  // dma.wait(tag): custom-1, funct3 = 010, tag in the rs1 field.
  function automatic logic [31:0] enc_dmawait(input logic [2:0] tag, input logic [4:0] rd);
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'b0, tag, sxrv_pkg::C1_DMA_WAIT, rd,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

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

  task automatic peek64(input int unsigned addr, output logic [63:0] data);
    begin
      @(negedge clk);
      ram_addr = addr & 32'hFFFF_FFF8;
      @(negedge clk);
      data = ram_rdata;
    end
  endtask

  // Four bytes, for a 32-bit element. The shared memory exposes one 64-bit word; select the
  // half the 4-byte address names, which is exactly what an odd-length SEW-32 test needs.
  task automatic pk32(input int unsigned addr, output logic [63:0] data);
    begin
      @(negedge clk);
      ram_addr = addr & 32'hFFFF_FFF8;
      @(negedge clk);
      data = {32'd0, (addr & 32'd4) ? ram_rdata[63:32] : ram_rdata[31:0]};
    end
  endtask

  // Two bytes, for the SEW16 masked checks.
  task automatic pk16(input int unsigned addr, output logic [15:0] data);
    logic [63:0] w;
    begin
      pk32(addr, w);
      data = addr[1] ? w[31:16] : w[15:0];
    end
  endtask

  // T45 memory pattern, byte i of seed s: reproducible on both the fill and check sides.
  function automatic logic [7:0] t45_pat(input int unsigned i, input int unsigned seed);
    return 8'((i * 37 + 11 + seed * 73) & 8'hFF);
  endfunction

  task automatic t45_fill_pat(input int unsigned addr, input int unsigned nbytes,
                              input int unsigned seed);
    logic [63:0] w;
    begin
      for (int unsigned base = 0; base < nbytes; base += 8) begin
        w = '0;
        for (int unsigned b = 0; b < 8; b++)
          w[b*8 +: 8] = t45_pat(base + b, seed);
        poke64(addr + base, w);
      end
    end
  endtask

  task automatic t45_check_pat(input string tag, input int unsigned addr,
                               input int unsigned nbytes, input bit tail_check,
                               input logic [7:0] tail_byte);
    logic [63:0] w;
    int unsigned bad;
    bad = 0;
    for (int unsigned base = 0; base < nbytes; base += 8) begin
      peek64(addr + base, w);
      for (int unsigned b = 0; b < 8; b++) begin
        if ((base + b) < nbytes) begin
          if (w[b*8 +: 8] !== t45_pat(base + b, 0)) begin
            bad++;
            if (bad < 4) $display("  %0s byte %0d got %02h want %02h",
                                  tag, base + b, w[b*8 +: 8], t45_pat(base + b, 0));
          end
        end else if (tail_check && (w[b*8 +: 8] !== tail_byte)) begin
          bad++;
          if (bad < 4) $display("  %0s tail byte %0d got %02h want %02h",
                                tag, base + b, w[b*8 +: 8], tail_byte);
        end
      end
    end
    check(tag, bad == 0);
  endtask

  // Fill 32 aligned 32-bit words (128 bytes) with base + i, or check them back.
  task automatic fill_words32(input int unsigned addr, input logic [31:0] base);
    logic [63:0] pair;
    for (int unsigned j = 0; j < 16; j++) begin
      pair = {32'(base + 32'(2*j + 1)), 32'(base + 32'(2*j))};
      poke64(addr + j*8, pair);
    end
  endtask

  task automatic check_words32(input string tag, input int unsigned addr,
                               input logic [31:0] base);
    logic [63:0] gotv;
    int unsigned bad;
    bad = 0;
    for (int unsigned j = 0; j < 32; j++) begin
      pk32(addr + j*4, gotv);
      if (gotv[31:0] !== (base + 32'(j))) begin
        bad++;
        if (bad < 4) $display("  %0s word %0d got %h want %h", tag, j, gotv[31:0], base + 32'(j));
      end
    end
    check($sformatf("%0s (%0d 32-bit words)", tag, 32), bad == 0);
  endtask

  task automatic check_zero_words32(input string tag, input int unsigned addr);
    logic [63:0] gotv;
    int unsigned bad;
    bad = 0;
    for (int unsigned j = 0; j < 32; j++) begin
      pk32(addr + j*4, gotv);
      if (gotv[31:0] !== 32'd0) begin
        bad++;
        if (bad < 4) $display("  %0s word %0d got %h want 0", tag, j, gotv[31:0]);
      end
    end
    check($sformatf("%0s (%0d 32-bit words)", tag, 32), bad == 0);
  endtask

  task automatic poke64_8(input int unsigned addr, input logic [63:0] data);
    for (int unsigned b = 0; b < 8; b++) begin
      @(negedge clk);
      ram8_we    = 1'b1;
      ram8_addr  = addr + b;
      ram8_wdata = data[b*8 +: 8];
    end
    @(negedge clk);
    ram8_we = 1'b0;
  endtask

  task automatic peek64_8(input int unsigned addr, output logic [63:0] data);
    for (int unsigned b = 0; b < 8; b++) begin
      @(negedge clk);
      ram8_addr = addr + b;
      @(negedge clk);
      data[b*8 +: 8] = ram8_rdata;
    end
  endtask

  // ---------------------------------------------------------------------------------
  // Issue: one CV-X-IF transaction, accepted in issue order
  // ---------------------------------------------------------------------------------
  int unsigned timeouts;
  task automatic issue(input logic [31:0] instr, input logic [7:0] id,
                       input logic [63:0] rs1, input logic [63:0] vl,
                       input logic [63:0] vtype = 64'h18,
                       input logic [15:0] vstart = 16'd0);
    begin
      @(negedge clk);
      i_valid = 1'b1;
      i_instr = instr;
      i_id    = id;
      i_rs1   = rs1;
      i_rs2   = '0;
      i_vl    = vl;
      i_vtype = vtype;
      i_vstart = vstart;
      // accept is gated by readiness, so waiting for it is the whole handshake; the
      // extra cycle keeps two issues from sharing a rising edge in the counter monitors.
      // The transaction completes on a cycle where the request is valid, the coprocessor
      // accepts, *and* it can take it. Sampling accept alone would take a combinational
      // response as a completed handshake.
      // Wait at least one clock edge before sampling: accept and ready are combinational,
      // so sampling them in the same time step that valid rises would complete the
      // handshake without a single rising edge having seen the request.
      timeouts = 0;
      do begin
        @(negedge clk);
        timeouts++;
      end while (!(i_accept && i_ready) && timeouts < 100);
      i_valid = 1'b0;
      i_vstart = 16'd0;
      // The CV-X-IF side band describes *this* transaction. Leaving i_vtype at the value just
      // issued is what configured the following test with SEW 32 and made a store fault on a
      // mismatch that did not exist; the contract is that it is only read while valid is high.
      i_vtype = 64'h0;
      @(negedge clk);
      if (verbose_issue)
        $display("  issue id=%0d instr=%h -> accept_total=%0d dispatch_total=%0d viq=%0d",
                 id, instr, perf_accept, perf_dispatch, viq_count);
    end
  endtask

  bit verbose_issue = 1'b0;

  // Push without the idle cycle `issue` leaves behind. Two of these in a row sustain one
  // instruction per cycle, which is the rate CVA6 delivers and the only way the queue can
  // hold two dispatchable operations at once. `issue` is the interactive form: it is used
  // wherever the test wants to observe the core in a known state between instructions.
  task automatic push(input logic [31:0] instr, input logic [7:0] id,
                      input logic [63:0] rs1, input logic [63:0] vl,
                      input logic [63:0] vtype = 64'h18,
                      input logic [15:0] vstart = 16'd0);
    int unsigned n;
    begin
      i_valid = 1'b1;
      i_instr = instr;
      i_id    = id;
      i_rs1   = rs1;
      i_rs2   = '0;
      i_vl    = vl;
      i_vtype = vtype;
      i_vstart = vstart;
      n = 0;
      do begin
        @(negedge clk);
        n++;
      end while (!(i_accept && i_ready) && n < 100);
      if (n >= 100) $display("  push id=%0d: not accepted in 100 cycles", id);
    end
  endtask

  // Release the request line after a run of pushes.
  task automatic push_end();
    begin
      @(negedge clk);
      i_valid = 1'b0;
      i_vtype = 64'h0;
      i_vstart = 16'd0;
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
      // A timeout dump, because the interesting failures here are waits, not wrong answers: the core
      // stays busy forever when a lane blocks on an element no producer will ever write. The five
      // query ports and the frontier table are the whole state of that question - the register a lane
      // is waiting for, whether the table tracks it, and how far it has been written.
      $display("  wait_idle: timed out after %0d cycles", limit);
      $display("  busy=%b empty=%b vfu_busy=%b", busy, empty, dut.i_backend.i_vfu.busy_o);
      $display("  lane0 op=%0d busy=%b collect=%b src_ready=%b q_pr=%0d/%0d/%0d/%0d/%0d",
               dut.i_backend.i_vfu.gen_lane[0].i_lane.ctrl_q.func,
               dut.i_backend.i_vfu.gen_lane[0].i_lane.busy_o,
               dut.i_backend.i_vfu.gen_lane[0].i_lane.collect_q,
               dut.i_backend.i_vfu.gen_lane[0].i_lane.src_ready,
               dut.i_backend.i_vfu.gen_lane[0].i_lane.i_grp.q_pr_i[0],
               dut.i_backend.i_vfu.gen_lane[0].i_lane.i_grp.q_pr_i[1],
               dut.i_backend.i_vfu.gen_lane[0].i_lane.i_grp.q_pr_i[2],
               dut.i_backend.i_vfu.gen_lane[0].i_lane.i_grp.q_pr_i[3],
               dut.i_backend.i_vfu.gen_lane[0].i_lane.i_grp.q_pr_i[4]);
      $display("  q_ready=%b", dut.i_backend.i_vfu.gen_lane[0].i_lane.i_grp.q_ready_o);
      $display("  started=%b", dut.i_backend.i_vfu.gen_lane[0].i_lane.i_grp.started_o);
    end
  endtask

  // Dispatch trace: what the sequencer actually sends to which unit.
  always_ff @(posedge clk) begin
    if (rst_n && verbose_issue) begin
      for (int unsigned f = 0; f < sxrv_pkg::NUM_FU; f++) begin
        if (dut.i_backend.unit_valid[f] && dut.i_backend.unit_ready[f])
          $display("  dispatch fu=%0d op=%0d instr=%h dst=%0d src1=%0d src2=%0d acc=%0d",
                   f, dut.i_backend.unit_req[f].op, dut.i_backend.unit_req[f].instr, dut.i_backend.unit_req[f].pr_dst_g.r[0],
                   dut.i_backend.unit_req[f].pr_src1, dut.i_backend.unit_req[f].pr_src2_g.r[0], dut.i_backend.unit_req[f].pr_old_g.r[0]);
      end
    end
  end

  // AXI activity counters: the first thing to look at when a program produces no data.
  int unsigned n_ar, n_aw, n_w, n_r, n_b;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      n_ar <= 0; n_aw <= 0; n_w <= 0; n_r <= 0; n_b <= 0;
    end else begin
      if (arvalid && arready) n_ar <= n_ar + 1;
      if (awvalid && awready) n_aw <= n_aw + 1;
      if (wvalid  && wready)  n_w  <= n_w  + 1;
      if (rvalid  && rready)  n_r  <= n_r  + 1;
      if (bvalid  && bready)  n_b  <= n_b  + 1;
    end
  end

  // Fault monitor. A count, not a sticky flag: the tests snapshot the count before the
  // instruction and compare afterwards, so nothing but this process ever writes it. An
  // earlier version cleared a sticky flag from the program, which is a second driver of
  // the same variable and read back as a race under Verilator.
  int unsigned fault_cnt;
  int unsigned kill_cycles;    // cycles the sequencer's kill was high
  int unsigned kills0;
  bit          busy_at_kill;
  int unsigned settle;
  logic [63:0] last_fault_tval;
  logic [7:0]  last_fault_id;
  logic [3:0]  last_fault_cause;
  // Last scalar result transaction seen at the core boundary (result_ready is tied high in this
  // bench). A faulting dma.wait with rd != x0 must still complete its transaction with we = 0.
  logic        last_r_we;
  logic [4:0]  last_r_rd;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      last_r_we <= 1'b0;
      last_r_rd <= '0;
    end else if (r_valid && r_ready) begin
      last_r_we <= r_we;
      last_r_rd <= r_rd;
    end
  end
  // Cycles where a DMA copy and an MXU pass are simultaneously busy: the double-buffer overlap
  // measurement for T19.
  int unsigned dma_mxu_overlap_q;
  int unsigned dma_busy_cycles_q, mxu_busy_cycles_q;
  int unsigned mxu_done_seq_q;
  int unsigned mxu_done_cyc_q [0:4095];
  logic        mxu_done_prev_q;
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
      mxu_done_prev_q <= dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.done_valid_o;
      if (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.done_valid_o &&
          !mxu_done_prev_q) begin
        if (mxu_done_seq_q < 4096)
          mxu_done_cyc_q[mxu_done_seq_q] <= cyc;
        mxu_done_seq_q <= mxu_done_seq_q + 1;
      end
    end
  end

  // The VFU's per-lane start vector at its most recent accepted operation. A partial-vl
  // tail-agnostic operation must still start every lane so each lane's readiness table clears
  // and completes the destination lifetime; the VMRB bridge's full-register drain depends on it.
  logic [L4-1:0] vfu_start_mask_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) vfu_start_mask_q <= '0;
    else if (dut.i_backend.i_vfu.disp_valid_i && dut.i_backend.i_vfu.disp_ready_o)
      vfu_start_mask_q <= dut.i_backend.i_vfu.start;
  end
  // Cycles where the VFU and SFU are busy together. Independent operations are expected
  // to overlap in both SFU implementations now: path B shares the lane SFU ports per
  // cycle, and path A arbitrates the shared FP macro per cycle, so the old whole-operation
  // VFU/SFU serialisation boundary is gone.
  int unsigned sfu_vfu_overlap_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) sfu_vfu_overlap_q <= 0;
    else if (dut.i_backend.i_vfu.busy_o && dut.i_backend.sfu_busy)
      sfu_vfu_overlap_q <= sfu_vfu_overlap_q + 1;
  end
  // Cycles where the FP8 conversion engine and a VFU cross-lane engine are both in
  // flight: the conversion owns its own lane channel and groupscore producer port.
  int unsigned cvt_eng_overlap_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) cvt_eng_overlap_q <= 0;
    else if (dut.i_backend.sfu_cvt_busy &&
             (dut.i_backend.vfu_narrow_busy || dut.i_backend.vfu_widen_busy ||
              dut.i_backend.vfu_perm_busy))
      cvt_eng_overlap_q <= cvt_eng_overlap_q + 1;
  end
  // Physical-register free-count watcher for the vl=0 no-op tests: a zero-length
  // operation must never take a fresh physical register even temporarily.
  logic       free_watch_en;
  logic [7:0] free_min_seen;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      free_watch_en <= 1'b0;
      free_min_seen <= '0;
    end else if (free_watch_en && (free_pr < free_min_seen)) begin
      free_min_seen <= free_pr;
    end
  end
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      fault_cnt       <= 0;
      kill_cycles     <= 0;
      last_fault_tval <= '0;
      last_fault_id   <= '0;
      last_fault_cause <= 4'd0;
    end else if (f_valid) begin
      fault_cnt       <= fault_cnt + 1;
      last_fault_tval <= f_tval;
      last_fault_id   <= f_id;
      last_fault_cause <= f_cause;
    end
    if (rst_n && dut.seq_kill) kill_cycles <= kill_cycles + 1;
  end

  // ---------------------------------------------------------------------------------
  // Programs
  // ---------------------------------------------------------------------------------
  logic [63:0] got, want;
  int signed mx_a_mat [8][4];
  int signed mx_b_mat [4][8];
  int signed mx_c_mat [8][8];

  // ---------------------------------------------------------------- T10 SEW 32 end to end
  //
  // A 32-bit element is half a granule, so this program exercises every place the width reaches:
  // the lane computes two elements per granule, the loader fills a granule with byte strobes when
  // `vl` ends on an odd element, and the store writes 4 bytes per element rather than 8.
  //
  // A[i] = 0x100 + i and B[i] = 0x200 + i, so C[i] = 0x300 + 2i, all exact in 32-bit integer
  // arithmetic. The odd-length case is the one that matters: with vl = 5 the fifth element is the
  // low half of granule 2 and the *sixth* word of C must keep the sentinel it was given.
  task automatic run_add32(input int unsigned a_addr, input int unsigned b_addr,
                           input int unsigned c_addr, input logic [63:0] vl,
                           input int unsigned elems_to_check);
    logic [63:0] vt32;
    logic [63:0] pair;
    int unsigned bad;
    begin
      vt32 = 64'h0000_0000_0000_0010;          // vsew = 32, vlmul = 1
      bad  = 0;
      for (int unsigned j = 0; j < 5; j++) begin
        if (j < 4) begin
          poke64(a_addr + j * 8, {32'(32'h100 + 2*j + 1), 32'(32'h100 + 2*j)});
          poke64(b_addr + j * 8, {32'(32'h200 + 2*j + 1), 32'(32'h200 + 2*j)});
        end
        poke64(c_addr + j * 8, 64'hDEAD_BEEF_DEAD_BEEF);
      end
      issue(enc_vld32(5'd1, 5'd0), 8'd60, 64'(a_addr), vl, vt32);
      issue(enc_vld32(5'd2, 5'd0), 8'd61, 64'(b_addr), vl, vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd3, 5'd1, 5'd2), 8'd62, 64'd0, vl, vt32);
      issue(enc_vst32(5'd3, 5'd0), 8'd63, 64'(c_addr), vl, vt32);
      wait_idle(2000);
      // Put the side band back where the rest of the suite expects it. i_vtype is a level signal
      // the core samples per instruction, so a test that leaves it at SEW 32 configures *later*
      // tests as well - which is how this one first broke the dual-dispatch test that follows it.
      @(negedge clk);
      i_vtype = 64'h0;
      for (int unsigned i = 0; i < elems_to_check; i++) begin
        pk32(c_addr + i * 4, pair);
        if (pair[31:0] !== (32'h0000_0300 + 2 * i)) begin
          bad++;
          $display("  T8 C[%0d] = %h, want %h", i, pair[31:0], 32'h0000_0300 + 2 * i);
        end
      end
      check($sformatf("T10 SEW 32: %0d elements of A+B stored as 4-byte words", elems_to_check),
            bad == 0);
    end
  endtask

  task automatic run_add(input int unsigned a_addr, input int unsigned b_addr,
                         input int unsigned c_addr, input logic [63:0] vl,
                         input int unsigned elems_to_check);
    begin
      issue(enc_vld(5'd1, 5'd0), 8'd1, 64'(a_addr), vl);
      issue(enc_vld(5'd2, 5'd0), 8'd2, 64'(b_addr), vl);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd3, 5'd1, 5'd2), 8'd3, 64'd0, vl);
      issue(enc_vst(5'd3, 5'd0), 8'd4, 64'(c_addr), vl);
      wait_idle(20000);
    end
  endtask

  // The check for the shift group: every element of a stored result against the reference.
  // The amount is per element in the .vv form and one value for the whole vector in the
  // .vx and .vi forms, and `fixed` says which of the two the test is looking at.
  task automatic check_shift(input string tag, input int unsigned kind,
                             input int unsigned base, input int unsigned elems,
                             input logic [63:0] fixed_amt, input bit fixed);
    logic [63:0] w;
    logic [63:0] amt;
    int unsigned bad;
    int unsigned shown;
    begin
      bad   = 0;
      shown = 0;
      for (int unsigned j = 0; j < elems; j++) begin
        peek64(base + j*8, w);
        amt = fixed ? fixed_amt : t43_amt(j);
        if (w !== t43_ref(kind, j, amt)) begin
          bad++;
          if (shown < 4) begin
            $display("  %s element %0d: got %h expected %h", tag, j, w, t43_ref(kind, j, amt));
            shown++;
          end
        end
      end
      check(tag, bad == 0);
    end
  endtask

  // The check for a mask: the sixteen bytes of the mask against the predicates the bench
  // computed. The mask is stored as two granules of the destination register, so byte j of
  // the mask is byte (j mod 8) of word (j / 8).
  task automatic check_mask(input string tag, input int unsigned base,
                            input int unsigned kind, input logic [63:0] second);
    logic [7:0] exp_byte [16];
    logic [63:0] w64;
    int unsigned bad;
    int unsigned shown;
    begin
      for (int unsigned jb = 0; jb < 16; jb++) begin
        exp_byte[jb] = '0;
        for (int unsigned ib = 0; ib < 8; ib++)
          if (t44_pred(kind, 8*jb + ib, second)) exp_byte[jb] = exp_byte[jb] | (8'h01 << ib);
      end
      bad   = 0;
      shown = 0;
      for (int unsigned jb = 0; jb < 16; jb += 8) begin
        peek64(base + jb, w64);
        for (int unsigned ib = 0; ib < 8; ib++) begin
          if (w64[8*ib +: 8] !== exp_byte[jb + ib]) begin
            bad++;
            if (shown < 4) begin
              $display("  %s byte %0d: got %h expected %h", tag, jb + ib,
                       w64[8*ib +: 8], exp_byte[jb + ib]);
              shown++;
            end
          end
        end
      end
      check(tag, bad == 0);
    end
  endtask


  // ---------------------------------------------------------------------------------
  // T54 narrowing fixed-point reference and case driver
  // ---------------------------------------------------------------------------------
  function automatic logic [63:0] t54_src_val(input int unsigned sw,
                                              input int unsigned e,
                                              input int unsigned seed);
    logic [63:0] mask, v;
    begin
      mask = (sw == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << sw) - 64'd1);
      case ((e + seed * 3) % 10)
        0: v = mask;
        1: v = 64'd1 << (sw - 1);
        2: v = (64'd1 << (sw - 1)) - 64'd1;
        3: v = 64'd0;
        4: v = 64'd1;
        5: v = mask ^ 64'd1;
        6: v = 64'hAAAA_AAAA_AAAA_AAAA;
        7: v = 64'h5555_5555_5555_5555;
        8: v = (64'd1 << (sw - 2)) - 64'd1;
        default: v = 64'(e) * 64'h9E37_79B9_7F4A_7C15 + 64'(seed) * 64'd17;
      endcase
      t54_src_val = v & mask;
    end
  endfunction

  function automatic logic [63:0] t54_old_val(input int unsigned sew,
                                              input int unsigned e,
                                              input int unsigned seed);
    logic [63:0] v;
    int unsigned nb;
    begin
      v = 64'd0;
      nb = sew / 8;
      for (int unsigned b = 0; b < 8; b++)
        if (b < nb)
          v[b*8 +: 8] = 8'h30 + 8'((e * 29 + b * 17 + seed * 7) & 8'h7F);
      t54_old_val = v;
    end
  endfunction

  function automatic logic [64:0] t54_narrow_ref(input logic [63:0] srcv,
                                                 input logic [63:0] shamt,
                                                 input int unsigned sew,
                                                 input logic [1:0] op,
                                                 input logic [1:0] rm);
    logic [127:0] swmask, v, usum, umax, u_shift, mask_ext;
    logic signed [127:0] s, smax, smin, s_shift;
    logic [63:0] mask, res64;
    logic g, st, lsb, inc, sat;
    int unsigned sw, sh;
    begin
      sw = 2 * sew;
      mask = (sew == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << sew) - 64'd1);
      swmask = (128'd1 << sw) - 128'd1;
      v = {64'd0, srcv} & swmask;
      sh = int'(shamt) & (sw - 1);
      g = 1'b0; st = 1'b0; lsb = v[0];
      if (sh != 0) begin
        g = v[sh - 1];
        lsb = v[sh];
        if (sh > 1)
          st = |(v & ((128'd1 << (sh - 1)) - 128'd1));
      end
      inc = (sh == 0) ? 1'b0 : t49_fx_inc(g, st, lsb, rm);
      if (v[sw-1]) s = $signed(v | ~swmask);
      else         s = $signed(v & swmask);
      s_shift = s >>> sh;
      u_shift = v >> sh;
      sat = 1'b0;
      res64 = 64'd0;
      case (op)
        2'd0: res64 = u_shift[63:0] & mask;
        2'd1: res64 = s_shift[63:0] & mask;
        2'd2: begin
          usum = u_shift + {{127{1'b0}}, inc};
          umax = {64'd0, mask};
          if (usum > umax) begin res64 = mask; sat = 1'b1; end
          else res64 = usum[63:0] & mask;
        end
        default: begin
          smax = (128'sd1 << (sew - 1)) - 1;
          smin = -(128'sd1 << (sew - 1));
          s_shift = s_shift + {{127{1'b0}}, inc};
          if (s_shift > smax) begin res64 = 64'(smax) & mask; sat = 1'b1; end
          else if (s_shift < smin) begin res64 = 64'(smin) & mask; sat = 1'b1; end
          else res64 = s_shift[63:0] & mask;
        end
      endcase
      t54_narrow_ref = {sat, res64};
    end
  endfunction

  task automatic t54_run_case(
      input int unsigned sew,
      input logic [1:0] op,
      input logic [1:0] rm,
      input logic [2:0] form,       // 0=.wi, 1=.wx, 2=.wv
      input logic [63:0] scalar_arg,
      input logic [4:0] imm_arg,
      input logic [63:0] vl,
      input logic [15:0] vstart,
      input bit vta,
      input bit vma,
      input bit masked,
      input int unsigned seed,
      input logic [4:0] vs2_arg = 5'd2,
      input logic [4:0] vd_arg  = 5'd4);
    localparam int unsigned SRC_BASE   = 32'h0003_0000;
    localparam int unsigned SHIFT_BASE = 32'h0003_0800;
    localparam int unsigned OLD_BASE   = 32'h0003_0C00;
    localparam int unsigned MASK_BASE  = 32'h0003_1000;
    localparam int unsigned OUT_BASE   = 32'h0003_1400;
    logic [16383:0] src_flat;
    logic [8191:0]  shift_flat, old_flat, exp_flat, out_flat;
    logic [1023:0]  exp_wr, mask_bits;
    logic [63:0] val, oldv, sval, sh_val, srcv, oldv_e, shv, gotw, vt;
    logic [31:0] opword;
    logic [64:0] ref65;
    logic [1:0]  f6_sel;
    logic [2:0]  f3_sel, sew_code;
    int unsigned ew_bytes, sw_bits, epg_shift, epg, vlmax, nb_src;
    int unsigned w, bb, e, b, bad, shown, fc0, checked;
    logic prestart, active, moff, computed, preserve, agnostic, write_e, sat_any;
    begin
      ew_bytes = sew / 8;
      sw_bits = 2 * sew;
      epg_shift = (sew == 32) ? 1 : ((sew == 16) ? 2 : 3);
      epg = 1 << epg_shift;
      vlmax = L4 * ELEMS * epg;
      nb_src = 2 * ew_bytes;
      sew_code = (sew == 32) ? 3'b010 : ((sew == 16) ? 3'b001 : 3'b000);
      src_flat = '0; shift_flat = '0; old_flat = '0;
      exp_flat = '0; exp_wr = '0; mask_bits = '0; out_flat = '0;

      // Build the architectural flat source group, old destination, shift vector and mask.
      for (e = 0; e < vlmax; e++) begin
        val = t54_src_val(sw_bits, e, seed);
        for (bb = 0; bb < nb_src; bb++)
          src_flat[(e * nb_src + bb) * 8 +: 8] = val[bb*8 +: 8];
        oldv = t54_old_val(sew, e, seed);
        for (bb = 0; bb < ew_bytes; bb++)
          old_flat[(e * ew_bytes + bb) * 8 +: 8] = oldv[bb*8 +: 8];
        sh_val = ((64'(e) * 3 + 64'(seed) * 5) & 64'(sw_bits - 1));
        for (bb = 0; bb < ew_bytes; bb++)
          shift_flat[(e * ew_bytes + bb) * 8 +: 8] = sh_val[bb*8 +: 8];
        if ((e * 5 + seed * 7) % 4 != 0) mask_bits[e] = 1'b1;
      end

      for (w = 0; w < 256; w++) poke64(SRC_BASE + w * 8, src_flat[w*64 +: 64]);
      for (w = 0; w < 128; w++) poke64(OLD_BASE + w * 8, old_flat[w*64 +: 64]);
      if (form == 2)
        for (w = 0; w < 128; w++) poke64(SHIFT_BASE + w * 8, shift_flat[w*64 +: 64]);
      if (masked)
        for (w = 0; w < 16; w++) poke64(MASK_BASE + w * 8, mask_bits[w*64 +: 64]);

      vxrm = rm;
      @(negedge clk); vxsat_clear = 1'b1; @(negedge clk); vxsat_clear = 1'b0;
      @(negedge clk);
      fc0 = fault_cnt;

      vt = {55'd0, vma, vta, sew_code, 3'b000};
      // Width-matched loads (same vl as the narrowing operation) exercise the producer ->
      // narrow chain through the per-lane readiness frontier, including the high source
      // register pr_src2_hi.  Mask v0 is loaded as raw bytes because it is a bit vector.
      issue((sew == 32) ? enc_vld32(vs2_arg, 5'd0) :
            (sew == 16) ? enc_vld16(vs2_arg, 5'd0) : enc_vld8(vs2_arg, 5'd0),
            8'd20, 64'(SRC_BASE), 64'(vlmax), vt);
      issue((sew == 32) ? enc_vld32(5'(vs2_arg + 5'd1), 5'd0) :
            (sew == 16) ? enc_vld16(5'(vs2_arg + 5'd1), 5'd0) : enc_vld8(5'(vs2_arg + 5'd1), 5'd0),
            8'd21, 64'(SRC_BASE + 1024), 64'(vlmax), vt);
      if (vd_arg != vs2_arg)
        issue((sew == 32) ? enc_vld32(vd_arg, 5'd0) :
              (sew == 16) ? enc_vld16(vd_arg, 5'd0) : enc_vld8(vd_arg, 5'd0),
              8'd22, 64'(OLD_BASE), 64'(vlmax), vt);
      if (form == 2)
        issue((sew == 32) ? enc_vld32(5'd5, 5'd0) :
              (sew == 16) ? enc_vld16(5'd5, 5'd0) : enc_vld8(5'd5, 5'd0),
              8'd23, 64'(SHIFT_BASE), 64'(vlmax), vt);
      if (masked)
        issue(enc_vld8(5'd0, 5'd0), 8'd24, 64'(MASK_BASE), 64'd1024, 64'h0);

      case (op)
        2'd0: f6_sel = 2'b00;
        2'd1: f6_sel = 2'b01;
        2'd2: f6_sel = 2'b10;
        default: f6_sel = 2'b11;
      endcase
      if (form == 0) begin
        f3_sel = sxrv_pkg::F3_OPIVI;
        opword = {2'b10, 2'b11, 1'b1, 5'd2, imm_arg, f3_sel, vd_arg, sxrv_pkg::OPC_OP_V};
      end else if (form == 1) begin
        f3_sel = sxrv_pkg::F3_OPIVX;
        opword = {2'b10, 2'b11, 1'b1, 5'd2, 5'd10, f3_sel, vd_arg, sxrv_pkg::OPC_OP_V};
      end else begin
        f3_sel = sxrv_pkg::F3_OPIVV;
        opword = {2'b10, 2'b11, 1'b1, 5'd2, 5'd5, f3_sel, vd_arg, sxrv_pkg::OPC_OP_V};
      end
      // f6 layout is {f6_hi[4:0]}; construct explicitly with the real funct6 constants.
      case (op)
        2'd0: opword = {sxrv_pkg::F6_VNSRL,   ~masked, vs2_arg, (form==0)?imm_arg:((form==1)?5'd10:5'd5), (form==0)?sxrv_pkg::F3_OPIVI:((form==1)?sxrv_pkg::F3_OPIVX:sxrv_pkg::F3_OPIVV), vd_arg, sxrv_pkg::OPC_OP_V};
        2'd1: opword = {sxrv_pkg::F6_VNSRA,   ~masked, vs2_arg, (form==0)?imm_arg:((form==1)?5'd10:5'd5), (form==0)?sxrv_pkg::F3_OPIVI:((form==1)?sxrv_pkg::F3_OPIVX:sxrv_pkg::F3_OPIVV), vd_arg, sxrv_pkg::OPC_OP_V};
        2'd2: opword = {sxrv_pkg::F6_VNCLIPU, ~masked, vs2_arg, (form==0)?imm_arg:((form==1)?5'd10:5'd5), (form==0)?sxrv_pkg::F3_OPIVI:((form==1)?sxrv_pkg::F3_OPIVX:sxrv_pkg::F3_OPIVV), vd_arg, sxrv_pkg::OPC_OP_V};
        default: opword = {sxrv_pkg::F6_VNCLIP, ~masked, vs2_arg, (form==0)?imm_arg:((form==1)?5'd10:5'd5), (form==0)?sxrv_pkg::F3_OPIVI:((form==1)?sxrv_pkg::F3_OPIVX:sxrv_pkg::F3_OPIVV), vd_arg, sxrv_pkg::OPC_OP_V};
      endcase
      issue(opword, 8'd25, (form == 1) ? scalar_arg : 64'd0, vl, vt, vstart);
      issue((sew == 32) ? enc_vst32(vd_arg, 5'd0) :
            (sew == 16) ? enc_vst16(vd_arg, 5'd0) : enc_vst8(vd_arg, 5'd0),
            8'd26, 64'(OUT_BASE), 64'(vlmax), vt);
      wait_idle(60000);
      repeat (2) @(negedge clk);

      for (w = 0; w < 128; w++) begin
        peek64(OUT_BASE + w * 8, gotw);
        out_flat[w*64 +: 64] = gotw;
      end

      // Reference: per-element policy and narrowing result.
      sat_any = 1'b0;
      for (e = 0; e < vlmax; e++) begin
        prestart = (e < int'(vstart));
        active = (e >= int'(vstart)) && (e < int'(vl));
        moff = active && masked && !mask_bits[e];
        computed = active && !moff;
        preserve = prestart || (moff && !vma) || ((e >= int'(vl)) && !vta);
        agnostic = moff && vma;
        write_e = computed || preserve || agnostic;
        if (write_e) begin
          srcv = 64'd0;
          oldv_e = 64'd0;
          shv = 64'd0;
          for (bb = 0; bb < nb_src; bb++)
            srcv[bb*8 +: 8] = src_flat[(e * nb_src + bb) * 8 +: 8];
          for (bb = 0; bb < ew_bytes; bb++) begin
            oldv_e[bb*8 +: 8] = old_flat[(e * ew_bytes + bb) * 8 +: 8];
            shv[bb*8 +: 8] = shift_flat[(e * ew_bytes + bb) * 8 +: 8];
          end
          if (computed) begin
            if (form == 0)      sval = 64'(imm_arg);
            else if (form == 1) sval = scalar_arg;
            else                sval = shv;
            ref65 = t54_narrow_ref(srcv, sval, sew, op, rm);
            if (ref65[64]) sat_any = 1'b1;
          end else if (preserve) begin
            ref65 = {1'b0, oldv_e};
          end else begin
            ref65 = {1'b0, (sew == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << sew) - 64'd1)};
          end
          for (bb = 0; bb < ew_bytes; bb++) begin
            exp_flat[(e * ew_bytes + bb) * 8 +: 8] = ref65[bb*8 +: 8];
            exp_wr[e * ew_bytes + bb] = 1'b1;
          end
        end
      end

      if (sat_any) t54_sat_count = t54_sat_count + 1;
      else if (op >= 2'd2) t54_nosat_count = t54_nosat_count + 1;
      bad = 0; shown = 0; checked = 0;
      for (b = 0; b < 1024; b++) begin
        if (exp_wr[b]) begin
          checked++;
          if (out_flat[b*8 +: 8] !== exp_flat[b*8 +: 8]) begin
            bad++;
            if (shown < 4) begin
              $display("  T54 SEW%0d op%0d form%0d rm%0d byte %0d got %02h want %02h",
                       sew, op, form, rm, b, out_flat[b*8 +: 8], exp_flat[b*8 +: 8]);
              shown++;
            end
          end
        end
      end
      if (fault_cnt != fc0) bad++;
      if (vxsat !== sat_any) bad++;
      check($sformatf("T54 SEW%0d op%0d form%0d rm%0d vl%0d vs%0d vta%0d vma%0d m%0d result/vxsat",
                      sew, op, form, rm, vl, vstart, vta, vma, masked), bad == 0);
    end
  endtask

  // ---------------------------------------------------------------------------------
  // T56 widening integer reference and case driver
  // ---------------------------------------------------------------------------------
  function automatic logic signed [127:0] t56_ext(input logic [63:0] raw,
                                                  input int unsigned w,
                                                  input logic sgn);
    logic [127:0] mask, v;
    begin
      mask = (128'd1 << w) - 128'd1;
      v = {64'd0, raw} & mask;
      if (sgn && v[w-1]) v = v | ~mask;
      return $signed(v);
    end
  endfunction

  task automatic t56_run_case(
      input int unsigned sew,
      input logic [5:0] f6,
      input logic [2:0] f3,
      input logic [63:0] scalar_arg,
      input logic [63:0] vl,
      input logic [15:0] vstart,
      input bit vta,
      input bit vma,
      input bit masked,
      input int unsigned seed,
      input logic [4:0] vd_arg = 5'd4,
      input logic [4:0] vs2_arg = 5'd2,
      input logic [4:0] vs1_arg = 5'd6,
      input bit skip_old_init = 1'b0);
    localparam int unsigned T56_SRC2 = 32'h0003_0000;
    localparam int unsigned T56_SRC1 = 32'h0003_0800;
    localparam int unsigned T56_OLD  = 32'h0003_1000;
    localparam int unsigned T56_OUT  = 32'h0003_1800;
    localparam int unsigned T56_MASK = 32'h0003_2200;
    logic [8191:0]  src2_nar_flat, src1_nar_flat;
    logic [16383:0] src2_wide_flat, old_flat, exp_flat, out_flat;
    logic [1023:0]  mask_bits;
    logic [2047:0]  exp_wr;
    logic [63:0] vt_src, vt_dst, gotw, src2n, src1n, widev, oldv, scalar_e;
    logic [31:0] opword;
    logic [4:0] sof;
    logic [2:0] sew_code_src, sew_code_dst;
    logic wide_vs2, scalar1, is_mul, is_macc, is_sub, sign2, sign1;
    int unsigned dpw, ew_bytes, dpw_bytes, vlmax_src, vlmax_dst;
    int unsigned epg_shift_src, epg_shift_dst;
    int unsigned w, e, b, bad, shown, checked, fc0;
    logic prestart, active, moff, computed, preserve, agnostic, write_e;
    logic [63:0] val, old_val, mask64;
    logic signed [127:0] xv, yv, pv, rv, accv, elem_v, wmask;
    begin
      dpw       = 2 * sew;
      ew_bytes  = sew / 8;
      dpw_bytes = dpw / 8;
      epg_shift_src = (sew == 32) ? 1 : ((sew == 16) ? 2 : 3);
      epg_shift_dst = epg_shift_src - 1;
      vlmax_src = L4 * ELEMS * (1 << epg_shift_src);
      vlmax_dst = L4 * ELEMS * (1 << epg_shift_dst);
      sew_code_src = (sew == 32) ? 3'b010 : ((sew == 16) ? 3'b001 : 3'b000);
      sew_code_dst = (sew == 32) ? 3'b011 : ((sew == 16) ? 3'b010 : 3'b001);
      wmask     = (128'd1 << dpw) - 128'd1;
      vt_src    = {55'd0, vma, vta, sew_code_src, 3'b000};
      vt_dst    = {55'd0, vma, vta, sew_code_dst, 3'b000};
      src2_nar_flat = '0; src1_nar_flat = '0;
      src2_wide_flat = '0; old_flat = '0; exp_flat = '0; exp_wr = '0;
      mask_bits = '0; out_flat = '0;

      wide_vs2 = (f6 >= 6'h34) && (f6 <= 6'h37);
      is_macc  = (f6[5:2] == 4'hF);
      is_mul   = (f6 == 6'h38) || (f6 == 6'h3A) || (f6 == 6'h3B) || is_macc;
      is_sub   = (f6 == 6'h32) || (f6 == 6'h33) || (f6 == 6'h36) || (f6 == 6'h37);
      scalar1  = (f3 == sxrv_pkg::F3_OPMVX);
      sign2 = 1'b0; sign1 = 1'b0;
      case (f6)
        6'h30, 6'h32, 6'h34, 6'h36: begin sign2 = 1'b0; sign1 = 1'b0; end
        6'h31, 6'h33, 6'h35, 6'h37: begin sign2 = 1'b1; sign1 = 1'b1; end
        6'h38: begin sign2 = 1'b0; sign1 = 1'b0; end
        6'h3A: begin sign2 = 1'b1; sign1 = 1'b0; end
        6'h3B: begin sign2 = 1'b1; sign1 = 1'b1; end
        6'h3C: begin sign2 = 1'b0; sign1 = 1'b0; end
        6'h3D: begin sign2 = 1'b1; sign1 = 1'b1; end
        6'h3E: begin sign2 = 1'b1; sign1 = 1'b0; end
        6'h3F: begin sign2 = 1'b0; sign1 = 1'b1; end
        default: begin sign2 = 1'b0; sign1 = 1'b0; end
      endcase

      // Build the architectural flat source / old-destination / mask data.
      for (e = 0; e < vlmax_src; e++) begin
        val = t54_src_val(sew, e, seed);
        for (b = 0; b < ew_bytes; b++)
          src2_nar_flat[(e * ew_bytes + b) * 8 +: 8] = val[b*8 +: 8];
        val = t54_src_val(sew, e, seed + 3);
        for (b = 0; b < ew_bytes; b++)
          src1_nar_flat[(e * ew_bytes + b) * 8 +: 8] = val[b*8 +: 8];
        val = t54_src_val(dpw, e, seed + 5);
        for (b = 0; b < dpw_bytes; b++)
          src2_wide_flat[(e * dpw_bytes + b) * 8 +: 8] = val[b*8 +: 8];
        old_val = t54_old_val(dpw, e, seed + 9);
        for (b = 0; b < dpw_bytes; b++)
          old_flat[(e * dpw_bytes + b) * 8 +: 8] = old_val[b*8 +: 8];
        if ((e * 5 + seed * 7) % 4 != 0) mask_bits[e] = 1'b1;
      end

      // Poke memory with the source, old destination, and mask data.  The wide-source
      // forms (.wv/.wx) read an EMUL=2 group of 2*SEW elements, so the source buffer for
      // them is the full 2048-byte wide flat (two registers); narrow forms use the
      // 1024-byte narrow flat.
      if (wide_vs2)
        for (w = 0; w < 256; w++) poke64(T56_SRC2 + w * 8, src2_wide_flat[w*64 +: 64]);
      else
        for (w = 0; w < 128; w++) poke64(T56_SRC2 + w * 8, src2_nar_flat[w*64 +: 64]);
      for (w = 0; w < 128; w++) poke64(T56_SRC1 + w * 8, src1_nar_flat[w*64 +: 64]);
      for (w = 0; w < 256; w++) poke64(T56_OLD + w * 8, old_flat[w*64 +: 64]);
      if (masked)
        for (w = 0; w < 16; w++) poke64(T56_MASK + w * 8, mask_bits[w*64 +: 64]);

      vxrm = 2'b00;
      @(negedge clk); vxsat_clear = 1'b1; @(negedge clk); vxsat_clear = 1'b0;
      @(negedge clk);
      fc0 = fault_cnt;

      // Initialise source and old-destination architectural registers.
      if (!skip_old_init) begin
        if (dpw == 64)
          issue(enc_vld(vd_arg, 5'd0), 8'd20, 64'(T56_OLD), 64'(vlmax_dst), vt_dst);
        else if (dpw == 32)
          issue(enc_vld32(vd_arg, 5'd0), 8'd20, 64'(T56_OLD), 64'(vlmax_dst), vt_dst);
        else
          issue(enc_vld16(vd_arg, 5'd0), 8'd20, 64'(T56_OLD), 64'(vlmax_dst), vt_dst);
        if (dpw == 64)
          issue(enc_vld(5'(vd_arg + 5'd1), 5'd0), 8'd21, 64'(T56_OLD + 1024), 64'(vlmax_dst), vt_dst);
        else if (dpw == 32)
          issue(enc_vld32(5'(vd_arg + 5'd1), 5'd0), 8'd21, 64'(T56_OLD + 1024), 64'(vlmax_dst), vt_dst);
        else
          issue(enc_vld16(5'(vd_arg + 5'd1), 5'd0), 8'd21, 64'(T56_OLD + 1024), 64'(vlmax_dst), vt_dst);
      end
      if (wide_vs2) begin
        if (dpw == 64) begin
          issue(enc_vld(vs2_arg, 5'd0), 8'd22, 64'(T56_SRC2), 64'(vlmax_dst), vt_dst);
          issue(enc_vld(5'(vs2_arg + 5'd1), 5'd0), 8'd23, 64'(T56_SRC2 + 1024), 64'(vlmax_dst), vt_dst);
        end else if (dpw == 32) begin
          issue(enc_vld32(vs2_arg, 5'd0), 8'd22, 64'(T56_SRC2), 64'(vlmax_dst), vt_dst);
          issue(enc_vld32(5'(vs2_arg + 5'd1), 5'd0), 8'd23, 64'(T56_SRC2 + 1024), 64'(vlmax_dst), vt_dst);
        end else begin
          issue(enc_vld16(vs2_arg, 5'd0), 8'd22, 64'(T56_SRC2), 64'(vlmax_dst), vt_dst);
          issue(enc_vld16(5'(vs2_arg + 5'd1), 5'd0), 8'd23, 64'(T56_SRC2 + 1024), 64'(vlmax_dst), vt_dst);
        end
      end else begin
        if (sew == 32)
          issue(enc_vld32(vs2_arg, 5'd0), 8'd22, 64'(T56_SRC2), 64'(vlmax_src), vt_src);
        else if (sew == 16)
          issue(enc_vld16(vs2_arg, 5'd0), 8'd22, 64'(T56_SRC2), 64'(vlmax_src), vt_src);
        else
          issue(enc_vld8(vs2_arg, 5'd0), 8'd22, 64'(T56_SRC2), 64'(vlmax_src), vt_src);
      end
      if (f3 == sxrv_pkg::F3_OPMVV) begin
        if (sew == 32)
          issue(enc_vld32(vs1_arg, 5'd0), 8'd24, 64'(T56_SRC1), 64'(vlmax_src), vt_src);
        else if (sew == 16)
          issue(enc_vld16(vs1_arg, 5'd0), 8'd24, 64'(T56_SRC1), 64'(vlmax_src), vt_src);
        else
          issue(enc_vld8(vs1_arg, 5'd0), 8'd24, 64'(T56_SRC1), 64'(vlmax_src), vt_src);
      end
      if (masked)
        issue(enc_vld8(5'd0, 5'd0), 8'd25, 64'(T56_MASK), 64'd1024, 64'h0);

      sof = (f3 == sxrv_pkg::F3_OPMVV) ? vs1_arg : 5'd10;
      opword = {f6, ~masked, vs2_arg, sof, f3, vd_arg, sxrv_pkg::OPC_OP_V};
      issue(opword, 8'd26, scalar1 ? scalar_arg : 64'd0, vl, vt_src, vstart);

      // Store the two destination registers at the widened element width.
      if (dpw == 64) begin
        issue(enc_vst(vd_arg, 5'd0), 8'd27, 64'(T56_OUT), 64'(vlmax_dst), vt_dst);
        issue(enc_vst(5'(vd_arg + 5'd1), 5'd0), 8'd28, 64'(T56_OUT + 1024), 64'(vlmax_dst), vt_dst);
      end else if (dpw == 32) begin
        issue(enc_vst32(vd_arg, 5'd0), 8'd27, 64'(T56_OUT), 64'(vlmax_dst), vt_dst);
        issue(enc_vst32(5'(vd_arg + 5'd1), 5'd0), 8'd28, 64'(T56_OUT + 1024), 64'(vlmax_dst), vt_dst);
      end else begin
        issue(enc_vst16(vd_arg, 5'd0), 8'd27, 64'(T56_OUT), 64'(vlmax_dst), vt_dst);
        issue(enc_vst16(5'(vd_arg + 5'd1), 5'd0), 8'd28, 64'(T56_OUT + 1024), 64'(vlmax_dst), vt_dst);
      end
      wait_idle(120000);
      repeat (2) @(negedge clk);

      for (w = 0; w < 256; w++) begin
        peek64(T56_OUT + w * 8, gotw);
        out_flat[w*64 +: 64] = gotw;
      end

      // Reference: element policy and widening arithmetic.
      scalar_e = scalar_arg & ((64'd1 << sew) - 64'd1);
      for (e = 0; e < vlmax_src; e++) begin
        prestart = (e < int'(vstart));
        active = (e >= int'(vstart)) && (e < int'(vl));
        moff = active && masked && !mask_bits[e];
        computed = active && !moff;
        preserve = prestart || (moff && !vma) || ((e >= int'(vl)) && !vta);
        agnostic = moff && vma;
        write_e = computed || preserve || agnostic;
        if (write_e) begin
          src2n = 64'd0; src1n = 64'd0; widev = 64'd0; oldv = 64'd0;
          for (b = 0; b < ew_bytes; b++) begin
            src2n[b*8 +: 8] = src2_nar_flat[(e * ew_bytes + b) * 8 +: 8];
            src1n[b*8 +: 8] = src1_nar_flat[(e * ew_bytes + b) * 8 +: 8];
          end
          for (b = 0; b < dpw_bytes; b++) begin
            widev[b*8 +: 8] = src2_wide_flat[(e * dpw_bytes + b) * 8 +: 8];
            oldv[b*8 +: 8] = old_flat[(e * dpw_bytes + b) * 8 +: 8];
          end
          elem_v = '0;
          if (computed) begin
            if (is_mul) begin
              xv = t56_ext(src2n, sew, sign2);
              yv = scalar1 ? t56_ext(scalar_e, sew, sign1) : t56_ext(src1n, sew, sign1);
              pv = xv * yv;
              if (is_macc) begin
                accv = $signed({64'd0, oldv} & wmask);
                elem_v = accv + pv;
              end else begin
                elem_v = pv;
              end
            end else begin
              if (wide_vs2) xv = $signed({64'd0, widev} & wmask);
              else          xv = t56_ext(src2n, sew, sign2);
              yv = scalar1 ? t56_ext(scalar_e, sew, sign1) : t56_ext(src1n, sew, sign1);
              elem_v = is_sub ? (xv - yv) : (xv + yv);
            end
          end else if (preserve) begin
            elem_v = $signed({64'd0, oldv} & wmask);
          end else begin
            elem_v = $signed(wmask);
          end
          for (b = 0; b < dpw_bytes; b++) begin
            exp_flat[(e * dpw_bytes + b) * 8 +: 8] = elem_v[b*8 +: 8];
            exp_wr[e * dpw_bytes + b] = 1'b1;
          end
        end
      end

      bad = 0; shown = 0; checked = 0;
      for (b = 0; b < 2048; b++) begin
        if (exp_wr[b]) begin
          checked++;
          if (out_flat[b*8 +: 8] !== exp_flat[b*8 +: 8]) begin
            bad++;
            if (shown < 4) begin
              $display("  T56 SEW%0d f6=%02h f3=%0d byte %0d got %02h want %02h",
                       sew, f6, f3, b, out_flat[b*8 +: 8], exp_flat[b*8 +: 8]);
              shown++;
            end
          end
        end
      end
      if (fault_cnt != fc0) bad++;
      check($sformatf("T56 SEW%0d f6=%02h f3=%0d vl%0d vs%0d vta%0d vma%0d m%0d",
                      sew, f6, f3, vl, vstart, vta, vma, masked), bad == 0);
    end
  endtask

  int unsigned i;
  int unsigned t54_sat_count;
  int unsigned t54_nosat_count;
  int unsigned fault_base;
  int unsigned cyc_base;
  int unsigned elem_cyc;
  logic [31:0] elem_base, comp_base;
  logic [63:0] pat_a, pat_b;

  initial begin
    i_valid  = 1'b0;
    bp_rand_en = 1'b0;
    i8_valid = 1'b0;
    r_ready  = 1'b1;
    i_instr  = '0;
    i_id     = '0;
    i_rs1    = '0;
    i_rs2    = '0;
    i_vl     = '0;
    i_vtype  = '0;
    i_vstart = '0;
    i8_instr = '0;
    i8_id    = '0;
    i8_rs1   = '0;
    i8_vl    = '0;
    ram_we   = 1'b0;
    ram8_we  = 1'b0;
    ram_addr = '0;
    ram8_addr= '0;
    ram_wdata= '0;
    ram8_wdata='0;

    $display("sxrv_core end-to-end testbench");
`ifdef SXRV_USE_CVFPU
    $display("FP macro-cell: cvfpu");
`else
    $display("FP macro-cell: behavioural");
`endif

    repeat (4) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    // ---------------------------------------------------------------- T1 reset state
    check("T1 core idle after reset", empty && !busy && (viq_count == 0));
    check("T1 free list holds PHYS-ARCH registers", free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS));

    // ------------------------------------------------------- T2 integer add via memory
    for (i = 0; i < VL4; i++) begin
      poke64(32'h1000 + i*8, 64'h1000_0000_0000_0000 + 64'(i));
      poke64(32'h2000 + i*8, 64'h0000_0000_0000_0002 * 64'(i));
    end
    cyc_base = cyc;
    run_add(32'h1000, 32'h2000, 32'h3000, 64'(VL4), VL4);
    $display("  T2 whole program: %0d cycles for 3 vector ops and 128 elements", cyc - cyc_base);
    $display("  T2 debug: accept=%0d dispatch=%0d dual=%0d ar=%0d r=%0d aw=%0d w=%0d b=%0d elems=%0d",
             perf_accept, perf_dispatch, perf_dual, n_ar, n_r, n_aw, n_w, n_b, perf_elem);
    check("T2 four operations dispatched", perf_dispatch == 32'd4);

    begin
      bit ok;
      ok = 1'b1;
      for (i = 0; i < VL4; i++) begin
        peek64(32'h3000 + i*8, got);
        want = (64'h1000_0000_0000_0000 + 64'(i)) + 64'd2 * 64'(i);
        if (got !== want) begin
          ok = 1'b0;
          $display("  T2 elem %0d: got %h expected %h", i, got, want);
        end
      end
      check("T2 C = A + B over 128 elements", ok);
    end

    // ---------------------------------------------------------------- T3 FP64 DAXPY
    // X[i] = 1.5, Y[i] = -2.25 + 0.5*i, Z[i] = 1.0  ->  Z = X*Y + Z
    for (i = 0; i < VL4; i++) begin
      poke64(32'h4000 + i*8, 64'h3FF8000000000000);   // 1.5
      // -2.25 + 0.5*i, built from the exact value in binary64
      poke64(32'h5000 + i*8, f64(-2.25 + 0.5 * i));
      poke64(32'h6000 + i*8, 64'h3FF0000000000000);   // 1.0
    end
    issue(enc_vld(5'd4, 5'd0), 8'd10, 64'h4000, 64'(VL4));
    issue(enc_vld(5'd5, 5'd0), 8'd11, 64'h5000, 64'(VL4));
    issue(enc_vld(5'd6, 5'd0), 8'd12, 64'h6000, 64'(VL4));
    issue(enc_opv(sxrv_pkg::F6_VFMACC, 3'b111, 5'd6, 5'd4, 5'd5), 8'd13, 64'd0, 64'(VL4));
    issue(enc_vst(5'd6, 5'd0), 8'd14, 64'h6000, 64'(VL4));
    wait_idle(20000);
    begin
      bit ok;
      ok = 1'b1;
      for (i = 0; i < VL4; i++) begin
        peek64(32'h6000 + i*8, got);
        want = f64(1.5 * (-2.25 + 0.5 * i) + 1.0);
        if (got !== want) begin
          ok = 1'b0;
          $display("  T3 elem %0d: got %h expected %h", i, got, want);
        end
      end
      check("T3 Z = X*Y + Z over 128 elements", ok);
    end

    // ------------------------------------------------------------ T4 short VFU op
    // Re-load C (already the sum), add A again with vl = 40, and check two things: the
    // elements below vl are right, and the datapath executed exactly 40 of them.
    //
    // The tail is deliberately not checked, because Phase 1 is tail-agnostic (vta = 1):
    // a lane executes its whole 32-element slice, lanes past vl are not started at all,
    // and the destination is a freshly renamed register, so elements >= vl hold whatever
    // the physical register held. That is legal RVV only while vsetvl encodes vta = 1,
    // which is what the Phase 1 compiler contract says; merging the tail needs the
    // operand collector that Phase 2 introduces (reports/13). Checking the tail here
    // would be asserting a contract the design does not claim.
    for (i = 0; i < VL4; i++)
      poke64(32'h3000 + i*8, 64'hAAAA_0000_0000_0000 + 64'(i));
    issue(enc_vld(5'd7, 5'd0), 8'd20, 64'h3000, 64'(VL4));
    issue(enc_vld(5'd1, 5'd0), 8'd21, 64'h1000, 64'(VL4));
    wait_idle(20000);
    elem_base = perf_elem;
    comp_base = perf_compute;
    elem_cyc  = cyc;
    issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd7, 5'd7, 5'd1), 8'd22,
          64'd0, 64'd40);
    wait_idle(20000);
    elem_cyc = cyc - elem_cyc;      // the operation alone, dispatch to last element
    issue(enc_vst(5'd7, 5'd0), 8'd23, 64'h3000, 64'(VL4));
    wait_idle(20000);
    begin
      bit ok_head, ok_tail;
      ok_head = 1'b1;
      ok_tail = 1'b1;
      for (i = 0; i < 40; i++) begin
        peek64(32'h3000 + i*8, got);
        want = (64'hAAAA_0000_0000_0000 + 64'(i)) + (64'h1000_0000_0000_0000 + 64'(i));
        if (got !== want) ok_head = 1'b0;
      end
      for (i = 40; i < VL4; i++) begin
        peek64(32'h3000 + i*8, got);
        if (got !== (64'hAAAA_0000_0000_0000 + 64'(i))) ok_tail = 1'b0;
      end
      check("T4 vl=40 updated the first 40 elements", ok_head);
      check("T4 vta=0 kept the tail of the destination", ok_tail);
      check("T4 vl=40 computed exactly 40 elements, not 128",
            (perf_compute - comp_base) == 32'd40);
    end
    // Same operation, 128 elements: two points are enough to separate the fixed startup
    // cost from the marginal element cost, which is the number that matters when the
    // operand collector arrives in Phase 2.
    begin
      int unsigned c128;
      c128 = cyc;
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd7, 5'd7, 5'd1), 8'd24, 64'd0, 64'(VL4));
      wait_idle(40000);
      c128 = cyc - c128;
      $display("  T4 128-element VADD alone: %0d cycles, %0d.%02d per element of the vector",
               c128, c128 / 128, (c128 * 100 / 128) % 100);
      check("T4 128-element op costs less per element than the 40-element one",
            (c128 * 40) < (elem_cyc * 128));
      // vl = 40 gives lane 0 thirty-two elements and lane 1 eight, so the operation still
      // costs the same as a full 128-element one: the critical lane runs 32 elements at
      // about five cycles each (one register read per operand) either way. That equality
      // is the Phase 1 shape of the wide-vector story in reports/02, not a measurement
      // artefact.
      $display("  T4 vl=40 VADD alone: %0d cycles, %0d.%02d per element of the vector",
               elem_cyc, elem_cyc / 40, (elem_cyc * 100 / 40) % 100);
    end

    // -------------------------------------- T4b FP64 FMA issue rate at core level
    // Same shape as L14 in the lane testbench, measured through the sequencer: a 128-element
    // FP64 multiply-add with every operand already in the register file must run at one
    // element per cycle per lane, i.e. about 32 cycles for four lanes of 32 elements, plus
    // the dispatch and drain. It was 2.0+ cycles per element while the lane allowed one FP
    // result in flight; the number to watch is this one, because it is the peak FP64 rate
    // the whole PPA story in reports 02-04 is built on.
    begin
      int unsigned cfma;
      cfma = cyc;
      issue(enc_opv(sxrv_pkg::F6_VFMACC, 3'b111, 5'd6, 5'd4, 5'd5), 8'd25, 64'd0, 64'(VL4));
      wait_idle(40000);
      cfma = cyc - cfma;
      // 32 element-times at one per cycle plus dispatch and drain. The old single-result
      // lane could not do better than 2 cycles per element, i.e. 32 per lane and 256 for the
      // four lanes; the limit below is 56, so the check separates the two by a wide margin
      // and does not depend on the drain and dispatch overhead staying the same.
      $display("  T4b 128-element FP64 FMA alone: %0d cycles, %0d.%02d per element, %0d.%02d per cycle", cfma, cfma / 128, (cfma * 100 / 128) % 100, 128 / cfma, (128 * 100 / cfma) % 100);
      // One element per lane per cycle on either macro: see L14 in the lane testbench.
      check("T4b a 128-element FP64 FMA issues one element per lane per cycle",
            cfma <= 56);
      check("T4b better than two elements per cycle across the four lanes",
            (cfma * 2) < 128);
    end

    // ------------------------------------------ T4c FP flags reach the core boundary
    // The lane accumulates a sticky flag value per operation, the VFU ORs the lanes, the VIQ
    // carries it with the completion and the sequencer ORs it into one accumulator at retire.
    // This checks the whole chain at the interface the overlay will wire to `fflags`.
    begin
      logic [4:0] seen;
      // 0.1 + 0.2 through a store: inexact, so NX must survive all the way out.
      // Each vector in its own 512-byte-aligned buffer: the HBLSU issues one 64-byte-aligned
      // burst per lane, so a base like 0x8008 is not a legal operand address.
      poke64(32'h8000, 64'h3FB999999999999A);   // 0.1
      poke64(32'h9000, 64'h3FC999999999999A);   // 0.2
      fflags_clear = 1'b1;
      @(posedge clk);
      fflags_clear = 1'b0;
      @(posedge clk);
      check("T4c the accumulator is clear after a clear pulse", fflags == 5'b0);
      issue(enc_vld(5'd9, 5'd0), 8'd26, 64'h8000, 64'(2));
      issue(enc_vld(5'd10, 5'd0), 8'd27, 64'h9000, 64'(2));
      // enc_opv_fp, not enc_opv: the latter derives funct3 from funct6 and defaults to the
      // integer format for VFADD, which encodes an instruction the lane cannot decode. The
      // first version of this check did exactly that, faulted, and then "passed" the sticky
      // test on a zero accumulator.
      fault_base = fault_cnt;
      issue(enc_opv_fp(sxrv_pkg::F6_VFADD, 5'd11, 5'd9, 5'd10), 8'd28, 64'd0, 64'(2));
      wait_idle(20000);
      check("T4c the vector add did not fault", fault_cnt == fault_base);
      seen = fflags;
`ifdef SXRV_USE_CVFPU
      check("T4c an inexact vector add sets NX at the core boundary", seen[0] == 1'b1);
`else
      check("T4c the behavioural cell reports no flags", seen == 5'b0);
`endif
      // Sticky: the flag survives until software clears it.
      repeat (3) @(posedge clk);
      check("T4c the accumulator is sticky", fflags == seen);
      fflags_clear = 1'b1;
      @(posedge clk);
      fflags_clear = 1'b0;
      @(posedge clk);
      check("T4c clearing resets the accumulator", fflags == 5'b0);
    end

    // ------------------------------------------------ T4d rounding mode reach and faults
    // The mode travels core -> VFU -> lane -> macro. With the behavioural cell only RNE is
    // modelled, so any other mode must become a precise fault with the instruction as tval -
    // a silently mis-rounded result is the failure mode this check exists to prevent.
    begin
      int unsigned after_mode;
      fault_base = fault_cnt;
      frm = sxrv_pkg::FRM_RUP;
      issue(enc_opv_fp(sxrv_pkg::F6_VFADD, 5'd12, 5'd9, 5'd10), 8'd29, 64'd0, 64'(2));
      wait_idle(20000);
`ifdef SXRV_USE_CVFPU
      check("T4d a supported mode does not fault", fault_cnt == fault_base);
`else
      check("T4d an unsupported mode faults at the core boundary", fault_cnt > fault_base);
      check("T4d the fault carries the instruction word",
            last_fault_tval[31:0] === enc_opv_fp(sxrv_pkg::F6_VFADD, 5'd12, 5'd9, 5'd10));
      check("T4d the fault is attributed to its own id", last_fault_id == 8'd29);
`endif
      after_mode = fault_cnt;
      frm = sxrv_pkg::FRM_RNE;
      issue(enc_opv_fp(sxrv_pkg::F6_VFADD, 5'd12, 5'd9, 5'd10), 8'd30, 64'd0, 64'(2));
      wait_idle(20000);
      check("T4d round-to-nearest runs cleanly after the mode is restored",
            fault_cnt == after_mode);
    end

    // ------------------------------------------------- T5 the matrix unit's fault path
    // A unit that is implemented still has to reject what it does not implement, with the
    // instruction word in tval and the right transaction id: that is what makes the trap
    // handler's job possible and what this test has always been about.
    fault_base = fault_cnt;
    issue(enc_mmacc(5'd8, 6'd32), 8'd30, 64'd0, 64'(VL4));
    wait_idle(20000);
    check("T5 vmmacc raised a precise fault", fault_cnt > fault_base);
    check("T5 fault carries the instruction word", last_fault_tval[31:0] === enc_mmacc(5'd8, 6'd32));
    check("T5 fault not attributed to the wrong id", last_fault_id == 8'd30);

    // ------------------------------------------------- T5d missing-panel vmmacc is a precise trap
    // With the production frontend, a legal vmmacc with no READY panel pair must not silently
    // compute C += 0. Strict mode faults at retirement with the instruction word and cause 2,
    // while the queue still drains (a fault is a completion, not a hang). The real completing
    // path is covered by T17/T19/T25.
    fault_base = fault_cnt;
    issue(enc_mmacc_ok(5'd8), 8'd32, 64'd0, 64'(VL4));
    wait_idle(20000);
    check("T5d a vmmacc without a READY panel traps precisely", fault_cnt > fault_base);
    check("T5d ... with its own id and the instruction as tval",
          (last_fault_id == 8'd32) &&
          (last_fault_tval[31:0] === enc_mmacc_ok(5'd8)));
    check("T5d the matrix unit still reports a completion",
          (empty == 1'b1) && (dut.i_backend.fu_done[1] != 32'd0));

    // ------------------------------------------------- T5b the kill actually kills
    // The kill has two sources and they need different evidence. A fault cannot overlap a younger
    // operation on the unit that faults, because retirement is in order and a unit that refuses an
    // instruction refuses it at accept - so the fault case is checked for the kill being raised and
    // the recovery completing, not for a fill being suppressed in the window.
    //
    // The window belongs to the redirect: a branch misprediction resolves while a vector operation is
    // mid-sweep, and every element that unit lands after that goes into a physical register the
    // rollback has already recycled. That is the case T5c builds, and it is the case that decides
    // whether the kill is a real boundary or a comment.
    fault_base = fault_cnt;
    kills0     = kill_cycles;
    issue(enc_mmacc(5'd9, 6'd32), 8'd31, 64'd0, 64'(VL4));
    wait_idle(20000);
    check("T5b a fault raises the kill the units see", kill_cycles > kills0);
    check("T5b the fault still retires with its own id", last_fault_id == 8'd31);
    check("T5b the unit is idle after the fault recovery", !dut.i_backend.i_vfu.busy_o);

    // ------------------------------------------------- T5c a redirect mid-sweep
    // Start a full-register add, wait until the vector unit is busy, then redirect. A unit wired to
    // the flush honours it: it is idle a few cycles later, and the operation it was running never
    // retires as a result. A unit that only sees an external flush at the next dispatch keeps
    // sweeping for another thirty elements.
    issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd12, 5'd1, 5'd2), 8'd33, 64'd0, 64'(VL4));
    busy_at_kill = 1'b0;
    for (int unsigned n = 0; n < 200; n = n + 1) begin
      @(negedge clk);
      if (dut.i_backend.i_vfu.busy_o) begin busy_at_kill = 1'b1; break; end
    end
    kills0 = kill_cycles;
    tb_flush = 1'b1;
    @(negedge clk);
    tb_flush = 1'b0;
    check("T5c the operation was really in flight when the redirect landed", busy_at_kill);
    check("T5c the redirect raised the kill", kill_cycles > kills0);
    for (int unsigned n = 0; n < 8; n = n + 1) @(negedge clk);
    check("T5c the vector unit is idle eight cycles after the redirect", !dut.i_backend.i_vfu.busy_o);
    check("T5c no result came out of a redirected operation", !r_valid);
    wait_idle(200);
    check("T5c the sequencer is empty after the redirect", empty && (free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS)));

    // ------------------------------------------------------------- T6 fence.v barrier
    // Reload the operands instead of inheriting them from T2. This test used to depend on v1
    // and v2 still holding T2's vectors six tests later, which made it fail the moment another
    // test was inserted between them - a fault recovery in between had reclaimed the physical
    // registers behind those two architectural names, so T6 read zeros and blamed the fence.
    issue(enc_vld(5'd1, 5'd0), 8'd37, 64'h1000, 64'(VL4));
    issue(enc_vld(5'd2, 5'd0), 8'd38, 64'h2000, 64'(VL4));
    wait_idle(20000);
    issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd9, 5'd1, 5'd2), 8'd40, 64'd0, 64'(VL4));
    issue(enc_fence(), 8'd41, 64'd0, 64'(VL4));
    issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd10, 5'd9, 5'd1), 8'd42, 64'd0, 64'(VL4));
    issue(enc_vst(5'd10, 5'd0), 8'd43, 64'h7000, 64'(VL4));
    wait_idle(20000);
    begin
      bit ok;
      ok = 1'b1;
      for (i = 0; i < VL4; i++) begin
        peek64(32'h7000 + i*8, got);
        // (A+B) + A
        want = 2*(64'h1000_0000_0000_0000 + 64'(i)) + 64'd2 * 64'(i);
        if (got !== want) begin
          ok = 1'b0;
          if (i < 3) $display("  T6 elem %0d: got %h expected %h", i, got, want);
        end
      end
      check("T6 fence.v ordered the chain and the result is right", ok);
    end

    // --------------------------------------------------------- T7 dual dispatch used
    // Two operations must reach two different units in the same cycle.
    //
    // A note on how this is provoked, because the honest answer is not "just push two
    // instructions". Dispatch happens the cycle an entry becomes eligible, so with a
    // serial front end and an idle core the first instruction leaves before the second
    // one is even in the queue: two dispatches in one cycle need two entries that become
    // eligible *together*. The barrier is the deterministic way to arrange that, and it
    // is the shape the second port exists for - a backlog released at once. Long vadd
    // blocks everything behind the fence, the fence retires when that vadd retires, and
    // the load and the add behind it become eligible in the same cycle: HBLSU on port 0,
    // VFU on port 1.
    begin
      int unsigned dual_base;
      dual_base = perf_dual;
      push(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd20, 5'd1, 5'd1), 8'd50, 64'd0, 64'(VL4));
      push(enc_fence(), 8'd51, 64'd0, 64'(VL4));
      push(enc_vld(5'd12, 5'd0), 8'd52, 64'h1000, 64'(VL4));
      push(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd21, 5'd1, 5'd2), 8'd53, 64'd0, 64'(VL4));
      push(enc_vst(5'd21, 5'd0), 8'd54, 64'h8000, 64'(VL4));
      push_end();
      wait_idle(40000);
      check("T7 two ports dispatched in the same cycle", perf_dual > dual_base);
      begin
        bit ok;
        ok = 1'b1;
        for (i = 0; i < VL4; i++) begin
          peek64(32'h8000 + i*8, got);
          want = (64'h1000_0000_0000_0000 + 64'(i)) + 64'd2 * 64'(i);
          if (got !== want) begin
            ok = 1'b0;
            if (i < 3) $display("  T7 elem %0d: got %h expected %h", i, got, want);
          end
        end
        check("T7 the dual-dispatched operations still compute A+B", ok);
      end
    end

    // ------------------------------------------------------------ T9 indexed gather
    // The HOLSU lives behind the same AXI4 master as the HBLSU, so this is the only place
    // where the indexed path can be checked inside a core: an address list in memory, a
    // gather, a store, and a comparison against memory the testbench itself fills. The
    // addresses are a permutation of a 1 KiB region so a unit that ignored the index and
    // walked the list linearly produces a different answer - 37 is odd and coprime with 128,
    // so i*37 mod 128 visits every slot exactly once.
    begin
      int unsigned perm;
      // data region: 0x10000 + j*8 holds 0x1000_0000_0000_0000 + j
      for (i = 0; i < VL4; i++)
        poke64(32'h10000 + i*8, 64'h1000_0000_0000_0000 + 64'(i));
      // address list at 0x9000: element i must read the slot perm(i)
      for (i = 0; i < VL4; i++) begin
        perm = (i * 37) % VL4;
        poke64(32'h9000 + i*8, 64'(32'h10000 + perm*8));
      end
      issue(enc_vld(5'd4, 5'd0), 8'd60, 64'h9000, 64'(VL4));
      issue(enc_opv(sxrv_pkg::F6_VGATHER, 3'b111, 5'd5, 5'd0, 5'd4), 8'd61, 64'd0, 64'(VL4));
      issue(enc_vst(5'd5, 5'd0), 8'd62, 64'hC000, 64'(VL4));
      wait_idle(60000);
      begin
        bit ok;
        ok = 1'b1;
        for (i = 0; i < VL4; i++) begin
          perm = (i * 37) % VL4;
          peek64(32'hC000 + i*8, got);
          want = 64'h1000_0000_0000_0000 + 64'(perm);
          if (got !== want) begin
            ok = 1'b0;
            if (i < 3) $display("  T9 elem %0d: got %h expected %h", i, got, want);
          end
        end
        check("T9 vgather followed the address list, not the element order", ok);
      end
    end

    // ------------------------------------------------------- T8 eight-lane core works
    for (i = 0; i < VL8; i++) begin
      poke64_8(32'h1000 + i*8, 64'h2000_0000_0000_0000 + 64'(i));
      poke64_8(32'h2000 + i*8, 64'd5 * 64'(i));
    end
    @(negedge clk);
    i8_valid = 1'b1; i8_instr = enc_vld(5'd1, 5'd0); i8_id = 8'd1; i8_rs1 = 64'h1000; i8_vl = 64'(VL8);
    do @(negedge clk); while (!(i8_accept && i8_ready));
    i8_valid = 1'b0;
    @(negedge clk);
    i8_valid = 1'b1; i8_instr = enc_vld(5'd2, 5'd0); i8_id = 8'd2; i8_rs1 = 64'h2000; i8_vl = 64'(VL8);
    do @(negedge clk); while (!(i8_accept && i8_ready));
    i8_valid = 1'b0;
    @(negedge clk);
    i8_valid = 1'b1; i8_instr = enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd3, 5'd1, 5'd2);
    i8_id = 8'd3; i8_rs1 = '0; i8_vl = 64'(VL8);
    do @(negedge clk); while (!(i8_accept && i8_ready));
    i8_valid = 1'b0;
    @(negedge clk);
    i8_valid = 1'b1; i8_instr = enc_vst(5'd3, 5'd0); i8_id = 8'd4; i8_rs1 = 64'h3000; i8_vl = 64'(VL8);
    do @(negedge clk); while (!(i8_accept && i8_ready));
    i8_valid = 1'b0;
    begin
      int unsigned n;
      n = 0;
      while (n < 40000) begin
        @(negedge clk);
        n++;
        if (!dut8.busy_o && dut8.empty_o) n = 40000;
      end
    end
    begin
      bit ok;
      ok = 1'b1;
      for (i = 0; i < VL8; i++) begin
        peek64_8(32'h3000 + i*8, got);
        want = (64'h2000_0000_0000_0000 + 64'(i)) + 64'd5 * 64'(i);
        if (got !== want) begin
          ok = 1'b0;
          if (i < 3) $display("  T8 elem %0d: got %h expected %h", i, got, want);
        end
      end
      check("T8 N_LANES=8 produces the same 256-element sum", ok);
    end

    $display("  total: %0d cycles, %0d elements written by the datapaths", cyc, perf_elem);
    // ------------------------------------------------------------ T10 SEW 32 end to end
    //
    // The whole path at 32 bits per element: two loads, an add and a store, with the lane computing
    // two elements per granule and the two memory units moving four bytes each. The full-length
    // case first, then the odd one, where the fifth element is the low half of a granule and the
    // sixth word must keep the sentinel it was given.
    begin
      logic [63:0] ward;
      run_add32(32'h1000, 32'h2000, 32'h3000, 64'd8, 8);
      // The word past the last element must be untouched, which is what says the store moved
      // eight 4-byte elements and not eight 8-byte ones.
      pk32(32'h3000 + 8 * 4, ward);
      check("T10 the full-length SEW-32 store stopped at element 8",
            ward[31:0] === 32'hDEAD_BEEF);
      run_add32(32'h1000, 32'h2000, 32'h3000, 64'd5, 5);
      pk32(32'h3000 + 5 * 4, ward);
      check("T10 SEW 32 with vl = 5 leaves element 5 untouched",
            ward[31:0] === 32'hDEAD_BEEF);

      // The legality check RVV requires and the datapath now enforces: the width named by the
      // instruction and the SEW in vtype have to agree. A 64-bit load under an e32 configuration
      // would move eight bytes per four-byte element, so it faults on the instruction word; the
      // matching 32-bit load runs.
      begin
        int unsigned fc0;
        logic [63:0] vt32_here;
        vt32_here = 64'h0000_0000_0000_0010;    // vsew = 32, vlmul = 1
        fc0 = fault_cnt;
        issue(enc_vld(5'd5, 5'd0), 8'd64, 64'(32'h1000), 64'd8, vt32_here);
        wait_idle(2000);
        check("T10 a 64-bit load under SEW 32 faults", fault_cnt > fc0);
        check("T10 the mismatch fault carries the instruction word",
              last_fault_tval[31:0] === enc_vld(5'd5, 5'd0));
        fc0 = fault_cnt;
        issue(enc_vld32(5'd5, 5'd0), 8'd65, 64'(32'h1000), 64'd8, vt32_here);
        wait_idle(2000);
        check("T10 the matching 32-bit load does not fault", fault_cnt == fc0);
      end
    end


    // ------------------------------------------------------------ T11 dma.2d and dma.wait
    // The whole point of the two instructions: a copy is *launched* and something else waits for
    // it. The copy engine is a unit, so `dma.2d` occupies a dispatch slot for exactly one cycle -
    // the cycle its descriptor is accepted - and the traffic that follows does not go through the
    // dispatch path at all. `dma.wait(tag)` then sits at the head of the queue until the engine's
    // completion bitmap has the bit, which is the only ordering the two instructions have.
    //
    // The data is four 128-byte rows with a 256-byte source pitch, written to a packed destination:
    // the A-panel shape from reports/16, which is why the copy engine exists at all.
    begin
      logic [63:0] rowv;
      int unsigned waited;
      int unsigned fc0;
      bit          ok;
      bit          saw;
      ok = 1'b1;
      // source: 4 rows of 128 bytes at 0x100 + r*256, each byte distinct enough to catch a
      // misplaced row rather than only a misplaced byte
      for (int unsigned r = 0; r < 4; r++)
        for (int unsigned j = 0; j < 128; j += 8)
          poke64dma(32'h100 + r*256 + j, dpat(r, j));
      make_desc_dma(32'h0, 64'h100, 64'h800, 32'd256, 32'd128, 16'd4, 16'd128, 3'd0, 3'd1);
      fc0 = fault_cnt;
      issue(enc_dma2d(5'd0), 8'd70, 64'h0, 64'd0, 64'h0);
      issue(enc_dmawait(3'd1, 5'd0), 8'd71, 64'd0, 64'd0, 64'h0);
      // How long the wait was *observably* waiting: every cycle the completion bit was still clear
      // while the queue was not empty is a cycle the copy's result was being ordered.
      waited = 0;
      saw = 1'b0;
      for (int unsigned n = 0; n < 4000; n++) begin
        @(negedge clk);
        if (!empty && !dma_done[1]) waited++;
        if (dma_done[1]) saw = 1'b1;
        if (empty) n = 4000;
      end
      wait_idle(4000);
      check("T11 the copy and the wait both retired", empty && !busy);
      check("T11 the wait really waited on the bitmap", waited > 0);
      check("T11 the completion was set and then consumed", saw && (dma_done[1] === 1'b0));
      check("T11 neither instruction faulted", fault_cnt == fc0);
      for (int unsigned r = 0; r < 4; r++)
        for (int unsigned j = 0; j < 128; j += 8) begin
          peek64dma(32'h800 + r*128 + j, rowv);
          if (rowv !== dpat(r, j)) begin
            ok = 1'b0;
            if (j == 0 && r < 2) $display("  T11 row %0d got %h", r, rowv);
          end
        end
      check("T11 the packed destination matches the strided source", ok);

      // A descriptor the engine refuses is a fault at the wait, not a copy: nothing is written and
      // the cause is illegal instruction, because no memory was touched.
      begin
        int unsigned fc1;
        fc1 = fault_cnt;
        make_desc_dma(32'h40, 64'h100, 64'h800, 32'd256, 32'd128, 16'd0, 16'd128, 3'd0, 3'd2);
        issue(enc_dma2d(5'd0), 8'd72, 64'h40, 64'd0, 64'h0);
        issue(enc_dmawait(3'd2, 5'd0), 8'd73, 64'd0, 64'd0, 64'h0);
        wait_idle(4000);
        check("T11 a refused descriptor traps at the wait", fault_cnt > fc1);
        check("T11 ... with the tag as its tval", last_fault_tval[2:0] === 3'd2);
        check("T11 ... and the wait consumed the fault bit", dma_fault[2] === 1'b0);

        // The same refused descriptor with a non-zero destination register: the wait has wb = 1
        // in the queue, but a faulting wait must still deliver its fault and must acknowledge
        // its result transaction with we = 0 instead of writing a bogus zero to x5.
        make_desc_dma(32'h40, 64'h100, 64'h800, 32'd256, 32'd128, 16'd0, 16'd128, 3'd0, 3'd2);
        issue(enc_dma2d(5'd0), 8'd74, 64'h40, 64'd0, 64'h0);
        issue(enc_dmawait(3'd2, 5'd5), 8'd75, 64'd0, 64'd0, 64'h0);
        wait_idle(4000);
        check("T11 a refused descriptor traps a wait with rd != x0", fault_cnt > fc1 + 1);
        check("T11 ... attributed to the wait id and tag",
              (last_fault_id == 8'd75) && (last_fault_tval[2:0] === 3'd2));
        check("T11 ... acknowledged as a non-writing result",
              (last_r_rd == 5'd5) && (last_r_we === 1'b0));
        check("T11 ... and consumed its fault bit", dma_fault[2] === 1'b0);
      end
    end

    // ------------------------------------------------ T11b a younger DMA behind a redirect
    // A `dma.2d` behind older instructions must not launch before it is the head: an older stream
    // that is later squashed by a redirect must leave no copy behind. The three vector adds keep
    // the queue occupied for well over a hundred cycles, which is enough for a wrongly launched
    // one-row copy to have written its destination before the redirect arrives.
    begin
      bit ok;
      ok = 1'b1;
      for (int unsigned j = 0; j < 64; j += 8)
        poke64dma(32'h1000 + j, 64'hAAAA_AAAA_AAAA_AAAA);
      for (int unsigned j = 0; j < 64; j += 8)
        poke64dma(32'h1400 + j, dpat(7, j));
      make_desc_dma(32'h80, 64'h1400, 64'h1000, 32'd64, 32'd64, 16'd1, 16'd64, 3'd0, 3'd4);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd12, 5'd1, 5'd2), 8'd80, 64'd0, 64'(VL4));
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd13, 5'd2, 5'd1), 8'd81, 64'd0, 64'(VL4));
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd14, 5'd1, 5'd2), 8'd82, 64'd0, 64'(VL4));
      issue(enc_dma2d(5'd0), 8'd83, 64'h80, 64'd0, 64'd0);
      repeat (40) @(negedge clk);
      tb_flush = 1'b1;
      @(negedge clk);
      tb_flush = 1'b0;
      wait_idle(4000);
      repeat (100) @(negedge clk);
      for (int unsigned j = 0; j < 64; j += 8) begin
        logic [63:0] v;
        peek64dma(32'h1000 + j, v);
        if (v !== 64'hAAAA_AAAA_AAAA_AAAA) ok = 1'b0;
      end
      check("T11b a redirect drops a younger DMA before it launches", ok);
      check("T11b ... and leaves no completion bit", dma_done[4] === 1'b0);
      check("T11b the queue is empty after the redirect", empty && !busy);
    end

    // ----------------------------------- T11c a younger DMA behind an older faulting instruction
    // The older vector add occupies the queue long enough for a wrongly launched copy to finish,
    // while the illegal `vmmacc` behind it has already completed with a fault and must wait for
    // the add to retire before trapping. When it does trap, the whole younger tail - including the
    // DMA - is discarded, and neither the destination memory nor the completion bitmap may show
    // that the copy ever ran.
    begin
      int unsigned fc0;
      bit ok;
      ok = 1'b1;
      for (int unsigned j = 0; j < 64; j += 8)
        poke64dma(32'h1100 + j, 64'hAAAA_AAAA_AAAA_AAAA);
      for (int unsigned j = 0; j < 64; j += 8)
        poke64dma(32'h1500 + j, dpat(8, j));
      make_desc_dma(32'h80, 64'h1500, 64'h1100, 32'd64, 32'd64, 16'd1, 16'd64, 3'd0, 3'd5);
      fc0 = fault_cnt;
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd12, 5'd1, 5'd2), 8'd90, 64'd0, 64'(VL4));
      issue(enc_mmacc(5'd8, 6'd32), 8'd91, 64'd0, 64'(VL4));
      issue(enc_dma2d(5'd0), 8'd92, 64'h80, 64'd0, 64'd0);
      wait_idle(20000);
      repeat (20) @(negedge clk);
      check("T11c the older faulting instruction traps", fault_cnt > fc0);
      check("T11c the trap belongs to the older instruction", last_fault_id == 8'd91);
      for (int unsigned j = 0; j < 64; j += 8) begin
        logic [63:0] v;
        peek64dma(32'h1100 + j, v);
        if (v !== 64'hAAAA_AAAA_AAAA_AAAA) ok = 1'b0;
      end
      check("T11c a younger DMA behind the fault writes nothing", ok);
      check("T11c ... and sets no completion bit", dma_done[5] === 1'b0);
    end

    // -------------------------------- T11d a committed DMA survives a younger redirect
    // Once the launch has been granted and the instruction retired, a later redirect belongs to a
    // younger instruction and cannot cancel the copy: the engine was never allowed to start while
    // an older instruction could still fault, and writes already underway cannot be recalled. The
    // flush lands while the copy engine is still busy; the destination must still be complete.
    begin
      int unsigned fc0;
      int unsigned n;
      bit saw_done;
      bit busy_at_flush;
      bit desc_fetch_at_flush;
      bit ok;
      ok = 1'b1;
      make_desc_dma(32'h80, 64'h100, 64'h1800, 32'd256, 32'd128, 16'd4, 16'd128, 3'd0, 3'd3);
      fc0 = fault_cnt;
      issue(enc_dma2d(5'd0), 8'd95, 64'h80, 64'd0, 64'd0);
      n = 0;
      while (!empty && (n < 4000)) begin
        @(negedge clk);
        n++;
      end
      busy_at_flush = dut.i_backend.gen_reserved[5].gen_dma.dma_busy;
      desc_fetch_at_flush =
          (dut.i_backend.gen_reserved[5].gen_dma.u_dma.u_dma.state_q == 2'd1);
      tb_flush = 1'b1;
      @(negedge clk);
      tb_flush = 1'b0;
      saw_done = 1'b0;
      for (n = 0; n < 4000; n++) begin
        @(negedge clk);
        if (dma_done[3]) begin
          saw_done = 1'b1;
          n = 4000;
        end
      end
      for (int unsigned r = 0; r < 4; r++)
        for (int unsigned j = 0; j < 128; j += 8) begin
          logic [63:0] rowv;
          peek64dma(32'h1800 + r*128 + j, rowv);
          if (rowv !== dpat(r, j)) ok = 1'b0;
        end
      check("T11d the copy was still in flight when the redirect landed", busy_at_flush);
      check("T11d ... and the redirect landed during descriptor fetch", desc_fetch_at_flush);
      check("T11d a committed DMA survives a younger redirect", saw_done);
      check("T11d ... without a fault", (fault_cnt == fc0) && (dma_fault[3] === 1'b0));
      check("T11d ... and completes its copy", ok);
    end

    // ------------------------------------------------ T12 VMRB end to end
    // Bridge the matrix accumulator pool and the vector register file at the reduced 8 x 8
    // simulation geometry. The half-tile is the first 32 words of the LMUL=1 SEW-32 register,
    // which is exactly the 4 x 8 half of the row-major tile. Each vmwrite carries a COW working
    // version, each vmread reads only the committed mapping and generates no AXI traffic, and
    // vmflush moves the committed shadow version to SRAM through the block's bridge write port.
    begin
      logic [63:0] vt32;
      int unsigned fc0, ar0, aw0, w0, b0, r0;
      vt32 = 64'h0000_0000_0000_0010;

      // A into half 0.
      fill_words32(32'h4000, 32'h1111_0000);
      issue(enc_vld32(5'd1, 5'd0), 8'd110, 64'h4000, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMWRITE, 5'd1, 3'd0, 1'b0),
            8'd111, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      fc0 = fault_cnt;

      // vmread emits no AXI transaction at all.
      ar0 = n_ar; aw0 = n_aw; w0 = n_w; b0 = n_b; r0 = n_r;
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd2, 3'd0, 1'b0),
            8'd112, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      check("T12 vmread retires without fault", fault_cnt == fc0);
      check("T12 vmread generates no AXI traffic",
            (n_ar == ar0) && (n_aw == aw0) && (n_w == w0) && (n_b == b0) && (n_r == r0));
      issue(enc_vst32(5'd2, 5'd0), 8'd113, 64'h5000, 64'd32, vt32);
      wait_idle(40000);
      check_words32("T12 vmwrite half0 -> vmread half0", 32'h5000, 32'h1111_0000);

      // B into half 1, then overwrite half 0 with C. Half 1 must survive.
      fill_words32(32'h4100, 32'h2222_0000);
      issue(enc_vld32(5'd3, 5'd0), 8'd114, 64'h4100, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMWRITE, 5'd3, 3'd0, 1'b1),
            8'd115, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      fill_words32(32'h4200, 32'h3333_0000);
      issue(enc_vld32(5'd4, 5'd0), 8'd116, 64'h4200, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMWRITE, 5'd4, 3'd0, 1'b0),
            8'd117, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd5, 3'd0, 1'b1),
            8'd118, 64'd0, 64'd32, vt32);
      issue(enc_vst32(5'd5, 5'd0), 8'd119, 64'h5100, 64'd32, vt32);
      wait_idle(40000);
      check_words32("T12 vmwrite half0 preserved half1", 32'h5100, 32'h2222_0000);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd6, 3'd0, 1'b0),
            8'd120, 64'd0, 64'd32, vt32);
      issue(enc_vst32(5'd6, 5'd0), 8'd121, 64'h5200, 64'd32, vt32);
      wait_idle(40000);
      check_words32("T12 vmwrite half0 visible", 32'h5200, 32'h3333_0000);

      // vmzero allocates a zeroed working version and publishes it at retirement.
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd0, 1'b0),
            8'd122, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd7, 3'd0, 1'b0),
            8'd123, 64'd0, 64'd32, vt32);
      issue(enc_vst32(5'd7, 5'd0), 8'd124, 64'h5300, 64'd32, vt32);
      wait_idle(40000);
      check_zero_words32("T12 vmzero cleared half0", 32'h5300);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd8, 3'd0, 1'b1),
            8'd125, 64'd0, 64'd32, vt32);
      issue(enc_vst32(5'd8, 5'd0), 8'd126, 64'h5400, 64'd32, vt32);
      wait_idle(40000);
      check_zero_words32("T12 vmzero cleared half1", 32'h5400);

      // D into half 0, then explicitly materialize the committed version.
      fill_words32(32'h4300, 32'h4444_0000);
      issue(enc_vld32(5'd9, 5'd0), 8'd127, 64'h4300, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMWRITE, 5'd9, 3'd0, 1'b0),
            8'd128, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      check("T12 vmwrite published a resident shadow version",
            (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.map_q[0].loc == 2'd1) ||
            (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.map_q[0].loc == 2'd2));
      issue(enc_bridge(sxrv_pkg::C1_VMFLUSH, 5'd0, 3'd0, 1'b0),
            8'd129, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      check("T12 vmflush materialized the accumulator to its SRAM home",
            (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.map_q[0].loc == 2'd0) &&
            (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.map_q[0].dirty == 1'b0) &&
            (dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.map_q[0].valid == 1'b1));
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd10, 3'd0, 1'b0),
            8'd130, 64'd0, 64'd32, vt32);
      issue(enc_vst32(5'd10, 5'd0), 8'd131, 64'h5500, 64'd32, vt32);
      wait_idle(40000);
      check_words32("T12 vmflush preserved the committed value", 32'h5500, 32'h4444_0000);
      check("T12 bridge program raised no faults", fault_cnt == fc0);
    end

    // --------------------------------------- T13 partial-vl ta producer -> fixed full bridge
    // A tail-agnostic producer with vl below VLMAX writes no tail elements. The bridge's
    // first-version semantic is fixed whole-register transfer requiring complete readability;
    // the producer's completion must therefore mark the destination whole in every lane,
    // including lanes whose zero-walk slice never writes an element. Otherwise a full half-tile
    // drain would wait forever on a lane that no start/finish ever touched.
    begin
      logic [63:0] vt32ta, gotv;
      bit ok;
      vt32ta = 64'h0000_0000_0000_0050;      // vta=1, vma=0, SEW=32, LMUL=1
      fill_words32(32'h6000, 32'h0000_0100);
      fill_words32(32'h6100, 32'h0000_0200);
      issue(enc_vld32(5'd11, 5'd0), 8'd140, 64'h6000, 64'd8, vt32ta);
      issue(enc_vld32(5'd12, 5'd0), 8'd141, 64'h6100, 64'd8, vt32ta);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd8, 5'd11, 5'd12),
            8'd142, 64'd0, 64'd8, vt32ta);
      wait_idle(4000);
      check("T13 partial-vl tail-agnostic vadd starts all lanes",
            vfu_start_mask_q == {L4{1'b1}});
      issue(enc_bridge(sxrv_pkg::C1_VMWRITE, 5'd8, 3'd0, 1'b0),
            8'd143, 64'd0, 64'd8, vt32ta);
      wait_idle(4000);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd13, 3'd0, 1'b0),
            8'd144, 64'd0, 64'd8, vt32ta);
      issue(enc_vst32(5'd13, 5'd0), 8'd145, 64'h6200, 64'd8, vt32ta);
      wait_idle(4000);
      ok = 1'b1;
      for (int unsigned j = 0; j < 8; j++) begin
        pk32(32'h6200 + j*4, gotv);
        if (gotv[31:0] !== (32'h0000_0300 + 2*j)) begin
          ok = 1'b0;
          $display("  T13 word %0d got %h want %h", j, gotv[31:0], 32'h300 + 2*j);
        end
      end
      check("T13 partial-vl ta vadd -> vmwrite -> vmread head", ok);
    end

    // ---------------------------------- T14 RVV writeback conflict and Matrix-RVV-Matrix loop
    // Two concurrent VFU/BRIDGE writes exercise the VRF write-port arbitration (bridge fill wins
    // a bank collision, the lane holds its write), and the round trip accumulator -> vmread ->
    // vadd -> vmwrite -> vmread proves the RVV epilogue can feed its result back into the matrix
    // pool without any memory round trip. The last part is the GEMM-epilogue-to-store shape minus
    // the (still unwired) operand feed's arithmetic.
    begin
      logic [63:0] vt32, gotv;
      bit ok_a, ok_b, ok_c;
      vt32 = 64'h0000_0000_0000_0010;
      fill_words32(32'h6300, 32'h0000_4000);   // seed accumulator half 0
      fill_words32(32'h6400, 32'h0000_5000);   // epilogue operand A
      fill_words32(32'h6500, 32'h0000_6000);   // epilogue operand B
      issue(enc_vld32(5'd17, 5'd0), 8'd150, 64'h6300, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMWRITE, 5'd17, 3'd0, 1'b0),
            8'd151, 64'd0, 64'd32, vt32);
      wait_idle(4000);
      issue(enc_vld32(5'd14, 5'd0), 8'd152, 64'h6400, 64'd32, vt32);
      issue(enc_vld32(5'd15, 5'd0), 8'd153, 64'h6500, 64'd32, vt32);
      wait_idle(4000);

      // Issue the bridge read and the vector add together so their writes meet in the VRF.
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd18, 3'd0, 1'b0),
            8'd154, 64'd0, 64'd32, vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd19, 5'd14, 5'd15),
            8'd155, 64'd0, 64'd32, vt32);
      wait_idle(4000);
      issue(enc_vst32(5'd18, 5'd0), 8'd156, 64'h6600, 64'd32, vt32);
      issue(enc_vst32(5'd19, 5'd0), 8'd157, 64'h6700, 64'd32, vt32);
      wait_idle(4000);
      ok_a = 1'b1; ok_b = 1'b1;
      for (int unsigned j = 0; j < 32; j++) begin
        pk32(32'h6600 + j*4, gotv);
        if (gotv[31:0] !== (32'h0000_4000 + j)) ok_a = 1'b0;
        pk32(32'h6700 + j*4, gotv);
        if (gotv[31:0] !== (32'h0000_B000 + 2*j)) ok_b = 1'b0;
      end
      check("T14 concurrent vmread and vadd both produce exact results", ok_a && ok_b);

      // Feed the epilogue result back into the accumulator and read it out again.
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd20, 5'd18, 5'd19),
            8'd158, 64'd0, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMWRITE, 5'd20, 3'd0, 1'b0),
            8'd159, 64'd0, 64'd32, vt32);
      wait_idle(4000);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd0, 1'b0),
            8'd160, 64'd0, 64'd32, vt32);
      issue(enc_vst32(5'd21, 5'd0), 8'd161, 64'h6800, 64'd32, vt32);
      wait_idle(4000);
      ok_c = 1'b1;
      for (int unsigned j = 0; j < 32; j++) begin
        pk32(32'h6800 + j*4, gotv);
        if (gotv[31:0] !== (32'h0000_F000 + 3*j)) ok_c = 1'b0;
      end
      check("T14 Matrix -> RVV -> Matrix round trip", ok_c);
    end

    // -------------------------------------- T15 DMA -> matrix -> RVV epilogue -> store
    // Measurement pass over the fused execution path at the reduced 8 x 8 geometry. A 128-byte
    // DMA copy runs first, followed by a GEMM-shaped resident `vmmacc` on accumulator 2, then
    // the RVV epilogue (vmread -> vadd -> vmwrite) and a final vmread -> vst32 store. The
    // operand feed is still tied off in the backend, so the matrix pass computes C += 0 rather
    // than a real GEMM product; the accumulator's seeded value must survive that pass, and the
    // bridge counters below size the VRF traffic and stalls of the real epilogue path. This is
    // the benchmark skeleton the operand feed will fill in without changing the rest.
    begin
      logic [63:0] vt32, gotv, rowv;
      logic [31:0] busy0, fill0, drain0, copy0, conflict0, bytes0;
      int unsigned t0, fused_cycles, exp_bytes;
      int unsigned fc0;
      bit ok;
      vt32 = 64'h0000_0000_0000_0010;
      for (int unsigned j = 0; j < 128; j += 8) poke64dma(32'h1A00 + j, dpat(0, j));
      make_desc_dma(32'hC0, 64'h1A00, 64'h1E00, 32'd128, 32'd128, 16'd1, 16'd128, 3'd0, 3'd6);
      // Seed accumulator 2 half 0; epilogue operands A and B.
      fill_words32(32'h4400, 32'h7000_0000);
      fill_words32(32'h4500, 32'h1000_0000);
      fill_words32(32'h4600, 32'h2000_0000);
      issue(enc_vld32(5'd1, 5'd0), 8'd170, 64'h4400, 64'd32, vt32);
      issue(enc_vld32(5'd2, 5'd0), 8'd171, 64'h4500, 64'd32, vt32);
      issue(enc_vld32(5'd3, 5'd0), 8'd172, 64'h4600, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMWRITE, 5'd1, 3'd2, 1'b0),
            8'd173, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      fc0 = fault_cnt;
      busy0 = perf_bridge_busy; fill0 = perf_bridge_fill_stall;
      drain0 = perf_bridge_drain_stall; copy0 = perf_bridge_copy_cycles;
      conflict0 = perf_bridge_lsu_conflict; bytes0 = perf_bridge_bytes;
      t0 = cyc;
      push(enc_dma2d(5'd0), 8'd174, 64'hC0, 64'd0, vt32);
      push(enc_dmawait(3'd6, 5'd0), 8'd175, 64'd0, 64'd0, vt32);
      // The matrix pass is omitted here: production strict mode requires a READY DMA panel pair
      // and T17/T19/T25 exercise that real GEMM path. This measurement keeps the seeded
      // accumulator and the RVV epilogue/store control path.
      push(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd4, 5'd2, 5'd3),
           8'd177, 64'd0, 64'd32, vt32);
      push(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd5, 3'd2, 1'b0),
           8'd178, 64'd0, 64'd32, vt32);
      push(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd6, 5'd5, 5'd4),
           8'd179, 64'd0, 64'd32, vt32);
      push(enc_bridge(sxrv_pkg::C1_VMWRITE, 5'd6, 3'd2, 1'b0),
           8'd180, 64'd0, 64'd32, vt32);
      push(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd7, 3'd2, 1'b0),
           8'd181, 64'd0, 64'd32, vt32);
      push(enc_vst32(5'd7, 5'd0), 8'd182, 64'h4700, 64'd32, vt32);
      push_end();
      wait_idle(80000);
      fused_cycles = cyc - t0;
      check("T15 fused path raised no fault", fault_cnt == fc0);
      check("T15 the DMA wait consumed completion tag 6", dma_done[6] === 1'b0);
      peek64dma(32'h1E00, rowv);
      check("T15 the DMA leg copied the first word", rowv === dpat(0, 0));
      ok = 1'b1;
      for (int unsigned j = 0; j < 32; j++) begin
        pk32(32'h4700 + j*4, gotv);
        if (gotv[31:0] !== (32'hA000_0000 + 32'(3*j))) begin
          ok = 1'b0;
          if (j < 4) $display("  T15 word %0d got %h want %h", j, gotv[31:0],
                              32'hA000_0000 + 32'(3*j));
        end
      end
      check("T15 RC = seeded C + epilogue A + B through round trip", ok);
      // A vmread fills the complete architectural destination (2 reads), while a vmwrite drains
      // only the windows that contain the 8x8 half-tile (32 words = 128 bytes in the reduced
      // geometry), so the expected byte count is two full registers plus one half-tile.
      exp_bytes = 2 * (L4 * ELEMS * (sxrv_pkg::ELEN_BITS / 8)) + ((8 / 2) * 8 * 4);
      check("T15 bridge counters observed the two fills and one half-tile drain",
            (perf_bridge_bytes - bytes0) == 32'(exp_bytes));
      check("T15 the epilogue vmwrite counted preserve-copy cycles",
            perf_bridge_copy_cycles > copy0);
      check("T15 bridge busy cycles were bounded by the fused window",
            (perf_bridge_busy > busy0) && ((perf_bridge_busy - busy0) <= 32'(fused_cycles)));
      // The drain of vmwrite chains behind the vadd that produces its source, so its readiness
      // wait is expected to be nonzero (and is what the drain_stall counter is for); fills have
      // no bank or readiness conflict in this sequence.
      check("T15 fills had no VRF backpressure and drain stall stayed bounded",
            (perf_bridge_fill_stall == fill0) &&
            ((perf_bridge_drain_stall - drain0) <= 32'(fused_cycles)));
      $display("  T15 fused path: %0d cycles, bridge busy=%0d bytes=%0d copy=%0d fill_stall=%0d drain_stall=%0d lsu_conflict=%0d",
               fused_cycles, perf_bridge_busy - busy0, perf_bridge_bytes - bytes0,
               perf_bridge_copy_cycles - copy0, perf_bridge_fill_stall - fill0,
               perf_bridge_drain_stall - drain0, perf_bridge_lsu_conflict - conflict0);
    end

    // -------------------------------------- T16 Unified DMA/vector backing memory
    // Stage 1 of the streaming frontend: the DMA and the vector LSU now share one backing store.
    // A DMA write is read by a vector load; a vector store is read by a DMA copy; a DMA-wait
    // ordered transfer is visible; and a DMA copy and vector load issued back-to-back overlap on
    // the two AXI ports while both complete with the right data.
    begin
      logic [63:0] pat [4];
      logic [63:0] gotv;
      int unsigned fc0;
      bit ok;
      fc0 = fault_cnt;
      for (int unsigned j = 0; j < 4; j++) begin
        pat[j] = 64'hCAFE_0000_0000_0000 + 64'(j);
        poke64(32'h11000 + j*8, pat[j]);
      end
      // DMA -> memory -> vector load -> vector store.
      make_desc_dma(32'h11100, 64'h11000, 64'h11200, 32'd32, 32'd32,
                    16'd1, 16'd32, 3'd0, 3'd4);
      issue(enc_dma2d(5'd0), 8'd200, 64'h11100, 64'd0, 64'h0);
      issue(enc_dmawait(3'd4, 5'd0), 8'd201, 64'd0, 64'd0, 64'h0);
      wait_idle(4000);
      issue(enc_vld(5'd1, 5'd0), 8'd202, 64'h11200, 64'd4, 64'h18);
      issue(enc_vst(5'd1, 5'd0), 8'd203, 64'h11400, 64'd4, 64'h18);
      wait_idle(4000);
      ok = 1'b1;
      for (int unsigned j = 0; j < 4; j++) begin
        peek64(32'h11400 + j*8, gotv);
        if (gotv !== pat[j]) ok = 1'b0;
      end
      check("T16 DMA write is visible to a vector load", ok);

      // Vector store -> memory -> DMA read -> DMA write -> inspection.
      issue(enc_vst(5'd1, 5'd0), 8'd204, 64'h11500, 64'd4, 64'h18);
      wait_idle(4000);
      make_desc_dma(32'h11140, 64'h11500, 64'h11600, 32'd32, 32'd32,
                    16'd1, 16'd32, 3'd0, 3'd5);
      issue(enc_dma2d(5'd0), 8'd205, 64'h11140, 64'd0, 64'h0);
      issue(enc_dmawait(3'd5, 5'd0), 8'd206, 64'd0, 64'd0, 64'h0);
      wait_idle(4000);
      ok = 1'b1;
      for (int unsigned j = 0; j < 4; j++) begin
        peek64(32'h11600 + j*8, gotv);
        if (gotv !== pat[j]) ok = 1'b0;
      end
      check("T16 vector store is visible to a DMA read", ok);

      // Concurrent DMA copy and vector load on the two masters.
      for (int unsigned j = 0; j < 4; j++)
        poke64(32'h11700 + j*8, 64'hBEEF_0000_0000_0000 + 64'(j));
      make_desc_dma(32'h11180, 64'h11700, 64'h11800, 32'd32, 32'd32,
                    16'd1, 16'd32, 3'd0, 3'd6);
      issue(enc_dma2d(5'd0), 8'd207, 64'h11180, 64'd0, 64'h0);
      issue(enc_vld(5'd2, 5'd0), 8'd208, 64'h11200, 64'd4, 64'h18);
      issue(enc_vst(5'd2, 5'd0), 8'd209, 64'h11900, 64'd4, 64'h18);
      wait_idle(4000);
      ok = 1'b1;
      for (int unsigned j = 0; j < 4; j++) begin
        peek64(32'h11800 + j*8, gotv);
        if (gotv !== (64'hBEEF_0000_0000_0000 + 64'(j))) ok = 1'b0;
        peek64(32'h11900 + j*8, gotv);
        if (gotv !== pat[j]) ok = 1'b0;
      end
      check("T16 DMA and vector accesses complete concurrently on shared memory", ok);
      check("T16 unified-memory program raised no fault", fault_cnt == fc0);
    end

    // ------------------------------- T17 Real DMA -> A/B panels -> GEMM -> epilogue -> store
    // Stage 2/3 acceptance at the reduced 8 x 8 geometry. Two DMA descriptors pack four K-steps
    // of an INT8 A panel (K-major, one word per row with the byte in lane 0) into the A panel
    // window and a B panel into the B window. The frontend assembles rows and commits the
    // panels; vmmacc computes C = A.B (k = 4 words, one live byte per word); vmread reads both
    // halves, an RVV SEW-32 vadd applies a constant epilogue, and vst32 writes the result to
    // the shared memory. Every result word is checked against an independent integer matmul.
    begin
      logic [63:0] vt32, gotv;
      int unsigned fc0;
      int unsigned commits0, aborts0;
      bit ok;
      vt32 = 64'h0000_0000_0000_0010;
      fc0 = fault_cnt;
      commits0 = dut.i_backend.mx_feed_commits;
      aborts0  = dut.i_backend.mx_feed_aborts;
      for (int unsigned m = 0; m < 8; m++)
        for (int unsigned s = 0; s < 4; s++)
          mx_a_mat[m][s] = int'((m + 2*s) % 5) - 2;
      for (int unsigned s = 0; s < 4; s++)
        for (int unsigned c = 0; c < 8; c++)
          mx_b_mat[s][c] = int'((c + 3*s) % 5) - 2;
      for (int unsigned m = 0; m < 8; m++)
        for (int unsigned c = 0; c < 8; c++) begin
          int signed acc;
          acc = 0;
          for (int unsigned s = 0; s < 4; s++)
            acc = acc + mx_a_mat[m][s] * mx_b_mat[s][c];
          mx_c_mat[m][c] = acc;
        end

      // Source rows are 64 B apart (the AXI beat width) with the 32-byte panel row in the low
      // half; the DMA packs them into the 32-byte panel steps of the destination window.
      for (int unsigned s = 0; s < 4; s++)
        for (int unsigned m = 0; m < 8; m += 2) begin
          logic [31:0] w0, w1;
          w0 = {24'd0, 8'(mx_a_mat[m][s])};
          w1 = {24'd0, 8'(mx_a_mat[m+1][s])};
          poke64(32'h10000 + s*64 + m*4, {w1, w0});
        end
      for (int unsigned s = 0; s < 4; s++)
        for (int unsigned c = 0; c < 8; c += 2) begin
          logic [31:0] w0, w1;
          w0 = {24'd0, 8'(mx_b_mat[s][c])};
          w1 = {24'd0, 8'(mx_b_mat[s][c+1])};
          poke64(32'h10100 + s*64 + c*4, {w1, w0});
        end
      make_desc_dma(32'h10200, 64'h10000, 64'h40000000, 32'd64, 32'd32,
                    16'd4, 16'd8, 3'd2, 3'd1);
      make_desc_dma(32'h10240, 64'h10100, 64'h40000800, 32'd64, 32'd32,
                    16'd4, 16'd8, 3'd2, 3'd2);
      issue(enc_dma2d(5'd0), 8'd210, 64'h10200, 64'd0, 64'h0);
      issue(enc_dmawait(3'd1, 5'd0), 8'd211, 64'd0, 64'd0, 64'h0);
      wait_idle(4000);
      issue(enc_dma2d(5'd0), 8'd212, 64'h10240, 64'd0, 64'h0);
      issue(enc_dmawait(3'd2, 5'd0), 8'd213, 64'd0, 64'd0, 64'h0);
      wait_idle(4000);
      check("T17 A and B panel DMAs committed READY panels",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd2) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd2) &&
            (dut.i_backend.mx_feed_commits == commits0 + 2) &&
            (dut.i_backend.mx_feed_aborts == aborts0));

      // GEMM: C = A.B into accumulator 3, one-shot load + store, k = 4 INT8 words.
      issue(enc_mmacc_tile(5'd4, 3'd3, 1'b1, 1'b1), 8'd214, 64'd0, 64'd8);
      wait_idle(40000);
      repeat (3) @(negedge clk);
      check("T17 vmmacc completed without fault", fault_cnt == fc0);
      check("T17 the pass released its panel pair",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd0));

      // RVV epilogue: each 32-bit output word gets +5; then both halves are stored.
      for (int unsigned j = 0; j < 16; j++)
        poke64(32'h10300 + j*8, {32'd5, 32'd5});
      issue(enc_vld32(5'd20, 5'd0), 8'd215, 64'h10300, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd3, 1'b0),
            8'd216, 64'd0, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd3, 1'b1),
            8'd217, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
            8'd218, 64'd0, 64'd32, vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
            8'd219, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      issue(enc_vst32(5'd23, 5'd0), 8'd220, 64'h10400, 64'd32, vt32);
      issue(enc_vst32(5'd24, 5'd0), 8'd221, 64'h10500, 64'd32, vt32);
      wait_idle(40000);
      ok = 1'b1;
      for (int unsigned m = 0; m < 8; m++)
        for (int unsigned c = 0; c < 8; c++) begin
          int unsigned addr;
          addr = (m < 4 ? 32'h10400 : 32'h10500) +
                 (((m % 4) * 8 + c) * 4);
          pk32(addr, gotv);
          if (gotv[31:0] !== 32'(mx_c_mat[m][c] + 5)) begin
            ok = 1'b0;
            if ((m < 2) && (c < 2))
              $display("  T17 C[%0d][%0d] got %h want %h", m, c, gotv[31:0],
                       32'(mx_c_mat[m][c] + 5));
          end
        end
      check("T17 real GEMM result + RVV epilogue stored to memory", ok);
      check("T17 the complete DMA->panel->GEMM->epilogue->store path did not fault",
            fault_cnt == fc0);
    end

    // ------------------------- T18 Long-running partial-producer readiness lifecycle
    // A memory producer has no lane done pulse. The fill_finish path and the free-on-full path
    // together must release its readiness entry for every shape where the frontier may not reach
    // the top: tail-undisturbed loads, masked loads, partial gathers, consecutive renames of one
    // destination, and a run far longer than the 20-slot live set. After each shape the lane's
    // live-set entry count must return to zero; the long sequence must not accumulate entries or
    // leak physical registers.
    begin
      int unsigned fc0;
      int unsigned live;
      logic [7:0] free0;
      logic [63:0] gotv;
      bit ok;
      fc0 = fault_cnt;
      free0 = free_pr;

      // Tail-undisturbed unit-stride load: vl = 1, vta = 0. The destination slice is mostly
      // copied from the old mapping, so a frontier-only release would leave an entry behind.
      poke64(32'h13000, 64'h1111_2222_3333_4444);
      for (int unsigned n = 0; n < 4; n++) begin
        issue(enc_vld(5'(5 + n), 5'd0), 8'(220 + n), 64'h13000, 64'd1, 64'h18);
        wait_idle(4000);
        live = 0;
        for (int unsigned sl = 0; sl < 20; sl++)
          if (dut.i_backend.i_vfu.gen_lane[0].i_lane.i_grp.slot_vld_q[sl]) live++;
        check($sformatf("T18 tail-undisturbed load %0d released its live entry", n), live == 0);
      end
      issue(enc_vst(5'd5, 5'd0), 8'd224, 64'h13040, 64'd1, 64'h18);
      wait_idle(4000);
      peek64(32'h13040, gotv);
      check("T18 tail-undisturbed load produced its element", gotv === 64'h1111_2222_3333_4444);

      // Masked load with only elements 0..3 selected and vl = 8 (mask-agnostic, vta = 0). The
      // architectural mask lives in lane 0's first two granules.
      poke64(32'h13100, 64'h0000_0000_0000_000F);
      poke64(32'h13108, 64'h0000_0000_0000_0000);
      for (int unsigned j = 0; j < 8; j++)
        poke64(32'h13200 + j*8, 64'h9000_0000_0000_0000 + 64'(j));
      // vtype = vma=1, vta=0, e64, m1 -> 0x98.
      issue(enc_vld(5'd0, 5'd0), 8'd225, 64'h13100, 64'd2, 64'h18);
      wait_idle(4000);
      issue(enc_vld_mask(5'd6, 5'd0), 8'd226, 64'h13200, 64'd8, 64'h98);
      wait_idle(4000);
      live = 0;
      for (int unsigned sl = 0; sl < 20; sl++)
        if (dut.i_backend.i_vfu.gen_lane[0].i_lane.i_grp.slot_vld_q[sl]) live++;
      check("T18 masked load released its live entry", live == 0);
      issue(enc_vst(5'd6, 5'd0), 8'd227, 64'h13300, 64'd8, 64'h98);
      wait_idle(4000);
      ok = 1'b1;
      for (int unsigned j = 0; j < 4; j++) begin
        peek64(32'h13300 + j*8, gotv);
        if (gotv !== (64'h9000_0000_0000_0000 + 64'(j))) ok = 1'b0;
      end
      check("T18 masked load filled only the selected low elements correctly", ok);

      // Partial gather: four selected elements, less than a full register.
      for (int unsigned j = 0; j < 4; j++) begin
        poke64(32'h13500 + j*8, 64'h5500_0000_0000_0000 + 64'(j));
        poke64(32'h13400 + j*8, 64'(32'h13500 + j*8));
      end
      issue(enc_vld(5'd8, 5'd0), 8'd228, 64'h13400, 64'd4, 64'h18);
      issue(enc_opv(sxrv_pkg::F6_VGATHER, 3'b111, 5'd9, 5'd0, 5'd8),
            8'd229, 64'd0, 64'd4, 64'h18);
      wait_idle(6000);
      live = 0;
      for (int unsigned sl = 0; sl < 20; sl++)
        if (dut.i_backend.i_vfu.gen_lane[0].i_lane.i_grp.slot_vld_q[sl]) live++;
      check("T18 partial gather released its live entry", live == 0);
      issue(enc_vst(5'd9, 5'd0), 8'd230, 64'h13600, 64'd4, 64'h18);
      wait_idle(4000);
      ok = 1'b1;
      for (int unsigned j = 0; j < 4; j++) begin
        peek64(32'h13600 + j*8, gotv);
        if (gotv !== (64'h5500_0000_0000_0000 + 64'(j))) ok = 1'b0;
      end
      check("T18 partial gather produced its selected elements", ok);

      // Long sequence: 48 consecutive partial loads, all naming the same architectural
      // destination so the renamer assigns a fresh physical register each lifetime. This is 2.4x
      // the 20-slot live-set capacity; any entry not released would assert or wedge long before
      // the end.
      for (int unsigned n = 0; n < 48; n++) begin
        poke64(32'h13000, 64'h7700_0000_0000_0000 + 64'(n));
        issue(enc_vld(5'd10, 5'd0), 8'(240 + n), 64'h13000, 64'd1, 64'h18);
        wait_idle(4000);
      end
      live = 0;
      for (int unsigned sl = 0; sl < 20; sl++)
        if (dut.i_backend.i_vfu.gen_lane[0].i_lane.i_grp.slot_vld_q[sl]) live++;
      check("T18 a 48-deep partial-load sequence leaves no live entry", live == 0);
      check("T18 the long sequence restored the free list", free_pr == free0);
      issue(enc_vst(5'd10, 5'd0), 8'd250, 64'h13700, 64'd1, 64'h18);
      wait_idle(4000);
      peek64(32'h13700, gotv);
      check("T18 the last renamed destination holds the last load",
            gotv === 64'h7700_0000_0000_002F);
      check("T18 partial-producer stress raised no fault", fault_cnt == fc0);
    end

    // ---------------------------------- T19 Double-buffer overlap: DMA panel 1 while MXU runs
    // Panel 0 is already loaded and READY; a DMA copy into A panel 1 is launched without a wait
    // and a vmmacc on panel 0 is issued behind it. The DMA copy and the MXU pass are both busy on
    // the same cycles (monitored as `dma_mxu_overlap_q`), after which panel 1's A buffer is READY
    // while B panel 1 remains untouched. This is the schedule that lets the steady K-block time
    // approach max(T_DMA, T_compute) instead of their sum.
    begin
      int unsigned ov0, fc0;
      bit ok;
      fc0 = fault_cnt;
      // Refill panel 0 from the T17 source/descriptors, consuming tags 1 and 2 again.
      issue(enc_dma2d(5'd0), 8'd251, 64'h10200, 64'd0, 64'h0);
      issue(enc_dmawait(3'd1, 5'd0), 8'd252, 64'd0, 64'd0, 64'h0);
      wait_idle(4000);
      issue(enc_dma2d(5'd0), 8'd253, 64'h10240, 64'd0, 64'h0);
      issue(enc_dmawait(3'd2, 5'd0), 8'd254, 64'd0, 64'd0, 64'h0);
      wait_idle(4000);
      // Descriptor for A panel 1 (same source, destination offset 0x400), tag 3.
      make_desc_dma(32'h10280, 64'h10000, 64'h40000400, 32'd64, 32'd32,
                    16'd4, 16'd8, 3'd2, 3'd3);
      ov0 = dma_mxu_overlap_q;
      issue(enc_dma2d(5'd0), 8'd255, 64'h10280, 64'd0, 64'h0);
      issue(enc_mmacc_tile(5'd4, 3'd4, 1'b1, 1'b1), 8'd256, 64'd0, 64'd8);
      wait_idle(4000);
      issue(enc_dmawait(3'd3, 5'd0), 8'd257, 64'd0, 64'd0, 64'h0);
      wait_idle(4000);
      check("T19 GEMM and the panel-1 DMA overlap on the same cycles",
            dma_mxu_overlap_q > ov0);
      ok = (dut.i_backend.mx_feed_panel_state[1] == 3'd2) &&
           (dut.i_backend.mx_feed_panel_state[3] == 3'd0);
      check("T19 panel 1 A filled while B panel 1 was left untouched", ok);
      check("T19 double-buffer overlap raised no fault", fault_cnt == fc0);
      $display("  T19 overlap: %0d cycles with DMA and MXU busy together", dma_mxu_overlap_q - ov0);
      // Complete B panel 1 and consume the pair so the next tests start from free panels.
      make_desc_dma(32'h102C0, 64'h10100, 64'h40000C00, 64'd64, 64'd32,
                    16'd4, 16'd8, 3'd2, 3'd4);
      issue(enc_dma2d(5'd0), 8'd258, 64'h102C0, 64'd0, 64'h0);
      issue(enc_dmawait(3'd4, 5'd0), 8'd259, 64'd0, 64'd0, 64'h0);
      wait_idle(4000);
      issue(enc_mmacc_tile(5'd4, 3'd4, 1'b1, 1'b1, 1'b1),
            8'd259, 64'd0, 64'd8);
      wait_idle(40000);
      repeat (3) @(negedge clk);
    end

    // ------------------------------------------------ T20 redirect while a panel DMA fills
    // A committed DMA copy owns its destination panel fill across a pipeline redirect. Inject a
    // one-cycle flush while the producer is on the first, a middle and the last row of the panel:
    // the feed and the operand store must keep the FILL state, the copy must finish and commit,
    // and the subsequent vmmacc must retire normally.
    begin
      int unsigned fc0, cm0, ab0, pass, target_step, guard, pidx, bidx, bp;
      logic panel, ok;
      logic [31:0] dstA, dstB, descA, descB;
      fc0 = fault_cnt;
      cm0 = dut.i_backend.mx_feed_commits;
      ab0 = dut.i_backend.mx_feed_aborts;
      for (pass = 0; pass < 3; pass++) begin
        panel = 1'b0;
        target_step = (pass == 0) ? 0 : ((pass == 1) ? 1 : 3);
        dstA = 32'h4000_0000 + (panel ? 32'h0000_0400 : 32'h0);
        dstB = 32'h4000_0800 + (panel ? 32'h0000_0400 : 32'h0);
        descA = 32'h10800 + 32'(pass * 128);
        descB = descA + 32'h40;
        pidx  = panel ? 1 : 0;
        bidx  = panel ? 3 : 2;
        make_desc_dma(descA, 64'h10000, 64'(dstA), 64'd64, 64'd32,
                      16'd4, 16'd8, 3'd2, 3'd4);
        make_desc_dma(descB, 64'h10100, 64'(dstB), 64'd64, 64'd32,
                      16'd4, 16'd8, 3'd2, 3'd5);
        issue(enc_dma2d(5'd0), 8'(260 + pass*6), 64'(descA), 64'd0, 64'd0);
        guard = 0;
        while (!empty && (guard < 200)) begin @(negedge clk); guard++; end
        ok = 1'b0; guard = 0;
        while (!ok && (guard < 600)) begin
          @(negedge clk); guard++;
          if (dut.i_backend.gen_reserved[5].gen_dma.dma_busy &&
              dut.i_backend.mx_a_wr_en &&
              ((dut.i_backend.mx_a_wr_step == 3'(target_step)) ||
               (dut.i_backend.mx_a_wr1_en &&
                (dut.i_backend.mx_a_wr1_step == 3'(target_step)))))
            ok = 1'b1;
        end
        check($sformatf("T20 saw fill row %0d before the redirect", target_step), ok);
        tb_flush = 1'b1;
        @(negedge clk);
        tb_flush = 1'b0;
        issue(enc_dmawait(3'd4, 5'd0), 8'(261 + pass*6), 64'd0, 64'd0, 64'd0);
        wait_idle(4000);
        check($sformatf("T20 panel A committed after the row-%0d redirect", target_step),
              (dut.i_backend.mx_feed_panel_state[pidx] == 3'd2) &&
              (dut.i_backend.mx_feed_commits == cm0 + 2*pass + 1));
        issue(enc_dma2d(5'd0), 8'(262 + pass*6), 64'(descB), 64'd0, 64'd0);
        issue(enc_dmawait(3'd5, 5'd0), 8'(263 + pass*6), 64'd0, 64'd0, 64'd0);
        wait_idle(4000);
        check($sformatf("T20 B panel ready after the A row-%0d redirect", target_step),
              (dut.i_backend.mx_feed_panel_state[pidx] == 3'd2) &&
              (dut.i_backend.mx_feed_panel_state[bidx] == 3'd2));
        issue(enc_mmacc_tile(5'd4, 3'd1, 1'b1, 1'b1, panel),
              8'(264 + pass*6), 64'd0, 64'd8);
        wait_idle(40000);
        repeat (3) @(negedge clk);
        check($sformatf("T20 vmmacc consumed the redirected fill pair (pass %0d)", pass),
              (fault_cnt == fc0) &&
              (dut.i_backend.mx_feed_panel_state[pidx] == 3'd0) &&
              (dut.i_backend.mx_feed_panel_state[bidx] == 3'd0));
      end
      check("T20 redirects caused no producer abort or fault",
            (fault_cnt == fc0) && (dut.i_backend.mx_feed_aborts == ab0));
    end

    // ------------------------------------------------------ T21 invalid panel descriptors
    // A panel transfer that is not a whole-row expanded transfer (or, for packed delivery, a
    // whole multiple of N bytes at a buffer base) is refused before any beat. The wait traps with
    // the tag as tval and cause 2, no panel becomes READY, and the queue does not hang.
    begin
      int unsigned fc0, cm0;
      logic [63:0] src;
      fc0 = fault_cnt;
      cm0 = dut.i_backend.mx_feed_commits;
      src = 64'h10000;
      // (1) short row: cols = 4 x 4 B = 16 B, not the 32 B panel row.
      make_desc_dma(32'h10500, src, 64'h40000000, 64'd64, 64'd32,
                    16'd1, 16'd4, 3'd2, 3'd7);
      issue(enc_dma2d(5'd0), 8'd280, 64'h10500, 64'd0, 64'd0);
      issue(enc_dmawait(3'd7, 5'd0), 8'd281, 64'd0, 64'd0, 64'd0);
      wait_idle(2000);
      check("T21 a short panel row faults at the wait",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd281) &&
            (last_fault_cause == 4'd2) && (last_fault_tval[2:0] == 3'd7) &&
            empty && !busy);
      check("T21 the refused row length published no panel",
            (dut.i_backend.mx_feed_commits == cm0) &&
            (dut.i_backend.mx_feed_panel_state[0] != 3'd2));
      // (2) rows above KMAX.
      make_desc_dma(32'h10540, src, 64'h40000000, 64'd64, 64'd32,
                    16'd9, 16'd8, 3'd2, 3'd7);
      issue(enc_dma2d(5'd0), 8'd282, 64'h10540, 64'd0, 64'd0);
      issue(enc_dmawait(3'd7, 5'd0), 8'd283, 64'd0, 64'd0, 64'd0);
      wait_idle(2000);
      check("T21 more than eight panel steps faults",
            (fault_cnt == fc0 + 2) && (last_fault_id == 8'd283) &&
            (last_fault_cause == 4'd2) && empty);
      // (3) destination not at a panel buffer base (and not port-aligned either).
      make_desc_dma(32'h10580, src, 64'h40000010, 64'd64, 64'd32,
                    16'd4, 16'd8, 3'd2, 3'd7);
      issue(enc_dma2d(5'd0), 8'd284, 64'h10580, 64'd0, 64'd0);
      issue(enc_dmawait(3'd7, 5'd0), 8'd285, 64'd0, 64'd0, 64'd0);
      wait_idle(2000);
      check("T21 a misaligned panel base faults",
            (fault_cnt == fc0 + 3) && (last_fault_id == 8'd285) &&
            (last_fault_cause == 4'd2) && empty);
      // (4) packed transfer length not a multiple of N bytes.
      make_desc_dma(32'h105C0, src, 64'h40001000, 64'd0, 64'd0,
                    16'd1, 16'd5, 3'd0, 3'd7);
      issue(enc_dma2d(5'd0), 8'd286, 64'h105C0, 64'd0, 64'd0);
      issue(enc_dmawait(3'd7, 5'd0), 8'd287, 64'd0, 64'd0, 64'd0);
      wait_idle(2000);
      check("T21 a packed panel length that is not whole N-byte rows faults",
            (fault_cnt == fc0 + 4) && (last_fault_id == 8'd287) &&
            (last_fault_cause == 4'd2) && empty);
      check("T21 no refused descriptor committed a panel or left the feed non-idle",
            (dut.i_backend.mx_feed_commits == cm0) &&
            dut.i_backend.gen_reserved[5].gen_dma.dma_busy === 1'b0);
    end

    // ------------------------------------------ T22 strict panel readiness and K length
    begin
      int unsigned fc0, cm0;
      logic [31:0] dstA, dstB;
      fc0 = fault_cnt;
      cm0 = dut.i_backend.mx_feed_commits;
      dstA = 32'h40000000;
      dstB = 32'h40000800;
      // Load only two steps of A panel 0; B is absent.
      make_desc_dma(32'h10600, 64'h10000, 64'(dstA), 64'd64, 64'd32,
                    16'd2, 16'd8, 3'd2, 3'd4);
      issue(enc_dma2d(5'd0), 8'd290, 64'h10600, 64'd0, 64'd0);
      issue(enc_dmawait(3'd4, 5'd0), 8'd291, 64'd0, 64'd0, 64'd0);
      wait_idle(2000);
      check("T22 A panel alone is READY at length two",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd2) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd0));
      issue(enc_mmacc_tile(5'd2, 3'd2, 1'b1, 1'b1, 1'b0),
            8'd292, 64'd0, 64'd8);
      wait_idle(4000);
      check("T22 vmmacc with a missing B panel traps precisely",
            (fault_cnt == fc0 + 1) && (last_fault_id == 8'd292) &&
            (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === enc_mmacc_tile(5'd2, 3'd2, 1'b1, 1'b1, 1'b0)));
      check("T22 the missing-panel fault did not disturb A panel 0",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd2) &&
            (dut.i_backend.mx_feed_commits == cm0 + 1));
      // Complete B panel 0 at two steps, then ask for k = 4.
      make_desc_dma(32'h10640, 64'h10100, 64'(dstB), 64'd64, 64'd32,
                    16'd2, 16'd8, 3'd2, 3'd5);
      issue(enc_dma2d(5'd0), 8'd293, 64'h10640, 64'd0, 64'd0);
      issue(enc_dmawait(3'd5, 5'd0), 8'd294, 64'd0, 64'd0, 64'd0);
      wait_idle(2000);
      issue(enc_mmacc_tile(5'd4, 3'd2, 1'b1, 1'b1, 1'b0),
            8'd295, 64'd0, 64'd8);
      wait_idle(4000);
      check("T22 k above the READY panels' valid length faults precisely",
            (fault_cnt == fc0 + 2) && (last_fault_id == 8'd295) &&
            (last_fault_cause == 4'd2) &&
            (dut.i_backend.mx_feed_panel_state[0] == 3'd2) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd2));
      // The same pair at k = 2 executes and releases.
      issue(enc_mmacc_tile(5'd2, 3'd2, 1'b1, 1'b1, 1'b0),
            8'd296, 64'd0, 64'd8);
      wait_idle(40000);
      repeat (3) @(negedge clk);
      check("T22 k within the panel length executes and releases the pair",
            (fault_cnt == fc0 + 2) &&
            (dut.i_backend.mx_feed_panel_state[0] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd0));
    end

    // ----------------------------------------- T23 explicit panel selection with both READY
    // Load panel 0 and panel 1 (so the old "last committed panel" rule would select 1), then
    // consume panel 0 first by its explicit instruction bit. Panel 1 must remain READY until
    // its own vmmacc claims it.
    begin
      int unsigned fc0;
      fc0 = fault_cnt;
      // fill A0, B0, A1, B1 from the same T17 sources.
      make_desc_dma(32'h10A80, 64'h10000, 64'h40000000, 64'd64, 64'd32,
                    16'd4, 16'd8, 3'd2, 3'd4);
      make_desc_dma(32'h10AC0, 64'h10100, 64'h40000800, 64'd64, 64'd32,
                    16'd4, 16'd8, 3'd2, 3'd5);
      make_desc_dma(32'h10B00, 64'h10000, 64'h40000400, 64'd64, 64'd32,
                    16'd4, 16'd8, 3'd2, 3'd4);
      make_desc_dma(32'h10B40, 64'h10100, 64'h40000C00, 64'd64, 64'd32,
                    16'd4, 16'd8, 3'd2, 3'd5);
      issue(enc_dma2d(5'd0), 8'd300, 64'h10A80, 64'd0, 64'd0);
      issue(enc_dmawait(3'd4, 5'd0), 8'd301, 64'd0, 64'd0, 64'd0);
      issue(enc_dma2d(5'd0), 8'd302, 64'h10AC0, 64'd0, 64'd0);
      issue(enc_dmawait(3'd5, 5'd0), 8'd303, 64'd0, 64'd0, 64'd0);
      issue(enc_dma2d(5'd0), 8'd304, 64'h10B00, 64'd0, 64'd0);
      issue(enc_dmawait(3'd4, 5'd0), 8'd305, 64'd0, 64'd0, 64'd0);
      issue(enc_dma2d(5'd0), 8'd306, 64'h10B40, 64'd0, 64'd0);
      issue(enc_dmawait(3'd5, 5'd0), 8'd307, 64'd0, 64'd0, 64'd0);
      wait_idle(4000);
      check("T23 both panel pairs are READY",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd2) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd2) &&
            (dut.i_backend.mx_feed_panel_state[1] == 3'd2) &&
            (dut.i_backend.mx_feed_panel_state[3] == 3'd2));
      issue(enc_mmacc_tile(5'd4, 3'd2, 1'b1, 1'b1, 1'b0),
            8'd308, 64'd0, 64'd8);
      wait_idle(40000);
      repeat (3) @(negedge clk);
      check("T23 explicit panel 0 is consumed while panel 1 stays READY",
            (fault_cnt == fc0) &&
            (dut.i_backend.mx_feed_panel_state[0] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[1] == 3'd2) &&
            (dut.i_backend.mx_feed_panel_state[3] == 3'd2));
      issue(enc_mmacc_tile(5'd4, 3'd2, 1'b1, 1'b1, 1'b1),
            8'd309, 64'd0, 64'd8);
      wait_idle(40000);
      repeat (3) @(negedge clk);
      check("T23 the second pass consumes explicit panel 1",
            (fault_cnt == fc0) &&
            (dut.i_backend.mx_feed_panel_state[1] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[3] == 3'd0));
    end

    // ------------------------------------------ T24 killed consumer, panel replay and reuse
    begin
      int unsigned fc0, cm0, guard;
      logic killed_ready;
      fc0 = fault_cnt;
      cm0 = dut.i_backend.mx_feed_commits;
      make_desc_dma(32'h10C00, 64'h10000, 64'h40000000, 64'd64, 64'd32,
                    16'd4, 16'd8, 3'd2, 3'd4);
      make_desc_dma(32'h10C40, 64'h10100, 64'h40000800, 64'd64, 64'd32,
                    16'd4, 16'd8, 3'd2, 3'd5);
      issue(enc_dma2d(5'd0), 8'd310, 64'h10C00, 64'd0, 64'd0);
      issue(enc_dmawait(3'd4, 5'd0), 8'd311, 64'd0, 64'd0, 64'd0);
      issue(enc_dma2d(5'd0), 8'd312, 64'h10C40, 64'd0, 64'd0);
      issue(enc_dmawait(3'd5, 5'd0), 8'd313, 64'd0, 64'd0, 64'd0);
      wait_idle(4000);
      // Kill the speculative consumer as soon as it claims panel 0.
      issue(enc_mmacc_tile(5'd4, 3'd2, 1'b1, 1'b1, 1'b0),
            8'd314, 64'd0, 64'd8);
      guard = 0;
      while ((dut.i_backend.mx_feed_panel_state[0] != 3'd3) && (guard < 200)) begin
        @(negedge clk); guard++;
      end
      check("T24 the consumer claimed panel 0 before the redirect",
            dut.i_backend.mx_feed_panel_state[0] == 3'd3);
      tb_flush = 1'b1;
      @(negedge clk);
      tb_flush = 1'b0;
      wait_idle(2000);
      repeat (2) @(negedge clk);
      killed_ready = (dut.i_backend.mx_feed_panel_state[0] == 3'd2) &&
                     (dut.i_backend.mx_feed_panel_state[2] == 3'd2) &&
                     (dut.i_backend.mx_feed_commits == cm0 + 2) &&
                     (fault_cnt == fc0);
      check("T24 a killed speculative consumer returns the panel to READY", killed_ready);
      // Replay the same instruction using the preserved panel without any new DMA.
      issue(enc_mmacc_tile(5'd4, 3'd2, 1'b1, 1'b1, 1'b0),
            8'd315, 64'd0, 64'd8);
      wait_idle(40000);
      repeat (3) @(negedge clk);
      check("T24 replay claims and consumes the original panel pair",
            (fault_cnt == fc0) &&
            (dut.i_backend.mx_feed_commits == cm0 + 2) &&
            (dut.i_backend.mx_feed_panel_state[0] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd0));
    end

    // --------------------------- T25 sixteen resident store=0 K-blocks and metrics
    // C = sum_{i=0..15} A_i B_i, all passes keeping the accumulator resident (load=1 only on the
    // first acquire, store=0 throughout), with the panel pair ping-ponging between panel 0 and
    // panel 1 and each pair refilled by DMA. The final drain is vmread -> RVV add -> vst32.
    begin
      logic [63:0] vt32, gotv;
      int unsigned fc0, i, p, pass_count;
      int unsigned t0, total_cycles, fedp0, fedp_delta, reload0, reload_delta;
      int unsigned cyc0, block_cycles, stalls0, stalls_delta, dbytes0, dbytes_delta, ov0;
      int unsigned db_exp, db_pack, macs;
      bit ok, panels_ok;
      logic [31:0] dstA, dstB, descA, descB;
      logic [31:0] idA, idWa, idB, idWb, idM;
      vt32 = 64'h0000_0000_0000_0010;
      fc0 = fault_cnt;
      // Build descriptors for panel 0 and panel 1 from the T17 source panels.
      for (i = 0; i < 2; i++) begin
        dstA = 32'h40000000 + (i ? 32'h400 : 32'h0);
        dstB = 32'h40000800 + (i ? 32'h400 : 32'h0);
        descA = 32'h10700 + 32'(i * 128);
        descB = descA + 32'h40;
        make_desc_dma(descA, 64'h10000, 64'(dstA), 64'd64, 64'd32,
                      16'd4, 16'd8, 3'd2, 3'd1);
        make_desc_dma(descB, 64'h10100, 64'(dstB), 64'd64, 64'd32,
                      16'd4, 16'd8, 3'd2, 3'd2);
      end
      t0      = cyc;
      fedp0   = dut.i_backend.mxu_fedp_sink;
      reload0 = dut.i_backend.mxu_reload_sink;
      cyc0    = dut.i_backend.mxu_cycles_sink;
      stalls0 = dut.i_backend.mx_feed_stalls;
      dbytes0 = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes;
      ov0     = dma_mxu_overlap_q;
      panels_ok = 1'b1;
      for (i = 0; i < 16; i++) begin
        p = i & 1;
        descA = 32'h10700 + 32'(p * 128);
        descB = descA + 32'h40;
        idA = 32'd64 + 32'(i*4);
        idWa= idA + 1; idB = idA + 2; idWb = idA + 3; idM = idA + 4;
        issue(enc_dma2d(5'd0), 8'(idA), 64'(descA), 64'd0, 64'h0);
        issue(enc_dmawait(3'd1, 5'd0), 8'(idWa), 64'd0, 64'd0, 64'h0);
        wait_idle(4000);
        issue(enc_dma2d(5'd0), 8'(idB), 64'(descB), 64'd0, 64'h0);
        issue(enc_dmawait(3'd2, 5'd0), 8'(idWb), 64'd0, 64'd0, 64'h0);
        wait_idle(4000);
        if ((dut.i_backend.mx_feed_panel_state[p ? 1 : 0] != 3'd2) ||
            (dut.i_backend.mx_feed_panel_state[p ? 3 : 2] != 3'd2))
          panels_ok = 1'b0;
        issue(enc_mmacc_tile(5'd4, 3'd5, 1'b0, (i == 0), 1'(p)),
              8'(idM), 64'd0, 64'd8);
        wait_idle(40000);
      end
      repeat (3) @(negedge clk);
      check("T25 every K-block's panel pair was READY before its vmmacc", panels_ok);
      check("T25 sixteen resident passes raised no fault", fault_cnt == fc0);
      check("T25 the final panel pair was released",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[1] == 3'd0) &&
            (dut.i_backend.mx_feed_panel_state[3] == 3'd0));
      fedp_delta   = dut.i_backend.mxu_fedp_sink - fedp0;
      reload_delta = dut.i_backend.mxu_reload_sink - reload0;
      block_cycles = dut.i_backend.mxu_cycles_sink - cyc0;
      stalls_delta = dut.i_backend.mx_feed_stalls - stalls0;
      dbytes_delta = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes - dbytes0;
      check("T25 16 x k=4 FEDP-active cycles were exactly 64", fedp_delta == 64);
      check("T25 resident sequence did not auto-reload after the first acquire",
            reload_delta == 0);
      check("T25 DMA useful bytes are four rows per panel for 16 blocks",
            dbytes_delta == 16 * 2 * 4 * 32);

      // Epilogue on the accumulator left resident by the last K-block.
      for (int unsigned j = 0; j < 16; j++)
        poke64(32'h13800 + j*8, {32'd5, 32'd5});
      issue(enc_vld32(5'd20, 5'd0), 8'd80, 64'h13800, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd5, 1'b0),
            8'd81, 64'd0, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd5, 1'b1),
            8'd82, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
            8'd83, 64'd0, 64'd32, vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
            8'd84, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      issue(enc_vst32(5'd23, 5'd0), 8'd85, 64'h13900, 64'd32, vt32);
      issue(enc_vst32(5'd24, 5'd0), 8'd86, 64'h13A00, 64'd32, vt32);
      wait_idle(40000);
      ok = 1'b1;
      for (int unsigned m = 0; m < 8; m++)
        for (int unsigned c = 0; c < 8; c++) begin
          int unsigned addr;
          addr = (m < 4 ? 32'h13900 : 32'h13A00) + (((m % 4) * 8 + c) * 4);
          pk32(addr, gotv);
          if (gotv[31:0] !== 32'(16 * mx_c_mat[m][c] + 5)) begin
            ok = 1'b0;
            if ((m < 2) && (c < 2))
              $display("  T25 C[%0d][%0d] got %h want %h", m, c, gotv[31:0],
                       32'(16 * mx_c_mat[m][c] + 5));
          end
        end
      check("T25 16-block accumulated result matches the reference", ok);
      total_cycles = cyc - t0;
      macs = 16 * 8 * 8 * 4;      // effective INT8 MACs (one live byte per word)
      $display("  T25 16 K-blocks: %0d total cycles, %0d block cycles, FEDP active %0d, reload %0d, overlap %0d, feed_stall %0d, DMA bytes %0d, effective MAC/cycle %0d.%02d",
               total_cycles, block_cycles, fedp_delta, reload_delta,
               dma_mxu_overlap_q - ov0, stalls_delta, dbytes_delta,
               macs / total_cycles, (macs * 100 / total_cycles) % 100);
    end

    // ------------------------------------------ T26 packed INT8 vs expanded INT8 differential
    // The same INT8 A/B panel data in two formats: the expanded format with one live byte per
    // 32-bit word (T17 path) and the packed byte stream in the +0x1000 panel window, which the
    // feed expands into the same internal 32-bit operand store interface. The packed DMA moves
    // a quarter of the bytes; both GEMMs must produce the same 64 words.
    begin
      logic [63:0] vt32, gotv;
      int unsigned fc0, commits0, aborts0, db0, db_exp, db_pack;
      bit ok, ok_data;
      logic [31:0] idbase;
      vt32 = 64'h0000_0000_0000_0010;
      fc0 = fault_cnt;
      commits0 = dut.i_backend.mx_feed_commits;
      aborts0  = dut.i_backend.mx_feed_aborts;
      idbase = 32'd120;
      // Expanded reference: panels at their expanded window, T17 source rows.
      make_desc_dma(32'h10980, 64'h10000, 64'h40000000, 64'd64, 64'd32,
                    16'd4, 16'd8, 3'd2, 3'd4);
      make_desc_dma(32'h109C0, 64'h10100, 64'h40000800, 64'd64, 64'd32,
                    16'd4, 16'd8, 3'd2, 3'd5);
      db0 = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes;
      issue(enc_dma2d(5'd0), 8'(idbase), 64'h10980, 64'd0, 64'h0);
      issue(enc_dmawait(3'd4, 5'd0), 8'(idbase+1), 64'd0, 64'd0, 64'h0);
      issue(enc_dma2d(5'd0), 8'(idbase+2), 64'h109C0, 64'd0, 64'h0);
      issue(enc_dmawait(3'd5, 5'd0), 8'(idbase+3), 64'd0, 64'd0, 64'h0);
      wait_idle(4000);
      db_exp = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes - db0;
      issue(enc_mmacc_tile(5'd4, 3'd6, 1'b1, 1'b1, 1'b0),
            8'(idbase+4), 64'd0, 64'd8);
      wait_idle(40000);
      repeat (3) @(negedge clk);
      check("T26 expanded panel GEMM completed without fault", fault_cnt == fc0);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd6, 1'b0),
            8'(idbase+5), 64'd0, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd6, 1'b1),
            8'(idbase+6), 64'd0, 64'd32, vt32);
      wait_idle(40000);
      issue(enc_vst32(5'd21, 5'd0), 8'(idbase+7), 64'h14000, 64'd32, vt32);
      issue(enc_vst32(5'd22, 5'd0), 8'(idbase+8), 64'h14100, 64'd32, vt32);
      wait_idle(40000);

      // Pack the same matrices into the +0x1000 window: four contiguous rows of eight bytes
      // (step s, row/element m) per operand.
      for (int unsigned s = 0; s < 4; s++) begin
        logic [63:0] aw, bw;
        aw = '0; bw = '0;
        for (int unsigned m = 0; m < 8; m++) begin
          aw[m*8 +: 8] = 8'(mx_a_mat[m][s]);
          bw[m*8 +: 8] = 8'(mx_b_mat[s][m]);
        end
        poke64(32'h20000 + s*8, aw);
        poke64(32'h20200 + s*8, bw);
      end
      make_desc_dma(32'h10A00, 64'h20000, 64'h40001000, 64'd0, 64'd0,
                    16'd1, 16'd32, 3'd0, 3'd4);
      make_desc_dma(32'h10A40, 64'h20200, 64'h40001800, 64'd0, 64'd0,
                    16'd1, 16'd32, 3'd0, 3'd5);
      db0 = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes;
      issue(enc_dma2d(5'd0), 8'(idbase+10), 64'h10A00, 64'd0, 64'h0);
      issue(enc_dmawait(3'd4, 5'd0), 8'(idbase+11), 64'd0, 64'd0, 64'h0);
      issue(enc_dma2d(5'd0), 8'(idbase+12), 64'h10A40, 64'd0, 64'h0);
      issue(enc_dmawait(3'd5, 5'd0), 8'(idbase+13), 64'd0, 64'd0, 64'h0);
      wait_idle(4000);
      db_pack = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes - db0;
      check("T26 packed panels are READY after DMA",
            (dut.i_backend.mx_feed_panel_state[0] == 3'd2) &&
            (dut.i_backend.mx_feed_panel_state[2] == 3'd2) &&
            (dut.i_backend.mx_feed_commits == commits0 + 4) &&
            (dut.i_backend.mx_feed_aborts == aborts0));
      issue(enc_mmacc_tile(5'd4, 3'd7, 1'b1, 1'b1, 1'b0),
            8'(idbase+14), 64'd0, 64'd8);
      wait_idle(40000);
      repeat (3) @(negedge clk);
      check("T26 packed panel GEMM completed without fault", fault_cnt == fc0);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd23, 3'd7, 1'b0),
            8'(idbase+15), 64'd0, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd24, 3'd7, 1'b1),
            8'(idbase+16), 64'd0, 64'd32, vt32);
      wait_idle(40000);
      issue(enc_vst32(5'd23, 5'd0), 8'(idbase+17), 64'h14200, 64'd32, vt32);
      issue(enc_vst32(5'd24, 5'd0), 8'(idbase+18), 64'h14300, 64'd32, vt32);
      wait_idle(40000);

      ok = 1'b1;
      ok_data = 1'b1;
      for (int unsigned m = 0; m < 8; m++)
        for (int unsigned c = 0; c < 8; c++) begin
          int unsigned a_exp, a_pack;
          logic [63:0] wexp, wpack;
          a_exp  = (m < 4 ? 32'h14000 : 32'h14100) + (((m % 4) * 8 + c) * 4);
          a_pack = (m < 4 ? 32'h14200 : 32'h14300) + (((m % 4) * 8 + c) * 4);
          pk32(a_exp, wexp);
          pk32(a_pack, wpack);
          if (wpack[31:0] !== 32'(mx_c_mat[m][c])) ok_data = 1'b0;
          if ((wexp[31:0] !== wpack[31:0]) ||
              (wexp[31:0] !== 32'(mx_c_mat[m][c]))) ok = 1'b0;
        end
      check("T26 packed INT8 GEMM matches the expanded result", ok_data);
      check("T26 expanded and packed outputs agree with the reference", ok);
      check("T26 packed delivery transferred 4x fewer DMA bytes",
            (db_exp == 256) && (db_pack == 64));
      $display("  T26 operand DMA bytes: expanded %0d, packed %0d", db_exp, db_pack);
    end

    // --------------------------- T27 steady A/B ping-pong overlap (T_block = max(T_DMA,T_compute))
    // Sixteen store=0 resident K-blocks with panel 0/1 ping-pong. The program order is:
    //   DMA A(i+1); DMA B(i+1); VMMACC(i); DMA.WAIT B(i+1); FENCE.V
    // so the current vmmacc computes while the next panel's A copy runs; B(i+1) launches as soon
    // as the engine is free and the wait/fence makes the next block's panel READY before its
    // vmmacc can dispatch. Explicit panel bit selects i%2. The measured done-to-done interval is
    // T_DMA(pair), with compute hidden underneath it.
    begin
      logic [63:0] vt32, gotv;
      int unsigned fc0, i, p, nextp, d0, t0;
      int unsigned fedp0, reload0, cyc0, stalls0, dbytes0, ov0, db0;
      int unsigned dma_busy0, mxu_busy0;
      int unsigned fedp_delta, reload_delta, block_cycles, stalls_delta, dbytes_delta;
      int unsigned ov_delta, dma_busy_delta, mxu_busy_delta, wall_cycles;
      int unsigned steady_interval;
      bit ok;
      logic [31:0] descA0, descB0, descA1, descB1, descA, descB;
      vt32 = 64'h0000_0000_0000_0010;
      fc0 = fault_cnt;
      descA0 = 32'h10D00; descB0 = 32'h10D40;
      descA1 = 32'h10D80; descB1 = 32'h10DC0;
      make_desc_dma(descA0, 64'h10000, 64'h40000000, 32'd64, 32'd32,
                    16'd4, 16'd8, 3'd2, 3'd0);
      make_desc_dma(descB0, 64'h10100, 64'h40000800, 32'd64, 32'd32,
                    16'd4, 16'd8, 3'd2, 3'd1);
      make_desc_dma(descA1, 64'h10000, 64'h40000400, 32'd64, 32'd32,
                    16'd4, 16'd8, 3'd2, 3'd0);
      make_desc_dma(descB1, 64'h10100, 64'h40000C00, 32'd64, 32'd32,
                    16'd4, 16'd8, 3'd2, 3'd1);
      // Clear accumulator 1 so the 16-block sum is exact and independent of earlier tests.
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd1, 1'b0),
            8'd10, 64'd0, 64'd32, vt32);
      wait_idle(4000);
      repeat (3) @(negedge clk);
      d0 = mxu_done_seq_q;
      t0 = cyc;
      fedp0 = dut.i_backend.mxu_fedp_sink;
      reload0 = dut.i_backend.mxu_reload_sink;
      cyc0 = dut.i_backend.mxu_cycles_sink;
      stalls0 = dut.i_backend.mx_feed_stalls;
      dbytes0 = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes;
      ov0 = dma_mxu_overlap_q;
      // Global busy-cycle monitors (separate from MXU block perf counters).
      dma_busy0 = dma_busy_cycles_q;
      mxu_busy0 = mxu_busy_cycles_q;
      // Initial panel 0 acquire.
      issue(enc_dma2d(5'd0), 8'd11, 64'(descA0), 64'd0, 64'h0);
      issue(enc_dma2d(5'd0), 8'd12, 64'(descB0), 64'd0, 64'h0);
      issue(enc_dmawait(3'd0, 5'd0), 8'd13, 64'd0, 64'd0, 64'h0);
      issue(enc_dmawait(3'd1, 5'd0), 8'd14, 64'd0, 64'd0, 64'h0);
      issue(enc_fence(), 8'd15, 64'd0, 64'd0, 64'h0);
      for (i = 0; i < 16; i++) begin
        p = i & 1;
        if (i < 15) begin
          nextp = (i + 1) & 1;
          descA = (nextp != 0) ? descA1 : descA0;
          descB = (nextp != 0) ? descB1 : descB0;
          issue(enc_dma2d(5'd0), 8'(20 + i*6), 64'(descA), 64'd0, 64'h0);
          issue(enc_dma2d(5'd0), 8'(21 + i*6), 64'(descB), 64'd0, 64'h0);
        end
        issue(enc_mmacc_tile(5'd4, 3'd1, 1'b0, (i == 0), 1'(p)),
              8'(22 + i*6), 64'd0, 64'd8);
        if (i < 15) begin
          issue(enc_dmawait(3'd0, 5'd0), 8'(23 + i*6), 64'd0, 64'd0, 64'd0);
          issue(enc_dmawait(3'd1, 5'd0), 8'(24 + i*6), 64'd0, 64'd0, 64'd0);
          issue(enc_fence(), 8'(25 + i*6), 64'd0, 64'd0, 64'h0);
        end
      end
      wait_idle(200000);
      repeat (3) @(negedge clk);
      check("T27 sixteen ping-pong resident blocks raised no fault", fault_cnt == fc0);
      check("T27 sixteen explicit-panel vmmaccs completed",
            (mxu_done_seq_q >= d0 + 16));
      fedp_delta = dut.i_backend.mxu_fedp_sink - fedp0;
      reload_delta = dut.i_backend.mxu_reload_sink - reload0;
      block_cycles = dut.i_backend.mxu_cycles_sink - cyc0;
      stalls_delta = dut.i_backend.mx_feed_stalls - stalls0;
      dbytes_delta = dut.i_backend.gen_reserved[5].gen_dma.dma_bytes - dbytes0;
      ov_delta = dma_mxu_overlap_q - ov0;
      dma_busy_delta = dma_busy_cycles_q - dma_busy0;
      mxu_busy_delta = mxu_busy_cycles_q - mxu_busy0;
      wall_cycles = cyc - t0;
      check("T27 FEDP active cycles are 16 x k=4", fedp_delta == 64);
      check("T27 resident ping-pong caused no auto-reload", reload_delta == 0);
      check("T27 ping-pong overlapped DMA with MXU", ov_delta > 0);
      steady_interval = (mxu_done_cyc_q[d0 + 15] - mxu_done_cyc_q[d0 + 2]) / 13;
      // Final drain through RVV and store.
      for (int unsigned j = 0; j < 16; j++)
        poke64(32'h14400 + j*8, {32'd5, 32'd5});
      issue(enc_vld32(5'd20, 5'd0), 8'd120, 64'h14400, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd1, 1'b0),
            8'd121, 64'd0, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd1, 1'b1),
            8'd122, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
            8'd123, 64'd0, 64'd32, vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
            8'd124, 64'd0, 64'd32, vt32);
      wait_idle(40000);
      issue(enc_vst32(5'd23, 5'd0), 8'd125, 64'h14500, 64'd32, vt32);
      issue(enc_vst32(5'd24, 5'd0), 8'd126, 64'h14600, 64'd32, vt32);
      wait_idle(40000);
      ok = 1'b1;
      for (int unsigned m = 0; m < 8; m++)
        for (int unsigned c = 0; c < 8; c++) begin
          int unsigned addr;
          addr = (m < 4 ? 32'h14500 : 32'h14600) + (((m % 4) * 8 + c) * 4);
          pk32(addr, gotv);
          if (gotv[31:0] !== 32'(16 * mx_c_mat[m][c] + 5)) ok = 1'b0;
        end
      check("T27 steady ping-pong 16-block result matches reference", ok);
      check("T27 overlap covers a meaningful part of MXU busy time",
            (mxu_busy_delta != 0) && (ov_delta * 2 >= mxu_busy_delta));
      $display("  T27 steady ping-pong: wall=%0d cycles, steady=%0d cycles/block, block_cycles=%0d, dma_busy=%0d, mxu_busy=%0d, overlap=%0d (%0d%%), feed_stall=%0d, DMA bytes=%0d, FEDP=%0d",
               wall_cycles, steady_interval, block_cycles, dma_busy_delta, mxu_busy_delta,
               ov_delta, (mxu_busy_delta != 0) ? (ov_delta * 100 / mxu_busy_delta) : 0,
               stalls_delta, dbytes_delta, fedp_delta);
    end

    // --------------------------- T27b sustained ping-pong under random AXI backpressure
    // The same eight-block two-panel schedule with both AXI ports' channel enables randomized
    // independently. No transaction may be lost or duplicated, the panel ping-pong must finish
    // and the final C sum must be exact.
    begin
      logic [63:0] vt32, gotv;
      int unsigned fc0, i, p, nextp, t0, stall0;
      int unsigned ov0, dma_busy0, mxu_busy0;
      bit ok;
      logic [31:0] descA0, descB0, descA1, descB1, descA, descB;
      vt32 = 64'h0000_0000_0000_0010;
      fc0 = fault_cnt;
      descA0 = 32'h10D00; descB0 = 32'h10D40;
      descA1 = 32'h10D80; descB1 = 32'h10DC0;
      // Clear accumulator 2 for an exact eight-block result.
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd2, 1'b0),
            8'd140, 64'd0, 64'd32, vt32);
      wait_idle(4000);
      repeat (3) @(negedge clk);
      t0 = cyc;
      stall0 = bp_stall_q;
      ov0 = dma_mxu_overlap_q;
      dma_busy0 = dma_busy_cycles_q;
      mxu_busy0 = mxu_busy_cycles_q;
      bp_rand_en = 1'b1;
      issue(enc_dma2d(5'd0), 8'd141, 64'(descA0), 64'd0, 64'h0);
      issue(enc_dma2d(5'd0), 8'd142, 64'(descB0), 64'd0, 64'h0);
      issue(enc_dmawait(3'd0, 5'd0), 8'd143, 64'd0, 64'd0, 64'h0);
      issue(enc_dmawait(3'd1, 5'd0), 8'd144, 64'd0, 64'd0, 64'h0);
      issue(enc_fence(), 8'd145, 64'd0, 64'd0, 64'h0);
      for (i = 0; i < 8; i++) begin
        p = i & 1;
        if (i < 7) begin
          nextp = (i + 1) & 1;
          descA = (nextp != 0) ? descA1 : descA0;
          descB = (nextp != 0) ? descB1 : descB0;
          issue(enc_dma2d(5'd0), 8'(150 + i*6), 64'(descA), 64'd0, 64'h0);
          issue(enc_dma2d(5'd0), 8'(151 + i*6), 64'(descB), 64'd0, 64'h0);
        end
        issue(enc_mmacc_tile(5'd4, 3'd2, 1'b0, (i == 0), 1'(p)),
              8'(152 + i*6), 64'd0, 64'd8);
        if (i < 7) begin
          issue(enc_dmawait(3'd0, 5'd0), 8'(153 + i*6), 64'd0, 64'd0, 64'h0);
          issue(enc_dmawait(3'd1, 5'd0), 8'(154 + i*6), 64'd0, 64'd0, 64'h0);
          issue(enc_fence(), 8'(155 + i*6), 64'd0, 64'd0, 64'h0);
        end
      end
      wait_idle(300000);
      repeat (5) @(negedge clk);
      check("T27 random-backpressure ping-pong raised no fault", fault_cnt == fc0);
      // Epilogue while backpressure is still on.
      for (int unsigned j = 0; j < 16; j++)
        poke64(32'h14700 + j*8, {32'd5, 32'd5});
      issue(enc_vld32(5'd20, 5'd0), 8'd200, 64'h14700, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd21, 3'd2, 1'b0),
            8'd201, 64'd0, 64'd32, vt32);
      issue(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd22, 3'd2, 1'b1),
            8'd202, 64'd0, 64'd32, vt32);
      wait_idle(80000);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd23, 5'd21, 5'd20),
            8'd203, 64'd0, 64'd32, vt32);
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd24, 5'd22, 5'd20),
            8'd204, 64'd0, 64'd32, vt32);
      wait_idle(80000);
      issue(enc_vst32(5'd23, 5'd0), 8'd205, 64'h14800, 64'd32, vt32);
      issue(enc_vst32(5'd24, 5'd0), 8'd206, 64'h14900, 64'd32, vt32);
      wait_idle(80000);
      repeat (5) @(negedge clk);
      bp_rand_en = 1'b0;
      repeat (3) @(negedge clk);
      ok = 1'b1;
      for (int unsigned m = 0; m < 8; m++)
        for (int unsigned c = 0; c < 8; c++) begin
          int unsigned addr;
          addr = (m < 4 ? 32'h14800 : 32'h14900) + (((m % 4) * 8 + c) * 4);
          pk32(addr, gotv);
          if (gotv[31:0] !== 32'(8 * mx_c_mat[m][c] + 5)) ok = 1'b0;
        end
      check("T27 random AXI backpressure did not corrupt the 8-block result", ok);
      check("T27 backpressure actually blocked at least one channel cycle",
            bp_stall_q > stall0);
      $display("  T27 random BP: wall=%0d cycles, stall=%0d, overlap=%0d, dma_busy=%0d, mxu_busy=%0d",
               cyc - t0, bp_stall_q - stall0, dma_mxu_overlap_q - ov0,
               dma_busy_cycles_q - dma_busy0, mxu_busy_cycles_q - mxu_busy0);
    end


    // ------------------------------------------------------ T33 SFU end-to-end (SEW 32)
    // Load a 256-element FP32 vector through the real HBLSU, run vsfu.exp2 through
    // FU_SFU, and store the result through the real drain.  This exercises the
    // per-lane readiness query on the source, the shared coefficient ROM, the
    // dedicated SFU write port, and the store's drain path back to memory.
    begin
      localparam logic [63:0] VT32 = 64'h0000_0000_0000_0010; // SEW=32, LMUL=1, vta=0
      int unsigned fc0;
      logic ok;
      logic [63:0] got32;
      int signed xx;
      real apx, refv, err, bound;
      logic [31:0] rbits;
      fc0 = fault_cnt;
      for (int unsigned j = 0; j < 128; j++) begin
        logic [31:0] lo, hi;
        int e0, e1;
        e0 = int'(j*2) % 9 - 4;
        e1 = int'(j*2 + 1) % 9 - 4;
        lo = sxrv_pkg::sxrv_real_to_f32(real'(e0));
        hi = sxrv_pkg::sxrv_real_to_f32(real'(e1));
        poke64(32'h20000 + j*8, {hi, lo});
        poke64(32'h21000 + j*8, 64'hDEAD_BEEF_DEAD_BEEF);
      end
      issue(enc_vld32(5'd1, 5'd0), 8'd200, 64'h20000, 64'd256, VT32);
      issue(enc_vsfu(6'd1, 1'b1, 5'd2, 5'd1), 8'd201, 64'd0, 64'd256, VT32);
      issue(enc_vst32(5'd2, 5'd0), 8'd202, 64'h21000, 64'd256, VT32);
      wait_idle(60000);
      repeat (4) @(negedge clk);
      check("T33 SFU exp2 full-vector load/execute/store raised no fault", fault_cnt == fc0);
      ok = 1'b1;
      for (int unsigned i = 0; i < 256; i++) begin
        pk32(32'h21000 + i*4, got32);
        xx  = int'(i % 9) - 4;
        rbits = {1'b0, 8'(127 + xx), 23'h0};
        apx = sxrv_pkg::sxrv_f32_to_real(got32[31:0]);
        refv = sxrv_pkg::sxrv_f32_to_real(rbits);
        err = (apx > refv) ? (apx - refv) : (refv - apx);
        bound = refv / 4096.0 + 1.0 / 32768.0;
        if (!(err <= bound)) begin
          ok = 1'b0;
          if (errors < 8) $display("  T33 elem %0d got %08h ref %08h err %g bound %g",
                                   i, got32[31:0], rbits, err, bound);
        end
      end
      check("T33 SFU exp2 256 elements meet the P=12/A=15 bound", ok);

      // Partial vl with tail-undisturbed: old vd (v2) must be preserved for elements
      // at/above vl across all lanes; below vl RCP of a power of two is exact.
      for (int unsigned j = 0; j < 128; j++) begin
        logic [31:0] a0, a1, s0, s1;
        int ee0, ee1;
        ee0 = int'(j*2) % 8 - 4;
        ee1 = int'(j*2 + 1) % 8 - 4;
        a0 = {1'b0, 8'(127 + ee0), 23'h0};
        a1 = {1'b0, 8'(127 + ee1), 23'h0};
        s0 = 32'hA500_0000 + 32'(j*2);
        s1 = 32'h5A00_0000 + 32'(j*2 + 1);
        poke64(32'h22000 + j*8, {a1, a0});
        poke64(32'h23000 + j*8, {s1, s0});
        poke64(32'h24000 + j*8, 64'h1111_2222_3333_4444);
      end
      issue(enc_vld32(5'd2, 5'd0), 8'd203, 64'h23000, 64'd256, VT32);
      issue(enc_vld32(5'd1, 5'd0), 8'd204, 64'h22000, 64'd256, VT32);
      issue(enc_vsfu(6'd3, 1'b1, 5'd2, 5'd1), 8'd205, 64'd0, 64'd37, VT32);
      issue(enc_vst32(5'd2, 5'd0), 8'd206, 64'h24000, 64'd256, VT32);
      wait_idle(60000);
      repeat (4) @(negedge clk);
      ok = 1'b1;
      for (int unsigned i = 0; i < 256; i++) begin
        logic [31:0] want32;
        int ee;
        ee = int'(i % 8) - 4;
        if (i < 37)
          want32 = {1'b0, 8'(127 - ee), 23'h0};
        else
          want32 = ((i & 1) == 0) ? (32'hA500_0000 + 32'(i))
                                   : (32'h5A00_0000 + 32'(i));
        pk32(32'h24000 + i*4, got32);
        if (got32[31:0] !== want32) begin
          ok = 1'b0;
          if (errors < 8) $display("  T33 tail elem %0d got %08h want %08h", i, got32[31:0], want32);
        end
      end
      check("T33 SFU RCP partial vl with vta=0 merges the old vd tail across lanes", ok);
    end

    // ------------------------------------------------ T33b illegal VSFU encodings
    begin
      int unsigned fc0, fc1;
      logic [31:0] bad_instr;
      // Unsupported/reserved sub-op: funct6 = 14 (sin=5 now implemented).
      bad_instr = enc_vsfu(6'd14, 1'b1, 5'd2, 5'd1);
      fc0 = fault_cnt;
      issue(bad_instr, 8'd210, 64'd0, 64'd256, 64'h10);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      check("T33b unsupported vsfu sub-op faults precisely",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad_instr));
      // Masked FP8 conversions are legal now, but their destination may not
      // overlap the mask register v0; that overlap is a precise fault.
      bad_instr = enc_fp8cvt(sxrv_pkg::F6_VF8CVTW_F32, 1'b0, 5'd0, 5'd2);
      fc0 = fault_cnt;
      issue(bad_instr, 8'd211, 64'd0, 64'd256, 64'h10);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      check("T33b masked conversion to v0 faults precisely",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad_instr));
      // SEW = 64 (vta = 0 means bit6=0, vill clear).
      bad_instr = enc_vsfu(6'd1, 1'b1, 5'd2, 5'd1);
      fc0 = fault_cnt;
      issue(bad_instr, 8'd212, 64'd0, 64'd128, 64'h00);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      check("T33b SEW=64 vsfu faults precisely",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad_instr));
      // LMUL = 2 conversion (custom-2 funct3=001) with a misaligned
      // destination group (vd=5 needs alignment to two registers): illegal
      // register-group encodings still fault precisely now that legal LMUL>1
      // conversions execute.
      bad_instr = enc_fp8cvt(sxrv_pkg::F6_VF8CVTW_F32, 1'b1, 5'd5, 5'd2);
      fc0 = fault_cnt;
      issue(bad_instr, 8'd213, 64'd0, 64'd256, 64'h11);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      check("T33b misaligned LMUL2 conversion group faults precisely",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad_instr));
      // A legal vl=0 operation retires without writing and without fault.
      fc1 = fault_cnt;
      issue(enc_vsfu(6'd1, 1'b1, 5'd2, 5'd1), 8'd214, 64'd0, 64'd0, 64'h50);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      check("T33b legal vsfu with vl=0 completes without fault", fault_cnt == fc1);
    end

    // --------------------------------- T34 VFU/SFU overlap and SFU-to-VFU chain
    begin
      localparam logic [63:0] VT32 = 64'h0000_0000_0000_0010;
      localparam logic [63:0] VT32_VTA1 = 64'h0000_0000_0000_0050;
      int unsigned fc0, ov0;
      logic ok;
      logic [63:0] got32;
      real apx, refv, err, bound;
      // Source vectors: integer A/B for vadd, FP32 for exp2, zero for vor.
      for (int unsigned j = 0; j < 128; j++) begin
        int e0, e1;
        logic [31:0] f0, f1;
        e0 = int'(j*2) % 8 - 4;
        e1 = int'(j*2 + 1) % 8 - 4;
        f0 = sxrv_pkg::sxrv_real_to_f32(real'(e0));
        f1 = sxrv_pkg::sxrv_real_to_f32(real'(e1));
        poke64(32'h25000 + j*8, {32'(32'h200 + 32'(j*2+1)), 32'(32'h200 + 32'(j*2))});
        poke64(32'h25800 + j*8, {f1, f0});
        poke64(32'h26000 + j*8, 64'h0);
        poke64(32'h26800 + j*8, 64'h2222_3333_4444_5555);
        poke64(32'h27000 + j*8, 64'h2222_3333_4444_5555);
      end
      fc0 = fault_cnt;
      ov0 = sfu_vfu_overlap_q;
      issue(enc_vld32(5'd1, 5'd0), 8'd220, 64'h20000, 64'd256, VT32);
      issue(enc_vld32(5'd2, 5'd0), 8'd221, 64'h25000, 64'd256, VT32);
      issue(enc_vld32(5'd5, 5'd0), 8'd222, 64'h25800, 64'd256, VT32);
      issue(enc_vld32(5'd7, 5'd0), 8'd223, 64'h26000, 64'd256, VT32);
      wait_idle(10000);
      // Independent VFU add and SFU exp2 back-to-back. Both paths overlap them now:
      // Path B shares the lane ports per cycle and Path A arbitrates the FP macro per
      // cycle (the VFU add is an integer operation, the SFU exp2 uses the macro).
      push(enc_opv(sxrv_pkg::F6_VADD, 3'b111, 5'd3, 5'd1, 5'd2),
           8'd224, 64'd0, 64'd256, VT32);
      push(enc_vsfu(6'd1, 1'b1, 5'd4, 5'd5),
           8'd225, 64'd0, 64'd256, VT32);
      push_end();
      wait_idle(60000);
      repeat (4) @(negedge clk);
      if (SFU_MODE_MICRO)
        check("T34 path A overlaps VFU and SFU on independent registers",
              (sfu_vfu_overlap_q > ov0) && (fault_cnt == fc0));
      else
        check("T34 path B overlaps VFU and SFU on independent registers",
              (sfu_vfu_overlap_q > ov0) && (fault_cnt == fc0));
      // Consumer chain: VFU OR with zero consumes the SFU result before it is stored.
      issue(enc_opv(sxrv_pkg::F6_VOR, 3'b111, 5'd6, 5'd4, 5'd7),
            8'd226, 64'd0, 64'd256, VT32);
      issue(enc_vst32(5'd3, 5'd0), 8'd227, 64'h26800, 64'd256, VT32);
      issue(enc_vst32(5'd6, 5'd0), 8'd228, 64'h27000, 64'd256, VT32);
      wait_idle(60000);
      repeat (4) @(negedge clk);
      ok = 1'b1;
      for (int unsigned i = 0; i < 256; i++) begin
        logic [31:0] a_bits, b_bits, want_add;
        pk32(32'h26800 + i*4, got32);
        begin
          int e9;
          e9 = int'(i % 9) - 4;
          a_bits = sxrv_pkg::sxrv_real_to_f32(real'(e9));
          b_bits = 32'h200 + 32'(i);
          want_add = a_bits + b_bits;
        end
        if (got32[31:0] !== want_add) ok = 1'b0;
        pk32(32'h27000 + i*4, got32);
        // The OR with zero preserves the SFU exp2 result; compare against the bound.
        begin
          real g, r;
          int e;
          e = int'(i % 8) - 4;
          g = sxrv_pkg::sxrv_f32_to_real(got32[31:0]);
          r = sxrv_pkg::sxrv_f32_to_real({1'b0, 8'(127 + e), 23'h0});
          err = (g > r) ? (g - r) : (r - g);
          if (!(err <= r / 4096.0 + 1.0 / 32768.0)) ok = 1'b0;
        end
      end
      check("T33/T34 VFU add result and SFU-to-VFU chained copy are correct", ok);
    end

    // ------------------------------------------------ T35 SFU kill and recovery
    begin
      localparam logic [63:0] VT32 = 64'h0000_0000_0000_0010;
      int unsigned fc0, kills_before;
      bit was_busy;
      logic ok;
      logic [63:0] got32;
      fc0 = fault_cnt;
      issue(enc_vld32(5'd1, 5'd0), 8'd230, 64'h20000, 64'd256, VT32);
      wait_idle(4000);
      issue(enc_vsfu(6'd0, 1'b1, 5'd2, 5'd1), 8'd231, 64'd0, 64'd256, VT32);
      was_busy = 1'b0;
      for (int unsigned n = 0; n < 600; n++) begin
        @(negedge clk);
        if (dut.i_backend.sfu_busy) begin was_busy = 1'b1; break; end
      end
      kills_before = kill_cycles;
      tb_flush = 1'b1;
      @(negedge clk);
      tb_flush = 1'b0;
      check("T35 SFU operation was in flight when the redirect landed", was_busy);
      check("T35 redirect raised the kill", kill_cycles > kills_before);
      for (int unsigned n = 0; n < 8; n++) @(negedge clk);
      check("T35 SFU is idle eight cycles after the redirect",
            !dut.i_backend.sfu_busy && !dut.i_backend.i_vfu.busy_o);
      wait_idle(1000);
      check("T35 redirect raised no fault and left the queue empty",
            (fault_cnt == fc0) && empty && !busy);
      // Re-run a short SFU op to prove the lanes and readiness survived the kill.
      for (int unsigned j = 0; j < 8; j++) begin
        poke64(32'h28000 + j*8, {32'h3F80_0000, 32'h0000_0000}); // 1.0, 0.0
        poke64(32'h28100 + j*8, 64'h0);
      end
      issue(enc_vld32(5'd1, 5'd0), 8'd232, 64'h28000, 64'd16, VT32);
      issue(enc_vsfu(6'd1, 1'b1, 5'd2, 5'd1), 8'd233, 64'd0, 64'd16, VT32);
      issue(enc_vst32(5'd2, 5'd0), 8'd234, 64'h28100, 64'd16, VT32);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      ok = 1'b1;
      for (int unsigned i = 0; i < 16; i++) begin
        pk32(32'h28100 + i*4, got32);
        if (got32[31:0] !== ((i & 1) ? 32'h4000_0000 : 32'h3F80_0000)) ok = 1'b0;
      end
      check("T35 SFU works correctly on the first operation after a kill", ok && (fault_cnt == fc0));
    end

    // ------------------------------------- T36 SFU activation (SiLU) bound on 256 elements
    begin
      localparam logic [63:0] VT32 = 64'h0000_0000_0000_0010;
      int unsigned fc0;
      logic ok;
      logic [63:0] got32;
      real xv [0:8];
      real rv [0:8];
      int idx;
      // Reference values computed offline in double precision for silu(x)=x/(1+exp(-x)).
      xv[0] = -8.0; rv[0] = -0.00268313461419298;
      xv[1] = -4.0; rv[1] = -0.0719485702227593;
      xv[2] = -2.0; rv[2] = -0.238405844044671;
      xv[3] = -1.0; rv[3] = -0.268941421369995;
      xv[4] =  0.0; rv[4] =  0.0;
      xv[5] =  1.0; rv[5] =  0.731058578630005;
      xv[6] =  2.0; rv[6] =  1.76159415595576;
      xv[7] =  4.0; rv[7] =  3.92805142977724;
      xv[8] =  8.0; rv[8] =  7.99731686538581;
      fc0 = fault_cnt;
      for (int unsigned j = 0; j < 128; j++) begin
        int i0, i1;
        i0 = int'(j*2) % 9;
        i1 = int'(j*2 + 1) % 9;
        poke64(32'h28800 + j*8,
               {sxrv_pkg::sxrv_real_to_f32(xv[i1]), sxrv_pkg::sxrv_real_to_f32(xv[i0])});
        poke64(32'h29000 + j*8, 64'h5555_6666_7777_8888);
      end
      issue(enc_vld32(5'd1, 5'd0), 8'd240, 64'h28800, 64'd256, VT32);
      issue(enc_vsfu(6'd10, 1'b1, 5'd2, 5'd1), 8'd241, 64'd0, 64'd256, VT32);
      issue(enc_vst32(5'd2, 5'd0), 8'd242, 64'h29000, 64'd256, VT32);
      wait_idle(60000);
      repeat (4) @(negedge clk);
      check("T36 SFU silu full vector raised no fault", fault_cnt == fc0);
      ok = 1'b1;
      for (int unsigned i = 0; i < 256; i++) begin
        real apx, err, ab;
        idx = int'(i % 9);
        pk32(32'h29000 + i*4, got32);
        apx = sxrv_pkg::sxrv_f32_to_real(got32[31:0]);
        err = (apx > rv[idx]) ? (apx - rv[idx]) : (rv[idx] - apx);
        ab  = (rv[idx] < 0.0) ? -rv[idx] : rv[idx];
        if (!(err <= ab / 2048.0 + 1.0 / 2048.0)) begin
          ok = 1'b0;
          if (errors < 8) $display("  T36 silu elem %0d x=%g got=%08h ref=%g err=%g",
                                   i, xv[idx], got32[31:0], rv[idx], err);
        end
      end
      check("T36 SFU silu 256 elements meet the P=11/A=11 bound", ok);
    end

    // ------------------- T37 vl=0 no-op preserves the complete destination register
    // A zero-length vsfu (both vta policies, vd==vs2 and vd!=vs2) and a zero-length
    // ordinary OP_VALU must leave the old architectural destination in place, allocate
    // no physical register at any cycle, and let an immediately following store read the
    // old mapping.  The value comparison covers all 256 SEW-32 elements.
    begin
      localparam logic [63:0] VT32     = 64'h0000_0000_0000_0010; // SEW32 vta0
      localparam logic [63:0] VT32_VTA1= 64'h0000_0000_0000_0050; // SEW32 vta1
      logic [7:0] free_base;
      logic ok;
      logic [63:0] got32, want32;
      int unsigned fc0;
      fc0 = fault_cnt;
      for (int unsigned j = 0; j < 128; j++) begin
        logic [31:0] lo, hi, s0, s1;
        // Sentinel destination built from two distinguishable element patterns.
        lo = 32'hC000_0000 + 32'(2*j);
        hi = 32'hC100_0000 + 32'(2*j + 1);
        // Source operands for vadd/vsfu, distinct from the sentinel.
        s0 = sxrv_pkg::sxrv_real_to_f32(real'(int'(2*j) % 9 - 4));
        s1 = sxrv_pkg::sxrv_real_to_f32(real'(int'(2*j + 1) % 9 - 4));
        poke64(32'h2A000 + j*8, {hi, lo});
        poke64(32'h2B000 + j*8, {s1, s0});
        poke64(32'h2C000 + j*8, {32'h5555_0000 + 32'(2*j+1), 32'h5555_0000 + 32'(2*j)});
        poke64(32'h2D000 + j*8, {32'(32'h200 + 32'(2*j+1)), 32'(32'h200 + 32'(2*j))});
      end
      // Prime source registers v9/v10 (vl=256) once before measuring the free list.
      issue(enc_vld32(5'd9, 5'd0), 8'd250, 64'h2B000, 64'd256, VT32);
      issue(enc_vld32(5'd10, 5'd0), 8'd251, 64'h2D000, 64'd256, VT32);
      wait_idle(20000);

      for (int unsigned scenario = 0; scenario < 6; scenario++) begin
        logic [63:0] vt;
        logic [31:0] opword;
        logic [7:0] sid;
        // Use fresh IDs from the free low range (the bench's monitor arrays are 256 deep).
        sid = 8'd160 + 8'(scenario * 4);
        // Load the sentinel into the architectural destination v8.
        issue(enc_vld32(5'd8, 5'd0), sid, 64'h2A000, 64'd256, VT32);
        wait_idle(20000);
        repeat (3) @(negedge clk);
        free_base = free_pr;
        free_min_seen = free_base;
        free_watch_en = 1'b1;
        case (scenario)
          0: begin // SFU exp2, vd!=vs2, vta=1
            vt = VT32_VTA1;
            opword = enc_vsfu(6'd1, 1'b1, 5'd8, 5'd9);
          end
          1: begin // SFU exp2, vd!=vs2, vta=0
            vt = VT32;
            opword = enc_vsfu(6'd1, 1'b1, 5'd8, 5'd9);
          end
          2: begin // SFU rcp, vd==vs2, vta=1
            vt = VT32_VTA1;
            opword = enc_vsfu(6'd3, 1'b1, 5'd8, 5'd8);
          end
          3: begin // ordinary OP_VALU vadd, vta=1
            vt = VT32_VTA1;
            opword = enc_opv(sxrv_pkg::F6_VADD, 3'b000, 5'd8, 5'd9, 5'd10);
          end
          4: begin // ordinary OP_VALU vadd, vta=0
            vt = VT32;
            opword = enc_opv(sxrv_pkg::F6_VADD, 3'b000, 5'd8, 5'd9, 5'd10);
          end
          default: begin // SFU log2, vd==vs2, vta=0
            vt = VT32;
            opword = enc_vsfu(6'd2, 1'b1, 5'd8, 5'd8);
          end
        endcase
        // Push the zero-length operation and an immediately dependent store to the same
        // destination: the store is a real consumer of the old v8 mapping.
        push(opword, sid + 8'd1, 64'd0, 64'd0, vt);
        push(enc_vst32(5'd8, 5'd0), sid + 8'd2, 64'h2C000, 64'd256, VT32);
        push_end();
        wait_idle(40000);
        repeat (4) @(negedge clk);
        free_watch_en = 1'b0;
        check($sformatf("T37 scenario %0d vl=0 no-op takes no physical register", scenario),
              free_min_seen == free_base);
        check($sformatf("T37 scenario %0d vl=0 no-op returned the free list", scenario),
              free_pr == free_base);
        ok = 1'b1;
        for (int unsigned j = 0; j < 128; j++) begin
          got32 = 64'd0;
          // Compare both 32-bit halves of each granule.
          pk32(32'h2C000 + j*8, got32);
          if (got32[31:0] !== (32'hC000_0000 + 32'(2*j))) ok = 1'b0;
          pk32(32'h2C000 + j*8 + 4, got32);
          if (got32[31:0] !== (32'hC100_0000 + 32'(2*j + 1))) ok = 1'b0;
        end
        check($sformatf("T37 scenario %0d vl=0 no-op preserved all 256 destination elements", scenario),
              ok);
      end
      check("T37 zero-length no-op tests raised no fault", fault_cnt == fc0);
    end

    // ------------- T38 SFU path A with the real FP macro: ownership switch, fflags, frm
    // Interleave FP32 VFU operations with a Path A SFU exp2 on independent registers so
    // the backend must hand the shared FP macro back and forth (VFU -> SFU -> VFU).  At
    // RUP the real cvfpu path accepts the non-default rounding mode through the SFU as
    // well as the VFU; the SFU inexact flag reaches the core fflags accumulator.
    begin
      localparam logic [63:0] VT32 = 64'h0000_0000_0000_0010;
      int unsigned fc0, ov0;
      logic ok;
      logic [63:0] got32;
      real apx, refv, err, bound;
      fc0 = fault_cnt;
      ov0 = sfu_vfu_overlap_q;
      for (int unsigned j = 0; j < 128; j++) begin
        poke64(32'h30000 + j*8, {32'h3F80_0000, 32'h3F80_0000}); // 1.0
        poke64(32'h31000 + j*8, {32'h3F00_0000, 32'h3F00_0000}); // 0.5
        poke64(32'h32000 + j*8, {32'h3F00_0000, 32'h3F00_0000}); // 0.5 (exp2 input)
        poke64(32'h33000 + j*8, 64'h0);
        poke64(32'h34000 + j*8, 64'h0);
        poke64(32'h35000 + j*8, 64'h0);
      end
      @(negedge clk);
      fflags_clear = 1'b1;
      @(negedge clk);
      fflags_clear = 1'b0;
      repeat (2) @(negedge clk);
      check("T38 fflags clear before SFU sequence", fflags == 5'b0);
      issue(enc_vld32(5'd1, 5'd0), 8'd243, 64'h30000, 64'd256, VT32);
      issue(enc_vld32(5'd2, 5'd0), 8'd244, 64'h31000, 64'd256, VT32);
      issue(enc_vld32(5'd3, 5'd0), 8'd245, 64'h32000, 64'd256, VT32);
      wait_idle(20000);
      repeat (3) @(negedge clk);
      fc0 = fault_cnt;
      ov0 = sfu_vfu_overlap_q;
`ifdef SXRV_USE_CVFPU
      frm = sxrv_pkg::FRM_RUP;
`endif
      push(enc_opv_fp(sxrv_pkg::F6_VFADD, 5'd5, 5'd1, 5'd2),
           8'd246, 64'd0, 64'd256, VT32);
      push(enc_vsfu(6'd1, 1'b1, 5'd6, 5'd3),
           8'd247, 64'd0, 64'd256, VT32);
      push(enc_opv_fp(sxrv_pkg::F6_VFMUL, 5'd7, 5'd1, 5'd2),
           8'd248, 64'd0, 64'd256, VT32);
      push_end();
      wait_idle(120000);
      repeat (4) @(negedge clk);
      check("T38 VFU->SFU->VFU sequence raised no fault", fault_cnt == fc0);
      if (SFU_MODE_MICRO)
        check("T38 Path A overlaps the VFU across the shared FP macro",
              sfu_vfu_overlap_q > ov0);
      issue(enc_vst32(5'd5, 5'd0), 8'd249, 64'h33000, 64'd256, VT32);
      wait_idle(20000);
      repeat (4) @(negedge clk);
      issue(enc_vst32(5'd6, 5'd0), 8'd243, 64'h34000, 64'd256, VT32);
      wait_idle(20000);
      repeat (4) @(negedge clk);
      issue(enc_vst32(5'd7, 5'd0), 8'd244, 64'h35000, 64'd256, VT32);
      wait_idle(20000);
      repeat (4) @(negedge clk);
      ok = 1'b1;
      for (int unsigned i = 0; i < 256; i++) begin
        pk32(32'h33000 + i*4, got32);
        if (got32[31:0] !== 32'h3FC0_0000) ok = 1'b0; // 1.5
        pk32(32'h35000 + i*4, got32);
        if (got32[31:0] !== 32'h3F00_0000) ok = 1'b0; // 1.0*0.5
        pk32(32'h34000 + i*4, got32);
        apx = sxrv_pkg::sxrv_f32_to_real(got32[31:0]);
        refv = sxrv_pkg::sxrv_f32_to_real(32'h3FB5_04F3); // sqrt(2)
        err = (apx > refv) ? (apx - refv) : (refv - apx);
        bound = refv / 4096.0 + 1.0 / 32768.0;
        if (!(err <= bound)) ok = 1'b0;
      end
      check("T38 VFU/SFU/VFU results correct across shared-macro handoff", ok);
      check("T38 SFU inexact flag reached core fflags under non-default frm",
            (fflags & 5'b00001) == 5'b00001);
      frm = sxrv_pkg::FRM_RNE;
    end

    // ---------------- T39 sin/cos/cosh end-to-end with new tables and range reduction
    // Each vector is 64 FP32 elements (one lane's slice) run through the real HBLSU,
    // vsfu.<op>, and store path.  The expected values are FP32-rounded references;
    // the published bound P=12, A=15 is checked element by element.
    begin
      localparam logic [63:0] VT32 = 64'h0000_0000_0000_0010;
      localparam logic [63:0] VT32VTA1 = 64'h0000_0000_0000_0050;
      logic [31:0] in_bits [0:8];
      logic [31:0] ref_sin [0:8];
      logic [31:0] ref_cos [0:8];
      logic [31:0] ref_cosh[0:8];
      int unsigned fc0;
      logic ok;
      logic [63:0] got32;
      real apx, refv, err, bound;
      in_bits[0] = 32'h0000_0000; // 0.0
      in_bits[1] = 32'h3F00_0000; // 0.5
      in_bits[2] = 32'h3F80_0000; // 1.0
      in_bits[3] = 32'hBF80_0000; // -1.0
      in_bits[4] = 32'h3FC9_0FDB; // pi/2
      in_bits[5] = 32'h4049_0FDB; // pi
      in_bits[6] = 32'h4120_0000; // 10.0
      in_bits[7] = 32'hC2C8_0000; // -100.0
      in_bits[8] = 32'h4348_0000; // 200.0
      ref_sin[0] = 32'h0000_0000; ref_sin[1] = 32'h3EF5_7744;
      ref_sin[2] = 32'h3F57_6AA4; ref_sin[3] = 32'hBF57_6AA4;
      ref_sin[4] = 32'h3F80_0000; ref_sin[5] = 32'hB3BB_BD2E;
      ref_sin[6] = 32'hBF0B_44F8; ref_sin[7] = 32'h3F01_A12E;
      ref_sin[8] = 32'hBF5F_9069;
      ref_cos[0] = 32'h3F80_0000; ref_cos[1] = 32'h3F60_A940;
      ref_cos[2] = 32'h3F0A_5140; ref_cos[3] = 32'h3F0A_5140;
      ref_cos[4] = 32'hB33B_BD2E; ref_cos[5] = 32'hBF80_0000;
      ref_cos[6] = 32'hBF56_CD64; ref_cos[7] = 32'h3F5C_C0EE;
      ref_cos[8] = 32'h3EF9_70AA;
      ref_cosh[0] = 32'h3F80_0000; ref_cosh[1] = 32'h3F90_560C;
      ref_cosh[2] = 32'h3F90_560C; ref_cosh[3] = 32'h3FC5_83AB;
      ref_cosh[4] = 32'h41DA_7743; ref_cosh[5] = 32'h44BA_4F55;
      ref_cosh[6] = 32'h479E_F0B3; ref_cosh[7] = 32'h549B_8238;
      ref_cosh[8] = 32'h78AA_BBCE;
      @(negedge clk);
      fflags_clear = 1'b1;
      @(negedge clk);
      fflags_clear = 1'b0;
      repeat (2) @(negedge clk);
      for (int unsigned opi = 0; opi < 3; opi++) begin
        logic [5:0] subop;
        logic [4:0] dreg;
        subop = (opi == 0) ? 6'd5 : (opi == 1) ? 6'd6 : 6'd8;
        dreg  = (opi == 0) ? 5'd2 : (opi == 1) ? 5'd3 : 5'd4;
        for (int unsigned j = 0; j < 32; j++) begin
          logic [31:0] p0, p1;
          if (opi == 2) begin
            logic [31:0] pat [0:8];
            pat[0]=32'h0000_0000; pat[1]=32'h3F00_0000; pat[2]=32'hBF00_0000;
            pat[3]=32'h3F80_0000; pat[4]=32'h4080_0000; pat[5]=32'h4100_0000;
            pat[6]=32'hC140_0000; pat[7]=32'h41F0_0000; pat[8]=32'hC2A0_0000;
            p0 = pat[(2*j) % 9];
            p1 = pat[(2*j + 1) % 9];
          end else begin
            p0 = in_bits[(2*j) % 9];
            p1 = in_bits[(2*j + 1) % 9];
          end
          poke64(32'h36000 + j*8, {p1, p0});
        end
        for (int unsigned j = 0; j < 32; j++)
          poke64(32'h37000 + j*8, 64'h0);
        fc0 = fault_cnt;
        issue(enc_vld32(5'd1, 5'd0), 8'd185, 64'h36000, 64'd64, VT32);
        issue(enc_vsfu(subop, 1'b1, dreg, 5'd1), 8'd186, 64'd0, 64'd64, VT32);
        issue(enc_vst32(dreg, 5'd0), 8'd187, 64'h37000, 64'd64, VT32);
        wait_idle(60000);
        repeat (4) @(negedge clk);
        check($sformatf("T39 %0d SFU new-op vector raised no fault", opi),
              fault_cnt == fc0);
        ok = 1'b1;
        for (int unsigned i = 0; i < 64; i++) begin
          logic [31:0] refbits;
          if (opi == 2) begin
            logic [31:0] pat [0:8];
            pat[0]=32'h0000_0000; pat[1]=32'h3F00_0000; pat[2]=32'hBF00_0000;
            pat[3]=32'h3F80_0000; pat[4]=32'h4080_0000; pat[5]=32'h4100_0000;
            pat[6]=32'hC140_0000; pat[7]=32'h41F0_0000; pat[8]=32'hC2A0_0000;
            refbits = ref_cosh[i % 9];
          end else if (opi == 0) begin
            refbits = ref_sin[i % 9];
          end else begin
            refbits = ref_cos[i % 9];
          end
          pk32(32'h37000 + i*4, got32);
          apx = sxrv_pkg::sxrv_f32_to_real(got32[31:0]);
          refv = sxrv_pkg::sxrv_f32_to_real(refbits);
          err = (apx > refv) ? (apx - refv) : (refv - apx);
          bound = ((refv < 0.0) ? -refv : refv) / 4096.0 + 1.0 / 32768.0;
          if (!(err <= bound)) begin
            ok = 1'b0;
            if (errors < 8) $display("  T39 op%0d elem %0d got %08h ref %08h",
                                     opi, i, got32[31:0], refbits);
          end
        end
        check($sformatf("T39 %0d new SFU op meets P=12/A=15 bound", opi), ok);
        check($sformatf("T39 %0d new SFU op reports inexact flag", opi),
              (fflags & 5'b00001) == 5'b00001);
      end
      // vl=0 forms of the new ops are legal no-ops that preserve the destination.
      fc0 = fault_cnt;
      issue(enc_vld32(5'd8, 5'd0), 8'd188, 64'h38000, 64'd64, VT32);
      issue(enc_vsfu(6'd5, 1'b1, 5'd8, 5'd8), 8'd189, 64'd0, 64'd0, VT32);
      issue(enc_vsfu(6'd6, 1'b1, 5'd8, 5'd8), 8'd190, 64'd0, 64'd0, VT32);
      issue(enc_vsfu(6'd8, 1'b1, 5'd8, 5'd8), 8'd191, 64'd0, 64'd0, VT32);
      wait_idle(10000);
      repeat (4) @(negedge clk);
      check("T39 new ops with vl=0 complete without fault", fault_cnt == fc0);
    end

    // ------------------- T40 external-descriptor vsfu.tbl_sel / vsfu.tbl_load
    // Table-directory semantics (reports/16 §16.23):
    //   tbl_load rs1 = 64-byte-aligned address of an external descriptor word in
    //      memory.  The SFU fetches one AXI beat and parses the word:
    //      [63:32] magic 0x53543031, [31:24] version 1, [23:20] slot,
    //      [19:16] built-in table id (0..11), [15:0] reserved zero.  A malformed
    //      descriptor faults with cause=2 and the instruction word in tval; a bus
    //      read error faults with cause=5.
    //   tbl_sel rs1[3:0] = resident slot; succeeds only when the slot is loaded.
    // Both operations are Path-B only and write no VRF destination.
    begin
      localparam logic [63:0] VT32 = 64'h0000_0000_0000_0010;
      int unsigned fc0;
      logic [7:0] free_before;
      logic [31:0] bad_instr;
      free_before = free_pr;
      if (!SFU_MODE_MICRO) begin
        check("T40 table directory starts empty", dut.i_backend.i_sfu.tbl_loaded_q == 16'h0);
        // Selecting an unloaded slot faults.
        bad_instr = enc_vsfu(6'd12, 1'b1, 5'd0, 5'd0);
        fc0 = fault_cnt;
        issue(bad_instr, 8'd192, 64'h0, 64'd64, VT32);
        wait_idle(4000);
        repeat (4) @(negedge clk);
        check("T40 tbl_sel of an unloaded slot faults precisely",
              (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
              (last_fault_tval[31:0] === bad_instr));
        // Descriptor: magic ST01, version 1, slot 3, table 9 (SIN), reserved 0.
        poke64(32'h2E000, 64'h5354_3031_0139_0000);
        fc0 = fault_cnt;
        issue(enc_vsfu(6'd13, 1'b1, 5'd0, 5'd0), 8'd193, 64'h2E000, 64'd64, VT32);
        wait_idle(8000);
        repeat (4) @(negedge clk);
        check("T40 external tbl_load fetches and binds slot 3 to SIN",
              (fault_cnt == fc0) &&
              dut.i_backend.i_sfu.tbl_loaded_q[3] &&
              (dut.i_backend.i_sfu.tbl_slot_q[3] == 4'd9) &&
              (dut.i_backend.i_sfu.tbl_desc_addr_q[3] == 32'h0002_E000));
        // Select the loaded slot.
        issue(enc_vsfu(6'd12, 1'b1, 5'd0, 5'd0), 8'd194, 64'h3, 64'd64, VT32);
        wait_idle(4000);
        repeat (4) @(negedge clk);
        check("T40 tbl_sel activates the loaded slot",
              dut.i_backend.i_sfu.tbl_sel_q == 4'd3);
        // Descriptor with invalid built-in table id 12 faults and leaves slot 5 unloaded.
        poke64(32'h2E040, 64'h5354_3031_015C_0000);
        bad_instr = enc_vsfu(6'd13, 1'b1, 5'd0, 5'd0);
        fc0 = fault_cnt;
        issue(bad_instr, 8'd195, 64'h2E040, 64'd64, VT32);
        wait_idle(8000);
        repeat (4) @(negedge clk);
        check("T40 external descriptor with table id 12 faults precisely",
              (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
              (last_fault_tval[31:0] === bad_instr));
        check("T40 failed tbl_load leaves the slot unloaded",
              !dut.i_backend.i_sfu.tbl_loaded_q[5]);
        // A descriptor with the wrong magic is rejected even with a valid slot/table pair.
        poke64(32'h2E080, 64'hDEAD_BEEF_0121_0000);
        bad_instr = enc_vsfu(6'd13, 1'b1, 5'd0, 5'd0);
        fc0 = fault_cnt;
        issue(bad_instr, 8'd196, 64'h2E080, 64'd64, VT32);
        wait_idle(8000);
        repeat (4) @(negedge clk);
        check("T40 malformed external descriptor faults precisely",
              (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
              (last_fault_tval[31:0] === bad_instr) &&
              !dut.i_backend.i_sfu.tbl_loaded_q[6]);
        // Misaligned descriptor address faults immediately (no AXI fetch).
        bad_instr = enc_vsfu(6'd13, 1'b1, 5'd0, 5'd0);
        fc0 = fault_cnt;
        issue(bad_instr, 8'd197, 64'h2E008, 64'd64, VT32);
        wait_idle(4000);
        repeat (4) @(negedge clk);
        check("T40 misaligned tbl_load descriptor address faults precisely",
              (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
              (last_fault_tval[31:0] === bad_instr));
        // Unloaded slot 7 still cannot be selected.
        bad_instr = enc_vsfu(6'd12, 1'b1, 5'd0, 5'd0);
        fc0 = fault_cnt;
        issue(bad_instr, 8'd198, 64'h7, 64'd64, VT32);
        wait_idle(4000);
        repeat (4) @(negedge clk);
        check("T40 tbl_sel of an unloaded slot 7 faults precisely",
              (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
              (last_fault_tval[31:0] === bad_instr));
        // Load and select the highest slot 15 with table 11 (COSH).
        poke64(32'h2E0C0, 64'h5354_3031_01FB_0000);
        issue(enc_vsfu(6'd13, 1'b1, 5'd0, 5'd0), 8'd199, 64'h2E0C0, 64'd64, VT32);
        wait_idle(8000);
        repeat (4) @(negedge clk);
        issue(enc_vsfu(6'd12, 1'b1, 5'd0, 5'd0), 8'd235, 64'hF, 64'd64, VT32);
        wait_idle(4000);
        repeat (4) @(negedge clk);
        check("T40 tbl_load/tbl_sel slot 15 works",
              dut.i_backend.i_sfu.tbl_loaded_q[15] &&
              (dut.i_backend.i_sfu.tbl_slot_q[15] == 4'd11) &&
              (dut.i_backend.i_sfu.tbl_sel_q == 4'd15));
        // Directory operations are configuration-only: no VRF register is allocated.
        check("T40 table operations allocate no VRF register", free_pr == free_before);
      end else begin
        // Path A rejects table-directory operations as LUT-path only.
        bad_instr = enc_vsfu(6'd13, 1'b1, 5'd0, 5'd0);
        fc0 = fault_cnt;
        issue(bad_instr, 8'd192, 64'h2E000, 64'd64, VT32);
        wait_idle(4000);
        repeat (4) @(negedge clk);
        check("T40 Path A rejects tbl_load precisely",
              (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
              (last_fault_tval[31:0] === bad_instr));
        check("T40 Path A leaves the table directory empty",
              dut.i_backend.i_sfu.tbl_loaded_q == 16'h0);
        bad_instr = enc_vsfu(6'd12, 1'b1, 5'd0, 5'd0);
        fc0 = fault_cnt;
        issue(bad_instr, 8'd193, 64'h0, 64'd64, VT32);
        wait_idle(4000);
        repeat (4) @(negedge clk);
        check("T40 Path A rejects tbl_sel precisely",
              (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
              (last_fault_tval[31:0] === bad_instr));
        check("T40 Path A table operations allocate no VRF register", free_pr == free_before);
      end
    end

    // ---------------- T41 SEW16 FP16 / BF16 vector arithmetic end-to-end in the core
    // The memory path serves 16-bit transfers natively, so the operands move with
    // vle16/vse16 at vl = 16 under the same SEW 16 vtype the arithmetic runs at -
    // one width end to end, no repacking across vtype changes.
    begin
      localparam logic [63:0] VT64    = 64'h0000_0000_0000_0018; // SEW64 m1
      localparam logic [63:0] VT16    = 64'h0000_0000_0000_0008; // SEW16 m1, FP16
      localparam logic [63:0] VT16ALT = 64'h0000_0000_0000_0108; // SEW16 m1, BF16
      int unsigned fc0;
      logic ok;
      logic [63:0] got64;
      fc0 = fault_cnt;
      for (int unsigned j = 0; j < 4; j++) begin
        poke64(32'h39000 + j*8, 64'h4500_3400_C000_3E00); // FP16 A
        poke64(32'h3A000 + j*8, 64'hC800_BE00_3800_4080); // FP16 B
        poke64(32'h3B000 + j*8, 64'h0);
        poke64(32'h3C000 + j*8, 64'h40A0_3E80_C000_3FC0); // BF16 A
        poke64(32'h3D000 + j*8, 64'hC100_BFC0_3F00_4010); // BF16 B
        poke64(32'h3E000 + j*8, 64'h0);
      end
      issue(enc_vld16(5'd1, 5'd0), 8'd184, 64'h39000, 64'd16, VT16);
      issue(enc_vld16(5'd2, 5'd0), 8'd199, 64'h3A000, 64'd16, VT16);
      issue(enc_vld16(5'd4, 5'd0), 8'd235, 64'h3C000, 64'd16, VT16ALT);
      issue(enc_vld16(5'd5, 5'd0), 8'd236, 64'h3D000, 64'd16, VT16ALT);
      wait_idle(20000);
      issue(enc_opv_fp(sxrv_pkg::F6_VFADD, 5'd3, 5'd1, 5'd2),
            8'd237, 64'd0, 64'd16, VT16);
      issue(enc_opv_fp(sxrv_pkg::F6_VFADD, 5'd6, 5'd4, 5'd5),
            8'd238, 64'd0, 64'd16, VT16ALT);
      wait_idle(40000);
      repeat (4) @(negedge clk);
      issue(enc_vst16(5'd3, 5'd0), 8'd239, 64'h3B000, 64'd16, VT16);
      issue(enc_vst16(5'd6, 5'd0), 8'd184, 64'h3E000, 64'd16, VT16ALT);
      wait_idle(40000);
      repeat (4) @(negedge clk);
      check("T41 SEW16 FP16/BF16 sequence raised no fault", fault_cnt == fc0);
      ok = 1'b1;
      for (int unsigned j = 0; j < 4; j++) begin
        peek64(32'h3B000 + j*8, got64);
        if (got64 !== 64'hC200_BD00_BE00_4380) ok = 1'b0;
        peek64(32'h3E000 + j*8, got64);
        if (got64 !== 64'hC040_BFA0_BFC0_4070) ok = 1'b0;
      end
      check("T41 FP16 and BF16 altfmt results are exact across all four lanes", ok);
`ifdef SXRV_USE_CVFPU
      // Same shape with BF16 overflow: the packed multiply sets OF|NX in fflags and
      // produces four per-lane infinities.
      for (int unsigned j = 0; j < 4; j++) begin
        poke64(32'h28000 + j*8, 64'hBF80_3F80_4000_7F7F);
        poke64(32'h29000 + j*8, 64'h3F80_3F80_7F7F_4000);
        poke64(32'h2A000 + j*8, 64'h0);
      end
      @(negedge clk);
      fflags_clear = 1'b1;
      @(negedge clk);
      fflags_clear = 1'b0;
      repeat (2) @(negedge clk);
      issue(enc_vld16(5'd7, 5'd0), 8'd235, 64'h28000, 64'd16, VT16ALT);
      issue(enc_vld16(5'd8, 5'd0), 8'd236, 64'h29000, 64'd16, VT16ALT);
      wait_idle(20000);
      issue(enc_opv_fp(sxrv_pkg::F6_VFMUL, 5'd9, 5'd7, 5'd8),
            8'd237, 64'd0, 64'd16, VT16ALT);
      wait_idle(40000);
      repeat (4) @(negedge clk);
      check("T41 BF16 packed overflow raises OF|NX in fflags",
            (fflags & 5'b00101) == 5'b00101);
      issue(enc_vst16(5'd9, 5'd0), 8'd238, 64'h2A000, 64'd16, VT16ALT);
      wait_idle(40000);
      repeat (4) @(negedge clk);
      ok = 1'b1;
      for (int unsigned j = 0; j < 4; j++) begin
        peek64(32'h2A000 + j*8, got64);
        if (got64 !== 64'hBF80_3F80_7F80_7F80) ok = 1'b0;
      end
      check("T41 BF16 packed overflow result is per-lane infinity", ok && (fault_cnt == fc0));
`endif

    end

    // ------------------- T42 the compare group and the mask destination
    //
    // The compare group's result is a mask: one bit per element, packed, and every bit of the
    // mask lives in lane 0's slice of the destination register. The test loads two vectors,
    // compares them, and stores the destination's first two granules - which is the whole
    // 128-bit mask at SEW 64, because a granule of the mask holds eight bytes and the mask
    // has sixteen of them. The bytes are then compared against the predicates the bench
    // computed itself, so the check is about the packed layout and not about a copy of the
    // hardware's own answer.
    //
    // Six comparisons are run, one per member of the group, and each one is stored on its
    // own so that a fault in one of them cannot hide behind another's answer.
    begin
      localparam int unsigned MASK_BYTES = VL4 / 8;   // 16: one bit per element, eight per byte
      // The specification's funct6 codes, written out rather than taken from the package:
      // the numbers are the point of the test, and a test that reads the machine's own
      // constants cannot notice the machine numbering them differently. The group is
      // vmseq, vmsne, vmsltu, vmslt, vmsleu, vmsle - the unsigned form of each pair first.
      localparam logic [5:0] CMP_F6 [6] = '{6'h18,   // vmseq.vv
                                           6'h19,   // vmsne.vv
                                           6'h1B,   // vmslt.vv
                                           6'h1A,   // vmsltu.vv
                                           6'h1D,   // vmsle.vv
                                           6'h1C};  // vmsleu.vv
      logic [7:0]  exp_byte [MASK_BYTES];
      logic [63:0] w64;
      bit          ok;
      int unsigned jb, ib, k, base;
      int unsigned fc0;

      // The operands.
      for (i = 0; i < VL4; i++) begin
        poke64(32'h5000 + i*8, t42_a(i));
        poke64(32'h6000 + i*8, t42_b(i));
      end

      // The two sources. They are loaded once and every comparison reads them.
      issue(enc_vld(5'd1, 5'd0), 8'd200, 64'h5000, 64'(VL4));
      issue(enc_vld(5'd2, 5'd0), 8'd201, 64'h6000, 64'(VL4));
      wait_idle(20000);

      for (k = 0; k < 6; k++) begin
        base = 32'h7000 + k * 32'h100;
        fc0  = fault_cnt;
        issue(enc_vcmp(CMP_F6[k], 5'd0, 5'd1, 5'd2), 8'(210 + k), 64'd0, 64'(VL4));
        wait_idle(20000);
        check($sformatf("T42 the comparison %0d does not fault", k), fault_cnt == fc0);
        // The destination is the mask register, and the store reads it as an ordinary
        // vector register: the first two granules of lane 0's slice are the whole mask.
        issue(enc_vst(5'd0, 5'd0), 8'(220 + k), 64'(base), 64'd2);
        wait_idle(20000);
        // The expected bytes: the predicate of element i is bit i of the mask, and the mask
        // is little-endian in the register, so element 8j+k is bit k of byte j.
        for (jb = 0; jb < MASK_BYTES; jb++) begin
          exp_byte[jb] = '0;
          for (ib = 0; ib < 8; ib++)
            if (t42_pred(k, 8*jb + ib)) exp_byte[jb] = exp_byte[jb] | (8'h01 << ib);
        end
        ok = 1'b1;
        // The mask's bytes are the bytes of the destination's first granules: eight of them
        // per granule, so byte j of the mask is byte (j mod 8) of word (j / 8).
        for (jb = 0; jb < MASK_BYTES; jb += 8) begin
          peek64(base + jb, w64);
          for (ib = 0; ib < 8; ib++) begin
            if (w64[8*ib +: 8] !== exp_byte[jb + ib]) begin
              ok = 1'b0;
              if (jb < 8)
                $display("  T42 cmp %0d byte %0d: got %h expected %h", k, jb + ib,
                         w64[8*ib +: 8], exp_byte[jb + ib]);
            end
          end
        end
        check($sformatf("T42 the comparison %0d wrote the packed mask", k), ok);
      end

      // The signed and the unsigned comparison disagree about one element - the one in the
      // sign bit - so the two answers are not the same answer.
      begin
        logic [7:0] s_byte, u_byte;
        // Element 100 is in byte 12, at bit 4. Byte 12 is byte 4 of the second word.
        peek64(32'h7000 + 2 * 32'h100 + 8, w64);
        s_byte = w64[32 +: 8];
        peek64(32'h7000 + 3 * 32'h100 + 8, w64);
        u_byte = w64[32 +: 8];
        check("T42 the signed comparison says the sign-bit element is not below",
              s_byte[4] == 1'b0);
        check("T42 the unsigned comparison says the sign-bit element is below",
              u_byte[4] == 1'b1);
      end
    end

    // ------------------- T43 the shift group, end to end
    //
    // The shift group is the one group whose second operand is not another element to
    // combine but an *amount*, so it is the group in which a mistake in the operand order
    // is silent: a shift by the wrong amount is a number, not a fault. The test therefore
    // drives all three forms - .vv with a per-element amount, .vx with a scalar amount and
    // .vi with an immediate - and compares the stored results against a reference the bench
    // computes from the operands.
    //
    // The immediate is the interesting form: the shift group takes an *unsigned* five-bit
    // immediate, so 31 is 31 and not -1. Since the amount is masked to six bits at SEW 64,
    // the two readings of 31 differ - 31 against 63 - and the test says so.
    begin
      localparam int unsigned SH_ELEMS = VL4;   // 128 elements at SEW 64
      localparam logic [5:0] SH_F6 [3] = '{sxrv_pkg::F6_VSLL, sxrv_pkg::F6_VSRL,
                                          sxrv_pkg::F6_VSRA};
      int unsigned base;
      int unsigned fc0;

      // The values and the per-element amounts.
      for (int unsigned j = 0; j < SH_ELEMS; j++) begin
        poke64(32'h8000 + j*8, t43_val(j));
        poke64(32'h9000 + j*8, t43_amt(j));
      end
      issue(enc_vld(5'd1, 5'd0), 8'd230, 64'h8000, 64'(SH_ELEMS));
      issue(enc_vld(5'd2, 5'd0), 8'd231, 64'h9000, 64'(SH_ELEMS));
      wait_idle(20000);

      // The three vector-vector shifts: vsll.vv, vsrl.vv and vsra.vv. The value is v1 and
      // the amount is v2, which is the architecture's order.
      for (int unsigned k = 0; k < 3; k++) begin
        base = 32'hA000 + k * 32'h400;
        fc0  = fault_cnt;
        issue(enc_ivv(SH_F6[k], 5'd4, 5'd2, 5'd1), 8'(240 + k), 64'd0, 64'(SH_ELEMS));
        wait_idle(20000);
        check($sformatf("T43 the shift %0d does not fault", k), fault_cnt == fc0);
        issue(enc_vst(5'd4, 5'd0), 8'(250 + k), 64'(base), 64'(SH_ELEMS));
        wait_idle(20000);
        check_shift($sformatf("T43 the shift %0d produced the expected elements", k), k,
                    base, SH_ELEMS, 64'd0, 1'b0);
      end

      // The scalar form: vsrl.vx with the amount in a scalar register. The value of the
      // register comes through the side band, the way the machine receives it.
      base = 32'hB000;
      fc0  = fault_cnt;
      issue(enc_vx(sxrv_pkg::F6_VSRL, 5'd4, 5'd1, 5'd10), 8'd260, 64'd5, 64'(SH_ELEMS));
      wait_idle(20000);
      check("T43 the scalar shift does not fault", fault_cnt == fc0);
      issue(enc_vst(5'd4, 5'd0), 8'd261, 64'(base), 64'(SH_ELEMS));
      wait_idle(20000);
      check_shift("T43 the scalar shift produced the expected elements", 1, base, SH_ELEMS,
                  64'd5, 1'b1);

      // The immediate form: vsll.vi with an immediate of 31. An unsigned immediate of 31 is
      // a shift by 31; a signed one would be a shift by -1, which the six-bit mask turns
      // into 63, and the two answers are not the same.
      base = 32'hC000;
      fc0  = fault_cnt;
      issue(enc_vi(sxrv_pkg::F6_VSLL, 5'd4, 5'd1, 5'd31), 8'd262, 64'd0, 64'(SH_ELEMS));
      wait_idle(20000);
      check("T43 the immediate shift does not fault", fault_cnt == fc0);
      issue(enc_vst(5'd4, 5'd0), 8'd263, 64'(base), 64'(SH_ELEMS));
      wait_idle(20000);
      check_shift("T43 the immediate shift produced the expected elements", 0, base, SH_ELEMS,
                  64'd31, 1'b1);
    end

    // ------------------- T44 the compare group's scalar and immediate forms
    //
    // The compare group has three forms, and the other two are the interesting ones: their
    // second operand is not another vector but a scalar or an immediate. A mistake in the
    // operand order, or in the sign of the immediate, is a wrong mask and not a fault, so
    // the test asks every member of the group about the same vector and checks the mask
    // against the predicates the bench computed itself.
    //
    // The vector has one element with the sign bit up, so the signed and the unsigned
    // members disagree about it - and the two answers are not the same answer.
    //
    // The immediate form is the sharper one. The specification's five-bit vector immediate
    // is signed, so 31 is -1 and not 31; and the unsigned member reads those same bits as
    // an unsigned value, which is how vmsleu.vi reaches the range 2^SEW-16 to 2^SEW-1.
    // Both readings of the field are tried, and the four members that have an immediate
    // form are the four the specification gives one: vmseq, vmsne, vmsleu and vmsle.
    begin
      localparam int unsigned T44_ELEMS = VL4;    // 128 elements at SEW 64
      localparam logic [63:0] T44_SCALAR = 64'd100;
      // The funct6 of each member, in T42's order: vmseq, vmsne, vmslt, vmsltu, vmsle,
      // vmsleu. The kind says which question each one asks, in the same numbering.
      localparam logic [5:0]  T44_F6 [6]   = '{6'h18, 6'h19, 6'h1B, 6'h1A, 6'h1D, 6'h1C};
      localparam logic [2:0]  T44_KIND[6] = '{3'd0, 3'd1, 3'd2, 3'd3, 3'd4, 3'd5};
      // The immediate form: four members, twice, against an immediate of 15 and against an
      // immediate of -1 (the field's 31).
      localparam logic [5:0]  T44_VIF6 [8]   = '{6'h18, 6'h19, 6'h1D, 6'h1C,
                                                  6'h18, 6'h19, 6'h1D, 6'h1C};
      localparam logic [2:0]  T44_VIKIND[8] = '{3'd0, 3'd1, 3'd4, 3'd5,
                                                  3'd0, 3'd1, 3'd4, 3'd5};
      localparam logic [4:0]  T44_VIIMM[8]  = '{5'd15, 5'd15, 5'd15, 5'd15,
                                                  5'd31, 5'd31, 5'd31, 5'd31};
      int unsigned base;
      int unsigned fc0;

      // The vector: the elements are their indices, except one with the sign bit up.
      for (int unsigned j = 0; j < T44_ELEMS; j++)
        poke64(32'hD000 + j*8, t44_val(j));
      issue(enc_vld(5'd1, 5'd0), 8'd330, 64'hD000, 64'(T44_ELEMS));
      wait_idle(20000);

      // The scalar form: every member of the group against the scalar 100. The scalar
      // arrives through the side band, the way the machine receives it.
      for (int unsigned k = 0; k < 6; k++) begin
        base = 32'hE000 + k * 32'h100;
        fc0  = fault_cnt;
        issue(enc_vx(T44_F6[k], 5'd0, 5'd1, 5'd10), 8'(331 + k), T44_SCALAR,
              64'(T44_ELEMS));
        wait_idle(20000);
        check($sformatf("T44 the scalar comparison %0d does not fault", k), fault_cnt == fc0);
        issue(enc_vst(5'd0, 5'd0), 8'(337 + k), 64'(base), 64'd2);
        wait_idle(20000);
        check_mask($sformatf("T44 the scalar comparison %0d wrote the packed mask", k),
                   base, T44_KIND[k], T44_SCALAR);
      end

      // The immediate form: the four members that have one, against the two immediates.
      for (int unsigned k = 0; k < 8; k++) begin
        base = 32'hF000 + k * 32'h100;
        fc0  = fault_cnt;
        issue(enc_vi(T44_VIF6[k], 5'd0, 5'd1, T44_VIIMM[k]), 8'(343 + k), 64'd0,
              64'(T44_ELEMS));
        wait_idle(20000);
        check($sformatf("T44 the immediate comparison %0d does not fault", k), fault_cnt == fc0);
        issue(enc_vst(5'd0, 5'd0), 8'(351 + k), 64'(base), 64'd2);
        wait_idle(20000);
        check_mask($sformatf("T44 the immediate comparison %0d wrote the packed mask", k),
                   base, T44_VIKIND[k], t44_imm(T44_VIIMM[k]));
      end

      // The two forms of the comparison that the specification does *not* give an immediate
      // to - vmslt and vmsltu - are not encodings, and an instruction the datapath cannot
      // execute is an illegal instruction rather than a wrong answer.
      fc0 = fault_cnt;
      issue(enc_vi(6'h1B, 5'd0, 5'd1, 5'd15), 8'd359, 64'd0, 64'(T44_ELEMS));
      wait_idle(20000);
      check("T44 the undecoded immediate comparison faults precisely",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2));
    end

    // ---------------- T45 SEW16 / SEW8 unit-stride load and store support
    // The unit-stride path now serves all four element widths: vse16/vle16 and vse8/vle8
    // roundtrip through the real HBLSU, partial final granules write byte-exact, width
    // mismatches fault at accept, and masked SEW16 loads keep both vma policies per slot.
    begin
      localparam logic [63:0] VT8    = 64'h0000_0000_0000_0000; // SEW8 m1
      localparam logic [63:0] VT16   = 64'h0000_0000_0000_0008; // SEW16 m1, vma=0 vta=0
      localparam logic [63:0] VT16MA = 64'h0000_0000_0000_0088; // SEW16 m1, vma=1 vta=0
      localparam logic [63:0] VT32   = 64'h0000_0000_0000_0010; // SEW32 m1
      localparam logic [63:0] VT64   = 64'h0000_0000_0000_0018; // SEW64 m1
      int unsigned fc0, bad;
      logic [63:0] got64, maskw;
      logic [15:0] got16;
      logic [15:0] want16;

      // (a) SEW16 roundtrip. vl = 300 is a multiple of 4 and spans lanes 0..2 (lane0 128,
      // lane1 128, lane2 44), so every lane's block-interleaved window is checked.
      t45_fill_pat(32'h1C000, 600, 0);
      for (int unsigned j = 0; j < 80; j++)
        poke64(32'h1C400 + j*8, 64'hA5A5_A5A5_A5A5_A5A5);
      fc0 = fault_cnt;
      issue(enc_vld16(5'd1, 5'd0), 8'd1, 64'h1C000, 64'd300, VT16);
      issue(enc_vst16(5'd1, 5'd0), 8'd2, 64'h1C400, 64'd300, VT16);
      wait_idle(20000);
      repeat (2) @(negedge clk);
      check("T45 SEW16 multiple-of-4 roundtrip raised no fault", fault_cnt == fc0);
      t45_check_pat("T45 SEW16 vl=300 roundtrip exact across lanes",
                    32'h1C400, 600, 1'b0, 8'h00);
      peek64(32'h1C400 + 600, got64);
      check("T45 SEW16 vl=300 store does not write past vl",
            got64 === 64'hA5A5_A5A5_A5A5_A5A5);

      // Odd vl = 5: SEW16 packs four elements per granule, so the final granule has one
      // valid slot and bytes 10..15 of the destination must stay untouched.
      t45_fill_pat(32'h1C800, 10, 0);
      poke64(32'h1C840, 64'h5A5A_5A5A_5A5A_5A5A);
      poke64(32'h1C848, 64'h5A5A_5A5A_5A5A_5A5A);
      fc0 = fault_cnt;
      issue(enc_vld16(5'd2, 5'd0), 8'd3, 64'h1C800, 64'd5, VT16);
      issue(enc_vst16(5'd2, 5'd0), 8'd4, 64'h1C840, 64'd5, VT16);
      wait_idle(8000);
      repeat (2) @(negedge clk);
      check("T45 SEW16 odd vl=5 roundtrip raised no fault", fault_cnt == fc0);
      t45_check_pat("T45 SEW16 vl=5 roundtrip exact with partial final granule",
                    32'h1C840, 10, 1'b1, 8'h5A);

      // (b) SEW8 roundtrip with a partial final granule: vl = 13 leaves slots 5..7 of
      // granule 1 past vl, and bytes 13..15 of the destination untouched.
      t45_fill_pat(32'h1CC00, 13, 0);
      poke64(32'h1CC40, 64'h3C3C_3C3C_3C3C_3C3C);
      poke64(32'h1CC48, 64'h3C3C_3C3C_3C3C_3C3C);
      fc0 = fault_cnt;
      issue(enc_vld8(5'd3, 5'd0), 8'd5, 64'h1CC00, 64'd13, VT8);
      issue(enc_vst8(5'd3, 5'd0), 8'd6, 64'h1CC40, 64'd13, VT8);
      wait_idle(8000);
      repeat (2) @(negedge clk);
      check("T45 SEW8 vl=13 roundtrip raised no fault", fault_cnt == fc0);
      t45_check_pat("T45 SEW8 vl=13 byte-exact with partial final granule",
                    32'h1CC40, 13, 1'b1, 8'h3C);

      // (c) Width mismatches fault precisely at accept with cause 2 and the instruction word.
      fc0 = fault_cnt;
      issue(enc_vld16(5'd4, 5'd0), 8'd7, 64'h1D400, 64'd8, VT32);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      check("T45 vle16 under SEW32 faults precisely at accept",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === enc_vld16(5'd4, 5'd0)));
      fc0 = fault_cnt;
      issue(enc_vld(5'd4, 5'd0), 8'd8, 64'h1D400, 64'd8, VT16);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      check("T45 vle64 under SEW16 faults precisely at accept",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === enc_vld(5'd4, 5'd0)));
      fc0 = fault_cnt;
      issue(enc_vld16(5'd4, 5'd0), 8'd9, 64'h1D400, 64'd8, VT8);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      check("T45 vle16 under SEW8 faults precisely at accept",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === enc_vld16(5'd4, 5'd0)));
      fc0 = fault_cnt;
      issue(enc_vld(5'd4, 5'd0), 8'd36, 64'h1D400, 64'd8, VT8);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      check("T45 vle64 under SEW8 faults precisely at accept",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === enc_vld(5'd4, 5'd0)));
      fc0 = fault_cnt;
      issue(enc_vld8(5'd4, 5'd0), 8'd10, 64'h1D400, 64'd8, VT64);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      check("T45 vle8 under SEW64 faults precisely at accept",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === enc_vld8(5'd4, 5'd0)));

      // (d) Masked SEW16 load with a mask in v0. The mask selects 20 elements with a mix of
      // slots: 0,2,3,5,6,8,9,11,12,14,15,17,18.
      maskw = '0;
      for (int unsigned e = 0; e < 20; e++)
        if ((e % 3) != 1) maskw[e] = 1'b1;
      poke64(32'h1D200, maskw);
      poke64(32'h1D208, 64'h0);
      t45_fill_pat(32'h1D000, 40, 0);   // source
      t45_fill_pat(32'h1D100, 40, 1);   // old destination contents
      for (int unsigned j = 0; j < 6; j++) begin
        poke64(32'h1D300 + j*8, 64'h0);         // vma=0 destination
        poke64(32'h1D340 + j*8, 64'h0);         // vma=1 destination
        poke64(32'h1D380 + j*8, 64'hC3C3_C3C3_C3C3_C3C3); // masked store destination
      end
      fc0 = fault_cnt;
      // v0 mask: three bytes of the packed bit vector at SEW8.
      issue(enc_vld8(5'd0, 5'd0), 8'd11, 64'h1D200, 64'd3, VT8);
      // Old v6 contents, then the masked load under vma=0/vta=0 into the same v6.
      issue(enc_vld16(5'd6, 5'd0), 8'd12, 64'h1D100, 64'd20, VT16);
      wait_idle(12000);
      repeat (2) @(negedge clk);
      issue(enc_vld16_mask(5'd6, 5'd0), 8'd13, 64'h1D000, 64'd20, VT16);
      wait_idle(12000);
      repeat (2) @(negedge clk);
      issue(enc_vst16(5'd6, 5'd0), 8'd14, 64'h1D300, 64'd20, VT16);
      wait_idle(12000);
      repeat (2) @(negedge clk);
      check("T45 masked SEW16 vma=0 load/store raised no fault", fault_cnt == fc0);
      bad = 0;
      for (int unsigned e = 0; e < 20; e++) begin
        pk16(32'h1D300 + e*2, got16);
        if ((e % 3) != 1)
          want16 = {t45_pat(2*e + 1, 0), t45_pat(2*e, 0)};
        else
          want16 = {t45_pat(2*e + 1, 1), t45_pat(2*e, 1)};
        if (got16 !== want16) begin
          bad++;
          if (bad < 4) $display("  T45 vma0 elem %0d got %04h want %04h", e, got16, want16);
        end
      end
      check("T45 masked SEW16 vma=0 keeps unselected elements undisturbed", bad == 0);

      // Masked SEW16 store: only the selected elements may be strobed into memory.
      issue(enc_vst16_mask(5'd6, 5'd0), 8'd15, 64'h1D380, 64'd20, VT16);
      wait_idle(12000);
      repeat (2) @(negedge clk);
      check("T45 masked SEW16 store raised no fault", fault_cnt == fc0);
      bad = 0;
      for (int unsigned e = 0; e < 20; e++) begin
        pk16(32'h1D380 + e*2, got16);
        if ((e % 3) != 1)
          want16 = {t45_pat(2*e + 1, 0), t45_pat(2*e, 0)};
        else
          want16 = 16'hC3C3;
        if (got16 !== want16) begin
          bad++;
          if (bad < 4) $display("  T45 masked store elem %0d got %04h want %04h",
                                e, got16, want16);
        end
      end
      check("T45 masked SEW16 store strobes only selected elements", bad == 0);

      // Reload the old v6 contents, then the masked load under vma=1/vta=0: every
      // unselected element must become all ones.
      issue(enc_vld16(5'd6, 5'd0), 8'd16, 64'h1D100, 64'd20, VT16);
      wait_idle(12000);
      repeat (2) @(negedge clk);
      issue(enc_vld16_mask(5'd6, 5'd0), 8'd17, 64'h1D000, 64'd20, VT16MA);
      wait_idle(12000);
      repeat (2) @(negedge clk);
      issue(enc_vst16(5'd6, 5'd0), 8'd18, 64'h1D340, 64'd20, VT16);
      wait_idle(12000);
      repeat (2) @(negedge clk);
      check("T45 masked SEW16 vma=1 load/store raised no fault", fault_cnt == fc0);
      bad = 0;
      for (int unsigned e = 0; e < 20; e++) begin
        pk16(32'h1D340 + e*2, got16);
        if ((e % 3) != 1)
          want16 = {t45_pat(2*e + 1, 0), t45_pat(2*e, 0)};
        else
          want16 = 16'hFFFF;
        if (got16 !== want16) begin
          bad++;
          if (bad < 4) $display("  T45 vma1 elem %0d got %04h want %04h", e, got16, want16);
        end
      end
      check("T45 masked SEW16 vma=1 fills unselected elements with ones", bad == 0);

      // (e) Full-capacity SEW8 vector: LANES * 8 * ELEMS = 1024 one-byte elements.
      t45_fill_pat(32'h1E000, 1024, 0);
      for (int unsigned j = 0; j < 129; j++)
        poke64(32'h1E400 + j*8, 64'h7E7E_7E7E_7E7E_7E7E);
      fc0 = fault_cnt;
      issue(enc_vld8(5'd7, 5'd0), 8'd19, 64'h1E000, 64'd1024, VT8);
      issue(enc_vst8(5'd7, 5'd0), 8'd20, 64'h1E400, 64'd1024, VT8);
      wait_idle(40000);
      repeat (2) @(negedge clk);
      check("T45 full-capacity SEW8 vector roundtrip raised no fault", fault_cnt == fc0);
      t45_check_pat("T45 full-capacity SEW8 1024-element roundtrip exact",
                    32'h1E400, 1024, 1'b0, 8'h00);
      peek64(32'h1E400 + 1024, got64);
      check("T45 full-capacity SEW8 store does not write past vl",
            got64 === 64'h7E7E_7E7E_7E7E_7E7E);
    end

    // ---------------- T46 mask destination at SEW16 and SEW8
    //
    // T42 proves the packed mask's layout at SEW64 only. The mask destination now serves
    // all four widths: at SEW16 the full 4-lane register has 512 elements (64 mask bytes,
    // eight 64-bit granules) and at SEW8 it has 1024 (128 bytes, sixteen granules). The
    // buffer and the cross-lane write are the same mechanism; only the byte count changes.
    // Each comparison is stored out of lane 0 as ordinary SEW16/SEW8 elements and checked
    // bit by bit against the bench's own predicates.
    begin
      localparam logic [63:0] VT8  = 64'h0000_0000_0000_0000; // SEW8 m1
      localparam logic [63:0] VT16 = 64'h0000_0000_0000_0008; // SEW16 m1
      localparam int unsigned N16  = 512;                     // 4 lanes * 128
      localparam int unsigned N8   = 1024;                    // 4 lanes * 256
      localparam int unsigned MB16 = N16 / 8;                 // 64 mask bytes
      localparam int unsigned MB8  = N8 / 8;                  // 128 mask bytes
      localparam logic [5:0] CMP_F6 [6] = '{6'h18,   // vmseq
                                           6'h19,   // vmsne
                                           6'h1B,   // vmslt
                                           6'h1A,   // vmsltu
                                           6'h1D,   // vmsle
                                           6'h1C};  // vmsleu
      logic [7:0]  exp_byte [128];
      logic [63:0] w64;
      bit          ok;
      int unsigned base, fc0, bad, shown;
      logic [63:0] got64;

      // SEW16 inputs: 512 elements = 1024 bytes, four halfwords per 64-bit word.
      for (int unsigned w = 0; w < N16/4; w++)
        poke64(32'h30000 + w*8,
               {t46_a16(4*w+3), t46_a16(4*w+2), t46_a16(4*w+1), t46_a16(4*w)});
      for (int unsigned w = 0; w < N16/4; w++)
        poke64(32'h32000 + w*8,
               {t46_b16(4*w+3), t46_b16(4*w+2), t46_b16(4*w+1), t46_b16(4*w)});
      // Output regions carry a sentinel so a failed store cannot pass as zero.
      for (int unsigned w = 0; w < (6*32); w++)
        poke64(32'h34000 + w*8, 64'hA5A5_A5A5_A5A5_A5A5);

      fc0 = fault_cnt;
      issue(enc_vld16(5'd1, 5'd0), 8'd40, 64'h30000, 64'(N16), VT16);
      issue(enc_vld16(5'd2, 5'd0), 8'd41, 64'h32000, 64'(N16), VT16);
      wait_idle(20000);
      check("T46 SEW16 operand loads raised no fault", fault_cnt == fc0);

      for (int unsigned k = 0; k < 6; k++) begin
        base = 32'h34000 + k * 32'h100;
        fc0  = fault_cnt;
        issue(enc_vcmp(CMP_F6[k], 5'd0, 5'd1, 5'd2), 8'(42 + k), 64'd0, 64'(N16), VT16);
        wait_idle(20000);
        check($sformatf("T46 SEW16 comparison %0d does not fault", k), fault_cnt == fc0);
        // Store the mask's 64 bytes: lane 0 elements 0..31 (SEW16, four per granule).
        issue(enc_vst16(5'd0, 5'd0), 8'(52 + k), 64'(base), 64'd32, VT16);
        wait_idle(20000);
        check($sformatf("T46 SEW16 mask store %0d does not fault", k), fault_cnt == fc0);
        for (int unsigned jb = 0; jb < MB16; jb++) begin
          exp_byte[jb] = '0;
          for (int unsigned ib = 0; ib < 8; ib++)
            if (t46_pred16(k, 8*jb + ib)) exp_byte[jb] = exp_byte[jb] | (8'h01 << ib);
        end
        ok = 1'b1; bad = 0; shown = 0;
        for (int unsigned jb = 0; jb < MB16; jb += 8) begin
          peek64(base + jb, w64);
          for (int unsigned ib = 0; ib < 8; ib++) begin
            if (w64[8*ib +: 8] !== exp_byte[jb + ib]) begin
              bad++;
              ok = 1'b0;
              if (shown < 4) begin
                $display("  T46 SEW16 cmp %0d byte %0d: got %h expected %h", k, jb + ib,
                         w64[8*ib +: 8], exp_byte[jb + ib]);
                shown++;
              end
            end
          end
        end
        check($sformatf("T46 SEW16 comparison %0d wrote the packed mask", k), ok);
      end

      // SEW8 inputs: 1024 elements = 1024 bytes, eight bytes per 64-bit word.
      for (int unsigned w = 0; w < N8/8; w++)
        poke64(32'h36000 + w*8,
               {t46_a8(8*w+7), t46_a8(8*w+6), t46_a8(8*w+5), t46_a8(8*w+4),
                t46_a8(8*w+3), t46_a8(8*w+2), t46_a8(8*w+1), t46_a8(8*w)});
      for (int unsigned w = 0; w < N8/8; w++)
        poke64(32'h38000 + w*8,
               {t46_b8(8*w+7), t46_b8(8*w+6), t46_b8(8*w+5), t46_b8(8*w+4),
                t46_b8(8*w+3), t46_b8(8*w+2), t46_b8(8*w+1), t46_b8(8*w)});
      for (int unsigned w = 0; w < (6*16); w++)
        poke64(32'h3A000 + w*8, 64'h5A5A_5A5A_5A5A_5A5A);

      fc0 = fault_cnt;
      issue(enc_vld8(5'd1, 5'd0), 8'd60, 64'h36000, 64'(N8), VT8);
      issue(enc_vld8(5'd2, 5'd0), 8'd61, 64'h38000, 64'(N8), VT8);
      wait_idle(20000);
      check("T46 SEW8 operand loads raised no fault", fault_cnt == fc0);

      for (int unsigned k = 0; k < 6; k++) begin
        base = 32'h3A000 + k * 32'h100;
        fc0  = fault_cnt;
        issue(enc_vcmp(CMP_F6[k], 5'd0, 5'd1, 5'd2), 8'(62 + k), 64'd0, 64'(N8), VT8);
        wait_idle(20000);
        check($sformatf("T46 SEW8 comparison %0d does not fault", k), fault_cnt == fc0);
        // Store the mask's 128 bytes: lane 0 elements 0..127 (SEW8, eight per granule).
        issue(enc_vst8(5'd0, 5'd0), 8'(72 + k), 64'(base), 64'd128, VT8);
        wait_idle(20000);
        check($sformatf("T46 SEW8 mask store %0d does not fault", k), fault_cnt == fc0);
        for (int unsigned jb = 0; jb < MB8; jb++) begin
          exp_byte[jb] = '0;
          for (int unsigned ib = 0; ib < 8; ib++)
            if (t46_pred8(k, 8*jb + ib)) exp_byte[jb] = exp_byte[jb] | (8'h01 << ib);
        end
        ok = 1'b1; bad = 0; shown = 0;
        for (int unsigned jb = 0; jb < MB8; jb += 8) begin
          peek64(base + jb, w64);
          for (int unsigned ib = 0; ib < 8; ib++) begin
            if (w64[8*ib +: 8] !== exp_byte[jb + ib]) begin
              bad++;
              ok = 1'b0;
              if (shown < 4) begin
                $display("  T46 SEW8 cmp %0d byte %0d: got %h expected %h", k, jb + ib,
                         w64[8*ib +: 8], exp_byte[jb + ib]);
                shown++;
              end
            end
          end
        end
        check($sformatf("T46 SEW8 comparison %0d wrote the packed mask", k), ok);
      end
    end


    // ------------------- T47 unified masked integer arithmetic (P0)
    //
    // The mask is v0, packed bit-per-element; vm = 0 must apply vma to active masked-off
    // elements and vta to the tail, and must never let the mask touch a tail element.  The
    // arithmetic is tested at all four widths, with all four vma/vta combinations, over a
    // partial last lane (so the tail spans part of one lane and the whole rest of it) and over
    // the full mask, including the multi-window SEW8 mask fetch.  The old destination contents
    // are unique per element, so preserved, agnostic and computed slots are distinguishable.
    begin
      localparam int unsigned T47_A    = 32'h20000;
      localparam int unsigned T47_B    = 32'h20400;
      localparam int unsigned T47_OLD  = 32'h20800;
      localparam int unsigned T47_OUT  = 32'h20C00;
      localparam int unsigned T47_MASK = 32'h21000;
      localparam int unsigned T47_OLDM = 32'h21400;
      localparam int unsigned T47_OUTM = 32'h21800;
      localparam logic [63:0] VT8_CONST = 64'h0000_0000_0000_0000;
      logic [63:0] outw [128];
      logic [63:0] moutw [16];
      logic [63:0] w64, wm, got64, want64, vt, vtbase;
      logic [31:0] vld1, vld2, vld3, vst3, opword;
      int unsigned sew, bpe, epw, vlmax, vla, mbytes, fc0, bad, shown;
      int unsigned i, w, e, ew, ww, sh, ti;
      int unsigned free_base;
      bit vma_sel, vta_sel;

      // ---- arithmetic at all widths and all four vma/vta policies
      for (int unsigned si = 0; si < 4; si++) begin
        case (si)
          0: begin sew = 64; vtbase = 64'h0000_0000_0000_0018; end
          1: begin sew = 32; vtbase = 64'h0000_0000_0000_0010; end
          2: begin sew = 16; vtbase = 64'h0000_0000_0000_0008; end
          default: begin sew = 8; vtbase = 64'h0000_0000_0000_0000; end
        endcase
        bpe   = sew / 8;
        epw   = 8 / bpe;
        vlmax = 128 * epw;
        vla   = vlmax - (vlmax / 8);
        mbytes = vlmax / 8;
        wm = t47_wmask(sew);
        case (si)
          0: begin
            vld1 = enc_vld(5'd1, 5'd0);  vld2 = enc_vld(5'd2, 5'd0);
            vld3 = enc_vld(5'd3, 5'd0);  vst3 = enc_vst(5'd3, 5'd0);
          end
          1: begin
            vld1 = enc_vld32(5'd1, 5'd0); vld2 = enc_vld32(5'd2, 5'd0);
            vld3 = enc_vld32(5'd3, 5'd0); vst3 = enc_vst32(5'd3, 5'd0);
          end
          2: begin
            vld1 = enc_vld16(5'd1, 5'd0); vld2 = enc_vld16(5'd2, 5'd0);
            vld3 = enc_vld16(5'd3, 5'd0); vst3 = enc_vst16(5'd3, 5'd0);
          end
          default: begin
            vld1 = enc_vld8(5'd1, 5'd0);  vld2 = enc_vld8(5'd2, 5'd0);
            vld3 = enc_vld8(5'd3, 5'd0);  vst3 = enc_vst8(5'd3, 5'd0);
          end
        endcase

        // Pack the A, B and old-destination values into the 1024-byte operand buffers.
        for (w = 0; w < 128; w++) begin
          w64 = 64'd0;
          for (e = 0; e < epw; e++) begin
            i = w * epw + e;
            w64 = w64 | (t47_a(sew, i) << (e * bpe * 8));
          end
          poke64(T47_A + w*8, w64);
          w64 = 64'd0;
          for (e = 0; e < epw; e++) begin
            i = w * epw + e;
            w64 = w64 | (t47_b(sew, i) << (e * bpe * 8));
          end
          poke64(T47_B + w*8, w64);
          w64 = 64'd0;
          for (e = 0; e < epw; e++) begin
            i = w * epw + e;
            w64 = w64 | (t47_old(sew, i) << (e * bpe * 8));
          end
          poke64(T47_OLD + w*8, w64);
        end
        // Packed mask bytes: bit i is byte i/8, bit i%8.  The rest of the load window is zero.
        for (w = 0; w < 128; w++) begin
          w64 = 64'd0;
          if (w < (mbytes / 8)) begin
            for (e = 0; e < 64; e++)
              if (t47_mask_bit(64*w + e)) w64[e] = 1'b1;
          end
          poke64(T47_MASK + w*8, w64);
        end

        fc0 = fault_cnt;
        issue(enc_vld8(5'd0, 5'd0), 8'd110, 64'(T47_MASK), 64'd1024, VT8_CONST);
        issue(vld1, 8'd111, 64'(T47_A), 64'(vlmax), vtbase);
        issue(vld2, 8'd112, 64'(T47_B), 64'(vlmax), vtbase);
        wait_idle(40000);
        check($sformatf("T47 SEW%0d operands and mask load cleanly", sew), fault_cnt == fc0);

        for (int unsigned pm = 0; pm < 4; pm++) begin
          vma_sel = (pm >= 2);
          vta_sel = ((pm % 2) != 0);
          vt = vtbase | (vta_sel ? 64'h40 : 64'h0) | (vma_sel ? 64'h80 : 64'h0);
          fc0 = fault_cnt;
          issue(vld3, 8'(120 + pm), 64'(T47_OLD), 64'(vlmax), vtbase);
          wait_idle(40000);
          issue(enc_opv_m(sxrv_pkg::F6_VADD, 3'b000, 5'd3, 5'd2, 5'd1),
                8'(130 + pm), 64'd0, 64'(vla), vt);
          wait_idle(40000);
          check($sformatf("T47 SEW%0d vma=%0d vta=%0d masked vadd does not fault",
                          sew, vma_sel, vta_sel), fault_cnt == fc0);
          issue(vst3, 8'(140 + pm), 64'(T47_OUT), 64'(vlmax), vtbase);
          wait_idle(40000);
          for (w = 0; w < 128; w++) peek64(T47_OUT + w*8, outw[w]);
          bad = 0; shown = 0;
          for (i = 0; i < vlmax; i++) begin
            ew = i % epw;
            ww = i / epw;
            sh = ew * bpe * 8;
            got64 = (outw[ww] >> sh) & wm;
            if (!((i >= vla) && vta_sel)) begin
              if (i >= vla) begin
                want64 = t47_old(sew, i);
              end else if (t47_mask_bit(i)) begin
                want64 = (t47_a(sew, i) + t47_b(sew, i)) & wm;
              end else begin
                want64 = vma_sel ? wm : t47_old(sew, i);
              end
              if (got64 !== want64) begin
                bad++;
                if (shown < 4) begin
                  $display("  T47 SEW%0d vma=%0d vta=%0d elem %0d: got %h want %h",
                           sew, vma_sel, vta_sel, i, got64, want64);
                  shown++;
                end
              end
            end
          end
          check($sformatf("T47 SEW%0d vma=%0d vta=%0d masked vadd matches policy",
                          sew, vma_sel, vta_sel), bad == 0);
        end

        // The scalar form on SEW32 exercises the .vx masked decode/uses_mask path too.
        if (si == 1) begin
          fc0 = fault_cnt;
          issue(vld3, 8'd150, 64'(T47_OLD), 64'(vlmax), vtbase);
          wait_idle(40000);
          issue(enc_vx_m(sxrv_pkg::F6_VADD, 5'd3, 5'd1, 5'd10),
                8'd151, 64'd7, 64'(vla), vtbase);
          wait_idle(40000);
          check("T47 SEW32 masked vadd.vx does not fault", fault_cnt == fc0);
          issue(vst3, 8'd152, 64'(T47_OUT), 64'(vlmax), vtbase);
          wait_idle(40000);
          for (w = 0; w < 128; w++) peek64(T47_OUT + w*8, outw[w]);
          bad = 0; shown = 0;
          for (i = 0; i < vlmax; i++) begin
            ew = i % epw;
            ww = i / epw;
            sh = ew * bpe * 8;
            got64 = (outw[ww] >> sh) & wm;
            if (i >= vla) want64 = t47_old(sew, i);
            else if (t47_mask_bit(i)) want64 = (t47_a(sew, i) + 64'd7) & wm;
            else want64 = t47_old(sew, i);
            if (got64 !== want64) begin
              bad++;
              if (shown < 4) begin
                $display("  T47 SEW32 masked vx elem %0d: got %h want %h",
                         i, got64, want64);
                shown++;
              end
            end
          end
          check("T47 SEW32 masked vadd.vx matches policy", bad == 0);
        end
      end

      // ---- masked compare with vma = 0 preserving old destination bits and vma = 1 writing ones
      for (int unsigned si = 0; si < 4; si++) begin
        case (si)
          0: begin sew = 64; vtbase = 64'h0000_0000_0000_0018; end
          1: begin sew = 32; vtbase = 64'h0000_0000_0000_0010; end
          2: begin sew = 16; vtbase = 64'h0000_0000_0000_0008; end
          default: begin sew = 8; vtbase = 64'h0000_0000_0000_0000; end
        endcase
        bpe = sew / 8; epw = 8 / bpe; vlmax = 128 * epw; mbytes = vlmax / 8;
        case (si)
          0: begin vld1 = enc_vld(5'd1, 5'd0); vld2 = enc_vld(5'd2, 5'd0); end
          1: begin vld1 = enc_vld32(5'd1, 5'd0); vld2 = enc_vld32(5'd2, 5'd0); end
          2: begin vld1 = enc_vld16(5'd1, 5'd0); vld2 = enc_vld16(5'd2, 5'd0); end
          default: begin vld1 = enc_vld8(5'd1, 5'd0); vld2 = enc_vld8(5'd2, 5'd0); end
        endcase
        // Operand buffers for the compare reference at this width.
        for (w = 0; w < 128; w++) begin
          w64 = 64'd0;
          for (e = 0; e < epw; e++) begin
            i = w * epw + e;
            w64 = w64 | (t47_cmp_a(sew, i) << (e * bpe * 8));
          end
          poke64(T47_A + w*8, w64);
          w64 = 64'd0;
          for (e = 0; e < epw; e++) begin
            i = w * epw + e;
            w64 = w64 | (t47_cmp_b(sew, i) << (e * bpe * 8));
          end
          poke64(T47_B + w*8, w64);
        end
        // Mask and old-destination mask bytes, in the first mbytes of the 1024-byte buffers.
        for (w = 0; w < 128; w++) begin
          w64 = 64'd0;
          if (w < (mbytes / 8)) begin
            for (e = 0; e < 64; e++)
              if (t47_mask_bit(64*w + e)) w64[e] = 1'b1;
          end
          poke64(T47_MASK + w*8, w64);
          w64 = 64'd0;
          if (w < (mbytes / 8)) begin
            for (e = 0; e < 64; e++)
              if (t47_oldmask_bit(64*w + e)) w64[e] = 1'b1;
          end
          poke64(T47_OLDM + w*8, w64);
        end

        fc0 = fault_cnt;
        issue(vld1, 8'd160, 64'(T47_A), 64'(vlmax), vtbase);
        issue(vld2, 8'd161, 64'(T47_B), 64'(vlmax), vtbase);
        issue(enc_vld8(5'd0, 5'd0), 8'd162, 64'(T47_MASK), 64'd1024, VT8_CONST);
        wait_idle(40000);
        check($sformatf("T47 SEW%0d compare operands and mask load cleanly", sew),
              fault_cnt == fc0);

        for (int unsigned vm_i = 0; vm_i < 2; vm_i++) begin
          vma_sel = (vm_i == 1);
          vt = vtbase | (vma_sel ? 64'h80 : 64'h0);
          fc0 = fault_cnt;
          issue(enc_vld8(5'd3, 5'd0), 8'(170 + vm_i), 64'(T47_OLDM), 64'd1024, VT8_CONST);
          wait_idle(40000);
          issue(enc_vcmp_m(sxrv_pkg::F6_VMSLT, 5'd3, 5'd1, 5'd2),
                8'(172 + vm_i), 64'd0, 64'(vlmax), vt);
          wait_idle(40000);
          check($sformatf("T47 SEW%0d masked compare vma=%0d does not fault", sew, vma_sel),
                fault_cnt == fc0);
          issue(enc_vst8(5'd3, 5'd0), 8'(174 + vm_i), 64'(T47_OUTM), 64'(mbytes),
                VT8_CONST);
          wait_idle(40000);
          for (w = 0; w < (mbytes / 8); w++) peek64(T47_OUTM + w*8, moutw[w]);
          bad = 0; shown = 0;
          for (i = 0; i < vlmax; i++) begin
            ww = i / 64;
            got64 = (moutw[ww] >> (i % 64)) & 64'd1;
            if (t47_mask_bit(i)) want64 = t47_pred(sew, i) ? 64'd1 : 64'd0;
            else want64 = vma_sel ? 64'd1 : (t47_oldmask_bit(i) ? 64'd1 : 64'd0);
            if (got64 !== want64) begin
              bad++;
              if (shown < 4) begin
                $display("  T47 SEW%0d masked cmp vma=%0d bit %0d: got %0d want %0d",
                         sew, vma_sel, i, got64[0], want64[0]);
                shown++;
              end
            end
          end
          check($sformatf("T47 SEW%0d masked compare vma=%0d policy matches", sew, vma_sel),
                bad == 0);
        end

        // vd == v0: old destination is the mask register itself.  Under vma=0 the inactive bits
        // keep old v0 (which is 0 where the mask bit is 0); under vma=1 they become ones.
        for (int unsigned vm_i = 0; vm_i < 2; vm_i++) begin
          vma_sel = (vm_i == 1);
          vt = vtbase | (vma_sel ? 64'h80 : 64'h0);
          fc0 = fault_cnt;
          issue(enc_vld8(5'd0, 5'd0), 8'(180 + vm_i), 64'(T47_MASK), 64'd1024, VT8_CONST);
          wait_idle(40000);
          issue(enc_vcmp_m(sxrv_pkg::F6_VMSLT, 5'd0, 5'd1, 5'd2),
                8'(182 + vm_i), 64'd0, 64'(vlmax), vt);
          wait_idle(40000);
          check($sformatf("T47 SEW%0d masked compare vd=v0 vma=%0d does not fault",
                          sew, vma_sel), fault_cnt == fc0);
          issue(enc_vst8(5'd0, 5'd0), 8'(184 + vm_i), 64'(T47_OUTM), 64'(mbytes),
                VT8_CONST);
          wait_idle(40000);
          for (w = 0; w < (mbytes / 8); w++) peek64(T47_OUTM + w*8, moutw[w]);
          bad = 0; shown = 0;
          for (i = 0; i < vlmax; i++) begin
            ww = i / 64;
            got64 = (moutw[ww] >> (i % 64)) & 64'd1;
            if (t47_mask_bit(i)) want64 = t47_pred(sew, i) ? 64'd1 : 64'd0;
            else want64 = vma_sel ? 64'd1 : 64'd0;
            if (got64 !== want64) begin
              bad++;
              if (shown < 4) begin
                $display("  T47 SEW%0d combine vd=v0 vma=%0d bit %0d: got %0d want %0d",
                         sew, vma_sel, i, got64[0], want64[0]);
                shown++;
              end
            end
          end
          check($sformatf("T47 SEW%0d combine vd=v0 vma=%0d policy matches", sew, vma_sel),
                bad == 0);
        end
      end

      // ---- v0 producer RAW ordering and mask prefetch completion:
      // a comparison writes v0, a masked add immediately consumes it, and a store reads the
      // result in one back-to-back burst.  The stale v0 (all ones) would give a different
      // result if the consumer did not wait for the producer and its mask prefetch.
      begin
        for (w = 0; w < 128; w++) begin
          poke64(T47_A + w*8, t47_a(64, w));
          poke64(T47_B + w*8, t47_b(64, w));
          poke64(T47_OLD + w*8, t47_old(64, w));
          poke64(T47_MASK + w*8, 64'hFFFF_FFFF_FFFF_FFFF);
        end
        issue(enc_vld8(5'd0, 5'd0), 8'd200, 64'(T47_MASK), 64'd1024, VT8_CONST);
        issue(enc_vld(5'd1, 5'd0), 8'd201, 64'(T47_A), 64'd128, 64'h18);
        issue(enc_vld(5'd2, 5'd0), 8'd202, 64'(T47_B), 64'd128, 64'h18);
        issue(enc_vld(5'd3, 5'd0), 8'd203, 64'(T47_OLD), 64'd128, 64'h18);
        wait_idle(40000);
        fc0 = fault_cnt;
        // Producer: vmslt.vv v0, v1, v2 at SEW64, vl=112.  Consumer: masked vadd v3=v2+v1
        // with vma=0/vta=0 at the same vl.  Store: vst v3 at vl=128.
        push(enc_vcmp(sxrv_pkg::F6_VMSLT, 5'd0, 5'd1, 5'd2),
             8'd210, 64'd0, 64'd112, 64'h18);
        push(enc_opv_m(sxrv_pkg::F6_VADD, 3'b000, 5'd3, 5'd2, 5'd1),
             8'd211, 64'd0, 64'd112, 64'h18);
        push(enc_vst(5'd3, 5'd0), 8'd212, 64'(T47_OUT), 64'd128, 64'h18);
        push_end();
        wait_idle(40000);
        check("T47 v0 producer RAW burst does not fault", fault_cnt == fc0);
        for (w = 0; w < 128; w++) peek64(T47_OUT + w*8, outw[w]);
        bad = 0; shown = 0;
        for (i = 0; i < 128; i++) begin
          got64 = outw[i];
          if (i >= 112) want64 = t47_old(64, i);
          else if (t47_lt_s(64, t47_b(64, i), t47_a(64, i)))
            want64 = (t47_a(64, i) + t47_b(64, i)) & 64'hFFFF_FFFF_FFFF_FFFF;
          else want64 = t47_old(64, i);
          if (got64 !== want64) begin
            bad++;
            if (shown < 4) begin
              $display("  T47 RAW elem %0d: got %h want %h", i, got64, want64);
              shown++;
            end
          end
        end
        check("T47 masked add observes the freshly produced v0 across the RAW burst", bad == 0);
      end

      // ---- masked floating-point faults precisely instead of executing unmasked
      begin
        fc0 = fault_cnt;
        opword = enc_opv_fp_m(sxrv_pkg::F6_VFADD, 5'd4, 5'd1, 5'd2);
        issue(opword, 8'd250, 64'd0, 64'd4, 64'h18);
        wait_idle(4000);
        repeat (4) @(negedge clk);
        check("T47 masked FP faults precisely at execution",
              (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
              (last_fault_tval[31:0] === opword) && (last_fault_id == 8'd250));
      end

      // ---- masked non-mask-destination vd == v0 is reserved; compares writing v0 are legal
      begin
        logic [63:0] mv0, mv1, mv2, mout;
        fc0 = fault_cnt;
        for (w = 0; w < 4; w++) begin
          poke64(T47_A + w*8, 64'd10 + w);
          poke64(T47_B + w*8, 64'd20 + w);
          poke64(T47_MASK + w*8, 64'hFFFF_FFFF_FFFF_FFFF);
        end
        issue(enc_vld8(5'd0, 5'd0), 8'd300, 64'(T47_MASK), 64'd1024, VT8_CONST);
        issue(enc_vld(5'd1, 5'd0), 8'd301, 64'(T47_A), 64'd4, 64'h18);
        issue(enc_vld(5'd2, 5'd0), 8'd302, 64'(T47_B), 64'd4, 64'h18);
        wait_idle(40000);
        check("T47 vd=v0 setup loads cleanly", fault_cnt == fc0);

        // vadd.vv v0,v1,v2,v0.t must be rejected as an illegal instruction.
        fc0 = fault_cnt;
        opword = enc_opv_m(sxrv_pkg::F6_VADD, 3'b000, 5'd0, 5'd1, 5'd2);
        issue(opword, 8'd303, 64'd0, 64'd4, 64'h18);
        wait_idle(40000);
        repeat (4) @(negedge clk);
        check("T47 masked vadd.vv with vd=v0 faults as illegal",
              (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
              (last_fault_tval[31:0] === opword) && (last_fault_id == 8'd303));

        // vmseq.vv v0,v1,v2,v0.t is a mask destination and stays legal; 10+w != 20+w for
        // all four active elements so the resulting low mask bits are zero.
        fc0 = fault_cnt;
        issue(enc_vld8(5'd0, 5'd0), 8'd304, 64'(T47_MASK), 64'd1024, VT8_CONST);
        issue(enc_vld(5'd1, 5'd0), 8'd305, 64'(T47_A), 64'd4, 64'h18);
        issue(enc_vld(5'd2, 5'd0), 8'd306, 64'(T47_B), 64'd4, 64'h18);
        wait_idle(40000);
        fc0 = fault_cnt;
        issue(enc_vcmp_m(sxrv_pkg::F6_VMSEQ, 5'd0, 5'd1, 5'd2),
              8'd310, 64'd0, 64'd4, 64'h18);
        wait_idle(40000);
        check("T47 masked vmseq.vv with vd=v0 is legal",
              fault_cnt == fc0);
        issue(enc_vst8(5'd0, 5'd0), 8'd311, 64'(T47_OUTM), 64'd4, VT8_CONST);
        wait_idle(40000);
        peek64(T47_OUTM, mout);
        check("T47 masked vmseq.vv vd=v0 writes the comparison mask",
              (mout[3:0] == 4'b0000));

        // Reload the all-ones mask (the compare just wrote zeros into v0's low bits) and the
        // source operands before the legal masked adds.
        issue(enc_vld8(5'd0, 5'd0), 8'd312, 64'(T47_MASK), 64'd1024, VT8_CONST);
        issue(enc_vld(5'd1, 5'd0), 8'd313, 64'(T47_A), 64'd4, 64'h18);
        issue(enc_vld(5'd2, 5'd0), 8'd314, 64'(T47_B), 64'd4, 64'h18);
        wait_idle(40000);
        fc0 = fault_cnt;
        issue(enc_opv_m(sxrv_pkg::F6_VADD, 3'b000, 5'd1, 5'd1, 5'd2),
              8'd320, 64'd0, 64'd4, 64'h18);
        wait_idle(40000);
        check("T47 masked vadd.vv with vd=v1 is legal", fault_cnt == fc0);
        issue(enc_vst(5'd1, 5'd0), 8'd321, 64'(T47_OUT), 64'd4, 64'h18);
        wait_idle(40000);
        peek64(T47_OUT, mv1);
        check("T47 masked vadd.vv vd=v1 computes the sum", (mv1 == 64'd30));
        issue(enc_opv_m(sxrv_pkg::F6_VADD, 3'b000, 5'd1, 5'd0, 5'd2),
              8'd322, 64'd0, 64'd4, 64'h18);
        wait_idle(40000);
        check("T47 masked vadd.vv with vs1=v0 is legal", fault_cnt == fc0);
        // Keep the declared temporaries used so the bench stays warning-free.
        mv0 = 64'd0; mv2 = 64'd0;
      end

      // ---- vl = 0 masked operation is a no-op and allocates no physical register
      begin
        for (w = 0; w < 128; w++) begin
          poke64(T47_OLD + w*8, t47_old(64, w));
          poke64(T47_MASK + w*8, 64'hFFFF_FFFF_FFFF_FFFF);
        end
        issue(enc_vld8(5'd0, 5'd0), 8'd260, 64'(T47_MASK), 64'd1024, VT8_CONST);
        issue(enc_vld(5'd3, 5'd0), 8'd261, 64'(T47_OLD), 64'd128, 64'h18);
        wait_idle(40000);
        fc0 = fault_cnt;
        free_base = free_pr;
        free_min_seen = free_pr;
        free_watch_en = 1'b1;
        push(enc_opv_m(sxrv_pkg::F6_VADD, 3'b000, 5'd3, 5'd2, 5'd1),
             8'd262, 64'd0, 64'd0, 64'h18);
        push(enc_vst(5'd3, 5'd0), 8'd263, 64'(T47_OUT), 64'd128, 64'h18);
        push_end();
        wait_idle(40000);
        repeat (4) @(negedge clk);
        free_watch_en = 1'b0;
        check("T47 masked vl=0 takes no physical register", free_min_seen == free_base);
        check("T47 masked vl=0 returns the free list", free_pr == free_base);
        check("T47 masked vl=0 does not fault", fault_cnt == fc0);
        for (w = 0; w < 128; w++) peek64(T47_OUT + w*8, outw[w]);
        bad = 0;
        for (i = 0; i < 128; i++)
          if (outw[i] !== t47_old(64, i)) bad++;
        check("T47 masked vl=0 preserves all destination elements", bad == 0);
      end
    end

    // ------------------- T48 vstart: prestart preservation, mask dest, vstart >= vl
    begin
      localparam int unsigned T48_A    = 32'h22000;
      localparam int unsigned T48_B    = 32'h22400;
      localparam int unsigned T48_OLD  = 32'h22800;
      localparam int unsigned T48_OUT  = 32'h22C00;
      localparam int unsigned T48_OLDM = 32'h23000;
      localparam int unsigned T48_OUTM = 32'h23400;
      logic [63:0] outw [8];
      logic [63:0] got, oldv, mout;
      int unsigned fc0, bad, i, free_base;
      bit [31:0] opword;
      logic [31:0] vld1, vld2, vld3, vst;

      for (i = 0; i < 8; i++) begin
        poke64(T48_A + i*8, 64'd100 + i);
        poke64(T48_B + i*8, 64'd1000 + i);
        poke64(T48_OLD + i*8, 64'hEE00 + i);
      end
      issue(enc_vld(5'd1, 5'd0), 8'd400, 64'(T48_A), 64'd8, 64'h18);
      issue(enc_vld(5'd2, 5'd0), 8'd401, 64'(T48_B), 64'd8, 64'h18);
      issue(enc_vld(5'd3, 5'd0), 8'd402, 64'(T48_OLD), 64'd8, 64'h18);
      wait_idle(40000);

      // vstart = 3 < vl = 8: elements 0..2 preserve old destination, 3..7 compute.
      fc0 = fault_cnt;
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b000, 5'd3, 5'd1, 5'd2),
            8'd405, 64'd0, 64'd8, 64'h18, 16'd3);
      wait_idle(40000);
      check("T48 vstart=3 vadd does not fault", fault_cnt == fc0);
      issue(enc_vst(5'd3, 5'd0), 8'd406, 64'(T48_OUT), 64'd8, 64'h18);
      wait_idle(40000);
      for (i = 0; i < 8; i++) peek64(T48_OUT + i*8, outw[i]);
      bad = 0;
      for (i = 0; i < 8; i++) begin
        got = outw[i];
        oldv = (i < 3) ? (64'hEE00 + i) : ((64'd100 + i) + (64'd1000 + i));
        if (got !== oldv) bad++;
      end
      check("T48 vstart=3 preserves prestart and computes the body", bad == 0);

      // vstart >= vl is a no-op that leaves the destination untouched (and allocates nothing).
      issue(enc_vld(5'd3, 5'd0), 8'd407, 64'(T48_OLD), 64'd8, 64'h18);
      wait_idle(40000);
      fc0 = fault_cnt;
      free_base = free_pr;
      free_min_seen = free_pr;
      free_watch_en = 1'b1;
      issue(enc_opv(sxrv_pkg::F6_VADD, 3'b000, 5'd3, 5'd1, 5'd2),
            8'd408, 64'd0, 64'd8, 64'h18, 16'd8);
      wait_idle(40000);
      free_watch_en = 1'b0;
      check("T48 vstart>=vl allocates no physical register and does not fault",
            (free_min_seen == free_base) && (fault_cnt == fc0));
      issue(enc_vst(5'd3, 5'd0), 8'd409, 64'(T48_OUT), 64'd8, 64'h18);
      wait_idle(40000);
      bad = 0;
      for (i = 0; i < 8; i++) begin
        peek64(T48_OUT + i*8, got);
        if (got !== (64'hEE00 + i)) bad++;
      end
      check("T48 vstart>=vl preserves every destination element", bad == 0);

      // Mask destination with nonzero vstart: bits 0..1 keep the old mask, bits 2..7 are
      // the comparison predicates.  Elements 0..7 of v1/v2 are equal only at even indices.
      for (i = 0; i < 8; i++) poke64(T48_A + i*8, (i == 1) ? 64'd103 : 64'd100);
      for (i = 0; i < 8; i++) poke64(T48_B + i*8, 64'd100);
      for (i = 0; i < 8; i++) poke64(T48_OLDM + i*8, (i == 0) ? 64'h0000_0000_0000_0002 : 64'd0);
      issue(enc_vld8(5'd3, 5'd0), 8'd410, 64'(T48_OLDM), 64'd64, 64'h0);
      issue(enc_vld(5'd1, 5'd0), 8'd411, 64'(T48_A), 64'd8, 64'h18);
      issue(enc_vld(5'd2, 5'd0), 8'd412, 64'(T48_B), 64'd8, 64'h18);
      wait_idle(40000);
      fc0 = fault_cnt;
      issue(enc_vcmp(sxrv_pkg::F6_VMSEQ, 5'd3, 5'd1, 5'd2),
            8'd413, 64'd0, 64'd8, 64'h18, 16'd2);
      wait_idle(40000);
      check("T48 compare with vstart=2 does not fault", fault_cnt == fc0);
      issue(enc_vst8(5'd3, 5'd0), 8'd414, 64'(T48_OUTM), 64'd8, 64'h0);
      wait_idle(40000);
      peek64(T48_OUTM, mout);
      // old bits 0..1 = 2'b10; predicates for elements 2..7: elems 2,4,6 equal? We set
      // element1=103, others 100 -> equal at 0,2,3,4,5,6,7; element 1 differs.
      // So new bits 2..7 are all 1. Result byte 0 = (old & 0x03) | (0xFC) = 0xFE.
      check("T48 mask destination preserves prestart bits and writes predicates from vstart",
            mout[7:0] == 8'hFE);

      // vstart >= vl on a mask destination leaves the entire old mask untouched.
      issue(enc_vld8(5'd3, 5'd0), 8'd415, 64'(T48_OLDM), 64'd64, 64'h0);
      wait_idle(40000);
      issue(enc_vcmp(sxrv_pkg::F6_VMSEQ, 5'd3, 5'd1, 5'd2),
            8'd416, 64'd0, 64'd8, 64'h18, 16'd8);
      wait_idle(40000);
      issue(enc_vst8(5'd3, 5'd0), 8'd417, 64'(T48_OUTM), 64'd64, 64'h0);
      wait_idle(40000);
      peek64(T48_OUTM, mout);
      check("T48 mask destination with vstart>=vl is a no-op", mout[7:0] == 8'h02);

      // vstart >= vl is also a no-op for unit-stride memory operations: a store writes
      // nothing and a load leaves the destination unchanged.
      for (i = 0; i < 8; i++) begin
        poke64(T48_A + i*8, 64'hAA00 + i);
        poke64(T48_OLD + i*8, 64'h5500 + i);
        poke64(T48_OUT + i*8, 64'hDEAD_BEEF_DEAD_0000 + i);
      end
      issue(enc_vld(5'd3, 5'd0), 8'd418, 64'(T48_OLD), 64'd8, 64'h18);
      wait_idle(40000);
      issue(enc_vst(5'd3, 5'd0), 8'd419, 64'(T48_OUT), 64'd8, 64'h18, 16'd8);
      wait_idle(40000);
      bad = 0;
      for (i = 0; i < 8; i++) begin
        peek64(T48_OUT + i*8, got);
        if (got !== (64'hDEAD_BEEF_DEAD_0000 + i)) bad++;
      end
      check("T48 a store with vstart>=vl writes no memory", bad == 0);
      issue(enc_vld(5'd3, 5'd0), 8'd420, 64'(T48_A), 64'd8, 64'h18, 16'd8);
      wait_idle(40000);
      issue(enc_vst(5'd3, 5'd0), 8'd421, 64'(T48_OUT), 64'd8, 64'h18);
      wait_idle(40000);
      bad = 0;
      for (i = 0; i < 8; i++) begin
        peek64(T48_OUT + i*8, got);
        if (got !== (64'h5500 + i)) bad++;
      end
      check("T48 a load with vstart>=vl leaves the destination unchanged", bad == 0);
    end

    // ------------------- T49 fixed-point group end to end (I3)
    // Executes every I3 operation at all four SEWs, with the sideband vxrm rotating through
    // the four rounding modes, and checks both the result elements and the sticky vxsat
    // event.  The buffers hold 64 words (512 bytes), so vl = 64*epw elements spans two lanes
    // at every width.
    begin
      localparam int unsigned T49_A    = 32'h24000;
      localparam int unsigned T49_B    = 32'h24400;
      localparam int unsigned T49_ACC  = 32'h24800;
      localparam int unsigned T49_OUT  = 32'h24C00;
      localparam int unsigned T49_MASK = 32'h25000;
      logic [63:0] outw, w64, av, bv, cv, scalar_val, exp_res, got_e;
      logic [64:0] ref65;
      logic [31:0] opword, vld1, vld2, vld3, vst3;
      logic [5:0]  f6;
      logic [2:0]  f3;
      logic [4:0]  imm;
      sxrv_int_pkg::alu_func_e fxf;
      int unsigned sew, bpe, epw, vla, w, e, i, opi, rm, bad, shown, fc0, tot_bad;
      int unsigned kind;  // 0 vv, 1 vx, 2 vi
      bit exp_sat, sat_seen;
      logic [63:0] mask_w, b_elem, vtbase;

      tot_bad = 0;
      for (int unsigned si = 0; si < 4; si++) begin
        case (si)
          0: begin sew = 64; vtbase = 64'h0000_0000_0000_0018; vld1 = enc_vld(5'd1, 5'd0);  vld2 = enc_vld(5'd2, 5'd0);  vld3 = enc_vld(5'd3, 5'd0);  vst3 = enc_vst(5'd3, 5'd0);  end
          1: begin sew = 32; vtbase = 64'h0000_0000_0000_0010; vld1 = enc_vld32(5'd1, 5'd0); vld2 = enc_vld32(5'd2, 5'd0); vld3 = enc_vld32(5'd3, 5'd0); vst3 = enc_vst32(5'd3, 5'd0); end
          2: begin sew = 16; vtbase = 64'h0000_0000_0000_0008; vld1 = enc_vld16(5'd1, 5'd0); vld2 = enc_vld16(5'd2, 5'd0); vld3 = enc_vld16(5'd3, 5'd0); vst3 = enc_vst16(5'd3, 5'd0); end
          default: begin sew = 8; vtbase = 64'h0000_0000_0000_0000; vld1 = enc_vld8(5'd1, 5'd0); vld2 = enc_vld8(5'd2, 5'd0); vld3 = enc_vld8(5'd3, 5'd0); vst3 = enc_vst8(5'd3, 5'd0); end
        endcase
        bpe = sew / 8; epw = 8 / bpe; vla = 64 * epw;
        case (si)
          0: f3 = 0;
          default: f3 = 0;
        endcase
        // Pack A, B and the old-destination accumulator into 64-word buffers.
        for (w = 0; w < 64; w++) begin
          w64 = 64'd0; cv = 64'd0;
          for (e = 0; e < epw; e++) begin
            i = w * epw + e;
            w64 = w64 | ((t49_val(sew, i, 0) & 64'hFFFF_FFFF_FFFF_FFFF) << (e * bpe * 8));
            cv  = cv  | ((t49_val(sew, i, 2) & 64'hFFFF_FFFF_FFFF_FFFF) << (e * bpe * 8));
          end
          poke64(T49_A + w*8, w64);
          w64 = 64'd0;
          for (e = 0; e < epw; e++) begin
            i = w * epw + e;
            w64 = w64 | ((t49_val(sew, i, 1) & 64'hFFFF_FFFF_FFFF_FFFF) << (e * bpe * 8));
          end
          poke64(T49_B + w*8, w64);
          poke64(T49_ACC + w*8, cv);
        end
        issue(vld1, 8'd180, 64'(T49_A), 64'(vla), vtbase);
        issue(vld2, 8'd181, 64'(T49_B), 64'(vla), vtbase);
        wait_idle(40000);
        scalar_val = 64'hFFFF_FFFF_FFFF_FFF5;

        for (opi = 0; opi < 17; opi++) begin
          kind = 0; imm = 5'd0; f6 = 6'h0; f3 = sxrv_pkg::F3_OPIVV; fxf = sxrv_int_pkg::AF_NONE;
          case (opi)
            0:  begin f6 = sxrv_pkg::F6_VSADDU; f3 = sxrv_pkg::F3_OPIVV;  fxf = sxrv_int_pkg::AF_VSADDU; kind = 0; end
            1:  begin f6 = sxrv_pkg::F6_VSADDU; f3 = sxrv_pkg::F3_OPIVI;  fxf = sxrv_int_pkg::AF_VSADDU; kind = 2; imm = 5'd5; end
            2:  begin f6 = sxrv_pkg::F6_VSADD;  f3 = sxrv_pkg::F3_OPIVV;  fxf = sxrv_int_pkg::AF_VSADD;  kind = 0; end
            3:  begin f6 = sxrv_pkg::F6_VSADD;  f3 = sxrv_pkg::F3_OPIVX;  fxf = sxrv_int_pkg::AF_VSADD;  kind = 1; end
            4:  begin f6 = sxrv_pkg::F6_VSSUBU; f3 = sxrv_pkg::F3_OPIVV;  fxf = sxrv_int_pkg::AF_VSSUBU; kind = 0; end
            5:  begin f6 = sxrv_pkg::F6_VSSUB;  f3 = sxrv_pkg::F3_OPIVV;  fxf = sxrv_int_pkg::AF_VSSUB;  kind = 0; end
            6:  begin f6 = sxrv_pkg::F6_VAADDU; f3 = sxrv_pkg::F3_OPMVV;  fxf = sxrv_int_pkg::AF_AADDU;  kind = 0; end
            7:  begin f6 = sxrv_pkg::F6_VAADDU; f3 = sxrv_pkg::F3_OPMVX;  fxf = sxrv_int_pkg::AF_AADDU;  kind = 1; end
            8:  begin f6 = sxrv_pkg::F6_VAADD;  f3 = sxrv_pkg::F3_OPMVV;  fxf = sxrv_int_pkg::AF_AADD;   kind = 0; end
            9:  begin f6 = sxrv_pkg::F6_VASUBU; f3 = sxrv_pkg::F3_OPMVV;  fxf = sxrv_int_pkg::AF_ASUBU;  kind = 0; end
            10: begin f6 = sxrv_pkg::F6_VASUB;  f3 = sxrv_pkg::F3_OPMVV;  fxf = sxrv_int_pkg::AF_ASUB;   kind = 0; end
            11: begin f6 = sxrv_pkg::F6_VSSRL;  f3 = sxrv_pkg::F3_OPIVV;  fxf = sxrv_int_pkg::AF_SSRL;   kind = 0; end
            12: begin f6 = sxrv_pkg::F6_VSSRL;  f3 = sxrv_pkg::F3_OPIVI;  fxf = sxrv_int_pkg::AF_SSRL;   kind = 2; imm = 5'd3; end
            13: begin f6 = sxrv_pkg::F6_VSSRA;  f3 = sxrv_pkg::F3_OPIVV;  fxf = sxrv_int_pkg::AF_SSRA;   kind = 0; end
            14: begin f6 = sxrv_pkg::F6_VSSRA;  f3 = sxrv_pkg::F3_OPIVI;  fxf = sxrv_int_pkg::AF_SSRA;   kind = 2; imm = 5'd5; end
            15: begin f6 = sxrv_pkg::F6_VSMUL;  f3 = sxrv_pkg::F3_OPIVV;  fxf = sxrv_int_pkg::AF_SMUL;   kind = 0; end
            default: begin f6 = sxrv_pkg::F6_VSMUL; f3 = sxrv_pkg::F3_OPIVX; fxf = sxrv_int_pkg::AF_SMUL; kind = 1; end
          endcase
          rm = opi % 4;
          vxrm = 2'(rm);
          // Clear vxsat.
          @(negedge clk); vxsat_clear = 1'b1; @(negedge clk); vxsat_clear = 1'b0; @(negedge clk);
          // Restore the old destination, run the operation, store the destination.
          fc0 = fault_cnt;
          issue(vld3, 8'd182, 64'(T49_ACC), 64'(vla), vtbase);
          case (kind)
            0: opword = enc_vvv(f6, f3, 5'd3, 5'd1, 5'd2);
            1: opword = enc_vvx(f6, f3, 5'd3, 5'd1, 5'd10);
            default: opword = enc_vvi(f6, f3, 5'd3, 5'd1, imm);
          endcase
          issue(opword, 8'd183, (kind == 1) ? scalar_val : 64'd0,
                64'(vla), vtbase);
          issue(vst3, 8'd184, 64'(T49_OUT), 64'(vla), vtbase);
          wait_idle(40000);
          repeat (2) @(negedge clk);
          bad = 0; shown = 0; exp_sat = 1'b0;
          mask_w = (sew == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << sew) - 64'd1);
          for (w = 0; w < 64; w++) begin
            peek64(T49_OUT + w*8, outw);
            for (e = 0; e < epw; e++) begin
              i = w * epw + e;
              av = t49_val(sew, i, 0);
              cv = t49_val(sew, i, 2);
              if (kind == 0)      bv = t49_val(sew, i, 1);
              else if (kind == 1) bv = scalar_val & mask_w;
              else                bv = 64'(imm) & mask_w;
              ref65 = t49_elem(av, bv, cv, sew, fxf, 2'(rm));
              exp_res = ref65[63:0] & mask_w;
              exp_sat = exp_sat | ref65[64];
              got_e = (outw >> (e * bpe * 8)) & mask_w;
              if (got_e !== exp_res) begin
                bad++;
                if (shown < 4) begin
                  $display("  T49 SEW%0d op%0d elem %0d: got %h want %h (a=%h b=%h acc=%h rm=%0d)",
                           sew, opi, i, got_e, exp_res, av, bv, cv, rm);
                  shown++;
                end
              end
            end
          end
          if (bad != 0) tot_bad++;
          if (fault_cnt != fc0) bad++;
          check($sformatf("T49 SEW%0d op %0d fixed-point result matches reference", sew, opi),
                bad == 0);
          check($sformatf("T49 SEW%0d op %0d vxsat event matches reference", sew, opi),
                vxsat == exp_sat);
        end
      end
      check("T49 fixed-point end-to-end result failures", tot_bad == 0);

      // All four vxrm modes explicitly on vaaddu.vv at SEW8.
      begin
        localparam int unsigned T49_VLA8 = 8;
        logic [63:0] ow;
        for (int unsigned rmi = 0; rmi < 4; rmi++) begin
          for (w = 0; w < 1; w++) poke64(T49_A, 64'hFF_E0_C0_80_7F_40_01_00);
          poke64(T49_B, 64'h01_20_40_80_01_80_FF_03);
          poke64(T49_ACC, 64'd0);
          poke64(T49_MASK, 64'd0);
          vxrm = 2'(rmi);
          @(negedge clk); vxsat_clear = 1'b1; @(negedge clk); vxsat_clear = 1'b0; @(negedge clk);
          issue(enc_vld8(5'd1, 5'd0), 8'd185, 64'(T49_A), 64'(T49_VLA8), 64'h0);
          issue(enc_vld8(5'd2, 5'd0), 8'd186, 64'(T49_B), 64'(T49_VLA8), 64'h0);
          issue(enc_vld8(5'd3, 5'd0), 8'd187, 64'(T49_ACC), 64'(T49_VLA8), 64'h0);
          issue(enc_vvv(sxrv_pkg::F6_VAADDU, sxrv_pkg::F3_OPMVV, 5'd3, 5'd1, 5'd2),
                8'd188, 64'd0, 64'(T49_VLA8), 64'h0);
          issue(enc_vst8(5'd3, 5'd0), 8'd189, 64'(T49_OUT), 64'(T49_VLA8), 64'h0);
          wait_idle(10000);
          peek64(T49_OUT, ow);
          bad = 0;
          for (e = 0; e < 8; e++) begin
            logic [7:0] ae, be;
            logic [64:0] r65;
            ae = 8'(64'hFF_E0_C0_80_7F_40_01_00 >> (e*8));
            be = 8'(64'h01_20_40_80_01_80_FF_03 >> (e*8));
            r65 = t49_elem(64'(ae), 64'(be), 64'd0, 8, sxrv_int_pkg::AF_AADDU, 2'(rmi));
            if (8'(ow >> (e*8)) !== r65[7:0]) bad++;
          end
          check($sformatf("T49 SEW8 vaaddu vxrm=%0d matches reference", rmi), bad == 0);
        end
      end

      // Inactive masked elements must not set vxsat: put the overflowing bytes in the
      // masked-off positions, then activate those positions and see the flag appear.
      begin
        logic [63:0] ow, exp;
        // A/B bytes: odd elements 0x10+0x10 (no overflow), even elements 0xFF+0x01 (overflow).
        w64 = 64'd0;
        for (e = 0; e < 8; e++) w64 = w64 | ((e % 2 == 0 ? 64'hFF : 64'h10) << (e*8));
        poke64(T49_A, w64);
        w64 = 64'd0;
        for (e = 0; e < 8; e++) w64 = w64 | ((e % 2 == 0 ? 64'h01 : 64'h10) << (e*8));
        poke64(T49_B, w64);
        poke64(T49_ACC, {8{8'hEE}});
        // mask 0xAA: only odd elements active.
        poke64(T49_MASK, 64'h0000_0000_0000_00AA);
        vxrm = 2'b00;
        @(negedge clk); vxsat_clear = 1'b1; @(negedge clk); vxsat_clear = 1'b0; @(negedge clk);
        issue(enc_vld8(5'd0, 5'd0), 8'd190, 64'(T49_MASK), 64'd8, 64'h0);
        issue(enc_vld8(5'd1, 5'd0), 8'd191, 64'(T49_A), 64'd8, 64'h0);
        issue(enc_vld8(5'd2, 5'd0), 8'd192, 64'(T49_B), 64'd8, 64'h0);
        issue(enc_vld8(5'd3, 5'd0), 8'd193, 64'(T49_ACC), 64'd8, 64'h0);
        issue(enc_vvv_m(sxrv_pkg::F6_VSADDU, sxrv_pkg::F3_OPIVV, 5'd3, 5'd1, 5'd2),
              8'd194, 64'd0, 64'd8, 64'h0);
        issue(enc_vst8(5'd3, 5'd0), 8'd195, 64'(T49_OUT), 64'd8, 64'h0);
        wait_idle(20000);
        repeat (2) @(negedge clk);
        peek64(T49_OUT, ow);
        exp = 64'd0;
        for (e = 0; e < 8; e++) exp = exp | ((e % 2 == 1 ? 64'h20 : 64'hEE) << (e*8));
        check("T49 masked vsaddu inactive overflow does not set vxsat",
              (ow === exp) && (vxsat === 1'b0));
        // Activate the even elements (mask 0x55): the overflow is now computed and vxsat sets.
        @(negedge clk); vxsat_clear = 1'b1; @(negedge clk); vxsat_clear = 1'b0; @(negedge clk);
        poke64(T49_MASK, 64'h0000_0000_0000_0055);
        issue(enc_vld8(5'd0, 5'd0), 8'd196, 64'(T49_MASK), 64'd8, 64'h0);
        issue(enc_vld8(5'd3, 5'd0), 8'd197, 64'(T49_ACC), 64'd8, 64'h0);
        issue(enc_vvv_m(sxrv_pkg::F6_VSADDU, sxrv_pkg::F3_OPIVV, 5'd3, 5'd1, 5'd2),
              8'd198, 64'd0, 64'd8, 64'h0);
        issue(enc_vst8(5'd3, 5'd0), 8'd199, 64'(T49_OUT), 64'd8, 64'h0);
        wait_idle(20000);
        repeat (2) @(negedge clk);
        peek64(T49_OUT, ow);
        exp = 64'd0;
        for (e = 0; e < 8; e++) exp = exp | ((e % 2 == 0 ? 64'hFF : 64'hEE) << (e*8));
        check("T49 masked vsaddu active overflow sets vxsat and saturates",
              (ow === exp) && (vxsat === 1'b1));
        // vxsat is sticky across a retiring non-saturating instruction until cleared.
        issue(enc_vld8(5'd1, 5'd0), 8'd205, 64'(T49_A), 64'd8, 64'h0);
        issue(enc_vld8(5'd2, 5'd0), 8'd206, 64'(T49_B), 64'd8, 64'h0);
        issue(enc_vvv(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd4, 5'd1, 5'd2),
              8'd207, 64'd0, 64'd8, 64'h0);
        wait_idle(20000);
        repeat (2) @(negedge clk);
        check("T49 vxsat remains sticky across a non-saturating instruction",
              vxsat === 1'b1);
        @(negedge clk); vxsat_clear = 1'b1; @(negedge clk); vxsat_clear = 1'b0; @(negedge clk);
        check("T49 vxsat clears on software clear", vxsat === 1'b0);

        // Prestart overflow must not set vxsat: element 0 overflows, elements 1..7 do not,
        // and vstart=1 skips it; the prestart byte keeps the old destination.
        w64 = 64'd0;
        for (e = 0; e < 8; e++) w64 = w64 | ((e == 0 ? 64'hFF : 64'h10) << (e*8));
        poke64(T49_A, w64);
        w64 = 64'd0;
        for (e = 0; e < 8; e++) w64 = w64 | ((e == 0 ? 64'h01 : 64'h10) << (e*8));
        poke64(T49_B, w64);
        poke64(T49_ACC, {8{8'hEE}});
        issue(enc_vld8(5'd1, 5'd0), 8'd208, 64'(T49_A), 64'd8, 64'h0);
        issue(enc_vld8(5'd2, 5'd0), 8'd209, 64'(T49_B), 64'd8, 64'h0);
        issue(enc_vld8(5'd3, 5'd0), 8'd210, 64'(T49_ACC), 64'd8, 64'h0);
        wait_idle(20000);
        @(negedge clk); vxsat_clear = 1'b1; @(negedge clk); vxsat_clear = 1'b0; @(negedge clk);
        issue(enc_vvv(sxrv_pkg::F6_VSADDU, sxrv_pkg::F3_OPIVV, 5'd3, 5'd1, 5'd2),
              8'd211, 64'd0, 64'd8, 64'h0, 16'd1);
        issue(enc_vst8(5'd3, 5'd0), 8'd212, 64'(T49_OUT), 64'd8, 64'h0);
        wait_idle(20000);
        repeat (2) @(negedge clk);
        peek64(T49_OUT, ow);
        exp = 64'd0;
        for (e = 0; e < 8; e++) exp = exp | ((e == 0 ? 64'hEE : 64'h20) << (e*8));
        check("T49 vstart prestart overflow preserves old byte and does not set vxsat",
              (ow === exp) && (vxsat === 1'b0));
      end
    end

    // ------------------- T50 integer multiply group end to end (I4)
    // vmul/vmulh/vmulhu/vmulhsu and the multiply-accumulate forms at all four widths,
    // against the same per-element reference (including mixed signed/unsigned high products
    // and the old-destination read of vmacc/vnmsac/vmadd/vnmsub).
    begin
      localparam int unsigned T50_A   = 32'h25400;
      localparam int unsigned T50_B   = 32'h25800;
      localparam int unsigned T50_ACC = 32'h25C00;
      localparam int unsigned T50_OUT = 32'h26000;
      logic [63:0] outw, w64, av, bv, cv, scalar_val, exp_res, got_e, mask_w, vtbase;
      logic [64:0] ref65;
      logic [31:0] opword, vld1, vld2, vld3, vst3;
      logic [5:0]  f6;
      logic [2:0]  f3;
      sxrv_int_pkg::alu_func_e fxf;
      int unsigned sew, bpe, epw, vla, w, e, i, opi, bad, shown, fc0;
      int unsigned kind;  // 0 vv, 1 vx
      bit exp_sat;

      for (int unsigned si = 0; si < 4; si++) begin
        case (si)
          0: begin sew = 64; vtbase = 64'h18; vld1 = enc_vld(5'd1, 5'd0);   vld2 = enc_vld(5'd2, 5'd0);   vld3 = enc_vld(5'd3, 5'd0);   vst3 = enc_vst(5'd3, 5'd0);   end
          1: begin sew = 32; vtbase = 64'h10; vld1 = enc_vld32(5'd1, 5'd0); vld2 = enc_vld32(5'd2, 5'd0); vld3 = enc_vld32(5'd3, 5'd0); vst3 = enc_vst32(5'd3, 5'd0); end
          2: begin sew = 16; vtbase = 64'h08; vld1 = enc_vld16(5'd1, 5'd0); vld2 = enc_vld16(5'd2, 5'd0); vld3 = enc_vld16(5'd3, 5'd0); vst3 = enc_vst16(5'd3, 5'd0); end
          default: begin sew = 8; vtbase = 64'h00; vld1 = enc_vld8(5'd1, 5'd0); vld2 = enc_vld8(5'd2, 5'd0); vld3 = enc_vld8(5'd3, 5'd0); vst3 = enc_vst8(5'd3, 5'd0); end
        endcase
        bpe = sew / 8; epw = 8 / bpe; vla = 64 * epw;
        for (w = 0; w < 64; w++) begin
          w64 = 64'd0; cv = 64'd0;
          for (e = 0; e < epw; e++) begin
            i = w * epw + e;
            w64 = w64 | ((t49_val(sew, i, 0) & 64'hFFFF_FFFF_FFFF_FFFF) << (e * bpe * 8));
            cv  = cv  | ((t49_val(sew, i, 2) & 64'hFFFF_FFFF_FFFF_FFFF) << (e * bpe * 8));
          end
          poke64(T50_A + w*8, w64);
          w64 = 64'd0;
          for (e = 0; e < epw; e++) begin
            i = w * epw + e;
            w64 = w64 | ((t49_val(sew, i, 1) & 64'hFFFF_FFFF_FFFF_FFFF) << (e * bpe * 8));
          end
          poke64(T50_B + w*8, w64);
          poke64(T50_ACC + w*8, cv);
        end
        issue(vld1, 8'd200, 64'(T50_A), 64'(vla), vtbase);
        issue(vld2, 8'd201, 64'(T50_B), 64'(vla), vtbase);
        wait_idle(40000);
        scalar_val = 64'hFFFF_FFFF_FFFF_FFFB;
        vxrm = 2'b00;

        for (opi = 0; opi < 12; opi++) begin
          kind = 0; f6 = 6'h0; f3 = sxrv_pkg::F3_OPMVV; fxf = sxrv_int_pkg::AF_NONE;
          case (opi)
            0:  begin f6 = sxrv_pkg::F6_VMUL;    f3 = sxrv_pkg::F3_OPMVV; fxf = sxrv_int_pkg::AF_MUL;    kind = 0; end
            1:  begin f6 = sxrv_pkg::F6_VMUL;    f3 = sxrv_pkg::F3_OPMVX; fxf = sxrv_int_pkg::AF_MUL;    kind = 1; end
            2:  begin f6 = sxrv_pkg::F6_VMULHU;  f3 = sxrv_pkg::F3_OPMVV; fxf = sxrv_int_pkg::AF_MULHU;  kind = 0; end
            3:  begin f6 = sxrv_pkg::F6_VMULH;   f3 = sxrv_pkg::F3_OPMVV; fxf = sxrv_int_pkg::AF_MULH;   kind = 0; end
            4:  begin f6 = sxrv_pkg::F6_VMULHSU; f3 = sxrv_pkg::F3_OPMVV; fxf = sxrv_int_pkg::AF_MULHSU; kind = 0; end
            5:  begin f6 = sxrv_pkg::F6_VMULHSU; f3 = sxrv_pkg::F3_OPMVX; fxf = sxrv_int_pkg::AF_MULHSU; kind = 1; end
            6:  begin f6 = sxrv_pkg::F6_VMACC;   f3 = sxrv_pkg::F3_OPMVV; fxf = sxrv_int_pkg::AF_MACC;   kind = 0; end
            7:  begin f6 = sxrv_pkg::F6_VMACC;   f3 = sxrv_pkg::F3_OPMVX; fxf = sxrv_int_pkg::AF_MACC;   kind = 1; end
            8:  begin f6 = sxrv_pkg::F6_VNMSAC;  f3 = sxrv_pkg::F3_OPMVV; fxf = sxrv_int_pkg::AF_NMSAC;  kind = 0; end
            9:  begin f6 = sxrv_pkg::F6_VMADD;   f3 = sxrv_pkg::F3_OPMVV; fxf = sxrv_int_pkg::AF_MADD;   kind = 0; end
            10: begin f6 = sxrv_pkg::F6_VMADD;   f3 = sxrv_pkg::F3_OPMVX; fxf = sxrv_int_pkg::AF_MADD;   kind = 1; end
            default: begin f6 = sxrv_pkg::F6_VNMSUB; f3 = sxrv_pkg::F3_OPMVV; fxf = sxrv_int_pkg::AF_NMSUB; kind = 0; end
          endcase
          @(negedge clk); vxsat_clear = 1'b1; @(negedge clk); vxsat_clear = 1'b0; @(negedge clk);
          fc0 = fault_cnt;
          issue(vld3, 8'd202, 64'(T50_ACC), 64'(vla), vtbase);
          if (kind == 0) opword = enc_vvv(f6, f3, 5'd3, 5'd1, 5'd2);
          else           opword = enc_vvx(f6, f3, 5'd3, 5'd1, 5'd10);
          issue(opword, 8'd203, (kind == 1) ? scalar_val : 64'd0, 64'(vla), vtbase);
          issue(vst3, 8'd204, 64'(T50_OUT), 64'(vla), vtbase);
          wait_idle(40000);
          repeat (2) @(negedge clk);
          bad = 0; shown = 0; exp_sat = 1'b0;
          mask_w = (sew == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << sew) - 64'd1);
          for (w = 0; w < 64; w++) begin
            peek64(T50_OUT + w*8, outw);
            for (e = 0; e < epw; e++) begin
              i = w * epw + e;
              av = t49_val(sew, i, 0);
              cv = t49_val(sew, i, 2);
              if (kind == 0) bv = t49_val(sew, i, 1);
              else           bv = scalar_val & mask_w;
              ref65 = t49_elem(av, bv, cv, sew, fxf, 2'b00);
              exp_res = ref65[63:0] & mask_w;
              exp_sat = exp_sat | ref65[64];
              got_e = (outw >> (e * bpe * 8)) & mask_w;
              if (got_e !== exp_res) begin
                bad++;
                if (shown < 4) begin
                  $display("  T50 SEW%0d op%0d elem %0d: got %h want %h (a=%h b=%h acc=%h)",
                           sew, opi, i, got_e, exp_res, av, bv, cv);
                  shown++;
                end
              end
            end
          end
          if (fault_cnt != fc0) bad++;
          check($sformatf("T50 SEW%0d op %0d multiply result matches reference", sew, opi),
                bad == 0);
          check($sformatf("T50 SEW%0d op %0d does not set vxsat", sew, opi),
                (vxsat == 1'b0) && !exp_sat);
        end
      end
    end

    // ------------------- T51 kill during a fixed-point op and CSR recovery
    begin
      localparam int unsigned T51_A   = 32'h26400;
      localparam int unsigned T51_B   = 32'h26800;
      localparam int unsigned T51_OLD = 32'h26C00;
      localparam int unsigned T51_OUT = 32'h27000;
      logic [63:0] ov, got;
      int unsigned w, fc0, kills0, bad;
      bit busy_at_kill;
      for (w = 0; w < 128; w++) begin
        poke64(T51_A + w*8, 64'hFFFF_FFFF_FFFF_FFFF);
        poke64(T51_B + w*8, 64'd1);
        poke64(T51_OLD + w*8, 64'h1234_0000_0000_0000 + w);
        poke64(T51_OUT + w*8, 64'd0);
      end
      issue(enc_vld(5'd1, 5'd0), 8'd220, 64'(T51_A), 64'd128, 64'h18);
      issue(enc_vld(5'd2, 5'd0), 8'd221, 64'(T51_B), 64'd128, 64'h18);
      issue(enc_vld(5'd3, 5'd0), 8'd222, 64'(T51_OLD), 64'd128, 64'h18);
      wait_idle(40000);
      @(negedge clk); vxsat_clear = 1'b1; @(negedge clk); vxsat_clear = 1'b0; @(negedge clk);
      fc0 = fault_cnt;
      // Start a saturating op with nonzero vstart, then kill it while it is walking.
      issue(enc_vvv(sxrv_pkg::F6_VSADDU, sxrv_pkg::F3_OPIVV, 5'd3, 5'd1, 5'd2),
            8'd223, 64'd0, 64'd128, 64'h18, 16'd1);
      busy_at_kill = 1'b0;
      for (int unsigned n = 0; n < 200; n++) begin
        @(negedge clk);
        if (dut.i_backend.i_vfu.busy_o) begin busy_at_kill = 1'b1; break; end
      end
      kills0 = kill_cycles;
      tb_flush = 1'b1;
      @(negedge clk);
      tb_flush = 1'b0;
      wait_idle(40000);
      repeat (4) @(negedge clk);
      check("T51 the saturating operation was in flight before the redirect",
            busy_at_kill && (kill_cycles > kills0));
      check("T51 the kill produced no fault and no vxsat update",
            (fault_cnt == fc0) && (vxsat === 1'b0));
      check("T51 the speculative and architectural vector CSRs agree after the kill",
            (dut.i_seq.i_vcsr.vl_spec_o == dut.i_seq.i_vcsr.vl_arch_o) &&
            (dut.i_seq.i_vcsr.vtype_spec_o == dut.i_seq.i_vcsr.vtype_arch_o));
      // The architectural destination must still be the old value the load committed.
      issue(enc_vst(5'd3, 5'd0), 8'd224, 64'(T51_OUT), 64'd128, 64'h18);
      wait_idle(40000);
      bad = 0;
      for (w = 0; w < 128; w++) begin
        peek64(T51_OUT + w*8, got);
        if (got !== (64'h1234_0000_0000_0000 + w)) bad++;
      end
      check("T51 a killed vstart instruction leaves the destination untouched", bad == 0);
      // A subsequent normal vstart=0 saturating op runs and sets vxsat.
      issue(enc_vvv(sxrv_pkg::F6_VSADDU, sxrv_pkg::F3_OPIVV, 5'd3, 5'd1, 5'd2),
            8'd225, 64'd0, 64'd128, 64'h18, 16'd0);
      wait_idle(40000);
      repeat (4) @(negedge clk);
      check("T51 a subsequent vstart=0 saturating op sets vxsat", vxsat === 1'b1);
      issue(enc_vst(5'd3, 5'd0), 8'd226, 64'(T51_OUT), 64'd128, 64'h18);
      wait_idle(40000);
      peek64(T51_OUT, got);
      check("T51 the subsequent saturating op computes the saturated value",
            got === 64'hFFFF_FFFF_FFFF_FFFF);
      @(negedge clk); vxsat_clear = 1'b1; @(negedge clk); vxsat_clear = 1'b0; @(negedge clk);
      check("T51 vxsat can be cleared after the recovery", vxsat === 1'b0);
    end

    // ------------------- T52 mask cache reuse and prefetch performance counters
    // Two masked adds using the same physical v0 reuse the 256-byte mask cache: the second
    // operation must hit and issue no additional drain window.  Replacing v0 with a new mask
    // invalidates via the physical-register free/reuse path, and a redirect/exception recovery
    // invalidates via flush; both force a refetch and the new mask must take effect.
    begin
      localparam int unsigned T52_A    = 32'h28000;
      localparam int unsigned T52_B    = 32'h28400;
      localparam int unsigned T52_OLD  = 32'h28800;
      localparam int unsigned T52_OUT  = 32'h28C00;
      localparam int unsigned T52_MASK = 32'h29000;
      localparam logic [63:0] VT_MASK  = 64'h0000_0000_0000_0058; // SEW64, vta=1, vma=0
      logic [63:0] got, a_v;
      int unsigned i, bad, ops0, hits0, win0, busy0, inv0;
      int unsigned ops1, hits1, win1, inv1, busy1, busy2;
      logic [31:0] opword;

      for (i = 0; i < 8; i++) begin
        poke64(T52_A + i*8, 64'h1000_0000_0000_0000 + i);
        poke64(T52_B + i*8, 64'h2000_0000_0000_0000 + i);
        poke64(T52_OLD + i*8, 64'hEE00_0000_0000_0000 + i);
        poke64(T52_OUT + i*8, 64'd0);
      end
      // Mask A: all 128 bits set (two 64-bit words cover the 4-lane core's SEW64 mask).
      poke64(T52_MASK, 64'hFFFF_FFFF_FFFF_FFFF);
      poke64(T52_MASK + 8, 64'hFFFF_FFFF_FFFF_FFFF);
      for (i = 2; i < 8; i++) poke64(T52_MASK + i*8, 64'd0);

      issue(enc_vld8(5'd0, 5'd0), 8'd270, 64'(T52_MASK), 64'd64, 64'h0);
      issue(enc_vld(5'd1, 5'd0), 8'd271, 64'(T52_A), 64'd8, 64'h18);
      issue(enc_vld(5'd2, 5'd0), 8'd272, 64'(T52_B), 64'd8, 64'h18);
      issue(enc_vld(5'd3, 5'd0), 8'd273, 64'(T52_OLD), 64'd8, 64'h18);
      wait_idle(40000);
      @(negedge clk);
      ops0 = perf_mask_ops; hits0 = perf_mask_hits; win0 = perf_mask_windows;
      busy0 = perf_mask_busy; inv0 = perf_mask_inval;
      bad = 0;

      // First masked add: cache miss, one v0 fetch, result uses all-active mask.
      opword = enc_vvv_m(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd3, 5'd1, 5'd2);
      issue(enc_vld(5'd3, 5'd0), 8'd274, 64'(T52_OLD), 64'd8, 64'h18);
      issue(opword, 8'd275, 64'd0, 64'd8, VT_MASK);
      issue(enc_vst(5'd3, 5'd0), 8'd276, 64'(T52_OUT), 64'd8, 64'h18);
      wait_idle(40000);
      repeat (2) @(negedge clk);
      for (i = 0; i < 8; i++) begin
        peek64(T52_OUT + i*8, got);
        if (got !== ((64'h1000_0000_0000_0000 + i) + (64'h2000_0000_0000_0000 + i)))
          bad++;
      end
      ops1 = perf_mask_ops; hits1 = perf_mask_hits; win1 = perf_mask_windows;
      busy1 = perf_mask_busy;
      check("T52 first masked add on a cold cache computes correctly and misses",
            (bad == 0) && (ops1 == ops0 + 1) && (hits1 == hits0) && (win1 > win0));

      // Second masked add with the same v0: cache hit, no additional drain window.
      opword = enc_vvv_m(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd3, 5'd1, 5'd2);
      issue(enc_vld(5'd3, 5'd0), 8'd277, 64'(T52_OLD), 64'd8, 64'h18);
      issue(opword, 8'd278, 64'd0, 64'd8, VT_MASK);
      issue(enc_vst(5'd3, 5'd0), 8'd279, 64'(T52_OUT), 64'd8, 64'h18);
      wait_idle(40000);
      repeat (2) @(negedge clk);
      bad = 0;
      for (i = 0; i < 8; i++) begin
        peek64(T52_OUT + i*8, got);
        if (got !== ((64'h1000_0000_0000_0000 + i) + (64'h2000_0000_0000_0000 + i)))
          bad++;
      end
      busy2 = perf_mask_busy;
      check("T52 second masked add hits the mask cache with no extra drain window",
            (bad == 0) && (perf_mask_ops == ops1 + 1) &&
            (perf_mask_hits == hits1 + 1) && (perf_mask_windows == win1));
      check("T52 a cache hit spends fewer prefetch-busy cycles than a miss",
            (busy2 > busy1) && ((busy2 - busy1) < (busy1 - busy0)));

      // Replace v0 with a new mask (bits 0 and 2 set). The old v0 physical register is freed
      // and the new mask must be refetched and used; inactive elements preserve old v3.
      poke64(T52_MASK, 64'h0000_0000_0000_0005);
      poke64(T52_MASK + 8, 64'd0);
      for (i = 2; i < 8; i++) poke64(T52_MASK + i*8, 64'd0);
      issue(enc_vld8(5'd0, 5'd0), 8'd280, 64'(T52_MASK), 64'd64, 64'h0);
      wait_idle(40000);
      @(negedge clk);
      inv1 = perf_mask_inval;
      check("T52 freeing/replacing v0 invalidates the mask cache entry", inv1 > inv0);
      opword = enc_vvv_m(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd3, 5'd1, 5'd2);
      issue(enc_vld(5'd3, 5'd0), 8'd281, 64'(T52_OLD), 64'd8, 64'h18);
      issue(opword, 8'd282, 64'd0, 64'd8, VT_MASK);
      issue(enc_vst(5'd3, 5'd0), 8'd283, 64'(T52_OUT), 64'd8, 64'h18);
      wait_idle(40000);
      repeat (2) @(negedge clk);
      bad = 0;
      for (i = 0; i < 8; i++) begin
        peek64(T52_OUT + i*8, got);
        if (i == 0 || i == 2)
          a_v = (64'h1000_0000_0000_0000 + i) + (64'h2000_0000_0000_0000 + i);
        else
          a_v = 64'hEE00_0000_0000_0000 + i;
        if (got !== a_v) bad++;
      end
      check("T52 a replaced v0 mask misses, refetches, and applies the new predicate",
            (bad == 0) && (perf_mask_ops == ops1 + 2) &&
            (perf_mask_hits == hits1 + 1) && (perf_mask_windows > win1));

      // Flush/exception recovery invalidates the cached entry even if v0's architectural
      // mapping survives; the next use must refetch and still compute the new mask.
      wait_idle(40000);
      @(negedge clk);
      inv1 = perf_mask_inval;
      tb_flush = 1'b1;
      @(negedge clk);
      tb_flush = 1'b0;
      repeat (4) @(negedge clk);
      wait_idle(40000);
      @(negedge clk);
      check("T52 a redirect/flush invalidates the mask cache", perf_mask_inval > inv1);
      ops0 = perf_mask_ops; hits0 = perf_mask_hits; win0 = perf_mask_windows;
      issue(enc_vld(5'd3, 5'd0), 8'd284, 64'(T52_OLD), 64'd8, 64'h18);
      issue(opword, 8'd285, 64'd0, 64'd8, VT_MASK);
      issue(enc_vst(5'd3, 5'd0), 8'd286, 64'(T52_OUT), 64'd8, 64'h18);
      wait_idle(40000);
      repeat (2) @(negedge clk);
      bad = 0;
      for (i = 0; i < 8; i++) begin
        peek64(T52_OUT + i*8, got);
        if (i == 0 || i == 2)
          a_v = (64'h1000_0000_0000_0000 + i) + (64'h2000_0000_0000_0000 + i);
        else
          a_v = 64'hEE00_0000_0000_0000 + i;
        if (got !== a_v) bad++;
      end
      check("T52 after flush the next masked add misses and is correct",
            (bad == 0) &&
            (perf_mask_ops == ops0 + 1) && (perf_mask_hits == hits0) &&
            (perf_mask_windows > win0));

      // Fault recovery (the precise trap path, not just an external redirect) also
      // invalidates the cached entry. The faulting instruction must not disturb the
      // committed v0 mapping, and the next masked add must miss/refetch correctly.
      wait_idle(40000);
      @(negedge clk);
      inv1 = perf_mask_inval;
      issue(32'hbe12b157, 8'd287, 64'd0, 64'd4, 64'h18); // vnclip.wi -> illegal at lane
      wait_idle(4000);
      repeat (8) @(negedge clk);
      wait_idle(40000);
      @(negedge clk);
      check("T52 exception recovery invalidates the mask cache",
            perf_mask_inval > inv1);
      ops0 = perf_mask_ops; hits0 = perf_mask_hits; win0 = perf_mask_windows;
      opword = enc_vvv_m(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd3, 5'd1, 5'd2);
      issue(enc_vld(5'd3, 5'd0), 8'd288, 64'(T52_OLD), 64'd8, 64'h18);
      issue(opword, 8'd289, 64'd0, 64'd8, VT_MASK);
      issue(enc_vst(5'd3, 5'd0), 8'd290, 64'(T52_OUT), 64'd8, 64'h18);
      wait_idle(40000);
      repeat (2) @(negedge clk);
      bad = 0;
      for (i = 0; i < 8; i++) begin
        peek64(T52_OUT + i*8, got);
        if (i == 0 || i == 2)
          a_v = (64'h1000_0000_0000_0000 + i) + (64'h2000_0000_0000_0000 + i);
        else
          a_v = 64'hEE00_0000_0000_0000 + i;
        if (got !== a_v) bad++;
      end
      check("T52 after exception recovery the next masked add misses and is correct",
            (bad == 0) && (perf_mask_ops == ops0 + 1) &&
            (perf_mask_hits == hits0) && (perf_mask_windows > win0));
    end

    // ------------------- T53 narrowing at SEW64 is an ELEN violation
    // SEW64 narrowing needs EEW=128 > ELEN=64.  It decodes as legal RVV, the unit reports
    // illegal instruction with the instruction word in tval, and the destination is not
    // modified.  Legal SEW 32/16/8 narrowing is exercised by T54.
    begin
      logic [31:0] nw;
      int unsigned fc0;
      nw = 32'hbe22b257; // vnclip.wi v4, v2, 5 (aligned group, isolates ELEN check)
      fc0 = fault_cnt;
      issue(nw, 8'd290, 64'd0, 64'd4, 64'h18);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      check("T53 narrow vnclip.wi faults precisely as illegal instruction",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === nw) && (last_fault_id == 8'd290));
      nw = 32'hb222b257; // vnsrl.wi v4, v2, 5
      fc0 = fault_cnt;
      issue(nw, 8'd291, 64'd0, 64'd4, 64'h18);
      wait_idle(4000);
      repeat (4) @(negedge clk);
      check("T53 narrow vnsrl.wi also faults with cause 2",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === nw));
    end

    $display("checks=%0d errors=%0d", checks, errors);
    // ------------------- T54 narrowing fixed-point vnsrl/vnsra/vnclipu/vnclip
    // Execute legal narrowing forms at SEW 32/16/8 with the source group spanning the
    // two consecutive architectural registers v2/v3 and destination v4.  The case driver
    // checks every written byte against an independent flat-stream reference, plus vxsat
    // and absence of faults.  SEW64 remains an ELEN violation (2*SEW=128 > 64) and is
    // covered by T53's precise illegal-instruction fault.
    begin : t54_narrow
      int unsigned case_no;
      int unsigned sew, epg_shift, vlmax;
      logic [4:0] immv;
      logic [63:0] scalar_v;
      t54_sat_count = 0;
      t54_nosat_count = 0;
      case_no = 0;
      for (int unsigned wi = 0; wi < 3; wi++) begin
        sew = (wi == 0) ? 32 : ((wi == 1) ? 16 : 8);
        epg_shift = (sew == 32) ? 1 : ((sew == 16) ? 2 : 3);
        vlmax = L4 * ELEMS * (1 << epg_shift);
        for (int unsigned opi = 0; opi < 4; opi++) begin
          for (int unsigned rmi = 0; rmi < 4; rmi++) begin
            case_no++;
            immv = 5'((case_no * 3 + 1) & 31);
            t54_run_case(sew, 2'(opi), 2'(rmi), 3'd0, 64'd0, immv,
                         64'(vlmax), 16'd0, 1'b1, 1'b1, 1'b0, case_no);
          end
          case_no++;
          scalar_v = 64'h0000_0000_0000_003F;
          t54_run_case(sew, 2'(opi), 2'((opi + wi) & 3), 3'd1, scalar_v, 5'd0,
                       64'(vlmax), 16'd0, 1'b1, 1'b1, 1'b0, case_no);
          case_no++;
          t54_run_case(sew, 2'(opi), 2'((opi + 2*wi + 1) & 3), 3'd2, 64'd0, 5'd0,
                       64'(vlmax), 16'd0, 1'b1, 1'b1, 1'b0, case_no);
        end
        // Masked body with mask-undisturbed inactive elements.
        case_no++;
        t54_run_case(sew, 2'd2, 2'd1, 3'd0, 64'd0, 5'd3,
                     64'(vlmax), 16'd0, 1'b1, 1'b0, 1'b1, case_no);
        // Masked and partial tail: vma=1 writes ones, vta=1 leaves tail unwritten.
        case_no++;
        t54_run_case(sew, 2'd3, 2'd2, 3'd1, 64'd7, 5'd0,
                     64'(vlmax - 7), 16'd0, 1'b1, 1'b1, 1'b1, case_no);
        // Nonzero vstart plus partial tail-undisturbed and mask-undisturbed.
        case_no++;
        t54_run_case(sew, 2'd2, 2'd3, 3'd0, 64'd0, 5'd5,
                     64'(vlmax - 5), 16'd3, 1'b0, 1'b0, 1'b1, case_no);
      end
      // vstart >= vl is a vector no-op: the destination keeps its old contents.
      case_no++;
      t54_run_case(16, 2'd0, 2'd0, 3'd0, 64'd0, 5'd4,
                   64'd512, 16'd512, 1'b1, 1'b1, 1'b0, case_no);
      // Register-group alignment and destination overlap table at SEW32.
      case_no++;
      t54_run_case(32, 2'd2, 2'd1, 3'd0, 64'd0, 5'd1,
                   64'd256, 16'd0, 1'b1, 1'b1, 1'b0, case_no, 5'd2, 5'd4);
      case_no++;
      t54_run_case(32, 2'd2, 2'd1, 3'd0, 64'd0, 5'd1,
                   64'd256, 16'd0, 1'b1, 1'b1, 1'b0, case_no, 5'd2, 5'd2);
      case_no++;
      t54_run_case(32, 2'd2, 2'd1, 3'd0, 64'd0, 5'd1,
                   64'd256, 16'd0, 1'b1, 1'b1, 1'b0, case_no, 5'd30, 5'd4);
      // Reserved group cases must fault precisely with cause 2 and tval=instr.
      begin
        logic [31:0] bad_w;
        int unsigned fc;
        for (int unsigned bi = 0; bi < 3; bi++) begin
          bad_w = (bi == 0) ? 32'hbe30b257 : ((bi == 1) ? 32'hbe20b1d7 : 32'hbff0b257);
          fc = fault_cnt;
          issue(bad_w, 8'(270 + bi), 64'd0, 64'd256,
                64'h0000_0000_0000_00D0, 16'd0);
          wait_idle(4000);
          repeat (4) @(negedge clk);
          check($sformatf("T55 reserved narrowing group encoding %0d faults cause 2", bi),
                (fault_cnt == fc + 1) && (last_fault_cause == 4'd2) &&
                (last_fault_tval[31:0] === bad_w));
        end
      end
      check("T54 narrowing tests exercised both saturating and non-saturating clips",
            (t54_sat_count > 0) && (t54_nosat_count > 0));
    end

    // ------------------- T56 widening integer group (EMUL=2 destination)
    // Exercises the cross-lane widening engine at SEW 32/16/8: all widening add/sub and
    // multiply/multiply-add encodings, all four formats (.vv/.vx/.wv/.wx where defined),
    // mask/tail/prestart policy, and legal register-group overlap/alignment cases.  The
    // reference computes each element from independent flat source arrays.
    begin : t56_widen
      int unsigned case_no;
      int unsigned vlmax, epg_shift;
      logic [63:0] scalar_v;
      logic [5:0] mf6 [0:6];
      case_no = 0;
      scalar_v = 64'h0000_0000_0000_005A;
      for (int unsigned wi = 0; wi < 3; wi++) begin
        int unsigned sew;
        sew = (wi == 0) ? 32 : ((wi == 1) ? 16 : 8);
        epg_shift = (sew == 32) ? 1 : ((sew == 16) ? 2 : 3);
        vlmax = L4 * ELEMS * (1 << epg_shift);
        // Add/sub: eight funct6 values x both vector/scalar formats.
        for (int unsigned fi = 0; fi < 8; fi++) begin
          for (int unsigned sf = 0; sf < 2; sf++) begin
            case_no++;
            t56_run_case(sew, 6'h30 + 6'(fi), (sf == 0) ? sxrv_pkg::F3_OPMVV : sxrv_pkg::F3_OPMVX,
                         scalar_v, 64'(vlmax), 16'd0, 1'b1, 1'b1, 1'b0, case_no);
          end
        end
        // Multiply and multiply-add: vwmulu/vwmulsu/vwmul x .vv/.vx, and the four
        // multiply-adds (vwmaccus has only the .vx encoding).
        mf6[0] = 6'h38; mf6[1] = 6'h3A; mf6[2] = 6'h3B;
        mf6[3] = 6'h3C; mf6[4] = 6'h3D; mf6[5] = 6'h3F; mf6[6] = 6'h3E;
        for (int unsigned mi = 0; mi < 7; mi++) begin
          int unsigned nf;
          nf = (mf6[mi] == 6'h3E) ? 1 : 2;
          for (int unsigned sf = 0; sf < nf; sf++) begin
            logic [2:0] f3s;
            f3s = (mf6[mi] == 6'h3E) ? sxrv_pkg::F3_OPMVX :
                  ((sf == 0) ? sxrv_pkg::F3_OPMVV : sxrv_pkg::F3_OPMVX);
            case_no++;
            t56_run_case(sew, mf6[mi], f3s, scalar_v, 64'(vlmax), 16'd0,
                         1'b1, 1'b1, 1'b0, case_no);
          end
        end
        // Policy cases: masked, tail, prestart, and widening-MAC accumulation.
        case_no++;
        t56_run_case(sew, 6'h31, sxrv_pkg::F3_OPMVV, 64'd0,
                     64'(vlmax), 16'd0, 1'b0, 1'b0, 1'b1, case_no);
        case_no++;
        t56_run_case(sew, 6'h35, sxrv_pkg::F3_OPMVV, 64'd0,
                     64'(vlmax - 5), 16'd0, 1'b1, 1'b1, 1'b1, case_no);
        case_no++;
        t56_run_case(sew, 6'h31, sxrv_pkg::F3_OPMVX, scalar_v,
                     64'(vlmax - 3), 16'd2, 1'b0, 1'b0, 1'b0, case_no);
        case_no++;
        t56_run_case(sew, 6'h3D, sxrv_pkg::F3_OPMVV, 64'd0,
                     64'(vlmax - 7), 16'd3, 1'b0, 1'b1, 1'b1, case_no);
        // Legal overlap/alignment boundaries (no old-destination merge needed).
        case_no++;
        t56_run_case(sew, 6'h31, sxrv_pkg::F3_OPMVV, 64'd0,
                     64'(vlmax), 16'd0, 1'b1, 1'b1, 1'b0, case_no,
                     5'd4, 5'd5, 5'd6, 1'b1);   // vs2=vd+1 high-half overlap legal
        case_no++;
        t56_run_case(sew, 6'h35, sxrv_pkg::F3_OPMVV, 64'd0,
                     64'(vlmax), 16'd0, 1'b1, 1'b1, 1'b0, case_no,
                     5'd2, 5'd2, 5'd6, 1'b1);   // .wv vs2 same wide group legal
        case_no++;
        t56_run_case(sew, 6'h31, sxrv_pkg::F3_OPMVV, 64'd0,
                     64'(vlmax), 16'd0, 1'b1, 1'b1, 1'b0, case_no,
                     5'd30, 5'd2, 5'd6, 1'b1);  // top destination group v30/v31 legal
      end
      check("T56 free list whole after widening cases", free_pr == 8'd32);
    end

    // ------------------- T57 widening register-group legality faults
    begin : t57_widen_legal
      int unsigned fc0;
      logic [63:0] vt32;
      logic [31:0] w;
      vt32 = 64'h0000_0000_0000_00D0;   // SEW 32, m1, vta=1, vma=1
      // Reserved encodings must fault precisely with cause 2 and tval=instr.
      for (int unsigned bi = 0; bi < 9; bi++) begin
        case (bi)
          0: w = enc_widen(6'h31, sxrv_pkg::F3_OPMVV, 5'd5, 5'd2, 5'd6);  // odd vd
          1: w = enc_widen(6'h31, sxrv_pkg::F3_OPMVV, 5'd31, 5'd2, 5'd6); // vd out of range
          2: w = enc_widen(6'h35, sxrv_pkg::F3_OPMVV, 5'd4, 5'd3, 5'd6);  // .wv odd vs2 group
          3: w = enc_widen(6'h35, sxrv_pkg::F3_OPMVV, 5'd4, 5'd31, 5'd6); // .wv vs2 out of range
          4: w = enc_widen(6'h31, sxrv_pkg::F3_OPMVV, 5'd4, 5'd4, 5'd6);  // narrow vs2 low overlap
          5: w = enc_widen(6'h31, sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd4);  // narrow vs1 low overlap
          6: w = enc_widen(6'h35, sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd4);  // .wv narrow vs1 low overlap
          7: w = enc_widen(6'h3E, sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd6);  // reserved vwmaccus.vv
          default: w = enc_widen(6'h31, sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd6); // SEW64 below
        endcase
        fc0 = fault_cnt;
        issue(w, 8'(300 + bi), 64'd0, 64'd4, (bi == 8) ? 64'h00D8 : vt32, 16'd0);
        wait_idle(60000);
        repeat (4) @(negedge clk);
        check($sformatf("T57 widening reserved group %0d faults cause 2 tval", bi),
              (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
              (last_fault_tval[31:0] === w));
      end
      // Legal boundary encodings must not fault.
      begin
        logic [31:0] okw [0:2];
        okw[0] = enc_widen(6'h31, sxrv_pkg::F3_OPMVV, 5'd4, 5'd5, 5'd6);   // vs2=vd+1
        okw[1] = enc_widen(6'h35, sxrv_pkg::F3_OPMVV, 5'd4, 5'd4, 5'd6);   // .wv vs2==vd
        okw[2] = enc_widen(6'h31, sxrv_pkg::F3_OPMVV, 5'd30, 5'd2, 5'd6);  // vd=30
        for (int unsigned oi = 0; oi < 3; oi++) begin
          fc0 = fault_cnt;
          issue(okw[oi], 8'(310 + oi), 64'd0, 64'd4, vt32, 16'd0);
          wait_idle(60000);
          repeat (4) @(negedge clk);
          check($sformatf("T57 widening legal group %0d does not fault", oi),
                fault_cnt == fc0);
        end
      end
      check("T57 free list whole after widening legality checks", free_pr == 8'd32);
    end

    // ------------------- T58 real-kernel mask-cache / drain / port-collision statistics
    // A strip-mined masked vs unmasked VALU kernel, a compute-only VALU kernel and a
    // mixed narrowing/SFU sequence.  The counters answer the five questions the mask
    // cache review asked for before investing in cache capacity or a dedicated VRF read
    // port: hit rate, prefetch busy cycles, lane-0 drain conflicts, masked-VALU dispatch
    // stalls relative to the unmasked twin, and narrowing/SFU shared-port contention.
    begin : t58_mask_stats
      localparam int unsigned KS_A    = 32'h2A000;
      localparam int unsigned KS_B    = 32'h2A800;
      localparam int unsigned KS_C    = 32'h2B000;
      localparam int unsigned KS_MASK = 32'h2B800;
      localparam int unsigned KS_VL   = 128;
      localparam int unsigned KS_NSTRIP = 8;
      localparam logic [63:0] VT_64   = 64'h0000_0000_0000_00D8; // e64 m1 ta,ma
      localparam logic [63:0] VT_32   = 64'h0000_0000_0000_00D0; // e32 m1 ta,ma
      logic [63:0] gotv;
      logic [31:0] idn;
      int unsigned um_cyc, m_cyc, um_cyc2, m_cyc2;
      int unsigned ops0, hits0, win0, busy0, inv0, dc0, dmc0, ds0, nsc0, esc0;
      int unsigned ops1, hits1, win1, busy1, inv1, dc1, dmc1, ds1;
      int unsigned ops2, hits2, win2, busy2, inv2, dc2, dmc2, ds2;
      int unsigned nsc1, esc1;
      int unsigned mix_cyc;
      int unsigned wnsc0, wnsc1, wesc0, wesc1;
      int unsigned mix_bad4, mix_bad5;
      real mix_err, mix_want, mix_bound;
      logic [63:0] mix_got;
      int unsigned fc0, bad;
      bit ok;

      // A=1, B=2 -> C=3; mask bytes all ones for the first 128 bits.
      for (int unsigned i = 0; i < KS_VL; i++) begin
        poke64(KS_A + 8*i, 64'd1);
        poke64(KS_B + 8*i, 64'd2);
        poke64(KS_C + 8*i, 64'd0);
      end
      for (int unsigned i = 0; i < 8; i++)
        poke64(KS_MASK + 8*i, (i < 2) ? 64'hFFFF_FFFF_FFFF_FFFF : 64'd0);

      // Load v0 as packed mask bytes at SEW8 (the load path writes the architectural
      // packed-bit layout into lane 0's slice), then return to e64/m1.
      issue(enc_vld8(5'd0, 5'd0), 8'd0, 64'(KS_MASK), 64'd64, 64'h0000_0000_0000_0000);
      wait_idle(40000);
      // Seed v1/v2 for the compute-only kernel and make sure v0's cached mask is warm
      // only after the first masked operation (we do the memory kernel first).
      issue(enc_vld(5'd1, 5'd0), 8'd1, 64'(KS_A), 64'(KS_VL), VT_64);
      issue(enc_vld(5'd2, 5'd0), 8'd2, 64'(KS_B), 64'(KS_VL), VT_64);
      wait_idle(40000);

      fc0 = fault_cnt;
      idn = 32'd10;

      // ---- unmasked memory kernel, 8 strips of load/load/add/store ----
      um_cyc = 0;
      begin
        int unsigned c0;
        c0 = cyc;
        for (int unsigned s = 0; s < KS_NSTRIP; s++) begin
          push(enc_vld(5'd1, 5'd0), 8'(idn++), 64'(KS_A), 64'(KS_VL), VT_64);
          push(enc_vld(5'd2, 5'd0), 8'(idn++), 64'(KS_B), 64'(KS_VL), VT_64);
          push(enc_vvv(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd3, 5'd1, 5'd2),
               8'(idn++), 64'd0, 64'(KS_VL), VT_64);
          push(enc_vst(5'd3, 5'd0), 8'(idn++), 64'(KS_C), 64'(KS_VL), VT_64);
        end
        i_valid = 1'b0;
        i_vtype = 64'h0;
        i_vstart = 16'd0;
        @(negedge clk);
        wait_idle(400000);
        um_cyc = cyc - c0;
      end
      peek64(KS_C, gotv);
      ok = (gotv == 64'd3);

      // Snapshot the counters before the masked twin.
      @(negedge clk);
      ops0 = perf_mask_ops; hits0 = perf_mask_hits; win0 = perf_mask_windows;
      busy0 = perf_mask_busy; inv0 = perf_mask_inval;
      dc0 = perf_mask_drain_conflict; dmc0 = perf_mask_drain_mem_conflict;
      ds0 = perf_mask_dispatch_stall; nsc0 = perf_narrow_sfu_conflict;
      esc0 = perf_engine_sfu_conflict;

      // ---- masked memory kernel: same instruction stream, vadd uses v0.t ----
      begin
        int unsigned c0;
        c0 = cyc;
        for (int unsigned s = 0; s < KS_NSTRIP; s++) begin
          push(enc_vld(5'd1, 5'd0), 8'(idn++), 64'(KS_A), 64'(KS_VL), VT_64);
          push(enc_vld(5'd2, 5'd0), 8'(idn++), 64'(KS_B), 64'(KS_VL), VT_64);
          push(enc_vvv_m(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd3, 5'd1, 5'd2),
               8'(idn++), 64'd0, 64'(KS_VL), VT_64);
          push(enc_vst(5'd3, 5'd0), 8'(idn++), 64'(KS_C), 64'(KS_VL), VT_64);
        end
        i_valid = 1'b0;
        i_vtype = 64'h0;
        i_vstart = 16'd0;
        @(negedge clk);
        wait_idle(400000);
        m_cyc = cyc - c0;
      end
      peek64(KS_C, gotv);
      if (gotv != 64'd3) ok = 1'b0;
      @(negedge clk);
      ops1 = perf_mask_ops; hits1 = perf_mask_hits; win1 = perf_mask_windows;
      busy1 = perf_mask_busy; inv1 = perf_mask_inval;
      dc1 = perf_mask_drain_conflict; dmc1 = perf_mask_drain_mem_conflict;
      ds1 = perf_mask_dispatch_stall;

      // ---- compute-only VALU kernel: 32 back-to-back adds, unmasked vs masked ----
      begin
        int unsigned c0;
        c0 = cyc;
        for (int unsigned k = 0; k < 32; k++)
          push(enc_vvv(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd4, 5'd1, 5'd2),
               8'(idn++), 64'd0, 64'(KS_VL), VT_64);
        i_valid = 1'b0;
        i_vtype = 64'h0;
        i_vstart = 16'd0;
        @(negedge clk);
        wait_idle(400000);
        um_cyc2 = cyc - c0;
      end
      begin
        int unsigned c0;
        c0 = cyc;
        for (int unsigned k = 0; k < 32; k++)
          push(enc_vvv_m(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd4, 5'd1, 5'd2),
               8'(idn++), 64'd0, 64'(KS_VL), VT_64);
        i_valid = 1'b0;
        i_vtype = 64'h0;
        i_vstart = 16'd0;
        @(negedge clk);
        wait_idle(400000);
        m_cyc2 = cyc - c0;
      end
      @(negedge clk);
      ops2 = perf_mask_ops; hits2 = perf_mask_hits; win2 = perf_mask_windows;
      busy2 = perf_mask_busy; inv2 = perf_mask_inval;
      dc2 = perf_mask_drain_conflict; dmc2 = perf_mask_drain_mem_conflict;
      ds2 = perf_mask_dispatch_stall;

      // ---- mixed narrowing + SFU kernel for shared-port contention ----
      // FP32 source for the SFU: alternating 1.0 and 0.0 words in the old mask region.
      // The narrowing source is a SEW32 EMUL=2 group, so load its wide source at SEW64
      // across all four lanes (values of all ones shifted right by one become zero).
      for (int unsigned k = 0; k < (KS_VL / 2); k++)
        poke64(KS_MASK + 8*k, {32'h0000_0000, 32'h3F80_0000});
      issue(enc_vld32(5'd1, 5'd0), 8'(idn++), 64'(KS_MASK), 64'(KS_VL), VT_32);
      issue(enc_vld(5'd2, 5'd0), 8'(idn++), 64'(KS_A), 64'(KS_VL), VT_64);
      issue(enc_vld(5'd3, 5'd0), 8'(idn++), 64'(KS_A), 64'(KS_VL), VT_64);
      wait_idle(40000);
      @(negedge clk);
      nsc0 = perf_narrow_sfu_conflict;
      esc0 = perf_engine_sfu_conflict;
      begin
        logic [31:0] nw;
        int unsigned c0;
        nw = {sxrv_pkg::F6_VNSRL, 1'b1, 5'd2, 5'd1, sxrv_pkg::F3_OPIVI, 5'd4,
              sxrv_pkg::OPC_OP_V}; // vnsrl.wi v4, v2, 1 (EMUL2 source v2/v3)
        c0 = cyc;
        for (int unsigned k = 0; k < 8; k++) begin
          push(nw, 8'(idn++), 64'd0, 64'(KS_VL), VT_32);
          push(enc_vsfu(6'd0, 1'b1, 5'd5, 5'd1), 8'(idn++), 64'd0, 64'(KS_VL), VT_32);
        end
        i_valid = 1'b0;
        i_vtype = 64'h0;
        i_vstart = 16'd0;
        @(negedge clk);
        wait_idle(400000);
        mix_cyc = cyc - c0;
      end
      @(negedge clk);
      nsc1 = perf_narrow_sfu_conflict;
      esc1 = perf_engine_sfu_conflict;

      // Check the concurrent narrow/SFU results after the timer snapshot: v4 is all zero
      // (vnsrl of the alternating 1/0 source pair) and v5 alternates exp(1), 1.
      issue(enc_vst32(5'd4, 5'd0), 8'(idn++), 64'(KS_C), 64'(KS_VL), VT_32);
      issue(enc_vst32(5'd5, 5'd0), 8'(idn++), 64'(KS_C + 32'h400), 64'(KS_VL), VT_32);
      wait_idle(40000);
      mix_bad4 = 0;
      mix_bad5 = 0;
      mix_err = 0.0;
      for (int unsigned k = 0; k < 128; k++) begin
        pk32(KS_C + k*4, mix_got);
        if (mix_got[31:0] !== 32'd0) begin
          mix_bad4++;
          if (mix_bad4 <= 4)
            $display("  T58 narrow elem %0d got %08h want 00000000", k, mix_got[31:0]);
        end
      end
      for (int unsigned k = 0; k < 16; k++) begin
        pk32(KS_C + 32'h400 + k*4, mix_got);
        mix_want = ((k % 2) == 0) ? $exp(1.0) : 1.0;
        mix_err = sxrv_pkg::sxrv_f32_to_real(mix_got[31:0]) - real'(mix_want);
        if (mix_err < 0.0) mix_err = -mix_err;
        mix_bound = mix_want / 4096.0 + 1.0 / 32768.0;
        if (mix_err > mix_bound) begin
          mix_bad5++;
          if (mix_bad5 <= 4)
            $display("  T58 SFU elem %0d got %08h want %g err %g bound %g",
                     k, mix_got[31:0], mix_want, mix_err, mix_bound);
        end
      end
      check("T58 concurrent narrow result is zero across the active row", mix_bad4 == 0);
      check("T58 concurrent SFU exp result meets the P=12/A=15 bound", mix_bad5 == 0);

      // A widening instruction occupies both A (low) and B (high) destination lifetimes while
      // an SFU operation occupies C; verify the three-producer groupscore and port arbiter keep
      // them independent and the free list balanced.
      @(negedge clk);
      wnsc0 = perf_narrow_sfu_conflict;
      wesc0 = perf_engine_sfu_conflict;
      begin
        for (int unsigned k = 0; k < 4; k++) begin
          push(enc_widen(6'h30, sxrv_pkg::F3_OPMVV, 5'd6, 5'd2, 5'd1),
               8'(idn++), 64'd0, 64'(KS_VL), VT_32);
          push(enc_vsfu(6'd0, 1'b1, 5'd8, 5'd1),
               8'(idn++), 64'd0, 64'(KS_VL), VT_32);
        end
        i_valid = 1'b0;
        i_vtype = 64'h0;
        i_vstart = 16'd0;
        @(negedge clk);
        wait_idle(400000);
      end
      @(negedge clk);
      wnsc1 = perf_narrow_sfu_conflict;
      wesc1 = perf_engine_sfu_conflict;
      check("T58 concurrent widen/SFU kernel completes with balanced free list",
            (fault_cnt == fc0) && (free_pr == 8'd32) &&
            ((wesc1 - wesc0) > 0));

      bad = 0;
      if (fault_cnt != fc0) bad++;
      check("T58 masked/unmasked real-kernel runs complete correctly without faults",
            ok && (bad == 0));
      check("T58 masked kernels reused the cached v0 mask after the first miss",
            (ops2 - ops0 >= 40) && ((hits2 - hits0) > 0) &&
            ((hits2 - hits0) <= (ops2 - ops0)) &&
            ((hits2 - hits0) >= (ops2 - ops0 - 1)));
      check("T58 masked kernels issued mask prefetch drain windows and busy cycles",
            (win2 > win0) && (busy2 > busy0));
      check("T58 mixed narrow/SFU kernel recorded shared-port contention",
            (nsc1 > nsc0) && (esc1 >= nsc1 - nsc0));

      $display("");
      $display("mask-stats: memory kernel cycles unmasked=%0d masked=%0d delta=%0d",
               um_cyc, m_cyc, int'(m_cyc) - int'(um_cyc));
      $display("mask-stats: compute-only 32 adds unmasked=%0d masked=%0d delta=%0d (%0d.%0d%%)",
               um_cyc2, m_cyc2, int'(m_cyc2) - int'(um_cyc2),
               (um_cyc2 != 0) ? ((int'(m_cyc2) - int'(um_cyc2)) * 100 / int'(um_cyc2)) : 0,
               (um_cyc2 != 0) ? (((int'(m_cyc2) - int'(um_cyc2)) * 1000 / int'(um_cyc2)) % 10) : 0);
      $display("mask-stats: memory kernel masked_ops=%0d hits=%0d windows=%0d busy=%0d",
               ops1 - ops0, hits1 - hits0, win1 - win0, busy1 - busy0);
      $display("mask-stats: total masked ops=%0d hits=%0d windows=%0d busy_cycles=%0d invalidations=%0d",
               ops2 - ops0, hits2 - hits0, win2 - win0, busy2 - busy0, inv2 - inv0);
      $display("mask-stats: drain_conflict=%0d drain_mem_conflict=%0d masked_valu_stall=%0d",
               dc2 - dc0, dmc2 - dmc0, ds2 - ds0);
      $display("mask-stats: narrow_sfu_conflict=%0d engine_sfu_conflict=%0d mixed_cycles=%0d",
               nsc1 - nsc0, esc1 - esc0, mix_cyc);
    end

    // ------------- T59 FP8 conversion overlapping a cross-lane engine
    // The conversion has its own lane channel and groupscore producer port; it runs
    // simultaneously with a VFU widening engine, arbitrating the shared SFU read/wr2
    // ports per cycle. Check both results numerically against the reference.
    begin : t59_cvt_engine_overlap
      localparam int unsigned T59_SRC2 = 32'h30000;
      localparam int unsigned T59_SRC1 = 32'h30400;
      localparam int unsigned T59_CVT  = 32'h30800;
      localparam int unsigned T59_CVTO = 32'h30C00;
      localparam int unsigned T59_WIDE = 32'h31000;
      localparam logic [63:0] VT32 = 64'h0000_0000_0000_00D0; // e32 m1 ta,ma
      localparam logic [63:0] VT8  = 64'h0000_0000_0000_00C0; // e8  m1 ta,ma
      localparam logic [63:0] VT64 = 64'h0000_0000_0000_0018; // e64 m1 ta,ma
      localparam logic [31:0] CVT_OP = {sxrv_pkg::F6_VF8CVTW_F32, 1'b1, 5'd1, 5'd0,
                                        sxrv_pkg::C2_FP8CVT, 5'd8, sxrv_pkg::OPC_CUSTOM2};
      int unsigned fc0, ov0;
      logic [7:0] idn;
      logic ok;
      logic [63:0] got64;

      // v2[e] = 1000+e, v3[e] = 2000+e (SEW32); v1 is 256 FP8 E4M3 0x38 bytes (1.0).
      for (int unsigned j = 0; j < 128; j++) begin
        poke64(T59_SRC2 + j*8, {32'(1000 + 2*j + 1), 32'(1000 + 2*j)});
        poke64(T59_SRC1 + j*8, {32'(2000 + 2*j + 1), 32'(2000 + 2*j)});
      end
      for (int unsigned j = 0; j < 32; j++)
        poke64(T59_CVT + j*8, 64'h3838_3838_3838_3838);
      for (int unsigned j = 0; j < 128; j++)
        poke64(T59_CVTO + j*8, 64'd0);
      for (int unsigned j = 0; j < 256; j++)
        poke64(T59_WIDE + j*8, 64'd0);

      issue(enc_vld8(5'd1, 5'd0), 8'd250, 64'(T59_CVT), 64'd256, VT8);
      issue(enc_vld32(5'd2, 5'd0), 8'd251, 64'(T59_SRC2), 64'd256, VT32);
      issue(enc_vld32(5'd3, 5'd0), 8'd252, 64'(T59_SRC1), 64'd256, VT32);
      wait_idle(40000);
      repeat (4) @(negedge clk);
      fc0 = fault_cnt;
      ov0 = cvt_eng_overlap_q;
      idn = 8'd20;
      // Back-to-back conversion and widening on independent destinations v8 and v4/v5.
      push(CVT_OP, 8'(idn++), 64'd0, 64'd256, VT32);
      push(enc_widen(sxrv_pkg::F6_VWADDU, sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd3),
           8'(idn++), 64'd0, 64'd256, VT32);
      push_end();
      wait_idle(120000);
      repeat (4) @(negedge clk);
      check("T59 conversion and cross-lane engine overlapped in flight",
            cvt_eng_overlap_q > ov0);
      check("T59 concurrent conversion/widening raised no fault", fault_cnt == fc0);

      issue(enc_vst32(5'd8, 5'd0), 8'(idn++), 64'(T59_CVTO), 64'd256, VT32);
      issue(enc_vst(5'd4, 5'd0), 8'(idn++), 64'(T59_WIDE), 64'd128, VT64);
      issue(enc_vst(5'd5, 5'd0), 8'(idn++), 64'(T59_WIDE + 32'h400), 64'd128, VT64);
      wait_idle(40000);
      repeat (4) @(negedge clk);

      ok = 1'b1;
      for (int unsigned k = 0; k < 256; k++) begin
        pk32(T59_CVTO + k*4, got64);
        if (got64[31:0] !== 32'h3F80_0000) begin
          ok = 1'b0;
          if (errors < 8)
            $display("  T59 cvt elem %0d got %08h want 3f800000", k, got64[31:0]);
        end
      end
      check("T59 conversion destination holds 256 E4M3 1.0 -> f32 1.0 values", ok);

      ok = 1'b1;
      for (int unsigned k = 0; k < 256; k++) begin
        peek64(T59_WIDE + k*8, got64);
        if (got64 !== 64'(3000 + 2*k)) begin
          ok = 1'b0;
          if (errors < 8)
            $display("  T59 wide elem %0d got %016h want %016h",
                     k, got64, 64'(3000 + 2*k));
        end
      end
      check("T59 widening destination holds 256 vwaddu results", ok);
    end

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_core: %0d failure(s)", errors);
    $finish;
  end

endmodule

`endif
