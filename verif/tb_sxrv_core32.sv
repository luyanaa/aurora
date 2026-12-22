// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Full 32 x 32 core-level end-to-end test (reports/16 T28).
//
// This is the die geometry, not the reduced 8 x 8 simulation tile: eight lanes, ELEMS = 32
// (VLEN = 16 384 bits), and the matrix unit built with MX_N = 32. One program runs the whole
// acceptance path at that geometry:
//
//   1. a zeroed accumulator acquire;
//   2. DMA A and B panels into the operand window (four 32-word K-steps, packed expanded rows);
//   3. one vmmacc.k32 INT8 pass producing a 32 x 32 accumulator;
//   4. two RVV half-tile vmread + vadd epilogues (the half-tile is exactly one SEW-32 register);
//   5. two unit-stride vse32 stores into the shared AXI memory;
//   6. a word-by-word comparison against an independent integer matmul.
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
      .p0_ar_valid (arvalid),
      .p0_ar_ready (arready),
      .p0_r_id     (rid),
      .p0_r_data   (rdata),
      .p0_r_resp   (rresp),
      .p0_r_last   (rlast),
      .p0_r_valid  (rvalid),
      .p0_r_ready  (rready),
      .p0_aw_id    (awid),
      .p0_aw_addr  (awaddr),
      .p0_aw_len   (awlen),
      .p0_aw_size  (awsize),
      .p0_aw_burst (awburst),
      .p0_aw_valid (awvalid),
      .p0_aw_ready (awready),
      .p0_w_data   (wdata),
      .p0_w_strb   (wstrb),
      .p0_w_last   (wlast),
      .p0_w_valid  (wvalid),
      .p0_w_ready  (wready),
      .p0_b_id     (bid),
      .p0_b_resp   (bresp),
      .p0_b_valid  (bvalid),
      .p0_b_ready  (bready),
      .p1_ar_id    (dma_arid),
      .p1_ar_addr  (dma_araddr),
      .p1_ar_len   (dma_arlen),
      .p1_ar_size  (dma_arsize),
      .p1_ar_burst (dma_arburst),
      .p1_ar_valid (dma_arvalid),
      .p1_ar_ready (dma_arready),
      .p1_r_id     (dma_rid),
      .p1_r_data   (dma_rdata),
      .p1_r_resp   (dma_rresp),
      .p1_r_last   (dma_rlast),
      .p1_r_valid  (dma_rvalid),
      .p1_r_ready  (dma_rready),
      .p1_aw_id    (dma_awid),
      .p1_aw_addr  (dma_awaddr),
      .p1_aw_len   (dma_awlen),
      .p1_aw_size  (dma_awsize),
      .p1_aw_burst (dma_awburst),
      .p1_aw_valid (dma_awvalid),
      .p1_aw_ready (dma_awready),
      .p1_w_data   (dma_wdata),
      .p1_w_strb   (dma_wstrb),
      .p1_w_last   (dma_wlast),
      .p1_w_valid  (dma_wvalid),
      .p1_w_ready  (dma_wready),
      .p1_b_id     (dma_bid),
      .p1_b_resp   (dma_bresp),
      .p1_b_valid  (dma_bvalid),
      .p1_b_ready  (dma_bready),
      .pre_we_i    (ram_we),
      .pre_addr_i  (ram_addr),
      .pre_data_i  (ram_wdata),
      .peek_addr_i (ram_addr),
      .peek_data_o(ram_rdata)
  );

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
      end while (!(i_accept && i_ready) && timeouts < 200);
      if (timeouts >= 200)
        $display("  issue id=%0d: not accepted in 200 cycles", id);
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

  initial begin
    logic [63:0] vt32, gotv;
    logic [63:0] bytes0, busy0;
    int unsigned fc0, bad;
    bit ok;

    i_valid  = 1'b0;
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
    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_core32: %0d failure(s)", errors);
    $finish;
  end

endmodule

`endif // TB_SXRV_CORE32_SV
