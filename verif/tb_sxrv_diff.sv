// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The differential testbench: run a compiled program's vector instructions on the RTL and
// compare the result against Spike.
//
// ---------------------------------------------------------------------------
// What this is, and what it is not
// ---------------------------------------------------------------------------
// `verif/toolchain/rvv_triad.S` is a strip-mined STREAM triad. Spike runs it whole and
// `scripts/run_spike_golden.sh` records the array it produces. This testbench runs the same
// program's *vector* part: it reads the loop body's instruction words out of the toolchain's own
// output, hands each one to `sxrv_core` with the scalar operand values the program would have in
// `rs1`, and then compares the C array in memory against Spike's.
//
// What it does not do is execute the scalar instructions. There is no scalar core in simulation -
// `sxrv_core` is the vector back-end behind the CV-X-IF boundary - so the loop's control flow
// (`beqz`, `sub`, `slli`, `add`, `j`) is executed by this testbench in SystemVerilog, with the same
// meaning the program gives them. That is a real limitation and it is stated rather than hidden:
// this is a *vector datapath* differential, not a whole-program one. A whole-program differential
// needs CVA6 and the overlay, which is the M1 integration item.
//
// What it buys is the thing a directed test cannot: the instruction words come from a real
// assembler, `vl` comes from the CSR file the `vsetvli` wrote, and the reference values come from a
// second, independent implementation of the ISA. A directed test agrees with whoever wrote it.
//
// ---------------------------------------------------------------------------
// Why N = 300 and why the array is exact
// ---------------------------------------------------------------------------
// Spike's VLEN is 128 bits (two 64-bit elements); this machine's is 16384 (256). The program is
// strip-mined, so it must produce the same 300-element array at either vlmax, and the last
// iteration is partial at both: that is the path where a lane ends inside an AXI beat and the
// store has to be strobed byte-exactly.
//
// A[i] = i, B[i] = 3, C[i] = 2i, so C[i] = 5i - exact in IEEE-754. No tolerance, byte comparison.
//
// ---------------------------------------------------------------------------
// Inputs
// ---------------------------------------------------------------------------
//   verif/toolchain/golden/triad_loop.hex   the loop body's words, from the ELF (`make spike-golden`)
//   verif/toolchain/golden/triad_c.hex      Spike's C array, 300 words
//
// `make sim-diff` refuses to run without them, because a differential that silently compares
// nothing is worse than one that is missing.
//
// STATUS 2025-12: the driver runs the whole loop and the arithmetic is right, but the comparison
// fails - the store writes the value its data register held *before* the fused multiply-add, so C
// comes out as 2i instead of 5i. reports/15 section 15.15 records the measurements and the state of
// the hunt. This testbench is deliberately not part of `make check` until it passes.

`timescale 1ns/1ps

module tb_sxrv_diff;

  import sxrv_pkg::*;
  import sxrv_int_pkg::*;

  localparam int unsigned AXI_W    = 512;
  localparam int unsigned AXI_ID   = 4;
  localparam int unsigned N        = 300;
  localparam int unsigned LOOP_WORDS = 8;      // ceiling; the file decides how many are real
  localparam logic [31:0] A_BASE   = 32'h8001_0000;
  localparam logic [31:0] B_BASE   = 32'h8002_0000;
  localparam logic [31:0] C_BASE   = 32'h8003_0000;
  localparam int unsigned BUDGET   = 200000;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  int unsigned errors = 0;
  int unsigned checks = 0;

  // ---------------------------------------------------------------------------
  // DUT: the core, with the CSR file as the source of vl (VL_FROM_PORT = 0), because the program
  // configures vl with vsetvli and nothing else.
  // ---------------------------------------------------------------------------
  logic                  i_valid, i_ready, i_accept;
  logic [31:0]           i_instr;
  logic [ID_W-1:0]       i_id;
  logic [63:0]           i_rs1, i_rs2, i_vl, i_vtype;
  logic                  r_valid, r_ready;
  logic [ID_W-1:0]       r_id;
  logic [63:0]           r_data;
  logic [4:0]            r_rd;
  logic                  r_we;
  logic                  f_valid;
  logic [ID_W-1:0]       f_id;
  logic [63:0]           f_tval;
  logic [3:0]            f_cause;
  logic [15:0]           f_vstart;
  logic [AXI_ID-1:0]     arid, rid, awid, bid;
  logic [31:0]           araddr, awaddr;
  logic [7:0]            arlen, awlen;
  logic [2:0]            arsize, awsize;
  logic [1:0]            arburst, awburst, rresp, bresp;
  logic                  arvalid, arready, rlast, rvalid, rready;
  logic                  awvalid, awready, wlast, wvalid, wready, bvalid, bready;
  logic [AXI_W-1:0]      rdata, wdata;
  logic [AXI_W/8-1:0]    wstrb;
  logic                  busy, empty, barrier, viq_full;
  logic [4:0]            viq_count;
  logic [7:0]            free_pr;
  logic [31:0]           perf_accept, perf_dispatch, perf_dual, perf_fence;
  // DMA AXI master (matrix-stream descriptors and A/B operand reads).
  logic [AXI_ID-1:0]     dma_arid, dma_rid, dma_awid, dma_bid;
  logic [31:0]           dma_araddr, dma_awaddr;
  logic [7:0]            dma_arlen, dma_awlen;
  logic [2:0]            dma_arsize, dma_awsize;
  logic [1:0]            dma_arburst, dma_awburst, dma_rresp, dma_bresp;
  logic                  dma_arvalid, dma_arready, dma_rlast, dma_rvalid, dma_rready;
  logic                  dma_awvalid, dma_awready, dma_wlast, dma_wvalid, dma_wready;
  logic                  dma_bvalid, dma_bready;
  logic [AXI_W-1:0]      dma_rdata, dma_wdata;
  logic [AXI_W/8-1:0]    dma_wstrb;

  sxrv_core #(
      .N_LANES   (SIM_LANES),
      .AXI_DATA_W(AXI_W),
      .AXI_ID_W  (AXI_ID),
      .VL_FROM_PORT(1'b0),
      .CSR_INTERNAL(1'b1)
  ) dut (
      .clk_i             (clk),
      .rst_ni            (rst_n),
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
      .issue_valid_i     (i_valid),
      .issue_ready_o     (i_ready),
      .issue_instr_i     (i_instr),
      .issue_id_i        (i_id),
      .issue_accept_o    (i_accept),
      .issue_rs1_i       (i_rs1),
      .issue_rs2_i       (i_rs2),
      .vl_i              (i_vl),
      .vtype_i           (i_vtype),
      .vstart_i          (16'd0),
      .vxrm_i           (2'b00),
      .vxsat_o          (),
      .vxsat_clear_i    (1'b0),
      .kill_valid_i      (1'b0),
      .kill_id_i         ('0),
      .flush_i           (1'b0),
      .result_valid_o    (r_valid),
      .result_ready_i    (r_ready),
      .result_id_o       (r_id),
      .result_data_o     (r_data),
      .result_rd_o       (r_rd),
      .result_we_o       (r_we),
      .fault_valid_o     (f_valid),
      .fault_id_o        (f_id),
      .fault_tval_o      (f_tval),
      .fault_cause_o     (f_cause),
      .fault_vstart_o    (f_vstart),
      .axi_arid_o        (arid),
      .axi_araddr_o      (araddr),
      .axi_arlen_o       (arlen),
      .axi_arsize_o      (arsize),
      .axi_arburst_o     (arburst),
      .axi_arvalid_o     (arvalid),
      .axi_arready_i     (arready),
      .axi_rid_i         (rid),
      .axi_rdata_i       (rdata),
      .axi_rresp_i       (rresp),
      .axi_rlast_i       (rlast),
      .axi_rvalid_i      (rvalid),
      .axi_rready_o      (rready),
      .axi_awid_o        (awid),
      .axi_awaddr_o      (awaddr),
      .axi_awlen_o       (awlen),
      .axi_awsize_o      (awsize),
      .axi_awburst_o     (awburst),
      .axi_awvalid_o     (awvalid),
      .axi_awready_i     (awready),
      .axi_wdata_o       (wdata),
      .axi_wstrb_o       (wstrb),
      .axi_wlast_o       (wlast),
      .axi_wvalid_o      (wvalid),
      .axi_wready_i      (wready),
      .axi_bid_i         (bid),
      .axi_bresp_i       (bresp),
      .axi_bvalid_i      (bvalid),
      .axi_bready_o      (bready),
      // The DMA's own AXI port: stream descriptors and packed A/B operand panels are preloaded
      // in a separate backing store, so the matrix stream can run without touching the vector
      // test's array memory. The panel destinations are internal MXU windows, not memory writes.
      .dma_arid_o        (dma_arid),
      .dma_araddr_o      (dma_araddr),
      .dma_arlen_o       (dma_arlen),
      .dma_arsize_o      (dma_arsize),
      .dma_arburst_o     (dma_arburst),
      .dma_arvalid_o     (dma_arvalid),
      .dma_arready_i     (dma_arready),
      .dma_rid_i         (dma_rid),
      .dma_rdata_i       (dma_rdata),
      .dma_rresp_i       (dma_rresp),
      .dma_rlast_i       (dma_rlast),
      .dma_rvalid_i      (dma_rvalid),
      .dma_rready_o      (dma_rready),
      .dma_awid_o        (dma_awid),
      .dma_awaddr_o      (dma_awaddr),
      .dma_awlen_o       (dma_awlen),
      .dma_awsize_o      (dma_awsize),
      .dma_awburst_o     (dma_awburst),
      .dma_awvalid_o     (dma_awvalid),
      .dma_awready_i     (dma_awready),
      .dma_wdata_o       (dma_wdata),
      .dma_wstrb_o       (dma_wstrb),
      .dma_wlast_o       (dma_wlast),
      .dma_wvalid_o      (dma_wvalid),
      .dma_wready_i      (dma_wready),
      .dma_bid_i         (dma_bid),
      .dma_bresp_i       (dma_bresp),
      .dma_bvalid_i      (dma_bvalid),
      .dma_bready_o      (dma_bready),
      // The core exports the bitmap but not its retirement: the acknowledge comes from its own
      // queue, and `dma_kind` never leaves the queue either.
      .dma_done_o        (),
      .dma_fault_o       (),
      .busy_o            (busy),
      .empty_o           (empty),
      .viq_count_o       (viq_count),
      .free_pr_o         (free_pr),
      .barrier_o         (barrier),
      .viq_full_o        (viq_full),
      .perf_fence_stall_o(perf_fence),
      .perf_accept_o     (perf_accept),
      .perf_dispatch_o   (perf_dispatch),
      .perf_dual_o       (perf_dual),
      .perf_elem_o       (),
      .perf_compute_o    (),
      .perf_stall_o      (),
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

  logic ram_tb_we;
  logic [31:0] ram_tb_addr;
  logic [7:0] ram_tb_wdata, ram_tb_rdata;

  sxrv_axi_ram #(
      .DATA_W (AXI_W),
      .ID_W   (AXI_ID),
      .LATENCY(4)
  ) i_ram (
      .clk_i     (clk),
      .rst_ni    (rst_n),
      .arid_i    (arid),
      .araddr_i  (araddr),
      .arlen_i   (arlen),
      .arsize_i  (arsize),
      .arburst_i (arburst),
      .arvalid_i (arvalid),
      .arready_o (arready),
      .rid_o     (rid),
      .rdata_o   (rdata),
      .rresp_o   (rresp),
      .rlast_o   (rlast),
      .rvalid_o  (rvalid),
      .rready_i  (rready),
      .awid_i    (awid),
      .awaddr_i  (awaddr),
      .awlen_i   (awlen),
      .awsize_i  (awsize),
      .awburst_i (awburst),
      .awvalid_i (awvalid),
      .awready_o (awready),
      .wdata_i   (wdata),
      .wstrb_i   (wstrb),
      .wlast_i   (wlast),
      .wvalid_i  (wvalid),
      .wready_o  (wready),
      .bid_o     (bid),
      .bresp_o   (bresp),
      .bvalid_o  (bvalid),
      .bready_i  (bready),
      .tb_we_i   (ram_tb_we),
      .tb_addr_i (ram_tb_addr),
      .tb_data_i (ram_tb_wdata),
      .tb_rdata_o(ram_tb_rdata)
  );

  logic dma_ram_tb_we;
  logic [31:0] dma_ram_tb_addr;
  logic [7:0] dma_ram_tb_wdata, dma_ram_tb_rdata;

  sxrv_axi_ram #(
      .DATA_W   (AXI_W),
      .ID_W     (AXI_ID),
      .LATENCY  (4),
      .BASE_ADDR(32'h0000_0000)
  ) i_dma_ram (
      .clk_i     (clk),
      .rst_ni    (rst_n),
      .arid_i    (dma_arid),
      .araddr_i  (dma_araddr),
      .arlen_i   (dma_arlen),
      .arsize_i  (dma_arsize),
      .arburst_i (dma_arburst),
      .arvalid_i (dma_arvalid),
      .arready_o (dma_arready),
      .rid_o     (dma_rid),
      .rdata_o   (dma_rdata),
      .rresp_o   (dma_rresp),
      .rlast_o   (dma_rlast),
      .rvalid_o  (dma_rvalid),
      .rready_i  (dma_rready),
      .awid_i    (dma_awid),
      .awaddr_i  (dma_awaddr),
      .awlen_i   (dma_awlen),
      .awsize_i  (dma_awsize),
      .awburst_i (dma_awburst),
      .awvalid_i (dma_awvalid),
      .awready_o (dma_awready),
      .wdata_i   (dma_wdata),
      .wstrb_i   (dma_wstrb),
      .wlast_i   (dma_wlast),
      .wvalid_i  (dma_wvalid),
      .wready_o  (dma_wready),
      .bid_o     (dma_bid),
      .bresp_o   (dma_bresp),
      .bvalid_o  (dma_bvalid),
      .bready_i  (dma_bready),
      .tb_we_i   (dma_ram_tb_we),
      .tb_addr_i (dma_ram_tb_addr),
      .tb_data_i (dma_ram_tb_wdata),
      .tb_rdata_o(dma_ram_tb_rdata)
  );

  // ---------------------------------------------------------------------------
  // Memory access for the preload and the comparison: one byte at a time through the RAM's
  // inspection port, so nothing here can race the DUT.
  // ---------------------------------------------------------------------------
  // IEEE-754 binary64 bit pattern of a real. The vector datapath is FP64; feeding it integer
  // bit patterns is a type error the hardware cannot report.
  // Reference for vnclip.wi with shift=1 and vxrm=RNU (the reset mode): arithmetic
  // shift right, increment on the guard bit, then saturate to signed 32 bits.
  function automatic logic [31:0] ref_vnclip_s32_shift1(input logic [63:0] x);
    logic signed [64:0] sx, s_sh, s_inc, val;
    begin
      sx    = $signed(x);
      s_sh  = sx >>> 1;
      s_inc = $signed(65'(x[0]));
      val   = s_sh + s_inc;
      if (val > 65'sd2147483647)       ref_vnclip_s32_shift1 = 32'h7fff_ffff;
      else if (val < -65'sd2147483648) ref_vnclip_s32_shift1 = 32'h8000_0000;
      else                              ref_vnclip_s32_shift1 = val[31:0];
    end
  endfunction

  function automatic logic [31:0] ref_vsaddu32(input logic [31:0] x, input logic [31:0] y);
    logic [32:0] sum;
    begin
      sum = {1'b0, x} + {1'b0, y};
      ref_vsaddu32 = sum[32] ? 32'hffff_ffff : sum[31:0];
    end
  endfunction

  function automatic logic [31:0] ref_vssrl32(input logic [31:0] x, input logic [31:0] sh,
                                               input logic [1:0] rm);
    logic [31:0] r;
    logic g;
    begin
      g = x[0];
      r = x >> 1;
      case (rm)
        2'b00: if (g) r = r + 1'b1;            // RNU
        2'b01: if (g && (x[1] || (|x[31:2]))) r = r + 1'b1; // RNE
        2'b10: ;                               // RDN
        default: if (!x[1] && g) r = r + 1'b1; // ROD (only first-stage bits approximated)
      endcase
      ref_vssrl32 = r;
    end
  endfunction

  // Reference for the integer divide/remainder group at SEW=32.  Division by zero gives
  // all ones for the quotient and the dividend for the remainder; signed min / -1 gives the
  // min for the quotient and zero for the remainder; signed division truncates toward zero.
  function automatic logic [31:0] ref_vdiv32(input logic [31:0] a, input logic [31:0] b,
                                             input logic sgn, input logic rem);
    logic signed [63:0] sa, sb, sq, sr;
    begin
      if (b == 32'd0) begin
        ref_vdiv32 = rem ? a : 32'hffff_ffff;
      end else if (!sgn) begin
        ref_vdiv32 = rem ? (a % b) : (a / b);
      end else if ((a == 32'h8000_0000) && (b == 32'hffff_ffff)) begin
        ref_vdiv32 = rem ? 32'd0 : 32'h8000_0000;
      end else begin
        sa = $signed({{32{a[31]}}, a});
        sb = $signed({{32{b[31]}}, b});
        sq = sa / sb;
        sr = sa % sb;
        ref_vdiv32 = rem ? sr[31:0] : sq[31:0];
      end
    end
  endfunction

  function automatic logic [63:0] dbl(input real value);
    return $realtobits(value);
  endfunction

  // FP8 conversion group test patterns shared by the preload and expectation loops.
  function automatic logic [7:0] cf_oldb(input int unsigned i);
    logic [31:0] j;
    begin
      j = 32'(i) % 32'd2048;
      return 8'(((j * 29) + 7) & 32'hFF);
    end
  endfunction

  function automatic logic [7:0] cf_fp8b(input int unsigned i);
    return 8'(((i * 7) + 19) & 32'hFF);
  endfunction

  function automatic logic [15:0] cf_f16v(input int unsigned i);
    begin
      case (i % 8)
        0: return 16'h3C00;   // +1.0
        1: return 16'hBC00;   // -1.0
        2: return 16'h3800;   // +0.5
        3: return 16'hB800;   // -0.5
        4: return 16'h4000;   // +2.0
        5: return 16'hC000;   // -2.0
        6: return 16'h3E00;   // +1.5
        default: return 16'hBE00; // -1.5
      endcase
    end
  endfunction

  function automatic logic [7:0] cf_fp8v(input int unsigned i);
    begin
      case (i % 8)
        0: return 8'h00;
        1: return 8'h38;
        2: return 8'hB8;
        3: return 8'h30;
        4: return 8'hB0;
        5: return 8'h40;
        6: return 8'hC0;
        default: return 8'h3C;
      endcase
    end
  endfunction

  task automatic wr64(input logic [31:0] addr, input logic [63:0] data);
    for (int unsigned k = 0; k < 8; k++) begin
      @(negedge clk);
      ram_tb_we    = 1'b1;
      ram_tb_addr  = addr + 32'(k);
      ram_tb_wdata = data[k*8 +: 8];
    end
    @(negedge clk);
    ram_tb_we = 1'b0;
  endtask

  task automatic rd64(input logic [31:0] addr, output logic [63:0] data);
    for (int unsigned k = 0; k < 8; k++) begin
      ram_tb_addr = addr + 32'(k);
      #1;
      data[k*8 +: 8] = ram_tb_rdata;
    end
  endtask

  task automatic wr8(input logic [31:0] addr, input logic [7:0] data);
    begin
      @(negedge clk);
      ram_tb_we    = 1'b1;
      ram_tb_addr  = addr;
      ram_tb_wdata = data;
      @(negedge clk);
      ram_tb_we    = 1'b0;
    end
  endtask

  task automatic rd8(input logic [31:0] addr, output logic [7:0] data);
    begin
      ram_tb_addr = addr;
      #1;
      data = ram_tb_rdata;
    end
  endtask

  function automatic logic [7:0] hm_src_byte(input int unsigned k);
    return 8'(((k * 29) + 7) & 8'hFF);
  endfunction

  function automatic logic [7:0] hm_old_byte(input int unsigned k);
    return 8'(((k * 13) + 5) & 8'hFF);
  endfunction

  task automatic preload_hm(input logic [31:0] base, input int unsigned nbytes,
                            input bit old_pat);
    logic [63:0] q;
    for (int unsigned i = 0; i < (nbytes / 8); i++) begin
      q = 64'd0;
      for (int unsigned b = 0; b < 8; b++)
        q[b*8 +: 8] = old_pat ? hm_old_byte(8*i + b) : hm_src_byte(8*i + b);
      wr64(base + 32'(8*i), q);
    end
  endtask

  task automatic wr32(input logic [31:0] addr, input logic [31:0] data);
    for (int unsigned k = 0; k < 4; k++) begin
      @(negedge clk);
      ram_tb_we    = 1'b1;
      ram_tb_addr  = addr + 32'(k);
      ram_tb_wdata = data[k*8 +: 8];
    end
    @(negedge clk);
    ram_tb_we = 1'b0;
  endtask

  task automatic rd32(input logic [31:0] addr, output logic [31:0] data);
    logic [7:0] b;
    data = '0;
    for (int unsigned k = 0; k < 4; k++) begin
      ram_tb_addr = addr + 32'(k);
      #1;
      b = ram_tb_rdata;
      data[k*8 +: 8] = b;
    end
  endtask

  task automatic wr64_dma(input logic [31:0] addr, input logic [63:0] data);
    for (int unsigned k = 0; k < 8; k++) begin
      @(negedge clk);
      dma_ram_tb_we    = 1'b1;
      dma_ram_tb_addr  = addr + 32'(k);
      dma_ram_tb_wdata = data[k*8 +: 8];
    end
    @(negedge clk);
    dma_ram_tb_we = 1'b0;
  endtask

  task automatic wr32_dma(input logic [31:0] addr, input logic [31:0] data);
    for (int unsigned k = 0; k < 4; k++) begin
      @(negedge clk);
      dma_ram_tb_we    = 1'b1;
      dma_ram_tb_addr  = addr + 32'(k);
      dma_ram_tb_wdata = data[k*8 +: 8];
    end
    @(negedge clk);
    dma_ram_tb_we = 1'b0;
  endtask

  // FP8 E4M3 helpers for the online-Softmax matrix-stream test. The matrix stream expands
  // each packed byte into one live byte per 32-bit word (upper three bytes zero, which decode
  // as FP8 zero), so the same byte array is both the operand image and the reference source.
  function automatic logic [7:0] fp8_of_real(input real v);
    logic [9:0] r;
    begin
      r = sxrv_pkg::sxrv_f32_to_fp8(sxrv_pkg::sxrv_real_to_f32(v), 1'b0);
      return r[7:0];
    end
  endfunction

  function automatic real fp8_to_real(input logic [7:0] b);
    return sxrv_pkg::sxrv_f32_to_real(sxrv_pkg::sxrv_fp8_to_f32(b, 1'b0));
  endfunction

  // Panel p's operand values: A scales with (p+1), so every panel multiplies its base scores
  // by (p+1) and the running row maximum strictly rises. B's columns rotate by panel so the
  // winning column changes even while the score set keeps its shape.
  function automatic logic [7:0] online_a_byte(input int p, input int k, input int m);
    real v;
    begin
      v = real'(1 + ((m + 2*k) % 4)) * 0.125 * real'(p + 1);
      return fp8_of_real(v);
    end
  endfunction

  function automatic logic [7:0] online_b_byte(input int p, input int k, input int c);
    int ce;
    real v;
    begin
      ce = (c + 3*p) % 8;
      v = real'(1 + ((2*k + 3*ce) % 4)) * 0.125;
      return fp8_of_real(v);
    end
  endfunction

  // Instruction encoders for the targeted differential section. The vector words are the
  // RVV 1.0 OP-V encodings; the CSR words are SYSTEM instructions the sequencer owns in
  // CSR_INTERNAL mode.
  function automatic logic [31:0] enc_vsetvli(input logic [4:0] rd,
                                              input logic [4:0] rs1,
                                              input logic [7:0] vtype);
    return {1'b0, 3'b000, vtype, rs1, 3'b111, rd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_vop(input logic [5:0] f6, input logic [2:0] f3,
                                         input logic [4:0] vd, input logic [4:0] vs2,
                                         input logic [4:0] vs1);
    return {f6, 1'b1, vs2, vs1, f3, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_vop_vm(input logic [5:0] f6, input logic vm,
                                            input logic [2:0] f3,
                                            input logic [4:0] vd, input logic [4:0] vs2,
                                            input logic [4:0] vs1);
    return {f6, vm, vs2, vs1, f3, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  // Masked integer add: vd = vs2 + vs1 where v0 is set (vma=0 keeps the old vd elsewhere).
  function automatic logic [31:0] enc_vop_masked(input logic [5:0] f6,
                                                 input logic [4:0] vd,
                                                 input logic [4:0] vs2,
                                                 input logic [4:0] vs1);
    return {f6, 1'b0, vs2, vs1, sxrv_pkg::F3_OPIVV, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  // FP8 conversion group: custom-2 (0x5B), funct3 = C2_FP8CVT, sub-op in bits [31:26].
  function automatic logic [31:0] enc_fp8cvt(input logic [5:0] sub,
                                             input logic [4:0] vd,
                                             input logic [4:0] vs2,
                                             input logic [4:0] vs1);
    return {sub, 1'b1, vs2, vs1, sxrv_pkg::C2_FP8CVT, vd, sxrv_pkg::OPC_CUSTOM2};
  endfunction

  function automatic logic [31:0] enc_fp8cvt_vm(input logic [5:0] sub, input logic vm,
                                                input logic [4:0] vd,
                                                input logic [4:0] vs2,
                                                input logic [4:0] vs1);
    return {sub, vm, vs2, vs1, sxrv_pkg::C2_FP8CVT, vd, sxrv_pkg::OPC_CUSTOM2};
  endfunction

  // Matrix-stream instructions: the bit-31-set custom-1 family used by the matrix stream.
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
                                               input logic load, input logic [2:0] fmt);
    return {1'b1, tag, 2'b00, 1'b1, fmt, 1'b0, 1'b0, k, sxrv_pkg::C1_VMMACC,
            {acc, store, load}, sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_vnclip_wi(input logic [4:0] vd,
                                               input logic [4:0] vs2,
                                               input logic [4:0] imm);
    return {sxrv_pkg::F6_VNCLIP, 1'b1, vs2, imm, sxrv_pkg::F3_OPIVI, vd,
            sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_vsfu(input logic [5:0] subop,
                                           input logic [4:0] vd,
                                           input logic [4:0] vs2);
    return {subop, 1'b1, vs2, 5'b0, sxrv_pkg::C0_VSFU, vd,
            sxrv_pkg::OPC_CUSTOM0};
  endfunction

  function automatic logic [31:0] enc_vsfu_vm(input logic [5:0] subop,
                                              input logic vm,
                                              input logic [4:0] vd,
                                              input logic [4:0] vs2);
    return {subop, vm, vs2, 5'b0, sxrv_pkg::C0_VSFU, vd,
            sxrv_pkg::OPC_CUSTOM0};
  endfunction

  function automatic logic [31:0] enc_vldw(input logic [2:0] width,
                                           input logic [4:0] vd,
                                           input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            width, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  function automatic logic [31:0] enc_vstw(input logic [2:0] width,
                                           input logic [4:0] vs3,
                                           input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            width, vs3, sxrv_pkg::OPC_STORE_FP};
  endfunction

  function automatic logic [31:0] enc_vgather_e64(input logic [4:0] vd,
                                                  input logic [4:0] vs2,
                                                  input logic [4:0] rs1,
                                                  input logic vm);
    return {3'b000, 1'b0, sxrv_pkg::MOP_INDEXED, vm, vs2, rs1,
            sxrv_pkg::WIDTH_64, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  function automatic logic [31:0] enc_vscatter_e64(input logic [4:0] vs3,
                                                   input logic [4:0] vs2,
                                                   input logic [4:0] rs1,
                                                   input logic vm);
    return {3'b000, 1'b0, sxrv_pkg::MOP_INDEXED, vm, vs2, rs1,
            sxrv_pkg::WIDTH_64, vs3, sxrv_pkg::OPC_STORE_FP};
  endfunction

  function automatic logic [31:0] enc_vgather_w(input logic [4:0] vd,
                                                input logic [4:0] vs2,
                                                input logic [4:0] rs1,
                                                input logic [2:0] width,
                                                input logic vm);
    return {3'b000, 1'b0, sxrv_pkg::MOP_INDEXED, vm, vs2, rs1,
            width, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  function automatic logic [31:0] enc_vscatter_w(input logic [4:0] vs3,
                                                 input logic [4:0] vs2,
                                                 input logic [4:0] rs1,
                                                 input logic [2:0] width,
                                                 input logic vm);
    return {3'b000, 1'b0, sxrv_pkg::MOP_INDEXED, vm, vs2, rs1,
            width, vs3, sxrv_pkg::OPC_STORE_FP};
  endfunction

  // VMRB bridge instruction: custom-1, funct3 selects the operation, vreg in [11:7],
  // accumulator id in [17:15], half-tile select in bit 20, reserved bits 0.
  function automatic logic [31:0] enc_bridge(input logic [2:0] f3,
                                             input logic [4:0] vreg,
                                             input logic [4:0] acc,
                                             input logic half);
    // acc[4:3] in [19:18], acc[2:0] in [17:15]; zero for legacy 3-bit ids.
    return {6'd0, 1'b0, 3'd0, 1'b0, half, acc[4:3], acc[2:0], f3, vreg, 7'h2B};
  endfunction

  function automatic logic [31:0] enc_csr(input logic [11:0] csr,
                                          input logic [2:0] f3,
                                          input logic [4:0] rd,
                                          input logic [4:0] rs1);
    return {csr, rs1, f3, rd, 7'h73};
  endfunction

  // Fault monitor for the targeted section: faults are pulses on the CV-X-IF fault channel.
  int unsigned fault_count;
  logic [31:0] last_fault_tval;
  logic [3:0]  last_fault_cause;
  logic [ID_W-1:0] last_fault_id;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      fault_count <= 0;
      last_fault_tval <= '0;
      last_fault_cause <= '0;
      last_fault_id <= '0;
    end else if (f_valid) begin
      fault_count <= fault_count + 1;
      last_fault_tval <= f_tval[31:0];
      last_fault_cause <= f_cause;
      last_fault_id <= f_id;
    end
  end

  int unsigned async_id = 0;

  // Push one instruction without waiting for retirement, so the next instruction can be
  // queued behind it and the queue's rename/RAW/WAW/CSR ordering is exercised.
  task automatic issue_async(input logic [31:0] instr, input logic [63:0] rs1,
                             input logic [63:0] rs2);
    logic [ID_W-1:0] id;
    int guard;
    bit sent;
    id = ID_W'(async_id);
    async_id++;
    @(negedge clk);
    i_valid = 1'b1;
    i_instr = instr;
    i_id    = id;
    i_rs1   = rs1;
    i_rs2   = rs2;
    guard = 0;
    sent  = 1'b0;
    while (!sent && guard < BUDGET) begin
      #1;
      if (i_accept) begin
        @(posedge clk);
        sent = 1'b1;
      end else begin
        @(negedge clk);
        guard++;
      end
    end
    if (!sent) begin
      $display("FAIL issue_async never accepted instr=%h", instr);
      errors = errors + 1;
    end
    @(negedge clk);
    i_valid = 1'b0;
  endtask

  task automatic drain_async(input string name, input int unsigned fc0, output bit ok);
    int guard;
    guard = 0;
    while (!empty && guard < BUDGET) begin
      @(negedge clk);
      guard++;
    end
    repeat (2) @(posedge clk);
    ok = (guard < BUDGET) && (fault_count == fc0);
    if (!ok) begin
      errors = errors + 1;
      $display("FAIL %s: drain timeout/fault fc=%0d fc0=%0d empty=%b", name,
               fault_count, fc0, empty);
    end
  endtask

  // Wait until the matrix-stream group, producer and feed panels have fully returned to idle.
  task automatic wait_stream_clean(input int unsigned limit);
    int guard;
    guard = 0;
    while ((busy || !empty || dut.i_backend.mx_group_any ||
            dut.i_backend.mx_stream_busy_sink ||
            (dut.i_backend.mx_feed_panel_state != '0) ||
            dut.i_backend.i_mx_group.cleanup_q) && (guard < limit)) begin
      @(negedge clk);
      guard++;
    end
    if (guard >= limit) begin
      $display("FAIL wait_stream_clean timed out busy=%b empty=%b group=%b stream=%b panels=%b cleanup=%b",
               busy, empty, dut.i_backend.mx_group_any,
               dut.i_backend.mx_stream_busy_sink,
               dut.i_backend.mx_feed_panel_state,
               dut.i_backend.i_mx_group.cleanup_q);
      errors = errors + 1;
    end
  endtask

  task automatic vset_config(input logic [63:0] vl, input logic [7:0] vtype);
    bit ok;
    logic [63:0] unused;
    // rd=x5, rs1=a0 (nonzero so AVL is not the VLMAX pseudo-form)
    issue_word(enc_vsetvli(5'd5, 5'd10, vtype), vl, 64'd0, unused, ok);
    if (!ok) $display("FAIL vset_config vl=%0d vtype=%02h", vl, vtype);
  endtask

  task automatic csr_write(input logic [11:0] csr, input logic [63:0] value);
    bit ok;
    logic [63:0] unused;
    issue_word(enc_csr(csr, 3'b001, 5'd0, 5'd10), value, 64'd0, unused, ok);
    if (!ok) $display("FAIL csr_write csr=%03h", csr);
  endtask

  task automatic csr_read(input logic [11:0] csr, output logic [63:0] value);
    bit ok;
    logic [63:0] unused;
    issue_word(enc_csr(csr, 3'b010, 5'd5, 5'd0), 64'd0, 64'd0, unused, ok);
    value = last_result;
    if (!ok) $display("FAIL csr_read csr=%03h", csr);
  endtask

  task automatic check(input string name, input bit cond);
    checks = checks + 1;
    if (cond) $display("ok   %s", name);
    else begin
      errors = errors + 1;
      $display("FAIL %s", name);
    end
  endtask

  task automatic issue_expect_fault(input logic [31:0] instr, input string name);
    int fc0, guard;
    fc0 = fault_count;
    issue_async(instr, 64'd0, 64'd0);
    guard = 0;
    while (!empty && guard < BUDGET) begin
      @(negedge clk);
      guard++;
    end
    repeat (4) @(posedge clk);
    check($sformatf("targeted fault %s: cause 2 and tval", name),
          (fault_count == fc0 + 1) && (last_fault_cause == 4'd2) &&
          (last_fault_tval === instr));
    if (!((fault_count == fc0 + 1) && (last_fault_cause == 4'd2) &&
          (last_fault_tval === instr)))
      $display("  (fault debug: fc=%0d fc0=%0d cause=%0d tval=%h want=%h)",
               fault_count, fc0, last_fault_cause, last_fault_tval, instr);
    repeat (4) @(posedge clk);
  endtask

  // ---------------------------------------------------------------------------
  // The toolchain's loop body, and what the trace driver does with it
  // ---------------------------------------------------------------------------
  logic [31:0] loop_words [0:LOOP_WORDS-1];
  int unsigned n_words;

  // One issue, one retirement. The scalar result is captured for the vsetvli, whose rd is the vl the
  // program then uses for its pointer arithmetic.
  task automatic issue_word(input logic [31:0] instr, input logic [63:0] rs1,
                            input logic [63:0] rs2, output logic [63:0] result,
                            output bit ok);
    logic [ID_W-1:0] id;
    int unsigned guard;
    ok = 1'b0;
    result = '0;
    guard = 0;
    id = 8'(checks & 8'hff);
    // Always launch from a falling edge so the valid pulse spans a rising edge even
    // when the caller arrives here after a non-clock-aligned memory helper.
    @(negedge clk);
    while (!i_ready && (guard < 64)) begin
      @(negedge clk);
      guard++;
    end
    if (!i_ready) begin
      $display("FAIL the core never became ready");
      errors = errors + 1;
      return;
    end
    i_valid = 1'b1;
    i_instr = instr;
    i_id    = id;
    i_rs1   = rs1;
    i_rs2   = rs2;
    @(negedge clk);
    i_valid = 1'b0;
    // Drain: retire order is program order, so "empty" means this instruction is done.
    guard = 0;
    while (!empty && (guard < BUDGET)) begin
      @(posedge clk);
      if (f_valid) begin
        $display("FAIL a vector instruction faulted (id=%0d tval=%h)", f_id, f_tval);
        errors = errors + 1;
      end
      guard++;
    end
    if (!empty) begin
      $display("FAIL the queue never drained");
      errors = errors + 1;
      return;
    end
    ok = 1'b1;
  endtask

  int unsigned ar_n, aw_n;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      ar_n <= 0;
      aw_n <= 0;
    end else begin
      if (arvalid && arready) ar_n <= ar_n + 1;
      if (awvalid && awready) begin
        aw_n <= aw_n + 1;
      end
    end
  end

  // The captured scalar writeback of the most recent retirement.
  logic [63:0] last_result;
  logic [4:0]  last_rd;
  logic        last_we;
  always_ff @(posedge clk) begin
    if (r_valid && r_ready) begin
      last_result <= r_data;
      last_rd     <= r_rd;
      last_we     <= r_we;
    end
  end

  // Matrix-stream observations used by the online-Softmax milestone: logical blocks produced
  // and DMA/MXU busy-overlap cycles (the stream's double-buffer overlap).
  int unsigned mx_prod_events;
  int unsigned dma_mxu_overlap_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      mx_prod_events    <= 0;
      dma_mxu_overlap_q <= 0;
    end else begin
      if (dut.i_backend.mx_prod_block_valid)
        mx_prod_events <= mx_prod_events + 1;
      if (dut.i_backend.gen_reserved[5].gen_dma.dma_busy &&
          dut.i_backend.mxu_busy_sink)
        dma_mxu_overlap_q <= dma_mxu_overlap_q + 1;
    end
  end

  // ---------------------------------------------------------------------------
  // The golden array
  // ---------------------------------------------------------------------------
  logic [63:0] golden [0:N-1];
  // The SEW-32 program: five loop instructions and 150 words of answer, two elements each.
  localparam int unsigned W32_WORDS = N / 2;
  logic [31:0] loop32 [0:7];
  logic [63:0] golden32 [0:W32_WORDS-1];
  // The randomized differential section: file contents read at run time from the generator.
  localparam int unsigned RND_MAX_WORDS = 512;
  localparam int unsigned RND_MAX_LOOP  = 64;
  logic [63:0] rnd_img  [0:RND_MAX_WORDS-1];
  logic [31:0] rnd_words[0:RND_MAX_LOOP-1];

  initial begin
    for (int unsigned i = 0; i < LOOP_WORDS; i++) loop_words[i] = 32'h0;
    $readmemh("verif/toolchain/golden/triad_loop.hex", loop_words);
    $readmemh("verif/toolchain/golden/triad_c.hex", golden);
    for (int unsigned i = 0; i < 8; i++) loop32[i] = 32'h0;
    $readmemh("verif/toolchain/golden/add32_loop.hex", loop32);
    $readmemh("verif/toolchain/golden/add32_c.hex", golden32);
  end

  // ---------------------------------------------------------------------------
  // Run
  // ---------------------------------------------------------------------------
  logic [63:0] vl, avl, p_a, p_b, p_c, got;
  int unsigned iter, bad;

  // Randomized differential: a generated program against Spike.  The generator
  // (scripts/gen_random_diff.py) emits an assembly program with random data and a random
  // sequence of two to four vector operations, runs it in Spike, and writes the loop body's
  // vector words plus the input arrays and Spike's answer to files.  This task reads those
  // files at run time, so one compiled testbench runs any seed: it preloads A/B/C with the
  // same bytes, executes the loop words through sxrv_core (the scalar pointer bookkeeping is
  // the program's own: a1/a2/a3 advance by vl*element-size each strip), and compares C in
  // memory against Spike's.  The vsetvli, loads, operations and store are the compiler's own
  // encodings; nothing in the expected array is computed here.  Shared by the normal run
  // (when +rand is given) and by +rand_only, which runs only this section so a seed costs one
  // small loop rather than the full directed bench.
  task automatic run_random_diff();
    string rpa, rpb, rpc, rpg, rpl;
    int unsigned rn, relem, rseed, rw, rimgw, riter, rbad, ri, wi;
    logic [63:0] ravl, rpa_v, rpb_v, rpc_v, rvl, runused, rgot;
    logic [31:0] rw_word;
    logic [4:0] rrs1;
    bit rok;

    if (!$value$plusargs("rand_n=%d", rn)) rn = 0;
    if (!$value$plusargs("rand_elem=%d", relem)) relem = 8;
    if (!$value$plusargs("rand_seed=%d", rseed)) rseed = 0;
    if (!$value$plusargs("rand_a=%s", rpa)) rpa = "";
    if (!$value$plusargs("rand_b=%s", rpb)) rpb = "";
    if (!$value$plusargs("rand_c=%s", rpc)) rpc = "";
    if (!$value$plusargs("rand_gold=%s", rpg)) rpg = "";
    if (!$value$plusargs("rand_loop=%s", rpl)) rpl = "";

    for (ri = 0; ri < RND_MAX_LOOP; ri++) rnd_words[ri] = 32'h0;
    if (rpl.len() != 0) $readmemh(rpl, rnd_words);
    rw = 0;
    for (ri = 0; ri < RND_MAX_LOOP; ri++) if (rnd_words[ri] != 32'h0) rw++;

    check($sformatf("random seed %0d: loop file has a vsetvli first and a vector store last",
                    rseed),
          (rw >= 2) && sxrv_decode(rnd_words[0]).is_vsetvl &&
          (sxrv_decode(rnd_words[rw-1]).op == OP_VST));

    rimgw = (rn * relem) / 8;
    for (ri = 0; ri < RND_MAX_WORDS; ri++) rnd_img[ri] = 64'h0;
    if (rpa.len() != 0) $readmemh(rpa, rnd_img);
    for (ri = 0; ri < rimgw; ri++) wr64(A_BASE + 32'(8*ri), rnd_img[ri]);
    for (ri = 0; ri < RND_MAX_WORDS; ri++) rnd_img[ri] = 64'h0;
    if (rpb.len() != 0) $readmemh(rpb, rnd_img);
    for (ri = 0; ri < rimgw; ri++) wr64(B_BASE + 32'(8*ri), rnd_img[ri]);
    for (ri = 0; ri < RND_MAX_WORDS; ri++) rnd_img[ri] = 64'h0;
    if (rpc.len() != 0) $readmemh(rpc, rnd_img);
    for (ri = 0; ri < rimgw; ri++) wr64(C_BASE + 32'(8*ri), rnd_img[ri]);

    ravl  = 64'(rn);
    rpa_v = 64'(A_BASE);
    rpb_v = 64'(B_BASE);
    rpc_v = 64'(C_BASE);
    riter = 0;
    rok   = 1'b0;
    while ((ravl != 64'd0) && (riter < 64)) begin
      issue_word(rnd_words[0], ravl, 64'd0, runused, rok);
      rvl = last_result;
      if (!rok || (rvl == 64'd0)) begin
        $display("FAIL random seed %0d: vsetvli failed (ok=%0d vl=%0d)", rseed, rok, rvl);
        errors = errors + 1;
        break;
      end
      for (wi = 1; wi < rw; wi++) begin
        rw_word = rnd_words[wi];
        rrs1 = rw_word[19:15];
        if ((sxrv_decode(rw_word).op == OP_VLD) ||
            (sxrv_decode(rw_word).op == OP_VST)) begin
          if (rrs1 == 5'd11)      issue_word(rw_word, rpa_v, 64'd0, runused, rok);
          else if (rrs1 == 5'd12) issue_word(rw_word, rpb_v, 64'd0, runused, rok);
          else if (rrs1 == 5'd13) issue_word(rw_word, rpc_v, 64'd0, runused, rok);
          else begin
            $display("FAIL random seed %0d: load/store word %08h uses unexpected rs1=%0d",
                     rseed, rw_word, rrs1);
            errors = errors + 1;
            rok = 1'b0;
          end
        end else begin
          issue_word(rw_word, 64'd0, 64'd0, runused, rok);
        end
        if (!rok) break;
      end
      if (!rok) break;
      ravl  = ravl - rvl;
      rpa_v = rpa_v + rvl * 64'(relem);
      rpb_v = rpb_v + rvl * 64'(relem);
      rpc_v = rpc_v + rvl * 64'(relem);
      riter = riter + 1;
    end
    check($sformatf("random seed %0d: the strip-mined loop ran to completion", rseed),
          (ravl == 64'd0) && rok);
    check($sformatf("random seed %0d: the queue drained after the last store", rseed), empty);

    for (ri = 0; ri < RND_MAX_WORDS; ri++) rnd_img[ri] = 64'h0;
    if (rpg.len() != 0) $readmemh(rpg, rnd_img);
    rbad = 0;
    for (ri = 0; ri < rimgw; ri++) begin
      rd64(C_BASE + 32'(ri * 8), rgot);
      if (rgot !== rnd_img[ri]) begin
        rbad = rbad + 1;
        if (rbad <= 4)
          $display("FAIL random seed %0d word %0d: RTL %016h, Spike %016h",
                   rseed, ri, rgot, rnd_img[ri]);
      end
    end
    check($sformatf("random seed %0d: all %0d memory words match Spike byte for byte",
                    rseed, rimgw), rbad == 0);
    $display("  random: seed=%0d n=%0d elem=%0d words=%0d iterations=%0d bad_words=%0d",
             rseed, rn, relem, rw, riter, rbad);
  endtask

  initial begin
    i_valid    = 1'b0;
    i_instr    = '0;
    i_id       = '0;
    i_rs1      = '0;
    i_rs2      = '0;
    i_vl       = '0;
    i_vtype    = '0;
    r_ready    = 1'b1;
    ram_tb_we  = 1'b0;
    ram_tb_addr= '0;
    ram_tb_wdata = '0;
    dma_ram_tb_we = 1'b0;
    dma_ram_tb_addr = '0;
    dma_ram_tb_wdata = '0;
    last_we    = 1'b0;
    n_words    = 0;

    repeat (6) @(posedge clk);
    rst_n = 1'b1;
    repeat (4) @(posedge clk);

    // A random seed alone: skip the directed section so `make sim-diff-random` spends time
    // in the generated loop, not in the thousands of checks that do not depend on the seed.
    if ($test$plusargs("rand_only")) begin
      run_random_diff();
      $display("checks=%0d errors=%0d (random only)", checks, errors);
      if (errors == 0) $display("PASS tb_sxrv_diff_rand");
      else             $display("FAIL tb_sxrv_diff_rand");
      $finish;
    end

    // ---- the program's data, exactly as its fill loop would leave it -------------------
    // FP64 bit patterns, not integers. Writing 64'(i) here is the mistake that made the first
    // run of this driver look like a rename bug: 0x3 is a denormal, so vfmacc's product
    // underflowed to zero and the array came back as 2i instead of 5i. The datapath was right
    // and the test data was wrong, which is worth remembering before trusting a new bench.
    for (int unsigned i = 0; i < N; i++) begin
      wr64(A_BASE + 32'(8 * i), dbl(real'(i)));       // A[i] = i
      wr64(B_BASE + 32'(8 * i), dbl(3.0));            // B[i] = 3
      wr64(C_BASE + 32'(8 * i), dbl(2.0 * real'(i))); // C[i] = 2i
    end

    // ---- the loop body really is the toolchain's ---------------------------------------
    // The words come from the ELF; what is asserted here is that they are the instructions this
    // driver knows how to feed. A change to the program that reorders them fails here rather than
    // producing a quietly different comparison.
    for (int unsigned i = 0; i < LOOP_WORDS; i++) begin
      if (loop_words[i] != 32'h0) n_words++;
    end
    check("the loop body was read from the toolchain output (6 vector instructions)",
          n_words == 6);
    check("  word 0 is vsetvli",      sxrv_decode(loop_words[0]).is_vsetvl);
    check("  word 1 is a vector load", (sxrv_decode(loop_words[1]).op == OP_VLD));
    check("  word 2 is a vector load", (sxrv_decode(loop_words[2]).op == OP_VLD));
    check("  word 3 is a vector load", (sxrv_decode(loop_words[3]).op == OP_VLD));
    check("  word 4 is vfmacc",       (sxrv_lane_ctrl(loop_words[4]).func == AF_FFMA));
    check("  word 5 is a vector store", (sxrv_decode(loop_words[5]).op == OP_VST));

    // ---- the strip-mined loop ----------------------------------------------------------
    avl = 64'(N);
    p_a = 64'(A_BASE);
    p_b = 64'(B_BASE);
    p_c = 64'(C_BASE);
    iter = 0;
    while ((avl != 0) && (iter < 64)) begin
      logic [63:0] unused;
      bit ok;
      // vsetvli t0, a0, e64, m1, ta, ma : AVL in rs1, result is the vl it established
      issue_word(loop_words[0], avl, '0, unused, ok);
      vl = last_result;
      if (!ok || (vl == 0)) begin
        $display("FAIL vsetvli returned vl = %0d", vl);
        errors = errors + 1;
        break;
      end
      issue_word(loop_words[1], p_a, '0, unused, ok);   // vle64.v v1, (a1)
      if (!ok) break;
      issue_word(loop_words[2], p_b, '0, unused, ok);   // vle64.v v2, (a2)
      if (!ok) break;
      issue_word(loop_words[3], p_c, '0, unused, ok);   // vle64.v v3, (a3)
      if (!ok) break;
      issue_word(loop_words[4], '0, '0, unused, ok);    // vfmacc.vv v3, v1, v2
      if (!ok) break;
      issue_word(loop_words[5], p_c, '0, unused, ok);   // vse64.v v3, (a3)
      if (!ok) break;
      // the program's own bookkeeping: sub a0, a0, t0 / slli / add
      avl = avl - vl;
      p_a = p_a + (vl * 8);
      p_b = p_b + (vl * 8);
      p_c = p_c + (vl * 8);
      iter++;
      $display("  iteration %0d: vl=%0d, %0d AR and %0d AW so far", iter, vl, ar_n, aw_n);
    end

    check("the loop ran to completion (avl reached zero)", avl == 0);
    check("the queue is empty after the last store", empty);

    // ---- the comparison ---------------------------------------------------------------
    bad = 0;
    for (int unsigned i = 0; i < N; i++) begin
      rd64(C_BASE + 32'(8 * i), got);
      if (got !== golden[i]) begin
        bad = bad + 1;
        if (bad <= 4)
          $display("FAIL C[%0d]: RTL %h, Spike %h", i, got, golden[i]);
      end
    end
    check("every element of C matches Spike byte for byte", bad == 0);

    // ---- the same loop at four bytes per element -----------------------------------------
    //
    // Nothing above changed width; this whole section is the width. The program is
    // rvv_add32.S, the encodings are vle32.v / vse32.v / vadd.vv, and the reference is Spike
    // running that binary. Two elements share each 64-bit read, so a lane that wrote the right
    // 32-bit sum into the wrong half shows up here as a neighbour mismatch.
    begin
      logic [63:0] unused32;
      logic [63:0] vl32, avl32, pa, pb, pc;
      int unsigned n32, bad32, iter32;
      bit ok32;
      logic [63:0] word;

      n32 = 0;
      for (int unsigned i = 0; i < 8; i++)
        if (loop32[i] != 32'h0) n32++;
      check("the SEW-32 loop body was read from the toolchain output (5 vector instructions)",
            n32 == 5);
      check("  word 0 is vsetvli",      sxrv_decode(loop32[0]).is_vsetvl);
      check("  word 1 is a 32-bit load",
            (sxrv_decode(loop32[1]).op == OP_VLD) && (loop32[1][14:12] == 3'b110));
      check("  word 4 is a 32-bit store",
            (sxrv_decode(loop32[4]).op == OP_VST) && (loop32[4][14:12] == 3'b110));

      // A[i] = i, B[i] = 3, C[i] = 2i as int32, two elements per 64-bit write.
      for (int unsigned i = 0; i < N; i = i + 2) begin
        wr64(A_BASE + 32'(4 * i), {32'(i + 1), 32'(i)});
        wr64(B_BASE + 32'(4 * i), 64'h0000_0003_0000_0003);
        wr64(C_BASE + 32'(4 * i), 64'h0000_0000_0000_0000);
      end

      avl32 = 64'(N);
      pa = 64'(A_BASE);
      pb = 64'(B_BASE);
      pc = 64'(C_BASE);
      iter32 = 0;
      while ((avl32 != 0) && (iter32 < 64)) begin
        issue_word(loop32[0], avl32, '0, unused32, ok32);
        vl32 = last_result;
        if (!ok32 || (vl32 == 0)) begin
          $display("FAIL SEW-32 vsetvli returned vl = %0d", vl32);
          errors = errors + 1;
          break;
        end
        issue_word(loop32[1], pa, '0, unused32, ok32);
        if (!ok32) break;
        issue_word(loop32[2], pb, '0, unused32, ok32);
        if (!ok32) break;
        issue_word(loop32[3], '0, '0, unused32, ok32);
        if (!ok32) break;
        issue_word(loop32[4], pc, '0, unused32, ok32);
        if (!ok32) break;
        avl32 = avl32 - vl32;
        pa = pa + (vl32 * 4);
        pb = pb + (vl32 * 4);
        pc = pc + (vl32 * 4);
        iter32++;
      end
      check("the SEW-32 loop ran to completion (avl reached zero)", avl32 == 0);
      check("the queue is empty after the last SEW-32 store", empty);

      bad32 = 0;
      for (int unsigned i = 0; i < W32_WORDS; i++) begin
        rd64(C_BASE + 32'(8 * i), word);
        if (word !== golden32[i]) begin
          bad32 = bad32 + 1;
          if (bad32 <= 4)
            $display("FAIL C32[%0d..%0d]: RTL %h, Spike %h", 2 * i, 2 * i + 1, word,
                     golden32[i]);
        end
      end
      check("every 32-bit element of C matches Spike byte for byte", bad32 == 0);
      $display("  SEW-32: %0d iterations, %0d AR and %0d AW bursts", iter32, ar_n, aw_n);
    end

    // ---- targeted differential tests: overlap, vstart, RAW/WAW, CSR ordering ----
    begin : targeted_diff
      localparam logic [31:0] TA    = 32'h8003_2000;
      localparam logic [31:0] TB    = 32'h8003_2800;
      localparam logic [31:0] TOLD  = 32'h8003_3000;
      localparam logic [31:0] TOUT  = 32'h8003_3800;
      localparam logic [31:0] TS64  = 32'h8003_4000;
      localparam logic [31:0] TOUT64= 32'h8003_4800;
      logic [31:0] a32 [0:63], b32 [0:63], old32 [0:63];
      logic [63:0] s64 [0:63];
      logic [63:0] got64, unused64, csr_val;
      logic signed [63:0] ex64, sa, sb;
      logic [31:0] got32, exp32, e32v;
      int unsigned i, bad, fc0, guard;
      bit ok;

      // ---- nonzero vstart through the internal CSR, and vstart >= vl no-op ----
      vset_config(64'd64, 8'hD0);  // e32, m1, ta, ma
      for (i = 0; i < 64; i++) begin
        a32[i]   = 32'(i + 1);
        b32[i]   = 32'(3 * i);
        old32[i] = 32'h4000_0000 + 32'(i);
        wr32(TA + 4*i, a32[i]);
        wr32(TB + 4*i, b32[i]);
        wr32(TOLD + 4*i, old32[i]);
      end
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(TA), 64'd0, unused64, ok);
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(TB), 64'd0, unused64, ok);
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOLD), 64'd0, unused64, ok);
      csr_write(sxrv_pkg::CSR_VSTART, 64'd5);
      issue_word(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd4, 5'd2, 5'd3),
                 64'd0, 64'd0, unused64, ok);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0, unused64, ok);
      csr_read(sxrv_pkg::CSR_VSTART, csr_val);
      check("targeted: vstart CSR is cleared by the retiring vector operation",
            csr_val[15:0] == 16'd0);
      bad = 0;
      for (i = 0; i < 64; i++) begin
        rd32(TOUT + 4*i, got32);
        exp32 = (i < 5) ? old32[i] : (a32[i] + b32[i]);
        if (got32 !== exp32) bad++;
      end
      check("targeted: vstart=5 preserves prestart elements and computes the body", bad == 0);

      // vstart >= vl is an architectural no-op: the old destination survives.
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOLD), 64'd0, unused64, ok);
      csr_write(sxrv_pkg::CSR_VSTART, 64'd64);
      issue_word(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd4, 5'd2, 5'd3),
                 64'd0, 64'd0, unused64, ok);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 64; i++) begin
        rd32(TOUT + 4*i, got32);
        if (got32 !== old32[i]) bad++;
      end
      check("targeted: vstart >= vl leaves the destination unchanged", bad == 0);

      // ---- back-to-back RAW/WAW chain, issued without draining between instructions ----
      vset_config(64'd64, 8'hD0);
      for (i = 0; i < 64; i++) begin
        a32[i] = 32'h0000_0100 + 32'(i);
        b32[i] = 32'd5;
        wr32(TA + 4*i, a32[i]);
        wr32(TB + 4*i, b32[i]);
      end
      fc0 = fault_count;
      issue_async(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(TA), 64'd0);
      issue_async(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(TB), 64'd0);
      issue_async(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd4, 5'd2, 5'd3),
                  64'd0, 64'd0);
      issue_async(enc_vop(sxrv_pkg::F6_VSUB, sxrv_pkg::F3_OPIVV, 5'd4, 5'd4, 5'd2),
                  64'd0, 64'd0);
      issue_async(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd5, 5'd4, 5'd3),
                  64'd0, 64'd0);
      issue_async(enc_vstw(sxrv_pkg::WIDTH_32, 5'd5, 5'd10), 64'(TOUT), 64'd0);
      drain_async("targeted RAW/WAW chain", fc0, ok);
      check("targeted: RAW/WAW chain drains with no fault", ok);
      bad = 0;
      for (i = 0; i < 64; i++) begin
        rd32(TOUT + 4*i, got32);
        if (got32 !== 32'(2 * b32[i])) bad++;
      end
      check("targeted: RAW/WAW chain computes ((A+B)-A)+B = 2B", bad == 0);

      // ---- group overlap: legal low-half overlap and reserved high/low cases ----
      for (i = 0; i < 32; i++) begin
        s64[i] = (i[0] == 1'b0)
               ?  (64'(i) * 64'h0000_0001_0000_0001 + 64'h0000_0000_8000_0000)
               : -(64'(i) * 64'h0000_0001_0000_0001 + 64'h0000_0000_8000_0001);
        wr64(TS64 + 8*i, s64[i]);
        a32[i] = (i[0] == 1'b0) ? (32'h7fff_fff0 + 32'(i)) : (32'h8000_0010 - 32'(i));
        b32[i] = 32'h8000_0000 + 32'(i);
        wr32(TA + 4*i, a32[i]);
        wr32(TB + 4*i, b32[i]);
      end

      // vnclip.wi v2,v2,1: destination overlaps the low half of the EMUL=2 source group.
      vset_config(64'd32, 8'hD8);  // e64 so the vle64 source group is loaded at EEW=64
      issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(TS64), 64'd0, unused64, ok);
      vset_config(64'd32, 8'hD0);  // e32, narrowing SEW
      issue_word(enc_vnclip_wi(5'd2, 5'd2, 5'd1), 64'd0, 64'd0, unused64, ok);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(TOUT), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd32(TOUT + 4*i, got32);
        exp32 = ref_vnclip_s32_shift1(s64[i]);
        if (got32 !== exp32) bad++;
      end
      check("targeted: vnclip.wi v2,v2,1 low-half overlap matches reference", bad == 0);

      // Reserved high-half overlap vd = vs2+1 must fault as an illegal instruction.
      issue_expect_fault(enc_vnclip_wi(5'd3, 5'd2, 5'd1), "vnclip high-half overlap v3,v2");

      // Widening high-half overlap: vwadd.vv v4,v5,v3 (vs2 = vd+1) is legal.
      vset_config(64'd32, 8'hD0);
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd5, 5'd10), 64'(TA), 64'd0, unused64, ok);
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(TB), 64'd0, unused64, ok);
      fc0 = fault_count;
      issue_word(enc_vop(sxrv_pkg::F6_VWADD, sxrv_pkg::F3_OPMVV, 5'd4, 5'd5, 5'd3),
                 64'd0, 64'd0, unused64, ok);
      check("targeted: vwadd.vv v4,v5,v3 high-half overlap does not fault",
            (fault_count == fc0) && ok);
      vset_config(64'd32, 8'hD8);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(TOUT64), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd64(TOUT64 + 8*i, got64);
        sa = $signed({{32{a32[i][31]}}, a32[i]});
        sb = $signed({{32{b32[i][31]}}, b32[i]});
        ex64 = sa + sb;
        if (got64 !== ex64) bad++;
      end
      check("targeted: vwadd.vv v4,v5,v3 high-half overlap result matches reference", bad == 0);

      // Reserved narrow-source low overlap vwadd.vv v4,v4,v3.
      vset_config(64'd32, 8'hD0);
      issue_expect_fault(enc_vop(sxrv_pkg::F6_VWADD, sxrv_pkg::F3_OPMVV, 5'd4, 5'd4, 5'd3),
                         "vwadd narrow low overlap v4,v4");

      // Same-EEW .wv overlap: vwadd.wv v4,v4,v3 reads the wide group v4/v5 into itself.
      vset_config(64'd32, 8'hD8);
      issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(TS64), 64'd0, unused64, ok);
      vset_config(64'd32, 8'hD0);
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(TB), 64'd0, unused64, ok);
      fc0 = fault_count;
      issue_word(enc_vop(sxrv_pkg::F6_VWADD_W, sxrv_pkg::F3_OPMVV, 5'd4, 5'd4, 5'd3),
                 64'd0, 64'd0, unused64, ok);
      check("targeted: vwadd.wv v4,v4,v3 same-group overlap does not fault",
            (fault_count == fc0) && ok);
      vset_config(64'd32, 8'hD8);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(TOUT64), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd64(TOUT64 + 8*i, got64);
        sb = $signed({{32{b32[i][31]}}, b32[i]});
        ex64 = $signed(s64[i]) + sb;
        if (got64 !== ex64) bad++;
      end
      check("targeted: vwadd.wv v4,v4,v3 same-group overlap result matches reference", bad == 0);

      // ---- CSR ordering: vxsat from a vector op, vcsr/vxrm writes, vector rounding ----
      vset_config(64'd32, 8'hD0);
      for (i = 0; i < 32; i++) begin
        a32[i] = 32'hffff_ffff;
        b32[i] = 32'd1;
        wr32(TA + 4*i, a32[i]);
        wr32(TB + 4*i, b32[i]);
      end
      csr_write(sxrv_pkg::CSR_VXSAT, 64'd0);
      csr_read(sxrv_pkg::CSR_VXSAT, csr_val);
      check("targeted: vxsat CSR clear then read returns zero", csr_val[0] == 1'b0);
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(TA), 64'd0, unused64, ok);
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(TB), 64'd0, unused64, ok);
      fc0 = fault_count;
      issue_async(enc_vop(sxrv_pkg::F6_VSADDU, sxrv_pkg::F3_OPIVV, 5'd4, 5'd2, 5'd3),
                  64'd0, 64'd0);
      issue_async(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0);
      issue_async(enc_csr(sxrv_pkg::CSR_VXSAT, 3'b010, 5'd5, 5'd0), 64'd0, 64'd0);
      drain_async("targeted vector-to-CSR ordering", fc0, ok);
      check("targeted: vector saturate then CSR read drains without fault", ok);
      check("targeted: CSR read observes the older saturating vector's vxsat",
            last_result[0] == 1'b1);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd32(TOUT + 4*i, got32);
        if (got32 !== 32'hffff_ffff) bad++;
      end
      check("targeted: saturating unsigned add produces all ones", bad == 0);

      csr_write(sxrv_pkg::CSR_VCSR, 64'd3);
      csr_read(sxrv_pkg::CSR_VCSR, csr_val);
      check("targeted: vcsr write/read round-trips vxrm and vxsat", csr_val[2:0] == 3'd3);

      for (i = 0; i < 32; i++) begin
        a32[i] = 32'd3;
        b32[i] = 32'd1;
        wr32(TA + 4*i, a32[i]);
        wr32(TB + 4*i, b32[i]);
      end
      vset_config(64'd32, 8'hD0);
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(TA), 64'd0, unused64, ok);
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(TB), 64'd0, unused64, ok);

      csr_write(sxrv_pkg::CSR_VXRM, 64'd2);  // rdn
      issue_word(enc_vop(sxrv_pkg::F6_VSSRL, sxrv_pkg::F3_OPIVV, 5'd4, 5'd2, 5'd3),
                 64'd0, 64'd0, unused64, ok);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd32(TOUT + 4*i, got32);
        e32v = ref_vssrl32(a32[i], b32[i], 2'b10);
        if (got32 !== e32v) bad++;
      end
      check("targeted: vxrm=rdn rounding shift matches reference", bad == 0);

      csr_write(sxrv_pkg::CSR_VXRM, 64'd0);  // rnu
      issue_word(enc_vop(sxrv_pkg::F6_VSSRL, sxrv_pkg::F3_OPIVV, 5'd4, 5'd2, 5'd3),
                 64'd0, 64'd0, unused64, ok);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd32(TOUT + 4*i, got32);
        e32v = ref_vssrl32(a32[i], b32[i], 2'b00);
        if (got32 !== e32v) bad++;
      end
      check("targeted: vxrm=rnu rounding shift differs and matches reference", bad == 0);

      // ---- integer divide / remainder group (I5b): vv/vx, corners and chained use ----
      check("targeted: vdiv/vrem decode to the integer divide functions",
            (sxrv_lane_ctrl(enc_vop(sxrv_pkg::F6_VDIVU, sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd3)).func == AF_VDIVU) &&
            (sxrv_lane_ctrl(enc_vop(sxrv_pkg::F6_VDIV,  sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd3)).func == AF_VDIV) &&
            (sxrv_lane_ctrl(enc_vop(sxrv_pkg::F6_VREMU, sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd3)).func == AF_VREMU) &&
            (sxrv_lane_ctrl(enc_vop(sxrv_pkg::F6_VREM,  sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd3)).func == AF_VREM) &&
            (sxrv_lane_ctrl(enc_vop(sxrv_pkg::F6_VDIV,  sxrv_pkg::F3_OPMVX, 5'd4, 5'd2, 5'd10)).func == AF_VDIV) &&
            sxrv_lane_ctrl(enc_vop(sxrv_pkg::F6_VREM, sxrv_pkg::F3_OPMVX, 5'd4, 5'd2, 5'd10)).signed_op);

      vset_config(64'd32, 8'hD0);
      for (i = 0; i < 32; i++) begin
        case (i)
          0: begin a32[i] = 32'd100;         b32[i] = 32'd7;         end
          1: begin a32[i] = 32'h8000_0000;  b32[i] = 32'hffff_ffff; end  // signed overflow
          2: begin a32[i] = 32'hffff_ffff;  b32[i] = 32'd0;         end  // divide by zero
          3: begin a32[i] = 32'h8000_0000;  b32[i] = 32'd0;         end
          4: begin a32[i] = 32'hffff_ff9c;  b32[i] = 32'd7;         end  // -100 / 7
          5: begin a32[i] = 32'd100;        b32[i] = 32'hffff_fff9; end  // 100 / -7
          6: begin a32[i] = 32'hffff_ff9c;  b32[i] = 32'hffff_fff9; end  // -100 / -7
          7: begin a32[i] = 32'h0000_0000;  b32[i] = 32'hffff_ffff; end
          default: begin
            a32[i] = 32'h0001_0000 + 32'(i * 7919);
            b32[i] = (i[0] ? 32'hffff_ff00 : 32'h0000_0011) + 32'(i * 13);
            if (b32[i] == 32'd0) b32[i] = 32'd3;
          end
        endcase
        wr32(TA + 4*i, a32[i]);
        wr32(TB + 4*i, b32[i]);
      end
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(TA), 64'd0, unused64, ok);
      issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(TB), 64'd0, unused64, ok);

      // vdivu.vv
      issue_word(enc_vop(sxrv_pkg::F6_VDIVU, sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd3),
                 64'd0, 64'd0, unused64, ok);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd32(TOUT + 4*i, got32);
        if (got32 !== ref_vdiv32(a32[i], b32[i], 1'b0, 1'b0)) bad++;
      end
      check("targeted: vdivu.vv matches unsigned quotient reference (including /0)", bad == 0);

      // vdiv.vv
      issue_word(enc_vop(sxrv_pkg::F6_VDIV, sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd3),
                 64'd0, 64'd0, unused64, ok);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd32(TOUT + 4*i, got32);
        if (got32 !== ref_vdiv32(a32[i], b32[i], 1'b1, 1'b0)) bad++;
      end
      check("targeted: vdiv.vv matches signed quotient reference (overflow / truncation)", bad == 0);

      // vremu.vv
      issue_word(enc_vop(sxrv_pkg::F6_VREMU, sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd3),
                 64'd0, 64'd0, unused64, ok);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd32(TOUT + 4*i, got32);
        if (got32 !== ref_vdiv32(a32[i], b32[i], 1'b0, 1'b1)) bad++;
      end
      check("targeted: vremu.vv matches unsigned remainder reference (/0 -> dividend)", bad == 0);

      // vrem.vv
      issue_word(enc_vop(sxrv_pkg::F6_VREM, sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd3),
                 64'd0, 64'd0, unused64, ok);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd32(TOUT + 4*i, got32);
        if (got32 !== ref_vdiv32(a32[i], b32[i], 1'b1, 1'b1)) bad++;
      end
      check("targeted: vrem.vv matches signed remainder reference (dividend sign)", bad == 0);

      // .vx forms: scalar divisor is truncated to SEW bits.
      issue_word(enc_vop(sxrv_pkg::F6_VDIV, sxrv_pkg::F3_OPMVX, 5'd4, 5'd2, 5'd10),
                 64'd7, 64'd0, unused64, ok);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd32(TOUT + 4*i, got32);
        if (got32 !== ref_vdiv32(a32[i], 32'd7, 1'b1, 1'b0)) bad++;
      end
      check("targeted: vdiv.vx scalar divisor matches signed quotient reference", bad == 0);

      issue_word(enc_vop(sxrv_pkg::F6_VREM, sxrv_pkg::F3_OPMVX, 5'd4, 5'd2, 5'd10),
                 64'hffff_ffff_ffff_fffd, 64'd0, unused64, ok);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd32(TOUT + 4*i, got32);
        if (got32 !== ref_vdiv32(a32[i], 32'hffff_fffd, 1'b1, 1'b1)) bad++;
      end
      check("targeted: vrem.vx scalar -3 matches signed remainder reference", bad == 0);

      issue_word(enc_vop(sxrv_pkg::F6_VDIVU, sxrv_pkg::F3_OPMVX, 5'd4, 5'd2, 5'd10),
                 64'd0, 64'd0, unused64, ok);
      issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0, unused64, ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd32(TOUT + 4*i, got32);
        if (got32 !== ref_vdiv32(a32[i], 32'd0, 1'b0, 1'b0)) bad++;
      end
      check("targeted: vdivu.vx scalar zero matches divide-by-zero reference", bad == 0);

      // Chained use: the multi-cycle divider result feeds a following vector add without
      // an intervening drain.
      for (i = 0; i < 32; i++) begin
        a32[i] = 32'd1000 + 32'(i * 37);
        b32[i] = 32'd3 + 32'(i % 5);
        wr32(TA + 4*i, a32[i]);
        wr32(TB + 4*i, b32[i]);
      end
      fc0 = fault_count;
      issue_async(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(TA), 64'd0);
      issue_async(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(TB), 64'd0);
      issue_async(enc_vop(sxrv_pkg::F6_VDIVU, sxrv_pkg::F3_OPMVV, 5'd4, 5'd2, 5'd3),
                  64'd0, 64'd0);
      issue_async(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd5, 5'd4, 5'd3),
                  64'd0, 64'd0);
      issue_async(enc_vstw(sxrv_pkg::WIDTH_32, 5'd5, 5'd10), 64'(TOUT), 64'd0);
      drain_async("targeted divide/remainder chain", fc0, ok);
      check("targeted: divide result chains into a following vector add without fault", ok);
      bad = 0;
      for (i = 0; i < 32; i++) begin
        rd32(TOUT + 4*i, got32);
        if (got32 !== ((a32[i] / b32[i]) + b32[i])) bad++;
      end
      check("targeted: chained vdivu -> vadd result matches reference", bad == 0);

      // ---- general/fractional LMUL: configuration, group multi-pass and legality ----
      begin : lmul_tests
        localparam logic [31:0] LMA = 32'h8003_5000;
        localparam logic [31:0] LMB = 32'h8003_6000;
        localparam logic [31:0] LMC = 32'h8003_7000;
        localparam logic [31:0] LMO = 32'h8003_8000;
        logic [63:0] la [0:511], lb [0:511], lc [0:511];
        logic [63:0] g64;
        logic [7:0] free_before;
        int unsigned ei;
        bit lok;

        free_before = free_pr;
        for (ei = 0; ei < 400; ei++) begin
          la[ei] = 64'h0000_0000_0000_1000 + 64'(ei * 3);
          lb[ei] = 64'h0000_0000_0000_0200 + 64'(ei * 5);
          lc[ei] = 64'h0000_0000_0010_0000 + 64'(ei);
          if (ei < 300) begin
            wr64(LMA + 8*ei, la[ei]);
            wr64(LMB + 8*ei, lb[ei]);
            wr64(LMC + 8*ei, lc[ei]);
          end
        end

        // Fractional LMUL=1/2 at SEW32: VLMAX is half of LMUL=1 (VL_ELEMS here),
        // and an AVL above VLMAX clamps to it.  Then run an ordinary vadd with vl=64
        // through the single-register fractional path.
        vset_config(64'd1000, 8'hD7);       // SEW32, LMUL=1/2, ta, ma
        csr_read(sxrv_pkg::CSR_VL, csr_val);
        check("targeted: fractional LMUL1/2 SEW32 clamps VL to VLMAX",
              csr_val == 64'(sxrv_pkg::VL_ELEMS));
        for (ei = 0; ei < 64; ei++) begin
          a32[ei] = 32'h0000_1000 + 32'(ei * 7);
          b32[ei] = 32'h0000_0040 + 32'(ei * 11);
          wr32(TA + 4*ei, a32[ei]);
          wr32(TB + 4*ei, b32[ei]);
        end
        vset_config(64'd64, 8'hD7);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(TA), 64'd0, unused64, lok);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(TB), 64'd0, unused64, lok);
        issue_word(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd4, 5'd2, 5'd3),
                   64'd0, 64'd0, unused64, lok);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(TOUT), 64'd0, unused64, lok);
        bad = 0;
        for (ei = 0; ei < 64; ei++) begin
          rd32(TOUT + 4*ei, got32);
          if (got32 !== (a32[ei] + b32[ei])) bad++;
        end
        check("targeted: fractional LMUL1/2 vadd matches reference", bad == 0);

        // Fractional LMUL=1/2 at SEW64 is reserved (LMUL < SEW/ELEN) and becomes vill.
        vset_config(64'd64, 8'hDF);         // SEW64, LMUL=1/2 -> vill
        csr_read(sxrv_pkg::CSR_VTYPE, csr_val);
        check("targeted: fractional LMUL1/2 at SEW64 sets vill and vl=0",
              csr_val[63] && (csr_val[62:0] == 63'd0));

        // LMUL=2 SEW64: load the two source groups one register at a time with
        // vsetvli LMUL=1, then execute vadd over vl=300 so the operation crosses the
        // first/second register pass.  vta=1 leaves the unused tail untouched.
        vset_config(64'd256, 8'hD8);        // SEW64 LMUL1 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(LMA), 64'd0, unused64, lok);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(LMB), 64'd0, unused64, lok);
        vset_config(64'd44, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd3, 5'd10), 64'(LMA + 2048), 64'd0, unused64, lok);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd5, 5'd10), 64'(LMB + 2048), 64'd0, unused64, lok);
        vset_config(64'd300, 8'hD9);        // SEW64 LMUL2 ta,ma
        issue_word(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd6, 5'd2, 5'd4),
                   64'd0, 64'd0, unused64, lok);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd6, 5'd10), 64'(LMO), 64'd0, unused64, lok);
        vset_config(64'd44, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd7, 5'd10), 64'(LMO + 2048), 64'd0, unused64, lok);
        bad = 0;
        for (ei = 0; ei < 300; ei++) begin
          if (ei < 256) rd64(LMO + 8*ei, g64);
          else          rd64(LMO + 2048 + 8*(ei - 256), g64);
          if (g64 !== (la[ei] + lb[ei])) bad++;
        end
        check("targeted: LMUL2 vadd group multi-pass matches 300-element reference", bad == 0);

        // LMUL=2 vmacc: old destination group v6/v7 is the accumulator; initialise it
        // one register at a time, run the multiply-add, and check the same 300 elements.
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd6, 5'd10), 64'(LMC), 64'd0, unused64, lok);
        vset_config(64'd44, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd7, 5'd10), 64'(LMC + 2048), 64'd0, unused64, lok);
        vset_config(64'd300, 8'hD9);
        issue_word(enc_vop(sxrv_pkg::F6_VMACC, sxrv_pkg::F3_OPMVV, 5'd6, 5'd2, 5'd4),
                   64'd0, 64'd0, unused64, lok);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd6, 5'd10), 64'(LMO), 64'd0, unused64, lok);
        vset_config(64'd44, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd7, 5'd10), 64'(LMO + 2048), 64'd0, unused64, lok);
        bad = 0;
        for (ei = 0; ei < 300; ei++) begin
          if (ei < 256) rd64(LMO + 8*ei, g64);
          else          rd64(LMO + 2048 + 8*(ei - 256), g64);
          if (g64 !== (lc[ei] + la[ei] * lb[ei])) bad++;
        end
        check("targeted: LMUL2 vmacc uses old destination group and matches reference", bad == 0);

        // LMUL=4 and LMUL=8 groups exercise the full group allocator (4/8 members)
        // and the multi-pass start/done sequence, even when the later passes are
        // entirely past vl (zero-walk lanes still complete their groupscore lifetime).
        vset_config(64'd128, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(LMA), 64'd0, unused64, lok);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd8, 5'd10), 64'(LMB), 64'd0, unused64, lok);
        vset_config(64'd128, 8'hDA);        // SEW64 LMUL4 ta,ma
        issue_word(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd12, 5'd4, 5'd8),
                   64'd0, 64'd0, unused64, lok);
        vset_config(64'd128, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd12, 5'd10), 64'(LMO), 64'd0, unused64, lok);
        bad = 0;
        for (ei = 0; ei < 128; ei++) begin
          rd64(LMO + 8*ei, g64);
          if (g64 !== (la[ei] + lb[ei])) bad++;
        end
        check("targeted: LMUL4 vadd group matches reference", bad == 0);

        vset_config(64'd64, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd8, 5'd10), 64'(LMA), 64'd0, unused64, lok);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd24, 5'd10), 64'(LMB), 64'd0, unused64, lok);
        vset_config(64'd64, 8'hDB);         // SEW64 LMUL8 ta,ma
        issue_word(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd16, 5'd8, 5'd24),
                   64'd0, 64'd0, unused64, lok);
        vset_config(64'd64, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd16, 5'd10), 64'(LMO), 64'd0, unused64, lok);
        bad = 0;
        for (ei = 0; ei < 64; ei++) begin
          rd64(LMO + 8*ei, g64);
          if (g64 !== (la[ei] + lb[ei])) begin
            bad++;
            if (bad <= 4)
              $display("  (LMUL8 mismatch ei=%0d got=%h want=%h)", ei, g64, la[ei]+lb[ei]);
          end
        end
        check("targeted: LMUL8 vadd group matches reference", bad == 0);

        // ---- LMUL=2 multi-pass narrowing and widening (unmasked) ----
        begin : multi_pass_cross
          localparam logic [31:0] WMA = 32'h8000_4000;
          localparam logic [31:0] WMB = 32'h8000_6000;
          localparam logic [31:0] WMC = 32'h8000_8000;
          localparam logic [31:0] WMO = 32'h8000_A000;
          logic [63:0] sv, wref;
          logic [31:0] av, bv, exp32;
          int unsigned k;

          // (a) Narrowing: 4-register EMUL=4 SEW64 source group -> 2-register LMUL=2
          // SEW32 destination.  VL=600 crosses the first destination register (512
          // elements), so both destination passes and all source pairs are exercised.
          for (k = 0; k < 1024; k++) begin
            sv = 64'hA5A5_0000_0000_0000 ^ (64'(k) * 64'h0000_0001_0000_0003) ^
                 {32'(k), 32'(~k)};
            wr64(WMA + 8*k, sv);
          end
          vset_config(64'd256, 8'hD8);
          for (k = 0; k < 4; k++)
            issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'(4 + k), 5'd10),
                       64'(WMA + 2048*k), 64'd0, unused64, lok);
          vset_config(64'd600, 8'hD1);
          issue_word(enc_vop(sxrv_pkg::F6_VNSRL, sxrv_pkg::F3_OPIVI, 5'd8, 5'd4, 5'd5),
                     64'd0, 64'd0, unused64, lok);
          vset_config(64'd512, 8'hD0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(WMO), 64'd0,
                     unused64, lok);
          vset_config(64'd88, 8'hD0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd9, 5'd10), 64'(WMO + 2048), 64'd0,
                     unused64, lok);
          bad = 0;
          for (k = 0; k < 600; k++) begin
            sv = 64'hA5A5_0000_0000_0000 ^ (64'(k) * 64'h0000_0001_0000_0003) ^
                 {32'(k), 32'(~k)};
            exp32 = 32'(sv >> 5);
            rd32(WMO + 4*k, got32);
            if (got32 !== exp32) bad++;
          end
          check("targeted: LMUL2 vnsrl.wi multi-pass matches reference", bad == 0);

          // vnclip.wi across the same two passes also checks sticky vxsat aggregation.
          csr_write(sxrv_pkg::CSR_VCSR, 64'd0);
          vset_config(64'd600, 8'hD1);
          issue_word(enc_vnclip_wi(5'd10, 5'd4, 5'd1), 64'd0, 64'd0, unused64, lok);
          vset_config(64'd512, 8'hD0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd10, 5'd10), 64'(WMO), 64'd0,
                     unused64, lok);
          vset_config(64'd88, 8'hD0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd11, 5'd10), 64'(WMO + 2048), 64'd0,
                     unused64, lok);
          bad = 0;
          for (k = 0; k < 600; k++) begin
            sv = 64'hA5A5_0000_0000_0000 ^ (64'(k) * 64'h0000_0001_0000_0003) ^
                 {32'(k), 32'(~k)};
            exp32 = ref_vnclip_s32_shift1(sv);
            rd32(WMO + 4*k, got32);
            if (got32 !== exp32) bad++;
          end
          csr_read(sxrv_pkg::CSR_VXSAT, csr_val);
          check("targeted: LMUL2 vnclip.wi multi-pass matches reference", bad == 0);
          check("targeted: LMUL2 multi-pass vnclip preserves sticky vxsat", csr_val[0]);
          csr_write(sxrv_pkg::CSR_VCSR, 64'd0);

          // (b) Widening: 2-register LMUL=2 SEW32 sources -> 4-register EMUL=4 SEW64
          // destination; VL=600 crosses the first destination register pair (512).
          for (k = 0; k < 600; k++) begin
            av = 32'h1000_0000 + 32'(k * 7);
            bv = 32'h0001_0000 + 32'(k * 3);
            wr32(WMA + 4*k, av);
            wr32(WMB + 4*k, bv);
            wr64(WMC + 8*k, 64'h0000_0000_00C0_0000 + 64'(k) * 64'd11);
          end
          vset_config(64'd512, 8'hD0);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(WMA), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd5, 5'd10), 64'(WMA + 2048), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd6, 5'd10), 64'(WMB), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd7, 5'd10), 64'(WMB + 2048), 64'd0,
                     unused64, lok);
          vset_config(64'd600, 8'hD1);
          issue_word(enc_vop(sxrv_pkg::F6_VWADDU, sxrv_pkg::F3_OPMVV, 5'd12, 5'd4, 5'd6),
                     64'd0, 64'd0, unused64, lok);
          vset_config(64'd256, 8'hD8);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd12, 5'd10), 64'(WMO), 64'd0,
                     unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd13, 5'd10), 64'(WMO + 2048), 64'd0,
                     unused64, lok);
          vset_config(64'd88, 8'hD8);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd14, 5'd10), 64'(WMO + 4096), 64'd0,
                     unused64, lok);
          bad = 0;
          for (k = 0; k < 600; k++) begin
            av = 32'h1000_0000 + 32'(k * 7);
            bv = 32'h0001_0000 + 32'(k * 3);
            wref = 64'(av) + 64'(bv);
            rd64(WMO + 8*k, g64);
            if (g64 !== wref) bad++;
          end
          check("targeted: LMUL2 vwaddu.vv multi-pass matches reference", bad == 0);

          // (c) Widening MAC consumes the EMUL=4 old destination group pass by pass.
          vset_config(64'd256, 8'hD8);
          for (k = 0; k < 4; k++)
            issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'(12 + k), 5'd10),
                       64'(WMC + 2048*k), 64'd0, unused64, lok);
          vset_config(64'd600, 8'hD1);
          issue_word(enc_vop(sxrv_pkg::F6_VWMACCU, sxrv_pkg::F3_OPMVV, 5'd12, 5'd4, 5'd6),
                     64'd0, 64'd0, unused64, lok);
          vset_config(64'd256, 8'hD8);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd12, 5'd10), 64'(WMO), 64'd0,
                     unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd13, 5'd10), 64'(WMO + 2048), 64'd0,
                     unused64, lok);
          vset_config(64'd88, 8'hD8);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd14, 5'd10), 64'(WMO + 4096), 64'd0,
                     unused64, lok);
          bad = 0;
          for (k = 0; k < 600; k++) begin
            av = 32'h1000_0000 + 32'(k * 7);
            bv = 32'h0001_0000 + 32'(k * 3);
            wref = 64'h0000_0000_00C0_0000 + 64'(k) * 64'd11 +
                   64'(av) * 64'(bv);
            rd64(WMO + 8*k, g64);
            if (g64 !== wref) bad++;
          end
          check("targeted: LMUL2 vwmaccu.vv multi-pass matches reference", bad == 0);

          // (d) Widening .wv reads a 4-register EMUL=4 wide source across passes.
          vset_config(64'd256, 8'hD8);
          for (k = 0; k < 4; k++)
            issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'(16 + k), 5'd10),
                       64'(WMC + 2048*k), 64'd0, unused64, lok);
          vset_config(64'd600, 8'hD1);
          issue_word(enc_vop(sxrv_pkg::F6_VWADDU_W, sxrv_pkg::F3_OPMVV,
                             5'd20, 5'd16, 5'd4),
                     64'd0, 64'd0, unused64, lok);
          vset_config(64'd256, 8'hD8);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd20, 5'd10), 64'(WMO), 64'd0,
                     unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd21, 5'd10), 64'(WMO + 2048), 64'd0,
                     unused64, lok);
          vset_config(64'd88, 8'hD8);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd22, 5'd10), 64'(WMO + 4096), 64'd0,
                     unused64, lok);
          bad = 0;
          for (k = 0; k < 600; k++) begin
            av = 32'h1000_0000 + 32'(k * 7);
            wref = 64'h0000_0000_00C0_0000 + 64'(k) * 64'd11 + 64'(av);
            rd64(WMO + 8*k, g64);
            if (g64 !== wref) bad++;
          end
          check("targeted: LMUL2 vwaddu.wv multi-pass matches reference", bad == 0);

          // (e) LMUL=4 narrowing: 8-register EMUL=8 source -> 4-register destination.
          // VL=1100 crosses two full destination registers and part of a third, and the
          // fourth pass has zero active elements (tail-agnostic policy).
          for (k = 0; k < 1280; k++) begin
            sv = 64'h5A5A_0000_0000_0000 ^ (64'(k) * 64'h0000_0003_0000_0001) ^
                 {32'(~k), 32'(k)};
            wr64(WMA + 8*k, sv);
          end
          vset_config(64'd256, 8'hD8);
          for (k = 0; k < 5; k++)
            issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'(8 + k), 5'd10),
                       64'(WMA + 2048*k), 64'd0, unused64, lok);
          vset_config(64'd1100, 8'hD2);
          issue_word(enc_vop(sxrv_pkg::F6_VNSRL, sxrv_pkg::F3_OPIVI, 5'd16, 5'd8, 5'd7),
                     64'd0, 64'd0, unused64, lok);
          vset_config(64'd512, 8'hD0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd16, 5'd10), 64'(WMO), 64'd0,
                     unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd17, 5'd10), 64'(WMO + 2048), 64'd0,
                     unused64, lok);
          vset_config(64'd76, 8'hD0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd18, 5'd10), 64'(WMO + 4096), 64'd0,
                     unused64, lok);
          bad = 0;
          for (k = 0; k < 1100; k++) begin
            sv = 64'h5A5A_0000_0000_0000 ^ (64'(k) * 64'h0000_0003_0000_0001) ^
                 {32'(~k), 32'(k)};
            exp32 = 32'(sv >> 7);
            rd32(WMO + 4*k, got32);
            if (got32 !== exp32) bad++;
          end
          check("targeted: LMUL4 vnsrl.wi four-pass matches reference", bad == 0);

          // (f) LMUL=4 widening: 4-register LMUL sources -> 8-register EMUL=8 destination.
          // VL=1100 spans three source passes plus a zero-active fourth pass.
          for (k = 0; k < 1536; k++) begin
            av = 32'h0100_0000 + 32'(k * 11);
            bv = 32'h0000_1000 + 32'(k * 5);
            wr32(WMA + 4*k, av);
            wr32(WMB + 4*k, bv);
          end
          vset_config(64'd512, 8'hD0);
          for (k = 0; k < 3; k++) begin
            issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'(16 + k), 5'd10),
                       64'(WMA + 2048*k), 64'd0, unused64, lok);
            issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'(20 + k), 5'd10),
                       64'(WMB + 2048*k), 64'd0, unused64, lok);
          end
          vset_config(64'd1100, 8'hD2);
          issue_word(enc_vop(sxrv_pkg::F6_VWADDU, sxrv_pkg::F3_OPMVV, 5'd8, 5'd16, 5'd20),
                     64'd0, 64'd0, unused64, lok);
          vset_config(64'd256, 8'hD8);
          for (k = 0; k < 4; k++)
            issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'(8 + k), 5'd10),
                       64'(WMO + 2048*k), 64'd0, unused64, lok);
          vset_config(64'd76, 8'hD8);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd12, 5'd10), 64'(WMO + 8192), 64'd0,
                     unused64, lok);
          bad = 0;
          for (k = 0; k < 1100; k++) begin
            av = 32'h0100_0000 + 32'(k * 11);
            bv = 32'h0000_1000 + 32'(k * 5);
            wref = 64'(av) + 64'(bv);
            rd64(WMO + 8*k, g64);
            if (g64 !== wref) bad++;
          end
          check("targeted: LMUL4 vwaddu.vv four-pass matches reference", bad == 0);
        end

        // ---- LMUL=2 multi-pass SFU RCP with vta=0 tail preservation ----
        begin : sfu_multi_pass
          localparam logic [31:0] SMA  = 32'h8000_4000;
          localparam logic [31:0] SOLD = 32'h8000_6000;
          localparam logic [31:0] SOUT = 32'h8000_8000;
          logic [31:0] srcv, oldv, expv;
          int unsigned sk, bad_tail;

          for (sk = 0; sk < 1536; sk++) begin
            oldv = 32'hD000_0000 + 32'(sk);
            wr32(SOLD + 4*sk, oldv);
            if (sk < 1024) begin
              srcv = {1'b0, 8'(120 + (sk % 15)), 23'h0};
              wr32(SMA + 4*sk, srcv);
            end
          end
          vset_config(64'd512, 8'hD0);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(SMA), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd9, 5'd10), 64'(SMA + 2048), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(SOLD), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd5, 5'd10), 64'(SOLD + 2048), 64'd0,
                     unused64, lok);
          vset_config(64'd600, 8'h11); // SEW32, LMUL2, vta=0, vma=0
          issue_word(enc_vsfu(6'd3, 5'd4, 5'd8), 64'd0, 64'd0, unused64, lok);
          vset_config(64'd512, 8'hD0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(SOUT), 64'd0,
                     unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd5, 5'd10), 64'(SOUT + 2048), 64'd0,
                     unused64, lok);
          bad = 0;
          bad_tail = 0;
          for (sk = 0; sk < 1024; sk++) begin
            expv = (sk < 600)
                 ? {1'b0, 8'(254 - (120 + (sk % 15))), 23'h0}
                 : (32'hD000_0000 + 32'(sk));
            rd32(SOUT + 4*sk, got32);
            if (sk < 600) begin
              if (got32 !== expv) bad++;
            end else if (sk >= 512) begin
              if (got32 !== expv) bad_tail++;
            end
          end
          check("targeted: LMUL2 vsfu.rcp multi-pass matches exact powers-of-two reference",
                bad == 0);
          check("targeted: LMUL2 vsfu.rcp vta=0 preserves second-pass tail",
                bad_tail == 0);

          // LMUL=4: pass 0 and 1 compute (88 elements in pass 1), passes 2 and 3
          // have zero active elements and must copy the old destination under vta=0.
          vset_config(64'd512, 8'hD0);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(SMA), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd9, 5'd10), 64'(SMA + 2048), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(SOLD), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd5, 5'd10), 64'(SOLD + 2048), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd6, 5'd10), 64'(SOLD + 4096), 64'd0,
                     unused64, lok);
          vset_config(64'd600, 8'h12); // SEW32, LMUL4, vta=0, vma=0
          issue_word(enc_vsfu(6'd3, 5'd4, 5'd8), 64'd0, 64'd0, unused64, lok);
          vset_config(64'd512, 8'hD0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(SOUT), 64'd0,
                     unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd5, 5'd10), 64'(SOUT + 2048), 64'd0,
                     unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd6, 5'd10), 64'(SOUT + 4096), 64'd0,
                     unused64, lok);
          bad = 0;
          bad_tail = 0;
          for (sk = 0; sk < 1536; sk++) begin
            expv = (sk < 600)
                 ? {1'b0, 8'(254 - (120 + (sk % 15))), 23'h0}
                 : (32'hD000_0000 + 32'(sk));
            rd32(SOUT + 4*sk, got32);
            if (sk < 600) begin
              if (got32 !== expv) bad++;
            end else if (got32 !== expv) begin
              bad_tail++;
            end
          end
          check("targeted: LMUL4 vsfu.rcp four-pass matches exact reference", bad == 0);
          check("targeted: LMUL4 vsfu.rcp zero-active passes preserve old destination",
                bad_tail == 0);

          // Fractional LMUL=1/2 at SEW32 uses the same per-lane SFU path with VLMAX=256.
          vset_config(64'd100, 8'hD7);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(SMA), 64'd0,
                     unused64, lok);
          issue_word(enc_vsfu(6'd3, 5'd4, 5'd8), 64'd0, 64'd0, unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(SOUT), 64'd0,
                     unused64, lok);
          bad = 0;
          for (sk = 0; sk < 100; sk++) begin
            expv = {1'b0, 8'(254 - (120 + (sk % 15))), 23'h0};
            rd32(SOUT + 4*sk, got32);
            if (got32 !== expv) bad++;
          end
          check("targeted: fractional LMUL1/2 vsfu.rcp matches exact reference", bad == 0);

          // ---- masked SFU primitives: v0 prefetch, vstart and vma/vta policy ----
          begin : sfu_mask_lmul1
            localparam logic [31:0] SMASK = 32'h8000_A000;
            logic [31:0] mw, expm, gotm;
            int unsigned mk, mb, mi;
            vset_config(64'd512, 8'hD0);
            issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(SMA), 64'd0,
                       unused64, lok);
            issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(SOLD), 64'd0,
                       unused64, lok);
            for (mk = 0; mk < 32; mk++) begin
              mw = 32'd0;
              for (mb = 0; mb < 32; mb++) begin
                mi = mk * 32 + mb;
                if ((mi < 96) && ((mi % 3) != 0)) mw[mb] = 1'b1;
              end
              wr32(SMASK + 4*mk, mw);
            end
            vset_config(64'd128, 8'hC0);
            issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(SMASK), 64'd0,
                       unused64, lok);
            vset_config(64'd96, 8'h10); // SEW32 LMUL1 vta=0 vma=0
            csr_write(sxrv_pkg::CSR_VSTART, 64'd5);
            issue_word(enc_vsfu_vm(6'd3, 1'b0, 5'd4, 5'd8), 64'd0, 64'd0,
                       unused64, lok);
            vset_config(64'd512, 8'hD0);
            issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(SOUT), 64'd0,
                       unused64, lok);
            bad = 0;
            for (sk = 0; sk < 512; sk++) begin
              rd32(SOUT + 4*sk, gotm);
              if ((sk < 96) && (sk >= 5) && ((sk % 3) != 0))
                expm = {1'b0, 8'(254 - (120 + (sk % 15))), 23'h0};
              else
                expm = 32'hD000_0000 + 32'(sk);
              if (gotm !== expm) bad++;
            end
            check("targeted: masked LMUL1 vsfu.rcp applies v0, vstart and vma0/vta0",
                  bad == 0);
          end

          begin : sfu_mask_lmul2
            localparam logic [31:0] SMASK2 = 32'h8000_A000;
            logic [31:0] mw, expm, gotm;
            int unsigned mk, mb, mi;
            vset_config(64'd1024, 8'hD1);
            issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(SMA), 64'd0,
                       unused64, lok);
            issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(SOLD), 64'd0,
                       unused64, lok);
            for (mk = 0; mk < 32; mk++) begin
              mw = 32'd0;
              for (mb = 0; mb < 32; mb++) begin
                mi = mk * 32 + mb;
                if ((mi < 700) && ((mi % 5) != 0)) mw[mb] = 1'b1;
              end
              wr32(SMASK2 + 4*mk, mw);
            end
            vset_config(64'd128, 8'hC0);
            issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(SMASK2), 64'd0,
                       unused64, lok);
            vset_config(64'd700, 8'h11); // SEW32 LMUL2 vta=0 vma=0
            issue_word(enc_vsfu_vm(6'd3, 1'b0, 5'd4, 5'd8), 64'd0, 64'd0,
                       unused64, lok);
            vset_config(64'd512, 8'hD0);
            issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(SOUT), 64'd0,
                       unused64, lok);
            issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd5, 5'd10), 64'(SOUT + 2048), 64'd0,
                       unused64, lok);
            bad = 0;
            for (sk = 0; sk < 1024; sk++) begin
              rd32(SOUT + 4*sk, gotm);
              if ((sk < 700) && ((sk % 5) != 0))
                expm = {1'b0, 8'(254 - (120 + (sk % 15))), 23'h0};
              else
                expm = 32'hD000_0000 + 32'(sk);
              if (gotm !== expm) bad++;
            end
            check("targeted: masked LMUL2 vsfu.rcp spans both passes from packed v0",
                  bad == 0);
          end

          begin : sfu_mask_agnostic
            localparam logic [31:0] SMASK3 = 32'h8000_A000;
            logic [31:0] mw, expm, gotm;
            vset_config(64'd512, 8'hD0);
            issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(SMA), 64'd0,
                       unused64, lok);
            issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(SOLD), 64'd0,
                       unused64, lok);
            for (int unsigned mk = 0; mk < 16; mk++) begin
              mw = 32'd0;
              for (int unsigned mb = 0; mb < 32; mb++) begin
                if ((mk * 32 + mb) < 37 && (((mk * 32 + mb) % 2) == 0)) mw[mb] = 1'b1;
              end
              wr32(SMASK3 + 4*mk, mw);
            end
            vset_config(64'd64, 8'hC0);
            issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(SMASK3), 64'd0,
                       unused64, lok);
            vset_config(64'd37, 8'hD0); // SEW32 LMUL1 vta=1 vma=1
            issue_word(enc_vsfu_vm(6'd3, 1'b0, 5'd4, 5'd8), 64'd0, 64'd0,
                       unused64, lok);
            vset_config(64'd512, 8'hD0);
            issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(SOUT), 64'd0,
                       unused64, lok);
            bad = 0;
            for (sk = 0; sk < 37; sk++) begin
              rd32(SOUT + 4*sk, gotm);
              if ((sk % 2) == 0)
                expm = {1'b0, 8'(254 - (120 + (sk % 15))), 23'h0};
              else
                expm = 32'hFFFF_FFFF;
              if (gotm !== expm) bad++;
            end
            check("targeted: masked vsfu vma=1 fills agnostic slots with ones", bad == 0);
          end

          // A masked FP8 conversion may not write the mask register v0.
          begin
            logic [31:0] bad_cvt;
            vset_config(64'd64, 8'h10);
            bad_cvt = enc_fp8cvt_vm(sxrv_pkg::F6_VF8CVTW_F32, 1'b0,
                                    5'd0, 5'd2, 5'd0);
            issue_expect_fault(bad_cvt, "masked FP8 conversion with destination v0");
          end

          // A masked SFU primitive may not write the mask register v0.
          begin
            logic [31:0] bad_vd0;
            vset_config(64'd64, 8'h10);
            bad_vd0 = enc_vsfu_vm(6'd3, 1'b0, 5'd0, 5'd8);
            issue_expect_fault(bad_vd0, "masked vsfu destination v0");
          end
        end

        // ---- multi-pass unit-stride memory: LMUL=2/4/8 loads and stores ----
        begin : mem_group_pass
          localparam logic [31:0] DSA  = 32'h8000_4000;
          localparam logic [31:0] DSO  = 32'h8000_6000;
          localparam logic [31:0] DOLD = 32'h8000_8000;
          localparam logic [31:0] DOUT = 32'h8000_A000;
          logic [31:0] dv, dold, expv;
          int unsigned dk;

          // (a) LMUL=2 load + store roundtrip, VL=600 (512 + 88 elements).
          for (dk = 0; dk < 1100; dk++) begin
            dv = 32'h1300_0000 + 32'(dk * 13) ^ 32'(dk << 8);
            wr32(DSA + 4*dk, dv);
            wr32(DSO + 4*dk, 32'hDEAD_0000 + 32'(dk));
          end
          vset_config(64'd600, 8'hD1);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(DSA), 64'd0,
                     unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(DSO), 64'd0,
                     unused64, lok);
          bad = 0;
          for (dk = 0; dk < 1100; dk++) begin
            rd32(DSO + 4*dk, got32);
            expv = (dk < 600) ? (32'h1300_0000 + 32'(dk * 13) ^ 32'(dk << 8))
                              : (32'hDEAD_0000 + 32'(dk));
            if (got32 !== expv) bad++;
          end
          check("targeted: LMUL2 vle32/vse32 roundtrip and guard match", bad == 0);

          // (b) LMUL=4 roundtrip, VL=1100 (three active passes plus a zero-active fourth).
          for (dk = 0; dk < 1120; dk++) begin
            dv = 32'h2400_0000 + 32'(dk * 17) ^ 32'(dk << 5);
            wr32(DSA + 4*dk, dv);
            wr32(DSO + 4*dk, 32'hBEEF_0000 + 32'(dk));
          end
          vset_config(64'd1100, 8'hD2);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(DSA), 64'd0,
                     unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(DSO), 64'd0,
                     unused64, lok);
          bad = 0;
          for (dk = 0; dk < 1120; dk++) begin
            rd32(DSO + 4*dk, got32);
            expv = (dk < 1100) ? (32'h2400_0000 + 32'(dk * 17) ^ 32'(dk << 5))
                               : (32'hBEEF_0000 + 32'(dk));
            if (got32 !== expv) bad++;
          end
          check("targeted: LMUL4 vle32/vse32 four-pass roundtrip and guard match", bad == 0);

          // (c) LMUL=8 load + store with VL=300: seven zero-active passes complete the
          // destination under ta/ma and the store spends no memory traffic in those passes.
          for (dk = 0; dk < 312; dk++) begin
            dv = 32'h3500_0000 + 32'(dk * 19);
            wr32(DSA + 4*dk, dv);
            wr32(DSO + 4*dk, 32'hCAFE_0000 + 32'(dk));
          end
          vset_config(64'd300, 8'hD3);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(DSA), 64'd0,
                     unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(DSO), 64'd0,
                     unused64, lok);
          bad = 0;
          for (dk = 0; dk < 312; dk++) begin
            rd32(DSO + 4*dk, got32);
            expv = (dk < 300) ? (32'h3500_0000 + 32'(dk * 19))
                              : (32'hCAFE_0000 + 32'(dk));
            if (got32 !== expv) bad++;
          end
          check("targeted: LMUL8 vle32/vse32 eight-pass roundtrip and guard match", bad == 0);

          // (d) LMUL=2 load with vta=0: second pass computes 88 elements and preserves the
          // old destination values for elements 600..1023.
          for (dk = 0; dk < 1024; dk++) begin
            wr32(DSA + 4*dk, 32'h4500_0000 + 32'(dk * 23));
            wr32(DOLD + 4*dk, 32'h6600_0000 + 32'(dk));
          end
          vset_config(64'd512, 8'hD0);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(DOLD), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd5, 5'd10), 64'(DOLD + 2048), 64'd0,
                     unused64, lok);
          vset_config(64'd600, 8'h11); // SEW32, LMUL2, vta=0, vma=0
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(DSA), 64'd0,
                     unused64, lok);
          vset_config(64'd512, 8'hD0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(DOUT), 64'd0,
                     unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd5, 5'd10), 64'(DOUT + 2048), 64'd0,
                     unused64, lok);
          bad = 0;
          for (dk = 0; dk < 1024; dk++) begin
            rd32(DOUT + 4*dk, got32);
            expv = (dk < 600) ? (32'h4500_0000 + 32'(dk * 23))
                              : (32'h6600_0000 + 32'(dk));
            if (got32 !== expv) bad++;
          end
          check("targeted: LMUL2 vle32 vta=0 preserves tail across passes", bad == 0);
        end

        // ---- multi-register mask storage: LMUL=4 SEW8 mask bits span two physical lanes ----
        begin : mask_storage_test
          localparam logic [31:0] MKA = 32'h8000_4000;
          localparam logic [31:0] MKB = 32'h8000_6000;
          localparam logic [31:0] MKO = 32'h8000_8000;
          localparam logic [31:0] MKS = 32'h8000_A000;
          localparam logic [31:0] MKM = 32'h8000_C000;
          localparam logic [31:0] MKL = 32'h8000_E000;
          localparam logic [31:0] MOD = 32'h8000_2000;
          localparam int unsigned MVL = 5000;
          logic [31:0] mw;
          logic [7:0]  wantb, gotb;
          int unsigned mk, mb;
          bit exp_m;

          // A and B byte patterns; equal for k%7==0, unequal otherwise.  VL=5000 makes the
          // mask bits 4096..4999 land in physical lane 1 of the mask register.
          for (mb = 0; mb < (MVL + 64 + 3) / 4; mb++) begin
            logic [31:0] wa, wb, wl, wd;
            wa = '0; wb = '0; wl = '0; wd = '0;
            for (int unsigned j = 0; j < 4; j++) begin
              automatic int unsigned kk = mb * 4 + j;
              if (kk <= MVL + 63) begin
                automatic logic [7:0] av = 8'((kk * 3) + 1);
                automatic logic [7:0] bv = ((kk % 7) == 0) ? av : 8'((kk * 5) + 2);
                wa[j*8 +: 8] = av;
                wb[j*8 +: 8] = bv;
                wl[j*8 +: 8] = 8'((kk * 11) + 7);
                wd[j*8 +: 8] = 8'((kk * 17) + 9);
              end
            end
            wr32(MKA + 4*mb, wa);
            wr32(MKB + 4*mb, wb);
            wr32(MKL + 4*mb, wl);
            wr32(MOD + 4*mb, wd);
            wr32(MKO + 4*mb, 32'h0);
            wr32(MKS + 4*mb, 32'hAAAA_AAAA);
          end

          vset_config(64'(MVL), 8'hC2); // SEW8, LMUL4, ta, ma
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd8, 5'd10), 64'(MKA), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd12, 5'd10), 64'(MKB), 64'd0,
                     unused64, lok);
          // Mask destination across the LMUL4 source groups: v0 = (v8 == v12).
          issue_word(enc_vop(sxrv_pkg::F6_VMSEQ, sxrv_pkg::F3_OPIVV, 5'd0, 5'd8, 5'd12),
                     64'd0, 64'd0, unused64, lok);
          // Dump the full mask register bytes with an LMUL1 SEW8 store (VL=2048 bytes).
          vset_config(64'd2048, 8'hC0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(MKM), 64'd0,
                     unused64, lok);
          bad = 0;
          for (mb = 0; mb < 625; mb++) begin
            rd32(MKM + 4*(mb/4), mw);
            gotb = mw[8*(mb%4) +: 8];
            wantb = '0;
            for (int unsigned j = 0; j < 8; j++) begin
              automatic int unsigned kk = mb * 8 + j;
              if (kk < MVL) begin
                automatic logic [7:0] av = 8'((kk * 3) + 1);
                automatic logic [7:0] bv = ((kk % 7) == 0) ? av : 8'((kk * 5) + 2);
                wantb[j] = (av === bv);
              end
            end
            if (gotb !== wantb) bad++;
          end
          check("targeted: LMUL4 mask-destination writes packed bits across lane slices", bad == 0);

          // Masked VFU add using the just-written v0 (mask fetch spans lane 0 and lane 1).
          vset_config(64'(MVL), 8'hC2);
          issue_word({sxrv_pkg::F6_VADD, 1'b0, 5'd8, 5'd12, sxrv_pkg::F3_OPIVV, 5'd16,
                      sxrv_pkg::OPC_OP_V}, 64'd0, 64'd0, unused64, lok);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_8, 5'd16, 5'd10), 64'(MKO), 64'd0,
                     unused64, lok);
          bad = 0;
          for (mk = 0; mk < MVL; mk++) begin
            automatic logic [7:0] av = 8'((mk * 3) + 1);
            automatic logic [7:0] bv = ((mk % 7) == 0) ? av : 8'((mk * 5) + 2);
            exp_m = (av === bv);
            rd32(MKO + 4*(mk/4), mw);
            gotb = mw[8*(mk%4) +: 8];
            wantb = exp_m ? 8'(av + bv) : 8'hFF;
            if (gotb !== wantb) bad++;
          end
          check("targeted: LMUL4 masked vadd fetches masks from both lanes per pass", bad == 0);

          // Masked HBLSU store: selected bytes copy v8, cleared bytes leave 0xAA untouched.
          vset_config(64'(MVL), 8'hC2);
          issue_word({3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b0, sxrv_pkg::LUMOP_NORMAL,
                      5'd10, sxrv_pkg::WIDTH_8, 5'd8, sxrv_pkg::OPC_STORE_FP},
                     64'(MKS), 64'd0, unused64, lok);
          bad = 0;
          for (mk = 0; mk < MVL + 32; mk++) begin
            automatic logic [7:0] av = 8'((mk * 3) + 1);
            automatic logic [7:0] bv = ((mk % 7) == 0) ? av : 8'((mk * 5) + 2);
            exp_m = (av === bv);
            rd32(MKS + 4*(mk/4), mw);
            gotb = mw[8*(mk%4) +: 8];
            wantb = (mk < MVL && exp_m) ? av : 8'hAA;
            if (gotb !== wantb) bad++;
          end
          check("targeted: LMUL4 masked vse8 store uses cross-lane mask bits and preserves gaps",
                bad == 0);
          // Masked HBLSU load under vma=0: selected bytes come from MKL, cleared bytes keep
          // the old destination, and the mask fetch again crosses the physical lane boundary
          // at bit 4096.  Seed the destination group first so an agnostic fill cannot pass.
          vset_config(64'(MVL), 8'hC2);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd16, 5'd10), 64'(MOD), 64'd0,
                     unused64, lok);
          vset_config(64'(MVL), 8'h42); // SEW8, LMUL4, vta=1, vma=0
          issue_word({3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b0, sxrv_pkg::LUMOP_NORMAL,
                      5'd10, sxrv_pkg::WIDTH_8, 5'd16, sxrv_pkg::OPC_LOAD_FP},
                     64'(MKL), 64'd0, unused64, lok);
          vset_config(64'(MVL), 8'hC2);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_8, 5'd16, 5'd10), 64'(MKO), 64'd0,
                     unused64, lok);
          bad = 0;
          for (mk = 0; mk < MVL; mk++) begin
            automatic logic [7:0] av = 8'((mk * 3) + 1);
            automatic logic [7:0] bv = ((mk % 7) == 0) ? av : 8'((mk * 5) + 2);
            exp_m = (av === bv);
            rd32(MKO + 4*(mk/4), mw);
            gotb = mw[8*(mk%4) +: 8];
            wantb = exp_m ? 8'((mk * 11) + 7) : 8'((mk * 17) + 9);
            if (gotb !== wantb) bad++;
          end
          check("targeted: LMUL4 masked vle8 load uses cross-lane mask bits and vma=0",
                bad == 0);
          // Masked comparison with LMUL4 and vma=0: its destination is a mask register v1
          // that spans the same two physical lanes, its v0 predicate comes from the mask
          // destination just written, and the old destination mask (v1) is fetched as the
          // second mask phase for the inactive bits.
          for (mb = 0; mb < 256; mb++) begin
            logic [31:0] wo;
            wo = '0;
            for (int unsigned j = 0; j < 4; j++)
              wo[j*8 +: 8] = 8'((((mb * 4) + j) * 13) + 5);
            wr32(MKO + 4*mb, wo);
          end
          vset_config(64'd1024, 8'hC0); // LMUL1 SEW8, ta/ma: fill v1's first 8K mask bits
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd1, 5'd10), 64'(MKO), 64'd0,
                     unused64, lok);
          vset_config(64'(MVL), 8'h42); // LMUL4 SEW8, vta=1, vma=0
          issue_word({sxrv_pkg::F6_VMSNE, 1'b0, 5'd8, 5'd12, sxrv_pkg::F3_OPIVV,
                      5'd1, sxrv_pkg::OPC_OP_V}, 64'd0, 64'd0, unused64, lok);
          vset_config(64'd1024, 8'hC0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_8, 5'd1, 5'd10), 64'(MKM), 64'd0,
                     unused64, lok);
          bad = 0;
          for (mb = 0; mb < 625; mb++) begin
            automatic logic [7:0] oldb = 8'((mb * 13) + 5);
            rd32(MKM + 4*(mb/4), mw);
            gotb = mw[8*(mb%4) +: 8];
            wantb = '0;
            for (int unsigned j = 0; j < 8; j++) begin
              automatic int unsigned kk = mb * 8 + j;
              wantb[j] = ((kk % 7) == 0) ? 1'b0 : oldb[j];
            end
            if (gotb !== wantb) bad++;
          end
          check("targeted: LMUL4 masked vmsne builds mask with cross-lane fetch and old mask",
                bad == 0);
        end

        // ---- HOLSU multi-pass indexed gather/scatter, masks and per-pass tail policy ----
        begin : indexed_lmul_test
          localparam logic [31:0] G_MEM   = 32'h8000_0000;   // 1024 x 64-bit gather data
          localparam logic [31:0] S_MEM   = 32'h8000_2000;   // 1024 x 64-bit scatter target
          localparam logic [31:0] OFF_MEM = 32'h8000_4000;   // 1024 offsets
          localparam logic [31:0] OLD_MEM = 32'h8000_6000;   // old-destination patterns
          localparam logic [31:0] OUT_MEM = 32'h8000_8000;   // LMUL4 gather output
          localparam logic [31:0] OUT2_MEM= 32'h8000_A000;   // LMUL2 masked gather output
          localparam logic [31:0] MASK_MEM= 32'h8000_C000;   // 64 bytes = 512 mask bits
          localparam logic [31:0] SDATA_MEM=32'h8000_E000;   // 512 x 64-bit scatter data
          localparam logic [63:0] GVAL_BASE = 64'h1111_0000_0000_0000;
          localparam logic [63:0] OVAL_BASE = 64'hA5A5_0000_0000_0000;
          localparam logic [63:0] SVAL_BASE = 64'h5555_0000_0000_0000;
          localparam logic [63:0] SENT     = 64'hC1C1_C1C1_C1C1_C1C1;
          logic [31:0] mword;
          logic [63:0] want64, got64;
          int unsigned g, k, bad;
          bit mbit;

          // Prepare data, offsets, old destination and scatter source patterns.
          for (g = 0; g < 1024; g++) begin
            wr64(G_MEM + 8*g, GVAL_BASE + 64'(g));
            wr64(OFF_MEM + 8*g, 64'(8*g));
            wr64(OLD_MEM + 8*g, OVAL_BASE + 64'(g));
            wr64(S_MEM + 8*g, SENT);
          end
          for (g = 0; g < 512; g++)
            wr64(SDATA_MEM + 8*g, SVAL_BASE + 64'(g));

          // Mask bits: only active elements below VL=300 with g%3 != 0 are selected.
          for (k = 0; k < 16; k++) begin
            mword = 32'd0;
            for (int unsigned b = 0; b < 32; b++) begin
              automatic int unsigned gg = k * 32 + b;
              if ((gg < 300) && ((gg % 3) != 0)) mword[b] = 1'b1;
            end
            wr32(MASK_MEM + 4*k, mword);
          end

          // Load offset groups: LMUL4 (v4..v7) and LMUL2 (v16..v17).
          vset_config(64'd1024, 8'hDA); // SEW64 LMUL4 ta/ma
          issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(OFF_MEM), 64'd0,
                     unused64, lok);
          vset_config(64'd512, 8'hD9);  // SEW64 LMUL2 ta/ma
          issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd16, 5'd10), 64'(OFF_MEM), 64'd0,
                     unused64, lok);
          // Seed the architectural destination groups (v8..v11 for the LMUL4 gather,
          // v18..v19 for the LMUL2 masked gather) with the old-destination pattern:
          // vd is the old destination the tail/masked policy preserves.
          vset_config(64'd1024, 8'hDA);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd8, 5'd10), 64'(OLD_MEM), 64'd0,
                     unused64, lok);
          vset_config(64'd512, 8'hD9);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd18, 5'd10), 64'(OLD_MEM), 64'd0,
                     unused64, lok);
          // Pack the mask into v0 via a LMUL1 SEW8 load (64 bytes = 512 mask bits).
          vset_config(64'd64, 8'hC0);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(MASK_MEM), 64'd0,
                     unused64, lok);

          // 1) LMUL4 unmasked gather, VL=600, vta=0: passes 0/1 full, pass2 88, pass3 0;
          //    tail elements are copied from the old destination across every member.
          vset_config(64'd600, 8'h1A); // SEW64 LMUL4 vta=0 vma=0
          issue_word(enc_vgather_e64(5'd8, 5'd4, 5'd10, 1'b1), 64'(G_MEM), 64'd0,
                     unused64, lok);
          vset_config(64'd1024, 8'hDA);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd8, 5'd10), 64'(OUT_MEM), 64'd0,
                     unused64, lok);
          bad = 0;
          for (g = 0; g < 1024; g++) begin
            rd64(OUT_MEM + 8*g, got64);
            want64 = (g < 600) ? (GVAL_BASE + 64'(g)) : (OVAL_BASE + 64'(g));
            if (got64 !== want64) bad++;
          end
          check("targeted: LMUL4 indexed gather multi-pass with vta=0 tail copy",
                bad == 0);

          // 2) LMUL2 masked gather, VL=300, vma=0 vta=0: selected elements load from
          //    memory, masked-off active and tail elements preserve the old destination.
          vset_config(64'd300, 8'h19); // SEW64 LMUL2 vta=0 vma=0
          issue_word(enc_vgather_e64(5'd18, 5'd16, 5'd10, 1'b0), 64'(G_MEM), 64'd0,
                     unused64, lok);
          vset_config(64'd512, 8'hD9);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd18, 5'd10), 64'(OUT2_MEM), 64'd0,
                     unused64, lok);
          bad = 0;
          for (g = 0; g < 512; g++) begin
            rd64(OUT2_MEM + 8*g, got64);
            mbit = ((g < 300) && ((g % 3) != 0));
            want64 = mbit ? (GVAL_BASE + 64'(g)) : (OVAL_BASE + 64'(g));
            if (got64 !== want64) bad++;
          end
          check("targeted: LMUL2 masked indexed gather vma=0/vta=0 preserves old elements",
                bad == 0);

          // 3) LMUL4 unmasked scatter, VL=700: data group v24..v27 loaded from G_MEM,
          //    offsets group v4..v7 point into S_MEM; tail keeps its sentinel.
          vset_config(64'd1024, 8'hDA);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd24, 5'd10), 64'(G_MEM), 64'd0,
                     unused64, lok);
          vset_config(64'd700, 8'h1A);
          issue_word(enc_vscatter_e64(5'd24, 5'd4, 5'd10, 1'b1), 64'(S_MEM), 64'd0,
                     unused64, lok);
          bad = 0;
          for (g = 0; g < 1024; g++) begin
            rd64(S_MEM + 8*g, got64);
            want64 = (g < 700) ? (GVAL_BASE + 64'(g)) : SENT;
            if (got64 !== want64) bad++;
          end
          check("targeted: LMUL4 indexed scatter multi-pass covers four members and tail",
                bad == 0);

          // 4) LMUL2 masked scatter, VL=300: selected elements write SVAL, holes and tail
          //    leave S_MEM's sentinel intact.
          for (g = 0; g < 512; g++) wr64(S_MEM + 8*g, SENT);
          vset_config(64'd512, 8'hD9);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd22, 5'd10), 64'(SDATA_MEM), 64'd0,
                     unused64, lok);
          vset_config(64'd300, 8'h19); // vma/vta do not affect a scatter
          issue_word(enc_vscatter_e64(5'd22, 5'd16, 5'd10, 1'b0), 64'(S_MEM), 64'd0,
                     unused64, lok);
          bad = 0;
          for (g = 0; g < 512; g++) begin
            rd64(S_MEM + 8*g, got64);
            mbit = ((g < 300) && ((g % 3) != 0));
            want64 = mbit ? (SVAL_BASE + 64'(g)) : SENT;
            if (got64 !== want64) bad++;
          end
          check("targeted: LMUL2 masked indexed scatter writes selected elements only",
                bad == 0);
        end

        // ---- indexed gather/scatter across data/index EEW widths (SEW 8/16/32) ----
        // Covers the indexed EEW geometry in the full decode/rename/sequencer path:
        //   * matching widths 32/32, 16/16, 8/8 with VL crossing physical lanes
        //   * mismatched SEW16 data with 64-bit offsets (index EMUL=4, cross-lane reads)
        //   * masked SEW8 gather whose mask/tail spans lane 0/1 and preserves old dest
        //   * reserved index EMUL and misaligned index-group refusals (cause 2 + tval)
        begin : indexed_width_sweep_test
          localparam logic [31:0] IW_DATA = 32'h8000_0000;
          localparam logic [31:0] IW_SCAT = 32'h8000_1000;
          localparam logic [31:0] IW_IDX  = 32'h8000_2000;
          localparam logic [31:0] IW_OUT  = 32'h8000_3000;
          localparam logic [31:0] IW_OLD  = 32'h8000_5000;
          localparam logic [31:0] IW_MASK = 32'h8000_6000;
          logic [63:0] unused_iw, iwq;
          logic [7:0]  iw_exp [0:255];
          logic [31:0] off32, got32;
          logic [15:0] off16;
          logic [7:0]  off8, gotb;
          int unsigned g, b, k, ar0, aw0, bad, sel_n;
          bit lok;

          preload_hm(IW_DATA, 1024, 1'b0);
          preload_hm(IW_SCAT, 1024, 1'b1);
          preload_hm(IW_OLD, 2048, 1'b1);

          // 1) SEW32 data, 32-bit offsets, VL=150 (crosses lane0/lane1 at 128).
          for (g = 0; g < 150; g++)
            wr32(IW_IDX + 4*g, 32'(((g * 37 + 5) % 150) * 4));
          vset_config(64'd150, 8'hD0); // SEW32 LMUL1 ta/ma
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(IW_IDX), 64'd0,
                     unused_iw, lok);
          ar0 = ar_n;
          issue_word(enc_vgather_w(5'd8, 5'd4, 5'd10, sxrv_pkg::WIDTH_32, 1'b1),
                     64'(IW_DATA), 64'd0, unused_iw, lok);
          check("targeted: SEW32 gather with 32-bit offsets issues VL transactions",
                (ar_n - ar0) == 150);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(IW_OUT), 64'd0,
                     unused_iw, lok);
          bad = 0;
          for (g = 0; g < 150; g++) begin
            off32 = 32'(((g * 37 + 5) % 150) * 4);
            for (b = 0; b < 4; b++) begin
              rd8(IW_OUT + 4*g + b, gotb);
              if (gotb !== hm_src_byte(int'(off32) + int'(b))) bad++;
            end
          end
          check("targeted: SEW32 gather with 32-bit offsets reads cross-lane elements byte-exact",
                bad == 0);
          preload_hm(IW_SCAT, 1024, 1'b1);
          aw0 = aw_n;
          issue_word(enc_vscatter_w(5'd8, 5'd4, 5'd10, sxrv_pkg::WIDTH_32, 1'b1),
                     64'(IW_SCAT), 64'd0, unused_iw, lok);
          check("targeted: SEW32 scatter with 32-bit offsets issues VL writes",
                (aw_n - aw0) == 150);
          bad = 0;
          for (k = 0; k < 600; k++) begin
            rd8(IW_SCAT + k, gotb);
            if (gotb !== hm_src_byte(k)) bad++;
          end
          rd8(IW_SCAT + 600, gotb);
          if (gotb !== hm_old_byte(600)) bad++;
          check("targeted: SEW32 scatter with 32-bit offsets writes bytes exactly", bad == 0);

          // 2) SEW16 data, 16-bit offsets, VL=300 (crosses lane0/lane1 at 256).
          for (g = 0; g < 300; g++)
            wr32(IW_IDX + 2*g, {16'd0, 16'(((g * 37 + 9) % 300) * 2)});
          vset_config(64'd300, 8'hC8); // SEW16 LMUL1 ta/ma
          issue_word(enc_vldw(sxrv_pkg::WIDTH_16, 5'd4, 5'd10), 64'(IW_IDX), 64'd0,
                     unused_iw, lok);
          ar0 = ar_n;
          issue_word(enc_vgather_w(5'd8, 5'd4, 5'd10, sxrv_pkg::WIDTH_16, 1'b1),
                     64'(IW_DATA), 64'd0, unused_iw, lok);
          check("targeted: SEW16 gather with 16-bit offsets issues VL transactions",
                (ar_n - ar0) == 300);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_16, 5'd8, 5'd10), 64'(IW_OUT), 64'd0,
                     unused_iw, lok);
          bad = 0;
          for (g = 0; g < 300; g++) begin
            off16 = 16'(((g * 37 + 9) % 300) * 2);
            for (b = 0; b < 2; b++) begin
              rd8(IW_OUT + 2*g + b, gotb);
              if (gotb !== hm_src_byte(int'(off16) + int'(b))) bad++;
            end
          end
          check("targeted: SEW16 gather with 16-bit offsets reads cross-lane elements byte-exact",
                bad == 0);
          preload_hm(IW_SCAT, 1024, 1'b1);
          aw0 = aw_n;
          issue_word(enc_vscatter_w(5'd8, 5'd4, 5'd10, sxrv_pkg::WIDTH_16, 1'b1),
                     64'(IW_SCAT), 64'd0, unused_iw, lok);
          check("targeted: SEW16 scatter with 16-bit offsets issues VL writes",
                (aw_n - aw0) == 300);
          bad = 0;
          for (k = 0; k < 600; k++) begin
            rd8(IW_SCAT + k, gotb);
            if (gotb !== hm_src_byte(k)) bad++;
          end
          rd8(IW_SCAT + 600, gotb);
          if (gotb !== hm_old_byte(600)) bad++;
          check("targeted: SEW16 scatter with 16-bit offsets writes bytes exactly", bad == 0);

          // 3) SEW8 data, 8-bit offsets, VL=600 (crosses lane0/lane1 at 512).
          for (k = 0; k < 75; k++) begin
            iwq = 64'd0;
            for (b = 0; b < 8; b++)
              iwq[b*8 +: 8] = 8'((((k * 8 + b) * 37 + 7) % 600));
            wr64(IW_IDX + 8*k, iwq);
          end
          vset_config(64'd600, 8'hC0); // SEW8 LMUL1 ta/ma
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd4, 5'd10), 64'(IW_IDX), 64'd0,
                     unused_iw, lok);
          ar0 = ar_n;
          issue_word(enc_vgather_w(5'd8, 5'd4, 5'd10, sxrv_pkg::WIDTH_8, 1'b1),
                     64'(IW_DATA), 64'd0, unused_iw, lok);
          check("targeted: SEW8 gather with 8-bit offsets issues VL transactions",
                (ar_n - ar0) == 600);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_8, 5'd8, 5'd10), 64'(IW_OUT), 64'd0,
                     unused_iw, lok);
          bad = 0;
          for (g = 0; g < 600; g++) begin
            off8 = 8'(((g * 37 + 7) % 600));
            rd8(IW_OUT + g, gotb);
            if (gotb !== hm_src_byte(int'(off8))) bad++;
          end
          check("targeted: SEW8 gather with 8-bit offsets reads cross-lane elements byte-exact",
                bad == 0);
          preload_hm(IW_SCAT, 1024, 1'b1);
          aw0 = aw_n;
          issue_word(enc_vscatter_w(5'd8, 5'd4, 5'd10, sxrv_pkg::WIDTH_8, 1'b1),
                     64'(IW_SCAT), 64'd0, unused_iw, lok);
          check("targeted: SEW8 scatter with 8-bit offsets issues VL writes",
                (aw_n - aw0) == 600);
          // 8-bit offsets can only reach the low 256 bytes, so the 600 elements alias
          // there (all carrying the same gathered byte); bytes above 255 must stay old.
          bad = 0;
          for (k = 0; k < 256; k++) begin
            rd8(IW_SCAT + k, gotb);
            if (gotb !== hm_src_byte(k)) bad++;
          end
          for (k = 256; k < 600; k++) begin
            rd8(IW_SCAT + k, gotb);
            if (gotb !== hm_old_byte(k)) bad++;
          end
          check("targeted: SEW8 scatter with 8-bit offsets writes bytes exactly", bad == 0);

          // 4) Mismatched widths: SEW16 data, 64-bit offsets (index EMUL=4, group v8..v11).
          for (g = 0; g < 100; g++)
            wr64(IW_IDX + 8*g, 64'(((g * 37 + 5) % 100) * 2));
          vset_config(64'd100, 8'hDA); // SEW64 LMUL4 ta/ma for the index group
          issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd8, 5'd10), 64'(IW_IDX), 64'd0,
                     unused_iw, lok);
          vset_config(64'd100, 8'hC8); // SEW16 LMUL1 data
          ar0 = ar_n;
          issue_word(enc_vgather_w(5'd16, 5'd8, 5'd10, sxrv_pkg::WIDTH_64, 1'b1),
                     64'(IW_DATA), 64'd0, unused_iw, lok);
          check("targeted: SEW16 gather with 64-bit offsets issues VL transactions",
                (ar_n - ar0) == 100);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_16, 5'd16, 5'd10), 64'(IW_OUT), 64'd0,
                     unused_iw, lok);
          bad = 0;
          for (g = 0; g < 100; g++) begin
            off16 = 16'(((g * 37 + 5) % 100) * 2);
            for (b = 0; b < 2; b++) begin
              rd8(IW_OUT + 2*g + b, gotb);
              if (gotb !== hm_src_byte(int'(off16) + int'(b))) bad++;
            end
          end
          check("targeted: SEW16 gather reads cross-lane 64-bit offset group byte-exact",
                bad == 0);
          preload_hm(IW_SCAT, 1024, 1'b1);
          aw0 = aw_n;
          issue_word(enc_vscatter_w(5'd16, 5'd8, 5'd10, sxrv_pkg::WIDTH_64, 1'b1),
                     64'(IW_SCAT), 64'd0, unused_iw, lok);
          check("targeted: SEW16 scatter with 64-bit offsets issues VL writes",
                (aw_n - aw0) == 100);
          bad = 0;
          for (k = 0; k < 200; k++) begin
            rd8(IW_SCAT + k, gotb);
            if (gotb !== hm_src_byte(k)) begin
              bad++;
              if (bad <= 8) $display("  (mixed scatter16 k=%0d got=%02h want=%02h)",
                                     k, gotb, hm_src_byte(k));
            end
          end
          rd8(IW_SCAT + 200, gotb);
          if (gotb !== hm_old_byte(200)) bad++;
          check("targeted: SEW16 scatter reads cross-lane 64-bit offset group byte-exact",
                bad == 0);

          // 5) Masked SEW8 gather, VL=600, vma=0/vta=0: mask bit 512 is masked off in
          //    data lane 1, tail preserves the old destination, and only selected elements
          //    issue transactions.
          // Restore the SEW8 index vector (the mixed-width test above rewrote IW_IDX).
          for (k = 0; k < 75; k++) begin
            iwq = 64'd0;
            for (b = 0; b < 8; b++)
              iwq[b*8 +: 8] = 8'((((k * 8 + b) * 37 + 7) % 600));
            wr64(IW_IDX + 8*k, iwq);
          end
          for (k = 0; k < 75; k++) begin
            automatic logic [7:0] mb = 8'd0;
            for (b = 0; b < 8; b++) begin
              automatic int unsigned gg = k * 8 + b;
              if ((gg < 600) && ((gg % 5) != 2)) mb[b] = 1'b1;
            end
            wr8(IW_MASK + k, mb);
          end
          vset_config(64'd2048, 8'hC0);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd8, 5'd10), 64'(IW_OLD), 64'd0,
                     unused_iw, lok);
          vset_config(64'd600, 8'hC0);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd4, 5'd10), 64'(IW_IDX), 64'd0,
                     unused_iw, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(IW_MASK), 64'd0,
                     unused_iw, lok);
          vset_config(64'd600, 8'h00); // SEW8 LMUL1 vta=0 vma=0
          ar0 = ar_n;
          issue_word(enc_vgather_w(5'd8, 5'd4, 5'd10, sxrv_pkg::WIDTH_8, 1'b0),
                     64'(IW_DATA), 64'd0, unused_iw, lok);
          sel_n = 600 - 120;
          if ((ar_n - ar0) != sel_n)
            $display("  (masked SEW8 ar delta=%0d want=%0d)", ar_n - ar0, sel_n);
          check("targeted: masked SEW8 gather issues only mask-selected transactions",
                (ar_n - ar0) == sel_n);
          vset_config(64'd2048, 8'hC0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_8, 5'd8, 5'd10), 64'(IW_OUT), 64'd0,
                     unused_iw, lok);
          bad = 0;
          for (g = 0; g < 2048; g++) begin
            automatic logic sel = (g < 600) && ((g % 5) != 2);
            automatic logic [7:0] want = sel ? hm_src_byte(int'((g * 37 + 7) % 600))
                                             : hm_old_byte(g);
            rd8(IW_OUT + g, gotb);
            if (gotb !== want) begin
              bad++;
              if (bad <= 12) $display("  (masked SEW8 g=%0d sel=%0d got=%02h want=%02h)",
                                      g, sel, gotb, want);
            end
          end
          check("targeted: masked SEW8 gather spans lanes and preserves masked/tail bytes",
                bad == 0);

          // 5b) Masked SEW8 scatter with selected elements in both lanes and disjoint
          //     offsets (lane0 covers g 0..127, lane1 covers g 640..767), so lane1's
          //     data and index reads are individually observable in the 256-byte target.
          for (k = 0; k < 96; k++) begin
            iwq = 64'd0;
            for (b = 0; b < 8; b++) begin
              automatic int unsigned gg = k * 8 + b;
              iwq[b*8 +: 8] = 8'((gg * 37 + 7) & 255);
            end
            wr64(IW_IDX + 8*k, iwq);
          end
          for (k = 0; k < 96; k++) begin
            automatic logic [7:0] mb = 8'd0;
            for (b = 0; b < 8; b++) begin
              automatic int unsigned gg = k * 8 + b;
              if ((gg < 128) || ((gg >= 640) && (gg < 768))) mb[b] = 1'b1;
            end
            wr8(IW_MASK + k, mb);
          end
          for (k = 0; k < 256; k++) iw_exp[k] = 8'd0;
          for (g = 0; g < 768; g++) begin
            if ((g < 128) || ((g >= 640) && (g < 768))) begin
              off8 = 8'((g * 37 + 7) & 255);
              iw_exp[int'(off8)] = hm_src_byte(g);
            end
          end
          preload_hm(IW_SCAT, 1024, 1'b1);
          vset_config(64'd768, 8'hC0);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd16, 5'd10), 64'(IW_DATA), 64'd0,
                     unused_iw, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd4, 5'd10), 64'(IW_IDX), 64'd0,
                     unused_iw, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(IW_MASK), 64'd0,
                     unused_iw, lok);
          aw0 = aw_n;
          issue_word(enc_vscatter_w(5'd16, 5'd4, 5'd10, sxrv_pkg::WIDTH_8, 1'b0),
                     64'(IW_SCAT), 64'd0, unused_iw, lok);
          check("targeted: masked SEW8 scatter spans lanes and writes only selected bytes",
                (aw_n - aw0) == 256);
          bad = 0;
          for (k = 0; k < 256; k++) begin
            rd8(IW_SCAT + k, gotb);
            if (gotb !== iw_exp[k]) bad++;
          end
          rd8(IW_SCAT + 256, gotb);
          if (gotb !== hm_old_byte(256)) bad++;
          check("targeted: masked SEW8 lane1 scatter data reaches disjoint target bytes",
                bad == 0);

          // 6) Reserved index EMUL and misaligned index group encodings fault precisely.
          vset_config(64'd64, 8'hC3); // SEW8 LMUL8: 64-bit index gives EMUL=64 > 8
          issue_expect_fault(enc_vgather_w(5'd8, 5'd4, 5'd10, sxrv_pkg::WIDTH_64, 1'b1),
                             "indexed gather SEW8 LMUL8 with 64-bit index EMUL>8");
          vset_config(64'd64, 8'h15); // SEW32 LMUL1/8: 8-bit index gives EMUL=1/32 < 1/8
          issue_expect_fault(enc_vgather_w(5'd8, 5'd4, 5'd10, sxrv_pkg::WIDTH_8, 1'b1),
                             "indexed gather SEW32 LMUL1/8 with 8-bit index EMUL<1/8");
          vset_config(64'd64, 8'hD0); // SEW32 LMUL1: 64-bit index gives EMUL=2 (requires even vs2)
          issue_expect_fault(enc_vgather_w(5'd8, 5'd5, 5'd10, sxrv_pkg::WIDTH_64, 1'b1),
                             "indexed gather EMUL2 misaligned index group v5");
          vset_config(64'd64, 8'hD0);
        end

        // ---- masked LMUL>1 cross-lane permutations and reductions ----
        begin : masked_perm_red_test
          localparam logic [31:0] P_DATA = 32'h8000_0000; // 1024 x 32-bit data
          localparam logic [31:0] P_IDX  = 32'h8000_2000; // 1024 x 32-bit gather indices
          localparam logic [31:0] P_OLD  = 32'h8000_4000; // 1024 x 32-bit old dest
          localparam logic [31:0] P_OUT  = 32'h8000_6000; // 1024 x 32-bit gather result
          localparam logic [31:0] P_MASK = 32'h8000_8000; // 128 bytes = 1024 mask bits
          localparam logic [31:0] P_SEED = 32'h8000_8400; // 32-bit reduction seed
          localparam logic [31:0] P_RED  = 32'h8000_8500; // 32-bit reduction result
          int unsigned g, k;
          logic [31:0] mword, got32;
          logic [63:0] exp64;
          bit mbit;
          bit [31:0] expected;

          for (g = 0; g < 1024; g++) begin
            wr32(P_DATA + 4*g, 32'h0000_1000 + 32'(g));
            wr32(P_IDX  + 4*g, 32'((g * 7 + 5) % 1024));
            wr32(P_OLD  + 4*g, 32'h0000_2000 + 32'(g));
          end
          for (k = 0; k < 32; k++) begin
            mword = 32'd0;
            for (int unsigned b = 0; b < 32; b++) begin
              automatic int unsigned gg = k * 32 + b;
              if ((gg < 600) && ((gg % 3) != 0)) mword[b] = 1'b1;
            end
            wr32(P_MASK + 4*k, mword);
          end
          wr32(P_SEED, 32'd7);

          // Source data group v4..v5, index group v6..v7, old destination v8..v9.
          vset_config(64'd1024, 8'hD1); // SEW32 LMUL2 ta/ma
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(P_DATA), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 6'd6, 5'd10), 64'(P_IDX), 64'd0,
                     unused64, lok);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(P_OLD), 64'd0,
                     unused64, lok);
          // Pack 1024 mask bits into v0 with a LMUL1 SEW8 load (128 bytes, lane0).
          vset_config(64'd128, 8'hC0);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(P_MASK), 64'd0,
                     unused64, lok);

          // Masked LMUL2 vrgather.vv v8, v4, v6 under v0.t, VL=600, vta=0/vma=0.
          // Pass 0 covers elements 0..511; pass 1 covers 512..599 with mask bits in
          // the second half of the mask register.
          vset_config(64'd600, 8'h11);
          issue_word({6'h0c, 1'b0, 5'd4, 5'd6, sxrv_pkg::F3_OPIVV, 5'd8,
                      sxrv_pkg::OPC_OP_V}, 64'd0, 64'd0, unused64, lok);
          vset_config(64'd1024, 8'hD1);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd8, 5'd10), 64'(P_OUT), 64'd0,
                     unused64, lok);
          bad = 0;
          for (g = 0; g < 1024; g++) begin
            rd32(P_OUT + 4*g, got32);
            mbit = ((g < 600) && ((g % 3) != 0));
            exp64 = mbit ? (64'h1000 + ((g * 7 + 5) % 1024)) : (64'h2000 + g);
            if (32'(got32) !== 32'(exp64)) bad++;
          end
          check("targeted: masked LMUL2 vrgather uses full v0 mask and preserves tail",
                bad == 0);

          // Masked LMUL2 vredsum.vs v2, v4, v3 over all 600 masked elements.
          vset_config(64'd1, 8'hD0); // SEW32 LMUL1 ta/ma
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(P_SEED), 64'd0,
                     unused64, lok);
          vset_config(64'd600, 8'hD1); // SEW32 LMUL2 ta/ma
          issue_word({6'h00, 1'b0, 5'd4, 5'd3, sxrv_pkg::F3_OPMVV, 5'd2,
                      sxrv_pkg::OPC_OP_V}, 64'd0, 64'd0, unused64, lok);
          vset_config(64'd1, 8'hD0);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(P_RED), 64'd0,
                     unused64, lok);
          expected = 32'd7;
          for (g = 0; g < 600; g++)
            if ((g % 3) != 0) expected = expected + 32'h1000 + 32'(g);
          rd32(P_RED, got32);
          check("targeted: masked LMUL2 vredsum spans both source group members",
                got32 == expected);
        end

        // Reserved group alignment at LMUL=2 must fault precisely before touching the
        // destination mapping, and the free list must be unchanged afterwards.
        vset_config(64'd64, 8'hD9);
        csr_read(sxrv_pkg::CSR_VTYPE, csr_val);
        check("targeted: LMUL2 configuration reaches the architectural vtype",
              csr_val == 64'hD9);
        issue_expect_fault(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, 5'd5, 5'd2, 5'd4),
                           "LMUL2 misaligned destination v5");
        vset_config(64'd64, 8'hD8);
        check("targeted: general/fractional LMUL leaves the free list balanced",
              free_pr == free_before);
      end


      // ---- vector reductions and permutations (I5c) ----
      begin : red_perm_tests
        localparam logic [31:0] RA   = 32'h8003_9000;
        localparam logic [31:0] RB   = 32'h8003_9400;
        localparam logic [31:0] ROLD = 32'h8003_9800;
        localparam logic [31:0] RO   = 32'h8003_9C00;
        localparam logic [31:0] RA2  = 32'h8003_B000;
        localparam logic [31:0] RB2  = 32'h8003_C000;
        localparam logic [31:0] RO2  = 32'h8003_D000;
        logic [31:0] rv [0:31];
        logic [63:0] rdv [0:511];
        logic [63:0] rid [0:511];
        logic [31:0] gotv, ref32, seedv;
        logic [63:0] got64, unused2, csr_val2;
        logic [63:0] g64, w64, ref64;
        int unsigned j, k, bad2, fc2;
        bit lok2;

        fc2 = fault_count;
        vset_config(64'd32, 8'hD0); // e32, m1, ta, ma
        seedv = 32'h8000_0000;
        for (i = 0; i < 32; i++) begin
          rv[i] = 32'(i + 1);
          wr32(RA + 4*i, rv[i]);
          wr32(RB + 4*i, (i == 0) ? seedv : 32'd0);
          wr32(ROLD + 4*i, 32'h7000_0000 + 32'(i));
        end
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd1, 5'd10), 64'(RA), 64'd0, unused2, lok2);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(RB), 64'd0, unused2, lok2);

        // All eight integer single-width reductions over 32 elements, with a seed
        // that distinguishes signed from unsigned min/max.  Destination tail is
        // tail-agnostic (all ones) under ta/ma.
        for (int unsigned opi = 0; opi < 8; opi++) begin
          ref32 = seedv;
          for (j = 0; j < 32; j++) begin
            case (opi)
              0: ref32 = ref32 + rv[j];
              1: ref32 = ref32 & rv[j];
              2: ref32 = ref32 | rv[j];
              3: ref32 = ref32 ^ rv[j];
              4: if (rv[j] < ref32) ref32 = rv[j];
              5: if ($signed(rv[j]) < $signed(ref32)) ref32 = rv[j];
              6: if (rv[j] > ref32) ref32 = rv[j];
              default: if ($signed(rv[j]) > $signed(ref32)) ref32 = rv[j];
            endcase
          end
          issue_word(enc_vop(6'(opi), sxrv_pkg::F3_OPMVV, 5'd2, 5'd1, 5'd4),
                     64'd0, 64'd0, unused2, lok2);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(RO), 64'd0, unused2, lok2);
          bad2 = 0;
          rd32(RO, gotv);
          if (gotv !== ref32) bad2++;
          for (i = 1; i < 32; i++) begin
            rd32(RO + 4*i, gotv);
            if (gotv !== 32'hFFFF_FFFF) bad2++;
          end
          check($sformatf("targeted: integer reduction op %0d result and ta tail", opi), bad2 == 0);
        end

        // Masked reduction: v0 = (v1 != 0), source has nonzero only at odd indices.
        for (i = 0; i < 32; i++) begin
          rv[i] = i[0] ? 32'(i + 1) : 32'd0;
          wr32(RA + 4*i, rv[i]);
        end
        for (i = 0; i < 32; i++) wr32(RB + 4*i, (i == 0) ? 32'd100 : 32'd0);
        vset_config(64'd32, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd1, 5'd10), 64'(RA), 64'd0, unused2, lok2);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(RB), 64'd0, unused2, lok2);
        issue_word(enc_vop(6'h19, sxrv_pkg::F3_OPIVI, 5'd0, 5'd1, 5'd0),
                   64'd0, 64'd0, unused2, lok2); // vmsne.vi v0,v1,0
        issue_word({6'h00, 1'b0, 5'd1, 5'd4, 3'b010, 5'd2, OPC_OP_V},
                   64'd0, 64'd0, unused2, lok2); // masked vredsum
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(RO), 64'd0, unused2, lok2);
        rd32(RO, gotv);
        // 100 + (2+4+...+32) = 100 + 272 = 372
        check("targeted: masked vredsum.vs uses produced v0 mask", gotv == 32'd372);

        // FP32 reductions: ordered/unordered sum, max, min (all exactly representable).
        for (i = 0; i < 32; i++)
          wr32(RA + 4*i, sxrv_pkg::sxrv_real_to_f32(real'(i + 1)));
        wr32(RB, sxrv_pkg::sxrv_real_to_f32(0.5));
        for (i = 1; i < 32; i++) wr32(RB + 4*i, 32'd0);
        vset_config(64'd32, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd1, 5'd10), 64'(RA), 64'd0, unused2, lok2);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(RB), 64'd0, unused2, lok2);
        for (int unsigned fpi = 0; fpi < 4; fpi++) begin
          logic [5:0] f6v;
          logic [31:0] expf;
          f6v = (fpi == 0) ? 6'h01 : (fpi == 1) ? 6'h03 : (fpi == 2) ? 6'h07 : 6'h05;
          expf = (fpi == 0 || fpi == 1) ? sxrv_pkg::sxrv_real_to_f32(528.5)
               : (fpi == 2) ? sxrv_pkg::sxrv_real_to_f32(32.0)
               : sxrv_pkg::sxrv_real_to_f32(0.5);
          issue_word(enc_vop(f6v, sxrv_pkg::F3_OPFVV, 5'd2, 5'd1, 5'd4),
                     64'd0, 64'd0, unused2, lok2);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(RO), 64'd0, unused2, lok2);
          rd32(RO, gotv);
          check($sformatf("targeted: FP32 reduction f6=%0h result", f6v), gotv == expf);
        end

        // FP64 reduction: 0.5 + 1.0 + 2.0 + 3.0 + 4.0 = 10.5.
        begin
          logic [63:0] fvals [0:4];
          fvals[0] = 64'h3FE0_0000_0000_0000; // 0.5 seed
          fvals[1] = 64'h3FF0_0000_0000_0000; // 1.0
          fvals[2] = 64'h4000_0000_0000_0000; // 2.0
          fvals[3] = 64'h4008_0000_0000_0000; // 3.0
          fvals[4] = 64'h4010_0000_0000_0000; // 4.0
          for (i = 0; i < 4; i++) wr64(RA + 8*i, fvals[i + 1]);
          wr64(RB, fvals[0]);
          wr64(RO, 64'd0);
          vset_config(64'd4, 8'hD8); // e64 m1 ta,ma
          issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd1, 5'd10), 64'(RA), 64'd0, unused2, lok2);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(RB), 64'd0, unused2, lok2);
          issue_word(enc_vop(6'h03, sxrv_pkg::F3_OPFVV, 5'd2, 5'd1, 5'd4),
                     64'd0, 64'd0, unused2, lok2);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(RO), 64'd0, unused2, lok2);
          rd64(RO, got64);
          check("targeted: FP64 vfredosum.vs matches binary64 reference",
                got64 == 64'h4025_0000_0000_0000);
        end

        // Permutations at SEW32 LMUL1.
        for (i = 0; i < 32; i++) begin
          rv[i] = 32'h1000_0000 + 32'(i);
          wr32(RA + 4*i, rv[i]);
          wr32(ROLD + 4*i, 32'h2000_0000 + 32'(i));
        end
        begin
          int unsigned idxs [0:31];
          for (i = 0; i < 32; i++) begin
            idxs[i] = (i * 7 + 3) % 32;
            if (i == 31) idxs[i] = 512; // out of architectural range
            wr32(RB + 4*i, 32'(idxs[i]));
          end
          vset_config(64'd32, 8'hD0);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd1, 5'd10), 64'(RA), 64'd0, unused2, lok2);
          issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(RB), 64'd0, unused2, lok2);
          issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVV, 5'd2, 5'd1, 5'd3),
                     64'd0, 64'd0, unused2, lok2);
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(RO), 64'd0, unused2, lok2);
          bad2 = 0;
          for (i = 0; i < 32; i++) begin
            rd32(RO + 4*i, gotv);
            ref32 = (idxs[i] < 32) ? (32'h1000_0000 + idxs[i]) : 32'd0;
            if (gotv !== ref32) bad2++;
          end
          check("targeted: vrgather.vv matches index reference (out-of-range zero)", bad2 == 0);
        end

        issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVX, 5'd2, 5'd1, 5'd10),
                   64'd7, 64'd0, unused2, lok2);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd5), 64'(RO), 64'd0, unused2, lok2);
        bad2 = 0;
        for (i = 0; i < 32; i++) begin
          rd32(RO + 4*i, gotv);
          if (gotv !== (32'h1000_0000 + 7)) bad2++;
        end
        check("targeted: vrgather.vx broadcasts scalar index", bad2 == 0);

        issue_word({6'h0c, 1'b1, 5'd1, 5'd5, 3'b011, 5'd2, OPC_OP_V},
                   64'd0, 64'd0, unused2, lok2);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd5), 64'(RO), 64'd0, unused2, lok2);
        bad2 = 0;
        for (i = 0; i < 32; i++) begin
          rd32(RO + 4*i, gotv);
          if (gotv !== (32'h1000_0000 + 5)) bad2++;
        end
        check("targeted: vrgather.vi broadcasts immediate index", bad2 == 0);

        // Slides with nonzero vstart/tail/mask paths.
        vset_config(64'd32, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(ROLD), 64'd0, unused2, lok2);
        vset_config(64'd24, 8'h10); // e32, m1, tu, mu
        issue_word(enc_vop(6'h0e, sxrv_pkg::F3_OPIVX, 5'd2, 5'd1, 5'd10),
                   64'd5, 64'd0, unused2, lok2); // vslideup.vx offset 5
        vset_config(64'd32, 8'hD0);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd5), 64'(RO), 64'd0, unused2, lok2);
        bad2 = 0;
        for (i = 0; i < 32; i++) begin
          rd32(RO + 4*i, gotv);
          ref32 = (i < 5) ? (32'h2000_0000 + i) :
                  (i < 24) ? (32'h1000_0000 + (i - 5)) : (32'h2000_0000 + i);
          if (gotv !== ref32) bad2++;
        end
        check("targeted: vslideup.vx unchanged below offset, computes body, preserves tail", bad2 == 0);

        vset_config(64'd32, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(ROLD), 64'd0, unused2, lok2);
        vset_config(64'd24, 8'h10);
        issue_word(enc_vop(6'h0f, sxrv_pkg::F3_OPIVI, 5'd2, 5'd1, 5'd7),
                   64'd0, 64'd0, unused2, lok2); // vslidedown.vi 7
        vset_config(64'd32, 8'hD0);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd5), 64'(RO), 64'd0, unused2, lok2);
        bad2 = 0;
        for (i = 0; i < 32; i++) begin
          rd32(RO + 4*i, gotv);
          ref32 = (i < 24) ? (32'h1000_0000 + (i + 7)) : (32'h2000_0000 + i);
          if (gotv !== ref32) bad2++;
        end
        check("targeted: vslidedown.vi shifts body and preserves tail", bad2 == 0);

        vset_config(64'd32, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(ROLD), 64'd0, unused2, lok2);
        vset_config(64'd24, 8'h10);
        issue_word(enc_vop(6'h0e, sxrv_pkg::F3_OPMVX, 5'd2, 5'd1, 5'd10),
                   64'hDEAD_BEEF, 64'd0, unused2, lok2); // vslide1up.vx
        vset_config(64'd32, 8'hD0);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd5), 64'(RO), 64'd0, unused2, lok2);
        bad2 = 0;
        for (i = 0; i < 32; i++) begin
          rd32(RO + 4*i, gotv);
          ref32 = (i == 0) ? 32'hDEAD_BEEF :
                  (i < 24) ? (32'h1000_0000 + (i - 1)) : (32'h2000_0000 + i);
          if (gotv !== ref32) bad2++;
        end
        check("targeted: vslide1up.vx inserts scalar and preserves tail", bad2 == 0);

        vset_config(64'd32, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(ROLD), 64'd0, unused2, lok2);
        vset_config(64'd24, 8'h10);
        issue_word(enc_vop(6'h0f, sxrv_pkg::F3_OPMVX, 5'd2, 5'd1, 5'd10),
                   64'hCAFE_BABE, 64'd0, unused2, lok2); // vslide1down.vx
        vset_config(64'd32, 8'hD0);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd5), 64'(RO), 64'd0, unused2, lok2);
        bad2 = 0;
        for (i = 0; i < 32; i++) begin
          rd32(RO + 4*i, gotv);
          ref32 = (i < 23) ? (32'h1000_0000 + (i + 1)) :
                  (i == 23) ? 32'hCAFE_BABE : (32'h2000_0000 + i);
          if (gotv !== ref32) bad2++;
        end
        check("targeted: vslide1down.vx inserts scalar at vl-1 and preserves tail", bad2 == 0);

        // viota.m from a produced mask.
        for (i = 0; i < 32; i++) wr32(RB + 4*i, (i[0] == 1'b0) ? 32'd5 : 32'd0);
        vset_config(64'd24, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(RB), 64'd0, unused2, lok2);
        issue_word(enc_vop(6'h19, sxrv_pkg::F3_OPIVI, 5'd0, 5'd4, 5'd0),
                   64'd0, 64'd0, unused2, lok2);
        issue_word(enc_vop(6'h14, sxrv_pkg::F3_OPMVV, 5'd2, 5'd0, 5'd16),
                   64'd0, 64'd0, unused2, lok2);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd5), 64'(RO), 64'd0, unused2, lok2);
        bad2 = 0;
        for (i = 0; i < 24; i++) begin
          rd32(RO + 4*i, gotv);
          if (gotv !== 32'((i + 1) / 2)) bad2++;
        end
        check("targeted: viota.m prefix sum from compare mask", bad2 == 0);

        // vid.v
        vset_config(64'd24, 8'hD0);
        issue_word(enc_vop(6'h14, sxrv_pkg::F3_OPMVV, 5'd2, 5'd0, 5'd17),
                   64'd0, 64'd0, unused2, lok2);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd5), 64'(RO), 64'd0, unused2, lok2);
        bad2 = 0;
        for (i = 0; i < 24; i++) begin
          rd32(RO + 4*i, gotv);
          if (gotv !== 32'(i)) bad2++;
        end
        check("targeted: vid.v writes element indices", bad2 == 0);

        // vcompress.vm from the compare mask (even indices active), tail preserved.
        vset_config(64'd32, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(ROLD), 64'd0, unused2, lok2);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(RB), 64'd0, unused2, lok2);
        issue_word(enc_vop(6'h19, sxrv_pkg::F3_OPIVI, 5'd0, 5'd4, 5'd0),
                   64'd0, 64'd0, unused2, lok2);
        vset_config(64'd24, 8'h10); // tu, mu for tail preserve
        issue_word(enc_vop(6'h17, sxrv_pkg::F3_OPMVV, 5'd2, 5'd1, 5'd0),
                   64'd0, 64'd0, unused2, lok2);
        vset_config(64'd24, 8'hD0);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd5), 64'(RO), 64'd0, unused2, lok2);
        bad2 = 0;
        for (i = 0; i < 24; i++) begin
          rd32(RO + 4*i, gotv);
          if (i < 12) ref32 = 32'h1000_0000 + 32'(2*i);
          else        ref32 = 32'h2000_0000 + 32'(i);
          if (gotv !== ref32) bad2++;
        end
        check("targeted: vcompress.vm packs selected elements and preserves tail", bad2 == 0);

        // Masked vrgather integration path (v0 prefetch + vma=0 preserve).
        vset_config(64'd32, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(RB), 64'd0, unused2, lok2);
        issue_word(enc_vop(6'h19, sxrv_pkg::F3_OPIVI, 5'd0, 5'd4, 5'd0),
                   64'd0, 64'd0, unused2, lok2); // v0 = even
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(ROLD), 64'd0, unused2, lok2);
        vset_config(64'd16, 8'h10); // within the first 16 elements, masked gather preserve
        issue_word({6'h0c, 1'b0, 5'd1, 5'd3, 3'b000, 5'd2, OPC_OP_V},
                   64'd0, 64'd0, unused2, lok2);
        vset_config(64'd32, 8'hD0);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd5), 64'(RO), 64'd0, unused2, lok2);
        bad2 = 0;
        for (i = 0; i < 32; i++) begin
          rd32(RO + 4*i, gotv);
          if (i < 16) begin
            if (i[0] == 1'b0) ref32 = 32'h1000_0000 + ((i * 7 + 3) % 32);
            else              ref32 = 32'h2000_0000 + 32'(i);
          end else ref32 = 32'h2000_0000 + 32'(i);
          if (gotv !== ref32) bad2++;
        end
        check("targeted: masked vrgather.vv honors mask and preserves inactive/tail", bad2 == 0);

        // LMUL2 SEW64 vrgather across 300 elements: exercises RAT group
        // descriptors, the two destination-member engine passes, and two-register
        // source/index groups.
        for (i = 0; i < 512; i++) begin
          rdv[i] = 64'h1111_0000_0000_0000 + 64'(i);
          rid[i] = (((i < 300) ? i : 0) * 11 + 5) % 300;
        end
        for (i = 0; i < 300; i++) begin
          wr64(RA2 + 8*i, rdv[i]);
          wr64(RB2 + 8*i, rid[i]);
        end
        vset_config(64'd256, 8'hD8); // SEW64 LM1 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(RA2), 64'd0, unused2, lok2);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(RB2), 64'd0, unused2, lok2);
        vset_config(64'd44, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd3, 5'd10), 64'(RA2 + 2048), 64'd0, unused2, lok2);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd5, 5'd10), 64'(RB2 + 2048), 64'd0, unused2, lok2);
        vset_config(64'd300, 8'hD9); // SEW64 LM2 ta,ma
        issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVV, 5'd6, 5'd2, 5'd4),
                   64'd0, 64'd0, unused2, lok2);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd6, 5'd10), 64'(RO2), 64'd0, unused2, lok2);
        vset_config(64'd44, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd7, 5'd10), 64'(RO2 + 2048), 64'd0, unused2, lok2);
        bad2 = 0;
        for (i = 0; i < 300; i++) begin
          rd64(RO2 + 8*i, got64);
          ref64 = rdv[rid[i]];
          if (got64 !== ref64) bad2++;
        end
        check("targeted: LMUL2 SEW64 vrgather group multi-pass matches reference", bad2 == 0);

        // LMUL2 SEW64 reduction over a two-register source group.
        for (i = 0; i < 300; i++) wr64(RA2 + 8*i, 64'h0000_0000_0000_0000 + 64'(i + 1));
        wr64(RB2, 64'd7);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(RA2), 64'd0, unused2, lok2);
        vset_config(64'd44, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd3, 5'd10), 64'(RA2 + 2048), 64'd0, unused2, lok2);
        vset_config(64'd1, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(RB2), 64'd0, unused2, lok2);
        vset_config(64'd300, 8'hD9);
        // vredsum.vs v5, v2, v4 (vs2 group v2/v3, scalar seed v4)
        issue_word(enc_vop(6'h00, sxrv_pkg::F3_OPMVV, 5'd5, 5'd2, 5'd4),
                   64'd0, 64'd0, unused2, lok2);
        vset_config(64'd1, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd5, 5'd10), 64'(RO2), 64'd0, unused2, lok2);
        rd64(RO2, got64);
        // 7 + sum(1..300) = 7 + 45150 = 45157
        check("targeted: LMUL2 SEW64 vredsum reads full source group", got64 == 64'd45157);

        // Precise illegal encodings / legality boundaries.
        vset_config(64'd32, 8'hD0);
        issue_expect_fault(enc_vop(6'h0c, sxrv_pkg::F3_OPIVV, 5'd1, 5'd1, 5'd3),
                           "vrgather dest overlaps data source");
        issue_expect_fault(enc_vop(6'h0e, sxrv_pkg::F3_OPIVX, 5'd1, 5'd1, 5'd10),
                           "vslideup dest overlaps source");
        issue_expect_fault({6'h14, 1'b1, 5'd1, 5'd17, 3'b010, 5'd2, OPC_OP_V},
                           "vid.v with nonzero vs2 field");
        vset_config(64'd64, 8'hD9);
        issue_expect_fault(enc_vop(6'h0c, sxrv_pkg::F3_OPIVV, 5'd5, 5'd4, 5'd6),
                           "LMUL2 vrgather misaligned destination");
        // vred with nonzero vstart is architecturally illegal.
        vset_config(64'd32, 8'hD0);
        csr_write(sxrv_pkg::CSR_VSTART, 64'd1);
        issue_expect_fault(enc_vop(6'h00, sxrv_pkg::F3_OPMVV, 5'd2, 5'd1, 5'd4),
                           "vredsum with nonzero vstart");
        csr_write(sxrv_pkg::CSR_VSTART, 64'd0);
        vset_config(64'd32, 8'hD0);
        csr_write(sxrv_pkg::CSR_VSTART, 64'd1);
        issue_expect_fault(enc_vop(6'h17, sxrv_pkg::F3_OPMVV, 5'd2, 5'd1, 5'd0),
                           "vcompress with nonzero vstart");
        csr_write(sxrv_pkg::CSR_VSTART, 64'd0);
        vset_config(64'd32, 8'hD0);
        check("targeted: reduction/permutation free list balanced",
              (free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS)));
      end

      // ---- masked multi-pass widening/narrowing and fractional LMUL ----
      begin : cross_group_masked_fractional
        localparam logic [31:0] WK_SRC64 = 32'h8002_4000;
        localparam logic [31:0] WK_OLD64 = 32'h8002_6000;
        localparam logic [31:0] WK_OUT64 = 32'h8002_8000;
        localparam logic [31:0] WK_A32   = 32'h8002_A000;
        localparam logic [31:0] WK_B32   = 32'h8002_B000;
        localparam logic [31:0] WK_OLD32 = 32'h8002_C000;
        localparam logic [31:0] WK_OUT32 = 32'h8002_D000;
        localparam logic [31:0] WK_MASK  = 32'h8002_E000;
        logic [31:0] mv, gotm;
        logic [63:0] unused_k;
        bit lok_k;
        logic [63:0] mv64, gotm64;
        bit mbit;
        int unsigned k;
        logic [15:0] a0, a1, b0, b1;
        logic [31:0] ow, gotw;
        logic [15:0] e0, e1;

        // (A) Masked LMUL2 narrowing at SEW32: EMUL=4 source group -> LMUL2 dest
        // group, VL=700 crossing both destination passes; vma=0/vta=0.
        for (k = 0; k < 1024; k++)
          wr64(WK_SRC64 + 8*k, 64'h0000_0001_0000_0000 + 64'(k * 3));
        for (k = 0; k < 1024; k++)
          wr32(WK_OLD32 + 4*k, 32'hA000_0000 + 32'(k));
        for (k = 0; k < 32; k++) begin
          mv = 32'd0;
          for (int unsigned b = 0; b < 32; b++) begin
            automatic int unsigned gg = k * 32 + b;
            if ((gg < 700) && ((gg % 4) != 0)) mv[b] = 1'b1;
          end
          wr32(WK_MASK + 4*k, mv);
        end
        vset_config(64'd1024, 8'hDA); // SEW64 LMUL4 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(WK_SRC64), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd1024, 8'hD1); // SEW32 LMUL2 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(WK_OLD32), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd128, 8'hC0); // SEW8 LMUL1 ta,ma, 128 bytes = 1024 bits
        issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(WK_MASK), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd700, 8'h11); // SEW32 LMUL2, vta=0 vma=0
        issue_word(enc_vop_vm(sxrv_pkg::F6_VNSRL, 1'b0, sxrv_pkg::F3_OPIVI,
                              5'd2, 5'd4, 5'd1),
                   64'd0, 64'd0, unused_k, lok_k);
        vset_config(64'd512, 8'hD0);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(WK_OUT32), 64'd0,
                   unused_k, lok_k);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(WK_OUT32 + 2048), 64'd0,
                   unused_k, lok_k);
        bad = 0;
        for (k = 0; k < 1024; k++) begin
          rd32(WK_OUT32 + 4*k, gotm);
          mbit = (k < 700) && ((k % 4) != 0);
          if (mbit) mv = 32'((64'h0000_0001_0000_0000 + 64'(k * 3)) >> 1);
          else      mv = 32'hA000_0000 + 32'(k);
          if (gotm !== mv) bad++;
        end
        check("targeted: masked LMUL2 vnsrl uses per-pass v0 mask and preserves holes",
              bad == 0);

        // (B) Masked LMUL2 widening at SEW32: LMUL2 sources -> EMUL=4 dest
        // group, VL=700 across both passes; vma=0/vta=0 old-group preservation.
        for (k = 0; k < 1024; k++) begin
          wr32(WK_A32 + 4*k, 32'hF000_0000 + 32'(k * 13));
          wr32(WK_B32 + 4*k, 32'h2000_0000 + 32'(k * 17));
          wr64(WK_OLD64 + 8*k, 64'hC000_0000_0000_0000 + 64'(k));
        end
        for (k = 0; k < 32; k++) begin
          mv = 32'd0;
          for (int unsigned b = 0; b < 32; b++) begin
            automatic int unsigned gg = k * 32 + b;
            if ((gg < 700) && ((gg % 5) != 0)) mv[b] = 1'b1;
          end
          wr32(WK_MASK + 4*k, mv);
        end
        vset_config(64'd1024, 8'hD1);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd12, 5'd10), 64'(WK_A32), 64'd0,
                   unused_k, lok_k);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd14, 5'd10), 64'(WK_B32), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd1024, 8'hDA);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd8, 5'd10), 64'(WK_OLD64), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd128, 8'hC0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(WK_MASK), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd700, 8'h11);
        issue_word(enc_vop_vm(sxrv_pkg::F6_VWADDU, 1'b0, sxrv_pkg::F3_OPMVV,
                              5'd8, 5'd12, 5'd14),
                   64'd0, 64'd0, unused_k, lok_k);
        vset_config(64'd256, 8'hD8);
        for (int unsigned r = 0; r < 4; r++)
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'(8 + r), 5'd10),
                     64'(WK_OUT64 + 2048*r), 64'd0, unused_k, lok_k);
        bad = 0;
        for (k = 0; k < 1024; k++) begin
          rd64(WK_OUT64 + 8*k, gotm64);
          mbit = (k < 700) && ((k % 5) != 0);
          if (mbit)
            mv64 = 64'(32'hF000_0000 + 32'(k * 13)) +
                   64'(32'h2000_0000 + 32'(k * 17));
          else
            mv64 = 64'hC000_0000_0000_0000 + 64'(k);
          if (gotm64 !== mv64) bad++;
        end
        check("targeted: masked LMUL2 vwaddu uses per-pass v0 mask and preserves old dest",
              bad == 0);

        // (C) Fractional LMUL=1/2 masked narrowing at SEW32, VL=200 (VLMAX=256).
        // One source register holds all 256 source elements; the single destination
        // register has 512-element physical capacity and vta=0 preserves the tail.
        for (k = 0; k < 256; k++)
          wr64(WK_SRC64 + 8*k, 64'h0000_0001_0000_0000 + 64'(k * 3));
        for (k = 0; k < 512; k++)
          wr32(WK_OLD32 + 4*k, 32'hA000_0000 + 32'(k));
        for (k = 0; k < 16; k++) begin
          mv = 32'd0;
          for (int unsigned b = 0; b < 32; b++) begin
            automatic int unsigned gg = k * 32 + b;
            if ((gg < 200) && ((gg % 3) != 0)) mv[b] = 1'b1;
          end
          wr32(WK_MASK + 4*k, mv);
        end
        vset_config(64'd256, 8'hD8); // SEW64 LMUL1 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(WK_SRC64), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd512, 8'hD0); // SEW32 LMUL1 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(WK_OLD32), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd64, 8'hC0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(WK_MASK), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd200, 8'h17); // SEW32 LMUL=1/2 vta=0 vma=0
        issue_word(enc_vop_vm(sxrv_pkg::F6_VNSRL, 1'b0, sxrv_pkg::F3_OPIVI,
                              5'd2, 5'd4, 5'd1),
                   64'd0, 64'd0, unused_k, lok_k);
        vset_config(64'd512, 8'hD0);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(WK_OUT32), 64'd0,
                   unused_k, lok_k);
        bad = 0;
        for (k = 0; k < 512; k++) begin
          rd32(WK_OUT32 + 4*k, gotm);
          mbit = (k < 200) && ((k % 3) != 0);
          if (mbit) mv = 32'((64'h0000_0001_0000_0000 + 64'(k * 3)) >> 1);
          else      mv = 32'hA000_0000 + 32'(k);
          if (gotm !== mv) bad++;
        end
        check("targeted: fractional LMUL1/2 masked vnsrl uses one source group and preserves tail",
              bad == 0);

        // (D) Fractional LMUL=1/2 masked widening at SEW32, VL=200.
        for (k = 0; k < 256; k++) begin
          wr32(WK_A32 + 4*k, 32'h1000_0000 + 32'(k * 3));
          wr32(WK_B32 + 4*k, 32'h0200_0000 + 32'(k * 5));
          wr64(WK_OLD64 + 8*k, 64'hC000_0000_0000_0000 + 64'(k));
        end
        for (k = 0; k < 16; k++) begin
          mv = 32'd0;
          for (int unsigned b = 0; b < 32; b++) begin
            automatic int unsigned gg = k * 32 + b;
            if ((gg < 200) && ((gg % 3) != 0)) mv[b] = 1'b1;
          end
          wr32(WK_MASK + 4*k, mv);
        end
        vset_config(64'd256, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(WK_A32), 64'd0,
                   unused_k, lok_k);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd6, 5'd10), 64'(WK_B32), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(WK_OLD64), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd64, 8'hC0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(WK_MASK), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd200, 8'h17);
        issue_word(enc_vop_vm(sxrv_pkg::F6_VWADDU, 1'b0, sxrv_pkg::F3_OPMVV,
                              5'd2, 5'd4, 5'd6),
                   64'd0, 64'd0, unused_k, lok_k);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(WK_OUT64), 64'd0,
                   unused_k, lok_k);
        bad = 0;
        for (k = 0; k < 256; k++) begin
          rd64(WK_OUT64 + 8*k, gotm64);
          mbit = (k < 200) && ((k % 3) != 0);
          if (mbit)
            mv64 = 64'(32'h1000_0000 + 32'(k * 3)) +
                   64'(32'h0200_0000 + 32'(k * 5));
          else
            mv64 = 64'hC000_0000_0000_0000 + 64'(k);
          if (gotm64 !== mv64) bad++;
        end
        check("targeted: fractional LMUL1/2 masked vwaddu uses one dest group and preserves tail",
              bad == 0);

        // (E) Fractional LMUL=1/4 masked widening at SEW16, VL=200: source
        // elements span a 16-bit register while the widened destination spans
        // two 32-bit lanes; tail preservation covers the rest of the physical
        // destination register.
        for (k = 0; k < 256; k += 2) begin
          a0 = 16'(k); a1 = 16'(k + 1);
          b0 = 16'h0400 + 16'(k); b1 = 16'h0400 + 16'(k + 1);
          wr32(WK_A32 + 2*k, {a1, a0});
          wr32(WK_B32 + 2*k, {b1, b0});
        end
        for (k = 0; k < 512; k++)
          wr32(WK_OLD32 + 4*k, 32'hB000_0000 + 32'(k));
        for (k = 0; k < 8; k++) begin
          mv = 32'd0;
          for (int unsigned b = 0; b < 32; b++) begin
            automatic int unsigned gg = k * 32 + b;
            if ((gg < 200) && ((gg % 3) != 0)) mv[b] = 1'b1;
          end
          wr32(WK_MASK + 4*k, mv);
        end
        vset_config(64'd256, 8'h0E); // SEW16 LMUL=1/4 vta=0 vma=0
        issue_word(enc_vldw(sxrv_pkg::WIDTH_16, 5'd4, 5'd10), 64'(WK_A32), 64'd0,
                   unused_k, lok_k);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_16, 5'd6, 5'd10), 64'(WK_B32), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd512, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(WK_OLD32), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd32, 8'hC0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(WK_MASK), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd200, 8'h0E);
        issue_word(enc_vop_vm(sxrv_pkg::F6_VWADDU, 1'b0, sxrv_pkg::F3_OPMVV,
                              5'd2, 5'd4, 5'd6),
                   64'd0, 64'd0, unused_k, lok_k);
        vset_config(64'd512, 8'hD0);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(WK_OUT32), 64'd0,
                   unused_k, lok_k);
        bad = 0;
        for (k = 0; k < 512; k++) begin
          rd32(WK_OUT32 + 4*k, gotm);
          mbit = (k < 200) && ((k % 3) != 0);
          if (mbit)
            mv = 32'(16'(k)) + 32'(16'h0400 + 16'(k));
          else
            mv = 32'hB000_0000 + 32'(k);
          if (gotm !== mv) bad++;
        end
        check("targeted: fractional LMUL1/4 masked vwaddu SEW16 maps lanes and preserves tail",
              bad == 0);

        // (F) Fractional LMUL=1/4 masked narrowing at SEW16, VL=200: the
        // destination register capacity is 1024 halfwords; active elements span
        // one halfword granule view and the tail/low lanes keep old values.
        for (k = 0; k < 200; k++)
          wr32(WK_A32 + 4*k, 32'h0001_0000 + 32'(k * 5));
        for (k = 0; k < 512; k++) begin
          e0 = 16'hB000 + 16'(2*k);
          e1 = 16'hB000 + 16'(2*k + 1);
          wr32(WK_OLD32 + 4*k, {e1, e0});
        end
        for (k = 0; k < 8; k++) begin
          mv = 32'd0;
          for (int unsigned b = 0; b < 32; b++) begin
            automatic int unsigned gg = k * 32 + b;
            if ((gg < 200) && ((gg % 3) != 0)) mv[b] = 1'b1;
          end
          wr32(WK_MASK + 4*k, mv);
        end
        vset_config(64'd200, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(WK_A32), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd1024, 8'hC8); // SEW16 LMUL1 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_16, 5'd2, 5'd10), 64'(WK_OLD32), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd32, 8'hC0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(WK_MASK), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd200, 8'h0E);
        issue_word(enc_vop_vm(sxrv_pkg::F6_VNSRL, 1'b0, sxrv_pkg::F3_OPIVI,
                              5'd2, 5'd4, 5'd1),
                   64'd0, 64'd0, unused_k, lok_k);
        vset_config(64'd1024, 8'hC8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_16, 5'd2, 5'd10), 64'(WK_OUT32), 64'd0,
                   unused_k, lok_k);
        bad = 0;
        for (k = 0; k < 512; k++) begin
          rd32(WK_OUT32 + 4*k, gotw);
          for (int unsigned h = 0; h < 2; h++) begin
            automatic int unsigned ee = 2*k + h;
            mbit = (ee < 200) && ((ee % 3) != 0);
            if (mbit)
              e0 = 16'((32'h0001_0000 + 32'(ee * 5)) >> 1);
            else
              e0 = 16'hB000 + 16'(ee);
            if (gotw[16*h +: 16] !== e0) bad++;
          end
        end
        check("targeted: fractional LMUL1/4 masked vnsrl SEW16 maps lanes and preserves tail",
              bad == 0);
      end

      // ---- widening reductions: integer and FP widening sum reductions ----
      begin : widening_red_tests
        localparam logic [31:0] WR_S8     = 32'h8000_0000;
        localparam logic [31:0] WR_OLD16  = 32'h8000_1000;
        localparam logic [31:0] WR_OUT16  = 32'h8000_1800;
        localparam logic [31:0] WR_SEED   = 32'h8000_2000;
        localparam logic [31:0] WR_S16    = 32'h8000_3000;
        localparam logic [31:0] WR_OLD32  = 32'h8000_4000;
        localparam logic [31:0] WR_OUT32  = 32'h8000_4800;
        localparam logic [31:0] WR_MASK   = 32'h8000_5000;
        localparam logic [31:0] WR_S32    = 32'h8000_6000;
        localparam logic [31:0] WR_OLD64  = 32'h8000_7000;
        localparam logic [31:0] WR_OUT64  = 32'h8000_7800;
        localparam logic [31:0] WR_SEED64 = 32'h8000_8000;
        localparam logic [31:0] WR_V0SAVE = 32'h8000_9000;
        logic [63:0] ru, rv, got64;
        logic [31:0] wv, exp32, got32;
        logic [15:0] ev;
        logic [15:0] sw;
        logic [31:0] acc;
        logic [63:0] unused_k;
        bit lok_k;
        int unsigned b, k;

        // (A) vwredsumu.vs SEW8 LMUL2, VL=2100 crossing the two source
        // registers; destination is a 16-bit scalar in v2 and vta=0 keeps
        // the old destination tail.
        for (k = 0; k < 2100; k += 4) begin
          wv = 32'd0;
          for (b = 0; b < 4; b++)
            if ((k + b) < 2100)
              wv[b*8 +: 8] = 8'((((k + b) * 7) + 1) & 8'hFF);
          wr32(WR_S8 + k, wv);
        end
        for (k = 0; k < 512; k++) begin
          sw = 16'h8000 + 16'(2*k);
          ev = 16'h8000 + 16'(2*k + 1);
          wr32(WR_OLD16 + 4*k, {ev, sw});
        end
        wr32(WR_SEED, 32'h0000_1234);
        vset_config(64'd2100, 8'hC1); // SEW8 LMUL2 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd4, 5'd10), 64'(WR_S8), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd1024, 8'hC8); // SEW16 LMUL1 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_16, 5'd2, 5'd10), 64'(WR_OLD16), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd1, 8'hC8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_16, 5'd6, 5'd10), 64'(WR_SEED), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd2100, 8'h01); // SEW8 LMUL2 vta=0 vma=0
        issue_word(enc_vop(6'h30, sxrv_pkg::F3_OPIVV, 5'd2, 5'd4, 5'd6),
                   64'd0, 64'd0, unused_k, lok_k);
        vset_config(64'd1024, 8'hC8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_16, 5'd2, 5'd10), 64'(WR_OUT16), 64'd0,
                   unused_k, lok_k);
        acc = 32'h1234;
        for (k = 0; k < 2100; k++)
          acc = acc + 32'((((k * 7) + 1) & 255));
        acc = acc & 32'hFFFF;
        bad = 0;
        for (k = 0; k < 512; k++) begin
          rd32(WR_OUT16 + 4*k, got32);
          if (k == 0) wv = {16'h8000 + 16'd1, acc[15:0]};
          else        wv = {16'h8000 + 16'(2*k + 1), 16'h8000 + 16'(2*k)};
          if (got32 !== wv) bad++;
        end
        check("targeted: vwredsumu SEW8 LMUL2 crosses source group and preserves 16-bit tail",
              bad == 0);

        // (B) vwredsum.vs SEW16 LMUL2, masked VL=1200 crossing the source
        // group; 32-bit result in v2, vta=1 writes ones for the scalar tail.
        for (k = 0; k < 600; k++) begin
          sw = 16'(((k * 2) * 131 + 17) & 16'hFFFF);
          ev = 16'(((k * 2 + 1) * 131 + 17) & 16'hFFFF);
          wr32(WR_S16 + 4*k, {ev, sw});
        end
        for (k = 0; k < 38; k++) begin
          wv = 32'd0;
          for (b = 0; b < 32; b++) begin
            automatic int unsigned gg = k * 32 + b;
            if ((gg < 1200) && ((gg % 3) != 0)) wv[b] = 1'b1;
          end
          wr32(WR_MASK + 4*k, wv);
        end
        wr32(WR_SEED, 32'h1234_5678);
        vset_config(64'd1200, 8'hC9); // SEW16 LMUL2 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_16, 5'd4, 5'd10), 64'(WR_S16), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd1, 8'hD0); // SEW32 LMUL1 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd6, 5'd10), 64'(WR_SEED), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd152, 8'hC0); // SEW8 LMUL1 ta,ma, 152 bytes = 1216 bits
        issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(WR_MASK), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd1200, 8'hC9); // SEW16 LMUL2 ta,ma
        issue_word(enc_vop_vm(6'h31, 1'b0, sxrv_pkg::F3_OPIVV, 5'd2, 5'd4, 5'd6),
                   64'd0, 64'd0, unused_k, lok_k);
        vset_config(64'd512, 8'hD0);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(WR_OUT32), 64'd0,
                   unused_k, lok_k);
        acc = 32'h1234_5678;
        for (k = 0; k < 1200; k++) begin
          if ((k % 3) != 0) begin
            sw = 16'((k * 131 + 17) & 16'hFFFF);
            acc = acc + (sw[15] ? 32'(32'hFFFF_0000 | 32'(sw)) : 32'(sw));
          end
        end
        bad = 0;
        for (k = 0; k < 512; k++) begin
          rd32(WR_OUT32 + 4*k, got32);
          wv = (k == 0) ? acc : 32'hFFFF_FFFF;
          if (got32 !== wv) bad++;
        end
        check("targeted: masked vwredsum SEW16 LMUL2 uses signed extension and ta tail",
              bad == 0);

        // (C) vwredsumu.vs SEW32 LMUL2, VL=600 crossing the source group;
        // 64-bit result with 64-bit seed and vta=0 old-tail preservation.
        for (k = 0; k < 600; k++)
          wr32(WR_S32 + 4*k, 32'hF000_0000 + 32'(k * 17));
        for (k = 0; k < 256; k++)
          wr64(WR_OLD64 + 8*k, 64'hC000_0000_0000_0000 + 64'(k));
        wr64(WR_SEED64, 64'h0000_0001_0000_0005);
        vset_config(64'd600, 8'hD1); // SEW32 LMUL2 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(WR_S32), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd256, 8'hD8); // SEW64 LMUL1 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(WR_OLD64), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd1, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd6, 5'd10), 64'(WR_SEED64), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd600, 8'h11); // SEW32 LMUL2 vta=0 vma=0
        issue_word(enc_vop(6'h30, sxrv_pkg::F3_OPIVV, 5'd2, 5'd4, 5'd6),
                   64'd0, 64'd0, unused_k, lok_k);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(WR_OUT64), 64'd0,
                   unused_k, lok_k);
        ru = 64'h0000_0001_0000_0005;
        for (k = 0; k < 600; k++)
          ru = ru + 64'h0000_0000_F000_0000 + 64'(k * 17);
        bad = 0;
        for (k = 0; k < 256; k++) begin
          rd64(WR_OUT64 + 8*k, got64);
          rv = (k == 0) ? ru : (64'hC000_0000_0000_0000 + 64'(k));
          if (got64 !== rv) bad++;
        end
        check("targeted: vwredsumu SEW32 LMUL2 produces 64-bit scalar and preserves tail",
              bad == 0);

        // (D) vfwredusum.vs SEW16->FP32 LMUL2, VL=1100 crossing the source
        // register; seed is FP32 2.5, 32-bit tail preserved under vta=0.
        for (k = 0; k < 1100; k += 2) begin
          sw = (k[0] == 1'b0) ? 16'h3C00 : 16'h3800; // 1.0
          ev = ((k + 1) & 1) ? 16'h3800 : 16'h3C00;  // 0.5 for odd
          if (k[0] == 1'b0) begin
            sw = 16'h3C00; // even k -> 1.0
            ev = 16'h3800; // odd k+1 -> 0.5
          end else begin
            sw = 16'h3800; // odd k -> 0.5
            ev = 16'h3C00; // even k+1 -> 1.0
          end
          wr32(WR_S16 + 2*k, {ev, sw});
        end
        wr32(WR_SEED, 32'h4020_0000); // 2.5f
        for (k = 0; k < 512; k++)
          wr32(WR_OLD32 + 4*k, 32'hA500_0000 + 32'(k));
        vset_config(64'd1100, 8'hC9); // SEW16 LMUL2 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_16, 5'd4, 5'd10), 64'(WR_S16), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd1, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd6, 5'd10), 64'(WR_SEED), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd512, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(WR_OLD32), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd1100, 8'h09); // SEW16 LMUL2 vta=0 vma=0
        issue_word(enc_vop(6'h31, sxrv_pkg::F3_OPFVV, 5'd2, 5'd4, 5'd6),
                   64'd0, 64'd0, unused_k, lok_k);
        vset_config(64'd512, 8'hD0);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(WR_OUT32), 64'd0,
                   unused_k, lok_k);
        bad = 0;
        exp32 = sxrv_pkg::sxrv_real_to_f32(827.5);
        for (k = 0; k < 512; k++) begin
          rd32(WR_OUT32 + 4*k, got32);
          wv = (k == 0) ? exp32 : (32'hA500_0000 + 32'(k));
          if (got32 !== wv) bad++;
        end
        check("targeted: vfwredusum SEW16 LMUL2 promotes to FP32 and preserves tail",
              bad == 0);

        // (D2) vfwredusum.vs SEW16->FP32 LMUL2 with the seed register being v0
        // (vs1 = 0).  This is the exact encoding the custom FP8 BF16 conversion
        // used to steal, so it is the functional proof that the standard
        // vfwredusum.vs is what funct6 0x31 means now.  v0 is a legal seed even
        // though it is also the mask register, so its mask content is saved and
        // restored around the case.
        vset_config(64'd256, 8'hD8); // SEW64 LMUL1, one whole register
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd0, 5'd10), 64'(WR_V0SAVE),
                   64'd0, unused_k, lok_k);
        vset_config(64'd1, 8'hD0); // SEW32 LMUL1
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd0, 5'd10), 64'(WR_SEED),
                   64'd0, unused_k, lok_k);
        vset_config(64'd1100, 8'hC9); // SEW16 LMUL2 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_16, 5'd4, 5'd10), 64'(WR_S16),
                   64'd0, unused_k, lok_k);
        vset_config(64'd512, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(WR_OLD32),
                   64'd0, unused_k, lok_k);
        vset_config(64'd1100, 8'h09); // SEW16 LMUL2 vta=0 vma=0
        issue_word(enc_vop(6'h31, sxrv_pkg::F3_OPFVV, 5'd2, 5'd4, 5'd0),
                   64'd0, 64'd0, unused_k, lok_k);
        vset_config(64'd512, 8'hD0);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd2, 5'd10), 64'(WR_OUT32),
                   64'd0, unused_k, lok_k);
        bad = 0;
        exp32 = sxrv_pkg::sxrv_real_to_f32(827.5);
        for (k = 0; k < 512; k++) begin
          rd32(WR_OUT32 + 4*k, got32);
          wv = (k == 0) ? exp32 : (32'hA500_0000 + 32'(k));
          if (got32 !== wv) bad++;
        end
        check("targeted: vfwredusum with the seed in v0 reduces and preserves the tail",
              bad == 0);
        vset_config(64'd256, 8'hD8); // put the mask register back
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd0, 5'd10), 64'(WR_V0SAVE),
                   64'd0, unused_k, lok_k);

        // (E) vfwredosum.vs SEW32->FP64 LMUL2, VL=600 crossing the source
        // register; ordered FP64 scalar result and 64-bit old-tail preservation.
        for (k = 0; k < 600; k++)
          wr32(WR_S32 + 4*k, (k[0] == 1'b0) ? 32'h3F80_0000 : 32'h3F00_0000);
        for (k = 0; k < 256; k++)
          wr64(WR_OLD64 + 8*k, 64'hD000_0000_0000_0000 + 64'(k));
        wr64(WR_SEED64, dbl(1.25));
        vset_config(64'd600, 8'hD1);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd4, 5'd10), 64'(WR_S32), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(WR_OLD64), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd1, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd6, 5'd10), 64'(WR_SEED64), 64'd0,
                   unused_k, lok_k);
        vset_config(64'd600, 8'h11);
        issue_word(enc_vop(6'h33, sxrv_pkg::F3_OPFVV, 5'd2, 5'd4, 5'd6),
                   64'd0, 64'd0, unused_k, lok_k);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(WR_OUT64), 64'd0,
                   unused_k, lok_k);
        bad = 0;
        for (k = 0; k < 256; k++) begin
          rd64(WR_OUT64 + 8*k, got64);
          rv = (k == 0) ? dbl(451.25) : (64'hD000_0000_0000_0000 + 64'(k));
          if (got64 !== rv) bad++;
        end
        check("targeted: vfwredosum SEW32 LMUL2 promotes to FP64 and preserves tail",
              bad == 0);

        // (F) Precise refusals: SEW64 widening integer reduction, invalid
        // widening FP SEW, and nonzero vstart on a widening reduction.
        vset_config(64'd4, 8'h19); // SEW64 LMUL2
        issue_expect_fault(enc_vop(6'h30, sxrv_pkg::F3_OPIVV, 5'd2, 5'd4, 5'd6),
                           "SEW64 integer widening reduction");
        issue_expect_fault(enc_vop(6'h33, sxrv_pkg::F3_OPFVV, 5'd2, 5'd4, 5'd6),
                           "SEW64 FP widening reduction");
        vset_config(64'd600, 8'h11);
        csr_write(sxrv_pkg::CSR_VSTART, 64'd1);
        issue_expect_fault(enc_vop(6'h30, sxrv_pkg::F3_OPIVV, 5'd2, 5'd4, 5'd6),
                           "widening reduction with nonzero vstart");
        csr_write(sxrv_pkg::CSR_VSTART, 64'd0);
        vset_config(64'd64, 8'hD0);
      end

      // ---- FP8 conversion groups: LMUL>1 widening/narrowing ----
      begin : fp8cvt_group_tests
        localparam logic [31:0] CF_SRC = 32'h8000_A000;
        localparam logic [31:0] CF_OLD = 32'h8000_C000;
        localparam logic [31:0] CF_MASK = 32'h8000_C800;
        localparam logic [31:0] CF_OUT = 32'h8000_D000;
        logic [63:0] cfq, unused_cf;
        logic [31:0] cfw, cfmw;
        int unsigned mk, mb, mi;
        logic [15:0] cf16;
        logic [9:0]  cf10;
        logic [7:0]  cfexp;
        bit lok_cf;
        int unsigned k, q, b, bad_cf;

        // Shared old-destination pattern: every register is preloaded from the
        // same 2048-byte region, so the expected tail byte of any group member
        // is cf_oldb(offset within that register).
        for (q = 0; q < 256; q++) begin
          cfq = 64'd0;
          for (b = 0; b < 8; b++)
            cfq[b*8 +: 8] = cf_oldb(q*8 + b);
          wr64(CF_OLD + 8*q, cfq);
        end

        // (1) LMUL2 SEW16 vf8cvtw.f16, VL=1499 crossing the two destination
        // passes (1024 + 475) with vta=0 old-group preservation.
        for (q = 0; q < 256; q++) begin
          cfq = 64'd0;
          for (b = 0; b < 8; b++)
            cfq[b*8 +: 8] = cf_fp8b(q*8 + b);
          wr64(CF_SRC + 8*q, cfq);
        end
        vset_config(64'd256, 8'hD8); // SEW64 LMUL1 ta,ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(CF_SRC), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd6, 5'd10), 64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd7, 5'd10), 64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        vset_config(64'd1499, 8'h09); // SEW16 LMUL2 vta=0 vma=0
        issue_word(enc_fp8cvt(sxrv_pkg::F6_VF8CVTW_F16,
                           5'd6, 5'd2, 5'd0), 64'd0, 64'd0, unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd6, 5'd10), 64'(CF_OUT), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd7, 5'd10), 64'(CF_OUT + 2048), 64'd0, unused_cf, lok_cf);
        bad_cf = 0;
        for (k = 0; k < 4096; k++) begin
          if ((k / 2) < 1499) begin
            cf16 = sxrv_pkg::sxrv_fp8_to_f16(cf_fp8b(k / 2), 1'b0);
            cfexp = (k % 2) ? cf16[15:8] : cf16[7:0];
          end else begin
            cfexp = cf_oldb(k);
          end
          ram_tb_addr = CF_OUT + 32'(k); #1;
          if (ram_tb_rdata !== cfexp) begin
            bad_cf++;
            if (bad_cf <= 4) $display("  (cf LMUL2 widen f16 k=%0d got=%02h want=%02h)",
                                      k, ram_tb_rdata, cfexp);
          end
        end
        check("targeted: LMUL2 SEW16 vf8cvtw.f16 crosses passes and preserves old tail",
              bad_cf == 0);

        // (2) LMUL2 SEW16 vf8cvtw.bf16 (its own custom-2 sub-op) stays on the
        // conversion route rather than the widening FP reduction, VL=1050.
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(CF_SRC), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd6, 5'd10), 64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd7, 5'd10), 64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        vset_config(64'd1050, 8'h09);
        issue_word(enc_fp8cvt(sxrv_pkg::F6_VF8CVTW_BF16,
                           5'd6, 5'd2, 5'd0), 64'd0, 64'd0, unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd6, 5'd10), 64'(CF_OUT), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd7, 5'd10), 64'(CF_OUT + 2048), 64'd0, unused_cf, lok_cf);
        bad_cf = 0;
        for (k = 0; k < 4096; k++) begin
          if ((k / 2) < 1050) begin
            cf16 = sxrv_pkg::sxrv_fp8_to_bf16(cf_fp8b(k / 2), 1'b0);
            cfexp = (k % 2) ? cf16[15:8] : cf16[7:0];
          end else begin
            cfexp = cf_oldb(k);
          end
          ram_tb_addr = CF_OUT + 32'(k); #1;
          if (ram_tb_rdata !== cfexp) bad_cf++;
        end
        check("targeted: LMUL2 SEW16 vf8cvtw.bf16 keeps its conversion semantics",
              bad_cf == 0);

        // (3) LMUL2 SEW16 vf8cvtn.f16: two wide source registers -> one narrow
        // destination register, VL=1300 crossing the source group boundary.
        for (q = 0; q < 512; q++) begin
          cfq = 64'd0;
          for (b = 0; b < 4; b++) begin
            cf16 = cf_f16v(q*4 + b);
            cfq[b*16 +: 16] = cf16;
          end
          wr64(CF_SRC + 8*q, cfq);
        end
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(CF_SRC), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd5, 5'd10), 64'(CF_SRC + 2048), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        vset_config(64'd1300, 8'h09);
        issue_word(enc_fp8cvt(sxrv_pkg::F6_VF8CVTN_F16,
                           5'd2, 5'd4, 5'd0), 64'h3F80_0000, 64'd0, unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(CF_OUT), 64'd0, unused_cf, lok_cf);
        bad_cf = 0;
        for (k = 0; k < 2048; k++) begin
          if (k < 1300) begin
            cf10 = sxrv_pkg::sxrv_f32_to_fp8(
                       sxrv_pkg::sxrv_f16_expand_f32(cf_f16v(k)), 1'b0);
            cfexp = cf10[7:0];
          end else begin
            cfexp = cf_oldb(k);
          end
          ram_tb_addr = CF_OUT + 32'(k); #1;
          if (ram_tb_rdata !== cfexp) begin
            bad_cf++;
            if (bad_cf <= 4) $display("  (cf LMUL2 narrow f16 k=%0d got=%02h want=%02h)",
                                      k, ram_tb_rdata, cfexp);
          end
        end
        check("targeted: LMUL2 SEW16 vf8cvtn.f16 reads two source regs and preserves tail",
              bad_cf == 0);

        // (4) LMUL4 SEW32 vf8cvtw.f32: one narrow source reg feeds four wide
        // destination regs; VL=1199 leaves the last pass zero-active and the
        // old fourth destination register preserved under vta=0.
        for (q = 0; q < 150; q++) begin
          cfq = 64'd0;
          for (b = 0; b < 8; b++)
            cfq[b*8 +: 8] = cf_fp8b(q*8 + b);
          wr64(CF_SRC + 8*q, cfq);
        end
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(CF_SRC), 64'd0, unused_cf, lok_cf);
        for (q = 0; q < 4; q++)
          issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'(8 + q), 5'd10),
                     64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        vset_config(64'd1199, 8'h12); // SEW32 LMUL4 vta=0 vma=0
        issue_word(enc_fp8cvt(sxrv_pkg::F6_VF8CVTW_F32,
                           5'd8, 5'd4, 5'd0), 64'd0, 64'd0, unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        for (q = 0; q < 4; q++)
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'(8 + q), 5'd10),
                     64'(CF_OUT + 2048*q), 64'd0, unused_cf, lok_cf);
        bad_cf = 0;
        for (k = 0; k < 8192; k++) begin
          if ((k / 4) < 1199) begin
            cfw = sxrv_pkg::sxrv_fp8_to_f32(cf_fp8b(k / 4), 1'b0);
            cfexp = cfw[(k % 4)*8 +: 8];
          end else begin
            cfexp = cf_oldb(k);
          end
          ram_tb_addr = CF_OUT + 32'(k); #1;
          if (ram_tb_rdata !== cfexp) begin
            bad_cf++;
            if (bad_cf <= 4) $display("  (cf LMUL4 widen f32 k=%0d got=%02h want=%02h)",
                                      k, ram_tb_rdata, cfexp);
          end
        end
        check("targeted: LMUL4 SEW32 vf8cvtw.f32 crosses four dest regs with zero-active tail",
              bad_cf == 0);

        // (5) LMUL4 SEW32 vf8cvtn.f32: four wide source registers -> one narrow
        // destination register, VL=1399 crossing source group members.
        for (q = 0; q < 700; q++) begin
          cfw = sxrv_pkg::sxrv_fp8_to_f32(cf_fp8v(2*q), 1'b0);
          cfq[31:0] = cfw;
          cfw = sxrv_pkg::sxrv_fp8_to_f32(cf_fp8v(2*q + 1), 1'b0);
          cfq[63:32] = cfw;
          wr64(CF_SRC + 8*q, cfq);
        end
        vset_config(64'd256, 8'hD8);
        for (q = 0; q < 4; q++)
          issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'(4 + q), 5'd10),
                     64'(CF_SRC + 2048*q), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        vset_config(64'd1399, 8'h12);
        issue_word(enc_fp8cvt(sxrv_pkg::F6_VF8CVTN_F32,
                           5'd2, 5'd4, 5'd0), 64'h3F80_0000, 64'd0, unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(CF_OUT), 64'd0, unused_cf, lok_cf);
        bad_cf = 0;
        for (k = 0; k < 2048; k++) begin
          if (k < 1399) begin
            cf10 = sxrv_pkg::sxrv_f32_to_fp8(
                       sxrv_pkg::sxrv_fp8_to_f32(cf_fp8v(k), 1'b0), 1'b0);
            cfexp = cf10[7:0];
          end else begin
            cfexp = cf_oldb(k);
          end
          ram_tb_addr = CF_OUT + 32'(k); #1;
          if (ram_tb_rdata !== cfexp) bad_cf++;
        end
        check("targeted: LMUL4 SEW32 vf8cvtn.f32 reads four source regs and preserves tail",
              bad_cf == 0);

        // (6) Fractional LMUL=1/2 SEW32 vf8cvtw.f32, VL=99: one-register
        // groups; vta=0 preserves the whole destination register tail.
        for (q = 0; q < 16; q++) begin
          cfq = 64'd0;
          for (b = 0; b < 8; b++)
            cfq[b*8 +: 8] = cf_fp8b(q*8 + b);
          wr64(CF_SRC + 8*q, cfq);
        end
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(CF_SRC), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        vset_config(64'd99, 8'h17); // SEW32 LMUL=1/2 vta=0 vma=0
        issue_word(enc_fp8cvt(sxrv_pkg::F6_VF8CVTW_F32,
                           5'd4, 5'd2, 5'd0), 64'd0, 64'd0, unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(CF_OUT), 64'd0, unused_cf, lok_cf);
        bad_cf = 0;
        for (k = 0; k < 2048; k++) begin
          if ((k / 4) < 99) begin
            cfw = sxrv_pkg::sxrv_fp8_to_f32(cf_fp8b(k / 4), 1'b0);
            cfexp = cfw[(k % 4)*8 +: 8];
          end else begin
            cfexp = cf_oldb(k);
          end
          ram_tb_addr = CF_OUT + 32'(k); #1;
          if (ram_tb_rdata !== cfexp) bad_cf++;
        end
        check("targeted: fractional LMUL1/2 SEW32 vf8cvtw.f32 preserves register tail",
              bad_cf == 0);

        // (7) LMUL2 SEW16 high-half overlap: source v5 is the high member of
        // destination group v4-v5.  vta=1 makes the tail agnostic; active bytes
        // must still be exact.
        for (q = 0; q < 138; q++) begin
          cfq = 64'd0;
          for (b = 0; b < 8; b++)
            cfq[b*8 +: 8] = cf_fp8b(q*8 + b);
          wr64(CF_SRC + 8*q, cfq);
        end
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd5, 5'd10), 64'(CF_SRC), 64'd0, unused_cf, lok_cf);
        vset_config(64'd1100, 8'hC9); // SEW16 LMUL2 ta,ma
        issue_word(enc_fp8cvt(sxrv_pkg::F6_VF8CVTW_F16,
                           5'd4, 5'd5, 5'd0), 64'd0, 64'd0, unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(CF_OUT), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd5, 5'd10), 64'(CF_OUT + 2048), 64'd0, unused_cf, lok_cf);
        bad_cf = 0;
        for (k = 0; k < 2200; k++) begin
          if (k < 2048) begin
            cf16 = sxrv_pkg::sxrv_fp8_to_f16(cf_fp8b(k / 2), 1'b0);
            cfexp = (k % 2) ? cf16[15:8] : cf16[7:0];
          end else begin
            cf16 = sxrv_pkg::sxrv_fp8_to_f16(cf_fp8b(1024 + (k - 2048) / 2), 1'b0);
            cfexp = ((k - 2048) % 2) ? cf16[15:8] : cf16[7:0];
          end
          ram_tb_addr = CF_OUT + 32'(k); #1;
          if (ram_tb_rdata !== cfexp) bad_cf++;
        end
        check("targeted: LMUL2 SEW16 high-half source overlap computes active bytes",
              bad_cf == 0);

        // (8) LMUL8 SEW16 vf8cvtw.f16: eight destination registers (16 KiB)
        // with a four-register source group; VL=1500 leaves passes 2..7
        // zero-active and vta=0 must copy all of their old destination registers.
        for (q = 0; q < 188; q++) begin
          cfq = 64'd0;
          for (b = 0; b < 8; b++)
            cfq[b*8 +: 8] = cf_fp8b(q*8 + b);
          wr64(CF_SRC + 8*q, cfq);
        end
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(CF_SRC), 64'd0, unused_cf, lok_cf);
        for (q = 0; q < 8; q++)
          issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'(8 + q), 5'd10),
                     64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        vset_config(64'd1500, 8'h0B); // SEW16 LMUL8 vta=0 vma=0
        issue_word(enc_fp8cvt(sxrv_pkg::F6_VF8CVTW_F16,
                           5'd8, 5'd4, 5'd0), 64'd0, 64'd0, unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        for (q = 0; q < 8; q++)
          issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'(8 + q), 5'd10),
                     64'(CF_OUT + 2048*q), 64'd0, unused_cf, lok_cf);
        bad_cf = 0;
        for (k = 0; k < 16384; k++) begin
          if ((k / 2) < 1500) begin
            cf16 = sxrv_pkg::sxrv_fp8_to_f16(cf_fp8b(k / 2), 1'b0);
            cfexp = (k % 2) ? cf16[15:8] : cf16[7:0];
          end else begin
            cfexp = cf_oldb(k);
          end
          ram_tb_addr = CF_OUT + 32'(k); #1;
          if (ram_tb_rdata !== cfexp) begin
            bad_cf++;
            if (bad_cf <= 4) $display("  (cf LMUL8 widen f16 k=%0d got=%02h want=%02h)",
                                      k, ram_tb_rdata, cfexp);
          end
        end
        check("targeted: LMUL8 SEW16 vf8cvtw.f16 spans eight dest regs and zero-active passes",
              bad_cf == 0);

        // (9) Masked widening LMUL1 SEW32 vf8cvtw.f32: v0 prefetch,
        // prestart=5, vma=0/vta=0, holes preserved from old destination.
        for (q = 0; q < 16; q++) begin
          cfq = 64'd0;
          for (b = 0; b < 8; b++)
            cfq[b*8 +: 8] = cf_fp8b(q*8 + b);
          wr64(CF_SRC + 8*q, cfq);
        end
        for (mk = 0; mk < 8; mk++) begin
          cfmw = 32'd0;
          for (mb = 0; mb < 32; mb++) begin
            mi = mk * 32 + mb;
            if ((mi >= 5) && (mi < 96) && ((mi % 4) != 0)) cfmw[mb] = 1'b1;
          end
          wr32(CF_MASK + 4*mk, cfmw);
        end
        vset_config(64'd32, 8'hC0); // SEW8 LMUL1 ta,ma (32 bytes -> 256 mask bits)
        issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(CF_MASK), 64'd0,
                   unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(CF_SRC), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        vset_config(64'd96, 8'h10); // SEW32 LMUL1 vta=0 vma=0
        csr_write(sxrv_pkg::CSR_VSTART, 64'd5);
        issue_word(enc_fp8cvt_vm(sxrv_pkg::F6_VF8CVTW_F32, 1'b0,
                              5'd4, 5'd2, 5'd0), 64'd0, 64'd0, unused_cf, lok_cf);
        csr_write(sxrv_pkg::CSR_VSTART, 64'd0);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(CF_OUT), 64'd0, unused_cf, lok_cf);
        bad_cf = 0;
        for (k = 0; k < 2048; k++) begin
          mi = k / 4;
          if ((mi >= 5) && (mi < 96) && ((mi % 4) != 0)) begin
            cfw = sxrv_pkg::sxrv_fp8_to_f32(cf_fp8b(mi), 1'b0);
            cfexp = cfw[(k % 4)*8 +: 8];
          end else begin
            cfexp = cf_oldb(k);
          end
          ram_tb_addr = CF_OUT + 32'(k); #1;
          if (ram_tb_rdata !== cfexp) begin
            bad_cf++;
            if (bad_cf <= 4) $display("  (masked widen f32 k=%0d got=%02h want=%02h)",
                                      k, ram_tb_rdata, cfexp);
          end
        end
        check("targeted: masked LMUL1 SEW32 vf8cvtw.f32 uses v0/vstart/vma0/vta0",
              bad_cf == 0);

        // (10) Masked widening LMUL1 SEW16 vf8cvtw.f16 with vma=1/vta=1:
        // active even elements compute; inactive body and the last tail slot
        // are agnostic all-ones.
        for (q = 0; q < 4; q++) begin
          cfq = 64'd0;
          for (b = 0; b < 8; b++)
            cfq[b*8 +: 8] = cf_fp8b(q*8 + b);
          wr64(CF_SRC + 8*q, cfq);
        end
        wr32(CF_MASK, 32'h0005_5555); // even elements 0,2,4,... set within 19 bits
        wr32(CF_MASK + 4, 32'd0);
        vset_config(64'd8, 8'hC0); // SEW8 LMUL1, 8 bytes = 64 mask bits
        issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(CF_MASK), 64'd0,
                   unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(CF_SRC), 64'd0, unused_cf, lok_cf);
        vset_config(64'd19, 8'hC8); // SEW16 LMUL1 vta=1 vma=1
        issue_word(enc_fp8cvt_vm(sxrv_pkg::F6_VF8CVTW_F16, 1'b0,
                              5'd4, 5'd2, 5'd0), 64'd0, 64'd0, unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd4, 5'd10), 64'(CF_OUT), 64'd0, unused_cf, lok_cf);
        bad_cf = 0;
        for (k = 0; k < 40; k++) begin
          mi = k / 2;
          if ((mi < 19) && ((mi % 2) == 0)) begin
            cf16 = sxrv_pkg::sxrv_fp8_to_f16(cf_fp8b(mi), 1'b0);
            cfexp = (k % 2) ? cf16[15:8] : cf16[7:0];
          end else begin
            cfexp = 8'hFF;
          end
          ram_tb_addr = CF_OUT + 32'(k); #1;
          if (ram_tb_rdata !== cfexp) begin
            bad_cf++;
            if (bad_cf <= 4) $display("  (masked agnostic f16 k=%0d got=%02h want=%02h)",
                                      k, ram_tb_rdata, cfexp);
          end
        end
        check("targeted: masked LMUL1 SEW16 vf8cvtw.f16 writes vma1/vta1 agnostic ones",
              bad_cf == 0);

        // (11) Masked narrowing LMUL1 SEW32 vf8cvtn.f32: holes and tail keep
        // the old destination while set mask bits convert with inv_scale=1.0.
        for (q = 0; q < 7; q++) begin
          cfw = sxrv_pkg::sxrv_fp8_to_f32(cf_fp8v(2*q), 1'b0);
          cfq[31:0] = cfw;
          cfw = sxrv_pkg::sxrv_fp8_to_f32(cf_fp8v(2*q + 1), 1'b0);
          cfq[63:32] = cfw;
          wr64(CF_SRC + 8*q, cfq);
        end
        for (mk = 0; mk < 2; mk++) begin
          cfmw = 32'd0;
          for (mb = 0; mb < 32; mb++) begin
            mi = mk * 32 + mb;
            if ((mi < 13) && ((mi % 3) != 0)) cfmw[mb] = 1'b1;
          end
          wr32(CF_MASK + 4*mk, cfmw);
        end
        vset_config(64'd8, 8'hC0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(CF_MASK), 64'd0,
                   unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd1, 5'd10), 64'(CF_SRC), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        vset_config(64'd13, 8'h10); // SEW32 LMUL1 vta=0 vma=0
        issue_word(enc_fp8cvt_vm(sxrv_pkg::F6_VF8CVTN_F32, 1'b0,
                              5'd2, 5'd1, 5'd0), 64'h3F80_0000, 64'd0, unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(CF_OUT), 64'd0, unused_cf, lok_cf);
        bad_cf = 0;
        for (k = 0; k < 2048; k++) begin
          if ((k < 13) && ((k % 3) != 0)) begin
            cf10 = sxrv_pkg::sxrv_f32_to_fp8(
                       sxrv_pkg::sxrv_fp8_to_f32(cf_fp8v(k), 1'b0), 1'b0);
            cfexp = cf10[7:0];
          end else begin
            cfexp = cf_oldb(k);
          end
          ram_tb_addr = CF_OUT + 32'(k); #1;
          if (ram_tb_rdata !== cfexp) begin
            bad_cf++;
            if (bad_cf <= 4) $display("  (masked narrow f32 k=%0d got=%02h want=%02h)",
                                      k, ram_tb_rdata, cfexp);
          end
        end
        check("targeted: masked LMUL1 SEW32 vf8cvtn.f32 preserves holes and tail",
              bad_cf == 0);

        // (12) Masked LMUL2 SEW16 vf8cvtw.f16 across two destination passes:
        // packed v0 bits cover the full 2048-bit group; vma=0/vta=0 preserves
        // old destination for holes and the tail of both members.
        for (q = 0; q < 188; q++) begin
          cfq = 64'd0;
          for (b = 0; b < 8; b++)
            cfq[b*8 +: 8] = cf_fp8b(q*8 + b);
          wr64(CF_SRC + 8*q, cfq);
        end
        for (mk = 0; mk < 64; mk++) begin
          cfmw = 32'd0;
          for (mb = 0; mb < 32; mb++) begin
            mi = mk * 32 + mb;
            if ((mi >= 2) && (mi < 1500) && ((mi % 7) != 0)) cfmw[mb] = 1'b1;
          end
          wr32(CF_MASK + 4*mk, cfmw);
        end
        vset_config(64'd256, 8'hC0); // SEW8 LMUL1, 256 bytes = 2048 mask bits
        issue_word(enc_vldw(sxrv_pkg::WIDTH_8, 5'd0, 5'd10), 64'(CF_MASK), 64'd0,
                   unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd2, 5'd10), 64'(CF_SRC), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd6, 5'd10), 64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_64, 5'd7, 5'd10), 64'(CF_OLD), 64'd0, unused_cf, lok_cf);
        vset_config(64'd1500, 8'h09); // SEW16 LMUL2 vta=0 vma=0
        issue_word(enc_fp8cvt_vm(sxrv_pkg::F6_VF8CVTW_F16, 1'b0,
                              5'd6, 5'd2, 5'd0), 64'd0, 64'd0, unused_cf, lok_cf);
        vset_config(64'd256, 8'hD8);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd6, 5'd10), 64'(CF_OUT), 64'd0, unused_cf, lok_cf);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_64, 5'd7, 5'd10), 64'(CF_OUT + 2048), 64'd0, unused_cf, lok_cf);
        bad_cf = 0;
        for (k = 0; k < 4096; k++) begin
          mi = k / 2;
          if ((mi >= 2) && (mi < 1500) && ((mi % 7) != 0)) begin
            cf16 = sxrv_pkg::sxrv_fp8_to_f16(cf_fp8b(mi), 1'b0);
            cfexp = (k % 2) ? cf16[15:8] : cf16[7:0];
          end else begin
            cfexp = cf_oldb(k);
          end
          ram_tb_addr = CF_OUT + 32'(k); #1;
          if (ram_tb_rdata !== cfexp) begin
            bad_cf++;
            if (bad_cf <= 4) $display("  (masked LMUL2 f16 k=%0d got=%02h want=%02h)",
                                      k, ram_tb_rdata, cfexp);
          end
        end
        check("targeted: masked LMUL2 SEW16 vf8cvtw.f16 spans passes from packed v0",
              bad_cf == 0);

        // (13) Reserved conversion group encodings fault precisely.
        vset_config(64'd64, 8'hC9); // SEW16 LMUL2
        issue_expect_fault(enc_fp8cvt(sxrv_pkg::F6_VF8CVTW_F16,
                           5'd4, 5'd4, 5'd0),
                           "LMUL2 widening conversion low-half source overlap");
        issue_expect_fault(enc_fp8cvt(sxrv_pkg::F6_VF8CVTN_F16,
                           5'd5, 5'd4, 5'd0),
                           "LMUL2 narrowing conversion high-half dest overlap");
        vset_config(64'd64, 8'hD2); // SEW32 LMUL4
        issue_expect_fault(enc_fp8cvt(sxrv_pkg::F6_VF8CVTW_F32,
                           5'd6, 5'd4, 5'd0),
                           "LMUL4 widening conversion misaligned destination");
        vset_config(64'd64, 8'hD0);
      end

      // ---- single-row Softmax in VRF (GEMM+Softmax milestone 1) ----
      // One row of 16 FP32 values is loaded, reduced (max), exponentiated and
      // normalized entirely in vector registers: vfredmax broadcasts through a
      // vrgather, vfsub/scalar-free shift, vsfu.exp/vsfu.rcp, ordered vfredosum,
      // and vfmul. Only the row input and softmax output touch memory; the max,
      // exponentials, sum and reciprocal stay in the VRF. Checked against a
      // double-precision reference for both element error and total mass.
      begin : softmax_vrf_test
        localparam logic [31:0] SM_X   = 32'h8003_E000;
        localparam logic [31:0] SM_SD  = 32'h8003_E080;
        localparam logic [31:0] SM_Z   = 32'h8003_E100;
        localparam logic [31:0] SM_SM  = 32'h8003_E180;
        localparam logic [31:0] SM_OUT = 32'h8003_E200;
        logic [31:0] sm_x [0:15];
        logic [31:0] sm_ref [0:15];
        logic [31:0] sm_got;
        logic [63:0] unused_sm;
        real max_err, sum_out, err, yv;
        bit lok_sm;
        int unsigned si;
        sm_x[0]  = 32'hc0000000; sm_x[1]  = 32'hbfe00000;
        sm_x[2]  = 32'hbfc00000; sm_x[3]  = 32'hbfa00000;
        sm_x[4]  = 32'hbf800000; sm_x[5]  = 32'hbf400000;
        sm_x[6]  = 32'hbf000000; sm_x[7]  = 32'hbe800000;
        sm_x[8]  = 32'h00000000; sm_x[9]  = 32'h3e800000;
        sm_x[10] = 32'h3f000000; sm_x[11] = 32'h3f400000;
        sm_x[12] = 32'h3f800000; sm_x[13] = 32'h3fa00000;
        sm_x[14] = 32'h3fc00000; sm_x[15] = 32'h3fe00000;
        sm_ref[0]  = 32'h3bada49d; sm_ref[1]  = 32'h3bdef649;
        sm_ref[2]  = 32'h3c0f24fc; sm_ref[3]  = 32'h3c37cd18;
        sm_ref[4]  = 32'h3c6c015e; sm_ref[5]  = 32'h3c9784b8;
        sm_ref[6]  = 32'h3cc28db3; sm_ref[7]  = 32'h3cf9cfc8;
        sm_ref[8]  = 32'h3d2061dc; sm_ref[9]  = 32'h3d4def55;
        sm_ref[10] = 32'h3d84367b; sm_ref[11] = 32'h3da9c3be;
        sm_ref[12] = 32'h3dd9fb6a; sm_ref[13] = 32'h3e0bf280;
        sm_ref[14] = 32'h3e33b223; sm_ref[15] = 32'h3e66bbea;
        for (si = 0; si < 16; si++) begin
          wr32(SM_X + 4*si, sm_x[si]);
          wr32(SM_SD + 4*si, (si == 0) ? 32'hff800000 : 32'h0);
          wr32(SM_Z + 4*si, 32'h0);
          wr32(SM_SM + 4*si, 32'h0);
          wr32(SM_OUT + 4*si, 32'h0);
        end
        vset_config(64'd16, 8'hD0); // SEW32 LMUL1 ta/ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd1, 5'd10), 64'(SM_X), 64'd0,
                   unused_sm, lok_sm);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(SM_SD), 64'd0,
                   unused_sm, lok_sm);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd6, 5'd10), 64'(SM_Z), 64'd0,
                   unused_sm, lok_sm);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd10, 5'd10), 64'(SM_SM), 64'd0,
                   unused_sm, lok_sm);
        // v4 = max(v1) seeded from v3[0] = -inf.
        issue_word(enc_vop(6'h07, sxrv_pkg::F3_OPFVV, 5'd4, 5'd1, 5'd3),
                   64'd0, 64'd0, unused_sm, lok_sm);
        // v5 = broadcast(v4[0]) through index vector v6 = 0.
        issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVV, 5'd5, 5'd4, 5'd6),
                   64'd0, 64'd0, unused_sm, lok_sm);
        // v7 = x - max.
        issue_word(enc_vop(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV, 5'd7, 5'd1, 5'd5),
                   64'd0, 64'd0, unused_sm, lok_sm);
        // v8 = exp(x - max), v11 = ordered sum seeded from v10[0] = 0.
        issue_word(enc_vsfu(6'd0, 5'd8, 5'd7), 64'd0, 64'd0, unused_sm, lok_sm);
        issue_word(enc_vop(6'h03, sxrv_pkg::F3_OPFVV, 5'd11, 5'd8, 5'd10),
                   64'd0, 64'd0, unused_sm, lok_sm);
        // v12 = broadcast(sum), v13 = 1/sum, v14 = exp / sum.
        issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVV, 5'd12, 5'd11, 5'd6),
                   64'd0, 64'd0, unused_sm, lok_sm);
        issue_word(enc_vsfu(6'd3, 5'd13, 5'd12), 64'd0, 64'd0, unused_sm, lok_sm);
        issue_word(enc_vop(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV, 5'd14, 5'd8, 5'd13),
                   64'd0, 64'd0, unused_sm, lok_sm);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd14, 5'd10), 64'(SM_OUT), 64'd0,
                   unused_sm, lok_sm);
        max_err = 0.0;
        sum_out = 0.0;
        for (si = 0; si < 16; si++) begin
          rd32(SM_OUT + 4*si, sm_got);
          yv = sxrv_pkg::sxrv_f32_to_real(sm_got);
          err = yv - sxrv_pkg::sxrv_f32_to_real(sm_ref[si]);
          if (err < 0.0) err = -err;
          if (err > max_err) max_err = err;
          sum_out = sum_out + yv;
        end
        $display("  softmax VRF: max_abs_err=%0.3e mass=%0.9f", max_err, sum_out);
        check("targeted: single-row Softmax in VRF matches FP64 reference within 1e-4",
              max_err < 1.0e-4);
        check("targeted: single-row Softmax in VRF totals to one within 1e-4",
              ((sum_out - 1.0) < 1.0e-4) && ((1.0 - sum_out) < 1.0e-4));
      end

      // ---- GEMM+Softmax milestone 2: matrix accumulator -> vmread -> VRF Softmax ----
      // Seed matrix accumulator 3 half 0 from 32 FP32 words in memory (the first 8
      // are the Softmax row), then read the committed accumulator back with vmread
      // and run the same Softmax chain on its first eight elements.  The accumulator
      // is never written to memory; only the final normalized row is stored.
      begin : softmax_vmread_test
        localparam logic [31:0] SM2_IN  = 32'h8003_F000; // 32 words = half-tile
        localparam logic [31:0] SM2_SD  = 32'h8003_F080; // -inf seed (64B aligned)
        localparam logic [31:0] SM2_Z   = 32'h8003_F100; // zero index
        localparam logic [31:0] SM2_SM  = 32'h8003_F180; // zero sum seed
        localparam logic [31:0] SM2_OUT = 32'h8003_F200; // 8 output words
        logic [31:0] sm2_x [0:7];
        logic [31:0] sm2_ref [0:7];
        logic [31:0] sm2_got;
        logic [63:0] unused_sm2;
        real max_err2, sum_out2, err2, yv2;
        bit lok_sm2;
        int unsigned si2, aw0, ar0;
        sm2_x[0] = 32'hc0000000; sm2_x[1] = 32'hbfe00000;
        sm2_x[2] = 32'hbfc00000; sm2_x[3] = 32'hbfa00000;
        sm2_x[4] = 32'hbf800000; sm2_x[5] = 32'hbf400000;
        sm2_x[6] = 32'hbf000000; sm2_x[7] = 32'hbe800000;
        // Eight-element softmax of the same row: x_i = -2 + 0.25 i.
        sm2_ref[0] = 32'h3d36166f; sm2_ref[1] = 32'h3d69ce1e;
        sm2_ref[2] = 32'h3d961b1b; sm2_ref[3] = 32'h3dc0bd61;
        sm2_ref[4] = 32'h3df77b96; sm2_ref[5] = 32'h3e1ee317;
        sm2_ref[6] = 32'h3e4c03da; sm2_ref[7] = 32'h3e82faf2;
        for (si2 = 0; si2 < 32; si2++) begin
          wr32(SM2_IN + 4*si2, (si2 < 8) ? sm2_x[si2] : 32'h3f800000);
        end
        for (si2 = 0; si2 < 8; si2++) begin
          wr32(SM2_SD + 4*si2, (si2 == 0) ? 32'hff800000 : 32'h0);
          wr32(SM2_Z + 4*si2, 32'h0);
          wr32(SM2_SM + 4*si2, 32'h0);
          wr32(SM2_OUT + 4*si2, 32'h0);
        end
        // Load the half-tile into v1 and commit it through vmwrite into acc 3 half 0.
        vset_config(64'd32, 8'hD0); // SEW32 LMUL1 ta/ma
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd1, 5'd10), 64'(SM2_IN), 64'd0,
                   unused_sm2, lok_sm2);
        issue_word(enc_bridge(sxrv_pkg::C1_VMWRITE, 5'd1, 3'd3, 1'b0),
                   64'd0, 64'd0, unused_sm2, lok_sm2);
        // vmread generates no AXI traffic: it reads the committed accumulator into v2.
        vset_config(64'd8, 8'hD0);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd3, 5'd10), 64'(SM2_SD), 64'd0,
                   unused_sm2, lok_sm2);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd6, 5'd10), 64'(SM2_Z), 64'd0,
                   unused_sm2, lok_sm2);
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd10, 5'd10), 64'(SM2_SM), 64'd0,
                   unused_sm2, lok_sm2);
        aw0 = aw_n;
        ar0 = ar_n;
        issue_word(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd2, 3'd3, 1'b0),
                   64'd0, 64'd0, unused_sm2, lok_sm2);
        check("targeted: vmread into VRF emits no AXI traffic",
              (aw_n == aw0) && (ar_n == ar0));
        // Softmax on v2's first 8 elements (row 0 of the accumulator half).
        issue_word(enc_vop(6'h07, sxrv_pkg::F3_OPFVV, 5'd4, 5'd2, 5'd3),
                   64'd0, 64'd0, unused_sm2, lok_sm2);
        issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVV, 5'd5, 5'd4, 5'd6),
                   64'd0, 64'd0, unused_sm2, lok_sm2);
        issue_word(enc_vop(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV, 5'd7, 5'd2, 5'd5),
                   64'd0, 64'd0, unused_sm2, lok_sm2);
        issue_word(enc_vsfu(6'd0, 5'd8, 5'd7), 64'd0, 64'd0, unused_sm2, lok_sm2);
        issue_word(enc_vop(6'h03, sxrv_pkg::F3_OPFVV, 5'd11, 5'd8, 5'd10),
                   64'd0, 64'd0, unused_sm2, lok_sm2);
        issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVV, 5'd12, 5'd11, 5'd6),
                   64'd0, 64'd0, unused_sm2, lok_sm2);
        issue_word(enc_vsfu(6'd3, 5'd13, 5'd12), 64'd0, 64'd0, unused_sm2, lok_sm2);
        issue_word(enc_vop(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV, 5'd14, 5'd8, 5'd13),
                   64'd0, 64'd0, unused_sm2, lok_sm2);
        issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'd14, 5'd10), 64'(SM2_OUT), 64'd0,
                   unused_sm2, lok_sm2);
        max_err2 = 0.0;
        sum_out2 = 0.0;
        for (si2 = 0; si2 < 8; si2++) begin
          rd32(SM2_OUT + 4*si2, sm2_got);
          yv2 = sxrv_pkg::sxrv_f32_to_real(sm2_got);
          err2 = yv2 - sxrv_pkg::sxrv_f32_to_real(sm2_ref[si2]);
          if (err2 < 0.0) err2 = -err2;
          if (err2 > max_err2) max_err2 = err2;
          sum_out2 = sum_out2 + yv2;
        end
        $display("  softmax vmread: max_abs_err=%0.3e mass=%0.9f", max_err2, sum_out2);
        check("targeted: matrix accumulator via vmread -> VRF Softmax matches reference",
              max_err2 < 1.0e-4);
        check("targeted: matrix accumulator via vmread -> VRF Softmax totals to one",
              ((sum_out2 - 1.0) < 1.0e-4) && ((1.0 - sum_out2) < 1.0e-4));
      end

      // ---- GEMM+Softmax milestone 3: online Softmax across double-buffered matrix stream ----
      // Three output panels are produced one after another by the hardware matrix-stream
      // producer (four K=4 FP8 blocks each) into accumulator 3. Each panel is read straight
      // into the VRF with vmread, and an 8-row online Softmax updates its running row maxima,
      // row sums and rescaling factors entirely in vector registers. The only vector-memory
      // traffic outside initialization is the final normalized 8 x 24 store; no panel scores
      // or intermediate state are written to memory. The row state (max/sum/output) lives in
      // v1..v24, the two half-tiles arrive in v25/v26, v27..v29 are temporaries, v30 is vid and
      // v31 is the zero vector. The masked integer insert keeps v0 as the current 8-column
      // segment mask while vma=0 preserves the other columns of v17..v24.
      begin : online_softmax_stream_test
        localparam logic [31:0] SM_INIT = 32'h8003_F900;
        localparam logic [31:0] SM_OUT  = 32'h8003_F400;
        localparam logic [31:0] DMA_A   = 32'h0001_0000;
        localparam logic [31:0] DMA_B   = 32'h0001_2000;
        localparam logic [31:0] DMA_DESC= 32'h0001_4000;
        logic [63:0] unused_os;
        logic [63:0] aw_word, bw_word, desc_w;
        logic [31:0] got32;
        bit lok_os;
        int unsigned p, b, s, m, c, kk;
        int unsigned row_off, srcreg, maxreg, sumreg, outreg;
        int unsigned fc0, aw_before, ar_before, prod0, commits0, fedp0, overlap0;
        int unsigned commits_delta, fedp_delta, overlap_delta;
        real max_err_os, max_mass_err_os, mass_os, yv_os, err_os;
        real ref_out [0:23];
        real ref_score [0:23];
        real ref_y [0:191];
        real ref_m, ref_l, panel_max, new_m, scale_os, exp_os, sum_e;
        real min_scale_os, max_scale_os;
        int unsigned scale_updates;
        int unsigned sentinel_bad;

        fc0 = fault_count;
        // Fill the output region and its two guards with sentinels before the vector stores.
        for (m = 0; m < 258; m++)
          wr32(SM_OUT - 32'd4 + 4*m, 32'hFACE_0000 + 32'(m));
        wr32(SM_INIT, 32'hFF80_0000); // one -inf seed for the max reductions

        // Packed FP8 E4M3 operand blocks: one byte per element, N=8 columns/rows per K-step,
        // four K-steps per block, four blocks per panel. Each block is a 64-byte slot.
        for (p = 0; p < 3; p++) begin
          for (b = 0; b < 4; b++) begin
            for (s = 0; s < 4; s++) begin
              aw_word = 64'd0;
              bw_word = 64'd0;
              for (m = 0; m < 8; m++) begin
                aw_word[m*8 +: 8] = online_a_byte(int'(p), int'(b*4 + s), int'(m));
                bw_word[m*8 +: 8] = online_b_byte(int'(p), int'(b*4 + s), int'(m));
              end
              wr64_dma(DMA_A + p*256 + b*64 + s*8, aw_word);
              wr64_dma(DMA_B + p*256 + b*64 + s*8, bw_word);
            end
          end
          wr64_dma(DMA_DESC + p*64,      {32'd0, 32'(DMA_A + p*256)});
          wr64_dma(DMA_DESC + p*64 + 8,  {32'd0, 32'(DMA_B + p*256)});
          wr64_dma(DMA_DESC + p*64 + 16, {32'd64, 32'd64});
          // first_panel=0, tag=0, flags=0, format=MXF_FP8(3), k_last=0, k_steps=4, blocks=4
          desc_w = {8'd0, 8'd0, 8'd0, {5'd0, 3'(sxrv_mx_pkg::MXF_FP8)},
                    8'd0, 8'd4, 16'd4};
          wr64_dma(DMA_DESC + p*64 + 24, desc_w);
        end

        // Initial state: vid = 0..31, zero = 0, running max = -inf, sums and outputs = 0.
        vset_config(64'd32, 8'h10); // SEW32, LMUL1, vta=0, vma=0
        issue_word(enc_vop(6'h14, sxrv_pkg::F3_OPMVV, 5'd30, 5'd0, 5'd17),
                   64'd0, 64'd0, unused_os, lok_os); // vid.v v30
        issue_word(enc_vop(sxrv_pkg::F6_VSUB, sxrv_pkg::F3_OPIVV,
                           5'd31, 5'd30, 5'd30),
                   64'd0, 64'd0, unused_os, lok_os); // v31 = 0
        issue_word(enc_vldw(sxrv_pkg::WIDTH_32, 5'd1, 5'd10), 64'(SM_INIT),
                   64'd0, unused_os, lok_os);
        // vrgather's source and destination may not overlap: copy lane 0 through v2 first.
        issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVX, 5'd2, 5'd1, 5'd10),
                   64'd0, 64'd0, unused_os, lok_os); // broadcast lane 0 (-inf) to v2
        issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVX, 5'd1, 5'd2, 5'd10),
                   64'd0, 64'd0, unused_os, lok_os); // ... and into v1
        for (m = 3; m <= 8; m++)
          issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVX, 5'(m), 5'd1, 5'd10),
                     64'd0, 64'd0, unused_os, lok_os);
        for (m = 9; m <= 24; m++)
          issue_word(enc_vop(sxrv_pkg::F6_VSUB, sxrv_pkg::F3_OPIVV,
                             5'(m), 5'd31, 5'd31),
                     64'd0, 64'd0, unused_os, lok_os);

        aw_before = aw_n;
        ar_before = ar_n;
        prod0     = mx_prod_events;
        commits0  = dut.i_backend.mx_feed_commits;
        fedp0     = dut.i_backend.mxu_fedp_sink;
        overlap0  = dma_mxu_overlap_q;

        for (p = 0; p < 3; p++) begin
          // One independent matrix-stream descriptor and four K=4 FP8 consumer passes.
          vset_config(64'd8, 8'h10);
          issue_word(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, 3'd3, 1'b0),
                     64'd0, 64'd0, unused_os, lok_os);
          issue_word(enc_mxstart(3'd0, 5'd10), 64'(DMA_DESC + p*64),
                     64'd0, unused_os, lok_os);
          for (b = 0; b < 4; b++)
            issue_word(enc_mxvmmacc(3'd0, 5'd4, 3'd3, 1'b0, (b == 0),
                                    3'(sxrv_mx_pkg::MXF_FP8)),
                       64'd0, 64'd0, unused_os, lok_os);
          issue_word(enc_mxwait(3'd0, 5'd0), 64'd0, 64'd0, unused_os, lok_os);
          wait_stream_clean(40000);

          // Read the committed 8x8 FP32 accumulator as two 4x8 half-tiles.
          vset_config(64'd32, 8'h10);
          issue_word(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd25, 3'd3, 1'b0),
                     64'd0, 64'd0, unused_os, lok_os);
          issue_word(enc_bridge(sxrv_pkg::C1_VMREAD, 5'd26, 3'd3, 1'b1),
                     64'd0, 64'd0, unused_os, lok_os);

          // v0 = mask for this panel's eight output columns: (vid - 8p) <= 7.
          issue_word(enc_vop(sxrv_pkg::F6_VSUB, sxrv_pkg::F3_OPIVX,
                             5'd29, 5'd30, 5'd10), 64'(p*8),
                     64'd0, unused_os, lok_os);
          issue_word(enc_vop(6'h1C, sxrv_pkg::F3_OPIVI, 5'd0, 5'd29, 5'd7),
                     64'd0, 64'd0, unused_os, lok_os); // vmsleu.vi v0,v29,7

          for (m = 0; m < 8; m++) begin
            row_off = (m % 4) * 8;
            srcreg  = (m < 4) ? 25 : 26;
            maxreg  = 1 + m;
            sumreg  = 9 + m;
            outreg  = 17 + m;
            vset_config(64'd8, 8'h10);
            // Extract row m of this 4x8 half-tile into v27[0..7].
            issue_word(enc_vop(6'h0f, sxrv_pkg::F3_OPIVX,
                               5'd27, 5'(srcreg), 5'd10), 64'(row_off),
                       64'd0, unused_os, lok_os);
            if (p == 0) begin
              // First panel initializes the max and sum states (no -inf exponent).
              issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVX,
                                 5'd28, 5'(maxreg), 5'd10), 64'd0,
                         64'd0, unused_os, lok_os);
              issue_word(enc_vop(6'h07, sxrv_pkg::F3_OPFVV,
                                 5'(maxreg), 5'd27, 5'd28), 64'd0,
                         64'd0, unused_os, lok_os);
              issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVX,
                                 5'd29, 5'(maxreg), 5'd10), 64'd0,
                         64'd0, unused_os, lok_os);
              issue_word(enc_vop(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV,
                                 5'd27, 5'd27, 5'd29), 64'd0,
                         64'd0, unused_os, lok_os);
              issue_word(enc_vsfu(6'd0, 5'd27, 5'd27), 64'd0,
                         64'd0, unused_os, lok_os);
              issue_word(enc_vop(6'h03, sxrv_pkg::F3_OPFVV,
                                 5'(sumreg), 5'd27, 5'd31), 64'd0,
                         64'd0, unused_os, lok_os);
            end else begin
              // Running max update, rescale factor exp(old_m - new_m), and rescaling of the
              // accumulated panel outputs/sums before appending this panel's exponentials.
              // vrgather's destination must not alias its source, so old/new max use v28/v29.
              vset_config(64'd32, 8'h10);
              issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVX,
                                 5'd28, 5'(maxreg), 5'd10), 64'd0,
                         64'd0, unused_os, lok_os); // old max in all 32 lanes
              vset_config(64'd8, 8'h10);
              issue_word(enc_vop(6'h07, sxrv_pkg::F3_OPFVV,
                                 5'(maxreg), 5'd27, 5'd28), 64'd0,
                         64'd0, unused_os, lok_os);
              vset_config(64'd32, 8'h10);
              issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVX,
                                 5'd29, 5'(maxreg), 5'd10), 64'd0,
                         64'd0, unused_os, lok_os); // new max in all 32 lanes
              issue_word(enc_vop(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV,
                                 5'd28, 5'd28, 5'd29), 64'd0,
                         64'd0, unused_os, lok_os);
              issue_word(enc_vsfu(6'd0, 5'd28, 5'd28), 64'd0,
                         64'd0, unused_os, lok_os); // scale in all 32 lanes
              issue_word(enc_vop(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV,
                                 5'(outreg), 5'(outreg), 5'd28), 64'd0,
                         64'd0, unused_os, lok_os);
              issue_word(enc_vop(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV,
                                 5'd28, 5'(sumreg), 5'd28), 64'd0,
                         64'd0, unused_os, lok_os);
              vset_config(64'd8, 8'h10);
              issue_word(enc_vop(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV,
                                 5'd27, 5'd27, 5'd29), 64'd0,
                         64'd0, unused_os, lok_os);
              issue_word(enc_vsfu(6'd0, 5'd27, 5'd27), 64'd0,
                         64'd0, unused_os, lok_os);
              issue_word(enc_vop(6'h03, sxrv_pkg::F3_OPFVV,
                                 5'd29, 5'd27, 5'd31), 64'd0,
                         64'd0, unused_os, lok_os);
              issue_word(enc_vop(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV,
                                 5'(sumreg), 5'd28, 5'd29), 64'd0,
                         64'd0, unused_os, lok_os);
            end
            // Append the eight new exponentials into out[m]'s panel segment. vslideup moves
            // v27[0..7] to lanes 8p..8p+7 and the masked integer add copies only those lanes
            // (vma=0 preserves every earlier panel and leaves the rest untouched).
            vset_config(64'd32, 8'h10);
            issue_word(enc_vop(6'h0e, sxrv_pkg::F3_OPIVX,
                               5'd29, 5'd27, 5'd10), 64'(p*8),
                       64'd0, unused_os, lok_os);
            issue_word(enc_vop_masked(sxrv_pkg::F6_VADD,
                                      5'(outreg), 5'd29, 5'd31),
                       64'd0, 64'd0, unused_os, lok_os);
          end
        end

        commits_delta = dut.i_backend.mx_feed_commits - commits0;
        fedp_delta    = dut.i_backend.mxu_fedp_sink - fedp0;
        overlap_delta = dma_mxu_overlap_q - overlap0;
        check("online-softmax: three panels raised no fault", fault_count == fc0);
        check("online-softmax: vector memory had no intermediate reads or writes",
              (ar_n == ar_before) && (aw_n == aw_before));
        check("online-softmax: stream produced and fed 12 logical blocks",
              ((mx_prod_events - prod0) == 12) &&
              (commits_delta == 24) && (fedp_delta == 48));
        check("online-softmax: double-buffered stream overlapped DMA with MXU",
              overlap_delta > 0);

        // Divide every row's accumulated numerators by its final row sum in the VRF.
        vset_config(64'd32, 8'h10);
        for (m = 0; m < 8; m++) begin
          sumreg = 9 + m;
          outreg = 17 + m;
          issue_word(enc_vop(6'h0c, sxrv_pkg::F3_OPIVX,
                             5'd27, 5'(sumreg), 5'd10), 64'd0,
                     64'd0, unused_os, lok_os);
          issue_word(enc_vsfu(6'd3, 5'd27, 5'd27), 64'd0,
                     64'd0, unused_os, lok_os); // 1 / row sum
          issue_word(enc_vop(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV,
                             5'(outreg), 5'(outreg), 5'd27), 64'd0,
                     64'd0, unused_os, lok_os);
        end

        // The only vector stores in this test: eight rows of 24 final probabilities.
        vset_config(64'd24, 8'h10);
        for (m = 0; m < 8; m++)
          issue_word(enc_vstw(sxrv_pkg::WIDTH_32, 5'(17 + m), 5'd10),
                     64'(SM_OUT + m*128), 64'd0, unused_os, lok_os);

        // Reference: decode the exact same FP8 bytes, run the online recurrence in binary64
        // (max, exp rescale, running sum) across the three panels, then normalize.
        max_err_os = 0.0;
        max_mass_err_os = 0.0;
        min_scale_os = 1.0;
        max_scale_os = 1.0;
        scale_updates = 0;
        for (m = 0; m < 8; m++) begin
          ref_m = -1.0e30;
          ref_l = 0.0;
          for (c = 0; c < 24; c++) ref_out[c] = 0.0;
          for (p = 0; p < 3; p++) begin
            for (c = 0; c < 8; c++) begin
              ref_score[c] = 0.0;
              for (b = 0; b < 4; b++)
                for (s = 0; s < 4; s++) begin
                  kk = b*4 + s;
                  ref_score[c] = ref_score[c] +
                    fp8_to_real(online_a_byte(int'(p), int'(kk), int'(m))) *
                    fp8_to_real(online_b_byte(int'(p), int'(kk), int'(c)));
                end
            end
            panel_max = ref_score[0];
            for (c = 1; c < 8; c++)
              if (ref_score[c] > panel_max) panel_max = ref_score[c];
            new_m = (panel_max > ref_m) ? panel_max : ref_m;
            if (p == 0) begin
              scale_os = 0.0;
              ref_l = 0.0;
            end else begin
              scale_os = $exp(ref_m - new_m);
              if (scale_os < min_scale_os) min_scale_os = scale_os;
              if (scale_os > max_scale_os) max_scale_os = scale_os;
              if ((scale_os < 0.99) || (scale_os > 1.01)) scale_updates++;
              for (c = 0; c < 24; c++) ref_out[c] = ref_out[c] * scale_os;
              ref_l = ref_l * scale_os;
            end
            sum_e = 0.0;
            for (c = 0; c < 8; c++) begin
              exp_os = $exp(ref_score[c] - new_m);
              ref_out[p*8 + c] = exp_os;
              sum_e = sum_e + exp_os;
            end
            ref_l = ref_l + sum_e;
            ref_m = new_m;
          end
          mass_os = 0.0;
          for (c = 0; c < 24; c++) begin
            ref_y[m*24 + c] = ref_out[c] / ref_l;
            rd32(SM_OUT + m*128 + c*4, got32);
            yv_os = sxrv_pkg::sxrv_f32_to_real(got32);
            err_os = yv_os - ref_y[m*24 + c];
            if (err_os < 0.0) err_os = -err_os;
            if (err_os > max_err_os) max_err_os = err_os;
            mass_os = mass_os + yv_os;
          end
          err_os = mass_os - 1.0;
          if (err_os < 0.0) err_os = -err_os;
          if (err_os > max_mass_err_os) max_mass_err_os = err_os;
        end

        sentinel_bad = 0;
        rd32(SM_OUT - 32'd4, got32);
        if (got32 !== 32'hFACE_0000) sentinel_bad++;
        rd32(SM_OUT + 32'd1024, got32);
        if (got32 !== 32'hFACE_0101) sentinel_bad++;
        // Each row is stored into a 96-byte prefix of its 128-byte 64B-aligned slot; the
        // 32-byte padding between rows and the trailing guard must stay at their sentinels.
        for (m = 0; m < 8; m++)
          for (c = 24; c < 32; c++) begin
            rd32(SM_OUT + m*128 + c*4, got32);
            if (got32 !== (32'hFACE_0000 + 32'(m*32 + c + 1))) sentinel_bad++;
          end

        $display("  online softmax stream: max_abs_err=%0.3e max_mass_err=%0.3e scale=[%0.4f,%0.4f] updates=%0d panels_events=%0d dma_mxu_overlap=%0d",
                 max_err_os, max_mass_err_os, min_scale_os, max_scale_os,
                 scale_updates, mx_prod_events - prod0, overlap_delta);
        check("online-softmax: reference panels exercised nontrivial rescaling",
              (scale_updates > 0) && (min_scale_os < 0.95));
        check("online-softmax: 8x24 normalized output matches FP64 online reference",
              max_err_os < 2.0e-4);
        check("online-softmax: each of the eight output rows totals to one",
              max_mass_err_os < 1.0e-4);
        check("online-softmax: final stores touched only the 768-byte output region",
              sentinel_bad == 0);
        check("online-softmax: final vector stores reached memory",
              aw_n > aw_before);
      end

    end

    // ---- the randomized differential: a generated program against Spike ----------------
    if ($test$plusargs("rand")) run_random_diff();

    $display("---------------------------------------------");
    $display("checks=%0d errors=%0d (iterations=%0d, vlmax=%0d)", checks, errors, iter, VL_ELEMS);
    if (errors == 0) $display("PASS tb_sxrv_diff");
    else             $display("FAIL tb_sxrv_diff");
    $finish;
  end

  initial begin
    #10000000;
    $display("FAIL tb_sxrv_diff: timeout");
    $finish;
  end

endmodule
