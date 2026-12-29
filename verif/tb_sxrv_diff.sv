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

  sxrv_core #(
      .N_LANES   (SIM_LANES),
      .AXI_DATA_W(AXI_W),
      .AXI_ID_W  (AXI_ID),
      .VL_FROM_PORT(1'b0)
  ) dut (
      .clk_i             (clk),
      .rst_ni            (rst_n),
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
      // The DMA's port: this build has no DMA client, so the channel is tied idle. A `dma.2d`
      // started here would wait forever for an `arready` that nothing drives - which is honest, and
      // why the comment is here rather than a silent zero.
      .dma_arid_o        (),
      .dma_araddr_o      (),
      .dma_arlen_o       (),
      .dma_arsize_o      (),
      .dma_arburst_o     (),
      .dma_arvalid_o     (),
      .dma_arready_i     (1'b0),
      .dma_rid_i         ('0),
      .dma_rdata_i       ('0),
      .dma_rresp_i       (2'b00),
      .dma_rlast_i       (1'b0),
      .dma_rvalid_i      (1'b0),
      .dma_rready_o      (),
      .dma_awid_o        (),
      .dma_awaddr_o      (),
      .dma_awlen_o       (),
      .dma_awsize_o      (),
      .dma_awburst_o     (),
      .dma_awvalid_o     (),
      .dma_awready_i     (1'b0),
      .dma_wdata_o       (),
      .dma_wstrb_o       (),
      .dma_wlast_o       (),
      .dma_wvalid_o      (),
      .dma_wready_i      (1'b0),
      .dma_bid_i         ('0),
      .dma_bresp_i       (2'b00),
      .dma_bvalid_i      (1'b0),
      .dma_bready_o      (),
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
      .perf_stall_o      ()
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

  // ---------------------------------------------------------------------------
  // Memory access for the preload and the comparison: one byte at a time through the RAM's
  // inspection port, so nothing here can race the DUT.
  // ---------------------------------------------------------------------------
  // IEEE-754 binary64 bit pattern of a real. The vector datapath is FP64; feeding it integer
  // bit patterns is a type error the hardware cannot report.
  function automatic logic [63:0] dbl(input real value);
    return $realtobits(value);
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

  task automatic check(input string name, input bit cond);
    checks = checks + 1;
    if (cond) $display("ok   %s", name);
    else begin
      errors = errors + 1;
      $display("FAIL %s", name);
    end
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

  // ---------------------------------------------------------------------------
  // The golden array
  // ---------------------------------------------------------------------------
  logic [63:0] golden [0:N-1];
  // The SEW-32 program: five loop instructions and 150 words of answer, two elements each.
  localparam int unsigned W32_WORDS = N / 2;
  logic [31:0] loop32 [0:7];
  logic [63:0] golden32 [0:W32_WORDS-1];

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
    last_we    = 1'b0;
    n_words    = 0;

    repeat (6) @(posedge clk);
    rst_n = 1'b1;
    repeat (4) @(posedge clk);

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

    $display("---------------------------------------------");
    $display("checks=%0d errors=%0d (iterations=%0d, vlmax=%0d)", checks, errors, iter, VL_ELEMS);
    if (errors == 0) $display("PASS tb_sxrv_diff");
    else             $display("FAIL tb_sxrv_diff");
    $finish;
  end

  initial begin
    #4000000;
    $display("FAIL tb_sxrv_diff: timeout");
    $finish;
  end

endmodule
