// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Directed testbench for the FP8 conversion instruction group:
//   vcvtw (FP8 -> f16 / bf16 / f32) and vcvtn (f32 / f16 / bf16 -> FP8)
// through the real core: sequencer, VFU conversion engine, SFU validation,
// lane VRF ports and the AXI memory path.
//
// Raw vector contents are loaded and stored with vle64.v / vse64.v at SEW 64,
// so every granule is observed as its exact flat byte stream (little-endian
// within each 64-bit granule), which is the layout contract under test.

`ifndef TB_SXRV_FP8CVT_SV
`define TB_SXRV_FP8CVT_SV

module tb_sxrv_fp8cvt;

  import sxrv_sfu_pkg::*;

  localparam int unsigned L4     = 4;
  localparam int unsigned ELEMS  = sxrv_pkg::ELEMS_PER_LANE;   // 32
  localparam int unsigned NG     = L4 * ELEMS;                 // 128 granules
  localparam int unsigned AXI_W  = 512;
  localparam int unsigned AXI_ID = 4;
  localparam int unsigned MAXB   = 2048;

  localparam logic [31:0] OPC_LOAD_FP  = 32'h07;
  localparam logic [31:0] OPC_STORE_FP = 32'h27;

  // ---------------------------------------------------------------------------------
  // Clock / reset / bookkeeping
  // ---------------------------------------------------------------------------------
  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #1 clk = ~clk;

  int unsigned cyc = 0;
  always_ff @(posedge clk) if (rst_n) cyc <= cyc + 1;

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

  // ---------------------------------------------------------------------------------
  // DUT: real core, 4 lanes x 32 granules (1024 bytes per register)
  // ---------------------------------------------------------------------------------
  logic        i_valid, i_ready, i_accept;
  logic [31:0] i_instr;
  logic [7:0]  i_id;
  logic [63:0] i_rs1, i_vl, i_vtype;

  logic        r_valid;
  logic [7:0]  r_id;
  logic [63:0] r_data;
  logic [4:0]  r_rd;
  logic        r_we;

  logic        f_valid;
  logic [7:0]  f_id;
  logic [63:0] f_tval;
  logic [3:0]  f_cause;
  logic [15:0] f_vstart;

  logic        busy, empty, barrier;
  logic [4:0]  viq_count;
  logic [7:0]  free_pr;
  logic        fflags_clear = 1'b0;
  logic [4:0]  fflags;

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

  // DMA port tied idle
  logic              dma_arready, dma_rvalid, dma_awready, dma_wready, dma_bvalid, dma_bready;
  logic [AXI_ID-1:0] dma_rid, dma_bid;
  logic [1:0]        dma_rresp, dma_bresp;
  logic [AXI_W-1:0]  dma_rdata, dma_wdata;
  logic [AXI_W/8-1:0] dma_wstrb;
  logic              dma_rlast, dma_wlast;
  logic [sxrv_pkg::DMA_TAGS-1:0] dma_done, dma_fault;
  assign dma_arready = 1'b0;
  assign dma_rvalid  = 1'b0;
  assign dma_rid     = '0;
  assign dma_rresp   = 2'b00;
  assign dma_rdata   = '0;
  assign dma_rlast   = 1'b0;
  assign dma_awready = 1'b0;
  assign dma_wready  = 1'b0;
  assign dma_bid     = '0;
  assign dma_bresp   = 2'b00;
  assign dma_bvalid  = 1'b0;
  assign dma_bready  = 1'b0;
  assign dma_wdata   = '0;
  assign dma_wstrb   = '0;
  assign dma_wlast   = 1'b0;

  sxrv_core #(
      .N_LANES    (L4),
      .ELEMS      (ELEMS),
      .AXI_DATA_W (AXI_W),
      .AXI_ID_W   (AXI_ID),
      .SFU_MODE   (sxrv_sfu_pkg::SFU_IMPL_PWL)
  ) dut (
      .clk_i            (clk),
      .rst_ni           (rst_n),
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
      .issue_valid_i    (i_valid),
      .issue_ready_o    (i_ready),
      .issue_instr_i    (i_instr),
      .issue_id_i       (i_id),
      .issue_accept_o   (i_accept),
      .issue_rs1_i      (i_rs1),
      .issue_rs2_i      (64'd0),
      .vl_i             (i_vl),
      .vtype_i          (i_vtype),
      .vstart_i         (16'd0),
      .kill_valid_i     (1'b0),
      .kill_id_i        (8'h0),
      .flush_i          (1'b0),
      .result_valid_o   (r_valid),
      .result_ready_i   (1'b1),
      .result_id_o      (r_id),
      .result_data_o    (r_data),
      .result_rd_o      (r_rd),
      .result_we_o      (r_we),
      .fault_valid_o    (f_valid),
      .fault_id_o       (f_id),
      .fault_tval_o     (f_tval),
      .fault_cause_o    (f_cause),
      .fault_vstart_o   (f_vstart),
      .axi_arid_o       (arid),
      .axi_araddr_o     (araddr),
      .axi_arlen_o      (arlen),
      .axi_arsize_o     (arsize),
      .axi_arburst_o    (arburst),
      .axi_arvalid_o    (arvalid),
      .axi_arready_i    (arready),
      .axi_rid_i        (rid),
      .axi_rdata_i      (rdata),
      .axi_rresp_i      (rresp),
      .axi_rlast_i      (rlast),
      .axi_rvalid_i     (rvalid),
      .axi_rready_o     (rready),
      .axi_awid_o       (awid),
      .axi_awaddr_o     (awaddr),
      .axi_awlen_o      (awlen),
      .axi_awsize_o     (awsize),
      .axi_awburst_o    (awburst),
      .axi_awvalid_o    (awvalid),
      .axi_awready_i    (awready),
      .axi_wdata_o      (wdata),
      .axi_wstrb_o      (wstrb),
      .axi_wlast_o      (wlast),
      .axi_wvalid_o     (wvalid),
      .axi_wready_i     (wready),
      .axi_bid_i        (bid),
      .axi_bresp_i      (bresp),
      .axi_bvalid_i     (bvalid),
      .axi_bready_o     (bready),
      .dma_arid_o       (),
      .dma_araddr_o     (),
      .dma_arlen_o      (),
      .dma_arsize_o     (),
      .dma_arburst_o    (),
      .dma_arvalid_o    (),
      .dma_arready_i    (dma_arready),
      .dma_rid_i        (dma_rid),
      .dma_rdata_i      (dma_rdata),
      .dma_rresp_i      (dma_rresp),
      .dma_rlast_i      (dma_rlast),
      .dma_rvalid_i     (dma_rvalid),
      .dma_rready_o     (),
      .dma_awid_o       (),
      .dma_awaddr_o     (),
      .dma_awlen_o      (),
      .dma_awsize_o     (),
      .dma_awburst_o    (),
      .dma_awvalid_o    (),
      .dma_awready_i    (dma_awready),
      .dma_wdata_o      (dma_wdata),
      .dma_wstrb_o      (dma_wstrb),
      .dma_wlast_o      (dma_wlast),
      .dma_wvalid_o     (),
      .dma_wready_i     (dma_wready),
      .dma_bid_i        (dma_bid),
      .dma_bresp_i      (dma_bresp),
      .dma_bvalid_i     (dma_bvalid),
      .dma_bready_o     (dma_bready),
      .dma_done_o       (dma_done),
      .dma_fault_o      (dma_fault),
      .busy_o           (busy),
      .frm_i            (3'b000),
      .fflags_o         (fflags),
      .fflags_clear_i   (fflags_clear),
      .vxrm_i           (2'b00),
      .vxsat_o          (),
      .vxsat_clear_i    (1'b0),
      .empty_o          (empty),
      .viq_count_o      (viq_count),
      .free_pr_o        (free_pr),
      .barrier_o        (barrier),
      .perf_fence_stall_o(),
      .perf_accept_o    (),
      .perf_dispatch_o  (),
      .perf_dual_o      (),
      .perf_elem_o      (),
      .perf_compute_o   (),
      .perf_stall_o     (),
      .perf_bridge_busy_o       (),
      .perf_bridge_fill_stall_o (),
      .perf_bridge_drain_stall_o(),
      .perf_bridge_copy_cycles_o(),
      .perf_bridge_lsu_conflict_o(),
      .perf_bridge_bytes_o      (),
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

  // ---------------------------------------------------------------------------------
  // AXI RAM with a byte preload/inspection port
  // ---------------------------------------------------------------------------------
  logic        ram_we;
  logic [31:0] ram_addr;
  logic [7:0]  ram_wdata, ram_rdata;

  sxrv_axi_ram #(
      .DATA_W    (AXI_W),
      .ID_W      (AXI_ID),
      .LATENCY   (4),
      .MEM_BYTES (1 << 20),
      .BASE_ADDR (32'h0),
      .ADDR_W    (32)
  ) i_ram (
      .clk_i    (clk),
      .rst_ni   (rst_n),
      .arid_i   (arid),
      .araddr_i (araddr),
      .arlen_i  (arlen),
      .arsize_i (arsize),
      .arburst_i(arburst),
      .arvalid_i(arvalid),
      .arready_o(arready),
      .rid_o    (rid),
      .rdata_o  (rdata),
      .rresp_o  (rresp),
      .rlast_o  (rlast),
      .rvalid_o (rvalid),
      .rready_i (rready),
      .awid_i   (awid),
      .awaddr_i (awaddr),
      .awlen_i  (awlen),
      .awsize_i (awsize),
      .awburst_i(awburst),
      .awvalid_i(awvalid),
      .awready_o(awready),
      .wdata_i  (wdata),
      .wstrb_i  (wstrb),
      .wlast_i  (wlast),
      .wvalid_i (wvalid),
      .wready_o (wready),
      .bid_o    (bid),
      .bresp_o  (bresp),
      .bvalid_o (bvalid),
      .bready_i (bready),
      .tb_we_i  (ram_we),
      .tb_addr_i(ram_addr),
      .tb_data_i(ram_wdata),
      .tb_rdata_o(ram_rdata)
  );

  // ---------------------------------------------------------------------------------
  // Fault and flag monitors
  // ---------------------------------------------------------------------------------
  int unsigned fault_cnt = 0;
  logic [63:0] last_fault_tval = '0;
  logic [3:0]  last_fault_cause = '0;
  logic [7:0]  last_fault_id = '0;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fault_cnt        <= 0;
      last_fault_tval  <= '0;
      last_fault_cause <= '0;
      last_fault_id    <= '0;
    end else if (f_valid) begin
      fault_cnt        <= fault_cnt + 1;
      last_fault_tval  <= f_tval;
      last_fault_cause <= f_cause;
      last_fault_id    <= f_id;
    end
  end

  // ---------------------------------------------------------------------------------
  // Memory helpers
  // ---------------------------------------------------------------------------------
  logic [7:0] src_bytes [0:MAXB-1];
  logic [7:0] exp_bytes [0:MAXB-1];
  int unsigned mem_top = 32'h1000;

  task automatic alloc_region(input int unsigned nbytes, output logic [31:0] base);
    begin
      base = 32'(mem_top);
      mem_top = mem_top + ((nbytes + 63) & ~32'h3F) + 64;
      if (mem_top >= (1 << 20)) begin
        $display("FAIL bench memory overflow");
        errors++;
      end
    end
  endtask

  task automatic clear_src();
    for (int unsigned k = 0; k < MAXB; k++) src_bytes[k] = 8'h00;
  endtask

  task automatic clear_exp();
    for (int unsigned k = 0; k < MAXB; k++) exp_bytes[k] = 8'h00;
  endtask

  task automatic poke_src(input logic [31:0] addr, input int unsigned n);
    for (int unsigned k = 0; k < n; k++) begin
      @(negedge clk);
      ram_we    = 1'b1;
      ram_addr  = addr + k;
      ram_wdata = src_bytes[k];
    end
    @(negedge clk);
    ram_we = 1'b0;
  endtask

  task automatic check_exp(input string name, input logic [31:0] addr, input int unsigned n);
    int unsigned bad = 0;
    logic [7:0] got;
    for (int unsigned k = 0; k < n; k++) begin
      @(negedge clk);
      ram_addr = addr + k;
      #1;
      got = ram_rdata;
      if (got !== exp_bytes[k]) begin
        bad++;
        if (bad <= 8)
          $display("  %0s byte %0d got %02h want %02h", name, k, got, exp_bytes[k]);
      end
    end
    check(name, bad == 0);
  endtask

  function automatic logic [7:0] peek_byte_now(input logic [31:0] addr);
    // Only meaningful after ram_addr has been presented; kept for one-off checks.
    return ram_rdata;
  endfunction

  task automatic peek_byte(input logic [31:0] addr, output logic [7:0] data);
    begin
      @(negedge clk);
      ram_addr = addr;
      #1;
      data = ram_rdata;
    end
  endtask

  task automatic put_src32(input int unsigned idx, input logic [31:0] v);
    begin
      src_bytes[idx*4 + 0] = v[7:0];
      src_bytes[idx*4 + 1] = v[15:8];
      src_bytes[idx*4 + 2] = v[23:16];
      src_bytes[idx*4 + 3] = v[31:24];
    end
  endtask

  task automatic put_src16(input int unsigned idx, input logic [15:0] v);
    begin
      src_bytes[idx*2 + 0] = v[7:0];
      src_bytes[idx*2 + 1] = v[15:8];
    end
  endtask

  // ---------------------------------------------------------------------------------
  // Instruction encoders
  // ---------------------------------------------------------------------------------
  function automatic logic [63:0] vt(input int unsigned sew, input bit vta, input bit e5);
    logic [2:0] vsew;
    begin
      vsew = (sew == 8) ? 3'b000 : (sew == 16) ? 3'b001 :
             (sew == 32) ? 3'b010 : 3'b011;
      return 64'((32'(vsew) << 3) | (32'(vta) << 6) | (32'(e5) << 8));
    end
  endfunction

  // FP8 conversion group encodings are custom-2 (0x5B), funct3 = C2_FP8CVT,
  // with the conversion sub-op in bits [31:26]. Nothing here lives in OP-V.
  function automatic logic [31:0] enc_cvt(input logic [5:0] sub, input logic vm,
                                           input logic [4:0] vd, input logic [4:0] vs2,
                                           input logic [4:0] vs1 = 5'd0);
    return {sub, vm, vs2, vs1, sxrv_pkg::C2_FP8CVT, vd, sxrv_pkg::OPC_CUSTOM2};
  endfunction

  function automatic logic [31:0] enc_vld64(input logic [4:0] vd, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_64, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  function automatic logic [31:0] enc_vst64(input logic [4:0] vs3, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_64, vs3, sxrv_pkg::OPC_STORE_FP};
  endfunction

  // ---------------------------------------------------------------------------------
  // Issue / wait
  // ---------------------------------------------------------------------------------
  logic [7:0] next_id = 8'd1;
  int unsigned wait_timeout = 0;

  task automatic issue(input logic [31:0] instr, input logic [63:0] rs1,
                       input logic [63:0] vl, input logic [63:0] vtype);
    int unsigned n;
    begin
      @(negedge clk);
      i_valid = 1'b1;
      i_instr = instr;
      i_id    = next_id;
      next_id = next_id + 8'd1;
      i_rs1   = rs1;
      i_vl    = vl;
      i_vtype = vtype;
      n = 0;
      do begin
        @(negedge clk);
        n++;
      end while (!(i_accept && i_ready) && n < 200);
      if (n >= 200) begin
        errors++;
        $display("FAIL issue timeout instr=%h", instr);
      end
      i_valid = 1'b0;
      i_vtype = 64'h0;
      @(negedge clk);
    end
  endtask

  task automatic wait_idle(input int unsigned limit = 200000);
    int unsigned n = 0;
    begin
      while ((!empty || busy) && n < limit) begin
        @(negedge clk);
        n++;
      end
      if (n >= limit) begin
        errors++;
        $display("FAIL wait_idle timeout after %0d cycles (empty=%b busy=%b)", limit, empty, busy);
      end
      repeat (2) @(negedge clk);
      wait_timeout = n;
    end
  endtask

  task automatic clear_flags();
    begin
      @(negedge clk);
      fflags_clear = 1'b1;
      @(negedge clk);
      fflags_clear = 1'b0;
      @(negedge clk);
    end
  endtask

  task automatic raw_load(input logic [4:0] vd, input logic [31:0] addr,
                          input int unsigned ngran);
    begin
      issue(enc_vld64(vd, 5'd0), 64'(addr), 64'(ngran), vt(64, 1'b1, 1'b0));
      wait_idle();
    end
  endtask

  task automatic raw_store(input logic [4:0] vs3, input logic [31:0] addr,
                           input int unsigned ngran);
    begin
      issue(enc_vst64(vs3, 5'd0), 64'(addr), 64'(ngran), vt(64, 1'b0, 1'b0));
      wait_idle();
    end
  endtask

  // ---------------------------------------------------------------------------------
  // Golden model helpers
  // ---------------------------------------------------------------------------------
  // binary32 multiply in double (exact for binary32 operands: 24+24 <= 53 bits)
  // then round to binary32 with the package's validated helper.
  function automatic logic [31:0] scale_f32(input logic [31:0] x, input logic [31:0] s);
    real rx, rs;
    begin
      rx = sxrv_pkg::sxrv_f32_to_real(x);
      rs = sxrv_pkg::sxrv_f32_to_real(s);
      return sxrv_pkg::sxrv_real_to_f32(rx * rs);
    end
  endfunction

  function automatic logic [15:0] gold_widen16(input logic [7:0] b, input bit e5, input bit bf);
    return bf ? sxrv_pkg::sxrv_fp8_to_bf16(b, e5)
              : sxrv_pkg::sxrv_fp8_to_f16(b, e5);
  endfunction

  function automatic logic [31:0] gold_f16_expand(input logic [15:0] h);
    return sxrv_pkg::sxrv_f16_expand_f32(h);
  endfunction

  function automatic logic [31:0] gold_bf16_expand(input logic [15:0] h);
    return sxrv_pkg::sxrv_bf16_expand_f32(h);
  endfunction

  // ---------------------------------------------------------------------------------
  // Test body
  // ---------------------------------------------------------------------------------
  initial begin : main
    logic [31:0] src_a, dst_a, aux_a;
    logic [7:0]  gotb;
    logic [9:0]  g10;
    logic [31:0] gf32;
    logic [5:0]  f6;
    int unsigned byte_n, gran_n;
    int unsigned fc0;
    int unsigned expected_flags;

    rst_n = 1'b0;
    i_valid = 1'b0; i_instr = '0; i_id = '0; i_rs1 = '0; i_vl = '0; i_vtype = '0;
    ram_we = 1'b0; ram_addr = '0; ram_wdata = '0;
    repeat (4) @(posedge clk);
    @(negedge clk);
    rst_n = 1'b1;
    repeat (3) @(negedge clk);

    $display("tb_sxrv_fp8cvt: FP8 conversion group");

    // =================================================================================
    // A. Widening: exhaustive over all 256 FP8 byte patterns, both variants,
    //    all three output formats.  Also a few hand-computed spot values.
    // =================================================================================
    begin : widen_exhaustive
      for (int unsigned v = 0; v < 2; v++) begin : vblk
        bit e5;
        e5 = bit'(v);
        for (int unsigned o = 0; o < 3; o++) begin : op
          logic [5:0] fo;
          int unsigned wout;
          string oname;
          bit is_bf;
          case (o)
            0: begin fo = sxrv_pkg::F6_VF8CVTW_F16; wout = 2; oname = "f16"; is_bf = 1'b0; end
            1: begin fo = sxrv_pkg::F6_VF8CVTW_BF16; wout = 2; oname = "bf16"; is_bf = 1'b1; end
            default: begin fo = sxrv_pkg::F6_VF8CVTW_F32; wout = 4; oname = "f32"; is_bf = 1'b0; end
          endcase
          for (int unsigned i = 0; i < 256; i++) src_bytes[i] = 8'(i);
          for (int unsigned i = 0; i < 256; i++) begin
            if (wout == 2) begin
              logic [15:0] g16;
              g16 = gold_widen16(8'(i), e5, is_bf);
              exp_bytes[i*2 + 0] = g16[7:0];
              exp_bytes[i*2 + 1] = g16[15:8];
            end else begin
              logic [31:0] g32;
              g32 = sxrv_pkg::sxrv_fp8_to_f32(8'(i), e5);
              exp_bytes[i*4 + 0] = g32[7:0];
              exp_bytes[i*4 + 1] = g32[15:8];
              exp_bytes[i*4 + 2] = g32[23:16];
              exp_bytes[i*4 + 3] = g32[31:24];
            end
          end
          byte_n = 256 * wout;
          gran_n = byte_n / 8;
          alloc_region(256, src_a);
          alloc_region(byte_n, dst_a);
          poke_src(src_a, 256);
          raw_load(5'd1, src_a, 32);
          clear_flags();
          issue(enc_cvt(fo, 1'b1, 5'd2, 5'd1), 64'd0, 64'd256, vt(wout*8, 1'b1, e5));
          wait_idle();
          check($sformatf("A widen %0s %0s no fault", oname, e5 ? "e5m2" : "e4m3"),
                fault_cnt == 0);
          check($sformatf("A widen %0s %0s no flags", oname, e5 ? "e5m2" : "e4m3"),
                fflags == 5'd0);
          raw_store(5'd2, dst_a, gran_n);
          check_exp($sformatf("A widen %0s %0s all 256 bytes exact", oname,
                              e5 ? "e5m2" : "e4m3"), dst_a, byte_n);
          // Hand-computed spot values (index 0x38 = 1.0 in E4M3, 0x3C = 1.0 in E5M2).
          if (!e5 && !is_bf && (o == 0)) begin
            // E4M3 0x38 -> binary16 1.0 (0x3C00)
            peek_byte(dst_a + 32'h38*2,     gotb);
            check("A spot E4M3 0x38 -> f16 0x3C00 low byte", gotb == 8'h00);
            peek_byte(dst_a + 32'h38*2 + 1, gotb);
            check("A spot E4M3 0x38 -> f16 0x3C00 high byte", gotb == 8'h3C);
          end
          if (e5 && (o == 2)) begin
            // E5M2 0x3C = 1.0 -> f32 0x3F800000; 0x7C = +inf -> 0x7F800000
            peek_byte(dst_a + 32'h3C*4 + 3, gotb);
            check("A spot E5M2 0x3C -> f32 0x3F800000", gotb == 8'h3F);
            peek_byte(dst_a + 32'h7C*4 + 2, gotb);
            check("A spot E5M2 0x7C -> f32 inf exp", gotb == 8'h80);
            // E5M2 0x7E = NaN -> canonical f32 qNaN 0x7FC00000
            peek_byte(dst_a + 32'h7E*4 + 2, gotb);
            check("A spot E5M2 0x7E -> f32 qNaN mantissa", gotb == 8'hC0);
            // E5M2 0x3C negated 0xBC = -1.0 -> 0xBF800000
            peek_byte(dst_a + 32'hBC*4 + 3, gotb);
            check("A spot E5M2 0xBC -> f32 -1.0", gotb == 8'hBF);
          end
        end
      end
    end

    // =================================================================================
    // B. Narrowing: f32/f16/bf16 inputs, both variants, inv_scale 1.0 and 0.5,
    //    golden per-element {nv,nx} ORed into fflags, plus hand spot values.
    // =================================================================================
    begin : narrow_f32
      // Input f32 cases: zeros, +-1, ties, huge, inf, NaN, fp8 subnormals, etc.
      localparam int unsigned NF = 26;
      logic [31:0] cases [0:NF-1];
      int unsigned invs [0:1];
      invs[0] = 32'h3F800000;  // 1.0
      invs[1] = 32'h3F000000;  // 0.5
      cases[0]  = 32'h00000000; cases[1]  = 32'h80000000; // +-0
      cases[2]  = 32'h3F800000; cases[3]  = 32'hBF800000; // +-1
      cases[4]  = 32'h3F880000; cases[5]  = 32'h3F980000; // E4M3 RNE ties
      cases[6]  = 32'h3F900000; cases[7]  = 32'h3FB00000; // E5M2 RNE ties
      cases[8]  = 32'h7F000000; cases[9]  = 32'hFF000000; // huge -> saturate
      cases[10] = 32'h7F800000; cases[11] = 32'hFF800000; // +-inf
      cases[12] = 32'h7FC00000; cases[13] = 32'hFFA00000; // NaNs
      cases[14] = 32'h3B000000; cases[15] = 32'hBB000000; // 2^-9 (E4M3 subnormal)
      cases[16] = 32'h37800000; cases[17] = 32'hB7800000; // 2^-16 (E5M2 subnormal)
      cases[18] = 32'h3E000000; cases[19] = 32'h41200000; // 0.125, 10.0
      cases[20] = 32'hC1200000; cases[21] = 32'h44000000; // -10, 512
      cases[22] = 32'hC4000000; cases[23] = 32'h3F400000; // -512, 0.75
      cases[24] = 32'h3FC00000; cases[25] = 32'h40400000; // 1.5, 3.0
      for (int unsigned e5i = 0; e5i < 2; e5i++) begin : vblk
        bit e5;
        e5 = bit'(e5i);
        for (int unsigned si = 0; si < 2; si++) begin : scale
          logic [31:0] invs_v;
          invs_v = invs[si];
          clear_src();
          clear_exp();
          for (int unsigned i = 0; i < NF; i++) put_src32(i, cases[i]);
          expected_flags = 0;
          for (int unsigned i = 0; i < NF; i++) begin
            gf32 = scale_f32(cases[i], invs_v);
            g10  = sxrv_pkg::sxrv_f32_to_fp8(gf32, e5);
            exp_bytes[i] = g10[7:0];
            if (g10[9]) expected_flags |= 32'h10;
            if (g10[8]) expected_flags |= 32'h01;
          end
          // inactive bytes to the rest of the last output granule are zero
          byte_n = ((NF + 7) / 8) * 8; // 32
          gran_n = byte_n / 8;
          alloc_region(NF*4, src_a);
          alloc_region(byte_n, dst_a);
          poke_src(src_a, NF*4);
          raw_load(5'd1, src_a, (NF*4 + 7)/8);
          clear_flags();
          issue(enc_cvt(sxrv_pkg::F6_VF8CVTN_F32, 1'b1, 5'd2, 5'd1), 64'(invs_v), 64'(NF),
                vt(32, 1'b1, e5));
          wait_idle();
          check($sformatf("B narrow f32 %s inv=%s no fault",
                          e5 ? "e5m2" : "e4m3", si ? "0.5" : "1.0"),
                fault_cnt == 0);
          check($sformatf("B narrow f32 %s inv=%s flags=%h want %h",
                          e5 ? "e5m2" : "e4m3", si ? "0.5" : "1.0",
                          fflags, 5'(expected_flags)),
                fflags == 5'(expected_flags));
          raw_store(5'd2, dst_a, gran_n);
          check_exp($sformatf("B narrow f32 %s inv=%s exact",
                              e5 ? "e5m2" : "e4m3", si ? "0.5" : "1.0"),
                    dst_a, byte_n);
          // Hand-computed single-value spot checks on the inv=1.0 vector.
          if (si == 0) begin
            // index 2: 1.0 -> E4M3 0x38 / E5M2 0x3C
            peek_byte(dst_a + 2, gotb);
            check($sformatf("B spot f32 1.0 -> %s", e5 ? "0x3C" : "0x38"),
                  gotb == (e5 ? 8'h3C : 8'h38));
            // index 10: +inf -> max finite (E4M3 0x7E, E5M2 0x7B)
            peek_byte(dst_a + 10, gotb);
            check($sformatf("B spot f32 +inf -> %s", e5 ? "0x7B" : "0x7E"),
                  gotb == (e5 ? 8'h7B : 8'h7E));
            // index 12: NaN -> canonical qNaN (E4M3 0x7F, E5M2 0x7E)
            peek_byte(dst_a + 12, gotb);
            check($sformatf("B spot f32 NaN -> %s", e5 ? "0x7E" : "0x7F"),
                  gotb == (e5 ? 8'h7E : 8'h7F));
            if (!e5) begin
              // index 14: 2^-9 -> smallest E4M3 subnormal 0x01
              peek_byte(dst_a + 14, gotb);
              check("B spot f32 2^-9 -> E4M3 subnormal 0x01", gotb == 8'h01);
            end else begin
              // index 16: 2^-16 -> smallest E5M2 subnormal 0x01
              peek_byte(dst_a + 16, gotb);
              check("B spot f32 2^-16 -> E5M2 subnormal 0x01", gotb == 8'h01);
            end
          end
        end
      end

      // Isolated flags: NaN alone -> NV; saturation alone -> NX; exact -> none.
      for (int unsigned e5i = 0; e5i < 2; e5i++) begin : flag_iso
        bit e5;
        e5 = bit'(e5i);
        alloc_region(8, src_a);
        alloc_region(8, dst_a);
        clear_src(); clear_exp();
        src_bytes[0]=8'h00; src_bytes[1]=8'h00; src_bytes[2]=8'hC0; src_bytes[3]=8'h7F;
        src_bytes[4]=8'h7F; src_bytes[5]=8'h00; src_bytes[6]=8'h00; src_bytes[7]=8'h00;
        poke_src(src_a, 4);
        raw_load(5'd1, src_a, 1);
        clear_flags();
        issue(enc_cvt(sxrv_pkg::F6_VF8CVTN_F32, 1'b1, 5'd2, 5'd1), 64'h3F800000, 64'd1, vt(32, 1'b1, e5));
        wait_idle();
        check($sformatf("B flags NaN-only %s is NV (0x10)",
                        e5 ? "e5m2" : "e4m3"), fflags == 5'h10);
        // now huge saturation
        clear_src();
        src_bytes[0]=8'h00; src_bytes[1]=8'h00; src_bytes[2]=8'h00; src_bytes[3]=8'h7F;
        src_bytes[4]=8'h00; src_bytes[5]=8'h00; src_bytes[6]=8'h00; src_bytes[7]=8'h00;
        poke_src(src_a, 4);
        raw_load(5'd1, src_a, 1);
        clear_flags();
        issue(enc_cvt(sxrv_pkg::F6_VF8CVTN_F32, 1'b1, 5'd2, 5'd1), 64'h3F800000, 64'd1, vt(32, 1'b1, e5));
        wait_idle();
        check($sformatf("B flags saturation-only %s is NX (0x01)",
                        e5 ? "e5m2" : "e4m3"), fflags == 5'h01);
        // exact 1.0
        clear_src();
        src_bytes[0]=8'h00; src_bytes[1]=8'h00; src_bytes[2]=8'h80; src_bytes[3]=8'h3F;
        src_bytes[4]=8'h00; src_bytes[5]=8'h00; src_bytes[6]=8'h00; src_bytes[7]=8'h00;
        poke_src(src_a, 4);
        raw_load(5'd1, src_a, 1);
        clear_flags();
        issue(enc_cvt(sxrv_pkg::F6_VF8CVTN_F32, 1'b1, 5'd2, 5'd1), 64'h3F800000, 64'd1, vt(32, 1'b1, e5));
        wait_idle();
        check($sformatf("B flags exact %s is 0",
                        e5 ? "e5m2" : "e4m3"), fflags == 5'h00);
      end
    end

    // Narrow from f16 and bf16 inputs
    begin : narrow_16
      localparam int unsigned NH = 22;
      logic [15:0] hcases [0:NH-1];
      // binary16 cases: +-0, +-1, max, inf, nan, subnormals, mid values
      hcases[0]  = 16'h0000; hcases[1]  = 16'h8000;
      hcases[2]  = 16'h3C00; hcases[3]  = 16'hBC00;
      hcases[4]  = 16'h7BFF; hcases[5]  = 16'hFBFF;
      hcases[6]  = 16'h7C00; hcases[7]  = 16'hFC00;
      hcases[8]  = 16'h7E00; hcases[9]  = 16'hFE00;
      hcases[10] = 16'h0400; hcases[11] = 16'h8400;
      hcases[12] = 16'h0001; hcases[13] = 16'h8001;
      hcases[14] = 16'h3800; hcases[15] = 16'hB800;
      hcases[16] = 16'h4000; hcases[17] = 16'hC000;
      hcases[18] = 16'h4090; hcases[19] = 16'hC090;
      hcases[20] = 16'h5100; hcases[21] = 16'hD100;
      for (int unsigned e5i = 0; e5i < 2; e5i++) begin : var16
        bit e5;
        e5 = bit'(e5i);
        for (int unsigned si = 0; si < 2; si++) begin : scale16
          logic [31:0] invs_v;
          invs_v = (si == 0) ? 32'h3F800000 : 32'h3F000000;
          clear_src(); clear_exp();
          for (int unsigned i = 0; i < NH; i++) put_src16(i, hcases[i]);
          expected_flags = 0;
          for (int unsigned i = 0; i < NH; i++) begin
            gf32 = gold_f16_expand(hcases[i]);
            gf32 = scale_f32(gf32, invs_v);
            g10  = sxrv_pkg::sxrv_f32_to_fp8(gf32, e5);
            exp_bytes[i] = g10[7:0];
            if (g10[9]) expected_flags |= 32'h10;
            if (g10[8]) expected_flags |= 32'h01;
          end
          byte_n = ((NH + 7)/8)*8; // 24
          gran_n = byte_n / 8;
          alloc_region(NH*2, src_a);
          alloc_region(byte_n, dst_a);
          poke_src(src_a, NH*2);
          raw_load(5'd1, src_a, (NH*2 + 7)/8);
          clear_flags();
          issue(enc_cvt(sxrv_pkg::F6_VF8CVTN_F16, 1'b1, 5'd2, 5'd1), 64'(invs_v), 64'(NH),
                vt(16, 1'b1, e5));
          wait_idle();
          check($sformatf("B narrow f16 %s inv=%s no fault",
                          e5 ? "e5m2" : "e4m3", si ? "0.5" : "1.0"),
                fault_cnt == 0);
          check($sformatf("B narrow f16 %s inv=%s flags=%h want %h",
                          e5 ? "e5m2" : "e4m3", si ? "0.5" : "1.0",
                          fflags, 5'(expected_flags)),
                fflags == 5'(expected_flags));
          raw_store(5'd2, dst_a, gran_n);
          check_exp($sformatf("B narrow f16 %s inv=%s exact",
                              e5 ? "e5m2" : "e4m3", si ? "0.5" : "1.0"),
                    dst_a, byte_n);
        end
      end

      // BF16 cases
      begin : bf16
        logic [15:0] bcases [0:NH-1];
        bcases[0]  = 16'h0000; bcases[1]  = 16'h8000;
        bcases[2]  = 16'h3F80; bcases[3]  = 16'hBF80;
        bcases[4]  = 16'h7F7F; bcases[5]  = 16'hFF7F;
        bcases[6]  = 16'h7F80; bcases[7]  = 16'hFF80;
        bcases[8]  = 16'h7FC0; bcases[9]  = 16'hFFC0;
        bcases[10] = 16'h3F00; bcases[11] = 16'hBF00;
        bcases[12] = 16'h4000; bcases[13] = 16'hC000;
        bcases[14] = 16'h4040; bcases[15] = 16'hC040;
        bcases[16] = 16'h4120; bcases[17] = 16'hC120;
        bcases[18] = 16'h3800; bcases[19] = 16'hB800;
        bcases[20] = 16'h0001; bcases[21] = 16'h8001;
        for (int unsigned e5i = 0; e5i < 2; e5i++) begin : varbf
          bit e5;
          e5 = bit'(e5i);
          for (int unsigned si = 0; si < 2; si++) begin : scalebf
            logic [31:0] invs_v;
            invs_v = (si == 0) ? 32'h3F800000 : 32'h3F000000;
            clear_src(); clear_exp();
            for (int unsigned i = 0; i < NH; i++) put_src16(i, bcases[i]);
            expected_flags = 0;
            for (int unsigned i = 0; i < NH; i++) begin
              gf32 = gold_bf16_expand(bcases[i]);
              gf32 = scale_f32(gf32, invs_v);
              g10  = sxrv_pkg::sxrv_f32_to_fp8(gf32, e5);
              exp_bytes[i] = g10[7:0];
              if (g10[9]) expected_flags |= 32'h10;
              if (g10[8]) expected_flags |= 32'h01;
            end
            byte_n = ((NH + 7)/8)*8;
            gran_n = byte_n / 8;
            alloc_region(NH*2, src_a);
            alloc_region(byte_n, dst_a);
            poke_src(src_a, NH*2);
            raw_load(5'd1, src_a, (NH*2 + 7)/8);
            clear_flags();
            issue(enc_cvt(sxrv_pkg::F6_VF8CVTN_BF16, 1'b1, 5'd2, 5'd1), 64'(invs_v), 64'(NH),
                  vt(16, 1'b1, e5));
            wait_idle();
            check($sformatf("B narrow bf16 %s inv=%s no fault",
                            e5 ? "e5m2" : "e4m3", si ? "0.5" : "1.0"),
                  fault_cnt == 0);
            check($sformatf("B narrow bf16 %s inv=%s flags=%h want %h",
                            e5 ? "e5m2" : "e4m3", si ? "0.5" : "1.0",
                            fflags, 5'(expected_flags)),
                  fflags == 5'(expected_flags));
            raw_store(5'd2, dst_a, gran_n);
            check_exp($sformatf("B narrow bf16 %s inv=%s exact",
                                e5 ? "e5m2" : "e4m3", si ? "0.5" : "1.0"),
                      dst_a, byte_n);
          end
        end
      end
    end

    // =================================================================================
    // C. Widening cap faults
    // =================================================================================
    begin : cap_fault
      logic [31:0] bad;
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTW_F16, 1'b1, 5'd2, 5'd1);
      issue(bad, 64'd0, 64'd513, vt(16, 1'b1, 1'b0));
      wait_idle();
      check("C widen f16 vl=513 faults cause 2 tval=instr",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTW_BF16, 1'b1, 5'd2, 5'd1);
      issue(bad, 64'd0, 64'd513, vt(16, 1'b1, 1'b1));
      wait_idle();
      check("C widen bf16 vl=513 faults cause 2 tval=instr",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTW_F32, 1'b1, 5'd2, 5'd1);
      issue(bad, 64'd0, 64'd257, vt(32, 1'b1, 1'b0));
      wait_idle();
      check("C widen f32 vl=257 faults cause 2 tval=instr",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
      // narrowing beyond input capacity is likewise refused
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTN_F32, 1'b1, 5'd2, 5'd1);
      issue(bad, 64'h3F800000, 64'd257, vt(32, 1'b1, 1'b0));
      wait_idle();
      check("C narrow f32 vl=257 faults cause 2 tval=instr",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTN_F16, 1'b1, 5'd2, 5'd1);
      issue(bad, 64'h3F800000, 64'd513, vt(16, 1'b1, 1'b0));
      wait_idle();
      check("C narrow f16 vl=513 faults cause 2 tval=instr",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
    end

    // =================================================================================
    // D. Illegal encodings: vm=0, vs1!=0, wrong SEW pairing
    // =================================================================================
    begin : illegal
      logic [31:0] bad;
      // vm=0 (masked) with destination v0 overlaps the mask source and faults.
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTW_F16, 1'b0, 5'd0, 5'd1);
      issue(bad, 64'd0, 64'd8, vt(16, 1'b1, 1'b0));
      wait_idle();
      check("D masked vd=v0 fault cause 2 tval=instr",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
      // vs1 != 0
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTW_F16, 1'b1, 5'd2, 5'd1, 5'd5);
      issue(bad, 64'd0, 64'd8, vt(16, 1'b1, 1'b0));
      wait_idle();
      check("D vs1!=0 fault cause 2 tval=instr",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
      // wrong SEW pairings
      // widen f16 with SEW32
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTW_F16, 1'b1, 5'd2, 5'd1);
      issue(bad, 64'd0, 64'd8, vt(32, 1'b1, 1'b0));
      wait_idle();
      check("D widen f16 at SEW32 faults",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
      // widen bf16 with SEW32
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTW_BF16, 1'b1, 5'd2, 5'd1);
      issue(bad, 64'd0, 64'd8, vt(32, 1'b1, 1'b0));
      wait_idle();
      check("D widen bf16 at SEW32 faults",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
      // widen f32 with SEW16
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTW_F32, 1'b1, 5'd2, 5'd1);
      issue(bad, 64'd0, 64'd8, vt(16, 1'b1, 1'b0));
      wait_idle();
      check("D widen f32 at SEW16 faults",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
      // narrow f32 with SEW16
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTN_F32, 1'b1, 5'd2, 5'd1);
      issue(bad, 64'h3F800000, 64'd8, vt(16, 1'b1, 1'b0));
      wait_idle();
      check("D narrow f32 at SEW16 faults",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
      // narrow f16 with SEW32
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTN_F16, 1'b1, 5'd2, 5'd1);
      issue(bad, 64'h3F800000, 64'd8, vt(32, 1'b1, 1'b0));
      wait_idle();
      check("D narrow f16 at SEW32 faults",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
      // narrow bf16 with SEW32
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTN_BF16, 1'b1, 5'd2, 5'd1);
      issue(bad, 64'h3F800000, 64'd8, vt(32, 1'b1, 1'b0));
      wait_idle();
      check("D narrow bf16 at SEW32 faults",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
      // widen f16 at SEW64
      fc0 = fault_cnt;
      bad = enc_cvt(sxrv_pkg::F6_VF8CVTW_F16, 1'b1, 5'd2, 5'd1);
      issue(bad, 64'd0, 64'd8, vt(64, 1'b1, 1'b0));
      wait_idle();
      check("D widen f16 at SEW64 faults",
            (fault_cnt == fc0 + 1) && (last_fault_cause == 4'd2) &&
            (last_fault_tval[31:0] === bad));
    end

    // =================================================================================
    // E. Dependency chaining
    // =================================================================================
    // E1: narrow -> widen roundtrip with same vl and no fence between them.
    begin : chain_narrow_widen
      logic [7:0] fp8_seed [0:15];
      fp8_seed[0]=8'h00; fp8_seed[1]=8'h01; fp8_seed[2]=8'h38; fp8_seed[3]=8'h3C;
      fp8_seed[4]=8'h40; fp8_seed[5]=8'h7E; fp8_seed[6]=8'hB8; fp8_seed[7]=8'hBE;
      fp8_seed[8]=8'h02; fp8_seed[9]=8'h30; fp8_seed[10]=8'h34; fp8_seed[11]=8'h44;
      fp8_seed[12]=8'h48; fp8_seed[13]=8'h4C; fp8_seed[14]=8'h50; fp8_seed[15]=8'h54;
      for (int unsigned e5i = 0; e5i < 2; e5i++) begin : vblk
        bit e5;
        e5 = bit'(e5i);
        // pick finite bytes for this variant
        clear_src(); clear_exp();
        for (int unsigned i = 0; i < 16; i++) begin
          logic [7:0] b;
          b = fp8_seed[i];
          if (e5) begin
            // avoid E5M2 inf/NaN encodings 0x7C..0x7F and negatives 0xFC..0xFF
            if ((b[6:0] >= 7'h7C)) b = {b[7], 7'h3C};
          end else begin
            // avoid E4M3 NaN 0x7F / 0xFF
            if (b[6:0] == 7'h7F) b = {b[7], 7'h7E};
          end
          // sf32 value of this fp8
          gf32 = sxrv_pkg::sxrv_fp8_to_f32(b, e5);
          put_src32(i, gf32);
          // round-trip expectation: f32 -> fp8 -> f32 should give gf32 back
          for (int unsigned k = 0; k < 4; k++)
            exp_bytes[i*4 + k] = gf32[k*8 +: 8];
        end
        alloc_region(16*4, src_a);
        alloc_region(16*8, aux_a);   // fp8 intermediate store not needed, but reserve
        alloc_region(16*4, dst_a);
        poke_src(src_a, 16*4);
        raw_load(5'd1, src_a, 8);
        fc0 = fault_cnt;
        // narrow v2 <- v1 (f32 -> fp8), then widen v3 <- v2 (fp8 -> f32)
        // back-to-back with no fence: both have vl=16, same vtype SEW32.
        issue(enc_cvt(sxrv_pkg::F6_VF8CVTN_F32, 1'b1, 5'd2, 5'd1), 64'h3F800000, 64'd16,
              vt(32, 1'b1, e5));
        issue(enc_cvt(sxrv_pkg::F6_VF8CVTW_F32, 1'b1, 5'd3, 5'd2), 64'd0, 64'd16,
              vt(32, 1'b1, e5));
        wait_idle();
        check($sformatf("E narrow->widen chain %s no fault", e5 ? "e5m2" : "e4m3"),
              fault_cnt == fc0);
        raw_store(5'd3, dst_a, 16*4 / 8);
        check_exp($sformatf("E narrow->widen chain %s roundtrip exact",
                            e5 ? "e5m2" : "e4m3"), dst_a, 16*4);
      end
    end

    // E2: widen output feeding a widening input in the next instruction.
    begin : chain_widen_widen
      for (int unsigned e5i = 0; e5i < 2; e5i++) begin : vblk
        bit e5;
        e5 = bit'(e5i);
        clear_src(); clear_exp();
        for (int unsigned i = 0; i < 16; i++) src_bytes[i] = 8'(i * 7 + 3);
        // First widen: 16 bytes -> 32 bytes (f16), flat stream wb[0..31]
        // Second widen reads the first 16 bytes of that stream as FP8 bytes.
        begin
          logic [7:0] wb [0:31];
          logic [7:0] wb2 [0:31];
          for (int unsigned i = 0; i < 16; i++) begin
            logic [15:0] g16;
            g16 = gold_widen16(src_bytes[i], e5, 1'b0);
            wb[i*2 + 0] = g16[7:0];
            wb[i*2 + 1] = g16[15:8];
          end
          for (int unsigned i = 0; i < 16; i++) begin
            logic [15:0] g16;
            g16 = gold_widen16(wb[i], e5, 1'b0);
            wb2[i*2 + 0] = g16[7:0];
            wb2[i*2 + 1] = g16[15:8];
          end
          for (int unsigned i = 0; i < 32; i++) exp_bytes[i] = wb2[i];
        end
        alloc_region(16, src_a);
        alloc_region(32, dst_a);
        poke_src(src_a, 16);
        raw_load(5'd1, src_a, 2);
        fc0 = fault_cnt;
        // widen v2 <- v1, then widen v3 <- v2, same vl=16, no fence
        issue(enc_cvt(sxrv_pkg::F6_VF8CVTW_F16, 1'b1, 5'd2, 5'd1), 64'd0, 64'd16,
              vt(16, 1'b1, e5));
        issue(enc_cvt(sxrv_pkg::F6_VF8CVTW_F16, 1'b1, 5'd3, 5'd2), 64'd0, 64'd16,
              vt(16, 1'b1, e5));
        wait_idle();
        check($sformatf("E widen->widen chain %s no fault", e5 ? "e5m2" : "e4m3"),
              fault_cnt == fc0);
        raw_store(5'd3, dst_a, 4);
        check_exp($sformatf("E widen->widen chain %s exact", e5 ? "e5m2" : "e4m3"),
                  dst_a, 32);
      end
    end

    // =================================================================================
    // F. Layout and tail policy
    // =================================================================================
    // F1: flat byte positions for odd vl / partial output granules (vta=1 zeros)
    begin : layout
      // widen f16, vl=11 -> 22 bytes, 3 granules (24 bytes; last 2 zero-filled)
      alloc_region(16, src_a);
      alloc_region(32, dst_a);
      clear_src(); clear_exp();
      for (int unsigned i = 0; i < 11; i++) src_bytes[i] = 8'(8'h10 + i*3);
      for (int unsigned i = 0; i < 11; i++) begin
        logic [15:0] g16;
        g16 = gold_widen16(src_bytes[i], 1'b0, 1'b0);
        exp_bytes[i*2 + 0] = g16[7:0];
        exp_bytes[i*2 + 1] = g16[15:8];
      end
      // bytes 22,23 remain 0
      poke_src(src_a, 11);
      raw_load(5'd1, src_a, 2);
      issue(enc_cvt(sxrv_pkg::F6_VF8CVTW_F16, 1'b1, 5'd2, 5'd1), 64'd0, 64'd11, vt(16, 1'b1, 1'b0));
      wait_idle();
      raw_store(5'd2, dst_a, 3);
      check_exp("F layout widen f16 vl=11 flat bytes + zero tail", dst_a, 24);

      // widen f32, vl=5 -> 20 bytes, 3 granules (24 bytes; last 4 zero-filled)
      clear_src(); clear_exp();
      for (int unsigned i = 0; i < 5; i++) src_bytes[i] = 8'(8'h20 + i*5);
      for (int unsigned i = 0; i < 5; i++) begin
        logic [31:0] g32;
        g32 = sxrv_pkg::sxrv_fp8_to_f32(src_bytes[i], 1'b0);
        exp_bytes[i*4 + 0] = g32[7:0];
        exp_bytes[i*4 + 1] = g32[15:8];
        exp_bytes[i*4 + 2] = g32[23:16];
        exp_bytes[i*4 + 3] = g32[31:24];
      end
      alloc_region(16, src_a);
      alloc_region(32, dst_a);
      poke_src(src_a, 5);
      raw_load(5'd1, src_a, 1);
      issue(enc_cvt(sxrv_pkg::F6_VF8CVTW_F32, 1'b1, 5'd2, 5'd1), 64'd0, 64'd5, vt(32, 1'b1, 1'b0));
      wait_idle();
      raw_store(5'd2, dst_a, 3);
      check_exp("F layout widen f32 vl=5 flat bytes + zero tail", dst_a, 24);

      // narrow f32->fp8 vl=11 -> 11 output bytes, 2 granules (16 bytes; last 5 zero)
      clear_src(); clear_exp();
      for (int unsigned i = 0; i < 11; i++) begin
        logic [31:0] v;
        v = sxrv_pkg::sxrv_fp8_to_f32(8'h30 + 8'(i), 1'b0);
        put_src32(i, v);
        exp_bytes[i] = 8'h30 + 8'(i);
      end
      alloc_region(11*4, src_a);
      alloc_region(16, dst_a);
      poke_src(src_a, 11*4);
      raw_load(5'd1, src_a, (11*4 + 7)/8); // 6 input granules
      issue(enc_cvt(sxrv_pkg::F6_VF8CVTN_F32, 1'b1, 5'd2, 5'd1), 64'h3F800000, 64'd11,
            vt(32, 1'b1, 1'b0));
      wait_idle();
      raw_store(5'd2, dst_a, 2);
      check_exp("F layout narrow f32 vl=11 flat bytes + zero tail", dst_a, 16);
    end

    // F2: vta=0 tail merge and granule-granular tail copy
    begin : tail
      // Widen f16 vl=11 vta=0: dest register preloaded with an old pattern.
      // Active bytes [0..21] computed; byte 22..23 (inactive slots of partial
      // granule 2) merged from old; granules 3..127 copied from old.
      alloc_region(11, src_a);
      alloc_region(NG*8, aux_a); // old dest pattern
      alloc_region(NG*8, dst_a);
      clear_src(); clear_exp();
      for (int unsigned i = 0; i < 11; i++) src_bytes[i] = 8'(8'h10 + i*3);
      for (int unsigned i = 0; i < 11; i++) begin
        logic [15:0] g16;
        g16 = gold_widen16(src_bytes[i], 1'b0, 1'b0);
        exp_bytes[i*2 + 0] = g16[7:0];
        exp_bytes[i*2 + 1] = g16[15:8];
      end
      // Write old pattern ((k*29 + 7) & 0xFF) to aux_a for the old dest load.
      for (int unsigned i = 0; i < NG*8; i++) begin
        @(negedge clk);
        ram_we    = 1'b1;
        ram_addr  = aux_a + i;
        ram_wdata = 8'((i*29 + 7) & 8'hFF);
      end
      @(negedge clk);
      ram_we = 1'b0;
      // expected: active computed [0..21], old bytes [22..1023]
      for (int unsigned i = 22; i < NG*8; i++) exp_bytes[i] = 8'((i*29 + 7) & 8'hFF);
      poke_src(src_a, 11);
      raw_load(5'd2, aux_a, NG);     // old destination mapping of v2
      raw_load(5'd1, src_a, 2);      // source FP8 bytes
      fc0 = fault_cnt;
      issue(enc_cvt(sxrv_pkg::F6_VF8CVTW_F16, 1'b1, 5'd2, 5'd1), 64'd0, 64'd11,
            vt(16, 1'b0, 1'b0));     // vta=0
      wait_idle();
      check("F tail widen f16 vta=0 no fault", fault_cnt == fc0);
      raw_store(5'd2, dst_a, NG);
      check_exp("F tail widen f16 vta=0 partial merge + tail copy", dst_a, NG*8);

      // Narrow f32 -> fp8 vl=11 vta=0 with old destination.
      clear_src(); clear_exp();
      for (int unsigned i = 0; i < 11; i++) begin
        logic [31:0] v;
        v = sxrv_pkg::sxrv_fp8_to_f32(8'h30 + 8'(i), 1'b0);
        put_src32(i, v);
        exp_bytes[i] = 8'h30 + 8'(i);
      end
      // old pattern for narrow test: (i*11 + 5) & 0xFF
      for (int unsigned i = 0; i < NG*8; i++) begin
        @(negedge clk);
        ram_we    = 1'b1;
        ram_addr  = aux_a + i;
        ram_wdata = 8'((i*11 + 5) & 8'hFF);
      end
      @(negedge clk);
      ram_we = 1'b0;
      for (int unsigned i = 11; i < NG*8; i++)
        exp_bytes[i] = 8'((i*11 + 5) & 8'hFF);
      alloc_region(11*4, src_a);
      poke_src(src_a, 11*4);
      raw_load(5'd2, aux_a, NG);
      raw_load(5'd1, src_a, 6);
      fc0 = fault_cnt;
      issue(enc_cvt(sxrv_pkg::F6_VF8CVTN_F32, 1'b1, 5'd2, 5'd1), 64'h3F800000, 64'd11,
            vt(32, 1'b0, 1'b0));     // vta=0
      wait_idle();
      check("F tail narrow f32 vta=0 no fault", fault_cnt == fc0);
      raw_store(5'd2, dst_a, NG);
      check_exp("F tail narrow f32 vta=0 partial merge + tail copy", dst_a, NG*8);
    end

    $display("tb_sxrv_fp8cvt: checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_fp8cvt");
    else             $display("FAIL tb_sxrv_fp8cvt");
    $finish;
  end

endmodule

`endif // TB_SXRV_FP8CVT_SV
