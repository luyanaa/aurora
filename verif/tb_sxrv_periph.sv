// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Directed test for the four boundary blocks: macro-fusion, vtype shadow cache,
// store-buffer gate and the shared L2 TLB with its three-way PTW arbiter.

`timescale 1ns/1ps

module tb_sxrv_periph;

  import sxrv_pkg::*;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  int unsigned errors = 0;
  int unsigned checks = 0;

  always #5 clk = ~clk;

  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL [%0t] %s", $time, name);
    end else begin
      $display("ok   [%0t] %s", $time, name);
    end
  endtask

  // ---------------------------------------------------------------------------
  // Macro-fusion
  // ---------------------------------------------------------------------------
  logic        mf_i0_valid, mf_i1_valid, mf_valid, mf_two;
  logic [31:0] mf_i0, mf_i1, mf_o0, mf_o1;

  sxrv_macrofusion i_mf (
      .i0_valid_i  (mf_i0_valid),
      .i1_valid_i  (mf_i1_valid),
      .i0_i        (mf_i0),
      .i1_i        (mf_i1),
      .fused_valid_o(mf_valid),
      .fused_i0_o  (mf_o0),
      .fused_i1_o  (mf_o1),
      .consume_two_o(mf_two)
  );

  // ---------------------------------------------------------------------------
  // vtype cache
  // ---------------------------------------------------------------------------
  logic        vt_lookup, vt_hit, vt_fill, vt_flush;
  logic [10:0] vt_vtype, vt_vtype_o, vt_fill_vtype;
  logic [4:0]  vt_avl, vt_fill_avl;
  logic [63:0] vt_vl, vt_fill_vl;
  logic [7:0]  vt_hits, vt_misses;

  sxrv_vtype_cache i_vt (
      .clk_i       (clk),
      .rst_ni      (rst_n),
      .flush_i     (vt_flush),
      .lookup_valid_i(vt_lookup),
      .vtype_i     (vt_vtype),
      .avl_imm_i   (vt_avl),
      .hit_o       (vt_hit),
      .vl_o        (vt_vl),
      .vtype_o     (vt_vtype_o),
      .fill_valid_i(vt_fill),
      .fill_vtype_i(vt_fill_vtype),
      .fill_avl_i  (vt_fill_avl),
      .fill_vl_i   (vt_fill_vl),
      .perf_hit_o  (vt_hits),
      .perf_miss_o (vt_misses)
  );

  // ---------------------------------------------------------------------------
  // Store gate
  // ---------------------------------------------------------------------------
  logic       sg_req, sg_release, sg_drain, sg_stall, sg_flush;
  logic [3:0] sg_entries, sg_drained;

  sxrv_store_gate i_sg (
      .clk_i       (clk),
      .rst_ni      (rst_n),
      .flush_i     (sg_flush),
      .vec_mem_req_i(sg_req),
      .sb_entries_i(sg_entries),
      .release_o   (sg_release),
      .drain_o     (sg_drain),
      .drained_o   (sg_drained),
      .perf_stall_o(sg_stall)
  );

  // ---------------------------------------------------------------------------
  // L2 TLB
  // ---------------------------------------------------------------------------
  logic [2:0]           tlb_req_valid, tlb_req_ready, tlb_rsp_valid, tlb_rsp_ack, tlb_pending;
  logic [2:0][63:0]     tlb_vaddr;
  logic [2:0]           tlb_is_2m;
  logic [2:0][43:0]     tlb_ppn;
  logic [2:0]           tlb_fault;
  logic                 tlb_ptw_valid, tlb_ptw_ready, tlb_ptw_is_2m;
  logic [63:0]          tlb_ptw_vaddr;
  logic                 tlb_ptw_rsp_valid;
  logic [43:0]          tlb_ptw_ppn;
  logic                 tlb_ptw_fault;
  logic [31:0]          tlb_hits, tlb_misses, tlb_fills;
  int unsigned          ptw_handshakes;

  sxrv_l2tlb i_tlb (
      .clk_i        (clk),
      .rst_ni       (rst_n),
      .flush_i      (1'b0),
      .req_valid_i  (tlb_req_valid),
      .req_ready_o  (tlb_req_ready),
      .req_vaddr_i  (tlb_vaddr),
      .req_is_2m_i  (tlb_is_2m),
      .rsp_valid_o  (tlb_rsp_valid),
      .rsp_ack_i    (tlb_rsp_ack),
      .rsp_ppn_o    (tlb_ppn),
      .rsp_fault_o  (tlb_fault),
      .ptw_valid_o  (tlb_ptw_valid),
      .ptw_ready_i  (tlb_ptw_ready),
      .ptw_vaddr_o  (tlb_ptw_vaddr),
      .ptw_is_2m_o  (tlb_ptw_is_2m),
      .ptw_rsp_valid_i(tlb_ptw_rsp_valid),
      .ptw_rsp_ppn_i(tlb_ptw_ppn),
      .ptw_rsp_fault_i(tlb_ptw_fault),
      .pending_o    (tlb_pending),
      .perf_hit_o   (tlb_hits),
      .perf_miss_o  (tlb_misses),
      .perf_fill_o  (tlb_fills)
  );

  // Simple page-table model: page 0x1000 -> ppn 0xA00, page 0x2000 -> 0xB00,
  // page 0x3000 -> 0xC00.
  logic        ptw_busy;
  logic [63:0] ptw_page;
  int unsigned ptw_expected;

  assign tlb_ptw_ready = !ptw_busy;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      ptw_handshakes    <= 0;
      ptw_expected      <= 0;
      tlb_ptw_rsp_valid <= 1'b0;
      ptw_busy          <= 1'b0;
      tlb_ptw_ppn       <= '0;
      tlb_ptw_fault     <= 1'b0;
    end else begin
      tlb_ptw_rsp_valid <= 1'b0;
      if (tlb_ptw_valid && tlb_ptw_ready) begin
        ptw_handshakes <= ptw_handshakes + 1;
        ptw_busy       <= 1'b1;
        ptw_page       <= tlb_ptw_vaddr;
      end else if (ptw_busy) begin
        ptw_busy          <= 1'b0;
        tlb_ptw_rsp_valid <= 1'b1;
        tlb_ptw_ppn       <= ptw_page[12] ? 44'hB00 : 44'hA00;
        tlb_ptw_fault     <= 1'b0;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Stimulus
  // ---------------------------------------------------------------------------
  initial begin
    // defaults
    mf_i0_valid = 0; mf_i1_valid = 0; mf_i0 = '0; mf_i1 = '0;
    vt_lookup = 0; vt_vtype = 11'h0; vt_avl = 5'd0; vt_fill = 0;
    vt_fill_vtype = 11'h0; vt_fill_avl = 5'd0; vt_fill_vl = 64'd0; vt_flush = 0;
    sg_req = 0; sg_entries = 4'd0; sg_flush = 0;
    tlb_req_valid = '0; tlb_vaddr = '0; tlb_is_2m = '0; tlb_rsp_ack = '0;

    repeat (4) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    // ------------------------------------------------------------------ fusion
    // addi x5, x5, 1 ; bne x5, x6, -4
    mf_i0 = 32'h00128293;  // addi x5, x5, 1
    mf_i1 = 32'hfe629ee3;  // bne x5, x6, -4
    mf_i0_valid = 1; mf_i1_valid = 1;
    #1;
    check("M1 addi+bne fuses", mf_valid && mf_two && (mf_o0 == mf_i0));
    mf_i1 = 32'h0062a023;  // sw x6, 0(x5): not a branch
    #1;
    check("M2 non-branch does not fuse", !mf_valid);
    mf_i1 = 32'hfe629ee3;
    mf_i0 = 32'h00128713;  // addi x14, x5, 1: rd != rs1
    #1;
    check("M3 addi with rd != rs1 does not fuse", !mf_valid);
    mf_i0_valid = 0;
    mf_i0 = 32'h00128293;
    mf_i1 = 32'hfe629ee3;
    #1;
    check("M4 no fusion when the pair is incomplete", !mf_valid);

    // ------------------------------------------------------------------ vtype
    vt_vtype = 11'h0d0;  // some vtype
    vt_avl   = 5'd16;
    @(negedge clk);
    vt_lookup = 1;
    #1;
    check("V1 cold lookup misses", !vt_hit);
    vt_fill = 1;
    vt_fill_vtype = 11'h0d0;
    vt_fill_avl   = 5'd16;
    vt_fill_vl    = 64'd16;
    @(negedge clk);
    vt_fill = 0;
    #1;
    check("V2 filled entry hits", vt_hit && (vt_vl == 64'd16));
    vt_avl = 5'd31;
    #1;
    check("V3 different AVL misses", !vt_hit);
    vt_avl = 5'd16;
    vt_vtype = 11'h0d1;
    #1;
    check("V4 different vtype misses", !vt_hit);
    vt_lookup = 0;
    vt_flush = 1;
    @(negedge clk);
    vt_flush = 0;
    vt_lookup = 1;
    vt_vtype = 11'h0d0;
    #1;
    check("V5 flush invalidates", !vt_hit);
    vt_lookup = 0;

    // ------------------------------------------------------------------ store gate
    sg_entries = 4'd3;
    sg_req = 1;
    @(negedge clk);
    #1;
    check("S1 gate drains before release", sg_drain && !sg_release);
    sg_entries = 4'd0;
    @(negedge clk);
    #1;
    sg_req = 0;
    @(negedge clk);
    #1;
    check("S2 gate releases after the drain", sg_release && !sg_drain);
    sg_entries = 4'd0;
    sg_req = 1;
    #1;
    check("S3 empty store buffer releases immediately", sg_release);
    sg_req = 0;

    // ------------------------------------------------------------------ L2 TLB
    // Cold miss on port 0: page 0x1000 has vaddr[12]=1, so the model returns B00.
    tlb_vaddr[0] = 64'h0000_0000_0000_1000;
    tlb_req_valid[0] = 1'b1;
    @(negedge clk);
    tlb_req_valid[0] = 1'b0;
    wait (tlb_ptw_valid);
    @(negedge clk);
    wait (tlb_rsp_valid[0]);
    check("L1 miss fills and answers with the PTW ppn", tlb_ppn[0] == 44'hB00);
    check("L2 exactly one PTW request for a cold miss", ptw_handshakes == 1);
    ptw_expected = 1;
    tlb_rsp_ack[0] = 1'b1;
    @(posedge clk);
    #1;
    tlb_rsp_ack[0] = 1'b0;
    repeat (2) @(negedge clk);

    // Same page now hits without a PTW request.
    tlb_req_valid[0] = 1'b1;
    #1;
    check("L3 second access is ready and hits", tlb_req_ready[0]);
    @(negedge clk);
    check("L3 hit counted", tlb_hits == 1);
    tlb_req_valid[0] = 1'b0;
    @(negedge clk);
    tlb_rsp_ack[0] = 1'b1;
    @(posedge clk);
    #1;
    tlb_rsp_ack[0] = 1'b0;
    check("L4 hit generated no extra PTW request", ptw_handshakes == ptw_expected);

    // Priority: with both vector ports pending, HBLSU (port 1) is served first.
    @(negedge clk);
    for (int unsigned p = 1; p < 3; p++) begin
      tlb_vaddr[p] = (p == 1) ? 64'h0000_0000_0000_2000 : 64'h0000_0000_0000_3000;
      tlb_req_valid[p] = 1'b1;
    end
    @(negedge clk);
    for (int unsigned p = 1; p < 3; p++) tlb_req_valid[p] = 1'b0;
    wait (tlb_ptw_valid);
    check("L5 HBLSU page wins the arbitration", tlb_ptw_vaddr[13] == 1'b1);
    @(negedge clk);
    wait (tlb_rsp_valid[1]);
    ptw_expected = 2;
    tlb_rsp_ack[1] = 1'b1;
    @(posedge clk);
    #1;
    tlb_rsp_ack[1] = 1'b0;
    wait (tlb_ptw_valid);
    check("L6 HOLSU page served next", tlb_ptw_vaddr[13] == 1'b1);
    @(negedge clk);
    wait (tlb_rsp_valid[2]);
    ptw_expected = 3;
    tlb_rsp_ack[2] = 1'b1;
    @(posedge clk);
    #1;
    tlb_rsp_ack[2] = 1'b0;
    repeat (2) @(negedge clk);

    // Merge: both vector ports miss on the same fresh page in the same cycle.
    @(negedge clk);
    for (int unsigned p = 1; p < 3; p++) begin
      tlb_vaddr[p] = 64'h0000_0000_0000_4000;
      tlb_req_valid[p] = 1'b1;
    end
    @(negedge clk);
    for (int unsigned p = 1; p < 3; p++) tlb_req_valid[p] = 1'b0;
    wait (tlb_ptw_valid);
    @(negedge clk);
    wait (tlb_rsp_valid[1]);
    check("L7 merged fill answers HBLSU", tlb_ppn[1] == 44'hA00);
    check("L8 merged fill issued one PTW for two ports", ptw_handshakes == 4);
    tlb_rsp_ack[1] = 1'b1;
    @(posedge clk);
    #1;
    tlb_rsp_ack[1] = 1'b0;
    wait (tlb_rsp_valid[2]);
    check("L9 merged fill answers HOLSU too", tlb_ppn[2] == 44'hA00);
    tlb_rsp_ack[2] = 1'b1;
    @(posedge clk);
    #1;
    tlb_rsp_ack[2] = 1'b0;

    $display("---------------------------------------------");
    // ------------------------------------------------------- SEI element width
    //
    // The resolver is the gate between "the field exists" and "the datapath implements it", and
    // VLMAX has to follow the width the instruction asks for: the same registers hold 256
    // elements at SEW 64 and 512 at SEW 32. These are package functions, so they are checked
    // here rather than through a core that would need a full program to reach them.
    begin
      logic [63:0] vt64, vt32, vt8;
      vt64 = sxrv_pkg::sxrv_vtype_resolve(64'h0000_0000_0000_0018);   // e64, m1
      vt32 = sxrv_pkg::sxrv_vtype_resolve(64'h0000_0000_0000_0010);   // e32, m1
      vt8  = sxrv_pkg::sxrv_vtype_resolve(64'h0000_0000_0000_0000);   // e8,  m1
      check("P1 SEW 64 resolves without vill",  !sxrv_pkg::sxrv_vtype_vill(vt64));
      check("P2 SEW 32 resolves without vill",  !sxrv_pkg::sxrv_vtype_vill(vt32));
      check("P3 SEW 8 still sets vill: the lanes hold 64-bit granules, not bytes",
            sxrv_pkg::sxrv_vtype_vill(vt8));
      check("P4 SEW 64 is one element per granule", sxrv_pkg::sxrv_vtype_epg(vt64) == 1);
      check("P5 SEW 32 is two elements per granule", sxrv_pkg::sxrv_vtype_epg(vt32) == 2);
      // VLMAX = VLEN/SEW with the same VLEN: the element count doubles, the storage does not.
      check("P6 VLMAX at SEW 64 is VLEN/64",
            sxrv_pkg::sxrv_vset_vl(vt64, 64'd100000, 16384) == 64'd256);
      check("P7 VLMAX at SEW 32 is VLEN/32",
            sxrv_pkg::sxrv_vset_vl(vt32, 64'd100000, 16384) == 64'd512);
      check("P8 an AVL below VLMAX is honoured unchanged",
            sxrv_pkg::sxrv_vset_vl(vt32, 64'd37, 16384) == 64'd37);
      check("P9 vill forces vl = 0 whatever the AVL is",
            sxrv_pkg::sxrv_vset_vl(vt8, 64'd1000, 16384) == 64'd0);
    end

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_periph");
    else             $display("FAIL tb_sxrv_periph");
    $finish;
  end

  initial begin
    #200000;
    $display("FAIL tb_sxrv_periph: timeout");
    $finish;
  end

endmodule
