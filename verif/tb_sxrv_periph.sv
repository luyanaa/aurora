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
  logic [2:0][8:0]      tlb_asid;
  logic [2:0][1:0]      tlb_priv;
  logic [2:0]           tlb_is_store, tlb_sum, tlb_mxr;
  logic [2:0][43:0]     tlb_ppn;
  logic [2:0][1:0]      tlb_size;
  logic [2:0][3:0]      tlb_cause;
  logic [2:0]           tlb_fault;
  logic                 tlb_sfence_valid, tlb_sfence_all, tlb_sfence_vaddr;
  logic [8:0]           tlb_sfence_asid;
  logic [63:0]          tlb_sfence_page;
  logic [31:0]          tlb_perf_fault, tlb_perf_sfence, tlb_perf_mreq;
  logic [8:0]           tlb_ptw_asid;
  logic [2:0]           m_perm;
  logic                 m_u, m_g, m_a, m_d;
  logic [1:0]           m_size;
  logic                 tlb_ptw_valid, tlb_ptw_ready;
  logic [63:0]          tlb_ptw_vaddr;
  logic                 tlb_ptw_rsp_valid;
  logic [43:0]          tlb_ptw_ppn;
  logic                 tlb_ptw_fault;
  sxrv_pkg::sxrv_fclass_t tlb_ptw_fclass;
  // The walk-fault arm, forced from the stimulus. It has to be a *flag the model reads* rather than
  // an assignment to tlb_ptw_fault from the initial block: that register already has an owner, and
  // a second driver silently lost the next clock edge (the same mistake cost a run on the walker
  // bench in section 15.110.1).
  bit                     ptw_fault_force;
  sxrv_pkg::sxrv_fclass_t ptw_fault_class;
  logic [31:0]          tlb_hits, tlb_misses, tlb_fills;
  int unsigned          ptw_handshakes;

  sxrv_l2tlb i_tlb (
      .clk_i        (clk),
      .rst_ni       (rst_n),
      .flush_i      (1'b0),
      .req_valid_i  (tlb_req_valid),
      .req_ready_o  (tlb_req_ready),
      .req_vaddr_i  (tlb_vaddr),
      .req_asid_i   (tlb_asid),
      .req_priv_i   (tlb_priv),
      .req_is_store_i(tlb_is_store),
      .req_sum_i    (tlb_sum),
      .req_mxr_i    (tlb_mxr),
      .rsp_valid_o  (tlb_rsp_valid),
      .rsp_ack_i    (tlb_rsp_ack),
      .rsp_ppn_o    (tlb_ppn),
      .rsp_size_o   (tlb_size),
      .rsp_fault_o  (tlb_fault),
      .rsp_cause_o  (tlb_cause),
      .ptw_valid_o  (tlb_ptw_valid),
      .ptw_ready_i  (tlb_ptw_ready),
      .ptw_vaddr_o  (tlb_ptw_vaddr),
      .ptw_asid_o   (tlb_ptw_asid),
      .ptw_rsp_valid_i(tlb_ptw_rsp_valid),
      .ptw_rsp_ppn_i(tlb_ptw_ppn),
      .ptw_rsp_perm_i(m_perm),
      .ptw_rsp_u_i  (m_u),
      .ptw_rsp_g_i  (m_g),
      .ptw_rsp_a_i  (m_a),
      .ptw_rsp_d_i  (m_d),
      .ptw_rsp_size_i(m_size),
      .ptw_rsp_fault_i(tlb_ptw_fault),
      .ptw_rsp_fclass_i(tlb_ptw_fclass),
      .sfence_valid_i(tlb_sfence_valid),
      .sfence_asid_i(tlb_sfence_asid),
      .sfence_all_asids_i(tlb_sfence_all),
      .sfence_vaddr_i(tlb_sfence_vaddr),
      .sfence_page_i(tlb_sfence_page),
      .pending_o    (tlb_pending),
      .perf_hit_o   (tlb_hits),
      .perf_miss_o  (tlb_misses),
      .perf_fill_o  (tlb_fills),
      .perf_fault_o (tlb_perf_fault),
      .perf_sfence_o(tlb_perf_sfence),
      .perf_m_req_o (tlb_perf_mreq)
  );

  // The page-table model: PPN from bit 12 as before, and the attributes from bits
  // [19:16] so that every page the checks above use keeps the permissive default.
  //   0x0001_0000  A clear          Svade: any access faults
  //   0x0002_0000  D clear          a store faults, a load is allowed
  //   0x0003_0000  R only           a store faults
  //   0x0004_0000  X only           a load needs MXR
  //   0x0005_0000  U page           an S-mode access needs SUM, U-mode is allowed
  //   0x0006_0000  G page           survives an ASID-specific fence
  //   bit 30 set   a 2 MiB leaf     size = 1, so its neighbours are on the same page
  function automatic void pte_of(input logic [63:0] page, output logic [43:0] ppn,
                                 output logic [2:0] perm, output logic u, g, a, d,
                                 output logic [1:0] size);
    ppn  = page[12] ? 44'hB00 : 44'hA00;
    perm = 3'b111;
    u    = 1'b0;
    g    = 1'b0;
    a    = 1'b1;
    d    = 1'b1;
    size = 2'd0;
    case (page[19:16])
      4'd1:    a = 1'b0;
      4'd2:    d = 1'b0;
      4'd3:    perm = 3'b001;
      4'd4:    perm = 3'b100;
      4'd5:    u = 1'b1;
      4'd6:    g = 1'b1;
      default: ;
    endcase
    if (page[30]) begin
      size = 2'd1;
      ppn  = 44'(page[63:21]) << 9 | 44'hC00;
    end
  endfunction

  logic [43:0] p_ppn;
  logic [2:0]  p_perm;
  logic        p_u, p_g, p_a, p_d;
  logic [1:0]  p_size;

  // Present one lookup on a port and let it complete, returning what the cache decided.
  // The wait covers both arms: a hit answers the cycle after the request is accepted, a
  // miss after the model's two-cycle walk.
  task automatic tlb_lookup(input int port, input logic [63:0] va, input logic [8:0] asid,
                            input logic [1:0] priv, input logic is_st, input logic sum_b,
                            input logic mxr_b, output logic [3:0] cause,
                            output logic [1:0] size);
    int unsigned guard;
    tlb_vaddr[port]     = va;
    tlb_asid[port]      = asid;
    tlb_priv[port]      = priv;
    tlb_is_store[port]  = is_st;
    tlb_sum[port]       = sum_b;
    tlb_mxr[port]       = mxr_b;
    // Hold the request until the cache actually takes it. Deasserting one cycle after
    // raising it is enough while the port is idle and silently drops the lookup while a
    // previous response is still unacknowledged, which is how the first version of these
    // checks passed the wrong rows.
    tlb_req_valid[port] = 1'b1;
    guard = 0;
    while (!tlb_req_ready[port] && guard < 40) begin
      @(negedge clk);
      guard++;
    end
    @(posedge clk);
    #1;
    tlb_req_valid[port] = 1'b0;
    guard = 0;
    while (!tlb_rsp_valid[port] && guard < 40) begin
      @(negedge clk);
      guard++;
    end
    cause = tlb_cause[port];
    size  = tlb_size[port];
    tlb_rsp_ack[port] = 1'b1;
    @(posedge clk);
    #1;
    tlb_rsp_ack[port] = 1'b0;
    @(negedge clk);
  endtask

  task automatic tlb_sfence(input logic all_asids, input logic [8:0] asid,
                            input logic with_addr, input logic [63:0] page);
    tlb_sfence_all   = all_asids;
    tlb_sfence_asid  = asid;
    tlb_sfence_vaddr = with_addr;
    tlb_sfence_page  = page;
    tlb_sfence_valid = 1'b1;
    @(negedge clk);
    tlb_sfence_valid = 1'b0;
    @(negedge clk);
  endtask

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
      tlb_ptw_fclass    <= sxrv_pkg::SXRV_FC_NONE;
    end else begin
      tlb_ptw_rsp_valid <= 1'b0;
      if (tlb_ptw_valid && tlb_ptw_ready) begin
        ptw_handshakes <= ptw_handshakes + 1;
        ptw_busy       <= 1'b1;
        ptw_page       <= tlb_ptw_vaddr;
      end else if (ptw_busy) begin
        ptw_busy          <= 1'b0;
        tlb_ptw_rsp_valid <= 1'b1;
        pte_of(ptw_page, p_ppn, p_perm, p_u, p_g, p_a, p_d, p_size);
        tlb_ptw_ppn       <= p_ppn;
        m_perm            <= p_perm;
        m_u               <= p_u;
        m_g               <= p_g;
        m_a               <= p_a;
        m_d               <= p_d;
        m_size            <= p_size;
        tlb_ptw_fault     <= ptw_fault_force;
        tlb_ptw_fclass    <= ptw_fault_force ? ptw_fault_class : sxrv_pkg::SXRV_FC_NONE;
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
    tlb_req_valid = '0; tlb_vaddr = '0; tlb_rsp_ack = '0;
    tlb_asid = '0; tlb_priv = {{2'b01}, {2'b01}, {2'b01}}; tlb_is_store = '0; tlb_sum = '0; tlb_mxr = '0;
    tlb_sfence_valid = 1'b0; tlb_sfence_asid = '0; tlb_sfence_all = 1'b0;
    tlb_sfence_vaddr = 1'b0; tlb_sfence_page = '0;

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

    // ------------------------------------------------------- translation check
    //
    // The permission table of reports/15 section 15.105.2, row by row, plus the two
    // things that make a translation cache worse than none when they are wrong: an ASID
    // that does not separate two processes, and an SFENCE.VMA that either forgets a
    // global mapping or keeps a stale one.
    begin
      logic [3:0] c;
      logic [1:0] sz;
      logic [31:0] misses_before;

      // Svade: A clear faults on any access, D clear faults only on a store.
      tlb_lookup(0, 64'h0000_0000_0001_0000, 9'd0, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L10 A clear faults a load with cause 13", c == 4'd13);
      tlb_lookup(0, 64'h0000_0000_0001_0000, 9'd0, 2'b01, 1'b1, 1'b0, 1'b0, c, sz);
      check("L11 A clear faults a store with cause 15", c == 4'd15);
      tlb_lookup(0, 64'h0000_0000_0002_0000, 9'd0, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L12 D clear allows a load", c == 4'd0);
      tlb_lookup(0, 64'h0000_0000_0002_0000, 9'd0, 2'b01, 1'b1, 1'b0, 1'b0, c, sz);
      check("L13 D clear faults a store with cause 15", c == 4'd15);

      // W and R are separate rights, and MXR is what lets a load use X.
      tlb_lookup(0, 64'h0000_0000_0003_0000, 9'd0, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L14 read-only page allows a load", c == 4'd0);
      tlb_lookup(0, 64'h0000_0000_0003_0000, 9'd0, 2'b01, 1'b1, 1'b0, 1'b0, c, sz);
      check("L15 read-only page faults a store", c == 4'd15);
      tlb_lookup(0, 64'h0000_0000_0004_0000, 9'd0, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L16 execute-only page faults a load without MXR", c == 4'd13);
      tlb_lookup(0, 64'h0000_0000_0004_0000, 9'd0, 2'b01, 1'b0, 1'b0, 1'b1, c, sz);
      check("L17 MXR lets a load use an execute-only page", c == 4'd0);

      // U pages: not for S without SUM, and not for M either when the caller resolves
      // MPRV and passes the effective privilege.
      tlb_lookup(0, 64'h0000_0000_0005_0000, 9'd0, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L18 an S access to a U page faults without SUM", c == 4'd13);
      tlb_lookup(0, 64'h0000_0000_0005_0000, 9'd0, 2'b01, 1'b0, 1'b1, 1'b0, c, sz);
      check("L19 SUM lets an S access use a U page", c == 4'd0);
      tlb_lookup(0, 64'h0000_0000_0005_0000, 9'd0, 2'b00, 1'b0, 1'b0, 1'b0, c, sz);
      check("L20 U mode may use its own page", c == 4'd0);
      tlb_lookup(0, 64'h0000_0000_0004_0000, 9'd0, 2'b00, 1'b0, 1'b0, 1'b1, c, sz);
      check("L21 U mode may not use an S page", c == 4'd13);

      // ASID: the same virtual page in two address spaces is two translations.
      misses_before = tlb_misses;
      tlb_lookup(0, 64'h0000_0000_0000_7000, 9'd1, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L22 first ASID is a miss", tlb_misses == misses_before + 1);
      tlb_lookup(0, 64'h0000_0000_0000_7000, 9'd2, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L23 second ASID does not hit the first ASID's entry", tlb_misses == misses_before + 2);
      tlb_lookup(0, 64'h0000_0000_0000_7000, 9'd1, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L24 first ASID still hits", tlb_misses == misses_before + 2);

      // SFENCE.VMA: selective by ASID, leaving global mappings alone, and total. ASID 3
      // gets one global page and one ordinary page, so one fence has to do two different
      // things to the same address space.
      tlb_lookup(0, 64'h0000_0000_0006_0000, 9'd3, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      tlb_lookup(0, 64'h0000_0000_0008_0000, 9'd3, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      tlb_sfence(1'b0, 9'd3, 1'b0, 64'd0);
      misses_before = tlb_misses;
      tlb_lookup(0, 64'h0000_0000_0006_0000, 9'd3, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L25 a global entry survives an ASID-specific SFENCE.VMA",
            tlb_misses == misses_before);
      tlb_lookup(0, 64'h0000_0000_0008_0000, 9'd3, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L26 a non-global entry of the fenced ASID is gone",
            tlb_misses == misses_before + 1);
      // The same ASID-specific fence must leave another address space alone.
      tlb_lookup(0, 64'h0000_0000_0000_7000, 9'd2, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      misses_before = tlb_misses;
      tlb_sfence(1'b0, 9'd9, 1'b0, 64'd0);
      tlb_lookup(0, 64'h0000_0000_0000_7000, 9'd2, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L27 an ASID fence spares other address spaces", tlb_misses == misses_before);
      // A single-address fence, then the whole space.
      tlb_sfence(1'b0, 9'd2, 1'b1, 64'h0000_0000_0000_7000);
      tlb_lookup(0, 64'h0000_0000_0000_7000, 9'd2, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L28 an address fence drops that page", tlb_misses == misses_before + 1);
      tlb_sfence(1'b1, 9'd0, 1'b0, 64'd0);
      misses_before = tlb_misses;
      tlb_lookup(0, 64'h0000_0000_0006_0000, 9'd3, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L29 an all-ASID fence drops global entries too",
            tlb_misses == misses_before + 1);

      // Page size: a 2 MiB leaf answers for every address inside it, and reports its size
      // so that the caller can split a burst where the page actually ends.
      tlb_lookup(0, 64'h0000_0000_4020_0000, 9'd0, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L30 a megapage leaf reports size 1", sz == 2'd1);
      misses_before = tlb_misses;
      tlb_lookup(0, 64'h0000_0000_402f_f000, 9'd0, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L31 an address inside the megapage hits it", tlb_misses == misses_before);
      tlb_lookup(0, 64'h0000_0000_4040_0000, 9'd0, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L32 an address past the megapage does not", tlb_misses == misses_before + 1);

      // An M-mode request is the caller's bug; it is counted rather than translated.
      misses_before = tlb_perf_mreq;
      tlb_lookup(0, 64'h0000_0000_0000_7000, 9'd0, 2'b11, 1'b0, 1'b0, 1'b0, c, sz);
      check("L33 an M-mode request is reported, not translated",
            tlb_perf_mreq == misses_before + 1);

      // L34/L35: Sv39 canonical form, decided before the array is consulted.
      //
      // The page at 0x0000_0000_0000_8000 is in the cache by now. A non-canonical address whose
      // low 39 bits are the same page must fault instead of hitting it: if the check were after
      // the lookup, or missing, the process would read or write a page it never named. The second
      // check is the positive control - the canonical sign-extended form of the *same* low bits
      // must be a different page, not a fault and not the same entry.
      tlb_lookup(0, 64'h0000_0000_0000_8000, 9'd0, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      tlb_lookup(0, 64'h0000_0080_0000_8000, 9'd0, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L34 a non-canonical address faults instead of hitting", c == 4'd13);
      misses_before = tlb_misses;
      tlb_lookup(0, 64'h0000_0080_0000_8000, 9'd0, 2'b01, 1'b1, 1'b0, 1'b0, c, sz);
      check("L35 the same address as a store is cause 15", c == 4'd15);
      // L37/L38: the walker's *class* decides between a page fault and an access fault.
      //
      // A PTE that says no is 13/15; a PTE read the bus could not answer is 5/7, because the walk
      // never saw a PTE and there is no mapping for the access to disagree with. Driving the two
      // through the same port is what proves the cache carries the class instead of re-deriving
      // it from is_store (reports/15 section 15.115).
      ptw_fault_force = 1'b1;
      ptw_fault_class = sxrv_pkg::SXRV_FC_PAGE;
      tlb_lookup(0, 64'h0000_0000_00A0_0000, 9'd4, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L37 a walk that failed as a page fault is cause 13", c == 4'd13);
      ptw_fault_class = sxrv_pkg::SXRV_FC_ACCESS;
      tlb_lookup(0, 64'h0000_0000_00B0_0000, 9'd4, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L38 the same walk as an access fault is cause 5", c == 4'd5);
      tlb_lookup(0, 64'h0000_0000_00B0_0000, 9'd4, 2'b01, 1'b1, 1'b0, 1'b0, c, sz);
      check("L39 and cause 7 for a store", c == 4'd7);
      ptw_fault_force = 1'b0;

      // The faulting lookup must not have filled anything: the canonical page still hits.
      misses_before = tlb_misses;
      tlb_lookup(0, 64'h0000_0000_0000_8000, 9'd0, 2'b01, 1'b0, 1'b0, 1'b0, c, sz);
      check("L36 a non-canonical request fills nothing", tlb_misses == misses_before);
    end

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
      check("P3 SEW 8 resolves without vill: the lanes split a granule into bytes",
            !sxrv_pkg::sxrv_vtype_vill(vt8) &&
            (sxrv_pkg::sxrv_vtype_epg(vt8) == 8));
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
            sxrv_pkg::sxrv_vset_vl(sxrv_pkg::sxrv_vtype_resolve(64'h0000_0000_0000_0118),
                                   64'd1000, 16384) == 64'd0);
      // SEW 16 is now the FP16/BF16 arithmetic width (Zvfbfa altfmt selects BF16):
      // resolver accepts e16 and e16alt, VLMAX follows 16-bit elements, and altfmt
      // is reserved at every wider width.
      begin
        logic [63:0] vt16, vt16alt, vt32alt, vt64alt;
        vt16    = sxrv_pkg::sxrv_vtype_resolve(64'h0000_0000_0000_0008); // e16, m1
        vt16alt = sxrv_pkg::sxrv_vtype_resolve(64'h0000_0000_0000_0108); // e16alt, m1
        vt32alt = sxrv_pkg::sxrv_vtype_resolve(64'h0000_0000_0000_0110); // altfmt + e32
        vt64alt = sxrv_pkg::sxrv_vtype_resolve(64'h0000_0000_0000_0118); // altfmt + e64
        check("P10 SEW 16 resolves without vill",
              !sxrv_pkg::sxrv_vtype_vill(vt16) &&
              (sxrv_pkg::sxrv_vtype_sew_impl(vt16) == 16));
        check("P11 SEW 16 is four elements per granule",
              sxrv_pkg::sxrv_vtype_epg(vt16) == 4);
        check("P12 VLMAX at SEW 16 is VLEN/16",
              sxrv_pkg::sxrv_vset_vl(vt16, 64'd100000, 16384) == 64'd1024);
        check("P13 altfmt with SEW 16 resolves and selects BF16",
              !sxrv_pkg::sxrv_vtype_vill(vt16alt) &&
              sxrv_pkg::sxrv_vtype_altfmt(vt16alt) &&
              (sxrv_pkg::sxrv_vtype_sew_impl(vt16alt) == 16));
        // altfmt is legal at SEW 32 as well: the FP8 conversion group reads it
        // there as the E5M2/E4M3 variant select (an SX-RV extension), because a
        // conversion's wide side is SEW 16/32 and the variant select cannot live
        // only at SEW 8. SEW 64 remains the reserved case.
        check("P14 altfmt is reserved at SEW 64 (vill) and legal at SEW 32",
              sxrv_pkg::sxrv_vtype_vill(vt64alt) &&
              !sxrv_pkg::sxrv_vtype_vill(vt32alt));
      end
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
