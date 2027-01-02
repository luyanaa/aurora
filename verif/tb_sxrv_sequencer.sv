// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Directed test for the SX-RV sequencer: the 1i-2p contract, the 16-entry queue, the
// rename file, fence.v, dma.wait and the flush/kill path.
//
// Run: make -C verif sim

`timescale 1ns/1ps

module tb_sxrv_sequencer;

  import sxrv_pkg::*;
  import sxrv_int_pkg::*;

  localparam int unsigned LAT_VFU   = 4;
  localparam int unsigned LAT_MXU   = 6;
  localparam int unsigned LAT_SFU   = 3;
  localparam int unsigned LAT_HBLSU = 8;
  localparam int unsigned LAT_HOLSU = 10;
  localparam int unsigned LAT_DMA   = 5;

  logic clk = 1'b0;
  logic rst_n = 1'b0;

  int unsigned errors = 0;
  int unsigned checks = 0;
  int unsigned cycle  = 0;
  int unsigned accepts_expected = 0;

  always #5 clk = ~clk;

  // ---------------------------------------------------------------------------
  // DUT
  // ---------------------------------------------------------------------------
  logic             issue_valid;
  logic             issue_ready;
  logic [31:0]      issue_instr;
  logic [ID_W-1:0]  issue_id;
  logic             issue_accept;
  logic [63:0]      issue_rs1, issue_rs2;
  logic             issue_rs_valid;
  logic [63:0]      vl, vtype;
  logic [1:0]       seq_vxrm;
  logic             vl_valid;
  logic             kill_valid;
  logic [ID_W-1:0]  kill_id;
  logic             flush;

  logic             result_valid, result_ready;
  logic [ID_W-1:0]  result_id;
  logic [63:0]      result_data;
  logic [4:0]       result_rd;
  logic             result_we;

  logic             st_commit_valid;      // a store at the head may write memory
  logic [3:0]       st_commit_idx;
  logic [sxrv_pkg::XID_W-1:0] st_commit_xid;
  logic             fault_valid;
  logic [ID_W-1:0]  fault_id;
  logic [63:0]      fault_tval;
  logic [3:0]       fault_cause;
  logic [15:0]      fault_vstart;

  logic [DISP_PORTS-1:0] disp_valid, disp_ready, disp_fire;
  disp_req_t        disp_req [DISP_PORTS];
  logic [NUM_FU-1:0] done_valid;
  done_t            done [NUM_FU];
  logic [DMA_TAGS-1:0] dma_done;
  logic [DMA_TAGS-1:0] dma_fault, dma_kind, dma_ack;
  logic [4:0]         fflags;
  logic               fflags_clear;
  logic [4:0]         stub_flags;
  logic [15:0]        stub_vstart;

  logic busy, empty, full, barrier;
  logic [4:0] count;
  logic [7:0] free_pr;
  logic [31:0] perf_accept, perf_dispatch, perf_dual, perf_fence;

  // hold_i is the CV-X-IF shim's "not this cycle" input: it goes high for one cycle after every
  // acknowledgement, because the acknowledgement has to be taken before the next transaction can
  // start. It is a variable here rather than a constant so that T19 can exercise it.
  logic             hold_issue;
  logic [NUM_FU-1:0] fu_hold;
  logic [NUM_FU-1:0] fu_ready;
  logic [NUM_FU-1:0] fu_valid;
  disp_req_t         fu_req [NUM_FU];

  sxrv_sequencer dut (
      .clk_i             (clk),
      .rst_ni            (rst_n),
      .issue_valid_i     (issue_valid),
      .issue_ready_o     (issue_ready),
      .issue_instr_i     (issue_instr),
      .issue_id_i        (issue_id),
      .issue_accept_o    (issue_accept),
      .issue_rs1_i       (issue_rs1),
      .issue_rs2_i       (issue_rs2),
      .issue_rs_valid_i  (issue_rs_valid),
      // This bench has no scalar commit pipeline; the sequencer's default
      // COMMIT_HEAD_GATE=0 bypasses the external head check.
      .commit_head_cvxif_i(1'b0),
      .commit_head_id_i   ('0),
      .hold_i            (hold_issue),
      .vl_i              (vl),
      .vtype_i           (vtype),
      .vstart_i          (16'd0),
      .vl_valid_i        (vl_valid),
      .kill_valid_i      (kill_valid),
      .kill_id_i         (kill_id),
      .flush_i           (flush),
      .result_valid_o    (result_valid),
      .result_ready_i    (result_ready),
      .result_id_o       (result_id),
      .result_data_o     (result_data),
      .result_rd_o       (result_rd),
      .result_we_o       (result_we),
      .fault_valid_o     (fault_valid),
      .flush_o           (seq_flush),
      .fault_id_o        (fault_id),
      .fault_tval_o      (fault_tval),
      .fault_cause_o     (fault_cause),
      .fault_vstart_o    (fault_vstart),
      .fflags_o          (fflags),
      .fflags_clear_i    (fflags_clear),
      .vxsat_o           (),
      .vxsat_clear_i     (1'b0),
      .vxrm_o            (seq_vxrm),
      .disp_valid_o      (disp_valid),
      .disp_ready_i      (disp_ready),
      .disp_req_o        (disp_req),
      .disp_fire_o       (disp_fire),
      .done_valid_i      (done_valid),
      .done_i            (done),
      .dma_done_i        (dma_done),
      // No copy engine behind this bench: the completion bitmaps are driven by the test itself.
      .dma_fault_i       (dma_fault),
      .dma_kind_i        (dma_kind),
      .dma_ack_o         (dma_ack),
      .st_commit_valid_o (st_commit_valid),
      .st_commit_idx_o   (st_commit_idx),
      .st_commit_xid_o   (st_commit_xid),
      .busy_o            (busy),
      .empty_o           (empty),
      .full_o            (full),
      .count_o           (count),
      .free_pr_o         (free_pr),
      .pr_free_valid_o   (),
      .pr_free_id_o      (),
      .pr_alloc_valid_o  (),
      .pr_alloc_id_o     (),
      .barrier_o         (barrier),
      .perf_accept_o     (perf_accept),
      .perf_dispatch_o   (perf_dispatch),
      .perf_dual_o       (perf_dual),
      .perf_fence_stall_o(perf_fence),
      .perf_viq_raw_stall_o()
  );

  // ---------------------------------------------------------------------------
  // Function-unit fan-out: at most one request per unit per cycle by construction.
  // ---------------------------------------------------------------------------
  for (genvar f = 0; f < NUM_FU; f++) begin : gen_fu
    localparam int LAT = (f == 0) ? LAT_VFU : (f == 1) ? LAT_MXU : (f == 2) ? LAT_SFU :
                         (f == 3) ? LAT_HBLSU : (f == 4) ? LAT_HOLSU : LAT_DMA;
    assign fu_valid[f] = (disp_valid[0] && (disp_req[0].fu == fu_e'(f))) ||
                         (disp_valid[1] && (disp_req[1].fu == fu_e'(f)));
    assign fu_req[f]   = (disp_valid[0] && (disp_req[0].fu == fu_e'(f))) ? disp_req[0] : disp_req[1];

    if (f == int'(sxrv_pkg::FU_MXU)) begin : gen_mxu
      // The real null unit, not a stub: Phase 2 has no MXU, so vmmacc must reach a unit
      // that raises a precise fault. T12 in this testbench is the retirement test that
      // depends on it, and a stub that completes normally would test nothing.
      logic null_ready, null_done_valid;
      sxrv_pkg::done_t null_done;
      logic [31:0] null_perf;

      assign fu_ready[f] = null_ready && !fu_hold[f];

      sxrv_fu_null i_fu (
          .clk_i        (clk),
          .rst_ni       (rst_n),
          .flush_i      (1'b0),
          .disp_valid_i (fu_valid[f]),
          .disp_ready_o (null_ready),
          .disp_req_i   (fu_req[f]),
          .done_valid_o (null_done_valid),
          .done_o       (null_done),
          .perf_done_o  (null_perf)
      );
      assign done_valid[f] = null_done_valid;
      assign done[f]       = null_done;
    end else begin : gen_stub
      sxrv_fu_stub #(
          .LAT  (LAT),
          .FU_ID(8'(f))
      ) i_fu (
          .clk_i        (clk),
          .rst_ni       (rst_n),
          .hold_i       (fu_hold[f]),
          .valid_i      (fu_valid[f]),
          .ready_o      (fu_ready[f]),
          .req_i        (fu_req[f]),
          .flags_i      (stub_flags),
          .vstart_i     (stub_vstart),
          .done_valid_o (done_valid[f]),
          .done_o       (done[f])
      );
    end
  end

  always_comb begin
    disp_ready[0] = fu_ready[disp_req[0].fu];
    disp_ready[1] = fu_ready[disp_req[1].fu];
  end

  // ---------------------------------------------------------------------------
  // Monitors
  // ---------------------------------------------------------------------------
  int unsigned dispatch_time [256];
  logic [7:0]  leak_base;
  logic [7:0]  arch_base;
  bit          saw_fault;
  bit          saw_commit;
  bit          commit_at_head;
  logic [3:0]  commit_idx_s;
  logic        seq_flush;          // the sequencer's kill, exported for the units
  int unsigned flush_cycles;
  logic [7:0] fault_id_seen;
  logic [63:0] fault_tval_seen;
  logic [3:0]  fault_cause_seen;
  logic [15:0] fault_vstart_seen;
  int unsigned fault_events;
  int unsigned dma_ack_events;
  int unsigned result_events;
  logic [2:0]  last_dma_ack;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      saw_fault     <= 1'b0;
      fault_id_seen <= '0;
      fault_tval_seen <= '0;
      fault_cause_seen <= 4'd0;
      fault_vstart_seen <= '0;
      fault_events  <= 0;
      dma_ack_events <= 0;
      result_events <= 0;
      last_dma_ack  <= '0;
      flush_cycles  <= 0;
    end else begin
      if (fault_valid) begin
        saw_fault     <= 1'b1;
        fault_id_seen <= 8'(fault_id);
        fault_tval_seen <= fault_tval;
        fault_cause_seen <= fault_cause;
        fault_vstart_seen <= fault_vstart;
        fault_events  <= fault_events + 1;
      end
      if (|dma_ack) begin
        dma_ack_events <= dma_ack_events + 1;
        for (int unsigned t = 0; t < DMA_TAGS; t++)
          if (dma_ack[t]) last_dma_ack <= 3'(t);
      end
      if (result_valid && result_ready) result_events <= result_events + 1;
    end
    if (rst_n && seq_flush) flush_cycles <= flush_cycles + 1;
  end
  logic [4:0]  last_rd;
  logic [63:0] last_data;
  logic        last_we;
  logic [63:0] dis_vl;
  logic [7:0]  arch_v1;
  logic [7:0]  arch_v2;
  logic [7:0]  arch_v3;
  bit          saw_result_71;
  logic [63:0] result_data_71;
  logic [4:0]  result_rd_71;
  bit          saw_barrier;
  bit          saw_dual;
  // The dispatch packet's rename fields, kept by id: chaining is a statement about which physical
  // register a consumer reads and which one a producer wrote, so the bench has to be able to say
  // that they are the same register - not merely that the two instructions are adjacent.
  logic [sxrv_pkg::PR_BITS-1:0] disp_dst [256];
  logic [sxrv_pkg::PR_BITS-1:0] disp_src1 [256];
  logic [sxrv_pkg::PR_BITS-1:0] disp_src2 [256];

  always @(posedge clk) begin
    cycle <= cycle + 1;
    if (!rst_n) begin
      for (int unsigned i = 0; i < 256; i++) dispatch_time[i] <= 0;
      saw_result_71 <= 1'b0;
      result_data_71 <= '0;
      result_rd_71   <= '0;
      saw_barrier   <= 1'b0;
      saw_dual      <= 1'b0;
    end else begin
      for (int unsigned p = 0; p < DISP_PORTS; p++) begin
        if (disp_fire[p]) begin
          dispatch_time[disp_req[p].id] <= cycle;
          disp_dst[disp_req[p].id]      <= disp_req[p].pr_dst_g.r[0];
          disp_src1[disp_req[p].id]     <= disp_req[p].pr_src1;
          disp_src2[disp_req[p].id]     <= disp_req[p].pr_src2_g.r[0];
        end
      end
      if (perf_dual != 0) saw_dual <= 1'b1;
      if (barrier) saw_barrier <= 1'b1;
      if (result_valid && result_ready) begin
        last_rd   <= result_rd;
        last_data <= result_data;
        last_we   <= result_we;
      end
      for (int unsigned p = 0; p < DISP_PORTS; p++)
        if (disp_fire[p]) dis_vl <= disp_req[p].vl;
      if (result_valid && result_ready && result_id == 8'd71) begin
        saw_result_71 <= 1'b1;
        result_data_71 <= result_data;
        result_rd_71   <= result_rd;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Helpers
  // ---------------------------------------------------------------------------
  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL [%0t] %s", $time, name);
    end else begin
      $display("ok   [%0t] %s", $time, name);
    end
  endtask

  task automatic wait_cycles(input int unsigned n);
    repeat (n) @(posedge clk);
  endtask

  task automatic wait_empty(input int unsigned max_cycles);
    int unsigned n;
    n = 0;
    while (!empty && (n < max_cycles)) begin
      @(posedge clk);
      n++;
    end
  endtask

  task automatic wait_dispatch(input logic [ID_W-1:0] id, input int unsigned max_cycles);
    int unsigned n;
    n = 0;
    while ((dispatch_time[id] == 0) && (n < max_cycles)) begin
      @(posedge clk);
      n++;
    end
  endtask

  // Same handshake, with the scalar operands a configuration instruction consumes (AVL in
  // rs1, and for vsetvl the vtype in rs2).
  task automatic issue_rs(input logic [31:0] instr, input logic [ID_W-1:0] id,
                          input logic [63:0] rs1, input logic [63:0] rs2);
    issue_rs1 = rs1;
    issue_rs2 = rs2;
    issue(instr, id);
    issue_rs1 = '0;
    issue_rs2 = '0;
  endtask

  task automatic issue(input logic [31:0] instr, input logic [ID_W-1:0] id);
    int unsigned guard = 0;
    while (!issue_ready && (guard < 20000)) begin
      @(negedge clk);
      guard++;
    end
    if (guard >= 20000)
      $display("  issue: id=%0d never became ready (count=%0d empty=%0b free=%0d barrier=%0b seq=%0d)",
               id, count, empty, free_pr, barrier, dut.seq_cnt);
    issue_valid = 1'b1;
    issue_instr = instr;
    issue_id    = id;
    accepts_expected++;
    @(negedge clk);
    issue_valid = 1'b0;
  endtask

  // Encoders for the standard map (see sxrv_pkg; report 15 §15.3 for the table).
  // Generic vector load/store word, so a test can spell out the field it is exercising:
  // {nf, mew, mop[1:0], vm, rs2/lumop, rs1, width, vd/vs3, opcode}.
  function automatic logic [31:0] enc_ls(input logic [6:0] opc, input logic [2:0] nf,
                                         input logic mew, input logic [1:0] mop,
                                         input logic vm, input logic [4:0] field20,
                                         input logic [4:0] rs1, input logic [2:0] width,
                                         input logic [4:0] reg7);
    return {nf, mew, mop, vm, field20, rs1, width, reg7, opc};
  endfunction
  // Generic OP-V word: {funct6, vm, vs2, vs1, funct3, vd, opcode}.
  function automatic logic [31:0] enc_vfull(input logic [2:0] f3, input logic [5:0] f6,
                                            input logic vm, input logic [4:0] vd,
                                            input logic [4:0] vs1, input logic [4:0] vs2);
    return {f6, vm, vs2, vs1, f3, vd, sxrv_pkg::OPC_OP_V};
  endfunction
  // OP-V arithmetic, .vv and unmasked: funct3 = OPIVV is the format, funct6 the
  // operation. A vadd whose funct3 were 111 would be a vsetvli, which is exactly the
  // collision this map removes.
  function automatic logic [31:0] enc_opv(input logic [5:0] f6, input logic [4:0] vd,
                                          input logic [4:0] vs1, input logic [4:0] vs2);
    return enc_vfull(sxrv_pkg::F3_OPIVV, f6, 1'b1, vd, vs1, vs2);
  endfunction
  // vle64.v vd, (rs1): nf = 0, mew = 0, mop = 00, vm = 1, lumop = 00000, width = 111.
  function automatic logic [31:0] enc_load(input logic [4:0] vd, input logic [4:0] rs1);
    return enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1,
                  sxrv_pkg::LUMOP_NORMAL, rs1, sxrv_pkg::WIDTH_64, vd);
  endfunction
  // vse64.v vs3, (rs1): the data register is vs3, which is bits [11:7]; bits [24:20] are
  // the store sub-opcode (sumop), not a register.
  function automatic logic [31:0] enc_store(input logic [4:0] vs3, input logic [4:0] rs1);
    return enc_ls(sxrv_pkg::OPC_STORE_FP, 3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1,
                  sxrv_pkg::LUMOP_NORMAL, rs1, sxrv_pkg::WIDTH_64, vs3);
  endfunction
  // dma.2d: custom-1, funct3 = 001.
  function automatic logic [31:0] enc_dma(input logic [4:0] rd);
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'b0, 5'b0, sxrv_pkg::C1_DMA2D, rd,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction
  // dma.wait(tag): custom-1, funct3 = 010, tag in inst[17:15].
  function automatic logic [31:0] enc_dmawait(input logic [2:0] tag, input logic [4:0] rd);
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'b0, 2'b00, tag, sxrv_pkg::C1_DMA_WAIT, rd,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction
  // The three configuration instructions. vtypei in vsetvli occupies bits [30:20] and in
  // vsetivli bits [29:20], one bit per vtype bit starting at vtype[0]; vsetvl takes its vtype
  // from a scalar register and its AVL from rs1.
  function automatic logic [31:0] enc_vsetvli(input logic [4:0] rd, input logic [4:0] rs1,
                                              input logic [10:0] vtypei);
    return {1'b0, vtypei, rs1, sxrv_pkg::F3_CFG, rd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_vsetivli(input logic [4:0] rd, input logic [4:0] uimm,
                                               input logic [9:0] vtypei);
    return {2'b11, vtypei, uimm, sxrv_pkg::F3_CFG, rd, sxrv_pkg::OPC_OP_V};
  endfunction

  function automatic logic [31:0] enc_vsetvl(input logic [4:0] rd, input logic [4:0] rs1,
                                             input logic [4:0] rs2);
    return {7'b1000000, rs2, rs1, sxrv_pkg::F3_CFG, rd, sxrv_pkg::OPC_OP_V};
  endfunction

  // Standard indexed load: mop = 01, vm = 1, offsets in vs2, base in rs1.
  function automatic logic [31:0] enc_indexed_ls(input logic [6:0] opc, input logic [4:0] vd,
                                                 input logic [4:0] rs1, input logic [4:0] vs2);
    return {3'b000, 1'b0, sxrv_pkg::MOP_INDEXED, 1'b1, vs2, rs1, sxrv_pkg::WIDTH_64, vd, opc};
  endfunction

  // vtypei for SEW = 64, LMUL = 1, either tail/mask policy left at zero.
  localparam logic [10:0] VTYPEI_E64M1 = 11'b000_0_0_011_000;

  // fence.v: custom-0, funct3 = 111; no operands.
  // vmmacc.k32: custom-1 funct3 = 000 with k in [19:15]. Phase 2 has no MXU, so this is the
  // faulting operation the retirement tests use.
  function automatic logic [31:0] enc_vmmacc(input logic [4:0] vd, input logic [5:0] k);
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'b0, k[4:0], sxrv_pkg::C1_VMMACC, vd,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_fence();
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'b0, 5'b0, sxrv_pkg::C0_FENCE_V, 5'b0,
            sxrv_pkg::OPC_CUSTOM0};
  endfunction

  // vsfu: custom-0 freedom, funct6 sub-op, operand in vs2, vm=1.
  function automatic logic [31:0] enc_vsfu(input logic [5:0] subop, input logic [4:0] vd,
                                           input logic [4:0] vs2);
    return {subop, 1'b1, vs2, 5'b0, sxrv_pkg::C0_VSFU, vd, sxrv_pkg::OPC_CUSTOM0};
  endfunction

  // vmread: custom-1, funct3 = C1_VMREAD, vreg in [11:7], acc in [17:15], half in [20].
  function automatic logic [31:0] enc_vmread(input logic [4:0] vreg, input logic [2:0] acc,
                                             input logic half);
    return {6'd0, 1'b0, 3'd0, 1'b0, half, 2'd0, acc, sxrv_pkg::C1_VMREAD, vreg,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

  // vmpanel.v: custom-2, funct3 = C2_VMPANEL, source VRF register in [11:7], operand in [21]
  // (0 = A, 1 = B) and panel in [20]. Reserved bits [31:22] and [19:15] are zero.
  function automatic logic [31:0] enc_vmpanel(input logic [4:0] vreg, input logic operand,
                                              input logic panel);
    return {10'd0, operand, panel, 5'd0, sxrv_pkg::C2_VMPANEL, vreg, sxrv_pkg::OPC_CUSTOM2};
  endfunction

  // ---------------------------------------------------------------------------
  // Decode table
  // ---------------------------------------------------------------------------
  // The decode is a pure function, so the whole map can be checked here without any
  // simulation state and without the risk of a hang. This is the guard against the
  // defect class the v1 map exists to fix: an instruction that decodes to an operation
  // nobody meant it to.
  task automatic decode_table();
    decoded_t d;
    logic [31:0] w;
    begin
      // ------------------------------------------------------------ vector memory
      w = enc_load(5'd1, 5'd2);
      d = sxrv_decode(w);
      check("T0 vle64.v -> OP_VLD on the HBLSU",
            d.valid && (d.op == OP_VLD) && (d.fu == FU_HBLSU) && d.writes_vreg && (d.vd == 5'd1));
      // Strided forms and the masked *load* do not decode until the units implement them:
      // both used to execute as a different instruction with no indication that anything
      // was missing. The checks below are the contract, not an aspiration.
      //
      // A masked *store* is implemented and now decodes: the write strobes are gated element by
      // element, so vm = 0 is a real operation rather than a missing one. The check that used to
      // assert the opposite was the correct contract until the datapath existed, and this is the
      // replacement: the same instruction word must decode, carry the mask flag, and stay a store
      // with no destination allocation.
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'b000, 1'b0, sxrv_pkg::MOP_STRIDED,
                             1'b1, 5'd3, 5'd2, sxrv_pkg::WIDTH_64, 5'd1));
      check("T0 vlse64.v (mop = 10) is not decoded while the HBLSU ignores rs2", !d.valid);
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_STORE_FP, 3'b000, 1'b0, sxrv_pkg::MOP_STRIDED,
                             1'b1, 5'd3, 5'd2, sxrv_pkg::WIDTH_64, 5'd4));
      check("T0 vsse64.v (mop = 10) is not decoded", !d.valid);
      // Masked unit-stride and indexed forms both decode now: the HBLSU and HOLSU fetch
      // the packed mask from v0 before their element streams.
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'b000, 1'b0, sxrv_pkg::MOP_UNIT,
                             1'b0, sxrv_pkg::LUMOP_NORMAL, 5'd2, sxrv_pkg::WIDTH_64, 5'd1));
      check("T0 masked vle64.v (vm = 0) decodes as a masked load",
            d.valid && (d.op == sxrv_pkg::OP_VLD) && (d.fu == sxrv_pkg::FU_HBLSU) &&
            d.uses_mask && d.writes_vreg);
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_STORE_FP, 3'b000, 1'b0, sxrv_pkg::MOP_UNIT,
                             1'b0, sxrv_pkg::LUMOP_NORMAL, 5'd2, sxrv_pkg::WIDTH_64, 5'd4));
      check("T0 masked vse64.v (vm = 0) decodes as a masked store",
            d.valid && (d.op == sxrv_pkg::OP_VST) && (d.fu == sxrv_pkg::FU_HBLSU) &&
            d.uses_mask && !d.writes_vreg);
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_STORE_FP, 3'b000, 1'b0, sxrv_pkg::MOP_UNIT,
                             1'b1, sxrv_pkg::LUMOP_NORMAL, 5'd2, sxrv_pkg::WIDTH_64, 5'd4));
      check("T0 unmasked vse64.v (vm = 1) decodes with no mask", d.valid && !d.uses_mask);
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'b000, 1'b0, sxrv_pkg::MOP_INDEXED,
                             1'b0, 5'd3, 5'd2, sxrv_pkg::WIDTH_64, 5'd1));
      check("T0 masked vluxei64.v (vm = 0) decodes as a masked gather",
            d.valid && (d.op == OP_VGATHER) && (d.fu == sxrv_pkg::FU_HOLSU) &&
            d.uses_mask && d.writes_vreg && (d.vs2 == 5'd3));
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_STORE_FP, 3'b000, 1'b0, sxrv_pkg::MOP_INDEXED,
                             1'b0, 5'd3, 5'd2, sxrv_pkg::WIDTH_64, 5'd4));
      check("T0 masked vsuxei64.v (vm = 0) decodes as a masked scatter",
            d.valid && (d.op == OP_VSCATTER) && (d.fu == sxrv_pkg::FU_HOLSU) &&
            d.uses_mask && !d.writes_vreg);
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'b000, 1'b0, sxrv_pkg::MOP_INDEXED,
                             1'b1, 5'd3, 5'd2, sxrv_pkg::WIDTH_64, 5'd1));
      check("T0 vluxei64.v -> OP_VGATHER on the HOLSU",
            d.valid && (d.op == OP_VGATHER) && (d.fu == sxrv_pkg::FU_HOLSU) &&
            !d.uses_mask && (d.vs2 == 5'd3));
      d = sxrv_decode(enc_store(5'd4, 5'd2));
      check("T0 vse64.v -> OP_VST on the HBLSU with the data register in vs3",
            d.valid && (d.op == OP_VST) && (d.fu == FU_HBLSU) && (d.vd == 5'd4) &&
            !d.writes_vreg);
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_STORE_FP, 3'b000, 1'b0, sxrv_pkg::MOP_INDEXED,
                             1'b1, 5'd3, 5'd2, sxrv_pkg::WIDTH_64, 5'd4));
      check("T0 vsuxei64.v -> OP_VSCATTER on the HOLSU",
            d.valid && (d.op == OP_VSCATTER) && (d.fu == FU_HOLSU));
      check("T0 sxrv_is_mem(OP_VSCATTER)", sxrv_is_mem(OP_VSCATTER));
      // The forms no unit would reject must not decode.
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'b000, 1'b0, sxrv_pkg::MOP_ORDERED,
                             1'b1, 5'd3, 5'd2, sxrv_pkg::WIDTH_64, 5'd1));
      check("T0 indexed-ordered load is not decoded", !d.valid);
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'b001, 1'b0, sxrv_pkg::MOP_UNIT,
                             1'b1, sxrv_pkg::LUMOP_NORMAL, 5'd2, sxrv_pkg::WIDTH_64, 5'd1));
      check("T0 segment load (nf != 0) is not decoded", !d.valid);
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'b000, 1'b1, sxrv_pkg::MOP_UNIT,
                             1'b1, sxrv_pkg::LUMOP_NORMAL, 5'd2, sxrv_pkg::WIDTH_64, 5'd1));
      check("T0 mew = 1 is not decoded", !d.valid);
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'b000, 1'b0, sxrv_pkg::MOP_UNIT,
                             1'b1, sxrv_pkg::LUMOP_NORMAL, 5'd2, sxrv_pkg::WIDTH_32, 5'd1));
      // 32-bit widths used to be rejected here because no datapath had one. The lanes carry SEW 32
      // now, so the decode accepts the encoding and the *configuration* decides whether it is
      // legal - which is where RVV puts the constraint. The width the decoder must still reject is
      // the one no datapath will ever have before it exists: 8 and 16 bits.
      check("T0 32-bit width decodes to a unit-stride load",
            d.valid && (d.op == OP_VLD) && (d.fu == FU_HBLSU));
      // 16-bit widths decode now as well: SEW 16 is the FP16/BF16 element width and the
      // HBLSU serves it natively. The configuration still decides legality, exactly as
      // for 32 bits.
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'b000, 1'b0, sxrv_pkg::MOP_UNIT,
                             1'b1, sxrv_pkg::LUMOP_NORMAL, 5'd2, 3'b101, 5'd1));
      check("T0 16-bit width decodes to a unit-stride load",
            d.valid && (d.op == OP_VLD) && (d.fu == FU_HBLSU));
      d = sxrv_decode(enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'b000, 1'b0, sxrv_pkg::MOP_UNIT,
                             1'b1, 5'b01000, 5'd2, sxrv_pkg::WIDTH_64, 5'd1));
      check("T0 whole-register load (lumop != 0) is not decoded", !d.valid);

      // ------------------------------------------------------------ OP-V arithmetic
      d = sxrv_decode(enc_opv(sxrv_pkg::F6_VADD, 5'd1, 5'd2, 5'd3));
      check("T0 vadd.vv -> OP_VALU on the VFU", d.valid && (d.op == OP_VALU) && (d.fu == FU_VFU));
      d = sxrv_decode(enc_vfull(sxrv_pkg::F3_OPMVV, sxrv_pkg::F6_VMUL, 1'b1, 5'd1, 5'd2, 5'd3));
      check("T0 vmul.vv (OPMVV) -> OP_VALU and a multiply in the lane",
            d.valid && (d.op == OP_VALU) &&
            (sxrv_lane_ctrl(enc_vfull(sxrv_pkg::F3_OPMVV, sxrv_pkg::F6_VMUL, 1'b1,
                                      5'd1, 5'd2, 5'd3)).func == AF_MUL));
      w = enc_vfull(sxrv_pkg::F3_OPFVV, sxrv_pkg::F6_VFADD, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vfadd.vv and vadd.vv share funct6 and differ in funct3",
            (sxrv_decode(w).op == OP_VALU) && (sxrv_lane_ctrl(w).func == AF_FADD) &&
            (sxrv_lane_ctrl(enc_opv(sxrv_pkg::F6_VADD, 5'd1, 5'd2, 5'd3)).func == AF_ADD));
      // legal RVV that the datapath does not implement: valid, unit faults
      w = enc_vfull(sxrv_pkg::F3_OPFVV, sxrv_pkg::F6_VFDIV, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vfdiv.vv decodes as legal and has no datapath",
            sxrv_decode(w).valid && (sxrv_decode(w).op == OP_VALU) &&
            !sxrv_lane_supported(w));
      w = enc_vfull(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VADD, 1'b0, 5'd1, 5'd2, 5'd3);
      check("T0 masked vadd decodes as legal and is implemented in the masked datapath",
            sxrv_decode(w).valid && sxrv_decode(w).uses_mask &&
            sxrv_lane_supported(w) && sxrv_lane_ctrl(w).masked);
      w = enc_vfull(sxrv_pkg::F3_OPFVV, sxrv_pkg::F6_VFADD, 1'b0, 5'd1, 5'd2, 5'd3);
      check("T0 masked vfadd decodes as legal and has no masked datapath",
            sxrv_decode(w).valid && sxrv_decode(w).uses_mask && !sxrv_lane_supported(w));
      // The three formats of the integer group are one operation in three modes: the same
      // funct6, a different funct3, and a different source.
      w = enc_vfull(sxrv_pkg::F3_OPIVX, sxrv_pkg::F6_VADD, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vadd.vx is implemented, in the scalar-source mode",
            sxrv_decode(w).valid && (sxrv_decode(w).op == OP_VALU) &&
            sxrv_lane_supported(w) &&
            (sxrv_lane_ctrl(w).func == AF_ADD) &&
            (sxrv_lane_ctrl(w).src_mode == SM_VX));
      w = enc_vfull(sxrv_pkg::F3_OPIVI, sxrv_pkg::F6_VADD, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vadd.vi is implemented, in the immediate-source mode",
            sxrv_decode(w).valid && sxrv_lane_supported(w) &&
            (sxrv_lane_ctrl(w).func == AF_ADD) &&
            (sxrv_lane_ctrl(w).src_mode == SM_VI));
      // vrsub is the one subtraction that is not vsub: its result is vs1 - vs2.
      w = enc_vfull(sxrv_pkg::F3_OPIVX, sxrv_pkg::F6_VRSUB, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vrsub.vx is implemented and is not a plain subtract",
            sxrv_lane_supported(w) &&
            (sxrv_lane_ctrl(w).func == AF_RSUB) &&
            (sxrv_lane_ctrl(w).src_mode == SM_VX));
      // vsub has no .vi form and vrsub has no .vv form: those encodings are not RVV, and
      // answering "implemented" for them would execute something the specification does not
      // define.
      w = enc_vfull(sxrv_pkg::F3_OPIVI, sxrv_pkg::F6_VSUB, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vsub.vi is not an encoding the datapath implements", !sxrv_lane_supported(w));
      w = enc_vfull(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VRSUB, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vrsub.vv is not an encoding the datapath implements", !sxrv_lane_supported(w));
      // min and max are signed or unsigned on the same bit pattern, so the signedness is a
      // field of the control rather than a second operation.
      w = enc_vfull(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VMIN, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vmin.vv is a signed minimum",
            sxrv_lane_supported(w) && (sxrv_lane_ctrl(w).func == AF_MIN) &&
            sxrv_lane_ctrl(w).signed_op);
      w = enc_vfull(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VMINU, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vminu.vv is an unsigned minimum",
            sxrv_lane_supported(w) && (sxrv_lane_ctrl(w).func == AF_MIN) &&
            !sxrv_lane_ctrl(w).signed_op);
      w = enc_vfull(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VMAX, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vmax.vv is a signed maximum",
            sxrv_lane_supported(w) && (sxrv_lane_ctrl(w).func == AF_MAX) &&
            sxrv_lane_ctrl(w).signed_op);
      w = enc_vfull(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VMAXU, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vmaxu.vv is an unsigned maximum",
            sxrv_lane_supported(w) && (sxrv_lane_ctrl(w).func == AF_MAX) &&
            !sxrv_lane_ctrl(w).signed_op);
      // The shifts are in the same funct6 space as the multiplies, and the two are told apart
      // by the format: vmul is OPMVV, vsll is OPIVV.
      w = enc_vfull(sxrv_pkg::F3_OPIVI, sxrv_pkg::F6_VSLL, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vsll.vi is implemented and shifts left",
            sxrv_lane_supported(w) && (sxrv_lane_ctrl(w).func == AF_SLL));
      w = enc_vfull(sxrv_pkg::F3_OPIVX, sxrv_pkg::F6_VSRA, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vsra.vx is implemented and shifts right arithmetically",
            sxrv_lane_supported(w) && (sxrv_lane_ctrl(w).func == AF_SRA));
      // The .vx and .vi formats do not name a vector register in the vs1 field, so the queue
      // must not invent a dependency on whichever register the number happens to name.
      check("T0 the vs1 field of a .vx instruction is not a vector register",
            !sxrv_src1_is_vreg(enc_vfull(sxrv_pkg::F3_OPIVX, sxrv_pkg::F6_VADD, 1'b1,
                                         5'd1, 5'd2, 5'd3)));
      check("T0 the vs1 field of a .vi instruction is not a vector register",
            !sxrv_src1_is_vreg(enc_vfull(sxrv_pkg::F3_OPIVI, sxrv_pkg::F6_VADD, 1'b1,
                                         5'd1, 5'd2, 5'd3)));
      check("T0 the vs1 field of a .vv instruction is a vector register",
            sxrv_src1_is_vreg(enc_opv(sxrv_pkg::F6_VADD, 5'd1, 5'd2, 5'd3)));
      // A masked .vx is legal RVV and reaches the same masked integer datapath as .vv.
      w = enc_vfull(sxrv_pkg::F3_OPIVX, sxrv_pkg::F6_VADD, 1'b0, 5'd1, 5'd2, 5'd3);
      check("T0 masked vadd.vx decodes as legal and is implemented",
            sxrv_decode(w).valid && sxrv_decode(w).uses_mask &&
            sxrv_lane_supported(w) && sxrv_lane_ctrl(w).masked);
      // Masked non-mask-destination instructions may not write v0 (the mask source).
      w = enc_vfull(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VADD, 1'b0, 5'd0, 5'd1, 5'd2);
      check("T0 masked vadd.vv with vd=v0 is rejected",
            sxrv_decode(w).valid && sxrv_decode(w).uses_mask && !sxrv_lane_supported(w));
      w = enc_vfull(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VMSEQ, 1'b0, 5'd0, 5'd1, 5'd2);
      check("T0 masked vmseq.vv with vd=v0 is legal",
            sxrv_decode(w).valid && sxrv_decode(w).uses_mask &&
            sxrv_lane_supported(w) && sxrv_lane_ctrl(w).mask_dest);
      w = enc_vfull(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VADD, 1'b0, 5'd1, 5'd1, 5'd2);
      check("T0 masked vadd.vv with vd=v1 is legal",
            sxrv_decode(w).valid && sxrv_lane_supported(w));
      w = enc_vfull(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VADD, 1'b0, 5'd1, 5'd0, 5'd2);
      check("T0 masked vadd.vv reading vs1=v0 is legal",
            sxrv_decode(w).valid && sxrv_lane_supported(w));
      // Masked arithmetic merges unselected active elements from the old destination under
      // vma = 0, and merges the tail from it under vta = 0; only vta = 1 with vma = 1 has no
      // merge source at all.
      check("T0 a masked vadd with vta=1 and vma=1 does not read vd",
            !sxrv_reads_vd(w, 1'b1, '0, 1'b1));
      check("T0 a masked vadd under vma = 0 reads vd",
            sxrv_reads_vd(w, 1'b1, '0, 1'b0));
      check("T0 a masked vadd with vta=0 and vma=1 reads vd for the tail",
            sxrv_reads_vd(w, 1'b0, '0, 1'b1));

      // ------------------------------------------------------------ configuration
      // vsetvli x1, x2, e64, m1, tu, mu  = 0x018170d7 (assembler-verified)
      // vsetivli x1, 4, e64, m1, tu, mu  = 0xc18270d7
      // vsetvl x1, x2, x3                = 0x803170d7
      // A configuration instruction writes no vector register and *does* write its scalar rd
      // (with vl): that second half used to be asserted as "wb = 0", which was the correct
      // contract while the CSR file did not exist.
      check("T0 vsetvli -> OP_VSETVL, no vector write, rd written",
            sxrv_decode(32'h018170d7).valid && (sxrv_decode(32'h018170d7).op == OP_VSETVL) &&
            !sxrv_decode(32'h018170d7).writes_vreg && sxrv_decode(32'h018170d7).wb &&
            sxrv_decode(32'h018170d7).is_vsetvl && (sxrv_decode(32'h018170d7).rd == 5'd1));
      check("T0 vsetivli -> OP_VSETVL, no vector write, rd written",
            sxrv_decode(32'hc18270d7).valid && (sxrv_decode(32'hc18270d7).op == OP_VSETVL) &&
            !sxrv_decode(32'hc18270d7).writes_vreg && sxrv_decode(32'hc18270d7).wb);
      check("T0 vsetvl -> OP_VSETVL, no vector write, rd written",
            sxrv_decode(32'h803170d7).valid && (sxrv_decode(32'h803170d7).op == OP_VSETVL) &&
            !sxrv_decode(32'h803170d7).writes_vreg && sxrv_decode(32'h803170d7).wb);
      // ... and writing x0 is not a write. rd is bits [11:7], so vsetvli x0 is 0x01817057.
      check("T0 vsetvli x0 has no scalar writeback",
            sxrv_decode(32'h01817057).is_vsetvl && !sxrv_decode(32'h01817057).wb &&
            (sxrv_decode(32'h01817057).rd == 5'd0));
      // 1011 in bits [31:30] is not a configuration instruction and is not RVV at all.
      check("T0 funct3 = 111 with bits [31:30] = 10 is not decoded",
            !sxrv_decode(32'hA03170d7).valid);

      // ------------------------------------------------------------ custom spaces
      check("T0 vrec.vv -> OP_VREC",
            sxrv_decode({sxrv_pkg::F6_VREC_VV, 1'b1, 5'd2, 5'd1, sxrv_pkg::C0_VREC, 5'd0,
                         sxrv_pkg::OPC_CUSTOM0}).op == OP_VREC);
      check("T0 vscan -> OP_VSCAN",
            sxrv_decode({sxrv_pkg::F6_CUSTOM, 1'b1, 5'd2, 5'd1, sxrv_pkg::C0_VSCAN, 5'd0,
                         sxrv_pkg::OPC_CUSTOM0}).op == OP_VSCAN);
      d = sxrv_decode({sxrv_pkg::F6_CUSTOM, 1'b0, 5'd0, 2'b00, 3'd5, sxrv_pkg::C1_DMA_WAIT,
                       5'd7, sxrv_pkg::OPC_CUSTOM1});
      check("T0 dma.wait(tag = 5) -> OP_DMA_WAIT with the tag decoded",
            d.valid && (d.op == OP_DMA_WAIT) && (d.dma_tag == 3'd5) && d.wb);
      check("T0 fence.v -> OP_FENCE_V",
            sxrv_decode(enc_fence()).valid && (sxrv_decode(enc_fence()).op == OP_FENCE_V));
      check("T0 dma.2d -> OP_DMA2D on the DMA unit",
            sxrv_decode(enc_dma(5'd0)).valid && (sxrv_decode(enc_dma(5'd0)).op == OP_DMA2D) &&
            (sxrv_decode(enc_dma(5'd0)).fu == FU_DMA));
      d = sxrv_decode({sxrv_pkg::F6_CUSTOM, 1'b0, 5'd0, 5'd0, sxrv_pkg::C1_VRGACC, 5'd0,
                       sxrv_pkg::OPC_CUSTOM1});
      check("T0 vrgather.acc -> OP_VGATHER on the HOLSU without a vector write",
            d.valid && (d.op == OP_VGATHER) && (d.fu == FU_HOLSU) && !d.writes_vreg);
      // VRF -> matrix operand panel transfer: custom-2 (0x5B), funct3 = 000. The source
      // register is in vd (no destination allocation), the operand and panel bits are re-read
      // by the MXU off the instruction word exactly as vmmacc's fields are.
      d = sxrv_decode(enc_vmpanel(5'd12, 1'b0, 1'b1));
      check("T0 vmpanel.v -> OP_VMPANEL on the MXU, source register in vd, no vreg write",
            d.valid && (d.op == OP_VMPANEL) && (d.fu == FU_MXU) && !d.writes_vreg &&
            (d.vd == 5'd12) && (d.vs1 == 5'd0) && (d.vs2 == 5'd0) &&
            !d.uses_mask && !d.wb);
      check("T0 vmpanel.v is ordered as a memory/matrix source consumer",
            sxrv_is_v2p(OP_VMPANEL) && !sxrv_is_bridge(OP_VMPANEL) &&
            sxrv_is_mem(OP_VMPANEL) && sxrv_is_acc(OP_VMPANEL) &&
            sxrv_needs_commit(OP_VMPANEL) && !sxrv_uses_vrf_sources(OP_VMPANEL) &&
            sxrv_reads_vd(enc_vmpanel(5'd12, 1'b0, 1'b1), 1'b1, '0, 1'b1));
      d = sxrv_decode({sxrv_pkg::F6_VF8CVTW_F16, 1'b0, 5'd0, 5'd0,
                       sxrv_pkg::C2_FP8CVT, 5'd0, sxrv_pkg::OPC_CUSTOM2});
      check("T0 custom-2 funct3 = 001 with an FP8 sub-op is the SFU conversion group",
            d.valid && (d.op == OP_VSFU) && (d.fu == FU_SFU) && d.uses_mask &&
            d.writes_vreg && sxrv_is_fp8cvt({sxrv_pkg::F6_VF8CVTW_F16, 1'b0, 5'd0, 5'd0,
                                              sxrv_pkg::C2_FP8CVT, 5'd0, sxrv_pkg::OPC_CUSTOM2}));
      // Segmented reduce + broadcast group: custom-2 (0x5B), funct3 = 010. Its sub-ops
      // are classified as XOP_SEGRED and the unit checks SEW/LMUL/vta/vm/vl precisely.
      d = sxrv_decode({sxrv_pkg::F6_SEGMAXU, 1'b1, 5'd1, 5'd0,
                       sxrv_pkg::C2_SEGRED, 5'd2, sxrv_pkg::OPC_CUSTOM2});
      check("T0 custom-2 funct3 = 010 with a segmented sub-op is the VFU segmented group",
            d.valid && (d.op == OP_VALU) && (d.fu == FU_VFU) && d.writes_vreg &&
            !d.uses_mask && (d.vs1 == 5'd0));
      d = sxrv_decode({10'd0, 1'b0, 1'b0, 5'd0, 3'd3, 5'd0, sxrv_pkg::OPC_CUSTOM2});
      check("T0 custom-2 with an unassigned funct3 is not decoded", !d.valid);
      check("T0 an all-zero word is not a vector instruction", !sxrv_decode(32'h0).valid);

      // ------------------------------------------------------------ reads_vd
      w = enc_vfull(sxrv_pkg::F3_OPFVV, sxrv_pkg::F6_VFMACC, 1'b1, 5'd1, 5'd2, 5'd3);
      check("T0 vfmacc reads vd under either tail policy",
            sxrv_reads_vd(w, 1'b0) && sxrv_reads_vd(w, 1'b1));
      w = enc_opv(sxrv_pkg::F6_VADD, 5'd1, 5'd2, 5'd3);
      check("T0 vadd reads vd only when the tail is undisturbed (vta = 0)",
            sxrv_reads_vd(w, 1'b0) && !sxrv_reads_vd(w, 1'b1));
      check("T0 a store reads the register in its vs3 field", sxrv_reads_vd(enc_store(5'd4, 5'd2), 1'b0));
      check("T0 a load does not read vd when the tail is agnostic",
            !sxrv_reads_vd(enc_load(5'd1, 5'd2), 1'b1));
      // A masked load under vma = 0 copies the cleared elements out of the old destination, so it is a
      // reader of vd even when the tail is agnostic - the dependency a rename-free queue has to keep.
      w = enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'd0, 1'b0, sxrv_pkg::MOP_UNIT, 1'b0, 5'd0, 5'd2,
                 sxrv_pkg::WIDTH_64, 5'd1);
      check("T0 a masked load under vma = 0 reads vd", sxrv_reads_vd(w, 1'b1, '0, 1'b0));
      check("T0 a masked load under vma = 1 does not read vd", !sxrv_reads_vd(w, 1'b1, '0, 1'b1));
      w = enc_ls(sxrv_pkg::OPC_LOAD_FP, 3'd0, 1'b0, sxrv_pkg::MOP_INDEXED, 1'b0, 5'd3, 5'd2,
                 sxrv_pkg::WIDTH_64, 5'd1);
      check("T0 a masked gather under vma = 0 reads vd", sxrv_reads_vd(w, 1'b1, '0, 1'b0));
      check("T0 a masked gather under vma = 1 does not read vd",
            !sxrv_reads_vd(w, 1'b1, '0, 1'b1));
      // Masked SFU primitives and FP8 conversions decode with the mask flag;
      // the table-directory encodings remain unmasked-only.
      w = {6'd3, 1'b0, 5'd8, 5'b0, sxrv_pkg::C0_VSFU, 5'd4, sxrv_pkg::OPC_CUSTOM0};
      d = sxrv_decode(w);
      check("T0 masked vsfu decodes with uses_mask and writes vreg",
            d.valid && (d.op == sxrv_pkg::OP_VSFU) && (d.fu == sxrv_pkg::FU_SFU) &&
            d.uses_mask && d.writes_vreg);
      check("T0 masked vsfu reads vd under vma = 0", sxrv_reads_vd(w, 1'b1, '0, 1'b0));
      check("T0 masked vsfu does not read vd under vma = 1",
            !sxrv_reads_vd(w, 1'b1, '0, 1'b1));
      d = sxrv_decode(enc_vsfu(6'd3, 5'd4, 5'd8));
      check("T0 unmasked vsfu decodes without the mask flag",
            d.valid && (d.op == sxrv_pkg::OP_VSFU) && !d.uses_mask);
      w = {sxrv_pkg::F6_VF8CVTW_F32, 1'b0, 5'd2, 5'd0,
           sxrv_pkg::C2_FP8CVT, 5'd4, sxrv_pkg::OPC_CUSTOM2};
      d = sxrv_decode(w);
      check("T0 masked FP8 conversion decodes with a v0 mask dependency",
            d.valid && (d.op == sxrv_pkg::OP_VSFU) && d.uses_mask);
      check("T0 masked FP8 conversion reads vd under vma = 0",
            sxrv_reads_vd(w, 1'b1, '0, 1'b0));
      check("T0 masked FP8 conversion reads vd for vta = 0 tail",
            sxrv_reads_vd(w, 1'b0, '0, 1'b1));
      check("T0 masked FP8 conversion does not read vd under vma = 1/vta = 1",
            !sxrv_reads_vd(w, 1'b1, '0, 1'b1));
      check("T0 masked FP8 conversion reads vd for nonzero vstart",
            sxrv_reads_vd(w, 1'b1, '0, 1'b1, 1'b1));
    end
  endtask

  // ---------------------------------------------------------------------------
  // Encodings from the toolchain, not from this testbench
  // ---------------------------------------------------------------------------
  // Every other decode check in this file uses an encoder written here, so it can only prove
  // that the decoder agrees with the person who wrote both. These words come out of clang's
  // RISC-V assembler for RV64GCV, which is what the first Spike differential run would compare
  // against anyway. Regenerate with:
  //
  //   clang --target=riscv64-unknown-elf -march=rv64gcv -mabi=lp64d -c t.S -o t.o
  //   readelf -x .text t.o          # the dump is little-endian; reverse the bytes per word
  //
  // clang 19 (Debian 19.1.7) requires the explicit `ta, ma` policy suffix: the two-field
  // `vsetvli t0, a0, e64, m1` form is rejected by this assembler, which is worth knowing because
  // the older form is what most RVV examples still show.
  task automatic decode_toolchain();
    logic [31:0] w;
    begin
      // vsetvli t0, a0, e64, m1, ta, ma
      check("TC vsetvli (ta, ma) -> OP_VSETVL writing rd",
            sxrv_decode(32'h0d8572d7).is_vsetvl && sxrv_decode(32'h0d8572d7).wb &&
            (sxrv_decode(32'h0d8572d7).rd == 5'd5));
      check("TC that vsetvli carries vtypei = 0xD8 and resolves without vill",
            (sxrv_vset_vtypei(32'h0d8572d7, 64'h0) == 64'hD8) &&
            (sxrv_vtype_resolve(64'hD8) == 64'hD8));
      // vsetivli t0, 4, e64, m1, ta, ma
      check("TC vsetivli -> OP_VSETVL with a 4-bit immediate AVL",
            sxrv_decode(32'hcd8272d7).is_vsetvl &&
            (sxrv_vset_avl(32'hcd8272d7, 64'h0) == 64'd4));
      // vsetvl t0, a0, a1
      check("TC vsetvl -> OP_VSETVL", sxrv_decode(32'h80b572d7).is_vsetvl);
      // Reserved vtype bits: vsetvl must pass the whole register to the resolver, and the
      // resolver must turn reserved bits into vill instead of silently truncating them.
      check("TC vsetvl carries all rs2 bits to the resolver",
            sxrv_vset_vtypei(32'h80b572d7, 64'h0000_0000_0000_0218) == 64'h0000_0000_0000_0218);
      check("TC reserved vtype bit 9 sets vill and clears every other bit",
            sxrv_vtype_resolve(64'h0000_0000_0000_0218) == sxrv_pkg::VTYPE_VILL);
      check("TC reserved vtype bit 62 sets vill and clears every other bit",
            sxrv_vtype_resolve(64'h4000_0000_0000_0018) == sxrv_pkg::VTYPE_VILL);
      check("TC writing the vill bit through vtypei also produces vill alone",
            sxrv_vtype_resolve(64'h8000_0000_0000_0018) == sxrv_pkg::VTYPE_VILL);
      // The specification requires all XLEN-1 low bits of vtype to be zero when vill is set.
      check("TC reserved vsew encoding 100 produces vill alone (0x020)",
            sxrv_vtype_resolve(64'h0000_0000_0000_0020) == sxrv_pkg::VTYPE_VILL);
      check("TC reserved vlmul encoding 100 produces vill alone (0x01c)",
            sxrv_vtype_resolve(64'h0000_0000_0000_001c) == sxrv_pkg::VTYPE_VILL);
      check("TC integral LMUL=2 resolves legally at SEW64 (0x019)",
            sxrv_vtype_resolve(64'h0000_0000_0000_0019) == 64'h19);
      check("TC altfmt at SEW 64 produces vill alone (0x118)",
            sxrv_vtype_resolve(64'h0000_0000_0000_0118) == sxrv_pkg::VTYPE_VILL);
      check("TC resolver is idempotent on a vill result",
            sxrv_vtype_resolve(sxrv_vtype_resolve(64'h0000_0000_0000_0218)) ==
            sxrv_vtype_resolve(64'h0000_0000_0000_0218));
      check("TC fractional LMUL=1/2 at SEW64 sets vill (0x01f)",
            sxrv_vtype_resolve(64'h0000_0000_0000_001f) == sxrv_pkg::VTYPE_VILL);
      // vle64.v v1, (a1)
      check("TC vle64.v -> OP_VLD on the HBLSU, vd = v1, rs1 = a1",
            sxrv_decode(32'h0205f087).valid && (sxrv_decode(32'h0205f087).op == OP_VLD) &&
            (sxrv_decode(32'h0205f087).fu == FU_HBLSU) &&
            sxrv_decode(32'h0205f087).writes_vreg &&
            (sxrv_decode(32'h0205f087).vd == 5'd1) && (sxrv_decode(32'h0205f087).vs1 == 5'd11));
      // vle64.v v1, (a1), v0.t   - a masked load, which no unit implements
      // This is the assembler's own encoding of a masked vle64.v; it is a real operation now, and
      // what the check has to prove is that the decode says so.
      check("TC masked vle64.v decodes as a masked load",
            sxrv_decode(32'h0005f087).valid && sxrv_decode(32'h0005f087).uses_mask);
      // vle32.v v2, (a1)        - SEW = 32, which the lanes now carry. The *word* is legal; whether
      // it may execute is a property of vtype, not of the encoding.
      check("TC vle32.v decodes to OP_VLD on the HBLSU",
            sxrv_decode(32'h0205e107).valid && (sxrv_decode(32'h0205e107).op == OP_VLD) &&
            (sxrv_decode(32'h0205e107).fu == FU_HBLSU));
      // vle16.v v2, (a1)        - SEW = 16, served natively since the FP16/BF16 memory path
      check("TC vle16.v decodes to OP_VLD on the HBLSU",
            sxrv_decode(32'h0205d107).valid && (sxrv_decode(32'h0205d107).op == OP_VLD) &&
            (sxrv_decode(32'h0205d107).fu == FU_HBLSU));
      // vadd.vv v2, v1, v1
      check("TC vadd.vv -> OP_VALU and an integer add in the lane",
            sxrv_decode(32'h02108157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h02108157).func == AF_ADD));
      // vadd.vx v2, v1, a0
      check("TC vadd.vx -> OP_VALU, an integer add and the scalar source",
            sxrv_decode(32'h02154157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h02154157).func == AF_ADD) &&
            (sxrv_lane_ctrl(32'h02154157).src_mode == SM_VX));
      // vadd.vi v2, v1, 5
      check("TC vadd.vi -> OP_VALU, an integer add and the immediate source",
            sxrv_decode(32'h0212b157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h0212b157).func == AF_ADD) &&
            (sxrv_lane_ctrl(32'h0212b157).src_mode == SM_VI));
      // vsub.vx v2, v1, a0
      check("TC vsub.vx -> OP_VALU and a subtract in the lane",
            sxrv_decode(32'h0a154157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h0a154157).func == AF_SUB));
      // vrsub.vx v2, v1, a0
      check("TC vrsub.vx -> OP_VALU and the reversed subtract",
            sxrv_decode(32'h0e154157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h0e154157).func == AF_RSUB));
      // vrsub.vi v2, v1, 5
      check("TC vrsub.vi -> OP_VALU, the reversed subtract and the immediate source",
            sxrv_decode(32'h0e12b157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h0e12b157).func == AF_RSUB) &&
            (sxrv_lane_ctrl(32'h0e12b157).src_mode == SM_VI));
      // vsll.vi v2, v1, 5
      check("TC vsll.vi -> OP_VALU, a left shift and the immediate source",
            sxrv_decode(32'h9612b157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h9612b157).func == AF_SLL) &&
            (sxrv_lane_ctrl(32'h9612b157).src_mode == SM_VI));
      // vsrl.vi v2, v1, 5
      check("TC vsrl.vi -> OP_VALU, a logical right shift and the immediate source",
            sxrv_decode(32'ha212b157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'ha212b157).func == AF_SRL) &&
            (sxrv_lane_ctrl(32'ha212b157).src_mode == SM_VI));
      // vsra.vx v2, v1, a0
      check("TC vsra.vx -> OP_VALU, an arithmetic right shift and the scalar source",
            sxrv_decode(32'ha6154157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'ha6154157).func == AF_SRA) &&
            (sxrv_lane_ctrl(32'ha6154157).src_mode == SM_VX));
      // vmin.vv v2, v1, v3
      check("TC vmin.vv -> OP_VALU and a signed minimum",
            sxrv_decode(32'h16118157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h16118157).func == AF_MIN) &&
            sxrv_lane_ctrl(32'h16118157).signed_op);
      // vminu.vv v2, v1, v3
      check("TC vminu.vv -> OP_VALU and an unsigned minimum",
            sxrv_decode(32'h12118157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h12118157).func == AF_MIN) &&
            !sxrv_lane_ctrl(32'h12118157).signed_op);
      // vmax.vv v2, v1, v3
      check("TC vmax.vv -> OP_VALU and a signed maximum",
            sxrv_decode(32'h1e118157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h1e118157).func == AF_MAX) &&
            sxrv_lane_ctrl(32'h1e118157).signed_op);
      // vmaxu.vv v2, v1, v3
      check("TC vmaxu.vv -> OP_VALU and an unsigned maximum",
            sxrv_decode(32'h1a118157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h1a118157).func == AF_MAX) &&
            !sxrv_lane_ctrl(32'h1a118157).signed_op);
      // vmv.v.v v2, v1
      check("TC vmv.v.v -> OP_VALU and a move of the vector source",
            sxrv_decode(32'h5e008157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h5e008157).func == AF_MOVE) &&
            (sxrv_lane_ctrl(32'h5e008157).src_mode == SM_VV));
      // vmv.v.x v2, a0
      check("TC vmv.v.x -> OP_VALU, a move and the scalar source",
            sxrv_decode(32'h5e054157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h5e054157).func == AF_MOVE) &&
            (sxrv_lane_ctrl(32'h5e054157).src_mode == SM_VX));
      // vmv.v.i v2, 5
      check("TC vmv.v.i -> OP_VALU, a move and the immediate source",
            sxrv_decode(32'h5e02b157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h5e02b157).func == AF_MOVE) &&
            (sxrv_lane_ctrl(32'h5e02b157).src_mode == SM_VI));
      // vand.vx v2, v1, a0
      check("TC vand.vx -> OP_VALU, an and and the scalar source",
            sxrv_decode(32'h26154157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h26154157).func == AF_AND) &&
            (sxrv_lane_ctrl(32'h26154157).src_mode == SM_VX));
      // vmseq.vv v2, v1, v3
      check("TC vmseq.vv -> OP_VALU, an equality comparison and a mask destination",
            sxrv_decode(32'h62118157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h62118157).func == AF_MSEQ) &&
            sxrv_lane_ctrl(32'h62118157).mask_dest &&
            sxrv_is_mask_dest(32'h62118157));
      // vmsne.vv v2, v1, v3
      check("TC vmsne.vv -> OP_VALU, an inequality comparison and a mask destination",
            sxrv_decode(32'h66118157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h66118157).func == AF_MSNE) &&
            sxrv_lane_ctrl(32'h66118157).mask_dest);
      // vmslt.vv v2, v1, v3
      check("TC vmslt.vv -> OP_VALU, a signed less-than and a mask destination",
            sxrv_decode(32'h6e118157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h6e118157).func == AF_MSLT) &&
            sxrv_lane_ctrl(32'h6e118157).mask_dest);
      // vmsltu.vv v2, v1, v3
      check("TC vmsltu.vv -> OP_VALU, an unsigned less-than and a mask destination",
            sxrv_decode(32'h6a118157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h6a118157).func == AF_MSLTU) &&
            sxrv_lane_ctrl(32'h6a118157).mask_dest);
      // vmsle.vv v2, v1, v3
      check("TC vmsle.vv -> OP_VALU, a signed less-or-equal and a mask destination",
            sxrv_decode(32'h76118157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h76118157).func == AF_MSLE) &&
            sxrv_lane_ctrl(32'h76118157).mask_dest);
      // vmsleu.vv v2, v1, v3
      check("TC vmsleu.vv -> OP_VALU, an unsigned less-or-equal and a mask destination",
            sxrv_decode(32'h72118157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h72118157).func == AF_MSLEU) &&
            sxrv_lane_ctrl(32'h72118157).mask_dest);
      // The compare group has a .vx form for every member and a .vi form for four of them,
      // and in both the second operand is not a vector: it is a scalar or an immediate.
      // vmslt.vx v2, v1, a0
      check("TC vmslt.vx -> OP_VALU, a signed less-than against a scalar and a mask destination",
            sxrv_decode(32'h6e154157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h6e154157).func == AF_MSLT) &&
            (sxrv_lane_ctrl(32'h6e154157).src_mode == SM_VX) &&
            sxrv_lane_ctrl(32'h6e154157).mask_dest &&
            sxrv_is_mask_dest(32'h6e154157));
      // vmsltu.vx v2, v1, a0
      check("TC vmsltu.vx -> OP_VALU, an unsigned less-than against a scalar",
            sxrv_decode(32'h6a154157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h6a154157).func == AF_MSLTU) &&
            (sxrv_lane_ctrl(32'h6a154157).src_mode == SM_VX) &&
            sxrv_lane_ctrl(32'h6a154157).mask_dest);
      // vmsle.vx v2, v1, a0
      check("TC vmsle.vx -> OP_VALU, a signed less-or-equal against a scalar",
            sxrv_decode(32'h76154157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h76154157).func == AF_MSLE) &&
            (sxrv_lane_ctrl(32'h76154157).src_mode == SM_VX) &&
            sxrv_lane_ctrl(32'h76154157).mask_dest);
      // vmsleu.vx v2, v1, a0
      check("TC vmsleu.vx -> OP_VALU, an unsigned less-or-equal against a scalar",
            sxrv_decode(32'h72154157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h72154157).func == AF_MSLEU) &&
            (sxrv_lane_ctrl(32'h72154157).src_mode == SM_VX) &&
            sxrv_lane_ctrl(32'h72154157).mask_dest);
      // vmseq.vi v2, v1, 5
      check("TC vmseq.vi -> OP_VALU, an equality comparison against an immediate",
            sxrv_decode(32'h6212b157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h6212b157).func == AF_MSEQ) &&
            (sxrv_lane_ctrl(32'h6212b157).src_mode == SM_VI) &&
            sxrv_lane_ctrl(32'h6212b157).mask_dest &&
            sxrv_is_mask_dest(32'h6212b157));
      // vmsne.vi v2, v1, 5
      check("TC vmsne.vi -> OP_VALU, an inequality comparison against an immediate",
            sxrv_decode(32'h6612b157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h6612b157).func == AF_MSNE) &&
            (sxrv_lane_ctrl(32'h6612b157).src_mode == SM_VI) &&
            sxrv_lane_ctrl(32'h6612b157).mask_dest);
      // vmsle.vi v2, v1, 5
      check("TC vmsle.vi -> OP_VALU, a signed less-or-equal against an immediate",
            sxrv_decode(32'h7612b157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h7612b157).func == AF_MSLE) &&
            (sxrv_lane_ctrl(32'h7612b157).src_mode == SM_VI) &&
            sxrv_lane_ctrl(32'h7612b157).mask_dest);
      // vmsleu.vi v2, v1, 5
      check("TC vmsleu.vi -> OP_VALU, an unsigned less-or-equal against an immediate",
            sxrv_decode(32'h7212b157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'h7212b157).func == AF_MSLEU) &&
            (sxrv_lane_ctrl(32'h7212b157).src_mode == SM_VI) &&
            sxrv_lane_ctrl(32'h7212b157).mask_dest);
      // The immediate forms of vmslt and vmsltu are not encodings: the specification builds
      // them out of vmsle and vmsleu with the immediate reduced by one, and the two OPIVI
      // encodings that would carry them are left undecoded.
      check("TC the undecoded immediate forms of vmslt and vmsltu have no datapath",
            !sxrv_lane_supported(32'h6e12b157) && !sxrv_lane_supported(32'h6a12b157));
      // The compare does not read the destination it writes: the result is a fresh mask.
      check("TC a mask destination does not read its destination",
            !sxrv_reads_vd(32'h62118157, 1'b0));
      check("TC a scalar mask destination does not read its destination",
            !sxrv_reads_vd(32'h6e154157, 1'b0));
      check("TC an immediate mask destination does not read its destination",
            !sxrv_reads_vd(32'h7612b157, 1'b0));
      // vfmacc.vv v2, v1, v3
      check("TC vfmacc.vv -> OP_VALU and a fused multiply-add",
            sxrv_decode(32'hb2309157).op == OP_VALU &&
            (sxrv_lane_ctrl(32'hb2309157).func == AF_FFMA));
      // vredsum.vs v6, v1, v0 - legal RVV, executed by sxrv_perm rather than the lanes.
      check("TC vredsum.vs decodes to the reduction engine, not the lane ALU",
            sxrv_decode(32'h02102357).valid && (sxrv_decode(32'h02102357).op == OP_VALU) &&
            (sxrv_cross_op(32'h02102357) == XOP_RED_INT) &&
            !sxrv_lane_supported(32'h02102357) &&
            (sxrv_instr_groups(32'h02102357, 64'h18).dst_n == 4'd1) &&
            (sxrv_instr_groups(32'h02102357, 64'h18).src2_n == 4'd1) &&
            (sxrv_instr_groups(32'h02102357, 64'h18).src1_n == 4'd1));
      check("TC vredand.vs -> integer reduction",
            (sxrv_cross_op(32'h06102357) == XOP_RED_INT));
      check("TC vredmax.vs -> integer reduction",
            (sxrv_cross_op(32'h1e102357) == XOP_RED_INT));
      check("TC vfredosum.vs -> FP reduction",
            (sxrv_cross_op(32'h0e101357) == XOP_RED_FP) &&
            (sxrv_instr_groups(32'h0e101357, 64'h18).dst_n == 4'd1));
      check("TC vrgather.vv/vx/vi -> gather permutation",
            (sxrv_cross_op(32'h32118157) == XOP_VRGATHER_VV) &&
            (sxrv_cross_op(32'h32154157) == XOP_VRGATHER_SCAL) &&
            (sxrv_cross_op(32'h3212b157) == XOP_VRGATHER_SCAL));
      check("TC vrgatherei16.vv -> 16-bit-index gather",
            (sxrv_cross_op(32'h3a118157) == XOP_VRGATHEREI16) &&
            (sxrv_instr_groups(32'h3a118157, 64'h18).src1_n == 4'd1));
      check("TC vslideup.vx/vi -> slideup",
            (sxrv_cross_op(32'h3a154157) == XOP_VSLIDEUP) &&
            (sxrv_cross_op(32'h3a12b157) == XOP_VSLIDEUP));
      check("TC vslidedown.vx/vi -> slidedown",
            (sxrv_cross_op(32'h3e154157) == XOP_VSLIDEDOWN) &&
            (sxrv_cross_op(32'h3e12b157) == XOP_VSLIDEDOWN));
      check("TC vslide1up/down.vx -> slide1",
            (sxrv_cross_op(32'h3a156157) == XOP_VSLIDE1UP) &&
            (sxrv_cross_op(32'h3e156157) == XOP_VSLIDE1DOWN));
      check("TC vcompress.vm -> compress permutation",
            (sxrv_cross_op(32'h5e102157) == XOP_VCOMPRESS) &&
            (sxrv_instr_groups(32'h5e102157, 64'h18).src1_n == 4'd1));
      check("TC viota.m/vid.v -> mask permutation",
            (sxrv_cross_op(32'h52182157) == XOP_VIOTA) &&
            (sxrv_cross_op(32'h5208a157) == XOP_VID));
      check("TC vid.v decode clears its reserved vs2 field",
            (sxrv_decode(32'h5208a157).vs2 == 5'd0));
      // vse64.v v2, (a2)
      check("TC vse64.v -> OP_VST with the data register in vs3 and no destination",
            (sxrv_decode(32'h02067127).op == OP_VST) && !sxrv_decode(32'h02067127).writes_vreg);
      // vluxei64.v v4, (a3), v1
      check("TC vluxei64.v -> OP_VGATHER on the HOLSU",
            (sxrv_decode(32'h0616f207).op == OP_VGATHER) &&
            (sxrv_decode(32'h0616f207).fu == FU_HOLSU));
      // vsuxei64.v v4, (a3), v1
      check("TC vsuxei64.v -> OP_VSCATTER on the HOLSU",
            (sxrv_decode(32'h0616f227).op == OP_VSCATTER));
      // vlse64.v v5, (a1), a4   - strided, which the HBLSU cannot address yet
      check("TC vlse64.v is not decoded", !sxrv_decode(32'h0ae5f287).valid);

      // ---------------------------------------------------- I3 fixed-point group
      // The words below are emitted by the assembler from verif/toolchain/rvv_encodings.S.
      check("TC vssrl.vv -> AF_SSRL, vector source",
            sxrv_lane_supported(32'haa118157) &&
            (sxrv_lane_ctrl(32'haa118157).func == AF_SSRL) &&
            (sxrv_lane_ctrl(32'haa118157).src_mode == SM_VV));
      check("TC vssrl.vx -> AF_SSRL, scalar source",
            sxrv_lane_supported(32'haa154157) &&
            (sxrv_lane_ctrl(32'haa154157).func == AF_SSRL) &&
            (sxrv_lane_ctrl(32'haa154157).src_mode == SM_VX));
      check("TC vssrl.vi -> AF_SSRL, immediate source",
            sxrv_lane_supported(32'haa12b157) &&
            (sxrv_lane_ctrl(32'haa12b157).func == AF_SSRL) &&
            (sxrv_lane_ctrl(32'haa12b157).src_mode == SM_VI));
      check("TC vssra.vv/vx/vi -> AF_SSRA",
            (sxrv_lane_ctrl(32'hae118157).func == AF_SSRA) &&
            (sxrv_lane_ctrl(32'hae154157).func == AF_SSRA) &&
            (sxrv_lane_ctrl(32'hae12b157).func == AF_SSRA));
      check("TC vaaddu.vx -> AF_AADDU, scalar source",
            (sxrv_lane_ctrl(32'h22156157).func == AF_AADDU) &&
            (sxrv_lane_ctrl(32'h22156157).src_mode == SM_VX));
      check("TC vaadd.vv -> AF_AADD", sxrv_lane_ctrl(32'h2611a157).func == AF_AADD);
      check("TC vasubu.vx -> AF_ASUBU, scalar source",
            (sxrv_lane_ctrl(32'h2a156157).func == AF_ASUBU) &&
            (sxrv_lane_ctrl(32'h2a156157).src_mode == SM_VX));
      check("TC vasub.vv -> AF_ASUB", sxrv_lane_ctrl(32'h2e11a157).func == AF_ASUB);
      check("TC vsmul.vv/vx -> AF_SMUL",
            (sxrv_lane_ctrl(32'h9e118157).func == AF_SMUL) &&
            (sxrv_lane_ctrl(32'h9e154157).func == AF_SMUL));
      check("TC vsaddu.vi -> AF_VSADDU, immediate source",
            (sxrv_lane_ctrl(32'h8212b157).func == AF_VSADDU) &&
            (sxrv_lane_ctrl(32'h8212b157).src_mode == SM_VI));
      check("TC vsadd.vx -> AF_VSADD, scalar source",
            (sxrv_lane_ctrl(32'h86154157).func == AF_VSADD) &&
            (sxrv_lane_ctrl(32'h86154157).src_mode == SM_VX));
      check("TC vssubu.vv/vssub.vx -> AF_VSSUBU/AF_VSSUB",
            (sxrv_lane_ctrl(32'h8a118157).func == AF_VSSUBU) &&
            (sxrv_lane_ctrl(32'h8e154157).func == AF_VSSUB));
      // ---------------------------------------------------- I4 multiply group
      check("TC vmul.vx -> AF_MUL, scalar source, vs1 not a vector source",
            (sxrv_lane_ctrl(32'h96156157).func == AF_MUL) &&
            (sxrv_lane_ctrl(32'h96156157).src_mode == SM_VX) &&
            !sxrv_src1_is_vreg(32'h96156157));
      check("TC vmulhu.vv -> AF_MULHU", sxrv_lane_ctrl(32'h9211a157).func == AF_MULHU);
      check("TC vmulh.vx -> AF_MULH, scalar source",
            (sxrv_lane_ctrl(32'h9e156157).func == AF_MULH) &&
            (sxrv_lane_ctrl(32'h9e156157).src_mode == SM_VX));
      check("TC vmulhsu.vv -> AF_MULHSU", sxrv_lane_ctrl(32'h9a11a157).func == AF_MULHSU);
      check("TC vdivu.vv -> AF_VDIVU with vector source",
            sxrv_lane_supported(32'h8211a157) &&
            (sxrv_lane_ctrl(32'h8211a157).func == AF_VDIVU) &&
            (sxrv_lane_ctrl(32'h8211a157).src_mode == SM_VV) &&
            !sxrv_lane_ctrl(32'h8211a157).signed_op);
      check("TC vdivu.vx -> AF_VDIVU with scalar source",
            sxrv_lane_ctrl(32'h82156157).func == AF_VDIVU &&
            (sxrv_lane_ctrl(32'h82156157).src_mode == SM_VX) &&
            !sxrv_src1_is_vreg(32'h82156157));
      check("TC vdiv.vv/vx -> AF_VDIV signed",
            (sxrv_lane_ctrl(32'h8611a157).func == AF_VDIV) &&
            sxrv_lane_ctrl(32'h8611a157).signed_op &&
            (sxrv_lane_ctrl(32'h86156157).func == AF_VDIV) &&
            (sxrv_lane_ctrl(32'h86156157).src_mode == SM_VX));
      check("TC vremu.vv/vx -> AF_VREMU unsigned",
            (sxrv_lane_supported(32'h8a11a157)) &&
            (sxrv_lane_ctrl(32'h8a11a157).func == AF_VREMU) &&
            (sxrv_lane_ctrl(32'h8a156157).func == AF_VREMU) &&
            (sxrv_lane_ctrl(32'h8a156157).src_mode == SM_VX) &&
            !sxrv_lane_ctrl(32'h8a11a157).signed_op);
      check("TC vrem.vv/vx -> AF_VREM signed",
            (sxrv_lane_ctrl(32'h8e11a157).func == AF_VREM) &&
            sxrv_lane_ctrl(32'h8e11a157).signed_op &&
            (sxrv_lane_ctrl(32'h8e156157).func == AF_VREM) &&
            (sxrv_lane_ctrl(32'h8e156157).src_mode == SM_VX));
      check("TC vmacc.vx -> AF_MACC, scalar source, reads old vd",
            (sxrv_lane_ctrl(32'hb6156157).func == AF_MACC) &&
            (sxrv_lane_ctrl(32'hb6156157).src_mode == SM_VX) &&
            sxrv_reads_vd(32'hb6156157, 1'b1, '0, 1'b1));
      check("TC vnmsac.vv -> AF_NMSAC, reads old vd",
            (sxrv_lane_ctrl(32'hbe30a157).func == AF_NMSAC) &&
            sxrv_reads_vd(32'hbe30a157, 1'b1, '0, 1'b1));
      check("TC vmadd.vx -> AF_MADD, scalar source, reads old vd",
            (sxrv_lane_ctrl(32'ha6156157).func == AF_MADD) &&
            (sxrv_lane_ctrl(32'ha6156157).src_mode == SM_VX) &&
            sxrv_reads_vd(32'ha6156157, 1'b1, '0, 1'b1));
      check("TC vnmsub.vv -> AF_NMSUB, reads old vd",
            (sxrv_lane_ctrl(32'hae30a157).func == AF_NMSUB) &&
            sxrv_reads_vd(32'hae30a157, 1'b1, '0, 1'b1));
      check("TC vmulh/vmulhu/vmulhsu do not read old vd",
            !sxrv_reads_vd(32'h9e156157, 1'b1, '0, 1'b1) &&
            !sxrv_reads_vd(32'h9211a157, 1'b1, '0, 1'b1));

      // Narrowing forms (vnsrl/vnsra/vnclipu/vnclip) decode to the narrowing ALU funcs
      // and execute through the cross-lane engine.  The source group has two registers;
      // vs2=31 would wrap past v31 and is refused.
      check("TC vnclip.wi doubles as legal OP_VALU with narrowing/signed/round/sat flags",
            sxrv_decode(32'hbe22b257).valid && sxrv_decode(32'hbe22b257).op == OP_VALU &&
            sxrv_is_narrowing(32'hbe22b257) && sxrv_lane_supported(32'hbe22b257) &&
            (sxrv_lane_ctrl(32'hbe22b257).func == AF_NCLIP) &&
            sxrv_lane_ctrl(32'hbe22b257).narrowing &&
            sxrv_lane_ctrl(32'hbe22b257).signed_op &&
            sxrv_lane_ctrl(32'hbe22b257).rounding &&
            sxrv_lane_ctrl(32'hbe22b257).saturating &&
            (sxrv_lane_ctrl(32'hbe22b257).src_mode == SM_VI));
      check("TC vnclipu/vnsrl/vnsra decode to their narrowing functions",
            (sxrv_lane_ctrl(32'hba22b257).func == AF_NCLIPU) &&
            (sxrv_lane_ctrl(32'hb222b257).func == AF_NSRL) &&
            (sxrv_lane_ctrl(32'hb622b257).func == AF_NSRA) &&
            (!sxrv_lane_ctrl(32'hb222b257).signed_op) &&
            sxrv_lane_ctrl(32'hb622b257).signed_op);
      check("TC narrowing .wv/.wx forms decode with the right source mode",
            (sxrv_lane_ctrl(32'hbe228257).src_mode == SM_VV) &&
            (sxrv_lane_ctrl(32'hbe254257).src_mode == SM_VX) &&
            (sxrv_lane_ctrl(32'hb2228257).func == AF_NSRL) &&
            (sxrv_lane_ctrl(32'hba228257).func == AF_NCLIPU) &&
            (sxrv_lane_ctrl(32'hb2254257).func == AF_NSRL) &&
            (sxrv_lane_ctrl(32'hb6228257).func == AF_NSRA) &&
            (sxrv_lane_ctrl(32'hb6254257).func == AF_NSRA) &&
            sxrv_src1_is_vreg(32'hbe228257) && !sxrv_src1_is_vreg(32'hbe254257));
      check("TC narrowing EMUL=2 alignment and overlap legality table",
            sxrv_lane_supported(32'hbe20b257) &&   // v4,v2 legal
            !sxrv_lane_supported(32'hbe30b257) &&  // v4,v3 odd source
            sxrv_lane_supported(32'hbe20b157) &&   // v2,v2 low-half overlap legal
            !sxrv_lane_supported(32'hbe20b1d7) &&  // v3,v2 high-half overlap
            sxrv_lane_supported(32'hbfe0b257) &&   // v4,v30 top aligned group legal
            !sxrv_lane_supported(32'hbff0b257));   // v4,v31 out of range
      check("TC narrowing group helper accepts aligned legal groups and rejects wrap",
            sxrv_reg_group_ok(5'd0, 2) && sxrv_reg_group_ok(5'd30, 2) &&
            !sxrv_reg_group_ok(5'd31, 2) && !sxrv_reg_group_ok(5'd3, 2));

      // ------------------------------------------------ I5a widening integer group
      check("TC widening add/mul/macc decode as legal OP_VALU with widening flag",
            sxrv_is_widening(32'hc621a257) && sxrv_is_widening(32'hd621a257) &&
            sxrv_is_widening(32'he221a257) && sxrv_is_widening(32'hf6312257) &&
            sxrv_lane_supported(32'hc621a257) &&
            sxrv_lane_ctrl(32'hc621a257).widening &&
            sxrv_lane_ctrl(32'hc6256257).src_mode == SM_VX &&
            !sxrv_lane_ctrl(32'hc621a257).narrowing);
      check("TC widening group legality: alignment, range and overlap",
            sxrv_widening_group_ok(32'hc621a257) &&   // vwadd.vv v4,v2,v3
            sxrv_widening_group_ok(32'hc6256257) &&   // vwadd.vx v4,v2,a0
            sxrv_widening_group_ok(32'hd621a257) &&   // vwadd.wv v4,v2,v3
            sxrv_widening_group_ok(32'hd6256257) &&   // vwadd.wx v4,v2,a0
            !sxrv_widening_group_ok(32'hc621a2d7) &&  // odd vd
            !sxrv_widening_group_ok(32'hc621afd7) &&  // vd=31 out of range
            !sxrv_widening_group_ok(32'hd631a257) &&  // .wv odd vs2 group
            !sxrv_widening_group_ok(32'hd7f1a257) &&  // .wv vs2=31 out of range
            !sxrv_widening_group_ok(32'hc641a257) &&  // narrow vs2 == vd (low overlap)
            !sxrv_widening_group_ok(32'hc6222257) &&  // narrow vs1 == vd
            !sxrv_widening_group_ok(32'hd6222257) &&  // .wv narrow vs1 == vd
            sxrv_widening_group_ok(32'hc651a257) &&   // narrow vs2 == vd+1 legal
            sxrv_widening_group_ok(32'hd641a257) &&   // .wv vs2 == vd group legal
            sxrv_widening_group_ok(32'hc621af57));    // vd=30 top pair legal
      check("TC sxrv_reads_vd is set for widening multiply-add",
            sxrv_reads_vd(32'hf6312257, 1'b1, '0, 1'b1, 1'b0) &&
            sxrv_reads_vd(32'hfa256257, 1'b1, '0, 1'b1, 1'b0) &&
            !sxrv_reads_vd(32'hc621a257, 1'b1, '0, 1'b1, 1'b0));

      // vstart nonzero makes the old destination a merge source (prestart preservation),
      // including for a mask destination and for unmasked operations under vta=1/vma=1.
      w = enc_vfull(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VADD, 1'b1, 5'd1, 5'd3, 5'd2);
      check("T0 nonzero vstart reads old vd for the prestart merge",
            sxrv_reads_vd(w, 1'b1, '0, 1'b1, 1'b1));
      w = enc_vfull(sxrv_pkg::F3_OPIVV, sxrv_pkg::F6_VMSEQ, 1'b1, 5'd3, 5'd1, 5'd2);
      check("T0 nonzero vstart reads old vd for a mask destination",
            sxrv_reads_vd(w, 1'b1, '0, 1'b1, 1'b1));
    end
  endtask

  logic [31:0] INSTR_VALU [0:7];
  logic [31:0] INSTR_VLD  [0:7];

  // ---------------------------------------------------------------------------
  // Stimulus
  // ---------------------------------------------------------------------------
  initial begin
    issue_valid = 0; issue_instr = '0; issue_id = '0;
    hold_issue = 1'b0;
    issue_rs1 = '0; issue_rs2 = '0; issue_rs_valid = 1'b1;
    vl = 64'd256; vtype = 64'h0; vl_valid = 1'b1;
    kill_valid = 1'b0; kill_id = '0; flush = 1'b0;
    result_ready = 1'b1;
    dma_done = '0;
    dma_fault = '0;
    dma_kind = '0;
    fflags_clear = 1'b0;
    stub_flags = 5'd0;
    stub_vstart = 16'd0;
    fu_hold = '0;

    for (int unsigned i = 0; i < 8; i++) begin
      INSTR_VALU[i] = enc_opv(sxrv_pkg::F6_VADD, 5'(i), 5'(i), 5'(i + 1));
      INSTR_VLD[i]  = enc_load(5'(i), 5'(i));
    end

    repeat (4) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    // ------------------------------------------------------------------ T1 reset
    check("T1 empty after reset", empty && (count == 0));
    check("T1 free list holds PHYS-ARCH registers",
          free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS));
    // T0 first: the decode table needs no simulation state, so a namespace regression is
    // reported before any queue behaviour can mask it.
    decode_table();
    decode_toolchain();

    // ------------------------------------------------------------------ T2 one op
    issue(INSTR_VALU[0], 8'd1);
    wait_cycles(1);
    check("T2 accepted", (perf_accept == 1) && !empty);
    wait_cycles(6);
    check("T2 dispatched once", perf_dispatch == 1);
    wait_cycles(8);
    check("T2 retired and queue empty", empty);
    check("T2 physical register returned",
          free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS));

    // -------------------------------------------------------------- T3 dual issue
    fu_hold[0] = 1'b1;  // hold the VFU
    fu_hold[3] = 1'b1;  // hold the load unit
    issue(INSTR_VALU[1], 8'd2);
    issue(INSTR_VLD[0],  8'd3);
    // The pipelined VIQ loads the two ready operations into the D0 dispatch registers over
    // adjacent cycles; give the queue enough cycles to fill both ports before releasing holds
    // (the extra S0 local-winner register stage adds one more fill cycle).
    wait_cycles(5);
    fu_hold[0] = 1'b0;
    fu_hold[3] = 1'b0;
    wait_cycles(6);
    check("T3 both dispatched", (dispatch_time[2] != 0) && (dispatch_time[3] != 0));
    check("T3 at least one dual-dispatch cycle", saw_dual);
    wait_cycles(20);
    check("T3 drained", empty);

    // -------------------------------------------------------------- T4 queue full
    fu_hold[3] = 1'b1;  // HBLSU never accepts
    for (int unsigned i = 0; i < VIQ_DEPTH; i++) issue(INSTR_VLD[i % 8], 8'(16 + i));
    wait_cycles(1);
    check("T4 queue holds 16 entries", count == 5'd16);
    check("T4 full flag set", full);
    check("T4 issue_ready deasserted when full", issue_ready == 1'b0);
    fu_hold[3] = 1'b0;
    wait_empty(600);
    check("T4 drained after release", empty);

    // ------------------------------------------------------------------ T5 flush
    fu_hold[3] = 1'b1;
    for (int unsigned i = 0; i < 6; i++) issue(INSTR_VLD[i], 8'(40 + i));
    wait_cycles(1);
    check("T5 six entries queued", count >= 5'd6);
    flush = 1'b1;
    wait_cycles(1);
    flush = 1'b0;
    wait_cycles(1);
    check("T5 flush empties the queue", empty && (count == 0));
    check("T5 flush restores the free list",
          free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS));
    fu_hold[3] = 1'b0;

    // ------------------------------------------------------------------ T6 RAW
    issue(INSTR_VLD[5], 8'd50);                      // writes v5
    issue(enc_opv(sxrv_pkg::F6_VADD, 5'd6, 5'd5, 5'd7), 8'd51);  // reads v5
    wait_cycles(1);
    check("T6 consumer not dispatched beside the producer",
          (dispatch_time[51] == 0) || (dispatch_time[51] > dispatch_time[50]));
    wait_cycles(40);
    // The check that stood here was "the consumer waited for the load to complete", measured as the
    // consumer's dispatch being at least the load's latency after the load's. It encoded the rule
    // chaining replaces: a consumer waited for its producer to *finish*. The contract now is that a
    // consumer may follow a producer that has been *dispatched*, with its operand reads gated per
    // element by the lane's readiness table - so the assertion becomes the two properties that are
    // still true and that matter: it must not go before the producer at all, and it must go before
    // the producer finishes, because if it did not there would be no chaining to test.
    check("T6 chaining: the consumer goes after the producer but before it completes",
          (dispatch_time[50] != 0) && (dispatch_time[51] != 0) &&
          ((dispatch_time[51] - dispatch_time[50]) >= 1) &&
          ((dispatch_time[51] - dispatch_time[50]) < LAT_HBLSU));
    // ... and the two are a chain, not an overlap: the consumer reads the producer's destination.
    // Physical register 0 is a legal allocation - the low indices become free once every
    // architectural register has been renamed at least once - so the arrival of the two
    // packets is checked on their dispatch times, not on a non-zero destination.
    check("T6 chaining: the consumer's source is the producer's destination",
          (dispatch_time[50] != 0) && (dispatch_time[51] != 0) &&
          ((disp_src1[51] == disp_dst[50]) || (disp_src2[51] == disp_dst[50])));
    check("T6 drained", empty);

    // ------------------------------------------------------------------ T6b vl key
    // Chaining asks whether a producer and a consumer move the same number of elements, and the
    // queue answers it from a narrowed key (sxrv_pkg::sxrv_vl_key) rather than from the 64-bit vl.
    // Two properties, and the second is the one a truncation would break: below VLMAX the key is the
    // vl, so different lengths do not chain; above it the key saturates, so two lengths that both
    // clamp to the register *do* chain.
    //
    // VLEN/SEW = 2048 is the largest legal vl (SEW 8), so this drives 3000 and 5000 - both well past
    // anything the datapath can move, and indistinguishable to it once clamped.
    vl = 64'd3000;
    issue(INSTR_VLD[2], 8'd52);                      // writes v2, vl 3000
    vl = 64'd5000;
    issue(enc_opv(sxrv_pkg::F6_VADD, 5'd3, 5'd2, 5'd1), 8'd53);   // reads v2, vl 5000
    wait_cycles(40);
    check("T6b chaining: two vl values above VLMAX are the same length",
          (dispatch_time[52] != 0) && (dispatch_time[53] != 0) &&
          ((dispatch_time[53] - dispatch_time[52]) >= 1) &&
          ((dispatch_time[53] - dispatch_time[52]) < LAT_HBLSU));
    wait_empty(400);
    check("T6b drained", empty);

    vl = 64'd100;
    issue(INSTR_VLD[2], 8'd54);                      // writes v2, vl 100
    vl = 64'd200;
    issue(enc_opv(sxrv_pkg::F6_VADD, 5'd3, 5'd2, 5'd1), 8'd55);   // reads v2, vl 200
    wait_cycles(40);
    // Different lengths, so no chaining: the consumer waits for the producer to finish, which is at
    // least its latency later. The check is the negation of the one above.
    check("T6b chaining: different lengths below VLMAX do not chain",
          (dispatch_time[54] != 0) && (dispatch_time[55] != 0) &&
          ((dispatch_time[55] - dispatch_time[54]) >= LAT_HBLSU));
    wait_empty(400);
    check("T6b drained again", empty);
    vl = 64'd256;

    // ------------------------------------------------------------------ T7 fence
    issue(INSTR_VLD[6], 8'd60);
    issue(enc_fence(),  8'd61);
    issue(INSTR_VALU[2], 8'd62);
    wait_cycles(2);
    check("T7 barrier raised by fence.v", barrier && saw_barrier);
    check("T7 younger instruction held behind the fence", dispatch_time[62] == 0);
    wait_cycles(80);
    check("T7 barrier released", !barrier);
    check("T7 younger instruction dispatched after the fence",
          (dispatch_time[62] != 0) && (dispatch_time[62] > dispatch_time[60]));
    check("T7 drained", empty);

    // ------------------------------------------------------------------ T8 dma.wait
    // dma.wait has no execution unit: it stays at the head of the VIQ and completes there when the
    // DMA bitmap reports its tag, then retires through the scalar result port carrying status zero.
    // There is therefore no dispatch packet for id 71 at any point - the previous version of this
    // test expected one and could never pass.
    issue(enc_dma(5'd0), 8'd70);
    issue(enc_dmawait(3'd3, 5'd5), 8'd71);
    issue(INSTR_VALU[3], 8'd72);
    wait_cycles(30);
    check("T8 dma.wait is never dispatched without its tag", dispatch_time[71] == 0);
    check("T8 dma.wait has not retired without its tag", !saw_result_71);
    check("T8 queue is held by the waiting instruction", !empty);
    dma_done[3] = 1'b1;
    wait_cycles(10);
    check("T8 dma.wait is not dispatched once the tag completes either", dispatch_time[71] == 0);
    check("T8 scalar result observed for the wait", saw_result_71);
    check("T8 the wait writes its status to rd = x5", result_rd_71 == 5'd5);
    check("T8 a successful wait reports status zero", result_data_71 == 64'd0);
    check("T8 the wait raises no fault", !saw_fault && !fault_valid);
    wait_cycles(30);
    check("T8 drained", empty);
    dma_done = '0;

    // ------------------------------------------------------------------ T9 kill
    fu_hold[0] = 1'b1;  // hold the VFU
    for (int unsigned i = 0; i < 4; i++) issue(INSTR_VALU[i], 8'(80 + i));
    wait_cycles(1);
    check("T9 entries queued before kill", count >= 5'd4);
    kill_valid = 1'b1;
    kill_id    = 8'd80;
    wait_cycles(2);
    kill_valid = 1'b0;
    check("T9 kill drops the queue", empty);
    check("T9 kill restores the free list",
          free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS));
    fu_hold[0] = 1'b0;

    // ------------------------------------------------------------------ T10 stream
    // CVA6 delivers at most one instruction per cycle; hold valid and change the
    // payload every cycle.
    @(negedge clk);
    for (int unsigned i = 0; i < 6; i++) begin
      issue_valid = 1'b1;
      issue_instr = INSTR_VALU[i % 8];
      issue_id    = 8'(100 + i);
      accepts_expected++;
      @(negedge clk);
    end
    issue_valid = 1'b0;
    wait_cycles(60);
    check("T10 every issued instruction was accepted", perf_accept == accepts_expected);
    check("T10 drained", empty);
    check("T10 free list intact at the end",
          free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS));

    // ------------------------------------------------- T11 M0: no leak under stall
    // The VIQ is filled with a unit held, so push_ready goes low while issue_valid stays
    // high for many cycles. Before the fix this burned one physical register per cycle
    // with nothing enqueued, and the symptom only appeared once the free list emptied.
    fu_hold = '1;
    for (int unsigned i = 0; i < 40; i++) begin
      @(negedge clk);
      issue_valid = 1'b1;
      issue_instr = INSTR_VALU[i % 8];
      issue_id    = 8'(110 + i);
      if (!issue_ready) begin
        @(negedge clk);
        i = 40;   // one cycle of a held request while the queue is full is the whole test
      end
    end
    check("T11 the VIQ is full and the queue refuses", (count == 5'(sxrv_pkg::VIQ_DEPTH)));
    leak_base = free_pr;
    repeat (16) @(negedge clk);   // issue_valid stays high on purpose
    check("T11 a stalled issue_valid consumes no physical register", free_pr == leak_base);
    check("T11 no entry was accepted while full", (count == 5'(sxrv_pkg::VIQ_DEPTH)));
    issue_valid = 1'b0;
    fu_hold = '0;
    wait_cycles(400);
    check("T11 the queue drains and every register comes back",
          empty && (free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS)));

    // ------------------------------------------- T12 M0: a fault must not commit a map
    // vmmacc has no unit in Phase 2, so it faults. The architectural map of its vd must be
    // unchanged afterwards, the speculative map must agree with it again, and the register
    // it allocated must be back in the free list.
    arch_base = dut.i_rat.arch[5];
    issue(enc_vmmacc(5'd5, 6'd32), 8'd150);
    wait_cycles(40);
    check("T12 the faulting operation retired", empty);
    check("T12 a fault was raised", saw_fault);
    // The recovery is the sequencer's own: the core never sees it as a flush, so a unit that is only
    // wired to flush_i keeps executing through it. The kill is exported for exactly that reason.
    check("T12 the fault recovery raises the kill the units see", flush_cycles > 0);
    check("T12 the fault carries its own transaction id", fault_id_seen == 8'd150);
    check("T12 the free list is whole again",
          free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS));
    check("T12 the faulted vd did not commit a new mapping", dut.i_rat.arch[5] == arch_base);
    check("T12 the speculative map was rolled back", dut.i_rat.spec[5] == arch_base);

    // ------------------------------------ T13 M0: the barrier across a sequence wrap
    // Ten rounds of eight accepted instructions push the 6-bit sequence counter past its
    // wrap before the barrier goes in. The barrier no longer compares sequence numbers -
    // it orders by queue age, which is exact inside the live window - so what this test
    // now pins is that the wrap itself breaks nothing: the counter keeps counting, the
    // fence raised after it still holds the younger load, and the queue still drains.
    // Sixteen back-to-back issues with no drain between them. This is the configuration
    // that used to stall forever: every accept now coincides with a retire, which is
    // exactly the cycle the occupancy counter used to increment instead of holding, so the
    // queue reported itself full while it was emptying. It also carries the 6-bit sequence
    // counter past its wrap, which is what the barrier below has to survive.
    for (int unsigned r = 0; r < 12; r++)
      for (int unsigned i = 0; i < 8; i++) issue(INSTR_VALU[i], 8'(i));
    wait_cycles(400);
    check("T13 sixteen back-to-back issues per round drain completely",
          empty && (free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS)));
    check("T13 the wrap rounds drained", empty);
    fu_hold[0] = 1'b1;                    // hold the VFU so the fence has to wait
    issue(INSTR_VALU[3], 8'd230);
    issue(enc_fence(),   8'd231);
    issue(INSTR_VLD[4],  8'd232);         // a different unit: only the barrier can hold it
    wait_cycles(6);
    check("T13 younger load held behind a fence past the wrap", dispatch_time[232] == 0);
    fu_hold[0] = 1'b0;
    wait_cycles(200);
    check("T13 the barrier released and the load dispatched", dispatch_time[232] != 0);
    check("T13 drained after the wrap test", empty);

    // ------------------------------------ T14 M0.1: two fences in flight at once
    // The queue used to hold one latched barrier: a fence arriving while another one was
    // live was never recorded. The second barrier therefore disappeared the moment the
    // first retired, and everything behind it - including an instruction that must wait
    // for a load started after that barrier - dispatched as if no fence existed.
    //
    // The load is the discriminator: it is the only instruction between the two fences,
    // and the consumer behind the second fence is deliberately in a different unit (VFU)
    // and touches disjoint registers (v0/v1 against v4/v6), so nothing but the second
    // barrier can hold it back.
    issue(INSTR_VALU[4], 8'd240);         // writes v4, reads v4/v5
    issue(enc_fence(),   8'd241);         // fence A
    issue(INSTR_VLD[6],  8'd242);         // HBLSU: the only work between the fences
    issue(enc_fence(),   8'd243);         // fence B
    issue(INSTR_VALU[0], 8'd244);         // VFU: writes v0, reads v0/v1
    wait_dispatch(8'd242, 40);
    check("T14 the load between two fences dispatched", dispatch_time[242] != 0);
    wait_cycles(2);
    check("T14 the second fence still holds the consumer behind it", dispatch_time[244] == 0);
    check("T14 the barrier is still raised after the first fence retired", barrier);
    wait_cycles(60);
    check("T14 the consumer dispatched once the second fence retired",
          (dispatch_time[244] != 0) && (dispatch_time[244] > dispatch_time[242]));
    check("T14 drained after the two-fence test", empty);

    // ---------------------------------- T15 M0.1: a trap takes the younger window with it
    // The recovery used to roll back exactly one register - the faulting instruction's - and
    // leave everything younger in the queue. That is not a recovery: the younger instructions
    // then retire behind a trap, committing mappings whose dependencies were resolved
    // against a speculative map that no longer exists. The measurements below are the
    // architectural ones, not a count of what the sequencer dropped: the committed map of
    // both registers the younger instructions wrote, the size of the free list, and whether
    // the queue is quiet at all.
    arch_v1 = dut.i_rat.arch[1];
    arch_v2 = dut.i_rat.arch[2];
    issue(enc_vmmacc(5'd6, 6'd32), 8'd250);     // faults at the null MXU, writes v6
    issue(INSTR_VALU[1], 8'd251);               // younger: vadd v1, v1, v2
    issue(INSTR_VLD[2],  8'd252);               // younger: vle64 v2
    wait_cycles(40);
    check("T15 the trap retired with its id", saw_fault && (fault_id_seen == 8'd250));
    check("T15 the younger window was discarded rather than retired", empty);
    check("T15 a younger write left no architectural mapping behind",
          (dut.i_rat.arch[1] == arch_v1) && (dut.i_rat.arch[2] == arch_v2));
    check("T15 the speculative map equals the committed map for both",
          (dut.i_rat.spec[1] == dut.i_rat.arch[1]) &&
          (dut.i_rat.spec[2] == dut.i_rat.arch[2]));
    check("T15 every physical register came back",
          free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS));
    // ... and the sequencer is usable afterwards: a fresh operation commits normally.
    arch_v3 = dut.i_rat.arch[3];
    issue(INSTR_VALU[3], 8'd253);
    wait_cycles(40);
    check("T15 the sequencer accepts and commits work after a recovery",
          (dut.i_rat.arch[3] != arch_v3) && (dut.i_rat.spec[3] == dut.i_rat.arch[3]) && empty);

    // ---------------------------------------------- T16 M1: vsetvli / vsetivli / vsetvl
    // The configuration instructions used to retire as no-ops: vl never left the value a
    // testbench preloaded, so no standard RVV binary could run. What this checks is not the
    // arithmetic in isolation (that is a function in the package) but the three things a
    // pipeline has to get right: rd receives vl, the *next* instruction reads the new vl, and
    // a kill restores the committed configuration rather than the speculative one.
    vl_valid = 1'b0;                       // the CSR file is the source from here on
    issue_rs(enc_vsetvli(5'd5, 5'd6, VTYPEI_E64M1), 8'd200, 64'd40, 64'd0);
    wait_cycles(10);
    check("T16 vsetvli sets vl from its AVL", dut.i_vcsr.vl_spec_o == 64'd40);
    check("T16 vsetvli resolves vtype to SEW = 64, LMUL = 1",
          dut.i_vcsr.vtype_spec_o == 64'h18);
    check("T16 vsetvli retires with vl in rd",
          last_we && (last_rd == 5'd5) && (last_data == 64'd40));
    check("T16 the architectural copy committed", dut.i_vcsr.vl_arch_o == 64'd40);

    issue(INSTR_VALU[1], 8'd201);
    wait_cycles(40);
    check("T16 the next vector operation is dispatched with the new vl", dis_vl == 64'd40);

    // rs1 = x0 is not a register read: it asks for the maximum.
    issue_rs(enc_vsetvli(5'd5, 5'd0, VTYPEI_E64M1), 8'd202, 64'h0, 64'd0);
    wait_cycles(10);
    check("T16 vsetvli with rs1 = x0 asks for vlmax", dut.i_vcsr.vl_spec_o == 64'(VL_ELEMS));

    // vsetivli carries a five-bit unsigned immediate instead.
    issue(enc_vsetivli(5'd5, 5'd7, VTYPEI_E64M1[9:0]), 8'd203);
    wait_cycles(10);
    check("T16 vsetivli takes its AVL from the immediate", dut.i_vcsr.vl_spec_o == 64'd7);

    // vsetvl takes vtype from a scalar register and AVL from rs1.
    issue_rs(enc_vsetvl(5'd5, 5'd6, 5'd7), 8'd204, 64'd100, 64'h18);
    wait_cycles(10);
    check("T16 vsetvl takes both operands from registers",
          (dut.i_vcsr.vl_spec_o == 64'd100) && (dut.i_vcsr.vtype_spec_o == 64'h18));

    // SEW = 32 is now a configuration this datapath carries, so asking for it must *succeed*
    // and must double VLMAX: the same 16384-bit registers hold 512 elements instead of 256.
    // This check replaces the one that asserted vill here, because the contract it encoded -
    // "SEW 32 is a legal RVV configuration this datapath cannot honour" - is what the lanes
    // stopped being true about when they learned to split a granule.
    issue(enc_vsetvli(5'd5, 5'd0, 11'b000_0_0_010_000), 8'd205);
    wait_cycles(10);
    check("T16 SEW 32 resolves without vill",
          !dut.i_vcsr.vtype_spec_o[63] && (dut.i_vcsr.vtype_spec_o != 64'h18));
    check("T16 SEW 32 with rs1 = x0 gives VLEN/32 = 2 x VL_ELEMS",
          dut.i_vcsr.vl_spec_o == 2 * 64'(VL_ELEMS));
    issue(INSTR_VALU[2], 8'd206);
    wait_cycles(40);
    check("T16 the doubled vl reaches the datapath", dis_vl == 2 * 64'(VL_ELEMS));

    // LMUL=2 at SEW32 doubles VLMAX again; fractional LMUL=1/2 halves it back to the
    // LMUL=1 count.  The encoded vtypei strings follow the same vsew/vlmul field layout.
    issue(enc_vsetvli(5'd5, 5'd0, 11'b000_0_0_010_001), 8'd220);
    wait_cycles(10);
    check("T16 SEW32 LMUL2 resolves and doubles VLMAX to 4 x VL_ELEMS",
          (dut.i_vcsr.vtype_spec_o == 64'h11) &&
          (dut.i_vcsr.vl_spec_o == 4 * 64'(VL_ELEMS)));
    issue(enc_vsetvli(5'd5, 5'd0, 11'b000_0_0_010_111), 8'd221);
    wait_cycles(10);
    check("T16 SEW32 fractional LMUL1/2 resolves with VLMAX 1 x VL_ELEMS",
          (dut.i_vcsr.vtype_spec_o == 64'h17) &&
          (dut.i_vcsr.vl_spec_o == 64'(VL_ELEMS)));
    issue(enc_vsetvli(5'd5, 5'd0, 11'b000_0_0_011_111), 8'd222);
    wait_cycles(10);
    check("T16 SEW64 fractional LMUL1/2 is illegal (vill, vl=0)",
          (dut.i_vcsr.vtype_spec_o == sxrv_pkg::VTYPE_VILL) &&
          (dut.i_vcsr.vl_spec_o == 64'd0));
    // Restore SEW64 LMUL1 for the altfmt/reserved checks below.
    issue(enc_vsetvli(5'd5, 5'd0, VTYPEI_E64M1), 8'd223);
    wait_cycles(10);

    // SEW 8 and SEW 16 are legal widths now (integer elements, the FP16/BF16 formats and
    // the FP8 conversion container), so the surviving half of the vill contract is the
    // reserved encodings: altfmt (vtype[8]) at SEW 64 is one of them.
    issue(enc_vsetvli(5'd5, 5'd0, 11'b001_0_0_011_000), 8'd207);
    wait_cycles(10);
    check("T16 altfmt at SEW 64 still sets vill and forces vl = 0",
          dut.i_vcsr.vtype_spec_o[63] && (dut.i_vcsr.vl_spec_o == 64'd0));
    // A vector instruction issued under vill is an *illegal instruction*, so it traps instead of
    // reaching a unit with vl = 0. That is the half of the vill contract a CSR file cannot provide on
    // its own: vl = 0 is a legal configuration (it means "no element"), so a processor that silently
    // executes under vill cannot be told apart from one that took it seriously.
    saw_fault = 1'b0;
    issue(INSTR_VALU[3], 8'd208);
    wait_cycles(40);
    check("T16 a vector instruction under vill raises a fault", saw_fault);
    check("T16 the vill fault is attributed to its own id", fault_id_seen == 8'd208);
    check("T16 the vill fault carries the instruction word",
          fault_tval_seen[31:0] == INSTR_VALU[3]);
    // The cause travels with the fault: an operation refused before dispatch is an illegal
    // instruction (2), not a page fault. Without the cause the SoC would know that something
    // faulted and not what, which is the whole point of section 15.116.
    check("T16 the vill fault reports cause 2 (illegal)", fault_cause_seen == 4'd2);

    // vtype bits [62:9] are reserved. vsetvl takes vtype from a scalar register, so this is
    // the only configuration form that can carry them at all; the machine must set vill and
    // force vl = 0 rather than truncate the word to its low nine bits and run at SEW 64.
    issue_rs(enc_vsetvl(5'd5, 5'd6, 5'd7), 8'd215, 64'd64, 64'h0000_0000_0000_0218);
    wait_cycles(10);
    check("T16 vsetvl reserved bit 9 sets vill with zero low bits and vl = 0",
          (dut.i_vcsr.vtype_spec_o == sxrv_pkg::VTYPE_VILL) &&
          (dut.i_vcsr.vtype_spec_o[62:9] == 54'd0) && (dut.i_vcsr.vl_spec_o == 64'd0));
    saw_fault = 1'b0;
    issue(INSTR_VALU[1], 8'd216);
    wait_cycles(40);
    check("T16 a vector instruction under reserved-bit vill faults", saw_fault);
    issue_rs(enc_vsetvl(5'd5, 5'd6, 5'd7), 8'd217, 64'd64, 64'h4000_0000_0000_0018);
    wait_cycles(10);
    check("T16 vsetvl reserved bit 62 sets vill alone and forces vl = 0",
          (dut.i_vcsr.vtype_spec_o == sxrv_pkg::VTYPE_VILL) &&
          (dut.i_vcsr.vl_spec_o == 64'd0));
    issue_rs(enc_vsetvl(5'd5, 5'd6, 5'd7), 8'd218, 64'd64, 64'h8000_0000_0000_0018);
    wait_cycles(10);
    check("T16 vsetvl with the vill bit set still resolves to vill alone and vl = 0",
          (dut.i_vcsr.vtype_spec_o == sxrv_pkg::VTYPE_VILL) &&
          (dut.i_vcsr.vl_spec_o == 64'd0));
    // Restore a legal configuration before the keep-vl test below.
    issue(enc_vsetvli(5'd5, 5'd0, VTYPEI_E64M1), 8'd219);
    wait_cycles(10);
    check("T16 vsetvli clears vill after a reserved-bit configuration",
          (dut.i_vcsr.vtype_spec_o == 64'h18) && (dut.i_vcsr.vl_spec_o == 64'(VL_ELEMS)));

    // vsetvli x0, x0 asks to *keep* vl - the idiom a strip-mining loop uses to change vtype without
    // disturbing the element count it just computed. rs1 = x0 with a real rd is the VLMAX case, so
    // the two neighbouring encodings have to disagree.
    issue_rs(enc_vsetvli(5'd5, 5'd6, VTYPEI_E64M1), 8'd212, 64'd40, 64'd0);
    wait_cycles(10);
    check("T16 the keep test starts from vl = 40", dut.i_vcsr.vl_spec_o == 64'd40);
    issue_rs(enc_vsetvli(5'd0, 5'd0, VTYPEI_E64M1), 8'd213, 64'd7, 64'd0);
    wait_cycles(10);
    check("T16 vsetvli x0, x0 keeps vl instead of taking VLMAX",
          dut.i_vcsr.vl_spec_o == 64'd40);
    // ... and it is still vill-free, so the next vector operation is not a trap.
    saw_fault = 1'b0;
    issue(INSTR_VALU[1], 8'd214);
    wait_cycles(40);
    check("T16 an operation after vsetvli x0, x0 does not trap", !saw_fault);

    // A committed configuration is what a kill restores; the speculative one is dropped.
    issue_rs(enc_vsetvli(5'd5, 5'd6, VTYPEI_E64M1), 8'd207, 64'd40, 64'd0);
    wait_cycles(10);
    check("T16 a committed configuration is the architectural one",
          (dut.i_vcsr.vl_arch_o == 64'd40) && (dut.i_vcsr.vtype_arch_o == 64'h18));
    // Two configuration instructions in flight with different vl: A = 40, then B = 7 behind a
    // load that cannot complete. Retirement must commit what A computed, not the newest
    // speculative value - the mistake is invisible until two vsetvls overlap, which is
    // exactly what a strip-mining loop does.
    fu_hold[0] = 1'b1;                     // hold the VFU: nothing retires yet
    issue(INSTR_VALU[3], 8'd208);
    fu_hold[3] = 1'b1;                     // hold the HBLSU: keeps B away from the head
    issue_rs(enc_vsetvli(5'd5, 5'd6, VTYPEI_E64M1), 8'd209, 64'd40, 64'd0);   // A: vl = 40
    issue(INSTR_VLD[2], 8'd210);           // cannot complete
    issue_rs(enc_vsetvli(5'd5, 5'd6, VTYPEI_E64M1), 8'd211, 64'd7, 64'd0);    // B: vl = 7
    wait_cycles(4);
    check("T16 the newest configuration is the speculative one",
          (dut.i_vcsr.vl_spec_o == 64'd7) && (dut.i_vcsr.vl_arch_o == 64'd40));
    fu_hold[0] = 1'b0;                     // the VALU completes, A retires, B still cannot
    // Long enough that A has certainly retired and short enough that B (behind the held load)
    // cannot have reached the head: an 8-cycle window was measured to be marginal, and a check
    // whose timing decides its verdict is not a check.
    wait_cycles(20);
    check("T16 retirement commits its own configuration, not the newest",
          (dut.i_vcsr.vl_arch_o == 64'd40) && (dut.i_vcsr.vl_spec_o == 64'd7));
    flush = 1'b1;
    wait_cycles(1);
    flush = 1'b0;
    wait_cycles(3);
    check("T16 a kill restores the committed configuration",
          (dut.i_vcsr.vl_spec_o == 64'd40) && (dut.i_vcsr.vtype_spec_o == 64'h18));
    fu_hold[3] = 1'b0;
    wait_cycles(30);
    check("T16 the queue drained after the configuration sequence", empty);
    check("T16 vlenb is VLEN/8 and vstart is zero",
          (dut.csr_vlenb == 64'(sxrv_pkg::VLEN_BITS / 8)) && (dut.csr_vstart == 64'h0));

    // -------------------------------------------- T17 M0.2: vl = 0 must not rename
    // A load with vl = 0 moves nothing, so its destination must keep the mapping - and the
    // contents - it had. Renaming the destination commits a physical register that no unit
    // ever wrote, which means an empty load could destroy the value of its own destination.
    // The free-list total is not the evidence here: allocate/commit/free returns to the same
    // number either way. The committed map is.
    vl_valid = 1'b0;
    issue(enc_vsetivli(5'd5, 5'd0, VTYPEI_E64M1[9:0]), 8'd220);
    wait_cycles(8);
    check("T17 vl = 0 configured", dut.i_vcsr.vl_spec_o == 64'd0);
    arch_v1 = dut.i_rat.arch[1];
    arch_v2 = dut.i_rat.arch[2];
    issue(INSTR_VLD[1], 8'd221);              // vle64.v v1, (x1), vl = 0
    wait_cycles(40);
    check("T17 a vl = 0 load commits no mapping", dut.i_rat.arch[1] == arch_v1);
    check("T17 a vl = 0 load leaves the speculative map alone",
          dut.i_rat.spec[1] == arch_v1);
    check("T17 a vl = 0 load retires in order and drains the queue", empty);
    check("T17 the free list is whole after an empty load",
          free_pr == 8'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS));
    // ... and the same for a gather, which is the other form that writes only what it fetches.
    issue(enc_indexed_ls(sxrv_pkg::OPC_LOAD_FP, 5'd2, 5'd0, 5'd3), 8'd222);
    wait_cycles(40);
    check("T17 a vl = 0 gather commits no mapping", dut.i_rat.arch[2] == arch_v2);
    check("T17 the queue is quiet after the empty gather", empty);

    // ------------------------------------------------- T18 the store commit grant
    // A store may only write memory when it is the oldest entry in the queue, because a younger
    // store that wrote early would be a side effect no rollback could undo. The grant is that
    // statement, so the test is: not while an older entry is live, yes when the store reaches the
    // head, and gone once it retires.
    issue_rs(enc_load(5'd1, 5'd0), 8'd251, 64'h1000, 64'd0);
    issue_rs(enc_store(5'd1, 5'd0), 8'd252, 64'h3000, 64'd0);
    saw_commit = 1'b0;
    for (int unsigned n = 0; n < 400; n = n + 1) begin
      @(negedge clk);
      if (st_commit_valid) begin
        saw_commit    = 1'b1;
        commit_idx_s  = st_commit_idx;
        // The grant must name the head, and the head must be the only thing it can name: if a
        // younger entry could be granted, the level would have to be checked against something else.
        commit_at_head = (st_commit_idx == 4'(dut.i_viq.head));
      end
      if (empty) break;
    end
    check("T18 a store at the head is granted the write", saw_commit);
    check("T18 the grant names the head of the queue", commit_at_head);
    check("T18 the grant is withdrawn once the queue drains", !st_commit_valid);

    // ------------------------------------------------- T19 the tile write is gated the same way
    // A `vmmacc` drain writes the accumulator tile, which is architectural state that is not
    // memory, and the grant has to cover it for the same reason: an older instruction that faults
    // rewinds to a state in which the drain never happened, and rows already written cannot be
    // recalled. Two halves, and both are needed - the grant must exist for a matrix operation (it
    // did not, and the unit could only have discovered that by hanging), and it must not exist for
    // an operation that has no irreversible side effect (a grant that fired for everything would
    // satisfy the first half and mean nothing).
    //
    // The matrix unit in this build is `sxrv_fu_null`, which faults; the grant is a property of the
    // queue and not of what the unit does with the instruction, which is why the check is here.
    issue(enc_vmmacc(5'd1, 6'd8), 8'd254);
    saw_commit     = 1'b0;
    commit_at_head = 1'b0;
    for (int unsigned n = 0; n < 400; n = n + 1) begin
      @(negedge clk);
      if (st_commit_valid) begin
        saw_commit     = 1'b1;
        commit_at_head = (st_commit_idx == 4'(dut.i_viq.head));
      end
      if (empty) break;
    end
    check("T19 a vmmacc at the head is granted its tile write", saw_commit);
    check("T19 the tile grant names the head of the queue", commit_at_head);
    check("T19 the tile grant is withdrawn once the entry is gone", !st_commit_valid);
    // ... and an operation with no irreversible side effect is not gated at all. A `vadd` that was
    // granted would need a unit willing to wait for a permission it never uses, which is how a
    // commit gate turns into a deadlock.
    issue(enc_opv(sxrv_pkg::F6_VADD, 5'd1, 5'd2, 5'd3), 8'd255);
    saw_commit = 1'b0;
    for (int unsigned n = 0; n < 400; n = n + 1) begin
      @(negedge clk);
      if (st_commit_valid) saw_commit = 1'b1;
      if (empty) break;
    end
    check("T19 a vadd at the head is not granted anything", !saw_commit);

    // ------------------------------------------- T20 the store dispatch rule, both halves
    // A store is dispatched only when it is the head. The reason is a cycle, not a hazard
    // (reports/15 section 15.46): a dispatched store holds the memory unit until the commit, the
    // commit names the head, so an older entry that has not been dispatched can never run and the
    // store can never become the head. The looser rule - "no older entry still owes the unit a
    // request" - is the negation of that cycle, passes these two checks, and still wedges
    // tb_sxrv_core's T10, because a store that sits in the unit that long outlives its four-bit
    // incarnation tag and is completed by a foreign instruction. Until the tag is widened the strict
    // rule is the contract, and these checks pin it.
    //
    // Half one: an older *compute* is dispatched and still running. The store must not start, because
    // it is not the head.
    issue(INSTR_VALU[0], 8'd240);
    wait_dispatch(8'd240, 200);
    issue(enc_store(5'd1, 5'd0), 8'd241);
    wait_cycles(6);
    check("T20 a store does not start while an older entry is still in the queue",
          dispatch_time[8'd241] == 0);
    wait_dispatch(8'd241, 400);
    check("T20 it starts once it is the head", dispatch_time[8'd241] != 0);
    wait_empty(400);
    check("T20 the queue drains", empty);

    // Half two: an older *load* has not been dispatched because its unit will not take it. The store
    // waits for the same reason from the other side - with the store in the unit the load would never
    // run, and the store would never be committed.
    fu_hold[int'(sxrv_pkg::FU_HBLSU)] = 1'b1;
    issue(enc_load(5'd2, 5'd0), 8'd242);
    issue(enc_store(5'd1, 5'd0), 8'd243);
    wait_cycles(20);
    check("T20 a store waits behind an older memory operation that has not started",
          dispatch_time[8'd243] == 0);
    fu_hold[int'(sxrv_pkg::FU_HBLSU)] = 1'b0;
    wait_empty(400);
    check("T20 both drain once the unit is free", empty);
    check("T20 and the store did dispatch after the load", dispatch_time[8'd243] != 0);

    // ------------------------------------------- T21 a DMA launch is granted like a store
    // The copy engine writes memory on its own bus after `dma.2d` completes, so its launch has the
    // same pre-retire permission as a store: the grant names the head and the launch is not offered
    // to the unit until it does. The second half is the dispatch half of the same rule - behind an
    // older entry that has not run, the DMA is not dispatched at all (its unit would refuse it
    // without the grant, and holding a dispatch port for it would prevent the older entry from
    // becoming head).
    issue(enc_dma(5'd0), 8'd244);
    saw_commit     = 1'b0;
    commit_at_head = 1'b0;
    for (int unsigned n = 0; n < 400; n = n + 1) begin
      @(negedge clk);
      if (st_commit_valid) begin
        saw_commit     = 1'b1;
        commit_at_head = (st_commit_idx == 4'(dut.i_viq.head));
      end
      if (empty) break;
    end
    check("T21 a dma.2d at the head is granted its launch", saw_commit);
    check("T21 the DMA launch grant names the head of the queue", commit_at_head);
    check("T21 the launch grant is withdrawn once it retires", !st_commit_valid);

    fu_hold[int'(sxrv_pkg::FU_VFU)] = 1'b1;
    issue(INSTR_VALU[0], 8'd245);
    issue(enc_dma(5'd0), 8'd246);
    wait_cycles(20);
    check("T21 a dma.2d waits behind an older entry that has not run",
          dispatch_time[8'd246] == 0);
    check("T21 and is not granted its launch while it is not the head", !st_commit_valid);
    fu_hold[int'(sxrv_pkg::FU_VFU)] = 1'b0;
    wait_dispatch(8'd246, 400);
    wait_empty(400);
    check("T21 the DMA drains once the older entry retires", empty);
    check("T21 and the DMA then dispatches", dispatch_time[8'd246] != 0);

    // ---------------------------------------- T19 M0.3: a held issue port must not rename
    // hold_i is high for the cycle after every acknowledgement, and CVA6 holds issue_valid through
    // it. The allocation request therefore has to be the *accept*, not "valid and the queue has
    // room": with hold_i high and push_ready high, the second form takes a physical register for an
    // instruction that nothing enqueued, and the register is gone for the rest of the program. The
    // free list does not visibly break - it just slowly empties, so the symptom is a machine that
    // runs one kernel and then cannot allocate, which is the worst way to find out.
    leak_base   = free_pr;
    hold_issue  = 1'b1;
    issue_valid = 1'b1;
    issue_instr = INSTR_VALU[0];
    issue_id    = 8'd230;
    repeat (8) @(negedge clk);
    check("T19 a held issue port does not accept", issue_accept === 1'b0);
    check("T19 a held issue port consumes no physical register", free_pr == leak_base);
    check("T19 a held issue port enqueues nothing", count == 5'd0);
    hold_issue = 1'b0;
    for (int unsigned n = 0; n < 8 && !issue_accept; n++) @(negedge clk);
    check("T19 the held request is taken once the port is released", issue_accept === 1'b1);
    issue_valid = 1'b0;
    wait_cycles(60);
    check("T19 the accepted request still returns its register", empty && (free_pr == leak_base));

    // ------------------------------------------ T22 DMA completion ack retires with the wait
    // The DMA bit must survive a wait that completed but has not retired: a younger kill can
    // drop the wait, and the completion must remain available for a re-issued wait. The
    // acknowledge is emitted only on the retirement edge, not when the VIQ marks the wait complete.
    begin
      int unsigned ack_base;
      flush = 1'b1;
      wait_cycles(1);
      flush = 1'b0;
      wait_cycles(1);
      result_ready = 1'b0;
      dma_done = '0;
      dma_fault = '0;
      dma_kind = '0;
      ack_base = dma_ack_events;
      issue(enc_dmawait(3'd1, 5'd5), 8'd300);
      wait_cycles(4);
      dma_done[1] = 1'b1;
      wait_cycles(12);
      check("T22 a completed wait holds its completion bit until retirement",
            (!empty) && (dma_ack_events == ack_base) && (dma_done[1] === 1'b1));
      // A kill before retirement drops the wait but must not consume the tag's completion.
      flush = 1'b1;
      wait_cycles(1);
      flush = 1'b0;
      wait_cycles(1);
      check("T22 a killed wait does not acknowledge the DMA tag",
            empty && (dma_ack_events == ack_base) && (dma_done[1] === 1'b1));
      // A re-issued wait sees the surviving completion and acknowledges only when it retires.
      result_ready = 1'b1;
      issue(enc_dmawait(3'd1, 5'd5), 8'd301);
      wait_cycles(12);
      check("T22 a re-issued wait retires and consumes the completion",
            empty && (dma_ack_events == ack_base + 1) && (last_dma_ack == 3'd1));
      dma_done = '0;
    end

    // ------------------------------------------- T23 faulting dma.wait with rd != x0
    // A faulting wait with a destination must still surface a precise fault, must drive a
    // result transaction with we = 0 (it cannot write x5), and must carry its tag and cause 7.
    begin
      int unsigned f0, a0;
      f0 = fault_events;
      a0 = dma_ack_events;
      dma_done = '0;
      dma_fault = '0;
      dma_kind = '0;
      dma_fault[2] = 1'b1;
      dma_kind[2]  = 1'b1;
      result_ready = 1'b1;
      issue(enc_dmawait(3'd2, 5'd5), 8'd303);
      wait_cycles(20);
      check("T23 a faulting wait with rd != x0 surfaces a precise fault",
            (fault_events == f0 + 1) && saw_fault &&
            (fault_id_seen == 8'd303) && (fault_cause_seen == 4'd7) &&
            (fault_tval_seen[2:0] == 3'd2));
      check("T23 the faulting wait reports zero vstart and does not write rd",
            (fault_vstart_seen == 16'd0) && (last_rd == 5'd5) && (last_we === 1'b0));
      check("T23 the faulting wait retires and consumes its completion",
            empty && (dma_ack_events == a0 + 1) && (last_dma_ack == 3'd2));
      dma_fault = '0;
      dma_kind = '0;
    end

    // -------------------------------------- T24 VIQ slot reuse clears stale flags and vstart
    // Populate one slot with a completion carrying non-zero flags and vstart, wrap the queue back
    // onto that slot, and retire entries that do not write those fields (a fence and a faulting
    // dma.wait). A reused slot must not leak either field into the new instruction.
    begin
      int unsigned f0;
      flush = 1'b1;
      wait_cycles(1);
      flush = 1'b0;
      wait_cycles(1);
      fflags_clear = 1'b1;
      wait_cycles(1);
      fflags_clear = 1'b0;
      wait_cycles(1);
      check("T24 flags cleared before the reuse test", fflags == 5'd0);
      stub_flags  = 5'b00100;
      stub_vstart = 16'h1234;
      issue(INSTR_VALU[0], 8'd310);
      wait_cycles(30);
      check("T24 the producer deposited a flag into slot 0",
            (fflags & 5'b00100) != 5'd0);
      fflags_clear = 1'b1;
      wait_cycles(1);
      fflags_clear = 1'b0;
      wait_cycles(1);
      check("T24 flags cleared after the producer", fflags == 5'd0);
      // Fifteen completions advance the head from slot 1 through slot 15 back to slot 0.
      for (int unsigned n = 0; n < 15; n++)
        issue(INSTR_VALU[n % 8], 8'(311 + n));
      wait_empty(1000);
      fflags_clear = 1'b1;
      wait_cycles(1);
      fflags_clear = 1'b0;
      wait_cycles(1);
      stub_flags  = 5'd0;
      stub_vstart = 16'h0000;
      // Slot 0 still has the first producer's result fields. A fence pushed into slot 0 must not
      // inherit its stale flags.
      issue(enc_fence(), 8'd330);
      wait_cycles(20);
      check("T24 a fence reusing slot 0 inherits no stale flags",
            empty && (fflags == 5'd0));
      // Slot 1 carries stale vstart=0x1234 from one of the dummy completions. The faulting wait
      // pushed into slot 1 must report vstart = 0.
      f0 = fault_events;
      dma_fault[3] = 1'b1;
      dma_kind[3]  = 1'b0;
      issue(enc_dmawait(3'd3, 5'd5), 8'd331);
      wait_cycles(20);
      check("T24 a dma.wait reusing slot 1 reports zero vstart",
            (fault_events == f0 + 1) && (fault_id_seen == 8'd331) &&
            (fault_vstart_seen == 16'd0) && (last_we === 1'b0));
      dma_fault = '0;
      dma_kind = '0;
    end

    // ------------------------------ T25 a kill in the result-ready retirement cycle
    // Kill has priority over retirement on the same edge: when flush and result_ready are both
    // high while a completed wait with a destination sits at the head, no scalar result handshake
    // occurs, no DMA acknowledge is emitted, the queue is emptied and the completion bitmap is
    // preserved for a later wait. The wait's result transaction and its DMA ack must travel
    // together; neither can happen alone.
    begin
      int unsigned re0, a0, f0;
      flush = 1'b1;
      wait_cycles(1);
      flush = 1'b0;
      wait_cycles(1);
      f0 = fault_events;
      re0 = result_events;
      a0 = dma_ack_events;
      result_ready = 1'b0;
      dma_done = '0;
      dma_fault = '0;
      dma_kind = '0;
      issue(enc_dmawait(3'd3, 5'd5), 8'd340);
      wait_cycles(4);
      dma_done[3] = 1'b1;
      wait_cycles(12);
      check("T25 a completed wait with rd!=x0 waits for its result handshake",
            (!empty) && result_valid && !result_we === 1'b0);
      // The race: result_ready rises on the same cycle as flush.
      @(negedge clk);
      result_ready = 1'b1;
      flush = 1'b1;
      #0.1;
      check("T25 a flush suppresses result_valid even with result_ready high", !result_valid);
      @(negedge clk);
      flush = 1'b0;
      wait_cycles(1);
      check("T25 no scalar result or DMA ack happened on the flush cycle",
            (result_events == re0) && (dma_ack_events == a0) && (fault_events == f0));
      check("T25 the flush empties the queue and preserves the completion bitmap",
            empty && (dma_done[3] === 1'b1));
      // A subsequent wait sees the surviving completion and retires normally.
      issue(enc_dmawait(3'd3, 5'd5), 8'd341);
      wait_cycles(12);
      check("T25 a re-issued wait retires after the suppressed race",
            empty && (result_events == re0 + 1) && (dma_ack_events == a0 + 1) &&
            (last_dma_ack == 3'd3));
      dma_done = '0;
    end

    // ------------------- T26 vl=0 zero-length no-op allocation and rename policy
    // Every vector-writing instruction whose architectural effect is empty at vl=0 must
    // not allocate a fresh physical register: the lane/unit may write nothing (vta=1) or
    // copy the old vd into a fresh register (vta=0), and either way committing a fresh
    // register can lose the old architectural value or expose an unwritten one.  The
    // exception is vmread, whose accumulator half-tile transfer is independent of vl.
    begin
      logic [7:0] base_free;
      logic [sxrv_pkg::PR_BITS-1:0] m0;
      logic [7:0] id0;
      flush = 1'b1;
      wait_cycles(1);
      flush = 1'b0;
      wait_cycles(1);
      vl_valid = 1'b1;
      vl = 64'd0;
      base_free = free_pr;

      // 1. SFU legal exp2, vd != vs2, vta=1.  No allocation, no rename, no writes.
      vtype = 64'h0000_0000_0000_0050; // SEW=32, LMUL=1, vta=1
      m0 = dut.i_rat.arch[8];
      id0 = 8'd160;
      issue(enc_vsfu(6'd1, 5'd8, 5'd9), id0);
      check("T26 vsfu vl=0 vta=1 allocates no physical register",
            (free_pr == base_free) && (dut.i_rat.spec[8] == m0) &&
            (dut.i_rat.arch[8] == m0));
      // A dependent consumer immediately behind it sees the original mapping and dispatches.
      issue(enc_opv(sxrv_pkg::F6_VADD, 5'd10, 5'd8, 5'd9), 8'd161);
      wait_dispatch(8'd161, 100);
      check("T26 consumer of a vl=0 vsfu still reads the old physical mapping",
            (dispatch_time[8'd161] != 0) && (disp_src1[8'd161] == m0));
      wait_empty(300);
      check("T26 vsfu vl=0 vta=1 drains and returns the free list", free_pr == base_free);

      // 2. SFU vta=0: even the old-vd tail copy path must not rename/allocate.
      vtype = 64'h0000_0000_0000_0010; // SEW=32, LMUL=1, vta=0
      m0 = dut.i_rat.arch[8];
      issue(enc_vsfu(6'd1, 5'd8, 5'd9), 8'd162);
      check("T26 vsfu vl=0 vta=0 allocates no physical register",
            (free_pr == base_free) && (dut.i_rat.spec[8] == m0) &&
            (dut.i_rat.arch[8] == m0));
      wait_empty(300);
      check("T26 vsfu vl=0 vta=0 drains", free_pr == base_free);

      // 3. SFU with vd == vs2, vta=1: destination must keep its old value.
      vtype = 64'h0000_0000_0000_0050;
      m0 = dut.i_rat.arch[8];
      issue(enc_vsfu(6'd1, 5'd8, 5'd8), 8'd163);
      check("T26 vsfu vd==vs2 vl=0 allocates no physical register",
            (free_pr == base_free) && (dut.i_rat.spec[8] == m0) &&
            (dut.i_rat.arch[8] == m0));
      wait_empty(300);
      check("T26 vsfu vd==vs2 vl=0 drains", free_pr == base_free);

      // 4. Ordinary OP_VALU vadd, vta=1 and vta=0, vl=0: same policy.
      vtype = 64'h0000_0000_0000_0058; // SEW=64, LMUL=1, vta=1
      m0 = dut.i_rat.arch[8];
      issue(enc_opv(sxrv_pkg::F6_VADD, 5'd8, 5'd9, 5'd10), 8'd164);
      check("T26 vadd vl=0 vta=1 allocates no physical register",
            (free_pr == base_free) && (dut.i_rat.spec[8] == m0) &&
            (dut.i_rat.arch[8] == m0));
      wait_empty(300);
      vtype = 64'h0000_0000_0000_0018; // SEW=64, LMUL=1, vta=0
      m0 = dut.i_rat.arch[8];
      issue(enc_opv(sxrv_pkg::F6_VADD, 5'd8, 5'd9, 5'd10), 8'd165);
      check("T26 vadd vl=0 vta=0 allocates no physical register",
            (free_pr == base_free) && (dut.i_rat.spec[8] == m0) &&
            (dut.i_rat.arch[8] == m0));
      wait_empty(300);
      check("T26 op_valu vl=0 drains", free_pr == base_free);

      // 5. OP_VMREAD is deliberately retained: its tile length is independent of vl.
      m0 = dut.i_rat.arch[8];
      fu_hold[1] = 1'b1; // hold MXU so the allocation can be observed before retire
      issue(enc_vmread(5'd8, 3'd0, 1'b0), 8'd166);
      check("T26 vmread vl=0 still allocates a fresh physical register",
            (free_pr == base_free - 8'd1) && (dut.i_rat.spec[8] != m0));
      fu_hold[1] = 1'b0;
      wait_empty(500);
      check("T26 vmread vl=0 drains and returns the register",
            (free_pr == base_free) && (dut.i_rat.arch[8] == m0));
      vl = 64'd256;
      vtype = 64'h0;
    end

    // ------------------- T27 general LMUL group allocation and legality
    begin
      int unsigned f0;
      logic [7:0] free0;
      logic [sxrv_pkg::PR_BITS-1:0] a6, a7;
      vl_valid = 1'b0;
      @(negedge clk);
      free0 = free_pr;
      issue_rs(enc_vsetvli(5'd5, 5'd6, 8'hD9), 8'd400, 64'd64, 64'd0);
      wait_cycles(10);
      check("T27 vsetvli sets SEW64 LMUL2",
            dut.i_vcsr.vtype_spec_o == 64'hD9);
      @(negedge clk);
      f0 = fault_events;
      issue(32'h022202d7, 8'd401);   // vadd vd5 (misaligned at LMUL2)
      wait_cycles(20);
      check("T27 LMUL2 misaligned destination faults precisely",
            (fault_events == f0 + 1) && (fault_cause_seen == 4'd2) &&
            (fault_tval_seen[31:0] == 32'h022202d7));
      check("T27 rejected group allocates nothing", free_pr == free0);
      a6 = dut.i_rat.arch[6];
      a7 = dut.i_rat.arch[7];
      @(negedge clk);
      f0 = fault_events;
      issue(32'h02220357, 8'd402);   // vadd vd6,vs2=2,vs1=4 (all aligned groups)
      wait_empty(600);
      check("T27 aligned LMUL2 group completes and commits both members",
            (fault_events == f0) && (free_pr == free0) &&
            (dut.i_rat.arch[6] != a6) && (dut.i_rat.arch[7] != a7) &&
            (dut.i_rat.spec[6] == dut.i_rat.arch[6]) &&
            (dut.i_rat.spec[7] == dut.i_rat.arch[7]));
      vl = 64'd256; vtype = 64'h0; vl_valid = 1'b1;
    end

    $display("---------------------------------------------");
    $display("checks=%0d errors=%0d (cycles=%0d)", checks, errors, cycle);
    if (errors == 0) $display("PASS tb_sxrv_sequencer");
    else             $display("FAIL tb_sxrv_sequencer");
    $finish;
  end

  initial begin
    #400000;
    $display("FAIL tb_sxrv_sequencer: timeout");
    $finish;
  end

  // Store encoder is kept for the address-order test added in v1.
  logic unused_ok;
  assign unused_ok = (enc_store(5'd1, 5'd1) == 32'h0);

endmodule
