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
  logic             vl_valid;
  logic             kill_valid;
  logic [ID_W-1:0]  kill_id;
  logic             flush;

  logic             result_valid, result_ready;
  logic [ID_W-1:0]  result_id;
  logic [63:0]      result_data;
  logic [4:0]       result_rd;
  logic             result_we;

  logic             fault_valid;
  logic [ID_W-1:0]  fault_id;
  logic [63:0]      fault_tval;

  logic [DISP_PORTS-1:0] disp_valid, disp_ready, disp_fire;
  disp_req_t        disp_req [DISP_PORTS];
  logic [NUM_FU-1:0] done_valid;
  done_t            done [NUM_FU];
  logic [DMA_TAGS-1:0] dma_done;

  logic busy, empty, full, barrier;
  logic [4:0] count;
  logic [7:0] free_pr;
  logic [31:0] perf_accept, perf_dispatch, perf_dual, perf_fence;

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
      .vl_i              (vl),
      .vtype_i           (vtype),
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
      .fault_id_o        (fault_id),
      .fault_tval_o      (fault_tval),
      .disp_valid_o      (disp_valid),
      .disp_ready_i      (disp_ready),
      .disp_req_o        (disp_req),
      .disp_fire_o       (disp_fire),
      .done_valid_i      (done_valid),
      .done_i            (done),
      .dma_done_i        (dma_done),
      .busy_o            (busy),
      .empty_o           (empty),
      .full_o            (full),
      .count_o           (count),
      .free_pr_o         (free_pr),
      .barrier_o         (barrier),
      .perf_accept_o     (perf_accept),
      .perf_dispatch_o   (perf_dispatch),
      .perf_dual_o       (perf_dual),
      .perf_fence_stall_o(perf_fence)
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
        .done_valid_o (done_valid[f]),
        .done_o       (done[f])
    );
  end

  always_comb begin
    disp_ready[0] = fu_ready[disp_req[0].fu];
    disp_ready[1] = fu_ready[disp_req[1].fu];
  end

  // ---------------------------------------------------------------------------
  // Monitors
  // ---------------------------------------------------------------------------
  int unsigned dispatch_time [256];
  bit          saw_result_71;
  bit          saw_barrier;
  bit          saw_dual;

  always @(posedge clk) begin
    cycle <= cycle + 1;
    if (!rst_n) begin
      for (int unsigned i = 0; i < 256; i++) dispatch_time[i] <= 0;
      saw_result_71 <= 1'b0;
      saw_barrier   <= 1'b0;
      saw_dual      <= 1'b0;
    end else begin
      for (int unsigned p = 0; p < DISP_PORTS; p++) begin
        if (disp_fire[p]) dispatch_time[disp_req[p].id] <= cycle;
      end
      if (perf_dual != 0) saw_dual <= 1'b1;
      if (barrier) saw_barrier <= 1'b1;
      if (result_valid && result_ready && result_id == 8'd71) saw_result_71 <= 1'b1;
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

  task automatic issue(input logic [31:0] instr, input logic [ID_W-1:0] id);
    while (!issue_ready) @(negedge clk);
    issue_valid = 1'b1;
    issue_instr = instr;
    issue_id    = id;
    accepts_expected++;
    @(negedge clk);
    issue_valid = 1'b0;
  endtask

  // Encoders for the provisional opcode map (v0)
  function automatic logic [31:0] enc_opv(input logic [5:0] f6, input logic [4:0] vd,
                                          input logic [4:0] vs1, input logic [4:0] vs2);
    return {f6, 1'b1, vs2, vs1, 3'b111, vd, 7'b1010111};
  endfunction
  function automatic logic [31:0] enc_load(input logic [4:0] vd, input logic [4:0] rs1);
    return {6'h00, 1'b1, 5'b0, rs1, 3'b111, vd, 7'b0000111};
  endfunction
  function automatic logic [31:0] enc_store(input logic [4:0] vs2, input logic [4:0] rs1);
    return {6'h00, 1'b1, vs2, rs1, 3'b111, 5'b0, 7'b0100111};
  endfunction
  function automatic logic [31:0] enc_dma(input logic [4:0] rd);
    return {6'h00, 1'b1, 5'b0, 5'b0, 3'b000, rd, 7'b0001011};
  endfunction
  function automatic logic [31:0] enc_dmawait(input logic [2:0] tag, input logic [4:0] rd);
    return {6'h3F, 1'b1, 5'b0, 2'b00, tag, 3'b111, rd, 7'b1010111};
  endfunction
  function automatic logic [31:0] enc_fence();
    return {6'h3E, 1'b1, 5'b0, 5'b0, 3'b111, 5'b0, 7'b1010111};
  endfunction

  logic [31:0] INSTR_VALU [0:7];
  logic [31:0] INSTR_VLD  [0:7];

  // ---------------------------------------------------------------------------
  // Stimulus
  // ---------------------------------------------------------------------------
  initial begin
    issue_valid = 0; issue_instr = '0; issue_id = '0;
    issue_rs1 = '0; issue_rs2 = '0; issue_rs_valid = 1'b1;
    vl = 64'd256; vtype = 64'h0; vl_valid = 1'b1;
    kill_valid = 1'b0; kill_id = '0; flush = 1'b0;
    result_ready = 1'b1;
    dma_done = '0;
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
    wait_cycles(2);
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
    check("T6 consumer waited for the load to complete",
          (dispatch_time[50] != 0) && (dispatch_time[51] != 0) &&
          ((dispatch_time[51] - dispatch_time[50]) >= LAT_HBLSU));
    check("T6 drained", empty);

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
    issue(enc_dma(5'd0), 8'd70);
    issue(enc_dmawait(3'd3, 5'd5), 8'd71);
    issue(INSTR_VALU[3], 8'd72);
    wait_cycles(30);
    check("T8 dma.wait not dispatched without its tag", dispatch_time[71] == 0);
    dma_done[3] = 1'b1;
    wait_cycles(10);
    check("T8 dma.wait dispatched once the tag completed", dispatch_time[71] != 0);
    check("T8 scalar result observed for the wait", saw_result_71);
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
