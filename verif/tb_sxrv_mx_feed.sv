// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Directed bench for the matrix operand streaming frontend.
//
// Shape: N = 8, KM = 8, DMA beat = 8 bytes. A panel row is 32 bytes, so every row is assembled
// from four partial beats - the path a narrow bus exercises and the one the die's 128-bit rows
// need when the DMA beat is narrower than a row. Two real `sxrv_mx_operand` stores are attached
// to the A and B ports, so the feed's panel states and the stores' READY/epoch/length views are
// checked against each other rather than against a model.
//
// Groups:
//   A  a four-step A panel assembled from 16 beats commits at epoch 1, len 4, exact data;
//   B  the same for B and the panel-state READY transitions;
//   C  claim moves READY -> ACTIVE, an active buffer refuses DMA beats until release, and
//      release moves ACTIVE -> FREE directly;
//   D  a mid-transfer error aborts the fill without a commit and a clean refill succeeds;
//   E  ping-pong: panel 1 can be claimed ACTIVE while panel 0 is refilled and committed;
//   F  a packed INT8 byte stream in the +0x1000 window expands to one live byte per word.

`timescale 1ns/1ps

module tb_sxrv_mx_feed;

  localparam int unsigned N = 8;
  localparam int unsigned KM = 8;
  localparam int unsigned BYTES = 8;
  localparam int unsigned ROW_BYTES = 4 * N;
  localparam logic [31:0] PANEL_BASE = 32'h4000_0000;
  localparam int unsigned EPW = 4;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #1 clk = ~clk;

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

  // ------------------------------------------------------------------ DUT
  logic        dst_valid, dst_ready, dst_last;
  logic [31:0] dst_addr;
  logic [63:0] dst_data;
  logic [7:0]  dst_strb;
  logic        dst_err, dst_fault, dst_idle;
  logic        a_en, a_start, a_commit, a_panel, a_ready;
  logic [2:0]  a_step;
  logic [N-1:0][31:0] a_data;
  logic        a_en1;
  logic [2:0]  a_step1;
  logic [N-1:0][31:0] a_data1;
  logic        b_en, b_start, b_commit, b_panel, b_ready;
  logic [2:0]  b_step;
  logic [N-1:0][31:0] b_data;
  logic        b_en1;
  logic [2:0]  b_step1;
  logic [N-1:0][31:0] b_data1;
  logic        claim_valid, claim_panel, release_valid, release_panel;
  logic        cancel_valid, cancel_panel;
  logic        abort;
  logic [3:0][2:0] panel_state;
  logic [31:0] perf_commits, perf_aborts, perf_stalls;

  sxrv_mx_feed #(
      .N        (N),
      .KM       (KM),
      .BYTES    (BYTES),
      .ADDR_W   (32),
      .PANEL_BASE(PANEL_BASE)
  ) dut (
      .clk_i                (clk),
      .rst_ni               (rst_n),
      .dst_valid_i          (dst_valid),
      .dst_ready_o          (dst_ready),
      .dst_last_i           (dst_last),
      .dst_eol_i            (dst_last),
      .dst_addr_i           (dst_addr),
      .dst_data_i           (dst_data),
      .dst_strb_i           (dst_strb),
      .dst_err_i            (dst_err),
      .dst_fault_i          (dst_fault),
      .dst_idle_o           (dst_idle),
      .dst_wr_idle_o        (),
      .fill_meta_i          ('0),
      .clear_ready_i        (1'b0),
      .panel_meta_o         (),
      .a_wr_en_o            (a_en),
      .a_wr_start_o         (a_start),
      .a_wr_commit_o        (a_commit),
      .a_wr_panel_o         (a_panel),
      .a_wr_step_o          (a_step),
      .a_wr_data_o          (a_data),
      .a_wr1_en_o           (a_en1),
      .a_wr1_step_o         (a_step1),
      .a_wr1_data_o         (a_data1),
      .a_wr_ready_i         (a_ready),
      .b_wr_en_o            (b_en),
      .b_wr_start_o         (b_start),
      .b_wr_commit_o        (b_commit),
      .b_wr_panel_o         (b_panel),
      .b_wr_step_o          (b_step),
      .b_wr_data_o          (b_data),
      .b_wr1_en_o           (b_en1),
      .b_wr1_step_o         (b_step1),
      .b_wr1_data_o         (b_data1),
      .b_wr_ready_i         (b_ready),
      .panel_claim_valid_i  (claim_valid),
      .panel_claim_panel_i  (claim_panel),
      .panel_release_valid_i(release_valid),
      .panel_release_panel_i(release_panel),
      .panel_cancel_valid_i (cancel_valid),
      .panel_cancel_panel_i (cancel_panel),
      .abort_o              (abort),
      .panel_state_o        (panel_state),
      .perf_commits_o       (perf_commits),
      .perf_aborts_o        (perf_aborts),
      .perf_stalls_o        (perf_stalls)
  );

  // ------------------------------------------------------------------ two operand stores
  logic flush;
  logic [1:0] rd_panel;
  logic [3:0] rd_epoch;
  logic [2:0] rd_step;
  logic rd_release;
  logic [1:0] a_rdy, b_rdy;
  logic [1:0][3:0] a_epoch, b_epoch;
  logic [1:0][3:0] a_len, b_len;
  logic a_rvalid, b_rvalid;
  logic [N-1:0][31:0] a_rdata, b_rdata;
  logic [1:0][31:0] a_fill_c, b_fill_c, a_read_c, b_read_c;

  sxrv_mx_operand #(
      .N(N), .PW(2), .KM(KM), .EPW(EPW)
  ) i_a (
      .clk_i       (clk),
      .rst_ni      (rst_n),
      .flush_i     (flush | abort),
      .clear_ready_i(1'b0),
      .wr_valid_i  (a_en),
      .wr_ready_o  (a_ready),
      .wr_panel_i  (a_panel),
      .wr_step_i   (a_step),
      .wr_data_i   (a_data),
      .wr_start_i  (a_start),
      .wr_commit_i (a_commit),
      .wr1_valid_i (a_en1),
      .wr1_step_i  (a_step1),
      .wr1_data_i  (a_data1),
      .rd_panel_i  (rd_panel),
      .rd_epoch_i  (rd_epoch),
      .rd_step_i   (rd_step),
      .rd_valid_o  (a_rvalid),
      .rd_data_o   (a_rdata),
      .rd_release_i(rd_release),
      .ready_o     (a_rdy),
      .epoch_o     (a_epoch),
      .len_o       (a_len),
      .perf_fill_o (a_fill_c),
      .perf_read_o (a_read_c)
  );

  sxrv_mx_operand #(
      .N(N), .PW(2), .KM(KM), .EPW(EPW)
  ) i_b (
      .clk_i       (clk),
      .rst_ni      (rst_n),
      .flush_i     (flush | abort),
      .clear_ready_i(1'b0),
      .wr_valid_i  (b_en),
      .wr_ready_o  (b_ready),
      .wr_panel_i  (b_panel),
      .wr_step_i   (b_step),
      .wr_data_i   (b_data),
      .wr_start_i  (b_start),
      .wr_commit_i (b_commit),
      .wr1_valid_i (b_en1),
      .wr1_step_i  (b_step1),
      .wr1_data_i  (b_data1),
      .rd_panel_i  (rd_panel),
      .rd_epoch_i  (rd_epoch),
      .rd_step_i   (rd_step),
      .rd_valid_o  (b_rvalid),
      .rd_data_o   (b_rdata),
      .rd_release_i(rd_release),
      .ready_o     (b_rdy),
      .epoch_o     (b_epoch),
      .len_o       (b_len),
      .perf_fill_o (b_fill_c),
      .perf_read_o (b_read_c)
  );

  // ------------------------------------------------------------------ paired-lane observations
  int unsigned a_pairs = 0;
  int unsigned b_pairs = 0;
  int unsigned pair_proto_err = 0;
  always @(posedge clk) begin
    if (rst_n) begin
      if (a_en && a_ready && a_en1) a_pairs = a_pairs + 1;
      if (b_en && b_ready && b_en1) b_pairs = b_pairs + 1;
      if (a_en1 && !a_en) pair_proto_err = pair_proto_err + 1;
      if (b_en1 && !b_en) pair_proto_err = pair_proto_err + 1;
      if (a_en1 && (int'(a_step1) != (int'(a_step) + 1))) pair_proto_err = pair_proto_err + 1;
      if (b_en1 && (int'(b_step1) != (int'(b_step) + 1))) pair_proto_err = pair_proto_err + 1;
    end
  end

  // ------------------------------------------------------------------ helpers
  function automatic logic [31:0] word_of(input logic op, input logic panel,
                                          input int unsigned step, input int unsigned w);
    return 32'hA000_0000 ^ (32'(op) << 28) ^ (32'(panel) << 24) ^
           (32'(step) << 8) ^ 32'(w);
  endfunction

  function automatic logic [31:0] panel_addr(input logic op, input logic panel,
                                             input int unsigned step, input int unsigned beat);
    return PANEL_BASE +
           (op ? 32'h0000_0800 : 32'h0000_0000) +
           (panel ? 32'h0000_0400 : 32'h0000_0000) +
           32'(step * ROW_BYTES) + 32'(beat * BYTES);
  endfunction

  task automatic idle_cycle;
    begin
      @(negedge clk);
    end
  endtask

  // One DMA beat. `err` / `fault` let a group stage an error on or beside a beat.
  task automatic send_beat(input logic [31:0] addr, input logic [63:0] data,
                           input logic last, input logic err = 1'b0,
                           input logic fault = 1'b0);
    begin
      @(negedge clk);
      dst_valid = 1'b1;
      dst_addr  = addr;
      dst_data  = data;
      dst_strb  = '1;
      dst_last  = last;
      dst_err   = err;
      dst_fault = fault;
      #0;
      while (!dst_ready) begin
        @(negedge clk);
        #0;
      end
      @(negedge clk);
      dst_valid = 1'b0;
      dst_last  = 1'b0;
      dst_err   = 1'b0;
      dst_fault = 1'b0;
    end
  endtask

  // One byte-offset panel row: ROW_BYTES / BYTES beats, last flagged on the final beat of the
  // panel when `final` is set. Beat k carries the row bytes k*BYTES .. k*BYTES+BYTES-1.
  task automatic send_row(input logic op, input logic panel, input int unsigned step,
                          input logic is_last, input logic err_final = 1'b0);
    begin
      for (int unsigned beat = 0; beat < (ROW_BYTES / BYTES); beat++) begin
        logic [63:0] data;
        data = '0;
        for (int unsigned b = 0; b < BYTES; b++) begin
          automatic int unsigned ridx;
          automatic int unsigned w;
          automatic int unsigned lane;
          ridx = beat * BYTES + b;
          w    = ridx / 4;
          lane = ridx % 4;
          data[b*8 +: 8] = word_of(op, panel, step, w)[lane*8 +: 8];
        end
        send_beat(panel_addr(op, panel, step, beat), data,
                  is_last && (beat == (ROW_BYTES / BYTES) - 1),
                  err_final && (beat == (ROW_BYTES / BYTES) - 1));
      end
    end
  endtask

  task automatic send_panel(input logic op, input logic panel, input int unsigned steps);
    begin
      for (int unsigned s = 0; s < steps; s++)
        send_row(op, panel, s, (s == steps - 1));
    end
  endtask

  task automatic check_panel_data(input string what, input logic op, input logic panel,
                                  input int unsigned steps, input logic [3:0] ep);
    int unsigned bad;
    begin
      bad = 0;
      for (int unsigned s = 0; s < steps; s++) begin
        @(negedge clk);
        rd_panel = panel;
        rd_epoch = ep;
        rd_step  = 3'(s);
        #0;
        for (int unsigned w = 0; w < N; w++) begin
          if (!(op ? b_rvalid : a_rvalid)) bad++;
          if ((op ? b_rdata[w] : a_rdata[w]) !== word_of(op, panel, s, w)) bad++;
        end
      end
      check(what, bad == 0);
    end
  endtask

  task automatic do_claim(input logic panel);
    begin
      @(negedge clk);
      claim_valid = 1'b1;
      claim_panel = panel;
      @(negedge clk);
      claim_valid = 1'b0;
    end
  endtask

  task automatic do_release(input logic panel, input logic [3:0] ep);
    begin
      @(negedge clk);
      rd_panel    = panel;
      rd_epoch    = ep;
      rd_release  = 1'b1;
      release_valid = 1'b1;
      release_panel = panel;
      @(negedge clk);
      rd_release    = 1'b0;
      release_valid = 1'b0;
    end
  endtask

  // ------------------------------------------------------------------ tests
  initial begin
    dst_valid = 0; dst_last = 0; dst_addr = '0; dst_data = '0; dst_strb = '0;
    dst_err = 0; dst_fault = 0;
    claim_valid = 0; claim_panel = 0; release_valid = 0; release_panel = 0;
    cancel_valid = 0; cancel_panel = 0;
    flush = 0;
    rd_panel = '0; rd_epoch = '0; rd_step = '0; rd_release = 0;
    repeat (3) @(posedge clk);
    @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    check("reset: feed idle and all four panels FREE",
          dst_idle && (panel_state == '0) && !a_rdy[0] && !b_rdy[0]);
    check("reset: operand stores present nothing", !a_rvalid && !b_rvalid);

    // ------------------------------------------------------------------ A panel 0, 4 steps
    begin
      logic [31:0] c0;
      c0 = perf_commits;
      send_panel(1'b0, 1'b0, 4);
      idle_cycle();
      check("A A0 panel committed with four steps",
            (panel_state[0] == 3'd2) && a_rdy[0] && (a_len[0] == 4'd4) &&
            (a_epoch[0] == 4'd1) && (perf_commits == c0 + 1));
      check("A feed is idle after the commit", dst_idle);
      check_panel_data("A A0 row-assembled data exact over four steps", 1'b0, 1'b0, 4, 4'd1);
    end

    // ------------------------------------------------------------------ B panel 0, 4 steps
    begin
      logic [31:0] c0;
      c0 = perf_commits;
      send_panel(1'b1, 1'b0, 4);
      idle_cycle();
      check("B B0 panel committed with four steps",
            (panel_state[2] == 3'd2) && b_rdy[0] && (b_len[0] == 4'd4) &&
            (b_epoch[0] == 4'd1) && (perf_commits == c0 + 1));
      check_panel_data("B B0 row-assembled data exact over four steps", 1'b1, 1'b0, 4, 4'd1);
    end

    // ------------------------------------------------------------------ claim/active/release
    begin
      logic [31:0] s0;
      // Claim panel 0 and verify both operand buffers become ACTIVE.
      do_claim(1'b0);
      idle_cycle();
      check("C claim moves A0 and B0 from READY to ACTIVE",
            (panel_state[0] == 3'd3) && (panel_state[2] == 3'd3));
      // A DMA beat aimed at an ACTIVE buffer must stall (ready low) and not alter state.
      @(negedge clk);
      dst_valid = 1'b1;
      dst_addr  = panel_addr(1'b0, 1'b0, 0, 0);
      dst_data  = 64'hFFFF_FFFF_FFFF_FFFF;
      dst_strb  = '1;
      dst_last  = 1'b0;
      s0        = perf_stalls;
      #0;
      check("C active A0 refuses the DMA beat", !dst_ready);
      repeat (3) begin
        @(negedge clk);
        #0;
        check("C the blocked beat stays blocked", !dst_ready);
      end
      @(negedge clk);
      dst_valid = 1'b0;
      dst_strb  = '0;
      check("C blocked beats count bridge stalls", perf_stalls > s0);
      // A cancelled speculative consumer returns the panel to READY without releasing the
      // producer's committed contents; the store stays READY and the same panel can be claimed
      // again for replay.
      @(negedge clk);
      cancel_valid = 1'b1;
      cancel_panel = 1'b0;
      @(negedge clk);
      cancel_valid = 1'b0;
      idle_cycle();
      check("C cancel returns ACTIVE to READY and keeps the committed panel",
            (panel_state[0] == 3'd2) && (panel_state[2] == 3'd2) &&
            a_rdy[0] && b_rdy[0]);
      do_claim(1'b0);
      idle_cycle();
      check("C a replayed claim takes the preserved panel again",
            (panel_state[0] == 3'd3) && (panel_state[2] == 3'd3));
      // Release the claimed panel: it returns to FREE in one edge, and the store returns IDLE.
      do_release(1'b0, 4'd1);
      #0;
      check("C store released panel 0", !a_rdy[0] || !b_rdy[0]);
      idle_cycle();
      check("C feed shows FREE after release",
            (panel_state[0] == 3'd0) && (panel_state[2] == 3'd0));
      idle_cycle();
      check("C panel 0 is FREE after release",
            (panel_state[0] == 3'd0) && (panel_state[2] == 3'd0) &&
            !a_rdy[0] && !b_rdy[0]);
    end

    // ------------------------------------------------------------------ error abort
    begin
      logic [31:0] c0, ab0;
      c0  = perf_commits;
      ab0 = perf_aborts;
      // Emit the first row of A panel 1 (opens a FILL in the store), then error the next beat.
      send_row(1'b0, 1'b1, 0, 1'b0);
      idle_cycle();
      check("D an in-progress A1 row leaves the store filling, not READY",
            (panel_state[1] == 3'd1) && !a_rdy[1] && (dst_idle == 1'b0));
      send_beat(panel_addr(1'b0, 1'b1, 1, 0), 64'h0, 1'b0, 1'b1, 1'b0);
      idle_cycle();
      check("D the error aborts the partial fill without a commit",
            abort || (panel_state[1] == 3'd0));
      // A real copy keeps sending its remaining beats and ends with a last beat; the feed
      // discards them until that terminator and then returns to idle without publishing.
      send_beat(panel_addr(1'b0, 1'b1, 1, 1), 64'h0, 1'b1, 1'b0, 1'b0);
      idle_cycle();
      check("D the aborted buffer is FREE and not READY",
            (panel_state[1] == 3'd0) && !a_rdy[1] &&
            (perf_commits == c0) && (perf_aborts > ab0));
      // Clean refill of the same panel succeeds and commits normally.
      send_panel(1'b0, 1'b1, 3);
      idle_cycle();
      check("D a clean refill after an aborted fill commits",
            (panel_state[1] == 3'd2) && a_rdy[1] && (a_len[1] == 4'd3) &&
            (perf_commits == c0 + 1));
      check_panel_data("D clean refill data exact over three steps", 1'b0, 1'b1, 3, 4'd1);
    end

    // ------------------------------------------------------------------ ping-pong overlap
    begin
      // Panel 1 A/B: fill B1 and claim panel1 while panel0 is refilled and committed.
      send_panel(1'b1, 1'b1, 2);
      idle_cycle();
      // Claim panel 1 needs both A1 and B1 READY. Fill A1 if not already; A1 is READY from D.
      check("E A1 and B1 ready for panel 1",
            (panel_state[1] == 3'd2) && (panel_state[3] == 3'd2));
      do_claim(1'b1);
      idle_cycle();
      check("E panel 1 is ACTIVE",
            (panel_state[1] == 3'd3) && (panel_state[3] == 3'd3));
      // While panel 1 is active, refill panel 0 and commit it.
      send_panel(1'b0, 1'b0, 2);
      send_panel(1'b1, 1'b0, 2);
      idle_cycle();
      check("E panel 0 refilled and READY while panel 1 is ACTIVE",
            (panel_state[0] == 3'd2) && (panel_state[2] == 3'd2) &&
            (panel_state[1] == 3'd3) && (panel_state[3] == 3'd3));
      do_release(1'b1, 4'd1);
      idle_cycle();
      idle_cycle();
      check("E panel 1 free after release while panel 0 stays READY",
            (panel_state[1] == 3'd0) && (panel_state[3] == 3'd0) &&
            !a_rdy[1] && !b_rdy[1] &&
            (panel_state[0] == 3'd2) && (panel_state[2] == 3'd2));
    end

    // ------------------------------------------------------------------ packed INT8 expansion
    // Four 8-byte beats in the packed window supply four steps of eight packed bytes each.
    // The feed accumulates the byte count across beats and expands every byte into the low byte
    // of a 32-bit word in the internal panel store.
    begin
      logic [63:0] d;
      int unsigned bad;
      for (int unsigned st = 0; st < 4; st++) begin
        d = '0;
        for (int unsigned w = 0; w < 8; w++)
          d[w*8 +: 8] = word_of(1'b0, 1'b1, st, w)[7:0];
        send_beat(PANEL_BASE + 32'h1400 + st*8, d, (st == 3));
      end
      repeat (6) @(negedge clk);
      check("F packed A panel expanded and committed with four steps",
            (panel_state[1] == 3'd2) && a_rdy[1] && (a_len[1] == 4'd4) &&
            (a_epoch[1] == 4'd2));
      for (int unsigned st = 0; st < 4; st++) begin
        d = '0;
        for (int unsigned w = 0; w < 8; w++)
          d[w*8 +: 8] = word_of(1'b1, 1'b1, st, w)[7:0];
        send_beat(PANEL_BASE + 32'h1C00 + st*8, d, (st == 3));
      end
      repeat (6) @(negedge clk);
      check("F packed B panel at the packed-window buffer 3 commits",
            (panel_state[3] == 3'd2) && b_rdy[1] && (b_len[1] == 4'd4) &&
            (b_epoch[1] == 4'd2));
      bad = 0;
      for (int unsigned st = 0; st < 4; st++) begin
        @(negedge clk);
        rd_panel = 1'b1;
        rd_epoch = 4'd2;
        rd_step  = 3'(st);
        #0;
        for (int unsigned w = 0; w < 8; w++) begin
          if (!a_rvalid || (a_rdata[w] !== {24'd0, word_of(1'b0, 1'b1, st, w)[7:0]}))
            bad++;
          if (!b_rvalid || (b_rdata[w] !== {24'd0, word_of(1'b1, 1'b1, st, w)[7:0]}))
            bad++;
        end
      end
      check("F packed bytes expand to one live byte per 32-bit word", bad == 0);
      do_claim(1'b1);
      idle_cycle();
      do_release(1'b1, 4'd2);
      idle_cycle();
      idle_cycle();
      check("F packed panel pair releases to FREE",
            (panel_state[1] == 3'd0) && (panel_state[3] == 3'd0) &&
            !a_rdy[1] && !b_rdy[1]);
    end

    // ---------------------------------------------------------------- G: EOL reserve and pairs
    // A packed row revealed step by step before its EOL: the newest complete step is held in
    // reserve and no pair may cross it, so after three beats of a four-step row len is two and
    // no pair has fired. The EOL then releases the reserve and the final pair commits in one edge.
    begin
      logic [63:0] d;
      int unsigned ap0, epA, bad;
      epA = int'(a_epoch[1]) + 1;
      ap0 = a_pairs;
      for (int unsigned st = 0; st < 3; st++) begin
        d = '0;
        for (int unsigned w = 0; w < 8; w++)
          d[w*8 +: 8] = word_of(1'b0, 1'b1, st, w)[7:0];
        send_beat(PANEL_BASE + 32'h1400 + st*8, d, 1'b0);
      end
      repeat (8) @(negedge clk);
      check("G before EOL: newest complete step is held in reserve",
            (panel_state[1] == 3'd1) && !a_rdy[1] && (a_len[1] == 4'd2) &&
            (a_pairs == ap0));
      d = '0;
      for (int unsigned w = 0; w < 8; w++)
        d[w*8 +: 8] = word_of(1'b0, 1'b1, 3, w)[7:0];
      send_beat(PANEL_BASE + 32'h1400 + 3*8, d, 1'b1);
      repeat (8) @(negedge clk);
      check("G EOL pair commits the four-step panel",
            (panel_state[1] == 3'd2) && a_rdy[1] && (a_len[1] == 4'd4) &&
            (a_epoch[1] == 4'(epA)) && (a_pairs > ap0));
      bad = 0;
      for (int unsigned st = 0; st < 4; st++) begin
        @(negedge clk);
        rd_panel = 1'b1;
        rd_epoch = 4'(epA);
        rd_step  = 3'(st);
        #0;
        for (int unsigned w = 0; w < 8; w++)
          if (!a_rvalid || (a_rdata[w] !== {24'd0, word_of(1'b0, 1'b1, st, w)[7:0]}))
            bad++;
      end
      check("G EOL-paired panel data exact over four steps", bad == 0);
    end

    // ---------------------------------------------------------------- H: odd K paired delivery
    // A three-step packed panel on both operands: the emitter writes the first single step, then
    // the remaining adjacent pair carries the commit. Both A and B exercise the paired lane.
    begin
      logic [63:0] d;
      int unsigned epA, epB, ap0, bp0, bad;
      do_claim(1'b0);
      idle_cycle();
      do_release(1'b0, 4'd2);
      idle_cycle();
      check("H panel 0 is free for odd-K refill",
            (panel_state[0] == 3'd0) && (panel_state[2] == 3'd0) &&
            !a_rdy[0] && !b_rdy[0]);
      epA = int'(a_epoch[0]) + 1;
      epB = int'(b_epoch[0]) + 1;
      ap0 = a_pairs;
      bp0 = b_pairs;
      for (int unsigned op = 0; op < 2; op++) begin
        for (int unsigned st = 0; st < 3; st++) begin
          d = '0;
          for (int unsigned w = 0; w < 8; w++)
            d[w*8 +: 8] = word_of(1'(op), 1'b0, st, w)[7:0];
          send_beat(PANEL_BASE + (op ? 32'h1800 : 32'h1000) + st*8,
                    d, (st == 2));
        end
      end
      repeat (10) @(negedge clk);
      check("H odd-K panels commit with length three",
            (panel_state[0] == 3'd2) && (panel_state[2] == 3'd2) &&
            a_rdy[0] && b_rdy[0] && (a_len[0] == 4'd3) && (b_len[0] == 4'd3) &&
            (a_epoch[0] == 4'(epA)) && (b_epoch[0] == 4'(epB)));
      check("H both operand emitters used a paired write",
            (a_pairs > ap0) && (b_pairs > bp0));
      bad = 0;
      for (int unsigned st = 0; st < 3; st++) begin
        @(negedge clk);
        rd_panel = 1'b0;
        rd_epoch = 4'(epA);
        rd_step  = 3'(st);
        #0;
        for (int unsigned w = 0; w < 8; w++)
          if (!a_rvalid || (a_rdata[w] !== {24'd0, word_of(1'b0, 1'b0, st, w)[7:0]}))
            bad++;
        @(negedge clk);
        rd_panel = 1'b0;
        rd_epoch = 4'(epB);
        rd_step  = 3'(st);
        #0;
        for (int unsigned w = 0; w < 8; w++)
          if (!b_rvalid || (b_rdata[w] !== {24'd0, word_of(1'b1, 1'b0, st, w)[7:0]}))
            bad++;
      end
      check("H odd-K paired data exact on both operands", bad == 0);
      do_claim(1'b0);
      idle_cycle();
      do_release(1'b0, 4'(epA));
      idle_cycle();
      idle_cycle();
      check("H odd-K panel pair released to free",
            (panel_state[0] == 3'd0) && (panel_state[2] == 3'd0));
    end

    // ---------------------------------------------------------------- I: error cancels a pair
    // An error after two packed beats cancels the pending fill and its emitter; no commit is
    // counted, the panel stays FREE, and a clean packed refill afterwards succeeds.
    begin
      logic [63:0] d;
      int unsigned c0, ab0, epA;
      c0  = perf_commits;
      ab0 = perf_aborts;
      for (int unsigned st = 0; st < 2; st++) begin
        d = '0;
        for (int unsigned w = 0; w < 8; w++)
          d[w*8 +: 8] = word_of(1'b0, 1'b0, st, w)[7:0];
        send_beat(PANEL_BASE + 32'h1000 + st*8, d, 1'b0);
      end
      idle_cycle();
      check("I packed partial fill is in progress",
            (panel_state[0] == 3'd1) && !a_rdy[0]);
      send_beat(PANEL_BASE + 32'h1000 + 2*8, 64'h0, 1'b0, 1'b1, 1'b0);
      check("I error aborts the packed fill without a commit",
            (panel_state[0] == 3'd0) && !a_rdy[0] &&
            (perf_commits == c0) && (perf_aborts > ab0));
      send_beat(PANEL_BASE + 32'h1000 + 2*8, 64'h0, 1'b1, 1'b0, 1'b0);
      idle_cycle();
      epA = int'(a_epoch[0]) + 1;
      for (int unsigned st = 0; st < 2; st++) begin
        d = '0;
        for (int unsigned w = 0; w < 8; w++)
          d[w*8 +: 8] = word_of(1'b0, 1'b0, st, w)[7:0];
        send_beat(PANEL_BASE + 32'h1000 + st*8, d, (st == 1));
      end
      repeat (8) @(negedge clk);
      check("I clean packed refill after error commits",
            (panel_state[0] == 3'd2) && a_rdy[0] && (a_len[0] == 4'd2) &&
            (a_epoch[0] == 4'(epA)) && (perf_commits == c0 + 1));
    end

    check("paired lane protocol always respects lane0/adjacency", pair_proto_err == 0);

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_mx_feed: %0d errors", errors);
    $finish;
  end

endmodule
