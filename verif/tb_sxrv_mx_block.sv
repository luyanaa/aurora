// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The matrix block, checked against a matmul computed in the bench.
//
// What this covers that the FEDP bench cannot. `tb_sxrv_mx_pe` proves one dot product; this
// proves the things the block adds around it:
//
//   * the *order* of the pass - load the tile, run k steps, store the tile - which is where an
//     off-by-one lives (the tile read is registered, so the load requests one row ahead);
//   * that the operand feed is indexed by `step_o`, i.e. that A's column for step s and B's row
//     for step s meet at the right element of the accumulator;
//   * that a second pass accumulates into what the first left, so `C += A . B` is a read-modify
//     -write of the tile and not an overwrite;
//   * that a tail suppresses the write of the rows and columns past it while still computing
//     them, which is what "tail undisturbed" means without a mask register;
//   * that the operand handshake stalls rather than dropping a beat: A and B arrive on
//     independent valid/ready pairs, one of them can be late by any number of cycles, and the k
//     cursor does not move until both are present;
//   * that two PE-local slots let a resident pass continue a committed accumulator in exactly k
//     cycles: the first k-step reads C from the committed slot and writes the other, later
//     steps feed back from the working slot, and non-participating tail elements are copied
//     from the committed slot on that first write (reports/16 section 16.19.2);
//   * that a spill writes a committed slot home with no arithmetic and no completion, that a
//     zeroed acquire clears the destination and skips the load, and that an idle caller can read
//     either the banked tile or a shadow slot with the same one-cycle registered latency.
//
// The golden model is a plonking integer matmul in the bench: the integer format is exact, so
// any mismatch is the block's and not the model's. The floating-point formats are checked
// against exact integer arithmetic in the FEDP bench, where a rounding can be reasoned about;
// repeating that here would test the same module twice.
//
// Shape: 4 x 4 accumulator, k = 3 words, int8 (4 elements per word). That is 4 x 4 x 3 x 4 =
// 192 products a pass, and a loading/storing pass costs RM + k + RM = 11 cycles while a resident
// pass costs k = 3 - the numbers the block's header says out loud, measured here rather than
// quoted.

`timescale 1ns/1ps

module tb_sxrv_mx_block;

  import sxrv_mx_pkg::*;

  localparam int unsigned RM = 4;
  localparam int unsigned RN = 4;
  localparam int unsigned EPW = 4;
  localparam int unsigned KM = 3;      // k words a pass
  localparam int unsigned TILES = 8;

  logic               clk;
  logic               rst_n;
  logic               start;
  sxrv_mx_pkg::mx_fmt_e fmt;
  logic [3:0]         k_words;
  logic [2:0]         m_tail;          // $clog2(RM+1) = 3
  logic [2:0]         n_tail;
  logic               busy;
  logic               done;
  logic [3:0]         step;
  logic [RM-1:0][31:0] a_words;
  logic [RN-1:0][31:0] b_words;
  // The operand handshake, one pair per operand, and the residency control.
  logic               a_valid, b_valid;
  logic               a_en, b_en;          // the bench's own stall lever
  logic               a_ready, b_ready;
  logic [3:0]         a_tag, b_tag;
  logic               load, store, zero;
  logic [2:0]         acc_id;
  // Two-slot controls: where the base comes from, where the working version goes, and the
  // eviction write-back that has no arithmetic at all.
  logic               base_shadow;
  logic               src_slot, dst_slot;
  logic               preserve_base;
  logic               base_saved;
  logic               spill;
  // The commit grant and the park it leaves behind, controllable here because they are the two
  // things a squashed pass turns on.
  logic               flush, commit, commit_wait;
  // accumulator pool ports
  logic               acc_wr_en;
  logic [2:0]         acc_wr_id;
  logic [1:0]         acc_wr_row;
  logic [RN-1:0][31:0] acc_wr_data;
  logic               acc_rd_en;
  logic [2:0]         acc_rd_id;
  logic               acc_rd_sel;
  logic [1:0]         acc_rd_idx;
  logic               tile_rd_en;
  logic               tile_rd_sel;
  logic [1:0]         tile_rd_idx;
  logic [2:0]         tile_rd_id;
  logic               tile_rd_shadow;
  logic               tile_rd_slot;
  logic               br_wr_en, br_wr_sram;
  logic [2:0]         br_wr_id;
  logic               br_wr_slot;
  logic [1:0]         br_wr_row;
  logic [RN-1:0][31:0] br_wr_data;
  logic [RN-1:0][31:0] acc_row;
  logic [RM-1:0][31:0] acc_col;
  logic [RM-1:0][31:0] shadow_rd_data;
  logic [RM-1:0][RN-1:0][31:0] tile;
  logic [31:0]        perf_cycles;
  logic [31:0]        perf_fedp_active;
  logic [31:0]        perf_operand_stall;
  logic [31:0]        perf_retire_wait;

  sxrv_mx_block #(
      .RM (RM),
      .RN (RN),
      .EPW(EPW)
  ) i_dut (
      .clk_i        (clk),
      .rst_ni       (rst_n),
      .flush_i      (flush),
      .start_i      (start),
      .fmt_i        (fmt),
      .k_i          (k_words),
      .m_tail_i     (m_tail),
      .n_tail_i     (n_tail),
      .busy_o       (busy),
      .done_o       (done),
      .commit_i     (commit),
      .commit_wait_o(commit_wait),
      .load_i       (load),
      .store_i      (store),
      .home_id_i    (acc_id),
      .zero_i       (zero),
      .base_zero_i  (1'b0),
      .base_shadow_i(base_shadow),
      .src_slot_i   (src_slot),
      .dst_slot_i   (dst_slot),
      .preserve_base_i(preserve_base),
      .base_saved_o (base_saved),
      .spill_i      (spill),
      .recall_i     (1'b0),
      .recall_done_o(),
      .step_o       (step),
      .a_valid_i    (a_valid),
      .a_ready_o    (a_ready),
      .a_data_i     (a_words),
      .a_tag_i      (a_tag),
      .b_valid_i    (b_valid),
      .b_ready_o    (b_ready),
      .b_data_i     (b_words),
      .b_tag_i      (b_tag),
      .acc_wr_en_o  (acc_wr_en),
      .acc_wr_id_o  (acc_wr_id),
      .acc_wr_row_o (acc_wr_row),
      .acc_wr_data_o(acc_wr_data),
      .acc_rd_en_o  (acc_rd_en),
      .acc_rd_id_o  (acc_rd_id),
      .acc_rd_sel_o (acc_rd_sel),
      .acc_rd_idx_o (acc_rd_idx),
      .acc_row_i    (acc_row),
      .acc_col_i    (acc_col),
      .tile_rd_en_i (tile_rd_en),
      .tile_rd_sel_i(tile_rd_sel),
      .tile_rd_idx_i(tile_rd_idx),
      .tile_rd_id_i (tile_rd_id),
      .tile_rd_shadow_i(tile_rd_shadow),
      .tile_rd_slot_i(tile_rd_slot),
      .br_wr_en_i   (br_wr_en),
      .br_wr_sram_i (br_wr_sram),
      .br_wr_slot_i (br_wr_slot),
      .br_wr_id_i   (br_wr_id),
      .br_wr_row_i  (br_wr_row),
      .br_wr_data_i (br_wr_data),
      .shadow_rd_data_o(shadow_rd_data),
      .tile_o       (tile),
      .perf_cycles_o(perf_cycles),
      .perf_fedp_active_o(perf_fedp_active),
      .perf_operand_stall_o(perf_operand_stall),
      .perf_retire_wait_o(perf_retire_wait)
  );

  sxrv_mx_acc_pool #(
      .N    (4),
      .DW   (32),
      .TILES(TILES)
  ) i_acc (
      .clk_i    (clk),
      .rst_ni   (rst_n),
      .wr_en_i  (acc_wr_en),
      .wr_id_i  (acc_wr_id),
      .wr_row_i (acc_wr_row),
      .wr_data_i(acc_wr_data),
      .rd_en_i  (acc_rd_en),
      .rd_id_i  (acc_rd_id),
      .rd_sel_i (acc_rd_sel),
      .rd_idx_i (acc_rd_idx),
      .rd_data_o(acc_row),
      .rd_bank_o()
  );

  // acc_col is only used by the `.v` path, which this bench does not drive; the tile is square
  // so the same read data is what a column read would see.
  assign acc_col = acc_row;

  int unsigned checks;
  int unsigned errors;
  // Loop guards and measurements for the commit-gate group: `guard` bounds a wait for the park,
  // `parked`/`cycles` count what the park and the drain cost.
  int unsigned    guard;
  int unsigned    parked;
  int unsigned    store_cycles;   // cycles the drain after a grant took
  int             cyc0, cyc1;
  // Evidence that a cold preserve copy completed exactly once, and that a killed store never
  // produced a completion pulse even while it finished materializing its rows.
  int unsigned    base_saved_pulses;
  int unsigned    done_pulses;
  int unsigned    bs0, dn0;
  // Baseline and monitor for the observation counters.
  int unsigned    fedp0, stall0, wait0;
  int unsigned    gate_cycles_mon, gate_cycles0;

  always @(posedge clk) begin
    if (!rst_n) begin
      base_saved_pulses <= 0;
      done_pulses       <= 0;
      gate_cycles_mon   <= 0;
    end else begin
      if (base_saved) base_saved_pulses <= base_saved_pulses + 1;
      if (done)       done_pulses       <= done_pulses + 1;
      if (commit_wait) gate_cycles_mon  <= gate_cycles_mon + 1;
    end
  end

  task automatic check_bit(input string what, input logic got, input logic want);
    checks = checks + 1;
    if (got === want) begin
      $display("PASS %s", what);
    end else begin
      errors = errors + 1;
      $display("FAIL %s: got %b want %b", what, got, want);
    end
  endtask

  task automatic check_int(input string what, input int got, input int want);
    checks = checks + 1;
    if (got === want) begin
      $display("PASS %s", what);
    end else begin
      errors = errors + 1;
      $display("FAIL %s: got %0d want %0d", what, got, want);
    end
  endtask

  // ------------------------------------------------------------------ the operands
  // A[r][s] and B[s][c] as signed bytes, packed four to a word. The bench drives them from
  // `step_o`, which is the contract: the block says which k-step it is on and the caller holds
  // the data there.
  int signed a_mat [RM][KM];
  int signed b_mat [KM][RN];
  int signed c_mat [RM][RN];
  int signed c_prev [RM][RN];
  int signed c_sram [RM][RN];
  int signed got    [RM][RN];

  function automatic logic [31:0] pack4(input int signed v0, input int signed v1,
                                        input int signed v2, input int signed v3);
    return {8'(v3), 8'(v2), 8'(v1), 8'(v0)};
  endfunction

  always_comb begin
    a_words = '0;
    b_words = '0;
    for (int unsigned r = 0; r < RM; r++)
      a_words[r] = pack4(a_mat[r][step[1:0]], 0, 0, 0);
    for (int unsigned c = 0; c < RN; c++)
      b_words[c] = pack4(b_mat[step[1:0]][c], 0, 0, 0);
  end

  // The beats are offered with the step the block is on (`step_o`), which is the contract a feed
  // has to meet; `a_en`/`b_en` let the bench withhold one of them and watch the k cursor wait.
  assign a_valid = a_en;
  assign b_valid = b_en;
  assign a_tag   = step;
  assign b_tag   = step;

  // A free-running clock, so that everything below can wait on an edge instead of driving
  // one: a bench that drives its own clock and also waits on edges deadlocks the moment the two
  // disagree, and the simulator reports it as the event queue emptying, not as an error.
  always #1 clk = ~clk;

  task automatic tick;
    @(negedge clk);
  endtask

  // Add one full product to the golden accumulator, optionally over a tail window.
  task automatic add_product(input int unsigned rows, input int unsigned cols,
                             input int unsigned kmax);
    for (int unsigned r = 0; r < rows; r++)
      for (int unsigned c = 0; c < cols; c++)
        for (int unsigned s = 0; s < kmax; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
  endtask

  task automatic copy_prev_from_c;
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        c_prev[r][c] = c_mat[r][c];
  endtask

  task automatic copy_sram_from_c;
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        c_sram[r][c] = c_mat[r][c];
  endtask

  task automatic clear_c;
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        c_mat[r][c] = 0;
  endtask

  // One pass, waited out. `ld`/`st` are the residency control; `z` is the zeroed acquire; `id` is
  // the accumulator; `bshadow`/`src`/`dst` are the two-slot controls. A resident pass with its
  // base already in a shadow skips the load stage, so the expected cycle count is k plus a store
  // if one was asked for.
  task automatic run_pass_mode(input int unsigned k, input logic ld, input logic st,
                               input logic z = 1'b0, input logic [2:0] id = 3'd0,
                               input logic bshadow = 1'b0,
                               input logic src = 1'b0, input logic dst = 1'b0,
                               input logic preserve = 1'b0);
    int unsigned cycles;
    int unsigned want;
    cycles = 0;
    want   = (preserve ? RM : (bshadow ? 0 : ((ld && !z) ? RM : 0))) + k + (st ? RM : 0);
    @(negedge clk);
    k_words = 4'(k);
    load    = ld;
    store   = st;
    zero    = z;
    acc_id  = id;
    base_shadow = bshadow;
    src_slot    = src;
    dst_slot    = dst;
    preserve_base = preserve;
    spill       = 1'b0;
    start   = 1'b1;
    @(negedge clk);
    start = 1'b0;
    while (!done && cycles < 400) begin
      @(negedge clk);
      cycles = cycles + 1;
    end
    check_int("done arrived", int'(done), 1);
    check_int($sformatf("pass length load=%0d store=%0d shadow=%0d", ld, st, bshadow),
              int'(cycles), int'(want));
  endtask

  task automatic run_pass(input int unsigned k);
    run_pass_mode(k, 1'b1, 1'b1);
  endtask

  // The eviction write-back: no arithmetic, no completion pulse, one row per cycle for RM cycles.
  task automatic run_spill(input logic [2:0] id, input logic src);
    int unsigned cycles;
    cycles = 0;
    @(negedge clk);
    spill       = 1'b1;
    base_shadow = 1'b0;
    src_slot    = src;
    dst_slot    = 1'b0;
    load        = 1'b0;
    store       = 1'b0;
    zero        = 1'b0;
    acc_id      = id;
    k_words     = 4'd1;
    start       = 1'b1;
    @(negedge clk);
    start = 1'b0;
    spill = 1'b0;
    check_bit("spill: the block is busy while it drains", busy, 1'b1);
    while (busy && cycles < 100) begin
      check_bit("spill: emits no completion", done, 1'b0);
      @(negedge clk);
      cycles = cycles + 1;
    end
    check_int("spill: the write-back takes RM cycles", int'(cycles), RM);
    check_bit("spill: done stays low after the write-back", done, 1'b0);
  endtask

  // Read the banked tile through the block's idle pass-through, which is the `.h` path a real
  // consumer uses: the block owns the tile port while it is busy and hands it to the caller when
  // it is not. One owner at a time, no force, and the bench exercises the same arbitration the
  // hardware has.
  task automatic read_tile_acc(input logic [2:0] id);
    for (int unsigned r = 0; r < RM; r++) begin
      @(negedge clk);
      tile_rd_sel    = 1'b0;
      tile_rd_idx    = 2'(r);
      tile_rd_id     = id;
      tile_rd_shadow = 1'b0;
      tile_rd_en     = 1'b1;
      @(negedge clk);
      tile_rd_en  = 1'b0;
      for (int unsigned c = 0; c < RN; c++)
        got[r][c] = int'($signed(acc_row[c]));
    end
  endtask

  task automatic read_tile;
    read_tile_acc(3'd0);
  endtask

  // Read a shadow slot (row by row) through the same idle readback port. The block registers the
  // shadow read on the same edge as the banked tile's read, so the caller sees one-cycle latency
  // on both paths.
  task automatic read_shadow(input logic slot);
    for (int unsigned r = 0; r < RM; r++) begin
      @(negedge clk);
      tile_rd_sel    = 1'b0;
      tile_rd_idx    = 2'(r);
      tile_rd_shadow = 1'b1;
      tile_rd_slot   = slot;
      tile_rd_en     = 1'b1;
      @(negedge clk);
      tile_rd_en     = 1'b0;
      tile_rd_shadow = 1'b0;
      for (int unsigned c = 0; c < RN; c++)
        got[r][c] = int'($signed(shadow_rd_data[c]));
    end
  endtask

  task automatic expect_c(input string tag);
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        check_int($sformatf("%s r%0d c%0d", tag, r, c), got[r][c], c_mat[r][c]);
  endtask

  task automatic expect_prev(input string tag);
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        check_int($sformatf("%s r%0d c%0d", tag, r, c), got[r][c], c_prev[r][c]);
  endtask

  task automatic expect_sram(input string tag);
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        check_int($sformatf("%s r%0d c%0d", tag, r, c), got[r][c], c_sram[r][c]);
  endtask

  initial begin
    checks = 0;
    errors = 0;
    clk = 1'b0;
    rst_n = 1'b0;
    start = 1'b0;
    tile_rd_en = 1'b0;
    tile_rd_sel = 1'b0;
    tile_rd_idx = 2'd0;
    tile_rd_id = 3'd0;
    tile_rd_shadow = 1'b0;
    tile_rd_slot = 1'b0;
    br_wr_en   = 1'b0;
    br_wr_sram = 1'b0;
    br_wr_slot = 1'b0;
    br_wr_id   = 3'd0;
    br_wr_row  = 2'd0;
    br_wr_data = '0;
    flush  = 1'b0;
    commit = 1'b1;
    fmt = MXF_INT8;
    k_words = 4'd1;
    m_tail = '0;
    n_tail = '0;
    a_en = 1'b1;
    b_en = 1'b1;
    load = 1'b1;
    store = 1'b1;
    zero = 1'b0;
    acc_id = 3'd0;
    base_shadow = 1'b0;
    src_slot = 1'b0;
    dst_slot = 1'b0;
    preserve_base = 1'b0;
    spill = 1'b0;
    a_words = '0;
    b_words = '0;
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++) begin
        c_mat[r][c]  = 0;
        c_prev[r][c] = 0;
        got[r][c]    = 0;
      end
    tick();
    rst_n = 1'b1;
    tick();

    // ---- the operands: a small signed matrix pair with no zero rows or columns, so a
    //      transposed or shifted product cannot pass by accident.
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned s = 0; s < KM; s++)
        a_mat[r][s] = int'(r) - int'(s) + 1;         // 1, 0, -1 / 2, 1, 0 / ...
    for (int unsigned s = 0; s < KM; s++)
      for (int unsigned c = 0; c < RN; c++)
        b_mat[s][c] = int'(c) * 2 - int'(s);         // 0,2,4,6 / -1,1,3,5 / ...

    // ---- pass 1: C = 0 + A . B, all rows and columns. The pool resets to zero, so a normal
    //      load/store pass exercises the load path from SRAM and the store path back to it.
    clear_c();
    copy_prev_from_c();
    fedp0  = int'(perf_fedp_active);
    stall0 = int'(perf_operand_stall);
    run_pass(KM);
    check_int("pass1 FEDP-active counter counts the k steps",
              int'(perf_fedp_active) - int'(fedp0), KM);
    check_int("pass1 unblocked operands never count an operand stall",
              int'(perf_operand_stall) - int'(stall0), 0);
    add_product(RM, RN, KM);
    read_tile();
    expect_c("pass1");

    // ---- pass 2: the same product again, so C is accumulated and not overwritten
    run_pass(KM);
    add_product(RM, RN, KM);
    read_tile();
    expect_c("pass2");

    // ---- a short k: only the first word of the operands
    run_pass(1);
    add_product(RM, RN, 1);
    read_tile();
    expect_c("k=1");

    // ---- a tail: rows 2 and 3, columns 2 and 3 must keep what they had
    m_tail = 3'd2;
    n_tail = 3'd2;
    run_pass(KM);
    add_product(2, 2, KM);
    read_tile();
    expect_c("tail");
    m_tail = '0;
    n_tail = '0;

    // ---- backpressure: withhold one operand and watch the k cursor wait instead of the beat
    //      being dropped. B is late by three cycles on the second step; the pass must take
    //      exactly three cycles longer and produce exactly the same tile.
    @(negedge clk);
    k_words = 4'(KM);
    base_shadow = 1'b0;
    src_slot    = 1'b0;
    dst_slot    = 1'b0;
    spill       = 1'b0;
    load        = 1'b1;
    store       = 1'b1;
    zero        = 1'b0;
    acc_id      = 3'd0;
    start   = 1'b1;
    fedp0   = int'(perf_fedp_active);
    stall0  = int'(perf_operand_stall);
    @(negedge clk);
    start = 1'b0;
    // let the load run out and the first step fire normally
    wait (step == 4'd1);
    @(negedge clk);
    b_en = 1'b0;
    repeat (3) begin
      @(negedge clk);
      check_int("B late: the k cursor does not advance without its beat", int'(step), 1);
      // A arrived first and was parked, so it is no longer asked for; B is still wanted, and a
      // ready that stayed low because valid is low would be the AXI violation this checks for.
      check_bit("B late: A has been parked and is not asked for again", a_ready, 1'b0);
      check_bit("B late: B is still wanted", b_ready, 1'b1);
    end
    b_en = 1'b1;
    while (!done) @(negedge clk);
    check_int("backpressure FEDP-active counts the k steps",
              int'(perf_fedp_active) - int'(fedp0), KM);
    check_int("backpressure counts the three withheld operand cycles",
              int'(perf_operand_stall) - int'(stall0), 3);
    add_product(RM, RN, KM);
    read_tile();
    expect_c("backpressure");
    a_en = 1'b1;
    b_en = 1'b1;

    // ---- residency with two slots: an acquire loads the committed tile into slot 0, two
    //      resident K-blocks alternate slots at exactly k cycles each and never touch the banked
    //      tile, and the drain writes the final working slot home. The base is read directly
    //      from the committed slot on the first step - no copy stage is paid.
    copy_prev_from_c();                         // the SRAM home stays stale through the resident run
    copy_sram_from_c();
    run_pass_mode(KM, 1'b1, 1'b0, 1'b0, 3'd0, 1'b0, 1'b0, 1'b0);   // acquire -> slot 0
    add_product(RM, RN, KM);
    read_shadow(1'b0);
    expect_c("residency: acquire wrote slot 0");
    read_tile();
    expect_prev("residency: the SRAM home is stale after the acquire");

    copy_prev_from_c();                         // slot 0's committed contents
    run_pass_mode(KM, 1'b0, 1'b0, 1'b0, 3'd0, 1'b1, 1'b0, 1'b1);   // K-block: slot 0 -> slot 1
    add_product(RM, RN, KM);
    read_shadow(1'b1);
    expect_c("residency: first K-block in slot 1");
    read_shadow(1'b0);
    expect_prev("residency: the younger pass left slot 0 untouched");

    copy_prev_from_c();                         // slot 1's committed contents
    run_pass_mode(KM, 1'b0, 1'b0, 1'b0, 3'd0, 1'b1, 1'b1, 1'b0);   // K-block: slot 1 -> slot 0
    add_product(RM, RN, KM);
    read_shadow(1'b0);
    expect_c("residency: second K-block in slot 0");
    read_shadow(1'b1);
    expect_prev("residency: the younger pass left slot 1 untouched");

    // The banked tile is stale: none of the three resident passes stored, so SRAM still holds
    // what it had before the acquire.
    read_tile();
    expect_sram("residency (stale SRAM home)");
    run_pass_mode(KM, 1'b0, 1'b1, 1'b0, 3'd0, 1'b1, 1'b0, 1'b1);   // drain: slot 0 -> slot 1 -> SRAM
    add_product(RM, RN, KM);
    read_tile();
    expect_c("residency (drained)");

    // ---- shadow column readback on the same registered port: the working slot of the drain
    //      holds the result, and a column read returns its rows.
    @(negedge clk);
    tile_rd_shadow = 1'b1;
    tile_rd_slot   = 1'b1;
    tile_rd_sel    = 1'b1;
    tile_rd_idx    = 2'd1;
    tile_rd_en     = 1'b1;
    @(negedge clk);
    tile_rd_en     = 1'b0;
    tile_rd_shadow = 1'b0;
    tile_rd_sel    = 1'b0;
    for (int unsigned r = 0; r < RM; r++)
      check_int($sformatf("shadow column read r%0d", r),
                int'($signed(shadow_rd_data[r])), c_mat[r][1]);

    // ---- the zeroed acquire: C = A.B with no tile read at all.
    //      The saving is the load stage (RM cycles), and the check that matters is the cycle count
    //      in `run_pass_mode` - if the block quietly read the tile, the mode would still produce the
    //      right numbers on a zero tile and the *only* evidence would be the cost. The arithmetic is
    //      checked too, because a clear that forgot to happen would show up as the previous pass's
    //      products surviving.
    clear_c();
    add_product(RM, RN, KM);
    run_pass_mode(KM, 1'b1, 1'b1, 1'b1, 3'd0, 1'b0, 1'b0, 1'b0);   // acquire zeroed, one-shot
    read_shadow(1'b0);
    expect_c("zeroed acquire: working slot");
    read_tile();
    expect_c("zeroed acquire: stored tile");
    // The tile is *architectural* here, so a second zeroed acquire must overwrite it: this is the
    // difference between zeroing and loading, and the second one would be invisible without it.
    // Accumulator 1 is first filled with two products, then zeroed - a clear that did not happen
    // would leave three. Reading id 1 also proves the pool routing.
    copy_prev_from_c();
    clear_c();
    add_product(RM, RN, KM);
    run_pass_mode(KM, 1'b1, 1'b1, 1'b0, 3'd1, 1'b0, 1'b0, 1'b0);
    add_product(RM, RN, KM);
    run_pass_mode(KM, 1'b1, 1'b1, 1'b0, 3'd1, 1'b0, 1'b0, 1'b0);
    read_tile_acc(3'd1);
    expect_c("accumulator 1 after two normal passes");
    clear_c();
    add_product(RM, RN, KM);
    run_pass_mode(KM, 1'b1, 1'b1, 1'b1, 3'd1, 1'b0, 1'b0, 1'b0);   // zeroed acquire into acc 1
    read_tile_acc(3'd1);
    expect_c("a zeroed acquire into acc 1 also overwrites");
    // Accumulator 0 was not touched by accumulator 1's passes; restore the model to its zeroed
    // result and check it through the pool's id 0 read.
    clear_c();
    add_product(RM, RN, KM);
    read_tile_acc(3'd0);
    expect_c("accumulator 0 survives accumulator 1's passes");

    // ---- the commit gate: a drain may not start until it is granted.
    //      Four things have to hold, and each of them fails for a different wrong design:
    //      nothing is written while parked, the pass stays busy (so a dispatch cannot overwrite
    //      the working slot), the arithmetic it already did survives the wait, and the wait costs
    //      exactly the drain that follows rather than being paid by every pass.
    copy_prev_from_c();
    commit = 1'b0;
    wait0         = int'(perf_retire_wait);
    gate_cycles0  = int'(gate_cycles_mon);
    @(negedge clk);
    k_words = 4'(KM);
    load    = 1'b1;
    store   = 1'b1;
    zero    = 1'b0;
    acc_id  = 3'd0;
    base_shadow = 1'b0;
    src_slot    = 1'b0;
    dst_slot    = 1'b0;
    spill       = 1'b0;
    m_tail      = '0;
    n_tail      = '0;
    start   = 1'b1;
    @(negedge clk);
    start = 1'b0;
    // The pass runs its load and its k steps with no grant at all: the gate is on the store and
    // not on the arithmetic, which is the difference between a unit that waits and a unit that
    // could have been doing something.
    parked = 0;
    guard  = 0;
    while (!commit_wait && (guard < 200)) begin
      @(negedge clk);
      guard = guard + 1;
    end
    check_bit("gate: the pass reaches the park with no grant", commit_wait, 1'b1);
    check_bit("gate: a parked pass is still busy", busy, 1'b1);
    check_bit("gate: a parked pass reports no completion", done, 1'b0);
    // Park for a while and watch the only thing that matters: not one row moves. The check is on
    // the write strobe every cycle rather than on the tile at the end, because a design that
    // wrote a row and then wrote the old value back would end up with the right tile and a
    // second write to architectural state.
    for (int unsigned i = 0; i < 6; i++) begin
      @(negedge clk);
      if (acc_wr_en) parked = parked + 1;
      check_bit("gate: no row is written while parked", acc_wr_en, 1'b0);
    end
    check_int("gate: six parked cycles, six refused writes", int'(parked), 0);
    add_product(RM, RN, KM);
    // Grant it. The drain that follows is RM cycles plus the one edge the permission is sampled on,
    // which is what a granted-at-the-last-moment store has to cost - the wait is added, the row
    // writes themselves are not slowed down.
    store_cycles = 0;
    commit = 1'b1;
    while (!done && store_cycles < 200) begin
      @(negedge clk);
      store_cycles = store_cycles + 1;
    end
    check_int("gate: the drain after a late grant is RM + 1 cycles", int'(store_cycles), RM + 1);
    read_tile();
    expect_c("gate: the pass that waited stored its own products");
    check_bit("gate: the park is reported as it ends", commit_wait, 1'b0);
    check_int("gate: retire-wait counter matches the parked cycles",
              int'(perf_retire_wait) - int'(wait0),
              int'(gate_cycles_mon) - int'(gate_cycles0));
    check_bit("gate: the late grant really was a wait", (perf_retire_wait > wait0), 1'b1);

    // A pass that is granted *while it computes* must not park at all. This is the common case -
    // a lone `vmmacc` is the head of the queue the cycle it is accepted - and the check is the
    // cycle count, because a park of one cycle per pass would be invisible in the tile and only
    // visible in the total.
    commit = 1'b1;
    cyc0 = int'(perf_cycles);
    wait0 = int'(perf_retire_wait);
    fedp0 = int'(perf_fedp_active);
    run_pass_mode(KM, 1'b1, 1'b1);
    cyc1 = int'(perf_cycles);
    check_int("gate: an early grant costs no parked cycle", cyc1 - cyc0, RM + KM + RM);
    check_int("gate: an early grant leaves the retire-wait counter unchanged",
              int'(perf_retire_wait) - int'(wait0), 0);
    check_int("gate: an early-granted pass fires exactly k FEDP steps",
              int'(perf_fedp_active) - int'(fedp0), KM);
    add_product(RM, RN, KM);
    read_tile();
    expect_c("gate: the pass granted early");

    // ---- and the one case the park exists for: a kill while parked must drop the pass whole.
    //      The tile keeps the value it had, no completion is reported because the entry it would
    //      complete is gone, and a late grant cannot start a store of the abandoned arithmetic.
    //      The committed version in SRAM is untouched, which is the invariant the two slots exist
    //      to keep.
    copy_prev_from_c();
    commit = 1'b0;
    @(negedge clk);
    base_shadow = 1'b0;
    src_slot    = 1'b0;
    dst_slot    = 1'b0;
    spill       = 1'b0;
    load        = 1'b1;
    store       = 1'b1;
    zero        = 1'b0;
    acc_id      = 3'd0;
    start   = 1'b1;
    @(negedge clk);
    start = 1'b0;
    guard = 0;
    while (!commit_wait && (guard < 200)) begin
      @(negedge clk);
      guard = guard + 1;
    end
    check_bit("gate: parked again for the kill", commit_wait, 1'b1);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    check_bit("a kill while parked reports no completion", done, 1'b0);
    check_bit("a kill while parked leaves the block idle", busy, 1'b0);
    check_bit("a kill while parked clears the park", commit_wait, 1'b0);
    // Grant it afterwards anyway: a late grant for a pass that no longer exists must not start a
    // store of whatever happens to be in the working slot. This is the (idx, xid) question at the
    // block level - the block sees one grant wire, so the *unit* is what refuses a grant for
    // another instruction, and this checks the block cannot be talked into storing after a kill
    // either.
    commit = 1'b1;
    repeat (RM + 4) @(negedge clk);
    check_bit("a late grant after the kill does not complete the pass", done, 1'b0);
    read_tile();
    expect_prev("a killed parked pass wrote nothing");
    check_bit("the block takes a new pass after a killed park", busy, 1'b0);

    // ---- tail copy on the first step of a resident pass: the destination slot is first poisoned
    //      with a known different value; a resident pass with a 2 x 2 tail into that slot must
    //      copy the non-participating elements from its base slot on the first write rather than
    //      leaving the poison behind. The base slot itself must stay unchanged.
    run_pass_mode(KM, 1'b1, 1'b0, 1'b0, 3'd0, 1'b0, 1'b0, 1'b0);   // acquire base into slot 0
    add_product(RM, RN, KM);
    read_shadow(1'b0);
    expect_c("tail copy: base acquired into slot 0");
    copy_prev_from_c();                         // slot 0's contents, to be left untouched
    // Poison slot 1 with a zeroed acquire (no store): slot 1 = A . B, a full tile of products.
    run_pass_mode(KM, 1'b1, 1'b0, 1'b1, 3'd0, 1'b0, 1'b0, 1'b1);
    read_shadow(1'b1);
    check_int("tail copy: destination slot was poisoned", got[1][1], 5);
    // Resident pass with a tail: slot 0 is the base, slot 1 is the destination.
    m_tail = 3'd2;
    n_tail = 3'd2;
    add_product(2, 2, KM);
    run_pass_mode(KM, 1'b0, 1'b0, 1'b0, 3'd0, 1'b1, 1'b0, 1'b1);
    read_shadow(1'b1);
    expect_c("tail copy: non-participating elements come from the base slot");
    read_shadow(1'b0);
    expect_prev("tail copy: base slot untouched");

    // ---- spill: write slot 1 home with no arithmetic, no completion and no tail suppression.
    //      m_tail/n_tail are still 2, so a full-tile result proves the spill ignores them.
    run_spill(3'd0, 1'b1);
    read_tile();
    expect_c("spill: whole working slot written to its SRAM home");
    m_tail = '0;
    n_tail = '0;

    // ---- resident partial-tail store: a store publishes SRAM as the accumulator's home, so it
    //      must materialize every row, not only the rows inside the M tail. The old SRAM home is
    //      deliberately stale in rows 2 and 3 (the acquire that made the base added a product to
    //      them but did not drain); a tail store that only wrote rows < m_tail would leave those
    //      stale rows behind and silently lose architectural state.
    clear_c();
    run_pass_mode(KM, 1'b1, 1'b1, 1'b0, 3'd2, 1'b0, 1'b0, 1'b0);   // establish tile 2 in SRAM
    add_product(RM, RN, KM);
    read_tile_acc(3'd2);
    expect_c("tail-store setup full tile in SRAM");
    copy_sram_from_c();                          // the stale SRAM version
    run_pass_mode(KM, 1'b1, 1'b0, 1'b0, 3'd2, 1'b0, 1'b0, 1'b0);   // acquire into slot 0
    add_product(RM, RN, KM);
    read_tile_acc(3'd2);
    expect_sram("tail-store SRAM is stale after the acquire");
    check_bit("tail-store setup: stale rows really differ from the expected tail result",
              (c_sram[2][0] != c_mat[2][0]) || (c_sram[3][1] != c_mat[3][1]), 1'b1);
    m_tail = 3'd2;
    n_tail = 3'd2;
    run_pass_mode(KM, 1'b0, 1'b1, 1'b0, 3'd2, 1'b1, 1'b0, 1'b1);   // resident tail store slot0->slot1
    add_product(2, 2, KM);
    read_tile_acc(3'd2);
    expect_c("resident partial-tail store writes every row");
    m_tail = '0;
    n_tail = '0;

    // ---- cold-store preserve copy: the preserve slot receives the old SRAM tile before any
    //      arithmetic, the pass computes from that copy (so tail elements are carried from it),
    //      and the map is told exactly once when the copy is complete.
    clear_c();
    run_pass_mode(KM, 1'b1, 1'b1, 1'b0, 3'd5, 1'b0, 1'b0, 1'b0);   // tile 5 old committed value
    add_product(RM, RN, KM);
    read_tile_acc(3'd5);
    expect_c("preserve setup full tile in SRAM");
    copy_prev_from_c();                          // old committed value, to be copied to slot 1
    bs0 = base_saved_pulses;
    m_tail = 3'd2;
    n_tail = 3'd2;
    run_pass_mode(KM, 1'b1, 1'b1, 1'b0, 3'd5, 1'b0, 1'b1, 1'b0, 1'b1); // preserve copy slot1, dst slot0
    add_product(2, 2, KM);
    read_tile_acc(3'd5);
    expect_c("cold preserve computes from the copied base and forwards its tail");
    read_shadow(1'b1);
    expect_prev("cold preserve slot keeps the old SRAM base");
    check_int("cold preserve pulses base_saved exactly once", int'(base_saved_pulses - bs0), 1);
    check_bit("base_saved is a pulse, not a level", base_saved, 1'b0);

    // ... and a zeroed cold store still copies the old base for rollback, while computing from a
    // zeroed destination. Tail elements outside the window are therefore zero, not old base.
    copy_prev_from_c();                          // old committed value before this pass
    bs0 = base_saved_pulses;
    clear_c();
    add_product(2, 2, KM);
    run_pass_mode(KM, 1'b1, 1'b1, 1'b1, 3'd5, 1'b0, 1'b1, 1'b0, 1'b1); // zero + preserve
    read_tile_acc(3'd5);
    expect_c("zeroed cold preserve computes from zero");
    read_shadow(1'b1);
    expect_prev("zeroed cold preserve still saved the old base");
    check_int("zeroed cold preserve pulses base_saved once",
              int'(base_saved_pulses - bs0), 1);
    m_tail = '0;
    n_tail = '0;

    // ---- flush during S_COPY: the copy and everything after it are abandoned, no base_saved
    //      pulse is emitted, no completion is reported, and the SRAM home is untouched. The slot
    //      cursor is checked at row 1 so the flush lands mid-copy rather than on the start edge.
    clear_c();
    run_pass_mode(KM, 1'b1, 1'b1, 1'b0, 3'd6, 1'b0, 1'b0, 1'b0);
    add_product(RM, RN, KM);
    read_tile_acc(3'd6);
    expect_c("copy-flush setup full tile in SRAM");
    copy_prev_from_c();
    bs0 = base_saved_pulses;
    dn0 = done_pulses;
    @(negedge clk);
    k_words = 4'(KM);
    load = 1'b1;
    store = 1'b1;
    zero = 1'b0;
    acc_id = 3'd6;
    base_shadow = 1'b0;
    src_slot = 1'b1;
    dst_slot = 1'b0;
    preserve_base = 1'b1;
    spill = 1'b0;
    start = 1'b1;
    @(negedge clk);
    start = 1'b0;
    guard = 0;
    while (!((i_dut.state_q == 3'd5) && (i_dut.row_q == 2'd1)) && (guard < 40)) begin
      @(negedge clk);
      guard = guard + 1;
    end
    check_bit("copy-flush reached S_COPY row 1",
              (i_dut.state_q == 3'd5) && (i_dut.row_q == 2'd1), 1'b1);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    #0;
    check_bit("flush during S_COPY leaves the block idle", busy, 1'b0);
    check_int("flush during S_COPY emits no base_saved", int'(base_saved_pulses - bs0), 0);
    check_int("flush during S_COPY emits no completion", int'(done_pulses - dn0), 0);
    read_tile_acc(3'd6);
    expect_prev("flush during S_COPY leaves the SRAM home untouched");

    // ---- flush during S_STORE: a store that has started may not be recalled. Every row is still
    //      written even though the pass is killed, and the completion is suppressed because the
    //      instruction no longer exists; a late new pass can start once the drain ends.
    clear_c();
    run_pass_mode(KM, 1'b1, 1'b1, 1'b0, 3'd7, 1'b0, 1'b0, 1'b0);
    add_product(RM, RN, KM);
    read_tile_acc(3'd7);
    expect_c("store-flush setup full tile in SRAM");
    dn0 = done_pulses;
    add_product(RM, RN, KM);                    // expected result of the pass to be killed
    @(negedge clk);
    k_words = 4'(KM);
    load = 1'b1;
    store = 1'b1;
    zero = 1'b0;
    acc_id = 3'd7;
    base_shadow = 1'b0;
    src_slot = 1'b0;
    dst_slot = 1'b0;
    preserve_base = 1'b0;
    spill = 1'b0;
    start = 1'b1;
    @(negedge clk);
    start = 1'b0;
    guard = 0;
    while (!((i_dut.state_q == 3'd3) && (i_dut.row_q == 2'd1)) && (guard < 80)) begin
      @(negedge clk);
      guard = guard + 1;
    end
    check_bit("store-flush reached S_STORE row 1",
              (i_dut.state_q == 3'd3) && (i_dut.row_q == 2'd1), 1'b1);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    #0;
    guard = 0;
    while (busy && (guard < 80)) begin
      @(negedge clk);
      guard = guard + 1;
    end
    check_bit("a store flushed mid-drain still finishes and goes idle", busy, 1'b0);
    check_int("a store flushed mid-drain emits no completion", int'(done_pulses - dn0), 0);
    read_tile_acc(3'd7);
    expect_c("a store flushed mid-drain still writes every row");

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_mx_block: %0d failure(s)", errors);
    $finish;
  end

endmodule
