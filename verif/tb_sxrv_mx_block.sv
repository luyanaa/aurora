// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The matrix block, checked against a matmul computed in the bench.
//
// What this covers that the FEDP bench cannot. `tb_sxrv_mx_pe` proves one dot product; this
// proves the six things the block adds around it:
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
//   * that a resident accumulator does not move: an acquire (load, no store) plus two K-blocks
//     that neither load nor store leave the banked tile exactly as it was, and only the drain
//     writes it - which is the 9x that reports/16 section 16.8 is about.
//
// The golden model is a plonking integer matmul in the bench: the integer format is exact, so
// any mismatch is the block's and not the model's. The floating-point formats are checked
// against exact integer arithmetic in the FEDP bench, where a rounding can be reasoned about;
// repeating that here would test the same module twice.
//
// Shape: 4 x 4 accumulator, k = 3 words, int8 (4 elements per word). That is 4 x 4 x 3 x 4 =
// 192 products a pass, and the pass costs RM + k + RM = 11 cycles - the number the block's
// header says out loud, measured here rather than quoted.

`timescale 1ns/1ps

module tb_sxrv_mx_block;

  import sxrv_mx_pkg::*;

  localparam int unsigned RM = 4;
  localparam int unsigned RN = 4;
  localparam int unsigned EPW = 4;
  localparam int unsigned KM = 3;      // k words a pass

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
  logic               shadow_valid, dirty;
  // The commit grant and the park it leaves behind, controllable here because they are the two
  // things a squashed pass turns on.
  logic               flush, commit, commit_wait;
  // accumulator tile ports
  logic               acc_wr_en;
  logic [1:0]         acc_wr_row;
  logic [RN-1:0][31:0] acc_wr_data;
  logic               acc_rd_en;
  logic               acc_rd_sel;
  logic [1:0]         acc_rd_idx;
  logic               tile_rd_en;
  logic               tile_rd_sel;
  logic [1:0]         tile_rd_idx;
  logic [RN-1:0][31:0] acc_row;
  logic [RM-1:0][31:0] acc_col;
  logic [RM-1:0][RN-1:0][31:0] tile;
  logic [31:0]        perf_cycles;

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
      .acc_id_i     (acc_id),
      .zero_i       (zero),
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
      .acc_wr_row_o (acc_wr_row),
      .acc_wr_data_o(acc_wr_data),
      .acc_rd_en_o  (acc_rd_en),
      .acc_rd_sel_o (acc_rd_sel),
      .acc_rd_idx_o (acc_rd_idx),
      .acc_row_i    (acc_row),
      .acc_col_i    (acc_col),
      .tile_rd_en_i (tile_rd_en),
      .tile_rd_sel_i(tile_rd_sel),
      .tile_rd_idx_i(tile_rd_idx),
      .tile_rd_id_i (3'd0),
      .shadow_valid_o(shadow_valid),
      .dirty_o      (dirty),
      .tile_o       (tile),
      .perf_cycles_o(perf_cycles)
  );

  sxrv_mx_acc #(
      .N (4),
      .DW(32)
  ) i_acc (
      .clk_i     (clk),
      .rst_ni    (rst_n),
      .wr_en_i   (acc_wr_en),
      .wr_row_i  (acc_wr_row),
      .wr_data_i (acc_wr_data),
      .rd_en_i   (acc_rd_en),
      .rd_sel_i  (acc_rd_sel),
      .rd_idx_i  (acc_rd_idx),
      .rd_data_o (acc_row),
      .rd_bank_o ()
  );

  // acc_col is only used by the `.v` path, which this bench does not drive.
  assign acc_col = '0;

  int unsigned checks;
  int unsigned errors;
  // Loop guards and measurements for the commit-gate group: `guard` bounds a wait for the park,
  // `parked`/`cycles` count what the park and the drain cost.
  int unsigned    guard;
  int unsigned    parked;
  int unsigned    store_cycles;   // cycles the drain after a grant took
  int             cyc0, cyc1;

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

  // One pass, waited out, and the tile read back through the block's port. `ld`/`st` are the
  // residency control: which halves of RM + k + RM this pass actually pays for.
  // `zero` is driven 0 everywhere in this bench except the one group that exercises it, so the
  // mode is a second task rather than another argument every call site would have to pass.
  task automatic run_pass_mode(input int unsigned k, input logic ld, input logic st,
                               input logic z = 1'b0, input logic [2:0] id = 3'd0);
    int unsigned cycles;
    int unsigned want;
    cycles = 0;
    // A zeroed acquire costs no load at all: that is the whole point of the mode, so the expected
    // cycle count is the one place it would be caught if the block quietly read the tile anyway.
    want   = ((ld && !z) ? RM : 0) + k + (st ? RM : 0);
    @(negedge clk);
    k_words = 4'(k);
    load    = ld;
    store   = st;
    zero    = z;
    acc_id  = id;
    start   = 1'b1;
    @(negedge clk);
    start = 1'b0;
    while (!done && cycles < 400) begin
      @(negedge clk);
      cycles = cycles + 1;
    end
    check_int("done arrived", int'(done), 1);
    check_int($sformatf("pass length load=%0d store=%0d", ld, st), int'(cycles), int'(want));
  endtask

  task automatic run_pass(input int unsigned k);
    run_pass_mode(k, 1'b1, 1'b1);
  endtask

  // Read the tile back through the block's idle pass-through, which is the `.h` path a real
  // consumer uses: the block owns the tile port while it is busy and hands it to the caller when
  // it is not. One owner at a time, no force, and the bench exercises the same arbitration the
  // hardware has.
  task automatic read_tile;
    for (int unsigned r = 0; r < RM; r++) begin
      @(negedge clk);
      tile_rd_sel = 1'b0;
      tile_rd_idx = 2'(r);
      tile_rd_en  = 1'b1;
      @(negedge clk);
      tile_rd_en  = 1'b0;
      for (int unsigned c = 0; c < RN; c++)
        got[r][c] = int'($signed(acc_row[c]));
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
        check_int($sformatf("%s r%0d c%0d untouched by the resident passes", tag, r, c),
                  got[r][c], c_prev[r][c]);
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

    // ---- pass 1: C = 0 + A . B, all rows and columns
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++) begin
        c_mat[r][c]  = 0;
        c_prev[r][c] = 0;
        got[r][c]    = 0;
      end
    // The tile starts at zero, so no write-back is needed for a zero tile: the bench writes it
    // anyway, because a tile that happens to be zero is not the same as a tile that is loaded.
    for (int unsigned r = 0; r < RM; r++) begin
      @(negedge clk);
      force i_acc.wr_en_i = 1'b1;
      force i_acc.wr_row_i = 2'(r);
      force i_acc.wr_data_i = '0;
      @(negedge clk);
      release i_acc.wr_en_i;
      release i_acc.wr_row_i;
      release i_acc.wr_data_i;
    end
    run_pass(KM);
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    read_tile();
    expect_c("pass1");

    // ---- pass 2: the same product again, so C is accumulated and not overwritten
    run_pass(KM);
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    read_tile();
    expect_c("pass2");

    // ---- a short k: only the first word of the operands
    run_pass(1);
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        c_mat[r][c] = c_mat[r][c] + a_mat[r][0] * b_mat[0][c];
    read_tile();
    expect_c("k=1");

    // ---- a tail: rows 2 and 3, columns 2 and 3 must keep what they had
    m_tail = 3'd2;
    n_tail = 3'd2;
    run_pass(KM);
    for (int unsigned r = 0; r < 2; r++)
      for (int unsigned c = 0; c < 2; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    read_tile();
    expect_c("tail");
    m_tail = '0;
    n_tail = '0;

    // ---- backpressure: withhold one operand and watch the k cursor wait instead of the beat
    //      being dropped. B is late by three cycles on the second step; the pass must take
    //      exactly three cycles longer and produce exactly the same tile.
    @(negedge clk);
    k_words = 4'(KM);
    start   = 1'b1;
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
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    read_tile();
    expect_c("backpressure");
    a_en = 1'b1;
    b_en = 1'b1;

    // ---- residency: an acquire plus two K-blocks must not move the banked tile at all.
    //      This is the whole point of the four modes: the tile is the unit's state, and only a
    //      drain writes it.
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        c_prev[r][c] = c_mat[r][c];
    run_pass_mode(KM, 1'b1, 1'b0);            // acquire
    check_bit("residency: the shadow is valid after an acquire", shadow_valid, 1'b1);
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    run_pass_mode(KM, 1'b0, 1'b0);            // K-block
    check_bit("residency: two K-blocks leave the tile dirty", dirty, 1'b1);
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    run_pass_mode(KM, 1'b0, 1'b0);            // K-block
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    // The banked tile is stale: three passes of products have not touched it.
    read_tile();
    expect_prev("residency (stale)");
    run_pass_mode(KM, 1'b0, 1'b1);            // drain
    // Every mode computes, so the drain adds one more K-block and then writes the tile.
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    check_bit("residency: the drain clears the dirty bit", dirty, 1'b0);
    read_tile();
    expect_c("residency (drained)");

    // ---- the zeroed acquire: C = A.B with no tile read at all.
    //      The saving is the load stage (RM cycles), and the check that matters is the cycle count
    //      in `run_pass_mode` - if the block quietly read the tile, the mode would still produce the
    //      right numbers on a zero tile and the *only* evidence would be the cost. The arithmetic is
    //      checked too, because a clear that forgot to happen would show up as the previous pass's
    //      products surviving.
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        c_mat[r][c] = 0;
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    run_pass_mode(KM, 1'b1, 1'b1, 1'b1);      // acquire zeroed, one-shot
    check_bit("the zeroed acquire leaves the shadow valid", shadow_valid, 1'b1);
    // A one-shot store leaves the banked tile equal to the shadow, so the tile is not dirty.
    check_bit("... and not dirty after its own store", dirty, 1'b0);
    read_tile();
    expect_c("zeroed acquire");
    // The tile is *architectural* here, so a second zeroed acquire must overwrite it: this is the
    // difference between zeroing and loading, and the second one would be invisible without it.
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        c_mat[r][c] = 0;
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    run_pass_mode(KM, 1'b1, 1'b1, 1'b1, 3'd1);  // ... into a different accumulator
    read_tile();
    expect_c("a zeroed acquire into acc 1 also overwrites");

    // ---- the commit gate: a drain may not start until it is granted.
    //      Four things have to hold, and each of them fails for a different wrong design:
    //      nothing is written while parked, the pass stays busy (so a dispatch cannot overwrite
    //      the shadow), the arithmetic it already did survives the wait, and the wait costs
    //      exactly the drain that follows rather than being paid by every pass.
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        c_prev[r][c] = c_mat[r][c];
    commit = 1'b0;
    @(negedge clk);
    k_words = 4'(KM);
    load    = 1'b1;
    store   = 1'b1;
    zero    = 1'b0;
    acc_id  = 3'd0;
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
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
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

    // A pass that is granted *while it computes* must not park at all. This is the common case -
    // a lone `vmmacc` is the head of the queue the cycle it is accepted - and the check is the
    // cycle count, because a park of one cycle per pass would be invisible in the tile and only
    // visible in the total.
    commit = 1'b1;
    cyc0 = int'(perf_cycles);
    run_pass_mode(KM, 1'b1, 1'b1);
    cyc1 = int'(perf_cycles);
    check_int("gate: an early grant costs no parked cycle", cyc1 - cyc0, RM + KM + RM);
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    read_tile();
    expect_c("gate: the pass granted early");

    // ---- and the one case the park exists for: a kill while parked must drop the pass whole.
    //      The tile keeps the value it had, the shadow is dropped (so a later `reside` pass is
    //      refused rather than accumulating into arithmetic nobody retired), and no completion is
    //      reported, because the entry it would complete is gone.
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        c_prev[r][c] = c_mat[r][c];
    commit = 1'b0;
    @(negedge clk);
    start = 1'b1;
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
    check_bit("a kill while parked drops the shadow", shadow_valid, 1'b0);
    check_bit("a kill while parked reports no completion", done, 1'b0);
    check_bit("a kill while parked leaves the block idle", busy, 1'b0);
    // Grant it afterwards anyway: a late grant for a pass that no longer exists must not start a
    // store of whatever happens to be in the shadow. This is the (idx, xid) question at the block
    // level - the block sees one grant wire, so the *unit* is what refuses a grant for another
    // instruction, and this checks the block cannot be talked into storing after a kill either.
    commit = 1'b1;
    repeat (RM + 4) @(negedge clk);
    check_bit("a late grant after the kill does not complete the pass", done, 1'b0);
    read_tile();
    expect_prev("a killed parked pass wrote nothing");
    check_bit("the block takes a new pass after a killed park", busy, 1'b0);

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_mx_block: %0d failure(s)", errors);
    $finish;
  end

endmodule
