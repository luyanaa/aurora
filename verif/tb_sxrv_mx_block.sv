// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The matrix block, checked against a matmul computed in the bench.
//
// What this covers that the FEDP bench cannot. `tb_sxrv_mx_pe` proves one dot product; this
// proves the four things the block adds around it:
//
//   * the *order* of the pass - load the tile, run k steps, store the tile - which is where an
//     off-by-one lives (the tile read is registered, so the load requests one row ahead);
//   * that the operand feed is indexed by `step_o`, i.e. that A's column for step s and B's row
//     for step s meet at the right element of the accumulator;
//   * that a second pass accumulates into what the first left, so `C += A . B` is a read-modify
//     -write of the tile and not an overwrite;
//   * that a tail suppresses the write of the rows and columns past it while still computing
//     them, which is what "tail undisturbed" means without a mask register.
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
      .flush_i      (1'b0),
      .start_i      (start),
      .fmt_i        (fmt),
      .k_i          (k_words),
      .m_tail_i     (m_tail),
      .n_tail_i     (n_tail),
      .busy_o       (busy),
      .done_o       (done),
      .step_o       (step),
      .a_i          (a_words),
      .b_i          (b_words),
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

  // A free-running clock, so that everything below can wait on an edge instead of driving
  // one: a bench that drives its own clock and also waits on edges deadlocks the moment the two
  // disagree, and the simulator reports it as the event queue emptying, not as an error.
  always #1 clk = ~clk;

  task automatic tick;
    @(negedge clk);
  endtask

  // One pass, waited out, and the tile read back through the block's port.
  task automatic run_pass(input int unsigned k);
    int unsigned cycles;
    cycles = 0;
    @(negedge clk);
    k_words = 4'(k);
    start   = 1'b1;
    @(negedge clk);
    start = 1'b0;
    while (!done && cycles < 200) begin
      @(negedge clk);
      cycles = cycles + 1;
    end
    check_int("done arrived", int'(done), 1);
    check_int("pass length = RM + k + RM", int'(cycles), int'(RM + k + RM));
  endtask

  // Read the tile back through the block's idle pass-through, which is the `.h` path a real
  // consumer uses: the block owns the tile port while it is busy and hands it to the caller when
  // it is not. One owner at a time, no force, and the bench exercises the same arbitration the
  // hardware has.
  task automatic read_tile(input string tag);
    for (int unsigned r = 0; r < RM; r++) begin
      @(negedge clk);
      tile_rd_sel = 1'b0;
      tile_rd_idx = 2'(r);
      tile_rd_en  = 1'b1;
      @(negedge clk);
      tile_rd_en  = 1'b0;
      for (int unsigned c = 0; c < RN; c++)
        check_int($sformatf("%s r%0d c%0d", tag, r, c), int'($signed(acc_row[c])),
                  c_mat[r][c]);
    end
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
    fmt = MXF_INT8;
    k_words = 4'd1;
    m_tail = '0;
    n_tail = '0;
    a_words = '0;
    b_words = '0;
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        c_mat[r][c] = 0;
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
      for (int unsigned c = 0; c < RN; c++)
        c_mat[r][c] = 0;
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
    read_tile("pass1");

    // ---- pass 2: the same product again, so C is accumulated and not overwritten
    run_pass(KM);
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    read_tile("pass2");

    // ---- a short k: only the first word of the operands
    run_pass(1);
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++)
        c_mat[r][c] = c_mat[r][c] + a_mat[r][0] * b_mat[0][c];
    read_tile("k=1");

    // ---- a tail: rows 2 and 3, columns 2 and 3 must keep what they had
    m_tail = 3'd2;
    n_tail = 3'd2;
    run_pass(KM);
    for (int unsigned r = 0; r < 2; r++)
      for (int unsigned c = 0; c < 2; c++)
        for (int unsigned s = 0; s < KM; s++)
          c_mat[r][c] = c_mat[r][c] + a_mat[r][s] * b_mat[s][c];
    read_tile("tail");
    m_tail = '0;
    n_tail = '0;

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_mx_block: %0d failure(s)", errors);
    $finish;
  end

endmodule
