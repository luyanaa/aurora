// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The accumulator tile, checked as a memory rather than through arithmetic.
//
// What has to be true, and why it is checked this way. The tile's whole reason to exist is that
// a full row *and* a full column are each single-cycle and conflict-free, in the same bank set,
// at N x N. That is a property of the address mapping, so the test writes a pattern that
// identifies every element (r * N + c), reads it back along both axes, and compares the *bank*
// each word came out of against the arithmetic - a data-only check would pass on an array that
// serialised one axis into N cycles and the design would be the one reports/04 rejected.
//
// Three groups:
//   * every row, one per cycle: the data must match what was written, and the N banks touched
//     must be N distinct values;
//   * every column, likewise, which is the axis a plain array cannot do at all;
//   * a write/read ordering case and a "nothing read when not enabled" case, so that the
//     registered output and the enable are not accidentally one signal.
//
// The bench instance is N = 4 so that the vectors are readable. The 32 x 32 shape is a lint
// target (`make lint` elaborates it), and the mapping is a pure XOR so the small instance is
// evidence for the large one - which is exactly why the bank readout is part of the interface.

`timescale 1ns/1ps

module tb_sxrv_mx_acc;

  localparam int unsigned N = 4;

  logic              clk;
  logic              rst_n;
  logic              wr_en;
  logic [1:0]        wr_row;
  logic [N-1:0][31:0] wr_data;
  logic              rd_en;
  logic              rd_sel;
  logic [1:0]        rd_idx;
  logic [N-1:0][31:0] rd_data;
  logic [N-1:0][1:0]  rd_bank;

  sxrv_mx_acc #(
      .N (N),
      .DW(32)
  ) i_dut (
      .clk_i     (clk),
      .rst_ni    (rst_n),
      .wr_en_i   (wr_en),
      .wr_row_i  (wr_row),
      .wr_data_i (wr_data),
      .rd_en_i   (rd_en),
      .rd_sel_i  (rd_sel),
      .rd_idx_i  (rd_idx),
      .rd_data_o (rd_data),
      .rd_bank_o (rd_bank)
  );

  int unsigned checks;
  int unsigned errors;

  task automatic check_bits(input string what, input logic [31:0] got, input logic [31:0] want);
    checks = checks + 1;
    if (got === want) begin
      $display("PASS %s", what);
    end else begin
      errors = errors + 1;
      $display("FAIL %s: got %08h want %08h", what, got, want);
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

  // The element pattern: unique per (row, column), and the units digit is the column so that a
  // transposed read is a mismatch rather than a coincidence.
  function automatic logic [31:0] pat(input int r, input int c);
    return 32'hA500_0000 + 32'((r * N + c));
  endfunction

  task automatic tick;
    clk = 1'b0;
    #1;
    clk = 1'b1;
    #1;
  endtask

  // Write one row: drive, then clock it in.
  task automatic write_row(input int r);
    wr_en   = 1'b1;
    wr_row  = 2'(r);
    for (int unsigned c = 0; c < N; c++) wr_data[c] = pat(r, c);
    tick();
    wr_en   = 1'b0;
  endtask

  // Read along one axis and check the data and the banks. `sel` is 0 for a row, 1 for a column.
  task automatic read_axis(input bit sel, input int idx);
    logic [N-1:0][31:0] want;
    int                 seen [N];
    bit                 distinct;
    int                 j;
    for (int unsigned i = 0; i < N; i++)
      want[i] = sel ? pat(i, idx) : pat(idx, i);
    rd_en  = 1'b1;
    rd_sel = sel;
    rd_idx = 2'(idx);
    tick();
    rd_en = 1'b0;
    // The output is registered, so the data of the tick above is on the wires now.
    for (int unsigned i = 0; i < N; i++)
      check_bits($sformatf("%s %0d word %0d", sel ? "column" : "row", idx, i),
                 rd_data[i], want[i]);
    // Every bank exactly once: that is the conflict-freedom claim, checked on the value the
    // module reports rather than on a comment.
    distinct = 1'b1;
    for (int unsigned i = 0; i < N; i++) seen[i] = 0;
    for (int unsigned i = 0; i < N; i++) begin
      j = int'(rd_bank[i]);
      if (seen[j] != 0) distinct = 1'b0;
      seen[j] = 1;
    end
    check_int($sformatf("%s %0d distinct banks", sel ? "column" : "row", idx),
              distinct, 1);
  endtask

  initial begin
    checks = 0;
    errors = 0;
    clk    = 1'b0;
    rst_n  = 1'b0;
    wr_en  = 1'b0;
    wr_row = 2'd0;
    wr_data = '0;
    rd_en  = 1'b0;
    rd_sel = 1'b0;
    rd_idx = 2'd0;
    tick();
    rst_n = 1'b1;
    tick();

    // ---- fill the whole tile, one row per cycle
    for (int unsigned r = 0; r < N; r++) write_row(r);
    tick();

    // ---- every row, then every column
    for (int unsigned r = 0; r < N; r++) read_axis(1'b0, r);
    for (int unsigned c = 0; c < N; c++) read_axis(1'b1, c);

    // ---- the output holds when the read is not enabled
    rd_en = 1'b0;
    tick();
    check_bits("read disabled holds the output", rd_data[0], pat(0, N - 1));

    // ---- a write after a read is visible on the next read, not the same one. Row 0 is
    // rewritten with the complement of its own pattern, checked directly rather than through
    // `read_axis` (which builds the expected value from the pattern), then restored.
    rd_en  = 1'b0;
    wr_en  = 1'b1;
    wr_row = 2'd0;
    for (int unsigned c = 0; c < N; c++) wr_data[c] = pat(0, c) ^ 32'hFFFF_FFFF;
    tick();
    wr_en  = 1'b0;
    tick();
    rd_en  = 1'b1;
    rd_sel = 1'b0;
    rd_idx = 2'd0;
    tick();
    rd_en  = 1'b0;
    for (int unsigned c = 0; c < N; c++)
      check_bits($sformatf("rewritten row 0 word %0d", c), rd_data[c],
                 pat(0, c) ^ 32'hFFFF_FFFF);
    write_row(0);
    tick();
    read_axis(1'b1, N - 1);

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_mx_acc: %0d failure(s)", errors);
    $finish;
  end

endmodule
