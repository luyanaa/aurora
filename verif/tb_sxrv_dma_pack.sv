// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// `sxrv_dma_pack` against a byte memory and a beat source that behaves like one.
//
// The tile is 32 rows of 8 words, so the source is a 32 x 32-byte slab with a pitch the test picks
// (48 bytes here, so the rows are not adjacent and a stride bug cannot cancel out) and the
// destination is 8 rows of 128 bytes, contiguous. Everything is compared byte by byte against the
// transpose computed *in the testbench* from the source pattern - not against a second copy of the
// same arithmetic.
//
// What is measured, in order:
//
//   A. one tile: the transpose, byte for byte, including the fact that the gaps between source rows
//      never reach the destination;
//   B. three tiles back to back: both bases advance, so tile 1 and tile 2 land on their own tiles;
//   C. the second bank: the fill of the next tile proceeds while the first is draining, which is
//      the whole reason the staging is 2 KiB and not 1 KiB;
//   D. the drain backpressured: the data is still exact, and the fill stalls rather than overruns;
//   E. a kill mid-fill drops the tile and emits nothing, because a tile is not visible until it is
//      drained - the one place in the copy path where a half-done operation really is undone.

`ifndef TB_SXRV_DMA_PACK_SV
`define TB_SXRV_DMA_PACK_SV

module tb_sxrv_dma_pack;

  localparam int unsigned ROWS   = 32;
  localparam int unsigned WORDS  = 8;
  localparam int unsigned BYTES  = 32;
  localparam int unsigned ADDR_W = 64;
  localparam int unsigned ROWB   = WORDS * 4;    // 32
  localparam int unsigned OUTB   = ROWS * 4;     // 128
  localparam int unsigned SSTR   = 48;           // source pitch, deliberately not ROWB

  logic                 clk, rst_n, flush;
  logic                 cfg_valid;
  logic [ADDR_W-1:0]    cfg_src, cfg_dst;
  logic [31:0]          cfg_src_stride;
  logic [15:0]          cfg_tiles;
  logic                 in_valid, in_ready;
  logic [ADDR_W-1:0]    in_addr;
  logic [BYTES*8-1:0]   in_data;
  logic [BYTES-1:0]     in_strb;
  logic                 out_valid, out_ready;
  logic [ADDR_W-1:0]    out_addr;
  logic [BYTES*8-1:0]   out_data;
  logic [BYTES-1:0]     out_strb;
  logic                 idle;
  logic [31:0]          perf_tiles, perf_beats;

  sxrv_dma_pack #(
      .ROWS (ROWS),
      .WORDS(WORDS),
      .BYTES(BYTES),
      .ADDR_W(ADDR_W)
  ) i_dut (
      .clk_i            (clk),
      .rst_ni           (rst_n),
      .flush_i          (flush),
      .cfg_valid_i      (cfg_valid),
      .cfg_src_i        (cfg_src),
      .cfg_dst_i        (cfg_dst),
      .cfg_src_stride_i (cfg_src_stride),
      .cfg_tiles_i      (cfg_tiles),
      .in_valid_i       (in_valid),
      .in_ready_o       (in_ready),
      .in_addr_i        (in_addr),
      .in_data_i        (in_data),
      .in_strb_i        (in_strb),
      .out_valid_o      (out_valid),
      .out_ready_i      (out_ready),
      .out_addr_o       (out_addr),
      .out_data_o       (out_data),
      .out_strb_o       (out_strb),
      .idle_o           (idle),
      .perf_tiles_o     (perf_tiles),
      .perf_beats_o     (perf_beats)
  );

  // ------------------------------------------------------------------ the memory the bench models
  // A byte array big enough for three tiles at both ends. The source is written by the test and the
  // destination is written by the module; nothing else touches either.
  // 64 KiB, and every group owns its own 4 KiB-aligned regions: an earlier version shared 16 KiB
  // between five groups, so group B's *source* ran into its own destination (three tiles at a
  // 48-byte pitch is 4608 bytes) and group E's destination aliased group A's. Both showed up as
  // wrong bytes, which is exactly what a bench is supposed to catch - in this case in itself.
  localparam int unsigned MEM = 65536;
  logic [7:0] mem [MEM];

  // The source pattern: byte (r, c) of tile `t` is a function of all three, so a tile at the wrong
  // address or a row at the wrong offset is a mismatch rather than a coincidence.
  function automatic logic [7:0] pat(input int unsigned t, input int unsigned r, input int unsigned c);
    return 8'((t * 67 + r * 11 + c) & 8'hFF);
  endfunction

  int unsigned checks, errors;

  task automatic check_int(input string what, input longint got, input longint want);
    checks = checks + 1;
    if (got !== want) begin
      errors = errors + 1;
      $display("FAIL %s: got %0d want %0d", what, got, want);
    end else begin
      $display("PASS %s", what);
    end
  endtask

  task automatic check_bit(input string what, input logic got, input logic want);
    checks = checks + 1;
    if (got !== want) begin
      errors = errors + 1;
      $display("FAIL %s: got %0b want %0b", what, got, want);
    end else begin
      $display("PASS %s", what);
    end
  endtask

  // ------------------------------------------------------------------ the two sides
  logic        bp_en;
  logic [15:0] lfsr;
  logic        out_stall;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) lfsr <= 16'h1DB7;
    else lfsr <= {lfsr[14:0], lfsr[13] ^ lfsr[15]};
  end
  assign out_stall = bp_en && lfsr[3];

  // A stall the *test* can hold, on top of the LFSR's: group D needs 100 cycles of a drain that
  // takes nothing, which a pseudo-random gate cannot promise.
  logic out_force_stall;
  assign out_ready = !out_stall && !out_force_stall;

  // The sink: the module's output beats are written into `mem` under the strobes, which is the only
  // way a wrong address shows up as a wrong byte rather than a wrong pointer.
  // Temporary tracing: the address and first byte of every drained beat, so a wrong tile, a wrong
  // word and a wrong beat are distinguishable from each other instead of all being "a byte".
  always_ff @(posedge clk) begin
    if (out_valid && out_ready && $test$plusargs("TRACE"))
      $display("TRACE out addr=%h bank=%b w=%0d b=%0d d0=%02h", out_addr, i_dut.dbank_q,
               i_dut.dr_word_q, i_dut.dr_beat_q, out_data[7:0]);
  end

  always_ff @(posedge clk) begin
    if (out_valid && out_ready)
      for (int unsigned i = 0; i < BYTES; i++)
        if (out_strb[i]) mem[(out_addr + ADDR_W'(i)) % MEM] <= out_data[i*8 +: 8];
  end

  // The source side: the test sets up a region and the bench drives beats from it, one per cycle
  // while the module takes them, honouring `in_ready`.
  // The source is a *strided slab*, not a flat range: a row is a whole number of beats and the next
  // row starts `SSTR` bytes later, so the stream has to jump. A bench that walked contiguous
  // addresses would only ever test the pack against an adjacent source, which is the one case where
  // a pitch bug cancels out.
  logic              src_run;
  logic [ADDR_W-1:0] src_base;
  logic [ADDR_W-1:0] src_addr_q;
  logic [15:0]       src_row_q;        // rows of the whole transfer, not of a tile
  logic [15:0]       src_rows;
  logic [31:0]       src_col_q;        // byte within the current row

  assign in_valid = src_run;
  assign in_addr  = src_addr_q;
  always_comb begin
    for (int unsigned i = 0; i < BYTES; i++)
      in_data[i*8 +: 8] = mem[(src_addr_q + ADDR_W'(i)) % MEM];
  end
  assign in_strb = '1;

  always_ff @(posedge clk) begin
    if (rst_n && in_valid && in_ready && $test$plusargs("TRACE"))
      $display("TRACE in  addr=%h bank=%b row=%0d col=%0d d0=%02h", in_addr, i_dut.fbank_q,
               i_dut.fill_row_q, i_dut.fill_col_q, in_data[7:0]);
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      src_addr_q <= '0;
      src_row_q  <= 16'd0;
      src_col_q  <= 32'd0;
      src_rows   <= 16'd0;
    end else if (in_valid && in_ready) begin
      if (src_col_q == 32'(ROWB - BYTES)) begin
        // end of a row: next row starts at the pitch
        src_col_q  <= 32'd0;
        src_row_q  <= src_row_q + 16'd1;
        src_addr_q <= src_base + ADDR_W'(src_row_q + 16'd1) * ADDR_W'(SSTR);
      end else begin
        src_col_q  <= src_col_q + 32'(BYTES);
        src_addr_q <= src_addr_q + ADDR_W'(BYTES);
      end
      if (src_row_q == (src_rows - 16'd1) && src_col_q == 32'(ROWB - BYTES)) src_run <= 1'b0;
    end
  end

  task automatic start_transfer(input logic [ADDR_W-1:0] s, input logic [ADDR_W-1:0] d,
                                input logic [31:0] stride, input logic [15:0] tiles);
    @(negedge clk);
    cfg_src        = s;
    cfg_dst        = d;
    cfg_src_stride = stride;
    cfg_tiles      = tiles;
    cfg_valid      = 1'b1;
    @(negedge clk);
    cfg_valid      = 1'b0;
    // The source stream covers every tile of the transfer: `tiles` tiles of ROWS rows, each a whole
    // number of beats, with the pitch the descriptor names.
    src_base   = s;
    src_addr_q = s;
    src_row_q  = 16'd0;
    src_col_q  = 32'd0;
    src_rows   = tiles * 16'(ROWS);
    src_run    = 1'b1;
  endtask

  task automatic wait_idle(input int unsigned limit);
    int unsigned n;
    n = 0;
    while (!idle && (n < limit)) begin
      @(negedge clk);
      n = n + 1;
    end
    if (n >= limit) begin
      $display("  pack: timed out after %0d cycles, full=%b beats=%0d", limit,
               i_dut.full_q, perf_beats);
    end
  endtask

  // Compare the destination of one tile against the transpose of its source.
  task automatic expect_tile(input string what, input int unsigned t, input int unsigned sbase,
                             input int unsigned dbase, output int unsigned bad);
    logic [7:0] want, got;
    bad = 0;
    for (int unsigned w = 0; w < WORDS; w++)
      for (int unsigned r = 0; r < ROWS; r++)
        for (int unsigned b = 0; b < 4; b++) begin
          want = pat(t, r, w*4 + b);
          got  = mem[(dbase + w*OUTB + r*4 + b) % MEM];
          if (got !== want) begin
            bad = bad + 1;
            if (bad < 4)
              $display("  %s: tile %0d word %0d row %0d byte %0d: got %02h want %02h",
                       what, t, w, r, b, got, want);
          end
        end
  endtask

  task automatic fill_source(input int unsigned sbase, input int unsigned t, input int unsigned tiles);
    int unsigned a;
    a = sbase;
    for (int unsigned k = 0; k < tiles; k++) begin
      for (int unsigned r = 0; r < ROWS; r++) begin
        for (int unsigned c = 0; c < ROWB; c++) mem[(a + c) % MEM] = pat(k, r, c);
        for (int unsigned c = ROWB; c < SSTR; c++) mem[(a + c) % MEM] = 8'hEE;   // the gap
        a = a + SSTR;
      end
    end
  endtask

  int unsigned base_t, base_d, bad, i;
  int unsigned accepted_during_drain;

  initial begin
    checks        = 0;
    errors        = 0;
    clk           = 1'b0;
    rst_n         = 1'b0;
    flush         = 1'b0;
    cfg_valid     = 1'b0;
    cfg_src       = '0;
    cfg_dst       = '0;
    cfg_src_stride= 32'd0;
    cfg_tiles     = 16'd0;
    src_run       = 1'b0;
    src_base      = '0;
    src_addr_q    = '0;
    src_row_q     = 16'd0;
    src_col_q     = 32'd0;
    src_rows      = 16'd0;
    out_force_stall = 1'b0;
    bp_en         = 1'b0;
    for (int unsigned k = 0; k < MEM; k++) mem[k] = 8'hAA;
    repeat (3) @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(negedge clk);

    // ---------------------------------------------------------------- A: one tile
    base_t = 'h1000;
    base_d = 'h2000;
    fill_source(base_t, 0, 1);
    start_transfer(ADDR_W'(base_t), ADDR_W'(base_d), 32'(SSTR), 16'd1);
    wait_idle(400);
    check_bit("A idle after the tile", idle, 1'b1);
    check_int("A one tile drained", longint'(perf_tiles), 1);
    expect_tile("A", 0, base_t, base_d, bad);
    check_int("A the transpose is exact over 1 KiB", longint'(bad), 0);
    // The gaps between source rows never reach the destination, which is what says the fill used the
    // pitch rather than assuming adjacency.
    check_bit("A no source gap byte reached the destination", mem[base_d + 1024] === 8'hAA, 1'b1);

    // ---------------------------------------------------------------- B: three tiles
    base_t = 'h3000;
    base_d = 'h5000;
    fill_source(base_t, 0, 3);
    start_transfer(ADDR_W'(base_t), ADDR_W'(base_d), 32'(SSTR), 16'd3);
    wait_idle(800);
    check_int("B three tiles drained", longint'(perf_tiles), 4);
    for (int unsigned t = 0; t < 3; t++) begin
      expect_tile($sformatf("B tile %0d", t), t, base_t + t*ROWS*SSTR, base_d + t*WORDS*OUTB, bad);
      check_int($sformatf("B tile %0d is exact", t), longint'(bad), 0);
    end

    // ---------------------------------------------------------------- C: the second bank
    // Fill rate without a drain is one beat per cycle; with both banks the drain of tile 0 and the
    // fill of tile 1 overlap, so two tiles must take less than the sum of two serialised tiles.
    // The check is behavioural: count the input beats accepted *while* the output was presenting a
    // beat, which is only possible with two banks.
    base_t = 'h6000;
    base_d = 'h7000;
    fill_source(base_t, 0, 2);
    bp_en = 1'b1;
    accepted_during_drain = 0;
    start_transfer(ADDR_W'(base_t), ADDR_W'(base_d), 32'(SSTR), 16'd2);
    begin
      int unsigned n;
      n = 0;
      while (!idle && (n < 800)) begin
        @(negedge clk);
        if (in_valid && in_ready && out_valid) accepted_during_drain = accepted_during_drain + 1;
        n = n + 1;
      end
    end
    bp_en = 1'b0;
    check_bit("C two tiles overlapped their fill and drain",
              accepted_during_drain > 0, 1'b1);
    for (int unsigned t = 0; t < 2; t++) begin
      expect_tile($sformatf("C tile %0d", t), t, base_t + t*ROWS*SSTR, base_d + t*WORDS*OUTB, bad);
      check_int($sformatf("C tile %0d survived backpressure", t), longint'(bad), 0);
    end

    // ---------------------------------------------------------------- D: the drain stalled
    // A stalled output must stall the fill rather than overwrite a bank: 100 cycles of no `out_ready`
    // with two tiles to move, then everything still exact.
    base_t = 'h8000;
    base_d = 'h9000;
    fill_source(base_t, 0, 2);
    start_transfer(ADDR_W'(base_t), ADDR_W'(base_d), 32'(SSTR), 16'd2);
    @(negedge clk);
    out_force_stall = 1'b1;
    repeat (100) @(negedge clk);
    out_force_stall = 1'b0;
    wait_idle(800);
    for (int unsigned t = 0; t < 2; t++) begin
      expect_tile($sformatf("D tile %0d", t), t, base_t + t*ROWS*SSTR, base_d + t*WORDS*OUTB, bad);
      check_int($sformatf("D tile %0d after a 100-cycle stall", t), longint'(bad), 0);
    end

    // ---------------------------------------------------------------- E: a kill mid-fill
    // Half a tile in, a kill drops it. Nothing is emitted, the destination keeps its sentinel, and
    // the module is idle - which is the property the copy engine's kill rule does not have.
    base_t = 'hA000;
    base_d = 'hB000;
    fill_source(base_t, 0, 1);
    start_transfer(ADDR_W'(base_t), ADDR_W'(base_d), 32'(SSTR), 16'd1);
    repeat (10) @(negedge clk);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    wait_idle(200);
    check_bit("E a killed tile leaves the module idle", idle, 1'b1);
    check_bit("E a killed tile emitted nothing", mem[base_d] === 8'hAA, 1'b1);
    check_bit("E ... at the far end of the tile either", mem[base_d + 1023] === 8'hAA, 1'b1);

    $display("checks=%0d errors=%0d tiles=%0d beats=%0d",
             checks, errors, perf_tiles, perf_beats);
    if (errors != 0) $fatal(1, "tb_sxrv_dma_pack: %0d failure(s)", errors);
    $finish;
  end

  always #5 clk = ~clk;

endmodule

`endif // TB_SXRV_DMA_PACK_SV
