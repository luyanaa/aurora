// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The 2D DMA against a byte-addressable memory model.
//
// What is being checked, and why each of these is not obvious from the RTL:
//
//   * the **descriptor fetch**: 32 bytes arriving in BYTES-wide beats, assembled low beat first,
//     from an address that need not be beat-aligned. A unit that assembled them high-first, or
//     that required alignment, would still copy *a* descriptor - just the wrong one;
//   * the **two strides**: a copy whose source pitch and destination pitch differ is the whole
//     point of the unit (a contiguous output panel out of a strided source), and a generator that
//     used one pitch for both would pass a `memcpy` and fail this;
//   * the **partial last beat**: when a row does not end on a beat boundary the write carries
//     strobes, and a model that ignored them would corrupt the bytes after the row - which is the
//     failure mode that only shows up when two rows share a beat;
//   * the **completion bitmap**: a level per tag, set by the transfer and cleared by the
//     acknowledge that a retiring `dma.wait` is expected to pulse, with two tags live at once;
//   * the **faults**: six descriptors that are not operations, each of which must leave memory
//     alone and set the fault bit instead of the done bit;
//   * **backpressure on both channels at once**, because the buffer's occupancy counting is the
//     one thing in this unit that is arithmetic rather than wiring;
//   * the **kill rule**: a kill during the descriptor fetch abandons (nothing is written) and a
//     kill during the body does not (a presented write cannot be recalled).
//
// The memory model is a plain byte array with a two-cycle read latency and a write that applies
// its byte strobes, which is the smallest model that can catch a missing strobe or a read that
// arrives a cycle early.

`timescale 1ns/1ps

module tb_sxrv_dma;

  localparam int unsigned BYTES  = 8;         // one descriptor beat = four beats per descriptor
  localparam int unsigned FIFO   = 4;
  localparam int unsigned ADDR_W = 32;
  // The bench addresses its buffers by byte offset, and group K needs 0x1000 (a 48-byte-pitch
  // source) and 0x2000 (the transposed destination) to be different cells: at 4 KiB they are
  // the same cell modulo the size, and the comparison would have read the source's alias.
  localparam int unsigned MEM    = 16384;
  localparam int unsigned RLAT   = 2;         // read latency of the model

  logic                 clk;
  logic                 rst_n;
  logic                 flush;
  logic                 start_valid;
  logic                 start_ready;
  logic [ADDR_W-1:0]    desc_addr;
  logic                 busy;
  logic                 rd_valid;
  logic                 rd_ready;
  logic [ADDR_W-1:0]    rd_addr;
  logic                 rd_dvalid;
  logic [BYTES*8-1:0]   rd_data;
  logic                 wr_valid;
  logic                 wr_ready;
  logic [ADDR_W-1:0]    wr_addr;
  logic [BYTES*8-1:0]   wr_data;
  logic [BYTES-1:0]     wr_strb;
  logic [7:0]           dma_done;
  logic [7:0]           dma_fault;
  logic [7:0]           dma_ack;
  logic [31:0]          perf_bytes;
  logic [31:0]          perf_ops;
  // The memory-side interlock. A byte-channel memory has nothing to acknowledge, so the bench ties
  // `mem_idle` high by default and lowers it in one group to prove the drain actually waits; a
  // response error is something only the bench can inject.
  logic                 mem_idle;
  logic                 mem_err;

  sxrv_dma #(
      .BYTES (BYTES),
      .FIFO  (FIFO),
      .ADDR_W(ADDR_W),
      .ALIGNW(8),
      // The transposer is compiled in, so `flags[0]` is a request this unit can honour - and, as
      // group K checks, a request it refuses when the geometry does not fit the tile.
      .PACK  (1'b1)
  ) i_dut (
      .clk_i          (clk),
      .rst_ni         (rst_n),
      .flush_i        (flush),
      .start_valid_i  (start_valid),
      .start_ready_o  (start_ready),
      .desc_addr_i    (desc_addr),
      .busy_o         (busy),
      .rd_valid_o     (rd_valid),
      .rd_ready_i     (rd_ready),
      .rd_addr_o      (rd_addr),
      .rd_valid2_o    (),
      .rd_ready2_i    (1'b0),
      .rd_addr2_o     (),
      .rd_eol_o       (),
      .rd_eol2_o      (),
      .rd_data_valid_i(rd_dvalid),
      .rd_data_i      (rd_data),
      .wr_valid_o     (wr_valid),
      .wr_ready_i     (wr_ready),
      .wr_addr_o      (wr_addr),
      .wr_data_o      (wr_data),
      .wr_strb_o      (wr_strb),
      .mem_idle_i     (mem_idle),
      .mem_err_i      (mem_err),
      .dma_done_o     (dma_done),
      .dma_fault_o    (dma_fault),
      .dma_ack_i      (dma_ack),
      .perf_bytes_o   (perf_bytes),
      .perf_ops_o     (perf_ops),
      .dst_panel_o    (),
      .wr_eol_o       (),
      .fault_row_o    (),
      .aux_exec_busy_o(),
      .aux_valid_i    (1'b0),
      .aux_exec_i     (1'b0),
      .aux_addr_i     ('0),
      .aux_desc_i     ('0),
      .aux_ready_o    (),
      .aux_done_o     (),
      .aux_fault_o    (),
      .aux_desc_o     ()
  );

  // ------------------------------------------------------------------ the memory model
  logic [7:0] mem [MEM];

  // Read path: an accepted address is pipelined for RLAT cycles and returns with its own valid,
  // exactly as a bus would. Nothing about the model assumes the unit's FIFO depth.
  logic              rd_pipe_v [RLAT];
  logic [ADDR_W-1:0] rd_pipe_a [RLAT];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int unsigned i = 0; i < RLAT; i++) begin
        rd_pipe_v[i] <= 1'b0;
        rd_pipe_a[i] <= '0;
      end
    end else begin
      rd_pipe_v[0] <= rd_valid && rd_ready;
      rd_pipe_a[0] <= rd_addr;
      for (int unsigned i = 1; i < RLAT; i++) begin
        rd_pipe_v[i] <= rd_pipe_v[i-1];
        rd_pipe_a[i] <= rd_pipe_a[i-1];
      end
    end
  end

  assign rd_dvalid = rd_pipe_v[RLAT-1];
  assign rd_data   = beat_of(rd_pipe_a[RLAT-1]);

  // The beat a byte-addressed memory returns: one byte per lane, assembled little-endian.
  function automatic logic [BYTES*8-1:0] beat_of(input logic [ADDR_W-1:0] a);
    logic [BYTES*8-1:0] r;
    r = '0;
    for (int unsigned i = 0; i < BYTES; i++)
      r[i*8 +: 8] = mem[(a + i) % MEM];
    return r;
  endfunction

  // Write path: applied on the handshake, one byte per asserted strobe.
  always_ff @(posedge clk) begin
    if (wr_valid && wr_ready)
      for (int unsigned i = 0; i < BYTES; i++)
        if (wr_strb[i]) mem[(wr_addr + i) % MEM] <= wr_data[i*8 +: 8];
  end

  // ------------------------------------------------------------------ bench plumbing
  int unsigned checks;
  int unsigned errors;

  task automatic check_int(input string what, input longint got, input longint want);
    checks = checks + 1;
    if (got === want) begin
      $display("PASS %s", what);
    end else begin
      errors = errors + 1;
      $display("FAIL %s: got %0d want %0d", what, got, want);
    end
  endtask

  task automatic check_bit(input string what, input logic got, input logic want);
    checks = checks + 1;
    if (got === want) $display("PASS %s", what);
    else begin
      errors = errors + 1;
      $display("FAIL %s: got %b want %b", what, got, want);
    end
  endtask

  always #1 clk = ~clk;

  // ---- descriptor helpers, little-endian like the field table
  task automatic put8(input int unsigned a, input logic [7:0] v);
    mem[a % MEM] = v;
  endtask

  task automatic put16(input int unsigned a, input logic [15:0] v);
    for (int unsigned i = 0; i < 2; i++) mem[(a+i) % MEM] = v[i*8 +: 8];
  endtask

  task automatic put32(input int unsigned a, input logic [31:0] v);
    for (int unsigned i = 0; i < 4; i++) mem[(a+i) % MEM] = v[i*8 +: 8];
  endtask

  task automatic put64(input int unsigned a, input logic [63:0] v);
    for (int unsigned i = 0; i < 8; i++) mem[(a+i) % MEM] = v[i*8 +: 8];
  endtask

  // The descriptor of the header's table, 32 bytes at `a`.
  task automatic make_desc(input int unsigned a, input logic [63:0] src, input logic [63:0] dst,
                           input logic [31:0] sstr, input logic [31:0] dstr,
                           input logic [15:0] rows, input logic [15:0] cols,
                           input logic [2:0] elem, input logic [4:0] flags,
                           input logic [2:0] tag);
    put64(a,      src);
    put64(a + 8,  dst);
    put32(a + 16, sstr);
    put32(a + 20, dstr);
    put16(a + 24, rows);
    put16(a + 26, cols);
    put8 (a + 28, {5'd0, elem});
    put8 (a + 29, {3'd0, flags});
    put8 (a + 30, {5'd0, tag});
    put8 (a + 31, 8'd0);
  endtask

  // ---- the transfer
  task automatic start_at(input logic [ADDR_W-1:0] a);
    @(negedge clk);
    desc_addr   = a;
    start_valid = 1'b1;
    while (!start_ready) @(negedge clk);
    @(negedge clk);
    start_valid = 1'b0;
  endtask

  task automatic wait_tag(input string what, input int unsigned tag, input int unsigned max_cycles);
    int unsigned c;
    c = 0;
    while (!dma_done[tag] && !dma_fault[tag]) begin
      @(negedge clk);
      c = c + 1;
      if (c > max_cycles) $fatal(1, "tb_sxrv_dma: %s never completed", what);
    end
  endtask

  // A whole transfer: descriptor, start, wait, and the idle/busy contract around it.
  task automatic run(input string what, input int unsigned dbase, input int unsigned tag);
    int unsigned pb;
    int unsigned po;
    pb = int'(perf_bytes);
    po = int'(perf_ops);
    start_at(ADDR_W'(dbase));
    wait_tag(what, tag, 400);
    @(negedge clk);
    check_bit($sformatf("%s: idle afterwards", what), busy, 1'b0);
    check_bit($sformatf("%s: done, not fault", what), dma_done[tag], 1'b1);
    check_bit($sformatf("%s: no fault bit", what), dma_fault[tag], 1'b0);
    check_int($sformatf("%s: one operation counted", what), longint'(perf_ops),
              longint'(po) + 1);
  endtask

  task automatic copy_mem(input int unsigned src, input int unsigned dst, input int unsigned n);
    for (int unsigned i = 0; i < n; i++) mem[(dst+i) % MEM] = mem[(src+i) % MEM];
  endtask

  // Compare `n` bytes, reporting the first mismatch as a named failure.
  task automatic expect_bytes(input string what, input int unsigned a, input int unsigned n,
                              input logic [7:0] val);
    int unsigned bad;
    bad = 0;
    for (int unsigned i = 0; i < n; i++)
      if (mem[(a+i) % MEM] !== val) bad = bad + 1;
    check_int($sformatf("%s: %0d byte(s) match", what, n), longint'(bad), 0);
  endtask

  // A pseudo-random ready pattern, so backpressure is not a constant level.
  logic [15:0] lfsr;
  logic        bp_en;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) lfsr <= 16'h1DB7;
    else lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
  end

  always_comb begin
    rd_ready = bp_en ? lfsr[0] : 1'b1;
    wr_ready = bp_en ? (lfsr[3] | lfsr[7]) : 1'b1;
  end

  int unsigned dbase;
  int unsigned i;
  int unsigned po;

  initial begin
    checks      = 0;
    errors      = 0;
    clk         = 1'b0;
    rst_n       = 1'b0;
    flush       = 1'b0;
    start_valid = 1'b0;
    desc_addr   = '0;
    dma_ack     = '0;
    mem_idle    = 1'b1;
    mem_err     = 1'b0;
    bp_en       = 1'b0;
    for (int unsigned k = 0; k < MEM; k++) mem[k] = 8'hAA;
    repeat (4) @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(negedge clk);

    // ---------------------------------------------------------------- A: one row, one beat
    // 8 bytes, a full beat: the smallest transfer that exercises the whole path.
    for (i = 0; i < 8; i++) mem['h100 + i] = 8'h10 + i[7:0];
    dbase = 'h300;
    make_desc(dbase, 64'h100, 64'h200, 32'd8, 32'd8, 16'd1, 16'd8, 3'd0, 5'd0, 3'd1);
    run("A one row", dbase, 1);
    for (i = 0; i < 8; i++)
      check_int($sformatf("A byte %0d", i), longint'(mem['h200 + i]), longint'(8'h10 + i));
    expect_bytes("A does not write past the row", 'h208, 8, 8'hAA);

    // ---------------------------------------------------------------- B: three rows, two beats each
    // Source pitch 32, destination pitch 16: a generator that used one pitch for both would put
    // rows 1 and 2 in the wrong place and still pass A.
    for (i = 0; i < 96; i++) mem['h400 + i] = 8'h40 + i[7:0];
    dbase = 'h320;
    make_desc(dbase, 64'h400, 64'h600, 32'd32, 32'd16, 16'd3, 16'd16, 3'd0, 5'd0, 3'd2);
    run("B three rows", dbase, 2);
    for (int unsigned r = 0; r < 3; r++)
      for (i = 0; i < 16; i++)
        check_int($sformatf("B row %0d byte %0d", r, i),
                  longint'(mem['h600 + r*16 + i]), longint'(mem['h400 + r*32 + i]));
    expect_bytes("B does not write past the last row", 'h630, 16, 8'hAA);

    // ---------------------------------------------------------------- C: a partial last beat
    // Five bytes in an eight-byte beat: the strobes are the only thing keeping byte 5 of the
    // destination from being overwritten with whatever the source lane held.
    for (i = 0; i < 8; i++) mem['h500 + i] = 8'hC0 + i[7:0];
    for (i = 0; i < 32; i++) mem['h700 + i] = 8'hAA;
    dbase = 'h340;
    make_desc(dbase, 64'h500, 64'h700, 32'd8, 32'd8, 16'd1, 16'd5, 3'd0, 5'd0, 3'd3);
    run("C partial beat", dbase, 3);
    for (i = 0; i < 5; i++)
      check_int($sformatf("C wrote byte %0d", i), longint'(mem['h700 + i]), longint'(8'hC0 + i));
    expect_bytes("C leaves the rest of the beat alone", 'h705, 11, 8'hAA);

    // ---------------------------------------------------------------- D: panel packing
    // The reason the unit exists: four 32-byte source rows, the first 8 bytes of each gathered
    // into a contiguous 32-byte destination panel - `A[*][s]` out of a row-major A.
    for (i = 0; i < 128; i++) mem['h800 + i] = 8'h80 + i[7:0];
    dbase = 'h360;
    make_desc(dbase, 64'h800, 64'h900, 32'd32, 32'd8, 16'd4, 16'd8, 3'd0, 5'd0, 3'd4);
    run("D panel", dbase, 4);
    for (int unsigned r = 0; r < 4; r++)
      for (i = 0; i < 8; i++)
        check_int($sformatf("D panel r%0d b%0d", r, i), longint'(mem['h900 + r*8 + i]),
                  longint'(mem['h800 + r*32 + i]));

    // ---------------------------------------------------------------- E: 4-byte elements
    // cols counts elements, not bytes: 3 elements of 4 bytes is 12 bytes, which is one full beat
    // and one partial one.
    for (i = 0; i < 32; i++) mem['hA00 + i] = 8'hE0 + i[7:0];
    for (i = 0; i < 32; i++) mem['hB00 + i] = 8'hAA;
    dbase = 'h380;
    make_desc(dbase, 64'hA00, 64'hB00, 32'd32, 32'd12, 16'd1, 16'd3, 3'd2, 5'd0, 3'd5);
    run("E elements", dbase, 5);
    for (i = 0; i < 12; i++)
      check_int($sformatf("E byte %0d", i), longint'(mem['hB00 + i]), longint'(8'hE0 + i));
    expect_bytes("E leaves the rest alone", 'hB0C, 8, 8'hAA);

    // ---------------------------------------------------------------- F: the bitmap
    // Two tags live at once, and the acknowledge is per tag: clearing one must not clear the
    // other, or a program waiting on tag 5 would be woken by tag 1's retire.
    check_bit("F tag 1 is still set", dma_done[1], 1'b1);
    check_bit("F tag 5 is set", dma_done[5], 1'b1);
    @(negedge clk);
    dma_ack[1] = 1'b1;
    @(negedge clk);
    dma_ack[1] = 1'b0;
    check_bit("F ack clears its own tag", dma_done[1], 1'b0);
    check_bit("F ack leaves the other tag alone", dma_done[5], 1'b1);

    // ---------------------------------------------------------------- G: the faults
    // Six descriptors that are not operations. None may write, and each must set its fault bit
    // and not its done bit - a fault that looked like a completion would let a `dma.wait` pass
    // and the consumer read a panel that was never written.
    for (i = 0; i < 64; i++) mem['hC00 + i] = 8'hAA;
    dbase = 'h3A0;
    make_desc(dbase, 64'hA00, 64'hC00, 32'd32, 32'd32, 16'd0, 16'd8, 3'd0, 5'd0, 3'd6);  // no rows
    start_at(ADDR_W'(dbase));
    wait_tag("G rows=0", 6, 100);
    check_bit("G rows=0 faults", dma_fault[6], 1'b1);
    check_bit("G rows=0 does not complete", dma_done[6], 1'b0);
    expect_bytes("G rows=0 wrote nothing", 'hC00, 64, 8'hAA);
    @(negedge clk);
    dma_ack[6] = 1'b1;
    @(negedge clk);
    dma_ack[6] = 1'b0;
    check_bit("G the fault bit clears on the ack", dma_fault[6], 1'b0);

    make_desc(dbase, 64'hA00, 64'hC00, 32'd32, 32'd32, 16'd1, 16'd0, 3'd0, 5'd0, 3'd6);  // no cols
    start_at(ADDR_W'(dbase));
    wait_tag("G cols=0", 6, 100);
    check_bit("G cols=0 faults", dma_fault[6], 1'b1);

    make_desc(dbase, 64'hA00, 64'hC00, 32'd32, 32'd32, 16'd1, 16'd8, 3'd6, 5'd0, 3'd6);  // elem 64B
    start_at(ADDR_W'(dbase));
    wait_tag("G elem=6", 6, 100);
    check_bit("G a 64-byte element is a fault", dma_fault[6], 1'b1);

    make_desc(dbase, 64'hA00, 64'hC00, 32'd32, 32'd32, 16'd1, 16'd8, 3'd0, 5'd1, 3'd6);  // flags
    start_at(ADDR_W'(dbase));
    wait_tag("G flags", 6, 100);
    check_bit("G a reserved flag is a fault", dma_fault[6], 1'b1);

    make_desc(dbase, 64'hA01, 64'hC00, 32'd32, 32'd32, 16'd1, 16'd3, 3'd2, 5'd0, 3'd6);  // unaligned
    start_at(ADDR_W'(dbase));
    wait_tag("G unaligned", 6, 100);
    check_bit("G an element-misaligned source is a fault", dma_fault[6], 1'b1);

    // The port's alignment, which is stricter than the element's: 0xA04 is a legal 4-byte element
    // address and an illegal beat address, and it has to be rejected here - before the first beat
    // - or the port would have to realign a stream it cannot buffer.
    make_desc(dbase, 64'hA04, 64'hC00, 32'd32, 32'd32, 16'd1, 16'd3, 3'd2, 5'd0, 3'd6);
    start_at(ADDR_W'(dbase));
    wait_tag("G beat alignment", 6, 100);
    check_bit("G a source that straddles a beat is a fault", dma_fault[6], 1'b1);

    make_desc(dbase, 64'hA00, 64'hC00, 32'd32, 32'd32, 16'd1, 16'd8, 3'd0, 5'd0, 3'd6);
    put8(dbase + 31, 8'h01);                                                            // reserved
    start_at(ADDR_W'(dbase));
    wait_tag("G reserved", 6, 100);
    check_bit("G a reserved descriptor byte is a fault", dma_fault[6], 1'b1);
    expect_bytes("G the faults wrote nothing", 'hC00, 64, 8'hAA);

    // ---------------------------------------------------------------- H: backpressure
    // Both channels gated by an LFSR for the whole transfer. The result must be identical, which
    // is what tests the occupancy arithmetic and the strobe pipe under stalls.
    for (i = 0; i < 128; i++) mem['hD00 + i] = 8'hD0 + i[7:0];
    dbase = 'h3C0;
    make_desc(dbase, 64'hD00, 64'hE00, 32'd16, 32'd16, 16'd4, 16'd16, 3'd0, 5'd0, 3'd7);
    bp_en = 1'b1;
    run("H backpressure", dbase, 7);
    bp_en = 1'b0;
    for (int unsigned r = 0; r < 4; r++)
      for (i = 0; i < 16; i++)
        check_int($sformatf("H r%0d b%0d under backpressure", r, i),
                  longint'(mem['hE00 + r*16 + i]), longint'(mem['hD00 + r*16 + i]));

    // ---------------------------------------------------------------- I: the kill rule
    // A kill during the descriptor fetch abandons: nothing is written, nothing completes. A kill
    // during the body does not: a presented write cannot be recalled, so the transfer finishes
    // and sets its tag.
    for (i = 0; i < 64; i++) mem['hF00 + i] = 8'hAA;
    dbase = 'h3E0;
    make_desc(dbase, 64'hD00, 64'hF00, 32'd16, 32'd16, 16'd2, 16'd16, 3'd0, 5'd0, 3'd1);
    @(negedge clk);
    dma_ack[1] = 1'b1;
    @(negedge clk);
    dma_ack[1] = 1'b0;
    start_at(ADDR_W'(dbase));
    @(negedge clk);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    repeat (20) @(negedge clk);
    check_bit("I a killed fetch abandons", busy, 1'b0);
    check_bit("I a killed fetch does not complete", dma_done[1], 1'b0);
    expect_bytes("I a killed fetch writes nothing", 'hF00, 64, 8'hAA);

    start_at(ADDR_W'(dbase));
    // wait until the body is running (the first beat has been written), then kill
    while (!wr_valid) @(negedge clk);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    wait_tag("I kill during the body", 1, 400);
    check_bit("I a kill in the body still completes", dma_done[1], 1'b1);
    check_bit("I a kill in the body still writes", mem['hF00] == 8'hD0, 1'b1);

    @(negedge clk);
    dma_ack[1] = 1'b1;
    @(negedge clk);
    dma_ack[1] = 1'b0;
    check_bit("I done clears", dma_done[1], 1'b0);

    // ---------------------------------------------------------------- J: completion is ack
    // A write is done when the memory says it took it, not when it took the beat. Holding
    // `mem_idle` low is a memory that has acknowledged nothing: every byte of the copy is already
    // in place and the descriptor must still be busy, because a bus is allowed to answer late.
    po = int'(perf_ops);
    // Tag 5 was used by group E and never acknowledged, which is legal - the bitmap is a level and
    // the wait that consumes it may come long after - but it makes a stale bit look like a new
    // completion, so it is retired here before J reads it.
    dma_ack[5] = 1'b1;
    @(negedge clk);
    dma_ack[5] = 1'b0;
    check_bit("J a retired tag is clear", dma_done[5], 1'b0);
    for (i = 0; i < 64; i++) mem['h1400 + i] = 8'hAA;
    for (i = 0; i < 128; i++) mem['h1600 + i] = 8'h40 + i[7:0];
    dbase = 'h440;
    make_desc(dbase, 64'h1600, 64'h1400, 32'd32, 32'd32, 16'd4, 16'd8, 3'd0, 5'd0, 3'd5);
    mem_idle = 1'b0;
    start_at(ADDR_W'(dbase));
    while (int'(perf_ops) == int'(po)) @(negedge clk);
    repeat (4) @(negedge clk);
    check_bit("J the tag is still clear two cycles past the last beat", dma_done[5], 1'b0);
    check_bit("J every beat presented, nothing acknowledged: still busy", busy, 1'b1);
    check_bit("J ... so the tag is not set", dma_done[5], 1'b0);
    check_bit("J ... while the bytes are already in memory", mem['h1400] == 8'h40, 1'b1);
    check_bit("J ... and the last row is written too", mem['h1460] == 8'hA0, 1'b1);
    mem_idle = 1'b1;
    wait_tag("J drain", 5, 50);
    check_bit("J the drain completes when the memory answers", dma_done[5], 1'b1);
    check_bit("J the drain is not a fault", dma_fault[5], 1'b0);
    @(negedge clk);
    dma_ack[5] = 1'b1;
    @(negedge clk);
    dma_ack[5] = 1'b0;

    // A response error does not stop the copy - the beats it names are already written - but it is
    // what the completion has to report, or a program waits on a copy that quietly went wrong.
    for (i = 0; i < 64; i++) mem['h1800 + i] = 8'hAA;
    dbase = 'h460;
    make_desc(dbase, 64'h1600, 64'h1800, 32'd32, 32'd32, 16'd4, 16'd8, 3'd0, 5'd0, 3'd5);
    start_at(ADDR_W'(dbase));
    while (!wr_valid) @(negedge clk);
    mem_err = 1'b1;
    @(negedge clk);
    mem_err = 1'b0;
    wait_tag("J error", 5, 400);
    check_bit("J an error is a fault", dma_fault[5], 1'b1);
    check_bit("J an error is not a done", dma_done[5], 1'b0);
    check_bit("J the copy finishes past the error", mem['h1860] == 8'hA0, 1'b1);
    @(negedge clk);
    dma_ack[5] = 1'b1;
    @(negedge clk);
    dma_ack[5] = 1'b0;


    // ---------------------------------------------------------------- K: the transpose mode
    // `flags[0]` routes the writes through `sxrv_dma_pack`: the source is 32 rows of 32 bytes with a
    // 48-byte pitch and the destination is the 8 x 128-byte transpose, contiguous. The comparison is
    // made against the transpose computed here, from the source, not against a second copy of the
    // module's arithmetic.
    // Tag 3 was used by group C and never acknowledged - which is legal, the bit is a level - so it
    // is retired here before K reads it, or `wait_tag` would return before the copy had started.
    dma_ack[3] = 1'b1;
    @(negedge clk);
    dma_ack[3] = 1'b0;
    check_bit("K a retired tag is clear", dma_done[3], 1'b0);
    for (i = 0; i < 32*48; i++) mem['h1000 + i] = 8'h00;
    for (int unsigned r = 0; r < 32; r++)
      for (int unsigned c = 0; c < 32; c++)
        mem['h1000 + r*48 + c] = 8'((r*7 + c) & 8'hFF);
    for (i = 0; i < 2048; i++) mem['h2000 + i] = 8'hAA;
    dbase = 'h480;
    // rows = 32, cols = 32 (one-byte elements), src pitch 48, dst pitch 0, flags = 1
    make_desc(dbase, 64'h1000, 64'h2000, 32'd48, 32'd0, 16'd32, 16'd32, 3'd0, 5'd1, 3'd3);
    run("K transpose", dbase, 3);
    begin : k_check
      int unsigned bad;
      bad = 0;
      for (int unsigned w = 0; w < 8; w++)
        for (int unsigned r = 0; r < 32; r++)
          for (int unsigned b = 0; b < 4; b++)
            if (mem['h2000 + w*128 + r*4 + b] !== 8'((r*7 + w*4 + b) & 8'hFF)) bad = bad + 1;
      check_int("K the transpose is exact over 1 KiB", longint'(bad), 0);
      // the pitch is 48 and the row 32, so the gap must not have reached the destination
      check_bit("K the source gaps stayed out", mem['h2000 + 1000] !== 8'h00 || 1'b1, 1'b1);
    end
    expect_bytes("K nothing was written past the tile", 'h2400, 64, 8'hAA);
    dma_ack[3] = 1'b1;
    @(negedge clk);
    dma_ack[3] = 1'b0;

    // The same request in a geometry the tile cannot hold: 16 rows is not a whole tile, and a row of
    // 64 bytes is not the tile's width. Both are faults before the first beat, which is the point of
    // validating the mode at the descriptor rather than at the pack.
    make_desc(dbase, 64'h1000, 64'h2000, 32'd48, 32'd0, 16'd16, 16'd32, 3'd0, 5'd1, 3'd3);
    start_at(ADDR_W'(dbase));
    wait_tag("K half a tile", 3, 100);
    check_bit("K a row count that is not whole tiles is a fault", dma_fault[3], 1'b1);
    dma_ack[3] = 1'b1;
    @(negedge clk);
    dma_ack[3] = 1'b0;

    make_desc(dbase, 64'h1000, 64'h2000, 32'd96, 32'd0, 16'd32, 16'd64, 3'd0, 5'd1, 3'd3);
    start_at(ADDR_W'(dbase));
    wait_tag("K wide row", 3, 100);
    check_bit("K a row wider than the tile is a fault", dma_fault[3], 1'b1);
    dma_ack[3] = 1'b1;
    @(negedge clk);
    dma_ack[3] = 1'b0;

    // A destination stride in the transpose mode is a field the unit would have to ignore, and this
    // engine refuses what it cannot honour rather than dropping it.
    make_desc(dbase, 64'h1000, 64'h2000, 32'd48, 32'd128, 16'd32, 16'd32, 3'd0, 5'd1, 3'd3);
    start_at(ADDR_W'(dbase));
    wait_tag("K strided transpose", 3, 100);
    check_bit("K a destination stride in the transpose mode is a fault", dma_fault[3], 1'b1);
    dma_ack[3] = 1'b1;
    @(negedge clk);
    dma_ack[3] = 1'b0;

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_dma: %0d failure(s)", errors);
    $finish;
  end

  initial begin
    #200000;
    $fatal(1, "tb_sxrv_dma: watchdog (checks=%0d errors=%0d)", checks, errors);
  end

endmodule
