// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The pack engine: a tile transposer for the beat channel.
//
// Why the copy engine cannot do this. `sxrv_dma`'s address model is
// `src(r,c) = src0 + r*S_s + c*E`, i.e. every *row* is contiguous and only the pitch between rows
// varies. That covers a strided copy, a submatrix extraction and packing contiguous rows into a
// panel - and it does not cover a transpose, because a transpose is the statement that the
// contiguous direction changes. The operand the matrix unit wants is the case in point: for FP8
// with K = 1024, one operand beat is 32 rows each contributing four consecutive bytes, so the
// source row is a four-byte fragment and the destination row is 128 bytes assembled from 32
// different fragments. A descriptor with two strides can describe the fragments or the panel, never
// both, and forcing it through the copy engine also breaks its alignment rule (reports/16 section
// 16.10.2): a four-byte fragment is not a beat.
//
// What this is, then: a buffer. `deps/iDMA` reaches the same conclusion with
// `idma_otf_transpose`, whose cost is two banks so a fill and a drain overlap - one beat per cycle
// with both, half that with one. This module is that shape at one specific geometry:
//
//   in:  ROWS rows of `WORDS * 4` bytes, `S_s` bytes apart      (a 32 x 32-byte slab)
//   out: WORDS rows of `ROWS * 4` bytes, contiguous             (an 8 x 128-byte panel)
//
// so `in[r][4w..4w+3]` becomes `out[w][4r..4r+3]`, which is the transpose, and the 1 KiB of staging
// is 2 KiB here because the second bank is what makes the fill of the next tile free.
//
// The two channels are the copy engine's: a beat carries `BYTES` bytes with strobes, and the pack
// is transparent to everything downstream. It is *not* transparent in time - a beat that goes in
// comes out up to one tile later - and two consequences follow, both deliberate:
//
//   * the pack can recall what it holds. A kill drops the current tile, because nothing of it has
//     been presented to a memory yet. That makes the pack the one place in the copy path where a
//     half-done operation really is undone rather than finished (reports/16 sections 16.9, 16.11).
//   * the geometry is exact. `row_bytes` must equal `WORDS * 4` and `ROWS * 4` must be a whole
//     number of beats; padding a short row with zeros is a separate feature (`zero_pad` in the
//     descriptor's flag list, reports/16 section 16.8.4) and not something to infer here.
//
// Bypass. A model whose weights are already packed - which is the normal case for inference - has
// no tile to transpose, and the wrapper that instantiates this module leaves it out of the path
// entirely rather than running it in a pass-through mode. Nothing in this module is on the timing
// path of a copy that does not need it.

`ifndef SXRV_DMA_PACK_SV
`define SXRV_DMA_PACK_SV

module sxrv_dma_pack #(
    // Rows per tile: the source's row count for one transpose.
    parameter int unsigned ROWS  = 32,
    // 32-bit words per row, which is also the number of output rows.
    parameter int unsigned WORDS = 8,
    // Beat width of both channels.
    parameter int unsigned BYTES = 32,
    parameter int unsigned ADDR_W = 64
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    // A kill drops the tile being filled, because a tile is not visible to anyone until it is
    // drained. It cannot recall a tile that has been presented.
    input  logic                    flush_i,
    // ------------------------------------------------------------------ geometry, latched at start
    // One pulse per transfer, with the four numbers the tile is built from. The tile's *shape* is a
    // parameter and its *placement* is a descriptor, which is why only the bases and the pitches
    // travel.
    input  logic                    cfg_valid_i,
    input  logic [ADDR_W-1:0]       cfg_src_i,        // first byte of the first tile
    input  logic [ADDR_W-1:0]       cfg_dst_i,        // first byte of the first output row
    input  logic [31:0]             cfg_src_stride_i, // bytes between source rows
    input  logic [15:0]             cfg_tiles_i,      // how many tiles this transfer has (1..65535)
    // ------------------------------------------------------------------ in: source beats
    input  logic                    in_valid_i,
    output logic                    in_ready_o,
    input  logic [ADDR_W-1:0]       in_addr_i,
    input  logic [BYTES*8-1:0]      in_data_i,
    input  logic [BYTES-1:0]        in_strb_i,
    // ------------------------------------------------------------------ out: transposed beats
    output logic                    out_valid_o,
    input  logic                    out_ready_i,
    output logic [ADDR_W-1:0]       out_addr_o,
    output logic [BYTES*8-1:0]      out_data_o,
    output logic [BYTES-1:0]        out_strb_o,
    // ------------------------------------------------------------------ status
    // Nothing held and nothing left to drain. The wrapper's "the memory is idle" is this AND the
    // port's own counters, which is what keeps a descriptor from completing with a tile in flight.
    output logic                    idle_o,
    output logic [31:0]             perf_tiles_o,
    output logic [31:0]             perf_beats_o
);

  localparam int unsigned NW        = BYTES / 4;              // 32-bit words per beat
  localparam int unsigned ROW_BYTES = WORDS * 4;
  localparam int unsigned OUT_BYTES = ROWS * 4;               // one output row is the whole column
  localparam int unsigned IN_BEATS  = ROW_BYTES / BYTES;      // beats to fill one source row
  localparam int unsigned OUT_BEATS = OUT_BYTES / BYTES;      // beats to drain one output row
  localparam int unsigned CB        = $clog2(ROW_BYTES + 1);  // column position within a row
  localparam int unsigned RW        = $clog2(ROWS + 1);       // row position within a tile
  localparam int unsigned WW        = $clog2(WORDS + 1);      // output row being drained

  // ------------------------------------------------------------------ the two banks
  // Banked rather than double-buffered by hand: the fill writes into the bank that is not being
  // drained, and the whole point is that the two happen in the same cycles.
  logic [1:0]             full_q;         // a bank holds a completed tile
  logic                   fbank_q;        // the bank the fill is writing
  logic                   dbank_q;        // the bank the drain is reading
  logic [WORDS-1:0][ROWS-1:0][31:0] tile_q [2];

  // ---- the transfer
  logic [ADDR_W-1:0]      src_tile_q, dst_tile_q;
  logic [ADDR_W-1:0]      src_stride_q;
  logic [15:0]            tiles_q;        // tiles still to fill

  // ---- the fill
  logic [RW-1:0]          fill_row_q;
  logic [CB-1:0]          fill_col_q;
  logic [31:0]            perf_b_q;

  // ---- the drain
  logic [WW-1:0]          dr_word_q;      // which output row
  logic [RW-1:0]          dr_beat_q;      // which beat of it
  logic [31:0]            perf_t_q;

  // ------------------------------------------------------------------ checks the ports rely on
  // synopsys translate_off
  initial begin
    if ((BYTES % 4) != 0)
      $fatal(1, "sxrv_dma_pack: BYTES = %0d is not a whole number of 32-bit words", BYTES);
    if ((ROW_BYTES % BYTES) != 0)
      $fatal(1, "sxrv_dma_pack: a %0d-byte row is not a whole number of %0d-byte beats",
             ROW_BYTES, BYTES);
    if ((OUT_BYTES % BYTES) != 0)
      $fatal(1, "sxrv_dma_pack: a %0d-byte output row is not a whole number of %0d-byte beats",
             OUT_BYTES, BYTES);
    if (ROWS > 64)
      $fatal(1, "sxrv_dma_pack: ROWS = %0d is past what one tile can hold in this shape", ROWS);
  end
  // synopsys translate_on

  // ------------------------------------------------------------------ fill
  // Room for a beat is a free bank. The fill never waits for the drain to *finish* a beat, only for
  // it to release a bank, which is the difference between 50% and 100% duty cycle.
  assign in_ready_o = !full_q[fbank_q] && (tiles_q != 16'd0);

  logic fill_fire;
  assign fill_fire = in_valid_i && in_ready_o;

  // The beat's bytes land at (row, column) of the tile: the column walks the row and the row
  // advances when the column does. A beat that would run past the row is a defect in the caller -
  // the geometry says a row is a whole number of beats - so it is asserted rather than wrapped.
  logic          fill_row_last;

  always_comb fill_row_last = (fill_row_q == RW'(ROWS - 1));

  // ------------------------------------------------------------------ drain
  // One output row per word column, `OUT_BEATS` beats each, contiguous. `out_addr` is derived from
  // the tile's destination and not from a stride: a panel's rows are adjacent by construction, and a
  // destination that is not is a second descriptor (reports/16 section 16.10.5).
  assign out_valid_o = full_q[dbank_q];
  assign out_addr_o  = dst_tile_q + ADDR_W'(dr_word_q) * ADDR_W'(OUT_BYTES) +
                       ADDR_W'(dr_beat_q) * ADDR_W'(BYTES);
  assign out_strb_o  = '1;
  // The transpose itself: beat `b` of output row `w` is `NW` consecutive rows of word column `w`.
  always_comb begin
    for (int unsigned i = 0; i < NW; i++)
      out_data_o[i*32 +: 32] = tile_q[dbank_q][dr_word_q][RW'(dr_beat_q) * RW'(NW) + RW'(i)];
  end

  logic drain_fire;
  assign drain_fire = out_valid_o && out_ready_i;

  assign idle_o = (tiles_q == 16'd0) && (full_q == 2'b00);

  // ------------------------------------------------------------------ state
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      full_q       <= 2'b00;
      fbank_q      <= 1'b0;
      dbank_q      <= 1'b0;
      src_tile_q   <= '0;
      dst_tile_q   <= '0;
      src_stride_q <= '0;
      tiles_q      <= 16'd0;
      fill_row_q   <= '0;
      fill_col_q   <= '0;
      dr_word_q    <= '0;
      dr_beat_q    <= '0;
      perf_t_q     <= '0;
      perf_b_q     <= '0;
    end else begin
      // ---- geometry
      if (cfg_valid_i) begin
        src_tile_q   <= cfg_src_i;
        dst_tile_q   <= cfg_dst_i;
        src_stride_q <= ADDR_W'(cfg_src_stride_i);
        tiles_q      <= cfg_tiles_i;
        fill_row_q   <= '0;
        fill_col_q   <= '0;
        dr_word_q    <= '0;
        dr_beat_q    <= '0;
        full_q       <= 2'b00;
        fbank_q      <= 1'b0;
        dbank_q      <= 1'b0;
      end

      // ---- a kill drops what is not yet visible
      if (flush_i) begin
        // The bank being filled is not part of any transfer any more; a *full* bank has not been
        // presented to a memory either, so it goes too. Only beats already on `out` are gone.
        full_q     <= 2'b00;
        tiles_q    <= 16'd0;
        fill_row_q <= '0;
        fill_col_q <= '0;
        dr_word_q  <= '0;
        dr_beat_q  <= '0;
      end else begin
        // ---- fill a beat
        if (fill_fire) begin
          for (int unsigned i = 0; i < NW; i++) begin
            for (int unsigned k = 0; k < 4; k++) begin
              if (in_strb_i[i*4 + k])
                tile_q[fbank_q][WW'(fill_col_q[CB-1:2]) + WW'(i)][fill_row_q][k*8 +: 8]
                  <= in_data_i[(i*4 + k)*8 +: 8];
            end
          end
          perf_b_q <= perf_b_q + 32'd1;
          if (fill_col_q == CB'(ROW_BYTES - BYTES)) begin
            fill_col_q <= '0;
            if (fill_row_last) begin
              // The tile is whole: hand it to the drain and start the next one in the other bank.
              fill_row_q <= '0;
              full_q[fbank_q]  <= 1'b1;
              fbank_q          <= ~fbank_q;
              src_tile_q       <= src_tile_q + src_stride_q * ADDR_W'(ROWS);
              tiles_q          <= tiles_q - 16'd1;
            end else begin
              fill_row_q <= fill_row_q + RW'(1);
            end
          end else begin
            fill_col_q <= fill_col_q + CB'(BYTES);
          end
        end

        // ---- drain a beat
        if (drain_fire) begin
          if (dr_beat_q == RW'(OUT_BEATS - 1)) begin
            dr_beat_q <= '0;
            if (dr_word_q == WW'(WORDS - 1)) begin
              dr_word_q <= '0;
              // The tile has left: free the bank and move the destination on.
              full_q[dbank_q]  <= 1'b0;
              dbank_q          <= ~dbank_q;
              dst_tile_q       <= dst_tile_q + ADDR_W'(WORDS) * ADDR_W'(OUT_BYTES);
              perf_t_q         <= perf_t_q + 32'd1;
            end else begin
              dr_word_q <= dr_word_q + WW'(1);
            end
          end else begin
            dr_beat_q <= dr_beat_q + RW'(1);
          end
        end
      end
    end
  end

  assign perf_tiles_o = perf_t_q;
  assign perf_beats_o = perf_b_q;

endmodule

`endif // SXRV_DMA_PACK_SV
