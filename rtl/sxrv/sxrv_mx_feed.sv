// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Matrix operand streaming frontend: the DMA destination adapter and panel-state owner.
//
// The operand panel store inside `sxrv_mxu` is a pair of ping-pong buffers with a producer
// interface and a consumer interface. What it does not have is a way to receive DMA beats:
// `sxrv_dma` produces one byte-strobed beat per cycle and the panel store consumes one whole
// N-word row per beat. This module is the adapter between those two contracts and the owner of
// the panel lifecycle the report calls FREE, FILLING, READY, ACTIVE and RELEASE.
//
// Address map. A DMA descriptor whose destination falls in the panel window names one of the
// four operand/panel buffers by bits [11:10] of the offset from PANEL_BASE:
//
//   offset 0x000  A panel 0        offset 0x800  B panel 0
//   offset 0x400  A panel 1        offset 0xC00  B panel 1
//
// Each buffer is 1 KiB: KM <= 8 steps of up to N = 32 words (128 B per step). The low offset
// bits identify the step as `byte_offset / ROW_BYTES`; a beat may be wider or narrower than a
// step row, so the adapter assembles rows in a small register and emits one complete N-word
// operand beat to the selected store only when that row is whole. A beat whose address is in
// the panel window never enters the AXI write queue in `sxrv_dma_axi`; the DMA's read channel
// still fetches the descriptor and source data through AXI.
//
// Strict state discipline. The four buffers are mirrored here as well as in `sxrv_mx_operand`.
// A descriptor may only open a FREE buffer, may keep feeding a FILLING buffer, and may not write
// a READY/ACTIVE/RELEASE one; a descriptor that carries a memory error or is refused aborts the
// fill without a commit, so an incomplete panel is never published. `sxrv_mx_operand` receives
// the same `abort_o` through the unit and drops its FILL state, and the MXU's claim and release
// pulses move READY -> ACTIVE -> RELEASE -> FREE. The RELEASE state is deliberately one cycle:
// the store returns to IDLE on the release edge and the adapter waits one extra cycle before
// offering that buffer to another DMA, which keeps the producer and consumer epochs distinct.
//
// Flow control. `dst_ready_o` is asserted only when the addressed buffer can accept the beat:
// a partial row can be accepted into the assembly register, while a row-completing beat requires
// the selected operand store's `wr_ready_o` (which is low while a buffer is not FREE/FILLING or
// while the store is busy). The DMA therefore stalls on an ACTIVE panel until the MXU releases
// it, and no byte is dropped. On an error the adapter accepts and discards the remaining beats
// until the transfer ends, pulse-aborts the store and keeps `idle_o` low until the fill is gone.

`ifndef SXRV_MX_FEED_SV
`define SXRV_MX_FEED_SV

module sxrv_mx_feed #(
    parameter int unsigned N          = 8,
    parameter int unsigned KM         = 8,
    parameter int unsigned BYTES      = 64,
    parameter int unsigned ADDR_W     = 32,
    parameter logic [ADDR_W-1:0] PANEL_BASE = ADDR_W'(32'h4000_0000)
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // ------------------------------------------------------------------ DMA destination tap
    input  logic                        dst_valid_i,
    output logic                        dst_ready_o,
    input  logic                        dst_last_i,
    input  logic [ADDR_W-1:0]           dst_addr_i,
    input  logic [BYTES*8-1:0]          dst_data_i,
    input  logic [BYTES-1:0]            dst_strb_i,
    input  logic                        dst_err_i,
    input  logic                        dst_fault_i,
    output logic                        dst_idle_o,
    // Stream metadata and cleanup. `fill_meta_i` describes the panel currently being written
    // when the fill comes from the stream producer; `panel_meta_o` returns the metadata latched
    // per physical buffer so the group manager can identify the logical K-block in each panel.
    input  sxrv_pkg::mxstream_panel_meta_t fill_meta_i,
    input  logic                        clear_ready_i,
    output sxrv_pkg::mxstream_panel_meta_t panel_meta_o [4],
    // ------------------------------------------------------------------ A panel write
    output logic                        a_wr_en_o,
    output logic                        a_wr_start_o,
    output logic                        a_wr_commit_o,
    output logic                        a_wr_panel_o,
    output logic [$clog2(KM)-1:0]       a_wr_step_o,
    output logic [N-1:0][31:0]          a_wr_data_o,
    input  logic                        a_wr_ready_i,
    // ------------------------------------------------------------------ B panel write
    output logic                        b_wr_en_o,
    output logic                        b_wr_start_o,
    output logic                        b_wr_commit_o,
    output logic                        b_wr_panel_o,
    output logic [$clog2(KM)-1:0]       b_wr_step_o,
    output logic [N-1:0][31:0]          b_wr_data_o,
    input  logic                        b_wr_ready_i,
    // ------------------------------------------------------------------ unit sideband
    input  logic                        panel_claim_valid_i,
    input  logic                        panel_claim_panel_i,
    input  logic                        panel_release_valid_i,
    input  logic                        panel_release_panel_i,
    // A killed speculative consumer returns its panel to READY without releasing it; the
    // producer's committed panel stays available for the replay.
    input  logic                        panel_cancel_valid_i,
    input  logic                        panel_cancel_panel_i,
    output logic                        abort_o,
    // ------------------------------------------------------------------ observation
    output logic [3:0][2:0]             panel_state_o,
    output logic [31:0]                 perf_commits_o,
    output logic [31:0]                 perf_aborts_o,
    output logic [31:0]                 perf_stalls_o
);

  localparam int unsigned ROW_BYTES = 4 * N;
  localparam int unsigned ROW_SHIFT = (ROW_BYTES > 1) ? $clog2(ROW_BYTES) : 1;
  localparam int unsigned STEP_W    = (KM > 1) ? $clog2(KM) : 1;
  localparam int unsigned PACK_MAX_BYTES = KM * N;
  localparam int unsigned PLW       = $clog2(PACK_MAX_BYTES + 1);
  localparam int unsigned LOG_N     = (N > 1) ? $clog2(N) : 1;
  localparam int unsigned PW_COUNT  = $clog2(KM + 1);

  localparam logic [2:0] FS_FREE    = 3'd0;
  localparam logic [2:0] FS_FILL    = 3'd1;
  localparam logic [2:0] FS_READY   = 3'd2;
  localparam logic [2:0] FS_ACTIVE  = 3'd3;
  localparam logic [2:0] FS_RELEASE = 3'd4;

  logic [3:0][2:0]          st_q;
  sxrv_pkg::mxstream_panel_meta_t meta_q [4];
  for (genvar ms = 0; ms < 4; ms++) begin : gen_meta_out
    assign panel_meta_o[ms] = meta_q[ms];
  end
  logic                     row_partial_q;
  logic [N-1:0][31:0]       row_buf_q;
  logic [1:0]               row_buf_buf_q;
  logic [STEP_W-1:0]        row_buf_step_q;
  logic [3:0]               panel_started_q;
  logic                     discard_q;
  logic                     err_q;
  logic [31:0]              commits_q, aborts_q, stalls_q;
  // Packed INT8 delivery: bytes arrive in the +0x1000 panel window, one contiguous byte stream
  // per panel, and are expanded to one live byte per 32-bit word when the transfer ends.
  logic [PACK_MAX_BYTES-1:0][7:0] pack_buf_q;
  logic [PLW-1:0]           pack_len_q;
  logic                     pack_emit_q;
  logic [STEP_W-1:0]        pack_emit_step_q;
  logic [PW_COUNT-1:0]      pack_steps_q;
  logic [1:0]               pack_buf_sel_q;
  logic                     pack_op_q, pack_panel_q;
  logic [9:0]               pack_addr_off_c;
  logic                     packed_c;
  logic [PLW-1:0]           pack_new_len_c;
  logic [N-1:0][31:0]       pack_emit_data_c;
  logic                     pack_beat_c;
  logic                     pack_emit_fire_c;
  logic                     pack_last_step_c;

  // ------------------------------------------------------------------ address decode
  logic [ADDR_W-1:0]        offset_c;
  logic [1:0]               buf_c;
  logic                     op_c;
  logic                     panel_c;
  logic [STEP_W-1:0]        step_c;
  logic [ROW_SHIFT-1:0]     byte_in_row_c;
  logic                     row_completes_c;
  logic [2:0]               tgt_state_c;
  logic                     normal_c;
  logic                     state_ok_c;
  logic                     start_c;
  logic                     commit_c;
  logic                     emit_c;
  logic                     partial_c;
  logic                     sel_ready_c;
  logic [N-1:0][31:0]       row_full_c;
  logic                     any_fill_c;

  always_comb begin
    offset_c       = dst_addr_i - PANEL_BASE;
    pack_addr_off_c = offset_c[9:0];
    packed_c       = offset_c[12];
    buf_c          = offset_c[11:10];
    op_c           = offset_c[11];
    panel_c        = offset_c[10];
    step_c         = STEP_W'(offset_c[9:0] >> ROW_SHIFT);
    byte_in_row_c  = offset_c[ROW_SHIFT-1:0];
    row_completes_c= (int'(byte_in_row_c) + BYTES >= ROW_BYTES);
  end

  // Assemble the row from the partial buffer (when one exists) and the bytes this beat strobes.
  // Bytes beyond the panel row are ignored; a short row (for example BYTES > ROW_BYTES) is
  // zero-padded rather than inheriting the upper bus lanes.
  always_comb begin
    row_full_c = row_partial_q ? row_buf_q : '0;
    for (int unsigned b = 0; b < BYTES; b++) begin
      automatic int unsigned idx;
      idx = int'(byte_in_row_c) + b;
      if (dst_strb_i[b] && (idx < ROW_BYTES))
        row_full_c[idx / 4][(idx % 4) * 8 +: 8] = dst_data_i[b * 8 +: 8];
    end
  end

  assign tgt_state_c = st_q[buf_c];
  assign normal_c    = !discard_q && !err_q && !dst_err_i && !dst_fault_i;
  assign state_ok_c  = (tgt_state_c == FS_FREE) || (tgt_state_c == FS_FILL);
  assign start_c     = (tgt_state_c == FS_FREE) ||
                       ((tgt_state_c == FS_FILL) && !panel_started_q[buf_c]);
  assign commit_c    = dst_last_i;
  assign sel_ready_c = op_c ? b_wr_ready_i : a_wr_ready_i;

  assign dst_ready_o = !normal_c ? 1'b1
                      : packed_c  ? (!pack_emit_q && state_ok_c)
                      :             (state_ok_c && (row_completes_c ? sel_ready_c : 1'b1));
  assign emit_c      = dst_valid_i && dst_ready_o && normal_c && !packed_c && row_completes_c;
  assign partial_c   = dst_valid_i && dst_ready_o && normal_c && !packed_c && !row_completes_c;
  assign pack_beat_c = dst_valid_i && dst_ready_o && normal_c && packed_c;

  // Count the valid packed bytes of this beat (within one panel buffer) and append to the count
  // of the transfer so far. A fresh panel starts from zero, a continuation adds.
  always_comb begin
    int unsigned cnt;
    cnt = 0;
    for (int unsigned b = 0; b < BYTES; b++) begin
      automatic int unsigned idx;
      idx = int'(pack_addr_off_c) + b;
      if (dst_strb_i[b] && (idx < PACK_MAX_BYTES)) cnt++;
    end
    if (tgt_state_c == FS_FREE)
      pack_new_len_c = PLW'(cnt);
    else
      pack_new_len_c = pack_len_q + PLW'(cnt);
  end

  // Expand one packed step into N 32-bit words with the byte in lane 0 (upper lanes zero, as
  // the INT8 FEDP reads all four bytes and the other three must be a zero product).
  always_comb begin
    for (int unsigned w = 0; w < N; w++) begin
      automatic int unsigned idx;
      idx = int'(pack_emit_step_q) * N + w;
      pack_emit_data_c[w] = {24'd0, pack_buf_q[(idx < PACK_MAX_BYTES) ? idx : 0]};
    end
  end

  assign pack_emit_fire_c = pack_emit_q && (pack_op_q ? b_wr_ready_i : a_wr_ready_i);
  assign pack_last_step_c = pack_emit_q && (pack_steps_q != '0) &&
                            (int'(pack_emit_step_q) == (int'(pack_steps_q) - 1));

  always_comb begin
    a_wr_en_o     = 1'b0;
    a_wr_start_o  = 1'b0;
    a_wr_commit_o = 1'b0;
    a_wr_panel_o  = panel_c;
    a_wr_step_o   = step_c;
    a_wr_data_o   = row_full_c;
    b_wr_en_o     = 1'b0;
    b_wr_start_o  = 1'b0;
    b_wr_commit_o = 1'b0;
    b_wr_panel_o  = panel_c;
    b_wr_step_o   = step_c;
    b_wr_data_o   = row_full_c;
    if (pack_emit_q) begin
      if (!pack_op_q) begin
        a_wr_en_o     = 1'b1;
        a_wr_start_o  = (pack_emit_step_q == '0);
        a_wr_commit_o = pack_last_step_c;
        a_wr_panel_o  = pack_panel_q;
        a_wr_step_o   = pack_emit_step_q;
        a_wr_data_o   = pack_emit_data_c;
      end else begin
        b_wr_en_o     = 1'b1;
        b_wr_start_o  = (pack_emit_step_q == '0);
        b_wr_commit_o = pack_last_step_c;
        b_wr_panel_o  = pack_panel_q;
        b_wr_step_o   = pack_emit_step_q;
        b_wr_data_o   = pack_emit_data_c;
      end
    end else if (dst_valid_i && normal_c && !packed_c && row_completes_c && state_ok_c) begin
      if (!op_c) begin
        a_wr_en_o     = 1'b1;
        a_wr_start_o  = start_c;
        a_wr_commit_o = commit_c;
      end else begin
        b_wr_en_o     = 1'b1;
        b_wr_start_o  = start_c;
        b_wr_commit_o = commit_c;
      end
    end
  end

  always_comb begin
    any_fill_c = 1'b0;
    for (int unsigned s = 0; s < 4; s++)
      if (st_q[s] == FS_FILL) any_fill_c = 1'b1;
  end

  assign abort_o    = dst_err_i || dst_fault_i;
  assign dst_idle_o = !any_fill_c && !row_partial_q && !discard_q && !err_q && !pack_emit_q;
  assign panel_state_o = st_q;

  // ------------------------------------------------------------------ state
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      st_q                  <= '0;
      for (int unsigned s = 0; s < 4; s++) meta_q[s] <= '0;
      row_partial_q         <= 1'b0;
      row_buf_q             <= '0;
      row_buf_buf_q         <= '0;
      row_buf_step_q        <= '0;
      panel_started_q       <= '0;
      discard_q             <= 1'b0;
      err_q                 <= 1'b0;
      pack_buf_q            <= '0;
      pack_len_q            <= '0;
      pack_emit_q           <= 1'b0;
      pack_emit_step_q      <= '0;
      pack_steps_q          <= '0;
      pack_buf_sel_q        <= '0;
      pack_op_q             <= 1'b0;
      pack_panel_q          <= 1'b0;
      commits_q             <= '0;
      aborts_q              <= '0;
      stalls_q              <= '0;
    end else begin
      // A released buffer is held out of allocation for one cycle, then becomes FREE, and its
      // logical block metadata is discarded with it.
      for (int unsigned s = 0; s < 4; s++)
        if (st_q[s] == FS_RELEASE) begin
          st_q[s]   <= FS_FREE;
          meta_q[s] <= '0;
        end
      // Stream abort/wait cleanup: READY buffers have no consumer and return to FREE. An ACTIVE
      // panel belongs to a live consumer and is left to its normal release path.
      if (clear_ready_i) begin
        for (int unsigned s = 0; s < 4; s++)
          if (st_q[s] == FS_READY) begin
            st_q[s]   <= FS_FREE;
            meta_q[s] <= '0;
          end
      end

      // Error handling: abort every partial fill and swallow the rest of the transfer. The
      // store's FILL state is dropped by the abort pulse through the unit. A descriptor fault
      // clears the discard latch because there will be no more beats.
      if (dst_err_i) begin
        err_q           <= 1'b1;
        row_partial_q   <= 1'b0;
        panel_started_q <= '0;
        pack_len_q      <= '0;
        pack_emit_q     <= 1'b0;
        pack_emit_step_q<= '0;
        pack_steps_q    <= '0;
        for (int unsigned s = 0; s < 4; s++)
          if (st_q[s] == FS_FILL) begin
            st_q[s] <= FS_FREE;
            meta_q[s] <= '0;
          end
        if (dst_valid_i && !dst_last_i) discard_q <= 1'b1;
      end
      if (dst_fault_i) begin
        err_q           <= 1'b0;
        discard_q       <= 1'b0;
        row_partial_q   <= 1'b0;
        panel_started_q <= '0;
        pack_len_q      <= '0;
        pack_emit_q     <= 1'b0;
        pack_emit_step_q<= '0;
        pack_steps_q    <= '0;
        for (int unsigned s = 0; s < 4; s++)
          if (st_q[s] == FS_FILL) begin
            st_q[s] <= FS_FREE;
            meta_q[s] <= '0;
          end
      end

      // Capture the stream identity when a fill starts on a FREE buffer. Subsequent beats of
      // the same row/fill keep it; returning to FREE clears it above.
      if ((emit_c || partial_c) && (tgt_state_c == FS_FREE) && normal_c)
        meta_q[buf_c] <= fill_meta_i;

      // Normal beat handshakes.
      if (emit_c) begin
        row_partial_q <= 1'b0;
        if (dst_last_i) begin
          st_q[buf_c]            <= FS_READY;
          panel_started_q[buf_c] <= 1'b0;
        end else begin
          st_q[buf_c] <= FS_FILL;
          if (start_c) panel_started_q[buf_c] <= 1'b1;
        end
      end else if (partial_c) begin
        row_buf_q             <= row_full_c;
        row_buf_buf_q         <= buf_c;
        row_buf_step_q        <= step_c;
        row_partial_q         <= 1'b1;
        st_q[buf_c]           <= FS_FILL;
      end

      // Packed input beats fill the byte buffer; the expansion into panel steps starts after
      // the transfer's last beat has landed.
      if (pack_beat_c) begin
        if ((tgt_state_c == FS_FREE) && normal_c)
          meta_q[buf_c] <= fill_meta_i;
        for (int unsigned b = 0; b < BYTES; b++) begin
          automatic int unsigned idx;
          idx = int'(pack_addr_off_c) + b;
          if (dst_strb_i[b] && (idx < PACK_MAX_BYTES))
            pack_buf_q[idx] <= dst_data_i[b*8 +: 8];
        end
        if (tgt_state_c == FS_FREE) begin
          st_q[buf_c]     <= FS_FILL;
          pack_buf_sel_q  <= buf_c;
          pack_op_q       <= op_c;
          pack_panel_q    <= panel_c;
        end
        pack_len_q <= pack_new_len_c;
        if (dst_last_i) begin
          pack_steps_q    <= PW_COUNT'(int'(pack_new_len_c) >> LOG_N);
          pack_emit_step_q<= '0;
          pack_emit_q     <= 1'b1;
        end
      end

      if (pack_emit_fire_c) begin
        if (pack_last_step_c) begin
          st_q[pack_buf_sel_q] <= FS_READY;
          pack_emit_q          <= 1'b0;
          pack_emit_step_q     <= '0;
          pack_len_q           <= '0;
        end else begin
          pack_emit_step_q <= pack_emit_step_q + STEP_W'(1);
        end
      end

      // Discard remaining beats after an error until the final beat arrives.
      if (dst_valid_i && dst_ready_o && (discard_q || err_q || dst_err_i || dst_fault_i)) begin
        if (dst_last_i) begin
          discard_q <= 1'b0;
          err_q     <= 1'b0;
        end else begin
          discard_q <= 1'b1;
        end
      end

      // Panel ownership from the unit. Both operand stores for a claimed panel move to ACTIVE
      // together because a pass is only accepted when both were READY.
      if (panel_claim_valid_i) begin
        if (st_q[{1'b0, panel_claim_panel_i}] == FS_READY)
          st_q[{1'b0, panel_claim_panel_i}] <= FS_ACTIVE;
        if (st_q[{1'b1, panel_claim_panel_i}] == FS_READY)
          st_q[{1'b1, panel_claim_panel_i}] <= FS_ACTIVE;
      end
      if (panel_release_valid_i) begin
        if (st_q[{1'b0, panel_release_panel_i}] == FS_ACTIVE)
          st_q[{1'b0, panel_release_panel_i}] <= FS_RELEASE;
        if (st_q[{1'b1, panel_release_panel_i}] == FS_ACTIVE)
          st_q[{1'b1, panel_release_panel_i}] <= FS_RELEASE;
      end
      if (panel_cancel_valid_i) begin
        if (st_q[{1'b0, panel_cancel_panel_i}] == FS_ACTIVE)
          st_q[{1'b0, panel_cancel_panel_i}] <= FS_READY;
        if (st_q[{1'b1, panel_cancel_panel_i}] == FS_ACTIVE)
          st_q[{1'b1, panel_cancel_panel_i}] <= FS_READY;
      end

      if ((emit_c && dst_last_i) ||
          (pack_emit_fire_c && pack_last_step_c))
        commits_q <= commits_q + 32'd1;
      if (abort_o)              aborts_q  <= aborts_q + 32'd1;
      if (dst_valid_i && !dst_ready_o) stalls_q <= stalls_q + 32'd1;
    end
  end

  assign perf_commits_o = commits_q;
  assign perf_aborts_o  = aborts_q;
  assign perf_stalls_o  = stalls_q;

  // ------------------------------------------------------------------ checks
  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni) begin
      if (emit_c && !row_partial_q && (byte_in_row_c != '0))
        $fatal(1, "sxrv_mx_feed: row-completing beat at offset %0d without a partial row",
               byte_in_row_c);
      if (emit_c && row_partial_q &&
          ((buf_c != row_buf_buf_q) || (step_c != row_buf_step_q)))
        $fatal(1, "sxrv_mx_feed: row-completing beat changed buffer or step in mid-row");
      if (emit_c && !state_ok_c && !discard_q && !err_q)
        $fatal(1, "sxrv_mx_feed: operand beat for a buffer that is not FREE/FILLING");
    end
  end
  // synopsys translate_on

endmodule

`endif // SXRV_MX_FEED_SV
