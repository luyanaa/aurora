// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Matrix operand streaming frontend: the DMA destination adapter and panel-state owner.
//
// The operand panel store inside `sxrv_mxu` is a pair of ping-pong buffers with a producer
// interface and a consumer interface. What it does not have is a way to receive DMA beats:
// `sxrv_dma` produces one byte-strobed beat per cycle and the panel store consumes one whole
// N-word row per beat. This module is the adapter between those two contracts and the owner of
// the panel lifecycle the report calls FREE, FILLING, READY and ACTIVE (with a conservative
// RELEASE encoding kept for stale consumers; a release now lowers directly to FREE).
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
// pulses move READY -> ACTIVE -> FREE directly. The store releases its epoch-idle on the same
// edge, and the group's consume_seq/epoch has already advanced by then, so no extra release
// holding cycle is needed.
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
    // End of one descriptor row. Packed pair descriptors write A on row 0 and B on row 1, so
    // the feed commits each packed buffer at its own row end, not only at transfer end.
    input  logic                        dst_eol_i,
    input  logic [ADDR_W-1:0]           dst_addr_i,
    input  logic [BYTES*8-1:0]          dst_data_i,
    input  logic [BYTES-1:0]            dst_strb_i,
    input  logic                        dst_err_i,
    input  logic                        dst_fault_i,
    output logic                        dst_idle_o,
    // Write-side idle: all beats of the transfer have been consumed by the feed, but emitters
    // may still be unpacking completed buffers into the operand stores. The matrix-stream
    // auxiliary path uses this to release the DMA engine while unpack continues.
    output logic                        dst_wr_idle_o,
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
    output logic                        a_wr1_en_o,
    output logic [$clog2(KM)-1:0]       a_wr1_step_o,
    output logic [N-1:0][31:0]          a_wr1_data_o,
    input  logic                        a_wr_ready_i,
    // ------------------------------------------------------------------ B panel write
    output logic                        b_wr_en_o,
    output logic                        b_wr_start_o,
    output logic                        b_wr_commit_o,
    output logic                        b_wr_panel_o,
    output logic [$clog2(KM)-1:0]       b_wr_step_o,
    output logic [N-1:0][31:0]          b_wr_data_o,
    output logic                        b_wr1_en_o,
    output logic [$clog2(KM)-1:0]       b_wr1_step_o,
    output logic [N-1:0][31:0]          b_wr1_data_o,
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
    // ------------------------------------------------------------------ VRF bypass panel fill
    // The MXU's VRF -> panel transfer presents panel beats here. The feed stays the single
    // owner of `st_q` and of the operand write port: it grants a start only on a FREE buffer
    // whose sibling on the same operand is not being filled, blocks the DMA destination path
    // while the bypass is offering or owning a fill, and returns the buffer to FREE on an
    // explicit abort (a killed transfer). The MXU pulses the matching operand store's fill
    // flush; no second write port is added.
    input  logic                        byp_valid_i,
    output logic                        byp_ready_o,
    input  logic                        byp_operand_i,
    input  logic                        byp_panel_i,
    input  logic [$clog2(KM)-1:0]       byp_step_i,
    input  logic [N-1:0][31:0]          byp_data_i,
    input  logic                        byp_start_i,
    input  logic                        byp_commit_i,
    input  logic                        byp1_valid_i,
    input  logic [$clog2(KM)-1:0]       byp1_step_i,
    input  logic [N-1:0][31:0]          byp1_data_i,
    input  logic                        byp_abort_i,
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

  localparam logic [2:0] FS_FREE    = sxrv_pkg::MX_PANEL_FREE;
  localparam logic [2:0] FS_FILL    = sxrv_pkg::MX_PANEL_FILL;
  localparam logic [2:0] FS_READY   = sxrv_pkg::MX_PANEL_READY;
  localparam logic [2:0] FS_ACTIVE  = sxrv_pkg::MX_PANEL_ACTIVE;
  // Conservative encoding kept for stale external drivers; the normal release path lands in
  // FREE directly.
  localparam logic [2:0] FS_RELEASE = sxrv_pkg::MX_PANEL_RELEASE;

  logic [3:0][2:0]          st_q;
  // Buffers a VRF->panel transfer opened and still owns. At most one bit is ever set: the
  // bypass engine moves one panel at a time, and [3:0] mirrors `st_q`. This is what lets a
  // killed transfer return only its own buffer to FREE, and lets the DMA path be held off
  // while the bypass holds the write port.
  logic [3:0]               byp_own_q;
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
  // Packed INT8 delivery: bytes arrive in the +0x1000 window and each physical panel has its
  // own byte buffer so a row can be unpacked while the next A/B row is still arriving. Completed
  // rows queue in order and the single unpack emitter walks one step per cycle into the A or B
  // operand store.
  logic [4*PACK_MAX_BYTES-1:0][7:0] pack_buf_q;
  logic [PLW-1:0]           pack_len_q [4];
  logic [3:0]               pack_rcv_q;
  // Packed row completion (end-of-line) and in-flight ownership per physical buffer. The
  // unpack emitter may start as soon as complete steps exist, before the row's final beat,
  // but it commits only after `pack_eol_q` says the row is whole.
  logic [3:0]               pack_eol_q;
  logic [3:0]               pack_inflight_q;
  // Separate ordered queues for the A and B physical panels. Each operand has its own operand
  // store and write port, so two independent emitters can unpack A and B concurrently at one
  // step per cycle each.
  logic                     pack_pend_a_fifo_q [2];
  logic                     pack_pend_b_fifo_q [2];
  logic                     pack_pend_a_wr_q, pack_pend_a_rd_q;
  logic                     pack_pend_b_wr_q, pack_pend_b_rd_q;
  logic [1:0]               pack_pend_a_cnt_q, pack_pend_b_cnt_q;
  logic                     emit_a_active_q, emit_b_active_q;
  logic [STEP_W-1:0]        emit_a_step_q, emit_b_step_q;
  logic                     emit_a_panel_q, emit_b_panel_q;
  logic [1:0]               emit_a_buf_c, emit_b_buf_c;
  logic                     emit_a_sel_panel_c, emit_b_sel_panel_c;
  logic                     emit_a_valid_c, emit_b_valid_c;
  logic [STEP_W-1:0]        emit_a_step_c, emit_b_step_c;
  logic [PW_COUNT-1:0]      emit_a_steps_c, emit_b_steps_c;
  logic                     emit_a_last_c, emit_b_last_c;
  logic                     emit_a_fire_c, emit_b_fire_c;
  logic                     emit_a_commit_c, emit_b_commit_c;
  logic                     emit_a_pair_c, emit_b_pair_c;
  logic                     pop_a_c, pop_b_c;
  logic                     push_a_c, push_b_c;
  logic [9:0]               pack_addr_off_c;
  logic                     packed_c;
  logic [PLW-1:0]           pack_new_len_c;
  logic [N-1:0][31:0]       pack_emit_a_data_c, pack_emit_b_data_c;
  logic [N-1:0][31:0]       pack_emit_a_data1_c, pack_emit_b_data1_c;
  logic                     pack_beat_c, pack_eol_c;
  logic                     pack_buf_busy_c;
  logic [3:0]               pend_set_c, pend_clr_c;
  logic [2:0]               commit_inc_c;
  logic                     pack_start_c;
  logic                     err_now_c;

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
  // Bypass admission and DMA hold-off. `byp_blocks_dma_c` is the single arbitration point:
  // while a bypass beat is offered or a bypass fill is open, the DMA destination path and the
  // packed emitter are stalled, so the bypass is the only writer of the operand write port.
  logic [1:0]               byp_buf_c, byp_sib_c;
  logic                     byp_state_ok_c;
  logic                     byp_store_ready_c;
  logic                     byp_fire_c;
  logic                     byp_blocks_dma_c;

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

  // Bypass handshake. A start beat is admitted only on a FREE buffer whose sibling panel of
  // the same operand is not filling: that is what guarantees a later kill flush of this
  // operand store cannot touch a DMA-owned panel. Continuation beats require the buffer this
  // transfer opened. The operand store's own ready is checked too, because the bypass drives
  // the same `a_wr_*`/`b_wr_*` handshake as the DMA emitters and the store's ready is the
  // authority on whether a write will land.
  assign byp_buf_c = {byp_operand_i, byp_panel_i};
  assign byp_sib_c = {byp_operand_i, ~byp_panel_i};
  always_comb begin
    if (byp_start_i)
      byp_state_ok_c = (st_q[byp_buf_c] == FS_FREE) &&
                       (st_q[byp_sib_c] != FS_FILL);
    else
      byp_state_ok_c = byp_own_q[byp_buf_c] && (st_q[byp_buf_c] == FS_FILL);
  end
  assign byp_store_ready_c = byp_operand_i ? b_wr_ready_i : a_wr_ready_i;
  assign byp_ready_o = !clear_ready_i && !err_now_c && !byp_abort_i &&
                       byp_state_ok_c && byp_store_ready_c;
  assign byp_fire_c  = byp_valid_i && byp_ready_o;
  assign byp_blocks_dma_c = byp_valid_i || (|byp_own_q);

  assign pack_buf_busy_c = pack_inflight_q[buf_c] ||
                           (emit_a_active_q && (emit_a_buf_c == buf_c)) ||
                           (emit_b_active_q && (emit_b_buf_c == buf_c));
  // A packed fill accepts continuation beats directly into its byte buffer even while the
  // emitter is draining earlier steps; only a buffer whose row already ended waits for the
  // emitter to publish READY. A fresh row still needs the buffer free and no old unpack owner.
  // The bypass takes priority over every DMA destination beat: a descriptor aimed at a panel
  // the bypass owns is stalled here exactly as it is for a READY/ACTIVE panel.
  assign dst_ready_o = !normal_c ? 1'b1
                      : byp_blocks_dma_c ? 1'b0
                      : packed_c  ? ((tgt_state_c == FS_FILL) ? !pack_eol_q[buf_c]
                                     : ((tgt_state_c == FS_FREE) && !pack_buf_busy_c))
                      :             (state_ok_c && (row_completes_c ? sel_ready_c : 1'b1));
  assign emit_c      = dst_valid_i && dst_ready_o && normal_c && !packed_c && row_completes_c;
  assign partial_c   = dst_valid_i && dst_ready_o && normal_c && !packed_c && !row_completes_c;
  assign pack_beat_c = dst_valid_i && dst_ready_o && normal_c && packed_c;
  assign pack_eol_c  = pack_beat_c && dst_eol_i;
  assign pack_start_c = pack_beat_c && (tgt_state_c == FS_FREE);
  assign err_now_c    = dst_err_i || dst_fault_i;

  // Count the valid packed bytes of this beat (within one panel buffer) and append to the count
  // of that buffer so far. A fresh buffer starts from zero, a continuation adds.
  always_comb begin
    int unsigned cnt;
    logic [PLW-1:0] base;
    cnt = 0;
    for (int unsigned b = 0; b < BYTES; b++) begin
      automatic int unsigned idx;
      idx = int'(pack_addr_off_c) + b;
      if (dst_strb_i[b] && (idx < PACK_MAX_BYTES)) cnt++;
    end
    base = (tgt_state_c == FS_FREE) ? '0 : pack_len_q[buf_c];
    pack_new_len_c = base + PLW'(cnt);
  end

  // Select each active emitter or the next pending buffer of its operand. When idle the first
  // step is presented combinationally, so a queued row starts without an extra setup cycle.
  always_comb begin
    emit_a_sel_panel_c = emit_a_active_q ? emit_a_panel_q :
                         pack_pend_a_fifo_q[pack_pend_a_rd_q];
    emit_a_buf_c       = {1'b0, emit_a_sel_panel_c};
    emit_a_step_c      = emit_a_active_q ? emit_a_step_q : '0;
    emit_a_steps_c     = PW_COUNT'(int'(pack_len_q[emit_a_buf_c]) >> LOG_N);
    // Before the row's EOL arrives, keep the newest complete step in reserve: it may be the
    // last step, and a commit cannot be guessed. Earlier steps are safe to write immediately.
    emit_a_valid_c     = !clear_ready_i && !err_now_c && !byp_blocks_dma_c &&
                         (emit_a_active_q || (pack_pend_a_cnt_q != '0)) &&
                         (int'(emit_a_step_c) < int'(emit_a_steps_c)) &&
                         (pack_eol_q[emit_a_buf_c] ||
                          ((int'(emit_a_step_c) + 1) < int'(emit_a_steps_c)));
    // Two adjacent steps fit in one write only when both are safe: with EOL known the pair must
    // end at or before the last step; before EOL it must leave the newest complete step reserved.
    emit_a_pair_c      = emit_a_valid_c &&
                         (pack_eol_q[emit_a_buf_c] ?
                          ((int'(emit_a_step_c) + 2) <= int'(emit_a_steps_c)) :
                          ((int'(emit_a_step_c) + 2) < int'(emit_a_steps_c)));
    emit_a_last_c      = emit_a_valid_c && pack_eol_q[emit_a_buf_c] &&
                         (emit_a_pair_c ?
                          ((int'(emit_a_step_c) + 2) == int'(emit_a_steps_c)) :
                          ((int'(emit_a_step_c) + 1) == int'(emit_a_steps_c)));

    emit_b_sel_panel_c = emit_b_active_q ? emit_b_panel_q :
                         pack_pend_b_fifo_q[pack_pend_b_rd_q];
    emit_b_buf_c       = {1'b1, emit_b_sel_panel_c};
    emit_b_step_c      = emit_b_active_q ? emit_b_step_q : '0;
    emit_b_steps_c     = PW_COUNT'(int'(pack_len_q[emit_b_buf_c]) >> LOG_N);
    emit_b_valid_c     = !clear_ready_i && !err_now_c && !byp_blocks_dma_c &&
                         (emit_b_active_q || (pack_pend_b_cnt_q != '0)) &&
                         (int'(emit_b_step_c) < int'(emit_b_steps_c)) &&
                         (pack_eol_q[emit_b_buf_c] ||
                          ((int'(emit_b_step_c) + 1) < int'(emit_b_steps_c)));
    emit_b_pair_c      = emit_b_valid_c &&
                         (pack_eol_q[emit_b_buf_c] ?
                          ((int'(emit_b_step_c) + 2) <= int'(emit_b_steps_c)) :
                          ((int'(emit_b_step_c) + 2) < int'(emit_b_steps_c)));
    emit_b_last_c      = emit_b_valid_c && pack_eol_q[emit_b_buf_c] &&
                         (emit_b_pair_c ?
                          ((int'(emit_b_step_c) + 2) == int'(emit_b_steps_c)) :
                          ((int'(emit_b_step_c) + 1) == int'(emit_b_steps_c)));
  end
  assign emit_a_fire_c   = emit_a_valid_c && a_wr_ready_i;
  assign emit_b_fire_c   = emit_b_valid_c && b_wr_ready_i;
  assign emit_a_commit_c = emit_a_fire_c && emit_a_last_c;
  assign emit_b_commit_c = emit_b_fire_c && emit_b_last_c;

  // Pending queue push/pop masks.
  always_comb begin
    pend_set_c = '0;
    pend_clr_c = '0;
    // Enqueue at the first beat so the emitter can overlap its drain with the rest of the row.
    push_a_c   = pack_start_c && !buf_c[1];
    push_b_c   = pack_start_c &&  buf_c[1];
    pop_a_c    = emit_a_fire_c && !emit_a_active_q;
    pop_b_c    = emit_b_fire_c && !emit_b_active_q;
    if (pack_start_c) pend_set_c[buf_c] = 1'b1;
    if (emit_a_commit_c) pend_clr_c[emit_a_buf_c] = 1'b1;
    if (emit_b_commit_c) pend_clr_c[emit_b_buf_c] = 1'b1;
  end

  always_comb begin
    commit_inc_c = 3'd0;
    if (emit_c && dst_last_i) commit_inc_c = commit_inc_c + 3'd1;
    if (emit_a_commit_c)      commit_inc_c = commit_inc_c + 3'd1;
    if (emit_b_commit_c)      commit_inc_c = commit_inc_c + 3'd1;
    if (byp_fire_c && byp_commit_i) commit_inc_c = commit_inc_c + 3'd1;
  end

  // Expand one packed step of each operand into N 32-bit words with the byte in lane 0 (upper
  // lanes zero, as the INT8 FEDP reads all four bytes and the other three must be a zero product).
  always_comb begin
    for (int unsigned w = 0; w < N; w++) begin
      automatic int unsigned idx;
      idx = int'(emit_a_buf_c) * PACK_MAX_BYTES + int'(emit_a_step_c) * N + w;
      pack_emit_a_data_c[w] = {24'd0, pack_buf_q[(idx < 4*PACK_MAX_BYTES) ? idx : 0]};
      idx = int'(emit_a_buf_c) * PACK_MAX_BYTES +
            (int'(emit_a_step_c) + 1) * N + w;
      pack_emit_a_data1_c[w] = {24'd0, pack_buf_q[(idx < 4*PACK_MAX_BYTES) ? idx : 0]};
      idx = int'(emit_b_buf_c) * PACK_MAX_BYTES + int'(emit_b_step_c) * N + w;
      pack_emit_b_data_c[w] = {24'd0, pack_buf_q[(idx < 4*PACK_MAX_BYTES) ? idx : 0]};
      idx = int'(emit_b_buf_c) * PACK_MAX_BYTES +
            (int'(emit_b_step_c) + 1) * N + w;
      pack_emit_b_data1_c[w] = {24'd0, pack_buf_q[(idx < 4*PACK_MAX_BYTES) ? idx : 0]};
    end
  end

  always_comb begin
    a_wr_en_o     = 1'b0;
    a_wr_start_o  = 1'b0;
    a_wr_commit_o = 1'b0;
    a_wr_panel_o  = panel_c;
    a_wr_step_o   = step_c;
    a_wr_data_o   = row_full_c;
    a_wr1_en_o    = 1'b0;
    a_wr1_step_o  = step_c;
    a_wr1_data_o  = '0;
    b_wr_en_o     = 1'b0;
    b_wr_start_o  = 1'b0;
    b_wr_commit_o = 1'b0;
    b_wr_panel_o  = panel_c;
    b_wr_step_o   = step_c;
    b_wr_data_o   = row_full_c;
    b_wr1_en_o    = 1'b0;
    b_wr1_step_o  = step_c;
    b_wr1_data_o  = '0;
    if (byp_valid_i) begin
      // Present the bypass's own start/panel/step fields even when the handshake has not yet
      // been granted: the operand store's wr_ready_o is computed from those fields, and the
      // feed's byp_ready_o (below, combinationally) needs that answer to decide the grant.
      // The store's ready does not depend on wr_valid, so this is not a loop.
      if (!byp_operand_i) begin
        a_wr_en_o     = byp_fire_c;
        a_wr_start_o  = byp_start_i;
        a_wr_commit_o = byp_commit_i;
        a_wr_panel_o  = byp_panel_i;
        a_wr_step_o   = byp_step_i;
        a_wr_data_o   = byp_data_i;
        a_wr1_en_o    = byp1_valid_i;
        a_wr1_step_o  = byp1_step_i;
        a_wr1_data_o  = byp1_data_i;
      end else begin
        b_wr_en_o     = byp_fire_c;
        b_wr_start_o  = byp_start_i;
        b_wr_commit_o = byp_commit_i;
        b_wr_panel_o  = byp_panel_i;
        b_wr_step_o   = byp_step_i;
        b_wr_data_o   = byp_data_i;
        b_wr1_en_o    = byp1_valid_i;
        b_wr1_step_o  = byp1_step_i;
        b_wr1_data_o  = byp1_data_i;
      end
    end else begin
      if (emit_a_valid_c) begin
        a_wr_en_o     = 1'b1;
        a_wr_start_o  = (emit_a_step_c == '0);
        a_wr_commit_o = emit_a_last_c;
        a_wr_panel_o  = emit_a_buf_c[0];
        a_wr_step_o   = emit_a_step_c;
        a_wr_data_o   = pack_emit_a_data_c;
        a_wr1_en_o    = emit_a_pair_c;
        a_wr1_step_o  = emit_a_step_c + STEP_W'(1);
        a_wr1_data_o  = pack_emit_a_data1_c;
      end else if (dst_valid_i && normal_c && !packed_c && row_completes_c &&
                   state_ok_c && !op_c && !byp_blocks_dma_c) begin
        a_wr_en_o     = 1'b1;
        a_wr_start_o  = start_c;
        a_wr_commit_o = commit_c;
      end
      if (emit_b_valid_c) begin
        b_wr_en_o     = 1'b1;
        b_wr_start_o  = (emit_b_step_c == '0);
        b_wr_commit_o = emit_b_last_c;
        b_wr_panel_o  = emit_b_buf_c[0];
        b_wr_step_o   = emit_b_step_c;
        b_wr_data_o   = pack_emit_b_data_c;
        b_wr1_en_o    = emit_b_pair_c;
        b_wr1_step_o  = emit_b_step_c + STEP_W'(1);
        b_wr1_data_o  = pack_emit_b_data1_c;
      end else if (dst_valid_i && normal_c && !packed_c && row_completes_c &&
                   state_ok_c && op_c && !byp_blocks_dma_c) begin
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

  // An error during a packed receive row cannot disturb a previously completed row that is
  // already being unpacked into an operand store (its FILL there must survive); only expanded
  // fills need the operand-store abort pulse. The abort counter still records every error.
  assign abort_o    = err_now_c;
  assign dst_idle_o = !any_fill_c && !row_partial_q && !discard_q && !err_q &&
                      !emit_a_active_q && !emit_b_active_q &&
                      (pack_pend_a_cnt_q == '0) && (pack_pend_b_cnt_q == '0);
  assign dst_wr_idle_o = !row_partial_q && !discard_q && !err_q;
  assign panel_state_o = st_q;

  // ------------------------------------------------------------------ state
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      st_q                  <= '0;
      byp_own_q             <= '0;
      for (int unsigned s = 0; s < 4; s++) meta_q[s] <= '0;
      row_partial_q         <= 1'b0;
      row_buf_q             <= '0;
      row_buf_buf_q         <= '0;
      row_buf_step_q        <= '0;
      panel_started_q       <= '0;
      discard_q             <= 1'b0;
      err_q                 <= 1'b0;
      pack_buf_q            <= '0;
      for (int unsigned s = 0; s < 4; s++)
        pack_len_q[s] <= '0;
      for (int unsigned s = 0; s < 2; s++) begin
        pack_pend_a_fifo_q[s] <= 1'b0;
        pack_pend_b_fifo_q[s] <= 1'b0;
      end
      pack_rcv_q            <= '0;
      pack_eol_q            <= '0;
      pack_inflight_q       <= '0;
      pack_pend_a_wr_q      <= 1'b0;
      pack_pend_a_rd_q      <= 1'b0;
      pack_pend_b_wr_q      <= 1'b0;
      pack_pend_b_rd_q      <= 1'b0;
      pack_pend_a_cnt_q     <= '0;
      pack_pend_b_cnt_q     <= '0;
      emit_a_active_q       <= 1'b0;
      emit_a_step_q         <= '0;
      emit_a_panel_q        <= 1'b0;
      emit_b_active_q       <= 1'b0;
      emit_b_step_q         <= '0;
      emit_b_panel_q        <= 1'b0;
      commits_q             <= '0;
      aborts_q              <= '0;
      stalls_q              <= '0;
    end else begin
      // A legacy FS_RELEASE encoding (if ever produced by an external driver) becomes FREE and
      // discards its logical block metadata. The normal release path lands in FREE directly.
      for (int unsigned s = 0; s < 4; s++)
        if (st_q[s] == FS_RELEASE) begin
          st_q[s]   <= FS_FREE;
          meta_q[s] <= '0;
        end
      // Error handling: abort every partial fill and swallow the rest of the transfer. The
      // store's FILL state is dropped by the abort pulse through the unit. A descriptor fault
      // clears the discard latch because there will be no more beats.
      if (dst_err_i) begin
        err_q <= 1'b1;
        if (dst_valid_i && !dst_last_i) discard_q <= 1'b1;
      end
      if (dst_fault_i) begin
        err_q     <= 1'b0;
        discard_q <= 1'b0;
      end
      // Any error drops every incomplete fill and cancels both unpack emitters. Committed
      // READY/ACTIVE panels belong to earlier completed blocks and are not touched here; a
      // stream fault will clean those up through the group's clear_ready path instead.
      if (err_now_c) begin
        row_partial_q   <= 1'b0;
        panel_started_q <= '0;
        pack_rcv_q      <= '0;
        pack_eol_q      <= '0;
        pack_inflight_q <= '0;
        for (int unsigned s = 0; s < 4; s++)
          if (st_q[s] == FS_FILL) begin
            st_q[s]       <= FS_FREE;
            meta_q[s]     <= '0;
            pack_len_q[s] <= '0;
          end
        pack_pend_a_wr_q  <= 1'b0;
        pack_pend_a_rd_q  <= 1'b0;
        pack_pend_b_wr_q  <= 1'b0;
        pack_pend_b_rd_q  <= 1'b0;
        pack_pend_a_cnt_q <= '0;
        pack_pend_b_cnt_q <= '0;
        emit_a_active_q   <= 1'b0;
        emit_a_step_q     <= '0;
        emit_a_panel_q    <= 1'b0;
        emit_b_active_q   <= 1'b0;
        emit_b_step_q     <= '0;
        emit_b_panel_q    <= 1'b0;
        byp_own_q         <= '0;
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

      // Packed input beats fill the addressed panel's own byte buffer. Each row completion
      // queues that buffer for the unpack emitter, which may run concurrently with the next
      // row's DMA beats.
      if (pack_beat_c) begin
        if (tgt_state_c == FS_FREE) begin
          meta_q[buf_c]  <= fill_meta_i;
          st_q[buf_c]    <= FS_FILL;
          pack_eol_q[buf_c] <= dst_eol_i;
        end else if (dst_eol_i) begin
          pack_eol_q[buf_c] <= 1'b1;
        end
        for (int unsigned b = 0; b < BYTES; b++) begin
          automatic int unsigned idx;
          idx = int'(buf_c) * PACK_MAX_BYTES + int'(pack_addr_off_c) + b;
          if (dst_strb_i[b] && (int'(pack_addr_off_c) + b < PACK_MAX_BYTES))
            pack_buf_q[idx] <= dst_data_i[b*8 +: 8];
        end
        pack_len_q[buf_c] <= pack_new_len_c;
        pack_rcv_q[buf_c] <= !dst_eol_i;
      end

      // VRF -> panel bypass beats. The feed admits them only through byp_ready_o above, so
      // these transitions are the mirror of the operand store's own start/commit sequence:
      // the first beat opens FS_FILL and records ownership, the closing beat publishes
      // FS_READY. `byp_abort_i` is the killed-transfer cleanup and drops only the buffer
      // this transfer opened, returning it to FREE; the operand store's matching FILL flush
      // is pulsed by the MXU, which is what keeps a DMA-owned sibling panel untouched.
      if (byp_fire_c) begin
        if (byp_commit_i) begin
          st_q[byp_buf_c]      <= FS_READY;
          byp_own_q[byp_buf_c] <= 1'b0;
          meta_q[byp_buf_c]    <= '0;
        end else if (byp_start_i) begin
          st_q[byp_buf_c]      <= FS_FILL;
          byp_own_q[byp_buf_c] <= 1'b1;
          meta_q[byp_buf_c]    <= '0;
        end
      end
      if (byp_abort_i) begin
        for (int unsigned s = 0; s < 4; s++) begin
          if (byp_own_q[s]) begin
            if (st_q[s] == FS_FILL) st_q[s] <= FS_FREE;
            byp_own_q[s] <= 1'b0;
            meta_q[s]    <= '0;
          end
        end
      end

      // Per-operand pending FIFO pushes and pops.
      if (push_a_c) begin
        pack_pend_a_fifo_q[pack_pend_a_wr_q] <= buf_c[0];
        pack_pend_a_wr_q <= ~pack_pend_a_wr_q;
      end
      if (push_b_c) begin
        pack_pend_b_fifo_q[pack_pend_b_wr_q] <= buf_c[0];
        pack_pend_b_wr_q <= ~pack_pend_b_wr_q;
      end
      if (pop_a_c) pack_pend_a_rd_q <= ~pack_pend_a_rd_q;
      if (pop_b_c) pack_pend_b_rd_q <= ~pack_pend_b_rd_q;
      if (pack_start_c || pop_a_c || pop_b_c || emit_a_commit_c || emit_b_commit_c)
        pack_inflight_q <= (pack_inflight_q & ~pend_clr_c) | pend_set_c;
      case ({push_a_c, pop_a_c})
        2'b10:   pack_pend_a_cnt_q <= pack_pend_a_cnt_q + 2'd1;
        2'b01:   pack_pend_a_cnt_q <= pack_pend_a_cnt_q - 2'd1;
        default: pack_pend_a_cnt_q <= pack_pend_a_cnt_q;
      endcase
      case ({push_b_c, pop_b_c})
        2'b10:   pack_pend_b_cnt_q <= pack_pend_b_cnt_q + 2'd1;
        2'b01:   pack_pend_b_cnt_q <= pack_pend_b_cnt_q - 2'd1;
        default: pack_pend_b_cnt_q <= pack_pend_b_cnt_q;
      endcase

      // Independent A/B unpack emitters, each one or two adjacent steps per cycle into its
      // operand store.
      if (emit_a_fire_c) begin
        if (!emit_a_active_q) begin
          if (emit_a_last_c) begin
            st_q[emit_a_buf_c]       <= FS_READY;
            pack_len_q[emit_a_buf_c] <= '0;
            pack_eol_q[emit_a_buf_c] <= 1'b0;
          end else begin
            emit_a_active_q <= 1'b1;
            emit_a_panel_q  <= emit_a_sel_panel_c;
            emit_a_step_q   <= emit_a_pair_c ? STEP_W'(2) : STEP_W'(1);
          end
        end else begin
          if (emit_a_last_c) begin
            emit_a_active_q         <= 1'b0;
            emit_a_step_q           <= '0;
            st_q[emit_a_buf_c]      <= FS_READY;
            pack_len_q[emit_a_buf_c]<= '0;
            pack_eol_q[emit_a_buf_c]<= 1'b0;
          end else begin
            emit_a_step_q <= emit_a_step_q +
                             (emit_a_pair_c ? STEP_W'(2) : STEP_W'(1));
          end
        end
      end
      if (emit_b_fire_c) begin
        if (!emit_b_active_q) begin
          if (emit_b_last_c) begin
            st_q[emit_b_buf_c]       <= FS_READY;
            pack_len_q[emit_b_buf_c] <= '0;
            pack_eol_q[emit_b_buf_c] <= 1'b0;
          end else begin
            emit_b_active_q <= 1'b1;
            emit_b_panel_q  <= emit_b_sel_panel_c;
            emit_b_step_q   <= emit_b_pair_c ? STEP_W'(2) : STEP_W'(1);
          end
        end else begin
          if (emit_b_last_c) begin
            emit_b_active_q         <= 1'b0;
            emit_b_step_q           <= '0;
            st_q[emit_b_buf_c]      <= FS_READY;
            pack_len_q[emit_b_buf_c]<= '0;
            pack_eol_q[emit_b_buf_c]<= 1'b0;
          end else begin
            emit_b_step_q <= emit_b_step_q +
                             (emit_b_pair_c ? STEP_W'(2) : STEP_W'(1));
          end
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
        if (st_q[{1'b0, panel_release_panel_i}] == FS_ACTIVE) begin
          st_q[{1'b0, panel_release_panel_i}] <= FS_FREE;
          meta_q[{1'b0, panel_release_panel_i}] <= '0;
          pack_len_q[{1'b0, panel_release_panel_i}] <= '0;
        end
        if (st_q[{1'b1, panel_release_panel_i}] == FS_ACTIVE) begin
          st_q[{1'b1, panel_release_panel_i}] <= FS_FREE;
          meta_q[{1'b1, panel_release_panel_i}] <= '0;
          pack_len_q[{1'b1, panel_release_panel_i}] <= '0;
        end
      end
      if (panel_cancel_valid_i) begin
        if (st_q[{1'b0, panel_cancel_panel_i}] == FS_ACTIVE)
          st_q[{1'b0, panel_cancel_panel_i}] <= FS_READY;
        if (st_q[{1'b1, panel_cancel_panel_i}] == FS_ACTIVE)
          st_q[{1'b1, panel_cancel_panel_i}] <= FS_READY;
      end

      // Stream abort/wait cleanup: once the producer is idle every stream-owned panel state
      // and queued unpack row returns to FREE. An ACTIVE panel belongs to a live consumer and
      // is left to its normal release path.
      if (clear_ready_i) begin
        for (int unsigned s = 0; s < 4; s++) begin
          if ((st_q[s] == FS_READY) || (st_q[s] == FS_FILL)) begin
            st_q[s]       <= FS_FREE;
            meta_q[s]     <= '0;
            pack_len_q[s] <= '0;
          end
        end
        pack_rcv_q      <= '0;
        pack_eol_q      <= '0;
        pack_inflight_q <= '0;
        pack_pend_a_wr_q  <= 1'b0;
        pack_pend_a_rd_q  <= 1'b0;
        pack_pend_b_wr_q  <= 1'b0;
        pack_pend_b_rd_q  <= 1'b0;
        pack_pend_a_cnt_q <= '0;
        pack_pend_b_cnt_q <= '0;
        emit_a_active_q   <= 1'b0;
        emit_a_step_q     <= '0;
        emit_a_panel_q    <= 1'b0;
        emit_b_active_q   <= 1'b0;
        emit_b_step_q     <= '0;
        emit_b_panel_q    <= 1'b0;
        row_partial_q   <= 1'b0;
        panel_started_q <= '0;
        discard_q       <= 1'b0;
        err_q           <= 1'b0;
        byp_own_q       <= '0;
      end

      if (commit_inc_c != 3'd0)
        commits_q <= commits_q + 32'(commit_inc_c);
      if (dst_err_i || dst_fault_i) aborts_q <= aborts_q + 32'd1;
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
