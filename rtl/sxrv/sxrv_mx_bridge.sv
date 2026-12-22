// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The Vector-Matrix Register Bridge data path (VMRB).
//
// This module is the half-tile gearbox between the matrix accumulator's 1024-bit row port
// and the vector register file's per-lane 512-bit fill/drain windows. It performs the four
// first-stage VMRB operations under the control of `sxrv_mxu` and `sxrv_mx_tilemap`:
//
//   vmread.v   committed accumulator half-tile -> a fresh VRF destination register
//   vmwrite.v  VRF source register -> a COW working accumulator version, one half-tile
//   vmzero.m   allocate a zeroed working version of an accumulator
//   vmflush.m  materialize the committed version into the accumulator's SRAM home
//
// Geometry. A 32 x 32 binary32 accumulator is 4 KiB; one half-tile (rows 0..15 or rows
// 16..31, all 32 columns) is 16 x 32 words = 2 KiB = one SEW-32 LMUL=1 register at
// VLEN = 16384. The bridge is parameterized by RM/RN and the VRF shape so the reduced
// RTL-simulation instance and the 32 x 32 die instance are the same code. The linear
// half-tile word index (row-major within the half) maps onto the vector register's
// block-interleaved lanes: lane L owns 2*ELEMS 32-bit words at SEW 32, and each fill/drain
// window carries 2*FILL_GRANS 32-bit words (8 granules at ELEN 64).
//
// Mapping. Word idx = lane*WORDS_PER_LANE + window*WINDOW_WORDS + word is written to
// fill_data[lane][word*32 +: 32] for all lanes. On the reduced simulation shape, words past
// HALF_WORDS are zero-padded so the whole destination register is filled and its readiness
// frontier is complete; at the 32 x 32 shape HALF_WORDS equals the whole register. Drain
// only requests windows that contain at least one word below HALF_WORDS, so a partial source
// register that covers the half-tile does not deadlock on unwritten tail windows.
//
// Writes are row-at-a-time through `sxrv_mx_block`'s bridge port. vmwrite first drains the
// requested half into the staging buffer, writes those rows into the tile map's COW work
// slot, and copies the *other* half from the committed source into the work slot so the
// unmodified half is preserved without touching the committed version. vmzero writes zero
// rows to the work slot. vmflush reads the committed shadow rows and writes them back to the
// banked SRAM home, then tells the tile map that the home is now authoritative. vmread only
// reads the committed mapping; it never writes SRAM and generates no AXI traffic.
//
// The staging buffer is intentionally explicit: the row port delivers RN words per cycle
// and the VRF fill/drain port consumes/produces one window per lane per cycle, so a full
// half-tile buffer makes the width conversion independent of the row schedule and lets the
// read and write phases pipeline at one row per cycle. A kill clears the transfer without
// publishing anything; the committed version is not touched by an unfinished bridge op.

`ifndef SXRV_MX_BRIDGE_SV
`define SXRV_MX_BRIDGE_SV

module sxrv_mx_bridge #(
    parameter int unsigned RM    = 32,
    parameter int unsigned RN    = 32,
    parameter int unsigned LANES = sxrv_pkg::SIM_LANES,
    parameter int unsigned ELEMS = sxrv_pkg::VL_ELEMS / LANES,
    parameter int unsigned REGS  = sxrv_pkg::VRF_REGS,
    parameter int unsigned NSLOT = 2
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    input  logic                        flush_i,
    // ------------------------------------------------------------------ command
    input  logic                        cmd_valid_i,
    output logic                        cmd_ready_o,
    input  sxrv_mx_pkg::mx_br_op_e      cmd_op_i,
    input  logic [2:0]                  cmd_acc_id_i,
    input  logic                        cmd_half_i,
    input  logic [$clog2(REGS)-1:0]     cmd_vreg_i,
    input  logic [sxrv_pkg::IDX_W-1:0]  cmd_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0]  cmd_xid_i,
    // Source location as resolved by the tile map before the command was issued. Only
    // vmflush needs it (a committed version already in SRAM has nothing to materialize);
    // vmread/vmwrite reads already select their shadow/SRAM row path in `sxrv_mxu`.
    input  logic                        cmd_src_shadow_i,
    input  logic [$clog2(NSLOT)-1:0]    cmd_dst_slot_i,
    // ------------------------------------------------------------------ matrix row ports
    // Read from the committed source (shadow slot or banked SRAM via the MXU mux). The data
    // is registered by the block/tile read path: a request in cycle T returns data in T+1.
    output logic                        row_rd_en_o,
    output logic [$clog2(RM)-1:0]       row_rd_idx_o,
    input  logic [RN-1:0][31:0]         row_rd_data_i,
    // Write one row to the working shadow slot, the zero target, or the banked SRAM home.
    output logic                        row_wr_en_o,
    output logic                        row_wr_sram_o,
    output logic [$clog2(NSLOT)-1:0]    row_wr_slot_o,
    output logic [2:0]                  row_wr_id_o,
    output logic [$clog2(RM)-1:0]       row_wr_idx_o,
    output logic [RN-1:0][31:0]         row_wr_data_o,
    // ------------------------------------------------------------------ VRF fill (vmread)
    output logic [LANES-1:0]            fill_en_o,
    output logic [$clog2(REGS)-1:0]     fill_reg_o,
    output logic [$clog2(ELEMS)-1:0]    fill_elem_o,
    output logic [LANES-1:0][sxrv_pkg::VRF_FILL_GRANS*sxrv_pkg::ELEN_BITS-1:0] fill_data_o,
    output logic [LANES-1:0][sxrv_pkg::VRF_FILL_GRANS*sxrv_pkg::ELEN_BITS/8-1:0] fill_be_o,
    input  logic [LANES-1:0]            fill_ready_i,
    // ------------------------------------------------------------------ VRF drain (vmwrite)
    output logic [LANES-1:0]            drain_en_o,
    output logic [$clog2(REGS)-1:0]     drain_reg_o,
    output logic [$clog2(ELEMS)-1:0]    drain_elem_o,
    input  logic [LANES-1:0]            drain_valid_i,
    input  logic [LANES-1:0][sxrv_pkg::VRF_FILL_GRANS*sxrv_pkg::ELEN_BITS-1:0] drain_data_i,
    input  logic [LANES-1:0]            drain_ready_i,
    input  logic [LANES-1:0]            drain_win_ready_i,
    // ------------------------------------------------------------------ tile map / completion
    output logic                        flush_done_valid_o,
    output logic [2:0]                  flush_done_id_o,
    output logic                        busy_o,
    output logic                        done_valid_o,
    output logic [sxrv_pkg::IDX_W-1:0]  done_idx_o,
    output logic [sxrv_pkg::XID_W-1:0]  done_xid_o,
    output sxrv_mx_pkg::mx_br_op_e      done_op_o,
    // ------------------------------------------------------------------ performance counters
    // Cumulative observation counters for the bridge, reset only by `rst_ni` (a kill does not
    // erase what already happened). They break the bridge's cost into active cycles, the two VRF
    // backpressure terms, row-copy cycles and the bytes actually moved over the fill/drain ports.
    output logic [31:0]                 perf_busy_cycles_o,
    output logic [31:0]                 perf_fill_stall_o,
    output logic [31:0]                 perf_drain_stall_o,
    output logic [31:0]                 perf_copy_cycles_o,
    output logic [31:0]                 perf_bytes_o
);

  import sxrv_mx_pkg::*;

  localparam int unsigned HALF_ROWS  = RM / 2;
  localparam int unsigned HALF_WORDS = HALF_ROWS * RN;
  localparam int unsigned WORDS_PER_LANE = 2 * ELEMS;             // SEW-32 words per lane
  localparam int unsigned WINDOW_WORDS   = 2 * sxrv_pkg::VRF_FILL_GRANS; // 16 words per 512b
  localparam int unsigned NWIN       = WORDS_PER_LANE / WINDOW_WORDS;
  localparam int unsigned VEC_WORDS  = LANES * WORDS_PER_LANE;
  localparam int unsigned FILL_BITS  = sxrv_pkg::VRF_FILL_GRANS * sxrv_pkg::ELEN_BITS;
  localparam int unsigned FILL_BYTES = FILL_BITS / 8;
  localparam int unsigned REG_W      = $clog2(REGS);
  localparam int unsigned ELEM_W     = $clog2(ELEMS);
  localparam int unsigned ROW_W      = $clog2(RM);
  localparam int unsigned SB         = $clog2(NSLOT);
  localparam int unsigned WIN_W      = (NWIN > 1) ? $clog2(NWIN) : 1;
  localparam int unsigned CNT_W      = $clog2(RM + 1);

  typedef enum logic [3:0] {
    ST_IDLE     = 4'd0,
    ST_RD_ROWS  = 4'd1,   // read committed rows into the staging buffer (vmread)
    ST_FILL     = 4'd2,   // fill the VRF destination windows (vmread)
    ST_DRAIN    = 4'd3,   // drain the VRF source windows into the buffer (vmwrite)
    ST_WR_STAGE = 4'd4,   // write the selected half from the buffer to the work slot
    ST_CP_ROWS  = 4'd5,   // copy the untouched half from committed source to the work slot
    ST_ZERO     = 4'd6,   // write zero rows to the work slot (vmzero)
    ST_FL_ROWS  = 4'd7,   // copy committed shadow rows to SRAM (vmflush)
    ST_FINISH   = 4'd8    // one-cycle finish that emits the completion pulse
  } state_e;

  state_e                    state_q;
  sxrv_mx_pkg::mx_br_op_e    op_q;
  logic [2:0]                acc_q;
  logic                      half_q;
  logic [REG_W-1:0]          vreg_q;
  logic [sxrv_pkg::IDX_W-1:0] idx_q;
  logic [sxrv_pkg::XID_W-1:0] xid_q;
  logic                      src_shadow_q;
  logic [SB-1:0]             dst_slot_q;

  logic [31:0]               stage_q [0:HALF_WORDS-1];
  logic [WIN_W-1:0]          win_q;
  logic [ROW_W-1:0]          row_q;
  logic [CNT_W-1:0]          issued_q;
  logic [CNT_W-1:0]          captured_q;
  logic                      pend_q;
  logic [ROW_W-1:0]          pend_idx_q;
  logic                      dr_phase_q;
  logic                      done_valid_q;
  // Per-lane fill acceptance for the current window. `fill_en_o[l]` stays high only until
  // lane l accepts; a lane whose ready arrives early is removed from the pending mask so it
  // never takes the same window twice while another lane is still backpressured. This keeps
  // the readiness frontier and the register-file write count exact under independent lane
  // backpressure.
  logic [LANES-1:0]          fill_pending_q;

  // ------------------------------------------------------------------ performance counters
  logic [31:0]               perf_busy_cycles_q;
  logic [31:0]               perf_fill_stall_q;
  logic [31:0]               perf_drain_stall_q;
  logic [31:0]               perf_copy_cycles_q;
  logic [31:0]               perf_bytes_q;
  logic [31:0]               fill_bytes_c;
  logic [31:0]               drain_bytes_c;

  // ------------------------------------------------------------------ row-read controls
  logic [CNT_W-1:0]          row_limit;
  logic [ROW_W-1:0]          rd_base;
  logic [ROW_W-1:0]          wr_base;
  logic                      issue_row;
  logic [ROW_W-1:0]          issue_row_idx;
  logic                      last_capture;

  always_comb begin
    row_limit = CNT_W'(HALF_ROWS);
    rd_base   = '0;
    wr_base   = '0;
    if (state_q == ST_RD_ROWS) begin
      row_limit = CNT_W'(HALF_ROWS);
      rd_base   = half_q ? ROW_W'(HALF_ROWS) : ROW_W'(0);
    end else if (state_q == ST_CP_ROWS) begin
      // The half not selected by `half_q` is copied unchanged from the committed version.
      row_limit = CNT_W'(HALF_ROWS);
      rd_base   = half_q ? ROW_W'(0) : ROW_W'(HALF_ROWS);
      wr_base   = half_q ? ROW_W'(0) : ROW_W'(HALF_ROWS);
    end else if (state_q == ST_FL_ROWS) begin
      row_limit = CNT_W'(RM);
      rd_base   = ROW_W'(0);
      wr_base   = ROW_W'(0);
    end
  end

  assign issue_row     = (issued_q < row_limit);
  assign issue_row_idx = ROW_W'(int'(rd_base) + int'(issued_q));
  // A row requested in cycle T returns in T+1 and is captured in T+2; `pend_q` marks the
  // returned row during that middle cycle. The last row is the one with no next request.
  assign last_capture  = pend_q && !issue_row &&
                         (captured_q == CNT_W'(int'(row_limit) - 1));

  // ------------------------------------------------------------------ drain window mask
  logic [LANES-1:0] drain_active;
  logic             drain_any;
  logic             drain_req_ok;
  logic             drain_resp_ok;

  always_comb begin
    drain_req_ok  = 1'b1;
    drain_resp_ok = 1'b1;
    for (int unsigned l = 0; l < LANES; l++) begin
      drain_active[l] = ((int'(l) * int'(WORDS_PER_LANE) +
                          int'(win_q) * int'(WINDOW_WORDS)) < int'(HALF_WORDS));
      if (drain_active[l]) begin
        drain_req_ok  = drain_req_ok && drain_win_ready_i[l] && drain_ready_i[l];
        drain_resp_ok = drain_resp_ok && drain_valid_i[l];
      end
    end
  end
  assign drain_any = |drain_active;

  // ------------------------------------------------------------------ combinational outputs
  always_comb begin
    row_rd_en_o    = 1'b0;
    row_rd_idx_o   = '0;
    row_wr_en_o    = 1'b0;
    row_wr_sram_o  = 1'b0;
    row_wr_slot_o  = dst_slot_q;
    row_wr_id_o    = acc_q;
    row_wr_idx_o   = '0;
    row_wr_data_o  = '0;
    fill_en_o      = '0;
    fill_reg_o     = vreg_q;
    fill_elem_o    = '0;
    fill_data_o    = '0;
    fill_be_o      = '0;
    drain_en_o     = '0;
    drain_reg_o    = vreg_q;
    drain_elem_o   = '0;

    if (!flush_i) begin
      // Row reads: one request per cycle in each of the three read phases.
      if ((state_q == ST_RD_ROWS) || (state_q == ST_CP_ROWS) ||
          (state_q == ST_FL_ROWS)) begin
        row_rd_en_o  = issue_row;
        row_rd_idx_o = issue_row_idx;
      end
      // Row writes from the staging buffer for the selected half.
      if (state_q == ST_WR_STAGE) begin
        row_wr_en_o   = 1'b1;
        row_wr_sram_o = 1'b0;
        row_wr_slot_o = dst_slot_q;
        row_wr_idx_o  = ROW_W'(int'(half_q ? HALF_ROWS : 0) + int'(row_q));
        for (int unsigned c = 0; c < RN; c++)
          row_wr_data_o[c] = stage_q[int'(row_q) * RN + int'(c)];
      end
      // Pipelined copy of the untouched half (vmwrite) or all rows (vmflush).
      if ((state_q == ST_CP_ROWS) && pend_q) begin
        row_wr_en_o   = 1'b1;
        row_wr_sram_o = 1'b0;
        row_wr_slot_o = dst_slot_q;
        row_wr_idx_o  = ROW_W'(int'(wr_base) + int'(pend_idx_q));
        row_wr_data_o = row_rd_data_i;
      end
      if ((state_q == ST_FL_ROWS) && pend_q) begin
        row_wr_en_o   = 1'b1;
        row_wr_sram_o = 1'b1;
        row_wr_slot_o = '0;
        row_wr_idx_o  = pend_idx_q;
        row_wr_data_o = row_rd_data_i;
      end
      // Zeroing the working version.
      if (state_q == ST_ZERO) begin
        row_wr_en_o   = 1'b1;
        row_wr_sram_o = 1'b0;
        row_wr_slot_o = dst_slot_q;
        row_wr_idx_o  = row_q;
        row_wr_data_o = '0;
      end
      // VRF fill: each pending lane is offered the current window until it accepts. A lane
      // that has already accepted this window is masked off while the remaining lanes wait.
      if (state_q == ST_FILL) begin
        fill_en_o    = fill_pending_q;
        fill_reg_o   = vreg_q;
        fill_elem_o  = ELEM_W'(int'(win_q) * sxrv_pkg::VRF_FILL_GRANS);
        for (int unsigned l = 0; l < LANES; l++) begin
          fill_be_o[l] = {FILL_BYTES{1'b1}};
          for (int unsigned w = 0; w < WINDOW_WORDS; w++) begin
            if ((int'(l) * int'(WORDS_PER_LANE) +
                 int'(win_q) * int'(WINDOW_WORDS) + int'(w)) < int'(HALF_WORDS))
              fill_data_o[l][w * 32 +: 32] =
                stage_q[int'(l) * int'(WORDS_PER_LANE) +
                        int'(win_q) * int'(WINDOW_WORDS) + int'(w)];
            else
              fill_data_o[l][w * 32 +: 32] = 32'd0;
          end
        end
      end
      // VRF drain: only the windows that contain words of this half-tile are requested.
      if (state_q == ST_DRAIN) begin
        drain_reg_o  = vreg_q;
        drain_elem_o = ELEM_W'(int'(win_q) * sxrv_pkg::VRF_FILL_GRANS);
        if ((dr_phase_q == 1'b0) && drain_any && drain_req_ok)
          drain_en_o = drain_active;
      end
    end
  end

  // ------------------------------------------------------------------ performance counters
  // One accepted fill/drain window moves FILL_BYTES per lane. On a fill a lane is offered the
  // window only while it is pending, so an early lane is counted exactly once. On a drain a
  // response is captured only after the whole active mask has returned; each active lane's
  // window is then one transfer.
  always_comb begin
    fill_bytes_c  = '0;
    drain_bytes_c = '0;
    if (!flush_i) begin
      if (state_q == ST_FILL) begin
        for (int unsigned l = 0; l < LANES; l++)
          if (fill_en_o[l] && fill_ready_i[l])
            fill_bytes_c = fill_bytes_c + 32'(FILL_BYTES);
      end
      if ((state_q == ST_DRAIN) && dr_phase_q && drain_resp_ok) begin
        for (int unsigned l = 0; l < LANES; l++)
          if (drain_active[l])
            drain_bytes_c = drain_bytes_c + 32'(FILL_BYTES);
      end
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      perf_busy_cycles_q  <= '0;
      perf_fill_stall_q   <= '0;
      perf_drain_stall_q  <= '0;
      perf_copy_cycles_q  <= '0;
      perf_bytes_q        <= '0;
    end else if (!flush_i) begin
      if (busy_o)
        perf_busy_cycles_q <= perf_busy_cycles_q + 32'd1;
      if ((state_q == ST_FILL) && ((fill_pending_q & ~fill_ready_i) != '0))
        perf_fill_stall_q <= perf_fill_stall_q + 32'd1;
      if ((state_q == ST_DRAIN) && drain_any &&
          ((!dr_phase_q && !drain_req_ok) || (dr_phase_q && !drain_resp_ok)))
        perf_drain_stall_q <= perf_drain_stall_q + 32'd1;
      if ((state_q == ST_CP_ROWS) || (state_q == ST_FL_ROWS))
        perf_copy_cycles_q <= perf_copy_cycles_q + 32'd1;
      if ((fill_bytes_c != 32'd0) || (drain_bytes_c != 32'd0))
        perf_bytes_q <= perf_bytes_q + fill_bytes_c + drain_bytes_c;
    end
  end

  assign perf_busy_cycles_o  = perf_busy_cycles_q;
  assign perf_fill_stall_o   = perf_fill_stall_q;
  assign perf_drain_stall_o  = perf_drain_stall_q;
  assign perf_copy_cycles_o  = perf_copy_cycles_q;
  assign perf_bytes_o        = perf_bytes_q;

  // ------------------------------------------------------------------ ready / observation
  assign cmd_ready_o        = (state_q == ST_IDLE) && !done_valid_q && !flush_i;
  assign busy_o             = (state_q != ST_IDLE) || done_valid_q;
  assign done_valid_o       = done_valid_q;
  assign done_idx_o         = idx_q;
  assign done_xid_o         = xid_q;
  assign done_op_o          = op_q;
  assign flush_done_valid_o = done_valid_q && (op_q == MXBR_FLUSH);
  assign flush_done_id_o    = acc_q;

  // ------------------------------------------------------------------ state
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q      <= ST_IDLE;
      op_q         <= MXBR_READ;
      acc_q        <= '0;
      half_q       <= 1'b0;
      vreg_q       <= '0;
      idx_q        <= '0;
      xid_q        <= '0;
      src_shadow_q <= 1'b0;
      dst_slot_q   <= '0;
      win_q        <= '0;
      row_q        <= '0;
      issued_q     <= '0;
      captured_q   <= '0;
      pend_q       <= 1'b0;
      pend_idx_q   <= '0;
      dr_phase_q   <= 1'b0;
      done_valid_q <= 1'b0;
      fill_pending_q <= '0;
      for (int unsigned i = 0; i < HALF_WORDS; i++) stage_q[i] <= 32'd0;
    end else if (flush_i) begin
      state_q      <= ST_IDLE;
      done_valid_q <= 1'b0;
      pend_q       <= 1'b0;
      dr_phase_q   <= 1'b0;
      fill_pending_q <= '0;
    end else begin
      done_valid_q <= 1'b0;
      if (cmd_valid_i && cmd_ready_o) begin
        op_q         <= cmd_op_i;
        acc_q        <= cmd_acc_id_i;
        half_q       <= cmd_half_i;
        vreg_q       <= cmd_vreg_i;
        idx_q        <= cmd_idx_i;
        xid_q        <= cmd_xid_i;
        src_shadow_q <= cmd_src_shadow_i;
        dst_slot_q   <= cmd_dst_slot_i;
        win_q        <= '0;
        row_q        <= '0;
        issued_q     <= '0;
        captured_q   <= '0;
        pend_q       <= 1'b0;
        pend_idx_q   <= '0;
        dr_phase_q   <= 1'b0;
        fill_pending_q <= '0;
        case (cmd_op_i)
          MXBR_READ:  state_q <= ST_RD_ROWS;
          MXBR_WRITE: state_q <= ST_DRAIN;
          MXBR_ZERO:  state_q <= ST_ZERO;
          MXBR_FLUSH: state_q <= cmd_src_shadow_i ? ST_FL_ROWS : ST_FINISH;
          default:    state_q <= ST_FINISH;
        endcase
      end else begin
        case (state_q)
          ST_IDLE: begin
            state_q <= ST_IDLE;
          end
          ST_RD_ROWS: begin
            // Capture the row that returned from the previous cycle's request.
            if (pend_q) begin
              for (int unsigned c = 0; c < RN; c++)
                stage_q[int'(pend_idx_q) * RN + int'(c)] <= row_rd_data_i[c];
              captured_q <= captured_q + CNT_W'(1);
            end
            if (issue_row) begin
              pend_q     <= 1'b1;
              pend_idx_q <= ROW_W'(issued_q);
              issued_q   <= issued_q + CNT_W'(1);
            end else begin
              pend_q <= 1'b0;
            end
            if (last_capture) begin
              state_q  <= ST_FILL;
              win_q    <= '0;
              pend_q   <= 1'b0;
              fill_pending_q <= {LANES{1'b1}};
            end
          end
          ST_FILL: begin
            if ((fill_pending_q & ~fill_ready_i) == '0) begin
              if (int'(win_q) == int'(NWIN) - 1)
                state_q <= ST_FINISH;
              else
                win_q <= win_q + WIN_W'(1);
              fill_pending_q <= {LANES{1'b1}};
            end else begin
              fill_pending_q <= fill_pending_q & ~fill_ready_i;
            end
          end
          ST_DRAIN: begin
            if (!drain_any) begin
              // This window carries no words of the reduced half-tile; skip it in one
              // cycle without touching the VRF port.
              dr_phase_q <= 1'b0;
              if (int'(win_q) == int'(NWIN) - 1) begin
                state_q <= ST_WR_STAGE;
                row_q   <= '0;
              end else begin
                win_q <= win_q + WIN_W'(1);
              end
            end else if (dr_phase_q == 1'b0) begin
              if (drain_req_ok) dr_phase_q <= 1'b1;
            end else begin
              if (drain_resp_ok) begin
                for (int unsigned l = 0; l < LANES; l++) begin
                  if (drain_active[l]) begin
                    for (int unsigned w = 0; w < WINDOW_WORDS; w++) begin
                      automatic int unsigned idx;
                      idx = int'(l) * int'(WORDS_PER_LANE) +
                            int'(win_q) * int'(WINDOW_WORDS) + w;
                      if (idx < HALF_WORDS)
                        stage_q[idx] <= drain_data_i[l][w * 32 +: 32];
                    end
                  end
                end
                dr_phase_q <= 1'b0;
                if (int'(win_q) == int'(NWIN) - 1) begin
                  state_q <= ST_WR_STAGE;
                  row_q   <= '0;
                end else begin
                  win_q <= win_q + WIN_W'(1);
                end
              end
            end
          end
          ST_WR_STAGE: begin
            if (int'(row_q) == int'(HALF_ROWS) - 1) begin
              state_q    <= ST_CP_ROWS;
              issued_q   <= '0;
              captured_q <= '0;
              pend_q     <= 1'b0;
              pend_idx_q <= '0;
            end else begin
              row_q <= row_q + ROW_W'(1);
            end
          end
          ST_CP_ROWS: begin
            if (pend_q) captured_q <= captured_q + CNT_W'(1);
            if (issue_row) begin
              pend_q     <= 1'b1;
              pend_idx_q <= ROW_W'(issued_q);
              issued_q   <= issued_q + CNT_W'(1);
            end else begin
              pend_q <= 1'b0;
            end
            if (last_capture) begin
              state_q  <= ST_FINISH;
              pend_q   <= 1'b0;
            end
          end
          ST_ZERO: begin
            if (int'(row_q) == int'(RM) - 1)
              state_q <= ST_FINISH;
            else
              row_q <= row_q + ROW_W'(1);
          end
          ST_FL_ROWS: begin
            if (pend_q) captured_q <= captured_q + CNT_W'(1);
            if (issue_row) begin
              pend_q     <= 1'b1;
              pend_idx_q <= ROW_W'(issued_q);
              issued_q   <= issued_q + CNT_W'(1);
            end else begin
              pend_q <= 1'b0;
            end
            if (last_capture) begin
              state_q  <= ST_FINISH;
              pend_q   <= 1'b0;
            end
          end
          ST_FINISH: begin
            done_valid_q <= 1'b1;
            state_q      <= ST_IDLE;
          end
          default: state_q <= ST_IDLE;
        endcase
      end
    end
  end

  // synopsys translate_off
  initial begin
    if ((RM % 2) != 0)
      $fatal(1, "sxrv_mx_bridge: RM = %0d is not even, so a half-tile does not split rows evenly", RM);
    if (HALF_WORDS > VEC_WORDS)
      $fatal(1, "sxrv_mx_bridge: half-tile %0d words exceeds the %0d-word vector register slice", HALF_WORDS, VEC_WORDS);
    if ((WORDS_PER_LANE % WINDOW_WORDS) != 0)
      $fatal(1, "sxrv_mx_bridge: %0d words per lane is not a whole number of %0d-word fill windows", WORDS_PER_LANE, WINDOW_WORDS);
    if (NWIN == 0)
      $fatal(1, "sxrv_mx_bridge: no fill windows per lane");
    if (sxrv_pkg::VRF_FILL_GRANS * sxrv_pkg::ELEN_BITS != WINDOW_WORDS * 32)
      $fatal(1, "sxrv_mx_bridge: fill window width disagrees with the 32-bit word layout");
  end
  // synopsys translate_on

  // `VEC_WORDS` is used only by the structural check above. Keep `src_shadow_q` in the
  // sink so a lint run knows it is held for the flush no-op observation.
  logic unused_ok;
  assign unused_ok = &{1'b0, VEC_WORDS[0], src_shadow_q};

endmodule

`endif // SXRV_MX_BRIDGE_SV
