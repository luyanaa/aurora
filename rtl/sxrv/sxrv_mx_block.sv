// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The matrix block: one accumulator tile, its PE array, and the k-step sequencer that turns
// `vmmacc.k32` into arithmetic.
//
// Shape. RM x RN accumulator elements, one FEDP (`sxrv_mx_pe`) behind each, one operand word
// per element per cycle. That is the 32 x 32 x k of reports/04 with the parameters that decide
// its cost made explicit: RM and RN fix the tile, the element format decides how many products
// a word holds, and the k loop decides how many words deep a pass runs. Products per cycle =
// RM * RN * (32/format bits): at RM = RN = 32 and FP8 that is 32 x 32 x 4 = 4 096, which is the
// number reports/04 quotes for the FP8 rung of the ladder. MXFP4 doubles it, TF32 quarters it.
//
// Rounding. Each cycle is one k-step, and one k-step is one rounding of `C + a . b` over the
// elements in the word - four products at FP8, eight at MXFP4, one at TF32. So the depth of the
// *word* is free (it comes out of one rounding) and the number of k-steps is not: a k-step loop
// rounds once per step, exactly as every real matrix unit does, and a software loop over k with
// separate instructions rounds once per instruction on top of that. `sxrv_mx_pe`'s KW parameter
// configures a wider operand port - KW words in one cycle, one rounding - and this block
// instantiates KW = 1 because its feed is one word per element per cycle.
//
// Why a shadow. The PE array needs *every* accumulator element in the same cycle, which no
// banked tile can supply (the argument is in `sxrv_mx_acc`'s header). So the active tile lives
// in flops wired straight to the PE array, and the banked tile is touched only at the ends of a
// pass: RN reads to load, RM writes to store. That is the two-level hybrid of reports/04 with
// the pool behind the coordinate interface of `sxrv_mx_acc`.
//
// The load and the store are not free and the block does not pretend they are: a pass costs
// RM + k + RM cycles, so a 32 x 32 FP8 pass with k = 8 costs 72 cycles for 32 x 32 x 8 x 4 =
// 32 768 products - 455 products per cycle against a peak of 4 096. The tile is worth keeping
// resident across k-steps, which is a property of the schedule and not of this module. The
// sequencer makes the cost visible (`perf_cycles_o`) instead of hiding it.
//
// Sequencing, and what it deliberately does not do. One pass in flight; the operand feed is one
// k-step at a time with the caller holding the data while `busy_o`; a tail (`m_tail_i`,
// `n_tail_i`) suppresses the *write* of rows and columns past it while still computing them.
// Each limit is a decision, not an oversight: a second shadow doubles the flop cost of the
// block, and an operand prefetch needs the VRF port arbitration that this block does not own.
//
// Dispatch. The port list is standalone - no `sxrv_pkg::disp_req_t`, no VIQ index, no tag -
// because this file is arithmetic and the thing that dispatches to it replaces `sxrv_fu_null`,
// which is a different change. Wiring it to `FU_MXU` is an adapter with one register: `start_i`
// from the dispatch valid, `busy_o` into the ready path, `done_o` into the completion valid,
// `fmt_i` and `k_i` from the decoded instruction. Keeping the arithmetic free of the queue is
// what lets it be verified on its own.

`ifndef SXRV_MX_BLOCK_SV
`define SXRV_MX_BLOCK_SV

module sxrv_mx_block #(
    parameter int unsigned RM  = 32,   // accumulator rows (M): one PE per element
    parameter int unsigned RN  = 32,   // accumulator columns (N)
    parameter int unsigned EPW = 4,    // elements per word the array is built for
    // Width of the tile port's index. A parameter rather than a localparam because the port list
    // is typed by it, and a port may not refer to a localparam declared below it (slang rejects that
    // where a simulator accepts it - the same note `sxrv_mask_unit` carries).
    parameter int unsigned IW  = $clog2(RM > RN ? RM : RN)
) (
    input  logic                      clk_i,
    input  logic                      rst_ni,
    input  logic                      flush_i,
    // ------------------------------------------------------------------ dispatch
    input  logic                      start_i,
    input  sxrv_mx_pkg::mx_fmt_e      fmt_i,
    // Inner depth actually used, 1..8. `vmmacc`'s k field: the number of words per pass.
    input  logic [3:0]                k_i,
    // Tails: rows >= m_tail and columns >= n_tail keep their accumulator value. Zero means
    // "all of them", because a zero-length tile is not a tile.
    input  logic [$clog2(RM+1)-1:0]   m_tail_i,
    input  logic [$clog2(RN+1)-1:0]   n_tail_i,
    output logic                      busy_o,
    output logic                      done_o,
    // ------------------------------------------------------------------ operand feed
    output logic [3:0]                step_o,      // which k-step this cycle's operands are
    input  logic [RM-1:0][31:0]       a_i,         // A's column for this step, element (r, step)
    input  logic [RN-1:0][31:0]       b_i,         // B's row for this step, element (step, c)
    // ------------------------------------------------------------------ accumulator tile port
    // Exactly `sxrv_mx_acc`'s write and read ports, so the two compose without an adapter.
    output logic                      acc_wr_en_o,
    output logic [$clog2(RM)-1:0]     acc_wr_row_o,
    output logic [RN-1:0][31:0]       acc_wr_data_o,
    output logic                      acc_rd_en_o,
    output logic                      acc_rd_sel_o,
    output logic [$clog2(RM > RN ? RM : RN)-1:0] acc_rd_idx_o,
    input  logic [RN-1:0][31:0]       acc_row_i,
    input  logic [RM-1:0][31:0]       acc_col_i,
    // A read of the tile by whoever owns it while the block is idle: this is the `.h`/`.v`
    // path (`vld.acc`). The block drives the tile port while it is busy and passes the caller
    // through when it is not, so exactly one owner exists at any time and the tile needs no
    // arbitration.
    input  logic                      tile_rd_en_i,
    input  logic                      tile_rd_sel_i,
    input  logic [IW-1:0]    tile_rd_idx_i,
    // ------------------------------------------------------------------ observation
    // The active shadow and the pass counter. The shadow is the tile between the load and the
    // store, which is what a bench has to see to check the arithmetic without reaching in.
    output logic [RM-1:0][RN-1:0][31:0] tile_o,
    output logic [31:0]               perf_cycles_o
);

  import sxrv_mx_pkg::*;

  localparam int unsigned IB_ROW = $clog2(RM);
  localparam int unsigned IB_COL = $clog2(RN);
  localparam int unsigned TB_ROW = $clog2(RM + 1);
  localparam int unsigned TB_COL = $clog2(RN + 1);
  localparam int unsigned IB_IDX = IW;

  typedef enum logic [1:0] {
    S_IDLE  = 2'd0,
    S_LOAD  = 2'd1,
    S_STEP  = 2'd2,
    S_STORE = 2'd3
  } state_e;

  state_e                        state_q;
  logic [IB_ROW-1:0]             row_q;      // load and store cursor
  logic [3:0]                    step_q;     // k-step cursor
  logic [3:0]                    k_q;
  logic [TB_ROW-1:0]             m_tail_q;
  logic [TB_COL-1:0]             n_tail_q;
  sxrv_mx_pkg::mx_fmt_e          fmt_q;

  // The active tile: every element at once, wired to the PE array.
  logic [RM-1:0][RN-1:0][31:0]   shadow_q;
  logic [RM-1:0][RN-1:0][31:0]   pe_d;
  logic                          acc_rd_en_i_next;

  // ------------------------------------------------------------------ the array
  // One FEDP per accumulator element: its own A row element, its own B column element, and its
  // own accumulator element as C - so `C += a . b` over the word's elements with one rounding.
  for (genvar r = 0; r < RM; r++) begin : g_row
    for (genvar c = 0; c < RN; c++) begin : g_col
      sxrv_mx_pe #(
          .KW (1),
          .EPW(EPW)
      ) i_pe (
          .fmt_i(fmt_q),
          .a_i  (a_i[r]),
          .b_i  (b_i[c]),
          .c_i  (shadow_q[r][c]),
          .d_o  (pe_d[r][c])
      );
    end
  end

  // ------------------------------------------------------------------ sequencing
  assign busy_o       = (state_q != S_IDLE);
  assign step_o       = step_q;
  // One owner of the tile port at a time. While the sequencer is busy it drives the port; in
  // S_IDLE the caller does, which is the `.h`/`.v` path. The start cycle is the one overlap:
  // the sequencer must already be requesting row 0 there, so `start_i` wins over the caller.
  assign acc_rd_idx_o = (state_q == S_IDLE && !start_i) ? tile_rd_idx_i
                      : ((state_q == S_IDLE) ? IB_IDX'(0) : acc_rd_idx_o_pad(row_q + IB_ROW'(1)));

  // The tile's read is registered (see `sxrv_mx_acc`), so the load is one request ahead of its
  // data: the request for row 0 is issued in the cycle `start_i` arrives, and each cycle of
  // S_LOAD captures the row requested in the previous one while requesting the next. A load
  // that read and captured in the same cycle would capture the previous row's data and the
  // first row would be garbage - and a matrix unit that is one row off is worse than one that
  // is slow, which is why this is a comment and not a footnote.
  assign acc_rd_en_i_next = ((state_q == S_IDLE) && start_i) ||
                            ((state_q == S_LOAD) && (row_q != IB_ROW'(RM - 1)));

  // The tile's read index is one width for both directions in `sxrv_mx_acc` (a row and a column
  // share the port), so a narrow row cursor has to be zero-extended rather than resized.
  function automatic logic [IB_IDX-1:0] acc_rd_idx_o_pad(input logic [IB_ROW-1:0] r);
    return IB_IDX'(r);
  endfunction

  // Zero means "all of them"; a value past the tile clamps to the tile. Done in `int` so that a
  // narrow cursor and a wide parameter never meet in a comparison of two widths.
  function automatic logic [TB_ROW-1:0] clamp_row(input logic [TB_ROW-1:0] t);
    if (int'(t) == 0) return TB_ROW'(RM);
    return (int'(t) > int'(RM)) ? TB_ROW'(RM) : t;
  endfunction

  function automatic logic [TB_COL-1:0] clamp_col(input logic [TB_COL-1:0] t);
    if (int'(t) == 0) return TB_COL'(RN);
    return (int'(t) > int'(RN)) ? TB_COL'(RN) : t;
  endfunction

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q       <= S_IDLE;
      row_q         <= '0;
      step_q        <= '0;
      k_q           <= 4'd1;
      m_tail_q      <= '0;
      n_tail_q      <= '0;
      fmt_q         <= MXF_FP8;
      done_o        <= 1'b0;
      perf_cycles_o <= '0;
    end else begin
      done_o <= 1'b0;
      if (flush_i) begin
        state_q <= S_IDLE;
      end else begin
        if (state_q != S_IDLE) perf_cycles_o <= perf_cycles_o + 32'd1;
        case (state_q)
          S_IDLE: begin
            row_q  <= '0;
            step_q <= '0;
            if (start_i) begin
              fmt_q    <= fmt_i;
              k_q      <= (k_i == 4'd0) ? 4'd1 : ((k_i > 4'd8) ? 4'd8 : k_i);
              m_tail_q <= clamp_row(m_tail_i);
              n_tail_q <= clamp_col(n_tail_i);
              state_q  <= S_LOAD;
            end
          end
          S_LOAD: begin
            // One row of the tile per cycle into the shadow.
            for (int unsigned c = 0; c < RN; c++)
              shadow_q[row_q][c] <= acc_row_i[c];
            if (row_q == IB_ROW'(RM - 1)) begin
              row_q   <= '0;
              state_q <= S_STEP;
            end else begin
              row_q <= row_q + IB_ROW'(1);
            end
          end
          S_STEP: begin
            // One k-step per cycle: RM x RN fused dot products, all elements at once. An
            // element past the tail keeps the value the load put in it - "tail undisturbed" for
            // a tile with no mask register of its own, and the reason a column tail needs no
            // separate write path: an element that was not updated stores back unchanged.
            for (int unsigned r = 0; r < RM; r++)
              for (int unsigned c = 0; c < RN; c++)
                if (r < m_tail_q && c < n_tail_q) shadow_q[r][c] <= pe_d[r][c];
            if (step_q + 4'd1 >= k_q) begin
              step_q  <= '0;
              row_q   <= '0;
              state_q <= S_STORE;
            end else begin
              step_q <= step_q + 4'd1;
            end
          end
          S_STORE: begin
            // Columns past the tail keep what the load put there; rows past it are not written
            // at all, which is what "tail undisturbed" has to mean for a tile with no mask
            // register of its own.
            if (row_q == IB_ROW'(RM - 1)) begin
              row_q   <= '0;
              state_q <= S_IDLE;
              done_o  <= 1'b1;
            end else begin
              row_q <= row_q + IB_ROW'(1);
            end
          end
          default: state_q <= S_IDLE;
        endcase
      end
    end
  end

  // Port strobes are a function of the state, so that the tile sees exactly the access pattern
  // the sequencer describes: reads while loading, writes while storing.
  assign acc_rd_en_o   = (state_q == S_IDLE) ? (start_i | tile_rd_en_i) : acc_rd_en_i_next;
  assign acc_rd_sel_o  = (state_q == S_IDLE && !start_i) ? tile_rd_sel_i : 1'b0;
  assign acc_wr_en_o   = (state_q == S_STORE) && ({1'b0, row_q} < m_tail_q);
  assign acc_wr_row_o  = row_q;
  assign acc_wr_data_o = shadow_q[row_q];
  assign tile_o        = shadow_q;

endmodule

`endif // SXRV_MX_BLOCK_SV
