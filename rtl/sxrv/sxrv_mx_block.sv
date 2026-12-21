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
// ---------------------------------------------------------------------------------------
// Residency: the tile is the unit's state, not the instruction's
//
// One `vmmacc` that loads, computes and stores costs RM + k + RN cycles for k of arithmetic: at
// 32 x 32 with k = 8 that is 72 cycles for 32 768 products, 455 products per cycle against a
// peak of 4 096. Every one of those 64 lost cycles is the same tile being written into the
// shadow and back out again, so the fix is not a wider array - it is to stop moving the tile.
//
// `load_i` and `store_i` say whether *this* pass moves it. Four combinations, four schedules:
//
//   load store  what it is                          cost
//   1    1      one-shot pass (what a lone vmmacc   RM + k + RN
//               has to do)
//   1    0      acquire: zero/load a tile, then      RM + k
//               keep it resident
//   0    0      reside: a K-block of a GEMM that     k
//               neither loads nor stores
//   0    1      drain: the last K-block, or a         k + RM
//               shadow spilled out after a kill
//
// `zero_i` is the sixth combination and the one the review asked for: with `load_i` it clears the
// shadow in the start cycle instead of reading the tile, so C = A.B costs k instead of RM + k. The
// load stage exists to fetch a base; a base that is known to be zero should not cost a fetch. With
// no `load_i` it is refused by the decoder, because a resident tile has no base to replace and
// "clear without computing" is not an operation anything has asked for.
//
// `acc_id_i` says *which* of the eight accumulator tiles the load and the store move, and it is the
// shadow's owner as well: a `reside` pass only continues the tile the shadow holds, so
// `shadow_owner_o` travels with `shadow_valid_o`. Two tiles interleaved in the shadow is not
// supported and is not silently wrong either - the residency rule refuses it - which is why one
// shadow is enough for now and a second one is a flop decision rather than a correctness one.
//
// A GEMM of N K-blocks therefore costs RM + N*k + RM instead of N*(RM + k + RM): the arithmetic
// goes from 11% of the time to ~100%, and the products per cycle from 455 to 4 096 at k = 8. The
// shadow `valid` bit and the `dirty` bit carry the state between passes, because a `reside` pass
// has no other way to know that the tile it is accumulating into is the one the last pass left.
// A `reside` pass offered with no valid shadow is the caller's error and `shadow_valid_o` is
// there for the caller to refuse it - the arithmetic cannot invent a tile, and loading one
// would silently overwrite an accumulator the program still owns.
//
// `dirty_o` is the shadow's write-back obligation: the banked tile is stale from the moment a
// pass computes without storing (or with a tail, which suppresses the write of the rows past
// it). It is what a `.h` read has to check before it trusts `sxrv_mx_acc`, and it is a
// one-flop answer to a question that is otherwise a correctness bug waiting for its first
// consumer - see reports/16 section 16.8.
//
// ---------------------------------------------------------------------------------------
// Atomicity: the store is the commit point
//
// The accumulator tile is architectural state, so a killed pass must not leave it half updated.
// Two rules give that, and both are in the sequencer rather than in the caller:
//
//   * a kill before the store discards the pass. The shadow is dropped (`shadow_valid_o` falls)
//     and the banked tile is never written, so the tile keeps the value it had before the
//     instruction - not the products of a half-finished k loop;
//   * a kill *during* the store does not stop it. The store is uninterruptible for exactly the
//     reason a store buffer's commit is: rows already written cannot be recalled, so stopping
//     half way is the one outcome that produces a mixture of the old and the new tile. `flush_i`
//     is ignored while `state_q == S_STORE`, the drain runs to completion, and the completion is
//     suppressed afterwards because the entry that would have been completed is the entry the
//     kill already removed.
//
// The tile therefore only ever moves old -> new atomically. A subsequent pass that wants the
// shadow must re-acquire it (`load_i`), because the killed pass's partial shadow was dropped.
//
// ---------------------------------------------------------------------------------------
// The store waits for its commit grant, and where that grant comes from
//
// "The store is uninterruptible" is the *second* half of atomicity. The first half is that the
// store must not begin at all until it is safe to make it permanent, and "safe" is not a property
// this block can decide: it does not know whether an older instruction can still fault.
//
//     I0  older load  -> page fault
//     I1  vmmacc, drain
//
// I1's arithmetic is finished and correct, and I1 must not write a single row: the trap for I0
// rewinds to a state where I1 never happened. The uninterruptible-store rule cannot express that
// (it protects a store that has started from being stopped); it needs the opposite rule, a store
// that has not started from being started. That is `commit_i`.
//
// So there is a fifth state. A pass that is going to store computes to its last k-step and then
// parks in `S_GATE`, holding the finished tile in the shadow and *not touching the tile port*.
// Two exits:
//
//   commit_i  the drain runs to completion (S_STORE, RM writes, RM cycles) and reports done;
//   flush_i   the pass is dropped whole: no row written, no completion. This is why the park is a
//             state and not a wait inside S_STORE - a state that has not written anything is still
//             abandonable, and `flush_i` above reaches it.
//
// What makes the park safe to add is that the grant is a *level* tied to the instruction, not a
// pulse: the producer holds it for as long as this entry is the oldest thing in the machine, so a
// pass whose only older work is itself sees `commit_i` already high on its last k-step and pays
// zero cycles. A pass with a real predecessor behind it pays exactly the wait. `commit_wait_o`
// reports the park, because "how often does this cost anything" is a measurement and not an
// assumption.
//
// Do not leave out the guard. A block that parks forever is the failure mode of every gate, so the
// simulation build counts the park and refuses to run past `GATE_MAX` cycles. It is not a timeout
// for slow hardware - it is there because a missing grant wire looks exactly like a very long
// stall, and a hang in a matrix unit is indistinguishable from a slow one until something says so.
// ---------------------------------------------------------------------------------------
// The operand handshake
//
// A and B arrive as two independent beats with a step tag each, and neither is required to be in
// the same cycle as the other:
//
//   input  a_valid_i, a_data_i, a_tag_i   output a_ready_o
//   input  b_valid_i, b_data_i, b_tag_i   output b_ready_o
//
// A beat is consumed when its `valid` and its `ready` are both high, which is AXI's rule and not
// an accident: a source is allowed to be late, to be early, or to hold a beat for many cycles.
// `ready` does not depend on `valid` (so a source may assert valid combinationally), it depends
// on the step (only the tag equal to `step_o` is consumed) and on the one-deep holding register
// per operand (`a_have_q`, `b_have_q`), which is what lets B arrive three cycles before A: the
// earlier beat is parked and the pass re-joins them. `step_fire` - the cycle the PE array
// actually computes and the shadow changes - is the cycle both operands are present, whoever
// arrived first. So the array stalls rather than dropping a beat, which is the only behaviour
// that can be connected to a memory system that backpressures.
//
// A tag that does not match the current step is not consumed. That is a correctness rule, not a
// buffering shortcut: the panel for step s must not land in the multiply of step s+1, and with
// the tag checked at the point of use the feed can be a plain FIFO ordered by step.
//
// Sequencing, and what it deliberately does not do. One pass in flight; a tail (`m_tail_i`,
// `n_tail_i`) suppresses the *write* of rows and columns past it while still computing them.
// Each limit is a decision, not an oversight: a second shadow doubles the flop cost of the
// block, and an operand prefetch belongs to whoever owns the operands.
//
// Dispatch. The port list is standalone - no `sxrv_pkg::disp_req_t`, no VIQ index, no tag -
// because this file is arithmetic and the thing that dispatches to it is `sxrv_mxu`.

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
    // The kill. It discards a pass that has not stored yet, and it is ignored by a store that has
    // started - see "Atomicity" in the header.
    input  logic                      flush_i,
    // ------------------------------------------------------------------ dispatch
    input  logic                      start_i,
    input  sxrv_mx_pkg::mx_fmt_e      fmt_i,
    // Inner depth actually used, 1..8. `vmmacc`'s k field: the number of words per pass.
    input  logic [3:0]                k_i,
    // ---------------------------------------------------------------- residency control
    // Whether this pass moves the accumulator tile. `load_i` = the shadow is loaded from the
    // banked tile first; `store_i` = it is written back afterwards. Both 0 is a K-block of a
    // GEMM that keeps accumulating in the shadow.
    input  logic                      load_i,
    input  logic                      store_i,
    // Which accumulator tile the load and the store move, and - with `load_i` - whether the tile is
    // *zeroed* instead of read. `zero_i` without `load_i` is not a mode this block implements (the
    // decoder refuses it): a pass that keeps accumulating into a resident tile has nothing to zero,
    // and a "clear without computing" would be a fifth mode whose only user is a compiler that has
    // not arrived.
    input  logic [2:0]                acc_id_i,
    input  logic                      zero_i,
    // Tails: rows >= m_tail and columns >= n_tail keep their accumulator value. Zero means
    // "all of them", because a zero-length tile is not a tile.
    input  logic [$clog2(RM+1)-1:0]   m_tail_i,
    input  logic [$clog2(RN+1)-1:0]   n_tail_i,
    output logic                      busy_o,
    output logic                      done_o,
    // The commit grant: this pass may write its tile. Driven by whoever knows that nothing older
    // can still squash it (`sxrv_mxu` latches the sequencer's grant against (idx, xid)). It is
    // only consulted by a pass that stores; a resident pass ignores it.
    input  logic                      commit_i,
    // Parked in S_GATE with a finished tile and no grant. Reported so a bench (and later a counter)
    // can see that the wait happened rather than infer it from a cycle count that also moved for
    // other reasons.
    output logic                      commit_wait_o,
    // ------------------------------------------------------------------ operand feed
    // A's column for one k-step. `a_tag_i` is the step it belongs to; only a tag equal to
    // `step_o` is consumed, and `a_ready_o` is high while that beat is wanted.
    output logic [3:0]                step_o,
    input  logic                      a_valid_i,
    output logic                      a_ready_o,
    input  logic [RM-1:0][31:0]       a_data_i,
    input  logic [3:0]                a_tag_i,
    // B's row for the same k-step, on its own handshake, so it may arrive in any cycle.
    input  logic                      b_valid_i,
    output logic                      b_ready_o,
    input  logic [RN-1:0][31:0]       b_data_i,
    input  logic [3:0]                b_tag_i,
    // ------------------------------------------------------------------ accumulator tile port
    // Exactly `sxrv_mx_acc`'s write and read ports, so the two compose without an adapter.
    output logic                      acc_wr_en_o,
    output logic [2:0]                acc_wr_id_o,
    output logic [$clog2(RM)-1:0]     acc_wr_row_o,
    output logic [RN-1:0][31:0]       acc_wr_data_o,
    output logic                      acc_rd_en_o,
    output logic [2:0]                acc_rd_id_o,
    output logic                      acc_rd_sel_o,
    output logic [$clog2(RM > RN ? RM : RN)-1:0] acc_rd_idx_o,
    input  logic [RN-1:0][31:0]       acc_row_i,
    input  logic [RM-1:0][31:0]       acc_col_i,
    // A read of the tile by whoever owns it while the block is idle: this is the `.h`/`.v`
    // path (`vld.acc`). The block drives the tile port while it is busy and passes the caller
    // through when it is not, so exactly one owner exists at any time and the tile needs no
    // arbitration. While `dirty_o` is high that read returns a stale row.
    input  logic                      tile_rd_en_i,
    input  logic                      tile_rd_sel_i,
    input  logic [IW-1:0]    tile_rd_idx_i,
    input  logic [2:0]       tile_rd_id_i,
    // ------------------------------------------------------------------ residency state
    // The shadow holds the accumulator the next `reside` pass will keep accumulating into, and
    // `shadow_owner_o` says *which* tile that is: a `reside` pass on a different `acc_id` is not
    // legal even though a shadow is valid, because the partial sums in it belong to another tile.
    output logic                      shadow_valid_o,
    output logic [2:0]                shadow_owner_o,
    // The banked tile does not match the shadow: a pass computed without storing, or a tail
    // suppressed part of the write-back.
    output logic                      dirty_o,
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

  // Three bits now, and the four original values keep their numbers so that a bench watching for
  // the store (`state_q == 3`) still means what it meant. The new state takes the next free value
  // rather than being wedged in beside the one it is most like, because the placement is what keeps
  // every existing probe honest.
  typedef enum logic [2:0] {
    S_IDLE  = 3'd0,
    S_LOAD  = 3'd1,
    S_STEP  = 3'd2,
    S_STORE = 3'd3,
    S_GATE  = 3'd4
  } state_e;

  state_e                        state_q;
  logic [IB_ROW-1:0]             row_q;      // load and store cursor
  logic [3:0]                    step_q;     // k-step cursor
  logic [3:0]                    k_q;
  logic [TB_ROW-1:0]             m_tail_q;
  logic [TB_COL-1:0]             n_tail_q;
  sxrv_mx_pkg::mx_fmt_e          fmt_q;
  logic                          load_q;
  logic                          store_q;
  logic                          zero_q;
  logic [2:0]                    acc_id_q;
  // The pass was killed. Set by `flush_i` in any state, cleared when a new pass starts, and the
  // one thing that decides whether the completion is announced: a drain that finishes after a
  // kill still updates the tile and still must not report done.
  logic                          killed_q;
  logic                          shadow_valid_q;
  logic [2:0]                    shadow_owner_q;
  logic                          dirty_q;

  // The active tile: every element at once, wired to the PE array.
  logic [RM-1:0][RN-1:0][31:0]   shadow_q;
  logic [RM-1:0][RN-1:0][31:0]   pe_d;
  logic                          acc_rd_en_i_next;

  // ------------------------------------------------------------------ the operand join
  // One holding register per operand, because the two beats are allowed to arrive in different
  // cycles. A beat that is the only one present is parked here; `step_fire` needs both.
  logic [RM-1:0][31:0]           a_q;
  logic [RN-1:0][31:0]           b_q;
  logic                          a_have_q;
  logic                          b_have_q;
  logic [RM-1:0][31:0]           a_use;
  logic [RN-1:0][31:0]           b_use;
  logic                          a_tag_ok;
  logic                          b_tag_ok;
  logic                          a_ok;
  logic                          b_ok;
  logic                          step_fire;
  logic                          capture_a;
  logic                          capture_b;

  assign a_tag_ok  = (a_tag_i == step_q);
  assign b_tag_ok  = (b_tag_i == step_q);
  assign a_ok      = a_have_q || (a_valid_i && a_tag_ok);
  assign b_ok      = b_have_q || (b_valid_i && b_tag_ok);
  // Both present: the PE array computes this cycle and the shadow changes. Whoever arrived
  // first has been holding a beat in its register since then.
  assign step_fire = (state_q == S_STEP) && a_ok && b_ok;
  // Ready does not depend on valid: a source may assert `valid` combinationally, and a source
  // that is late sees `ready` already high when it arrives.
  assign a_ready_o = (state_q == S_STEP) && !a_have_q && a_tag_ok;
  assign b_ready_o = (state_q == S_STEP) && !b_have_q && b_tag_ok;
  // A beat that arrived alone is parked, and only one is parked per operand (a second beat for
  // the same step would be a source that ignored `ready`).
  assign capture_a = (state_q == S_STEP) && a_valid_i && a_tag_ok && !a_have_q && !step_fire;
  assign capture_b = (state_q == S_STEP) && b_valid_i && b_tag_ok && !b_have_q && !step_fire;
  assign a_use     = a_have_q ? a_q : a_data_i;
  assign b_use     = b_have_q ? b_q : b_data_i;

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
          .a_i  (a_use[r]),
          .b_i  (b_use[c]),
          .c_i  (shadow_q[r][c]),
          .d_o  (pe_d[r][c])
      );
    end
  end

  // ------------------------------------------------------------------ sequencing
  assign busy_o        = (state_q != S_IDLE);
  // A parked pass is busy: the tile port is still the block's, and a dispatch accepted now would
  // overwrite the shadow it is holding.
  assign commit_wait_o = (state_q == S_GATE);
  assign step_o        = step_q;
  assign shadow_valid_o = shadow_valid_q;
  assign shadow_owner_o = shadow_owner_q;
  assign dirty_o        = dirty_q;
  // One owner of the tile port at a time. While the sequencer is busy it drives the port; in
  // S_IDLE the caller does, which is the `.h`/`.v` path. The start cycle is the one overlap:
  // the sequencer must already be requesting row 0 there, so `start_i` wins over the caller -
  // and only when this pass actually loads, because a `reside` pass must not touch the tile.
  assign acc_rd_idx_o = (state_q == S_IDLE && !(start_i && load_i)) ? tile_rd_idx_i
                      : ((state_q == S_IDLE) ? IB_IDX'(0) : acc_rd_idx_o_pad(row_q + IB_ROW'(1)));

  // The tile's read is registered (see `sxrv_mx_acc`), so the load is one request ahead of its
  // data: the request for row 0 is issued in the cycle `start_i` arrives, and each cycle of
  // S_LOAD captures the row requested in the previous one while requesting the next. A load
  // that read and captured in the same cycle would capture the previous row's data and the
  // first row would be garbage - and a matrix unit that is one row off is worse than one that
  // is slow, which is why this is a comment and not a footnote.
  assign acc_rd_en_i_next = ((state_q == S_IDLE) && start_i && load_i && !zero_i) ||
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

  // A store that does not write every element leaves the banked tile disagreeing with the
  // shadow, which is what `dirty_o` means.
  logic store_partial;
  assign store_partial = (int'(m_tail_q) < int'(RM)) || (int'(n_tail_q) < int'(RN));

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q        <= S_IDLE;
      row_q          <= '0;
      step_q         <= '0;
      k_q            <= 4'd1;
      m_tail_q       <= '0;
      n_tail_q       <= '0;
      fmt_q          <= MXF_FP8;
      load_q         <= 1'b1;
      store_q        <= 1'b1;
      zero_q         <= 1'b0;
      acc_id_q       <= '0;
      killed_q       <= 1'b0;
      shadow_valid_q <= 1'b0;
      shadow_owner_q <= '0;
      dirty_q        <= 1'b0;
      a_q            <= '0;
      b_q            <= '0;
      a_have_q       <= 1'b0;
      b_have_q       <= 1'b0;
      done_o         <= 1'b0;
      perf_cycles_o  <= '0;
    end else begin
      done_o <= 1'b0;
      if (flush_i) begin
        // Any pass in flight is abandoned; a store that has started is not. The distinction is
        // the whole of "Atomicity" in the header: rows already written cannot be recalled, so
        // the drain is allowed to finish and the completion is suppressed afterwards.
        killed_q <= 1'b1;
        if (state_q != S_STORE) begin
          if (state_q != S_IDLE) shadow_valid_q <= 1'b0;
          state_q  <= S_IDLE;
          a_have_q <= 1'b0;
          b_have_q <= 1'b0;
        end
      end else begin
        if (state_q != S_IDLE) perf_cycles_o <= perf_cycles_o + 32'd1;
        case (state_q)
          S_IDLE: begin
            row_q    <= '0;
            step_q   <= '0;
            a_have_q <= 1'b0;
            b_have_q <= 1'b0;
            if (start_i) begin
              fmt_q    <= fmt_i;
              k_q      <= (k_i == 4'd0) ? 4'd1 : ((k_i > 4'd8) ? 4'd8 : k_i);
              m_tail_q <= clamp_row(m_tail_i);
              n_tail_q <= clamp_col(n_tail_i);
              load_q   <= load_i;
              store_q  <= store_i;
              zero_q   <= zero_i;
              acc_id_q <= acc_id_i;
              killed_q <= 1'b0;
              // All four modes compute at least one k-step; whether the tile moves is what
              // `load_i`/`store_i` decide, and a pure spill with no arithmetic is not one of
              // them (it would be a fifth mode, and nothing needs it yet).
              //
              // A zeroed acquire is the one path that does *not* spend RM cycles on the tile: the
              // shadow is cleared in the start cycle and the pass goes straight to arithmetic.
              // That is the whole reason `zero_i` exists - C = A.B should not pay 32 cycles of
              // reading zeros out of SRAM to get a base it already knows - and it is why the clear
              // is written here rather than as a load of a zero row.
              if (load_i && zero_i) begin
                // Elementwise rather than `'0`: the wide literal is a 32 kbit replication at 32 x 32
                // and `lint` rightly asks whether that is what was meant. It is - the clear is the
                // point - but a loop says it without inviting the question.
                for (int unsigned r = 0; r < RM; r++)
                  for (int unsigned c = 0; c < RN; c++) shadow_q[r][c] <= '0;
                shadow_valid_q <= 1'b1;
                shadow_owner_q <= acc_id_i;
                dirty_q        <= 1'b1;
                state_q        <= S_STEP;
              end else begin
                state_q <= load_i ? S_LOAD : S_STEP;
              end
            end
          end
          S_LOAD: begin
            // One row of the tile per cycle into the shadow.
            for (int unsigned c = 0; c < RN; c++)
              shadow_q[row_q][c] <= acc_row_i[c];
            if (row_q == IB_ROW'(RM - 1)) begin
              row_q          <= '0;
              shadow_valid_q <= 1'b1;
              shadow_owner_q <= acc_id_q;
              dirty_q        <= 1'b0;
              state_q        <= S_STEP;
            end else begin
              row_q <= row_q + IB_ROW'(1);
            end
          end
          S_STEP: begin
            // One k-step per fired beat pair: RM x RN fused dot products, all elements at once.
            // An element past the tail keeps the value the load put in it - "tail undisturbed"
            // for a tile with no mask register of its own, and the reason a column tail needs
            // no separate write path: an element that was not updated stores back unchanged.
            if (step_fire) begin
              for (int unsigned r = 0; r < RM; r++)
                for (int unsigned c = 0; c < RN; c++)
                  if (r < m_tail_q && c < n_tail_q) shadow_q[r][c] <= pe_d[r][c];
              a_have_q <= 1'b0;
              b_have_q <= 1'b0;
              if (step_q + 4'd1 >= k_q) begin
                step_q <= '0;
                row_q  <= '0;
                if (store_q) begin
                  // The last k-step is the last thing that can be abandoned. From here the pass
                  // either has permission to write (S_STORE) or parks holding the finished tile
                  // (S_GATE) - the tile port is untouched in both cases until the drain starts.
                  state_q <= commit_i ? S_STORE : S_GATE;
                end else begin
                  // Kept resident: the banked tile is now stale by exactly this pass, and the
                  // shadow is what the next K-block accumulates into.
                  shadow_valid_q <= 1'b1;
                  dirty_q        <= 1'b1;
                  state_q        <= S_IDLE;
                  done_o         <= !killed_q;
                end
              end else begin
                step_q <= step_q + 4'd1;
              end
            end else begin
              if (capture_a) begin
                a_q      <= a_data_i;
                a_have_q <= 1'b1;
              end
              if (capture_b) begin
                b_q      <= b_data_i;
                b_have_q <= 1'b1;
              end
            end
          end
          S_GATE: begin
            // Finished arithmetic, no permission to write. Nothing has been written, so `flush_i`
            // above may still drop the pass whole - which is the entire difference between this
            // state and S_STORE, and the only reason it exists rather than a wait inside it.
            if (commit_i) begin
              row_q   <= '0;
              state_q <= S_STORE;
            end
          end
          S_STORE: begin
            // Columns past the tail keep what the load put there; rows past it are not written
            // at all, which is what "tail undisturbed" has to mean for a tile with no mask
            // register of its own. Uninterruptible: see `flush_i` above.
            if (row_q == IB_ROW'(RM - 1)) begin
              row_q   <= '0;
              state_q <= S_IDLE;
              done_o  <= !killed_q;
              // A partial write-back leaves the banked tile disagreeing with the shadow, so the
              // shadow stays authoritative and is not dropped.
              dirty_q <= store_partial;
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
  // the sequencer describes: reads while loading, writes while storing. The write strobe is not
  // gated by `flush_i` - a store that has started must finish (header, "Atomicity").
  assign acc_rd_en_o   = (state_q == S_IDLE)
                         ? ((start_i && load_i && !zero_i) | tile_rd_en_i) : acc_rd_en_i_next;
  assign acc_rd_sel_o  = (state_q == S_IDLE && !(start_i && load_i && !zero_i)) ? tile_rd_sel_i
                                                                               : 1'b0;
  // The read names the tile the load is filling, and in S_IDLE the tile the *caller* named (the
  // `.h`/`.v` path), which is why the id has the same owner as the rest of the port.
  assign acc_rd_id_o   = (state_q == S_IDLE && !(start_i && load_i && !zero_i)) ? tile_rd_id_i
                                                                               : acc_id_q;
  assign acc_wr_en_o   = (state_q == S_STORE) && ({1'b0, row_q} < m_tail_q);
  assign acc_wr_id_o   = acc_id_q;
  assign acc_wr_row_o  = row_q;
  assign acc_wr_data_o = shadow_q[row_q];
  assign tile_o        = shadow_q;

  // synopsys translate_off
  // The park has to be bounded, and the bound is a bug detector rather than a timeout. A grant that
  // never arrives and a grant that arrives late are the same waveform until one of them is declared
  // illegal, and a matrix unit stuck in front of its own store is a machine that has stopped without
  // saying so. `GATE_MAX` is far past any real predecessor (a 4 KiB tile drain is 32 cycles at the
  // die's shape) and far below a bench's own watchdog.
  //
  // The message below says "start" and not the five-letter synonym for it: `scripts/check_drivers.py`
  // counts the block keywords to find extents, and one inside a string literal runs that walk off the
  // end of the file.
  localparam int unsigned GATE_MAX = 4096;
  int unsigned gate_cycles_q;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) gate_cycles_q <= 0;
    else if (state_q != S_GATE) gate_cycles_q <= 0;
    else begin
      gate_cycles_q <= gate_cycles_q + 1;
      if (gate_cycles_q > GATE_MAX)
        $fatal(1, "sxrv_mx_block: parked in S_GATE for %0d cycles with no commit grant - the store can never start, so either the grant wire is missing or the instruction that owes it can no longer retire", gate_cycles_q);
    end
  end
  // synopsys translate_on

endmodule

`endif // SXRV_MX_BLOCK_SV
