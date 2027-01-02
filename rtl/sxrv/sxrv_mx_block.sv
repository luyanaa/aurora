// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The matrix block: the PE array, its two PE-local accumulator slots, and the k-step sequencer
// that turns `vmmacc.k32` into arithmetic.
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
// ---------------------------------------------------------------------------------------
// Two slots, and why one was not enough
//
// The invariant the accumulator storage owes the machine is reports/16 section 16.19:
//
//     for every architectural accumulator, at every instant, a complete and recoverable
//     committed version exists somewhere.
//
// One destructively updated bank cannot serve the recurrence's intermediate sums and a retired
// resident result at once: the first k-step of a younger pass would overwrite the state an older
// retired instruction had made architectural, and a squash would then lose it. So the block has
// two PE-local slots (`slot_q[NSLOT]`, two by default): the working version of the pass in
// flight lives in `dst_slot_i`, and the committed version it continues lives in `src_slot_i`.
// `sxrv_mx_tilemap` owns which slot is which; the block is the storage and the arithmetic.
//
// A pass that continues a resident accumulator does not copy the tile first. On the first fired
// k-step, the PE's `c_i` reads `src_slot_i` while the write goes to `dst_slot_i`; every later
// step reads back from `dst_slot_i`. That is the "first-step source select" schedule of section
// 16.19.2 and it is why a resident pass costs its k steps and nothing else. The same write also
// copies the source element when it is outside the M/N tail (`active_element` false), so the
// destination's tail keeps the committed value instead of whatever the slot held before -
// tail-undisturbed has to mean the base's tail, not rust from a recycled slot.
//
// A zeroed acquire (`zero_i`) clears `dst_slot_i` in the start cycle and reads no base at all.
// A cold acquire loads the SRAM rows into `dst_slot_i` (`load_i` with `base_shadow_i` low) and
// then runs the k steps against what it loaded. A resident pass (`base_shadow_i` high) skips
// the load stage: the base is already in the committed slot and is read on the first k-step.
//
// A pure spill (`spill_i`) writes `src_slot_i` rows back to the accumulator's SRAM home with no
// arithmetic: it is the drain `sxrv_mx_tilemap` asks for when a committed version must leave a
// slot to make room for another pass. It is the fifth mode the single-shadow version did not
// need, and eviction is the consumer that makes it necessary.
//
// ---------------------------------------------------------------------------------------
// Residency: the tile is the unit's state, not the instruction's
//
// `load_i` and `store_i` say whether *this* pass moves the accumulator through the banked tile:
//
//   load store  what it is                          cost
//   1    1      one-shot pass (what a lone vmmacc   RM + k + RN
//               has to do)
//   1    0      acquire: load/zero a tile, then      RM + k (or k if already resident)
//               keep it resident
//   0    0      reside: a K-block of a GEMM that     k
//               neither loads nor stores
//   0    1      drain: the last K-block, or the      k + RM
//               committed tile written back
//
// `zero_i` with `load_i` clears the destination in the start cycle instead of reading it, so
// C = A.B costs k instead of RM + k. `zero_i` without `load_i` is refused by the decoder: a
// resident tile has no base to replace and a bare clear is not an operation anything asked for.
//
// `base_shadow_i` and `src_slot_i`/`dst_slot_i` come from the tile map. The block itself no
// longer carries a residency valid bit or owner: every accumulator has a committed version
// somewhere, and whether a pass's base is in a slot or in SRAM is a location question the map
// answers, not a legality question the block could refuse.
//
// ---------------------------------------------------------------------------------------
// Atomicity: the store is the commit point
//
// The accumulator tile is architectural state, so a killed pass must not leave it half updated.
// Two rules give that, and both are in the sequencer rather than in the caller:
//
//   * a kill before the store discards the pass. The working slot is abandoned (its contents
//     are not architectural) and the banked tile is never written, so the accumulator keeps the
//     committed version it had before the instruction - not the products of a half-finished k
//     loop;
//   * a kill *during* the store does not stop it. The store is uninterruptible for exactly the
//     reason a store buffer's commit is: rows already written cannot be recalled, so stopping
//     half way is the one outcome that produces a mixture of the old and the new tile. `flush_i`
//     is ignored while `state_q == S_STORE`, the drain runs to completion, and the completion is
//     suppressed afterwards because the entry that would have been completed is the entry the
//     kill already removed. The same applies to a spill: writing a *committed* version home is
//     not speculative state.
//
// The tile therefore only ever moves old -> new atomically. A subsequent pass that wants the
// working version must re-acquire it or use the committed slot the map names, because the
// killed pass's partial working slot is not published.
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
// parks in `S_GATE`, holding the finished tile in the working slot and *not touching the tile
// port*. Two exits:
//
//   commit_i  the drain runs to completion (S_STORE, RM writes, RM cycles) and reports done;
//   flush_i   the pass is dropped whole: no row written, no completion. This is why the park is a
//             state and not a wait inside S_STORE - a state that has not written anything is still
//             abandonable, and `flush_i` above reaches it.
//
// A pure spill is gated differently: it writes back a *committed* version, so it does not need
// the pass's pre-retire grant and does not park in S_GATE.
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
// actually computes and the working slot changes - is the cycle both operands are present,
// whoever arrived first. So the array stalls rather than dropping a beat, which is the only
// behaviour that can be connected to a memory system that backpressures.
//
// A tag that does not match the current step is not consumed. That is a correctness rule, not a
// buffering shortcut: the panel for step s must not land in the multiply of step s+1, and with
// the tag checked at the point of use the feed can be a plain FIFO ordered by step.
//
// Sequencing, and what it deliberately does not do. One pass in flight; a tail (`m_tail_i`,
// `n_tail_i`) suppresses the *write* of rows and columns past it while still computing them.
// An operand prefetch belongs to whoever owns the operands.
//
// Readback. While idle, the caller may read either the banked SRAM tile (`tile_rd_*` passed
// through to the tile port, as before) or a shadow slot (`tile_rd_shadow_i`, `tile_rd_slot_i`).
// The shadow read is registered on the same edge as the banked tile's read, so the two paths
// have the same one-cycle latency and `sxrv_mxu` can mux them from the committed location the
// tile map reports.
//
// Dispatch. The port list is standalone - no `sxrv_pkg::disp_req_t`, no VIQ index, no tag -
// because this file is arithmetic and the thing that dispatches to it is `sxrv_mxu`.

`ifndef SXRV_MX_BLOCK_SV
`define SXRV_MX_BLOCK_SV

module sxrv_mx_block #(
    parameter int unsigned RM  = 32,   // accumulator rows (M): one PE per element
    parameter int unsigned RN  = 32,   // accumulator columns (N)
    parameter int unsigned EPW = 4,    // elements per word the array is built for
    // PE-local slots. Two is what makes a commit a pointer update instead of a 4 KiB copy
    // (reports/16 section 16.19.2).
    parameter int unsigned NSLOT = 2,
    // Physical accumulator pool size. The logical accumulator id is resolved by the tile map to
    // a physical home id, and the block addresses only the physical pool.
    parameter int unsigned PHYS_TILES = 8,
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
    // `load_i` = fetch the base from the banked tile when it is not already in a shadow;
    // `store_i` = write the working slot back to the banked tile. Both 0 is a K-block of a GEMM
    // that keeps accumulating in a shadow. `zero_i` clears the destination in the start cycle.
    input  logic                      load_i,
    input  logic                      store_i,
    input  logic [PID_W-1:0]          home_id_i,
    input  logic                      zero_i,
    // Architectural base is zero (uninitialized logical accumulator): clear the destination
    // instead of loading a home, exactly like `zero_i` but without replacing an existing base.
    input  logic                      base_zero_i,
    // The tile map's answer: the base is in `src_slot_i` (skip the load and read it on the first
    // k-step); the working version goes to `dst_slot_i`. `preserve_base_i` is the cold-store
    // case: before computing or storing, copy the old SRAM tile into `src_slot_i` so the old
    // committed version survives until retirement, then compute from that copy. `base_saved_o`
    // says the copy is complete and the map may name it. `spill_i` writes `src_slot_i` back to
    // the banked tile with no arithmetic (eviction drain).
    input  logic                      base_shadow_i,
    input  logic [$clog2(NSLOT)-1:0]  src_slot_i,
    input  logic [$clog2(NSLOT)-1:0]  dst_slot_i,
    input  logic                      preserve_base_i,
    output logic                      base_saved_o,
    input  logic                      spill_i,
    // Recall: copy a committed SRAM home into `dst_slot_i` with no arithmetic. Used by the tile
    // map to free a home for another accumulator when the physical pool is full. The copy is
    // committed state movement, so `flush_i` does not cancel it.
    input  logic                      recall_i,
    output logic                      recall_done_o,
    // Tails: rows >= m_tail and columns >= n_tail keep their accumulator value. Zero means
    // "all of them", because a zero-length tile is not a tile.
    input  logic [$clog2(RM+1)-1:0]   m_tail_i,
    input  logic [$clog2(RN+1)-1:0]   n_tail_i,
    output logic                      busy_o,
    output logic                      done_o,
    // The commit grant: this pass may write its tile. Driven by whoever knows that nothing older
    // can still squash it (`sxrv_mxu` latches the sequencer's grant against (idx, xid)). It is
    // only consulted by a pass that stores; a resident pass and a spill ignore it.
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
    output logic [PID_W-1:0]          acc_wr_id_o,
    output logic [$clog2(RM)-1:0]     acc_wr_row_o,
    output logic [RN-1:0][31:0]       acc_wr_data_o,
    output logic                      acc_rd_en_o,
    output logic [PID_W-1:0]          acc_rd_id_o,
    output logic                      acc_rd_sel_o,
    output logic [$clog2(RM > RN ? RM : RN)-1:0] acc_rd_idx_o,
    input  logic [RN-1:0][31:0]       acc_row_i,
    input  logic [RM-1:0][31:0]       acc_col_i,
    // A read of the tile by whoever owns it while the block is idle: this is the `.h`/`.v`
    // path (`vld.acc`). The block drives the tile port while it is busy and passes the caller
    // through when it is not, so exactly one owner exists at any time and the tile needs no
    // arbitration. When `tile_rd_shadow_i` is high the read is served from `tile_rd_slot_i`
    // instead of the banked tile, with the same one-cycle registered latency.
    input  logic                      tile_rd_en_i,
    input  logic                      tile_rd_sel_i,
    input  logic [IW-1:0]             tile_rd_idx_i,
    input  logic [PID_W-1:0]          tile_rd_id_i,
    input  logic                      tile_rd_shadow_i,
    input  logic [$clog2(NSLOT)-1:0]  tile_rd_slot_i,
    // ------------------------------------------------------------------ bridge row write
    // The VMRB data path writes one accumulator row at a time while the block is idle. A
    // shadow-slot target writes `slot_q[br_wr_slot_i][br_wr_row_i]`; an SRAM target drives
    // the banked tile's write port combinationally (used by vmflush to materialize a
    // committed shadow version into its home). The bridge never runs while an arithmetic
    // pass or a spill is in flight, so the idle gate is the whole arbitration.
    input  logic                      br_wr_en_i,
    input  logic                      br_wr_sram_i,
    input  logic [$clog2(NSLOT)-1:0]  br_wr_slot_i,
    input  logic [PID_W-1:0]          br_wr_id_i,
    input  logic [$clog2(RM)-1:0]     br_wr_row_i,
    input  logic [RN-1:0][31:0]       br_wr_data_i,
    // ------------------------------------------------------------------ observation
    // The registered shadow read data (row or column, matching `tile_rd_sel_i`). The active
    // working slot, and the pass counter.
    output logic [((RM > RN) ? RM : RN)-1:0][31:0] shadow_rd_data_o,
    output logic [RM-1:0][RN-1:0][31:0] tile_o,
    output logic [31:0]               perf_cycles_o,
    // Observation counters for the cost model: FEDP-active cycles (a k-step actually fired),
    // cycles spent in S_STEP waiting for an operand beat, and cycles parked in S_GATE waiting
    // for the commit grant. Auto-reloads are counted by `sxrv_mx_tilemap` (`perf_reload_o`).
    output logic [31:0]               perf_fedp_active_o,
    output logic [31:0]               perf_operand_stall_o,
    output logic [31:0]               perf_retire_wait_o
);

  import sxrv_mx_pkg::*;

  localparam int unsigned IB_ROW = $clog2(RM);
  localparam int unsigned IB_COL = $clog2(RN);
  localparam int unsigned TB_ROW = $clog2(RM + 1);
  localparam int unsigned TB_COL = $clog2(RN + 1);
  localparam int unsigned IB_IDX = IW;
  localparam int unsigned SB     = $clog2(NSLOT);
  localparam int unsigned PID_W  = $clog2(PHYS_TILES);
  localparam int unsigned TMAX   = (RM > RN) ? RM : RN;

  // Three bits now, and the four original values keep their numbers so that a bench watching for
  // the store (`state_q == 3`) still means what it meant. The new state takes the next free value
  // rather than being wedged in beside the one it is most like, because the placement is what keeps
  // every existing probe honest.
  typedef enum logic [2:0] {
    S_IDLE  = 3'd0,
    S_LOAD  = 3'd1,
    S_STEP  = 3'd2,
    S_STORE = 3'd3,
    S_GATE  = 3'd4,
    S_COPY  = 3'd5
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
  logic [PID_W-1:0]              acc_id_q;
  logic                          recall_q;
  logic [SB-1:0]                 base_slot_q;
  logic [SB-1:0]                 work_slot_q;
  logic                          base_shadow_q;
  logic                          first_step_q;
  logic                          spill_q;
  // The pass was killed. Set by `flush_i` in any state, cleared when a new pass starts, and the
  // one thing that decides whether the completion is announced: a drain that finishes after a
  // kill still updates the tile and still must not report done.
  logic                          killed_q;

  // The two PE-local slots: every element at once, wired to the PE array.
  logic [RM-1:0][RN-1:0][31:0]   slot_q [NSLOT];
  logic [RM-1:0][RN-1:0][31:0]   pe_d;
  logic [TMAX-1:0][31:0]         shadow_rd_data_q;
  logic                          acc_rd_en_i_next;
  logic                          load_start;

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
  // Both present: the PE array computes this cycle and the working slot changes. Whoever arrived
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
  // On the first k-step of a pass whose base is in a shadow, C comes from the committed source
  // slot; every later step reads the working slot it just wrote.
  logic first_base;
  assign first_base = (state_q == S_STEP) && first_step_q && base_shadow_q;

  for (genvar r = 0; r < RM; r++) begin : g_row
    for (genvar c = 0; c < RN; c++) begin : g_col
      sxrv_mx_pe #(
          .KW (1),
          .EPW(EPW)
      ) i_pe (
          .fmt_i(fmt_q),
          .a_i  (a_use[r]),
          .b_i  (b_use[c]),
          .c_i  (first_base ? slot_q[base_slot_q][r][c] : slot_q[work_slot_q][r][c]),
          .d_o  (pe_d[r][c])
      );
    end
  end

  // ------------------------------------------------------------------ sequencing
  assign busy_o        = (state_q != S_IDLE);
  // A parked pass is busy: the tile port is still the block's, and a dispatch accepted now would
  // overwrite the working slot it is holding.
  assign commit_wait_o = (state_q == S_GATE);
  assign step_o        = step_q;
  // One owner of the tile port at a time. While the sequencer is busy it drives the port; in
  // S_IDLE the caller does, which is the `.h`/`.v` path. The start cycle is the one overlap:
  // the sequencer must already be requesting row 0 there, so `start_i` wins over the caller -
  // and only when this pass actually loads the banked tile, because a resident/zero/spill pass
  // must not touch it on the start cycle.
  assign load_start = (state_q == S_IDLE) && start_i && (load_i || recall_i) && !zero_i && !base_zero_i &&
                      !base_shadow_i && !spill_i && !preserve_base_i;
  // A cold store copies the old SRAM home into the preserve slot before it computes or overwrites
  // anything. The copy uses the same one-request-ahead schedule as S_LOAD, so the first copy
  // cycle captures a valid row 0.
  logic copy_start;
  assign copy_start = (state_q == S_IDLE) && start_i && preserve_base_i && !spill_i;

  // Bridge SRAM write: only while idle, never in the start cycle, and never in a kill cycle.
  logic br_sram_wr_fire;
  assign br_sram_wr_fire = (state_q == S_IDLE) && !start_i && !flush_i &&
                           br_wr_en_i && br_wr_sram_i;

  assign acc_rd_idx_o = (state_q == S_IDLE && !(load_start || copy_start)) ? tile_rd_idx_i
                      : ((state_q == S_IDLE) ? IB_IDX'(0) : acc_rd_idx_o_pad(row_q + IB_ROW'(1)));

  // The tile's read is registered (see `sxrv_mx_acc`), so the load is one request ahead of its
  // data: the request for row 0 is issued in the cycle `start_i` arrives, and each cycle of
  // S_LOAD captures the row requested in the previous one while requesting the next. A load
  // that read and captured in the same cycle would capture the previous row's data and the
  // first row would be garbage - and a matrix unit that is one row off is worse than one that
  // is slow, which is why this is a comment and not a footnote.
  assign acc_rd_en_i_next = load_start || copy_start ||
                            (((state_q == S_LOAD) || (state_q == S_COPY)) &&
                             (row_q != IB_ROW'(RM - 1)));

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
      recall_q       <= 1'b0;
      recall_done_o  <= 1'b0;
      base_slot_q    <= '0;
      work_slot_q    <= '0;
      base_shadow_q  <= 1'b0;
      first_step_q   <= 1'b0;
      spill_q        <= 1'b0;
      killed_q       <= 1'b0;
      for (int unsigned s = 0; s < NSLOT; s++)
        for (int unsigned r = 0; r < RM; r++)
          for (int unsigned c = 0; c < RN; c++)
            slot_q[s][r][c] <= '0;
      a_q            <= '0;
      b_q            <= '0;
      a_have_q       <= 1'b0;
      b_have_q       <= 1'b0;
      done_o         <= 1'b0;
      perf_cycles_o  <= '0;
      perf_fedp_active_o   <= '0;
      perf_operand_stall_o <= '0;
      perf_retire_wait_o   <= '0;
    end else begin
      done_o <= 1'b0;
      recall_done_o <= 1'b0;
      if (state_q != S_IDLE) perf_cycles_o <= perf_cycles_o + 32'd1;
      if (step_fire) perf_fedp_active_o <= perf_fedp_active_o + 32'd1;
      if ((state_q == S_STEP) && !step_fire)
        perf_operand_stall_o <= perf_operand_stall_o + 32'd1;
      if (state_q == S_GATE) perf_retire_wait_o <= perf_retire_wait_o + 32'd1;
      if (flush_i) begin
        // Any pass in flight is abandoned; a store (or a spill) that has started is not. The
        // distinction is the whole of "Atomicity" in the header: rows already written cannot be
        // recalled, so the drain keeps advancing its row cursor even while `flush_i` is held and
        // the completion is suppressed afterwards. A pass in any other state is dropped whole.
        if (!recall_q) killed_q <= 1'b1;
        if (state_q != S_STORE && !recall_q) begin
          state_q  <= S_IDLE;
          a_have_q <= 1'b0;
          b_have_q <= 1'b0;
        end
      end
      if (!flush_i || state_q == S_STORE || recall_q) begin
        case (state_q)
          S_IDLE: begin
            row_q    <= '0;
            step_q   <= '0;
            a_have_q <= 1'b0;
            b_have_q <= 1'b0;
            if (start_i) begin
              fmt_q         <= fmt_i;
              k_q           <= (k_i == 4'd0) ? 4'd1 : ((k_i > 4'd8) ? 4'd8 : k_i);
              m_tail_q      <= clamp_row(m_tail_i);
              n_tail_q      <= clamp_col(n_tail_i);
              load_q        <= load_i;
              store_q       <= store_i;
              zero_q        <= zero_i;
              acc_id_q      <= home_id_i;
              recall_q      <= recall_i;
              base_slot_q   <= src_slot_i;
              work_slot_q   <= spill_i ? src_slot_i : dst_slot_i;
              // A preserve pass reads the old committed tile from the copy it is about to make, so
              // its first k-step forwards from `base_slot_q` exactly like a resident base shadow.
              // A zeroed pass still has no base to read; the copy is only for rollback.
              base_shadow_q <= (base_shadow_i || preserve_base_i) && !zero_i && !spill_i;
              first_step_q  <= 1'b1;
              spill_q       <= spill_i;
              killed_q      <= 1'b0;
              // The four compute modes differ only in what they do before/after the k steps;
              // the fifth, spill, writes a committed slot home with no arithmetic at all.
              if (spill_i) begin
                state_q <= S_STORE;
              end else if (recall_i) begin
                state_q <= S_LOAD;
              end else if (preserve_base_i) begin
                // Cold store: copy the old SRAM home into the preserve slot first, then compute
                // from that copy (or from zero) and overwrite SRAM only after the map has been
                // told the old committed version is recoverable there.
                if (zero_i) begin
                  for (int unsigned r = 0; r < RM; r++)
                    for (int unsigned c = 0; c < RN; c++) slot_q[dst_slot_i][r][c] <= '0;
                end
                state_q <= S_COPY;
              end else if (zero_i || base_zero_i) begin
                // A zeroed acquire (or an uninitialized logical accumulator whose base is
                // architecturally zero) is the one path that does *not* spend RM cycles on the
                // tile:
                // the destination is cleared in the start cycle and the pass goes straight to
                // arithmetic. That is the whole reason `zero_i` exists - C = A.B should not pay
                // 32 cycles of reading zeros out of SRAM to get a base it already knows.
                // Elementwise rather than `'0` for the same reason as before: a wide literal is
                // a 32 kbit replication at 32 x 32 and the clear is a loop.
                for (int unsigned r = 0; r < RM; r++)
                  for (int unsigned c = 0; c < RN; c++) slot_q[dst_slot_i][r][c] <= '0;
                state_q <= S_STEP;
              end else if (base_shadow_i) begin
                // The base is already in the committed slot: no copy, no load, straight to the
                // k steps, whose first PE read selects the source slot.
                state_q <= S_STEP;
              end else begin
                state_q <= load_i ? S_LOAD : S_STEP;
              end
            end else if (br_wr_en_i && !br_wr_sram_i) begin
              // Bridge row update into a shadow slot. The bridge only addresses the block
              // while it is idle; a kill suppresses the write through the outer flush gate.
              for (int unsigned c = 0; c < RN; c++)
                slot_q[br_wr_slot_i][br_wr_row_i][c] <= br_wr_data_i[c];
            end
          end
          S_LOAD: begin
            // One row of the tile per cycle into the destination slot.
            for (int unsigned c = 0; c < RN; c++)
              slot_q[work_slot_q][row_q][c] <= acc_row_i[c];
            if (row_q == IB_ROW'(RM - 1)) begin
              row_q <= '0;
              if (recall_q) begin
                state_q       <= S_IDLE;
                recall_q      <= 1'b0;
                recall_done_o <= 1'b1;
              end else begin
                state_q <= S_STEP;
              end
            end else begin
              row_q <= row_q + IB_ROW'(1);
            end
          end
          S_COPY: begin
            // One row per cycle from the old SRAM tile into the preserve slot. `base_saved_o`
            // pulses on the last capture so the tile map promotes the copy to the committed
            // version before any store can begin.
            for (int unsigned c = 0; c < RN; c++)
              slot_q[base_slot_q][row_q][c] <= acc_row_i[c];
            if (row_q == IB_ROW'(RM - 1)) begin
              row_q   <= '0;
              state_q <= S_STEP;
            end else begin
              row_q <= row_q + IB_ROW'(1);
            end
          end
          S_STEP: begin
            // One k-step per fired beat pair: RM x RN fused dot products, all elements at once.
            // An element past the tail keeps the value the base had - "tail undisturbed" for a
            // tile with no mask register of its own. On the first write that value comes from
            // the committed source slot when the base is in a shadow, not from whatever the
            // destination slot held before; the destination's tail has to be the base's tail.
            if (step_fire) begin
              for (int unsigned r = 0; r < RM; r++)
                for (int unsigned c = 0; c < RN; c++) begin
                  if (r < m_tail_q && c < n_tail_q)
                    slot_q[work_slot_q][r][c] <= pe_d[r][c];
                  else if (first_step_q && base_shadow_q)
                    slot_q[work_slot_q][r][c] <= slot_q[base_slot_q][r][c];
                end
              first_step_q <= 1'b0;
              a_have_q     <= 1'b0;
              b_have_q     <= 1'b0;
              if (step_q + 4'd1 >= k_q) begin
                step_q <= '0;
                row_q  <= '0;
                if (store_q) begin
                  // The last k-step is the last thing that can be abandoned. From here the pass
                  // either has permission to write (S_STORE) or parks holding the finished tile
                  // (S_GATE) - the tile port is untouched in both cases until the drain starts.
                  state_q <= commit_i ? S_STORE : S_GATE;
                end else begin
                  // Kept resident: the working slot is the new version and the pass's done pulse
                  // tells the tile map that the pending version is complete.
                  state_q <= S_IDLE;
                  done_o  <= !killed_q;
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
            // Every row is written, including rows and columns outside the M/N tail (their
            // values were carried from the base in the working slot). A store that publishes
            // SRAM as the accumulator's home owes the map a complete tile. Uninterruptible:
            // see `flush_i` above. A spill writes the whole committed slot and reports no
            // completion of its own.
            if (row_q == IB_ROW'(RM - 1)) begin
              row_q   <= '0;
              state_q <= S_IDLE;
              spill_q <= 1'b0;
              if (!spill_q && !killed_q && !flush_i) done_o <= 1'b1;
            end else begin
              row_q <= row_q + IB_ROW'(1);
            end
          end
          default: state_q <= S_IDLE;
        endcase
      end
    end
  end

  // The shadow read port, registered on the same edge as the banked tile's read so the two have
  // the same latency. A row read returns the row's columns; a column read returns the column's
  // rows; elements beyond the configured dimension of a row/column (rectangular tiles) are zero.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      shadow_rd_data_q <= '0;
    end else if (state_q == S_IDLE && tile_rd_en_i && tile_rd_shadow_i) begin
      if (tile_rd_sel_i) begin
        for (int unsigned r = 0; r < RM; r++)
          shadow_rd_data_q[r] <= slot_q[tile_rd_slot_i][r][IB_COL'(tile_rd_idx_i)];
        for (int unsigned r = RM; r < TMAX; r++)
          shadow_rd_data_q[r] <= '0;
      end else begin
        for (int unsigned c = 0; c < RN; c++)
          shadow_rd_data_q[c] <= slot_q[tile_rd_slot_i][IB_ROW'(tile_rd_idx_i)][c];
        for (int unsigned c = RN; c < TMAX; c++)
          shadow_rd_data_q[c] <= '0;
      end
    end
  end

  // Port strobes are a function of the state, so that the tile sees exactly the access pattern
  // the sequencer describes: reads while loading, writes while storing. The write strobe is not
  // gated by `flush_i` - a store that has started must finish (header, "Atomicity").
  assign acc_rd_en_o   = (state_q == S_IDLE)
                         ? (load_start | copy_start | (tile_rd_en_i && !tile_rd_shadow_i))
                         : acc_rd_en_i_next;
  assign acc_rd_sel_o  = (state_q == S_IDLE && !(load_start || copy_start)) ? tile_rd_sel_i : 1'b0;
  // The read names the tile the load is filling, and in S_IDLE the tile the *caller* named (the
  // `.h`/`.v` path), which is why the id has the same owner as the rest of the port. In the
  // start cycle the id is the incoming `acc_id_i` because `acc_id_q` still holds the previous
  // pass's tile.
  assign acc_rd_id_o   = (state_q == S_IDLE && !(load_start || copy_start)) ? tile_rd_id_i
                       : ((state_q == S_IDLE) ? home_id_i : acc_id_q);
  // A store materializes the complete tile, not only the rows inside the M tail: the tile map
  // publishes SRAM as the committed home and frees the slots, so a row left stale would be
  // architectural data loss. Tail suppression belongs to the compute, not to the write-back.
  // A spill writes the whole committed slot home as well. While the block is idle the bridge
  // may use the same write port to materialize a committed shadow row by row (vmflush).
  assign acc_wr_en_o   = (state_q == S_STORE) || br_sram_wr_fire;
  assign acc_wr_id_o   = (state_q == S_STORE) ? acc_id_q : br_wr_id_i;
  assign acc_wr_row_o  = (state_q == S_STORE) ? row_q : br_wr_row_i;
  assign acc_wr_data_o = (state_q == S_STORE)
                         ? (spill_q ? slot_q[base_slot_q][row_q] : slot_q[work_slot_q][row_q])
                         : br_wr_data_i;
  assign base_saved_o  = (state_q == S_COPY) && (row_q == IB_ROW'(RM - 1)) && !flush_i;
  assign shadow_rd_data_o = shadow_rd_data_q;
  assign tile_o        = slot_q[work_slot_q];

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

  // `acc_col_i` is part of the common tile-port shape (the `.v` direction) and is not consumed by
  // this block's row-oriented store/load arithmetic; keep it explicit so a lint run knows it is
  // intentionally unused rather than accidentally dangling.
  logic unused_ok;
  assign unused_ok = &{1'b0, acc_col_i, load_q, zero_q};

endmodule

`endif // SXRV_MX_BLOCK_SV
