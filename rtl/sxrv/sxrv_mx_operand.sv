// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The operand store: panels of A and B with an owner, which is the one thing a buffer of flops
// cannot say.
//
// What is wrong with what it replaces. `sxrv_mxu`'s panel store is eight steps of `a_panel_q` and
// `b_panel_q` with no reset and no validity, read combinationally at the step the block is on. Its
// comment says an unwritten panel "is zero", and that sentence is the defect: the array itself is
// not reset, so on silicon an unwritten panel is whatever the flops powered up to, and the zero the
// comment claims comes from the simulator's initialisation. Two consequences follow, and both are
// the kind that survive a whole test suite:
//
//   * a `vmmacc` that runs before its operands were ever written computes with that garbage and
//     completes with fault = 0, so the only witness is a wrong number in the tile;
//   * the buffer has no notion of *whose* panel it holds. A feed that fills panel 0 while a pass is
//     reading panel 0, a kill that lands between a fill and its use, a producer from the previous
//     instruction - none of these have anywhere to be wrong. The data is simply there.
//
// So the state is the design and the array is storage. Each of `PW` panels is in one of three
// states, and everything a consumer can see is derived from them:
//
//   IDLE   nothing to present; the producer may open a fill here (`wr_start_i`)
//   FILL   beats are arriving; the producer may write, no consumer may read
//   READY  the fill committed at a known step count and an epoch; readable by a matching claimant
//
// A panel is invisible until it is committed, and the commit is the producer's statement that the
// whole panel is there - not that the last beat landed. That is the same rule as the transposer's
// (§16.12) and the DMA's `done` (§16.13.1): a beat accepted is not a beat delivered.
//
// The epoch is what makes a ping-pong buffer safe. `epoch_q[p]` increments at every commit, so a
// consumer that latched `{panel, epoch}` when it began cannot read the *next* contents of the same
// panel by accident: `rd_valid_o` compares the epoch and drops when they differ. A width of four
// bits wraps after sixteen fills, which is enough for the distance between a claim and its release
// (one pass) with four times the margin; a design that claims across more fills has to widen EPW,
// and the wrap is silent, so this is the parameter to look at first when a panel appears empty.
//
// What a consumer sees when it has no claim. `rd_data_o` is zero and `rd_valid_o` is low - zero is
// a *presentation*, not the array's contents, and the two are separate wires so that the presenter
// can be honest about which one it is doing. `sxrv_mxu` uses it exactly that way today: with the
// port tied off it presents zeros, which is what it did before this module existed, and it says so
// on `rd_valid_o` instead of leaving it to power-up state. The module that will *use* the invalid
// signal is the feed (`sxrv_mx_feed`, reports/16 section 16.8): a pass whose operand is not ready
// waits on a scoreboard, and waiting is only possible if the store can say "no".
//
// Ports and their direction of travel. One write port, one combinational read port, both addressed
// by (panel, step): `{panel, step}` is the address of one beat, which is one 32-bit word per
// element, i.e. 128 B at N = 32 - the operand width of the array and the reason this module is
// bank-shaped in reports/16 rather than byte-addressed. The read is combinational because the array
// consumes the operand in the cycle it names the step; a real SRAM macro would make it registered
// and move the prefetch into the feed, which is a change of *feed* and not of this interface.
//
// Storage is flops here. `PW = 2`, `KM = 8`, `N = 32` is 2 KiB per operand - twice the panel store
// it replaces, and the same order as the accumulator tile (4 KiB). The capacity the streaming
// design actually wants is 16 KiB per operand (2 x 16 KiB ping-pong, reports/16 section 7.2), which
// is `KM = 512` at N = 32 with a 32-bit word: a parameter, not a redesign, but a parameter that
// must not be set before there is an SRAM macro to set it with.

`ifndef SXRV_MX_OPERAND_SV
`define SXRV_MX_OPERAND_SV

module sxrv_mx_operand #(
    // Words per beat: one row of A or one row of B. 32 is the array of reports/04; 8 is what the
    // unit's bench elaborates.
    parameter int unsigned N   = 8,
    // Panels in flight. Two is the ping-pong the streaming schedule needs, and the reason the
    // epoch exists at all; a power of two, because the panel id is used as a slice index.
    parameter int unsigned PW  = 2,
    // K-words per panel: the deepest pass the panel can hold. The pass's `k` is 1..8 today, so 8
    // holds a whole pass; a K-panel (reports/16 section 7.2) sets this to 128 or 512.
    parameter int unsigned KM  = 8,
    // Epoch bits per panel. Four wraps after sixteen commits; see the header for when to widen.
    parameter int unsigned EPW = 4
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // A kill: the panel *being filled* is dropped, because nothing has been presented from it. A
    // READY panel is not dropped - it is data that was delivered, and a kill of the consumer's pass
    // is not a reason to re-fetch it.
    input  logic                        flush_i,
    // Stream abort cleanup: READY panels belong to an aborted group once its slot is gone, so they
    // return to IDLE in step with the feed's panel state. FILL is left alone so an in-flight fill
    // can finish and be discarded by the still-asserted cleanup level rather than wedging the
    // feed's step emitter against a half-cleared store.
    input  logic                        clear_ready_i,
    // ------------------------------------------------------------------ fill (the producer)
    input  logic                        wr_valid_i,
    output logic                        wr_ready_o,
    input  logic [$clog2(PW)-1:0]       wr_panel_i,
    input  logic [$clog2(KM)-1:0]       wr_step_i,
    input  logic [N-1:0][31:0]          wr_data_i,
    // The first beat of a panel. Without it a beat cannot tell "append to the fill in progress"
    // from "open a new one", and a store that guesses is a store that appends to a stale panel.
    input  logic                        wr_start_i,
    // The last beat of a panel: the commit. The panel becomes READY with `wr_step_i + 1` valid
    // steps (or `wr1_step_i + 1` when the second lane is valid), so a pass may be shorter than
    // the panel without the store having to know `k`.
    input  logic                        wr_commit_i,
    // Second write lane: an adjacent step on the same panel, written atomically with lane 0.
    // Lane 1 requires lane 0, must name `wr_step_i + 1`, and is tied low by single-beat users.
    input  logic                        wr1_valid_i,
    input  logic [$clog2(KM)-1:0]       wr1_step_i,
    input  logic [N-1:0][31:0]          wr1_data_i,
    // ------------------------------------------------------------------ read (the consumer)
    input  logic [$clog2(PW)-1:0]       rd_panel_i,
    input  logic [EPW-1:0]              rd_epoch_i,
    input  logic [$clog2(KM)-1:0]       rd_step_i,
    output logic                        rd_valid_o,
    output logic [N-1:0][31:0]          rd_data_o,
    // The claimant is done with the panel: it returns to IDLE and may be refilled. A pass is the
    // unit of ownership, so this is a pulse and not a level. It is checked against `rd_epoch_i` like
    // the read is, because a stale claimant that released would free a panel it never held - which is
    // the same bug as reading it, with a worse symptom: the producer would fill a panel a live pass
    // is still reading.
    input  logic                        rd_release_i,
    // ------------------------------------------------------------------ ownership, for a scoreboard
    // Per panel: is there a committed panel to read, and which epoch is it. A feed (or the unit)
    // reads these to decide whether it may start a pass at all, which is the question the panel
    // store it replaces could not be asked.
    output logic [PW-1:0]               ready_o,
    output logic [PW-1:0][EPW-1:0]      epoch_o,
    // Valid steps in the panel, saturating at KM: what a pass may read without running off the end
    // of what the producer actually wrote.
    output logic [PW-1:0][$clog2(KM+1)-1:0] len_o,
    // ------------------------------------------------------------------ observation
    output logic [PW-1:0][31:0]         perf_fill_o,   // panels committed
    output logic [PW-1:0][31:0]         perf_read_o    // beats presented as valid
);

  localparam int unsigned PANW = (PW > 1) ? $clog2(PW) : 1;
  localparam int unsigned STW  = (KM > 1) ? $clog2(KM) : 1;
  localparam int unsigned LEW  = $clog2(KM + 1);

  typedef enum logic [1:0] {
    P_IDLE  = 2'd0,
    P_FILL  = 2'd1,
    P_READY = 2'd2
  } pstate_e;

  pstate_e                   pstate_q[PW];
  logic [PW-1:0][EPW-1:0]    epoch_q;
  logic [PW-1:0][LEW-1:0]    len_q;
  logic [PW-1:0][31:0]       perf_fill_q, perf_read_q;

  // The array: no reset, because a beat under a panel that is not READY is unreachable - every read
  // is gated by `rd_valid_o`, which is derived from state that *is* reset. That is the whole
  // difference from the store this replaces: the contents may be anything, and nothing can see them
  // until a commit says they are there.
  logic [PW-1:0][KM-1:0][N-1:0][31:0] mem_q;

  // ------------------------------------------------------------------ fill
  logic                        wr_hit;
  logic                        step_fits;

  assign step_fits = (32'(wr_step_i) < 32'(KM)) &&
                     (!wr1_valid_i ||
                      ((32'(wr1_step_i) < 32'(KM)) &&
                       (32'(wr1_step_i) == (32'(wr_step_i) + 32'd1))));

  // Ready is a statement about the panel the producer names, and it must not depend on `wr_valid_i`
  // - a producer that only presents `valid` when `ready` is high would deadlock against a store that
  // only raises `ready` when `valid` arrives.
  always_comb begin
    if (wr_start_i)
      wr_ready_o = (pstate_q[wr_panel_i] == P_IDLE);
    else
      wr_ready_o = (pstate_q[wr_panel_i] == P_FILL);
  end

  assign wr_hit = wr_valid_i && wr_ready_o && step_fits;

  // ------------------------------------------------------------------ read
  // `rd_valid_o` is the conjunction of the four things that must hold, and each of them is a
  // separate failure a bench can stage: the panel was committed (READY), it is the contents the
  // claimant asked for (epoch), the step is inside what was written (len), and the step exists at
  // all (KM).
  assign rd_valid_o = (pstate_q[rd_panel_i] == P_READY) &&
                      (epoch_q[rd_panel_i] == rd_epoch_i) &&
                      (LEW'(rd_step_i) < len_q[rd_panel_i]);

  always_comb begin
    rd_data_o = '0;
    if (rd_valid_o) rd_data_o = mem_q[rd_panel_i][rd_step_i];
  end

  for (genvar p = 0; p < PW; p++) begin : gen_obs
    assign ready_o[p] = (pstate_q[p] == P_READY);
    assign epoch_o[p] = epoch_q[p];
    assign len_o[p]   = len_q[p];
  end

  // ------------------------------------------------------------------ state
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      for (int unsigned p = 0; p < PW; p++) pstate_q[p] <= P_IDLE;
      epoch_q     <= '0;
      len_q       <= '0;
      perf_fill_q <= '0;
      perf_read_q <= '0;
    end else begin
      if (wr_hit) begin
        mem_q[wr_panel_i][wr_step_i] <= wr_data_i;
        if (wr1_valid_i) mem_q[wr_panel_i][wr1_step_i] <= wr1_data_i;
        len_q[wr_panel_i] <= (wr1_valid_i ? LEW'(wr1_step_i) : LEW'(wr_step_i)) + LEW'(1);
        if (wr_start_i) pstate_q[wr_panel_i] <= P_FILL;
        if (wr_commit_i) begin
          // Commit and start in the same cycle is a one-beat panel, which is legal: `start` opens
          // it and `commit` says it is whole. The order below is what makes that work, and it is
          // the reason both fields are tested here rather than in two places.
          pstate_q[wr_panel_i] <= P_READY;
          epoch_q[wr_panel_i]  <= epoch_q[wr_panel_i] + EPW'(1);
          perf_fill_q[wr_panel_i] <= perf_fill_q[wr_panel_i] + 32'd1;
        end
      end
      // A release returns the panel to the producer, and it is checked against the epoch like the
      // read is: a stale claimant that released would free a panel it never held, and the producer
      // would then fill a panel a live pass is still reading. The one case that cannot be honoured
      // in the same cycle is a beat landing in the very panel being released - the write has already
      // been accepted - so the release waits instead, which loses nothing: the panel is still
      // committed and the claimant can pulse again.
      if (rd_release_i && (pstate_q[rd_panel_i] == P_READY) &&
          (epoch_q[rd_panel_i] == rd_epoch_i) &&
          !(wr_hit && (wr_panel_i == rd_panel_i)))
        pstate_q[rd_panel_i] <= P_IDLE;
      // The kill drops the fill, not the committed panel: nothing has been presented from a fill,
      // so it is not visible anywhere and dropping it is free.
      if (flush_i) begin
        for (int unsigned p = 0; p < PW; p++)
          if (pstate_q[p] == P_FILL) pstate_q[p] <= P_IDLE;
      end
      if (clear_ready_i) begin
        for (int unsigned p = 0; p < PW; p++)
          if ((pstate_q[p] == P_READY) || (pstate_q[p] == P_FILL))
            pstate_q[p] <= P_IDLE;
      end
      if (rd_valid_o) perf_read_q[rd_panel_i] <= perf_read_q[rd_panel_i] + 32'd1;
    end
  end

  assign perf_fill_o = perf_fill_q;
  assign perf_read_o = perf_read_q;

  // ------------------------------------------------------------------ checks the ports rely on
  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni) begin
      // A beat whose step is past the panel is a caller that thinks the panel is deeper than it is;
      // it is dropped here rather than written past the end of the array, and said out loud.
      if (wr1_valid_i && !wr_valid_i)
        $fatal(1, "sxrv_mx_operand: second write lane asserted without the first");
      if (wr_valid_i && wr_ready_o) begin
        if (32'(wr_step_i) >= 32'(KM))
          $fatal(1, "sxrv_mx_operand: write to step %0d of a %0d-step panel", wr_step_i, KM);
        if (wr1_valid_i && (32'(wr1_step_i) != (32'(wr_step_i) + 32'd1)))
          $fatal(1, "sxrv_mx_operand: second lane step %0d is not adjacent to step %0d",
                 wr1_step_i, wr_step_i);
        if (wr1_valid_i && (32'(wr1_step_i) >= 32'(KM)))
          $fatal(1, "sxrv_mx_operand: second lane write to step %0d of a %0d-step panel",
                 wr1_step_i, KM);
      end
      // A commit that does not close the fill is the producer losing track of its own panel: the
      // panel would stay FILL forever and the pass that waits for it would wait forever.
      if (wr_valid_i && wr_ready_o && wr_commit_i && (pstate_q[wr_panel_i] != P_FILL) &&
          !wr_start_i)
        $fatal(1, "sxrv_mx_operand: commit on panel %0d, which is not being filled", wr_panel_i);
    end
  end
  // synopsys translate_on

endmodule

`endif
