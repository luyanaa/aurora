// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Which version of an accumulator is the architectural one, and where it lives.
//
// The problem this module exists for, stated as an instruction sequence rather than as a rule:
//
//   I0  vmmacc acc0, load = 1, store = 0     acquire, keep it resident
//   I1  vmmacc acc0, load = 0, store = 0     continue it in the shadow
//   I2  vmmacc acc0, load = 0, store = 1     drain it
//
// I0 retires. I1 runs and is squashed. Before this module, the shadow either held I1's half-finished
// sums or had been dropped - and in both cases *I0's* result, which the machine had already made
// architectural, was gone: I1 overwrote it on its first k-step, and a kill threw away the shadow it
// had overwritten. That is not a younger instruction committing early; it is an older retired
// instruction's state being destroyed by a younger one. A gate on the store does not help, because
// the destruction happens long before any store.
//
// The invariant, and it is the whole design:
//
//   for every architectural accumulator, at every instant, a complete and recoverable committed
//   version exists somewhere.
//
// So the partial sums of the pass in flight cannot live in the same storage as the committed value.
// This module is the bookkeeping that keeps the two apart: eight architectural accumulators, two
// PE-local shadow slots, and for each accumulator a location - its SRAM home or one of the slots -
// that names where the committed version is right now.
//
// ---------------------------------------------------------------------------------------
// What a commit is, and what a store is
// ---------------------------------------------------------------------------------------
// They are different events and this module is the reason they can be:
//
//   store = 1   the pass wants its result materialized into the accumulator's SRAM tile. That is a
//               write-back, and it is gated on the sequencer's commit grant because rows cannot be
//               recalled (`sxrv_mx_block`, "Atomicity").
//   commit      the result becomes the architectural version. That is a pointer update here, and it
//               happens at retirement, after the pass has reported done.
//
// `store = 0` is therefore not "does not commit"; it is "does not need to be materialized now". A
// retired accumulator may live only in a PE-local shadow, exactly as a dirty line may live only in
// a write-back cache, and the hardware owes it two things: it will not be overwritten by a squash,
// and it can be written back when something else needs the slot.
//
// ---------------------------------------------------------------------------------------
// The protocol, and the one handshake that can stall
// ---------------------------------------------------------------------------------------
//   start    the pass asks where to read its base and where to accumulate (`valid`/`ready`). The
//            module answers `base_shadow_o`/`base_slot_o` (read the committed version out of a
//            shadow) or says no, meaning read the SRAM tile; and it allocates `dst_slot_o`, which is
//            always a slot that holds no committed version.
//   done     the working version is complete. It is *not* architectural: it sits in `dst_slot_o`
//            and the pending record says whose it is.
//   commit   `(idx, xid)` name the instruction; the pending version becomes the architectural one
//            and the mapping changes. The accumulator's previous slot is released in the same
//            cycle, which is what makes the next resident pass free rather than a copy.
//   kill     the pending version is dropped and the mapping does not change. A *committed* version
//            is never touched by a kill - that is the invariant - and neither is an eviction in
//            progress: a write-back of a committed value may run across a squash.
//
// One pending version at a time, so `start_ready_o` is low from the accept until the commit or the
// kill. The user of this module must therefore not accept a second pass before the first retires,
// which is the honest description of a unit with one execution context: a third version would need
// a third slot, and nothing has asked for one yet.
//
// Allocation can stall on capacity, and the stall is a request rather than a fault: when a pass
// needs a destination and both slots hold committed versions, the module raises `evict_valid_o`
// naming a victim and waits for `evict_ack_i` once the caller has written that version back to its
// SRAM home. The victim is always *committed* and never the pass's own base, so an eviction is
// invisible to the program: it is a cache line leaving a cache, not state disappearing.
//
// ---------------------------------------------------------------------------------------
// What this deliberately is not
// ---------------------------------------------------------------------------------------
// Not a physical-tile RAT. There is no allocator, no readiness scoreboard, no reference counting and
// no physical id space: with one pass in flight and two locations, "physical tile" and "location"
// are the same thing and an allocator would be more machinery than state. Reports/16 section 16.19
// says what has to change if a multi-context MXU ever needs one - and says why the hard part of that
// is not the allocator but the two facts this module already owns, which is that a tile can migrate
// between storages and that the recurrence's source is the committed version, not the working one.

`ifndef SXRV_MX_TILEMAP_SV
`define SXRV_MX_TILEMAP_SV

module sxrv_mx_tilemap #(
    // Architectural accumulators: `acc_id` is three bits, and eight is what the pool holds.
    parameter int unsigned NTILES = 8,
    // PE-local shadow slots. Two is what makes a commit a pointer update instead of a 4 KiB copy,
    // and it is the number the block will be built with. Raising it is a real change - the "other"
    // slot of a resident pass stops being unique - so it is not a free parameter.
    parameter int unsigned NSLOT = 2
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // The squash, shared with the rest of the unit. Drops the pending version and nothing else.
    input  logic                        kill_i,
    // ------------------------------------------------------------------ lookup
    // Where `acc_id`'s committed version is right now. Combinational, for the decoder and for what
    // a `vld.acc` read has to know: a dirty accumulator's SRAM row is stale.
    input  logic [2:0]                  q_id_i,
    output sxrv_mx_pkg::mx_tile_map_t   q_map_o,
    // ------------------------------------------------------------------ starting a pass
    input  logic                        start_valid_i,
    output logic                        start_ready_o,
    input  logic [2:0]                  start_id_i,
    // `load` is "take a base": a shadow if the accumulator is resident, else the SRAM tile. `zero`
    // overrides it with a zero base. `store` only decides what the commit publishes.
    input  logic                        start_load_i,
    input  logic                        start_store_i,
    input  logic                        start_zero_i,
    // The instruction, held only so that a done or a commit naming something else can be refused.
    input  logic [sxrv_pkg::IDX_W-1:0]  start_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0]  start_xid_i,
    // The base is in a shadow rather than in SRAM. False for a zeroed acquire and false for a cold
    // accumulator, which is the case that has to read the banked tile.
    output logic                        base_shadow_o,
    output logic [$clog2(NSLOT)-1:0]    base_slot_o,
    // Where this pass accumulates. Never a slot holding a committed version.
    output logic [$clog2(NSLOT)-1:0]    dst_slot_o,
    // A pass that did not ask to acquire found its accumulator in SRAM and has to read it anyway.
    // Residency is a performance property, so this is a reload rather than an illegal instruction.
    output logic                        auto_reload_o,
    // ------------------------------------------------------------------ eviction
    // A committed version has to go back to its SRAM home before the pass can be allocated. The
    // caller drains it (a pass of the same shape with `store`) and then pulses `evict_ack_i`.
    output logic                        evict_valid_o,
    output logic [2:0]                  evict_id_o,
    output logic [$clog2(NSLOT)-1:0]    evict_slot_o,
    input  logic                        evict_ack_i,
    // ------------------------------------------------------------------ completion
    // The working version is complete and is not yet architectural. Naming the wrong instruction is
    // ignored, for the same reason a commit grant naming the wrong instruction is: the encodings are
    // reused, so a stale one must mean nothing.
    input  logic                        done_valid_i,
    input  logic [sxrv_pkg::IDX_W-1:0]  done_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0]  done_xid_i,
    // Retirement: publish the pending version.
    input  logic                        commit_valid_i,
    input  logic [sxrv_pkg::IDX_W-1:0]  commit_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0]  commit_xid_i,
    // ------------------------------------------------------------------ observation
    output logic                        pending_o,
    output logic                        pending_ready_o,
    output logic [2:0]                  pending_id_o,
    // Published, rolled back, evicted. Three counters rather than one log line: the ratio of the
    // last two to the first is the cost of the mechanism, and it is the number a schedule has to
    // keep small.
    output logic [31:0]                 perf_publish_o,
    output logic [31:0]                 perf_rollback_o,
    output logic [31:0]                 perf_evict_o
);

  import sxrv_pkg::IDX_W;
  import sxrv_pkg::XID_W;
  import sxrv_mx_pkg::*;

  localparam int unsigned SB = $clog2(NSLOT);

  // One pass in flight, so one record. `ready` distinguishes "arithmetic finished" from "dust": a
  // commit before `ready` would publish sums that are still being computed, and a second done is the
  // caller's bug rather than a second version.
  typedef struct packed {
    logic             valid;
    logic             ready;
    logic [2:0]       acc_id;
    logic [SB-1:0]    dst_slot;
    // The base this pass read, recorded because the *commit* is what has to release it - by then the
    // start inputs have been reused by a dozen other instructions.
    logic             has_src;
    logic [SB-1:0]    src_slot;
    logic             store;
    logic [IDX_W-1:0] idx;
    logic [XID_W-1:0] xid;
  } pend_t;

  // The committed mapping, one entry per architectural accumulator, and the two slots' occupancy. The
  // occupancy registers are redundant with the map by construction (a slot is held by the committed
  // version of one accumulator, or by the pass in flight) and are kept because the alternative is an
  // eight-way search on the allocation path.
  mx_tile_map_t        map_q [NTILES];
  logic                slot_hold_q [NSLOT];
  logic [2:0]          slot_acc_q  [NSLOT];
  pend_t               pend_q;
  // An eviction is one bit of state: which accumulator, which slot, and that we are waiting for the
  // write-back. It is deliberately not in `pend_q` - a kill must not cancel it, because a committed
  // version going home is not speculative - and a pending pass can coexist with it.
  logic                evict_q;
  logic [2:0]          evict_acc_q;
  logic [SB-1:0]       evict_slot_q;

  logic [31:0]         publish_q, rollback_q, evict_cnt_q;

  // ------------------------------------------------------------------ lookup
  assign q_map_o = map_q[q_id_i];

  // ------------------------------------------------------------------ start arbitration
  // Where the base is, if it is in a shadow at all; and a slot holding no committed version.
  logic             have_src;
  logic [SB-1:0]    src_slot;
  logic             have_free;
  logic [SB-1:0]    free_slot;

  always_comb begin
    have_src = (map_q[start_id_i].loc != MXLOC_SRAM);
    src_slot = (map_q[start_id_i].loc == MXLOC_SHADOW1) ? SB'(1) : SB'(0);
    // The first slot not holding a committed version. With two slots and one committed version per
    // accumulator, "the other one" is the answer whenever this accumulator is resident; the search is
    // written out so that an NSLOT other than two stays honest rather than silently wrong.
    have_free = 1'b0;
    free_slot = '0;
    for (int unsigned s = 0; s < NSLOT; s++) begin
      if (!slot_hold_q[s] && !have_free) begin
        have_free = 1'b1;
        free_slot = SB'(s);
      end
    end
  end

  // A victim for the eviction: a committed version in a slot, never this pass's own base. Which one
  // is a policy question with no wrong answer at this size.
  logic             have_victim;
  logic [SB-1:0]    victim_slot;
  logic [2:0]       victim_acc;

  always_comb begin
    have_victim = 1'b0;
    victim_slot = '0;
    victim_acc  = '0;
    for (int unsigned s = 0; s < NSLOT; s++) begin
      if (slot_hold_q[s] && !have_victim && !(have_src && (src_slot == SB'(s)))) begin
        have_victim = 1'b1;
        victim_slot = SB'(s);
        victim_acc  = slot_acc_q[s];
      end
    end
  end

  // What a start needs. The base is the committed version of *this* accumulator and the working slot
  // must be a different one, or the first k-step would read what it is overwriting.
  //
  // Note what `load` does *not* mean here. Every pass but a zeroed acquire reads a base, including a
  // resident one - the base is simply already in a shadow. `load` is "this pass re-acquires the
  // accumulator", and the only thing it changes is that finding the accumulator cold is expected
  // rather than surprising. A pass that assumed residency and finds the SRAM home instead is not an
  // illegal instruction: it is `auto_reload_o`, and the caller reads the banked tile (reports/16
  // section 16.19, and the review's section 8 on why residency must not be a legality property).
  logic             start_wants_base;
  assign start_wants_base = !start_zero_i;

  logic             alloc_ok;
  assign alloc_ok = have_free && !(have_src && (free_slot == src_slot));

  assign start_ready_o = !pend_q.valid && !evict_q && (!start_valid_i || alloc_ok);

  // A start that cannot be allocated is a request for an eviction, not a refusal: the caller holds its
  // request and drains the named slot. Nothing here is accepted while that is outstanding.
  logic             want_evict;
  assign want_evict = start_valid_i && !start_ready_o && !pend_q.valid && !evict_q && have_victim;

  assign evict_valid_o = evict_q | want_evict;
  assign evict_id_o    = evict_q ? evict_acc_q  : victim_acc;
  assign evict_slot_o  = evict_q ? evict_slot_q : victim_slot;

  assign base_shadow_o  = start_wants_base && have_src;
  assign auto_reload_o  = start_wants_base && !start_load_i && !have_src;
  assign base_slot_o   = src_slot;
  assign dst_slot_o    = have_free ? free_slot : SB'(0);

  assign pending_o       = pend_q.valid;
  assign pending_ready_o = pend_q.ready;
  assign pending_id_o    = pend_q.acc_id;
  assign perf_publish_o  = publish_q;
  assign perf_rollback_o = rollback_q;
  assign perf_evict_o    = evict_cnt_q;

  logic start_fire;
  assign start_fire = start_valid_i && start_ready_o;

  // The commit and the done, qualified by the name they carry. Written once so the state and the
  // check below cannot disagree about which (idx, xid) they are talking about.
  logic done_hit;
  logic commit_hit;
  assign done_hit   = done_valid_i   && pend_q.valid && (done_idx_i   == pend_q.idx) &&
                      (done_xid_i   == pend_q.xid);
  assign commit_hit = commit_valid_i && pend_q.valid && (commit_idx_i == pend_q.idx) &&
                      (commit_xid_i == pend_q.xid);

  // ------------------------------------------------------------------ state
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      for (int unsigned t = 0; t < NTILES; t++) begin
        // Every accumulator starts valid and in its SRAM home: the pool is the storage that is always
        // there, so `valid` never means "a shadow holds it" and a cold read is a plain SRAM read
        // rather than a fault. Residency is a performance property, not a legality one.
        map_q[t].valid <= 1'b1;
        map_q[t].dirty <= 1'b0;
        map_q[t].loc   <= MXLOC_SRAM;
      end
      for (int unsigned s = 0; s < NSLOT; s++) begin
        slot_hold_q[s] <= 1'b0;
        slot_acc_q[s]  <= '0;
      end
      pend_q       <= '0;
      evict_q      <= 1'b0;
      evict_acc_q  <= '0;
      evict_slot_q <= '0;
      publish_q    <= '0;
      rollback_q   <= '0;
      evict_cnt_q  <= '0;
    end else begin
      // ---- an eviction finishes on its ack, and a kill has nothing to say about it: a committed
      //      version going home is not speculative state.
      if (evict_q && evict_ack_i) begin
        map_q[evict_acc_q].loc    <= MXLOC_SRAM;
        map_q[evict_acc_q].dirty  <= 1'b0;
        slot_hold_q[evict_slot_q] <= 1'b0;
        slot_acc_q[evict_slot_q]  <= '0;
        evict_q                   <= 1'b0;
        evict_cnt_q               <= evict_cnt_q + 32'd1;
      end else if (want_evict) begin
        evict_q      <= 1'b1;
        evict_acc_q  <= victim_acc;
        evict_slot_q <= victim_slot;
      end

      // ---- the pass in flight
      if (kill_i) begin
        // The working version dies with the instruction, and its slot with it. The mapping does not
        // change, which is the invariant: a squash can lose arithmetic, never state.
        if (pend_q.valid) begin
          slot_hold_q[pend_q.dst_slot] <= 1'b0;
          slot_acc_q[pend_q.dst_slot]  <= '0;
          rollback_q <= rollback_q + 32'd1;
        end
        pend_q <= '0;
      end else if (start_fire) begin
        pend_q.valid    <= 1'b1;
        pend_q.ready    <= 1'b0;
        pend_q.acc_id   <= start_id_i;
        pend_q.dst_slot <= dst_slot_o;
        pend_q.has_src  <= base_shadow_o;
        pend_q.src_slot <= src_slot;
        pend_q.store    <= start_store_i;
        pend_q.idx      <= start_idx_i;
        pend_q.xid      <= start_xid_i;
        // The destination is claimed at the start rather than at the commit, because the block writes
        // into it from the first k-step: two passes sharing a slot is the bug this claim prevents,
        // and it is only reachable if the caller ignores `start_ready_o`.
        slot_hold_q[dst_slot_o] <= 1'b1;
        slot_acc_q[dst_slot_o]  <= start_id_i;
      end else if (done_hit) begin
        pend_q.ready <= 1'b1;
      end else if (commit_hit) begin
        // Publish. With a store the materialization has already happened - the block drained the
        // working slot under the commit grant - so the SRAM home becomes the committed version and
        // both slots are surplus. Without one the working slot *is* the committed version, and the
        // accumulator's previous slot becomes free in the same cycle.
        map_q[pend_q.acc_id].valid <= 1'b1;
        if (pend_q.store) begin
          map_q[pend_q.acc_id].dirty <= 1'b0;
          map_q[pend_q.acc_id].loc   <= MXLOC_SRAM;
          slot_hold_q[pend_q.dst_slot] <= 1'b0;
          slot_acc_q[pend_q.dst_slot]  <= '0;
        end else begin
          map_q[pend_q.acc_id].dirty <= 1'b1;
          map_q[pend_q.acc_id].loc   <= (pend_q.dst_slot == SB'(0)) ? MXLOC_SHADOW0 : MXLOC_SHADOW1;
          slot_hold_q[pend_q.dst_slot] <= 1'b1;
          slot_acc_q[pend_q.dst_slot]  <= pend_q.acc_id;
        end
        if (pend_q.has_src) begin
          slot_hold_q[pend_q.src_slot] <= 1'b0;
          slot_acc_q[pend_q.src_slot]  <= '0;
        end
        pend_q    <= '0;
        publish_q <= publish_q + 32'd1;
      end
    end
  end

  // synopsys translate_off
  // The two invariants, checked where they are cheap instead of argued for in prose: a commit may not
  // publish a version that is still being computed, and a held slot must be either a committed
  // version's home or the pass in flight's destination. A slot held by nobody is the leak that would
  // show up as a unit that runs out of slots after two passes.
  always_ff @(posedge clk_i) begin
    if (rst_ni) begin
      if (start_valid_i && !start_ready_o && !evict_q && !pend_q.valid && !have_victim)
        $fatal(1, "sxrv_mx_tilemap: a start can be neither allocated nor evicted - no slot is free and there is nothing committed to write back");
      if (commit_hit && !pend_q.ready)
        $fatal(1, "sxrv_mx_tilemap: a commit named a pass that had not reported done - what it would publish is still being computed");
      for (int unsigned s = 0; s < NSLOT; s++) begin
        // The mapping has to name *this* slot. A weaker "held by an accumulator that is resident
        // somewhere" is the check that lets a released-but-forgotten slot look healthy - which is
        // exactly how a slot leak hides.
        if (slot_hold_q[s] &&
            !((map_q[slot_acc_q[s]].loc == ((s == 0) ? MXLOC_SHADOW0 : MXLOC_SHADOW1)) ||
              (pend_q.valid && (pend_q.dst_slot == SB'(s)))))
          $fatal(1, "sxrv_mx_tilemap: slot %0d is held for acc %0d, which the mapping does not place there", s, slot_acc_q[s]);
      end
    end
  end
  // synopsys translate_on

endmodule

`endif // SXRV_MX_TILEMAP_SV
