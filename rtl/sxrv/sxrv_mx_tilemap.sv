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
//            always a slot that holds no committed version. A store pass on a cold accumulator also
//            allocates a second slot (`preserve_base_o`) so the block can copy the old SRAM tile
//            into it before overwriting SRAM; the old committed version then survives every flush
//            up to retirement.
//   done     the working version is complete. It is *not* architectural: it sits in `dst_slot_o`
//            and the pending record says whose it is.
//   commit   `(idx, xid)` name the instruction; the pending version becomes the architectural one
//            and the mapping changes. The accumulator's previous slot is released in the same
//            cycle, which is what makes the next resident pass free rather than a copy. A commit
//            is the retirement publication, so it wins over a same-cycle kill.
//   kill     the pending version is dropped and the mapping does not change. A *committed* version
//            is never touched by a kill - that is the invariant - and neither is an eviction in
//            progress: a write-back of a committed value may run across a squash.
//
// Reset and readback: every accumulator resets valid, clean and in its SRAM home (`MXLOC_SRAM`),
// with neither slot held, no pending version and no eviction. The mapping is therefore the single
// source of truth a readback mux consults: while a pass is pending (and for a cold store, from the
// moment its old-version copy is promoted), the map still names the complete committed version,
// never the partial working slot. Done does not move the map; only commit does.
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
    // Architectural (logical) accumulators. The logical id width is clog2(NTILES); only this
    // map and the completion bookkeeping grow with it, not the PE array or the physical pool.
    parameter int unsigned NTILES     = 32,
    // Physical SRAM home tiles in the accumulator pool. Sized by area; combined with the two
    // PE-local shadow slots it bounds the live logical accumulators. A logical accumulator
    // beyond the physical pool starts architecturally zero and allocates a home lazily.
    parameter int unsigned PHYS_TILES = 8,
    // PE-local shadow slots. Two is what makes a commit a pointer update instead of a 4 KiB copy,
    // and it is the number the block will be built with. Raising it is a real change - the "other"
    // slot of a resident pass stops being unique - so it is not a free parameter.
    parameter int unsigned NSLOT = 2
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // The squash, shared with the rest of the unit. Drops the pending version and nothing else.
    input  logic                        kill_i,
    // ------------------------------------------------------------------ bridge lifetime pin
    // While a bridge (vmread/vmwrite/vmflush) is transferring to or from an accumulator, its
    // committed version is pinned: neither its shadow slot nor its SRAM home may be moved by
    // eviction or recall, and another pass may not recycle its home.
    input  logic                        pin_valid_i,
    input  logic [$clog2(NTILES)-1:0]   pin_id_i,
    // ------------------------------------------------------------------ lookup
    input  logic [$clog2(NTILES)-1:0]   q_id_i,
    output sxrv_mx_pkg::mx_tile_map_t   q_map_o,
    output logic [$clog2(PHYS_TILES)-1:0] q_home_o,
    output logic                        q_home_valid_o,
    // ------------------------------------------------------------------ starting a pass
    input  logic                        start_valid_i,
    output logic                        start_ready_o,
    input  logic [$clog2(NTILES)-1:0]   start_id_i,
    input  logic                        start_load_i,
    input  logic                        start_store_i,
    input  logic                        start_zero_i,
    input  logic [sxrv_pkg::IDX_W-1:0]  start_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0]  start_xid_i,
    output logic                        base_shadow_o,
    output logic [$clog2(NSLOT)-1:0]    base_slot_o,
    output logic [$clog2(NSLOT)-1:0]    dst_slot_o,
    output logic                        preserve_base_o,
    // Physical home tile used by this pass: the committed SRAM home for a cold base (and for a
    // cold store that preserves and overwrites it), or the newly allocated destination home for
    // a resident/invalid store pass. Zero when the pass neither reads nor writes SRAM.
    output logic [$clog2(PHYS_TILES)-1:0] start_home_o,
    input  logic                        base_saved_i,
    // The logical accumulator has no committed data yet: its architectural base is zero and the
    // block clears the destination instead of loading a physical home. Residency is still not a
    // legality property; this only says there is no base to read.
    output logic                        base_zero_o,
    // Effective store: a store over a shadow/invalid accumulator (no existing SRAM home) is
    // materialized when a free home exists; when the physical home pool is full it is kept
    // resident as a shadow commit (deferred spill), so the logical value is never lost and the
    // block must not run its SRAM store stage. A store over an existing SRAM home keeps its home.
    output logic                        store_eff_o,
    output logic                        auto_reload_o,
    // ------------------------------------------------------------------ eviction (shadow -> home)
    output logic                        evict_valid_o,
    output logic                        evict_busy_o,
    output logic [$clog2(NTILES)-1:0]   evict_id_o,
    output logic [$clog2(PHYS_TILES)-1:0] evict_home_o,
    output logic [$clog2(NSLOT)-1:0]    evict_slot_o,
    input  logic                        evict_ack_i,
    // ------------------------------------------------------------------ recall (home -> shadow)
    // Reverse move when a waiting start or flush needs a free home and none exists: a committed
    // SRAM accumulator is copied into a free shadow slot, freeing its home. The copy is
    // committed state movement, so a kill does not cancel it.
    output logic                        recall_valid_o,
    output logic                        recall_busy_o,
    output logic [$clog2(NTILES)-1:0]   recall_id_o,
    output logic [$clog2(PHYS_TILES)-1:0] recall_home_o,
    output logic [$clog2(NSLOT)-1:0]    recall_slot_o,
    input  logic                        recall_ack_i,
    // ------------------------------------------------------------------ flush (vmflush home)
    // A committed shadow version is materialized into a physical SRAM home. If the logical
    // accumulator has no home yet, one is allocated for the transfer and released on a kill or
    // kept as the committed home on completion.
    input  logic                        flush_start_valid_i,
    output logic                        flush_start_ready_o,
    input  logic [$clog2(NTILES)-1:0]   flush_start_id_i,
    output logic [$clog2(PHYS_TILES)-1:0] flush_home_o,
    input  logic                        flush_done_i,
    input  logic [$clog2(NTILES)-1:0]   flush_done_id_i,
    // ------------------------------------------------------------------ completion
    input  logic                        done_valid_i,
    input  logic [sxrv_pkg::IDX_W-1:0]  done_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0]  done_xid_i,
    input  logic                        commit_valid_i,
    input  logic [sxrv_pkg::IDX_W-1:0]  commit_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0]  commit_xid_i,
    // ------------------------------------------------------------------ observation
    output logic                        pending_o,
    output logic                        pending_ready_o,
    output logic [$clog2(NTILES)-1:0]   pending_id_o,
    output logic [31:0]                 perf_publish_o,
    output logic [31:0]                 perf_rollback_o,
    output logic [31:0]                 perf_evict_o,
    output logic [31:0]                 perf_reload_o,
    output logic [31:0]                 perf_recall_o,
    output logic [31:0]                 perf_alloc_stall_o
);

  import sxrv_pkg::IDX_W;
  import sxrv_pkg::XID_W;
  import sxrv_mx_pkg::*;

  localparam int unsigned AW = $clog2(NTILES);
  localparam int unsigned PW = $clog2(PHYS_TILES);
  localparam int unsigned SB = $clog2(NSLOT);
  localparam int unsigned CW = $clog2(NSLOT + 1);
  localparam int unsigned HW = $clog2(PHYS_TILES + 1);

  typedef struct packed {
    logic             valid;
    logic             ready;
    logic [AW-1:0]    acc_id;
    logic [SB-1:0]    dst_slot;
    logic             has_old;
    logic [SB-1:0]    old_slot;
    logic             old_promoted;
    logic             preserve;
    logic             store;
    // Physical-home bookkeeping. A cold pass whose accumulator already has a committed SRAM
    // home uses that home; a store over a resident or uninitialized accumulator allocates a
    // fresh one. On commit without a store the old SRAM home is released; on a kill after a
    // cold-store promotion the old home is released because the preserved shadow is committed.
    logic             home_new;
    logic             base_home_valid;
    logic [PW-1:0]    base_home;
    logic [PW-1:0]    home;
    logic [IDX_W-1:0] idx;
    logic [XID_W-1:0] xid;
  } pend_t;

  typedef struct packed {
    logic             valid;
    logic [AW-1:0]    acc;
    logic [PW-1:0]    home;
  } flush_t;

  typedef struct packed {
    logic             valid;
    logic [AW-1:0]    acc;
    logic [PW-1:0]    home;
    logic [SB-1:0]    slot;
  } recall_t;

  mx_tile_map_t          map_q [NTILES];
  logic [PW-1:0]         home_q [NTILES];
  logic [PHYS_TILES-1:0] home_busy_q;
  logic                  slot_hold_q [NSLOT];
  logic [AW-1:0]         slot_acc_q  [NSLOT];
  pend_t                 pend_q;
  flush_t                fl_q;
  logic                  evict_q;
  logic [AW-1:0]         evict_acc_q;
  logic [PW-1:0]         evict_home_q;
  logic [SB-1:0]         evict_slot_q;
  recall_t               rec_q;

  logic [31:0]           publish_q, rollback_q, evict_cnt_q, reload_q, recall_cnt_q, stall_q;

  // ------------------------------------------------------------------ lookup
  assign q_map_o         = map_q[q_id_i];
  assign q_home_valid_o  = map_q[q_id_i].valid && (map_q[q_id_i].loc == MXLOC_SRAM);
  assign q_home_o        = q_home_valid_o ? home_q[q_id_i] : '0;

  // ------------------------------------------------------------------ free resource search
  logic [CW-1:0]       free_count;
  logic [SB-1:0]       free_slot0;
  logic [SB-1:0]       free_slot1;
  logic [HW-1:0]       free_home_count;
  logic [PW-1:0]       free_home0;

  always_comb begin
    free_count = '0;
    free_slot0 = '0;
    free_slot1 = '0;
    for (int unsigned s = 0; s < NSLOT; s++) begin
      if (!slot_hold_q[s]) begin
        if (free_count == '0) free_slot0 = SB'(s);
        else if (free_count == CW'(1)) free_slot1 = SB'(s);
        free_count = free_count + CW'(1);
      end
    end
    free_home_count = '0;
    free_home0      = '0;
    for (int unsigned h = 0; h < PHYS_TILES; h++) begin
      if (!home_busy_q[h]) begin
        if (free_home_count == '0) free_home0 = PW'(h);
        free_home_count = free_home_count + HW'(1);
      end
    end
  end

  // ------------------------------------------------------------------ start arbitration
  logic             id_valid;
  logic             base_sram;
  logic             have_src;
  logic [SB-1:0]    src_slot;
  logic             preserve_need;
  logic             need_new_home;
  logic             store_eff;
  logic [CW-1:0]    need_slots;
  logic             alloc_ok;
  logic [SB-1:0]    alloc_dst;
  logic [SB-1:0]    alloc_preserve;

  always_comb begin
    id_valid      = map_q[start_id_i].valid;
    base_sram     = id_valid && (map_q[start_id_i].loc == MXLOC_SRAM);
    have_src      = id_valid && (map_q[start_id_i].loc != MXLOC_SRAM);
    src_slot      = (map_q[start_id_i].loc == MXLOC_SHADOW1) ? SB'(1) : SB'(0);
    // A cold store over an existing SRAM tile preserves the old committed version in a shadow
    // before overwriting it. An uninitialized accumulator has no old version to preserve.
    preserve_need = start_store_i && base_sram;
    // A store that acquires through a working shadow rather than reusing an SRAM home allocates
    // a fresh physical home only if one is free. With the home pool full the store is kept in a
    // shadow as a resident commit (deferred spill): the value is preserved in the architectural
    // map and a later flush can materialize it when a home becomes available.
    need_new_home = start_store_i && !base_sram && (free_home_count != '0);
    store_eff     = start_store_i && (base_sram || (free_home_count != '0));
    need_slots    = preserve_need ? CW'(2) : CW'(1);
    alloc_dst     = free_slot0;
    alloc_preserve= free_slot1;
    alloc_ok      = (free_count >= need_slots);
    if (have_src && (alloc_dst == src_slot)) alloc_ok = 1'b0;
    if (preserve_need && (alloc_preserve == alloc_dst)) alloc_ok = 1'b0;
  end

  // ------------------------------------------------------------------ eviction victim
  logic             have_victim;
  logic [SB-1:0]    victim_slot;
  logic [AW-1:0]    victim_acc;
  logic             evict_home_ok;

  always_comb begin
    have_victim = 1'b0;
    victim_slot = '0;
    victim_acc  = '0;
    for (int unsigned s = 0; s < NSLOT; s++) begin
      if (slot_hold_q[s] && !have_victim && !(have_src && (src_slot == SB'(s))) &&
          !(pin_valid_i && (slot_acc_q[s] == pin_id_i))) begin
        have_victim = 1'b1;
        victim_slot = SB'(s);
        victim_acc  = slot_acc_q[s];
      end
    end
  end

  // ------------------------------------------------------------------ recall victim (SRAM -> shadow)
  logic             have_recall_victim;
  logic [AW-1:0]    recall_acc;
  logic [PW-1:0]    recall_home;
  logic             recall_possible;

  always_comb begin
    have_recall_victim = 1'b0;
    recall_acc         = '0;
    recall_home        = '0;
    for (int unsigned t = 0; t < NTILES; t++) begin
      if (!have_recall_victim && map_q[t].valid &&
          (map_q[t].loc == MXLOC_SRAM) &&
          !(pin_valid_i && (AW'(t) == pin_id_i))) begin
        have_recall_victim = 1'b1;
        recall_acc         = AW'(t);
        recall_home        = home_q[t];
      end
    end
  end

  logic             start_wants_base;
  logic             want_evict;
  logic             need_start_home;
  logic             start_needs_home;
  logic             flush_shadow;
  logic             flush_sram;
  logic             flush_needs_home;
  logic             want_recall_start;
  logic             want_recall_flush;
  logic             want_recall;

  assign start_wants_base = !start_zero_i;
  assign need_start_home  = need_new_home && (free_home_count == '0);
  assign start_needs_home = start_valid_i && !pend_q.valid && !evict_q && !fl_q.valid &&
                            !rec_q.valid && need_start_home && have_recall_victim &&
                            (free_count >= (need_slots + CW'(1)));
  assign evict_home_ok    = free_home_count >= HW'(1);

  always_comb begin
    flush_shadow = map_q[flush_start_id_i].valid &&
                   (map_q[flush_start_id_i].loc != MXLOC_SRAM);
    flush_sram   = map_q[flush_start_id_i].valid &&
                   (map_q[flush_start_id_i].loc == MXLOC_SRAM);
  end
  assign flush_needs_home = flush_shadow && (free_home_count == '0);
  assign want_recall_flush = flush_start_valid_i && !pend_q.valid && !evict_q &&
                             !fl_q.valid && !rec_q.valid && flush_needs_home &&
                             have_recall_victim && (free_count >= CW'(1));
  // Start-side recall is unnecessary with deferred spill: a store that cannot find a free home
  // is kept resident. Recall is the flush-side partner that frees a home for an explicit vmflush.
  assign want_recall_start = 1'b0;
  assign want_recall       = !kill_i && want_recall_flush;

  assign start_ready_o = !kill_i && !pend_q.valid && !evict_q && !fl_q.valid && !rec_q.valid &&
                         (!start_valid_i || alloc_ok);
  assign want_evict = start_valid_i && !pend_q.valid && !evict_q && !fl_q.valid && !rec_q.valid &&
                      !alloc_ok && have_victim && evict_home_ok;

  assign evict_valid_o = evict_q | want_evict;
  assign evict_busy_o  = evict_q;
  assign evict_id_o    = evict_q ? evict_acc_q  : victim_acc;
  assign evict_home_o  = evict_q ? evict_home_q : free_home0;
  assign evict_slot_o  = evict_q ? evict_slot_q : victim_slot;

  assign recall_valid_o = rec_q.valid | want_recall;
  assign recall_busy_o  = rec_q.valid;
  assign recall_id_o    = rec_q.valid ? rec_q.acc  : recall_acc;
  assign recall_home_o  = rec_q.valid ? rec_q.home : recall_home;
  assign recall_slot_o  = rec_q.valid ? rec_q.slot : free_slot0;

  assign base_shadow_o  = start_wants_base && have_src;
  assign auto_reload_o  = start_wants_base && !start_load_i && !have_src && id_valid;
  assign preserve_base_o = preserve_need;
  assign base_slot_o    = preserve_need ? alloc_preserve : src_slot;
  assign dst_slot_o     = alloc_dst;
  assign start_home_o   = base_sram ? home_q[start_id_i]
                        : need_new_home ? free_home0 : '0;
  assign base_zero_o    = !id_valid;
  assign store_eff_o    = store_eff;

  assign pending_o       = pend_q.valid;
  assign pending_ready_o = pend_q.ready;
  assign pending_id_o    = pend_q.acc_id;
  assign perf_publish_o  = publish_q;
  assign perf_rollback_o = rollback_q;
  assign perf_evict_o    = evict_cnt_q;
  assign perf_reload_o   = reload_q;
  assign perf_recall_o   = recall_cnt_q;
  assign perf_alloc_stall_o = stall_q;

  // ------------------------------------------------------------------ flush home allocation
  logic fl_resolve;
  logic flush_start_fire;

  assign fl_resolve = flush_shadow && (free_home_count != '0);
  assign flush_start_ready_o = !kill_i && !pend_q.valid && !evict_q && !rec_q.valid &&
                               !fl_q.valid &&
                               (!flush_start_valid_i || !flush_shadow || fl_resolve);
  assign flush_home_o = flush_sram   ? home_q[flush_start_id_i]
                      : fl_resolve ? free_home0 : '0;
  assign flush_start_fire = flush_start_valid_i && flush_start_ready_o;

  logic start_fire;
  assign start_fire = start_valid_i && start_ready_o;

  // ------------------------------------------------------------------ completion matching
  logic done_hit;
  logic commit_match;
  logic commit_ready;
  logic commit_hit;
  assign done_hit     = done_valid_i   && pend_q.valid && (done_idx_i   == pend_q.idx) &&
                        (done_xid_i   == pend_q.xid);
  assign commit_match = commit_valid_i && pend_q.valid && (commit_idx_i == pend_q.idx) &&
                        (commit_xid_i == pend_q.xid);
  assign commit_ready = pend_q.ready || done_hit;
  assign commit_hit   = commit_match && commit_ready;

  // ------------------------------------------------------------------ state
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      if (NTILES == PHYS_TILES) begin
        // Identity configuration: every logical accumulator has its own home and starts valid,
        // clean and in SRAM. This is the legacy 8/8 layout and keeps its reset behavior.
        for (int unsigned t = 0; t < NTILES; t++) begin
          map_q[t].valid <= 1'b1;
          map_q[t].dirty <= 1'b0;
          map_q[t].loc   <= MXLOC_SRAM;
          home_q[t]      <= PW'(t);
        end
        home_busy_q <= '1;
      end else begin
        // Decoupled configuration: logical accumulators are architecturally zero/uninitialized
        // at reset and occupy no physical home. Homes and shadow slots are allocated lazily, so
        // the physical pool is not wasted on zeros and a full pool can still spill/recall.
        for (int unsigned t = 0; t < NTILES; t++) begin
          map_q[t].valid <= 1'b0;
          map_q[t].dirty <= 1'b0;
          map_q[t].loc   <= MXLOC_SRAM;
          home_q[t]      <= '0;
        end
        home_busy_q <= '0;
      end
      for (int unsigned s = 0; s < NSLOT; s++) begin
        slot_hold_q[s] <= 1'b0;
        slot_acc_q[s]  <= '0;
      end
      pend_q       <= '0;
      fl_q         <= '0;
      evict_q      <= 1'b0;
      evict_acc_q  <= '0;
      evict_home_q <= '0;
      evict_slot_q <= '0;
      rec_q        <= '0;
      publish_q    <= '0;
      rollback_q   <= '0;
      evict_cnt_q  <= '0;
      reload_q     <= '0;
      recall_cnt_q <= '0;
      stall_q      <= '0;
    end else begin
      if (start_valid_i && !start_ready_o && !kill_i && !pend_q.valid && !evict_q &&
          !fl_q.valid && !rec_q.valid)
        stall_q <= stall_q + 32'd1;
      // ---- eviction completion / latch. A kill does not cancel a committed write-back.
      if (evict_q && evict_ack_i) begin
        map_q[evict_acc_q].valid <= 1'b1;
        map_q[evict_acc_q].loc   <= MXLOC_SRAM;
        map_q[evict_acc_q].dirty <= 1'b0;
        home_q[evict_acc_q]      <= evict_home_q;
        home_busy_q[evict_home_q]<= 1'b1;
        slot_hold_q[evict_slot_q]<= 1'b0;
        slot_acc_q[evict_slot_q] <= '0;
        evict_q                  <= 1'b0;
        evict_cnt_q              <= evict_cnt_q + 32'd1;
      end else if (want_evict) begin
        evict_q      <= 1'b1;
        evict_acc_q  <= victim_acc;
        evict_home_q <= free_home0;
        evict_slot_q <= victim_slot;
        home_busy_q[free_home0] <= 1'b1;
      end

      // ---- recall completion / latch. A committed SRAM version moves to a shadow slot and its
      // home is released; the slot stays held by the committed version under its new loc.
      if (rec_q.valid && recall_ack_i) begin
        map_q[rec_q.acc].valid <= 1'b1;
        map_q[rec_q.acc].dirty <= 1'b1;
        map_q[rec_q.acc].loc   <= (rec_q.slot == SB'(0)) ? MXLOC_SHADOW0 : MXLOC_SHADOW1;
        home_busy_q[rec_q.home] <= 1'b0;
        rec_q.valid            <= 1'b0;
        recall_cnt_q           <= recall_cnt_q + 32'd1;
      end else if (want_recall && !rec_q.valid) begin
        rec_q.valid <= 1'b1;
        rec_q.acc   <= recall_acc;
        rec_q.home  <= recall_home;
        rec_q.slot  <= free_slot0;
        slot_hold_q[free_slot0] <= 1'b1;
        slot_acc_q[free_slot0]  <= recall_acc;
      end

      // ---- flush home reservation / completion
      if (kill_i && fl_q.valid) begin
        home_busy_q[fl_q.home] <= 1'b0;
        fl_q.valid <= 1'b0;
      end else if (flush_done_i && fl_q.valid && (flush_done_id_i == fl_q.acc)) begin
        map_q[fl_q.acc].valid <= 1'b1;
        map_q[fl_q.acc].dirty <= 1'b0;
        map_q[fl_q.acc].loc   <= MXLOC_SRAM;
        home_q[fl_q.acc]      <= fl_q.home;
        if (map_q[fl_q.acc].loc == MXLOC_SHADOW0) begin
          slot_hold_q[0] <= 1'b0;
          slot_acc_q[0]  <= '0;
        end else begin
          slot_hold_q[1] <= 1'b0;
          slot_acc_q[1]  <= '0;
        end
        fl_q.valid <= 1'b0;
      end else if (flush_start_fire && flush_shadow && !pend_q.valid && !evict_q &&
                   !rec_q.valid) begin
        fl_q.valid <= 1'b1;
        fl_q.acc   <= flush_start_id_i;
        fl_q.home  <= free_home0;
        home_busy_q[free_home0] <= 1'b1;
      end else if (flush_done_i && !fl_q.valid) begin
        // A flush of an accumulator already committed in SRAM is a no-op publication: the home
        // is already authoritative, so only clean the dirty bit. An uninitialized accumulator
        // has no home and stays architecturally zero.
        if (map_q[flush_done_id_i].valid && (map_q[flush_done_id_i].loc == MXLOC_SRAM))
          map_q[flush_done_id_i].dirty <= 1'b0;
      end

      // ---- the pass in flight (commit / kill / start / base_saved / done)
      if (commit_hit) begin
        map_q[pend_q.acc_id].valid <= 1'b1;
        if (pend_q.store) begin
          map_q[pend_q.acc_id].dirty <= 1'b0;
          map_q[pend_q.acc_id].loc   <= MXLOC_SRAM;
          home_q[pend_q.acc_id]      <= pend_q.home;
          home_busy_q[pend_q.home]   <= 1'b1;
          slot_hold_q[pend_q.dst_slot] <= 1'b0;
          slot_acc_q[pend_q.dst_slot]  <= '0;
        end else begin
          map_q[pend_q.acc_id].dirty <= 1'b1;
          map_q[pend_q.acc_id].loc   <= (pend_q.dst_slot == SB'(0)) ? MXLOC_SHADOW0 : MXLOC_SHADOW1;
          slot_hold_q[pend_q.dst_slot] <= 1'b1;
          slot_acc_q[pend_q.dst_slot]  <= pend_q.acc_id;
          // The committed version now lives in the shadow; the old SRAM home is surplus.
          if (pend_q.base_home_valid)
            home_busy_q[pend_q.base_home] <= 1'b0;
        end
        if (pend_q.has_old) begin
          slot_hold_q[pend_q.old_slot] <= 1'b0;
          slot_acc_q[pend_q.old_slot]  <= '0;
        end
        pend_q    <= '0;
        publish_q <= publish_q + 32'd1;
      end else if (kill_i) begin
        if (pend_q.valid) begin
          slot_hold_q[pend_q.dst_slot] <= 1'b0;
          slot_acc_q[pend_q.dst_slot]  <= '0;
          if (pend_q.has_old && pend_q.preserve && !pend_q.old_promoted) begin
            slot_hold_q[pend_q.old_slot] <= 1'b0;
            slot_acc_q[pend_q.old_slot]  <= '0;
          end
          // Release a home allocated for a resident/non-resident store that never committed.
          if (pend_q.home_new)
            home_busy_q[pend_q.home] <= 1'b0;
          // A promoted cold store's old SRAM home is no longer the committed copy; the
          // preserve slot now holds it, so the stale/partial home can be released.
          if (pend_q.preserve && pend_q.old_promoted && !pend_q.home_new)
            home_busy_q[pend_q.base_home] <= 1'b0;
          rollback_q <= rollback_q + 32'd1;
        end
        pend_q <= '0;
      end else if (start_fire) begin
        pend_q.valid        <= 1'b1;
        pend_q.ready        <= 1'b0;
        pend_q.acc_id       <= start_id_i;
        pend_q.dst_slot     <= alloc_dst;
        pend_q.has_old      <= have_src || preserve_need;
        pend_q.old_slot     <= preserve_need ? alloc_preserve : src_slot;
        pend_q.old_promoted <= have_src;
        pend_q.preserve     <= preserve_need;
        pend_q.store        <= store_eff;
        pend_q.home_new     <= need_new_home;
        pend_q.base_home_valid <= base_sram;
        pend_q.base_home    <= base_sram ? home_q[start_id_i] : '0;
        pend_q.home         <= base_sram ? home_q[start_id_i]
                              : need_new_home ? free_home0 : '0;
        pend_q.idx          <= start_idx_i;
        pend_q.xid          <= start_xid_i;
        slot_hold_q[alloc_dst] <= 1'b1;
        slot_acc_q[alloc_dst]  <= start_id_i;
        if (preserve_need) begin
          slot_hold_q[alloc_preserve] <= 1'b1;
          slot_acc_q[alloc_preserve]  <= start_id_i;
        end
        if (need_new_home)
          home_busy_q[free_home0] <= 1'b1;
        if (start_wants_base && !start_load_i && !have_src && id_valid)
          reload_q <= reload_q + 32'd1;
      end else begin
        if (pend_q.valid && pend_q.preserve && !pend_q.old_promoted && base_saved_i) begin
          map_q[pend_q.acc_id].valid <= 1'b1;
          map_q[pend_q.acc_id].dirty <= 1'b1;
          map_q[pend_q.acc_id].loc   <= (pend_q.old_slot == SB'(0)) ? MXLOC_SHADOW0 : MXLOC_SHADOW1;
          pend_q.old_promoted        <= 1'b1;
        end
        if (done_hit) pend_q.ready <= 1'b1;
      end
    end
  end

  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni) begin
      if (start_valid_i && !start_ready_o && !kill_i && !evict_q && !pend_q.valid && !fl_q.valid &&
          !rec_q.valid && !have_victim && !(have_recall_victim && (free_count >= (need_slots + CW'(1)))))
        $fatal(1, "sxrv_mx_tilemap: a start can be neither allocated, evicted nor recalled - no slot or home is free and there is nothing committed to move");
      if (commit_match && !commit_ready)
        $fatal(1, "sxrv_mx_tilemap: a commit named a pass that had not reported done - what it would publish is still being computed");
      if (commit_hit && pend_q.preserve && !pend_q.old_promoted)
        $fatal(1, "sxrv_mx_tilemap: a cold store committed before its old-version copy was promoted - the store would have no recoverable base");
      if (start_fire && preserve_need && (alloc_preserve == alloc_dst))
        $fatal(1, "sxrv_mx_tilemap: a cold store allocated the same slot for destination and preserve");
      for (int unsigned s = 0; s < NSLOT; s++) begin
        if (slot_hold_q[s] &&
            !((map_q[slot_acc_q[s]].valid &&
               (map_q[slot_acc_q[s]].loc == ((s == 0) ? MXLOC_SHADOW0 : MXLOC_SHADOW1))) ||
              (pend_q.valid && (pend_q.dst_slot == SB'(s))) ||
              (pend_q.valid && pend_q.has_old && (pend_q.old_slot == SB'(s))) ||
              (rec_q.valid && (rec_q.slot == SB'(s)))))
          $fatal(1, "sxrv_mx_tilemap: slot %0d is held for acc %0d, which the mapping does not place there", s, slot_acc_q[s]);
      end
      for (int unsigned h = 0; h < PHYS_TILES; h++) begin
        if (home_busy_q[h]) begin
          bit owned;
          owned = 1'b0;
          for (int unsigned t = 0; t < NTILES; t++)
            if (map_q[t].valid && (map_q[t].loc == MXLOC_SRAM) && (home_q[t] == PW'(h)))
              owned = 1'b1;
          if (pend_q.valid && (pend_q.home == PW'(h)))
            owned = 1'b1;
          if (fl_q.valid && (fl_q.home == PW'(h)))
            owned = 1'b1;
          if (evict_q && (evict_home_q == PW'(h)))
            owned = 1'b1;
          if (!owned)
            $fatal(1, "sxrv_mx_tilemap: physical home %0d is busy but belongs to no accumulator", h);
        end
      end
    end
  end
  initial begin
    if (NTILES < 2 || (NTILES & (NTILES - 1)) != 0)
      $fatal(1, "sxrv_mx_tilemap: NTILES = %0d must be a power of two", NTILES);
    if (PHYS_TILES < 2 || (PHYS_TILES & (PHYS_TILES - 1)) != 0)
      $fatal(1, "sxrv_mx_tilemap: PHYS_TILES = %0d must be a power of two", PHYS_TILES);
    if (NSLOT != 2)
      $fatal(1, "sxrv_mx_tilemap: NSLOT = %0d, but the two-slot first-step-forwarding protocol requires 2", NSLOT);
  end
  // synopsys translate_on

endmodule

`endif // SXRV_MX_TILEMAP_SV
