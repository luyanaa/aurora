// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Element-group readiness, one lane's slice.
//
// The question this module answers: a consumer wants one element of a physical register at a time,
// a producer writes one element of it at a time, and the consumer must be able to start before the
// producer has finished. Waiting for the producer to *complete* is what makes the first loop kernel
// in this project run at 0.19 elements per cycle - load A, then load B, then add, then store, each
// waiting for the previous one's last beat.
//
// The obvious structure is a bitmap per physical register, one bit per element group, and that is
// what the design notes describe. It is not what is needed here, and the difference is a property of
// this datapath rather than a shortcut: every writer writes the elements of a register in increasing
// order. The lane computes them in order and writes them in order; the loader fills them in order
// (the HBLSU's element counter only moves forward); the completion engine's tail copy runs after,
// and its elements are at or beyond vl, which no chained consumer reads (the queue only chains a
// producer and a consumer with the same vl). Given in-order writes, "which elements are present" is
// not a set but a frontier, so a register of 64 elements needs six bits rather than 64, and a query
// is a comparison rather than a bitmap read.
//
// Three rules, and each of them is load-bearing:
//
//   * a write advances the frontier only when it lands exactly on it. An out-of-order write - a tail
//     copy above a hole a masked load left - leaves the frontier where it is, which is correct: the
//     hole is real and nothing may read past it;
//   * a write at element 0 restarts the frontier at one. That is what makes the table self-clearing
//     when a physical register is reused. Clearing on allocation would be more obvious and would
//     need a signal from the renamer into every lane, which is a broadcast of eighty-eight bits per
//     lane to save a comparison; a first write at element 0 is the same event, observed where it
//     happens;
//   * the architectural registers start full. A program that reads a vector register it never wrote
//     is reading defined state - the reset contents - and a frontier of zero for it would stall the
//     first instruction of every program that reads one.
//
// The table is per lane because the writes are: element e of a register lives in lane
// e / ELEMS_PER_LANE, so "written in order" is a per-lane statement, and one global frontier would
// be wrong the moment the lanes run at different rates.
//
// A fill is a whole bus beat - eight granules at SEW 64 - in one cycle, and it is eight calls to the
// advance rule rather than one with a count. The frontier has to move past the window only when
// every granule of it is really there, and "really there" is the byte strobes: at SEW 64 a
// masked-off element of an undisturbed masked load leaves its granule alone, while its neighbour is
// written. A count would claim present granules that nothing wrote, and the consumer that starts on
// one reads the previous lifetime of the register. The calls see each other's result, which is the
// same property that makes several writes to one register in one cycle unambiguous.

`ifndef SXRV_GROUPSCORE_SV
`define SXRV_GROUPSCORE_SV

// The table is a *live set*, not one entry per physical register (reports/15 section 15.63). A
// register needs a frontier counter only while a producer is writing it; when the producer finishes
// the register is whole and its entry is freed, and when the next producer is dispatched the entry is
// allocated again. What made the earlier one-entry-per-register table expensive is that it paid the
// step chain - ten compare-and-increments, 840 cells - for all 64 registers when at most the queue's
// depth of them can be mid-lifetime at once. Measured at 0.705 kGE per tracked register, that is the
// difference between 45.2 kGE and 17.1.
//
// "Whole" is therefore derived rather than stored per register: a register with no entry that has
// been written at least once in this lifetime is full. One bit per register keeps that answer -
// `started_q` - and it is also the module's `started_o`, so the derivation costs nothing the
// interface did not already need.

module sxrv_groupscore #(
    parameter int unsigned PHYS    = sxrv_pkg::VRF_PHYS_SIM,
    parameter int unsigned ARCH    = sxrv_pkg::ARCH_VREGS,
    parameter int unsigned ELEMS   = 64,
    parameter int unsigned PR_BITS = sxrv_pkg::PR_BITS,
    // Granules one memory-port write carries, i.e. the width of the fill window.
    parameter int unsigned FILL_GRANS = sxrv_pkg::VRF_FILL_GRANS,
    // One query per register-file read port the lane exposes: vs1, vs2, accumulator, the drain's
    // granule, and the drain's whole window (a store needs all of it; the tail copy and the mask
    // fetch need only the granule they asked for, and demanding the window of them would refuse a
    // read the frontier allows).
    parameter int unsigned NQ      = 5,
    // How many registers may be mid-lifetime at once, i.e. the size of the live set. It must be at
    // least the number of producers the queue can have in flight (the VIQ depth), plus one slot for
    // a producer that finished this cycle and is still marked occupied, because a free is visible to
    // the allocator one cycle later. `PRODUCERS_MAX` is how the instantiating design states its own
    // bound; the module checks it at time zero rather than trusting that somebody computed NSLOT by
    // hand, which is how a design point with a deeper queue would have lost a frontier silently.
    parameter int unsigned NSLOT   = 24,
    parameter int unsigned PRODUCERS_MAX = 0
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // The core has killed everything in flight; this lane's view of it is that no producer owns a
    // register any more. The table returns to exactly its reset state - no entries, the architectural
    // mappings whole, every other physical register undefined - because that is what the register file
    // itself now holds: a kill rolls the renamer back to the committed mapping, so nothing is
    // mid-lifetime and nothing above the architectural set has defined contents.
    //
    // Without this port the table leaks: the lane clears `done_o` on a kill instead of pulsing it
    // (sxrv_lane.sv, the flush branch), so a killed producer never reaches finish_i and its entry -
    // a slot the live set cannot spare - is never freed.
    input  logic                        flush_i,
    // The committed map's image, valid in the kill cycle: which physical registers hold architectural
    // contents. A kill makes every register *outside* this set undefined and leaves the ones inside it
    // whole, because their contents are what the architectural names now read. This cannot be
    // reconstructed from the register index - `p < ARCH` is the mask only before the first rename - and
    // the failure it causes is not subtle: a tail merge reads the committed destination of its own
    // operation, so if that register reads as empty the lane waits for a write that never comes.
    input  logic [PHYS-1:0]             flush_map_i,
    // The operation in progress has finished: its destination is whole, whatever the writes landed
    // on. This is what keeps a consumer from waiting for an element its producer will never write.
    // A new lifetime begins: the operation that owns pr_dst_i has been dispatched, so whatever the
    // register held is no longer architecturally defined and nothing may read it until this
    // operation writes it. This has to come from the dispatch, not from the first write: a consumer
    // that starts before the producer's first beat would otherwise read the *previous* lifetime's
    // elements, because the architectural registers start out marked whole.
    input  logic                        start_i,
    // The same event from the memory side: the loader that took this register has been dispatched.
    // It has to be a port of its own rather than a share of pr_dst_i, because a register's producer
    // may be a load - dispatched to the HBLSU, which is not a lane - and a consumer chained behind
    // that load would otherwise read the previous lifetime of the register during the window between
    // the load's dispatch and its first fill. That window is not hypothetical: it is the first
    // element of every chained consumer of a load.
    input  logic                        fill_start_i,
    input  logic [PR_BITS-1:0]          fill_start_pr_i,
    // A memory producer has no lane completion pulse: its unit reports completion here with the
    // destination register it owns. The entry is freed and marked whole even when the frontier
    // never reached the top (a masked/tail-merging/partial load), which is the case free-on-full
    // cannot cover.
    input  logic                        fill_finish_i,
    input  logic [PR_BITS-1:0]          fill_finish_pr_i,
    input  logic                        finish_i,
    input  logic                        writes_vreg_i,
    input  logic [PR_BITS-1:0]          pr_dst_i,
    // Second compute producer (SFU): same readiness contract, independent
    // destination and write port, so VFU and SFU can run concurrently.
    input  logic                        start_b_i,
    input  logic                        writes_vreg_b_i,
    input  logic [PR_BITS-1:0]          pr_dst_b_i,
    input  logic                        finish_b_i,
    input  logic                        wr_b_valid_i,
    input  logic [PR_BITS-1:0]          wr_b_pr_i,
    input  logic [$clog2(ELEMS)-1:0]    wr_b_elem_i,
    // Third compute producer (the in-lane SFU arithmetic engine): independent
    // destination and write observation so a VFU cross-lane engine (port B) and
    // an SFU arithmetic operation (port C) can overlap without sharing a lifetime.
    input  logic                        start_c_i,
    input  logic                        writes_vreg_c_i,
    input  logic [PR_BITS-1:0]          pr_dst_c_i,
    input  logic                        finish_c_i,
    input  logic                        wr_c_valid_i,
    input  logic [PR_BITS-1:0]          wr_c_pr_i,
    input  logic [$clog2(ELEMS)-1:0]    wr_c_elem_i,
    // Fourth compute producer (the FP8 conversion engine): a dedicated slot like
    // port C, because at most one conversion is in flight at a time.  Independent
    // destination and write observation so the conversion and the cross-lane
    // engine (port B) can overlap without sharing a lifetime.  A full fourth
    // live-set column was measured at 37.1 kGE/lane against 26.8 kGE/lane for the
    // same function (reports/21 section 21.43), so the dedicated slot keeps
    // NALLOC at 6 and SLOTS unchanged.
    input  logic                        start_d_i,
    input  logic                        writes_vreg_d_i,
    input  logic [PR_BITS-1:0]          pr_dst_d_i,
    input  logic                        finish_d_i,
    input  logic                        wr_d_valid_i,
    input  logic [PR_BITS-1:0]          wr_d_pr_i,
    input  logic [$clog2(ELEMS)-1:0]    wr_d_elem_i,
    // The datapath's write port, one granule, in element order.
    input  logic                        wr0_valid_i,
    input  logic [PR_BITS-1:0]          wr0_pr_i,
    input  logic [$clog2(ELEMS)-1:0]    wr0_elem_i,
    // The memory port: a whole bus beat, FILL_GRANS granules from a window-aligned base, and one
    // valid bit per granule rather than a count. Whether a granule of the window is *present* is
    // decided by its byte strobes inside the register file - at SEW 64 a masked-off element leaves
    // its granule alone - so each granule answers the frontier question separately, in order, and
    // the frontier advances past a hole only when nothing of the window past it was written.
    input  logic [FILL_GRANS-1:0]       wr1_valid_i,
    input  logic [PR_BITS-1:0]          wr1_pr_i,
    input  logic [$clog2(ELEMS)-1:0]    wr1_elem_i,
    // Readiness queries, one per read port.
    input  logic [NQ-1:0][PR_BITS-1:0]          q_pr_i,
    input  logic [NQ-1:0][$clog2(ELEMS)-1:0]    q_elem_i,
    output logic [NQ-1:0]                       q_ready_o,
    // One bit per physical register: the register has been written to at least element 0. The queue
    // uses it to let a consumer start on a producer that has begun rather than one that has
    // finished; the lanes use the queries above for the rest.
    output logic [PHYS-1:0]             started_o
);

  localparam int unsigned PW     = $clog2(PHYS);
  localparam int unsigned EW     = $clog2(ELEMS);
  localparam int unsigned CW     = EW + 1;
  localparam logic [CW-1:0] CW_FULL = CW'(ELEMS);
  localparam int unsigned SLOTS  = (NSLOT < 1) ? 1 : ((NSLOT > PHYS) ? PHYS : NSLOT);
  localparam int unsigned SW     = (SLOTS > 1) ? $clog2(SLOTS) : 1;

  // Written at least once in this lifetime. Zero says the register's contents are the *previous*
  // lifetime's, which nothing may read; one with no live-set entry says the register is whole.
  logic [PHYS-1:0]             started_q;

  // The live set: one counter per register that has a producer in flight.
  logic [SLOTS-1:0]            slot_vld_q;
  logic [SLOTS-1:0][PW-1:0]    slot_tag_q;
  logic [SLOTS-1:0][CW-1:0]    slot_cnt_q;

  // ---------------------------------------------------------------------------
  // Port-to-entry matching
  // ---------------------------------------------------------------------------
  // Each port names one register, so each port costs SLOTS tag comparators and one count select -
  // not PHYS x SLOTS. That is the whole reason the live set is affordable.
  logic [SLOTS-1:0]            w0_hit, w1_hit, wb_hit, wc_hit, wd_hit,
                               fin_hit, fin_b_hit;
  logic [SLOTS-1:0][NQ-1:0]    q_hit;
  logic [CW-1:0]               w0_cnt, w1_cnt, wb_cnt, fin_cnt, fin_b_cnt;
  logic [CW-1:0]               q_cnt [NQ];
  logic [NQ-1:0]               q_matched;
  // The in-lane SFU arithmetic engine has at most one operation in flight,
  // so its third compute-producer lifetime gets one fixed slot rather than a
  // second full allocator/counter table column.  The slot participates in the
  // same query and write-advance rules as the live-set slots.
  logic                        c_vld_q;
  logic [PW-1:0]               c_tag_q;
  logic [CW-1:0]               c_cnt_q;
  logic                        clear_c_vld;
  logic [PW-1:0]               clear_c_pr;
  logic                        c_finish_now;
  logic [CW-1:0]               c_base_eff, c_nxt, c_fb_nxt;
  // Fourth compute producer (FP8 conversion engine): the same dedicated-slot
  // pattern as port C, so at most one conversion lifetime exists without adding
  // a live-set column or allocator primary.
  logic                        d_vld_q;
  logic [PW-1:0]               d_tag_q;
  logic [CW-1:0]               d_cnt_q;
  logic                        clear_d_vld;
  logic [PW-1:0]               clear_d_pr;
  logic                        d_finish_now;
  logic [CW-1:0]               d_base_eff, d_nxt, d_fb_nxt;
  // One entry per physical register, always: a shared dispatch preempts a
  // dedicated slot that names its register, and a dedicated dispatch preempts a
  // shared slot.  A same-cycle conflict between the two dedicated dispatches is
  // resolved C over D, and a shared dispatch always beats a dedicated one on the
  // same register, matching the query priority (shared, then C, then D).
  logic                        c_disp_take, d_disp_take;
  logic                        c_superseded, d_superseded;
  logic                        c_fb_shared_busy, d_fb_shared_busy;

  always_comb begin
    for (int unsigned s = 0; s < SLOTS; s++) begin
      w0_hit[s]    = slot_vld_q[s] && (slot_tag_q[s] == PW'(wr0_pr_i));
      w1_hit[s]    = slot_vld_q[s] && (slot_tag_q[s] == PW'(wr1_pr_i));
      wb_hit[s]    = slot_vld_q[s] && (slot_tag_q[s] == PW'(wr_b_pr_i));
      wc_hit[s]    = slot_vld_q[s] && (slot_tag_q[s] == PW'(wr_c_pr_i));
      wd_hit[s]    = slot_vld_q[s] && (slot_tag_q[s] == PW'(wr_d_pr_i));
      fin_hit[s]   = slot_vld_q[s] && (slot_tag_q[s] == PW'(pr_dst_i));
      fin_b_hit[s] = slot_vld_q[s] && (slot_tag_q[s] == PW'(pr_dst_b_i));
      for (int unsigned q = 0; q < NQ; q++)
        q_hit[s][q] = slot_vld_q[s] && (slot_tag_q[s] == PW'(q_pr_i[q]));
    end
    w0_cnt  = '0;
    w1_cnt  = '0;
    wb_cnt  = '0;
    fin_cnt = '0;
    fin_b_cnt = '0;
    for (int unsigned s = 0; s < SLOTS; s++) begin
      if (w0_hit[s])    w0_cnt  = slot_cnt_q[s];
      if (w1_hit[s])    w1_cnt  = slot_cnt_q[s];
      if (wb_hit[s])    wb_cnt  = slot_cnt_q[s];
      if (fin_hit[s])   fin_cnt = slot_cnt_q[s];
      if (fin_b_hit[s]) fin_b_cnt = slot_cnt_q[s];
    end
    // The three owners of a register are disjoint by the invariant above, so
    // the first match is unique and the order is only a deterministic tie-break:
    // shared slot first, then the C slot, then the D slot.  Keeping the shared
    // slot first matches the rule that a shared dispatch beats a dedicated one
    // for a register named by both in the same cycle.
    for (int unsigned q = 0; q < NQ; q++) begin
      logic found;
      q_cnt[q]     = '0;
      found        = 1'b0;
      for (int unsigned s = 0; s < SLOTS; s++)
        if (!found && q_hit[s][q]) begin
          q_cnt[q] = slot_cnt_q[s];
          found    = 1'b1;
        end
      if (!found && c_vld_q && (c_tag_q == PW'(q_pr_i[q]))) begin
        q_cnt[q] = c_cnt_q;
        found    = 1'b1;
      end
      if (!found && d_vld_q && (d_tag_q == PW'(q_pr_i[q]))) begin
        q_cnt[q] = d_cnt_q;
        found    = 1'b1;
      end
      q_matched[q] = found;
    end
  end


  // ---------------------------------------------------------------------------
  // Queries: strictly past the element being read
  // ---------------------------------------------------------------------------
  // Greater, not greater-or-equal: the frontier counts what is present, so element e is present when
  // front > e. Equality here would let a consumer read the element its producer is about to write,
  // which is the whole class of bug this module exists to prevent.
  //
  // A register with no entry is answered by `started_q`: whole (ready for every element) if it has
  // been written in this lifetime, and nothing-at-all if it has not. No per-register scan is needed,
  // because the query port already knows whether its own register matched an entry.
  always_comb begin
    for (int unsigned q = 0; q < NQ; q++) begin
      q_ready_o[q] = q_matched[q] ? (q_cnt[q] > CW'(q_elem_i[q]))
                                  : started_q[PW'(q_pr_i[q])];
    end
    for (int unsigned p = 0; p < PHYS; p++)
      started_o[p] = started_q[p];
  end

  // ---------------------------------------------------------------------------
  // Allocation, release and the reset a dispatch performs
  // ---------------------------------------------------------------------------
  // Three primary live-set producers can start in the same cycle: the VFU
  // compute operation, a memory fill, and the VFU cross-lane/SFU-conversion
  // engine.  The in-lane SFU arithmetic engine (port C) and the FP8 conversion
  // engine (port D) each use a dedicated slot above instead of an allocator
  // entry, because at most one operation of each is in flight at a time.
  // A small array of allocators reserves one free slot per unique register;
  // the first three are the primary events and the last three absorb a
  // write-without-dispatch fallback if the table somehow missed a start.
  localparam int unsigned NALLOC = 6;
  logic [NALLOC-1:0]           alloc_vld, alloc_ok;
  logic [NALLOC-1:0][PW-1:0]   alloc_pr;
  logic [NALLOC-1:0][SW-1:0]   alloc_idx;
  logic [SLOTS-1:0] start_hit, fill_hit, start_b_hit;
  logic        clear_vld;                       // a dispatch: this register's lifetime restarts
  logic [PW-1:0] clear_pr;
  logic        clear_b_vld;
  logic [PW-1:0] clear_b_pr;

  always_comb begin
    for (int unsigned s = 0; s < SLOTS; s++) begin
      start_hit[s]   = slot_vld_q[s] && (slot_tag_q[s] == PW'(pr_dst_i));
      fill_hit[s]    = slot_vld_q[s] && (slot_tag_q[s] == PW'(fill_start_pr_i));
      start_b_hit[s] = slot_vld_q[s] && (slot_tag_q[s] == PW'(pr_dst_b_i));
    end
    clear_vld   = start_i && writes_vreg_i;
    clear_pr    = PW'(pr_dst_i);
    clear_b_vld = start_b_i && writes_vreg_b_i;
    clear_b_pr  = PW'(pr_dst_b_i);
    clear_c_vld = start_c_i && writes_vreg_c_i;
    clear_c_pr  = PW'(pr_dst_c_i);
    clear_d_vld = start_d_i && writes_vreg_d_i;
    clear_d_pr  = PW'(pr_dst_d_i);
    // One entry per physical register, always.  A dispatch to a register another
    // owner already holds supersedes that owner in the same cycle; the loser's
    // frontier is discarded (the winner starts its own lifetime at zero) rather
    // than left alive with a frontier nobody advances or frees.  A shared
    // dispatch wins over a dedicated one on the same register, and C wins over D
    // on a same-cycle C/D conflict to the same register, matching the query
    // priority above.  The loser is suppressed rather than merely cleared so it
    // does not also set `started_q` or its own slot.
    c_disp_take = clear_c_vld &&
                  !((clear_vld && (clear_pr == clear_c_pr)) ||
                    (fill_start_i && (PW'(fill_start_pr_i) == clear_c_pr)) ||
                    (clear_b_vld && (clear_b_pr == clear_c_pr)));
    d_disp_take = clear_d_vld &&
                  !((clear_vld && (clear_pr == clear_d_pr)) ||
                    (fill_start_i && (PW'(fill_start_pr_i) == clear_d_pr)) ||
                    (clear_b_vld && (clear_b_pr == clear_d_pr))) &&
                  !(clear_c_vld && (clear_c_pr == clear_d_pr));
    c_superseded = c_vld_q &&
                   ((clear_vld && (clear_pr == c_tag_q)) ||
                    (fill_start_i && (PW'(fill_start_pr_i) == c_tag_q)) ||
                    (clear_b_vld && (clear_b_pr == c_tag_q)) ||
                    (d_disp_take && (clear_d_pr == c_tag_q)));
    d_superseded = d_vld_q &&
                   ((clear_vld && (clear_pr == d_tag_q)) ||
                    (fill_start_i && (PW'(fill_start_pr_i) == d_tag_q)) ||
                    (clear_b_vld && (clear_b_pr == d_tag_q)) ||
                    (c_disp_take && (clear_c_pr == d_tag_q)));
    // The dedicated write-without-dispatch fallbacks must not create a second
    // entry when a shared dispatch claims the same register this cycle.
    c_fb_shared_busy = (clear_vld && (clear_pr == PW'(wr_c_pr_i))) ||
                       (fill_start_i && (PW'(fill_start_pr_i) == PW'(wr_c_pr_i))) ||
                       (clear_b_vld && (clear_b_pr == PW'(wr_c_pr_i)));
    d_fb_shared_busy = (clear_vld && (clear_pr == PW'(wr_d_pr_i))) ||
                       (fill_start_i && (PW'(fill_start_pr_i) == PW'(wr_d_pr_i))) ||
                       (clear_b_vld && (clear_b_pr == PW'(wr_d_pr_i)));
  end

  function automatic logic alloc_has_pr(input logic [PW-1:0] pr);
    logic found;
    begin
      found = 1'b0;
      for (int unsigned a = 0; a < NALLOC; a++)
        if (alloc_vld[a] && (alloc_pr[a] == pr)) found = 1'b1;
      return found;
    end
  endfunction

  always_comb begin
    logic fallback_found;
    alloc_vld = '0;
    alloc_ok  = '0;
    alloc_pr  = '0;
    alloc_idx = '0;
    fallback_found = 1'b0;

    // Primary A: VFU compute dispatch.
    if (clear_vld && !(|start_hit)) begin
      alloc_vld[0] = 1'b1;
      alloc_pr[0]  = PW'(pr_dst_i);
    end
    // Primary B: memory fill dispatch.
    if (fill_start_i && !(|fill_hit) && !alloc_has_pr(PW'(fill_start_pr_i))) begin
      alloc_vld[1] = 1'b1;
      alloc_pr[1]  = PW'(fill_start_pr_i);
    end
    // Primary C: VFU cross-lane engine (and SFU conversion engine) dispatch.
    if (clear_b_vld && !(|start_b_hit) && !alloc_has_pr(PW'(pr_dst_b_i))) begin
      alloc_vld[2] = 1'b1;
      alloc_pr[2]  = PW'(pr_dst_b_i);
    end
    // Write-without-dispatch fallbacks, one per write port, into the extra
    // allocator entries.  Suppressed when any entry or primary already names
    // the same register this cycle, and when a dedicated slot owns the register
    // or a dedicated dispatch claims it (one entry per register).
    if (wr0_valid_i && (wr0_elem_i == '0) && !(|w0_hit) &&
        !started_q[PW'(wr0_pr_i)] && !alloc_has_pr(PW'(wr0_pr_i)) &&
        !(c_vld_q && (c_tag_q == PW'(wr0_pr_i))) &&
        !(d_vld_q && (d_tag_q == PW'(wr0_pr_i))) &&
        !(c_disp_take && (clear_c_pr == PW'(wr0_pr_i))) &&
        !(d_disp_take && (clear_d_pr == PW'(wr0_pr_i)))) begin
      for (int unsigned a = 3; a < NALLOC; a++)
        if (!fallback_found && !alloc_vld[a]) begin
          alloc_vld[a] = 1'b1; alloc_pr[a] = PW'(wr0_pr_i); fallback_found = 1'b1;
        end
    end
    fallback_found = 1'b0;
    if (wr1_valid_i[0] && (wr1_elem_i == '0) && !(|w1_hit) &&
        !started_q[PW'(wr1_pr_i)] && !alloc_has_pr(PW'(wr1_pr_i)) &&
        !(c_vld_q && (c_tag_q == PW'(wr1_pr_i))) &&
        !(d_vld_q && (d_tag_q == PW'(wr1_pr_i))) &&
        !(c_disp_take && (clear_c_pr == PW'(wr1_pr_i))) &&
        !(d_disp_take && (clear_d_pr == PW'(wr1_pr_i)))) begin
      for (int unsigned a = 3; a < NALLOC; a++)
        if (!fallback_found && !alloc_vld[a]) begin
          alloc_vld[a] = 1'b1; alloc_pr[a] = PW'(wr1_pr_i); fallback_found = 1'b1;
        end
    end
    fallback_found = 1'b0;
    if (wr_b_valid_i && (wr_b_elem_i == '0) && !(|wb_hit) &&
        !started_q[PW'(wr_b_pr_i)] && !alloc_has_pr(PW'(wr_b_pr_i)) &&
        !(c_vld_q && (c_tag_q == PW'(wr_b_pr_i))) &&
        !(d_vld_q && (d_tag_q == PW'(wr_b_pr_i))) &&
        !(c_disp_take && (clear_c_pr == PW'(wr_b_pr_i))) &&
        !(d_disp_take && (clear_d_pr == PW'(wr_b_pr_i)))) begin
      for (int unsigned a = 3; a < NALLOC; a++)
        if (!fallback_found && !alloc_vld[a]) begin
          alloc_vld[a] = 1'b1; alloc_pr[a] = PW'(wr_b_pr_i); fallback_found = 1'b1;
        end
    end

    // Choose distinct free slots, ascending, in allocator order.
    for (int unsigned a = 0; a < NALLOC; a++) begin
      logic taken;
      alloc_ok[a]  = 1'b0;
      alloc_idx[a] = '0;
      taken = 1'b0;
      if (alloc_vld[a]) begin
        for (int unsigned s = 0; s < SLOTS; s++) begin
          taken = 1'b0;
          for (int unsigned b = 0; b < a; b++)
            if (alloc_ok[b] && (alloc_idx[b] == SW'(s))) taken = 1'b1;
          if (!alloc_ok[a] && !slot_vld_q[s] && !taken) begin
            alloc_ok[a]  = 1'b1;
            alloc_idx[a] = SW'(s);
          end
        end
      end
    end
  end

  assign c_finish_now = finish_c_i && writes_vreg_c_i &&
                        c_vld_q && (c_tag_q == PW'(pr_dst_c_i));
  assign c_base_eff   = c_disp_take ? '0 : c_cnt_q;
  assign c_nxt        = step(c_base_eff, wr_c_valid_i, PW'(wr_c_pr_i), wr_c_elem_i,
                             c_disp_take ? clear_c_pr : c_tag_q);
  assign c_fb_nxt     = step('0, wr_c_valid_i, PW'(wr_c_pr_i), wr_c_elem_i,
                             PW'(wr_c_pr_i));
  assign d_finish_now = finish_d_i && writes_vreg_d_i &&
                        d_vld_q && (d_tag_q == PW'(pr_dst_d_i));
  assign d_base_eff   = d_disp_take ? '0 : d_cnt_q;
  assign d_nxt        = step(d_base_eff, wr_d_valid_i, PW'(wr_d_pr_i), wr_d_elem_i,
                             d_disp_take ? clear_d_pr : d_tag_q);
  assign d_fb_nxt     = step('0, wr_d_valid_i, PW'(wr_d_pr_i), wr_d_elem_i,
                             PW'(wr_d_pr_i));

  // ---------------------------------------------------------------------------
  // Frontier advance
  // ---------------------------------------------------------------------------
  // One function for the two write ports, called once per granule: the second call sees the value the
  // first would have produced, which is what makes "several writes to one register in one cycle"
  // unambiguous without a second copy of the table.
  function automatic logic [CW-1:0] step(
      input logic [CW-1:0]   cur,
      input logic            vld,
      input logic [PW-1:0]   pr,
      input logic [EW-1:0]   elem,
      input logic [PW-1:0]   want_pr
  );
    if (!vld || (pr != want_pr)) return cur;
    if (cur == CW_FULL)          return cur;
    if (CW'(elem) == cur)        return cur + 1'b1;         // the in-order write
    if (elem == '0)              return CW'(1);             // a new lifetime starts here
    return cur;                                             // a hole: do not advance past it
  endfunction

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      // The architectural mappings hold the reset contents of the register file, so they are whole
      // from the first cycle - with no entry, which is what "whole" means here.
      for (int unsigned p = 0; p < PHYS; p++)
        started_q[p] <= (p < ARCH);
      slot_vld_q  <= '0;
      slot_tag_q  <= '0;
      slot_cnt_q  <= '0;
      c_vld_q     <= 1'b0;
      c_tag_q     <= '0;
      c_cnt_q     <= '0;
      d_vld_q     <= 1'b0;
      d_tag_q     <= '0;
      d_cnt_q     <= '0;
    end else if (flush_i) begin
      // A kill returns this table to the committed state, because that is what the register file holds
      // again: every producer in flight is gone, so no register is mid-lifetime, and the registers the
      // committed map names are defined again. `started_q` is therefore *restored* rather than merely
      // cleared, and it is restored from the map rather than from the register index - after the first
      // rename the set of registers holding architectural contents is scattered across the file, and a
      // tail merge reads exactly such a register (the committed destination of its own operation).
      //
      // The restore is exact because a write cannot land in the kill cycle: the lane's write port is
      // closed in the cycle the kill arrives (`wr0_en` and `mask_wr_fire` are qualified by `!flush_i`
      // in sxrv_lane.sv), the shared engine/SFU write is closed the same way (`wr_accept_any` and the
      // VRF's `wr2_en_i`), and the fill port is closed by the backend's `lane_fill_en && !kill` (and
      // by the HBLSU's `ar_stop`). So the register file takes nothing on this edge either; a write
      // asserted during the flush cycle describes a lifetime the kill discards, and this branch has
      // absolute priority over it, over every dispatch, and over every finish. Leaving the write
      // ports out of the flush update is therefore the rule the register file holds to, and it is
      // what keeps the write-without-dispatch fallback from resurrecting a killed lifetime.
      //
      // The tags and counters are zeroed as well, so the table really is back in its reset state and
      // no stale tag survives to be compared against a later write.
      for (int unsigned p = 0; p < PHYS; p++)
        started_q[p] <= flush_map_i[p];
      slot_vld_q  <= '0;
      slot_tag_q  <= '0;
      slot_cnt_q  <= '0;
      c_vld_q     <= 1'b0;
      c_tag_q     <= '0;
      c_cnt_q     <= '0;
      d_vld_q     <= 1'b0;
      d_tag_q     <= '0;
      d_cnt_q     <= '0;
    end else begin
      for (int unsigned s = 0; s < SLOTS; s++) begin
        logic        alloc_this, reset_this, free_this, superseded;
        logic [PW-1:0] this_pr;
        logic [CW-1:0] base, nxt;

        alloc_this = 1'b0;
        this_pr    = slot_tag_q[s];
        for (int unsigned a = 0; a < NALLOC; a++)
          if (alloc_vld[a] && alloc_ok[a] && (alloc_idx[a] == SW'(s))) begin
            alloc_this = 1'b1;
            this_pr    = alloc_pr[a];
          end
        // A dispatch to a register that still has an entry restarts that entry's walk rather than
        // allocating a second one: one entry per register is an invariant of the table.
        reset_this = (clear_vld && start_hit[s]) || (fill_start_i && fill_hit[s]) ||
                     (clear_b_vld && start_b_hit[s]);
        // A dedicated dispatch to a register this shared slot names supersedes the slot: the new
        // lifetime owns the register through its dedicated counter, so the shared entry is freed in
        // the same cycle rather than left alive with a frontier no port can advance and no finish can
        // reach.  A shared dispatch to the same register preempts the dedicated one (`c_disp_take`/
        // `d_disp_take` are clear then), so `reset_this` and `superseded` never both hold for the
        // same register and the table keeps exactly one entry per register.
        superseded = slot_vld_q[s] &&
                     ((c_disp_take && (slot_tag_q[s] == clear_c_pr)) ||
                      (d_disp_take && (slot_tag_q[s] == clear_d_pr)));
        // The walk can finish in two ways. A compute producer has a lane done pulse that names
        // its destination, which is `finish_i` (or `finish_b_i` for the SFU). A memory producer
        // (a load, gather or the bridge's `vmread`) has no lane done pulse, but its frontier
        // reaches the top of the register when its last element is written: the register is whole
        // with no entry, the same representation `finish_i` produces, and holding the entry would
        // leak a live-set slot on every load whose physical destination is later renamed away.
        base    = (alloc_this || reset_this) ? '0 : slot_cnt_q[s];
        nxt     = step(base, wr0_valid_i, PW'(wr0_pr_i), wr0_elem_i, this_pr);
        nxt     = step(nxt, wr_b_valid_i, PW'(wr_b_pr_i), wr_b_elem_i, this_pr);
        for (int unsigned g = 0; g < FILL_GRANS; g++)
          nxt = step(nxt, wr1_valid_i[g], PW'(wr1_pr_i), EW'(int'(wr1_elem_i) + g), this_pr);
        free_this  = (finish_i && writes_vreg_i && fin_hit[s]) ||
                     (finish_b_i && writes_vreg_b_i && fin_b_hit[s]) ||
                     (fill_finish_i && (slot_tag_q[s] == PW'(fill_finish_pr_i))) ||
                     (slot_vld_q[s] && !alloc_this && !reset_this && (nxt == CW_FULL));

        if (alloc_this || reset_this) begin
          slot_vld_q[s] <= (nxt != CW_FULL);
          slot_tag_q[s] <= this_pr;
          slot_cnt_q[s] <= nxt;
        end else if (superseded) begin
          slot_vld_q[s] <= 1'b0;
        end else if (free_this) begin
          slot_vld_q[s] <= 1'b0;
        end else if (slot_vld_q[s]) begin
          slot_cnt_q[s] <= nxt;
        end
      end

      // Dedicated SFU slot: one lifetime, freed on finish or frontier saturation.  A dispatch to
      // the same register takes the slot fresh from zero; a shared dispatch to the register, or a
      // D dispatch that supersedes it, clears the slot in the same cycle.
      if (c_disp_take) begin
        c_vld_q <= (c_nxt != CW_FULL);
        c_tag_q <= clear_c_pr;
        c_cnt_q <= c_nxt;
      end else if (c_superseded) begin
        c_vld_q <= 1'b0;
      end else if (c_vld_q) begin
        if (c_finish_now || (c_nxt == CW_FULL))
          c_vld_q <= 1'b0;
        else
          c_cnt_q <= c_nxt;
      end else if (wr_c_valid_i && (wr_c_elem_i == '0) &&
                   !started_q[PW'(wr_c_pr_i)] && !(|wc_hit) &&
                   !c_fb_shared_busy &&
                   !(d_vld_q && (d_tag_q == PW'(wr_c_pr_i))) &&
                   !(d_disp_take && (clear_d_pr == PW'(wr_c_pr_i))) &&
                   !alloc_has_pr(PW'(wr_c_pr_i))) begin
        c_vld_q <= (c_fb_nxt != CW_FULL);
        c_tag_q <= PW'(wr_c_pr_i);
        c_cnt_q <= c_fb_nxt;
      end

      // Dedicated FP8 conversion slot: the same lifetime rules as the C slot.  Supersede is
      // symmetric with the shared slots and with C above: a dispatch to a register another owner
      // names takes it over and the loser is cleared this cycle, so at most one owner ever exists.
      if (d_disp_take) begin
        d_vld_q <= (d_nxt != CW_FULL);
        d_tag_q <= clear_d_pr;
        d_cnt_q <= d_nxt;
      end else if (d_superseded) begin
        d_vld_q <= 1'b0;
      end else if (d_vld_q) begin
        if (d_finish_now || (d_nxt == CW_FULL))
          d_vld_q <= 1'b0;
        else
          d_cnt_q <= d_nxt;
      end else if (wr_d_valid_i && (wr_d_elem_i == '0) &&
                   !started_q[PW'(wr_d_pr_i)] && !(|wd_hit) &&
                   !d_fb_shared_busy &&
                   !(c_vld_q && (c_tag_q == PW'(wr_d_pr_i))) &&
                   !(c_disp_take && (clear_c_pr == PW'(wr_d_pr_i))) &&
                   !(wr_c_valid_i && (PW'(wr_c_pr_i) == PW'(wr_d_pr_i))) &&
                   !alloc_has_pr(PW'(wr_d_pr_i))) begin
        d_vld_q <= (d_fb_nxt != CW_FULL);
        d_tag_q <= PW'(wr_d_pr_i);
        d_cnt_q <= d_fb_nxt;
      end

      for (int unsigned p = 0; p < PHYS; p++) begin
        logic first_write, clears, finishes, finishes_mem;
        first_write = (wr0_valid_i && (PW'(wr0_pr_i) == PW'(p)) && (wr0_elem_i == '0)) ||
                      (wr_b_valid_i && (PW'(wr_b_pr_i) == PW'(p)) && (wr_b_elem_i == '0)) ||
                      (wr_c_valid_i && (PW'(wr_c_pr_i) == PW'(p)) && (wr_c_elem_i == '0)) ||
                      (wr_d_valid_i && (PW'(wr_d_pr_i) == PW'(p)) && (wr_d_elem_i == '0)) ||
                      (wr1_valid_i[0] && (PW'(wr1_pr_i) == PW'(p)) && (wr1_elem_i == '0));
        clears      = (clear_vld && (PW'(pr_dst_i) == PW'(p))) ||
                      (clear_b_vld && (PW'(pr_dst_b_i) == PW'(p))) ||
                      (clear_c_vld && (PW'(pr_dst_c_i) == PW'(p))) ||
                      (clear_d_vld && (PW'(pr_dst_d_i) == PW'(p))) ||
                      (fill_start_i && (PW'(fill_start_pr_i) == PW'(p)));
        finishes    = (finish_i && writes_vreg_i && (PW'(pr_dst_i) == PW'(p))) ||
                      (finish_b_i && writes_vreg_b_i && (PW'(pr_dst_b_i) == PW'(p))) ||
                      (finish_c_i && writes_vreg_c_i && (PW'(pr_dst_c_i) == PW'(p))) ||
                      (finish_d_i && writes_vreg_d_i && (PW'(pr_dst_d_i) == PW'(p)));
        finishes_mem = fill_finish_i && (PW'(fill_finish_pr_i) == PW'(p));
        // A write that arrives with its own dispatch wins over the clear: it proves the lifetime has
        // begun, which is the only thing this bit is asked.
        if (first_write)   started_q[p] <= 1'b1;
        else if (clears)   started_q[p] <= 1'b0;
        else if (finishes || finishes_mem) started_q[p] <= 1'b1;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // How much the frontier costs, measured rather than argued
  // ---------------------------------------------------------------------------
  // The frontier is exact for a producer that writes in order and conservative when one skips a
  // granule: a masked fill or a tail copy above a hole leaves the frontier where it is, and a
  // consumer of a *written* granule above the hole waits for a producer that has already written it.
  // The alternative - one bit per (register, granule) - costs 4 096 bits per lane in this
  // configuration (reports/15 section 15.63 priced it), so it is worth knowing whether anything is
  // waiting on the conservatism before paying for it.
  //
  // Two counters answer it, and this is the only place that can: the question is whether a refusal
  // was for a granule its producer had already written, which needs the option being priced. The
  // model is per lane, per lifetime - cleared when a producer takes a register, exactly like the
  // frontier - and it is simulation only, compiled out of synthesis, so nothing here reaches the
  // area ledger.
  //
  //   sim_refuse_q  cycles a query was refused; five ports, some of which nothing was waiting on
  //   sim_lost_q    of those, the granule had been written: what the bitmap would have granted
  //
  // `sim_lost_q` alone is the answer, and it does not need the request mask that the module does not
  // have: a refusal the frontier was right about cannot be counted here, whatever the port was
  // doing, because the granule was not written.
`ifndef SXRV_SYNTH
  logic [PHYS-1:0][ELEMS-1:0] sim_wr_q;
  logic [31:0]                sim_refuse_q, sim_lost_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    logic [31:0] refuse_inc, lost_inc;
    if (!rst_ni) begin
      sim_wr_q     <= '0;
      sim_refuse_q <= '0;
      sim_lost_q   <= '0;
    end else if (flush_i) begin
      // A kill ends every lifetime in flight, so no bit of the model describes anything the register
      // file still holds. The counters are not reset: they measure the run, not a lifetime.
      sim_wr_q     <= '0;
    end else begin
      if (start_i && writes_vreg_i) sim_wr_q[PW'(pr_dst_i)] <= '0;
      if (start_b_i && writes_vreg_b_i) sim_wr_q[PW'(pr_dst_b_i)] <= '0;
      if (fill_start_i)             sim_wr_q[PW'(fill_start_pr_i)] <= '0;
      if (wr0_valid_i)              sim_wr_q[PW'(wr0_pr_i)][wr0_elem_i] <= 1'b1;
      if (wr_b_valid_i)             sim_wr_q[PW'(wr_b_pr_i)][wr_b_elem_i] <= 1'b1;
      for (int unsigned g = 0; g < FILL_GRANS; g++)
        if (wr1_valid_i[g]) sim_wr_q[PW'(wr1_pr_i)][EW'(int'(wr1_elem_i) + g)] <= 1'b1;
      // Per port, into a temporary: several refused ports in one cycle are several events, and four
      // non-blocking increments of one counter in one block is one increment. The first version of
      // this counted a cycle with all four ports refused as +1, which is how a counter quietly stops
      // meaning what its name says.
      refuse_inc = '0;
      lost_inc   = '0;
      for (int unsigned q = 0; q < NQ; q++) begin
        if (!q_ready_o[q]) begin
          refuse_inc = refuse_inc + 32'd1;
          if (sim_wr_q[PW'(q_pr_i[q])][q_elem_i[q]]) lost_inc = lost_inc + 32'd1;
        end
      end
      sim_refuse_q <= sim_refuse_q + refuse_inc;
      sim_lost_q   <= sim_lost_q + lost_inc;
    end
  end
`endif

  // The live set is sized for the queue's depth, not for the register file. If a configuration ever
  // outruns it the table would silently stop tracking a producer, so it says so instead - both at
  // time zero, from the bound the design declares, and per cycle if traffic finds a case the bound
  // did not cover. Simulation only: the synthesis front-end rejects `$fatal` in this shape, and the
  // flow passes SXRV_SYNTH.
`ifndef SXRV_SYNTH
  initial begin
    if ((PRODUCERS_MAX != 0) && (SLOTS < PRODUCERS_MAX + 1))
      $fatal(1, "sxrv_groupscore: %0d slots cannot track %0d live producers plus a pending free",
             SLOTS, PRODUCERS_MAX);
  end

  always_ff @(posedge clk_i) begin
    if (rst_ni && !flush_i) begin
      for (int unsigned a = 0; a < NALLOC; a++)
        if (alloc_vld[a] && !alloc_ok[a])
          $fatal(1, "sxrv_groupscore: %0d entries busy, allocator %0d could not track register %0d",
                 SLOTS, a, alloc_pr[a]);
    end
  end
`endif

endmodule

`endif
