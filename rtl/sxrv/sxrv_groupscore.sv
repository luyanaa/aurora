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
    // least the number of producers the queue can have in flight (the VIQ depth); the module asserts
    // that rather than growing silently if it is not.
    parameter int unsigned NSLOT   = 24
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // Kill: every producer in flight is about to be squashed, so no entry describes anything that will
    // still be written. The table is emptied rather than left to `finish_i`, because a killed producer
    // never finishes - the lane clears `done_o` on a flush instead of pulsing it (reports/15 section
    // 15.65) - and the live set is a finite resource where the old per-register table was not.
    input  logic                        flush_i,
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
    input  logic                        finish_i,
    input  logic                        writes_vreg_i,
    input  logic [PR_BITS-1:0]          pr_dst_i,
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
  logic [SLOTS-1:0]            w0_hit, w1_hit, fin_hit;
  logic [SLOTS-1:0][NQ-1:0]    q_hit;
  logic [CW-1:0]               w0_cnt, w1_cnt, fin_cnt;
  logic [CW-1:0]               q_cnt [NQ];

  always_comb begin
    for (int unsigned s = 0; s < SLOTS; s++) begin
      w0_hit[s]  = slot_vld_q[s] && (slot_tag_q[s] == PW'(wr0_pr_i));
      w1_hit[s]  = slot_vld_q[s] && (slot_tag_q[s] == PW'(wr1_pr_i));
      fin_hit[s] = slot_vld_q[s] && (slot_tag_q[s] == PW'(pr_dst_i));
      for (int unsigned q = 0; q < NQ; q++)
        q_hit[s][q] = slot_vld_q[s] && (slot_tag_q[s] == PW'(q_pr_i[q]));
    end
    w0_cnt  = '0;
    w1_cnt  = '0;
    fin_cnt = '0;
    for (int unsigned s = 0; s < SLOTS; s++) begin
      if (w0_hit[s])  w0_cnt  = slot_cnt_q[s];
      if (w1_hit[s])  w1_cnt  = slot_cnt_q[s];
      if (fin_hit[s]) fin_cnt = slot_cnt_q[s];
    end
    for (int unsigned q = 0; q < NQ; q++) begin
      q_cnt[q] = '0;
      for (int unsigned s = 0; s < SLOTS; s++)
        if (q_hit[s][q]) q_cnt[q] = slot_cnt_q[s];
    end
  end


  // Column of the port-to-entry match matrix: the entries that hold this query's register.
  function automatic logic [SLOTS-1:0] q_hit_col(input int unsigned q);
    for (int unsigned s = 0; s < SLOTS; s++) q_hit_col[s] = q_hit[s][q];
  endfunction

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
      logic hit;
      hit = |q_hit_col(q);
      q_ready_o[q] = hit ? (q_cnt[q] > CW'(q_elem_i[q])) : started_q[PW'(q_pr_i[q])];
    end
    for (int unsigned p = 0; p < PHYS; p++)
      started_o[p] = started_q[p];
  end

  // ---------------------------------------------------------------------------
  // Allocation, release and the reset a dispatch performs
  // ---------------------------------------------------------------------------
  logic        alloc_vld, alloc_free;
  logic [PW-1:0] alloc_pr;
  logic [SW-1:0] alloc_idx;
  logic [SLOTS-1:0] start_hit, fill_hit;
  logic        clear_vld;                       // a dispatch: this register's lifetime restarts
  logic [PW-1:0] clear_pr;

  always_comb begin
    for (int unsigned s = 0; s < SLOTS; s++) begin
      start_hit[s] = slot_vld_q[s] && (slot_tag_q[s] == PW'(pr_dst_i));
      fill_hit[s]  = slot_vld_q[s] && (slot_tag_q[s] == PW'(fill_start_pr_i));
    end
    clear_vld = start_i && writes_vreg_i;
    clear_pr  = PW'(pr_dst_i);
  end

  // Up to *two* allocations per cycle, in the order the events can arrive. Two, because the machine
  // dispatches two operations in a cycle and the interesting pair is a computation and a load - two
  // destinations that both need a fresh frontier. Serving one per cycle was a bandwidth limit dressed
  // as a capacity question: the table has 24 entries, and with one allocator the second destination of
  // a paired dispatch silently reuses whatever entry it already had and nothing stalls to say so.
  //
  // A dispatch comes first - it is the event that *creates* a lifetime - and the memory side's
  // fill_start is the same event from the other port, so those two are served first and independently.
  // A write that lands on element 0 of a register with no entry and no `started` bit is the third rule
  // observed where it happens, and it uses whichever allocator is still free.
  logic [PW-1:0] alloc_pr1;
  logic          alloc_vld1;
  logic [SW-1:0] alloc_idx1;
  logic          alloc0_vld, alloc1_vld;
  logic [PW-1:0] alloc0_pr, alloc1_pr;
  logic [SW-1:0] alloc0_idx;

  always_comb begin
    alloc0_vld = 1'b0;
    alloc0_pr  = '0;
    alloc1_vld = 1'b0;
    alloc1_pr  = '0;
    if (clear_vld && !(|start_hit)) begin
      alloc0_vld = 1'b1;
      alloc0_pr  = PW'(pr_dst_i);
      // the memory side's destination, if it is a different register
      if (fill_start_i && !(|fill_hit) && (PW'(fill_start_pr_i) != PW'(pr_dst_i))) begin
        alloc1_vld = 1'b1;
        alloc1_pr  = PW'(fill_start_pr_i);
      end
    end else if (fill_start_i && !(|fill_hit)) begin
      alloc0_vld = 1'b1;
      alloc0_pr  = PW'(fill_start_pr_i);
    end else if (wr0_valid_i && (wr0_elem_i == '0) && !(|w0_hit) && !started_q[PW'(wr0_pr_i)]) begin
      alloc0_vld = 1'b1;
      alloc0_pr  = PW'(wr0_pr_i);
    end else if (wr1_valid_i[0] && (wr1_elem_i == '0) && !(|w1_hit) && !started_q[PW'(wr1_pr_i)]) begin
      alloc0_vld = 1'b1;
      alloc0_pr  = PW'(wr1_pr_i);
    end
  end

  // Two lowest free entries, allocated independently: the first is the lowest index free in the table
  // as it stands, the second the lowest free one that the first did not just take.
  always_comb begin
    alloc0_idx = '0;
    alloc_idx1 = '0;
    alloc_free = 1'b0;
    for (int unsigned s = SLOTS; s > 0; s--)
      if (!slot_vld_q[s-1]) begin
        alloc0_idx = SW'(s-1);
        alloc_free = 1'b1;
      end
    alloc_vld1 = 1'b0;
    for (int unsigned s = SLOTS; s > 0; s--)
      if (!slot_vld_q[s-1] && (SW'(s-1) != alloc0_idx)) begin
        alloc_idx1 = SW'(s-1);
        alloc_vld1 = 1'b1;
      end
    // Keep the old names for the rest of the module: alloc_vld/alloc_idx are the first allocator.
    alloc_vld  = alloc0_vld;
    alloc_pr   = alloc0_pr;
    alloc_idx  = alloc0_idx;
    alloc_pr1  = alloc1_pr;
    alloc_vld1 = alloc_vld1 && alloc1_vld;
  end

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
    end else if (flush_i) begin
      // One cycle, no exceptions: after a kill no entry describes a live producer. `started_q` stays,
      // because it answers "has this register been written in its current lifetime", which a squashed
      // producer did not change - its destination is recycled and cleared at its next dispatch.
      slot_vld_q <= '0;
    end else begin
      for (int unsigned s = 0; s < SLOTS; s++) begin
        logic        alloc_this, reset_this, free_this;
        logic [PW-1:0] this_pr;
        logic [CW-1:0] base, nxt;

        alloc_this = (alloc_vld && (alloc_idx == SW'(s))) ||
                     (alloc_vld1 && (alloc_idx1 == SW'(s)));
        // A dispatch to a register that still has an entry restarts that entry's walk rather than
        // allocating a second one: one entry per register is an invariant of the table.
        reset_this = (clear_vld && start_hit[s]) || (fill_start_i && fill_hit[s]);
        free_this  = finish_i && writes_vreg_i && fin_hit[s];

        this_pr = alloc_this ? ((alloc_vld && (alloc_idx == SW'(s))) ? alloc_pr : alloc_pr1)
                             : slot_tag_q[s];
        base    = (alloc_this || reset_this) ? '0 : slot_cnt_q[s];
        nxt     = step(base, wr0_valid_i, PW'(wr0_pr_i), wr0_elem_i, this_pr);
        for (int unsigned g = 0; g < FILL_GRANS; g++)
          nxt = step(nxt, wr1_valid_i[g], PW'(wr1_pr_i), EW'(int'(wr1_elem_i) + g), this_pr);

        if (alloc_this || reset_this) begin
          slot_vld_q[s] <= 1'b1;
          slot_tag_q[s] <= alloc_this ? alloc_pr : slot_tag_q[s];
          slot_cnt_q[s] <= nxt;
        end else if (free_this) begin
          slot_vld_q[s] <= 1'b0;
        end else if (slot_vld_q[s]) begin
          slot_cnt_q[s] <= nxt;
        end
      end

      for (int unsigned p = 0; p < PHYS; p++) begin
        logic first_write, clears, finishes;
        first_write = (wr0_valid_i && (PW'(wr0_pr_i) == PW'(p)) && (wr0_elem_i == '0)) ||
                      (wr1_valid_i[0] && (PW'(wr1_pr_i) == PW'(p)) && (wr1_elem_i == '0));
        clears      = (clear_vld && (PW'(pr_dst_i) == PW'(p))) ||
                      (fill_start_i && (PW'(fill_start_pr_i) == PW'(p)));
        finishes    = finish_i && writes_vreg_i && (PW'(pr_dst_i) == PW'(p));
        // A write that arrives with its own dispatch wins over the clear: it proves the lifetime has
        // begun, which is the only thing this bit is asked.
        if (first_write)   started_q[p] <= 1'b1;
        else if (clears)   started_q[p] <= 1'b0;
        else if (finishes) started_q[p] <= 1'b1;
      end
    end
  end

  // The live set is sized for the queue's depth, not for the register file. If a configuration ever
  // outruns it the table would silently stop tracking a producer, so it says so instead. Simulation
  // only: the synthesis front-end rejects `$fatal` in this shape, and the flow passes SXRV_SYNTH.
`ifndef SXRV_SYNTH
  always_ff @(posedge clk_i) begin
    if (rst_ni && ((alloc_vld && !alloc_free) || (alloc_vld1 && !alloc_free)))
      $fatal(1, "sxrv_groupscore: %0d entries busy, a producer was dispatched for register %0d",
             SLOTS, alloc_pr);
  end
`endif

endmodule

`endif
