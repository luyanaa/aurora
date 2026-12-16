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
    parameter int unsigned NQ      = 5
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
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

  logic [CW-1:0] front [PHYS];

  // ---------------------------------------------------------------------------
  // Queries: strictly past the element being read
  // ---------------------------------------------------------------------------
  // Greater, not greater-or-equal: the frontier counts what is present, so element e is present when
  // front > e. Equality here would let a consumer read the element its producer is about to write,
  // which is the whole class of bug this module exists to prevent.
  always_comb begin
    for (int unsigned q = 0; q < NQ; q++)
      q_ready_o[q] = (front[PW'(q_pr_i[q])] > CW'(q_elem_i[q]));
    for (int unsigned p = 0; p < PHYS; p++)
      started_o[p] = (front[p] != '0);
  end

  // ---------------------------------------------------------------------------
  // Frontier advance
  // ---------------------------------------------------------------------------
  // One function for the two ports, called twice per register: the second call sees the value the
  // first would have produced, which is what makes "two writes to the same register in one cycle"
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
      for (int unsigned p = 0; p < PHYS; p++)
        // The architectural mappings hold the reset contents of the register file, so they are
        // whole from the first cycle. Everything above them is free and will be cleared by its
        // owner's first write.
        front[p] <= CW'((p < ARCH) ? ELEMS : 0);
    end else begin
      for (int unsigned p = 0; p < PHYS; p++) begin
        logic [CW-1:0] nxt;
        // writes_vreg_i is part of the contract, not just a lane-side gate: a store starts on the
        // same pulse and owns no destination, and clearing whatever pr_dst_i happens to name would
        // make a store wipe the readiness of an unrelated register.
        if ((start_i && writes_vreg_i && (PW'(pr_dst_i) == PW'(p))) ||
            (fill_start_i && (PW'(fill_start_pr_i) == PW'(p)))) nxt = '0;
        else                                       nxt = front[p];
        nxt = step(nxt,     wr0_valid_i, PW'(wr0_pr_i), wr0_elem_i, PW'(p));
        for (int unsigned g = 0; g < FILL_GRANS; g++)
          nxt = step(nxt, wr1_valid_i[g], PW'(wr1_pr_i),
                     EW'(int'(wr1_elem_i) + g), PW'(p));
        if (finish_i && writes_vreg_i && (PW'(pr_dst_i) == PW'(p))) nxt = CW_FULL;
        front[p] <= nxt;
      end
    end
  end

endmodule

`endif
