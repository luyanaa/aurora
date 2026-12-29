// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The memory unit's second context: a store parks outside the engine while it waits for permission
// to write, and the engine stays free for a younger load.
//
// Why this exists. A store may not touch memory until the sequencer says it is the oldest entry in
// the queue - that is what makes its side effect undoable, and the engine enforces it by holding the
// store inside itself and gating the write phase on `st_commit`. The cost is that the engine is busy
// for the whole wait while transferring nothing. Measured on the pipe kernel (reports/15 section
// 15.55.2), every refusal of the second dispatch port was this: a load and a computation were both
// ready, the selection was legal, and the memory engine was still absorbing the operation dispatched
// the cycle before. The two units' busy windows tiled the timeline, so no cycle ever had two free
// units and `dual` stayed at zero.
//
// So the wait moves out of the engine. A store is accepted here, parks in a register, and the engine
// stays free; the store is forwarded the moment two things are true - the sequencer has granted it,
// and the engine is idle. A load arriving while a store is parked goes straight to the engine, which
// is the whole point, and the engine's own ordering rules are untouched because it still sees one
// operation at a time.
//
// The one thing that cannot be left to the engine is the ordering between the parked store and a
// younger load: the load would read memory the store has not written yet. Ranges are compared here -
// a unit-stride operation's bytes are `[rs1, rs1 + vl*sew)` - and a load that overlaps the parked
// store waits. That is a property of this module rather than of the engine, so it is stated once
// here and checked in the bench: `overlap_block_o` is high on the cycle an overlapping load was
// refused, which a test can count and a debug trace can print.
//
// What this is not: two memory operations in flight. One engine, one park slot. Two loads still
// serialize, and a store behind a store still waits. §15.64 says what that leaves on the table.
`ifndef SXRV_MEMCTX_SV
`define SXRV_MEMCTX_SV

module sxrv_memctx (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // Kill: the parked store is younger than the fault that caused it, so it is discarded without
    // side effects - it never reached memory. It still completes, because the queue dispatched it
    // here and retires it like any other killed operation (the engine does the same for a store it
    // had already accepted, see sxrv_hblsu's st_drop).
    input  logic                        flush_i,
    // ----------------------------------------------------------------------
    // Upstream: the dispatcher
    // ----------------------------------------------------------------------
    input  logic                        up_valid_i,
    output logic                        up_ready_o,
    input  sxrv_pkg::disp_req_t         up_req_i,
    // The permission to write, from the sequencer, naming whichever entry is the oldest. It is
    // passed through to the engine unchanged; this module only uses it to decide when the parked
    // store may go.
    input  logic                        st_commit_valid_i,
    input  logic [sxrv_pkg::IDX_W-1:0]  st_commit_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0]  st_commit_xid_i,
    // ----------------------------------------------------------------------
    // Downstream: the engine
    // ----------------------------------------------------------------------
    output logic                        dn_valid_o,
    input  logic                        dn_ready_i,
    // The engine's bus and lane ports are shared with the indexed unit, which owns them outright
    // while it is busy (the backend's mux is selected by it). A load may not start and a parked store
    // may not be forwarded while that is true, or the engine would run with its ports switched away.
    input  logic                        bus_busy_i,
    output sxrv_pkg::disp_req_t         dn_req_o,
    input  logic                        dn_done_valid_i,
    input  sxrv_pkg::done_t             dn_done_i,
    // ----------------------------------------------------------------------
    // Completion, from either context
    // ----------------------------------------------------------------------
    output logic                        done_valid_o,
    output sxrv_pkg::done_t             done_o,
    // ----------------------------------------------------------------------
    // Observability
    // ----------------------------------------------------------------------
    // A load was refused because it overlapped the parked store. Counted by the bench and printed by
    // the SoC testbench's dispatch trace.
    output logic                        overlap_block_o,
    // A store is parked and waiting for its grant.
    output logic                        parked_o
);

  // ---------------------------------------------------------------------------
  // What the incoming request is
  // ---------------------------------------------------------------------------
  logic        up_is_store;
  assign up_is_store = (up_req_i.op == sxrv_pkg::OP_VST);

  // Byte range of a unit-stride operation: [rs1, rs1 + vl * sew). A zero-length range is empty and
  // overlaps nothing, which is the right answer for vl = 0 - the operation reads and writes no
  // bytes, so a younger load cannot conflict with it.
  function automatic logic [63:0] req_bytes(input sxrv_pkg::disp_req_t r);
    logic [63:0] sew;
    begin
      sew = (r.vtype[5:3] == sxrv_pkg::VSEW_32) ? 64'd4 : 64'd8;
      return r.vl * sew;
    end
  endfunction

  function automatic logic [63:0] req_end(input sxrv_pkg::disp_req_t r);
    logic [63:0] start, len;
    begin
      start = r.rs1;
      len   = req_bytes(r);
      // Saturate rather than wrap: a range that runs past the top of the address space must compare
      // as "everything above start", not as a range that curls round to zero and looks empty.
      return ((start + len) < start) ? 64'hFFFF_FFFF_FFFF_FFFF : (start + len);
    end
  endfunction

  // ---------------------------------------------------------------------------
  // The park slot
  // ---------------------------------------------------------------------------
  logic                 park_vld_q;
  sxrv_pkg::disp_req_t  park_q;

  assign parked_o = park_vld_q;

  // The granted store may go: the grant names the slot this module is holding. The transaction id is
  // matched as well as the index, for the reason sxrv_hblsu's own latch gives - a slot index can be
  // reused between a squashed entry and its successor, and the id is what tells them apart.
  logic park_granted;
  assign park_granted = park_vld_q && st_commit_valid_i &&
                        (st_commit_idx_i == park_q.idx) && (st_commit_xid_i == park_q.xid);

  // ---------------------------------------------------------------------------
  // Admission
  // ---------------------------------------------------------------------------
  logic ranges_overlap, load_blocked;
  always_comb begin
    // A load is admitted only when the zero-or-one parked store does not cover any byte of it.
    ranges_overlap = park_vld_q && (req_bytes(up_req_i) != 0) &&
                     (up_req_i.rs1 < req_end(park_q)) && (park_q.rs1 < req_end(up_req_i));
    load_blocked   = ranges_overlap && !up_is_store;
  end

  // A store parks only when the grant already names it, i.e. only when it is the head of the queue at
  // the moment it is offered (reports/15 section 15.64.1). Two rules that look equally natural both
  // deadlock:
  //   * "a store always parks" - a younger store parks, the older one behind it cannot be dispatched
  //     past the occupied park, and the younger one is never granted because it is not the head;
  //   * "a store parks when the engine is idle" - the same deadlock one level down, because the older
  //     store is still in the queue when the younger one takes the slot.
  // A store that is *not* the head is therefore refused here and waits in the queue, where it blocks
  // nothing: an entry younger than it could not retire past it anyway. When it becomes the head, the
  // grant names it and it parks - and only then is the engine free for a load behind it.
  logic grant_names_incoming;
  assign grant_names_incoming = st_commit_valid_i && (st_commit_idx_i == up_req_i.idx) &&
                                (st_commit_xid_i == up_req_i.xid);

  // One arbitration, one handshake. The forward of a parked store and the admission of a load both
  // want the engine this cycle, and there is one engine, so the arbitration is resolved once and
  // `up_ready_o` is derived from the *result* rather than in parallel with it. Written any other way
  // the two questions answer independently and the module lies: with `fwd` and `accept_load` both high
  // the upstream is told the load was taken while the engine is handed the parked store, so the load is
  // dispatched by the queue and never executed - the defect this form removes. `load_blocked` is part
  // of the same arbitration for the same reason: a load refused for overlap must not appear on the
  // downstream valid either.
  logic accept_park, accept_load;
  always_comb begin
    accept_park = up_valid_i && up_is_store && !park_vld_q && grant_names_incoming && !load_blocked;
    accept_load = up_valid_i && !up_is_store && !load_blocked && !fwd && dn_ready_i && !bus_busy_i;
    up_ready_o  = accept_park || accept_load;
    overlap_block_o = up_valid_i && load_blocked;
  end

  // ---------------------------------------------------------------------------
  // Forwarding the parked store
  // ---------------------------------------------------------------------------
  logic fwd;
  assign fwd = park_granted && dn_ready_i && !bus_busy_i;

  // A store never goes straight into the engine: it parks, and the forward path below is the only
  // way it reaches the engine.
  assign dn_valid_o = fwd || accept_load;
  assign dn_req_o   = fwd ? park_q : up_req_i;

  // ---------------------------------------------------------------------------
  // Completion
  // ---------------------------------------------------------------------------
  // The engine completes whatever it holds; a parked store that never reached it completes here when
  // the kill discards it, which is what keeps the queue's accounting whole.
  logic        park_kill;
  assign park_kill = flush_i && park_vld_q && !fwd;

  sxrv_pkg::done_t park_done;
  always_comb begin
    park_done.idx   = park_q.idx;
    park_done.xid   = park_q.xid;
    park_done.data  = '0;
    park_done.fault = 1'b0;
    park_done.flags = '0;
    park_done.vxsat = 1'b0;
    park_done.tval  = '0;
    park_done.cause  = 4'd0;
    park_done.vstart = '0;
    // One completion per cycle, and the engine's wins: a kill that lands on the same cycle as a real
    // completion must not relabel it. The parked store's own kill is emitted on a later cycle, which
    // the queue is in no hurry about.
    done_valid_o = dn_done_valid_i || (park_kill && !dn_done_valid_i);
    done_o       = dn_done_valid_i ? dn_done_i : park_done;
  end

  // ---------------------------------------------------------------------------
  // State
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      park_vld_q <= 1'b0;
      park_q     <= '0;
    end else begin
      if (accept_park) begin
        park_vld_q <= 1'b1;
        park_q     <= up_req_i;
      end else if (fwd || park_kill) begin
        park_vld_q <= 1'b0;
      end
    end
  end

  // The engine sees a store only through the grant path, and a parked store is only ever forwarded
  // once its grant has arrived. Simulation only, because the synthesis front-end rejects `$fatal` in
  // this shape (the flow defines SXRV_SYNTH).
`ifndef SXRV_SYNTH
  always_ff @(posedge clk_i) begin
    if (rst_ni && dn_valid_o && dn_ready_i && (dn_req_o.op == sxrv_pkg::OP_VST) && !fwd)
      $fatal(1, "sxrv_memctx: a store reached the engine without its grant");
    if (rst_ni && fwd && !park_granted)
      $fatal(1, "sxrv_memctx: a parked store was forwarded before it was granted");
  end
`endif

endmodule

`endif
