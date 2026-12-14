// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// 16-entry vector issue queue (VIQ) with two dispatch ports.
//
// The queue is the whole point of the 1i-2p split: CVA6 delivers at most one
// instruction per cycle, the queue absorbs burstiness and long memory latency, and the
// dispatcher drains two ready, non-conflicting operations per cycle into different
// function units.
//
// Rules implemented here (see reports/09 for the argument):
//   * issue order is program order; dispatch order is not
//   * RAW is enforced on architectural indices; WAW/WAR are handled by renaming
//   * memory operations dispatch in order among themselves, so the LSU sees a
//     program-ordered stream and may still complete out of order
//   * fence.v is a barrier: younger entries wait until every older entry has retired
//   * dma.wait(tag) waits for one bit in the DMA completion bitmap
//
// The O(DEPTH^2) dependency scan is deliberate for a 16-entry queue: 256 5-bit
// comparators against the alternative of a wakeup CAM that costs more than the queue.

`ifndef SXRV_VIQ_SV
`define SXRV_VIQ_SV

module sxrv_viq #(
    parameter int unsigned DEPTH = sxrv_pkg::VIQ_DEPTH,
    parameter int unsigned PORTS = sxrv_pkg::DISP_PORTS
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    input  logic                    flush_i,
    // Accept (from the sequencer front end)
    input  logic                    push_valid_i,
    output logic                    push_ready_o,
    input  sxrv_pkg::viq_entry_t    push_entry_i,
    // Dispatch
    output logic [PORTS-1:0]        disp_valid_o,
    input  logic [PORTS-1:0]        disp_ready_i,
    output sxrv_pkg::disp_req_t     disp_req_o [PORTS],
    output logic [PORTS-1:0]        disp_fire_o,
    // Completion (one channel per function unit)
    input  logic [sxrv_pkg::NUM_FU-1:0] done_valid_i,
    input  sxrv_pkg::done_t         done_i [sxrv_pkg::NUM_FU],
    // DMA completion bitmap
    input  logic [sxrv_pkg::DMA_TAGS-1:0] dma_done_i,
    // Retire
    output logic                    retire_valid_o,
    input  logic                    retire_ack_i,
    output sxrv_pkg::viq_entry_t    retire_entry_o,
    output logic [63:0]             retire_data_o,
    output logic                    retire_fault_o,
    output logic [63:0]             retire_tval_o,
    // Status
    output logic                    empty_o,
    output logic                    full_o,
    output logic [$clog2(DEPTH+1)-1:0] count_o,
    output logic                    barrier_o,
    output logic                    dual_dispatch_o
);

  localparam int unsigned IDX_W = $clog2(DEPTH);
  localparam int unsigned CNT_W = $clog2(DEPTH + 1);
  localparam int unsigned SEQ_W = 6;

  sxrv_pkg::viq_entry_t ent [DEPTH];
  logic                 dispatched [DEPTH];
  logic                 completed  [DEPTH];
  logic [63:0]          result_data [DEPTH];
  logic                 result_fault [DEPTH];
  logic [63:0]          result_tval [DEPTH];

  logic [IDX_W-1:0]     head;
  logic [CNT_W-1:0]     count;
  logic [SEQ_W-1:0]     barrier_seq;
  logic [3:0]           gen_ctr;
  logic                 barrier_valid;

  logic [IDX_W-1:0]     push_idx;
  logic [CNT_W-1:0]     age [DEPTH];
  logic                 cand [DEPTH];
  logic                 cand1 [DEPTH];
  logic                 sel_valid [PORTS];
  logic [IDX_W-1:0]     sel_idx [PORTS];
  logic [CNT_W-1:0]     sel_age [PORTS];

  // ---------------------------------------------------------------------------
  // Queue pointers
  // ---------------------------------------------------------------------------
  assign push_idx    = IDX_W'(head + IDX_W'(count));
  assign push_ready_o = (count < CNT_W'(DEPTH)) && !flush_i;
  assign full_o      = (count == CNT_W'(DEPTH));
  assign empty_o     = (count == '0);
  assign count_o     = CNT_W'(count);
  assign barrier_o   = barrier_valid;

  // ---------------------------------------------------------------------------
  // Age of every slot relative to the retire head
  // ---------------------------------------------------------------------------
  always_comb begin
    for (int unsigned i = 0; i < DEPTH; i++) begin
      age[i] = CNT_W'((i >= int'(head)) ? (i - int'(head)) : (DEPTH + i - int'(head)));
    end
  end

  // Is a younger than b, in the 6-bit sequence space? True when the forward distance from
  // b to a is between 1 and HALF-1. Comparisons of wrapped counters cannot use ">", and
  // with at most DEPTH outstanding entries the distance is bounded well inside HALF.
  function automatic logic seq_younger(input logic [SEQ_W-1:0] a,
                                       input logic [SEQ_W-1:0] b);
    logic [SEQ_W-1:0] d;
    d = SEQ_W'(a - b);
    return (d != '0) && (d < SEQ_W'(1 << (SEQ_W - 1)));
  endfunction

  // ---------------------------------------------------------------------------
  // Eligibility
  // ---------------------------------------------------------------------------
  always_comb begin
    for (int unsigned i = 0; i < DEPTH; i++) begin
      cand[i] = ent[i].valid && !dispatched[i] && !completed[i] && (age[i] < count);
      // Fences never dispatch to a unit; they complete in the retire path.
      if (ent[i].is_fence) cand[i] = 1'b0;
      // Barrier: younger entries wait.
      // Younger than the barrier, in modular arithmetic. A plain ">" breaks at the 6-bit
      // wrap: entry 3 pushed after entry 61 has seq 3 < 61 and would be treated as older
      // than the barrier, so it dispatches before the fence retires. The distance from the
      // barrier is never more than DEPTH (16) while HALF is 32, so the test is exact.
      if (cand[i] && barrier_valid && seq_younger(ent[i].seq, barrier_seq)) cand[i] = 1'b0;
      // dma.wait(tag)
      if (cand[i] && ent[i].is_dmawait && !dma_done_i[ent[i].dma_tag]) cand[i] = 1'b0;
      // RAW against older, not-yet-completed producers, and in-order memory issue.
      for (int unsigned j = 0; j < DEPTH; j++) begin
        if ((i != j) && ent[j].valid && !completed[j] && (age[j] < age[i]) && (age[i] < count)) begin
          if (ent[j].writes_vreg &&
              ((ent[j].vd_arch == ent[i].vs1_arch) || (ent[j].vd_arch == ent[i].vs2_arch)))
            cand[i] = 1'b0;
          // A read-modify-write operation also consumes the register vd names, so it
          // depends on the producer of the *old* mapping. Renaming removed the WAR hazard
          // on vd; it did not remove this RAW, and leaving it out lets an FMA dispatch
          // while the load that fills its accumulator is still in flight.
          if (ent[j].writes_vreg && ent[i].reads_vd && (ent[j].vd_arch == ent[i].vd_arch))
            cand[i] = 1'b0;
          if (sxrv_pkg::sxrv_is_mem(ent[i].op) && sxrv_pkg::sxrv_is_mem(ent[j].op) &&
              !dispatched[j])
            cand[i] = 1'b0;
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Two-port selection: oldest eligible, then oldest eligible in a different unit
  // ---------------------------------------------------------------------------
  always_comb begin
    sel_valid[0] = 1'b0;
    sel_idx[0]   = '0;
    sel_age[0]   = '1;
    for (int unsigned i = 0; i < DEPTH; i++) begin
      if (cand[i] && (age[i] < sel_age[0])) begin
        sel_valid[0] = 1'b1;
        sel_idx[0]   = IDX_W'(i);
        sel_age[0]   = age[i];
      end
    end

    for (int unsigned i = 0; i < DEPTH; i++) begin
      cand1[i] = cand[i];
      if (sel_valid[0] && (i == int'(sel_idx[0]))) cand1[i] = 1'b0;
      if (sel_valid[0] && (ent[i].fu == ent[sel_idx[0]].fu)) cand1[i] = 1'b0;
      // A writeback instruction must not be dispatched on the same cycle as an older
      // instruction that reads the same architectural register (WAR is free via
      // renaming, but the operand read must have taken place; the queue keeps that
      // safe by requiring completion of the older consumer).
      if (sel_valid[0] && cand1[i]) begin
        for (int unsigned j = 0; j < DEPTH; j++) begin
          if (ent[j].valid && !completed[j] && (age[j] < age[i]) &&
              (ent[j].vd_arch == ent[i].vd_arch) && sxrv_pkg::sxrv_is_mem(ent[j].op))
            cand1[i] = 1'b0;
        end
      end
    end

    sel_valid[1] = 1'b0;
    sel_idx[1]   = '0;
    sel_age[1]   = '1;
    for (int unsigned i = 0; i < DEPTH; i++) begin
      if (cand1[i] && (age[i] < sel_age[1])) begin
        sel_valid[1] = 1'b1;
        sel_idx[1]   = IDX_W'(i);
        sel_age[1]   = age[i];
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Dispatch request and fire
  // ---------------------------------------------------------------------------
  for (genvar p = 0; p < PORTS; p++) begin : gen_disp
    assign disp_valid_o[p] = sel_valid[p];
    assign disp_fire_o[p]  = sel_valid[p] && disp_ready_i[p];

    always_comb begin
      disp_req_o[p]               = '0;
      disp_req_o[p].idx           = IDX_W'(sel_idx[p]);
      disp_req_o[p].instr         = ent[sel_idx[p]].instr;
      disp_req_o[p].fu            = ent[sel_idx[p]].fu;
      disp_req_o[p].op            = ent[sel_idx[p]].op;
      disp_req_o[p].id            = ent[sel_idx[p]].id;
      disp_req_o[p].vd_arch       = ent[sel_idx[p]].vd_arch;
      disp_req_o[p].vs1_arch      = ent[sel_idx[p]].vs1_arch;
      disp_req_o[p].vs2_arch      = ent[sel_idx[p]].vs2_arch;
      disp_req_o[p].pr_dst        = ent[sel_idx[p]].pr_dst;
      disp_req_o[p].pr_src1       = ent[sel_idx[p]].pr_src1;
      disp_req_o[p].pr_src2       = ent[sel_idx[p]].pr_src2;
      disp_req_o[p].rs1           = ent[sel_idx[p]].rs1;
      disp_req_o[p].rs2           = ent[sel_idx[p]].rs2;
      disp_req_o[p].vl            = ent[sel_idx[p]].vl;
      disp_req_o[p].vtype         = ent[sel_idx[p]].vtype;
      disp_req_o[p].wb            = ent[sel_idx[p]].wb;
      disp_req_o[p].rd            = ent[sel_idx[p]].rd;
      disp_req_o[p].gen           = ent[sel_idx[p]].gen;
      disp_req_o[p].pr_acc        = ent[sel_idx[p]].pr_old;
    end
  end

  assign dual_dispatch_o = disp_fire_o[0] && disp_fire_o[1];

  // ---------------------------------------------------------------------------
  // Retire
  // ---------------------------------------------------------------------------
  assign retire_valid_o = (count != '0) && ent[head].valid && completed[head];
  assign retire_entry_o = ent[head];
  assign retire_data_o  = result_data[head];
  assign retire_fault_o = result_fault[head];
  assign retire_tval_o  = result_tval[head];

  // ---------------------------------------------------------------------------
  // Sequential
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      head          <= '0;
      count         <= '0;
      barrier_seq   <= '0;
      barrier_valid <= 1'b0;
      // A constant reset value is required: an async reset that loads an expression
      // becomes an async-load flop ($aldff), which no open standard-cell library has,
      // and which yosys reports as an unmapped cell with unknown area. The generation
      // counter is bumped on flush and on push, not on reset.
      gen_ctr       <= '0;
      for (int unsigned i = 0; i < DEPTH; i++) begin
        ent[i].valid   <= 1'b0;
        dispatched[i]  <= 1'b0;
        completed[i]   <= 1'b0;
        result_data[i] <= '0;
        result_fault[i]<= 1'b0;
        result_tval[i] <= '0;
      end
    end else if (flush_i) begin
      head          <= '0;
      count         <= '0;
      barrier_valid <= 1'b0;
      gen_ctr       <= 4'(gen_ctr + 1'b1);
      for (int unsigned i = 0; i < DEPTH; i++) begin
        ent[i].valid  <= 1'b0;
        dispatched[i] <= 1'b0;
        completed[i]  <= 1'b0;
      end
    end else begin
      // Completion
      for (int unsigned f = 0; f < sxrv_pkg::NUM_FU; f++) begin
        // A stale completion (flushed instruction, slot reused) is dropped by matching
        // the incarnation tag, not by trusting the index alone.
        if (done_valid_i[f] && ent[done_i[f].idx].valid &&
            (ent[done_i[f].idx].gen == done_i[f].gen)) begin
          completed[done_i[f].idx]    <= 1'b1;
          result_data[done_i[f].idx]  <= done_i[f].data;
          result_fault[done_i[f].idx] <= done_i[f].fault;
          result_tval[done_i[f].idx]  <= done_i[f].tval;
        end
      end

      // Dispatch
      for (int unsigned p = 0; p < PORTS; p++) begin
        if (disp_fire_o[p]) dispatched[sel_idx[p]] <= 1'b1;
      end

      // Retire
      if (retire_valid_o && retire_ack_i) begin
        ent[head].valid <= 1'b0;
        dispatched[head] <= 1'b0;
        completed[head]  <= 1'b0;
        head  <= IDX_W'(head + 1'b1);
        // count is updated once, from one expression, at the bottom of this block: a
        // retire and a push in the same cycle used to write it twice, and the second
        // assignment silently won, so a simultaneous push+retire *incremented* the
        // occupancy. push_idx is head + count, so the error also mis-addresses the slot.
        if (ent[head].is_fence && barrier_valid && (ent[head].seq == barrier_seq))
          barrier_valid <= 1'b0;
      end

      // Fence completion: the oldest entry, a fence, with every older entry retired.
      if (ent[head].valid && ent[head].is_fence && !completed[head]) completed[head] <= 1'b1;

      // Accept
      if (push_valid_i && push_ready_o) begin
        ent[push_idx]       <= push_entry_i;
        ent[push_idx].gen   <= gen_ctr;
        gen_ctr             <= 4'(gen_ctr + 1'b1);
        dispatched[push_idx]<= 1'b0;
        completed[push_idx] <= 1'b0;

        if (push_entry_i.is_fence && !barrier_valid) begin
          barrier_valid <= 1'b1;
          barrier_seq   <= push_entry_i.seq;
        end
      end

      // Occupancy, once and from one expression. A retire and a push can happen in the
      // same cycle, and two separate nonblocking assignments to count meant the second one
      // silently won: a simultaneous push+retire incremented the occupancy instead of
      // leaving it alone. Since push_idx is head + count, the error also mis-addressed
      // the slot that was being written.
      case ({push_valid_i && push_ready_o, retire_valid_o && retire_ack_i})
        2'b10:   count <= CNT_W'(count + 1'b1);
        2'b01:   count <= CNT_W'(count - 1'b1);
        default: count <= count;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Assertions (simulation only)
  // ---------------------------------------------------------------------------
  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni && !flush_i) begin
      if (retire_valid_o && retire_ack_i)
        assert (count != '0) else $error("sxrv_viq: retire without entry");
      if (push_valid_i && push_ready_o)
        assert (count < CNT_W'(DEPTH)) else $error("sxrv_viq: push into full queue");
      // Occupancy against the entries themselves. This is the assertion the 2026-12
      // deadlock needed: count is a summary of state that is also stored in ent[].valid,
      // and the two disagreeing is what made a queue with fourteen live entries report
      // itself full and never drain.
      begin : occupancy_check
        logic [CNT_W-1:0] live;
        live = '0;
        for (int unsigned i = 0; i < DEPTH; i++) live = CNT_W'(live + CNT_W'(ent[i].valid));
        assert (live == count)
          else $error("sxrv_viq: count=%0d but %0d entries are valid", count, live);
      end
      // A slot is never handed to a new instruction while it still holds one.
      if (push_valid_i && push_ready_o)
        assert (!ent[IDX_W'((IDX_W'(head) + IDX_W'(count)) % IDX_W'(DEPTH))].valid)
          else $error("sxrv_viq: push into a slot which is still valid");
      for (int unsigned f = 0; f < sxrv_pkg::NUM_FU; f++) begin
        if (done_valid_i[f] && ent[done_i[f].idx].valid &&
            (ent[done_i[f].idx].gen == done_i[f].gen))
          assert (ent[done_i[f].idx].fu == sxrv_pkg::fu_e'(f))
            else $error("sxrv_viq: completion on wrong unit for slot %0d", done_i[f].idx);
      end
    end
  end
  // synopsys translate_on

endmodule

`endif
