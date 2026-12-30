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
//   * fence.v is a barrier: younger entries wait until every older entry has retired.
//     The barrier is a *derived* signal - the oldest live fence in the queue - not a
//     latched one, so any number of fences can be in flight at once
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
    // A transfer that failed, and what it was: 0 = the descriptor was refused before any traffic,
    // 1 = the memory refused a beat after the copy had started. Both trap at the wait and with
    // different causes, because the two are not the same bug in software.
    input  logic [sxrv_pkg::DMA_TAGS-1:0] dma_fault_i,
    input  logic [sxrv_pkg::DMA_TAGS-1:0] dma_kind_i,
    // Matrix-stream group status per 3-bit group tag. Candidate gating for `vmmacc.s` and the head
    // completion of `mxstream.wait` read this without occupying the MXU.
    input  sxrv_pkg::mxstream_status_t mxstream_status_i [sxrv_pkg::DMA_TAGS],
    // Retires the tag: the wait consuming a completion is what clears the level, so a tag can be
    // reused once its wait has retired and not before (reports/16 section 16.10.3).
    output logic [sxrv_pkg::DMA_TAGS-1:0] dma_ack_o,
    // A matrix-stream wait acknowledges its group slot separately from the DMA completion bitmap.
    // The two wait instructions share an encoding family but not a namespace.
    output logic [sxrv_pkg::DMA_TAGS-1:0] mxwait_ack_o,
    // Retire
    output logic                    retire_valid_o,
    input  logic                    retire_ack_i,
    output sxrv_pkg::viq_entry_t    retire_entry_o,
    output logic [63:0]             retire_data_o,
    output logic [4:0]              retire_flags_o,   // FP flags of the retiring instruction
    output logic                    retire_vxsat_o,   // fixed-point saturate event of this instruction
    output logic                    retire_fault_o,
    output logic [63:0]             retire_tval_o,
    // The cause the unit reported for this entry's fault (0 when it reported none).
    output logic [3:0]              retire_cause_o,
    // The element a restart resumes at, carried beside the cause and the tval because all three
    // describe the same fault (reports/15 section 15.117).
    output logic [15:0]             retire_vstart_o,
    // Commit grant: the head is an operation with an irreversible side effect and it has not
    // completed, so that side effect may be taken. The name is the contract - a store writes
    // memory, a `vmmacc` drain writes the accumulator tile, and a `dma.2d` launch starts a copy
    // engine writing memory on its own - and none can be recalled, so it may only be taken when no
    // entry older than it can still fault or be squashed. That is exactly "it is the head and it has
    // not completed", which is what this is; which operations are *eligible* is
    // `sxrv_pkg::sxrv_needs_commit`, so the definition of "irreversible" lives in one place rather
    // than in each unit's idea of it. It is a level rather than a pulse because the unit latches it
    // while it drains, and a pulse that arrived before the unit was ready would be lost.
    output logic                    commit_valid_o,
    output logic [sxrv_pkg::IDX_W-1:0] commit_idx_o,
    output logic [sxrv_pkg::XID_W-1:0] commit_xid_o,
    // Status
    output logic                    empty_o,
    output logic                    full_o,
    output logic [$clog2(DEPTH+1)-1:0] count_o,
    output logic                    barrier_o,
    output logic                    dual_dispatch_o,
    // A vector CSR instruction is in the queue: issue is held behind it so a CSR
    // read/write is ordered against every older vector instruction and its result
    // cannot race a younger instruction that would be captured before it retires.
    output logic                    vcsr_pending_o
);

  localparam int unsigned IDX_W = $clog2(DEPTH);
  localparam int unsigned CNT_W = $clog2(DEPTH + 1);

  sxrv_pkg::viq_entry_t ent [DEPTH];
  logic                 dispatched [DEPTH];
  logic                 completed  [DEPTH];
  logic [63:0]          result_data [DEPTH];
  logic [4:0]           result_flags [DEPTH];
  logic                 result_vxsat [DEPTH];
  logic                 result_fault [DEPTH];
  logic [63:0]          result_tval [DEPTH];
  logic [3:0]           result_cause [DEPTH];
  logic [15:0]          result_vstart [DEPTH];

  logic [IDX_W-1:0]     head;
  logic [CNT_W-1:0]     count;
  logic [sxrv_pkg::XID_W-1:0] xid_ctr;

  logic [IDX_W-1:0]     barrier_idx;
  logic [CNT_W-1:0]     barrier_age;
  logic                 barrier_valid;

  logic [IDX_W-1:0]     push_idx;
  // Do two physical-register groups share a member?  Used by the RAW scan so every
  // member of an LMUL/EMUL group sees the producer of any matching member.  The
  // 8x8 comparisons are formed in parallel and reduced with one reduction OR: the
  // original early-return loop became a 64-deep priority mux chain in synthesis.
  function automatic logic prg_overlaps(input sxrv_pkg::pr_group_t a,
                                        input sxrv_pkg::pr_group_t b);
    logic [63:0] hits;
    begin
      for (int unsigned i = 0; i < 8; i++)
        for (int unsigned j = 0; j < 8; j++)
          hits[i*8 + j] = (i < int'(a.n)) && (j < int'(b.n)) &&
                          (a.r[i] == b.r[j]);
      return |hits;
    end
  endfunction
  logic [CNT_W-1:0]     age [DEPTH];
  logic                 cand [DEPTH];
  logic                 cand1 [DEPTH];
  // Per older entry, for the consumer being considered: this consumer may follow that producer
  // element by element instead of waiting for it to complete.
  logic                 chainable [DEPTH];
  logic                 is_mx_start [DEPTH];
  logic                 is_mx_vmmacc [DEPTH];
  logic                 is_mx_wait [DEPTH];
  logic                 mx_older_start [DEPTH];
  logic                 mx_fault_c [DEPTH];
  logic                 mx_hold_c [DEPTH];
  logic                 mx_panel_c [DEPTH];
  logic [3:0]           mx_cause_c [DEPTH];
  logic                 mxwait_head_complete, mxwait_head_fault;
  logic [3:0]           mxwait_head_cause;
  logic                 sel_valid [PORTS];
  logic [IDX_W-1:0]     sel_idx [PORTS];
  logic [CNT_W-1:0]     sel_age [PORTS];

  // ---------------------------------------------------------------------------
  // Queue pointers
  // ---------------------------------------------------------------------------
  assign push_idx    = IDX_W'(head + IDX_W'(count));

  // Wrap guard. The transaction counter is free-running, so in principle a live entry can outlive
  // its own id: 4096 pushes to other slots while it waits is enough for the counter to arrive back
  // at its number, and the completion of whatever holds the recycled number would then be accepted
  // by it. Sizing the id generously makes that unreachable in practice; this makes it impossible in
  // principle, for any width. A push that would hand out the id of a live entry is refused until
  // that entry has left, which is one comparator per slot (sixteen, here) on the accept path and
  // nothing at all in the cycle where no id collides - which is every cycle of every kernel measured
  // so far. The blocked push is not a livelock argument: the entry holding the id is live, and a live
  // entry either completes and retires or is killed, and a kill clears it without consulting the id.
  logic xid_collision;
  always_comb begin
    xid_collision = 1'b0;
    for (int unsigned i = 0; i < DEPTH; i++) begin
      if (ent[i].valid && (ent[i].xid == sxrv_pkg::XID_W'(xid_ctr + 1'b1))) xid_collision = 1'b1;
    end
  end

  assign push_ready_o = (count < CNT_W'(DEPTH)) && !flush_i && !xid_collision;
  assign full_o      = (count == CNT_W'(DEPTH));
  assign empty_o     = (count == '0);
  assign count_o     = CNT_W'(count);
  assign barrier_o   = barrier_valid;

  always_comb begin
    vcsr_pending_o = 1'b0;
    for (int unsigned i = 0; i < DEPTH; i++)
      if (ent[i].valid && (ent[i].op == sxrv_pkg::OP_VCSR)) vcsr_pending_o = 1'b1;
  end

  // ---------------------------------------------------------------------------
  // Age of every slot relative to the retire head
  // ---------------------------------------------------------------------------
  always_comb begin
    for (int unsigned i = 0; i < DEPTH; i++) begin
      age[i] = CNT_W'((i >= int'(head)) ? (i - int'(head)) : (DEPTH + i - int'(head)));
    end
  end

  // ---------------------------------------------------------------------------
  // Barrier: the oldest live fence
  // ---------------------------------------------------------------------------
  // Latching the fence that happened to arrive when no barrier was live is what the
  // first version did, and it only tracks one fence: with `vadd, fence.v, vadd,
  // fence.v, vadd` the second fence was dropped on the floor, so the moment the first
  // one retired every younger instruction - including those behind the second barrier -
  // dispatched freely. Deriving the barrier from the queue instead makes any number of
  // fences correct for free, and it removes the modular sequence comparison: entries
  // live in a contiguous window [head, head+count), so `age` orders them exactly, while
  // a 6-bit sequence number needs a "distance is below HALF" argument that the
  // multi-fence case does not have.
  //
  // A fence counts as long as it has not retired, including the cycle it sits at the head
  // already completed. Excluding the completed-but-not-retired head would open a one-cycle
  // window in which the entries directly behind it dispatch before the fence leaves, and
  // "younger work waits until the fence retires" is the contract the fence was added for.
  always_comb begin
    barrier_valid = 1'b0;
    barrier_idx   = '0;
    barrier_age   = '1;
    for (int unsigned i = 0; i < DEPTH; i++) begin
      if (ent[i].valid && ent[i].is_fence && (age[i] < count) && (age[i] < barrier_age)) begin
        barrier_valid = 1'b1;
        barrier_idx   = IDX_W'(i);
        barrier_age   = age[i];
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Matrix-stream entry classification and status lookup
  // ---------------------------------------------------------------------------
  always_comb begin
    for (int unsigned i = 0; i < DEPTH; i++) begin
      is_mx_start[i]  = ent[i].valid && (ent[i].op == sxrv_pkg::OP_DMA2D) &&
                        ent[i].instr[31];
      is_mx_vmmacc[i] = ent[i].valid && (ent[i].op == sxrv_pkg::OP_VMMACC) &&
                        ent[i].instr[31];
      is_mx_wait[i]   = ent[i].valid && ent[i].is_mxwait;
    end
  end

  always_comb begin
    for (int unsigned i = 0; i < DEPTH; i++) begin
      mx_older_start[i] = 1'b0;
      for (int unsigned j = 0; j < DEPTH; j++) begin
        if ((i != j) && ent[j].valid && (age[j] < age[i]) && is_mx_start[j])
          mx_older_start[i] = 1'b1;
      end
      mx_fault_c[i] = 1'b0;
      mx_hold_c[i]  = 1'b0;
      mx_panel_c[i] = 1'b0;
      mx_cause_c[i] = 4'd2;
      if (is_mx_vmmacc[i]) begin
        if (!mxstream_status_i[ent[i].instr[30:28]].valid) begin
          if (mx_older_start[i]) mx_hold_c[i] = 1'b1;
          else                   mx_fault_c[i] = 1'b1;
        end else if (mxstream_status_i[ent[i].instr[30:28]].consumer_fault) begin
          mx_fault_c[i] = 1'b1;
          mx_cause_c[i] = mxstream_status_i[ent[i].instr[30:28]].fault_cause;
        end else if (mxstream_status_i[ent[i].instr[30:28]].desc_valid &&
                     ((ent[i].instr[19:15] !=
                        {1'b0, mxstream_status_i[ent[i].instr[30:28]].k_len}) ||
                      (ent[i].instr[24:22] !=
                        mxstream_status_i[ent[i].instr[30:28]].format))) begin
          mx_fault_c[i] = 1'b1;
          mx_cause_c[i] = 4'd2;
        end else if (!mxstream_status_i[ent[i].instr[30:28]].desc_valid ||
                     !mxstream_status_i[ent[i].instr[30:28]].pair_ready) begin
          mx_hold_c[i] = 1'b1;
        end else begin
          mx_panel_c[i] = mxstream_status_i[ent[i].instr[30:28]].panel_id;
        end
      end
    end
  end

  // mxstream.wait completes or faults only at the head, like dma.wait. It reads the group status:
  // descriptor fetch in progress is a legitimate wait; all blocks consumed and the producer
  // drained is success; an error is the group's precise cause; reaching the head before all blocks
  // have been consumed is INCOMPLETE_GROUP (an illegal/early wait, never a deadlock).
  always_comb begin
    mxwait_head_complete = 1'b0;
    mxwait_head_fault    = 1'b0;
    mxwait_head_cause    = 4'd2;
    if (ent[head].valid && ent[head].is_mxwait) begin
      if (!mxstream_status_i[ent[head].dma_tag].valid) begin
        mxwait_head_fault = 1'b1;
      end else if (mxstream_status_i[ent[head].dma_tag].failed) begin
        mxwait_head_fault = 1'b1;
        mxwait_head_cause = mxstream_status_i[ent[head].dma_tag].fault_cause;
      end else if (mxstream_status_i[ent[head].dma_tag].desc_valid) begin
        if (mxstream_status_i[ent[head].dma_tag].consume_seq >
            mxstream_status_i[ent[head].dma_tag].total_blocks) begin
          mxwait_head_fault = 1'b1;
        end else if (mxstream_status_i[ent[head].dma_tag].consume_seq <
                     mxstream_status_i[ent[head].dma_tag].total_blocks) begin
          mxwait_head_fault = 1'b1;
        end else if (mxstream_status_i[ent[head].dma_tag].producer_done) begin
          mxwait_head_complete = 1'b1;
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Eligibility
  // ---------------------------------------------------------------------------
  always_comb begin
    for (int unsigned i = 0; i < DEPTH; i++) begin
      cand[i] = ent[i].valid && !dispatched[i] && !completed[i] && (age[i] < count);
      // Fences never dispatch to a unit; they complete in the retire path. An instruction that is
      // already known to be illegal does the same, for the same reason: there is nothing to dispatch.
      // A vsetvl is ineligible for the same reason but is *not* a fence: it has no unit, and it is
      // not a barrier. Its configuration is already in the CSR file's speculative copy by the time
      // the next instruction is pushed, so the entry behind it reads the vl it establishes, and
      // reports/15 section 15.73 measured the barrier at 38% of `stream`.
      // A dma.wait joins them: it has no unit to dispatch to, it is not a barrier, and the queue is
      // what waits. The old gate here held it out of the candidates until `dma_done_i` was set and
      // then let it dispatch - to an FU slot it does not have (reports/16 section 16.11.2).
      if (ent[i].is_fence || ent[i].is_vsetvl || ent[i].is_dmawait ||
          ent[i].is_mxwait || (ent[i].op == sxrv_pkg::OP_VCSR)) cand[i] = 1'b0;
      if (ent[i].fault_imm) cand[i] = 1'b0;
      // A stream consumer neither jumps the stream sequence nor enters the MXU while its logical
      // A/B pair is still being produced; a stream fault completes at the head as a precise fault.
      if (is_mx_vmmacc[i] && (mx_hold_c[i] || mx_fault_c[i])) cand[i] = 1'b0;
      // Barrier: younger entries wait for the oldest live fence. Ages are unique within
      // the window [head, head+count), so this compares exactly - no wrap, no window
      // argument, and every fence in the queue is represented, not just the first.
      if (cand[i] && barrier_valid && (age[i] > barrier_age)) cand[i] = 1'b0;
      // A store, or a DMA launch, is dispatched only when it is the head of the queue.
      //
      // The mechanism, which this note used to say was unknown (reports/15 sections 15.44.1 and 15.46),
      // is a cycle. A store that is dispatched takes the memory unit and holds it until the queue
      // commits it; the commit names the head; so an older entry that has not been dispatched yet can
      // never get the unit it needs to run, can never retire, the store can never become the head, and
      // the unit is held for ever. The trace: with this rule off, the queue wedges with four entries
      // live, the head among them eligible, and *both* dispatch ports reporting "unit not ready" for
      // six thousand consecutive cycles - the unit is holding an uncommittable store, and the queue is
      // refusing nothing.
      //
      // A DMA launch has the same commit gate and therefore the same rule: its unit will not take the
      // launch until the grant names the head entry, so offering it while it is not the head only
      // holds a port and leaves the descriptor untaken. Both side effects are irreversible, so both
      // wait for the head rather than racing an older instruction that could still fault.
      //
      // The obvious relaxation - "no older entry still owes the unit a request" - is the exact negation
      // of that cycle, and it is neither sufficient nor the reason this rule exists. It was measured
      // twice. The first time it wedged tb_sxrv_core's T10 SEW-32 program while passing every other
      // bench, and the trace showed the same store accepted twice under one tag: the tag was four bits
      // of incarnation against a sixteen-slot queue and repeated every sixteen pushes, which is why the
      // tag is now sxrv_pkg::XID_W. The second time - with the wide tag - T10 passed and the *bench*
      // failed instead: T20's first half requires that a store does not start while an older entry is
      // still in the queue, and a compute is not a memory operation, so the store starts at once. That
      // is the relaxation behaving as defined, not a defect, and it is why this rule is a contract with
      // a check rather than a hazard this comment could argue away.
      //
      // The rule stays because of what the relaxation buys, which is nothing yet: with one memory
      // context at a time a store cannot overlap anything anyway, so `dual` is zero either way (section
      // 15.47). It can be reopened with the store buffer, whose prerequisite is that second context -
      // not another dispatch rule.
      if (cand[i] && (sxrv_pkg::sxrv_is_store(ent[i].op) ||
                      sxrv_pkg::sxrv_launches_dma(ent[i].op)) && (age[i] != '0)) cand[i] = 1'b0;
      // RAW against producers, by physical register, and in-order memory issue.
      //
      // Two changes from the first version, and together they are what chaining is. It compares
      // physical registers - j's destination against i's source - instead of architectural indices,
      // because renaming has already said which write this read is about; and it stops blocking once
      // the producer has been *dispatched* rather than waiting for it to complete. The consumer then
      // starts, reads the elements its producer has already written, and stalls on the ones it has
      // not (sxrv_groupscore in each lane, gating the register-file read enables).
      //
      // The exceptions are the cases where per-element readiness cannot answer the question:
      //   * different vl: the consumer would walk past the producer's last element and wait forever;
      //   * a mask on either side: a masked fill leaves holes, and the frontier refuses to cross
      //     one, which is right but not quick - the mask path keeps the completion rule;
      //   * an immediate fault: the producer will never write anything.
      for (int unsigned j = 0; j < DEPTH; j++) begin
        // Assigned on every path: a variable of a combinational block that is only written inside a
        // condition infers a latch, and Verilator says so.
        chainable[j] = 1'b0;
        if ((i != j) && ent[j].valid && !completed[j] && (age[j] < age[i]) && (age[i] < count)) begin
          // A producer may be chained past only when the consumer can follow it element by
          // element: same vl, no mask on either side, and a producer that will actually write
          // something. See the block comment above for why each of the three is required; the
          // fourth term is the indexed-access exception, whose index register is read through the
          // lane's drain port, which the group scoreboard does not gate on the HOLSU side yet.
          // Compared through the narrowed key, not the 64-bit vl: see sxrv_pkg::sxrv_vl_key and
          // section 15.48, where the full-width comparison turned out to be most of the queue.
          chainable[j] = dispatched[j] && (ent[j].vl_key == ent[i].vl_key) &&
                         !ent[j].uses_mask && !ent[i].uses_mask && !ent[j].fault_imm &&
                         (ent[i].fu != sxrv_pkg::FU_HOLSU);
          // Widening uses a cross-lane EMUL=2 destination engine whose source/old group
          // reads are not gated per element; let those operations start only after every
          // older producer has completed, and likewise hold younger consumers of a
          // widening producer until it completes.
          if (chainable[j] && (sxrv_pkg::sxrv_is_widening(ent[i].instr) ||
                               sxrv_pkg::sxrv_is_widening(ent[j].instr)))
            chainable[j] = 1'b0;
          // The vs1 field of a .vx or .vi instruction is a scalar register number or an
          // immediate, not a vector register, so it is not a source of this operation and
          // must not create a dependency on whichever vector register the number happens to
          // name. That would make a .vx add wait for an unrelated producer - and the wait
          // would be a false one, because the lane never reads that register.
          if (ent[j].writes_vreg && !chainable[j] &&
              sxrv_pkg::sxrv_uses_vrf_sources(ent[i].op) &&
              (prg_overlaps(ent[j].pr_dst_g, ent[i].pr_src2_g) ||
               (sxrv_int_pkg::sxrv_src1_is_vreg(ent[i].instr) &&
                prg_overlaps(ent[j].pr_dst_g, ent[i].pr_src1_g))))
            cand[i] = 1'b0;
          // A read-modify-write operation also consumes the register vd names, so it
          // depends on the producer of the *old* mapping. Renaming removed the WAR hazard
          // on vd; it did not remove this RAW, and leaving it out lets an FMA dispatch
          // while the load that fills its accumulator is still in flight.
          if (ent[j].writes_vreg && ent[i].reads_vd && !chainable[j] &&
              prg_overlaps(ent[j].pr_dst_g, ent[i].pr_old_g))
            cand[i] = 1'b0;
          // A masked operation reads v0, which is architectural register 0 - so the dependency is
          // against any older writer of v0, whatever the operation's own registers are.
          if (ent[i].uses_mask && ent[j].writes_vreg && (ent[j].vd_arch == '0))
            cand[i] = 1'b0;
          if (sxrv_pkg::sxrv_is_mem(ent[i].op) && sxrv_pkg::sxrv_is_mem(ent[j].op) &&
              !dispatched[j])
            cand[i] = 1'b0;
          // Matrix accumulator operations share one execution context and one architectural
          // accumulator pool. Keep a younger one behind every older matrix operation until that
          // operation has completed, independent of which units the two use.
          if (sxrv_pkg::sxrv_is_acc(ent[i].op) && sxrv_pkg::sxrv_is_acc(ent[j].op) &&
              !completed[j])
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
    // No dispatch in a kill/flush cycle.  A speculative entry (or the head
    // itself on a scalar trap) must not start in the same cycle the queue is
    // emptied; in particular HBLSU's accept+flush path is only a safety net,
    // not a normal handshake, and the queue's own contract is that a flushed
    // entry never reaches a unit.
    assign disp_valid_o[p] = sel_valid[p] && !flush_i;
    assign disp_fire_o[p]  = sel_valid[p] && disp_ready_i[p] && !flush_i;

    always_comb begin
      disp_req_o[p]               = '0;
      disp_req_o[p].idx           = IDX_W'(sel_idx[p]);
      disp_req_o[p].instr         = ent[sel_idx[p]].instr;
      // A stream vmmacc carries a logical group tag instead of a physical panel id; the group
      // manager's expected consume_seq selects the panel, so present that panel to the MXU in
      // the existing explicit-panel instruction bit.
      if (ent[sel_idx[p]].valid && is_mx_vmmacc[sel_idx[p]])
        disp_req_o[p].instr[20]   = mx_panel_c[sel_idx[p]];
      disp_req_o[p].fu            = ent[sel_idx[p]].fu;
      disp_req_o[p].op            = ent[sel_idx[p]].op;
      disp_req_o[p].id            = ent[sel_idx[p]].id;
      disp_req_o[p].vd_arch       = ent[sel_idx[p]].vd_arch;
      disp_req_o[p].vs1_arch      = ent[sel_idx[p]].vs1_arch;
      disp_req_o[p].vs2_arch      = ent[sel_idx[p]].vs2_arch;
      disp_req_o[p].pr_dst_g      = ent[sel_idx[p]].pr_dst_g;
      disp_req_o[p].pr_old_g      = ent[sel_idx[p]].pr_old_g;
      disp_req_o[p].pr_src1_g     = ent[sel_idx[p]].pr_src1_g;
      disp_req_o[p].pr_src1       = ent[sel_idx[p]].pr_src1;
      disp_req_o[p].pr_src2_g     = ent[sel_idx[p]].pr_src2_g;
      disp_req_o[p].dst_pair      = ent[sel_idx[p]].dst_pair;
      disp_req_o[p].src2_pair     = ent[sel_idx[p]].src2_pair;
      disp_req_o[p].pr_mask       = ent[sel_idx[p]].pr_mask;
      disp_req_o[p].uses_mask     = ent[sel_idx[p]].uses_mask;
      disp_req_o[p].rs1           = ent[sel_idx[p]].rs1;
      disp_req_o[p].rs2           = ent[sel_idx[p]].rs2;
      disp_req_o[p].vl            = ent[sel_idx[p]].vl;
      disp_req_o[p].vtype         = ent[sel_idx[p]].vtype;
      disp_req_o[p].vstart        = ent[sel_idx[p]].vstart;
      disp_req_o[p].wb            = ent[sel_idx[p]].wb;
      disp_req_o[p].rd            = ent[sel_idx[p]].rd;
      disp_req_o[p].xid           = ent[sel_idx[p]].xid;
      disp_req_o[p].writes_vreg   = ent[sel_idx[p]].writes_vreg;
    end
  end

  assign dual_dispatch_o = disp_fire_o[0] && disp_fire_o[1];

`ifdef SXRV_TRACE
  // Dispatch trace, compiled in only with -DSXRV_TRACE. A hanging or misordered vector
  // operation is almost always a pointer question - which physical register was read and
  // which was written - and printing the six pointers beats inferring them from data.
  always_ff @(posedge clk_i) begin
    for (int unsigned p = 0; p < PORTS; p++) begin
      if (disp_fire_o[p])
        $display("TRACE %0t disp p%0d op=%0d dst=%0d s1=%0d s2=%0d acc=%0d vl=%0d",
                 $time, p, disp_req_o[p].op, disp_req_o[p].pr_dst_g.r[0], disp_req_o[p].pr_src1,
                 disp_req_o[p].pr_src2_g.r[0], disp_req_o[p].pr_old_g.r[0], disp_req_o[p].vl);
    end
    if (retire_valid_o && retire_ack_i)
      $display("TRACE %0t ret  op=%0d dst=%0d acc=%0d fault=%0b data=%h",
               $time, retire_entry_o.op, retire_entry_o.pr_dst_g.r[0], retire_entry_o.pr_old_g.r[0],
               retire_fault_o, retire_data_o);
  end
`endif

  // ---------------------------------------------------------------------------
  // Retire
  // ---------------------------------------------------------------------------
  assign retire_valid_o = (count != '0) && ent[head].valid && completed[head];
  assign retire_entry_o = ent[head];
  // The scalar result of a configuration instruction is the vl it computed, which travels in
  // the entry; a unit's writeback is the other source. Selecting on the entry means neither
  // path needs a field the other does not use.
  assign retire_data_o  = ent[head].is_vsetvl ? ent[head].vl : result_data[head];
  assign retire_fault_o   = result_fault[head] || ent[head].fault_imm;
  assign commit_valid_o   = (count != '0) && ent[head].valid && !completed[head] &&
                            sxrv_pkg::sxrv_needs_commit(ent[head].op);
  assign commit_idx_o     = head;
  assign commit_xid_o     = ent[head].xid;
  assign retire_flags_o   = result_flags[head];
  assign retire_vxsat_o   = result_vxsat[head];
  assign retire_tval_o  = result_tval[head];
  assign retire_cause_o = result_cause[head];
  assign retire_vstart_o = result_vstart[head];

  // ---------------------------------------------------------------------------
  // Sequential
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      head          <= '0;
      count         <= '0;
      // A constant reset value is required: an async reset that loads an expression
      // becomes an async-load flop ($aldff), which no open standard-cell library has,
      // and which yosys reports as an unmapped cell with unknown area. The transaction
      // counter is bumped on push, not on reset.
      xid_ctr       <= '0;
      for (int unsigned i = 0; i < DEPTH; i++) begin
        ent[i].valid   <= 1'b0;
        dispatched[i]  <= 1'b0;
        completed[i]   <= 1'b0;
        result_data[i]  <= '0;
        result_flags[i] <= '0;
        result_vxsat[i] <= 1'b0;
        result_fault[i] <= 1'b0;
        result_tval[i] <= '0;
        result_cause[i] <= 4'd0;
        result_vstart[i] <= '0;
      end
    end else if (flush_i) begin
      head          <= '0;
      count         <= '0;
      // The counter is deliberately *not* bumped here. It used to be, when the tag was narrow
      // enough to alias inside a test and a flush had to retire the namespace by force. With the
      // counter only ever moving forward, a flush needs no help: the entry it kills is gone, so a
      // late completion finds nothing to complete, and a slot reused afterwards carries a
      // different id, so a late completion finds the wrong id. Both rejections are the ones the
      // completion path already performs; a second mechanism for the same job is a second thing
      // to get wrong.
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
            (ent[done_i[f].idx].xid == done_i[f].xid)) begin
          completed[done_i[f].idx]    <= 1'b1;
          result_data[done_i[f].idx]  <= done_i[f].data;
          result_flags[done_i[f].idx] <= done_i[f].flags;
          result_vxsat[done_i[f].idx] <= done_i[f].vxsat;
          result_fault[done_i[f].idx] <= done_i[f].fault;
          result_tval[done_i[f].idx]  <= done_i[f].tval;
          result_cause[done_i[f].idx] <= done_i[f].cause;
          result_vstart[done_i[f].idx] <= done_i[f].vstart;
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
      end

      // Fence completion: the oldest entry, a fence, with every older entry retired. A vsetvl
      // completes the same way - it has no unit to report it - but it sets no barrier.
      if (ent[head].valid && (ent[head].is_fence || ent[head].is_vsetvl ||
                               (ent[head].op == sxrv_pkg::OP_VCSR)) && !completed[head])
        completed[head] <= 1'b1;
      // dma.wait(tag) is the third: it completes at the head, and only when the transfer it names
      // has finished or failed. Which of the two decides the trap, so the fault is latched into the
      // entry here rather than derived again at retirement - by then the bitmap may have moved.
      if (ent[head].valid && ent[head].is_dmawait && !completed[head] &&
          (dma_done_i[ent[head].dma_tag] || dma_fault_i[ent[head].dma_tag])) begin
        completed[head]    <= 1'b1;
        // The result register is per queue slot and is not cleared on push, so a wait that reuses
        // a slot which previously held a completed instruction must write its own zero status rather
        // than retire whatever stale value was left there.
        result_data[head]  <= '0;
        result_flags[head] <= '0;
        result_vxsat[head] <= 1'b0;
        result_vstart[head] <= '0;
        result_fault[head] <= dma_fault_i[ent[head].dma_tag];
        // 2 = illegal instruction (the descriptor was refused, so nothing was accessed), 7 = store
        // or AMO access fault (the bus refused a beat of a copy that had already written some of
        // its destination). A wait that succeeded reports status zero in its result register and
        // no cause.
        result_cause[head] <= dma_fault_i[ent[head].dma_tag]
                              ? (dma_kind_i[ent[head].dma_tag] ? 4'd7 : 4'd2) : 4'd0;
        // The tag is the only identifying information a wait has: it holds no address of its own.
        result_tval[head]  <= 64'(ent[head].dma_tag);
      end
      // Stream waits and precise stream-consumer faults complete at the head without dispatching
      // to a unit. The tval is the group tag for a wait and the instruction word for a consumer.
      if (ent[head].valid && ent[head].is_mxwait && !completed[head]) begin
        if (mxwait_head_complete) begin
          completed[head]     <= 1'b1;
          result_data[head]   <= '0;
          result_flags[head]  <= '0;
        result_vxsat[head]  <= 1'b0;
          result_vstart[head] <= '0;
          result_fault[head]  <= 1'b0;
          result_cause[head]  <= 4'd0;
          result_tval[head]   <= 64'(ent[head].dma_tag);
        end else if (mxwait_head_fault) begin
          completed[head]     <= 1'b1;
          result_data[head]   <= '0;
          result_flags[head]  <= '0;
        result_vxsat[head]  <= 1'b0;
          result_vstart[head] <= '0;
          result_fault[head]  <= 1'b1;
          result_cause[head]  <= mxwait_head_cause;
          result_tval[head]   <= 64'(ent[head].dma_tag);
        end
      end
      if (ent[head].valid && is_mx_vmmacc[head] && !completed[head] && mx_fault_c[head]) begin
        completed[head]     <= 1'b1;
        result_data[head]   <= '0;
        result_flags[head]  <= '0;
        result_vxsat[head]  <= 1'b0;
        result_vstart[head] <= '0;
        result_fault[head]  <= 1'b1;
        result_cause[head]  <= mx_cause_c[head];
        result_tval[head]   <= {32'h0, ent[head].instr};
      end
      if (ent[head].valid && ent[head].fault_imm && !completed[head]) completed[head] <= 1'b1;

      // Accept
      if (push_valid_i && push_ready_o) begin
        ent[push_idx]       <= push_entry_i;
        ent[push_idx].xid   <= xid_ctr;
        ent[push_idx].vl_key<= sxrv_pkg::sxrv_vl_key(push_entry_i.vl);
        // The per-slot result registers outlive the entry; clear every one of them when the
        // slot is reused so an instruction that never overwrites a field (fence, vsetvl, a
        // dtype wait with no flags/vstart) cannot inherit a previous occupant's values.
        result_data[push_idx]   <= '0;
        result_flags[push_idx]  <= '0;
        result_vxsat[push_idx]  <= 1'b0;
        result_fault[push_idx]  <= 1'b0;
        result_tval[push_idx]   <= '0;
        result_cause[push_idx]  <= 4'd0;
        result_vstart[push_idx] <= '0;
        xid_ctr             <= xid_ctr + 1'b1;
        dispatched[push_idx]<= 1'b0;
        completed[push_idx] <= 1'b0;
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
  // DMA completion acknowledge
  // ---------------------------------------------------------------------------
  // The acknowledge is the wait consuming its completion, and it is emitted only on the
  // retirement edge - not when the wait merely completes at the head. A squash between
  // completion and retirement must leave the DMA completion/fault bit set so a re-issued
  // wait can see it, and a tag cannot be reused before the retiring wait has consumed it.
  // The pulse is not gated by the entry's fault: a faulting wait consumes its fault bit at
  // retirement too, while the fault itself travels separately through the result/fault path.
  always_comb begin
    dma_ack_o    = '0;
    mxwait_ack_o = '0;
    if (!flush_i && retire_valid_o && retire_ack_i && ent[head].valid) begin
      if (ent[head].is_dmawait)
        dma_ack_o[ent[head].dma_tag] = 1'b1;
      if (ent[head].is_mxwait)
        mxwait_ack_o[ent[head].dma_tag] = 1'b1;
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
      // A slot is never handed to a new instruction while it still holds one. This is
      // push_idx itself, not a re-derivation: the first version wrote the index as
      // 4'(head) + 4'(count) reduced modulo 4'(DEPTH), and 4'(16) is zero, so the
      // assertion divided by zero and fired on the first legitimate wrap (head = 3,
      // count = 14, where slot 0 really is live). It reported a bug in the queue that
      // was in the check.
      if (push_valid_i && push_ready_o)
        assert (!ent[push_idx].valid)
          else $error("sxrv_viq: push into slot %0d, which is still valid", push_idx);
      for (int unsigned f = 0; f < sxrv_pkg::NUM_FU; f++) begin
        if (done_valid_i[f] && ent[done_i[f].idx].valid &&
            (ent[done_i[f].idx].xid == done_i[f].xid))
          assert (ent[done_i[f].idx].fu == sxrv_pkg::fu_e'(f))
            else $error("sxrv_viq: completion on wrong unit for slot %0d", done_i[f].idx);
      end
      // No two live entries share a transaction id - the exact condition under which a completion
      // can still be misattributed, and the property the old four-bit tag could not hold. The units
      // latch (idx, xid) and the queue matches on both, so distinct ids among live entries are what
      // make "this completion belongs to the instruction that issued it" true by construction. It
      // costs 240 comparisons in simulation only, and it is the check that would have caught the
      // 2026-12 aliasing the first time it happened rather than in a wedged trace.
      begin : xid_unique
        for (int unsigned a = 0; a < DEPTH; a++) begin
          for (int unsigned b = 0; b < DEPTH; b++) begin
            if ((a != b) && ent[a].valid && ent[b].valid)
              assert (ent[a].xid != ent[b].xid)
                else $error("sxrv_viq: slots %0d and %0d share transaction id %0h",
                            a, b, ent[a].xid);
          end
        end
      end
      // The barrier must name a live fence, and no live fence may sit ahead of it. The
      // single latched barrier these checks replace could hold a stale sequence number
      // while a second fence sat in the queue waiting to be recognised.
      if (barrier_valid)
        assert (ent[barrier_idx].valid && ent[barrier_idx].is_fence)
          else $error("sxrv_viq: barrier points at slot %0d, which is not a live fence",
                      barrier_idx);
      for (int unsigned i = 0; i < DEPTH; i++) begin
        if (ent[i].valid && ent[i].is_fence && (age[i] < count))
          assert (barrier_valid && (barrier_age <= age[i]))
            else $error("sxrv_viq: fence in slot %0d is not covered by the barrier", i);
      end
      // Nothing younger than the barrier is dispatched. This is the property
      // `vadd, fence.v, vadd, fence.v, vadd` violated: the second fence was never
      // recorded, so what sat behind it dispatched the cycle the first one retired.
      for (int unsigned p = 0; p < PORTS; p++) begin
        if (disp_fire_o[p])
          assert (!(barrier_valid && (age[sel_idx[p]] > barrier_age)))
            else $error("sxrv_viq: slot %0d dispatched past a live fence", sel_idx[p]);
      end
      // A store or a DMA launch is only dispatched when it is the head, because its unit will not
      // take it until the commit grant names the head entry. The candidate filter above enforces
      // the rule; this checks the rule that actually fired.
      for (int unsigned p = 0; p < PORTS; p++) begin
        if (disp_fire_o[p] &&
            (sxrv_pkg::sxrv_is_store(ent[sel_idx[p]].op) ||
             sxrv_pkg::sxrv_launches_dma(ent[sel_idx[p]].op)))
          assert (age[sel_idx[p]] == '0)
            else $error("sxrv_viq: irreversible slot %0d dispatched at age %0d, not at the head",
                        sel_idx[p], age[sel_idx[p]]);
      end
    end
  end
  // synopsys translate_on

`ifdef SXRV_VIQ_STATS
  // The number that decides XID_W: how far the transaction counter travels while one operation is
  // live. The id space has to be wider than this by a margin worth stating, and the only honest way
  // to state it is to measure the distribution rather than reason about a strip length. Compile with
  // -DSXRV_VIQ_STATS to get the maximum over the whole run printed at $finish.
  int unsigned stat_max_live_pushes = 0;
  int unsigned stat_max_occupancy   = 0;
  int unsigned stat_d;

  always_ff @(posedge clk_i) begin
    if (rst_ni) begin
      if (int'(count) > int'(stat_max_occupancy)) stat_max_occupancy <= int'(count);
      for (int unsigned i = 0; i < DEPTH; i++) begin
        if (ent[i].valid) begin
          stat_d = (int'(xid_ctr) - int'(ent[i].xid)) % (1 << sxrv_pkg::XID_W);
          if (stat_d > stat_max_live_pushes) stat_max_live_pushes <= stat_d;
        end
      end
    end
  end

  final begin
    $display("STAT viq id_space=%0d max_pushes_while_live=%0d max_occupancy=%0d",
             (1 << sxrv_pkg::XID_W), stat_max_live_pushes, stat_max_occupancy);
  end
`endif

endmodule

`endif
