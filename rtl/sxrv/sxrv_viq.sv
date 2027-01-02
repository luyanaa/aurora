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
    parameter int unsigned PORTS = sxrv_pkg::DISP_PORTS,
    // Physical registers tracked by the dependency bitmaps. 64 is the Phase-1
    // rename width (sxrv_pkg::VRF_PHYS_SIM); the die parameters raise it with the RAT.
    parameter int unsigned PHYS  = sxrv_pkg::VRF_PHYS_SIM,
    // Selection pipelining: entries are grouped into blocks of GROUP entries, each block
    // computes its local oldest ready entry, and a global select picks the dispatch winners.
    parameter int unsigned GROUP = 4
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
    output logic                    vcsr_pending_o,
    // Attribution: cycles with at least one live, undispatched entry blocked by a RAW
    // wait-bitmap dependency.
    output logic [31:0]             perf_raw_stall_o
);

  localparam int unsigned IDX_W = $clog2(DEPTH);
  localparam int unsigned CNT_W = $clog2(DEPTH + 1);
  localparam int unsigned NGRP  = (DEPTH + GROUP - 1) / GROUP;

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
  localparam int unsigned PW_BM = (PHYS > 1) ? $clog2(PHYS) : 1;
  // Physical-register dependency bitmaps (reports/21 milestone-4 PPA work).
  // A group's up-to-eight members become one PHYS-bit bitmap; a consumer's
  // pending dependency is captured once at push as wait_bm_q from the older live
  // producers, then cleared when its producer completes or when a dispatchable
  // chainable producer hands ownership to the per-element groupscore frontier.
  // This replaces the O(DEPTH^2) 64-comparison group scan with a single bitmap
  // test per consumer and per-cycle wake bitmaps.
  function automatic logic [PHYS-1:0] grp_bm(input sxrv_pkg::pr_group_t g);
    logic [PHYS-1:0] bm;
    begin
      bm = '0;
      for (int unsigned i = 0; i < 8; i++)
        if ((i < int'(g.n)) && (int'(g.r[i]) < int'(PHYS)))
          bm[PW_BM'(g.r[i])] = 1'b1;
      return bm;
    end
  endfunction

  // Rotate the live queue-window mask into age order and select its first set
  // bit.  Ages are unique inside [head, head+count), so this fixed-priority
  // encode is bit-identical to the former serial `if (age[i] < best)` scans,
  // while synthesis sees a log-depth priority encoder rather than DEPTH chained
  // compare/select stages.
  function automatic logic [DEPTH-1:0] rot_mask(input logic [DEPTH-1:0] m,
                                                input logic [IDX_W-1:0] h);
    logic [DEPTH-1:0] r;
    begin
      for (int unsigned k = 0; k < DEPTH; k++)
        r[k] = m[(int'(h) + k) % DEPTH];
      return r;
    end
  endfunction
  // First set bit of a mask, one-hot.  The prefix "is any earlier bit set" is a
  // doubling OR chain rather than a running `seen` accumulator: the accumulator
  // form is DEPTH dependent levels, the doubling form is log2(DEPTH).
  function automatic logic [DEPTH-1:0] first1(input logic [DEPTH-1:0] m);
    logic [DEPTH-1:0] st [$clog2(DEPTH)+1];
    logic [DEPTH-1:0] pre;
    begin
      st[0] = m;
      for (int unsigned s = 0; s < $clog2(DEPTH); s++) begin
        st[s+1] = st[s];
        for (int unsigned k = 0; k < DEPTH; k++)
          if (k >= (1 << s))
            st[s+1][k] = st[s][k] | st[s][k - (1 << s)];
      end
      pre = '0;
      for (int unsigned k = 1; k < DEPTH; k++)
        pre[k] = st[$clog2(DEPTH)][k-1];
      first1 = m & ~pre;
    end
  endfunction
  // Encode a one-hot DEPTH mask as an index.  Written as bitwise OR-reductions
  // rather than a procedural conditional loop so synthesis does not serialize
  // the encoder into DEPTH dependent muxes.
  function automatic logic [IDX_W-1:0] enc1hot(input logic [DEPTH-1:0] m);
    logic [IDX_W-1:0] r;
    begin
      r = '0;
      for (int unsigned b = 0; b < IDX_W; b++) begin
        logic [DEPTH-1:0] bits;
        for (int unsigned k = 0; k < DEPTH; k++)
          bits[k] = m[k] && (((k >> b) & 1) != 0);
        r[b] = |bits;
      end
      return r;
    end
  endfunction
  logic [DEPTH-1:0][PHYS-1:0] dst_bm_q;
  logic [DEPTH-1:0][PHYS-1:0] wait_bm_q;
  logic [DEPTH-1:0]            slot_disp_now;
  logic [DEPTH-1:0]            entry_widen_c;
  logic [DEPTH-1:0][DEPTH-1:0] pair_chain_c;
  logic [DEPTH-1:0]            completed_now_c;
  logic                        raw_block_any_c;
  logic [31:0]                 raw_stall_q;
  logic [PHYS-1:0]             completed_bm_c;
  logic [DEPTH-1:0][PHYS-1:0]  wake_chain_c;
  logic [PHYS-1:0]             push_src_bm, push_dst_bm, push_wait_bm;
  logic [CNT_W-1:0]     age [DEPTH];
  logic [DEPTH-1:0]     elig_c;
  logic [DEPTH-1:0][PHYS-1:0] wait_next_c;
  logic [DEPTH-1:0]     ready_q;
  logic                 d0_valid_q [PORTS];
  logic [IDX_W-1:0]     d0_idx_q [PORTS];
  sxrv_pkg::disp_req_t  d0_req_q [PORTS];
  // S0 stage register: per-group local oldest winners (port-0 candidate and the
  // different-function-unit second candidate) captured between S0 and S1.
  logic                 s0_valid_q [NGRP];
  logic [IDX_W-1:0]     s0_idx_q [NGRP];
  logic                 s0_1_valid_q [NGRP];
  logic [IDX_W-1:0]     s0_1_idx_q [NGRP];
  // S0 also captures the candidate ages and WAR flags. Relative age order of live entries is
  // invariant as the head retires, and WAR only clears, so S1 can compare with these registered
  // values instead of rebuilding an age-ordered scan from the current head.
  logic [CNT_W-1:0]     s0_age_q [NGRP];
  logic [CNT_W-1:0]     s0_1_age_q [NGRP];
  logic                 s0_war_q [NGRP];
  logic                 s0_1_war_q [NGRP];
  // S1's view of the registered S0 candidates after re-checking that each is still live.
  logic                 s0p_valid_c [NGRP];
  logic [IDX_W-1:0]     s0p_idx_c [NGRP];
  logic [CNT_W-1:0]     s0p_age_c [NGRP];
  logic                 s0s_valid_c [NGRP];
  logic [IDX_W-1:0]     s0s_idx_c [NGRP];
  logic [CNT_W-1:0]     s0s_age_c [NGRP];
  logic                 is_mx_start [DEPTH];
  logic                 is_mx_vmmacc [DEPTH];
  logic                 is_mx_wait [DEPTH];
  logic                 mx_older_start [DEPTH];
  logic                 mx_fault_c [DEPTH];
  logic                 mx_hold_c [DEPTH];
  logic                 mx_ready_c [DEPTH];
  logic                 mx_panel_c [DEPTH];
  logic [3:0]           mx_cause_c [DEPTH];
  logic                 mxwait_head_complete, mxwait_head_fault;
  logic [3:0]           mxwait_head_cause;
  logic                 grp_valid_c [NGRP];
  logic [IDX_W-1:0]     grp_idx_c [NGRP];
  logic [CNT_W-1:0]     grp_age_c [NGRP];
  logic                 grp1_valid_c [NGRP];
  logic [IDX_W-1:0]     grp1_idx_c [NGRP];
  logic [CNT_W-1:0]     grp1_age_c [NGRP];
  logic                 sel_new_valid [PORTS];
  logic [IDX_W-1:0]     sel_new_idx [PORTS];
  sxrv_pkg::disp_req_t  sel_new_req [PORTS];
  logic                 d0_cancel_c [PORTS];
  logic                 d0_held_c [PORTS];
  logic                 d0_can_c [PORTS];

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
  // age[i] is the slot's distance from the head: (i - head) mod DEPTH.  Written
  // as a barrel rotation of a constant index vector rather than a per-slot
  // subtraction, because the subtractors were the first DEPTH levels of every
  // path out of `head`.
  logic [DEPTH*CNT_W-1:0] age_vec;
  always_comb begin
    for (int unsigned i = 0; i < DEPTH; i++)
      age_vec[i*CNT_W +: CNT_W] = CNT_W'(i);
    age_vec = (age_vec << (head * CNT_W)) |
              (age_vec >> ((DEPTH - int'(head)) * CNT_W));
    for (int unsigned i = 0; i < DEPTH; i++)
      age[i] = age_vec[i*CNT_W +: CNT_W];
  end

  // ---------------------------------------------------------------------------
  // Dependency bitmaps and dispatch wakeup
  // ---------------------------------------------------------------------------
  // A producer's destination bitmap is captured with its entry; the consumer's
  // wait bitmap is the subset of its source physical registers that belong to
  // older, not-yet-complete producers, plus the conservative architectural-v0
  // dependency of masked operations.  A producer that has dispatched may hand a
  // consumer to the per-element groupscore frontier when the pair satisfies the
  // existing same-vl/no-mask/no-widening chainability contract.
  always_comb begin
    for (int unsigned i = 0; i < DEPTH; i++) begin
      entry_widen_c[i] = sxrv_pkg::sxrv_is_widening(ent[i].instr);
      slot_disp_now[i] = dispatched[i];
      completed_now_c[i] = completed[i];
    end
    // Completion is visible to the wakeup bitmap in the cycle it arrives.  Without
    // this forward the registered wait bitmap added one full cycle to every RAW
    // release compared with the dynamic scan it replaces: completion at t would
    // only make the consumer eligible at t+2 instead of t+1.
    for (int unsigned f = 0; f < sxrv_pkg::NUM_FU; f++) begin
      if (done_valid_i[f] && ent[done_i[f].idx].valid &&
          (ent[done_i[f].idx].xid == done_i[f].xid))
        completed_now_c[done_i[f].idx] = 1'b1;
    end
    for (int unsigned p = 0; p < PORTS; p++)
      if (disp_fire_o[p]) slot_disp_now[d0_idx_q[p]] = 1'b1;

    for (int unsigned i = 0; i < DEPTH; i++) begin
      for (int unsigned j = 0; j < DEPTH; j++) begin
        pair_chain_c[i][j] = (i != j) && ent[i].valid && ent[j].valid &&
                             !completed_now_c[j] && (age[j] < age[i]) &&
                             slot_disp_now[j] &&
                             (ent[j].vl_key == ent[i].vl_key) &&
                             !ent[j].uses_mask && !ent[i].uses_mask &&
                             !ent[j].fault_imm &&
                             (ent[i].fu != sxrv_pkg::FU_HOLSU) &&
                             !entry_widen_c[i] && !entry_widen_c[j];
      end
    end

    completed_bm_c = '0;
    for (int unsigned j = 0; j < DEPTH; j++)
      if (ent[j].valid && completed_now_c[j])
        completed_bm_c = completed_bm_c | dst_bm_q[j];

    for (int unsigned i = 0; i < DEPTH; i++) begin
      wake_chain_c[i] = '0;
      for (int unsigned j = 0; j < DEPTH; j++)
        if (pair_chain_c[i][j])
          wake_chain_c[i] = wake_chain_c[i] | dst_bm_q[j];
    end
  end

  // The dependency bitmap update is the W0 stage: completion and chain wakeups are
  // applied to the registered wait bitmaps in the same edge that registers W1 ready.
  always_comb begin
    for (int unsigned i = 0; i < DEPTH; i++)
      wait_next_c[i] = wait_bm_q[i] & ~(completed_bm_c | wake_chain_c[i]);
  end

  // Capture for the entry being pushed.  Only producers already in the queue
  // (all older than the new entry) can create a wait; completed or retiring
  // entries are excluded because their values are already available/architectural.
  always_comb begin
    logic [PHYS-1:0] src_bm;
    src_bm = '0;
    if (sxrv_pkg::sxrv_uses_vrf_sources(push_entry_i.op)) begin
      src_bm = grp_bm(push_entry_i.pr_src2_g);
      if (sxrv_int_pkg::sxrv_src1_is_vreg(push_entry_i.instr))
        src_bm = src_bm | grp_bm(push_entry_i.pr_src1_g);
    end
    if (push_entry_i.reads_vd)
      src_bm = src_bm | grp_bm(push_entry_i.pr_old_g);
    push_src_bm  = src_bm;
    push_dst_bm  = push_entry_i.writes_vreg ? grp_bm(push_entry_i.pr_dst_g) : '0;
    push_wait_bm = '0;
    for (int unsigned j = 0; j < DEPTH; j++) begin
      logic retiring_now, chain_push, mask_block, raw_hit;
      retiring_now = retire_valid_o && retire_ack_i && (IDX_W'(j) == head);
      chain_push = slot_disp_now[j] &&
                   (ent[j].vl_key == sxrv_pkg::sxrv_vl_key(push_entry_i.vl)) &&
                   !ent[j].uses_mask && !push_entry_i.uses_mask &&
                   !ent[j].fault_imm &&
                   (push_entry_i.fu != sxrv_pkg::FU_HOLSU) &&
                   !sxrv_pkg::sxrv_is_widening(push_entry_i.instr) &&
                   !entry_widen_c[j];
      raw_hit  = ((dst_bm_q[j] & src_bm) != '0);
      mask_block = push_entry_i.uses_mask && ent[j].writes_vreg &&
                   (ent[j].vd_arch == '0);
      if (ent[j].valid && !completed_now_c[j] && ent[j].writes_vreg &&
          !retiring_now && !chain_push && (raw_hit || mask_block))
        push_wait_bm = push_wait_bm | dst_bm_q[j];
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
  logic [DEPTH-1:0] fence_mask, fence_rot, fence_first;
  logic [IDX_W-1:0] fence_rot_idx;
  always_comb begin
    for (int unsigned i = 0; i < DEPTH; i++)
      fence_mask[i] = ent[i].valid && ent[i].is_fence && (age[i] < count);
    fence_rot   = rot_mask(fence_mask, head);
    fence_first = first1(fence_rot);
    fence_rot_idx = enc1hot(fence_first);
    barrier_valid = |fence_first;
    barrier_idx   = IDX_W'((int'(head) + int'(fence_rot_idx)) % DEPTH);
    barrier_age   = CNT_W'(fence_rot_idx);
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
      mx_ready_c[i] = 1'b0;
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
          mx_ready_c[i] = 1'b1;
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
  // W0/W1 eligibility: apply the dependency bitmap and register per-entry ready
  // ---------------------------------------------------------------------------
  // Eligibility is evaluated against the *next* wait bitmap so that a completion or chain
  // wakeup registered at the same edge as `ready_q` is visible in S0 the following cycle.
  // The registered `ready_q` bitmap is the W1 stage boundary; S0/S1 only look at that bitmap
  // plus the live-entry mask, which keeps the O(DEPTH^2) ordering scans out of the select path.
  always_comb begin
    for (int unsigned i = 0; i < DEPTH; i++) begin
      elig_c[i] = ent[i].valid && !dispatched[i] && !completed[i] && (age[i] < count);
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
          ent[i].is_mxwait || (ent[i].op == sxrv_pkg::OP_VCSR)) elig_c[i] = 1'b0;
      if (ent[i].fault_imm) elig_c[i] = 1'b0;
      // A stream consumer neither jumps the stream sequence nor enters the MXU while its logical
      // A/B pair is still being produced; a stream fault completes at the head as a precise fault.
      if (is_mx_vmmacc[i] && !mx_ready_c[i]) elig_c[i] = 1'b0;
      // Barrier: younger entries wait for the oldest live fence. Ages are unique within
      // the window [head, head+count), so this compares exactly - no wrap, no window
      // argument, and every fence in the queue is represented, not just the first.
      if (elig_c[i] && barrier_valid && (age[i] > barrier_age)) elig_c[i] = 1'b0;
      // A store, or a DMA launch, is dispatched only when it is the head of the queue.
      // The reasoning is in reports/15 sections 15.44.1, 15.46 and 15.47: the unit holds the
      // request until the commit grant names the head, so offering it earlier wedges both ports.
      if (elig_c[i] && (sxrv_pkg::sxrv_is_store(ent[i].op) ||
                        sxrv_pkg::sxrv_launches_dma(ent[i].op)) && (age[i] != '0)) elig_c[i] = 1'b0;
      // RAW dependencies are held in the captured physical-register wait bitmap.
      if (elig_c[i] && (|wait_next_c[i])) elig_c[i] = 1'b0;
      begin : order_blocks
        logic mem_block, acc_block;
        mem_block = 1'b0;
        acc_block = 1'b0;
        for (int unsigned j = 0; j < DEPTH; j++) begin
          logic older_live;
          older_live = (i != j) && ent[j].valid && !completed[j] &&
                       (age[j] < age[i]) && (age[i] < count);
          mem_block = mem_block ||
                      (older_live && sxrv_pkg::sxrv_is_mem(ent[i].op) &&
                       sxrv_pkg::sxrv_is_mem(ent[j].op) && !dispatched[j]);
          // Matrix accumulator operations share one execution context and one architectural
          // accumulator pool. Keep a younger one behind every older matrix operation until that
          // operation has completed, independent of which units the two use.
          acc_block = acc_block ||
                      (older_live && sxrv_pkg::sxrv_is_acc(ent[i].op) &&
                       sxrv_pkg::sxrv_is_acc(ent[j].op) && !completed[j]);
        end
        if (mem_block || acc_block) elig_c[i] = 1'b0;
      end
    end
  end

  // RAW attribution: any live entry that has not yet dispatched and still carries a
  // wait-bitmap dependency is waiting on an older producer. One cycle is counted once
  // even when several entries wait.
  always_comb begin
    raw_block_any_c = 1'b0;
    for (int unsigned i = 0; i < DEPTH; i++)
      if (ent[i].valid && !completed[i] && !dispatched[i] && (|wait_bm_q[i]))
        raw_block_any_c = 1'b1;
  end
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) raw_stall_q <= '0;
    else if (!flush_i && raw_block_any_c) raw_stall_q <= raw_stall_q + 32'd1;
  end
  assign perf_raw_stall_o = raw_stall_q;

  // ---------------------------------------------------------------------------
  // W1/selection pipeline: S0 local oldest per group, S1 global select, D0 register
  // ---------------------------------------------------------------------------
  // The queue is split into NGRP groups of GROUP entries. S0 picks the oldest ready entry in
  // each group from the registered W1 ready bitmap; S1 then picks port 0 (oldest group winner)
  // and port 1 (oldest in a different function unit) from those group winners. The winning
  // requests are held in the D0 dispatch registers, so the dispatch outputs and the request
  // fields come from registers rather than the live queue state.
  logic [DEPTH-1:0] d0_reserved_c;
  logic [DEPTH-1:0] war_block_c;
  always_comb begin
    for (int unsigned i = 0; i < DEPTH; i++) begin
      d0_reserved_c[i] = 1'b0;
      for (int unsigned p = 0; p < PORTS; p++)
        if (d0_valid_q[p] && (int'(d0_idx_q[p]) == int'(i))) d0_reserved_c[i] = 1'b1;
      war_block_c[i] = 1'b0;
      for (int unsigned j = 0; j < DEPTH; j++) begin
        logic war_term;
        war_term = ent[j].valid && !completed[j] && (age[j] < age[i]) &&
                   (ent[j].vd_arch == ent[i].vd_arch) && sxrv_pkg::sxrv_is_mem(ent[j].op);
        war_block_c[i] = war_block_c[i] || war_term;
      end
    end
  end

  // S0: each group of GROUP entries computes the local oldest ready entry for port 0
  // (`grp_*`) and the local oldest ready entry in a different function unit for port 1
  // (`grp1_*`). Keeping the second local winner is what lets two ready operations that happen
  // to sit in the same slot group still dispatch on both ports in one cycle. The results are
  // registered in `s0_*_q`; S1 reads that register, so S0 and S1 are separate stages. S0 only
  // excludes entries already reserved by registered D0 state; a candidate selected into D0 at
  // the same edge is revalidated and replaced by the second winner (or dropped) in S1 next cycle.
  always_comb begin
    for (int unsigned g = 0; g < NGRP; g++) begin
      logic             found0, found1;
      logic [CNT_W-1:0] best_age0, best_age1;
      logic [IDX_W-1:0] best_idx0, best_idx1;
      found0    = 1'b0;
      best_age0 = '1;
      best_idx0 = '0;
      for (int unsigned k = 0; k < GROUP; k++) begin
        int unsigned ii;
        logic sel_ok;
        ii = g * GROUP + k;
        sel_ok = 1'b0;
        if (ii < DEPTH) begin
          sel_ok = ready_q[ii] && ent[ii].valid && !dispatched[ii] && !completed[ii] &&
                   (age[ii] < count) && !d0_reserved_c[ii];
        end
        if (sel_ok && (!found0 || (age[ii] < best_age0))) begin
          found0    = 1'b1;
          best_age0 = age[ii];
          best_idx0 = IDX_W'(ii);
        end
      end
      found1    = 1'b0;
      best_age1 = '1;
      best_idx1 = '0;
      for (int unsigned k = 0; k < GROUP; k++) begin
        int unsigned ii;
        logic sel_ok;
        ii = g * GROUP + k;
        sel_ok = 1'b0;
        if (ii < DEPTH) begin
          sel_ok = ready_q[ii] && ent[ii].valid && !dispatched[ii] && !completed[ii] &&
                   (age[ii] < count) && !d0_reserved_c[ii] &&
                   found0 && (ent[ii].fu != ent[best_idx0].fu);
        end
        if (sel_ok && (!found1 || (age[ii] < best_age1))) begin
          found1    = 1'b1;
          best_age1 = age[ii];
          best_idx1 = IDX_W'(ii);
        end
      end
      grp_valid_c[g]  = found0;
      grp_idx_c[g]    = best_idx0;
      grp_age_c[g]    = best_age0;
      grp1_valid_c[g] = found1;
      grp1_idx_c[g]   = best_idx1;
      grp1_age_c[g]   = best_age1;
    end
  end

  // D0 validity and cancel. Kept separate from the held/can terms so the cancel bit does not
  // appear to feed back through `disp_fire_o` into its own combinational block.
  always_comb begin
    for (int unsigned p = 0; p < PORTS; p++) begin
      d0_cancel_c[p] = 1'b0;
      if (d0_valid_q[p]) begin
        d0_cancel_c[p] = !ent[d0_idx_q[p]].valid || completed[d0_idx_q[p]] ||
                         dispatched[d0_idx_q[p]] ||
                         (is_mx_vmmacc[d0_idx_q[p]] && !mx_ready_c[d0_idx_q[p]]);
      end
    end
  end
  always_comb begin
    for (int unsigned p = 0; p < PORTS; p++) begin
      d0_held_c[p] = d0_valid_q[p] && !disp_fire_o[p] && !d0_cancel_c[p];
      d0_can_c[p]  = !d0_valid_q[p] || disp_fire_o[p] || d0_cancel_c[p];
    end
  end

  // Re-validate the registered S0 candidates in the S1 cycle. Between the S0 capture and
  // this cycle an entry can have been dispatched, completed, flushed or already sit in D0;
  // only entries still live and not reserved by D0 are offered to global selection.
  always_comb begin
    for (int unsigned g = 0; g < NGRP; g++) begin
      s0p_valid_c[g] = 1'b0;
      s0p_idx_c[g]   = s0_idx_q[g];
      s0p_age_c[g]   = s0_age_q[g];
      if (s0_valid_q[g] && ready_q[s0_idx_q[g]] && ent[s0_idx_q[g]].valid &&
          !dispatched[s0_idx_q[g]] && !completed[s0_idx_q[g]] &&
          !d0_reserved_c[s0_idx_q[g]])
        s0p_valid_c[g] = 1'b1;
      s0s_valid_c[g] = 1'b0;
      s0s_idx_c[g]   = s0_1_idx_q[g];
      s0s_age_c[g]   = s0_1_age_q[g];
      if (s0_1_valid_q[g] && ready_q[s0_1_idx_q[g]] && ent[s0_1_idx_q[g]].valid &&
          !dispatched[s0_1_idx_q[g]] && !completed[s0_1_idx_q[g]] &&
          !d0_reserved_c[s0_1_idx_q[g]])
        s0s_valid_c[g] = 1'b1;
    end
  end

  // S1: global select from the registered per-group local winners into the D0 dispatch
  // registers. For a group whose oldest entry is in the excluded function unit (the other port
  // or a held request), the group's second local winner is its candidate; otherwise the oldest
  // is. If the registered oldest was re-validated away, the second local winner stands in.
  always_comb begin
    logic port0_any;
    logic port0_any_n;
    sxrv_pkg::fu_e port0_fu;
    sxrv_pkg::fu_e port0_fu_n;
    logic             found0, found1;
    logic [CNT_W-1:0] best_age0, best_age1;
    logic [IDX_W-1:0] best_idx0, best_idx1;
    logic             cand_valid0, cand_valid1;
    logic [IDX_W-1:0] cand_idx0, cand_idx1;
    logic [CNT_W-1:0] cand_age0, cand_age1;
    logic             cand_war1;
    for (int unsigned p = 0; p < PORTS; p++) begin
      sel_new_valid[p] = 1'b0;
      sel_new_idx[p]   = '0;
    end
    port0_any   = d0_held_c[0];
    port0_any_n = port0_any;
    port0_fu    = d0_req_q[0].fu;
    port0_fu_n  = port0_fu;
    found0 = 1'b0; best_age0 = '1; best_idx0 = '0;
    found1 = 1'b0; best_age1 = '1; best_idx1 = '0;
    cand_valid0 = 1'b0; cand_idx0 = '0; cand_age0 = '0;
    cand_valid1 = 1'b0; cand_idx1 = '0; cand_age1 = '0; cand_war1 = 1'b0;

    // Port 0: oldest local winner, avoiding the function unit of a still-held port 1.
    if (d0_can_c[0]) begin
      found0 = 1'b0; best_age0 = '1; best_idx0 = '0;
      for (int unsigned g = 0; g < NGRP; g++) begin
        cand_valid0 = s0p_valid_c[g];
        cand_idx0   = s0p_idx_c[g];
        cand_age0   = s0p_age_c[g];
        if (cand_valid0 && d0_held_c[1] && (ent[cand_idx0].fu == d0_req_q[1].fu)) begin
          cand_valid0 = s0s_valid_c[g] && (ent[s0s_idx_c[g]].fu != d0_req_q[1].fu);
          cand_idx0   = s0s_idx_c[g];
          cand_age0   = s0s_age_c[g];
        end else if (!cand_valid0 && s0s_valid_c[g] &&
                     !(d0_held_c[1] && (ent[s0s_idx_c[g]].fu == d0_req_q[1].fu))) begin
          cand_valid0 = 1'b1;
          cand_idx0   = s0s_idx_c[g];
          cand_age0   = s0s_age_c[g];
        end
        if (cand_valid0 && (!found0 || (cand_age0 < best_age0))) begin
          found0    = 1'b1;
          best_age0 = cand_age0;
          best_idx0 = cand_idx0;
        end
      end
      sel_new_valid[0] = found0;
      sel_new_idx[0]   = best_idx0;
    end
    if (sel_new_valid[0]) begin
      port0_any_n = 1'b1;
      port0_fu_n  = ent[sel_new_idx[0]].fu;
    end

    // Port 1: oldest local winner in a different function unit than port 0, and not a
    // writeback WAR-blocked by an older memory consumer in the same dispatch window.
    if (d0_can_c[1]) begin
      found1 = 1'b0; best_age1 = '1; best_idx1 = '0;
      for (int unsigned g = 0; g < NGRP; g++) begin
        cand_valid1 = s0p_valid_c[g];
        cand_idx1   = s0p_idx_c[g];
        cand_age1   = s0p_age_c[g];
        cand_war1   = s0_war_q[g];
        if (cand_valid1 && port0_any_n && (ent[cand_idx1].fu == port0_fu_n)) begin
          cand_valid1 = s0s_valid_c[g] &&
                        !(port0_any_n && (ent[s0s_idx_c[g]].fu == port0_fu_n));
          cand_idx1   = s0s_idx_c[g];
          cand_age1   = s0s_age_c[g];
          cand_war1   = s0_1_war_q[g];
        end else if (!cand_valid1 && s0s_valid_c[g] &&
                     !(port0_any_n && (ent[s0s_idx_c[g]].fu == port0_fu_n))) begin
          cand_valid1 = 1'b1;
          cand_idx1   = s0s_idx_c[g];
          cand_age1   = s0s_age_c[g];
          cand_war1   = s0_1_war_q[g];
        end
        if (cand_valid1 && (d0_held_c[0] && (ent[cand_idx1].fu == d0_req_q[0].fu))) begin
          cand_valid1 = 1'b0;
        end
        if (cand_valid1 && sel_new_valid[0] && (cand_idx1 == sel_new_idx[0])) begin
          cand_valid1 = 1'b0;
        end
        if (cand_valid1 && port0_any_n && cand_war1) cand_valid1 = 1'b0;
        if (cand_valid1 && (!found1 || (cand_age1 < best_age1))) begin
          found1    = 1'b1;
          best_age1 = cand_age1;
          best_idx1 = cand_idx1;
        end
      end
      sel_new_valid[1] = found1;
      sel_new_idx[1]   = best_idx1;
    end
  end

  // Build the request register payload for the selected winners. A stream vmmacc carries a
  // logical group tag instead of a physical panel id; the group manager's expected consume_seq
  // selects the panel, so present that panel to the MXU in the existing explicit-panel bit.
  always_comb begin
    for (int unsigned p = 0; p < PORTS; p++) begin
      sel_new_req[p] = '0;
      if (sel_new_valid[p]) begin
        sel_new_req[p].idx         = IDX_W'(sel_new_idx[p]);
        sel_new_req[p].instr       = ent[sel_new_idx[p]].instr;
        if (ent[sel_new_idx[p]].valid && is_mx_vmmacc[sel_new_idx[p]])
          sel_new_req[p].instr[20] = mx_panel_c[sel_new_idx[p]];
        sel_new_req[p].fu          = ent[sel_new_idx[p]].fu;
        sel_new_req[p].op          = ent[sel_new_idx[p]].op;
        sel_new_req[p].id          = ent[sel_new_idx[p]].id;
        sel_new_req[p].vd_arch     = ent[sel_new_idx[p]].vd_arch;
        sel_new_req[p].vs1_arch    = ent[sel_new_idx[p]].vs1_arch;
        sel_new_req[p].vs2_arch    = ent[sel_new_idx[p]].vs2_arch;
        sel_new_req[p].pr_dst_g    = ent[sel_new_idx[p]].pr_dst_g;
        sel_new_req[p].pr_old_g    = ent[sel_new_idx[p]].pr_old_g;
        sel_new_req[p].pr_src1_g   = ent[sel_new_idx[p]].pr_src1_g;
        sel_new_req[p].pr_src1     = ent[sel_new_idx[p]].pr_src1;
        sel_new_req[p].pr_src2_g   = ent[sel_new_idx[p]].pr_src2_g;
        sel_new_req[p].dst_pair    = ent[sel_new_idx[p]].dst_pair;
        sel_new_req[p].src2_pair   = ent[sel_new_idx[p]].src2_pair;
        sel_new_req[p].pr_mask     = ent[sel_new_idx[p]].pr_mask;
        sel_new_req[p].uses_mask   = ent[sel_new_idx[p]].uses_mask;
        sel_new_req[p].rs1         = ent[sel_new_idx[p]].rs1;
        sel_new_req[p].rs2         = ent[sel_new_idx[p]].rs2;
        sel_new_req[p].vl          = ent[sel_new_idx[p]].vl;
        sel_new_req[p].vtype       = ent[sel_new_idx[p]].vtype;
        sel_new_req[p].vstart      = ent[sel_new_idx[p]].vstart;
        sel_new_req[p].wb          = ent[sel_new_idx[p]].wb;
        sel_new_req[p].rd          = ent[sel_new_idx[p]].rd;
        sel_new_req[p].xid         = ent[sel_new_idx[p]].xid;
        sel_new_req[p].writes_vreg = ent[sel_new_idx[p]].writes_vreg;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // D0 dispatch register outputs
  // ---------------------------------------------------------------------------
  for (genvar p = 0; p < PORTS; p++) begin : gen_disp
    // No dispatch in a kill/flush cycle. A speculative entry (or the head itself on a scalar
    // trap) must not start in the same cycle the queue is emptied.
    assign disp_valid_o[p] = d0_valid_q[p] && !d0_cancel_c[p] && !flush_i;
    assign disp_fire_o[p]  = disp_valid_o[p] && disp_ready_i[p];
    assign disp_req_o[p]   = d0_req_q[p];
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
      ready_q       <= '0;
      for (int unsigned p = 0; p < PORTS; p++) begin
        d0_valid_q[p] <= 1'b0;
        d0_idx_q[p]   <= '0;
        d0_req_q[p]   <= '0;
      end
      for (int unsigned g = 0; g < NGRP; g++) begin
        s0_valid_q[g]   <= 1'b0;
        s0_idx_q[g]     <= '0;
        s0_age_q[g]     <= '0;
        s0_war_q[g]     <= 1'b0;
        s0_1_valid_q[g] <= 1'b0;
        s0_1_idx_q[g]   <= '0;
        s0_1_age_q[g]   <= '0;
        s0_1_war_q[g]   <= 1'b0;
      end
      for (int unsigned i = 0; i < DEPTH; i++) begin
        ent[i].valid   <= 1'b0;
        dispatched[i]  <= 1'b0;
        completed[i]   <= 1'b0;
        dst_bm_q[i]    <= '0;
        wait_bm_q[i]   <= '0;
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
      ready_q       <= '0;
      for (int unsigned p = 0; p < PORTS; p++) begin
        d0_valid_q[p] <= 1'b0;
        d0_idx_q[p]   <= '0;
        d0_req_q[p]   <= '0;
      end
      for (int unsigned g = 0; g < NGRP; g++) begin
        s0_valid_q[g]   <= 1'b0;
        s0_idx_q[g]     <= '0;
        s0_age_q[g]     <= '0;
        s0_war_q[g]     <= 1'b0;
        s0_1_valid_q[g] <= 1'b0;
        s0_1_idx_q[g]   <= '0;
        s0_1_age_q[g]   <= '0;
        s0_1_war_q[g]   <= 1'b0;
      end
      for (int unsigned i = 0; i < DEPTH; i++) begin
        ent[i].valid  <= 1'b0;
        dispatched[i] <= 1'b0;
        completed[i]  <= 1'b0;
        dst_bm_q[i]   <= '0;
        wait_bm_q[i]  <= '0;
      end
    end else begin
      // Dependency-bitmap wakeup: completed producers (or producers whose
      // destination bits are cleared) release every consumer waiting on them;
      // a dispatched chainable producer releases only consumers that satisfy the
      // per-element chaining contract.
      for (int unsigned i = 0; i < DEPTH; i++) begin
        if (ent[i].valid)
          wait_bm_q[i] <= wait_next_c[i];
      end
      // W1 ready registration: eligibility computed from the next wait bitmap and the
      // current structural rules is captured once per edge into the per-entry ready bitmap.
      for (int unsigned i = 0; i < DEPTH; i++)
        ready_q[i] <= elig_c[i];
      // S0 local-winner registration: the group winners selected from the current ready_q
      // (already excluding entries entering D0 at this edge) become the S1 input.
      for (int unsigned g = 0; g < NGRP; g++) begin
        s0_valid_q[g]   <= grp_valid_c[g];
        s0_idx_q[g]     <= grp_idx_c[g];
        s0_age_q[g]     <= grp_age_c[g];
        s0_war_q[g]     <= war_block_c[grp_idx_c[g]];
        s0_1_valid_q[g] <= grp1_valid_c[g];
        s0_1_idx_q[g]   <= grp1_idx_c[g];
        s0_1_age_q[g]   <= grp1_age_c[g];
        s0_1_war_q[g]   <= war_block_c[grp1_idx_c[g]];
      end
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

      // Dispatch: mark the entry that fired on the D0 register and load the next selected
      // winner into any port whose D0 register is free after this edge.
      for (int unsigned p = 0; p < PORTS; p++) begin
        if (disp_fire_o[p]) dispatched[d0_idx_q[p]] <= 1'b1;
        if (!d0_held_c[p]) begin
          if (sel_new_valid[p]) begin
            d0_valid_q[p] <= 1'b1;
            d0_idx_q[p]   <= sel_new_idx[p];
            d0_req_q[p]   <= sel_new_req[p];
          end else begin
            d0_valid_q[p] <= 1'b0;
          end
        end
      end

      // Retire
      if (retire_valid_o && retire_ack_i) begin
        ent[head].valid <= 1'b0;
        dispatched[head] <= 1'b0;
        completed[head]  <= 1'b0;
        dst_bm_q[head]   <= '0;
        wait_bm_q[head]  <= '0;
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
        dst_bm_q[push_idx]  <= push_dst_bm;
        wait_bm_q[push_idx] <= push_wait_bm;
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
          assert (!(barrier_valid && (age[d0_idx_q[p]] > barrier_age)))
            else $error("sxrv_viq: slot %0d dispatched past a live fence", d0_idx_q[p]);
      end
      // A store or a DMA launch is only dispatched when it is the head, because its unit will not
      // take it until the commit grant names the head entry. The candidate filter above enforces
      // the rule; this checks the rule that actually fired.
      for (int unsigned p = 0; p < PORTS; p++) begin
        if (disp_fire_o[p] &&
            (sxrv_pkg::sxrv_is_store(ent[d0_idx_q[p]].op) ||
             sxrv_pkg::sxrv_launches_dma(ent[d0_idx_q[p]].op)))
          assert (age[d0_idx_q[p]] == '0)
            else $error("sxrv_viq: irreversible slot %0d dispatched at age %0d, not at the head",
                        d0_idx_q[p], age[d0_idx_q[p]]);
      end
      // The dependency bitmap is a physical-register ownership model: at most one
      // live producer may own each physical destination bit. Renaming is supposed
      // to make that true by construction; if it ever is not, a completion or a
      // chain wakeup can release a consumer of the *other* producer, which the
      // bitmap cannot represent. Keep the check in simulation rather than weakening
      // the hardware contract silently.
      begin : phys_dst_unique
        for (int unsigned a = 0; a < DEPTH; a++) begin
          for (int unsigned b = 0; b < DEPTH; b++) begin
            if ((a != b) && ent[a].valid && ent[b].valid &&
                ent[a].writes_vreg && ent[b].writes_vreg)
              assert ((dst_bm_q[a] & dst_bm_q[b]) == '0)
                else $error("sxrv_viq: slots %0d and %0d share a physical destination bitmap bit",
                            a, b);
          end
        end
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
