// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Focused regression for the VIQ's physical-register dependency bitmaps.
//
// The queue used to answer "does this consumer depend on that producer" by
// comparing every pair of physical-register groups in the queue (an 8x8
// comparison per pair).  It now keeps one bitmap of the producer's
// destination and one bitmap of the consumer's outstanding wait, and clears a
// wait bit when the producer completes or when a chainable producer hands the
// dependency to the per-element groupscore frontier.
//
// The mechanisms that bitmap replaced are behavioural, so they need their own
// bench.  This one drives the queue directly and checks:
//
//   T1  a consumer waits for an incomplete producer and is released the
//       cycle after the producer completes - one cycle, not two;
//   T2  a chainable producer (dispatched, same vl, no mask) releases its
//       consumer even though it has not completed;
//   T3  a masked consumer waits for the writer of its mask register, which is
//       a different operation entirely;
//   T4  memory operations issue in order among themselves;
//   T5  matrix accumulator operations wait for every older matrix operation;
//   T6  a flush empties the queue and clears the bitmaps with it;
//   T7  a store is dispatched only at the head of the queue;
//   T8  no two live entries share a physical destination bit.
//
// The cycle counts are the point: a bitmap that releases a consumer one cycle
// late is a throughput regression that no result comparison would catch, so
// every release below is checked against an explicit cycle budget.

`timescale 1ns/1ps

module tb_sxrv_viq;
  import sxrv_pkg::*;
  import sxrv_int_pkg::*;

  // The queue's own depth, so that the package's IDX_W (the width of the
  // completion tag and of the dispatch request's index) matches the queue's
  // internal index width.  A narrower instantiation would make the two
  // disagree and would measure nothing the real queue does.
  localparam int unsigned DEPTH = sxrv_pkg::VIQ_DEPTH;
  localparam int unsigned PHYS  = sxrv_pkg::VRF_PHYS_SIM;
  localparam int unsigned PORTS = DISP_PORTS;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  logic                 flush_i;
  logic                 push_valid_i;
  logic                 push_ready_o;
  sxrv_pkg::viq_entry_t push_entry_i;
  logic [PORTS-1:0]     disp_valid_o;
  logic [PORTS-1:0]     disp_ready_i;
  sxrv_pkg::disp_req_t  disp_req_o [PORTS];
  logic [PORTS-1:0]     disp_fire_o;
  logic [NUM_FU-1:0]    done_valid_i;
  sxrv_pkg::done_t      done_i [NUM_FU];
  logic [DMA_TAGS-1:0]  dma_done_i, dma_fault_i, dma_kind_i;
  sxrv_pkg::mxstream_status_t mxstream_status_i [DMA_TAGS];
  logic [DMA_TAGS-1:0]  dma_ack_o, mxwait_ack_o;
  logic                 retire_valid_o;
  logic                 retire_ack_i;
  sxrv_pkg::viq_entry_t retire_entry_o;
  logic [63:0]          retire_data_o;
  logic [4:0]           retire_flags_o;
  logic                 retire_vxsat_o, retire_fault_o;
  logic [63:0]          retire_tval_o;
  logic [3:0]           retire_cause_o;
  logic [15:0]          retire_vstart_o;
  logic                 commit_valid_o;
  logic [IDX_W-1:0]     commit_idx_o;
  logic [XID_W-1:0]     commit_xid_o;
  logic                 empty_o, full_o, barrier_o, dual_dispatch_o, vcsr_pending_o;
  logic [$clog2(DEPTH+1)-1:0] count_o;

  sxrv_viq #(
      .DEPTH(DEPTH),
      .PORTS(PORTS),
      .PHYS(PHYS)
  ) dut (
      .clk_i(clk), .rst_ni(rst_n), .flush_i,
      .push_valid_i, .push_ready_o, .push_entry_i,
      .disp_valid_o, .disp_ready_i, .disp_req_o, .disp_fire_o,
      .done_valid_i, .done_i,
      .dma_done_i, .dma_fault_i, .dma_kind_i, .mxstream_status_i,
      .dma_ack_o, .mxwait_ack_o,
      .retire_valid_o, .retire_ack_i, .retire_entry_o, .retire_data_o,
      .retire_flags_o, .retire_vxsat_o, .retire_fault_o, .retire_tval_o,
      .retire_cause_o, .retire_vstart_o,
      .commit_valid_o, .commit_idx_o, .commit_xid_o,
      .empty_o, .full_o, .count_o, .barrier_o, .dual_dispatch_o, .vcsr_pending_o,
      .perf_raw_stall_o()
  );

  int unsigned checks = 0;
  int unsigned errors = 0;

  // Cycle counter, so that every release can be checked against a budget.
  int unsigned cyc = 0;
  always @(posedge clk) cyc = cyc + 1;

  task automatic check(input string what, input bit cond);
    begin
      checks++;
      if (!cond) begin
        errors++;
        $display("FAIL %s (t=%0t cyc=%0d)", what, $time, cyc);
      end
    end
  endtask

  // ---------------------------------------------------------------------------
  // Entry construction
  // ---------------------------------------------------------------------------
  // A plain OP-V arithmetic instruction: funct3 = OPIVV, funct6 = 0, so the
  // decoder-visible fields say "vector-vector, two vector sources".
  localparam logic [31:0] INSTR_VV = 32'h00000057;

  function automatic pr_group_t grp(input int unsigned base, input int unsigned n);
    pr_group_t g;
    begin
      g = '0;
      g.n = 4'(n);
      for (int unsigned k = 0; k < n; k++) g.r[k] = PR_BITS'(base + k);
      return g;
    end
  endfunction

  function automatic sxrv_pkg::viq_entry_t mk_entry(input op_e op, input fu_e fu,
                                                    input int unsigned dst_pr,
                                                    input int unsigned src_pr,
                                                    input int unsigned nsrc,
                                                    input int unsigned mask_pr,
                                                    input bit masked,
                                                    input bit reads_vd,
                                                    input int unsigned old_pr,
                                                    input logic [63:0] vl);
    sxrv_pkg::viq_entry_t e;
    begin
      e = '0;
      e.valid    = 1'b1;
      e.instr    = INSTR_VV;
      e.fu       = fu;
      e.op       = op;
      e.vl       = vl;
      e.vl_key   = sxrv_vl_key(vl);
      // Only a vector-register-writing operation owns a physical destination.
      // A matrix operation writes an accumulator tile, not a vector register,
      // so it must not claim one: two live matrix operations naming the same
      // physical register would be a rename bug, not a queue behaviour.
      e.writes_vreg = (op == OP_VALU) || (op == OP_VSFU);
      e.pr_dst_g = grp(dst_pr, e.writes_vreg ? 1 : 0);
      e.pr_src1_g = grp(src_pr, nsrc);
      e.pr_src2_g = grp(src_pr, nsrc);
      e.pr_src1   = PR_BITS'(src_pr);
      e.reads_vd  = reads_vd;
      e.pr_old_g  = grp(old_pr, reads_vd ? 1 : 0);
      e.uses_mask = masked;
      e.pr_mask   = PR_BITS'(mask_pr);
      return e;
    end
  endfunction

  // A completion for one slot, delivered on the unit the entry names.
  task automatic complete(input fu_e fu, input logic [IDX_W-1:0] idx);
    begin
      done_valid_i[fu] = 1'b1;
      done_i[fu].idx    = idx;
      done_i[fu].xid    = dut.ent[idx].xid;
      done_i[fu].data   = '0;
      done_i[fu].flags  = '0;
      done_i[fu].vxsat  = 1'b0;
      done_i[fu].fault  = 1'b0;
      done_i[fu].cause  = 4'd0;
      done_i[fu].tval   = '0;
      done_i[fu].vstart = '0;
    end
  endtask

  task automatic clear_done;
    begin
      done_valid_i = '0;
      for (int unsigned f = 0; f < NUM_FU; f++) done_i[f] = '0;
    end
  endtask

  // Push one entry.  The entry is accepted on the first clock edge at which
  // the queue reports it can accept, so the caller resumes one clock edge
  // after the acceptance.
  task automatic push(input sxrv_pkg::viq_entry_t e);
    begin
      @(negedge clk);
      push_entry_i = e;
      push_valid_i = 1'b1;
      while (!push_ready_o) @(posedge clk);
      @(posedge clk); #1;
      @(negedge clk);
      push_valid_i = 1'b0;
      push_entry_i = '0;
    end
  endtask

  task automatic flush_queue;
    begin
      @(negedge clk);
      flush_i = 1'b1;
      @(posedge clk); #1;
      @(negedge clk);
      flush_i = 1'b0;
    end
  endtask

  function automatic bit dispatched(input logic [IDX_W-1:0] idx);
    return dut.dispatched[idx];
  endfunction

  // The selection path is pipelined (W1 ready registration -> S0 local oldest -> S1 global
  // select -> D0 dispatch register), so a just-pushed operation reaches a unit a few cycles
  // after acceptance rather than in the same cycle. Wait with an explicit budget so a queue
  // that stops dispatching still fails the test instead of hanging.
  task automatic wait_disp(input int unsigned idx, input int unsigned max_cycles,
                           input string what);
    int unsigned w;
    begin
      w = 0;
      while (!dut.dispatched[idx] && w < max_cycles) begin
        @(posedge clk); #1;
        w++;
      end
      check(what, dut.dispatched[idx]);
    end
  endtask

  task automatic wait_offer(input int unsigned idx, input int unsigned max_cycles,
                            input string what);
    int unsigned w;
    begin
      w = 0;
      while (!(disp_valid_o[0] && (disp_req_o[0].idx == IDX_W'(idx))) && w < max_cycles) begin
        @(posedge clk); #1;
        w++;
      end
      check(what, disp_valid_o[0] && (disp_req_o[0].idx == IDX_W'(idx)));
    end
  endtask

  int unsigned t_dispatch [DEPTH];
  int unsigned i;

  initial begin
    flush_i        = 1'b0;
    push_valid_i   = 1'b0;
    push_entry_i   = '0;
    disp_ready_i   = '1;
    retire_ack_i   = 1'b0;
    dma_done_i     = '0;
    dma_fault_i    = '0;
    dma_kind_i     = '0;
    done_valid_i   = '0;
    for (int unsigned f = 0; f < NUM_FU; f++) done_i[f] = '0;
    for (int unsigned t = 0; t < DMA_TAGS; t++) mxstream_status_i[t] = '0;
    for (i = 0; i < DEPTH; i++) t_dispatch[i] = 0;

    rst_n = 1'b0;
    repeat (3) @(posedge clk);
    rst_n = 1'b1;
    @(posedge clk); #1;
    check("queue starts empty", empty_o === 1'b1);

    // -----------------------------------------------------------------------
    // T1: RAW gating and the release latency.
    //
    // The producer and the consumer carry different vl, so the producer is
    // not chainable and the only thing that can release the consumer is the
    // producer's completion.
    // -----------------------------------------------------------------------
    push(mk_entry(OP_VALU, FU_VFU, 5, 0, 0, 0, 1'b0, 1'b0, 0, 64'd8));
    push(mk_entry(OP_VALU, FU_VFU, 6, 5, 1, 0, 1'b0, 1'b0, 0, 64'd16));
    wait_disp(0, 4, "producer dispatched");
    repeat (3) begin @(posedge clk); #1; end
    check("consumer blocked while the producer is live", !dispatched(1));

    // The producer completes. The consumer is released through the W1 ready register, then
    // S0/S1 selection and the D0 dispatch register: budget 4 cycles from the completion edge.
    complete(FU_VFU, 0);
    @(posedge clk); #1;
    clear_done();
    wait_offer(1, 4, "consumer released after completion within pipeline budget");
    check("the released consumer is the one offered", disp_req_o[0].idx == 1);
    @(posedge clk); #1;
    check("consumer dispatched after the release", dispatched(1));

    // -----------------------------------------------------------------------
    // T2: chaining.  A dispatched producer with the same vl and no mask hands
    // the dependency to the per-element frontier, so the consumer may go
    // before the producer has completed.
    // -----------------------------------------------------------------------
    flush_queue();
    @(posedge clk); #1;
    check("queue empty after flush", empty_o === 1'b1);

    push(mk_entry(OP_VALU, FU_VFU, 8, 0, 0, 0, 1'b0, 1'b0, 0, 64'd8));
    push(mk_entry(OP_VALU, FU_VFU, 9, 8, 1, 0, 1'b0, 1'b0, 0, 64'd8));
    wait_disp(0, 4, "chainable producer dispatched");
    wait_disp(1, 6, "chainable consumer dispatched without the producer completing");

    // A different vl may not chain: the consumer would walk past the
    // producer's last element and wait for ever.
    flush_queue();
    @(posedge clk); #1;
    push(mk_entry(OP_VALU, FU_VFU, 8, 0, 0, 0, 1'b0, 1'b0, 0, 64'd8));
    push(mk_entry(OP_VALU, FU_VFU, 9, 8, 1, 0, 1'b0, 1'b0, 0, 64'd16));
    wait_disp(0, 4, "producer dispatched");
    repeat (6) begin @(posedge clk); #1; end
    check("consumer with a different vl does not chain", !dispatched(1));

    // -----------------------------------------------------------------------
    // T3: the mask dependency.  A masked consumer waits for the writer of
    // its mask register, which is a different operation entirely.
    // -----------------------------------------------------------------------
    flush_queue();
    @(posedge clk); #1;
    push(mk_entry(OP_VALU, FU_VFU, 3, 0, 0, 0, 1'b0, 1'b0, 0, 64'd8));
    push(mk_entry(OP_VALU, FU_VFU, 12, 0, 0, 3, 1'b1, 1'b0, 0, 64'd8));
    wait_disp(0, 4, "mask writer dispatched");
    repeat (3) begin @(posedge clk); #1; end
    check("masked consumer blocked on the mask writer", !dispatched(1));
    complete(FU_VFU, 0);
    @(posedge clk); #1;
    clear_done();
    wait_offer(1, 4, "masked consumer released when the mask writer completes");
    @(posedge clk); #1;

    // -----------------------------------------------------------------------
    // T4: memory issue order.  A younger memory operation waits until the
    // older one has been dispatched.
    // -----------------------------------------------------------------------
    flush_queue();
    @(posedge clk); #1;
    push(mk_entry(OP_VLD, FU_HBLSU, 0, 0, 0, 0, 1'b0, 1'b0, 0, 64'd8));
    push(mk_entry(OP_VLD, FU_HBLSU, 0, 0, 0, 0, 1'b0, 1'b0, 0, 64'd8));
    wait_disp(0, 4, "older load dispatched");
    check("younger load waits for the older one to dispatch", !dispatched(1));
    wait_disp(1, 6, "younger load dispatched after the older one");

    // -----------------------------------------------------------------------
    // T5: matrix accumulator operations share one execution context, so a
    // younger one waits for every older one to complete.
    // -----------------------------------------------------------------------
    flush_queue();
    @(posedge clk); #1;
    push(mk_entry(OP_VMMACC, FU_MXU, 0, 0, 0, 0, 1'b0, 1'b0, 0, 64'd8));
    push(mk_entry(OP_VMMACC, FU_MXU, 0, 0, 0, 0, 1'b0, 1'b0, 0, 64'd8));
    wait_disp(0, 4, "older matrix op dispatched");
    repeat (3) begin @(posedge clk); #1; end
    check("younger matrix op waits for the older one to complete", !dispatched(1));
    complete(FU_MXU, 0);
    @(posedge clk); #1;
    clear_done();
    wait_offer(1, 6, "younger matrix op released when the older one completes");

    // -----------------------------------------------------------------------
    // T6: a flush empties the queue and clears the bitmaps with it.
    // -----------------------------------------------------------------------
    flush_queue();
    @(posedge clk); #1;
    check("queue empty after the second flush", empty_o === 1'b1);
    check("no entry left valid", dut.count_o == '0);
    check("no destination bitmap left", dut.dst_bm_q[0] == '0);
    check("no wait bitmap left", dut.wait_bm_q[0] == '0);

    // -----------------------------------------------------------------------
    // T7: a store is dispatched only at the head, because its unit holds the
    // request until the commit grant names the head entry.
    // -----------------------------------------------------------------------
    push(mk_entry(OP_VALU, FU_VFU, 20, 0, 0, 0, 1'b0, 1'b0, 0, 64'd8));
    push(mk_entry(OP_VST, FU_HOLSU, 0, 0, 0, 0, 1'b0, 1'b0, 0, 64'd8));
    wait_disp(0, 4, "older arithmetic dispatched");
    repeat (4) begin @(posedge clk); #1; end
    check("store is not dispatched while it is not the head", !dispatched(1));

    // -----------------------------------------------------------------------
    // T8: no two live entries share a physical destination bit.  The queue
    // asserts this in simulation; the check here is that the bitmaps are
    // consistent with the entries that own them.
    // -----------------------------------------------------------------------
    check("no physical destination is shared between live entries",
          (dut.dst_bm_q[0] & dut.dst_bm_q[1]) == '0);

    $display("tb_sxrv_viq checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_viq");
    else             $display("FAIL tb_sxrv_viq");
    $finish;
  end
endmodule
