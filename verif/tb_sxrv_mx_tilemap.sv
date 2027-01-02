// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The tile map, on its own: allocation, publication, rollback and eviction.
//
// This bench is deliberately not about arithmetic. `sxrv_mx_tilemap` carries the one invariant that
// makes resident accumulators safe - every architectural accumulator has a complete, recoverable
// committed version at every instant - and it can be proven wrong without a single FEDP. That is the
// order the review asked for and it is the right order: a shadow bug that hides behind a correct dot
// product takes a matrix kernel and a debugger to find, and here it takes a sequence of four calls.
//
// The four scenarios, all from the review's sections 2 and 7:
//
//   T3  I0 retires into shadow 0, I1 continues it in shadow 1 and is squashed. I0's result must
//       still be in shadow 0, and the next pass must still find it there. This is the case the
//       previous round's gate could not touch, because nothing here stores.
//   T4  The same, but the squash lands *after* the arithmetic finished and before retirement.
//       Dropping a completed-but-unpublished version is correct; publishing it would not be.
//   T5  Two accumulators resident, then a third pass that needs the slot the second one is in. The
//       second one is written back, and the first one's committed version never moves.
//   T6  A store pass: the block materializes the working version, so the commit publishes SRAM and
//       both slots are surplus. A tile map that kept pointing at the shadow would be right today and
//       wrong the moment anything else allocated the slot.
//
// Also checked: a zeroed acquire reads no base at all, a commit or a done naming another instruction
// changes nothing, a kill does not cancel an eviction in progress (a committed version may go home
// across a squash), and the three counters count what they claim to.

`timescale 1ns/1ps

module tb_sxrv_mx_tilemap;

  import sxrv_pkg::IDX_W;
  import sxrv_pkg::XID_W;
  import sxrv_mx_pkg::*;

  localparam int unsigned NTILES     = 8;
  localparam int unsigned PHYS_TILES = 8;
  localparam int unsigned NSLOT      = 2;
  localparam int unsigned AW         = $clog2(NTILES);
  localparam int unsigned PW         = $clog2(PHYS_TILES);
  localparam int unsigned SB         = $clog2(NSLOT);

  logic        clk, rst_n;
  logic        kill;
  logic        pin_valid;
  logic [AW-1:0] pin_id;
  logic        flush_done;
  logic [AW-1:0] flush_done_id;
  logic [AW-1:0] q_id;
  mx_tile_map_t q_map;
  logic [PW-1:0] q_home;
  logic        q_home_valid;
  logic        start_valid, start_ready;
  logic [AW-1:0] start_id;
  logic        start_load, start_store, start_zero;
  logic [IDX_W-1:0] start_idx;
  logic [XID_W-1:0] start_xid;
  logic        base_shadow;
  logic [SB-1:0] base_slot;
  logic [SB-1:0] dst_slot;
  logic        preserve_base;
  logic [PW-1:0] start_home;
  logic        base_saved;
  logic        base_zero;
  logic        store_eff;
  logic        auto_reload;
  logic        evict_valid;
  logic [AW-1:0] evict_id;
  logic [PW-1:0] evict_home;
  logic [SB-1:0] evict_slot;
  logic        evict_ack;
  logic        recall_valid, recall_busy;
  logic [AW-1:0] recall_id;
  logic [PW-1:0] recall_home;
  logic [SB-1:0] recall_slot;
  logic        recall_ack;
  logic        flush_start_valid, flush_start_ready;
  logic [AW-1:0] flush_start_id;
  logic [PW-1:0] flush_home;
  logic        done_valid, commit_valid;
  logic [IDX_W-1:0] done_idx, commit_idx;
  logic [XID_W-1:0] done_xid, commit_xid;
  logic        pending, pending_ready;
  logic [AW-1:0] pending_id;
  logic [31:0] perf_publish, perf_rollback, perf_evict, perf_reload;
  logic [31:0] perf_recall, perf_alloc_stall;

  sxrv_mx_tilemap #(
      .NTILES    (NTILES),
      .PHYS_TILES(PHYS_TILES),
      .NSLOT     (NSLOT)
  ) i_dut (
      .clk_i           (clk),
      .rst_ni          (rst_n),
      .kill_i          (kill),
      .pin_valid_i     (pin_valid),
      .pin_id_i        (pin_id),
      .flush_done_i    (flush_done),
      .flush_done_id_i (flush_done_id),
      .q_id_i          (q_id),
      .q_map_o         (q_map),
      .q_home_o        (q_home),
      .q_home_valid_o  (q_home_valid),
      .start_valid_i   (start_valid),
      .start_ready_o   (start_ready),
      .start_id_i      (start_id),
      .start_load_i    (start_load),
      .start_store_i   (start_store),
      .start_zero_i    (start_zero),
      .start_idx_i     (start_idx),
      .start_xid_i     (start_xid),
      .base_shadow_o   (base_shadow),
      .base_slot_o     (base_slot),
      .dst_slot_o      (dst_slot),
      .preserve_base_o (preserve_base),
      .start_home_o    (start_home),
      .base_saved_i    (base_saved),
      .base_zero_o     (base_zero),
      .store_eff_o     (store_eff),
      .auto_reload_o   (auto_reload),
      .evict_valid_o   (evict_valid),
      .evict_busy_o    (),
      .evict_id_o      (evict_id),
      .evict_home_o    (evict_home),
      .evict_slot_o    (evict_slot),
      .evict_ack_i     (evict_ack),
      .recall_valid_o  (recall_valid),
      .recall_busy_o   (recall_busy),
      .recall_id_o     (recall_id),
      .recall_home_o   (recall_home),
      .recall_slot_o   (recall_slot),
      .recall_ack_i    (recall_ack),
      .flush_start_valid_i(flush_start_valid),
      .flush_start_ready_o(flush_start_ready),
      .flush_start_id_i(flush_start_id),
      .flush_home_o    (flush_home),
      .done_valid_i    (done_valid),
      .done_idx_i      (done_idx),
      .done_xid_i      (done_xid),
      .commit_valid_i  (commit_valid),
      .commit_idx_i    (commit_idx),
      .commit_xid_i    (commit_xid),
      .pending_o       (pending),
      .pending_ready_o (pending_ready),
      .pending_id_o    (pending_id),
      .perf_publish_o  (perf_publish),
      .perf_rollback_o (perf_rollback),
      .perf_evict_o    (perf_evict),
      .perf_reload_o   (perf_reload),
      .perf_recall_o   (perf_recall),
      .perf_alloc_stall_o(perf_alloc_stall)
  );

  int unsigned checks;
  int unsigned errors;
  bit          quiet;

  task automatic check_int(input string what, input longint got, input longint want);
    checks = checks + 1;
    if (got === want) begin
      if (!quiet) $display("PASS %s", what);
    end else begin
      errors = errors + 1;
      $display("FAIL %s: got %0d want %0d", what, got, want);
    end
  endtask

  task automatic check_bit(input string what, input logic got, input logic want);
    checks = checks + 1;
    if (got === want) begin
      if (!quiet) $display("PASS %s", what);
    end else begin
      errors = errors + 1;
      $display("FAIL %s: got %b want %b", what, got, want);
    end
  endtask

  // A free-running clock, so every wait below is on an edge the bench does not own.
  always #1 clk = ~clk;

  // What an accepted start asked for. Sampled in the cycle the accept happens, because that is the
  // only cycle the answer exists.
  logic        g_base_shadow;
  logic        g_preserve_base;
  logic        g_auto_reload;
  logic [SB-1:0] g_base_slot;
  logic [SB-1:0] g_dst_slot;

  // Drive a start without waiting for it. The two are separate because a start that has to stall -
  // capacity, an eviction - must be inspected *before* it is accepted, and a task that waits inside
  // itself can never show that state: it would block the very ack it is waiting for.
  task automatic arm_start(input logic [2:0] id, input logic ld, input logic st, input logic z,
                           input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid);
    start_valid = 1'b1;
    start_id    = id;
    start_load  = ld;
    start_store = st;
    start_zero  = z;
    start_idx   = idx;
    start_xid   = xid;
    #0;
  endtask

  // Wait for the armed start to be accepted, take the answer it gave, and release the request. An
  // eviction request that appears while waiting is acknowledged here, because that is what the caller
  // of this module has to do: write the named version back to its SRAM home and say so. The tests that
  // care about the eviction itself check it explicitly before calling this.
  task automatic wait_start;
    int unsigned guard;
    guard = 0;
    while (!start_ready && (guard < 200)) begin
      if (evict_valid) do_ack;
      else begin
        @(negedge clk);
        #0;
      end
      guard = guard + 1;
    end
    if (guard >= 200) $fatal(1, "tb_sxrv_mx_tilemap: a start was never accepted");
    g_base_shadow = base_shadow;
    g_base_slot   = base_slot;
    g_dst_slot    = dst_slot;
    g_preserve_base = preserve_base;
    g_auto_reload = auto_reload;
    @(negedge clk);
    start_valid = 1'b0;
    #0;
  endtask

  task automatic start_pass(input logic [2:0] id, input logic ld, input logic st, input logic z,
                            input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid);
    arm_start(id, ld, st, z, idx, xid);
    wait_start;
  endtask

  task automatic do_done(input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid);
    done_valid = 1'b1;
    done_idx   = idx;
    done_xid   = xid;
    @(negedge clk);
    done_valid = 1'b0;
    #0;
  endtask

  task automatic do_commit(input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid);
    commit_valid = 1'b1;
    commit_idx   = idx;
    commit_xid   = xid;
    @(negedge clk);
    commit_valid = 1'b0;
    #0;
  endtask

  task automatic do_kill;
    kill = 1'b1;
    @(negedge clk);
    kill = 1'b0;
    #0;
  endtask

  task automatic do_base_saved;
    base_saved = 1'b1;
    @(negedge clk);
    base_saved = 1'b0;
    #0;
  endtask

  task automatic do_ack;
    evict_ack = 1'b1;
    @(negedge clk);
    evict_ack = 1'b0;
    #0;
  endtask

  task automatic do_recall_ack;
    recall_ack = 1'b1;
    @(negedge clk);
    recall_ack = 1'b0;
    #0;
  endtask

  task automatic do_flush_start(input logic [AW-1:0] id);
    flush_start_valid = 1'b1;
    flush_start_id    = id;
    #0;
    while (!flush_start_ready) begin
      @(negedge clk);
      #0;
    end
    @(negedge clk);
    flush_start_valid = 1'b0;
    #0;
  endtask

  // Done and retirement publication on the same edge: the map must publish the completed version
  // directly rather than dropping the commit because the ready bit was still registered.
  task automatic do_done_commit(input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid);
    done_valid   = 1'b1;
    done_idx     = idx;
    done_xid     = xid;
    commit_valid = 1'b1;
    commit_idx   = idx;
    commit_xid   = xid;
    @(negedge clk);
    done_valid   = 1'b0;
    commit_valid = 1'b0;
    #0;
  endtask

  // A retirement commit and a younger squash on the same edge. Commit wins: the result is
  // architectural and the squash only cancels what the cancel would have dropped.
  task automatic do_kill_commit(input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid);
    kill         = 1'b1;
    commit_valid = 1'b1;
    commit_idx   = idx;
    commit_xid   = xid;
    @(negedge clk);
    kill         = 1'b0;
    commit_valid = 1'b0;
    #0;
  endtask

  task automatic do_reset;
    start_valid  = 1'b0;
    kill         = 1'b0;
    pin_valid    = 1'b0;
    pin_id       = '0;
    flush_done   = 1'b0;
    flush_done_id = '0;
    done_valid   = 1'b0;
    commit_valid = 1'b0;
    evict_ack    = 1'b0;
    recall_ack   = 1'b0;
    flush_start_valid = 1'b0;
    flush_start_id    = '0;
    base_saved   = 1'b0;
    rst_n        = 1'b0;
    @(negedge clk);
    rst_n        = 1'b1;
    @(negedge clk);
    #0;
  endtask

  // One accumulator's mapping, as three checks so a failure says which field moved.
  task automatic expect_map(input string tag, input logic [2:0] id,
                            input logic valid, input logic dirty, input logic [1:0] loc);
    q_id = id;
    #0;
    check_bit($sformatf("%s acc%0d valid", tag, id), q_map.valid, valid);
    check_bit($sformatf("%s acc%0d dirty", tag, id), q_map.dirty, dirty);
    check_int($sformatf("%s acc%0d location", tag, id), longint'(q_map.loc), longint'(loc));
  endtask

  localparam logic [1:0] LOC_SRAM = 2'd0;
  localparam logic [1:0] LOC_SH0  = 2'd1;
  localparam logic [1:0] LOC_SH1  = 2'd2;

  // ------------------------------------------------------------------ architectural reference model
  // One expected mapping per accumulator, plus the pending/event counts. The stress test below
  // drives pseudo-random starts, kills, commits, base-saved pulses and evictions against this and
  // checks both the mapping and the counters against the hardware on every operation.
  logic        m_valid [NTILES];
  logic        m_dirty [NTILES];
  logic [1:0]  m_loc   [NTILES];
  logic        m_pending;
  int unsigned m_publish;
  int unsigned m_rollback;
  int unsigned m_evict;
  int unsigned m_reload;

  function automatic logic [1:0] slot_to_loc(input logic [SB-1:0] slot);
    return (slot == SB'(0)) ? LOC_SH0 : LOC_SH1;
  endfunction

  task automatic model_reset;
    for (int unsigned t = 0; t < NTILES; t++) begin
      m_valid[t] = 1'b1;
      m_dirty[t] = 1'b0;
      m_loc[t]   = LOC_SRAM;
    end
    m_pending  = 1'b0;
    m_publish  = 0;
    m_rollback = 0;
    m_evict    = 0;
    m_reload   = 0;
  endtask

  task automatic check_model_map(input string tag);
    for (int unsigned t = 0; t < NTILES; t++)
      expect_map(tag, 3'(t), m_valid[t], m_dirty[t], m_loc[t]);
  endtask

  task automatic check_model_counters(input string tag);
    check_int($sformatf("%s publish count", tag), longint'(perf_publish), longint'(m_publish));
    check_int($sformatf("%s rollback count", tag), longint'(perf_rollback), longint'(m_rollback));
    check_int($sformatf("%s evict count", tag), longint'(perf_evict), longint'(m_evict));
    check_int($sformatf("%s reload count", tag), longint'(perf_reload), longint'(m_reload));
    check_bit($sformatf("%s pending flag", tag), pending, m_pending);
  endtask

  // Start a pass while keeping the model in step with every eviction the map asks for. The
  // eviction victim is checked against the model before it is acknowledged: a write-back of a
  // value the model does not think is in that slot would be a mapping disagreement even if the
  // hardware eventually converged.
  task automatic model_start(input string tag, input logic [2:0] id, input logic ld,
                             input logic st, input logic z,
                             input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid);
    logic exp_res;
    logic exp_pres;
    logic exp_shadow;
    logic exp_reload;
    int unsigned guard;
    logic [2:0] vid;
    exp_res      = (m_loc[id] != LOC_SRAM);
    exp_pres     = st && !exp_res;
    exp_shadow   = !z && exp_res;
    exp_reload   = !z && !ld && !exp_res;
    arm_start(id, ld, st, z, idx, xid);
    guard = 0;
    while (!start_ready && (guard < 400)) begin
      if (evict_valid) begin
        // A request raised combinationally on the offering cycle has not been latched yet; an
        // acknowledge on that edge is consumed by the latch branch, not the completion branch.
        // Let it register first, then acknowledge exactly the latched victim.
        @(negedge clk);
        #0;
        if (!start_ready && evict_valid) begin
          // Sample the victim before acknowledging: once the eviction completes the request goes
          // away and the combinational victim output falls back to its default.
          vid = evict_id;
          check_int($sformatf("%s evict victim %0d loc", tag, vid),
                    longint'(m_loc[vid]), longint'(slot_to_loc(evict_slot)));
          check_bit($sformatf("%s evict victim %0d not the base", tag, vid),
                    exp_res && (vid == id), 1'b0);
          do_ack;
          m_loc[vid]   = LOC_SRAM;
          m_dirty[vid] = 1'b0;
          m_evict      = m_evict + 32'd1;
        end
      end else begin
        @(negedge clk);
        #0;
      end
      guard = guard + 1;
    end
    if (guard >= 400) $fatal(1, "tb_sxrv_mx_tilemap: %s start was never accepted", tag);
    g_base_shadow   = base_shadow;
    g_base_slot     = base_slot;
    g_dst_slot      = dst_slot;
    g_preserve_base = preserve_base;
    g_auto_reload   = auto_reload;
    check_bit($sformatf("%s preserve flag", tag), g_preserve_base, exp_pres);
    check_bit($sformatf("%s base shadow flag", tag), g_base_shadow, exp_shadow);
    check_bit($sformatf("%s auto reload flag", tag), g_auto_reload, exp_reload);
    if (exp_shadow)
      check_int($sformatf("%s base slot is the mapped slot", tag),
                longint'(g_base_slot), longint'(exp_res ? ((m_loc[id] == LOC_SH1) ? 1 : 0) : 0));
    if (exp_reload) m_reload = m_reload + 1;
    @(negedge clk);
    start_valid = 1'b0;
    #0;
    m_pending = 1'b1;
  endtask

  initial begin
    checks = 0;
    errors = 0;
    quiet  = 1'b0;
    clk    = 1'b0;
    rst_n  = 1'b0;
    kill   = 1'b0;
    pin_valid = 1'b0;
    pin_id = '0;
    flush_done = 1'b0;
    flush_done_id = '0;
    q_id   = '0;
    flush_start_valid = 1'b0;
    flush_start_id = '0;
    recall_ack = 1'b0;
    start_valid = 1'b0;
    start_id    = '0;
    start_load  = 1'b0;
    start_store = 1'b0;
    start_zero  = 1'b0;
    start_idx   = '0;
    start_xid   = '0;
    evict_ack   = 1'b0;
    base_saved  = 1'b0;
    done_valid  = 1'b0;
    done_idx    = '0;
    done_xid    = '0;
    commit_valid = 1'b0;
    commit_idx   = '0;
    commit_xid   = '0;
    @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    // ---------------------------------------------------------------- T1 after reset
    // Every accumulator is architecturally valid and lives in SRAM: the pool is the storage that is
    // always there, so "not resident" is not "not there". That is what makes residency a performance
    // property rather than a legality one, which is the freeze the review asks for in section 8.
    for (int unsigned t = 0; t < NTILES; t++)
      expect_map("T1 after reset", 3'(t), 1'b1, 1'b0, LOC_SRAM);
    check_bit("T1 nothing is pending", pending, 1'b0);
    check_bit("T1 the unit takes a start immediately", start_ready, 1'b1);
    check_int("T1 no publications yet", longint'(perf_publish), 0);

    // ---------------------------------------------------------------- T2 the acquire
    // I0: acc0 load = 1, store = 0. The base is the SRAM tile (nothing is resident), the working
    // version lands in a slot, and the commit - which is retirement, not the drain - makes that slot
    // the accumulator's committed version.
    start_pass(3'd0, 1'b1, 1'b0, 1'b0, 4'd1, 16'h1001);
    check_bit("T2 a cold acquire reads the SRAM tile", g_base_shadow, 1'b0);
    check_int("T2 the working version goes to slot 0", longint'(g_dst_slot), 0);
    check_bit("T2 a pass in flight is pending but not ready",
              pending && !pending_ready, 1'b1);
    check_bit("T2 a second start is refused while a pass is in flight", start_ready, 1'b0);
    do_done(4'd1, 16'h1001);
    check_bit("T2 done makes the pending version ready", pending_ready, 1'b1);
    expect_map("T2 before the commit", 3'd0, 1'b1, 1'b0, LOC_SRAM);
    do_commit(4'd1, 16'h1001);
    expect_map("T2 after the commit", 3'd0, 1'b1, 1'b1, LOC_SH0);
    check_bit("T2 the commit clears the pending version", pending, 1'b0);
    check_int("T2 one publication counted", longint'(perf_publish), 1);

    // ---------------------------------------------------------------- T3 the review's 2.1
    // I1 continues acc0 into the *other* slot, so the committed version is untouched while the
    // arithmetic runs. A kill then drops I1 and nothing else: acc0 is still resident in slot 0, and
    // the next pass still finds it there. Before this module the first k-step of I1 had already
    // overwritten slot 0, so the squash destroyed a state the machine had retired.
    start_pass(3'd0, 1'b0, 1'b0, 1'b0, 4'd2, 16'h1002);
    check_bit("T3 a resident pass reads its base from a shadow", g_base_shadow, 1'b1);
    check_int("T3 ... the committed slot", longint'(g_base_slot), 0);
    check_int("T3 ... and writes the other one", longint'(g_dst_slot), 1);
    expect_map("T3 while the resident pass runs", 3'd0, 1'b1, 1'b1, LOC_SH0);
    do_kill;
    check_bit("T3 the squash drops the pending version", pending, 1'b0);
    check_int("T3 one rollback counted", longint'(perf_rollback), 1);
    expect_map("T3 after the squash", 3'd0, 1'b1, 1'b1, LOC_SH0);
    // The evidence that the committed version survived is that the *next* pass still finds it, and in
    // the same slot: a mapping that survived but whose slot had been recycled would answer slot 1.
    start_pass(3'd0, 1'b0, 1'b0, 1'b0, 4'd3, 16'h1003);
    check_bit("T3 the next pass still reads a shadow", g_base_shadow, 1'b1);
    check_int("T3 ... and it is still slot 0", longint'(g_base_slot), 0);
    check_int("T3 ... and it still writes slot 1", longint'(g_dst_slot), 1);
    do_done(4'd3, 16'h1003);
    do_commit(4'd3, 16'h1003);
    expect_map("T3 after the retried pass commits", 3'd0, 1'b1, 1'b1, LOC_SH1);

    // ---------------------------------------------------------------- T4 the squash after done
    // The version is complete and unpublished. A squash must drop it: it is not architectural until
    // the commit says so, and "the arithmetic finished" is not a commit. The mapping must not move.
    start_pass(3'd0, 1'b1, 1'b0, 1'b0, 4'd4, 16'h1004);
    check_bit("T4 an acquire of a resident accumulator reads its shadow", g_base_shadow, 1'b1);
    check_int("T4 ... from the slot the commit named", longint'(g_base_slot), 1);
    check_int("T4 ... into the other one", longint'(g_dst_slot), 0);
    do_done(4'd4, 16'h1004);
    check_bit("T4 the version is ready", pending_ready, 1'b1);
    do_kill;
    check_bit("T4 a squash after done drops the version", pending, 1'b0);
    expect_map("T4 the mapping did not move", 3'd0, 1'b1, 1'b1, LOC_SH1);
    // ... and a commit that arrives afterwards, naming the instruction that was squashed, must not
    // resurrect it: the pending record is gone and the name is reused by the next instruction.
    do_commit(4'd4, 16'h1004);
    expect_map("T4 a late commit for a squashed pass publishes nothing", 3'd0, 1'b1, 1'b1, LOC_SH1);
    check_int("T4 still two publications", longint'(perf_publish), 2);

    // ---------------------------------------------------------------- T5 two accumulators
    // acc1 acquires into the free slot. Then acc0 continues: its base is slot 1, and slot 0 is taken
    // by acc1's committed version, so the pass cannot be allocated and the module asks for a
    // write-back instead of silently reusing the slot.
    start_pass(3'd1, 1'b1, 1'b0, 1'b0, 4'd5, 16'h1005);
    check_bit("T5 acc1 is cold, so it reads SRAM", g_base_shadow, 1'b0);
    check_int("T5 acc1 takes the free slot", longint'(g_dst_slot), 0);
    do_done(4'd5, 16'h1005);
    do_commit(4'd5, 16'h1005);
    expect_map("T5 acc1 committed into slot 0", 3'd1, 1'b1, 1'b1, LOC_SH0);

    arm_start(3'd0, 1'b0, 1'b0, 1'b0, 4'd6, 16'h1006);
    check_bit("T5 no slot free: the start is refused", start_ready, 1'b0);
    check_bit("T5 ... and an eviction is requested instead", evict_valid, 1'b1);
    check_int("T5 the victim is acc1", longint'(evict_id), 1);
    check_int("T5 ... in slot 0", longint'(evict_slot), 0);
    // A squashed *younger* instruction must not stop a committed version going home: the eviction is
    // not speculative, so it runs across a kill.
    do_kill;
    check_bit("T5 a kill does not cancel the eviction", evict_valid, 1'b1);
    do_ack;
    check_bit("T5 the eviction finishes", evict_valid, 1'b0);
    check_int("T5 one eviction counted", longint'(perf_evict), 1);
    expect_map("T5 acc1 went home", 3'd1, 1'b1, 1'b0, LOC_SRAM);
    // The start is still waiting, and is now accepted with the base it always had and the slot the
    // eviction freed.
    check_bit("T5 the waiting start is accepted", start_ready, 1'b1);
    wait_start;
    check_bit("T5 the base is still acc0's shadow", g_base_shadow, 1'b1);
    check_int("T5 the base is still acc0's slot 1", longint'(g_base_slot), 1);
    check_int("T5 the freed slot becomes the destination", longint'(g_dst_slot), 0);
    // acc0's committed version never moved, which is the point: one accumulator's write-back is not
    // another accumulator's eviction.
    expect_map("T5 acc0 is untouched by acc1's write-back", 3'd0, 1'b1, 1'b1, LOC_SH1);
    do_kill;

    // ---------------------------------------------------------------- T6 the store publishes SRAM
    // A store pass materializes the working version, so the commit points at SRAM and both slots are
    // surplus. A tile map that kept the shadow as the committed version would be right until the
    // next allocation, which is exactly the kind of bug that survives a single-pass test.
    start_pass(3'd0, 1'b1, 1'b1, 1'b0, 4'd7, 16'h1007);
    check_bit("T6 a draining pass still reads its shadow", g_base_shadow, 1'b1);
    check_int("T6 ... slot 1", longint'(g_base_slot), 1);
    check_int("T6 ... and works in slot 0", longint'(g_dst_slot), 0);
    do_done(4'd7, 16'h1007);
    do_commit(4'd7, 16'h1007);
    expect_map("T6 the store published the SRAM tile", 3'd0, 1'b1, 1'b0, LOC_SRAM);
    // Both slots must be free again: two cold acquires in a row have to be allocatable without an
    // eviction, and they must land in the two slots. The probe is `start_ready` *before* the accept -
    // after the accept it is low for an entirely different reason (one pass in flight), which is the
    // kind of check that passes for the wrong cause.
    arm_start(3'd2, 1'b1, 1'b0, 1'b0, 4'd8, 16'h1008);
    check_bit("T6 the first slot is free again", start_ready, 1'b1);
    check_bit("T6 ... with no write-back needed", evict_valid, 1'b0);
    wait_start;
    check_int("T6 ... and is the destination", longint'(g_dst_slot), 0);
    // Committed rather than killed, so slot 0 is now occupied on purpose and the second start has to
    // find *the other* slot free. A kill here would free slot 0 again and the next start would pick it,
    // which passes for a reason that has nothing to do with the store having released two slots.
    do_done(4'd8, 16'h1008);
    do_commit(4'd8, 16'h1008);
    expect_map("T6 acc2 is resident in slot 0", 3'd2, 1'b1, 1'b1, LOC_SH0);
    arm_start(3'd3, 1'b1, 1'b0, 1'b0, 4'd9, 16'h1009);
    check_bit("T6 the second slot is free too", start_ready, 1'b1);
    check_bit("T6 ... with no write-back needed either", evict_valid, 1'b0);
    wait_start;
    check_int("T6 ... and is the destination", longint'(g_dst_slot), 1);
    do_kill;

    // ---------------------------------------------------------------- T7 the zeroed acquire
    // A zeroed acquire replaces the base rather than reading it: the SRAM tile is not read and no
    // shadow is named, so `base_shadow_o` is low even for a resident accumulator. The published
    // version is dirty in the slot the pass computed in.
    start_pass(3'd4, 1'b1, 1'b0, 1'b1, 4'd10, 16'h1010);
    check_bit("T7 a zeroed acquire reads no base", g_base_shadow, 1'b0);
    do_done(4'd10, 16'h1010);
    do_commit(4'd10, 16'h1010);
    expect_map("T7 the zeroed acquire is resident and dirty", 3'd4, 1'b1, 1'b1, LOC_SH1);

    // ---------------------------------------------------------------- T8 names
    // A done or a commit that names another instruction changes nothing. The encodings are reused, so
    // a stale name has to mean nothing rather than clearing or publishing whatever is in flight -
    // the same rule the commit grant follows, for the same reason.
    start_pass(3'd5, 1'b1, 1'b0, 1'b0, 4'd11, 16'h1011);
    do_done(4'd11, 16'hBAD0);
    check_bit("T8 a done naming another transaction is ignored", pending_ready, 1'b0);
    do_done(4'd12, 16'h1011);
    check_bit("T8 a done naming another slot is ignored", pending_ready, 1'b0);
    do_commit(4'd11, 16'hBAD0);
    check_bit("T8 a commit naming another transaction is ignored", pending, 1'b1);
    do_done(4'd11, 16'h1011);
    do_commit(4'd11, 16'h1011);
    check_bit("T8 the correctly named commit publishes", pending, 1'b0);
    // T8's start had to evict first: acc2's committed version was in slot 0, so it went home and the
    // pass took that slot. The point of the check is that the *eviction happened* and the accumulator
    // ended up resident somewhere consistent, not which slot won.
    expect_map("T8 acc5 is resident", 3'd5, 1'b1, 1'b1, LOC_SH0);

    // ---------------------------------------------------------------- T10 a resident pass that missed
    // The review's section 8: `load = 0` on an accumulator whose committed version is in SRAM must not
    // be an illegal instruction, because that makes a program's legality depend on which shadow the
    // microarchitecture happened to keep. It is a reload: the base is the banked tile, and the flag says
    // so. Acc6 has never been touched, so it is exactly that case.
    start_pass(3'd6, 1'b0, 1'b0, 1'b0, 4'd13, 16'h1013);
    check_bit("T10 a resident pass on a cold accumulator reloads", g_auto_reload, 1'b1);
    check_bit("T10 ... and reads the SRAM tile", g_base_shadow, 1'b0);
    do_kill;

    // ---------------------------------------------------------------- T9 the counters
    // Four publications so far besides the ones above; the exact totals are less interesting than
    // that they move at all and never move on a squashed instruction.
    check_int("T9 publications counted", longint'(perf_publish), 7);
    // Squashed passes: T3, T4, the pending version T5 leaves for its own kill, T6's last start, and
    // T10's reload. Five, and the count is the check that a kill never publishes.
    check_int("T9 rollbacks counted", longint'(perf_rollback), 5);
    // Three write-backs: T5's explicit one (acc1 leaving slot 0), T8's implicit one and T10's, where
    // the start had to make room. All three name a committed version and none of them the pass asking.
    check_int("T9 evictions counted", longint'(perf_evict), 3);
    check_int("T9 auto-reloads counted", longint'(perf_reload), 1);
    check_bit("T9 the unit is idle at the end", pending, 1'b0);

    // ---------------------------------------------------------------- T11 zero over resident
    // A zeroed acquire over a resident accumulator replaces the base but must not consume the old
    // committed version: while it runs, the map still names the old slot; a squash drops only the
    // new working slot; and at commit the old slot is released. The leak this catches is the one
    // where the zero path read no shadow and therefore forgot to own it.
    do_reset;
    start_pass(3'd0, 1'b1, 1'b0, 1'b0, 4'd20, 16'h2001);   // acc0 resident in slot 0
    do_done(4'd20, 16'h2001);
    do_commit(4'd20, 16'h2001);
    expect_map("T11 acc0 resident", 3'd0, 1'b1, 1'b1, LOC_SH0);
    check_int("T11 one publication", longint'(perf_publish), 1);
    do_kill;

    start_pass(3'd0, 1'b1, 1'b0, 1'b1, 4'd21, 16'h2002);   // zero acquire over resident
    check_bit("T11 zero over resident reads no base", g_base_shadow, 1'b0);
    check_int("T11 ... and works in the other slot", longint'(g_dst_slot), 1);
    expect_map("T11 the old version stays mapped while zero runs", 3'd0, 1'b1, 1'b1, LOC_SH0);
    do_kill;
    check_int("T11 zero rollback counted", longint'(perf_rollback), 1);
    expect_map("T11 zero rollback preserves the old version", 3'd0, 1'b1, 1'b1, LOC_SH0);

    // The next pass must still find slot 0 as the base and slot 1 as the destination: both slots
    // were maintained across the rollback and neither leaked.
    start_pass(3'd0, 1'b0, 1'b0, 1'b0, 4'd22, 16'h2003);
    check_bit("T11 the next resident pass still reads a shadow", g_base_shadow, 1'b1);
    check_int("T11 ... slot 0", longint'(g_base_slot), 0);
    check_int("T11 ... into slot 1", longint'(g_dst_slot), 1);
    do_kill;
    check_int("T11 second rollback counted", longint'(perf_rollback), 2);

    // Commit a zero acquire over the resident accumulator. The map moves to slot 1 and the old
    // slot 0 must be released in the same cycle: a cold acquire of another accumulator has to find
    // it free with no eviction. That probe is the explicit leak check.
    start_pass(3'd0, 1'b1, 1'b0, 1'b1, 4'd23, 16'h2004);
    do_done(4'd23, 16'h2004);
    do_commit(4'd23, 16'h2004);
    expect_map("T11 zero acquire committed acc0", 3'd0, 1'b1, 1'b1, LOC_SH1);
    check_int("T11 second publication", longint'(perf_publish), 2);
    arm_start(3'd1, 1'b1, 1'b0, 1'b0, 4'd24, 16'h2005);
    check_bit("T11 the old slot was released at commit", start_ready, 1'b1);
    check_bit("T11 ... with no eviction needed", evict_valid, 1'b0);
    wait_start;
    check_int("T11 ... and is the destination", longint'(g_dst_slot), 0);
    do_kill;
    check_int("T11 third rollback counted", longint'(perf_rollback), 3);

    // Zero-store over resident, squashed: same ownership rule, and the old version must still be
    // visible and in the same slot.
    start_pass(3'd0, 1'b1, 1'b1, 1'b1, 4'd25, 16'h2006);
    check_bit("T11 zero-store over resident reads no base", g_base_shadow, 1'b0);
    expect_map("T11 old version mapped while zero-store runs", 3'd0, 1'b1, 1'b1, LOC_SH1);
    do_kill;
    check_int("T11 fourth rollback counted", longint'(perf_rollback), 4);
    expect_map("T11 zero-store rollback preserves old version", 3'd0, 1'b1, 1'b1, LOC_SH1);

    // Commit it: a store publishes SRAM and frees both the working and old slots.
    start_pass(3'd0, 1'b1, 1'b1, 1'b1, 4'd26, 16'h2007);
    do_done(4'd26, 16'h2007);
    do_commit(4'd26, 16'h2007);
    expect_map("T11 zero-store over resident published SRAM", 3'd0, 1'b1, 1'b0, LOC_SRAM);
    check_int("T11 third publication", longint'(perf_publish), 3);
    // Both slots free: a cold zero-store (which still preserves the old SRAM tile) needs two and
    // must be accepted without an eviction.
    arm_start(3'd2, 1'b1, 1'b1, 1'b1, 4'd27, 16'h2008);
    check_bit("T11 zero-store commit freed both slots", start_ready, 1'b1);
    check_bit("T11 ... no eviction requested", evict_valid, 1'b0);
    wait_start;
    check_bit("T11 a cold zero-store still preserves the old base", g_preserve_base, 1'b1);
    check_int("T11 ... in one slot", longint'(g_base_slot), 1);
    check_int("T11 ... and computes in the other", longint'(g_dst_slot), 0);
    expect_map("T11 cold zero-store map stays on the old SRAM base", 3'd2, 1'b1, 1'b0, LOC_SRAM);
    do_base_saved;
    expect_map("T11 cold zero-store promoted the old base", 3'd2, 1'b1, 1'b1, LOC_SH1);
    do_done(4'd27, 16'h2008);
    do_commit(4'd27, 16'h2008);
    expect_map("T11 cold zero-store committed", 3'd2, 1'b1, 1'b0, LOC_SRAM);
    check_bit("T11 idle after the zero group", pending, 1'b0);
    check_int("T11 no evictions in the zero group", longint'(perf_evict), 0);

    // ---------------------------------------------------------------- T12 cold-store preservation
    // A cold store overwrites the only complete copy in SRAM, so the map allocates a preserve slot
    // and the block copies the old tile there first. The map must keep naming SRAM until the copy
    // is complete, then name the preserve slot while the pass is still pending; readback during the
    // pending window therefore sees the old committed tile, never the partial destination.
    do_reset;
    start_pass(3'd3, 1'b1, 1'b1, 1'b0, 4'd30, 16'h3001);
    check_bit("T12 a cold store asks for a preserve slot", g_preserve_base, 1'b1);
    check_bit("T12 ... and reads no shadow", g_base_shadow, 1'b0);
    check_int("T12 ... preserve copy in slot 1", longint'(g_base_slot), 1);
    check_int("T12 ... destination in slot 0", longint'(g_dst_slot), 0);
    check_bit("T12 pending before the copy", pending && !pending_ready, 1'b1);
    expect_map("T12 readback before base_saved is SRAM", 3'd3, 1'b1, 1'b0, LOC_SRAM);
    do_base_saved;
    check_bit("T12 still pending after base_saved", pending, 1'b1);
    expect_map("T12 readback during pending names the old copy", 3'd3, 1'b1, 1'b1, LOC_SH1);
    do_kill;
    check_bit("T12 kill after promotion drops the pending pass", pending, 1'b0);
    expect_map("T12 the promoted old version survives the kill", 3'd3, 1'b1, 1'b1, LOC_SH1);
    check_int("T12 one rollback", longint'(perf_rollback), 1);
    // The accumulated value is still recoverable in slot 1, and the next pass reads it as a base.
    start_pass(3'd3, 1'b0, 1'b0, 1'b0, 4'd31, 16'h3002);
    check_bit("T12 the next pass finds the preserved version", g_base_shadow, 1'b1);
    check_int("T12 ... in slot 1", longint'(g_base_slot), 1);
    check_int("T12 ... and writes slot 0", longint'(g_dst_slot), 0);
    do_kill;
    check_int("T12 second rollback", longint'(perf_rollback), 2);

    // Drain it home: a resident store commits SRAM and releases both slots.
    start_pass(3'd3, 1'b1, 1'b1, 1'b0, 4'd32, 16'h3003);
    check_bit("T12 a resident store needs no preserve copy", g_preserve_base, 1'b0);
    check_bit("T12 ... and reads the shadow", g_base_shadow, 1'b1);
    do_done(4'd32, 16'h3003);
    do_commit(4'd32, 16'h3003);
    expect_map("T12 resident store published SRAM", 3'd3, 1'b1, 1'b0, LOC_SRAM);
    check_int("T12 one publication", longint'(perf_publish), 1);

    // A cold store killed before its copy was promoted must release both slots again; the old
    // version is still in SRAM so the map stays SRAM. A second cold store must be allocatable with
    // no eviction, which is the leak check.
    start_pass(3'd4, 1'b1, 1'b1, 1'b0, 4'd33, 16'h3004);
    check_bit("T12 second cold store preserves", g_preserve_base, 1'b1);
    do_kill;
    check_int("T12 third rollback", longint'(perf_rollback), 3);
    expect_map("T12 unpromoted cold-store kill leaves SRAM mapping", 3'd4, 1'b1, 1'b0, LOC_SRAM);
    arm_start(3'd4, 1'b1, 1'b1, 1'b0, 4'd34, 16'h3005);
    check_bit("T12 both slots were released by the unpromoted kill", start_ready, 1'b1);
    check_bit("T12 ... with no eviction", evict_valid, 1'b0);
    wait_start;
    do_base_saved;
    do_done(4'd34, 16'h3005);
    do_commit(4'd34, 16'h3005);
    expect_map("T12 cold store committed SRAM", 3'd4, 1'b1, 1'b0, LOC_SRAM);
    check_int("T12 second publication", longint'(perf_publish), 2);
    check_int("T12 no evictions in the preserve group", longint'(perf_evict), 0);
    check_int("T12 no reloads in the preserve group", longint'(perf_reload), 0);

    // ---------------------------------------------------------------- T13 protocol precedence
    // Commit and kill on the same edge: retirement publication wins, the pending version is
    // published, and the squash does not count as a rollback of a committed result.
    do_reset;
    start_pass(3'd0, 1'b1, 1'b0, 1'b0, 4'd40, 16'h4001);
    do_done(4'd40, 16'h4001);
    do_kill_commit(4'd40, 16'h4001);
    expect_map("T13 commit wins over a same-cycle kill", 3'd0, 1'b1, 1'b1, LOC_SH0);
    check_bit("T13 pending cleared by the commit/kill edge", pending, 1'b0);
    check_int("T13 one publication", longint'(perf_publish), 1);
    check_int("T13 no rollback counted for the committed pass", longint'(perf_rollback), 0);

    // Done and commit on the same edge: the pass was not ready before the edge, but the completion
    // and retirement arrive together and must publish directly instead of dropping the commit.
    start_pass(3'd0, 1'b0, 1'b0, 1'b0, 4'd41, 16'h4002);
    check_int("T13 second pass works in slot 1", longint'(g_dst_slot), 1);
    do_done_commit(4'd41, 16'h4002);
    expect_map("T13 done+commit publishes on the same edge", 3'd0, 1'b1, 1'b1, LOC_SH1);
    check_bit("T13 pending cleared by done+commit", pending, 1'b0);
    check_int("T13 second publication", longint'(perf_publish), 2);
    check_int("T13 still no rollbacks", longint'(perf_rollback), 0);

    // A reload is counted when a pass without load finds its accumulator in SRAM; a pass that
    // explicitly asked to load does not count. Kill with no pending version must not roll back.
    start_pass(3'd1, 1'b0, 1'b0, 1'b0, 4'd42, 16'h4003);
    check_bit("T13 cold no-load pass is a reload", g_auto_reload, 1'b1);
    check_int("T13 one reload counted", longint'(perf_reload), 1);
    do_kill;
    check_int("T13 rollback counted for that pending pass", longint'(perf_rollback), 1);
    do_kill;
    check_int("T13 an idle kill does not roll back", longint'(perf_rollback), 1);
    start_pass(3'd2, 1'b1, 1'b0, 1'b0, 4'd43, 16'h4004);
    check_bit("T13 an explicit load is not a reload", g_auto_reload, 1'b0);
    do_kill;
    check_int("T13 reload count unchanged by an explicit load", longint'(perf_reload), 1);

    // ---------------------------------------------------------------- T14 repeated eviction stress
    // 1024 pseudo-random operations over all eight accumulators, including zero acquires over
    // resident state, zero stores, cold stores with preserve promotion and rollback at every point
    // the map permits. The software reference model owns the architectural mapping and all four
    // counters; the DUT must agree on every mapping, every victim and every count. This is the
    // long-run slot-leak and eviction-path differential the short scenarios cannot be.
    do_reset;
    model_reset;
    quiet = 1'b1;
    begin
      int unsigned rng;
      int unsigned touched;
      rng     = 32'h51A7C0DE;
      touched = 0;
      for (int unsigned iter = 0; iter < 1024; iter++) begin
        int unsigned kind;
        logic [2:0] aid;
        logic ld, st, z;
        logic [IDX_W-1:0] iidx;
        logic [XID_W-1:0] ixid;
        // A small deterministic LCG; the low bits are used for kind and accumulator and are mixed
        // by the multiply-add, so successive operations are not correlated with slot parity.
        rng  = (rng * 32'd1664525) + 32'd1013904223;
        kind = int'(rng[31:24]) % 9;
        aid  = 3'(rng[23:21]);
        touched = touched | (32'd1 << aid);
        iidx = IDX_W'(iter);
        ixid = XID_W'(32'h0000A000 + iter + 1);
        ld = 1'b0;
        st = 1'b0;
        z  = 1'b0;
        case (kind)
          0: begin ld = 1'b1; st = 1'b0; z = 1'b0; end
          1: begin ld = 1'b0; st = 1'b0; z = 1'b0; end
          2: begin ld = 1'b1; st = 1'b1; z = 1'b0; end
          3: begin ld = 1'b0; st = 1'b1; z = 1'b0; end
          4: begin ld = 1'b1; st = 1'b0; z = 1'b1; end
          5: begin ld = 1'b1; st = 1'b1; z = 1'b1; end
          6: begin ld = 1'b1; st = 1'b0; z = 1'b0; end   // done then kill
          7: begin ld = 1'b0; st = 1'b0; z = 1'b0; end   // kill before done
          default: begin ld = 1'b1; st = 1'b1; z = 1'b0; end // cold promote then kill
        endcase
        model_start($sformatf("T14[%0d]", iter), aid, ld, st, z, iidx, ixid);
        check_bit($sformatf("T14[%0d] pending after start", iter), pending, 1'b1);
        check_int($sformatf("T14[%0d] reload count after start", iter),
                  longint'(perf_reload), longint'(m_reload));
        if (kind <= 5) begin
          // Complete and publish. A cold store promotes its old-version copy first; non-store
          // passes do not need that pulse even when cold (the old SRAM home is untouched).
          if (g_preserve_base) begin
            do_base_saved;
            m_loc[aid]   = slot_to_loc(g_base_slot);
            m_dirty[aid] = 1'b1;
          end
          do_done(iidx, ixid);
          do_commit(iidx, ixid);
          m_pending = 1'b0;
          m_publish = m_publish + 1;
          if (st) begin
            m_loc[aid]   = LOC_SRAM;
            m_dirty[aid] = 1'b0;
          end else begin
            m_loc[aid]   = slot_to_loc(g_dst_slot);
            m_dirty[aid] = 1'b1;
          end
        end else if (kind == 6) begin
          if (g_preserve_base) begin
            do_base_saved;
            m_loc[aid]   = slot_to_loc(g_base_slot);
            m_dirty[aid] = 1'b1;
          end
          do_done(iidx, ixid);
          do_kill;
          m_pending  = 1'b0;
          m_rollback = m_rollback + 1;
        end else if (kind == 7) begin
          if (g_preserve_base) begin
            do_base_saved;
            m_loc[aid]   = slot_to_loc(g_base_slot);
            m_dirty[aid] = 1'b1;
          end
          do_kill;
          m_pending  = 1'b0;
          m_rollback = m_rollback + 1;
        end else begin
          // Store pass killed before or after the old-version copy is promoted: either way the old
          // committed version must survive, and the model already placed it at the right place.
          if (g_preserve_base) begin
            if (rng[20]) begin
              do_base_saved;
              m_loc[aid]   = slot_to_loc(g_base_slot);
              m_dirty[aid] = 1'b1;
            end
          end
          do_done(iidx, ixid);
          do_kill;
          m_pending  = 1'b0;
          m_rollback = m_rollback + 1;
        end
        check_bit($sformatf("T14[%0d] pending clear after operation", iter), pending, 1'b0);
        expect_map($sformatf("T14[%0d] acc%0d", iter, aid), aid,
                   m_valid[aid], m_dirty[aid], m_loc[aid]);
        if ((iter % 64) == 63) begin
          check_model_counters($sformatf("T14[%0d] counters", iter));
          check_model_map($sformatf("T14[%0d] full map", iter));
        end
      end
      check_model_counters("T14 final counters");
      check_model_map("T14 final full map");
      check_int("T14 all eight accumulators exercised", longint'(touched), longint'(32'hFF));
      // The point of the stress is that the eviction path is actually exercised, not avoided by a
      // lucky seed: a run with too few slots should write back far more than a handful of times.
      check_bit("T14 eviction path exercised dozens of times", (perf_evict >= 32'd32), 1'b1);
      check_bit("T14 reload path exercised", (perf_reload > 0), 1'b1);
      check_bit("T14 rollback path exercised", (perf_rollback > 0), 1'b1);
    end
    quiet = 1'b0;

    // ---------------------------------------------------------------- T15 source pin and eviction
    // The bridge pins the accumulator it is reading. A start that needs a slot must not choose the
    // pinned accumulator as the victim even when it is the first candidate the policy would pick.
    do_reset;
    start_pass(3'd0, 1'b1, 1'b0, 1'b0, 4'd50, 16'h5001);
    do_done(4'd50, 16'h5001);
    do_commit(4'd50, 16'h5001);      // acc0 resident in slot 0
    expect_map("T15 acc0 resident in slot0", 3'd0, 1'b1, 1'b1, LOC_SH0);
    start_pass(3'd1, 1'b1, 1'b0, 1'b0, 4'd51, 16'h5002);
    do_done(4'd51, 16'h5002);
    do_commit(4'd51, 16'h5002);      // acc1 resident in slot 1
    expect_map("T15 acc1 resident in slot1", 3'd1, 1'b1, 1'b1, LOC_SH1);
    pin_valid = 1'b1;
    pin_id    = 3'd0;
    #0;
    arm_start(3'd4, 1'b1, 1'b0, 1'b0, 4'd52, 16'h5003);
    check_bit("T15 a third resident needs an eviction", start_ready, 1'b0);
    check_bit("T15 an eviction is requested", evict_valid, 1'b1);
    check_int("T15 the pinned accumulator is not the victim", longint'(evict_id), 1);
    check_int("T15 ... the unpinned slot is selected", longint'(evict_slot), 1);
    // Let the combinational request latch before acknowledging it: an ack on the offering edge
    // is consumed by the latch branch, not the completion branch (the same convention as T5).
    @(negedge clk);
    #0;
    do_ack;
    check_bit("T15 the waiting start is now accepted", start_ready, 1'b1);
    wait_start;
    check_int("T15 the start takes the freed slot", longint'(g_dst_slot), 1);
    expect_map("T15 the pinned accumulator never moved", 3'd0, 1'b1, 1'b1, LOC_SH0);
    do_kill;
    pin_valid = 1'b0;

    // ---------------------------------------------------------------- T16 flush materialization
    // A bridge flush of a resident accumulator writes its rows home and then tells the map the
    // SRAM copy is authoritative. The mapping becomes clean SRAM and the shadow slot is released.
    do_reset;
    start_pass(3'd2, 1'b1, 1'b0, 1'b0, 4'd60, 16'h6001);
    do_done(4'd60, 16'h6001);
    do_commit(4'd60, 16'h6001);
    expect_map("T16 acc2 resident before flush", 3'd2, 1'b1, 1'b1, LOC_SH0);
    pin_valid     = 1'b1;
    pin_id        = 3'd2;
    flush_start_valid = 1'b1;
    flush_start_id    = 3'd2;
    #0;
    check_bit("T16 a shadow flush reserves a free home", flush_start_ready, 1'b1);
    check_int("T16 ... the freed home is reused", longint'(flush_home), 2);
    @(negedge clk);
    flush_start_valid = 1'b0;
    #0;
    flush_done    = 1'b1;
    flush_done_id = 3'd2;
    @(negedge clk);
    flush_done    = 1'b0;
    #0;
    expect_map("T16 flush made the SRAM home committed and clean", 3'd2, 1'b1, 1'b0, LOC_SRAM);
    check_int("T16 flush publications do not follow the retire counter", longint'(perf_publish), 1);
    check_bit("T16 flush does not leave a pending version", pending, 1'b0);
    pin_valid = 1'b0;
    arm_start(3'd3, 1'b1, 1'b0, 1'b0, 4'd61, 16'h6002);
    check_bit("T16 the flushed accumulator's slot was released", start_ready, 1'b1);
    check_bit("T16 ... with no eviction needed", evict_valid, 1'b0);
    wait_start;
    check_int("T16 the released slot is the destination", longint'(g_dst_slot), 0);
    do_kill;

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_mx_tilemap: %0d failure(s)", errors);
    $finish;
  end

  // A bench that waits forever reads as a tool problem; this turns it into a failure with a name.
  initial begin
    #200000;
    $fatal(1, "tb_sxrv_mx_tilemap: watchdog (checks=%0d errors=%0d)", checks, errors);
  end

endmodule
