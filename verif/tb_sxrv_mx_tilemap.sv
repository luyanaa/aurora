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

  localparam int unsigned NTILES = 8;
  localparam int unsigned NSLOT  = 2;
  localparam int unsigned SB     = $clog2(NSLOT);

  logic        clk, rst_n;
  logic        kill;
  logic [2:0]  q_id;
  mx_tile_map_t q_map;
  logic        start_valid, start_ready;
  logic [2:0]  start_id;
  logic        start_load, start_store, start_zero;
  logic [IDX_W-1:0] start_idx;
  logic [XID_W-1:0] start_xid;
  logic        base_shadow;
  logic [SB-1:0] base_slot;
  logic [SB-1:0] dst_slot;
  logic        auto_reload;
  logic        evict_valid;
  logic [2:0]  evict_id;
  logic [SB-1:0] evict_slot;
  logic        evict_ack;
  logic        done_valid, commit_valid;
  logic [IDX_W-1:0] done_idx, commit_idx;
  logic [XID_W-1:0] done_xid, commit_xid;
  logic        pending, pending_ready;
  logic [2:0]  pending_id;
  logic [31:0] perf_publish, perf_rollback, perf_evict;

  sxrv_mx_tilemap #(
      .NTILES(NTILES),
      .NSLOT (NSLOT)
  ) i_dut (
      .clk_i           (clk),
      .rst_ni          (rst_n),
      .kill_i          (kill),
      .q_id_i          (q_id),
      .q_map_o         (q_map),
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
      .auto_reload_o   (auto_reload),
      .evict_valid_o   (evict_valid),
      .evict_id_o      (evict_id),
      .evict_slot_o    (evict_slot),
      .evict_ack_i     (evict_ack),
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
      .perf_evict_o    (perf_evict)
  );

  int unsigned checks;
  int unsigned errors;

  task automatic check_int(input string what, input longint got, input longint want);
    checks = checks + 1;
    if (got === want) begin
      $display("PASS %s", what);
    end else begin
      errors = errors + 1;
      $display("FAIL %s: got %0d want %0d", what, got, want);
    end
  endtask

  task automatic check_bit(input string what, input logic got, input logic want);
    checks = checks + 1;
    if (got === want) begin
      $display("PASS %s", what);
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

  task automatic do_ack;
    evict_ack = 1'b1;
    @(negedge clk);
    evict_ack = 1'b0;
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

  initial begin
    checks = 0;
    errors = 0;
    clk    = 1'b0;
    rst_n  = 1'b0;
    kill   = 1'b0;
    q_id   = 3'd0;
    start_valid = 1'b0;
    start_id    = 3'd0;
    start_load  = 1'b0;
    start_store = 1'b0;
    start_zero  = 1'b0;
    start_idx   = '0;
    start_xid   = '0;
    evict_ack   = 1'b0;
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
    check_bit("T9 the unit is idle at the end", pending, 1'b0);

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
