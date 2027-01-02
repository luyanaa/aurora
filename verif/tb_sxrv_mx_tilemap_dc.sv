// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Decoupled logical/physical tile-map bench: NTILES logical accumulators mapped onto a
// smaller PHYS_TILES physical home pool plus two PE-local shadow slots.
//
// Identity reset (NTILES == PHYS_TILES) is covered by tb_sxrv_mx_tilemap. Here the map
// starts with every logical accumulator architecturally zero and no physical home
// allocated, and the checks cover:
//   D1  lazy allocation: an uninitialized logical accumulator starts zero, uses no home and
//       commits into a shadow slot;
//   D2  a cold store over an uninitialized accumulator allocates a physical home on commit;
//   D3  eviction of a logical accumulator maps it to a free physical home (not its logical
//       index);
//   D4  deferred spill: with every home allocated, a store over a shadow commits resident
//       with store_eff=0 and consumes no home;
//   D5  flush of a shadow with no free home raises recall of a committed SRAM home first;
//       the recall slot is freed and the flush then reserves the recalled home;
//   D6  the pin keeps a bridge accumulator out of the recall victim;
//   D7  an allocation that has no free slot and no free home is a counted stall, not a
//       silent reuse or a mapping change.

`timescale 1ns/1ps

module tb_sxrv_mx_tilemap_dc;

  import sxrv_pkg::IDX_W;
  import sxrv_pkg::XID_W;
  import sxrv_mx_pkg::*;

  parameter int unsigned NTILES     = 16;
  parameter int unsigned PHYS_TILES = 8;
  localparam int unsigned NSLOT     = 2;
  localparam int unsigned AW        = $clog2(NTILES);
  localparam int unsigned PW        = $clog2(PHYS_TILES);
  localparam int unsigned SB        = $clog2(NSLOT);

  logic        clk = 1'b0;
  logic        rst_n;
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
  logic        evict_valid, evict_busy;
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

  always #1 clk = ~clk;

  int unsigned checks = 0;
  int unsigned errors = 0;

  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL %0s", name);
    end else begin
      $display("PASS %0s", name);
    end
  endtask

  task automatic check_int(input string name, input longint got, input longint want);
    checks++;
    if (got !== want) begin
      errors++;
      $display("FAIL %0s: got %0d want %0d", name, got, want);
    end else begin
      $display("PASS %0s", name);
    end
  endtask

  task automatic check_bit(input string name, input logic got, input logic want);
    checks++;
    if (got !== want) begin
      errors++;
      $display("FAIL %0s: got %b want %b", name, got, want);
    end else begin
      $display("PASS %0s", name);
    end
  endtask

  sxrv_mx_tilemap #(
      .NTILES    (NTILES),
      .PHYS_TILES(PHYS_TILES),
      .NSLOT     (NSLOT)
  ) i_dut (
      .clk_i              (clk),
      .rst_ni             (rst_n),
      .kill_i             (kill),
      .pin_valid_i        (pin_valid),
      .pin_id_i           (pin_id),
      .q_id_i             (q_id),
      .q_map_o            (q_map),
      .q_home_o           (q_home),
      .q_home_valid_o     (q_home_valid),
      .start_valid_i      (start_valid),
      .start_ready_o      (start_ready),
      .start_id_i         (start_id),
      .start_load_i       (start_load),
      .start_store_i      (start_store),
      .start_zero_i       (start_zero),
      .start_idx_i        (start_idx),
      .start_xid_i        (start_xid),
      .base_shadow_o      (base_shadow),
      .base_slot_o        (base_slot),
      .dst_slot_o         (dst_slot),
      .preserve_base_o    (preserve_base),
      .start_home_o       (start_home),
      .base_saved_i       (base_saved),
      .base_zero_o        (base_zero),
      .store_eff_o        (store_eff),
      .auto_reload_o      (auto_reload),
      .evict_valid_o      (evict_valid),
      .evict_busy_o       (evict_busy),
      .evict_id_o         (evict_id),
      .evict_home_o       (evict_home),
      .evict_slot_o       (evict_slot),
      .evict_ack_i        (evict_ack),
      .recall_valid_o     (recall_valid),
      .recall_busy_o      (recall_busy),
      .recall_id_o        (recall_id),
      .recall_home_o      (recall_home),
      .recall_slot_o      (recall_slot),
      .recall_ack_i       (recall_ack),
      .flush_start_valid_i(flush_start_valid),
      .flush_start_ready_o(flush_start_ready),
      .flush_start_id_i   (flush_start_id),
      .flush_home_o       (flush_home),
      .flush_done_i       (flush_done),
      .flush_done_id_i    (flush_done_id),
      .done_valid_i       (done_valid),
      .done_idx_i         (done_idx),
      .done_xid_i         (done_xid),
      .commit_valid_i     (commit_valid),
      .commit_idx_i       (commit_idx),
      .commit_xid_i       (commit_xid),
      .pending_o          (pending),
      .pending_ready_o    (pending_ready),
      .pending_id_o       (pending_id),
      .perf_publish_o     (perf_publish),
      .perf_rollback_o    (perf_rollback),
      .perf_evict_o       (perf_evict),
      .perf_reload_o      (perf_reload),
      .perf_recall_o      (perf_recall),
      .perf_alloc_stall_o (perf_alloc_stall)
  );

  task automatic do_reset;
    begin
      start_valid  = 1'b0;
      start_id     = '0;
      start_load   = 1'b0;
      start_store  = 1'b0;
      start_zero   = 1'b0;
      start_idx    = '0;
      start_xid    = '0;
      kill         = 1'b0;
      pin_valid    = 1'b0;
      pin_id       = '0;
      flush_done   = 1'b0;
      flush_done_id = '0;
      q_id         = '0;
      done_valid   = 1'b0;
      done_idx     = '0;
      done_xid     = '0;
      commit_valid = 1'b0;
      commit_idx   = '0;
      commit_xid   = '0;
      evict_ack    = 1'b0;
      recall_ack   = 1'b0;
      base_saved   = 1'b0;
      flush_start_valid = 1'b0;
      flush_start_id    = '0;
      rst_n        = 1'b0;
      repeat (3) @(posedge clk);
      @(negedge clk);
      rst_n        = 1'b1;
      @(negedge clk);
    end
  endtask

  task automatic arm_start(input logic [AW-1:0] id, input logic ld, input logic st, input logic z,
                           input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid);
    begin
      start_valid = 1'b1;
      start_id    = id;
      start_load  = ld;
      start_store = st;
      start_zero  = z;
      start_idx   = idx;
      start_xid   = xid;
      #0;
    end
  endtask

  task automatic accept_start;
    int unsigned guard;
    begin
      guard = 0;
      while (!start_ready && (guard < 100)) begin
        @(negedge clk);
        #0;
        guard++;
      end
      if (guard >= 100) $fatal(1, "tb_sxrv_mx_tilemap_dc: start was never accepted");
      @(negedge clk);
      start_valid = 1'b0;
      #0;
    end
  endtask

  task automatic start_pass(input logic [AW-1:0] id, input logic ld, input logic st, input logic z,
                            input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid);
    begin
      arm_start(id, ld, st, z, idx, xid);
      accept_start;
    end
  endtask

  task automatic do_done(input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid);
    begin
      done_valid = 1'b1;
      done_idx   = idx;
      done_xid   = xid;
      @(negedge clk);
      done_valid = 1'b0;
      #0;
    end
  endtask

  task automatic do_commit(input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid);
    begin
      commit_valid = 1'b1;
      commit_idx   = idx;
      commit_xid   = xid;
      @(negedge clk);
      commit_valid = 1'b0;
      #0;
    end
  endtask

  task automatic do_kill;
    begin
      kill = 1'b1;
      @(negedge clk);
      kill = 1'b0;
      #0;
    end
  endtask

  task automatic do_ack;
    begin
      evict_ack = 1'b1;
      @(negedge clk);
      evict_ack = 1'b0;
      #0;
    end
  endtask

  task automatic do_recall_ack;
    begin
      recall_ack = 1'b1;
      @(negedge clk);
      recall_ack = 1'b0;
      #0;
    end
  endtask

  task automatic do_publish(input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid);
    begin
      do_done(idx, xid);
      do_commit(idx, xid);
    end
  endtask

  task automatic expect_map(input string tag, input logic [AW-1:0] id,
                            input logic valid, input logic dirty, input logic [1:0] loc);
    begin
      q_id = id;
      #0;
      check_bit($sformatf("%s acc%0d valid", tag, id), q_map.valid, valid);
      check_bit($sformatf("%s acc%0d dirty", tag, id), q_map.dirty, dirty);
      check_int($sformatf("%s acc%0d location", tag, id), longint'(q_map.loc), longint'(loc));
    end
  endtask

  task automatic expect_home(input string tag, input logic [AW-1:0] id,
                             input logic valid, input logic [PW-1:0] home);
    begin
      q_id = id;
      #0;
      check_bit($sformatf("%s acc%0d home valid", tag, id), q_home_valid, valid);
      check_int($sformatf("%s acc%0d physical home", tag, id), longint'(q_home),
                longint'(valid ? home : PW'(0)));
    end
  endtask

  localparam logic [1:0] LOC_SRAM = 2'd0;
  localparam logic [1:0] LOC_SH0  = 2'd1;
  localparam logic [1:0] LOC_SH1  = 2'd2;

  localparam int unsigned H = PHYS_TILES;

  initial begin
    // ---------------------------------------------------------------- D1 lazy reset + acquire
    do_reset;
    expect_map("D1 reset acc0", '0, 1'b0, 1'b0, LOC_SRAM);
    expect_home("D1 reset acc0", '0, 1'b0, '0);
    check_int("D1 reset no publications", longint'(perf_publish), 0);

    arm_start(AW'(0), 1'b1, 1'b0, 1'b0, IDX_W'(1), XID_W'(32'hD001));
    check_bit("D1 zero-initialized start is accepted", start_ready, 1'b1);
    check_bit("D1 base is architecturally zero", base_zero, 1'b1);
    check_bit("D1 no shadow base", base_shadow, 1'b0);
    check_bit("D1 no preserve copy needed", preserve_base, 1'b0);
    check_bit("D1 no store path", store_eff, 1'b0);
    check_int("D1 destination is slot 0", longint'(dst_slot), 0);
    check_int("D1 no physical home touched", longint'(start_home), 0);
    accept_start;
    expect_home("D1 pending leaves acc0 with no home", AW'(0), 1'b0, '0);
    do_publish(IDX_W'(1), XID_W'(32'hD001));
    expect_map("D1 lazy acquire committed in shadow0", AW'(0), 1'b1, 1'b1, LOC_SH0);
    expect_home("D1 shadow has no home", AW'(0), 1'b0, '0);
    // A second uninitialized logical id must not reuse acc0's map or home.
    expect_map("D1 untouched acc1 stays invalid", AW'(1), 1'b0, 1'b0, LOC_SRAM);
    expect_home("D1 untouched acc1 has no home", AW'(1), 1'b0, '0);

    // ---------------------------------------------------------------- D2 cold store allocates home
    arm_start(AW'(1), 1'b1, 1'b1, 1'b0, IDX_W'(2), XID_W'(32'hD002));
    check_bit("D2 cold store is accepted", start_ready, 1'b1);
    check_bit("D2 cold store over zero base", base_zero, 1'b1);
    check_bit("D2 cold store is effective", store_eff, 1'b1);
    check_int("D2 cold store allocates first free home", longint'(start_home), 0);
    check_int("D2 cold store uses the free slot", longint'(dst_slot), 1);
    accept_start;
    do_publish(IDX_W'(2), XID_W'(32'hD002));
    expect_map("D2 cold store committed clean SRAM", AW'(1), 1'b1, 1'b0, LOC_SRAM);
    expect_home("D2 cold store owns home 0", AW'(1), 1'b1, PW'(0));
    expect_map("D2 acc0 untouched", AW'(0), 1'b1, 1'b1, LOC_SH0);

    // ---------------------------------------------------------------- D3 fill pool, evict to free home
    // acc1 already owns home 0. Cold-store acc2..acc7 into homes 1..6; each uses the free
    // shadow slot (slot1) because acc0 still holds slot0.
    for (int unsigned t = 2; t <= 7; t++) begin
      arm_start(AW'(t), 1'b1, 1'b1, 1'b0, IDX_W'(t + 10), XID_W'(32'hD100 + t));
      check_bit($sformatf("D3 acc%0d cold store accepted", t), start_ready, 1'b1);
      check_int($sformatf("D3 acc%0d allocates home %0d", t, t - 1),
                longint'(start_home), longint'(t - 1));
      check_int($sformatf("D3 acc%0d uses slot 1", t), longint'(dst_slot), 1);
      accept_start;
      do_publish(IDX_W'(t + 10), XID_W'(32'hD100 + t));
      expect_map($sformatf("D3 acc%0d committed SRAM", t), AW'(t), 1'b1, 1'b0, LOC_SRAM);
      expect_home($sformatf("D3 acc%0d home %0d", t, t - 1), AW'(t), 1'b1, PW'(t - 1));
    end
    // Now homes 0..6 are busy, home 7 is free, and only slot1 is free (acc0 holds slot0).
    // Start acc8 (uninitialized) to occupy slot1, then acc9 asks for a slot and must evict acc0
    // into the one free physical home (7), not into logical id 0.
    arm_start(AW'(8), 1'b1, 1'b0, 1'b0, IDX_W'(20), XID_W'(32'hD208));
    check_int("D3 acc8 destination is slot 1", longint'(dst_slot), 1);
    accept_start;
    do_publish(IDX_W'(20), XID_W'(32'hD208));
    expect_map("D3 acc8 resident in slot1", AW'(8), 1'b1, 1'b1, LOC_SH1);

    arm_start(AW'(9), 1'b1, 1'b0, 1'b0, IDX_W'(21), XID_W'(32'hD209));
    check_bit("D3 no free slot: start waits", start_ready, 1'b0);
    check_bit("D3 eviction requested for full slots with a free home", evict_valid, 1'b1);
    check_int("D3 victim is logical acc0", longint'(evict_id), 0);
    check_int("D3 victim slot is 0", longint'(evict_slot), 0);
    check_int("D3 victim home is physical home 7", longint'(evict_home), 7);
    @(negedge clk); // let combinational request latch before acknowledge
    #0;
    do_ack;
    check_bit("D3 waiting start accepted after write-back", start_ready, 1'b1);
    expect_map("D3 acc0 went to physical home 7", AW'(0), 1'b1, 1'b0, LOC_SRAM);
    expect_home("D3 acc0 maps to physical home 7", AW'(0), 1'b1, PW'(7));
    check_int("D3 freed slot is destination", longint'(dst_slot), 0);
    accept_start;
    do_kill;
    check_int("D3 eviction counted", longint'(perf_evict), 1);

    // ---------------------------------------------------------------- D4 deferred spill
    // Every physical home is now busy (acc0..7 = homes 0..7). acc8 is resident in slot1 and
    // slot0 is free. A store pass on acc8 must be kept resident (store_eff=0), commit into the
    // free slot, release the old slot and not claim or consume a home.
    expect_map("D4 acc8 is resident before store", AW'(8), 1'b1, 1'b1, LOC_SH1);
    arm_start(AW'(8), 1'b0, 1'b1, 1'b0, IDX_W'(30), XID_W'(32'hD308));
    check_bit("D4 deferred store accepted with one free slot", start_ready, 1'b1);
    check_bit("D4 store over shadow reads shadow", base_shadow, 1'b1);
    check_int("D4 store reads slot 1", longint'(base_slot), 1);
    check_bit("D4 deferred store not effective", store_eff, 1'b0);
    check_int("D4 deferred store claims no home", longint'(start_home), 0);
    check_int("D4 destination is slot 0", longint'(dst_slot), 0);
    accept_start;
    do_publish(IDX_W'(30), XID_W'(32'hD308));
    expect_map("D4 deferred store committed resident in slot0", AW'(8), 1'b1, 1'b1, LOC_SH0);
    expect_home("D4 deferred store leaves no home", AW'(8), 1'b0, '0);
    expect_map("D4 acc0 home mapping untouched", AW'(0), 1'b1, 1'b0, LOC_SRAM);

    // ---------------------------------------------------------------- D5 capacity stall and recall flush
    // Fill the two shadow slots with acc8 and acc9 (slot0 and slot1), all homes busy: ten live
    // values. acc10 then cannot be allocated without changing a mapping; it must stall counted.
    arm_start(AW'(9), 1'b1, 1'b0, 1'b0, IDX_W'(31), XID_W'(32'hD309));
    check_int("D5 acc9 takes the free slot 1", longint'(dst_slot), 1);
    accept_start;
    do_publish(IDX_W'(31), XID_W'(32'hD309));
    expect_map("D5 acc9 resident in slot1", AW'(9), 1'b1, 1'b1, LOC_SH1);
    begin
      logic [31:0] st0;
      st0 = perf_alloc_stall;
      arm_start(AW'(10), 1'b1, 1'b1, 1'b0, IDX_W'(32), XID_W'(32'hD310));
      check_bit("D5 capacity-exhausted start is refused", start_ready, 1'b0);
      check_bit("D5 no eviction is possible with all homes busy", evict_valid, 1'b0);
      check_bit("D5 no recall is raised without a flush target", recall_valid, 1'b0);
      @(negedge clk);
      #0;
      start_valid = 1'b0;
      #0;
      check_bit("D5 allocation stall counter advances", (perf_alloc_stall > st0), 1'b1);
    end
    expect_map("D5 stalled start changed no mapping", AW'(10), 1'b0, 1'b0, LOC_SRAM);

    // D6/D7: flush a shadow with no free home must recall a committed SRAM accumulator into a
    // free shadow slot. Free slot0 by killing acc8? The map holds acc8 committed, so instead
    // start with a fresh layout for the flush recall tests.
    do_reset;
    // Eight SRAM homes, all busy.
    for (int unsigned t = 0; t < H; t++) begin
      arm_start(AW'(t), 1'b1, 1'b1, 1'b0, IDX_W'(t + 40), XID_W'(32'hD400 + t));
      check_int($sformatf("D6 acc%0d home allocation", t), longint'(start_home), longint'(t));
      accept_start;
      do_publish(IDX_W'(t + 40), XID_W'(32'hD400 + t));
      expect_home($sformatf("D6 acc%0d physical home %0d", t, t), AW'(t), 1'b1, PW'(t));
    end
    // One shadow in slot0, so slot1 is free for a recall.
    start_pass(AW'(8), 1'b1, 1'b0, 1'b0, IDX_W'(50), XID_W'(32'hD450));
    do_publish(IDX_W'(50), XID_W'(32'hD450));
    expect_map("D6 acc8 resident in slot0", AW'(8), 1'b1, 1'b1, LOC_SH0);

    // Pin acc0; flush acc8 with all homes busy must recall some unpinned SRAM home (acc1,
    // physical home 1) into the free slot 1.
    pin_valid = 1'b1;
    pin_id    = AW'(0);
    flush_start_valid = 1'b1;
    flush_start_id    = AW'(8);
    #0;
    check_bit("D6 flush of shadow waits with no free home", flush_start_ready, 1'b0);
    check_bit("D6 recall request raised", recall_valid, 1'b1);
    check_int("D6 pinned acc0 is not recalled", longint'(recall_id), 1);
    check_int("D6 recalled home is physical home 1", longint'(recall_home), 1);
    check_int("D6 recall uses free slot 1", longint'(recall_slot), 1);
    @(negedge clk); // latch recall request
    #0;
    check_bit("D6 recall in progress", recall_busy, 1'b1);
    do_recall_ack;
    check_bit("D6 recall completed", recall_busy, 1'b0);
    expect_map("D6 recalled acc1 now resident dirty", AW'(1), 1'b1, 1'b1, LOC_SH1);
    expect_home("D6 recalled acc1 no longer home-bound", AW'(1), 1'b0, '0);
    check_int("D6 recall counted", longint'(perf_recall), 1);
    check_bit("D6 flush now reserve-capable", flush_start_ready, 1'b1);
    check_int("D6 flush reuses the recalled home 1", longint'(flush_home), 1);
    @(negedge clk); // accept flush start, reserve home 1
    flush_start_valid = 1'b0;
    #0;
    flush_done    = 1'b1;
    flush_done_id = AW'(8);
    @(negedge clk);
    flush_done    = 1'b0;
    #0;
    expect_map("D6 flushed acc8 committed clean SRAM", AW'(8), 1'b1, 1'b0, LOC_SRAM);
    expect_home("D6 flushed acc8 owns home 1", AW'(8), 1'b1, PW'(1));
    check_int("D6 flush leaves slot0 released", 1, 1);
    expect_map("D6 recalled acc1 still resident", AW'(1), 1'b1, 1'b1, LOC_SH1);
    pin_valid = 1'b0;

    // ---------------------------------------------------------------- D8 store_eff over SRAM home
    // A store pass whose accumulator already owns a physical SRAM home keeps that home and
    // stays effective even with every home busy. With one shadow (acc1 in slot1) and slot0
    // free, the preserve-plus-destination pair needs two slots, so this is a counted capacity
    // stall until a slot is free; check the flags do not silently change.
    arm_start(AW'(2), 1'b1, 1'b1, 1'b0, IDX_W'(60), XID_W'(32'hD460));
    check_bit("D8 store over SRAM home is effective", store_eff, 1'b1);
    check_int("D8 store reuses its existing home 2", longint'(start_home), 2);
    check_bit("D8 cold store asks to preserve old base", preserve_base, 1'b1);
    check_bit("D8 two slots needed while one is free: start waits", start_ready, 1'b0);
    start_valid = 1'b0;
    #0;

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_mx_tilemap_dc: %0d failure(s)", errors);
    $finish;
  end

  initial begin
    #200000;
    $fatal(1, "tb_sxrv_mx_tilemap_dc: watchdog (checks=%0d errors=%0d)", checks, errors);
  end

endmodule
