// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// tb_sxrv_groupscore - the element frontier, on its own.
//
// Thirty-two checks, in the order the rules appear in the module - plus the live set's two: a register
// with no entry is whole, and an entry reused by a second lifetime starts empty: in-order writes advance, the
// architectural registers start whole, a *dispatch* clears the register it owns, a reused register
// restarts at its first element, an out-of-order write does not jump the frontier, a second port can
// advance it when the first did not, a finish saturates, and a query is strictly past the element it
// names.
//
// The bench is deliberately small and directed: the module has three rules and no data path, and a
// random test over it would be a random test over a comparison. What it does need is the exact
// boundary behaviour - "the element the frontier points at" versus "the element before it" - and
// that is what the checks below pin.

`timescale 1ns / 1ps

module tb_sxrv_groupscore;

  localparam int unsigned PHYS    = 8;
  localparam int unsigned ARCH    = 4;
  localparam int unsigned ELEMS   = 8;
  localparam int unsigned PR_BITS = 4;
  localparam int unsigned NQ      = 4;
  // Passed explicitly, and smaller than PHYS, so the bench also pins that the parameter reaches the
  // table: with seven entries the live set can hold exactly the seven producers the last section
  // dispatches, and an eighth would trip the module's own $fatal.
  localparam int unsigned NSLOT   = 7;

  logic              clk;
  logic              rst_n;
  logic              flush;
  // The committed map the bench models: the identity, i.e. pr 0..ARCH-1 hold architectural contents.
  // The table restores its "whole" bits from this on a kill.
  logic [PHYS-1:0]   flush_map;
  logic              start, fill_start, fill_finish, finish, writes_vreg;
  logic [PR_BITS-1:0] pr_dst;
  logic [PR_BITS-1:0] fill_start_pr;
  logic [PR_BITS-1:0] fill_finish_pr;
  localparam int unsigned FG = sxrv_pkg::VRF_FILL_GRANS;
  logic              wr0_valid;
  logic [FG-1:0]     wr1_valid;   // one bit per granule of the memory port's window
  logic [PR_BITS-1:0] wr0_pr, wr1_pr;
  logic [2:0]        wr0_elem, wr1_elem;
  logic [NQ-1:0][PR_BITS-1:0] q_pr;
  logic [NQ-1:0][2:0]         q_elem;
  logic [NQ-1:0]              q_ready;
  logic [PHYS-1:0]            started;

  int unsigned checks, errors;

  // The module's live set is min(NSLOT, PHYS) entries; the bench keeps the same rule so it can look
  // for a register's entry without trusting that the table is empty.
  localparam int unsigned NLIVE = (PHYS < NSLOT) ? PHYS : NSLOT;
  bit six_has_entry;

  sxrv_groupscore #(
      .PHYS    (PHYS),
      .ARCH    (ARCH),
      .ELEMS   (ELEMS),
      .PR_BITS (PR_BITS),
      .NQ      (NQ),
      .NSLOT   (NSLOT)
  ) dut (
      .clk_i         (clk),
      .rst_ni        (rst_n),
      .flush_i       (flush),
      .flush_map_i   (flush_map),
      .start_i       (start),
      .fill_start_i  (fill_start),
      .fill_start_pr_i(fill_start_pr),
      .fill_finish_i (fill_finish),
      .fill_finish_pr_i(fill_finish_pr),
      .finish_i      (finish),
      .writes_vreg_i (writes_vreg),
      .pr_dst_i      (pr_dst),
      .start_b_i     (1'b0),
      .writes_vreg_b_i(1'b0),
      .pr_dst_b_i    ('0),
      .finish_b_i    (1'b0),
      .wr_b_valid_i  (1'b0),
      .wr_b_pr_i     ('0),
      .wr_b_elem_i   ('0),
      .start_c_i     (1'b0),
      .writes_vreg_c_i(1'b0),
      .pr_dst_c_i    ('0),
      .finish_c_i    (1'b0),
      .wr_c_valid_i  (1'b0),
      .wr_c_pr_i     ('0),
      .wr_c_elem_i   ('0),
      .wr0_valid_i   (wr0_valid),
      .wr0_pr_i      (wr0_pr),
      .wr0_elem_i    (wr0_elem),
      .wr1_valid_i   (wr1_valid),
      .wr1_pr_i      (wr1_pr),
      .wr1_elem_i    (wr1_elem),
      .q_pr_i        (q_pr),
      .q_elem_i      (q_elem),
      .q_ready_o     (q_ready),
      .started_o     (started)
  );

  always #1 clk = ~clk;

  task automatic chk(input string what, input bit ok);
    checks++;
    if (!ok) begin
      errors++;
      $display("  FAIL %s", what);
    end else begin
      $display("ok   %s", what);
    end
  endtask

  // One write pulse, one cycle.
  task automatic w0(input logic [PR_BITS-1:0] pr, input int unsigned elem);
    @(negedge clk);
    wr0_valid = 1'b1;
    wr0_pr    = pr;
    wr0_elem  = 3'(elem);
    @(negedge clk);
    wr0_valid = 1'b0;
  endtask

  // One granule through the memory port: the address is the window base and the valid bit is the
  // granule's own place inside it, which is what a gather or a tail write looks like.
  task automatic w1(input logic [PR_BITS-1:0] pr, input int unsigned elem);
    @(negedge clk);
    wr1_valid     = '0;
    wr1_valid[elem % FG] = 1'b1;
    wr1_pr        = pr;
    wr1_elem      = 3'((elem / FG) * FG);
    @(negedge clk);
    wr1_valid = '0;
  endtask

  // Query element `elem` of `pr` on port 0.
  task automatic q(input logic [PR_BITS-1:0] pr, input int unsigned elem, output bit ready);
    q_pr[0]   = pr;
    q_elem[0] = 3'(elem);
    #0.1;
    ready = q_ready[0];
  endtask

  // One dispatch pulse, one cycle: the renamer hands this lane an operation whose destination is
  // `pr`. Single-cycle by construction - the pulse spans exactly one posedge - because a start held
  // for two cycles is two dispatches, and a check that counted entries after it would be counting
  // something else.
  task automatic dispatch(input logic [PR_BITS-1:0] pr);
    @(negedge clk);
    start       = 1'b1;
    writes_vreg = 1'b1;
    pr_dst      = pr;
    @(negedge clk);
    start       = 1'b0;
    writes_vreg = 1'b0;
  endtask

  // One kill pulse, one cycle. The lane clears `done_o` on a kill rather than pulsing it, so this is
  // the only event a killed producer ever gets.
  task automatic kill();
    @(negedge clk);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
  endtask

  // Entries the table holds, all of them: the live set's occupancy, which is what a kill has to
  // return to zero and what a pair of same-cycle dispatches has to grow by two.
  function automatic int unsigned live_total();
    int unsigned n;
    n = 0;
    for (int unsigned s = 0; s < NLIVE; s++)
      if (dut.slot_vld_q[s]) n++;
    return n;
  endfunction

  // Entries carrying a given register's tag: one per register is the table's invariant, so this is
  // also how a duplicate allocation is caught.
  function automatic int unsigned live_of(input logic [PR_BITS-1:0] pr);
    int unsigned n;
    n = 0;
    for (int unsigned s = 0; s < NLIVE; s++)
      if (dut.slot_vld_q[s] && (dut.slot_tag_q[s] == pr)) n++;
    return n;
  endfunction

  bit rdy;
  int unsigned p;
  int unsigned before_kill;

  initial begin
    clk         = 1'b0;
    rst_n       = 1'b0;
    flush       = 1'b0;
    flush_map   = {{(PHYS-ARCH){1'b0}}, {ARCH{1'b1}}};
    checks      = 0;
    errors      = 0;
    start       = 1'b0;
    fill_start  = 1'b0;
    fill_start_pr = '0;
    fill_finish = 1'b0;
    fill_finish_pr = '0;
    finish      = 1'b0;
    writes_vreg = 1'b0;
    pr_dst      = '0;
    wr0_valid   = 1'b0;
    wr1_valid   = '0;
    wr0_pr      = '0;
    wr1_pr      = '0;
    wr0_elem    = '0;
    wr1_elem    = '0;
    q_pr        = '0;
    q_elem      = '0;
    repeat (3) @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    // ---------------------------------------------------------------- reset state
    // The architectural registers hold the reset contents of the register file, so they must read as
    // whole; anything above them is free and must read as empty, because a consumer that saw
    // "ready" there would read a register nobody has written.
    q(4'd0, 0, rdy);
    chk("an architectural register is whole from reset", rdy);
    q(4'd3, 7, rdy);
    chk("including its top element", rdy);
    q(4'd5, 0, rdy);
    chk("a free physical register is empty from reset", !rdy);
    chk("its started bit is clear", started[5] === 1'b0);
    chk("an architectural register's started bit is set", started[0] === 1'b1);

    // ---------------------------------------------------------------- a dispatch clears
    // The architectural registers start whole, and that is right for a name nobody has written. It is
    // wrong for a name the renamer has just handed out: once every architectural name has been
    // renamed at least once, the low physical indices come back into the free pool, and the register
    // a fresh operation owns is the *previous* occupant's data. The dispatch is the event that says
    // so, and it has to be the dispatch rather than the first write, because the consumer of a
    // chained producer starts before the producer's first beat lands.
    @(negedge clk);
    start       = 1'b1;
    writes_vreg = 1'b1;
    pr_dst      = 4'd2;                       // an architectural index, whole since reset
    @(negedge clk);
    start  = 1'b0;
    q(4'd2, 0, rdy);
    chk("a dispatch clears the register it is about to write", !rdy);
    q(4'd2, 7, rdy);
    chk("... including its top element", !rdy);
    chk("... and its started bit", started[2] === 1'b0);
    w0(4'd2, 0);
    q(4'd2, 0, rdy);
    chk("the first write of the new lifetime makes element 0 readable again", rdy);
    // A dispatch that writes nothing - a store, which the lane does not even start this way - must
    // leave the register alone, whatever index it names.
    @(negedge clk);
    start       = 1'b1;
    writes_vreg = 1'b0;
    pr_dst      = 4'd1;
    @(negedge clk);
    start = 1'b0;
    q(4'd1, 3, rdy);
    chk("a start without writes_vreg clears nothing", rdy);

    // ---------------------------------------------------------------- in-order writes
    w0(4'd5, 0);
    q(4'd5, 0, rdy);
    chk("the first write makes element 0 readable", rdy);
    q(4'd5, 1, rdy);
    chk("and not element 1", !rdy);
    w0(4'd5, 1);
    q(4'd5, 1, rdy);
    chk("the second write makes element 1 readable", rdy);

    // ---------------------------------------------------------------- holes
    // An out-of-order write is a tail copy or a masked fill above a hole. It must not move the
    // frontier: a consumer reading past the hole would read a granule the producer never wrote.
    w0(4'd5, 4);
    q(4'd5, 2, rdy);
    chk("a write above a hole does not fill the hole", !rdy);
    q(4'd5, 4, rdy);
    chk("nor does it make itself readable", !rdy);

    // ---------------------------------------------------------------- what the hole costs
    // The two checks above are the correct behaviour and also the price of it: element 4 has been
    // written and is still refused, because the frontier may not step over the hole at 2. Whether
    // that price is worth paying is a question about *how often* it is paid, and this is the only
    // place that can answer it - the counter compares each refusal against what has been written,
    // which is the bitmap being priced (reports/15 section 15.86).
    //
    // Every port asks the same question, so the expected delta does not depend on what the other
    // ports were left holding. The baseline is taken at the negedge the ports are set on: the
    // program's time is just past a negedge here, so waiting for the next one passes through an edge
    // that samples the *previous* question, and taking the baseline before it makes the delta one
    // edge too large. Both facts are recorded because both were mistakes.
    begin
      int unsigned lost_before;
      @(negedge clk);
      for (int unsigned p = 0; p < NQ; p++) begin
        q_pr[p]   = 4'd5;
        q_elem[p] = 3'd4;                  // written, but above the hole
      end
      lost_before = dut.sim_lost_q;
      @(posedge clk);
      #0.1;
      chk("a written granule above the hole is refused", !q_ready[0]);
      chk("and each port asking for it counts as lost readiness",
          dut.sim_lost_q == lost_before + NQ);
      @(negedge clk);
      for (int unsigned p = 0; p < NQ; p++) begin
        q_pr[p]   = 4'd5;
        q_elem[p] = 3'd3;                  // the hole itself: nothing wrote it
      end
      lost_before = dut.sim_lost_q;
      @(posedge clk);
      #0.1;
      chk("refusing a granule nothing wrote is not lost readiness",
          dut.sim_lost_q == lost_before);
      chk("but the refusal itself is counted", dut.sim_refuse_q > '0);
    end

    w0(4'd5, 2);
    q(4'd5, 2, rdy);
    chk("filling the hole advances the frontier to the write below it", rdy);

    // ---------------------------------------------------------------- the second port
    // The loader writes through the other port. When both ports are busy in one cycle the frontier
    // has to advance by both writes, not by one - the two ports are different units filling the same
    // register only in the sense that a load and a compute cannot share a destination, but the rule
    // is what keeps a same-cycle pair unambiguous.
    @(negedge clk);
    wr0_valid = 1'b1;
    wr0_pr    = 4'd6;
    wr0_elem  = 3'd0;
    wr1_valid = '0;
    wr1_valid[1] = 1'b1;
    wr1_pr    = 4'd6;
    wr1_elem  = 3'd0;
    @(posedge clk);
    #0.1;
    wr0_valid = 1'b0;
    wr1_valid = '0;
    q(4'd6, 1, rdy);
    chk("a same-cycle pair of writes advances the frontier by both", rdy);

    // ---------------------------------------------------------------- a word-wide fill
    // The load unit fills a whole word, i.e. two granules in one cycle, and it presents them through
    // the two fill ports rather than through a count. Both granules present is a two-step advance.
    @(negedge clk);
    wr1_valid = '0;
    wr1_valid[1] = 1'b1;
    wr1_valid[0] = 1'b1;
    wr1_pr    = 4'd7;
    wr1_elem  = 3'd0;
    @(posedge clk);
    #0.1;
    wr1_valid = '0;
    q(4'd7, 1, rdy);
    chk("a two-granule fill advances the frontier by both granules", rdy);

    // The other half of the same question: a fill whose strobes cover one granule only. That is what
    // a masked-off element of an undisturbed masked load looks like, and the granule it did not write
    // must stay a hole - a count of two would claim it.
    @(negedge clk);
    start       = 1'b1;
    writes_vreg = 1'b1;
    pr_dst      = 4'd6;
    @(negedge clk);
    start       = 1'b0;
    writes_vreg = 1'b0;
    @(negedge clk);
    wr1_valid = '0;
    wr1_valid[1] = 1'b1;
    wr1_pr    = 4'd6;
    wr1_elem  = 3'd0;
    @(posedge clk);
    #0.1;
    wr1_valid = '0;
    q(4'd6, 1, rdy);
    chk("the upper granule of a word does not make itself readable", !rdy);
    w1(4'd6, 0);
    q(4'd6, 0, rdy);
    chk("the low granule alone advances the frontier by exactly one", rdy);
    q(4'd6, 1, rdy);
    chk("and the granule the word did not write stays a hole", !rdy);

    // ---------------------------------------------------------------- restart on element 0
    // A physical register is reused after its consumer retires. The first write of the new lifetime
    // is element 0, and that is what restarts the frontier - no clear signal from the renamer, which
    // would be a broadcast into every lane to save a comparison.
    w0(4'd5, 0);
    q(4'd5, 5, rdy);
    chk("a write at element 0 restarts the frontier", !rdy);
    q(4'd5, 0, rdy);
    chk("and element 0 is readable again", rdy);

    // ---------------------------------------------------------------- finish saturates
    // A short operation never writes the elements above its vl. Saturation is what keeps a consumer
    // that walks further - which the queue prevents by only chaining equal vl, but which nothing in
    // this module knows about - from waiting forever.
    @(negedge clk);
    finish      = 1'b1;
    writes_vreg = 1'b1;
    pr_dst      = 4'd5;
    @(negedge clk);
    finish      = 1'b0;
    writes_vreg = 1'b0;
    q(4'd5, 7, rdy);
    chk("a finished operation's register is whole to its top element", rdy);
    // ... and a finish for a store, which has no destination, must not saturate anything.
    @(negedge clk);
    finish      = 1'b1;
    writes_vreg = 1'b0;
    pr_dst      = 4'd4;
    @(negedge clk);
    finish = 1'b0;
    q(4'd4, 0, rdy);
    chk("a finish without a destination saturates nothing", !rdy);

    // ------------------------------------------------------- live set: freed, reused, not stale
    // The table is a live set (reports/15 section 15.63): an entry exists only while a producer is
    // writing its register. Two things that used to be structural are behaviours now - a register
    // with no entry at all, and an entry handed to a second lifetime - so both are checked here.
    @(negedge clk);
    start       = 1'b1;
    writes_vreg = 1'b1;
    pr_dst      = 4'd6;
    @(negedge clk);
    start = 1'b0;
    w0(4'd6, 0);
    w0(4'd6, 1);
    q(4'd6, 1, rdy);
    chk("a producer's second element is ready once it is written", rdy);
    q(4'd6, 2, rdy);
    chk("and the element past the frontier is not", !rdy);
    @(negedge clk);
    finish      = 1'b1;
    writes_vreg = 1'b1;
    pr_dst      = 4'd6;
    @(negedge clk);
    finish      = 1'b0;
    writes_vreg = 1'b0;
    #0.1;
    six_has_entry = 1'b0;
    for (int unsigned e = 0; e < NLIVE; e++)
      if (dut.slot_vld_q[e] && (dut.slot_tag_q[e] == 3'd6)) six_has_entry = 1'b1;
    chk("a finished register holds no entry: whole is derived, not stored", !six_has_entry);
    q(4'd6, 7, rdy);
    chk("and it answers ready with no entry at all", rdy);
    // The same register dispatched again. Its entry must start empty, or the second lifetime
    // inherits the first one's frontier and a consumer reads elements nothing wrote.
    @(negedge clk);
    start       = 1'b1;
    writes_vreg = 1'b1;
    pr_dst      = 4'd6;
    @(negedge clk);
    start = 1'b0;
    q(4'd6, 0, rdy);
    chk("a reused entry does not inherit the previous lifetime's frontier", !rdy);
    w0(4'd6, 0);
    q(4'd6, 0, rdy);
    chk("and the new lifetime's first element is ready", rdy);

    // ------------------------------------------------- memory producer frontier top frees
    // A memory producer (load, gather, bridge fill) has no lane done pulse. Its entry is freed
    // when its in-order frontier reaches the top of the register, because the register is then
    // whole and an entry would be a leaked live-set slot once the physical destination is renamed
    // away. Dispatch a memory fill first so the entry exists through the fill_start path.
    kill();
    @(negedge clk);
    fill_start    = 1'b1;
    fill_start_pr = 4'd5;
    @(negedge clk);
    fill_start = 1'b0;
    #0.1;
    chk("a memory producer dispatch allocates a live entry", live_of(4'd5) == 1);
    q(4'd5, 0, rdy);
    chk("... with an empty frontier", !rdy);
    for (int unsigned e = 0; e < ELEMS; e++) w0(4'd5, e);
    #0.1;
    chk("the final in-order write makes the register whole with no live entry",
        live_of(4'd5) == 0);
    q(4'd5, ELEMS-1, rdy);
    chk("... and the top element answers ready without an entry", rdy);

    // A producer that never reaches the top - a masked load, a tail-undisturbed load or a
    // partial gather - has no frontier-full event. The memory unit's completion pulse must free
    // its entry and mark the register whole at the finish point, for every register in the lane.
    kill();
    @(negedge clk);
    fill_start    = 1'b1;
    fill_start_pr = 4'd5;
    @(negedge clk);
    fill_start = 1'b0;
    w0(4'd5, 0);
    w0(4'd5, 1);
    q(4'd5, 7, rdy);
    chk("a partial memory producer is still short of the top", !rdy);
    @(negedge clk);
    fill_finish    = 1'b1;
    fill_finish_pr = 4'd5;
    @(negedge clk);
    fill_finish = 1'b0;
    #0.1;
    chk("fill_finish frees a partial producer's entry", live_of(4'd5) == 0);
    q(4'd5, ELEMS-1, rdy);
    chk("fill_finish makes the register whole to its top element", rdy);

    // ---------------------------------------------------------------- four queries
    // The lane reads three operands and the drain reads a fourth; all four must answer in one cycle
    // and independently, because a store's drain and a compute's operands can be alive together.
    for (int unsigned k = 0; k < NQ; k++) begin
      q_pr[k]   = 4'(k);
      q_elem[k] = 3'd0;
    end
    #0.1;
    chk("all four query ports answer independently",
        (q_ready === 4'b1111));

    // ------------------------------------------------------- two dispatches in one cycle
    // The lane is one port for compute and one for memory, and the queue can use both in the same
    // cycle (reports/15 section 15.66). A single allocator would serve the compute dispatch and drop
    // the memory one, and a load's register with no entry answers "nothing written" for the rest of
    // the kernel - the consumer behind it waits on elements the load has already delivered.
    kill();
    @(negedge clk);
    start         = 1'b1;
    writes_vreg   = 1'b1;
    pr_dst        = 4'd0;
    fill_start    = 1'b1;
    fill_start_pr = 4'd1;
    @(negedge clk);
    start         = 1'b0;
    writes_vreg   = 1'b0;
    fill_start    = 1'b0;
    #0.1;
    chk("a compute and a memory dispatch in one cycle both get an entry",
        (live_of(4'd0) == 1) && (live_of(4'd1) == 1));
    q(4'd0, 0, rdy);
    chk("... the compute destination is cleared", !rdy);
    q(4'd1, 0, rdy);
    chk("... and so is the memory destination", !rdy);
    w0(4'd0, 0);
    q(4'd0, 0, rdy);
    chk("... and they advance independently", rdy);
    q(4'd1, 0, rdy);
    chk("... the unfinished one staying empty", !rdy);

    // The same register named by both dispatches in one cycle is one lifetime, not two: two entries
    // with one tag would answer each other's queries, and a kill-targeted rollback would free the
    // register twice.
    @(negedge clk);
    start         = 1'b1;
    writes_vreg   = 1'b1;
    pr_dst        = 4'd2;
    fill_start    = 1'b1;
    fill_start_pr = 4'd2;
    @(negedge clk);
    start         = 1'b0;
    writes_vreg   = 1'b0;
    fill_start    = 1'b0;
    #0.1;
    chk("one register named by both dispatches holds exactly one entry", live_of(4'd2) == 1);
    q(4'd2, 0, rdy);
    chk("... and that entry is cleared", !rdy);

    // ---------------------------------------------------------------- a kill returns to reset
    // A kill rolls the renamer back to the committed mapping, so nothing is mid-lifetime and the
    // architectural registers hold defined contents again. Both halves are checked: the table empties
    // (a leaked entry is a slot the live set cannot spare, and the lane clears `done_o` on a kill
    // rather than pulsing it, so a killed producer never reaches finish_i), and `started_q` is
    // *restored* rather than cleared (an architectural register that answers "empty" after a kill
    // stalls the next kernel's first instruction).
    kill();
    for (int unsigned k = 0; k < NLIVE; k++) dispatch(4'(k));
    #0.1;
    before_kill = live_total();
    chk($sformatf("seven single-cycle dispatches make seven entries (saw %0d)", before_kill),
        before_kill == NLIVE);
    kill();
    #0.1;
    chk($sformatf("a kill empties the table (%0d entries before)", before_kill),
        live_total() == 0);
    q(4'd0, 7, rdy);
    chk("an architectural register is whole again after a kill", rdy);
    q(4'd5, 0, rdy);
    chk("a register above the architectural set is not", !rdy);
    dispatch(4'd5);
    #0.1;
    q(4'd5, 0, rdy);
    chk("a dispatch after the kill is untracked until its first write", !rdy);
    w0(4'd5, 0);
    q(4'd5, 0, rdy);
    chk("... which is what makes it readable", rdy);

    $display("---------------------------------------------");
    $display("checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_groupscore");
    else             $display("FAIL tb_sxrv_groupscore");
    $finish;
  end

  initial begin
    #100000;
    $display("FAIL tb_sxrv_groupscore: timeout");
    $finish;
  end

endmodule
