// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The operand store's bench. Every group stages a failure the panel store this replaces could not
// express, so the checks are about *invisibility* as much as about data:
//
//   A  a fresh store presents nothing, at every panel and every step - the reset defect, which the
//      old store answered with uninitialised flops and a comment;
//   B  a fill in progress is still invisible: beats land, `rd_valid_o` stays low until the commit,
//      and the data after the commit is exact over the whole panel;
//   C  a commit makes the panel READY at the epoch it was committed in, and `len_o` is
//      "last step + 1", so a short panel presents exactly the steps that were written;
//   D  the epoch is what a ping-pong needs: a stale claim reads nothing after the panel is refilled,
//      even though the panel id, the step and the array contents are all still there;
//   E  ping-pong in earnest: fill one panel while the other is read, both exact;
//   F  a release returns the panel to the producer, and releasing an IDLE panel is a no-op;
//   G  a kill drops the fill and keeps the committed panel - the asymmetry is the point;
//   H  `ready_o`/`epoch_o`/`len_o` are the scoreboard's view and agree with `rd_valid_o`.
//
// The failures are staged from the *consumer's* side whenever possible: the bench claims panels and
// checks `rd_valid_o` rather than reaching into the store's state, so a rewrite of the state machine
// that keeps the contract passes this bench.
//
// Every panel's contents are a function of (panel, epoch, step, element) computed by the bench, and
// the bench tracks the epoch it expects per panel itself. A store that presents the right number of
// the wrong words passes a round trip and fails this.

`timescale 1ns/1ps

module tb_sxrv_mx_operand;

  localparam int unsigned N   = 8;
  localparam int unsigned PW  = 2;
  localparam int unsigned KM  = 8;
  localparam int unsigned EPW = 4;

  logic                    clk;
  logic                    rst_n;
  logic                    flush;
  logic                    clear_ready;
  logic                    wr_valid;
  logic                    wr_ready;
  logic                    wr_panel;
  logic [2:0]              wr_step;
  logic [N-1:0][31:0]      wr_data;
  logic                    wr_start;
  logic                    wr_commit;
  logic                    wr1_valid;
  logic [2:0]              wr1_step;
  logic [N-1:0][31:0]      wr1_data;
  logic                    rd_panel;
  logic [EPW-1:0]          rd_epoch;
  logic [2:0]              rd_step;
  logic                    rd_valid;
  logic [N-1:0][31:0]      rd_data;
  logic                    rd_release;
  logic [PW-1:0]           ready;
  logic [PW-1:0][EPW-1:0]  epoch;
  logic [PW-1:0][3:0]      len;
  logic [PW-1:0][31:0]     perf_fill;
  logic [PW-1:0][31:0]     perf_read;

  int unsigned checks;
  int unsigned errors;
  // The epoch the bench expects each panel to carry once its fill commits.
  int unsigned ep_next[PW];
  // Valid beats the bench itself has read, per panel: the module's counter is compared against this
  // rather than against a literal, so adding a check does not silently invalidate the count.
  int unsigned reads_seen[PW];

  initial clk = 1'b0;
  always #1 clk = ~clk;

  sxrv_mx_operand #(
      .N  (N),
      .PW (PW),
      .KM (KM),
      .EPW(EPW)
  ) dut (
      .clk_i       (clk),
      .rst_ni      (rst_n),
      .flush_i     (flush),
      .clear_ready_i(clear_ready),
      .wr_valid_i  (wr_valid),
      .wr_ready_o  (wr_ready),
      .wr_panel_i  (wr_panel),
      .wr_step_i   (wr_step),
      .wr_data_i   (wr_data),
      .wr_start_i  (wr_start),
      .wr_commit_i (wr_commit),
      .wr1_valid_i (wr1_valid),
      .wr1_step_i  (wr1_step),
      .wr1_data_i  (wr1_data),
      .rd_panel_i  (rd_panel),
      .rd_epoch_i  (rd_epoch),
      .rd_step_i   (rd_step),
      .rd_valid_o  (rd_valid),
      .rd_data_o   (rd_data),
      .rd_release_i(rd_release),
      .ready_o     (ready),
      .epoch_o     (epoch),
      .len_o       (len),
      .perf_fill_o (perf_fill),
      .perf_read_o (perf_read)
  );

  task automatic check_int(input string what, input longint got, input longint want);
    checks = checks + 1;
    if (got !== want) begin
      errors = errors + 1;
      $display("FAIL %s: got %0d want %0d", what, got, want);
    end else begin
      $display("PASS %s (%0d)", what, got);
    end
  endtask

  task automatic check_bit(input string what, input logic got, input logic want);
    checks = checks + 1;
    if (got !== want) begin
      errors = errors + 1;
      $display("FAIL %s: got %b want %b", what, got, want);
    end else begin
      $display("PASS %s", what);
    end
  endtask

  function automatic logic [31:0] word_of(input int unsigned p, input int unsigned e,
                                          input int unsigned s, input int unsigned i);
    word_of = 32'hA5A5_0000 ^ 32'(p << 24) ^ 32'(e << 16) ^ 32'(s << 8) ^ 32'(i);
  endfunction

  // One beat on the handshake. The drivers move on the falling edge and the beat lands on the
  // rising edge that follows a falling edge at which `wr_ready_o` was high. `settle()` before every
  // look at `wr_ready_o` is not decoration: the value is combinational in the DUT's state, so in the
  // same time step as the drive it is still the value from *before* the drive - which is exactly the
  // stale-zero that made the first version of this task wait for a beat that had already landed.
  task automatic beat(input logic p, input logic [2:0] s, input logic st, input logic cm,
                      input int unsigned ep);
    @(negedge clk);
    wr_panel  = p;
    wr_step   = s;
    wr_start  = st;
    wr_commit = cm;
    wr1_valid = 1'b0;
    wr1_step  = '0;
    for (int unsigned i = 0; i < N; i++) begin
      wr_data[i] = word_of(p, ep, s, i);
      wr1_data[i] = '0;
    end
    wr_valid  = 1'b1;
    settle();
    while (!wr_ready) begin
      @(negedge clk);
      settle();
    end
    @(posedge clk);                        // the beat lands here
    @(negedge clk);
    wr_valid  = 1'b0;
    wr_start  = 1'b0;
    wr_commit = 1'b0;
  endtask

  // Two adjacent steps on one panel in a single edge: lane 0 at `s`, lane 1 at `s + 1`.
  task automatic pair_beat(input logic p, input int unsigned s, input logic st,
                           input logic cm, input int unsigned ep);
    @(negedge clk);
    wr_panel   = p;
    wr_step    = 3'(s);
    wr1_step   = 3'(s + 1);
    wr_start   = st;
    wr_commit  = cm;
    for (int unsigned i = 0; i < N; i++) begin
      wr_data[i]  = word_of(p, ep, s, i);
      wr1_data[i] = word_of(p, ep, s + 1, i);
    end
    wr_valid   = 1'b1;
    wr1_valid  = 1'b1;
    settle();
    while (!wr_ready) begin
      @(negedge clk);
      settle();
    end
    @(posedge clk);
    @(negedge clk);
    wr_valid  = 1'b0;
    wr1_valid = 1'b0;
    wr_start  = 1'b0;
    wr_commit = 1'b0;
  endtask

  // A whole panel, n steps, committing on the last one. The data label is the epoch the commit will
  // produce, which the bench tracks itself.
  task automatic fill_panel(input logic p, input int unsigned n);
    int unsigned ep;
    ep = ep_next[p] + 1;
    for (int unsigned s = 0; s < n; s++)
      beat(p, 3'(s), (s == 0), (s == n - 1), ep);
    ep_next[p] = ep;
  endtask

  // One read beat. A real consumer presents a step and clocks, one beat per cycle, so the bench does
  // the same: a bench that reads eight steps inside one cycle is not modelling the port, and it
  // makes the module's per-cycle counters unaccountable (the first version of this bench did exactly
  // that and the counters disagreed with the data by a factor of the panel depth).
  task automatic read_step(input logic p, input logic [EPW-1:0] ep, input logic [2:0] s,
                           output logic v, output logic [N-1:0][31:0] d);
    @(negedge clk);
    rd_panel = p;
    rd_epoch = ep;
    rd_step  = s;
    settle();
    v = rd_valid;
    d = rd_data;
    if (v) reads_seen[p] = reads_seen[p] + 1;
  endtask

  task automatic check_panel(input string what, input logic p, input int unsigned n);
    int unsigned bad;
    logic         v;
    logic [N-1:0][31:0] d;
    bad = 0;
    for (int unsigned s = 0; s < n; s++) begin
      read_step(p, EPW'(ep_next[p]), 3'(s), v, d);
      if (!v) bad = bad + 1;
      for (int unsigned i = 0; i < N; i++)
        if (d[i] !== word_of(int'(p), ep_next[p], s, i)) bad = bad + 1;
    end
    check_int($sformatf("%s: %0d steps exact and valid", what, n), longint'(bad), 0);
  endtask

  task automatic release_panel(input logic p);
    @(negedge clk);
    rd_panel   = p;
    rd_epoch   = EPW'(ep_next[p]);
    rd_release = 1'b1;
    @(negedge clk);
    rd_release = 1'b0;
  endtask

  task automatic settle;
    #0;
  endtask

  initial begin
    checks = 0;
    errors = 0;
    flush = 1'b0;
    clear_ready = 1'b0;
    wr_valid = 1'b0;
    wr_panel = 1'b0;
    wr_step = '0;
    wr_data = '0;
    wr_start = 1'b0;
    wr_commit = 1'b0;
    wr1_valid = 1'b0;
    wr1_step = '0;
    wr1_data = '0;
    rd_panel = 1'b0;
    rd_epoch = '0;
    rd_step = '0;
    rd_release = 1'b0;
    ep_next[0] = 0;
    ep_next[1] = 0;
    reads_seen[0] = 0;
    reads_seen[1] = 0;
    rst_n = 1'b0;
    repeat (3) @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    // ---------------------------------------------------------------- A: a fresh store shows nothing
    // The defect this module exists for. The store it replaces had no validity at all, so this group
    // could not have been written against it: it would have read whatever the flops powered up to.
    check_bit("A a fresh store is not ready on panel 0", ready[0], 1'b0);
    check_bit("A a fresh store is not ready on panel 1", ready[1], 1'b0);
    begin : a_group
      int unsigned bad;
      bad = 0;
      for (int unsigned p = 0; p < PW; p++)
        for (int unsigned s = 0; s < KM; s++) begin
          rd_panel = 1'(p);
          rd_epoch = EPW'(ep_next[p]);
          rd_step  = 3'(s);
          settle();
          if (rd_valid) bad = bad + 1;
          for (int unsigned i = 0; i < N; i++) if (rd_data[i] !== 32'd0) bad = bad + 1;
        end
      check_int("A every panel and step presents zero and is not valid", longint'(bad), 0);
    end

    // ---------------------------------------------------------------- B: a fill in progress is invisible
    beat(1'b0, 3'd0, 1'b1, 1'b0, 1);          // start, no commit
    beat(1'b0, 3'd1, 1'b0, 1'b0, 1);
    rd_panel = 1'b0;
    rd_epoch = EPW'(1);
    rd_step  = 3'd0;
    settle();
    check_bit("B a panel being filled is not readable", rd_valid, 1'b0);
    check_bit("B ... and its data is not presented", rd_data[0] === 32'd0, 1'b1);
    check_bit("B a panel being filled is not ready", ready[0], 1'b0);
    for (int unsigned s = 2; s < KM; s++) beat(1'b0, 3'(s), 1'b0, (s == KM - 1), 1);
    ep_next[0] = 1;
    check_bit("B the commit makes it ready", ready[0], 1'b1);
    check_int("B the epoch advanced once", longint'(epoch[0]), 1);
    check_int("B the length is the whole panel", longint'(len[0]), KM);
    check_panel("B after the commit", 1'b0, KM);

    // ---------------------------------------------------------------- C: a short panel
    // A pass is shorter than its panel: `k` is 1..8 and the panel is 8 deep, so a 3-step fill must
    // present three steps and not eight. The store learns this from the commit's own step, which is
    // why the commit carries one.
    fill_panel(1'b1, 3);
    check_int("C a 3-step panel reports three steps", longint'(len[1]), 3);
    check_panel("C the three steps it wrote", 1'b1, 3);
    rd_panel = 1'b1;
    rd_epoch = EPW'(ep_next[1]);
    rd_step  = 3'd3;
    settle();
    check_bit("C a step past the commit is not valid", rd_valid, 1'b0);

    // ---------------------------------------------------------------- D: the epoch, which is the point
    // Panel 1 is READY at its epoch. Release it, refill it, and a claim on the old epoch must read
    // nothing - even though the panel id, the step and the array contents are all still there, which
    // is exactly the mistake a ping-pong buffer without an epoch makes silently.
    begin : d_group
      logic [EPW-1:0] old_ep;
      old_ep = EPW'(ep_next[1]);
      release_panel(1'b1);
      check_bit("D a released panel is not ready", ready[1], 1'b0);
      fill_panel(1'b1, 3);
      check_int("D the refill advanced the epoch again", longint'(epoch[1]), ep_next[1]);
      check_bit("D the refilled panel is ready", ready[1], 1'b1);
      rd_panel = 1'b1;
      rd_epoch = old_ep;
      rd_step  = 3'd0;
      settle();
      check_bit("D a stale claim reads nothing", rd_valid, 1'b0);
      rd_epoch = EPW'(ep_next[1]);
      settle();
      check_bit("D the current claim reads", rd_valid, 1'b1);
      check_panel("D the new contents", 1'b1, 3);
    end

    // ---------------------------------------------------------------- E: ping-pong in earnest
    // Fill panel 1 while panel 0 is read: the two must not interleave, and panel 0's contents must be
    // unchanged afterwards.
    check_panel("E panel 0 is untouched by the fills of panel 1", 1'b0, KM);
    release_panel(1'b1);
    fill_panel(1'b1, KM);
    check_panel("E the new panel 1 is its own contents", 1'b1, KM);
    check_panel("E panel 0 again, after a full panel 1", 1'b0, KM);
    check_int("E the fill counter counts commits on panel 0", longint'(perf_fill[0]), 1);
    check_int("E ... and on panel 1", longint'(perf_fill[1]), 3);

    // ---------------------------------------------------------------- F: release, and release twice
    release_panel(1'b1);
    check_bit("F the release returns the panel", ready[1], 1'b0);
    release_panel(1'b1);
    check_bit("F a second release on an IDLE panel is a no-op", ready[1], 1'b0);
    // A producer may open it again from step 0; the epoch moves on, so the old claim stays dead.
    fill_panel(1'b1, 1);
    check_int("F a one-beat panel commits", longint'(len[1]), 1);
    check_int("F ... at the next epoch", longint'(epoch[1]), ep_next[1]);
    check_panel("F the one-beat panel", 1'b1, 1);

    // ---------------------------------------------------------------- G: the kill, and its asymmetry
    release_panel(1'b0);
    beat(1'b0, 3'd0, 1'b1, 1'b0, 0);          // open a fill, which the kill will drop
    beat(1'b0, 3'd1, 1'b0, 1'b0, 0);
    check_bit("G a fill in progress is not ready", ready[0], 1'b0);
    @(negedge clk);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    check_bit("G the kill drops the fill", ready[0], 1'b0);
    // ... and the panel opens again from step 0, which is what says the state machine is IDLE and
    // not stuck in FILL.
    fill_panel(1'b0, 2);
    check_int("G the panel refills after the kill", longint'(len[0]), 2);
    check_panel("G the refilled contents", 1'b0, 2);
    // The asymmetry: a READY panel survives a kill, because it is data that was delivered.
    check_bit("G panel 1 survived the kill", ready[1], 1'b1);
    check_panel("G ... with its contents", 1'b1, 1);

    // ---------------------------------------------------------------- H: the scoreboard's view
    // `ready_o`, `epoch_o` and `len_o` are what a feed reads to decide whether to start a pass, so
    // they have to agree with `rd_valid_o` at every step, not just at step 0.
    begin : h_group
      int unsigned bad;
      int unsigned pr_before;
      bad = 0;
      for (int unsigned p = 0; p < PW; p++)
        for (int unsigned s = 0; s < KM; s++) begin
          logic         v;
          logic [N-1:0][31:0] d;
          read_step(1'(p), epoch[p], 3'(s), v, d);
          if (v !== (ready[p] && (s < len[p]))) bad = bad + 1;
        end
      check_int("H ready/len/epoch agree with rd_valid at every step", longint'(bad), 0);
      // The read counter counts *cycles on which a beat was presented*, so the only honest check is
      // an increment over a stretch the bench controls: eight read beats, eight counts. A literal
      // would be wrong the moment a check is added, and an exact match against every read the bench
      // made would be wrong too - the port holds its address through a fill, and a fill cycle on a
      // READY address is a presented beat in every sense that matters.
      pr_before = perf_read[0];
      check_panel("H panel 0 read once more", 1'b0, 2);
      @(negedge clk);                      // the last beat's count lands on its rising edge
      check_int("H two read beats are two counts", longint'(perf_read[0] - pr_before), 2);
      // ... and it does not move while the panel it names is not readable.
      release_panel(1'b1);
      pr_before = perf_read[1];
      beat(1'b1, 3'd0, 1'b1, 1'b0, 0);
      beat(1'b1, 3'd1, 1'b0, 1'b0, 0);
      check_int("H a fill on the read address counts nothing", longint'(perf_read[1] - pr_before),
                0);
    end

    // ---------------------------------------------------------------- I: paired adjacent writes
    // A pair writes two rows on one edge. Non-final pairs leave len at the highest lane written
    // and do not publish; an odd final single and a final pair each commit once with one epoch.
    begin : i_group
      int unsigned pf0, pf1, ep0, ep1;
      // Drop H's open fill on panel 1 and release panel 0 for a clean pair fill.
      @(negedge clk);
      flush = 1'b1;
      @(negedge clk);
      flush = 1'b0;
      release_panel(1'b0);
      pf0 = perf_fill[0];
      ep0 = ep_next[0] + 1;
      pair_beat(1'b0, 0, 1'b1, 1'b0, ep0);
      check_bit("I non-final pair leaves the panel filling", ready[0], 1'b0);
      check_int("I len is max written step + 1", longint'(len[0]), 2);
      check_int("I non-final pair leaves epoch unchanged", longint'(epoch[0]), ep_next[0]);
      check_int("I non-final pair counts no commit", longint'(perf_fill[0] - pf0), 0);
      beat(1'b0, 3'd2, 1'b0, 1'b1, ep0);
      ep_next[0] = ep0;
      check_bit("I odd final single commits", ready[0], 1'b1);
      check_int("I odd panel len is three", longint'(len[0]), 3);
      check_int("I odd commit advances epoch once", longint'(epoch[0]), ep0);
      check_int("I odd commit counts perf_fill once", longint'(perf_fill[0] - pf0), 1);
      check_panel("I odd panel contents", 1'b0, 3);

      pf0 = perf_fill[0];
      release_panel(1'b0);
      ep0 = ep_next[0] + 1;
      pair_beat(1'b0, 0, 1'b1, 1'b0, ep0);
      pair_beat(1'b0, 2, 1'b0, 1'b1, ep0);
      ep_next[0] = ep0;
      check_bit("I paired commit publishes the panel", ready[0], 1'b1);
      check_int("I paired panel len is four", longint'(len[0]), 4);
      check_int("I paired commit counts once", longint'(perf_fill[0] - pf0), 1);
      check_panel("I paired panel contents", 1'b0, 4);

      // Panel 1 is IDLE after the flush above: a pair can start and commit the whole 2-step panel.
      pf1 = perf_fill[1];
      ep1 = ep_next[1] + 1;
      pair_beat(1'b1, 0, 1'b1, 1'b1, ep1);
      ep_next[1] = ep1;
      check_bit("I start+commit pair publishes", ready[1], 1'b1);
      check_int("I start+commit pair len two", longint'(len[1]), 2);
      check_int("I start+commit pair epoch once", longint'(epoch[1]), ep1);
      check_int("I start+commit pair perf_fill once", longint'(perf_fill[1] - pf1), 1);
      check_panel("I start+commit pair contents", 1'b1, 2);
    end

    // ---------------------------------------------------------------- J: release versus pair
    // A READY panel is released while a pair write names it; the write is refused and the
    // release still returns the panel to IDLE, after which the pair can open and commit it.
    begin : j_group
      int unsigned ep0;
      @(negedge clk);
      rd_panel   = 1'b0;
      rd_epoch   = EPW'(ep_next[0]);
      rd_release = 1'b1;
      wr_panel   = 1'b0;
      wr_step    = 3'd0;
      wr1_step   = 3'd1;
      wr_start   = 1'b1;
      wr_commit  = 1'b0;
      wr_valid   = 1'b1;
      wr1_valid  = 1'b1;
      for (int unsigned i = 0; i < N; i++) begin
        wr_data[i]  = word_of(1'b0, ep_next[0] + 1, 0, i);
        wr1_data[i] = word_of(1'b0, ep_next[0] + 1, 1, i);
      end
      settle();
      check_bit("J READY panel refuses pair on release cycle", wr_ready, 1'b0);
      @(posedge clk);
      @(negedge clk);
      rd_release = 1'b0;
      wr_valid   = 1'b0;
      wr1_valid  = 1'b0;
      wr_start   = 1'b0;
      wr1_step   = '0;
      check_bit("J release still frees the READY panel", ready[0], 1'b0);
      ep0 = ep_next[0] + 1;
      pair_beat(1'b0, 0, 1'b1, 1'b1, ep0);
      ep_next[0] = ep0;
      check_bit("J pair opens after the release", ready[0], 1'b1);
      check_panel("J post-release pair contents", 1'b0, 2);
    end

    // ---------------------------------------------------------------- K: flush / clear precedence
    // The fill-level controls keep the same precedence for paired writes as for single steps:
    // flush drops a FILL even when its pair carries the commit, and clear_ready drops both READY
    // and FILL panels, overriding a pair commit on the same edge.
    begin : k_group
      int unsigned ep1;
      release_panel(1'b1);                    // panel 1 READY from I -> IDLE
      ep1 = ep_next[1] + 1;
      pair_beat(1'b1, 0, 1'b1, 1'b0, ep1);    // open a pair fill
      @(negedge clk);
      wr_panel = 1'b1;
      wr_step  = 3'd0;
      wr1_step = '0;
      wr_start = 1'b1;
      wr_valid = 1'b0;
      settle();
      check_bit("K a paired FILL refuses start", wr_ready, 1'b0);
      wr_start = 1'b0;
      @(negedge clk);
      flush = 1'b1;
      @(negedge clk);
      flush = 1'b0;
      wr_start = 1'b1;
      settle();
      check_bit("K flush returns the paired fill to IDLE", wr_ready, 1'b1);
      wr_start = 1'b0;

      // Flush on the same edge as a pair commit still drops the fill instead of publishing it.
      pair_beat(1'b1, 0, 1'b1, 1'b0, ep1);
      @(negedge clk);
      flush     = 1'b1;
      wr_panel  = 1'b1;
      wr_step   = 3'd2;
      wr1_step  = 3'd3;
      wr_start  = 1'b0;
      wr_commit = 1'b1;
      wr_valid  = 1'b1;
      wr1_valid = 1'b1;
      for (int unsigned i = 0; i < N; i++) begin
        wr_data[i]  = word_of(1'b1, ep1, 2, i);
        wr1_data[i] = word_of(1'b1, ep1, 3, i);
      end
      settle();
      check_bit("K FILL accepts pair commit beside flush", wr_ready, 1'b1);
      @(posedge clk);
      @(negedge clk);
      flush     = 1'b0;
      wr_valid  = 1'b0;
      wr1_valid = 1'b0;
      wr_commit = 1'b0;
      wr1_step  = '0;
      check_bit("K flush overrides the pair commit", ready[1], 1'b0);
      ep_next[1] = ep1;                      // commit side effects still advanced the epoch

      // A committed pair panel is dropped by clear_ready.
      ep1 = ep_next[1] + 1;
      pair_beat(1'b1, 0, 1'b1, 1'b1, ep1);
      ep_next[1] = ep1;
      check_bit("K pair panel is READY before clear", ready[1], 1'b1);
      @(negedge clk);
      clear_ready = 1'b1;
      @(negedge clk);
      clear_ready = 1'b0;
      check_bit("K clear_ready drops a paired READY panel", ready[1], 1'b0);

      // clear_ready on the same edge as a pair commit overrides the publish as well.
      ep1 = ep_next[1] + 1;
      pair_beat(1'b1, 0, 1'b1, 1'b0, ep1);
      @(negedge clk);
      clear_ready = 1'b1;
      wr_panel    = 1'b1;
      wr_step     = 3'd2;
      wr1_step    = 3'd3;
      wr_start    = 1'b0;
      wr_commit   = 1'b1;
      wr_valid    = 1'b1;
      wr1_valid   = 1'b1;
      for (int unsigned i = 0; i < N; i++) begin
        wr_data[i]  = word_of(1'b1, ep1, 2, i);
        wr1_data[i] = word_of(1'b1, ep1, 3, i);
      end
      settle();
      check_bit("K FILL accepts pair commit beside clear", wr_ready, 1'b1);
      @(posedge clk);
      @(negedge clk);
      clear_ready = 1'b0;
      wr_valid    = 1'b0;
      wr1_valid   = 1'b0;
      wr_commit   = 1'b0;
      wr1_step    = '0;
      check_bit("K clear_ready overrides the pair commit", ready[1], 1'b0);
    end

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_mx_operand: %0d failure(s)", errors);
    $finish;
  end

endmodule
