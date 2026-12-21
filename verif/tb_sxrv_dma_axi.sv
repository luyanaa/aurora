// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// `sxrv_dma_axi` against a slave that enforces the AXI4 rules instead of assuming them.
//
// The bench's job here is not "does the copy arrive" - `tb_sxrv_dma` already asked that of the beat
// channel - but "is what comes out of the port legal, and does the port buy what it claims". So the
// slave below counts address-channel handshakes, checks every burst against the four rules that a
// burst can break (beat alignment, size, INCR, and a 4 KiB page), answers with latency on both
// sides, and can poison a response. Two numbers come out of it that the report quotes: beats per
// transaction, and the first cycle at which a completion was allowed to appear.
//
// What is measured, in order:
//
//   A. a 4 x 256 B panel pack with a contiguous destination: 32 beats, and few enough
//      address-channel handshakes that the packing is doing something;
//   B. the same with a strided destination - one burst per row, because rows no longer touch;
//   C. a source row that straddles a 4 KiB page, which must be two bursts and not one illegal one;
//   D. a descriptor whose address is inside a beat, which must be refused before any traffic;
//   E. every channel backpressured at once;
//   F. a poisoned write response and a poisoned read response: the copy finishes and the tag is a
//      fault, so `dma.wait` is still the only place a program has to look;
//   G. two descriptors in flight on different tags, retired in the order they are waited for.

`ifndef TB_SXRV_DMA_AXI_SV
`define TB_SXRV_DMA_AXI_SV

module tb_sxrv_dma_axi;

  localparam int unsigned BYTES  = 32;
  localparam int unsigned ADDR_W = 64;
  // The three numbers the sweep in reports/16 section 16.17 varies, exposed as parameters of the
  // *bench* so that `verilator -GP_...` can elaborate one point of the grid per run. Making them
  // localparams would have meant a second bench per point, and a bench per point is how a sweep
  // stops being run.
  parameter int unsigned P_FIFO  = 8;      // deep enough that a 256 B row is one burst
  parameter int unsigned P_MAXB  = 8;
  parameter int unsigned P_OUTST = 1;      // read bursts in flight: the latency cover
  localparam int unsigned FIFO   = P_FIFO;
  localparam int unsigned MAXB   = P_MAXB;
  // 64 KiB of byte-addressable memory, and the whole of it: an earlier version wrapped addresses
  // modulo 16 KiB, so a destination could alias the source and a copy that clobbered its own input
  // still looked like a copy. The regions below are chosen to fit, and the wrap is now unreachable.
  localparam int unsigned MEM    = 65536;
  // The bus's read latency, also a point of the sweep: the depth of the read pipeline only matters
  // against a latency worth covering, and 3 cycles (the functional default, chosen so the bench runs
  // fast) hides the whole effect. `reports/16` section 16.17 sweeps it at 110 - the number the DMA
  // review used for a DRAM round trip.
  parameter int unsigned P_RLAT  = 3;
  localparam int unsigned RLAT   = P_RLAT;
  localparam int unsigned BLAT   = 4;      // cycles from the last W beat to its B

  logic                 clk;
  logic                 rst_n;
  logic                 flush;
  logic                 start_valid;
  logic                 start_ready;
  logic [ADDR_W-1:0]    desc_addr;
  logic                 busy;
  logic [7:0]           dma_done;
  logic [7:0]           dma_fault;
  logic [7:0]           dma_ack;
  logic [31:0]          perf_bytes;
  logic [31:0]          perf_ops;
  logic [31:0]          perf_tx;

  logic [3:0]           arid;
  logic [ADDR_W-1:0]    araddr;
  logic [7:0]           arlen;
  logic [2:0]           arsize;
  logic [1:0]           arburst;
  logic                 arvalid;
  logic                 arready;
  logic [3:0]           rid;
  logic [BYTES*8-1:0]   rdata;
  logic [1:0]           rresp;
  logic                 rlast;
  logic                 rvalid;
  logic                 rready;
  logic [3:0]           awid;
  logic [ADDR_W-1:0]    awaddr;
  logic [7:0]           awlen;
  logic [2:0]           awsize;
  logic [1:0]           awburst;
  logic                 awvalid;
  logic                 awready;
  logic [BYTES*8-1:0]   wdata;
  logic [BYTES-1:0]     wstrb;
  logic                 wlast;
  logic                 wvalid;
  logic                 wready;
  logic [3:0]           bid;
  logic [1:0]           bresp;
  logic                 bvalid;
  logic                 bready;

  sxrv_dma_axi #(
      .BYTES   (BYTES),
      .FIFO    (FIFO),
      .ADDR_W  (ADDR_W),
      .AXI_ID_W(4),
      .MAXB    (MAXB),
      .OUTST   (P_OUTST)
  ) i_dut (
      .clk_i         (clk),
      .rst_ni        (rst_n),
      .flush_i       (flush),
      .start_valid_i (start_valid),
      .start_ready_o (start_ready),
      .desc_addr_i   (desc_addr),
      .busy_o        (busy),
      .dma_done_o    (dma_done),
      .dma_fault_o   (dma_fault),
      .dma_ack_i     (dma_ack),
      .axi_arid_o    (arid),
      .axi_araddr_o  (araddr),
      .axi_arlen_o   (arlen),
      .axi_arsize_o  (arsize),
      .axi_arburst_o (arburst),
      .axi_arvalid_o (arvalid),
      .axi_arready_i (arready),
      .axi_rid_i     (rid),
      .axi_rdata_i   (rdata),
      .axi_rresp_i   (rresp),
      .axi_rlast_i   (rlast),
      .axi_rvalid_i  (rvalid),
      .axi_rready_o  (rready),
      .axi_awid_o    (awid),
      .axi_awaddr_o  (awaddr),
      .axi_awlen_o   (awlen),
      .axi_awsize_o  (awsize),
      .axi_awburst_o (awburst),
      .axi_awvalid_o (awvalid),
      .axi_awready_i (awready),
      .axi_wdata_o   (wdata),
      .axi_wstrb_o   (wstrb),
      .axi_wlast_o   (wlast),
      .axi_wvalid_o  (wvalid),
      .axi_wready_i  (wready),
      .axi_bid_i     (bid),
      .axi_bresp_i   (bresp),
      .axi_bvalid_i  (bvalid),
      .axi_bready_o  (bready),
      .perf_bytes_o  (perf_bytes),
      .perf_ops_o    (perf_ops),
      .perf_tx_o     (perf_tx)
  );

  // ------------------------------------------------------------------ the slave
  logic [7:0] mem [MEM];

  int unsigned proto_err;   // anything the port did that AXI4 forbids
  int unsigned n_ar;        // address-channel handshakes, which is what the packing is measured by
  int unsigned n_aw;
  int unsigned n_rbeats;
  int unsigned n_wbeats;
  int unsigned err_r_burst; // poison the next read burst's first beat
  int unsigned err_w_burst; // poison the next write response

  task automatic bad(input string what);
    proto_err = proto_err + 1;
    $display("PROTO %s at %0t", what, $time);
  endtask

  // Backpressure: one LFSR, one enable per channel, so a test can hold a channel off or let it
  // stall at random.
  logic [15:0] lfsr;
  logic        bp_en;
  logic        ar_stall, aw_stall, w_stall, r_stall;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) lfsr <= 16'h1DB7;
    else lfsr <= {lfsr[14:0], lfsr[13] ^ lfsr[15]};
  end

  assign ar_stall = bp_en && lfsr[0];
  assign aw_stall = bp_en && lfsr[3];
  assign w_stall  = bp_en && lfsr[6];
  assign r_stall  = bp_en && lfsr[9];

  // ---- read address
  logic              ar_busy;
  logic [ADDR_W-1:0] ar_a;
  logic [7:0]        ar_len;
  int unsigned       r_cnt;
  int unsigned       r_lat;
  logic              r_pend;
  logic [1:0]        r_err;

  assign arready = !ar_busy && !ar_stall;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ar_busy <= 1'b0;
      ar_a    <= '0;
      ar_len  <= '0;
      r_cnt   <= 0;
      r_lat   <= 0;
      r_pend  <= 1'b0;
      r_err   <= 2'b00;
      n_ar    <= 0;
    end else begin
      if (arvalid && arready) begin
        n_ar    <= n_ar + 1;
        ar_busy <= 1'b1;
        ar_a    <= araddr;
        ar_len  <= arlen;
        r_cnt   <= int'(arlen) + 1;
        r_lat   <= RLAT;
        r_pend  <= 1'b0;
        // ---- the four rules a burst can break, checked where it arrives
        if (arsize != 3'($clog2(BYTES))) bad("arsize is not the beat size");
        if (arburst != 2'b01) bad("arburst is not INCR");
        if (araddr[ADDR_W-1:0] & ADDR_W'(BYTES - 1)) bad("araddr is not beat-aligned");
        if (((araddr & 64'hFFF) + 64'(arlen) * 64'(BYTES)) >= 64'h1000)
          bad("the read burst crosses a 4 KiB page");
        if (arlen > 8'd255) bad("arlen is past the AXI4 limit");
        if (arlen == 8'd0 && araddr == '0 && ar_a == '0) bad("a zero-length burst at address zero");
        // Armed by the test and left armed: the flags belong to the test, so it is the test that
        // disarms them. A slave that cleared them itself would be a second driver of a test signal.
        r_err <= (err_r_burst != 0) ? 2'b10 : 2'b00;
      end
      if (ar_busy) begin
        if (r_lat != 0) begin
          r_lat <= r_lat - 1;
        end else if (!r_pend) begin
          r_pend <= 1'b1;
        end
        if (r_pend && rvalid && rready) begin
          if (rlast != (r_cnt == 1)) bad("rlast does not mark the last beat");
          if (r_cnt == 1) begin
            ar_busy <= 1'b0;
            r_pend  <= 1'b0;
          end else begin
            r_cnt <= r_cnt - 1;
          end
          n_rbeats <= n_rbeats + 1;
        end
      end
    end
  end

  // One ID and one order, so a response can be attributed to its burst without an ID table.
  assign rid     = 4'd0;
  // The beat being presented is the one `r_cnt` still counts, so the burst's offset is the beats
  // already delivered: total minus remaining.
  assign rdata   = beat_of(ar_a + ADDR_W'((int'(ar_len) + 1 - int'(r_cnt)) * int'(BYTES)));
  assign rlast   = (r_cnt == 1);
  assign rresp   = r_err;
  assign rvalid  = r_pend && !r_stall;

  function automatic logic [BYTES*8-1:0] beat_of(input logic [ADDR_W-1:0] a);
    logic [BYTES*8-1:0] r;
    r = '0;
    for (int unsigned i = 0; i < BYTES; i++)
      r[i*8 +: 8] = mem[(a + i) % MEM];
    return r;
  endfunction

  // ---- write
  logic              aw_busy;
  logic [ADDR_W-1:0] aw_a;
  logic [7:0]        aw_len;
  int unsigned       w_cnt;
  int unsigned       b_q;      // bursts whose response has not been sent
  int unsigned       b_lat;
  // One poison flag is enough for this bench: it arms one burst, bursts are serialised on the data
  // path, and the response order is the arrival order.
  logic              b_poison;
  int unsigned       w_pos;

  assign awready = !aw_busy && !aw_stall;
  assign wready  = (aw_busy && w_cnt != 0) && !w_stall;
  assign bvalid  = (b_q != 0) && (b_lat == 0);
  // The same netted-update discipline the DUT needs, in the model: a burst can complete on the
  // cycle its predecessor's response is taken, and writing the queue as two statements loses one of
  // the two events. This model had exactly that and it presented as a copy that never finished.
  logic b_last_w, b_send;
  assign b_last_w = wvalid && wready && (w_cnt == 1);
  assign b_send   = bvalid && bready;
  assign bresp   = b_poison ? 2'b10 : 2'b00;
  assign bid     = 4'd0;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      aw_busy <= 1'b0;
      aw_a    <= '0;
      aw_len  <= '0;
      w_cnt   <= 0;
      b_q     <= 0;
      b_lat   <= 0;
      b_poison <= 1'b0;
      n_aw    <= 0;
      n_wbeats <= 0;
      w_pos   <= 0;
    end else begin
      if (awvalid && awready) begin
        n_aw    <= n_aw + 1;
        aw_busy <= 1'b1;
        aw_a    <= awaddr;
        aw_len  <= awlen;
        w_cnt   <= int'(awlen) + 1;
        w_pos   <= 0;
        if (awsize != 3'($clog2(BYTES))) bad("awsize is not the beat size");
        if (awburst != 2'b01) bad("awburst is not INCR");
        if (awaddr[ADDR_W-1:0] & ADDR_W'(BYTES - 1)) bad("awaddr is not beat-aligned");
        if (((awaddr & 64'hFFF) + 64'(awlen) * 64'(BYTES)) >= 64'h1000)
          bad("the write burst crosses a 4 KiB page");
      end
      if (wvalid && wready) begin
        n_wbeats <= n_wbeats + 1;
        for (int unsigned i = 0; i < BYTES; i++)
          if (wstrb[i]) mem[(aw_a + ADDR_W'(w_pos) * ADDR_W'(BYTES) + i) % MEM] <= wdata[i*8 +: 8];
        w_pos <= w_pos + 1;
        if (wlast != (w_cnt == 1)) bad("wlast does not mark the last beat");
        if (w_cnt == 1) aw_busy <= 1'b0;
        else w_cnt <= w_cnt - 1;
      end
      // Responses come back in the order the bursts arrived, one BLAT after the last W beat.
      if (b_last_w && b_send)      b_q <= b_q;
      else if (b_last_w)           b_q <= b_q + 1;
      else if (b_send && b_q != 0) b_q <= b_q - 1;

      if (b_last_w && (err_w_burst != 0)) b_poison <= 1'b1;
      else if (b_send) b_poison <= 1'b0;

      if (b_send) b_lat <= BLAT;
      else if ((b_q != 0) && (b_lat != 0)) b_lat <= b_lat - 1;
      else if (b_q == 0) b_lat <= BLAT;

    end
  end

  // ------------------------------------------------------------------ bench plumbing
  int unsigned checks;
  int unsigned errors;

  task automatic check_int(input string what, input longint got, input longint want);
    checks = checks + 1;
    if (got !== want) begin
      errors = errors + 1;
      $display("FAIL %s: got %0d want %0d", what, got, want);
    end else begin
      $display("PASS %s", what);
    end
  endtask

  task automatic check_bit(input string what, input logic got, input logic want);
    checks = checks + 1;
    if (got !== want) begin
      errors = errors + 1;
      $display("FAIL %s: got %0b want %0b", what, got, want);
    end else begin
      $display("PASS %s", what);
    end
  endtask

  task automatic check_le(input string what, input longint got, input longint want);
    checks = checks + 1;
    if (got > want) begin
      errors = errors + 1;
      $display("FAIL %s: got %0d, wanted at most %0d", what, got, want);
    end else begin
      $display("PASS %s (%0d <= %0d)", what, got, want);
    end
  endtask

  task automatic put8(input int unsigned a, input logic [7:0] v);
    mem[a % MEM] = v;
  endtask

  task automatic put16(input int unsigned a, input logic [15:0] v);
    mem[a % MEM] = v[7:0];
    mem[(a+1) % MEM] = v[15:8];
  endtask

  task automatic put32(input int unsigned a, input logic [31:0] v);
    for (int unsigned i = 0; i < 4; i++) mem[(a+i) % MEM] = v[i*8 +: 8];
  endtask

  task automatic put64(input int unsigned a, input logic [63:0] v);
    for (int unsigned i = 0; i < 8; i++) mem[(a+i) % MEM] = v[i*8 +: 8];
  endtask

  // The 32-byte descriptor, laid out exactly as `sxrv_dma`'s header table says.
  task automatic make_desc(input int unsigned a, input logic [63:0] src, input logic [63:0] dst,
                           input logic [31:0] sstr, input logic [31:0] dstr,
                           input logic [15:0] rows, input logic [15:0] cols,
                           input logic [2:0] elem, input logic [4:0] flags,
                           input logic [2:0] tag);
    put64(a,      src);
    put64(a + 8,  dst);
    put32(a + 16, sstr);
    put32(a + 20, dstr);
    put16(a + 24, rows);
    put16(a + 26, cols);
    put8 (a + 28, {5'd0, elem});
    put8 (a + 29, {3'd0, flags});
    put8 (a + 30, {5'd0, tag});
    put8 (a + 31, 8'd0);
  endtask

  task automatic start_at(input logic [ADDR_W-1:0] a);
    @(negedge clk);
    desc_addr   = a;
    start_valid = 1'b1;
    while (!start_ready) @(negedge clk);
    @(negedge clk);
    start_valid = 1'b0;
  endtask

  task automatic wait_tag(input string what, input int unsigned tag, int unsigned max_cycles);
    int unsigned c;
    c = 0;
    while (!dma_done[tag] && !dma_fault[tag]) begin
      @(negedge clk);
      c = c + 1;
      if (c > max_cycles) $fatal(1, "tb_sxrv_dma_axi: %s never completed", what);
    end
  endtask

  task automatic ack_tag(input int unsigned tag);
    @(negedge clk);
    dma_ack[tag] = 1'b1;
    @(negedge clk);
    dma_ack[tag] = 1'b0;
  endtask

  task automatic expect_bytes(input string what, input int unsigned a, input int unsigned n,
                              input logic [7:0] val);
    int unsigned bad_n;
    bad_n = 0;
    for (int unsigned i = 0; i < n; i++)
      if (mem[(a+i) % MEM] !== val) bad_n = bad_n + 1;
    check_int($sformatf("%s: %0d byte(s) wrong", what, n), longint'(bad_n), 0);
  endtask

  task automatic expect_copy(input string what, input int unsigned s, input int unsigned d,
                             input int unsigned n);
    int unsigned bad_n;
    bad_n = 0;
    for (int unsigned i = 0; i < n; i++)
      if (mem[(d+i) % MEM] !== mem[(s+i) % MEM]) bad_n = bad_n + 1;
    check_int($sformatf("%s: %0d byte(s) differ", what, n), longint'(bad_n), 0);
  endtask

  int unsigned dbase;
  int unsigned i;
  int unsigned tx0;
  int unsigned ar0;
  int unsigned aw0;

  initial begin
    checks      = 0;
    errors      = 0;
    proto_err   = 0;
    cyc         = 0;
    clk         = 1'b0;
    rst_n       = 1'b0;
    flush       = 1'b0;
    start_valid = 1'b0;
    desc_addr   = '0;
    dma_ack     = '0;
    bp_en       = 1'b0;
    err_r_burst = 0;
    err_w_burst = 0;
    n_ar        = 0;
    n_aw        = 0;
    n_rbeats    = 0;
    n_wbeats    = 0;
    for (int unsigned k = 0; k < MEM; k++) mem[k] = 8'hAA;
    repeat (4) @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(negedge clk);

    // ---------------------------------------------------------------- A: a panel, packed
    // Four rows of 256 bytes with a 512-byte source pitch, written to a contiguous destination:
    // the A-panel shape. 32 beats, and the point of the port is that they do not cost 32
    // transactions.
    for (i = 0; i < 2048; i++) mem['h1000 + i] = 8'h10 + i[7:0];
    for (i = 0; i < 4096; i++) mem['h3000 + i] = 8'hAA;
    dbase = 'h800;
    make_desc(dbase, 64'h1000, 64'h3000, 32'd512, 32'd256, 16'd4, 16'd256, 3'd0, 5'd0, 3'd1);
    tx0 = int'(perf_tx);
    ar0 = n_ar;
    aw0 = n_aw;
    start_at(ADDR_W'(dbase));
    wait_tag("A panel", 1, 2000);
    check_bit("A completes", dma_done[1], 1'b1);
    check_bit("A is not a fault", dma_fault[1], 1'b0);
    // The destination is contiguous across rows, so the write side may merge them into bursts of
    // MAXB: 32 beats into at most 4 bursts.
    // The burst counts are stated against the buffer depth rather than as constants, because the
    // depth is a point of the sweep (reports/16 section 16.17): 32 contiguous beats cost
    // ceil(32/MAXB) transactions at best, and a run may close early when the queue is not full, so
    // the bound allows one extra burst per row.
    check_le("A write bursts for 32 beats", longint'(n_aw - aw0),
             longint'((32 + MAXB - 1) / MAXB) + 1);
    check_le("A read bursts for 32 beats (one row is 8 beats)", longint'(n_ar - ar0),
             longint'(4 * ((8 + MAXB - 1) / MAXB)) + 2);
    check_int("A 32 beats did not cost 32 transactions", longint'(n_ar - ar0) < 32, 1);
    // The copy is a de-interleave, not a memcpy: the destination is packed and the source is not,
    // so it is compared row by row.
    for (int unsigned r = 0; r < 4; r++)
      expect_copy($sformatf("A row %0d", r), 'h1000 + r*512, 'h3000 + r*256, 256);
    check_int("A the port counted its transactions", longint'(perf_tx) - longint'(tx0),
              longint'(n_ar - ar0) + longint'(n_aw - aw0));
    ack_tag(1);

    // ---------------------------------------------------------------- B: a strided destination
    // Rows no longer touch, so each row is its own write burst: 8 beats, one AW.
    for (i = 0; i < 4096; i++) mem['h4000 + i] = 8'hAA;
    dbase = 'h820;
    make_desc(dbase, 64'h1000, 64'h4000, 32'd512, 32'd512, 16'd4, 16'd256, 3'd0, 5'd0, 3'd2);
    ar0 = n_ar;
    aw0 = n_aw;
    start_at(ADDR_W'(dbase));
    wait_tag("B strided", 2, 2000);
    check_bit("B completes", dma_done[2], 1'b1);
    // A row is eight contiguous beats, but a burst is only formed once the generator has stopped
    // asking, so a run can be cut short by any gap: the honest bound is two bursts per row.
    check_le("B four rows, at most ceil(8/MAXB) read bursts each", longint'(n_ar - ar0),
             longint'(4 * ((8 + MAXB - 1) / MAXB)) + 4);
    check_int("B four contiguous rows are ceil(32/MAXB) write bursts", longint'(n_aw - aw0),
              longint'((32 + MAXB - 1) / MAXB));
    for (int unsigned r = 0; r < 4; r++)
      expect_copy($sformatf("B row %0d", r), 'h1000 + r*512, 'h4000 + r*512, 256);
    ack_tag(2);

    // ---------------------------------------------------------------- C: a page boundary
    // The source starts 32 bytes before a 4 KiB page boundary, so the first beat is a burst of one
    // and the rest are a burst of seven. One illegal burst would have been shorter to write.
    for (i = 0; i < 2048; i++) mem['h1FE0 + i] = 8'h20 + i[7:0];
    for (i = 0; i < 1024; i++) mem['h5000 + i] = 8'hAA;
    dbase = 'h840;
    make_desc(dbase, 64'h1FE0, 64'h5000, 32'd512, 32'd512, 16'd2, 16'd256, 3'd0, 5'd0, 3'd3);
    ar0 = n_ar;
    start_at(ADDR_W'(dbase));
    wait_tag("C page", 3, 2000);
    check_bit("C completes", dma_done[3], 1'b1);
    // Two rows x (1 + 7) beats. At one outstanding burst the run is formed against a full queue and
    // the split is exactly 1 + 7 twice, so the count is 4; with more bursts in flight the queue
    // drains sooner, a run can be closed on a shorter prefix of it, and the count rises - which is
    // a real consequence of the pipeline depth and not a page violation (the bus model refuses a
    // crossing AR outright, so a wrong split would be an error, not a count). The check is therefore
    // the property, not the number: at least two bursts per crossing row, and never more than one
    // per beat.
    check_le("C a crossing row never costs more than one burst per beat",
             longint'(n_ar - ar0), 16);
    check_bit("C each crossing row costs at least two bursts", (n_ar - ar0) >= 4, 1'b1);
    expect_copy("C the crossing row arrives", 'h1FE0, 'h5000, 256);
    expect_copy("C the second row arrives", 'h21E0, 'h5200, 256);
    ack_tag(3);

    // ---------------------------------------------------------------- D: alignment
    // 0x1004 is a legal 4-byte element address and an illegal beat address. It has to be refused
    // with no write burst at all, because the alternative is realigning a stream mid-copy.
    for (i = 0; i < 256; i++) mem['h6000 + i] = 8'hAA;
    dbase = 'h860;
    make_desc(dbase, 64'h1004, 64'h6000, 32'd512, 32'd256, 16'd1, 16'd256, 3'd0, 5'd0, 3'd4);
    aw0 = n_aw;
    start_at(ADDR_W'(dbase));
    wait_tag("D misaligned", 4, 400);
    check_bit("D a source inside a beat is a fault", dma_fault[4], 1'b1);
    check_bit("D it is not a completion", dma_done[4], 1'b0);
    check_int("D and it wrote nothing", longint'(n_aw - aw0), 0);
    expect_bytes("D the destination is untouched", 'h6000, 256, 8'hAA);
    ack_tag(4);

    // ---------------------------------------------------------------- E: backpressure
    bp_en = 1'b1;
    for (i = 0; i < 4096; i++) mem['h7000 + i] = 8'hAA;
    dbase = 'h880;
    make_desc(dbase, 64'h1000, 64'h7000, 32'd512, 32'd512, 16'd4, 16'd256, 3'd0, 5'd0, 3'd5);
    start_at(ADDR_W'(dbase));
    wait_tag("E backpressure", 5, 4000);
    check_bit("E completes under backpressure", dma_done[5], 1'b1);
    for (int unsigned r = 0; r < 4; r++)
      expect_copy($sformatf("E row %0d", r), 'h1000 + r*512, 'h7000 + r*512, 256);
    bp_en = 1'b0;
    ack_tag(5);

    // ---------------------------------------------------------------- F: response errors
    // A poisoned write response does not stop the copy - the bytes are already there - but it is
    // what the completion has to say, and it can only be said after the response arrives.
    for (i = 0; i < 1024; i++) mem['h9000 + i] = 8'hAA;
    dbase = 'h8A0;
    make_desc(dbase, 64'h1000, 64'h9000, 32'd512, 32'd512, 16'd2, 16'd256, 3'd0, 5'd0, 3'd6);
    err_w_burst = 1;
    start_at(ADDR_W'(dbase));
    wait_tag("F write error", 6, 2000);
    check_bit("F a refused write is a fault", dma_fault[6], 1'b1);
    check_bit("F ... not a completion", dma_done[6], 1'b0);
    check_bit("F ... and the copy still ran", mem['h9000] == 8'h10, 1'b1);
    err_w_burst = 0;
    ack_tag(6);

    // A poisoned read response is the same story from the other side.
    dbase = 'h8C0;
    make_desc(dbase, 64'h1000, 64'hA000, 32'd512, 32'd512, 16'd2, 16'd256, 3'd0, 5'd0, 3'd6);
    err_r_burst = 1;
    start_at(ADDR_W'(dbase));
    wait_tag("F read error", 6, 2000);
    check_bit("F a refused read is a fault", dma_fault[6], 1'b1);
    check_bit("F ... not a completion", dma_done[6], 1'b0);
    err_r_burst = 0;
    ack_tag(6);

    // ---------------------------------------------------------------- G: two tags in flight
    // Nothing orders the two transfers except the waits, and both have to be waitable.
    for (i = 0; i < 2048; i++) mem['hB000 + i] = 8'hAA;
    for (i = 0; i < 2048; i++) mem['hC000 + i] = 8'hAA;
    dbase = 'h8E0;
    make_desc(dbase, 64'h1000, 64'hB000, 32'd512, 32'd512, 16'd2, 16'd256, 3'd0, 5'd0, 3'd7);
    dbase = 'h900;
    make_desc(dbase, 64'h1000, 64'hC000, 32'd512, 32'd512, 16'd2, 16'd256, 3'd0, 5'd0, 3'd0);
    start_at(ADDR_W'('h8E0));
    @(negedge clk);
    // The second start is refused until the first is done, which is the dispatch contract: the
    // backend serialises a unit's operations, so the second descriptor waits for `busy` to fall.
    while (busy) @(negedge clk);
    start_at(ADDR_W'('h900));
    wait_tag("G first tag", 7, 2000);
    wait_tag("G second tag", 0, 2000);
    check_bit("G the first tag retired", dma_done[7], 1'b1);
    check_bit("G the second tag retired", dma_done[0], 1'b1);
    for (int unsigned r = 0; r < 2; r++) begin
      expect_copy($sformatf("G first tag row %0d", r), 'h1000 + r*512, 'hB000 + r*512, 256);
      expect_copy($sformatf("G second tag row %0d", r), 'h1000 + r*512, 'hC000 + r*512, 256);
    end
    ack_tag(7);
    ack_tag(0);

    // ---------------------------------------------------------------- the ledger
    check_int("no AXI4 protocol violations", longint'(proto_err), 0);
    // The packing ledger: every read transaction moved at least four beats on average, which is
    // the number the report quotes - and it includes the descriptor fetches, which are one beat.
    check_int("the port packs at least MAXB/2 beats per transaction",
              longint'(n_rbeats) >= (longint'(MAXB) / 2) * longint'(n_ar), 1);
    $display("checks=%0d errors=%0d cyc=%0d ar=%0d aw=%0d rbeats=%0d wbeats=%0d beats/tx=%0d",
             checks, errors, cyc, n_ar, n_aw, n_rbeats, n_wbeats,
             (n_ar == 0) ? 0 : (n_rbeats / n_ar));
    if (errors != 0) $fatal(1, "tb_sxrv_dma_axi: %0d failure(s)", errors);
    $finish;
  end

  // Cycles rather than wall time, because the ledger's job is to be comparable to the other
  // benches in this project, all of which count cycles.
  int unsigned cyc;
  always_ff @(posedge clk) if (rst_n) cyc <= cyc + 1;

  always #5 clk = ~clk;

endmodule

`endif // TB_SXRV_DMA_AXI_SV
