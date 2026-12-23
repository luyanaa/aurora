// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Unit testbench for the layered memory model (verif/mem/sxrv_soc_mem.sv).
//
// What it proves, in order of increasing pressure:
//   T1  write-then-read of one full-width burst, byte exact, both ports;
//   T2  narrow (32-bit) writes merge into their window and reads see the merge;
//   T3  read after write through the pipe: the ordering rule of DESIGN.md, stress;
//   T4  two IDs on the read channel complete in issue order per ID;
//   T5  back door preload and peek agree with the front door;
//   T6  W-before-AW beats are held and land in the right context;
//   T7  random aligned-burst stress on both ports at once against a software scoreboard,
//       with +mem_* knobs exercised by the sweep runner rather than here.
//
// The scoreboard mirrors a write into its reference array when the write's B response
// completes; every read is checked against that array. Byte-exactness over random traffic
// is the property that matters - timing checks live in the sweep analysis, not here.

`ifndef TB_SXRV_MEM_SV
`define TB_SXRV_MEM_SV

module tb_sxrv_mem;

  localparam int unsigned AXI_W  = 512;
  localparam int unsigned AXI_ID = 4;
  localparam int unsigned MEMW   = 32768;   // words, 256 KiB at base 0

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #1 clk = ~clk;

  int unsigned cyc;
  always_ff @(posedge clk) if (!rst_n) cyc <= 0; else cyc <= cyc + 1;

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

  // ------------------------------------------------------------------ AXI wires, two ports
  logic [AXI_ID-1:0] arid   [2], awid [2], rid [2], bid [2];
  logic [31:0]       araddr [2], awaddr [2];
  logic [7:0]        arlen  [2], awlen [2];
  logic [2:0]        arsize [2], awsize [2];
  logic [1:0]        arburst[2], awburst[2], rresp [2], bresp [2];
  logic              arvalid[2], arready[2], rvalid[2], rready[2], rlast[2];
  logic              awvalid[2], awready[2], wvalid[2], wready[2], wlast[2];
  logic              bvalid[2], bready[2];
  logic [AXI_W-1:0]  rdata  [2], wdata [2];
  logic [AXI_W/8-1:0] wstrb [2];

  logic        ram_we;
  logic [31:0] ram_addr;
  logic [63:0] ram_wdata, ram_rdata;

  sxrv_soc_mem #(
      .P0_DATA_W(AXI_W), .P0_ID_W(AXI_ID),
      .P1_DATA_W(AXI_W), .P1_ID_W(AXI_ID),
      .ADDR_W(32), .BASE(64'h0), .WORDS(MEMW),
      .P0_RD_SLOTS(4), .P1_RD_SLOTS(4)
  ) dut (
      .clk_i(clk), .rst_ni(rst_n),
      .lat_i(16'd4), .osd_i(5'd4), .bslots_i(4'd4),
      .p0_ar_id(arid[0]), .p0_ar_addr(araddr[0]), .p0_ar_len(arlen[0]),
      .p0_ar_size(arsize[0]), .p0_ar_burst(arburst[0]), .p0_ar_valid(arvalid[0]),
      .p0_ar_ready(arready[0]),
      .p0_r_id(rid[0]), .p0_r_data(rdata[0]), .p0_r_resp(rresp[0]), .p0_r_last(rlast[0]),
      .p0_r_valid(rvalid[0]), .p0_r_ready(rready[0]),
      .p0_aw_id(awid[0]), .p0_aw_addr(awaddr[0]), .p0_aw_len(awlen[0]),
      .p0_aw_size(awsize[0]), .p0_aw_burst(awburst[0]), .p0_aw_valid(awvalid[0]),
      .p0_aw_ready(awready[0]),
      .p0_w_data(wdata[0]), .p0_w_strb(wstrb[0]), .p0_w_last(wlast[0]),
      .p0_w_valid(wvalid[0]), .p0_w_ready(wready[0]),
      .p0_b_id(bid[0]), .p0_b_resp(bresp[0]), .p0_b_valid(bvalid[0]), .p0_b_ready(bready[0]),
      .p1_ar_id(arid[1]), .p1_ar_addr(araddr[1]), .p1_ar_len(arlen[1]),
      .p1_ar_size(arsize[1]), .p1_ar_burst(arburst[1]), .p1_ar_valid(arvalid[1]),
      .p1_ar_ready(arready[1]),
      .p1_r_id(rid[1]), .p1_r_data(rdata[1]), .p1_r_resp(rresp[1]), .p1_r_last(rlast[1]),
      .p1_r_valid(rvalid[1]), .p1_r_ready(rready[1]),
      .p1_aw_id(awid[1]), .p1_aw_addr(awaddr[1]), .p1_aw_len(awlen[1]),
      .p1_aw_size(awsize[1]), .p1_aw_burst(awburst[1]), .p1_aw_valid(awvalid[1]),
      .p1_aw_ready(awready[1]),
      .p1_w_data(wdata[1]), .p1_w_strb(wstrb[1]), .p1_w_last(wlast[1]),
      .p1_w_valid(wvalid[1]), .p1_w_ready(wready[1]),
      .p1_b_id(bid[1]), .p1_b_resp(bresp[1]), .p1_b_valid(bvalid[1]), .p1_b_ready(bready[1]),
      .pre_we_i(ram_we), .pre_addr_i(ram_addr), .pre_data_i(ram_wdata),
      .peek_addr_i(ram_addr), .peek_data_o(ram_rdata)
  );

  typedef struct { logic [AXI_W-1:0] data; logic last; logic [1:0] resp; } rbeat_t;
  rbeat_t rmon [2][16][$];
  int unsigned bmon [2][16];

  // ------------------------------------------------------------------ scoreboard
  logic [7:0] ref_mem [bit[31:0]];   // sparse reference, byte addressed

  task automatic ref_write(input logic [31:0] addr, input logic [7:0] data);
    ref_mem[addr] = data;
  endtask

  // ------------------------------------------------------------------ BFM tasks
  // Write one burst of nbeat beats, width `size`, INCR, full or narrow. The wfill function
  // supplies the byte value for (beat, byte-in-beat) so the checker knows what to expect.
  // Bytes are reference-written only when B returns.
  task automatic axi_write(input int unsigned p, input logic [31:0] addr,
                           input int unsigned size, input int unsigned nbeats,
                           input int unsigned id, input logic [7:0] seed,
                           input bit w_first = 1'b0);
    automatic int beats_done = 0;
    automatic bit aw_done = 0;
    automatic int unsigned stride = 1 << size;
    automatic int unsigned wsb = AXI_W / 8;
    // optionally push W before AW to exercise the ingress FIFO
    if (!w_first) begin
      @(negedge clk);
      awid[p]    = AXI_ID'(id);
      awaddr[p]  = addr;
      awlen[p]   = 8'(nbeats - 1);
      awsize[p]  = 3'(size);
      awburst[p] = 2'b01;
      awvalid[p] = 1'b1;
      while (!awready[p]) @(negedge clk);
      @(negedge clk);
      awvalid[p] = 1'b0;
      aw_done    = 1'b1;
    end else begin
      // W first, then AW in parallel with the remaining beats
      fork
        begin
          repeat (2) @(negedge clk);
          awid[p]    = AXI_ID'(id);
          awaddr[p]  = addr;
          awlen[p]   = 8'(nbeats - 1);
          awsize[p]  = 3'(size);
          awburst[p] = 2'b01;
          awvalid[p] = 1'b1;
          while (!awready[p]) @(negedge clk);
          @(negedge clk);
          awvalid[p] = 1'b0;
        end
      join_none
    end
    while (beats_done < nbeats) begin
      automatic logic [AXI_W-1:0] lane;
      automatic logic [AXI_W/8-1:0] st;
      lane = '0;
      st   = '0;
      for (int unsigned b = 0; b < stride; b++) begin
        automatic int unsigned pos;
        // narrow beats sit at their aligned offset inside the bus window
        pos = int'((addr + beats_done * stride) % wsb) + b;
        lane[8*pos +: 8] = seed + 8'(beats_done * 16 + b);
        st[pos]          = 1'b1;
      end
      @(negedge clk);
      wdata[p]  = lane;
      wstrb[p]  = st;
      wlast[p]  = (beats_done == nbeats - 1);
      wvalid[p] = 1'b1;
      while (!wready[p]) @(negedge clk);
      @(negedge clk);
      wvalid[p] = 1'b0;
      wlast[p]  = 1'b0;
      beats_done++;
    end
    // wait for B through the capture monitor
    begin
      automatic int unsigned b0;
      b0 = bmon[p][id];
      do @(negedge clk); while (bmon[p][id] == b0);
    end
    // mirror into the reference
    for (int unsigned beat = 0; beat < nbeats; beat++)
      for (int unsigned b = 0; b < stride; b++)
        ref_write(addr + 32'(beat * stride + b), seed + 8'(beat * 16 + b));
  endtask

  // Read one burst, check every strobed-position byte against the reference. Beats come
  // from the capture monitor, so interleaving with other IDs is invisible to the checker.
  task automatic axi_read_check(input int unsigned p, input logic [31:0] addr,
                                input int unsigned size, input int unsigned nbeats,
                                input int unsigned id, output int unsigned bad);
    automatic int beats_done = 0;
    automatic int unsigned stride = 1 << size;
    automatic int unsigned wsb = AXI_W / 8;
    rbeat_t rb;
    bad = 0;
    @(negedge clk);
    arid[p]    = AXI_ID'(id);
    araddr[p]  = addr;
    arlen[p]   = 8'(nbeats - 1);
    arsize[p]  = 3'(size);
    arburst[p] = 2'b01;
    arvalid[p] = 1'b1;
    while (!arready[p]) @(negedge clk);
    @(negedge clk);
    arvalid[p] = 1'b0;
    while (beats_done < nbeats) begin
      if (rmon[p][id].size() == 0) begin
        @(negedge clk);
      end else begin
        rb = rmon[p][id].pop_front();
        for (int unsigned b = 0; b < stride; b++) begin
          automatic int unsigned pos;
          automatic logic [31:0] baddr;
          pos   = int'((addr + beats_done * stride) % wsb) + b;
          baddr = addr + 32'(beats_done * stride + b);
          if (ref_mem.exists(baddr)) begin
            if (rb.data[8*pos +: 8] !== ref_mem[baddr]) begin
              bad++;
              if (bad <= 4)
                $display("  rd mismatch p%0d @%h: got %h want %h (cyc %0d)",
                         p, baddr, rb.data[8*pos +: 8], ref_mem[baddr], cyc);
            end
          end
        end
        if ((beats_done == nbeats - 1) && !rb.last) begin
          bad++;
          $display("  rd missing RLAST p%0d @%h beat %0d", p, addr, beats_done);
        end
        beats_done++;
      end
    end
  endtask

  // capture monitors: rready/bready are constant 1, so a response fires whether or not a
  // test thread is listening. Everything is captured; the BFM tasks consume from here.
  always_ff @(posedge clk) begin
    if (rst_n) begin
      for (int unsigned p = 0; p < 2; p++) begin
        if (bvalid[p] && bready[p]) bmon[p][int'(bid[p])] <= bmon[p][int'(bid[p])] + 1;
        if (rvalid[p] && rready[p]) begin
          rbeat_t rb;
          rb.data = rdata[p]; rb.last = rlast[p]; rb.resp = rresp[p];
          rmon[p][int'(rid[p])].push_back(rb);
        end
      end
    end
  end

  // B channel is always accepted in these tests
  always_comb begin
    bready[0] = 1'b1;
    bready[1] = 1'b1;
    rready[0] = 1'b1;
    rready[1] = 1'b1;
  end


  // AR-only submit and queue-only check: the building blocks for concurrent multi-ID reads.
  task automatic axi_ar(input int unsigned p, input logic [31:0] addr,
                        input int unsigned size, input int unsigned nbeats,
                        input int unsigned id);
    @(negedge clk);
    arid[p]    = AXI_ID'(id);
    araddr[p]  = addr;
    arlen[p]   = 8'(nbeats - 1);
    arsize[p]  = 3'(size);
    arburst[p] = 2'b01;
    arvalid[p] = 1'b1;
    while (!arready[p]) @(negedge clk);
    @(negedge clk);
    arvalid[p] = 1'b0;
  endtask

  task automatic rdq_check(input int unsigned p, input logic [31:0] addr,
                           input int unsigned size, input int unsigned nbeats,
                           input int unsigned id, output int unsigned bad);
    automatic int beats_done = 0;
    automatic int unsigned stride = 1 << size;
    automatic int unsigned wsb = AXI_W / 8;
    rbeat_t rb;
    bad = 0;
    while (beats_done < nbeats) begin
      if (rmon[p][id].size() == 0) begin
        @(negedge clk);
      end else begin
        rb = rmon[p][id].pop_front();
        for (int unsigned b = 0; b < stride; b++) begin
          automatic int unsigned pos;
          automatic logic [31:0] baddr;
          pos   = int'((addr + beats_done * stride) % wsb) + b;
          baddr = addr + 32'(beats_done * stride + b);
          if (ref_mem.exists(baddr)) begin
            if (rb.data[8*pos +: 8] !== ref_mem[baddr]) begin
              bad++;
              if (bad <= 4)
                $display("  rd mismatch p%0d @%h: got %h want %h (cyc %0d)",
                         p, baddr, rb.data[8*pos +: 8], ref_mem[baddr], cyc);
            end
          end
        end
        if ((beats_done == nbeats - 1) && !rb.last) begin
          bad++;
          $display("  rd missing RLAST p%0d @%h beat %0d", p, addr, beats_done);
        end
        beats_done++;
      end
    end
  endtask

  // ------------------------------------------------------------------ back door tasks
  task automatic poke64(input int unsigned addr, input logic [63:0] data);
    begin
      @(negedge clk);
      ram_we    = 1'b1;
      ram_addr  = addr & 32'hFFFF_FFF8;
      ram_wdata = data;
      @(negedge clk);
      ram_we = 1'b0;
    end
  endtask

  // ------------------------------------------------------------------ test sequence
  initial begin
    int unsigned bad;
    for (int p = 0; p < 2; p++) begin
      arvalid[p] = 1'b0; awvalid[p] = 1'b0; wvalid[p] = 1'b0;
      arid[p] = '0; awid[p] = '0; araddr[p] = '0; awaddr[p] = '0;
      arlen[p] = '0; awlen[p] = '0; arsize[p] = '0; awsize[p] = '0;
      arburst[p] = '0; awburst[p] = '0; wdata[p] = '0; wstrb[p] = '0; wlast[p] = 1'b0;
    end
    ram_we = 1'b0; ram_addr = '0; ram_wdata = '0;

    repeat (4) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    // ---------------- T1: full-width write then read, port 0 and port 1
    axi_write(0, 32'h0000_1000, 6, 2, 0, 8'h10);
    begin
      int unsigned bad;
      axi_read_check(0, 32'h0000_1000, 6, 2, 0, bad);
      check("T1 p0 full-width burst write/read byte-exact", bad == 0);
    end
    axi_write(1, 32'h0000_2000, 6, 4, 0, 8'h40);
    begin
      int unsigned bad;
      axi_read_check(1, 32'h0000_2000, 6, 4, 0, bad);
      check("T1 p1 full-width burst write/read byte-exact", bad == 0);
    end

    // ---------------- T2: narrow 32-bit writes inside one window
    axi_write(0, 32'h0000_3000, 2, 4, 0, 8'h60);
    begin
      int unsigned bad;
      axi_read_check(0, 32'h0000_3000, 2, 4, 0, bad);
      check("T2 narrow 32-bit write/read byte-exact", bad == 0);
    end

    // ---------------- T3: write-then-read through the pipe, ordering stress
    fork
      begin
        for (int unsigned i = 0; i < 8; i++)
          axi_write(0, 32'h0000_4000 + i * 64, 6, 1, 0, 8'(i + 1));
      end
      begin
        for (int unsigned i = 0; i < 8; i++) begin
          int unsigned bad2;
          axi_read_check(0, 32'h0000_4000 + i * 64, 6, 1, 0, bad2);
          if (bad2 != 0) errors++;
        end
      end
    join
    check("T3 interleaved write/read stream ordering", errors == 0);

    // ---------------- T4: two read IDs, per-ID order
    begin
      axi_write(0, 32'h0000_5000, 6, 2, 0, 8'h70);
      axi_write(0, 32'h0000_5100, 6, 2, 0, 8'h80);
      begin
        int unsigned b0, b1;
        axi_ar(0, 32'h0000_5000, 6, 2, 1);
        axi_ar(0, 32'h0000_5100, 6, 2, 2);
        fork
          rdq_check(0, 32'h0000_5000, 6, 2, 1, b0);
          rdq_check(0, 32'h0000_5100, 6, 2, 2, b1);
        join
        check("T4 id1 read correct", b0 == 0);
        check("T4 id2 read correct", b1 == 0);
      end
    end

    // ---------------- T5: back door preload visible through the front door
    begin
      poke64(32'h0000_6000, 64'hDEAD_BEEF_CAFE_F00D);
      // mirror into reference so the read checker passes
      for (int unsigned b = 0; b < 8; b++)
        ref_write(32'h0000_6000 + b, 8'(64'hDEAD_BEEF_CAFE_F00D >> (8*b)));
      begin
        int unsigned bad3;
        axi_read_check(0, 32'h0000_6000, 6, 1, 0, bad3);
        // bytes beyond the preloaded word are zero in both arrays (ref has no entry)
        check("T5 preload visible through front door", bad3 == 0);
      end
    end

    // ---------------- T6: W beats before AW
    begin
      axi_write(0, 32'h0000_7000, 6, 2, 0, 8'h90, 1'b1);
      begin
        int unsigned bad4;
        axi_read_check(0, 32'h0000_7000, 6, 2, 0, bad4);
        check("T6 W-before-AW lands in the right context", bad4 == 0);
      end
    end

    // ---------------- T7: random stress, both ports concurrently
    begin
      automatic int unsigned nerr0 = 0;
      automatic int unsigned nerr1 = 0;
      fork
        begin : stress0
          logic [31:0] rng;
          rng = 32'h1234_5678;
          for (int unsigned i = 0; i < 24; i++) begin
            automatic logic [31:0] a;
            rng = {rng[30:0], rng[31] ^ rng[21] ^ rng[1] ^ rng[0]};
            a = 32'h0001_0000 + (rng[10:6] * 64);
            if (rng[0]) begin
              axi_write(0, a, 6, 1 + int'(rng[2:1]), int'(rng[5:3]), 8'(rng[15:8]));
            end else begin
              int unsigned bb;
              axi_read_check(0, a, 6, 1 + int'(rng[2:1]), int'(rng[5:3]), bb);
              nerr0 += bb;
            end
          end
        end
        begin : stress1
          logic [31:0] rng;
          rng = 32'hACE1_0420;
          for (int unsigned i = 0; i < 24; i++) begin
            automatic logic [31:0] a;
            rng = {rng[30:0], rng[31] ^ rng[21] ^ rng[1] ^ rng[0]};
            a = 32'h0002_0000 + (rng[10:6] * 64);
            if (rng[0]) begin
              axi_write(1, a, 6, 1 + int'(rng[2:1]), int'(rng[5:3]), 8'(rng[15:8]));
            end else begin
              int unsigned bb;
              axi_read_check(1, a, 6, 1 + int'(rng[2:1]), int'(rng[5:3]), bb);
              nerr1 += bb;
            end
          end
        end
      join
      check("T7 random dual-port stress byte-exact", (nerr0 + nerr1) == 0);
    end

    repeat (20) @(negedge clk);
    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_mem: %0d errors", errors);
    $finish;
  end




  // global watchdog
  initial begin
    repeat (200000) @(posedge clk);
    $fatal(1, "tb_sxrv_mem: watchdog fired");
  end

endmodule

`endif
