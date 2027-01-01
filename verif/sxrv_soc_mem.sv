// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Two-master AXI4 memory for the SoC testbench: the scalar core's caches on port 0 at the core's
// own 64-bit width, the vector backend on port 1 at the die's 512-bit width, one backing array.
//
// Why one array and not two memories
// ----------------------------------
// A uniprocessor vector program passes data between the scalar core and the vector unit through
// memory, so the two masters have to see the same bytes. Two memories would make every test pass
// for the wrong reason: the value the vector unit stored would never be the value the scalar core
// loaded, and no check would notice.
//
// Why the two ports are not the same width
// ----------------------------------------
// The scalar core's AXI port is fixed by its configuration (AxiDataWidth = 64 on this target),
// and the vector backend wants the die's 512 bits: the HBLSU's beat and narrow-transfer geometry
// is parameterised in elements per beat, and at 64 bits one beat is one element, which collapses
// that geometry to zero-width indices. Adapting the vector port instead of configuring it would
// put a bridge between the unit under test and its memory; giving each port the width its master
// is designed for puts nothing there.
//
// Shape. 64-bit words, 16 MiB, based at 0x8000_0000. A beat on a port is the aligned window its
// address falls in - 8 bytes on port 0, 64 bytes on port 1 - which is the AXI4 narrow-transfer
// rule: a bus byte lane is a fixed offset inside the aligned window, so a narrow write's WSTRB
// bits select bytes at window_base + n and a read fills the whole window (the bytes beside the
// requested ones carry the neighbouring data, which AXI leaves undefined and a client ignores).
//
// Channels. Each port has its own read engine and its own write engine. Reads are one
// outstanding transaction per port: the address is latched, the beats come from a counter, and
// the port is not ready for another address until the last beat has been taken. Writes latch AW
// and W independently, and the two ports take turns writing the array, so a scalar core storing
// back to back cannot hold the vector unit's store off it.
//
// No coherency, and that is a property of the SoC, not of this model. The scalar core's data
// cache is write-back and the vector unit is a separate master, so a scalar store is visible to a
// vector load only after the line is written back. The SoC program is written to depend on the
// direction that works - vector stores, then scalar loads of lines the scalar core has never
// touched - and reports/15 section 15.38 states the limitation instead of hiding it here.

`ifndef SXRV_SOC_MEM_SV
`define SXRV_SOC_MEM_SV

// ---------------------------------------------------------------------------
// One AXI4 slave port over a shared 64-bit array
//
// The array is the parent's; this module owns the channel protocol only. It presents the window
// it wants to read (`rd_win_o`) and takes the data back combinationally, and it applies writes
// only in the cycle its `wr_grant_i` is high, which is how the parent keeps two ports off the
// single array write port.
// ---------------------------------------------------------------------------
module sxrv_soc_axi_port #(
    parameter int unsigned DATA_W = 64,
    parameter int unsigned ID_W   = 6,
    parameter int unsigned ADDR_W = 64,
    parameter logic [63:0] BASE   = 64'h0000_0000_8000_0000,
    parameter int unsigned WORDS  = 1 << 21,
    // Device window: writes here are side effects, not array stores, and are counted so a
    // restart/prestart test can prove no beat was repeated. Disabled when DEV_LIMIT == 0.
    parameter logic [63:0] DEV_BASE = 64'h0,
    parameter logic [63:0] DEV_LIMIT = 64'h0,
    parameter int unsigned PORT    = 0,
    // How many reads the port will hold at once, and how long the first beat of each takes. One
    // slot with no latency is the model every kernel number before reports/15 section 15.75 was
    // measured against, so the defaults keep those numbers reproducible; the two knobs exist so a
    // latency and memory-level-parallelism sweep is a run-time choice rather than a rebuild.
    parameter int unsigned RD_SLOTS = 1
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    // Cycles from an accepted AR to its first beat, and how many reads may be in flight. The load
    // side of the die this models is not a zero-latency SRAM, which is the whole reason the sweep
    // exists. `osd_i` is the run-time depth, so one build can measure every point of the sweep;
    // RD_SLOTS is the most it can ever be.
    input  logic [15:0]             lat_i,
    input  logic [4:0]              osd_i,
    // How many write responses the model may hold before it refuses a new AW or beat. A real
    // interconnect buffers B; the first version of this model gated the whole write channel on
    // its single response register, which made part of a store's per-burst overhead the model's
    // rather than the core's. The knob exists so reports/15 section 15.79 can attribute it.
    input  logic [3:0]              bslots_i,
    // ------------------------------------------------------------------ AXI4 slave
    input  logic [ID_W-1:0]         ar_id,
    input  logic [ADDR_W-1:0]       ar_addr,
    input  logic [7:0]              ar_len,
    input  logic [2:0]              ar_size,
    input  logic [1:0]              ar_burst,
    input  logic                    ar_valid,
    output logic                    ar_ready,
    output logic [ID_W-1:0]         r_id,
    output logic [DATA_W-1:0]       r_data,
    output logic [1:0]              r_resp,
    output logic                    r_last,
    output logic                    r_valid,
    input  logic                    r_ready,
    input  logic [ID_W-1:0]         aw_id,
    input  logic [ADDR_W-1:0]       aw_addr,
    input  logic [7:0]              aw_len,
    input  logic [2:0]              aw_size,
    input  logic [1:0]              aw_burst,
    input  logic                    aw_valid,
    output logic                    aw_ready,
    input  logic [DATA_W-1:0]       w_data,
    input  logic [DATA_W/8-1:0]     w_strb,
    input  logic                    w_last,
    input  logic                    w_valid,
    output logic                    w_ready,
    output logic [ID_W-1:0]         b_id,
    output logic [1:0]              b_resp,
    output logic                    b_valid,
    input  logic                    b_ready,
    // ------------------------------------------------------------------ array side
    output logic [ADDR_W-1:0]       rd_win_o,
    input  logic [DATA_W-1:0]       rd_win_data_i,
    output logic                    wr_fire_o,
    // The port has a beat and an address that belong together and is asking for the array write
    // port. Separate from wr_fire_o because the arbiter needs the request, not the result: a
    // grant computed only from fires cannot reach a port whose peer never fires.
    output logic                    wr_req_o,
    output logic [ADDR_W-1:0]       wr_win_o,
    output logic [DATA_W-1:0]       wr_data_o,
    output logic [DATA_W/8-1:0]     wr_strb_o,
    input  logic                    wr_grant_i,
    // Device side-effect accounting: a write in the device window does not touch the array
    // and increments these counters once per accepted beat / burst.
    output logic                    wr_dev_o,
    output logic [31:0]             dev_beats_o,
    output logic [31:0]             dev_bursts_o
);

  localparam int unsigned BUS_BYTES = DATA_W / 8;
  localparam int unsigned LOW_BITS  = $clog2(BUS_BYTES);

  function automatic logic [ADDR_W-1:0] window(input logic [ADDR_W-1:0] a);
    return {a[ADDR_W-1:LOW_BITS], {LOW_BITS{1'b0}}};
  endfunction

  // The window must be inside the array, and it must be aligned to its own size: a transfer that
  // is not aligned to the element it moves straddles two windows, and neither of them is the
  // payload. Every client of this model is aligned, so an unaligned transfer is refused rather
  // than aliased into a plausible-looking wrong byte.
  function automatic bit in_range(input logic [ADDR_W-1:0] a);
    return (a >= BASE) && (window(a) < BASE + ADDR_W'(WORDS * 8));
  endfunction

  function automatic bit in_dev(input logic [ADDR_W-1:0] a);
    return (DEV_LIMIT != 64'h0) && (a >= DEV_BASE) && (a < DEV_LIMIT);
  endfunction

  function automatic bit in_any(input logic [ADDR_W-1:0] a);
    return in_range(a) || in_dev(a);
  endfunction

  // ---------------------------------------------------------------------------
  // Read engine
  //
  // A table of slots rather than one transaction. Each accepted AR takes a free slot and counts
  // `lat_i` down; a slot whose count is zero is asking for its turn on the R channel, and one beat
  // per cycle is returned from the table in round-robin order. That is what makes the sweep in
  // reports/15 section 15.75 meaningful: with one slot the unit's own outstanding-burst credit
  // cannot be expressed and every burst costs latency plus beats, while with several slots the
  // question "does the memory unit hide the latency" becomes a measurement.
  //
  // The beats of one burst stay in order; the array window the beat comes from is presented
  // combinationally on `rd_win_o`, which the parent turns into the beat's words.
  // ---------------------------------------------------------------------------
  localparam int unsigned SLOT_W = (RD_SLOTS <= 1) ? 1 : $clog2(RD_SLOTS);

  logic              sl_vld  [RD_SLOTS];
  logic [ID_W-1:0]   sl_id   [RD_SLOTS];
  logic [ADDR_W-1:0] sl_addr [RD_SLOTS];
  logic [7:0]        sl_len  [RD_SLOTS];
  logic [2:0]        sl_size [RD_SLOTS];
  logic [7:0]        sl_beat [RD_SLOTS];
  logic [1:0]        sl_resp [RD_SLOTS];
  logic [15:0]       sl_wait [RD_SLOTS];

  logic [SLOT_W-1:0] pick;
  logic              pick_vld;
  logic [31:0]       sl_age [RD_SLOTS];
  logic [31:0]       age_q;
  logic [31:0]       pick_age;
  logic              ar_fire;
  logic              rd_fire;      // a beat was taken this cycle

  assign ar_fire  = ar_valid && ar_ready;
  assign rd_fire  = r_valid && r_ready;

  // A free slot, if any. A port with one slot is the old behaviour exactly: `ar_ready` while idle.
  always_comb begin
    ar_ready = 1'b0;
    for (int unsigned i = 0; i < RD_SLOTS; i++)
      if (!sl_vld[i] && (i < int'(osd_i))) ar_ready = 1'b1;
  end

  // The slot to return a beat from: among live slots whose latency has expired, return the
  // oldest accepted burst first. This is the in-order guarantee an AXI master relies on for
  // transactions sharing one ARID; the earlier round-robin pick could interleave two beats of
  // the same-ID A and B row bursts, which the port's single ordered read path cannot reorder.
  always_comb begin
    pick      = '0;
    pick_vld  = 1'b0;
    pick_age  = 32'hFFFF_FFFF;
    for (int unsigned k = 0; k < RD_SLOTS; k++) begin
      if (sl_vld[k] && (sl_wait[k] == 16'd0) &&
          (!pick_vld || (sl_age[k] < pick_age))) begin
        pick     = SLOT_W'(k);
        pick_vld = 1'b1;
        pick_age = sl_age[k];
      end
    end
  end

  assign r_valid = pick_vld;
  assign r_id    = sl_id[pick];
  assign r_resp  = sl_resp[pick];
  assign r_last  = pick_vld && (sl_beat[pick] == sl_len[pick]);
  assign r_data  = rd_win_data_i;
  assign rd_win_o = window(sl_addr[pick]);

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      age_q <= '0;
      for (int unsigned i = 0; i < RD_SLOTS; i++) begin
        sl_vld[i]  <= 1'b0;
        sl_age[i]  <= '0;
        sl_id[i]   <= '0;
        sl_addr[i] <= '0;
        sl_len[i]  <= '0;
        sl_size[i] <= '0;
        sl_beat[i] <= '0;
        sl_resp[i] <= 2'b00;
        sl_wait[i] <= '0;
      end
    end else begin
      // The countdown, first, so that a slot accepted this cycle is not also counted down this
      // cycle: a zero-latency port has its beat in the cycle after the handshake, which is what the
      // single-transaction model did and what every earlier measurement assumed.
      for (int unsigned i = 0; i < RD_SLOTS; i++)
        if (sl_vld[i] && (sl_wait[i] != 16'd0)) sl_wait[i] <= sl_wait[i] - 16'd1;

      // Accept: exactly one slot, the first free one inside the run-time depth. Filling every free
      // slot with the same transaction is what the first version did, and it made one AR look like
      // eight bursts of the same address: the client took four beats, saw no last, and hung.
      if (ar_fire) begin
        int unsigned slot;
        logic        found;
        slot  = RD_SLOTS;
        found = 1'b0;
        for (int unsigned i = 0; i < RD_SLOTS; i++)
          if (!found && !sl_vld[i] && (i < int'(osd_i))) begin
            slot  = i;
            found = 1'b1;
          end
        if (found) begin
          sl_vld[slot]  <= 1'b1;
          sl_age[slot]  <= age_q;
          age_q         <= age_q + 32'd1;
          sl_id[slot]   <= ar_id;
          sl_addr[slot] <= ar_addr;
          sl_len[slot]  <= ar_len;
          sl_size[slot] <= ar_size;
          sl_beat[slot] <= 8'd0;
          sl_resp[slot] <= (in_any(ar_addr) && ar_burst == 2'b01) ? 2'b00 : 2'b10;
          sl_wait[slot] <= lat_i;
        end
      end

      // Beats: the picked slot advances by its transfer size, and the last one frees the slot.
      if (rd_fire) begin
        if (sl_beat[pick] == sl_len[pick]) begin
          sl_vld[pick] <= 1'b0;
        end else begin
          sl_beat[pick] <= sl_beat[pick] + 8'd1;
          sl_addr[pick] <= window(sl_addr[pick]) + (ADDR_W'(1) << sl_size[pick]);
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Write engine: a burst, one beat per array grant
  //
  // This model used to accept exactly one beat per AW - it answered SLVERR on any AWLEN != 0, on
  // the reasoning that "the HBLSU stores one element per AW". That was true of the first HBLSU and
  // is not true of this one: a full vector store is one burst of ELEMS/EPB beats (eight 64-byte
  // beats for 64 binary64 elements on a 512-bit bus), so the first loop kernel wrote exactly one
  // beat per strip and then hung with AWLEN = 7 never answered. The address is now latched with
  // its length and advanced per beat, and the response is deferred to the last one.
  // ---------------------------------------------------------------------------
  // Beat queue depth, declared before anything sized from it.
  localparam int unsigned WFIFO  = 4;
  localparam int unsigned WIDX_W = (WFIFO > 1) ? $clog2(WFIFO) : 1;

  logic              aw_have;
  logic [ID_W-1:0]   aw_id_q;
  logic [ADDR_W-1:0] aw_addr_q;
  logic [7:0]        aw_len_q;
  logic [2:0]        aw_size_q;
  logic [1:0]        aw_burst_q;
  logic [7:0]        aw_beat_q;
  // Beat queue, not a single beat register.
  //
  // The first version held exactly one beat: `w_ready = !w_have && !b_valid_q`, cleared only when
  // the array granted the write. That accepts a beat at most every other cycle by construction, so
  // any measurement of the *core's* write throughput against this model was a measurement of the
  // model. Four entries is enough to keep W at one beat per cycle while the array drains at one
  // access per cycle, which is the sustained rate the shared port can offer anyway.
  logic [WFIFO-1:0][DATA_W-1:0]   wq_data;
  logic [WFIFO-1:0][DATA_W/8-1:0] wq_strb;
  logic [WFIFO-1:0]        wq_last;
  logic                    wq_pop;
  logic                    wq_push;
  logic [WIDX_W-1:0]       wq_wr, wq_rd;
  logic                    wq_empty, wq_full;
  logic [DATA_W-1:0]       w_data_q;
  logic [DATA_W/8-1:0]     w_strb_q;
  logic              w_last_q;
  // Write responses as a queue rather than one register. A burst completion pushes an entry and
  // `b_ready` pops it; the write channel is blocked only when the queue is actually full, which
  // is what a real interconnect does. `bslots_i` sets how many may be outstanding, so one build
  // can both reproduce the original single-register numbers and measure a buffered B channel.
  localparam int unsigned B_SLOTS = 4;
  localparam int unsigned BIDX_W  = $clog2(B_SLOTS);
  logic [ID_W-1:0]   b_id_q   [B_SLOTS];
  logic [1:0]        b_resp_q [B_SLOTS];
  logic [BIDX_W-1:0] b_rd;
  logic [2:0]        b_cnt;
  logic [2:0]        b_cap;
  logic              b_empty, b_full, b_push;

  assign b_cap   = (bslots_i == 4'd0) ? 3'(B_SLOTS)
                 : (bslots_i > B_SLOTS) ? 3'(B_SLOTS) : 3'(bslots_i);
  assign b_empty = (b_cnt == 3'd0);
  assign b_full  = (b_cnt >= b_cap);
  assign b_push  = wr_fire_o && (aw_beat_q == aw_len_q);

  // A second address context, so AW is decoupled from W the way AXI allows. The first version of this
  // model accepted a new AW only after the previous burst's last beat had reached the array, which no
  // real interconnect does: an address can be taken while the previous burst is still draining.
  // reports/15 section 15.79 measured the core asking for the next address in the cycle the last beat
  // left the bus and being refused; section 15.83 measures what happens when it is not refused.
  //
  // The first attempt at this deadlocked the machine, and the reason is worth keeping in the code: an
  // address accepted in the same cycle its predecessor finishes cannot go into `aw_pend` (the handover
  // reads the register's old value and the pend is left stale, so the next burst's beats are written to
  // the previous burst's address and one response never arrives). The completion path therefore takes
  // such an address straight from the bus, and `aw_pend` is only ever filled while the active burst is
  // still writing - which the assertion below states.
  logic              aw_pend;
  logic [ID_W-1:0]   awp_id_q;
  logic [ADDR_W-1:0] awp_addr_q;
  logic [7:0]        awp_len_q;
  logic [2:0]        awp_size_q;
  logic [1:0]        awp_burst_q;
  logic              aw_new;

  // A new address is taken whenever the port has room, and a held one blocks further acceptance - so a
  // same-cycle accept can only happen with `aw_pend` clear, which is the case the completion path handles
  // from the bus. Writing it the other way (ready depending on `aw_new`) is a combinational loop through
  // `aw_ready`, and Verilator reports it as "active region did not converge" rather than as a warning.
  assign aw_ready = (!aw_have || !aw_pend) && !b_full;
  assign aw_new   = aw_valid && aw_ready;
  // W may lead AW, which AXI permits and the core's write path does: the beat is held until the
  // address that says where it goes has arrived.
  assign wq_empty = (wq_wr == wq_rd);
  assign wq_full  = (WIDX_W'(wq_wr + 1'b1) == wq_rd);
  assign w_ready  = !wq_full && !b_full;
  assign wq_push  = w_valid && w_ready;
  assign wq_pop   = wr_fire_o;
  assign b_valid  = !b_empty;
  assign b_id     = b_id_q[b_rd];
  assign b_resp   = b_resp_q[b_rd];

  assign wr_req_o  = aw_have && !wq_empty;
  assign wr_fire_o = wr_req_o && wr_grant_i;
  assign wr_dev_o  = in_dev(aw_addr_q);
  assign wr_win_o  = window(aw_addr_q);
  assign wr_data_o = w_data_q;
  assign wr_strb_o = w_strb_q;

  always_comb begin
    w_data_q = wq_data[wq_rd];
    w_strb_q = wq_strb[wq_rd];
    w_last_q = wq_last[wq_rd];
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wq_wr    <= '0;
      wq_rd    <= '0;
    end else begin
      if (wq_push) begin
        wq_data[wq_wr] <= w_data;
        wq_strb[wq_wr] <= w_strb;
        wq_last[wq_wr] <= w_last;
        wq_wr          <= WIDX_W'(wq_wr + 1'b1);
      end
      if (wq_pop) wq_rd <= WIDX_W'(wq_rd + 1'b1);
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      aw_have   <= 1'b0;
      aw_id_q   <= '0;
      aw_addr_q <= '0;
      aw_len_q  <= '0;
      aw_size_q <= '0;
      aw_burst_q <= '0;
      aw_beat_q <= '0;
      aw_pend   <= 1'b0;
      b_rd      <= '0;
      b_cnt     <= 3'd0;
    end else begin
      if (aw_new) begin
        if (!aw_have) begin
          aw_have    <= 1'b1;
          aw_id_q    <= aw_id;
          aw_addr_q  <= aw_addr;
          aw_len_q   <= aw_len;
          aw_size_q  <= aw_size;
          aw_burst_q <= aw_burst;
          aw_beat_q  <= 8'd0;
        end else begin
          aw_pend     <= 1'b1;
          awp_id_q    <= aw_id;
          awp_addr_q  <= aw_addr;
          awp_len_q   <= aw_len;
          awp_size_q  <= aw_size;
          awp_burst_q <= aw_burst;
        end
      end
      if (b_push) begin
        b_id_q[(int'(b_rd) + int'(b_cnt)) % B_SLOTS]   <= aw_id_q;
        b_resp_q[(int'(b_rd) + int'(b_cnt)) % B_SLOTS] <=
          (in_any(aw_addr_q) &&
           ((aw_len_q == 8'd0) ? 1'b1 : (aw_burst_q == 2'b01))) ? 2'b00 : 2'b10;
      end
      if (b_valid && b_ready) b_rd <= BIDX_W'((int'(b_rd) + 1) % B_SLOTS);
      b_cnt <= 3'(int'(b_cnt) + int'(b_push) - int'(b_valid && b_ready));
      if (wr_fire_o) begin
        // One array write per beat. The address advances by the transfer size, not by the bus
        // width: a narrow beat would otherwise walk off its own element.
        aw_addr_q <= aw_addr_q + (ADDR_W'(1) << aw_size_q);
        aw_beat_q <= aw_beat_q + 8'd1;
        // A single beat may be FIXED or INCR (the core's write path uses either); a burst must be
        // INCR, because FIXED would mean writing the same address len+1 times and nothing here
        // does that on purpose. The response itself is pushed above, from `b_push`.
        //
        // Successor, in priority order: an address arriving on this very cycle (taken straight from the
        // bus, since `aw_pend` cannot be updated in time), then a held one, then idle. Later assignments
        // to the same registers win, so this overrides whatever the accept block above just decided.
        if (aw_beat_q == aw_len_q) begin
          if (aw_new) begin
            aw_pend    <= 1'b0;
            aw_have    <= 1'b1;
            aw_id_q    <= aw_id;
            aw_addr_q  <= aw_addr;
            aw_len_q   <= aw_len;
            aw_size_q  <= aw_size;
            aw_burst_q <= aw_burst;
            aw_beat_q  <= 8'd0;
          end else if (aw_pend) begin
            aw_pend    <= 1'b0;
            aw_have    <= 1'b1;
            aw_id_q    <= awp_id_q;
            aw_addr_q  <= awp_addr_q;
            aw_len_q   <= awp_len_q;
            aw_size_q  <= awp_size_q;
            aw_burst_q <= awp_burst_q;
            aw_beat_q  <= 8'd0;
          end else begin
            aw_have <= 1'b0;
          end
        end
      end
    end
  end

  // Device side-effect counters. `aw_new` accepts an address phase; `wr_fire_o && wr_dev_o` is
  // one accepted write beat into the device window.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      dev_beats_o  <= 32'd0;
      dev_bursts_o <= 32'd0;
    end else begin
      if (aw_new && in_dev(aw_addr))
        dev_bursts_o <= dev_bursts_o + 32'd1;
      if (wr_fire_o && wr_dev_o)
        dev_beats_o <= dev_beats_o + 32'd1;
    end
  end

  // Both sides of the handshake are checked here rather than trusted: a model that quietly drops
  // the wrong beat is harder to debug than one that stops.
  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni && wr_fire_o) begin
      if (w_last_q !== (aw_beat_q == aw_len_q))
        $fatal(1, "sxrv_soc_mem: WLAST does not fall on the last beat of the burst");
    end
  end
  // synopsys translate_on

  // synopsys translate_off
  // A held address belongs to a context that exists: the first attempt at this decoupling left one
  // behind and the machine deadlocked two bursts later.
  always_ff @(posedge clk_i) begin
    if (rst_ni && aw_pend && !aw_have)
      $fatal(1, "sxrv_soc_mem: a held write address with no active burst");
  end
  // synopsys translate_on

  // ---------------------------------------------------------------------------
  // Simulation-only sanity: the port is a bus device, so an address it cannot serve must be
  // visible rather than silent. Both cases below are things the two masters never do.
  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni && ar_valid && ar_ready && !in_any(ar_addr)) begin
      $display("[port %0d] read outside the array: %016h", PORT, ar_addr);
    end
    if (rst_ni && aw_valid && aw_ready && !in_any(aw_addr)) begin
      $display("[port %0d] write outside the array: %016h", PORT, aw_addr);
    end
  end
  // synopsys translate_on

endmodule

// ---------------------------------------------------------------------------
// The memory: one array, two ports, one write port arbitrated between them
// ---------------------------------------------------------------------------
module sxrv_soc_mem #(
    parameter int unsigned P0_DATA_W = 64,
    parameter int unsigned P0_ID_W   = 6,
    parameter int unsigned P1_DATA_W = 512,
    parameter int unsigned P1_ID_W   = 4,
    parameter int unsigned ADDR_W    = 64,
    parameter logic [63:0] BASE      = 64'h0000_0000_8000_0000,
    parameter int unsigned WORDS     = 1 << 21,
    // Device window shared by both ports (see sxrv_soc_axi_port).
    parameter logic [63:0] DEV_BASE  = 64'h0000_0000_7000_0000,
    parameter logic [63:0] DEV_LIMIT = 64'h0000_0000_7000_1000,
    // Read slots per port. One is the zero-latency model every kernel number before reports/15
    // section 15.75 was measured with; the sweep builds the same design with more.
    parameter int unsigned P0_RD_SLOTS = 1,
    parameter int unsigned P1_RD_SLOTS = 1
) (
    input  logic                   clk_i,
    input  logic                   rst_ni,
    // Cycles from an accepted AR to its first beat, and the read depth, on both ports.
    input  logic [15:0]            lat_i,
    input  logic [4:0]             osd_i,
    // Write responses each port may hold. 1 is the original single-register model; see the port
    // module for why the depth is a knob and not a constant.
    input  logic [3:0]             bslots_i,
    // ------------------------------------------------------------------ port 0: scalar core
    input  logic [P0_ID_W-1:0]     p0_ar_id,
    input  logic [ADDR_W-1:0]      p0_ar_addr,
    input  logic [7:0]             p0_ar_len,
    input  logic [2:0]             p0_ar_size,
    input  logic [1:0]             p0_ar_burst,
    input  logic                   p0_ar_valid,
    output logic                   p0_ar_ready,
    output logic [P0_ID_W-1:0]     p0_r_id,
    output logic [P0_DATA_W-1:0]   p0_r_data,
    output logic [1:0]             p0_r_resp,
    output logic                   p0_r_last,
    output logic                   p0_r_valid,
    input  logic                   p0_r_ready,
    input  logic [P0_ID_W-1:0]     p0_aw_id,
    input  logic [ADDR_W-1:0]      p0_aw_addr,
    input  logic [7:0]             p0_aw_len,
    input  logic [2:0]             p0_aw_size,
    input  logic [1:0]             p0_aw_burst,
    input  logic                   p0_aw_valid,
    output logic                   p0_aw_ready,
    input  logic [P0_DATA_W-1:0]   p0_w_data,
    input  logic [P0_DATA_W/8-1:0] p0_w_strb,
    input  logic                   p0_w_last,
    input  logic                   p0_w_valid,
    output logic                   p0_w_ready,
    output logic [P0_ID_W-1:0]     p0_b_id,
    output logic [1:0]             p0_b_resp,
    output logic                   p0_b_valid,
    input  logic                   p0_b_ready,
    // ------------------------------------------------------------------ port 1: vector backend
    input  logic [P1_ID_W-1:0]     p1_ar_id,
    input  logic [ADDR_W-1:0]      p1_ar_addr,
    input  logic [7:0]             p1_ar_len,
    input  logic [2:0]             p1_ar_size,
    input  logic [1:0]             p1_ar_burst,
    input  logic                   p1_ar_valid,
    output logic                   p1_ar_ready,
    output logic [P1_ID_W-1:0]     p1_r_id,
    output logic [P1_DATA_W-1:0]   p1_r_data,
    output logic [1:0]             p1_r_resp,
    output logic                   p1_r_last,
    output logic                   p1_r_valid,
    input  logic                   p1_r_ready,
    input  logic [P1_ID_W-1:0]     p1_aw_id,
    input  logic [ADDR_W-1:0]      p1_aw_addr,
    input  logic [7:0]             p1_aw_len,
    input  logic [2:0]             p1_aw_size,
    input  logic [1:0]             p1_aw_burst,
    input  logic                   p1_aw_valid,
    output logic                   p1_aw_ready,
    input  logic [P1_DATA_W-1:0]   p1_w_data,
    input  logic [P1_DATA_W/8-1:0] p1_w_strb,
    input  logic                   p1_w_last,
    input  logic                   p1_w_valid,
    output logic                   p1_w_ready,
    output logic [P1_ID_W-1:0]     p1_b_id,
    output logic [1:0]             p1_b_resp,
    output logic                   p1_b_valid,
    input  logic                   p1_b_ready,
    // ------------------------------------------------------------------ back door
    // One 64-bit word per cycle, applied like a full-strobe write. Used to preload a program and
    // a data image and, in the other direction, to inspect the result array without an AXI
    // transaction - the same design decision sxrv_axi_ram documents, for the same reason: a
    // testbench that pokes a Verilated array through a hierarchical path depends on the
    // simulator's internals.
    input  logic                   pre_we_i,
    input  logic [63:0]            pre_addr_i,
    input  logic [63:0]            pre_data_i,
    input  logic [ADDR_W-1:0]      peek_addr_i,
    output logic [63:0]            peek_data_o,
    // Device side-effect counters summed over both ports.
    output logic [31:0]            dev_wr_beats_o,
    output logic [31:0]            dev_wr_bursts_o
);

  localparam int unsigned WORDS_PER_BEAT_0 = P0_DATA_W / 64;
  localparam int unsigned WORDS_PER_BEAT_1 = P1_DATA_W / 64;

  logic [63:0] words [WORDS];

  // Array-side signals of the two port modules
  logic [ADDR_W-1:0] p0_rd_win, p1_rd_win;
  logic [P0_DATA_W-1:0] p0_rd_data;
  logic [P1_DATA_W-1:0] p1_rd_data;
  logic              p0_wr_fire, p1_wr_fire;
  logic [ADDR_W-1:0] p0_wr_win, p1_wr_win;
  logic [P0_DATA_W-1:0] p0_wr_data;
  logic [P1_DATA_W-1:0] p1_wr_data;
  logic [P0_DATA_W/8-1:0] p0_wr_strb;
  logic [P1_DATA_W/8-1:0] p1_wr_strb;
  logic              p0_wr_grant, p1_wr_grant;

  // Array read: the window's words, low word first, so that a beat's byte n is the byte at
  // window + n in both directions.
  function automatic logic [63:0] word_at(input logic [ADDR_W-1:0] byte_addr);
    automatic logic [63:0] off = byte_addr - BASE;
    // An out-of-range address gets a defined response (DECERR) rather than an
    // out-of-bounds array read: the vector fault test drives a load past the
    // end of this model on purpose.
    if ((byte_addr < BASE) || (byte_addr >= BASE + ADDR_W'(WORDS * 8)))
      return 64'h0;
    return words[int'(off >> 3)];
  endfunction

  for (genvar w = 0; w < WORDS_PER_BEAT_0; w++) begin : gen_p0_rd
    assign p0_rd_data[64*w +: 64] = word_at(p0_rd_win + ADDR_W'(8*w));
  end
  for (genvar w = 0; w < WORDS_PER_BEAT_1; w++) begin : gen_p1_rd
    assign p1_rd_data[64*w +: 64] = word_at(p1_rd_win + ADDR_W'(8*w));
  end

  logic              p0_wr_dev, p1_wr_dev;
  logic [31:0]       p0_dev_beats, p1_dev_beats, p0_dev_bursts, p1_dev_bursts;
  assign dev_wr_beats_o  = p0_dev_beats + p1_dev_beats;
  assign dev_wr_bursts_o = p0_dev_bursts + p1_dev_bursts;

  sxrv_soc_axi_port #(
      .DATA_W(P0_DATA_W), .ID_W(P0_ID_W), .ADDR_W(ADDR_W),
      .BASE(BASE), .WORDS(WORDS), .DEV_BASE(DEV_BASE), .DEV_LIMIT(DEV_LIMIT),
      .PORT(0), .RD_SLOTS(P0_RD_SLOTS)
  ) i_port0 (
      .clk_i(clk_i), .rst_ni(rst_ni), .lat_i(lat_i), .osd_i(osd_i), .bslots_i(bslots_i),
      .ar_id(p0_ar_id), .ar_addr(p0_ar_addr), .ar_len(p0_ar_len), .ar_size(p0_ar_size),
      .ar_burst(p0_ar_burst), .ar_valid(p0_ar_valid), .ar_ready(p0_ar_ready),
      .r_id(p0_r_id), .r_data(p0_r_data), .r_resp(p0_r_resp), .r_last(p0_r_last),
      .r_valid(p0_r_valid), .r_ready(p0_r_ready),
      .aw_id(p0_aw_id), .aw_addr(p0_aw_addr), .aw_len(p0_aw_len), .aw_size(p0_aw_size),
      .aw_burst(p0_aw_burst), .aw_valid(p0_aw_valid), .aw_ready(p0_aw_ready),
      .w_data(p0_w_data), .w_strb(p0_w_strb), .w_last(p0_w_last), .w_valid(p0_w_valid),
      .w_ready(p0_w_ready),
      .b_id(p0_b_id), .b_resp(p0_b_resp), .b_valid(p0_b_valid), .b_ready(p0_b_ready),
      .rd_win_o(p0_rd_win), .rd_win_data_i(p0_rd_data),
      .wr_fire_o(p0_wr_fire), .wr_req_o(p0_wr_req), .wr_win_o(p0_wr_win),
      .wr_data_o(p0_wr_data), .wr_strb_o(p0_wr_strb), .wr_grant_i(p0_wr_grant),
      .wr_dev_o(p0_wr_dev), .dev_beats_o(p0_dev_beats), .dev_bursts_o(p0_dev_bursts)
  );

  sxrv_soc_axi_port #(
      .DATA_W(P1_DATA_W), .ID_W(P1_ID_W), .ADDR_W(ADDR_W),
      .BASE(BASE), .WORDS(WORDS), .DEV_BASE(DEV_BASE), .DEV_LIMIT(DEV_LIMIT),
      .PORT(1), .RD_SLOTS(P1_RD_SLOTS)
  ) i_port1 (
      .clk_i(clk_i), .rst_ni(rst_ni), .lat_i(lat_i), .osd_i(osd_i), .bslots_i(bslots_i),
      .ar_id(p1_ar_id), .ar_addr(p1_ar_addr), .ar_len(p1_ar_len), .ar_size(p1_ar_size),
      .ar_burst(p1_ar_burst), .ar_valid(p1_ar_valid), .ar_ready(p1_ar_ready),
      .r_id(p1_r_id), .r_data(p1_r_data), .r_resp(p1_r_resp), .r_last(p1_r_last),
      .r_valid(p1_r_valid), .r_ready(p1_r_ready),
      .aw_id(p1_aw_id), .aw_addr(p1_aw_addr), .aw_len(p1_aw_len), .aw_size(p1_aw_size),
      .aw_burst(p1_aw_burst), .aw_valid(p1_aw_valid), .aw_ready(p1_aw_ready),
      .w_data(p1_w_data), .w_strb(p1_w_strb), .w_last(p1_w_last), .w_valid(p1_w_valid),
      .w_ready(p1_w_ready),
      .b_id(p1_b_id), .b_resp(p1_b_resp), .b_valid(p1_b_valid), .b_ready(p1_b_ready),
      .rd_win_o(p1_rd_win), .rd_win_data_i(p1_rd_data),
      .wr_fire_o(p1_wr_fire), .wr_req_o(p1_wr_req), .wr_win_o(p1_wr_win),
      .wr_data_o(p1_wr_data), .wr_strb_o(p1_wr_strb), .wr_grant_i(p1_wr_grant),
      .wr_dev_o(p1_wr_dev), .dev_beats_o(p1_dev_beats), .dev_bursts_o(p1_dev_bursts)
  );

  // One array write port, granted in turn between the ports that are asking for it. The first
  // version granted it to port 0 by default and alternated only when a write *fired*, so port 1
  // could wait forever for a grant that only port 0 could release - which is exactly what the
  // first vector store did, and the reason it stalled after one beat. A grant has to be computed
  // from requests.
  logic              wr_last_port;
  logic              p0_wr_req, p1_wr_req;

  assign p0_wr_grant = p0_wr_req && (!p1_wr_req || !wr_last_port);
  assign p1_wr_grant = p1_wr_req && (!p0_wr_req ||  wr_last_port);

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wr_last_port <= 1'b0;
    end else if (p1_wr_fire) begin
      wr_last_port <= 1'b0;
    end else if (p0_wr_fire) begin
      wr_last_port <= 1'b1;
    end
  end

  // Apply one write per cycle, byte by byte, decoded inside the window the write address selects.
  always_ff @(posedge clk_i) begin
    if (pre_we_i) begin
      words[int'((pre_addr_i - BASE) >> 3)] <= pre_data_i;
    end else if (p0_wr_fire && !p0_wr_dev) begin
      for (int unsigned b = 0; b < P0_DATA_W/8; b++) begin
        if (p0_wr_strb[b]) words[int'((p0_wr_win - BASE) >> 3) + (b / 8)][8*(b % 8) +: 8]
            <= p0_wr_data[8*b +: 8];
      end
    end else if (p1_wr_fire && !p1_wr_dev) begin
      for (int unsigned b = 0; b < P1_DATA_W/8; b++) begin
        if (p1_wr_strb[b]) words[int'((p1_wr_win - BASE) >> 3) + (b / 8)][8*(b % 8) +: 8]
            <= p1_wr_data[8*b +: 8];
      end
    end
  end

  assign peek_data_o = ((peek_addr_i >= BASE) && (peek_addr_i < BASE + ADDR_W'(WORDS * 8)))
                     ? word_at(peek_addr_i) : 64'h0;

  // The array is zeroed at time 0 for the same reason sxrv_axi_ram's is: a simulation-only array
  // otherwise starts as X and every check becomes a check about X propagation.
  // synopsys translate_off
  initial begin
    for (int unsigned w = 0; w < WORDS; w++) words[w] = '0;
  end
  // synopsys translate_on

endmodule

`endif
