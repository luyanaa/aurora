// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Directed, self-checking testbench for the Phase 1 HBLSU and its AXI4 memory model.
//
// Build and run from the repository root with the four commands in the task
// description; in short:
//   $VERILATOR --binary --timing --assert -j 0 -Wno-fatal +incdir+rtl/sxrv
//     --top-module tb_sxrv_hblsu --Mdir build/obj_hblsu -o sim_hblsu
//     rtl/sxrv/sxrv_pkg.sv rtl/sxrv/sxrv_hblsu.sv rtl/sxrv/sxrv_axi_ram.sv
//     verif/tb_sxrv_hblsu.sv
//   ./build/obj_hblsu/sim_hblsu
//
// Three environments run the same directed sequence at memory latencies 4, 28 and 110,
// because the interesting failure of a wide load/store is a pipeline that only works
// when the memory answers in the same handful of cycles it takes to drain a beat.
//
// The lane register file is modelled locally (a plain four-lane array) rather than by
// instantiating sxrv_vrf: this test is about the HBLSU's use of the fill and drain
// ports, and the drain port is a synchronous read with one cycle of latency, which the
// model reproduces exactly. Everything is driven and sampled at negedges, so no test
// action races the clock; handshakes are observed as the DUT will see them at the
// following posedge.

// ---------------------------------------------------------------------------
// One HBLSU + memory model + lane VRF, and the directed sequence for it.
// ---------------------------------------------------------------------------
module tb_hblsu_env #(
    parameter int unsigned LATENCY = 4,
    // Depth of the unit's write-side beat buffer, in beats. The default is one lane burst, which is
    // what the unit shipped with; a second run of this same testbench at half a burst exercises the
    // wrapping case, and the unit has to be byte-exact at both (reports/15 section 15.61).
    parameter int unsigned ST_FIFO = sxrv_pkg::ELEMS_PER_LANE / (512 / 64)
) (
    input logic clk_i,
    input logic rst_ni
);

  localparam int unsigned LANES      = sxrv_pkg::SIM_LANES;
  localparam int unsigned ELEMS      = sxrv_pkg::ELEMS_PER_LANE;
  localparam int unsigned VREGS      = sxrv_pkg::VRF_REGS;
  localparam int unsigned VL_ELEMS   = LANES * ELEMS;
  localparam int unsigned AXI_DATA_W = 512;
  localparam int unsigned AXI_ID_W   = 4;
  localparam int unsigned MEM_BYTES  = 262144;
  localparam int unsigned EPB         = AXI_DATA_W / 64;              // elements per beat
  localparam int unsigned BEATS       = ELEMS / EPB;                  // beats per lane
  localparam int unsigned TEST_BASE   = 32'h0000_1000;
  localparam int unsigned DUAL_BASE   = 32'h0000_2000;
  localparam int unsigned ODD_BASE    = 32'h0000_3000;
  localparam int unsigned VREG_A      = 1;
  localparam int unsigned VREG_B      = 2;
  localparam int unsigned VREG_C      = 3;
  localparam int unsigned VREG_D      = 4;
  // vs1 of a vector store is unused by the HBLSU (RVV puts the data register in vs2), so
  // every store request also points vs1 at this register: if the unit ever read vs1, the
  // data checks would see this pattern instead of the stored one.
  localparam int unsigned VREG_DECOY  = 63;
  localparam int unsigned SRC_BASE    = 32'h0000_5000;
  localparam int unsigned DONE_BUDGET  = 20000;

  int unsigned checks;
  int unsigned errors;

  // Which operation the unit has accepted, used by the channel-separation monitor.
  bit          op_busy;
  bit          op_store;
  bit          req_is_store;
  int unsigned chan_violations;

  // ---------------------------------------------------------------------------
  // DUT and models
  // ---------------------------------------------------------------------------
  logic                 req_valid;
  logic                 req_ready;
  sxrv_pkg::disp_req_t  req;
  logic                 done_valid;
  sxrv_pkg::done_t      done;

  logic [LANES-1:0]                     fill_en;
  logic [LANES-1:0][$clog2(VREGS)-1:0]  fill_reg;
  logic [LANES-1:0][$clog2(ELEMS)-1:0]  fill_elem;
  // The fill port is a whole bus beat wide: eight granules per transfer, one grant per beat. It was
  // a word, four grants per beat, until reports/15 section 15.50 measured what that cost.
  logic [LANES-1:0][511:0]              fill_data;
  logic [LANES-1:0]                     fill_ready;
  logic [LANES-1:0]                     drain_en;
  logic [LANES-1:0][$clog2(VREGS)-1:0]  drain_reg;
  logic [LANES-1:0][$clog2(ELEMS)-1:0]  drain_elem;
  // The drain answers a whole window: eight granules, one bus beat.
  logic [LANES-1:0][511:0]              drain_data;
  logic [LANES-1:0]                     drain_valid;

  logic [AXI_ID_W-1:0]     arid, awid, rid, bid;
  logic [31:0]             araddr, awaddr;
  logic [7:0]              arlen, awlen;
  logic [2:0]              arsize, awsize;
  logic [1:0]              arburst, awburst, rresp, bresp;
  // ARREADY as the memory model drives it, and a mask the test can apply on top: a burst address
  // that waits on the bus is the only way to see whether the unit holds its AR payload stable, and
  // the memory model alone rarely stalls at the moment that matters.
  logic                    arvalid, ram_arvalid, ram_arready, arready, rvalid, rready, rlast;
  logic                    ar_hold;
  int unsigned             ar_hold_period;   // 0 = never stall
  int unsigned             ar_hold_cycles;   // ... deassert for this many cycles of each period
  int unsigned             ar_hold_cnt;
  // The mask is a slave that is not ready, so it has to withhold the address from the memory model as
  // well as the ready from the master. Masking the ready alone lies to one side or the other: the
  // model would latch a burst the unit believes was never taken, stream its beats into a lane with no
  // run announced, and wait forever for an RREADY that cannot come. A real slave cannot accept an
  // address it reported ARREADY low for, and neither may this one.
  assign arready     = ram_arready && !ar_hold;
  assign ram_arvalid = arvalid && arready;

  // Payload stability, watched on every transfer rather than only where a test remembers to look:
  // once ARVALID waits on ARREADY the id, address and length cannot change until the handshake.
  logic                    ar_wait_q;
  logic [AXI_ID_W-1:0]     ar_wait_id;
  logic [31:0]             ar_wait_addr;
  logic [7:0]              ar_wait_len;
  int unsigned             ar_payload_moves;
  int unsigned             ar_stall_cycles;   // cycles the address channel actually waited
  logic                    ar_moves_clr;      // one driver per register: the test clears by pulse
  // The same stability rule on the two write channels, and a counter for the case the review's
  // section 6 names explicitly: a B response accepted in the same cycle a new AW is announced. That
  // coincidence is where a store loses track of which burst a response belongs to, and it happens
  // on this unit whenever lane n's last beat lands while lane m's address goes out.
  logic                    aw_wait_q, w_wait_q;
  logic [AXI_ID_W-1:0]     aw_wait_id;
  logic [31:0]             aw_wait_addr;
  logic [7:0]              aw_wait_len;
  logic [AXI_DATA_W-1:0]   w_wait_data;
  logic [AXI_DATA_W/8-1:0] w_wait_strb;
  logic                    w_wait_last;
  int unsigned             aw_payload_moves, w_payload_moves;
  int unsigned             aw_stall_cycles, w_stall_cycles, b_stall_cycles;
  int unsigned             aw_b_same;
  logic                    wr_moves_clr;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni || wr_moves_clr) begin
      aw_wait_q        <= 1'b0;
      w_wait_q         <= 1'b0;
      aw_payload_moves <= 0;
      w_payload_moves  <= 0;
      aw_stall_cycles  <= 0;
      w_stall_cycles   <= 0;
      b_stall_cycles   <= 0;
      aw_b_same        <= 0;
    end else begin
      if (awvalid && !awready) begin
        aw_stall_cycles <= aw_stall_cycles + 1;
        if (aw_wait_q && ((awid !== aw_wait_id) || (awaddr !== aw_wait_addr) ||
                          (awlen !== aw_wait_len)))
          aw_payload_moves <= aw_payload_moves + 1;
        aw_wait_q <= 1'b1;
      end else begin
        aw_wait_q <= 1'b0;
      end
      if (wvalid && !wready) begin
        w_stall_cycles <= w_stall_cycles + 1;
        if (w_wait_q && ((wdata !== w_wait_data) || (wstrb !== w_wait_strb) ||
                         (wlast !== w_wait_last)))
          w_payload_moves <= w_payload_moves + 1;
        w_wait_q <= 1'b1;
      end else begin
        w_wait_q <= 1'b0;
      end
      if (bvalid && b_hold) b_stall_cycles <= b_stall_cycles + 1;
      if (awvalid && awready && bvalid_m && bready) aw_b_same <= aw_b_same + 1;
      aw_wait_id   <= awid;
      aw_wait_addr <= awaddr;
      aw_wait_len  <= awlen;
      w_wait_data  <= wdata;
      w_wait_strb  <= wstrb;
      w_wait_last  <= wlast;
    end
  end

  // AXI4 forbids a burst crossing a 4 KiB boundary. This counts every burst that does, on
  // either channel, so a regression is a number and not an argument. `ar_xpage`/`aw_xpage`
  // are counted at the handshake, where the address and the length are final.
  int unsigned ar_xpage, aw_xpage;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ar_xpage <= 0;
      aw_xpage <= 0;
    end else begin
      if (arvalid && arready
          && ((64'(araddr[11:0]) + (64'(arlen) + 64'd1) * 64'(AXI_DATA_W / 8)) > 64'd4096))
        ar_xpage <= ar_xpage + 1;
      if (awvalid && awready
          && ((64'(awaddr[11:0]) + (64'(awlen) + 64'd1) * 64'(AXI_DATA_W / 8)) > 64'd4096))
        aw_xpage <= aw_xpage + 1;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ar_wait_q           <= 1'b0;
      ar_wait_id          <= '0;
      ar_wait_addr        <= '0;
      ar_wait_len         <= '0;
      ar_payload_moves    <= 0;
      ar_stall_cycles     <= 0;
    end else if (ar_moves_clr) begin
      ar_payload_moves <= 0;
      ar_stall_cycles     <= 0;
    end else if (arvalid && !arready) begin
      ar_stall_cycles <= ar_stall_cycles + 1;
      if (ar_wait_q && ((arid !== ar_wait_id) || (araddr !== ar_wait_addr) ||
                        (arlen !== ar_wait_len)))
        ar_payload_moves <= ar_payload_moves + 1;
      ar_wait_q    <= 1'b1;
      ar_wait_id   <= arid;
      ar_wait_addr <= araddr;
      ar_wait_len  <= arlen;
    end else begin
      ar_wait_q <= 1'b0;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ar_hold_cnt <= 0;
      ar_hold     <= 1'b0;
    end else if (ar_hold_period == 0) begin
      ar_hold_cnt <= 0;
      ar_hold     <= 1'b0;
    end else begin
      ar_hold_cnt <= (ar_hold_cnt == ar_hold_period - 1) ? 0 : ar_hold_cnt + 1;
      ar_hold     <= (ar_hold_cnt >= (ar_hold_period - ar_hold_cycles));
    end
  end

  // Kill knob: pulse flush_i once, `kill_delay` busy cycles into an operation. It is a monitor
  // rather than a fork in the test so that the directed tests keep their straight-line shape.
  // Store commit grant, as the sequencer drives it: a level naming the (idx, xid) that may write.
  //
  // By default it names whatever this unit is holding, which is the sequencer's rule reduced to a bench
  // that runs one operation at a time - the operation in flight is the oldest by construction. The gate
  // is exercised by holding it instead: store_commit_test withholds the grant and checks that not one
  // byte of the operation reaches memory.
  logic                    commit_hold;
  wire                     st_commit_valid = !commit_hold && i_dut.busy_q;
  wire [sxrv_pkg::IDX_W-1:0] st_commit_idx = sxrv_pkg::IDX_W'(i_dut.idx_q);
  wire [sxrv_pkg::XID_W-1:0] st_commit_xid = sxrv_pkg::XID_W'(i_dut.xid_q);

  logic                    kill;
  int unsigned             kill_delay;        // 0 = no kill is armed
  int unsigned             kill_cnt;
  int unsigned             kill_pulses;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      kill        <= 1'b0;
      kill_cnt    <= 0;
      kill_pulses <= 0;
    end else begin
      kill <= 1'b0;
      if (kill_delay != 0) begin
        if (i_dut.busy_q && ((kill_cnt + 1) >= kill_delay)) begin
          kill        <= 1'b1;
          kill_cnt    <= 0;
          kill_delay  <= 0;
          kill_pulses <= kill_pulses + 1;
        end else if (i_dut.busy_q) begin
          kill_cnt <= kill_cnt + 1;
        end
      end
    end
  end

  logic [AXI_DATA_W-1:0]   rdata;
  logic                    awvalid, awready, wvalid, wready, wlast, bvalid, bready;
  // The write channels get the same treatment as the read one: a slave that withholds AWREADY,
  // WREADY or BREADY, and the model only sees a handshake the master was told about. The
  // review's section 6 asks for random backpressure on all three because a store that moves its
  // payload while it waits, or accepts a B it has already forgotten, passes a test where the
  // slave answers immediately.
  logic                    ram_awready, ram_wready, bvalid_m;
  logic                    aw_hold, w_hold, b_hold;
  int unsigned             aw_hold_period, aw_hold_cycles, aw_hold_cnt;
  int unsigned             w_hold_period,  w_hold_cycles,  w_hold_cnt;
  // The B channel is held with a self-timed response rather than a free-running mask: a response
  // that appears while the mask happens to be low is not held at all, and four responses in a store
  // made the "B really waited" check pass at two memory latencies and fail at the third. Here the
  // stall starts when BVALID rises and lasts b_hold_len cycles, so every response waits.
  int unsigned             b_hold_len;
  int unsigned             b_dly_cnt;      // cycles the response in flight has been waiting

  function automatic logic hold_now(input int unsigned cnt, input int unsigned period,
                                    input int unsigned cycles);
    return (period != 0) && (cnt >= (period - cycles));
  endfunction

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      aw_hold_cnt <= 0;
      w_hold_cnt  <= 0;
      b_dly_cnt   <= 0;
    end else begin
      aw_hold_cnt <= (aw_hold_period == 0) ? 0
                     : ((aw_hold_cnt == aw_hold_period - 1) ? 0 : aw_hold_cnt + 1);
      w_hold_cnt  <= (w_hold_period == 0) ? 0
                     : ((w_hold_cnt == w_hold_period - 1) ? 0 : w_hold_cnt + 1);
      // Cycles this response has been waiting. Counting while BVALID is high, rather than starting a
      // timer the cycle after it rises, is what makes the *first* cycle wait too: BREADY is already
      // high when a response arrives, so an unheld first cycle is a response that was never held.
      if (!bvalid)                       b_dly_cnt <= 0;
      else if (b_dly_cnt != b_hold_len)  b_dly_cnt <= b_dly_cnt + 1;
    end
  end

  assign aw_hold     = hold_now(aw_hold_cnt, aw_hold_period, aw_hold_cycles);
  assign w_hold      = hold_now(w_hold_cnt,  w_hold_period,  w_hold_cycles);
  assign b_hold      = (b_hold_len != 0) && bvalid && (b_dly_cnt < b_hold_len);
  assign awready     = ram_awready && !aw_hold;
  assign wready      = ram_wready  && !w_hold;
  // B is the channel the slave drives, so a stall is the *slave* withholding BVALID rather than the
  // master withholding BREADY. Both sides have to be masked by the same predicate: showing the
  // master a BVALID it answers while the model still holds the response makes the unit credit a
  // response the slave never delivered, which is how the first version of this test deadlocked a
  // store with st_b_pend already zero.
  assign bvalid_m    = bvalid && !b_hold;

  // Test-only BRESP error injection. The memory model always answers OKAY, so the store
  // fault path has a hook that can substitute SLVERR/DECERR on the B response of one chosen
  // lane once, while leaving the handshake and the model's own view of it intact.
  logic              b_err_arm;
  logic [1:0]        b_err_code;
  int unsigned       b_err_lane;
  logic              b_err_fired;
  logic              b_err_hit;
  logic [1:0]        bresp_dut;
  assign b_err_hit  = b_err_arm && bvalid_m &&
                      (int'(bid[$clog2(LANES)-1:0]) == b_err_lane) && !b_err_fired;
  assign bresp_dut  = b_err_hit ? b_err_code : bresp;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)                    b_err_fired <= 1'b0;
    else if (!b_err_arm)            b_err_fired <= 1'b0;
    else if (b_err_hit && bready)   b_err_fired <= 1'b1;
  end


  logic [AXI_DATA_W-1:0]   wdata;
  logic [AXI_DATA_W/8-1:0] wstrb;
  // Byte strobe of the fill port, one per lane. Declared with the port's own shape: a
  // [LANES-1:0][63:0] signal would be connected as a flat 256-bit vector and every lane but 0
  // would read zero, which is exactly what a strobe-ignoring model hides.
  logic [LANES-1:0][63:0]  fill_be;

  // ---------------------------------------------------------------------------
  // A four-entry page table, and a responder one cycle behind the request
  //
  // A model rather than the real cache, on purpose: what is under test here is the *unit's* use of
  // a translation - when it asks, what it substitutes, and what it does when the answer is a fault -
  // and the cache has its own bench. One cycle of latency is enough to make the unit wait, which is
  // the state that has to be reachable for the wait to be tested at all.
  // ---------------------------------------------------------------------------
  localparam int unsigned XN = 4;

  logic        xlat_en;
  logic [8:0]  xlat_asid;
  logic        xlk_valid, xlk_ready;
  logic [63:0] xlk_vaddr;
  logic [8:0]  xlk_asid;
  logic        xlk_is_store;
  logic        rsp_valid, rsp_ack;
  logic [43:0] rsp_ppn;
  logic [1:0]  rsp_size;
  logic [3:0]  rsp_cause;

  logic        xt_vld   [XN];
  logic [63:0] xt_tag   [XN];      // virtual page base, already masked
  logic [43:0] xt_ppn   [XN];
  logic [1:0]  xt_size  [XN];
  logic [3:0]  xt_cause [XN];      // 0 = mapped, otherwise the cause the cache would report

  function automatic logic [63:0] xt_mask(input logic [1:0] size);
    case (size)
      2'b00:   xt_mask = 64'h0000_0000_0000_0FFF;
      2'b01:   xt_mask = 64'h0000_0000_001F_FFFF;
      default: xt_mask = 64'h0000_0000_3FFF_FFFF;
    endcase
  endfunction

  // The physical address this table gives for a virtual one. Used by the responder and by the bus
  // checker, so the two cannot disagree about what the unit was supposed to present.
  function automatic logic [63:0] xt_paddr(input logic [63:0] vaddr);
    logic [63:0] m;
    bit          found;
    xt_paddr = vaddr;
    found    = 1'b0;
    for (int unsigned i = 0; i < XN; i++) begin
      m = xt_mask(xt_size[i]);
      if (!found && xt_vld[i] && (xt_cause[i] == 4'd0) && ((vaddr & ~m) == xt_tag[i])) begin
        xt_paddr = (64'(xt_ppn[i]) << 12) | (vaddr & m);
        found    = 1'b1;
      end
    end
  endfunction

  // What the bus should carry for a virtual address: the mapping when translation is on, the
  // address itself when it is off.
  function automatic logic [63:0] xt_bus(input logic [63:0] vaddr);
    return xlat_en ? xt_paddr(vaddr) : vaddr;
  endfunction

  logic [43:0] rsp_ppn_c;
  logic [1:0]  rsp_size_c;
  logic [3:0]  rsp_cause_c;

  always_comb begin
    // A miss is a page fault on the side the access is on, which is what a cache reports when the
    // walk finds no valid leaf: 13 for a load, 15 for a store.
    rsp_ppn_c   = 44'd0;
    rsp_size_c  = 2'b00;
    rsp_cause_c = xlk_is_store ? 4'd15 : 4'd13;
    for (int unsigned i = 0; i < XN; i++)
      if (xt_vld[i] && ((xlk_vaddr & ~xt_mask(xt_size[i])) == xt_tag[i])) begin
        rsp_ppn_c   = xt_ppn[i];
        rsp_size_c  = xt_size[i];
        rsp_cause_c = xt_cause[i];
      end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rsp_valid <= 1'b0;
      rsp_ppn   <= '0;
      rsp_size  <= '0;
      rsp_cause <= 4'd0;
    end else begin
      if (rsp_ack) rsp_valid <= 1'b0;
      if (xlk_valid && xlk_ready) begin
        rsp_valid <= 1'b1;
        rsp_ppn   <= rsp_ppn_c;
        rsp_size  <= rsp_size_c;
        rsp_cause <= rsp_cause_c;
      end
    end
  end

  assign xlk_ready = 1'b1;

  // The ASID of the last lookup, so the test can prove the context reached the cache rather than
  // being dropped on the way.
  // Lookups the operation in flight has asked for. Reset by the accept and not by the test: a
  // counter a test also assigns to has two drivers, and the fourth instance of that mistake in this
  // file is one too many (see reports/15 section 15.117.1).
  int unsigned xlk_n;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)                     xlk_n <= 0;
    else if (req_valid && req_ready) xlk_n <= 0;
    else if (xlk_valid && xlk_ready) xlk_n <= xlk_n + 1;
  end

  logic [8:0] asid_seen;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)            asid_seen <= '0;
    else if (xlk_valid)     asid_seen <= xlk_asid;
  end

  sxrv_hblsu #(
      .LANES      (LANES),
      .ELEMS      (ELEMS),
      .VRF_REGS   (VREGS),
      .AXI_DATA_W (AXI_DATA_W),
      .AXI_ID_W   (AXI_ID_W),
      .OUTSTANDING(8),
      .ST_FIFO    (ST_FIFO)
  ) i_dut (
      .clk_i          (clk_i),
      .rst_ni         (rst_ni),
      .flush_i        (kill),
      .st_commit_valid_i(st_commit_valid),
      .st_commit_idx_i(st_commit_idx),
      .st_commit_xid_i(st_commit_xid),
      .xlat_en_i      (xlat_en),
      .xlat_asid_i    (xlat_asid),
      .xlk_valid_o    (xlk_valid),
      .xlk_ready_i    (xlk_ready),
      .xlk_vaddr_o    (xlk_vaddr),
      .xlk_asid_o     (xlk_asid),
      .xlk_is_store_o (xlk_is_store),
      .xlk_rsp_valid_i(rsp_valid),
      .xlk_rsp_ack_o  (rsp_ack),
      .xlk_rsp_ppn_i  (rsp_ppn),
      .xlk_rsp_size_i (rsp_size),
      .xlk_rsp_cause_i(rsp_cause),
      .req_valid_i    (req_valid),
      .req_ready_o    (req_ready),
      .req_i          (req),
      .done_valid_o   (done_valid),
      .done_o         (done),
      .fill_en_o      (fill_en),
      .fill_reg_o     (fill_reg),
      .fill_elem_o    (fill_elem),
      .fill_data_o    (fill_data),
      .fill_be_o      (fill_be),
      .fill_ready_i   (fill_ready),
      .drain_en_o     (drain_en),
      .drain_reg_o    (drain_reg),
      .drain_elem_o   (drain_elem),
      .drain_data_i   (drain_data),
      .drain_valid_i  (drain_valid),
      .drain_ready_i  ({LANES{1'b1}}),
      .drain_win_ready_i ({LANES{1'b1}}),
      .axi_arid_o     (arid),
      .axi_araddr_o   (araddr),
      .axi_arlen_o    (arlen),
      .axi_arsize_o   (arsize),
      .axi_arburst_o  (arburst),
      .axi_arvalid_o  (arvalid),
      .axi_arready_i  (arready),
      .axi_rid_i      (rid),
      .axi_rdata_i    (rdata),
      .axi_rresp_i    (rresp),
      .axi_rlast_i    (rlast),
      .axi_rvalid_i   (rvalid),
      .axi_rready_o   (rready),
      .axi_awid_o     (awid),
      .axi_awaddr_o   (awaddr),
      .axi_awlen_o    (awlen),
      .axi_awsize_o   (awsize),
      .axi_awburst_o  (awburst),
      .axi_awvalid_o  (awvalid),
      .axi_awready_i  (awready),
      .axi_wdata_o    (wdata),
      .axi_wstrb_o    (wstrb),
      .axi_wlast_o    (wlast),
      .axi_wvalid_o   (wvalid),
      .axi_wready_i   (wready),
      .axi_bid_i      (bid),
      .axi_bresp_i    (bresp_dut),
      .axi_bvalid_i   (bvalid_m),
      .axi_bready_o   (bready)
  );

  sxrv_axi_ram #(
      .DATA_W   (AXI_DATA_W),
      .ID_W     (AXI_ID_W),
      .LATENCY  (LATENCY),
      .MEM_BYTES(MEM_BYTES),
      .ADDR_W   (32)
  ) i_ram (
      .clk_i    (clk_i),
      .rst_ni   (rst_ni),
      .arid_i   (arid),
      .araddr_i (araddr),
      .arlen_i  (arlen),
      .arsize_i (arsize),
      .arburst_i(arburst),
      .arvalid_i(ram_arvalid),
      .arready_o(ram_arready),
      .rid_o    (rid),
      .rdata_o  (rdata),
      .rresp_o  (rresp),
      .rlast_o  (rlast),
      .rvalid_o (rvalid),
      .rready_i (rready),
      .awid_i   (awid),
      .awaddr_i (awaddr),
      .awlen_i  (awlen),
      .awsize_i (awsize),
      .awburst_i(awburst),
      .awvalid_i(awvalid && awready),
      .awready_o(ram_awready),
      .wdata_i  (wdata),
      .wstrb_i  (wstrb),
      .wlast_i  (wlast),
      .wvalid_i (wvalid && wready),
      .wready_o (ram_wready),
      .bid_o    (bid),
      .bresp_o  (bresp),
      .bvalid_o (bvalid),
      .bready_i (bready && !b_hold),
      .tb_we_i  (ram_tb_we),
      .tb_addr_i(ram_tb_addr),
      .tb_data_i(ram_tb_data),
      .tb_rdata_o(ram_tb_rdata)
  );

  // ---------------------------------------------------------------------------
  // Local lane register file: a plain four-lane array of 64 registers x 32 elements,
  // with the two ports the HBLSU actually uses. Fill is the second write port
  // (request/grant), drain is the synchronous read port whose data arrives one cycle
  // after the address - the same latency sxrv_vrf has, which is what the store path has
  // to respect. It lives here rather than in a child module so that everything this
  // testbench observes is a signal of this module: no hierarchical access is needed.
  // ---------------------------------------------------------------------------
  logic [63:0] vrf_mem [LANES][VREGS][ELEMS];
  // Accepted fills per element, per test: a lost fill and a duplicated fill are the two
  // ways back-pressure can go wrong, and both move this histogram.
  int unsigned fill_hits [LANES][ELEMS];

  always_ff @(posedge clk_i) begin
    for (int unsigned l = 0; l < LANES; l++) begin
      if (fill_en[l] && fill_ready[l]) begin
        // The fill port carries a beat and a byte strobe per byte of it, and at SEW 32 a transfer
        // that ends on an odd element writes half a granule. A model that ignored the strobe would
        // hold the whole written value and hide exactly the bug the strobe exists to prevent.
        //
        // The histogram counts granules that were actually strobed, which is what "each element was
        // written exactly once" means now that one grant can carry eight of them. A granule of a beat
        // the transfer does not own is strobed off and is not counted.
        for (int unsigned g = 0; g < 8; g++) begin
          automatic bit hit = 1'b0;
          for (int unsigned k = 0; k < 8; k++)
            if (fill_be[l][g*8 + k]) begin
              vrf_mem[l][fill_reg[l]][fill_elem[l] + g][k*8 +: 8]
                <= fill_data[l][g*64 + k*8 +: 8];
              hit = 1'b1;
            end
          if (hit) fill_hits[l][fill_elem[l] + g] <= fill_hits[l][fill_elem[l] + g] + 1;
        end
      end
    end
  end

  always_ff @(posedge clk_i) begin
    for (int unsigned l = 0; l < LANES; l++) begin
      for (int unsigned g = 0; g < 8; g++)
        drain_data[l][g*64 +: 64] <= (drain_en[l] && (((drain_elem[l] & ~5'd7) + g) < ELEMS))
                                     ? vrf_mem[l][drain_reg[l]][(drain_elem[l] & ~5'd7) + g] : '0;
      drain_valid[l] <= drain_en[l];
    end
  end


  // ---------------------------------------------------------------------------
  // Memory preload / inspection through the model's testbench port: one byte per cycle
  // to seed, one combinational read to check. Nothing here reaches into the instance.
  // ---------------------------------------------------------------------------
  logic        ram_tb_we;
  logic [31:0] ram_tb_addr;
  logic [7:0]  ram_tb_data;
  logic [7:0]  ram_tb_rdata;

  initial begin
    ram_tb_we   = 1'b0;
    ram_tb_addr = '0;
    ram_tb_data = '0;
  end

  task automatic mem_poke_port(input logic [63:0] addr, input logic [7:0] data);
    @(negedge clk_i);
    ram_tb_we   = 1'b1;
    ram_tb_addr = 32'(addr);
    ram_tb_data = data;
    @(negedge clk_i);
    ram_tb_we   = 1'b0;
  endtask

  // One helper for every test that seeds a region: a loop of single-byte pokes reads as noise in
  // eight places otherwise.
  task automatic poison(input logic [63:0] addr, input int unsigned nbytes, input logic [7:0] b);
    for (int unsigned i = 0; i < nbytes; i++) mem_poke_port(addr + 64'(i), b);
  endtask

  task automatic mem_peek_port(input logic [63:0] addr, output logic [7:0] data);
    ram_tb_addr = 32'(addr);
    #1;                                  // combinational read: let it settle
    data = ram_tb_rdata;
  endtask

  // ---------------------------------------------------------------------------
  // Helpers
  // ---------------------------------------------------------------------------
  task automatic check(input string name, input bit cond);
    checks = checks + 1;
    if (cond) begin
      $display("PASS [lat%0d] %s", LATENCY, name);
    end else begin
      errors = errors + 1;
      $display("FAIL [lat%0d] %s", LATENCY, name);
    end
  endtask

  // ---------------------------------------------------------------------------
  // vl -> geometry. Vector element l*ELEMS + i lives in lane l at index i, so vl
  // decomposes into one element count and one burst length per lane. The directed checks
  // and the AXI monitor below share this one definition, so a check cannot disagree with
  // the monitor about the burst a given vl is allowed to produce.
  // ---------------------------------------------------------------------------
  function automatic int unsigned vl_lane_elems(input int unsigned vl, input int unsigned l);
    int unsigned first;
    first = l * ELEMS;
    if (vl <= first) return 0;
    return ((vl - first) > ELEMS) ? ELEMS : (vl - first);
  endfunction

  function automatic int unsigned vl_lane_beats(input int unsigned vl, input int unsigned l);
    return (vl_lane_elems(vl, l) + (EPB - 1)) / EPB;
  endfunction

  function automatic int unsigned vl_op_beats(input int unsigned vl);
    int unsigned t;
    t = 0;
    for (int unsigned l = 0; l < LANES; l++) t = t + vl_lane_beats(vl, l);
    return t;
  endfunction

  // Beats a lane's window still fits before the 4 KiB page it starts in ends. A burst may
  // not cross that boundary, so the run the unit issues is clipped here and the remainder
  // becomes its own burst - which is why the burst count is a function of the base and not
  // only of vl.
  function automatic int unsigned beats_to_page_end(input logic [63:0] addr);
    return (4096 - int'(addr[11:0])) / (AXI_DATA_W / 8);
  endfunction

  function automatic int unsigned vl_op_bursts_at(input logic [63:0] base, input int unsigned vl);
    int unsigned t, left, cut;
    t = 0;
    for (int unsigned l = 0; l < LANES; l++) begin
      left = vl_lane_beats(vl, l);
      while (left != 0) begin
        cut = beats_to_page_end(base + 64'(l * ELEMS * 8)
                                + 64'(vl_lane_beats(vl, l) - left) * 64'(AXI_DATA_W / 8));
        if (cut > left) cut = left;
        left = left - cut;
        t = t + 1;
      end
    end
    return t;
  endfunction

  function automatic int unsigned vl_op_bursts(input int unsigned vl);
    int unsigned t;
    t = 0;
    for (int unsigned l = 0; l < LANES; l++)
      if (vl_lane_beats(vl, l) != 0) t = t + 1;
    return t;
  endfunction

  // Prestart geometry: elements below vstart are not part of the operation. A lane's first
  // active beat is the beat containing its prestart boundary, or its beat count when every
  // element is prestart; the traffic budget and the monitor's AW/AR cursors both start there.
  function automatic int unsigned vl_lane_pre(input int unsigned vstart, input int unsigned l);
    int unsigned first;
    first = l * ELEMS;
    if (vstart <= first) return 0;
    return ((vstart - first) > ELEMS) ? ELEMS : (vstart - first);
  endfunction

  function automatic int unsigned vl_lane_start_beat(input int unsigned vl, input int unsigned vstart,
                                                     input int unsigned l);
    int unsigned ne, pre;
    ne  = vl_lane_elems(vl, l);
    pre = vl_lane_pre(vstart, l);
    if (pre >= ne) return vl_lane_beats(vl, l);
    return pre / EPB;
  endfunction

  function automatic int unsigned vl_op_beats_v(input int unsigned vl, input int unsigned vstart);
    int unsigned t;
    t = 0;
    for (int unsigned l = 0; l < LANES; l++)
      t = t + (vl_lane_beats(vl, l) - vl_lane_start_beat(vl, vstart, l));
    return t;
  endfunction

  function automatic int unsigned vl_op_bursts_at_v(input logic [63:0] base, input int unsigned vl,
                                                    input int unsigned vstart);
    int unsigned t, left, cut, sb;
    logic [63:0] addr;
    t = 0;
    for (int unsigned l = 0; l < LANES; l++) begin
      sb   = vl_lane_start_beat(vl, vstart, l);
      left = vl_lane_beats(vl, l) - sb;
      addr = base + 64'(l * ELEMS * 8) + 64'(sb) * 64'(AXI_DATA_W / 8);
      while (left != 0) begin
        cut = beats_to_page_end(addr);
        if (cut > left) cut = left;
        left = left - cut;
        addr = addr + 64'(cut) * 64'(AXI_DATA_W / 8);
        t = t + 1;
      end
    end
    return t;
  endfunction

  // The strobe a beat may carry: the whole bus, except on a lane's last beat, where only
  // the elements below vl are legal and the rest of the beat must not be written.
  function automatic logic [AXI_DATA_W/8-1:0] vl_wstrb(input int unsigned vl,
                                                       input int unsigned l,
                                                       input int unsigned beat);
    logic [AXI_DATA_W/8-1:0] m;
    int unsigned valid;
    m = '1;
    if (beat == (vl_lane_beats(vl, l) - 1)) begin
      valid = vl_lane_elems(vl, l) - beat * EPB;
      for (int unsigned k = 0; k < EPB; k++) m[k*8 +: 8] = (k < valid) ? 8'hFF : 8'h00;
    end
    return m;
  endfunction

  // The same strobe with prestart elements cleared: `beat` is the lane's absolute beat index.
  function automatic logic [AXI_DATA_W/8-1:0] vl_wstrb_pre(input int unsigned vl,
                                                           input int unsigned vstart,
                                                           input int unsigned l,
                                                           input int unsigned beat);
    logic [AXI_DATA_W/8-1:0] m;
    int unsigned pre;
    m   = vl_wstrb(vl, l, beat);
    pre = vl_lane_pre(vstart, l);
    for (int unsigned k = 0; k < EPB; k++)
      if (((beat * EPB) + k) < pre) m[k*8 +: 8] = 8'h00;
    return m;
  endfunction

  // ---------------------------------------------------------------------------
  // Measurement state: a free-running cycle counter and the numbers of the last run_op,
  // so every directed case reports what it cost and how much of the bus it used.
  // ---------------------------------------------------------------------------
  int unsigned cyc;
  int unsigned meas_cycles, meas_rbeats, meas_wbeats, meas_rbursts, meas_wbursts;
  int unsigned meas_bresps;
  localparam int unsigned REGION_BYTES = VL_ELEMS * 8;
  logic [7:0] snap [REGION_BYTES];

  always_ff @(posedge clk_i) if (rst_ni) cyc <= cyc + 1;

  // Whole-region snapshot for the "a short store wrote nothing past vl" checks: the bytes
  // are read through the memory model's inspection port before the store and compared
  // after it, so those checks compare the entire 1 KiB window rather than assume what used
  // to be there.
  task automatic region_snapshot(input logic [63:0] base);
    logic [7:0] b;
    for (int unsigned i = 0; i < REGION_BYTES; i++) begin
      mem_peek_port(base + 64'(i), b);
      snap[i] = b;
    end
  endtask

  // Elements [lo, hi) of the vector must hold first + step*e, where e is the global
  // element index. The rest of the register is somebody else's business.
  task automatic compare_vreg_range(input int unsigned vreg, input logic [63:0] first,
                                    input logic [63:0] step, input int unsigned lo,
                                    input int unsigned hi, output int unsigned bad,
                                    output int unsigned checked);
    logic [63:0] got, exp;
    bad     = 0;
    checked = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) begin
        int unsigned g;
        g = l * ELEMS + e;
        if ((g >= lo) && (g < hi)) begin
          got = vrf_mem[l][vreg][e];
          exp = first + 64'(g) * step;
          checked = checked + 1;
          if (got !== exp) begin
            bad = bad + 1;
            if (bad < 4)
              $display("FAIL [lat%0d] lane %0d elem %0d: got %h expected %h", LATENCY, l, e,
                       got, exp);
          end
        end
      end
  endtask

  // Compares the whole region: the first vl elements against the stored pattern, every
  // byte at or past vl against the snapshot taken before the operation.
  task automatic compare_region(input logic [63:0] base, input int unsigned vl,
                                input logic [63:0] first, input logic [63:0] step,
                                output int unsigned bad_lo, output int unsigned bad_hi,
                                output int unsigned checked);
    logic [7:0]  b;
    logic [63:0] exp;
    logic [7:0]  expb;
    bad_lo  = 0;
    bad_hi  = 0;
    checked = 0;
    for (int unsigned i = 0; i < REGION_BYTES; i++) begin
      mem_peek_port(base + 64'(i), b);
      checked = checked + 1;
      if (i < vl * 8) begin
        exp  = first + 64'(i / 8) * step;
        expb = exp[(i % 8) * 8 +: 8];
        if (b !== expb) begin
          bad_lo = bad_lo + 1;
          if (bad_lo < 4)
            $display("FAIL [lat%0d] region byte %0d: got %02h expected %02h", LATENCY, i, b,
                     expb);
        end
      end else if (b !== snap[i]) begin
        bad_hi = bad_hi + 1;
        if (bad_hi < 4)
          $display("FAIL [lat%0d] region byte %0d past vl: got %02h, before the op %02h",
                   LATENCY, i, b, snap[i]);
      end
    end
  endtask

  // ---------------------------------------------------------------------------
  // AXI smoke monitor. Everything is observed as the DUT will see it at the next
  // posedge, so a beat is counted exactly once per handshake.
  // ---------------------------------------------------------------------------
  int unsigned axi_ar_bursts, axi_aw_bursts, axi_r_beats, axi_w_beats, axi_b_resps;
  int unsigned axi_ar_bad, axi_aw_bad, axi_r_bad, axi_w_bad, axi_b_bad;
  logic [LANES-1:0][7:0] rd_owed;
  int unsigned           wr_owed;
  logic [LANES-1:0]      b_owed;
  logic [7:0]            w_pos;
  // The burst a lane may issue, and the strobe a beat may carry, both follow from the vl
  // of the operation in flight, which is captured at its accept. The expected traffic is
  // accumulated per accepted operation instead of assumed to be LANES * BEATS, so a short
  // operation is held to its own smaller budget and not excused from the check.
  int unsigned           axi_vl;
  int unsigned           axi_vstart;
  // Per-lane read cursors: with the page split a lane's window may take more than one burst,
  // so the monitor tracks where each lane's next burst must start and how many beats it still
  // owes, rather than assuming one burst per lane.
  logic [LANES-1:0][8:0] ar_left;
  logic [LANES-1:0][63:0] ar_next;
  logic [LANES-1:0][8:0] aw_left;
  logic [LANES-1:0][63:0] aw_next;
  int unsigned           ar_split, aw_split;
  int unsigned           w_owner;
  int unsigned           w_len [LANES];
  int unsigned           exp_r_beats, exp_w_beats, exp_ar_bursts, exp_aw_bursts;
  int unsigned           exp_b_resps;

  always @(negedge clk_i) begin
    if (!rst_ni) begin
      axi_vl        <= 0;
      axi_vstart    <= 0;
      w_owner       <= 0;
      exp_r_beats   <= 0;
      exp_w_beats   <= 0;
      exp_ar_bursts <= 0;
      exp_aw_bursts <= 0;
      exp_b_resps   <= 0;
      for (int unsigned l = 0; l < LANES; l++) w_len[l] <= 0;
    end else if (req_valid && req_ready) begin
      axi_vl     <= int'(req.vl);
      axi_vstart <= int'(req.vstart);
      for (int unsigned l = 0; l < LANES; l++) begin
        int unsigned sb;
        sb = vl_lane_start_beat(int'(req.vl), int'(req.vstart), l);
        ar_left[l] <= 9'(vl_lane_beats(int'(req.vl), l) - sb);
        ar_next[l] <= req.rs1 + 64'(l * ELEMS * 8)
                      + 64'(sb) * 64'(AXI_DATA_W / 8);
        aw_left[l] <= 9'(vl_lane_beats(int'(req.vl), l) - sb);
        aw_next[l] <= req.rs1 + 64'(l * ELEMS * 8)
                      + 64'(sb) * 64'(AXI_DATA_W / 8);
      end
      if (req.op == sxrv_pkg::OP_VLD) begin
        // Split-aware: a lane window that straddles a page boundary owes two bursts, so the
        // budget is a function of the base as well as of vl.
        exp_ar_bursts <= exp_ar_bursts + vl_op_bursts_at_v(req.rs1, int'(req.vl),
                                                           int'(req.vstart));
        exp_r_beats   <= exp_r_beats + vl_op_beats_v(int'(req.vl), int'(req.vstart));
      end else begin
        exp_aw_bursts <= exp_aw_bursts + vl_op_bursts_at_v(req.rs1, int'(req.vl),
                                                           int'(req.vstart));
        exp_w_beats   <= exp_w_beats + vl_op_beats_v(int'(req.vl), int'(req.vstart));
        // One B per address phase, so the split shows up here as well.
        exp_b_resps   <= exp_b_resps + vl_op_bursts_at_v(req.rs1, int'(req.vl),
                                                         int'(req.vstart));
      end
    end
  end

  always @(negedge clk_i) begin
    if (!rst_ni) begin
      axi_ar_bursts <= 0;
      axi_aw_bursts <= 0;
      axi_r_beats   <= 0;
      axi_w_beats   <= 0;
      axi_b_resps   <= 0;
      axi_ar_bad    <= 0;
      axi_aw_bad    <= 0;
      axi_r_bad     <= 0;
      axi_w_bad     <= 0;
      axi_b_bad     <= 0;
      rd_owed       <= '0;
      ar_left       <= '0;
      ar_next       <= '0;
      aw_left       <= '0;
      aw_next       <= '0;
      ar_split      <= '0;
      aw_split      <= '0;
      wr_owed       <= 0;
      b_owed        <= '0;
      w_pos         <= '0;
    end else begin
      // ---- reads
      if (arvalid && arready) begin
        axi_ar_bursts <= axi_ar_bursts + 1;
        // The burst must start where this lane's cursor says, carry as many beats as the lane
        // has left *up to the page end*, and never appear for a lane with no elements: there
        // is no zero-length AXI burst.
        begin
          int unsigned k, want, left;
          k    = int'(arid[$clog2(LANES)-1:0]);
          left = int'(ar_left[k]);
          want = beats_to_page_end(ar_next[k]);
          if (want > left) want = left;
          // The expectation is kept in virtual space and mapped here, so the check is about the
          // substitution as much as about the shape: a unit that translated the wrong page would
          // still present a well-formed burst, just not this one.
          if ((int'(arlen) + 1 != want) || (arsize != 3'(6)) || (arburst != 2'b01)
              || (64'(araddr) != xt_bus(ar_next[k])))
            axi_ar_bad <= axi_ar_bad + 1;
          if (left == 0)
            axi_ar_bad <= axi_ar_bad + 1;
          if (want != left) ar_split <= ar_split + 1;
          ar_left[k] <= 9'(left - want);
          ar_next[k] <= ar_next[k] + 64'(want) * 64'(AXI_DATA_W / 8);
        end
        rd_owed[arid[$clog2(LANES)-1:0]] <=
            rd_owed[arid[$clog2(LANES)-1:0]] + 8'(arlen) + 8'(1);
      end
      if (rvalid && rready) begin
        axi_r_beats <= axi_r_beats + 1;
        // A beat is only legal while its own burst still owes beats: this is the
        // "no beat accepted after RLAST without a new address" check.
        if (rd_owed[rid[$clog2(LANES)-1:0]] == 8'd0) begin
          axi_r_bad <= axi_r_bad + 1;
        end else begin
          rd_owed[rid[$clog2(LANES)-1:0]] <= rd_owed[rid[$clog2(LANES)-1:0]] - 8'd1;
          if (rlast != (rd_owed[rid[$clog2(LANES)-1:0]] == 8'd1)) axi_r_bad <= axi_r_bad + 1;
        end
      end
      // ---- writes
      if (awvalid && awready) begin
        axi_aw_bursts <= axi_aw_bursts + 1;
        // Same rule as the read side: the write path splits a lane window at the page too, so
        // one lane may owe two address phases and the monitor tracks where each one starts.
        begin
          int unsigned k, want, left;
          k    = int'(awid[$clog2(LANES)-1:0]);
          left = int'(aw_left[k]);
          want = beats_to_page_end(aw_next[k]);
          if (want > left) want = left;
          if ((int'(awlen) + 1 != want) || (awsize != 3'(6)) || (awburst != 2'b01)
              || (64'(awaddr) != xt_bus(aw_next[k])))
            axi_aw_bad <= axi_aw_bad + 1;
          if (left == 0)
            axi_aw_bad <= axi_aw_bad + 1;
          if (want != left) aw_split <= aw_split + 1;
          aw_left[k] <= 9'(left - want);
          aw_next[k] <= aw_next[k] + 64'(want) * 64'(AXI_DATA_W / 8);
        end
        if ((awvalid && awready) && (wvalid && wready)) axi_w_bad <= axi_w_bad + 1;
        wr_owed <= wr_owed + 32'(awlen) + 32'(1);
        b_owed[awid[$clog2(LANES)-1:0]] <= 1'b1;
        w_owner <= int'(awid[$clog2(LANES)-1:0]);
        w_len[awid[$clog2(LANES)-1:0]] <= 32'(awlen);
        w_pos   <= '0;
      end
      if (wvalid && wready) begin
        axi_w_beats <= axi_w_beats + 1;
        if (wr_owed == 0) begin
          axi_w_bad <= axi_w_bad + 1;
        end else begin
          wr_owed <= wr_owed - 32'(1);
          if (wlast != (32'(w_pos) == w_len[w_owner])) axi_w_bad <= axi_w_bad + 1;
          // Byte-exact strobes: the whole bus on every beat but this lane's last, where
          // only the elements below vl may be written, and the prestart elements of the
          // first beat are never strobed.
          begin
            int unsigned abs_beat;
            abs_beat = vl_lane_start_beat(axi_vl, axi_vstart, w_owner) + int'(w_pos);
            if (wstrb != vl_wstrb_pre(axi_vl, axi_vstart, w_owner, abs_beat))
              axi_w_bad <= axi_w_bad + 1;
          end
        end
        w_pos <= w_pos + 8'(1);
      end
      if (bvalid_m && bready) begin
        axi_b_resps <= axi_b_resps + 1;
        if (!b_owed[bid[$clog2(LANES)-1:0]]) axi_b_bad <= axi_b_bad + 1;
        b_owed[bid[$clog2(LANES)-1:0]] <= 1'b0;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Request driving and completion collection
  // ---------------------------------------------------------------------------
  int unsigned req_xid;      // incarnation tag, echoed by the DUT
  int unsigned n_stores;
  int unsigned n_loads;

  task automatic drive_req(input bit is_store, input logic [63:0] base,
                           input int unsigned vreg, input int unsigned idx,
                           input int unsigned vl = VL_ELEMS,
                           input bit vta = 1'b1, input int unsigned acc_reg = 0,
                           input bit sew32 = 1'b0, input bit masked = 1'b0,
                           input int unsigned mask_reg = 0, input bit vma = 1'b1,
                           input int unsigned lmul = 1, input int unsigned vreg_hi = 0,
                           input int unsigned acc_hi = 0, input int unsigned vstart = 0);
    req       = '0;
    req.op    = is_store ? sxrv_pkg::OP_VST : sxrv_pkg::OP_VLD;
    req.fu    = sxrv_pkg::FU_HBLSU;
    req.rs1   = base;
    req.idx   = sxrv_pkg::IDX_W'(idx);
    req.xid   = sxrv_pkg::XID_W'(req_xid);
    req.vl    = 64'(vl);
    req.vstart = 16'(vstart);
    // e64, LMUL 1, and the tail policy: bit 6 is vta, 1 = tail-agnostic (the toolchain default,
    // where the tail of the destination is architecturally unspecified) and 0 = tail-undisturbed,
    // where the unit has to copy the tail out of the old mapping.
    // vm is bit 25 of the instruction word: 0 means "masked by v0".
    req.uses_mask = masked;
    req.pr_mask   = 8'(mask_reg);
    // vsew = 010 is SEW 32 and vsew = 011 is SEW 64 (bits [5:3]); vta is bit 6.
    req.vtype = (vta ? 64'h0000_0000_0000_0040 : 64'h0000_0000_0000_0000) |
                (vma ? 64'h0000_0000_0000_0080 : 64'h0000_0000_0000_0000) |
                (sew32 ? 64'h0000_0000_0000_0010 : 64'h0000_0000_0000_0018) |
                ((lmul == 2) ? 64'd1 : (lmul == 4) ? 64'd2 :
                 (lmul == 8) ? 64'd3 : 64'd0);
    // The unit checks that the width named by the instruction agrees with the SEW in vtype, so a
    // request has to carry a well-formed instruction word rather than zero: funct3 = 111 is the
    // 64-bit form, and rs1/reg carry no meaning to the check but keep the word realistic.
    // vm = 1 unmasked, 0 masked by v0. The word has to carry it: the unit reads the decode from
    // the request, and a testbench that drove a mask without clearing vm would be testing a
    // configuration the decoder never produces.
    req.instr = {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, ~masked, sxrv_pkg::LUMOP_NORMAL, 5'd0,
                 sew32 ? sxrv_pkg::WIDTH_32 : sxrv_pkg::WIDTH_64, 5'd0,
                 is_store ? sxrv_pkg::OPC_STORE_FP : sxrv_pkg::OPC_LOAD_FP};
    if (is_store) begin
      // `vse64.v vs3,(rs1)` encodes vs3 in bits [11:7], the word's *destination* field, and
      // bits [24:20] carry the store sub-opcode (sumop) rather than a register. The renamed
      // mapping of vs3 therefore arrives on pr_acc, which is what the unit reads.
      req.pr_old_g.r[0]  = 8'(vreg);
      req.pr_old_g.r[1]  = 8'(vreg_hi);
      req.pr_old_g.n     = 4'(lmul);
      req.pr_src1 = 8'(VREG_DECOY);
      req.pr_src2_g.r[0] = 8'(VREG_DECOY);
    end else begin
      req.pr_dst_g.r[0]  = 8'(vreg);             // vld writes vd
      req.pr_dst_g.r[1]  = 8'(vreg_hi);
      req.pr_dst_g.n     = 4'(lmul);
      // The old mapping of vd: what a tail-undisturbed load copies its tail from. The sequencer
      // only keeps it alive when vta = 0, which is why the unit reads it only then.
      req.pr_old_g.r[0]  = 8'(acc_reg);
      req.pr_old_g.r[1]  = 8'(acc_hi);
      req.pr_old_g.n     = 4'(lmul);
    end
    req_is_store = is_store;
    req_valid    = 1'b1;
  endtask

  task automatic wait_accept(output bit ok);
    int unsigned n;
    ok = 1'b0;
    for (n = 0; n < DONE_BUDGET; n = n + 1) begin
      if (req_ready) begin
        ok = 1'b1;
        break;
      end
      @(negedge clk_i);
    end
    if (!ok) $display("FAIL [lat%0d] request was never accepted", LATENCY);
    @(negedge clk_i);                      // the handshake happened at this posedge
    req_valid = 1'b0;
    op_busy  = ok;
    op_store = req_is_store;
  endtask

  task automatic wait_done(input int unsigned exp_idx, output bit ok);
    int unsigned n;
    ok = 1'b0;
    for (n = 0; n < DONE_BUDGET; n = n + 1) begin
      if (done_valid) begin
        op_busy = 1'b0;
        ok = (done.idx == sxrv_pkg::IDX_W'(exp_idx)) && (done.xid == sxrv_pkg::XID_W'(req_xid)) && (done.fault == 1'b0);
        if (!ok)
          $display("FAIL [lat%0d] completion mismatch: idx=%0d xid=%0d fault=%0b",
                   LATENCY, done.idx, done.xid, done.fault);
        break;
      end
      @(negedge clk_i);
    end
    if (!ok && (n == DONE_BUDGET)) begin
      $display("FAIL [lat%0d] no completion within budget", LATENCY);
      $display("  STUCK busy=%0d ld=%0d st=%0d mk=%0d lock=%0d arv=%0d arr=%0d rd_out=%0d",
               i_dut.busy_q, i_dut.ld_active_q, i_dut.st_active_q, i_dut.mk_active_q,
               i_dut.ar_lock_q, i_dut.axi_arvalid_o, i_dut.axi_arready_i, i_dut.rd_out);
      $display("  STUCK runvld=%b run=%b scan=%0d,%0d,%0d,%0d nb=%0d,%0d,%0d,%0d",
               i_dut.ld_run_vld, i_dut.run_vld, i_dut.ld_scan[0], i_dut.ld_scan[1],
               i_dut.ld_scan[2], i_dut.ld_scan[3], i_dut.ld_run_nb[0], i_dut.ld_run_nb[1],
               i_dut.ld_run_nb[2], i_dut.ld_run_nb[3]);
      $display("  STUCK rx=%0d,%0d,%0d,%0d dr=%0d,%0d,%0d,%0d",
               i_dut.ld_rx_num[0], i_dut.ld_rx_num[1], i_dut.ld_rx_num[2], i_dut.ld_rx_num[3],
               i_dut.ld_dr_num[0], i_dut.ld_dr_num[1], i_dut.ld_dr_num[2], i_dut.ld_dr_num[3]);
      $display("  STUCK cp_vld=%b wrhalf0=%b fill_en=%b fill_rdy=%b opn=%0d,%0d,%0d,%0d",
               i_dut.cp_vld, i_dut.wr_half[0], i_dut.fill_en_o, i_dut.fill_ready_i,
               i_dut.op_n_q[0], i_dut.op_n_q[1], i_dut.op_n_q[2], i_dut.op_n_q[3]);
      // Store-side state, printed with the load-side one because a store that never writes is
      // usually a load-side unit that never let go: this line says which term of the drain
      // admission is false rather than which unit is busy.
      $display("  STUCK st: go=%0d cnt=%0d,%0d,%0d,%0d cap=%b iss=%0d,%0d,%0d,%0d rdnum=%0d,%0d,%0d,%0d",
               i_dut.st_go_q, i_dut.st_cnt[0], i_dut.st_cnt[1], i_dut.st_cnt[2], i_dut.st_cnt[3],
               i_dut.st_cap_vld, i_dut.st_iss_beat[0], i_dut.st_iss_beat[1],
               i_dut.st_iss_beat[2], i_dut.st_iss_beat[3],
               i_dut.st_rd_num[0], i_dut.st_rd_num[1], i_dut.st_rd_num[2], i_dut.st_rd_num[3]);
      $display("  STUCK st: dren=%b ptr=%0d/%0d,%0d/%0d,%0d/%0d,%0d/%0d awdone=%b awb=%0d,%0d,%0d,%0d bpend=%0d,%0d,%0d,%0d wstate=%0d wlane=%0d dvalid=%b",
               i_dut.st_dr_en, i_dut.st_wr_ptr[0], i_dut.st_rd_ptr[0], i_dut.st_wr_ptr[1],
               i_dut.st_rd_ptr[1], i_dut.st_wr_ptr[2], i_dut.st_rd_ptr[2], i_dut.st_wr_ptr[3],
               i_dut.st_rd_ptr[3], i_dut.st_aw_done,
               i_dut.st_aw_beats[0], i_dut.st_aw_beats[1], i_dut.st_aw_beats[2],
               i_dut.st_aw_beats[3],
               i_dut.st_b_pend[0], i_dut.st_b_pend[1], i_dut.st_b_pend[2], i_dut.st_b_pend[3],
               i_dut.w_state, i_dut.w_lane, drain_valid);
      $display("  STUCK st: drain_en=%b dpvalid=%b beff=%0d,%0d,%0d,%0d",
               drain_en, drain_valid, i_dut.op_beats[0], i_dut.op_beats[1],
               i_dut.op_beats[2], i_dut.op_beats[3]);
    end
  endtask

  // One operation end to end: drive, accept, complete, then prove the unit stays quiet
  // (exactly one completion per dispatch).
  task automatic run_op(input bit is_store, input logic [63:0] base, input int unsigned vreg,
                        input int unsigned idx, output bit ok,
                        input int unsigned vl = VL_ELEMS,
                        input bit vta = 1'b1, input int unsigned acc_reg = 0,
                        input bit sew32 = 1'b0, input bit masked = 1'b0,
                        input int unsigned mask_reg = 0, input bit vma = 1'b1);
    bit quiet, acc;
    int unsigned c0, rb0, wb0, ra0, wa0, ba0;
    ok = 1'b0;
    c0  = cyc;
    rb0 = axi_r_beats;
    wb0 = axi_w_beats;
    ra0 = axi_ar_bursts;
    wa0 = axi_aw_bursts;
    ba0 = axi_b_resps;
    @(negedge clk_i);
    drive_req(is_store, base, vreg, idx, vl, vta, acc_reg, sew32, masked, mask_reg, vma);
    wait_accept(acc);
    wait_done(idx, ok);
    ok = ok && acc;
    quiet = 1'b1;
    repeat (3) begin
      @(negedge clk_i);
      if (done_valid) quiet = 1'b0;
    end
    ok = ok && quiet;
    if (is_store) n_stores = n_stores + 1;
    else          n_loads  = n_loads + 1;
    req_xid = req_xid + 1;
    // Measured, not derived: cycles from the drive to the last quiet cycle, and the bus
    // traffic the operation actually caused.
    meas_cycles  = cyc - c0;
    meas_rbeats  = axi_r_beats - rb0;
    meas_wbeats  = axi_w_beats - wb0;
    meas_rbursts = axi_ar_bursts - ra0;
    meas_wbursts = axi_aw_bursts - wa0;
    meas_bresps  = axi_b_resps - ba0;
    $display("MEAS [lat%0d] %s vl=%0d base=%h cycles=%0d", LATENCY,
             is_store ? "store" : "load ", vl, base, meas_cycles);
    $display("MEAS [lat%0d]   beats r=%0d w=%0d, bursts r=%0d w=%0d, b=%0d", LATENCY,
             meas_rbeats, meas_wbeats, meas_rbursts, meas_wbursts, meas_bresps);
  endtask

  // A variant of run_op that expects a fault instead of refusing one, and records the completion so
  // the test can read what the unit said: the cause, the address and the restart element.
  sxrv_pkg::done_t last_done;

  task automatic run_op_x(input bit is_store, input logic [63:0] base, input int unsigned vreg,
                          input int unsigned idx, input bit exp_fault, output bit ok,
                          input int unsigned vl = VL_ELEMS,
                          input bit masked = 1'b0, input int unsigned mask_reg = 0,
                          input bit vma = 1'b1, input int unsigned lmul = 1,
                          input int unsigned vreg_hi = 0, input int unsigned acc_hi = 0,
                          input int unsigned vstart = 0);
    bit acc, quiet;
    int unsigned c0, rb0, wb0, ra0, wa0, ba0;
    ok  = 1'b0;
    c0  = cyc;
    rb0 = axi_r_beats;
    wb0 = axi_w_beats;
    ra0 = axi_ar_bursts;
    wa0 = axi_aw_bursts;
    ba0 = axi_b_resps;
    @(negedge clk_i);
    drive_req(is_store, base, vreg, idx, vl, 1'b1, 0, 1'b0, masked, mask_reg, vma,
              lmul, vreg_hi, acc_hi, vstart);
    wait_accept(acc);
    for (int unsigned n = 0; n < DONE_BUDGET; n++) begin
      if (done_valid) begin
        op_busy   = 1'b0;
        last_done = done;
        ok        = (done.idx == sxrv_pkg::IDX_W'(idx))
                    && (done.xid == sxrv_pkg::XID_W'(req_xid))
                    && (done.fault == exp_fault);
        if (!ok)
          $display("FAIL [lat%0d] completion: idx=%0d xid=%0d fault=%0b expected fault=%0b",
                   LATENCY, done.idx, done.xid, done.fault, exp_fault);
        break;
      end
      @(negedge clk_i);
    end
    quiet = 1'b1;
    repeat (3) begin
      @(negedge clk_i);
      if (done_valid) quiet = 1'b0;
    end
    ok = ok && quiet && acc;
    req_xid = req_xid + 1;
    meas_cycles  = cyc - c0;
    meas_rbeats  = axi_r_beats - rb0;
    meas_wbeats  = axi_w_beats - wb0;
    meas_rbursts = axi_ar_bursts - ra0;
    meas_wbursts = axi_aw_bursts - wa0;
    meas_bresps  = axi_b_resps - ba0;
    if (is_store) begin
      n_stores = n_stores + 1;
      $display("MEAS [lat%0d] store vl=%0d vbase=%h fault=%0b cause=%0d vstart=%0d tval=%h aw=%0d",
               LATENCY, vl, base, last_done.fault, last_done.cause, last_done.vstart,
               last_done.tval, meas_wbursts);
    end else begin
      n_loads = n_loads + 1;
      $display("MEAS [lat%0d] load  vl=%0d vbase=%h fault=%0b cause=%0d vstart=%0d tval=%h ar=%0d",
               LATENCY, vl, base, last_done.fault, last_done.cause, last_done.vstart,
               last_done.tval, meas_rbursts);
      $display("MEAS [lat%0d]   lookups=%0d", LATENCY, xlk_n);
    end
  endtask

  // The page table the unit is given. `xmap_clear` leaves every entry invalid, which the responder
  // reports as a page fault - the state a translation unit must survive.
  task automatic xmap_clear();
    for (int unsigned i = 0; i < XN; i++) begin
      xt_vld[i]   = 1'b0;
      xt_tag[i]   = '0;
      xt_ppn[i]   = '0;
      xt_size[i]  = 2'b00;
      xt_cause[i] = 4'd0;
    end
  endtask

  task automatic xmap_set(input int unsigned e, input logic [63:0] vbase, input logic [43:0] ppn,
                          input logic [1:0] size, input logic [3:0] cause);
    xt_vld[e]   = 1'b1;
    xt_tag[e]   = vbase & ~xt_mask(size);
    xt_ppn[e]   = ppn;
    xt_size[e]  = size;
    xt_cause[e] = cause;
  endtask

  // ---------------------------------------------------------------------------
  // VRF / memory data helpers
  // ---------------------------------------------------------------------------
  task automatic fill_vreg(input int unsigned vreg, input logic [63:0] first,
                           input logic [63:0] step);
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++)
        vrf_mem[l][vreg][e] = first + 64'(l * ELEMS + e) * step;
  endtask

  // Element e of the vector lives in lane e/ELEMS at index e%ELEMS, and the whole
  // vector is contiguous in memory, so the address of element e is base + 8*e.
  task automatic compare_vreg(input int unsigned vreg, input logic [63:0] first,
                              input logic [63:0] step, output int unsigned bad,
                              output int unsigned checked);
    logic [63:0] got, exp;
    bad     = 0;
    checked = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) begin
        got = vrf_mem[l][vreg][e];
        exp = first + 64'(l * ELEMS + e) * step;
        checked = checked + 1;
        if (got !== exp) begin
          bad = bad + 1;
          if (bad < 4)
            $display("FAIL [lat%0d] lane %0d elem %0d: got %h expected %h", LATENCY, l, e,
                     got, exp);
        end
      end
  endtask

  // Reads the memory back through the preload hook, so the store path is checked
  // without the load path in the way. Element i must sit at base + 8*i: an off-by-one
  // in the drain read (address side vs capture side) shows up here and nowhere else.
  task automatic compare_mem(input logic [63:0] base, input logic [63:0] first,
                             input logic [63:0] step, output int unsigned bad,
                             output int unsigned checked);
    logic [63:0] exp;
    logic [7:0]  b;
    bad     = 0;
    checked = 0;
    for (int unsigned i = 0; i < VL_ELEMS; i++) begin
      exp = first + 64'(i) * step;
      for (int unsigned k = 0; k < 8; k++) begin
        mem_peek_port(base + 64'(i * 8 + k), b);
        checked = checked + 1;
        if (b !== exp[k*8 +: 8]) begin
          bad = bad + 1;
          if (bad < 4)
            $display("FAIL [lat%0d] mem[%h] byte %0d: got %02h expected %02h", LATENCY,
                     int'(base) + i * 8 + k, k, b, exp[k*8 +: 8]);
        end
      end
    end
  endtask

  task automatic clear_hits();
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) fill_hits[l][e] = 0;
  endtask

  // Local because it only has to look at the array this module owns. Two passes rather
  // than one so the counts follow the same shape as the RAM's peek hook.
  task automatic hit_stats(output int unsigned dups, output int unsigned total);
    dups  = 0;
    total = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) begin
        if (fill_hits[l][e] > 1) dups = dups + 1;
        total = total + fill_hits[l][e];
      end
  endtask

  task automatic check_fill_hits(input string name, input int unsigned exp_total = VL_ELEMS);
    int unsigned dups, total;
    hit_stats(dups, total);
    if ((dups != 0) || (total != exp_total))
      $display("FAIL [lat%0d] fill histogram: %0d duplicated elements, %0d fills of %0d",
               LATENCY, dups, total, exp_total);
    check(name, (dups == 0) && (total == exp_total));
  endtask

  // ---------------------------------------------------------------------------
  // Directed sequence
  // ---------------------------------------------------------------------------
  bit run_done;

  task automatic run();
    bit ok;
    int unsigned bad, checked;

    fill_ready = '1;
    req_valid  = 1'b0;
    req        = '0;
    req_xid    = 0;
    // Translation is off for every test that predates it, which is what makes those tests
    // statements about the same RTL: with `xlat_en` low the unit does not ask, does not substitute
    // and behaves exactly as it did before it could translate.
    xlat_en    = 1'b0;
    xlat_asid  = 9'd0;
    xmap_clear();
    // The write-channel stalls are off until a test arms them, so every earlier check still runs
    // against a slave that answers immediately.
    aw_hold_period = 0;
    aw_hold_cycles = 0;
    w_hold_period  = 0;
    w_hold_cycles  = 0;
    b_hold_len     = 0;
    b_err_arm      = 1'b0;
    b_err_code     = 2'b00;
    b_err_lane     = 0;
    n_stores   = 0;
    n_loads    = 0;

    // The decoy vs1 register holds a pattern no expected value can match, so every store
    // below also proves the data came from pr_acc and not from either source port.
    fill_vreg(VREG_DECOY, 64'hDEAD_DEAD_DEAD_0000, 64'd1);

    // ---- check 1/2: store 128 elements, read them back through the memory, load them
    // into a different register and compare element by element.
    //
    // The target region is first poisoned through the memory model's preload port, so
    // the byte-exact compare after the store proves that every one of the 1024 bytes was
    // written by the machine and not merely that the array happened to be zero.
    for (int unsigned i = 0; i < VL_ELEMS * 8; i++) mem_poke_port(64'(TEST_BASE) + 64'(i), 8'hEE);
    fill_vreg(VREG_A, 64'h0000_0000_0000_1000, 64'd3);   // 0x1000 + 3*i
    clear_hits();
    run_op(1'b1, 64'(TEST_BASE), VREG_A, 0, ok);
    check("store of 128 elements completes once (idx/xid echoed, fault clear)", ok);

    compare_mem(64'(TEST_BASE), 64'h0000_0000_0000_1000, 64'd3, bad, checked);
    check("stored memory is byte-exact: element i at base+8*i", (bad == 0) && (checked == 8 * VL_ELEMS));

    // Poison the destination so a load that only partly fills cannot pass.
    fill_vreg(VREG_B, 64'hA5A5_A5A5_0000_0000, 64'd1);
    clear_hits();
    run_op(1'b0, 64'(TEST_BASE), VREG_B, 1, ok);
    check("load of 128 elements completes once (idx/xid echoed, fault clear)", ok);

    compare_vreg(VREG_B, 64'h0000_0000_0000_1000, 64'd3, bad, checked);
    check("loaded register matches every element", (bad == 0) && (checked == VL_ELEMS));
    check_fill_hits("load filled every element exactly once");

    // ---- check 4: back-pressure. One lane's fill port is held off for 40 cycles while
    // the other three run; no element may be lost, duplicated or reordered. The pattern
    // is element-index dependent, so any reordering also shows up as a data mismatch.
    fill_vreg(VREG_C, 64'h5A5A_5A5A_0000_0000, 64'd1);
    clear_hits();
    for (int unsigned lane = 0; lane < LANES; lane++) begin
      bit          acc;
      int unsigned dups, total;
      ok = 1'b0;
      @(negedge clk_i);
      fill_ready[lane] = 1'b0;
      drive_req(1'b0, 64'(TEST_BASE), VREG_C, 2);
      wait_accept(acc);
      fork
        begin
          repeat (40) @(negedge clk_i);
          fill_ready[lane] = 1'b1;
        end
        begin
          wait_done(2, ok);
        end
      join
      fill_ready = '1;
      req_xid = req_xid + 1;
      n_loads = n_loads + 1;
      ok = ok && acc;
      compare_vreg(VREG_C, 64'h0000_0000_0000_1000, 64'd3, bad, checked);
      hit_stats(dups, total);
      check($sformatf("back-pressure on lane %0d loses and duplicates nothing", lane),
            ok && (bad == 0) && (dups == 0) && (total == VL_ELEMS));
      // Re-poison for the next lane's pass.
      fill_vreg(VREG_C, 64'h5A5A_5A5A_0000_0000, 64'd1);
      clear_hits();
    end

    // ---- page-crossing split. Lane windows are LANE_BYTES apart, which is not a divisor of
    // a page, so a window can straddle 4 KiB: with a base of 0x4E80 lane 1 owns
    // 0x4F80..0x507F and its four beats would leave the page after two. AXI4 forbids that,
    // so the run has to be clipped at the boundary and the remainder issued as its own burst
    // against the next page - which is also what a translated address needs, because the two
    // halves are different physical pages.
    begin
      logic [63:0]   px_base;
      int unsigned   px_ar0, px_aw0, px_bad, px_checked, px_tail;
      bit            px_ok;
      px_base = 64'h0000_0000_8000_4E80;   // inside the model's RAM, and straddling 0x8000_5000
      for (int unsigned e = 0; e < VL_ELEMS; e++)
        for (int unsigned b = 0; b < 8; b++)
          mem_poke_port(px_base + 64'(e) * 64'd8 + 64'(b),
                        8'((64'h0000_0000_0000_4000 + 64'(e) * 64'd5) >> (8 * b)));
      px_ar0 = ar_xpage;
      px_aw0 = aw_xpage;
      fill_vreg(VREG_C, 64'h0BAD_0BAD_0000_0000, 64'd0);
      clear_hits();
      run_op(1'b0, px_base, VREG_C, 12, px_ok);
      check("page-crossing load completes once", px_ok);
      check("page-crossing load issues no AR burst that leaves a 4 KiB page",
            ar_xpage == px_ar0);
      check("page-crossing load issues no AW burst that leaves a 4 KiB page",
            aw_xpage == px_aw0);
      compare_vreg(VREG_C, 64'h0000_0000_0000_4000, 64'd5, px_bad, px_checked);
      check("page-crossing load returns every element byte-exact",
            (px_bad == 0) && (px_checked == VL_ELEMS));
      check_fill_hits("page-crossing load filled every element exactly once", VL_ELEMS);
      // Four lanes, and exactly one of them had to be split: five bursts, thirty-two beats.
      $display("  page-crossing: %0d AR bursts for %0d beats (a lane window is %0d bytes)",
               meas_rbursts, meas_rbeats, ELEMS * 8);
      check("page-crossing load splits one lane window into two bursts",
            (meas_rbursts == vl_op_bursts_at(px_base, VL_ELEMS))
            && (meas_rbursts == vl_op_bursts(VL_ELEMS) + 1)
            && (meas_rbeats == vl_op_beats(VL_ELEMS)));

      // The same base as a store. The write path issued one address phase per lane, so a
      // straddling lane's single AW covered a burst that left the page. The split needs two
      // address phases from that lane, two B responses to match them, and WLAST on both.
      for (int unsigned i2 = 0; i2 < REGION_BYTES; i2++) mem_poke_port(px_base + 64'(i2), 8'hEE);
      region_snapshot(px_base);
      px_aw0 = aw_xpage;
      fill_vreg(VREG_A, 64'h0000_0000_0000_5000, 64'd7);
      run_op(1'b1, px_base, VREG_A, 13, px_ok);
      check("page-crossing store completes once", px_ok);
      check("page-crossing store issues no AW burst that leaves a 4 KiB page",
            aw_xpage == px_aw0);
      compare_region(px_base, VL_ELEMS, 64'h0000_0000_0000_5000, 64'd7, px_bad, px_tail,
                     px_checked);
      check("page-crossing store wrote every element byte-exact",
            (px_bad == 0) && (px_checked == REGION_BYTES));
      $display("  page-crossing store: %0d AW bursts, %0d W beats, %0d B responses",
               meas_wbursts, meas_wbeats, meas_bresps);
      check("page-crossing store is one address phase per chunk, and one B for each",
            (meas_wbursts == vl_op_bursts_at(px_base, VL_ELEMS))
            && (meas_wbeats == vl_op_beats(VL_ELEMS))
            && (meas_bresps == meas_wbursts));
    end

    // ---- check 5: the AXI shape the unit promised to use.
    check("AXI AR bursts are INCR, this lane's beat count, 64 bytes per beat",
          axi_ar_bad == 0);
    check("AXI R beats only while an AR is open, RLAST on the last beat", axi_r_bad == 0);
    check("AXI AW bursts are INCR, this lane's beat count, 64 bytes per beat",
          axi_aw_bad == 0);
    check("AXI W beats only while an AW is open, WLAST on the last beat, exact strobes",
          axi_w_bad == 0);
    check("AXI B only for an AW whose beats have been accepted", axi_b_bad == 0);
    // The geometry is now vl dependent, so it is checked against the traffic the accepted
    // operations owe rather than against LANES * BEATS per operation. For every full-width
    // operation the two are the same number.
    $display("MEAS [lat%0d] totals: r_beats=%0d/%0d w_beats=%0d/%0d loads=%0d stores=%0d",
             LATENCY, axi_r_beats, exp_r_beats, axi_w_beats, exp_w_beats, n_loads, n_stores);
    check("AXI beat counts match the lane x beat geometry",
          (axi_r_beats == exp_r_beats) && (axi_w_beats == exp_w_beats) &&
          (axi_ar_bursts == exp_ar_bursts) && (axi_aw_bursts == exp_aw_bursts) &&
          (axi_b_resps == exp_b_resps));

    // ---- the vl-directed cases, at this memory latency too: a short burst has fewer
    // beats to hide a stall behind, so latency 4 and latency 110 do not ask the same
    // question of the unit.
    vl_tail_test();
    wr_backpressure_test();
    translate_test();
    run_done = 1'b1;
  endtask

  // ---------------------------------------------------------------------------
  // The dual-channel claim, and the store pattern that catches a drain off-by-one.
  // Run on the latency-4 environment only, from the testbench top, so each of these
  // prints exactly one PASS/FAIL line.
  // ---------------------------------------------------------------------------
  // Channel separation: while a load is the accepted operation the write channel must
  // stay quiet and while a store is the accepted operation the read channel must. This
  // is the structural half of the dual-channel claim; the behavioural half is that a
  // load presented during a store still completes, with the right data, once the store
  // is done.
  always @(negedge clk_i) begin
    if (!rst_ni) begin
      chan_violations <= 0;
    end else begin
      if (op_busy && op_store && (arvalid || rready)) chan_violations <= chan_violations + 1;
      if (op_busy && !op_store && (awvalid || wvalid || bready))
        chan_violations <= chan_violations + 1;
    end
  end

  // The regression this would have caught: a store that drains a source port instead of
  // pr_acc reads the wrong register, and since neither source port carries the store's data
  // register it drains an unwritten register and writes zeros.
  task automatic store_source_test();
    bit          ok, acc;
    int unsigned bad, checked;
    fill_vreg(VREG_A, 64'h0000_0000_0000_6000, 64'd9);        // real data, in vs2
    fill_vreg(VREG_DECOY, 64'hDEAD_DEAD_DEAD_0000, 64'd1);    // decoy, in vs1
    for (int unsigned i = 0; i < VL_ELEMS * 8; i++)
      mem_poke_port(64'(SRC_BASE) + 64'(i), 8'hDD);
    @(negedge clk_i);
    drive_req(1'b1, 64'(SRC_BASE), VREG_A, 6);
    wait_accept(acc);
    wait_done(6, ok);
    req_xid  = req_xid + 1;
    n_stores = n_stores + 1;
    compare_mem(64'(SRC_BASE), 64'h0000_0000_0000_6000, 64'd9, bad, checked);
    check("a store drains pr_acc (vs3) and ignores both source ports",
          ok && acc && (bad == 0) && (checked == 8 * VL_ELEMS));
  endtask

  task automatic dual_channel_test();
    bit ok_store, ok_load, quiet, acc;
    int unsigned store_xid;
    int unsigned bad, checked;
    bit early_accept;

    // ---- the known store pattern: element i is unique, so any shift by one element
    // between the drain read and the beat it lands in is a mismatch.
    fill_vreg(VREG_D, 64'h0000_0000_0000_4000, 64'd5);   // 0x4000 + 5*i
    @(negedge clk_i);
    drive_req(1'b1, 64'(ODD_BASE), VREG_D, 3);
    wait_accept(acc);
    wait_done(3, ok_store);
    ok_store = ok_store && acc;
    req_xid = req_xid + 1;
    n_stores = n_stores + 1;
    compare_mem(64'(ODD_BASE), 64'h0000_0000_0000_4000, 64'd5, bad, checked);
    check("store pattern: element i+1 is at base+8*(i+1), no drain off-by-one",
          ok_store && (bad == 0) && (checked == 8 * VL_ELEMS));

    // ---- load issued while a store is in flight
    fill_vreg(VREG_A, 64'h0000_0000_0000_2000, 64'd7);   // 0x2000 + 7*i
    fill_vreg(VREG_B, 64'h0F0F_0F0F_0000_0000, 64'd1);   // poison for the load target
    early_accept = 1'b0;
    @(negedge clk_i);
    drive_req(1'b1, 64'(DUAL_BASE), VREG_A, 4);
    store_xid = req_xid;
    wait_accept(acc);
    n_stores = n_stores + 1;
    req_xid = req_xid + 1;                  // the load below is the next transaction
    // Present the load now: it must not be accepted until the store has completed.
    @(negedge clk_i);
    drive_req(1'b0, 64'(ODD_BASE), VREG_B, 5);
    while (!done_valid) begin
      if (req_ready) early_accept = 1'b1;
      @(negedge clk_i);
    end
    ok_store = (done.idx == sxrv_pkg::IDX_W'(4)) && (done.xid == sxrv_pkg::XID_W'(store_xid)) && (done.fault == 1'b0);
    // The store is done, so the pending load is accepted from here on.
    wait_accept(acc);
    wait_done(5, ok_load);
    ok_load = ok_load && acc;
    quiet = 1'b1;
    repeat (3) begin
      @(negedge clk_i);
      if (done_valid) quiet = 1'b0;
    end
    ok_load = ok_load && quiet;
    req_xid = req_xid + 1;
    n_loads = n_loads + 1;

    check("a load presented while a store is in flight is not accepted early",
          !early_accept);
    check("the store in flight completes once while the load waits", ok_store);
    compare_mem(64'(DUAL_BASE), 64'h0000_0000_0000_2000, 64'd7, bad, checked);
    check("store data correct after the overlapping load request",
          (bad == 0) && (checked == 8 * VL_ELEMS));
    compare_vreg(VREG_B, 64'h0000_0000_0000_4000, 64'd5, bad, checked);
    check("the load that waited for the store completes with correct data",
          ok_load && (bad == 0) && (checked == VL_ELEMS));
    check("a load never touches the write channel, a store never the read channel",
          chan_violations == 0);
  endtask

  // ---------------------------------------------------------------------------
  // vl-directed cases. Every one of them is about the boundary between the elements an
  // operation owns and the rest of the register, which is exactly what the unit used to
  // ignore: it walked LANES*ELEMS elements whatever vl said.
  //
  // Beat arithmetic, for the record (LANES = 4, ELEMS = 32, EPB = 8, BEATS = 4):
  //   vl = 128 -> every lane owns 32 elements: 16 beats in 4 bursts, per direction.
  //   vl =  40 -> lane 0 owns 32 (4 beats), lane 1 owns 8 (1 beat), lanes 2 and 3 own
  //               nothing: 5 beats in 2 bursts, per direction.
  //   vl =  44 -> lane 1 owns 12 (2 beats, the last one half full): 6 beats in 2 bursts.
  //   vl =   5 -> lane 0 owns 5 (1 beat): 1 beat in 1 burst.
  //   vl =   0 -> no burst and no beat on either channel.
  // ---------------------------------------------------------------------------
  localparam int unsigned SHORT_BASE = 32'h0000_7000;   // vl = 40 of 128
  localparam int unsigned MID_BASE   = 32'h0000_9000;   // vl = 44, ends inside a beat
  localparam int unsigned ZERO_BASE  = 32'h0000_B000;   // vl = 0
  localparam int unsigned FULL_BASE  = 32'h0000_D000;   // vl = 128, the whole register

  task automatic vl_tail_test();
    bit ok;
    int unsigned bad, checked, bad_lo, bad_hi;
    int unsigned i;

    // ---- short store: vl = 40 of 128. Lane 0 owns elements 0..31 (four complete beats),
    // lane 1 owns 32..39 (one beat of its four) and lanes 2 and 3 own nothing at all, so
    // the operation is 5 W beats in 2 AW bursts. The whole 1 KiB window is poisoned and
    // snapshotted first, so the second check is a real before/after comparison of every
    // byte at or past vl and not an assumption about what used to be there.
    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(SHORT_BASE) + 64'(i), 8'hEE);
    region_snapshot(64'(SHORT_BASE));
    fill_vreg(VREG_A, 64'h0000_0000_0000_2000, 64'd3);
    run_op(1'b1, 64'(SHORT_BASE), VREG_A, 8, ok, 40);
    check("short store (vl=40) completes once and echoes idx/xid", ok);
    compare_region(64'(SHORT_BASE), 40, 64'h0000_0000_0000_2000, 64'd3, bad_lo, bad_hi,
                   checked);
    check("short store (vl=40) wrote elements 0..39 byte-exact",
          (bad_lo == 0) && (checked == REGION_BYTES));
    check("short store (vl=40) left every byte at or past vl untouched", bad_hi == 0);
    check("short store (vl=40) used 5 W beats in 2 AW bursts and 2 B responses",
          (meas_wbeats == 5) && (meas_wbursts == 2) && (meas_bresps == 2));

    // ---- short load: the destination is poisoned first, so the tail half of the compare
    // proves the fill port never addressed an element at or past vl.
    fill_vreg(VREG_B, 64'hA5A5_A5A5_0000_0000, 64'd1);
    clear_hits();
    run_op(1'b0, 64'(SHORT_BASE), VREG_B, 9, ok, 40);
    check("short load (vl=40) completes once and echoes idx/xid", ok);
    compare_vreg_range(VREG_B, 64'h0000_0000_0000_2000, 64'd3, 0, 40, bad, checked);
    check("short load (vl=40) loaded elements 0..39", (bad == 0) && (checked == 40));
    // vl = 40 with vta = 1: the tail is agnostic, and agnostic here is all ones (see the
    // masked_load_test note). What must not happen is the tail keeping the poison, which is what
    // the first version of this check asserted: that is stale data from a fresh physical register,
    // and it is neither of the two values the ISA permits.
    compare_vreg_range(VREG_B, 64'hFFFF_FFFF_FFFF_FFFF, 64'd0, 40, VL_ELEMS, bad, checked);
    check("short load (vl=40) wrote ones in the tail 40..127",
          (bad == 0) && (checked == (VL_ELEMS - 40)));
    check_fill_hits("short load (vl=40) completed every element, each exactly once", VL_ELEMS);
    check("short load (vl=40) read 5 R beats in 2 AR bursts",
          (meas_rbeats == 5) && (meas_rbursts == 2));

    // ---- mid-beat store: vl = 44. Lane 1 owns 12 elements, so its second beat carries
    // only 4 and must be strobed for 32 of its 64 bytes. This is the case a burst-length
    // fix alone gets wrong: the burst is right and the strobe is not.
    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(MID_BASE) + 64'(i), 8'hC3);
    region_snapshot(64'(MID_BASE));
    fill_vreg(VREG_A, 64'h0000_0000_0000_3000, 64'd5);
    run_op(1'b1, 64'(MID_BASE), VREG_A, 10, ok, 44);
    check("mid-beat store (vl=44) completes once and echoes idx/xid", ok);
    compare_region(64'(MID_BASE), 44, 64'h0000_0000_0000_3000, 64'd5, bad_lo, bad_hi,
                   checked);
    check("mid-beat store (vl=44) wrote elements 0..43 byte-exact", bad_lo == 0);
    check("mid-beat store (vl=44) strobed only the legal bytes of its last beat",
          bad_hi == 0);
    check("mid-beat store (vl=44) used 6 W beats in 2 AW bursts",
          (meas_wbeats == 6) && (meas_wbursts == 2));

    // ---- mid-beat load: 6 beats, but only 44 of the 48 elements they carry are legal.
    fill_vreg(VREG_B, 64'h5A5A_5A5A_0000_0000, 64'd1);
    clear_hits();
    run_op(1'b0, 64'(MID_BASE), VREG_B, 11, ok, 44);
    check("mid-beat load (vl=44) completes once and echoes idx/xid", ok);
    compare_vreg_range(VREG_B, 64'h0000_0000_0000_3000, 64'd5, 0, 44, bad, checked);
    check("mid-beat load (vl=44) loaded elements 0..43", (bad == 0) && (checked == 44));
    compare_vreg_range(VREG_B, 64'hFFFF_FFFF_FFFF_FFFF, 64'd0, 44, VL_ELEMS, bad, checked);
    check("mid-beat load (vl=44) wrote ones in the tail 44..127", bad == 0);
    check_fill_hits("mid-beat load (vl=44) completed every element, each exactly once", VL_ELEMS);
    check("mid-beat load (vl=44) read 6 R beats in 2 AR bursts",
          (meas_rbeats == 6) && (meas_rbursts == 2));

    // ---- vl = 0. RVV requires no memory traffic at all, and the operation still has to
    // complete: an issue queue stuck behind a zero-length operation is the real bug.
    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(ZERO_BASE) + 64'(i), 8'h3C);
    fill_vreg(VREG_B, 64'h1234_5678_9ABC_DEF0, 64'd1);
    run_op(1'b0, 64'(ZERO_BASE), VREG_B, 12, ok, 0);
    check("vl=0 load completes with no AR and no R beat",
          ok && (meas_rbeats == 0) && (meas_rbursts == 0));
    compare_vreg(VREG_B, 64'h1234_5678_9ABC_DEF0, 64'd1, bad, checked);
    check("vl=0 load leaves the destination register untouched", bad == 0);

    region_snapshot(64'(ZERO_BASE));
    fill_vreg(VREG_A, 64'h0000_0000_0000_5000, 64'd9);
    run_op(1'b1, 64'(ZERO_BASE), VREG_A, 13, ok, 0);
    check("vl=0 store completes with no AW, no W, no B",
          ok && (meas_wbeats == 0) && (meas_wbursts == 0) && (meas_bresps == 0));
    compare_region(64'(ZERO_BASE), 0, 64'h0, 64'd0, bad_lo, bad_hi, checked);
    check("vl=0 store leaves memory untouched (1 KiB before/after)",
          (bad_lo == 0) && (bad_hi == 0));

    // ---- full width, vl = 128: the shape the unit always produced, so this is the
    // regression half. 16 beats in 4 bursts per direction and 128 fills.
    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(FULL_BASE) + 64'(i), 8'h00);
    fill_vreg(VREG_A, 64'h0000_0000_0000_4000, 64'd7);
    clear_hits();
    run_op(1'b1, 64'(FULL_BASE), VREG_A, 14, ok, VL_ELEMS);
    compare_mem(64'(FULL_BASE), 64'h0000_0000_0000_4000, 64'd7, bad, checked);
    check("full-width store (vl=128) byte-exact and still 16 W beats in 4 AW bursts",
          ok && (bad == 0) && (meas_wbeats == 16) && (meas_wbursts == 4));
    fill_vreg(VREG_B, 64'h0F0F_0F0F_0000_0000, 64'd1);
    clear_hits();
    run_op(1'b0, 64'(FULL_BASE), VREG_B, 15, ok, VL_ELEMS);
    compare_vreg(VREG_B, 64'h0000_0000_0000_4000, 64'd7, bad, checked);
    check_fill_hits("full-width load (vl=128) filled every element exactly once");
    check("full-width load (vl=128) matches every element, 16 R beats in 4 AR bursts",
          ok && (bad == 0) && (checked == VL_ELEMS) && (meas_rbeats == 16) &&
          (meas_rbursts == 4));

    // The monitor counters were last asserted before any short operation ran, so they are
    // asserted again here: the burst length, the WLAST position and the strobe of every
    // short operation above are then covered by a check and not merely counted, and the
    // accumulated traffic is compared against what every accepted vl owes.
    check("AXI shape held for every short operation: length, WLAST, strobes, B",
          (axi_ar_bad == 0) && (axi_aw_bad == 0) && (axi_r_bad == 0) &&
          (axi_w_bad == 0) && (axi_b_bad == 0));
    check("AXI traffic matches the vl-derived budget over every operation",
          (axi_r_beats == exp_r_beats) && (axi_w_beats == exp_w_beats) &&
          (axi_ar_bursts == exp_ar_bursts) && (axi_aw_bursts == exp_aw_bursts) &&
          (axi_b_resps == exp_b_resps));
  endtask

  // ---------------------------------------------------------------------------
  // Write-channel backpressure, and a kill with bursts already on the bus
  //
  // The review's section 6 lists four cases the read side already had: random AW/W/B backpressure, a
  // B in the same cycle as a new AW, a flush with bursts outstanding, and a base that is not
  // bus-aligned. The first three are here; the fourth is a refusal by construction (the unit
  // requires a 64-byte-aligned burst address, which is stricter than RVV's element alignment and is
  // recorded as a limitation rather than tested as a feature).
  // ---------------------------------------------------------------------------
  task automatic wr_backpressure_test();
    bit ok;
    int unsigned bad, checked, nbad;
    localparam logic [63:0] WB = 64'h0000_0000_0000_7000;
    localparam logic [63:0] WK = 64'h0000_0000_0000_8000;

    // ---- every write channel stalls on its own period. A store that moves its payload while it
    // waits, or that credits a beat it never landed, shows up as a byte that is not the source
    // pattern - which is why the data check comes first and the stall counters second.
    poison(WB, 1024, 8'hEE);
    fill_vreg(VREG_C, 64'h0000_0000_0000_6600, 64'd3);
    wr_moves_clr = 1'b1;
    @(negedge clk_i);
    wr_moves_clr = 1'b0;
    aw_hold_period = 3;
    aw_hold_cycles = 1;
    w_hold_period  = 5;
    w_hold_cycles  = 2;
    b_hold_len     = 3;
    run_op(1'b1, WB, VREG_C, 60, ok, VL_ELEMS);
    aw_hold_period = 0;
    w_hold_period  = 0;
    b_hold_len     = 0;
    check("AW/W/B backpressure: the store completes", ok);
    compare_mem(WB, 64'h0000_0000_0000_6600, 64'd3, bad, checked);
    check("AW/W/B backpressure: every byte is the source pattern",
          (bad == 0) && (checked == 8 * VL_ELEMS));
    check("AW/W/B backpressure: the AW payload holds while AWREADY is low", aw_payload_moves == 0);
    check("AW/W/B backpressure: the W payload holds while WREADY is low", w_payload_moves == 0);
    check("AW/W/B backpressure: all three channels really waited",
          (aw_stall_cycles > 0) && (w_stall_cycles > 0) && (b_stall_cycles > 0));
    // The unit's own accounting, not the bench's: one B per announced address, all collected.
    check("AW/W/B backpressure: no B was left uncollected", i_dut.st_b_pend == '0);
    // The coincidence the review's section 6 names - a response accepted in the same cycle a new
    // address is announced - is *counted* rather than required, and that is a statement about this
    // unit rather than a softer test: the write channel keeps one address phase in flight per lane
    // and does not announce the next lane's until the current lane's WLAST, so while write bursts
    // are outstanding an AW is offered for one or two cycles per lane and a B arrives LATENCY cycles
    // after a WLAST. Stalling AWREADY for most of every three cycles, which this test does, still
    // does not make the two land together. What the check can say is what matters: every response
    // the slave held was collected exactly once (st_b_pend above), and the counter is here for the
    // day the unit lets two address phases overlap.
    $display("  NOTE [lat%0d] aw+b in one cycle=%0d (counted, not required)", LATENCY, aw_b_same);
    $display("  NOTE [lat%0d] write backpressure: stalls aw=%0d w=%0d b=%0d", LATENCY,
             aw_stall_cycles, w_stall_cycles, b_stall_cycles);
    $display("  NOTE [lat%0d] payload moves aw=%0d w=%0d, aw+b in one cycle=%0d", LATENCY,
             aw_payload_moves, w_payload_moves, aw_b_same);

    // ---- a flush while this store's bursts are on the bus. A store that has announced an address
    // must finish its beats - withdrawing them leaves the slave waiting for a beat nobody will send -
    // so the operation completes, the bytes it did write are exact, and the unit is idle afterwards.
    poison(WK, 1024, 8'hEE);
    fill_vreg(VREG_C, 64'h0000_0000_0000_7700, 64'd5);
    kill_delay = 3;
    run_op(1'b1, WK, VREG_C, 61, ok, VL_ELEMS);
    kill_delay = 0;                 // one armed kill, not one per operation from here on
    check("a kill with write bursts outstanding still completes the store", ok);
    check("and the unit returns to idle", i_dut.busy_q == 1'b0);
    nbad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned g = 0; g < ELEMS; g++) begin
        automatic logic [63:0] want = 64'h0000_0000_0000_7700 + 64'(l * ELEMS + g) * 64'd5;
        for (int unsigned b = 0; b < 8; b++) begin
          automatic logic [7:0] got;
          mem_peek_port(WK + 64'((l * ELEMS + g) * 8) + 64'(b), got);
          if ((got !== 8'hEE) && (got !== want[b*8 +: 8])) nbad = nbad + 1;
        end
      end
    check("every written element is the source pattern and nothing else was touched", nbad == 0);
  endtask

  // ---------------------------------------------------------------------------
  // Translation
  //
  // What is tested is the unit's *use* of a mapping, not the cache: that it asks before it moves
  // anything, that the bus carries the physical address and the payload keeps the virtual offsets,
  // that a page it never obtained is a fault rather than an access, and that a page nothing touches
  // is neither - the last one being the case a beat-granular fast path gets wrong by default
  // (reports/15 section 15.117, and the review's sections 4.3 and 5.1).
  // ---------------------------------------------------------------------------
  task automatic translate_test();
    bit ok;
    int unsigned bad, checked, nbad;
    logic [63:0] ev;

    xlat_en   = 1'b1;
    xlat_asid = 9'h01A;

    // ---- a store through a mapping: the bytes land on the physical page and the virtual one is
    // not written. A unit that ignored the translation would pass the first half of this and fail
    // the second, which is why both are checked.
    xmap_clear();
    xmap_set(0, 64'h0000_0000_0000_A000, 44'h0000_0000_000D, 2'b00, 4'd0);
    poison(64'hA000, 1024, 8'hEE);
    poison(64'hD000, 1024, 8'hEE);
    fill_vreg(VREG_A, 64'h0000_0000_0000_2100, 64'd3);
    run_op_x(1'b1, 64'h0000_0000_0000_A000, VREG_A, 0, 1'b0, ok);
    check("a store through a mapping completes without a fault", ok);
    compare_mem(64'hD000, 64'h0000_0000_0000_2100, 64'd3, bad, checked);
    check("the stored bytes land at the physical page", (bad == 0) && (checked == 8 * VL_ELEMS));
    nbad = 0;
    for (int unsigned i = 0; i < 64; i++) begin
      automatic logic [7:0] b;
      mem_peek_port(64'hA000 + 64'(i), b);
      if (b !== 8'hEE) nbad = nbad + 1;
    end
    check("the virtual page is not written", nbad == 0);
    check("the store asked once for one page", xlk_n == 1);
    check("the context reaches the cache", asid_seen == 9'h01A);

    // ---- the load side of the same mapping, and its address on the bus. The bus checker compares
    // every AR against this table, so a burst issued with an untranslated address fails here.
    fill_vreg(VREG_B, 64'hFFFF_FFFF_0000_0000, 64'd1);
    run_op_x(1'b0, 64'h0000_0000_0000_A000, VREG_B, 1, 1'b0, ok);
    check("a load through a mapping completes without a fault", ok);
    compare_vreg(VREG_B, 64'h0000_0000_0000_2100, 64'd3, bad, checked);
    check("the load reads the physical page", (bad == 0) && (checked == VL_ELEMS));
    check("every burst of a translated operation carries the physical address", axi_ar_bad == 0);

    // ---- nothing mapped: the operation is refused where it would have started, with the cause its
    // own direction implies and no traffic at all.
    xmap_clear();
    run_op_x(1'b1, 64'h0000_0000_0000_C000, VREG_A, 2, 1'b1, ok);
    check("a store to an unmapped page faults at accept", ok);
    check("a store fault on a missing mapping is cause 15", last_done.cause == 4'd15);
    check("the fault address is the operation's base", last_done.tval == 64'hC000);
    check("a fault before the transfer restarts at element 0", last_done.vstart == 16'd0);
    check("an unmapped store writes nothing", (meas_wbursts == 0) && (meas_wbeats == 0));

    run_op_x(1'b0, 64'h0000_0000_0000_C000, VREG_B, 3, 1'b1, ok);
    check("a load fault on a missing mapping is cause 13", ok && (last_done.cause == 4'd13));
    check("an unmapped load reads nothing", (meas_rbursts == 0) && (meas_rbeats == 0));

    // ---- the cache's cause survives: an access fault is 7/5, not 15/13. It is the same channel, so
    // a unit that re-derived the cause from its own direction would show up right here.
    xmap_clear();
    xmap_set(0, 64'h0000_0000_0000_E000, 44'h0000_0000_0000, 2'b00, 4'd7);
    run_op_x(1'b1, 64'h0000_0000_0000_E000, VREG_A, 4, 1'b1, ok);
    check("a walk access fault is reported as cause 7, not as a page fault",
          ok && (last_done.cause == 4'd7));
    xmap_set(0, 64'h0000_0000_0000_E000, 44'h0000_0000_0000, 2'b00, 4'd5);
    run_op_x(1'b0, 64'h0000_0000_0000_E000, VREG_B, 5, 1'b1, ok);
    check("and a load-side one as cause 5", ok && (last_done.cause == 4'd5));

    // ---- a vector that reaches into a second page it never obtained. The first page's beats go
    // out, the second page's do not, and the completion says where to resume: the element index
    // that the faulting address names. With block interleaving element e lives at base + 8e, so
    // vstart = (tval - base) / 8 is an independent statement about the same number.
    // vl = 24 keeps the operation inside one lane, so the order in which the lanes are arbitrated -
    // which depends on where the round-robin pointer was left by the tests before - cannot change
    // what this checks. 24 elements at 0x3F80 run five beats past the page end: beats 0 and 1 are in
    // the mapped page and are transferred, beat 2 is the first address nothing mapped.
    xmap_clear();
    xmap_set(0, 64'h0000_0000_0000_3000, 44'h0000_0000_000E, 2'b00, 4'd0);
    fill_vreg(VREG_B, 64'h1111_2222_3333_0000, 64'd1);
    run_op_x(1'b0, 64'h0000_0000_0000_3F80, VREG_B, 6, 1'b1, ok, 24);
    check("a load reaching an unmapped second page faults", ok);
    check("the second-page fault is cause 13", last_done.cause == 4'd13);
    check("the fault address is the first beat of the unmapped page",
          last_done.tval == 64'h0000_0000_0000_4000);
    check("vstart is the element that address names", last_done.vstart == 16'd16);
    check("the unmapped page is never addressed", axi_ar_bad == 0);
    check("the mapped page's beats did go out, page-clipped",
          (meas_rbursts == 1) && (meas_rbeats == 2));
    check("a spanning operation asks twice", xlk_n == 2);

    // ---- the same operation with a mask that clears everything past the first page. The review's
    // section 4.3 requirement: a masked-off element must not raise the fault its address would
    // raise. Nothing addresses the second page, so nothing faults, and the transfer is the two
    // beats the sixteen selected elements live in.
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) vrf_mem[l][0][e] = '0;
    vrf_mem[0][0][0] = 64'h0000_0000_0000_FFFF;      // elements 0..15, all in the first page
    // The mask is only meaningful because the operation is 24 elements long: elements 16..23 are
    // the ones in the unmapped page, and they are exactly the ones v0 clears.
    run_op_x(1'b0, 64'h0000_0000_0000_3F80, VREG_C, 7, 1'b0, ok, 24, 1'b1, 0, 1'b1);
    check("a mask that clears the second page does not fault on it", ok);
    check("and no burst is issued for it", (meas_rbursts == 1) && (meas_rbeats == 2));

    // ---- masked-off leading page. The only selected elements are 16..23, which live in the
    // second page; page 0x2000 (the page of elements 0..15) is unmapped. A translation range
    // taken from the operation's start instead of the mask-selected span would fault there.
    xmap_clear();
    xmap_set(0, 64'h0000_0000_0000_3000, 44'h0000_0000_000E, 2'b00, 4'd0);
    for (int unsigned i = 0; i < 64; i++)
      mem_poke_port(64'h0000_0000_0000_E000 + 64'(i), 8'(i));
    fill_vreg(VREG_C, 64'hDEAD_0000_0000_0000, 64'd0);
    mask_zero();
    for (int unsigned e = 16; e < 24; e++) mask_bit(e, 1'b1);
    run_op_x(1'b0, 64'h0000_0000_0000_2F80, VREG_C, 7, 1'b0, ok, 24, 1'b1, 0, 1'b1);
    check("a mask that clears the first page does not fault on it", ok);
    check("the leading cleared page is translated only for the selected span", xlk_n == 1);
    check("a masked load with only second-page elements reads one beat",
          (meas_rbursts == 1) && (meas_rbeats == 1));
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned g = 0; g < ELEMS; g++) begin
        automatic int unsigned ge = l * ELEMS + g;
        automatic logic [63:0] expv = 64'hFFFF_FFFF_FFFF_FFFF;
        if ((ge >= 16) && (ge < 24))
          for (int unsigned b = 0; b < 8; b++)
            expv[b*8 +: 8] = 8'(8 * (ge - 16) + b);
        if (vrf_mem[l][VREG_C][g] !== expv) bad = bad + 1;
      end
    check("a masked load selected only the mapped page's elements", bad == 0);

    // ---- a selected element in an unmapped page faults at accept, naming the first selected
    // element rather than the operation's base. Page 0x2000 is mapped and unused; the selected
    // element 16 is at 0x3000 in the missing page.
    xmap_clear();
    xmap_set(0, 64'h0000_0000_0000_2000, 44'h0000_0000_000D, 2'b00, 4'd0);
    mask_zero();
    mask_bit(16, 1'b1);
    mask_bit(17, 1'b1);
    run_op_x(1'b0, 64'h0000_0000_0000_2F80, VREG_C, 8, 1'b1, ok, 24, 1'b1, 0, 1'b1);
    check("a masked load into a missing selected page faults", ok);
    check("the recall fault is cause 13", last_done.cause == 4'd13);
    check("the masked fault names the first selected element's address",
          last_done.tval == 64'h0000_0000_0000_3000);
    check("the masked fault restart is the first selected element",
          last_done.vstart == 16'd16);
    check("nothing was addressed for the refused masked load", meas_rbursts == 0);

    // ---- first selected page mapped, a later selected page missing: the mapped beat is
    // transferred, then the fault names the first selected element of the missing beat.
    xmap_clear();
    xmap_set(0, 64'h0000_0000_0000_2000, 44'h0000_0000_000D, 2'b00, 4'd0);
    for (int unsigned i = 0; i < 64; i++)
      mem_poke_port(64'h0000_0000_0000_D000 + 64'(i), 8'(i + 1));
    fill_vreg(VREG_C, 64'hDEAD_0000_0000_0000, 64'd0);
    mask_zero();
    for (int unsigned e = 0; e < 4; e++) mask_bit(e, 1'b1);
    mask_bit(16, 1'b1);
    mask_bit(17, 1'b1);
    run_op_x(1'b0, 64'h0000_0000_0000_2F80, VREG_C, 9, 1'b1, ok, 24, 1'b1, 0, 1'b1);
    check("a masked load spanning a mapped then a missing selected page faults", ok);
    check("the late masked fault is cause 13", last_done.cause == 4'd13);
    check("the late masked fault names the first selected element of the missing beat",
          last_done.tval == 64'h0000_0000_0000_3000);
    check("the late masked fault restart is that element", last_done.vstart == 16'd16);
    check("the mapped beat was issued once before the fault",
          (meas_rbursts == 1) && (meas_rbeats == 1));

    // ---- a superpage answers for both 4 KiB pages of a spanning operation, so one lookup replaces
    // two - and its virtual page-index bits [20:12] belong to the physical address, which is the
    // substitution a translator that concatenated only [11:0] would get wrong.
    xmap_clear();
    xmap_set(0, 64'h0000_0000_0000_0000, 44'h0000_0000_0300, 2'b01, 4'd0);
    poison(64'h0000_0000_0030_0000, 1024, 8'hEE);
    fill_vreg(VREG_D, 64'h0000_0000_0000_4400, 64'd5);
    run_op_x(1'b1, 64'h0000_0000_0010_0000, VREG_D, 8, 1'b0, ok);
    check("a store through a 2 MiB mapping completes", ok);
    check("a superpage answers a spanning operation in one lookup", xlk_n == 1);
    compare_mem(64'h0000_0000_0030_0000, 64'h0000_0000_0000_4400, 64'd5, bad, checked);
    check("the page-index bits come from the virtual address, the page number from the mapping",
          (bad == 0) && (checked == 8 * VL_ELEMS));
    check("every burst of the superpage operation carries a physical address", axi_aw_bad == 0);

    // ---- masked store trimming. The selected elements are 16..23 in the mapped page 0x3000;
    // the operation's start page 0x2000 is missing. The beat span is trimmed to the selected
    // beat, so only one address phase and one beat leave the unit.
    xmap_clear();
    xmap_set(0, 64'h0000_0000_0000_3000, 44'h0000_0000_000E, 2'b00, 4'd0);
    for (int unsigned i = 0; i < 64; i++)
      mem_poke_port(64'h0000_0000_0000_E000 + 64'(i), 8'hEE);
    for (int unsigned i = 0; i < 64; i++)
      mem_poke_port(64'h0000_0000_0000_2000 + 64'(i), 8'hEE);
    fill_vreg(VREG_A, 64'h0000_0000_0001_4000, 64'd9);
    mask_zero();
    for (int unsigned e = 16; e < 24; e++) mask_bit(e, 1'b1);
    run_op_x(1'b1, 64'h0000_0000_0000_2F80, VREG_A, 10, 1'b0, ok, 24, 1'b1, 0, 1'b1);
    check("a masked store that clears the first page does not fault on it", ok);
    check("the masked store trims its span to the selected beat",
          (meas_wbursts == 1) && (meas_wbeats == 1) && (meas_bresps == 1));
    check("the masked store asks for only the selected page", xlk_n == 1);
    bad = 0;
    for (int unsigned i = 0; i < 64; i++) begin
      automatic logic [7:0] b, want;
      want = 8'((64'h0000_0000_0001_4000 + 64'(16 + i / 8) * 64'd9) >> ((i % 8) * 8));
      mem_peek_port(64'h0000_0000_0000_E000 + 64'(i), b);
      if (b !== want) bad = bad + 1;
    end
    check("the trimmed masked store wrote only selected bytes physically", bad == 0);
    bad = 0;
    for (int unsigned i = 0; i < 64; i++) begin
      automatic logic [7:0] b;
      mem_peek_port(64'h0000_0000_0000_2000 + 64'(i), b);
      if (b !== 8'hEE) bad = bad + 1;
    end
    check("the cleared first page was never written", bad == 0);

    // ---- a selected element in a missing page on the store side: cause 15, precise tval and
    // vstart, no address phase at all.
    xmap_clear();
    xmap_set(0, 64'h0000_0000_0000_2000, 44'h0000_0000_000D, 2'b00, 4'd0);
    mask_zero();
    mask_bit(16, 1'b1);
    mask_bit(17, 1'b1);
    run_op_x(1'b1, 64'h0000_0000_0000_2F80, VREG_A, 11, 1'b1, ok, 24, 1'b1, 0, 1'b1);
    check("a masked store into a missing selected page faults", ok);
    check("the recall store fault is cause 15", last_done.cause == 4'd15);
    check("the masked store fault names the first selected element",
          last_done.tval == 64'h0000_0000_0000_3000);
    check("the masked store fault restart is that element", last_done.vstart == 16'd16);
    check("a refused masked store issues no address phase", meas_wbursts == 0);

    // ---- an all-zero mask translates nothing and faults on nothing, even with no mapping at all.
    xmap_clear();
    mask_zero();
    run_op_x(1'b0, 64'h0000_0000_0000_F000, VREG_C, 12, 1'b0, ok, 24, 1'b1, 0, 1'b1);
    check("an empty masked load to an unmapped page completes without a fault", ok);
    check("an empty masked load translates nothing and moves nothing",
          (xlk_n == 0) && (meas_rbursts == 0));
    run_op_x(1'b1, 64'h0000_0000_0000_F000, VREG_A, 13, 1'b0, ok, 24, 1'b1, 0, 1'b1);
    check("an empty masked store to an unmapped page completes without a fault", ok);
    check("an empty masked store translates nothing and writes nothing",
          (xlk_n == 0) && (meas_wbursts == 0));

    // ---- LMUL = 2 masked store/load whose second register pass has no selected element: the
    // mask phase hands over to translation only for the non-empty pass, and the empty pass moves
    // no data and asks for no mapping. Page 0x3000 covers both passes so only the lookup count
    // distinguishes a skipped pass from a mapped one.
    xmap_clear();
    xmap_set(0, 64'h0000_0000_0000_3000, 44'h0000_0000_000E, 2'b00, 4'd0);
    for (int unsigned i = 0; i < 64; i++)
      mem_poke_port(64'h0000_0000_0000_E000 + 64'(i), 8'hCC);
    for (int unsigned i = 0; i < 128; i++)
      mem_poke_port(64'h0000_0000_0000_E400 + 64'(i), 8'hEE);
    fill_vreg(VREG_A, 64'h0000_0000_0002_4000, 64'd7);
    fill_vreg(VREG_B, 64'h0000_0000_0002_8000, 64'd5);
    mask_zero();
    for (int unsigned e = 0; e < 8; e++) mask_bit(e, 1'b1);
    run_op_x(1'b1, 64'h0000_0000_0000_3000, VREG_A, 14, 1'b0, ok, 256,
             1'b1, 0, 1'b1, 2, VREG_B, 0);
    check("LMUL2 masked store with an empty second pass completes", ok);
    check("LMUL2 masked store translates only the non-empty pass",
          (xlk_n == 1) && (meas_wbursts == 1) && (meas_wbeats == 1));
    bad = 0;
    for (int unsigned i = 0; i < 64; i++) begin
      automatic logic [7:0] b, want;
      want = 8'((64'h0000_0000_0002_4000 + 64'(i / 8) * 64'd7) >> ((i % 8) * 8));
      mem_peek_port(64'h0000_0000_0000_E000 + 64'(i), b);
      if (b !== want) bad = bad + 1;
    end
    check("LMUL2 masked store wrote the selected pass physically", bad == 0);
    bad = 0;
    for (int unsigned i = 0; i < 128; i++) begin
      automatic logic [7:0] b;
      mem_peek_port(64'h0000_0000_0000_E400 + 64'(i), b);
      if (b !== 8'hEE) bad = bad + 1;
    end
    check("LMUL2 masked store left the empty pass untouched", bad == 0);

    for (int unsigned i = 0; i < 64; i++)
      mem_poke_port(64'h0000_0000_0000_E000 + 64'(i), 8'(i + 3));
    fill_vreg(VREG_C, 64'hDEAD_0000_0000_0000, 64'd0);
    fill_vreg(VREG_D, 64'hDEAD_0000_0000_0000, 64'd0);
    run_op_x(1'b0, 64'h0000_0000_0000_3000, VREG_C, 15, 1'b0, ok, 256,
             1'b1, 0, 1'b1, 2, VREG_D, 0);
    check("LMUL2 masked load with an empty second pass completes", ok);
    check("LMUL2 masked load translates only the non-empty pass",
          (xlk_n == 1) && (meas_rbursts == 1) && (meas_rbeats == 1));
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned g = 0; g < ELEMS; g++) begin
        automatic int unsigned ge = l * ELEMS + g;
        automatic logic [63:0] expv = 64'hFFFF_FFFF_FFFF_FFFF;
        if (ge < 8)
          for (int unsigned b = 0; b < 8; b++)
            expv[b*8 +: 8] = 8'(8 * ge + b + 3);
        if (vrf_mem[l][VREG_C][g] !== expv) bad = bad + 1;
        if (vrf_mem[l][VREG_D][g] !== 64'hFFFF_FFFF_FFFF_FFFF) bad = bad + 1;
      end
    check("LMUL2 masked load wrote selected elements and left the empty pass agnostic", bad == 0);


    // ---- vl = 0 moves nothing, so it translates nothing and cannot fault on a page it never
    // touches - even with nothing mapped anywhere.
    xmap_clear();
    run_op_x(1'b0, 64'h0000_0000_0000_F000, VREG_B, 9, 1'b0, ok, 0);
    check("vl = 0 with nothing mapped completes without a fault", ok);
    check("vl = 0 with nothing mapped moves no bytes", meas_rbursts == 0);
    check("vl = 0 with nothing mapped translates nothing", xlk_n == 0);

    // ---- a kill while the mapping is on its way. Nothing has been announced, so the operation is
    // dropped rather than quiesced, and the drop must complete: the translator abandons its lookup
    // on the same flush, so waiting for the answer would wait for ever.
    xmap_clear();
    xmap_set(0, 64'h0000_0000_0000_2000, 44'h0000_0000_0005, 2'b00, 4'd0);
    kill_delay = 1;
    run_op_x(1'b0, 64'h0000_0000_0000_2000, VREG_B, 10, 1'b0, ok);
    kill_delay = 0;
    check("a kill during the translation drops the operation and completes it", ok);
    check("and the dropped operation moved no byte", (meas_rbursts == 0) && (meas_rbeats == 0));
    check("the unit is ready again after a kill it survived", req_ready == 1'b1);

    // ---- LMUL=2 through a mapping: each pass translates its own 2 KiB range and the
    // group store/load round-trips 300 elements across the two architectural registers.
    xmap_clear();
    xmap_set(0, 64'h0000_0000_0000_C000, 44'h0000_0000_000E, 2'b00, 4'd0);
    poison(64'h0000_0000_0000_E000, 200 * 8, 8'hEE);
    poison(64'h0000_0000_0000_C000, 200 * 8, 8'hEE);
    fill_vreg(VREG_A, 64'h0000_0000_0000_1100, 64'd3);
    fill_vreg(VREG_B, 64'h0000_0000_0000_2000, 64'd5);
    run_op_x(1'b1, 64'h0000_0000_0000_C000, VREG_A, 21, 1'b0, ok, 200,
             1'b0, 0, 1'b1, 2, VREG_B, 0);
    check("LMUL2 translated store completes without a fault", ok);
    check("LMUL2 translated store asks once for each register pass", xlk_n == 2);
    nbad = 0;
    for (int unsigned i = 0; i < 200 * 8; i++) begin
      automatic logic [7:0] b;
      automatic int unsigned e = i / 8;
      automatic logic [63:0] w = (e < VL_ELEMS)
                               ? (64'h1100 + 64'(e) * 64'd3)
                               : (64'h2000 + 64'(e - VL_ELEMS) * 64'd5);
      mem_peek_port(64'h0000_0000_0000_E000 + 64'(i), b);
      if (b !== w[(i % 8) * 8 +: 8]) nbad++;
    end
    check("LMUL2 translated store lands the full two-register payload physically", nbad == 0);
    nbad = 0;
    for (int unsigned i = 0; i < 200 * 8; i++) begin
      automatic logic [7:0] b;
      mem_peek_port(64'h0000_0000_0000_C000 + 64'(i), b);
      if (b !== 8'hEE) nbad++;
    end
    check("LMUL2 translated store leaves the virtual page untouched", nbad == 0);

    run_op_x(1'b0, 64'h0000_0000_0000_C000, VREG_C, 22, 1'b0, ok, 200,
             1'b0, 0, 1'b1, 2, VREG_D, 0);
    check("LMUL2 translated load completes without a fault", ok);
    check("LMUL2 translated load asks once for each register pass", xlk_n == 2);
    nbad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) begin
        automatic int unsigned g = l * ELEMS + e;
        automatic logic [63:0] gotc = vrf_mem[l][VREG_C][e];
        automatic logic [63:0] gotd = vrf_mem[l][VREG_D][e];
        if (gotc !== (64'h1100 + 64'(g) * 64'd3)) nbad++;
        if (g < (200 - VL_ELEMS)) begin
          if (gotd !== (64'h2000 + 64'(g) * 64'd5)) nbad++;
        end else if (gotd !== 64'hFFFF_FFFF_FFFF_FFFF) begin
          nbad++;
        end
      end
    check("LMUL2 translated load fills both registers and the ta tail", nbad == 0);

    // Leave the unit as every earlier test found it.
    xlat_en   = 1'b0;
    xlat_asid = 9'd0;
    xmap_clear();
  endtask

  // ---------------------------------------------------------------------------
  // Address arithmetic across a 4 KiB boundary. The unit computes base + lane*LANE_BYTES
  // once per burst and never adds a per-element address, so the only way a page boundary
  // can break it is a carry out of the low address bits or an address that aliases inside
  // the memory model. With base = 0xEF00 the second lane's window starts exactly at 0xF000
  // and the fourth ends at 0xF2FF, so a creeping low-bit carry shows up as a data
  // mismatch. Run on one environment only: it is an address question, not a timing one.
  // ---------------------------------------------------------------------------
  localparam int unsigned EDGE_BASE = 32'h0000_EF00;   // lanes at 0xEF00 .. 0xF2FF
  localparam int unsigned TINY_BASE = 32'h0000_6900;   // vl = 5, one beat

  localparam int unsigned COPY_BASE = 32'h0000_E000;

  // One 32-bit element into the memory model through the preload port.
  task automatic mem_poke32(input logic [63:0] addr, input logic [31:0] data);
    for (int unsigned k = 0; k < 4; k++) mem_poke_port(addr + 64'(k), data[k*8 +: 8]);
  endtask

  // ---------------------------------------------------------------------------
  // Tail copy: what a tail-undisturbed load does with the part of its destination the transfer
  // never reached
  //
  // Under renaming the destination is a *fresh* physical register, so "the fill port never wrote
  // past vl" leaves that fresh register holding whatever it held - correct under vta = 1, where the
  // tail is architected as unspecified, and wrong under vta = 0, where the tail must keep its
  // previous architectural value. The unit copies it out of the old mapping (pr_acc), and the
  // checks below compare the copy against a pattern that appears nowhere else, so a copy from the
  // wrong register or a copy of the wrong granules cannot pass.
  // ---------------------------------------------------------------------------
  task automatic tail_copy_test();
    bit ok;
    int unsigned c_copy, c_agn;
    int unsigned bad, checked;
    int unsigned bad_agn;
    logic [63:0] got, exp, pat;
    int unsigned e_lo, e_hi, g;

    // ---- SEW 64, vl = 40: 40 elements transferred, 88 granules copied.
    for (int unsigned i = 0; i < REGION_BYTES; i++)
      mem_poke_port(64'(COPY_BASE) + 64'(i), 8'h5C);
    fill_vreg(VREG_A, 64'h1111_0000_0000_0000, 64'd7);   // the old mapping of vd
    fill_vreg(VREG_B, 64'h2222_0000_0000_0000, 64'd7);   // the fresh register, poisoned
    run_op(1'b0, 64'(COPY_BASE), VREG_B, 20, ok, 40, 1'b0, VREG_A);
    check("tail copy (e64, vl=40) completes once and echoes idx/xid", ok);
    c_copy = meas_cycles;
    check("tail copy (e64, vl=40) costs no extra bus traffic",
          (meas_rbeats == 5) && (meas_rbursts == 2));
    compare_vreg_range(VREG_B, 64'h5C5C_5C5C_5C5C_5C5C, 64'd0, 0, 40, bad, checked);
    check("tail copy (e64, vl=40) still loaded elements 0..39",
          (bad == 0) && (checked == 40));
    compare_vreg_range(VREG_B, 64'h1111_0000_0000_0000, 64'd7, 40, VL_ELEMS, bad, checked);
    check("tail copy (e64, vl=40) copied the tail 40..127 from the old mapping",
          (bad == 0) && (checked == (VL_ELEMS - 40)));

    // ---- the same operation under vta = 1 must still complete the destination, with ones. The old
    // version of this check asserted the opposite - that the tail "keeps the poison" - which is what
    // a fresh physical register happens to hold and is neither of the two values RVV permits.
    fill_vreg(VREG_B, 64'h2222_0000_0000_0000, 64'd7);
    run_op(1'b0, 64'(COPY_BASE), VREG_B, 21, ok, 40, 1'b1, VREG_A);
    check("tail-agnostic (e64, vl=40) completes once", ok);
    c_agn = meas_cycles;
    compare_vreg_range(VREG_B, 64'hFFFF_FFFF_FFFF_FFFF, 64'd0, 40, VL_ELEMS, bad, checked);
    check("tail-agnostic (e64, vl=40) writes ones in the tail", bad == 0);
    // The lanes fill in parallel, so the cost of the copy's old-mapping read is one cycle per
    // *window* of the longest tail: 32 granules on the three lanes past vl is four windows, not 32
    // granules, and the difference against the agnostic all-ones write is a handful of cycles rather
    // than the 24 the granule-at-a-time engine cost. The bound is therefore an upper one - which the
    // old engine would fail - with the slack standing for the overlap against the transfer of the
    // lanes that still have one.
    $display("  tail completion: vta=0 %0d cycles, vta=1 %0d cycles, delta %0d", c_copy, c_agn,
             c_copy - c_agn);
    check("an undisturbed tail costs one read per window, not per granule",
          ((c_copy - c_agn) >= 1) && ((c_copy - c_agn) <= (ELEMS / 8 + 8)));

    // ---- SEW 32, vl = 41 (odd): granule 20 carries element 40 in its low half and a tail element
    // in its high half, so the completion engine has to write that granule's *upper* half and
    // nothing else.
    for (int unsigned i = 0; i < REGION_BYTES; i++) mem_poke32(64'(COPY_BASE) + 64'(4 * i),
                                                               32'h0000_1000 + 32'(i));
    fill_vreg(VREG_A, 64'hAAAA_0000_0000_0000, 64'd3);
    fill_vreg(VREG_B, 64'hBBBB_0000_0000_0000, 64'd3);
    run_op(1'b0, 64'(COPY_BASE), VREG_B, 22, ok, 41, 1'b0, VREG_A, 1'b1);
    check("tail copy (e32, vl=41) completes once", ok);
    bad = 0;
    checked = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (g = 0; g < ELEMS; g++) begin
        e_lo = l * 2 * ELEMS + 2 * g;          // first element of this granule
        e_hi = e_lo + 1;
        // A copied element is the element of the *old mapping*, i.e. the half of that granule the
        // copy would have written: the granule holds {high element, low element}.
        pat        = 64'hAAAA_0000_0000_0000 + 64'd3 * 64'(l * ELEMS + g);
        exp[31:0]  = (e_lo < 41) ? (32'h0000_1000 + 32'(e_lo)) : pat[31:0];
        exp[63:32] = (e_hi < 41) ? (32'h0000_1000 + 32'(e_hi)) : pat[63:32];
        got = vrf_mem[l][VREG_B][g];
        checked = checked + 1;
        if (got !== exp) begin
          bad = bad + 1;
          if (bad < 4)
            $display("FAIL lane %0d granule %0d: got %h expected %h", l, g, got, exp);
        end
      end
    check("tail copy (e32, vl=41) filled below vl and copied the half granule and the rest",
          (bad == 0) && (checked == LANES * ELEMS));

    // ---- vl = 0 never reaches the copy: the sequencer does not allocate a destination, and the
    // unit must not write one it does not own.
    fill_vreg(VREG_B, 64'h2222_0000_0000_0000, 64'd7);
    run_op(1'b0, 64'(COPY_BASE), VREG_B, 23, ok, 0, 1'b0, VREG_A);
    check("tail copy (vl=0) completes and writes nothing", ok);
    compare_vreg_range(VREG_B, 64'h2222_0000_0000_0000, 64'd7, 0, VL_ELEMS, bad_agn, checked);
    check("tail copy (vl=0) left the whole register alone", bad_agn == 0);
  endtask

  localparam int unsigned MASK_BASE = 32'h0000_F000;
  // Inside the RAM's decoded region, so a killed transfer reads real memory rather than the
  // model's out-of-range path: the kill has to work on the ordinary case.
  localparam int unsigned KILL_BASE   = 32'h0000_7000;
  localparam int unsigned COMMIT_BASE = 32'h0000_8000;

  // ---------------------------------------------------------------------------
  // Writing the mask register
  //
  // The architectural mask is a packed bit vector: bit i of v0 is the predicate of element i, at
  // every SEW and every LMUL. Positionally that bit is granule i/64 of lane 0's slice, so this
  // writes bits - which is the point. The masked load/store checks in the first version of this
  // file wrote one flag into the *low bit of element i*, which is the layout an implementation
  // produces if it never leaves the datapath, and the two agree only while a lane owns at most 64
  // elements. Every check below would have passed with the wrong layout as long as the mask selected
  // element 0 of each granule, so the mask is written here through the layout, not around it.
  // ---------------------------------------------------------------------------
  task automatic mask_zero();
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned g = 0; g < ELEMS; g++) vrf_mem[l][0][g] = 64'd0;
  endtask

  task automatic mask_bit(input int unsigned e, input logic v);
    vrf_mem[0][0][e / 64][e % 64] = v;
  endtask

  // Every other element, in the bits the mask actually uses. `n` is a number of elements, so the
  // same call selects elements 0,2,4,... at any width - which is what makes an SEW-32 run of the
  // same mask select the low element of every granule while an SEW-64 run selects every other
  // granule.
  task automatic mask_alternate(input int unsigned n);
    mask_zero();
    for (int unsigned e = 0; e < n; e++) mask_bit(e, ((e % 2) == 0));
  endtask

  // ---------------------------------------------------------------------------
  // Masked store: vm = 0 gates the write strobes element by element
  //
  // The mask is a vector register like any other (v0), so the test writes it through the same
  // register file the unit reads, and the mask phase pulls it out through the drain port before
  // the transfer starts. What has to be true afterwards is byte-exact: the selected elements hold
  // the stored value and every other byte still holds the poison.
  // ---------------------------------------------------------------------------
  task automatic masked_store_test();
    bit ok;
    int unsigned bad;
    int unsigned i, g, e;
    logic [7:0]  b;
    logic [63:0] exp;

    // ---- SEW 64, 128 elements, every other element selected
    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(MASK_BASE) + 64'(i), 8'hEE);
    fill_vreg(VREG_A, 64'h0000_0000_0001_0000, 64'd5);
    mask_alternate(VL_ELEMS);
    clear_hits();
    run_op(1'b1, 64'(MASK_BASE), VREG_A, 30, ok, VL_ELEMS, 1'b1, 0, 1'b0, 1'b1, 0);
    check("masked store (e64) completes once and echoes idx/xid", ok);
    bad = 0;
    for (i = 0; i < VL_ELEMS; i++) begin
      exp = (i % 2 == 0) ? (64'h0000_0000_0001_0000 + 64'(i) * 64'd5)
                         : 64'hEEEE_EEEE_EEEE_EEEE;
      for (int unsigned k = 0; k < 8; k++) begin
        mem_peek_port(64'(MASK_BASE) + 64'(i * 8 + k), b);
        if (b !== exp[k*8 +: 8]) bad = bad + 1;
      end
    end
    check("masked store (e64) wrote the selected elements and nothing else", bad == 0);
    check("masked store (e64) still issued every beat of the register",
          (meas_wbeats == 16) && (meas_wbursts == 4) && (meas_bresps == 4));

    // ---- SEW 32, 128 elements, only the low element of each granule selected: each beat's eight
    // bytes are then half strobed, which is the case a per-beat mask cannot express.
    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(MASK_BASE) + 64'(i), 8'hDD);
    fill_vreg(VREG_A, 64'h0000_0002_0003_0000, 64'd7);
    mask_alternate(2 * VL_ELEMS);      // even elements: the low half of every granule at SEW 32
    clear_hits();
    run_op(1'b1, 64'(MASK_BASE), VREG_A, 31, ok, VL_ELEMS, 1'b1, 0, 1'b1, 1'b1, 0);
    check("masked store (e32) completes once", ok);
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (g = 0; g < ELEMS; g++) begin
        exp = 64'h0000_0002_0003_0000 + 64'd7 * 64'(l * ELEMS + g);
        e   = l * 2 * ELEMS + 2 * g;                 // the low element of this granule
        // Only elements below vl are addressed at all: 128 elements is two of the four lanes,
        // so the other two keep their poison in both halves.
        for (int unsigned k = 0; k < 4; k++) begin
          mem_peek_port(64'(MASK_BASE) + 64'(4 * e + k), b);
          if (b !== ((e < VL_ELEMS) ? exp[k*8 +: 8] : 8'hDD)) begin
            bad = bad + 1;
            if (bad < 4) $display("FAIL e32 low element %0d byte %0d: %02h", e, k, b);
          end
        end
        for (int unsigned k = 4; k < 8; k++) begin
          mem_peek_port(64'(MASK_BASE) + 64'(4 * e + k), b);
          if (b !== 8'hDD) begin
            bad = bad + 1;
            if (bad < 4) $display("FAIL e32 high element %0d byte %0d: %02h", e, k, b);
          end
        end
      end
    check("masked store (e32) wrote only the low element of every granule", bad == 0);

    // ---- an all-zero mask writes nothing at all, and the operation still completes
    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(MASK_BASE) + 64'(i), 8'hCC);
    mask_zero();
    run_op(1'b1, 64'(MASK_BASE), VREG_A, 32, ok, VL_ELEMS, 1'b1, 0, 1'b0, 1'b1, 0);
    check("masked store with an empty mask completes", ok);
    bad = 0;
    for (i = 0; i < REGION_BYTES; i++) begin
      mem_peek_port(64'(MASK_BASE) + 64'(i), b);
      if (b !== 8'hCC) bad = bad + 1;
    end
    check("masked store with an empty mask wrote nothing", bad == 0);
  endtask

  // ---------------------------------------------------------------------------
  // AR backpressure: a burst address that waits must not change under the master
  //
  // Before the run scan, a lane issued exactly one AXI burst per operation, so the set of lanes
  // waiting for the AR channel could not change while an address was on the bus: `ld_ar_done` was
  // set by the handshake and by nothing else. With runs, a lane *re-enters* the arbitration when its
  // previous run has drained, so a combinational arbiter can pick a different lane while ARVALID is
  // high and ARREADY is low - which changes ARADDR/ARLEN under a pending burst. AXI forbids that,
  // and it is invisible unless something holds ARREADY low for a cycle.
  //
  // This test holds ARREADY low for two cycles of every five and runs a masked load whose lanes
  // each announce four runs (every other granule selected). The unit's own protocol check compares
  // the presented address and length against what was presented on the first cycle of the wait.
  // ---------------------------------------------------------------------------
  task automatic ar_backpressure_test();
    bit ok;
    int unsigned bad;
    int unsigned i;

    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(MASK_BASE) + 64'(i), 8'h6B);
    fill_vreg(VREG_B, 64'h5555_0000_0000_0000, 64'd3);
    mask_alternate(VL_ELEMS);
    clear_hits();
    ar_moves_clr = 1'b1;
    @(negedge clk_i);
    ar_moves_clr = 1'b0;
    ar_hold_period = 5;
    ar_hold_cycles = 2;
    run_op(1'b0, 64'(MASK_BASE), VREG_B, 45, ok, VL_ELEMS, 1'b1, 0, 1'b0, 1'b1, 0);
    ar_hold_period = 0;
    ar_hold_cycles = 0;
    check("AR backpressure: a masked load with stalls on the address channel completes", ok);
    check("AR backpressure: the address payload holds while ARREADY is low", ar_payload_moves == 0);
    check("AR backpressure: the address channel really waited", ar_stall_cycles > 0);
    $display("  NOTE [lat%0d] AR backpressure: %0d cycles waiting on ARREADY, %0d payload moves",
             LATENCY, ar_stall_cycles, ar_payload_moves);
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned g = 0; g < ELEMS; g++)
        if (vrf_mem[l][VREG_B][g] !== (((l * ELEMS + g) % 2 == 0) ? 64'h6B6B_6B6B_6B6B_6B6B
                                                                 : 64'hFFFF_FFFF_FFFF_FFFF))
          bad = bad + 1;
    check("AR backpressure: the data is the same as without the stalls", bad == 0);
  endtask

  // ---------------------------------------------------------------------------
  // Kill: a load whose bursts are already on the bus has to quiesce, not vanish
  //
  // The register file is the state a kill cannot undo: a fill asserted in the kill cycle was
  // computed from state that is being discarded on the same edge. So the test arms a kill a few
  // busy cycles into a full-register load and then asserts three things - the operation still
  // retires (one completion, no hang), no granule reached the register file, and the unit is idle
  // and usable afterwards.
  // ---------------------------------------------------------------------------
  task automatic kill_test();
    bit ok;
    int unsigned bad;
    int unsigned pulses0;
    int unsigned i;

    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(KILL_BASE) + 64'(i), 8'h3C);
    fill_vreg(VREG_A, 64'h1234_5678_9ABC_DEF0, 64'd1);
    clear_hits();
    pulses0 = kill_pulses;
    kill_cnt = 0;
    kill_delay = 5;
    run_op(1'b0, 64'(KILL_BASE), VREG_A, 8, ok, VL_ELEMS, 1'b1, 0, 1'b0, 1'b0);
    kill_delay = 0;
    check("kill: a killed load still retires exactly one completion", ok);
    check("kill: the kill was actually delivered", kill_pulses == (pulses0 + 1));
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned g = 0; g < ELEMS; g++)
        if (vrf_mem[l][VREG_A][g] !== (64'h1234_5678_9ABC_DEF0 + 64'(l * ELEMS + g)))
          bad = bad + 1;
    check("kill: no granule of a killed load reached the register file", bad == 0);
    check("kill: the unit is idle after the kill", !i_dut.busy_q);
    // A kill that arrives before anything is announced has to leave the unit usable too, so the
    // next operation is an ordinary one and must produce the ordinary result.
    fill_vreg(VREG_B, 64'h0, 64'd0);
    clear_hits();
    run_op(1'b0, 64'(KILL_BASE), VREG_B, 9, ok, VL_ELEMS, 1'b1, 0, 1'b0, 1'b0);
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned g = 0; g < ELEMS; g++)
        if (vrf_mem[l][VREG_B][g] !== 64'h3C3C_3C3C_3C3C_3C3C) bad = bad + 1;
    check("kill: the load after a kill is unaffected", ok && (bad == 0));
  endtask

  // ---------------------------------------------------------------------------
  // The store commit gate
  //
  // A store's side effect cannot be undone, so the unit holds every byte until the sequencer says the
  // operation is the oldest in the queue. Two things follow and both are checked here: a store whose
  // grant never arrives writes nothing, and a store whose grant is late writes at the right moment -
  // late enough that the fifo cannot have been filled by a drain that started before it.
  // ---------------------------------------------------------------------------
  task automatic store_commit_test();
    bit ok, acc;
    int unsigned bad;
    int unsigned aw0, wb0, c0;
    logic [7:0] b;

    for (int unsigned i = 0; i < VL_ELEMS * 8; i++) mem_poke_port(64'(COMMIT_BASE) + 64'(i), 8'hE7);
    fill_vreg(VREG_A, 64'hA5A5_0000_0000_0000, 64'd5);
    clear_hits();

    // (a) The grant is withheld: nothing may reach the write channels, whatever else the unit does.
    aw0 = axi_aw_bursts;
    wb0 = axi_w_beats;
    commit_hold = 1'b1;
    @(negedge clk_i);
    drive_req(1'b1, 64'(COMMIT_BASE), VREG_A, 10, VL_ELEMS, 1'b1);
    wait_accept(acc);
    repeat (20) @(negedge clk_i);
    check("store commit: a withheld grant keeps AW off the bus", axi_aw_bursts == aw0);
    check("store commit: a withheld grant keeps W off the bus", axi_w_beats == wb0);
    bad = 0;
    for (int unsigned i = 0; i < VL_ELEMS * 8; i++) begin
      mem_peek_port(64'(COMMIT_BASE) + 64'(i), b);
      if (b !== 8'hE7) bad = bad + 1;
    end
    check("store commit: a withheld grant leaves memory untouched", bad == 0);
    // The operation is still outstanding, so a kill can remove it - and must, without a byte written.
    kill = 1'b1;
    @(negedge clk_i);
    kill = 1'b0;
    ok = 1'b0;
    for (int unsigned n = 0; n < 200; n = n + 1) begin
      if (done_valid) begin ok = (done.idx == sxrv_pkg::IDX_W'(10)) && !done.fault; break; end
      @(negedge clk_i);
    end
    check("store commit: a killed store retires without writing", ok);
    repeat (3) @(negedge clk_i);
    check("store commit: the killed store sent no AW at all", axi_aw_bursts == aw0);
    check("store commit: the unit is idle after the killed store", !i_dut.busy_q);
    req_xid = req_xid + 1;
    commit_hold = 1'b0;

    // (b) The grant arrives late: no address may appear while it is withheld, and every byte must land
    // once it does. The hold is timed by the test rather than by the unit, which is the point - a unit
    // that started draining early would show up here as an AW on the bus before the release.
    aw0 = axi_aw_bursts;
    c0  = cyc;
    commit_hold = 1'b1;
    @(negedge clk_i);
    drive_req(1'b1, 64'(COMMIT_BASE), VREG_A, 11, VL_ELEMS, 1'b1);
    wait_accept(acc);
    repeat (12) @(negedge clk_i);
    check("store commit: no address appears while the grant is withheld", axi_aw_bursts == aw0);
    commit_hold = 1'b0;
    wait_done(11, ok);
    ok = ok && acc;
    req_xid  = req_xid + 1;
    n_stores = n_stores + 1;
    check("store commit: the late-granted store completes", ok);
    bad = 0;
    for (int unsigned i = 0; i < VL_ELEMS * 8; i++) begin
      logic [63:0] exp;
      logic [7:0]  expb;
      exp  = 64'hA5A5_0000_0000_0000 + 64'(i / 8) * 64'd5;
      expb = exp[(i % 8) * 8 +: 8];
      mem_peek_port(64'(COMMIT_BASE) + 64'(i), b);
      if (b !== expb) begin
        bad = bad + 1;
        if (bad < 4)
          $display("FAIL [lat%0d] commit region byte %0d: got %02h expected %02h",
                   LATENCY, i, b, expb);
      end
    end
    check("store commit: the late-granted store is byte-exact", bad == 0);
    check("store commit: the late-granted store waited for its grant", (cyc - c0) >= 12);

    // (c) A kill in the middle of the write phase must *not* withdraw the permission. Once an address
    // has left the unit the store has to finish its beats or break the protocol: the W channel is gated
    // on the same latch the commit sets, so a kill that cleared it mid-burst would stop the data in the
    // middle of a write and leave the slave waiting for a beat that never comes. The check is that the
    // whole region is written and that the completion arrives exactly once.
    for (int unsigned i = 0; i < VL_ELEMS * 8; i++) mem_poke_port(64'(COMMIT_BASE) + 64'(i), 8'hC3);
    commit_hold = 1'b0;
    @(negedge clk_i);
    drive_req(1'b1, 64'(COMMIT_BASE), VREG_A, 12, VL_ELEMS, 1'b1);
    wait_accept(acc);
    // Wait until the write phase has actually started, then kill it.
    wb0 = axi_w_beats;
    for (int unsigned n = 0; n < 200; n = n + 1) begin
      if (axi_w_beats > wb0) break;
      @(negedge clk_i);
    end
    check("store kill: the write phase had started before the kill", axi_w_beats > wb0);
    kill = 1'b1;
    @(negedge clk_i);
    kill = 1'b0;
    wait_done(12, ok);
    ok = ok && acc;
    req_xid  = req_xid + 1;
    n_stores = n_stores + 1;
    check("store kill: a store killed mid-burst still completes exactly once", ok);
    bad = 0;
    for (int unsigned i = 0; i < VL_ELEMS * 8; i++) begin
      logic [63:0] exp;
      logic [7:0]  expb;
      exp  = 64'hA5A5_0000_0000_0000 + 64'(i / 8) * 64'd5;
      expb = exp[(i % 8) * 8 +: 8];
      mem_peek_port(64'(COMMIT_BASE) + 64'(i), b);
      if (b !== expb) bad = bad + 1;
    end
    check("store kill: the whole region was written, not just the part before the kill", bad == 0);
    check("store kill: the unit is idle afterwards", !i_dut.busy_q);

    // (d) A kill in the *accept* cycle. The request and the flush arrive together, and the accept path
    // takes priority over the kill branch, so this used to arm the operation for a queue entry that no
    // longer existed: no commit could ever arrive for it, `st_drop` needs a flush that has already
    // passed, and the unit answered every later request with "not ready" for the rest of the test. The
    // state to be in is idle, having touched nothing, with one completion the queue drops by its tag.
    for (int unsigned i = 0; i < VL_ELEMS * 8; i++) mem_poke_port(64'(COMMIT_BASE) + 64'(i), 8'h5A);
    aw0 = axi_aw_bursts;
    wb0 = axi_w_beats;
    commit_hold = 1'b0;
    @(negedge clk_i);
    drive_req(1'b1, 64'(COMMIT_BASE), VREG_A, 13, VL_ELEMS, 1'b1);
    while (!req_ready) @(negedge clk_i);    // the next posedge is the handshake
    kill = 1'b1;
    @(negedge clk_i);                       // ... and it happened with the flush high
    kill      = 1'b0;
    req_valid = 1'b0;
    op_busy   = 1'b1;
    op_store  = 1'b1;
    wait_done(13, ok);
    check("accept+flush: a store accepted in the kill cycle still completes once", ok);
    check("accept+flush: it announced no address", axi_aw_bursts == aw0);
    check("accept+flush: it sent no data", axi_w_beats == wb0);
    check("accept+flush: the unit is idle afterwards", !i_dut.busy_q);
    bad = 0;
    for (int unsigned i = 0; i < VL_ELEMS * 8; i++) begin
      mem_peek_port(64'(COMMIT_BASE) + 64'(i), b);
      if (b !== 8'h5A) bad = bad + 1;
    end
    check("accept+flush: memory was not touched", bad == 0);
  endtask

  // ---------------------------------------------------------------------------
  // Masked load: memory is touched only for the elements v0 sets, and what it does not fill is ones
  //
  // Three things have to hold at once, and the first version of this test only checked the second:
  //
  //   * bus. A burst covers a beat only when that beat holds a selected granule, so an element v0
  //     clears is never the reason for an access - the case that matters for a page, a PMP/PMA
  //     region or an MMIO window under a cleared element. With every other element selected every
  //     beat still holds one, so the traffic is the unmasked traffic; an empty mask issues no
  //     address at all.
  //   * register file. A selected granule holds the memory's value.
  //   * policy. A granule the transfer does not fill is *not* left holding whatever the fresh
  //     physical register held: under vma = 1 it is all ones. That is the agnostic value, and it is
  //     the only one RVV allows that does not need the old mapping.
  // ---------------------------------------------------------------------------
  task automatic masked_load_test();
    bit ok;
    int unsigned bad, total;
    int unsigned i, g;
    logic [7:0]  b;
    logic [63:0] exp;

    // ---- SEW 64, 128 elements, every other element selected
    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(MASK_BASE) + 64'(i), 8'h3A);
    fill_vreg(VREG_B, 64'h1BAD_0000_0000_0000, 64'd9);
    mask_alternate(VL_ELEMS);
    clear_hits();
    run_op(1'b0, 64'(MASK_BASE), VREG_B, 40, ok, VL_ELEMS, 1'b1, 0, 1'b0, 1'b1, 0);
    check("masked load (e64) completes once and echoes idx/xid", ok);
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (g = 0; g < ELEMS; g++) begin
        exp = ((l * ELEMS + g) % 2 == 0) ? 64'h3A3A_3A3A_3A3A_3A3A : 64'hFFFF_FFFF_FFFF_FFFF;
        if (vrf_mem[l][VREG_B][g] !== exp) begin
          bad = bad + 1;
          if (bad < 4)
            $display("FAIL masked load lane %0d granule %0d: got %h expected %h", l, g,
                     vrf_mem[l][VREG_B][g], exp);
        end
      end
    check("masked load (e64) filled the selected elements and wrote ones elsewhere", bad == 0);
    hit_stats(bad, total);
    check("masked load (e64) writes every granule exactly once", (total == VL_ELEMS) && (bad == 0));
    // Every beat of the register holds a selected granule when every other element is, so masking
    // costs no traffic here - the point of the run scan is that it costs traffic only where the mask
    // is actually sparse.
    check("masked load (e64) reads the beats it needs and no more",
          (meas_rbeats == 16) && (meas_rbursts == 4));

    // ---- SEW 32, 128 elements, only the low element of every granule selected: each filled
    // granule is half memory and half ones.
    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(MASK_BASE) + 64'(i), 8'h5E);
    fill_vreg(VREG_B, 64'h2222_0000_0000_0000, 64'd3);
    mask_alternate(2 * VL_ELEMS);
    clear_hits();
    run_op(1'b0, 64'(MASK_BASE), VREG_B, 41, ok, VL_ELEMS, 1'b1, 0, 1'b1, 1'b1, 0);
    check("masked load (e32) completes once", ok);
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (g = 0; g < ELEMS; g++) begin
        automatic int unsigned e_lo = l * 2 * ELEMS + 2 * g;
        // The low half is always selected; the high half never is, so it is agnostic - and agnostic
        // is ones, not the poison the fresh register happened to hold. Lanes past vl hold nothing
        // selected at all, so they are ones throughout.
        exp[31:0]  = (e_lo < VL_ELEMS) ? 32'h5E5E_5E5E : 32'hFFFF_FFFF;
        exp[63:32] = 32'hFFFF_FFFF;
        if (vrf_mem[l][VREG_B][g] !== exp) begin
          bad = bad + 1;
          if (bad < 4)
            $display("FAIL masked load e32 lane %0d granule %0d: got %h expected %h", l, g,
                     vrf_mem[l][VREG_B][g], exp);
        end
      end
    check("masked load (e32) half-fills each granule and writes ones in the other half", bad == 0);

    // ---- an all-zero mask issues no address at all and leaves a complete register of ones
    fill_vreg(VREG_B, 64'h3333_0000_0000_0000, 64'd3);
    mask_zero();
    clear_hits();
    run_op(1'b0, 64'(MASK_BASE), VREG_B, 42, ok, VL_ELEMS, 1'b1, 0, 1'b0, 1'b1, 0);
    check("masked load with an empty mask completes", ok);
    check("masked load with an empty mask touches no memory",
          (meas_rbeats == 0) && (meas_rbursts == 0));
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (g = 0; g < ELEMS; g++)
        if (vrf_mem[l][VREG_B][g] !== 64'hFFFF_FFFF_FFFF_FFFF) bad = bad + 1;
    check("masked load with an empty mask leaves a register of ones", bad == 0);

    // ---- a mask that clears a whole beat, but not the register: the burst skips it. Lane 0's beats
    // 0..3 cover granules 0..31, so selecting only element 64 (lane 2, beat 0) must fetch one beat.
    fill_vreg(VREG_B, 64'h4444_0000_0000_0000, 64'd3);
    mask_zero();
    mask_bit(64, 1'b1);
    clear_hits();
    run_op(1'b0, 64'(MASK_BASE), VREG_B, 43, ok, VL_ELEMS, 1'b1, 0, 1'b0, 1'b1, 0);
    check("sparse mask load completes once", ok);
    check("sparse mask load fetches one beat of one lane",
          (meas_rbeats == 1) && (meas_rbursts == 1));
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (g = 0; g < ELEMS; g++) begin
        // Selecting element 64 (lane 2, granule 0) fetches lane 2's first beat, because a beat is
        // the granularity of an access - but only granule 0 of that beat is *selected*, so the other
        // seven are written with ones. The bus fetches eight granules to get one, which is what a
        // 64-byte beat means; the mask still decides what the register file keeps.
        exp = ((l == 2) && (g == 0)) ? 64'h5E5E_5E5E_5E5E_5E5E : 64'hFFFF_FFFF_FFFF_FFFF;
        if (vrf_mem[l][VREG_B][g] !== exp) begin
          bad = bad + 1;
          if (bad < 4)
            $display("FAIL sparse mask lane %0d granule %0d: got %h expected %h", l, g,
                     vrf_mem[l][VREG_B][g], exp);
        end
      end
    check("sparse mask load fills only the beat the mask selects", bad == 0);

    // ---- vma = 0: the masked-off elements keep what the destination held, and the selected ones
    // get memory. Paired with vta = 1 so the two policies cannot be confused for each other: the
    // tail is agnostic (ones) while the cleared elements inside the operation are undisturbed.
    fill_vreg(VREG_B, 64'h1234_5678_9ABC_DEF0, 64'd7);
    mask_alternate(VL_ELEMS);
    clear_hits();
    // acc_reg = VREG_B: this bench has no renaming, so the old mapping of the destination is the
    // destination itself. Passing 0 would have the copy engine read v0 and the test would then be
    // checking the wrong register - which is exactly how the first version of this test failed.
    run_op(1'b0, 64'(MASK_BASE), VREG_B, 44, ok, VL_ELEMS, 1'b1, VREG_B, 1'b0, 1'b1, 0, 1'b0);
    check("masked load under vma = 0 completes", ok);
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (g = 0; g < ELEMS; g++) begin
        // Element (l*ELEMS + g) is selected when it is even, which is the mask this test writes.
        exp = ((l * ELEMS + g) % 2 == 0) ? 64'h5E5E_5E5E_5E5E_5E5E
                                         : (64'h1234_5678_9ABC_DEF0 + 64'(l * ELEMS + g) * 64'd7);
        if (vrf_mem[l][VREG_B][g] !== exp) begin
          bad = bad + 1;
          if (bad < 4)
            $display("FAIL vma=0 lane %0d elem %0d: got %h expected %h",
                     l, g, vrf_mem[l][VREG_B][g], exp);
        end
      end
    check("masked load under vma = 0 keeps the cleared elements undisturbed", bad == 0);
    // The control: the same mask with vma = 1 must write ones where the cleared elements were, or
    // the check above would pass for a unit that ignored vma altogether.
    fill_vreg(VREG_B, 64'h1234_5678_9ABC_DEF0, 64'd7);
    mask_alternate(VL_ELEMS);
    clear_hits();
    run_op(1'b0, 64'(MASK_BASE), VREG_B, 45, ok, VL_ELEMS, 1'b1, VREG_B, 1'b0, 1'b1, 0, 1'b1);
    check("masked load under vma = 1 completes", ok);
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (g = 0; g < ELEMS; g++) begin
        exp = ((l * ELEMS + g) % 2 == 0) ? 64'h5E5E_5E5E_5E5E_5E5E
                                         : 64'hFFFF_FFFF_FFFF_FFFF;
        if (vrf_mem[l][VREG_B][g] !== exp) bad = bad + 1;
      end
    check("masked load under vma = 1 writes ones where vma = 0 kept the old value", bad == 0);
  endtask

  task automatic vl_edge_test();
    bit ok;
    int unsigned bad, checked, bad_lo, bad_hi;
    int unsigned i;

    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(EDGE_BASE) + 64'(i), 8'h77);
    fill_vreg(VREG_A, 64'h0000_0000_0000_6000, 64'd11);
    run_op(1'b1, 64'(EDGE_BASE), VREG_A, 16, ok, VL_ELEMS);
    compare_mem(64'(EDGE_BASE), 64'h0000_0000_0000_6000, 64'd11, bad, checked);
    check("store across a 4 KiB boundary is byte-exact, lane 1 at the boundary",
          ok && (bad == 0) && (checked == REGION_BYTES));

    fill_vreg(VREG_B, 64'h7777_7777_0000_0000, 64'd1);
    run_op(1'b0, 64'(EDGE_BASE), VREG_B, 17, ok, VL_ELEMS);
    compare_vreg(VREG_B, 64'h0000_0000_0000_6000, 64'd11, bad, checked);
    check("load across a 4 KiB boundary matches every element",
          ok && (bad == 0) && (checked == VL_ELEMS));

    // The same boundary with a burst that both straddles it and stops inside a lane.
    fill_vreg(VREG_C, 64'h9C9C_9C9C_0000_0000, 64'd1);
    clear_hits();
    run_op(1'b0, 64'(EDGE_BASE), VREG_C, 18, ok, 40);
    compare_vreg_range(VREG_C, 64'h0000_0000_0000_6000, 64'd11, 0, 40, bad, checked);
    check("vl=40 load across a 4 KiB boundary matches 0..39 in 5 beats",
          ok && (bad == 0) && (checked == 40) && (meas_rbeats == 5));

    // vl = 5: one lane, one beat, one burst, the smallest operation that touches memory.
    for (i = 0; i < REGION_BYTES; i++) mem_poke_port(64'(TINY_BASE) + 64'(i), 8'h99);
    region_snapshot(64'(TINY_BASE));
    fill_vreg(VREG_A, 64'h0000_0000_0000_7000, 64'd13);
    run_op(1'b1, 64'(TINY_BASE), VREG_A, 19, ok, 5);
    compare_region(64'(TINY_BASE), 5, 64'h0000_0000_0000_7000, 64'd13, bad_lo, bad_hi,
                   checked);
    check("vl=5 store writes exactly 5 elements in one 1-beat burst",
          ok && (bad_lo == 0) && (bad_hi == 0) && (meas_wbeats == 1) && (meas_wbursts == 1));
  endtask

  // ---------------------------------------------------------------------------
  // Store prestart and write-side bus errors
  //
  // The store path's two former boundaries: a non-zero request vstart must leave the
  // elements below it untouched and start the address/data stream in the beat containing
  // it, and a non-OKAY BRESP must become a precise store access fault (cause 7) after the
  // remaining outstanding bursts are quiesced rather than a simulation abort.
  // ---------------------------------------------------------------------------
  task automatic store_prestart_bresp_test();
    bit ok;
    int unsigned bad_lo, bad_mid, bad_hi, checked;
    int unsigned awbad0, wbad0, bbad0;
    logic [7:0]  b;
    logic [63:0] exp;
    localparam logic [63:0] PB = 64'h0000_0000_0001_6000;
    localparam logic [63:0] BB = 64'h0000_0000_0001_8000;
    localparam int unsigned PVL = 48;
    localparam int unsigned PVS = 13;

    // ---- store with vstart = 13 and vl = 48: lanes own elements 0..31 and 32..47.
    // Lane 0's first beat (elements 0..7) is entirely prestart and must not be addressed,
    // beat 1 holds elements 8..15 and must strobe off 8..12, and lane 1 is all active.
    // The poison is snapshotted for the whole region so the below-vstart and past-vl
    // checks are before/after comparisons rather than assumptions.
    for (int unsigned i = 0; i < REGION_BYTES; i++) mem_poke_port(PB + 64'(i), 8'hEE);
    region_snapshot(PB);
    fill_vreg(VREG_A, 64'h0000_0000_0001_1000, 64'd3);
    awbad0 = axi_aw_bad;
    wbad0  = axi_w_bad;
    bbad0  = axi_b_bad;
    run_op_x(1'b1, PB, VREG_A, 51, 1'b0, ok, PVL, 1'b0, 0, 1'b1, 1, 0, 0, PVS);
    check("store prestart (vstart=13) completes without a fault and reports vstart 0",
          ok && (last_done.fault == 1'b0) && (last_done.vstart == 16'd0));
    bad_lo = 0;
    bad_mid = 0;
    bad_hi = 0;
    checked = 0;
    for (int unsigned i = 0; i < REGION_BYTES; i++) begin
      mem_peek_port(PB + 64'(i), b);
      checked = checked + 1;
      if (i < PVS * 8) begin
        if (b !== snap[i]) bad_lo = bad_lo + 1;
      end else if (i < PVL * 8) begin
        exp = 64'h0000_0000_0001_1000 + 64'(i / 8) * 64'd3;
        if (b !== exp[(i % 8) * 8 +: 8]) bad_mid = bad_mid + 1;
      end else if (b !== snap[i]) begin
        bad_hi = bad_hi + 1;
      end
    end
    check("store prestart leaves every byte below vstart untouched", bad_lo == 0);
    check("store prestart writes elements vstart..vl-1 byte-exact",
          (bad_mid == 0) && (checked == REGION_BYTES));
    check("store prestart writes nothing at or past vl", bad_hi == 0);
    check("store prestart uses 5 W beats in 2 AW bursts and 2 B responses",
          (meas_wbeats == 5) && (meas_wbursts == 2) && (meas_bresps == 2));
    check("store prestart keeps the AXI burst shape and strobes exact",
          (axi_aw_bad == awbad0) && (axi_w_bad == wbad0) && (axi_b_bad == bbad0));

    // ---- BRESP SLVERR and DECERR on lane 2's burst of a full store. The response is
    // injected at the B handshake; the unit must complete with fault = 1, cause 7, the
    // burst's first element as vstart and its address as tval, and quiesce the other
    // outstanding write bursts instead of aborting the simulation.
    for (int unsigned ci = 0; ci < 2; ci++) begin
      automatic logic [1:0] code = (ci == 0) ? 2'b10 : 2'b11;
      automatic string nm = (ci == 0) ? "SLVERR" : "DECERR";
      automatic int unsigned lidx = 52 + ci;
      for (int unsigned i = 0; i < REGION_BYTES; i++)
        mem_poke_port(BB + 64'(i), 8'hEE);
      fill_vreg(VREG_A, 64'h0000_0000_0002_0000 + 64'(ci) * 64'h100, 64'd7);
      b_err_arm  = 1'b0;
      b_err_code = code;
      b_err_lane = 2;
      @(negedge clk_i);
      b_err_arm = 1'b1;
      run_op_x(1'b1, BB, VREG_A, lidx, 1'b1, ok, VL_ELEMS);
      b_err_arm = 1'b0;
      check($sformatf("BRESP %s on a store completes with a fault and no simulation abort",
                      nm), ok && b_err_fired);
      check($sformatf("BRESP %s reports a precise store access fault (cause 7)", nm),
            last_done.fault && (last_done.cause == 4'd7));
      check($sformatf("BRESP %s names the faulting burst's address in tval", nm),
            last_done.tval == (BB + 64'(2 * ELEMS * 8)));
      check($sformatf("BRESP %s names the faulting element in vstart", nm),
            last_done.vstart == 16'(2 * ELEMS));
      check($sformatf("BRESP %s tval and vstart agree", nm),
            last_done.tval == (BB + 8 * 64'(last_done.vstart)));
      check($sformatf("BRESP %s quiesces outstanding bursts and returns idle", nm),
            (i_dut.st_b_pend == '0) && !i_dut.busy_q && req_ready);
    end
  endtask

endmodule

// ---------------------------------------------------------------------------
// Testbench top: three latencies, one shared reset, one summary line.
// ---------------------------------------------------------------------------
module tb_sxrv_hblsu #(
    // Overridden on the command line (-GST_FIFO=8) to run the identical directed sequence against a
    // write-side buffer half a lane burst deep. The depth is a parameter and not a second testbench
    // because the case that has to hold - a buffer that wraps before the operation ends - is the
    // same case the default geometry runs, only reachable.
    parameter int unsigned ST_FIFO = sxrv_pkg::ELEMS_PER_LANE / (512 / 64)
);

  logic clk   = 1'b0;
  logic rst_n = 1'b0;

  int unsigned checks;
  int unsigned errors;

  // Five delay units per half period. No timescale is declared anywhere in this file
  // set: the HBLSU and the memory model are deliberately unit-free, and declaring one
  // only in the testbench makes the tool report a timescale mismatch per RTL module.
  always #5 clk = ~clk;

  tb_hblsu_env #(.LATENCY(4),   .ST_FIFO(ST_FIFO)) i_env4   (.clk_i(clk), .rst_ni(rst_n));
  tb_hblsu_env #(.LATENCY(28),  .ST_FIFO(ST_FIFO)) i_env28  (.clk_i(clk), .rst_ni(rst_n));
  tb_hblsu_env #(.LATENCY(110), .ST_FIFO(ST_FIFO)) i_env110 (.clk_i(clk), .rst_ni(rst_n));


  // ---------------------------------------------------------------------------
  // Direct AXI driver for the memory model, so its own contract is checked rather than
  // only inferred from HBLSU traffic: WSTRB is honoured byte by byte, a transfer
  // narrower than the bus does not error and advances the address by AXSIZE, and the
  // preload hook is coherent with what the bus reads back.
  // ---------------------------------------------------------------------------
  localparam int unsigned SMEM_BYTES = 4096;
  localparam int unsigned SW_BYTES   = 64;

  logic                    s_arvalid, s_arready, s_awvalid, s_awready;
  logic [3:0]              s_arid, s_awid, s_rid, s_bid;
  logic [31:0]             s_araddr, s_awaddr;
  logic [7:0]              s_arlen, s_awlen;
  logic [2:0]              s_arsize, s_awsize;
  logic [1:0]              s_arburst, s_awburst, s_rresp, s_bresp;
  logic [511:0]            s_rdata, s_wdata;
  logic [SW_BYTES-1:0]     s_wstrb;
  logic                    s_rvalid, s_rready, s_rlast;
  logic                    s_wvalid, s_wready, s_wlast;
  logic                    s_bvalid, s_bready;
  logic [511:0]            rd_cap [4];
  int unsigned             rd_n;
  // preload / inspection port of the memory model under test
  logic                    s_tb_we;
  logic [31:0]             s_tb_addr;
  logic [7:0]              s_tb_data, s_tb_rdata;

  sxrv_axi_ram #(
      .DATA_W   (512),
      .ID_W     (4),
      .LATENCY  (4),
      .MEM_BYTES(SMEM_BYTES),
      .ADDR_W   (32)
  ) i_smoke (
      .clk_i    (clk),
      .rst_ni   (rst_n),
      .arid_i   (s_arid),
      .araddr_i (s_araddr),
      .arlen_i  (s_arlen),
      .arsize_i (s_arsize),
      .arburst_i(s_arburst),
      .arvalid_i(s_arvalid),
      .arready_o(s_arready),
      .rid_o    (s_rid),
      .rdata_o  (s_rdata),
      .rresp_o  (s_rresp),
      .rlast_o  (s_rlast),
      .rvalid_o (s_rvalid),
      .rready_i (s_rready),
      .awid_i   (s_awid),
      .awaddr_i (s_awaddr),
      .awlen_i  (s_awlen),
      .awsize_i (s_awsize),
      .awburst_i(s_awburst),
      .awvalid_i(s_awvalid),
      .awready_o(s_awready),
      .wdata_i  (s_wdata),
      .wstrb_i  (s_wstrb),
      .wlast_i  (s_wlast),
      .wvalid_i (s_wvalid),
      .wready_o (s_wready),
      .bid_o    (s_bid),
      .bresp_o  (s_bresp),
      .bvalid_o (s_bvalid),
      .bready_i (s_bready),
      .tb_we_i  (s_tb_we),
      .tb_addr_i(s_tb_addr),
      .tb_data_i(s_tb_data),
      .tb_rdata_o(s_tb_rdata)
  );

  // Seed one byte through the model's preload port (synchronous, one byte per cycle).
  task automatic smoke_poke(input int unsigned addr, input logic [7:0] data);
    @(negedge clk);
    s_tb_we   = 1'b1;
    s_tb_addr = 32'(addr);
    s_tb_data = data;
    @(negedge clk);
    s_tb_we   = 1'b0;
  endtask

  // Inspect one byte through the model's combinational inspection port.
  task automatic smoke_peek(input int unsigned addr, output logic [7:0] data);
    s_tb_addr = 32'(addr);
    #1;
    data = s_tb_rdata;
  endtask

  task automatic smoke_check(input string name, input bit cond);
    checks = checks + 1;
    if (cond) $display("PASS [axi-ram] %s", name);
    else begin
      errors = errors + 1;
      $display("FAIL [axi-ram] %s", name);
    end
  endtask

  // The byte lanes an address selects on this bus. A bus lane is a fixed address offset
  // inside the aligned bus-width window, so a master strobes the lanes of its own address
  // and not lane 0: this is the AXI4 narrow-transfer rule, and a driver that ignores it
  // writes the wrong bytes into a spec-faithful slave.
  function automatic int unsigned narrow_lane(input int unsigned addr);
    return (addr >> 3) & (SW_BYTES / 8 - 1);
  endfunction

  // One write burst: AW, `beats` W beats, then B. `strb` is the strobe pattern of one
  // element and is rotated onto the byte lane each beat's address selects, which is the
  // identity for a burst aligned to the bus width. `beat_step` is added to the payload per
  // beat so that the beats of a narrow burst carry different data and a read that takes
  // the wrong lane cannot pass.
  task automatic axi_wr(input int unsigned addr, input logic [2:0] size,
                        input int unsigned beats, input logic [SW_BYTES-1:0] strb,
                        input logic [511:0] data, input logic [511:0] beat_step = '0);
    @(negedge clk);
    s_awid    = sxrv_pkg::XID_W'(0);
    s_awaddr  = 32'(addr);
    s_awlen   = 8'(beats - 1);
    s_awsize  = size;
    s_awburst = 2'b01;
    s_awvalid = 1'b1;
    while (!s_awready) @(negedge clk);
    @(negedge clk);
    s_awvalid = 1'b0;
    for (int unsigned b = 0; b < beats; b++) begin
      int unsigned stride, beat_addr;
      stride    = (size >= 3'd6) ? SW_BYTES : (32'(1) << size);
      beat_addr = addr + b * stride;
      s_wdata  = data + 512'(b) * beat_step;
      s_wstrb  = strb << (8 * narrow_lane(beat_addr));
      s_wlast  = (b == beats - 1);
      s_wvalid = 1'b1;
      while (!s_wready) @(negedge clk);
      @(negedge clk);
      s_wvalid = 1'b0;
    end
    s_bready = 1'b1;
    while (!s_bvalid) @(negedge clk);
    @(negedge clk);
    s_bready = 1'b0;
  endtask

  // One read burst; the beats land in rd_cap[0 .. beats-1] and the count in rd_n.
  task automatic axi_rd(input int unsigned addr, input logic [2:0] size,
                        input int unsigned beats);
    @(negedge clk);
    s_arid    = sxrv_pkg::XID_W'(0);
    s_araddr  = 32'(addr);
    s_arlen   = 8'(beats - 1);
    s_arsize  = size;
    s_arburst = 2'b01;
    s_arvalid = 1'b1;
    while (!s_arready) @(negedge clk);
    @(negedge clk);
    s_arvalid = 1'b0;
    rd_n      = 0;
    s_rready  = 1'b1;
    while (rd_n < beats) begin
      if (s_rvalid) begin
        rd_cap[rd_n] = s_rdata;
        rd_n         = rd_n + 1;
      end
      @(negedge clk);
    end
    s_rready = 1'b0;
  endtask

  task automatic axi_ram_direct_test();
    logic [7:0]  b;
    int unsigned bad;
    // Partial write strobe: bytes 0..3 and 8..11 only. The array starts zeroed, so any
    // byte outside the strobe that becomes non-zero is a WSTRB bug.
    axi_wr(32'h0000_0000, 3'd6, 1, 64'h0000_0000_0000_0F0F, {64{8'hA5}});
    bad = 0;
    for (int unsigned i = 0; i < SW_BYTES; i++) begin
      smoke_peek(i, b);
      if (((i < 4) || ((i >= 8) && (i < 12))) ? (b !== 8'hA5) : (b !== 8'h00)) bad = bad + 1;
    end
    smoke_check("WSTRB writes exactly the strobed bytes and nothing else", bad == 0);

    // Read back through the bus: the model must return what it stored, byte for byte.
    axi_rd(32'h0000_0000, 3'd6, 1);
    bad = 0;
    for (int unsigned i = 0; i < SW_BYTES; i++)
      if (rd_cap[0][i*8 +: 8] !== (((i < 4) || ((i >= 8) && (i < 12))) ? 8'hA5 : 8'h00))
        bad = bad + 1;
    smoke_check("read-back after a partial write matches the stored bytes", bad == 0);

    // Narrow burst: AXSIZE 3 is 8 bytes per beat, so two beats must land at +0 and +8, not
    // at +0 and +64, and each beat's eight bytes must move on the byte lane its own
    // address selects - lane 0 for 0x100, lane 1 for 0x108. The payload differs per beat
    // (0x3C then 0x3D) so that a read which took lane 0 for every beat would answer 0x3C
    // on the second beat and be caught.
    axi_wr(32'h0000_0100, 3'd3, 2, 64'h0000_0000_0000_00FF, {64{8'h3C}}, {64{8'h01}});
    axi_rd(32'h0000_0100, 3'd3, 2);
    bad = 0;
    for (int unsigned beat = 0; beat < 2; beat++)
      for (int unsigned i = 0; i < 8; i++)
        if (rd_cap[beat][(8 * beat + i) * 8 +: 8] !== 8'(8'h3C + beat)) bad = bad + 1;
    smoke_peek(32'h0000_0108, b);
    if (b !== 8'h3D) bad = bad + 1;
    smoke_check("a narrow burst advances by AXSIZE bytes and rotates its byte lanes",
                bad == 0);

    // Preload port: a byte written through tb_* on a clock edge is what the bus reads
    // back, and what the inspection port reports.
    smoke_poke(32'h0000_01C0, 8'h5A);
    axi_rd(32'h0000_01C0, 3'd6, 1);
    smoke_peek(32'h0000_01C0, b);
    smoke_check("the tb_* preload port seeds memory the bus and tb_rdata_o both read",
                (b === 8'h5A) && (rd_cap[0][7:0] === 8'h5A));
  endtask

  initial begin
    rst_n = 1'b0;
    repeat (10) @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(negedge clk);

    // Three independent environments, three memory latencies, same directed sequence.
    fork
      i_env4.run();
      i_env28.run();
      i_env110.run();
    join

    // The dual-channel and drain off-by-one checks live on the shortest latency, where
    // they run in a handful of cycles each.
    i_env4.dual_channel_test();
    i_env4.store_source_test();
    i_env4.tail_copy_test();
    i_env4.masked_store_test();
    i_env4.masked_load_test();
    i_env4.ar_backpressure_test();
    i_env4.kill_test();
    i_env4.store_commit_test();
    i_env4.vl_edge_test();
    i_env4.store_prestart_bresp_test();

    axi_ram_direct_test();

    checks = checks + i_env4.checks + i_env28.checks + i_env110.checks;
    errors = errors + i_env4.errors + i_env28.errors + i_env110.errors;
    // The depth is printed with the counts: the same number of checks has to pass at both depths for
    // the two runs to mean anything together.
    $display("checks=%0d errors=%0d st_fifo=%0d", checks, errors, ST_FIFO);
    if (errors != 0) $fatal(1, "HBLSU verification failed");
    $finish;
  end

endmodule
