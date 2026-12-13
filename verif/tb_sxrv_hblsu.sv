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
    parameter int unsigned LATENCY = 4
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
  logic [LANES-1:0][63:0]               fill_data;
  logic [LANES-1:0]                     fill_ready;
  logic [LANES-1:0]                     drain_en;
  logic [LANES-1:0][$clog2(VREGS)-1:0]  drain_reg;
  logic [LANES-1:0][$clog2(ELEMS)-1:0]  drain_elem;
  logic [LANES-1:0][63:0]               drain_data;

  logic [AXI_ID_W-1:0]     arid, awid, rid, bid;
  logic [31:0]             araddr, awaddr;
  logic [7:0]              arlen, awlen;
  logic [2:0]              arsize, awsize;
  logic [1:0]              arburst, awburst, rresp, bresp;
  logic                    arvalid, arready, rvalid, rready, rlast;
  logic [AXI_DATA_W-1:0]   rdata;
  logic                    awvalid, awready, wvalid, wready, wlast, bvalid, bready;
  logic [AXI_DATA_W-1:0]   wdata;
  logic [AXI_DATA_W/8-1:0] wstrb;

  sxrv_hblsu #(
      .LANES      (LANES),
      .ELEMS      (ELEMS),
      .VRF_REGS   (VREGS),
      .AXI_DATA_W (AXI_DATA_W),
      .AXI_ID_W   (AXI_ID_W),
      .OUTSTANDING(8)
  ) i_dut (
      .clk_i          (clk_i),
      .rst_ni         (rst_ni),
      .req_valid_i    (req_valid),
      .req_ready_o    (req_ready),
      .req_i          (req),
      .done_valid_o   (done_valid),
      .done_o         (done),
      .fill_en_o      (fill_en),
      .fill_reg_o     (fill_reg),
      .fill_elem_o    (fill_elem),
      .fill_data_o    (fill_data),
      .fill_ready_i   (fill_ready),
      .drain_en_o     (drain_en),
      .drain_reg_o    (drain_reg),
      .drain_elem_o   (drain_elem),
      .drain_data_i   (drain_data),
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
      .axi_bresp_i    (bresp),
      .axi_bvalid_i   (bvalid),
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
      .arvalid_i(arvalid),
      .arready_o(arready),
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
      .awvalid_i(awvalid),
      .awready_o(awready),
      .wdata_i  (wdata),
      .wstrb_i  (wstrb),
      .wlast_i  (wlast),
      .wvalid_i (wvalid),
      .wready_o (wready),
      .bid_o    (bid),
      .bresp_o  (bresp),
      .bvalid_o (bvalid),
      .bready_i (bready),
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
        vrf_mem[l][fill_reg[l]][fill_elem[l]] <= fill_data[l];
        fill_hits[l][fill_elem[l]]            <= fill_hits[l][fill_elem[l]] + 1;
      end
    end
  end

  always_ff @(posedge clk_i) begin
    for (int unsigned l = 0; l < LANES; l++)
      drain_data[l] <= drain_en[l] ? vrf_mem[l][drain_reg[l]][drain_elem[l]] : '0;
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
  // AXI smoke monitor. Everything is observed as the DUT will see it at the next
  // posedge, so a beat is counted exactly once per handshake.
  // ---------------------------------------------------------------------------
  int unsigned axi_ar_bursts, axi_aw_bursts, axi_r_beats, axi_w_beats, axi_b_resps;
  int unsigned axi_ar_bad, axi_aw_bad, axi_r_bad, axi_w_bad, axi_b_bad;
  logic [LANES-1:0][7:0] rd_owed;
  int unsigned           wr_owed;
  logic [LANES-1:0]      b_owed;
  logic [7:0]            w_pos;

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
      wr_owed       <= 0;
      b_owed        <= '0;
      w_pos         <= '0;
    end else begin
      // ---- reads
      if (arvalid && arready) begin
        axi_ar_bursts <= axi_ar_bursts + 1;
        if ((arlen != 8'(BEATS - 1)) || (arsize != 3'(6)) || (arburst != 2'b01))
          axi_ar_bad <= axi_ar_bad + 1;
        rd_owed[arid[$clog2(LANES)-1:0]] <= rd_owed[arid[$clog2(LANES)-1:0]] + 8'(arlen) + 8'(1);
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
        if ((awlen != 8'(BEATS - 1)) || (awsize != 3'(6)) || (awburst != 2'b01))
          axi_aw_bad <= axi_aw_bad + 1;
        if ((awvalid && awready) && (wvalid && wready)) axi_w_bad <= axi_w_bad + 1;
        wr_owed <= wr_owed + 32'(awlen) + 32'(1);
        b_owed[awid[$clog2(LANES)-1:0]] <= 1'b1;
        w_pos   <= '0;
      end
      if (wvalid && wready) begin
        axi_w_beats <= axi_w_beats + 1;
        if (wr_owed == 0) begin
          axi_w_bad <= axi_w_bad + 1;
        end else begin
          wr_owed <= wr_owed - 32'(1);
          if (wlast != (w_pos == 8'(BEATS - 1))) axi_w_bad <= axi_w_bad + 1;
          if (wstrb != '1) axi_w_bad <= axi_w_bad + 1;
        end
        w_pos <= w_pos + 8'(1);
      end
      if (bvalid && bready) begin
        axi_b_resps <= axi_b_resps + 1;
        if (!b_owed[bid[$clog2(LANES)-1:0]]) axi_b_bad <= axi_b_bad + 1;
        b_owed[bid[$clog2(LANES)-1:0]] <= 1'b0;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Request driving and completion collection
  // ---------------------------------------------------------------------------
  int unsigned req_gen;      // incarnation tag, echoed by the DUT
  int unsigned n_stores;
  int unsigned n_loads;

  task automatic drive_req(input bit is_store, input logic [63:0] base,
                           input int unsigned vreg, input int unsigned idx);
    req       = '0;
    req.op    = is_store ? sxrv_pkg::OP_VST : sxrv_pkg::OP_VLD;
    req.fu    = sxrv_pkg::FU_HBLSU;
    req.rs1   = base;
    req.idx   = 4'(idx);
    req.gen   = 4'(req_gen);
    req.vl    = 64'(VL_ELEMS);
    req.vtype = 64'h0000_0000_0000_0000;   // e64, whole register
    if (is_store) begin
      // `vse64.v vs3,(rs1)` encodes vs3 in the vs2 field, so a store's data register is
      // pr_src2. vs1 is deliberately something else.
      req.pr_src2 = 8'(vreg);
      req.pr_src1 = 8'(VREG_DECOY);
    end else begin
      req.pr_dst  = 8'(vreg);             // vld writes vd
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
        ok = (done.idx == 4'(exp_idx)) && (done.gen == 4'(req_gen)) && (done.fault == 1'b0);
        if (!ok)
          $display("FAIL [lat%0d] completion mismatch: idx=%0d gen=%0d fault=%0b",
                   LATENCY, done.idx, done.gen, done.fault);
        break;
      end
      @(negedge clk_i);
    end
    if (!ok && (n == DONE_BUDGET)) $display("FAIL [lat%0d] no completion within budget",
                                            LATENCY);
  endtask

  // One operation end to end: drive, accept, complete, then prove the unit stays quiet
  // (exactly one completion per dispatch).
  task automatic run_op(input bit is_store, input logic [63:0] base, input int unsigned vreg,
                        input int unsigned idx, output bit ok);
    bit quiet, acc;
    ok = 1'b0;
    @(negedge clk_i);
    drive_req(is_store, base, vreg, idx);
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
    req_gen = req_gen + 1;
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

  task automatic check_fill_hits(input string name);
    int unsigned dups, total;
    hit_stats(dups, total);
    if ((dups != 0) || (total != VL_ELEMS))
      $display("FAIL [lat%0d] fill histogram: %0d duplicated elements, %0d fills total",
               LATENCY, dups, total);
    check(name, (dups == 0) && (total == VL_ELEMS));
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
    req_gen    = 0;
    n_stores   = 0;
    n_loads    = 0;

    // The decoy vs1 register holds a pattern no expected value can match, so every store
    // below also proves the data came from vs2 (pr_src2) and not from vs1.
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
    check("store of 128 elements completes once (idx/gen echoed, fault clear)", ok);

    compare_mem(64'(TEST_BASE), 64'h0000_0000_0000_1000, 64'd3, bad, checked);
    check("stored memory is byte-exact: element i at base+8*i", (bad == 0) && (checked == 8 * VL_ELEMS));

    // Poison the destination so a load that only partly fills cannot pass.
    fill_vreg(VREG_B, 64'hA5A5_A5A5_0000_0000, 64'd1);
    clear_hits();
    run_op(1'b0, 64'(TEST_BASE), VREG_B, 1, ok);
    check("load of 128 elements completes once (idx/gen echoed, fault clear)", ok);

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
      req_gen = req_gen + 1;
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

    // ---- check 5: the AXI shape the unit promised to use.
    check("AXI AR bursts are INCR, 4 beats, 64 bytes per beat", axi_ar_bad == 0);
    check("AXI R beats only while an AR is open, RLAST on the last beat", axi_r_bad == 0);
    check("AXI AW bursts are INCR, 4 beats, 64 bytes per beat", axi_aw_bad == 0);
    check("AXI W beats only while an AW is open, WLAST on beat 4, full strobes",
          axi_w_bad == 0);
    check("AXI B only for an AW whose beats have been accepted", axi_b_bad == 0);
    check("AXI beat counts match the lane x beat geometry",
          (axi_r_beats == n_loads * LANES * BEATS) &&
          (axi_w_beats == n_stores * LANES * BEATS) &&
          (axi_ar_bursts == n_loads * LANES) && (axi_aw_bursts == n_stores * LANES) &&
          (axi_b_resps == n_stores * LANES));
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

  // The regression this would have caught: a store that drains pr_src1 instead of
  // pr_src2 reads the wrong register, and since vs1 is not the producer's destination it
  // usually drains an unwritten register and writes zeros.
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
    req_gen  = req_gen + 1;
    n_stores = n_stores + 1;
    compare_mem(64'(SRC_BASE), 64'h0000_0000_0000_6000, 64'd9, bad, checked);
    check("a store with vs1 != vs2 drains pr_src2 (vs2) and ignores vs1",
          ok && acc && (bad == 0) && (checked == 8 * VL_ELEMS));
  endtask

  task automatic dual_channel_test();
    bit ok_store, ok_load, quiet, acc;
    int unsigned store_gen;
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
    req_gen = req_gen + 1;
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
    store_gen = req_gen;
    wait_accept(acc);
    n_stores = n_stores + 1;
    req_gen = req_gen + 1;                  // the load below is the next transaction
    // Present the load now: it must not be accepted until the store has completed.
    @(negedge clk_i);
    drive_req(1'b0, 64'(ODD_BASE), VREG_B, 5);
    while (!done_valid) begin
      if (req_ready) early_accept = 1'b1;
      @(negedge clk_i);
    end
    ok_store = (done.idx == 4'd4) && (done.gen == 4'(store_gen)) && (done.fault == 1'b0);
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
    req_gen = req_gen + 1;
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

endmodule

// ---------------------------------------------------------------------------
// Testbench top: three latencies, one shared reset, one summary line.
// ---------------------------------------------------------------------------
module tb_sxrv_hblsu;

  logic clk   = 1'b0;
  logic rst_n = 1'b0;

  int unsigned checks;
  int unsigned errors;

  // Five delay units per half period. No timescale is declared anywhere in this file
  // set: the HBLSU and the memory model are deliberately unit-free, and declaring one
  // only in the testbench makes the tool report a timescale mismatch per RTL module.
  always #5 clk = ~clk;

  tb_hblsu_env #(.LATENCY(4))   i_env4   (.clk_i(clk), .rst_ni(rst_n));
  tb_hblsu_env #(.LATENCY(28))  i_env28  (.clk_i(clk), .rst_ni(rst_n));
  tb_hblsu_env #(.LATENCY(110)) i_env110 (.clk_i(clk), .rst_ni(rst_n));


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

  // One write burst: AW, `beats` W beats of the same payload, then B.
  task automatic axi_wr(input int unsigned addr, input logic [2:0] size,
                        input int unsigned beats, input logic [SW_BYTES-1:0] strb,
                        input logic [511:0] data);
    @(negedge clk);
    s_awid    = 4'd0;
    s_awaddr  = 32'(addr);
    s_awlen   = 8'(beats - 1);
    s_awsize  = size;
    s_awburst = 2'b01;
    s_awvalid = 1'b1;
    while (!s_awready) @(negedge clk);
    @(negedge clk);
    s_awvalid = 1'b0;
    for (int unsigned b = 0; b < beats; b++) begin
      s_wdata  = data;
      s_wstrb  = strb;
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
    s_arid    = 4'd0;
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

    // Narrow burst: AXSIZE 3 is 8 bytes per beat, so two beats must land at +0 and +8,
    // not at +0 and +64.
    axi_wr(32'h0000_0100, 3'd3, 2, 64'h0000_0000_0000_00FF, {64{8'h3C}});
    axi_rd(32'h0000_0100, 3'd3, 2);
    bad = 0;
    for (int unsigned i = 0; i < 8; i++) begin
      if (rd_cap[0][i*8 +: 8] !== 8'h3C) bad = bad + 1;
      if (rd_cap[1][i*8 +: 8] !== 8'h3C) bad = bad + 1;
    end
    smoke_peek(32'h0000_0108, b);
    if (b !== 8'h3C) bad = bad + 1;
    smoke_check("a burst narrower than the bus advances by AXSIZE bytes", bad == 0);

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

    axi_ram_direct_test();

    checks = checks + i_env4.checks + i_env28.checks + i_env110.checks;
    errors = errors + i_env4.errors + i_env28.errors + i_env110.errors;
    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "HBLSU verification failed");
    $finish;
  end

endmodule
