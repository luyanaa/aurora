// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Store-error and restart semantics for HBLSU against a multi-outstanding write slave.
//
// What the ordinary HBLSU bench cannot reach
// -------------------------------------------
// sxrv_axi_ram serves one write burst at a time, so its B response always arrives before the next
// AW can be issued and an error can never occur while later bursts are outstanding or already
// written. This bench puts sxrv_axi_ram_multi behind the unit:
//
//   * RAM: four lane bursts are accepted and their W beats written while every B is withheld, so
//     the B responses are outstanding together. A non-OKAY response on an intermediate burst
//     arrives while later bursts have already reached memory. Responses are also returned out of
//     order across the independent lane IDs. After the precise fault, a second store restarted at
//     the reported vstart is measured: it re-issues every burst from that element, including the
//     ones whose data already reached memory (idempotent RAM semantics). The transaction counts
//     before and after the restart are checked.
//
//   * Non-idempotent region: an HBLSU configured with NONIDEM_BASE/LIMIT covering the store range
//     serializes bursts that start in the region - one outstanding at a time and no next AW until
//     its B is accepted. The same middle-burst error therefore cannot be preceded by later bursts
//     reaching the device. A RAM store outside the region is checked to keep the multi-outstanding
//     path, so the attribute is a real distinction and not a unit-wide freeze. The slave counts
//     each device W beat; the total after the restart shows only the faulting burst is repeated
//     (the error response cannot be known before its W beats are sent), never the later bursts.
//
// Two environments share the clock and reset, and run one after the other from the top initial
// block. Check counts are summed into the one summary line run_sim.sh inspects.

module hblsu_restart_env #(
    parameter int unsigned ENV_ID       = 0,
    parameter logic [63:0] NON_IDEM_BASE = 64'h0,
    parameter logic [63:0] NON_IDEM_LIMIT = 64'h0,
    parameter logic [31:0] DEV_BASE      = 32'hFFFF_FFFF,
    parameter logic [31:0] DEV_LIMIT     = 32'h0000_0000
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
  localparam int unsigned EPB        = AXI_DATA_W / 64;
  localparam int unsigned BEATS      = ELEMS / EPB;
  localparam int unsigned LANE_BYTES = ELEMS * 8;
  localparam int unsigned REG_BYTES  = LANES * LANE_BYTES;
  localparam int unsigned VREG       = 1;
  localparam int unsigned DECOY      = VREGS - 1;
  localparam int unsigned BUDGET     = 10000;

  int unsigned checks;
  int unsigned errors;

  // ---------------------------------------------------------------------------
  // DUT and local register-file model
  // ---------------------------------------------------------------------------
  logic                 req_valid, req_ready;
  sxrv_pkg::disp_req_t  req;
  logic                 done_valid;
  sxrv_pkg::done_t      done;
  int unsigned          req_xid;
  sxrv_pkg::done_t      last_done;

  logic [LANES-1:0]                     fill_en, fill_ready;
  logic [LANES-1:0][$clog2(VREGS)-1:0]  fill_reg;
  logic [LANES-1:0][$clog2(ELEMS)-1:0]  fill_elem;

  // Declared with the port's own shape; see the HBLSU bench for the flat-vector hazard.
  logic [LANES-1:0][511:0]              fill_data;
  logic [LANES-1:0][63:0]               fill_be;
  logic [LANES-1:0]                     drain_en;
  logic [LANES-1:0][$clog2(VREGS)-1:0]  drain_reg;
  logic [LANES-1:0][$clog2(ELEMS)-1:0]  drain_elem;
  logic [LANES-1:0][511:0]              drain_data;
  logic [LANES-1:0]                     drain_valid;

  logic [AXI_ID_W-1:0]   arid, awid, rid, bid;
  logic [31:0]           araddr, awaddr;
  logic [7:0]            arlen, awlen;
  logic [2:0]            arsize, awsize;
  logic [1:0]            arburst, awburst, rresp, bresp;
  logic                  arvalid, arready, rvalid, rready, rlast;
  logic [AXI_DATA_W-1:0] rdata;
  logic                  awvalid, awready, wvalid, wready, wlast, bvalid, bready;
  logic [AXI_DATA_W-1:0] wdata;
  logic [AXI_DATA_W/8-1:0] wstrb;

  // Translation is off in this bench: the non-idempotent predicate is a unit-level attribute on
  // the untranslated address the datapath computes, which is what the test exercises.
  logic        xlk_valid, xlk_ready, xlk_is_store;
  logic [63:0] xlk_vaddr;
  logic [8:0]  xlk_asid;
  logic        xlk_rsp_valid, xlk_rsp_ack;
  logic [43:0] xlk_rsp_ppn;
  logic [1:0]  xlk_rsp_size;
  logic [3:0]  xlk_rsp_cause;

  wire st_commit_valid = i_dut.busy_q;
  wire [sxrv_pkg::IDX_W-1:0] st_commit_idx = sxrv_pkg::IDX_W'(i_dut.idx_q);
  wire [sxrv_pkg::XID_W-1:0] st_commit_xid = sxrv_pkg::XID_W'(i_dut.xid_q);

  sxrv_hblsu #(
      .LANES      (LANES),
      .ELEMS      (ELEMS),
      .VRF_REGS   (VREGS),
      .AXI_DATA_W (AXI_DATA_W),
      .AXI_ID_W   (AXI_ID_W),
      .OUTSTANDING(8),
      .ST_FIFO    (BEATS),
      .NONIDEM_BASE (NON_IDEM_BASE),
      .NONIDEM_LIMIT(NON_IDEM_LIMIT)
  ) i_dut (
      .clk_i          (clk_i),
      .rst_ni         (rst_ni),
      .flush_i        (1'b0),
      .st_commit_valid_i(st_commit_valid),
      .st_commit_idx_i(st_commit_idx),
      .st_commit_xid_i(st_commit_xid),
      .xlat_en_i      (1'b0),
      .xlat_asid_i    (9'd0),
      .xlk_valid_o    (xlk_valid),
      .xlk_ready_i    (1'b1),
      .xlk_vaddr_o    (xlk_vaddr),
      .xlk_asid_o     (xlk_asid),
      .xlk_is_store_o (xlk_is_store),
      .xlk_rsp_valid_i(1'b0),
      .xlk_rsp_ack_o  (xlk_rsp_ack),
      .xlk_rsp_ppn_i  ('0),
      .xlk_rsp_size_i ('0),
      .xlk_rsp_cause_i('0),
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
      .drain_win_ready_i({LANES{1'b1}}),
      .axi_arid_o     (arid),
      .axi_araddr_o   (araddr),
      .axi_arlen_o    (arlen),
      .axi_arsize_o   (arsize),
      .axi_arburst_o  (arburst),
      .axi_arvalid_o  (arvalid),
      .axi_arready_i  (1'b0),
      .axi_rid_i      ('0),
      .axi_rdata_i    ('0),
      .axi_rresp_i    (2'b00),
      .axi_rlast_i    (1'b0),
      .axi_rvalid_i   (1'b0),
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

  // The drain port is synchronous with one cycle of latency, matching sxrv_vrf's read port.
  logic [63:0] vrf_mem [LANES][VREGS][ELEMS];

  always_ff @(posedge clk_i) begin
    for (int unsigned l = 0; l < LANES; l++) begin
      for (int unsigned g = 0; g < 8; g++)
        drain_data[l][g*64 +: 64] <= (drain_en[l] && (((drain_elem[l] & ~5'd7) + g) < ELEMS))
                                     ? vrf_mem[l][drain_reg[l]][(drain_elem[l] & ~5'd7) + g] : '0;
      drain_valid[l] <= drain_en[l];
    end
  end

  assign fill_ready = '1;

  // ---------------------------------------------------------------------------
  // Multi-outstanding write slave
  // ---------------------------------------------------------------------------
  logic        b_hold, b_reverse, err_arm, stats_clr;
  logic [AXI_ID_W-1:0] err_id;
  logic [1:0]  err_code;
  logic [15:0] aw_count, w_count, b_count, dev_writes, max_pending, pending;
  logic [15:0] ooo_b_count, proto_err;
  logic        err_seen;
  logic        tb_we;
  logic [31:0] tb_addr;
  logic [7:0]  tb_data, tb_rdata;

  sxrv_axi_ram_multi #(
      .DATA_W    (AXI_DATA_W),
      .ID_W      (AXI_ID_W),
      .MEM_BYTES (65536),
      .DEV_BASE  (DEV_BASE),
      .DEV_LIMIT (DEV_LIMIT)
  ) i_slave (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .awid_i       (awid),
      .awaddr_i     (awaddr),
      .awlen_i      (awlen),
      .awsize_i     (awsize),
      .awburst_i    (awburst),
      .awvalid_i    (awvalid),
      .awready_o    (awready),
      .wdata_i      (wdata),
      .wstrb_i      (wstrb),
      .wlast_i      (wlast),
      .wvalid_i     (wvalid),
      .wready_o     (wready),
      .bid_o        (bid),
      .bresp_o      (bresp),
      .bvalid_o     (bvalid),
      .bready_i     (bready),
      .b_hold_i     (b_hold),
      .b_reverse_i  (b_reverse),
      .err_arm_i    (err_arm),
      .err_id_i     (err_id),
      .err_code_i   (err_code),
      .stats_clr_i  (stats_clr),
      .tb_we_i      (tb_we),
      .tb_addr_i    (tb_addr),
      .tb_data_i    (tb_data),
      .tb_rdata_o   (tb_rdata),
      .aw_count_o   (aw_count),
      .w_count_o    (w_count),
      .b_count_o    (b_count),
      .dev_writes_o (dev_writes),
      .max_pending_o(max_pending),
      .pending_o    (pending),
      .ooo_b_count_o(ooo_b_count),
      .proto_err_o  (proto_err),
      .err_seen_o   (err_seen)
  );

  // ---------------------------------------------------------------------------
  // Helpers
  // ---------------------------------------------------------------------------
  task automatic check(input string what, input bit ok);
    checks = checks + 1;
    if (ok) $display("PASS [env%0d] %s", ENV_ID, what);
    else begin
      errors = errors + 1;
      $display("FAIL [env%0d] %s", ENV_ID, what);
    end
  endtask

  task automatic mem_poke_port(input logic [63:0] addr, input logic [7:0] data);
    @(negedge clk_i);
    tb_we   = 1'b1;
    tb_addr = 32'(addr);
    tb_data = data;
    @(negedge clk_i);
    tb_we   = 1'b0;
  endtask

  task automatic mem_peek_port(input logic [63:0] addr, output logic [7:0] data);
    tb_addr = 32'(addr);
    #1;
    data = tb_rdata;
  endtask

  task automatic poison(input logic [63:0] addr, input int unsigned nbytes, input logic [7:0] b);
    for (int unsigned i = 0; i < nbytes; i++)
      mem_poke_port(addr + 64'(i), b);
  endtask

  task automatic slave_stats_clear();
    @(negedge clk_i);
    stats_clr = 1'b1;
    @(negedge clk_i);
    stats_clr = 1'b0;
  endtask

  task automatic fill_vreg(input int unsigned vreg, input logic [63:0] first,
                           input logic [63:0] step);
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++)
        vrf_mem[l][vreg][e] = first + 64'(l * ELEMS + e) * step;
  endtask

  // Elements [lo, hi) read back from the slave's byte port: element i must sit at base + 8*i.
  task automatic compare_mem_range(input logic [63:0] base, input logic [63:0] first,
                                   input logic [63:0] step, input int unsigned lo,
                                   input int unsigned hi, output int unsigned bad,
                                   output int unsigned checked);
    logic [63:0] exp;
    logic [7:0]  b;
    bad = 0;
    checked = 0;
    for (int unsigned i = lo; i < hi; i++) begin
      exp = first + 64'(i) * step;
      for (int unsigned k = 0; k < 8; k++) begin
        mem_peek_port(base + 64'(i * 8 + k), b);
        checked = checked + 1;
        if (b !== exp[k*8 +: 8]) begin
          bad = bad + 1;
          if (bad < 4)
            $display("FAIL [env%0d] mem[%h] byte %0d: got %02h expected %02h", ENV_ID,
                     int'(base) + i * 8 + k, k, b, exp[k*8 +: 8]);
        end
      end
    end
  endtask

  task automatic compare_const_range(input logic [63:0] base, input int unsigned lo_byte,
                                     input int unsigned hi_byte, input logic [7:0] val,
                                     output int unsigned bad, output int unsigned checked);
    logic [7:0] b;
    bad = 0;
    checked = 0;
    for (int unsigned i = lo_byte; i < hi_byte; i++) begin
      mem_peek_port(base + 64'(i), b);
      checked = checked + 1;
      if (b !== val) begin
        bad = bad + 1;
        if (bad < 4)
          $display("FAIL [env%0d] mem[%h]: got %02h expected constant %02h", ENV_ID,
                   int'(base) + i, b, val);
      end
    end
  endtask

  task automatic issue_store(input logic [63:0] base, input int unsigned idx,
                             input int unsigned vstart, output bit accepted);
    int unsigned n;
    @(negedge clk_i);
    req = '0;
    req.op    = sxrv_pkg::OP_VST;
    req.fu    = sxrv_pkg::FU_HBLSU;
    req.rs1   = base;
    req.idx   = sxrv_pkg::IDX_W'(idx);
    req.xid   = sxrv_pkg::XID_W'(req_xid);
    req.vl    = 64'(VL_ELEMS);
    req.vstart = 16'(vstart);
    req.uses_mask = 1'b0;
    req.pr_mask   = 8'(0);
    req.vtype = 64'h0000_0000_0000_00D8;                 // e64, LMUL 1, vta = 1, vma = 1
    req.instr = {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, 5'd0,
                 sxrv_pkg::WIDTH_64, 5'd0, sxrv_pkg::OPC_STORE_FP};
    req.pr_old_g.r[0]  = 8'(VREG);
    req.pr_old_g.r[1]  = 8'(0);
    req.pr_old_g.n     = 4'(1);
    req.pr_src1        = 8'(DECOY);
    req.pr_src2_g.r[0] = 8'(DECOY);
    req_valid = 1'b1;
    accepted = 1'b0;
    for (n = 0; n < BUDGET; n++) begin
      if (req_ready) begin
        accepted = 1'b1;
        break;
      end
      @(negedge clk_i);
    end
    if (!accepted) $display("FAIL [env%0d] store was never accepted", ENV_ID);
    @(negedge clk_i);                                   // handshake happened at the posedge between
    req_valid = 1'b0;
  endtask

  task automatic wait_completion(input int unsigned idx, input bit exp_fault, output bit ok);
    int unsigned n;
    ok = 1'b0;
    last_done = '0;
    for (n = 0; n < BUDGET; n++) begin
      if (done_valid) begin
        last_done = done;
        ok = (done.idx == sxrv_pkg::IDX_W'(idx))
             && (done.xid == sxrv_pkg::XID_W'(req_xid))
             && (done.fault == exp_fault);
        if (!ok)
          $display("FAIL [env%0d] completion: idx=%0d xid=%0d fault=%0b expected fault=%0b",
                   ENV_ID, done.idx, done.xid, done.fault, exp_fault);
        break;
      end
      @(negedge clk_i);
    end
    if (n == BUDGET) begin
      $display("FAIL [env%0d] no completion within budget", ENV_ID);
      $display("  STUCK busy=%0d st_active=%0d w_state=%0d bpend=%b pend=%0d",
               i_dut.busy_q, i_dut.st_active_q, i_dut.w_state, i_dut.st_b_pend, pending);
    end
    if (ok) req_xid = req_xid + 1;
  endtask

  task automatic wait_slave_counts(input int unsigned eaw, input int unsigned ew,
                                   input int unsigned eb, input int unsigned epend,
                                   output bit ok);
    ok = 1'b0;
    for (int unsigned n = 0; n < BUDGET; n++) begin
      if ((aw_count == 16'(eaw)) && (w_count == 16'(ew)) &&
          (b_count == 16'(eb)) && (pending == 16'(epend))) begin
        ok = 1'b1;
        break;
      end
      @(negedge clk_i);
    end
  endtask

  // ---------------------------------------------------------------------------
  // RAM sequence: idempotent memory, multiple outstanding, out-of-order B, restart
  // ---------------------------------------------------------------------------
  task automatic run_ram_seq();
    bit acc, fin, cond;
    int unsigned bad, checked;
    logic [15:0] aw0, w0, b0;
    localparam logic [63:0] RB  = 64'h0000_0000_0000_2000;
    localparam logic [63:0] OB  = 64'h0000_0000_0000_3000;
    localparam logic [63:0] F1  = 64'h0000_0000_0002_0000;
    localparam logic [63:0] S1  = 64'd7;
    localparam logic [63:0] F2  = 64'h0000_0000_0003_0000;
    localparam logic [63:0] S2  = 64'd11;

    // ---- A: FIFO B responses, SLVERR on the middle burst (lane 1).
    poison(RB, REG_BYTES, 8'hEE);
    fill_vreg(VREG, F1, S1);
    b_hold = 1'b1; b_reverse = 1'b0; err_arm = 1'b0;
    err_id = '0; err_code = 2'b00; stats_clr = 1'b0; tb_we = 1'b0;
    slave_stats_clear();
    issue_store(RB, 1, 0, acc);
    check("RAM: store accepted", acc);
    wait_slave_counts(4, 16, 0, 4, cond);
    check("RAM: four write bursts outstanding while every B is withheld",
          cond && (max_pending == 16'd4) && !i_dut.nonidem_out_q);
    check("RAM: W data of all four bursts is written before any B returns",
          (aw_count == 16'd4) && (w_count == 16'd16));
    compare_mem_range(RB, F1, S1, 0, VL_ELEMS, bad, checked);
    check("RAM: memory holds all four bursts' data before responses are released",
          (bad == 0) && (checked == REG_BYTES));
    @(negedge clk_i);
    err_id = AXI_ID_W'(1);
    err_code = 2'b10;
    err_arm = 1'b1;
    b_hold = 1'b0;
    wait_completion(1, 1'b1, fin);
    check("RAM: FIFO SLVERR on lane 1 completes with a fault", fin && (last_done.fault == 1'b1));
    check("RAM: precise store access fault cause 7", last_done.cause == 4'd7);
    check("RAM: tval names the faulting lane 1 burst", last_done.tval == (RB + 64'(LANE_BYTES)));
    check("RAM: vstart names lane 1's first element",
          last_done.vstart == 16'(LANE_BYTES / 8));
    check("RAM: tval and vstart agree", last_done.tval == (RB + 8 * 64'(last_done.vstart)));
    check("RAM: all four B responses drained, counts 4 AW / 16 W / 4 B",
          (b_count == 16'd4) && (pending == 16'd0) && (aw_count == 16'd4) &&
          (w_count == 16'd16) && (max_pending == 16'd4));
    check("RAM: error injection fired and FIFO order has no overtaken response",
          err_seen && (ooo_b_count == 16'd0));
    $display("MEAS [env%0d] ram-first aw=%0d w=%0d b=%0d dev=%0d max_pending=%0d vstart=%0d",
             ENV_ID, aw_count, w_count, b_count, dev_writes, max_pending, last_done.vstart);
    err_arm = 1'b0;

    // Restart from the reported vstart: lane 0 is below the prestart boundary and is left
    // untouched, while lanes 1..3 are re-issued - including lanes 2 and 3 whose data already
    // reached RAM on the first attempt.
    poison(RB, REG_BYTES, 8'hEE);
    slave_stats_clear();
    issue_store(RB, 2, int'(last_done.vstart), acc);
    check("RAM: restarted store accepted", acc);
    wait_completion(2, 1'b0, fin);
    check("RAM: restarted store completes without fault", fin && !last_done.fault);
    check("RAM: restart from vstart=32 re-issues exactly 3 bursts / 12 beats / 3 B",
          (aw_count == 16'd3) && (w_count == 16'd12) && (b_count == 16'd3));
    compare_const_range(RB, 0, LANE_BYTES, 8'hEE, bad, checked);
    check("RAM: restart leaves lane 0 below vstart untouched", bad == 0);
    compare_mem_range(RB, F1, S1, ELEMS, VL_ELEMS, bad, checked);
    check("RAM: restart rewrites lanes 1..3 byte-exact",
          (bad == 0) && (checked == (REG_BYTES - LANE_BYTES)));
    $display("MEAS [env%0d] ram-restart aw=%0d w=%0d b=%0d dev=%0d max_pending=%0d",
             ENV_ID, aw_count, w_count, b_count, dev_writes, max_pending);

    // ---- B: reverse-order BRESP, DECERR on the middle burst (lane 2).
    poison(OB, REG_BYTES, 8'hEE);
    fill_vreg(VREG, F2, S2);
    b_hold = 1'b1; b_reverse = 1'b1; err_arm = 1'b0;
    err_id = '0; err_code = 2'b00;
    slave_stats_clear();
    issue_store(OB, 3, 0, acc);
    check("RAM: out-of-order store accepted", acc);
    wait_slave_counts(4, 16, 0, 4, cond);
    check("RAM: four bursts outstanding before the reverse-order responses",
          cond && (max_pending == 16'd4));
    compare_mem_range(OB, F2, S2, 0, VL_ELEMS, bad, checked);
    check("RAM: out-of-order case wrote all four bursts before any B", bad == 0);
    @(negedge clk_i);
    err_id = AXI_ID_W'(2);
    err_code = 2'b11;
    err_arm = 1'b1;
    b_hold = 1'b0;
    wait_completion(3, 1'b1, fin);
    check("RAM: reverse-order DECERR completes with cause 7",
          fin && (last_done.fault == 1'b1) && (last_done.cause == 4'd7));
    check("RAM: out-of-order fault names lane 2 in tval and vstart",
          (last_done.tval == (OB + 64'(2 * LANE_BYTES))) &&
          (last_done.vstart == 16'(2 * LANE_BYTES / 8)));
    check("RAM: reverse-order responses were actually returned out of order",
          (ooo_b_count >= 16'd2) && (b_count == 16'd4));
    check("RAM: all bursts quiesced after the reverse-order error",
          (pending == 16'd0) && (aw_count == 16'd4) && (w_count == 16'd16));
    $display("MEAS [env%0d] ram-ooo aw=%0d w=%0d b=%0d ooo=%0d max_pending=%0d vstart=%0d",
             ENV_ID, aw_count, w_count, b_count, ooo_b_count, max_pending, last_done.vstart);
    err_arm = 1'b0;

    poison(OB, REG_BYTES, 8'hEE);
    b_reverse = 1'b0;
    slave_stats_clear();
    issue_store(OB, 4, int'(last_done.vstart), acc);
    wait_completion(4, 1'b0, fin);
    check("RAM: restart after out-of-order error completes without fault", fin && acc);
    check("RAM: restart from vstart=64 re-issues exactly 2 bursts / 8 beats / 2 B",
          (aw_count == 16'd2) && (w_count == 16'd8) && (b_count == 16'd2));
    compare_const_range(OB, 0, 2 * LANE_BYTES, 8'hEE, bad, checked);
    check("RAM: restart leaves lanes 0..1 untouched", bad == 0);
    compare_mem_range(OB, F2, S2, 2 * ELEMS, VL_ELEMS, bad, checked);
    check("RAM: restart rewrites lanes 2..3 byte-exact", bad == 0);
    check("slave saw no protocol error across the RAM sequence", proto_err == 16'd0);
  endtask

  // ---------------------------------------------------------------------------
  // Non-idempotent sequence: attribute distinction and serialized bursts
  // ---------------------------------------------------------------------------
  task automatic run_dev_seq();
    bit acc, fin, cond;
    int unsigned bad, checked;
    logic [15:0] dev_first;
    localparam logic [63:0] RB = 64'h0000_0000_0000_2000;
    localparam logic [63:0] DB = 64'h0000_0000_0000_8000;
    localparam logic [63:0] F1 = 64'h0000_0000_0004_0000;
    localparam logic [63:0] S1 = 64'd13;

    // ---- A: the same unit's RAM range (outside the device window) is not serialized.
    poison(RB, REG_BYTES, 8'hEE);
    fill_vreg(VREG, F1, S1);
    b_hold = 1'b1; b_reverse = 1'b1; err_arm = 1'b0;
    err_id = '0; err_code = 2'b00; stats_clr = 1'b0; tb_we = 1'b0;
    slave_stats_clear();
    issue_store(RB, 1, 0, acc);
    check("non-idem unit: RAM store accepted", acc);
    wait_slave_counts(4, 16, 0, 4, cond);
    check("non-idem unit: RAM outside the region keeps multiple outstanding bursts",
          cond && (max_pending == 16'd4) && !i_dut.nonidem_out_q && (dev_writes == 16'd0));
    @(negedge clk_i);
    b_hold = 1'b0;
    wait_completion(1, 1'b0, fin);
    check("non-idem unit: RAM store completes without fault, 4 AW / 16 W / 4 B",
          fin && !last_done.fault && (aw_count == 16'd4) && (w_count == 16'd16) &&
          (b_count == 16'd4));
    compare_mem_range(RB, F1, S1, 0, VL_ELEMS, bad, checked);
    check("non-idem unit: RAM store data byte-exact", bad == 0);
    $display("MEAS [env%0d] dev-ram aw=%0d w=%0d b=%0d dev=%0d max_pending=%0d",
             ENV_ID, aw_count, w_count, b_count, dev_writes, max_pending);

    // ---- B: device region. Non-idempotent bursts are serialized: one outstanding burst,
    // no next AW until its B is accepted. SLVERR on lane 1's burst then leaves lanes 2..3
    // never issued, so the restart cannot repeat later device writes.
    poison(DB, REG_BYTES, 8'hEE);
    b_hold = 1'b1; b_reverse = 1'b0; err_arm = 1'b0;
    err_id = '0; err_code = 2'b00;
    slave_stats_clear();
    issue_store(DB, 2, 0, acc);
    check("non-idem unit: device store accepted", acc);
    wait_slave_counts(1, 4, 0, 1, cond);
    check("non-idem unit: only the first device burst is issued while its B is withheld",
          cond && i_dut.nonidem_out_q && (max_pending == 16'd1));
    repeat (30) @(negedge clk_i);
    check("non-idem unit: no second AW while the first device B is pending",
          (aw_count == 16'd1) && (w_count == 16'd4) && (pending == 16'd1) &&
          (max_pending == 16'd1) && (dev_writes == 16'd4));
    @(negedge clk_i);
    err_id = AXI_ID_W'(1);
    err_code = 2'b10;
    err_arm = 1'b1;
    b_hold = 1'b0;
    wait_completion(2, 1'b1, fin);
    check("non-idem unit: middle SLVERR completes with cause 7",
          fin && (last_done.fault == 1'b1) && (last_done.cause == 4'd7));
    check("non-idem unit: fault names lane 1 in tval and vstart",
          (last_done.tval == (DB + 64'(LANE_BYTES))) &&
          (last_done.vstart == 16'(LANE_BYTES / 8)));
    check("non-idem unit: error stopped after lane 1, lanes 2..3 never issued",
          (aw_count == 16'd2) && (w_count == 16'd8) && (b_count == 16'd2) &&
          (pending == 16'd0) && (max_pending == 16'd1) && err_seen);
    check("non-idem unit: two device bursts wrote 8 beats before the error",
          dev_writes == 16'd8);
    compare_mem_range(DB, F1, S1, 0, 2 * ELEMS, bad, checked);
    check("non-idem unit: lane 0 and lane 1 data reached memory", bad == 0);
    compare_const_range(DB, 2 * LANE_BYTES, REG_BYTES, 8'hEE, bad, checked);
    check("non-idem unit: lanes 2 and 3 were not written before the error", bad == 0);
    dev_first = dev_writes;
    $display("MEAS [env%0d] dev-first aw=%0d w=%0d b=%0d dev=%0d max_pending=%0d vstart=%0d",
             ENV_ID, aw_count, w_count, b_count, dev_writes, max_pending, last_done.vstart);
    err_arm = 1'b0;

    // Restart from lane 1's first element. Every remaining burst is serialized in turn.
    poison(DB, REG_BYTES, 8'hEE);
    slave_stats_clear();
    issue_store(DB, 3, int'(last_done.vstart), acc);
    wait_completion(3, 1'b0, fin);
    check("non-idem unit: restart completes without fault", fin && acc && !last_done.fault);
    check("non-idem unit: restart sends 3 serialized bursts / 12 beats / 3 B (max pending 1)",
          (aw_count == 16'd3) && (w_count == 16'd12) && (b_count == 16'd3) &&
          (max_pending == 16'd1));
    compare_const_range(DB, 0, LANE_BYTES, 8'hEE, bad, checked);
    check("non-idem unit: restart leaves lane 0 below vstart untouched", bad == 0);
    compare_mem_range(DB, F1, S1, ELEMS, VL_ELEMS, bad, checked);
    check("non-idem unit: restart writes lanes 1..3 byte-exact", bad == 0);
    check("non-idem unit: device side effects total 20 = 16 unique + 4 retried faulting burst",
          (dev_writes == 16'd12) && ((dev_first + dev_writes) == 16'd20));
    $display("MEAS [env%0d] dev-restart aw=%0d w=%0d b=%0d dev=%0d max_pending=%0d total_dev=%0d",
             ENV_ID, aw_count, w_count, b_count, dev_writes, max_pending,
             dev_first + dev_writes);
    check("slave saw no protocol error across the non-idempotent sequence",
          proto_err == 16'd0);
  endtask

  initial begin
    checks = 0;
    errors = 0;
    req_valid = 1'b0;
    req = '0;
    req_xid = 0;
    last_done = '0;
    b_hold = 1'b0;
    b_reverse = 1'b0;
    err_arm = 1'b0;
    err_id = '0;
    err_code = 2'b00;
    stats_clr = 1'b0;
    tb_we = 1'b0;
    tb_addr = '0;
    tb_data = '0;
  end

endmodule

module tb_sxrv_hblsu_restart;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  // Environment 0: RAM only, NONIDEM disabled.
  hblsu_restart_env #(
      .ENV_ID(0),
      .NON_IDEM_BASE (64'h0),
      .NON_IDEM_LIMIT(64'h0),
      .DEV_BASE      (32'hFFFF_FFFF),
      .DEV_LIMIT     (32'h0000_0000)
  ) i_ram (.clk_i(clk), .rst_ni(rst_n));

  // Environment 1: device window 0x8000..0x8400 declared both to the unit and to the slave.
  hblsu_restart_env #(
      .ENV_ID(1),
      .NON_IDEM_BASE (64'h0000_0000_0000_8000),
      .NON_IDEM_LIMIT(64'h0000_0000_0000_8400),
      .DEV_BASE      (32'h0000_8000),
      .DEV_LIMIT     (32'h0000_8400)
  ) i_dev (.clk_i(clk), .rst_ni(rst_n));

  initial begin
    repeat (4) @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(negedge clk);
    i_ram.run_ram_seq();
    i_dev.run_dev_seq();
    $display("tb_sxrv_hblsu_restart: checks=%0d errors=%0d",
             i_ram.checks + i_dev.checks, i_ram.errors + i_dev.errors);
    $finish;
  end

endmodule
