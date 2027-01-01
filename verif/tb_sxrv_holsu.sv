// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Directed, self-checking testbench for the Phase 2 HOLSU, its L1 vTLB and its AXI4 path.
//
// Build and run from the repository root, with the tool in $VERILATOR:
//   $VERILATOR --binary --timing --assert -j 0 -Wno-fatal +incdir+rtl/sxrv
//     --top-module tb_sxrv_holsu --Mdir build/obj_holsu -o sim_holsu
//     rtl/sxrv/sxrv_pkg.sv rtl/sxrv/sxrv_holsu.sv rtl/sxrv/sxrv_axi_ram.sv
//     verif/tb_sxrv_holsu.sv
//   ./build/obj_holsu/sim_holsu
// The tool name is never the first word of a comment line here: it is read as a
// meta-comment and turns the next token into a syntax error.
//
// Three environments run three different parameterisations, because the three claims the
// unit makes are independent and want different models behind them:
//
//   env0  BYPASS, 4-cycle memory   gather and scatter byte-exact against sxrv_axi_ram,
//                                  scattered addresses, back-pressure, flush, AXI shape,
//                                  the eight byte lanes of the bus in both directions
//   env1  vTLB, 28-cycle memory,   the merge (one walk for a page, not one per element or
//         a 12-cycle walker        per lane), the hit path, a walker fault, a stalled
//                                  walker and the flush of the translations
//   env2  vTLB, read-only perms    the perms field of a vTLB entry, which is real logic
//                                  only if something can deny an access
//
// The page-table walker is a model, not a page walker: it accepts requests with a small
// queue (so a second request would be *accepted*, which is what makes the merge count a
// real check), answers each with a fixed latency, and looks the answer up in a 16-entry
// table the test fills. Nothing here knows about Sv39 PTEs, because the unit does not.
//
// The lane register file is modelled locally (a plain four-lane array) rather than by
// instantiating sxrv_vrf: this test is about HOLSU's use of the fill and drain ports, and
// the drain port is a synchronous read with one cycle of latency, which the model
// reproduces exactly. Everything is driven and sampled at negedges, so no test action
// races the clock.

// ---------------------------------------------------------------------------
// Random back-pressure on the read data channel. The valve holds no data: an AXI slave
// must keep RDATA stable while RREADY is low, so declining to present a beat is enough to
// delay it, and once the valve has raised RVALID it keeps it raised until RREADY - the
// AXI4 handshake rule that a naively gated RVALID breaks. With en_i low it is a wire.
// ---------------------------------------------------------------------------
module tb_holsu_r_stall #(
    parameter int unsigned DATA_W = 512
) (
    input  logic              clk_i,
    input  logic              rst_ni,
    input  logic              en_i,
    // slave side: the beat arrives here and stays until it is taken
    input  logic [DATA_W-1:0] s_rdata_i,
    input  logic              s_rvalid_i,
    output logic              s_rready_o,
    // master side: what the unit under test sees
    output logic [DATA_W-1:0] m_rdata_o,
    output logic              m_rvalid_o,
    input  logic              m_rready_i
);

  // A closed gate withholds the next beat for HOLD_W cycles, drawn fresh after each beat
  // that gets through. Deciding per cycle instead would never withhold anything: the model
  // spends several cycles per beat, so a per-cycle coin toss reopens the gate long before
  // the next beat arrives, and the back-pressure test would pass by testing nothing.
  localparam int unsigned HOLD_W = 4;              // holds of 1 .. 2**HOLD_W - 1 cycles
  logic [HOLD_W-1:0]     hold_q;                   // cycles the gate stays shut
  logic                  gate_open;

  assign gate_open  = (hold_q == '0);
  assign m_rdata_o  = s_rdata_i;
  assign m_rvalid_o = s_rvalid_i && (!en_i || gate_open);
  assign s_rready_o = m_rready_i && (!en_i || gate_open);

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) hold_q <= '0;
    else if (!en_i) hold_q <= '0;
    else if (m_rvalid_o && m_rready_i) hold_q <= HOLD_W'($urandom_range(1, 15));
    else if (hold_q != '0) hold_q <= hold_q - HOLD_W'(1);
  end

endmodule

// ---------------------------------------------------------------------------
// One HOLSU + memory model + lane VRF + page-table walker model.
// ---------------------------------------------------------------------------
module tb_holsu_env #(
    parameter int unsigned ENV_ID     = 0,
    parameter bit          BYPASS     = 1'b1,
    parameter int unsigned LATENCY    = 4,
    parameter int unsigned WALK_LAT   = 12,
    parameter logic [2:0]  WALK_PERMS = 3'b011,
    parameter int unsigned MEM_BYTES  = 262144
) (
    input logic clk_i,
    input logic rst_ni
);

  localparam int unsigned LANES      = sxrv_pkg::SIM_LANES;              // 4
  localparam int unsigned ELEMS      = sxrv_pkg::ELEMS_PER_LANE;         // 32
  localparam int unsigned VL_ELEMS   = LANES * ELEMS;                    // 128
  localparam int unsigned VREGS      = sxrv_pkg::VRF_REGS;               // 64
  localparam int unsigned AXI_DATA_W = 512;
  localparam int unsigned AXI_ID_W   = 4;
  localparam int unsigned OUTSTANDING = 4;
  localparam int unsigned LANE_W     = $clog2(LANES);
  localparam int unsigned VPN_W      = 52;
  localparam int unsigned PPN_W      = 44;
  localparam int unsigned BUDGET     = 40000;
  localparam int unsigned WF_DEPTH   = 8;

  // Address map. Everything the physical master can reach lives below MEM_BYTES; the
  // translated tests put the virtual pages 1 MiB up so that an address that skipped
  // translation would wrap into the poison region instead of quietly working.
  localparam logic [31:0] BP_G      = 32'h0000_8000;   // bypass gather region, 1 KiB
  localparam logic [31:0] BP_S      = 32'h0000_9000;   // bypass scatter region, 1 KiB
  localparam logic [31:0] PH        = 32'h0001_0000;   // where translated pages land
  localparam logic [31:0] ALIAS     = 32'h0000_0000;   // where an untranslated access goes
  localparam logic [31:0] VA_BASE   = 32'h0010_0000;   // virtual base of the mapped pages
  localparam logic [31:0] FAULT_PAGE= 32'h0012_0000;   // virtual page with no translation
  localparam logic [51:0] VPN_BASE   = 52'h0000_0000_0100;   // VA_BASE >> 12
  localparam logic [51:0] VPN_FAULT  = 52'h0000_0000_0120;   // FAULT_PAGE >> 12
  localparam logic [43:0] PPN_BASE   = 44'h0000_0000_0010;   // 0x1_0000 >> 12

  // Register numbers. Physical indices are used directly, all below VREGS.
  localparam int unsigned AREG_G   = 1;
  localparam int unsigned DST_G    = 2;
  localparam int unsigned AREG_S   = 3;
  localparam int unsigned DREG_S   = 4;
  localparam int unsigned DECOY    = 5;
  localparam int unsigned DST_2    = 6;
  localparam int unsigned DST_3    = 7;
  localparam int unsigned AREG_L   = 8;      // the lane-coverage address vector
  localparam int unsigned DST_L    = 9;
  localparam int unsigned DREG_L   = 10;
  localparam int unsigned AREG_B   = 11;     // identity offset stream, used with a base
  localparam int unsigned DST_B    = 12;
  localparam int unsigned DREG_B   = 13;
  localparam int unsigned DST_V    = 14;
  localparam int unsigned DREG_V   = 15;
  localparam logic [31:0] BASE_G   = 32'h0000_E000;   // 56 KiB, inside the bypass window
  localparam logic [31:0] BASE_S   = 32'h0000_E800;
  localparam logic [63:0] UNTOUCHED = 64'h0BAD_0BAD_0000_0000;
  localparam logic [63:0] DECOY_PAT = 64'hDEAD_DEAD_DEAD_0000;
  // A plain unit-stride store word: funct6 = F6_VST, funct3 = 111, opcode 0x27. It decodes
  // to FU_HBLSU's operation, so dispatching it here is the "wrong unit wired" case.
  // A plain unit-stride store word: vse64.v v0, (x0) - nf = 0, mew = 0, mop = 00, vm = 1,
  // sumop = 00000, width = 111. It decodes to the HBLSU's operation, so dispatching it to
  // this unit is the "wrong unit wired" case.
  localparam logic [31:0] INSTR_PLAIN_VST = {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1,
                                             sxrv_pkg::LUMOP_NORMAL, 5'd0,
                                             sxrv_pkg::WIDTH_64, 5'd0,
                                             sxrv_pkg::OPC_STORE_FP};

  // 37 is coprime with 128, so g*37 mod 128 is a bijection over the elements: the address
  // vector covers 1 KiB exactly, but element g+1 is almost never next to element g. This
  // is the case a unit-stride unit cannot express at all.
  localparam int unsigned PERM_MUL = 37;

  int unsigned checks;
  int unsigned errors;

  function automatic int unsigned perm(input int unsigned g);
    return int'((g * PERM_MUL) % VL_ELEMS);
  endfunction

  // Value that element g carries in memory: distinct per element and distinct per byte,
  // so a byte-lane or byte-order error is a mismatch, not a coincidence.
  function automatic logic [63:0] pat(input int unsigned g);
    return 64'hB0B0_0000_0000_0000 | (64'(g + 1) * 64'h0000_0000_0001_0101);
  endfunction

  // The same shape with every bit inverted, used where a test has to tell a write from
  // "the preload was already there".
  function automatic logic [63:0] pat2(input int unsigned g);
    return ~pat(g);
  endfunction

  // ---------------------------------------------------------------------------
  // Byte-lane coverage. One element per byte lane of the 512-bit bus, so the eight
  // addresses of a lane test differ only in A[5:3]. lane_pat() is distinct per lane *and*
  // per byte inside the lane, so a payload taken from the wrong lane and a payload whose
  // bytes were reordered are both mismatches; the neighbour window past each block is
  // preloaded with a different word, so a model that writes or reads 64 bytes per beat
  // instead of 8 shows up as poison in the wrong place.
  // ---------------------------------------------------------------------------
  localparam logic [31:0] LANE_G_BASE = 32'h0000_C000;      // gather source, 128 B
  localparam logic [31:0] LANE_S_BASE = 32'h0000_C080;      // scatter target, 128 B
  localparam int unsigned BUS_LANES   = AXI_DATA_W / 64;    // eight element lanes at 512 b
  localparam logic [63:0] NEIGHBOUR   = 64'h1111_2222_3333_4444;

  function automatic logic [63:0] lane_pat(input int unsigned k);
    logic [63:0] p;
    p = '0;
    for (int unsigned b = 0; b < 8; b++) p[b*8 +: 8] = 8'(8 * k + b + 1);
    return p;
  endfunction

  // The byte lane an address selects, and the WSTRB a master must drive for it. Both are
  // functions of the address and nothing else, which is the point of the rule.
  function automatic int unsigned addr_lane(input logic [31:0] addr);
    return int'((addr >> 3) & 32'(BUS_LANES - 1));
  endfunction

  function automatic logic [AXI_DATA_W/8-1:0] lane_strb(input int unsigned lane);
    logic [AXI_DATA_W/8-1:0] s;
    s = '0;
    s[8*lane +: 8] = 8'hFF;
    return s;
  endfunction

  function automatic logic [AXI_DATA_W-1:0] lane_data(input logic [63:0] data,
                                                       input int unsigned lane);
    logic [AXI_DATA_W-1:0] d;
    d = '0;
    d[8*lane +: 64] = data;
    return d;
  endfunction

  // mode 0: bypass gather (non-monotonic)      mode 1: bypass scatter (descending)
  // mode 2: one 4 KiB virtual page             mode 3: eight virtual pages, 16 elem each
  // mode 4: the page no translation exists for
  function automatic logic [31:0] elem_va(input int unsigned mode, input int unsigned g);
    unique case (mode)
      0:       return BP_G + 32'(8 * perm(g));
      1:       return BP_S + 32'(8 * (VL_ELEMS - 1 - perm(g)));
      2:       return VA_BASE + 32'(8 * perm(g));
      3:       return VA_BASE + 32'((g / 16) * 4096 + (g % 16) * 8);
      default: return FAULT_PAGE + 32'(8 * perm(g));
    endcase
  endfunction

  // Where those elements really live once translated.
  function automatic logic [31:0] elem_pa(input int unsigned mode, input int unsigned g);
    unique case (mode)
      0:       return elem_va(0, g);
      1:       return elem_va(1, g);
      2:       return PH + 32'(8 * perm(g));
      3:       return PH + 32'((g / 16) * 4096 + (g % 16) * 8);
      default: return FAULT_PAGE + 32'(8 * perm(g));
    endcase
  endfunction

  // ---------------------------------------------------------------------------
  // DUT and models
  // ---------------------------------------------------------------------------
  logic                 disp_valid;
  logic                 disp_ready;
  sxrv_pkg::disp_req_t  disp_req;
  logic                 done_valid;
  sxrv_pkg::done_t      done;
  sxrv_pkg::done_t      done_snap;
  logic                 flush;

  logic [LANES-1:0]                     fill_en;
  logic [LANES-1:0][$clog2(VREGS)-1:0]  fill_reg;
  logic [LANES-1:0][$clog2(ELEMS)-1:0]  fill_elem;
  logic [LANES-1:0][63:0]               fill_data;
  logic [LANES-1:0][7:0]                fill_be;
  logic [LANES-1:0]                     fill_ready;
  logic [LANES-1:0]                     drain_en;
  logic [LANES-1:0][$clog2(VREGS)-1:0]  drain_reg;
  logic [LANES-1:0][$clog2(ELEMS)-1:0]  drain_elem;
  logic [LANES-1:0]                     drain_valid;
  // The register file answers a window (eight granules) and the gather takes the granule it asked
  // for, at its own offset inside it.
  logic [LANES-1:0][511:0]              drain_win;
  logic [LANES-1:0][63:0]               drain_data;
  logic [LANES-1:0][$clog2(ELEMS)-1:0]  drain_elem_q;

  logic [AXI_ID_W-1:0]     arid, awid, rid, bid;
  logic [31:0]             araddr, awaddr;
  logic [7:0]              arlen, awlen;
  logic [2:0]              arsize, awsize;
  logic [1:0]              arburst, awburst, rresp, bresp;
  logic [1:0]              ram_rresp, ram_bresp;
  logic                    arvalid, arready, rvalid, rready, rlast;
  logic [AXI_DATA_W-1:0]   rdata;
  logic                    awvalid, awready, wvalid, wready, wlast, bvalid, bready;
  logic [AXI_DATA_W-1:0]   wdata;
  logic [AXI_DATA_W/8-1:0] wstrb;

  // Bus-error injection: one per-lane queue of response-error bits, pushed from the AR/AW
  // handshake (matching a chosen address) and popped from the R/B handshake, so the injected
  // response is attributed to exactly the transaction it was armed for.
  localparam int unsigned INJ_DEPTH = 16;
  localparam int unsigned INJ_PTR_W = $clog2(INJ_DEPTH);
  logic              inj_r_en, inj_b_en;
  logic [31:0]       inj_r_addr, inj_b_addr;
  logic [1:0]        inj_r_code, inj_b_code;
  logic [INJ_DEPTH-1:0] inj_r_q [LANES];
  logic [INJ_DEPTH-1:0] inj_b_q [LANES];
  logic [INJ_PTR_W-1:0] inj_r_wr [LANES], inj_r_rd [LANES];
  logic [INJ_PTR_W-1:0] inj_b_wr [LANES], inj_b_rd [LANES];
  int unsigned       inj_r_seen, inj_b_seen;
  logic [LANE_W-1:0] inj_ar_lane, inj_r_lane, inj_aw_lane, inj_b_lane;
  assign inj_ar_lane = arid[LANE_W-1:0];
  assign inj_r_lane  = rid[LANE_W-1:0];
  assign inj_aw_lane = awid[LANE_W-1:0];
  assign inj_b_lane  = bid[LANE_W-1:0];

  assign rresp = (rvalid && inj_r_q[inj_r_lane][inj_r_rd[inj_r_lane]])
                 ? inj_r_code : ram_rresp;
  assign bresp = (bvalid && inj_b_q[inj_b_lane][inj_b_rd[inj_b_lane]])
                 ? inj_b_code : ram_bresp;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      inj_r_seen <= 0;
      inj_b_seen <= 0;
      for (int unsigned l = 0; l < LANES; l++) begin
        inj_r_q[l]  <= '0;
        inj_b_q[l]  <= '0;
        inj_r_wr[l] <= '0;
        inj_r_rd[l] <= '0;
        inj_b_wr[l] <= '0;
        inj_b_rd[l] <= '0;
      end
    end else begin
      if (arvalid && arready) begin
        inj_r_q[inj_ar_lane][inj_r_wr[inj_ar_lane]] <=
            inj_r_en && (araddr == inj_r_addr);
        inj_r_wr[inj_ar_lane] <= INJ_PTR_W'(int'(inj_r_wr[inj_ar_lane]) + 1);
      end
      if (rvalid && rready) begin
        if (inj_r_q[inj_r_lane][inj_r_rd[inj_r_lane]])
          inj_r_seen <= inj_r_seen + 1;
        inj_r_rd[inj_r_lane] <= INJ_PTR_W'(int'(inj_r_rd[inj_r_lane]) + 1);
      end
      if (awvalid && awready) begin
        inj_b_q[inj_aw_lane][inj_b_wr[inj_aw_lane]] <=
            inj_b_en && (awaddr == inj_b_addr);
        inj_b_wr[inj_aw_lane] <= INJ_PTR_W'(int'(inj_b_wr[inj_aw_lane]) + 1);
      end
      if (bvalid && bready) begin
        if (inj_b_q[inj_b_lane][inj_b_rd[inj_b_lane]])
          inj_b_seen <= inj_b_seen + 1;
        inj_b_rd[inj_b_lane] <= INJ_PTR_W'(int'(inj_b_rd[inj_b_lane]) + 1);
      end
    end
  end

  // The R channel is the only one with a random-stall valve in it: the model side and the
  // DUT side are separate nets, and with the valve disabled it is a wire (en_i low makes
  // it pass RVALID and RREADY through combinationally, so no test that does not want
  // back-pressure sees one).
  logic [AXI_DATA_W-1:0]   ram_rdata;
  logic                    ram_rvalid, ram_rready;
  logic                    r_stall_en;

  logic              ptw_req_valid;
  logic [VPN_W-1:0]  ptw_req_vpn;
  logic              ptw_req_ready;
  logic              ptw_req_store;
  logic              ptw_rsp_valid;
  logic [PPN_W-1:0]  ptw_rsp_ppn;
  logic [1:0]        ptw_rsp_size;
  logic              ptw_rsp_fault;
  logic [3:0]        ptw_rsp_cause;
  logic              xlat_en;
  logic [8:0]        xlat_asid;
  logic [1:0]        xlat_priv;
  logic              xlat_sum;
  logic              xlat_mxr;
  logic              tlb_flush;

  // The bench's translation context: off in bypass mode, S-mode with SUM/MXR clear in
  // the translated environments. The shared-L2-TLB context (ASID/priv/SUM/MXR) is not
  // exercised here; it is what the backend passes through and the SoC tests check.
  assign xlat_en   = !BYPASS;
  assign xlat_asid = 9'd0;
  assign xlat_priv = 2'b01;
  assign xlat_sum  = 1'b0;
  assign xlat_mxr  = 1'b0;
  assign tlb_flush = 1'b0;

  sxrv_holsu #(
      .LANES      (LANES),
      .ELEMS      (ELEMS),
      .VRF_REGS   (VREGS),
      .AXI_DATA_W (AXI_DATA_W),
      .AXI_ID_W   (AXI_ID_W),
      .OUTSTANDING(OUTSTANDING),
      .BYPASS     (BYPASS),
      .TLB_ENTRIES(16),
      .WALK_PERMS (WALK_PERMS)
  ) i_dut (
      .clk_i          (clk_i),
      .rst_ni         (rst_ni),
      .flush_i        (flush),
      // The commit grant is held high here: the sequencer's rule ("the oldest entry in the queue may
      // write") is what the grant encodes, and this bench drives one operation at a time, so every
      // operation it dispatches is the oldest by construction. The gate itself is tested where a
      // store can be withheld - verif/tb_sxrv_hblsu.sv, store_commit_test.
      .st_commit_valid_i(1'b1),
      .st_commit_idx_i(disp_req.idx),   // the grant names whatever this bench is holding
      .st_commit_xid_i(disp_req.xid),
      .disp_valid_i   (disp_valid),
      .disp_ready_o   (disp_ready),
      .disp_req_i     (disp_req),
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
      .drain_valid_o  (drain_valid),
      .drain_data_i   (drain_data),
      .drain_ready_i  ({LANES{1'b1}}),
      .ptw_req_valid_o(ptw_req_valid),
      .ptw_req_vpn_o  (ptw_req_vpn),
      .ptw_req_ready_i(ptw_req_ready),
      .ptw_rsp_valid_i(ptw_rsp_valid),
      .ptw_rsp_ppn_i  (ptw_rsp_ppn),
      .ptw_rsp_size_i (ptw_rsp_size),
      .ptw_rsp_fault_i(ptw_rsp_fault),
      .ptw_rsp_cause_i(ptw_rsp_cause),
      .xlat_en_i      (xlat_en),
      .xlat_asid_i    (xlat_asid),
      .xlat_priv_i    (xlat_priv),
      .xlat_sum_i     (xlat_sum),
      .xlat_mxr_i     (xlat_mxr),
      .tlb_flush_i    (tlb_flush),
      .ptw_req_store_o(ptw_req_store),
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

  logic        ram_tb_we;
  logic [31:0] ram_tb_addr;
  logic [7:0]  ram_tb_data;
  logic [7:0]  ram_tb_rdata;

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
      .rdata_o  (ram_rdata),
      .rresp_o  (ram_rresp),
      .rlast_o  (rlast),
      .rvalid_o (ram_rvalid),
      .rready_i (ram_rready),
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
      .bresp_o  (ram_bresp),
      .bvalid_o (bvalid),
      .bready_i (bready),
      .tb_we_i  (ram_tb_we),
      .tb_addr_i(ram_tb_addr),
      .tb_data_i(ram_tb_data),
      .tb_rdata_o(ram_tb_rdata)
  );

  // The random backpressure generator on the read data channel. It stores nothing: an AXI
  // slave must hold RDATA while RREADY is low, so refusing to pass a beat on is enough to
  // delay it, and it never withdraws RVALID once raised (the AXI4 rule), because the gate
  // only opens on a cycle where no beat is in flight and stays open until READY.
  tb_holsu_r_stall #(.DATA_W(AXI_DATA_W)) i_r_stall (
      .clk_i    (clk_i),
      .rst_ni   (rst_ni),
      .en_i     (r_stall_en),
      .s_rdata_i(ram_rdata),
      .s_rvalid_i(ram_rvalid),
      .s_rready_o(ram_rready),
      .m_rdata_o(rdata),
      .m_rvalid_o(rvalid),
      .m_rready_i(rready)
  );

  // ---------------------------------------------------------------------------
  // Local lane register file: fill is the second write port, drain is the synchronous
  // read port whose data arrives one cycle after the address, exactly as sxrv_vrf
  // behaves. Allocated fills are also histogrammed, so a lost or repeated element is
  // visible even when the final data happens to match.
  // ---------------------------------------------------------------------------
  logic [63:0] vrf_mem [LANES][VREGS][ELEMS];
  int unsigned fill_hits [LANES][ELEMS][8];

  always_ff @(posedge clk_i) begin
    for (int unsigned l = 0; l < LANES; l++) begin
      if (fill_en[l] && fill_ready[l]) begin
        automatic int unsigned fb = 0, nb = 0, slot;
        automatic logic found = 1'b0;
        for (int unsigned b = 0; b < 8; b++) begin
          if (fill_be[l][b]) begin
            if (!found) begin fb = b; found = 1'b1; end
            nb = nb + 1;
            vrf_mem[l][fill_reg[l]][fill_elem[l]][b*8 +: 8] <= fill_data[l][b*8 +: 8];
          end
        end
        if (nb != 0) begin
          slot = fb / nb;
          fill_hits[l][fill_elem[l]][slot] <= fill_hits[l][fill_elem[l]][slot] + 1;
        end
      end
    end
  end

  always_ff @(posedge clk_i) begin
    for (int unsigned l = 0; l < LANES; l++) begin
      for (int unsigned g = 0; g < 8; g++)
        drain_win[l][g*64 +: 64] <= (drain_en[l] && (((drain_elem[l] & ~5'd7) + g) < ELEMS))
                                    ? vrf_mem[l][drain_reg[l]][(drain_elem[l] & ~5'd7) + g] : '0;
      // Registered beside the window so the two always describe the same request, then used
      // combinationally: the granule is the one at the address of the cycle the request was made in,
      // which is what the port's contract says and what a non-blocking read here would get wrong.
      drain_elem_q[l] <= drain_elem[l];
    end
  end

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++)
      drain_data[l] = drain_win[l][(int'(drain_elem_q[l]) % 8) * 64 +: 64];
  end

  // ---------------------------------------------------------------------------
  // Page-table walker model: a request queue, a fixed latency per page, and a 16-entry
  // table. The queue is the point - a second request would be *accepted* here, so "one
  // page walk per page" is a property of the unit and not of this model.
  // ---------------------------------------------------------------------------
  localparam int unsigned PT_N = 16;

  logic [VPN_W-1:0]  pt_vpn [PT_N];
  logic [PPN_W-1:0]  pt_ppn [PT_N];
  logic              pt_fault [PT_N];
  logic              pt_valid [PT_N];

  logic              ptw_stall;        // test-controlled back-pressure on the request port
  logic [VPN_W-1:0]  wf_vpn [WF_DEPTH];
  logic              wf_store [WF_DEPTH];
  int unsigned       wf_tmr [WF_DEPTH];
  int unsigned       wf_rd, wf_wr, wf_n;

  int unsigned       ptw_requests;     // accepted request handshakes
  int unsigned       ptw_responses;
  int unsigned       ptw_bad_req;      // request withdrawn or changed before ready
  int unsigned       ptw_multi;        // more than one walk outstanding
  logic [VPN_W-1:0]  ptw_log [256];    // accepted VPNs, for the page checks
  int unsigned       ptw_log_n;

  function automatic logic [PPN_W-1:0] pt_lookup_ppn(input logic [VPN_W-1:0] vpn);
    for (int unsigned i = 0; i < PT_N; i++)
      if (pt_valid[i] && (pt_vpn[i] == vpn)) return pt_ppn[i];
    return '0;
  endfunction

  function automatic logic pt_lookup_fault(input logic [VPN_W-1:0] vpn);
    for (int unsigned i = 0; i < PT_N; i++)
      if (pt_valid[i] && (pt_vpn[i] == vpn)) return pt_fault[i];
    return 1'b1;                       // no entry: the walker reports a fault
  endfunction

  // In bypass mode nothing is attached to the walker port at all: ready is tied low and
  // no response ever arrives, which is the state a Phase 1 core will wire it in.
  generate
    if (BYPASS) begin : gen_no_walker
      assign ptw_req_ready = 1'b0;
      assign ptw_rsp_valid = 1'b0;
      assign ptw_rsp_ppn   = '0;
      assign ptw_rsp_size  = 2'b00;
      assign ptw_rsp_fault = 1'b0;
      assign ptw_rsp_cause = 4'd0;
    end else begin : gen_walker
      assign ptw_req_ready = !ptw_stall && (wf_n != WF_DEPTH);
      assign ptw_rsp_valid = (wf_n != 0) && (wf_tmr[wf_rd] == 1);
      assign ptw_rsp_ppn   = pt_lookup_ppn(wf_vpn[wf_rd]);
      assign ptw_rsp_size  = 2'b00;
      assign ptw_rsp_fault = pt_lookup_fault(wf_vpn[wf_rd]);
      assign ptw_rsp_cause = ptw_rsp_fault ? (wf_store[wf_rd] ? 4'd15 : 4'd13) : 4'd0;
    end
  endgenerate

  logic ptw_push, ptw_pop;
  assign ptw_push = ptw_req_valid && ptw_req_ready;
  assign ptw_pop  = ptw_rsp_valid;

  // The queue only exists in the translated environments; the counters below stay zero in
  // bypass mode, which is what the "no walker" check reads.
  logic ptw_walk_en;
  assign ptw_walk_en = !BYPASS;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wf_n      <= 0;
      wf_rd     <= 0;
      wf_wr     <= 0;
      ptw_requests  <= 0;
      ptw_responses <= 0;
      ptw_bad_req   <= 0;
      ptw_multi     <= 0;
      ptw_log_n     <= 0;
    end else begin
      if (ptw_push) begin
        wf_vpn[wf_wr]   <= ptw_req_vpn;
        wf_store[wf_wr] <= ptw_req_store;
        wf_tmr[wf_wr]   <= WALK_LAT;
        wf_wr         <= (wf_wr + 1) % WF_DEPTH;
        ptw_requests  <= ptw_requests + 1;
        if (ptw_log_n < 256) begin
          ptw_log[ptw_log_n] <= ptw_req_vpn;
          ptw_log_n          <= ptw_log_n + 1;
        end
      end
      if (wf_n != 0) begin
        if (wf_tmr[wf_rd] > 1) wf_tmr[wf_rd] <= wf_tmr[wf_rd] - 1;
        else                   wf_rd <= (wf_rd + 1) % WF_DEPTH;
      end
      wf_n          <= wf_n + (ptw_walk_en ? int'(ptw_push) - int'(ptw_pop) : 0);
      ptw_responses <= ptw_responses + int'(ptw_pop);
      // One walk at a time is a property of the unit, not of this model: the model would
      // accept a second request in the same cycle the first one arrives.
      if (ptw_push && ((wf_n - int'(ptw_pop)) != 0)) ptw_multi <= ptw_multi + 1;
    end
  end

  logic        ptw_wait_q;
  logic [VPN_W-1:0] ptw_wait_vpn;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ptw_wait_q   <= 1'b0;
      ptw_wait_vpn <= '0;
    end else begin
      ptw_wait_q <= ptw_req_valid && !ptw_req_ready;
      if (ptw_req_valid && !ptw_req_ready) ptw_wait_vpn <= ptw_req_vpn;
      if (ptw_wait_q && (!ptw_req_valid || (ptw_req_vpn != ptw_wait_vpn)))
        ptw_bad_req <= ptw_bad_req + 1;
    end
  end

  // ---------------------------------------------------------------------------
  // Memory preload and inspection through the model's testbench port
  // ---------------------------------------------------------------------------
  initial begin
    ram_tb_we   = 1'b0;
    ram_tb_addr = '0;
    ram_tb_data = '0;
  end

  // One 64-bit word, one byte per cycle, through the byte-addressed preload port.
  task automatic tb_wr64(input logic [31:0] addr, input logic [63:0] data);
    for (int unsigned k = 0; k < 8; k++) begin
      @(negedge clk_i);
      ram_tb_we   = 1'b1;
      ram_tb_addr = addr + 32'(k);
      ram_tb_data = data[k*8 +: 8];
    end
    @(negedge clk_i);
    ram_tb_we = 1'b0;
  endtask

  task automatic tb_rd64(input logic [31:0] addr, output logic [63:0] data);
    for (int unsigned k = 0; k < 8; k++) begin
      ram_tb_addr = addr + 32'(k);
      #1;
      data[k*8 +: 8] = ram_tb_rdata;
    end
  endtask

  task automatic tb_rd8(input logic [31:0] addr, output logic [7:0] data);
    begin
      ram_tb_addr = addr;
      #1;
      data = ram_tb_rdata;
    end
  endtask

  // ---------------------------------------------------------------------------
  // Helpers
  // ---------------------------------------------------------------------------
  task automatic check(input string name, input bit cond);
    checks = checks + 1;
    if (cond) begin
      $display("PASS [env%0d] %s", ENV_ID, name);
    end else begin
      errors = errors + 1;
      $display("FAIL [env%0d] %s", ENV_ID, name);
    end
  endtask

  task automatic clear_hits();
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++)
        for (int unsigned b = 0; b < 8; b++) fill_hits[l][e][b] = 0;
  endtask

  task automatic hit_stats(output int unsigned dups, output int unsigned total);
    dups  = 0;
    total = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++)
        for (int unsigned b = 0; b < 8; b++) begin
          if (fill_hits[l][e][b] > 1) dups = dups + 1;
          total = total + fill_hits[l][e][b];
        end
  endtask

  task automatic fill_vreg(input int unsigned regid, input logic [63:0] value);
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) vrf_mem[l][regid][e] = value;
  endtask

  // mode picks the address pattern; the vector is installed in one lane register.
  task automatic build_addr_vec(input int unsigned regid, input int unsigned mode);
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++)
        vrf_mem[l][regid][e] = {32'h0, elem_va(mode, l * ELEMS + e)};
  endtask

  task automatic build_data_vec(input int unsigned regid, input bit inverted);
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++)
        vrf_mem[l][regid][e] = inverted ? pat2(l * ELEMS + e) : pat(l * ELEMS + e);
  endtask

  // The lane-coverage vectors: element g points at one of the eight byte lanes of `base`,
  // and carries the pattern of the lane it points at. Sixteen elements per lane, so every
  // lane is exercised many times and an element that lands in the wrong lane cannot be
  // blamed on a setup mistake.
  task automatic build_lane_vec(input int unsigned regid, input logic [31:0] base);
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++)
        vrf_mem[l][regid][e] = {32'h0, base + 32'(8 * ((l * ELEMS + e) % BUS_LANES))};
  endtask

  task automatic build_lane_data_vec(input int unsigned regid, input bit inverted);
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) begin
        logic [63:0] p;
        p = lane_pat((l * ELEMS + e) % BUS_LANES);
        vrf_mem[l][regid][e] = inverted ? ~p : p;
      end
  endtask

  task automatic cmp_vreg(input int unsigned regid, input bit inverted,
                          output int unsigned bad, output int unsigned checked);
    bad     = 0;
    checked = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) begin
        logic [63:0] exp;
        exp     = inverted ? pat2(l * ELEMS + e) : pat(l * ELEMS + e);
        checked = checked + 1;
        if (vrf_mem[l][regid][e] !== exp) begin
          bad = bad + 1;
          if (bad < 4)
            $display("FAIL [env%0d] reg %0d lane %0d elem %0d: got %h expected %h", ENV_ID,
                     regid, l, e, vrf_mem[l][regid][e], exp);
        end
      end
  endtask

  // The lane-coverage comparison: element g must carry the pattern of byte lane
  // (g % BUS_LANES) of the block, which is only true if the unit read that lane.
  task automatic cmp_vreg_lane(input int unsigned regid, input bit inverted,
                               output int unsigned bad, output int unsigned checked);
    bad     = 0;
    checked = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) begin
        logic [63:0] exp;
        logic [63:0] p;
        p       = lane_pat((l * ELEMS + e) % BUS_LANES);
        exp     = inverted ? ~p : p;
        checked = checked + 1;
        if (vrf_mem[l][regid][e] !== exp) begin
          bad = bad + 1;
          if (bad < 4)
            $display("FAIL [env%0d] reg %0d lane %0d elem %0d: got %h expected %h",
                     ENV_ID, regid, l, e, vrf_mem[l][regid][e], exp);
        end
      end
  endtask

  task automatic cmp_mem(input int unsigned mode, input bit inverted,
                         output int unsigned bad, output int unsigned checked);
    logic [63:0] got, exp;
    bad     = 0;
    checked = 0;
    for (int unsigned g = 0; g < VL_ELEMS; g++) begin
      tb_rd64(elem_pa(mode, g), got);
      exp     = inverted ? pat2(g) : pat(g);
      checked = checked + 1;
      if (got !== exp) begin
        bad = bad + 1;
        if (bad < 4)
          $display("FAIL [env%0d] mem[%h]: got %h expected %h", ENV_ID, elem_pa(mode, g),
                   got, exp);
      end
    end
  endtask

  // Two properties of the *test data*, checked rather than assumed: the address vector is
  // a permutation (so "byte-exact for 128 elements" covers 1 KiB exactly) and it is not
  // monotonic (so the access pattern really is the one the HBLSU cannot express).
  function automatic bit addrs_distinct(input int unsigned mode);
    for (int unsigned i = 0; i < VL_ELEMS; i++)
      for (int unsigned j = i + 1; j < VL_ELEMS; j++)
        if (elem_va(mode, i) == elem_va(mode, j)) return 1'b0;
    return 1'b1;
  endfunction

  function automatic int unsigned descents(input int unsigned mode);
    int unsigned n;
    n = 0;
    for (int unsigned g = 1; g < VL_ELEMS; g++)
      if (elem_va(mode, g) < elem_va(mode, g - 1)) n = n + 1;
    return n;
  endfunction

  // ---------------------------------------------------------------------------
  // Dispatch, completion and the quiet-window check
  // ---------------------------------------------------------------------------
  int unsigned req_xid;         // incarnation tag, echoed by the DUT
  int unsigned n_gathers;
  int unsigned n_scatters;

  // Standard indexed load/store, SEW = 64, LMUL = 1, single field, unmasked:
  // {nf = 000, mew = 0, mop = 01, vm = 1, rs2 = offset vector, rs1 = base, width = 111,
  //  vd/vs3 = the register in bits [11:7], opcode}. A gather is 0x07 with its destination
  // in [11:7]; a scatter is 0x27 with its data register in vs3 = [11:7]. Call sites that
  // still pass OPC_OP_V keep their meaning: it maps onto the standard indexed load.
  function automatic logic [31:0] enc_indexed(input logic [6:0] opc, input logic [4:0] vd,
                                              input logic [4:0] vs1, input logic [4:0] vs2);
    logic [6:0] op;
    op = (opc == sxrv_pkg::OPC_OP_V) ? sxrv_pkg::OPC_LOAD_FP : opc;
    return {3'b000, 1'b0, sxrv_pkg::MOP_INDEXED, 1'b1, vs2, vs1, sxrv_pkg::WIDTH_64, vd, op};
  endfunction

  function automatic logic [31:0] enc_indexed_vm(input logic [6:0] opc, input logic [4:0] vd,
                                                 input logic [4:0] vs1, input logic [4:0] vs2,
                                                 input logic vm);
    return {3'b000, 1'b0, sxrv_pkg::MOP_INDEXED, vm, vs2, vs1, sxrv_pkg::WIDTH_64, vd, opc};
  endfunction

  function automatic logic [31:0] enc_indexed_w(input logic [6:0] opc, input logic [4:0] vd,
                                                input logic [4:0] vs1, input logic [4:0] vs2,
                                                input logic [2:0] width, input logic vm);
    logic [6:0] op;
    op = (opc == sxrv_pkg::OPC_OP_V) ? sxrv_pkg::OPC_LOAD_FP : opc;
    return {3'b000, 1'b0, sxrv_pkg::MOP_INDEXED, vm, vs2, vs1, width, vd, op};
  endfunction

  // Base and length are test knobs rather than arguments on every drive_* task: the two
  // standard fields they stand for (X[rs1] and vl) are zero and "whole register" in most
  // of this file, and a knob keeps the call sites readable while making the two cases that
  // are *not* the default explicit.
  logic [63:0] drive_base = '0;
  logic [63:0] drive_vl   = 64'(VL_ELEMS);

  task automatic clear_req();
    disp_req = '0;
    // The vtype is the unit's data-width configuration; the legacy cases keep the
    // original SEW 64 LMUL 1 encoding (vsew = 011) explicit, while the width-sweep tests
    // below override it with SEW 32/16/8 as needed.
    disp_req.vtype = 64'h0000_0000_0000_0018;
    disp_req.rs1 = drive_base;
    disp_req.vl  = drive_vl;
  endtask

  task automatic drive_gather(input int unsigned dst, input int unsigned areg,
                              input logic [6:0] opc, input logic [sxrv_pkg::IDX_W-1:0] idx);
    @(negedge clk_i);
    clear_req();
    // vs2 (bits 24:20) carries the offset vector, vd the destination.
    disp_req.instr  = enc_indexed(opc, 5'(dst), 5'd0, 5'(areg));
    disp_req.op     = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu     = sxrv_pkg::FU_HOLSU;
    disp_req.pr_src1 = 8'(DECOY);         // a gather must not read vs1
    disp_req.pr_src2_g.r[0] = 8'(areg);
    disp_req.pr_dst_g.r[0]  = 8'(dst);
    disp_req.pr_old_g.r[0]  = 8'(dst);     // local VRF has no rename: old dest is the same slot
    disp_req.writes_vreg    = 1'b1;
    disp_req.idx     = idx;
    disp_req.xid     = sxrv_pkg::XID_W'(req_xid);
    disp_valid       = 1'b1;
  endtask

  task automatic drive_scatter(input int unsigned areg, input int unsigned dreg,
                               input int unsigned dst_field, input logic [sxrv_pkg::IDX_W-1:0] idx);
    @(negedge clk_i);
    clear_req();
    // Standard indexed store: the offset vector is vs2 (bits 24:20) and the data register
    // is vs3, the word's [11:7] field, which no store assigns to a destination. The
    // renamed mapping of that field arrives on pr_acc.
    disp_req.instr  = enc_indexed(sxrv_pkg::OPC_STORE_FP, 5'(dreg), 5'd0, 5'(areg));
    disp_req.op     = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu     = sxrv_pkg::FU_HOLSU;
    disp_req.pr_src1 = 8'(DECOY);
    disp_req.pr_src2_g.r[0] = 8'(areg);
    disp_req.pr_old_g.r[0]  = 8'(dreg);
    disp_req.pr_dst_g.r[0]  = 8'(dst_field);      // a store allocates no destination: ignored
    disp_req.idx     = idx;
    disp_req.xid     = sxrv_pkg::XID_W'(req_xid);
    disp_valid       = 1'b1;
  endtask

  task automatic drive_raw(input logic [31:0] instr, input int unsigned pr1,
                           input int unsigned pr2, input int unsigned prd,
                           input logic [sxrv_pkg::IDX_W-1:0] idx);
    @(negedge clk_i);
    clear_req();
    disp_req.instr   = instr;
    disp_req.op      = sxrv_pkg::sxrv_decode(instr).op;
    disp_req.fu      = sxrv_pkg::FU_HOLSU;
    // The two call conventions differ because the two operations read different fields: a
    // gather call passes (ignore, offsets, destination) and a scatter call passes
    // (offsets, data, ignore). Both read the offsets from vs2, which is pr_src2; the
    // scatter's data register is vs3 and reaches the unit on pr_acc.
    disp_req.pr_src1 = 8'(DECOY);
    if (sxrv_pkg::sxrv_decode(instr).op == sxrv_pkg::OP_VSCATTER) begin
      disp_req.pr_src2_g.r[0] = 8'(pr1);
      disp_req.pr_old_g.r[0]  = 8'(pr2);
      disp_req.pr_dst_g.r[0]  = 8'(prd);
      disp_req.writes_vreg    = 1'b0;
    end else begin
      disp_req.pr_src2_g.r[0] = 8'(pr2);
      disp_req.pr_old_g.r[0]  = 8'(prd);
      disp_req.pr_dst_g.r[0]  = 8'(prd);
      disp_req.writes_vreg    = 1'b1;
    end
    disp_req.idx     = idx;
    disp_req.xid     = sxrv_pkg::XID_W'(req_xid);
    disp_valid       = 1'b1;
  endtask

  task automatic wait_accept(output bit ok);
    int unsigned n;
    ok = 1'b0;
    for (n = 0; n < BUDGET; n = n + 1) begin
      if (disp_ready) begin
        ok = 1'b1;
        break;
      end
      @(negedge clk_i);
    end
    if (!ok) $display("FAIL [env%0d] dispatch was never accepted", ENV_ID);
    @(negedge clk_i);                      // the handshake happened at this posedge
    disp_valid = 1'b0;
  endtask

  task automatic wait_done(input logic [sxrv_pkg::IDX_W-1:0] exp_idx, output bit ok);
    int unsigned n;
    ok = 1'b0;
    for (n = 0; n < BUDGET; n = n + 1) begin
      if (done_valid) begin
        done_snap = done;
        ok        = (done.idx == exp_idx) && (done.xid == sxrv_pkg::XID_W'(req_xid));
        if (!ok)
          $display("FAIL [env%0d] completion mismatch: idx=%0d xid=%0d fault=%0b", ENV_ID,
                   done.idx, done.xid, done.fault);
        break;
      end
      @(negedge clk_i);
    end
    if (n == BUDGET) $display("FAIL [env%0d] no completion within %0d cycles", ENV_ID, BUDGET);
  endtask

  task automatic expect_quiet(input int unsigned ncycles, output bit quiet);
    quiet = 1'b1;
    repeat (ncycles) begin
      @(negedge clk_i);
      if (done_valid) quiet = 1'b0;
    end
  endtask

  // One operation end to end: dispatch, accept, completion, then prove the unit stays
  // quiet (exactly one completion per dispatch).
  task automatic run_op(input logic [31:0] instr, input int unsigned pr1, input int unsigned pr2,
                        input int unsigned prd, input bit is_store, input logic [sxrv_pkg::IDX_W-1:0] idx,
                        output bit ok);
    bit acc, quiet;
    @(negedge clk_i);
    drive_raw(instr, pr1, pr2, prd, idx);
    wait_accept(acc);
    wait_done(idx, ok);
    ok = ok && acc;
    expect_quiet(3, quiet);
    ok = ok && quiet;
    if (is_store) n_scatters = n_scatters + 1;
    else          n_gathers  = n_gathers + 1;
    req_xid = req_xid + 1;
  endtask

  // Complete an operation whose disp_req fields were built by the caller.
  task automatic run_prepared(input logic [sxrv_pkg::IDX_W-1:0] idx, input bit is_store,
                              output bit ok);
    bit acc, quiet;
    wait_accept(acc);
    wait_done(idx, ok);
    ok = ok && acc;
    expect_quiet(3, quiet);
    ok = ok && quiet;
    if (is_store) n_scatters = n_scatters + 1;
    else          n_gathers  = n_gathers + 1;
    req_xid = req_xid + 1;
  endtask

  // ---------------------------------------------------------------------------
  // AXI monitor: the shape of every transaction, and the per-lane outstanding count
  // ---------------------------------------------------------------------------
  int unsigned mon_ar_cnt, mon_aw_cnt, mon_r_cnt, mon_w_cnt, mon_b_cnt;
  int unsigned mon_ar_bad, mon_aw_bad, mon_r_bad, mon_w_bad, mon_w_data_bad, mon_b_bad;
  int unsigned mon_owes_r [LANES];
  int unsigned mon_owes_b [LANES];
  int unsigned mon_max_out [LANES];

  // Byte-lane evidence, per lane of the bus: how many beats the master strobed in that
  // lane, the last WSTRB and WDATA it drove there, and how many read addresses selected
  // it. This is what makes "every lane was exercised" a measurement and not an intent.
  int unsigned           wlane_cnt  [BUS_LANES];
  int unsigned           rlane_cnt  [BUS_LANES];
  logic [AXI_DATA_W-1:0] wlane_data [BUS_LANES];
  logic [63:0]           wlane_word [BUS_LANES];      // the payload, read back out of its lane
  logic [AXI_DATA_W/8-1:0] wlane_strb [BUS_LANES];
  logic [31:0]             aw_addr  [1 << AXI_ID_W];   // the address of each ID's last AW
  logic [2:0]              aw_size  [1 << AXI_ID_W];

  // The lane of the beat on the bus, as a signal rather than a function call inside the
  // index of a nonblocking assignment.
  logic [2:0] w_beat_lane, r_beat_lane;
  assign w_beat_lane = 3'(addr_lane(aw_addr[awid]));
  assign r_beat_lane = 3'(addr_lane(araddr));

  always @(negedge clk_i) begin
    if (!rst_ni) begin
      mon_ar_cnt <= 0;
      mon_aw_cnt <= 0;
      mon_r_cnt  <= 0;
      mon_w_cnt  <= 0;
      mon_b_cnt  <= 0;
      mon_ar_bad <= 0;
      mon_aw_bad <= 0;
      mon_r_bad  <= 0;
      mon_w_bad  <= 0;
      mon_w_data_bad <= 0;
      mon_b_bad  <= 0;
      for (int unsigned l = 0; l < LANES; l++) begin
        mon_owes_r[l]  <= 0;
        mon_owes_b[l]  <= 0;
        mon_max_out[l] <= 0;
      end
      for (int unsigned k = 0; k < BUS_LANES; k++) begin
        wlane_cnt[k]  <= 0;
        rlane_cnt[k]  <= 0;
        wlane_strb[k] <= '0;
        wlane_data[k] <= '0;
        wlane_word[k] <= '0;
      end
      for (int unsigned i = 0; i < (1 << AXI_ID_W); i++) begin
        aw_addr[i] <= '0;
        aw_size[i] <= '0;
      end
    end else begin
      if (arvalid && arready) begin
        mon_ar_cnt <= mon_ar_cnt + 1;
        if ((arlen != 8'd0) || (arsize > 3'd3) || (arburst != 2'b01) ||
            ((araddr & ((32'd1 << arsize) - 32'd1)) != 0))
          mon_ar_bad <= mon_ar_bad + 1;
        rlane_cnt[r_beat_lane] <= rlane_cnt[r_beat_lane] + 1;
        mon_owes_r[arid[LANE_W-1:0]] <= mon_owes_r[arid[LANE_W-1:0]] + 1;
        if ((mon_owes_r[arid[LANE_W-1:0]] + 1) > mon_max_out[arid[LANE_W-1:0]])
          mon_max_out[arid[LANE_W-1:0]] <= mon_owes_r[arid[LANE_W-1:0]] + 1;
        if ((mon_owes_r[arid[LANE_W-1:0]] + 1) > OUTSTANDING) mon_ar_bad <= mon_ar_bad + 1;
      end
      if (rvalid && rready) begin
        mon_r_cnt <= mon_r_cnt + 1;
        if (mon_owes_r[rid[LANE_W-1:0]] == 0) begin
          mon_r_bad <= mon_r_bad + 1;
        end else begin
          mon_owes_r[rid[LANE_W-1:0]] <= mon_owes_r[rid[LANE_W-1:0]] - 1;
          if (rlast !== 1'b1) mon_r_bad <= mon_r_bad + 1;
        end
      end
      if (awvalid && awready) begin
        mon_aw_cnt <= mon_aw_cnt + 1;
        if ((awlen != 8'd0) || (awsize > 3'd3) || (awburst != 2'b01) ||
            ((awaddr & ((32'd1 << awsize) - 32'd1)) != 0))
          mon_aw_bad <= mon_aw_bad + 1;
        mon_owes_b[awid[LANE_W-1:0]] <= mon_owes_b[awid[LANE_W-1:0]] + 1;
        aw_addr[awid] <= awaddr;
        aw_size[awid] <= awsize;
      end
      if (wvalid && wready) begin
        automatic int unsigned off, nb;
        automatic logic [AXI_DATA_W/8-1:0] exp_strb;
        off = int'(aw_addr[awid] & 32'h3F);
        nb  = 1 << int'(aw_size[awid]);
        exp_strb = '0;
        for (int unsigned b = 0; b < AXI_DATA_W/8; b++)
          if ((b >= off) && (b < off + nb)) exp_strb[b] = 1'b1;
        mon_w_cnt <= mon_w_cnt + 1;
        if ((wstrb !== exp_strb) || (wlast !== 1'b1))
          mon_w_bad <= mon_w_bad + 1;
        for (int unsigned b = 0; b < AXI_DATA_W/8; b++)
          if (!wstrb[b] && (wdata[b*8 +: 8] !== 8'h00)) mon_w_data_bad <= mon_w_data_bad + 1;
        wlane_cnt[w_beat_lane]  <= wlane_cnt[w_beat_lane] + 1;
        wlane_strb[w_beat_lane] <= wstrb;
        wlane_data[w_beat_lane] <= wdata;
        wlane_word[w_beat_lane] <= wdata[64*w_beat_lane +: 64];
      end
      if (bvalid && bready) begin
        mon_b_cnt <= mon_b_cnt + 1;
        if (mon_owes_b[bid[LANE_W-1:0]] == 0) mon_b_bad <= mon_b_bad + 1;
        else mon_owes_b[bid[LANE_W-1:0]] <= mon_owes_b[bid[LANE_W-1:0]] - 1;
      end
    end
  end

  function automatic int unsigned max_outstanding();
    int unsigned m;
    m = 0;
    for (int unsigned l = 0; l < LANES; l++) if (mon_max_out[l] > m) m = mon_max_out[l];
    return m;
  endfunction

  // How many cycles the read-channel valve actually withheld a beat, so a back-pressure
  // test can fail when it turns out to have tested nothing.
  int unsigned r_stall_cnt;

  always @(negedge clk_i) begin
    if (!rst_ni) r_stall_cnt <= 0;
    else if (r_stall_en && ram_rvalid && !rvalid) r_stall_cnt <= r_stall_cnt + 1;
  end

  // ---------------------------------------------------------------------------
  // Setup
  // ---------------------------------------------------------------------------
  task automatic init();
    fill_ready = '1;
    disp_valid = 1'b0;
    flush      = 1'b0;
    ptw_stall  = 1'b0;
    r_stall_en = 1'b0;
    inj_r_en   = 1'b0;
    inj_b_en   = 1'b0;
    inj_r_addr = '0;
    inj_b_addr = '0;
    inj_r_code = 2'b10;
    inj_b_code = 2'b10;
    req_xid    = 0;
    n_gathers  = 0;
    n_scatters = 0;
    done_snap  = '0;
    clear_req();
    for (int unsigned i = 0; i < PT_N; i++) begin
      pt_valid[i] = 1'b0;
      pt_vpn[i]   = '0;
      pt_ppn[i]   = '0;
      pt_fault[i] = 1'b0;
    end
    // Eight translated pages, plus one that the walker refuses. The mapping is not the
    // identity: a unit that skipped translation would read the alias region instead.
    for (int unsigned i = 0; i < 8; i++) begin
      pt_valid[i]  = 1'b1;
      pt_vpn[i]    = VPN_BASE + 52'(i);
      pt_ppn[i]    = PPN_BASE + 44'(i);
      pt_fault[i]  = 1'b0;
    end
    pt_valid[8] = 1'b1;
    pt_vpn[8]   = VPN_FAULT;
    pt_ppn[8]   = '0;
    pt_fault[8] = 1'b1;
  endtask

  // ---------------------------------------------------------------------------
  // Multi-pass LMUL indexed gather/scatter and masked policy (bypass environment)
  // ---------------------------------------------------------------------------
  localparam int unsigned MP_MASK = 16;
  localparam int unsigned MP_A0   = 20;   // offsets group (4 members)
  localparam int unsigned MP_D0   = 24;   // gather destination group (4 members)
  localparam int unsigned MP_O0   = 28;   // old destination group (4 members)
  localparam int unsigned MP_A2   = 44;   // LMUL2 offsets group
  localparam int unsigned MP_D2   = 40;   // LMUL2 destination group
  localparam int unsigned MP_O2   = 42;   // LMUL2 old destination group
  localparam int unsigned MP_S2   = 46;   // LMUL2 scatter data group
  localparam logic [31:0] MP_G_BASE = 32'h0000_2000;
  localparam logic [31:0] MP_M_BASE = 32'h0000_4000;
  localparam logic [31:0] MP_S_BASE = 32'h0000_3000;
  localparam logic [63:0] OLD_PAT_SHIFT = 64'hA5A5_0000_0000_0000;
  localparam logic [63:0] SCAT_PAT_SHIFT = 64'h5A5A_0000_0000_0000;

  function automatic logic mp_mask_bit(input int unsigned g);
    return (g < 200) && ((g % 3) != 0);
  endfunction

  task automatic run_multipass_bypass();
    bit ok;
    int unsigned bad, checked, ar0, aw0;
    logic [63:0] got, exp;

    // ---- LMUL4 unmasked gather, VL=300 (passes 0,1 full; pass2 partial; pass3 empty) ----
    for (int unsigned g = 0; g < 512; g++) tb_wr64(MP_G_BASE + 32'(8 * g), pat(g));
    for (int unsigned p = 0; p < 4; p++)
      for (int unsigned l = 0; l < LANES; l++)
        for (int unsigned e = 0; e < ELEMS; e++) begin
          automatic int unsigned g = p * VL_ELEMS + l * ELEMS + e;
          vrf_mem[l][MP_A0 + p][e] = 64'(8 * g);
          vrf_mem[l][MP_O0 + p][e] = 64'h0D0D_0000_0000_0000 + 64'(g);
          vrf_mem[l][MP_D0 + p][e] = UNTOUCHED;
        end
    @(negedge clk_i);
    clear_req();
    disp_req.instr         = enc_indexed(sxrv_pkg::OPC_LOAD_FP, 5'(MP_D0), 5'd0, 5'(MP_A0));
    disp_req.op            = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu            = sxrv_pkg::FU_HOLSU;
    disp_req.vtype         = 64'h0000_0000_0000_00DA; // SEW64 LMUL4 vta=1 vma=1
    disp_req.vl            = 64'd300;
    disp_req.rs1           = 64'(MP_G_BASE);
    disp_req.writes_vreg   = 1'b1;
    disp_req.uses_mask     = 1'b0;
    disp_req.idx           = 4'd1;
    disp_req.xid           = sxrv_pkg::XID_W'(req_xid);
    for (int unsigned p = 0; p < 4; p++) begin
      disp_req.pr_src2_g.r[p] = 8'(MP_A0 + p);
      disp_req.pr_dst_g.r[p]  = 8'(MP_D0 + p);
      disp_req.pr_old_g.r[p]  = 8'(MP_O0 + p);
    end
    disp_req.pr_src2_g.n = 4'd4;
    disp_req.pr_dst_g.n  = 4'd4;
    disp_req.pr_old_g.n  = 4'd4;
    disp_valid = 1'b1;
    ar0 = mon_ar_cnt;
    run_prepared(4'd1, 1'b0, ok);
    bad = 0; checked = 0;
    for (int unsigned p = 0; p < 4; p++)
      for (int unsigned l = 0; l < LANES; l++)
        for (int unsigned e = 0; e < ELEMS; e++) begin
          automatic int unsigned g = p * VL_ELEMS + l * ELEMS + e;
          exp = (g < 300) ? pat(g) : 64'hFFFF_FFFF_FFFF_FFFF;
          checked++;
          if (vrf_mem[l][MP_D0 + p][e] !== exp) begin
            bad++;
            if (bad < 4)
              $display("FAIL [env%0d] LMUL4 gather pass%0d lane%0d elem%0d got %h want %h",
                       ENV_ID, p, l, e, vrf_mem[l][MP_D0 + p][e], exp);
          end
          if (vrf_mem[l][MP_O0 + p][e] !== (64'h0D0D_0000_0000_0000 + 64'(g))) bad++;
        end
    check("LMUL4 gather multi-pass: all 512 destination elements match (300 data + 212 ones)",
          ok && !done_snap.fault && (bad == 0));
    check("LMUL4 gather issues exactly VL=300 transactions across four passes",
          (mon_ar_cnt - ar0) == 300);

    // ---- LMUL2 masked gather (vma=0 preserve, vta=1 ones), VL=200 ----
    for (int unsigned g = 0; g < 256; g++) tb_wr64(MP_M_BASE + 32'(8 * g), pat(g));
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) begin
        vrf_mem[l][MP_MASK][e] = 64'd0;
      end
    begin : seed_mask
      logic [63:0] mw [0:3];
      for (int unsigned w = 0; w < 4; w++) begin
        mw[w] = 64'd0;
        for (int unsigned b = 0; b < 64; b++)
          if (mp_mask_bit(w * 64 + b)) mw[w][b] = 1'b1;
      end
      for (int unsigned w = 0; w < 4; w++) vrf_mem[0][MP_MASK][w] = mw[w];
    end
    for (int unsigned p = 0; p < 2; p++)
      for (int unsigned l = 0; l < LANES; l++)
        for (int unsigned e = 0; e < ELEMS; e++) begin
          automatic int unsigned g = p * VL_ELEMS + l * ELEMS + e;
          vrf_mem[l][MP_A2 + p][e] = 64'(8 * g);
          vrf_mem[l][MP_D2 + p][e] = UNTOUCHED;
          vrf_mem[l][MP_O2 + p][e] = OLD_PAT_SHIFT + 64'(g);
        end
    @(negedge clk_i);
    clear_req();
    disp_req.instr         = enc_indexed_vm(sxrv_pkg::OPC_LOAD_FP, 5'(MP_D2), 5'd0,
                                            5'(MP_A2), 1'b0);
    disp_req.op            = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu            = sxrv_pkg::FU_HOLSU;
    disp_req.vtype         = 64'h0000_0000_0000_0059; // SEW64 LMUL2 vta=1 vma=0
    disp_req.vl            = 64'd200;
    disp_req.vstart        = 16'd0;
    disp_req.rs1           = 64'(MP_M_BASE);
    disp_req.writes_vreg   = 1'b1;
    disp_req.uses_mask     = 1'b1;
    disp_req.pr_mask       = 8'(MP_MASK);
    disp_req.idx           = 4'd2;
    disp_req.xid           = sxrv_pkg::XID_W'(req_xid);
    disp_req.pr_src2_g.r[0] = 8'(MP_A2);     disp_req.pr_src2_g.r[1] = 8'(MP_A2 + 1);
    disp_req.pr_dst_g.r[0]  = 8'(MP_D2);     disp_req.pr_dst_g.r[1]  = 8'(MP_D2 + 1);
    disp_req.pr_old_g.r[0]  = 8'(MP_O2);     disp_req.pr_old_g.r[1]  = 8'(MP_O2 + 1);
    disp_req.pr_src2_g.n = 4'd2; disp_req.pr_dst_g.n = 4'd2; disp_req.pr_old_g.n = 4'd2;
    disp_valid = 1'b1;
    ar0 = mon_ar_cnt;
    run_prepared(4'd2, 1'b0, ok);
    bad = 0; checked = 0;
    for (int unsigned p = 0; p < 2; p++)
      for (int unsigned l = 0; l < LANES; l++)
        for (int unsigned e = 0; e < ELEMS; e++) begin
          automatic int unsigned g = p * VL_ELEMS + l * ELEMS + e;
          if (g < 200)
            exp = mp_mask_bit(g) ? pat(g) : (OLD_PAT_SHIFT + 64'(g));
          else
            exp = 64'hFFFF_FFFF_FFFF_FFFF;
          checked++;
          if (vrf_mem[l][MP_D2 + p][e] !== exp) begin
            bad++;
            if (bad < 4)
              $display("FAIL [env%0d] masked LMUL2 gather pass%0d lane%0d elem%0d got %h want %h",
                       ENV_ID, p, l, e, vrf_mem[l][MP_D2 + p][e], exp);
          end
        end
    check("masked LMUL2 gather: cross-pass mask fetch, vma=0 preserve, vta=1 ones",
          ok && !done_snap.fault && (bad == 0) && (checked == 2 * VL_ELEMS));
    check("masked LMUL2 gather issues only active selected transactions",
          (mon_ar_cnt - ar0) == 133);

    // ---- LMUL2 masked scatter (same mask and offsets, data from a group) ----
    for (int unsigned g = 0; g < 256; g++) tb_wr64(MP_S_BASE + 32'(8 * g),
                                                    64'hC1C1_C1C1_C1C1_C1C1);
    for (int unsigned p = 0; p < 2; p++)
      for (int unsigned l = 0; l < LANES; l++)
        for (int unsigned e = 0; e < ELEMS; e++) begin
          automatic int unsigned g = p * VL_ELEMS + l * ELEMS + e;
          vrf_mem[l][MP_S2 + p][e] = SCAT_PAT_SHIFT + 64'(g);
        end
    @(negedge clk_i);
    clear_req();
    disp_req.instr         = enc_indexed_vm(sxrv_pkg::OPC_STORE_FP, 5'(MP_S2), 5'd0,
                                            5'(MP_A2), 1'b0);
    disp_req.op            = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu            = sxrv_pkg::FU_HOLSU;
    disp_req.vtype         = 64'h0000_0000_0000_0059;
    disp_req.vl            = 64'd200;
    disp_req.rs1           = 64'(MP_S_BASE);
    disp_req.writes_vreg   = 1'b0;
    disp_req.uses_mask     = 1'b1;
    disp_req.pr_mask       = 8'(MP_MASK);
    disp_req.idx           = 4'd3;
    disp_req.xid           = sxrv_pkg::XID_W'(req_xid);
    disp_req.pr_src2_g.r[0] = 8'(MP_A2);     disp_req.pr_src2_g.r[1] = 8'(MP_A2 + 1);
    disp_req.pr_old_g.r[0]  = 8'(MP_S2);     disp_req.pr_old_g.r[1]  = 8'(MP_S2 + 1);
    disp_req.pr_src2_g.n = 4'd2; disp_req.pr_old_g.n = 4'd2;
    disp_valid = 1'b1;
    aw0 = mon_aw_cnt;
    run_prepared(4'd3, 1'b1, ok);
    bad = 0; checked = 0;
    for (int unsigned g = 0; g < 256; g++) begin
      tb_rd64(MP_S_BASE + 32'(8 * g), got);
      if (g < 200)
        exp = mp_mask_bit(g) ? (SCAT_PAT_SHIFT + 64'(g)) : 64'hC1C1_C1C1_C1C1_C1C1;
      else
        exp = 64'hC1C1_C1C1_C1C1_C1C1;
      checked++;
      if (got !== exp) begin
        bad++;
        if (bad < 4)
          $display("FAIL [env%0d] masked LMUL2 scatter g=%0d got %h want %h", ENV_ID, g,
                   got, exp);
      end
    end
    check("masked LMUL2 scatter: active bytes from group data, holes/prefix untouched",
          ok && !done_snap.fault && (bad == 0) && (checked == 256));
    check("masked LMUL2 scatter issues exactly the selected writes",
          (mon_aw_cnt - aw0) == 133);
  endtask

  // ---------------------------------------------------------------------------
  // Element widths below SEW 64: SEW 8/16/32 data with matching index widths and
  // a mismatched index width (SEW32 data, 64-bit index).
  // ---------------------------------------------------------------------------
  localparam logic [31:0] SW_G = 32'h0000_5000;
  localparam logic [31:0] SW_S = 32'h0000_6000;
  localparam logic [31:0] SW_SENT = 32'hDEAD_BEEF;
  localparam logic [63:0] SW_SENT64 = 64'hDEAD_BEEF_CAFE_BABE;

  function automatic int unsigned tb_epg_shift(input int unsigned bits);
    begin
      case (bits)
        64: return 0;
        32: return 1;
        16: return 2;
        default: return 3;
      endcase
    end
  endfunction

  function automatic logic [7:0] sw_byte(input logic [31:0] addr);
    return 8'(((int'(addr) * 37) + 11) & 32'hFF);
  endfunction

  task automatic preload_sw(input logic [31:0] base, input int unsigned nbytes);
    logic [63:0] w;
    for (int unsigned q = 0; q < (nbytes / 8); q++) begin
      for (int unsigned b = 0; b < 8; b++)
        w[b*8 +: 8] = sw_byte(base + 32'(8*q + b));
      tb_wr64(base + 32'(8*q), w);
    end
  endtask

  task automatic set_vrf_elem(input int unsigned regid, input int unsigned g,
                              input int unsigned eshift, input logic [63:0] val);
    int unsigned le, lane, le_local, bits, gran, slot;
    logic [63:0] mask, old;
    begin
      le       = ELEMS << eshift;
      lane     = g / le;
      le_local = g % le;
      bits     = 64 >> eshift;
      gran     = le_local >> eshift;
      slot     = le_local & ((1 << eshift) - 1);
      mask     = (bits == 64) ? ~64'd0 : ((64'd1 << bits) - 64'd1);
      old      = vrf_mem[lane][regid][gran];
      vrf_mem[lane][regid][gran] =
          (old & ~(mask << (slot * bits))) | ((val & mask) << (slot * bits));
    end
  endtask

  function automatic logic [63:0] get_vrf_elem(input int unsigned regid,
                                               input int unsigned g,
                                               input int unsigned eshift);
    int unsigned le, lane, le_local, bits, gran, slot;
    logic [63:0] mask, v;
    begin
      le       = ELEMS << eshift;
      lane     = g / le;
      le_local = g % le;
      bits     = 64 >> eshift;
      gran     = le_local >> eshift;
      slot     = le_local & ((1 << eshift) - 1);
      mask     = (bits == 64) ? ~64'd0 : ((64'd1 << bits) - 64'd1);
      v        = vrf_mem[lane][regid][gran];
      return (v >> (slot * bits)) & mask;
    end
  endfunction

  task automatic set_idx_elem(input int unsigned regbase, input int unsigned idx_bits,
                              input int unsigned g, input logic [63:0] val);
    int unsigned shift, per_reg, ir, lg;
    begin
      shift   = tb_epg_shift(idx_bits);
      per_reg = VL_ELEMS << shift;
      ir      = g / per_reg;
      lg      = g % per_reg;
      set_vrf_elem(regbase + ir, lg, shift, val);
    end
  endtask

  task automatic run_sew_widths();
    bit ok;
    int unsigned bad, ar0, aw0;
    logic [63:0] got64;
    logic [7:0] got8, exp8;
    logic [15:0] got16, exp16;
    logic [31:0] got32, exp32, off;

    // ---- SEW32 data + 32-bit offsets: gather VL=100 over two lanes ----
    preload_sw(SW_G, 1024);
    preload_sw(SW_S, 1024);
    fill_vreg(32, SW_SENT64);
    for (int unsigned g = 0; g < 100; g++) begin
      off = 32'(((g * 37 + 5) % 256) * 4);
      set_idx_elem(40, 32, g, 64'(off));
    end
    @(negedge clk_i);
    clear_req();
    disp_req.instr       = enc_indexed_w(sxrv_pkg::OPC_LOAD_FP, 5'd32, 5'd0, 5'd40,
                                         sxrv_pkg::WIDTH_32, 1'b1);
    disp_req.op          = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu          = sxrv_pkg::FU_HOLSU;
    disp_req.vtype       = 64'h0000_0000_0000_0010; // SEW32 LMUL1 vta=0 vma=0
    disp_req.vl          = 64'd100;
    disp_req.rs1         = 64'(SW_G);
    disp_req.writes_vreg = 1'b1;
    disp_req.idx         = 4'd8;
    disp_req.xid         = sxrv_pkg::XID_W'(req_xid);
    disp_req.pr_src2_g.r[0] = 8'd40; disp_req.pr_src2_g.n = 4'd1;
    disp_req.pr_dst_g.r[0]  = 8'd32; disp_req.pr_dst_g.n  = 4'd1;
    disp_req.pr_old_g.r[0]  = 8'd32; disp_req.pr_old_g.n  = 4'd1;
    disp_req.pr_dst_g.r[1]  = 8'd32; disp_req.pr_old_g.r[1] = 8'd32;
    disp_valid = 1'b1;
    ar0 = mon_ar_cnt;
    run_prepared(4'd8, 1'b0, ok);
    bad = 0;
    for (int unsigned g = 0; g < 100; g++) begin
      automatic logic [31:0] addr = SW_G + 32'(((g * 37 + 5) % 256) * 4);
      exp32 = {sw_byte(addr + 3), sw_byte(addr + 2), sw_byte(addr + 1), sw_byte(addr)};
      if (get_vrf_elem(32, g, 1) !== 64'(exp32)) bad++;
    end
    check("SEW32 gather with 32-bit offsets fills 100 elements from two lanes",
          ok && !done_snap.fault && (bad == 0));
    check("SEW32 gather issues exactly VL transactions", (mon_ar_cnt - ar0) == 100);

    // ---- SEW32 scatter with 32-bit offsets ----
    for (int unsigned g = 0; g < 100; g++)
      set_vrf_elem(34, g, 1, 64'hA500_0000 + 64'(g));
    @(negedge clk_i);
    clear_req();
    disp_req.instr       = enc_indexed_w(sxrv_pkg::OPC_STORE_FP, 5'd34, 5'd0, 5'd40,
                                         sxrv_pkg::WIDTH_32, 1'b1);
    disp_req.op          = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu          = sxrv_pkg::FU_HOLSU;
    disp_req.vtype       = 64'h0000_0000_0000_0010;
    disp_req.vl          = 64'd100;
    disp_req.rs1         = 64'(SW_S);
    disp_req.writes_vreg = 1'b0;
    disp_req.idx         = 4'd9;
    disp_req.xid         = sxrv_pkg::XID_W'(req_xid);
    disp_req.pr_src2_g.r[0] = 8'd40; disp_req.pr_src2_g.n = 4'd1;
    disp_req.pr_old_g.r[0]  = 8'd34; disp_req.pr_old_g.n  = 4'd1;
    disp_req.pr_old_g.r[1]  = 8'd34;
    disp_valid = 1'b1;
    aw0 = mon_aw_cnt;
    run_prepared(4'd9, 1'b1, ok);
    bad = 0;
    for (int unsigned g = 0; g < 100; g++) begin
      automatic logic [31:0] addr = SW_S + 32'(((g * 37 + 5) % 256) * 4);
      exp32 = 32'hA500_0000 + 32'(g);
      for (int unsigned b = 0; b < 4; b++) begin
        tb_rd8(addr + 32'(b), got8);
        if (got8 !== exp32[b*8 +: 8]) bad++;
      end
    end
    check("SEW32 scatter with 32-bit offsets writes 100 elements byte-exact",
          ok && !done_snap.fault && (bad == 0));
    check("SEW32 scatter issues exactly VL writes", (mon_aw_cnt - aw0) == 100);

    // ---- SEW16 data + 16-bit offsets: gather and scatter VL=200 ----
    preload_sw(SW_G, 1024);
    preload_sw(SW_S, 1024);
    fill_vreg(33, SW_SENT64);
    for (int unsigned g = 0; g < 200; g++) begin
      automatic int unsigned off16 = ((g * 37 + 3) % 512) * 2;
      set_idx_elem(42, 16, g, 64'(off16));
    end
    @(negedge clk_i);
    clear_req();
    disp_req.instr       = enc_indexed_w(sxrv_pkg::OPC_LOAD_FP, 5'd33, 5'd0, 5'd42,
                                         sxrv_pkg::WIDTH_16, 1'b1);
    disp_req.op          = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu          = sxrv_pkg::FU_HOLSU;
    disp_req.vtype       = 64'h0000_0000_0000_0008; // SEW16 LMUL1
    disp_req.vl          = 64'd200;
    disp_req.rs1         = 64'(SW_G);
    disp_req.writes_vreg = 1'b1;
    disp_req.idx         = 4'd10;
    disp_req.xid         = sxrv_pkg::XID_W'(req_xid);
    disp_req.pr_src2_g.r[0] = 8'd42; disp_req.pr_src2_g.n = 4'd1;
    disp_req.pr_dst_g.r[0]  = 8'd33; disp_req.pr_dst_g.n  = 4'd1;
    disp_req.pr_old_g.r[0]  = 8'd33; disp_req.pr_old_g.n  = 4'd1;
    disp_req.pr_dst_g.r[1]  = 8'd33; disp_req.pr_old_g.r[1] = 8'd33;
    disp_valid = 1'b1;
    ar0 = mon_ar_cnt;
    run_prepared(4'd10, 1'b0, ok);
    bad = 0;
    for (int unsigned g = 0; g < 200; g++) begin
      automatic logic [31:0] addr = SW_G + 32'(((g * 37 + 3) % 512) * 2);
      exp16 = {sw_byte(addr + 1), sw_byte(addr)};
      if (get_vrf_elem(33, g, 2) !== 64'(exp16)) bad++;
    end
    check("SEW16 gather with 16-bit offsets fills 200 elements across two lanes",
          ok && !done_snap.fault && (bad == 0));
    check("SEW16 gather issues exactly VL transactions", (mon_ar_cnt - ar0) == 200);

    for (int unsigned g = 0; g < 200; g++)
      set_vrf_elem(35, g, 2, 64'h5A00 + 64'(g));
    @(negedge clk_i);
    clear_req();
    disp_req.instr       = enc_indexed_w(sxrv_pkg::OPC_STORE_FP, 5'd35, 5'd0, 5'd42,
                                         sxrv_pkg::WIDTH_16, 1'b1);
    disp_req.op          = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu          = sxrv_pkg::FU_HOLSU;
    disp_req.vtype       = 64'h0000_0000_0000_0008;
    disp_req.vl          = 64'd200;
    disp_req.rs1         = 64'(SW_S);
    disp_req.writes_vreg = 1'b0;
    disp_req.idx         = 4'd11;
    disp_req.xid         = sxrv_pkg::XID_W'(req_xid);
    disp_req.pr_src2_g.r[0] = 8'd42; disp_req.pr_src2_g.n = 4'd1;
    disp_req.pr_old_g.r[0]  = 8'd35; disp_req.pr_old_g.n  = 4'd1;
    disp_req.pr_old_g.r[1]  = 8'd35;
    disp_valid = 1'b1;
    aw0 = mon_aw_cnt;
    run_prepared(4'd11, 1'b1, ok);
    bad = 0;
    for (int unsigned g = 0; g < 200; g++) begin
      automatic logic [31:0] addr = SW_S + 32'(((g * 37 + 3) % 512) * 2);
      exp16 = 16'h5A00 + 16'(g);
      for (int unsigned b = 0; b < 2; b++) begin
        tb_rd8(addr + 32'(b), got8);
        if (got8 !== exp16[b*8 +: 8]) bad++;
      end
    end
    check("SEW16 scatter with 16-bit offsets writes 200 elements byte-exact",
          ok && !done_snap.fault && (bad == 0));
    check("SEW16 scatter issues exactly VL writes", (mon_aw_cnt - aw0) == 200);

    // ---- SEW8 data + 8-bit offsets: gather VL=300 (crosses into lane 1), scatter VL=200 ----
    preload_sw(SW_G, 256);
    preload_sw(SW_S, 256);
    fill_vreg(36, SW_SENT64);
    for (int unsigned g = 0; g < 300; g++)
      set_idx_elem(44, 8, g, 64'((g * 37 + 7) & 255));
    @(negedge clk_i);
    clear_req();
    disp_req.instr       = enc_indexed_w(sxrv_pkg::OPC_LOAD_FP, 5'd36, 5'd0, 5'd44,
                                         sxrv_pkg::WIDTH_8, 1'b1);
    disp_req.op          = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu          = sxrv_pkg::FU_HOLSU;
    disp_req.vtype       = 64'h0000_0000_0000_0000; // SEW8 LMUL1
    disp_req.vl          = 64'd300;
    disp_req.rs1         = 64'(SW_G);
    disp_req.writes_vreg = 1'b1;
    disp_req.idx         = 4'd12;
    disp_req.xid         = sxrv_pkg::XID_W'(req_xid);
    disp_req.pr_src2_g.r[0] = 8'd44; disp_req.pr_src2_g.n = 4'd1;
    disp_req.pr_dst_g.r[0]  = 8'd36; disp_req.pr_dst_g.n  = 4'd1;
    disp_req.pr_old_g.r[0]  = 8'd36; disp_req.pr_old_g.n  = 4'd1;
    disp_req.pr_dst_g.r[1]  = 8'd36; disp_req.pr_old_g.r[1] = 8'd36;
    disp_valid = 1'b1;
    ar0 = mon_ar_cnt;
    run_prepared(4'd12, 1'b0, ok);
    bad = 0;
    for (int unsigned g = 0; g < 300; g++) begin
      automatic logic [31:0] addr = SW_G + 32'((g * 37 + 7) & 255);
      if (get_vrf_elem(36, g, 3) !== {56'd0, sw_byte(addr)}) bad++;
    end
    check("SEW8 gather with 8-bit offsets fills 300 bytes across lane 0 and lane 1",
          ok && !done_snap.fault && (bad == 0));
    check("SEW8 gather issues exactly VL transactions", (mon_ar_cnt - ar0) == 300);

    for (int unsigned g = 0; g < 200; g++)
      set_vrf_elem(37, g, 3, 64'((g + 1) & 255));
    @(negedge clk_i);
    clear_req();
    disp_req.instr       = enc_indexed_w(sxrv_pkg::OPC_STORE_FP, 5'd37, 5'd0, 5'd44,
                                         sxrv_pkg::WIDTH_8, 1'b1);
    disp_req.op          = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu          = sxrv_pkg::FU_HOLSU;
    disp_req.vtype       = 64'h0000_0000_0000_0000;
    disp_req.vl          = 64'd200;
    disp_req.rs1         = 64'(SW_S);
    disp_req.writes_vreg = 1'b0;
    disp_req.idx         = 4'd13;
    disp_req.xid         = sxrv_pkg::XID_W'(req_xid);
    disp_req.pr_src2_g.r[0] = 8'd44; disp_req.pr_src2_g.n = 4'd1;
    disp_req.pr_old_g.r[0]  = 8'd37; disp_req.pr_old_g.n  = 4'd1;
    disp_req.pr_old_g.r[1]  = 8'd37;
    disp_valid = 1'b1;
    aw0 = mon_aw_cnt;
    run_prepared(4'd13, 1'b1, ok);
    bad = 0;
    for (int unsigned g = 0; g < 200; g++) begin
      automatic logic [31:0] addr = SW_S + 32'((g * 37 + 7) & 255);
      tb_rd8(addr, got8);
      if (got8 !== 8'((g + 1) & 255)) bad++;
    end
    check("SEW8 scatter with 8-bit offsets writes 200 bytes byte-exact",
          ok && !done_snap.fault && (bad == 0));
    check("SEW8 scatter issues exactly VL writes", (mon_aw_cnt - aw0) == 200);

    // ---- mismatched widths: SEW32 data, 64-bit offsets (index EMUL=2, cross-lane) ----
    preload_sw(SW_G, 512);
    preload_sw(SW_S, 512);
    fill_vreg(38, SW_SENT64);
    for (int unsigned g = 0; g < 40; g++) begin
      automatic int unsigned off32 = ((g * 17 + 3) % 128) * 4;
      set_idx_elem(46, 64, g, 64'(off32));
    end
    @(negedge clk_i);
    clear_req();
    disp_req.instr       = enc_indexed_w(sxrv_pkg::OPC_LOAD_FP, 5'd38, 5'd0, 5'd46,
                                         sxrv_pkg::WIDTH_64, 1'b1);
    disp_req.op          = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu          = sxrv_pkg::FU_HOLSU;
    disp_req.vtype       = 64'h0000_0000_0000_0010; // SEW32 LMUL1
    disp_req.vl          = 64'd40;
    disp_req.rs1         = 64'(SW_G);
    disp_req.writes_vreg = 1'b1;
    disp_req.idx         = 4'd14;
    disp_req.xid         = sxrv_pkg::XID_W'(req_xid);
    disp_req.pr_src2_g.r[0] = 8'd46; disp_req.pr_src2_g.r[1] = 8'd47;
    disp_req.pr_src2_g.n = 4'd2;
    disp_req.pr_dst_g.r[0]  = 8'd38; disp_req.pr_dst_g.n  = 4'd1;
    disp_req.pr_old_g.r[0]  = 8'd38; disp_req.pr_old_g.n  = 4'd1;
    disp_req.pr_dst_g.r[1]  = 8'd38; disp_req.pr_old_g.r[1] = 8'd38;
    disp_valid = 1'b1;
    ar0 = mon_ar_cnt;
    run_prepared(4'd14, 1'b0, ok);
    bad = 0;
    for (int unsigned g = 0; g < 40; g++) begin
      automatic logic [31:0] addr = SW_G + 32'(((g * 17 + 3) % 128) * 4);
      exp32 = {sw_byte(addr + 3), sw_byte(addr + 2), sw_byte(addr + 1), sw_byte(addr)};
      if (get_vrf_elem(38, g, 1) !== 64'(exp32)) bad++;
    end
    check("SEW32 gather with 64-bit cross-lane offsets fills 40 elements",
          ok && !done_snap.fault && (bad == 0));
    check("cross-width gather issues exactly VL transactions", (mon_ar_cnt - ar0) == 40);

    for (int unsigned g = 0; g < 40; g++)
      set_vrf_elem(39, g, 1, 64'hC300_0000 + 64'(g));
    @(negedge clk_i);
    clear_req();
    disp_req.instr       = enc_indexed_w(sxrv_pkg::OPC_STORE_FP, 5'd39, 5'd0, 5'd46,
                                         sxrv_pkg::WIDTH_64, 1'b1);
    disp_req.op          = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu          = sxrv_pkg::FU_HOLSU;
    disp_req.vtype       = 64'h0000_0000_0000_0010;
    disp_req.vl          = 64'd40;
    disp_req.rs1         = 64'(SW_S);
    disp_req.writes_vreg = 1'b0;
    disp_req.idx         = 4'd15;
    disp_req.xid         = sxrv_pkg::XID_W'(req_xid);
    disp_req.pr_src2_g.r[0] = 8'd46; disp_req.pr_src2_g.r[1] = 8'd47;
    disp_req.pr_src2_g.n = 4'd2;
    disp_req.pr_old_g.r[0]  = 8'd39; disp_req.pr_old_g.n  = 4'd1;
    disp_req.pr_old_g.r[1]  = 8'd39;
    disp_valid = 1'b1;
    aw0 = mon_aw_cnt;
    run_prepared(4'd15, 1'b1, ok);
    bad = 0;
    for (int unsigned g = 0; g < 40; g++) begin
      automatic logic [31:0] addr = SW_S + 32'(((g * 17 + 3) % 128) * 4);
      exp32 = 32'hC300_0000 + 32'(g);
      for (int unsigned b = 0; b < 4; b++) begin
        tb_rd8(addr + 32'(b), got8);
        if (got8 !== exp32[b*8 +: 8]) bad++;
      end
    end
    check("SEW32 scatter with 64-bit cross-lane offsets writes 40 elements byte-exact",
          ok && !done_snap.fault && (bad == 0));
    check("cross-width scatter issues exactly VL writes", (mon_aw_cnt - aw0) == 40);

    // ---- masked SEW8 LMUL4 gather: 4096-bit mask prefetch spans two physical lanes ----
    preload_sw(SW_G, 256);
    for (int unsigned r = 0; r < 4; r++) begin
      fill_vreg(52 + r, SW_SENT64);
      fill_vreg(56 + r, 64'd0);
    end
    fill_vreg(60, 64'd0);
    for (int unsigned g = 0; g < 200; g++) begin
      automatic int unsigned off8 = (g * 37 + 7) & 255;
      set_idx_elem(56, 8, g, 64'(off8));
      if ((g % 5) != 2)
        vrf_mem[0][60][g / 64][g % 64] = 1'b1;
    end
    @(negedge clk_i);
    clear_req();
    disp_req.instr       = enc_indexed_w(sxrv_pkg::OPC_LOAD_FP, 5'd52, 5'd0, 5'd56,
                                         sxrv_pkg::WIDTH_8, 1'b0);
    disp_req.op          = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu          = sxrv_pkg::FU_HOLSU;
    disp_req.vtype       = 64'h0000_0000_0000_0002; // SEW8 LMUL4 vta=0 vma=0
    disp_req.vl          = 64'd200;
    disp_req.rs1         = 64'(SW_G);
    disp_req.writes_vreg = 1'b1;
    disp_req.uses_mask   = 1'b1;
    disp_req.pr_mask     = 8'd60;
    disp_req.idx         = 4'd16;
    disp_req.xid         = sxrv_pkg::XID_W'(req_xid);
    for (int unsigned r = 0; r < 4; r++) begin
      disp_req.pr_src2_g.r[r] = 8'(56 + r);
      disp_req.pr_dst_g.r[r]  = 8'(52 + r);
      disp_req.pr_old_g.r[r]  = 8'(52 + r);
    end
    disp_req.pr_src2_g.n = 4'd4; disp_req.pr_dst_g.n = 4'd4; disp_req.pr_old_g.n = 4'd4;
    disp_valid = 1'b1;
    ar0 = mon_ar_cnt;
    run_prepared(4'd16, 1'b0, ok);
    begin
      int unsigned sel_n;
      sel_n = 0;
      bad = 0;
      for (int unsigned g = 0; g < 500; g++) begin
        automatic logic sel = (g < 200) && ((g % 5) != 2);
        automatic logic [63:0] sent_b = {56'd0, SW_SENT64[((g % 8) * 8) +: 8]};
        automatic logic [63:0] want = sel ? {56'd0, sw_byte(SW_G + ((g * 37 + 7) & 255))}
                                          : sent_b;
        if (sel) sel_n++;
        if (get_vrf_elem(52, g, 3) !== want) bad++;
      end
      check("masked SEW8 LMUL4 gather uses cross-lane packed v0 and preserves holes",
            ok && !done_snap.fault && (bad == 0));
      check("masked SEW8 LMUL4 gather issues only selected transactions",
            (mon_ar_cnt - ar0) == sel_n);
    end
  endtask

  // ---------------------------------------------------------------------------
  // Environment 0: bypass mode, gather and scatter byte-exact, no walker in the way
  // ---------------------------------------------------------------------------
  task automatic run_bypass();
    bit ok, quiet;
    int unsigned bad, checked, dups, total;
    logic [63:0] decoy_before;
    int unsigned ar_base, aw_base, ar_bad0, aw_bad0, inj0;

    init();

    check("the gather address vector is a permutation of 128 distinct slots",
          addrs_distinct(0) && addrs_distinct(1));
    // 36 of the 127 steps go backwards; a unit-stride unit cannot express this at all.
    check("the gather address vector is non-monotonic (the case the HBLSU cannot express)",
          descents(0) > 32);

    // ---- a gather of 128 non-monotonic addresses
    build_addr_vec(AREG_G, 0);
    for (int unsigned g = 0; g < VL_ELEMS; g++) tb_wr64(elem_pa(0, g), pat(g));
    fill_vreg(DST_G, 64'h0BAD_0BAD_0000_0000);
    clear_hits();
    ar_base = mon_ar_cnt;
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_G), 5'd0, 5'(AREG_G)), DECOY, AREG_G, DST_G,
           1'b0, sxrv_pkg::XID_W'(0), ok);
    check("gather of 128 scattered elements completes once (idx and xid echoed, no fault)",
          ok && !done_snap.fault);
    cmp_vreg(DST_G, 1'b0, bad, checked);
    check("gather result is byte-exact for all 128 elements", (bad == 0) && (checked == VL_ELEMS));
    hit_stats(dups, total);
    check("gather filled every element exactly once", (dups == 0) && (total == VL_ELEMS));

    // The same gather dispatched from the RVV indexed-load opcode instead of the OP-V
    // form: both are gathers, and sxrv_decode maps them to different ops.
    fill_vreg(DST_2, 64'h0BAD_0BAD_0000_0000);
    clear_hits();
    run_op(enc_indexed(sxrv_pkg::OPC_LOAD_FP, 5'(DST_2), 5'd0, 5'(AREG_G)), DECOY, AREG_G,
           DST_2, 1'b0, 4'd1, ok);
    cmp_vreg(DST_2, 1'b0, bad, checked);
    check("a gather from the 0x07 opcode form matches the OP-V form byte for byte",
          ok && !done_snap.fault && (bad == 0) && (checked == VL_ELEMS));

    // ---- a scatter of 128 descending addresses
    build_addr_vec(AREG_S, 1);
    build_data_vec(DREG_S, 1'b0);
    for (int unsigned g = 0; g < VL_ELEMS; g++)
      tb_wr64(elem_pa(1, g), 64'hCCCC_CCCC_CCCC_CCCC);
    fill_vreg(DECOY, DECOY_PAT);
    decoy_before = vrf_mem[0][DECOY][0];
    aw_base = mon_aw_cnt;
    run_op(enc_indexed(sxrv_pkg::OPC_STORE_FP, 5'(DECOY), 5'(AREG_S), 5'(DREG_S)), AREG_S,
           DREG_S, DECOY, 1'b1, 4'd2, ok);
    check("scatter of 128 descending elements completes once", ok && !done_snap.fault);
    cmp_mem(1, 1'b0, bad, checked);
    check("scatter is byte-exact in memory: element g lands at its own address",
          (bad == 0) && (checked == VL_ELEMS));
    check("a scatter writes no vector register (pr_dst is ignored)",
          (vrf_mem[0][DECOY][0] === decoy_before) &&
          (vrf_mem[LANES-1][DECOY][ELEMS-1] === DECOY_PAT));

    // ---- read back what the scatter wrote
    fill_vreg(DST_3, 64'h0BAD_0BAD_0000_0000);
    clear_hits();
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_3), 5'd0, 5'(AREG_S)), DECOY, AREG_S, DST_3,
           1'b0, 4'd3, ok);
    cmp_vreg(DST_3, 1'b0, bad, checked);
    check("gather of the region the scatter wrote returns the same bytes (round trip)",
          ok && !done_snap.fault && (bad == 0) && (checked == VL_ELEMS));

    // ---- the AXI shape the unit promised
    check("every AR is a one-beat, 8-byte, INCR transaction",
          (mon_ar_bad == 0) && (mon_ar_cnt - ar_base == VL_ELEMS + VL_ELEMS + VL_ELEMS));
    check("every R beat closes an open transaction and carries RLAST", mon_r_bad == 0);
    // The strobe check is not "the low eight lanes" any more: the monitor derives the
    // lane from the address each AW announced, so this is the AXI4 narrow-transfer rule
    // over every beat of the run and not one convention asserted twice.
    check("every W beat strobes the byte lane its address selects, with WLAST",
          (mon_w_bad == 0) && (mon_w_cnt - aw_base == VL_ELEMS));
    check("every B closes an AW whose beats were accepted", mon_b_bad == 0);
    check("one AXI transaction per element, for every operation",
          (mon_ar_cnt == n_gathers * VL_ELEMS) && (mon_aw_cnt == n_scatters * VL_ELEMS));
    // sxrv_axi_ram accepts one transaction at a time, so the per-lane counter can never
    // climb past one here; what this check can and does prove is that the bound is never
    // exceeded and that the credit gate does not lose an element (the transaction counts
    // above are exact).
    check("per-lane outstanding never exceeds the bound of 4",
          max_outstanding() <= OUTSTANDING);
    check("bypass mode never asks for a page walk", ptw_requests == 0);

    // ---- one lane's fill port held off: nothing may be lost or duplicated
    fill_vreg(DST_G, 64'h0BAD_0BAD_0000_0000);
    clear_hits();
    @(negedge clk_i);
    fill_ready[2] = 1'b0;
    drive_gather(DST_G, AREG_G, sxrv_pkg::OPC_OP_V, 4'd4);
    begin : bp
      bit acc;
      wait_accept(acc);
      fork
        begin
          repeat (40) @(negedge clk_i);
          fill_ready[2] = 1'b1;
        end
        begin
          wait_done(4'd4, ok);
        end
      join
      fill_ready = '1;
      req_xid    = req_xid + 1;
      n_gathers  = n_gathers + 1;
      expect_quiet(3, quiet);
      cmp_vreg(DST_G, 1'b0, bad, checked);
      hit_stats(dups, total);
      check("back-pressure on one lane's fill port loses and duplicates nothing",
            acc && ok && !done_snap.fault && (bad == 0) && (dups == 0) && (total == VL_ELEMS));
    end

    // ---- flush in the middle of a gather
    @(negedge clk_i);
    drive_gather(DST_2, AREG_G, sxrv_pkg::OPC_OP_V, 4'd5);
    begin : fl
      bit acc, idle;
      wait_accept(acc);
      repeat (6) @(negedge clk_i);
      flush = 1'b1;
      @(negedge clk_i);
      flush = 1'b0;
      req_xid = req_xid + 1;
      expect_quiet(120, quiet);
      idle = disp_ready;
      check("flush during a gather produces no completion", quiet && acc);
      check("flush leaves the unit idle (disp_ready high)", idle);
    end
    fill_vreg(DST_2, 64'h0BAD_0BAD_0000_0000);
    clear_hits();
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_2), 5'd0, 5'(AREG_G)), DECOY, AREG_G, DST_2,
           1'b0, 4'd6, ok);
    cmp_vreg(DST_2, 1'b0, bad, checked);
    check("the next gather after a flush completes byte-exact", ok && (bad == 0) &&
          (checked == VL_ELEMS));

    // ---- a dispatch that is not an indexed access faults instead of hanging
    run_op(INSTR_PLAIN_VST, AREG_G, DREG_S, DST_G, 1'b1, 4'd7, ok);
    check("a unit-stride store word dispatched here completes with fault=1",
          ok && done_snap.fault);
    check("that fault carries the instruction word in tval",
          done_snap.tval == {32'h0, INSTR_PLAIN_VST});
    check("a refused dispatch reports illegal instruction cause 2",
          done_snap.cause == 4'd2);
    check("a refused dispatch restarts at element 0",
          done_snap.vstart == 16'd0);

    // ---- misaligned indexed addresses are architectural faults (cause 4/6), not $fatal -
    // Element 13 of the gather (lane 0) and element 7 of the scatter (lane 0) are unaligned
    // to SEW 64; the reported vstart must be that element, not zero.
    build_addr_vec(AREG_G, 0);
    vrf_mem[0][AREG_G][13] = {32'h0, elem_va(0, 13) + 32'd1};
    fill_vreg(DST_G, 64'h0BAD_0BAD_0000_0000);
    ar_bad0 = mon_ar_bad;
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_G), 5'd0, 5'(AREG_G)), DECOY, AREG_G, DST_G,
           1'b0, 4'd13, ok);
    check("a misaligned gather completes with fault=1 and cause 4",
          ok && done_snap.fault && (done_snap.cause == 4'd4));
    check("the misaligned gather reports the faulting element 13 in vstart",
          done_snap.vstart == 16'd13);
    check("the misaligned gather reports the misaligned virtual address in tval",
          done_snap.tval == {32'h0, elem_va(0, 13) + 32'd1});
    check("no misaligned AR reached the bus", mon_ar_bad == ar_bad0);

    build_addr_vec(AREG_S, 1);
    build_data_vec(DREG_S, 1'b0);
    vrf_mem[0][AREG_S][7] = {32'h0, elem_va(1, 7) + 32'd2};
    aw_bad0 = mon_aw_bad;
    run_op(enc_indexed(sxrv_pkg::OPC_STORE_FP, 5'(DECOY), 5'(AREG_S), 5'(DREG_S)), AREG_S,
           DREG_S, DECOY, 1'b1, 4'd14, ok);
    check("a misaligned scatter completes with fault=1 and cause 6",
          ok && done_snap.fault && (done_snap.cause == 4'd6));
    check("the misaligned scatter reports the faulting element 7 in vstart",
          done_snap.vstart == 16'd7);
    check("the misaligned scatter reports the misaligned virtual address in tval",
          done_snap.tval == {32'h0, elem_va(1, 7) + 32'd2});
    check("no misaligned AW reached the bus", mon_aw_bad == aw_bad0);

    // ---- a bus error response becomes a precise access fault (5 load / 7 store) ----
    // RRESP SLVERR on the single beat of element 17 of a gather.
    build_addr_vec(AREG_G, 0);
    for (int unsigned g = 0; g < VL_ELEMS; g++) tb_wr64(elem_pa(0, g), pat(g));
    fill_vreg(DST_G, 64'h0BAD_0BAD_0000_0000);
    inj_r_code = 2'b10;
    inj_r_addr = elem_va(0, 17);
    inj_r_en   = 1'b1;
    inj0       = inj_r_seen;
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_G), 5'd0, 5'(AREG_G)), DECOY, AREG_G, DST_G,
           1'b0, 4'd15, ok);
    inj_r_en = 1'b0;
    check("a gather bus error completes with fault=1 and cause 5",
          ok && done_snap.fault && (done_snap.cause == 4'd5));
    check("the gather bus error reports the faulting element 17 in vstart",
          done_snap.vstart == 16'd17);
    check("the gather bus error reports the faulting address in tval",
          done_snap.tval == {32'h0, elem_va(0, 17)});
    check("the injected RRESP error was consumed on exactly one beat",
          (inj_r_seen - inj0) == 1);

    // BRESP DECERR on the single write of element 23 of a scatter.
    build_addr_vec(AREG_S, 1);
    build_data_vec(DREG_S, 1'b0);
    inj_b_code = 2'b11;
    inj_b_addr = elem_va(1, 23);
    inj_b_en   = 1'b1;
    inj0       = inj_b_seen;
    run_op(enc_indexed(sxrv_pkg::OPC_STORE_FP, 5'(DECOY), 5'(AREG_S), 5'(DREG_S)), AREG_S,
           DREG_S, DECOY, 1'b1, 4'd12, ok);
    inj_b_en = 1'b0;
    check("a scatter bus error completes with fault=1 and cause 7",
          ok && done_snap.fault && (done_snap.cause == 4'd7));
    check("the scatter bus error reports the faulting element 23 in vstart",
          done_snap.vstart == 16'd23);
    check("the scatter bus error reports the faulting address in tval",
          done_snap.tval == {32'h0, elem_va(1, 23)});
    check("the injected BRESP error was consumed on exactly one beat",
          (inj_b_seen - inj0) == 1);

    // ---- the eight byte lanes of the bus, then the two standard fields that are not
    //      the identity here: rs1 and vl
    run_lanes();
    run_base_and_vl();
  endtask

  // ---------------------------------------------------------------------------
  // X[rs1] + offset, and vl as an upper bound
  //
  // Two standard semantics the unit did not have. The offsets used to be read *as*
  // addresses, which is correct only when rs1 is zero, and vl was reported and ignored, so
  // a short operation moved the whole register. Both are silent when they are wrong: a
  // gather that ignores the base returns real data from the wrong place, and a gather that
  // ignores vl returns real data for elements the program never asked for.
  //
  // The test data is built so neither failure can pass. The offsets are the identity
  // stream 0, 8, ... 1016, the base is 56 KiB up, and address 0 of the same offsets is
  // preloaded with a word that is not a pattern, so a base-less unit reads poison. For vl
  // the destination is preloaded with a marker and elements above vl must still hold it.
  // ---------------------------------------------------------------------------
  task automatic run_base_and_vl();
    bit ok, quiet;
    int unsigned bad, checked, dups, total;
    int unsigned ar0, aw0;
    logic [63:0] got, exp;

    // ---- base + index, gather -------------------------------------------------
    for (int unsigned g = 0; g < VL_ELEMS; g++) begin
      tb_wr64(32'(8 * g), 64'hA5A5_A5A5_A5A5_A5A5);
      tb_wr64(BASE_G + 32'(8 * g), pat(g));
    end
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++)
        vrf_mem[l][AREG_B][e] = 64'((l * ELEMS + e) * 8);
    fill_vreg(DST_B, UNTOUCHED);
    clear_hits();
    ar0 = mon_ar_cnt;
    drive_base = 64'(BASE_G);
    run_op(enc_indexed(sxrv_pkg::OPC_LOAD_FP, 5'(DST_B), 5'd0, 5'(AREG_B)), DECOY, AREG_B,
           DST_B, 1'b0, 4'd20, ok);
    drive_base = '0;
    cmp_vreg(DST_B, 1'b0, bad, checked);
    if (bad != 0)
      $display("  base gather: %0d of %0d elements differ from the pattern at BASE + offset",
               bad, checked);
    check("a gather reads X[rs1] + offset, not the offset alone",
          ok && !done_snap.fault && (bad == 0) && (checked == VL_ELEMS));
    check("the based gather still issues one transaction per element",
          (mon_ar_cnt - ar0) == VL_ELEMS);

    // ---- base + index, scatter ------------------------------------------------
    build_data_vec(DREG_B, 1'b0);
    for (int unsigned g = 0; g < VL_ELEMS; g++) tb_wr64(BASE_S + 32'(8 * g), 64'hC1C1C1C1C1C1C1C1);
    aw0 = mon_aw_cnt;
    drive_base = 64'(BASE_S);
    run_op(enc_indexed(sxrv_pkg::OPC_STORE_FP, 5'(DECOY), 5'(AREG_B), 5'(DREG_B)), AREG_B,
           DREG_B, DECOY, 1'b1, 4'd21, ok);
    drive_base = '0;
    bad = 0; checked = 0;
    for (int unsigned g = 0; g < VL_ELEMS; g++) begin
      tb_rd64(BASE_S + 32'(8 * g), got);
      exp = pat(g);
      checked = checked + 1;
      if (got !== exp) bad = bad + 1;
    end
    check("a scatter writes X[rs1] + offset, not the offset alone",
          ok && !done_snap.fault && (bad == 0) && (checked == VL_ELEMS));
    check("the based scatter still issues one transaction per element",
          (mon_aw_cnt - aw0) == VL_ELEMS);

    // ---- vl is an upper bound, gather -----------------------------------------
    // vl = 40 at four lanes of 32 elements: lane 0 owns all 32, lane 1 owns 8, and lanes 2
    // and 3 own nothing at all. Forty transactions, forty fills, and 88 elements of the
    // destination that must still hold the marker.
    build_addr_vec(AREG_B, 0);
    fill_vreg(DST_V, UNTOUCHED);
    clear_hits();
    ar0 = mon_ar_cnt;
    drive_vl = 64'd40;
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_V), 5'd0, 5'(AREG_B)), DECOY, AREG_B, DST_V,
           1'b0, 4'd22, ok);
    drive_vl = 64'(VL_ELEMS);
    bad = 0; checked = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) begin
        logic [63:0] want;
        want    = ((l * ELEMS + e) < 40) ? pat(l * ELEMS + e) : UNTOUCHED;
        checked = checked + 1;
        if (vrf_mem[l][DST_V][e] !== want) bad = bad + 1;
      end
    hit_stats(dups, total);
    check("vl = 40 fetches exactly 40 elements", (mon_ar_cnt - ar0) == 40);
    check("vl = 40 fills exactly 40 elements", (total == 40) && (dups == 0));
    check("elements above vl keep their previous contents", (bad == 0) && (checked == VL_ELEMS));
    check("the short gather completes once", ok && !done_snap.fault);

    // ---- vl = 0: no transaction, no fill, still completes ----------------------
    fill_vreg(DST_V, UNTOUCHED);
    clear_hits();
    ar0 = mon_ar_cnt;
    aw0 = mon_aw_cnt;
    drive_vl = 64'd0;
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_V), 5'd0, 5'(AREG_B)), DECOY, AREG_B, DST_V,
           1'b0, 4'd23, ok);
    drive_vl = 64'(VL_ELEMS);
    hit_stats(dups, total);
    bad = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++)
        if (vrf_mem[l][DST_V][e] !== UNTOUCHED) bad = bad + 1;
    check("vl = 0 issues no transaction and fills nothing",
          ((mon_ar_cnt - ar0) == 0) && (total == 0));
    check("vl = 0 writes nothing to the destination", bad == 0);
    check("vl = 0 still completes once", ok && !done_snap.fault);

    // ---- vl is an upper bound, scatter ---------------------------------------
    // Only 40 elements are written; the rest of the region keeps its preload, which is the
    // difference between a short store and a store of the whole register.
    build_data_vec(DREG_V, 1'b1);
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++)
        vrf_mem[l][AREG_B][e] = 64'((l * ELEMS + e) * 8);
    for (int unsigned g = 0; g < VL_ELEMS; g++)
      tb_wr64(BASE_S + 32'(8 * g), 64'hC1C1C1C1C1C1C1C1);
    aw0 = mon_aw_cnt;
    drive_vl   = 64'd40;
    drive_base = 64'(BASE_S);
    run_op(enc_indexed(sxrv_pkg::OPC_STORE_FP, 5'(DECOY), 5'(AREG_B), 5'(DREG_V)), AREG_B,
           DREG_V, DECOY, 1'b1, 4'd24, ok);
    drive_vl   = 64'(VL_ELEMS);
    drive_base = '0;
    bad = 0; checked = 0;
    for (int unsigned g = 0; g < VL_ELEMS; g++) begin
      tb_rd64(BASE_S + 32'(8 * g), got);
      exp = (g < 40) ? pat2(g) : 64'hC1C1C1C1C1C1C1C1;
      checked = checked + 1;
      if (got !== exp) begin
        bad = bad + 1;
        if (bad < 6)
          $display("  short scatter mem[%h] elem %0d: got %h expected %h", BASE_S + 32'(8 * g),
                   g, got, exp);
      end
    end
    check("a short scatter issues exactly vl write transactions", (mon_aw_cnt - aw0) == 40);
    check("a short scatter writes only the elements inside vl",
          (bad == 0) && (checked == VL_ELEMS));
    check("the short scatter completes once", ok && !done_snap.fault);
  endtask

  // ---------------------------------------------------------------------------
  // The byte lanes of the bus: eight addresses covering byte offsets 0, 8, ... 56 of one
  // 64-byte bus window, gathered and scattered, then gathered again with random
  // back-pressure on the read channel. This is the direction that the unit and the memory
  // model used to agree on and nothing else did: the payload sat in lane 0 with
  // WSTRB = 8'hFF whatever the address, which is not the AXI4 narrow-transfer rule.
  //
  // The evidence is per lane, not aggregate: the returned data of a gather is compared
  // against the pattern of the lane the element's address selects, the strobes and payload
  // of every W beat are compared against the address its AW announced, and the array is
  // read back byte by byte so that the model's decode is checked as well as the unit's.
  // ---------------------------------------------------------------------------
  task automatic run_lanes();
    bit ok;
    int unsigned bad, checked, dups, total;
    int unsigned k, stall_before;

    r_stall_en = 1'b0;

    // One element per byte lane, and a different word in the next window of each block so
    // that a unit or a model which moves a whole 64-byte beat leaves a trail.
    for (k = 0; k < BUS_LANES; k++) begin
      tb_wr64(LANE_G_BASE + 32'(8 * k), lane_pat(k));
      tb_wr64(LANE_S_BASE + 32'(8 * k), 64'h5555_5555_5555_5555);
      tb_wr64(LANE_G_BASE + 32'(64 + 8 * k), NEIGHBOUR);
      tb_wr64(LANE_S_BASE + 32'(64 + 8 * k), NEIGHBOUR);
    end

    // ---- gather: every lane's payload comes back from its own lane
    build_lane_vec(AREG_L, LANE_G_BASE);
    fill_vreg(DST_L, 64'h0BAD_0BAD_0000_0000);
    clear_hits();
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_L), 5'd0, 5'(AREG_L)), DECOY, AREG_L, DST_L,
           1'b0, 4'd8, ok);
    cmp_vreg_lane(DST_L, 1'b0, bad, checked);
    hit_stats(dups, total);
    check("gather takes its payload from the byte lane the address selects, all eight",
          ok && !done_snap.fault && (bad == 0) && (checked == VL_ELEMS));
    check("the eight-lane gather lost and duplicated no element",
          (dups == 0) && (total == VL_ELEMS));
    begin : rcov
      int unsigned seen;
      seen = 0;
      for (k = 0; k < BUS_LANES; k++) if (rlane_cnt[k] != 0) seen = seen + 1;
      check($sformatf("all %0d byte lanes of the bus carried a gather address (saw %0d)",
                      BUS_LANES, seen), seen == BUS_LANES);
    end

    // ---- scatter: the strobes select each lane, and only that lane's eight bytes move
    build_lane_vec(AREG_L, LANE_S_BASE);
    build_lane_data_vec(DREG_L, 1'b1);
    run_op(enc_indexed(sxrv_pkg::OPC_STORE_FP, 5'(DECOY), 5'(AREG_L), 5'(DREG_L)), AREG_L,
           DREG_L, DECOY, 1'b1, 4'd9, ok);
    check("scatter to the eight byte lanes completes once", ok && !done_snap.fault);
    check("every W beat strobes exactly the lane its address selected", mon_w_bad == 0);
    check("no W beat drives data outside its own strobes", mon_w_data_bad == 0);
    begin : wcov
      int unsigned seen;
      seen = 0;
      for (k = 0; k < BUS_LANES; k++) if (wlane_cnt[k] != 0) seen = seen + 1;
      check($sformatf("all %0d byte lanes of the bus were strobed (saw %0d)", BUS_LANES, seen),
            seen == BUS_LANES);
    end
    // Per lane: what the master drove, what the model made of it, and what the pattern
    // said it should be. The table is printed so the evidence is in the log.
    begin : lane_table
      bit tbl;
      tbl = 1'b1;
      for (k = 0; k < BUS_LANES; k++) begin
        logic [63:0] got;
        tb_rd64(LANE_S_BASE + 32'(8 * k), got);
        $display("lane %0d: addr %h wstrb %h wdata %h -> mem %h, expected %h", k,
                 LANE_S_BASE + 32'(8 * k), wlane_strb[k], wlane_word[k], got, ~lane_pat(k));
        if (wlane_strb[k] !== lane_strb(k)) tbl = 1'b0;
        if (wlane_word[k] !== ~lane_pat(k)) tbl = 1'b0;
        if (got !== ~lane_pat(k)) tbl = 1'b0;
      end
      check("all eight lanes strobe, carry and store exactly their own element", tbl);
    end
    begin : nb
      logic [63:0] got;
      bit intact;
      intact = 1'b1;
      for (k = 0; k < BUS_LANES; k++) begin
        tb_rd64(LANE_S_BASE + 32'(64 + 8 * k), got);
        if (got !== NEIGHBOUR) intact = 1'b0;
      end
      check("a narrow scatter writes its eight bytes and leaves the next window alone",
            intact);
    end

    // ---- read the block back: the round trip is where model and unit have to agree
    fill_vreg(DST_L, 64'h0BAD_0BAD_0000_0000);
    clear_hits();
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_L), 5'd0, 5'(AREG_L)), DECOY, AREG_L, DST_L,
           1'b0, 4'd10, ok);
    cmp_vreg_lane(DST_L, 1'b1, bad, checked);
    check("gather returns what the scatter wrote, per lane (the round trip)",
          ok && !done_snap.fault && (bad == 0) && (checked == VL_ELEMS));

    // ---- the same gather with random back-pressure on the read channel
    r_stall_en  = 1'b1;
    stall_before = r_stall_cnt;
    build_lane_vec(AREG_L, LANE_G_BASE);
    fill_vreg(DST_L, 64'h0BAD_0BAD_0000_0000);
    clear_hits();
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_L), 5'd0, 5'(AREG_L)), DECOY, AREG_L, DST_L,
           1'b0, 4'd11, ok);
    r_stall_en = 1'b0;
    cmp_vreg_lane(DST_L, 1'b0, bad, checked);
    hit_stats(dups, total);
    check("a gather against random R back-pressure is byte-exact on all eight lanes",
          ok && !done_snap.fault && (bad == 0) && (checked == VL_ELEMS));
    check("random R back-pressure loses and duplicates no element",
          (dups == 0) && (total == VL_ELEMS));
    check($sformatf("the read channel really was stalled (%0d cycles of withheld beat)",
                    r_stall_cnt - stall_before), (r_stall_cnt - stall_before) > 0);
    run_multipass_bypass();
    run_sew_widths();
  endtask

  // ---------------------------------------------------------------------------
  // Multi-pass translated gather/scatter: pass 0 addresses page 0, pass 1 page 1
  // ---------------------------------------------------------------------------
  task automatic run_multipass_tlb();
    bit ok;
    int unsigned bad, n0, aw0;
    logic [63:0] got, exp;
    logic [51:0] logs [0:1];
    int unsigned logn [0:1];

    // Rebuild both translated pages (physical PH and PH+0x1000) with distinct patterns.
    for (int unsigned k = 0; k < VL_ELEMS; k++) begin
      tb_wr64(PH + 32'(8 * k), pat(k));
      tb_wr64(PH + 32'h1000 + 32'(8 * k), pat(VL_ELEMS + k));
    end

    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) begin
        automatic int unsigned loc0 = l * ELEMS + e;
        automatic int unsigned loc1 = VL_ELEMS + loc0;
        vrf_mem[l][MP_A2][e]     = 64'(8 * loc0);
        vrf_mem[l][MP_A2 + 1][e] = 64'h1000 + 64'(8 * loc0);
        vrf_mem[l][MP_D2][e]     = UNTOUCHED;
        vrf_mem[l][MP_D2 + 1][e] = UNTOUCHED;
        vrf_mem[l][MP_O2][e]     = OLD_PAT_SHIFT + 64'(loc0);
        vrf_mem[l][MP_O2 + 1][e] = OLD_PAT_SHIFT + 64'(loc1);
        vrf_mem[l][MP_S2][e]     = SCAT_PAT_SHIFT + 64'(loc0);
        vrf_mem[l][MP_S2 + 1][e] = SCAT_PAT_SHIFT + 64'(loc1);
      end

    @(negedge clk_i);
    flush = 1'b1;
    @(negedge clk_i);
    flush = 1'b0;

    // LMUL2 gather, VL=200: pass 0 translates page 0, pass 1 translates page 1.
    @(negedge clk_i);
    clear_req();
    disp_req.instr         = enc_indexed(sxrv_pkg::OPC_LOAD_FP, 5'(MP_D2), 5'd0, 5'(MP_A2));
    disp_req.op            = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu            = sxrv_pkg::FU_HOLSU;
    disp_req.vtype         = 64'h0000_0000_0000_00D9; // SEW64 LMUL2 vta=1 vma=1
    disp_req.vl            = 64'd200;
    disp_req.rs1           = 64'(VA_BASE);
    disp_req.writes_vreg   = 1'b1;
    disp_req.idx           = 4'd6;
    disp_req.xid           = sxrv_pkg::XID_W'(req_xid);
    disp_req.pr_src2_g.r[0] = 8'(MP_A2);     disp_req.pr_src2_g.r[1] = 8'(MP_A2 + 1);
    disp_req.pr_dst_g.r[0]  = 8'(MP_D2);     disp_req.pr_dst_g.r[1]  = 8'(MP_D2 + 1);
    disp_req.pr_old_g.r[0]  = 8'(MP_O2);     disp_req.pr_old_g.r[1]  = 8'(MP_O2 + 1);
    disp_req.pr_src2_g.n = 4'd2; disp_req.pr_dst_g.n = 4'd2; disp_req.pr_old_g.n = 4'd2;
    disp_valid = 1'b1;
    n0 = ptw_requests;
    run_prepared(4'd6, 1'b0, ok);
    logs[0] = VPN_BASE; logs[1] = VPN_BASE + 52'd1;
    logn[0] = 0; logn[1] = 0;
    for (int unsigned i = n0; i < ptw_requests; i++)
      for (int unsigned k = 0; k < 2; k++)
        if (ptw_log[i] == logs[k]) logn[k]++;
    check("translated LMUL2 gather completes once without fault", ok && !done_snap.fault);
    check("translated LMUL2 gather walks page 0 in pass 0 and page 1 in pass 1",
          ((ptw_requests - n0) == 2) && (logn[0] == 1) && (logn[1] == 1));
    bad = 0;
    for (int unsigned p = 0; p < 2; p++)
      for (int unsigned l = 0; l < LANES; l++)
        for (int unsigned e = 0; e < ELEMS; e++) begin
          automatic int unsigned g = p * VL_ELEMS + l * ELEMS + e;
          exp = (g < 200) ? pat(g) : 64'hFFFF_FFFF_FFFF_FFFF;
          if (vrf_mem[l][MP_D2 + p][e] !== exp) bad++;
        end
    check("translated LMUL2 gather returns both passes' translated data", bad == 0);

    // LMUL2 scatter over the warm vTLB: writes pass 0/1 translated pages, tail untouched.
    @(negedge clk_i);
    clear_req();
    disp_req.instr         = enc_indexed(sxrv_pkg::OPC_STORE_FP, 5'(MP_S2), 5'd0, 5'(MP_A2));
    disp_req.op            = sxrv_pkg::sxrv_decode(disp_req.instr).op;
    disp_req.fu            = sxrv_pkg::FU_HOLSU;
    disp_req.vtype         = 64'h0000_0000_0000_0059; // SEW64 LMUL2
    disp_req.vl            = 64'd200;
    disp_req.rs1           = 64'(VA_BASE);
    disp_req.writes_vreg   = 1'b0;
    disp_req.idx           = 4'd7;
    disp_req.xid           = sxrv_pkg::XID_W'(req_xid);
    disp_req.pr_src2_g.r[0] = 8'(MP_A2);     disp_req.pr_src2_g.r[1] = 8'(MP_A2 + 1);
    disp_req.pr_old_g.r[0]  = 8'(MP_S2);     disp_req.pr_old_g.r[1]  = 8'(MP_S2 + 1);
    disp_req.pr_src2_g.n = 4'd2; disp_req.pr_old_g.n = 4'd2;
    disp_valid = 1'b1;
    n0 = ptw_requests;
    aw0 = mon_aw_cnt;
    run_prepared(4'd7, 1'b1, ok);
    check("translated LMUL2 scatter completes once and walks its own store context",
          ok && !done_snap.fault && ((ptw_requests - n0) == 2));
    check("translated LMUL2 scatter issues exactly VL=200 writes", (mon_aw_cnt - aw0) == 200);
    bad = 0;
    for (int unsigned k = 0; k < VL_ELEMS; k++) begin
      tb_rd64(PH + 32'(8 * k), got);
      exp = SCAT_PAT_SHIFT + 64'(k);
      if (got !== exp) bad++;
      tb_rd64(PH + 32'h1000 + 32'(8 * k), got);
      exp = (k < 72) ? (SCAT_PAT_SHIFT + 64'(128 + k)) : pat(128 + k);
      if (got !== exp) bad++;
    end
    check("translated LMUL2 scatter writes every translated element and preserves tail",
          bad == 0);
  endtask

  // ---------------------------------------------------------------------------
  // Environment 1: the vTLB, the merge, the hit path, a walker fault and the flush
  // ---------------------------------------------------------------------------
  task automatic run_tlb();
    bit ok, quiet;
    int unsigned bad, checked, dups, total;
    int unsigned n0, i;
    bit all_one_page, all_mapped;

    init();

    for (int unsigned w = 0; w < 16; w++) tb_wr64(ALIAS + 32'(8 * w), 64'hEEEE_EEEE_EEEE_EEEE);

    // ---- 128 elements inside one 4 KiB page: exactly one page walk
    build_addr_vec(AREG_G, 2);
    for (int unsigned g = 0; g < VL_ELEMS; g++) tb_wr64(elem_pa(2, g), pat(g));
    fill_vreg(DST_G, 64'h0BAD_0BAD_0000_0000);
    clear_hits();
    n0 = ptw_requests;
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_G), 5'd0, 5'(AREG_G)), DECOY, AREG_G, DST_G,
           1'b0, sxrv_pkg::XID_W'(0), ok);
    check("translated gather of 128 elements completes once", ok && !done_snap.fault);
    check($sformatf("128 elements of one page merge into exactly ONE page-table request (saw %0d)",
                    ptw_requests - n0), (ptw_requests - n0) == 1);
    all_one_page = 1'b1;
    for (i = n0; i < ptw_requests; i++) if (ptw_log[i] != VPN_BASE) all_one_page = 1'b0;
    check("that single request named the page of the elements", all_one_page);
    cmp_vreg(DST_G, 1'b0, bad, checked);
    check("the walk's PPN is applied: the data came from the translated page",
          (bad == 0) && (checked == VL_ELEMS));
    begin : alias_chk
      logic [63:0] got;
      bit intact;
      intact = 1'b1;
      for (int unsigned w = 0; w < 16; w++) begin
        tb_rd64(ALIAS + 32'(8 * w), got);
        if (got !== 64'hEEEE_EEEE_EEEE_EEEE) intact = 1'b0;
      end
      check("the address the walk replaced still holds poison (translation, not aliasing)",
            intact);
    end

    // ---- a warm vTLB must not re-request the walk
    fill_vreg(DST_2, 64'h0BAD_0BAD_0000_0000);
    clear_hits();
    n0 = ptw_requests;
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_2), 5'd0, 5'(AREG_G)), DECOY, AREG_G, DST_2,
           1'b0, 4'd1, ok);
    cmp_vreg(DST_2, 1'b0, bad, checked);
    check("a vTLB hit re-requests no walk and returns the same data",
          ok && (ptw_requests == n0) && (bad == 0) && (checked == VL_ELEMS));

    // ---- eight pages, 16 elements each: one walk per page. The translations are dropped
    // first so that the count below is the eight pages and nothing from the tests above.
    @(negedge clk_i);
    flush = 1'b1;
    @(negedge clk_i);
    flush = 1'b0;
    build_addr_vec(AREG_S, 3);
    build_data_vec(DREG_S, 1'b1);                       // write pat2 over the preloaded pat
    for (int unsigned g = 0; g < VL_ELEMS; g++) tb_wr64(elem_pa(3, g), pat(g));
    n0 = ptw_requests;
    run_op(enc_indexed(sxrv_pkg::OPC_STORE_FP, 5'(DECOY), 5'(AREG_S), 5'(DREG_S)), AREG_S,
           DREG_S, DECOY, 1'b1, 4'd2, ok);
    check("translated scatter of 128 elements completes once", ok && !done_snap.fault);
    check($sformatf("128 elements over eight pages issue exactly eight page-table requests (saw %0d)",
                    ptw_requests - n0), (ptw_requests - n0) == 8);
    all_mapped = 1'b1;
    for (int unsigned page = 0; page < 8; page++) begin
      automatic int unsigned hits_for_page = 0;
      for (i = n0; i < ptw_requests; i++)
        if (ptw_log[i] == (VPN_BASE + 52'(page))) hits_for_page = hits_for_page + 1;
      if (hits_for_page != 1) all_mapped = 1'b0;
    end
    check("every one of the eight pages was requested exactly once", all_mapped);
    cmp_mem(3, 1'b1, bad, checked);
    check("translated scatter wrote the physical pages byte-exact",
          (bad == 0) && (checked == VL_ELEMS));
    begin : alias_post
      logic [63:0] got;
      bit intact;
      intact = 1'b1;
      for (int unsigned w = 0; w < 16; w++) begin
        tb_rd64(ALIAS + 32'(8 * w), got);
        if (got !== 64'hEEEE_EEEE_EEEE_EEEE) intact = 1'b0;
      end
      check("the untranslated alias is still poison after a translated scatter", intact);
    end

    // ---- a walker fault aborts the operation with the faulting virtual address in tval
    build_addr_vec(AREG_G, 4);
    n0 = ptw_requests;
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_3), 5'd0, 5'(AREG_G)), DECOY, AREG_G, DST_3,
           1'b0, 4'd3, ok);
    check("a walker fault completes the operation with fault=1", ok && done_snap.fault);
    check("the fault reports the faulting virtual byte address in tval",
          done_snap.tval == {32'h0, elem_va(4, 0)});
    check($sformatf("a faulting page issues exactly one request, not one per element (saw %0d)",
                    ptw_requests - n0), (ptw_requests - n0) == 1);
    expect_quiet(40, quiet);
    check("no second completion follows the fault", quiet);
    // The eight-page scatter overwrote the first 128 bytes of page 0, so the preload the
    // next gather compares against has to be restored first.
    for (int unsigned g = 0; g < VL_ELEMS; g++) tb_wr64(elem_pa(2, g), pat(g));
    build_addr_vec(AREG_G, 2);
    fill_vreg(DST_3, 64'h0BAD_0BAD_0000_0000);
    clear_hits();
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_3), 5'd0, 5'(AREG_G)), DECOY, AREG_G, DST_3,
           1'b0, 4'd4, ok);
    cmp_vreg(DST_3, 1'b0, bad, checked);
    check("the unit is usable after a translation fault", ok && !done_snap.fault &&
          (bad == 0) && (checked == VL_ELEMS));

    // ---- flush drops the translations, and a stalled walker still gets its one request
    @(negedge clk_i);
    flush = 1'b1;
    @(negedge clk_i);
    flush = 1'b0;
    fill_vreg(DST_G, 64'h0BAD_0BAD_0000_0000);
    clear_hits();
    n0 = ptw_requests;
    fork
      begin : stall
        wait (ptw_req_valid);
        ptw_stall = 1'b1;
        repeat (6) @(negedge clk_i);
        ptw_stall = 1'b0;
      end
      begin : gather
        wait_done_after_dispatch(DST_G, AREG_G, 4'd5, ok);
      end
    join
    cmp_vreg(DST_G, 1'b0, bad, checked);
    check($sformatf("flush invalidated the vTLB, so the next access walks again (saw %0d)",
                    ptw_requests - n0), (ptw_requests - n0) == 1);
    check("a stalled walker holds the request and loses no page",
          (ptw_bad_req == 0) && (ptw_requests - n0) == 1);
    check("the gather completes byte-exact against a stalled walker",
          ok && !done_snap.fault && (bad == 0) && (checked == VL_ELEMS));
    check("never more than one page walk is outstanding", ptw_multi == 0);
    check("every page-table request was answered", ptw_requests == ptw_responses);
    run_multipass_tlb();

    // ---- translation faults carry the right cause and the faulting element as vstart.
    // Build an offset vector whose elements are all on the mapped page except element 5,
    // which is on the page the walker refuses: the only faulting element is 5.
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) begin
        automatic int unsigned g = l * ELEMS + e;
        vrf_mem[l][AREG_G][e] = (g == 5) ? {32'h0, FAULT_PAGE + 32'(8 * 5)}
                                         : {32'h0, elem_va(2, g)};
      end
    fill_vreg(DST_3, 64'h0BAD_0BAD_0000_0000);
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_3), 5'd0, 5'(AREG_G)), DECOY, AREG_G, DST_3,
           1'b0, 4'd6, ok);
    check("a gather translation fault reports load page fault cause 13",
          ok && done_snap.fault && (done_snap.cause == 4'd13));
    check("the gather translation fault reports the faulting element 5 in vstart",
          done_snap.vstart == 16'd5);
    check("the gather translation fault reports the faulting virtual address in tval",
          done_snap.tval == {32'h0, FAULT_PAGE + 32'(8 * 5)});

    // The same shape for a scatter: element 9 is the one on the refused page, so a store
    // must report cause 15 and vstart 9 rather than the load cause 13 at element 0.
    build_data_vec(DREG_S, 1'b0);
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < ELEMS; e++) begin
        automatic int unsigned g = l * ELEMS + e;
        vrf_mem[l][AREG_G][e] = (g == 9) ? {32'h0, FAULT_PAGE + 32'(8 * 9)}
                                         : {32'h0, elem_va(2, g)};
      end
    run_op(enc_indexed(sxrv_pkg::OPC_STORE_FP, 5'(DECOY), 5'(AREG_G), 5'(DREG_S)), AREG_G,
           DREG_S, DECOY, 1'b1, 4'd7, ok);
    check("a scatter translation fault reports store page fault cause 15",
          ok && done_snap.fault && (done_snap.cause == 4'd15));
    check("the scatter translation fault reports the faulting element 9 in vstart",
          done_snap.vstart == 16'd9);
    check("the scatter translation fault reports the faulting virtual address in tval",
          done_snap.tval == {32'h0, FAULT_PAGE + 32'(8 * 9)});
  endtask

  // Dispatch + wait, split out because the stall test forks around it.
  task automatic wait_done_after_dispatch(input int unsigned dst, input int unsigned areg,
                                          input logic [sxrv_pkg::IDX_W-1:0] idx, output bit ok);
    bit acc;
    drive_gather(dst, areg, sxrv_pkg::OPC_OP_V, idx);
    wait_accept(acc);
    wait_done(idx, ok);
    ok      = ok && acc;
    req_xid = req_xid + 1;
    n_gathers = n_gathers + 1;
  endtask

  // ---------------------------------------------------------------------------
  // Environment 2: the perms field of a vTLB entry, which only matters if a walk can
  // grant less than everything
  // ---------------------------------------------------------------------------
  task automatic run_perms();
    bit ok;
    int unsigned bad, checked;
    int unsigned n0;

    init();

    build_addr_vec(AREG_G, 2);
    for (int unsigned g = 0; g < VL_ELEMS; g++) tb_wr64(elem_pa(2, g), pat(g));
    fill_vreg(DST_G, 64'h0BAD_0BAD_0000_0000);
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_G), 5'd0, 5'(AREG_G)), DECOY, AREG_G, DST_G,
           1'b0, sxrv_pkg::XID_W'(0), ok);
    check("a read-only translation still serves a gather", ok && !done_snap.fault);

    // Same page, opposite direction: the direction is part of the vTLB entry's access
    // context (in the real core the shared L2 TLB re-checks the permission for each
    // access), so the store misses once, the walker fills a read-only entry for the store
    // context, and the resulting hit denies it.
    build_data_vec(DREG_S, 1'b1);
    n0 = ptw_requests;
    run_op(enc_indexed(sxrv_pkg::OPC_STORE_FP, 5'(DECOY), 5'(AREG_G), 5'(DREG_S)), AREG_G,
           DREG_S, DECOY, 1'b1, 4'd1, ok);
    check("a scatter to a read-only translation raises a protection fault",
          ok && done_snap.fault);
    check("the protection fault on a store is a store page fault (cause 15)",
          done_snap.cause == 4'd15);
    check("the protection fault reports the denied element's virtual address",
          done_snap.tval == {32'h0, elem_va(2, 0)});
    check("the opposite-direction lookup walks once under its own context",
          ptw_requests == n0 + 1);
    // The store-context entry is now resident: the next scatter hits it and is denied
    // without another walk.
    n0 = ptw_requests;
    run_op(enc_indexed(sxrv_pkg::OPC_STORE_FP, 5'(DECOY), 5'(AREG_G), 5'(DREG_S)), AREG_G,
           DREG_S, DECOY, 1'b1, 4'd3, ok);
    check("a denied hit raises a protection fault without a page walk",
          ok && done_snap.fault && (done_snap.cause == 4'd15) && (ptw_requests == n0));
    cmp_mem(2, 1'b0, bad, checked);
    check("a denied scatter writes nothing",
          (bad == 0) && (checked == VL_ELEMS));
    fill_vreg(DST_2, 64'h0BAD_0BAD_0000_0000);
    run_op(enc_indexed(sxrv_pkg::OPC_OP_V, 5'(DST_2), 5'd0, 5'(AREG_G)), DECOY, AREG_G, DST_2,
           1'b0, 4'd2, ok);
    cmp_vreg(DST_2, 1'b0, bad, checked);
    check("the unit is usable after a protection fault",
          ok && !done_snap.fault && (bad == 0) && (checked == VL_ELEMS));
  endtask

endmodule

// ---------------------------------------------------------------------------
// Testbench top: three environments, one shared reset, one summary line.
// ---------------------------------------------------------------------------
module tb_sxrv_holsu;

  logic clk   = 1'b0;
  logic rst_n = 1'b0;

  int unsigned checks;
  int unsigned errors;

  // No timescale is declared anywhere in this file set: the unit and the memory model are
  // deliberately unit-free, and declaring one only in the testbench makes the tool report
  // a timescale mismatch per RTL module.
  always #5 clk = ~clk;

  tb_holsu_env #(
      .ENV_ID    (0),
      .BYPASS    (1'b1),
      .LATENCY   (4),
      .WALK_LAT  (12),
      .WALK_PERMS(3'b011),
      .MEM_BYTES (65536)
  ) i_env_bypass (
      .clk_i (clk),
      .rst_ni(rst_n)
  );

  tb_holsu_env #(
      .ENV_ID    (1),
      .BYPASS    (1'b0),
      .LATENCY   (28),
      .WALK_LAT  (12),
      .WALK_PERMS(3'b011),
      .MEM_BYTES (131072)
  ) i_env_tlb (
      .clk_i (clk),
      .rst_ni(rst_n)
  );

  tb_holsu_env #(
      .ENV_ID    (2),
      .BYPASS    (1'b0),
      .LATENCY   (4),
      .WALK_LAT  (8),
      .WALK_PERMS(3'b001),
      .MEM_BYTES (131072)
  ) i_env_perms (
      .clk_i (clk),
      .rst_ni(rst_n)
  );

  initial begin
    rst_n = 1'b0;
    repeat (10) @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(negedge clk);

    // Three independent environments, three parameterisations, one directed sequence each.
    fork
      i_env_bypass.run_bypass();
      i_env_tlb.run_tlb();
      i_env_perms.run_perms();
    join

    checks = i_env_bypass.checks + i_env_tlb.checks + i_env_perms.checks;
    errors = i_env_bypass.errors + i_env_tlb.errors + i_env_perms.errors;
    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "HOLSU verification failed");
    $finish;
  end

endmodule
