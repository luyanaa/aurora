// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// SX-RV core in its Phase 1 shape: a CV-X-IF issue port, the decoupled sequencer, the lane
// array, the unit-stride loader/storer, and a 512-bit AXI4 master to memory.
//
//   CVA6 x_issue ──1/c──▶ [ sequencer: RAT + 16-entry VIQ + 2-port dispatch ]
//                                        │                    │
//                            port 0 ─────┘                    └───── port 1
//                               │                                    │
//                         [ VFU: N_LANES ]                     [ HBLSU ]
//                               │ fill / drain                      │
//                               └────────── VRF ◀───────────────────┘
//                                                                   │
//                                                              AXI4 512 b
//
// What Phase 1 wires, and what it deliberately only reserves:
//
//   FU_VFU    real: N_LANES lanes, integer ALU and the FP macro-cell.
//   FU_HBLSU  real: unit-stride load and store, 128 elements per instruction.
//   FU_MXU, FU_SFU, FU_HOLSU, FU_DMA, FU_PERM
//             reserved: sxrv_fu_null accepts the operation and returns a precise fault, so
//             the enumeration, the dispatch arbitration and the completion channels are
//             exercised end to end without pretending the units exist.
//
// Memory map note: the HBLSU is a flat AXI4 master. Address translation, the IOMMU and the
// gather/scatter path are Phase 2/3 and are absent here on purpose; the Phase 1 verification
// runs with physical addresses, which is exactly what the plan asks for ("物理地址/直通映射
// 验证数据通路").

`ifndef SXRV_CORE_SV
`define SXRV_CORE_SV

module sxrv_core #(
    parameter int unsigned N_LANES    = sxrv_pkg::SIM_LANES,
    parameter int unsigned REGS       = sxrv_pkg::VRF_REGS,
    // Elements per lane, not a free parameter: VLEN and the lane array have to agree, or a
    // vsetvli answering vlmax = 256 elements meets a register that stores 128 and loses the
    // difference silently. Eight lanes give the design point's 32 elements; the four-lane
    // simulation needs 64. The generated ELEMS_PER_LANE is the eight-lane number, which is
    // why this is derived here rather than inherited.
    parameter int unsigned ELEMS      = sxrv_pkg::VL_ELEMS / N_LANES,
    parameter int unsigned AXI_DATA_W = 512,
    parameter int unsigned AXI_ID_W   = 4,
    parameter int unsigned DISP_PORTS = sxrv_pkg::DISP_PORTS,
    parameter int unsigned NUM_FU     = sxrv_pkg::NUM_FU,
    // Where a vector operation's vl comes from. The Phase 1 bring-up shape is the side band:
    // the core takes vl_i/vtype_i from its boundary, which is what the CVA6 overlay supplies
    // and what the core testbench drives per program. Set this to 1'b0 to run the core on the
    // sequencer's own vector CSR file instead - that is the wiring a standard RVV binary needs,
    // because a vsetvli updates the CSR and nothing else, and it becomes the default as soon as
    // the overlay reads vl back from the sequencer rather than keeping its own copy.
    parameter bit          VL_FROM_PORT = 1'b1
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // ------------------------------------------------------------- CV-X-IF issue
    input  logic                        issue_valid_i,
    output logic                        issue_ready_o,
    input  logic [31:0]                 issue_instr_i,
    input  logic [sxrv_pkg::ID_W-1:0]   issue_id_i,
    output logic                        issue_accept_o,
    input  logic [63:0]                 issue_rs1_i,
    input  logic [63:0]                 issue_rs2_i,
    // Vector state sideband, captured with the instruction.
    input  logic [63:0]                 vl_i,
    input  logic [63:0]                 vtype_i,
    // ------------------------------------------------------------- kill / flush
    input  logic                        kill_valid_i,
    input  logic [sxrv_pkg::ID_W-1:0]   kill_id_i,
    input  logic                        flush_i,
    // ------------------------------------------------------------- result / fault
    output logic                        result_valid_o,
    input  logic                        result_ready_i,
    output logic [sxrv_pkg::ID_W-1:0]   result_id_o,
    output logic [63:0]                 result_data_o,
    output logic [4:0]                  result_rd_o,
    output logic                        result_we_o,
    output logic                        fault_valid_o,
    output logic [sxrv_pkg::ID_W-1:0]   fault_id_o,
    output logic [63:0]                 fault_tval_o,
    // ------------------------------------------------------------- AXI4 master
    output logic [AXI_ID_W-1:0]         axi_arid_o,
    output logic [31:0]                 axi_araddr_o,
    output logic [7:0]                  axi_arlen_o,
    output logic [2:0]                  axi_arsize_o,
    output logic [1:0]                  axi_arburst_o,
    output logic                        axi_arvalid_o,
    input  logic                        axi_arready_i,
    input  logic [AXI_ID_W-1:0]         axi_rid_i,
    input  logic [AXI_DATA_W-1:0]       axi_rdata_i,
    input  logic [1:0]                  axi_rresp_i,
    input  logic                        axi_rlast_i,
    input  logic                        axi_rvalid_i,
    output logic                        axi_rready_o,
    output logic [AXI_ID_W-1:0]         axi_awid_o,
    output logic [31:0]                 axi_awaddr_o,
    output logic [7:0]                  axi_awlen_o,
    output logic [2:0]                  axi_awsize_o,
    output logic [1:0]                  axi_awburst_o,
    output logic                        axi_awvalid_o,
    input  logic                        axi_awready_i,
    output logic [AXI_DATA_W-1:0]       axi_wdata_o,
    output logic [AXI_DATA_W/8-1:0]     axi_wstrb_o,
    output logic                        axi_wlast_o,
    output logic                        axi_wvalid_o,
    input  logic                        axi_wready_i,
    input  logic [AXI_ID_W-1:0]         axi_bid_i,
    input  logic [1:0]                  axi_bresp_i,
    input  logic                        axi_bvalid_i,
    output logic                        axi_bready_o,
    // ------------------------------------------------------------- status
    output logic                        busy_o,
    // Rounding mode for FP vector operations: the scalar `frm` CSR, supplied as a side band by
    // the CV-X-IF overlay. The vector unit does not own the CSR and must not cache it.
    input  logic [2:0]                  frm_i,
    // FP exception flags of everything retired, and the clear that software (or the overlay's
    // fflags CSR write) asserts. Sticky until cleared.
    output logic [4:0]                  fflags_o,
    input  logic                        fflags_clear_i,
    output logic                        empty_o,
    output logic [4:0]                  viq_count_o,
    output logic [7:0]                  free_pr_o,
    output logic                        barrier_o,
    output logic                        viq_full_o,
    output logic [31:0]                 perf_fence_stall_o,
    output logic [31:0]                 perf_accept_o,
    output logic [31:0]                 perf_dispatch_o,
    output logic [31:0]                 perf_dual_o,
    output logic [31:0]                 perf_elem_o,
    output logic [31:0]                 perf_compute_o,
    output logic [31:0]                 perf_stall_o
);

  logic        viq_full;
  logic [31:0] perf_fence_stall;
  logic        vfu_busy;

  // One name for the element width here too: every fill and drain path in this file carries
  // elements, and the lanes, both load/store units and the VFU all size themselves from the
  // same package constant.
  localparam int unsigned EBITS = sxrv_pkg::ELEN_BITS;

  localparam int unsigned CW = $clog2(ELEMS + 1);
  localparam int unsigned REG_W  = $clog2(REGS);
  localparam int unsigned ELEM_W = $clog2(ELEMS);

  // ---------------------------------------------------------------------------
  // Sequencer <-> units
  // ---------------------------------------------------------------------------
  logic [DISP_PORTS-1:0]   disp_valid;
  logic [DISP_PORTS-1:0]   disp_ready;
  sxrv_pkg::disp_req_t     disp_req [DISP_PORTS];
  logic [DISP_PORTS-1:0]   disp_fire;

  logic [NUM_FU-1:0]  done_valid;
  sxrv_pkg::done_t    done [NUM_FU];

  // Unit 0: VFU. Unit 1: HBLSU. Everything else is the reserved slot.
  // The single kill. The sequencer knows about its own fault recovery and the core does not,
  // so the sequencer exports it and every unit takes this instead of the external flush: a
  // unit wired to flush_i alone keeps executing through a fault, and its write-backs land on
  // physical registers that the recovery has already recycled.
  logic                                     seq_kill;

  // Store commit, routed to both memory units. Only one of them can be busy at a time, so both see the
  // same grant and each latches it only if it names the operation it holds.
  logic                                     st_commit_valid;
  logic [3:0]                               st_commit_idx;
  logic [3:0]                               st_commit_gen;

  logic [N_LANES-1:0]                       lane_fill_en;
  logic [N_LANES-1:0][$clog2(REGS)-1:0]      lane_fill_reg;
  logic [N_LANES-1:0][$clog2(ELEMS)-1:0]    lane_fill_elem;
  logic [N_LANES-1:0][EBITS-1:0]            lane_fill_data;
  logic [N_LANES-1:0][EBITS/8-1:0]          lane_fill_be;
  logic [N_LANES-1:0]                       lane_fill_ready;
  logic [N_LANES-1:0]                       lane_drain_en;
  logic [N_LANES-1:0][$clog2(REGS)-1:0]      lane_drain_reg;
  logic [N_LANES-1:0][$clog2(ELEMS)-1:0]    lane_drain_elem;
  logic [N_LANES-1:0][EBITS-1:0]            lane_drain_data;
  logic [N_LANES-1:0]                       lane_drain_valid;

  logic [31:0] vfu_done, vfu_elems, vfu_compute, vfu_stall;

  // ---------------------------------------------------------------------------
  // Blocking assignments into the unit ports are driven per port below; the array form
  // keeps the sequencer wiring readable.
  // ---------------------------------------------------------------------------
  sxrv_sequencer #(
      .DISP_PORTS (DISP_PORTS),
      .NUM_FU     (NUM_FU),
      // The architectural vector length of this instance, not of the die: VLMAX has to be what
      // the lanes can hold, or `vsetvl` returns an element count the tail of which no lane
      // addresses and the operation silently truncates.
      .VL_ELEMS   (N_LANES * ELEMS)
  ) i_seq (
      .clk_i          (clk_i),
      .rst_ni         (rst_ni),
      .issue_valid_i  (issue_valid_i),
      .issue_ready_o  (issue_ready_o),
      .issue_instr_i  (issue_instr_i),
      .issue_id_i     (issue_id_i),
      .issue_accept_o (issue_accept_o),
      .issue_rs1_i    (issue_rs1_i),
      .issue_rs2_i    (issue_rs2_i),
      .issue_rs_valid_i(1'b1),
      .vl_i           (vl_i),
      .vtype_i        (vtype_i),
      .vl_valid_i     (VL_FROM_PORT),
      .kill_valid_i   (kill_valid_i),
      .kill_id_i      (kill_id_i),
      .flush_i        (flush_i),
      .result_valid_o (result_valid_o),
      .result_ready_i (result_ready_i),
      .result_id_o    (result_id_o),
      .result_data_o  (result_data_o),
      .result_rd_o    (result_rd_o),
      .result_we_o    (result_we_o),
      .fault_valid_o  (fault_valid_o),
      .fault_id_o     (fault_id_o),
      .fault_tval_o   (fault_tval_o),
      .flush_o        (seq_kill),
      .st_commit_valid_o(st_commit_valid),
      .st_commit_idx_o (st_commit_idx),
      .st_commit_gen_o (st_commit_gen),
      .disp_valid_o   (disp_valid),
      .disp_ready_i   (disp_ready),
      .disp_req_o     (disp_req),
      .disp_fire_o    (disp_fire),
      .done_valid_i   (done_valid),
      .done_i         (done),
      .dma_done_i     ('0),
      .busy_o         (busy_o),
      .fflags_o       (fflags_o),
      .fflags_clear_i (fflags_clear_i),
      .empty_o        (empty_o),
      .full_o         (viq_full),
      .count_o        (viq_count_o),
      .free_pr_o      (free_pr_o),
      .barrier_o      (barrier_o),
      .perf_accept_o  (perf_accept_o),
      .perf_dispatch_o(perf_dispatch_o),
      .perf_dual_o    (perf_dual_o),
      .perf_fence_stall_o (perf_fence_stall)
  );

  // ---------------------------------------------------------------------------
  // Port router: the two dispatch ports are not bound to units
  //
  // The VIQ picks the two oldest ready entries that do not target the same unit, so port 0
  // may carry an HBLSU operation while port 1 carries a VFU one. A unit therefore sees the
  // request of whichever port names it, and a port is ready exactly when its unit is ready.
  // The VIQ guarantees that no two ports name the same unit in the same cycle, so the mux
  // below is an OR, not an arbiter.
  // ---------------------------------------------------------------------------
  logic                unit_valid [NUM_FU];
  logic                unit_ready [NUM_FU];
  sxrv_pkg::disp_req_t unit_req   [NUM_FU];

  always_comb begin
    for (int unsigned f = 0; f < NUM_FU; f++) begin
      logic from_p0, from_p1;
      from_p0 = (disp_req[0].fu == sxrv_pkg::fu_e'(f));
      from_p1 = (disp_req[1].fu == sxrv_pkg::fu_e'(f));
      unit_valid[f] = (disp_valid[0] && from_p0) || (disp_valid[1] && from_p1);
      unit_req[f]   = (disp_valid[0] && from_p0) ? disp_req[0] : disp_req[1];
    end
  end

  always_comb begin
    for (int unsigned p = 0; p < DISP_PORTS; p++) begin
      disp_ready[p] = unit_ready[disp_req[p].fu];
    end
  end

  // ---------------------------------------------------------------------------
  // FU_VFU: the lane array
  // ---------------------------------------------------------------------------
  sxrv_vfu #(
      .N_LANES (N_LANES),
      .REGS    (REGS),
      .ELEMS   (ELEMS),
      .EBITS   (EBITS)
  ) i_vfu (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .flush_i      (seq_kill),
      .disp_valid_i (unit_valid[int'(sxrv_pkg::FU_VFU)]),
      .disp_ready_o (unit_ready[int'(sxrv_pkg::FU_VFU)]),
      .disp_req_i   (unit_req[int'(sxrv_pkg::FU_VFU)]),
      .frm_i        (frm_i),
      .done_valid_o (done_valid[int'(sxrv_pkg::FU_VFU)]),
      .done_o       (done[int'(sxrv_pkg::FU_VFU)]),
      .fill_en_i    (lane_fill_en),
      .fill_reg_i   (lane_fill_reg),
      .fill_elem_i  (lane_fill_elem),
      .fill_data_i  (lane_fill_data),
      .fill_be_i    (lane_fill_be),
      .fill_ready_o (lane_fill_ready),
      .drain_en_i   (lane_drain_en),
      .drain_reg_i  (lane_drain_reg),
      .drain_elem_i (lane_drain_elem),
      .drain_valid_o(lane_drain_valid),
      .drain_data_o (lane_drain_data),
      .busy_o       (vfu_busy),
      .perf_done_o  (vfu_done),
      .perf_elems_o (vfu_elems),
      .perf_compute_o(vfu_compute),
      .perf_stall_o (vfu_stall)
  );

  // ---------------------------------------------------------------------------
  // Memory units: one at a time
  //
  // HBLSU (unit stride) and HOLSU (indexed) are separate units because the access patterns
  // want opposite structures (reports/03 chapter 6), but they share the lanes' single fill
  // port and single drain port, and neither of those has a retry: a fill or a drain request
  // is answered on the next cycle or the unit stalls. Rather than arbitrate the ports -
  // which would mean changing both units' contracts - the two units are serialised at the
  // dispatch stage: a memory operation is not dispatched while the other memory unit is
  // busy. The multiplexers below then have exactly one live source, which is why they are a
  // select on `holsu_busy` and not an arbiter. Multiple outstanding memory operations need
  // an MSHR and are Phase 3 work, as reports/13 section 13.8 records.
  // ---------------------------------------------------------------------------
  logic        hblsu_ready, hblsu_busy, holsu_ready, holsu_busy;
  // Neither memory unit exposes a busy flag, and neither needs to: it accepts one operation
  // at a time, so "not ready to accept" is exactly "working".
  assign hblsu_busy = !hblsu_ready;
  assign holsu_busy = !holsu_ready;
  logic [N_LANES-1:0]        hb_fill_en,  ho_fill_en;
  logic [N_LANES-1:0][REG_W-1:0] hb_fill_reg, ho_fill_reg;
  logic [N_LANES-1:0][ELEM_W-1:0] hb_fill_elem, ho_fill_elem;
  logic [N_LANES-1:0][EBITS-1:0] hb_fill_data_d, ho_fill_data_d;
  logic [N_LANES-1:0][EBITS/8-1:0] hb_fill_be_d, ho_fill_be_d;
  logic [N_LANES-1:0]        hb_drain_en, ho_drain_en;
  // The two memory units' AXI4 masters, merged onto the core's single AXI port below.
  logic [AXI_ID_W-1:0]   holsu_axi_arid,  holsu_axi_awid;
  logic [31:0]           holsu_axi_araddr, holsu_axi_awaddr;
  logic [7:0]            holsu_axi_arlen,  holsu_axi_awlen;
  logic [2:0]            holsu_axi_arsize, holsu_axi_awsize;
  logic [1:0]            holsu_axi_arburst, holsu_axi_awburst;
  logic                  holsu_axi_arvalid, holsu_axi_awvalid, holsu_axi_wvalid, holsu_axi_wlast;
  logic                  holsu_axi_rready,  holsu_axi_bready;
  logic [AXI_DATA_W-1:0] holsu_axi_wdata;
  logic [AXI_DATA_W/8-1:0] holsu_axi_wstrb;
  logic                  mem_sel_holsu;
  // HBLSU master, before the mux onto the core's AXI4 port
  logic [AXI_ID_W-1:0]     hb_axi_arid,  hb_axi_awid;
  logic [31:0]             hb_axi_araddr, hb_axi_awaddr;
  logic [7:0]              hb_axi_arlen,  hb_axi_awlen;
  logic [2:0]              hb_axi_arsize, hb_axi_awsize;
  logic [1:0]              hb_axi_arburst, hb_axi_awburst;
  logic                    hb_axi_arvalid, hb_axi_awvalid, hb_axi_wvalid, hb_axi_wlast;
  logic                    hb_axi_rready, hb_axi_bready;
  logic [AXI_DATA_W-1:0]   hb_axi_wdata;
  logic [AXI_DATA_W/8-1:0] hb_axi_wstrb;

  // Outputs the Phase 2 core does not use, kept named rather than left dangling so that the
  // lint is clean and so that connecting them later is a visible edit.
  logic [N_LANES-1:0]    holsu_drain_valid;
  logic                  holsu_ptw_req_valid;
  logic [51:0]           holsu_ptw_req_vpn;
  logic [N_LANES-1:0][REG_W-1:0] hb_drain_reg, ho_drain_reg;
  logic [N_LANES-1:0][ELEM_W-1:0] hb_drain_elem, ho_drain_elem;

  assign unit_ready[int'(sxrv_pkg::FU_HBLSU)] = hblsu_ready && !holsu_busy;
  assign unit_ready[int'(sxrv_pkg::FU_HOLSU)] = holsu_ready && !hblsu_busy;

  // One live source at a time: the unit that is busy owns the lanes' ports.
  //
  // The kill closes both ports in the cycle it arrives, and that gate belongs here rather than in
  // the units: a fill asserted in the kill cycle was computed from state that is being discarded on
  // the same edge, and the register file would have already written it. One gate at the point where
  // every port is muxed is why no unit has to be trusted with its own last-cycle suppression.
  assign lane_fill_en   = (holsu_busy ? ho_fill_en   : hb_fill_en)   & {N_LANES{!seq_kill}};
  assign lane_fill_reg  = holsu_busy ? ho_fill_reg  : hb_fill_reg;
  assign lane_fill_elem = holsu_busy ? ho_fill_elem : hb_fill_elem;
  assign lane_fill_data = holsu_busy ? ho_fill_data_d : hb_fill_data_d;
  // The strobes travel with the data: which unit is filling decides both.
  assign lane_fill_be   = holsu_busy ? ho_fill_be_d : hb_fill_be_d;
  assign lane_drain_en  = (holsu_busy ? ho_drain_en   : hb_drain_en) & {N_LANES{!seq_kill}};
  assign lane_drain_reg  = holsu_busy ? ho_drain_reg  : hb_drain_reg;
  assign lane_drain_elem = holsu_busy ? ho_drain_elem : hb_drain_elem;

  // ---------------------------------------------------------------------------
  // FU_HBLSU: unit-stride load and store
  // ---------------------------------------------------------------------------
  sxrv_hblsu #(
      .LANES       (N_LANES),
      .ELEMS       (ELEMS),
      .VRF_REGS    (REGS),
      .AXI_DATA_W  (AXI_DATA_W),
      .AXI_ID_W    (AXI_ID_W),
      .ELEM_BITS   (EBITS)
  ) i_hblsu (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .flush_i      (seq_kill),
      .st_commit_valid_i(st_commit_valid),
      .st_commit_idx_i(st_commit_idx),
      .st_commit_gen_i(st_commit_gen),
      .req_valid_i  (unit_valid[int'(sxrv_pkg::FU_HBLSU)]),
      .req_ready_o  (hblsu_ready),
      .req_i        (unit_req[int'(sxrv_pkg::FU_HBLSU)]),
      .done_valid_o (done_valid[int'(sxrv_pkg::FU_HBLSU)]),
      .done_o       (done[int'(sxrv_pkg::FU_HBLSU)]),
      .fill_en_o    (hb_fill_en),
      .fill_reg_o   (hb_fill_reg),
      .fill_elem_o  (hb_fill_elem),
      .fill_data_o  (hb_fill_data_d),
      .fill_be_o    (hb_fill_be_d),
      .fill_ready_i (lane_fill_ready),
      .drain_en_o   (hb_drain_en),
      .drain_reg_o  (hb_drain_reg),
      .drain_elem_o (hb_drain_elem),
      .drain_data_i (lane_drain_data),   // one cycle after drain_en_o, per the VRF contract
      .axi_arid_o   (hb_axi_arid),
      .axi_araddr_o (hb_axi_araddr),
      .axi_arlen_o  (hb_axi_arlen),
      .axi_arsize_o (hb_axi_arsize),
      .axi_arburst_o(hb_axi_arburst),
      .axi_arvalid_o(hb_axi_arvalid),
      .axi_arready_i(axi_arready_i),
      .axi_rid_i    (axi_rid_i),
      .axi_rdata_i  (axi_rdata_i),
      .axi_rresp_i  (axi_rresp_i),
      .axi_rlast_i  (axi_rlast_i),
      .axi_rvalid_i (axi_rvalid_i),
      .axi_rready_o (hb_axi_rready),
      .axi_awid_o   (hb_axi_awid),
      .axi_awaddr_o (hb_axi_awaddr),
      .axi_awlen_o  (hb_axi_awlen),
      .axi_awsize_o (hb_axi_awsize),
      .axi_awburst_o(hb_axi_awburst),
      .axi_awvalid_o(hb_axi_awvalid),
      .axi_awready_i(axi_awready_i),
      .axi_wdata_o  (hb_axi_wdata),
      .axi_wstrb_o  (hb_axi_wstrb),
      .axi_wlast_o  (hb_axi_wlast),
      .axi_wvalid_o (hb_axi_wvalid),
      .axi_wready_i (axi_wready_i),
      .axi_bid_i    (axi_bid_i),
      .axi_bresp_i  (axi_bresp_i),
      .axi_bvalid_i (axi_bvalid_i),
      .axi_bready_o (hb_axi_bready)
  );

  // ---------------------------------------------------------------------------
  // FU_HOLSU: indexed gather and scatter, with its own L1 vTLB
  //
  // BYPASS = 1: the Phase 2 core is physically addressed, so the walker interface is tied
  // off and the vTLB is not elaborated. When the shared L2 TLB lands (anchors B4b) these
  // ports hook to its port 2 through the small adapter sxrv_holsu's header describes, and
  // BYPASS becomes a configuration parameter rather than a constant.
  // ---------------------------------------------------------------------------
  sxrv_holsu #(
      .LANES      (N_LANES),
      .ELEMS      (ELEMS),
      .VRF_REGS   (REGS),
      .AXI_DATA_W (AXI_DATA_W),
      .AXI_ID_W   (AXI_ID_W),
      .ELEM_BITS  (EBITS),
      .BYPASS     (1'b1)
  ) i_holsu (
      .clk_i         (clk_i),
      .rst_ni        (rst_ni),
      .flush_i       (seq_kill),
      .st_commit_valid_i(st_commit_valid),
      .st_commit_idx_i(st_commit_idx),
      .st_commit_gen_i(st_commit_gen),
      .disp_valid_i  (unit_valid[int'(sxrv_pkg::FU_HOLSU)]),
      .disp_ready_o  (holsu_ready),
      .disp_req_i    (unit_req[int'(sxrv_pkg::FU_HOLSU)]),
      .done_valid_o  (done_valid[int'(sxrv_pkg::FU_HOLSU)]),
      .done_o        (done[int'(sxrv_pkg::FU_HOLSU)]),
      .fill_en_o     (ho_fill_en),
      .fill_reg_o    (ho_fill_reg),
      .fill_elem_o   (ho_fill_elem),
      .fill_data_o   (ho_fill_data_d),
      .fill_be_o     (ho_fill_be_d),
      .fill_ready_i  (lane_fill_ready),
      .drain_en_o    (ho_drain_en),
      .drain_reg_o   (ho_drain_reg),
      .drain_elem_o  (ho_drain_elem),
      .drain_valid_o (holsu_drain_valid),
      .drain_data_i  (lane_drain_data),
      .ptw_req_valid_o(holsu_ptw_req_valid),
      .ptw_req_vpn_o  (holsu_ptw_req_vpn),
      .ptw_req_ready_i(1'b0),
      .ptw_rsp_valid_i(1'b0),
      .ptw_rsp_ppn_i  ('0),
      .ptw_rsp_fault_i(1'b0),
      .axi_arid_o    (holsu_axi_arid),
      .axi_araddr_o  (holsu_axi_araddr),
      .axi_arlen_o   (holsu_axi_arlen),
      .axi_arsize_o  (holsu_axi_arsize),
      .axi_arburst_o (holsu_axi_arburst),
      .axi_arvalid_o (holsu_axi_arvalid),
      .axi_arready_i (axi_arready_i),
      .axi_rid_i     (axi_rid_i),
      .axi_rdata_i   (axi_rdata_i),
      .axi_rresp_i   (axi_rresp_i),
      .axi_rlast_i   (axi_rlast_i),
      .axi_rvalid_i  (axi_rvalid_i),
      .axi_rready_o  (holsu_axi_rready),
      .axi_awid_o    (holsu_axi_awid),
      .axi_awaddr_o  (holsu_axi_awaddr),
      .axi_awlen_o   (holsu_axi_awlen),
      .axi_awsize_o  (holsu_axi_awsize),
      .axi_awburst_o (holsu_axi_awburst),
      .axi_awvalid_o (holsu_axi_awvalid),
      .axi_awready_i (axi_awready_i),
      .axi_wdata_o   (holsu_axi_wdata),
      .axi_wstrb_o   (holsu_axi_wstrb),
      .axi_wlast_o   (holsu_axi_wlast),
      .axi_wvalid_o  (holsu_axi_wvalid),
      .axi_wready_i  (axi_wready_i),
      .axi_bid_i     (axi_bid_i),
      .axi_bresp_i   (axi_bresp_i),
      .axi_bvalid_i  (axi_bvalid_i),
      .axi_bready_o  (holsu_axi_bready)
  );

  // The two memory units share the core's single AXI4 master. Dispatch serialisation above
  // guarantees that only one of them is ever live, so the master is a mux and not an
  // arbiter: the unit that is busy owns the channel, and ownership cannot change with beats
  // in flight because a unit is not ready again until it has consumed every response of its
  // own operation. The read and write data inputs fan out to both, which is free because the
  // idle unit never asserts a ready.
  assign mem_sel_holsu = holsu_busy;

  assign axi_arid_o    = mem_sel_holsu ? holsu_axi_arid    : hb_axi_arid;
  assign axi_araddr_o  = mem_sel_holsu ? holsu_axi_araddr  : hb_axi_araddr;
  assign axi_arlen_o   = mem_sel_holsu ? holsu_axi_arlen   : hb_axi_arlen;
  assign axi_arsize_o  = mem_sel_holsu ? holsu_axi_arsize  : hb_axi_arsize;
  assign axi_arburst_o = mem_sel_holsu ? holsu_axi_arburst : hb_axi_arburst;
  assign axi_arvalid_o = mem_sel_holsu ? holsu_axi_arvalid : hb_axi_arvalid;
  assign axi_rready_o  = mem_sel_holsu ? holsu_axi_rready  : hb_axi_rready;
  assign axi_awid_o    = mem_sel_holsu ? holsu_axi_awid    : hb_axi_awid;
  assign axi_awaddr_o  = mem_sel_holsu ? holsu_axi_awaddr  : hb_axi_awaddr;
  assign axi_awlen_o   = mem_sel_holsu ? holsu_axi_awlen   : hb_axi_awlen;
  assign axi_awsize_o  = mem_sel_holsu ? holsu_axi_awsize  : hb_axi_awsize;
  assign axi_awburst_o = mem_sel_holsu ? holsu_axi_awburst : hb_axi_awburst;
  assign axi_awvalid_o = mem_sel_holsu ? holsu_axi_awvalid : hb_axi_awvalid;
  assign axi_wdata_o   = mem_sel_holsu ? holsu_axi_wdata   : hb_axi_wdata;
  assign axi_wstrb_o   = mem_sel_holsu ? holsu_axi_wstrb   : hb_axi_wstrb;
  assign axi_wlast_o   = mem_sel_holsu ? holsu_axi_wlast   : hb_axi_wlast;
  assign axi_wvalid_o  = mem_sel_holsu ? holsu_axi_wvalid  : hb_axi_wvalid;
  assign axi_bready_o  = mem_sel_holsu ? holsu_axi_bready  : hb_axi_bready;

  // ---------------------------------------------------------------------------
  // Reserved units: MXU, SFU, DMA, PERM and the unassigned encodings
  //
  // They accept the operation and complete it with a fault, which the sequencer converts
  // into a precise trap. Phase 2 replaces each instance with its unit and nothing else
  // changes: the port router already names them, the completion channels already exist.
  // ---------------------------------------------------------------------------
  logic [31:0] null_done [NUM_FU];

  for (genvar f = 0; f < NUM_FU; f++) begin : gen_reserved
    if ((f != int'(sxrv_pkg::FU_VFU)) && (f != int'(sxrv_pkg::FU_HBLSU)) &&
        (f != int'(sxrv_pkg::FU_HOLSU))) begin : gen_null
      sxrv_fu_null #(
          .FAULT_ON_USE (1'b1)
      ) u_null (
          .clk_i        (clk_i),
          .rst_ni       (rst_ni),
          .flush_i      (seq_kill),
          .disp_valid_i (unit_valid[f]),
          .disp_ready_o (unit_ready[f]),
          .disp_req_i   (unit_req[f]),
          .done_valid_o (done_valid[f]),
          .done_o       (done[f]),
          .perf_done_o  (null_done[f])
      );
    end
  end

  assign viq_full_o         = viq_full;
  assign perf_fence_stall_o = perf_fence_stall;
  assign perf_elem_o        = vfu_elems;
  assign perf_compute_o     = vfu_compute;
  assign perf_stall_o       = vfu_stall;

  // VLEN is a property of the instance, not a package constant: N_LANES x ELEMS x EBITS is what
  // this core actually holds, and the sequencer's VLMAX is taken from the same product. The
  // package's VLEN_BITS describes the die, so the check below only binds an instance that claims
  // the die's lane count - which is the configuration the header was generated for. A narrower
  // instance is legal (the testbenches run one), it simply is a smaller machine, and saying so
  // here is what stops the two descriptions from drifting apart again.
  // synopsys translate_off
  initial begin
    if ((N_LANES == sxrv_pkg::LANES) &&
        (64'(ELEMS) * 64'(EBITS) != 64'(sxrv_pkg::VRF_REG_BITS)))
      $fatal(1, "sxrv_core: %0d lanes x %0d elements x %0d bits is not the die's %0d-bit slice",
             N_LANES, ELEMS, EBITS, sxrv_pkg::VRF_REG_BITS);
    if ((64'(ELEMS) * 64'(EBITS)) % 64'(sxrv_pkg::VRF_WORD_BITS) != 0)
      $fatal(1, "sxrv_core: a %0d-bit slice is not a whole number of %0d-bit words",
             ELEMS * EBITS, sxrv_pkg::VRF_WORD_BITS);
  end
  // synopsys translate_on

  // The VFU's busy output is a status line only: the queue knows the operation is in
  // flight because the slot is not completed yet, so nothing in the datapath consumes it.
  // synopsys translate_off
  logic unused_ok;
  assign unused_ok = &{1'b0, vfu_busy};
  // synopsys translate_on

endmodule

`endif
