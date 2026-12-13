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
    parameter int unsigned ELEMS      = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned AXI_DATA_W = 512,
    parameter int unsigned AXI_ID_W   = 4,
    parameter int unsigned DISP_PORTS = sxrv_pkg::DISP_PORTS,
    parameter int unsigned NUM_FU     = sxrv_pkg::NUM_FU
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
    output logic                        empty_o,
    output logic [4:0]                  viq_count_o,
    output logic [7:0]                  free_pr_o,
    output logic                        barrier_o,
    output logic                        viq_full_o,
    output logic [31:0]                 perf_fence_stall_o,
    output logic [31:0]                 perf_accept_o,
    output logic [31:0]                 perf_dispatch_o,
    output logic [31:0]                 perf_dual_o,
    output logic [31:0]                 perf_elem_o
);

  logic        viq_full;
  logic [31:0] perf_fence_stall;
  logic        vfu_busy;

  localparam int unsigned CW = $clog2(ELEMS + 1);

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
  logic [N_LANES-1:0]                       lane_fill_en;
  logic [N_LANES-1:0][$clog2(REGS)-1:0]      lane_fill_reg;
  logic [N_LANES-1:0][$clog2(ELEMS)-1:0]    lane_fill_elem;
  logic [N_LANES-1:0][63:0]                 lane_fill_data;
  logic [N_LANES-1:0]                       lane_fill_ready;
  logic [N_LANES-1:0]                       lane_drain_en;
  logic [N_LANES-1:0][$clog2(REGS)-1:0]      lane_drain_reg;
  logic [N_LANES-1:0][$clog2(ELEMS)-1:0]    lane_drain_elem;
  logic [N_LANES-1:0][63:0]                 lane_drain_data;
  logic [N_LANES-1:0]                       lane_drain_valid;

  logic [31:0] vfu_done, vfu_elems;

  // ---------------------------------------------------------------------------
  // Blocking assignments into the unit ports are driven per port below; the array form
  // keeps the sequencer wiring readable.
  // ---------------------------------------------------------------------------
  sxrv_sequencer #(
      .DISP_PORTS (DISP_PORTS),
      .NUM_FU     (NUM_FU)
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
      .vl_valid_i     (1'b1),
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
      .disp_valid_o   (disp_valid),
      .disp_ready_i   (disp_ready),
      .disp_req_o     (disp_req),
      .disp_fire_o    (disp_fire),
      .done_valid_i   (done_valid),
      .done_i         (done),
      .dma_done_i     ('0),
      .busy_o         (busy_o),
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
      .ELEMS   (ELEMS)
  ) i_vfu (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .flush_i      (flush_i),
      .disp_valid_i (unit_valid[int'(sxrv_pkg::FU_VFU)]),
      .disp_ready_o (unit_ready[int'(sxrv_pkg::FU_VFU)]),
      .disp_req_i   (unit_req[int'(sxrv_pkg::FU_VFU)]),
      .done_valid_o (done_valid[int'(sxrv_pkg::FU_VFU)]),
      .done_o       (done[int'(sxrv_pkg::FU_VFU)]),
      .fill_en_i    (lane_fill_en),
      .fill_reg_i   (lane_fill_reg),
      .fill_elem_i  (lane_fill_elem),
      .fill_data_i  (lane_fill_data),
      .fill_ready_o (lane_fill_ready),
      .drain_en_i   (lane_drain_en),
      .drain_reg_i  (lane_drain_reg),
      .drain_elem_i (lane_drain_elem),
      .drain_valid_o(lane_drain_valid),
      .drain_data_o (lane_drain_data),
      .busy_o       (vfu_busy),
      .perf_done_o  (vfu_done),
      .perf_elems_o (vfu_elems)
  );

  // ---------------------------------------------------------------------------
  // FU_HBLSU: unit-stride load and store
  // ---------------------------------------------------------------------------
  sxrv_hblsu #(
      .LANES       (N_LANES),
      .ELEMS       (ELEMS),
      .VRF_REGS    (REGS),
      .AXI_DATA_W  (AXI_DATA_W),
      .AXI_ID_W    (AXI_ID_W)
  ) i_hblsu (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .req_valid_i  (unit_valid[int'(sxrv_pkg::FU_HBLSU)]),
      .req_ready_o  (unit_ready[int'(sxrv_pkg::FU_HBLSU)]),
      .req_i        (unit_req[int'(sxrv_pkg::FU_HBLSU)]),
      .done_valid_o (done_valid[int'(sxrv_pkg::FU_HBLSU)]),
      .done_o       (done[int'(sxrv_pkg::FU_HBLSU)]),
      .fill_en_o    (lane_fill_en),
      .fill_reg_o   (lane_fill_reg),
      .fill_elem_o  (lane_fill_elem),
      .fill_data_o  (lane_fill_data),
      .fill_ready_i (lane_fill_ready),
      .drain_en_o   (lane_drain_en),
      .drain_reg_o  (lane_drain_reg),
      .drain_elem_o (lane_drain_elem),
      .drain_data_i (lane_drain_data),   // one cycle after drain_en_o, per the VRF contract
      .axi_arid_o   (axi_arid_o),
      .axi_araddr_o (axi_araddr_o),
      .axi_arlen_o  (axi_arlen_o),
      .axi_arsize_o (axi_arsize_o),
      .axi_arburst_o(axi_arburst_o),
      .axi_arvalid_o(axi_arvalid_o),
      .axi_arready_i(axi_arready_i),
      .axi_rid_i    (axi_rid_i),
      .axi_rdata_i  (axi_rdata_i),
      .axi_rresp_i  (axi_rresp_i),
      .axi_rlast_i  (axi_rlast_i),
      .axi_rvalid_i (axi_rvalid_i),
      .axi_rready_o (axi_rready_o),
      .axi_awid_o   (axi_awid_o),
      .axi_awaddr_o (axi_awaddr_o),
      .axi_awlen_o  (axi_awlen_o),
      .axi_awsize_o (axi_awsize_o),
      .axi_awburst_o(axi_awburst_o),
      .axi_awvalid_o(axi_awvalid_o),
      .axi_awready_i(axi_awready_i),
      .axi_wdata_o  (axi_wdata_o),
      .axi_wstrb_o  (axi_wstrb_o),
      .axi_wlast_o  (axi_wlast_o),
      .axi_wvalid_o (axi_wvalid_o),
      .axi_wready_i (axi_wready_i),
      .axi_bid_i    (axi_bid_i),
      .axi_bresp_i  (axi_bresp_i),
      .axi_bvalid_i (axi_bvalid_i),
      .axi_bready_o (axi_bready_o)
  );

  // ---------------------------------------------------------------------------
  // Reserved units: MXU, SFU, HOLSU, DMA, PERM and the unassigned encodings
  //
  // They accept the operation and complete it with a fault, which the sequencer converts
  // into a precise trap. Phase 2 replaces each instance with its unit and nothing else
  // changes: the port router already names them, the completion channels already exist.
  // ---------------------------------------------------------------------------
  logic [31:0] null_done [NUM_FU];

  for (genvar f = 0; f < NUM_FU; f++) begin : gen_reserved
    if ((f != int'(sxrv_pkg::FU_VFU)) && (f != int'(sxrv_pkg::FU_HBLSU))) begin : gen_null
      sxrv_fu_null #(
          .FAULT_ON_USE (1'b1)
      ) u_null (
          .clk_i        (clk_i),
          .rst_ni       (rst_ni),
          .flush_i      (flush_i),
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

  // The VFU's busy output is a status line only: the queue knows the operation is in
  // flight because the slot is not completed yet, so nothing in the datapath consumes it.
  // synopsys translate_off
  logic unused_ok;
  assign unused_ok = &{1'b0, vfu_busy};
  // synopsys translate_on

endmodule

`endif
