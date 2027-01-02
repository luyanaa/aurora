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
    // The matrix unit's tile shape. The backend defaults to the reduced 8 x 8 simulation tile;
    // exposing it here is what lets a full 32 x 32 core be elaborated and simulated with the
    // same composition as the die. AXI_DATA_W is the streaming feed's row beat width.
    parameter int unsigned MX_N       = 8,
    // Logical accumulator ids and physical SRAM home tiles of the matrix unit's tile map.
    parameter int unsigned MX_NTILES  = 8,
    parameter int unsigned MX_PHYS_TILES = 8,
    parameter int unsigned MX_EPW     = 4,
    // Translation enable, passed through to the backend. Off, the standalone core keeps the
    // physically-addressed Phase-2 behaviour for every existing testbench. On, the xlat ports
    // below are the CVA6 authority and the shared L2 TLB / PTW fabric is elaborated.
    parameter bit          XLAT_EN    = 1'b0,
    // Non-idempotent physical region, passed through to the backend/HBLSU.
    parameter logic [63:0] NONIDEM_BASE  = 64'h0,
    parameter logic [63:0] NONIDEM_LIMIT = 64'h0,
    // Where a vector operation's vl comes from. The Phase 1 bring-up shape is the side band:
    // the core takes vl_i/vtype_i from its boundary, which is what the CVA6 overlay supplies
    // and what the core testbench drives per program. Set this to 1'b0 to run the core on the
    // sequencer's own vector CSR file instead - that is the wiring a standard RVV binary needs,
    // because a vsetvli updates the CSR and nothing else, and it becomes the default as soon as
    // the overlay reads vl back from the sequencer rather than keeping its own copy.
    parameter bit          VL_FROM_PORT = 1'b1,
    // When set, the sequencer owns the vector CSRs and executes the SYSTEM CSR
    // instructions itself (the CVA6 overlay selects this).  The standalone core keeps
    // the external scalar-CSR sideband by default.
    parameter bit          CSR_INTERNAL = 1'b0,
    // SFU implementation option: PWL (path B) or MICRO (path A), default from
    // the generated design point (`SFU_MODE` generator option).
    parameter sxrv_sfu_pkg::sfu_impl_e SFU_MODE = sxrv_sfu_pkg::sfu_impl_e'(`SXRV_CFG_SFU_MODE)
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // ------------------------------------------------------------- translation authority
    input  logic                        xlat_en_i,
    input  logic [8:0]                  xlat_asid_i,
    input  logic [1:0]                  xlat_priv_i,
    input  logic                        xlat_sum_i,
    input  logic                        xlat_mxr_i,
    input  logic [43:0]                 xlat_satp_ppn_i,
    input  logic                        xlat_mode_sv39_i,
    input  logic                        sfence_valid_i,
    input  logic [8:0]                  sfence_asid_i,
    input  logic                        sfence_all_asids_i,
    input  logic                        sfence_vaddr_i,
    input  logic [63:0]                 sfence_page_i,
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
    // Architectural vstart from the scalar vector CSR file (16 bits holds VLMAX_max here).
    input  logic [15:0]                 vstart_i,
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
    output logic [3:0]                  fault_cause_o,
    output logic [15:0]                 fault_vstart_o,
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
    // ------------------------------------------------------------- AXI4 master 2: the DMA
    // The copy engine's own port, for the reason in `sxrv_backend`: a copy outlives the instruction
    // that launched it, so its traffic cannot be a share of a channel whose owner is "the busy
    // unit". A core that does not have a DMA client can leave these inputs tied off; the outputs
    // are then idle at zero.
    output logic [AXI_ID_W-1:0]         dma_arid_o,
    output logic [31:0]                 dma_araddr_o,
    output logic [7:0]                  dma_arlen_o,
    output logic [2:0]                  dma_arsize_o,
    output logic [1:0]                  dma_arburst_o,
    output logic                        dma_arvalid_o,
    input  logic                        dma_arready_i,
    input  logic [AXI_ID_W-1:0]         dma_rid_i,
    input  logic [AXI_DATA_W-1:0]       dma_rdata_i,
    input  logic [1:0]                  dma_rresp_i,
    input  logic                        dma_rlast_i,
    input  logic                        dma_rvalid_i,
    output logic                        dma_rready_o,
    output logic [AXI_ID_W-1:0]         dma_awid_o,
    output logic [31:0]                 dma_awaddr_o,
    output logic [7:0]                  dma_awlen_o,
    output logic [2:0]                  dma_awsize_o,
    output logic [1:0]                  dma_awburst_o,
    output logic                        dma_awvalid_o,
    input  logic                        dma_awready_i,
    output logic [AXI_DATA_W-1:0]       dma_wdata_o,
    output logic [AXI_DATA_W/8-1:0]     dma_wstrb_o,
    output logic                        dma_wlast_o,
    output logic                        dma_wvalid_o,
    input  logic                        dma_wready_i,
    input  logic [AXI_ID_W-1:0]         dma_bid_i,
    input  logic [1:0]                  dma_bresp_i,
    input  logic                        dma_bvalid_i,
    output logic                        dma_bready_o,
    // The completion bitmap, exported so that a system with several DMA instances or a debug
    // interface can observe it. `dma.wait` reads it inside the queue.
    output logic [sxrv_pkg::DMA_TAGS-1:0] dma_done_o,
    output logic [sxrv_pkg::DMA_TAGS-1:0] dma_fault_o,
    // ------------------------------------------------------------- status
    output logic                        busy_o,
    // Rounding mode for FP vector operations: the scalar `frm` CSR, supplied as a side band by
    // the CV-X-IF overlay. The vector unit does not own the CSR and must not cache it.
    input  logic [2:0]                  frm_i,
    // FP exception flags of everything retired, and the clear that software (or the overlay's
    // fflags CSR write) asserts. Sticky until cleared.
    output logic [4:0]                  fflags_o,
    input  logic                        fflags_clear_i,
    // Fixed-point rounding mode side band (scalar vxrm CSR) and sticky vxsat accumulator.
    input  logic [1:0]                  vxrm_i,
    output logic                        vxsat_o,
    input  logic                        vxsat_clear_i,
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
    output logic [31:0]                 perf_stall_o,
    output logic [31:0]                 perf_bridge_busy_o,
    output logic [31:0]                 perf_bridge_fill_stall_o,
    output logic [31:0]                 perf_bridge_drain_stall_o,
    output logic [31:0]                 perf_bridge_copy_cycles_o,
    output logic [31:0]                 perf_bridge_lsu_conflict_o,
    output logic [31:0]                 perf_bridge_bytes_o,
    output logic [31:0]                 perf_mask_ops_o,
    output logic [31:0]                 perf_mask_hits_o,
    output logic [31:0]                 perf_mask_windows_o,
    output logic [31:0]                 perf_mask_busy_o,
    output logic [31:0]                 perf_mask_inval_o,
    output logic [31:0]                 perf_mask_drain_conflict_o,
    output logic [31:0]                 perf_mask_drain_mem_conflict_o,
    output logic [31:0]                 perf_mask_dispatch_stall_o,
    output logic [31:0]                 perf_engine_sfu_conflict_o,
    output logic [31:0]                 perf_narrow_sfu_conflict_o,
    // Per-unit busy-cycle attribution for the Attention/RVV path. `rvv_active_elem`
    // and `vrf_bank_stall` are the existing `perf_compute_o` and `perf_stall_o`
    // counters; the outputs below add the original issue/policy/wait terms.
    output logic [31:0]                 perf_issued_granules_o,
    output logic [31:0]                 perf_masked_elem_o,
    output logic [31:0]                 perf_tail_cycles_o,
    output logic [31:0]                 perf_reduce_cycles_o,
    output logic [31:0]                 perf_perm_cycles_o,
    output logic [31:0]                 perf_seg_reduce_cycles_o,
    output logic [31:0]                 perf_seg_broadcast_cycles_o,
    output logic [31:0]                 perf_layout_gather_cycles_o,
    output logic [31:0]                 perf_layout_slide_cycles_o,
    output logic [31:0]                 perf_old_vd_fetch_cycles_o,
    output logic [31:0]                 perf_perm_source_wait_o,
    output logic [31:0]                 perf_perm_writeback_wait_o,
    output logic [31:0]                 perf_viq_raw_stall_o,
    output logic [31:0]                 perf_sfu_wait_cycles_o,
    output logic [31:0]                 perf_mxu_wait_rvv_o
);

  logic        viq_full;
  logic [31:0] perf_fence_stall;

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
  // The committed map's image, forwarded with the kill: a lane's readiness table needs to know which
  // registers still hold architectural contents after a squash, and after the first rename that set
  // is no longer "the first ARCH_VREGS indices".
  logic [sxrv_pkg::VRF_PHYS_SIM-1:0]        seq_arch_bm;
  logic                                     seq_pr_free_valid, seq_pr_alloc_valid;
  logic [sxrv_pkg::PR_BITS-1:0]             seq_pr_free_id, seq_pr_alloc_id;

  // The commit grant, routed to every unit that can write architectural state the pipeline cannot
  // undo: the two memory units (a store) and the matrix unit (a drain of the accumulator tile). Each
  // latches it only if it names the operation that unit holds, so one level serves all three and no
  // unit has to know which of the others is busy.
  // The DMA's completion bitmap and its retirement: the unit sets a bit, the queue's `dma.wait`
  // consumes it. Both are levels, so an instruction that waits long after the copy still sees it.
  logic [sxrv_pkg::DMA_TAGS-1:0]            dma_done, dma_fault, dma_kind, dma_ack;
  logic [sxrv_pkg::DMA_TAGS-1:0]            mxwait_ack;
  assign dma_done_o  = dma_done;
  assign dma_fault_o = dma_fault;
  logic                                     st_commit_valid;
  logic [sxrv_pkg::IDX_W-1:0]               st_commit_idx;
  logic [sxrv_pkg::XID_W-1:0]               st_commit_xid;
  // The post-retire publication for the accumulator tile map: the same instruction retired in
  // program order. Only the matrix unit consumes it.
  logic                                     ret_commit_valid;
  logic [sxrv_pkg::IDX_W-1:0]               ret_commit_idx;
  logic [sxrv_pkg::XID_W-1:0]               ret_commit_xid;
  // Matrix-stream group status into the VIQ and the retirement observation back to the group
  // manager. Both are internal to the core composition; the CVA6 shim ties the status zero.
  sxrv_pkg::mxstream_status_t               mxstream_status [sxrv_pkg::DMA_TAGS];
  logic                                     ret_stream_valid, ret_stream_abort;
  logic [2:0]                               ret_stream_tag;

  // ---------------------------------------------------------------------------
  // Blocking assignments into the unit ports are driven per port below; the array form
  // keeps the sequencer wiring readable.
  // ---------------------------------------------------------------------------
  /* verilator lint_off UNUSEDSIGNAL */
  logic [1:0] seq_vxrm_csr;
  logic       seq_retire_done_valid;
  logic [sxrv_pkg::ID_W-1:0] seq_retire_done_id;
  /* verilator lint_on UNUSEDSIGNAL */
  sxrv_sequencer #(
      .DISP_PORTS (DISP_PORTS),
      .NUM_FU     (NUM_FU),
      // The architectural vector length of this instance, not of the die: VLMAX has to be what
      // the lanes can hold, or `vsetvl` returns an element count the tail of which no lane
      // addresses and the operation silently truncates.
      .VL_ELEMS   (N_LANES * ELEMS),
      .CSR_INTERNAL(CSR_INTERNAL)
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
      // Standalone core: no scalar commit stage; the sequencer parameter
      // COMMIT_HEAD_GATE defaults to 0, so these are intentionally unused.
      .commit_head_cvxif_i(1'b0),
      .commit_head_id_i   ('0),
      .hold_i         (1'b0),
      .vl_i           (vl_i),
      .vtype_i        (vtype_i),
      .vl_valid_i     (VL_FROM_PORT),
      .vstart_i       (vstart_i),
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
      .fault_cause_o  (fault_cause_o),
      .fault_vstart_o (fault_vstart_o),
      .retire_done_valid_o(seq_retire_done_valid),
      .retire_done_id_o   (seq_retire_done_id),
      .flush_o        (seq_kill),
      .arch_bm_o      (seq_arch_bm),
      .st_commit_valid_o(st_commit_valid),
      .st_commit_idx_o (st_commit_idx),
      .st_commit_xid_o (st_commit_xid),
      .ret_commit_valid_o(ret_commit_valid),
      .ret_commit_idx_o (ret_commit_idx),
      .ret_commit_xid_o (ret_commit_xid),
      .disp_valid_o   (disp_valid),
      .disp_ready_i   (disp_ready),
      .disp_req_o     (disp_req),
      .disp_fire_o    (disp_fire),
      .done_valid_i   (done_valid),
      .done_i         (done),
      .dma_done_i     (dma_done),
      .dma_fault_i    (dma_fault),
      .dma_kind_i     (dma_kind),
      .mxstream_status_i(mxstream_status),
      .dma_ack_o      (dma_ack),
      .mxwait_ack_o   (mxwait_ack),
      .ret_stream_valid_o(ret_stream_valid),
      .ret_stream_abort_o(ret_stream_abort),
      .ret_stream_tag_o  (ret_stream_tag),
      .busy_o         (busy_o),
      .fflags_o       (fflags_o),
      .fflags_clear_i (fflags_clear_i),
      .vxsat_o        (vxsat_o),
      .vxsat_clear_i  (vxsat_clear_i),
      .vxrm_o         (seq_vxrm_csr),
      .empty_o        (empty_o),
      .full_o         (viq_full),
      .count_o        (viq_count_o),
      .free_pr_o      (free_pr_o),
      .pr_free_valid_o(seq_pr_free_valid),
      .pr_free_id_o   (seq_pr_free_id),
      .pr_alloc_valid_o(seq_pr_alloc_valid),
      .pr_alloc_id_o  (seq_pr_alloc_id),
      .barrier_o      (barrier_o),
      .perf_accept_o  (perf_accept_o),
      .perf_dispatch_o(perf_dispatch_o),
      .perf_dual_o    (perf_dual_o),
      .perf_fence_stall_o (perf_fence_stall),
      .perf_viq_raw_stall_o(perf_viq_raw_stall_o)
  );

  // ---------------------------------------------------------------------------
  // The backend, in one instance
  //
  // Everything downstream of the queue - the port router, the lanes, both memory units, the
  // reserved nulls and the AXI4 master - is sxrv_backend, because a CVA6 build instantiates the
  // same module: the sequencer there belongs to the CV-X-IF shim inside the core (patch 0004),
  // and the units are still the SoC's. This file is the composition, not a second copy.
  // ---------------------------------------------------------------------------
  sxrv_backend #(
      .N_LANES    (N_LANES),
      .REGS       (REGS),
      .ELEMS      (ELEMS),
      .AXI_DATA_W (AXI_DATA_W),
      .AXI_ID_W   (AXI_ID_W),
      .DISP_PORTS (DISP_PORTS),
      .NUM_FU     (NUM_FU),
      .MX_N       (MX_N),
      .MX_NTILES  (MX_NTILES),
      .MX_PHYS_TILES (MX_PHYS_TILES),
      .MX_EPW     (MX_EPW),
      .SFU_MODE   (SFU_MODE),
      .XLAT_EN    (XLAT_EN),
      .NONIDEM_BASE (NONIDEM_BASE),
      .NONIDEM_LIMIT(NONIDEM_LIMIT)
  ) i_backend (
      .clk_i             (clk_i),
      .rst_ni            (rst_ni),
      .xlat_en_i         (xlat_en_i),
      .xlat_asid_i       (xlat_asid_i),
      .xlat_priv_i       (xlat_priv_i),
      .xlat_sum_i        (xlat_sum_i),
      .xlat_mxr_i        (xlat_mxr_i),
      .xlat_satp_ppn_i   (xlat_satp_ppn_i),
      .xlat_mode_sv39_i  (xlat_mode_sv39_i),
      .sfence_valid_i    (sfence_valid_i),
      .sfence_asid_i     (sfence_asid_i),
      .sfence_all_asids_i(sfence_all_asids_i),
      .sfence_vaddr_i    (sfence_vaddr_i),
      .sfence_page_i     (sfence_page_i),
      .disp_valid_i      (disp_valid),
      .disp_ready_o      (disp_ready),
      .disp_req_i        (disp_req),
      .done_valid_o      (done_valid),
      .done_o            (done),
      .kill_i            (seq_kill),
      .arch_bm_i         (seq_arch_bm),
      .st_commit_valid_i (st_commit_valid),
      .st_commit_idx_i   (st_commit_idx),
      .st_commit_xid_i   (st_commit_xid),
      .ret_commit_valid_i(ret_commit_valid),
      .ret_commit_idx_i  (ret_commit_idx),
      .ret_commit_xid_i  (ret_commit_xid),
      .mxstream_status_o(mxstream_status),
      .mxwait_ack_i      (mxwait_ack),
      .ret_stream_valid_i(ret_stream_valid),
      .ret_stream_abort_i(ret_stream_abort),
      .ret_stream_tag_i  (ret_stream_tag),
      .axi_arid_o        (axi_arid_o),
      .axi_araddr_o      (axi_araddr_o),
      .axi_arlen_o       (axi_arlen_o),
      .axi_arsize_o      (axi_arsize_o),
      .axi_arburst_o     (axi_arburst_o),
      .axi_arvalid_o     (axi_arvalid_o),
      .axi_arready_i     (axi_arready_i),
      .axi_rid_i         (axi_rid_i),
      .axi_rdata_i       (axi_rdata_i),
      .axi_rresp_i       (axi_rresp_i),
      .axi_rlast_i       (axi_rlast_i),
      .axi_rvalid_i      (axi_rvalid_i),
      .axi_rready_o      (axi_rready_o),
      .axi_awid_o        (axi_awid_o),
      .axi_awaddr_o      (axi_awaddr_o),
      .axi_awlen_o       (axi_awlen_o),
      .axi_awsize_o      (axi_awsize_o),
      .axi_awburst_o     (axi_awburst_o),
      .axi_awvalid_o     (axi_awvalid_o),
      .axi_awready_i     (axi_awready_i),
      .axi_wdata_o       (axi_wdata_o),
      .axi_wstrb_o       (axi_wstrb_o),
      .axi_wlast_o       (axi_wlast_o),
      .axi_wvalid_o      (axi_wvalid_o),
      .axi_wready_i      (axi_wready_i),
      .axi_bid_i         (axi_bid_i),
      .axi_bresp_i       (axi_bresp_i),
      .axi_bvalid_i      (axi_bvalid_i),
      .axi_bready_o      (axi_bready_o),
      .dma_arid_o        (dma_arid_o),
      .dma_araddr_o      (dma_araddr_o),
      .dma_arlen_o       (dma_arlen_o),
      .dma_arsize_o      (dma_arsize_o),
      .dma_arburst_o     (dma_arburst_o),
      .dma_arvalid_o     (dma_arvalid_o),
      .dma_arready_i     (dma_arready_i),
      .dma_rid_i         (dma_rid_i),
      .dma_rdata_i       (dma_rdata_i),
      .dma_rresp_i       (dma_rresp_i),
      .dma_rlast_i       (dma_rlast_i),
      .dma_rvalid_i      (dma_rvalid_i),
      .dma_rready_o      (dma_rready_o),
      .dma_awid_o        (dma_awid_o),
      .dma_awaddr_o      (dma_awaddr_o),
      .dma_awlen_o       (dma_awlen_o),
      .dma_awsize_o      (dma_awsize_o),
      .dma_awburst_o     (dma_awburst_o),
      .dma_awvalid_o     (dma_awvalid_o),
      .dma_awready_i     (dma_awready_i),
      .dma_wdata_o       (dma_wdata_o),
      .dma_wstrb_o       (dma_wstrb_o),
      .dma_wlast_o       (dma_wlast_o),
      .dma_wvalid_o      (dma_wvalid_o),
      .dma_wready_i      (dma_wready_i),
      .dma_bid_i         (dma_bid_i),
      .dma_bresp_i       (dma_bresp_i),
      .dma_bvalid_i      (dma_bvalid_i),
      .dma_bready_o      (dma_bready_o),
      .dma_done_o        (dma_done),
      .dma_fault_o       (dma_fault),
      .dma_kind_o        (dma_kind),
      .dma_ack_i         (dma_ack),
      .frm_i             (frm_i),
      .vxrm_i            (CSR_INTERNAL ? seq_vxrm_csr : vxrm_i),
      .pr_free_valid_i   (seq_pr_free_valid),
      .pr_free_id_i      (seq_pr_free_id),
      .pr_alloc_valid_i  (seq_pr_alloc_valid),
      .pr_alloc_id_i     (seq_pr_alloc_id),
      .perf_elem_o       (perf_elem_o),
      .perf_compute_o    (perf_compute_o),
      .perf_stall_o      (perf_stall_o),
      .perf_bridge_busy_o(perf_bridge_busy_o),
      .perf_bridge_fill_stall_o(perf_bridge_fill_stall_o),
      .perf_bridge_drain_stall_o(perf_bridge_drain_stall_o),
      .perf_bridge_copy_cycles_o(perf_bridge_copy_cycles_o),
      .perf_bridge_lsu_conflict_o(perf_bridge_lsu_conflict_o),
      .perf_bridge_bytes_o(perf_bridge_bytes_o),
      .perf_mask_ops_o   (perf_mask_ops_o),
      .perf_mask_hits_o  (perf_mask_hits_o),
      .perf_mask_windows_o(perf_mask_windows_o),
      .perf_mask_busy_o  (perf_mask_busy_o),
      .perf_mask_inval_o (perf_mask_inval_o),
      .perf_mask_drain_conflict_o(perf_mask_drain_conflict_o),
      .perf_mask_drain_mem_conflict_o(perf_mask_drain_mem_conflict_o),
      .perf_mask_dispatch_stall_o(perf_mask_dispatch_stall_o),
      .perf_engine_sfu_conflict_o(perf_engine_sfu_conflict_o),
      .perf_narrow_sfu_conflict_o(perf_narrow_sfu_conflict_o),
      .perf_issued_granules_o(perf_issued_granules_o),
      .perf_masked_elem_o(perf_masked_elem_o),
      .perf_tail_cycles_o(perf_tail_cycles_o),
      .perf_reduce_cycles_o(perf_reduce_cycles_o),
      .perf_perm_cycles_o(perf_perm_cycles_o),
      .perf_seg_reduce_cycles_o(perf_seg_reduce_cycles_o),
      .perf_seg_broadcast_cycles_o(perf_seg_broadcast_cycles_o),
      .perf_layout_gather_cycles_o(perf_layout_gather_cycles_o),
      .perf_layout_slide_cycles_o(perf_layout_slide_cycles_o),
      .perf_old_vd_fetch_cycles_o(perf_old_vd_fetch_cycles_o),
      .perf_perm_source_wait_o(perf_perm_source_wait_o),
      .perf_perm_writeback_wait_o(perf_perm_writeback_wait_o),
      .perf_sfu_wait_cycles_o(perf_sfu_wait_cycles_o),
      .perf_mxu_wait_rvv_o(perf_mxu_wait_rvv_o)
  );

  assign viq_full_o         = viq_full;
  assign perf_fence_stall_o = perf_fence_stall;

endmodule

`endif
