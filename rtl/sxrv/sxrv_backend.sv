// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The SX-RV execution backend: everything downstream of the sequencer.
//
//   disp port 0/1 ──▶ [ port router ] ──▶ VFU (N_LANES) / HBLSU / HOLSU / reserved nulls
//                          │                          │
//                          ▼                          ▼
//                     done channels            VRF fill / drain
//                                                     │
//                                                AXI4 master
//
// Why this is a module and not the bottom half of sxrv_core
// ---------------------------------------------------------
// The sequencer has two possible owners. In a standalone build (sxrv_core, the unit
// testbenches) the core owns it: one module, one clock, one issue port. In a CVA6 build the
// sequencer belongs to the CV-X-IF shim inside core/cva6.sv (overlay/patches/0004), because a
// coprocessor that answers CV-X-IF from outside the core cannot be given a flush or a
// committed (vtype, vl) sideband - the core's ports stop at the shim. The units, the register
// file and the memory are the SoC's on either side of that line.
//
// So this module is the SoC's half: it takes the two dispatch ports, the completion channels,
// the commit grant and the single kill, and owns nothing else. sxrv_core is then the
// composition - sequencer plus this - and both builds run the same backend RTL rather than a
// testbench model of it.
//
// The kill is a port and not the external flush
// ---------------------------------------------
// A unit wired to a top-level flush alone keeps executing through a sequencer-internal fault
// recovery, and its write-backs land on physical registers the recovery has already recycled.
// The sequencer therefore exports one kill (flush, fault recovery, commit kill) and every unit
// takes that. In a CVA6 build the shim supplies it from the same place.

`ifndef SXRV_BACKEND_SV
`define SXRV_BACKEND_SV

module sxrv_backend #(
    parameter int unsigned N_LANES    = sxrv_pkg::SIM_LANES,
    parameter int unsigned REGS       = sxrv_pkg::VRF_REGS,
    // Elements per lane, not a free parameter: the lane array and the register file have to
    // agree, or a vsetvli answering vlmax = 256 elements meets a register that stores 128 and
    // loses the difference silently.
    parameter int unsigned ELEMS      = sxrv_pkg::VL_ELEMS / N_LANES,
    parameter int unsigned AXI_DATA_W = 512,
    parameter int unsigned AXI_ID_W   = 4,
    // Outstanding gathered elements per lane. A parameter of the unit already; exposed here because
    // the only way to price the depth is to build the same kernel at several of them (reports/15
    // section 15.88). LANES*HOLSU_OUTSTANDING is the unit's whole credit pool.
    parameter int unsigned HOLSU_OUTSTANDING = 4,
    // Translation enable. Off, the backend is the physically-addressed Phase-2 master and
    // HOLSU keeps its BYPASS form. On, the shared L2 TLB, the Sv39 PTW and HOLSU's vTLB are
    // elaborated and fed from the CVA6 authority ports below.
    parameter bit          XLAT_EN  = 1'b0,
    // Non-idempotent physical region (device / MMIO) handed to the HBLSU. Disabled with zero
    // limit; the SoC declares its device window and the predicate is evaluated on the physical
    // address the HBLSU carries, not on the untranslated virtual address.
    parameter logic [63:0] NONIDEM_BASE  = 64'h0,
    parameter logic [63:0] NONIDEM_LIMIT = 64'h0,
    parameter int unsigned DISP_PORTS = sxrv_pkg::DISP_PORTS,
    parameter int unsigned NUM_FU     = sxrv_pkg::NUM_FU,
    // The matrix unit's tile, rows and columns. 8 here and 32 in the die: a 32 x 32 array is
    // 1 024 FEDPs and 493 MB of generated C++, which every bench in `make sim` would pay for a
    // unit no test yet exercises arithmetically. The shape is the block's parameter, so the two
    // ends are the same RTL - `make mx-elab` builds the 32 x 32 and `make sim-mx` the small one
    // (reports/16 section 16.6). Raising this is one line at the instantiation.
    parameter int unsigned MX_N       = 8,
    // Logical accumulator ids and physical SRAM home tiles. NTILES > PHYS_TILES selects the
    // decoupled accumulator map; the defaults keep the legacy 8-id identity configuration.
    parameter int unsigned MX_NTILES  = 8,
    parameter int unsigned MX_PHYS_TILES = 8,
    // Elements per word the array is built for: 4 is FP8/INT8, and a format that packs fewer
    // per word (bf16 at 2, tf32 at 1) leaves the spare slots zeroed by the unpack.
    parameter int unsigned MX_EPW     = 4,
    // SFU implementation option: PWL (path B, concurrent with VFU) or MICRO
    // (path A, serialised with VFU because the lane FP macro is shared). The
    // default follows the generated design point (`SFU_MODE` config knob).
    parameter sxrv_sfu_pkg::sfu_impl_e SFU_MODE = sxrv_sfu_pkg::sfu_impl_e'(`SXRV_CFG_SFU_MODE)
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // ------------------------------------------------------------- translation authority
    // Supplied by the scalar core (CVA6 overlay patch 0005); read only, never re-derived here.
    // xlat_en_i is the effective data-access translation bit (MPRV/M-mode resolved),
    // xlat_priv_i is the effective data privilege, and xlat_asid_i is the low 9 bits of the
    // 16-bit satp.ASID the implementation's translation cache carries.
    input  logic                        xlat_en_i,
    input  logic [8:0]                  xlat_asid_i,
    input  logic [1:0]                  xlat_priv_i,
    input  logic                        xlat_sum_i,
    input  logic                        xlat_mxr_i,
    input  logic [43:0]                 xlat_satp_ppn_i,
    input  logic                        xlat_mode_sv39_i,
    // sfence.vma is a whole-cache pulse from the scalar core; the selective fields are here so
    // the cache's own selective matching is wired and testable, tied to all-ASID from CVA6.
    input  logic                        sfence_valid_i,
    input  logic [8:0]                  sfence_asid_i,
    input  logic                        sfence_all_asids_i,
    input  logic                        sfence_vaddr_i,
    input  logic [63:0]                 sfence_page_i,
    // ------------------------------------------------------------- dispatch side
    input  logic [DISP_PORTS-1:0]       disp_valid_i,
    output logic [DISP_PORTS-1:0]       disp_ready_o,
    input  sxrv_pkg::disp_req_t         disp_req_i [DISP_PORTS],
    output logic [NUM_FU-1:0]           done_valid_o,
    output sxrv_pkg::done_t             done_o [NUM_FU],
    // The single kill, from whichever module owns the sequencer.
    input  logic                        kill_i,
    // The committed map's image, which the lanes' readiness tables sample in the kill cycle: see
    // sxrv_groupscore's flush_map_i. It travels with the kill because it is the same event.
    input  logic [sxrv_pkg::VRF_PHYS_SIM-1:0] arch_bm_i,
    // Commit grant, latched by every unit that writes state the pipeline cannot undo - the two memory
    // units for a store and the matrix unit for a drain - against (idx, xid).
    input  logic                        st_commit_valid_i,
    input  logic [sxrv_pkg::IDX_W-1:0]  st_commit_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0]  st_commit_xid_i,
    // Post-retire publication for the matrix unit's accumulator tile map. The pre-retire grant
    // above releases a store; this later event says the retired accumulator's pending version is
    // now architectural (reports/16 section 16.19.3). Only the MXU consumes it.
    input  logic                        ret_commit_valid_i,
    input  logic [sxrv_pkg::IDX_W-1:0]  ret_commit_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0]  ret_commit_xid_i,
    // Matrix-stream group status for the sequencer's VIQ, plus the retirement observation that
    // advances a stream's consume sequence (success) or aborts its slot (consumer fault).
    output sxrv_pkg::mxstream_status_t mxstream_status_o [sxrv_pkg::DMA_TAGS],
    input  logic [sxrv_pkg::DMA_TAGS-1:0] mxwait_ack_i,
    input  logic                        ret_stream_valid_i,
    input  logic                        ret_stream_abort_i,
    input  logic [2:0]                  ret_stream_tag_i,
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
    // ------------------------------------------------------------- AXI4 master 2: the DMA's own port
    // A second master, not a third user of the first. Every other unit in this file is dispatched
    // and answers in the cycle its operation ends, which is what lets one channel be a mux whose
    // owner is "whichever unit is busy". A copy is not that: it outlives the instruction that
    // started it, it is not dispatched for its beats, and a mux that switched mid-burst would
    // corrupt both streams. Reports/16 section 16.8.7 prices the two options and this is the one it
    // argues for - the fabric sees two masters and the width of the operand feed never enters it.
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
    // The completion bitmap and its retirement, which belong to the queue and not to the unit: a
    // `dma.wait` is an instruction whose whole behaviour is this handshake, and the queue is where
    // an instruction waits (reports/16 section 16.11).
    output logic [sxrv_pkg::DMA_TAGS-1:0] dma_done_o,
    output logic [sxrv_pkg::DMA_TAGS-1:0] dma_fault_o,
    output logic [sxrv_pkg::DMA_TAGS-1:0] dma_kind_o,
    input  logic [sxrv_pkg::DMA_TAGS-1:0] dma_ack_i,
    // Rounding mode for FP vector operations: the scalar `frm` CSR, supplied as a side band.
    // The vector unit does not own the CSR and must not cache it.
    input  logic [2:0]                  frm_i,
    input  logic [1:0]                  vxrm_i,
    // Physical-register release/reuse events for mask-cache invalidation.
    input  logic                        pr_free_valid_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_free_id_i,
    input  logic                        pr_alloc_valid_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_alloc_id_i,
    // ------------------------------------------------------------- counters
    output logic [31:0]                 perf_elem_o,
    output logic [31:0]                 perf_compute_o,
    output logic [31:0]                 perf_stall_o,
    // VMRB bridge observation counters. `perf_bridge_lsu_conflict_o` is counted at the dispatch
    // gate where a memory-unit offer and a bridge offer exclude each other: a cycle where either
    // side is valid and blocked by the other owner.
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
    // Masked-kernel contention counters (real-kernel statistics, section 21.23).
    output logic [31:0]                 perf_mask_drain_conflict_o,
    output logic [31:0]                 perf_mask_drain_mem_conflict_o,
    output logic [31:0]                 perf_mask_dispatch_stall_o,
    output logic [31:0]                 perf_engine_sfu_conflict_o,
    output logic [31:0]                 perf_narrow_sfu_conflict_o,
    // Per-unit busy-cycle attribution (RVV granules/mask/tail, cross-lane engines,
    // SFU occupancy, and MXU/VMRB transfers waiting on RVV).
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
    output logic [31:0]                 perf_sfu_wait_cycles_o,
    output logic [31:0]                 perf_mxu_wait_rvv_o
);

  // Every fill and drain path in this file carries elements, and the lanes, both load/store
  // units and the VFU all size themselves from the same package constant.
  localparam int unsigned EBITS = sxrv_pkg::ELEN_BITS;
  // The store drain is a read, one element per request. The fill port is a whole beat: FILL_BITS
  // below, stated once because every fill path in this file ends at it.

  localparam int unsigned REG_W  = $clog2(REGS);
  localparam int unsigned ELEM_W = $clog2(ELEMS);

  // The memory port is one bus beat wide, which is the number reports/15 section 15.50 measured the
  // bus delivering per cycle and the port absorbing over four. It is stated once here and derived
  // everywhere else from the lane's own ELEM_BITS.
  localparam int unsigned FILL_GRANS = sxrv_pkg::VRF_FILL_GRANS;
  localparam int unsigned FILL_BITS  = FILL_GRANS * EBITS;
  // The shared one-entry mask cache holds one pass of the widest width the VFU
  // fetches (SEW 8 at LMUL=1); the SFU reads the SEW-32 pass, which is the low
  // N_LANES*2*ELEMS bits of that same entry.
  localparam int unsigned MC_BITS      = N_LANES * sxrv_pkg::MAX_EPG * ELEMS;
  localparam int unsigned SFU_MC_BITS  = N_LANES * 2 * ELEMS;
  logic [N_LANES-1:0]                       lane_fill_en;
  logic [N_LANES-1:0][REG_W-1:0]            lane_fill_reg;
  logic [N_LANES-1:0][ELEM_W-1:0]           lane_fill_elem;
  logic [N_LANES-1:0][FILL_BITS-1:0]        lane_fill_data;
  logic [N_LANES-1:0][FILL_BITS/8-1:0]      lane_fill_be;
  logic [N_LANES-1:0]                       lane_fill_ready;
  logic [N_LANES-1:0]                       lane_drain_en;
  logic [N_LANES-1:0][REG_W-1:0]            lane_drain_reg;
  logic [N_LANES-1:0][ELEM_W-1:0]           lane_drain_elem;
  logic [N_LANES-1:0][FILL_BITS-1:0]        lane_drain_data;
  logic [N_LANES-1:0]                       lane_drain_valid;
  logic [N_LANES-1:0]                       lane_drain_ready;
  logic [N_LANES-1:0]                       lane_drain_ready_vfu;
  logic [N_LANES-1:0]                       lane_drain_win_ready;

  logic [31:0] vfu_done, vfu_elems, vfu_compute, vfu_stall;
  logic [31:0] vfu_issued_granules, vfu_masked, vfu_tail, vfu_reduce, vfu_perm;
  logic [31:0] vfu_seg_reduce, vfu_seg_broadcast, vfu_layout_gather;
  logic [31:0] vfu_layout_slide, vfu_old_vd_fetch, vfu_source_wait, vfu_writeback_wait;
  logic        vfu_busy;

  // Distributed SFU sideband (controller <-> VFU/lanes).
  localparam int unsigned SFU_CW = $clog2(2*ELEMS + 1);
  logic                         sfu_start;
  sxrv_sfu_pkg::sfu_op_e        sfu_op;
  logic [sxrv_pkg::PR_BITS-1:0] sfu_src2, sfu_dst, sfu_acc;
  sxrv_pkg::pr_group_t          sfu_src_g;
  logic [2:0]                   sfu_pass;
  logic [N_LANES-1:0][SFU_CW-1:0] sfu_elems;
  logic                         sfu_vta;
  logic                         sfu_vma;
  logic [N_LANES-1:0][SFU_CW-1:0] sfu_vstart;
  logic [N_LANES-1:0][2*ELEMS-1:0] sfu_mask;
  logic [32*N_LANES*ELEMS-1:0]  sfu_mask_bits;
  logic                         sfu_mask_en;
  logic [15:0]                  sfu_vstart_g;
  logic [63:0]                  sfu_vl;
  logic                         sfu_altfmt;
  logic [31:0]                  sfu_scalar;
  logic [N_LANES-1:0]           sfu_lane_busy, sfu_lane_done;
  logic [N_LANES-1:0][4:0]      sfu_lane_flags;
  logic [4:0]                   sfu_cvt_flags;
  logic                         sfu_busy;
  logic [31:0]                  sfu_perf_done;
  logic [31:0]                  sfu_perf_wait;
  logic                         sfu_tbl_busy;
  logic                         sfu_desc_arvalid, sfu_desc_arready;
  logic [31:0]                  sfu_desc_araddr;
  logic                         sfu_desc_rvalid, sfu_desc_rlast, sfu_desc_rready;
  logic [63:0]                  sfu_desc_rdata;
  logic [1:0]                   sfu_desc_rresp;
  logic                         sfu_tbl_offer;
  logic                         sfu_mk_busy;
  logic [N_LANES-1:0]           sfu_mk_drain_en;
  logic [N_LANES-1:0][REG_W-1:0]  sfu_mk_drain_reg;
  logic [N_LANES-1:0][ELEM_W-1:0] sfu_mk_drain_elem;
  logic                         sfu_mk_drain_gnt;
  logic                         sfu_mask_offer;

  // The kill is the single gate: a fill or drain asserted in the kill cycle was computed from
  // state that is being discarded on the same edge, and the register file would have already
  // written it.
  logic kill;

  assign kill = kill_i;

  // VMRB bridge VRF port (from the matrix unit). It shares the lane fill/drain windows with the
  // two memory units; dispatch serialisation below makes the mux a single-live-source select.
  logic                              mxu_bridge_busy;
  logic [N_LANES-1:0]                mxu_br_fill_en;
  logic [REG_W-1:0]                  mxu_br_fill_reg;
  logic [ELEM_W-1:0]                 mxu_br_fill_elem;
  logic [N_LANES-1:0][FILL_BITS-1:0] mxu_br_fill_data;
  logic [N_LANES-1:0][FILL_BITS/8-1:0] mxu_br_fill_be;
  logic [N_LANES-1:0]                mxu_br_drain_en;
  logic [REG_W-1:0]                  mxu_br_drain_reg;
  logic [ELEM_W-1:0]                 mxu_br_drain_elem;
  logic                              sel_holsu_fill, sel_hblsu_fill, sel_bridge_fill;
  logic                              sel_holsu_drain, sel_hblsu_drain, sel_bridge_drain;
  // VFU mask prefetch: a masked vector operation reads v0's packed bits out of lane 0 through
  // the same lane drain port the memory units and the bridge use.  `vfu_mk_busy` is the phase
  // that owns the port; `vfu_mask_offer` is a masked VFU operation being offered this cycle so
  // the memory units do not start in the same cycle and grab the port first.
  logic                              vfu_mk_busy;
  logic [N_LANES-1:0]                vfu_mk_drain_en;
  logic [N_LANES-1:0][REG_W-1:0]     vfu_mk_drain_reg;
  logic [N_LANES-1:0][ELEM_W-1:0]    vfu_mk_drain_elem;
  logic                              sel_vfu_drain;
  logic                              sel_sfu_drain;
  logic                              vfu_mask_offer;
  logic                              vfu_mk_drain_gnt;
  logic                              vfu_narrow_busy;
  logic                              vfu_narrow_offer;
  logic                              vfu_widen_busy;
  logic                              vfu_widen_offer;
  logic                              vfu_perm_busy;
  logic                              vfu_perm_offer;
  logic [31:0]                       mask_drain_conflict_q, mask_drain_mem_conflict_q;
  logic [31:0]                       mask_dispatch_stall_q;
  logic [31:0]                       engine_sfu_conflict_q, narrow_sfu_conflict_q;
  logic                              mask_drain_conflict_c, mask_drain_mem_conflict_c;
  logic                              mask_dispatch_stall_c;
  logic                              engine_sfu_conflict_c, narrow_sfu_conflict_c;
  logic                              engine_blocks_sfu;
  logic                              p0_sfu_offer;
  logic                              sfu_cvt_busy;
  // Shared mask-cache client port groups: VFU -> port 0, SFU -> port 1.
  logic [sxrv_pkg::PR_BITS-1:0]      vfu_mc_req_pr, vfu_mc_fill_pr;
  logic [1:0]                        vfu_mc_req_epg, vfu_mc_fill_epg;
  logic                              vfu_mc_hit, vfu_mc_fill_valid;
  logic [MC_BITS-1:0]                vfu_mc_data, vfu_mc_fill_data;
  logic                              mc_inval;
  logic [sxrv_pkg::PR_BITS-1:0]      sfu_mc_req_pr, sfu_mc_fill_pr;
  logic [1:0]                        sfu_mc_req_epg, sfu_mc_fill_epg;
  logic                              sfu_mc_hit, sfu_mc_fill_valid;
  logic [MC_BITS-1:0]                sfu_mc_data_full;
  logic [SFU_MC_BITS-1:0]            sfu_mc_data, sfu_mc_fill_data;
  logic [MC_BITS-1:0]                sfu_mc_fill_data_padded;

  // ---------------------------------------------------------------------------
  // Port router: the two dispatch ports are not bound to units
  //
  // The VIQ picks the two oldest ready entries that do not target the same unit, so port 0 may
  // carry an HBLSU operation while port 1 carries a VFU one. A unit therefore sees the request
  // of whichever port names it, and a port is ready exactly when its unit is ready. The VIQ
  // guarantees that no two ports name the same unit in the same cycle, so the mux below is an
  // OR, not an arbiter.
  // ---------------------------------------------------------------------------
  logic                unit_valid [NUM_FU];
  logic                unit_ready [NUM_FU];
  sxrv_pkg::disp_req_t unit_req   [NUM_FU];

  // Not every "ready" is the unit's own. The two memory units share one bus, so at most one of them
  // may be busy: `unit_ready` for either is its own idle AND the other's. That second term has to
  // gate what the unit is *offered*, not only what the queue is *told* - otherwise a unit whose own
  // ready is high accepts an operation while the queue, seeing the port's ready low, records no
  // dispatch at all. The entry stays eligible and is offered again later, and the unit's context is
  // overwritten underneath an operation nobody will ever complete.
  //
  // That is not a hypothetical: it is how the relaxed store rule wedged tb_sxrv_core's T10 with a
  // store accepted twice under one transaction id, the second accept replacing the first, while the
  // queue still believed the store had never started (reports/15 section 15.47). The invariant this
  // restores is the only one that matters here: a unit accepts exactly what the queue counted.
  logic                unit_gate  [NUM_FU];
  logic                vfu_offer, sfu_offer;

  always_comb begin
    vfu_offer = ((disp_valid_i[0] && (disp_req_i[0].fu == sxrv_pkg::FU_VFU)) ||
                 (disp_valid_i[1] && (disp_req_i[1].fu == sxrv_pkg::FU_VFU)));
    // A masked VFU operation needs the lane drain port before it can start.  Gate the memory
    // units and the bridge for the cycle such an operation is offered, so the two owners cannot
    // start together and then contend for the port (the VFU's own gate holds it out while a
    // memory unit is busy).
    vfu_mask_offer = 1'b0;
    sfu_mask_offer = 1'b0;
    vfu_narrow_offer = 1'b0;
    vfu_widen_offer = 1'b0;
    vfu_perm_offer = 1'b0;
    for (int unsigned p = 0; p < DISP_PORTS; p++) begin
      if (disp_valid_i[p] && (disp_req_i[p].fu == sxrv_pkg::FU_VFU) &&
          disp_req_i[p].uses_mask)
        vfu_mask_offer = 1'b1;
      if (disp_valid_i[p] && (disp_req_i[p].fu == sxrv_pkg::FU_SFU) &&
          disp_req_i[p].uses_mask)
        sfu_mask_offer = 1'b1;
      if (disp_valid_i[p] && (disp_req_i[p].fu == sxrv_pkg::FU_VFU) &&
          (disp_req_i[p].op == sxrv_pkg::OP_VALU) &&
          sxrv_pkg::sxrv_is_narrowing(disp_req_i[p].instr))
        vfu_narrow_offer = 1'b1;
      if (disp_valid_i[p] && (disp_req_i[p].fu == sxrv_pkg::FU_VFU) &&
          (disp_req_i[p].op == sxrv_pkg::OP_VALU) &&
          sxrv_pkg::sxrv_is_widening(disp_req_i[p].instr))
        vfu_widen_offer = 1'b1;
      if (disp_valid_i[p] && (disp_req_i[p].fu == sxrv_pkg::FU_VFU) &&
          (disp_req_i[p].op == sxrv_pkg::OP_VALU) &&
          (sxrv_pkg::sxrv_cross_op(disp_req_i[p].instr) != sxrv_pkg::XOP_NONE))
        vfu_perm_offer = 1'b1;
    end
    sfu_offer = ((disp_valid_i[0] && (disp_req_i[0].fu == sxrv_pkg::FU_SFU)) ||
                 (disp_valid_i[1] && (disp_req_i[1].fu == sxrv_pkg::FU_SFU)));
    sfu_tbl_offer = 1'b0;
    for (int unsigned p = 0; p < DISP_PORTS; p++) begin
      if (disp_valid_i[p] && (disp_req_i[p].fu == sxrv_pkg::FU_SFU) &&
          (disp_req_i[p].op == sxrv_pkg::OP_VSFU) &&
          (disp_req_i[p].instr[31:26] == 6'd13))
        sfu_tbl_offer = 1'b1;
    end
  end

  assign p0_sfu_offer = disp_valid_i[0] && (disp_req_i[0].fu == sxrv_pkg::FU_SFU);
  assign engine_blocks_sfu = (vfu_narrow_offer || vfu_widen_offer || vfu_perm_offer) && !p0_sfu_offer;

  always_comb begin
    for (int unsigned f = 0; f < NUM_FU; f++) begin
      logic from_p0, from_p1;
      from_p0 = (disp_req_i[0].fu == sxrv_pkg::fu_e'(f));
      from_p1 = (disp_req_i[1].fu == sxrv_pkg::fu_e'(f));
      unit_req[f] = (disp_valid_i[0] && from_p0) ? disp_req_i[0] : disp_req_i[1];
      // The bus arbitration, as a gate rather than a comment: every term `unit_ready` adds beyond
      // the unit's own idle belongs here too. The VMRB bridge owns the same VRF fill/drain ports
      // as the memory units, so a bridge offer waits for both memory units to be idle and a
      // memory offer waits for a bridge operation to finish; once accepted each owner cannot be
      // displaced mid-transfer.
      if (f == int'(sxrv_pkg::FU_HBLSU))
        unit_gate[f] = holsu_ready && !mxu_bridge_busy &&
                       !sfu_tbl_busy && !sfu_tbl_offer &&
                       !vfu_mk_busy && !vfu_mask_offer &&
                       !sfu_mk_busy && !sfu_mask_offer;
      else if (f == int'(sxrv_pkg::FU_HOLSU))
        unit_gate[f] = hblsu_ready && !mxu_bridge_busy &&
                       !sfu_tbl_busy && !sfu_tbl_offer &&
                       !vfu_mk_busy && !vfu_mask_offer &&
                       !sfu_mk_busy && !sfu_mask_offer;
      else if (f == int'(sxrv_pkg::FU_MXU))
        unit_gate[f] = !((sxrv_pkg::sxrv_is_bridge(unit_req[f].op) ||
                          sxrv_pkg::sxrv_is_v2p(unit_req[f].op)) &&
                         (hblsu_busy || holsu_busy || vfu_mk_busy || vfu_mask_offer ||
                          sfu_mk_busy || sfu_mask_offer));
      else if ((f == int'(sxrv_pkg::FU_SFU)) &&
               (unit_req[f].op == sxrv_pkg::OP_VSFU) &&
               (unit_req[f].instr[31:26] == 6'd13))
        // External table descriptor fetch owns the shared AXI read master while
        // it is in flight and must not overlap a memory-unit transfer.  It also
        // uses the SFU lane port, so a narrowing VFU engine excludes it.
        unit_gate[f] = !hblsu_busy && !holsu_busy && !mxu_bridge_busy &&
                       !vfu_narrow_busy && !vfu_widen_busy && !vfu_perm_busy &&
                       !engine_blocks_sfu;
      else if (f == int'(sxrv_pkg::FU_VFU)) begin
        // Both implementations now allow an SFU operation and a VFU operation to be in
        // flight together: Path A arbitrates the lane FP macro per cycle, and the lanes
        // arbitrate the shared SFU read/wr2 ports per cycle. Same-cycle offers are still
        // resolved by port-0 priority (the older entry wins). A masked VFU operation also
        // needs the lane drain port for its v0 prefetch, so it waits for the memory units
        // and the bridge.
        unit_gate[f] = 1'b1;
        if (SFU_MODE == sxrv_sfu_pkg::SFU_IMPL_MICRO)
          unit_gate[f] = !(sfu_offer && disp_valid_i[0] && (disp_req_i[0].fu == sxrv_pkg::FU_SFU));
        if (unit_req[f].uses_mask)
          unit_gate[f] = unit_gate[f] && !hblsu_busy && !holsu_busy &&
                         !mxu_bridge_busy && !vfu_mk_busy && !sfu_mk_busy &&
                         !sfu_mask_offer;
      end
      else if (f == int'(sxrv_pkg::FU_SFU)) begin
        if (SFU_MODE == sxrv_sfu_pkg::SFU_IMPL_MICRO)
          unit_gate[f] = !(vfu_offer && disp_valid_i[0] && (disp_req_i[0].fu == sxrv_pkg::FU_VFU));
        else
          // Path-B PWL arithmetic and FP8 conversions may overlap a VFU cross-lane
          // engine; the lane arbiter interleaves the shared read/wr2 ports and every
          // producer owns a separate groupscore destination lifetime.
          unit_gate[f] = 1'b1;
        if (unit_req[f].uses_mask)
          unit_gate[f] = unit_gate[f] && !hblsu_busy && !holsu_busy &&
                         !mxu_bridge_busy && !vfu_mk_busy && !vfu_mask_offer &&
                         !sfu_mk_busy;
      end
      else
        unit_gate[f] = 1'b1;
      unit_valid[f] = ((disp_valid_i[0] && from_p0) || (disp_valid_i[1] && from_p1)) &&
                      unit_gate[f];
    end
  end

  always_comb begin
    for (int unsigned p = 0; p < DISP_PORTS; p++) begin
      // Ready must include the same gate unit_valid uses. Otherwise a unit can be
      // offered a valid that its gate suppresses while the queue sees ready and records
      // a dispatch the unit never accepted.
      disp_ready_o[p] = unit_ready[disp_req_i[p].fu] && unit_gate[disp_req_i[p].fu];
    end
  end

  // A memory unit taking an operation that writes a vector register is the same event, for the
  // readiness table, as a compute unit being dispatched: the register it owns stops being readable
  // at once and becomes readable again element by element as the fills arrive. Without this the
  // table has no way to know that a load owns the register - the load is dispatched here, not in a
  // lane - and a chained consumer reads the register's previous lifetime.
  logic               mem_start;
  logic [sxrv_pkg::PR_BITS-1:0] mem_start_pr;
  logic [$clog2(NUM_FU)-1:0] mem_start_fu;
  logic               mem_fill_pending_q;
  logic [$clog2(NUM_FU)-1:0] mem_fill_fu_q;
  logic [sxrv_pkg::PR_BITS-1:0] mem_fill_pr_q;
  logic               mem_fill_finish_c;

  always_comb begin
    mem_start    = 1'b0;
    mem_start_pr = '0;
    mem_start_fu = '0;
    for (int unsigned f = 0; f < NUM_FU; f++) begin
      if (((f == int'(sxrv_pkg::FU_HBLSU)) || (f == int'(sxrv_pkg::FU_HOLSU)) ||
           ((f == int'(sxrv_pkg::FU_MXU)) &&
            (unit_req[f].op == sxrv_pkg::OP_VMREAD))) &&
          unit_valid[f] && unit_ready[f] && unit_req[f].writes_vreg) begin
        mem_start    = 1'b1;
        mem_start_pr = unit_req[f].pr_dst_g.r[0];
        mem_start_fu = $clog2(NUM_FU)'(f);
      end
    end
  end

  // A memory-class operation (unit-stride load, gather, or the bridge's vmread) owns a VRF
  // destination from dispatch to completion. None of those units has a lane completion pulse, so
  // the backend remembers the owner and destination and broadcasts a `fill_finish` on the cycle
  // the unit reports done. That pulse frees the readiness entry even when the frontier never
  // reaches the top of the register (masked, tail-undisturbed or partial operations). A VFU
  // operation can finish in the same cycle and uses the separate lane finish path.
  assign mem_fill_finish_c = mem_fill_pending_q && !kill_i &&
                             done_valid_o[mem_fill_fu_q];

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      mem_fill_pending_q <= 1'b0;
      mem_fill_fu_q      <= '0;
      mem_fill_pr_q      <= '0;
    end else if (kill_i) begin
      mem_fill_pending_q <= 1'b0;
    end else begin
      if (mem_start) begin
        mem_fill_pending_q <= 1'b1;
        mem_fill_fu_q      <= mem_start_fu;
        mem_fill_pr_q      <= mem_start_pr;
      end else if (mem_fill_finish_c) begin
        mem_fill_pending_q <= 1'b0;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Shared one-entry mask cache
  //
  // The VFU's v0 prefetch and the SFU's mask prefetch look up the very same
  // packed architectural v0 vector; the vector one of them fetched serves the
  // other.  Port 0 belongs to the VFU, port 1 to the SFU.  The dispatch rules
  // keep the two masked prefetches mutually exclusive, so one entry is enough.
  // ---------------------------------------------------------------------------
  always_comb begin
    sfu_mc_data = sfu_mc_data_full[SFU_MC_BITS-1:0];
    sfu_mc_fill_data_padded = '0;
    sfu_mc_fill_data_padded[SFU_MC_BITS-1:0] = sfu_mc_fill_data;
  end
  sxrv_mask_cache #(
      .DATA_BITS (MC_BITS),
      .PR_BITS   (sxrv_pkg::PR_BITS),
      .EPG_BITS  (2),
      .VER_BITS  (8)
  ) u_mk_cache (
      .clk_i       (clk_i),
      .rst_ni      (rst_ni),
      .flush_i     (kill),
      .free_valid_i(pr_free_valid_i),
      .free_pr_i   (pr_free_id_i),
      .alloc_valid_i(pr_alloc_valid_i),
      .alloc_pr_i  (pr_alloc_id_i),
      .req_pr_i    (vfu_mc_req_pr),
      .req_epg_i   (vfu_mc_req_epg),
      .hit_o       (vfu_mc_hit),
      .data_o      (vfu_mc_data),
      .req2_pr_i   (sfu_mc_req_pr),
      .req2_epg_i  (sfu_mc_req_epg),
      .hit2_o      (sfu_mc_hit),
      .data2_o     (sfu_mc_data_full),
      .fill_valid_i(vfu_mc_fill_valid),
      .fill_pr_i   (vfu_mc_fill_pr),
      .fill_epg_i  (vfu_mc_fill_epg),
      .fill_data_i (vfu_mc_fill_data),
      .fill2_valid_i(sfu_mc_fill_valid),
      .fill2_pr_i  (sfu_mc_fill_pr),
      .fill2_epg_i (sfu_mc_fill_epg),
      .fill2_data_i(sfu_mc_fill_data_padded),
      .inval_o     (mc_inval)
  );

  // ---------------------------------------------------------------------------
  // FU_VFU: the lane array
  // ---------------------------------------------------------------------------
  sxrv_vfu #(
      .N_LANES (N_LANES),
      .REGS    (REGS),
      .ELEMS   (ELEMS),
      .EBITS   (EBITS),
      .SFU_MODE(SFU_MODE)
  ) i_vfu (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .flush_i      (kill),
      .arch_bm_i    (arch_bm_i),
      .disp_valid_i (unit_valid[int'(sxrv_pkg::FU_VFU)]),
      .disp_ready_o (unit_ready[int'(sxrv_pkg::FU_VFU)]),
      .disp_req_i   (unit_req[int'(sxrv_pkg::FU_VFU)]),
      .fill_start_i (mem_start),
      .fill_start_pr_i(mem_start_pr),
      .fill_finish_i (mem_fill_finish_c),
      .fill_finish_pr_i(mem_fill_pr_q),
      .frm_i        (frm_i),
      .vxrm_i       (vxrm_i),
      .done_valid_o (done_valid_o[int'(sxrv_pkg::FU_VFU)]),
      .done_o       (done_o[int'(sxrv_pkg::FU_VFU)]),
      .sfu_start_i  (sfu_start),
      .sfu_op_i     (sfu_op),
      .sfu_pr_src2_i(sfu_src2),
      .sfu_src_g_i  (sfu_src_g),
      .sfu_pass_i   (sfu_pass),
      .sfu_pr_dst_i (sfu_dst),
      .sfu_pr_acc_i (sfu_acc),
      .sfu_elems_i  (sfu_elems),
      .sfu_vta_i    (sfu_vta),
      .sfu_vma_i    (sfu_vma),
      .sfu_vstart_i (sfu_vstart),
      .sfu_mask_i   (sfu_mask),
      .sfu_mask_bits_i(sfu_mask_bits),
      .sfu_mask_en_i(sfu_mask_en),
      .sfu_vstart_g_i(sfu_vstart_g),
      .sfu_vl_i     (sfu_vl),
      .sfu_altfmt_i (sfu_altfmt),
      .sfu_scalar_i (sfu_scalar),
      .sfu_lane_busy_o(sfu_lane_busy),
      .sfu_lane_done_o(sfu_lane_done),
      .sfu_lane_flags_o(sfu_lane_flags),
      .cvt_flags_o  (sfu_cvt_flags),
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
      .drain_ready_o(lane_drain_ready_vfu),
      .drain_win_ready_o(lane_drain_win_ready),
      .mk_drain_gnt_i(vfu_mk_drain_gnt),
      .mk_drain_en_o (vfu_mk_drain_en),
      .mk_drain_reg_o(vfu_mk_drain_reg),
      .mk_drain_elem_o(vfu_mk_drain_elem),
      .mk_busy_o     (vfu_mk_busy),
      .mc_req_pr_o   (vfu_mc_req_pr),
      .mc_req_epg_o  (vfu_mc_req_epg),
      .mc_hit_i      (vfu_mc_hit),
      .mc_data_i     (vfu_mc_data),
      .mc_fill_valid_o(vfu_mc_fill_valid),
      .mc_fill_pr_o  (vfu_mc_fill_pr),
      .mc_fill_epg_o (vfu_mc_fill_epg),
      .mc_fill_data_o(vfu_mc_fill_data),
      .mc_inval_i    (mc_inval),
      .busy_o       (vfu_busy),
      .narrow_busy_o(vfu_narrow_busy),
      .widen_busy_o (vfu_widen_busy),
      .perm_busy_o  (vfu_perm_busy),
      .perf_done_o  (vfu_done),
      .perf_elems_o (vfu_elems),
      .perf_compute_o(vfu_compute),
      .perf_stall_o (vfu_stall),
      .perf_issued_granules_o(vfu_issued_granules),
      .perf_masked_elem_o(vfu_masked),
      .perf_tail_cycles_o(vfu_tail),
      .perf_reduce_cycles_o(vfu_reduce),
      .perf_perm_cycles_o(vfu_perm),
      .perf_seg_reduce_cycles_o(vfu_seg_reduce),
      .perf_seg_broadcast_cycles_o(vfu_seg_broadcast),
      .perf_layout_gather_cycles_o(vfu_layout_gather),
      .perf_layout_slide_cycles_o(vfu_layout_slide),
      .perf_old_vd_fetch_cycles_o(vfu_old_vd_fetch),
      .perf_perm_source_wait_o(vfu_source_wait),
      .perf_perm_writeback_wait_o(vfu_writeback_wait),
      .perf_mask_ops_o(perf_mask_ops_o),
      .perf_mask_hits_o(perf_mask_hits_o),
      .perf_mask_windows_o(perf_mask_windows_o),
      .perf_mask_busy_o(perf_mask_busy_o),
      .perf_mask_inval_o(perf_mask_inval_o)
  );

  // ---------------------------------------------------------------------------
  // FU_SFU: distributed special-function unit
  // ---------------------------------------------------------------------------
  sxrv_sfu #(
      .N_LANES (N_LANES),
      .ELEMS   (ELEMS),
      .SFU_MODE(SFU_MODE)
  ) i_sfu (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .flush_i      (kill),
      .disp_valid_i (unit_valid[int'(sxrv_pkg::FU_SFU)]),
      .disp_ready_o (unit_ready[int'(sxrv_pkg::FU_SFU)]),
      .disp_req_i   (unit_req[int'(sxrv_pkg::FU_SFU)]),
      .done_valid_o (done_valid_o[int'(sxrv_pkg::FU_SFU)]),
      .done_o       (done_o[int'(sxrv_pkg::FU_SFU)]),
      .busy_o       (sfu_busy),
      .busy_cvt_o   (sfu_cvt_busy),
      .lane_start_o (sfu_start),
      .lane_op_o    (sfu_op),
      .lane_elems_o (sfu_elems),
      .lane_vta_o   (sfu_vta),
      .lane_vma_o   (sfu_vma),
      .lane_vstart_o(sfu_vstart),
      .lane_mask_o  (sfu_mask),
      .lane_mask_bits_o(sfu_mask_bits),
      .lane_mask_en_o(sfu_mask_en),
      .lane_vstart_g_o(sfu_vstart_g),
      .lane_src_o   (sfu_src2),
      .lane_src_g_o (sfu_src_g),
      .lane_pass_o  (sfu_pass),
      .lane_dst_o   (sfu_dst),
      .lane_acc_o   (sfu_acc),
      .lane_vl_o    (sfu_vl),
      .lane_altfmt_o(sfu_altfmt),
      .lane_scalar_o(sfu_scalar),
      .lane_busy_i  (sfu_lane_busy),
      .lane_done_i  (sfu_lane_done),
      .lane_flags_i (sfu_lane_flags),
      .cvt_flags_i  (sfu_cvt_flags),
      .perf_done_o  (sfu_perf_done),
      .perf_wait_cycles_o(sfu_perf_wait),
      .mk_busy_o    (sfu_mk_busy),
      .mk_drain_en_o (sfu_mk_drain_en),
      .mk_drain_reg_o(sfu_mk_drain_reg),
      .mk_drain_elem_o(sfu_mk_drain_elem),
      .mk_drain_gnt_i(sfu_mk_drain_gnt),
      .drain_valid_i(lane_drain_valid),
      .drain_data_i (lane_drain_data),
      .tbl_busy_o   (sfu_tbl_busy),
      .desc_arvalid_o(sfu_desc_arvalid),
      .desc_arready_i(sfu_desc_arready),
      .desc_araddr_o (sfu_desc_araddr),
      .desc_rvalid_i (sfu_desc_rvalid),
      .desc_rdata_i  (sfu_desc_rdata),
      .desc_rresp_i  (sfu_desc_rresp),
      .desc_rlast_i  (sfu_desc_rlast),
      .desc_rready_o (sfu_desc_rready),
      .mc_req_pr_o   (sfu_mc_req_pr),
      .mc_req_epg_o  (sfu_mc_req_epg),
      .mc_hit_i      (sfu_mc_hit),
      .mc_data_i     (sfu_mc_data),
      .mc_fill_valid_o(sfu_mc_fill_valid),
      .mc_fill_pr_o  (sfu_mc_fill_pr),
      .mc_fill_epg_o (sfu_mc_fill_epg),
      .mc_fill_data_o(sfu_mc_fill_data)
  );

  // ---------------------------------------------------------------------------
  // Memory units: one at a time
  //
  // HBLSU (unit stride) and HOLSU (indexed) are separate units because the access patterns want
  // opposite structures (reports/03 chapter 6), but they share the lanes' single fill port and
  // single drain port, and neither of those has a retry: a fill or a drain request is answered
  // on the next cycle or the unit stalls. Rather than arbitrate the ports - which would mean
  // changing both units' contracts - the two units are serialised at the dispatch stage: a
  // memory operation is not dispatched while the other memory unit is busy. The multiplexers
  // below then have exactly one live source, which is why they are a select on `holsu_busy` and
  // not an arbiter. Multiple outstanding memory operations need an MSHR and are Phase 3 work, as
  // reports/13 section 13.8 records.
  // ---------------------------------------------------------------------------
  logic        hblsu_ready, hblsu_busy, holsu_ready, holsu_busy;
  // Neither memory unit exposes a busy flag, and neither needs to: it accepts one operation at
  // a time, so "not ready to accept" is exactly "working".
  assign hblsu_busy = !hblsu_ready;
  assign holsu_busy = !holsu_ready;
  logic [N_LANES-1:0]        hb_fill_en,  ho_fill_en;
  logic [N_LANES-1:0][REG_W-1:0] hb_fill_reg, ho_fill_reg;
  logic [N_LANES-1:0][ELEM_W-1:0] hb_fill_elem, ho_fill_elem;
  // The load unit's fill is a whole bus beat - FILL_GRANS granules - and the gather unit's is one
  // granule, placed inside a window of the same width below.
  logic [N_LANES-1:0][FILL_BITS-1:0]   hb_fill_data_d;
  logic [N_LANES-1:0][FILL_BITS/8-1:0] hb_fill_be_d;
  logic [N_LANES-1:0][EBITS-1:0]       ho_fill_data_d;
  logic [N_LANES-1:0][EBITS/8-1:0]     ho_fill_be_d;
  // The gather unit fills one granule per cycle, so its granule is placed at its own offset inside
  // the window its index selects and every other granule of the window is strobed off. The load
  // unit fills a whole window and needs no widening, which keeps its alignment a property the
  // register file can check.
  logic [N_LANES-1:0][FILL_BITS-1:0]   ho_fill_win;
  logic [N_LANES-1:0][FILL_BITS/8-1:0] ho_fill_wbe;
  logic [N_LANES-1:0]        hb_drain_en, ho_drain_en;
  // The two memory units' AXI4 masters, merged onto the backend's single AXI port below.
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
  // HBLSU master, before the mux onto the backend's AXI4 port
  logic [AXI_ID_W-1:0]     hb_axi_arid,  hb_axi_awid;
  logic [31:0]             hb_axi_araddr, hb_axi_awaddr;
  logic [7:0]              hb_axi_arlen,  hb_axi_awlen;
  logic [2:0]              hb_axi_arsize, hb_axi_awsize;
  logic [1:0]              hb_axi_arburst, hb_axi_awburst;
  logic                    hb_axi_arvalid, hb_axi_awvalid, hb_axi_wvalid, hb_axi_wlast;
  logic                    hb_axi_rready, hb_axi_bready;
  logic [AXI_DATA_W-1:0]   hb_axi_wdata;
  logic [AXI_DATA_W/8-1:0] hb_axi_wstrb;

  // Outputs the Phase 2 backend does not use, kept named rather than left dangling so that the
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
  // The kill closes both ports in the cycle it arrives, and that gate belongs here rather than
  // in the units: a fill asserted in the kill cycle was computed from state that is being
  // discarded on the same edge, and the register file would have already written it. One gate
  // at the point where every port is muxed is why no unit has to be trusted with its own
  // last-cycle suppression.
  // A gather's granule goes at its own offset inside the window its index selects, so the address
  // the port is given is the window base either way. The offset is the element's position inside a
  // beat, which at SEW 64 is its low ELEM_W bits: FILL_GRANS granules per window, so one shift.
  always_comb begin
    for (int unsigned l = 0; l < N_LANES; l++) begin
      ho_fill_win[l] = '0;
      ho_fill_wbe[l] = '0;
      for (int unsigned g = 0; g < FILL_GRANS; g++)
        if (int'(ho_fill_elem[l]) % FILL_GRANS == int'(g)) begin
          ho_fill_win[l][g*EBITS +: EBITS]     = ho_fill_data_d[l];
          ho_fill_wbe[l][g*(EBITS/8) +: (EBITS/8)] = ho_fill_be_d[l];
        end
    end
  end

  assign sel_holsu_fill   = holsu_busy;
  assign sel_hblsu_fill   = !holsu_busy && hblsu_busy;
  assign sel_bridge_fill  = !holsu_busy && !hblsu_busy && mxu_bridge_busy;
  assign sel_holsu_drain  = holsu_busy;
  assign sel_hblsu_drain  = !holsu_busy && hblsu_busy;
  assign sel_bridge_drain = !holsu_busy && !hblsu_busy && mxu_bridge_busy;
  assign sel_vfu_drain    = !holsu_busy && !hblsu_busy && !mxu_bridge_busy && vfu_mk_busy;
  assign sel_sfu_drain    = !holsu_busy && !hblsu_busy && !mxu_bridge_busy &&
                            !vfu_mk_busy && sfu_mk_busy;
  // The VFU prefetch advances only on a request the target lane actually accepted.  The lane
  // accepts when its window is ready, so the grant requires the selected lane's readiness;
  // `sel_vfu_drain` says no memory owner has the port and the kill closes it like every other
  // drain request.  The SFU mask prefetch uses the same port after VFU has priority.
  assign vfu_mk_drain_gnt = sel_vfu_drain && (|(vfu_mk_drain_en & lane_drain_win_ready)) && !kill;
  assign sfu_mk_drain_gnt = sel_sfu_drain && (|(sfu_mk_drain_en & lane_drain_win_ready)) && !kill;
  // The fill port is shared by the loader, gather, and the VMRB bridge. The bridge's fill windows
  // are already 512-bit per lane; the gather's single granule goes at its window offset.
  always_comb begin
    for (int unsigned l = 0; l < N_LANES; l++) begin
      lane_fill_en[l]   = 1'b0;
      lane_fill_reg[l]  = hb_fill_reg[l];
      lane_fill_elem[l] = hb_fill_elem[l];
      lane_fill_data[l] = hb_fill_data_d[l];
      lane_fill_be[l]   = hb_fill_be_d[l];
      if (sel_holsu_fill) begin
        lane_fill_en[l]   = ho_fill_en[l];
        lane_fill_reg[l]  = ho_fill_reg[l];
        // The address the fill port takes is the base of the window, so a gather's granule is
        // rounded down to the window it lives in.
        lane_fill_elem[l] = ELEM_W'((int'(ho_fill_elem[l]) / FILL_GRANS) * FILL_GRANS);
        lane_fill_data[l] = ho_fill_win[l];
        lane_fill_be[l]   = ho_fill_wbe[l];
      end else if (sel_hblsu_fill) begin
        lane_fill_en[l]   = hb_fill_en[l];
      end else if (sel_bridge_fill) begin
        lane_fill_en[l]   = mxu_br_fill_en[l];
        lane_fill_reg[l]  = mxu_br_fill_reg;
        lane_fill_elem[l] = mxu_br_fill_elem;
        lane_fill_data[l] = mxu_br_fill_data[l];
        lane_fill_be[l]   = mxu_br_fill_be[l];
      end
      lane_fill_en[l] = lane_fill_en[l] && !kill;
    end
  end
  // The drain port is shared the same way. The bridge requests all active lane windows for one
  // window index per beat; the memory units supply per-lane beats.
  always_comb begin
    for (int unsigned l = 0; l < N_LANES; l++) begin
      lane_drain_en[l]   = 1'b0;
      lane_drain_reg[l]  = hb_drain_reg[l];
      lane_drain_elem[l] = hb_drain_elem[l];
      if (sel_vfu_drain) begin
        lane_drain_en[l]   = vfu_mk_drain_en[l];
        lane_drain_reg[l]  = vfu_mk_drain_reg[l];
        lane_drain_elem[l] = vfu_mk_drain_elem[l];
      end else if (sel_sfu_drain) begin
        lane_drain_en[l]   = sfu_mk_drain_en[l];
        lane_drain_reg[l]  = sfu_mk_drain_reg[l];
        lane_drain_elem[l] = sfu_mk_drain_elem[l];
      end else if (sel_holsu_drain) begin
        lane_drain_en[l]   = ho_drain_en[l];
        lane_drain_reg[l]  = ho_drain_reg[l];
        lane_drain_elem[l] = ho_drain_elem[l];
      end else if (sel_hblsu_drain) begin
        lane_drain_en[l]   = hb_drain_en[l];
      end else if (sel_bridge_drain) begin
        lane_drain_en[l]   = mxu_br_drain_en[l];
        lane_drain_reg[l]  = mxu_br_drain_reg;
        lane_drain_elem[l] = mxu_br_drain_elem;
      end
      lane_drain_en[l] = lane_drain_en[l] && !kill;
    end
  end
  // The drain answers a window and a gather wants one granule out of it. The element is registered
  // here rather than read from the request: the data belongs to the address of the cycle the request
  // was made in, and a unit that advances its index while a read is in flight would take the
  // neighbour - the same reason the register file registers its sub-word index.
  logic [N_LANES-1:0][ELEM_W-1:0] ho_drain_elem_q;
  logic [N_LANES-1:0][EBITS-1:0]  ho_drain_gran;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) ho_drain_elem_q <= '0;
    else         ho_drain_elem_q <= ho_drain_elem;
  end
  always_comb begin
    for (int unsigned l = 0; l < N_LANES; l++)
      ho_drain_gran[l] = lane_drain_data[l][(int'(ho_drain_elem_q[l]) % FILL_GRANS) * EBITS +: EBITS];
  end
  // Readiness of the element the drain addresses, from the lane that owns the granule. It travels
  // with the address it belongs to, so it is not muxed separately: the unit that owns the port is
  // the unit whose request the lanes answered.
  assign lane_drain_ready = lane_drain_ready_vfu;

  // The HBLSU's translation port, tied off (see the note at the instantiation). Declared rather
  // than left open because a missing pin is a warning here and an unconnected port is a bug later.
  /* verilator lint_off UNUSEDSIGNAL */
  logic        hb_xlk_valid;
  logic [63:0] hb_xlk_vaddr;
  logic [8:0]  hb_xlk_asid;
  logic        hb_xlk_is_store;
  logic        hb_xlk_ack;
  logic        hb_xlk_ready;
  // Per-source AR handshakes and the RID-filtered R channel for the units, declared before the
  // unit instantiations that consume them.
  logic hb_axi_arready, holsu_axi_arready;
  logic unit_rvalid;
  /* verilator lint_on UNUSEDSIGNAL */

  // ---------------------------------------------------------------- translation fabric
  // The shared L2 TLB's port 1 is HBLSU's two-page lookup; port 2 is HOLSU's page-walk request
  // through the adapter described in sxrv_holsu's header; port 0 (scalar miss path) is tied off
  // in this SoC composition because the scalar core has its own DTLB and walks its own tables.
  // When XLAT_EN is 0 the fabric is not elaborated and the units see the physical behaviour.
  logic [2:0]             l2_req_valid;
  logic [2:0]             l2_req_ready;
  logic [2:0][63:0]       l2_req_vaddr;
  logic [2:0][8:0]        l2_req_asid;
  logic [2:0][1:0]        l2_req_priv;
  logic [2:0]             l2_req_is_store;
  logic [2:0]             l2_req_sum;
  logic [2:0]             l2_req_mxr;
  logic [2:0]             l2_rsp_valid;
  logic [2:0]             l2_rsp_ack;
  logic [2:0][43:0]       l2_rsp_ppn;
  logic [2:0][1:0]        l2_rsp_size;
  logic [2:0]             l2_rsp_fault;
  logic [2:0][3:0]        l2_rsp_cause;

  logic                   holsu_ptw_req_ready;
  logic                   holsu_ptw_store;
  logic                   holsu_ptw_rsp_valid;
  logic [43:0]            holsu_ptw_rsp_ppn;
  logic [1:0]             holsu_ptw_rsp_size;
  logic                   holsu_ptw_rsp_fault;
  logic [3:0]             holsu_ptw_rsp_cause;

  // PTW's PTE read port. It is the fourth AR source and a distinct RID on the shared R channel.
  logic                   ptw_req_valid, ptw_req_ready;
  logic [63:0]            ptw_req_vaddr, ptw_rsp_vaddr;
  logic [8:0]             ptw_req_asid, ptw_rsp_asid;
  logic                   ptw_rsp_valid, ptw_rsp_fault;
  logic [43:0]            ptw_rsp_ppn;
  logic [2:0]             ptw_rsp_perm;
  logic                   ptw_rsp_u, ptw_rsp_g, ptw_rsp_a, ptw_rsp_d;
  logic [1:0]             ptw_rsp_size;
  sxrv_pkg::sxrv_fclass_t ptw_rsp_fclass;
  logic                   ptw_mem_valid, ptw_mem_ready;
  logic [63:0]            ptw_mem_addr;
  logic                   ptw_mem_rvalid;
  logic [63:0]            ptw_mem_rdata;
  logic [1:0]             ptw_mem_rresp;
  logic                   ptw_busy;
  logic [31:0]            ptw_perf_walks, ptw_perf_pte, ptw_perf_faults;
  logic [31:0]            ptw_perf_refused, ptw_perf_flush;

  // ---------------------------------------------------------------------------
  // FU_HBLSU: unit-stride load and store
  // ---------------------------------------------------------------------------
  sxrv_hblsu #(
      .LANES       (N_LANES),
      .ELEMS       (ELEMS),
      .VRF_REGS    (REGS),
      .AXI_DATA_W  (AXI_DATA_W),
      .AXI_ID_W    (AXI_ID_W),
      .ELEM_BITS   (EBITS),
      // Beats of store buffer per lane, from the package so the depth sweep is a command-line
      // define rather than an edit (reports/15 section 15.82).
      .ST_FIFO     (sxrv_pkg::ST_FIFO_BEATS),
      .NONIDEM_BASE (NONIDEM_BASE),
      .NONIDEM_LIMIT(NONIDEM_LIMIT)
  ) i_hblsu (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .flush_i      (kill),
      .st_commit_valid_i(st_commit_valid_i),
      .st_commit_idx_i(st_commit_idx_i),
      .st_commit_xid_i(st_commit_xid_i),
      // Translation is built into the unit and switched off here: the next stage of the memory plan
      // (reports/15 section 15.118) connects this lookup port to the shared L2 TLB and drives
      // `xlat_en_i` from the effective privilege and `satp`, which is the wiring the CVA6 overlay
      // already exports. Until then the unit presents physical addresses, exactly as it did before
      // it could translate, and the port answers nothing.
      .xlat_en_i    (XLAT_EN ? xlat_en_i : 1'b0),
      .xlat_asid_i  (XLAT_EN ? xlat_asid_i : 9'd0),
      .xlk_valid_o  (hb_xlk_valid),
      .xlk_ready_i  (hb_xlk_ready),
      .xlk_vaddr_o  (hb_xlk_vaddr),
      .xlk_asid_o   (hb_xlk_asid),
      .xlk_is_store_o(hb_xlk_is_store),
      .xlk_rsp_valid_i(l2_rsp_valid[1]),
      .xlk_rsp_ack_o(hb_xlk_ack),
      .xlk_rsp_ppn_i(l2_rsp_ppn[1]),
      .xlk_rsp_size_i(l2_rsp_size[1]),
      .xlk_rsp_cause_i(l2_rsp_cause[1]),
      .req_valid_i  (unit_valid[int'(sxrv_pkg::FU_HBLSU)]),
      .req_ready_o  (hblsu_ready),
      .req_i        (unit_req[int'(sxrv_pkg::FU_HBLSU)]),
      .done_valid_o (done_valid_o[int'(sxrv_pkg::FU_HBLSU)]),
      .done_o       (done_o[int'(sxrv_pkg::FU_HBLSU)]),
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
      .drain_valid_i(lane_drain_valid),
      .drain_ready_i(lane_drain_ready),
      .drain_win_ready_i(lane_drain_win_ready),
      .axi_arid_o   (hb_axi_arid),
      .axi_araddr_o (hb_axi_araddr),
      .axi_arlen_o  (hb_axi_arlen),
      .axi_arsize_o (hb_axi_arsize),
      .axi_arburst_o(hb_axi_arburst),
      .axi_arvalid_o(hb_axi_arvalid),
      .axi_arready_i(hb_axi_arready),
      .axi_rid_i    (axi_rid_i),
      .axi_rdata_i  (axi_rdata_i),
      .axi_rresp_i  (axi_rresp_i),
      .axi_rlast_i  (axi_rlast_i),
      .axi_rvalid_i (unit_rvalid),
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
  // BYPASS = 1: the Phase 2 backend is physically addressed, so the walker interface is tied
  // off and the vTLB is not elaborated. When the shared L2 TLB lands (anchors B4b) these ports
  // hook to its port 2 through the small adapter sxrv_holsu's header describes, and BYPASS
  // becomes a configuration parameter rather than a constant.
  // ---------------------------------------------------------------------------
  sxrv_holsu #(
      .LANES      (N_LANES),
      .ELEMS      (ELEMS),
      .VRF_REGS   (REGS),
      .AXI_DATA_W (AXI_DATA_W),
      .AXI_ID_W   (AXI_ID_W),
      .ELEM_BITS  (EBITS),
      .OUTSTANDING(HOLSU_OUTSTANDING),
      .BYPASS     (XLAT_EN ? 1'b0 : 1'b1)
  ) i_holsu (
      .clk_i         (clk_i),
      .rst_ni        (rst_ni),
      .flush_i       (kill),
      .st_commit_valid_i(st_commit_valid_i),
      .st_commit_idx_i(st_commit_idx_i),
      .st_commit_xid_i(st_commit_xid_i),
      .disp_valid_i  (unit_valid[int'(sxrv_pkg::FU_HOLSU)]),
      .disp_ready_o  (holsu_ready),
      .disp_req_i    (unit_req[int'(sxrv_pkg::FU_HOLSU)]),
      .done_valid_o  (done_valid_o[int'(sxrv_pkg::FU_HOLSU)]),
      .done_o        (done_o[int'(sxrv_pkg::FU_HOLSU)]),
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
      .drain_data_i  (ho_drain_gran),
      .drain_ready_i (lane_drain_ready),
      .ptw_req_valid_o(holsu_ptw_req_valid),
      .ptw_req_vpn_o  (holsu_ptw_req_vpn),
      .ptw_req_ready_i(holsu_ptw_req_ready),
      .ptw_req_store_o(holsu_ptw_store),
      .ptw_rsp_valid_i(holsu_ptw_rsp_valid),
      .ptw_rsp_ppn_i  (holsu_ptw_rsp_ppn),
      .ptw_rsp_size_i (holsu_ptw_rsp_size),
      .ptw_rsp_fault_i(holsu_ptw_rsp_fault),
      .ptw_rsp_cause_i(holsu_ptw_rsp_cause),
      .xlat_en_i     (XLAT_EN ? xlat_en_i : 1'b0),
      .xlat_asid_i   (XLAT_EN ? xlat_asid_i : 9'd0),
      .xlat_priv_i   (xlat_priv_i),
      .xlat_sum_i    (xlat_sum_i),
      .xlat_mxr_i    (xlat_mxr_i),
      .tlb_flush_i   (XLAT_EN ? sfence_valid_i : 1'b0),
      .axi_arid_o    (holsu_axi_arid),
      .axi_araddr_o  (holsu_axi_araddr),
      .axi_arlen_o   (holsu_axi_arlen),
      .axi_arsize_o  (holsu_axi_arsize),
      .axi_arburst_o (holsu_axi_arburst),
      .axi_arvalid_o (holsu_axi_arvalid),
      .axi_arready_i (holsu_axi_arready),
      .axi_rid_i     (axi_rid_i),
      .axi_rdata_i   (axi_rdata_i),
      .axi_rresp_i   (axi_rresp_i),
      .axi_rlast_i   (axi_rlast_i),
      .axi_rvalid_i  (unit_rvalid),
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

  // ---------------------------------------------------------------------------
  // Translation fabric: shared L2 TLB and the one Sv39 walker
  // ---------------------------------------------------------------------------
  // Port 1 is HBLSU, port 2 is HOLSU through the walk-request adapter, port 0 is idle.
  // DMA and Matrix descriptor/row addresses are a physical path by policy: they bypass this
  // fabric and take no satp/ASID/sfence context, so port 0 stays tied off until a future
  // virtually addressed DMA/matrix consumer owns a context (reports/21 section 21.69.5). The
  // TLB returns per-port cause and page size; HBLSU's two-page translator consumes them
  // directly, HOLSU reconstructs the full VA from its VPN request and gets the same cause
  // and size an access would need. Responses are consumed in the cycle they are asserted:
  // HBLSU acks only while waiting on its own response, HOLSU is always in P_WAIT when a
  // walk it requested is answered.
  assign l2_req_valid[0]    = 1'b0;
  assign l2_req_vaddr[0]    = '0;
  assign l2_req_asid[0]     = '0;
  assign l2_req_priv[0]     = '0;
  assign l2_req_is_store[0] = 1'b0;
  assign l2_req_sum[0]      = 1'b0;
  assign l2_req_mxr[0]      = 1'b0;
  assign l2_rsp_ack[0]      = 1'b0;

  assign l2_req_valid[1]    = hb_xlk_valid;
  assign l2_req_vaddr[1]    = hb_xlk_vaddr;
  assign l2_req_asid[1]     = hb_xlk_asid;
  assign l2_req_priv[1]     = xlat_priv_i;
  assign l2_req_is_store[1] = hb_xlk_is_store;
  assign l2_req_sum[1]      = xlat_sum_i;
  assign l2_req_mxr[1]      = xlat_mxr_i;
  assign l2_rsp_ack[1]      = hb_xlk_ack;
  assign hb_xlk_ready       = l2_req_ready[1];

  assign l2_req_valid[2]    = holsu_ptw_req_valid;
  assign l2_req_vaddr[2]    = {holsu_ptw_req_vpn, 12'b0};
  assign l2_req_asid[2]     = xlat_asid_i;
  assign l2_req_priv[2]     = xlat_priv_i;
  assign l2_req_is_store[2] = holsu_ptw_store;
  assign l2_req_sum[2]      = xlat_sum_i;
  assign l2_req_mxr[2]      = xlat_mxr_i;
  assign holsu_ptw_req_ready = l2_req_ready[2];
  assign holsu_ptw_rsp_valid = l2_rsp_valid[2];
  assign holsu_ptw_rsp_ppn   = l2_rsp_ppn[2];
  assign holsu_ptw_rsp_size  = l2_rsp_size[2];
  assign holsu_ptw_rsp_fault = l2_rsp_fault[2];
  assign holsu_ptw_rsp_cause = l2_rsp_cause[2];
  assign l2_rsp_ack[2]       = l2_rsp_valid[2];

  generate
    if (XLAT_EN) begin : gen_xlat
      logic l2_ptw_valid, l2_ptw_ready;
      logic [63:0] l2_ptw_vaddr;
      logic [8:0]  l2_ptw_asid;
      logic ptw_flush;
      logic [2:0] l2_pending;
      logic [31:0] l2_perf_hit, l2_perf_miss, l2_perf_fill;
      logic [31:0] l2_perf_fault, l2_perf_sfence, l2_perf_mreq;

      assign ptw_flush = kill || sfence_valid_i;

      sxrv_l2tlb i_l2tlb (
          .clk_i             (clk_i),
          .rst_ni            (rst_ni),
          .flush_i           (kill),
          .req_valid_i       (l2_req_valid),
          .req_ready_o       (l2_req_ready),
          .req_vaddr_i       (l2_req_vaddr),
          .req_asid_i        (l2_req_asid),
          .req_priv_i        (l2_req_priv),
          .req_is_store_i    (l2_req_is_store),
          .req_sum_i         (l2_req_sum),
          .req_mxr_i         (l2_req_mxr),
          .rsp_valid_o       (l2_rsp_valid),
          .rsp_ack_i         (l2_rsp_ack),
          .rsp_ppn_o         (l2_rsp_ppn),
          .rsp_size_o        (l2_rsp_size),
          .rsp_fault_o       (l2_rsp_fault),
          .rsp_cause_o       (l2_rsp_cause),
          .ptw_valid_o       (l2_ptw_valid),
          .ptw_ready_i       (l2_ptw_ready),
          .ptw_vaddr_o       (l2_ptw_vaddr),
          .ptw_asid_o        (l2_ptw_asid),
          .ptw_rsp_valid_i   (ptw_rsp_valid),
          .ptw_rsp_ppn_i     (ptw_rsp_ppn),
          .ptw_rsp_perm_i    (ptw_rsp_perm),
          .ptw_rsp_u_i       (ptw_rsp_u),
          .ptw_rsp_g_i       (ptw_rsp_g),
          .ptw_rsp_a_i       (ptw_rsp_a),
          .ptw_rsp_d_i       (ptw_rsp_d),
          .ptw_rsp_size_i    (ptw_rsp_size),
          .ptw_rsp_fault_i   (ptw_rsp_fault),
          .ptw_rsp_fclass_i  (ptw_rsp_fclass),
          .sfence_valid_i    (sfence_valid_i),
          .sfence_asid_i     (sfence_asid_i),
          .sfence_all_asids_i(sfence_all_asids_i),
          .sfence_vaddr_i    (sfence_vaddr_i),
          .sfence_page_i     (sfence_page_i),
          .pending_o         (l2_pending),
          .perf_hit_o        (l2_perf_hit),
          .perf_miss_o       (l2_perf_miss),
          .perf_fill_o       (l2_perf_fill),
          .perf_fault_o      (l2_perf_fault),
          .perf_sfence_o     (l2_perf_sfence),
          .perf_m_req_o      (l2_perf_mreq)
      );

      sxrv_ptw i_ptw (
          .clk_i          (clk_i),
          .rst_ni         (rst_ni),
          .flush_i        (ptw_flush),
          .satp_ppn_i     (xlat_satp_ppn_i),
          .mode_sv39_i    (xlat_mode_sv39_i),
          .req_valid_i    (l2_ptw_valid),
          .req_ready_o    (l2_ptw_ready),
          .req_vaddr_i    (l2_ptw_vaddr),
          .req_asid_i     (l2_ptw_asid),
          .rsp_valid_o    (ptw_rsp_valid),
          .rsp_ready_i    (1'b1),
          .rsp_ppn_o      (ptw_rsp_ppn),
          .rsp_perm_o     (ptw_rsp_perm),
          .rsp_u_o        (ptw_rsp_u),
          .rsp_g_o        (ptw_rsp_g),
          .rsp_a_o        (ptw_rsp_a),
          .rsp_d_o        (ptw_rsp_d),
          .rsp_size_o     (ptw_rsp_size),
          .rsp_fault_o    (ptw_rsp_fault),
          .rsp_fclass_o   (ptw_rsp_fclass),
          .rsp_vaddr_o    (ptw_rsp_vaddr),
          .rsp_asid_o     (ptw_rsp_asid),
          .mem_valid_o    (ptw_mem_valid),
          .mem_ready_i    (ptw_mem_ready),
          .mem_addr_o     (ptw_mem_addr),
          .mem_rvalid_i   (ptw_mem_rvalid),
          .mem_rdata_i    (ptw_mem_rdata),
          .mem_rresp_i    (ptw_mem_rresp),
          .busy_o         (ptw_busy),
          .perf_walks_o   (ptw_perf_walks),
          .perf_pte_o     (ptw_perf_pte),
          .perf_faults_o  (ptw_perf_faults),
          .perf_refused_o (ptw_perf_refused),
          .perf_flush_o   (ptw_perf_flush)
      );
    end else begin : gen_no_xlat
      assign l2_req_ready       = '0;
      assign l2_rsp_valid       = '0;
      assign l2_rsp_ppn         = '0;
      assign l2_rsp_size        = '0;
      assign l2_rsp_fault       = '0;
      assign l2_rsp_cause       = '0;
      assign ptw_rsp_valid      = 1'b0;
      assign ptw_rsp_ppn        = '0;
      assign ptw_rsp_perm       = '0;
      assign ptw_rsp_u          = 1'b0;
      assign ptw_rsp_g          = 1'b0;
      assign ptw_rsp_a          = 1'b0;
      assign ptw_rsp_d          = 1'b0;
      assign ptw_rsp_size       = '0;
      assign ptw_rsp_fault      = 1'b0;
      assign ptw_rsp_fclass     = sxrv_pkg::SXRV_FC_NONE;
      assign ptw_rsp_vaddr      = '0;
      assign ptw_rsp_asid       = '0;
      assign ptw_mem_valid      = 1'b0;
      assign ptw_mem_addr       = '0;
      assign ptw_busy           = 1'b0;
      assign ptw_perf_walks     = '0;
      assign ptw_perf_pte       = '0;
      assign ptw_perf_faults    = '0;
      assign ptw_perf_refused   = '0;
      assign ptw_perf_flush     = '0;
    end
  endgenerate

  // The two memory units share the backend's single AXI4 master. Dispatch serialisation above
  // guarantees that only one of them is ever live, so the master is a mux and not an arbiter:
  // the unit that is busy owns the channel, and ownership cannot change with beats in flight
  // because a unit is not ready again until it has consumed every response of its own
  // operation. The read and write data inputs fan out to both, which is free because the idle
  // unit never asserts a ready.
  logic mem_sel_sfu;
  localparam logic [2:0] DESC_ARSIZE = 3'($clog2(AXI_DATA_W / 8));
  // The dedicated PTE-read RID. HBLSU/HOLSU carry a lane index on the low bits of RID, so the
  // PTW's ID must be one no lane can produce; all-ones is outside the LANES range (LANES <= 8).
  localparam logic [AXI_ID_W-1:0] PTW_RID = {AXI_ID_W{1'b1}};
  localparam int unsigned BUS_WORDS = AXI_DATA_W / 64;

  assign mem_sel_sfu   = sfu_tbl_busy;
  assign mem_sel_holsu = holsu_busy && !mem_sel_sfu;

  // ---------------------------------------------------------------- AR arbiter
  // The translation walker can need a PTE read while a memory unit has its own AR traffic in
  // flight, so the AR channel is an arbiter and not a mux. A source that presents VALID and is
  // not accepted holds the channel until its handshake, as AXI requires the address to stay
  // stable; between handshakes PTW goes first because a unit blocked on translation cannot make
  // progress otherwise. Write channels stay the old mux: only HBLSU/HOLSU/SFU write, and their
  // dispatch gates keep them mutually exclusive.
  typedef enum logic [1:0] {AR_HB = 2'd0, AR_HOLSU = 2'd1, AR_SFU = 2'd2, AR_PTW = 2'd3} ar_owner_e;
  ar_owner_e ar_sel, ar_owner_q;
  logic      ar_lock_q;
  logic      sfu_ar_valid, hb_ar_valid_s, holsu_ar_valid_s;
  logic      ar_sel_valid;

  assign sfu_ar_valid   = sfu_desc_arvalid;
  assign hb_ar_valid_s  = hb_axi_arvalid;
  assign holsu_ar_valid_s = holsu_axi_arvalid;

  always_comb begin
    ar_sel = AR_HB;
    if (ar_lock_q) begin
      ar_sel = ar_owner_q;
    end else if (ptw_mem_valid && XLAT_EN) begin
      ar_sel = AR_PTW;
    end else if (mem_sel_sfu) begin
      ar_sel = AR_SFU;
    end else if (mem_sel_holsu) begin
      ar_sel = AR_HOLSU;
    end else begin
      ar_sel = AR_HB;
    end
    unique case (ar_sel)
      AR_HB:    ar_sel_valid = hb_ar_valid_s;
      AR_HOLSU: ar_sel_valid = holsu_ar_valid_s;
      AR_SFU:   ar_sel_valid = sfu_ar_valid;
      default:  ar_sel_valid = ptw_mem_valid;
    endcase
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ar_lock_q  <= 1'b0;
      ar_owner_q <= AR_HB;
    end else if (kill) begin
      ar_lock_q <= 1'b0;
    end else if (ar_sel_valid) begin
      if (axi_arready_i) begin
        ar_lock_q <= 1'b0;
      end else if (!ar_lock_q) begin
        ar_lock_q  <= 1'b1;
        ar_owner_q <= ar_sel;
      end
    end else if (ar_lock_q) begin
      // The locked source dropped its request (a unit flushed): release the channel.
      ar_lock_q <= 1'b0;
    end
  end

  logic [AXI_ID_W-1:0] ar_id_m;
  logic [31:0]         ar_addr_m;
  logic [7:0]          ar_len_m;
  logic [2:0]          ar_size_m;
  logic [1:0]          ar_burst_m;
  logic                ar_valid_m;

  always_comb begin
    unique case (ar_sel)
      AR_PTW: begin
        ar_id_m    = PTW_RID;
        ar_addr_m  = 32'(ptw_mem_addr);
        ar_len_m   = 8'd0;
        ar_size_m  = 3'd3;          // one 8-byte PTE
        ar_burst_m = 2'b01;
        ar_valid_m = ptw_mem_valid && XLAT_EN;
      end
      AR_SFU: begin
        ar_id_m    = '0;
        ar_addr_m  = sfu_desc_araddr;
        ar_len_m   = 8'd0;
        ar_size_m  = DESC_ARSIZE;
        ar_burst_m = 2'b01;
        ar_valid_m = sfu_ar_valid;
      end
      AR_HOLSU: begin
        ar_id_m    = holsu_axi_arid;
        ar_addr_m  = holsu_axi_araddr;
        ar_len_m   = holsu_axi_arlen;
        ar_size_m  = holsu_axi_arsize;
        ar_burst_m = holsu_axi_arburst;
        ar_valid_m = holsu_ar_valid_s;
      end
      default: begin
        ar_id_m    = hb_axi_arid;
        ar_addr_m  = hb_axi_araddr;
        ar_len_m   = hb_axi_arlen;
        ar_size_m  = hb_axi_arsize;
        ar_burst_m = hb_axi_arburst;
        ar_valid_m = hb_ar_valid_s;
      end
    endcase
  end

  assign axi_arid_o    = ar_id_m;
  assign axi_araddr_o  = ar_addr_m;
  assign axi_arlen_o   = ar_len_m;
  assign axi_arsize_o  = ar_size_m;
  assign axi_arburst_o = ar_burst_m;
  assign axi_arvalid_o = ar_valid_m;

  assign hb_axi_arready    = axi_arready_i && (ar_sel == AR_HB);
  assign holsu_axi_arready = axi_arready_i && (ar_sel == AR_HOLSU);
  assign sfu_desc_arready  = axi_arready_i && (ar_sel == AR_SFU);
  assign ptw_mem_ready     = axi_arready_i && (ar_sel == AR_PTW) && XLAT_EN;

  // ---------------------------------------------------------------- R channel demux
  // One PTE read outstanding at a time; its response is selected from the aligned bus window by
  // the accepted PTE address's word index (the SoC memory returns the whole 64-byte window even
  // for a narrow read, and a standard slave puts the narrow word in that same lane). The memory
  // units never see the PTW's RID beat, so RID 15 cannot be mistaken for lane 7/3 data.
  logic ptw_out_q;
  logic [31:0] ptw_addr_q;
  logic [63:0] ptw_beat_word;
  logic ptw_rbeat;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ptw_out_q  <= 1'b0;
      ptw_addr_q <= '0;
    end else begin
      if (ptw_mem_valid && ptw_mem_ready) begin
        ptw_out_q  <= 1'b1;
        ptw_addr_q <= 32'(ptw_mem_addr);
      end else if (ptw_rbeat) begin
        ptw_out_q  <= 1'b0;
      end
    end
  end

  logic [2:0] ptw_word_sel;
  always_comb begin
    // Word inside the beat. BUS_WORDS is a power of two (512-bit bus -> 8), so this is the low
    // address bits that select a 64-bit word in the aligned bus window.
    ptw_word_sel = (BUS_WORDS > 1) ? 3'((ptw_addr_q >> 3) & (BUS_WORDS - 1)) : 3'd0;
    ptw_beat_word = '0;
    for (int unsigned w = 0; w < BUS_WORDS; w++)
      if (ptw_word_sel == 3'(w)) ptw_beat_word = axi_rdata_i[64*w +: 64];
  end

  assign ptw_rbeat     = ptw_out_q && axi_rvalid_i && (axi_rid_i == PTW_RID);
  assign ptw_mem_rvalid = ptw_rbeat;
  assign ptw_mem_rdata  = ptw_beat_word;
  assign ptw_mem_rresp  = axi_rresp_i;
  assign unit_rvalid    = axi_rvalid_i && (axi_rid_i != PTW_RID);

  assign axi_rready_o  = ptw_rbeat ? 1'b1 :
                         (mem_sel_sfu ? sfu_desc_rready :
                          (mem_sel_holsu ? holsu_axi_rready : hb_axi_rready));

  assign axi_awid_o    = mem_sel_sfu ? '0               : (mem_sel_holsu ? holsu_axi_awid    : hb_axi_awid);
  assign axi_awaddr_o  = mem_sel_sfu ? 32'd0           : (mem_sel_holsu ? holsu_axi_awaddr  : hb_axi_awaddr);
  assign axi_awlen_o   = mem_sel_sfu ? 8'd0            : (mem_sel_holsu ? holsu_axi_awlen   : hb_axi_awlen);
  assign axi_awsize_o  = mem_sel_sfu ? DESC_ARSIZE     : (mem_sel_holsu ? holsu_axi_awsize  : hb_axi_awsize);
  assign axi_awburst_o = mem_sel_sfu ? 2'b01           : (mem_sel_holsu ? holsu_axi_awburst : hb_axi_awburst);
  assign axi_awvalid_o = mem_sel_sfu ? 1'b0            : (mem_sel_holsu ? holsu_axi_awvalid : hb_axi_awvalid);
  assign axi_wdata_o   = mem_sel_sfu ? '0              : (mem_sel_holsu ? holsu_axi_wdata   : hb_axi_wdata);
  assign axi_wstrb_o   = mem_sel_sfu ? '0              : (mem_sel_holsu ? holsu_axi_wstrb   : hb_axi_wstrb);
  assign axi_wlast_o   = mem_sel_sfu ? 1'b0            : (mem_sel_holsu ? holsu_axi_wlast   : hb_axi_wlast);
  assign axi_wvalid_o  = mem_sel_sfu ? 1'b0            : (mem_sel_holsu ? holsu_axi_wvalid  : hb_axi_wvalid);
  assign axi_bready_o  = mem_sel_sfu ? 1'b0            : (mem_sel_holsu ? holsu_axi_bready  : hb_axi_bready);

  assign sfu_desc_rvalid  = mem_sel_sfu && unit_rvalid;
  assign sfu_desc_rdata   = axi_rdata_i[63:0];
  assign sfu_desc_rresp   = axi_rresp_i;
  assign sfu_desc_rlast   = axi_rlast_i;

  // ---------------------------------------------------------------------------
  // Units: the matrix unit, and the reserved slots (SFU, DMA, PERM and the encodings nothing
  // claims yet)
  //
  // The reserved slots accept the operation and complete it with a fault, which the sequencer
  // converts into a precise trap. The MXU is the first of them to be real: it decodes
  // `vmmacc.k32` and computes it, and everything around this instantiation - the port router,
  // the completion channel, the queue - was already there when it was a null, which is the
  // whole point of having built it that way.
  // ---------------------------------------------------------------------------
  // Per-unit completion counters, the `perf_done_o` of every slot. None of them has a consumer in
  // the backend yet - the perf channel counts the VFU's own - so the array is an observation
  // surface for a bench reading into the hierarchy rather than a signal the backend uses.
  logic [31:0] fu_done [NUM_FU];
  // Operand streaming frontend: DMA write beats whose destination falls in the panel window are
  // diverted into `sxrv_mx_feed`, which assembles rows and fills the two operand panel stores
  // through separate A/B write ports. The feed owns the panel lifecycle (FREE/FILLING/READY/
  // ACTIVE/RELEASE) and tells the MXU when a pass has claimed and released a panel.
  logic                      mx_dma_panel_valid;
  logic                      mx_dma_panel_ready;
  logic [31:0]               mx_dma_panel_addr;
  logic [AXI_DATA_W-1:0]     mx_dma_panel_data;
  logic [AXI_DATA_W/8-1:0]   mx_dma_panel_strb;
  logic                      mx_dma_panel_last;
  logic                      mx_dma_panel_err;
  logic                      mx_dma_panel_fault;
  logic                      mx_dma_panel_eol;
  logic                      mx_dma_panel_idle;
  logic                      mx_dma_panel_wr_idle;
  logic                      mx_a_wr_en, mx_a_wr_start, mx_a_wr_commit, mx_a_wr_panel;
  logic [2:0]                mx_a_wr_step;
  logic [MX_N-1:0][31:0]     mx_a_wr_data;
  logic                      mx_a_wr1_en;
  logic [2:0]                mx_a_wr1_step;
  logic [MX_N-1:0][31:0]     mx_a_wr1_data;
  logic                      mx_a_wr_ready;
  logic                      mx_b_wr_en, mx_b_wr_start, mx_b_wr_commit, mx_b_wr_panel;
  logic [2:0]                mx_b_wr_step;
  logic [MX_N-1:0][31:0]     mx_b_wr_data;
  logic                      mx_b_wr1_en;
  logic [2:0]                mx_b_wr1_step;
  logic [MX_N-1:0][31:0]     mx_b_wr1_data;
  logic                      mx_b_wr_ready;
  logic                      mx_feed_abort;
  logic                      mx_panel_claim_valid, mx_panel_claim_panel;
  logic                      mx_panel_release_valid, mx_panel_release_panel;
  logic                      mx_panel_cancel_valid, mx_panel_cancel_panel;
  logic                      mx_byp_valid, mx_byp_ready, mx_byp_operand, mx_byp_panel;
  logic [2:0]                mx_byp_step, mx_byp1_step;
  logic [MX_N-1:0][31:0]     mx_byp_data, mx_byp1_data;
  logic                      mx_byp_start, mx_byp_commit, mx_byp1_valid, mx_byp_abort;
  logic [3:0][2:0]           mx_feed_panel_state;
  logic [31:0]               mx_feed_commits, mx_feed_aborts, mx_feed_stalls;
  localparam int unsigned MX_AID_W = (MX_NTILES > 1) ? $clog2(MX_NTILES) : 1;
  logic [MX_AID_W-1:0]       mxu_tile_rd_id;

  // Matrix-stream producer/group sideband, declared here because the DMA generate below connects
  // the auxiliary descriptor engine port and the stream manager sits beside the feed.
  logic                      mx_aux_valid, mx_aux_exec;
  logic [31:0]               mx_aux_addr;
  logic [255:0]              mx_aux_desc_i, mx_aux_desc_o;
  logic                      mx_aux_ready, mx_aux_done, mx_aux_fault, mx_aux_fault_row;
  logic                      mx_stream_start_valid;
  logic                      mx_stream_start_ready, mx_stream_start_fault;
  logic [31:0]               mx_stream_start_desc_addr;
  logic [2:0]                mx_stream_start_tag;
  logic                      mx_stream_alloc_valid;
  logic [2:0]                mx_stream_alloc_tag;
  logic [sxrv_pkg::DMA_TAGS-1:0]       mx_group_tag_busy;
  logic                      mx_group_any;
  logic [sxrv_pkg::DMA_TAGS-1:0][7:0]  mx_group_gen;
  logic                      mx_desc_valid, mx_desc_bad;
  logic [2:0]                mx_desc_tag, mx_desc_bad_tag;
  logic [3:0]                mx_desc_bad_cause;
  sxrv_pkg::mxstream_desc_t  mx_desc_data;
  logic                      mx_prod_block_valid, mx_producer_done_valid;
  logic [2:0]                mx_prod_block_tag, mx_producer_done_tag;
  logic [15:0]               mx_prod_block_seq;
  logic                      mx_prod_fault_valid;
  logic [2:0]                mx_prod_fault_tag;
  logic [15:0]               mx_prod_fault_seq;
  logic                      mx_prod_fault_operand;
  logic [3:0]                mx_prod_fault_cause;
  logic [31:0]               mx_prod_fault_addr;
  sxrv_pkg::mxstream_panel_meta_t mx_fill_meta;
  sxrv_pkg::mxstream_panel_meta_t mx_panel_meta [4];
  logic                      mx_clear_ready;
  logic                      mx_stream_busy_sink;

  // The tile readback names accumulator 0, which is what a `.h`/`.v` read of a one-tile program
  // wants; the field travels with `vld.acc` when that path is routed (§16.8).
  assign mxu_tile_rd_id   = '0;

  // The matrix unit's observation ports - the tile readback, its busy flag, the active shadow and
  // its pass counter. None of them has a consumer in the backend: `perf_done_o` is what the perf
  // channel counts, and everything else belongs to a bench or to a future `.h`/`.v` consumer.
  // Declared as sinks rather than left as open pins, because PINCONNECTEMPTY is right - an
  // unconnected output is a signal nobody is listening to.
  /* verilator lint_off UNUSEDSIGNAL */
  logic [MX_N-1:0][31:0]        mxu_tile_rd_sink;
  logic                         mxu_busy_sink;
  logic                         mxu_gate_sink;
  logic [MX_N-1:0][MX_N-1:0][31:0] mxu_tile_sink;
  logic [31:0]                  mxu_cycles_sink;
  logic [31:0]                  mxu_reload_sink;
  logic [31:0]                  mxu_retire_wait_sink;
  logic [31:0]                  mxu_fedp_sink;
  logic [31:0]                  mxu_stall_sink;
  logic [31:0]                  mxu_bridge_busy_perf;
  logic [31:0]                  mxu_bridge_fill_stall_perf;
  logic [31:0]                  mxu_bridge_drain_stall_perf;
  logic [31:0]                  mxu_bridge_copy_cycles_perf;
  logic [31:0]                  mxu_bridge_bytes_perf;
  /* verilator lint_on UNUSEDSIGNAL */
  logic [31:0]                  mxu_wait_rvv_perf;

  for (genvar f = 0; f < NUM_FU; f++) begin : gen_reserved
    if (f == int'(sxrv_pkg::FU_SFU)) begin : gen_sfu
      assign fu_done[f] = sfu_perf_done;
    end else if (f == int'(sxrv_pkg::FU_MXU)) begin : gen_mxu
      sxrv_mxu #(
          .N    (MX_N),
          .EPW  (MX_EPW),
          .LANES(N_LANES),
          .ELEMS(ELEMS),
          .REGS (REGS),
          .NTILES(MX_NTILES),
          .PHYS_TILES(MX_PHYS_TILES)
      ) u_mxu (
          .clk_i          (clk_i),
          .rst_ni         (rst_ni),
          .flush_i        (kill),
          .disp_valid_i   (unit_valid[f]),
          .disp_ready_o   (unit_ready[f]),
          .disp_req_i     (unit_req[f]),
          .done_valid_o   (done_valid_o[f]),
          .done_o         (done_o[f]),
          .perf_done_o    (fu_done[f]),
          .bridge_busy_o  (mxu_bridge_busy),
          .br_fill_en_o   (mxu_br_fill_en),
          .br_fill_reg_o  (mxu_br_fill_reg),
          .br_fill_elem_o (mxu_br_fill_elem),
          .br_fill_data_o (mxu_br_fill_data),
          .br_fill_be_o   (mxu_br_fill_be),
          .br_fill_ready_i(lane_fill_ready),
          .br_drain_en_o  (mxu_br_drain_en),
          .br_drain_reg_o (mxu_br_drain_reg),
          .br_drain_elem_o(mxu_br_drain_elem),
          .br_drain_valid_i(lane_drain_valid),
          .br_drain_data_i(lane_drain_data),
          .br_drain_ready_i(lane_drain_ready),
          .br_drain_win_ready_i(lane_drain_win_ready),
          // VRF -> operand panel bypass: the feed's panel state is the ownership oracle and
          // the bypass write channel goes back to the feed's single write-port arbiter.
          .panel_state_i  (mx_feed_panel_state),
          .byp_valid_o    (mx_byp_valid),
          .byp_ready_i    (mx_byp_ready),
          .byp_operand_o  (mx_byp_operand),
          .byp_panel_o    (mx_byp_panel),
          .byp_step_o     (mx_byp_step),
          .byp_data_o     (mx_byp_data),
          .byp_start_o    (mx_byp_start),
          .byp_commit_o   (mx_byp_commit),
          .byp1_valid_o   (mx_byp1_valid),
          .byp1_step_o    (mx_byp1_step),
          .byp1_data_o    (mx_byp1_data),
          .byp_abort_o    (mx_byp_abort),
          // The commit grant, on the same wires the memory units take. A matrix drain writes the
          // accumulator tile, so it is gated exactly as a store is: the sequencer only grants it
          // once the instruction is the head and nothing older can still fault or be squashed
          // (reports/16 section 16.19). The MXU draws the grant from the matrix unit's own opcode
          // (`sxrv_pkg::sxrv_needs_commit`), so this is one connection per unit and not a second
          // notion of commit.
          .commit_valid_i (st_commit_valid_i),
          .commit_idx_i   (st_commit_idx_i),
          .commit_xid_i   (st_commit_xid_i),
          .ret_commit_valid_i(ret_commit_valid_i),
          .ret_commit_idx_i  (ret_commit_idx_i),
          .ret_commit_xid_i  (ret_commit_xid_i),
          // The streaming frontend's two operand write ports and panel sideband.
          .op_abort_i     (mx_feed_abort),
          .op_clear_ready_i(mx_clear_ready),
          .op_release_auto_i(1'b1),
          .op_strict_i    (1'b1),
          .op_a_wr_en_i   (mx_a_wr_en),
          .op_a_wr_start_i(mx_a_wr_start),
          .op_a_wr_commit_i(mx_a_wr_commit),
          .op_a_wr_panel_i(mx_a_wr_panel),
          .op_a_wr_step_i (mx_a_wr_step),
          .op_a_wr_data_i (mx_a_wr_data),
          .op_a_wr1_en_i  (mx_a_wr1_en),
          .op_a_wr1_step_i(mx_a_wr1_step),
          .op_a_wr1_data_i(mx_a_wr1_data),
          .op_a_wr_ready_o(mx_a_wr_ready),
          .op_b_wr_en_i   (mx_b_wr_en),
          .op_b_wr_start_i(mx_b_wr_start),
          .op_b_wr_commit_i(mx_b_wr_commit),
          .op_b_wr_panel_i(mx_b_wr_panel),
          .op_b_wr_step_i (mx_b_wr_step),
          .op_b_wr_data_i (mx_b_wr_data),
          .op_b_wr1_en_i  (mx_b_wr1_en),
          .op_b_wr1_step_i(mx_b_wr1_step),
          .op_b_wr1_data_i(mx_b_wr1_data),
          .op_b_wr_ready_o(mx_b_wr_ready),
          .op_claim_valid_o(mx_panel_claim_valid),
          .op_claim_panel_o(mx_panel_claim_panel),
          .op_release_valid_o(mx_panel_release_valid),
          .op_release_panel_o(mx_panel_release_panel),
          .op_cancel_valid_o(mx_panel_cancel_valid),
          .op_cancel_panel_o(mx_panel_cancel_panel),
          // The tile's `.h`/`.v` path. `vld.acc` decodes to `FU_HBLSU`, so nobody in this build
          // reads the tile; the port is tied off rather than left dangling so that the day the
          // load-store unit owns it, the connection is a name and not a redesign.
          .tile_rd_en_i   (1'b0),
          .tile_rd_sel_i  (1'b0),
          .tile_rd_idx_i  ('0),
          .tile_rd_id_i   (mxu_tile_rd_id),
          .tile_rd_data_o (mxu_tile_rd_sink),
          .busy_o         (mxu_busy_sink),
          .commit_wait_o  (mxu_gate_sink),
          .tile_o         (mxu_tile_sink),
          .perf_cycles_o  (mxu_cycles_sink),
          .perf_reload_o  (mxu_reload_sink),
          .perf_retire_wait_o(mxu_retire_wait_sink),
          .perf_fedp_active_o(mxu_fedp_sink),
          .perf_operand_stall_o(mxu_stall_sink),
          .perf_bridge_busy_o(mxu_bridge_busy_perf),
          .perf_bridge_fill_stall_o(mxu_bridge_fill_stall_perf),
          .perf_bridge_drain_stall_o(mxu_bridge_drain_stall_perf),
          .perf_bridge_copy_cycles_o(mxu_bridge_copy_cycles_perf),
          .perf_bridge_bytes_o(mxu_bridge_bytes_perf),
          .perf_mxu_wait_rvv_o(mxu_wait_rvv_perf)
      );
    end else if (f == int'(sxrv_pkg::FU_DMA)) begin : gen_dma
      // The copy engine and its port. `dma.2d` is a *launch*: the instruction completes when the
      // descriptor has been accepted, and the copy runs for however long it runs. That is why the
      // completion channel here is the start handshake and not the end of the copy - the end is the
      // bitmap, which `dma.wait` reads.
      //
      // A launch writes memory on a bus of its own, so it takes the same pre-retire permission as a
      // store: the descriptor is not accepted until the queue's grant names this exact (idx, xid)
      // head entry. Before that an older instruction could still fault or be redirected, and a copy
      // already in flight could not be recalled. The grant is part of both the offer and the ready,
      // so the unit accepts exactly what the queue counts as dispatched.
      logic                 dma_commit_match;
      logic                 dma_ready_raw;
      logic                 dma_offer_valid;
      logic                 dma_start;
      logic                 is_mxstart;
      logic                 mx_start_offer;
      logic                 mx_start_fire;
      logic                 launch_fire;
      // Observation ports without a consumer in this build: the busy flag restates raw engine
      // readiness, and the three counters belong to a perf channel that has not been widened to
      // the DMA.
      /* verilator lint_off UNUSEDSIGNAL */
      logic                 dma_busy;
      logic [31:0]          dma_bytes, dma_ops, dma_tx;
      /* verilator lint_on UNUSEDSIGNAL */

      assign dma_commit_match = st_commit_valid_i &&
                                (st_commit_idx_i == unit_req[f].idx) &&
                                (st_commit_xid_i == unit_req[f].xid);
      assign is_mxstart       = (unit_req[f].op == sxrv_pkg::OP_DMA2D) &&
                                unit_req[f].instr[31];
      // A normal dma.2d launch is held while a matrix stream owns the tag namespace; the stream
      // start itself is always accepted so an occupied tag returns a precise start fault rather
      // than waiting forever in the queue.
      assign dma_offer_valid  = unit_valid[f] && dma_commit_match && !kill &&
                                !is_mxstart && !mx_group_any;
      assign mx_start_offer   = unit_valid[f] && dma_commit_match && !kill && is_mxstart;
      assign unit_ready[f]    = dma_commit_match && !kill &&
                                (is_mxstart ? mx_stream_start_ready
                                            : (dma_ready_raw && !mx_group_any));
      assign dma_start        = dma_offer_valid && dma_ready_raw;
      assign mx_start_fire    = mx_start_offer && mx_stream_start_ready;
      assign launch_fire      = dma_start || mx_start_fire;
      assign mx_stream_start_valid     = mx_start_offer;
      assign mx_stream_start_desc_addr = unit_req[f].rs1[31:0];
      assign mx_stream_start_tag       = unit_req[f].instr[30:28];

      // A unit's completion is a pulse with the index and the transaction id of the operation it
      // finished; the launch's is the cycle the descriptor was taken. The record is built in
      // registers and *assigned* to the port, because every other branch of this generate drives
      // its slice from a module instance: a procedural drive of the same vector next to a
      // continuous one is the mix Verilator rejects, and it is right to.
      logic            dma_done_vld;
      sxrv_pkg::done_t dma_done_rec;

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          dma_done_vld      <= 1'b0;
          dma_done_rec      <= '0;
        end else begin
          dma_done_vld      <= launch_fire && !kill;
          if (launch_fire && !kill) begin
            dma_done_rec.idx  <= unit_req[f].idx;
            dma_done_rec.xid  <= unit_req[f].xid;
            dma_done_rec.data <= '0;
            dma_done_rec.fault<= mx_start_fire && mx_stream_start_fault;
            dma_done_rec.cause<= (mx_start_fire && mx_stream_start_fault) ? 4'd2 : 4'd0;
            dma_done_rec.flags<= '0;
            dma_done_rec.tval <= (mx_start_fire && mx_stream_start_fault) ?
                                 {32'h0, unit_req[f].instr} : '0;
          end
        end
      end

      assign done_valid_o[f] = dma_done_vld;
      assign done_o[f]       = dma_done_rec;

      sxrv_dma_axi #(
          .BYTES  (AXI_DATA_W / 8),
          .NTAGS  (sxrv_pkg::DMA_TAGS),
          // A/B pairs are two row bursts inside one descriptor (up to 8 beats at K=8, N=32);
          // an 8-beat FIFO lets both bursts queue together and OUTST=2 lets row B's AR issue
          // while row A's burst is still returning.
          .FIFO   (8),
          .ADDR_W (32),
          .AXI_ID_W(AXI_ID_W),
          // The burst is the engine's elastic buffer: a generator cannot ask for more beats than
          // the buffer that authorises them, so the two numbers are the same one.
          .MAXB   (8),
          .OUTST  (2),
          .PANEL_DST(1'b1),
          .PANEL_BASE(64'h0000_0000_4000_0000),
          .PANEL_SPAN(64'h0000_0000_0000_2000),
          .PANEL_WORDS(MX_N),
          .PANEL_MAX_STEPS(8)
      ) u_dma (
          .clk_i          (clk_i),
          .rst_ni         (rst_ni),
          // The launch is pre-retire permitted before the engine leaves idle, so a flush after it
          // belongs to a younger redirect and must not cancel a copy that was already committed to
          // memory. The standalone engine keeps its fetch-abort kill rule for callers that launch
          // without a commit gate; the backend never issues such a launch, so the kill is tied off
          // here instead of teaching the engine to distinguish the two cases.
          .flush_i        (1'b0),
          .start_valid_i  (dma_offer_valid),
          .start_ready_o  (dma_ready_raw),
          .desc_addr_i    (unit_req[f].rs1[31:0]),
          .busy_o         (dma_busy),
          .dma_done_o     (dma_done_o),
          .dma_fault_o    (dma_fault_o),
          .dma_kind_o     (dma_kind_o),
          .dma_ack_i      (dma_ack_i),
          .axi_arid_o     (dma_arid_o),
          .axi_araddr_o   (dma_araddr_o),
          .axi_arlen_o    (dma_arlen_o),
          .axi_arsize_o   (dma_arsize_o),
          .axi_arburst_o  (dma_arburst_o),
          .axi_arvalid_o  (dma_arvalid_o),
          .axi_arready_i  (dma_arready_i),
          .axi_rid_i      (dma_rid_i),
          .axi_rdata_i    (dma_rdata_i),
          .axi_rresp_i    (dma_rresp_i),
          .axi_rlast_i    (dma_rlast_i),
          .axi_rvalid_i   (dma_rvalid_i),
          .axi_rready_o   (dma_rready_o),
          .axi_awid_o     (dma_awid_o),
          .axi_awaddr_o   (dma_awaddr_o),
          .axi_awlen_o    (dma_awlen_o),
          .axi_awsize_o   (dma_awsize_o),
          .axi_awburst_o  (dma_awburst_o),
          .axi_awvalid_o  (dma_awvalid_o),
          .axi_awready_i  (dma_awready_i),
          .axi_wdata_o    (dma_wdata_o),
          .axi_wstrb_o    (dma_wstrb_o),
          .axi_wlast_o    (dma_wlast_o),
          .axi_wvalid_o   (dma_wvalid_o),
          .axi_wready_i   (dma_wready_i),
          .axi_bid_i      (dma_bid_i),
          .axi_bresp_i    (dma_bresp_i),
          .axi_bvalid_i   (dma_bvalid_i),
          .axi_bready_o   (dma_bready_o),
          .perf_bytes_o   (dma_bytes),
          .perf_ops_o     (dma_ops),
          .perf_tx_o      (dma_tx),
          .aux_valid_i    (mx_aux_valid),
          .aux_exec_i     (mx_aux_exec),
          .aux_addr_i     (mx_aux_addr),
          .aux_desc_i     (mx_aux_desc_i),
          .aux_ready_o    (mx_aux_ready),
          .aux_done_o     (mx_aux_done),
          .aux_fault_o    (mx_aux_fault),
          .aux_desc_o     (mx_aux_desc_o),
          .aux_fault_row_o(mx_aux_fault_row),
          .dst_panel_valid_o(mx_dma_panel_valid),
          .dst_panel_ready_i(mx_dma_panel_ready),
          .dst_panel_addr_o (mx_dma_panel_addr),
          .dst_panel_data_o (mx_dma_panel_data),
          .dst_panel_strb_o (mx_dma_panel_strb),
          .dst_panel_last_o (mx_dma_panel_last),
          .dst_panel_err_o  (mx_dma_panel_err),
          .dst_panel_fault_o(mx_dma_panel_fault),
          .dst_panel_eol_o  (mx_dma_panel_eol),
          .dst_panel_idle_i (mx_dma_panel_idle),
          .dst_panel_write_idle_i(mx_dma_panel_wr_idle)
      );

      // The copy engine's accept is its own start handshake; the queue counts a dispatch when the
      // port ready is high. The two must be the same event, so the engine cannot leave idle behind
      // the queue's back and the queue cannot count a launch the engine refused - the same
      // invariant as the two memory units below.
      // synopsys translate_off
      always_ff @(posedge clk_i) begin
        if (rst_ni)
          assert ((dma_start || mx_start_fire) == (unit_valid[f] && unit_ready[f]))
            else $error("sxrv_backend: DMA/stream accept and queue dispatch disagree for idx=%0d",
                        unit_req[f].idx);
      end
      // synopsys translate_on
    end else if ((f != int'(sxrv_pkg::FU_VFU)) && (f != int'(sxrv_pkg::FU_HBLSU)) &&
                 (f != int'(sxrv_pkg::FU_HOLSU)) &&
                 (f != int'(sxrv_pkg::FU_SFU)) &&
                 // Belt and braces: the branch above owns FU_MXU, and a reader should not have to
                 // reason about which of two overlapping conditions a generate picks.
                 (f != int'(sxrv_pkg::FU_MXU)) &&
                 (f != int'(sxrv_pkg::FU_DMA))) begin : gen_null
      sxrv_fu_null #(
          .FAULT_ON_USE (1'b1)
      ) u_null (
          .clk_i        (clk_i),
          .rst_ni       (rst_ni),
          .flush_i      (kill),
          .disp_valid_i (unit_valid[f]),
          .disp_ready_o (unit_ready[f]),
          .disp_req_i   (unit_req[f]),
          .done_valid_o (done_valid_o[f]),
          .done_o       (done_o[f]),
          .perf_done_o  (fu_done[f])
      );
    end
  end

  sxrv_mx_feed #(
      .N         (MX_N),
      .KM        (8),
      .BYTES     (AXI_DATA_W / 8),
      .ADDR_W    (32),
      .PANEL_BASE(32'h4000_0000)
  ) i_mx_feed (
      .clk_i                (clk_i),
      .rst_ni               (rst_ni),
      .dst_valid_i          (mx_dma_panel_valid),
      .dst_ready_o          (mx_dma_panel_ready),
      .dst_last_i           (mx_dma_panel_last),
      .dst_eol_i            (mx_dma_panel_eol),
      .dst_addr_i           (mx_dma_panel_addr),
      .dst_data_i           (mx_dma_panel_data),
      .dst_strb_i           (mx_dma_panel_strb),
      .dst_err_i            (mx_dma_panel_err),
      .dst_fault_i          (mx_dma_panel_fault),
      .dst_idle_o           (mx_dma_panel_idle),
      .dst_wr_idle_o        (mx_dma_panel_wr_idle),
      .fill_meta_i          (mx_fill_meta),
      .clear_ready_i        (mx_clear_ready),
      .panel_meta_o         (mx_panel_meta),
      .a_wr_en_o            (mx_a_wr_en),
      .a_wr_start_o         (mx_a_wr_start),
      .a_wr_commit_o        (mx_a_wr_commit),
      .a_wr_panel_o         (mx_a_wr_panel),
      .a_wr_step_o          (mx_a_wr_step),
      .a_wr_data_o          (mx_a_wr_data),
      .a_wr1_en_o           (mx_a_wr1_en),
      .a_wr1_step_o         (mx_a_wr1_step),
      .a_wr1_data_o         (mx_a_wr1_data),
      .a_wr_ready_i         (mx_a_wr_ready),
      .b_wr_en_o            (mx_b_wr_en),
      .b_wr_start_o         (mx_b_wr_start),
      .b_wr_commit_o        (mx_b_wr_commit),
      .b_wr_panel_o         (mx_b_wr_panel),
      .b_wr_step_o          (mx_b_wr_step),
      .b_wr_data_o          (mx_b_wr_data),
      .b_wr1_en_o           (mx_b_wr1_en),
      .b_wr1_step_o         (mx_b_wr1_step),
      .b_wr1_data_o         (mx_b_wr1_data),
      .b_wr_ready_i         (mx_b_wr_ready),
      .panel_claim_valid_i  (mx_panel_claim_valid),
      .panel_claim_panel_i  (mx_panel_claim_panel),
      .panel_release_valid_i(mx_panel_release_valid),
      .panel_release_panel_i(mx_panel_release_panel),
      .panel_cancel_valid_i  (mx_panel_cancel_valid),
      .panel_cancel_panel_i  (mx_panel_cancel_panel),
      .byp_valid_i          (mx_byp_valid),
      .byp_ready_o          (mx_byp_ready),
      .byp_operand_i        (mx_byp_operand),
      .byp_panel_i          (mx_byp_panel),
      .byp_step_i           (mx_byp_step),
      .byp_data_i           (mx_byp_data),
      .byp_start_i          (mx_byp_start),
      .byp_commit_i         (mx_byp_commit),
      .byp1_valid_i         (mx_byp1_valid),
      .byp1_step_i          (mx_byp1_step),
      .byp1_data_i          (mx_byp1_data),
      .byp_abort_i          (mx_byp_abort),
      .abort_o              (mx_feed_abort),
      .panel_state_o        (mx_feed_panel_state),
      .perf_commits_o       (mx_feed_commits),
      .perf_aborts_o        (mx_feed_aborts),
      .perf_stalls_o        (mx_feed_stalls)
  );

  // ---------------------------------------------------------------------------
  // Matrix-stream group manager and producer
  // ---------------------------------------------------------------------------
  sxrv_mx_group #(
      .TAGS (sxrv_pkg::DMA_TAGS)
  ) i_mx_group (
      .clk_i                 (clk_i),
      .rst_ni                (rst_ni),
      .alloc_valid_i         (mx_stream_alloc_valid),
      .alloc_tag_i           (mx_stream_alloc_tag),
      .tag_busy_o            (mx_group_tag_busy),
      .group_any_o           (mx_group_any),
      .gen_table_o           (mx_group_gen),
      .desc_valid_i          (mx_desc_valid),
      .desc_tag_i            (mx_desc_tag),
      .desc_i                (mx_desc_data),
      .desc_bad_i            (mx_desc_bad),
      .desc_bad_tag_i        (mx_desc_bad_tag),
      .desc_bad_cause_i      (mx_desc_bad_cause),
      .prod_block_valid_i    (mx_prod_block_valid),
      .prod_block_tag_i      (mx_prod_block_tag),
      .prod_block_seq_i      (mx_prod_block_seq),
      .producer_done_valid_i (mx_producer_done_valid),
      .producer_done_tag_i   (mx_producer_done_tag),
      .prod_fault_valid_i    (mx_prod_fault_valid),
      .prod_fault_tag_i      (mx_prod_fault_tag),
      .prod_fault_seq_i      (mx_prod_fault_seq),
      .prod_fault_operand_i  (mx_prod_fault_operand),
      .prod_fault_cause_i    (mx_prod_fault_cause),
      .prod_fault_addr_i     (mx_prod_fault_addr),
      .consume_valid_i       (ret_stream_valid_i),
      .consume_tag_i         (ret_stream_tag_i),
      .wait_ack_i            (mxwait_ack_i),
      .abort_valid_i         (ret_stream_abort_i),
      .abort_tag_i           (ret_stream_tag_i),
      .panel_state_i         (mx_feed_panel_state),
      .panel_meta_i          (mx_panel_meta),
      .producer_busy_i       (mx_stream_busy_sink),
      .status_o              (mxstream_status_o),
      .clear_ready_o         (mx_clear_ready)
  );

  sxrv_mx_stream #(
      .N      (MX_N),
      .BYTES  (AXI_DATA_W / 8),
      .ADDR_W (32),
      .TAGS   (sxrv_pkg::DMA_TAGS)
  ) i_mx_stream (
      .clk_i                 (clk_i),
      .rst_ni                (rst_ni),
      .start_valid_i         (mx_stream_start_valid),
      .start_ready_o         (mx_stream_start_ready),
      .start_desc_addr_i     (mx_stream_start_desc_addr),
      .start_tag_i           (mx_stream_start_tag),
      .start_fault_o         (mx_stream_start_fault),
      .alloc_valid_o         (mx_stream_alloc_valid),
      .alloc_tag_o           (mx_stream_alloc_tag),
      .group_tag_busy_i      (mx_group_tag_busy),
      .group_any_i           (mx_group_any),
      .group_gen_i           (mx_group_gen),
      .aux_valid_o           (mx_aux_valid),
      .aux_exec_o            (mx_aux_exec),
      .aux_addr_o            (mx_aux_addr),
      .aux_desc_o            (mx_aux_desc_i),
      .aux_ready_i           (mx_aux_ready),
      .aux_done_i            (mx_aux_done),
      .aux_fault_i           (mx_aux_fault),
      .aux_desc_data_i       (mx_aux_desc_o),
      .aux_fault_row_i       (mx_aux_fault_row),
      .desc_valid_o          (mx_desc_valid),
      .desc_tag_o            (mx_desc_tag),
      .desc_o                (mx_desc_data),
      .desc_bad_o            (mx_desc_bad),
      .desc_bad_tag_o        (mx_desc_bad_tag),
      .desc_bad_cause_o      (mx_desc_bad_cause),
      .prod_block_valid_o    (mx_prod_block_valid),
      .prod_block_tag_o      (mx_prod_block_tag),
      .prod_block_seq_o      (mx_prod_block_seq),
      .producer_done_valid_o (mx_producer_done_valid),
      .producer_done_tag_o   (mx_producer_done_tag),
      .prod_fault_valid_o    (mx_prod_fault_valid),
      .prod_fault_tag_o      (mx_prod_fault_tag),
      .prod_fault_seq_o      (mx_prod_fault_seq),
      .prod_fault_operand_o  (mx_prod_fault_operand),
      .prod_fault_cause_o    (mx_prod_fault_cause),
      .prod_fault_addr_o     (mx_prod_fault_addr),
      .fill_meta_o           (mx_fill_meta),
      .panel_state_i         (mx_feed_panel_state),
      .busy_o                (mx_stream_busy_sink)
  );

  // ---------------------------------------------------------------------------
  // Real-kernel mask / engine contention statistics
  // ---------------------------------------------------------------------------
  // These counters are cumulative from reset (like the mask prefetch counters) and
  // answer the five questions a masked kernel can ask: was a v0 prefetch window
  // denied the drain port, was it denied because a memory/bridge owner held it, was
  // a masked VALU offer held by the dispatch gate, did a narrowing/widening/perm
  // engine contend with the SFU for the shared SFU lane port, and did a narrowing
  // op specifically contend with the SFU.
  always_comb begin
    // Count only masked VALU offers held by a resource/port gate while the VFU itself is
    // idle: a plain VFU-busy wait is operation serialisation, not a collision with
    // memory/drain or the shared SFU/engine path.
    mask_dispatch_stall_c = 1'b0;
    for (int unsigned p = 0; p < DISP_PORTS; p++)
      if (disp_valid_i[p] && (disp_req_i[p].fu == sxrv_pkg::FU_VFU) &&
          disp_req_i[p].uses_mask && unit_ready[int'(sxrv_pkg::FU_VFU)] &&
          !unit_gate[int'(sxrv_pkg::FU_VFU)])
        mask_dispatch_stall_c = 1'b1;
    mask_drain_conflict_c = (|(vfu_mk_drain_en & lane_drain_win_ready)) &&
                            !vfu_mk_drain_gnt;
    mask_drain_mem_conflict_c = mask_drain_conflict_c &&
                                (hblsu_busy || holsu_busy || mxu_bridge_busy);
    narrow_sfu_conflict_c = ((vfu_narrow_offer || vfu_narrow_busy) &&
                             (sfu_offer || sfu_busy));
    engine_sfu_conflict_c = (((vfu_narrow_offer || vfu_widen_offer || vfu_perm_offer) ||
                              (vfu_narrow_busy || vfu_widen_busy || vfu_perm_busy)) &&
                             (sfu_offer || sfu_busy));
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      mask_drain_conflict_q     <= '0;
      mask_drain_mem_conflict_q <= '0;
      mask_dispatch_stall_q     <= '0;
      engine_sfu_conflict_q     <= '0;
      narrow_sfu_conflict_q     <= '0;
    end else begin
      if (mask_drain_conflict_c)     mask_drain_conflict_q <= mask_drain_conflict_q + 32'd1;
      if (mask_drain_mem_conflict_c) mask_drain_mem_conflict_q <= mask_drain_mem_conflict_q + 32'd1;
      if (mask_dispatch_stall_c)     mask_dispatch_stall_q <= mask_dispatch_stall_q + 32'd1;
      if (engine_sfu_conflict_c)     engine_sfu_conflict_q <= engine_sfu_conflict_q + 32'd1;
      if (narrow_sfu_conflict_c)     narrow_sfu_conflict_q <= narrow_sfu_conflict_q + 32'd1;
    end
  end

  assign perf_mask_drain_conflict_o     = mask_drain_conflict_q;
  assign perf_mask_drain_mem_conflict_o = mask_drain_mem_conflict_q;
  assign perf_mask_dispatch_stall_o     = mask_dispatch_stall_q;
  assign perf_engine_sfu_conflict_o     = engine_sfu_conflict_q;
  assign perf_narrow_sfu_conflict_o     = narrow_sfu_conflict_q;

  assign perf_elem_o    = vfu_elems;
  assign perf_compute_o = vfu_compute;
  assign perf_stall_o   = vfu_stall;
  assign perf_issued_granules_o = vfu_issued_granules;
  assign perf_masked_elem_o     = vfu_masked;
  assign perf_tail_cycles_o     = vfu_tail;
  assign perf_reduce_cycles_o   = vfu_reduce;
  assign perf_perm_cycles_o     = vfu_perm;
  assign perf_seg_reduce_cycles_o    = vfu_seg_reduce;
  assign perf_seg_broadcast_cycles_o = vfu_seg_broadcast;
  assign perf_layout_gather_cycles_o = vfu_layout_gather;
  assign perf_layout_slide_cycles_o  = vfu_layout_slide;
  assign perf_old_vd_fetch_cycles_o  = vfu_old_vd_fetch;
  assign perf_perm_source_wait_o     = vfu_source_wait;
  assign perf_perm_writeback_wait_o  = vfu_writeback_wait;
  assign perf_sfu_wait_cycles_o = sfu_perf_wait;
  assign perf_mxu_wait_rvv_o    = mxu_wait_rvv_perf;

  // ---------------------------------------------------------------------------
  // VMRB bridge / LSU conflict counter
  // ---------------------------------------------------------------------------
  // The dispatch gate is the one point where the two owners meet: an HBLSU/HOLSU offer is held
  // while a bridge operation owns the fill/drain ports, and a bridge offer is held while either
  // memory unit is busy. Counting a cycle with such a valid offer in either direction gives the
  // number a widened row port or a second fill/drain port would try to reduce.
  logic        bridge_lsu_conflict_c;
  logic [31:0] bridge_lsu_conflict_q;

  always_comb begin
    bridge_lsu_conflict_c = 1'b0;
    for (int unsigned p = 0; p < DISP_PORTS; p++) begin
      if (disp_valid_i[p]) begin
        if (((disp_req_i[p].fu == sxrv_pkg::FU_HBLSU) ||
             (disp_req_i[p].fu == sxrv_pkg::FU_HOLSU)) && mxu_bridge_busy)
          bridge_lsu_conflict_c = 1'b1;
        if ((disp_req_i[p].fu == sxrv_pkg::FU_MXU) &&
            (sxrv_pkg::sxrv_is_bridge(disp_req_i[p].op) ||
             sxrv_pkg::sxrv_is_v2p(disp_req_i[p].op)) &&
            (hblsu_busy || holsu_busy))
          bridge_lsu_conflict_c = 1'b1;
      end
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)
      bridge_lsu_conflict_q <= '0;
    else if (!kill_i && bridge_lsu_conflict_c)
      bridge_lsu_conflict_q <= bridge_lsu_conflict_q + 32'd1;
  end

  assign perf_bridge_busy_o         = mxu_bridge_busy_perf;
  assign perf_bridge_fill_stall_o   = mxu_bridge_fill_stall_perf;
  assign perf_bridge_drain_stall_o  = mxu_bridge_drain_stall_perf;
  assign perf_bridge_copy_cycles_o  = mxu_bridge_copy_cycles_perf;
  assign perf_bridge_bytes_o        = mxu_bridge_bytes_perf;
  assign perf_bridge_lsu_conflict_o = bridge_lsu_conflict_q;

  // VLEN is a property of the instance, not a package constant: N_LANES x ELEMS x EBITS is what
  // this backend actually holds, and the sequencer's VLMAX is taken from the same product. The
  // package's VLEN_BITS describes the die, so the check below only binds an instance that claims
  // the die's lane count - which is the configuration the header was generated for. A narrower
  // instance is legal (the testbenches run one), it simply is a smaller machine, and saying so
  // here is what stops the two descriptions from drifting apart again.
  // synopsys translate_off
  initial begin
    if ((N_LANES == sxrv_pkg::LANES) &&
        (64'(ELEMS) * 64'(EBITS) != 64'(sxrv_pkg::VRF_REG_BITS)))
      $fatal(1, "sxrv_backend: %0d lanes x %0d elements x %0d bits is not the die's %0d-bit slice",
             N_LANES, ELEMS, EBITS, sxrv_pkg::VRF_REG_BITS);
    if ((64'(ELEMS) * 64'(EBITS)) % 64'(sxrv_pkg::VRF_WORD_BITS) != 0)
      $fatal(1, "sxrv_backend: a %0d-bit slice is not a whole number of %0d-bit words",
             ELEMS * EBITS, sxrv_pkg::VRF_WORD_BITS);
  end
  // synopsys translate_on

  // The queue's dispatch record and the datapath's accept are the same event, and this is the
  // assertion that says so. A unit accepts when it is offered a valid and its own ready is high; the
  // queue records a dispatch when the port's ready - which is the unit's ready AND that unit's share
  // of the bus - is high. Any term the ready has and the valid does not is a desynchronisation, and
  // it is silent: the unit runs an operation the queue will offer again.
  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni && !kill) begin
      if (unit_valid[int'(sxrv_pkg::FU_HBLSU)] && hblsu_ready)
        assert (unit_ready[int'(sxrv_pkg::FU_HBLSU)])
          else $error("sxrv_backend: HBLSU accepted idx=%0d, which the queue did not mark as dispatched",
                      unit_req[int'(sxrv_pkg::FU_HBLSU)].idx);
      if (unit_valid[int'(sxrv_pkg::FU_HOLSU)] && holsu_ready)
        assert (unit_ready[int'(sxrv_pkg::FU_HOLSU)])
          else $error("sxrv_backend: HOLSU accepted idx=%0d, which the queue did not mark as dispatched",
                      unit_req[int'(sxrv_pkg::FU_HOLSU)].idx);
    end
  end
  // synopsys translate_on

  // The VFU's busy output is a status line only: the queue knows the operation is in flight
  // because the slot is not completed yet, so nothing in the datapath consumes it.
  // synopsys translate_off
  logic unused_ok;
  assign unused_ok = &{1'b0, vfu_busy};
  // synopsys translate_on

endmodule

`endif
