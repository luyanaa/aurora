// Synthesis slice for the VIQ group-RAW dependency scan and ready selection.
//
// The queue state, push/completion/retire controls and dispatch selection are
// live; only the dispatch outputs are observed, so result/retire muxing is out
// of this measurement while the 8x8 group overlap comparisons and the two-port
// oldest-ready selection remain in the cone.
module viq_ready_wrap #(
    parameter int unsigned DEPTH = sxrv_pkg::VIQ_DEPTH,
    // The dependency bitmaps are PHYS bits wide.  The default is the Phase-1
    // rename width; the die-scale width (SXRV_CFG_PHYS_VREGS = 192) is
    // measured as its own row so the baseline stays comparable.
    parameter int unsigned PHYS = sxrv_pkg::VRF_PHYS_SIM
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    input  logic                    flush_i,
    input  logic                    push_valid_i,
    output logic                    push_ready_o,
    input  sxrv_pkg::viq_entry_t    push_entry_i,
    output logic [sxrv_pkg::DISP_PORTS-1:0] disp_valid_o,
    input  logic [sxrv_pkg::DISP_PORTS-1:0] disp_ready_i,
    output sxrv_pkg::disp_req_t     disp_req_o [sxrv_pkg::DISP_PORTS],
    output logic [sxrv_pkg::DISP_PORTS-1:0] disp_fire_o,
    input  logic [sxrv_pkg::NUM_FU-1:0] done_valid_i,
    input  sxrv_pkg::done_t         done_i [sxrv_pkg::NUM_FU],
    input  logic [sxrv_pkg::DMA_TAGS-1:0] dma_done_i,
    input  logic [sxrv_pkg::DMA_TAGS-1:0] dma_fault_i,
    input  logic [sxrv_pkg::DMA_TAGS-1:0] dma_kind_i,
    input  sxrv_pkg::mxstream_status_t mxstream_status_i [sxrv_pkg::DMA_TAGS],
    output logic [sxrv_pkg::DMA_TAGS-1:0] dma_ack_o,
    output logic [sxrv_pkg::DMA_TAGS-1:0] mxwait_ack_o,
    input  logic                    retire_ack_i
);
  sxrv_viq #(
      .DEPTH(DEPTH),
      .PORTS(sxrv_pkg::DISP_PORTS),
      .PHYS(PHYS)
  ) i_viq (
      .clk_i,
      .rst_ni,
      .flush_i,
      .push_valid_i,
      .push_ready_o,
      .push_entry_i,
      .disp_valid_o,
      .disp_ready_i,
      .disp_req_o,
      .disp_fire_o,
      .done_valid_i,
      .done_i,
      .dma_done_i,
      .dma_fault_i,
      .dma_kind_i,
      .mxstream_status_i,
      .dma_ack_o,
      .mxwait_ack_o,
      .retire_valid_o      (),
      .retire_ack_i,
      .retire_entry_o      (),
      .retire_data_o       (),
      .retire_flags_o      (),
      .retire_vxsat_o      (),
      .retire_fault_o      (),
      .retire_tval_o       (),
      .retire_cause_o      (),
      .retire_vstart_o     (),
      .commit_valid_o      (),
      .commit_idx_o        (),
      .commit_xid_o        (),
      .empty_o             (),
      .full_o              (),
      .count_o             (),
      .barrier_o           (),
      .dual_dispatch_o     (),
      .vcsr_pending_o      ()
  );
endmodule
