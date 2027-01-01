// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// SoC testbench: CVA6 and the SX-RV vector backend on one memory.
//
//   [ cva6 (RV64GC, CV-X-IF, patched) ] ──AXI4 64b port 0──┐
//          │ sxrv_disp_* / sxrv_done_* / sxrv_st_commit_*   │
//   [ sxrv_backend: lanes, VRF, HBLSU/HOLSU, AXI4 port 1 ] ──┴──▶ [ sxrv_soc_mem ]
//
// What is real here and what is not
// ---------------------------------
// Real: the scalar core is the pinned CVA6 with the four overlay patches applied (the same tree
// `scripts/apply_overlay.py` produces), configured by soc/sxrv_c64a6 - RV64GC with CvxifEn = 1,
// HPDcache I$/D$, Sv39, PMP, and a 64-bit AXI4 port. The sequencer is the one inside
// core/cva6.sv, instantiated by the shim, so the instruction path is the production one: CVA6
// decodes, issues on CV-X-IF, the shim accepts, the queue renames, the two dispatch ports pick,
// and the units write back - all of it RTL that `make check` already exercises module by module.
// The backend is sxrv_backend, the same module sxrv_core composes.
//
// Not real, and stated rather than implied:
//   * No coherency. The D$ is write-back; the vector backend has no path into it. A scalar store
//     followed by a vector load of the same line reads stale bytes. The check program is written
//     so that it does not depend on that direction (vector stores, then scalar loads of addresses
//     the scalar core has never touched), and reports/15 section 15.38 records the limitation.
//   * sxrv_flush_i is tied low. The architectural flush of the vector state belongs to the
//     commit-stage gate (B3, Phase 2); a branch mispredict therefore does not empty the VIQ yet,
//     which is sound only because the first program has no branch between a vector issue and its
//     retirement.
//   * frm is tied to RNE and the vector FFLAGS are not routed to the scalar `fflags` CSR.
//   * vstart is not modelled (it reads zero), so a trap cannot restart a vector operation
//     mid-way.
//
// How a program is loaded and how it stops
// ----------------------------------------
// The hex file is one 64-bit word per line and is written into the memory through its back-door
// port before reset is released. The program signals the end by storing DONE_MAGIC at DONE_ADDR;
// the testbench polls that address, and a missing magic word after MAX_CYCLES is a failure with
// the core's state printed, not a hang.
//
// Run: ./sim_soc +prog=<hex> [ +max_cycles=<n> ]   (see `make soc-sim`)

`include "axi_types.svh"
`include "rvfi_types.svh"
`include "cvxif_types.svh"

module tb_sxrv_soc;

  localparam config_pkg::cva6_cfg_t CVA6Cfg = build_config_pkg::build_config(
      cva6_config_pkg::cva6_cfg
  );

  // ---------------------------------------------------------------------------
  // CVA6's packed types, derived exactly as core/cva6.sv derives them
  // ---------------------------------------------------------------------------
  localparam type axi_ar_chan_t = `AXI_AR_CHAN_T(CVA6Cfg);
  localparam type axi_aw_chan_t = `AXI_AW_CHAN_T(CVA6Cfg);
  localparam type axi_w_chan_t  = `AXI_W_CHAN_T(CVA6Cfg);
  localparam type axi_b_chan_t  = `AXI_B_CHAN_T(CVA6Cfg);
  localparam type axi_r_chan_t  = `AXI_R_CHAN_T(CVA6Cfg);

  localparam type noc_req_t  = `AXI_REQ_T(CVA6Cfg);
  localparam type noc_resp_t = `AXI_RSP_T(CVA6Cfg);

  localparam type rvfi_probes_instr_t = `RVFI_PROBES_INSTR_T(CVA6Cfg);
  localparam type rvfi_probes_csr_t   = `RVFI_PROBES_CSR_T(CVA6Cfg);
  localparam type rvfi_probes_t = struct packed {
    rvfi_probes_csr_t   csr;
    rvfi_probes_instr_t instr;
  };

  localparam type cvxif_req_t = `CVXIF_REQ_T(CVA6Cfg,
      `X_COMPRESSED_REQ_T(CVA6Cfg, `HARTID_T(CVA6Cfg)),
      `X_ISSUE_REQ_T(CVA6Cfg, `HARTID_T(CVA6Cfg), `ID_T(CVA6Cfg)),
      `X_REGISTER_T(CVA6Cfg, `HARTID_T(CVA6Cfg), `ID_T(CVA6Cfg), `READREGFLAGS_T(CVA6Cfg)),
      `X_COMMIT_T(CVA6Cfg, `HARTID_T(CVA6Cfg), `ID_T(CVA6Cfg)));
  localparam type cvxif_resp_t = `CVXIF_RESP_T(CVA6Cfg,
      `X_COMPRESSED_RESP_T(CVA6Cfg),
      `X_ISSUE_RESP_T(CVA6Cfg, `WRITEREGFLAGS_T(CVA6Cfg), `READREGFLAGS_T(CVA6Cfg)),
      `X_RESULT_T(CVA6Cfg, `HARTID_T(CVA6Cfg), `ID_T(CVA6Cfg), `WRITEREGFLAGS_T(CVA6Cfg)));

  // Where the program lives, where the data goes, and how the program says it is done.
  localparam logic [63:0] PROG_BASE = 64'h0000_0000_8000_0000;
  localparam logic [63:0] DATA_ADDR = 64'h0000_0000_8000_2000;
  localparam logic [63:0] DONE_ADDR = 64'h0000_0000_8000_1000;
  localparam logic [63:0] DONE_MAGIC = 64'h0000_0000_600D_1EAF;
  localparam logic [63:0] FAIL_ADDR = 64'h0000_0000_8000_1008;
  // The supervisor-mode image's page-fault record (reports/15 section 15.100): low byte is how many
  // traps the program took, then the first and second `scause`. The control is that the two faults
  // the matrix requires - a load page fault (13) and a store page fault (15) - are what happened.
  localparam logic [63:0] SSTAT_ADDR = 64'h0000_0000_8000_1010;
  // SSTAT now packs three traps (causes 13, 15 and 13 from the vector translation control)
  // in bits 31:8 and the trap count in bits 7:0.
  localparam logic [63:0] SSTAT_EXPECT = 64'h0000_0000_0D0F_0D03;
  // The vector-state image's status and result windows.
  localparam logic [63:0] VSV_ADDR = 64'h0000_0000_8000_1020;
  localparam logic [63:0] VS_OUT    = 64'h0000_0000_8000_3400;
  localparam logic [63:0] VS_OUT2   = 64'h0000_0000_8000_3440;
  localparam logic [63:0] VS_OUT3   = 64'h0000_0000_8000_3480;
  localparam logic [63:0] VS_OUTP   = 64'h0000_0000_8000_34C0;
  localparam logic [63:0] VS_PASS   = 64'h0000_0056_535F_4F4B;
  // The user-mode vector context-switch kernel (soc_ctx.S).
  localparam logic [63:0] CTX_STAT  = 64'h0000_0000_8000_1020;
  localparam logic [63:0] CTX_OUTA1 = 64'h0000_0000_8000_3400;
  localparam logic [63:0] CTX_OUTA2 = 64'h0000_0000_8000_3440;
  localparam logic [63:0] CTX_OUTB1 = 64'h0000_0000_8000_3480;
  localparam logic [63:0] CTX_OUTB2 = 64'h0000_0000_8000_34C0;
  // The precise vector-fault / nonzero-vstart re-execution kernel.
  localparam logic [63:0] TRAP_TSTAT = 64'h0000_0000_8000_1010;
  localparam logic [63:0] TRAP_TLOG  = 64'h0000_0000_8000_1040;
  localparam logic [63:0] TRAP_OUT   = 64'h0000_0000_8000_4000;
  localparam logic [63:0] TRAP_PASS  = 64'h0054_5241_505F_4F4B;
  // The interrupt/fault ordering / speculative-kill / redirect kernel.
  localparam logic [63:0] IRQ_TSTAT = 64'h0000_0000_8000_1010;
  localparam logic [63:0] IRQ_TLOG  = 64'h0000_0000_8000_1040;
  localparam logic [63:0] IRQ_OUT1  = 64'h0000_0000_8000_4000;
  localparam logic [63:0] IRQ_OUT2  = 64'h0000_0000_8000_4800;
  localparam logic [63:0] IRQ_OUT3  = 64'h0000_0000_8000_5000;
  localparam logic [63:0] IRQ_WRONG = 64'h0000_0000_8000_5C00;
  localparam logic [63:0] IRQ_SCRATCH = 64'h0000_0000_8000_7000;
  localparam logic [63:0] IRQ_PASS  = 64'h0049_5251_5F4F_4B00;
  localparam logic [63:0] IRQ_MEI   = 64'h8000_0000_0000_000B;
  // The scalar-fault / younger-vector ordering kernel (soc_order.S): the older
  // scalar load page-faults after a slow Sv39 walk; the trap handler stores v9
  // at trap entry to ST_ORDER_WIT and skips the two younger vector instructions.
  localparam logic [63:0] ORDER_TSTAT = 64'h0000_0000_8000_1010;
  localparam logic [63:0] ORDER_TLOG  = 64'h0000_0000_8000_1040;
  localparam logic [63:0] ORDER_WIT  = 64'h0000_0000_8000_3000;
  localparam logic [63:0] ORDER_ST   = 64'h0000_0000_8000_5000;
  localparam logic [63:0] ORDER_BAD  = 64'h0000_0000_8000_4000;
  localparam logic [63:0] ORDER_PASS = 64'h4F52_4445_525F_4F4B;
  // The Linux-shaped recovery kernel (soc_urecov.S): S-mode handler walks the page
  // table on a U-mode load/store page fault, and recovers a U-mode vector page fault
  // at vstart=128 (Sv39 cause 13 at tval=0x81000000) from the faulting base.
  localparam logic [63:0] UREC_STAT        = 64'h0000_0000_8000_1010;
  localparam logic [63:0] UREC_TLOG        = 64'h0000_0000_8000_5000;
  localparam logic [63:0] UREC_OLD         = 64'h0000_0000_8000_2000;
  localparam logic [63:0] UREC_NEW         = 64'h0000_0000_8000_2800;
  localparam logic [63:0] UREC_PROBE_LOAD  = 64'h0000_0000_8000_4000;
  localparam logic [63:0] UREC_PROBE_STORE = 64'h0000_0000_8000_6F00;
  localparam logic [63:0] UREC_OUT         = 64'h0000_0000_8000_6000;
  localparam logic [63:0] UREC_PT_L0       = 64'h0000_0000_8000_A000;
  localparam logic [63:0] UREC_PASS        = 64'h5552_4543_4F56_5F4B;
  // The vector-translation integration kernel (soc_xlate.S): same VA/different ASID,
  // supervisor-page faults, cross-page non-contiguous vector load/store, masked-off
  // tail into an unmapped page, sfence.vma invalidation after a leaf rewrite, and a
  // translated non-idempotent device-window store with prestart.
  localparam logic [63:0] XL_STAT       = 64'h0000_0000_8000_1010;
  localparam logic [63:0] XL_LOG        = 64'h0000_0000_8000_6000;
  localparam logic [63:0] XL_PASS       = 64'h584C_4154_455F_4F4B;
  localparam logic [63:0] XL_SHARED     = 64'h0000_0000_8002_0000;
  localparam logic [63:0] XL_PA_A       = 64'h0000_0000_8001_2000;
  localparam logic [63:0] XL_PA_B       = 64'h0000_0000_8001_3000;
  localparam logic [63:0] XL_OUT_A1     = 64'h0000_0000_8008_0000;
  localparam logic [63:0] XL_OUT_A2     = 64'h0000_0000_8008_1000;
  localparam logic [63:0] XL_OUT_A3     = 64'h0000_0000_8008_2000;
  localparam logic [63:0] XL_SLOAD      = 64'h0000_0000_8002_8000;
  localparam logic [63:0] XL_SSTORE     = 64'h0000_0000_8002_9000;
  localparam logic [63:0] XL_CROSS_L    = 64'h0000_0000_8004_0000;
  localparam logic [63:0] XL_CROSS_R_PA = 64'h0000_0000_8004_8000;
  localparam logic [63:0] XL_STORE_L_PA = 64'h0000_0000_8005_0000;
  localparam logic [63:0] XL_STORE_R_PA = 64'h0000_0000_8005_8000;
  localparam logic [63:0] XL_MASK_L     = 64'h0000_0000_8006_0000;
  localparam logic [63:0] XL_MASK_SRC   = 64'h0000_0000_8006_2000;
  localparam logic [63:0] XL_MASK_OUT   = 64'h0000_0000_8006_3000;
  localparam logic [63:0] XL_REMAP      = 64'h0000_0000_8006_4000;
  localparam logic [63:0] XL_PA_OLD     = 64'h0000_0000_8006_4000;
  localparam logic [63:0] XL_PA_NEW     = 64'h0000_0000_8006_5000;
  localparam logic [63:0] XL_OUT_RM1    = 64'h0000_0000_8008_3000;
  localparam logic [63:0] XL_OUT_RM2    = 64'h0000_0000_8008_4000;
  localparam logic [63:0] XL_DEV_SRC    = 64'h0000_0000_8006_9000;
  // The two result arrays the vector unit stores: A + B = 3 at DATA_ADDR + 0x800 and
  // A + 2B = 5 at DATA_ADDR + 0x200, eight elements each, written by vse64 and therefore in
  // memory with no cache in the way. These are what this testbench checks. A scalar copy of the
  // same values would be a check of the *cache*, not of the vector unit.
  localparam logic [63:0] C_ADDR  = 64'h0000_0000_8000_2800;
  localparam logic [63:0] C2_ADDR = 64'h0000_0000_8000_2200;
  // The loop kernel's arrays, matching verif/toolchain/soc/soc_stream.S: three 8 KiB regions on
  // separate pages, filled through the back door and read through it, because the vector unit is a
  // second bus master with no path into the D$.
  // The loop kernel's geometry, from the command line so that one binary runs every length point of
  // the sweep in reports/15 section 15.76: the three array bases (the program's own -D values), the
  // element count (VL x NSTRIP) and the strip size the failure report groups by. The defaults are
  // the 1024-element program, whose numbers earlier sections quote.
  logic [63:0]   SA_ADDR;
  logic [63:0]   SB_ADDR;
  logic [63:0]   SC_ADDR;
  logic [63:0]   SD_ADDR;
  logic [63:0]   SI_ADDR;   // the gather's offset array (indexed load)
  int unsigned   SN_ELEM;
  bit            chain_kernel;   // the dependent-chain image: A + K*B, checked as 17i
  int unsigned   SVL;

  localparam int unsigned LANES    = sxrv_pkg::SIM_LANES;
  // The scalar port is the core's own width; the vector port is the die's 512 bits, which is what
  // the HBLSU's beat geometry is written for (see the header of verif/sxrv_soc_mem.sv).
  localparam int unsigned CORE_ID_W = CVA6Cfg.AxiIdWidth;
  localparam int unsigned CORE_DW   = CVA6Cfg.AxiDataWidth;
  localparam int unsigned VEC_ID_W  = 4;
  localparam int unsigned VEC_DW    = 512;

  // ---------------------------------------------------------------------------
  // Clock and reset
  // ---------------------------------------------------------------------------
  logic clk = 1'b0;
  logic rst_n = 1'b0;

  always #5 clk = ~clk;   // 100 MHz: the SoC path is about function, not frequency

  // ---------------------------------------------------------------------------
  // CVA6
  // ---------------------------------------------------------------------------
  noc_req_t    core_req;
  noc_resp_t   core_resp;
  rvfi_probes_t rvfi;
  cvxif_req_t  cvxif_req;
  cvxif_resp_t cvxif_resp;

  // The vector boundary: dispatch, completion, the store-commit grant and the fault channel.
  logic [sxrv_pkg::DISP_PORTS-1:0] vec_disp_valid, vec_disp_ready, vec_disp_fire;
  sxrv_pkg::disp_req_t             vec_disp_req [sxrv_pkg::DISP_PORTS];
  logic [sxrv_pkg::NUM_FU-1:0]     vec_done_valid;
  sxrv_pkg::done_t                 vec_done [sxrv_pkg::NUM_FU];
  logic                            vec_st_commit_valid;
  logic [sxrv_pkg::IDX_W-1:0]        vec_st_commit_idx;
  logic [sxrv_pkg::XID_W-1:0]        vec_st_commit_xid;
  // Post-retire accumulator publication from the shim's sequencer to the backend's tile map.
  logic                            vec_ret_commit_valid;
  logic [sxrv_pkg::IDX_W-1:0]      vec_ret_commit_idx;
  logic [sxrv_pkg::XID_W-1:0]      vec_ret_commit_xid;
  logic                            vec_fault_valid;
  logic [sxrv_pkg::ID_W-1:0]       vec_fault_id;
  logic [63:0]                     vec_fault_tval;
  logic                            vec_kill;
  logic                            vec_pr_free_valid, vec_pr_alloc_valid;
  logic [sxrv_pkg::PR_BITS-1:0]    vec_pr_free_id, vec_pr_alloc_id;
  logic [sxrv_pkg::VRF_PHYS_SIM-1:0] vec_arch_bm;
  logic                            vec_empty;
  logic [4:0]                      vec_count;
  logic [7:0]                      vec_free_pr;
  logic [31:0]                     vec_perf_accept, vec_perf_dispatch, vec_perf_dual;
  logic [31:0]                     vec_perf_elem, vec_perf_compute, vec_perf_stall;
  logic [1:0]                      vec_vxrm;
  logic                            vec_vxsat;

  logic vec_flush;

  // ---------------------------------------------------------------------------
  // External-interrupt stimulus for the irq kernel.  MEIP (irq_i[0]) is held
  // high from reset until the first interrupt trap (section 1), then re-raised
  // once when the scenario-2 vector load is accepted into the sequencer, and
  // dropped on each interrupt trap so the handler's mret can retry the load.
  // ---------------------------------------------------------------------------
  logic        irq_meip;
  logic        irq_scen1_en;
  logic        irq_v2_triggered;
  int unsigned irq_traps_seen;
  int unsigned irq_mispredicts;
  int unsigned irq_trap_retire_ready;
  int unsigned irq_trap_retired;
  logic [1:0]  irq_vec;
  assign irq_vec = {1'b0, irq_meip};

`ifdef SXRV_CVXIF
  // ---------------------------------------------------------------------------
  // The translation authority CVA6 exports (overlay/patches/0005)
  // ---------------------------------------------------------------------------
  // These ten are the scalar core's own privilege state, carried out of cva6 unchanged. The
  // bench does not translate anything with them yet - the walker is the next step - but it
  // does check the two wiring invariants that a wrong implementation would break, and it
  // records what the three images actually do to them, because "soc-satp writes satp and
  // nothing changes" was the observation reports/15 section 15.102 could only make about the
  // *vector* path. Here it is made about the core's own output.
  riscv::priv_lvl_t        auth_priv, auth_data_priv, auth_mpp;
  logic                    auth_translate, auth_sum, auth_mxr, auth_mprv, auth_sfence;
  logic [CVA6Cfg.PPNW-1:0] auth_satp_ppn;
  logic [CVA6Cfg.ASID_WIDTH-1:0] auth_asid;
  int unsigned             auth_priv_bad;        // data_priv != (MPRV ? MPP : priv)
  int unsigned             auth_mmode_translate; // translation on for an M-mode access
  int unsigned             auth_sfence_pulses;
  int unsigned             auth_translate_cycles;
  int unsigned             auth_priv_events;
  riscv::priv_lvl_t        auth_last_priv;
  string                   auth_priv_log;        // M>S>U..., one letter per transition
  logic [CVA6Cfg.PPNW-1:0] auth_last_ppn;
`endif

  cva6 #(
      .CVA6Cfg      (CVA6Cfg),
      .rvfi_probes_t(rvfi_probes_t),
      .noc_req_t    (noc_req_t),
      .noc_resp_t   (noc_resp_t)
  ) i_core (
      .clk_i      (clk),
      .rst_ni     (rst_n),
      .boot_addr_i(PROG_BASE),
      .hart_id_i  ('0),
      .irq_i      (irq_vec),
      .ipi_i      (1'b0),
      .time_irq_i (1'b0),
      .debug_req_i(1'b0),
      .rvfi_probes_o(rvfi),
      .cvxif_req_o(cvxif_req),
      // With SXRV_CVXIF the responder is the shim inside the core, so the port is idle.
      .cvxif_resp_i(cvxif_resp),
      .noc_req_o  (core_req),
      .noc_resp_i (core_resp),
      .dcls_from_common_i('0),
      .dcls_to_common_o  (),
`ifdef SXRV_CVXIF
      // The committed vector state is the sequencer's own CSR file: vl_valid_low tells the
      // sequencer to use the values it holds rather than a side band, which is the wiring a
      // standard RVV binary needs (a vsetvli updates the CSR and nothing else).
      .sxrv_vl_i        (64'h0),
      .sxrv_vtype_i     (64'h0),
      .sxrv_vl_valid_i  (1'b0),
      .sxrv_flush_i     (vec_flush),
      .sxrv_disp_ready_i(vec_disp_ready),
      .sxrv_done_valid_i(vec_done_valid),
      .sxrv_done_i      (vec_done),
      .sxrv_dma_done_i  (8'h0),
      .sxrv_disp_valid_o(vec_disp_valid),
      .sxrv_disp_req_o  (vec_disp_req),
      .sxrv_disp_fire_o (vec_disp_fire),
      .sxrv_st_commit_valid_o(vec_st_commit_valid),
      .sxrv_st_commit_idx_o  (vec_st_commit_idx),
      .sxrv_st_commit_xid_o  (vec_st_commit_xid),
      .sxrv_ret_commit_valid_o(vec_ret_commit_valid),
      .sxrv_ret_commit_idx_o (vec_ret_commit_idx),
      .sxrv_ret_commit_xid_o (vec_ret_commit_xid),
      .sxrv_fault_valid_o(vec_fault_valid),
      .sxrv_fault_id_o   (vec_fault_id),
      .sxrv_fault_tval_o (vec_fault_tval),
      .sxrv_empty_o      (vec_empty),
      .sxrv_count_o      (vec_count),
      .sxrv_free_pr_o    (vec_free_pr),
      .sxrv_pr_free_valid_o(vec_pr_free_valid),
      .sxrv_pr_free_id_o (vec_pr_free_id),
      .sxrv_pr_alloc_valid_o(vec_pr_alloc_valid),
      .sxrv_pr_alloc_id_o(vec_pr_alloc_id),
      .sxrv_kill_o       (vec_kill),
      .sxrv_arch_bm_o    (vec_arch_bm),
      .sxrv_perf_accept_o(vec_perf_accept),
      .sxrv_perf_dispatch_o(vec_perf_dispatch),
      .sxrv_perf_dual_o  (vec_perf_dual),
      .sxrv_vxrm_o       (vec_vxrm),
      .sxrv_vxsat_o      (vec_vxsat),
      // overlay/patches/0005: the scalar core's privilege state, read-only on this side.
      .sxrv_priv_o       (auth_priv),
      .sxrv_data_priv_o  (auth_data_priv),
      .sxrv_translate_o  (auth_translate),
      .sxrv_satp_ppn_o   (auth_satp_ppn),
      .sxrv_asid_o       (auth_asid),
      .sxrv_sum_o        (auth_sum),
      .sxrv_mxr_o        (auth_mxr),
      .sxrv_mprv_o       (auth_mprv),
      .sxrv_mpp_o        (auth_mpp),
      .sxrv_sfence_o     (auth_sfence)
`endif
  );

  // ---------------------------------------------------------------------------
  // External interrupt sequencing for the irq kernel
  // ---------------------------------------------------------------------------
  // The program cannot raise MEIP itself: it is an input port of the core.  The
  // bench raises it from reset for section 1 (so the first vector instruction
  // after MIE is enabled is interrupted), lowers it on every interrupt trap, and
  // raises it once more when the vle64.v v2,(a0) of section 2 is accepted into
  // the sequencer, keeping it pending across the vector fault so the retry is
  // interrupted at its own PC.
  logic irq_accept_v2;
  logic irq_trap_now;
  logic irq_scalar_trap_now;
  assign irq_accept_v2 = i_core.i_cva6_pipeline.x_issue_valid &&
                         i_core.i_cva6_pipeline.x_issue_ready &&
                         i_core.i_cva6_pipeline.x_issue_resp.accept &&
                         (i_core.i_cva6_pipeline.x_issue_req.instr[31:26] == 6'd0) &&
                         (i_core.i_cva6_pipeline.x_issue_req.instr[25] == 1'b1) &&
                         (i_core.i_cva6_pipeline.x_issue_req.instr[24:20] == 5'd0) &&
                         (i_core.i_cva6_pipeline.x_issue_req.instr[19:15] == 5'd10) &&
                         (i_core.i_cva6_pipeline.x_issue_req.instr[14:12] == 3'b111) &&
                         (i_core.i_cva6_pipeline.x_issue_req.instr[11:7] == 5'd2) &&
                         (i_core.i_cva6_pipeline.x_issue_req.instr[6:0] == 7'b0000111);
  assign irq_trap_now = rvfi.instr.ex_commit_valid && rvfi.instr.ex_commit_cause[63];
  assign irq_scalar_trap_now = rvfi.instr.ex_commit_valid &&
                              (rvfi.instr.ex_commit_cause == 64'd2);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      irq_meip         <= 1'b0;
      irq_v2_triggered <= 1'b0;
      irq_traps_seen   <= 0;
      irq_mispredicts  <= 0;
      irq_trap_retire_ready <= 0;
      irq_trap_retired <= 0;
    end else begin
      if (irq_trap_now) begin
        irq_meip       <= 1'b0;
        irq_traps_seen <= irq_traps_seen + 1;
      end
      if (irq_scen1_en && (irq_traps_seen == 0) && !irq_trap_now)
        irq_meip <= 1'b1;
      if (irq_accept_v2 && !irq_v2_triggered) begin
        irq_v2_triggered <= 1'b1;
        irq_meip         <= 1'b1;
      end
      if (i_core.i_cva6_pipeline.resolved_branch.valid &&
          i_core.i_cva6_pipeline.resolved_branch.is_mispredict)
        irq_mispredicts <= irq_mispredicts + 1;
      if (irq_scalar_trap_now && i_core.i_sxrv_cvxif_shim.i_seq.i_viq.retire_valid_o)
        irq_trap_retire_ready <= irq_trap_retire_ready + 1;
      if (irq_scalar_trap_now && i_core.i_sxrv_cvxif_shim.i_seq.retire_fire)
        irq_trap_retired <= irq_trap_retired + 1;
    end
  end

  // ---------------------------------------------------------------------------
  // The vector backend
  // ---------------------------------------------------------------------------
  // 64-bit AXI on both masters: the point of this testbench is that one program runs, so both
  // ports share one memory model and the backend is given the SoC's bus width rather than the
  // die's 512 bits. The HBLSU is width-parameterised, so this is a configuration and not a
  // different loader.
  logic [VEC_ID_W-1:0]   vec_arid, vec_awid, vec_rid, vec_bid;
  logic [31:0]           vec_araddr, vec_awaddr;
  logic [7:0]            vec_arlen, vec_awlen;
  logic [2:0]            vec_arsize, vec_awsize;
  logic [1:0]            vec_arburst, vec_awburst;
  logic                  vec_arvalid, vec_awvalid, vec_wvalid, vec_wlast;
  logic                  vec_rready, vec_bready;
  logic [VEC_DW-1:0]     vec_wdata;
  logic [VEC_DW/8-1:0]   vec_wstrb;
  logic                  vec_arready, vec_awready, vec_wready, vec_rvalid, vec_bvalid;
  logic [1:0]            vec_rresp, vec_bresp;
  logic                  vec_rlast;

  // Device / non-idempotent physical window shared with the memory model: writes in
  // [0x7000_0000, 0x7000_1000) are side effects counted by the bench and serialized by the HBLSU.
  localparam logic [63:0] DEV_BASE  = 64'h0000_0000_7000_0000;
  localparam logic [63:0] DEV_LIMIT = 64'h0000_0000_7000_1000;

  // The gather's depth, from the command line so one binary per depth and no source edit: the unit's
  // own parameter defaults to 4, which is what the shipped design uses (reports/15 section 15.88).
`ifndef SXRV_HOLSU_OUT
  `define SXRV_HOLSU_OUT 4
`endif
  sxrv_backend #(
      .HOLSU_OUTSTANDING(`SXRV_HOLSU_OUT),
      .N_LANES   (LANES),
      .REGS      (sxrv_pkg::VRF_REGS),
      .ELEMS     (sxrv_pkg::VL_ELEMS / LANES),
      .AXI_DATA_W(VEC_DW),
      .AXI_ID_W  (VEC_ID_W),
      .XLAT_EN   (1'b1),
      .NONIDEM_BASE (DEV_BASE),
      .NONIDEM_LIMIT(DEV_LIMIT)
  ) i_vec (
      .clk_i             (clk),
      .rst_ni            (rst_n),
`ifdef SXRV_CVXIF
      // The scalar core's translation authority (overlay patch 0005). The vector side reads it:
      // effective data privilege (MPRV applied), the translate bit, satp root/ASID, SUM, MXR and
      // the whole-cache sfence pulse. CVA6 does not retain sfence operands, so every fence is
      // applied as an all-ASID invalidation.
      .xlat_en_i         (auth_translate),
      .xlat_asid_i       (auth_asid[8:0]),
      .xlat_priv_i       (auth_data_priv),
      .xlat_sum_i        (auth_sum),
      .xlat_mxr_i        (auth_mxr),
      .xlat_satp_ppn_i   (auth_satp_ppn),
      .xlat_mode_sv39_i  (auth_translate),
      .sfence_valid_i    (auth_sfence),
      .sfence_asid_i     (9'd0),
      .sfence_all_asids_i(1'b1),
      .sfence_vaddr_i    (1'b0),
      .sfence_page_i     (64'd0),
`else
      .xlat_en_i         (1'b0),
      .xlat_asid_i       (9'd0),
      .xlat_priv_i       (2'b01),
      .xlat_sum_i        (1'b0),
      .xlat_mxr_i        (1'b0),
      .xlat_satp_ppn_i   (44'd0),
      .xlat_mode_sv39_i  (1'b0),
      .sfence_valid_i    (1'b0),
      .sfence_asid_i     (9'd0),
      .sfence_all_asids_i(1'b0),
      .sfence_vaddr_i    (1'b0),
      .sfence_page_i     (64'd0),
`endif
      .disp_valid_i      (vec_disp_valid),
      .disp_ready_o      (vec_disp_ready),
      .disp_req_i        (vec_disp_req),
      .done_valid_o      (vec_done_valid),
      .done_o            (vec_done),
      .kill_i            (vec_kill),
      // The committed map image travels with the sequencer kill (fault recovery or an
      // external flush), so the lanes' readiness tables keep exactly the architectural
      // registers after a squash instead of an identity map that only matched reset.
      .arch_bm_i         (vec_arch_bm),
      .st_commit_valid_i (vec_st_commit_valid),
      .st_commit_idx_i   (vec_st_commit_idx),
      .st_commit_xid_i   (vec_st_commit_xid),
      .ret_commit_valid_i(vec_ret_commit_valid),
      .ret_commit_idx_i  (vec_ret_commit_idx),
      .ret_commit_xid_i  (vec_ret_commit_xid),
      .mxstream_status_o (),
      .mxwait_ack_i      ('0),
      .ret_stream_valid_i(1'b0),
      .ret_stream_abort_i(1'b0),
      .ret_stream_tag_i  (3'd0),
      .axi_arid_o        (vec_arid),
      .axi_araddr_o      (vec_araddr),
      .axi_arlen_o       (vec_arlen),
      .axi_arsize_o      (vec_arsize),
      .axi_arburst_o     (vec_arburst),
      .axi_arvalid_o     (vec_arvalid),
      .axi_arready_i     (vec_arready),
      .axi_rid_i         (vec_rid),
      .axi_rdata_i       (vec_rdata),
      .axi_rresp_i       (vec_rresp),
      .axi_rlast_i       (vec_rlast),
      .axi_rvalid_i      (vec_rvalid),
      .axi_rready_o      (vec_rready),
      .axi_awid_o        (vec_awid),
      .axi_awaddr_o      (vec_awaddr),
      .axi_awlen_o       (vec_awlen),
      .axi_awsize_o      (vec_awsize),
      .axi_awburst_o     (vec_awburst),
      .axi_awvalid_o     (vec_awvalid),
      .axi_awready_i     (vec_awready),
      .axi_wdata_o       (vec_wdata),
      .axi_wstrb_o       (vec_wstrb),
      .axi_wlast_o       (vec_wlast),
      .axi_wvalid_o      (vec_wvalid),
      .axi_wready_i      (vec_wready),
      .axi_bid_i         (vec_bid),
      .axi_bresp_i       (vec_bresp),
      .axi_bvalid_i      (vec_bvalid),
      .axi_bready_o      (vec_bready),
      // The DMA's port: this build has no DMA client, so the channel is tied idle. A `dma.2d`
      // started here would wait forever for an `arready` that nothing drives - which is honest, and
      // why the comment is here rather than a silent zero.
      .dma_arid_o        (),
      .dma_araddr_o      (),
      .dma_arlen_o       (),
      .dma_arsize_o      (),
      .dma_arburst_o     (),
      .dma_arvalid_o     (),
      .dma_arready_i     (1'b0),
      .dma_rid_i         ('0),
      .dma_rdata_i       ('0),
      .dma_rresp_i       (2'b00),
      .dma_rlast_i       (1'b0),
      .dma_rvalid_i      (1'b0),
      .dma_rready_o      (),
      .dma_awid_o        (),
      .dma_awaddr_o      (),
      .dma_awlen_o       (),
      .dma_awsize_o      (),
      .dma_awburst_o     (),
      .dma_awvalid_o     (),
      .dma_awready_i     (1'b0),
      .dma_wdata_o       (),
      .dma_wstrb_o       (),
      .dma_wlast_o       (),
      .dma_wvalid_o      (),
      .dma_wready_i      (1'b0),
      .dma_bid_i         ('0),
      .dma_bresp_i       (2'b00),
      .dma_bvalid_i      (1'b0),
      .dma_bready_o      (),
      .dma_done_o        (),
      .dma_fault_o       (),
      .dma_kind_o        (),
      .dma_ack_i         ('0),
      .frm_i             (3'b000),
      .vxrm_i            (vec_vxrm),
      .pr_free_valid_i   (vec_pr_free_valid),
      .pr_free_id_i      (vec_pr_free_id),
      .pr_alloc_valid_i  (vec_pr_alloc_valid),
      .pr_alloc_id_i     (vec_pr_alloc_id),
      .perf_elem_o       (vec_perf_elem),
      .perf_compute_o    (vec_perf_compute),
      .perf_stall_o      (vec_perf_stall),
      .perf_mask_ops_o   (),
      .perf_mask_hits_o  (),
      .perf_mask_windows_o(),
      .perf_mask_busy_o  (),
      .perf_mask_inval_o (),
      .perf_mask_drain_conflict_o     (),
      .perf_mask_drain_mem_conflict_o (),
      .perf_mask_dispatch_stall_o     (),
      .perf_engine_sfu_conflict_o     (),
      .perf_narrow_sfu_conflict_o     (),
      .perf_issued_granules_o(),
      .perf_masked_elem_o(),
      .perf_tail_cycles_o(),
      .perf_reduce_cycles_o(),
      .perf_perm_cycles_o(),
      .perf_sfu_wait_cycles_o(),
      .perf_mxu_wait_rvv_o()
  );

  logic [VEC_DW-1:0] vec_rdata;

  // ---------------------------------------------------------------------------
  // Memory: both masters, one array
  // ---------------------------------------------------------------------------
  logic                pre_we;
  logic [63:0]         pre_addr, pre_data;
  logic [63:0]         peek_addr, peek_data;
  logic [31:0]         dev_wr_beats, dev_wr_bursts;

  // The memory model's two knobs: the latency from an accepted read to its first beat, and how many
  // reads each port holds. Both are run-time so that one build can measure a sweep; the defaults are
  // the zero-latency single-read model every kernel number before reports/15 section 15.75 was
  // measured with, which is why those numbers stay reproducible.
  logic [15:0] mem_lat;
  logic [4:0]  mem_osd;
  logic [3:0]  mem_bslots;

  sxrv_soc_mem #(
      .P0_DATA_W(CORE_DW),
      .P0_ID_W  (CORE_ID_W),
      .P1_DATA_W(VEC_DW),
      .P1_ID_W  (VEC_ID_W),
      .ADDR_W   (64),
      .DEV_BASE (DEV_BASE),
      .DEV_LIMIT(DEV_LIMIT),
      .P0_RD_SLOTS(8),
      .P1_RD_SLOTS(8)
  ) i_mem (
      .clk_i (clk),
      .rst_ni(rst_n),
      .lat_i (mem_lat),
      .osd_i (mem_osd),
      .bslots_i (mem_bslots),
      // port 0: the scalar core's caches
      .p0_ar_id    (core_req.ar.id),
      .p0_ar_addr  (core_req.ar.addr),
      .p0_ar_len   (core_req.ar.len),
      .p0_ar_size  (core_req.ar.size),
      .p0_ar_burst (core_req.ar.burst),
      .p0_ar_valid (core_req.ar_valid),
      .p0_ar_ready (core_resp.ar_ready),
      .p0_r_id     (core_resp.r.id),
      .p0_r_data   (core_resp.r.data),
      .p0_r_resp   (core_resp.r.resp),
      .p0_r_last   (core_resp.r.last),
      .p0_r_valid  (core_resp.r_valid),
      .p0_r_ready  (core_req.r_ready),
      .p0_aw_id    (core_req.aw.id),
      .p0_aw_addr  (core_req.aw.addr),
      .p0_aw_len   (core_req.aw.len),
      .p0_aw_size  (core_req.aw.size),
      .p0_aw_burst (core_req.aw.burst),
      .p0_aw_valid (core_req.aw_valid),
      .p0_aw_ready (core_resp.aw_ready),
      .p0_w_data   (core_req.w.data),
      .p0_w_strb   (core_req.w.strb),
      .p0_w_last   (core_req.w.last),
      .p0_w_valid  (core_req.w_valid),
      .p0_w_ready  (core_resp.w_ready),
      .p0_b_id     (core_resp.b.id),
      .p0_b_resp   (core_resp.b.resp),
      .p0_b_valid  (core_resp.b_valid),
      .p0_b_ready  (core_req.b_ready),
      // port 1: the vector backend
      .p1_ar_id    (vec_arid),
      .p1_ar_addr  (64'(vec_araddr)),
      .p1_ar_len   (vec_arlen),
      .p1_ar_size  (vec_arsize),
      .p1_ar_burst (vec_arburst),
      .p1_ar_valid (vec_arvalid),
      .p1_ar_ready (vec_arready),
      .p1_r_id     (vec_rid),
      .p1_r_data   (vec_rdata),
      .p1_r_resp   (vec_rresp),
      .p1_r_last   (vec_rlast),
      .p1_r_valid  (vec_rvalid),
      .p1_r_ready  (vec_rready),
      .p1_aw_id    (vec_awid),
      .p1_aw_addr  (64'(vec_awaddr)),
      .p1_aw_len   (vec_awlen),
      .p1_aw_size  (vec_awsize),
      .p1_aw_burst (vec_awburst),
      .p1_aw_valid (vec_awvalid),
      .p1_aw_ready (vec_awready),
      .p1_w_data   (vec_wdata),
      .p1_w_strb   (vec_wstrb),
      .p1_w_last   (vec_wlast),
      .p1_w_valid  (vec_wvalid),
      .p1_w_ready  (vec_wready),
      .p1_b_id     (vec_bid),
      .p1_b_resp   (vec_bresp),
      .p1_b_valid  (vec_bvalid),
      .p1_b_ready  (vec_bready),
      // back door
      .pre_we_i    (pre_we),
      .pre_addr_i  (pre_addr),
      .pre_data_i  (pre_data),
      .peek_addr_i (peek_addr),
      .peek_data_o (peek_data),
      .dev_wr_beats_o (dev_wr_beats),
      .dev_wr_bursts_o(dev_wr_bursts)
  );

  // ---------------------------------------------------------------------------
  // Counters and bookkeeping
  // ---------------------------------------------------------------------------
  int unsigned cycles;
  int unsigned max_cycles = 200000;
  string        kernel_name;
  int unsigned checks, errors;
  int unsigned faults_seen;
  int unsigned disp_events;
  int unsigned dual_seen;
  // Evidence for the ordering kernel: did a younger vector instruction retire
  // or put a store beat on the bus before the older scalar fault was taken?
  // Counted only while no cause-13 trap has been seen, so the handler's own
  // witness store (taken after the trap) is not part of the window.
  int unsigned order_vadd_retired;
  int unsigned order_vst_retired;
  int unsigned order_wbeats;
  int unsigned order_trap_cycle;
  int unsigned order_first_vadd_cycle;
  int unsigned order_first_wbeat_cycle;
  logic        order_trap_seen_q;
  logic        order_scalar_fault_now;
  assign order_scalar_fault_now = rvfi.instr.ex_commit_valid &&
                                  (rvfi.instr.ex_commit_cause == 64'd13);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      order_vadd_retired      <= 0;
      order_vst_retired       <= 0;
      order_wbeats            <= 0;
      order_trap_cycle        <= 0;
      order_first_vadd_cycle  <= 0;
      order_first_wbeat_cycle <= 0;
      order_trap_seen_q       <= 1'b0;
    end else begin
      if (!order_trap_seen_q) begin
        if (i_core.i_sxrv_cvxif_shim.i_seq.retire_fire &&
            (i_core.i_sxrv_cvxif_shim.i_seq.retire_entry.op == sxrv_pkg::OP_VALU)) begin
          order_vadd_retired <= order_vadd_retired + 1;
          if (order_first_vadd_cycle == 0) order_first_vadd_cycle <= cycles;
        end
        if (i_core.i_sxrv_cvxif_shim.i_seq.retire_fire &&
            (i_core.i_sxrv_cvxif_shim.i_seq.retire_entry.op == sxrv_pkg::OP_VST)) begin
          order_vst_retired <= order_vst_retired + 1;
        end
        if (vec_wvalid && vec_wready) begin
          order_wbeats <= order_wbeats + 1;
          if (order_first_wbeat_cycle == 0) order_first_wbeat_cycle <= cycles;
        end
        if (order_scalar_fault_now && !order_trap_seen_q) begin
          order_trap_seen_q <= 1'b1;
          order_trap_cycle  <= cycles;
        end
      end
    end
  end
  // Device / non-idempotent store observations for the xlate kernel.
  int unsigned xl_nonidem_aw;
  int unsigned xl_nonidem_out_cyc;
  int unsigned xl_nonidem_aw_pend_bad;
  int unsigned xl_nonidem_aw_while_out;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      xl_nonidem_aw          <= 0;
      xl_nonidem_out_cyc     <= 0;
      xl_nonidem_aw_pend_bad <= 0;
      xl_nonidem_aw_while_out <= 0;
    end else begin
      if (i_vec.i_hblsu.aw_fire && i_vec.i_hblsu.st_aw_nonidem)
        xl_nonidem_aw <= xl_nonidem_aw + 1;
      if (i_vec.i_hblsu.nonidem_out_q)
        xl_nonidem_out_cyc <= xl_nonidem_out_cyc + 1;
      if (i_vec.i_hblsu.aw_fire && i_vec.i_hblsu.st_aw_nonidem &&
          (i_vec.i_hblsu.st_b_pend != '0))
        xl_nonidem_aw_pend_bad <= xl_nonidem_aw_pend_bad + 1;
      if (i_vec.i_hblsu.aw_fire && i_vec.i_hblsu.nonidem_out_q)
        xl_nonidem_aw_while_out <= xl_nonidem_aw_while_out + 1;
    end
  end

  // ---------------------------------------------------------------------------
  // Where the cycles go, per operation class
  //
  // A kernel's cycle count says nothing about which unit to fix next: a chain of four operations
  // costs the sum of its links, and the sum is dominated by whichever link is longest. These four
  // counters turn the total into a diagnosis - an operation's latency from dispatch to completion,
  // and the cycles a ready operation spent waiting for the memory unit to become free. The second is
  // the number to watch when the question is "would two memory operations in flight help?".
  // ---------------------------------------------------------------------------
  localparam int unsigned CLS_MEM_LD = 0;   // a load: OP_VLD, OP_VGATHER
  localparam int unsigned CLS_MEM_ST = 1;   // a store: OP_VST, OP_VSCATTER
  localparam int unsigned CLS_COMP   = 2;   // everything the VFU executes
  localparam int unsigned CLS_OTHER  = 3;

  int unsigned cls_disp [4];
  int unsigned cls_done [4];
  int unsigned cls_cyc  [4];
  int unsigned cls_wait [4];   // cycles a ready operation waited for its unit

  // How much of the kernel the memory unit spends holding a store that cannot drain yet. The unit
  // accepts a store, and the store's write phase is gated on the commit grant, so between the accept
  // and the grant the unit is occupied by an operation that is doing nothing - and every load behind
  // it waits. This is the prize a store buffer would collect: with the store's context moved out of
  // the unit, the number below would be time the *next* load could have started.
  int unsigned st_hold_cyc;    // cycles: store accepted, not yet granted
  int unsigned unit_busy_cyc;  // cycles: the unit is occupied at all
  int unsigned ld_occ_cyc;     // cycles: a load owns the unit
  int unsigned st_occ_cyc;     // cycles: a store owns the unit
  int unsigned ld_wait_st_cyc; // cycles: a ready load waits while a store owns the unit
  int unsigned ld_wait_ld_cyc; // cycles: a ready load waits behind a load
  // Three counters for the load path's own efficiency, which is the question a second load context has
  // to answer (reports/15 section 15.67). A blocked load is only worth unblocking if the unit it waits
  // for is idle; if the unit is transferring one beat per cycle, the waiting load is waiting for the
  // bus and a second context buys the overhead, not the transfer.
  // Where a compute's cycles go, per lane, read from the lane's own state every cycle (reports/15
  // section 15.68). The four computes in `stream` occupy 532 cycles for 256 granules per lane, and
  // the operand collector's stall counter accounts for 752 lane-cycles of that - so the question is
  // what the *rest* is. Every busy cycle falls into exactly one of these:
  //
  //   retire   an element finished (the useful one)
  //   stall    a bank grant was denied, so an operand retried
  //   wait     operands outstanding, none denied: the bank's own latency
  //   fpfull   every operand is here but the FP result queue is full
  //   idle     busy with no request outstanding and nothing retiring
  //
  // The genvar is what makes the hierarchical reference legal: Verilator needs a constant index, and
  // an unrolled generate block supplies one per lane.
  // Which port was denied, per lane. The lane's own stall counter says *that* an operand lost its
  // bank grant, never which one - and "the two sources collide" and "the drain stole the bank" are
  // different defects with different fixes. Four ports: vs1, vs2, the accumulator and the drain.
  // How often the element frontier refused a read of a granule its producer had already written, per
  // lane: the price of the frontier's conservatism, and the only number that can justify replacing it
  // with a bitmap (reports/15 section 15.86). The counters live inside the scoreboard, compiled out
  // of synthesis, and are read here the same way the lane's stall split is.
  int unsigned lane_chain_lost    [LANES];
  int unsigned lane_chain_refused [LANES];

  for (genvar gc = 0; gc < LANES; gc++) begin : gen_lane_chain
    assign lane_chain_lost[gc]    = i_vec.i_vfu.gen_lane[gc].i_lane.i_grp.sim_lost_q;
    assign lane_chain_refused[gc] = i_vec.i_vfu.gen_lane[gc].i_lane.i_grp.sim_refuse_q;
  end

  int unsigned lane_front [LANES];
  int unsigned lane_bank  [LANES];
  int unsigned lane_drn   [LANES];
  int unsigned lane_retire [LANES];
  int unsigned lane_stall  [LANES];
  int unsigned lane_wait   [LANES];
  int unsigned lane_fpfull [LANES];
  int unsigned lane_idle   [LANES];

  for (genvar g = 0; g < LANES; g++) begin : gen_lane_attrib
    always_ff @(posedge clk) begin
      if (!rst_n) begin
        lane_retire[g] <= 0;
        lane_stall[g]  <= 0;
        lane_front[g]  <= 0;
        lane_bank[g]   <= 0;
        lane_drn[g]    <= 0;
        lane_wait[g]   <= 0;
        lane_fpfull[g] <= 0;
        lane_idle[g]   <= 0;
      end else if (i_vec.i_vfu.gen_lane[g].i_lane.busy_o) begin
        // Two different reasons a request does not turn into a grant, and the lane's own stall
        // counter cannot tell them apart: the *frontier* refuses the read because the producer has
        // not written that element yet (`req & ~src_ok`), or the bank arbitration denies it
        // (`req & src_ok & ~rd_gnt`). The first is chaining working - a consumer running ahead of
        // its producer - and the second is a conflict. Splitting them is what stops a bank fix being
        // written for a chaining effect, which is exactly the mistake section 15.70 corrects.
        if ((i_vec.i_vfu.gen_lane[g].i_lane.req[0] && !i_vec.i_vfu.gen_lane[g].i_lane.src_ok[0]) ||
            (i_vec.i_vfu.gen_lane[g].i_lane.req[1] && !i_vec.i_vfu.gen_lane[g].i_lane.src_ok[1]) ||
            (i_vec.i_vfu.gen_lane[g].i_lane.req[2] && !i_vec.i_vfu.gen_lane[g].i_lane.src_ok[2]))
          lane_front[g] <= lane_front[g] + 1;
        if ((i_vec.i_vfu.gen_lane[g].i_lane.req[0] && i_vec.i_vfu.gen_lane[g].i_lane.src_ok[0] &&
             !i_vec.i_vfu.gen_lane[g].i_lane.rd_gnt[0]) ||
            (i_vec.i_vfu.gen_lane[g].i_lane.req[1] && i_vec.i_vfu.gen_lane[g].i_lane.src_ok[1] &&
             !i_vec.i_vfu.gen_lane[g].i_lane.rd_gnt[1]) ||
            (i_vec.i_vfu.gen_lane[g].i_lane.req[2] && i_vec.i_vfu.gen_lane[g].i_lane.src_ok[2] &&
             !i_vec.i_vfu.gen_lane[g].i_lane.rd_gnt[2]))
          lane_bank[g] <= lane_bank[g] + 1;
        // The drain engine takes all four ports for itself while it runs, which is a third reason.
        if (i_vec.i_vfu.gen_lane[g].i_lane.rd_en[3])
          lane_drn[g] <= lane_drn[g] + 1;
        if (i_vec.i_vfu.gen_lane[g].i_lane.element_done)
          lane_retire[g] <= lane_retire[g] + 1;
        else if (|(i_vec.i_vfu.gen_lane[g].i_lane.req &
                   ~i_vec.i_vfu.gen_lane[g].i_lane.rd_gnt[3:0]))
          lane_stall[g] <= lane_stall[g] + 1;
        else if (i_vec.i_vfu.gen_lane[g].i_lane.collect_q &&
                 !i_vec.i_vfu.gen_lane[g].i_lane.all_here)
          lane_wait[g] <= lane_wait[g] + 1;
        else if (i_vec.i_vfu.gen_lane[g].i_lane.all_here &&
                 i_vec.i_vfu.gen_lane[g].i_lane.is_fp_op &&
                 !i_vec.i_vfu.gen_lane[g].i_lane.fp_valid)
          lane_fpfull[g] <= lane_fpfull[g] + 1;
        else
          lane_idle[g] <= lane_idle[g] + 1;
      end
    end
  end

  // ---------------------------------------------------------------------------------------------
  // Where the cycles that are *not* in a unit went
  //
  // The per-class occupancy above adds up to less than the kernel, and the difference is the part a
  // throughput fix has to attack - or leave alone, if it turns out to be the scalar core. Four
  // buckets, read from the sequencer and the dispatch ports every cycle:
  //
  //   scalar     nothing in the vector machine at all: the queue is empty and no unit is busy
  //   dependent  entries in the queue, none eligible: waiting for an operand (a load's fill, or a
  //              producer's completion)
  //   denied     an entry was eligible and its unit would not take it
  //   progress   a dispatch fired
  //
  // "denied" is the one that says a unit is the limit; "dependent" says the queue is.
  // ---------------------------------------------------------------------------------------------
  int unsigned nv_scalar, nv_dependent, nv_denied, nv_progress;
  localparam logic [1:0] BK_SCALAR = 2'd0, BK_DEPEND = 2'd1, BK_DENIED = 2'd2, BK_PROG = 2'd3;
  logic [1:0] cur_bucket;
  always_comb begin
    if (|vec_disp_fire) cur_bucket = BK_PROG;
    else if (vec_empty && !i_core.i_sxrv_cvxif_shim.i_seq.busy_o) cur_bucket = BK_SCALAR;
    else if (|vec_disp_valid) cur_bucket = BK_DENIED;
    else cur_bucket = BK_DEPEND;
  end
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      nv_scalar <= 0; nv_dependent <= 0; nv_denied <= 0; nv_progress <= 0;
    end else begin
      case (cur_bucket)
        BK_PROG:   nv_progress  <= nv_progress + 1;
        BK_SCALAR: nv_scalar    <= nv_scalar + 1;
        BK_DENIED: nv_denied    <= nv_denied + 1;
        default:   nv_dependent <= nv_dependent + 1;
      endcase
    end
  end

  // Which instruction the scalar core is sitting on while the queue waits
  //
  // The partition says how many cycles are "dependent" - entries in the queue and none eligible - but
  // not what the core was doing about it, and the two candidates need different fixes: a core parked
  // on the vector store cannot issue the next strip at all, whereas a core parked on a load that is
  // already in the queue is waiting on the memory. The commit stage's head is the instruction that
  // has not retired yet, so a histogram of that PC over the `dependent` and `denied` cycles answers
  // it without touching the RTL. Two tables, 64 PCs each - the pipe program alone retires 53 - so
  // that a table cannot silently drop the cycles that would have explained the bucket.
  localparam int unsigned BK_SLOTS = 64;
  logic [63:0]      bk_pc  [2][BK_SLOTS];
  int unsigned      bk_cyc [2][BK_SLOTS];
  int unsigned      bk_n   [2];
  int unsigned      bk_lost;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      bk_n    <= '{0, 0};
      bk_lost <= 0;
      for (int unsigned b = 0; b < 2; b++)
        for (int unsigned s = 0; s < BK_SLOTS; s++) begin
          bk_pc[b][s]  <= '0;
          bk_cyc[b][s] <= 0;
        end
    end else if ((cur_bucket == BK_DEPEND) || (cur_bucket == BK_DENIED)) begin
      int unsigned b;
      int unsigned slot;
      logic        found;
      b     = (cur_bucket == BK_DEPEND) ? 0 : 1;
      slot  = BK_SLOTS;
      found = 1'b0;
      for (int unsigned s = 0; s < BK_SLOTS; s++)
        if (!found && (bk_cyc[b][s] != 0) && (bk_pc[b][s] == dbg_pc)) begin
          slot  = s;
          found = 1'b1;
        end
      if (!found && (bk_n[b] < BK_SLOTS)) slot = bk_n[b];
      if (!found && (bk_n[b] == BK_SLOTS)) bk_lost <= bk_lost + 1;
      if (slot < BK_SLOTS) begin
        bk_pc[b][slot]  <= dbg_pc;
        bk_cyc[b][slot] <= bk_cyc[b][slot] + 1;
        if (!found) bk_n[b] <= bk_n[b] + 1;
      end
    end
  end

  int unsigned r_beat_cyc;     // cycles carrying an R beat
  int unsigned r_stall_cyc;    // cycles a beat was offered and the unit could not take it
  int unsigned ld_idle_cyc;    // cycles a load owned the unit with no burst outstanding
  int unsigned ar_credit_cyc;  // cycles a run was ready but the outstanding-burst credit was spent
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      st_hold_cyc   <= 0;
      unit_busy_cyc <= 0;
      ld_occ_cyc    <= 0;
      st_occ_cyc    <= 0;
      ld_wait_st_cyc <= 0;
      ld_wait_ld_cyc <= 0;
      r_beat_cyc     <= 0;
      r_stall_cyc    <= 0;
      ld_idle_cyc    <= 0;
      ar_credit_cyc  <= 0;
    end else begin
      if (i_vec.i_hblsu.busy_q) unit_busy_cyc <= unit_busy_cyc + 1;
      if (i_vec.i_hblsu.axi_rvalid_i && i_vec.i_hblsu.axi_rready_o) r_beat_cyc <= r_beat_cyc + 1;
      if (i_vec.i_hblsu.axi_rvalid_i && !i_vec.i_hblsu.axi_rready_o) r_stall_cyc <= r_stall_cyc + 1;
      if (i_vec.i_hblsu.ld_active_q && (i_vec.i_hblsu.rd_out == '0) && !i_vec.i_hblsu.axi_rvalid_i)
        ld_idle_cyc <= ld_idle_cyc + 1;
      // The AR side: a run is ready to announce but the outstanding-burst credit is spent, which is a
      // limit this unit sets for itself rather than one the bus imposes.
      if (i_vec.i_hblsu.ld_active_q && !i_vec.i_hblsu.ar_lock_q &&
          (i_vec.i_hblsu.rd_out >= 8'(8)) && (|i_vec.i_hblsu.ld_ar_any))
        ar_credit_cyc <= ar_credit_cyc + 1;
      if (i_vec.i_hblsu.ld_active_q) ld_occ_cyc <= ld_occ_cyc + 1;
      if (i_vec.i_hblsu.st_active_q) begin
        st_occ_cyc <= st_occ_cyc + 1;
        if (i_vec.i_hblsu.st_active_q && !i_vec.i_hblsu.st_go_q) st_hold_cyc <= st_hold_cyc + 1;
      end
      // Attribution of the load's blocked cycles: the unit would take it (its own ready is high)
      // but the other memory unit's exclusion says no, and the occupant is a store.
      for (int unsigned p = 0; p < sxrv_pkg::DISP_PORTS; p++) begin
        if (vec_disp_valid[p] && !vec_disp_ready[p] &&
            (op_class(vec_disp_req[p].op) == CLS_MEM_LD)) begin
          if (i_vec.i_hblsu.st_active_q) ld_wait_st_cyc <= ld_wait_st_cyc + 1;
          else if (i_vec.i_hblsu.ld_active_q) ld_wait_ld_cyc <= ld_wait_ld_cyc + 1;
        end
      end
    end
  end
  // +disptrace: one line per dispatch and per completion, in order. What the two-port question
  // needs is the *interleaving*, and the summary counters cannot show it: "no pair fired" is the
  // same sentence for two very different causes, an entry that was never eligible on the second
  // port and an entry that was eligible while that port's unit was busy.
  bit disptrace_en;
  int unsigned disp_cycle [256];   // dispatch timestamp, by queue index
  int unsigned cls_of_idx [256];   // operation class, by queue index

  function automatic int unsigned op_class(input sxrv_pkg::op_e op);
    case (op)
      sxrv_pkg::OP_VLD, sxrv_pkg::OP_VLD_ACC, sxrv_pkg::OP_VGATHER: op_class = CLS_MEM_LD;
      sxrv_pkg::OP_VST, sxrv_pkg::OP_VST_ACC, sxrv_pkg::OP_VSCATTER: op_class = CLS_MEM_ST;
      sxrv_pkg::OP_VALU, sxrv_pkg::OP_VREC, sxrv_pkg::OP_VSCAN, sxrv_pkg::OP_VEXPAND,
      sxrv_pkg::OP_VBREV, sxrv_pkg::OP_VSFU, sxrv_pkg::OP_VMMACC:         op_class = CLS_COMP;
      default:                                                           op_class = CLS_OTHER;
    endcase
  endfunction
  string       prog_hex, data_hex;

  // Per-cycle increments, summed once: two dispatch ports and eight completion channels can name
  // the same class in the same cycle, and indexing an accumulator array twice on the left of a
  // non-blocking assignment is not something to lean on.
  int unsigned d_disp [4];
  int unsigned d_done [4];
  int unsigned d_cyc  [4];
  int unsigned d_wait [4];
  int unsigned d_done_n;   // completions this cycle, any class

  always_comb begin
    for (int unsigned c = 0; c < 4; c++) begin
      d_disp[c] = 0;
      d_done[c] = 0;
      d_cyc[c]  = 0;
      d_wait[c] = 0;
    end
    d_done_n = 0;
    for (int unsigned p = 0; p < sxrv_pkg::DISP_PORTS; p++) begin
      if (vec_disp_valid[p] && !vec_disp_ready[p])
        d_wait[op_class(vec_disp_req[p].op)] = d_wait[op_class(vec_disp_req[p].op)] + 1;
      if (vec_disp_fire[p])
        d_disp[op_class(vec_disp_req[p].op)] = d_disp[op_class(vec_disp_req[p].op)] + 1;
    end
    for (int unsigned f = 0; f < sxrv_pkg::NUM_FU; f++) begin
      if (vec_done_valid[f]) begin
        d_done_n = d_done_n + 1;
        d_done[cls_of_idx[vec_done[f].idx]] = d_done[cls_of_idx[vec_done[f].idx]] + 1;
        d_cyc[cls_of_idx[vec_done[f].idx]]  = d_cyc[cls_of_idx[vec_done[f].idx]] +
                                              (int'(cycles) - int'(disp_cycle[vec_done[f].idx]));
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cycles        <= 0;
      faults_seen   <= 0;
      disp_events   <= 0;
      dual_seen     <= 0;
      for (int unsigned c = 0; c < 4; c++) begin
        cls_disp[c] <= 0;
        cls_done[c] <= 0;
        cls_cyc[c]  <= 0;
        cls_wait[c] <= 0;
      end
    end else begin
      cycles <= cycles + 1;
      if (vec_fault_valid) begin
        faults_seen <= faults_seen + 1;
        $display("[%0d] vector fault: id=%0d tval=%08h", cycles, vec_fault_id, vec_fault_tval);
      end
      if (vec_disp_fire[0]) disp_events <= disp_events + 1;
      if (vec_disp_fire[1]) disp_events <= disp_events + 1;
      if (&vec_disp_fire) dual_seen <= dual_seen + 1;

      // A dispatch names an operation, and a completion names it back by queue index and
      // generation. The CV-X-IF id is the scalar side's and is reused; the index is not, so the
      // timestamp is kept by index and the class per index for the totals below.
      for (int unsigned p = 0; p < sxrv_pkg::DISP_PORTS; p++) begin
        if (vec_disp_fire[p]) begin
          disp_cycle[vec_disp_req[p].idx] <= cycles;
          cls_of_idx[vec_disp_req[p].idx] <= op_class(vec_disp_req[p].op);
        end
      end
      for (int unsigned c = 0; c < 4; c++) begin
        cls_disp[c] <= cls_disp[c] + d_disp[c];
        cls_done[c] <= cls_done[c] + d_done[c];
        cls_cyc[c]  <= cls_cyc[c]  + d_cyc[c];
        cls_wait[c] <= cls_wait[c] + d_wait[c];
      end
    end
  end

  // ---------------------------------------------------------------------------
  // +disptrace: the dispatch interleaving, one line per event
  //
  // A summary counter can say "no pair fired" and nothing else, which is the same sentence for two
  // very different causes: an entry that was never eligible on the second port, and an entry that
  // was eligible while that port's unit was busy. The trace reads the queue's own candidate arrays
  // so the two are told apart rather than guessed at.
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (rst_n && disptrace_en) begin
      for (int unsigned p = 0; p < sxrv_pkg::DISP_PORTS; p++) begin
        if (vec_disp_fire[p])
          $display("[%0d] disp p%0d idx=%0d op=%0d fu=%0d", cycles, p, vec_disp_req[p].idx,
                   vec_disp_req[p].op, vec_disp_req[p].fu);
        else if (vec_disp_valid[p] && !vec_disp_ready[p])
          $display("[%0d] disp p%0d idx=%0d refused: unit busy", cycles, p, vec_disp_req[p].idx);
      end
      if (vec_disp_fire[0] && !vec_disp_valid[1]) begin
        for (int unsigned i = 0; i < sxrv_pkg::VIQ_DEPTH; i++)
          if (i_core.i_sxrv_cvxif_shim.i_seq.i_viq.cand[i] && !i_core.i_sxrv_cvxif_shim.i_seq.i_viq.cand1[i])
            $display("           eligible but filtered off port 1: idx=%0d op=%0d fu=%0d", i,
                     i_core.i_sxrv_cvxif_shim.i_seq.i_viq.ent[i].op, i_core.i_sxrv_cvxif_shim.i_seq.i_viq.ent[i].fu);
      end
    end
  end

  // ---------------------------------------------------------------------------
  // The scalar share, measured rather than argued
  //
  // Milestone P3's exit criterion is that the scalar side is at most 3% of a kernel, and the project
  // has never been able to measure it: while the memory path dominated, every kernel was limited by
  // something the scalar core did not control. Now that a load is 38 cycles and a store 47, the
  // question is answerable, and the definition has to be printed beside the number.
  //
  // "The scalar share" is the cycles in which the vector side had no work at all - queue empty, so
  // the scalar core is the limit of progress. The sequencer's `empty_o` is the statement: an entry
  // occupies the queue from accept to *completion* (`retire_valid_o` requires `completed[head]`), so
  // "empty" means "nothing accepted and unfinished", not "nothing waiting to be dispatched". That is
  // why the redundant in-flight counter below reproduced every count in all three kernels exactly;
  // a disagreement between the two would itself be the bug.
  //
  // The window is the program: reset to the one-instruction trap loop, closed on the trap rather
  // than on `$finish`, because the cycles after the trap are the last stores draining and they are
  // not the program being scalar-bound. Retirements inside the window are counted too, because the
  // useful form of the number is cycles of scalar idleness *per scalar instruction retired*.
  // ---------------------------------------------------------------------------
  int unsigned inflight_q;    // dispatched, not yet completed: a cross-check on `empty_i`
  int unsigned sc_empty_cyc;  // window cycles with no vector work anywhere
  int unsigned sc_total_cyc;  // window length
  int unsigned sc_end_cyc;    // the value of `cycles` when the window closed
  int unsigned sc_retire_q;   // scalar instructions retired inside the window
  logic        sc_done_q;
  // Per-strip decomposition. A store completing marks the end of a strip: its dependencies are
  // loaded, computed and written, so the interval between two completions is one iteration of the
  // kernel, and the scalar instructions retired inside that interval are what the vector side waited
  // for. Steady state is the interesting part; the first strip pays the cold instruction fetch.
  int unsigned st_mark_cyc;
  int unsigned st_mark_ret;
  int unsigned st_mark_idle;
  int unsigned st_strip;
  // Two phases, because they are not the same question. Everything before the first vector operation
  // reaches a unit is prologue: the instruction fetch of a program the cache has never seen, at the
  // memory model's latency, with nothing the vector side could have been doing. Everything after is
  // the body, and the body is what a sustained throughput claim is about.
  int unsigned sc_pro_cyc;    // prologue length
  int unsigned sc_pro_idle;   // idle cycles in the prologue
  logic        sc_pro_done_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      inflight_q   <= 0;
      sc_empty_cyc <= 0;
      sc_total_cyc <= 0;
      sc_end_cyc   <= 0;
      sc_retire_q  <= 0;
      sc_done_q    <= 1'b0;
      st_mark_cyc  <= 0;
      st_mark_ret  <= 0;
      st_mark_idle <= 0;
      st_strip     <= 0;
      sc_pro_cyc   <= 0;
      sc_pro_idle  <= 0;
      sc_pro_done_q <= 1'b0;
    end else begin
      inflight_q <= inflight_q + (d_disp[CLS_MEM_LD] + d_disp[CLS_MEM_ST] + d_disp[CLS_COMP] +
                                  d_disp[CLS_OTHER]) - d_done_n;
      if (d_done[CLS_MEM_ST] != 0) begin
        if (st_strip != 0)
          $display("scalar: strip %0d ended at %0d: %0d cycles, %0d scalar instructions, %0d idle",
                   st_strip, cycles, cycles - st_mark_cyc, sc_retire_q - st_mark_ret,
                   sc_empty_cyc - st_mark_idle);
        st_strip   <= st_strip + 1;
        st_mark_cyc <= cycles;
        st_mark_ret <= sc_retire_q;
        st_mark_idle <= sc_empty_cyc;
      end
      if (!sc_done_q) begin
        sc_total_cyc <= sc_total_cyc + 1;
        if (dbg_ack) sc_retire_q <= sc_retire_q + 1;
        if (vec_empty && (inflight_q == 0)) sc_empty_cyc <= sc_empty_cyc + 1;
        if (!sc_pro_done_q) begin
          sc_pro_cyc  <= sc_pro_cyc + 1;
          if (vec_empty && (inflight_q == 0)) sc_pro_idle <= sc_pro_idle + 1;
          if ((d_disp[CLS_MEM_LD] + d_disp[CLS_MEM_ST] + d_disp[CLS_COMP] +
               d_disp[CLS_OTHER]) != 0)
            sc_pro_done_q <= 1'b1;
        end
        // The first repeated PC is the trap loop's second iteration, so this closes the window on
        // the instruction that ends the program rather than fifty iterations into it.
        if (same_pc_count > 0) begin
          sc_done_q  <= 1'b1;
          sc_end_cyc <= cycles;
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // The vector port's occupancy, in beats and in register-file cycles
  //
  // Beats are what the bus carries; fill and drain cycles are what the register file can absorb,
  // and the ratio between them is the whole story of this unit's bandwidth. A 512-bit beat is eight
  // binary64 elements, and an element occupies exactly one cycle of one lane's fill port, so the
  // ratio is eight - unless the element-to-lane map spreads a beat over several lanes. Counting both
  // is what turns "the memory path is slow" into "the port is eight cycles per beat".
  // ---------------------------------------------------------------------------
  int unsigned port_r_beats, port_w_beats, port_fill_cycles, port_drain_cycles;
  logic [sxrv_pkg::SIM_LANES-1:0] port_fill_en, port_drain_en;

  always_comb begin
    port_fill_en  = '0;
    port_drain_en = '0;
    for (int unsigned l = 0; l < sxrv_pkg::SIM_LANES; l++) begin
      port_fill_en[l]  = i_vec.i_hblsu.ld_fill_en[l];
      port_drain_en[l] = i_vec.i_hblsu.st_dr_en[l];
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      port_r_beats     <= 0;
      port_w_beats     <= 0;
      port_fill_cycles <= 0;
      port_drain_cycles<= 0;
    end else begin
      if (vec_rvalid && vec_rready)  port_r_beats <= port_r_beats + 1;
      if (vec_wvalid && vec_wready)  port_w_beats <= port_w_beats + 1;
      if (|port_fill_en)             port_fill_cycles <= port_fill_cycles + 1;
      if (|port_drain_en)            port_drain_cycles <= port_drain_cycles + 1;
    end
  end

  // ---------------------------------------------------------------------------
  // Where a load's cycles go
  //
  // A load occupies the unit for 62 cycles in the stream kernel and carries eight beats of 64 bytes
  // for it. The gap between those two numbers is what to fix next, and reasoning about it produced
  // three wrong answers in a row, so it is counted instead of argued: every cycle in which a load
  // owns the unit is charged to exactly one bucket, in the priority order below, and the buckets
  // partition the occupancy the summary already prints.
  //
  //   head     the operation is accepted and no address has been announced yet
  //   beat     a read beat arrived - the bus is moving
  //   fill     the *transfer* filled a word of the destination
  //   addr     an address was accepted - the bus is moving
  //   copy     the completion engine moved a granule (fill or old-mapping read)
  //   denied   the fill port had a word to write and did not get it
  //   wait     a run is open with beats to come, and nothing arrived
  //   quiet    a load owns the unit and none of the above is true
  //
  // "fill" and "copy" are separated because they are different faults with the same fix: a fill
  // cycle is the bus outrunning the port, a copy cycle is the tail a renamed destination has to be
  // made complete with before it can retire. The second is proportional to the *register*, not to
  // vl, so it is what a short vector pays and a full one does not.
  // ---------------------------------------------------------------------------
  localparam int unsigned LDP_HEAD  = 0;
  localparam int unsigned LDP_BEAT  = 1;
  localparam int unsigned LDP_FILL  = 2;
  localparam int unsigned LDP_ADDR  = 3;
  localparam int unsigned LDP_COPY  = 4;
  localparam int unsigned LDP_DENY  = 5;
  localparam int unsigned LDP_WAIT  = 6;
  localparam int unsigned LDP_QUIET = 7;
  localparam int unsigned LDP_N     = 8;

  int unsigned ld_phase [LDP_N];
  int unsigned ld_ops;          // loads accepted by the unit
  int unsigned ld_beats_seen;   // read beats that belonged to one
  int unsigned ld_fill_words;   // fill words accepted
  logic        ld_first_ar_q;   // this load has announced at least one address
  int unsigned ld_sel;

  logic ld_any_fill_en, ld_any_fill_gnt, ld_any_ld_fill, ld_any_cp, ld_any_cp_gnt;
  logic ld_any_want_beat;
  always_comb begin
    ld_any_fill_en  = 1'b0;
    ld_any_fill_gnt = 1'b0;
    ld_any_ld_fill  = 1'b0;
    ld_any_cp       = 1'b0;
    ld_any_cp_gnt   = 1'b0;
    ld_any_want_beat= 1'b0;
    for (int unsigned l = 0; l < sxrv_pkg::SIM_LANES; l++) begin
      ld_any_fill_en  = ld_any_fill_en  | i_vec.i_hblsu.fill_en_o[l];
      ld_any_fill_gnt = ld_any_fill_gnt | (i_vec.i_hblsu.fill_en_o[l] &
                                           i_vec.i_hblsu.fill_ready_i[l]);
      // The transfer's own fill wins the port when both want it, which is the unit's own rule.
      ld_any_ld_fill  = ld_any_ld_fill | (i_vec.i_hblsu.ld_fill_en[l] &
                                          i_vec.i_hblsu.fill_ready_i[l]);
      ld_any_cp       = ld_any_cp | i_vec.i_hblsu.cp_dr_en[l] | i_vec.i_hblsu.cp_fill_en[l];
      ld_any_cp_gnt   = ld_any_cp_gnt | (i_vec.i_hblsu.cp_fill_en[l] &
                                         !i_vec.i_hblsu.ld_fill_en[l] &
                                         i_vec.i_hblsu.fill_ready_i[l]);
      // Beats still to arrive for an open run, or a run that wants announcing.
      ld_any_want_beat= ld_any_want_beat |
                        (i_vec.i_hblsu.ld_run_vld[l] &
                         (i_vec.i_hblsu.ld_rx_num[l] < i_vec.i_hblsu.ld_run_nb[l])) |
                        (!i_vec.i_hblsu.ld_run_vld[l] & i_vec.i_hblsu.run_vld[l]);
    end
  end

  always_comb begin
    ld_sel = LDP_QUIET;
    if (i_vec.i_hblsu.r_fire)                        ld_sel = LDP_BEAT;
    else if (ld_any_ld_fill)                         ld_sel = LDP_FILL;
    else if (ld_any_cp_gnt || ld_any_cp)             ld_sel = LDP_COPY;
    else if (i_vec.i_hblsu.ar_fire)                  ld_sel = LDP_ADDR;
    else if (ld_any_fill_en)                         ld_sel = LDP_DENY;
    else if (ld_any_want_beat)                       ld_sel = LDP_WAIT;
    // Highest priority of all: a load that has announced nothing is not waiting for the bus yet.
    if (i_vec.i_hblsu.ld_active_q && !ld_first_ar_q) ld_sel = LDP_HEAD;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int unsigned p = 0; p < LDP_N; p++) ld_phase[p] <= 0;
      ld_ops        <= 0;
      ld_beats_seen <= 0;
      ld_fill_words <= 0;
      ld_first_ar_q <= 1'b0;
    end else begin
      if (i_vec.i_hblsu.ld_active_q) ld_phase[ld_sel] <= ld_phase[ld_sel] + 1;
      // A load is counted where it is accepted, not where it is active: the occupancy bucket below
      // is what a *cycle* count says about the head, and conflating the two hides how many loads
      // the per-load average is over.
      if (i_vec.i_hblsu.accept && (op_class(i_vec.i_hblsu.req_i.op) == CLS_MEM_LD))
        ld_ops <= ld_ops + 1;
      if (i_vec.i_hblsu.r_fire)     ld_beats_seen <= ld_beats_seen + 1;
      if (ld_any_fill_gnt)          ld_fill_words <= ld_fill_words + 1;
      if (!i_vec.i_hblsu.ld_active_q)          ld_first_ar_q <= 1'b0;
      else if (i_vec.i_hblsu.ar_fire)          ld_first_ar_q <= 1'b1;
    end
  end

  // ---------------------------------------------------------------------------
  // Where a store's cycles go
  //
  // Same treatment for the write side, and the buckets are chosen so that the two questions that
  // keep coming up are answered by a number rather than an argument: whether the drain port feeds
  // the write channel fast enough (`drain` against `starve`), and whether the bus refuses beats
  // (`wstall`). A store's occupancy that is none of these is `quiet`.
  //
  //   aw       an address was accepted
  //   wbeat    a write beat was accepted
  //   drain    the register file granted a word to the drain port
  //   bres     the write response arrived
  //   starve   the write channel was on the bus, had nothing to send, and the drain is the reason
  //   wstall   a beat was offered and the bus refused it
  //   quiet    a store owns the unit and none of the above is true
  // ---------------------------------------------------------------------------
  localparam int unsigned STP_AW     = 0;
  localparam int unsigned STP_WBEAT  = 1;
  localparam int unsigned STP_DRAIN  = 2;
  localparam int unsigned STP_BRES   = 3;
  localparam int unsigned STP_STARVE = 4;
  localparam int unsigned STP_WSTALL = 5;
  localparam int unsigned STP_QUIET  = 6;
  localparam int unsigned STP_N      = 7;

  int unsigned st_phase [STP_N];
  int unsigned st_ops;

  // ---------------------------------------------------------------------------
  // Per-cycle timeline of a store
  //
  // The buckets say how many cycles a store spends in each phase; they cannot say in what
  // *order*, and the order is what decides whether a phase can be overlapped with another.
  // One store is recorded per cycle as a three-bit code (`+sttrace` prints the first four),
  // so that "15 cycles of protocol" becomes a visible sequence rather than a residual.
  // ---------------------------------------------------------------------------
  localparam int unsigned STTR_STORES = 4;
  localparam int unsigned STTR_CYC    = 64;
  logic [STTR_STORES-1:0][STTR_CYC-1:0][2:0] sttr_code;
  int unsigned sttr_s, sttr_c;
  bit          sttrace_en;
  // Codes are stored one above the bucket index so that zero means "no cycle recorded":
  // the bucket index alone cannot distinguish an AW cycle from an empty slot, and the
  // timeline's length is read off the last non-zero slot.
  function automatic string sttr_letter(input logic [2:0] c);
    case (c)
      3'd1: return "A";   // aw accepted
      3'd2: return "b";   // write beat
      3'd3: return "d";   // drain grant
      3'd4: return "R";   // write response
      3'd5: return "s";   // starve (write channel up, buffer empty)
      3'd6: return "X";   // wstall (bus refused a beat)
      3'd7: return ".";   // quiet
      default: return " "; // nothing recorded
    endcase
  endfunction
  int unsigned st_drain_words;
  int unsigned st_sel;
  logic        st_any_drain_gnt;
  logic        st_w_empty;        // the write channel wants a beat and has none

  always_comb begin
    st_any_drain_gnt = 1'b0;
    for (int unsigned l = 0; l < sxrv_pkg::SIM_LANES; l++)
      st_any_drain_gnt = st_any_drain_gnt | (i_vec.i_hblsu.st_dr_en[l] &
                                             i_vec.i_hblsu.drain_ready_i[l]);
    // w_state 2 is W_DATA (see the unit's write-channel state machine): the write channel is
    // allowed to drive a beat and the buffer for the lane it holds is empty.
    st_w_empty = (i_vec.i_hblsu.w_state == 2'd2) &&
                 (i_vec.i_hblsu.st_cnt[i_vec.i_hblsu.w_lane] == '0);
  end

  always_comb begin
    st_sel = STP_QUIET;
    if (i_vec.i_hblsu.aw_fire)                    st_sel = STP_AW;
    else if (i_vec.i_hblsu.w_fire)                st_sel = STP_WBEAT;
    else if (st_any_drain_gnt)                    st_sel = STP_DRAIN;
    else if (i_vec.i_hblsu.b_fire)                st_sel = STP_BRES;
    else if (i_vec.i_hblsu.axi_wvalid_o && !i_vec.i_hblsu.axi_wready_i) st_sel = STP_WSTALL;
    else if (st_w_empty)                          st_sel = STP_STARVE;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int unsigned p = 0; p < STP_N; p++) st_phase[p] <= 0;
      st_ops         <= 0;
      st_drain_words <= 0;
      sttr_code      <= '0;
      sttr_s         <= 0;
      sttr_c         <= 0;
    end else begin
      if (i_vec.i_hblsu.st_active_q) st_phase[st_sel] <= st_phase[st_sel] + 1;

      if (i_vec.i_hblsu.st_active_q) begin
        if (sttr_s < STTR_STORES && sttr_c < STTR_CYC)
          sttr_code[sttr_s][sttr_c] <= (st_sel[2:0] + 3'd1);
        sttr_c <= sttr_c + 1;
      end else if (sttr_c != 0) begin
        sttr_s <= sttr_s + 1;
        sttr_c <= 0;
      end
      if (i_vec.i_hblsu.accept && (op_class(i_vec.i_hblsu.req_i.op) == CLS_MEM_ST))
        st_ops <= st_ops + 1;
      if (st_any_drain_gnt) st_drain_words <= st_drain_words + 1;
    end
  end

  // ---------------------------------------------------------------------------
  // Retire and issue trace
  //
  // A hang in an integrated core is not diagnosable from the outside unless the testbench can say
  // which instruction retired last and which one did not. The core's RVFI probe bus in this CVA6
  // version carries pipeline pointers rather than a retire record, so the trace reads the commit
  // stage and the CV-X-IF boundary directly. Read-only hierarchical access, the same mechanism the
  // unit testbenches use; it is diagnosis, not a check.
  // ---------------------------------------------------------------------------
  bit               trace_en;
  integer           ctrace_fd;      // retire trace file, opened by +ctrace
  logic [63:0]      dbg_pc;
  logic             dbg_valid, dbg_ack, dbg_fu, dbg_ex;
  logic [3:0]       dbg_fu_e;
  logic [4:0]       dbg_rd;
  logic [63:0]      dbg_result;
  logic [63:0]      last_retire_pc;
  int unsigned      retire_count;
  int unsigned      stall_cycles;
  int unsigned      same_pc_count;
  int unsigned      commit_invalid_acks;

  assign dbg_pc     = i_core.i_cva6_pipeline.commit_stage_i.commit_instr_i[0].pc;
  assign dbg_valid  = i_core.i_cva6_pipeline.commit_stage_i.commit_instr_i[0].valid;
  assign dbg_ack    = i_core.i_cva6_pipeline.commit_stage_i.commit_ack_o[0];
  assign dbg_fu_e   = i_core.i_cva6_pipeline.commit_stage_i.commit_instr_i[0].fu;
  assign dbg_rd     = i_core.i_cva6_pipeline.commit_stage_i.commit_instr_i[0].rd;
  assign dbg_result = i_core.i_cva6_pipeline.commit_stage_i.commit_instr_i[0].result;
  assign dbg_ex     = i_core.i_cva6_pipeline.commit_stage_i.commit_instr_i[0].ex.valid;

  // Both commit ports, for the retire trace only. The block above watches port 0, which is enough
  // to see that the pipeline is or is not retiring, and that is what it is for. A trace of the
  // program has to hold every instruction, and this configuration retires two per cycle
  // (`NrCommitPorts: 2`): reading port 0 alone loses every second instruction, which turns a
  // differential against Spike into a comparison of half a program that happens to agree.
  logic [63:0]      dbg_pc_p     [CVA6Cfg.NrCommitPorts];
  logic [3:0]       dbg_fu_p     [CVA6Cfg.NrCommitPorts];
  logic [4:0]       dbg_rd_p     [CVA6Cfg.NrCommitPorts];
  logic [63:0]      dbg_result_p [CVA6Cfg.NrCommitPorts];
  logic [CVA6Cfg.NrCommitPorts-1:0] dbg_ack_p;
  for (genvar gp = 0; gp < CVA6Cfg.NrCommitPorts; gp++) begin : gen_ctrace_port
    assign dbg_pc_p[gp]     = i_core.i_cva6_pipeline.commit_stage_i.commit_instr_i[gp].pc;
    assign dbg_fu_p[gp]     = i_core.i_cva6_pipeline.commit_stage_i.commit_instr_i[gp].fu;
    assign dbg_rd_p[gp]     = i_core.i_cva6_pipeline.commit_stage_i.commit_instr_i[gp].rd;
    assign dbg_result_p[gp] = i_core.i_cva6_pipeline.commit_stage_i.commit_instr_i[gp].result;
    assign dbg_ack_p[gp]    = i_core.i_cva6_pipeline.commit_stage_i.commit_ack_o[gp];
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      retire_count        <= 0;
      last_retire_pc      <= '0;
      stall_cycles        <= 0;
      same_pc_count       <= 0;
      commit_invalid_acks <= 0;
    end else begin
      if (dbg_ack) begin
        retire_count   <= retire_count + 1;
        // Machine-readable retire trace for the per-instruction differential against Spike
        // (reports/15 section 15.85). One line per retired instruction, in program order: cycle,
        // pc, fu, rd, result. Both ports, port 0 first, because the whole point of the file is
        // that no instruction is missing from it.
        if (ctrace_fd != 0)
          for (int unsigned p = 0; p < CVA6Cfg.NrCommitPorts; p++)
            if (dbg_ack_p[p])
              $fdisplay(ctrace_fd, "%0d %016h %0d %0d %016h",
                        cycles, dbg_pc_p[p], dbg_fu_p[p], dbg_rd_p[p], dbg_result_p[p]);
        last_retire_pc <= dbg_pc;
        stall_cycles   <= 0;
        same_pc_count  <= (dbg_pc == last_retire_pc) ? same_pc_count + 1 : 0;
        if (!dbg_valid) commit_invalid_acks <= commit_invalid_acks + 1;
        if (trace_en)
          $display("[%0d] commit pc=%016h valid=%0b fu=%0d rd=%0d result=%016h ex=%0b",
                   cycles, dbg_pc, dbg_valid, dbg_fu_e, dbg_rd, dbg_result, dbg_ex);
      end else begin
        stall_cycles <= stall_cycles + 1;
        if (stall_cycles == 1500 && trace_en)
          $display("[%0d] no commit for 1500 cycles; head pc=%016h valid=%0b fu=%0d rd=%0d",
                   cycles, dbg_pc, dbg_valid, dbg_fu_e, dbg_rd);
      end
    end
  end

  // ---------------------------------------------------------------------------
  // The scalar prologue, instruction by instruction
  //
  // The four-bucket partition (section 15.71) put every kernel cycle in one of
  // four buckets and found `scalar` to be the largest, 36-49% of each kernel.
  // That bucket is two different things: cycles with nothing in the vector
  // machine because the program has not reached its first vector operation, and
  // cycles at the end after the last one. `sc_pro_cyc` separates them and puts
  // the prologue at 329, 338 and 409 cycles.
  //
  // This block says what those cycles were. Two histograms, one per phase,
  // keyed by the retiring PC: how often the PC retired, and how many cycles
  // passed before it retired, charged to the instruction that finally did. The
  // three shapes are told apart by the table rather than argued about:
  // instruction fetch is a few distinct PCs with one long gap each, a cold
  // first line is a single gap on the first retirement, and pointer arithmetic
  // is one PC retiring many times with a short gap.
  //
  // The port-0 counters are the same measurement from the bus's side. A line
  // the I$ has never served is a read burst on the scalar core's port, and a
  // 128-byte line at that port's 64-bit width is sixteen beats in one burst,
  // charged in full: the memory model keeps one read outstanding per port.
  // Diagnosis, not a check.
  // ---------------------------------------------------------------------------
  localparam int unsigned PCH_SLOTS = 64;
  logic [63:0]      pch_pc  [PCH_SLOTS];
  int unsigned      pch_ret [2][PCH_SLOTS];
  int unsigned      pch_gap [2][PCH_SLOTS];
  int unsigned      pch_used, pch_lost, pch_gapnow;
  int unsigned      p0_ar_pro, p0_ar_bod, p0_beat_pro, p0_beat_bod;
  int unsigned      p0_blk_pro, p0_blk_bod;
  int unsigned      p0_tab_n;
  logic [63:0]      p0_tab_addr [16];
  logic [7:0]       p0_tab_len  [16];
  int unsigned      p0_tab_cyc  [16];

  // The fetch side of the same question, read from the front end rather than from the bus. This
  // core's frontend issues one fetch request and waits for its data before issuing the next, so a
  // fetch that costs more than one cycle per request is a serialisation point no matter how fast
  // the memory is. `inflight` is the wait for data, `itlb` the wait for a translation, `rewind` the
  // fetch thrown away because its address was not translated yet.
  `define FCH i_core.i_cva6_pipeline.i_frontend.gen_fetch_vipt.i_frontend_fetch
  logic             fch_inflight, fch_itlb, fch_rewind, fch_issue;
  int unsigned      fch_iss_pro, fch_iss_bod, fch_inf_pro, fch_inf_bod;
  int unsigned      fch_tlb_pro, fch_tlb_bod, fch_rw_pro, fch_rw_bod;
  assign fch_inflight = `FCH.inflight_valid_q;
  assign fch_itlb     = `FCH.itlb_waiting;
  assign fch_rewind   = `FCH.rewind;
  assign fch_issue    = `FCH.issue;

  // The same question one step closer to the core: the address the front end is asking for, and
  // whether it is asking. The interval from reset release to the first read burst on the bus contains
  // either a front end that has not asked yet or a front end whose request was not being served, and
  // the two are fixed in different places.
  logic             fch_areq;
  logic [63:0]      fch_vaddr, fch_first_vaddr;
  int unsigned      fch_areq_cyc, fch_areq_first, fch_pc_changes;
  logic [63:0]      fch_vaddr_q;
  assign fch_areq  = `FCH.areq_o.fetch_req;
  assign fch_vaddr = i_core.i_cva6_pipeline.i_frontend.fetch_vaddr;
  `undef FCH

  // Where the 259 cycles of section 15.72 are spent, one block at a time. The interval is between a
  // front end that is asking (cycle 1) and an AR on the bus (cycle 259), and the candidates the
  // review listed - an I-cache reset FSM, tag/valid-array initialisation, the HPDcache handshake, an
  // MMU-to-cache ready gate - are all in that interval. These probes split it: does the request
  // reach the I-cache's miss unit, is the I-cache being flushed the whole time, and does the
  // subsystem's read port ever offer an address before the bus sees one.
  logic             pr_flush, pr_miss_req, pr_sub_req, pr_areq_pipe, pr_arsp_pipe;
  int unsigned      pr_flush_cyc, pr_miss_first, pr_sub_first;
  int unsigned      pr_areq_pipe_first, pr_arsp_pipe_first, pr_areq_pipe_cyc, pr_stuck_cyc;
  assign pr_flush      = i_core.gen_cache_subsystem.i_cache_subsystem.icache_flush_i;
  assign pr_miss_req   = i_core.gen_cache_subsystem.i_cache_subsystem.i_icache.icache_mem_req_read_valid_o;
  assign pr_sub_req    = i_core.gen_cache_subsystem.i_cache_subsystem.icache_miss_valid;
  // The two ends of the translation handshake. The front end's own request is `fch_areq` above; these
  // are the same request where it enters the MMU and the answer coming back, so the interval can be
  // charged to the block instead of to the wire.
  assign pr_areq_pipe = i_core.i_cva6_pipeline.fetch_areq_frontend_ex.fetch_req;
  assign pr_arsp_pipe = i_core.i_cva6_pipeline.fetch_arsp_ex_frontend.fetch_valid;

  // The I-cache's own request handshake. `core_req_ready_o` low for the interval means the cache was
  // not accepting work at all - an initialisation gate - while high with a late miss request means it
  // accepted the fetch and its miss path was slow. The two have different fixes, so this is the probe
  // that decides between them.
  logic             pr_cache_ready, pr_cache_req;
  int unsigned      pr_cache_ready_first, pr_cache_busy_cyc;
  assign pr_cache_req   = i_core.gen_cache_subsystem.i_cache_subsystem.i_icache.icache_req_valid[0];
  assign pr_cache_ready = i_core.gen_cache_subsystem.i_cache_subsystem.i_icache.icache_req_ready[0];

  // ---------------------------------------------------------------------------
  // Who owns the first 256 cycles
  //
  // Section 15.77 localised the start-up gate to the I-cache's `core_req_ready_o` without saying which
  // of its inputs holds it. The adapter in front of the cache has one candidate that runs to a fixed
  // length rather than to an event: at reset CVA6 pulses the I-cache flush and the adapter answers it
  // with a flush-invalidate-all CMO request, and it refuses fetches (`forward_fetch`) until that request
  // has been acknowledged. These probes time that flush instead of arguing about it.
  // ---------------------------------------------------------------------------
  logic        pr_ffwd_flush;      // fetches are being refused for a flush
  logic [1:0]  pr_ffsm;            // 0 idle, 1 waiting for the flush response
  int unsigned pr_ffwd_cyc, pr_ffwd_first, pr_ffwd_last;
  int unsigned pr_ffsm_cyc, pr_ffsm_first, pr_ffsm_last;
  int unsigned pr_chflush_cyc;

  assign pr_ffwd_flush = i_core.gen_cache_subsystem.i_cache_subsystem.i_icache
                           .i_cva6_hpicache_if_adapter.forward_flush;
  assign pr_ffsm       = i_core.gen_cache_subsystem.i_cache_subsystem.i_icache
                           .i_cva6_hpicache_if_adapter.flush_fsm_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pr_ffwd_cyc    <= 0;
      pr_ffwd_first  <= 0;
      pr_ffwd_last   <= 0;
      pr_ffsm_cyc    <= 0;
      pr_ffsm_first  <= 0;
      pr_ffsm_last   <= 0;
      pr_chflush_cyc <= 0;
    end else begin
      if (pr_flush) pr_chflush_cyc <= pr_chflush_cyc + 1;
      if (pr_ffwd_flush) begin
        pr_ffwd_cyc <= pr_ffwd_cyc + 1;
        if (pr_ffwd_first == 0) pr_ffwd_first <= cycles;
        pr_ffwd_last <= cycles;
      end
      if (pr_ffsm != 2'd0) begin
        pr_ffsm_cyc <= pr_ffsm_cyc + 1;
        if (pr_ffsm_first == 0) pr_ffsm_first <= cycles;
        pr_ffsm_last <= cycles;
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pr_flush_cyc <= 0;
      pr_miss_first <= 0;
      pr_sub_first  <= 0;
      pr_areq_pipe_first <= 0;
      pr_arsp_pipe_first <= 0;
      pr_areq_pipe_cyc   <= 0;
      pr_stuck_cyc       <= 0;
      pr_cache_ready_first <= 0;
      pr_cache_busy_cyc    <= 0;
    end else begin
      if (pr_flush) pr_flush_cyc <= pr_flush_cyc + 1;
      if (pr_miss_req && (pr_miss_first == 0)) pr_miss_first <= cycles;
      if (pr_sub_req && (pr_sub_first == 0)) pr_sub_first <= cycles;
      if (pr_areq_pipe) pr_areq_pipe_cyc <= pr_areq_pipe_cyc + 1;
      if (pr_areq_pipe && (pr_areq_pipe_first == 0)) pr_areq_pipe_first <= cycles;
      if (pr_arsp_pipe && (pr_arsp_pipe_first == 0)) pr_arsp_pipe_first <= cycles;
      // Offered and not yet answered: the interval the 259 cycles live in.
      if (pr_areq_pipe && !pr_arsp_pipe) pr_stuck_cyc <= pr_stuck_cyc + 1;
      if (pr_cache_ready && (pr_cache_ready_first == 0)) pr_cache_ready_first <= cycles;
      if (pr_cache_req && !pr_cache_ready) pr_cache_busy_cyc <= pr_cache_busy_cyc + 1;
    end
  end

  // ---------------------------------------------------------------------------
  // Who owns the closing window (report 15 section 15.90)
  //
  // Section 15.89 could not attribute the interval between a kernel's last store completion and the
  // cycle the bench stops counting: 11-12% of a short kernel, 51% of the gather's run. The retire
  // trace answers the first half of the question without a probe - nothing retires at all in that
  // interval, so it is a stall and not issued work - and this block names the stall's owner. A
  // `fence.i` retires, the controller asserts `flush_dcache_o` and waits for the cache's ack, so the
  // two signals split the interval three ways: the core before the flush, the cache during it, and
  // the core after it. Sampling every HOLE_SAMPLE cycles keeps the log short; `+hole` is off by default so
  // the ordinary kernels print what they always printed.
  // ---------------------------------------------------------------------------
  localparam int unsigned HOLE_SAMPLE = 100;
  logic             pr_dcflush, pr_dcack;
  int unsigned      pr_dcflush_cyc, pr_dcflush_first, pr_dcflush_last;
  int unsigned      pr_dcack_first, pr_dcack_cyc;
  logic             pr_hole_en;
  // Traffic the core's own memory port carries while the flush is outstanding. A flush that moves one
  // or two dirty lines is a directory scan; a flush that moves thousands of beats is a write-back of
  // data the cache was holding, and the two have nothing in common as a cost model.
  int unsigned      pr_dc_aw, pr_dc_w, pr_dc_ar;
  // ---------------------------------------------------------------------------------------------
  // Is the MMU asking for translation while the vector path uses physical addresses? (section 15.94)
  //
  // `satp.MODE != Bare` is the machine saying every access goes through a page table. The vector
  // LSUs have no translation port, so they use the virtual address as a physical one - silently. This
  // counts the cycles the mode is on and the traffic issued while it was, so the deviation is
  // measured on the run instead of being read off the source.
  // ---------------------------------------------------------------------------------------------
  logic             pr_satp_sv;
  int unsigned      pr_satp_cyc, pr_satp_first, pr_satp_beat;
  logic [63:0]      pr_satp_val;
  assign pr_satp_sv  = i_core.i_cva6_pipeline.csr_regfile_i.satp_mode_is_sv;
  assign pr_satp_val = i_core.i_cva6_pipeline.csr_regfile_i.satp_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pr_satp_cyc   <= 0;
      pr_satp_first <= 0;
      pr_satp_beat  <= 0;
    end else if (pr_satp_sv) begin
      pr_satp_cyc <= pr_satp_cyc + 1;
      if (pr_satp_first == 0) pr_satp_first <= cycles;
      if (vec_arvalid && vec_arready) pr_satp_beat <= pr_satp_beat + 1;
    end
  end

  assign pr_dcflush = i_core.i_cva6_pipeline.dcache_flush_o;
  assign pr_dcack   = i_core.gen_cache_subsystem.i_cache_subsystem.dcache_flush_ack_o;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pr_dcflush_cyc   <= 0;
      pr_dcflush_first <= 0;
      pr_dcflush_last  <= 0;
      pr_dcack_first   <= 0;
      pr_dcack_cyc     <= 0;
      pr_dc_aw         <= 0;
      pr_dc_w          <= 0;
      pr_dc_ar         <= 0;
    end else begin
      if (pr_dcflush) begin
        pr_dcflush_cyc <= pr_dcflush_cyc + 1;
        if (pr_dcflush_first == 0) pr_dcflush_first <= cycles;
        pr_dcflush_last <= cycles;
      end
      if (pr_dcack) begin
        pr_dcack_cyc <= pr_dcack_cyc + 1;
        if (pr_dcack_first == 0) pr_dcack_first <= cycles;
      end
      if (pr_dcflush) begin
        if (core_req.ar_valid && core_resp.ar_ready) pr_dc_ar <= pr_dc_ar + 1;
        if (core_req.aw_valid && core_resp.aw_ready) pr_dc_aw <= pr_dc_aw + 1;
        if (core_req.w_valid && core_resp.w_ready) pr_dc_w <= pr_dc_w + 1;
      end
      // The window is enabled by the plusarg at time zero and by nothing else: a sample that only
      // started after the last strip would have to guess where the strip ended.
      if (pr_hole_en && ((cycles % HOLE_SAMPLE) == 0) && (cycles > 2000))
        $display("hole: [%0d] pc=%016h v=%0b dcflush=%0b(%0d) dcack=%0d icreq=%0b icrdy=%0b vq=%0d same=%0d",
                 cycles, dbg_pc, dbg_valid, pr_dcflush, pr_dcflush_cyc, pr_dcack_cyc, pr_cache_req,
                 pr_cache_ready, vec_count, same_pc_count);
    end
  end

  initial pr_hole_en = $test$plusargs("hole");

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pch_used   <= 0;
      pch_lost   <= 0;
      pch_gapnow <= 0;
      p0_ar_pro  <= 0;
      p0_ar_bod  <= 0;
      p0_beat_pro <= 0;
      p0_beat_bod <= 0;
      p0_blk_pro <= 0;
      p0_blk_bod <= 0;
      p0_tab_n   <= 0;
      fch_iss_pro <= 0;
      fch_iss_bod <= 0;
      fch_inf_pro <= 0;
      fch_inf_bod <= 0;
      fch_tlb_pro <= 0;
      fch_tlb_bod <= 0;
      fch_rw_pro  <= 0;
      fch_rw_bod  <= 0;
      fch_areq_cyc   <= 0;
      fch_areq_first <= 0;
      fch_pc_changes <= 0;
      fch_first_vaddr <= '0;
      fch_vaddr_q    <= '0;
      for (int unsigned s = 0; s < PCH_SLOTS; s++) begin
        pch_pc[s] <= '0;
        pch_ret[0][s] <= 0;
        pch_ret[1][s] <= 0;
        pch_gap[0][s] <= 0;
        pch_gap[1][s] <= 0;
      end
      for (int unsigned s = 0; s < 16; s++) begin
        p0_tab_addr[s] <= '0;
        p0_tab_len[s]  <= '0;
        p0_tab_cyc[s]  <= 0;
      end
    end else begin
      pch_gapnow <= pch_gapnow + 1;

      if (dbg_ack && !sc_done_q) begin
        int unsigned slot;
        int unsigned ph;
        logic        found;
        ph    = sc_pro_done_q ? 1 : 0;
        slot  = PCH_SLOTS;
        found = 1'b0;
        for (int unsigned s = 0; s < PCH_SLOTS; s++) begin
          if (!found && ((pch_ret[0][s] | pch_ret[1][s]) != 0) && (pch_pc[s] == dbg_pc)) begin
            slot  = s;
            found = 1'b1;
          end
        end
        if (!found) begin
          if (pch_used < PCH_SLOTS) slot = pch_used;
          else pch_lost <= pch_lost + 1;
        end
        if (slot < PCH_SLOTS) begin
          pch_pc[slot]       <= dbg_pc;
          pch_ret[ph][slot]  <= pch_ret[ph][slot] + 1;
          pch_gap[ph][slot]  <= pch_gap[ph][slot] + pch_gapnow;
          if (!found) pch_used <= pch_used + 1;
        end
        pch_gapnow <= 0;
      end

      if (fch_areq) fch_areq_cyc <= fch_areq_cyc + 1;
      if (fch_areq && (fch_areq_first == 0)) begin
        fch_areq_first  <= cycles;
        fch_first_vaddr <= fch_vaddr;
      end
      if (fch_vaddr != fch_vaddr_q) begin
        fch_pc_changes <= fch_pc_changes + 1;
        fch_vaddr_q    <= fch_vaddr;
      end
      if (fch_issue) begin
        if (sc_pro_done_q) fch_iss_bod <= fch_iss_bod + 1;
        else               fch_iss_pro <= fch_iss_pro + 1;
      end
      if (fch_inflight) begin
        if (sc_pro_done_q) fch_inf_bod <= fch_inf_bod + 1;
        else               fch_inf_pro <= fch_inf_pro + 1;
      end
      if (fch_itlb) begin
        if (sc_pro_done_q) fch_tlb_bod <= fch_tlb_bod + 1;
        else               fch_tlb_pro <= fch_tlb_pro + 1;
      end
      if (fch_rewind) begin
        if (sc_pro_done_q) fch_rw_bod <= fch_rw_bod + 1;
        else               fch_rw_pro <= fch_rw_pro + 1;
      end

      if (core_req.ar_valid && core_resp.ar_ready) begin
        if (sc_pro_done_q) p0_ar_bod <= p0_ar_bod + 1;
        else               p0_ar_pro <= p0_ar_pro + 1;
        if (!sc_pro_done_q && (p0_tab_n < 16)) begin
          p0_tab_addr[p0_tab_n] <= core_req.ar.addr;
          p0_tab_len[p0_tab_n]  <= core_req.ar.len;
          p0_tab_cyc[p0_tab_n]  <= cycles;
          p0_tab_n              <= p0_tab_n + 1;
        end
      end
      if (core_req.ar_valid && !core_resp.ar_ready) begin
        if (sc_pro_done_q) p0_blk_bod <= p0_blk_bod + 1;
        else               p0_blk_pro <= p0_blk_pro + 1;
      end
      if (core_resp.r_valid && core_req.r_ready) begin
        if (sc_pro_done_q) p0_beat_bod <= p0_beat_bod + 1;
        else               p0_beat_pro <= p0_beat_pro + 1;
      end
    end
  end

  // Dispatches: which unit, which operation, which operands. The first thing to look at when a
  // vector operation hangs, because it separates "the queue never dispatched" from "the unit
  // never finished".
  always_ff @(posedge clk or negedge rst_n) begin
    if (rst_n && trace_en) begin
      for (int unsigned p = 0; p < sxrv_pkg::DISP_PORTS; p++) begin
        if (vec_disp_fire[p])
          $display("[%0d] dispatch port%0d fu=%0d op=%0d instr=%08h rs1=%016h dst=%0d src1=%0d src2=%0d acc=%0d",
                   cycles, p, vec_disp_req[p].fu, vec_disp_req[p].op, vec_disp_req[p].instr,
                   vec_disp_req[p].rs1, vec_disp_req[p].pr_dst_g.r[0], vec_disp_req[p].pr_src1,
                   vec_disp_req[p].pr_src2_g.r[0], vec_disp_req[p].pr_old_g.r[0]);
      end
    end
  end

  // Completions: which unit finished which slot, and whether it faulted. Together with the
  // dispatch lines this separates "never dispatched" from "dispatched and never finished".
  always_ff @(posedge clk or negedge rst_n) begin
    if (rst_n && trace_en) begin
      for (int unsigned f = 0; f < sxrv_pkg::NUM_FU; f++) begin
        if (vec_done_valid[f])
          $display("[%0d] done fu=%0d idx=%0d xid=%0d fault=%0b data=%016h", cycles, f,
                   vec_done[f].idx, vec_done[f].xid, vec_done[f].fault, vec_done[f].data);
      end
    end
  end

  // The load timeline, one operation, one line a cycle. The bucket partition says how many cycles
  // each phase owns; this says in which order they happen, which is the difference between "the
  // port is slow" and "the port is idle because the next burst has not been announced".
  bit          ld_trace_en;
  int unsigned ld_trace_ops;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ld_trace_ops <= 0;
    end else if (ld_trace_en && i_vec.i_hblsu.ld_active_q) begin
      $display("[%0d] ld ar=%0d r=%0d runv=%b rx=%0d,%0d,%0d,%0d dr=%0d,%0d,%0d,%0d fill=%b",
               cycles, i_vec.i_hblsu.ar_fire, i_vec.i_hblsu.r_fire, i_vec.i_hblsu.ld_run_vld,
               i_vec.i_hblsu.ld_rx_num[0], i_vec.i_hblsu.ld_rx_num[1],
               i_vec.i_hblsu.ld_rx_num[2], i_vec.i_hblsu.ld_rx_num[3],
               i_vec.i_hblsu.ld_dr_num[0], i_vec.i_hblsu.ld_dr_num[1],
               i_vec.i_hblsu.ld_dr_num[2], i_vec.i_hblsu.ld_dr_num[3],
               ld_any_fill_gnt);
    end
  end

  // The vector bus and the store-commit grant. A store that never completes is either ungranted -
  // the sequencer only names the queue head - or granted and stuck on the bus, and those two want
  // opposite debugging, so the trace says which.
  always_ff @(posedge clk or negedge rst_n) begin
    if (rst_n && trace_en) begin
      if (vec_st_commit_valid)
        $display("[%0d] st_grant idx=%0d xid=%0d", cycles, vec_st_commit_idx, vec_st_commit_xid);
      if (vec_ret_commit_valid)
        $display("[%0d] ret_pub idx=%0d xid=%0d", cycles, vec_ret_commit_idx, vec_ret_commit_xid);
      if (vec_awvalid && vec_awready)
        $display("[%0d] vec AW addr=%016h len=%0d size=%0d", cycles, vec_awaddr, vec_awlen,
                 vec_awsize);
      if (vec_wvalid && vec_wready)
        $display("[%0d] vec W last=%0b strb=%h", cycles, vec_wlast, vec_wstrb);
      if (vec_bvalid) $display("[%0d] vec B resp=%0d", cycles, vec_bresp);
      if (vec_arvalid && vec_arready)
        $display("[%0d] vec AR addr=%016h len=%0d", cycles, vec_araddr, vec_arlen);
      // The store drain, lane 0: a W burst that stops after one beat is either not being fed
      // (st_cnt stays zero) or not being granted (w_state stuck), and these five numbers say which.
      if (i_vec.i_hblsu.st_active_q && (cycles < 900))
        $display("[%0d] st lane0 cnt=%0d iss_beat=%0d/%0d dr_en=%0b cap_vld=%0b w_state=%0d w_beat=%0d",
                 cycles, i_vec.i_hblsu.st_cnt[0], i_vec.i_hblsu.st_iss_beat[0],
                 i_vec.i_hblsu.op_beats[0], i_vec.i_hblsu.st_dr_en[0],
                 i_vec.i_hblsu.st_cap_vld[0], i_vec.i_hblsu.w_state, i_vec.i_hblsu.w_beat);
    end
  end

  // The CV-X-IF boundary: what the core offers and what the sequencer accepts.
  always_ff @(posedge clk or negedge rst_n) begin
    if (rst_n && trace_en) begin
      if (i_core.i_sxrv_cvxif_shim.issue_valid && i_core.i_sxrv_cvxif_shim.issue_accept)
        $display("[%0d] cvxif accept instr=%08h id=%0d", cycles,
                 i_core.i_sxrv_cvxif_shim.issue_instr, i_core.i_sxrv_cvxif_shim.issue_id);
      if (i_core.i_sxrv_cvxif_shim.result_valid && i_core.i_sxrv_cvxif_shim.result_ready)
        $display("[%0d] cvxif result  id=%0d rd=%0d we=%0b data=%016h", cycles,
                 i_core.i_sxrv_cvxif_shim.result_id, i_core.i_sxrv_cvxif_shim.result_rd,
                 i_core.i_sxrv_cvxif_shim.result_we, i_core.i_sxrv_cvxif_shim.result_data);
    end
  end

`ifdef SXRV_CVXIF
  // ---------------------------------------------------------------------------
  // The authority monitor (overlay/patches/0005)
  // ---------------------------------------------------------------------------
  // Two invariants and one history. The invariants are wiring statements that hold in every
  // cycle of every image, so they cost nothing to check and cannot pass by accident:
  //
  //   1. the effective data privilege is MPP when MPRV selects it and the current privilege
  //      otherwise. This is the bit a vector store's permission check rides on, and getting it
  //      wrong is invisible in M-mode, which is where every other test in this repository runs.
  //   2. translation is never on for an access whose effective privilege is M. That is the
  //      section 15.102 row, and the failure mode is the opposite direction of the review's
  //      section 5.2 one:
  //      a machine-mode vector access refused because satp happened to be non-Bare.
  //
  // The history is what the three images do to the signals, printed with the numbers, because
  // "soc-satp passes" and "satp was written and translation stayed off" are the same verdict
  // and very different facts.
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      auth_priv_bad         <= 0;
      auth_mmode_translate  <= 0;
      auth_sfence_pulses    <= 0;
      auth_translate_cycles <= 0;
      auth_priv_events      <= 0;
      auth_last_priv        <= riscv::PRIV_LVL_M;
      auth_last_ppn         <= '0;
      auth_priv_log         <= "";
    end else begin
      if (auth_data_priv != (auth_mprv ? auth_mpp : auth_priv)) auth_priv_bad <= auth_priv_bad + 1;
      if (auth_translate && (auth_data_priv == riscv::PRIV_LVL_M))
        auth_mmode_translate <= auth_mmode_translate + 1;
      if (auth_sfence) auth_sfence_pulses <= auth_sfence_pulses + 1;
      if (auth_translate) auth_translate_cycles <= auth_translate_cycles + 1;
      if (auth_priv != auth_last_priv) begin
        auth_priv_events <= auth_priv_events + 1;
        auth_last_priv   <= auth_priv;
        auth_priv_log    <= {auth_priv_log, (auth_priv == riscv::PRIV_LVL_M) ? "M" :
                             (auth_priv == riscv::PRIV_LVL_S) ? "S" : "U"};
        $display("[%0d] authority: priv %s -> %s, translate=%0b asid=%0d", cycles,
                 (auth_last_priv == riscv::PRIV_LVL_M) ? "M" :
                 (auth_last_priv == riscv::PRIV_LVL_S) ? "S" : "U",
                 (auth_priv == riscv::PRIV_LVL_M) ? "M" :
                 (auth_priv == riscv::PRIV_LVL_S) ? "S" : "U", auth_translate, auth_asid);
      end
      if (auth_satp_ppn != auth_last_ppn) begin
        auth_last_ppn <= auth_satp_ppn;
        $display("[%0d] authority: satp.PPN=%09h mprv=%0b mpp=%s sum=%0b mxr=%0b", cycles,
                 auth_satp_ppn, auth_mprv,
                 (auth_mpp == riscv::PRIV_LVL_M) ? "M" :
                 (auth_mpp == riscv::PRIV_LVL_S) ? "S" : "U", auth_sum, auth_mxr);
      end
    end
  end
`endif

  task automatic chk(input string what, input bit ok);
    checks++;
    if (!ok) begin
      errors++;
      $display("  FAIL %s", what);
    end
  endtask

  // At quiescence the free list is the whole register file minus the architectural mappings, and
  // nothing else. A rename leak is invisible to every data check in this file - it moves no data -
  // so it needs its own statement, printed with the numbers rather than only as a verdict:
  // "two registers missing" is a diagnosis, "the free list is wrong" is a bug report.
  // The loop kernel's inputs, written through the back door before reset is released. A is i and
  // B is 2i as binary64, so C must be 3i - exact for every element here, and different for every
  // element, which is what makes an off-by-one strip or a permuted lane fail rather than land on
  // the right answer by luck.
  task automatic fill_stream_inputs();
    for (int unsigned e = 0; e < SN_ELEM; e++) begin
      @(negedge clk);
      pre_we   = 1'b1;
      pre_addr = SA_ADDR + 64'(e) * 64'd8;
      pre_data = $realtobits(real'(e));
    end
    for (int unsigned e = 0; e < SN_ELEM; e++) begin
      @(negedge clk);
      pre_we   = 1'b1;
      pre_addr = SB_ADDR + 64'(e) * 64'd8;
      pre_data = $realtobits(2.0 * real'(e));
    end
    @(negedge clk);
    pre_we = 1'b0;
    $display("filled A[i] = i and B[i] = 2i for %0d elements at %016h / %016h",
             SN_ELEM, SA_ADDR, SB_ADDR);
  endtask

  // The gather kernel's index: (7 e) mod N, as a byte offset into A. Chosen so that consecutive
  // outputs are 56 bytes apart and wrap seven times over the array - no strip is contiguous, no
  // consecutive pair shares a beat, and every one of the N elements of A is read exactly seven times.
  function automatic int unsigned gather_index(input int unsigned e);
    return (7 * e) % SN_ELEM;
  endfunction

  // The Linux-shaped recovery kernel's inputs: OLD at 0x80002000 (256 binary64 values
  // 0x1000+e), NEW at 0x80002800 (128 values 0x2000+e, which the retried vector load
  // reads from element 128 at base 0x80002400), and the sentinel in the unmapped page
  // that the scalar probe load must read after the handler maps it.
  task automatic fill_urecov_inputs();
    for (int unsigned e = 0; e < 256; e++) begin
      @(negedge clk);
      pre_we   = 1'b1;
      pre_addr = UREC_OLD + 64'(e) * 64'd8;
      pre_data = 64'h1000 + 64'(e);
    end
    for (int unsigned e = 0; e < 128; e++) begin
      @(negedge clk);
      pre_we   = 1'b1;
      pre_addr = UREC_NEW + 64'(e) * 64'd8;
      pre_data = 64'h2000 + 64'(e);
    end
    @(negedge clk);
    pre_we   = 1'b1;
    pre_addr = UREC_PROBE_LOAD;
    pre_data = 64'h1234_5678_9ABC_DEF0;
    @(negedge clk);
    pre_we   = 1'b1;
    pre_addr = UREC_PROBE_STORE;
    pre_data = 64'h0;
    @(negedge clk);
    pre_we   = 1'b0;
    $display("filled urecov OLD/NEW and the unmapped-page sentinel");
  endtask

  // The vector-translation integration kernel's inputs. Back-door writes happen before
  // reset is released, so no dirty D$ line can hide them from the page walker or a
  // vector load.
  task automatic xlate_poke_word(input logic [63:0] addr, input logic [63:0] data);
    @(negedge clk);
    pre_we   = 1'b1;
    pre_addr = addr;
    pre_data = data;
  endtask

  task automatic fill_xlate_inputs();
    // The shared VA's two physical pages carry different markers in every element.
    for (int unsigned e = 0; e < 16; e++) begin
      xlate_poke_word(XL_PA_A + 64'(e) * 64'd8, 64'hAAAA_0000_0000_0000 + 64'(e));
      xlate_poke_word(XL_PA_B + 64'(e) * 64'd8, 64'hBBBB_0000_0000_0000 + 64'(e));
    end
    // The supervisor-page store target must stay untouched after its cause-15 trap.
    xlate_poke_word(XL_SSTORE, 64'h1122_3344_5566_7788);
    // Cross-page source: elements 0..7 in the first page's last 64 bytes, elements
    // 8..15 at the non-contiguous second physical page's first 64 bytes.
    for (int unsigned e = 0; e < 8; e++)
      xlate_poke_word(XL_CROSS_L + 64'hFC0 + 64'(e) * 64'd8,
                      64'hC000_0000_0000_0000 + 64'(e));
    for (int unsigned e = 8; e < 16; e++)
      xlate_poke_word(XL_CROSS_R_PA + 64'(e - 8) * 64'd8,
                      64'hC000_0000_0000_0000 + 64'(e));
    // Destination pages carry sentinels around the two beat positions that may change.
    xlate_poke_word(XL_STORE_L_PA,           64'hEEEE_EEEE_EEEE_EEEE);
    xlate_poke_word(XL_STORE_L_PA + 64'hFB8, 64'hEEEE_EEEE_EEEE_EEEE);
    xlate_poke_word(XL_STORE_R_PA + 64'h100, 64'hEEEE_EEEE_EEEE_EEEE);
    // Masked load: source of the compare lives in a mapped page; the selected page
    // holds the eight values the masked read must fill, and the output page gets them.
    for (int unsigned e = 0; e < 16; e++)
      xlate_poke_word(XL_MASK_SRC + 64'(e) * 64'd8, 64'(e));
    for (int unsigned e = 0; e < 8; e++)
      xlate_poke_word(XL_MASK_L + 64'hFC0 + 64'(e) * 64'd8,
                      64'hD000_0000_0000_0000 + 64'(e));
    xlate_poke_word(XL_MASK_OUT + 64'h100, 64'hEEEE_EEEE_EEEE_EEEE);
    // Remap test: OLD page and NEW page have different values in every element.
    for (int unsigned e = 0; e < 4; e++) begin
      xlate_poke_word(XL_PA_OLD + 64'(e) * 64'd8, 64'h0A00 + 64'(e));
      xlate_poke_word(XL_PA_NEW + 64'(e) * 64'd8, 64'h0B00 + 64'(e));
    end
    // Device source: 256 elements across four lanes for the translated prestart store.
    for (int unsigned e = 0; e < 256; e++)
      xlate_poke_word(XL_DEV_SRC + 64'(e) * 64'd8, 64'h1000 + 64'(e));
    @(negedge clk);
    pre_we = 1'b0;
    $display("filled xlate ASID/cross/mask/remap/device inputs");
  endtask

  // ---------------------------------------------------------------------------------------------
  // What a line coalescer would buy on this index, computed from the index and nothing else
  //
  // The gather spends one 64-byte read beat per element, so 256 elements cost 256 beats whatever the
  // element width is, and an 8-byte element uses an eighth of what it pays for. A coalescer that
  // merged the elements sharing a line would pay one beat a line; this counts the lines. It is a
  // bound on the best case, not a prediction: two elements of the same line can only share a beat if
  // they are in the same strip and the unit can wait for the later of the two.
  // ---------------------------------------------------------------------------------------------
  task automatic report_gather_lines();
    int unsigned per_line[int unsigned];
    int unsigned strip_line[int unsigned];
    int unsigned hist[9];
    int unsigned strips, ln, k, maxk;
    longint      bytes_useful, bytes_now, bytes_coal;
    strips = SN_ELEM / SVL;
    for (int unsigned h = 0; h < 9; h++) hist[h] = 0;
    for (int unsigned e = 0; e < SN_ELEM; e++) begin
      ln = int'((SA_ADDR + 64'(gather_index(e)) * 64'd8) >> 6);
      if (per_line.exists(ln)) per_line[ln] = per_line[ln] + 1;
      else                    per_line[ln] = 1;
    end
    foreach (per_line[ln]) begin
      k = per_line[ln];
      hist[(k > 8) ? 0 : k] = hist[(k > 8) ? 0 : k] + 1;
    end
    maxk = 0;
    for (int unsigned e = 0; e < SN_ELEM; e++) begin
      ln = int'((SA_ADDR + 64'(gather_index(e)) * 64'd8) >> 6);
      if (per_line[ln] > maxk) maxk = per_line[ln];
    end
    $display("gather: %0d elements touch %0d distinct 64-byte lines of A, at most %0d elements each",
             SN_ELEM, per_line.num(), maxk);
    $display("gather: elements per line: 1:%0d 2:%0d 3:%0d 4:%0d 5:%0d 6:%0d 7:%0d 8:%0d 9+:%0d",
             hist[1], hist[2], hist[3], hist[4], hist[5], hist[6], hist[7], hist[8], hist[0]);
    // Per strip, because that is the unit of scheduling: a coalescer cannot merge across strips.
    for (int unsigned s = 0; s < strips; s++) begin
      strip_line.delete();
      for (int unsigned e = s * SVL; e < (s + 1) * SVL; e++) begin
        ln = int'((SA_ADDR + 64'(gather_index(e)) * 64'd8) >> 6);
        strip_line[ln] = 1;
      end
      $display("gather: strip %0d: %0d elements over %0d lines: %0d beats coalesced, %0d today",
               s, SVL, strip_line.num(), strip_line.num() + SVL / 4, SVL + SVL / 4);
    end
    bytes_useful = longint'(SN_ELEM) * 8;
    bytes_now    = longint'(SN_ELEM + SN_ELEM / 4) * 64;
    bytes_coal   = longint'(per_line.num()) * 64 + longint'(SN_ELEM / 4) * 64;
    $display("gather: useful %0d bytes of %0d transferred (%0d.%02d%%), coalesced %0d",
             bytes_useful, bytes_now, (bytes_useful * 100) / bytes_now,
             ((bytes_useful * 10000) / bytes_now) % 100, bytes_coal);
  endtask

  // A[j] = j, B[i] = 1.0, idx[i] = 8 * gather_index(i). Three arrays instead of two, and the offsets
  // are the only input a unit-stride unit cannot produce.
  task automatic fill_gather_inputs();
    for (int unsigned e = 0; e < SN_ELEM; e++) begin
      @(negedge clk);
      pre_we   = 1'b1;
      pre_addr = SA_ADDR + 64'(e) * 64'd8;
      pre_data = $realtobits(real'(e));
    end
    for (int unsigned e = 0; e < SN_ELEM; e++) begin
      @(negedge clk);
      pre_we   = 1'b1;
      pre_addr = SB_ADDR + 64'(e) * 64'd8;
      pre_data = $realtobits(1.0);
    end
    for (int unsigned e = 0; e < SN_ELEM; e++) begin
      @(negedge clk);
      pre_we   = 1'b1;
      pre_addr = SI_ADDR + 64'(e) * 64'd8;
      pre_data = 64'(gather_index(e)) * 64'd8;   // byte offset, which is what an indexed load means
    end
    @(negedge clk);
    pre_we = 1'b0;
    $display("filled A[j] = j, B[i] = 1.0 and idx[i] = (7i) mod %0d for %0d elements", SN_ELEM,
             SN_ELEM);
  endtask

  // Run the loop kernel and check it. Separate from the smoke path because the two ask different
  // questions: smoke has a single result address to poll and eight elements to compare, while the
  // loop has no completion signal other than its own trap and 1024 elements to compare, and the
  // failures worth printing are a count, a first index and which strips went wrong.
  // The OS-visible vector state acceptance kernel: the program checks mstatus.VS /
  // sstatus.VS traps and transitions in software, while the testbench verifies the
  // vector outputs that prove the preciser traps/changes did not touch vector state
  // and that the save/restore + nonzero-vstart paths produced the expected arrays.
  task automatic run_vs_kernel();
    int unsigned i, bad;
    logic [63:0] exp;
    for (i = 0; i < max_cycles; i++) begin
      @(negedge clk);
      if (same_pc_count > 50) break;
    end
    chk("the vs kernel reached its trap loop", same_pc_count > 50);
    for (i = 0; i < 1000000; i++) begin
      @(negedge clk);
      if (vec_empty && (vec_count == 5'd0)) break;
    end
    chk("the vector queue drained after the vs kernel", vec_empty && (vec_count == 5'd0));
    peek_addr = VSV_ADDR;
    #1;
    chk("the vs kernel completed all architectural state checks", peek_data == VS_PASS);
    bad = 0;
    for (int unsigned e = 0; e < 8; e++) begin
      exp = 64'h300 + 64'(2 * e);
      peek_addr = VS_OUT + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
      peek_addr = VS_OUT2 + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
      peek_addr = VS_OUTP + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
      peek_addr = VS_OUT3 + 64'(e) * 64'd8;
      #1;
      exp = (e < 4) ? (64'h5000 + 64'(e)) : (64'h300 + 64'(2 * e));
      if (peek_data !== exp) bad++;
    end
    chk("the vs kernel stored the expected gather/add, restore, VS-off and vstart arrays",
        bad == 0);
    peek_addr = FAIL_ADDR;
    #1;
    chk("the vs kernel reported no failure code", peek_data == 64'd0);
  endtask

  // User-mode vector context switch: two U-mode tasks yield through ecall; the M-mode handler
  // saves and restores scalar and vector state, including vl, and each task checks its own
  // running output.  The arrays prove that the restored vector values and the restored vl
  // (8 for task A, 4 for task B, leaving B's words 4..7 untouched) are what the tasks resumed with.
  task automatic run_ctx_kernel();
    int unsigned i, bad;
    logic [63:0] exp;
    for (i = 0; i < max_cycles; i++) begin
      @(negedge clk);
      if (same_pc_count > 50) break;
    end
    chk("the ctx kernel reached its trap loop", same_pc_count > 50);
    for (i = 0; i < max_cycles; i++) begin
      @(negedge clk);
      if (vec_empty && (vec_count == 5'd0)) break;
    end
    chk("the vector queue drained after the ctx kernel", vec_empty && (vec_count == 5'd0));
    peek_addr = CTX_STAT;
    #1;
    chk("the ctx kernel completed both tasks and the context switches", peek_data == VS_PASS);
    bad = 0;
    for (int unsigned e = 0; e < 8; e++) begin
      exp = 64'd16 * (64'h10 + 64'(e));
      peek_addr = CTX_OUTA1 + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
      exp = 64'd16 * (64'h100 + 64'(e));
      peek_addr = CTX_OUTA2 + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
      if (e < 4) begin
        exp = 64'd24 * (64'h100 + 64'(e));
        peek_addr = CTX_OUTB1 + 64'(e) * 64'd8;
        #1;
        if (peek_data !== exp) bad++;
        exp = 64'd24 * (64'h10 + 64'(e));
        peek_addr = CTX_OUTB2 + 64'(e) * 64'd8;
        #1;
        if (peek_data !== exp) bad++;
      end else begin
        peek_addr = CTX_OUTB1 + 64'(e) * 64'd8;
        #1;
        if (peek_data !== 64'd0) bad++;
        peek_addr = CTX_OUTB2 + 64'(e) * 64'd8;
        #1;
        if (peek_data !== 64'd0) bad++;
      end
    end
    chk("the ctx kernel stored the expected task A and task B arrays (vl restored)", bad == 0);
    peek_addr = FAIL_ADDR;
    #1;
    chk("the ctx kernel reported no failure code", peek_data == 64'd0);
  endtask

  // Precise vector-fault trap, nonzero-vstart re-execution and ordering against
  // scalar exceptions: the program records the four traps in its log, and the
  // testbench verifies the log order, the fault metadata and the final v1 array
  // (prestart elements 0..127 old, body 128..255 from the new base).
  task automatic run_trap_kernel();
    int unsigned i, bad;
    logic [63:0] exp;
    for (i = 0; i < max_cycles; i++) begin
      @(negedge clk);
      if (same_pc_count > 50) break;
    end
    chk("the trap kernel reached its trap loop", same_pc_count > 50);
    for (i = 0; i < 1000000; i++) begin
      @(negedge clk);
      if (vec_empty && (vec_count == 5'd0)) break;
    end
    chk("the vector queue drained after the trap kernel", vec_empty && (vec_count == 5'd0));
    peek_addr = TRAP_TSTAT;
    #1;
    chk("the trap kernel completed its self-checks", peek_data == TRAP_PASS);
    peek_addr = FAIL_ADDR;
    #1;
    chk("the trap kernel reported no failure code", peek_data == 64'd0);
    chk("the trap kernel took two precise vector faults", faults_seen == 2);
    peek_addr = TRAP_TLOG;
    #1;
    chk("trap log entry 0 is cause 5 (vector load access fault)", peek_data == 64'd5);
    peek_addr = TRAP_TLOG + 64'd24;
    #1;
    chk("trap log entry 0 recorded vstart = 128", peek_data == 64'd128);
    peek_addr = TRAP_TLOG + 64'd32;
    #1;
    chk("trap log entry 1 is cause 2 (younger scalar illegal)", peek_data == 64'd2);
    peek_addr = TRAP_TLOG + 64'd64;
    #1;
    chk("trap log entry 2 is cause 2 (older scalar illegal)", peek_data == 64'd2);
    peek_addr = TRAP_TLOG + 64'd96;
    #1;
    chk("trap log entry 3 is cause 5 (second vector load fault)", peek_data == 64'd5);
    peek_addr = TRAP_TLOG + 64'd104;
    #1;
    chk("trap log entry 3 fault PC is in the program text",
        (peek_data >= PROG_BASE) && (peek_data < (PROG_BASE + 64'h1000)));
    peek_addr = TRAP_TLOG + 64'd112;
    #1;
    chk("trap log entry 3 tval is the out-of-range beat address",
        peek_data == 64'h0000_0000_8100_0000);
    peek_addr = TRAP_TLOG + 64'd120;
    #1;
    chk("trap log entry 3 recorded vstart = 128", peek_data == 64'd128);
    bad = 0;
    for (int unsigned e = 0; e < 256; e++) begin
      exp = (e < 128) ? (64'h1000 + 64'(e)) : (64'h2000 + 64'(e - 128));
      peek_addr = TRAP_OUT + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) begin
        if (bad == 0)
          $display("  trap OUT[%0d] = %016h, expected %016h", e, peek_data, exp);
        bad++;
      end
    end
    chk("the re-executed vector load preserved prestart and loaded the new body", bad == 0);
  endtask

  // Linux-shaped recovery: U-mode scalar load and store page faults are delegated to
  // an S-mode handler that writes the leaf PTE, flushes the D$ and issues sfence.vma
  // before returning to the same PC; a U-mode vector load page fault at vstart=128 is
  // recovered by the same handler changing the base. The bench checks the three-entry
  // trap log, both new PTEs, the probe store, the merged vector array and U-mode status.
  task automatic run_urecov_kernel();
    int unsigned i, bad;
    logic [63:0] exp;
    for (i = 0; i < max_cycles; i++) begin
      @(negedge clk);
      if (same_pc_count > 50) break;
    end
    chk("the urecov kernel reached its trap loop", same_pc_count > 50);
    for (i = 0; i < 4000000; i++) begin
      @(negedge clk);
      if (vec_empty && (vec_count == 5'd0)) break;
    end
    chk("the vector queue drained after the urecov kernel", vec_empty && (vec_count == 5'd0));
    peek_addr = UREC_STAT;
    #1;
    chk("the urecov kernel completed", peek_data == UREC_PASS);
    peek_addr = FAIL_ADDR;
    #1;
    chk("the urecov kernel reported no failure code", peek_data == 64'd0);

    // Trap log: three entries and no fourth.
    peek_addr = UREC_TLOG;
    #1;
    chk("urecov trap 0 is cause 13 (load page fault)", peek_data == 64'd13);
    peek_addr = UREC_TLOG + 64'd8;
    #1;
    chk("urecov trap 0 mepc is in the U-mode text page",
        (peek_data >= 64'h0000_0000_8000_0000) && (peek_data < 64'h0000_0000_8000_1000));
    peek_addr = UREC_TLOG + 64'd16;
    #1;
    chk("urecov trap 0 tval is the unmapped load address",
        peek_data == UREC_PROBE_LOAD);
    peek_addr = UREC_TLOG + 64'd24;
    #1;
    chk("urecov trap 0 recorded vstart = 0", peek_data == 64'd0);

    peek_addr = UREC_TLOG + 64'd32;
    #1;
    chk("urecov trap 1 is cause 15 (store page fault)", peek_data == 64'd15);
    peek_addr = UREC_TLOG + 64'd40;
    #1;
    chk("urecov trap 1 mepc is in the U-mode text page",
        (peek_data >= 64'h0000_0000_8000_0000) && (peek_data < 64'h0000_0000_8000_1000));
    peek_addr = UREC_TLOG + 64'd48;
    #1;
    chk("urecov trap 1 tval is the unmapped store address",
        peek_data == UREC_PROBE_STORE);
    peek_addr = UREC_TLOG + 64'd56;
    #1;
    chk("urecov trap 1 recorded vstart = 0", peek_data == 64'd0);

    peek_addr = UREC_TLOG + 64'd64;
    #1;
    chk("urecov trap 2 is cause 13 (vector load page fault)", peek_data == 64'd13);
    peek_addr = UREC_TLOG + 64'd72;
    #1;
    chk("urecov trap 2 mepc is in the U-mode text page",
        (peek_data >= 64'h0000_0000_8000_0000) && (peek_data < 64'h0000_0000_8000_1000));
    peek_addr = UREC_TLOG + 64'd80;
    #1;
    chk("urecov trap 2 tval is the first element of the unmapped page",
        peek_data == 64'h0000_0000_8100_0000);
    peek_addr = UREC_TLOG + 64'd88;
    #1;
    chk("urecov trap 2 recorded vstart = 128", peek_data == 64'd128);
    peek_addr = UREC_TLOG + 64'd96;
    #1;
    chk("urecov logged exactly three traps (fourth entry is zero)", peek_data == 64'd0);

    // Both demand-mapped PTEs exist now, with PPN equal to the faulting page and U=1.
    peek_addr = UREC_PT_L0 + 64'd32;   // VPN0 = 4
    #1;
    chk("urecov mapped page 4 with a U-mode RWXAD leaf",
        peek_data == ((64'h80004 << 10) | 64'hD7));
    peek_addr = UREC_PT_L0 + 64'd48;   // VPN0 = 6
    #1;
    chk("urecov mapped page 6 with a U-mode RWAD leaf",
        peek_data == ((64'h80006 << 10) | 64'hD7));

    // The retried scalar store landed in the freshly mapped page.
    peek_addr = UREC_PROBE_STORE;
    #1;
    chk("urecov probe store completed after the page fault retry",
        peek_data == 64'h55AA_55AA_55AA_55AA);

    // Testbench's sentinel in page 4 is intact (the probe load read it).
    peek_addr = UREC_PROBE_LOAD;
    #1;
    chk("urecov probe load page still holds the sentinel",
        peek_data == 64'h1234_5678_9ABC_DEF0);

    // The vector array: prestart elements 0..127 stay OLD, resumed 128..255 are NEW.
    bad = 0;
    for (int unsigned e = 0; e < 256; e++) begin
      exp = (e < 128) ? (64'h1000 + 64'(e)) : (64'h2000 + 64'(e - 128));
      peek_addr = UREC_OUT + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) begin
        if (bad == 0)
          $display("  urecov OUT[%0d] = %016h, expected %016h", e, peek_data, exp);
        bad++;
      end
    end
    chk("the recovered vector load preserved prestart and loaded the new body", bad == 0);
  endtask

  // Vector-translation integration: checks every first-phase row at SoC level. The
  // program's own controls are the trap log, the two ASID outputs, the non-contiguous
  // page targets, the masked output, the remap outputs and the device counters.
  task automatic run_xlate_kernel();
    int unsigned i, bad;
    logic [63:0] exp;
    for (i = 0; i < max_cycles; i++) begin
      @(negedge clk);
      if (same_pc_count > 50) break;
    end
    chk("the xlate kernel reached its trap loop", same_pc_count > 50);
    for (i = 0; i < 4000000; i++) begin
      @(negedge clk);
      if (vec_empty && (vec_count == 5'd0)) break;
    end
    chk("the vector queue drained after the xlate kernel", vec_empty && (vec_count == 5'd0));

    peek_addr = XL_STAT;
    #1;
    chk("the xlate kernel completed", peek_data == XL_PASS);
    peek_addr = FAIL_ADDR;
    #1;
    chk("the xlate kernel reported no unexpected trap", peek_data == 64'd0);

    // Exactly the two U-mode supervisor-page faults were logged.
    peek_addr = XL_LOG;
    #1;
    chk("xlate trap 0 is cause 13 (U load from a supervisor page)", peek_data == 64'd13);
    peek_addr = XL_LOG + 64'd8;
    #1;
    chk("xlate trap 0 epc is inside the U-mode text page",
        (peek_data >= 64'h0000_0000_8000_0000) && (peek_data < 64'h0000_0000_8000_1000));
    peek_addr = XL_LOG + 64'd16;
    #1;
    chk("xlate trap 0 tval is the supervisor-page load address", peek_data == XL_SLOAD);
    peek_addr = XL_LOG + 64'd24;
    #1;
    chk("xlate trap 0 recorded vstart = 0", peek_data == 64'd0);

    peek_addr = XL_LOG + 64'd32;
    #1;
    chk("xlate trap 1 is cause 15 (U store to a supervisor page)", peek_data == 64'd15);
    peek_addr = XL_LOG + 64'd40;
    #1;
    chk("xlate trap 1 epc is inside the U-mode text page",
        (peek_data >= 64'h0000_0000_8000_0000) && (peek_data < 64'h0000_0000_8000_1000));
    peek_addr = XL_LOG + 64'd48;
    #1;
    chk("xlate trap 1 tval is the supervisor-page store address", peek_data == XL_SSTORE);
    peek_addr = XL_LOG + 64'd56;
    #1;
    chk("xlate trap 1 recorded vstart = 0", peek_data == 64'd0);

    peek_addr = XL_LOG + 64'd64;
    #1;
    chk("xlate logged exactly two traps (masked-off tail and cross-page loads did not fault)",
        peek_data == 64'd0);

    // The supervisor-page store target was not written.
    peek_addr = XL_SSTORE;
    #1;
    chk("the U-mode faulting store left the supervisor page untouched",
        peek_data == 64'h1122_3344_5566_7788);

    // Same VA / different ASID: A, B, then A again. The last load proves the TLB did
    // not return the ASID-2 entry cached under the same virtual address.
    bad = 0;
    for (int unsigned e = 0; e < 16; e++) begin
      exp = 64'hAAAA_0000_0000_0000 + 64'(e);
      peek_addr = XL_OUT_A1 + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
      peek_addr = XL_OUT_A3 + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
      exp = 64'hBBBB_0000_0000_0000 + 64'(e);
      peek_addr = XL_OUT_A2 + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
    end
    chk("same VA with ASID 1/2/1 reads A/B/A from different physical pages", bad == 0);

    // Cross-page vector load/store: both destination physical pages hold the values,
    // and the untouched sentinels prove the pages were not spuriously addressed.
    bad = 0;
    for (int unsigned e = 0; e < 8; e++) begin
      exp = 64'hC000_0000_0000_0000 + 64'(e);
      peek_addr = XL_STORE_L_PA + 64'hFC0 + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
    end
    for (int unsigned e = 8; e < 16; e++) begin
      exp = 64'hC000_0000_0000_0000 + 64'(e);
      peek_addr = XL_STORE_R_PA + 64'(e - 8) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
    end
    chk("cross-page vector load/store translated both pages to their non-contiguous PAs", bad == 0);
    peek_addr = XL_STORE_L_PA;
    #1;
    chk("cross-page store left the first destination page head untouched",
        peek_data == 64'hEEEE_EEEE_EEEE_EEEE);
    peek_addr = XL_STORE_L_PA + 64'hFB8;
    #1;
    chk("cross-page store left the first destination page pre-beat sentinel untouched",
        peek_data == 64'hEEEE_EEEE_EEEE_EEEE);
    peek_addr = XL_STORE_R_PA + 64'h100;
    #1;
    chk("cross-page store left the second destination page tail sentinel untouched",
        peek_data == 64'hEEEE_EEEE_EEEE_EEEE);

    // Masked load over an unmapped second page: elements 0..7 are loaded, 8..15 are
    // the agnostic fill and no translation exception was taken.
    bad = 0;
    for (int unsigned e = 0; e < 16; e++) begin
      if (e < 8) exp = 64'hD000_0000_0000_0000 + 64'(e);
      else       exp = 64'hFFFF_FFFF_FFFF_FFFF;
      peek_addr = XL_MASK_OUT + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
    end
    chk("masked-off elements into the unmapped page completed without fault", bad == 0);

    // sfence.vma invalidation: vector and scalar paths both read OLD before and NEW after.
    bad = 0;
    for (int unsigned e = 0; e < 4; e++) begin
      exp = 64'h0A00 + 64'(e);
      peek_addr = XL_OUT_RM1 + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
      exp = 64'h0B00 + 64'(e);
      peek_addr = XL_OUT_RM2 + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) bad++;
    end
    chk("the vector loads read OLD before the leaf rewrite and NEW after sfence.vma", bad == 0);
    peek_addr = XL_OUT_RM1 + 64'h100;
    #1;
    exp = 64'h0A00;
    chk("the scalar load cached OLD before the leaf rewrite", peek_data == exp);
    peek_addr = XL_OUT_RM2 + 64'h100;
    #1;
    exp = 64'h0B00;
    chk("the scalar load read NEW after the handler's sfence.vma", peek_data == exp);

    // Translated non-idempotent device store of 256 elements with prestart = 8: one
    // 512-bit beat (elements 0..7 of lane 0) is wholly below vstart and is trimmed;
    // the four lane bursts serialize on the device's B responses.
    chk("the translated device store trimmed the prestart beat: 31 beats in 4 lane bursts",
        (dev_wr_beats == 32'd31) && (dev_wr_bursts == 32'd4));
    chk("the HBLSU classified all four device bursts by their translated physical address",
        xl_nonidem_aw == 4);
    chk("the non-idempotent outstanding latch asserted during the device store",
        xl_nonidem_out_cyc > 0);
    chk("no non-idempotent address phase was accepted while a previous B was pending",
        (xl_nonidem_aw_pend_bad == 0) && (xl_nonidem_aw_while_out == 0));
  endtask

  // Interrupt/fault ordering, speculative VIQ kill on trap, and older-vector
  // survival across a mispredicted redirect: the program logs five traps and
  // stores three result arrays; the bench checks the log ordering/mepc pairing,
  // tval/vstart values, and all output arrays including the untouched wrong path.
  task automatic run_irq_kernel();
    int unsigned i, bad;
    logic [63:0] exp;
    logic [63:0] pc_irq1, pc_irq2;
    for (i = 0; i < max_cycles; i++) begin
      @(negedge clk);
      if (same_pc_count > 50) break;
    end
    chk("the irq kernel reached its trap loop", same_pc_count > 50);
    for (i = 0; i < 1000000; i++) begin
      @(negedge clk);
      if (vec_empty && (vec_count == 5'd0)) break;
    end
    chk("the vector queue drained after the irq kernel", vec_empty && (vec_count == 5'd0));
    peek_addr = IRQ_TSTAT;
    #1;
    chk("the irq kernel completed its self-checks", peek_data == IRQ_PASS);
    peek_addr = FAIL_ADDR;
    #1;
    chk("the irq kernel reported no failure code", peek_data == 64'd0);
    chk("the irq kernel took two precise vector faults", faults_seen == 2);
    chk("the irq kernel took two external interrupts", irq_traps_seen == 2);
    chk("the irq kernel exercised a mispredicted redirect", irq_mispredicts != 0);
    chk("a completed vector entry was ready at a trap edge", irq_trap_retire_ready != 0);
    chk("no speculative vector entry retired on a trap edge", irq_trap_retired == 0);

    peek_addr = IRQ_TLOG;
    #1;
    chk("trap 0 is the pending external interrupt (before the load)",
        peek_data == IRQ_MEI);
    peek_addr = IRQ_TLOG + 64'd8;
    #1;
    pc_irq1 = peek_data;
    chk("trap 0 mepc is in the program text",
        (pc_irq1 >= PROG_BASE) && (pc_irq1 < (PROG_BASE + 64'h1000)));
    peek_addr = IRQ_TLOG + 64'd16;
    #1;
    chk("trap 0 (interrupt) has tval = 0", peek_data == 64'd0);
    peek_addr = IRQ_TLOG + 64'd24;
    #1;
    chk("trap 0 (interrupt) recorded vstart = 0", peek_data == 64'd0);

    peek_addr = IRQ_TLOG + 64'd32;
    #1;
    chk("trap 1 is cause 5 (vector load access fault after the interrupt)",
        peek_data == 64'd5);
    peek_addr = IRQ_TLOG + 64'd40;
    #1;
    chk("trap 1 faults on the same vector load PC as trap 0", peek_data == pc_irq1);
    peek_addr = IRQ_TLOG + 64'd48;
    #1;
    chk("trap 1 tval is the out-of-range beat address",
        peek_data == 64'h8100_0000);
    peek_addr = IRQ_TLOG + 64'd56;
    #1;
    chk("trap 1 recorded vstart = 128", peek_data == 64'd128);

    peek_addr = IRQ_TLOG + 64'd64;
    #1;
    chk("trap 2 is cause 5 (faulting load already in the VIQ wins first)",
        peek_data == 64'd5);
    peek_addr = IRQ_TLOG + 64'd72;
    #1;
    pc_irq2 = peek_data;
    chk("trap 2 mepc is in the program text",
        (pc_irq2 >= PROG_BASE) && (pc_irq2 < (PROG_BASE + 64'h1000)));
    peek_addr = IRQ_TLOG + 64'd80;
    #1;
    chk("trap 2 tval is the out-of-range beat address",
        peek_data == 64'h8100_0000);
    peek_addr = IRQ_TLOG + 64'd88;
    #1;
    chk("trap 2 recorded vstart = 128", peek_data == 64'd128);

    peek_addr = IRQ_TLOG + 64'd96;
    #1;
    chk("trap 3 is the pending interrupt after the vector fault",
        peek_data == IRQ_MEI);
    peek_addr = IRQ_TLOG + 64'd104;
    #1;
    chk("trap 3 interrupts the same retry PC as trap 2", peek_data == pc_irq2);
    peek_addr = IRQ_TLOG + 64'd112;
    #1;
    chk("trap 3 (interrupt) has tval = 0", peek_data == 64'd0);
    peek_addr = IRQ_TLOG + 64'd120;
    #1;
    chk("trap 3 preserved vstart = 128 across the interrupt",
        peek_data == 64'd128);

    peek_addr = IRQ_TLOG + 64'd128;
    #1;
    chk("trap 4 is cause 2 (illegal scalar after the older vector op)",
        peek_data == 64'd2);
    peek_addr = IRQ_TLOG + 64'd136;
    #1;
    chk("trap 4 mepc is in the program text",
        (peek_data >= PROG_BASE) && (peek_data < (PROG_BASE + 64'h1000)));
    peek_addr = IRQ_TLOG + 64'd144;
    #1;
    chk("trap 4 has tval = 0", peek_data == 64'd0);
    peek_addr = IRQ_TLOG + 64'd152;
    #1;
    chk("trap 4 recorded vstart = 0", peek_data == 64'd0);

    bad = 0;
    for (int unsigned e = 0; e < 256; e++) begin
      exp = (e < 128) ? (64'h1000 + 64'(e)) : (64'h2000 + 64'(e - 128));
      peek_addr = IRQ_OUT1 + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) begin
        if (bad == 0)
          $display("  irq OUT1[%0d] = %016h, expected %016h", e, peek_data, exp);
        bad++;
      end
    end
    chk("section 1 load preserved prestart and loaded the new body", bad == 0);

    bad = 0;
    for (int unsigned e = 0; e < 256; e++) begin
      exp = (e < 128) ? (64'h1000 + 64'(e)) : (64'h2000 + 64'(e - 128));
      peek_addr = IRQ_OUT2 + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) begin
        if (bad == 0)
          $display("  irq OUT2[%0d] = %016h, expected %016h", e, peek_data, exp);
        bad++;
      end
    end
    chk("section 2 load preserved prestart and loaded the new body", bad == 0);

    bad = 0;
    for (int unsigned e = 0; e < 256; e++) begin
      exp = 64'h1000 + 64'(e);
      peek_addr = IRQ_OUT3 + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) begin
        if (bad == 0)
          $display("  irq OUT3[%0d] = %016h, expected %016h", e, peek_data, exp);
        bad++;
      end
    end
    chk("section 4 older vector load survived the mispredicted redirect", bad == 0);

    bad = 0;
    for (int unsigned e = 0; e < 256; e++) begin
      peek_addr = IRQ_WRONG + 64'(e) * 64'd8;
      #1;
      if (peek_data !== 64'd0) bad++;
    end
    chk("section 4 wrong-path vector store never wrote memory", bad == 0);

    bad = 0;
    for (int unsigned e = 0; e < 256; e++) begin
      exp = 64'h1000 + 64'(e);
      peek_addr = IRQ_SCRATCH + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) begin
        if (bad == 0)
          $display("  irq SCRATCH[%0d] = %016h, expected %016h (killed v5 sentinel)",
                   e, peek_data, exp);
        bad++;
      end
    end
    chk("section 3 speculative vector add did not commit its destination map", bad == 0);
  endtask

  // Scalar-fault / younger-vector ordering kernel: the older scalar load's
  // page fault resolves after the younger vadd/vse have completed in the
  // sequencer.  A correct machine has not published either one (v9 still holds
  // the 0x1000+i sentinel and ST_ORDER is untouched), and the bench prints the
  // retire/W-beat cycles so the failing run can show the window was exercised.
  task automatic run_order_kernel();
    int unsigned i, bad;
    logic [63:0] exp;
    for (i = 0; i < max_cycles; i++) begin
      @(negedge clk);
      if (same_pc_count > 50) break;
    end
    chk("the order kernel reached its trap loop", same_pc_count > 50);
    for (i = 0; i < 1000000; i++) begin
      @(negedge clk);
      if (vec_empty && (vec_count == 5'd0)) break;
    end
    chk("the vector queue drained after the order kernel", vec_empty && (vec_count == 5'd0));
    peek_addr = ORDER_TSTAT;
    #1;
    chk("the order kernel completed its self-checks", peek_data == ORDER_PASS);
    peek_addr = FAIL_ADDR;
    #1;
    chk("the order kernel reported no failure code", peek_data == 64'd0);
    $display("order: trap_cycle=%0d vadd_retired_before_trap=%0d vst_retired_before_trap=%0d wbeats_before_trap=%0d first_vadd_cycle=%0d first_wbeat_cycle=%0d",
             order_trap_cycle, order_vadd_retired, order_vst_retired, order_wbeats,
             order_first_vadd_cycle, order_first_wbeat_cycle);
    chk("order: no younger vector instruction had retired before the scalar fault resolved",
        (order_vadd_retired == 0) && (order_vst_retired == 0));
    chk("order: no vector store beat reached the bus before the scalar fault resolved",
        order_wbeats == 0);
    peek_addr = ORDER_TLOG;
    #1;
    chk("order: trap 0 is cause 13 (load page fault on the older scalar load)",
        peek_data == 64'd13);
    peek_addr = ORDER_TLOG + 64'd8;
    #1;
    chk("order: trap 0 mepc is in the program text",
        (peek_data >= PROG_BASE) && (peek_data < (PROG_BASE + 64'h1000)));
    peek_addr = ORDER_TLOG + 64'd16;
    #1;
    chk("order: trap 0 stval is the unmapped scalar load address", peek_data == ORDER_BAD);

    bad = 0;
    for (int unsigned e = 0; e < 8; e++) begin
      exp = 64'h1000 + 64'(e);
      peek_addr = ORDER_WIT + 64'(e) * 64'd8;
      #1;
      if (peek_data !== exp) begin
        if (bad == 0)
          $display("  order WIT[%0d] = %016h, expected %016h (vadd must not have moved v9)",
                   e, peek_data, exp);
        bad++;
      end
    end
    chk("order: architectural v9 still holds the pre-vadd sentinel after the trap",
        bad == 0);

    bad = 0;
    for (int unsigned e = 0; e < 8; e++) begin
      peek_addr = ORDER_ST + 64'(e) * 64'd8;
      #1;
      if (peek_data !== 64'd0) begin
        if (bad == 0)
          $display("  order ST[%0d] = %016h, expected 0 (younger store must not write memory)",
                   e, peek_data);
        bad++;
      end
    end
    chk("order: the younger vector store never wrote memory before the trap", bad == 0);
  endtask

  task automatic run_stream_kernel(input bit dual, input bit gather);
    int unsigned   bad, first_bad;
    logic [63:0]   exp;
    logic [255:0]  bad_strips;
    bad        = 0;
    first_bad  = 0;
    bad_strips = '0;

    for (int unsigned i = 0; i < max_cycles; i++) begin
      @(negedge clk);
      if (same_pc_count > 50) break;
    end
    chk("the loop kernel reached its trap", same_pc_count > 50);
    // The scalar core stops before the vector unit does: the last strips are still in the queue,
    // and a store that has not been granted has not written memory. Draining is part of the check,
    // not a delay - a queue that never empties is the failure.
    for (int unsigned i = 0; i < 4000000; i++) begin
      @(negedge clk);
      if (vec_empty && (vec_count == 5'd0)) break;
    end
    chk("the vector queue drained after the last strip", vec_empty && (vec_count == 5'd0));

    for (int unsigned e = 0; e < SN_ELEM; e++) begin
      peek_addr = SC_ADDR + 64'(e) * 64'd8;
      #1;
      // The gather kernel's expectation is a *different* element of A for each output, and the index
      // is not monotonic: idx = (7 e) mod N. With A[j] = j and B[i] = 1.0 that is idx + 1.0, exact in
      // binary64 for every element here.
      // The chain kernel accumulates K = 8 dependent adds of B onto A, so with A[i] = i and
      // B[i] = 2i the result is (1 + 2K) i = 17 i.
      exp = gather ? $realtobits(real'(gather_index(e)) + 1.0) :
            (chain_kernel ? $realtobits(17.0 * real'(e)) : $realtobits(3.0 * real'(e)));
      if (peek_data !== exp) begin
        if (bad == 0) first_bad = e;
        bad_strips[(e / SVL) % 256] = 1'b1;
        bad++;
        if (bad <= 4)
          $display("  C[%0d] = %016h, expected %016h (%s)", e, peek_data, exp,
                   gather ? "A[idx] + B" : "A + B");
      end
    end
    chk($sformatf("all %0d elements of C are %s (%0d wrong, first at %0d, %0d strips affected)",
                  SN_ELEM, gather ? "A[idx] + B" : "A + B", bad, first_bad,
                  $countones(bad_strips)), bad == 0);

    // The second output stream, when the kernel has one. D = A - B = i - 2i = -i, exact in binary64
    // for every element here, and distinct per element for the same reason C is.
    if (dual) begin
      bad = 0;
      first_bad = 0;
      bad_strips = '0;
      for (int unsigned e = 0; e < SN_ELEM; e++) begin
        peek_addr = SD_ADDR + 64'(e) * 64'd8;
        #1;
        // i - 2i, not -1.0 * i: 0 - 0 is +0 in round-to-nearest, and -1.0 * 0 is -0.
        exp = $realtobits(real'(e) - 2.0 * real'(e));
        if (peek_data !== exp) begin
          if (bad == 0) first_bad = e;
          bad_strips[e / SVL] = 1'b1;
          bad++;
          if (bad <= 4)
            $display("  D[%0d] = %016h, expected %016h (A - B)", e, peek_data, exp);
        end
      end
      chk($sformatf("all %0d elements of D are A - B (%0d wrong, first at %0d, %0d strips affected)",
                    SN_ELEM, bad, first_bad, $countones(bad_strips)), bad == 0);
    end

    // A short dump of the boundaries as well as the interior: the first strip and the last are
    // where a strip-mine gets its pointer arithmetic wrong, and the interior is where a
    // mis-indexed lane shows up.
    for (int unsigned k = 0; k < 4; k++) begin
      for (int unsigned e = 0; e < 2; e++) begin
        peek_addr = SC_ADDR + (64'(k) * 64'(SN_ELEM / 4) + 64'(e)) * 64'd8;
        #1;
        $display("  C[%0d] = %016h", k * (SN_ELEM / 4) + e, peek_data);
      end
    end
  endtask

  task automatic chk_empty_free_list();
    int unsigned want;
    want = 32'(sxrv_pkg::VRF_PHYS_SIM - sxrv_pkg::ARCH_VREGS);
    checks++;
    if (vec_free_pr !== 8'(want)) begin
      errors++;
      $display("  FAIL free_pr is %0d, expected %0d after the queue drained", vec_free_pr, want);
    end
  endtask

  // An image: 64-bit words, one per line, written through the memory's back door. Trailing zero
  // words are trimmed (a file ends where its last non-zero word is), but zero words *inside* the
  // image are written like any other: a data image with a gap is the normal case, not an error.
  task automatic preload(input string path, input logic [63:0] base);
    logic [63:0] image [0:8191];
    int unsigned last;
    for (int unsigned i = 0; i < 8192; i++) image[i] = '0;
    $readmemh(path, image);
    last = 0;
    for (int unsigned i = 0; i < 8192; i++) if (image[i] != 64'h0) last = i;
    // 8192 words is 64 KiB: far more than the images here, and a program that does not fit is a
    // mistake worth catching at load time rather than as a mysterious truncation.
    chk($sformatf("%s is not empty", path), last > 0 || image[0] != 64'h0);
    for (int unsigned i = 0; i <= last; i++) begin
      @(negedge clk);
      pre_we   = 1'b1;
      pre_addr = base + 64'(i) * 64'd8;
      pre_data = image[i];
    end
    @(negedge clk);
    pre_we = 1'b0;
    $display("preloaded %0d words (%0d bytes) at %016h from %s", last + 1, (last + 1) * 8, base, path);
  endtask

  // ---------------------------------------------------------------------------
  // Run
  // ---------------------------------------------------------------------------
  initial begin
    checks = 0;
    errors = 0;
    pre_we = 1'b0;
    pre_addr = '0;
    pre_data = '0;
    peek_addr = '0;
    vec_flush = 1'b0;

    if (!$value$plusargs("prog=%s", prog_hex)) prog_hex = "verif/toolchain/golden/soc_smoke.hex";
    if (!$value$plusargs("kernel=%s", kernel_name)) kernel_name = "smoke";
    irq_scen1_en = (kernel_name == "irq");
    // The data image belongs to the smoke program. The loop kernel's inputs are computed and
    // written by this testbench instead, so that the input and the expectation cannot drift apart
    // in a committed file - and so that a kernel run does not quietly preload somebody else's
    // bytes into the array it is about to fill.
    if (!$value$plusargs("data=%s", data_hex))
      data_hex = (kernel_name == "smoke") ? "verif/toolchain/golden/soc_smoke_data.hex" : "";
    void'($value$plusargs("max_cycles=%d", max_cycles));
    trace_en = $test$plusargs("trace");
    ctrace_fd = 0;
    if ($test$plusargs("ctrace")) begin
      ctrace_fd = $fopen("build/ctrace.log", "w");
      if (ctrace_fd == 0) begin
        errors++;
        $display("  FAIL could not open build/ctrace.log");
      end
    end
    SA_ADDR = 64'h0000_0000_8000_2000;
    SB_ADDR = 64'h0000_0000_8000_4000;
    SC_ADDR = 64'h0000_0000_8000_6000;
    SD_ADDR = 64'h0000_0000_8000_A000;
    SI_ADDR = 64'h0000_0000_8000_8000;
    SN_ELEM = 1024;
    SVL     = 256;
    void'($value$plusargs("abase=%h", SA_ADDR));
    void'($value$plusargs("bbase=%h", SB_ADDR));
    void'($value$plusargs("cbase=%h", SC_ADDR));
    void'($value$plusargs("dBase=%h", SD_ADDR));
    void'($value$plusargs("n=%d", SN_ELEM));
    mem_lat = 16'd0;
    mem_osd = 5'd1;
    mem_bslots = 4'd1;
    void'($value$plusargs("lat=%d", mem_lat));
    void'($value$plusargs("osd=%d", mem_osd));
    void'($value$plusargs("bslots=%d", mem_bslots));
    if (mem_osd == 5'd0) mem_osd = 5'd1;
    if (mem_lat != 16'd0 || mem_osd != 5'd1 || mem_bslots != 4'd1)
      $display("memory model: latency=%0d cycles, read depth=%0d, write responses=%0d per port",
               mem_lat, mem_osd, mem_bslots);
    disptrace_en = $test$plusargs("disptrace");
    ld_trace_en = $test$plusargs("ldtrace");
    sttrace_en  = $test$plusargs("sttrace");
    if ((kernel_name != "smoke") && (kernel_name != "stream") && (kernel_name != "dual") &&
        (kernel_name != "pipe") && (kernel_name != "len") && (kernel_name != "gather") &&
        (kernel_name != "chain") && (kernel_name != "indep") &&
        (kernel_name != "indep16") && (kernel_name != "smode") &&
        (kernel_name != "vs") && (kernel_name != "ctx") && (kernel_name != "trap") &&
        (kernel_name != "irq") && (kernel_name != "order") &&
        (kernel_name != "ulen") && (kernel_name != "urecov") &&
        (kernel_name != "xlate")) begin
      errors++;
      $display("  FAIL unknown kernel '%s' (smoke, stream, dual, pipe, len, ulen, gather, chain, indep, smode, vs, ctx, trap, irq, order, urecov, xlate)",
               kernel_name);
    end

    // Reset, preload, then release. Both images go in while the core is held in reset, so that no
    // fetch can race them and see a half-written program.
    rst_n = 1'b0;
    repeat (8) @(negedge clk);
    preload(prog_hex, PROG_BASE);
    if (data_hex.len() != 0) preload(data_hex, DATA_ADDR);
    if ((kernel_name == "stream") || (kernel_name == "dual") || (kernel_name == "pipe") ||
        (kernel_name == "len") || (kernel_name == "ulen") || (kernel_name == "chain") ||
        (kernel_name == "indep") || (kernel_name == "indep16") || (kernel_name == "smode"))
      fill_stream_inputs();
    if (kernel_name == "urecov")
      fill_urecov_inputs();
    if (kernel_name == "xlate")
      fill_xlate_inputs();
    if (kernel_name == "gather") begin
      fill_gather_inputs();
      report_gather_lines();
    end
    repeat (4) @(negedge clk);
    rst_n = 1'b1;

    if (kernel_name == "gather") begin
      run_stream_kernel(1'b0, 1'b1);
    end else if (kernel_name == "vs") begin
      run_vs_kernel();
    end else if (kernel_name == "ctx") begin
      run_ctx_kernel();
    end else if (kernel_name == "trap") begin
      run_trap_kernel();
    end else if (kernel_name == "urecov") begin
      run_urecov_kernel();
    end else if (kernel_name == "xlate") begin
      run_xlate_kernel();
    end else if (kernel_name == "irq") begin
      run_irq_kernel();
    end else if (kernel_name == "order") begin
      run_order_kernel();
    end else if (kernel_name == "chain") begin
      // The dependent chain: K in-order adds that each read the register the previous one writes.
      chain_kernel = 1'b1;
      run_stream_kernel(1'b0, 1'b0);
    end else if (kernel_name == "smode") begin
      // Supervisor mode with Sv39 and a page table that maps the code and the flag page but not the
      // array pages. The program takes a load page fault on A and a store page fault on C through
      // the scalar core, then a vector load page fault on unmapped page 3 through the shared
      // translation fabric, then maps the array pages and runs the vector loop through translated
      // addresses. The array comparison below witnesses the mapped loop, and SSTAT records all
      // three faults so a machine that ignores either translation path fails the control.
      run_stream_kernel(1'b0, 1'b0);
      peek_addr = SSTAT_ADDR;
      #1;
      $display("smode: page faults as recorded by the program = %016h (expected %016h)",
               peek_data, SSTAT_EXPECT);
      chk("the scalar and vector controls faulted: 3 traps, causes 13, 15, 13",
          peek_data == SSTAT_EXPECT);
    end else if ((kernel_name == "stream") || (kernel_name == "len") ||
                 (kernel_name == "ulen") || (kernel_name == "indep") ||
                 (kernel_name == "indep16")) begin
      // The loop kernel announces itself by reaching its own trap: there is no single result
      // element to poll, and polling one would race the analogue of eleven strips.
      run_stream_kernel(1'b0, 1'b0);
    end else if (kernel_name == "dual") begin
      // The same shape with a second output stream: C = A + B and D = A - B. What it adds is the
      // one thing soc_stream cannot show - a ready compute and a ready store in the same cycle,
      // which is the overlap the second dispatch port exists for.
      run_stream_kernel(1'b1, 1'b0);
    end else if (kernel_name == "pipe") begin
      // The same arithmetic as `stream` with the schedule the second dispatch port is for: the
      // store of a strip is issued after the next strip's loads, so that when it becomes the oldest
      // entry and dispatches, the next strip's computation is already eligible on the other port.
      // The result array is the same C = A + B, so the same checks apply; what changes is the
      // overlap, and that is what the dispatch counters report (report 15 section 15.55).
      run_stream_kernel(1'b0, 1'b0);
      // No check on the pairing. It does not fire on this kernel, section 15.55 shows from the
      // dispatch trace why it cannot with one memory context and one vector ALU, and a check that
      // asserts the absence of a feature is one that has to be deleted the day the feature arrives.
      $display("");
      $display("pipe: paired dispatches=%0d, accepts=%0d, dispatches=%0d (see section 15.55)",
               dual_seen, vec_perf_accept, disp_events);
    end else begin

    // Wait for the vector result array. The counter, not the clock, bounds the run: a Verilator
    // model with a stalled pipeline has no "wall clock" to time out against.
    for (int unsigned i = 0; i < max_cycles; i++) begin
      peek_addr = C_ADDR;
      @(negedge clk);
      if (peek_data == 64'd3) break;
    end

    // Then let the program reach its own trap (the trailing `j .`) and the queue drain. A
    // program that is still committing instructions is not finished, and checking the array
    // before it stops would race the last store.
    for (int unsigned i = 0; i < 4000; i++) begin
      @(negedge clk);
      if (same_pc_count > 50) break;
    end

    // A dump of the two result regions before the checks, so that a failure names the bytes
    // instead of only the expectation.
    for (int unsigned e = 0; e < 8; e++) begin
      peek_addr = C_ADDR + 64'(e) * 64'd8;
      #1;
      $display("  memory C [%0d] = %016h", e, peek_data);
    end
    for (int unsigned e = 0; e < 8; e++) begin
      peek_addr = C2_ADDR + 64'(e) * 64'd8;
      #1;
      $display("  memory C2[%0d] = %016h", e, peek_data);
    end

    // The architectural result: eight elements of 1 + 2 = 3, then eight of 1 + 2 + 2 = 5.
    for (int unsigned e = 0; e < 8; e++) begin
      peek_addr = C_ADDR + 64'(e) * 64'd8;
      #1;
      chk($sformatf("C[%0d] = 3 as stored by vse64", e), peek_data == 64'd3);
      peek_addr = C2_ADDR + 64'(e) * 64'd8;
      #1;
      chk($sformatf("C2[%0d] = 5 as stored by vse64", e), peek_data == 64'd5);
    end

    end   // kernel == smoke

    // The queue is empty and the program stopped: two independent statements that the vector
    // side finished rather than that the testbench gave up.
    chk("the vector queue is empty", vec_empty && (vec_count == 5'd0));
    // Every physical register a writing operation took must be back, because nothing is in flight
    // and nothing faulted. This is the check that a rename leak fails: the array checks above are
    // all about data and a leaked register moves no data. It failed at the previous commit with
    // two registers missing after six vector operations, and the cause was in the sequencer, not
    // in the units - the allocation request was "issue_valid and the queue has room" rather than
    // the accept, and the shim's hold cycle is exactly a cycle where the first is true and the
    // second is not.
    chk_empty_free_list();

`ifdef SXRV_CVXIF
    // The authority (overlay/patches/0005). Both invariants hold in every cycle of every image,
    // so they are checked unconditionally; the third check is the image's own expectation.
    chk("authority: data_priv is MPRV ? MPP : priv in every cycle", auth_priv_bad == 0);
    chk("authority: translation never on for an M-mode access", auth_mmode_translate == 0);
    if (kernel_name == "smode") begin
      // The image writes satp and drops to S-mode, so translation has to come on for its data
      // accesses and the sfence.vma it issues has to reach the port. Before patch 0005 neither
      // signal existed outside the core; if this fails the export is wired to the wrong net.
      chk("authority: the smode image turns data translation on", auth_translate_cycles > 0);
      chk("authority: the smode image reaches S-mode", auth_priv_log != "");
      chk("authority: the smode image's sfence.vma reaches the port", auth_sfence_pulses > 0);
    end
    if (kernel_name == "ulen") begin
      // The long stream image mrets to U-mode with satp Bare, so it must show the M->U
      // transition and never turn translation on.
      chk("authority: the ulen image reaches U-mode", auth_priv_log == "U");
      chk("authority: the ulen image never translates", auth_translate_cycles == 0);
    end
    if (kernel_name == "urecov") begin
      // M->U, then U->S/S->U three times (two delegated scalar page faults and one
      // vector page fault), with translation live in U and S and sfence.vma issued by
      // the handler on every demand PTE.
      chk("authority: the urecov image turns translation on", auth_translate_cycles > 0);
      chk("authority: the urecov image reaches U-mode and S-mode",
          auth_priv_log == "USUSUSU");
      chk("authority: the urecov handler issues sfence.vma", auth_sfence_pulses > 0);
    end
    if (kernel_name == "xlate") begin
      // M setup enters U; four U-to-M traps (two commands and two supervisor-page
      // faults) and a final remap command return to U each time.
      chk("authority: the xlate image turns translation on", auth_translate_cycles > 0);
      chk("authority: the xlate image alternates U and M for traps",
          auth_priv_log == "UMUMUMUMUMU");
      chk("authority: the xlate setup and handler issue sfence.vma", auth_sfence_pulses >= 2);
      chk("authority: the xlate image ends on the first page-table root",
          auth_satp_ppn == 44'h80070);
    end
    if ((kernel_name == "stream") || (kernel_name == "dual") || (kernel_name == "pipe") ||
        (kernel_name == "gather") || (kernel_name == "smoke")) begin
      // These run in M-mode with satp.Bare, so translation must stay off for the whole run and
      // the effective data privilege must stay M: that is what makes "the vector path ignored
      // translation" a defect rather than a design choice, at least for this image.
      chk("authority: an M-mode Bare image never translates", auth_translate_cycles == 0);
      chk("authority: an M-mode Bare image keeps data_priv = M", auth_priv_events == 0);
    end
    $display("authority: priv=%s translate_cycles=%0d sfence=%0d satp_ppn=%09h mprv=%0b",
             (auth_priv_log == "") ? "-" : auth_priv_log, auth_translate_cycles,
             auth_sfence_pulses, auth_satp_ppn, auth_mprv);
    if (auth_priv_bad != 0)
      $display("  FAIL authority: data_priv disagreed with MPRV/MPP in %0d cycles", auth_priv_bad);
`endif
    // The program's own trap is a one-instruction loop, so "it is done" is "the same PC has
    // retired fifty times in a row", not "nothing retired for a while" - the loop commits.
    chk("the program reached its trap loop", same_pc_count > 50);

    // The software's own verdict, if the write-back cache lets it through. It is not required:
    // the array above is the evidence, and this is the courtesy.
    peek_addr = DONE_ADDR;
    #1;
    if (peek_data != DONE_MAGIC)
      $display("note: the done flag is still in the data cache (expected with a write-back D$)");
    peek_addr = FAIL_ADDR;
    #1;
    if (peek_data != 64'h0) begin
      errors++;
      $display("  FAIL the program reported a failure code %016h", peek_data);
    end

    $display("");
    $display("kernel=%s cycles=%0d accepts=%0d dispatches=%0d dual=%0d faults=%0d",
             kernel_name, cycles, vec_perf_accept, disp_events, dual_seen, faults_seen);
    $display("viq_count=%0d free_pr=%0d empty=%0d vector_elems=%0d stall=%0d",
             vec_count, vec_free_pr, vec_empty, vec_perf_elem, vec_perf_stall);
    $display("commits=%0d last_pc=%016h invalid_acks=%0d", retire_count, last_retire_pc,
             commit_invalid_acks);
    begin
      int unsigned lost, refused;
      lost = 0;
      refused = 0;
      for (int unsigned l = 0; l < LANES; l++) begin
        lost    += lane_chain_lost[l];
        refused += lane_chain_refused[l];
      end
      // "lost" is the reads a per-granule bitmap would have allowed and the frontier refused; it can
      // only be non-zero above a hole, i.e. behind a masked fill or a tail copy.
      $display("chain: frontier_refused=%0d of which_already_written=%0d holsu_out=%0d", refused,
               lost, `SXRV_HOLSU_OUT);
    end
    if ((kernel_name == "stream") || (kernel_name == "len") || (kernel_name == "ulen"))
      $display("len: n=%0d cycles=%0d elements_per_cycle=%0d.%03d", SN_ELEM, cycles,
               cycles != 0 ? (sxrv_pkg::LANES * 0 + SN_ELEM) / cycles : 0,
               cycles != 0 ? ((SN_ELEM * 1000) / cycles) % 1000 : 0);
    $display("hblsu: busy=%0d load_occ=%0d store_occ=%0d store_hold=%0d",
             unit_busy_cyc, ld_occ_cyc, st_occ_cyc, st_hold_cyc);
    $display("hblsu: r_beat_cyc=%0d r_stall_cyc=%0d ld_idle_cyc=%0d ar_credit_cyc=%0d",
             r_beat_cyc, r_stall_cyc, ld_idle_cyc, ar_credit_cyc);
    $display("kernel: scalar=%0d dependent=%0d denied=%0d progress=%0d (sum %0d of %0d)",
             nv_scalar, nv_dependent, nv_denied, nv_progress,
             nv_scalar + nv_dependent + nv_denied + nv_progress, cycles);
    for (int unsigned b = 0; b < 2; b++) begin
      int unsigned ord[BK_SLOTS];
      int unsigned tot, shown;
      tot = 0;
      for (int unsigned s = 0; s < bk_n[b]; s++) begin
        ord[s] = s;
        tot = tot + bk_cyc[b][s];
      end
      for (int unsigned i = 0; i < bk_n[b]; i++) begin
        int unsigned best;
        best = i;
        for (int unsigned j = i + 1; j < bk_n[b]; j++)
          if (bk_cyc[b][ord[j]] > bk_cyc[b][ord[best]]) best = j;
        if (best != i) begin
          int unsigned t;
          t = ord[i]; ord[i] = ord[best]; ord[best] = t;
        end
      end
      $display("bucket: %0s spans %0d cycles over %0d pcs (lost %0d)",
               (b == 0) ? "dependent" : "denied   ", tot, bk_n[b], bk_lost);
      shown = 0;
      for (int unsigned i = 0; i < bk_n[b] && shown < 6; i++) begin
        if (bk_cyc[b][ord[i]] != 0) begin
          $display("bucket:   %0s head pc=%016h cycles=%0d",
                   (b == 0) ? "dependent" : "denied   ", bk_pc[b][ord[i]], bk_cyc[b][ord[i]]);
          shown = shown + 1;
        end
      end
    end
    for (int unsigned l = 0; l < LANES; l++) begin
      int unsigned busy_cyc;
      busy_cyc = lane_retire[l] + lane_stall[l] + lane_wait[l] + lane_fpfull[l] + lane_idle[l];
      $display("lane%0d: busy=%0d retire=%0d stall=%0d wait=%0d fpfull=%0d idle=%0d front=%0d bank=%0d drain=%0d",
               l, busy_cyc, lane_retire[l], lane_stall[l], lane_wait[l], lane_fpfull[l],
               lane_idle[l], lane_front[l], lane_bank[l], lane_drn[l]);
    end
    $display("hblsu: ready-load waits=%0d (behind a store %0d, behind a load %0d)",
             ld_wait_st_cyc + ld_wait_ld_cyc, ld_wait_st_cyc, ld_wait_ld_cyc);
    $display("scalar: idle=%0d of %0d window cycles, share=%0d.%02d%% (window closed at %0d)",
             sc_empty_cyc, sc_total_cyc,
             (sc_total_cyc != 0) ? (sc_empty_cyc * 100) / sc_total_cyc : 0,
             (sc_total_cyc != 0) ? ((sc_empty_cyc * 10000) / sc_total_cyc) % 100 : 0,
             sc_end_cyc);
    $display("scalar: prologue=%0d cyc / %0d idle; body=%0d cyc / %0d idle; body share %0d.%02d%%",
             sc_pro_cyc, sc_pro_idle, sc_total_cyc - sc_pro_cyc, sc_empty_cyc - sc_pro_idle,
             (sc_total_cyc != sc_pro_cyc) ?
               ((sc_empty_cyc - sc_pro_idle) * 100) / (sc_total_cyc - sc_pro_cyc) : 0,
             (sc_total_cyc != sc_pro_cyc) ?
               (((sc_empty_cyc - sc_pro_idle) * 10000) / (sc_total_cyc - sc_pro_cyc)) % 100 : 0);
    $display("scalar: retired=%0d in the window, %0d.%02d idle cycles per scalar instruction",
             sc_retire_q,
             (sc_retire_q != 0) ? (sc_empty_cyc / sc_retire_q) : 0,
             (sc_retire_q != 0) ? ((sc_empty_cyc * 100) / sc_retire_q) % 100 : 0);
    if (st_strip != 0)
      $display("scalar: strip %0d (the epilogue) ended at %0d: %0d cycles, %0d scalar, %0d idle",
               st_strip, cycles, cycles - st_mark_cyc, sc_retire_q - st_mark_ret,
               sc_empty_cyc - st_mark_idle);
    // The prologue and body histograms, sorted by charged cycles, worst first. `cycles` on a row is
    // the time the machine spent between the previous retirement and this one, so the column sums to
    // the phase's length minus whatever happened after the last retirement in the window.
    for (int unsigned ph = 0; ph < 2; ph++) begin
      int unsigned ord[PCH_SLOTS];
      int unsigned tot_ret, tot_gap, shown;
      tot_ret = 0;
      tot_gap = 0;
      for (int unsigned s = 0; s < pch_used; s++) begin
        ord[s] = s;
        tot_ret = tot_ret + pch_ret[ph][s];
        tot_gap = tot_gap + pch_gap[ph][s];
      end
      for (int unsigned i = 0; i < pch_used; i++) begin
        int unsigned best;
        best = i;
        for (int unsigned j = i + 1; j < pch_used; j++)
          if (pch_gap[ph][ord[j]] > pch_gap[ph][ord[best]]) best = j;
        if (best != i) begin
          int unsigned t;
          t = ord[i]; ord[i] = ord[best]; ord[best] = t;
        end
      end
      $display("pc: %0s retires=%0d cycles=%0d over %0d distinct pcs (lost %0d)",
               (ph == 0) ? "prologue" : "body    ", tot_ret, tot_gap, pch_used, pch_lost);
      shown = 0;
      for (int unsigned i = 0; i < pch_used && shown < 20; i++) begin
        if (pch_ret[ph][ord[i]] != 0) begin
          $display("pc:   pc=%016h retires=%0d cycles=%0d mean=%0d.%02d",
                   pch_pc[ord[i]], pch_ret[ph][ord[i]], pch_gap[ph][ord[i]],
                   pch_gap[ph][ord[i]] / pch_ret[ph][ord[i]],
                   ((pch_gap[ph][ord[i]] * 100) / pch_ret[ph][ord[i]]) % 100);
          shown = shown + 1;
        end
      end
    end
    $display("head: ops=%0d total=%0d per=%0d.%02d (no_req %0d, wait_rd %0d, ready %0d, max %0d)",
             i_vec.i_vfu.gen_lane[0].i_lane.sim_h_ops, i_vec.i_vfu.gen_lane[0].i_lane.sim_h_tot,
             (i_vec.i_vfu.gen_lane[0].i_lane.sim_h_ops != 0) ?
               i_vec.i_vfu.gen_lane[0].i_lane.sim_h_tot / i_vec.i_vfu.gen_lane[0].i_lane.sim_h_ops : 0,
             (i_vec.i_vfu.gen_lane[0].i_lane.sim_h_ops != 0) ?
               ((i_vec.i_vfu.gen_lane[0].i_lane.sim_h_tot * 100) /
                i_vec.i_vfu.gen_lane[0].i_lane.sim_h_ops) % 100 : 0,
             i_vec.i_vfu.gen_lane[0].i_lane.sim_h_noreq, i_vec.i_vfu.gen_lane[0].i_lane.sim_h_wait,
             i_vec.i_vfu.gen_lane[0].i_lane.sim_h_ready, i_vec.i_vfu.gen_lane[0].i_lane.sim_h_max);
    $display("walk: go=%0d wait_rd=%0d blocked=%0d noreq=%0d stray=%0d of %0d cycles",
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_go, i_vec.i_vfu.gen_lane[0].i_lane.sim_i_wait,
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_blocked, i_vec.i_vfu.gen_lane[0].i_lane.sim_i_noreq,
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_stray, i_vec.i_vfu.sim_walk_cyc);
    $display("noreq: nocoll=%0d partial_opv=%0d acc_gated=%0d other=%0d",
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_nr_nocoll,
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_nr_opv,
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_nr_acc,
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_nr_part);
    $display("nocoll: fp_queue=%0d hold=%0d other=%0d",
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_nc_fpq,
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_nc_hold,
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_nc_other);
    $display("tail: results owed at the last element=%0d (deepest %0d)",
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_tail_sum,
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_tail_max);
    $display("queue_wait: deny=%0d late=%0d",
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_nc_deny,
             i_vec.i_vfu.gen_lane[0].i_lane.sim_i_nc_late);
    $display("vfu: ops=%0d walk=%0d drain=%0d (%.02f / %.02f cycles an operation)",
             i_vec.i_vfu.sim_ops, i_vec.i_vfu.sim_walk_cyc, i_vec.i_vfu.sim_drain_cyc,
             (i_vec.i_vfu.sim_ops != 0) ? real'(i_vec.i_vfu.sim_walk_cyc) / real'(i_vec.i_vfu.sim_ops) : 0.0,
             (i_vec.i_vfu.sim_ops != 0) ? real'(i_vec.i_vfu.sim_drain_cyc) / real'(i_vec.i_vfu.sim_ops) : 0.0);
    $display("satp: Sv39 %0d cycles from %0d (satp=%016h), vector ar bursts issued under it %0d",
             pr_satp_cyc, pr_satp_first, pr_satp_val, pr_satp_beat);
    $display("flush: dcache %0d cycles [%0d..%0d] ack=%0d, core port during it ar=%0d aw=%0d w=%0d",
             pr_dcflush_cyc, pr_dcflush_first, pr_dcflush_last, pr_dcack_first, pr_dc_ar, pr_dc_aw,
             pr_dc_w);
    $display("port0: prologue bursts=%0d beats=%0d blocked=%0d | body bursts=%0d beats=%0d blocked=%0d",
             p0_ar_pro, p0_beat_pro, p0_blk_pro, p0_ar_bod, p0_beat_bod, p0_blk_bod);
    for (int unsigned s = 0; s < p0_tab_n; s++)
      $display("port0: prologue burst %0d at %0d addr=%016h len=%0d",
               s, p0_tab_cyc[s], p0_tab_addr[s], p0_tab_len[s]);
    $display("fetch: prologue issues=%0d inflight=%0d itlb=%0d rewind=%0d",
             fch_iss_pro, fch_inf_pro, fch_tlb_pro, fch_rw_pro);
    $display("fetch: body issues=%0d inflight=%0d itlb=%0d rewind=%0d",
             fch_iss_bod, fch_inf_bod, fch_tlb_bod, fch_rw_bod);
    $display("fetch: areq cycles=%0d, first areq at %0d for pc=%016h, vaddr changes=%0d",
             fch_areq_cyc, fch_areq_first, fch_first_vaddr, fch_pc_changes);
    $display("fetch: icache flush cycles=%0d, first miss request at %0d, first subsystem req at %0d",
             pr_flush_cyc, pr_miss_first, pr_sub_first);
    $display("fetch: translation offered at %0d (%0d cycles), answered at %0d, %0d cycles offered-unanswered",
             pr_areq_pipe_first, pr_areq_pipe_cyc, pr_arsp_pipe_first, pr_stuck_cyc);
    $display("fetch: icache req_ready first at %0d, %0d cycles with a request and no ready",
             pr_cache_ready_first, pr_cache_busy_cyc);
    $display("fetch: CVA6 icache_flush high %0d cycle(s); adapter flush_fsm busy %0d; flush-refused %0d [%0d..%0d]",
             pr_chflush_cyc, pr_ffsm_cyc, pr_ffwd_cyc, pr_ffwd_first, pr_ffwd_last);
    // Where the cycles went. Latency is per completed operation of that class, and "blocked" is the
    // number of cycles in which a ready operation of that class was presented to a unit that could
    // not take it - the number that says whether a unit is the critical resource or merely busy.
    for (int unsigned c = 0; c < 4; c++) begin
      if (cls_disp[c] != 0)
        $display("class=%-6s ops=%0d completed=%0d latency_total=%0d mean=%0d.%02d blocked=%0d",
                 (c == CLS_MEM_LD) ? "load" : (c == CLS_MEM_ST) ? "store" :
                 (c == CLS_COMP)   ? "compute" : "other",
                 cls_disp[c], cls_done[c], cls_cyc[c],
                 (cls_done[c] != 0) ? cls_cyc[c] / cls_done[c] : 0,
                 (cls_done[c] != 0) ? ((cls_cyc[c] * 100) / cls_done[c]) % 100 : 0,
                 cls_wait[c]);
    end
    $display("port: r_beats=%0d w_beats=%0d fill_cycles=%0d drain_cycles=%0d ratio=%0d.%02d",
             port_r_beats, port_w_beats, port_fill_cycles, port_drain_cycles,
             (port_r_beats != 0) ? port_fill_cycles / port_r_beats : 0,
             (port_r_beats != 0) ? ((port_fill_cycles * 100) / port_r_beats) % 100 : 0);
    // The load's occupancy, charged to exactly one bucket per cycle. `ld_ops` is the number of loads
    // the sum is over, and `beats` and `words` are how much work each bucket bought.
    $display("load: ops=%0d occ=%0d beats=%0d fill_words=%0d per_op=%0d.%02d",
             ld_ops, ld_occ_cyc, ld_beats_seen, ld_fill_words,
             (ld_ops != 0) ? ld_occ_cyc / ld_ops : 0,
             (ld_ops != 0) ? ((ld_occ_cyc * 100) / ld_ops) % 100 : 0);
    $display("load: head=%0d beat=%0d fill=%0d addr=%0d copy=%0d denied=%0d wait=%0d quiet=%0d",
             ld_phase[LDP_HEAD], ld_phase[LDP_BEAT], ld_phase[LDP_FILL], ld_phase[LDP_ADDR],
             ld_phase[LDP_COPY], ld_phase[LDP_DENY], ld_phase[LDP_WAIT], ld_phase[LDP_QUIET]);
    $display("store: ops=%0d occ=%0d drain_words=%0d per_op=%0d.%02d",
             st_ops, st_occ_cyc, st_drain_words,
             (st_ops != 0) ? st_occ_cyc / st_ops : 0,
             (st_ops != 0) ? ((st_occ_cyc * 100) / st_ops) % 100 : 0);
    if (sttrace_en) begin
      for (int unsigned k = 0; k < STTR_STORES; k++) begin
        automatic string line = "";
        automatic int unsigned len = 0;
        for (int unsigned c = 0; c < STTR_CYC; c++) begin
          if (c >= STTR_CYC) break;
          line = {line, sttr_letter(sttr_code[k][c])};
        end
        for (int unsigned c = 0; c < STTR_CYC; c++)
          if (|sttr_code[k][c]) len = c + 1;
        $display("sttrace %0d (%0d cycles): %s", k, len, line);
      end
    end
    $display("store: aw=%0d beat=%0d drain=%0d bres=%0d starve=%0d wstall=%0d quiet=%0d",
             st_phase[STP_AW], st_phase[STP_WBEAT], st_phase[STP_DRAIN], st_phase[STP_BRES],
             st_phase[STP_STARVE], st_phase[STP_WSTALL], st_phase[STP_QUIET]);
    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_soc: %0d error(s)", errors);
    $display("PASS tb_sxrv_soc");
    $finish;
  end

  // A guard so that a run which dies before the poll loop still says something useful.
  initial begin
    #(1ms);
    $display("TIMEOUT after %0t: cycles=%0d pc-state unavailable", $time, cycles);
    $fatal(1, "tb_sxrv_soc: simulation timeout");
  end

endmodule
