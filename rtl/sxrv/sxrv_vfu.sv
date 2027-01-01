// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Vector function unit: the lane array behind one dispatch port.
//
// The sequencer knows one unit called VFU. This module turns that single dispatch into
// N_LANES lane starts, waits for the slowest lane, and completes the VIQ slot exactly once.
// It is also where an operation the Phase 1 lanes cannot execute becomes a precise fault
// instead of a hang: OP_VREC, OP_VSCAN, OP_VEXPAND and OP_VBREV all decode to FU_VFU with a
// non-ALU op, and Phase 1 answers them with done.fault = 1. That keeps the unimplemented
// half of the custom map honest - a program that uses it stops with a fault and a tval, and
// no software-visible state is corrupted.
//
// Element partition: block interleaving, lane L owns elements [L*ELEMS, (L+1)*ELEMS). With
// VL = N_LANES * ELEMS every lane executes a full slice. With a shorter VL the trailing
// lanes compute nothing, which is why `elems` is clamped per lane.
//
// Two counts per lane, and every lane starts on a supported operation. Since the Phase 2 lane
// merges the tail (vta = 0), a lane whose whole slice is past vl still has work to do: it copies
// vd's old mapping into the newly renamed register. With vta = 1 a lane whose slice is past vl
// computes and writes nothing, but it still takes the start/done handshake so the per-lane
// readiness table sees the producer's lifetime and marks the destination whole when the operation
// completes. Leaving such a lane unstarted makes its slice's readiness stale - a later consumer
// of the complete register (the VMRB bridge's fixed half-tile drain is one) would wait forever for
// a producer that never started in that lane. The lane with a zero walk simply completes in one
// cycle without touching the VRF.
//
// `elems` is how many elements the lane computes; `walk = vta ? elems : cap_elems` is how many
// the lane writes for the tail policy.

`ifndef SXRV_VFU_SV
`define SXRV_VFU_SV

module sxrv_vfu #(
    parameter int unsigned N_LANES = sxrv_pkg::SIM_LANES,
    parameter int unsigned REGS    = sxrv_pkg::VRF_REGS,
    parameter int unsigned ELEMS   = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned EBITS   = sxrv_pkg::ELEN_BITS,
    parameter sxrv_sfu_pkg::sfu_impl_e SFU_MODE = sxrv_sfu_pkg::SFU_IMPL_PWL
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    input  logic                    flush_i,
    // The committed map's image: forwarded to every lane's readiness table, which needs it to know
    // which registers still hold architectural contents in the kill cycle.
    input  logic [sxrv_pkg::VRF_PHYS_SIM-1:0] arch_bm_i,
    // ------------------------------------------------------------ dispatch (FU_VFU)
    input  logic                    disp_valid_i,
    output logic                    disp_ready_o,
    input  sxrv_pkg::disp_req_t     disp_req_i,
    // A load or gather was dispatched to a memory unit, which owns this register now. Broadcast to
    // the lanes because the readiness table of every lane has to stop reporting the register as
    // whole - the fill that will make it readable again arrives later, element by element.
    input  logic                    fill_start_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] fill_start_pr_i,
    // Completion of a memory-produced register: see sxrv_groupscore's fill_finish_i.
    input  logic                    fill_finish_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] fill_finish_pr_i,
    input  logic [2:0]              frm_i,          // rounding mode from the scalar CSR side band
    input  logic [1:0]              vxrm_i,         // fixed-point rounding mode side band
    output logic                    done_valid_o,
    output sxrv_pkg::done_t         done_o,
    // A narrowing operation is active in the cross-lane engine (shared SFU port);
    // the backend uses this to serialise it with FU_SFU operations.
    output logic                    narrow_busy_o,
    // A widening operation is active in the cross-lane widening engine (same shared ports).
    output logic                    widen_busy_o,
    // A reduction/permutation operation is active in the cross-lane perm engine.
    output logic                    perm_busy_o,
    // ------------------------------------------------------------ SFU lane sideband
    // The SFU controller drives one distributed operation across the same lanes;
    // its state is separate from the VFU operation slot so the two can overlap in
    // the PWL option.  In MICRO mode the backend serialises them at dispatch.
    input  logic                         sfu_start_i,
    input  sxrv_sfu_pkg::sfu_op_e        sfu_op_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] sfu_pr_src2_i,
    input  sxrv_pkg::pr_group_t          sfu_src_g_i,
    input  logic [2:0]                   sfu_pass_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] sfu_pr_dst_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] sfu_pr_acc_i,
    input  logic [N_LANES-1:0][$clog2(2*ELEMS+1)-1:0] sfu_elems_i,
    input  logic                         sfu_vta_i,
    input  logic                         sfu_vma_i,
    input  logic [N_LANES-1:0][$clog2(2*ELEMS+1)-1:0] sfu_vstart_i,
    input  logic [N_LANES-1:0][2*ELEMS-1:0] sfu_mask_i,
    input  logic [32*N_LANES*ELEMS-1:0]  sfu_mask_bits_i,
    input  logic                         sfu_mask_en_i,
    input  logic [15:0]                  sfu_vstart_g_i,
    input  logic [63:0]                  sfu_vl_i,
    input  logic                         sfu_altfmt_i,
    input  logic [31:0]                  sfu_scalar_i,
    output logic [N_LANES-1:0]           sfu_lane_busy_o,
    output logic [N_LANES-1:0]           sfu_lane_done_o,
    output logic [N_LANES-1:0][4:0]      sfu_lane_flags_o,
    output logic [4:0]                   cvt_flags_o,
    // ------------------------------------------------------------ loader fill (per lane)
    input  logic [N_LANES-1:0]                        fill_en_i,
    input  logic [N_LANES-1:0][$clog2(REGS)-1:0]      fill_reg_i,
    input  logic [N_LANES-1:0][$clog2(ELEMS)-1:0]     fill_elem_i,
    input  logic [N_LANES-1:0][sxrv_pkg::VRF_FILL_GRANS*sxrv_pkg::ELEN_BITS-1:0]      fill_data_i,
    input  logic [N_LANES-1:0][sxrv_pkg::VRF_FILL_GRANS*sxrv_pkg::ELEN_BITS/8-1:0]    fill_be_i,
    output logic [N_LANES-1:0]                        fill_ready_o,
    // ------------------------------------------------------------ store drain (per lane)
    input  logic [N_LANES-1:0]                        drain_en_i,
    input  logic [N_LANES-1:0][$clog2(REGS)-1:0]      drain_reg_i,
    input  logic [N_LANES-1:0][$clog2(ELEMS)-1:0]     drain_elem_i,
    output logic [N_LANES-1:0]                        drain_valid_o,
    output logic [N_LANES-1:0][sxrv_pkg::VRF_FILL_GRANS*EBITS-1:0] drain_data_o,
    // The element the drain is asking for has been written. Passed out because the unit that reads
    // through the drain - the loader's store path - must not advance its element counter on a read
    // the register file did not serve.
    output logic [N_LANES-1:0]                        drain_ready_o,
    output logic [N_LANES-1:0]                        drain_win_ready_o,
    // ------------------------------------------------------------ mask prefetch drain
    // A masked operation reads v0's packed bits out of lane 0 before starting the lanes.  The
    // request is presented to the backend, which grants the shared drain port with
    // mk_drain_gnt_i; the capture is one cycle after a granted request, like the store drain.
    input  logic                                      mk_drain_gnt_i,
    output logic [N_LANES-1:0]                        mk_drain_en_o,
    output logic [N_LANES-1:0][$clog2(REGS)-1:0]      mk_drain_reg_o,
    output logic [N_LANES-1:0][$clog2(ELEMS)-1:0]     mk_drain_elem_o,
    // High while the mask fetch owns (or is waiting for) the drain port.  The backend blocks
    // memory-unit dispatches while this is high so the single drain port cannot have two owners.
    output logic                                      mk_busy_o,
    // ------------------------------------------------------------ shared mask-cache client
    // The one-entry mask cache lives in the backend; this is the VFU's client port group,
    // wired to cache port 0.
    output logic [sxrv_pkg::PR_BITS-1:0]              mc_req_pr_o,
    output logic [1:0]                                mc_req_epg_o,
    input  logic                                      mc_hit_i,
    input  logic [N_LANES*sxrv_pkg::MAX_EPG*ELEMS-1:0] mc_data_i,
    output logic                                      mc_fill_valid_o,
    output logic [sxrv_pkg::PR_BITS-1:0]              mc_fill_pr_o,
    output logic [1:0]                                mc_fill_epg_o,
    output logic [N_LANES*sxrv_pkg::MAX_EPG*ELEMS-1:0] mc_fill_data_o,
    input  logic                                      mc_inval_i,
    // ------------------------------------------------------------ status
    output logic                    busy_o,
    output logic [31:0]             perf_done_o,    // operations completed
    output logic [31:0]             perf_elems_o,   // elements written by all lanes
    output logic [31:0]             perf_compute_o, // of those, elements actually computed
    output logic [31:0]             perf_stall_o,   // cycles lost to a denied bank read
    output logic [31:0]             perf_issued_granules_o, // granules launched by the lanes
    output logic [31:0]             perf_masked_elem_o,    // masked-off elements walked
    output logic [31:0]             perf_tail_cycles_o,    // lane cycles on wholly-tail granules
    output logic [31:0]             perf_reduce_cycles_o,  // VFU busy cycles in reduction operations
    output logic [31:0]             perf_perm_cycles_o,    // VFU busy cycles in permutation operations
    // Split cross-lane engine attribution (engine-active state cycles unless noted).
    output logic [31:0]             perf_seg_reduce_cycles_o,
    output logic [31:0]             perf_seg_broadcast_cycles_o,
    output logic [31:0]             perf_layout_gather_cycles_o, // active gather engine cycles
    output logic [31:0]             perf_layout_slide_cycles_o,  // active slide engine cycles
    output logic [31:0]             perf_old_vd_fetch_cycles_o,  // engine cycles fetching old destination
    output logic [31:0]             perf_perm_source_wait_o,     // engine cycles waiting for non-old source reads
    output logic [31:0]             perf_perm_writeback_wait_o,  // write states stalled without wr_accept
    // Mask prefetch/cache counters: ops needing v0, cache hits, drain windows requested,
    // cycles with the prefetch path busy, and invalidations (free/reuse/exception).
    output logic [31:0]             perf_mask_ops_o,
    output logic [31:0]             perf_mask_hits_o,
    output logic [31:0]             perf_mask_windows_o,
    output logic [31:0]             perf_mask_busy_o,
    output logic [31:0]             perf_mask_inval_o
);

  // Element counts are elements, not granules: at SEW 32 a lane holds twice as many elements as
  // it has granules, and at SEW 8 eight times as many, so this counter is sized from the widest
  // geometry rather than from the width the machine accepts today.
  localparam int unsigned MAX_EPG_V      = sxrv_pkg::MAX_EPG;
  localparam int unsigned CW = $clog2(MAX_EPG_V * ELEMS + 1);
  localparam int unsigned PASS_MASK_BITS = N_LANES * MAX_EPG_V * ELEMS;
  localparam int unsigned MASK_REG_BITS  = N_LANES * EBITS * ELEMS; // full mask/register raw bits (VLEN)
  localparam int unsigned MASK_REG_WORDS = MASK_REG_BITS / 64;
  localparam int unsigned MK_W           = $clog2(MASK_REG_WORDS + 1);
  localparam int unsigned MK_EPB         = sxrv_pkg::VRF_FILL_GRANS;   // packed words per drain window
  localparam int unsigned REG_W_L        = $clog2(REGS);
  localparam int unsigned ELEM_W_L       = $clog2(ELEMS);
  localparam int unsigned LANE_W_L       = (N_LANES > 1) ? $clog2(N_LANES) : 1;

  // ---------------------------------------------------------------------------
  // The mask destination: the compare group's result crosses the lanes
  //
  // A mask's bit for element i is bit i of the destination register. For LMUL=1 the
  // whole mask fits lane 0's slice; for LMUL>1 it grows across the physical lane slices
  // (word w lives in lane w/ELEMS, element w%ELEMS), so the predicates are computed in
  // the lanes and assembled into whichever physical lane owns each destination granule.
  //
  // The unit of the crossing is a byte. The mask is a bit vector, so eight predicates are
  // one byte of it, and a byte is the smallest piece of the mask that a write can move.
  // Each lane hands over its bytes as its walk fills them, with the byte's own index; the
  // byte of lane L with index j is the mask's byte (bytes per lane)*L + j, which is the
  // mask's layout and nothing else.
  //
  // The bytes land in a buffer and the buffer is written out a granule at a time into
  // the physical lane that owns the granule, through the lane's ordinary write port, so
  // the readiness table sees the mask's write exactly as it sees an element's write. A
  // granule is eight bytes, and at SEW 64 a granule of the mask can span the boundary
  // between two element lanes - which is why the assembly is a placement and not a copy.
  // ---------------------------------------------------------------------------
  // The bytes a lane holds per pass: its element count over eight. At SEW 64 a lane
  // holds ELEMS elements and ELEMS/8 bytes; at SEW 8, eight times as many. MBPL_MAX is
  // therefore the narrowest width's byte count, ELEMS, so the buffer holds the widest
  // LMUL=8 mask register (8*MNBYTES bytes). The mask is written one 64-bit granule
  // (eight bytes) at a time; MGRANS is the full register's granule count and the
  // granule counter walks every pass of an LMUL group.
  localparam int unsigned MBPL_MAX    = ELEMS;
  localparam int unsigned MNBYTES     = N_LANES * MBPL_MAX; // bytes in one LMUL=1 maximal mask
  localparam int unsigned MAX_MBUF_BYTES = 8 * MNBYTES;     // LMUL=8 mask register bytes
  localparam int unsigned MGRANS      = MAX_MBUF_BYTES / 8; // 64-bit granules in a full mask register
  localparam int unsigned MGRAN_W     = (MGRANS > 1) ? $clog2(MGRANS) : 1;
  localparam int unsigned MGELEM_W    = (ELEMS > 1) ? $clog2(ELEMS) : 1;

  logic                         busy_q;
  logic [sxrv_pkg::IDX_W-1:0]   idx_q;
  logic [sxrv_pkg::XID_W-1:0]   xid_q;
  logic [31:0]                  instr_q;
  logic [63:0]                  rs1_q;
  logic [sxrv_pkg::PR_BITS-1:0] src1_q, src2_q, src2_hi_q, dst_q, acc_q;
  logic [sxrv_pkg::PR_BITS-1:0] dst_hi_q, acc_hi_q;
  sxrv_pkg::pr_group_t          grp_src1_q, grp_src2_q, grp_dst_q, grp_old_q;
  logic [2:0]                   pass_q, last_pass_q;
  logic [2:0]                   pass_next;
  logic [3:0]                   lmul_regs_q;
  logic                         pass_restart;
  logic [4:0]                   acc_flags_q;
  logic                         acc_vxsat_q;
  logic                         widen_op_q;
  logic                         op_supported_q;
  logic [N_LANES-1:0]           lane_active_q;   // lanes that must complete this operation
  logic [N_LANES-1:0]           lane_done_q;     // sticky per-operation lane completions
  logic [N_LANES-1:0]           lane_done;       // one-cycle pulses from the lanes
  logic [N_LANES-1:0]           start;
  logic [N_LANES-1:0][CW-1:0]   elems;
  logic                         fault_now;
  logic                         done_now;
  logic [31:0]                  perf_q;
  logic [N_LANES-1:0]           lane_busy;
  logic [N_LANES-1:0][4:0]      lane_flags;
  logic [N_LANES-1:0]           lane_fault;
  logic [N_LANES-1:0]           lane_vxsat;
  logic                         vxsat_all;
  logic [1:0]                   vxrm_q;
  logic [1:0]                   vxrm_lane;
  logic                         rm_fault;    // the macro cannot honour the requested rounding
  logic                         rm_fault_q;
  logic [4:0]                   flags_all;      // OR over the lanes that ran this operation
  logic [N_LANES-1:0][31:0]     lane_elems;
  logic [N_LANES-1:0][31:0]     lane_comp;
  logic [N_LANES-1:0][31:0]     lane_stall;
  logic [N_LANES-1:0][31:0]     lane_gran;
  logic [N_LANES-1:0][31:0]     lane_masked;
  logic [N_LANES-1:0][31:0]     lane_tail;
  logic [31:0]                  reduce_cycles_q, perm_cycles_q;
  logic                         vta, vma, altfmt_lane;
  logic                         writes_vreg_q;   // the operation produces a register
  logic [N_LANES-1:0][CW-1:0]   walk;
  // Configuration captured at dispatch, so a delayed start (after the mask fetch) sees the
  // same request the dispatch carried.
  logic [63:0]                  vl_q;
  logic [63:0]                  vtype_q;
  logic [15:0]                  vstart_q;
  logic                         vta_q, vma_q, altfmt_q;
  logic [1:0]                   epg_shift_op;
  // Mask prefetch state.  packed_q is in the architectural, positional layout: bit i is the
  // predicate of element i; sxrv_mask_unit re-slices it per lane for the lanes' mask ports.
  logic                         mask_fetch_q;
  logic [REG_W_L-1:0]           mask_reg_q;
  logic [sxrv_pkg::PR_BITS-1:0] mask_pr_full_q;
  logic                         mask_from_cache_q;
  logic [MK_W-1:0]              mk_cnt_q, mk_word_q, mk_words, mk_words_disp;
  logic                         mk_cap_q;
  logic [LANE_W_L-1:0]          mk_cap_lane_q;
  logic [MASK_REG_BITS-1:0]     packed_q;
  logic [PASS_MASK_BITS-1:0]    pass_packed_c;
  logic                         need_old_mask_q;
  logic                         old_fetch_q;
  logic [MASK_REG_BITS-1:0]     old_packed_q;
  logic [31:0]                  pass_mask_bits_c;
  logic [31:0]                  pass_mask_shift_c;
  logic                         v0_done, old_done;
  logic                         mk_done;
  logic [N_LANES-1:0][MAX_EPG_V*ELEMS-1:0] vfu_mask_el;
  logic [N_LANES-1:0][2*ELEMS-1:0]          vfu_mask_el_legacy;
  logic [N_LANES-1:0][ELEMS-1:0]            vfu_mask_gr;
  logic                         start_now;
  logic                         widen_now, start_widen;
  logic                         widen_done, widen_eng_busy;
  logic [sxrv_pkg::PR_BITS-1:0] dst_hi_lane, acc_hi_lane;
  logic [N_LANES-1:0]                    widen_rd_en, widen_rd_accept, widen_rd_valid;
  logic [N_LANES-1:0][$clog2(REGS)-1:0]  widen_rd_reg;
  logic [N_LANES-1:0][$clog2(ELEMS)-1:0] widen_rd_elem, widen_wr_elem;
  logic [N_LANES-1:0][EBITS-1:0]         widen_rd_data, widen_wr_data;
  logic [N_LANES-1:0]                    widen_wr_en, widen_wr_accept;
  logic [N_LANES-1:0][EBITS/8-1:0]       widen_wr_be;
  logic                                  widen_wr_hi;
  logic                                  perm_op_q, perm_restart_q;
  logic                                  perm_done, perm_eng_busy;
  logic [4:0]                            perm_flags;
  logic [31:0]                           perm_perf_seg_reduce, perm_perf_seg_broadcast;
  logic [31:0]                           perm_perf_layout_gather, perm_perf_layout_slide;
  logic [31:0]                           perm_perf_old_vd_fetch, perm_perf_source_wait;
  logic [31:0]                           perm_perf_writeback_wait;
  logic                                  start_perm, perm_start_disp, perm_start_next;
  logic                                  perm_active_lane;
  logic [sxrv_pkg::PR_BITS-1:0]          perm_dst_pass;
  logic [31:0]                           perm_instr;
  logic [63:0]                           perm_vtype, perm_vl, perm_scalar;
  logic [15:0]                           perm_vstart;
  logic [2:0]                            perm_pass;
  sxrv_pkg::pr_group_t                   perm_src1_g, perm_src2_g, perm_dst_g, perm_old_g;
  logic [N_LANES-1:0]                    perm_rd_en, perm_rd_accept, perm_rd_valid;
  logic [N_LANES-1:0][$clog2(REGS)-1:0]  perm_rd_reg;
  logic [N_LANES-1:0][$clog2(ELEMS)-1:0] perm_rd_elem, perm_wr_elem;
  logic [N_LANES-1:0][EBITS-1:0]         perm_rd_data, perm_wr_data;
  logic [N_LANES-1:0]                    perm_wr_en, perm_wr_accept;
  logic [N_LANES-1:0][EBITS/8-1:0]       perm_wr_be;

  // ---------------------------------------------------------------------------
  // The mask destination's state
  // ---------------------------------------------------------------------------
  logic [MAX_MBUF_BYTES*8-1:0] mbuf_q;  // the full mask's bytes, by their place in the mask
  logic [MAX_MBUF_BYTES-1:0]   mbuf_vld_q; // which of them have arrived
  logic [MGRAN_W-1:0]   mgran_q;        // the granule being written
  logic                 mask_op_q;      // the operation in flight is a mask destination
  logic                 mask_done_q;    // the last granule has been written
  logic [1:0]           epg_shift_q;    // the width of the operation in flight
  // The lanes' bytes.
  logic [N_LANES-1:0]              mask_blk_valid;
  logic [N_LANES-1:0][7:0]         mask_blk_data;
  logic [N_LANES-1:0][MGELEM_W-1:0] mask_blk_idx;
  // The mask's write into lane 0.
  logic                 mask_wr_en;
  logic                 mask_wr_fire;
  logic [N_LANES-1:0]   mask_wr_done;   // the lanes' "I took it" pulses
  logic [MGRAN_W-1:0]   mask_last_gran;
  logic [63:0]          mgran_data;
  logic                 mask_gran_ready;
  logic                 mask_op_now;

  // ---------------------------------------------------------------------------
  // Per-lane element counts, clamped to the vector length
  // ---------------------------------------------------------------------------
  // Elements per granule at the dispatched vtype's width, and therefore how many elements a lane
  // covers: ELEMS at SEW 64, twice as many at SEW 32, and so on down to eight times as many at
  // SEW 8, all in the same storage. The element index space the sequencer hands down is in
  // elements, so this is where the width has to be applied - a lane boundary computed at 64 bits
  // would leave half the register uncomputed at SEW 32.
  logic [1:0] epg_shift;
  logic [31:0] cap_elems;
  logic [63:0] op_vl;
  logic [63:0] op_vstart;
  logic [N_LANES-1:0][CW-1:0] vstart_l;

  assign epg_shift = sxrv_pkg::sxrv_vtype_epg_shift(disp_req_i.vtype);
  logic [6:0] lmul8_now;
  logic [3:0] lmul_regs_now;
  assign lmul8_now     = sxrv_pkg::sxrv_vtype_lmul8(disp_req_i.vtype);
  assign lmul_regs_now = sxrv_pkg::sxrv_vtype_lmul_regs(disp_req_i.vtype);
  assign start_now = disp_valid_i && disp_ready_o;
  // On the dispatch cycle the lanes (when started immediately) see the request; on a delayed
  // start they see the copies captured on the dispatch edge.
  assign op_vl        = start_now ? disp_req_i.vl     : vl_q;
  assign op_vstart    = start_now ? {48'd0, disp_req_i.vstart} : {48'd0, vstart_q};
  assign epg_shift_op = start_now ? epg_shift         : epg_shift_q;
  assign cap_elems    = 32'(ELEMS) << epg_shift_op;
  assign vta          = start_now ? disp_req_i.vtype[6] : vta_q;
  assign vma          = start_now ? disp_req_i.vtype[7] : vma_q;
  assign altfmt_lane  = start_now ? disp_req_i.vtype[8] : altfmt_q;
  assign vxrm_lane    = start_now ? vxrm_i : vxrm_q;

  logic [2:0] lane_pass;
  logic [31:0] reg_elems;
  always_comb begin
    reg_elems = 32'(N_LANES) * cap_elems;
    for (int unsigned l = 0; l < N_LANES; l++) begin
      automatic int unsigned base = int'(lane_pass) * int'(reg_elems) +
                                    l * int'(cap_elems);
      automatic int unsigned left = (op_vl > 64'(base)) ? int'(op_vl) - base : 0;
      automatic int unsigned vleft;
      elems[l] = (left > int'(cap_elems)) ? CW'(cap_elems) : CW'(left);
      // vta (vtype bit 6) is 1 for tail-agnostic operations: the tail need not be merged and
      // a lane with no computed elements is not started at all.
      walk[l]  = vta ? elems[l] : CW'(cap_elems);
      // Each lane sees vstart clamped to its local element slice [base, base+cap_elems).
      vleft = (op_vstart > 64'(base)) ? int'(op_vstart) - base : 0;
      vstart_l[l] = (vleft > int'(cap_elems)) ? CW'(cap_elems) : CW'(vleft);
    end
  end

  // The cross-lane narrow/widen engines work one architectural register pass at a
  // time, with element indices local to that pass.  Clamp vl/vstart into the current
  // pass [pass*reg_elems, (pass+1)*reg_elems].
  logic [2:0]  eng_pass;
  logic [63:0] eng_base, eng_left_vl, eng_left_vs, eng_vl, eng_vstart;
  always_comb begin
    eng_pass    = start_now ? 3'd0 : pass_q;
    eng_base    = 64'(eng_pass) * 64'(reg_elems);
    eng_left_vl = (op_vl > eng_base) ? (op_vl - eng_base) : 64'd0;
    eng_left_vs = (op_vstart > eng_base) ? (op_vstart - eng_base) : 64'd0;
    eng_vl      = (eng_left_vl > 64'(reg_elems)) ? 64'(reg_elems) : eng_left_vl;
    eng_vstart  = (eng_left_vs > 64'(reg_elems)) ? 64'(reg_elems) : eng_left_vs;
  end

  // ---------------------------------------------------------------------------
  // The mask destination's combinational half
  // ---------------------------------------------------------------------------
  // The bytes a lane holds at this width: the lane's element count over eight. The lane
  // holds ELEMS granules of 2^epg elements, so the count is ELEMS*epg and the bytes are
  // ELEMS*epg/8.
  logic [7:0] mbytes_per_lane;
  assign mbytes_per_lane = 8'(ELEMS/8) << epg_shift_q;

  // Current pass slice of the full mask register: pass p starts at p*LANES*ECUR bits.
  always_comb begin
    pass_mask_bits_c  = 32'(N_LANES) * (32'(ELEMS) << int'(epg_shift_q));
    pass_mask_shift_c = 32'(pass_q) * pass_mask_bits_c;
    pass_packed_c     = '0;
    for (int unsigned b = 0; b < PASS_MASK_BITS; b++)
      if ((int'(pass_mask_shift_c) + int'(b)) < MASK_REG_BITS)
        pass_packed_c[b] = packed_q[int'(pass_mask_shift_c) + int'(b)];
  end

  // The mask's granule: eight bytes of the buffer. The mask is a bit vector, so byte 0 of
  // the granule holds the predicates of the granule's first eight elements and its bit 0
  // is the first of them.
  always_comb begin
    mgran_data = '0;
    for (int unsigned g = 0; g < 8; g++)
      mgran_data[g*8 +: 8] = mbuf_q[(int'(mgran_q) * 8 + g) * 8 +: 8];
  end

  // The granule is written when all eight of its bytes are in the buffer. A granule whose
  // bytes are not all there is not written at all: a partial granule would leave the mask
  // with holes, and the hole is a bit of the mask that says nothing about any element.
  always_comb begin
    mask_gran_ready = mask_op_q;
    for (int unsigned g = 0; g < 8; g++)
      if (!mbuf_vld_q[mgran_q*8 + g]) mask_gran_ready = 1'b0;
  end

  // The last granule of the full LMUL-group mask register.  Mask granules map onto
  // physical lane slices in ascending word order: lane = word / ELEMS, elem = word % ELEMS.
  logic [LANE_W_L-1:0] mask_wr_lane_c;
  logic [MGELEM_W-1:0] mask_wr_elem_c;
  assign mask_wr_lane_c = LANE_W_L'(int'(mgran_q) / ELEMS);
  assign mask_wr_elem_c = MGELEM_W'(int'(mgran_q) % ELEMS);
  assign mask_last_gran = MGRAN_W'(int'(lmul_regs_q) * int'(mbytes_per_lane) *
                                   N_LANES / 8 - 1);
  assign mask_wr_en    = mask_op_q && mask_gran_ready && !mask_done_q;
  assign mask_wr_fire  = mask_wr_en && (|(mask_wr_done & mask_wr_en_l));

  // The operation being dispatched is a mask destination.
  assign mask_op_now = sxrv_pkg::sxrv_is_mask_dest(disp_req_i.instr);

  // The mask prefetch: how many packed words the operation's width needs, the drain request
  // (lane 0 only), and the phase's end once the last window has arrived.
  //
  // A masked comparison whose inactive destination bits are mask-undisturbed (vma = 0) also
  // has to read the old destination mask, because the packed bit vector of the inactive
  // elements keeps the value it already held.  That is a second window phase on the same
  // drain port after v0 has arrived; the destination is the old mapping (acc_q).  Under
  // vma = 1 the inactive bits are overwritten with ones, so the old destination is not a
  // source and no second phase runs.
  assign mk_words = MK_W'((int'(lmul_regs_q) * int'(N_LANES) * int'(ELEMS) *
                           (1 << int'(epg_shift_q)) + 63) / 64);
  assign mk_words_disp = MK_W'((int'(lmul_regs_now) * int'(N_LANES) * int'(ELEMS) *
                                (1 << int'(epg_shift)) + 63) / 64);
  localparam int unsigned MK_CACHE_BITS = PASS_MASK_BITS;
  logic [MK_CACHE_BITS-1:0] cache_data_o, cache_fill_data;
  logic                     cache_hit_raw, cache_hit_now, cache_inval, cache_fill_valid;
  logic                     need_fetch_now, need_mask_start_now, need_old_mask_now;
  logic [31:0]              perf_mask_ops_q, perf_mask_hits_q, perf_mask_windows_q;
  logic [31:0]              perf_mask_busy_q, perf_mask_inval_q;

  always_comb begin
    cache_fill_data = '0;
    cache_fill_data[MK_CACHE_BITS-1:0] = packed_q[MK_CACHE_BITS-1:0];
  end
  assign cache_fill_valid = v0_done && !mask_from_cache_q && !flush_i &&
                            (lmul_regs_q == 4'd1);
  assign cache_hit_now    = need_fetch_now && cache_hit_raw && (lmul_regs_now == 4'd1);

  // Shared mask cache client port group: the cache instance lives in sxrv_backend.
  assign cache_hit_raw = mc_hit_i;
  assign cache_data_o  = mc_data_i;
  assign cache_inval   = mc_inval_i;
  assign mc_req_pr_o   = disp_req_i.pr_mask;
  assign mc_req_epg_o  = epg_shift;
  assign mc_fill_valid_o = cache_fill_valid;
  assign mc_fill_pr_o    = mask_pr_full_q;
  assign mc_fill_epg_o   = epg_shift_q;
  assign mc_fill_data_o  = cache_fill_data;

  logic [LANE_W_L-1:0] mk_req_lane_c;
  logic [ELEM_W_L-1:0] mk_req_elem_c;
  always_comb begin
    mk_req_lane_c = LANE_W_L'(int'(mk_cnt_q) / ELEMS);
    mk_req_elem_c = ELEM_W_L'(int'(mk_cnt_q) % ELEMS);
    mk_drain_en_o   = '0;
    mk_drain_reg_o  = {N_LANES{REG_W_L'(0)}};
    mk_drain_elem_o = '0;
    if (mask_fetch_q && (mk_cnt_q < mk_words) &&
        (int'(mk_req_lane_c) < N_LANES)) begin
      mk_drain_en_o[mk_req_lane_c]   = 1'b1;
      mk_drain_reg_o[mk_req_lane_c]  = old_fetch_q ? REG_W_L'(acc_q) : mask_reg_q;
      mk_drain_elem_o[mk_req_lane_c] = mk_req_elem_c;
    end
  end
  assign mk_busy_o = mask_fetch_q;
  assign v0_done   = mask_fetch_q && !old_fetch_q && (mk_cnt_q >= mk_words) && !mk_cap_q;
  assign old_done  = mask_fetch_q &&  old_fetch_q && (mk_cnt_q >= mk_words) && !mk_cap_q;
  assign mk_done   = v0_done ? !need_old_mask_q : old_done;

  // Re-slice the packed mask for the lanes (the same layout sxrv_mask_unit gives HBLSU/HOLSU).
  sxrv_mask_unit #(
      .LANES    (N_LANES),
      .ELEMS    (ELEMS),
      .ELEM_BITS(EBITS),
      .MAX_EPG  (MAX_EPG_V)
  ) i_mask (
      .packed_i    (pass_packed_c),
      .epg_shift_i (epg_shift_q),
      .sew32_i     (1'b0),
      .elem_o      (vfu_mask_el_legacy),
      .elem_all_o  (vfu_mask_el),
      .gran_o      (vfu_mask_gr)
  );
  // The legacy view and the per-granule OR are not used by the arithmetic path; fold them into
  // an unused sink so an open port is not mistaken for a bug.
  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_vfu_mask;
  assign unused_vfu_mask = ^{vfu_mask_el_legacy, vfu_mask_gr};
  /* verilator lint_on UNUSEDSIGNAL */

  // ---------------------------------------------------------------------------
  // The per-lane copies of the mask's write
  //
  // Each granule is offered to the physical lane that owns it: lane = granule/ELEMS,
  // element = granule%ELEMS. The copies are made here, outside the lane instantiation,
  // and not in the instantiation's own connections: a connection that mentions the
  // generate variable inside a written expression cannot be unrolled by the elaborator,
  // and the elaborator gives up on the whole lane loop when it sees one. The same reason
  // puts the "I took it" pulse on the lane's output as an indexed read rather than as
  // an expression the loop variable takes part in.
  // ---------------------------------------------------------------------------
  logic [N_LANES-1:0]                mask_wr_en_l;
  logic [N_LANES-1:0][63:0]           mask_wr_data_l;
  logic [N_LANES-1:0][MGELEM_W-1:0]  mask_wr_elem_l;
  logic [N_LANES-1:0]                mask_wr_last_l;
  logic [N_LANES-1:0]                mask_target_l;

  always_comb begin
    for (int unsigned l = 0; l < N_LANES; l++) begin
      mask_wr_en_l[l]   = mask_wr_en && (int'(mask_wr_lane_c) == l);
      mask_wr_data_l[l] = (int'(mask_wr_lane_c) == l) ? mgran_data : 64'd0;
      mask_wr_elem_l[l] = (int'(mask_wr_lane_c) == l) ? mask_wr_elem_c : MGELEM_W'(0);
      mask_wr_last_l[l] = (int'(mask_wr_lane_c) == l) && (mgran_q == mask_last_gran);
      // All lanes wait on the global mask completion during the final pass; intermediate
      // passes of a multi-pass mask destination finish normally.
      mask_target_l[l]  = mask_op_q && (pass_q == last_pass_q);
    end
  end

`ifdef SXRV_TRACE
  always_ff @(posedge clk_i)
    if (done_valid_o)
      $display("TRACE %0t vfu done idx=%0d fault=%0b flags=%b all=%b active=%b", $time,
               done_o.idx, done_o.fault, done_o.flags, flags_all, lane_active_q);
`endif

  // ---------------------------------------------------------------------------
  // Dispatch: broadcast the operation to every lane on one cycle
  // ---------------------------------------------------------------------------
  assign disp_ready_o = !busy_q;
  assign busy_o       = busy_q;
  assign narrow_busy_o = narrow_op_q;
  assign widen_busy_o  = widen_op_q || widen_eng_busy;
  assign perm_busy_o   = perm_op_q || perm_eng_busy;

  // Phase 1 lanes implement OP_VALU only; everything else on this port faults. The mask
  // destination buffer holds ELEMS bytes per lane (SEW 8's 32 bytes a lane) and commits
  // the mask to lane 0 a 64-bit granule at a time, so all four element widths reach the
  // mask path; the destination is no longer refused below SEW 32.
  logic op_supported;
  logic op_is_fp_now;
  logic cross_supported;
  sxrv_pkg::cross_op_e cross_now;
  logic [63:0] vlmax_now_c;
  logic wide_red_now;
  assign cross_now = sxrv_pkg::sxrv_cross_op(disp_req_i.instr);
  assign wide_red_now = sxrv_pkg::sxrv_is_widening_red(disp_req_i.instr);
  assign vlmax_now_c = sxrv_pkg::sxrv_vtype_vlmax(disp_req_i.vtype,
                                                  N_LANES * ELEMS * EBITS);
  assign op_is_fp_now = sxrv_int_pkg::sxrv_lane_is_fp(
                          sxrv_int_pkg::sxrv_lane_ctrl(disp_req_i.instr));
  assign narrow_now = sxrv_int_pkg::sxrv_lane_ctrl(disp_req_i.instr).narrowing;
  assign widen_now  = sxrv_int_pkg::sxrv_lane_ctrl(disp_req_i.instr).widening;
  always_comb begin
    cross_supported = 1'b0;
    if ((disp_req_i.op == sxrv_pkg::OP_VALU) && (cross_now != sxrv_pkg::XOP_NONE)) begin
      case (cross_now)
        sxrv_pkg::XOP_RED_INT:
          cross_supported = (disp_req_i.vstart == 16'd0) &&
                            (!wide_red_now ||
                             (disp_req_i.vtype[5:3] <= 3'b010));
        sxrv_pkg::XOP_RED_FP:
          cross_supported = (disp_req_i.vstart == 16'd0) &&
                            (frm_i == 3'b000) &&
                            (wide_red_now
                             ? ((disp_req_i.vtype[5:3] == 3'b001) ||
                                (disp_req_i.vtype[5:3] == 3'b010))
                             : ((disp_req_i.vtype[5:3] == 3'b010) ||
                                (disp_req_i.vtype[5:3] == 3'b011)));
        sxrv_pkg::XOP_VCOMPRESS:
          cross_supported = (disp_req_i.instr[25] == 1'b1) &&
                            (disp_req_i.vstart == 16'd0) &&
                            (vlmax_now_c <= 64'(N_LANES * ELEMS * EBITS));
        sxrv_pkg::XOP_VIOTA:
          cross_supported = (disp_req_i.vstart == 16'd0) &&
                            (vlmax_now_c <= 64'(N_LANES * ELEMS * EBITS));
        sxrv_pkg::XOP_VID:
          cross_supported = (disp_req_i.instr[24:20] == 5'd0);
        sxrv_pkg::XOP_VRGATHER_VV, sxrv_pkg::XOP_VRGATHER_SCAL,
        sxrv_pkg::XOP_VRGATHEREI16,
        sxrv_pkg::XOP_VSLIDEUP, sxrv_pkg::XOP_VSLIDEDOWN,
        sxrv_pkg::XOP_VSLIDE1UP, sxrv_pkg::XOP_VSLIDE1DOWN:
          cross_supported = 1'b1;
        sxrv_pkg::XOP_SEGRED:
          // Segmented reduce + broadcast: SEW 32, LMUL 1, unmasked (vm = 1), tail
          // agnostic (vta = 1), reserved vs1 = 0, whole eight-element segments (vl is a
          // multiple of 8).  Any other configuration faults precisely instead of running
          // the engine with geometry it does not own.
          cross_supported = (disp_req_i.vstart == 16'd0) &&
                            (disp_req_i.vtype[5:3] == 3'b010) &&
                            (disp_req_i.vtype[2:0] == 3'b000) &&
                            (disp_req_i.vtype[6] == 1'b1) &&
                            (disp_req_i.instr[25] == 1'b1) &&
                            (disp_req_i.instr[19:15] == 5'd0) &&
                            (disp_req_i.vl[2:0] == 3'b000) &&
                            (disp_req_i.vl <=
                             64'(N_LANES * ELEMS * EBITS / 32));
        default: cross_supported = 1'b0;
      endcase
    end
  end
  // Masked integer arithmetic and masked comparisons execute; masked floating-point is legal RVV
  // but has no masked datapath yet, so it faults precisely rather than running unmasked.
  // Narrowing consumes a 2*SEW source element and widening produces a 2*SEW result; either
  // must not exceed ELEN=64, so SEW 64 is refused precisely here (the lane decoder does not
  // see vtype).
  logic lane_op_supported;
  assign lane_op_supported = (disp_req_i.op == sxrv_pkg::OP_VALU) &&
                        sxrv_int_pkg::sxrv_lane_supported(disp_req_i.instr) &&
                        (lmul8_now != 7'd0) &&
                        !(disp_req_i.uses_mask && op_is_fp_now) &&
                        !(narrow_now && (disp_req_i.vtype[5:3] > 3'b010)) &&
                        !(widen_now && (disp_req_i.vtype[5:3] > 3'b010));
  // The cross-lane narrowing/widening engines run one base-LMUL pass at a
  // time and consume the per-pass mask slice: LMUL=1/2/4 run one/two/four
  // passes (masked or unmasked), fractional LMUL runs one pass over its
  // single-register groups, and LMUL=8 (EMUL=16) is already refused by the
  // group legality check in sxrv_lane_supported.
  // Masked cross-lane operations fetch the full packed v0 mask before the first pass,
  // and sxrv_perm indexes it by the global element index across both passes and group
  // members.  Masked LMUL>1 reductions/permutations therefore execute on the same path.
  assign op_supported = (cross_now != sxrv_pkg::XOP_NONE) ?
                        (cross_supported && (lmul8_now != 7'd0))
                        : lane_op_supported;
  // A rounding mode the macro-cell does not model is a property of the operation, not of the
  // datapath, so it is sampled once on the start cycle and reported as a precise fault.
  assign rm_fault = |lane_fault;
  assign need_fetch_now = disp_req_i.uses_mask && op_supported && !rm_fault &&
                          disp_req_i.writes_vreg;
  // A mask destination needs the old destination mask either for mask-undisturbed inactive
  // bits (vma = 0) or to preserve the bits before a nonzero vstart.  An unmasked compare
  // with nonzero vstart has no v0 fetch but still needs this old-mask phase.
  assign need_old_mask_now = mask_op_now && op_supported && !rm_fault &&
                             disp_req_i.writes_vreg &&
                             ((disp_req_i.uses_mask && !disp_req_i.vtype[7]) ||
                              (disp_req_i.vstart != 16'd0));
  assign need_mask_start_now = need_fetch_now || need_old_mask_now;

  assign pass_next = pass_q + 3'd1;
  // A pass is complete when every lane has finished its slice of the current register
  // member.  Multi-pass ordinary VFU operations advance to the next group member without
  // reporting completion; the engine owns the whole LMUL group as one instruction.
  logic all_lanes_done_now;
  assign all_lanes_done_now = &(lane_done_q | ~lane_active_q);
  assign pass_restart = busy_q && !fault_now && !start_now && !mask_fetch_q &&
                        !narrow_op_q && !widen_op_q && !perm_op_q && writes_vreg_q &&
                        (pass_q < last_pass_q) && all_lanes_done_now;
  assign perm_start_next = perm_op_q && perm_restart_q && !perm_eng_busy;
  assign narrow_start_next = narrow_op_q && narrow_restart_q && !narrow_eng_busy;
  assign widen_start_next  = widen_op_q && widen_restart_q && !widen_eng_busy;
  assign lane_pass = start_now ? 3'd0 :
                     (pass_restart ? pass_next : pass_q);

  assign perm_start_disp = disp_valid_i && disp_ready_o && op_supported && !rm_fault &&
                           disp_req_i.writes_vreg && !disp_req_i.uses_mask &&
                           !need_mask_start_now && (cross_now != sxrv_pkg::XOP_NONE);
  always_comb begin
    start = '0;
    start_narrow = 1'b0;
    start_widen = 1'b0;
    start_perm = 1'b0;
    // A rounding mode the macro cannot honour stops the operation here: starting the lanes
    // would make them write results for an instruction that is about to fault.  A legal
    // zero-length no-op arrives with writes_vreg = 0: it completes without starting a lane,
    // so no fresh physical register is written and no readiness lifetime is opened.
    //
    // An unmasked operation starts on the dispatch cycle.  A masked one waits for its mask
    // fetch; once mk_done is high the stored request starts every lane together.  Narrowing
    // operations use the cross-lane engine instead of the per-lane walk, and reductions /
    // permutations use sxrv_perm.
    if (disp_valid_i && disp_ready_o && op_supported && !rm_fault &&
        disp_req_i.writes_vreg && !disp_req_i.uses_mask && !need_mask_start_now) begin
      // Every lane participates even with a zero walk: the start/done pair is what restarts and
      // then completes the readiness-table lifetime of the destination in that lane.
      if (cross_now != sxrv_pkg::XOP_NONE) start_perm = 1'b1;
      else if (narrow_now)      start_narrow = 1'b1;
      else if (widen_now)  start_widen  = 1'b1;
      else                 start = {N_LANES{1'b1}};
    end else if (mask_fetch_q && mk_done && op_supported_q && !rm_fault_q && writes_vreg_q) begin
      if (perm_op_q)       start_perm = 1'b1;
      else if (narrow_op_q)     start_narrow = 1'b1;
      else if (widen_op_q) start_widen  = 1'b1;
      else                 start = {N_LANES{1'b1}};
    end else if (perm_start_next) begin
      start_perm = 1'b1;
    end else if (narrow_start_next) begin
      start_narrow = 1'b1;
    end else if (widen_start_next) begin
      start_widen = 1'b1;
    end else if (pass_restart) begin
      start = {N_LANES{1'b1}};
    end
  end

  // ---------------------------------------------------------------------------
  // What the lanes see on the start cycle
  //
  // `start` is combinational with the dispatch, so on that cycle the registered copies
  // still hold the *previous* operation. The lanes therefore read the dispatch request
  // directly while it is on the port, and the registers are used from the next cycle on
  // (for the completion path and for the fault's tval).
  // ---------------------------------------------------------------------------
  logic [31:0]             instr_lane;
  logic [63:0]             scalar_lane;
  logic [sxrv_pkg::PR_BITS-1:0] src1_lane, src2_lane, src2_hi_lane, dst_lane, acc_lane;
  logic [63:0] op_vtype;
  logic narrow_now, narrow_op_q, start_narrow;
  logic narrow_done, narrow_vxsat, narrow_eng_busy;
  logic narrow_restart_q, widen_restart_q;
  logic narrow_start_next, widen_start_next;
  logic [4:0] eng_vxsat_q;

  assign instr_lane = start_now ? disp_req_i.instr : instr_q;
  // The scalar operand of a .vx instruction: the value of x[rs1], captured by the scalar core
  // at issue and carried through the queue unchanged. The lane has no scalar register file,
  // so this has to arrive as a value - the register number alone would not be enough.
  assign scalar_lane = start_now ? disp_req_i.rs1 : rs1_q;
  assign op_vtype   = start_now ? disp_req_i.vtype : vtype_q;
  always_comb begin
    if (perm_start_disp) begin
      perm_instr  = disp_req_i.instr;
      perm_vtype  = disp_req_i.vtype;
      perm_vl     = disp_req_i.vl;
      perm_vstart = disp_req_i.vstart;
      perm_scalar = disp_req_i.rs1;
      perm_pass   = 3'd0;
      perm_src1_g = disp_req_i.pr_src1_g;
      perm_src2_g = disp_req_i.pr_src2_g;
      perm_dst_g  = disp_req_i.pr_dst_g;
      perm_old_g  = disp_req_i.pr_old_g;
      perm_dst_pass = disp_req_i.pr_dst_g.r[0];
    end else begin
      perm_instr  = instr_q;
      perm_vtype  = vtype_q;
      perm_vl     = vl_q;
      perm_vstart = vstart_q;
      perm_scalar = rs1_q;
      perm_pass   = pass_q;
      perm_src1_g = grp_src1_q;
      perm_src2_g = grp_src2_q;
      perm_dst_g  = grp_dst_q;
      perm_old_g  = grp_old_q;
      perm_dst_pass = grp_dst_q.r[pass_q];
    end
  end
  assign perm_active_lane = perm_op_q;
  // The lane pointers follow the current group member: dispatch starts member 0; a multi-pass
  // operation advances to the next captured member after every lane has completed the
  // previous one.  Narrowing and widening consume the source-pair / destination-pair indexed
  // by the pass number: for LMUL L, narrow pass p reads source pair 2p/2p+1 and writes dest p;
  // widen pass p reads narrow source p (or wide source pair 2p/2p+1) and writes dest pair
  // 2p/2p+1 with old pair 2p/2p+1 for tail merge or widening MAC.
  logic [3:0] wp_c, np_c;
  assign wp_c = 4'(pass_q);
  assign np_c = 4'(pass_q);
  always_comb begin
    if (start_now) begin
      src1_lane   = disp_req_i.pr_src1_g.r[0];
      src2_lane   = disp_req_i.pr_src2_g.r[0];
      src2_hi_lane= disp_req_i.pr_src2_g.r[1];
      dst_lane    = disp_req_i.pr_dst_g.r[0];
      acc_lane    = disp_req_i.pr_old_g.r[0];
      dst_hi_lane = disp_req_i.pr_dst_g.r[1];
      acc_hi_lane = disp_req_i.pr_old_g.r[1];
    end else if (widen_op_q) begin
      src1_lane   = grp_src1_q.r[wp_c];
      if (sxrv_pkg::sxrv_widening_wide_vs2(instr_q)) begin
        src2_lane    = grp_src2_q.r[4'(2*wp_c)];
        src2_hi_lane = grp_src2_q.r[4'(2*wp_c + 4'd1)];
      end else begin
        src2_lane    = grp_src2_q.r[wp_c];
        src2_hi_lane = grp_src2_q.r[wp_c];
      end
      dst_lane    = grp_dst_q.r[4'(2*wp_c)];
      dst_hi_lane = grp_dst_q.r[4'(2*wp_c + 4'd1)];
      acc_lane    = grp_old_q.r[4'(2*wp_c)];
      acc_hi_lane = grp_old_q.r[4'(2*wp_c + 4'd1)];
    end else if (narrow_op_q) begin
      src1_lane    = grp_src1_q.r[np_c];
      src2_lane    = grp_src2_q.r[4'(2*np_c)];
      src2_hi_lane = grp_src2_q.r[4'(2*np_c + 4'd1)];
      dst_lane     = grp_dst_q.r[np_c];
      acc_lane     = grp_old_q.r[np_c];
      dst_hi_lane  = grp_dst_q.r[np_c];
      acc_hi_lane  = grp_old_q.r[np_c];
    end else if (mask_op_q) begin
      // A mask destination is one architectural register (v0) while its compare sources
      // advance through the source group; every pass writes the same destination mapping.
      src1_lane    = grp_src1_q.r[lane_pass];
      src2_lane    = grp_src2_q.r[lane_pass];
      src2_hi_lane = grp_src2_q.r[lane_pass];
      dst_lane     = grp_dst_q.r[0];
      acc_lane     = grp_old_q.r[0];
      dst_hi_lane  = grp_dst_q.r[0];
      acc_hi_lane  = grp_old_q.r[0];
    end else begin
      src1_lane   = grp_src1_q.r[lane_pass];
      src2_lane   = grp_src2_q.r[lane_pass];
      src2_hi_lane= grp_src2_q.r[1];
      dst_lane    = grp_dst_q.r[lane_pass];
      acc_lane    = grp_old_q.r[lane_pass];
      dst_hi_lane = grp_dst_q.r[1];
      acc_hi_lane = grp_old_q.r[1];
    end
    // A fractional LMUL widening/narrowing group occupies one architectural
    // register, not a pair.  Tie the high members to the low one so the lane
    // readiness table and the expansion engines never see an unallocated r[1].
    if (sxrv_pkg::sxrv_vtype_lmul_fractional(op_vtype)) begin
      src2_hi_lane = src2_lane;
      dst_hi_lane  = dst_lane;
      acc_hi_lane  = acc_lane;
    end
  end

  // ---------------------------------------------------------------------------
  // Shared SFU coefficient ROM and lanes
  // ---------------------------------------------------------------------------
  logic [N_LANES-1:0][1:0][3:0] lane_sfu_coeff_tbl;
  logic [N_LANES-1:0][1:0][8:0] lane_sfu_coeff_seg;
  logic [N_LANES-1:0][1:0][63:0] lane_sfu_coeff_data;
  logic [2*N_LANES-1:0][3:0]    sfu_coeff_tbl_flat;
  logic [2*N_LANES-1:0][8:0]    sfu_coeff_seg_flat;
  logic [2*N_LANES-1:0][63:0]   sfu_coeff_data_flat;

  always_comb begin
    for (int unsigned l = 0; l < N_LANES; l++) begin
      for (int unsigned q = 0; q < 2; q++) begin
        sfu_coeff_tbl_flat[2*l + q] = lane_sfu_coeff_tbl[l][q];
        sfu_coeff_seg_flat[2*l + q] = lane_sfu_coeff_seg[l][q];
        lane_sfu_coeff_data[l][q]   = sfu_coeff_data_flat[2*l + q];
      end
    end
  end

  sxrv_sfu_coeff #(
      .NQ        (2*N_LANES),
      .MICRO_MODE(SFU_MODE == sxrv_sfu_pkg::SFU_IMPL_MICRO)
  ) u_sfu_coeff (
      .tbl_i  (sfu_coeff_tbl_flat),
      .seg_i  (sfu_coeff_seg_flat),
      .coeff_o(sfu_coeff_data_flat)
  );

  // ---------------------------------------------------------------------------
  // FP8 conversion engine.  It sits at VFU level (it drives the lanes' SFU
  // dedicated read/write ports directly) and is started by the SFU controller's
  // broadcast start when the operation is a conversion.  It carries its own
  // packed binary32 multiplier cell for the narrowing x*inv_scale step.
  // ---------------------------------------------------------------------------
  logic [N_LANES-1:0]                    cvt_rd_en, cvt_rd_accept, cvt_rd_valid;
  logic [N_LANES-1:0][$clog2(REGS)-1:0]  cvt_rd_reg;
  logic [N_LANES-1:0][$clog2(ELEMS)-1:0] cvt_rd_elem, cvt_wr_elem;
  logic [N_LANES-1:0][EBITS-1:0]         cvt_rd_data, cvt_wr_data;
  logic [N_LANES-1:0]                    cvt_wr_en, cvt_wr_accept;
  logic [N_LANES-1:0][EBITS/8-1:0]       cvt_wr_be;
  logic [N_LANES-1:0]                    cvt_lane_done;
  logic                                  cvt_active;
  logic                                  sfu_start_cvt;
  logic                                  cvt_fp_valid, cvt_fp_ready, cvt_fp_valid_i;
  logic [1:0]                            cvt_fp_op;
  logic [2:0]                            cvt_fp_fmt;
  logic [63:0]                           cvt_fp_a, cvt_fp_b, cvt_fp_c;
  logic [63:0]                           cvt_fp_result;
  logic [4:0]                            cvt_fp_status;

  assign sfu_start_cvt = sfu_start_i && sxrv_sfu_pkg::sfu_op_is_cvt(sfu_op_i);

  sxrv_cvt #(
      .N_LANES (N_LANES),
      .REGS    (REGS),
      .ELEMS   (ELEMS),
      .EBITS   (EBITS)
  ) u_cvt (
      .clk_i       (clk_i),
      .rst_ni      (rst_ni),
      .flush_i     (flush_i),
      .start_i     (sfu_start_cvt),
      .op_i        (sfu_op_i),
      .vl_i        (sfu_vl_i),
      .scalar_i    (sfu_scalar_i),
      .altfmt_i    (sfu_altfmt_i),
      .vta_i       (sfu_vta_i),
      .vma_i       (sfu_vma_i),
      .mask_en_i   (sfu_mask_en_i),
      .vstart_i    (sfu_vstart_g_i),
      .mask_bits_i (sfu_mask_bits_i),
      .src_g_i     (sfu_src_g_i),
      .pass_i      (sfu_pass_i),
      .dst_pr_i    (sfu_pr_dst_i),
      .acc_pr_i    (sfu_pr_acc_i),
      .rd_en_o     (cvt_rd_en),
      .rd_reg_o    (cvt_rd_reg),
      .rd_elem_o   (cvt_rd_elem),
      .rd_accept_i (cvt_rd_accept),
      .rd_valid_i  (cvt_rd_valid),
      .rd_data_i   (cvt_rd_data),
      .wr_en_o     (cvt_wr_en),
      .wr_elem_o   (cvt_wr_elem),
      .wr_data_o   (cvt_wr_data),
      .wr_be_o     (cvt_wr_be),
      .wr_accept_i (cvt_wr_accept),
      .fp_valid_o  (cvt_fp_valid),
      .fp_op_o     (cvt_fp_op),
      .fp_fmt_o    (cvt_fp_fmt),
      .fp_a_o      (cvt_fp_a),
      .fp_b_o      (cvt_fp_b),
      .fp_c_o      (cvt_fp_c),
      .fp_ready_i  (cvt_fp_ready),
      .fp_valid_i  (cvt_fp_valid_i),
      .fp_result_i (cvt_fp_result),
      .fp_status_i (cvt_fp_status),
      .busy_o      (cvt_active),
      .lane_done_o (cvt_lane_done),
      .flags_o     (cvt_flags_o)
  );

  sxrv_fp_macro #(
      .LATENCY (3)
  ) u_cvt_fp (
      .clk_i    (clk_i),
      .rst_ni   (rst_ni),
      .flush_i  (flush_i),
      .valid_i  (cvt_fp_valid),
      .ready_o  (cvt_fp_ready),
      .op_i     (cvt_fp_op),
      .fmt_i    (cvt_fp_fmt),
      .rm_i     (3'b000),   // RNE, as the conversion contract requires
      .a_i      (cvt_fp_a),
      .b_i      (cvt_fp_b),
      .c_i      (cvt_fp_c),
      .valid_o  (cvt_fp_valid_i),
      .ready_i  (1'b1),
      .result_o (cvt_fp_result),
      .status_o (cvt_fp_status)
  );

  logic [N_LANES-1:0]                    eng_rd_en, eng_rd_accept, eng_rd_valid;
  logic [N_LANES-1:0][$clog2(REGS)-1:0]  eng_rd_reg;
  logic [N_LANES-1:0][$clog2(ELEMS)-1:0] eng_rd_elem, eng_wr_elem;
  logic [N_LANES-1:0][EBITS-1:0]         eng_rd_data, eng_wr_data;
  logic [N_LANES-1:0]                    eng_wr_en, eng_wr_accept;
  logic [N_LANES-1:0][EBITS/8-1:0]       eng_wr_be;
  logic [N_LANES-1:0]                    narrow_rd_en, narrow_rd_accept, narrow_rd_valid;
  logic [N_LANES-1:0][$clog2(REGS)-1:0]  narrow_rd_reg;
  logic [N_LANES-1:0][$clog2(ELEMS)-1:0] narrow_rd_elem, narrow_wr_elem;
  logic [N_LANES-1:0][EBITS-1:0]         narrow_rd_data, narrow_wr_data;
  logic [N_LANES-1:0]                    narrow_wr_en, narrow_wr_accept;
  logic [N_LANES-1:0][EBITS/8-1:0]       narrow_wr_be;

  sxrv_narrow #(
      .N_LANES (N_LANES),
      .REGS    (REGS),
      .ELEMS   (ELEMS),
      .EBITS   (EBITS),
      .MAX_EPG (MAX_EPG_V)
  ) u_narrow (
      .clk_i       (clk_i),
      .rst_ni      (rst_ni),
      .flush_i     (flush_i),
      .start_i     (start_narrow),
      .instr_i     (instr_lane),
      .vl_i        (eng_vl),
      .vstart_i    (eng_vstart[15:0]),
      .vtype_i     (op_vtype),
      .vxrm_i      (vxrm_lane),
      .scalar_i    (scalar_lane),
      .src1_i      (src1_lane[$clog2(REGS)-1:0]),
      .src2_i      (src2_lane[$clog2(REGS)-1:0]),
      .src2_hi_i   (src2_hi_lane[$clog2(REGS)-1:0]),
      .acc_i       (acc_lane[$clog2(REGS)-1:0]),
      .mask_el_i   (vfu_mask_el),
      .rd_en_o     (narrow_rd_en),
      .rd_reg_o    (narrow_rd_reg),
      .rd_elem_o   (narrow_rd_elem),
      .rd_accept_i (narrow_rd_accept),
      .rd_valid_i  (narrow_rd_valid),
      .rd_data_i   (narrow_rd_data),
      .wr_en_o     (narrow_wr_en),
      .wr_elem_o   (narrow_wr_elem),
      .wr_data_o   (narrow_wr_data),
      .wr_be_o     (narrow_wr_be),
      .wr_accept_i (narrow_wr_accept),
      .busy_o      (narrow_eng_busy),
      .done_o      (narrow_done),
      .vxsat_o     (narrow_vxsat)
  );

  sxrv_widen #(
      .N_LANES (N_LANES),
      .REGS    (REGS),
      .ELEMS   (ELEMS),
      .EBITS   (EBITS),
      .MAX_EPG (MAX_EPG_V)
  ) u_widen (
      .clk_i       (clk_i),
      .rst_ni      (rst_ni),
      .flush_i     (flush_i),
      .start_i     (start_widen),
      .instr_i     (instr_lane),
      .vl_i        (eng_vl),
      .vstart_i    (eng_vstart[15:0]),
      .vtype_i     (op_vtype),
      .scalar_i    (scalar_lane),
      .src1_i      (src1_lane[$clog2(REGS)-1:0]),
      .src2_lo_i   (src2_lane[$clog2(REGS)-1:0]),
      .src2_hi_i   (src2_hi_lane[$clog2(REGS)-1:0]),
      .dst_lo_i    (dst_lane[$clog2(REGS)-1:0]),
      .dst_hi_i    (dst_hi_lane[$clog2(REGS)-1:0]),
      .acc_lo_i    (acc_lane[$clog2(REGS)-1:0]),
      .acc_hi_i    (acc_hi_lane[$clog2(REGS)-1:0]),
      .mask_el_i   (vfu_mask_el),
      .rd_en_o     (widen_rd_en),
      .rd_reg_o    (widen_rd_reg),
      .rd_elem_o   (widen_rd_elem),
      .rd_accept_i (widen_rd_accept),
      .rd_valid_i  (widen_rd_valid),
      .rd_data_i   (widen_rd_data),
      .wr_en_o     (widen_wr_en),
      .wr_elem_o   (widen_wr_elem),
      .wr_data_o   (widen_wr_data),
      .wr_be_o     (widen_wr_be),
      .wr_hi_o     (widen_wr_hi),
      .wr_accept_i (widen_wr_accept),
      .busy_o      (widen_eng_busy),
      .done_o      (widen_done)
  );

  sxrv_perm #(
      .N_LANES (N_LANES),
      .REGS    (REGS),
      .ELEMS   (ELEMS),
      .EBITS   (EBITS),
      .MAX_EPG (MAX_EPG_V)
  ) u_perm (
      .clk_i       (clk_i),
      .rst_ni      (rst_ni),
      .flush_i     (flush_i),
      .start_i     (start_perm),
      .instr_i     (perm_instr),
      .vtype_i     (perm_vtype),
      .vl_i        (perm_vl),
      .vstart_i    (perm_vstart),
      .scalar_i    (perm_scalar),
      .frm_i       (frm_i),
      .pass_i      (perm_pass),
      .src1_g_i    (perm_src1_g),
      .src2_g_i    (perm_src2_g),
      .dst_g_i     (perm_dst_g),
      .old_g_i     (perm_old_g),
      .mask_bits_i (packed_q),
      .rd_en_o     (perm_rd_en),
      .rd_reg_o    (perm_rd_reg),
      .rd_elem_o   (perm_rd_elem),
      .rd_accept_i (perm_rd_accept),
      .rd_valid_i  (perm_rd_valid),
      .rd_data_i   (perm_rd_data),
      .wr_en_o     (perm_wr_en),
      .wr_elem_o   (perm_wr_elem),
      .wr_data_o   (perm_wr_data),
      .wr_be_o     (perm_wr_be),
      .wr_accept_i (perm_wr_accept),
      .busy_o      (perm_eng_busy),
      .done_o      (perm_done),
      .flags_o     (perm_flags),
      .perf_seg_reduce_o    (perm_perf_seg_reduce),
      .perf_seg_broadcast_o (perm_perf_seg_broadcast),
      .perf_layout_gather_o (perm_perf_layout_gather),
      .perf_layout_slide_o  (perm_perf_layout_slide),
      .perf_old_vd_fetch_o  (perm_perf_old_vd_fetch),
      .perf_source_wait_o   (perm_perf_source_wait),
      .perf_writeback_wait_o(perm_perf_writeback_wait)
  );

  // Cross-lane engine channel mux (priority perm > narrow > widen). The conversion keeps
  // its own lane channel and is no longer the fallback here, so the two can be in flight
  // together and arbitrate the lane's shared SFU read/wr2 ports per cycle.
  always_comb begin
    eng_rd_en   = '0;
    eng_rd_reg  = '0;
    eng_rd_elem = '0;
    eng_wr_en   = '0;
    eng_wr_elem = '0;
    eng_wr_data = '0;
    eng_wr_be   = '0;
    if (perm_op_q) begin
      eng_rd_en   = perm_rd_en;
      eng_rd_reg  = perm_rd_reg;
      eng_rd_elem = perm_rd_elem;
      eng_wr_en   = perm_wr_en;
      eng_wr_elem = perm_wr_elem;
      eng_wr_data = perm_wr_data;
      eng_wr_be   = perm_wr_be;
    end else if (narrow_op_q) begin
      eng_rd_en   = narrow_rd_en;
      eng_rd_reg  = narrow_rd_reg;
      eng_rd_elem = narrow_rd_elem;
      eng_wr_en   = narrow_wr_en;
      eng_wr_elem = narrow_wr_elem;
      eng_wr_data = narrow_wr_data;
      eng_wr_be   = narrow_wr_be;
    end else if (widen_op_q) begin
      eng_rd_en   = widen_rd_en;
      eng_rd_reg  = widen_rd_reg;
      eng_rd_elem = widen_rd_elem;
      eng_wr_en   = widen_wr_en;
      eng_wr_elem = widen_wr_elem;
      eng_wr_data = widen_wr_data;
      eng_wr_be   = widen_wr_be;
    end
  end

  // Each cross-lane engine receives the lane's cross-lane channel returns only while its
  // own operation owns the VFU; the conversion keeps its own group's signals directly.
  assign perm_rd_accept   = perm_op_q   ? eng_rd_accept : '0;
  assign perm_rd_valid    = perm_op_q   ? eng_rd_valid  : '0;
  assign perm_rd_data     = perm_op_q   ? eng_rd_data   : '0;
  assign perm_wr_accept   = perm_op_q   ? eng_wr_accept : '0;
  assign narrow_rd_accept = narrow_op_q ? eng_rd_accept : '0;
  assign narrow_rd_valid  = narrow_op_q ? eng_rd_valid  : '0;
  assign narrow_rd_data   = narrow_op_q ? eng_rd_data   : '0;
  assign narrow_wr_accept = narrow_op_q ? eng_wr_accept : '0;
  assign widen_rd_accept  = widen_op_q  ? eng_rd_accept : '0;
  assign widen_rd_valid   = widen_op_q  ? eng_rd_valid  : '0;
  assign widen_rd_data    = widen_op_q  ? eng_rd_data   : '0;
  assign widen_wr_accept  = widen_op_q  ? eng_wr_accept : '0;

  for (genvar l = 0; l < N_LANES; l++) begin : gen_lane
    sxrv_lane #(
        .LANE_ID (l),
        .REGS    (REGS),
        .ELEMS   (ELEMS),
        .SFU_MODE(SFU_MODE),
        .CW      (CW)
    ) i_lane (
        .clk_i         (clk_i),
        .rst_ni        (rst_ni),
        .flush_i       (flush_i),
        .arch_bm_i     (arch_bm_i),
        .start_i       (start[l]),
        .instr_i       (instr_lane),
        .scalar_i      (scalar_lane),
        .pr_src1_i     (src1_lane),
        .pr_src2_i     (src2_lane),
        .pr_dst_i      (dst_lane),
        .pr_acc_i      (acc_lane),
        .elems_i       (elems[l]),
        .vstart_i      (vstart_l[l]),
        .epg_shift_i   (epg_shift_op),
        .frm_i         (frm_i),
        .vxrm_i        (vxrm_lane),
        .vta_i         (vta),
        .vma_i         (vma),
        .altfmt_i      (altfmt_lane),
        .mask_i        (vfu_mask_el[l]),
        .sfu_start_i   (sfu_start_i),
        .sfu_op_i      (sfu_op_i),
        .sfu_pr_src2_i (sfu_pr_src2_i),
        .sfu_pr_dst_i  (sfu_pr_dst_i),
        .sfu_pr_acc_i  (sfu_pr_acc_i),
        .sfu_elems_i   (sfu_elems_i[l]),
        .sfu_vta_i     (sfu_vta_i),
        .sfu_vma_i     (sfu_vma_i),
        .sfu_vstart_i  (sfu_vstart_i[l]),
        .sfu_mask_i    (sfu_mask_i[l]),
        .sfu_busy_o    (sfu_lane_busy_o[l]),
        .sfu_done_o    (sfu_lane_done_o[l]),
        .sfu_flags_o   (sfu_lane_flags_o[l]),
        .sfu_coeff_tbl_o(lane_sfu_coeff_tbl[l]),
        .sfu_coeff_seg_o(lane_sfu_coeff_seg[l]),
        .sfu_coeff_data_i(lane_sfu_coeff_data[l]),
        .cvt_active_i   (cvt_active),
        .cvt_rd_en_i    (cvt_rd_en[l]),
        .cvt_rd_reg_i   (cvt_rd_reg[l]),
        .cvt_rd_elem_i  (cvt_rd_elem[l]),
        .cvt_rd_accept_o(cvt_rd_accept[l]),
        .cvt_rd_valid_o (cvt_rd_valid[l]),
        .cvt_rd_data_o  (cvt_rd_data[l]),
        .cvt_wr_en_i    (cvt_wr_en[l]),
        .cvt_wr_elem_i  (cvt_wr_elem[l]),
        .cvt_wr_data_i  (cvt_wr_data[l]),
        .cvt_wr_be_i    (cvt_wr_be[l]),
        .cvt_wr_accept_o(cvt_wr_accept[l]),
        .cvt_lane_done_i(cvt_lane_done[l]),
        .eng_rd_en_i    (eng_rd_en[l]),
        .eng_rd_reg_i   (eng_rd_reg[l]),
        .eng_rd_elem_i  (eng_rd_elem[l]),
        .eng_rd_accept_o(eng_rd_accept[l]),
        .eng_rd_valid_o (eng_rd_valid[l]),
        .eng_rd_data_o  (eng_rd_data[l]),
        .eng_wr_en_i    (eng_wr_en[l]),
        .eng_wr_elem_i  (eng_wr_elem[l]),
        .eng_wr_data_i  (eng_wr_data[l]),
        .eng_wr_be_i    (eng_wr_be[l]),
        .eng_wr_accept_o(eng_wr_accept[l]),
        .narrow_start_i (start_narrow),
        .narrow_active_i(narrow_op_q),
        .narrow_pr_dst_i(dst_lane),
        .narrow_done_i  (narrow_done),
        .widen_start_i  (start_widen),
        .widen_active_i (widen_op_q),
        .widen_pr_dst_hi_i(dst_hi_lane),
        .widen_wr_hi_i  (widen_wr_hi),
        .widen_done_i   (widen_done),
        .perm_start_i   (start_perm),
        .perm_active_i  (perm_active_lane),
        .perm_pr_dst_i  (perm_dst_pass),
        .perm_done_i    (perm_done),
        .fault_o       (lane_fault[l]),
        .flags_o       (lane_flags[l]),
        .vxsat_o       (lane_vxsat[l]),
        .busy_o        (lane_busy[l]),
        .done_o        (lane_done[l]),
        // The mask destination: the lanes hand their predicates over a byte at a time, and
        // lane 0 takes the assembled mask back through its own write port.
        .mask_blk_valid_o(mask_blk_valid[l]),
        .mask_blk_o      (mask_blk_data[l]),
        .mask_blk_idx_o  (mask_blk_idx[l]),
        .mask_wr_en_i    (mask_wr_en_l[l]),
        .mask_wr_data_i  (mask_wr_data_l[l]),
        .mask_wr_elem_i  (mask_wr_elem_l[l]),
        .mask_wr_last_i  (mask_wr_last_l[l]),
        .mask_wr_done_o  (mask_wr_done[l]),
        .mask_done_i     (mask_done_q),
        .mask_target_i   (mask_target_l[l]),
        .fill_en_i     (fill_en_i[l]),
        .fill_reg_i    (fill_reg_i[l]),
        .fill_elem_i   (fill_elem_i[l]),
        .fill_data_i   (fill_data_i[l]),
        .fill_be_i     (fill_be_i[l]),
        .fill_ready_o  (fill_ready_o[l]),
        .drain_en_i    (drain_en_i[l]),
        .drain_reg_i   (drain_reg_i[l]),
        .drain_elem_i  (drain_elem_i[l]),
        .drain_valid_o (drain_valid_o[l]),
        .drain_data_o  (drain_data_o[l]),
        .drain_ready_o (drain_ready_o[l]),
        .drain_win_ready_o (drain_win_ready_o[l]),
        .writes_vreg_i (writes_vreg_q),
        .fill_start_i  (fill_start_i),
        .fill_start_pr_i(fill_start_pr_i),
        .fill_finish_i (fill_finish_i),
        .fill_finish_pr_i(fill_finish_pr_i),
        .perf_elem_o   (lane_elems[l]),
        .perf_compute_o(lane_comp[l]),
        .perf_stall_o  (lane_stall[l]),
        .perf_gran_o   (lane_gran[l]),
        .perf_masked_o (lane_masked[l]),
        .perf_tail_o   (lane_tail[l])
    );
  end

  // ---------------------------------------------------------------------------
  // Completion: every active lane done, or an immediate fault for an unsupported op
  // ---------------------------------------------------------------------------
  always_comb begin
    fault_now = busy_q && (!op_supported_q || rm_fault_q);
    done_now  = busy_q && (fault_now ||
                          (perm_op_q ? (writes_vreg_q
                                        ? (perm_done && (pass_q == last_pass_q))
                                        : 1'b1)
                           : (widen_op_q ? (widen_done && (pass_q == last_pass_q)) :
                              narrow_op_q ? (narrow_done && (pass_q == last_pass_q))
                                          : (all_lanes_done_now &&
                                             (pass_q == last_pass_q) &&
                                             (!mask_op_q || !writes_vreg_q ||
                                              mask_done_q)))));
  end

  // The flags of the operation are the OR over the lanes that ran it. A lane that was not
  // started keeps its previous operation's accumulator, so it must be excluded explicitly
  // rather than relied on to be zero.
  always_comb begin
    flags_all = '0;
    vxsat_all = 1'b0;
    for (int unsigned l = 0; l < N_LANES; l++) begin
      if (lane_active_q[l]) begin
        flags_all = flags_all | lane_flags[l];
        vxsat_all = vxsat_all | lane_vxsat[l];
      end
    end
  end

  // Mask prefetch: one packed word window at a time out of lane 0's slice.  A request is
  // granted by the backend (mk_drain_gnt_i); the window arrives in the following cycle and is
  // placed at the granule index the request addressed.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      mask_fetch_q    <= 1'b0;
      old_fetch_q     <= 1'b0;
      need_old_mask_q <= 1'b0;
      mk_cap_q        <= 1'b0;
      mk_cap_lane_q   <= '0;
      mk_cnt_q        <= '0;
      mk_word_q       <= '0;
      packed_q        <= 0;
      old_packed_q    <= 0;
      mask_from_cache_q <= 1'b0;
      mask_pr_full_q  <= '0;
    end else if (flush_i) begin
      mask_fetch_q    <= 1'b0;
      old_fetch_q     <= 1'b0;
      need_old_mask_q <= 1'b0;
      mk_cap_q        <= 1'b0;
      mk_cap_lane_q   <= '0;
      mk_cnt_q        <= '0;
      mk_word_q       <= '0;
      packed_q        <= 0;
      old_packed_q    <= 0;
      mask_from_cache_q <= 1'b0;
      mask_pr_full_q  <= '0;
    end else if (disp_valid_i && disp_ready_o) begin
      mask_fetch_q    <= need_mask_start_now;
      old_fetch_q     <= !need_fetch_now && need_old_mask_now;
      need_old_mask_q <= need_old_mask_now;
      mk_cap_q        <= 1'b0;
      mk_word_q       <= '0;
      old_packed_q    <= 0;
      mask_from_cache_q <= cache_hit_now;
      mask_pr_full_q  <= disp_req_i.pr_mask;
      if (cache_hit_now) begin
        packed_q <= MASK_REG_BITS'(cache_data_o);
        mk_cnt_q <= mk_words_disp;
      end else begin
        packed_q <= 0;
        mk_cnt_q <= '0;
      end
    end else if (mask_fetch_q) begin
      if (mk_cap_q && drain_valid_o[mk_cap_lane_q])
        for (int unsigned w = 0; w < MK_EPB; w++)
          if ((int'(mk_word_q) + w) < int'(mk_words)) begin
            if (old_fetch_q)
              old_packed_q[(int'(mk_word_q) + w) * 64 +: 64] <=
                  drain_data_o[mk_cap_lane_q][w*64 +: 64];
            else
              packed_q[(int'(mk_word_q) + w) * 64 +: 64] <=
                  drain_data_o[mk_cap_lane_q][w*64 +: 64];
          end
      if ((|mk_drain_en_o) && mk_drain_gnt_i) begin
        mk_cnt_q  <= (int'(mk_cnt_q) + MK_EPB >= int'(mk_words)) ? mk_words
                                                                : MK_W'(int'(mk_cnt_q) + MK_EPB);
        mk_word_q <= mk_cnt_q;
        mk_cap_lane_q <= mk_req_lane_c;
      end
      mk_cap_q <= (|mk_drain_en_o) && mk_drain_gnt_i;
      if (v0_done) begin
        mask_from_cache_q <= 1'b0;
        if (need_old_mask_q) begin
          old_fetch_q <= 1'b1;
          mk_cnt_q    <= '0;
          mk_word_q   <= '0;
          mk_cap_q    <= 1'b0;
        end else begin
          mask_fetch_q <= 1'b0;
        end
      end else if (old_done) begin
        mask_fetch_q <= 1'b0;
      end
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      busy_q         <= 1'b0;
      idx_q          <= '0;
      xid_q          <= '0;
      instr_q        <= '0;
      rs1_q          <= '0;
      src1_q         <= '0;
      src2_q         <= '0;
      src2_hi_q      <= '0;
      grp_src1_q     <= '0;
      grp_src2_q     <= '0;
      grp_dst_q      <= '0;
      grp_old_q      <= '0;
      lmul_regs_q    <= 4'd1;
      pass_q         <= '0;
      last_pass_q    <= '0;
      acc_flags_q    <= '0;
      acc_vxsat_q    <= 1'b0;
      narrow_op_q    <= 1'b0;
      widen_op_q     <= 1'b0;
      narrow_restart_q <= 1'b0;
      widen_restart_q  <= 1'b0;
      eng_vxsat_q    <= '0;
      perm_op_q      <= 1'b0;
      perm_restart_q <= 1'b0;
      writes_vreg_q  <= 1'b0;
      dst_q          <= '0;
      dst_hi_q       <= '0;
      acc_hi_q       <= '0;
      op_supported_q <= 1'b0;
      lane_active_q  <= '0;
      lane_done_q    <= '0;
      done_valid_o   <= 1'b0;
      done_o         <= '0;
      perf_q         <= '0;
      mbuf_q         <= 0;
      mbuf_vld_q     <= '0;
      mgran_q        <= '0;
      mask_op_q      <= 1'b0;
      mask_done_q    <= 1'b0;
      epg_shift_q    <= 2'd0;
      vl_q           <= '0;
      vtype_q        <= '0;
      vstart_q       <= '0;
      vta_q          <= 1'b0;
      vma_q          <= 1'b0;
      altfmt_q       <= 1'b0;
      vxrm_q         <= 2'b00;
      mask_reg_q     <= '0;
    end else begin
      done_valid_o <= 1'b0;
      done_o       <= '0;

      if (flush_i) begin
        busy_q        <= 1'b0;
        lane_active_q <= '0;
        lane_done_q   <= '0;
        narrow_op_q   <= 1'b0;
        widen_op_q    <= 1'b0;
        narrow_restart_q <= 1'b0;
        widen_restart_q <= 1'b0;
        eng_vxsat_q   <= '0;
        perm_op_q     <= 1'b0;
        perm_restart_q <= 1'b0;
      end else begin
        if (disp_valid_i && disp_ready_o) begin
          busy_q         <= 1'b1;
          idx_q          <= disp_req_i.idx;
          xid_q          <= disp_req_i.xid;
          instr_q        <= disp_req_i.instr;
          rs1_q          <= disp_req_i.rs1;
          src1_q         <= disp_req_i.pr_src1;
          src2_q         <= disp_req_i.pr_src2_g.r[0];
          src2_hi_q      <= disp_req_i.pr_src2_g.r[1];
          grp_src1_q     <= disp_req_i.pr_src1_g;
          grp_src2_q     <= disp_req_i.pr_src2_g;
          grp_dst_q      <= disp_req_i.pr_dst_g;
          grp_old_q      <= disp_req_i.pr_old_g;
          lmul_regs_q    <= lmul_regs_now;
          pass_q         <= 3'd0;
          last_pass_q    <= !disp_req_i.writes_vreg ? 3'd0 :
                            (narrow_now || widen_now)
                            ? ((lmul_regs_now > 4'd1) ? 3'(lmul_regs_now - 4'd1) : 3'd0)
                            : (mask_op_now
                               ? ((lmul_regs_now > 4'd1) ? 3'(lmul_regs_now - 4'd1) : 3'd0)
                               : ((disp_req_i.pr_dst_g.n > 4'd1)
                                  ? 3'(disp_req_i.pr_dst_g.n - 4'd1) : 3'd0));
          acc_flags_q    <= '0;
          acc_vxsat_q    <= 1'b0;
          eng_vxsat_q    <= '0;
          narrow_op_q    <= narrow_now && op_supported && !rm_fault &&
                            disp_req_i.writes_vreg;
          widen_op_q     <= widen_now && op_supported && !rm_fault &&
                            disp_req_i.writes_vreg;
          narrow_restart_q <= 1'b0;
          widen_restart_q  <= 1'b0;
          perm_op_q      <= (cross_now != sxrv_pkg::XOP_NONE) &&
                            op_supported && !rm_fault;
          perm_restart_q <= 1'b0;
          dst_q          <= disp_req_i.pr_dst_g.r[0];
          dst_hi_q       <= disp_req_i.pr_dst_g.r[1];
          acc_q          <= disp_req_i.pr_old_g.r[0];
          acc_hi_q       <= disp_req_i.pr_old_g.r[1];
          writes_vreg_q  <= disp_req_i.writes_vreg;
          op_supported_q <= op_supported;
          rm_fault_q     <= rm_fault;
          lane_done_q    <= '0;
          // A new operation starts with an empty mask buffer and at the first granule.
          mbuf_vld_q     <= '0;
          mgran_q        <= '0;
          mask_op_q      <= mask_op_now;
          mask_done_q    <= 1'b0;
          epg_shift_q    <= epg_shift;
          vl_q           <= disp_req_i.vl;
          vtype_q        <= disp_req_i.vtype;
          vstart_q       <= disp_req_i.vstart;
          vta_q          <= disp_req_i.vtype[6];
          vma_q          <= disp_req_i.vtype[7];
          altfmt_q       <= disp_req_i.vtype[8];
          vxrm_q         <= vxrm_i;
          mask_reg_q     <= REG_W_L'(disp_req_i.pr_mask);
          for (int unsigned l = 0; l < N_LANES; l++)
            lane_active_q[l] <= op_supported && !rm_fault && disp_req_i.writes_vreg &&
                                !narrow_now && !widen_now &&
                                (cross_now == sxrv_pkg::XOP_NONE);
        end else begin
          for (int unsigned l = 0; l < N_LANES; l++)
            if (lane_done[l]) lane_done_q[l] <= 1'b1;
          if (pass_restart) begin
            pass_q      <= pass_next;
            lane_done_q <= '0;
            acc_flags_q <= acc_flags_q | flags_all;
            acc_vxsat_q <= acc_vxsat_q | vxsat_all;
          end
          if (perm_start_next) perm_restart_q <= 1'b0;
          if (perm_op_q && perm_done && (pass_q < last_pass_q)) begin
            pass_q         <= pass_next;
            perm_restart_q <= 1'b1;
          end
          if (narrow_start_next) narrow_restart_q <= 1'b0;
          if (narrow_op_q && narrow_done) begin
            eng_vxsat_q <= eng_vxsat_q | {4'd0, narrow_vxsat};
            if (pass_q < last_pass_q) begin
              pass_q            <= pass_next;
              narrow_restart_q  <= 1'b1;
            end
          end
          if (widen_start_next) widen_restart_q <= 1'b0;
          if (widen_op_q && widen_done && (pass_q < last_pass_q)) begin
            pass_q           <= pass_next;
            widen_restart_q  <= 1'b1;
          end
        end

        // The mask's bytes: each lane's byte j is the mask's byte (bytes per lane)*lane + j.
        // The lanes finish at different times, so the bytes arrive in no particular order and
        // the buffer is what makes the order irrelevant.
        if (!(disp_valid_i && disp_ready_o)) begin
          for (int unsigned l = 0; l < N_LANES; l++) begin
            if (mask_blk_valid[l]) begin
              automatic int unsigned addr = int'(pass_q) * int'(mbytes_per_lane) * N_LANES +
                                            int'(mbytes_per_lane) * l + int'(mask_blk_idx[l]);
              automatic logic [7:0] pbits = packed_q[int'(addr)*8 +: 8];
              automatic logic [7:0] obits = old_packed_q[int'(addr)*8 +: 8];
              automatic logic [7:0] prebits;
              automatic logic [7:0] merged;
              for (int b = 0; b < 8; b++)
                prebits[b] = ((int'(addr) * 8 + b) < int'(vstart_q));
              // Active elements (v0 bit 1) carry the comparison result from the lane.  Inactive
              // elements of a masked comparison follow vma: mask-undisturbed keeps the old
              // destination mask bit, mask-agnostic writes a 1 (a legal agnostic value).
              if (instr_q[25]) merged = mask_blk_data[l];
              else             merged = (mask_blk_data[l] & pbits) |
                                        ((vma_q ? 8'hFF : obits) & ~pbits);
              // Prestart mask bits are undisturbed regardless of vma/vta and the mask.
              merged = (merged & ~prebits) | (obits & prebits);
              mbuf_q[addr*8 +: 8] <= merged;
              mbuf_vld_q[addr]    <= 1'b1;
            end
          end
          // The mask's write: one granule at a time into lane 0.
          if (mask_wr_fire) begin
            if (mgran_q == mask_last_gran) mask_done_q <= 1'b1;
            else                         mgran_q     <= mgran_q + 1'b1;
          end
        end

        if (done_now) begin
          done_valid_o  <= 1'b1;
          done_o.idx    <= idx_q;
          done_o.data   <= '0;
          // The lanes are started together and finish at different times, so the flags are the
          // sticky OR of every lane that ran: a faulted operation reports none, it did not
          // complete an arithmetic result.
          done_o.flags  <= fault_now ? 5'd0 :
                           (perm_op_q ? (writes_vreg_q ? perm_flags : 5'd0)
                                      : (acc_flags_q | flags_all));
          done_o.vxsat  <= fault_now ? 1'b0 :
                           (perm_op_q ? 1'b0 :
                            (narrow_op_q ? (|eng_vxsat_q || narrow_vxsat)
                                         : (acc_vxsat_q | vxsat_all)));
          done_o.fault   <= fault_now;
          // 2 = illegal instruction. The VFU's fault is always "this encoding is not an
          // operation the datapath can execute", and a unit that reports a fault without a
          // cause has it read as a page fault at retirement, which is the one thing a
          // decoder's fault must never look like. The matrix unit already says so.
          done_o.cause   <= fault_now ? 4'd2 : 4'd0;
          done_o.tval   <= fault_now ? {32'h0, instr_q} : '0;
          done_o.xid    <= xid_q;
          busy_q        <= 1'b0;
          lane_active_q <= '0;
          lane_done_q   <= '0;
          narrow_op_q   <= 1'b0;
          widen_op_q    <= 1'b0;
          narrow_restart_q <= 1'b0;
          widen_restart_q <= 1'b0;
          perm_op_q     <= 1'b0;
          perm_restart_q <= 1'b0;
          perf_q        <= perf_q + 32'd1;
        end
      end
    end
  end

  assign perf_done_o = perf_q;

  assign perf_mask_ops_o     = perf_mask_ops_q;
  assign perf_mask_hits_o    = perf_mask_hits_q;
  assign perf_mask_windows_o = perf_mask_windows_q;
  assign perf_mask_busy_o    = perf_mask_busy_q;
  assign perf_mask_inval_o   = perf_mask_inval_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      perf_mask_ops_q     <= '0;
      perf_mask_hits_q    <= '0;
      perf_mask_windows_q <= '0;
      perf_mask_busy_q    <= '0;
      perf_mask_inval_q   <= '0;
    end else begin
      if (disp_valid_i && disp_ready_o && need_fetch_now) begin
        perf_mask_ops_q <= perf_mask_ops_q + 32'd1;
        if (cache_hit_now) perf_mask_hits_q <= perf_mask_hits_q + 32'd1;
      end
      if ((|mk_drain_en_o) && mk_drain_gnt_i)
        perf_mask_windows_q <= perf_mask_windows_q + 32'd1;
      if (mask_fetch_q)
        perf_mask_busy_q <= perf_mask_busy_q + 32'd1;
      if (cache_inval)
        perf_mask_inval_q <= perf_mask_inval_q + 32'd1;
    end
  end

`ifndef SXRV_SYNTH
  // ---------------------------------------------------------------------------------------------
  // Simulation-only: how much of an operation's life is the walk and how much is the drain
  //
  // An operation ends when its last lane's result queue empties, not when its last element is
  // issued, so its lifetime is "walk" plus "drain". Section 15.96 measured 72 cycles a marginal
  // operation against a 64-cycle datapath and could not say which of the two the 8 belonged to.
  // These two counters answer that, and they cost nothing in synthesis because they are inside
  // `ifndef SXRV_SYNTH`. The testbench prints them as `vfu: walk / drain`.
  // ---------------------------------------------------------------------------------------------
  int unsigned sim_walk_cyc;    // cycles of an operation spent with a lane still walking
  int unsigned sim_drain_cyc;   // cycles of an operation spent with every lane done, waiting for done
  int unsigned sim_ops;         // completed operations

  logic sim_walking, sim_draining;
  assign sim_walking  = busy_q && !(&(lane_done_q | ~lane_active_q));
  assign sim_draining = busy_q && (&(lane_done_q | ~lane_active_q)) && !done_valid_o;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      sim_walk_cyc  <= 0;
      sim_drain_cyc <= 0;
      sim_ops       <= 0;
    end else if (done_now) begin
      sim_ops <= sim_ops + 1;
    end else begin
      if (sim_walking)  sim_walk_cyc  <= sim_walk_cyc + 1;
      if (sim_draining) sim_drain_cyc <= sim_drain_cyc + 1;
    end
  end
`endif
  always_comb begin
    perf_elems_o         = '0;
    perf_compute_o       = '0;
    perf_stall_o         = '0;
    perf_issued_granules_o = '0;
    perf_masked_elem_o   = '0;
    perf_tail_cycles_o   = '0;
    for (int unsigned l = 0; l < N_LANES; l++) begin
      perf_elems_o         += lane_elems[l];
      perf_compute_o       += lane_comp[l];
      perf_stall_o         += lane_stall[l];
      perf_issued_granules_o += lane_gran[l];
      perf_masked_elem_o   += lane_masked[l];
      perf_tail_cycles_o   += lane_tail[l];
    end
  end

  // Cross-lane engine attribution: an operation classified as a reduction or a
  // permutation holds the VFU busy from accept to completion, so counting those busy
  // cycles separates the cross-lane engine's cost from the per-lane walk counters.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      reduce_cycles_q <= '0;
      perm_cycles_q   <= '0;
    end else if (!flush_i && busy_q && op_supported_q && !rm_fault_q) begin
      if (sxrv_pkg::sxrv_is_reduction(instr_q))
        reduce_cycles_q <= reduce_cycles_q + 32'd1;
      if (sxrv_pkg::sxrv_is_permute(instr_q))
        perm_cycles_q <= perm_cycles_q + 32'd1;
    end
  end
  assign perf_reduce_cycles_o = reduce_cycles_q;
  assign perf_perm_cycles_o   = perm_cycles_q;
  assign perf_seg_reduce_cycles_o    = perm_perf_seg_reduce;
  assign perf_seg_broadcast_cycles_o = perm_perf_seg_broadcast;
  assign perf_layout_gather_cycles_o = perm_perf_layout_gather;
  assign perf_layout_slide_cycles_o  = perm_perf_layout_slide;
  assign perf_old_vd_fetch_cycles_o  = perm_perf_old_vd_fetch;
  assign perf_perm_source_wait_o     = perm_perf_source_wait;
  assign perf_perm_writeback_wait_o  = perm_perf_writeback_wait;

  // ---------------------------------------------------------------------------
  // Simulation checks
  // ---------------------------------------------------------------------------
`ifndef SXRV_SYNTH
  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni && !flush_i && done_valid_o && !fault_now) begin
      // No lane may still be working when the operation is declared complete.
      if (|lane_busy) $error("sxrv_vfu: completion while a lane is still busy");
      // A lane that was started must have contributed its elements.
      for (int unsigned l = 0; l < N_LANES; l++)
        if (lane_active_q[l] && !lane_done_q[l])
          $error("sxrv_vfu: lane %0d active but not done at completion", l);
    end
    if (rst_ni && !flush_i && disp_valid_i && disp_ready_o && !op_supported)
      $display("sxrv_vfu: faulting unsupported op (op=%0d instr=%h)",
               disp_req_i.op, disp_req_i.instr);
  end
  // synopsys translate_on
`endif

endmodule

`endif
