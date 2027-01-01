// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Cross-lane reduction and permutation engine for the VFU.
//
// The standard OP-V reduction and permutation instructions move data across the
// lane slices of a register group rather than applying the same element-wise
// operation in every lane.  This engine executes them sequentially over the
// lanes' shared SFU read / wr2 write port, one destination granule at a time,
// while the VFU runs one destination register pass per engine invocation.  The
// VFU's multi-pass machinery gives every register in an LMUL group its own
// groupscore start/finish lifetime, including groups of two, four and eight.
//
// Supported operations:
//   * integer single-width reductions (vredsum/and/or/xor/min/minu/max/maxu.vs)
//   * FP32 single-width reductions (vfredosum/usum/max/min.vs) through the
//     shared sxrv_sfu_reduce helper (SEW 64 FP reductions are refused precisely
//     by the VFU until a binary64 reduction leaf exists)
//   * vrgather.vv/vx/vi, vrgatherei16.vv
//   * vslideup.vx/vi, vslidedown.vx/vi, vslide1up.vx, vslide1down.vx
//   * vcompress.vm, viota.m, vid.v
//
// Tail/prestart/vma/vta are applied to each destination element exactly as the
// per-lane element policy does: tail-agnostic and mask-agnostic elements are
// written as all ones, tail-undisturbed / mask-undisturbed / prestart elements
// preserve the old destination.  The old destination is only read when at
// least one element needs preserving, matching the sequencer's reads_vd
// dependency contract.
//
// Masks are flat packed bit vectors (bit i is element i over the whole LMUL
// group), so per-pass permutations and single-pass reductions over a source
// group share one lookup.  VCOMPRESS/VIOTA mask-source registers are loaded
// across all physical lane slices of the register's VLEN-bit raw bit vector.

`ifndef SXRV_PERM_SV
`define SXRV_PERM_SV

module sxrv_perm #(
    parameter int unsigned N_LANES = sxrv_pkg::SIM_LANES,
    parameter int unsigned REGS    = sxrv_pkg::VRF_REGS,
    parameter int unsigned ELEMS   = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned EBITS   = sxrv_pkg::ELEN_BITS,
    parameter int unsigned MAX_EPG = sxrv_pkg::MAX_EPG
) (
    input  logic                                   clk_i,
    input  logic                                   rst_ni,
    input  logic                                   flush_i,
    input  logic                                   start_i,
    input  logic [31:0]                            instr_i,
    input  logic [63:0]                            vtype_i,
    input  logic [63:0]                            vl_i,
    input  logic [15:0]                            vstart_i,
    input  logic [63:0]                            scalar_i,
    input  logic [2:0]                             frm_i,
    input  logic [2:0]                             pass_i,
    input  sxrv_pkg::pr_group_t                    src1_g_i,
    input  sxrv_pkg::pr_group_t                    src2_g_i,
    input  sxrv_pkg::pr_group_t                    dst_g_i,
    input  sxrv_pkg::pr_group_t                    old_g_i,
    // Packed architectural mask bits for the whole vector (bit i is element i).
    // For LMUL>1 this spans group members as well as lanes, so a flat vector is the
    // only representation that works for both per-pass permutations and single-pass
    // reductions over the whole source group.
    input  logic [N_LANES*ELEMS*EBITS-1:0]        mask_bits_i,
    // Dedicated SFU read port (one lane/granule per request)
    output logic [N_LANES-1:0]                     rd_en_o,
    output logic [N_LANES-1:0][$clog2(REGS)-1:0]   rd_reg_o,
    output logic [N_LANES-1:0][$clog2(ELEMS)-1:0]  rd_elem_o,
    input  logic [N_LANES-1:0]                     rd_accept_i,
    input  logic [N_LANES-1:0]                     rd_valid_i,
    input  logic [N_LANES-1:0][EBITS-1:0]          rd_data_i,
    // Dedicated wr2 write port (one lane/granule per write)
    output logic [N_LANES-1:0]                     wr_en_o,
    output logic [N_LANES-1:0][$clog2(ELEMS)-1:0]  wr_elem_o,
    output logic [N_LANES-1:0][EBITS-1:0]          wr_data_o,
    output logic [N_LANES-1:0][EBITS/8-1:0]        wr_be_o,
    input  logic [N_LANES-1:0]                     wr_accept_i,
    output logic                                   busy_o,
    output logic                                   done_o,
    output logic [4:0]                             flags_o,
    // Performance attribution: split the cross-lane engine into operation phases.
    // These are engine-active state cycles (not VFU dispatch/retire cycles):
    //   seg reduce   - segment read/compare/FP-add states for XOP_SEGRED
    //   seg broadcast- segment broadcast write state (plus tail segment setup) for XOP_SEGRED
    //   layout gather- active cycles of vrgather.vv/vx/ei16
    //   layout slide - active cycles of vslideup/vslidedown/vslide1up/vslide1down
    //   old vd fetch - ST_READ_REQ/WAIT cycles reading the preserved old destination
    //   source wait  - ST_READ_REQ/WAIT cycles waiting for any non-old source fetch
    //   writeback wait- write states stalled because wr_accept was not granted
    output logic [31:0]                            perf_seg_reduce_o,
    output logic [31:0]                            perf_seg_broadcast_o,
    output logic [31:0]                            perf_layout_gather_o,
    output logic [31:0]                            perf_layout_slide_o,
    output logic [31:0]                            perf_old_vd_fetch_o,
    output logic [31:0]                            perf_source_wait_o,
    output logic [31:0]                            perf_writeback_wait_o
);

  import sxrv_pkg::*;

  localparam int unsigned LW      = (N_LANES > 1) ? $clog2(N_LANES) : 1;
  localparam int unsigned EW      = (ELEMS > 1) ? $clog2(ELEMS) : 1;
  localparam int unsigned RW      = (REGS > 1) ? $clog2(REGS) : 1;
  localparam int unsigned NG      = N_LANES * ELEMS;            // granules per register
  localparam int unsigned VLEN    = N_LANES * ELEMS * EBITS;    // bits per register
  localparam int unsigned MASK_BITS_L = N_LANES * ELEMS * EBITS; // full packed mask / register raw bits
  localparam int unsigned RLW     = (N_LANES > 1) ? $clog2(N_LANES) : 1;

  typedef enum logic [4:0] {
    ST_IDLE,
    ST_INIT,
    ST_MASK_REQ,
    ST_MASK_WAIT,
    ST_IOTA_PRE,
    ST_COMP_INIT,
    ST_COMP_ADV,
    ST_RED_SEED_REQ,
    ST_RED_SEED_WAIT,
    ST_RED_START,
    ST_RED_NEXT,
    ST_RED_ELEM_REQ,
    ST_RED_ELEM_WAIT,
    ST_RED_FEED,
    ST_RED_WAIT,
    ST_RED64_NEXT,
    ST_RED64_LAUNCH,
    ST_RED64_WAIT,
    ST_GRAN_START,
    ST_OLD_REQ,
    ST_OLD_WAIT,
    ST_SLOT,
    ST_READ_REQ,
    ST_READ_WAIT,
    ST_READ_HANDLE,
    ST_WRITE,
    ST_SEG_START,
    ST_SEG_FP_REQ,
    ST_SEG_FP_WAIT,
    ST_SEG_WR,
    ST_DONE
  } state_e;

  typedef enum logic [2:0] {
    RK_OLD,
    RK_MASK,
    RK_GATHER_IDX,
    RK_PERM_DATA,
    RK_RED_SEED,
    RK_RED_ELEM,
    RK_SEG_GRAN
  } rdkind_e;

  typedef struct packed {
    logic [LW-1:0] lane;
    logic [RW-1:0] reg_i;
    logic [EW-1:0] gran;
    logic [2:0]    sub;
  } addr_t;

  function automatic addr_t elem_addr(input logic [31:0] gidx,
                                       input sxrv_pkg::pr_group_t g,
                                       input int unsigned eew_shift);
    addr_t a;
    int unsigned epg, cap, reg_sz, member, loc, le, lane, gran, sub;
    begin
      epg    = 1 << eew_shift;
      cap    = int'(ELEMS) * epg;
      reg_sz = int'(N_LANES) * cap;
      member = int'(gidx) / reg_sz;
      loc    = int'(gidx) % reg_sz;
      lane   = loc / cap;
      le     = loc % cap;
      gran   = le / epg;
      sub    = le % epg;
      a.lane  = LW'(lane);
      a.reg_i = RW'(g.r[member]);
      a.gran  = EW'(gran);
      a.sub   = 3'(sub);
      return a;
    end
  endfunction

  function automatic logic [63:0] get_elem(input logic [63:0] gran,
                                           input logic [1:0] sew_shift,
                                           input logic [2:0] sub);
    logic [63:0] r;
    begin
      r = 64'd0;
      case (sew_shift)
        2'd0: r = gran;
        2'd1: r = {32'd0, gran[sub[0]*32 +: 32]};
        2'd2: r = {48'd0, gran[sub[1:0]*16 +: 16]};
        2'd3: r = {56'd0, gran[sub[2:0]*8 +: 8]};
      endcase
      return r;
    end
  endfunction

  function automatic logic [63:0] put_elem(input logic [63:0] gran,
                                           input logic [1:0] sew_shift,
                                           input logic [2:0] sub,
                                           input logic [63:0] val);
    logic [63:0] r;
    begin
      r = gran;
      case (sew_shift)
        2'd0: r = val;
        2'd1: r[sub[0]*32 +: 32] = val[31:0];
        2'd2: r[sub[1:0]*16 +: 16] = val[15:0];
        2'd3: r[sub[2:0]*8 +: 8] = val[7:0];
      endcase
      return r;
    end
  endfunction

  function automatic logic [63:0] f32_to_f64_bits(input logic [31:0] f);
    logic        sign;
    logic [7:0]  exp8;
    logic [22:0] man23;
    logic [63:0] d, shifted;
    int          msb;
    begin
      sign  = f[31];
      exp8  = f[30:23];
      man23 = f[22:0];
      if (exp8 == 8'hFF) begin
        d = {sign, 11'h7FF, man23, 29'h0};
      end else if (exp8 == 8'h00) begin
        if (man23 == 0) begin
          d = {sign, 63'h0};
        end else begin
          msb = 0;
          for (int i = 0; i < 23; i++) if (man23[i]) msb = i;
          shifted = {41'h0, man23} << (52 - msb);
          d = {sign, (11'(msb) + 11'd874), shifted[51:0]};
        end
      end else begin
        d = {sign, ({3'b0, exp8} + 11'd896), man23, 29'h0};
      end
      return d;
    end
  endfunction

  function automatic logic [63:0] red_extend(input logic [63:0] v,
                                             input logic signed_mode,
                                             input logic [1:0] sew_shift);
    begin
      case (sew_shift)
        2'd0: return v;
        2'd1: return signed_mode ? {{32{v[31]}}, v[31:0]} : {32'd0, v[31:0]};
        2'd2: return signed_mode ? {{48{v[15]}}, v[15:0]} : {48'd0, v[15:0]};
        default: return signed_mode ? {{56{v[7]}}, v[7:0]} : {56'd0, v[7:0]};
      endcase
    end
  endfunction

  function automatic logic [63:0] fp64_minmax(input logic is_max,
                                                input logic [63:0] a,
                                                input logic [63:0] b);
    logic a_nan, b_nan;
    logic [63:0] r;
    begin
      a_nan = (a[62:52] == 11'h7FF) && (a[51:0] != 52'd0);
      b_nan = (b[62:52] == 11'h7FF) && (b[51:0] != 52'd0);
      if (a_nan || b_nan) begin
        r = 64'h7FF8_0000_0000_0000;
      end else if (a[63] != b[63]) begin
        // Mixed signs: positive sorts above negative, including +0 > -0.
        if (is_max) r = a[63] ? b : a;
        else        r = a[63] ? a : b;
      end else if (a[62:0] == b[62:0]) begin
        r = a;
      end else if (is_max) begin
        r = ((a[62:0] > b[62:0]) ^ a[63]) ? a : b;
      end else begin
        r = ((a[62:0] < b[62:0]) ^ a[63]) ? a : b;
      end
      return r;
    end
  endfunction

  function automatic logic maskbit(input logic [MASK_BITS_L-1:0] bits,
                                   input logic [31:0] idx);
    begin
      if (int'(idx) < MASK_BITS_L) return bits[int'(idx)];
      else                         return 1'b0;
    end
  endfunction

  function automatic logic v0_mask_bit_func(
      input logic [MASK_BITS_L-1:0] bits,
      input logic [31:0] gidx);
    begin
      if (int'(gidx) < MASK_BITS_L) return bits[int'(gidx)];
      else                          return 1'b0;
    end
  endfunction

  state_e state_q;
  logic [31:0] instr_q;
  logic [63:0] vtype_q, vl_q, scalar_q;
  logic [2:0]  frm_q;
  logic [15:0] vstart_q;
  logic [2:0]  pass_q;
  sxrv_pkg::pr_group_t src1_g_q, src2_g_q, dst_g_q, old_g_q;
  cross_op_e op_q;

  logic [MASK_BITS_L-1:0] src_mask_q;
  logic [31:0] mask_load_idx_q, mask_load_cnt_q;
  logic [31:0] dg_q;
  logic [3:0]  slot_q;
  logic [63:0] gran_buf_q;
  logic [63:0] rd_data_q;

  logic [LW-1:0] req_lane_q;
  logic [RW-1:0] req_reg_q;
  logic [EW-1:0] req_elem_q;
  logic [2:0]    req_sub_q;
  rdkind_e       rd_kind_q;

  logic          red_dst_q;
  logic          red_any_active_q;
  logic [31:0]   red_d_q;
  logic [63:0]   red64_acc_q, red64_elem_q, red64_result_q;
  logic [4:0]    red64_flags_q;
  logic [63:0]   red_seed_raw_q;
  logic [63:0]   red_feed_raw_q;
  logic [63:0]   red_final_val_q;
  logic          red_feed_valid_q, red_feed_last_q;
  logic [4:0]    red_flags_q;

  logic [31:0]   iota_count_q, iota_scan_q;
  logic [31:0]   comp_scan_q, comp_skip_q;
  logic          comp_ready_q;

  // Segmented reduce + broadcast state.
  logic [31:0]   seg_q, seg_g_q;
  logic [31:0]   seg_acc_q;
  logic [63:0]   seg_fpair_q;
  logic [63:0]   seg_fp_a_q, seg_fp_b_q;
  logic [2:0]    seg_fp_fmt_q;
  logic          seg_final_q, seg_tail_q;
  logic [4:0]    seg_status_q;
  logic [31:0]   seg_total_c;
  logic          seg_fp_ready_unused;
  logic          seg_fp_valid_o;
  logic [63:0]   seg_fp_result_o;
  logic [4:0]    seg_fp_status_o;
  logic [31:0]   perf_seg_reduce_q, perf_seg_broadcast_q;
  logic [31:0]   perf_layout_gather_q, perf_layout_slide_q;
  logic [31:0]   perf_old_vd_fetch_q, perf_source_wait_q, perf_writeback_wait_q;

  // ---------------------------------------------------------------------------
  // Geometry and combinational helpers from the latched configuration
  // ---------------------------------------------------------------------------
  logic [1:0]  sew_shift_c, dst_sew_shift_c, slot_shift_c;
  logic [31:0] epg_num_c, dst_epg_c, slot_epg_c, cap_elems_c, reg_elems_c, pass_start_c;
  logic [63:0] arch_vlmax_c, sew_mask_c, dst_mask_c;
  logic [31:0] mask_load_cnt_c;
  logic        masked_c, vta_c, vma_c, need_old_c, altfmt_c;
  logic        red_wide_c;
  logic [31:0] slot_gidx_c;
  logic        is_fp_red_c, red_is_fp64_c, red_signed_c;
  logic [63:0] red_feed_data_c, red_seed_ext_c;

  always_comb begin
    sew_shift_c   = sxrv_vtype_epg_shift(vtype_q);
    epg_num_c     = 32'd1 << sew_shift_c;
    cap_elems_c   = 32'(ELEMS) << sew_shift_c;
    reg_elems_c   = 32'(N_LANES) * cap_elems_c;
    pass_start_c  = 32'(pass_q) * reg_elems_c;
    arch_vlmax_c  = sxrv_vtype_vlmax(vtype_q, VLEN);
    if (((arch_vlmax_c + 64'd63) >> 6) > 64'(N_LANES * ELEMS))
      mask_load_cnt_c = 32'(N_LANES * ELEMS);
    else
      mask_load_cnt_c = 32'((arch_vlmax_c + 64'd63) >> 6);
    case (sew_shift_c)
      2'd0: sew_mask_c = 64'hFFFF_FFFF_FFFF_FFFF;
      2'd1: sew_mask_c = 64'h0000_0000_FFFF_FFFF;
      2'd2: sew_mask_c = 64'h0000_0000_0000_FFFF;
      default: sew_mask_c = 64'h0000_0000_0000_00FF;
    endcase
    masked_c = !instr_q[25];
    vta_c    = vtype_q[6];
    vma_c    = vtype_q[7];
    altfmt_c = vtype_q[8];
    red_wide_c = ((op_q == XOP_RED_INT) || (op_q == XOP_RED_FP)) &&
                 sxrv_pkg::sxrv_is_widening_red(instr_q);
    dst_sew_shift_c = (red_wide_c && (sew_shift_c != 2'd0)) ?
                      (sew_shift_c - 2'd1) : sew_shift_c;
    dst_epg_c = 32'd1 << dst_sew_shift_c;
    case (dst_sew_shift_c)
      2'd0: dst_mask_c = 64'hFFFF_FFFF_FFFF_FFFF;
      2'd1: dst_mask_c = 64'h0000_0000_FFFF_FFFF;
      2'd2: dst_mask_c = 64'h0000_0000_0000_FFFF;
      default: dst_mask_c = 64'h0000_0000_0000_00FF;
    endcase
    if ((op_q == XOP_RED_INT) || (op_q == XOP_RED_FP))
      need_old_c = !vta_c;
    else if ((op_q == XOP_VSLIDEUP) || (op_q == XOP_VSLIDE1UP))
      need_old_c = 1'b1;
    else
      need_old_c = (!vta_c) || (vstart_q != 16'd0) || (masked_c && !vma_c);

    slot_shift_c = red_wide_c ? dst_sew_shift_c : sew_shift_c;
    slot_epg_c   = red_wide_c ? dst_epg_c : epg_num_c;
    slot_gidx_c = pass_start_c + 32'(dg_q) * slot_epg_c + 32'(slot_q);
    is_fp_red_c = (op_q == XOP_RED_FP);
    red_is_fp64_c = is_fp_red_c && (dst_sew_shift_c == 2'd0);
    red_signed_c = is_fp_red_c ? 1'b0 :
                   (red_wide_c ? (instr_q[31:26] == 6'h31) :
                    ((instr_q[31:26] == 6'h05) || (instr_q[31:26] == 6'h07)));
    if (is_fp_red_c) begin
      if (red_wide_c && (sew_shift_c == 2'd2))
        red_feed_data_c = {32'd0, altfmt_c ?
                           sxrv_pkg::sxrv_bf16_expand_f32(red_feed_raw_q[15:0]) :
                           sxrv_pkg::sxrv_f16_expand_f32(red_feed_raw_q[15:0])};
      else
        red_feed_data_c = {32'd0, red_feed_raw_q[31:0]};
    end else begin
      red_feed_data_c = red_extend(red_feed_raw_q, red_signed_c, sew_shift_c);
    end
    red_seed_ext_c  = is_fp_red_c ? {32'd0, red_seed_raw_q[31:0]}
                                  : red_extend(red_seed_raw_q, red_signed_c,
                                               dst_sew_shift_c);
    seg_total_c = (32'(NG) * epg_num_c) / 32'd8;
  end

  // ---------------------------------------------------------------------------
  // Reduction helper instances (integer 64-bit accumulation, FP32)
  // ---------------------------------------------------------------------------
  sxrv_sfu_pkg::sfu_red_op_e red_op_int_c, red_op_fp_c;
  always_comb begin
    case (instr_q[31:26])
      6'h00: red_op_int_c = sxrv_sfu_pkg::SFU_RED_REDSUM;
      6'h01: red_op_int_c = sxrv_sfu_pkg::SFU_RED_REDAND;
      6'h02: red_op_int_c = sxrv_sfu_pkg::SFU_RED_REDOR;
      6'h03: red_op_int_c = sxrv_sfu_pkg::SFU_RED_REDXOR;
      6'h04: red_op_int_c = sxrv_sfu_pkg::SFU_RED_REDMINU;
      6'h05: red_op_int_c = sxrv_sfu_pkg::SFU_RED_REDMIN;
      6'h06: red_op_int_c = sxrv_sfu_pkg::SFU_RED_REDMAXU;
      6'h07: red_op_int_c = sxrv_sfu_pkg::SFU_RED_REDMAX;
      default: red_op_int_c = sxrv_sfu_pkg::SFU_RED_REDSUM;
    endcase
    case (instr_q[31:26])
      6'h01, 6'h31: red_op_fp_c = sxrv_sfu_pkg::SFU_RED_FREDUSUM;
      6'h03, 6'h33: red_op_fp_c = sxrv_sfu_pkg::SFU_RED_FREDOSUM;
      6'h05: red_op_fp_c = sxrv_sfu_pkg::SFU_RED_FREDMIN;
      6'h07: red_op_fp_c = sxrv_sfu_pkg::SFU_RED_FREDMAX;
      default: red_op_fp_c = sxrv_sfu_pkg::SFU_RED_FREDUSUM;
    endcase
  end

  logic red_int_start, red_fp_start;
  logic red_int_valid, red_fp_valid;
  logic red_int_last, red_fp_last;
  logic [63:0] red_int_data;
  logic [31:0] red_fp_data;
  logic [RLW-1:0] red_lane_c;
  logic red_int_busy, red_int_done, red_fp_busy, red_fp_done;
  logic [63:0] red_int_result;
  logic [31:0] red_fp_result;
  logic [4:0]  red_fp_flags;

  always_comb begin
    red_int_start = (state_q == ST_RED_START) && !is_fp_red_c;
    red_fp_start  = (state_q == ST_RED_START) &&  is_fp_red_c;
    red_int_valid = (state_q == ST_RED_FEED) && red_feed_valid_q && !is_fp_red_c;
    red_fp_valid  = (state_q == ST_RED_FEED) && red_feed_valid_q &&  is_fp_red_c;
    red_int_last  = (state_q == ST_RED_FEED) && red_feed_last_q  && !is_fp_red_c;
    red_fp_last   = (state_q == ST_RED_FEED) && red_feed_last_q  &&  is_fp_red_c;
    red_int_data  = red_feed_data_c;
    red_fp_data   = red_feed_data_c[31:0];
    if (reg_elems_c != 0)
      red_lane_c = RLW'((int'(red_d_q) % int'(reg_elems_c)) / int'(cap_elems_c));
    else
      red_lane_c = '0;
  end

  logic [4:0] red_int_flags_unused;
  logic [N_LANES-1:0][63:0] red_int_parts_unused;
  logic [N_LANES-1:0] red_int_vld_unused;
  logic [N_LANES-1:0][31:0] red_fp_parts_unused;
  logic [N_LANES-1:0] red_fp_vld_unused;

  sxrv_sfu_reduce #(
      .N_LANES(N_LANES),
      .EW(64)
  ) u_red_int (
      .clk_i(clk_i), .rst_ni(rst_ni), .flush_i(flush_i),
      .start_i(red_int_start),
      .op_i(red_op_int_c),
      .seed_i(red_seed_ext_c),
      .elem_valid_i(red_int_valid),
      .elem_lane_i('0),
      .elem_data_i(red_int_data),
      .elem_last_i(red_int_last),
      .busy_o(red_int_busy),
      .done_o(red_int_done),
      .result_o(red_int_result),
      .flags_o(red_int_flags_unused),
      .lane_partial_o(red_int_parts_unused),
      .lane_valid_o(red_int_vld_unused)
  );

  sxrv_sfu_reduce #(
      .N_LANES(N_LANES),
      .EW(32)
  ) u_red_fp (
      .clk_i(clk_i), .rst_ni(rst_ni), .flush_i(flush_i),
      .start_i(red_fp_start),
      .op_i(red_op_fp_c),
      .seed_i(red_seed_ext_c[31:0]),
      .elem_valid_i(red_fp_valid),
      .elem_lane_i(red_lane_c),
      .elem_data_i(red_fp_data),
      .elem_last_i(red_fp_last),
      .busy_o(red_fp_busy),
      .done_o(red_fp_done),
      .result_o(red_fp_result),
      .flags_o(red_fp_flags),
      .lane_partial_o(red_fp_parts_unused),
      .lane_valid_o(red_fp_vld_unused)
  );

  // Segmented binary32 sum: one macro add per granule (packed fmt=2), then one scalar
  // horizontal add (fmt=1).  The engine issues one operation at a time and waits for it.
  sxrv_fp_macro #(.LATENCY(3)) u_seg_fp (
      .clk_i(clk_i), .rst_ni(rst_ni), .flush_i(flush_i),
      .valid_i(state_q == ST_SEG_FP_REQ), .ready_o(seg_fp_ready_unused),
      .op_i(2'b00), .fmt_i(seg_fp_fmt_q), .rm_i(frm_q),
      .a_i(seg_fp_a_q), .b_i(seg_fp_b_q), .c_i(64'd0),
      .valid_o(seg_fp_valid_o), .ready_i(1'b1),
      .result_o(seg_fp_result_o), .status_o(seg_fp_status_o)
  );

  // Binary64 reduction accumulator: one shared macro add per active element.
  // max/min are integer-ordered bit comparisons with canonical NaN propagation.
  logic        fp64_valid_i, fp64_ready_o, fp64_valid_o;
  logic [63:0] fp64_result_o;
  logic [4:0]  fp64_status_o;
  assign fp64_valid_i = (state_q == ST_RED64_LAUNCH);
  sxrv_fp_macro #(.LATENCY(3)) u_red64_fp (
      .clk_i(clk_i), .rst_ni(rst_ni), .flush_i(flush_i),
      .valid_i(fp64_valid_i), .ready_o(fp64_ready_o),
      .op_i(2'b00), .fmt_i(3'd0), .rm_i(frm_q),
      .a_i(red64_acc_q), .b_i(red64_elem_q), .c_i(64'd0),
      .valid_o(fp64_valid_o), .ready_i(1'b1),
      .result_o(fp64_result_o), .status_o(fp64_status_o)
  );

  logic red_done_c;
  assign red_done_c = is_fp_red_c ? red_fp_done : red_int_done;

  // ---------------------------------------------------------------------------
  // Read / write port drive
  // ---------------------------------------------------------------------------
  logic [LW-1:0] wr_lane_c;
  logic [EW-1:0] wr_gran_c;
  always_comb begin
    wr_lane_c = LW'(int'(dg_q) / int'(ELEMS));
    wr_gran_c = EW'(int'(dg_q) % int'(ELEMS));
  end

  always_comb begin
    rd_en_o   = '0;
    rd_reg_o  = '0;
    rd_elem_o = '0;
    wr_en_o   = '0;
    wr_elem_o = '0;
    wr_data_o = '0;
    wr_be_o   = '0;
    if (!flush_i) begin
      if (state_q == ST_READ_REQ) begin
        rd_en_o[req_lane_q]   = 1'b1;
        rd_reg_o[req_lane_q]  = req_reg_q;
        rd_elem_o[req_lane_q] = req_elem_q;
      end
      if ((state_q == ST_WRITE) || (state_q == ST_SEG_WR)) begin
        wr_en_o[wr_lane_c]   = 1'b1;
        wr_elem_o[wr_lane_c] = wr_gran_c;
        wr_data_o[wr_lane_c] = gran_buf_q;
        wr_be_o[wr_lane_c]   = {EBITS/8{1'b1}};
      end
    end
  end

  assign busy_o  = (state_q != ST_IDLE);
  assign done_o  = (state_q == ST_DONE) && !flush_i;
  assign flags_o = red_flags_q | seg_status_q;

  // ---------------------------------------------------------------------------
  // Performance attribution counters
  // ---------------------------------------------------------------------------
  // The counters accumulate from reset; a flush suppresses the increment on the
  // flush cycle but preserves the already-collected totals, matching the VFU's
  // reduce/permute busy-cycle counters.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      perf_seg_reduce_q    <= '0;
      perf_seg_broadcast_q <= '0;
      perf_layout_gather_q <= '0;
      perf_layout_slide_q  <= '0;
      perf_old_vd_fetch_q  <= '0;
      perf_source_wait_q   <= '0;
      perf_writeback_wait_q <= '0;
    end else if (!flush_i) begin
      if (op_q == XOP_SEGRED) begin
        if (state_q == ST_SEG_WR) begin
          perf_seg_broadcast_q <= perf_seg_broadcast_q + 32'd1;
        end else if (state_q == ST_SEG_START) begin
          if (seg_q < seg_total_c) begin
            if ((64'(seg_q) * 64'd8) >= vl_q)
              perf_seg_broadcast_q <= perf_seg_broadcast_q + 32'd1;
            else
              perf_seg_reduce_q <= perf_seg_reduce_q + 32'd1;
          end
        end else if ((state_q == ST_READ_REQ) || (state_q == ST_READ_WAIT) ||
                     (state_q == ST_READ_HANDLE) || (state_q == ST_SEG_FP_REQ) ||
                     (state_q == ST_SEG_FP_WAIT)) begin
          perf_seg_reduce_q <= perf_seg_reduce_q + 32'd1;
        end
      end
      if (((state_q == ST_READ_REQ) || (state_q == ST_READ_WAIT)) &&
          (rd_kind_q == RK_OLD))
        perf_old_vd_fetch_q <= perf_old_vd_fetch_q + 32'd1;
      if (((state_q == ST_READ_REQ) || (state_q == ST_READ_WAIT)) &&
          (rd_kind_q != RK_OLD))
        perf_source_wait_q <= perf_source_wait_q + 32'd1;
      if (((state_q == ST_WRITE) || (state_q == ST_SEG_WR)) &&
          !wr_accept_i[wr_lane_c])
        perf_writeback_wait_q <= perf_writeback_wait_q + 32'd1;
      if ((state_q != ST_IDLE) &&
          ((op_q == XOP_VRGATHER_VV) || (op_q == XOP_VRGATHER_SCAL) ||
           (op_q == XOP_VRGATHEREI16)))
        perf_layout_gather_q <= perf_layout_gather_q + 32'd1;
      if ((state_q != ST_IDLE) &&
          ((op_q == XOP_VSLIDEUP) || (op_q == XOP_VSLIDEDOWN) ||
           (op_q == XOP_VSLIDE1UP) || (op_q == XOP_VSLIDE1DOWN)))
        perf_layout_slide_q <= perf_layout_slide_q + 32'd1;
    end
  end

  assign perf_seg_reduce_o    = perf_seg_reduce_q;
  assign perf_seg_broadcast_o = perf_seg_broadcast_q;
  assign perf_layout_gather_o = perf_layout_gather_q;
  assign perf_layout_slide_o  = perf_layout_slide_q;
  assign perf_old_vd_fetch_o  = perf_old_vd_fetch_q;
  assign perf_source_wait_o   = perf_source_wait_q;
  assign perf_writeback_wait_o = perf_writeback_wait_q;

  // ---------------------------------------------------------------------------
  // Engine FSM
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q           <= ST_IDLE;
      instr_q           <= '0;
      vtype_q           <= '0;
      vl_q              <= '0;
      vstart_q          <= '0;
      scalar_q          <= '0;
      frm_q             <= '0;
      pass_q            <= '0;
      src1_g_q          <= '0;
      src2_g_q          <= '0;
      dst_g_q           <= '0;
      old_g_q           <= '0;
      op_q              <= XOP_NONE;
      src_mask_q        <= 0;
      mask_load_idx_q   <= '0;
      mask_load_cnt_q   <= '0;
      dg_q              <= '0;
      slot_q            <= '0;
      gran_buf_q        <= '0;
      rd_data_q         <= '0;
      req_lane_q        <= '0;
      req_reg_q         <= '0;
      req_elem_q        <= '0;
      req_sub_q         <= '0;
      rd_kind_q         <= RK_OLD;
      red_dst_q         <= 1'b0;
      red_any_active_q  <= 1'b0;
      red_d_q           <= '0;
      red64_acc_q       <= '0;
      red64_elem_q      <= '0;
      red64_result_q    <= '0;
      red64_flags_q     <= '0;
      red_seed_raw_q    <= '0;
      red_feed_raw_q    <= '0;
      red_final_val_q   <= '0;
      red_feed_valid_q  <= 1'b0;
      red_feed_last_q   <= 1'b0;
      red_flags_q       <= '0;
      iota_count_q      <= '0;
      iota_scan_q       <= '0;
      comp_scan_q       <= '0;
      comp_skip_q       <= '0;
      comp_ready_q      <= 1'b0;
      seg_q             <= '0;
      seg_g_q           <= '0;
      seg_acc_q         <= '0;
      seg_fpair_q       <= '0;
      seg_fp_a_q        <= '0;
      seg_fp_b_q        <= '0;
      seg_fp_fmt_q      <= 3'd1;
      seg_final_q       <= 1'b0;
      seg_tail_q        <= 1'b0;
      seg_status_q      <= '0;
    end else if (flush_i) begin
      state_q <= ST_IDLE;
      red_dst_q <= 1'b0;
      red_any_active_q <= 1'b0;
      red_feed_valid_q <= 1'b0;
      red_feed_last_q <= 1'b0;
      comp_ready_q <= 1'b0;
      seg_q <= '0;
      seg_g_q <= '0;
      seg_final_q <= 1'b0;
      seg_tail_q <= 1'b0;
    end else begin
      case (state_q)
        ST_IDLE: begin
          if (start_i) begin
            instr_q          <= instr_i;
            vtype_q          <= vtype_i;
            vl_q             <= vl_i;
            vstart_q         <= vstart_i;
            scalar_q         <= scalar_i;
            frm_q            <= frm_i;
            pass_q           <= pass_i;
            src1_g_q         <= src1_g_i;
            src2_g_q         <= src2_g_i;
            dst_g_q          <= dst_g_i;
            old_g_q          <= old_g_i;
            op_q             <= sxrv_cross_op(instr_i);
            src_mask_q       <= 0;
            mask_load_idx_q  <= '0;
            mask_load_cnt_q  <= '0;
            dg_q             <= '0;
            slot_q           <= '0;
            gran_buf_q       <= '0;
            red_dst_q        <= 1'b0;
            red_any_active_q <= 1'b0;
            red_d_q          <= '0;
            red_seed_raw_q   <= '0;
            red_feed_raw_q   <= '0;
            red_final_val_q  <= '0;
            red_flags_q      <= '0;
            iota_count_q     <= '0;
            iota_scan_q      <= '0;
            comp_scan_q      <= '0;
            comp_skip_q      <= '0;
            comp_ready_q     <= 1'b0;
            seg_q            <= '0;
            seg_g_q          <= '0;
            seg_acc_q        <= '0;
            seg_fpair_q      <= '0;
            seg_fp_a_q       <= '0;
            seg_fp_b_q       <= '0;
            seg_fp_fmt_q     <= 3'd1;
            seg_final_q      <= 1'b0;
            seg_tail_q       <= 1'b0;
            seg_status_q     <= '0;
            state_q          <= ST_INIT;
          end
        end

        ST_INIT: begin
          if ((vl_q == 64'd0) || (vstart_q >= vl_q[15:0])) begin
            // A legal no-op completes without touching the VRF.  VFU normally
            // suppresses the write allocation for this case, but the engine
            // remains honest if started directly by a unit bench.
            state_q <= ST_DONE;
          end else if ((op_q == XOP_RED_INT) || (op_q == XOP_RED_FP)) begin
            req_lane_q <= '0;
            req_reg_q  <= RW'(src1_g_q.r[0]);
            req_elem_q <= '0;
            req_sub_q  <= 3'd0;
            rd_kind_q  <= RK_RED_SEED;
            state_q    <= ST_READ_REQ;
          end else if ((op_q == XOP_VCOMPRESS) || (op_q == XOP_VIOTA)) begin
            mask_load_idx_q <= 32'd0;
            mask_load_cnt_q <= mask_load_cnt_c;
            req_lane_q <= '0;
            req_reg_q  <= RW'((op_q == XOP_VCOMPRESS) ? src1_g_q.r[0] : src2_g_q.r[0]);
            req_elem_q <= '0;
            req_sub_q  <= 3'd0;
            rd_kind_q  <= RK_MASK;
            state_q    <= ST_READ_REQ;
          end else if (op_q == XOP_SEGRED) begin
            seg_q    <= 32'd0;
            seg_g_q  <= 32'd0;
            dg_q     <= 32'd0;
            state_q  <= ST_SEG_START;
          end else begin
            dg_q    <= 32'd0;
            slot_q  <= 4'd0;
            state_q <= ST_GRAN_START;
          end
        end

        ST_IOTA_PRE: begin
          if (iota_scan_q >= pass_start_c) begin
            state_q <= ST_GRAN_START;
          end else begin
            if (maskbit(src_mask_q, iota_scan_q) &&
                (!masked_c || v0_mask_bit_func(mask_bits_i, iota_scan_q)))
              iota_count_q <= iota_count_q + 32'd1;
            iota_scan_q <= iota_scan_q + 32'd1;
          end
        end

        ST_COMP_INIT: begin
          if (comp_scan_q >= vl_q[31:0]) begin
            comp_ready_q <= 1'b0;
            dg_q         <= 32'd0;
            slot_q       <= 4'd0;
            state_q      <= ST_GRAN_START;
          end else if (maskbit(src_mask_q, comp_scan_q)) begin
            if (comp_skip_q == 32'd0) begin
              comp_ready_q <= 1'b1;
              dg_q         <= 32'd0;
              slot_q       <= 4'd0;
              state_q      <= ST_GRAN_START;
            end else begin
              comp_skip_q <= comp_skip_q - 32'd1;
              comp_scan_q <= comp_scan_q + 32'd1;
            end
          end else begin
            comp_scan_q <= comp_scan_q + 32'd1;
          end
        end

        ST_COMP_ADV: begin
          if (comp_scan_q >= vl_q[31:0]) begin
            comp_ready_q <= 1'b0;
            state_q      <= ST_SLOT;
          end else if (maskbit(src_mask_q, comp_scan_q)) begin
            comp_ready_q <= 1'b1;
            state_q      <= ST_SLOT;
          end else begin
            comp_scan_q <= comp_scan_q + 32'd1;
          end
        end

        ST_RED_START: begin
          red_d_q    <= 32'd0;
          red_any_active_q <= 1'b0;
          state_q    <= ST_RED_NEXT;
        end

        ST_RED_NEXT: begin
          if (red_d_q >= vl_q[31:0]) begin
            red_feed_valid_q <= 1'b0;
            red_feed_last_q  <= 1'b1;
            state_q          <= ST_RED_FEED;
          end else if (!masked_c ||
                       v0_mask_bit_func(mask_bits_i, red_d_q)) begin
            automatic addr_t a;
            a = elem_addr(red_d_q, src2_g_q, int'(sew_shift_c));
            req_lane_q <= a.lane;
            req_reg_q  <= a.reg_i;
            req_elem_q <= a.gran;
            req_sub_q  <= a.sub;
            rd_kind_q  <= RK_RED_ELEM;
            state_q    <= ST_READ_REQ;
          end else if (red_d_q == (vl_q[31:0] - 32'd1)) begin
            red_feed_valid_q <= 1'b0;
            red_feed_last_q  <= 1'b1;
            state_q          <= ST_RED_FEED;
          end else begin
            red_d_q <= red_d_q + 32'd1;
          end
        end

        ST_RED_FEED: begin
          if (red_feed_last_q) begin
            state_q <= ST_RED_WAIT;
          end else begin
            red_d_q <= red_d_q + 32'd1;
            state_q <= ST_RED_NEXT;
          end
        end

        ST_RED_WAIT: begin
          if (red_done_c) begin
            if (red_any_active_q) begin
              if (is_fp_red_c) begin
                red_final_val_q <= {32'd0, red_fp_result};
                red_flags_q     <= red_fp_flags;
              end else begin
                red_final_val_q <= red_int_result & dst_mask_c;
                red_flags_q     <= 5'd0;
              end
            end else begin
              red_final_val_q <= is_fp_red_c ? {32'd0, red_seed_raw_q[31:0]}
                                             : (red_seed_raw_q & dst_mask_c);
              red_flags_q <= 5'd0;
            end
            red_dst_q <= 1'b1;
            dg_q      <= 32'd0;
            slot_q    <= 4'd0;
            state_q   <= ST_GRAN_START;
          end
        end

        ST_RED64_NEXT: begin
          if (red_d_q >= vl_q[31:0]) begin
            red_final_val_q <= red64_acc_q;
            red_flags_q     <= red64_flags_q;
            red_dst_q       <= 1'b1;
            dg_q            <= 32'd0;
            slot_q          <= 4'd0;
            state_q         <= ST_GRAN_START;
          end else if (!masked_c ||
                       v0_mask_bit_func(mask_bits_i, red_d_q)) begin
            automatic addr_t a;
            a = elem_addr(red_d_q, src2_g_q, int'(sew_shift_c));
            req_lane_q <= a.lane;
            req_reg_q  <= a.reg_i;
            req_elem_q <= a.gran;
            req_sub_q  <= a.sub;
            rd_kind_q  <= RK_RED_ELEM;
            state_q    <= ST_READ_REQ;
          end else if (red_d_q == (vl_q[31:0] - 32'd1)) begin
            red_final_val_q <= red64_acc_q;
            red_flags_q     <= red64_flags_q;
            red_dst_q       <= 1'b1;
            dg_q            <= 32'd0;
            slot_q          <= 4'd0;
            state_q         <= ST_GRAN_START;
          end else begin
            red_d_q <= red_d_q + 32'd1;
          end
        end

        ST_RED64_LAUNCH: begin
          state_q <= ST_RED64_WAIT;
        end

        ST_RED64_WAIT: begin
          if (fp64_valid_o) begin
            red64_acc_q   <= fp64_result_o;
            red64_flags_q <= red64_flags_q | fp64_status_o;
            if (red_d_q == (vl_q[31:0] - 32'd1)) begin
              red_final_val_q <= fp64_result_o;
              red_flags_q     <= red64_flags_q | fp64_status_o;
              red_dst_q       <= 1'b1;
              dg_q            <= 32'd0;
              slot_q          <= 4'd0;
              state_q         <= ST_GRAN_START;
            end else begin
              red_d_q <= red_d_q + 32'd1;
              state_q <= ST_RED64_NEXT;
            end
          end
        end

        ST_GRAN_START: begin
          if (dg_q >= 32'(NG)) begin
            state_q <= ST_DONE;
          end else if (need_old_c) begin
            automatic int unsigned wl, wg;
            wl = int'(dg_q) / int'(ELEMS);
            wg = int'(dg_q) % int'(ELEMS);
            req_lane_q <= LW'(wl);
            req_reg_q  <= RW'(old_g_q.r[pass_q]);
            req_elem_q <= EW'(wg);
            req_sub_q  <= 3'd0;
            rd_kind_q  <= RK_OLD;
            state_q    <= ST_READ_REQ;
          end else begin
            gran_buf_q <= 64'd0;
            slot_q     <= 4'd0;
            state_q    <= ST_SLOT;
          end
        end

        ST_SLOT: begin
          if (slot_q >= slot_epg_c[3:0]) begin
            state_q <= ST_WRITE;
          end else if (red_dst_q) begin
            if (slot_gidx_c == 32'd0) begin
              gran_buf_q <= put_elem(gran_buf_q, slot_shift_c, slot_q[2:0], red_final_val_q);
              slot_q     <= slot_q + 4'd1;
              state_q    <= ST_SLOT;
            end else if (vta_c) begin
              gran_buf_q <= put_elem(gran_buf_q, slot_shift_c, slot_q[2:0], 64'hFFFF_FFFF_FFFF_FFFF);
              slot_q     <= slot_q + 4'd1;
              state_q    <= ST_SLOT;
            end else begin
              slot_q  <= slot_q + 4'd1;
              state_q <= ST_SLOT;
            end
          end else begin
            automatic logic prestart, tail, mactive;
            automatic logic nxt_read, nxt_direct, nxt_agn, nxt_keep, nxt_iota_inc;
            automatic logic [63:0] nxt_val, offset64, srcidx64;
            automatic addr_t nxt_addr;
            automatic rdkind_e nxt_kind;
            prestart = ({48'd0, vstart_q} > 64'(slot_gidx_c));
            tail     = (vl_q <= 64'(slot_gidx_c));
            mactive  = !masked_c ||
                       v0_mask_bit_func(mask_bits_i, slot_gidx_c);
            nxt_read = 1'b0;
            nxt_direct = 1'b0;
            nxt_agn = 1'b0;
            nxt_keep = 1'b0;
            nxt_iota_inc = 1'b0;
            nxt_val = 64'd0;
            offset64 = 64'd0;
            srcidx64 = 64'd0;
            nxt_addr = '0;
            nxt_kind = RK_PERM_DATA;

            if (prestart) begin
              nxt_keep = 1'b1;
            end else if (tail) begin
              if (vta_c) nxt_agn = 1'b1;
              else       nxt_keep = 1'b1;
            end else begin
              case (op_q)
                XOP_VRGATHER_VV, XOP_VRGATHEREI16: begin
                  if (!mactive) begin
                    if (vma_c) nxt_agn = 1'b1; else nxt_keep = 1'b1;
                  end else begin
                    nxt_addr = elem_addr(slot_gidx_c, src1_g_q,
                                         (op_q == XOP_VRGATHEREI16) ? 2 : int'(sew_shift_c));
                    nxt_kind = RK_GATHER_IDX;
                    nxt_read = 1'b1;
                  end
                end
                XOP_VRGATHER_SCAL: begin
                  if (!mactive) begin
                    if (vma_c) nxt_agn = 1'b1; else nxt_keep = 1'b1;
                  end else begin
                    if (instr_q[14:12] == F3_OPIVI)
                      nxt_val = {59'd0, instr_q[19:15]};
                    else
                      nxt_val = scalar_q;
                    if (nxt_val >= arch_vlmax_c) begin
                      nxt_val    = 64'd0;
                      nxt_direct = 1'b1;
                    end else begin
                      nxt_addr = elem_addr(nxt_val[31:0], src2_g_q, int'(sew_shift_c));
                      nxt_kind = RK_PERM_DATA;
                      nxt_read = 1'b1;
                    end
                  end
                end
                XOP_VSLIDEUP: begin
                  offset64 = (instr_q[14:12] == F3_OPIVI)
                           ? {59'd0, instr_q[19:15]} : scalar_q;
                  if (64'(slot_gidx_c) < offset64) begin
                    nxt_keep = 1'b1;
                  end else if (!mactive) begin
                    if (vma_c) nxt_agn = 1'b1; else nxt_keep = 1'b1;
                  end else begin
                    srcidx64 = 64'(slot_gidx_c) - offset64;
                    nxt_addr = elem_addr(srcidx64[31:0], src2_g_q, int'(sew_shift_c));
                    nxt_kind = RK_PERM_DATA;
                    nxt_read = 1'b1;
                  end
                end
                XOP_VSLIDEDOWN: begin
                  offset64 = (instr_q[14:12] == F3_OPIVI)
                           ? {59'd0, instr_q[19:15]} : scalar_q;
                  if (!mactive) begin
                    if (vma_c) nxt_agn = 1'b1; else nxt_keep = 1'b1;
                  end else begin
                    // Avoid 64-bit wrap for a maximal unsigned scalar offset:
                    // any offset >= (VLMAX - element index) is out of range.
                    if (offset64 >= (arch_vlmax_c - 64'(slot_gidx_c))) begin
                      nxt_val    = 64'd0;
                      nxt_direct = 1'b1;
                    end else begin
                      srcidx64 = 64'(slot_gidx_c) + offset64;
                      nxt_addr = elem_addr(srcidx64[31:0], src2_g_q, int'(sew_shift_c));
                      nxt_kind = RK_PERM_DATA;
                      nxt_read = 1'b1;
                    end
                  end
                end
                XOP_VSLIDE1UP: begin
                  if (!mactive) begin
                    if (vma_c) nxt_agn = 1'b1; else nxt_keep = 1'b1;
                  end else if (slot_gidx_c == 32'd0) begin
                    nxt_val    = scalar_q;
                    nxt_direct = 1'b1;
                  end else begin
                    srcidx64 = 64'(slot_gidx_c) - 64'd1;
                    nxt_addr = elem_addr(srcidx64[31:0], src2_g_q, int'(sew_shift_c));
                    nxt_kind = RK_PERM_DATA;
                    nxt_read = 1'b1;
                  end
                end
                XOP_VSLIDE1DOWN: begin
                  if (!mactive) begin
                    if (vma_c) nxt_agn = 1'b1; else nxt_keep = 1'b1;
                  end else if (64'(slot_gidx_c) == (vl_q - 64'd1)) begin
                    nxt_val    = scalar_q;
                    nxt_direct = 1'b1;
                  end else begin
                    srcidx64 = 64'(slot_gidx_c) + 64'd1;
                    if (srcidx64 >= arch_vlmax_c) begin
                      nxt_val    = 64'd0;
                      nxt_direct = 1'b1;
                    end else begin
                      nxt_addr = elem_addr(srcidx64[31:0], src2_g_q, int'(sew_shift_c));
                      nxt_kind = RK_PERM_DATA;
                      nxt_read = 1'b1;
                    end
                  end
                end
                XOP_VCOMPRESS: begin
                  if (!comp_ready_q) begin
                    if (vta_c) nxt_agn = 1'b1; else nxt_keep = 1'b1;
                  end else begin
                    nxt_addr = elem_addr(comp_scan_q, src2_g_q, int'(sew_shift_c));
                    nxt_kind = RK_PERM_DATA;
                    nxt_read = 1'b1;
                  end
                end
                XOP_VID: begin
                  if (!mactive) begin
                    if (vma_c) nxt_agn = 1'b1; else nxt_keep = 1'b1;
                  end else begin
                    nxt_val    = 64'(slot_gidx_c);
                    nxt_direct = 1'b1;
                  end
                end
                XOP_VIOTA: begin
                  if (!mactive) begin
                    if (vma_c) nxt_agn = 1'b1; else nxt_keep = 1'b1;
                  end else begin
                    nxt_val    = 64'(iota_count_q);
                    nxt_direct = 1'b1;
                    nxt_iota_inc = maskbit(src_mask_q, slot_gidx_c);
                  end
                end
                default: nxt_keep = 1'b1;
              endcase
            end

            if (nxt_read) begin
              req_lane_q <= nxt_addr.lane;
              req_reg_q  <= nxt_addr.reg_i;
              req_elem_q <= nxt_addr.gran;
              req_sub_q  <= nxt_addr.sub;
              rd_kind_q  <= nxt_kind;
              state_q    <= ST_READ_REQ;
            end else if (nxt_direct) begin
              gran_buf_q <= put_elem(gran_buf_q, sew_shift_c, slot_q[2:0], nxt_val);
              slot_q     <= slot_q + 4'd1;
              if (nxt_iota_inc) iota_count_q <= iota_count_q + 32'd1;
              state_q    <= ST_SLOT;
            end else if (nxt_agn) begin
              gran_buf_q <= put_elem(gran_buf_q, sew_shift_c, slot_q[2:0], 64'hFFFF_FFFF_FFFF_FFFF);
              slot_q     <= slot_q + 4'd1;
              state_q    <= ST_SLOT;
            end else begin
              slot_q  <= slot_q + 4'd1;
              state_q <= ST_SLOT;
            end
          end
        end

        ST_READ_REQ: begin
          if (rd_accept_i[req_lane_q]) state_q <= ST_READ_WAIT;
        end

        ST_READ_WAIT: begin
          if (rd_valid_i[req_lane_q]) begin
            rd_data_q <= rd_data_i[req_lane_q];
            state_q   <= ST_READ_HANDLE;
          end
        end

        ST_READ_HANDLE: begin
          automatic addr_t a;
          case (rd_kind_q)
            RK_OLD: begin
              gran_buf_q <= rd_data_q;
              slot_q     <= 4'd0;
              state_q    <= ST_SLOT;
            end
            RK_MASK: begin
              src_mask_q[int'(mask_load_idx_q)*64 +: 64] <= rd_data_q;
              if ((mask_load_idx_q + 32'd1) < mask_load_cnt_q) begin
                automatic int unsigned nw = int'(mask_load_idx_q) + 1;
                mask_load_idx_q <= 32'(nw);
                req_lane_q      <= LW'(nw / ELEMS);
                req_elem_q      <= EW'(nw % ELEMS);
                state_q         <= ST_READ_REQ;
              end else if (op_q == XOP_VIOTA) begin
                iota_count_q <= 32'd0;
                iota_scan_q  <= 32'd0;
                if (pass_start_c != 32'd0) begin
                  state_q <= ST_IOTA_PRE;
                end else begin
                  dg_q    <= 32'd0;
                  slot_q  <= 4'd0;
                  state_q <= ST_GRAN_START;
                end
              end else if (op_q == XOP_VCOMPRESS) begin
                comp_scan_q  <= 32'd0;
                comp_skip_q  <= pass_start_c;
                comp_ready_q <= 1'b0;
                state_q      <= ST_COMP_INIT;
              end else begin
                dg_q    <= 32'd0;
                slot_q  <= 4'd0;
                state_q <= ST_GRAN_START;
              end
            end
            RK_GATHER_IDX: begin
              automatic logic [63:0] idxval;
              if (op_q == XOP_VRGATHEREI16)
                idxval = get_elem(rd_data_q, 2'd2, req_sub_q);
              else
                idxval = get_elem(rd_data_q, sew_shift_c, req_sub_q);
              if (idxval >= arch_vlmax_c) begin
                gran_buf_q <= put_elem(gran_buf_q, sew_shift_c, slot_q[2:0], 64'd0);
                slot_q     <= slot_q + 4'd1;
                state_q    <= ST_SLOT;
              end else begin
                a = elem_addr(idxval[31:0], src2_g_q, int'(sew_shift_c));
                req_lane_q <= a.lane;
                req_reg_q  <= a.reg_i;
                req_elem_q <= a.gran;
                req_sub_q  <= a.sub;
                rd_kind_q  <= RK_PERM_DATA;
                state_q    <= ST_READ_REQ;
              end
            end
            RK_PERM_DATA: begin
              automatic logic [63:0] dval;
              dval = get_elem(rd_data_q, sew_shift_c, req_sub_q);
              gran_buf_q <= put_elem(gran_buf_q, sew_shift_c, slot_q[2:0], dval);
              slot_q     <= slot_q + 4'd1;
              if (op_q == XOP_VCOMPRESS) begin
                comp_scan_q <= comp_scan_q + 32'd1;
                state_q     <= ST_COMP_ADV;
              end else begin
                state_q <= ST_SLOT;
              end
            end
            RK_SEG_GRAN: begin
              if (instr_q[31:26] == F6_SEGMAXU) begin
                automatic logic [31:0] e0, e1, m;
                e0 = rd_data_q[31:0];
                e1 = rd_data_q[63:32];
                m  = seg_acc_q;
                if (e0 > m) m = e0;
                if (e1 > m) m = e1;
                seg_acc_q <= m;
                if (seg_g_q == 32'd3) begin
                  gran_buf_q <= {m, m};
                  dg_q       <= seg_q * 32'd4;
                  seg_g_q    <= 32'd0;
                  state_q    <= ST_SEG_WR;
                end else begin
                  seg_g_q <= seg_g_q + 32'd1;
                  dg_q    <= seg_q * 32'd4 + seg_g_q + 32'd1;
                  req_lane_q <= LW'((seg_q * 32'd4 + seg_g_q + 32'd1) / 32'(ELEMS));
                  req_elem_q <= EW'((seg_q * 32'd4 + seg_g_q + 32'd1) % 32'(ELEMS));
                  req_reg_q  <= RW'(src2_g_q.r[0]);
                  req_sub_q  <= 3'd0;
                  rd_kind_q  <= RK_SEG_GRAN;
                  state_q    <= ST_READ_REQ;
                end
              end else begin
                // FP32 sum: add the two packed elements of this granule to the partial pair.
                seg_fp_a_q   <= seg_fpair_q;
                seg_fp_b_q   <= rd_data_q;
                seg_fp_fmt_q <= 3'd2;
                seg_final_q  <= 1'b0;
                state_q      <= ST_SEG_FP_REQ;
              end
            end
            RK_RED_SEED: begin
              if (red_is_fp64_c) begin
                red64_acc_q      <= get_elem(rd_data_q, dst_sew_shift_c, 3'd0);
                red64_flags_q    <= 5'd0;
                red_d_q          <= 32'd0;
                red_any_active_q <= 1'b0;
                state_q          <= ST_RED64_NEXT;
              end else begin
                red_seed_raw_q   <= get_elem(rd_data_q, dst_sew_shift_c, 3'd0);
                red_d_q          <= 32'd0;
                red_any_active_q <= 1'b0;
                state_q          <= ST_RED_START;
              end
            end
            RK_RED_ELEM: begin
              if (red_is_fp64_c) begin
                automatic logic [63:0] elem64;
                if (red_wide_c && is_fp_red_c)
                  elem64 = f32_to_f64_bits(get_elem(rd_data_q, sew_shift_c, req_sub_q)[31:0]);
                else
                  elem64 = get_elem(rd_data_q, sew_shift_c, req_sub_q);
                red64_elem_q     <= elem64;
                red_any_active_q <= 1'b1;
                if ((instr_q[31:26] == 6'h05) || (instr_q[31:26] == 6'h07)) begin
                  red64_acc_q <= fp64_minmax((instr_q[31:26] == 6'h07),
                                             red64_acc_q, elem64);
                  if (red_d_q == (vl_q[31:0] - 32'd1)) begin
                    red_final_val_q <= fp64_minmax((instr_q[31:26] == 6'h07),
                                                   red64_acc_q, elem64);
                    red_flags_q     <= red64_flags_q;
                    red_dst_q       <= 1'b1;
                    dg_q            <= 32'd0;
                    slot_q          <= 4'd0;
                    state_q         <= ST_GRAN_START;
                  end else begin
                    red_d_q <= red_d_q + 32'd1;
                    state_q <= ST_RED64_NEXT;
                  end
                end else begin
                  state_q <= ST_RED64_LAUNCH;
                end
              end else begin
                red_feed_raw_q   <= get_elem(rd_data_q, sew_shift_c, req_sub_q);
                red_feed_valid_q <= 1'b1;
                red_feed_last_q  <= (64'(red_d_q) == (vl_q - 64'd1));
                red_any_active_q <= 1'b1;
                state_q          <= ST_RED_FEED;
              end
            end
            default: state_q <= ST_IDLE;
          endcase
        end

        ST_WRITE: begin
          if (wr_accept_i[wr_lane_c]) begin
            if ((dg_q + 32'd1) >= 32'(NG)) begin
              state_q <= ST_DONE;
            end else begin
              dg_q    <= dg_q + 32'd1;
              state_q <= ST_GRAN_START;
            end
          end
        end

        ST_SEG_START: begin
          if (seg_q >= seg_total_c) begin
            state_q <= ST_DONE;
          end else begin
            dg_q    <= seg_q * 32'd4;
            seg_g_q <= 32'd0;
            if ((64'(seg_q) * 64'd8) >= vl_q) begin
              // Tail segment: agnostic ones for every element of the segment.
              seg_tail_q <= 1'b1;
              gran_buf_q <= 64'hFFFF_FFFF_FFFF_FFFF;
              state_q    <= ST_SEG_WR;
            end else begin
              seg_tail_q <= 1'b0;
              seg_acc_q  <= 32'd0;
              seg_fpair_q <= 64'd0;
              req_lane_q <= LW'((seg_q * 32'd4) / 32'(ELEMS));
              req_elem_q <= EW'((seg_q * 32'd4) % 32'(ELEMS));
              req_reg_q  <= RW'(src2_g_q.r[0]);
              req_sub_q  <= 3'd0;
              rd_kind_q  <= RK_SEG_GRAN;
              state_q    <= ST_READ_REQ;
            end
          end
        end

        ST_SEG_FP_REQ: begin
          state_q <= ST_SEG_FP_WAIT;
        end

        ST_SEG_FP_WAIT: begin
          if (seg_fp_valid_o) begin
            seg_status_q <= seg_status_q | seg_fp_status_o;
            if (!seg_final_q) begin
              seg_fpair_q <= seg_fp_result_o;
              if (seg_g_q == 32'd3) begin
                // Horizontal add of the two packed partial sums.
                seg_fp_a_q   <= {32'd0, seg_fp_result_o[31:0]};
                seg_fp_b_q   <= {32'd0, seg_fp_result_o[63:32]};
                seg_fp_fmt_q <= 3'd1;
                seg_final_q  <= 1'b1;
                state_q      <= ST_SEG_FP_REQ;
              end else begin
                seg_g_q <= seg_g_q + 32'd1;
                dg_q    <= seg_q * 32'd4 + seg_g_q + 32'd1;
                req_lane_q <= LW'((seg_q * 32'd4 + seg_g_q + 32'd1) / 32'(ELEMS));
                req_elem_q <= EW'((seg_q * 32'd4 + seg_g_q + 32'd1) % 32'(ELEMS));
                req_reg_q  <= RW'(src2_g_q.r[0]);
                req_sub_q  <= 3'd0;
                rd_kind_q  <= RK_SEG_GRAN;
                state_q    <= ST_READ_REQ;
              end
            end else begin
              gran_buf_q <= {seg_fp_result_o[31:0], seg_fp_result_o[31:0]};
              dg_q       <= seg_q * 32'd4;
              seg_g_q    <= 32'd0;
              state_q    <= ST_SEG_WR;
            end
          end
        end

        ST_SEG_WR: begin
          if (wr_accept_i[wr_lane_c]) begin
            if (seg_g_q == 32'd3) begin
              if ((seg_q + 32'd1) >= seg_total_c) begin
                state_q <= ST_DONE;
              end else begin
                seg_q   <= seg_q + 32'd1;
                seg_g_q <= 32'd0;
                state_q <= ST_SEG_START;
              end
            end else begin
              seg_g_q <= seg_g_q + 32'd1;
              dg_q    <= dg_q + 32'd1;
            end
          end
        end

        ST_DONE: begin
          state_q <= ST_IDLE;
        end

        default: state_q <= ST_IDLE;
      endcase
    end
  end

  // read side of the reduction helpers is driven through the shared read port
  // above; the unused request-only states are kept for readability and no
  // other drivers exist for these signals.
  logic unused_ok;
  assign unused_ok = &{1'b0, red_int_busy, red_fp_busy, mask_load_cnt_q,
                       dst_g_q.r, src_mask_q, red_int_flags_unused,
                       red_int_parts_unused, red_int_vld_unused,
                       red_fp_parts_unused, red_fp_vld_unused, fp64_ready_o,
                       seg_fp_ready_unused, seg_tail_q, seg_fpair_q};

endmodule

`endif
