// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// FP8 conversion engine: the flat byte-stream transform shared by the six
// custom-2 FP8 conversion instructions (widen FP8 -> f16/bf16/f32, narrow
// f32/f16/bf16 -> FP8).
//
// Geometry.  The whole vector register is a flat byte stream: input element i
// sits at byte i*W_in and output element i at byte i*W_out, which is exactly
// what a memory round-trip at the two widths would produce.  Granule g of the
// register file (8 bytes) lives in lane g/ELEMS at lane-local index g%ELEMS;
// processing output granule y = 0..ceil(vl*W_out/8)-1 walks the output byte
// stream in order and pulls input bytes sequentially into a 64-byte ring FIFO.
// Only input granules below ceil(vl*W_in/8) are ever read.
//
// The engine owns no operand collector: it uses each lane's dedicated SFU
// read port and SFU write port (wr2) through the mux in sxrv_lane, and its
// read requests carry the same groupscore source-readiness query as the SFU
// lane engine, so cross-instruction RAW dependencies are preserved.
//
// Narrowing fuses the x * inv_scale multiply in binary32 RNE (one packed
// pair per fp macro operation, using sxrv_fp_macro so both the behavioural and
// the cvfpu/FPnew builds are supported) and then narrows with the validated
// sxrv_f32_to_fp8 helper.  Per-element {NV,NX} are ORed into flags_o.
//
// Tail policy for unmasked, vstart=0 conversions mirrors the original engine:
// vta=1 writes only the output granules that contain active elements,
// zero-filling inactive element slots inside the last written granule; vta=0
// also merges the old accumulator bytes into inactive slots of the last partial
// granule and copies every remaining destination granule from pr_acc.  Masked
// (vm=0) or nonzero-vstart conversions use sxrv_elem_policy per output granule
// with the packed v0 mask supplied by the SFU controller: computed slots carry
// converted bytes, prestart / mask-undisturbed / tail-undisturbed slots keep
// the old destination bytes, and masked-agnostic or tail-agnostic slots are
// written as all ones, with byte enables carrying the per-slot write policy.
// Flags are gated to computed elements only.

`ifndef SXRV_CVT_SV
`define SXRV_CVT_SV

module sxrv_cvt #(
    parameter int unsigned N_LANES = sxrv_pkg::SIM_LANES,
    parameter int unsigned REGS    = sxrv_pkg::VRF_REGS,
    parameter int unsigned ELEMS   = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned EBITS   = sxrv_pkg::ELEN_BITS
) (
    input  logic                              clk_i,
    input  logic                              rst_ni,
    input  logic                              flush_i,
    // Start descriptor (one cycle) from the SFU controller sideband.
    input  logic                              start_i,
    input  sxrv_sfu_pkg::sfu_op_e             op_i,
    input  logic [63:0]                       vl_i,
    input  logic [31:0]                       scalar_i,    // inv_scale binary32
    input  logic                              altfmt_i,    // 1 = E5M2, 0 = E4M3
    input  logic                              vta_i,
    input  logic                              vma_i,
    input  logic                              mask_en_i,
    input  logic [15:0]                       vstart_i,
    input  logic [32*N_LANES*ELEMS-1:0]       mask_bits_i,
    input  sxrv_pkg::pr_group_t               src_g_i,
    input  logic [2:0]                        pass_i,
    input  logic [sxrv_pkg::PR_BITS-1:0]      dst_pr_i,
    input  logic [sxrv_pkg::PR_BITS-1:0]      acc_pr_i,
    // Per-lane VRF read port (SFU dedicated port)
    output logic [N_LANES-1:0]                              rd_en_o,
    output logic [N_LANES-1:0][$clog2(REGS)-1:0]            rd_reg_o,
    output logic [N_LANES-1:0][$clog2(ELEMS)-1:0]           rd_elem_o,
    input  logic [N_LANES-1:0]                              rd_accept_i,
    input  logic [N_LANES-1:0]                              rd_valid_i,
    input  logic [N_LANES-1:0][EBITS-1:0]                   rd_data_i,
    // Per-lane VRF write port (SFU wr2 port)
    output logic [N_LANES-1:0]                              wr_en_o,
    output logic [N_LANES-1:0][$clog2(ELEMS)-1:0]           wr_elem_o,
    output logic [N_LANES-1:0][EBITS-1:0]                   wr_data_o,
    output logic [N_LANES-1:0][EBITS/8-1:0]                 wr_be_o,
    input  logic [N_LANES-1:0]                              wr_accept_i,
    // Per-lane FP macro for the narrowing multiply
    output logic                              fp_valid_o,
    output logic [1:0]                        fp_op_o,
    output logic [2:0]                        fp_fmt_o,
    output logic [63:0]                       fp_a_o,
    output logic [63:0]                       fp_b_o,
    output logic [63:0]                       fp_c_o,
    input  logic                              fp_ready_i,
    input  logic                              fp_valid_i,
    input  logic [63:0]                       fp_result_i,
    input  logic [4:0]                        fp_status_i,
    // Status to controller / lanes
    output logic                              busy_o,
    output logic [N_LANES-1:0]                lane_done_o,
    output logic [4:0]                        flags_o
);

  import sxrv_sfu_pkg::*;

  localparam int unsigned NG   = N_LANES * ELEMS;
  localparam int unsigned GW   = $clog2(NG + 1);
  // A conversion pass writes one destination register but may consume up to
  // four source registers' worth of granules (SEW32 narrowing).  Fetch and
  // total-input counters are sized for the whole source group window, not for
  // a single register's granule count.
  localparam int unsigned FW   = $clog2(8 * NG + 1);
  localparam int unsigned EW   = $clog2(ELEMS);
  localparam int unsigned RW   = $clog2(REGS);
  localparam int unsigned LW   = (N_LANES > 1) ? $clog2(N_LANES) : 1;
  localparam int unsigned BE_W = EBITS / 8;
  localparam int unsigned MASK_BITS = 32 * N_LANES * ELEMS;
  localparam int unsigned POL_CW = $clog2(8 * ELEMS + 1);

  typedef enum logic [3:0] {
    C_IDLE        = 4'd0,
    C_NEED        = 4'd1,
    C_FETCH_REQ   = 4'd2,
    C_FETCH_DATA  = 4'd3,
    C_PAIR_REQ    = 4'd4,
    C_PAIR_WAIT   = 4'd5,
    C_CHECK_ACC   = 4'd6,
    C_ACC_REQ     = 4'd7,
    C_ACC_DATA    = 4'd8,
    C_WRITE       = 4'd9,
    C_TAIL_REQ    = 4'd10,
    C_TAIL_DATA   = 4'd11,
    C_TAIL_WRITE  = 4'd12,
    C_DONE        = 4'd13
  } state_e;

  state_e              state_q;
  sfu_op_e             op_q;
  logic [63:0]         vl_q;
  logic [31:0]         inv_scale_q;
  logic                e5m2_q;
  logic                vta_q, vma_q, masked_q;
  logic [15:0]         vstart_q;
  sxrv_pkg::pr_group_t src_g_q;
  logic [2:0]          cpass_q;
  logic [sxrv_pkg::PR_BITS-1:0] dst_pr_q, acc_pr_q;
  logic [4:0]          flags_q;
  logic [GW-1:0]       y_q;
  logic [FW-1:0]       fetch_g_q;
  logic [5:0]          in_head_q;
  logic [6:0]          in_cnt_q;
  logic [7:0]          in_buf_q [0:63];
  logic [63:0]         out_gran_q;
  logic [63:0]         acc_data_q;
  logic [2:0]          p_q;

  // ---------------------------------------------------------------------------
  // Operation geometry from op_q
  // ---------------------------------------------------------------------------
  logic [2:0] win_c, wout_c;
  logic [3:0] epg_c;
  logic       is_narrow_c, is_widen_c;
  always_comb begin
    win_c       = 3'd1;
    wout_c      = 3'd1;
    epg_c       = 4'd8;
    is_narrow_c = 1'b0;
    is_widen_c  = 1'b0;
    case (op_q)
      SFU_CVTW_F16, SFU_CVTW_BF16: begin
        win_c = 3'd1; wout_c = 3'd2; epg_c = 4'd4; is_widen_c = 1'b1;
      end
      SFU_CVTW_F32: begin
        win_c = 3'd1; wout_c = 3'd4; epg_c = 4'd2; is_widen_c = 1'b1;
      end
      SFU_CVTN_F32: begin
        win_c = 3'd4; wout_c = 3'd1; epg_c = 4'd8; is_narrow_c = 1'b1;
      end
      SFU_CVTN_F16, SFU_CVTN_BF16: begin
        win_c = 3'd2; wout_c = 3'd1; epg_c = 4'd8; is_narrow_c = 1'b1;
      end
      default: ;
    endcase
  end

  // Granule counts for the whole vector (never more than NG for legal vl).
  logic [FW-1:0] gin_c;
  logic [GW-1:0] gout_c;
  always_comb begin
    logic [63:0] gin64, gout64;
    gin64  = (vl_q * 64'(win_c) + 64'd7) >> 3;
    gout64 = (vl_q * 64'(wout_c) + 64'd7) >> 3;
    gin_c  = FW'(gin64);
    gout_c = GW'(gout64);
  end

  // Active output elements in the current output granule y_q.
  logic [3:0] active_c;
  logic [5:0] needed_c;
  always_comb begin
    logic [63:0] base_e, rem;
    base_e = 64'(y_q) * 64'(epg_c);
    rem    = 64'd0;
    if (vl_q <= base_e) begin
      active_c = 4'd0;
    end else begin
      rem = vl_q - base_e;
      active_c = (rem > 64'(epg_c)) ? epg_c : 4'(rem);
    end
    needed_c = 6'(active_c) * 6'(win_c);
  end

  // Per-element output policy: uses the shared elem_policy leaf so masked
  // conversions, prestart, tail and vma/vta match the lanes and narrow/widen.
  logic [1:0] epg_shift_c;
  always_comb begin
    case (wout_c)
      3'd2:    epg_shift_c = 2'd2; // 4 x 16-bit elements per granule
      3'd4:    epg_shift_c = 2'd1; // 2 x 32-bit elements per granule
      default: epg_shift_c = 2'd3; // 8 x FP8 elements per granule
    endcase
  end
  logic [EW-1:0] gran_idx_c;
  logic [POL_CW-1:0] compute_lane_c, vstart_lane_c;
  logic [7:0] mask_gran_c;
  logic [7:0] pol_prestart, pol_active, pol_tail, pol_masked;
  logic [7:0] pol_computed, pol_preserve, pol_agnostic, pol_write;
  logic [7:0] pol_byte_en, pol_comp_bytes, pol_agn_bytes, pol_agn_ext;
  always_comb begin
    int unsigned elems_lane, lane_i, pass_epr, gidx;
    logic [63:0] lane_base, pass_base, vs_g, rem;
    elems_lane = ELEMS << int'(epg_shift_c);
    pass_epr   = NG << int'(epg_shift_c);
    lane_i     = int'(y_q) / ELEMS;
    pass_base  = 64'(int'(cpass_q)) * 64'(pass_epr);
    lane_base  = 64'(lane_i) * 64'(elems_lane);
    rem        = 64'd0;
    gidx       = 0;
    if (vl_q > lane_base) begin
      rem = vl_q - lane_base;
      compute_lane_c = (rem > 64'(elems_lane)) ? POL_CW'(elems_lane) : POL_CW'(rem);
    end else begin
      compute_lane_c = '0;
    end
    vs_g = 64'(vstart_q);
    if (vs_g > (pass_base + lane_base)) begin
      rem = vs_g - pass_base - lane_base;
      vstart_lane_c = (rem > 64'(elems_lane)) ? POL_CW'(elems_lane) : POL_CW'(rem);
    end else begin
      vstart_lane_c = '0;
    end
    gran_idx_c = EW'(int'(y_q) % ELEMS);
    mask_gran_c = '0;
    for (int unsigned sl = 0; sl < 8; sl++) begin
      gidx = int'(cpass_q) * pass_epr + int'(y_q) * int'(epg_c) + sl;
      if ((sl < int'(epg_c)) && masked_q && (gidx < MASK_BITS) && (sl < 8))
        mask_gran_c[sl] = mask_bits_i[gidx];
    end
  end
  sxrv_elem_policy #(
      .MAX_EPG (8),
      .GRAN_W  (EW),
      .COUNT_W (POL_CW)
  ) u_pol (
      .epg_shift_i        (epg_shift_c),
      .gran_i             (gran_idx_c),
      .compute_i          (compute_lane_c),
      .vstart_i           (vstart_lane_c),
      .vta_i              (vta_q),
      .vma_i              (vma_q),
      .mask_en_i          (masked_q),
      .mask_i             (mask_gran_c),
      .prestart_o         (pol_prestart),
      .active_o           (pol_active),
      .tail_o             (pol_tail),
      .masked_o           (pol_masked),
      .computed_o         (pol_computed),
      .preserve_o         (pol_preserve),
      .agnostic_o         (pol_agnostic),
      .write_o            (pol_write),
      .byte_en_o          (pol_byte_en),
      .computed_byte_en_o (pol_comp_bytes),
      .agnostic_byte_en_o (pol_agn_bytes)
  );
  always_comb begin
    for (int unsigned sl = 0; sl < 8; sl++)
      pol_agn_ext[sl] = pol_agnostic[sl] || (pol_tail[sl] && vta_q);
  end

  // Lane / local granule of the current output granule and of the next fetch.
  // An LMUL group concatenates its register members in flat element order, so
  // pass p consumes the source granule slice starting at
  // p * NG * win/wout within the source group's flat byte stream.  Granule
  // index within the group maps member = g/NG, local g = g%NG, then lane/elem.
  logic [15:0] pass_src_base_g;
  always_comb begin
    int unsigned pg;
    pg = (int'(cpass_q) * int'(NG) * int'(win_c)) / int'(wout_c);
    pass_src_base_g = 16'(pg);
  end
  logic [LW-1:0] y_lane_c, fetch_lane_c;
  logic [EW-1:0] y_elem_c, fetch_elem_c;
  logic [sxrv_pkg::PR_BITS-1:0] fetch_reg_c;
  assign y_lane_c     = LW'(int'(y_q) / ELEMS);
  assign y_elem_c     = EW'(int'(y_q) % ELEMS);
  always_comb begin
    int unsigned fg, local_g, member;
    fg      = int'(pass_src_base_g) + int'(fetch_g_q);
    member  = fg / NG;
    local_g = fg % NG;
    fetch_lane_c = LW'(local_g / ELEMS);
    fetch_elem_c = EW'(local_g % ELEMS);
    fetch_reg_c  = src_g_q.r[3'(member)];
  end

  // ---------------------------------------------------------------------------
  // Input byte FIFO: expose the first 32 bytes at the head
  // ---------------------------------------------------------------------------
  logic [7:0] head_byte [0:31];
  always_comb begin
    for (int unsigned b = 0; b < 32; b++)
      head_byte[b] = in_buf_q[6'((int'(in_head_q) + int'(b)) & 63)];
  end

  // ---------------------------------------------------------------------------
  // Widening combinational granule formation
  // ---------------------------------------------------------------------------
  logic [63:0] widen_out_c;
  always_comb begin
    widen_out_c = 64'd0;
    if (is_widen_c) begin
      for (int unsigned k = 0; k < 8; k++) begin
        if ((k < int'(epg_c)) && (k < int'(active_c))) begin
          case (op_q)
            SFU_CVTW_F16:  widen_out_c[k*16 +: 16] = sxrv_pkg::sxrv_fp8_to_f16(head_byte[k], e5m2_q);
            SFU_CVTW_BF16: widen_out_c[k*16 +: 16] = sxrv_pkg::sxrv_fp8_to_bf16(head_byte[k], e5m2_q);
            SFU_CVTW_F32:  widen_out_c[k*32 +: 32] = sxrv_pkg::sxrv_fp8_to_f32(head_byte[k], e5m2_q);
            default: ;
          endcase
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Narrowing: expand two elements to binary32 and multiply by inv_scale
  // ---------------------------------------------------------------------------
  function automatic logic [31:0] narrow_elem_f32(input int unsigned k, input logic active);
    logic [31:0] f;
    logic [15:0] h;
    int unsigned base;
    begin
      f = 32'd0;
      if (active) begin
        base = k * int'(win_c);
        case (op_q)
          SFU_CVTN_F32: f = {head_byte[base + 3], head_byte[base + 2],
                             head_byte[base + 1], head_byte[base]};
          SFU_CVTN_F16: begin
            h = {head_byte[base + 1], head_byte[base]};
            f = sxrv_pkg::sxrv_f16_expand_f32(h);
          end
          SFU_CVTN_BF16: begin
            h = {head_byte[base + 1], head_byte[base]};
            f = sxrv_pkg::sxrv_bf16_expand_f32(h);
          end
          default: f = 32'd0;
        endcase
      end
      return f;
    end
  endfunction

  logic        pair_active_c;
  logic        act0_c, act1_c;
  logic [31:0] pair_f0_c, pair_f1_c;
  always_comb begin
    act0_c = (int'(p_q) * 2) < int'(active_c);
    act1_c = ((int'(p_q) * 2) + 1) < int'(active_c);
    pair_active_c = is_narrow_c && act0_c;
    pair_f0_c = narrow_elem_f32(int'(p_q) * 2, act0_c);
    pair_f1_c = narrow_elem_f32(int'(p_q) * 2 + 1, act1_c);
  end

  assign fp_valid_o = (state_q == C_PAIR_REQ) && pair_active_c && !flush_i;
  assign fp_op_o    = 2'b10;   // MUL
  assign fp_fmt_o   = 3'd2;    // two packed binary32
  assign fp_a_o     = {pair_f1_c, pair_f0_c};
  assign fp_b_o     = {inv_scale_q, inv_scale_q};
  assign fp_c_o     = 64'd0;

  logic [9:0] fp8_lo_c, fp8_hi_c;
  assign fp8_lo_c = sxrv_pkg::sxrv_f32_to_fp8(fp_result_i[31:0],  e5m2_q);
  assign fp8_hi_c = sxrv_pkg::sxrv_f32_to_fp8(fp_result_i[63:32], e5m2_q);

  // ---------------------------------------------------------------------------
  // Output granule construction and old-destination merge.  Masked or
  // non-zero-vstart conversions use the per-element policy; an unmasked,
  // vstart=0 conversion keeps the original vta=0 partial-granule merge.
  // ---------------------------------------------------------------------------
  logic use_pol_c, need_old_c;
  assign use_pol_c = masked_q || (vstart_q != 16'd0);
  always_comb begin
    if (use_pol_c) need_old_c = |pol_preserve;
    else           need_old_c = !vta_q && (active_c < epg_c);
  end
  logic [63:0] build_gran_c;
  logic [7:0] build_be_c;
  logic comp0_c, comp1_c;
  always_comb begin
    logic [63:0] old_g;
    int unsigned slot;
    old_g = rd_data_i[y_lane_c];
    slot = 0;
    build_gran_c = 64'd0;
    build_be_c   = 8'hFF;
    if (use_pol_c) begin
      build_be_c = 8'd0;
      for (int unsigned j = 0; j < 8; j++) begin
        slot = j >> (3 - int'(epg_shift_c));
        if (slot < int'(epg_c)) begin
          if (pol_computed[slot]) begin
            build_gran_c[j*8 +: 8] = out_gran_q[j*8 +: 8];
            build_be_c[j] = 1'b1;
          end else if (pol_preserve[slot]) begin
            build_gran_c[j*8 +: 8] = old_g[j*8 +: 8];
            build_be_c[j] = 1'b1;
          end else if (pol_agn_ext[slot]) begin
            build_gran_c[j*8 +: 8] = 8'hFF;
            build_be_c[j] = 1'b1;
          end
        end
      end
    end else begin
      build_gran_c = out_gran_q;
      for (int unsigned j = 0; j < 8; j++) begin
        if ((j / int'(wout_c)) >= int'(active_c))
          build_gran_c[j*8 +: 8] = old_g[j*8 +: 8];
        else
          build_gran_c[j*8 +: 8] = out_gran_q[j*8 +: 8];
      end
    end
  end
  always_comb begin
    comp0_c = use_pol_c ? ((int'(p_q)*2 < 8) && pol_computed[int'(p_q)*2])
                        : act0_c;
    comp1_c = use_pol_c ? (((int'(p_q)*2 + 1) < 8) &&
                           pol_computed[int'(p_q)*2 + 1])
                        : act1_c;
  end

  // ---------------------------------------------------------------------------
  // Per-lane port requests
  // ---------------------------------------------------------------------------
  always_comb begin
    rd_en_o   = '0;
    rd_reg_o  = '0;
    rd_elem_o = '0;
    wr_en_o   = '0;
    wr_elem_o = '0;
    wr_data_o = '0;
    wr_be_o   = '0;
    if (!flush_i) begin
      unique case (state_q)
        C_FETCH_REQ: begin
          rd_en_o[fetch_lane_c]   = 1'b1;
          rd_reg_o[fetch_lane_c]  = RW'(fetch_reg_c);
          rd_elem_o[fetch_lane_c] = fetch_elem_c;
        end
        C_ACC_REQ, C_TAIL_REQ: begin
          rd_en_o[y_lane_c]   = 1'b1;
          rd_reg_o[y_lane_c]  = RW'(acc_pr_q);
          rd_elem_o[y_lane_c] = y_elem_c;
        end
        C_WRITE: begin
          wr_en_o[y_lane_c]   = 1'b1;
          wr_elem_o[y_lane_c] = y_elem_c;
          wr_data_o[y_lane_c] = out_gran_q;
          wr_be_o[y_lane_c]   = BE_W'(build_be_c);
        end
        C_TAIL_WRITE: begin
          wr_en_o[y_lane_c]   = 1'b1;
          wr_elem_o[y_lane_c] = y_elem_c;
          wr_data_o[y_lane_c] = acc_data_q;
          wr_be_o[y_lane_c]   = {BE_W{1'b1}};
        end
        default: ;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // FSM
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q     <= C_IDLE;
      op_q        <= SFU_NONE;
      vl_q        <= '0;
      inv_scale_q <= '0;
      e5m2_q      <= 1'b0;
      vta_q       <= 1'b0;
      vma_q       <= 1'b0;
      masked_q    <= 1'b0;
      vstart_q    <= 16'd0;
      src_g_q     <= '0;
      cpass_q     <= 3'd0;
      dst_pr_q    <= '0;
      acc_pr_q    <= '0;
      flags_q     <= '0;
      y_q         <= '0;
      fetch_g_q   <= '0;
      in_head_q   <= '0;
      in_cnt_q    <= '0;
      out_gran_q  <= '0;
      acc_data_q  <= '0;
      p_q         <= '0;
      for (int unsigned b = 0; b < 64; b++) in_buf_q[b] <= 8'h00;
    end else if (flush_i) begin
      state_q   <= C_IDLE;
      flags_q   <= '0;
      in_head_q <= '0;
      in_cnt_q  <= '0;
      fetch_g_q <= '0;
      y_q       <= '0;
      p_q       <= '0;
    end else begin
      unique case (state_q)
        C_IDLE: begin
          if (start_i) begin
            op_q        <= op_i;
            vl_q        <= vl_i;
            inv_scale_q <= scalar_i;
            e5m2_q      <= altfmt_i;
            vta_q       <= vta_i;
            vma_q       <= vma_i;
            masked_q    <= mask_en_i;
            vstart_q    <= vstart_i;
            src_g_q     <= src_g_i;
            cpass_q     <= pass_i;
            dst_pr_q    <= dst_pr_i;
            acc_pr_q    <= acc_pr_i;
            flags_q     <= '0;
            y_q         <= '0;
            fetch_g_q   <= '0;
            in_head_q   <= '0;
            in_cnt_q    <= '0;
            out_gran_q  <= '0;
            acc_data_q  <= '0;
            p_q         <= '0;
            if (vl_i == 64'd0) begin
              // A pass whose local vl is zero still owns a destination
              // register: under vta=0 it must copy the whole old destination,
              // and under vta=1 it completes without writing.
              if (!vta_i) begin
                y_q     <= '0;
                state_q <= C_TAIL_REQ;
              end else begin
                state_q <= C_DONE;
              end
            end else begin
              state_q <= C_NEED;
            end
          end
        end

        C_NEED: begin
          if (in_cnt_q >= {1'b0, needed_c}) begin
            if (is_widen_c) begin
              out_gran_q <= widen_out_c;
              state_q    <= C_CHECK_ACC;
            end else if (is_narrow_c) begin
              out_gran_q <= 64'd0;
              p_q        <= '0;
              state_q    <= C_PAIR_REQ;
            end else begin
              state_q <= C_DONE;
            end
          end else if (fetch_g_q < gin_c) begin
            state_q <= C_FETCH_REQ;
          end else begin
            // Should be unreachable: gin_c covers every byte the active
            // elements need.  Do not hang the unit if it ever happens.
`ifndef SXRV_SYNTH
            $error("sxrv_cvt: input byte underrun cnt=%0d need=%0d fetch=%0d gin=%0d vl=%0d",
                   in_cnt_q, needed_c, fetch_g_q, gin_c, vl_q);
`endif
            state_q <= C_DONE;
          end
        end

        C_FETCH_REQ: begin
          if (rd_accept_i[fetch_lane_c]) state_q <= C_FETCH_DATA;
        end

        C_FETCH_DATA: begin
          if (rd_valid_i[fetch_lane_c]) begin
            for (int unsigned b = 0; b < 8; b++)
              in_buf_q[6'((int'(in_head_q) + int'(in_cnt_q) + int'(b)) & 63)]
                <= rd_data_i[fetch_lane_c][b*8 +: 8];
            in_cnt_q  <= in_cnt_q + 7'd8;
            fetch_g_q <= fetch_g_q + 1'b1;
            state_q   <= C_NEED;
          end
        end

        C_PAIR_REQ: begin
          if (!pair_active_c) begin
            state_q <= C_CHECK_ACC;
          end else if (fp_ready_i) begin
            state_q <= C_PAIR_WAIT;
          end
        end

        C_PAIR_WAIT: begin
          if (fp_valid_i) begin
            if (act0_c) out_gran_q[int'(p_q)*16 +: 8]     <= fp8_lo_c[7:0];
            if (act1_c) out_gran_q[int'(p_q)*16 + 8 +: 8] <= fp8_hi_c[7:0];
            flags_q <= flags_q |
                       ((act0_c && comp0_c) ?
                        {fp8_lo_c[9], 3'b000, fp8_lo_c[8]} : 5'd0) |
                       ((act1_c && comp1_c) ?
                        {fp8_hi_c[9], 3'b000, fp8_hi_c[8]} : 5'd0);
            p_q <= p_q + 1'b1;
            state_q <= C_PAIR_REQ;
          end
        end

        C_CHECK_ACC: begin
          if (need_old_c) begin
            state_q <= C_ACC_REQ;
          end else begin
            if (use_pol_c) out_gran_q <= build_gran_c;
            state_q <= C_WRITE;
          end
        end

        C_ACC_REQ: begin
          if (rd_accept_i[y_lane_c]) state_q <= C_ACC_DATA;
        end

        C_ACC_DATA: begin
          if (rd_valid_i[y_lane_c]) begin
            out_gran_q <= build_gran_c;
            state_q    <= C_WRITE;
          end
        end

        C_WRITE: begin
          if (wr_accept_i[y_lane_c]) begin
            in_head_q <= 6'((int'(in_head_q) + int'(needed_c)) & 63);
            in_cnt_q  <= in_cnt_q - {1'b0, needed_c};
            if ((int'(y_q) + 1) < int'(gout_c)) begin
              y_q     <= y_q + 1'b1;
              state_q <= C_NEED;
            end else if (!vta_q && ((int'(y_q) + 1) < NG)) begin
              y_q     <= y_q + 1'b1;
              state_q <= C_TAIL_REQ;
            end else begin
              state_q <= C_DONE;
            end
          end
        end

        C_TAIL_REQ: begin
          if (rd_accept_i[y_lane_c]) state_q <= C_TAIL_DATA;
        end

        C_TAIL_DATA: begin
          if (rd_valid_i[y_lane_c]) begin
            acc_data_q <= rd_data_i[y_lane_c];
            state_q    <= C_TAIL_WRITE;
          end
        end

        C_TAIL_WRITE: begin
          if (wr_accept_i[y_lane_c]) begin
            if ((int'(y_q) + 1) < NG) begin
              y_q     <= y_q + 1'b1;
              state_q <= C_TAIL_REQ;
            end else begin
              state_q <= C_DONE;
            end
          end
        end

        C_DONE: begin
          state_q <= C_IDLE;
        end

        default: state_q <= C_IDLE;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // The packed multiply itself is an sxrv_fp_macro instantiated next to this
  // engine (see sxrv_vfu); the fp_* ports are its two-element interface.
  // ---------------------------------------------------------------------------
  assign busy_o      = (state_q != C_IDLE);
  assign lane_done_o = (state_q == C_DONE) ? {N_LANES{1'b1}} : {N_LANES{1'b0}};
  assign flags_o     = flags_q;

  logic unused_ok;
  assign unused_ok = &{1'b0, dst_pr_q, pol_prestart, pol_active, pol_masked,
                       pol_write, pol_byte_en, pol_comp_bytes, pol_agn_bytes};

endmodule

`endif // SXRV_CVT_SV
