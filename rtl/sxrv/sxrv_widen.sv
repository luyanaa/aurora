// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Cross-lane widening engine for the VFU (vwaddu/vwadd/vwsubu/vwsub, vwmulu/vwmulsu/vwmul and
// vwmaccu/vwmacc/vwmaccsu/vwmaccus).
//
// At LMUL=1 every widening instruction writes an EMUL=2 destination register group (vd, vd+1),
// with EEW = 2*SEW.  The flat destination stream is the two registers concatenated: low register
// granules first, then high register granules.  Destination granule k therefore sits at:
//
//   register  reg_hi = (k >= NG), physical dst_hi / dst_lo
//   lane      dl     = ((k % NG) / ELEMS)
//   granule   dg     = ((k % NG) % ELEMS)
//
// and holds EPG_DST = 64/(2*SEW) destination elements starting at element k*EPG_DST.  A narrow
// source register holds twice as many SEW elements per 64-bit granule, so destination granule k
// takes the low or high half of narrow source granule floor(k/2) depending on k[0].  A wide
// source (the .wv/.wx forms) lives in another EMUL=2 group and maps granule-for-granule onto the
// destination stream.
//
// The engine reuses the lane SFU read port and wr2 write port (the same shared port as the
// narrowing and FP8 conversion engines).  It walks destination granules in order, applies the
// same sxrv_elem_policy as the single-width lanes for mask/prestart/tail/vta/vma, reads the old
// destination group when a granule needs a merge or a widening-MAC accumulator, and writes the
// result with the policy's byte enables.  The VFU/backend serialise this engine with FU_SFU and
// the VIQ does not chain widening operations, so every source and old-destination register is
// complete before the engine starts.

`ifndef SXRV_WIDEN_SV
`define SXRV_WIDEN_SV

module sxrv_widen #(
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
    input  logic [63:0]                            vl_i,
    input  logic [15:0]                            vstart_i,
    input  logic [63:0]                            vtype_i,
    input  logic [63:0]                            scalar_i,
    input  logic [$clog2(REGS)-1:0]                src1_i,
    input  logic [$clog2(REGS)-1:0]                src2_lo_i,
    input  logic [$clog2(REGS)-1:0]                src2_hi_i,
    input  logic [$clog2(REGS)-1:0]                dst_lo_i,
    input  logic [$clog2(REGS)-1:0]                dst_hi_i,
    input  logic [$clog2(REGS)-1:0]                acc_lo_i,
    input  logic [$clog2(REGS)-1:0]                acc_hi_i,
    input  logic [N_LANES-1:0][MAX_EPG*ELEMS-1:0]  mask_el_i,
    output logic [N_LANES-1:0]                     rd_en_o,
    output logic [N_LANES-1:0][$clog2(REGS)-1:0]   rd_reg_o,
    output logic [N_LANES-1:0][$clog2(ELEMS)-1:0]  rd_elem_o,
    input  logic [N_LANES-1:0]                     rd_accept_i,
    input  logic [N_LANES-1:0]                     rd_valid_i,
    input  logic [N_LANES-1:0][EBITS-1:0]          rd_data_i,
    output logic [N_LANES-1:0]                     wr_en_o,
    output logic [N_LANES-1:0][$clog2(ELEMS)-1:0]  wr_elem_o,
    output logic [N_LANES-1:0][EBITS-1:0]          wr_data_o,
    output logic [N_LANES-1:0][EBITS/8-1:0]        wr_be_o,
    output logic                                   wr_hi_o,
    input  logic [N_LANES-1:0]                     wr_accept_i,
    output logic                                   busy_o,
    output logic                                   done_o
);

  localparam int unsigned NG = N_LANES * ELEMS;
  localparam int unsigned KW = $clog2(2 * NG + 1);
  localparam int unsigned LW = (N_LANES > 1) ? $clog2(N_LANES) : 1;
  localparam int unsigned EW = (ELEMS > 1) ? $clog2(ELEMS) : 1;
  localparam int unsigned RW = (REGS > 1) ? $clog2(REGS) : 1;
  localparam int unsigned CW = $clog2(MAX_EPG * ELEMS + 1);

  typedef enum logic [3:0] {
    W_IDLE       = 4'd0,
    W_NEXT       = 4'd1,
    W_SRC2_REQ   = 4'd2,
    W_SRC2_WAIT  = 4'd3,
    W_SRC1_REQ   = 4'd4,
    W_SRC1_WAIT  = 4'd5,
    W_OLD_REQ    = 4'd6,
    W_OLD_WAIT   = 4'd7,
    W_WRITE      = 4'd8,
    W_DONE       = 4'd9
  } state_e;

  state_e state_q;

  logic [31:0] instr_q;
  logic [63:0] vl_q;
  logic [15:0] vstart_q;
  logic [63:0] vtype_q;
  logic [63:0] scalar_q;
  logic [RW-1:0] src1_q, src2_lo_q, src2_hi_q;
  logic [RW-1:0] dst_lo_q, dst_hi_q, acc_lo_q, acc_hi_q;
  logic [KW-1:0] k_q;
  logic [63:0] src2_nar_q, src1_nar_q, wide2_q, old_q;

  // Current instruction decode.  Widening integer encodings all live in OPMVV/OPMVX with
  // funct6 0x30..0x3F; 0x39 is reserved and never selected as a legal widening operation.
  logic [2:0] f3_c;
  logic [5:0] f6_c;
  logic wide2_c, scalar1_c, is_mul_c, is_macc_c, is_sub_c;
  logic sign2_c, sign1_c, masked_c;
  always_comb begin
    f3_c = instr_q[14:12];
    f6_c = instr_q[31:26];
    wide2_c  = (f6_c >= 6'h34) && (f6_c <= 6'h37);
    is_macc_c = (f6_c[5:2] == 4'hF);
    is_mul_c = (f6_c == 6'h38) || (f6_c == 6'h3A) || (f6_c == 6'h3B) || is_macc_c;
    is_sub_c = (f6_c == 6'h32) || (f6_c == 6'h33) ||
               (f6_c == 6'h36) || (f6_c == 6'h37);
    scalar1_c = (f3_c == sxrv_pkg::F3_OPMVX);
    masked_c  = !instr_q[25];
    sign2_c = 1'b0;
    sign1_c = 1'b0;
    case (f6_c)
      6'h30, 6'h32, 6'h34, 6'h36: begin sign2_c = 1'b0; sign1_c = 1'b0; end // unsigned add/sub
      6'h31, 6'h33, 6'h35, 6'h37: begin sign2_c = 1'b1; sign1_c = 1'b1; end // signed add/sub
      6'h38: begin sign2_c = 1'b0; sign1_c = 1'b0; end                     // vwmulu
      6'h3A: begin sign2_c = 1'b1; sign1_c = 1'b0; end                     // vwmulsu: signed vs2
      6'h3B: begin sign2_c = 1'b1; sign1_c = 1'b1; end                     // vwmul
      6'h3C: begin sign2_c = 1'b0; sign1_c = 1'b0; end                     // vwmaccu
      6'h3D: begin sign2_c = 1'b1; sign1_c = 1'b1; end                     // vwmacc
      6'h3E: begin sign2_c = 1'b1; sign1_c = 1'b0; end                     // vwmaccus: signed vs2
      6'h3F: begin sign2_c = 1'b0; sign1_c = 1'b1; end                     // vwmaccsu: signed vs1
      default: begin sign2_c = 1'b0; sign1_c = 1'b0; end
    endcase
  end

  // Destination granule geometry.
  logic [1:0] epg_shift_src_c;
  logic [1:0] epg_shift_dst_c;
  logic [3:0] epg_c;
  logic [31:0] cap_dst_c, vlmax_dst_c;
  logic [KW-1:0] k_eff_c;
  logic [KW-1:0] last_k_c;
  logic          one_dst_reg_c;
  logic          reg_hi_c;
  logic [LW-1:0] dl_c;
  logic [EW-1:0] dg_c;
  logic [KW-1:0] j_nar_c;
  logic [LW-1:0] sl_c;
  logic [EW-1:0] sg_c;
  logic          half_c;

  always_comb begin
    case (vtype_q[5:3])
      3'b000:  epg_shift_src_c = 2'd3;  // SEW 8
      3'b001:  epg_shift_src_c = 2'd2;  // SEW 16
      default: epg_shift_src_c = 2'd1;  // SEW 32
    endcase
    epg_shift_dst_c = epg_shift_src_c - 2'd1;
    epg_c     = 4'd1 << epg_shift_dst_c;
    cap_dst_c = 32'(ELEMS) << epg_shift_dst_c;
    vlmax_dst_c = 32'(NG) << epg_shift_dst_c;
  end

  always_comb begin
    // Fractional LMUL has a single-register destination group (EMUL rounds up
    // to one register); its flat destination stream is one register, not the
    // two-register pair of an LMUL>=1 widening operation.
    one_dst_reg_c = sxrv_pkg::sxrv_vtype_lmul_fractional(vtype_q);
    last_k_c      = one_dst_reg_c ? KW'(NG) : KW'(2 * NG);
    k_eff_c  = (k_q < last_k_c) ? k_q : '0;
    reg_hi_c = one_dst_reg_c ? 1'b0 : (int'(k_eff_c) >= NG);
    dl_c     = LW'((int'(k_eff_c) % int'(NG)) / int'(ELEMS));
    dg_c     = EW'((int'(k_eff_c) % int'(NG)) % int'(ELEMS));
    j_nar_c  = KW'(int'(k_eff_c) / 2);
    sl_c     = LW'(int'(j_nar_c) / ELEMS);
    sg_c     = EW'(int'(j_nar_c) % ELEMS);
    half_c   = k_eff_c[0];
  end

  // Element policy for the current destination granule.  The lane slice base is the base of
  // this physical lane's slice inside the selected half of the destination group.
  logic [CW-1:0] compute_lane_c, vstart_lane_c;
  logic [LW-1:0] mask_lane_c;
  logic [MAX_EPG-1:0] mask_gran_c;
  logic [MAX_EPG-1:0] pol_prestart, pol_active, pol_tail, pol_masked;
  logic [MAX_EPG-1:0] pol_computed, pol_preserve, pol_agnostic, pol_write;
  logic [7:0] pol_byte_en, pol_comp_bytes, pol_agn_bytes;
  logic need_computed_c, need_preserve_c, write_any_c, need_old_c;
  logic need_s2_c, need_s1_c;

  always_comb begin
    int unsigned base;
    int unsigned idx;
    logic [63:0] left_vl, left_vs;
    base = (reg_hi_c ? vlmax_dst_c : 32'd0) + int'(dl_c) * int'(cap_dst_c);
    left_vl = 64'd0;
    left_vs = 64'd0;
    idx = 0;
    compute_lane_c = '0;
    vstart_lane_c  = '0;
    mask_lane_c = LW'((reg_hi_c ? (N_LANES / 2) : 0) + (int'(dl_c) / 2));
    mask_gran_c = '0;
    if (vl_q > 64'(base)) begin
      left_vl = vl_q - 64'(base);
      compute_lane_c = (left_vl > 64'(cap_dst_c)) ? CW'(cap_dst_c) : CW'(left_vl);
    end
    if (64'(vstart_q) > 64'(base)) begin
      left_vs = 64'(vstart_q) - 64'(base);
      vstart_lane_c = (left_vs > 64'(cap_dst_c)) ? CW'(cap_dst_c) : CW'(left_vs);
    end
    for (int unsigned s = 0; s < MAX_EPG; s++) begin
      idx = (int'(dl_c) % 2) * int'(cap_dst_c) +
            int'(dg_c) * int'(epg_c) + s;
      if ((s < int'(epg_c)) && (idx < MAX_EPG * ELEMS))
        mask_gran_c[s] = mask_el_i[mask_lane_c][idx];
    end
  end

  sxrv_elem_policy #(
      .MAX_EPG (MAX_EPG),
      .GRAN_W  (EW),
      .COUNT_W (CW)
  ) u_policy (
      .epg_shift_i        (epg_shift_dst_c),
      .gran_i             (dg_c),
      .compute_i          (compute_lane_c),
      .vstart_i           (vstart_lane_c),
      .vta_i              (vtype_q[6]),
      .vma_i              (vtype_q[7]),
      .mask_en_i          (masked_c),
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

  assign need_computed_c = |pol_computed;
  assign need_preserve_c = |pol_preserve;
  assign write_any_c     = |pol_write;
  assign need_old_c      = need_preserve_c || (need_computed_c && is_macc_c);
  assign need_s2_c       = need_computed_c;
  assign need_s1_c       = need_computed_c && !scalar1_c;

  // Wide arithmetic leaf.  old_q is both the merge source for preserved slots and the
  // accumulator input of the widening multiply-add forms.
  logic [63:0] leaf_res_c;
  sxrv_int_widen u_leaf (
      .src2_nar_i  (src2_nar_q),
      .src1_nar_i  (src1_nar_q),
      .src2_wide_i (wide2_q),
      .acc_i       (old_q),
      .scalar_i    (scalar_q),
      .wide2_i     (wide2_c),
      .scalar1_i   (scalar1_c),
      .is_mul_i    (is_mul_c),
      .is_macc_i   (is_macc_c),
      .is_sub_i    (is_sub_c),
      .sign2_i     (sign2_c),
      .sign1_i     (sign1_c),
      .half_i      (half_c),
      .sew_code_i  (vtype_q[5:3]),
      .result_o    (leaf_res_c)
  );

  logic [63:0] out_gran_c;
  always_comb begin
    out_gran_c = 64'd0;
    for (int unsigned j = 0; j < 8; j++) begin
      int unsigned slot;
      slot = j >> (3 - int'(epg_shift_dst_c));
      if (slot < int'(epg_c)) begin
        if (pol_computed[slot])
          out_gran_c[j*8 +: 8] = leaf_res_c[j*8 +: 8];
        else if (pol_preserve[slot])
          out_gran_c[j*8 +: 8] = old_q[j*8 +: 8];
        else if (pol_agnostic[slot])
          out_gran_c[j*8 +: 8] = 8'hFF;
      end
    end
  end

  // Port requests.  Reads target whichever lane owns the addressed source granule; writes target
  // the destination lane dl_c and are selected between dst_lo/dst_hi by wr_hi_o.
  always_comb begin
    rd_en_o   = '0;
    rd_reg_o  = '0;
    rd_elem_o = '0;
    wr_en_o   = '0;
    wr_elem_o = '0;
    wr_data_o = '0;
    wr_be_o   = '0;
    wr_hi_o   = reg_hi_c;
    if (!flush_i) begin
      unique case (state_q)
        W_SRC2_REQ: begin
          if (wide2_c) begin
            rd_en_o[dl_c]   = 1'b1;
            rd_reg_o[dl_c]  = reg_hi_c ? src2_hi_q : src2_lo_q;
            rd_elem_o[dl_c] = dg_c;
          end else begin
            rd_en_o[sl_c]   = 1'b1;
            rd_reg_o[sl_c]  = src2_lo_q;
            rd_elem_o[sl_c] = sg_c;
          end
        end
        W_SRC1_REQ: begin
          rd_en_o[sl_c]   = 1'b1;
          rd_reg_o[sl_c]  = src1_q;
          rd_elem_o[sl_c] = sg_c;
        end
        W_OLD_REQ: begin
          rd_en_o[dl_c]   = 1'b1;
          rd_reg_o[dl_c]  = reg_hi_c ? acc_hi_q : acc_lo_q;
          rd_elem_o[dl_c] = dg_c;
        end
        W_WRITE: begin
          wr_en_o[dl_c]   = 1'b1;
          wr_elem_o[dl_c] = dg_c;
          wr_data_o[dl_c] = out_gran_c;
          wr_be_o[dl_c]   = pol_byte_en;
        end
        default: ;
      endcase
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q    <= W_IDLE;
      instr_q    <= '0;
      vl_q       <= '0;
      vstart_q   <= '0;
      vtype_q    <= '0;
      scalar_q   <= '0;
      src1_q     <= '0;
      src2_lo_q  <= '0;
      src2_hi_q  <= '0;
      dst_lo_q   <= '0;
      dst_hi_q   <= '0;
      acc_lo_q   <= '0;
      acc_hi_q   <= '0;
      k_q        <= '0;
      src2_nar_q <= '0;
      src1_nar_q <= '0;
      wide2_q    <= '0;
      old_q      <= '0;
    end else if (flush_i) begin
      state_q <= W_IDLE;
      k_q     <= '0;
    end else begin
      unique case (state_q)
        W_IDLE: begin
          if (start_i) begin
            instr_q    <= instr_i;
            vl_q       <= vl_i;
            vstart_q   <= vstart_i;
            vtype_q    <= vtype_i;
            scalar_q   <= scalar_i;
            src1_q     <= src1_i;
            src2_lo_q  <= src2_lo_i;
            src2_hi_q  <= src2_hi_i;
            dst_lo_q   <= dst_lo_i;
            dst_hi_q   <= dst_hi_i;
            acc_lo_q   <= acc_lo_i;
            acc_hi_q   <= acc_hi_i;
            k_q        <= '0;
            src2_nar_q <= '0;
            src1_nar_q <= '0;
            wide2_q    <= '0;
            old_q      <= '0;
            state_q    <= W_NEXT;
          end
        end
        W_NEXT: begin
          if (int'(k_q) >= int'(last_k_c)) begin
            state_q <= W_DONE;
          end else if (!write_any_c) begin
            if (int'(k_q) + 1 >= int'(last_k_c)) state_q <= W_DONE;
            else                                 k_q     <= k_q + 1'b1;
          end else if (need_s2_c) begin
            state_q <= W_SRC2_REQ;
          end else if (need_s1_c) begin
            state_q <= W_SRC1_REQ;
          end else if (need_old_c) begin
            state_q <= W_OLD_REQ;
          end else begin
            state_q <= W_WRITE;
          end
        end
        W_SRC2_REQ: begin
          if (rd_accept_i[wide2_c ? dl_c : sl_c]) state_q <= W_SRC2_WAIT;
        end
        W_SRC2_WAIT: begin
          if (rd_valid_i[wide2_c ? dl_c : sl_c]) begin
            if (wide2_c) wide2_q    <= rd_data_i[dl_c];
            else         src2_nar_q <= rd_data_i[sl_c];
            if (need_s1_c)      state_q <= W_SRC1_REQ;
            else if (need_old_c) state_q <= W_OLD_REQ;
            else                 state_q <= W_WRITE;
          end
        end
        W_SRC1_REQ: begin
          if (rd_accept_i[sl_c]) state_q <= W_SRC1_WAIT;
        end
        W_SRC1_WAIT: begin
          if (rd_valid_i[sl_c]) begin
            src1_nar_q <= rd_data_i[sl_c];
            if (need_old_c) state_q <= W_OLD_REQ;
            else            state_q <= W_WRITE;
          end
        end
        W_OLD_REQ: begin
          if (rd_accept_i[dl_c]) state_q <= W_OLD_WAIT;
        end
        W_OLD_WAIT: begin
          if (rd_valid_i[dl_c]) begin
            old_q   <= rd_data_i[dl_c];
            state_q <= W_WRITE;
          end
        end
        W_WRITE: begin
          if (wr_accept_i[dl_c]) begin
            if (int'(k_q) + 1 >= int'(last_k_c)) begin
              state_q <= W_DONE;
            end else begin
              k_q     <= k_q + 1'b1;
              state_q <= W_NEXT;
            end
          end
        end
        W_DONE: state_q <= W_IDLE;
        default: state_q <= W_IDLE;
      endcase
    end
  end

  assign busy_o = (state_q != W_IDLE);
  assign done_o = (state_q == W_DONE);

  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_ok;
  assign unused_ok = &{1'b0, dst_lo_q, dst_hi_q, pol_prestart, pol_active, pol_tail,
                       pol_masked, pol_comp_bytes, pol_agn_bytes};
  /* verilator lint_on UNUSEDSIGNAL */

endmodule

`endif
