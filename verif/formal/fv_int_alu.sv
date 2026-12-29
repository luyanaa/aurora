// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Formal harness for sxrv_int_alu: the partitioned ALU must equal an independent
// per-element reference for all four widths, every function, and both signednesses.
//
// The reference is written the other way round from the DUT: one generic function applied
// to each element, with the element width as data rather than four copies of the code.
// The compare group is proved on its own mask port; the fixed-point group also checks the
// per-slot saturation output.

module fv_int_alu (
    input logic [63:0] a,
    input logic [63:0] b,
    input logic [63:0] acc_i,
    input logic [2:0]  ew,      // the RVV vsew code: 000 = 8, 001 = 16, 010 = 32, 011 = 64
    input logic [5:0]  func,    // mirrors sxrv_int_pkg::alu_func_e
    input logic [1:0]  vxrm_i,
    input logic        sgn      // signed comparison, for the min/max functions
);

  localparam logic [5:0] F_NONE   = 6'd0;
  localparam logic [5:0] F_ADD    = 6'd1;
  localparam logic [5:0] F_SUB    = 6'd2;
  localparam logic [5:0] F_RSUB   = 6'd3;
  localparam logic [5:0] F_AND    = 6'd4;
  localparam logic [5:0] F_OR     = 6'd5;
  localparam logic [5:0] F_XOR    = 6'd6;
  localparam logic [5:0] F_SLL    = 6'd7;
  localparam logic [5:0] F_SRL    = 6'd8;
  localparam logic [5:0] F_SRA    = 6'd9;
  localparam logic [5:0] F_MIN    = 6'd10;
  localparam logic [5:0] F_MAX    = 6'd11;
  localparam logic [5:0] F_MUL    = 6'd12;
  localparam logic [5:0] F_MOVE   = 6'd13;
  localparam logic [5:0] F_MSEQ   = 6'd18;
  localparam logic [5:0] F_MSNE   = 6'd19;
  localparam logic [5:0] F_MSLT   = 6'd20;
  localparam logic [5:0] F_MSLTU  = 6'd21;
  localparam logic [5:0] F_MSLE   = 6'd22;
  localparam logic [5:0] F_MSLEU  = 6'd23;
  localparam logic [5:0] F_VSADDU = 6'd24;
  localparam logic [5:0] F_VSADD  = 6'd25;
  localparam logic [5:0] F_VSSUBU = 6'd26;
  localparam logic [5:0] F_VSSUB  = 6'd27;
  localparam logic [5:0] F_AADDU  = 6'd28;
  localparam logic [5:0] F_AADD   = 6'd29;
  localparam logic [5:0] F_ASUBU  = 6'd30;
  localparam logic [5:0] F_ASUB   = 6'd31;
  localparam logic [5:0] F_SSRL   = 6'd32;
  localparam logic [5:0] F_SSRA   = 6'd33;
  localparam logic [5:0] F_SMUL   = 6'd34;
  localparam logic [5:0] F_MULHU  = 6'd35;
  localparam logic [5:0] F_MULH   = 6'd36;
  localparam logic [5:0] F_MULHSU = 6'd37;
  localparam logic [5:0] F_MACC   = 6'd38;
  localparam logic [5:0] F_NMSAC  = 6'd39;
  localparam logic [5:0] F_MADD   = 6'd40;
  localparam logic [5:0] F_NMSUB  = 6'd41;

  function automatic logic ref_fx_inc(input logic g, input logic st,
                                      input logic lsb, input logic [1:0] rm);
    case (rm)
      2'b00:   ref_fx_inc = g;
      2'b01:   ref_fx_inc = g && (st || lsb);
      2'b10:   ref_fx_inc = 1'b0;
      default: ref_fx_inc = !lsb && (g || st);
    endcase
  endfunction

  // One element: {sat, result[63:0]}.
  function automatic logic [64:0] ref_elem(input int unsigned w,
                                            input logic [5:0]  f,
                                            input logic        s,
                                            input logic [1:0]  rm,
                                            input logic [63:0] av,
                                            input logic [63:0] bv,
                                            input logic [63:0] cv);
    logic [63:0] mask, am, bm, cm, amx, bmx, r, er;
    logic [63:0] sx_a, sx_b, mask_st;
    logic        sat;
    logic [64:0] a65, b65, u65, shifted65;
    logic signed [64:0] ssum, sdiff, smax, smin, sval, srounded;
    logic signed [64:0] ma, mb;
    logic signed [8:0]  la9, lb9;
    logic signed [16:0] la17, lb17;
    logic signed [32:0] la33, lb33;
    logic signed [64:0] la65, lb65;
    logic signed [17:0] p18;
    logic signed [33:0] p34;
    logic signed [65:0] p66;
    logic signed [129:0] p130;
    logic [63:0] mul_l, mul_r;
    logic        mul_sa, mul_sb;
    logic [127:0] pbits, stmask128;
    logic [63:0] sh64;
    logic        g, st, lsb, inc, is_signed, is_sub;
    begin
      mask = (64'(1) << w) - 64'(1);
      am   = av & mask;
      bm   = bv & mask;
      cm   = cv & mask;
      amx  = am[w-1] ? (am | ~mask) : am;
      bmx  = bm[w-1] ? (bm | ~mask) : bm;
      sx_a = amx;
      sx_b = bmx;
      r  = 64'd0;
      er = 64'd0;
      sat = 1'b0;
      smax = $signed((65'd1 << (w - 1)) - 65'd1);
      smin = -$signed(65'd1 << (w - 1));
      // One width-matched signed multiplier per element, with the same operand sign
      // handling as the multiplier leaf so a structural equivalence is available to opt.
      mul_l = ((f == F_MADD) || (f == F_NMSUB)) ? cm : am;
      mul_r = bm;
      mul_sa = (f == F_SMUL) || (f == F_MULH) || (f == F_MULHSU);
      mul_sb = (f == F_SMUL) || (f == F_MULH);
      p18 = '0; p34 = '0; p66 = '0; p130 = '0;
      la9 = '0; lb9 = '0; la17 = '0; lb17 = '0;
      la33 = '0; lb33 = '0; la65 = '0; lb65 = '0;
      if (w == 8) begin
        la9 = mul_sa ? $signed({mul_l[7], mul_l[7:0]}) : $signed({1'b0, mul_l[7:0]});
        lb9 = mul_sb ? $signed({mul_r[7], mul_r[7:0]}) : $signed({1'b0, mul_r[7:0]});
        p18 = la9 * lb9;
        pbits = {{112{p18[15]}}, p18[15:0]};
      end else if (w == 16) begin
        la17 = mul_sa ? $signed({mul_l[15], mul_l[15:0]}) : $signed({1'b0, mul_l[15:0]});
        lb17 = mul_sb ? $signed({mul_r[15], mul_r[15:0]}) : $signed({1'b0, mul_r[15:0]});
        p34 = la17 * lb17;
        pbits = {{96{p34[31]}}, p34[31:0]};
      end else if (w == 32) begin
        la33 = mul_sa ? $signed({mul_l[31], mul_l[31:0]}) : $signed({1'b0, mul_l[31:0]});
        lb33 = mul_sb ? $signed({mul_r[31], mul_r[31:0]}) : $signed({1'b0, mul_r[31:0]});
        p66 = la33 * lb33;
        pbits = {{64{p66[63]}}, p66[63:0]};
      end else begin
        la65 = mul_sa ? $signed({mul_l[63], mul_l[63:0]}) : $signed({1'b0, mul_l[63:0]});
        lb65 = mul_sb ? $signed({mul_r[63], mul_r[63:0]}) : $signed({1'b0, mul_r[63:0]});
        p130 = la65 * lb65;
        pbits = p130[127:0];
      end
      // Keep ma/mb assigned for compatibility with the adder/RMW paths (unused by products).
      ma = 65'd0; mb = 65'd0;
      case (f)
        F_ADD:  r = am + bm;
        F_SUB:  r = am - bm;
        F_RSUB: r = bm - am;
        F_AND:  r = am & bm;
        F_OR:   r = am | bm;
        F_XOR:  r = am ^ bm;
        F_SLL:  r = am << (bm & (w - 1));
        F_SRL:  r = am >> (bm & (w - 1));
        F_SRA:  r = $signed(amx) >>> (bm & (w - 1));
        F_MIN:  r = (s ? ($signed(amx) < $signed(bmx)) : (am < bm)) ? am : bm;
        F_MAX:  r = (s ? ($signed(amx) > $signed(bmx)) : (am > bm)) ? am : bm;
        F_MUL:  r = pbits[63:0];
        F_MOVE: r = bm;
        F_MSEQ, F_MSNE, F_MSLT, F_MSLTU, F_MSLE, F_MSLEU: r = '0;
        F_VSADDU: begin
          u65 = {1'b0, am} + {1'b0, bm};
          if (u65 > {1'b0, mask}) begin r = mask; sat = 1'b1; end
          else r = u65[63:0];
        end
        F_VSADD: begin
          ssum = $signed({am[w-1], sx_a}) + $signed({bm[w-1], sx_b});
          if (ssum > smax) begin r = 64'(smax); sat = 1'b1; end
          else if (ssum < smin) begin r = 64'(smin); sat = 1'b1; end
          else r = 64'(ssum);
        end
        F_VSSUBU: begin
          if (am < bm) begin r = 64'd0; sat = 1'b1; end
          else r = am - bm;
        end
        F_VSSUB: begin
          sdiff = $signed({am[w-1], sx_a}) - $signed({bm[w-1], sx_b});
          if (sdiff > smax) begin r = 64'(smax); sat = 1'b1; end
          else if (sdiff < smin) begin r = 64'(smin); sat = 1'b1; end
          else r = 64'(sdiff);
        end
        F_AADDU, F_ASUBU, F_AADD, F_ASUB: begin
          is_signed = (f == F_AADD) || (f == F_ASUB);
          is_sub    = (f == F_ASUBU) || (f == F_ASUB);
          a65 = is_signed ? {am[w-1], sx_a} : {1'b0, am};
          b65 = is_signed ? {bm[w-1], sx_b} : {1'b0, bm};
          u65 = is_sub ? (a65 - b65) : (a65 + b65);
          inc = ref_fx_inc(u65[0], 1'b0, u65[1], rm);
          shifted65 = (u65 >> 1) + {64'd0, inc};
          r = shifted65[63:0];
        end
        F_SSRL, F_SSRA: begin
          sh64 = bm & 64'(w - 1);
          if (sh64 == 64'd0) begin
            r = am;
          end else begin
            g  = am[sh64 - 1];
            st = |(am & ((64'd1 << (sh64 - 1)) - 64'd1));
            if (f == F_SSRL) u65 = {1'b0, (am >> sh64)};
            else             u65 = {1'b0, 64'($signed(amx) >>> sh64)};
            inc = ref_fx_inc(g, st, u65[0], rm);
            r = u65[63:0] + {63'd0, inc};
          end
        end
        F_SMUL: begin
          stmask128 = (128'd1 << (w - 2)) - 128'd1;
          g   = pbits[w-2];
          st  = |(pbits & stmask128);
          lsb = pbits[w-1];
          inc = ref_fx_inc(g, st, lsb, rm);
          srounded = $signed(pbits >>> (w - 1));
          srounded = srounded + $signed({64'd0, inc});
          if (srounded > smax) begin r = 64'(smax); sat = 1'b1; end
          else if (srounded < smin) begin r = 64'(smin); sat = 1'b1; end
          else r = 64'(srounded);
        end
        F_MULHU, F_MULH, F_MULHSU: begin
          r = (pbits >> w);
        end
        F_MACC:  r = cm + pbits[63:0];
        F_NMSAC: r = cm - pbits[63:0];
        F_MADD:  r = am + pbits[63:0];
        F_NMSUB: r = am - pbits[63:0];
        default: r = 64'd0;
      endcase
      ref_elem = {sat, (r & mask)};
    end
  endfunction

  function automatic logic ref_pred(input int unsigned w,
                                    input logic [5:0]  f,
                                    input logic [63:0] av,
                                    input logic [63:0] bv);
    logic [63:0] mask, am, bm, amx, bmx;
    begin
      mask = (64'(1) << w) - 64'(1);
      am   = av & mask;
      bm   = bv & mask;
      amx  = am[w-1] ? (am | ~mask) : am;
      bmx  = bm[w-1] ? (bm | ~mask) : bm;
      case (f)
        F_MSEQ:  ref_pred = (am == bm);
        F_MSNE:  ref_pred = (am != bm);
        F_MSLT:  ref_pred = ($signed(amx) < $signed(bmx));
        F_MSLTU: ref_pred = (am < bm);
        F_MSLE:  ref_pred = ($signed(amx) <= $signed(bmx));
        F_MSLEU: ref_pred = (am <= bm);
        default: ref_pred = 1'b0;
      endcase
    end
  endfunction

  logic [63:0] exp;
  logic [7:0]  exp_mask, exp_sat;
  logic [64:0] rp;
  logic [63:0] xa, xb, xc;
  always_comb begin
    exp      = '0;
    exp_mask = '0;
    exp_sat  = '0;
    rp = '0;
    xa = '0; xb = '0; xc = '0;
    case (ew)
      3'b000: begin
        for (int k = 0; k < 8; k++) begin
          xa = a[k*8 +: 8]; xb = b[k*8 +: 8]; xc = acc_i[k*8 +: 8];
          rp = ref_elem(8, func, sgn, vxrm_i, xa, xb, xc);
          exp[k*8 +: 8] = rp[7:0];
          exp_sat[k]    = rp[64];
          exp_mask[k]   = ref_pred(8, func, xa, xb);
        end
      end
      3'b001: begin
        for (int k = 0; k < 4; k++) begin
          xa = a[k*16 +: 16]; xb = b[k*16 +: 16]; xc = acc_i[k*16 +: 16];
          rp = ref_elem(16, func, sgn, vxrm_i, xa, xb, xc);
          exp[k*16 +: 16] = rp[15:0];
          exp_sat[k]      = rp[64];
          exp_mask[k]     = ref_pred(16, func, xa, xb);
        end
      end
      3'b010: begin
        for (int k = 0; k < 2; k++) begin
          xa = a[k*32 +: 32]; xb = b[k*32 +: 32]; xc = acc_i[k*32 +: 32];
          rp = ref_elem(32, func, sgn, vxrm_i, xa, xb, xc);
          exp[k*32 +: 32] = rp[31:0];
          exp_sat[k]      = rp[64];
          exp_mask[k]     = ref_pred(32, func, xa, xb);
        end
      end
      default: begin
        rp = ref_elem(64, func, sgn, vxrm_i, a, b, acc_i);
        exp[63:0] = rp[63:0];
        exp_sat[0] = rp[64];
        exp_mask[0] = ref_pred(64, func, a, b);
      end
    endcase
  end

  sxrv_int_pkg::alu_func_e f;
  assign f = func;

  logic [63:0] got;
  logic [7:0]  got_mask, got_sat;
  sxrv_int_alu dut (
      .a_i(a), .b_i(b), .elem_bits_i(ew), .func_i(f), .signed_i(sgn),
      .acc_i(acc_i), .vxrm_i(vxrm_i),
      .result_o(got), .sat_o(got_sat), .mask_o(got_mask)
  );

  always_comb begin
    assert (got === exp);
    assert (got_mask === exp_mask);
    assert (got_sat === exp_sat);
  end

endmodule
