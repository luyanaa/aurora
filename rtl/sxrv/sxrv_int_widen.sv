// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Combinational widening integer leaf for the VFU widening engine.
//
// One 64-bit source granule arrives at the leaf for each widening instruction form:
//   * narrow sources (SEW bits) for .vv/.vx and for multiply / multiply-add,
//   * a wide source granule (2*SEW bits) for the .wv/.wx add/sub forms,
//   * the old destination granule (2*SEW bits) as the accumulator of vwmacc* and as the
//     preserved value of tail/mask-undisturbed elements,
//   * the scalar operand of .vx/.wx.
//
// The destination granule holds 64/(2*SEW) elements of width 2*SEW.  The leaf is partitioned
// by width W = 8, 16, 32 so each slice's element layout is constant; W = 64 is deliberately not
// built because a widening result of 128 bits exceeds ELEN=64.
//
// Arithmetic is formed in signed 128-bit temporaries.  Operands are truncated to SEW bits and
// then sign- or zero-extended to 2*SEW (or to the 128-bit working container); the low 2*SEW
// bits of the result are returned.  This gives the exact widening add/sub product and the full
// 2*SEW product of two SEW-bit multiply operands for every signedness combination.

`ifndef SXRV_INT_WIDEN_SV
`define SXRV_INT_WIDEN_SV

module sxrv_int_widen_w #(
    parameter int unsigned W = 32
) (
    input  logic [63:0] src2_nar_i,
    input  logic [63:0] src1_nar_i,
    input  logic [63:0] src2_wide_i,
    input  logic [63:0] acc_i,
    input  logic [63:0] scalar_i,
    input  logic        wide2_i,
    input  logic        scalar1_i,
    input  logic        is_mul_i,
    input  logic        is_macc_i,
    input  logic        is_sub_i,
    input  logic        sign2_i,
    input  logic        sign1_i,
    input  logic        half_i,
    output logic [63:0] result_o
);

  localparam int unsigned DPW     = 2 * W;
  localparam int unsigned EPG_DST = 64 / DPW;

  function automatic logic signed [127:0] ext_elem(input logic [W-1:0] v,
                                                   input logic sgn);
    logic signed [127:0] r;
    begin
      if (sgn)
        r = $signed({{(128-W){v[W-1]}}, v});
      else
        r = $signed({{(128-W){1'b0}}, v});
      ext_elem = r;
    end
  endfunction

  always_comb begin
    int unsigned ns;
    logic [W-1:0]   n2;
    logic [W-1:0]   n1;
    logic [W-1:0]   sc;
    logic [DPW-1:0] wd;
    logic [DPW-1:0] ac;
    logic signed [127:0] xv;
    logic signed [127:0] yv;
    logic signed [127:0] pv;
    logic signed [127:0] rv;

    result_o = '0;
    for (int unsigned s = 0; s < EPG_DST; s++) begin
      ns = s + (half_i ? EPG_DST : 0);
      n2 = src2_nar_i[ns*W +: W];
      n1 = src1_nar_i[ns*W +: W];
      sc = scalar_i[W-1:0];
      wd = src2_wide_i[s*DPW +: DPW];
      ac = acc_i[s*DPW +: DPW];
      xv = '0;
      yv = '0;
      pv = '0;
      rv = '0;
      if (is_mul_i) begin
        xv = ext_elem(n2, sign2_i);
        yv = scalar1_i ? ext_elem(sc, sign1_i) : ext_elem(n1, sign1_i);
        pv = xv * yv;
        if (is_macc_i)
          rv = $signed({{(128-DPW){1'b0}}, ac}) + pv;
        else
          rv = pv;
      end else begin
        if (wide2_i)
          xv = $signed({{(128-DPW){1'b0}}, wd});
        else
          xv = ext_elem(n2, sign2_i);
        yv = scalar1_i ? ext_elem(sc, sign1_i) : ext_elem(n1, sign1_i);
        rv = is_sub_i ? (xv - yv) : (xv + yv);
      end
      result_o[s*DPW +: DPW] = rv[DPW-1:0];
    end
  end

endmodule

module sxrv_int_widen (
    input  logic [63:0] src2_nar_i,
    input  logic [63:0] src1_nar_i,
    input  logic [63:0] src2_wide_i,
    input  logic [63:0] acc_i,
    input  logic [63:0] scalar_i,
    input  logic        wide2_i,
    input  logic        scalar1_i,
    input  logic        is_mul_i,
    input  logic        is_macc_i,
    input  logic        is_sub_i,
    input  logic        sign2_i,
    input  logic        sign1_i,
    input  logic        half_i,
    input  logic [2:0]  sew_code_i,
    output logic [63:0] result_o
);

  logic [63:0] r8, r16, r32;

  sxrv_int_widen_w #(.W(8)) u_w8 (
      .src2_nar_i(src2_nar_i), .src1_nar_i(src1_nar_i),
      .src2_wide_i(src2_wide_i), .acc_i(acc_i), .scalar_i(scalar_i),
      .wide2_i(wide2_i), .scalar1_i(scalar1_i),
      .is_mul_i(is_mul_i), .is_macc_i(is_macc_i), .is_sub_i(is_sub_i),
      .sign2_i(sign2_i), .sign1_i(sign1_i), .half_i(half_i),
      .result_o(r8)
  );
  sxrv_int_widen_w #(.W(16)) u_w16 (
      .src2_nar_i(src2_nar_i), .src1_nar_i(src1_nar_i),
      .src2_wide_i(src2_wide_i), .acc_i(acc_i), .scalar_i(scalar_i),
      .wide2_i(wide2_i), .scalar1_i(scalar1_i),
      .is_mul_i(is_mul_i), .is_macc_i(is_macc_i), .is_sub_i(is_sub_i),
      .sign2_i(sign2_i), .sign1_i(sign1_i), .half_i(half_i),
      .result_o(r16)
  );
  sxrv_int_widen_w #(.W(32)) u_w32 (
      .src2_nar_i(src2_nar_i), .src1_nar_i(src1_nar_i),
      .src2_wide_i(src2_wide_i), .acc_i(acc_i), .scalar_i(scalar_i),
      .wide2_i(wide2_i), .scalar1_i(scalar1_i),
      .is_mul_i(is_mul_i), .is_macc_i(is_macc_i), .is_sub_i(is_sub_i),
      .sign2_i(sign2_i), .sign1_i(sign1_i), .half_i(half_i),
      .result_o(r32)
  );

  always_comb begin
    case (sew_code_i)
      3'b000:  result_o = r8;
      3'b001:  result_o = r16;
      default: result_o = r32;
    endcase
  end

endmodule

`endif
