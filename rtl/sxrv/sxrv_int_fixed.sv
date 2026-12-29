// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Fixed-point and saturating arithmetic leaves for one 64-bit granule partitioned into
// elements.  The three result ports are selected by the ALU according to its function:
//
//   sat_result  - saturating add/subtract (requires the adder's per-element flags)
//   avg_result  - averaging add/subtract with rounding per vxrm
//   smul_result - signed fractional multiply with rounding and saturation
//   sat_flags   - per-element saturation event (valid only for the selected function)
//
// Four constant-width slices (W = 8, 16, 32, 64) keep every element's arithmetic at its
// own width; the top mux selects the slice by the vsew code.  This mirrors the shifter
// and multiplier leaves and keeps runtime-width extraction out of the fixed-point path.

`ifndef SXRV_INT_FIXED_SV
`define SXRV_INT_FIXED_SV

module sxrv_int_fixed_w #(
    parameter int unsigned W = 64
) (
    input  logic [63:0]        a_i,
    input  logic [63:0]        b_i,
    input  logic [63:0]        acc_i,
    input  logic [63:0]        add_result,
    input  logic [7:0]         add_carry,
    input  logic [7:0]         add_borrow,
    input  logic [7:0]         add_overflow,
    input  logic [63:0]        mul_low,
    input  logic [63:0]        mul_high,
    input  logic [5:0]         func_i,
    input  logic [1:0]         vxrm_i,
    output logic [63:0]        sat_result,
    output logic [63:0]        avg_result,
    output logic [63:0]        smul_result,
    output logic [7:0]         sat_flags
);

  localparam int unsigned EPG = 64 / W;
  localparam logic [W-1:0] MASK_W = {W{1'b1}};
  // Destination signed range as (W+1)-bit signed constants.
  localparam logic signed [W:0] SMAX = {2'b00, {(W-1){1'b1}}};
  localparam logic signed [W:0] SMIN = {2'b11, {(W-1){1'b0}}};

  // vxrm rounding increment for d discarded bits.
  function automatic logic fxinc(input logic g, input logic st,
                                 input logic lsb, input logic [1:0] rm);
    case (rm)
      2'b00:   fxinc = g;
      2'b01:   fxinc = g && (st || lsb);
      2'b10:   fxinc = 1'b0;
      default: fxinc = !lsb && (g || st);
    endcase
  endfunction

  // Function encodings mirrored from sxrv_int_pkg::alu_func_e.
  localparam logic [5:0] F_VSADDU = 6'd24;
  localparam logic [5:0] F_VSADD  = 6'd25;
  localparam logic [5:0] F_VSSUBU = 6'd26;
  localparam logic [5:0] F_VSSUB  = 6'd27;
  localparam logic [5:0] F_AADDU  = 6'd28;
  localparam logic [5:0] F_AADD   = 6'd29;
  localparam logic [5:0] F_ASUBU  = 6'd30;
  localparam logic [5:0] F_ASUB   = 6'd31;
  localparam logic [5:0] F_SMUL   = 6'd34;

  always_comb begin
    logic [W-1:0]        ae, be, re;
    logic [W:0]          a65, b65, v65, inc65, avg_wide;
    logic signed [W:0]   mval, mshift, msat;
    logic signed [2*W-1:0] mshift_wide;
    logic [2*W-1:0]      pbits;
    logic                ov, g, st, lsb, inc, is_signed, is_sub_op;
    logic [W-1:0]        sat_v;

    ae = '0; be = '0; re = '0;
    a65 = '0; b65 = '0; v65 = '0; inc65 = '0; avg_wide = '0;
    mval = '0; mshift = '0; msat = '0; mshift_wide = '0;
    pbits = '0;
    ov = 1'b0; g = 1'b0; st = 1'b0; lsb = 1'b0; inc = 1'b0;
    sat_v = '0;
    sat_result  = '0;
    avg_result  = '0;
    smul_result = '0;
    sat_flags   = '0;

    for (int unsigned k = 0; k < EPG; k++) begin
      ae = a_i[k*W +: W];
      be = b_i[k*W +: W];

      // ------------------------------------------------ saturating add / subtract
      ov = 1'b0;
      sat_v = '0;
      case (func_i)
        F_VSADDU: begin ov = add_carry[k];    sat_v = MASK_W; end
        F_VSSUBU: begin ov = add_borrow[k];   sat_v = '0; end
        F_VSADD,
        F_VSSUB:  begin ov = add_overflow[k]; sat_v = ae[W-1] ? SMIN[W-1:0] : SMAX[W-1:0]; end
        default:  ov = 1'b0;
      endcase
      if (ov) begin
        sat_flags[k] = 1'b1;
        sat_result[k*W +: W] = sat_v;
      end else begin
        sat_result[k*W +: W] = add_result[k*W +: W];
      end

      // ------------------------------------------------ averaging add / subtract
      is_signed = (func_i == F_AADD) || (func_i == F_ASUB);
      is_sub_op = (func_i == F_ASUBU) || (func_i == F_ASUB);
      if (is_signed) begin
        a65 = {ae[W-1], ae};
        b65 = {be[W-1], be};
      end else begin
        a65 = {1'b0, ae};
        b65 = {1'b0, be};
      end
      v65 = is_sub_op ? (a65 - b65) : (a65 + b65);
      inc = fxinc(v65[0], 1'b0, v65[1], vxrm_i);
      inc65 = {{W{1'b0}}, inc};
      // The rounded average is (v >> 1) + inc; only the low W bits are kept (vasub/vasubu
      // wrap when the increment crosses the destination range).
      avg_wide = (v65 >> 1) + inc65;
      avg_result[k*W +: W] = avg_wide[W-1:0];
      // (v65[W-1:0] is the destination slice; mask is implicit in the part-select.)

      // ------------------------------------------------ signed fractional multiply
      // The full signed product comes from the multiplier leaf (the ALU selects signed
      // operands for AF_SMUL), so this leaf does not instantiate a second multiplier.
      pbits = {mul_high[k*W +: W], mul_low[k*W +: W]};
      g   = pbits[W-2];
      st  = |(pbits[W-3:0]);
      lsb = pbits[W-1];
      inc = fxinc(g, st, lsb, vxrm_i);
      mshift_wide = $signed(pbits) >>> (W-1);
      mshift = mshift_wide[W:0];
      mval = mshift + $signed({{W{1'b0}}, inc});
      if (mval > SMAX) begin
        msat = SMAX;
        smul_result[k*W +: W] = SMAX[W-1:0];
        if (func_i == F_SMUL) sat_flags[k] = 1'b1;
      end else if (mval < SMIN) begin
        msat = SMIN;
        smul_result[k*W +: W] = SMIN[W-1:0];
        if (func_i == F_SMUL) sat_flags[k] = 1'b1;
      end else begin
        smul_result[k*W +: W] = mval[W-1:0];
      end
    end
  end

  // `acc_i`, `mul_low` and `mul_high` are inputs reserved for the multiply-accumulate and
  // high-multiply functions; this leaf only needs the adder flags and results.
  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_ok;
  assign unused_ok = ^{acc_i};
  /* verilator lint_on UNUSEDSIGNAL */

endmodule

module sxrv_int_fixed #(
    parameter integer MAX_EPG = 8
) (
    input  logic [63:0]        a_i,
    input  logic [63:0]        b_i,
    input  logic [63:0]        acc_i,
    input  logic [63:0]        add_result,
    input  logic [7:0]         add_carry,
    input  logic [7:0]         add_borrow,
    input  logic [7:0]         add_overflow,
    input  logic [63:0]        mul_low,
    input  logic [63:0]        mul_high,
    input  logic [2:0]         elem_bits_i,
    input  logic [5:0]         func_i,
    input  logic [1:0]         vxrm_i,
    output logic [63:0]        sat_result,
    output logic [63:0]        avg_result,
    output logic [63:0]        smul_result,
    output logic [7:0]         sat_flags
);

  logic [63:0] sr [0:3];
  logic [63:0] ar [0:3];
  logic [63:0] mr [0:3];
  logic [7:0]  sf [0:3];

  sxrv_int_fixed_w #(.W(8)) u_w8 (
      .a_i(a_i), .b_i(b_i), .acc_i(acc_i), .add_result(add_result),
      .add_carry(add_carry), .add_borrow(add_borrow), .add_overflow(add_overflow),
      .mul_low(mul_low), .mul_high(mul_high), .func_i(func_i), .vxrm_i(vxrm_i),
      .sat_result(sr[0]), .avg_result(ar[0]), .smul_result(mr[0]), .sat_flags(sf[0])
  );
  sxrv_int_fixed_w #(.W(16)) u_w16 (
      .a_i(a_i), .b_i(b_i), .acc_i(acc_i), .add_result(add_result),
      .add_carry(add_carry), .add_borrow(add_borrow), .add_overflow(add_overflow),
      .mul_low(mul_low), .mul_high(mul_high), .func_i(func_i), .vxrm_i(vxrm_i),
      .sat_result(sr[1]), .avg_result(ar[1]), .smul_result(mr[1]), .sat_flags(sf[1])
  );
  sxrv_int_fixed_w #(.W(32)) u_w32 (
      .a_i(a_i), .b_i(b_i), .acc_i(acc_i), .add_result(add_result),
      .add_carry(add_carry), .add_borrow(add_borrow), .add_overflow(add_overflow),
      .mul_low(mul_low), .mul_high(mul_high), .func_i(func_i), .vxrm_i(vxrm_i),
      .sat_result(sr[2]), .avg_result(ar[2]), .smul_result(mr[2]), .sat_flags(sf[2])
  );
  sxrv_int_fixed_w #(.W(64)) u_w64 (
      .a_i(a_i), .b_i(b_i), .acc_i(acc_i), .add_result(add_result),
      .add_carry(add_carry), .add_borrow(add_borrow), .add_overflow(add_overflow),
      .mul_low(mul_low), .mul_high(mul_high), .func_i(func_i), .vxrm_i(vxrm_i),
      .sat_result(sr[3]), .avg_result(ar[3]), .smul_result(mr[3]), .sat_flags(sf[3])
  );

  always_comb begin
    case (elem_bits_i)
      3'b000: begin sat_result = sr[0]; avg_result = ar[0]; smul_result = mr[0]; sat_flags = sf[0]; end
      3'b001: begin sat_result = sr[1]; avg_result = ar[1]; smul_result = mr[1]; sat_flags = sf[1]; end
      3'b010: begin sat_result = sr[2]; avg_result = ar[2]; smul_result = mr[2]; sat_flags = sf[2]; end
      default: begin sat_result = sr[3]; avg_result = ar[3]; smul_result = mr[3]; sat_flags = sf[3]; end
    endcase
  end

endmodule

`endif
