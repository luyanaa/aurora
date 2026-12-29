// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Measurement wrappers: the integer leaves with the element width tied to a constant.
//
// The leaves take the element width as a runtime input, because that is what the lane
// has at run time. A synthesis of that form contains all four widths at once, with the
// selection between them, and the selection is the larger half of the count - so a count
// taken that way says more about the width mux than about the arithmetic.
//
// The wrappers below fix the width, so the synthesis keeps one width's arithmetic and
// drops the rest. They are for the area flow and for nothing else: the lane instantiates
// the leaves themselves.
//
// The widths are the RVV vsew codes: 000 = 8, 001 = 16, 010 = 32, 011 = 64.

module int_adder_fixed #(
    parameter int unsigned MODE = 1,
    parameter logic [2:0]  EW   = 3'b011
) (
    input  logic [63:0] a,
    input  logic [63:0] b,
    input  logic        op,
    input  logic        cin,
    output logic [63:0] r,
    output logic [7:0]  c,
    output logic [7:0]  bw,
    output logic [7:0]  ov,
    output logic [7:0]  eq,
    output logic [7:0]  ls,
    output logic [7:0]  lu
);
  sxrv_int_adder #(.MODE(MODE)) u (
      .a_i(a), .b_i(b), .elem_bits_i(EW), .op_i(op), .carry_in_i(cin),
      .result_o(r), .carry_o(c), .borrow_o(bw), .overflow_o(ov),
      .equal_o(eq), .less_signed_o(ls), .less_unsigned_o(lu)
  );
endmodule


module int_alu_fixed #(
    parameter logic [2:0] EW = 3'b011,
    parameter bit INCLUDE_MUL = 1'b1
) (
    input  logic [63:0] a,
    input  logic [63:0] b,
    input  logic [5:0]  func,
    input  logic        sgn,
    output logic [63:0] r
);
  sxrv_int_pkg::alu_func_e f;
  assign f = func;

  sxrv_int_alu #(.INCLUDE_MUL(INCLUDE_MUL)) u (
      .a_i(a), .b_i(b), .elem_bits_i(EW), .func_i(f), .signed_i(sgn),
      .acc_i(64'd0), .vxrm_i(2'b00),
      .result_o(r), .sat_o()
  );
endmodule


module int_shift_fixed #(
    parameter logic [2:0] EW = 3'b011
) (
    input  logic [63:0] a,
    input  logic [63:0] b,
    input  logic [1:0]  op,
    input  logic [2:0]  rmode,
    input  logic        round,
    output logic [63:0] r,
    output logic [7:0]  g,
    output logic [7:0]  st,
    output logic [7:0]  lsb
);
  sxrv_int_shift u (
      .a_i(a), .b_i(b), .elem_bits_i(EW), .op_i(op), .rmode_i(rmode), .round_i(round),
      .result_o(r), .guard_o(g), .sticky_o(st), .retained_lsb_o(lsb)
  );
endmodule
