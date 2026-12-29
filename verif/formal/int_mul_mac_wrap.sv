// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Synthesis measurement wrapper for the widening multiply + multiply-add path:
// one `sxrv_int_mul` and one `sxrv_int_adder`, with the result select that the integer
// ALU uses for MUL / MAC.  Kept terse and package-free so the host yosys flow can read it.

module int_mul_mac_wrap (
    input  logic [63:0] a,
    input  logic [63:0] b,
    input  logic [63:0] acc,
    input  logic [2:0]  elem_bits,
    input  logic        signed_a,
    input  logic        signed_b,
    input  logic        is_macc,
    input  logic        is_sub,
    output logic [63:0] r,
    output logic [7:0]  ov
);
  logic [63:0] mul_low, mul_high;
  logic [63:0] add_a, add_b, add_r;
  logic [7:0] carry, borrow, overflow;

  sxrv_int_mul u_mul (
      .a_i(a), .b_i(b), .elem_bits_i(elem_bits),
      .signed_a_i(signed_a), .signed_b_i(signed_b),
      .low_o(mul_low), .high_o(mul_high)
  );

  assign add_a = is_macc ? acc : a;
  assign add_b = is_macc ? (is_sub ? ~mul_low : mul_low) : b;

  sxrv_int_adder u_add (
      .a_i(add_a), .b_i(add_b), .elem_bits_i(elem_bits), .op_i(is_sub),
      .carry_in_i(is_sub),
      .result_o(add_r), .carry_o(carry), .borrow_o(borrow), .overflow_o(overflow),
      .equal_o(), .less_signed_o(), .less_unsigned_o()
  );

  assign r  = is_macc ? add_r : mul_low;
  assign ov = is_macc ? overflow : 8'd0;
  logic unused;
  assign unused = &{1'b0, mul_high, carry, borrow};
endmodule
