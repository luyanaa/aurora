// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Synthesis wrapper for the shared-CSA multiply-add candidate with the same ports as
// int_mul_mac_wrap.  The candidate's fused tree produces low_o; its high product is not
// needed in MAC mode.  The overflow flag is left zero because MAC uses the low product
// only in the lane and the candidate's CSA result does not form per-element adder flags.
module int_mac_csa_wrap (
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
  logic [63:0] unused_high;
  sxrv_int_mul_csa u_csa (
      .a_i(a), .b_i(b), .acc_i(acc), .elem_bits_i(elem_bits),
      .signed_a_i(signed_a), .signed_b_i(signed_b),
      .is_mac_i(is_macc), .is_sub_i(is_sub),
      .low_o(r), .high_o(unused_high)
  );
  assign ov = 8'd0;
  logic unused_ok;
  assign unused_ok = &{1'b0, unused_high};
endmodule
