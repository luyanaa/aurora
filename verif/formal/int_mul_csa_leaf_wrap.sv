// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Synthesis wrapper exposing the shared-CSA multiplier candidate with the same product
// interface as sxrv_int_mul (acc=0 / product-only mode).
module int_mul_csa_leaf_wrap (
    input  logic [63:0] a_i,
    input  logic [63:0] b_i,
    input  logic [2:0]  elem_bits_i,
    input  logic        signed_a_i,
    input  logic        signed_b_i,
    output logic [63:0] low_o,
    output logic [63:0] high_o
);
  sxrv_int_mul_csa u_csa (
      .a_i(a_i), .b_i(b_i), .acc_i(64'd0), .elem_bits_i(elem_bits_i),
      .signed_a_i(signed_a_i), .signed_b_i(signed_b_i),
      .is_mac_i(1'b0), .is_sub_i(1'b0),
      .low_o(low_o), .high_o(high_o)
  );
endmodule
