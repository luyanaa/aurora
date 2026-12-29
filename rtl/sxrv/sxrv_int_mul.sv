// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Integer multiplier for one 64-bit storage granule partitioned into elements.
//
// Two properties are pinned by the bench:
//   - the elements are independent: an element's product never carries into the next one;
//   - the full 2*SEW product is available as the packed low and high SEW-bit halves, with
//     the sign of each operand selected independently (vmulhsu mixes signed vs2 with
//     unsigned vs1).
//
// Size and layout.  Like the shifter, the leaf is built as four constant-width slices
// (`sxrv_int_mul_w`, W = 8, 16, 32, 64) so each slice's element layout is a compile-time
// constant, and one result mux selects by the vsew code.  The low half is identical for
// signed and unsigned operands; the high half depends on the two signedness selects.
//
// The product is formed in a 2*W-bit signed container and both halves are sliced from it.
// For an unsigned product whose bit 2*W-1 is one, the bits are still the exact low 2*W bits
// of the mathematical product, which is all the caller needs from the low/high halves.

`ifndef SXRV_INT_MUL_SV
`define SXRV_INT_MUL_SV

module sxrv_int_mul_w #(
    parameter int unsigned W = 64
) (
    input  logic [63:0] a_i,
    input  logic [63:0] b_i,
    input  logic        signed_a_i,
    input  logic        signed_b_i,
    output logic [63:0] low_o,
    output logic [63:0] high_o
);

  localparam int unsigned EPG = 64 / W;
  // Signed/unsigned operands widened to W+1 bits so the full product fits in 2*(W+1)
  // bits without a 128-by-128 multiplier at W=64: an unsigned W-bit operand fits in a
  // positive (W+1)-bit signed field, and a signed operand sign-extends into it.
  localparam int unsigned PW = W + 1;

  always_comb begin
    logic signed [PW-1:0] ea, eb;
    logic signed [2*PW-1:0] ep;
    logic [W-1:0] av, bv;
    ea = '0; eb = '0; ep = '0;
    av = '0; bv = '0;
    low_o  = '0;
    high_o = '0;
    for (int unsigned k = 0; k < EPG; k++) begin
      av = a_i[k*W +: W];
      bv = b_i[k*W +: W];
      if (signed_a_i)
        ea = $signed({av[W-1], av});
      else
        ea = $signed({1'b0, av});
      if (signed_b_i)
        eb = $signed({bv[W-1], bv});
      else
        eb = $signed({1'b0, bv});
      ep = ea * eb;
      low_o [k*W +: W] = ep[W-1:0];
      high_o[k*W +: W] = ep[2*W-1:W];
    end
  end

endmodule

module sxrv_int_mul #(
    parameter integer MAX_EPG = 8
) (
    input  logic [63:0]        a_i,
    input  logic [63:0]        b_i,
    input  logic [2:0]         elem_bits_i,   // 0=8, 1=16, 2=32, 3=64
    input  logic               signed_a_i,
    input  logic               signed_b_i,
    output logic [63:0]        low_o,
    output logic [63:0]        high_o
);

  logic [63:0] low_w  [0:3];
  logic [63:0] high_w [0:3];

  sxrv_int_mul_w #(.W(8)) u_w8 (
      .a_i(a_i), .b_i(b_i), .signed_a_i(signed_a_i), .signed_b_i(signed_b_i),
      .low_o(low_w[0]), .high_o(high_w[0])
  );
  sxrv_int_mul_w #(.W(16)) u_w16 (
      .a_i(a_i), .b_i(b_i), .signed_a_i(signed_a_i), .signed_b_i(signed_b_i),
      .low_o(low_w[1]), .high_o(high_w[1])
  );
  sxrv_int_mul_w #(.W(32)) u_w32 (
      .a_i(a_i), .b_i(b_i), .signed_a_i(signed_a_i), .signed_b_i(signed_b_i),
      .low_o(low_w[2]), .high_o(high_w[2])
  );
  sxrv_int_mul_w #(.W(64)) u_w64 (
      .a_i(a_i), .b_i(b_i), .signed_a_i(signed_a_i), .signed_b_i(signed_b_i),
      .low_o(low_w[3]), .high_o(high_w[3])
  );

  always_comb begin
    case (elem_bits_i)
      3'b000: begin low_o = low_w[0]; high_o = high_w[0]; end
      3'b001: begin low_o = low_w[1]; high_o = high_w[1]; end
      3'b010: begin low_o = low_w[2]; high_o = high_w[2]; end
      default: begin low_o = low_w[3]; high_o = high_w[3]; end
    endcase
  end

endmodule

`endif
