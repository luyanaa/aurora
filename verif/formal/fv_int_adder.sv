// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Formal harness for sxrv_int_adder: the three adder structures must agree.
//
// The bench (verif/tb_sxrv_int_adder.sv) checks the three structures against each other
// on a large stimulus, including two exhaustive 8-bit sweeps. A simulation that agrees on
// 132375 pairs has not *proved* that the structures agree, and the structures differ in
// exactly the place where a bug hides: the carry between elements. So the equivalence is
// proved here instead of sampled.
//
// The harness is combinational and has no clock: every input is a free variable and the
// assertions must hold for all of them. That is what "prove" means here - the width is
// an input, so all four element widths are covered by one proof, and the carry-in is an
// input, so the subtract-with-borrow case is covered too.
//
// The inputs are unconstrained, which means the proof also covers the values the bench
// never generates: an X-free but unreachable case would be a hole in the sampling, and
// there is none here.

module fv_int_adder (
    input logic [63:0] a,
    input logic [63:0] b,
    input logic [2:0]  ew,     // the RVV vsew code: 000 = 8, 001 = 16, 010 = 32, 011 = 64
    input logic        op,     // 0 = a + b, 1 = a - b
    input logic        cin     // carry into the lowest element (borrow into it on a subtract)
);

  logic [63:0] r0, r1, r2;
  logic [7:0]  c0, c1, c2;
  logic [7:0]  bw0, bw1, bw2;
  logic [7:0]  ov0, ov1, ov2;
  logic [7:0]  eq0, eq1, eq2;
  logic [7:0]  ls0, ls1, ls2;
  logic [7:0]  lu0, lu1, lu2;

  // A0: one local adder per element.
  sxrv_int_adder #(.MODE(0)) dut_a0 (
      .a_i(a), .b_i(b), .elem_bits_i(ew), .op_i(op), .carry_in_i(cin),
      .result_o(r0), .carry_o(c0), .borrow_o(bw0), .overflow_o(ov0),
      .equal_o(eq0), .less_signed_o(ls0), .less_unsigned_o(lu0)
  );

  // A1: the expanded adder with one guard bit per element. This is the default.
  sxrv_int_adder #(.MODE(1)) dut_a1 (
      .a_i(a), .b_i(b), .elem_bits_i(ew), .op_i(op), .carry_in_i(cin),
      .result_o(r1), .carry_o(c1), .borrow_o(bw1), .overflow_o(ov1),
      .equal_o(eq1), .less_signed_o(ls1), .less_unsigned_o(lu1)
  );

  // A2: the deliberately wider per-element adder.
  sxrv_int_adder #(.MODE(2)) dut_a2 (
      .a_i(a), .b_i(b), .elem_bits_i(ew), .op_i(op), .carry_in_i(cin),
      .result_o(r2), .carry_o(c2), .borrow_o(bw2), .overflow_o(ov2),
      .equal_o(eq2), .less_signed_o(ls2), .less_unsigned_o(lu2)
  );

  // The results agree.
  always_comb begin
    assert (r0 === r1);
    assert (r1 === r2);
    assert (c0 === c1);
    assert (c1 === c2);
    assert (bw0 === bw1);
    assert (bw1 === bw2);
    assert (ov0 === ov1);
    assert (ov1 === ov2);
    assert (eq0 === eq1);
    assert (eq1 === eq2);
    assert (ls0 === ls1);
    assert (ls1 === ls2);
    assert (lu0 === lu1);
    assert (lu1 === lu2);
  end

endmodule
