// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Formal harness for sxrv_int_adder: the three adder structures must agree, and all three
// must agree with a reference written from the specification.
//
// The bench (verif/tb_sxrv_int_adder.sv) checks the three structures against a
// per-element reference on a large stimulus, including two exhaustive 8-bit sweeps. A
// simulation that agrees on 132375 pairs has not *proved* that the structures agree, and
// the structures differ in exactly the place where a bug hides: the carry between
// elements. So the equivalence is proved here instead of sampled.
//
// The mutual agreement is not the whole proof, though, and this is the second reason the
// harness exists. Three structures that agree with each other can all three be wrong in
// the same way: a reference that they are all compared against is what turns "they agree"
// into "they are right". The reference below is written from the specification - one
// element at a time, with the operands masked to the element width and the carry-in
// applied to the lowest element only - and it is deliberately not the DUT written
// differently.
//
// The reference also covers the six per-element flags, and that is what the rest of the
// datapath is built on: the comparison of the adder is the comparison min and max use,
// the carry and the borrow are the carry group's, the overflow is the saturating group's
// and the equality is the compare group's. A flag that is only proved to agree with its
// siblings is a flag whose definition is whatever the implementation happens to do.
//
// The harness is combinational and has no clock: every input is a free variable and the
// assertions must hold for all of them. That is what "proved" means here - the width is
// an input, so all four element widths are covered by one proof, and the carry-in is an
// input, so the subtract-with-borrow-in case is covered too.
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

  // ---------------------------------------------------------------------------
  // The reference
  //
  // One element at a time, from the specification. Subtraction is a + (~b) + 1 in two's
  // complement, and on the lowest element the increment is 1 - carry_in, because
  // carry_in on a subtract is the borrow-in (a - b - carry_in) and it has to stay inside
  // element 0. The carry flag is the carry out of the element, and the borrow flag is
  // its complement on a subtraction.
  //
  // The result is packed into ref_r and each flag is one bit per element.
  // ---------------------------------------------------------------------------
  logic [63:0] ref_r;
  logic [7:0]  ref_c, ref_bw, ref_ov, ref_eq, ref_ls, ref_lu;

  always_comb begin
    logic [63:0] mask, av, bv, be, rv;
    logic [64:0] s;
    logic        cin_e, am, bm, rm;
    int unsigned width, epg, sh;
    mask = 64'hFFFF_FFFF_FFFF_FFFF;
    av = '0; bv = '0; be = '0; rv = '0; s = '0;
    cin_e = 1'b0; am = 1'b0; bm = 1'b0; rm = 1'b0;
    width = 64; epg = 1; sh = 0;
    ref_r  = '0;
    ref_c  = '0; ref_bw = '0; ref_ov = '0;
    ref_eq = '0; ref_ls = '0; ref_lu = '0;
    case (ew)
      3'b000:  begin width = 8;  mask = 64'h0000_0000_0000_00FF; end
      3'b001:  begin width = 16; mask = 64'h0000_0000_0000_FFFF; end
      3'b010:  begin width = 32; mask = 64'h0000_0000_FFFF_FFFF; end
      default: begin width = 64; mask = 64'hFFFF_FFFF_FFFF_FFFF; end
    endcase
    epg = 64 / width;
    for (int unsigned k = 0; k < 8; k++) begin
      if (k < epg) begin
        sh   = k * width;
        av   = (a >> sh) & mask;
        bv   = (b >> sh) & mask;
        be   = op ? (~bv & mask) : bv;
        cin_e = (k == 0) ? (op ? ~cin : cin) : op;
        s    = {1'b0, av} + {1'b0, be} + {64'b0, cin_e};
        rv   = s[63:0] & mask;
        ref_r = ref_r | (rv << sh);
        ref_c[k] = s[width];
        ref_bw[k] = op ? ~ref_c[k] : 1'b0;
        am = av[width - 1];
        bm = bv[width - 1];
        rm = rv[width - 1];
        ref_ov[k] = (op ? (am != bm) : (am == bm)) && (rm != am);
        ref_eq[k] = (av == bv);
        ref_lu[k] = (av < bv);
        ref_ls[k] = (am != bm) ? am : (av < bv);
      end
    end
  end

  always_comb begin
    // The results agree.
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

    // And all three are the specification.
    assert (r0 === ref_r);
    assert (r1 === ref_r);
    assert (r2 === ref_r);
    assert (c0 === ref_c);
    assert (c1 === ref_c);
    assert (c2 === ref_c);
    assert (bw0 === ref_bw);
    assert (bw1 === ref_bw);
    assert (bw2 === ref_bw);
    assert (ov0 === ref_ov);
    assert (ov1 === ref_ov);
    assert (ov2 === ref_ov);
    assert (eq0 === ref_eq);
    assert (eq1 === ref_eq);
    assert (eq2 === ref_eq);
    assert (ls0 === ref_ls);
    assert (ls1 === ref_ls);
    assert (ls2 === ref_ls);
    assert (lu0 === ref_lu);
    assert (lu1 === ref_lu);
    assert (lu2 === ref_lu);
  end

endmodule
