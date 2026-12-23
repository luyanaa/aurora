// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Formal harness for sxrv_int_alu: the partitioned ALU must equal an independent
// per-element reference.
//
// The bench (verif/tb_sxrv_int_alu.sv) checks the ALU against a per-width reference on
// 65771 vectors, which is a lot of vectors but still a sample: a partition bug that needs
// a particular pair of neighbouring elements can hide between two vectors that the bench
// never pairs. Here the ALU is proved equal to a reference that is written the other way
// round - one generic function, applied to each element in turn, with the element width
// as data rather than as four copies of the code.
//
// The reference is deliberately *not* the DUT written differently: the DUT has four
// width-specific functions and slices the granule by hand, while the reference has one
// function that masks the operands to the element width, computes, and masks the result.
// The two agree only if the DUT's per-width code is right.
//
// The harness is combinational: every input is free, so the proof covers all four widths,
// all fourteen functions, both signednesses, and every pair of operands.

module fv_int_alu (
    input logic [63:0] a,
    input logic [63:0] b,
    input logic [2:0]  ew,      // the RVV vsew code: 000 = 8, 001 = 16, 010 = 32, 011 = 64
    input logic [4:0]  func,    // mirrors sxrv_int_pkg::alu_func_e
    input logic        sgn      // signed comparison, for the min/max functions
);

  // The function codes as plain numbers. They mirror the package's enumeration, and the
  // harness deliberately does not import it: a reference that reads the same constants
  // as the DUT proves less than one that reads its own.
  localparam logic [4:0] F_NONE = 5'd0;
  localparam logic [4:0] F_ADD  = 5'd1;
  localparam logic [4:0] F_SUB  = 5'd2;
  localparam logic [4:0] F_RSUB = 5'd3;
  localparam logic [4:0] F_AND  = 5'd4;
  localparam logic [4:0] F_OR   = 5'd5;
  localparam logic [4:0] F_XOR  = 5'd6;
  localparam logic [4:0] F_SLL  = 5'd7;
  localparam logic [4:0] F_SRL  = 5'd8;
  localparam logic [4:0] F_SRA  = 5'd9;
  localparam logic [4:0] F_MIN  = 5'd10;
  localparam logic [4:0] F_MAX  = 5'd11;
  localparam logic [4:0] F_MUL  = 5'd12;
  localparam logic [4:0] F_MOVE = 5'd13;

  // One element, computed generically: the operands are masked to the element width,
  // the operation is done in 64 bits, and the result is masked back.
  function automatic logic [63:0] ref_elem(input int unsigned w,
                                            input logic [4:0]  f,
                                            input logic        s,
                                            input logic [63:0] av,
                                            input logic [63:0] bv);
    logic [63:0] mask, am, bm, r, amx, bmx;
    begin
      mask = (64'(1) << w) - 64'(1);
      am   = av & mask;
      bm   = bv & mask;
      // The signed value of an element, without a variable-width replication: setting
      // the bits above the element to the sign bit is the same thing.
      amx  = am[w-1] ? (am | ~mask) : am;
      bmx  = bm[w-1] ? (bm | ~mask) : bm;
      case (f)
        F_ADD:  r = am + bm;
        F_SUB:  r = am - bm;
        F_RSUB: r = bm - am;
        F_AND:  r = am & bm;
        F_OR:   r = am | bm;
        F_XOR:  r = am ^ bm;
        // The amount is masked to log2(SEW) bits, so an amount of 64 at SEW 64 shifts by zero.
        F_SLL:  r = am << (bm & (w - 1));
        F_SRL:  r = am >> (bm & (w - 1));
        F_SRA:  r = $signed(amx) >>> (bm & (w - 1));
        F_MIN:  r = (s ? ($signed(amx) < $signed(bmx)) : (am < bm)) ? am : bm;
        F_MAX:  r = (s ? ($signed(amx) > $signed(bmx)) : (am > bm)) ? am : bm;
        F_MUL:  r = am * bm;
        F_MOVE: r = bm;
        default: r = am;
      endcase
      ref_elem = r & mask;
    end
  endfunction

  // The whole granule, one element at a time. Each width has its own loop over the
  // elements, and each loop has a constant bound: the number of elements is what the
  // width says it is, not something the loop has to discover.
  logic [63:0] exp;
  always_comb begin
    exp = '0;
    case (ew)
      3'b000: begin
        for (int k = 0; k < 8; k++)
          exp[k*8 +: 8] = ref_elem(8, func, sgn, a[k*8 +: 8], b[k*8 +: 8]);
      end
      3'b001: begin
        for (int k = 0; k < 4; k++)
          exp[k*16 +: 16] = ref_elem(16, func, sgn, a[k*16 +: 16], b[k*16 +: 16]);
      end
      3'b010: begin
        for (int k = 0; k < 2; k++)
          exp[k*32 +: 32] = ref_elem(32, func, sgn, a[k*32 +: 32], b[k*32 +: 32]);
      end
      default: begin
        exp[63:0] = ref_elem(64, func, sgn, a[63:0], b[63:0]);
      end
    endcase
  end

  // The DUT.
  sxrv_int_pkg::alu_func_e f;
  assign f = func;

  logic [63:0] got;
  sxrv_int_alu dut (
      .a_i(a), .b_i(b), .elem_bits_i(ew), .func_i(f), .signed_i(sgn),
      .result_o(got)
  );

  always_comb begin
    assert (got === exp);
  end

endmodule
