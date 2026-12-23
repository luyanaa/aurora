// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Integer adder for one lane of the partitioned vector datapath. A 64-bit granule holds
// 64/W independent elements of width W (8, 16, 32 or 64), and this module adds or
// subtracts them element-wise, producing the packed result plus the per-element flags
// the rest of the lane needs: carry/borrow for vadc/vsbc, signed overflow for
// saturation, and equality/order for compare-to-mask.
//
// Three properties are easy to get wrong and are the reason this is a separate leaf:
//
//   * Elements are independent. A carry out of element k is reported in flag k and must
//     not enter element k+1; a comparison in element k must not see element k+1. The
//     per-element (A0) and wide-per-element (A2) forms get this from their structure,
//     and the guard-bit form (A1) gets it by placing an extra zero-bit between elements.
//
//   * A single guard bit per element is enough for the expanded adder (A1): the guard
//     position adds 0 + 0 + the element's carry, so it absorbs a one-bit carry and cannot
//     itself generate a carry into the next element. That keeps the whole word at
//     EPG*(W+1) <= 72 bits instead of widening each element by more than one bit.
//
//   * A subtraction is a + (~b) + 1 in two's complement, and every element needs its
//     own +1 so it computes a - b without borrowing from or into a neighbour. The
//     lowest element's increment is 1 - carry_in_i, because carry_in_i on a subtract
//     is the borrow-in (a - b - carry_in) and leaves the increment inside element 0.
//
// MODE chooses which of the three adder structures the design note compares. All three
// must produce identical results and flags:
//   MODE 0 - A0, one local adder per element (Ara-style reference).
//   MODE 1 - A1, one expanded adder with one guard bit per element (default).
//   MODE 2 - A2, one 80-bit adder per element, deliberately wider than needed.
// Any other MODE value behaves as MODE 1.

module sxrv_int_adder #(
    parameter int unsigned MAX_EPG = 8,   // elements per granule at the narrowest width
    parameter int unsigned MODE    = 1    // 0 = A0 per-element, 1 = A1 guard72 (default), 2 = A2 wide80
) (
    input  logic [63:0]        a_i,
    input  logic [63:0]        b_i,
    input  logic [2:0]         elem_bits_i,   // the element width: 8, 16, 32 or 64
    input  logic               op_i,          // 0 = a + b, 1 = a - b
    input  logic               carry_in_i,    // carry into the *lowest* element only
    output logic [63:0]        result_o,      // the packed results, one per element slot
    output logic [MAX_EPG-1:0] carry_o,       // carry out of the element
    output logic [MAX_EPG-1:0] borrow_o,      // borrow out of the element (subtraction)
    output logic [MAX_EPG-1:0] overflow_o,    // signed overflow of the element
    output logic [MAX_EPG-1:0] equal_o,       // the two elements are equal
    output logic [MAX_EPG-1:0] less_signed_o, // a < b, signed
    output logic [MAX_EPG-1:0] less_unsigned_o // a < b, unsigned
);

  // The 3-bit vsew code: 000 = 8, 001 = 16, 010 = 32, 011 = 64. Anything else is
  // treated as 64 so an unknown width never produces X.
  logic [6:0]  w;
  logic [3:0]  epg;
  logic [63:0] mask;

  always_comb begin
    case (elem_bits_i)
      3'b000: begin w = 7'd8;  epg = 4'd8; mask = 64'h0000_0000_0000_00FF; end
      3'b001: begin w = 7'd16; epg = 4'd4; mask = 64'h0000_0000_0000_FFFF; end
      3'b010: begin w = 7'd32; epg = 4'd2; mask = 64'h0000_0000_FFFF_FFFF; end
      default: begin w = 7'd64; epg = 4'd1; mask = 64'hFFFF_FFFF_FFFF_FFFF; end
    endcase
  end

  // Arithmetic results from the selected structure. Flags other than the carry/borrow
  // are derived from these data bits and the operand sign bits in a shared block.
  logic [63:0]        sum_data;
  logic [MAX_EPG-1:0] carry_bits;

  // The three structures live in one block rather than in three mutually exclusive
  // generate branches, and the reason is the one-driver rule this repository checks:
  // a signal assigned with `=` in two always_comb blocks is a violation even when the
  // blocks are in different generate branches, and the checker is textual. The mode is
  // a parameter, so the case below folds away at synthesis and only the selected
  // structure survives - which is what the area flow measures.
  always_comb begin
    logic [63:0] av, bv, bv_eff, rv;
    logic [64:0] s65;
    logic [79:0] wa, wb, ws;
    logic [72:0] exp_a, exp_b, exp_inc, exp_sum, shifted;
    logic        cin_e, inc_k;
    int unsigned sh, sh_data, sh_guard;
    av = '0; bv = '0; bv_eff = '0; rv = '0;
    s65 = '0; wa = '0; wb = '0; ws = '0;
    exp_a = '0; exp_b = '0; exp_inc = '0; exp_sum = '0; shifted = '0;
    cin_e = 1'b0; inc_k = 1'b0;
    sh = 0; sh_data = 0; sh_guard = 0;
    sum_data   = '0;
    carry_bits = '0;
    case (MODE)
      // -----------------------------------------------------------------------
      // MODE 0: A0, per-element. Each element has its own adder and its own carry
      // chain; there is no carry path between elements by construction. Costs EPG
      // separate narrow adders plus the extraction muxing around them.
      // -----------------------------------------------------------------------
      0: begin
        for (int unsigned k = 0; k < MAX_EPG; k++) begin
          if (k < int'(epg)) begin
            sh = k * int'(w);
            av = (a_i >> sh) & mask;
            bv = (b_i >> sh) & mask;
            // op_i = 1 is a + (~b) + 1, with carry_in acting as borrow-in on
            // the lowest element only (so its increment becomes 1 - carry_in).
            bv_eff = op_i ? (~bv & mask) : bv;
            cin_e  = (k == 0) ? (op_i ? ~carry_in_i : carry_in_i) : op_i;
            s65 = {1'b0, av} + {1'b0, bv_eff} + {64'b0, cin_e};
            rv = s65[63:0] & mask;
            sum_data = sum_data | (rv << sh);
            carry_bits[k] = s65[int'(w)];
          end
        end
      end
      // -----------------------------------------------------------------------
      // MODE 2: A2, wide80. One 80-bit adder per element with zero-extended
      // operands; only the low W bits (and bit W for carry) are used. Costs EPG
      // 80-bit adders, far more area than any element width needs.
      // -----------------------------------------------------------------------
      2: begin
        for (int unsigned k = 0; k < MAX_EPG; k++) begin
          if (k < int'(epg)) begin
            sh = k * int'(w);
            av = (a_i >> sh) & mask;
            bv = (b_i >> sh) & mask;
            bv_eff = op_i ? (~bv & mask) : bv;
            cin_e  = (k == 0) ? (op_i ? ~carry_in_i : carry_in_i) : op_i;
            wa = {16'b0, av};
            wb = {16'b0, bv_eff};
            ws = wa + wb + {79'b0, cin_e};
            rv = ws[63:0] & mask;
            sum_data = sum_data | (rv << sh);
            carry_bits[k] = ws[int'(w)];
          end
        end
      end
      // -----------------------------------------------------------------------
      // MODE 1: A1, guard72 (the default). One expanded adder; element k occupies
      // [k*(W+1) +: W] and the guard bit above it receives only the element's
      // carry, so carries cannot propagate between fields. Costs one adder of at
      // most 72 bits, one guard bit per element.
      // -----------------------------------------------------------------------
      default: begin
        for (int unsigned k = 0; k < MAX_EPG; k++) begin
          if (k < int'(epg)) begin
            sh_data  = k * int'(w);
            sh_guard = k * (int'(w) + 1);
            av = (a_i >> sh_data) & mask;
            bv = (b_i >> sh_data) & mask;
            bv_eff = op_i ? (~bv & mask) : bv;
            // Guard bits are left zero in both expanded operands.
            exp_a = exp_a | ({9'b0, av} << sh_guard);
            exp_b = exp_b | ({9'b0, bv_eff} << sh_guard);
            // Each subtract element needs its own +1 at its own data LSB;
            // for the lowest one that increment is 1 - carry_in.
            inc_k = (k == 0) ? (op_i ? ~carry_in_i : carry_in_i) : op_i;
            exp_inc = exp_inc | ({72'b0, inc_k} << sh_guard);
          end
        end
        exp_sum = exp_a + exp_b + exp_inc;
        for (int unsigned k = 0; k < MAX_EPG; k++) begin
          if (k < int'(epg)) begin
            sh_data  = k * int'(w);
            sh_guard = k * (int'(w) + 1);
            shifted = exp_sum >> sh_guard;
            rv = shifted[63:0] & mask;
            sum_data = sum_data | (rv << sh_data);
            carry_bits[k] = exp_sum[sh_guard + int'(w)];
          end
        end
      end
    endcase
  end

  // Flags. Overflow is computed from operand/result sign bits, not from a carry
  // chain, so it is identical in all three structures; signed order uses the sign
  // bits for the opposite-sign case and the unsigned order otherwise.
  always_comb begin
    logic [63:0] av, bv, rv;
    logic        am, bm, rm;
    int unsigned sh, wm1;
    carry_o         = carry_bits;
    borrow_o        = '0;
    overflow_o      = '0;
    equal_o         = '0;
    less_signed_o   = '0;
    less_unsigned_o = '0;
    av = '0; bv = '0; rv = '0;
    am = 1'b0; bm = 1'b0; rm = 1'b0;
    sh = 0; wm1 = int'(w) - 1;
    for (int unsigned k = 0; k < MAX_EPG; k++) begin
      if (k < int'(epg)) begin
        sh = k * int'(w);
        av = (a_i >> sh) & mask;
        bv = (b_i >> sh) & mask;
        rv = (sum_data >> sh) & mask;
        am = av[wm1];
        bm = bv[wm1];
        rm = rv[wm1];
        borrow_o[k] = op_i ? ~carry_bits[k] : 1'b0;
        overflow_o[k] = (op_i ? (am != bm) : (am == bm)) && (rm != am);
        equal_o[k] = (av == bv);
        less_unsigned_o[k] = (av < bv);
        less_signed_o[k] = (am != bm) ? am : (av < bv);
      end
    end
  end

  assign result_o = sum_data;

endmodule
