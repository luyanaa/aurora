// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Integer shifter for one 64-bit storage granule partitioned into elements.
//
// Three properties are easy to get wrong and are pinned by the bench:
//   - elements are independent: a shift in element k never moves a bit into or out of
//     element k+1, including the rounding increment, which must not carry across;
//   - the shift amount is per element and is masked to log2(W) bits (3/4/5/6 bits for
//     8/16/32/64), so an amount of 64 at SEW 64 is a shift by zero;
//   - the guard/sticky flags describe the bits discarded by the shift. They are defined
//     in the bit-reversed domain for a left shift (the implementation reverses each
//     element, shifts right, then reverses back), so a left shift uses the same rule as a
//     right shift applied to the reversed element:
//       right shift by s > 0: discarded bits are original a[s-1:0];
//                             guard  = a[s-1] (highest discarded bit, just below the result),
//                             sticky = OR of a[s-2:0] (the discarded bits below the guard).
//       left shift by s > 0:  discarded bits are original a[W-1:W-s]; in the reversed
//                             element they are rev[s-1:0];
//                             guard  = rev[s-1] = a[W-s],
//                             sticky = OR rev[s-2:0] = OR of a[W-1:W-s+1].
//     s == 0 leaves the element unchanged with guard = sticky = 0.
//     sticky_o is reported as 0 when round_i is 0 (no rounding decision is made);
//     guard_o and retained_lsb_o are computed from the definition in both modes.
//
// The sticky bit is the OR of the bits below the guard, and it is computed by masking
// rather than by accumulating: `sticky = |(x & ((1 << (s-1)) - 1))`. The accumulating form
// - one OR per bit position, in a chain - is smaller by about two hundred cells per
// element but it is 64 levels of logic deep, and it makes the *flag* the deepest path in
// the leaf by a factor of five. The masked form is one variable shift and one reduction,
// so the leaf's depth is the depth of the shift rather than the depth of the bit count.
//
// `elem_bits_i` is the 3-bit RVV vsew code (000 = 8, 001 = 16, 010 = 32, 011 = 64); any
// other code selects 64 bits, because a 3-bit port cannot carry the literal widths.
//
// The per-element function returns a packed vector rather than a structure, and that is not
// a style choice: the formal flow reads this file through the yosys front end, and yosys
// does not give a struct returned from a function a driver for its fields. The packed form
// is {guard, sticky, retained_lsb, result[63:0]}, and the caller unpacks it.

`ifndef SXRV_INT_SHIFT_SV
`define SXRV_INT_SHIFT_SV

module sxrv_int_shift #(
    parameter integer MAX_EPG = 8   // elements per granule at the narrowest width
) (
    input  logic [63:0]        a_i,
    input  logic [63:0]        b_i,           // the shift amount, one element per slot
    input  logic [2:0]         elem_bits_i,   // element width code: 0=8, 1=16, 2=32, 3=64
    input  logic [1:0]         op_i,          // 0 = logical right, 1 = arithmetic right, 2 = left
    input  logic [2:0]         rmode_i,       // 0=RNE 1=RTZ 2=RDN 3=RUP 4=RMM
    input  logic               round_i,       // 1 = the result is rounded (the narrowing shift)
    output logic [63:0]        result_o,
    output logic [MAX_EPG-1:0] guard_o,        // the bit just below the result's LSB, before rounding
    output logic [MAX_EPG-1:0] sticky_o,      // any discarded bit below the guard bit is set
    output logic [MAX_EPG-1:0] retained_lsb_o // the result's LSB *before* rounding
);

  // Reverse the low w bits of an element; bits at or above w are dropped.
  function automatic logic [63:0] reverse_low(input logic [63:0] x,
                                               input integer w);
    logic [63:0] r;
    begin
      r = '0;
      for (integer i = 0; i < 64; i++) begin
        if (i < w) r[i] = x[w - 1 - i];
      end
      reverse_low = r;
    end
  endfunction

  // One element. `sh` is already masked to log2(w) bits and lies in [0, w-1].
  // The result is packed: {guard, sticky, retained_lsb, result[63:0]}.
  function automatic logic [66:0] shift_elem(input logic [63:0] e,
                                              input logic [5:0]  sh,
                                              input integer w,
                                              input logic [1:0]  op,
                                              input logic [2:0]  rmode,
                                              input logic        round);
    logic [63:0] mask;
    logic [63:0] t;
    logic [63:0] fill;
    logic [63:0] rev;
    logic [63:0] trev;
    logic        g;
    logic        st;
    logic        inc;
    logic        lsb;
    integer sh_u;
    begin
      mask = (w == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << w) - 64'd1);
      e    = e & mask;
      t    = '0;
      g    = 1'b0;
      st   = 1'b0;
      sh_u = {26'd0, sh};

      if (op == 2'd2) begin
        // Left shift: reverse, shift right in the reversed domain, reverse back.
        if (sh != 6'd0) begin
          rev  = reverse_low(e, w);
          trev = rev >> sh;
          t    = reverse_low(trev & mask, w) & mask;
          g    = rev[sh_u - 1];
          st   = |(rev & ((64'd1 << (sh_u - 1)) - 64'd1));
        end else begin
          t = e;
        end
      end else begin
        if (sh != 6'd0) begin
          if (op == 2'd1) begin
            // Arithmetic right: fill the top shift bits with the element's sign bit.
            fill = mask & ~(mask >> sh);
            t    = ((e >> sh) | (e[w - 1] ? fill : 64'd0)) & mask;
          end else begin
            t    = (e >> sh) & mask;
          end
          g = e[sh_u - 1];
          st = |(e & ((64'd1 << (sh_u - 1)) - 64'd1));
        end else begin
          t = e;
        end
      end

      // The retained LSB is the LSB *before* the rounding increment: it is what tells the
      // rounding rule whether the result sits on a tie.
      lsb = t[0];

      inc = 1'b0;
      if (round) begin
        case (rmode)
          3'd0:    inc = g && (st || t[0]);          // RNE
          3'd1:    inc = 1'b0;                       // RTZ
          3'd2:    inc = (g || st) && t[w - 1];      // RDN on the signed interpretation
          3'd3:    inc = (g || st) && !t[w - 1];     // RUP on the signed interpretation
          default: inc = g;                          // RMM (and reserved codes)
        endcase
      end
      if (inc) t = (t + 64'd1) & mask;

      shift_elem = {g, round ? st : 1'b0, lsb, t};
    end
  endfunction

  always_comb begin
    integer w;
    integer epg;
    logic [63:0] mask;
    logic [5:0]  sh_mask;
    logic [63:0] e;
    logic [63:0] be;
    logic [5:0]  sh;
    logic [66:0] r;

    result_o       = '0;
    guard_o        = '0;
    sticky_o       = '0;
    retained_lsb_o = '0;
    e              = '0;
    be             = '0;
    sh             = 6'd0;
    r              = '0;

    case (elem_bits_i)
      3'b000: begin w = 8;  sh_mask = 6'h07; end
      3'b001: begin w = 16; sh_mask = 6'h0F; end
      3'b010: begin w = 32; sh_mask = 6'h1F; end
      default: begin w = 64; sh_mask = 6'h3F; end
    endcase

    epg  = 64 / w;
    mask = (w == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << w) - 64'd1);

    for (integer k = 0; k < MAX_EPG; k++) begin
      if (k < epg) begin
        e  = (a_i >> (k * w)) & mask;
        be = (b_i >> (k * w)) & mask;
        sh = be[5:0] & sh_mask;
        r  = shift_elem(e, sh, w, op_i, rmode_i, round_i);
        result_o = result_o | ((r[63:0] & mask) << (k * w));
        guard_o[k]        = r[66];
        sticky_o[k]       = r[65];
        retained_lsb_o[k] = r[64];
      end
    end
  end

endmodule

`endif
