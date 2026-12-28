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
//   - the guard/sticky flags describe the bits discarded by the shift. For a right shift
//     by s > 0 the discarded bits are a[s-1:0], guard = a[s-1] (the highest discarded bit,
//     just below the result) and sticky = OR of a[s-2:0] (the discarded bits below the
//     guard). For a left shift the same rule is applied in the bit-reversed domain, which
//     at fixed width is the closed form guard = a[W-s] and sticky = OR(a[W-1:W-s+1]).
//     s == 0 leaves the element unchanged with guard = sticky = 0. sticky_o is reported
//     as 0 when round_i is 0 (no rounding decision is made); guard_o and retained_lsb_o
//     are computed from the definition in both modes.
//
// Size and depth.  The leaf is built as four fixed-width slices (`sxrv_int_shift_w`,
// instantiated for W = 8, 16, 32, 64) and the result is muxed by the vsew code.  The
// element layout is therefore static in every slice: element k is the fixed part-select
// a[k*W +: W], the mask is the constant W-bit mask, and the element count is the
// compile-time 64/W.  The earlier generic form did the extraction with `a_i >> (k*w)` for
// a runtime width w, which made the synthesizer build runtime extraction/repacking around
// every slot: the fixed slices were 51-53 levels each, while the generic leaf they were
// composed into was 382 levels and 58 564 cells.  The four slices are dead-code-eliminated
// by the flattening flow when the vsew input is tied to a constant, which is how the
// per-width rows of `ppa/flows/int_alu_area.py` stay honest.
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

// One fixed-width slice.  All layout decisions are constants of the instantiation:
// W is 8/16/32/64, EPG = 64/W is the number of elements in the granule, and LOGW =
// log2(W) is the width of the per-element shift amount.
module sxrv_int_shift_w #(
    parameter int unsigned W = 64,
    parameter int unsigned LOGW = 6
) (
    input  logic [63:0] a_i,
    input  logic [63:0] b_i,
    input  logic [1:0]  op_i,          // 0 = logical right, 1 = arithmetic right, 2 = left
    input  logic [2:0]  rmode_i,       // 0=RNE 1=RTZ 2=RDN 3=RUP 4=RMM
    input  logic        round_i,       // 1 = the result is rounded (the narrowing shift)
    output logic [63:0] result_o,
    output logic [7:0]  guard_o,
    output logic [7:0]  sticky_o,
    output logic [7:0]  retained_lsb_o
);

  localparam int unsigned EPG = 64 / W;
  localparam logic [63:0] MASK = (W == 64) ? 64'hFFFF_FFFF_FFFF_FFFF
                                           : ((64'd1 << W) - 64'd1);
  localparam logic [5:0] SH_MASK = (LOGW == 3) ? 6'h07 :
                                    (LOGW == 4) ? 6'h0F :
                                    (LOGW == 5) ? 6'h1F : 6'h3F;

  // One element. `sh` is already masked to LOGW bits and lies in [0, W-1].
  // The result is packed: {guard, sticky, retained_lsb, result[63:0]}.
  function automatic logic [66:0] shift_elem(input logic [63:0] e,
                                              input logic [5:0]  sh,
                                              input logic [1:0]  op,
                                              input logic [2:0]  rmode,
                                              input logic        round);
    logic [63:0] t;
    logic [63:0] fill;
    logic        g;
    logic        st;
    logic        inc;
    logic        lsb;
    integer      sh_u;
    begin
      e    = e & MASK;
      t    = '0;
      g    = 1'b0;
      st   = 1'b0;
      sh_u = {26'd0, sh};

      if (op == 2'd2) begin
        // Left shift: static-width left shift; the discarded bits are the element's top
        // bits, with the guard at a[W-s] and the sticky from a[W-1:W-s+1].
        if (sh != 6'd0) begin
          t  = (e << sh_u) & MASK;
          g  = e[W - sh_u];
          st = |(e >> (W - sh_u + 1));
        end else begin
          t = e;
        end
      end else begin
        if (sh != 6'd0) begin
          if (op == 2'd1) begin
            // Arithmetic right: fill the top shift bits with the element's sign bit.
            fill = MASK & ~(MASK >> sh_u);
            t    = ((e >> sh_u) | (e[W - 1] ? fill : 64'd0)) & MASK;
          end else begin
            t    = (e >> sh_u) & MASK;
          end
          g  = e[sh_u - 1];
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
          3'd2:    inc = (g || st) && t[W - 1];      // RDN on the signed interpretation
          3'd3:    inc = (g || st) && !t[W - 1];     // RUP on the signed interpretation
          default: inc = g;                          // RMM (and reserved codes)
        endcase
      end
      if (inc) t = (t + 64'd1) & MASK;

      shift_elem = {g, round ? st : 1'b0, lsb, t};
    end
  endfunction

  always_comb begin
    logic [63:0] e;
    logic [63:0] be;
    logic [5:0]  sh;
    logic [66:0] r;

    result_o       = '0;
    guard_o        = '0;
    sticky_o       = '0;
    retained_lsb_o = '0;
    for (int k = 0; k < EPG; k++) begin
      e  = 64'(a_i[k*W +: W]);
      be = 64'(b_i[k*W +: W]);
      sh = be[5:0] & SH_MASK;
      r  = shift_elem(e, sh, op_i, rmode_i, round_i);
      result_o         = result_o | (r[63:0] << (k*W));
      guard_o[k]        = r[66];
      sticky_o[k]       = r[65];
      retained_lsb_o[k] = r[64];
    end
  end

endmodule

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

  // Four width-specialized slices.  Each slice is a separate module instance so the
  // layout inside it is a compile-time constant; the mux below is the only runtime-width
  // selection in the leaf.
  logic [63:0] w_result [0:3];
  logic [7:0]  w_guard  [0:3];
  logic [7:0]  w_sticky [0:3];
  logic [7:0]  w_lsb    [0:3];

  sxrv_int_shift_w #(.W(8),  .LOGW(3)) u_w8 (
      .a_i(a_i), .b_i(b_i), .op_i(op_i), .rmode_i(rmode_i), .round_i(round_i),
      .result_o(w_result[0]), .guard_o(w_guard[0]), .sticky_o(w_sticky[0]),
      .retained_lsb_o(w_lsb[0])
  );
  sxrv_int_shift_w #(.W(16), .LOGW(4)) u_w16 (
      .a_i(a_i), .b_i(b_i), .op_i(op_i), .rmode_i(rmode_i), .round_i(round_i),
      .result_o(w_result[1]), .guard_o(w_guard[1]), .sticky_o(w_sticky[1]),
      .retained_lsb_o(w_lsb[1])
  );
  sxrv_int_shift_w #(.W(32), .LOGW(5)) u_w32 (
      .a_i(a_i), .b_i(b_i), .op_i(op_i), .rmode_i(rmode_i), .round_i(round_i),
      .result_o(w_result[2]), .guard_o(w_guard[2]), .sticky_o(w_sticky[2]),
      .retained_lsb_o(w_lsb[2])
  );
  sxrv_int_shift_w #(.W(64), .LOGW(6)) u_w64 (
      .a_i(a_i), .b_i(b_i), .op_i(op_i), .rmode_i(rmode_i), .round_i(round_i),
      .result_o(w_result[3]), .guard_o(w_guard[3]), .sticky_o(w_sticky[3]),
      .retained_lsb_o(w_lsb[3])
  );

  always_comb begin
    result_o       = '0;
    guard_o        = '0;
    sticky_o       = '0;
    retained_lsb_o = '0;
    case (elem_bits_i)
      3'b000: begin
        result_o       = w_result[0];
        guard_o        = w_guard[0][MAX_EPG-1:0];
        sticky_o       = w_sticky[0][MAX_EPG-1:0];
        retained_lsb_o = w_lsb[0][MAX_EPG-1:0];
      end
      3'b001: begin
        result_o       = w_result[1];
        guard_o        = w_guard[1][MAX_EPG-1:0];
        sticky_o       = w_sticky[1][MAX_EPG-1:0];
        retained_lsb_o = w_lsb[1][MAX_EPG-1:0];
      end
      3'b010: begin
        result_o       = w_result[2];
        guard_o        = w_guard[2][MAX_EPG-1:0];
        sticky_o       = w_sticky[2][MAX_EPG-1:0];
        retained_lsb_o = w_lsb[2][MAX_EPG-1:0];
      end
      default: begin
        result_o       = w_result[3];
        guard_o        = w_guard[3][MAX_EPG-1:0];
        sticky_o       = w_sticky[3][MAX_EPG-1:0];
        retained_lsb_o = w_lsb[3][MAX_EPG-1:0];
      end
    endcase
  end

endmodule

`endif
