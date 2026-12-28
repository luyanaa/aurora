// Copyright 2025 Aurora / SX-RV contributors
// Licensed under SHL-2.0 (see LICENSE).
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
//     s = 0 leaves the element unchanged with guard = sticky = 0. sticky_o is reported
//     as 0 when round_i is 0 (no rounding decision is made); guard_o and retained_lsb_o
//     are computed from the definition in both modes.
//
// S1: one shared six-stage barrel shifter.  Each stage shifts the whole granule by a
// power of two (1, 2, 4, 8, 16, 32) and the per-element boundary masks stop bits crossing
// an element edge.  The stage select bits are broadcast per element and the boundary
// masks are generated once from elem_bits_i.  The discarded bits are collected at the
// element edge during the same stages: the stage's guard candidate is the bit adjacent to
// the surviving range, and all other discarded bits (plus an earlier stage's guard when a
// later stage shifts further) accumulate into sticky.
//
// `elem_bits_i` is the 3-bit RVV vsew code (0=8, 1=16, 2=32, 3=64); any other code selects
// 64 bits, because a 3-bit port cannot carry the literal widths.
//
// The per-element helper is written as a combinational pipeline rather than a function
// returning a structure: the formal flow reads this file through the yosys front end, and
// yosys does not support structures returned from functions.  The guard/sticky/lsb outputs
// remain packed bit vectors.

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

  // Per-stage element-boundary control, and the per-element control bits.
  logic [63:0] keep_r [0:5];        // right shift: bit p takes old p+d
  logic [63:0] keep_l [0:5];        // left  shift: bit p takes old p-d
  logic [63:0] sel    [0:5];        // this element's shift amount has bit j set
  logic [63:0] gsrc_r [0:5];        // source position of stage j's right-shift guard
  logic [63:0] gsrc_l [0:5];        // source position of stage j's left-shift guard
  logic [63:0] sign_bits;           // the sign bit of each element, broadcast over the element
  logic [63:0] elem_base_mask;      // one bit at each element's LSB position
  logic [63:0] elem_top_mask;       // one bit at each element's MSB position

  always_comb begin
    sign_bits      = 64'd0;
    elem_base_mask = 64'd0;
    elem_top_mask  = 64'd0;
    for (int j = 0; j < 6; j++) begin
      keep_r[j] = 64'd0;
      keep_l[j] = 64'd0;
      sel[j]    = 64'd0;
      gsrc_r[j] = 64'd0;
      gsrc_l[j] = 64'd0;
    end

    case (elem_bits_i)
      3'b000: begin // SEW 8: eight elements, 3-stage amounts
        for (int k = 0; k < 8; k++) begin
          elem_base_mask[k*8]    = 1'b1;
          elem_top_mask [k*8+7]  = 1'b1;
          for (int p = 0; p < 8; p++) begin
            sign_bits[k*8+p] = a_i[k*8+7];
            for (int j = 0; j < 6; j++) begin
              if (j < 3) begin
                sel[j][k*8+p] = b_i[k*8+j];
                if (p < 8 - (1 << j)) keep_r[j][k*8+p] = 1'b1;
                if (p >= (1 << j))    keep_l[j][k*8+p] = 1'b1;
              end
            end
          end
          for (int j = 0; j < 3; j++) begin
            gsrc_r[j][k*8 + (1 << j) - 1] = 1'b1;
            gsrc_l[j][k*8 + 8 - (1 << j)] = 1'b1;
          end
        end
      end
      3'b001: begin // SEW 16: four elements, 4-stage amounts
        for (int k = 0; k < 4; k++) begin
          elem_base_mask[k*16]    = 1'b1;
          elem_top_mask [k*16+15] = 1'b1;
          for (int p = 0; p < 16; p++) begin
            sign_bits[k*16+p] = a_i[k*16+15];
            for (int j = 0; j < 6; j++) begin
              if (j < 4) begin
                sel[j][k*16+p] = b_i[k*16+j];
                if (p < 16 - (1 << j)) keep_r[j][k*16+p] = 1'b1;
                if (p >= (1 << j))     keep_l[j][k*16+p] = 1'b1;
              end
            end
          end
          for (int j = 0; j < 4; j++) begin
            gsrc_r[j][k*16 + (1 << j) - 1] = 1'b1;
            gsrc_l[j][k*16 + 16 - (1 << j)] = 1'b1;
          end
        end
      end
      3'b010: begin // SEW 32: two elements, 5-stage amounts
        for (int k = 0; k < 2; k++) begin
          elem_base_mask[k*32]    = 1'b1;
          elem_top_mask [k*32+31] = 1'b1;
          for (int p = 0; p < 32; p++) begin
            sign_bits[k*32+p] = a_i[k*32+31];
            for (int j = 0; j < 6; j++) begin
              if (j < 5) begin
                sel[j][k*32+p] = b_i[k*32+j];
                if (p < 32 - (1 << j)) keep_r[j][k*32+p] = 1'b1;
                if (p >= (1 << j))     keep_l[j][k*32+p] = 1'b1;
              end
            end
          end
          for (int j = 0; j < 5; j++) begin
            gsrc_r[j][k*32 + (1 << j) - 1] = 1'b1;
            gsrc_l[j][k*32 + 32 - (1 << j)] = 1'b1;
          end
        end
      end
      default: begin // SEW 64: one element, 6-stage amount
        elem_base_mask[0]  = 1'b1;
        elem_top_mask [63] = 1'b1;
        for (int j = 0; j < 6; j++) begin
          sel[j] = {64{b_i[j]}};
          for (int p = 0; p < 64; p++) begin
            sign_bits[p] = a_i[63];
            if (p < 64 - (1 << j)) keep_r[j][p] = 1'b1;
            if (p >= (1 << j))     keep_l[j][p] = 1'b1;
          end
          gsrc_r[j][(1 << j) - 1] = 1'b1;
          gsrc_l[j][64 - (1 << j)] = 1'b1;
        end
      end
    endcase
  end

  // The shared six-stage barrel shifter, plus guard/sticky collection from the bits
  // each stage drops at the element boundary.
  logic [63:0] raw_result;
  logic [63:0] guard_r_base;   // right-shift guard, held at each element's base bit
  logic [63:0] guard_l_top;    // left-shift guard, held at each element's top bit
  logic [63:0] sticky_bits;    // OR of all discarded bits, held inside their element range

  always_comb begin
    logic [63:0] cur, old_cur, rsh, lsh, fill, cand, exitb;
    logic [63:0] pend_r, pend_l, gval;
    integer      d;

    cur       = a_i;
    pend_r    = 64'd0;
    pend_l    = 64'd0;
    sticky_bits = 64'd0;
    old_cur   = 64'd0;
    rsh       = 64'd0;
    lsh       = 64'd0;
    fill      = 64'd0;
    cand      = 64'd0;
    exitb     = 64'd0;
    gval      = 64'd0;

    for (int j = 0; j < 6; j++) begin
      d = 1 << j;
      old_cur = cur;
      rsh = old_cur >> d;
      lsh = old_cur << d;
      fill = 64'd0;

      if (op_i == 2'd2) begin
        // Left shift: keep bits that draw from p-d, drop the top d bits.
        cand = lsh & keep_l[j];
        exitb = old_cur & ~keep_r[j];
        // A previous stage's guard becomes sticky when this stage shifts further.
        sticky_bits = sticky_bits | (pend_l & sel[j])
                                 | (exitb & ~gsrc_l[j] & sel[j]);
        gval = (old_cur << (d - 1)) & elem_top_mask;
        pend_l = (pend_l & ~(sel[j] & elem_top_mask))
               | (gval & sel[j] & elem_top_mask);
        cur = (old_cur & ~sel[j]) | (cand & sel[j]);
      end else begin
        // Right shift: logical fills with zero, arithmetic with the element sign.
        fill = (op_i == 2'd1) ? sign_bits : 64'd0;
        cand = (rsh & keep_r[j]) | (fill & ~keep_r[j]);
        exitb = old_cur & ~keep_l[j];
        sticky_bits = sticky_bits | (pend_r & sel[j])
                                 | (exitb & ~gsrc_r[j] & sel[j]);
        gval = (old_cur >> (d - 1)) & elem_base_mask;
        pend_r = (pend_r & ~(sel[j] & elem_base_mask))
               | (gval & sel[j] & elem_base_mask);
        cur = (old_cur & ~sel[j]) | (cand & sel[j]);
      end
    end

    raw_result   = cur;
    guard_r_base = pend_r;
    guard_l_top  = pend_l;
  end

  // Pack per-element flags and the pre-rounding sign/LSB bits out of the result.
  logic [7:0] guard_pack, sticky_pack, lsb_pack, sign_pack;

  always_comb begin
    guard_pack  = 8'd0;
    sticky_pack = 8'd0;
    lsb_pack    = 8'd0;
    sign_pack   = 8'd0;
    case (elem_bits_i)
      3'b000: begin
        for (int k = 0; k < 8; k++) begin
          guard_pack[k]  = (op_i == 2'd2) ? guard_l_top[k*8+7] : guard_r_base[k*8];
          sticky_pack[k] = |sticky_bits[k*8 +: 8];
          lsb_pack[k]    = raw_result[k*8];
          sign_pack[k]   = raw_result[k*8+7];
        end
      end
      3'b001: begin
        for (int k = 0; k < 4; k++) begin
          guard_pack[k]  = (op_i == 2'd2) ? guard_l_top[k*16+15] : guard_r_base[k*16];
          sticky_pack[k] = |sticky_bits[k*16 +: 16];
          lsb_pack[k]    = raw_result[k*16];
          sign_pack[k]   = raw_result[k*16+15];
        end
      end
      3'b010: begin
        for (int k = 0; k < 2; k++) begin
          guard_pack[k]  = (op_i == 2'd2) ? guard_l_top[k*32+31] : guard_r_base[k*32];
          sticky_pack[k] = |sticky_bits[k*32 +: 32];
          lsb_pack[k]    = raw_result[k*32];
          sign_pack[k]   = raw_result[k*32+31];
        end
      end
      default: begin
        guard_pack[0]  = (op_i == 2'd2) ? guard_l_top[63] : guard_r_base[0];
        sticky_pack[0] = |sticky_bits[63:0];
        lsb_pack[0]    = raw_result[0];
        sign_pack[0]   = raw_result[63];
      end
    endcase
  end

  // Rounding increment, computed from the packed flags for all element slots.  Slots
  // beyond the active width have all-zero flags, so their increment stays zero.
  logic [7:0] inc;
  always_comb begin
    inc = 8'd0;
    if (round_i) begin
      for (int k = 0; k < 8; k++) begin
        case (rmode_i)
          3'd0:    inc[k] = guard_pack[k] && (sticky_pack[k] || lsb_pack[k]);
          3'd1:    inc[k] = 1'b0;
          3'd2:    inc[k] = (guard_pack[k] || sticky_pack[k]) && sign_pack[k];
          3'd3:    inc[k] = (guard_pack[k] || sticky_pack[k]) && !sign_pack[k];
          default: inc[k] = guard_pack[k];
        endcase
      end
    end
  end

  // Add the rounding increment inside each element without letting a wrap carry into
  // the next element: each slice adds its own one-bit increment at the element's width.
  logic [63:0] final_result;
  always_comb begin
    final_result = 64'd0;
    case (elem_bits_i)
      3'b000: begin
        for (int k = 0; k < 8; k++) begin
          final_result[k*8 +: 8] = raw_result[k*8 +: 8] + {7'd0, inc[k]};
        end
      end
      3'b001: begin
        for (int k = 0; k < 4; k++) begin
          final_result[k*16 +: 16] = raw_result[k*16 +: 16] + {15'd0, inc[k]};
        end
      end
      3'b010: begin
        for (int k = 0; k < 2; k++) begin
          final_result[k*32 +: 32] = raw_result[k*32 +: 32] + {31'd0, inc[k]};
        end
      end
      default: begin
        final_result = raw_result + {63'd0, inc[0]};
      end
    endcase
  end

  always_comb begin
    result_o       = final_result;
    guard_o        = '0;
    sticky_o       = '0;
    retained_lsb_o = '0;
    guard_o[MAX_EPG-1:0]        = guard_pack[MAX_EPG-1:0];
    sticky_o[MAX_EPG-1:0]       = round_i ? sticky_pack[MAX_EPG-1:0] : '0;
    retained_lsb_o[MAX_EPG-1:0] = lsb_pack[MAX_EPG-1:0];
  end

endmodule

`endif
