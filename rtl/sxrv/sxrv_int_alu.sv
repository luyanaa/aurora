// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The integer ALU of one lane: the operations that are element-wise and produce an
// element of the same width.
//
// Three things are worth stating before the code, because each is a place where a
// plausible-looking implementation is wrong:
//
//   * The operand order is RVV's, not the C one. `a` is vs2 and `b` is vs1, and the
//     result is `vs2 op vs1` - except for vrsub, whose result is `vs1 - vs2`. A single
//     subtraction therefore serves both vsub and vrsub, with the operands swapped for
//     the second, and the *only* thing that distinguishes them is which way round the
//     operands go. Getting that wrong turns vrsub into vsub, which is a silent wrong
//     answer rather than a fault.
//
//   * The element width is a property of the operation, not of the storage. A 64-bit
//     granule holds one 64-bit element, two 32-bit elements, four 16-bit ones, or eight
//     8-bit ones. The elements are independent: each has its own add, its own shift
//     amount and its own comparison, and neither a carry nor a borrow nor a shift crosses
//     an element boundary. A 64-bit add over the granule at SEW 32 would carry out of the
//     low element into the high one, which is exactly the defect a packed datapath exists
//     to avoid.
//
//   * The shift amount is masked to log2(SEW) bits, as the specification requires:
//     vsll.vv with an amount of 64 at SEW 64 shifts by zero, because 64 masked to six
//     bits is zero - and a shifter that took the raw amount would be asked to shift a
//     64-bit element by 64, which is not a defined operation. The amount comes from the
//     corresponding element of `b`, not one amount for the granule.
//
// The comparison functions are signed or unsigned on the same bit pattern, so the
// signedness is an input rather than a second set of functions.
//
// `elem_bits_i` is the 3-bit RVV vsew code (the same encoding as the package's VSEW_8 /
// VSEW_16 / VSEW_32 / VSEW_64 constants), because a 3-bit port cannot carry the literal
// widths 8/16/32/64. Any code other than the four defined widths selects 64 bits, so an
// unknown or reserved SEW keeps the wide behaviour instead of producing X.

`ifndef SXRV_INT_ALU_SV
`define SXRV_INT_ALU_SV

module sxrv_int_alu (
    // The first source operand: vs2, one 64-bit storage granule.
    input  logic [63:0]           a_i,
    // The second source operand: vs1, or the broadcast scalar or immediate that replaces
    // it in the .vx and .vi formats.
    input  logic [63:0]           b_i,
    // The element width as an RVV vsew code: 000 = 8, 001 = 16, 010 = 32, 011 = 64.
    input  logic [2:0]            elem_bits_i,
    input  sxrv_int_pkg::alu_func_e   func_i,
    // Signed comparison, for the min/max functions.
    input  logic                  signed_i,
    output logic [63:0]           result_o
);

  // One 64-bit element.
  function automatic logic [63:0] alu64(input sxrv_int_pkg::alu_func_e f,
                                        input logic               s,
                                        input logic [63:0]        a,
                                        input logic [63:0]        b);
    logic [63:0] r;
    begin
      case (f)
        sxrv_int_pkg::AF_ADD:  r = a + b;
        sxrv_int_pkg::AF_SUB:  r = a - b;
        sxrv_int_pkg::AF_RSUB: r = b - a;               // vrsub: vs1 - vs2
        sxrv_int_pkg::AF_AND:  r = a & b;
        sxrv_int_pkg::AF_OR:   r = a | b;
        sxrv_int_pkg::AF_XOR:  r = a ^ b;
        sxrv_int_pkg::AF_SLL:  r = a << b[5:0];          // the amount is masked to log2(SEW) bits
        sxrv_int_pkg::AF_SRL:  r = a >> b[5:0];
        sxrv_int_pkg::AF_SRA:  r = $signed(a) >>> b[5:0];
        sxrv_int_pkg::AF_MIN:  r = (s ? ($signed(a) < $signed(b)) : (a < b)) ? a : b;
        sxrv_int_pkg::AF_MAX:  r = (s ? ($signed(a) > $signed(b)) : (a > b)) ? a : b;
        sxrv_int_pkg::AF_MUL:  r = a * b;
        sxrv_int_pkg::AF_MOVE: r = b;
        default:           r = a;
      endcase
      alu64 = r;
    end
  endfunction

  // One 32-bit element. The halves of a granule are independent, so this is the same
  // function at half the width - including the shift mask, which is one bit narrower.
  function automatic logic [31:0] alu32(input sxrv_int_pkg::alu_func_e f,
                                        input logic               s,
                                        input logic [31:0]        a,
                                        input logic [31:0]        b);
    logic [31:0] r;
    begin
      case (f)
        sxrv_int_pkg::AF_ADD:  r = a + b;
        sxrv_int_pkg::AF_SUB:  r = a - b;
        sxrv_int_pkg::AF_RSUB: r = b - a;
        sxrv_int_pkg::AF_AND:  r = a & b;
        sxrv_int_pkg::AF_OR:   r = a | b;
        sxrv_int_pkg::AF_XOR:  r = a ^ b;
        sxrv_int_pkg::AF_SLL:  r = a << b[4:0];
        sxrv_int_pkg::AF_SRL:  r = a >> b[4:0];
        sxrv_int_pkg::AF_SRA:  r = $signed(a) >>> b[4:0];
        sxrv_int_pkg::AF_MIN:  r = (s ? ($signed(a) < $signed(b)) : (a < b)) ? a : b;
        sxrv_int_pkg::AF_MAX:  r = (s ? ($signed(a) > $signed(b)) : (a > b)) ? a : b;
        sxrv_int_pkg::AF_MUL:  r = a * b;
        sxrv_int_pkg::AF_MOVE: r = b;
        default:           r = a;
      endcase
      alu32 = r;
    end
  endfunction

  // One 16-bit element: same operations, with a 4-bit shift mask.
  function automatic logic [15:0] alu16(input sxrv_int_pkg::alu_func_e f,
                                        input logic               s,
                                        input logic [15:0]        a,
                                        input logic [15:0]        b);
    logic [15:0] r;
    begin
      case (f)
        sxrv_int_pkg::AF_ADD:  r = a + b;
        sxrv_int_pkg::AF_SUB:  r = a - b;
        sxrv_int_pkg::AF_RSUB: r = b - a;
        sxrv_int_pkg::AF_AND:  r = a & b;
        sxrv_int_pkg::AF_OR:   r = a | b;
        sxrv_int_pkg::AF_XOR:  r = a ^ b;
        sxrv_int_pkg::AF_SLL:  r = a << b[3:0];
        sxrv_int_pkg::AF_SRL:  r = a >> b[3:0];
        sxrv_int_pkg::AF_SRA:  r = $signed(a) >>> b[3:0];
        sxrv_int_pkg::AF_MIN:  r = (s ? ($signed(a) < $signed(b)) : (a < b)) ? a : b;
        sxrv_int_pkg::AF_MAX:  r = (s ? ($signed(a) > $signed(b)) : (a > b)) ? a : b;
        sxrv_int_pkg::AF_MUL:  r = a * b;
        sxrv_int_pkg::AF_MOVE: r = b;
        default:           r = a;
      endcase
      alu16 = r;
    end
  endfunction

  // One 8-bit element: same operations, with a 3-bit shift mask.
  function automatic logic [7:0] alu8(input sxrv_int_pkg::alu_func_e f,
                                      input logic               s,
                                      input logic [7:0]         a,
                                      input logic [7:0]         b);
    logic [7:0] r;
    begin
      case (f)
        sxrv_int_pkg::AF_ADD:  r = a + b;
        sxrv_int_pkg::AF_SUB:  r = a - b;
        sxrv_int_pkg::AF_RSUB: r = b - a;
        sxrv_int_pkg::AF_AND:  r = a & b;
        sxrv_int_pkg::AF_OR:   r = a | b;
        sxrv_int_pkg::AF_XOR:  r = a ^ b;
        sxrv_int_pkg::AF_SLL:  r = a << b[2:0];
        sxrv_int_pkg::AF_SRL:  r = a >> b[2:0];
        sxrv_int_pkg::AF_SRA:  r = $signed(a) >>> b[2:0];
        sxrv_int_pkg::AF_MIN:  r = (s ? ($signed(a) < $signed(b)) : (a < b)) ? a : b;
        sxrv_int_pkg::AF_MAX:  r = (s ? ($signed(a) > $signed(b)) : (a > b)) ? a : b;
        sxrv_int_pkg::AF_MUL:  r = a * b;
        sxrv_int_pkg::AF_MOVE: r = b;
        default:           r = a;
      endcase
      alu8 = r;
    end
  endfunction

  // Partition the granule by element width. Each slice is an independent element; the
  // arithmetic functions above only see one slice, so no carry, borrow or shift can
  // reach a neighbour. The 32- and 64-bit paths are the original two paths unchanged, so
  // their results stay bit-identical to the pre-generic module.
  always_comb begin
    case (elem_bits_i)
      3'b000: begin
        for (int i = 0; i < 8; i++)
          result_o[i*8 +: 8] = alu8(func_i, signed_i, a_i[i*8 +: 8], b_i[i*8 +: 8]);
      end
      3'b001: begin
        for (int i = 0; i < 4; i++)
          result_o[i*16 +: 16] = alu16(func_i, signed_i, a_i[i*16 +: 16], b_i[i*16 +: 16]);
      end
      3'b010: begin
        result_o[31:0]  = alu32(func_i, signed_i, a_i[31:0],  b_i[31:0]);
        result_o[63:32] = alu32(func_i, signed_i, a_i[63:32], b_i[63:32]);
      end
      default: begin
        result_o = alu64(func_i, signed_i, a_i, b_i);
      end
    endcase
  end

endmodule

`endif
