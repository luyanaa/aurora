// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The integer ALU of one lane: the element-wise operations of the integer group.
//
// The ALU is a *composition* rather than a single structure, and that is a decision with a
// reason behind it. The integer datapath has three structures of its own - the adder, the
// shifter and the multiplier - and each of them carries an internal choice: the adder has
// three candidate structures (per-element, guard-bit and wide), the shifter has a
// partitioning choice, the multiplier has a width choice. A choice needs a leaf that can
// be measured on its own, so each structure is a leaf of its own.
//
// The *selection* between them is not a structure: it is a function of the operation, and
// the operation is known when the instruction is decoded. Putting that selection in the
// lane would put a mux and a decode in the lane, and the lane's job is the policy - which
// elements are computed, which are preserved and which are written. So the lane
// instantiates one leaf, this one, and this leaf instantiates the structures it needs.
//
// Three things about the arithmetic are worth stating before the code, because each is a
// place where a plausible-looking implementation is wrong:
//
//   * The operand order is RVV's, not the C one. `a` is vs2 and `b` is vs1, and the result
//     is `vs2 op vs1` - except for vrsub, whose result is `vs1 - vs2`. A single
//     subtraction therefore serves both vsub and vrsub, with the operands swapped for the
//     second, and the *only* thing that distinguishes them is which way round the operands
//     go. Getting that wrong turns vrsub into vsub, which is a silent wrong answer rather
//     than a fault.
//
//   * The element width is a property of the operation, not of the storage. A 64-bit
//     granule holds one 64-bit element, two 32-bit elements, four 16-bit ones, or eight
//     8-bit ones. The elements are independent: each has its own add, its own shift amount
//     and its own comparison, and neither a carry nor a borrow nor a shift crosses an
//     element boundary. A 64-bit add over the granule at SEW 32 would carry out of the
//     low element into the high one, which is exactly the defect a packed datapath exists
//     to avoid.
//
//   * The shift amount is masked to log2(SEW) bits, as the specification requires:
//     vsll.vv with an amount of 64 at SEW 64 shifts by zero, because 64 masked to six bits
//     is zero - and a shifter that took the raw amount would be asked to shift a 64-bit
//     element by 64, which is not a defined operation. The amount comes from the
//     corresponding element of `b`, not one amount for the granule.
//
// Two of the groups are element-local in a stronger sense than "the elements are
// independent", and that is what keeps the datapath smaller than it looks:
//
//   * The bitwise group (and, or, xor, move) is a granule-wide operation. A bit of an
//     element is a bit of the granule, and no bitwise operation moves a bit from one
//     element to another, so one 64-bit gate *is* the partitioned operation at every
//     width. The group needs no width case at all.
//
//   * The comparison that min and max need is the adder's comparison. The adder already
//     produces a per-element "less" flag, signed and unsigned, so the select is a mux on
//     that flag; a second comparator here would be a second copy of hardware the adder has
//     already built.
//
// The multiplication is *not* element-local in that sense, and the difference is worth
// stating because the same argument that makes the bitwise group granule-wide would make
// the multiplier granule-wide too, and would be wrong: a 64-bit product's bits above the
// low half of an element carry into the next element, so the low half of an element's
// product is not the low half of the granule's product. The multiplier therefore stays
// per element.
//
// `elem_bits_i` is the 3-bit RVV vsew code (the same encoding as the package's VSEW_8 /
// VSEW_16 / VSEW_32 / VSEW_64 constants), because a 3-bit port cannot carry the literal
// widths 8/16/32/64. Any code other than the four defined widths selects 64 bits, so an
// unknown or reserved SEW keeps the wide behaviour instead of producing X.

`ifndef SXRV_INT_ALU_SV
`define SXRV_INT_ALU_SV

module sxrv_int_alu #(
    // The adder structure the arithmetic is built on: 0 = A0, one local adder per element;
    // 1 = A1, one expanded adder with a guard bit per element (the default); 2 = A2, one
    // 80-bit adder per element. The choice is a parameter rather than a decision in the
    // code because it is an area decision, and ppa/flows/int_alu_area.py measures all
    // three through this leaf.
    parameter int unsigned ADDER_MODE = 1
) (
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

  // The number of element slots a granule can hold: eight, which is the narrowest width
  // (SEW 8) over a 64-bit granule. It is the adder's MAX_EPG, and the two are tied
  // together below, so they cannot drift apart.
  localparam int unsigned MAX_EPG = 8;

  // ---------------------------------------------------------------------------
  // The arithmetic core: the adder
  //
  // The adder owns the add, the subtract and the comparison, because those three are one
  // structure: the comparison of the adder is the comparison min and max need, and the
  // carry of the adder is the carry the carry group needs. The adder also produces the
  // overflow the saturating group needs and the equality the compare group needs; those
  // two groups are later milestones, and the flags are computed and held here in the
  // meantime (see the sink at the end of the module).
  // ---------------------------------------------------------------------------
  logic [63:0]        add_result;
  logic [MAX_EPG-1:0] add_carry, add_borrow, add_overflow, add_equal;
  logic [MAX_EPG-1:0] add_less_s, add_less_u;

  // vrsub is vs1 - vs2, so the operands enter the adder the other way round. Everything
  // else keeps RVV's order: vs2 op vs1.
  logic        is_rsub, is_sub;
  logic [63:0] adder_a, adder_b;

  assign is_rsub = (func_i == sxrv_int_pkg::AF_RSUB);
  assign is_sub  = (func_i == sxrv_int_pkg::AF_SUB) || is_rsub;
  assign adder_a = is_rsub ? b_i : a_i;
  assign adder_b = is_rsub ? a_i : b_i;

  sxrv_int_adder #(
      .MAX_EPG (MAX_EPG),
      .MODE    (ADDER_MODE)
  ) u_adder (
      .a_i            (adder_a),
      .b_i            (adder_b),
      .elem_bits_i    (elem_bits_i),
      .op_i           (is_sub),
      // The carry-in of the carry group (vadc, vsbc) is a vector operand of its own - the
      // carry bits of the previous operation - and it is not wired yet. The group arrives
      // with the compare group, which is where the mask operand arrives.
      .carry_in_i     (1'b0),
      .result_o       (add_result),
      .carry_o        (add_carry),
      .borrow_o       (add_borrow),
      .overflow_o     (add_overflow),
      .equal_o        (add_equal),
      .less_signed_o  (add_less_s),
      .less_unsigned_o(add_less_u)
  );

  // ---------------------------------------------------------------------------
  // min and max: the adder's comparison and a select
  //
  // One element at a time, because the comparison is per element: the flag of element k
  // says whether element k of vs2 is smaller than element k of vs1, and the select picks
  // the one that is kept. min keeps the smaller, max the larger.
  //
  // The select is done with a mask rather than by extracting the elements and putting
  // them back, and the reason is the cost. Extracting element k needs a shift by
  // k * element_width, and the element width is a runtime value, so the extraction is a
  // barrel shifter - one per element slot, over a 64-bit granule, for a comparison that
  // only needs a bit per element. Expanding the adder's flags into a mask instead needs
  // a replication per element at a *constant* position, which is a wire, not a shifter.
  //
  // The four cases below also cover the whole granule at every width: a 64-bit granule
  // holds eight 8-bit elements, four 16-bit ones, two 32-bit ones or one 64-bit one, so
  // there is no bit of the granule that belongs to no element, and no mask bit is left
  // undefined.
  // ---------------------------------------------------------------------------
  logic [MAX_EPG-1:0] less_bit;
  logic [63:0]       less_mask;

  always_comb begin
    for (int unsigned k = 0; k < MAX_EPG; k++)
      less_bit[k] = signed_i ? add_less_s[k] : add_less_u[k];
  end

  always_comb begin
    less_mask = '0;
    case (elem_bits_i)
      3'b000: for (int k = 0; k < 8; k++) less_mask[k*8  +: 8]  = {8{less_bit[k]}};
      3'b001: for (int k = 0; k < 4; k++) less_mask[k*16 +: 16] = {16{less_bit[k]}};
      3'b010: begin
        less_mask[31:0]  = {32{less_bit[0]}};
        less_mask[63:32] = {32{less_bit[1]}};
      end
      default: less_mask = {64{less_bit[0]}};
    endcase
  end

  logic [63:0] mm_result;

  assign mm_result = (func_i == sxrv_int_pkg::AF_MAX)
                   ? ((b_i & less_mask) | (a_i & ~less_mask))
                   : ((a_i & less_mask) | (b_i & ~less_mask));

  // ---------------------------------------------------------------------------
  // The shift and the multiply: the two that are not element-local
  //
  // The shift amount is per element and is masked to log2(SEW) bits, so the amount of
  // element k comes from element k of `b`. The multiplier is per element because a
  // product's high half carries into the next element - see the header.
  // ---------------------------------------------------------------------------
  function automatic logic [63:0] alu64(input sxrv_int_pkg::alu_func_e f,
                                        input logic [63:0]        a,
                                        input logic [63:0]        b);
    logic [63:0] r;
    begin
      case (f)
        sxrv_int_pkg::AF_SLL:  r = a << b[5:0];          // the amount is masked to log2(SEW) bits
        sxrv_int_pkg::AF_SRL:  r = a >> b[5:0];
        sxrv_int_pkg::AF_SRA:  r = $signed(a) >>> b[5:0];
        sxrv_int_pkg::AF_MUL:  r = a * b;
        default:               r = a;
      endcase
      alu64 = r;
    end
  endfunction

  // One 32-bit element. The halves of a granule are independent, so this is the same
  // function at half the width - including the shift mask, which is one bit narrower.
  function automatic logic [31:0] alu32(input sxrv_int_pkg::alu_func_e f,
                                        input logic [31:0]        a,
                                        input logic [31:0]        b);
    logic [31:0] r;
    begin
      case (f)
        sxrv_int_pkg::AF_SLL:  r = a << b[4:0];
        sxrv_int_pkg::AF_SRL:  r = a >> b[4:0];
        sxrv_int_pkg::AF_SRA:  r = $signed(a) >>> b[4:0];
        sxrv_int_pkg::AF_MUL:  r = a * b;
        default:               r = a;
      endcase
      alu32 = r;
    end
  endfunction

  // One 16-bit element: same operations, with a 4-bit shift mask.
  function automatic logic [15:0] alu16(input sxrv_int_pkg::alu_func_e f,
                                        input logic [15:0]        a,
                                        input logic [15:0]        b);
    logic [15:0] r;
    begin
      case (f)
        sxrv_int_pkg::AF_SLL:  r = a << b[3:0];
        sxrv_int_pkg::AF_SRL:  r = a >> b[3:0];
        sxrv_int_pkg::AF_SRA:  r = $signed(a) >>> b[3:0];
        sxrv_int_pkg::AF_MUL:  r = a * b;
        default:               r = a;
      endcase
      alu16 = r;
    end
  endfunction

  // One 8-bit element: same operations, with a 3-bit shift mask.
  function automatic logic [7:0] alu8(input sxrv_int_pkg::alu_func_e f,
                                      input logic [7:0]         a,
                                      input logic [7:0]         b);
    logic [7:0] r;
    begin
      case (f)
        sxrv_int_pkg::AF_SLL:  r = a << b[2:0];
        sxrv_int_pkg::AF_SRL:  r = a >> b[2:0];
        sxrv_int_pkg::AF_SRA:  r = $signed(a) >>> b[2:0];
        sxrv_int_pkg::AF_MUL:  r = a * b;
        default:               r = a;
      endcase
      alu8 = r;
    end
  endfunction

  // The width-generic path: each slice of the granule is an independent element, so the
  // functions above only ever see one slice and no carry, borrow or shift can reach a
  // neighbour.
  logic [63:0] wide_result;

  always_comb begin
    case (elem_bits_i)
      3'b000: begin
        for (int i = 0; i < 8; i++)
          wide_result[i*8 +: 8] = alu8(func_i, a_i[i*8 +: 8], b_i[i*8 +: 8]);
      end
      3'b001: begin
        for (int i = 0; i < 4; i++)
          wide_result[i*16 +: 16] = alu16(func_i, a_i[i*16 +: 16], b_i[i*16 +: 16]);
      end
      3'b010: begin
        wide_result[31:0]  = alu32(func_i, a_i[31:0],  b_i[31:0]);
        wide_result[63:32] = alu32(func_i, a_i[63:32], b_i[63:32]);
      end
      default: begin
        wide_result = alu64(func_i, a_i, b_i);
      end
    endcase
  end

  // ---------------------------------------------------------------------------
  // The result
  //
  // The groups are selected by the operation, and the selection is the only thing this
  // leaf adds to the structures it composes. The bitwise group is granule-wide: a bit of
  // an element is a bit of the granule, and no bitwise operation moves a bit between
  // elements, so one 64-bit gate is the partitioned operation at every width.
  // ---------------------------------------------------------------------------
  always_comb begin
    case (func_i)
      sxrv_int_pkg::AF_ADD,
      sxrv_int_pkg::AF_SUB,
      sxrv_int_pkg::AF_RSUB:  result_o = add_result;
      sxrv_int_pkg::AF_MIN,
      sxrv_int_pkg::AF_MAX:   result_o = mm_result;
      sxrv_int_pkg::AF_AND:   result_o = a_i & b_i;
      sxrv_int_pkg::AF_OR:    result_o = a_i | b_i;
      sxrv_int_pkg::AF_XOR:   result_o = a_i ^ b_i;
      sxrv_int_pkg::AF_MOVE:  result_o = b_i;
      default:                 result_o = wide_result;
    endcase
  end

  // ---------------------------------------------------------------------------
  // The flags that have no consumer yet
  //
  // The carry and the borrow are the carry group's, the overflow is the saturating
  // group's and the equality is the compare group's; all three groups are later
  // milestones, and all three read these flags rather than recomputing them. They are
  // folded into a sink rather than left open, so that the port list stays honest and the
  // sink is where the next milestone looks.
  // ---------------------------------------------------------------------------
  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_flags;
  /* verilator lint_on UNUSEDSIGNAL */
  assign unused_flags = ^{add_carry, add_borrow, add_overflow, add_equal};

endmodule

`endif
