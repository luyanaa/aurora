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
    // The number of element slots a granule can hold: eight, which is the narrowest width
    // (SEW 8) over a 64-bit granule. It is the adder's MAX_EPG and the shifter's, and the
    // three are tied together below, so they cannot drift apart.
    parameter int unsigned MAX_EPG = 8,
    // The adder structure the arithmetic is built on: 0 = A0, one local adder per element;
    // 1 = A1, one expanded adder with a guard bit per element (the default); 2 = A2, one
    // 80-bit adder per element. The choice is a parameter rather than a decision in the
    // code because it is an area decision, and ppa/flows/int_alu_area.py measures all
    // three through this leaf.
    parameter int unsigned ADDER_MODE = 1,
    // Measurement option: when 0 the multiplier leaf is omitted so the rest of the ALU can
    // be weighed without it.  The functional lane always keeps the default 1.
    parameter bit INCLUDE_MUL = 1'b1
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
    // Old destination (the accumulator/merge source) for the multiply-add group.
    input  logic [63:0]           acc_i,
    // Fixed-point rounding mode vxrm[1:0] (00 rnu, 01 rne, 10 rdn, 11 rod).
    input  logic [1:0]            vxrm_i,
    output logic [63:0]           result_o,
    // Per-slot saturation event for the saturating fixed-point operations.
    output logic [MAX_EPG-1:0]    sat_o,
    // The compare group's result: one bit per element slot, the predicate of that element.
    //
    // The compare group does not produce a vector of elements - it produces a mask, and a
    // mask is a bit per element, not an element per bit. The bits therefore come out of
    // this leaf on their own port rather than through the result: a result port would have
    // to carry them as 64-bit elements with the predicate in the low bit of each, and the
    // consumer would then have to *extract* one bit out of every element slot - a shift by
    // a runtime width, per slot, which is a barrel shifter per slot. A bit that arrives
    // where it is wanted costs nothing; the same bit arriving in the wrong place costs a
    // shifter per element.
    output logic [MAX_EPG-1:0]    mask_o
);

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
  // ---------------------------------------------------------------------------
  // Fixed-point helpers and the multiplier leaf
  // ---------------------------------------------------------------------------
  logic [63:0] add_result;
  logic [MAX_EPG-1:0] add_carry, add_borrow, add_overflow, add_equal;
  logic [MAX_EPG-1:0] add_less_s, add_less_u;

  // The integer multiplier is a leaf of its own. Its operands are muxed because vmadd /
  // vnmsub multiply vs1 by the old destination, while the other forms multiply vs2 by vs1.
  logic [63:0] mul_a, mul_b;
  logic        mul_signed_a, mul_signed_b;
  logic [63:0] mul_low_r, mul_high_r;
  logic        is_mulacc;

  always_comb begin
    mul_a = a_i;
    mul_b = b_i;
    if ((func_i == sxrv_int_pkg::AF_MADD) || (func_i == sxrv_int_pkg::AF_NMSUB)) begin
      mul_a = b_i;
      mul_b = acc_i;
    end
    mul_signed_a = 1'b0;
    mul_signed_b = 1'b0;
    case (func_i)
      sxrv_int_pkg::AF_MULH,
      sxrv_int_pkg::AF_SMUL: begin
        mul_signed_a = 1'b1;
        mul_signed_b = 1'b1;
      end
      sxrv_int_pkg::AF_MULHSU: begin
        mul_signed_a = 1'b1;
        mul_signed_b = 1'b0;
      end
      sxrv_int_pkg::AF_MULHU: begin
        mul_signed_a = 1'b0;
        mul_signed_b = 1'b0;
      end
      default: ;
    endcase
  end

  generate
    if (INCLUDE_MUL) begin : gen_mul
      sxrv_int_mul #(
          .MAX_EPG (MAX_EPG)
      ) u_mul (
          .a_i        (mul_a),
          .b_i        (mul_b),
          .elem_bits_i(elem_bits_i),
          .signed_a_i (mul_signed_a),
          .signed_b_i (mul_signed_b),
          .low_o      (mul_low_r),
          .high_o     (mul_high_r)
      );
    end else begin : gen_nomul
      assign mul_low_r  = 64'd0;
      assign mul_high_r = 64'd0;
    end
  endgenerate

  // vrsub is vs1 - vs2, so the operands enter the adder the other way round. Everything
  // else keeps RVV's order: vs2 op vs1.  The multiply-add group reuses the same adder:
  // addend +/- low(product), with the addend selected per operation.
  logic        is_rsub, is_sub, is_sat_sub, is_mulsub;
  logic [63:0] adder_a, adder_b;

  assign is_rsub   = (func_i == sxrv_int_pkg::AF_RSUB);
  assign is_sat_sub = (func_i == sxrv_int_pkg::AF_VSSUB) || (func_i == sxrv_int_pkg::AF_VSSUBU);
  assign is_mulacc = (func_i == sxrv_int_pkg::AF_MACC) || (func_i == sxrv_int_pkg::AF_NMSAC) ||
                     (func_i == sxrv_int_pkg::AF_MADD) || (func_i == sxrv_int_pkg::AF_NMSUB);
  assign is_mulsub = (func_i == sxrv_int_pkg::AF_NMSAC) || (func_i == sxrv_int_pkg::AF_NMSUB);
  assign is_sub    = (func_i == sxrv_int_pkg::AF_SUB) || is_rsub || is_sat_sub || is_mulsub;

  always_comb begin
    adder_a = a_i;
    adder_b = b_i;
    if (is_rsub) begin
      adder_a = b_i;
      adder_b = a_i;
    end else if (is_mulacc) begin
      if ((func_i == sxrv_int_pkg::AF_MACC) || (func_i == sxrv_int_pkg::AF_NMSAC)) begin
        adder_a = acc_i;
        adder_b = mul_low_r;
      end else begin
        adder_a = a_i;
        adder_b = mul_low_r;
      end
    end
  end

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
  // The shift: a leaf of its own
  //
  // The shift amount is per element and is masked to log2(SEW) bits, so the amount of
  // element k comes from element k of `b`. The shifter is the leaf `sxrv_int_shift`, and
  // the ALU instantiates it for the same reason it instantiates the adder: a structure
  // that can be measured on its own belongs in a leaf of its own, and the selection
  // between structures is a function of the operation, which is known at decode.
  //
  // The shifter also produces the guard bit, the sticky bit and the retained LSB - the
  // three facts a rounding shift needs. They are computed here and not yet used: the
  // rounding shifts (vssrl, vssra) belong to the fixed-point milestone, which is also
  // where the rounding mode (vxrm) arrives. Computing them now costs nothing extra
  // inside the shifter, and it means the fixed-point milestone has no reason to touch
  // the shifter's structure at all.
  // ---------------------------------------------------------------------------
  logic [1:0]         shift_op;
  logic [2:0]         shift_rmode;
  logic               shift_round;
  logic [63:0]        shift_result;
  logic [MAX_EPG-1:0] shift_guard, shift_sticky, shift_lsb;

  // The shifter's own encoding of the direction: 0 = logical right, 1 = arithmetic
  // right, 2 = left. The mapping is the operation, so it is a case and not a parameter.
  always_comb begin
    case (func_i)
      sxrv_int_pkg::AF_SLL:  shift_op = 2'd2;
      sxrv_int_pkg::AF_SRA,
      sxrv_int_pkg::AF_SSRA: shift_op = 2'd1;
      default:               shift_op = 2'd0;
    endcase
  end

  // Map the architectural 2-bit vxrm to the shifter's 3-bit rounding selector. The
  // selector's saturating-adder definition is in sxrv_int_shift: 0 rne, 1 rdn/truncate,
  // 4 round-nearest-up (increment on guard), 5 round-to-odd.
  always_comb begin
    case (vxrm_i)
      2'b00:   shift_rmode = 3'd4;   // rnu: inc = guard
      2'b01:   shift_rmode = 3'd0;   // rne
      2'b10:   shift_rmode = 3'd1;   // rdn
      default: shift_rmode = 3'd5;   // rod
    endcase
  end
  assign shift_round = (func_i == sxrv_int_pkg::AF_SSRL) ||
                       (func_i == sxrv_int_pkg::AF_SSRA);

  sxrv_int_shift #(
      .MAX_EPG (MAX_EPG)
  ) u_shift (
      .a_i            (a_i),
      .b_i            (b_i),
      .elem_bits_i    (elem_bits_i),
      .op_i           (shift_op),
      .rmode_i        (shift_rmode),
      .round_i        (shift_round),
      .result_o       (shift_result),
      .guard_o        (shift_guard),
      .sticky_o       (shift_sticky),
      .retained_lsb_o (shift_lsb)
  );

  // ---------------------------------------------------------------------------
  // The compare group: the adder's comparison, one bit per element
  //
  // The six comparisons are the adder's: the adder already builds the equality and the
  // two orderings per element, so the compare group is a selection among flags the
  // hardware has already produced. A second comparator here would be a second copy of
  // hardware the adder has already built.
  //
  // The order is RVV's: the comparison is vs2 against vs1, so the predicate means
  // "vs2 < vs1" (signed for vmslt and vmsle, unsigned for vmsltu and vmsleu). A
  // comparison whose operands are the wrong way round is a silent wrong answer rather
  // than a fault, so the order is worth stating.
  //
  // "Less than or equal" is the order or the equality, not a third comparison: the
  // adder's order flag is strict, and a <= b is (a < b) or (a == b).
  //
  // The slots that hold an element. At SEW 64 only slot 0 holds one, and the adder
  // reports no flag for a slot that holds no element - it reports "not equal", because
  // it has no equality to report. That is the right answer to a question about an
  // element and the wrong answer to a question about a slot, and the two differ for
  // "not equal": a comparison that inverts a flag would otherwise turn "there is no
  // element here" into "the two elements differ", a predicate about a value that does
  // not exist. The qualifier is what tells the two apart.
  logic [MAX_EPG-1:0] slot_valid;

  always_comb begin
    case (elem_bits_i)
      3'b000: slot_valid = {MAX_EPG{1'b1}};
      3'b001: slot_valid = {MAX_EPG{1'b1}} >> 4;
      3'b010: slot_valid = {MAX_EPG{1'b1}} >> 6;
      default: slot_valid = {MAX_EPG{1'b1}} >> 7;
    endcase
  end

  always_comb begin
    mask_o = '0;
    case (func_i)
      sxrv_int_pkg::AF_MSEQ:
        for (int k = 0; k < MAX_EPG; k++) mask_o[k] = slot_valid[k] & add_equal[k];
      sxrv_int_pkg::AF_MSNE:
        for (int k = 0; k < MAX_EPG; k++) mask_o[k] = slot_valid[k] & ~add_equal[k];
      sxrv_int_pkg::AF_MSLT:
        for (int k = 0; k < MAX_EPG; k++) mask_o[k] = slot_valid[k] & add_less_s[k];
      sxrv_int_pkg::AF_MSLTU:
        for (int k = 0; k < MAX_EPG; k++) mask_o[k] = slot_valid[k] & add_less_u[k];
      sxrv_int_pkg::AF_MSLE:
        for (int k = 0; k < MAX_EPG; k++) mask_o[k] = slot_valid[k] & (add_less_s[k] | add_equal[k]);
      sxrv_int_pkg::AF_MSLEU:
        for (int k = 0; k < MAX_EPG; k++) mask_o[k] = slot_valid[k] & (add_less_u[k] | add_equal[k]);
      default: ;
    endcase
  end

  // ---------------------------------------------------------------------------
  // Fixed-point arithmetic: the saturating, averaging and fractional multiply logic is
  // a width-partitioned leaf of its own (sxrv_int_fixed).
  // ---------------------------------------------------------------------------
  logic [63:0] sat_result;
  logic [63:0] avg_result;
  logic [63:0] smul_result;
  logic [7:0]  fixed_sat_flags;

  sxrv_int_fixed #(
      .MAX_EPG (MAX_EPG)
  ) u_fixed (
      .a_i         (a_i),
      .b_i         (b_i),
      .acc_i       (acc_i),
      .add_result  (add_result),
      .add_carry   (8'(add_carry)),
      .add_borrow  (8'(add_borrow)),
      .add_overflow(8'(add_overflow)),
      .mul_low     (mul_low_r),
      .mul_high    (mul_high_r),
      .elem_bits_i (elem_bits_i),
      .func_i      (func_i),
      .vxrm_i      (vxrm_i),
      .sat_result  (sat_result),
      .avg_result  (avg_result),
      .smul_result (smul_result),
      .sat_flags   (fixed_sat_flags)
  );

  // The multiply-accumulate and saturating-average results are already in add_result or
  // avg_result; multiply high uses the multiplier's high output.
  logic [63:0] mulh_result;
  assign mulh_result = ((func_i == sxrv_int_pkg::AF_MULH) ||
                        (func_i == sxrv_int_pkg::AF_MULHU) ||
                        (func_i == sxrv_int_pkg::AF_MULHSU)) ? mul_high_r : mul_low_r;

  // The saturation event of this instruction: from the fixed-point leaf. Slots past the
  // active element count are never set by the leaf.
  assign sat_o = fixed_sat_flags[MAX_EPG-1:0];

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
      sxrv_int_pkg::AF_SLL,
      sxrv_int_pkg::AF_SRL,
      sxrv_int_pkg::AF_SRA,
      sxrv_int_pkg::AF_SSRL,
      sxrv_int_pkg::AF_SSRA:  result_o = shift_result;
      sxrv_int_pkg::AF_MUL,
      sxrv_int_pkg::AF_MULHU,
      sxrv_int_pkg::AF_MULH,
      sxrv_int_pkg::AF_MULHSU: result_o = mulh_result;
      sxrv_int_pkg::AF_MACC,
      sxrv_int_pkg::AF_NMSAC,
      sxrv_int_pkg::AF_MADD,
      sxrv_int_pkg::AF_NMSUB: result_o = add_result;
      sxrv_int_pkg::AF_VSADDU,
      sxrv_int_pkg::AF_VSADD,
      sxrv_int_pkg::AF_VSSUBU,
      sxrv_int_pkg::AF_VSSUB: result_o = sat_result;
      sxrv_int_pkg::AF_AADDU,
      sxrv_int_pkg::AF_AADD,
      sxrv_int_pkg::AF_ASUBU,
      sxrv_int_pkg::AF_ASUB:  result_o = avg_result;
      sxrv_int_pkg::AF_SMUL:  result_o = smul_result;
      // The compare group has no vector result: its result is the mask, which leaves
      // through `mask_o`. The result port is zero rather than the operand, so that a
      // consumer that ignores the mask cannot mistake the operand for an answer.
      default:                 result_o = '0;
    endcase
  end

  // ---------------------------------------------------------------------------
  // The flags that have no consumer yet
  //
  // The carry and the borrow are the carry group's, the overflow is the saturating
  // group's; all three groups are later milestones, and all three read these flags
  // rather than recomputing them. The equality and the two orderings are used - by the
  // min/max select and by the compare group - so they are not here.
  //
  // The shifter's guard bit, sticky bit and retained LSB are the rounding group's, and
  // they are folded into the same sink: the fixed-point milestone reads them out of
  // the shifter rather than rebuilding them.
  //
  // They are folded into a sink rather than left open, so that the port list stays
  // honest and the sink is where the next milestone looks.
  // ---------------------------------------------------------------------------
  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_flags;
  /* verilator lint_on UNUSEDSIGNAL */
  assign unused_flags = ^{add_borrow, shift_guard, shift_sticky, shift_lsb, fixed_sat_flags};

endmodule

`endif
