// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Two-stage pipelined integer ALU for one lane.
//
// The combinational leaf `sxrv_int_alu` remains the reference/measurement unit for the
// integer group.  The lane instantiates this module instead, splitting the long
// multiplier / fixed-point / MAC combinational path into two registered stages while
// keeping throughput at one element per cycle:
//
//   operands -> stage 1: adder (non-MAC), shifter, multiplier -> p1 registers
//            -> stage 2: fixed-point leaf, MAC add, result/mask/sat select -> output
//
// A lane executes one instruction at a time, so the single adder leaf is time-shared:
// non-MAC operations use it in stage 1 on the incoming element; MAC operations do not
// need it in stage 1 (only the multiplier does) and use it in stage 2 on the registered
// product and accumulator.  No mixed-operation stream reaches this module.
//
// `slot_en_i` is the element policy's computed-slot mask, pipelined with the operands so
// `sat_o` and `mask_o` are already qualified to the elements the lane computed.

`ifndef SXRV_INT_PIPE_SV
`define SXRV_INT_PIPE_SV

module sxrv_int_pipe #(
    parameter int unsigned MAX_EPG    = 8,
    parameter int unsigned ADDER_MODE = 1
) (
    input  logic                                 clk_i,
    input  logic                                 rst_ni,
    input  logic                                 flush_i,
    input  logic                                 valid_i,
    input  logic [63:0]                          a_i,
    input  logic [63:0]                          b_i,
    input  logic [63:0]                          acc_i,
    input  logic [2:0]                           elem_bits_i,
    input  sxrv_int_pkg::alu_func_e              func_i,
    input  logic                                 signed_i,
    input  logic [1:0]                           vxrm_i,
    input  logic [MAX_EPG-1:0]                   slot_en_i,
    output logic                                 ready_o,
    output logic                                 valid_o,
    input  logic                                 accept_i,
    output logic [63:0]                          result_o,
    output logic [MAX_EPG-1:0]                   sat_o,
    output logic [MAX_EPG-1:0]                   mask_o
);

  logic                         p1_valid_q;
  logic [63:0]                  p1_a_q, p1_b_q, p1_acc_q;
  logic [2:0]                   p1_elem_bits_q;
  sxrv_int_pkg::alu_func_e      p1_func_q;
  logic                         p1_signed_q;
  logic [1:0]                   p1_vxrm_q;
  logic [MAX_EPG-1:0]           p1_slot_en_q;
  logic [63:0]                  p1_add_result_q;
  logic [MAX_EPG-1:0]           p1_add_carry_q, p1_add_borrow_q;
  logic [MAX_EPG-1:0]           p1_add_overflow_q, p1_add_equal_q;
  logic [MAX_EPG-1:0]           p1_add_less_s_q, p1_add_less_u_q;
  logic [63:0]                  p1_mul_low_q, p1_mul_high_q;
  logic [63:0]                  p1_shift_result_q;

  function automatic logic is_mulacc(input sxrv_int_pkg::alu_func_e f);
    case (f)
      sxrv_int_pkg::AF_MACC, sxrv_int_pkg::AF_NMSAC,
      sxrv_int_pkg::AF_MADD, sxrv_int_pkg::AF_NMSUB: is_mulacc = 1'b1;
      default: is_mulacc = 1'b0;
    endcase
  endfunction

  function automatic logic is_mulsub(input sxrv_int_pkg::alu_func_e f);
    case (f)
      sxrv_int_pkg::AF_NMSAC, sxrv_int_pkg::AF_NMSUB: is_mulsub = 1'b1;
      default: is_mulsub = 1'b0;
    endcase
  endfunction

  function automatic logic is_sub_op(input sxrv_int_pkg::alu_func_e f);
    case (f)
      sxrv_int_pkg::AF_SUB, sxrv_int_pkg::AF_RSUB,
      sxrv_int_pkg::AF_VSSUB, sxrv_int_pkg::AF_VSSUBU,
      sxrv_int_pkg::AF_NMSAC, sxrv_int_pkg::AF_NMSUB: is_sub_op = 1'b1;
      default: is_sub_op = 1'b0;
    endcase
  endfunction

  // ---------------------------------------------------------------------------
  // Stage 1: multiplier, shifter and the shared adder for non-MAC operations
  // ---------------------------------------------------------------------------
  logic [63:0] mul_a, mul_b;
  logic        mul_signed_a, mul_signed_b;
  logic [63:0] mul_low, mul_high;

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
      default: ;
    endcase
  end

  sxrv_int_mul #(
      .MAX_EPG (MAX_EPG)
  ) u_mul (
      .a_i        (mul_a),
      .b_i        (mul_b),
      .elem_bits_i(elem_bits_i),
      .signed_a_i (mul_signed_a),
      .signed_b_i (mul_signed_b),
      .low_o      (mul_low),
      .high_o     (mul_high)
  );

  logic [1:0] shift_op;
  logic [2:0] shift_rmode;
  logic       shift_round;
  logic [63:0] shift_result;
  logic [MAX_EPG-1:0] shift_guard, shift_sticky, shift_lsb;

  always_comb begin
    case (func_i)
      sxrv_int_pkg::AF_SLL:  shift_op = 2'd2;
      sxrv_int_pkg::AF_SRA,
      sxrv_int_pkg::AF_SSRA: shift_op = 2'd1;
      default:               shift_op = 2'd0;
    endcase
  end
  always_comb begin
    case (vxrm_i)
      2'b00:   shift_rmode = 3'd4;
      2'b01:   shift_rmode = 3'd0;
      2'b10:   shift_rmode = 3'd1;
      default: shift_rmode = 3'd5;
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

  logic [63:0] mac_add_a, mac_add_b, adder_a, adder_b;
  logic [2:0]  adder_elem_bits;
  logic        adder_sub;
  logic        adder_stage2;
  logic [63:0] add_result;
  logic [MAX_EPG-1:0] add_carry, add_borrow, add_overflow, add_equal;
  logic [MAX_EPG-1:0] add_less_s, add_less_u;

  assign adder_stage2 = p1_valid_q && is_mulacc(p1_func_q);

  always_comb begin
    if ((p1_func_q == sxrv_int_pkg::AF_MACC) || (p1_func_q == sxrv_int_pkg::AF_NMSAC))
      mac_add_a = p1_acc_q;
    else
      mac_add_a = p1_a_q;
    mac_add_b = p1_mul_low_q;
  end

  always_comb begin
    if (adder_stage2) begin
      adder_a         = mac_add_a;
      adder_b         = mac_add_b;
      adder_elem_bits = p1_elem_bits_q;
      adder_sub       = is_mulsub(p1_func_q);
    end else begin
      adder_a         = (func_i == sxrv_int_pkg::AF_RSUB) ? b_i : a_i;
      adder_b         = (func_i == sxrv_int_pkg::AF_RSUB) ? a_i : b_i;
      adder_elem_bits = elem_bits_i;
      adder_sub       = is_sub_op(func_i);
    end
  end

  sxrv_int_adder #(
      .MAX_EPG (MAX_EPG),
      .MODE    (ADDER_MODE)
  ) u_adder (
      .a_i            (adder_a),
      .b_i            (adder_b),
      .elem_bits_i    (adder_elem_bits),
      .op_i           (adder_sub),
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
  // Stage 2: fixed-point leaf, min/max, result and mask selection
  // ---------------------------------------------------------------------------
  logic [63:0] sat_result, avg_result, smul_result;
  logic [7:0]  fixed_sat_flags;

  sxrv_int_fixed #(
      .MAX_EPG (MAX_EPG)
  ) u_fixed (
      .a_i         (p1_a_q),
      .b_i         (p1_b_q),
      .acc_i       (p1_acc_q),
      .add_result  (p1_add_result_q),
      .add_carry   (8'(p1_add_carry_q)),
      .add_borrow  (8'(p1_add_borrow_q)),
      .add_overflow(8'(p1_add_overflow_q)),
      .mul_low     (p1_mul_low_q),
      .mul_high    (p1_mul_high_q),
      .elem_bits_i (p1_elem_bits_q),
      .func_i      (p1_func_q),
      .vxrm_i      (p1_vxrm_q),
      .sat_result  (sat_result),
      .avg_result  (avg_result),
      .smul_result (smul_result),
      .sat_flags   (fixed_sat_flags)
  );

  logic [MAX_EPG-1:0] less_bit;
  logic [63:0] less_mask, mm_result;
  always_comb begin
    for (int unsigned k = 0; k < MAX_EPG; k++)
      less_bit[k] = p1_signed_q ? p1_add_less_s_q[k] : p1_add_less_u_q[k];
  end
  always_comb begin
    less_mask = '0;
    case (p1_elem_bits_q)
      3'b000: for (int k = 0; k < 8; k++) less_mask[k*8  +: 8]  = {8{less_bit[k]}};
      3'b001: for (int k = 0; k < 4; k++) less_mask[k*16 +: 16] = {16{less_bit[k]}};
      3'b010: begin
        less_mask[31:0]  = {32{less_bit[0]}};
        less_mask[63:32] = {32{less_bit[1]}};
      end
      default: less_mask = {64{less_bit[0]}};
    endcase
  end
  assign mm_result = (p1_func_q == sxrv_int_pkg::AF_MAX)
                   ? ((p1_b_q & less_mask) | (p1_a_q & ~less_mask))
                   : ((p1_a_q & less_mask) | (p1_b_q & ~less_mask));

  logic [MAX_EPG-1:0] slot_valid;
  always_comb begin
    case (p1_elem_bits_q)
      3'b000: slot_valid = {MAX_EPG{1'b1}};
      3'b001: slot_valid = {MAX_EPG{1'b1}} >> 4;
      3'b010: slot_valid = {MAX_EPG{1'b1}} >> 6;
      default: slot_valid = {MAX_EPG{1'b1}} >> 7;
    endcase
  end

  logic [63:0] mulh_result;
  assign mulh_result = ((p1_func_q == sxrv_int_pkg::AF_MULH) ||
                        (p1_func_q == sxrv_int_pkg::AF_MULHU) ||
                        (p1_func_q == sxrv_int_pkg::AF_MULHSU))
                     ? p1_mul_high_q : p1_mul_low_q;

  always_comb begin
    case (p1_func_q)
      sxrv_int_pkg::AF_ADD,
      sxrv_int_pkg::AF_SUB,
      sxrv_int_pkg::AF_RSUB: result_o = p1_add_result_q;
      sxrv_int_pkg::AF_MIN,
      sxrv_int_pkg::AF_MAX:  result_o = mm_result;
      sxrv_int_pkg::AF_AND:  result_o = p1_a_q & p1_b_q;
      sxrv_int_pkg::AF_OR:   result_o = p1_a_q | p1_b_q;
      sxrv_int_pkg::AF_XOR:  result_o = p1_a_q ^ p1_b_q;
      sxrv_int_pkg::AF_MOVE: result_o = p1_b_q;
      sxrv_int_pkg::AF_SLL,
      sxrv_int_pkg::AF_SRL,
      sxrv_int_pkg::AF_SRA,
      sxrv_int_pkg::AF_SSRL,
      sxrv_int_pkg::AF_SSRA: result_o = p1_shift_result_q;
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
      default:                result_o = '0;
    endcase
  end

  always_comb begin
    mask_o = '0;
    case (p1_func_q)
      sxrv_int_pkg::AF_MSEQ:
        mask_o = p1_slot_en_q & slot_valid & p1_add_equal_q;
      sxrv_int_pkg::AF_MSNE:
        mask_o = p1_slot_en_q & slot_valid & ~p1_add_equal_q;
      sxrv_int_pkg::AF_MSLT:
        mask_o = p1_slot_en_q & slot_valid & p1_add_less_s_q;
      sxrv_int_pkg::AF_MSLTU:
        mask_o = p1_slot_en_q & slot_valid & p1_add_less_u_q;
      sxrv_int_pkg::AF_MSLE:
        mask_o = p1_slot_en_q & slot_valid & (p1_add_less_s_q | p1_add_equal_q);
      sxrv_int_pkg::AF_MSLEU:
        mask_o = p1_slot_en_q & slot_valid & (p1_add_less_u_q | p1_add_equal_q);
      default: ;
    endcase
  end
  assign sat_o = p1_slot_en_q & fixed_sat_flags[MAX_EPG-1:0];

  // ---------------------------------------------------------------------------
  // Handshake
  // ---------------------------------------------------------------------------
  logic in_ready_c;
  assign in_ready_c = !p1_valid_q || accept_i;
  assign ready_o    = in_ready_c;
  assign valid_o    = p1_valid_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      p1_valid_q <= 1'b0;
    end else if (flush_i) begin
      p1_valid_q <= 1'b0;
    end else if (in_ready_c) begin
      p1_valid_q <= valid_i;
    end
  end

  always_ff @(posedge clk_i) begin
    if (in_ready_c && valid_i) begin
      p1_a_q             <= a_i;
      p1_b_q             <= b_i;
      p1_acc_q           <= acc_i;
      p1_elem_bits_q     <= elem_bits_i;
      p1_func_q          <= func_i;
      p1_signed_q        <= signed_i;
      p1_vxrm_q          <= vxrm_i;
      p1_slot_en_q       <= slot_en_i;
      p1_add_result_q    <= add_result;
      p1_add_carry_q     <= add_carry;
      p1_add_borrow_q    <= add_borrow;
      p1_add_overflow_q  <= add_overflow;
      p1_add_equal_q     <= add_equal;
      p1_add_less_s_q    <= add_less_s;
      p1_add_less_u_q    <= add_less_u;
      p1_mul_low_q       <= mul_low;
      p1_mul_high_q      <= mul_high;
      p1_shift_result_q  <= shift_result;
    end
  end

  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_ok;
  assign unused_ok = &{1'b0, shift_guard, shift_sticky, shift_lsb};
  /* verilator lint_on UNUSEDSIGNAL */

endmodule

`endif
