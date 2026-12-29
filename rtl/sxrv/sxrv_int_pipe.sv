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
//
// `MUL_IMPL` selects the multiplier structure: 0 keeps the segmented `sxrv_int_mul` and
// the stage-2 MAC adder, while 1 uses the shared-CSA `sxrv_int_mul_csa` candidate and
// fuses MAC into stage 1 (freeing the stage-2 adder and dropping the `p1_acc_q` register).
// Integer divide/remainder is multi-cycle and handled by `sxrv_int_div`: the pipe holds
// `div_busy_q` (and exposes `busy_o`) while that leaf runs, then presents the result
// through `p1_div_result_q` and the same stage-2 metadata path.

`ifndef SXRV_INT_PIPE_SV
`define SXRV_INT_PIPE_SV

module sxrv_int_pipe #(
    parameter int unsigned MAX_EPG    = 8,
    parameter int unsigned ADDER_MODE = 1,
    // 0 = segmented multiplier leaf plus stage-2 MAC adder; 1 = shared-CSA leaf
    // that folds the accumulator into the partial-product tree in stage 1.
    parameter int unsigned MUL_IMPL   = 0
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
    output logic                                 busy_o,
    input  logic                                 accept_i,
    output logic [63:0]                          result_o,
    output logic [MAX_EPG-1:0]                   sat_o,
    output logic [MAX_EPG-1:0]                   mask_o
);

  logic                         p1_valid_q;
  logic                         div_busy_q;
  logic                         in_ready_c, in_fire_c, is_divop_c;
  logic                         p1_valid_d, div_busy_d;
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
  logic [63:0]                  p1_div_result_q;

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

  function automatic logic is_div_op(input sxrv_int_pkg::alu_func_e f);
    case (f)
      sxrv_int_pkg::AF_VDIVU, sxrv_int_pkg::AF_VDIV,
      sxrv_int_pkg::AF_VREMU, sxrv_int_pkg::AF_VREM: is_div_op = 1'b1;
      default: is_div_op = 1'b0;
    endcase
  endfunction

  // The handshake is declared before the divider instance so its start pulse is local.
  // Division is multi-cycle: while `div_busy_q` is set the pipe refuses new inputs and
  // the lane's completion logic waits for `busy_o` to fall.
  assign in_ready_c = !div_busy_q && (!p1_valid_q || accept_i);
  assign in_fire_c  = in_ready_c && valid_i;
  assign is_divop_c = is_div_op(func_i);
  assign ready_o    = in_ready_c;
  assign valid_o    = p1_valid_q;
  assign busy_o     = div_busy_q || p1_valid_q;

  logic        div_done, div_ready_w, div_busy_w;
  logic [63:0] div_result;
  sxrv_int_div u_div (
      .clk_i     (clk_i),
      .rst_ni    (rst_ni),
      .flush_i   (flush_i),
      .start_i   (in_fire_c && is_divop_c),
      .dividend_i(a_i),
      .divisor_i (b_i),
      .elem_bits_i(elem_bits_i),
      .signed_i  ((func_i == sxrv_int_pkg::AF_VDIV) ||
                  (func_i == sxrv_int_pkg::AF_VREM)),
      .rem_i     ((func_i == sxrv_int_pkg::AF_VREMU) ||
                  (func_i == sxrv_int_pkg::AF_VREM)),
      .ready_o   (div_ready_w),
      .busy_o    (div_busy_w),
      .done_o    (div_done),
      .result_o  (div_result)
  );

  // ---------------------------------------------------------------------------
  // Stage 1: multiplier, shifter and the shared adder for non-MAC operations
  // ---------------------------------------------------------------------------
  logic [63:0] mul_a, mul_b, mul_acc;
  logic        mul_signed_a, mul_signed_b;
  logic [63:0] mul_low, mul_high;
  logic        mul_is_mac, mul_is_sub;

  assign mul_is_mac = is_mulacc(func_i);
  assign mul_is_sub = is_mulsub(func_i);

  always_comb begin
    // MAC operand order follows the reference ALU: MACC/NMSAC multiply vs2*vs1 and add
    // the old vd; MADD/NMSUB multiply vs1*vd and add vs2 (the accumulator slot).
    mul_a = a_i;
    mul_b = b_i;
    mul_acc = acc_i;
    if ((func_i == sxrv_int_pkg::AF_MADD) || (func_i == sxrv_int_pkg::AF_NMSUB)) begin
      mul_a   = b_i;
      mul_b   = acc_i;
      mul_acc = a_i;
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

  generate
    if (MUL_IMPL == 1) begin : g_mul_csa
      logic [63:0] csa_high;
      sxrv_int_mul_csa u_mul_csa (
          .a_i        (mul_a),
          .b_i        (mul_b),
          .acc_i      (mul_acc),
          .elem_bits_i(elem_bits_i),
          .signed_a_i (mul_signed_a),
          .signed_b_i (mul_signed_b),
          .is_mac_i   (mul_is_mac),
          .is_sub_i   (mul_is_sub),
          .low_o      (mul_low),
          .high_o     (csa_high)
      );
      // MAC consumes only the fused low result; product-only operations need both halves.
      assign mul_high = mul_is_mac ? 64'd0 : csa_high;
    end else begin : g_mul_seg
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
    end
  endgenerate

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

  assign adder_stage2 = (MUL_IMPL == 0) && p1_valid_q && is_mulacc(p1_func_q);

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

  logic [63:0] mulh_result, mac_result;
  assign mulh_result = ((p1_func_q == sxrv_int_pkg::AF_MULH) ||
                        (p1_func_q == sxrv_int_pkg::AF_MULHU) ||
                        (p1_func_q == sxrv_int_pkg::AF_MULHSU))
                     ? p1_mul_high_q : p1_mul_low_q;
  // With the fused shared-CSA candidate the MAC result is already in the stage-1
  // product register; with the segmented leaf the shared adder forms it in stage 2.
  assign mac_result = (MUL_IMPL == 1) ? p1_mul_low_q : add_result;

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
      sxrv_int_pkg::AF_NMSUB: result_o = mac_result;
      sxrv_int_pkg::AF_VSADDU,
      sxrv_int_pkg::AF_VSADD,
      sxrv_int_pkg::AF_VSSUBU,
      sxrv_int_pkg::AF_VSSUB: result_o = sat_result;
      sxrv_int_pkg::AF_AADDU,
      sxrv_int_pkg::AF_AADD,
      sxrv_int_pkg::AF_ASUBU,
      sxrv_int_pkg::AF_ASUB:  result_o = avg_result;
      sxrv_int_pkg::AF_SMUL:  result_o = smul_result;
      sxrv_int_pkg::AF_VDIVU,
      sxrv_int_pkg::AF_VDIV,
      sxrv_int_pkg::AF_VREMU,
      sxrv_int_pkg::AF_VREM:  result_o = p1_div_result_q;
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
  // Handshake: division holds the pipe in a multi-cycle state between input accept
  // and the stage-2 result register becoming valid.
  // ---------------------------------------------------------------------------
  always_comb begin
    p1_valid_d = p1_valid_q;
    div_busy_d = div_busy_q;
    if (in_fire_c) begin
      if (is_divop_c) begin
        p1_valid_d = 1'b0;
        div_busy_d = 1'b1;
      end else begin
        p1_valid_d = 1'b1;
      end
    end else if (div_busy_q && div_done) begin
      p1_valid_d = 1'b1;
      div_busy_d = 1'b0;
    end else if (p1_valid_q && accept_i) begin
      p1_valid_d = 1'b0;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      p1_valid_q <= 1'b0;
      div_busy_q <= 1'b0;
    end else if (flush_i) begin
      p1_valid_q <= 1'b0;
      div_busy_q <= 1'b0;
    end else begin
      p1_valid_q <= p1_valid_d;
      div_busy_q <= div_busy_d;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      p1_div_result_q <= '0;
    end else if (flush_i) begin
      p1_div_result_q <= '0;
    end else if (div_busy_q && div_done) begin
      p1_div_result_q <= div_result;
    end
  end

  always_ff @(posedge clk_i) begin
    if (in_fire_c) begin
      p1_a_q             <= a_i;
      p1_b_q             <= b_i;
      p1_acc_q           <= acc_i;
      p1_elem_bits_q     <= elem_bits_i;
      p1_func_q          <= func_i;
      p1_signed_q        <= signed_i;
      p1_vxrm_q          <= vxrm_i;
      p1_slot_en_q       <= slot_en_i;
      if (!is_divop_c) begin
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
  end

  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_ok;
  assign unused_ok = &{1'b0, shift_guard, shift_sticky, shift_lsb,
                        div_ready_w, div_busy_w};
  /* verilator lint_on UNUSEDSIGNAL */

endmodule

`endif
