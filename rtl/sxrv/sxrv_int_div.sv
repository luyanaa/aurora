// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Iterative integer divider / remainder leaf for one 64-bit storage granule.
//
// The leaf implements the four RVV integer divide operations at the runtime element
// width: unsigned and signed quotient (vdivu / vdiv) and unsigned and signed remainder
// (vremu / vrem).  It uses one shared restoring radix-2 datapath and walks the elements
// of the granule one at a time, collecting one quotient bit per cycle:
//
//     latency = EPG * (W + 1) cycles,  EPG * W == 64
//     SEW 64 -> 65 cycles, SEW 32 -> 66, SEW 16 -> 68, SEW 8 -> 72
//
// The +1 per element is the load state that extracts the element, takes its magnitude
// and latches the sign flags.  A single datapath keeps the cost far below four parallel
// width-partitioned dividers (one per width), and the latency is bounded and operand
// independent.
//
// The sign and special-case conventions follow the vector specification:
//   * division by zero: quotient is all ones, remainder is the dividend;
//   * signed overflow (minimum negative / -1): quotient is the minimum negative value,
//     remainder is zero;
//   * signed division truncates toward zero and the remainder has the dividend's sign.
// The restoring loop produces the first two naturally: dividing by a zero divisor
// compares/subtracts zero every cycle (all quotient bits one, final remainder equal to the
// dividend), while minimum-negative divided by -1 is min magnitude / 1 with a positive
// quotient sign, so it wraps to the same minimum-negative bit pattern.

`ifndef SXRV_INT_DIV_SV
`define SXRV_INT_DIV_SV

module sxrv_int_div (
    input  logic        clk_i,
    input  logic        rst_ni,
    input  logic        flush_i,
    input  logic        start_i,
    input  logic [63:0] dividend_i,
    input  logic [63:0] divisor_i,
    input  logic [2:0]  elem_bits_i,   // 0=8, 1=16, 2=32, 3=64
    input  logic        signed_i,
    input  logic        rem_i,
    output logic        ready_o,
    output logic        busy_o,
    output logic        done_o,
    output logic [63:0] result_o
);

  logic        active_q, phase_load_q;
  logic [5:0]  bit_q, bits_m1_q;
  logic [2:0]  slot_q, slots_m1_q;
  logic        signed_q, rem_sel_q, qneg_q, rneg_q, zero_q;
  logic [63:0] a_in_q, b_in_q, mask_q;
  logic [63:0] rem_q, quot_q, shift_q, divisor_q, result_q;

  // ---------------------------------------------------------------------------
  // Element load: extract the current slot, form magnitudes, latch sign flags.
  // ---------------------------------------------------------------------------
  logic [5:0]  slot_off;
  logic [63:0] load_av, load_bv, load_amag, load_bmag;
  logic        load_aneg, load_bneg;

  always_comb begin
    slot_off = 6'(int'(slot_q) * (int'(bits_m1_q) + 1));
    load_av   = (a_in_q >> slot_off) & mask_q;
    load_bv   = (b_in_q >> slot_off) & mask_q;
    load_aneg = signed_q && load_av[bits_m1_q];
    load_bneg = signed_q && load_bv[bits_m1_q];
    load_amag = load_aneg ? ((~load_av + 1'b1) & mask_q) : load_av;
    load_bmag = load_bneg ? ((~load_bv + 1'b1) & mask_q) : load_bv;
  end

  // ---------------------------------------------------------------------------
  // One restoring step and the packed element result after that step.
  // ---------------------------------------------------------------------------
  logic        bit_in, qbit;
  logic [64:0] trial, diff;
  logic [63:0] rem_d, quot_d, shift_d, elem_final;

  always_comb begin
    bit_in = shift_q[bits_m1_q];
    trial  = {rem_q, bit_in};
    diff   = trial - {1'b0, divisor_q};
    if (trial >= {1'b0, divisor_q}) begin
      rem_d = diff[63:0] & mask_q;
      qbit  = 1'b1;
    end else begin
      rem_d = trial[63:0] & mask_q;
      qbit  = 1'b0;
    end
    quot_d  = ((quot_q << 1) | {63'd0, qbit}) & mask_q;
    shift_d = (shift_q << 1) & mask_q;
    if (rem_sel_q)
      elem_final = rneg_q ? ((~rem_d + 1'b1) & mask_q) : rem_d;
    else if (zero_q)
      elem_final = mask_q;
    else
      elem_final = qneg_q ? ((~quot_d + 1'b1) & mask_q) : quot_d;
  end

  assign busy_o  = active_q;
  assign ready_o = !active_q;
  assign result_o = result_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      active_q    <= 1'b0;
      done_o      <= 1'b0;
      phase_load_q <= 1'b0;
      bit_q       <= '0;
      bits_m1_q   <= '0;
      slot_q      <= '0;
      slots_m1_q  <= '0;
      signed_q    <= 1'b0;
      rem_sel_q   <= 1'b0;
      qneg_q      <= 1'b0;
      rneg_q      <= 1'b0;
      zero_q      <= 1'b0;
      a_in_q      <= '0;
      b_in_q      <= '0;
      mask_q      <= '0;
      rem_q       <= '0;
      quot_q      <= '0;
      shift_q     <= '0;
      divisor_q   <= '0;
      result_q    <= '0;
    end else if (flush_i) begin
      active_q    <= 1'b0;
      done_o      <= 1'b0;
      phase_load_q <= 1'b0;
    end else begin
      done_o <= 1'b0;
      if (start_i && !active_q) begin
        active_q    <= 1'b1;
        phase_load_q <= 1'b1;
        a_in_q      <= dividend_i;
        b_in_q      <= divisor_i;
        signed_q    <= signed_i;
        rem_sel_q   <= rem_i;
        slot_q      <= '0;
        bit_q       <= '0;
        rem_q       <= '0;
        quot_q      <= '0;
        shift_q     <= '0;
        divisor_q   <= '0;
        qneg_q      <= 1'b0;
        rneg_q      <= 1'b0;
        zero_q      <= 1'b0;
        result_q    <= '0;
        case (elem_bits_i)
          3'd0: begin
            mask_q     <= 64'h0000_0000_0000_00FF;
            bits_m1_q  <= 6'd7;
            slots_m1_q <= 3'd7;
          end
          3'd1: begin
            mask_q     <= 64'h0000_0000_0000_FFFF;
            bits_m1_q  <= 6'd15;
            slots_m1_q <= 3'd3;
          end
          3'd2: begin
            mask_q     <= 64'h0000_0000_FFFF_FFFF;
            bits_m1_q  <= 6'd31;
            slots_m1_q <= 3'd1;
          end
          default: begin
            mask_q     <= 64'hFFFF_FFFF_FFFF_FFFF;
            bits_m1_q  <= 6'd63;
            slots_m1_q <= 3'd0;
          end
        endcase
      end else if (active_q) begin
        if (phase_load_q) begin
          rem_q       <= '0;
          quot_q      <= '0;
          shift_q     <= load_amag;
          divisor_q   <= load_bmag;
          qneg_q      <= signed_q && (load_aneg ^ load_bneg);
          rneg_q      <= signed_q && load_aneg;
          zero_q      <= (load_bmag == 64'd0);
          bit_q       <= '0;
          phase_load_q <= 1'b0;
        end else if (bit_q == bits_m1_q) begin
          result_q <= result_q | (elem_final << slot_off);
          if (slot_q == slots_m1_q) begin
            done_o    <= 1'b1;
            active_q  <= 1'b0;
            phase_load_q <= 1'b0;
          end else begin
            slot_q   <= slot_q + 1'b1;
            phase_load_q <= 1'b1;
          end
        end else begin
          rem_q   <= rem_d;
          quot_q  <= quot_d;
          shift_q <= shift_d;
          bit_q   <= bit_q + 1'b1;
        end
      end
    end
  end

endmodule

`endif
