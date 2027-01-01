// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Distributed vector reduction (RVV vfred*/vred* first pass), shared with SFU.
//
// The input is a stream of elements in vector element order.  Each element carries
// the lane that owns its slice (block-interleaved: lane L owns elements
// [L*ELEMS, (L+1)*ELEMS)).  Semantics:
//
//   * SFU_RED_FREDOSUM (vfredosum): strictly ordered FP32 sum starting from the
//     scalar seed, one IEEE-754 binary32 add per element in element order.  This
//     is the deterministic reference; no reassociation is permitted.
//   * SFU_RED_FREDUSUM (vfredusum): unordered FP32 sum.  Each lane accumulates its
//     own slice, then an 8-lane balanced binary tree merges the lane partials.
//     This is a valid unordered reduction and is observably different from the
//     ordered sum whenever reassociation changes a rounding.
//   * SFU_RED_FREDMAX / FREDMIN: FP32 max/min with canonical NaN propagation and
//     signed-zero ordering (+0 > -0 for max, -0 < +0 for min).
//   * Integer reductions: REDSUM (modular EW-bit), REDAND/OR/XOR, REDMIN/MAX
//     signed and REDMINU/MAXU unsigned, combined with the scalar seed.
//
// FP32 arithmetic follows the same contract as the SFU: subnormal inputs are
// flushed to signed zero with NX; NaN inputs return the canonical qNaN without
// raising a new exception; results that overflow become signed infinity (OF|NX)
// and subnormal/underflow results flush to signed zero (UF|NX); +Inf + -Inf or
// NaN propagation in a sum sets NV where IEEE requires it.  Flags are reported
// as {NV,DZ,OF,UF,NX} and accumulate over the operation.
//
// Protocol: assert start_i with op_i/seed_i while idle, then stream one element
// per cycle on elem_valid_i/elem_data_i/elem_lane_i; elem_last_i marks the final
// element (it may be asserted with start_i when vl = 0).  done_o pulses for one
// cycle while result_o/flags_o are valid.

`ifndef SXRV_SFU_REDUCE_SV
`define SXRV_SFU_REDUCE_SV

module sxrv_sfu_reduce #(
    parameter int unsigned N_LANES = 8,
    parameter int unsigned EW      = 32
) (
    input  logic                         clk_i,
    input  logic                         rst_ni,
    input  logic                         flush_i,
    input  logic                         start_i,
    input  sxrv_sfu_pkg::sfu_red_op_e    op_i,
    input  logic [EW-1:0]                seed_i,
    input  logic                         elem_valid_i,
    input  logic [$clog2((N_LANES > 1) ? N_LANES : 2)-1:0] elem_lane_i,
    input  logic [EW-1:0]                elem_data_i,
    input  logic                         elem_last_i,
    output logic                         busy_o,
    output logic                         done_o,
    output logic [EW-1:0]                result_o,
    output logic [4:0]                   flags_o,
    // Observation: each lane's local accumulator and whether it holds data.
    output logic [N_LANES-1:0][EW-1:0]   lane_partial_o,
    output logic [N_LANES-1:0]           lane_valid_o
);

  import sxrv_sfu_pkg::*;

  localparam int unsigned LW = $clog2((N_LANES > 1) ? N_LANES : 2);

  typedef enum logic [1:0] {
    R_IDLE   = 2'd0,
    R_RUN    = 2'd1,
    R_FINISH = 2'd2
  } rstate_e;

  rstate_e state_q;
  sfu_red_op_e op_q;
  logic [EW-1:0] seed_q;
  logic [EW-1:0] ord_acc_q;
  logic [N_LANES-1:0][EW-1:0] lane_acc_q;
  logic [N_LANES-1:0]         lane_seen_q;
  logic [4:0] flags_q;

  // --------------------------------------------------------------------------
  // FP32 helpers (FTZ, canonical NaN, RTNE add, max/min)
  // --------------------------------------------------------------------------
  function automatic logic [36:0] fp_prep(input logic [31:0] x);
    logic [4:0] fl;
    logic [31:0] y;
    begin
      fl = 5'd0;
      y  = x;
      if (f32_is_subnormal(x)) begin
        y = {x[31], 31'h0};
        fl[FF_NX] = 1'b1;
      end else if (f32_is_nan(x)) begin
        y = SFU_QNAN;
      end
      return {fl, y};
    end
  endfunction

  function automatic logic [31:0] align_shift_sticky(
      input logic [31:0] v, input int unsigned d);
    logic [31:0] r;
    logic [31:0] mask;
    logic st;
    begin
      if (d == 0) return v;
      if (d >= 32) return {31'b0, |v};
      mask = (32'b1 << d) - 32'b1;
      st = |(v & mask);
      r = v >> d;
      r[0] = r[0] | st;
      return r;
    end
  endfunction

  function automatic logic f32_lt(input logic [31:0] a, input logic [31:0] b);
    begin
      if (a[31] != b[31]) return a[31];        // negative sorts below positive
      if (!a[31]) return a[30:0] < b[30:0];
      return a[30:0] > b[30:0];
    end
  endfunction

  // Returns {flags[4:0], result[31:0]}.
  function automatic logic [36:0] fp32_add(input logic [31:0] a_in, input logic [31:0] b_in);
    logic [4:0] fl;
    logic [31:0] a, b, res, x, y, ma, mb, msum;
    logic sx, sy, sres;
    logic [7:0] ea, eb;
    logic [32:0] sum;
    logic [23:0] kept;
    logic [24:0] kept_inc;
    logic round_bit, sticky;
    int e, diff;
    begin
      fl = 5'd0;
      a  = a_in;
      b  = b_in;
      if (f32_is_subnormal(a)) begin a = {a[31], 31'h0}; fl[FF_NX] = 1'b1; end
      if (f32_is_subnormal(b)) begin b = {b[31], 31'h0}; fl[FF_NX] = 1'b1; end

      if (f32_is_nan(a) || f32_is_nan(b)) begin
        return {fl, SFU_QNAN};
      end

      ea = a[30:23];
      eb = b[30:23];
      if ((ea == 8'hFF) || (eb == 8'hFF)) begin
        if ((ea == 8'hFF) && (eb == 8'hFF)) begin
          if (a[31] != b[31]) begin
            fl[FF_NV] = 1'b1;
            res = SFU_QNAN;
          end else begin
            res = a;
          end
        end else begin
          res = (ea == 8'hFF) ? a : b;
        end
        return {fl, res};
      end

      if (ea == 8'h00) begin
        if (eb == 8'h00) begin
          res = {(a[31] & b[31]), 31'h0};   // -0 + -0 = -0, else +0 in RNE
        end else begin
          res = b;
        end
        return {fl, res};
      end
      if (eb == 8'h00) return {fl, a};

      // Order by exponent so x is the larger-exponent operand.
      if (ea >= eb) begin x = a; y = b; end
      else          begin x = b; y = a; end
      diff = int'(x[30:23]) - int'(y[30:23]);
      ma = {1'b1, x[22:0], 8'b0};
      mb = align_shift_sticky({1'b1, y[22:0], 8'b0}, diff);
      sx = x[31];
      sy = y[31];
      sres = sx;
      e = int'(x[30:23]);

      if (sx == sy) begin
        sum = {1'b0, ma} + {1'b0, mb};
        if (sum[32]) begin
          msum = sum[32:1];
          msum[0] = msum[0] | sum[0];
          e = e + 1;
        end else begin
          msum = sum[31:0];
        end
      end else if (ma >= mb) begin
        msum = ma - mb;
        sres = sx;
        if (msum == 32'd0) return {fl, 32'h0};
        for (int unsigned k = 0; k < 32; k++) begin
          if (!msum[31] && (e > 0)) begin
            msum = msum << 1;
            e = e - 1;
          end
        end
      end else begin
        msum = mb - ma;
        sres = sy;
        if (msum == 32'd0) return {fl, 32'h0};
        for (int unsigned k = 0; k < 32; k++) begin
          if (!msum[31] && (e > 0)) begin
            msum = msum << 1;
            e = e - 1;
          end
        end
      end

      if (e <= 0) begin
        res = {sres, 31'h0};
        fl[FF_UF] = 1'b1;
        fl[FF_NX] = 1'b1;
        return {fl, res};
      end

      kept      = msum[31:8];
      round_bit = msum[7];
      sticky    = |msum[6:0];
      if (round_bit || sticky) fl[FF_NX] = 1'b1;
      if (round_bit && (sticky || kept[0])) begin
        kept_inc = {1'b0, kept} + 25'd1;
        if (kept_inc[24]) begin
          kept = 24'h80_0000;
          e = e + 1;
        end else begin
          kept = kept_inc[23:0];
        end
      end

      if (e >= 255) begin
        res = {sres, 8'hFF, 23'h0};
        fl[FF_OF] = 1'b1;
        fl[FF_NX] = 1'b1;
      end else if (e <= 0) begin
        res = {sres, 31'h0};
        fl[FF_UF] = 1'b1;
        fl[FF_NX] = 1'b1;
      end else begin
        res = {sres, 8'(e), kept[22:0]};
      end
      return {fl, res};
    end
  endfunction

  function automatic logic [36:0] fp_minmax(
      input sfu_red_op_e op, input logic [31:0] a, input logic [31:0] b);
    logic [4:0] fl;
    logic [31:0] r;
    begin
      fl = 5'd0;
      if (f32_is_nan(a) || f32_is_nan(b)) begin
        r = SFU_QNAN;
      end else if (op == SFU_RED_FREDMAX) begin
        r = f32_lt(a, b) ? b : a;
      end else begin
        r = f32_lt(a, b) ? a : b;
      end
      return {fl, r};
    end
  endfunction

  function automatic logic [EW-1:0] int_combine(
      input sfu_red_op_e op, input logic [EW-1:0] a, input logic [EW-1:0] b);
    begin
      unique case (op)
        SFU_RED_REDSUM:  return a + b;
        SFU_RED_REDAND:  return a & b;
        SFU_RED_REDOR:   return a | b;
        SFU_RED_REDXOR:  return a ^ b;
        SFU_RED_REDMIN:  return ($signed(a) < $signed(b)) ? a : b;
        SFU_RED_REDMAX:  return ($signed(a) > $signed(b)) ? a : b;
        SFU_RED_REDMINU: return (a < b) ? a : b;
        SFU_RED_REDMAXU: return (a > b) ? a : b;
        default:         return a;
      endcase
    end
  endfunction

  // --------------------------------------------------------------------------
  // 8-lane balanced tree (heap indexing; leaves at N..2N-1)
  // --------------------------------------------------------------------------
  logic [EW-1:0] tree_v [0:2*N_LANES-1];
  logic          tree_seen [0:2*N_LANES-1];
  logic [4:0]    tree_fl [0:2*N_LANES-1];

  always_comb begin
    logic [36:0] cr;
    cr = 37'd0;
    for (int unsigned i = 0; i < 2*N_LANES; i++) begin
      tree_v[i]    = '0;
      tree_seen[i] = 1'b0;
      tree_fl[i]   = 5'd0;
    end
    for (int unsigned l = 0; l < N_LANES; l++) begin
      tree_v[N_LANES + l]    = lane_acc_q[l];
      tree_seen[N_LANES + l] = lane_seen_q[l];
    end
    for (int i = int'(N_LANES) - 1; i >= 1; i--) begin
      if (tree_seen[2*i] && tree_seen[2*i+1]) begin
        if (sfu_red_is_fp(op_q)) begin
          if (op_q == SFU_RED_FREDUSUM)
            cr = fp32_add(tree_v[2*i][31:0], tree_v[2*i+1][31:0]);
          else
            cr = fp_minmax(op_q, tree_v[2*i][31:0], tree_v[2*i+1][31:0]);
          tree_v[i]    = EW'(cr[31:0]);
          tree_fl[i]   = cr[36:32];
        end else begin
          tree_v[i]    = int_combine(op_q, tree_v[2*i], tree_v[2*i+1]);
          tree_fl[i]   = 5'd0;
        end
        tree_seen[i] = 1'b1;
      end else if (tree_seen[2*i]) begin
        tree_v[i] = tree_v[2*i]; tree_seen[i] = 1'b1; tree_fl[i] = tree_fl[2*i];
      end else if (tree_seen[2*i+1]) begin
        tree_v[i] = tree_v[2*i+1]; tree_seen[i] = 1'b1; tree_fl[i] = tree_fl[2*i+1];
      end
    end
  end

  // Prepare the incoming element (FTZ/NaN canonicalisation with flags).
  logic [36:0] elem_prep;
  always_comb elem_prep = fp_prep(elem_data_i[31:0]);

  // Next lane accumulator for the element arriving this cycle.
  logic [EW-1:0] lane_cur, lane_new;
  logic [4:0]    lane_cur_fl, lane_new_fl;
  logic          lane_was_seen;
  int unsigned   lidx;
  always_comb begin
    logic [36:0] r;
    r = 37'd0;
    lidx = (N_LANES > 1) ? int'(elem_lane_i) % int'(N_LANES) : 0;
    lane_cur       = lane_acc_q[lidx];
    lane_was_seen  = lane_seen_q[lidx];
    lane_new       = lane_cur;
    lane_new_fl    = 5'd0;
    if (sfu_red_is_fp(op_q)) begin
      if (!lane_was_seen) begin
        lane_new    = EW'(elem_prep[31:0]);
        lane_new_fl = elem_prep[36:32];
      end else if (op_q == SFU_RED_FREDUSUM) begin
        r = fp32_add(lane_cur[31:0], elem_prep[31:0]);
        lane_new    = EW'(r[31:0]);
        lane_new_fl = r[36:32] | elem_prep[36:32];
      end else begin
        r = fp_minmax(op_q, lane_cur[31:0], elem_prep[31:0]);
        lane_new    = EW'(r[31:0]);
        lane_new_fl = r[36:32] | elem_prep[36:32];
      end
    end else begin
      if (!lane_was_seen) lane_new = elem_data_i;
      else                lane_new = int_combine(op_q, lane_cur, elem_data_i);
      lane_new_fl = 5'd0;
    end
  end

  // Ordered sum next value (strict element order).
  logic [EW-1:0] ord_new;
  logic [4:0]    ord_fl;
  always_comb begin
    logic [36:0] r;
    r = fp32_add(ord_acc_q[31:0], elem_data_i[31:0]);
    ord_new = EW'(r[31:0]);
    ord_fl  = r[36:32];
  end

  logic [36:0] seed_prep;
  always_comb seed_prep = fp_prep(seed_i[31:0]);

  logic [EW-1:0] finish_val;
  logic [4:0]    finish_fl;
  always_comb begin
    if (sfu_red_is_ordered(op_q)) begin
      finish_val = ord_acc_q;
      finish_fl  = flags_q;
    end else begin
      finish_val = tree_v[1];
      finish_fl  = flags_q | tree_fl[1];
    end
  end

  assign busy_o         = (state_q != R_IDLE);
  assign done_o         = (state_q == R_FINISH);
  assign result_o       = finish_val;
  assign flags_o        = finish_fl;
  assign lane_partial_o = lane_acc_q;
  assign lane_valid_o   = lane_seen_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q     <= R_IDLE;
      op_q        <= SFU_RED_FREDUSUM;
      seed_q      <= '0;
      ord_acc_q   <= '0;
      lane_acc_q  <= '0;
      lane_seen_q <= '0;
      flags_q     <= 5'd0;
    end else if (flush_i) begin
      state_q     <= R_IDLE;
      lane_seen_q <= '0;
      flags_q     <= 5'd0;
    end else begin
      unique case (state_q)
        R_IDLE: begin
          if (start_i) begin
            op_q        <= op_i;
            seed_q      <= seed_i;
            flags_q     <= sfu_red_is_fp(op_i) ? seed_prep[36:32] : 5'd0;
            lane_acc_q  <= '0;
            lane_seen_q <= '0;
            if (sfu_red_is_fp(op_i)) begin
              ord_acc_q      <= EW'(seed_prep[31:0]);
              lane_acc_q[0]  <= EW'(seed_prep[31:0]);
              lane_seen_q[0] <= 1'b1;
            end else begin
              ord_acc_q      <= seed_i;
              lane_acc_q[0]  <= seed_i;
              lane_seen_q[0] <= 1'b1;
            end
            state_q <= elem_last_i ? R_FINISH : R_RUN;
          end
        end
        R_RUN: begin
          if (elem_valid_i) begin
            if (op_q == SFU_RED_FREDOSUM) begin
              ord_acc_q <= ord_new;
              flags_q   <= flags_q | ord_fl;
            end else begin
              lane_acc_q[lidx]  <= lane_new;
              lane_seen_q[lidx] <= 1'b1;
              flags_q           <= flags_q | lane_new_fl;
            end
          end
          // A stream with no active elements (all masked off) still has to
          // terminate: the caller asserts elem_last_i without elem_valid_i and
          // the seed accumulator becomes the result, matching the ISA rule
          // that an all-inactive reduction copies the scalar operand.
          if (elem_last_i) state_q <= R_FINISH;
        end
        R_FINISH: begin
          state_q <= R_IDLE;
        end
        default: state_q <= R_IDLE;
      endcase
    end
  end

  // synopsys translate_off
  initial begin
    if (N_LANES < 1) $fatal(1, "sxrv_sfu_reduce: N_LANES must be at least 1");
    if ((N_LANES & (N_LANES - 1)) != 0)
      $fatal(1, "sxrv_sfu_reduce: N_LANES must be a power of two for the balanced tree");
    if (EW < 32)
      $fatal(1, "sxrv_sfu_reduce: EW must be at least 32 (FP32 element width)");
  end
  // synopsys translate_on

endmodule

`endif // SXRV_SFU_REDUCE_SV
