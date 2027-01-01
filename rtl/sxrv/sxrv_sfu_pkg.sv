// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// SFU formats, sub-operations, error contract and FP32 bit helpers.
//
// The instruction is custom-0, funct3 = C0_VSFU (100): funct6 selects the
// operation (the table below), vm is bit 25 (1 = unmasked), vs2 is the vector
// source, vd the destination.  The first implementation supports SEW=32,
// LMUL=1 and the P0/P1 unary primitives; unsupported sub-operations, masked
// forms and configurations are rejected with an illegal-instruction fault.
//
// Error contract.  For each supported function f and FP32 input x in its
// documented finite domain D:
//     |approx(x) - f(x)| <= 2^-P * |f(x)| + 2^-A
// Core primitives (exp2/exp/log2/rcp/rsqrt), the trigonometric pair (sin/cos on
// |x| < 256) and cosh (|x| < 128, with overflow to +Inf OF|NX) target P=12, A=15.
// The bounded activations (tanh/sigmoid/silu/gelu, table domain [-16,16] and
// asymptotic clamp outside it) target P=11, A=11.  NaN, infinities, signed zero,
// domain errors and FTZ behaviour are defined by sxrv_sfu_range.sv per operation.
// tbl_sel/tbl_load are Path-B-only table-directory operations; they write no VRF
// destination and are described in sxrv_sfu.sv.

`ifndef SXRV_SFU_PKG_SV
`define SXRV_SFU_PKG_SV

package sxrv_sfu_pkg;

  // -------------------------------------------------------------------------
  // Sub-operation encoding (custom-0 funct6, matching reports/16 table)
  // -------------------------------------------------------------------------
  // FP8 conversion sub-operations.  These are decoded from custom-2 (0x5B),
  // funct3 = 001, sub-op in bits [31:26] (0..5) in sxrv_pkg and arrive here with
  // op = OP_VSFU like the custom-0 vsfu sub-operations.  They are mode-independent
  // and are implemented by the VFU's conversion engine (sxrv_cvt); the SFU
  // controller validates the encoding and sequences completion.  No OP-V encoding
  // maps to these sub-operations.
  typedef enum logic [4:0] {
    SFU_EXP       = 5'd0,
    SFU_EXP2      = 5'd1,
    SFU_LOG2      = 5'd2,
    SFU_RCP       = 5'd3,
    SFU_RSQRT     = 5'd4,
    SFU_SIN       = 5'd5,
    SFU_COS       = 5'd6,
    SFU_TANH      = 5'd7,
    SFU_COSH      = 5'd8,
    SFU_SIGMOID   = 5'd9,
    SFU_SILU      = 5'd10,
    SFU_GELU      = 5'd11,
    SFU_TBL_SEL   = 5'd12,
    SFU_TBL_LOAD  = 5'd13,
    SFU_CVTW_F16  = 5'd14,
    SFU_CVTW_BF16 = 5'd15,
    SFU_CVTW_F32  = 5'd16,
    SFU_CVTN_F32  = 5'd17,
    SFU_CVTN_F16  = 5'd18,
    SFU_CVTN_BF16 = 5'd19,
    SFU_NONE      = 5'h1F
  } sfu_op_e;

  typedef enum logic [3:0] {
    SFU_TBL_EXP2      = 4'd0,
    SFU_TBL_LOG2      = 4'd1,
    SFU_TBL_RCP       = 4'd2,
    SFU_TBL_RSQRT_E   = 4'd3,
    SFU_TBL_RSQRT_O   = 4'd4,
    SFU_TBL_TANH      = 4'd5,
    SFU_TBL_SIGMOID   = 4'd6,
    SFU_TBL_SILU      = 4'd7,
    SFU_TBL_GELU      = 4'd8,
    SFU_TBL_SIN       = 4'd9,
    SFU_TBL_COS       = 4'd10,
    SFU_TBL_COSH      = 4'd11
  } sfu_tbl_e;

  typedef enum bit {
    SFU_IMPL_PWL   = 1'b0,   // path B: fixed-point piecewise-linear table
    SFU_IMPL_MICRO = 1'b1    // path A: micro-sequenced FP32 FMA through lane
  } sfu_impl_e;

  // Reconstruction classes, one per numerical shape.
  typedef enum logic [2:0] {
    SFU_RECON_EXP     = 3'd0, // table_y * 2^-23 * 2^adj
    SFU_RECON_LOG     = 3'd1, // (adj << 23) + table_y_q23
    SFU_RECON_RCP     = 3'd2, // sign * table_y * 2^-23 * 2^adj
    SFU_RECON_RSQRT   = 3'd3, // table_y * 2^-23 * 2^adj
    SFU_RECON_DIRECT  = 3'd4  // signed Q20 activation output
  } sfu_recon_e;

  // Table bases in sxrv_sfu_coeff.sv
  localparam logic [11:0] SFU_TBL_BASE_EXP2    = 12'd0;
  localparam logic [11:0] SFU_TBL_BASE_LOG2    = 12'd128;
  localparam logic [11:0] SFU_TBL_BASE_RCP     = 12'd256;
  localparam logic [11:0] SFU_TBL_BASE_RSQRT_E = 12'd384;
  localparam logic [11:0] SFU_TBL_BASE_RSQRT_O = 12'd512;
  localparam logic [11:0] SFU_TBL_BASE_TANH    = 12'd640;
  localparam logic [11:0] SFU_TBL_BASE_SIGMOID = 12'd1152;
  localparam logic [11:0] SFU_TBL_BASE_SILU    = 12'd1664;
  localparam logic [11:0] SFU_TBL_BASE_GELU    = 12'd2176;
  localparam logic [11:0] SFU_TBL_BASE_SIN     = 12'd2688;
  localparam logic [11:0] SFU_TBL_BASE_COS     = 12'd2816;
  localparam logic [11:0] SFU_TBL_BASE_COSH    = 12'd2944;

  // Published error budgets: P and A bit counts.
  localparam int unsigned SFU_CORE_P_BITS = 12;
  localparam int unsigned SFU_CORE_A_BITS = 15;
  localparam int unsigned SFU_ACT_P_BITS  = 11;
  localparam int unsigned SFU_ACT_A_BITS  = 11;

  // RISC-V fflags bit positions: {NV,DZ,OF,UF,NX}
  localparam int unsigned FF_NX = 0;
  localparam int unsigned FF_UF = 1;
  localparam int unsigned FF_OF = 2;
  localparam int unsigned FF_DZ = 3;
  localparam int unsigned FF_NV = 4;

  // External table-load descriptor: one 64-bit word in memory at the 64-byte-aligned
  // address named by rs1, carried in the low 8 bytes of the single-beat AXI read.
  // Layout of the descriptor word:
  //   [63:32] magic 32'h5354_3031 ("ST01")
  //   [31:24] version 8'h01
  //   [23:20] resident slot (0..15)
  //   [19:16] built-in table id (0..11 in this pass)
  //   [15:0]  reserved, must be zero
  localparam logic [31:0] SFU_TBL_DESC_MAGIC   = 32'h5354_3031;
  localparam logic [7:0]  SFU_TBL_DESC_VERSION = 8'h01;

  localparam logic [31:0] SFU_QNAN     = 32'h7FC0_0000;
  localparam logic [31:0] SFU_INF_POS  = 32'h7F80_0000;
  localparam logic [31:0] SFU_INF_NEG  = 32'hFF80_0000;
  localparam logic [31:0] SFU_ZERO_POS = 32'h0000_0000;
  localparam logic [31:0] SFU_ZERO_NEG = 32'h8000_0000;
  localparam logic [31:0] SFU_ONE      = 32'h3F80_0000;
  localparam logic [31:0] SFU_NEG_ONE  = 32'hBF80_0000;

  // -------------------------------------------------------------------------
  // Instruction / decoding helpers
  // -------------------------------------------------------------------------
  function automatic sfu_op_e sfu_op_from_instr(input logic [31:0] instr);
    // The FP8 conversion group is custom-2 (0x5B), funct3 = 001, sub-op in
    // bits [31:26] (0..5), and arrives with op = OP_VSFU.  The custom-0 vsfu
    // sub-operations use the same bit positions under opcode 0x0B/funct3 100,
    // so the opcode/funct3 test separates the two maps; anything else stays
    // NONE and faults.  No OP-V encoding maps to a conversion.
    if ((instr[6:0] == 7'h5B) && (instr[14:12] == 3'b001)) begin
      case (instr[31:26])
        6'h00:   return SFU_CVTW_F16;
        6'h01:   return SFU_CVTW_BF16;
        6'h02:   return SFU_CVTW_F32;
        6'h03:   return SFU_CVTN_F32;
        6'h04:   return SFU_CVTN_F16;
        6'h05:   return SFU_CVTN_BF16;
        default: return SFU_NONE;
      endcase
    end
    case (instr[31:26])
      6'd0:  return SFU_EXP;
      6'd1:  return SFU_EXP2;
      6'd2:  return SFU_LOG2;
      6'd3:  return SFU_RCP;
      6'd4:  return SFU_RSQRT;
      6'd5:  return SFU_SIN;
      6'd6:  return SFU_COS;
      6'd7:  return SFU_TANH;
      6'd8:  return SFU_COSH;
      6'd9:  return SFU_SIGMOID;
      6'd10: return SFU_SILU;
      6'd11: return SFU_GELU;
      6'd12: return SFU_TBL_SEL;
      6'd13: return SFU_TBL_LOAD;
      default: return SFU_NONE;
    endcase
  endfunction

  // FP8 conversion sub-operation predicates.
  function automatic logic sfu_op_is_cvt(input sfu_op_e op);
    return (op == SFU_CVTW_F16) || (op == SFU_CVTW_BF16) ||
           (op == SFU_CVTW_F32) || (op == SFU_CVTN_F32) ||
           (op == SFU_CVTN_F16) || (op == SFU_CVTN_BF16);
  endfunction

  function automatic logic sfu_op_is_widen(input sfu_op_e op);
    return (op == SFU_CVTW_F16) || (op == SFU_CVTW_BF16) ||
           (op == SFU_CVTW_F32);
  endfunction

  // Functions implemented by this milestone.  Table management (tbl_sel/tbl_load) is
  // accepted by the controller and executed as a directory operation; see sxrv_sfu.sv.
  function automatic logic sfu_op_supported(input sfu_op_e op);
    return (op == SFU_EXP) || (op == SFU_EXP2) || (op == SFU_LOG2) ||
           (op == SFU_RCP) || (op == SFU_RSQRT) || (op == SFU_SIN) ||
           (op == SFU_COS) || (op == SFU_COSH) || (op == SFU_TANH) ||
           (op == SFU_SIGMOID) || (op == SFU_SILU) || (op == SFU_GELU) ||
           sfu_op_is_cvt(op);
  endfunction

  function automatic logic sfu_op_is_activation(input sfu_op_e op);
    return (op == SFU_TANH) || (op == SFU_SIGMOID) ||
           (op == SFU_SILU) || (op == SFU_GELU);
  endfunction

  // Table-directory administration operations.  They are the two VSFU encodings
  // that configure the resident table directory rather than compute elements.
  function automatic logic sfu_op_is_tbl_admin(input sfu_op_e op);
    return (op == SFU_TBL_SEL) || (op == SFU_TBL_LOAD);
  endfunction

  // -------------------------------------------------------------------------
  // FP32 classification
  // -------------------------------------------------------------------------
  function automatic logic f32_is_nan(input logic [31:0] x);
    return (x[30:23] == 8'hFF) && (x[22:0] != 23'h0);
  endfunction

  function automatic logic f32_is_inf(input logic [31:0] x);
    return (x[30:23] == 8'hFF) && (x[22:0] == 23'h0);
  endfunction

  function automatic logic f32_is_zero(input logic [31:0] x);
    return (x[30:23] == 8'h00) && (x[22:0] == 23'h0);
  endfunction

  function automatic logic f32_is_subnormal(input logic [31:0] x);
    return (x[30:23] == 8'h00) && (x[22:0] != 23'h0);
  endfunction

  function automatic logic f32_is_normal(input logic [31:0] x);
    return (x[30:23] != 8'h00) && (x[30:23] != 8'hFF);
  endfunction

  // -------------------------------------------------------------------------
  // FP32 <-> fixed point helpers
  // -------------------------------------------------------------------------
  // Signed fixed-point conversion: value = result / 2^frac_bits.  Saturation
  // is explicit (the range unit clamps before calling on wide activations).
  function automatic logic signed [31:0] sfu_f32_to_q(
      input logic [31:0] x, input int unsigned frac_bits);
    logic sign;
    int signed e;
    int signed shift;
    logic [23:0] sig;
    logic [63:0] mag;
    logic signed [31:0] res;
    begin
      sign  = x[31];
      e     = int'(x[30:23]) - 127;
      sig   = {1'b1, x[22:0]};
      shift = e - (23 - int'(frac_bits));
      mag   = 64'd0;
      if (x[30:23] == 8'h00 || x[30:23] == 8'hFF) begin
        res = '0;
      end else begin
        if (shift >= 0) begin
          if (shift >= 31) mag = 64'h0000_0000_FFFF_FFFF;
          else             mag = 64'(sig) << shift;
        end else if ((-shift) >= 25) begin
          mag = 64'd0;
        end else begin
          mag = (64'(sig) + (64'd1 << (-shift - 1))) >> (-shift);
        end
        if (sign) begin
          if (mag >= 64'h8000_0000) res = 32'sh8000_0000;
          else                      res = -$signed(mag[31:0]);
        end else begin
          if (mag > 64'h7FFF_FFFF) res = 32'sh7FFF_FFFF;
          else                     res = $signed(mag[31:0]);
        end
      end
      return res;
    end
  endfunction

  // Unsigned fixed value y (scaled by 2^-frac_bits and then 2^exp_shift) to
  // FP32.  Returns {flags[4:0], f32[31:0]}; flags include OF/UF, while the
  // caller adds NX for approximate finite results.
  function automatic logic [36:0] sfu_fixed_u_to_f32(
      input logic [31:0] y, input logic signed [9:0] exp_shift,
      input int unsigned frac_bits, input logic sign);
    int signed h;
    int signed e;
    int unsigned sh;
    logic [63:0] y64, sigr;
    logic [31:0] f;
    logic [4:0]  fl;
    begin
      h = -1;
      for (int unsigned i = 0; i < 32; i++)
        if (y[i]) h = int'(i);
      fl = 5'd0;
      if (h < 0) begin
        f = {sign, 31'h0};
      end else begin
        e = int'(exp_shift) + h - int'(frac_bits);
        y64 = 64'(y);
        if (h > 23) begin
          sh = unsigned'(h - 23);
          sigr = (y64 + (64'd1 << (sh - 1))) >> sh;
          if (sigr[24]) begin
            sigr = sigr >> 1;
            e = e + 1;
          end
        end else begin
          sigr = y64 << (23 - h);
        end
        if (e > 127) begin
          fl = (5'd1 << FF_OF) | (5'd1 << FF_NX);
          f  = {sign, 8'hFF, 23'h0};
        end else if (e < -126) begin
          fl = (5'd1 << FF_UF) | (5'd1 << FF_NX);
          f  = {sign, 31'h0};
        end else begin
          f = {sign, 8'(e + 127), sigr[22:0]};
        end
      end
      return {fl, f};
    end
  endfunction

  function automatic logic [36:0] sfu_fixed_s_to_f32(
      input logic signed [31:0] v, input int unsigned frac_bits);
    logic sign;
    logic [32:0] mag33;
    logic [36:0] r;
    begin
      sign  = v[31];
      mag33 = sign ? 33'(-v) : 33'(v);
      r = sfu_fixed_u_to_f32(mag33[31:0], 10'sd0, frac_bits, sign);
      return r;
    end
  endfunction

  // 23-bit fraction F/2^23 -> FP32 (the reduced variable t for path A).
  function automatic logic [31:0] sfu_frac23_to_f32(input logic [22:0] frac);
    logic [36:0] r;
    begin
      r = sfu_fixed_u_to_f32({9'd0, frac}, 10'sd0, 23, 1'b0);
      return r[31:0];
    end
  endfunction

  // Small signed integer to FP32 (used by log2's e + p reconstruction).
  function automatic logic [31:0] sfu_int_to_f32(input logic signed [9:0] v);
    logic sign;
    logic [31:0] mag;
    logic [36:0] r;
    begin
      if (v[9]) begin
        sign = 1'b1;
        mag  = 32'(-v);
      end else begin
        sign = 1'b0;
        mag  = 32'(v);
      end
      r = sfu_fixed_u_to_f32(mag, 10'sd0, 0, sign);
      return r[31:0];
    end
  endfunction

  // Multiply an FP32 value by 2^shift by adding to the exponent (normal
  // inputs; overflow -> infinity with OF, underflow -> zero with UF).
  function automatic logic [36:0] sfu_f32_scale_exp(
      input logic [31:0] f, input logic signed [9:0] shift);
    int signed enew;
    logic [4:0] fl;
    logic [31:0] res;
    begin
      fl = 5'd0;
      if ((f[30:23] == 8'hFF) || (f[30:23] == 8'h00)) begin
        res = f;
      end else begin
        enew = int'(f[30:23]) + int'(shift);
        if (enew >= 255) begin
          fl  = (5'd1 << FF_OF) | (5'd1 << FF_NX);
          res = {f[31], 8'hFF, 23'h0};
        end else if (enew <= 0) begin
          fl  = (5'd1 << FF_UF) | (5'd1 << FF_NX);
          res = {f[31], 31'h0};
        end else begin
          res = {f[31], 8'(enew), f[22:0]};
        end
      end
      return {fl, res};
    end
  endfunction

  // Signed fixed-point interpolation of the two endpoints in the coefficient
  // ROM: y = y0 + round((y1-y0)*r / 2^16), with r in [0,65535].
  function automatic logic signed [31:0] sfu_pwl_interp(
      input logic signed [31:0] y0, input logic signed [31:0] y1,
      input logic [15:0] r);
    logic signed [63:0] d;
    logic signed [63:0] prod;
    logic signed [63:0] q;
    begin
      d    = 64'($signed(y1)) - 64'($signed(y0));
      prod = d * $signed({1'b0, r});
      q    = (prod + 64'sd32768) >>> 16;
      return 32'($signed(64'($signed(y0)) + q));
    end
  endfunction

  // -------------------------------------------------------------------------
  // Reduction operation selector (RVV vfred*/vred* first pass)
  // -------------------------------------------------------------------------
  typedef enum logic [3:0] {
    SFU_RED_FREDUSUM = 4'd0,  // FP32 unordered sum (lane partials + 8-lane tree)
    SFU_RED_FREDOSUM = 4'd1,  // FP32 ordered sum (strict element order)
    SFU_RED_FREDMAX  = 4'd2,  // FP32 max
    SFU_RED_FREDMIN  = 4'd3,  // FP32 min
    SFU_RED_REDSUM   = 4'd4,  // integer sum (modular, EW bits)
    SFU_RED_REDAND   = 4'd5,  // integer AND
    SFU_RED_REDOR    = 4'd6,  // integer OR
    SFU_RED_REDXOR   = 4'd7,  // integer XOR
    SFU_RED_REDMIN   = 4'd8,  // integer signed min
    SFU_RED_REDMAX   = 4'd9,  // integer signed max
    SFU_RED_REDMINU  = 4'd10, // integer unsigned min
    SFU_RED_REDMAXU  = 4'd11  // integer unsigned max
  } sfu_red_op_e;

  function automatic logic sfu_red_is_fp(input sfu_red_op_e op);
    return (op == SFU_RED_FREDUSUM) || (op == SFU_RED_FREDOSUM) ||
           (op == SFU_RED_FREDMAX) || (op == SFU_RED_FREDMIN);
  endfunction

  function automatic logic sfu_red_is_ordered(input sfu_red_op_e op);
    return (op == SFU_RED_FREDOSUM);
  endfunction

endpackage

`endif // SXRV_SFU_PKG_SV
