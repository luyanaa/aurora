// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Per-element FP32 range reduction, classification and special-value handling.
//
// This block converts one binary32 operand into the reduction variable used by
// both SFU implementations:
//   * core primitives reduce to a 7-bit segment index and a 16-bit residual on
//     the interval [0,1) (F = low 23 bits of the Q8.23 value; exp additionally
//     multiplies by log2(e) in fixed point before the split);
//   * tanh/sigmoid/silu/gelu use a uniform 9-bit segment index over the table
//     domain [-16,16] with a 16-bit residual.
// It also publishes the FP32 reduced variable for the path-A micro-sequencer,
// the exponent/sign metadata needed by reconstruction, and the special result
// and exception flags (NaN/Inf/signed zero/domain/FTZ).
//
// FTZ contract: a subnormal input is flushed to signed zero and raises NX
// (the same choice the matrix unit documents for its operand path).  Results
// below the normal range are flushed to signed zero with UF|NX by the
// reconstruction path.  Core domain endpoints follow the rules below:
//   exp2/exp: x >= overflow threshold -> +Inf OF|NX, x < -126 -> +0 UF|NX
//   log2: x=+/-0 -> -Inf DZ; x<0 -> qNaN NV; x=+Inf -> +Inf
//   rcp: x=+/-0 -> +/-Inf DZ; x=+/-Inf -> +/-0
//   rsqrt: x=+/-0 -> +/-Inf DZ; x<0 or -Inf -> qNaN NV; +Inf -> +0
//   activations: |x|>=16 clamp to the asymptote (silu/gelu -> x/0)
//   sin/cos: |x|<256 reduced modulo pi/2; Inf or |x|>=256 -> qNaN NV;
//            sin(±0)=±0, cos(±0)=+1 (subnormal FTZ still raises NX)
//   cosh: even; |x|<8 uses Q20 cosh table, |x|>=8 uses 0.5*2^(x*log2e) via
//         EXP2 table; ±Inf -> +Inf; overflow -> +Inf OF|NX; NaN -> qNaN
// NaN inputs propagate as the canonical quiet NaN 0x7FC00000.

`ifndef SXRV_SFU_RANGE_SV
`define SXRV_SFU_RANGE_SV

module sxrv_sfu_range (
    input  sxrv_sfu_pkg::sfu_op_e op_i,
    input  logic [31:0]          x_i,
    output logic                 special_o,
    output logic [31:0]          special_val_o,
    output logic [4:0]           flags_o,
    output sxrv_sfu_pkg::sfu_tbl_e tbl_o,
    output logic [8:0]           seg_o,
    output logic [15:0]          residual_o,
    output logic [31:0]          t_fp32_o,
    output logic signed [9:0]    exp_adj_o,
    output logic                 sign_o,
    output logic                 active_o
);

  import sxrv_sfu_pkg::*;

  localparam logic [30:0] ABS_8   = 31'h4100_0000; // |8.0|
  localparam logic [30:0] ABS_16  = 31'h4180_0000; // |16.0|
  localparam logic [30:0] ABS_128 = 31'h4300_0000; // |128.0|
  localparam logic [30:0] ABS_256 = 31'h4380_0000; // |256.0|
  localparam logic signed [31:0] LOG2E_Q24 = 32'sd24204406;
  // round(2/pi * 2^30): exact enough for |x| < 256 range reduction (angle error < 1e-7).
  localparam logic signed [31:0] TWO_OVER_PI_Q30 = 32'sd683565276;

  always_comb begin
    logic [31:0] xe;
    logic        ftz_in;
    logic [4:0]  fl;
    logic signed [31:0] xq;
    logic signed [31:0] zq;
    logic signed [63:0] prod;
    int signed   eval;
    int signed   kval;
    int signed   nval;
    logic [22:0] fbits;
    logic signed [32:0] uact;
    logic [8:0]  segc;
    logic [15:0] resc;
    logic [31:0] xabs;
    logic [31:0] uidx;
    logic [1:0]  quad;

    xe      = x_i;
    ftz_in  = 1'b0;
    fl      = 5'd0;
    xq      = '0;
    zq      = '0;
    prod    = '0;
    eval    = 0;
    kval    = 0;
    nval    = 0;
    fbits   = '0;
    uact    = '0;
    segc    = '0;
    resc    = '0;
    xabs    = '0;
    uidx    = '0;
    quad    = 2'd0;

    special_o     = 1'b0;
    special_val_o = 32'd0;
    flags_o       = 5'd0;
    tbl_o         = SFU_TBL_EXP2;
    seg_o         = 9'd0;
    residual_o    = 16'd0;
    t_fp32_o      = 32'd0;
    exp_adj_o     = 10'sd0;
    sign_o        = 1'b0;
    active_o      = 1'b0;

    if (f32_is_subnormal(x_i)) begin
      xe     = {x_i[31], 31'h0};
      ftz_in = 1'b1;
      fl[FF_NX] = 1'b1;
    end

    if (f32_is_nan(xe)) begin
      // NaN passes through as canonical qNaN; no new exception is signalled.
      special_o     = 1'b1;
      special_val_o = SFU_QNAN;
    end else if (sfu_op_is_activation(op_i)) begin
      // ---------------- bounded activation tables ----------------
      if (f32_is_zero(xe)) begin
        special_o = 1'b1;
        case (op_i)
          SFU_TANH, SFU_SILU, SFU_GELU: special_val_o = {xe[31], 31'h0};
          SFU_SIGMOID:                  special_val_o = 32'h3F00_0000; // 0.5
          default:                      special_val_o = 32'h0000_0000;
        endcase
      end else if (f32_is_inf(xe)) begin
        special_o = 1'b1;
        case (op_i)
          SFU_TANH:    special_val_o = xe[31] ? SFU_NEG_ONE : SFU_ONE;
          SFU_SIGMOID: special_val_o = xe[31] ? SFU_ZERO_POS : SFU_ONE;
          SFU_SILU:    special_val_o = xe[31] ? SFU_ZERO_POS : SFU_INF_POS;
          SFU_GELU:    special_val_o = xe[31] ? SFU_ZERO_POS : SFU_INF_POS;
          default:     special_val_o = SFU_QNAN;
        endcase
      end else if (!xe[31] && (xe[30:0] >= ABS_16)) begin
        // x >= +16: asymptotic region
        special_o = 1'b1;
        case (op_i)
          SFU_TANH:    special_val_o = SFU_ONE;
          SFU_SIGMOID: special_val_o = SFU_ONE;
          SFU_SILU:    special_val_o = xe;
          SFU_GELU:    special_val_o = xe;
          default:     special_val_o = SFU_QNAN;
        endcase
      end else if (xe[31] && (xe[30:0] >= ABS_16)) begin
        // x <= -16
        special_o = 1'b1;
        case (op_i)
          SFU_TANH:    special_val_o = SFU_NEG_ONE;
          SFU_SIGMOID: special_val_o = SFU_ZERO_POS;
          SFU_SILU:    special_val_o = SFU_ZERO_POS;
          SFU_GELU:    special_val_o = SFU_ZERO_POS;
          default:     special_val_o = SFU_QNAN;
        endcase
      end else begin
        // Table path over [-16,16): fixed Q20 offset maps to 512 segments of 16 bits.
        xq    = sfu_f32_to_q(xe, 20);
        uact  = 33'($signed(xq)) + 33'sd16777216; // +16*2^20
        segc  = 9'(uact >> 16);
        resc  = uact[15:0];
        tbl_o      = SFU_TBL_TANH;
        case (op_i)
          SFU_TANH:    tbl_o = SFU_TBL_TANH;
          SFU_SIGMOID: tbl_o = SFU_TBL_SIGMOID;
          SFU_SILU:    tbl_o = SFU_TBL_SILU;
          SFU_GELU:    tbl_o = SFU_TBL_GELU;
          default:     tbl_o = SFU_TBL_TANH;
        endcase
        seg_o      = segc;
        residual_o = resc;
        t_fp32_o   = xe;
        exp_adj_o  = 10'sd0;
        sign_o     = 1'b0;
        active_o   = 1'b1;
        fl[FF_NX]  = 1'b1;
      end
    end else begin
      // ---------------- core primitives ----------------
      case (op_i)
        SFU_EXP2, SFU_EXP: begin
          if (f32_is_zero(xe)) begin
            special_o     = 1'b1;
            special_val_o = SFU_ONE;
          end else if (f32_is_inf(xe)) begin
            special_o     = 1'b1;
            special_val_o = xe[31] ? SFU_ZERO_POS : SFU_INF_POS;
          end else begin
            // Guard the fixed-point multiply range for exp before converting.
            if ((op_i == SFU_EXP) && !xe[31] && (xe[30:0] >= ABS_128)) begin
              special_o     = 1'b1;
              special_val_o = SFU_INF_POS;
              fl[FF_OF]     = 1'b1;
              fl[FF_NX]     = 1'b1;
            end else if ((op_i == SFU_EXP) && xe[31] && (xe[30:0] >= ABS_128)) begin
              special_o     = 1'b1;
              special_val_o = SFU_ZERO_POS;
              fl[FF_UF]     = 1'b1;
              fl[FF_NX]     = 1'b1;
            end else begin
              xq = sfu_f32_to_q(xe, 23);
              if (op_i == SFU_EXP) begin
                prod = 64'($signed(xq)) * 64'($signed(LOG2E_Q24));
                zq   = 32'((prod + 64'sd8388608) >>> 24); // Q8.23, rounded
              end else begin
                zq = xq;
              end
              nval  = int'($signed(zq) >>> 23);
              fbits = zq[22:0];
              if (nval >= 128) begin
                special_o     = 1'b1;
                special_val_o = SFU_INF_POS;
                fl[FF_OF]     = 1'b1;
                fl[FF_NX]     = 1'b1;
              end else if (nval < -126) begin
                special_o     = 1'b1;
                special_val_o = SFU_ZERO_POS;
                fl[FF_UF]     = 1'b1;
                fl[FF_NX]     = 1'b1;
              end else begin
                tbl_o      = SFU_TBL_EXP2;
                seg_o      = {2'b0, fbits[22:16]};
                residual_o = fbits[15:0];
                t_fp32_o   = sfu_frac23_to_f32(fbits);
                exp_adj_o  = 10'(nval);
                sign_o     = 1'b0;
                active_o   = 1'b1;
                fl[FF_NX]  = 1'b1;
              end
            end
          end
        end
        SFU_LOG2: begin
          if (f32_is_zero(xe)) begin
            special_o     = 1'b1;
            special_val_o = SFU_INF_NEG;
            fl[FF_DZ]     = 1'b1;
          end else if (f32_is_inf(xe)) begin
            special_o = 1'b1;
            if (xe[31]) begin
              special_val_o = SFU_QNAN;
              fl[FF_NV]     = 1'b1;
            end else begin
              special_val_o = SFU_INF_POS;
            end
          end else if (xe[31]) begin
            special_o     = 1'b1;
            special_val_o = SFU_QNAN;
            fl[FF_NV]     = 1'b1;
          end else begin
            eval   = int'(xe[30:23]) - 127;
            fbits  = xe[22:0];
            tbl_o      = SFU_TBL_LOG2;
            seg_o      = {2'b0, fbits[22:16]};
            residual_o = fbits[15:0];
            t_fp32_o   = sfu_frac23_to_f32(fbits);
            exp_adj_o  = 10'(eval);
            sign_o     = 1'b0;
            active_o   = 1'b1;
            fl[FF_NX]  = 1'b1;
          end
        end
        SFU_RCP: begin
          if (f32_is_zero(xe)) begin
            special_o     = 1'b1;
            special_val_o = xe[31] ? SFU_INF_NEG : SFU_INF_POS;
            fl[FF_DZ]     = 1'b1;
          end else if (f32_is_inf(xe)) begin
            special_o     = 1'b1;
            special_val_o = xe[31] ? SFU_ZERO_NEG : SFU_ZERO_POS;
          end else begin
            eval   = int'(xe[30:23]) - 127;
            fbits  = xe[22:0];
            tbl_o      = SFU_TBL_RCP;
            seg_o      = {2'b0, fbits[22:16]};
            residual_o = fbits[15:0];
            t_fp32_o   = sfu_frac23_to_f32(fbits);
            exp_adj_o  = 10'(-eval);
            sign_o     = xe[31];
            active_o   = 1'b1;
            fl[FF_NX]  = 1'b1;
          end
        end
        SFU_RSQRT: begin
          if (f32_is_zero(xe)) begin
            special_o     = 1'b1;
            special_val_o = xe[31] ? SFU_INF_NEG : SFU_INF_POS;
            fl[FF_DZ]     = 1'b1;
          end else if (f32_is_inf(xe)) begin
            special_o = 1'b1;
            if (xe[31]) begin
              special_val_o = SFU_QNAN;
              fl[FF_NV]     = 1'b1;
            end else begin
              special_val_o = SFU_ZERO_POS;
            end
          end else if (xe[31]) begin
            special_o     = 1'b1;
            special_val_o = SFU_QNAN;
            fl[FF_NV]     = 1'b1;
          end else begin
            eval     = int'(xe[30:23]) - 127;
            kval     = eval >>> 1; // floor(e/2) for signed e
            fbits    = xe[22:0];
            tbl_o      = eval[0] ? SFU_TBL_RSQRT_O : SFU_TBL_RSQRT_E;
            seg_o      = {2'b0, fbits[22:16]};
            residual_o = fbits[15:0];
            t_fp32_o   = sfu_frac23_to_f32(fbits);
            exp_adj_o  = 10'(-kval);
            sign_o     = 1'b0;
            active_o   = 1'b1;
            fl[FF_NX]  = 1'b1;
          end
        end
        SFU_SIN, SFU_COS: begin
          if (f32_is_zero(xe)) begin
            // exact zeros preserve signed zero for sin and return +1 for cos.
            special_o     = 1'b1;
            special_val_o = (op_i == SFU_SIN) ? xe : SFU_ONE;
          end else if (f32_is_inf(xe) || (xe[30:0] >= ABS_256)) begin
            special_o     = 1'b1;
            special_val_o = SFU_QNAN;
            fl[FF_NV]     = 1'b1;
          end else begin
            // Reduce |x| modulo pi/2 in Q8.23: n = quadrant, f = reduced u in [0,1).
            xabs = {1'b0, xe[30:0]};
            xq   = sfu_f32_to_q(xabs, 23);
            prod = 64'($signed(xq)) * 64'($signed(TWO_OVER_PI_Q30));
            zq   = 32'((prod + 64'sd536870912) >>> 30);
            quad = zq[24:23];
            fbits = zq[22:0];
            if (op_i == SFU_SIN) begin
              tbl_o  = quad[0] ? SFU_TBL_COS : SFU_TBL_SIN;
              sign_o = xe[31] ^ quad[1];
            end else begin
              tbl_o  = quad[0] ? SFU_TBL_SIN : SFU_TBL_COS;
              sign_o = quad[1] ^ quad[0];
            end
            seg_o      = {2'b0, fbits[22:16]};
            residual_o = fbits[15:0];
            t_fp32_o   = sfu_frac23_to_f32(fbits);
            exp_adj_o  = 10'sd0;
            active_o   = 1'b1;
            fl[FF_NX]  = 1'b1;
          end
        end
        SFU_COSH: begin
          if (f32_is_zero(xe)) begin
            special_o     = 1'b1;
            special_val_o = SFU_ONE;
          end else if (f32_is_inf(xe)) begin
            special_o     = 1'b1;
            special_val_o = SFU_INF_POS;
          end else if (xe[30:0] >= ABS_128) begin
            special_o     = 1'b1;
            special_val_o = SFU_INF_POS;
            fl[FF_OF]     = 1'b1;
            fl[FF_NX]     = 1'b1;
          end else begin
            xabs = {1'b0, xe[30:0]};
            if (xabs[30:0] >= ABS_8) begin
              // Large |x|: cosh(x) = 0.5*2^(x*log2(e)) with relative error < 1.1e-7 at 8.
              xq   = sfu_f32_to_q(xabs, 23);
              prod = 64'($signed(xq)) * 64'($signed(LOG2E_Q24));
              zq   = 32'((prod + 64'sd8388608) >>> 24);
              nval = int'($signed(zq) >>> 23);
              if (nval >= 129) begin
                special_o     = 1'b1;
                special_val_o = SFU_INF_POS;
                fl[FF_OF]     = 1'b1;
                fl[FF_NX]     = 1'b1;
              end else begin
                fbits = zq[22:0];
                tbl_o      = SFU_TBL_EXP2;
                seg_o      = {2'b0, fbits[22:16]};
                residual_o = fbits[15:0];
                t_fp32_o   = sfu_frac23_to_f32(fbits);
                exp_adj_o  = 10'(nval - 1);
                sign_o     = 1'b0;
                active_o   = 1'b1;
                fl[FF_NX]  = 1'b1;
              end
            end else begin
              // Small |x|: u = |x|/8 in [0,1); Q22 fixed gives a 25-bit table index.
              xq   = sfu_f32_to_q(xabs, 22);
              uidx = 32'(xq);
              tbl_o      = SFU_TBL_COSH;
              seg_o      = 9'(uidx[24:16]);
              residual_o = uidx[15:0];
              t_fp32_o   = sfu_frac23_to_f32(uidx[24:2]);
              exp_adj_o  = 0;
              sign_o     = 1'b0;
              active_o   = 1'b1;
              fl[FF_NX]  = 1'b1;
            end
          end
        end
        default: begin
          // The controller rejects unsupported sub-operations before a lane starts.
          special_o     = 1'b1;
          special_val_o = SFU_QNAN;
          fl[FF_NV]     = 1'b1;
        end
      endcase
    end

    flags_o = fl;
  end

endmodule

`endif // SXRV_SFU_RANGE_SV
