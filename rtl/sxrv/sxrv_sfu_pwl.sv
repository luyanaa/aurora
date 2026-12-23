// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Path B (LUT/PWL) single-element arithmetic and reconstruction.
//
// The coefficient ROM supplies rounded endpoint values {y1,y0}; this module
// linearly interpolates with the 16-bit segment residual and reconstructs the
// published FP32 semantics (exponent scale for exp2/exp/rcp/rsqrt, signed
// fixed-point sum for log2, signed Q20 for activations).  Both SFU modes use
// the same range unit's special values and exception flags.

`ifndef SXRV_SFU_PWL_SV
`define SXRV_SFU_PWL_SV

module sxrv_sfu_pwl (
    input  sxrv_sfu_pkg::sfu_op_e op_i,
    input  logic                 special_i,
    input  logic [31:0]          special_val_i,
    input  logic [4:0]           range_flags_i,
    input  logic [63:0]          coeff_i,       // path B {y1, y0} signed endpoints
    input  logic [15:0]          residual_i,
    input  logic signed [9:0]    exp_adj_i,
    input  logic                 sign_i,
    output logic [31:0]          result_o,
    output logic [4:0]           flags_o
);

  import sxrv_sfu_pkg::*;

  always_comb begin
    logic signed [31:0] y0, y1, y;
    logic signed [31:0] total;
    logic [36:0] r;
    logic [31:0] val;
    logic [4:0]  fl;

    y0 = coeff_i[31:0];
    y1 = coeff_i[63:32];
    y  = sfu_pwl_interp(y0, y1, residual_i);
    total = '0;
    r = '0;
    val = 32'd0;
    fl = 5'd0;

    if (special_i) begin
      val = special_val_i;
      fl  = range_flags_i;
    end else begin
      case (op_i)
        SFU_EXP2, SFU_EXP: begin
          r = sfu_fixed_u_to_f32(32'(y), exp_adj_i, 23, 1'b0);
        end
        SFU_LOG2: begin
          total = ($signed(32'(exp_adj_i)) <<< 23) + y;
          r = sfu_fixed_s_to_f32(total, 23);
        end
        SFU_RCP: begin
          r = sfu_fixed_u_to_f32(32'(y), exp_adj_i, 23, sign_i);
        end
        SFU_RSQRT: begin
          r = sfu_fixed_u_to_f32(32'(y), exp_adj_i, 23, 1'b0);
        end
        SFU_SIN, SFU_COS: begin
          // Table holds the positive magnitude in Q23; the quadrant sign is applied here.
          r = sfu_fixed_s_to_f32(y, 23);
          r[31] = r[31] ^ sign_i;
        end
        SFU_COSH: begin
          if (exp_adj_i != 10'sd0) begin
            r = sfu_fixed_u_to_f32(32'(y), exp_adj_i, 23, 1'b0);
          end else begin
            r = sfu_fixed_s_to_f32(y, 20);
          end
        end
        default: begin // tanh / sigmoid / silu / gelu: signed Q20 output
          r = sfu_fixed_s_to_f32(y, 20);
        end
      endcase
      val = r[31:0];
      fl  = range_flags_i | r[36:32];
    end
    result_o = val;
    flags_o  = fl;
  end

endmodule

`endif // SXRV_SFU_PWL_SV
