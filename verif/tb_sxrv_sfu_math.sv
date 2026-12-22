// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Combinational math bench for the SFU range/range-reconstruct/PWL units (path B).
`ifndef TB_SXRV_SFU_MATH_SV
`define TB_SXRV_SFU_MATH_SV
module tb_sxrv_sfu_math;
  import sxrv_sfu_pkg::*;

  logic [3:0]  op_v;
  logic [31:0] x_v;
  logic        special;
  logic [31:0] special_val;
  logic [4:0]  range_flags;
  sfu_tbl_e     tbl;
  logic [8:0]  seg;
  logic [15:0] residual;
  logic [31:0] t_fp32;
  logic signed [9:0] exp_adj;
  logic        sign_v;
  logic        active;
  logic [63:0] coeff;
  logic [31:0] result;
  logic [4:0]  flags;

  sxrv_sfu_range u_range (
      .op_i(sfu_op_e'(op_v)), .x_i(x_v),
      .special_o(special), .special_val_o(special_val), .flags_o(range_flags),
      .tbl_o(tbl), .seg_o(seg), .residual_o(residual), .t_fp32_o(t_fp32),
      .exp_adj_o(exp_adj), .sign_o(sign_v), .active_o(active)
  );
  sxrv_sfu_coeff #(.NQ(1), .MICRO_MODE(1'b0)) u_coeff (
      .tbl_i(tbl), .seg_i(seg), .coeff_o(coeff)
  );
  sxrv_sfu_pwl u_pwl (
      .op_i(sfu_op_e'(op_v)), .special_i(special), .special_val_i(special_val),
      .range_flags_i(range_flags), .coeff_i(coeff), .residual_i(residual),
      .exp_adj_i(exp_adj), .sign_i(sign_v), .result_o(result), .flags_o(flags)
  );

`include "sfu_vectors.svh"

  int unsigned checks = 0;
  int unsigned errors = 0;
  int unsigned bad_bound = 0;
  int unsigned bad_exact = 0;
  int unsigned bad_flags = 0;

  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL %0s", name);
    end
  endtask

  initial begin
    load_sfu_vectors();
    for (int unsigned i = 0; i < SFU_NVEC; i++) begin
      logic [31:0] refb;
      logic        is_act;
      real apx, refv, err, bound, rel_tol, abs_tol;
      op_v = v_op[i];
      x_v  = v_x[i];
      #1;
      if ((flags & v_mask[i]) !== (v_flags[i] & v_mask[i])) begin
        bad_flags++;
        if (bad_flags <= 12)
          $display("FLAGS op=%0d x=%08h got=%b want=%b mask=%b", v_op[i], v_x[i],
                   flags, v_flags[i], v_mask[i]);
      end
      if (v_exact[i]) begin
        if (result !== v_ref[i]) begin
          bad_exact++;
          if (bad_exact <= 20)
            $display("EXACT op=%0d x=%08h got=%08h want=%08h flags=%b", v_op[i], v_x[i],
                     result, v_ref[i], flags);
        end
      end else begin
        is_act = sfu_op_is_activation(sfu_op_e'(v_op[i]));
        rel_tol = is_act ? (1.0 / 2048.0) : (1.0 / 4096.0);
        abs_tol = is_act ? (1.0 / 2048.0) : (1.0 / 32768.0);
        apx = sxrv_pkg::sxrv_f32_to_real(result);
        refv = sxrv_pkg::sxrv_f32_to_real(v_ref[i]);
        err = (apx > refv) ? (apx - refv) : (refv - apx);
        bound = rel_tol * ((refv < 0.0) ? -refv : refv) + abs_tol;
        if (!(err <= bound)) begin
          bad_bound++;
          if (bad_bound <= 20)
            $display("BOUND op=%0d x=%08h got=%08h ref=%08h err=%g bound=%g", v_op[i], v_x[i],
                     result, v_ref[i], err, bound);
        end
      end
    end
    check("SFU math: all vector bounds met", bad_bound == 0);
    check("SFU math: all exact special results met", bad_exact == 0);
    check("SFU math: exception flags match", bad_flags == 0);
    $display("SFU math: vectors=%0d checks=%0d errors=%0d (bound=%0d exact=%0d flags=%0d)",
             SFU_NVEC, checks, errors, bad_bound, bad_exact, bad_flags);
    if (errors != 0) $fatal(1, "tb_sxrv_sfu_math: %0d failure(s)", errors);
    $finish;
  end
endmodule
`endif // TB_SXRV_SFU_MATH_SV
