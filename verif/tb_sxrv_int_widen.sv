// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Leaf bench for sxrv_int_widen: all widening integer operations at SEW 8/16/32.
// Each vector compares the 64-bit destination granule against an independent 128-bit
// reference implementation for every control combination and random operand.

`timescale 1ns/1ps

module tb_sxrv_int_widen;

  logic [63:0] src2_nar, src1_nar, src2_wide, acc, scalar;
  logic        wide2, scalar1, is_mul, is_macc, is_sub, sign2, sign1, half;
  logic [2:0]  sew_code;
  logic [63:0] result;

  sxrv_int_widen dut (
      .src2_nar_i  (src2_nar),
      .src1_nar_i  (src1_nar),
      .src2_wide_i (src2_wide),
      .acc_i       (acc),
      .scalar_i    (scalar),
      .wide2_i     (wide2),
      .scalar1_i   (scalar1),
      .is_mul_i    (is_mul),
      .is_macc_i   (is_macc),
      .is_sub_i    (is_sub),
      .sign2_i     (sign2),
      .sign1_i     (sign1),
      .half_i      (half),
      .sew_code_i  (sew_code),
      .result_o    (result)
  );

  int unsigned checks = 0;
  int unsigned errors = 0;
  logic [63:0] rng = 64'h9E37_79B9_7F4A_7C15;

  function automatic logic [63:0] next_rng();
    rng = rng ^ (rng << 7);
    rng = rng ^ (rng >> 9);
    rng = rng * 64'hBF58_476D_1CE4_E5B9;
    return rng;
  endfunction

  function automatic logic signed [127:0] ref_ext(input logic [63:0] gran,
                                                    input int unsigned idx,
                                                    input int unsigned w,
                                                    input logic sgn);
    logic [63:0] e;
    logic [127:0] r;
    logic [63:0] mask;
    begin
      mask = (64'd1 << w) - 64'd1;
      e = (gran >> (idx * w)) & mask;
      r = {64'd0, e};
      if (sgn && e[w-1])
        r = r | ~((128'd1 << w) - 128'd1);
      return $signed(r);
    end
  endfunction

  task automatic run_one();
    int unsigned w;
    int unsigned dpw;
    int unsigned epg;
    logic [63:0] exp;
    logic signed [127:0] x, y, p, rv;
    begin
      w   = (sew_code == 3'b000) ? 8 : ((sew_code == 3'b001) ? 16 : 32);
      dpw = 2 * w;
      epg = 64 / dpw;
      exp = '0;
      for (int unsigned s = 0; s < epg; s++) begin
        int unsigned ns;
        logic [63:0] match;
        ns = s + (half ? epg : 0);
        match = (64'd1 << w) - 64'd1;
        if (is_mul) begin
          x = ref_ext(src2_nar, ns, w, sign2);
          y = scalar1 ? ref_ext(scalar, 0, w, sign1)
                      : ref_ext(src1_nar, ns, w, sign1);
          p = x * y;
          if (is_macc) begin
            logic [127:0] av;
            av = {64'd0, acc >> (s * dpw)} & ((128'd1 << dpw) - 128'd1);
            rv = $signed(av) + p;
          end else begin
            rv = p;
          end
        end else begin
          if (wide2) begin
            logic [127:0] wv;
            wv = {64'd0, src2_wide >> (s * dpw)} & ((128'd1 << dpw) - 128'd1);
            x = $signed(wv);
          end else begin
            x = ref_ext(src2_nar, ns, w, sign2);
          end
          y = scalar1 ? ref_ext(scalar, 0, w, sign1)
                      : ref_ext(src1_nar, ns, w, sign1);
          rv = is_sub ? (x - y) : (x + y);
        end
        for (int unsigned b = 0; b < dpw; b++)
          exp[s * dpw + b] = rv[b];
      end
      #1;
      checks++;
      if (result !== exp) begin
        errors++;
        if (errors <= 8)
          $display("FAIL sew=%0d wide2=%0b scalar1=%0b mul=%0b macc=%0b sub=%0b s2=%0b s1=%0b half=%0b got=%016h want=%016h",
                   w, wide2, scalar1, is_mul, is_macc, is_sub, sign2, sign1, half,
                   result, exp);
      end
    end
  endtask

  initial begin
    wide2 = 0; scalar1 = 0; is_mul = 0; is_macc = 0; is_sub = 0;
    sign2 = 0; sign1 = 0; half = 0; sew_code = 0;
    src2_nar = 0; src1_nar = 0; src2_wide = 0; acc = 0; scalar = 0;

    for (int unsigned wi = 0; wi < 3; wi++) begin
      sew_code = 3'(wi);
      // Add/sub forms: .vv/.vx/.wv/.wx x all signedness pairs x add/sub.
      for (int unsigned wf = 0; wf < 2; wf++) begin
        for (int unsigned sf = 0; sf < 2; sf++) begin
          for (int unsigned sgn = 0; sgn < 4; sgn++) begin
            for (int unsigned sb = 0; sb < 2; sb++) begin
              wide2   = wf[0];
              scalar1 = sf[0];
              is_mul  = 1'b0;
              is_macc = 1'b0;
              is_sub  = sb[0];
              sign2   = sgn[0];
              sign1   = sgn[1];
              for (int unsigned n = 0; n < 48; n++) begin
                src2_nar  = next_rng();
                src1_nar  = next_rng();
                src2_wide = next_rng();
                acc       = next_rng();
                scalar    = next_rng();
                half      = n[0];
                run_one();
              end
            end
          end
        end
      end
      // Multiply and multiply-add forms.
      for (int unsigned sf = 0; sf < 2; sf++) begin
        for (int unsigned ma = 0; ma < 2; ma++) begin
          for (int unsigned sgn = 0; sgn < 4; sgn++) begin
            wide2   = 1'b0;
            scalar1 = sf[0];
            is_mul  = 1'b1;
            is_macc = ma[0];
            is_sub  = 1'b0;
            sign2   = sgn[0];
            sign1   = sgn[1];
            for (int unsigned n = 0; n < 48; n++) begin
              src2_nar  = next_rng();
              src1_nar  = next_rng();
              src2_wide = next_rng();
              acc       = next_rng();
              scalar    = next_rng();
              half      = n[0];
              run_one();
            end
          end
        end
      end
    end

    $display("int-widen: vectors=%0d checks=%0d errors=%0d", checks, checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_int_widen: %0d error(s)", errors);
    $display("PASS tb_sxrv_int_widen");
    $finish;
  end

endmodule
