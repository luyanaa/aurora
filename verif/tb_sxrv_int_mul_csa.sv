// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Equivalence bench for the shared-CSA multiplier candidate against the segmented
// sxrv_int_mul leaf: full low/high product for all widths/sign combinations, and
// multiply-accumulate low result including subtraction modulo 2^SEW.

`timescale 1ns/1ps
module tb_sxrv_int_mul_csa;
  logic [63:0] a, b, acc, low_ref, high_ref, low_csa, high_csa;
  logic [2:0]  ew;
  logic        sa, sb, is_mac, is_sub;

  sxrv_int_mul u_ref (
      .a_i(a), .b_i(b), .elem_bits_i(ew),
      .signed_a_i(sa), .signed_b_i(sb),
      .low_o(low_ref), .high_o(high_ref)
  );
  sxrv_int_mul_csa u_csa (
      .a_i(a), .b_i(b), .acc_i(acc), .elem_bits_i(ew),
      .signed_a_i(sa), .signed_b_i(sb),
      .is_mac_i(is_mac), .is_sub_i(is_sub),
      .low_o(low_csa), .high_o(high_csa)
  );

  int unsigned checks = 0, errors = 0;
  logic [63:0] exp_low;
  logic [5:0] ew_d;
  int unsigned w, epg;

  task automatic check_vec(input logic [63:0] av, input logic [63:0] bv,
                           input logic [63:0] cv, input int unsigned ewc,
                           input logic ssa, input logic ssb,
                           input logic mac, input logic sub);
    logic [63:0] el, eh;
    logic [63:0] emask;
    logic [63:0] a_slot, b_slot, c_slot, p_low;
    logic [127:0] prod_u;
    int unsigned width, slot;
    begin
      a = av; b = bv; acc = cv; ew = 3'(ewc); sa = ssa; sb = ssb;
      is_mac = mac; is_sub = sub;
      #1;
      width = 8 << ewc;
      epg = 64 / width;
      if (!mac) begin
        checks++;
        if (low_csa !== low_ref || high_csa !== high_ref) begin
          errors++;
          if (errors < 12)
            $display("MUL mismatch ew=%0d sa=%b sb=%b a=%h b=%h got=%h/%h want=%h/%h",
                     ew, sa, sb, a, b, low_csa, high_csa, low_ref, high_ref);
        end
      end else begin
        // Reference MAC low element-wise modulo 2^SEW (signedness does not change low bits).
        exp_low = 64'd0;
        for (slot = 0; slot < epg; slot++) begin
          emask = (width == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << width) - 1);
          a_slot = (av >> (slot * width)) & emask;
          b_slot = (bv >> (slot * width)) & emask;
          c_slot = (cv >> (slot * width)) & emask;
          // Low SEW bits of a product are independent of signedness; the unsigned
          // 128-bit product carries the right low bits for both interpretations.
          prod_u = 128'(a_slot) * 128'(b_slot);
          p_low = prod_u[63:0];
          if (sub) p_low = (c_slot - p_low) & emask;
          else     p_low = (c_slot + p_low) & emask;
          exp_low |= (p_low & emask) << (slot * width);
        end
        checks++;
        if (low_csa !== exp_low) begin
          errors++;
          if (errors < 12)
            $display("MAC mismatch ew=%0d sa=%b sb=%b sub=%b a=%h b=%h acc=%h got=%h want=%h",
                     ew, sa, sb, sub, a, b, cv, low_csa, exp_low);
        end
      end
    end
  endtask

  initial begin
    a = 0; b = 0; acc = 0; ew = 0; sa = 0; sb = 0; is_mac = 0; is_sub = 0;
    #2;
    // Directed corner vectors at every width: all-zero, all-one, sign-bit only,
    // mixed-signedness and accumulator wrap/subtract.
    for (int ww = 0; ww < 4; ww++) begin
      logic [63:0] mask;
      mask = (ww == 3) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << (8 << ww)) - 1);
      for (int sa_i = 0; sa_i < 2; sa_i++)
        for (int sb_i = 0; sb_i < 2; sb_i++) begin
          logic [63:0] va[0:3];
          logic [63:0] vb[0:3];
          va[0] = 64'd0; va[1] = mask; va[2] = (64'd1 << ((8 << ww) - 1));
          va[3] = 64'hAAAA_AAAA_AAAA_AAAA & mask;
          vb[0] = 64'd0; vb[1] = mask; vb[2] = (64'd1 << ((8 << ww) - 1));
          vb[3] = 64'h5555_5555_5555_5555 & mask;
          for (int i = 0; i < 4; i++) begin
            for (int j = 0; j < 4; j++) begin
              check_vec(va[i], vb[j], 64'h0123_4567_89AB_CDEF & mask, ww,
                        1'(sa_i), 1'(sb_i), 1'b0, 1'b0);
              check_vec(va[i], vb[j], 64'h0123_4567_89AB_CDEF & mask, ww,
                        1'(sa_i), 1'(sb_i), 1'b1, 1'b0);
              check_vec(va[i], vb[j], 64'h0123_4567_89AB_CDEF & mask, ww,
                        1'(sa_i), 1'(sb_i), 1'b1, 1'b1);
            end
          end
        end
    end
    // Random vectors.
    for (int t = 0; t < 4000; t++) begin
      logic [63:0] ra, rb, rc;
      ra = {$urandom, $urandom};
      rb = {$urandom, $urandom};
      rc = {$urandom, $urandom};
      check_vec(ra, rb, rc, t % 4, 1'($urandom), 1'($urandom), 1'b0, 1'b0);
      check_vec(ra, rb, rc, t % 4, 1'($urandom), 1'($urandom), 1'b1, 1'(t & 1));
    end
    $display("int-mul-csa: checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_int_mul_csa failed");
    $finish;
  end
endmodule
