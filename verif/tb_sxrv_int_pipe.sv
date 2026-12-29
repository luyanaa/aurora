// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Directed/random equivalence bench for the two-stage pipelined lane integer ALU.
// Every accepted input is checked against the combinational sxrv_int_alu reference for
// result, saturation flags and compare mask, with random downstream backpressure.

`timescale 1ns/1ps
module tb_sxrv_int_pipe;
  import sxrv_int_pkg::*;

  localparam int unsigned N = 8;
  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;

  logic                         valid_i, ready_o, valid_o, accept_i;
  logic                         ready_csa, valid_csa;
  logic [63:0]                  a_i, b_i, acc_i;
  logic [2:0]                   elem_bits_i;
  logic [5:0]                   func_i;
  logic                         signed_i;
  logic [1:0]                   vxrm_i;
  logic [N-1:0]                 slot_en_i;
  logic [63:0]                  result_o, result_csa;
  logic [N-1:0]                 sat_o, mask_o, sat_csa, mask_csa;

  logic [63:0]                  ref_result;
  logic [N-1:0]                 ref_sat, ref_mask;

  sxrv_int_pipe #(.MAX_EPG(N), .ADDER_MODE(1)) u_dut (
    .clk_i(clk), .rst_ni(rst_n), .flush_i(1'b0),
    .valid_i(valid_i), .a_i(a_i), .b_i(b_i), .acc_i(acc_i),
    .elem_bits_i(elem_bits_i), .func_i(alu_func_e'(func_i)),
    .signed_i(signed_i), .vxrm_i(vxrm_i), .slot_en_i(slot_en_i),
    .ready_o(ready_o), .valid_o(valid_o), .busy_o(busy_o), .accept_i(accept_i),
    .result_o(result_o), .sat_o(sat_o), .mask_o(mask_o)
  );

  sxrv_int_pipe #(.MAX_EPG(N), .ADDER_MODE(1), .MUL_IMPL(1)) u_dut_csa (
    .clk_i(clk), .rst_ni(rst_n), .flush_i(1'b0),
    .valid_i(valid_i), .a_i(a_i), .b_i(b_i), .acc_i(acc_i),
    .elem_bits_i(elem_bits_i), .func_i(alu_func_e'(func_i)),
    .signed_i(signed_i), .vxrm_i(vxrm_i), .slot_en_i(slot_en_i),
    .ready_o(ready_csa), .valid_o(valid_csa), .busy_o(busy_csa), .accept_i(accept_i),
    .result_o(result_csa), .sat_o(sat_csa), .mask_o(mask_csa)
  );

  sxrv_int_alu #(.MAX_EPG(N), .ADDER_MODE(1)) u_ref (
    .a_i(a_i), .b_i(b_i), .elem_bits_i(elem_bits_i),
    .func_i(alu_func_e'(func_i)), .signed_i(signed_i), .acc_i(acc_i),
    .vxrm_i(vxrm_i), .result_o(ref_result), .sat_o(ref_sat), .mask_o(ref_mask)
  );

  logic [5:0] funcs [0:63];
  int unsigned nfuncs;
  logic [63:0] exp_result;
  logic [N-1:0] exp_sat, exp_mask;
  logic exp_valid;
  int checks = 0, errors = 0;

  function automatic logic [63:0] rnd64(input int unsigned seed);
    return {32'(seed * 32'h9E37_79B1 + 32'h1234_5678),
            32'(seed * 32'h85EB_CA6B + 32'hCAFE_BABE)};
  endfunction

  // Independent vector compare reference for the divide/remainder functions consumed by
  // the pipeline (the combinational ALU reference intentionally stays divide-free).
  function automatic logic [63:0] tb_div_ref(input logic [5:0] f,
                                             input logic [63:0] av,
                                             input logic [63:0] bv,
                                             input logic [2:0] ewc);
    int unsigned width, epg;
    logic [63:0] mask, out, ua, ub, q, r, sign_ext;
    longint signed sa, sb, sq, sr;
    logic sgn, rem;
    begin
      width = 8 << int'(ewc);
      epg = 64 / width;
      mask = (width == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << width) - 1);
      sgn = (f == 6'd47) || (f == 6'd49);
      rem = (f == 6'd48) || (f == 6'd49);
      out = '0;
      for (int unsigned k = 0; k < epg; k++) begin
        ua = (av >> (k * width)) & mask;
        ub = (bv >> (k * width)) & mask;
        if (!sgn) begin
          if (ub == 0) begin q = mask; r = ua; end
          else begin q = ua / ub; r = ua % ub; end
        end else begin
          if (ub == 0) begin q = mask; r = ua; end
          else if ((ua == (64'd1 << (width - 1))) && (ub == mask)) begin
            q = ua; r = 64'd0;
          end else begin
            sign_ext = 64'(ua | ((ua >> (width - 1)) ? ~mask : 64'd0));
            sa = $signed(sign_ext);
            sign_ext = 64'(ub | ((ub >> (width - 1)) ? ~mask : 64'd0));
            sb = $signed(sign_ext);
            sq = sa / sb;
            sr = sa % sb;
            q = sq[63:0] & mask;
            r = sr[63:0] & mask;
          end
        end
        out |= ((rem ? r : q) & mask) << (k * width);
      end
      tb_div_ref = out;
    end
  endfunction

  bit stalled;
  bit in_fire;
  int unsigned ops, sent, cyc;

  initial begin
    nfuncs = 0;
    for (int f = 1; f <= 13; f++) begin funcs[nfuncs] = 6'(f); nfuncs++; end
    for (int f = 18; f <= 41; f++) begin funcs[nfuncs] = 6'(f); nfuncs++; end
    funcs[nfuncs] = 6'd34; nfuncs++;
    for (int f = 46; f <= 49; f++) begin funcs[nfuncs] = 6'(f); nfuncs++; end

    valid_i = 0; accept_i = 1; stalled = 0;
    a_i = 0; b_i = 0; acc_i = 0; elem_bits_i = 0;
    func_i = 0; signed_i = 0; vxrm_i = 0; slot_en_i = '1;
    exp_valid = 0; exp_result = 0; exp_sat = 0; exp_mask = 0;
    repeat (4) @(posedge clk);
    rst_n = 1;

    // Each operation keeps its function stable until its pipeline has drained, matching
    // the lane's single-instruction contract for the shared adder.
    for (ops = 0; ops < 500; ops++) begin
      func_i    = funcs[ops % nfuncs];
      elem_bits_i = 3'((ops + (ops / nfuncs)) % 4);
      signed_i  = 1'(ops >> 2);
      vxrm_i    = 2'(ops >> 3);
      sent      = 0;
      stalled   = 0;
      cyc       = 0;
      while ((sent < 8 || valid_o || exp_valid) && cyc < 3000) begin
        @(negedge clk);
        if (!stalled && sent < 8) begin
          valid_i    = 1'b1;
          a_i        = rnd64(ops * 37 + cyc + 1);
          b_i        = rnd64(ops * 53 + cyc + 101);
          acc_i      = rnd64(ops * 71 + cyc + 203);
          slot_en_i  = N'($random ^ (ops * 32'h1021));
        end else if (sent >= 8) begin
          valid_i    = 1'b0;
        end
        accept_i = (sent >= 8) ? 1'b1 : (((cyc % 5) != 2) && ((cyc % 7) != 4));
        #1;
        if (valid_csa !== valid_o) begin
          errors++;
          if (errors < 8) $display("CSA valid mismatch op=%0d cyc=%0d seg=%b csa=%b",
                                   ops, cyc, valid_o, valid_csa);
        end
        if (ready_csa !== ready_o) begin
          errors++;
          if (errors < 8) $display("CSA ready mismatch op=%0d cyc=%0d seg=%b csa=%b",
                                   ops, cyc, ready_o, ready_csa);
        end
        if (busy_csa !== busy_o) begin
          errors++;
          if (errors < 8) $display("CSA busy mismatch op=%0d cyc=%0d seg=%b csa=%b",
                                   ops, cyc, busy_o, busy_csa);
        end
        if (valid_o && accept_i) begin
          if (!exp_valid) begin
            errors++;
            if (errors < 8) $display("unexpected output op=%0d cyc=%0d res=%h", ops, cyc, result_o);
          end else begin
            checks++;
            if (result_o !== exp_result || sat_o !== exp_sat || mask_o !== exp_mask) begin
              errors++;
              if (errors < 12)
                $display("MISMATCH seg op=%0d func=%0d ew=%0d signed=%0d vxrm=%0d got=%h/%b/%b want=%h/%b/%b",
                         ops, func_i, elem_bits_i, signed_i, vxrm_i,
                         result_o, sat_o, mask_o, exp_result, exp_sat, exp_mask);
            end
            checks++;
            if (result_csa !== exp_result || sat_csa !== exp_sat || mask_csa !== exp_mask) begin
              errors++;
              if (errors < 12)
                $display("MISMATCH csa op=%0d func=%0d ew=%0d signed=%0d vxrm=%0d got=%h/%b/%b want=%h/%b/%b",
                         ops, func_i, elem_bits_i, signed_i, vxrm_i,
                         result_csa, sat_csa, mask_csa, exp_result, exp_sat, exp_mask);
            end
            exp_valid = 0;
          end
        end
        in_fire = valid_i && ready_o;
        if (in_fire) begin
          if (exp_valid) begin
            errors++;
            if (errors < 8) $display("expected queue overflow op=%0d cyc=%0d", ops, cyc);
          end
          if ((func_i >= 6'd46) && (func_i <= 6'd49)) begin
            exp_result = tb_div_ref(func_i, a_i, b_i, elem_bits_i);
            exp_sat    = '0;
            exp_mask   = '0;
          end else begin
            exp_result = ref_result;
            exp_sat    = ref_sat & slot_en_i;
            exp_mask   = ref_mask & slot_en_i;
          end
          exp_valid  = 1'b1;
          sent++;
          stalled = 0;
        end else begin
          stalled = 1;
        end
        @(posedge clk);
        cyc++;
      end
      if (sent != 8 || exp_valid || valid_o) begin
        errors++;
        if (errors < 8) $display("operation did not drain op=%0d sent=%0d exp=%b vo=%b cyc=%0d",
                                 ops, sent, exp_valid, valid_o, cyc);
      end
    end
    // ---- one-register pipeline: latency 1 after an accepted input, II=1 ----
    begin : latency_ii
      int unsigned seen;
      @(negedge clk);
      valid_i = 1'b1;
      accept_i = 1'b1;
      func_i = 6'd1;          // ADD
      elem_bits_i = 3'b010;
      signed_i = 1'b0;
      vxrm_i = 2'b00;
      slot_en_i = '1;
      a_i = 64'h10; b_i = 64'h20; acc_i = '0;
      #1;
      if (!ready_o || !ready_csa) begin
        errors++; $display("latency check: not ready on empty pipe");
      end
      @(posedge clk); #1;
      checks++;
      if (!valid_o || result_o !== 64'h30) begin
        errors++;
        $display("latency check: expected ADD result one cycle after launch, vo=%b res=%h",
                 valid_o, result_o);
      end
      checks++;
      if (!valid_csa || result_csa !== 64'h30) begin
        errors++;
        $display("latency check (CSA): expected ADD result one cycle after launch, vo=%b res=%h",
                 valid_csa, result_csa);
      end
      seen = 0;
      for (int k = 0; k < 16; k++) begin
        @(negedge clk);
        valid_i = 1'b1;
        a_i = 64'(k * 3 + 1);
        b_i = 64'(k * 5 + 2);
        #1;
        if (ready_o && ready_csa) begin
          @(posedge clk); #1;
          if (valid_o) seen++;
          if (!valid_csa) begin
            errors++;
            $display("II check: CSA valid dropped at cycle %0d", k);
          end
        end else begin
          errors++;
          $display("II check: ready dropped at cycle %0d", k);
        end
      end
      checks++;
      if (seen != 16) begin
        errors++;
        $display("II check: expected 16 outputs in 16 cycles, saw %0d", seen);
      end
      @(negedge clk); valid_i = 1'b0; accept_i = 1'b1;
      @(posedge clk);
    end

    $display("int-pipe: checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_int_pipe failed");
    $finish;
  end
endmodule
