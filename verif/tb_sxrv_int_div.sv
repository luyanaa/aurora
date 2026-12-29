// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Unit bench for the iterative integer divider / remainder leaf.
// Checks all four widths, signed and unsigned quotient/remainder, division by zero,
// signed overflow, random vectors, latency width dependence, and flush recovery.

`timescale 1ns/1ps
module tb_sxrv_int_div;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;

  logic        start_i, signed_i, rem_i, flush_i;
  logic [63:0] dividend_i, divisor_i;
  logic [2:0]  elem_bits_i;
  logic        ready_o, busy_o, done_o;
  logic [63:0] result_o;

  sxrv_int_div u_dut (
      .clk_i(clk), .rst_ni(rst_n), .flush_i(flush_i),
      .start_i(start_i), .dividend_i(dividend_i), .divisor_i(divisor_i),
      .elem_bits_i(elem_bits_i), .signed_i(signed_i), .rem_i(rem_i),
      .ready_o(ready_o), .busy_o(busy_o), .done_o(done_o), .result_o(result_o)
  );

  int unsigned checks = 0, errors = 0;
  int unsigned lat[0:3];

  function automatic logic [63:0] expected(
      input logic [63:0] av, input logic [63:0] bv,
      input int unsigned ewc, input logic sgn, input logic rem);
    int unsigned width, epg;
    logic [63:0] mask, out, ua, ub, q, r, sign_ext;
    logic [127:0] prod;
    logic [63:0] sa_bits, sb_bits;
    longint signed sa, sb, sq, sr;
    begin
      width = 8 << ewc;
      epg = 64 / width;
      mask = (width == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << width) - 1);
      out = '0;
      for (int unsigned k = 0; k < epg; k++) begin
        ua = (av >> (k * width)) & mask;
        ub = (bv >> (k * width)) & mask;
        if (!sgn) begin
          if (ub == 0) begin
            q = mask;
            r = ua;
          end else begin
            q = ua / ub;
            r = ua % ub;
          end
        end else begin
          if (ub == 0) begin
            q = mask;
            r = ua;
          end else if ((ua == (64'd1 << (width - 1))) && (ub == mask)) begin
            q = ua;
            r = 64'd0;
          end else begin
            // Sign-extend the width-bit slot to a 64-bit signed value.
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
      expected = out;
    end
  endfunction

  task automatic run_case(input logic [63:0] av, input logic [63:0] bv,
                          input int unsigned ewc, input logic sgn, input logic rem,
                          input string tag);
    logic [63:0] exp;
    int unsigned cyc;
    begin
      exp = expected(av, bv, ewc, sgn, rem);
      while (!ready_o) @(negedge clk);
      @(negedge clk);
      start_i = 1'b1;
      dividend_i = av;
      divisor_i = bv;
      elem_bits_i = 3'(ewc);
      signed_i = sgn;
      rem_i = rem;
      @(posedge clk);
      @(negedge clk);
      start_i = 1'b0;
      cyc = 0;
      while (!done_o && cyc < 200) begin
        @(negedge clk);
        cyc++;
      end
      checks++;
      if (!done_o) begin
        errors++;
        if (errors < 12)
          $display("DIV TIMEOUT %s ew=%0d sgn=%b rem=%b a=%h b=%h", tag, ewc, sgn, rem, av, bv);
      end else if (result_o !== exp) begin
        errors++;
        if (errors < 12)
          $display("DIV MISMATCH %s ew=%0d sgn=%b rem=%b a=%h b=%h got=%h want=%h",
                   tag, ewc, sgn, rem, av, bv, result_o, exp);
      end else begin
        if (tag == "directed") lat[ewc] = cyc;
      end
      @(posedge clk);
    end
  endtask

  initial begin
    start_i = 0; signed_i = 0; rem_i = 0; flush_i = 0;
    dividend_i = 0; divisor_i = 0; elem_bits_i = 0;
    repeat (3) @(posedge clk);
    rst_n = 1;

    // Directed corners at every width: zero, one, sign boundaries, -1, min/-1 overflow,
    // division by zero, and all sign combinations.
    for (int ewc = 0; ewc < 4; ewc++) begin
      int unsigned width;
      logic [63:0] mask, minv;
      width = 8 << ewc;
      mask = (width == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << width) - 1);
      minv = 64'd1 << (width - 1);
      for (int sgn = 0; sgn < 2; sgn++) begin
        for (int rem = 0; rem < 2; rem++) begin
          run_case(64'd0, 64'd0, ewc, 1'(sgn), 1'(rem), "directed");
          run_case(mask & 64'd0, 64'd1, ewc, 1'(sgn), 1'(rem), "directed");
          run_case(64'd100 & mask, 64'd7, ewc, 1'(sgn), 1'(rem), "directed");
          run_case(64'd100 & mask, 64'd0, ewc, 1'(sgn), 1'(rem), "directed");
          run_case(mask, 64'd0, ewc, 1'(sgn), 1'(rem), "directed");
          run_case(mask, 64'd1, ewc, 1'(sgn), 1'(rem), "directed");
          run_case(minv, mask, ewc, 1'(sgn), 1'(rem), "directed");
          run_case(minv, 64'd1, ewc, 1'(sgn), 1'(rem), "directed");
          run_case(minv, 64'd3 & mask, ewc, 1'(sgn), 1'(rem), "directed");
          run_case((~64'd100) & mask, 64'd7, ewc, 1'(sgn), 1'(rem), "directed");
          run_case(64'd100 & mask, (~64'd7) & mask, ewc, 1'(sgn), 1'(rem), "directed");
          run_case((~64'd100) & mask, (~64'd7) & mask, ewc, 1'(sgn), 1'(rem), "directed");
          run_case((~64'd1) & mask, 64'd2, ewc, 1'(sgn), 1'(rem), "directed");
          run_case(64'd2 & mask, (~64'd1) & mask, ewc, 1'(sgn), 1'(rem), "directed");
        end
      end
    end

    // Random vectors.
    for (int t = 0; t < 1200; t++) begin
      logic [63:0] ra, rb;
      int unsigned ewc;
      ra = {$urandom, $urandom};
      rb = {$urandom, $urandom};
      if ((t % 7) == 0) rb = 64'd0;
      ewc = t % 4;
      run_case(ra, rb, ewc, 1'(t >> 2), 1'(t >> 3), "random");
    end

    // Latency is EPG*(W+1) for the shared engine: 72/68/66/65 cycles for SEW 8/16/32/64.
    checks++;
    if (!((lat[0] == 72) && (lat[1] == 68) && (lat[2] == 66) && (lat[3] == 65))) begin
      errors++;
      $display("DIV latency mismatch: w8=%0d w16=%0d w32=%0d w64=%0d",
               lat[0], lat[1], lat[2], lat[3]);
    end

    // Flush while a 64-bit divide is in flight cancels it, and a later operation works.
    begin : flush_test
      @(negedge clk);
      start_i = 1'b1;
      dividend_i = 64'h1234_5678_9ABC_DEF0;
      divisor_i = 64'h0000_0000_0000_0011;
      elem_bits_i = 3'd3;
      signed_i = 1'b0; rem_i = 1'b0;
      @(posedge clk);
      @(negedge clk);
      start_i = 1'b0;
      repeat (5) @(posedge clk);
      checks++;
      if (!busy_o) begin
        errors++;
        $display("DIV flush test: expected busy before flush");
      end
      flush_i = 1'b1;
      @(posedge clk);
      @(negedge clk);
      flush_i = 1'b0;
      checks++;
      if (busy_o || done_o || !ready_o) begin
        errors++;
        $display("DIV flush cancellation failed: busy=%b done=%b ready=%b", busy_o, done_o, ready_o);
      end
      run_case(64'd12345, 64'd67, 0, 1'b0, 1'b0, "after-flush");
    end

    $display("int-div: checks=%0d errors=%0d latency=%0d/%0d/%0d/%0d",
             checks, errors, lat[0], lat[1], lat[2], lat[3]);
    if (errors != 0) $fatal(1, "tb_sxrv_int_div failed");
    $finish;
  end
endmodule
