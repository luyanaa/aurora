// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Bench for sxrv_int_mul: the partitioned integer multiplier leaf.  Checks the low and high
// halves of every element product at all four widths, for every signed/unsigned operand
// combination, including mixed signed(vs2) * unsigned(vs1) for vmulhsu.

`timescale 1ns/1ps

module tb_sxrv_int_mul;

  localparam logic [2:0] EW8  = 3'b000;
  localparam logic [2:0] EW16 = 3'b001;
  localparam logic [2:0] EW32 = 3'b010;
  localparam logic [2:0] EW64 = 3'b011;

  int checks = 0;
  int errors = 0;

  task automatic chk(input string what, input bit ok);
    checks++;
    if (!ok) begin
      errors++;
      $display("  FAIL %s", what);
    end
  endtask

  logic [63:0] a, b, low, high;
  logic [2:0]  ew;
  logic        sa, sb;

  sxrv_int_mul dut (
      .a_i        (a),
      .b_i        (b),
      .elem_bits_i(ew),
      .signed_a_i (sa),
      .signed_b_i (sb),
      .low_o      (low),
      .high_o     (high)
  );

  task automatic drive(input logic [63:0] av, input logic [63:0] bv,
                       input logic [2:0] code, input logic sga, input logic sgb);
    a = av; b = bv; ew = code; sa = sga; sb = sgb;
    #1;
  endtask

  // Reference: one element at a time, 128-bit signed product, packed back by element.
  task automatic ref_mul(input logic [63:0] av, input logic [63:0] bv,
                         input int unsigned w, input logic sga, input logic sgb,
                         output logic [63:0] exp_low, output logic [63:0] exp_high);
    logic [63:0] mask, ae, be, ce;
    logic [127:0] pa, pb, pc;
    logic signed [127:0] p;
    int unsigned n, k;
    begin
      n = 64 / w;
      mask = (w == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << w) - 64'd1);
      exp_low = '0; exp_high = '0;
      for (k = 0; k < n; k++) begin
        ae = (av >> (k*w)) & mask;
        be = (bv >> (k*w)) & mask;
        if (sga && ae[w-1]) pa = {{64{1'b1}}, (ae | ~mask)};
        else                pa = {{64{1'b0}}, (ae & mask)};
        if (sgb && be[w-1]) pb = {{64{1'b1}}, (be | ~mask)};
        else                pb = {{64{1'b0}}, (be & mask)};
        p  = $signed(pa) * $signed(pb);
        pc = p;
        ce = pc[63:0] & mask;
        exp_low  = exp_low  | (ce << (k*w));
        ce = (pc >> w) & mask;
        exp_high = exp_high | (ce << (k*w));
      end
    end
  endtask

  initial begin
    logic [63:0] el, eh;
    logic [63:0] av, bv;
    int unsigned wi, w, k;
    logic [2:0] code;
    for (wi = 0; wi < 4; wi++) begin
      case (wi)
        0: begin w = 8;  code = EW8;  end
        1: begin w = 16; code = EW16; end
        2: begin w = 32; code = EW32; end
        default: begin w = 64; code = EW64; end
      endcase

      // Directed edges: extremes reveal sign/mixed-sign mistakes.
      drive({8{8'h80}}, {8{8'hFF}}, code, 1'b1, 1'b1);
      ref_mul({8{8'h80}}, {8{8'hFF}}, w, 1'b1, 1'b1, el, eh);
      chk($sformatf("mul %0d-bit signed-sign dir low", w),
          (low & ((w==64)?'1:((64'd1<<w)-1))) == (el & ((w==64)?'1:((64'd1<<w)-1))));
      chk($sformatf("mul %0d-bit signed-sign dir high", w),
          (high & ((w==64)?'1:((64'd1<<w)-1))) == (eh & ((w==64)?'1:((64'd1<<w)-1))));

      drive({8{8'h80}}, {8{8'hFF}}, code, 1'b1, 1'b0);
      ref_mul({8{8'h80}}, {8{8'hFF}}, w, 1'b1, 1'b0, el, eh);
      chk($sformatf("mul %0d-bit signed-unsigned mixed high", w),
          (high & ((w==64)?'1:((64'd1<<w)-1))) == (eh & ((w==64)?'1:((64'd1<<w)-1))));
      chk($sformatf("mul %0d-bit signed-unsigned mixed low", w),
          (low & ((w==64)?'1:((64'd1<<w)-1))) == (el & ((w==64)?'1:((64'd1<<w)-1))));

      // Random cross-check over all signedness combinations.
      for (int unsigned t = 0; t < 24; t++) begin
        av = {$urandom, $urandom};
        bv = {$urandom, $urandom};
        for (int unsigned sm = 0; sm < 4; sm++) begin
          drive(av, bv, code, sm[0], sm[1]);
          ref_mul(av, bv, w, sm[0], sm[1], el, eh);
          chk($sformatf("mul %0d-bit random[%0d] sgn=%b%b low", w, t, sm[0], sm[1]), low === el);
          chk($sformatf("mul %0d-bit random[%0d] sgn=%b%b high", w, t, sm[0], sm[1]), high === eh);
        end
      end
    end

    $display("");
    $display("int-mul: checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_int_mul");
    else             $display("FAIL tb_sxrv_int_mul");
    $finish;
  end

endmodule
