// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
// Unit bench for sxrv_int_narrow at SEW 8/16/32, all four operations, all vxrm modes.
`timescale 1ns/1ps
module tb_sxrv_int_narrow;
  logic [127:0] src;
  logic [63:0]  shiftv;
  logic [2:0]   ew;
  logic [1:0]   op, vxrm;
  logic [63:0]  result;
  logic [7:0]   sat;
  int checks=0, errors=0, vectors=0;

  sxrv_int_narrow dut(.src_i(src), .shift_i(shiftv), .elem_bits_i(ew),
                      .op_i(op), .vxrm_i(vxrm), .result_o(result), .sat_o(sat));

  function automatic logic [7:0] fxinc(input logic g, st, lsb, input logic [1:0] rm);
    case (rm)
      2'b00: fxinc = g;
      2'b01: fxinc = g && (st || lsb);
      2'b10: fxinc = 1'b0;
      default: fxinc = !lsb && (g || st);
    endcase
  endfunction

  task automatic check_one(input int W, input logic [127:0] sv, input logic [63:0] shv,
                           input logic [2:0] cew, input logic [1:0] cop, input logic [1:0] rm);
    logic [63:0] exp_r, got_r;
    logic [7:0] exp_s, got_s;
    int EPG, SW;
    begin
      EPG = 64 / W; SW = 2 * W;
      src = sv; shiftv = shv; ew = cew; op = cop; vxrm = rm;
      #1;
      exp_r = 64'd0; exp_s = 8'd0;
      for (int k = 0; k < EPG; k++) begin
        logic [127:0] v128;
        logic [63:0] r64, sh64, umask;
        logic signed [127:0] s128, sshift;
        logic sat, g, st, lsb, inc;
        int sh;
        v128 = (sv >> (k*SW)) & ((128'd1 << SW) - 1);
        sh64 = (shv >> (k*W)) & ((64'd1 << W) - 1);
        sh = int'(sh64) & (SW - 1);
        g = 1'b0; st = 1'b0; lsb = v128[0];
        if (sh != 0) begin
          g = v128[sh-1];
          lsb = v128[sh];
          if (sh > 1)
            st = |(v128 & ((128'd1 << (sh - 1)) - 1));
        end
        inc = (sh == 0) ? 1'b0 : fxinc(g, st, lsb, rm);
        sat = 1'b0; r64 = 64'd0;
        umask = (W == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << W) - 1);
        if (v128[SW-1])
          s128 = $signed(v128 | ~((128'd1 << SW) - 128'd1));
        else
          s128 = $signed(v128 & ((128'd1 << SW) - 128'd1));
        sshift = (s128 >>> sh) + (inc ? 1 : 0);
        case (cop)
          2'd0: r64 = (v128 >> sh) & umask;
          2'd1: r64 = (s128 >>> sh) & umask;
          2'd2: begin
            logic [127:0] usum;
            usum = (v128 >> sh) + (inc ? 128'd1 : 128'd0);
            if (usum > umask) begin r64 = umask; sat = 1; end
            else r64 = usum & umask;
          end
          default: begin
            longint smax, smin;
            smax = (64'd1 << (W-1)) - 64'd1;
            smin = -(64'd1 << (W-1));
            if (sshift > smax) begin r64 = 64'(smax) & umask; sat = 1; end
            else if (sshift < smin) begin r64 = 64'(smin) & umask; sat = 1; end
            else r64 = sshift & umask;
          end
        endcase
        exp_r |= (r64 << (k*W));
        exp_s[k] = sat;
      end
      got_r = result; got_s = sat;
      checks++;
      vectors++;
      if (got_r !== exp_r || got_s !== exp_s) begin
        errors++;
        if (errors < 12) $display("FAIL W=%0d op=%0d rm=%0d sv=%032h sh=%016h got=%016h/%02h exp=%016h/%02h",
                                  W, cop, rm, sv, shv, got_r, got_s, exp_r, exp_s);
      end
    end
  endtask

  function automatic logic [2:0] widx3(input int w);
    case (w)
      8: widx3 = 3'b000;
      16: widx3 = 3'b001;
      default: widx3 = 3'b010;
    endcase
  endfunction

  initial begin
    logic [127:0] sv;
    logic [63:0] shv;
    for (int wi = 0; wi < 3; wi++) begin
      int W; logic [2:0] cew;
      W = (wi==0) ? 8 : ((wi==1) ? 16 : 32);
      cew = widx3(W);
      for (int opi = 0; opi < 4; opi++) begin
        for (int rm = 0; rm < 4; rm++) begin
          for (int s = 0; s < (2*W); s++) begin
            sv = {16{8'hA5}} ^ (128'd1 << (s % 128));
            shv = {8{8'(s)}};
            check_one(W, sv, shv, cew, opi[1:0], rm[1:0]);
            sv = 128'hFFFF_FFFF_FFFF_FFFF_FFFF_FFFF_FFFF_FFFF;
            check_one(W, sv, shv, cew, opi[1:0], rm[1:0]);
            sv = 128'd0;
            check_one(W, sv, shv, cew, opi[1:0], rm[1:0]);
            sv = 128'h8000_0000_0000_0000_0000_0000_0000_0000;
            check_one(W, sv, shv, cew, opi[1:0], rm[1:0]);
          end
        end
      end
      for (int it = 0; it < 256; it++) begin
        sv = {$urandom, $urandom, $urandom, $urandom};
        shv = {$urandom, $urandom};
        check_one(W, sv, shv, cew, 2'($urandom), 2'($urandom));
      end
    end
    $display("int-narrow: vectors=%0d checks=%0d errors=%0d", vectors, checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_int_narrow");
    else             $display("FAIL tb_sxrv_int_narrow");
    $finish;
  end
endmodule
