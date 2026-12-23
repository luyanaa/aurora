// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Bench for sxrv_int_shift: the partitioned granule shifter. Each check is named after
// the property it pins, and the reference below is written bit-by-bit rather than with
// the module's bit-reversal trick so that a shared bug cannot hide.

`timescale 1ns/1ps

module tb_sxrv_int_shift;

  int checks = 0;
  int errors = 0;

  task automatic chk(input string what, input bit ok);
    checks++;
    if (!ok) begin
      errors++;
      $display("  FAIL %s", what);
    end
  endtask

  // ---------------------------------------------------------------------------
  // DUT
  // ---------------------------------------------------------------------------
  logic [63:0] a, b;
  logic [2:0]  ebits;
  logic [1:0]  op;
  logic [2:0]  rmode;
  logic        round;
  logic [63:0] result;
  logic [7:0]  guard, sticky, lsb;

  sxrv_int_shift dut (
      .a_i           (a),
      .b_i           (b),
      .elem_bits_i   (ebits),
      .op_i          (op),
      .rmode_i       (rmode),
      .round_i       (round),
      .result_o      (result),
      .guard_o       (guard),
      .sticky_o      (sticky),
      .retained_lsb_o(lsb)
  );

  // ---------------------------------------------------------------------------
  // Reference model
  // ---------------------------------------------------------------------------
  function automatic int unsigned w_of(input logic [2:0] eb);
    case (eb)
      3'b000:  return 8;
      3'b001:  return 16;
      3'b010:  return 32;
      default: return 64;
    endcase
  endfunction

  function automatic logic [63:0] mask_of(input int unsigned w);
    if (w == 64) return 64'hFFFF_FFFF_FFFF_FFFF;
    else         return (64'd1 << w) - 64'd1;
  endfunction

  function automatic logic [63:0] get_elem(input logic [63:0] v,
                                          input int unsigned w,
                                          input int unsigned k);
    logic [63:0] m;
    int unsigned sh;
    begin
      sh = k * w;
      m  = mask_of(w);
      return (v >> sh) & m;
    end
  endfunction

  // Bit-by-bit reference. `s` is masked to log2(w) bits, i.e. w-1 for a power-of-two w.
  task automatic ref_elem(input logic [63:0] e,
                          input logic [63:0] eb,
                          input int unsigned w,
                          input logic [1:0]  o,
                          input logic [2:0]  rm,
                          input logic        rnd,
                          output logic [63:0] res,
                          output logic        g,
                          output logic        st,
                          output logic        lsb_o);
    logic [63:0] m;
    int unsigned s;
    bit inc;
    begin
      m   = mask_of(w);
      s   = int'(eb) & (w - 1);
      res = '0;
      g   = 1'b0;
      st  = 1'b0;

      if (o == 2'd2) begin
        if (s != 0) begin
          res = (e << s) & m;
          g   = e[w - s];
          for (int unsigned i = w - s + 1; i < w; i++) st = st | e[i];
        end else begin
          res = e & m;
        end
      end else begin
        if (s != 0) begin
          g = e[s - 1];
          for (int unsigned i = 0; i + 1 < s; i++) st = st | e[i];
          for (int unsigned i = 0; i < w; i++) begin
            if (i + s < w) res[i] = e[i + s];
            else           res[i] = (o == 2'd1) ? e[w - 1] : 1'b0;
          end
        end else begin
          res = e & m;
        end
      end

      lsb_o = res[0];

      inc = 1'b0;
      if (rnd) begin
        case (rm)
          3'd0:    inc = g && (st || res[0]);
          3'd1:    inc = 1'b0;
          3'd2:    inc = (g || st) && res[w - 1];
          3'd3:    inc = (g || st) && !res[w - 1];
          default: inc = g;
        endcase
      end
      if (inc) res = (res + 64'd1) & m;
      if (!rnd) st = 1'b0;
    end
  endtask

  task automatic run(input logic [63:0] aa,
                     input logic [63:0] bb,
                     input logic [2:0]  ee,
                     input logic [1:0]  oo,
                     input logic [2:0]  rr,
                     input logic        rnd);
    begin
      a     = aa;
      b     = bb;
      ebits = ee;
      op    = oo;
      rmode = rr;
      round = rnd;
      #1;
    end
  endtask

  // Drive one case, compare result and flags against the reference.
  task automatic verify(input string name,
                        input logic [63:0] aa,
                        input logic [63:0] bb,
                        input logic [2:0]  ee,
                        input logic [1:0]  oo,
                        input logic [2:0]  rr,
                        input logic        rnd);
    logic [63:0] exp_e, got_e;
    logic        exp_g, exp_st, exp_lsb;
    int unsigned w, epg;
    bit ok_res, ok_flags, ok_unused;
    begin
      run(aa, bb, ee, oo, rr, rnd);
      w      = w_of(ee);
      epg    = 64 / w;
      ok_res = 1'b1;
      ok_flags = 1'b1;
      ok_unused = 1'b1;
      for (int unsigned k = 0; k < epg; k++) begin
        ref_elem(get_elem(aa, w, k), get_elem(bb, w, k), w, oo, rr, rnd,
                 exp_e, exp_g, exp_st, exp_lsb);
        got_e = get_elem(result, w, k);
        if (got_e !== exp_e) ok_res = 1'b0;
        if ((guard[k] !== exp_g) || (sticky[k] !== exp_st) || (lsb[k] !== exp_lsb))
          ok_flags = 1'b0;
      end
      for (int unsigned k = epg; k < 8; k++) begin
        if ((guard[k] !== 1'b0) || (sticky[k] !== 1'b0) || (lsb[k] !== 1'b0))
          ok_unused = 1'b0;
      end
      chk({name, " result"}, ok_res);
      chk({name, " flags"}, ok_flags);
      chk({name, " unused flag bits zero"}, ok_unused);
    end
  endtask

  initial begin
    // ------------------------------------------------------------- 1. logical right
    verify("logical right 8",  64'h0000_0000_0081_427F, 64'h0203_0405_0607_0800,
           3'b000, 2'd0, 3'd1, 1'b0);
    verify("logical right 16", 64'h0000_0000_0000_8001, 64'h0000_0000_0000_0104,
           3'b001, 2'd0, 3'd1, 1'b0);
    verify("logical right 32", 64'h0000_0000_8000_0001, 64'h0000_0000_0305_0709,
           3'b010, 2'd0, 3'd1, 1'b0);
    verify("logical right 64", 64'h8000_0000_0000_0001, 64'h0000_0000_0000_0007,
           3'b011, 2'd0, 3'd1, 1'b0);

    // ------------------------------------------------------------- 2. arithmetic right
    verify("arithmetic right 8 neg",  64'h0000_0000_0000_80F0, 64'h0000_0000_0000_0401,
           3'b000, 2'd1, 3'd1, 1'b0);
    verify("arithmetic right 8 pos",  64'h0000_0000_0000_40F0, 64'h0000_0000_0000_0401,
           3'b000, 2'd1, 3'd1, 1'b0);
    verify("arithmetic right 16 neg", 64'h0000_0000_0000_8010, 64'h0000_0000_0000_0302,
           3'b001, 2'd1, 3'd1, 1'b0);
    verify("arithmetic right 16 pos", 64'h0000_0000_0000_4010, 64'h0000_0000_0000_0302,
           3'b001, 2'd1, 3'd1, 1'b0);
    verify("arithmetic right 32 neg", 64'h0000_0000_8000_0010, 64'h0000_0000_0502_0300,
           3'b010, 2'd1, 3'd1, 1'b0);
    verify("arithmetic right 32 pos", 64'h0000_0000_4000_0010, 64'h0000_0000_0502_0300,
           3'b010, 2'd1, 3'd1, 1'b0);
    verify("arithmetic right 64 neg", 64'h8000_0000_0000_0010, 64'h0000_0000_0000_0005,
           3'b011, 2'd1, 3'd1, 1'b0);
    verify("arithmetic right 64 pos", 64'h4000_0000_0000_0010, 64'h0000_0000_0000_0005,
           3'b011, 2'd1, 3'd1, 1'b0);

    // ------------------------------------------------------------- 3. left shift
    verify("left shift 8",  64'h0000_0000_0000_81C3, 64'h0000_0000_0000_0302,
           3'b000, 2'd2, 3'd1, 1'b0);
    verify("left shift 16", 64'h0000_0000_0000_81C3, 64'h0000_0000_0000_0302,
           3'b001, 2'd2, 3'd1, 1'b0);
    verify("left shift 32", 64'h0000_0000_81C2_0001, 64'h0000_0000_0302_0105,
           3'b010, 2'd2, 3'd1, 1'b0);
    verify("left shift 64", 64'h81C2_0001_0000_0001, 64'h0000_0000_0000_0005,
           3'b011, 2'd2, 3'd1, 1'b0);

    // ------------------------------------------------------------- 4. element isolation
    // Byte 0 is shifted right by 4; its neighbour's distinctive pattern and shift amount
    // are zero, so the neighbour must be untouched.
    run(64'h0000_0000_0000_A5F0, 64'h0000_0000_0000_0004, 3'b000, 2'd0, 3'd1, 1'b0);
    chk("element isolation 8: shifted byte", result[7:0] == 8'h0F);
    chk("element isolation 8: neighbour unchanged", result[15:8] == 8'hA5);
    // Same at 16 bits: low half right by 4, high half holds 0xDEAD with amount 0.
    run(64'h0000_0000_DEAD_8001, 64'h0000_0000_0000_0004, 3'b001, 2'd0, 3'd1, 1'b0);
    chk("element isolation 16: shifted half", result[15:0] == 16'h0800);
    chk("element isolation 16: neighbour unchanged", result[31:16] == 16'hDEAD);

    // ------------------------------------------------------------- 5. shift amount is per element
    // Two 16-bit elements with the same value but different amounts (4 and 8).
    run(64'h0000_0000_1234_1234, 64'h0000_0000_0008_0004, 3'b001, 2'd0, 3'd1, 1'b0);
    chk("shift amount per element: low element uses its amount",
        result[15:0] == 16'h0123);
    chk("shift amount per element: high element uses its amount",
        result[31:16] == 16'h0012);

    // ------------------------------------------------------------- 6. shift amount masking
    run(64'h0000_0000_0000_0042, 64'h0000_0000_0000_0009, 3'b000, 2'd0, 3'd1, 1'b0);
    chk("masked amount: 8 bits, amount 9 shifts by 1", result[7:0] == 8'h21);
    run(64'hDEAD_BEEF_CAFE_BABE, 64'h0000_0000_0000_0040, 3'b011, 2'd0, 3'd1, 1'b0);
    chk("masked amount: 64 bits, amount 64 shifts by 0",
        result == 64'hDEAD_BEEF_CAFE_BABE);
    run(64'h0000_0000_0100_00F0, 64'h0000_0000_0021_0011, 3'b001, 2'd0, 3'd1, 1'b0);
    chk("masked amount: 16 bits, amount 17 low shifts by 1",
        result[15:0] == 16'h0078);
    chk("masked amount: 16 bits, amount 33 high shifts by 1",
        result[31:16] == 16'h0080);

    // ------------------------------------------------------------- 7. round to nearest even
    // Right shift by 4 at 16 bits, discarded part exactly half (0x8):
    //   element 0: 0x0028 = 2.5, truncated LSB 0 -> stays 2 (even)
    //   element 1: 0x0038 = 3.5, truncated LSB 1 -> rounds up to 4 (even)
    run(64'h0000_0000_0038_0028, 64'h0000_0000_0004_0004, 3'b001, 2'd0, 3'd0, 1'b1);
    chk("RNE: tie at even stays", result[15:0] == 16'h0002);
    chk("RNE: tie at odd rounds to even", result[31:16] == 16'h0004);
    // A part above half (guard=1, sticky=1) always rounds up, even for an even result.
    run(64'h0000_0000_003A_002A, 64'h0000_0000_0004_0004, 3'b001, 2'd0, 3'd0, 1'b1);
    chk("RNE: above half at even rounds up", result[15:0] == 16'h0003);
    chk("RNE: above half at odd rounds up", result[31:16] == 16'h0004);

    // ------------------------------------------------------------- 8. the other modes
    // RTZ never increments, even when the discarded part is above half.
    run(64'h0000_0000_0000_003F, 64'h0000_0000_0000_0004, 3'b001, 2'd0, 3'd1, 1'b1);
    chk("RTZ never increments", result[15:0] == 16'h0003);
    // RDN on a negative value (arithmetic shift keeps the result's sign bit set).
    run(64'h0000_0000_0000_FE04, 64'h0000_0000_0000_0004, 3'b001, 2'd1, 3'd2, 1'b1);
    chk("RDN rounds negative value", result[15:0] == 16'hFFE1);
    // RUP on a positive value.
    run(64'h0000_0000_0000_0204, 64'h0000_0000_0000_0004, 3'b001, 2'd1, 3'd3, 1'b1);
    chk("RUP rounds positive value", result[15:0] == 16'h0021);
    // RMM rounds a tie away from zero; below half it does not.
    run(64'h0000_0000_0000_0028, 64'h0000_0000_0000_0004, 3'b001, 2'd0, 3'd4, 1'b1);
    chk("RMM rounds tie away from zero", result[15:0] == 16'h0003);
    run(64'h0000_0000_0000_0024, 64'h0000_0000_0000_0004, 3'b001, 2'd0, 3'd4, 1'b1);
    chk("RMM leaves below-half alone", result[15:0] == 16'h0002);

    // ------------------------------------------------------------- 9. guard/sticky/lsb flags
    // Right shift by 3 at 16 bits, logical, RTZ (unrounded so the truncated result shows):
    //   element 0 = 0x1237: result 0x0246, discarded 0b111 -> guard(bit2)=1,
    //     sticky(bits[1:0])=1, retained LSB=0.
    //   element 1 = 0xFFF8: result 0x1FFF, discarded 0b000 -> guard=0, sticky=0,
    //     retained LSB=1.
    run(64'h0000_0000_FFF8_1237, 64'h0000_0000_0003_0003, 3'b001, 2'd0, 3'd1, 1'b1);
    chk("flags right shift: result", result[31:0] == 32'h1FFF_0246);
    chk("flags right shift: guard", guard == 8'h01);
    chk("flags right shift: sticky", sticky == 8'h01);
    chk("flags right shift: retained lsb", lsb == 8'h02);

    // Left shift by 3 at 16 bits, RTZ:
    //   element 0 = 0xB123 (1011_0001_0010_0011): result 0x8918; discarded high bits
    //     [15:13] = 101, reversed-domain guard(bit13)=1, sticky(bits[15:14])=1, LSB=0.
    //   element 1 = 0x1ABC: result 0xD5E0; discarded high bits [15:13] = 000 -> guard=0,
    //     sticky=0, LSB=0.
    run(64'h0000_0000_1ABC_B123, 64'h0000_0000_0003_0003, 3'b001, 2'd2, 3'd1, 1'b1);
    chk("flags left shift: result", result[31:0] == 32'hD5E0_8918);
    chk("flags left shift: guard", guard == 8'h01);
    chk("flags left shift: sticky", sticky == 8'h01);
    chk("flags left shift: retained lsb", lsb == 8'h00);
    // Without rounding the contract reports sticky as 0; guard and retained LSB stay.
    run(64'h0000_0000_FFF8_1237, 64'h0000_0000_0003_0003, 3'b001, 2'd0, 3'd1, 1'b0);
    chk("flags unrounded: sticky is zero", sticky == 8'h00);
    chk("flags unrounded: guard", guard == 8'h01);
    chk("flags unrounded: retained lsb", lsb == 8'h02);

    // ------------------------------------------------------------- 10. random cross-check
    for (int unsigned t = 0; t < 60; t++) begin
      logic [63:0] ra, rb;
      logic [2:0]  re;
      logic [1:0]  ro;
      logic [2:0]  rr;
      logic        rnd;
      ra  = {$urandom(), $urandom()};
      rb  = {$urandom(), $urandom()};
      re  = 3'($urandom_range(0, 3));
      ro  = 2'($urandom_range(0, 2));
      rr  = 3'($urandom_range(0, 4));
      rnd = 1'($urandom_range(0, 1));
      verify($sformatf("random[%0d] e=%0d op=%0d rm=%0d r=%0d", t, re, ro, rr, rnd),
             ra, rb, re, ro, rr, rnd);
    end

    $display("");
    $display("int-shift: checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_int_shift");
    else             $display("FAIL tb_sxrv_int_shift");
    $finish;
  end

  // A bench bug must be a failed run, not a hung build.
  initial begin
    #200000;
    $display("TIMEOUT: the shifter or the bench stopped making progress");
    $display("int-shift: checks=%0d errors=%0d", checks, errors);
    $finish;
  end

endmodule
