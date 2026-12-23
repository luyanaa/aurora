// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Bench for sxrv_int_adder: the partitioned integer adder of one lane. The checks pin
// the properties that a plausible implementation gets wrong - elements do not carry
// into each other, a comparison in one element does not see the next, the subtraction
// increment lives in the lowest element only, signed overflow is independent of a carry
// chain - and then require the three structure modes (A0 per-element, A1 guard72,
// A2 wide80) to produce identical results and flags.
//
// `elem_bits_i` is the 3-bit RVV vsew code (same encoding as the package's VSEW_*):
// 000 = 8, 001 = 16, 010 = 32, 011 = 64; other codes behave as 64, because a 3-bit port
// cannot hold the literal widths 8/16/32/64.
//
// The DUT is purely combinational: every drive settles for 1 ns and is sampled without
// a clock.

`timescale 1ns/1ps

module tb_sxrv_int_adder;

  localparam logic [2:0] EW8  = 3'b000;
  localparam logic [2:0] EW16 = 3'b001;
  localparam logic [2:0] EW32 = 3'b010;
  localparam logic [2:0] EW64 = 3'b011;

  int checks = 0;
  int errors = 0;
  int unsigned pairs = 0;

  task automatic chk(input string what, input bit ok);
    checks++;
    if (!ok) begin
      errors++;
      $display("  FAIL %s", what);
    end
  endtask

  // ---------------------------------------------------------------------------
  // DUTs: all three modes share the same stimulus so mode agreement is free to check
  // ---------------------------------------------------------------------------
  logic [63:0] a, b;
  logic [2:0]  ew;
  logic        op, cin;

  logic [63:0] r0, r1, r2;
  logic [7:0]  c0, c1, c2;
  logic [7:0]  bw0, bw1, bw2;
  logic [7:0]  ov0, ov1, ov2;
  logic [7:0]  eq0, eq1, eq2;
  logic [7:0]  ls0, ls1, ls2;
  logic [7:0]  lu0, lu1, lu2;

  sxrv_int_adder #(.MODE(0)) dut_a0 (
      .a_i(a), .b_i(b), .elem_bits_i(ew), .op_i(op), .carry_in_i(cin),
      .result_o(r0), .carry_o(c0), .borrow_o(bw0), .overflow_o(ov0),
      .equal_o(eq0), .less_signed_o(ls0), .less_unsigned_o(lu0)
  );

  sxrv_int_adder #(.MODE(1)) dut_a1 (
      .a_i(a), .b_i(b), .elem_bits_i(ew), .op_i(op), .carry_in_i(cin),
      .result_o(r1), .carry_o(c1), .borrow_o(bw1), .overflow_o(ov1),
      .equal_o(eq1), .less_signed_o(ls1), .less_unsigned_o(lu1)
  );

  sxrv_int_adder #(.MODE(2)) dut_a2 (
      .a_i(a), .b_i(b), .elem_bits_i(ew), .op_i(op), .carry_in_i(cin),
      .result_o(r2), .carry_o(c2), .borrow_o(bw2), .overflow_o(ov2),
      .equal_o(eq2), .less_signed_o(ls2), .less_unsigned_o(lu2)
  );

  // Drive one combinational vector and let it settle.
  task automatic drive(input logic [63:0] av, input logic [63:0] bv,
                       input logic [2:0] ewc, input logic opv, input logic cinv);
    a   = av;
    b   = bv;
    ew  = ewc;
    op  = opv;
    cin = cinv;
    #1;
    pairs++;
  endtask

  // ---------------------------------------------------------------------------
  // Per-element reference model
  //
  // Subtraction is a + ~b + 1 in two's complement; on the lowest element the
  // increment is 1 - carry_in, i.e. carry_in is the borrow-in (a - b - carry_in).
  // ---------------------------------------------------------------------------
  task automatic ref_model(
      input  logic [63:0] ra, input logic [63:0] rb,
      input  logic [2:0]  rw, input logic        rop, input logic rcin,
      output logic [63:0] or_result,
      output logic [7:0]  or_carry, output logic [7:0] or_borrow,
      output logic [7:0]  or_ovf,   output logic [7:0] or_equal,
      output logic [7:0]  or_lsigned, output logic [7:0] or_lunsigned);
    int unsigned width, epg;
    logic [63:0] mask, av, bv, be, rv;
    logic [64:0] s;
    logic        cin_e, am, bm, rm;
    begin
      case (rw)
        3'b000:  begin width = 8;  mask = 64'h0000_0000_0000_00FF; end
        3'b001:  begin width = 16; mask = 64'h0000_0000_0000_FFFF; end
        3'b010:  begin width = 32; mask = 64'h0000_0000_FFFF_FFFF; end
        default: begin width = 64; mask = 64'hFFFF_FFFF_FFFF_FFFF; end
      endcase
      epg = 64 / width;
      or_result = '0;
      or_carry = '0; or_borrow = '0; or_ovf = '0;
      or_equal = '0; or_lsigned = '0; or_lunsigned = '0;
      av = '0; bv = '0; be = '0; rv = '0; s = '0;
      cin_e = 1'b0; am = 1'b0; bm = 1'b0; rm = 1'b0;
      for (int unsigned k = 0; k < epg; k++) begin
        av = (ra >> (k * width)) & mask;
        bv = (rb >> (k * width)) & mask;
        be = rop ? (~bv & mask) : bv;
        cin_e = (k == 0) ? (rop ? ~rcin : rcin) : rop;
        s = {1'b0, av} + {1'b0, be} + {64'b0, cin_e};
        rv = s[63:0] & mask;
        or_result |= rv << (k * width);
        or_carry[k] = s[width];
        or_borrow[k] = rop ? ~or_carry[k] : 1'b0;
        am = av[width - 1];
        bm = bv[width - 1];
        rm = rv[width - 1];
        or_ovf[k] = (rop ? (am != bm) : (am == bm)) && (rm != am);
        or_equal[k] = (av == bv);
        or_lunsigned[k] = (av < bv);
        or_lsigned[k] = (am != bm) ? am : (av < bv);
      end
    end
  endtask

  // Mismatch accumulators for the exhaustive and random sweeps, scored against the
  // reference for all three modes at once.
  int unsigned bad_res, bad_car, bad_bor, bad_ovf, bad_eq, bad_ls, bad_lu;

  task automatic score_ref(
      input logic [63:0] er,
      input logic [7:0]  ec, input logic [7:0] eb, input logic [7:0] eo,
      input logic [7:0]  ee, input logic [7:0] els, input logic [7:0] elu);
    begin
      if ((r0 !== er) || (r1 !== er) || (r2 !== er)) bad_res++;
      if ((c0 !== ec) || (c1 !== ec) || (c2 !== ec)) bad_car++;
      if ((bw0 !== eb) || (bw1 !== eb) || (bw2 !== eb)) bad_bor++;
      if ((ov0 !== eo) || (ov1 !== eo) || (ov2 !== eo)) bad_ovf++;
      if ((eq0 !== ee) || (eq1 !== ee) || (eq2 !== ee)) bad_eq++;
      if ((ls0 !== els) || (ls1 !== els) || (ls2 !== els)) bad_ls++;
      if ((lu0 !== elu) || (lu1 !== elu) || (lu2 !== elu)) bad_lu++;
    end
  endtask

  logic [63:0] rng = 64'hD1B5_4A32_D192_ED03;
  task automatic next_rand(output logic [63:0] v);
    begin
      rng = rng * 64'd6364136223846793005 + 64'd1442695040888963407;
      v = rng;
    end
  endtask

  // ---------------------------------------------------------------------------
  // Run
  // ---------------------------------------------------------------------------
  initial begin
    logic [63:0] ra, rb, er, base_res, ra_save;
    logic [7:0]  ec, eb, eo, ee, els, elu;
    logic [7:0]  base_c, base_bw, base_ov, base_eq, base_ls, base_lu;
    logic [2:0]  ewc;
    logic        rop, rcin;
    int unsigned bad_mode_res, bad_mode_cb, bad_mode_ovf, bad_mode_cmp;

    a = '0; b = '0; ew = EW8; op = 1'b0; cin = 1'b0;

    // -------------------------------------------------------------------------
    // 1. Exhaustive 8-bit add: 256 x 256 pairs, all eight slots and all flags.
    // -------------------------------------------------------------------------
    bad_res = 0; bad_car = 0; bad_bor = 0; bad_ovf = 0;
    bad_eq  = 0; bad_ls  = 0; bad_lu  = 0;
    for (int unsigned ai = 0; ai < 256; ai++) begin
      for (int unsigned bi = 0; bi < 256; bi++) begin
        drive({8{8'(ai)}}, {8{8'(bi)}}, EW8, 1'b0, 1'b0);
        ref_model(a, b, EW8, 1'b0, 1'b0, er, ec, eb, eo, ee, els, elu);
        score_ref(er, ec, eb, eo, ee, els, elu);
      end
    end
    chk("exhaustive 8-bit add: results match reference", bad_res == 0);
    chk("exhaustive 8-bit add: carries match reference",   bad_car == 0);
    chk("exhaustive 8-bit add: borrow flags stay zero",    bad_bor == 0);
    chk("exhaustive 8-bit add: overflows match reference", bad_ovf == 0);
    chk("exhaustive 8-bit add: equal flags match reference", bad_eq == 0);
    chk("exhaustive 8-bit add: signed comparisons match",  bad_ls == 0);
    chk("exhaustive 8-bit add: unsigned comparisons match", bad_lu == 0);

    // -------------------------------------------------------------------------
    // 2. Exhaustive 8-bit subtract: the same sweep with op_i = 1.
    // -------------------------------------------------------------------------
    bad_res = 0; bad_car = 0; bad_bor = 0; bad_ovf = 0;
    bad_eq  = 0; bad_ls  = 0; bad_lu  = 0;
    for (int unsigned ai = 0; ai < 256; ai++) begin
      for (int unsigned bi = 0; bi < 256; bi++) begin
        drive({8{8'(ai)}}, {8{8'(bi)}}, EW8, 1'b1, 1'b0);
        ref_model(a, b, EW8, 1'b1, 1'b0, er, ec, eb, eo, ee, els, elu);
        score_ref(er, ec, eb, eo, ee, els, elu);
      end
    end
    chk("exhaustive 8-bit subtract: results match reference", bad_res == 0);
    chk("exhaustive 8-bit subtract: carries match reference", bad_car == 0);
    chk("exhaustive 8-bit subtract: borrows are inverted carries", bad_bor == 0);
    chk("exhaustive 8-bit subtract: overflows match reference", bad_ovf == 0);
    chk("exhaustive 8-bit subtract: equal flags match reference", bad_eq == 0);
    chk("exhaustive 8-bit subtract: signed comparisons match", bad_ls == 0);
    chk("exhaustive 8-bit subtract: unsigned comparisons match", bad_lu == 0);

    // -------------------------------------------------------------------------
    // 3. Element isolation: a carry in one element touches its own flag only.
    // -------------------------------------------------------------------------
    // 8-bit: low byte wraps, byte 1 does not.
    drive(64'h0000_0000_0000_12FE, 64'h0000_0000_0000_3401, EW8, 1'b0, 1'b0);
    base_res = r1; base_c = c1; base_bw = bw1; base_ov = ov1;
    base_eq = eq1; base_ls = ls1; base_lu = lu1;
    chk("isolation 8-bit: no wrap in the baseline", r1[7:0] == 8'hFF);
    drive(64'h0000_0000_0000_12FF, 64'h0000_0000_0000_3401, EW8, 1'b0, 1'b0);
    chk("isolation 8-bit: 0xFF + 0x01 wraps to 0x00", r1[7:0] == 8'h00);
    chk("isolation 8-bit: carry raised on the wrapping element only",
        c1 == 8'b0000_0001);
    chk("isolation 8-bit: neighbouring element result unchanged",
        (r1 & 64'hFFFF_FFFF_FFFF_FF00) == (base_res & 64'hFFFF_FFFF_FFFF_FF00));
    chk("isolation 8-bit: neighbouring element flags unchanged",
        {c1[1], bw1[1], ov1[1], eq1[1], ls1[1], lu1[1]} ==
        {base_c[1], base_bw[1], base_ov[1], base_eq[1], base_ls[1], base_lu[1]});

    // 16-bit: low half wraps, upper half does not.
    drive(64'h0000_0000_1234_FFFE, 64'h0000_0000_4321_0001, EW16, 1'b0, 1'b0);
    base_res = r1;
    drive(64'h0000_0000_1234_FFFF, 64'h0000_0000_4321_0001, EW16, 1'b0, 1'b0);
    chk("isolation 16-bit: 0xFFFF + 0x0001 wraps to 0x0000",
        r1[15:0] == 16'h0000);
    chk("isolation 16-bit: carry raised on the wrapping element only",
        c1 == 8'b0000_0001);
    chk("isolation 16-bit: upper element result unchanged",
        r1[63:16] == base_res[63:16]);
    chk("isolation 16-bit: upper element flags stay clear",
        (c1[7:1] == 7'b0) && (bw1[7:1] == 7'b0) && (ov1[7:1] == 7'b0));

    // -------------------------------------------------------------------------
    // 4. Carry-in: adds one to the lowest element only.
    // -------------------------------------------------------------------------
    drive(64'h8877_6655_4433_22FF, 64'h0000_0000_0000_0000, EW8, 1'b0, 1'b0);
    base_res = r1;
    drive(64'h8877_6655_4433_22FF, 64'h0000_0000_0000_0000, EW8, 1'b0, 1'b1);
    chk("carry-in: wraps the lowest element and carries out of it",
        (r1[7:0] == 8'h00) && (c1[0] == 1'b1));
    chk("carry-in: higher elements keep their value",
        r1[63:8] == base_res[63:8]);
    chk("carry-in: carry does not reach higher elements",
        c1[7:1] == 7'b0);

    drive(64'h0, 64'h0, EW8, 1'b0, 1'b1);
    chk("carry-in: 0 + 0 + 1 gives 1 in element 0 only", r1 == 64'd1);

    drive(64'h0000_0000_1234_FFFF, 64'h0, EW16, 1'b0, 1'b1);
    chk("carry-in 16-bit: wraps element 0 and leaves element 1",
        (r1[15:0] == 16'h0000) && (c1 == 8'b0000_0001) &&
        (r1[63:16] == 48'h0000_0000_1234));

    // -------------------------------------------------------------------------
    // 5. Signed vs unsigned comparison.
    // -------------------------------------------------------------------------
    drive(64'hFF, 64'h01, EW8, 1'b0, 1'b0);
    chk("compare 8-bit: 0xFF (-1) is not less unsigned than 0x01",
        lu1[0] == 1'b0);
    chk("compare 8-bit: 0xFF (-1) is less signed than 0x01",
        ls1[0] == 1'b1);

    drive(64'h01, 64'hFF, EW8, 1'b0, 1'b0);
    chk("compare 8-bit: 0x01 is less unsigned than 0xFF",
        lu1[0] == 1'b1);
    chk("compare 8-bit: 0x01 is not less signed than 0xFF (-1)",
        ls1[0] == 1'b0);

    drive(64'h80, 64'h7F, EW8, 1'b0, 1'b0);
    chk("compare 8-bit: 0x80 is less signed but not less unsigned than 0x7F",
        (ls1[0] == 1'b1) && (lu1[0] == 1'b0));

    drive(64'h7F, 64'h80, EW8, 1'b0, 1'b0);
    chk("compare 8-bit: 0x7F is less unsigned but not less signed than 0x80",
        (lu1[0] == 1'b1) && (ls1[0] == 1'b0));

    drive(64'h0000_0000_0000_FFFF, 64'h0000_0000_0000_0001, EW16, 1'b0, 1'b0);
    chk("compare 16-bit: 0xFFFF (-1) vs 0x0001 is less signed only",
        (ls1[0] == 1'b1) && (lu1[0] == 1'b0));

    // -------------------------------------------------------------------------
    // 6. Overflow.
    // -------------------------------------------------------------------------
    drive(64'h7F, 64'h01, EW8, 1'b0, 1'b0);
    chk("overflow 8-bit: 0x7F + 0x01 overflows", (r1[7:0] == 8'h80) && (ov1[0] == 1'b1));

    drive(64'h80, 64'h01, EW8, 1'b1, 1'b0);
    chk("overflow 8-bit: 0x80 - 0x01 overflows", (r1[7:0] == 8'h7F) && (ov1[0] == 1'b1));

    drive(64'h7F, 64'hFF, EW8, 1'b0, 1'b0);
    chk("overflow 8-bit: 0x7F + 0xFF does not overflow",
        (r1[7:0] == 8'h7E) && (ov1[0] == 1'b0));

    // -------------------------------------------------------------------------
    // 7. Element-wise equality.
    // -------------------------------------------------------------------------
    drive(64'h0000_0000_4433_2211, 64'h0000_0000_5533_2311, EW8, 1'b0, 1'b0);
    chk("equal 8-bit: equal/unequal pattern across one granule",
        eq1 == 8'b1111_0101);

    drive(64'h4444_3333_2222_1111, 64'h4444_5555_2222_1112, EW16, 1'b0, 1'b0);
    chk("equal 16-bit: two elements equal, two unequal",
        eq1 == 8'b0000_1010);

    // -------------------------------------------------------------------------
    // 8. The three modes agree, random inputs at every supported width.
    // -------------------------------------------------------------------------
    bad_mode_res = 0; bad_mode_cb = 0; bad_mode_ovf = 0; bad_mode_cmp = 0;
    for (int unsigned wi = 0; wi < 4; wi++) begin
      case (wi)
        0: ewc = EW8;
        1: ewc = EW16;
        2: ewc = EW32;
        default: ewc = EW64;
      endcase
      for (int unsigned n = 0; n < 128; n++) begin
        next_rand(ra);
        next_rand(rb);
        rop = ra[0];
        rcin = ra[1];
        drive(ra, rb, ewc, rop, rcin);
        if ((r0 !== r1) || (r1 !== r2)) bad_mode_res++;
        if ((c0 !== c1) || (c1 !== c2) || (bw0 !== bw1) || (bw1 !== bw2))
          bad_mode_cb++;
        if ((ov0 !== ov1) || (ov1 !== ov2)) bad_mode_ovf++;
        if ((eq0 !== eq1) || (eq1 !== eq2) || (ls0 !== ls1) || (ls1 !== ls2) ||
            (lu0 !== lu1) || (lu1 !== lu2))
          bad_mode_cmp++;
      end
    end
    chk("modes agree: results at 8/16/32/64 bits", bad_mode_res == 0);
    chk("modes agree: carry and borrow at 8/16/32/64 bits", bad_mode_cb == 0);
    chk("modes agree: overflow at 8/16/32/64 bits", bad_mode_ovf == 0);
    chk("modes agree: equal and comparisons at 8/16/32/64 bits", bad_mode_cmp == 0);

    // An unrecognised vsew code is treated as 64 bits and never produces X.
    next_rand(ra); next_rand(rb);
    drive(ra, rb, EW64, 1'b1, 1'b0);
    base_res = r1; base_c = c1; base_bw = bw1; base_ov = ov1;
    base_eq = eq1; base_ls = ls1; base_lu = lu1;
    bad_mode_res = 0;
    for (int unsigned code = 4; code < 8; code++) begin
      drive(ra, rb, 3'(code), 1'b1, 1'b0);
      if ((r0 !== base_res) || (r1 !== base_res) || (r2 !== base_res) ||
          (c1 !== base_c) || (bw1 !== base_bw) || (ov1 !== base_ov) ||
          (eq1 !== base_eq) || (ls1 !== base_ls) || (lu1 !== base_lu))
        bad_mode_res++;
    end
    chk("unknown elem_bits: treated as 64 bits, no X", bad_mode_res == 0);

    // -------------------------------------------------------------------------
    // 9. Random cross-check at 16, 32 and 64 bits against the reference.
    // -------------------------------------------------------------------------
    bad_res = 0; bad_car = 0; bad_bor = 0; bad_ovf = 0;
    bad_eq  = 0; bad_ls  = 0; bad_lu  = 0;
    for (int unsigned wi = 0; wi < 3; wi++) begin
      case (wi)
        0: ewc = EW16;
        1: ewc = EW32;
        default: ewc = EW64;
      endcase
      for (int unsigned n = 0; n < 256; n++) begin
        next_rand(ra);
        next_rand(rb);
        rop = ra[0];
        rcin = ra[1];
        drive(ra, rb, ewc, rop, rcin);
        ref_model(a, b, ewc, rop, rcin, er, ec, eb, eo, ee, els, elu);
        score_ref(er, ec, eb, eo, ee, els, elu);
      end
    end
    chk("random 16/32/64-bit: results match reference", bad_res == 0);
    chk("random 16/32/64-bit: carries match reference", bad_car == 0);
    chk("random 16/32/64-bit: borrows match reference", bad_bor == 0);
    chk("random 16/32/64-bit: overflows match reference", bad_ovf == 0);
    chk("random 16/32/64-bit: equal flags match reference", bad_eq == 0);
    chk("random 16/32/64-bit: signed comparisons match", bad_ls == 0);
    chk("random 16/32/64-bit: unsigned comparisons match", bad_lu == 0);

    $display("");
    $display("int-adder: pairs=%0d checks=%0d errors=%0d", pairs, checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_int_adder");
    else $display("FAIL tb_sxrv_int_adder");
    $finish;
  end

  // A bench bug must be a failed run, not a hung build.
  initial begin
    #10_000_000;
    $display("TIMEOUT: the adder or the bench stopped making progress");
    $display("pairs=%0d checks=%0d errors=%0d", pairs, checks, errors);
    $finish;
  end

endmodule
