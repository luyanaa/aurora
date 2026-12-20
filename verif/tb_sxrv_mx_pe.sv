// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The fused dot product, checked against exact integer arithmetic.
//
// What is being checked, and why it can be checked at all. The FEDP keeps every product exact,
// aligns the terms to the largest exponent with MX_ALIGN fraction bits below it, sums them
// exactly and rounds once. That makes it *provably* equal to a single round-to-nearest of the
// exact real sum whenever no term loses bits in the alignment - and the test knows exactly when
// that is, because it chooses the exponents.
//
// Three groups:
//
//   * `exact` - every term is within `span` exponents of the largest, with `span` below the
//     point where the shift starts dropping set bits (6 for the 11-bit significands, 12 for
//     bfloat16's 8, 20 for E4M3's 4). The reference sums the *exact* value in 64-bit integers
//     scaled to the smallest exponent in the vector - no window, no truncation, unlimited
//     precision - and rounds once, which is what a 57-bit accumulator would have produced.
//     The comparison is bit for bit, so any mistake in the window, the signs, the
//     normalisation or the rounding shows up.
//   * `cancel` - the leading term and C cancel *exactly*, leaving one term placed `d`
//     exponents below the cancelled maximum. This is the only way to see the window's floor:
//     with a leading term of 1.0 anything below 2^-24 vanishes in the output rounding anyway,
//     while a cancelled sum hands the small term the whole output range. `1.5 * 2^-d` has two
//     significant bits, at -d and -d-1, so the expected result is exact while both are inside
//     the window, loses one when only the first survives, and is +0 below it.
//   * the directed cases at the end, which a random test finds with probability zero: the
//     saturation at the top of binary32 in both signs, a flushed denormal, and the integer
//     path's exactness.
//
// The reference is integer-only on purpose. This simulator's `real` support loses a value that
// is assigned twice inside a function - a reference that silently returns zero is worse than no
// reference - and an integer reference is stronger evidence anyway: it is exact, it does not
// depend on the simulator's floating-point rounding mode, and its precision is measured in bits
// that can be printed.
//
// Reproducibility: the generator is an xorshift with a fixed seed, printed in the summary, so a
// failure in someone else's run is a failure in yours.

`timescale 1ns/1ps

module tb_sxrv_mx_pe;

  import sxrv_mx_pkg::*;

  localparam int unsigned KW  = 2;
  localparam int unsigned EPW = 4;
  localparam int unsigned MAXT = KW * EPW + 1;

  sxrv_mx_pkg::mx_fmt_e fmt;
  logic [KW-1:0][31:0]  a_words;
  logic [KW-1:0][31:0]  b_words;
  logic [31:0]          c_word;
  logic [31:0]          d_word;

  sxrv_mx_pe #(
      .KW (KW),
      .EPW(EPW)
  ) i_dut (
      .fmt_i(fmt),
      .a_i  (a_words),
      .b_i  (b_words),
      .c_i  (c_word),
      .d_o  (d_word)
  );

  int unsigned checks;
  int unsigned errors;

  task automatic check_bits(input string what, input logic [31:0] got, input logic [31:0] want);
    checks = checks + 1;
    if (got === want) begin
      $display("PASS %s", what);
    end else begin
      errors = errors + 1;
      $display("FAIL %s: got %08h want %08h", what, got, want);
    end
  endtask

  task automatic check_int(input string what, input int got, input int want);
    checks = checks + 1;
    if (got === want) begin
      $display("PASS %s", what);
    end else begin
      errors = errors + 1;
      $display("FAIL %s: got %0d want %0d", what, got, want);
    end
  endtask

  // ------------------------------------------------------------------ unpacking
  // One element as (sign, exponent of the leading bit, integer significand left-aligned to
  // MX_SIG_W). A zero or flushed denormal comes back with m = 0. This mirrors the package's
  // `mx_unpack` in what it *means*, and shares no code with it: the point of the reference is
  // to disagree when the RTL is wrong.
  task automatic unpack(input mx_fmt_e f, input logic [31:0] w, input int unsigned i,
                        output bit sign, output int e, output int unsigned m);
    logic [7:0] e8;
    logic [4:0] e5;
    int unsigned sig;
    int unsigned lsh;
    sign = 1'b0;
    e    = 0;
    m    = 0;
    if (i >= mx_epw(f)) return;
    lsh = MX_SIG_W - mx_sig_bits(f);
    case (f)
      MXF_TF32: begin
        e8   = w[30:23];
        sign = w[31];
        sig  = 32'({1'b1, w[22:13]});
        e    = int'($signed({1'b0, e8})) - 127;
      end
      MXF_BF16: begin
        e8   = w[i*16 + 14 -: 8];
        sign = w[i*16 + 15];
        sig  = 32'({1'b1, w[i*16 + 6 -: 7]});
        e    = int'($signed({1'b0, e8})) - 127;
      end
      MXF_FP16: begin
        e5   = w[i*16 + 14 -: 5];
        sign = w[i*16 + 15];
        sig  = 32'({1'b1, w[i*16 + 9 -: 10]});
        e    = int'({6'b0, e5}) - 15;
        if (e5 == 5'd0) return;              // denormal: flushed
      end
      MXF_FP8: begin
        e5   = {1'b0, w[i*8 + 6 -: 4]};
        sign = w[i*8 + 7];
        sig  = 32'({1'b1, w[i*8 + 2 -: 3]});
        e    = int'({6'b0, e5}) - 7;
        if (e5 == 5'd0) return;
      end
      default: return;
    endcase
    if ((f == MXF_TF32 || f == MXF_BF16) && e8 == 8'h00) return;
    m = sig << lsh;
  endtask

  // ------------------------------------------------------------------ exact reference
  // The sum of the terms as an exact integer, with `ref_exp` the binary exponent of its least
  // significant bit, so that the value is ref_acc * 2^ref_exp. No window and no truncation:
  // the terms are aligned to the *smallest* exponent in the vector instead of the largest, so
  // every bit of every product survives. The span is bounded by the generator, and the bound is
  // checked rather than assumed.
  logic signed [63:0] ref_acc;
  int                 ref_exp;
  int unsigned        ref_span;   // the exponent range the vector actually needed

  task automatic ref_sum_of(input mx_fmt_e f, input logic [KW-1:0][31:0] a,
                            input logic [KW-1:0][31:0] b, input logic [31:0] c);
    logic               s_t [MAXT];
    int                 e_t [MAXT];
    logic signed [63:0] p_t [MAXT];
    int unsigned        n_t;
    int                 emin;
    bit                 sg;
    int                 e;
    int unsigned        m;
    logic signed [63:0] acc;
    n_t  = 0;
    emin = 0;
    // C enters as one more term, with its 23 fraction bits.
    if (c[30:23] != 8'h00) begin
      s_t[0] = c[31];
      e_t[0] = int'($signed({1'b0, c[30:23]})) - 127 - 23;
      p_t[0] = 64'({1'b1, c[22:0]});
      n_t    = 1;
      emin   = e_t[0];
    end
    for (int unsigned w = 0; w < KW; w++) begin
      for (int unsigned j = 0; j < mx_epw(f); j++) begin
        bit          sa, sb;
        int          ea, eb;
        int unsigned ma, mb;
        unpack(f, a[w], j, sa, ea, ma);
        unpack(f, b[w], j, sb, eb, mb);
        if (ma != 0 && mb != 0) begin
          s_t[n_t] = sa ^ sb;
          e_t[n_t] = ea + eb - 2 * (MX_SIG_W - 1);
          p_t[n_t] = 64'(ma) * 64'(mb);
          if (n_t == 0 || e_t[n_t] < emin) emin = e_t[n_t];
          n_t = n_t + 1;
        end
      end
    end
    ref_span = 0;
    acc      = 0;
    for (int unsigned t = 0; t < n_t; t++) begin
      automatic int shift;
      shift = e_t[t] - emin;
      if (shift > 40) begin
        // Outside what a 64-bit exact reference can hold; the generator keeps spans small, so
        // this is a failure of the test rather than of the RTL.
        errors = errors + 1;
        $display("FAIL reference span %0d exceeds 40 bits", shift);
      end
      if (shift > ref_span) ref_span = unsigned'(shift);
      acc = s_t[t] ? acc - (p_t[t] <<< shift) : acc + (p_t[t] <<< shift);
    end
    ref_acc = acc;
    ref_exp = emin;
  endtask

  // Round an exact integer-scaled value to binary32, nearest even. `v` is the value,
  // `v_exp` the exponent of its least significant bit.
  function automatic logic [31:0] int_to_f32(input logic signed [63:0] v, input int v_exp);
    logic        sgn;
    logic [63:0] a;
    int          lead;
    int          ee;
    logic [23:0] sig;
    logic        guard;
    logic        sticky;
    if (v == 0) return 32'h0;
    sgn = v[63];
    a   = sgn ? 64'(-v) : 64'(v);
    lead = 0;
    for (int unsigned k = 0; k < 64; k++)
      if (a[k]) lead = int'(k);
    ee = v_exp + lead;
    if (ee > 127) return sgn ? 32'hFF7F_FFFF : 32'h7F7F_FFFF;
    if (ee < -126) return 32'h0;                    // FTZ, as the DUT does
    if (lead >= 23) begin
      sig    = 24'(a >> (lead - 23));
      guard  = (lead >= 24) ? a[lead-24] : 1'b0;
      sticky = (lead >= 25) ? |(a & ((64'(1) <<< (lead - 24)) - 64'(1))) : 1'b0;
      if (guard && (sticky || sig[0])) begin
        sig = sig + 24'd1;
        if (sig == 24'h0) begin
          sig = 24'h80_0000;
          ee  = ee + 1;
          if (ee > 127) return sgn ? 32'hFF7F_FFFF : 32'h7F7F_FFFF;
        end
      end
    end else begin
      sig = 24'(a <<< (23 - lead));
    end
    return {sgn, 8'(ee + 127), sig[22:0]};
  endfunction

  // The value `1.5 * 2^d_exp` as a scaled integer pair, for the cancellation group's expected
  // results, so that those go through the same converter as everything else.
  function automatic logic [31:0] f32_of_1p5(input int d_exp);
    return int_to_f32(64'sd3, d_exp - 1);
  endfunction

  function automatic logic [31:0] f32_of_pow2(input int d_exp);
    return int_to_f32(64'sd1, d_exp);
  endfunction

  // ------------------------------------------------------------------ generators
  int unsigned seed = 32'h1234_5678;

  function automatic int unsigned rnd(input int unsigned n);
    seed = seed ^ (seed << 13);
    seed = seed ^ (seed >> 17);
    seed = seed ^ (seed << 5);
    return seed % n;
  endfunction

  function automatic logic [31:0] make_word(input mx_fmt_e f, input int unsigned i,
                                            input int unsigned efield, input int unsigned mant,
                                            input logic sign);
    logic [31:0] w;
    w = 32'h0;
    case (f)
      MXF_TF32: w = {sign, 8'(efield), 10'(mant), 13'h0};
      MXF_BF16: w[i*16 +: 16] = {sign, 8'(efield), 7'(mant)};
      MXF_FP16: w[i*16 +: 16] = {sign, 5'(efield), 10'(mant)};
      MXF_FP8:  w[i*8 +: 8]   = {sign, 4'(efield), 3'(mant)};
      default:  w = 32'h0;
    endcase
    return w;
  endfunction

  function automatic int unsigned bias_of(input mx_fmt_e f);
    case (f)
      MXF_TF32, MXF_BF16: bias_of = 127;
      MXF_FP16:           bias_of = 15;
      MXF_FP8:            bias_of = 7;
      default:            bias_of = 0;
    endcase
  endfunction

  function automatic int unsigned mant_bits_of(input mx_fmt_e f);
    case (f)
      MXF_TF32, MXF_FP16: mant_bits_of = 10;
      MXF_BF16:           mant_bits_of = 7;
      MXF_FP8:            mant_bits_of = 3;
      default:            mant_bits_of = 0;
    endcase
  endfunction

  // ------------------------------------------------------------------ groups
  // Group "exact": every term within `span` exponents of the largest, below the point where
  // the shift drops set bits. Exponents sit around the format's bias, so no field underflows
  // and no product leaves binary32's range.
  task automatic exact_vectors(input mx_fmt_e f, input int unsigned span, input int unsigned n,
                               input string tag);
    int unsigned efield;
    int unsigned mant;
    logic        sign;
    logic [KW-1:0][31:0] a;
    logic [KW-1:0][31:0] b;
    logic [31:0] c;
    logic [31:0] want;
    fmt = f;
    for (int unsigned v = 0; v < n; v++) begin
      a = '0;
      b = '0;
      for (int unsigned w = 0; w < KW; w++) begin
        for (int unsigned j = 0; j < mx_epw(f); j++) begin
          sign   = logic'(rnd(2));
          efield = bias_of(f) + 2 - rnd(span + 1);
          mant   = rnd(1 << mant_bits_of(f));
          a[w]   = a[w] | make_word(f, j, efield, mant, sign);
          sign   = logic'(rnd(2));
          efield = bias_of(f) + 2 - rnd(span + 1);
          mant   = rnd(1 << mant_bits_of(f));
          b[w]   = b[w] | make_word(f, j, efield, mant, sign);
        end
      end
      // C, when it is exercised, sits within 3 exponents of the products: its own 23 fraction
      // bits then stay above the window's floor, so the reference stays exact.
      if (tag == "c") begin
        sign   = logic'(rnd(2));
        efield = 127 + 2 - rnd(4);   // C is binary32, so its field is binary32
        mant   = rnd(1 << 23);
        c      = {sign, 8'(efield), 23'(mant)};
      end else begin
        c = 32'h0;
      end
      a_words = a;
      b_words = b;
      c_word  = c;
      #1;
      ref_sum_of(f, a, b, c);
      want = int_to_f32(ref_acc, ref_exp);
      check_bits($sformatf("%s %s v%0d (span %0d)", f.name(), tag, v, ref_span), d_word, want);
    end
  endtask

  // Group "cancel": +1.0 from one product and -1.0 from C cancel exactly, so the result *is*
  // the term placed d exponents below them.
  task automatic cancel_vectors(input mx_fmt_e f, input int unsigned d_lo, input int unsigned d_hi);
    logic [KW-1:0][31:0] a;
    logic [KW-1:0][31:0] b;
    logic [31:0] want;
    int unsigned bias;
    bias = bias_of(f);
    fmt  = f;
    for (int unsigned d = d_lo; d <= d_hi; d++) begin
      a = '0;
      b = '0;
      a[0] = make_word(f, 0, bias, 0, 1'b0);                 // 1.0 * 1.0 = +1.0
      b[0] = make_word(f, 0, bias, 0, 1'b0);
      if (mx_epw(f) > 1) begin
        a[0] = a[0] | make_word(f, 1, bias - d, 1 << (mant_bits_of(f) - 1), 1'b0);
        b[0] = b[0] | make_word(f, 1, bias, 0, 1'b0);
      end else begin
        // One element per word: the second product needs the second word. TF32 is the only
        // format where that is true, and a test that wrote both into one word would have
        // measured the OR of two words and called it a dot product.
        a[1] = make_word(f, 0, bias - d, 1 << (mant_bits_of(f) - 1), 1'b0);
        b[1] = make_word(f, 0, bias, 0, 1'b0);
      end
      c_word  = 32'hBF80_0000;                               // -1.0
      a_words = a;
      b_words = b;
      #1;
      // The window holds MX_ALIGN fraction bits below the largest exponent, so a term's bit
      // at -d survives while d <= MX_ALIGN.
      if (d <= MX_ALIGN - 2)      want = f32_of_1p5(-int'(d));
      else if (d == MX_ALIGN - 1) want = f32_of_1p5(-int'(d));
      else if (d == MX_ALIGN)     want = f32_of_pow2(-int'(d));
      else                        want = 32'h0;
      check_bits($sformatf("%s cancel d=%0d", f.name(), d), d_word, want);
    end
  endtask

  initial begin
    checks = 0;
    errors = 0;
    a_words = '0;
    b_words = '0;
    c_word = '0;
    fmt = MXF_FP8;

    // ---- 1. one exact product, in each floating-point format
    for (int unsigned k = 0; k < 4; k++) begin
      fmt = mx_fmt_e'(k);
      a_words = '0;
      b_words = '0;
      c_word = 32'h0;
      a_words[0] = make_word(fmt, 0, bias_of(fmt) + 3, 5, 1'b0);
      b_words[0] = make_word(fmt, 0, bias_of(fmt) + 2, 3, 1'b1);
      #1;
      ref_sum_of(fmt, a_words, b_words, c_word);
      check_bits($sformatf("%s: one product", fmt.name()), d_word,
                 int_to_f32(ref_acc, ref_exp));
    end

    // ---- 2. exact dot products, with the span each format can carry losslessly and still
    //         express in its own exponent field
    exact_vectors(MXF_FP8, 8, 16, "exact");
    exact_vectors(MXF_BF16, 10, 16, "exact");
    exact_vectors(MXF_FP16, 6, 16, "exact");
    exact_vectors(MXF_TF32, 6, 16, "exact");
    // With the accumulator live: its 23 fraction bits leave a 4-exponent margin.
    exact_vectors(MXF_FP8, 3, 8, "c");
    exact_vectors(MXF_FP16, 3, 8, "c");
    exact_vectors(MXF_TF32, 3, 8, "c");

    // ---- 3. the window's floor, seen through an exact cancellation
    cancel_vectors(MXF_FP8, 1, 6);
    cancel_vectors(MXF_FP16, 1, 14);
    cancel_vectors(MXF_BF16, 10, 30);
    cancel_vectors(MXF_TF32, 10, 30);

    // ---- 4. directed cases
    // 4a. Everything zero gives +0, not -0.
    fmt = MXF_FP16;
    a_words = '0;
    b_words = '0;
    c_word = 32'h0;
    #1;
    check_bits("zero in, +0 out", d_word, 32'h0000_0000);
    // 4b. A denormal input is flushed.
    a_words[0] = make_word(fmt, 0, 0, 0, 1'b0);
    b_words[0] = make_word(fmt, 0, 15, 0, 1'b0);
    #1;
    check_bits("denormal input flushed", d_word, 32'h0000_0000);
    // 4c. Overflow saturates, in both signs, instead of producing an infinity or a NaN.
    fmt = MXF_BF16;
    a_words = '0;
    b_words = '0;
    a_words[0] = make_word(fmt, 0, 227, 0, 1'b0);   // 2^100
    b_words[0] = make_word(fmt, 0, 227, 0, 1'b0);
    #1;
    check_bits("overflow saturates", d_word, 32'h7F7F_FFFF);
    a_words[0] = make_word(fmt, 0, 227, 0, 1'b1);
    #1;
    check_bits("negative overflow saturates", d_word, 32'hFF7F_FFFF);
    // 4d. C plus one small term, exactly.
    fmt = MXF_FP8;
    a_words = '0;
    b_words = '0;
    c_word = 32'h3F80_0000;                          // 1.0
    a_words[0] = make_word(fmt, 0, 7 - 3, 0, 1'b0);  // 2^-3
    b_words[0] = make_word(fmt, 0, 7, 0, 1'b0);      // 1.0
    #1;
    check_bits("c + one term", d_word, 32'h3F90_0000);
    // 4e. The integer path: exact, signed, and wrapping.
    fmt = MXF_INT8;
    a_words = '0;
    b_words = '0;
    c_word = 32'd0;
    for (int unsigned w = 0; w < KW; w++)
      for (int unsigned j = 0; j < EPW; j++) begin
        a_words[w][j*8 +: 8] = 8'h7F;   // 127
        b_words[w][j*8 +: 8] = 8'h02;   // 2
      end
    #1;
    check_int("int8: eight products of 127*2", int'($signed(d_word)), 8 * 127 * 2);
    for (int unsigned j = 0; j < EPW; j++) begin
      a_words[0][j*8 +: 8] = 8'h80;     // -128
      b_words[0][j*8 +: 8] = 8'hFF;     // -1
      a_words[1][j*8 +: 8] = 8'h00;
      b_words[1][j*8 +: 8] = 8'h00;
    end
    c_word = 32'($signed(-32'sd5));
    #1;
    check_int("int8: four of -128*-1, plus C", int'($signed(d_word)), (4 * 128) - 5);

    $display("checks=%0d errors=%0d seed_end=%08h", checks, errors, seed);
    if (errors != 0) $fatal(1, "tb_sxrv_mx_pe: %0d failure(s)", errors);
    $finish;
  end

endmodule
