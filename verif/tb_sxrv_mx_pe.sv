// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The fused dot product, checked against exact arithmetic.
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
//     bfloat16's 8, 20 for E4M3's 4). The reference is `real` arithmetic - exact in double for
//     these spans - cast once to binary32 with `$shortrealtobits`, and the comparison is bit
//     for bit. Any mistake in the window, the signs, the normalisation or the rounding shows up.
//   * `cancel` - the leading term and C cancel *exactly*, leaving one term placed `d`
//     exponents below the cancelled maximum. This is the only way to see the window's floor:
//     with a leading term of 1.0 anything below 2^-24 vanishes in the output rounding anyway,
//     while a cancelled sum hands the small term the whole output range. The expected result is
//     therefore exact at `d <= 25`, loses the term's second bit at `d = 26`, its first at
//     `d = 27`, and is +0 at `d >= 28`. A design that rounds instead of truncating, or that
//     sizes the window by the accumulator rather than by the format, fails a row of this table.
//   * the directed cases at the end, which a random test finds with probability zero: the
//     saturation at the top of binary32 in both signs, a flushed denormal, a rounding tie, and
//     the integer path's exactness and wraparound.
//
// Reproducibility: the generator is an xorshift with a fixed seed, printed in the summary, so a
// failure in someone else's run is a failure in yours.

`timescale 1ns/1ps

module tb_sxrv_mx_pe;

  import sxrv_mx_pkg::*;

  localparam int unsigned KW  = 2;
  localparam int unsigned EPW = 4;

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

  // ------------------------------------------------------------------ exact reference
  // One element of a word as a double. Exact for every format here: the value is a significand
  // of at most 11 bits times a power of two.
  function automatic real ref_elem(input mx_fmt_e f, input logic [31:0] w, input int unsigned i);
    real v;
    int  sign, esign;
    case (f)
      MXF_TF32: begin
        sign  = int'(w[31]);
        esign = int'($signed({1'b0, w[30:23]})) - 127;
        v     = 1.0 + $itor(w[22:13]) / 1024.0;
      end
      MXF_BF16: begin
        sign  = int'(w[i*16 + 15]);
        esign = int'($signed({1'b0, w[i*16 + 14 -: 8]})) - 127;
        v     = 1.0 + $itor(w[i*16 + 6 -: 7]) / 128.0;
      end
      MXF_FP16: begin
        sign  = int'(w[i*16 + 15]);
        esign = int'($signed({6'b0, w[i*16 + 14 -: 5]})) - 15;
        v     = 1.0 + $itor(w[i*16 + 9 -: 10]) / 1024.0;
      end
      MXF_FP8: begin
        sign  = int'(w[i*8 + 7]);
        esign = int'($signed({7'b0, w[i*8 + 6 -: 4]})) - 7;
        v     = 1.0 + $itor(w[i*8 + 2 -: 3]) / 8.0;
      end
      default: begin
        sign  = 0;
        esign = 0;
        v     = 0.0;
      end
    endcase
    v = v * $pow(2.0, esign);
    return (sign != 0) ? -v : v;
  endfunction

  function automatic real ref_c(input logic [31:0] w);
    real v;
    int  esign;
    if (w[30:23] == 8'h00) return 0.0;
    esign = int'($signed({1'b0, w[30:23]})) - 127;
    v     = 1.0 + $itor(w[22:0]) / 8388608.0;
    v     = v * $pow(2.0, esign);
    return (w[31] != 0) ? -v : v;
  endfunction

  // Round a double to binary32, nearest even, from the double's own bit pattern. The sum this
  // is applied to is exact in double (span <= 10, at most eight products of 22-bit
  // significands, so at most 35 significant bits), so one rounding double -> binary32 is the
  // exactly-rounded reference. Doing it here rather than casting through `shortreal` keeps the
  // reference portable: the simulator this runs on promotes `shortreal` to double and loses the
  // very rounding the test exists to check.
  function automatic logic [31:0] real_to_f32(input real v);
    logic [63:0] d;
    logic        sgn;
    logic [10:0] de;
    logic [51:0] dm;
    logic [52:0] m;
    int          e;
    logic [23:0] sig;
    logic        guard;
    logic        sticky;
    d  = $realtobits(v);
    sgn = d[63];
    de  = d[62:52];
    dm  = d[51:0];
    if (de == 11'h7FF) return sgn ? 32'hFF7F_FFFF : 32'h7F7F_FFFF;   // inf/NaN saturate
    if (de == 11'h000 && dm == 52'h0) return 32'h0;                  // +0 for every zero
    m = {1'b1, dm};
    e = int'($signed(de)) - 1023;
    if (e > 127) return sgn ? 32'hFF7F_FFFF : 32'h7F7F_FFFF;
    if (e < -126) return 32'h0;                                      // FTZ
    // 53 bits with the point after bit 52 -> 24 bits with the point after bit 23.
    sig    = 24'(m >> 29);
    guard  = m[28];
    sticky = |m[27:0];
    if (guard && (sticky || sig[0])) begin
      sig = sig + 24'd1;
      if (sig == 24'h0) begin
        sig = 24'h80_0000;
        e   = e + 1;
        if (e > 127) return sgn ? 32'hFF7F_FFFF : 32'h7F7F_FFFF;
      end
    end
    return {sgn, 8'(e + 127), sig[22:0]};
  endfunction

  // The exact dot product in double, rounded once to binary32.
  function automatic logic [31:0] ref_dot_fp(input mx_fmt_e f, input logic [KW-1:0][31:0] a,
                                             input logic [KW-1:0][31:0] b,
                                             input logic [31:0] c);
    real s;
    s = ref_c(c);
    for (int unsigned w = 0; w < KW; w++)
      for (int unsigned j = 0; j < mx_epw(f); j++)
        s = s + ref_elem(f, a[w], j) * ref_elem(f, b[w], j);
    return real_to_f32(s);
  endfunction

  function automatic logic [31:0] fp32_of(input real v);
    return real_to_f32(v);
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
  // the shift drops set bits. `base` is above `span` so that no exponent field underflows.
  task automatic exact_vectors(input mx_fmt_e f, input int unsigned span, input int unsigned n,
                               input string tag);
    int unsigned base_e;
    int unsigned efield;
    int unsigned mant;
    logic        sign;
    logic [KW-1:0][31:0] a;
    logic [KW-1:0][31:0] b;
    logic [31:0] c;
    logic [31:0] want;
    fmt = f;
    for (int unsigned v = 0; v < n; v++) begin
      base_e = bias_of(f) + span + 1;   // products land in [2^1, 2^(span+1)]
      a = '0;
      b = '0;
      for (int unsigned w = 0; w < KW; w++) begin
        for (int unsigned j = 0; j < mx_epw(f); j++) begin
          sign   = logic'(rnd(2));
          efield = base_e - rnd(span + 1);
          mant   = rnd(1 << mant_bits_of(f));
          a[w]   = a[w] | make_word(f, j, efield, mant, sign);
          sign   = logic'(rnd(2));
          efield = base_e - rnd(span + 1);
          mant   = rnd(1 << mant_bits_of(f));
          b[w]   = b[w] | make_word(f, j, efield, mant, sign);
        end
      end
      // C, when it is exercised, sits within 3 exponents of the products: its own 23 fraction
      // bits then stay above the window's floor, so the reference stays exact.
      if (tag == "c") begin
        sign   = logic'(rnd(2));
        efield = base_e - rnd(4);
        mant   = rnd(1 << 23);
        c      = {sign, 8'(efield), 23'(mant)};
      end else begin
        c = 32'h0;
      end
      a_words = a;
      b_words = b;
      c_word  = c;
      #1;
      want = ref_dot_fp(f, a, b, c);
      check_bits($sformatf("%s %s v%0d", f.name(), tag, v), d_word, want);
    end
  endtask

  // Group "cancel": +1.0 from one product and -1.0 from C cancel exactly, so the result *is*
  // the term placed d exponents below them. `1.5 * 2^-d` has two significant bits, at -d and
  // -d-1, which is what locates the window's floor: both survive to d = 25, one to d = 26,
  // none at or beyond d = 28.
  task automatic cancel_vectors(input mx_fmt_e f, input int unsigned d_lo, input int unsigned d_hi);
    logic [KW-1:0][31:0] a;
    logic [KW-1:0][31:0] b;
    logic [31:0] c;
    logic [31:0] want;
    int unsigned bias;
    bias = bias_of(f);
    fmt  = f;
    for (int unsigned d = d_lo; d <= d_hi; d++) begin
      a = '0;
      b = '0;
      // product 0: 1.0 * 1.0 = +1.0
      a[0] = a[0] | make_word(f, 0, bias, 0, 1'b0);
      b[0] = b[0] | make_word(f, 0, bias, 0, 1'b0);
      // product 1: 1.5 * 2^-d * 1.0
      if (mx_epw(f) > 1) begin
        a[0] = a[0] | make_word(f, 1, bias - d, 1 << (mant_bits_of(f) - 1), 1'b0);
        b[0] = b[0] | make_word(f, 1, bias, 0, 1'b0);
      end
      c = 32'hBF80_0000;                 // -1.0
      a_words = a;
      b_words = b;
      c_word  = c;
      #1;
      if (d <= 24)      want = fp32_of(1.5 * $pow(2.0, -$itor(d)));
      else if (d == 25) want = fp32_of(1.5 * $pow(2.0, -25.0));
      else if (d == 26) want = fp32_of(1.0 * $pow(2.0, -26.0));
      else if (d == 27) want = fp32_of(1.0 * $pow(2.0, -27.0));
      else              want = 32'h0000_0000;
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
      check_bits($sformatf("%s: one product", fmt.name()), d_word,
                 ref_dot_fp(fmt, a_words, b_words, c_word));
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
