// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Number formats and the alignment arithmetic of the matrix unit's dot product.
//
// This package holds the two things the FEDP (`sxrv_mx_pe`) and the tile (`sxrv_mx_acc`) must
// agree about: what a 32-bit operand word means, and how many bits of a product survive
// alignment.
//
// Provenance. The sizing rule below - products exact, every term truncated into a window of
// two integer plus ALIGN fraction bits below the largest exponent, one rounding for the whole
// dot product - is derived from `deps/vortex`, `hw/rtl/tcu/tfr/VX_tcu_fedp_tfr.sv:53-73` at
// commit 7327493 (`ACC_SIG_W = ALIGN_BITS + 2 + clog2(2N+1) + 1`). No code was copied: the
// window here is measured from the value's own exponent, the rounding is a separate
// implementation, and the format set is ours. The differential test that covers it is
// `verif/tb_sxrv_mx_pe.sv`: exact double arithmetic on inputs whose exponent span is
// provably lossless, and an independent model of the truncation where it is not.
//
// Why binary32 is *not* an input format. A 24-bit significand makes the product 48 bits, so
// the window would grow to 48 + 2 + clog2(33) + 1 = 57 bits and every adder in the array with
// it - for a format the matrix unit's own path never feeds, because its operands arrive
// quantized. TF32 covers the FP32-equivalent case, exactly as the Vortex backend does, whose
// own documentation says fp32 appears as an accumulator and never as an input. The output is
// binary32 in every mode.
//
// FTZ. Denormal inputs are flushed to zero and a denormal result is flushed to zero. That is
// not a corner cut for OCP MX: MXFP8/MXFP4 have no infinities and no denormals at all, and
// binary32 output is the only place one could appear. Inputs are also assumed finite and in
// range: an all-ones exponent is decoded as a normal number in the narrow formats, and the
// output side saturates instead of producing an infinity. Both choices are restated in the
// numerator of `verif/tb_sxrv_mx_pe.sv` rather than left to be discovered.
//
// Significands. `mx_unpack` returns every format's significand left-aligned to MX_SIG_W, so a
// product is always 22 bits with its binary point after bit 20 and one constant shift puts it
// in the window. Doing the alignment at unpack time is what keeps the FEDP free of a variable
// barrel shifter: the shifter would otherwise be per term, in the array, at 30 bits wide.

`ifndef SXRV_MX_PKG_SV
`define SXRV_MX_PKG_SV

package sxrv_mx_pkg;

  // ---------------------------------------------------------------------------------------
  // Formats
  // ---------------------------------------------------------------------------------------
  // The word is 32 bits in every mode; a format says how many elements it holds and how they
  // are laid out. MXF_INT8 is the one that is not floating point, and it does not use the
  // alignment window at all: its products are exact integers accumulated in 32 bits.
  typedef enum logic [2:0] {
    MXF_TF32 = 3'd0,  //  1 per word, 1.8.10, low 13 bits ignored (tf32)
    MXF_BF16 = 3'd1,  //  2 per word, 1.8.7   (bfloat16, fpnew's FP16ALT)
    MXF_FP16 = 3'd2,  //  2 per word, 1.5.10  (binary16)
    MXF_FP8  = 3'd3,  //  4 per word, 1.4.3   (E4M3, the MXFP8 element)
    MXF_INT8 = 3'd4   //  4 per word, signed two's complement
  } mx_fmt_e;

  localparam int unsigned MX_KW_MAX = 8;   // inst[19:15] of vmmacc.k32: 1..8 words deep
  localparam int unsigned MX_EPW    = 4;   // elements per word, widest format
  localparam int unsigned MX_SIG_W  = 11;  // widest input significand (tf32, binary16)
  localparam int unsigned MX_TERMS  = MX_KW_MAX * MX_EPW + 1;  // 33, including the C term

  // Fraction bits kept below the largest exponent. 27 rather than the reference arithmetic's
  // 24, because the margin is what makes an exact reference test possible: an 11-bit
  // significand product has 20 fraction bits, so a span of up to 7 exponents is lossless and a
  // test can generate inputs it knows are exact. At 24 the margin would be 4.
  localparam int unsigned MX_ALIGN = 27;
  // A field holding one aligned product: MX_ALIGN fraction bits, two integer bits (a product
  // of two normals lands in [1,4)) and one spare. Bit i has weight 2^(i - MX_ALIGN).
  localparam int unsigned MX_WIN_W = MX_ALIGN + 3;
  // The sum of MX_TERMS such fields: the window plus log2(33) + 1 of growth.
  localparam int unsigned MX_ACC_W = MX_WIN_W + 7;
  // Where a product's binary point sits relative to the window's: a product of two
  // MX_SIG_W-bit significands has its point after bit 2*MX_SIG_W-2.
  localparam int unsigned MX_PROD_SHIFT = MX_ALIGN - (2 * MX_SIG_W - 2);

  // ---------------------------------------------------------------------------------------
  // Format arithmetic
  // ---------------------------------------------------------------------------------------
  function automatic int unsigned mx_epw(input mx_fmt_e f);
    case (f)
      MXF_TF32: mx_epw = 1;
      MXF_BF16: mx_epw = 2;
      MXF_FP16: mx_epw = 2;
      MXF_FP8:  mx_epw = 4;
      MXF_INT8: mx_epw = 4;
      default:  mx_epw = 0;
    endcase
  endfunction

  function automatic logic mx_is_int(input mx_fmt_e f);
    return (f == MXF_INT8);
  endfunction

  // Significand width including the leading bit: 11 for tf32 and binary16, 8 for bfloat16 and
  // int8, 4 for E4M3.
  function automatic int unsigned mx_sig_bits(input mx_fmt_e f);
    case (f)
      MXF_TF32: mx_sig_bits = 11;
      MXF_BF16: mx_sig_bits = 8;
      MXF_FP16: mx_sig_bits = 11;
      MXF_FP8:  mx_sig_bits = 4;
      MXF_INT8: mx_sig_bits = 8;
      default:  mx_sig_bits = 0;
    endcase
  endfunction

  function automatic int unsigned mx_bias(input mx_fmt_e f);
    case (f)
      MXF_TF32: mx_bias = 127;
      MXF_BF16: mx_bias = 127;
      MXF_FP16: mx_bias = 15;
      MXF_FP8:  mx_bias = 7;
      default:  mx_bias = 0;
    endcase
  endfunction

  // ---------------------------------------------------------------------------------------
  // One unpacked element
  // ---------------------------------------------------------------------------------------
  // The value of a non-zero element is
  //     (-1)^sign * m * 2^(e - (MX_SIG_W - 1))
  // with `m` left-aligned to MX_SIG_W bits, so `e` is the exponent of the leading bit for
  // every format and a product's exponent is simply e_a + e_b. `e` is signed 11-bit: the
  // widest input exponent is ±127 (tf32/bf16) and a sum of two of them is ±254.
  typedef struct packed {
    logic                zero;
    logic                sign;
    logic signed [10:0]  e;
    logic [MX_SIG_W-1:0] m;
  } mx_elem_t;

  // One element of a word. Elements past the format's count unpack to zero, which is what lets
  // the array be built at the widest element count and stay correct in the narrow modes.
  function automatic mx_elem_t mx_unpack(input mx_fmt_e f, input logic [31:0] w,
                                          input int unsigned i);
    mx_elem_t   r;
    logic [4:0] e5;
    logic [7:0] e8;
    int unsigned lsh;
    r = '0;
    r.zero = 1'b1;
    if (i >= mx_epw(f)) return r;
    lsh = MX_SIG_W - mx_sig_bits(f);
    case (f)
      MXF_TF32: begin
        e8     = w[30:23];
        r.zero = (e8 == 8'h00);            // FTZ, the only denormal case
        r.sign = w[31];
        r.e    = 11'($signed({1'b0, e8}) - 11'(mx_bias(f)));
        r.m    = 11'($unsigned({1'b1, w[22:13]})) << lsh;   // the low 13 bits are not tf32
      end
      MXF_BF16: begin
        e8     = w[i*16 + 14 -: 8];
        r.zero = (e8 == 8'h00);
        r.sign = w[i*16 + 15];
        r.e    = 11'($signed({1'b0, e8}) - 11'(mx_bias(f)));
        r.m    = 11'($unsigned({1'b1, w[i*16 + 6 -: 7]})) << lsh;
      end
      MXF_FP16: begin
        e5     = w[i*16 + 14 -: 5];
        r.zero = (e5 == 5'd0);
        r.sign = w[i*16 + 15];
        r.e    = 11'($signed({6'b0, e5}) - 11'(mx_bias(f)));
        r.m    = 11'($unsigned({1'b1, w[i*16 + 9 -: 10]})) << lsh;
      end
      MXF_FP8: begin
        e5     = {1'b0, w[i*8 + 6 -: 4]};
        r.zero = (e5 == 5'd0);
        r.sign = w[i*8 + 7];
        r.e    = 11'($signed({6'b0, e5}) - 11'(mx_bias(f)));
        r.m    = 11'($unsigned({1'b1, w[i*8 + 2 -: 3]})) << lsh;
      end
      default: r.zero = 1'b1;              // MXF_INT8 does not use this path
    endcase
    return r;
  endfunction

  // The signed integer value of one int8 element, for the exact path.
  function automatic logic signed [7:0] mx_unpack_int8(input logic [31:0] w, input int unsigned i);
    return $signed(w[i*8 +: 8]);
  endfunction

  // ---------------------------------------------------------------------------------------
  // Result encoding
  // ---------------------------------------------------------------------------------------
  // Assemble a binary32 from a sign, the exponent of the leading bit and a 24-bit significand
  // whose point is after bit 23. Overflow saturates to the largest finite value rather than
  // producing an infinity, because the accumulator that follows cannot hold one and a matrix
  // result that silently becomes NaN poisons the next layer instead of showing up in a
  // training curve. The caller has already flushed denormals to zero.
  function automatic logic [31:0] mx_pack_fp32(input logic sign, input logic signed [11:0] e,
                                               input logic [23:0] sig);
    logic [31:0] r;
    if (e > 127) begin
      r = {sign, 8'hFE, 23'h7F_FFFF};       // saturate
    end else if (e < -126) begin
      r = {sign, 31'h0};                    // FTZ
    end else begin
      r = {sign, 8'($signed(e) + 12'sd127), sig[22:0]};
    end
    return r;
  endfunction

endpackage

`endif // SXRV_MX_PKG_SV
