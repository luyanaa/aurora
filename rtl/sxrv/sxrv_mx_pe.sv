// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The matrix unit's fused dot product: one output element of a tile, one pass.
//
// D = C + sum over KW words of (a . b), with **one rounding for the whole dot product**. That
// is the property the array exists for. A chain of FMAs rounds once per term, and at the
// depths this unit runs - k = 4 at FP8, k = 8 at MXFP4, and two to four times that again when
// the outer loop is unrolled - the rounding error stops being noise and becomes a bias no
// amount of training recovers. The fixed-point slice makes the sum exact in the top bits and
// rounds once, which is what `deps/vortex`'s TFR backend does at
// `hw/rtl/tcu/tfr/VX_tcu_fedp_tfr.sv`; `sxrv_mx_pkg` carries the provenance note and the
// `ACC_SIG_W` sizing rule this window is derived from.
//
// What it computes, exactly:
//
//   * every term is a product of two input significands, kept exactly (at most 22 bits);
//   * the terms are aligned to the largest exponent among them and C, keeping MX_ALIGN
//     fraction bits below that exponent; a term that would need a shift of MX_ACC_W bits or
//     more is truncated to zero, not rounded;
//   * the aligned terms are summed exactly in MX_ACC_W bits;
//   * the sum is normalised once and rounded to nearest, ties to even, into binary32.
//
// So a term 2^27 or more below the largest contributes nothing. That trade is stated with its
// number: it keeps the adder at 37 bits instead of 57, and the format the caller is going to
// store the result in has three or four bits of precision anyway (reports/16 section 16.1.1).
//
// The integer format does not use the window at all: int8 products are exact integers
// accumulated in 32 bits, wrapping on overflow the way `vmul` and coralnpu's Zvt adder do.
// Two datapaths, one output mux, and no path where the integer case pays for the FP case.
//
// Widths are parameters-up: KW words deep and EPW elements per word, with EPW fixed by the
// array rather than by the instruction, because a format that changes per instruction cannot
// change the number of adders. The narrow modes zero the slots they do not use.

`ifndef SXRV_MX_PE_SV
`define SXRV_MX_PE_SV

module sxrv_mx_pe #(
    // Words deep the dot product runs. One pass covers KW words, so k = 8 at MXFP4 is KW = 1
    // (eight elements in a word) and k = 8 at FP8 is KW = 2.
    parameter int unsigned KW  = 1,
    // Elements per word the array is built for.
    parameter int unsigned EPW = 4
) (
    input  sxrv_mx_pkg::mx_fmt_e  fmt_i,
    input  logic [KW-1:0][31:0]   a_i,
    input  logic [KW-1:0][31:0]   b_i,
    // The accumulator element: binary32 in the floating-point modes, a signed integer in
    // MXF_INT8 - the tile stores 32 bits either way and does not care which.
    input  logic [31:0]           c_i,
    output logic [31:0]           d_o
);

  import sxrv_mx_pkg::*;

  localparam int unsigned T      = KW * EPW + 1;         // products plus C
  localparam int unsigned PROD_W = 2 * MX_SIG_W;         // 22: the widest exact product

  // ---------------------------------------------------------------------------------- terms
  // One row per term: the exact product already placed in the window, the exponent of its
  // leading bit, and its sign. Slots a format does not use come out zeroed by the unpack.
  logic [T-1:0][MX_WIN_W-1:0] term_m;
  logic [T-1:0][10:0]         term_e;
  logic [T-1:0]               term_sgn;
  logic [T-1:0]               term_zero;

  always_comb begin
    term_m    = '0;
    term_e    = '0;
    term_sgn  = '0;
    term_zero = '1;
    for (int unsigned w = 0; w < KW; w++) begin
      for (int unsigned j = 0; j < EPW; j++) begin
        automatic mx_elem_t ea = mx_unpack(fmt_i, a_i[w], j);
        automatic mx_elem_t eb = mx_unpack(fmt_i, b_i[w], j);
        automatic logic [PROD_W-1:0] p;
        p = PROD_W'(ea.m) * PROD_W'(eb.m);
        term_m[w * EPW + j]    = MX_WIN_W'(p) << MX_PROD_SHIFT;
        term_e[w * EPW + j]    = 11'($signed(ea.e) + $signed(eb.e));
        term_sgn[w * EPW + j]  = ea.sign ^ eb.sign;
        term_zero[w * EPW + j] = ea.zero | eb.zero | mx_is_int(fmt_i);
      end
    end
    // The accumulator enters as one more term, so that C is not added to an already rounded
    // result: C + (a.b) is one rounding over the whole window, which is the difference between
    // a dot product and an FMA chain that starts from C.
    term_m[T-1]    = MX_WIN_W'({1'b1, c_i[22:0]}) << (MX_ALIGN - 23);
    term_e[T-1]    = 11'($signed({1'b0, c_i[30:23]}) - 11'sd127);
    term_sgn[T-1]  = c_i[31];
    term_zero[T-1] = mx_is_int(fmt_i) | (c_i[30:23] == 8'h00);
  end

  // ------------------------------------------------------------------------------ alignment
  logic signed [10:0]         emax;
  logic [T-1:0][MX_ACC_W-1:0] addend;
  logic [T-1:0]               addend_sgn;

  // The largest exponent among the live terms. -1024 when nothing is live, which the rounding
  // below reads as "the result is zero".
  always_comb begin
    automatic logic signed [10:0] m;
    m = -11'sd1024;
    for (int unsigned t = 0; t < T; t++)
      if (!term_zero[t] && $signed(term_e[t]) > m) m = $signed(term_e[t]);
    emax = m;
  end

  // One addend per term: its product shifted so that bit MX_ALIGN is weight 2^0 of the window.
  // A term below the window's floor is dropped, which is the truncation this design accepts.
  always_comb begin
    addend     = '0;
    addend_sgn = '0;
    for (int unsigned t = 0; t < T; t++) begin
      automatic int unsigned d;
      automatic int          span;
      span = int'($signed(emax)) - int'($signed(term_e[t]));
      d    = (span <= 0) ? 0 : unsigned'(span);
      addend[t]     = (term_zero[t] || d >= MX_ACC_W) ? MX_ACC_W'(0)
                                                      : MX_ACC_W'(term_m[t]) >> d;
      addend_sgn[t] = term_sgn[t];
    end
  end

  // ------------------------------------------------------------------------------------ sum
  logic signed [MX_ACC_W-1:0] sum;
  logic [MX_ACC_W-1:0]        mag;
  logic [10:0]                lead;

  always_comb begin
    automatic logic signed [MX_ACC_W-1:0] s;
    s = '0;
    for (int unsigned t = 0; t < T; t++)
      s = addend_sgn[t] ? MX_ACC_W'(s - $signed({1'b0, addend[t]}))
                        : MX_ACC_W'(s + $signed({1'b0, addend[t]}));
    sum = s;
  end

  always_comb begin
    automatic logic [MX_ACC_W-1:0] a;
    automatic logic [10:0]          p;
    a = sum[MX_ACC_W-1] ? MX_ACC_W'(-sum) : MX_ACC_W'(sum);
    p = '0;
    for (int unsigned k = 0; k < MX_ACC_W; k++)
      if (a[k]) p = 11'(k);
    mag  = a;
    lead = p;
  end

  // ------------------------------------------------------------------------ rounding, once
  logic [31:0] d_fp;
  // The normalisation and rounding temporaries are signals rather than block-locals so that
  // every one of them has a single driver the `drivers` check can see, and so that a partial
  // assignment cannot turn into an inferred latch.
  int                  ei;
  logic signed [11:0]  e;
  logic [23:0]         sig;
  logic                guard;
  logic                sticky;

  always_comb begin
    ei     = 0;
    e      = 12'sd0;
    sig    = 24'h0;
    guard  = 1'b0;
    sticky = 1'b0;
    d_fp   = 32'h0;
    if (mag != '0 && emax != -11'sd1024) begin
      ei = int'($signed(emax)) - int'(MX_ALIGN) + int'(lead);
      e  = 12'(ei);
      if (lead >= 23) begin
        sig   = 24'(mag >> (lead - 23));
        guard = 1'b0;
        sticky = 1'b0;
        if (lead >= 24) begin
          guard  = mag[lead-24];
          sticky = |(mag & ((MX_ACC_W'(1) << (lead - 24)) - MX_ACC_W'(1)));
        end
        if (guard && (sticky || sig[0])) begin
          sig = sig + 24'd1;
          if (sig == 24'h0) begin           // the carry left the significand
            sig = 24'h80_0000;
            e   = e + 12'sd1;
          end
        end
      end else begin
        sig = 24'(mag << (23 - lead));
      end
      d_fp = mx_pack_fp32(sum[MX_ACC_W-1], e, sig);
    end
  end

  // --------------------------------------------------------------------- the exact integer
  logic [31:0] d_int;

  always_comb begin
    automatic logic signed [31:0] s;
    s = $signed(c_i);
    for (int unsigned w = 0; w < KW; w++)
      for (int unsigned j = 0; j < EPW; j++)
        s = s + $signed(mx_unpack_int8(a_i[w], j)) * $signed(mx_unpack_int8(b_i[w], j));
    d_int = s;
  end

  assign d_o = mx_is_int(fmt_i) ? d_int : d_fp;

endmodule

`endif // SXRV_MX_PE_SV
