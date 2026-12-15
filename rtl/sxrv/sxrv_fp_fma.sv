// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// SX-RV floating-point FMA for one lane: an integration wrapper around ETH Zurich's
// cvfpu (FPnew) `fpnew_top`, restricted to scalar FP64 + FP32 fused multiply-add
// (add / sub / mul / fma).  Division, square root, non-compute and conversion
// operation groups are *disabled* at elaboration time through a locked
// fpnew_pkg::fpu_implementation_t, so no div/sqrt, no noncomp/classify and no
// casting hardware is generated; FP16/FP8/FP16ALT and all vectorial (SIMD)
// support are switched off in the locked fpnew_pkg::fpu_features_t.
//
// Interface
// ---------
// `sxrv_fp_fma`       : the real thing, backed by cvfpu.  One operation at a time,
//                       single-cycle latency (result buffered in one output register).
// `sxrv_fp_fma_behav` : behavioural reference model with the *identical* port list,
//                       used by verif/tb_sxrv_fp_fma.sv and by integer-lane smoke
//                       tests only.  See its own header for the exact rounding
//                       caveats -- it is NOT a bit-accurate replacement for the
//                       cvfpu path.
//
// Handshake
// ---------
// `ready_o` is a pure function of the wrapper's own output-buffer state; it never
// depends on `ready_i` (cvfpu's own `in_ready` is allowed to depend on `in_valid`,
// which is why the result is registered here).  A result is offered with `valid_o`
// and held stable until `ready_i`.  Throughput with `ready_i` tied high is one
// operation per two cycles; latency from accept to `valid_o` is one cycle.
//
// Operation encoding (op_i)
// -------------------------
//   00 : result = a + b
//   01 : result = a - b            (fpnew ADD with op_mod=1, i.e. inverted addend)
//   10 : result = a * b
//   11 : result = a * b + c        (single rounding, true FMA)
//
// Format encoding (fmt_i)
// -----------------------
//   0 : FP64, a_i/b_i/c_i are IEEE-754 binary64 patterns.
//   1 : FP32, the value is in the low 32 bits of a_i/b_i/c_i.  The upper 32 bits
//       are forced to all ones (RISC-V NaN-boxing) so that fpnew's NaN-box check
//       does not classify the operand as a NaN.
//
// status_o is the fpnew status vector, {NV, DZ, OF, UF, NX} (status_o[0] = NX,
// status_o[4] = NV).  Rounding is hard-wired to round-to-nearest-even.

`ifndef SXRV_FP_FMA_SV
`define SXRV_FP_FMA_SV

module sxrv_fp_fma #(
    parameter int unsigned WIDTH = 64
) (
    input  logic                clk_i,
    input  logic                rst_ni,
    input  logic                flush_i,
    input  logic                valid_i,
    output logic                ready_o,
    input  logic [1:0]          op_i,       // 00 add, 01 sub, 10 mul, 11 fused multiply-add
    input  logic                fmt_i,      // 0 = FP64 (a,b,c are doubles), 1 = FP32 in the low 32 bits
    input  logic [2:0]          rm_i,       // RISC-V frm: 000 RNE, 001 RTZ, 010 RDN, 011 RUP, 100 RMM
    input  logic [63:0]         a_i,
    input  logic [63:0]         b_i,
    input  logic [63:0]         c_i,
    output logic                valid_o,
    input  logic                ready_i,
    output logic [63:0]         result_o,
    output logic [4:0]          status_o    // {NV, DZ, OF, UF, NX} -> expose as fpnew status bits, 0-based
);

  // ---------------------------------------------------------------------------
  // Locked fpnew configuration: FP64 + FP32 ADDMUL only, scalar, no div/sqrt,
  // no non-compute, no conversions, no pipelining (fully combinational unit).
  // ---------------------------------------------------------------------------
  localparam fpnew_pkg::fpu_features_t FPU_FEATURES = '{
      Width:         int'(WIDTH), // 64: FP64 needs the full lane width
      EnableVectors: 1'b0,       // scalar only, no vectorial/SIMD operations
      EnableNanBox:  1'b1,       // RISC-V NaN-boxing check (handled below)
      FpFmtMask:     5'b11000,   // FP32 and FP64 only (index 0 = FP32, 1 = FP64)
      IntFmtMask:    4'b0000     // no integer formats: CONV is disabled
  };

  localparam fpnew_pkg::fpu_implementation_t FPU_IMPL = '{
      PipeRegs: '{default: 0},
      UnitTypes: '{
          '{default: fpnew_pkg::MERGED},    // ADDMUL  : one merged FP64/FP32 unit
          '{default: fpnew_pkg::DISABLED},  // DIVSQRT : no divider / square root
          '{default: fpnew_pkg::DISABLED},  // NONCOMP : no sign-injection/compare/classify
          '{default: fpnew_pkg::DISABLED}   // CONV    : no casts
      },
      PipeConfig: fpnew_pkg::BEFORE
  };

  // FP64 needs a 64-bit datapath; guard against a nonsensical override.
  if (WIDTH != 64) begin : gen_width_check
    // synopsys translate_off
    initial $fatal(1, "sxrv_fp_fma: only WIDTH = 64 supports FP64");
    // synopsys translate_on
  end

  // ---------------------------------------------------------------------------
  // Operand / operation translation
  // ---------------------------------------------------------------------------
  // fpnew's ADDMUL operand convention (see fpnew_fma_multi.sv, "Operation selection
  // and operand adjustment"):
  //   ADD/ADDS : multiplicand is internally forced to +1.0, so operands[1] is the
  //              first addend and operands[2] the second one; op_mod inverts operands[2].
  //   MUL      : operands[0] * operands[1]; the addend is internally forced to +-0.
  //   FMADD    : operands[0] * operands[1] + operands[2].
  function automatic logic [WIDTH-1:0] nan_box(input logic [63:0] value, input logic is_fp32);
    nan_box = is_fp32 ? {32'hFFFF_FFFF, value[31:0]} : value;
  endfunction

  localparam logic [63:0] ZERO64 = '0;

  fpnew_pkg::operation_e  fpu_op;
  logic                   fpu_op_mod;
  fpnew_pkg::fp_format_e  fpu_fmt;
  logic [2:0][WIDTH-1:0]  fpu_operands;

  // The three-bit frm field is the same encoding fpnew uses, but the mapping is written out
  // rather than cast: an illegal frm must not silently become a legal rounding mode.
  fpnew_pkg::roundmode_e fpu_rm;
  always_comb begin : rm_translate
    unique case (rm_i)
      3'b000:  fpu_rm = fpnew_pkg::RNE;
      3'b001:  fpu_rm = fpnew_pkg::RTZ;
      3'b010:  fpu_rm = fpnew_pkg::RDN;
      3'b011:  fpu_rm = fpnew_pkg::RUP;
      3'b100:  fpu_rm = fpnew_pkg::RMM;
      default: fpu_rm = fpnew_pkg::RNE;   // unreachable: the lane faults on an illegal frm
    endcase
  end

  always_comb begin : op_translate
    fpu_op      = fpnew_pkg::ADD;
    fpu_op_mod  = 1'b0;
    fpu_fmt     = fmt_i ? fpnew_pkg::FP32 : fpnew_pkg::FP64;
    fpu_operands = '{default: '0};

    unique case (op_i)
      2'b00: begin  // a + b : first addend in operands[1], second in operands[2]
        fpu_op      = fpnew_pkg::ADD;
        fpu_operands = {nan_box(b_i, fmt_i), nan_box(a_i, fmt_i), nan_box(a_i, fmt_i)};
      end
      2'b01: begin  // a - b : ADD with the addend sign inverted (fpnew's SUB encoding)
        fpu_op      = fpnew_pkg::ADD;
        fpu_op_mod  = 1'b1;
        fpu_operands = {nan_box(b_i, fmt_i), nan_box(a_i, fmt_i), nan_box(a_i, fmt_i)};
      end
      2'b10: begin  // a * b : addend unused, tied to a boxed zero
        fpu_op      = fpnew_pkg::MUL;
        fpu_operands = {nan_box(ZERO64, fmt_i), nan_box(b_i, fmt_i), nan_box(a_i, fmt_i)};
      end
      default: begin  // 2'b11: a * b + c
        fpu_op      = fpnew_pkg::FMADD;
        fpu_operands = {nan_box(c_i, fmt_i), nan_box(b_i, fmt_i), nan_box(a_i, fmt_i)};
      end
    endcase
  end

  // ---------------------------------------------------------------------------
  // cvfpu instance
  // ---------------------------------------------------------------------------
  logic               fpu_in_ready;
  logic               fpu_in_valid;
  logic               fpu_out_valid;
  logic               fpu_busy;
  logic               fpu_early_valid;
  logic               fpu_tag;
  logic [WIDTH-1:0]   fpu_result;
  fpnew_pkg::status_t fpu_status;

  fpnew_top #(
      .Features       (FPU_FEATURES),
      .Implementation (FPU_IMPL),
      .DivSqrtSel     (fpnew_pkg::PULP),  // inert: DIVSQRT is DISABLED
      .TagType        (logic),
      .TrueSIMDClass  (0),
      .EnableSIMDMask (0)
  ) i_fpnew_top (
      .clk_i,
      .rst_ni,
      .operands_i    (fpu_operands),
      .rnd_mode_i    (fpu_rm),
      .op_i          (fpu_op),
      .op_mod_i      (fpu_op_mod),
      .src_fmt_i     (fpu_fmt),
      .dst_fmt_i     (fpu_fmt),
      .int_fmt_i     (fpnew_pkg::INT64),  // unused: the CONV group is disabled
      .vectorial_op_i(1'b0),
      .tag_i         (1'b0),
      .simd_mask_i   (1'b1),              // single lane
      .in_valid_i    (fpu_in_valid),
      .in_ready_o    (fpu_in_ready),
      .flush_i       (flush_i),
      .result_o      (fpu_result),
      .status_o      (fpu_status),
      .tag_o         (fpu_tag),           // TagType = logic, unused
      .out_valid_o   (fpu_out_valid),
      .out_ready_i   (1'b1),              // the wrapper always takes the result
      .busy_o        (fpu_busy),
      .early_valid_o (fpu_early_valid)    // unused: early-valid is not needed here
  );

  // ---------------------------------------------------------------------------
  // Output FIFO / handshake
  //
  // fpnew is instantiated combinational (PipeRegs = 0), so an accepted operation produces its
  // result in the same cycle. A single output register then costs three cycles per operation -
  // accept, buffer full, consume - and that, not the arithmetic, was the limit on this path:
  // a 32-element FP64 FMA measured 3.03 cycles per element against 1.15 for the behavioural
  // macro. A small FIFO decouples "result produced" from "result taken", which is all the
  // pipelining a combinational computation can use.
  //
  // It does not make fpnew itself pipelined: a real 1.6 GHz FP64 unit needs PipeRegs > 0 and
  // a latency of several cycles, which this wrapper's port list already supports (ready_o then
  // reflects the FIFO's occupancy, and the lane back-pressures on its own queue).
  // ---------------------------------------------------------------------------
  localparam int unsigned FIFO_DEPTH = 4;
  localparam int unsigned FW         = $clog2(FIFO_DEPTH);

  logic                 out_valid_q;
  logic [WIDTH-1:0]     result_q;
  fpnew_pkg::status_t   status_q;

  logic [FIFO_DEPTH-1:0]              fifo_valid_q;
  logic [FIFO_DEPTH-1:0][WIDTH-1:0]   fifo_data_q;
  logic [FIFO_DEPTH-1:0][4:0]         fifo_status_q;
  logic [FW-1:0]                      fifo_wr_q, fifo_rd_q;
  logic [FW:0]                        fifo_cnt_q;
  logic                               fifo_full, fifo_empty, fifo_push, fifo_pop;

  assign fifo_full  = (fifo_cnt_q == (FW+1)'(FIFO_DEPTH));
  assign fifo_empty = (fifo_cnt_q == '0);
  assign fifo_push  = fpu_out_valid && !fifo_full;
  assign fifo_pop   = out_valid_q && ready_i;

  // Ready only depends on our own FIFO, never on ready_i: an accepted operation can always be
  // parked, so the producer never sees a stall that depends on the consumer's timing.
  assign ready_o      = !fifo_full;
  assign fpu_in_valid = valid_i & ready_o;

  // Head of the FIFO drives the consumer port.
  assign out_valid_q = !fifo_empty;
  assign valid_o     = out_valid_q;
  assign result_q    = fifo_data_q[fifo_rd_q];
  assign status_q    = fifo_status_q[fifo_rd_q];
  assign result_o    = result_q;
  assign status_o    = status_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fifo_valid_q  <= '0;
      fifo_data_q   <= '0;
      fifo_status_q <= '0;
      fifo_wr_q     <= '0;
      fifo_rd_q     <= '0;
      fifo_cnt_q    <= '0;
    end else if (flush_i) begin
      fifo_valid_q <= '0;
      fifo_wr_q    <= '0;
      fifo_rd_q    <= '0;
      fifo_cnt_q   <= '0;
    end else begin
      if (fifo_push) begin
        fifo_valid_q[fifo_wr_q]  <= 1'b1;
        fifo_data_q[fifo_wr_q]   <= fpu_result;
        fifo_status_q[fifo_wr_q] <= {fpu_status.NV, fpu_status.DZ, fpu_status.OF,
                                     fpu_status.UF, fpu_status.NX};
        fifo_wr_q <= fifo_wr_q + 1'b1;
      end
      if (fifo_pop) begin
        fifo_valid_q[fifo_rd_q] <= 1'b0;
        fifo_rd_q <= fifo_rd_q + 1'b1;
      end
      // One count, following both events: two independent assignments would add on a cycle
      // that pushes and pops at once, which is the same mistake the VIQ had.
      unique case ({fifo_push, fifo_pop})
        2'b10:   fifo_cnt_q <= fifo_cnt_q + 1'b1;
        2'b01:   fifo_cnt_q <= fifo_cnt_q - 1'b1;
        default: fifo_cnt_q <= fifo_cnt_q;
      endcase
    end
  end

  // synopsys translate_off
  // The unit has no internal pipeline registers, so it can never refuse an operation the
  // wrapper has accepted. (fpnew's busy_o means "valid data in flight", it is high *during*
  // the operation, hence only used for reporting.)
  always_ff @(posedge clk_i) begin
    if (rst_ni && fpu_in_valid && !fpu_in_ready)
      $error("sxrv_fp_fma: fpnew_top refused an accepted operation (busy=%b)", fpu_busy);
    if (rst_ni && !flush_i && fpu_out_valid && !fifo_push)
      $error("sxrv_fp_fma: result produced with a full FIFO and no acceptance");
    if (rst_ni && fifo_cnt_q > (FW+1)'(FIFO_DEPTH))
      $error("sxrv_fp_fma: FIFO count past its depth");
  end
  // synopsys translate_on

endmodule

// ===========================================================================
// Behavioural fallback
// ===========================================================================
//
// WARNING -- read before using this model.
//
// `sxrv_fp_fma_behav` is a *behavioural* stand-in for `sxrv_fp_fma` with the same
// ports and the same handshake, built on $bitstoreal/$realtobits and SystemVerilog
// `real` arithmetic.  Intended use: integer-lane / datapath smoke tests and as a
// cheap cross-check while the cvfpu path is not elaborated.  It is NOT
// bit-accurate for the following reasons:
//
//   * add/sub/mul are single-rounded IEEE-754 binary64 operations (that part is
//     exact by construction: `real` is binary64);
//   * FP32 (fmt_i = 1) is computed in binary64 and then rounded to binary32,
//     i.e. it is *double rounded*.  For every vector in verif/tb_sxrv_fp_fma.sv
//     that is provably identical to a true binary32 operation, but binary32 FMA
//     computed this way is not guaranteed to equal a true fused binary32 result;
//   * the FMA (op_i = 3) is a *non-fused* multiply-then-add in binary64; it is
//     therefore wrong whenever a single rounding matters (e.g. a*b + c that
//     cancels the leading product bits).  The testbench marks that one vector
//     as an expected divergence;
//   * status_o is tied to zero: no IEEE-754 exception flags are modelled.
//
// Rounding is round-to-nearest-even throughout (SystemVerilog `real` semantics
// plus an explicit RNE binary32 pack), but everything above still applies.
// Do not use this module for sign-off of any floating-point datapath.

module sxrv_fp_fma_behav #(
    parameter int unsigned WIDTH = 64
) (
    input  logic                clk_i,
    input  logic                rst_ni,
    input  logic                flush_i,
    input  logic                valid_i,
    output logic                ready_o,
    input  logic [1:0]          op_i,       // 00 add, 01 sub, 10 mul, 11 fused multiply-add
    input  logic                fmt_i,      // 0 = FP64 (a,b,c are doubles), 1 = FP32 in the low 32 bits
    input  logic [2:0]          rm_i,       // RISC-V frm: 000 RNE, 001 RTZ, 010 RDN, 011 RUP, 100 RMM
    input  logic [63:0]         a_i,
    input  logic [63:0]         b_i,
    input  logic [63:0]         c_i,
    output logic                valid_o,
    input  logic                ready_i,
    output logic [63:0]         result_o,
    output logic [4:0]          status_o
);

  if (WIDTH != 64) begin : gen_width_check
    // synopsys translate_off
    initial $fatal(1, "sxrv_fp_fma_behav: only WIDTH = 64 supports FP64");
    // synopsys translate_on
  end

  // ---------------------------------------------------------------------------
  // binary32 <-> binary64 bit-level conversion helpers.
  // (Verilator 5.032 has no usable shortreal support, hence the explicit code.)
  // ---------------------------------------------------------------------------
  // binary32 -> binary64: always exact.
  function automatic real f32_to_real(input logic [31:0] f);
    logic        sign;
    logic [7:0]  exp32;
    logic [22:0] man32;
    logic [63:0] d;
    logic [63:0] shifted;
    int          msb;

    sign  = f[31];
    exp32 = f[30:23];
    man32 = f[22:0];

    if (exp32 == 8'hFF) begin
      // infinity (man == 0) or NaN -- the payload keeps its bit position (<<29),
      // so a signalling NaN stays signalling.
      d = {sign, 11'h7FF, man32, 29'h0};
    end else if (exp32 == 8'h0) begin
      if (man32 == 0) begin
        d = {sign, 63'h0};  // +-0
      end else begin
        // subnormal: value = 1.frac * 2^(msb-149)
        msb = 0;
        for (int i = 0; i < 23; i++) if (man32[i]) msb = i;
        shifted = {41'h0, man32} << (52 - msb);
        d = {sign, (11'(msb) + 11'd874), shifted[51:0]};
      end
    end else begin
      d = {sign, ({3'b0, exp32} + 11'd896), man32, 29'h0};
    end
    return $bitstoreal(d);
  endfunction

  // binary64 -> binary32 with round-to-nearest-even (no flags modelled).
  function automatic logic [31:0] real_to_f32(input real r);
    logic [63:0] b;
    logic        sign;
    logic [10:0] exp64;
    logic [51:0] man64;
    logic [63:0] sig;       // 53-bit significand, right-aligned in a 64-bit holder
    logic [63:0] quot;      // significand in units of the result LSB
    logic [63:0] rem_mask;
    logic        round_bit;
    logic        sticky;
    int          ex;
    int          res_ex;    // exponent of the result (clamped to the subnormal range)
    int          sh;        // number of significand bits to drop

    b     = $realtobits(r);
    sign  = b[63];
    exp64 = b[62:52];
    man64 = b[51:0];

    if (exp64 == 11'h7FF) begin
      // infinity or NaN -> infinity / canonical binary32 quiet NaN (0x7FC00000)
      return {sign, 8'hFF, (man64 == 52'h0) ? 23'h0 : 23'h400000};
    end
    if (exp64 == 11'h0) begin
      // +-0, or a binary64 subnormal which is far below the binary32 range
      return {sign, 31'h0};
    end

    ex     = int'(exp64) - 1023;
    res_ex = (ex >= -126) ? ex : -126;
    sig    = {11'h0, 1'b1, man64};

    // Drop 29 bits in the normal range; drop more when the result must be encoded
    // as a binary32 subnormal (implicit bit moves below the subnormal LSB).
    sh = 29 + (((ex >= -126)) ? 0 : (-126 - ex));
    if (sh > 52) return {sign, 31'h0};  // at most half of the smallest subnormal

    quot      = sig >> sh;
    round_bit = sig[sh-1];
    rem_mask  = (64'h1 << (sh - 1)) - 64'h1;
    sticky    = ((sig & rem_mask) != 64'h0);
    // Round to nearest, ties to even.
    if (round_bit && (sticky || quot[0])) quot = quot + 64'h1;

    if (quot[24]) begin       // significand carried out of the 24-bit format
      quot = quot >> 1;
      res_ex = res_ex + 1;
    end

    if (quot[23]) begin       // normal result (implicit bit present)
      if (res_ex > 127) return {sign, 8'hFF, 23'h0};  // overflow to infinity
      return {sign, 8'(res_ex + 127), quot[22:0]};
    end
    // subnormal result: biased exponent 0, fraction in units of 2^-149
    return {sign, 8'h0, quot[22:0]};
  endfunction

  // ---------------------------------------------------------------------------
  // Operand decode and arithmetic
  // ---------------------------------------------------------------------------
  function automatic logic [63:0] eval_op(input logic [1:0] op, input logic is_fp32,
                                          input logic [63:0] a, input logic [63:0] b,
                                          input logic [63:0] c);
    real ra, rb, rc, ry;
    ra = is_fp32 ? f32_to_real(a[31:0]) : $bitstoreal(a);
    rb = is_fp32 ? f32_to_real(b[31:0]) : $bitstoreal(b);
    rc = is_fp32 ? f32_to_real(c[31:0]) : $bitstoreal(c);

    unique case (op)
      2'b00:   ry = ra + rb;
      2'b01:   ry = ra - rb;
      2'b10:   ry = ra * rb;
      default: ry = (ra * rb) + rc;  // NOT fused: multiply and add are rounded separately
    endcase

    if (is_fp32) return {32'hFFFF_FFFF, real_to_f32(ry)};
    return $realtobits(ry);
  endfunction

  logic              out_valid_q;
  logic [WIDTH-1:0]  result_q;

  assign ready_o  = ~out_valid_q;
  assign valid_o  = out_valid_q;
  assign result_o = result_q;
  assign status_o = 5'b0;  // no exception flags in the behavioural model

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      out_valid_q <= 1'b0;
      result_q    <= '0;
    end else if (flush_i) begin
      out_valid_q <= 1'b0;
    end else if (valid_i && ready_o) begin
      out_valid_q <= 1'b1;
      result_q    <= eval_op(op_i, fmt_i, a_i, b_i, c_i);
    end else if (out_valid_q && ready_i) begin
      out_valid_q <= 1'b0;
    end
  end

endmodule

`endif  // SXRV_FP_FMA_SV
