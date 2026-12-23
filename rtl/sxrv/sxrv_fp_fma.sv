// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// SX-RV floating-point FMA for one lane: an integration wrapper around ETH Zurich's
// cvfpu (FPnew) `fpnew_top`, restricted to FP64, FP32, FP16 and BF16 (FP16ALT)
// fused multiply-add (add / sub / mul / fma).  Division, square root, non-compute
// and conversion operation groups are *disabled* at elaboration time through a
// locked fpnew_pkg::fpu_implementation_t, so no div/sqrt, no noncomp/classify and
// no casting hardware is generated.  Vectorial (SIMD) support is enabled so one
// 64-bit granule carries two packed binary32, four packed binary16 or four packed
// bfloat16 elements.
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
// Format encoding (fmt_i, 3 bits)
// -------------------------------
//   0 : FP64, a_i/b_i/c_i are IEEE-754 binary64 patterns.
//   1 : FP32, the value is in the low 32 bits of a_i/b_i/c_i.  The upper 32 bits
//       are forced to all ones (RISC-V NaN-boxing) so that fpnew's NaN-box check
//       does not classify the operand as a NaN.
//   2 : two packed binary32, one per half.  fpnew is elaborated with vectors
//       enabled, so a 64-bit datapath holds two binary32 lanes; the operation is
//       issued with vectorial_op_i high, which also *disables* the NaN-box check
//       (fpnew_top forces is_boxed when vectorial), so the halves go in verbatim.
//       One such operation retires two elements of a SEW-32 vector.
//   3 : four packed binary16 (FP16), one per 16-bit lane.  Vectorial; retires
//       four elements of a SEW-16 vector.
//   4 : four packed bfloat16 (FP16ALT), one per 16-bit lane.  Vectorial; retires
//       four elements of a SEW-16 altfmt vector.
//
// status_o is the fpnew status vector, {NV, DZ, OF, UF, NX} (status_o[0] = NX,
// status_o[4] = NV).  Rounding is hard-wired to round-to-nearest-even.

`ifndef SXRV_FP_FMA_SV
`define SXRV_FP_FMA_SV

module sxrv_fp_fma #(
    parameter int unsigned WIDTH     = 64,
    // Pipeline registers inside fpnew's ADDMUL unit. 0 is the combinational configuration this file
    // shipped with (one result per cycle, no latency); a real 1.6 GHz FP64 unit needs 1-3, and the
    // *admission rule* has to change with it - see the credit note below the FIFO declarations.
    parameter int unsigned PIPE_REGS = 0,
    // Output register stages in this wrapper, 0-3. fpnew is combinational in the configuration above,
    // so a multi-cycle FP64 latency has to live here. The credit rule counts these stages, which is
    // what makes 0 and 2 the same code path with a different number in it (reports/15 section 15.80).
    parameter int unsigned OUT_STAGES = 0
) (
    input  logic                clk_i,
    input  logic                rst_ni,
    input  logic                flush_i,
    input  logic                valid_i,
    output logic                ready_o,
    input  logic [1:0]          op_i,       // 00 add, 01 sub, 10 mul, 11 fused multiply-add
    input  logic [2:0]          fmt_i,      // 0 FP64, 1 FP32, 2 2xFP32, 3 4xFP16, 4 4xBF16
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
      EnableVectors: 1'b1,       // two binary32 lanes per 64-bit word, see fmt_i = 2
      EnableNanBox:  1'b1,       // RISC-V NaN-boxing check (handled below)
      FpFmtMask:     5'b11101,   // FP64, FP32, FP16 and FP16ALT (BF16); FP8 off
      IntFmtMask:    4'b0000     // no integer formats: CONV is disabled
  };

  localparam fpnew_pkg::fpu_implementation_t FPU_IMPL = '{
      // A flat nested default, which reports/15 section 15.80 measured to be *elided*: PIPE_REGS = 2
      // left the accept-to-result latency at one cycle. Written out per operation group it does reach
      // fpnew - and then this simulator refuses the unit (BLKANDNBLK on fpnew_fma_multi's input
      // registers, Verilator 5.032), so a latency inside fpnew cannot be measured here at all. That is
      // why the pipeline below is in this wrapper instead: OUT_STAGES is simulatable, synthesizable and
      // inside the credit rule; PIPE_REGS is kept for a flow that can elaborate fpnew's own registers.
      PipeRegs: '{default: PIPE_REGS},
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
  // Elements per 64-bit word: one binary64, or two binary32 once vectors are enabled. fpnew
  // derives the same number itself (`max_num_lanes = Width / min_fp_width`), and it sizes
  // simd_mask_i from it, so the two must agree or the port width is wrong.
  localparam int unsigned NUM_LANES = fpnew_pkg::max_num_lanes(WIDTH, FPU_FEATURES.FpFmtMask, 1'b1);

  // Formats 2, 3 and 4 are packed vectorial operations; 0 and 1 are scalar.  Packed operands
  // are passed through untouched: every lane is a live element, and fpnew skips the NaN-box
  // check entirely when vectorial_op_i is high.
  logic is_vectorial;
  assign is_vectorial = (fmt_i >= 3'd2);

  function automatic logic [WIDTH-1:0] nan_box(input logic [63:0] value, input logic is_fp32);
    nan_box = is_fp32 ? {32'hFFFF_FFFF, value[31:0]} : value;
  endfunction

  function automatic logic [WIDTH-1:0] opnd(input logic [63:0] value, input logic is_fp32);
    opnd = (is_vectorial || !is_fp32) ? value : nan_box(value, is_fp32);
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
    // fpnew's ADDMUL selects the arithmetic from src_fmt and the lane count from the
    // configured format mask; scalar FP32 still gets NaN-boxed, packed formats never are.
    unique case (fmt_i)
      3'd0:    fpu_fmt = fpnew_pkg::FP64;
      3'd3:    fpu_fmt = fpnew_pkg::FP16;
      3'd4:    fpu_fmt = fpnew_pkg::FP16ALT;
      default: fpu_fmt = fpnew_pkg::FP32;
    endcase
    fpu_operands = '{default: '0};
    unique case (op_i)
      2'b00: begin  // a + b : first addend in operands[1], second in operands[2]
        fpu_op      = fpnew_pkg::ADD;
        fpu_operands = {opnd(b_i, fmt_i == 3'd1), opnd(a_i, fmt_i == 3'd1),
                        opnd(a_i, fmt_i == 3'd1)};
      end
      2'b01: begin  // a - b : ADD with the addend sign inverted (fpnew's SUB encoding)
        fpu_op      = fpnew_pkg::ADD;
        fpu_op_mod  = 1'b1;
        fpu_operands = {opnd(b_i, fmt_i == 3'd1), opnd(a_i, fmt_i == 3'd1),
                        opnd(a_i, fmt_i == 3'd1)};
      end
      2'b10: begin  // a * b : addend unused, tied to a boxed zero
        fpu_op      = fpnew_pkg::MUL;
        fpu_operands = {opnd(ZERO64, fmt_i == 3'd1), opnd(b_i, fmt_i == 3'd1),
                        opnd(a_i, fmt_i == 3'd1)};
      end
      default: begin  // 2'b11: a * b + c
        fpu_op      = fpnew_pkg::FMADD;
        fpu_operands = {opnd(c_i, fmt_i == 3'd1), opnd(b_i, fmt_i == 3'd1),
                        opnd(a_i, fmt_i == 3'd1)};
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

  // Enable the SIMD mask and select the lanes the requested format actually uses:
  // FP64 uses lane 0, scalar/packed FP32 uses lanes 0..1, and packed FP16/BF16 uses
  // all four 16-bit lanes.  Without this the wider formats leave the upper lanes
  // unmasked; those lanes are not part of the result but their status word would be
  // ORed into status_o (the L23 regression caught exactly that).
  logic [NUM_LANES-1:0] fpu_lane_mask;
  always_comb begin
    fpu_lane_mask = '0;
    unique case (fmt_i)
      3'd0:    fpu_lane_mask[0] = 1'b1;
      3'd1, 3'd2: begin
        fpu_lane_mask[0] = 1'b1;
        fpu_lane_mask[1] = 1'b1;
      end
      default: fpu_lane_mask = '1;
    endcase
  end

  fpnew_top #(
      .Features       (FPU_FEATURES),
      .Implementation (FPU_IMPL),
      .DivSqrtSel     (fpnew_pkg::PULP),  // inert: DIVSQRT is DISABLED
      .TagType        (logic),
      .TrueSIMDClass  (0),
      .EnableSIMDMask (1)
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
      .vectorial_op_i(is_vectorial),
      .tag_i         (1'b0),
      .simd_mask_i   (fpu_lane_mask), // lanes belonging to the selected format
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

  // ---------------------------------------------------------------------------
  // Output pipeline
  //
  // fpnew is combinational here, so the only place a multi-cycle FP64 latency can live is between its
  // result and the output FIFO. Each stage is one register holding a valid, a result and a status word;
  // OUT_STAGES = 0 is a plain wire and is the configuration everything before reports/15 section 15.80
  // was measured on. The FIFO consumes the last stage, and the credit below counts accept-to-FIFO
  // rather than accept-to-result, which is why the rule does not change with the depth.
  // ---------------------------------------------------------------------------
  localparam int unsigned OUT_MAX = (OUT_STAGES > 3) ? 3 : OUT_STAGES;

  logic               stage_valid;
  logic [WIDTH-1:0]   stage_result;
  logic [4:0]         stage_status;

  if (OUT_MAX == 0) begin : gen_no_stages
    assign stage_valid  = fpu_out_valid;
    assign stage_result = fpu_result;
    assign stage_status = {fpu_status.NV, fpu_status.DZ, fpu_status.OF,
                           fpu_status.UF, fpu_status.NX};
  end else begin : gen_stages
    logic [OUT_MAX-1:0]             stg_vld_q;
    logic [OUT_MAX-1:0][WIDTH-1:0]  stg_res_q;
    logic [OUT_MAX-1:0][4:0]        stg_sts_q;

    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni) begin
        stg_vld_q <= '0;
      end else if (flush_i) begin
        stg_vld_q <= '0;
      end else begin
        stg_vld_q[0] <= fpu_out_valid;
        for (int unsigned k = 1; k < OUT_MAX; k++) stg_vld_q[k] <= stg_vld_q[k-1];
      end
    end

    // Data has no reset: a stage is only read when its valid bit says so.
    always_ff @(posedge clk_i) begin
      stg_res_q[0] <= fpu_result;
      stg_sts_q[0] <= {fpu_status.NV, fpu_status.DZ, fpu_status.OF,
                       fpu_status.UF, fpu_status.NX};
      for (int unsigned k = 1; k < OUT_MAX; k++) begin
        stg_res_q[k] <= stg_res_q[k-1];
        stg_sts_q[k] <= stg_sts_q[k-1];
      end
    end

    assign stage_valid  = stg_vld_q[OUT_MAX-1];
    assign stage_result = stg_res_q[OUT_MAX-1];
    assign stage_status = stg_sts_q[OUT_MAX-1];
  end

  assign fifo_full  = (fifo_cnt_q == (FW+1)'(FIFO_DEPTH));
  assign fifo_empty = (fifo_cnt_q == '0);
  // The credit guarantees room, so the last stage is always taken; `!fifo_full` is kept as the safety
  // net it always was and is asserted against below.
  assign fifo_push  = stage_valid && !fifo_full;
  assign fifo_pop   = out_valid_q && ready_i;

  // Admission is a credit, not an occupancy test.
  //
  // While PIPE_REGS = 0 the result of an accepted operation arrives in the same cycle, so "the FIFO is
  // not full" is the whole condition. The moment fpnew has registers, an accepted operation is in
  // flight for PIPE_REGS cycles with nothing in the FIFO to account for it - and a producer that keeps
  // presenting operations because the FIFO is not full overruns it on the cycle the results land.
  // The rule is the one Little's law gives: whatever is in the FIFO plus whatever is in the pipe must
  // stay inside the buffer, queued + in flight <= depth. inflight_q counts exactly that interval,
  // incremented by an accept and decremented by a result.
  logic [FW:0]        inflight_q;
  logic               fpu_in_fire;
  int unsigned        fpu_credit_used;

  assign fpu_in_fire = fpu_in_valid && fpu_in_ready;

  // In flight means accepted and not yet in the FIFO, so a result arriving from the output stages ends
  // it. With OUT_STAGES = 0 that is the same cycle as the result, which is the case every earlier
  // number was measured in.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)        inflight_q <= '0;
    else if (flush_i)   inflight_q <= '0;
    else                inflight_q <= inflight_q + (FW+1)'(fpu_in_fire) - (FW+1)'(fifo_push);
  end

  // Ready only depends on our own state, never on ready_i: an accepted operation can always be
  // parked, so the producer never sees a stall that depends on the consumer's timing. The invariant
  // the credit keeps is stated here as well, because a simulation that only measures the outside of
  // the block cannot see a credit that is off by one.
  assign fpu_credit_used = int'(fifo_cnt_q) + int'(inflight_q);
  assign ready_o         = fpu_credit_used < FIFO_DEPTH;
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
        fifo_data_q[fifo_wr_q]   <= stage_result;
        fifo_status_q[fifo_wr_q] <= stage_status;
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
  // fpnew has no internal pipeline registers in this configuration, so it can never refuse an operation
  // the wrapper has accepted. (fpnew's busy_o means "valid data in flight", it is high *during* the
  // operation, hence only used for reporting.) The result check is on the *last* output stage, not on
  // fpnew's own port: with OUT_STAGES > 0 the result is several cycles away from the FIFO by then.
  always_ff @(posedge clk_i) begin
    if (rst_ni && fpu_in_valid && !fpu_in_ready)
      $error("sxrv_fp_fma: fpnew_top refused an accepted operation (busy=%b)", fpu_busy);
    if (rst_ni && !flush_i && stage_valid && !fifo_push)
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
//   * packed FP32 (fmt_i = 2) is two such double-rounded binary32 operations;
//   * packed FP16/BF16 (fmt_i = 3/4) uses the package's RNE binary16/bfloat16
//     packers over host double arithmetic;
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
    input  logic [2:0]          fmt_i,      // 0 FP64, 1 FP32, 2 2xFP32, 3 4xFP16, 4 4xBF16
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
  // Operand decode and arithmetic
  // ---------------------------------------------------------------------------
  function automatic logic [63:0] eval_op(input logic [1:0] op, input logic is_fp32,
                                          input logic [63:0] a, input logic [63:0] b,
                                          input logic [63:0] c);
    // is_fp32 selects binary32 arithmetic for a single element carried in the low half.
    real ra, rb, rc, ry;
    ra = is_fp32 ? sxrv_pkg::sxrv_f32_to_real(a[31:0]) : $bitstoreal(a);
    rb = is_fp32 ? sxrv_pkg::sxrv_f32_to_real(b[31:0]) : $bitstoreal(b);
    rc = is_fp32 ? sxrv_pkg::sxrv_f32_to_real(c[31:0]) : $bitstoreal(c);

    unique case (op)
      2'b00:   ry = ra + rb;
      2'b01:   ry = ra - rb;
      2'b10:   ry = ra * rb;
      default: ry = (ra * rb) + rc;  // NOT fused: multiply and add are rounded separately
    endcase

    if (is_fp32) return {32'hFFFF_FFFF, sxrv_pkg::sxrv_real_to_f32(ry)};
    return $realtobits(ry);
  endfunction

  // Packed binary32: two independent binary32 operations, one per half, no NaN-boxing.
  function automatic logic [63:0] eval_packed(input logic [1:0] op,
                                              input logic [63:0] a, input logic [63:0] b,
                                              input logic [63:0] c);
    logic [63:0] lo, hi;
    lo = eval_op(op, 1'b1, a,                  b,                  c);
    hi = eval_op(op, 1'b1, {32'h0, a[63:32]}, {32'h0, b[63:32]}, {32'h0, c[63:32]});
    return {hi[31:0], lo[31:0]};
  endfunction

  // Four packed 16-bit lanes: binary16 (fmt 3) or bfloat16 (fmt 4).
  function automatic logic [15:0] eval_half(input logic [1:0] op, input logic is_bf16,
                                            input logic [15:0] a, input logic [15:0] b,
                                            input logic [15:0] c);
    real ra, rb, rc, ry;
    begin
      ra = is_bf16 ? sxrv_pkg::sxrv_bf16_to_real(a) : sxrv_pkg::sxrv_f16_to_real(a);
      rb = is_bf16 ? sxrv_pkg::sxrv_bf16_to_real(b) : sxrv_pkg::sxrv_f16_to_real(b);
      rc = is_bf16 ? sxrv_pkg::sxrv_bf16_to_real(c) : sxrv_pkg::sxrv_f16_to_real(c);
      unique case (op)
        2'b00:   ry = ra + rb;
        2'b01:   ry = ra - rb;
        2'b10:   ry = ra * rb;
        default: ry = (ra * rb) + rc;
      endcase
      return is_bf16 ? sxrv_pkg::sxrv_real_to_bf16(ry) : sxrv_pkg::sxrv_real_to_f16(ry);
    end
  endfunction

  function automatic logic [63:0] eval_packed16(input logic [1:0] op, input logic is_bf16,
                                                input logic [63:0] a, input logic [63:0] b,
                                                input logic [63:0] c);
    logic [63:0] r;
    begin
      r = 64'd0;
      for (int unsigned k = 0; k < 4; k++)
        r[k*16 +: 16] = eval_half(op, is_bf16, a[k*16 +: 16], b[k*16 +: 16], c[k*16 +: 16]);
      return r;
    end
  endfunction

  function automatic logic [63:0] eval_any(input logic [1:0] op, input logic [2:0] fmt,
                                           input logic [63:0] a, input logic [63:0] b,
                                           input logic [63:0] c);
    unique case (fmt)
      3'd2:    return eval_packed(op, a, b, c);
      3'd3:    return eval_packed16(op, 1'b0, a, b, c);
      3'd4:    return eval_packed16(op, 1'b1, a, b, c);
      default: return eval_op(op, fmt != 3'd0, a, b, c);
    endcase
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
      result_q    <= eval_any(op_i, fmt_i, a_i, b_i, c_i);
    end else if (out_valid_q && ready_i) begin
      out_valid_q <= 1'b0;
    end
  end

endmodule

`endif  // SXRV_FP_FMA_SV
