// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// FP macro-cell for one lane: a stable port list over two implementations.
//
//   SXRV_USE_CVFPU defined   -> sxrv_fp_fma, the cvfpu (fpnew_top) wrapper: correctly
//                               rounded IEEE-754 binary64/32 add, sub, mul and fused mul-add.
//   not defined              -> arithmetic on Verilog `real`, i.e. the host's double
//                               precision. Adequate for the integer-lane smoke tests and for
//                               bring-up on a machine where the cvfpu submodule is not
//                               initialised, but NOT equivalent: `real` rounds multiply and
//                               add separately, so a fused operation differs in the last bit
//                               whenever it is inexact. Anything that asserts fused-rounding
//                               behaviour must run with SXRV_USE_CVFPU.
//
// The lane instantiates this module and never the two implementations, so the choice is one
// `+define+` on the Verilator command line and never an edit to the datapath.

`ifndef SXRV_FP_MACRO_SV
`define SXRV_FP_MACRO_SV

module sxrv_fp_macro #(
    // Issue-to-result latency of the behavioural model, in cycles. The cvfpu path has its own,
    // which is why the lane never assumes a number: it back-pressures on its own result queue.
    parameter int unsigned LATENCY = 3
) (
    input  logic        clk_i,
    input  logic        rst_ni,
    input  logic        flush_i,
    input  logic        valid_i,
    output logic        ready_o,
    input  logic [1:0]  op_i,      // 00 add, 01 sub, 10 mul, 11 fused multiply-add
    input  logic        fmt_i,     // 0 = binary64, 1 = binary32 in the low 32 bits
    input  logic [2:0]  rm_i,      // RISC-V frm; only the cvfpu path can honour it
    input  logic [63:0] a_i,
    input  logic [63:0] b_i,
    input  logic [63:0] c_i,
    output logic        valid_o,
    input  logic        ready_i,
    output logic [63:0] result_o,
    output logic [4:0]  status_o   // {NV, DZ, OF, UF, NX}
);

`ifdef SXRV_USE_CVFPU

  // Correctly rounded path. The wrapper fixes the feature set and the rounding mode; see
  // rtl/sxrv/sxrv_fp_fma.sv and rtl/sxrv/cvfpu_filelist.f.
  sxrv_fp_fma u_fp (
      .clk_i    (clk_i),
      .rst_ni   (rst_ni),
      .flush_i  (flush_i),
      .valid_i  (valid_i),
      .ready_o  (ready_o),
      .op_i     (op_i),
      .fmt_i    (fmt_i),
      .rm_i     (rm_i),
      .a_i      (a_i),
      .b_i      (b_i),
      .c_i      (c_i),
      .valid_o  (valid_o),
      .ready_i  (ready_i),
      .result_o (result_o),
      .status_o (status_o)
  );

`else

  // Behavioural path: one operation *per cycle*, LATENCY cycles behind. This is the model the
  // lane is written against, and it used to accept one operation every second cycle, which put a
  // hard floor of two cycles per element on every FP vector operation. A pipelined model is both
  // closer to the cvfpu macro and cheaper to reason about: `ready_o` no longer depends on state.
  //
  // Host double precision. binary32 inputs are widened exactly (every binary32 is a binary64),
  // computed in binary64 and narrowed on the way out, which reproduces the binary32 result of
  // add/sub/mul for finite values but not the flag semantics.
  function automatic real to_real(input logic fmt, input logic [63:0] bits);
    if (fmt) return $bitstoreal({32'h0, bits[31:0]});
    else     return $bitstoreal(bits);
  endfunction

  function automatic logic [63:0] from_real(input logic fmt, input real value);
    if (fmt) return {32'h0, $realtobits(value)[31:0]};
    else     return $realtobits(value);
  endfunction

  function automatic logic [63:0] compute(input logic [1:0] op,
                                          input logic fmt,
                                          input logic [63:0] a,
                                          input logic [63:0] b,
                                          input logic [63:0] c);
    unique case (op)
      2'b00:   compute = from_real(fmt, to_real(fmt, a) + to_real(fmt, b));
      2'b01:   compute = from_real(fmt, to_real(fmt, a) - to_real(fmt, b));
      2'b10:   compute = from_real(fmt, to_real(fmt, a) * to_real(fmt, b));
      default: compute = from_real(fmt,
                                   to_real(fmt, a) * to_real(fmt, b) + to_real(fmt, c));
    endcase
  endfunction

  // Always ready: the pipe accepts an operation every cycle. The lane protects itself with a
  // result queue rather than by asking the macro to stall.
  assign ready_o  = 1'b1;
  assign valid_o  = vld_q[LATENCY-1];
  assign result_o = res_q[LATENCY-1];
  assign status_o = 5'b0;   // no flag modelling here: the fused path carries the real one

  logic [LATENCY-1:0]       vld_q;
  logic [LATENCY-1:0][63:0] res_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      vld_q <= '0;
      res_q <= '0;
    end else if (flush_i) begin
      vld_q <= '0;
    end else begin
      vld_q           <= {vld_q[LATENCY-2:0], valid_i};
      res_q[0]        <= compute(op_i, fmt_i, a_i, b_i, c_i);
      for (int unsigned k = 1; k < LATENCY; k++) res_q[k] <= res_q[k-1];
    end
  end

  initial begin
    if (LATENCY < 1) $fatal(1, "sxrv_fp_macro: LATENCY must be at least one cycle");
  end

`endif

endmodule

`endif
