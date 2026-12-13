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

module sxrv_fp_macro (
    input  logic        clk_i,
    input  logic        rst_ni,
    input  logic        flush_i,
    input  logic        valid_i,
    output logic        ready_o,
    input  logic [1:0]  op_i,      // 00 add, 01 sub, 10 mul, 11 fused multiply-add
    input  logic        fmt_i,     // 0 = binary64, 1 = binary32 in the low 32 bits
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
      .a_i      (a_i),
      .b_i      (b_i),
      .c_i      (c_i),
      .valid_o  (valid_o),
      .ready_i  (ready_i),
      .result_o (result_o),
      .status_o (status_o)
  );

`else

  // Behavioural path. One operation in flight, two cycles of latency, always ready to
  // accept: the lane FSM is written against a pipelined macro-cell, so accepting in the
  // same cycle keeps the FSM identical for both implementations.
  logic        busy_q;
  logic [63:0] res_q;
  logic        valid_q;

  assign ready_o  = !busy_q;
  assign valid_o  = valid_q;
  assign result_o = res_q;
  assign status_o = 5'b0;   // no flag modelling here: the fused path carries the real one

  // Host double precision. binary32 inputs are widened exactly (every binary32 is a
  // binary64), computed in binary64 and narrowed on the way out, which reproduces the
  // binary32 result of add/sub/mul for finite values but not the flag semantics.
  function automatic real to_real(input logic fmt, input logic [63:0] bits);
    if (fmt) return $bitstoreal({32'h0, bits[31:0]});
    else     return $bitstoreal(bits);
  endfunction

  function automatic logic [63:0] from_real(input logic fmt, input real value);
    if (fmt) return {32'h0, $realtobits(value)[31:0]};
    else     return $realtobits(value);
  endfunction

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      busy_q  <= 1'b0;
      valid_q <= 1'b0;
      res_q   <= '0;
    end else if (flush_i) begin
      busy_q  <= 1'b0;
      valid_q <= 1'b0;
    end else begin
      valid_q <= 1'b0;
      if (valid_i && ready_o) begin
        busy_q <= 1'b1;
        unique case (op_i)
          2'b00:   res_q <= from_real(fmt_i, to_real(fmt_i, a_i) + to_real(fmt_i, b_i));
          2'b01:   res_q <= from_real(fmt_i, to_real(fmt_i, a_i) - to_real(fmt_i, b_i));
          2'b10:   res_q <= from_real(fmt_i, to_real(fmt_i, a_i) * to_real(fmt_i, b_i));
          default: res_q <= from_real(fmt_i,
                                      to_real(fmt_i, a_i) * to_real(fmt_i, b_i)
                                      + to_real(fmt_i, c_i));
        endcase
      end else if (busy_q && ready_i) begin
        busy_q  <= 1'b0;
        valid_q <= 1'b1;
      end
    end
  end

`endif

endmodule

`endif
