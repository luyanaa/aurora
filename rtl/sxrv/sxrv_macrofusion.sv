// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// addi + bne macro-fusion, inserted between the instruction queue output and the
// decode stage. One fused micro-operation performs "advance the induction variable and
// compare it", removing one scalar issue slot per strip in every short-vector loop.
//
// The pair is consumed atomically: if the second instruction is not present, the addi
// issues normally. No architectural state is added, so a flush needs no recovery beyond
// discarding both entries, which the front end already does.

`ifndef SXRV_MACROFUSION_SV
`define SXRV_MACROFUSION_SV

module sxrv_macrofusion (
    // Two consecutive instructions from the queue
    input  logic        i0_valid_i,
    input  logic        i1_valid_i,
    input  logic [31:0] i0_i,
    input  logic [31:0] i1_i,
    // Result
    output logic        fused_valid_o,
    output logic [31:0] fused_i0_o,
    output logic [31:0] fused_i1_o,
    output logic        consume_two_o
);

  logic [6:0] opc0, opc1;
  logic [2:0] f3_0, f3_1;
  logic [4:0] rd0, rs1_0, rs1_1, rs2_1;
  logic [11:0] imm0;
  logic [12:0] imm1;

  assign opc0   = i0_i[6:0];
  assign opc1   = i1_i[6:0];
  assign f3_0   = i0_i[14:12];
  assign f3_1   = i1_i[14:12];
  assign rd0    = i0_i[11:7];
  assign rs1_0  = i0_i[19:15];
  assign rs1_1  = i1_i[19:15];
  assign rs2_1  = i1_i[24:20];
  assign imm0   = i0_i[31:20];
  assign imm1   = {i1_i[31], i1_i[7], i1_i[30:25], i1_i[11:8], 1'b0};

  // addi rd, rd, imm  (OP-IMM, funct3=000, nonzero immediate)
  logic addi_ok;
  // bne rd, rs2, off  (BRANCH, funct3=001)
  logic bne_ok;

  assign addi_ok = (opc0 == 7'b0010011) && (f3_0 == 3'b000) &&
                   (rd0 == rs1_0) && (imm0 != 12'd0);
  assign bne_ok  = (opc1 == 7'b1100011) && (f3_1 == 3'b001) &&
                   (rs1_1 == rd0) && (rs2_1 != rd0) && (imm1 != 13'd0);

  assign fused_valid_o = i0_valid_i && i1_valid_i && addi_ok && bne_ok;
  assign fused_i0_o    = i0_i;
  assign fused_i1_o    = i1_i;
  assign consume_two_o = fused_valid_o;

  // Both instructions are forwarded unchanged; the consumer (execute stage) treats the
  // pair as one operation. Keeping the encodings intact means a flush, a trap or a
  // debug exception can still report the original PCs.

endmodule

`endif
