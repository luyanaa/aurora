// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Reserved function-unit slot, Phase 1.
//
// The Phase 1 plan keeps the MXU, the permutation unit, the gather/scatter unit and the 2D
// DMA in the instruction map and in the dispatcher, but not in silicon. This module is what
// sits behind those ports for now: it accepts the operation and completes it with
// done.fault = 1 and the instruction word in tval, which is exactly the contract an
// implemented unit would use to report an illegal encoding. The sequencer turns that into a
// precise fault in the cycle of the retire that would have committed it (a single pulse,
// concurrent with commit_valid; there is no earlier cycle in which the fault could be
// delivered without inventing one), so a program that
// reaches Phase 2 territory stops where it should instead of waiting forever or, worse,
// silently doing nothing.
//
// It also means the enumeration is exercised: when the real unit arrives, only the wiring
// in sxrv_core changes, not the queue, the scoreboard or the completion protocol.

`ifndef SXRV_FU_NULL_SV
`define SXRV_FU_NULL_SV

module sxrv_fu_null #(
    parameter bit FAULT_ON_USE = 1'b1
) (
    input  logic                clk_i,
    input  logic                rst_ni,
    input  logic                flush_i,
    input  logic                disp_valid_i,
    output logic                disp_ready_o,
    input  sxrv_pkg::disp_req_t disp_req_i,
    output logic                done_valid_o,
    output sxrv_pkg::done_t     done_o,
    output logic [31:0]         perf_done_o
);

  logic                busy_q;
  logic [sxrv_pkg::IDX_W-1:0] idx_q;
  logic [sxrv_pkg::XID_W-1:0] xid_q;
  logic [31:0]         instr_q;
  logic [31:0]         perf_q;

  assign disp_ready_o = !busy_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      busy_q       <= 1'b0;
      idx_q        <= '0;
      xid_q        <= '0;
      instr_q      <= '0;
      done_valid_o <= 1'b0;
      done_o       <= '0;
      perf_q       <= '0;
    end else begin
      done_valid_o <= 1'b0;
      done_o       <= '0;
      if (flush_i) begin
        busy_q <= 1'b0;
      end else if (disp_valid_i && disp_ready_o) begin
        busy_q       <= 1'b1;
        idx_q        <= disp_req_i.idx;
        xid_q        <= disp_req_i.xid;
        instr_q      <= disp_req_i.instr;
      end else if (busy_q) begin
        busy_q       <= 1'b0;
        done_valid_o <= 1'b1;
        done_o.idx   <= idx_q;
        done_o.xid   <= xid_q;
        done_o.data  <= '0;
        done_o.fault <= FAULT_ON_USE;
        // An unimplemented operation is an illegal instruction (2), not a page fault: the fault
        // channel carries the cause so that the two can never be confused at retirement.
        done_o.cause <= FAULT_ON_USE ? 4'd2 : 4'd0;
        done_o.tval  <= FAULT_ON_USE ? {32'h0, instr_q} : '0;
        perf_q       <= perf_q + 32'd1;
      end
    end
  end

  assign perf_done_o = perf_q;

endmodule

`endif
