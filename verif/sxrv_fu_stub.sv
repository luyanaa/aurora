// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Function-unit stub for sequencer-level verification. Accepts one operation at a
// time, completes it after LAT cycles, and echoes the VIQ slot index in the result so
// the testbench can tell which operation finished.

`ifndef SXRV_FU_STUB_SV
`define SXRV_FU_STUB_SV

module sxrv_fu_stub #(
    parameter int unsigned LAT    = 4,
    parameter logic [7:0]  FU_ID  = 8'h0,
    parameter bit          HOLDS  = 1'b0   // 1 => never accept (back-pressure test)
) (
    input  logic                  clk_i,
    input  logic                  rst_ni,
    input  logic                  hold_i,
    input  logic                  valid_i,
    output logic                  ready_o,
    input  sxrv_pkg::disp_req_t   req_i,
    // Optional sideband values placed in the completion record. The sequencer tests use these to
    // populate result_flags/result_vstart and then prove a reused VIQ slot cannot inherit them.
    input  logic [4:0]            flags_i = 5'd0,
    input  logic [15:0]           vstart_i = 16'd0,
    output logic                  done_valid_o,
    output sxrv_pkg::done_t       done_o
);

  logic                  busy;
  logic [7:0]            countdown;
  logic [sxrv_pkg::IDX_W-1:0] idx_q;
  logic [sxrv_pkg::XID_W-1:0] xid_q;
  logic [63:0]           data_q;

  assign ready_o = !busy && !hold_i && !HOLDS;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      busy         <= 1'b0;
      countdown    <= '0;
      idx_q        <= '0;
      data_q       <= '0;
      done_valid_o <= 1'b0;
      done_o       <= '0;
    end else begin
      done_valid_o <= 1'b0;
      done_o       <= '0;
      if (valid_i && ready_o) begin
        busy      <= 1'b1;
        countdown <= 8'(LAT);
        idx_q     <= req_i.idx;
        xid_q     <= req_i.xid;
        data_q    <= {52'h0, FU_ID, req_i.idx};
      end else if (busy) begin
        if (countdown == 8'd1) begin
          busy         <= 1'b0;
          done_valid_o <= 1'b1;
          done_o.idx   <= idx_q;
          done_o.data  <= data_q;
          done_o.fault <= 1'b0;
          done_o.tval  <= '0;
          done_o.flags <= flags_i;
          done_o.vstart<= vstart_i;
          done_o.xid   <= xid_q;
        end else begin
          countdown <= 8'(countdown - 1'b1);
        end
      end
    end
  end

endmodule

`endif
