// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Store-buffer drain gate for vector memory operations.
//
// A vector load or 2D DMA that reads a location a scalar store has produced but not yet
// drained would observe stale data. Rather than a per-element CAM against the store
// buffer, the gate drains at most eight entries before releasing the vector operation.
// Eight is the store buffer depth at which the drain latency is a few cycles and stops
// being visible against a vector access.

`ifndef SXRV_STORE_GATE_SV
`define SXRV_STORE_GATE_SV

module sxrv_store_gate (
    input  logic       clk_i,
    input  logic       rst_ni,
    input  logic       flush_i,
    // A vector memory operation wants to issue
    input  logic       vec_mem_req_i,
    // Store buffer occupancy
    input  logic [3:0] sb_entries_i,
    // Control
    output logic       release_o,
    output logic       drain_o,
    output logic [3:0] drained_o,
    output logic       perf_stall_o
);

  typedef enum logic [1:0] {G_IDLE, G_DRAIN, G_RELEASE} gate_e;
  gate_e state, state_n;

  logic [3:0] drained;
  logic       stalled;

  always_comb begin
    state_n = state;
    unique case (state)
      G_IDLE:    if (vec_mem_req_i && (sb_entries_i != 4'd0)) state_n = G_DRAIN;
      G_DRAIN:   if ((sb_entries_i == 4'd0) || (drained == 4'd8)) state_n = G_RELEASE;
      G_RELEASE: state_n = G_IDLE;
      default:   state_n = G_IDLE;
    endcase
    if (flush_i) state_n = G_IDLE;
  end

  assign release_o = (state == G_IDLE) && !(vec_mem_req_i && (sb_entries_i != 4'd0)) ||
                     (state == G_RELEASE);
  assign drain_o   = (state == G_DRAIN);
  assign drained_o = drained;
  assign perf_stall_o = stalled;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state   <= G_IDLE;
      drained <= '0;
      stalled <= 1'b0;
    end else begin
      state <= state_n;
      if (state == G_IDLE) begin
        drained <= '0;
        stalled <= vec_mem_req_i && (sb_entries_i != 4'd0);
      end
      if (state == G_DRAIN && sb_entries_i != 4'd0 && drained != 4'd8)
        drained <= 4'(drained + 1'b1);
    end
  end

endmodule

`endif
