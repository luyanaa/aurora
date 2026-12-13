// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Four-entry speculative (vtype, vl) shadow behind vsetvli.
//
// In stock CVA6 the setting reaches the vector unit through a CSR serialisation, which
// stalls fetch for several cycles. Four entries cover the handful of distinct
// vtype/AVL combinations an inner loop actually uses, so vsetvli resolves in one cycle
// and rides the CV-X-IF sideband with the next vector instruction. A branch mispredict
// flushes the entries along with the rest of the front end.

`ifndef SXRV_VTYPE_CACHE_SV
`define SXRV_VTYPE_CACHE_SV

module sxrv_vtype_cache #(
    parameter int unsigned ENTRIES = 4
) (
    input  logic        clk_i,
    input  logic        rst_ni,
    input  logic        flush_i,
    // Lookup (combinational)
    input  logic        lookup_valid_i,
    input  logic [10:0] vtype_i,
    input  logic [4:0]  avl_imm_i,     // AVL when it is an immediate; 0 for register AVL
    output logic        hit_o,
    output logic [63:0] vl_o,
    output logic [10:0] vtype_o,
    // Fill from the CSR path
    input  logic        fill_valid_i,
    input  logic [10:0] fill_vtype_i,
    input  logic [4:0]  fill_avl_i,
    input  logic [63:0] fill_vl_i,
    // Status
    output logic [7:0]  perf_hit_o,
    output logic [7:0]  perf_miss_o
);

  logic [10:0] tag_vtype [ENTRIES];
  logic [4:0]  tag_avl   [ENTRIES];
  logic [63:0] data_vl   [ENTRIES];
  logic        entry_valid [ENTRIES];
  logic [1:0]  repl;

  logic [ENTRIES-1:0] match;

  always_comb begin
    for (int unsigned i = 0; i < ENTRIES; i++) begin
      match[i] = entry_valid[i] && (tag_vtype[i] == vtype_i) && (tag_avl[i] == avl_imm_i);
    end
    hit_o   = lookup_valid_i && (|match);
    vl_o    = '0;
    vtype_o = vtype_i;
    for (int unsigned i = 0; i < ENTRIES; i++) begin
      if (match[i]) vl_o = data_vl[i];
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      repl        <= '0;
      perf_hit_o  <= '0;
      perf_miss_o <= '0;
      for (int unsigned i = 0; i < ENTRIES; i++) begin
        entry_valid[i] <= 1'b0;
        tag_vtype[i]   <= '0;
        tag_avl[i]     <= '0;
        data_vl[i]     <= '0;
      end
    end else if (flush_i) begin
      for (int unsigned i = 0; i < ENTRIES; i++) entry_valid[i] <= 1'b0;
    end else begin
      if (lookup_valid_i) begin
        if (hit_o) perf_hit_o  <= perf_hit_o + 8'd1;
        else       perf_miss_o <= perf_miss_o + 8'd1;
      end
      if (fill_valid_i) begin
        entry_valid[repl] <= 1'b1;
        tag_vtype[repl]   <= fill_vtype_i;
        tag_avl[repl]     <= fill_avl_i;
        data_vl[repl]     <= fill_vl_i;
        repl              <= 2'(repl + 1'b1);
      end
    end
  end

endmodule

`endif
