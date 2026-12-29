// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// One-entry mask cache for the VFU v0 prefetch path.
//
// The entry holds the full 256-byte mask window (2048 bits), tagged by the physical
// register identifier of v0, the element-width shift that selected the packed mask
// window, and an 8-bit version. A global epoch increments on every fill and every
// invalidation; the stored version is the epoch at fill time, so a stale or recycled
// tag can never match.
//
// Invalidation is explicit on:
//   * release of the cached physical register (free_valid_i / free_pr_i);
//   * reuse/allocation of the cached physical register (alloc_valid_i / alloc_pr_i);
//   * exception recovery / kill (flush_i).
//
// A lookup in the same cycle as an invalidation cannot hit the entry being dropped,
// and a fill into a register that is being released or reused in the same cycle is
// discarded. The cache is deliberately one entry: the target configuration's
// worst-case mask is already 2048 bits, so a 256-byte data budget buys one full mask
// (or the current smaller configuration's prefix). Consecutive instructions using
// the same physical v0 and SEW hit; a different v0 or width misses and refills.

`ifndef SXRV_MASK_CACHE_SV
`define SXRV_MASK_CACHE_SV

module sxrv_mask_cache #(
    parameter int unsigned DATA_BITS = 2048,
    parameter int unsigned PR_BITS   = sxrv_pkg::PR_BITS,
    parameter int unsigned EPG_BITS  = 2,
    parameter int unsigned VER_BITS  = 8
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    input  logic                    flush_i,
    // Physical-register release/reuse invalidation.
    input  logic                    free_valid_i,
    input  logic [PR_BITS-1:0]      free_pr_i,
    input  logic                    alloc_valid_i,
    input  logic [PR_BITS-1:0]      alloc_pr_i,
    // Lookup request.
    input  logic [PR_BITS-1:0]      req_pr_i,
    input  logic [EPG_BITS-1:0]     req_epg_i,
    output logic                    hit_o,
    output logic [DATA_BITS-1:0]    data_o,
    // Fill from the VFU v0 prefetch path.
    input  logic                    fill_valid_i,
    input  logic [PR_BITS-1:0]      fill_pr_i,
    input  logic [EPG_BITS-1:0]     fill_epg_i,
    input  logic [DATA_BITS-1:0]    fill_data_i,
    // Pulse when a valid entry is invalidated (or a same-cycle fill is rejected).
    output logic                    inval_o
);

  logic                    valid_q;
  logic [PR_BITS-1:0]      tag_pr_q;
  logic [EPG_BITS-1:0]     tag_epg_q;
  logic [VER_BITS-1:0]     tag_ver_q;
  logic [VER_BITS-1:0]     epoch_q;
  logic [DATA_BITS-1:0]    data_q;

  logic inv_free, inv_alloc, inv_cur;
  logic fill_free, fill_alloc, inv_fill;
  logic flush_inval;

  // An entry is dropped when the physical register it names is released or reused.
  assign inv_free  = free_valid_i  && valid_q && (tag_pr_q == free_pr_i);
  assign inv_alloc = alloc_valid_i && valid_q && (tag_pr_q == alloc_pr_i);
  assign inv_cur   = inv_free || inv_alloc;

  // A fill for a register released/reused in the same cycle is not installed.
  assign fill_free  = free_valid_i  && fill_valid_i && (fill_pr_i == free_pr_i);
  assign fill_alloc = alloc_valid_i && fill_valid_i && (fill_pr_i == alloc_pr_i);
  assign inv_fill   = fill_free || fill_alloc;

  assign flush_inval = flush_i && valid_q;
  assign inval_o     = inv_cur || inv_fill || flush_inval;

  // A same-cycle invalidation or flush must not produce a hit: the caller would
  // otherwise consume the entry on the edge that drops or replaces it.
  assign hit_o = valid_q && (tag_pr_q == req_pr_i) && (tag_epg_q == req_epg_i) &&
                 (tag_ver_q == epoch_q) && !flush_i && !inv_cur;
  assign data_o = data_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      valid_q   <= 1'b0;
      tag_pr_q  <= '0;
      tag_epg_q <= '0;
      tag_ver_q <= '0;
      epoch_q   <= '0;
      data_q    <= '0;
    end else if (flush_i) begin
      valid_q <= 1'b0;
      epoch_q <= epoch_q + 1'b1;
    end else if (fill_valid_i) begin
      epoch_q <= epoch_q + 1'b1;
      if (inv_fill) begin
        // The register is disappearing on the same edge; leave no row behind.
        valid_q <= 1'b0;
      end else begin
        valid_q   <= 1'b1;
        tag_pr_q  <= fill_pr_i;
        tag_epg_q <= fill_epg_i;
        tag_ver_q <= epoch_q + 1'b1;
        data_q    <= fill_data_i;
      end
    end else if (inv_cur) begin
      valid_q <= 1'b0;
      epoch_q <= epoch_q + 1'b1;
    end
  end

endmodule

`endif
