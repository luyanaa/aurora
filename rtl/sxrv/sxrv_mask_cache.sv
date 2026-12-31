// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// One-entry mask cache, shared by the VFU v0 prefetch path and the SFU mask
// prefetch path.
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
//
// Two lookup ports and two fill ports, one entry behind them.
//
// The second port exists because the SFU used to fetch the very same packed v0 vector
// through the shared lane drain port, one window at a time, on its own: two masked
// operations that wanted the same v0 paid for the fetch twice, and the SFU's fetch
// competed with the memory units and the matrix bridge for the drain port. With a
// second port the SFU looks the mask up instead, and the vector one of them fetched
// serves the other.
//
// One entry is enough for that, and this is the reason it is enough: the backend
// admits a masked VFU operation only when the SFU's mask prefetch is idle, and a
// masked SFU operation only when the VFU's mask prefetch is idle and no masked VFU
// operation is on offer. The two masked prefetches are therefore never in flight at
// the same time, so there is never more than one mask vector wanted at once. The
// ports share the entry rather than each having one: a second entry would double the
// 256-byte data budget for a case the dispatch rules cannot produce.
//
// The two ports do not have to ask for the same thing in the same cycle. Each port
// answers from the one entry, so a lookup whose tag does not match misses - it never
// sees the other port's data - and a port that misses fetches the vector itself and
// installs it, which is then what the other port finds. The consumer latches the
// vector it uses at its own dispatch, so an entry that is replaced afterwards cannot
// change what a consumer already took.
//
// A same-cycle fill from both ports is resolved in favour of port 0: the VFU's fetch
// is the older of the two (its operation was dispatched first), and "last writer
// wins" is not a rule. The backend does not admit two masked operations in the same
// cycle, so the case does not arise; it is stated anyway because the alternative is
// an arbitrary answer.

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
    // Lookup request, port 0: the VFU's v0 prefetch path.
    input  logic [PR_BITS-1:0]      req_pr_i,
    input  logic [EPG_BITS-1:0]     req_epg_i,
    output logic                    hit_o,
    output logic [DATA_BITS-1:0]    data_o,
    // Lookup request, port 1: the SFU's mask prefetch path.  It answers from the
    // same entry, so it hits exactly when port 0 would and misses otherwise.
    input  logic [PR_BITS-1:0]      req2_pr_i,
    input  logic [EPG_BITS-1:0]     req2_epg_i,
    output logic                    hit2_o,
    output logic [DATA_BITS-1:0]    data2_o,
    // Fill from the VFU v0 prefetch path.
    input  logic                    fill_valid_i,
    input  logic [PR_BITS-1:0]      fill_pr_i,
    input  logic [EPG_BITS-1:0]     fill_epg_i,
    input  logic [DATA_BITS-1:0]    fill_data_i,
    // Fill from the SFU mask prefetch path.
    input  logic                    fill2_valid_i,
    input  logic [PR_BITS-1:0]      fill2_pr_i,
    input  logic [EPG_BITS-1:0]     fill2_epg_i,
    input  logic [DATA_BITS-1:0]    fill2_data_i,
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
  logic fill_any;
  logic [PR_BITS-1:0]      fill_pr_eff;
  logic [EPG_BITS-1:0]     fill_epg_eff;
  logic [DATA_BITS-1:0]    fill_data_eff;

  // The two fill ports share the one entry: port 0 wins a same-cycle double fill.
  // "Last writer wins" is not a rule, and the backend does not admit two masked
  // operations in the same cycle, so the case is a definition rather than a
  // behaviour anybody can observe.
  always_comb begin
    fill_any      = 1'b0;
    fill_pr_eff   = '0;
    fill_epg_eff  = '0;
    fill_data_eff = '0;
    if (fill_valid_i) begin
      fill_any      = 1'b1;
      fill_pr_eff   = fill_pr_i;
      fill_epg_eff  = fill_epg_i;
      fill_data_eff = fill_data_i;
    end else if (fill2_valid_i) begin
      fill_any      = 1'b1;
      fill_pr_eff   = fill2_pr_i;
      fill_epg_eff  = fill2_epg_i;
      fill_data_eff = fill2_data_i;
    end
  end

  // An entry is dropped when the physical register it names is released or reused.
  assign inv_free  = free_valid_i  && valid_q && (tag_pr_q == free_pr_i);
  assign inv_alloc = alloc_valid_i && valid_q && (tag_pr_q == alloc_pr_i);
  assign inv_cur   = inv_free || inv_alloc;

  // A fill for a register released/reused in the same cycle is not installed.
  assign fill_free  = free_valid_i  && fill_any && (fill_pr_eff == free_pr_i);
  assign fill_alloc = alloc_valid_i && fill_any && (fill_pr_eff == alloc_pr_i);
  assign inv_fill   = fill_free || fill_alloc;

  assign flush_inval = flush_i && valid_q;
  assign inval_o     = inv_cur || inv_fill || flush_inval;

  // A same-cycle invalidation or flush must not produce a hit: the caller would
  // otherwise consume the entry on the edge that drops or replaces it.  Both ports
  // answer from the one entry, so they share that condition and only differ in
  // the tag they ask for.
  logic entry_ok;
  assign entry_ok = valid_q && (tag_ver_q == epoch_q) && !flush_i && !inv_cur;

  assign hit_o  = entry_ok && (tag_pr_q == req_pr_i)  && (tag_epg_q == req_epg_i);
  assign hit2_o = entry_ok && (tag_pr_q == req2_pr_i) && (tag_epg_q == req2_epg_i);
  assign data_o  = data_q;
  assign data2_o = data_q;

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
    end else if (fill_any) begin
      epoch_q <= epoch_q + 1'b1;
      if (inv_fill) begin
        // The register is disappearing on the same edge; leave no row behind.
        valid_q <= 1'b0;
      end else begin
        valid_q   <= 1'b1;
        tag_pr_q  <= fill_pr_eff;
        tag_epg_q <= fill_epg_eff;
        tag_ver_q <= epoch_q + 1'b1;
        data_q    <= fill_data_eff;
      end
    end else if (inv_cur) begin
      valid_q <= 1'b0;
      epoch_q <= epoch_q + 1'b1;
    end
  end

endmodule

`endif
