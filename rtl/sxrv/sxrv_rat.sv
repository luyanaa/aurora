// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Rename allocator: 32 architectural vector registers -> 192 physical registers.
//
// The 6 x 32 geometry implies six checkpoints, but an in-order retire engine only needs
// one recovery point: the architectural map at flush. A future out-of-order retire
// engine can add checkpoints behind this same interface.
//
// Allocation is a two-phase affair and the phases live in different modules on purpose.
// This module proposes (alloc_pr_o, alloc_ok_o) and consumes a free bit only when
// alloc_valid_i says the instruction was actually accepted and enqueued; the sequencer
// gates alloc_valid_i with the queue's push_ready and with its own accept_fire, so a
// stalled upstream cannot burn physical registers. The single-cycle select is a priority
// encoder over the free bitmap: a linked list would serialise allocate behind return.

`ifndef SXRV_RAT_SV
`define SXRV_RAT_SV

module sxrv_rat #(
    parameter int unsigned ARCH    = sxrv_pkg::ARCH_VREGS,
    parameter int unsigned PHYS    = sxrv_pkg::PHYS_VREGS,
    parameter int unsigned AR_BITS = sxrv_pkg::AR_BITS,
    parameter int unsigned PR_BITS = sxrv_pkg::PR_BITS
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    // Flush: drop all speculative mappings, restore the committed map.
    input  logic                    flush_i,
    // Allocation: combinational pick, registered commit.
    input  logic                    alloc_valid_i,
    input  logic [AR_BITS-1:0]      alloc_arch_i,
    output logic [PR_BITS-1:0]      alloc_pr_o,
    output logic                    alloc_ok_o,
    // Remap on accept (speculative) and on retire (architectural).
    input  logic                    remap_valid_i,
    input  logic [AR_BITS-1:0]      remap_arch_i,
    input  logic [PR_BITS-1:0]      remap_pr_i,
    input  logic                    commit_valid_i,
    input  logic [AR_BITS-1:0]      commit_arch_i,
    input  logic [PR_BITS-1:0]      commit_pr_i,
    // Release the old mapping of a retired instruction.
    input  logic                    free_valid_i,
    input  logic [PR_BITS-1:0]      free_pr_i,
    // Roll back the speculative map of one register without touching anything else. A
    // faulted instruction must not commit its mapping, so the map it overwrote has to be
    // put back: without this, every fault leaves the speculative map pointing at a
    // register that will never be written.
    input  logic                    rollback_valid_i,
    input  logic [AR_BITS-1:0]      rollback_arch_i,
    input  logic [PR_BITS-1:0]      rollback_pr_i,
    // Source lookups.
    // Four lookups: vs1, vs2, vd (for the accumulator of a read-modify-write) and v0 (the mask
    // of a masked operation). v0 is a vector register like any other, so it is renamed and read
    // through the same map rather than special-cased.
    input  logic [AR_BITS-1:0]      lookup_arch_i [4],
    output logic [PR_BITS-1:0]      lookup_pr_o [4],
    // The committed map's image: one bit per physical register, set for the registers that hold an
    // architectural register's contents. Not the same as `p < ARCH` once renaming has run - the
    // committed map scatters across the whole physical file - and the lanes need the difference: a
    // kill makes every register that is *not* in this set undefined, while the ones in it still hold
    // the architectural contents a tail merge reads.
    output logic [PHYS_N-1:0]       arch_bm_o,
    // Status.
    output logic [7:0]              free_count_o
);

  localparam int unsigned PHYS_N = PHYS;
  // Width of a *storage* index (log2 of the physical count). The tag carried by the
  // queue and the CV-X-IF protocol is wider (PR_BITS) so that raising the storage in
  // Phase 2 does not change any packet; the bitmap is indexed with PW.
  localparam int unsigned PW      = $clog2(PHYS);

  logic [PR_BITS-1:0] spec [ARCH];
  logic [PR_BITS-1:0] arch [ARCH];
  logic [PHYS_N-1:0]  free_bm;
  logic [PHYS_N-1:0]  free_bm_next;

  logic [PR_BITS-1:0] alloc_pr;
  logic               alloc_ok;
  logic [PHYS_N-1:0]  free_after_alloc;

  // ---------------------------------------------------------------------------
  // First-free search. Synthesis maps this to a priority encoder; 192 flops plus
  // ~192 x 4 gates is the deliberate price of a single-cycle allocate-and-remap
  // path, against a linked list that would serialise it.
  // ---------------------------------------------------------------------------
  always_comb begin
    alloc_pr         = '0;
    alloc_ok         = 1'b0;
    free_after_alloc = free_bm;
    for (int unsigned p = 0; p < PHYS_N; p++) begin
      if (free_bm[p] && !alloc_ok) begin
        alloc_pr = PR_BITS'(p);
        alloc_ok = 1'b1;
      end
    end
    if (alloc_ok) free_after_alloc[PW'(alloc_pr)] = 1'b0;
  end

  assign alloc_pr_o = alloc_pr;
  assign alloc_ok_o = alloc_ok;

  for (genvar a = 0; a < 4; a++) begin : gen_lookup
    assign lookup_pr_o[a] = spec[lookup_arch_i[a]];
  end

  // The committed image, decoded one register at a time. ARCH comparators into a PHYS-wide OR: the
  // same shape as the flush path already uses to rebuild the free bitmap, and it is not on any
  // instruction's critical path - the lanes sample it in the kill cycle only.
  always_comb begin
    arch_bm_o = '0;
    for (int unsigned a = 0; a < ARCH; a++) arch_bm_o[PW'(arch[a])] = 1'b1;
  end

  // ---------------------------------------------------------------------------
  // Next-state of the free bitmap
  // ---------------------------------------------------------------------------
  always_comb begin
    free_bm_next = (alloc_valid_i && alloc_ok) ? free_after_alloc : free_bm;
    if (flush_i) begin
      free_bm_next = '1;
      for (int unsigned a = 0; a < ARCH; a++) free_bm_next[PW'(arch[a])] = 1'b0;
    end else begin
      if (free_valid_i) free_bm_next[PW'(free_pr_i)] = 1'b1;
    end
  end

  // ---------------------------------------------------------------------------
  // Sequential state
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      for (int unsigned a = 0; a < ARCH; a++) begin
        spec[a] <= PR_BITS'(a);
        arch[a] <= PR_BITS'(a);
      end
      for (int unsigned p = 0; p < PHYS_N; p++) begin
        free_bm[p] <= (p >= ARCH);
      end
    end else if (flush_i) begin
      free_bm <= free_bm_next;
      for (int unsigned a = 0; a < ARCH; a++) spec[a] <= arch[a];
    end else begin
      free_bm <= free_bm_next;
      if (remap_valid_i && alloc_valid_i) spec[remap_arch_i] <= remap_pr_i;
      if (commit_valid_i) arch[commit_arch_i] <= commit_pr_i;
      // Last, so it wins over a same-cycle remap: a rollback is about an instruction that
      // was already accepted and must now be undone.
      if (rollback_valid_i) spec[rollback_arch_i] <= rollback_pr_i;
    end
  end

  // ---------------------------------------------------------------------------
  // Free count (PMU / assertions)
  // ---------------------------------------------------------------------------
  always_comb begin
    free_count_o = '0;
    for (int unsigned p = 0; p < PHYS_N; p++) free_count_o += 8'(free_bm[p]);
  end

endmodule

`endif
