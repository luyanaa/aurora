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
// This module proposes (alloc_g_o, alloc_ok_o) and consumes the free bits only when
// alloc_valid_i says the instruction was actually accepted and enqueued; the sequencer
// gates alloc_valid_i with the queue's push_ready and with its own accept_fire, so a
// stalled upstream cannot burn physical registers. The single-cycle select is a priority
// encoder over the free bitmap: a linked list would serialise allocate behind return.
//
// A widening destination is an EMUL=2 register group. The allocator therefore takes a
// requested group size (alloc_nregs_i, 1 or 2), returns a physical register group
// descriptor (lo and hi), and requires two free physical registers atomically. Remap,
// commit, free and rollback take the same descriptor so both architectural registers of
// a pair move together.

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
    input  logic [1:0]              alloc_nregs_i,
    output sxrv_pkg::pr_group_t     alloc_g_o,
    output logic                    alloc_ok_o,
    // Remap on accept (speculative) and on retire (architectural). nregs=2 moves arch+1 too.
    input  logic                    remap_valid_i,
    input  logic [1:0]              remap_nregs_i,
    input  logic [AR_BITS-1:0]      remap_arch_i,
    input  sxrv_pkg::pr_group_t     remap_g_i,
    input  logic                    commit_valid_i,
    input  logic [1:0]              commit_nregs_i,
    input  logic [AR_BITS-1:0]      commit_arch_i,
    input  sxrv_pkg::pr_group_t     commit_g_i,
    // Release the old mapping of a retired instruction.
    input  logic                    free_valid_i,
    input  logic [1:0]              free_nregs_i,
    input  sxrv_pkg::pr_group_t     free_g_i,
    // Roll back the speculative map of a group without touching anything else.
    input  logic                    rollback_valid_i,
    input  logic [1:0]              rollback_nregs_i,
    input  logic [AR_BITS-1:0]      rollback_arch_i,
    input  sxrv_pkg::pr_group_t     rollback_g_i,
    // Source lookups: vs1, vs2, vd, mask v0, vs2 high group register, vd high group register.
    input  logic [AR_BITS-1:0]      lookup_arch_i [6],
    output logic [PR_BITS-1:0]      lookup_pr_o [6],
    // The committed map's image: one bit per physical register.
    output logic [PHYS-1:0]         arch_bm_o,
    // Status.
    output logic [7:0]              free_count_o
);

  localparam int unsigned PHYS_N = PHYS;
  localparam int unsigned PW     = $clog2(PHYS);

  logic [PR_BITS-1:0] spec [ARCH];
  logic [PR_BITS-1:0] arch [ARCH];
  logic [PHYS_N-1:0]  free_bm;
  logic [PHYS_N-1:0]  free_bm_next;

  logic [PR_BITS-1:0] alloc_lo, alloc_hi;
  logic               found1, found2;
  logic               alloc_ok;
  logic [PHYS_N-1:0]  free_after_alloc;

  // ---------------------------------------------------------------------------
  // First-free search: one priority pass returns the first one or two free physical
  // registers. Each allocation consumes exactly the bits it was promised.
  // ---------------------------------------------------------------------------
  always_comb begin
    alloc_lo = '0;
    alloc_hi = '0;
    found1   = 1'b0;
    found2   = 1'b0;
    for (int unsigned p = 0; p < PHYS_N; p++) begin
      if (free_bm[p] && !found1) begin
        alloc_lo = PR_BITS'(p);
        found1   = 1'b1;
      end else if (free_bm[p] && !found2) begin
        alloc_hi = PR_BITS'(p);
        found2   = 1'b1;
      end
    end
  end

  always_comb begin
    alloc_ok        = (alloc_nregs_i >= 2) ? (found1 && found2) : found1;
    alloc_g_o.lo    = alloc_lo;
    alloc_g_o.hi    = (alloc_nregs_i >= 2) ? alloc_hi : alloc_lo;
  end

  assign alloc_ok_o = alloc_ok;

  always_comb begin
    free_after_alloc = free_bm;
    if (alloc_valid_i && alloc_ok) begin
      free_after_alloc[PW'(alloc_lo)] = 1'b0;
      if (alloc_nregs_i >= 2) free_after_alloc[PW'(alloc_hi)] = 1'b0;
    end
  end

  for (genvar a = 0; a < 6; a++) begin : gen_lookup
    assign lookup_pr_o[a] = spec[lookup_arch_i[a]];
  end

  // The committed image, decoded one register at a time.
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
    end else if (free_valid_i) begin
      free_bm_next[PW'(free_g_i.lo)] = 1'b1;
      if (free_nregs_i >= 2) free_bm_next[PW'(free_g_i.hi)] = 1'b1;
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
      if (remap_valid_i && alloc_valid_i) begin
        spec[remap_arch_i] <= remap_g_i.lo;
        if (remap_nregs_i >= 2)
          spec[AR_BITS'(remap_arch_i + 1'b1)] <= remap_g_i.hi;
      end
      if (commit_valid_i) begin
        arch[commit_arch_i] <= commit_g_i.lo;
        if (commit_nregs_i >= 2)
          arch[AR_BITS'(commit_arch_i + 1'b1)] <= commit_g_i.hi;
      end
      // Last, so it wins over a same-cycle remap: a rollback is about an instruction that
      // was already accepted and must now be undone.
      if (rollback_valid_i) begin
        spec[rollback_arch_i] <= rollback_g_i.lo;
        if (rollback_nregs_i >= 2)
          spec[AR_BITS'(rollback_arch_i + 1'b1)] <= rollback_g_i.hi;
      end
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
