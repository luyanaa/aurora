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
// A vector register group may contain 1..8 architectural registers (LMUL 1/8..8, plus
// EMUL=2*LMUL for widening/narrowing).  The allocator takes a requested group size
// (alloc_nregs_i, 1..8), returns a pr_group_t with one physical register per architectural
// member, and requires all members atomically.  The architectural members need not be
// physically contiguous after renaming: the group descriptor carries the distinct
// physical IDs, and remap, commit, free and rollback move every member together.
//
// Lookups are by architectural base address for three groups (src1, src2, old dest) and
// the single architectural mask v0.  Each lookup returns the full eight-entry vector
// starting at its base; the sequencer masks the entries it actually uses with the group
// size it computed for the instruction.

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
    input  logic [3:0]              alloc_nregs_i,
    output sxrv_pkg::pr_group_t     alloc_g_o,
    output logic                    alloc_ok_o,
    // Remap on accept (speculative) and on retire (architectural).
    input  logic                    remap_valid_i,
    input  logic [3:0]              remap_nregs_i,
    input  logic [AR_BITS-1:0]      remap_arch_i,
    input  sxrv_pkg::pr_group_t     remap_g_i,
    input  logic                    commit_valid_i,
    input  logic [3:0]              commit_nregs_i,
    input  logic [AR_BITS-1:0]      commit_arch_i,
    input  sxrv_pkg::pr_group_t     commit_g_i,
    // Release the old mapping of a retired instruction.
    input  logic                    free_valid_i,
    input  logic [3:0]              free_nregs_i,
    input  sxrv_pkg::pr_group_t     free_g_i,
    // Roll back the speculative map of a group without touching anything else.
    input  logic                    rollback_valid_i,
    input  logic [3:0]              rollback_nregs_i,
    input  logic [AR_BITS-1:0]      rollback_arch_i,
    input  sxrv_pkg::pr_group_t     rollback_g_i,
    // Source lookups: architectural bases for vs1, vs2 and old vd groups; v0 mask.
    input  logic [AR_BITS-1:0]      lookup_base_i [3],
    output sxrv_pkg::pr_group_t     lookup_g_o [3],
    output logic [PR_BITS-1:0]      lookup_mask_pr_o,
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

  logic               alloc_ok;
  logic [PHYS_N-1:0]  free_after_alloc;

  // ---------------------------------------------------------------------------
  // Parallel multi-allocator
  // ---------------------------------------------------------------------------
  // The original first-free search was a single serial priority scan over all PHYS
  // bits, repeated for each requested member: 192 serial compare/select steps became
  // the 1 975-level path in reports/21 section 21.38.  This version computes each
  // free bit's global rank in parallel using 8-bit blocks:
  //   1. per-block popcount and local prefix rank (three-level 8-bit trees);
  //   2. a Kogge-Stone prefix sum over the NBLK block counts;
  //   3. global rank[p] = block_prefix[blk] + local_rank[blk][lane];
  //   4. each rank 0..7 is matched to a one-hot mask and OR-encoded into alloc_g_o.
  // The result is bit-identical to consuming the first N free positions in ascending
  // order, while the depth is logarithmic in PHYS instead of linear.
  localparam int unsigned BLK   = 8;
  localparam int unsigned NBLK  = (PHYS_N + BLK - 1) / BLK;
  localparam int unsigned LW    = $clog2(BLK + 1);
  localparam int unsigned BW    = $clog2(PHYS_N + 1);
  localparam int unsigned PADW  = NBLK * BLK;

  function automatic logic [LW-1:0] popcount8(input logic [BLK-1:0] x);
    logic [1:0] p0, p1, p2, p3;
    logic [2:0] q0, q1;
    begin
      p0 = {1'b0, x[0]} + {1'b0, x[1]};
      p1 = {1'b0, x[2]} + {1'b0, x[3]};
      p2 = {1'b0, x[4]} + {1'b0, x[5]};
      p3 = {1'b0, x[6]} + {1'b0, x[7]};
      q0 = {1'b0, p0} + {1'b0, p1};
      q1 = {1'b0, p2} + {1'b0, p3};
      popcount8 = LW'({1'b0, q0} + {1'b0, q1});
    end
  endfunction

  logic [PADW-1:0]                 free_pad;
  logic [NBLK-1:0][BLK-1:0]        blk_bits;
  logic [NBLK-1:0][LW-1:0]         blk_count;
  logic [NBLK-1:0][BLK-1:0][LW-1:0] local_rank;
  logic [NBLK-1:0][BW-1:0]         blk_prefix;
  logic [BW-1:0]                   total_free;
  logic [PHYS_N-1:0][BW-1:0]       pr_rank;

  always_comb begin
    free_pad = '0;
    free_pad[PHYS_N-1:0] = free_bm;
    for (int unsigned g = 0; g < NBLK; g++) begin
      blk_bits[g] = free_pad[g*BLK +: BLK];
      blk_count[g] = popcount8(blk_bits[g]);
      for (int unsigned k = 0; k < BLK; k++)
        local_rank[g][k] = popcount8(blk_bits[g] & ((BLK'(1) << k) - BLK'(1)));
    end
  end

  // Kogge-Stone inclusive prefix sum over the block counts.
  logic [NBLK-1:0][BW-1:0] pref_s0, pref_s1, pref_s2, pref_s4, pref_s8, pref_s16;
  always_comb begin
    for (int unsigned g = 0; g < NBLK; g++)
      pref_s0[g] = BW'(blk_count[g]);
    for (int unsigned g = 0; g < NBLK; g++)
      pref_s1[g] = (g >= 1)  ? pref_s0[g] + pref_s0[g - 1]  : pref_s0[g];
    for (int unsigned g = 0; g < NBLK; g++)
      pref_s2[g] = (g >= 2)  ? pref_s1[g] + pref_s1[g - 2]  : pref_s1[g];
    for (int unsigned g = 0; g < NBLK; g++)
      pref_s4[g] = (g >= 4)  ? pref_s2[g] + pref_s2[g - 4]  : pref_s2[g];
    for (int unsigned g = 0; g < NBLK; g++)
      pref_s8[g] = (g >= 8)  ? pref_s4[g] + pref_s4[g - 8]  : pref_s4[g];
    for (int unsigned g = 0; g < NBLK; g++)
      pref_s16[g] = (g >= 16) ? pref_s8[g] + pref_s8[g - 16] : pref_s8[g];
    for (int unsigned g = 0; g < NBLK; g++)
      blk_prefix[g] = (g == 0) ? '0 : pref_s16[g - 1];
    total_free = pref_s16[NBLK - 1];
    for (int unsigned p = 0; p < PHYS_N; p++)
      pr_rank[p] = blk_prefix[p / BLK] + BW'(local_rank[p / BLK][p % BLK]);
  end

  logic [7:0][PHYS_N-1:0] rank_mask;
  always_comb begin
    for (int unsigned i = 0; i < 8; i++) begin
      rank_mask[i] = '0;
      for (int unsigned p = 0; p < PHYS_N; p++)
        rank_mask[i][p] = free_bm[p] && (pr_rank[p] == BW'(i));
    end
  end

  logic [PR_BITS-1:0]            pr_bit_mask [PHYS_N];
  logic [7:0][PR_BITS-1:0]       alloc_code;
  always_comb begin
    for (int unsigned p = 0; p < PHYS_N; p++)
      pr_bit_mask[p] = PR_BITS'(p);
    for (int unsigned i = 0; i < 8; i++) begin
      alloc_code[i] = '0;
      for (int unsigned b = 0; b < PR_BITS; b++) begin
        logic [PHYS_N-1:0] bmask;
        for (int unsigned p = 0; p < PHYS_N; p++)
          bmask[p] = rank_mask[i][p] && pr_bit_mask[p][b];
        alloc_code[i][b] = |bmask;
      end
    end
  end

  always_comb begin
    alloc_g_o     = '0;
    alloc_g_o.n   = alloc_nregs_i;
    if ((alloc_nregs_i >= 4'd1) && (alloc_nregs_i <= 4'd8))
      for (int unsigned i = 0; i < 8; i++)
        if (i < int'(alloc_nregs_i))
          alloc_g_o.r[i] = alloc_code[i];
  end

  assign alloc_ok = (alloc_nregs_i >= 4'd1) && (alloc_nregs_i <= 4'd8) &&
                    (total_free >= BW'(alloc_nregs_i));
  assign alloc_ok_o = alloc_ok;

  always_comb begin
    free_after_alloc = free_bm;
    if (alloc_valid_i && alloc_ok)
      for (int unsigned i = 0; i < 8; i++)
        if (i < int'(alloc_nregs_i))
          free_after_alloc[PW'(alloc_g_o.r[i])] = 1'b0;
  end

  // Group lookups. The sequencer overrides n with the instruction's group size; the
  // full eight-entry window is returned so every EMUL/LMUL member is available from one
  // combinational read per base.
  always_comb begin
    for (int unsigned p = 0; p < 3; p++) begin
      lookup_g_o[p]   = '0;
      lookup_g_o[p].n = 4'd8;
      for (int unsigned i = 0; i < 8; i++)
        lookup_g_o[p].r[i] =
            spec[AR_BITS'(int'(lookup_base_i[p]) + int'(i))];
    end
    lookup_mask_pr_o = spec[0];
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
      for (int unsigned i = 0; i < 8; i++)
        if ((i < int'(free_nregs_i)) && (free_nregs_i >= 4'd1) && (free_nregs_i <= 4'd8))
          free_bm_next[PW'(free_g_i.r[i])] = 1'b1;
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
      if (remap_valid_i) begin
        for (int unsigned i = 0; i < 8; i++)
          if ((i < int'(remap_nregs_i)) && (remap_nregs_i >= 4'd1) && (remap_nregs_i <= 4'd8))
            spec[AR_BITS'(int'(remap_arch_i) + int'(i))] <= remap_g_i.r[i];
      end
      if (commit_valid_i) begin
        for (int unsigned i = 0; i < 8; i++)
          if ((i < int'(commit_nregs_i)) && (commit_nregs_i >= 4'd1) && (commit_nregs_i <= 4'd8))
            arch[AR_BITS'(int'(commit_arch_i) + int'(i))] <= commit_g_i.r[i];
      end
      // Last, so it wins over a same-cycle remap: a rollback is about an instruction that
      // was already accepted and must now be undone.
      if (rollback_valid_i) begin
        for (int unsigned i = 0; i < 8; i++)
          if ((i < int'(rollback_nregs_i)) && (rollback_nregs_i >= 4'd1) && (rollback_nregs_i <= 4'd8))
            spec[AR_BITS'(int'(rollback_arch_i) + int'(i))] <= rollback_g_i.r[i];
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Free count (PMU / assertions): the same parallel popcount/prefix tree
  // ---------------------------------------------------------------------------
  assign free_count_o = 8'(total_free);

endmodule

`endif
