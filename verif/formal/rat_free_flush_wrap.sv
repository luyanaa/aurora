// Synthesis slice for the RAT commit/free/flush recovery cone.
//
// Exposes the committed-map image and the free-list count while keeping the
// commit, free and flush update paths live.  Lookup/speculative-remap paths are
// tied off because they do not feed either output in this slice.
module rat_free_flush_wrap (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    input  logic                    flush_i,
    input  logic                    alloc_valid_i,
    input  logic [3:0]              alloc_nregs_i,
    input  logic                    commit_valid_i,
    input  logic [3:0]              commit_nregs_i,
    input  logic [sxrv_pkg::AR_BITS-1:0] commit_arch_i,
    input  sxrv_pkg::pr_group_t     commit_g_i,
    input  logic                    free_valid_i,
    input  logic [3:0]              free_nregs_i,
    input  sxrv_pkg::pr_group_t     free_g_i,
    output logic [sxrv_pkg::PHYS_VREGS-1:0] arch_bm_o,
    output logic [7:0]              free_count_o
);
  logic [sxrv_pkg::AR_BITS-1:0] lookup_base_z [3];
  always_comb begin
    lookup_base_z[0] = '0;
    lookup_base_z[1] = '0;
    lookup_base_z[2] = '0;
  end
  sxrv_rat #(
      .ARCH(sxrv_pkg::ARCH_VREGS),
      .PHYS(sxrv_pkg::PHYS_VREGS),
      .AR_BITS(sxrv_pkg::AR_BITS),
      .PR_BITS(sxrv_pkg::PR_BITS)
  ) i_rat (
      .clk_i,
      .rst_ni,
      .flush_i,
      .alloc_valid_i,
      .alloc_nregs_i,
      .alloc_g_o           (),
      .alloc_ok_o          (),
      .remap_valid_i       (1'b0),
      .remap_nregs_i       (4'd0),
      .remap_arch_i        ('0),
      .remap_g_i           ('0),
      .commit_valid_i,
      .commit_nregs_i,
      .commit_arch_i,
      .commit_g_i,
      .free_valid_i,
      .free_nregs_i,
      .free_g_i,
      .rollback_valid_i    (1'b0),
      .rollback_nregs_i    (4'd0),
      .rollback_arch_i     ('0),
      .rollback_g_i        ('0),
      .lookup_base_i       (lookup_base_z),
      .lookup_g_o          (),
      .lookup_mask_pr_o    (),
      .arch_bm_o,
      .free_count_o
  );
endmodule
