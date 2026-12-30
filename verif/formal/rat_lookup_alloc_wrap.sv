// Synthesis slice for the RAT lookup/allocation cone.
//
// The full rename file is measured as sxrv_rat.  This wrapper keeps the lookup
// muxes, the three-group allocation priority encoder and the speculative remap
// update live, while tying off the commit/free/flush/rollback paths that belong
// to the recovery slice.  It is a measurement top, not a replacement RAT.
module rat_lookup_alloc_wrap (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    input  logic                    alloc_valid_i,
    input  logic [3:0]              alloc_nregs_i,
    output sxrv_pkg::pr_group_t     alloc_g_o,
    output logic                    alloc_ok_o,
    input  logic                    remap_valid_i,
    input  logic [3:0]              remap_nregs_i,
    input  logic [sxrv_pkg::AR_BITS-1:0] remap_arch_i,
    input  sxrv_pkg::pr_group_t     remap_g_i,
    input  logic [sxrv_pkg::AR_BITS-1:0] lookup_base_i [3],
    output sxrv_pkg::pr_group_t     lookup_g_o [3],
    output logic [sxrv_pkg::PR_BITS-1:0] lookup_mask_pr_o
);
  sxrv_rat #(
      .ARCH(sxrv_pkg::ARCH_VREGS),
      .PHYS(sxrv_pkg::PHYS_VREGS),
      .AR_BITS(sxrv_pkg::AR_BITS),
      .PR_BITS(sxrv_pkg::PR_BITS)
  ) i_rat (
      .clk_i,
      .rst_ni,
      .flush_i             (1'b0),
      .alloc_valid_i,
      .alloc_nregs_i,
      .alloc_g_o,
      .alloc_ok_o,
      .remap_valid_i,
      .remap_nregs_i,
      .remap_arch_i,
      .remap_g_i,
      .commit_valid_i      (1'b0),
      .commit_nregs_i      (4'd0),
      .commit_arch_i       ('0),
      .commit_g_i          ('0),
      .free_valid_i        (1'b0),
      .free_nregs_i        (4'd0),
      .free_g_i            ('0),
      .rollback_valid_i    (1'b0),
      .rollback_nregs_i    (4'd0),
      .rollback_arch_i     ('0),
      .rollback_g_i        ('0),
      .lookup_base_i,
      .lookup_g_o,
      .lookup_mask_pr_o,
      .arch_bm_o           (),
      .free_count_o        ()
  );
endmodule
