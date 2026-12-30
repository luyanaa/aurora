// Synthesis leaf for the two-group 8x8 physical-register overlap comparison used by
// the VIQ group RAW scan.  The function body intentionally mirrors
// sxrv_viq::prg_overlaps so the measured cost is the same comparison network.
module group_overlap_wrap (
    input  sxrv_pkg::pr_group_t a_i,
    input  sxrv_pkg::pr_group_t b_i,
    output logic                overlap_o
);
  function automatic logic prg_overlaps(input sxrv_pkg::pr_group_t a,
                                        input sxrv_pkg::pr_group_t b);
    logic [63:0] hits;
    begin
      for (int unsigned i = 0; i < 8; i++)
        for (int unsigned j = 0; j < 8; j++)
          hits[i*8 + j] = (i < int'(a.n)) && (j < int'(b.n)) &&
                          (a.r[i] == b.r[j]);
      return |hits;
    end
  endfunction
  assign overlap_o = prg_overlaps(a_i, b_i);
endmodule
