// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The mask register's layout, in one place.
//
// RVV 1.0 defines the mask as a *packed bit vector*: the predicate of element i is bit i of v0,
// whatever SEW and LMUL happen to be, and changing SEW does not move a bit. It is not a per-element
// flag sitting in the low bit of a SEW-wide element, which is what a datapath that writes compares
// naturally produces. The two agree only while a lane owns at most 64 elements *and* every element
// starts a granule; at SEW 32 with 64 elements per lane the flag layout reads bit 0 of element i as
// the predicate of element i, while the architectural bit i lives in granule i/64 - so the first 64
// elements are right and the rest are wrong, and a mask written under one SEW is misread under the
// other. This module exists because that mistake is invisible in a test that only ever selects
// element 0 of each granule, which is what the first version of the masked load/store checks did.
//
// Two consequences follow, and the module answers both.
//
// Storage. A mask bit is a bit of the register's bit vector, so it lives where a byte of that
// register would: bit i is at lane i/(64*ELEMS), bit i%(64*ELEMS) of that lane's slice. With
// VLEN = 16384 every mask bit - 256 at SEW 64, 512 at SEW 32, 1024 at SEW 16, 2048 at SEW 8 - fits
// inside lane 0 (which holds 64*ELEMS = 2048 bits), so the fetch is a read of lane 0's granules.
// That is also what makes storing v0 with a byte store produce the architectural bytes, which the
// per-element-flag layout never could.
//
// Distribution. A consumer never wants the packed form; it wants, per lane, the predicate of the
// elements that lane owns. That is a re-slice of the bit vector at the lane stride, done here once,
// so the load/store units, the lane's ALU and FMA, the reduction tree and the permutation unit all
// read the same bits instead of each re-deriving the layout.
//
// Element index to bit index is the identity; lane l owns elements [l*ECUR, (l+1)*ECUR) where ECUR
// is ELEMS << shift and shift is log2(elements per granule): 0/1/2/3 at SEW 64/32/16/8. gran_o
// folds a granule's EPG element bits for the consumers that work a granule at a time - the memory
// units do, because a granule is what the bus and the register file carry.

`ifndef SXRV_MASK_UNIT_SV
`define SXRV_MASK_UNIT_SV

module sxrv_mask_unit #(
    parameter int unsigned LANES  = sxrv_pkg::LANES,
    parameter int unsigned ELEMS  = sxrv_pkg::ELEMS_PER_LANE,  // 64-bit granules per lane
    parameter int unsigned ELEM_BITS = sxrv_pkg::ELEN_BITS,
    // One bit per element at the narrowest width the datapath carries (SEW = ELEN/8), rounded up to
    // whole granules: a geometry whose bit count is not a multiple of 64 must not silently lose the
    // tail of the mask. A parameter rather than a localparam because the port list is typed by it,
    // and a port may not refer to a localparam declared below it: slang rejects that even where a
    // simulator accepts it.
    parameter int unsigned MAX_EPG    = sxrv_pkg::MAX_EPG,
    parameter int unsigned MASK_BITS  = LANES * MAX_EPG * ELEMS,
    parameter int unsigned MASK_WORDS = (LANES * MAX_EPG * ELEMS + 63) / 64
) (
    // Mask bits of one architectural register, positionally: packed_i[i] is the predicate of
    // element i. Only the first LANES*ECUR bits are meaningful and only the first 64*ELEMS of them
    // live in lane 0, which is why this is a flat vector rather than a per-lane array.
    input  logic [MASK_BITS-1:0]          packed_i,
    // The width the elements are being read at: log2(elements per granule), 0..3. `sew32_i` is the
    // legacy single-width view (0 = SEW 64, 1 = SEW 32) kept so the original mask bench compiles
    // unchanged; when epg_shift_i is non-zero it wins.
    input  logic [1:0]                    epg_shift_i = 2'd0,
    input  logic                          sew32_i = 1'b0,
    // The original SEW 64/32 view, one bit per element up to two elements per granule. Kept at
    // this width so benchtop users written against it keep their port binding; the generalized
    // per-slot view is elem_all_o.
    output logic [LANES-1:0][2*ELEMS-1:0] elem_o,
    // Per element, per lane. At SEW 64 only [ELEMS-1:0] is meaningful, at SEW 32 [2*ELEMS-1:0],
    // at SEW 16 [4*ELEMS-1:0], at SEW 8 the whole vector.
    output logic [LANES-1:0][MAX_EPG*ELEMS-1:0] elem_all_o,
    // Per granule: the granule is touched when any of its slots is selected.
    output logic [LANES-1:0][ELEMS-1:0]   gran_o
);

  // MASK_BITS and MASK_WORDS are parameters now, because the ports are typed by them; see the
  // parameter list.

  // One bit per element, so the mask of a whole vector is a few granules of one lane's slice. The
  // count is a property of the width, not of vl: the unit is read out for vl elements, but the
  // layout does not know or care about vl.
  function automatic int unsigned words(input logic [1:0] shift);
    automatic int unsigned bits = LANES * ELEMS * (1 << int'(shift));
    return (bits + 63) / 64;
  endfunction

  // The layout's one geometry requirement, checked rather than assumed. A register's mask is
  // VLEN/SEW bits and a lane's slice holds 64*ELEMS of them, so "every mask bit lives in lane 0"
  // holds exactly while LANES <= SEW. At ELEN 64 and the narrowest width this datapath carries
  // (SEW 8) that is LANES <= 8, which the baseline geometry satisfies.
  initial begin
    if (LANES > 8)
      $fatal(1, "sxrv_mask_unit: %0d lanes need more mask bits than one lane's slice holds (LANES <= SEW, SEW >= 8)", LANES);
    if ((LANES * MAX_EPG * ELEMS) > (64 * ELEMS))
      $fatal(1, "sxrv_mask_unit: %0d mask bits do not fit one lane's %0d-bit slice",
             LANES * MAX_EPG * ELEMS, 64 * ELEMS);
  end

  always_comb begin
    automatic int unsigned shift = (epg_shift_i != 2'd0) ? int'(epg_shift_i)
                                                         : (sew32_i ? 1 : 0);
    automatic int unsigned epg   = 1 << shift;
    automatic int unsigned ecur  = ELEMS << shift;
    elem_o = '0;
    elem_all_o = '0;
    gran_o = '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      for (int unsigned e = 0; e < MAX_EPG * ELEMS; e++)
        if (e < ecur) elem_all_o[l][e] = packed_i[l * ecur + e];
      for (int unsigned e = 0; e < 2 * ELEMS; e++)
        elem_o[l][e] = elem_all_o[l][e];
      for (int unsigned g = 0; g < ELEMS; g++) begin
        automatic logic sel = 1'b0;
        for (int unsigned s = 0; s < MAX_EPG; s++)
          if (s < epg) sel = sel | elem_all_o[l][g * epg + s];
        gran_o[l][g] = sel;
      end
    end
  end

endmodule

`endif // SXRV_MASK_UNIT_SV
