// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Element policy for one 64-bit storage granule: given the element width and the granule's
// position, decides which of its element slots are active, tail, masked off, computed, preserved
// or written, and which bytes of the granule are written.
//
// Three things are easy to get wrong here and are pinned by the bench:
//   - a slot's global element index is `(gran << epg_shift) + slot`, not the granule index;
//     the boundary between computed and tail can therefore fall inside a granule;
//   - a masked-off element is not computed; under `vma = 0` (mask undisturbed) it is
//     *preserved* from the merge source, under `vma = 1` (mask agnostic) it is written with all
//     ones.  Masking applies only to body elements (vstart <= index < vl): an element at or past
//     vl is governed by `vta` alone;
//   - a tail element under `vta = 1` is architecturally undefined: it is neither preserved nor
//     written, unlike a tail element under `vta = 0`;
//   - prestart elements (index < vstart) are never computed, masked or made agnostic: they are
//     preserved from the old destination regardless of vma/vta or the mask.

`ifndef SXRV_ELEM_POLICY_SV
`define SXRV_ELEM_POLICY_SV

module sxrv_elem_policy #(
    parameter int unsigned MAX_EPG = 8,     // elements per granule at the narrowest width
    parameter int unsigned GRAN_W  = 5,     // width of the granule index inside a lane
    parameter int unsigned COUNT_W = 9      // width of an element count
) (
    input  logic [1:0]         epg_shift_i,   // log2(elements per granule): 0 = one element, 3 = eight
    input  logic [GRAN_W-1:0]  gran_i,        // the granule's index inside the lane
    input  logic [COUNT_W-1:0] compute_i,     // how many elements of the lane are below vl
    input  logic [COUNT_W-1:0] vstart_i,      // first element to execute (lane-local)
    input  logic                vta_i,         // tail agnostic
    input  logic                vma_i,         // mask agnostic (vtype[7])
    input  logic                mask_en_i,     // the operation carries a mask
    input  logic [MAX_EPG-1:0] mask_i,        // this granule's mask predicates, one bit per element
    output logic [MAX_EPG-1:0] prestart_o,    // the element is before vstart
    output logic [MAX_EPG-1:0] active_o,      // the element is in [vstart, vl)
    output logic [MAX_EPG-1:0] tail_o,        // the element is at or past vl
    output logic [MAX_EPG-1:0] masked_o,      // the active element is masked off
    output logic [MAX_EPG-1:0] computed_o,    // the datapath computes the element
    output logic [MAX_EPG-1:0] preserve_o,    // the element keeps the old destination
    output logic [MAX_EPG-1:0] agnostic_o,    // the masked-off element is written with ones
    output logic [MAX_EPG-1:0] write_o,       // the element is written
    output logic [7:0]         byte_en_o,     // the bytes of the granule that are written
    // The same map for the *computed* elements alone. A consumer that assembles a result
    // granule from a datapath result and a merge source needs to know which bytes come from
    // the datapath and which from the old destination, and that is a different question from
    // which bytes are written: a preserved tail element is written but not computed.
    output logic [7:0]         computed_byte_en_o,
    // The same map for the masked-off agnostic elements, whose value is all ones.
    output logic [7:0]         agnostic_byte_en_o
);

  // The element index must not overflow in the shift, and the compare must not truncate the
  // count: widen both operands to the larger of the element-index and count widths.
  localparam int unsigned XW = (COUNT_W > (GRAN_W + 3)) ? COUNT_W : (GRAN_W + 3);
  localparam int unsigned NW = MAX_EPG + 1;

  logic [2:0]    sh_w;
  logic [1:0]    sh;
  logic [NW-1:0] n_elems;

  // epg_shift_i is two bits so values above 3 cannot arrive today, but the saturation keeps a
  // future wider port from indexing past MAX_EPG.
  always_comb begin
    sh_w = {1'b0, epg_shift_i};
    if (sh_w > 3'd3) sh = 2'd3;
    else             sh = sh_w[1:0];
  end

  assign n_elems = NW'(1) << sh;

  genvar gi;
  generate
    for (gi = 0; gi < MAX_EPG; gi++) begin : g_slot
      localparam int unsigned SLOT = gi;
      logic          slot_in;
      logic [XW-1:0] gidx;

      // Slots past the granule's element count are not elements at all: stay silent rather
      // than claiming a bogus tail or writing bytes that do not exist.
      assign slot_in = (NW'(SLOT) < n_elems);
      assign gidx    = (XW'(gran_i) << sh) + XW'(SLOT);

      assign prestart_o[SLOT] = slot_in && (gidx < XW'(vstart_i));
      assign active_o[SLOT]   = slot_in && !prestart_o[SLOT] && (gidx < XW'(compute_i));
      assign tail_o[SLOT]     = slot_in && !prestart_o[SLOT] && !active_o[SLOT];
      // Masking applies to active elements only.  Past vl the element is tail and the tail
      // policy decides it, whatever v0 says.  Prestart elements are outside both sets and are
      // preserved unconditionally.
      assign masked_o[SLOT]   = active_o[SLOT] && mask_en_i && !mask_i[SLOT];
      assign computed_o[SLOT] = active_o[SLOT] && !masked_o[SLOT];
      assign agnostic_o[SLOT] = masked_o[SLOT] && vma_i;
      assign preserve_o[SLOT] = prestart_o[SLOT] ||
                                (masked_o[SLOT] && !vma_i) ||
                                (tail_o[SLOT] && !vta_i);
      assign write_o[SLOT]    = computed_o[SLOT] || preserve_o[SLOT] || agnostic_o[SLOT];
    end
  endgenerate

  // Byte j belongs to element j >> (3 - epg_shift): 8 bytes per element at shift 0, down to one
  // byte per element at shift 3.
  logic [2:0] byte_shift;
  always_comb begin
    byte_shift = 3'd3 - {1'b0, sh};
    for (int j = 0; j < 8; j++) begin
      byte_en_o[j]          = write_o[j >> byte_shift];
      computed_byte_en_o[j] = computed_o[j >> byte_shift];
      agnostic_byte_en_o[j] = agnostic_o[j >> byte_shift];
    end
  end

endmodule

`endif
