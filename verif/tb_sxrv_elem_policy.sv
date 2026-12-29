// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Bench for sxrv_elem_policy: the per-element decision for a 64-bit storage granule. Each check
// names the property it pins - the element index is the granule index shifted plus the slot, a
// masked-off active element is preserved under vma = 0 or written with ones under vma = 1, a
// masked-off tail element is governed by vta alone, and a tail element under vta = 1 is neither
// preserved nor written - plus the byte-enable maps and a random cross-check over all
// geometries.
//
// The module is combinational, so the bench drives its inputs and samples one time unit later;
// there is no clock to synchronise to.

`timescale 1ns/1ps

module tb_sxrv_elem_policy;

  localparam int unsigned MAX_EPG = 8;
  localparam int unsigned GRAN_W  = 5;
  localparam int unsigned COUNT_W = 9;

  logic [1:0]          epg_shift;
  logic [GRAN_W-1:0]   gran;
  logic [COUNT_W-1:0]  compute;
  logic [COUNT_W-1:0]  vstart;
  logic                vta;
  logic                vma;
  logic                mask_en;
  logic [MAX_EPG-1:0]  mask;
  logic [MAX_EPG-1:0]  prestart, active, tail, masked, computed, preserve, agnostic, write;
  logic [7:0]          byte_en;
  logic [7:0]          computed_byte_en;
  logic [7:0]          agnostic_byte_en;

  int checks = 0;
  int errors = 0;

  task automatic chk(input string what, input bit ok);
    checks++;
    if (!ok) begin
      errors++;
      $display("  FAIL %s", what);
    end
  endtask

  sxrv_elem_policy #(
      .MAX_EPG(MAX_EPG),
      .GRAN_W (GRAN_W),
      .COUNT_W(COUNT_W)
  ) dut (
      .epg_shift_i(epg_shift),
      .gran_i     (gran),
      .compute_i  (compute),
      .vstart_i   (vstart),
      .vta_i      (vta),
      .vma_i      (vma),
      .mask_en_i  (mask_en),
      .mask_i     (mask),
      .prestart_o (prestart),
      .active_o   (active),
      .tail_o     (tail),
      .masked_o   (masked),
      .computed_o (computed),
      .preserve_o (preserve),
      .agnostic_o (agnostic),
      .write_o    (write),
      .byte_en_o  (byte_en),
      .computed_byte_en_o(computed_byte_en),
      .agnostic_byte_en_o(agnostic_byte_en)
  );

  // The inputs change together; one time unit lets the combinational outputs settle.
  task automatic drive(
      input logic [1:0]         s,
      input logic [GRAN_W-1:0]  g,
      input logic [COUNT_W-1:0] c,
      input logic               vt,
      input logic               vm,
      input logic               me,
      input logic [MAX_EPG-1:0] m);
    epg_shift = s;
    gran      = g;
    compute   = c;
    vta       = vt;
    vma       = vm;
    mask_en   = me;
    mask      = m;
    #1;
  endtask

  initial begin
    epg_shift = '0;
    gran      = '0;
    compute   = '0;
    vstart    = '0;
    vta       = 1'b0;
    vma       = 1'b0;
    mask_en   = 1'b0;
    mask      = '0;
    #1;

    // ------------------------------------------------------------- SEW 64, compute = 5
    drive(2'd0, 5'd0, 9'd5, 1'b0, 1'b0, 1'b0, 8'h00);
    chk("SEW64: slot 0 of granule 0 is active and computed",
        active[0] && computed[0] && !tail[0]);
    drive(2'd0, 5'd1, 9'd5, 1'b0, 1'b0, 1'b0, 8'h00);
    chk("SEW64: granule 1 slot 0 (element 1) is still active under compute=5",
        active[0] && computed[0] && !tail[0]);
    drive(2'd0, 5'd5, 9'd5, 1'b0, 1'b0, 1'b0, 8'h00);
    chk("SEW64: slot 0 of the first granule past vl (granule 5) is not active",
        !active[0] && !computed[0]);
    chk("SEW64: the past-vl granule's slot is tail", tail[0] && write[0]);

    // ------------------------------------------------------------- SEW 32, compute = 5
    // Granule 2 holds elements 4 and 5: the computed/tail boundary falls inside the granule.
    drive(2'd1, 5'd2, 9'd5, 1'b0, 1'b0, 1'b0, 8'h00);
    chk("SEW32: granule 2 slot 0 (element 4) is active and computed",
        active[0] && computed[0] && !tail[0]);
    chk("SEW32: granule 2 slot 1 (element 5) is tail",
        !active[1] && tail[1] && !computed[1]);
    chk("SEW32: slots past the two-element granule are silent",
        (active[7:2] == '0) && (tail[7:2] == '0) &&
        (computed[7:2] == '0) && (preserve[7:2] == '0) && (write[7:2] == '0));

    // ------------------------------------------------------------- SEW 8, compute = 9
    // Granule 1 holds elements 8..15: slot 0 is below vl and slots 1..7 are tail.
    drive(2'd3, 5'd1, 9'd9, 1'b0, 1'b0, 1'b0, 8'h00);
    chk("SEW8: granule 1 slot 0 (element 8) is active and computed",
        active[0] && computed[0] && !tail[0]);
    chk("SEW8: granule 1 slots 1..7 are tail",
        (active[7:1] == '0) && (tail[7:1] == 7'h7F) && (computed[7:1] == '0));

    // ------------------------------------------------------------- vta = 0
    drive(2'd3, 5'd0, 9'd1, 1'b0, 1'b0, 1'b0, 8'h00);
    chk("vta=0: a tail element is preserved", preserve[1]);
    chk("vta=0: a preserved tail element is written", write[1]);
    chk("vta=0: a written tail element's byte is enabled", byte_en[1]);

    // ------------------------------------------------------------- vta = 1
    drive(2'd3, 5'd0, 9'd1, 1'b1, 1'b0, 1'b0, 8'h00);
    chk("vta=1: a tail element is not preserved", !preserve[1]);
    chk("vta=1: a tail element is not written", !write[1]);
    chk("vta=1: a tail element's byte is disabled", !byte_en[1]);
    chk("vta=1: the computed element is written and its byte is enabled",
        computed[0] && write[0] && byte_en[0]);

    // ------------------------------------------------------------- the mask
    // Slot 1 is masked off, slot 0 is not; both are below vl.
    drive(2'd3, 5'd0, 9'd8, 1'b0, 1'b0, 1'b1, 8'b1111_1101);
    chk("mask: a masked-off element is masked and not computed",
        active[1] && masked[1] && !computed[1]);
    chk("mask: a masked-off element is preserved and written under vma=0",
        preserve[1] && write[1] && !agnostic[1]);
    chk("mask: the preserved element's byte is not agnostic",
        byte_en[1] && !agnostic_byte_en[1]);
    chk("mask: an unmasked active element is computed, not preserved",
        active[0] && !masked[0] && computed[0] && !preserve[0] && write[0]);

    // ------------------------------------------------------------- vma = 1
    // A masked-off active element is written with ones (agnostic), not preserved.
    drive(2'd3, 5'd0, 9'd8, 1'b0, 1'b1, 1'b1, 8'b1111_1101);
    chk("vma=1: a masked-off active element is agnostic, not preserved",
        masked[1] && agnostic[1] && !preserve[1] && !computed[1] && write[1]);
    chk("vma=1: its byte is written and agnostic, not computed",
        byte_en[1] && agnostic_byte_en[1] && !computed_byte_en[1]);
    chk("vma=1: an unmasked active element is still computed and not agnostic",
        computed[0] && !agnostic[0] && byte_en[0] && computed_byte_en[0] &&
        !agnostic_byte_en[0]);

    // ------------------------------------------------------------- mask past vl
    // Masking applies only below vl: a tail element under vta = 0 is preserved whatever v0
    // says, and under vta = 1 it is neither preserved nor written even when vma = 1.
    drive(2'd3, 5'd0, 9'd1, 1'b0, 1'b0, 1'b1, 8'h00);
    chk("mask past vl: a tail element under vta=0 is preserved, not masked",
        tail[1] && !masked[1] && !agnostic[1] && preserve[1] && write[1]);
    drive(2'd3, 5'd0, 9'd1, 1'b1, 1'b1, 1'b1, 8'h00);
    chk("mask past vl: a tail element under vta=1 and vma=1 is neither masked nor written",
        tail[1] && !masked[1] && !agnostic[1] && !preserve[1] && !write[1]);

    // ------------------------------------------------------------- vstart / prestart
    // Elements before vstart are prestart: never active, never masked/agnostic, always
    // preserved and written.  vstart = 0 leaves the existing behaviour unchanged.
    vstart = 9'd2;
    drive(2'd3, 5'd0, 9'd8, 1'b1, 1'b1, 1'b0, 8'h00);
    chk("vstart: slots below vstart are prestart and not active or tail",
        (prestart[1:0] == 2'b11) && (active[1:0] == 2'b00) && (tail[1:0] == 2'b00));
    chk("vstart: prestart slots are preserved even under vta=1, vma=1 and mask=0",
        (preserve[1:0] == 2'b11) && (write[1:0] == 2'b11) &&
        (masked[1:0] == 2'b00) && (agnostic[1:0] == 2'b00) && (computed[1:0] == 2'b00));
    chk("vstart: body starts at slot 2 and remains active",
        active[2] && computed[2] && !prestart[2]);
    chk("vstart: prestart byte enables cover bytes 0 and 1 and not computed",
        (byte_en[1:0] == 2'b11) && (computed_byte_en[1:0] == 2'b00));
    // vstart crossing a granule boundary: SEW32 granule 1 holds elements 2 and 3, vstart=3
    // makes element 2 prestart and element 3 active.
    vstart = 9'd3;
    drive(2'd1, 5'd1, 9'd8, 1'b0, 1'b0, 1'b0, 8'h00);
    chk("vstart: SEW32 granule boundary splits prestart (element 2) from active (element 3)",
        prestart[0] && !active[0] && preserve[0] && write[0] &&
        !prestart[1] && active[1] && computed[1]);
    vstart = 9'd0;

    // ------------------------------------------------------------- mask_en = 0
    drive(2'd3, 5'd0, 9'd8, 1'b0, 1'b0, 1'b0, 8'h00);
    chk("mask_en=0: no element is masked even with mask_i all zeroes",
        masked == '0 && agnostic == '0);
    chk("mask_en=0: every active element is computed",
        (active == 8'hFF) && (computed == 8'hFF) && (write == 8'hFF));

    // ------------------------------------------------------------- byte enable
    drive(2'd3, 5'd0, 9'd1, 1'b1, 1'b0, 1'b0, 8'h00);
    chk("byte enable: SEW8 compute=1 enables exactly byte 0", byte_en == 8'b0000_0001);
    // Granule 1 holds elements 2 and 3: element 2 is computed, element 3 is tail under vta=1,
    // so only the low four bytes (element 2, which is four bytes wide) are enabled.
    drive(2'd1, 5'd1, 9'd3, 1'b1, 1'b0, 1'b0, 8'h00);
    chk("byte enable: SEW32 compute=3 enables exactly bytes 0..3",
        byte_en == 8'b0000_1111);

    // ------------------------------------------------------------- the computed byte map
    // The computed map is narrower than the write map wherever an element is written without
    // being computed: a preserved tail element under vta = 0 is written, but its bytes come
    // from the old destination rather than from the datapath.
    drive(2'd1, 5'd1, 9'd3, 1'b0, 1'b0, 1'b0, 8'h00);
    chk("computed bytes: SEW32 compute=3 computes exactly bytes 0..3",
        computed_byte_en == 8'b0000_1111);
    chk("computed bytes: the write map is wider than the computed map under vta=0",
        byte_en == 8'b1111_1111 && computed_byte_en != byte_en);
    drive(2'd1, 5'd1, 9'd3, 1'b1, 1'b0, 1'b0, 8'h00);
    chk("computed bytes: under vta=1 the two maps agree",
        computed_byte_en == byte_en && computed_byte_en == 8'b0000_1111);
    // A masked-off element is written but not computed: the bytes come from the old destination.
    drive(2'd3, 5'd0, 9'd8, 1'b0, 1'b0, 1'b1, 8'b1111_1101);
    chk("computed bytes: a masked-off element's byte is written but not computed",
        byte_en[1] && !computed_byte_en[1] && !agnostic_byte_en[1]);
    // Under vma = 1 the same byte is written with all ones rather than copied.
    drive(2'd3, 5'd0, 9'd8, 1'b0, 1'b1, 1'b1, 8'b1111_1101);
    chk("computed bytes: a masked-off agnostic element's byte is written and agnostic",
        byte_en[1] && agnostic_byte_en[1] && !computed_byte_en[1]);
    chk("computed bytes: an unmasked element's byte is written and computed",
        byte_en[0] && computed_byte_en[0]);

    // ------------------------------------------------------------- random cross-check
    // Over all granules of the lane and all slots, active and tail must together cover exactly
    // one slot per element (32 granules << epg_shift), never both at once, and active must cover
    // exactly min(compute, total elements).
    begin
      int unsigned bad_union = 0;
      int unsigned bad_overlap = 0;
      int unsigned bad_active = 0;
      for (int unsigned t = 0; t < 32; t++) begin
        logic [1:0]         rsh;
        logic [COUNT_W-1:0] rc;
        logic               rvta, rme;
        logic [MAX_EPG-1:0] rm;
        int unsigned        total_elems, exp_active;
        int unsigned        union_bits = 0;
        int unsigned        active_bits = 0;
        int unsigned        both_bits = 0;

        rsh = 2'($urandom_range(0, 3));
        rc  = COUNT_W'($urandom_range(0, 511));
        rvta = 1'($urandom_range(0, 1));
        rme  = 1'($urandom_range(0, 1));
        rm   = MAX_EPG'($urandom);
        total_elems = 32 << rsh;
        exp_active  = (int'(rc) < total_elems) ? int'(rc) : total_elems;
        vstart = '0;

        for (int unsigned g = 0; g < 32; g++) begin
          drive(rsh, GRAN_W'(g), rc, rvta, 1'b0, rme, rm);
          for (int unsigned s = 0; s < MAX_EPG; s++) begin
            if (prestart[s] || active[s] || tail[s]) union_bits++;
            if (active[s]) active_bits++;
            if ((prestart[s] && active[s]) || (prestart[s] && tail[s]) ||
                (active[s] && tail[s])) both_bits++;
          end
        end

        if (union_bits != total_elems) bad_union++;
        if (active_bits != exp_active) bad_active++;
        if (both_bits != 0) bad_overlap++;

        // With a nonzero vstart, the body count is max(0, min(compute, total) - vstart).
        vstart = COUNT_W'($urandom_range(0, 600));
        begin
          int unsigned exp_body;
          int unsigned body_bits = 0;
          int unsigned pre_bits = 0;
          exp_body = (int'(rc) > int'(vstart)) ? (exp_active > int'(vstart) ? exp_active - int'(vstart) : 0)
                                               : 0;
          for (int unsigned g = 0; g < 32; g++) begin
            drive(rsh, GRAN_W'(g), rc, rvta, 1'b0, rme, rm);
            for (int unsigned s = 0; s < MAX_EPG; s++) begin
              if (active[s]) body_bits++;
              if (prestart[s]) pre_bits++;
            end
          end
          if (body_bits != exp_body) bad_active++;
          if (pre_bits != ((int'(vstart) < total_elems) ? int'(vstart) : total_elems))
            bad_active++;
        end
        vstart = '0;
      end
      chk("random: active/tail union equals the element count of the lane",
          bad_union == 0);
      chk("random: active count equals min(compute, elements)",
          bad_active == 0);
      chk("random: no slot is both active and tail", bad_overlap == 0);
    end

    $display("");
    $display("elem-policy: checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_elem_policy");
    else $display("FAIL tb_sxrv_elem_policy");
    $finish;
  end

  // A bench bug must be a failed run, not a hung build.
  initial begin
    #200000;
    $display("TIMEOUT: the element policy or the bench stopped making progress");
    $display("checks=%0d errors=%0d", checks, errors);
    $finish;
  end

endmodule
