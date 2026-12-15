// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The mask register's layout, checked on its own.
//
// The masked load/store tests in tb_sxrv_hblsu can only see the layout through a memory transfer, and
// that is how they missed the first version being wrong: a mask that selected element 0 of every
// granule reads identically under the packed layout and under a per-element flag, so every check
// passed while the layout was off by a factor of the element count. This testbench looks at the bits
// - bit i to element i, at both widths, across a word boundary, and with the run scan that the
// memory units build their bursts from.
//
// Everything here is combinationally decidable, so there is no clock beyond the one the framework
// wants: a failure is a wrong wire, not a timing race.

`timescale 1ns/1ps

module tb_sxrv_mask_unit;

  localparam int unsigned LANES = 4;
  localparam int unsigned ELEMS = 32;
  localparam int unsigned ECUR64 = ELEMS;
  localparam int unsigned ECUR32 = 2 * ELEMS;
  localparam int unsigned BITS   = LANES * 2 * ELEMS;

  logic [BITS-1:0]          packed_bits;
  logic                     sew32;
  logic [LANES-1:0][2*ELEMS-1:0] elem_bits;
  logic [LANES-1:0][ELEMS-1:0]   gran_bits;

  int unsigned checks;
  int unsigned errors;

  sxrv_mask_unit #(
      .LANES    (LANES),
      .ELEMS    (ELEMS)
  ) i_dut (
      .packed_i(packed_bits),
      .sew32_i (sew32),
      .elem_o  (elem_bits),
      .gran_o  (gran_bits)
  );

  task automatic check(input string what, input bit ok);
    checks = checks + 1;
    if (ok) begin
      $display("PASS %s", what);
    end else begin
      errors = errors + 1;
      $display("FAIL %s", what);
    end
  endtask

  // Bit i of the register is the predicate of element i: set one bit and find the one element it
  // selects. This is the assertion the layout exists for, and it is what a per-element-flag
  // implementation fails as soon as the element is not element 0 of its granule.
  task automatic probe(input int unsigned i);
    bit ok;
    int unsigned want_l, want_e;
    ok = 1'b1;
    packed_bits = '0;
    packed_bits[i] = 1'b1;
    #1;                                         // the re-slice is combinational: settle before reading
    for (int unsigned l = 0; l < LANES; l++) begin
      want_l = i / (sew32 ? ECUR32 : ECUR64);
      want_e = i % (sew32 ? ECUR32 : ECUR64);
      for (int unsigned e = 0; e < 2*ELEMS; e++) begin
        if (e >= (sew32 ? ECUR32 : ECUR64)) continue;
        // Exactly one element, and it is element i of lane i/ECUR.
        if (elem_bits[l][e] !== ((l == want_l) && (e == want_e))) ok = 1'b0;
      end
    end
    check($sformatf("bit %0d at SEW %0d selects lane %0d element %0d and nothing else",
                    i, sew32 ? 32 : 64, i / (sew32 ? ECUR32 : ECUR64),
                    i % (sew32 ? ECUR32 : ECUR64)), ok);
  endtask

  // The granule view folds the two elements of a granule, which is what a memory unit asks for.
  task automatic granule_probe(input int unsigned l, input int unsigned g, input logic lo,
                               input logic hi);
    bit ok;
    ok = 1'b1;
    packed_bits = '0;
    sew32 = 1'b1;
    if (lo) packed_bits[l * ECUR32 + 2*g]     = 1'b1;
    if (hi) packed_bits[l * ECUR32 + 2*g + 1] = 1'b1;
    #1;
    if (gran_bits[l][g] !== (lo || hi)) ok = 1'b0;
    check($sformatf("granule %0d of lane %0d is selected when its halves are %0d/%0d", g, l, lo, hi),
          ok);
  endtask

  localparam int unsigned BMAX = 8;

  task automatic run_check(input string what, input logic [63:0] sel, input int unsigned from,
                           input int unsigned nbeats, input int unsigned want_first,
                           input int unsigned want_len);
    sxrv_pkg::sxrv_run_t r;
    r = sxrv_pkg::sxrv_mask_run(sel, 8'(from), 8'(nbeats));
    check(what, (int'(r.first) == want_first) && (int'(r.len) == want_len));
  endtask

  initial begin
    checks = 0;
    errors = 0;
    sew32  = 1'b0;
    packed_bits = '0;
    #1;

    // ---- SEW 64: element i is bit i, and a lane owns 32 of them
    probe(0);
    probe(1);
    probe(31);
    probe(32);          // lane 1, element 0 - the bit a per-element-flag layout loses first
    probe(63);
    probe(64);          // the second word of the bit vector
    probe(100);         // lane 3, element 4
    probe(127);

    // ---- SEW 32: the same bits, twice the elements. Bit 5 is element 5 either way; what changes is
    // which lane and which granule it belongs to.
    sew32 = 1'b1;
    #1;
    probe(0);
    probe(1);
    probe(2);           // element 2 is the *low half of granule 1* at SEW 32
    probe(63);
    probe(64);          // lane 1, element 0
    probe(129);
    probe(255);

    // ---- the granule fold at SEW 32
    granule_probe(0, 0, 1'b1, 1'b0);
    granule_probe(0, 0, 1'b0, 1'b1);
    granule_probe(1, 3, 1'b1, 1'b1);
    granule_probe(3, 31, 1'b0, 1'b1);

    // ---- the run scan: what a memory unit turns into bursts
    // One run over the whole lane, which is what an unmasked operation gets.
    run_check("run: a full lane is one run", 64'hFF, 0, 4, 0, 4);
    // A hole in the middle: two runs, and the second starts where the first ended.
    run_check("run: a hole splits the lane", 64'b1011, 0, 4, 0, 2);
    run_check("run: the scan resumes after the hole", 64'b1011, 2, 4, 3, 1);
    // Nothing selected at all, which must produce no burst rather than a zero-length one.
    run_check("run: an empty selection yields no run", 64'h0, 0, 4, 0, 0);
    // Starting past the last selected beat.
    run_check("run: a cursor past the selection yields no run", 64'b0001, 1, 4, 0, 0);
    // A run clipped by the operation's own beat count, not by the bitmap.
    run_check("run: the run stops at the operation's beat count", 64'hFF, 0, 2, 0, 2);
    // Alternating beats: every run is a single beat, which is the sparse-mask case.
    run_check("run: alternating beats are single-beat runs", 64'b0101, 0, 4, 0, 1);
    run_check("run: alternating beats, second run", 64'b0101, 1, 4, 2, 1);

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_mask_unit: %0d failure(s)", errors);
    $finish;
  end

endmodule
