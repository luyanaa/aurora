// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Element-width geometry: does the register file actually follow the element width, or does it
// only look as if it does at 64 bits?
//
// The reason this testbench exists. `sxrv_vrf` locates an element with one rule - word =
// reg*WORDS_PER_REG + elem/EPW, bank = (reg + reg/BANKS + elem/EPW) mod BANKS, sub-word =
// elem mod EPW - and
// every part of it is written in terms of EPW = WORD_BITS/ELEM_BITS. A datapath that had a 64
// baked into the word or sub-word arithmetic would still pass every 64-bit test in this
// repository, because at 64 bits the general rule and the baked-in one are the same rule. The
// only way to tell them apart is to run the file at a second width.
//
// Two things are checked at each width, and they check different failures:
//
//   1. Injectivity of the address rule, computed here from the documented equations rather than
//      read out of the RTL. Two distinct (reg, elem) pairs that resolve to one (bank,
//      word_in_bank, sub) triple would mean an element silently overwrites its neighbour.
//   2. A round trip through the real module: write every element of every register with a value
//      that is a function of (reg, elem), read every element back and compare. Aliasing, an
//      element index that is one bit too narrow and a write that ignores the sub-word all show
//      up here as a mismatch on a specific element.
//
// The widths are the ones the ISA can ask for: 64, 32 and 16 bits. The capacity per register is
// held constant (2048 bits) across all three, which is the invariant that makes the element
// count a *view* of the storage rather than an independent parameter: 32, 64 and 128 elements.

`timescale 1ns/1ps

// One configuration. The harness is autonomous - it writes, reads, compares and reports - so the
// three widths can run in parallel on the same clock and the top level only has to collect the
// tallies.
module vrf_geo_harness #(
    parameter int unsigned ELEM_BITS = 64,
    parameter int unsigned REG_BITS  = 2048,
    parameter int unsigned REGS      = 8,
    parameter int unsigned BANKS     = 8,
    parameter int unsigned WORD_BITS = 128
) (
    input  logic clk,
    input  logic rst_n,
    output int unsigned errs,
    output int unsigned checks,
    output bit          done
);

  localparam int unsigned ELEMS         = REG_BITS / ELEM_BITS;
  localparam int unsigned EPW           = WORD_BITS / ELEM_BITS;
  localparam int unsigned WORDS_PER_REG = ELEMS / EPW;
  localparam int unsigned TOTAL         = REGS * ELEMS;
  localparam int unsigned REG_W         = $clog2(REGS);
  localparam int unsigned ELEM_W        = $clog2(ELEMS);
  localparam int unsigned NP            = 1;   // one read port is enough to walk the file

  // ---------------------------------------------------------------------------
  // 1. Injectivity of the documented address rule
  //
  // Brute force over every (reg, elem). A collision here is a defect in the rule, independent of
  // what the RTL does, so the two checks fail for different reasons and a single passing run
  // says both the arithmetic and the implementation are right.
  // ---------------------------------------------------------------------------
  function automatic longint key_of(input int unsigned reg_i, input int unsigned elem_i);
    int unsigned eword = elem_i / EPW;
    // The register's high bits are folded in as well (reports/15 section 15.68): the low bits alone
    // aliased every element of an operation whose operands were a multiple of BANKS apart, which is
    // a pairing renaming produces constantly.
    int unsigned bank  = (reg_i + reg_i / BANKS + eword) % BANKS;
    int unsigned wib   = (reg_i * WORDS_PER_REG + eword) / BANKS;
    int unsigned sub   = elem_i % EPW;
    // (bank, word_in_bank, sub) packed into one key: each field is far below 16 bits here.
    return (longint'(bank) << 40) | (longint'(wib) << 16) | longint'(sub);
  endfunction

  initial begin
    longint seen [longint];
    longint k;
    checks = 1;      // the injectivity assertion, counted once
    errs   = 0;
    for (int unsigned r = 0; r < REGS; r++) begin
      for (int unsigned e = 0; e < ELEMS; e++) begin
        k = key_of(r, e);
        if (seen.exists(k) > 0) begin
          errs++;
          $display("FAIL geo%0d: (reg %0d, elem %0d) aliases an earlier element at key %h",
                   ELEM_BITS, r, e, k);
        end
        seen[k] = 1;
      end
    end
    if (errs == 0)
      $display("ok   geo%0d: %0d elements map to %0d distinct locations (%0d per register)",
               ELEM_BITS, TOTAL, seen.size(), ELEMS);
    if (seen.size() != TOTAL) begin
      errs++;
      $display("FAIL geo%0d: %0d distinct locations for %0d elements", ELEM_BITS, seen.size(),
               TOTAL);
    end
  end

  // ---------------------------------------------------------------------------
  // 2. Round trip through the module
  //
  // Value = (reg << 32) | (elem << 8) | 0xA5, truncated to the element width. Distinct per
  // element and per register, so an element that lands in its neighbour's slot - or a sub-word
  // write that misses its half - is a mismatch rather than a coincidentally equal value.
  // ---------------------------------------------------------------------------
  function automatic logic [ELEM_BITS-1:0] pat(input int unsigned reg_i, input int unsigned elem_i);
    logic [63:0] v;
    v = (64'(reg_i) << 32) | (64'(elem_i) << 8) | 64'hA5;
    return v[ELEM_BITS-1:0];
  endfunction

  logic                    wr0_en;
  logic [REG_W-1:0]        wr0_reg;
  logic [ELEM_W-1:0]       wr0_elem;
  logic [ELEM_BITS-1:0]    wr0_data;
  logic                    wr0_ready;
  logic                    rd_en;
  logic [REG_W-1:0]        rd_reg;
  logic [ELEM_W-1:0]       rd_elem;
  logic                    rd_gnt, rd_valid;
  // The port returns the whole word and the sub-word index it was addressed with; which of the EPW
  // granules of that word belongs to this read is the caller's select.
  logic [WORD_BITS-1:0]    rd_word;
  logic [$clog2(EPW)-1:0]  rd_sub;
  logic [ELEM_BITS-1:0]    rd_data;
  assign rd_data = rd_word[rd_sub * ELEM_BITS +: ELEM_BITS];

  sxrv_vrf #(
      .BANKS     (BANKS),
      .REGS      (REGS),
      .ELEMS     (ELEMS),
      .ELEM_BITS (ELEM_BITS),
      .WORD_BITS (WORD_BITS),
      .RD_PORTS  (NP),
      .DRAIN_PORT(0)
  ) i_vrf (
      .clk_i       (clk),
      .rst_ni      (rst_n),
      .rd_en_i     (rd_en),
      .rd_reg_i    (rd_reg),
      .rd_elem_i   (rd_elem),
      .rd_gnt_o    (rd_gnt),
      .rd_valid_o  (rd_valid),
      .rd_data_o   (rd_word),
      .rd_sub_o    (rd_sub),
      .wr0_en_i    (wr0_en),
      .wr0_reg_i   (wr0_reg),
      .wr0_elem_i  (wr0_elem),
      .wr0_data_i  (wr0_data),
      .wr0_be_i    ('1),      // whole granules: this walk is about the address map, not strobes
      .wr0_ready_o (wr0_ready),
      .wr2_en_i    (1'b0),
      .wr2_reg_i   ('0),
      .wr2_elem_i  ('0),
      .wr2_data_i  ('0),
      .wr2_be_i    ('0),
      .wr2_ready_o (),
      .wr1_en_i    (1'b0),
      .wr1_reg_i   ('0),
      .wr1_elem_i  ('0),
      .wr1_data_i  ('0),
      .wr1_be_i    ('1),
      .wr1_ready_o ()
  );

  typedef enum logic [2:0] {G_IDLE, G_WRITE, G_READ, G_DONE} gstate_e;
  gstate_e     st;
  int unsigned idx;          // element being written or read, 0 .. TOTAL-1
  // The expectation travels with the request, in its own registers: the data arriving this
  // cycle belongs to the address issued last cycle, and rd_reg/rd_elem are already being
  // overwritten with the next one.
  logic [REG_W-1:0]  exp_r;   // the address that was on the bus last cycle ...
  logic [ELEM_W-1:0] exp_e;   // ... and whose data is arriving now
  int unsigned ncmp;         // elements compared so far

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st     <= G_IDLE;
      idx    <= 0;
      ncmp   <= 0;
      wr0_en <= 1'b0;
      rd_en  <= 1'b0;
      done   <= 1'b0;
      exp_r  <= '0;
      exp_e  <= '0;
    end else begin
      unique case (st)
        G_IDLE: begin
          idx    <= 0;
          ncmp   <= 0;
          wr0_en <= 1'b0;
          rd_en  <= 1'b0;
          st     <= G_WRITE;
        end
        // One write per cycle through the writeback port. wr1 is tied off, so wr0_ready is
        // always high and the walk costs exactly TOTAL cycles.
        G_WRITE: begin
          if (idx == TOTAL) begin
            wr0_en <= 1'b0;
            idx    <= 0;
            st     <= G_READ;
          end else begin
            wr0_en   <= 1'b1;
            wr0_reg  <= REG_W'(idx / ELEMS);
            wr0_elem <= ELEM_W'(idx % ELEMS);
            wr0_data <= pat(idx / ELEMS, idx % ELEMS);
            if (wr0_en && wr0_ready) idx <= idx + 1;
          end
        end
        // One read per cycle through the single read port, and the comparison of whatever
        // arrived this cycle from the request issued last cycle.
        G_READ: begin
          if (rd_valid) begin
            ncmp <= ncmp + 1'b1;
            if (rd_data !== pat(exp_r, exp_e)) begin
              errs++;
              $display("FAIL geo%0d: reg %0d elem %0d read %h, wrote %h",
                       ELEM_BITS, exp_r, exp_e, rd_data, pat(exp_r, exp_e));
            end
            exp_r <= rd_reg;
            exp_e <= rd_elem;
            if (ncmp + 1'b1 == int'(TOTAL)) begin
              rd_en <= 1'b0;
              st    <= G_DONE;
              done  <= 1'b1;
              // Reported whether or not the walk matched: the count and the error tally on the
              // summary line are what say whether it passed.
              checks = 2;   // the round trip, counted once however many elements it walked
              $display("walk geo%0d: %0d elements written and read back", ELEM_BITS, TOTAL);
            end
          end
          if (idx < TOTAL) begin
            rd_en  <= 1'b1;
            rd_reg <= REG_W'(idx / ELEMS);
            rd_elem<= ELEM_W'(idx % ELEMS);
            idx    <= idx + 1;
          end else begin
            rd_en  <= 1'b0;
          end
        end
        default: st <= G_DONE;
      endcase
    end
  end

endmodule


module tb_sxrv_vrf_geometry;

  logic clk = 1'b0;
  logic rst_n = 1'b0;

  always #5 clk = ~clk;

  int unsigned e64, c64, e32, c32, e16, c16;
  bit          d64, d32, d16;

  vrf_geo_harness #(.ELEM_BITS(64)) h64 (.clk(clk), .rst_n(rst_n),
                                        .errs(e64), .checks(c64), .done(d64));
  vrf_geo_harness #(.ELEM_BITS(32)) h32 (.clk(clk), .rst_n(rst_n),
                                        .errs(e32), .checks(c32), .done(d32));
  vrf_geo_harness #(.ELEM_BITS(16)) h16 (.clk(clk), .rst_n(rst_n),
                                        .errs(e16), .checks(c16), .done(d16));

  initial begin
    rst_n = 1'b0;
    repeat (4) @(posedge clk);
    rst_n = 1'b1;

    // A generous bound: the 16-bit case walks 8 registers x 128 elements twice.
    fork : wait_all
      begin
        wait (d64);
      end
      begin
        wait (d32);
      end
      begin
        wait (d16);
      end
    join

    repeat (4) @(posedge clk);
    $display("vrf geometry: %0d checks, %0d errors", c64 + c32 + c16, e64 + e32 + e16);
    if (e64 + e32 + e16 != 0) begin
      $display("FAILED");
      $fatal(1, "geometry failure");
    end
    $display("PASSED");
    $finish;
  end

  // A watchdog: a walk that never terminates has to fail the build, not hang it.
  initial begin
    #2_000_000;
    $display("FAIL geo: timeout with counts %0d/%0d/%0d", c64, c32, c16);
    $fatal(1, "geometry timeout");
  end

endmodule
