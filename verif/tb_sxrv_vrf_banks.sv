// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The bank hash's one property, checked at the ports.
//
// Why this bench exists. The vector register file has BANKS single-ported banks and RD_PORTS read
// ports, and two ports that address the same bank in one cycle cannot both be granted: the lower
// priority one loses and retries. For a datapath that reads three operands per element, a *pair of
// operands that maps to one bank* therefore costs a cycle on every element of an operation - and it
// is not a rare event, because renaming hands out registers a small distance apart and reuses the
// same indices for the next lifetime.
//
// Measured in the `stream` kernel (reports/15 section 15.68), two of four `vfadd` operations ran at
// 2.06 cycles per element for exactly this reason, and the offending pair was `vs1` and the
// accumulator: physical registers 2 and 34, both bank 2 under the old hash.
//
// The hash is now bank = (reg + reg/BANKS + eword) mod BANKS. What that buys is a statement about
// *addresses*, so it is checked here rather than through the lane: the lane testbench cannot choose
// its accumulator's bank, so a cost claim made there measures whichever three registers happen to be
// live. Here the ports name registers directly.
//
// The failure this catches, stated as a mutation: revert the hash to (reg + eword) mod BANKS and the
// checks for registers a multiple of BANKS apart fail, because those ports are denied every cycle.

`timescale 1ns/1ps

module tb_sxrv_vrf_banks;

  localparam int unsigned REGS      = 64;
  localparam int unsigned ELEMS     = 32;
  localparam int unsigned BANKS     = sxrv_pkg::VRF_BANKS;
  localparam int unsigned RD_PORTS  = sxrv_pkg::VRF_RD_PORTS;
  localparam int unsigned REG_W     = $clog2(REGS);
  localparam int unsigned ELEM_W    = $clog2(ELEMS);
  localparam int unsigned ELEM_BITS = 64;
  localparam int unsigned WORD_BITS = sxrv_pkg::VRF_WORD_BITS;
  localparam int unsigned FILL_G    = sxrv_pkg::VRF_FILL_GRANS;

  logic clk = 1'b0;
  logic rst_n = 1'b0;

  logic [RD_PORTS-1:0]                     rd_en;
  logic [RD_PORTS-1:0][REG_W-1:0]          rd_reg;
  logic [RD_PORTS-1:0][ELEM_W-1:0]         rd_elem;
  logic [RD_PORTS-1:0]                     rd_gnt;
  logic [RD_PORTS-1:0]                     rd_valid;
  logic [RD_PORTS-1:0][WORD_BITS-1:0]      rd_data;
  logic [RD_PORTS-1:0][$clog2(WORD_BITS/ELEM_BITS)-1:0] rd_sub;

  logic                                    wr0_en;
  logic [REG_W-1:0]                        wr0_reg;
  logic [ELEM_W-1:0]                       wr0_elem;
  logic [ELEM_BITS-1:0]                    wr0_data;
  logic [ELEM_BITS/8-1:0]                  wr0_be;
  logic                                    wr0_ready;
  logic                                    wr1_en;
  logic [REG_W-1:0]                        wr1_reg;
  logic [ELEM_W-1:0]                       wr1_elem;
  logic [FILL_G*ELEM_BITS-1:0]             wr1_data;
  logic [FILL_G*ELEM_BITS/8-1:0]           wr1_be;
  logic                                    wr1_ready;

  int unsigned checks = 0;
  int unsigned errors = 0;

  always #1 clk = ~clk;

  sxrv_vrf #(
      .REGS     (REGS),
      .ELEMS    (ELEMS),
      .RD_PORTS (RD_PORTS),
      .BANKS    (BANKS)
  ) dut (
      .clk_i      (clk),
      .rst_ni     (rst_n),
      .rd_en_i    (rd_en),
      .rd_reg_i   (rd_reg),
      .rd_elem_i  (rd_elem),
      .rd_gnt_o   (rd_gnt),
      .rd_valid_o (rd_valid),
      .rd_data_o  (rd_data),
      .rd_sub_o   (rd_sub),
      .wr0_en_i   (wr0_en),
      .wr0_reg_i  (wr0_reg),
      .wr0_elem_i (wr0_elem),
      .wr0_data_i (wr0_data),
      .wr0_be_i   (wr0_be),
      .wr0_ready_o(wr0_ready),
      .wr2_en_i   (1'b0),
      .wr2_reg_i  ('0),
      .wr2_elem_i ('0),
      .wr2_data_i ('0),
      .wr2_be_i   ('0),
      .wr2_ready_o(),
      .wr1_en_i   (wr1_en),
      .wr1_reg_i  (wr1_reg),
      .wr1_elem_i (wr1_elem),
      .wr1_data_i (wr1_data),
      .wr1_be_i   (wr1_be),
      .wr1_ready_o(wr1_ready)
  );

  task automatic chk(input string what, input bit ok);
    checks++;
    if (!ok) begin
      errors++;
      $display("  FAIL %s", what);
    end else begin
      $display("ok   %s", what);
    end
  endtask

  // Drive `n` ports at one element and report which were granted. The ports are driven for a whole
  // cycle and sampled before the edge, which is exactly the arbitration the datapath sees.
  task automatic drive(input int unsigned n, input int unsigned regs [RD_PORTS],
                       input int unsigned elem);
    @(negedge clk);
    rd_en = '0;
    for (int unsigned p = 0; p < RD_PORTS; p++) begin
      rd_reg[p]  = REG_W'(p < n ? regs[p] : '0);
      rd_elem[p] = ELEM_W'(elem);
      // A port that is not part of this check is disabled rather than pointed somewhere harmless:
      // a disabled port must not consume a grant.
      rd_en[p]   = (p < n);
    end
    #0.1;
  endtask

  int unsigned four [RD_PORTS];

  initial begin
    rd_en = '0;
    rd_reg = '0;
    rd_elem = '0;
    wr0_en = 1'b0;
    wr0_reg = '0;
    wr0_elem = '0;
    wr0_data = '0;
    wr0_be = '0;
    wr1_en = 1'b0;
    wr1_reg = '0;
    wr1_elem = '0;
    wr1_data = '0;
    wr1_be = '0;

    repeat (3) @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    // ------------------------------------------------------------------ consecutive registers
    // The case that always worked, kept as the control: it must not break while the aliasing case is
    // being fixed.
    four[0] = 1; four[1] = 2; four[2] = 3; four[3] = 4;
    drive(4, four, 0);
    chk("four consecutive registers are all granted", rd_gnt === 4'b1111);

    // --------------------------------------------------- registers a multiple of BANKS apart
    // This is the defect: 1 and 1+BANKS were the same bank under the old hash, so both ports wanted
    // it every cycle and the second one retried. They are the pair the renamer produces most often,
    // because a destination's previous mapping and its sources come from opposite ends of the pool.
    four[0] = 1; four[1] = 1 + BANKS; four[2] = 1 + 2 * BANKS; four[3] = 1 + 3 * BANKS;
    drive(4, four, 0);
    chk("registers a multiple of BANKS apart are all granted", rd_gnt === 4'b1111);

    // ... at a non-zero element too, because the rotation moves with the element index: a hash that
    // separated them at element 0 and not at element 16 would still cost half of every operation.
    drive(4, four, 16);
    chk("... and still all granted sixteen elements later", rd_gnt === 4'b1111);

    // ------------------------------------------------------------ the three-operand triple
    // The exact shape of one element of a vector operation: two sources and the accumulator. v1 and
    // v9 are eight apart, which is what renaming produced in the measured kernel.
    four[0] = 1; four[1] = 1 + BANKS; four[2] = 3; four[3] = 0;
    drive(3, four, 0);
    chk("two sources eight apart plus an accumulator are all granted", rd_gnt[2:0] === 3'b111);

    // --------------------------------------------------------------- arbitration still works
    // The point of the hash is to avoid collisions that need not happen, not to make collisions
    // impossible: two ports naming the *same* register must still arbitrate down to one grant, or the
    // datapath would read two banks for one address and lose the second operand silently.
    four[0] = 7; four[1] = 7; four[2] = 0; four[3] = 0;
    drive(2, four, 0);
    chk("two ports on one register grant exactly one of them",
        (rd_gnt[1:0] === 2'b01) || (rd_gnt[1:0] === 2'b10));

    // ------------------------------------------------------------------ a single port always wins
    four[0] = 5; four[1] = 0; four[2] = 0; four[3] = 0;
    drive(1, four, 3);
    chk("a lone port is always granted", rd_gnt[0] === 1'b1);

    $display("---------------------------------------------");
    $display("checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_vrf_banks");
    else             $display("FAIL tb_sxrv_vrf_banks");
    $finish;
  end

  initial begin
    #100000;
    $display("FAIL tb_sxrv_vrf_banks: timeout");
    $finish;
  end

endmodule
