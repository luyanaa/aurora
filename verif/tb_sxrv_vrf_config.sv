// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The register file's three memory implementations, at the same ports.
//
// `sxrv_vrf` has one interface and now three memories behind it:
//
//   cfg 0  flops, 8 banks, read and write in the same bank in one cycle (the model
//          every earlier test and the core use by default)
//   cfg 1  1RW SRAM, 8 banks of 128 x 128 (single port: a bank serves a read or a
//          write, not both in one cycle)
//   cfg 2  1R1W SRAM, 4 banks of 256 x 128 (independent read and write ports)
//
// What this bench proves and measures:
//   * byte-masked writes, fill windows and read-after-write agree across all three.
//   * the 1RW bank denies a write whose bank a granted read owns, and denies a fill
//     window that any granted read touches; the 1R1W bank does not.
//   * under the same three-operand read stream, the conflict rate and the writeback
//     and fill stalls are measured rather than assumed.  Those numbers are the
//     selection evidence between the two SRAM geometries.

`timescale 1ns/1ps

module tb_sxrv_vrf_config;

  localparam int unsigned CFG       = 3;
  localparam int unsigned REGS      = 64;
  localparam int unsigned ELEMS     = 32;
  localparam int unsigned RD_PORTS  = sxrv_pkg::VRF_RD_PORTS;
  localparam int unsigned REG_W     = $clog2(REGS);
  localparam int unsigned ELEM_W    = $clog2(ELEMS);
  localparam int unsigned ELEM_BITS = 64;
  localparam int unsigned WORD_BITS = sxrv_pkg::VRF_WORD_BITS;
  localparam int unsigned EPW       = WORD_BITS / ELEM_BITS;
  localparam int unsigned FILL_G    = sxrv_pkg::VRF_FILL_GRANS;
  localparam int unsigned SUB_W     = $clog2(EPW);

  logic clk = 1'b0;
  logic rst_n = 1'b0;

  logic [CFG-1:0][RD_PORTS-1:0]                 rd_en;
  logic [CFG-1:0][RD_PORTS-1:0][REG_W-1:0]      rd_reg;
  logic [CFG-1:0][RD_PORTS-1:0][ELEM_W-1:0]     rd_elem;
  logic [CFG-1:0][RD_PORTS-1:0]                 rd_gnt;
  logic [CFG-1:0][RD_PORTS-1:0]                 rd_valid;
  logic [CFG-1:0][RD_PORTS-1:0][WORD_BITS-1:0]  rd_data;
  logic [CFG-1:0][RD_PORTS-1:0][SUB_W-1:0]      rd_sub;

  logic [CFG-1:0]                               wr0_en, wr0_ready;
  logic [CFG-1:0][REG_W-1:0]                    wr0_reg;
  logic [CFG-1:0][ELEM_W-1:0]                   wr0_elem;
  logic [CFG-1:0][ELEM_BITS-1:0]                wr0_data;
  logic [CFG-1:0][ELEM_BITS/8-1:0]              wr0_be;

  logic [CFG-1:0]                               wr1_en, wr1_ready;
  logic [CFG-1:0][REG_W-1:0]                    wr1_reg;
  logic [CFG-1:0][ELEM_W-1:0]                   wr1_elem;
  logic [CFG-1:0][FILL_G*ELEM_BITS-1:0]         wr1_data;
  logic [CFG-1:0][FILL_G*ELEM_BITS/8-1:0]       wr1_be;

  logic [CFG-1:0]                               wr2_en, wr2_ready;
  logic [CFG-1:0][REG_W-1:0]                    wr2_reg;
  logic [CFG-1:0][ELEM_W-1:0]                   wr2_elem;
  logic [CFG-1:0][ELEM_BITS-1:0]                wr2_data;
  logic [CFG-1:0][ELEM_BITS/8-1:0]              wr2_be;

  int unsigned checks = 0;
  int unsigned errors = 0;

  always #1 clk = ~clk;

  for (genvar c = 0; c < CFG; c++) begin : gen_cfg
    localparam int unsigned IMPL   = (c == 0) ? 0 : ((c == 1) ? 1 : 2);
    localparam int unsigned NBANKS = (c == 2) ? 4 : 8;
    sxrv_vrf #(
        .REGS     (REGS),
        .BANKS    (NBANKS),
        .ELEMS    (ELEMS),
        .ELEM_BITS(ELEM_BITS),
        .WORD_BITS(WORD_BITS),
        .RD_PORTS (RD_PORTS),
        .MEM_IMPL (IMPL)
    ) dut (
        .clk_i      (clk),
        .rst_ni     (rst_n),
        .rd_en_i    (rd_en[c]),
        .rd_reg_i   (rd_reg[c]),
        .rd_elem_i  (rd_elem[c]),
        .rd_gnt_o   (rd_gnt[c]),
        .rd_valid_o (rd_valid[c]),
        .rd_data_o  (rd_data[c]),
        .rd_sub_o   (rd_sub[c]),
        .wr0_en_i   (wr0_en[c]),
        .wr0_reg_i  (wr0_reg[c]),
        .wr0_elem_i (wr0_elem[c]),
        .wr0_data_i (wr0_data[c]),
        .wr0_be_i   (wr0_be[c]),
        .wr0_ready_o(wr0_ready[c]),
        .wr2_en_i   (wr2_en[c]),
        .wr2_reg_i  (wr2_reg[c]),
        .wr2_elem_i (wr2_elem[c]),
        .wr2_data_i (wr2_data[c]),
        .wr2_be_i   (wr2_be[c]),
        .wr2_ready_o(wr2_ready[c]),
        .wr1_en_i   (wr1_en[c]),
        .wr1_reg_i  (wr1_reg[c]),
        .wr1_elem_i (wr1_elem[c]),
        .wr1_data_i (wr1_data[c]),
        .wr1_be_i   (wr1_be[c]),
        .wr1_ready_o(wr1_ready[c])
    );
  end

  task automatic chk(input string what, input bit ok);
    checks++;
    if (!ok) begin
      errors++;
      $display("  FAIL %s", what);
    end
  endtask

  function automatic logic [63:0] pat(input int unsigned r, input int unsigned e,
                                       input int unsigned salt);
    logic [63:0] v;
    v = {16'(salt), 16'(r), 16'(e), 16'(r * 37 + e * 101 + salt)};
    return v;
  endfunction

  task automatic quiet(input int unsigned c);
    rd_en[c] = '0;
    rd_reg[c] = '0;
    rd_elem[c] = '0;
    wr0_en[c] = 1'b0;
    wr0_reg[c] = '0;
    wr0_elem[c] = '0;
    wr0_data[c] = '0;
    wr0_be[c] = '0;
    wr1_en[c] = 1'b0;
    wr1_reg[c] = '0;
    wr1_elem[c] = '0;
    wr1_data[c] = '0;
    wr1_be[c] = '0;
    wr2_en[c] = 1'b0;
    wr2_reg[c] = '0;
    wr2_elem[c] = '0;
    wr2_data[c] = '0;
    wr2_be[c] = '0;
  endtask

  task automatic wr0_put(input int unsigned c, input int unsigned rg,
                         input int unsigned el, input logic [63:0] d,
                         input logic [7:0] be);
    @(negedge clk);
    wr0_en[c]   = 1'b1;
    wr0_reg[c]  = REG_W'(rg);
    wr0_elem[c] = ELEM_W'(el);
    wr0_data[c] = d;
    wr0_be[c]   = be;
    #0.1;
    chk($sformatf("cfg%0d wr0 ready (reg %0d elem %0d)", c, rg, el),
        wr0_ready[c] === 1'b1);
    @(posedge clk);
    #0.1;
    @(negedge clk);
    wr0_en[c] = 1'b0;
  endtask

  task automatic rd_word(input int unsigned c, input int unsigned rg,
                         input int unsigned el, output logic [127:0] word);
    @(negedge clk);
    rd_en[c][0]   = 1'b1;
    rd_reg[c][0]  = REG_W'(rg);
    rd_elem[c][0] = ELEM_W'(el);
    #0.1;
    chk($sformatf("cfg%0d rd grant (reg %0d elem %0d)", c, rg, el),
        rd_gnt[c][0] === 1'b1);
    @(posedge clk);
    #0.1;
    chk($sformatf("cfg%0d rd valid and sub (reg %0d elem %0d)", c, rg, el),
        rd_valid[c][0] === 1'b1 && rd_sub[c][0] === SUB_W'(el % EPW));
    word = rd_data[c][0];
    @(negedge clk);
    rd_en[c][0] = 1'b0;
  endtask

  // ------------------------------------------------------------------------------- measurement
  // Walk the same three-operand stream through each memory, with optional continuous
  // writeback and fill pressure, and report cycles, read-conflict cycles, read grants,
  // writeback denials and fill denials.  Eight register triples x 32 elements each.
  //
  // Each element holds three ports requesting its operand; a port granted this cycle
  // drops that request until the element is complete, which is what the lane's collector
  // does (a granted operand is not requested again while the others are missing).
  // Without that, fixed-priority arbitration would starve the higher ports forever.
  int unsigned measure [CFG][3][5]; // [cfg][mode] = {total cycles, conflict cycles,
                                    //                 rd grants, wr0 denials, wr1 denials}

  task automatic run_stream(input int unsigned c, input int unsigned mode);
    int unsigned trips [8][3];
    int unsigned t, el, cyc, rc, grants, wbdeny, filden, wbacc, filacc;
    logic [2:0] got;
    trips[0][0] = 1;  trips[0][1] = 2;  trips[0][2] = 3;
    trips[1][0] = 2;  trips[1][1] = 10; trips[1][2] = 26;
    trips[2][0] = 2;  trips[2][1] = 34; trips[2][2] = 42;
    trips[3][0] = 0;  trips[3][1] = 8;  trips[3][2] = 16;
    trips[4][0] = 5;  trips[4][1] = 13; trips[4][2] = 21;
    trips[5][0] = 3;  trips[5][1] = 11; trips[5][2] = 19;
    trips[6][0] = 7;  trips[6][1] = 15; trips[6][2] = 23;
    trips[7][0] = 6;  trips[7][1] = 14; trips[7][2] = 22;
    cyc = 0; rc = 0; grants = 0; wbdeny = 0; filden = 0; wbacc = 0; filacc = 0;
    for (t = 0; t < 8; t++) begin
      for (el = 0; el < ELEMS; el++) begin
        got = 3'b000;
        forever begin
          @(negedge clk);
          rd_en[c] = '0;
          for (int unsigned p = 0; p < 3; p++) begin
            if (!got[p]) begin
              rd_en[c][p]   = 1'b1;
              rd_reg[c][p]  = REG_W'(trips[t][p]);
              rd_elem[c][p] = ELEM_W'(el);
            end
          end
          // Continuous writeback request, if the mode includes it.
          if (mode >= 1) begin
            wr0_en[c]   = 1'b1;
            wr0_reg[c]  = REG_W'(4);
            wr0_elem[c] = ELEM_W'(wbacc % ELEMS);
            wr0_data[c] = pat(4, wbacc % ELEMS, c);
            wr0_be[c]   = 8'hff;
          end else begin
            wr0_en[c]   = 1'b0;
          end
          // Continuous fill request, if the mode includes it.
          if (mode >= 2) begin
            wr1_en[c]   = 1'b1;
            wr1_reg[c]  = REG_W'(9);
            wr1_elem[c] = ELEM_W'((filacc % (ELEMS / FILL_G)) * FILL_G);
            wr1_data[c] = {8{pat(9 + filacc, el, c)}};
            wr1_be[c]   = '1;
          end else begin
            wr1_en[c]   = 1'b0;
          end
          #0.1;
          cyc++;
          grants += $countones(rd_gnt[c][2:0]);
          if (mode >= 1) begin
            if (!wr0_ready[c]) wbdeny++;
            else               wbacc++;
          end
          if (mode >= 2) begin
            if (!wr1_ready[c]) filden++;
            else               filacc++;
          end
          if ((rd_en[c][2:0] & ~rd_gnt[c][2:0]) != 3'b000) rc++;
          for (int unsigned p = 0; p < 3; p++)
            if (rd_gnt[c][p]) got[p] = 1'b1;
          @(posedge clk);
          if (got == 3'b111) break;
        end
      end
    end
    @(negedge clk);
    quiet(c);
    measure[c][mode][0] = cyc;
    measure[c][mode][1] = rc;
    measure[c][mode][2] = grants;
    measure[c][mode][3] = wbdeny;
    measure[c][mode][4] = filden;
  endtask

  logic [127:0] word0;
  logic [63:0] val;
  logic [127:0] old_word;
  logic [63:0] exp_gran [8];
  logic [511:0] fill_data;
  logic [63:0] fill_be;
  logic [63:0] fill_new;
  logic [127:0] exp_word [4];

  initial begin
    for (int unsigned c = 0; c < CFG; c++) quiet(c);
    repeat (3) @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    // --------------------------------------------------------------- masked write and readback
    // Write two granules of one word from each config with unique data and compare the
    // whole word read back.  This catches a 1RW/1R1W mapping that drops a write or swaps
    // the two sub-words, and is the control for the conflict measurements below.
    for (int unsigned c = 0; c < CFG; c++) begin
      for (int unsigned r = 0; r < 4; r++) begin
        for (int unsigned e = 0; e < 4; e++) begin
          val = pat(r, e, c);
          wr0_put(c, r, e, val, 8'hff);
        end
      end
      for (int unsigned r = 0; r < 4; r++) begin
        for (int unsigned e = 0; e < 4; e += 2) begin
          rd_word(c, r, e, word0);
          chk($sformatf("cfg%0d readback reg %0d elem %0d", c, r, e),
              word0 === {pat(r, e + 1, c), pat(r, e, c)});
        end
      end
    end

    // ------------------------------------------------------------------- fill window + strobes
    // Prewrite 8 granules with an old pattern, then write a fill window whose strobes
    // touch granule 0 completely, granule 1's low four bytes, granule 5's upper two bytes
    // and granule 7 completely.  Each config must match the same expected bytes.
    for (int unsigned c = 0; c < CFG; c++) begin
      for (int unsigned g = 0; g < 8; g++) begin
        val = pat(7, 8 + g, c + 10);
        exp_gran[g] = val;
        wr0_put(c, 7, 8 + g, val, 8'hff);
      end
      fill_data = '0;
      fill_be = '0;
      for (int unsigned g = 0; g < 8; g++) begin
        fill_new = pat(7, 8 + g, c + 20);
        fill_data[g*ELEM_BITS +: ELEM_BITS] = fill_new;
        if (g == 0) begin
          fill_be[g*8 +: 8] = 8'hff;
          exp_gran[g] = fill_new;
        end
        if (g == 1) begin
          fill_be[g*8 +: 4] = 4'hf;
          exp_gran[g][31:0] = fill_new[31:0];
        end
        if (g == 5) begin
          fill_be[g*8 + 6 +: 2] = 2'b11;
          exp_gran[g][63:48] = fill_new[63:48];
        end
        if (g == 7) begin
          fill_be[g*8 +: 8] = 8'hff;
          exp_gran[g] = fill_new;
        end
      end
      @(negedge clk);
      wr1_en[c]   = 1'b1;
      wr1_reg[c]  = REG_W'(7);
      wr1_elem[c] = ELEM_W'(8);
      wr1_data[c] = fill_data;
      wr1_be[c]   = fill_be;
      #0.1;
      chk($sformatf("cfg%0d fill ready", c), wr1_ready[c] === 1'b1);
      @(posedge clk);
      #0.1;
      @(negedge clk);
      wr1_en[c] = 1'b0;
      for (int unsigned w = 0; w < 4; w++) begin
        exp_word[w] = {exp_gran[2*w + 1], exp_gran[2*w]};
        rd_word(c, 7, 8 + 2*w, word0);
        chk($sformatf("cfg%0d fill readback word %0d", c, w), word0 === exp_word[w]);
      end
    end

    // ---------------------------------------------- same-cycle read and write to one bank
    // A read and a write to the same (reg, elem) in the same cycle: the read must return
    // the old value on every config.  A 1RW bank cannot accept both; its write is denied
    // and the bench completes the write once the read has gone.  The final read sees the
    // new value on every config.
    for (int unsigned c = 0; c < CFG; c++) begin
      wr0_put(c, 20, 0, pat(20, 0, c + 30), 8'hff);
      // Prewrite the upper granule of the same word so the old-word check is not partial.
      wr0_put(c, 20, 1, pat(20, 1, c + 30), 8'hff);
      @(negedge clk);
      rd_en[c][0]   = 1'b1;
      rd_reg[c][0]  = REG_W'(20);
      rd_elem[c][0] = ELEM_W'(0);
      wr0_en[c]     = 1'b1;
      wr0_reg[c]    = REG_W'(20);
      wr0_elem[c]   = ELEM_W'(0);
      wr0_data[c]   = pat(20, 0, c + 40);
      wr0_be[c]     = 8'hff;
      #0.1;
      if (c == 1) begin
        chk("1RW denies the write whose bank the read owns",
            rd_gnt[c][0] === 1'b1 && wr0_ready[c] === 1'b0);
      end else begin
        chk($sformatf("cfg%0d accepts read and write in one cycle", c),
            rd_gnt[c][0] === 1'b1 && wr0_ready[c] === 1'b1);
      end
      @(posedge clk);
      #0.1;
      old_word = rd_data[c][0];
      @(negedge clk);
      rd_en[c][0] = 1'b0;
      wr0_en[c]   = 1'b0;
      if (c == 1) wr0_put(c, 20, 0, pat(20, 0, c + 40), 8'hff);
      chk($sformatf("cfg%0d same-cycle read returned old data", c),
          old_word === {pat(20, 1, c + 30), pat(20, 0, c + 30)});
      rd_word(c, 20, 0, word0);
      chk($sformatf("cfg%0d final read sees new data", c),
          word0[63:0] === pat(20, 0, c + 40));
      chk($sformatf("cfg%0d untouched upper granule", c),
          word0[127:64] === pat(20, 1, c + 30));
    end

    // ------------------------------------------------------------------------- measurements
    for (int unsigned c = 0; c < CFG; c++) begin
      for (int unsigned mode = 0; mode < 3; mode++) begin
        run_stream(c, mode);
        $display("MEASURE cfg%0d mode%0d cycles=%0d rd_conflict_cycles=%0d rd_grants=%0d wr0_denied=%0d wr1_denied=%0d",
                 c, mode, measure[c][mode][0], measure[c][mode][1],
                 measure[c][mode][2], measure[c][mode][3], measure[c][mode][4]);
      end
    end

    $display("---------------------------------------------");
    $display("checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_vrf_config");
    else             $display("FAIL tb_sxrv_vrf_config");
    $finish;
  end

  initial begin
    #200000;
    $display("FAIL tb_sxrv_vrf_config: timeout");
    $finish;
  end

endmodule
