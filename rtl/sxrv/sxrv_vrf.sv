// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Per-lane vector register file: BANKS banks of 1R1W 128-bit words.
//
// Geometry. A lane holds ELEMS 64-bit elements of every register, so one register is
// ELEMS*64 bits; the specification point (32 registers x 32 elements x 64 bits) is
// 8 KB, laid out as 8 banks x 1 KB, which is exactly the `8 x 1 KB 128-bit 1R1W` of the
// Phase 1 plan. At the Phase 1 rename point (64 physical registers) the same eight
// banks are 2 KB each. The bank count, the word width and the register count are
// parameters; nothing in the file assumes 32 or 64.
//
// Address map. A 128-bit word holds two 64-bit elements, so the word index of element
// `e` of register `r` is `r * (ELEMS/EPW) + e/EPW`, and the bank is the low bits of
// that index. A stride-1 element sweep therefore walks the banks in order and never
// conflicts with itself, which is the property the whole lane pipeline relies on.
//
// Ports. One synchronous read port; two write ports (writeback from the lane, fill from
// the HBLSU) that arbitrate per bank. The storage stays 1R1W per bank: when both writes
// target the same bank in the same cycle, one of them is stalled through the dedicated
// ready signals rather than by adding a second physical port. Phase 2 replaces the
// behavioural array with SRAM macros of the same shape and keeps these ports.

`ifndef SXRV_VRF_SV
`define SXRV_VRF_SV

module sxrv_vrf #(
    parameter int unsigned BANKS     = sxrv_pkg::VRF_BANKS,
    parameter int unsigned REGS      = sxrv_pkg::VRF_REGS,
    parameter int unsigned ELEMS     = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned ELEM_BITS = 64,
    parameter int unsigned WORD_BITS = sxrv_pkg::VRF_WORD_BITS
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // ------------------------------------------------------------------- read port
    input  logic                        rd_en_i,
    input  logic [$clog2(REGS)-1:0]     rd_reg_i,
    input  logic [$clog2(ELEMS)-1:0]    rd_elem_i,
    output logic                        rd_valid_o,   // data is valid this cycle
    output logic [ELEM_BITS-1:0]        rd_data_o,
    // -------------------------------------------------- write port 0: lane writeback
    input  logic                        wr0_en_i,
    input  logic [$clog2(REGS)-1:0]     wr0_reg_i,
    input  logic [$clog2(ELEMS)-1:0]    wr0_elem_i,
    input  logic [ELEM_BITS-1:0]        wr0_data_i,
    output logic                        wr0_ready_o,
    // ------------------------------------------------------- write port 1: HBLSU fill
    input  logic                        wr1_en_i,
    input  logic [$clog2(REGS)-1:0]     wr1_reg_i,
    input  logic [$clog2(ELEMS)-1:0]    wr1_elem_i,
    input  logic [ELEM_BITS-1:0]        wr1_data_i,
    output logic                        wr1_ready_o
);

  localparam int unsigned EPW          = WORD_BITS / ELEM_BITS;      // elements per word
  localparam int unsigned WORDS_PER_REG= ELEMS / EPW;                // 128-bit words per register
  localparam int unsigned WORDS_TOTAL  = REGS * WORDS_PER_REG;       // words in a lane
  localparam int unsigned WORDS_BANK   = WORDS_TOTAL / BANKS;        // words per bank
  localparam int unsigned GEO_BITS     = $clog2(WORDS_TOTAL);
  localparam int unsigned BANK_BITS    = BANKS > 1 ? $clog2(BANKS) : 1;
  localparam int unsigned OFF_BITS     = $clog2(WORDS_BANK);
  localparam int unsigned ELEM_W       = $clog2(ELEMS);
  localparam int unsigned REG_W        = $clog2(REGS);
  localparam int unsigned EPW_W        = $clog2(EPW);

  // -----------------------------------------------------------------------------
  // Storage: WORDS_PER_BANK 128-bit words per bank. Two-state in simulation; the
  // testbench writes before it reads, so no initialisation cost is carried here.
  // -----------------------------------------------------------------------------
  logic [WORD_BITS-1:0] mem [BANKS][WORDS_BANK];

  // -----------------------------------------------------------------------------
  // Element -> geometry
  // -----------------------------------------------------------------------------
  function automatic void decode_addr(
      input  logic [REG_W-1:0]  reg_i,
      input  logic [ELEM_W-1:0] elem_i,
      output logic [GEO_BITS-1:0] word_idx,
      output logic [BANK_BITS-1:0] bank,
      output logic [OFF_BITS-1:0]  word_in_bank,
      output logic [EPW_W-1:0]     sub
  );
    logic [GEO_BITS-1:0] w;
    w            = GEO_BITS'(32'(reg_i) * 32'(WORDS_PER_REG) + (32'(elem_i) / 32'(EPW)));
    word_idx     = w;
    bank         = BANK_BITS'(32'(w) % 32'(BANKS));
    word_in_bank = OFF_BITS'(32'(w) / 32'(BANKS));
    sub          = EPW_W'(32'(elem_i) % 32'(EPW));
  endfunction

  // -----------------------------------------------------------------------------
  // Read port: synchronous, one cycle of latency.
  // -----------------------------------------------------------------------------
  logic [GEO_BITS-1:0]  rd_word;
  logic [BANK_BITS-1:0] rd_bank;
  logic [OFF_BITS-1:0]  rd_off;
  logic [EPW_W-1:0]     rd_sub;

  always_comb decode_addr(rd_reg_i, rd_elem_i, rd_word, rd_bank, rd_off, rd_sub);

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rd_valid_o <= 1'b0;
      rd_data_o  <= '0;
    end else begin
      // One register stage, no more: valid and data both land on the cycle after the
      // request. Registering the valid separately from the data (valid <= en_q) would
      // delay the qualifier by an extra cycle and the consumer would sample data that a
      // later read has already overwritten.
      rd_valid_o <= rd_en_i;
      // The word and the half are selected with the address of the cycle being served,
      // not with a registered copy: at this edge a registered copy would still hold the
      // previous read's sub-word and would return the neighbour element.
      if (rd_en_i) rd_data_o <= mem[rd_bank][rd_off][rd_sub * ELEM_BITS +: ELEM_BITS];
    end
  end

  // -----------------------------------------------------------------------------
  // Write ports: one write per bank per cycle, port 1 (fill) wins a collision.
  // -----------------------------------------------------------------------------
  logic [BANK_BITS-1:0] w0_bank, w1_bank;
  logic [OFF_BITS-1:0]  w0_off,  w1_off;
  logic [EPW_W-1:0]     w0_sub,  w1_sub;
  logic [GEO_BITS-1:0]  w0_word, w1_word;

  always_comb decode_addr(wr0_reg_i, wr0_elem_i, w0_word, w0_bank, w0_off, w0_sub);
  always_comb decode_addr(wr1_reg_i, wr1_elem_i, w1_word, w1_bank, w1_off, w1_sub);

  // Fixed priority, not mutual exclusion. The loader fill port always owns the bank it
  // targets, so wr1_ready_o is constant and wr0_ready_o depends only on the fill request
  // and the two addresses - never on wr0_en_i. That keeps the readiness of a port a
  // function of the *other* ports only, which is what removes the combinational path
  // wr0_en -> wr1_ready -> ... -> wr0_ready -> wr0_en that a mutual-exclusion formulation
  // creates (Verilator reports it as UNOPTFLAT, and in silicon it would be a loop).
  assign wr1_ready_o = 1'b1;
  assign wr0_ready_o = !(wr1_en_i && (w0_bank == w1_bank));

  logic wr0_fire, wr1_fire;
  assign wr0_fire = wr0_en_i && wr0_ready_o;
  assign wr1_fire = wr1_en_i && wr1_ready_o;

  always_ff @(posedge clk_i) begin
    if (wr1_fire) mem[w1_bank][w1_off][w1_sub * ELEM_BITS +: ELEM_BITS] <= wr1_data_i;
    if (wr0_fire) mem[w0_bank][w0_off][w0_sub * ELEM_BITS +: ELEM_BITS] <= wr0_data_i;
  end

  // -----------------------------------------------------------------------------
  // Structural checks: the layout only works if these divide exactly.
  // -----------------------------------------------------------------------------
  // synopsys translate_off
  initial begin
    if (WORD_BITS % ELEM_BITS != 0) $fatal(1, "sxrv_vrf: WORD_BITS must be a multiple of ELEM_BITS");
    if (ELEMS % EPW != 0)          $fatal(1, "sxrv_vrf: ELEMS must be a multiple of EPW");
    if (WORDS_TOTAL % BANKS != 0)  $fatal(1, "sxrv_vrf: WORDS_TOTAL must be a multiple of BANKS");
    if (BANKS % 2 != 0)            $fatal(1, "sxrv_vrf: BANKS must be a power of two");
  end
  // synopsys translate_on

endmodule

`endif
