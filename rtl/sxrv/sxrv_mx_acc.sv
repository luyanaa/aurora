// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// One accumulator tile: N x N 32-bit elements, any full row and any full column in a single
// cycle, one row of write per cycle.
//
// This is the structure neither dependency has, and the reason is worth stating because it is
// the whole design. A matrix tile is read two ways: by *row* to feed the A operand and to write
// out a `.h` slice, and by *column* to feed B and to write out a `.v` slice - and `.v` is what
// gives `vst.acc` its zero-cost transpose (reports/04). A plain array cannot do both in one
// cycle, and a banked array does neither unless the bank mapping is chosen for it.
//
// The mapping is `bank = r ^ c`, `index = r`. Two properties follow, and both are checked in
// `verif/tb_sxrv_mx_acc.sv`:
//
//   * a full row r touches bank `r ^ c` for c = 0..N-1, which is every bank exactly once
//     (XOR with a constant is a permutation of the bank index);
//   * a full column c touches bank `r ^ c` for r = 0..N-1, likewise every bank exactly once,
//     while the *index* varies per bank (index = r), which a 1R1W bank handles because each
//     bank reads a different word of itself.
//
// So both accesses are conflict-free by construction, not by a swizzle that happens to work for
// one N. The cost is that a row's words are not contiguous anywhere, which is exactly why the
// 2D DMA and `vld.acc.h` have to know this module's mapping rather than a byte address - the
// interface below is in (row, column) coordinates and never in bytes.
//
// One read port, not two. Reading a row and a column in the same cycle would need 2N words out
// of N banks, i.e. two ports per bank or two cycles; the block's sequencer serialises them
// instead, and the count is one read per cycle either way.
//
// Storage is 1R1W per bank, which is what reports/04 specifies for the 32 KB pool (32 banks of
// 1 KB 1R1W SRAM, XOR-interleaved). Here it is modelled as flops so that it needs no SRAM
// macro to simulate; the port structure - not the cell - is the design, and swapping in the
// macro later changes no interface.

`ifndef SXRV_MX_ACC_SV
`define SXRV_MX_ACC_SV

module sxrv_mx_acc #(
    // N x N elements. 32 is the tile of reports/04 (32 x 32 x FP32 = 4 KiB); 4 is what the
    // bench elaborates.
    parameter int unsigned N  = 32,
    parameter int unsigned DW = 32
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // ---------------------------------------------------------------- write: one row a cycle
    input  logic                        wr_en_i,
    input  logic [$clog2(N)-1:0]        wr_row_i,
    input  logic [N-1:0][DW-1:0]        wr_data_i,
    // ---------------------------------------------------------------- read: row or column
    input  logic                        rd_en_i,
    input  logic                        rd_sel_i,   // 0 = row (bank stride 1), 1 = column
    input  logic [$clog2(N)-1:0]        rd_idx_i,
    output logic [N-1:0][DW-1:0]        rd_data_o,
    // ---------------------------------------------------------------- observation
    // The bank each read word came from, for the bench's conflict check: a full row or a full
    // column must produce N distinct values here, and a bench that reads them is checking the
    // mapping rather than the data.
    output logic [N-1:0][$clog2(N)-1:0] rd_bank_o
);

  localparam int unsigned IB = $clog2(N);

  // mem[bank][index]
  logic [N-1:0][N-1:0][DW-1:0] mem_q;
  logic [N-1:0][DW-1:0]        rd_q;
  logic [N-1:0][IB-1:0]        bank_q;

  // The bank of element (r, c) is r ^ c and its index within the bank is r. The write port
  // takes a row, so its banks are `wr_row_i ^ c` for c = 0..N-1 and its index is `wr_row_i`.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      for (int unsigned b = 0; b < N; b++)
        for (int unsigned i = 0; i < N; i++)
          mem_q[b][i] <= '{default: 1'b0};
    end else if (wr_en_i) begin
      for (int unsigned c = 0; c < N; c++)
        mem_q[wr_row_i ^ IB'(c)][wr_row_i] <= wr_data_i[c];
    end
  end

  // One read port. A row read walks c with the row fixed; a column read walks r with the
  // column fixed. Each bank supplies exactly one word either way.
  always_comb begin
    rd_q   = '0;
    bank_q = '0;
    for (int unsigned i = 0; i < N; i++) begin
      automatic logic [IB-1:0] bank;
      automatic logic [IB-1:0] index;
      if (rd_sel_i) begin
        bank  = IB'(i) ^ rd_idx_i;      // column rd_idx_i, row i
        index = IB'(i);
      end else begin
        bank  = rd_idx_i ^ IB'(i);      // row rd_idx_i, column i
        index = rd_idx_i;
      end
      rd_q[i]   = mem_q[bank][index];
      bank_q[i] = bank;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rd_data_o <= '0;
      rd_bank_o <= '0;
    end else if (rd_en_i) begin
      rd_data_o <= rd_q;
      rd_bank_o <= bank_q;
    end
  end

endmodule

`endif // SXRV_MX_ACC_SV
