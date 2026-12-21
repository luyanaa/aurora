// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The accumulator pool: `TILES` accumulator tiles behind one coordinate port.
//
// Why. `sxrv_mx_acc` is one tile because the bank mapping (`bank = r ^ c`) is what makes a row and a
// column both conflict-free, and that mapping has nothing to say about which *tile* is being read.
// A GEMM accumulating into one C tile needs one; a program that keeps two blocks of C resident needs
// two, and the ISA change this module lands with (`acc_id`, three bits) says eight. Eight 32 x 32
// FP32 tiles are 32 KiB - the accumulator pool of reports/16 section 16.8, not a new structure.
//
// What it is not. There is no allocation, no renaming and no commit: `acc_id` names a tile the
// program owns, and a pass reads or writes exactly that one. Tile-level renaming (a speculative
// mapping beside a committed one, committed at retire) is the next step and a different module; the
// reason to keep them apart is that a pool of tiles is storage and a rename map is *timing* - one
// commit per instruction, and the point of the map is what happens when an instruction is squashed.
//
// Ports. One write port and one read port, each with a tile id, exactly as `sxrv_mx_acc` has one of
// each: the block drives the write while it stores and the read while it loads, and the id is the
// one the instruction named. A read of a tile that was never written returns whatever the flops hold
// - the pool has no validity to offer, because validity is the *shadow's* property in `sxrv_mx_block`
// and the instruction stream's (a tile is architectural after its store, and the decode refuses a
// pass that would read a tile nobody loaded).

`ifndef SXRV_MX_ACC_POOL_SV
`define SXRV_MX_ACC_POOL_SV

module sxrv_mx_acc_pool #(
    // Elements per side of one tile: 32 is the die (4 KiB each, 32 KiB for eight).
    parameter int unsigned N     = 32,
    parameter int unsigned DW    = 32,
    // Tiles. Eight is what the three-bit `acc_id` of `vmmacc` can name.
    parameter int unsigned TILES = 8
) (
    input  logic                     clk_i,
    input  logic                     rst_ni,
    // ---------------------------------------------------------------- write: one row a cycle
    input  logic                     wr_en_i,
    input  logic [$clog2(TILES)-1:0] wr_id_i,
    input  logic [$clog2(N)-1:0]     wr_row_i,
    input  logic [N-1:0][DW-1:0]     wr_data_i,
    // ---------------------------------------------------------------- read: row or column
    input  logic                     rd_en_i,
    input  logic [$clog2(TILES)-1:0] rd_id_i,
    input  logic                     rd_sel_i,   // 0 = row (bank stride 1), 1 = column
    input  logic [$clog2(N)-1:0]     rd_idx_i,
    output logic [N-1:0][DW-1:0]     rd_data_o,
    // The bank each read word came from, passed through from the tile being read: a bench checks
    // that a row and a column are both conflict-free, and it can only do that per tile.
    output logic [N-1:0][$clog2(N)-1:0] rd_bank_o
);

  logic [TILES-1:0][N-1:0][DW-1:0]     tile_out;
  logic [TILES-1:0][N-1:0][$clog2(N)-1:0] bank_out;

  for (genvar t = 0; t < TILES; t++) begin : g_tile
    sxrv_mx_acc #(
        .N (N),
        .DW(DW)
    ) i_acc (
        .clk_i     (clk_i),
        .rst_ni    (rst_ni),
        .wr_en_i   (wr_en_i && (wr_id_i == $clog2(TILES)'(t))),
        .wr_row_i  (wr_row_i),
        .wr_data_i (wr_data_i),
        .rd_en_i   (rd_en_i && (rd_id_i == $clog2(TILES)'(t))),
        .rd_sel_i  (rd_sel_i),
        .rd_idx_i  (rd_idx_i),
        .rd_data_o (tile_out[t]),
        .rd_bank_o (bank_out[t])
    );
  end

  assign rd_data_o = tile_out[rd_id_i];
  assign rd_bank_o = bank_out[rd_id_i];

endmodule

`endif // SXRV_MX_ACC_POOL_SV
