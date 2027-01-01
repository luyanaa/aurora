// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Bank-sized SRAM stand-ins for the vector register file.
//
// The register file is an array in RTL only so that simulation needs no macro model.
// A lane's slice is 16 KiB at the P64 point (64 physical registers x 32 elements x
// 64 bit), and 16 KiB of flops is the area a register file should not be: a register file
// is a memory, not 128 kbit of flip-flops with a read mux.  Two implementations are
// provided here for the two bank geometries the review asked for:
//
//   * `sxrv_sram_1rw`  - one read or one write access per cycle (single port).  Eight
//                        banks per lane at 128 words x 128 bit = 2 KiB per bank.
//                        The IHP macro mapping is 4 x RM_IHPSG13_1P_64x64 (two
//                        half-depth banks by two 64-bit width slices).
//   * `sxrv_sram_1r1w` - one read and one write per cycle on independent ports.
//                        Four banks per lane at 256 words x 128 bit = 4 KiB per bank.
//                        The IHP macro mapping is 4 x RM_IHPSG13_2P_256x32 (one
//                        port per access, four 32-bit width slices).
//
// Behaviour is the vendor macro's: address/control sampled at the clock edge, read
// data updated after that edge (one cycle of latency), write mask per bit (the bytes
// of the vector bus expanded to eight bits each by the register file), and a read
// that shares an address with a write returns the old word (non-blocking assignment).
//
// `SXRV_SRAM_IHP` replaces the behavioural array with the real macro instances for
// simulation against the IHP Verilog models.  Without that define this file is the
// behavioural memory that the register-file tests and the bank-conflict runs use;
// for synthesis the wrapper is a macro boundary and is black-boxed by the PPA flow,
// exactly as the FP macro is.
`ifndef SXRV_SRAM_SV
`define SXRV_SRAM_SV

module sxrv_sram_1rw #(
    parameter int unsigned DEPTH = 128,
    parameter int unsigned WIDTH = 128,
    parameter int unsigned AW    = (DEPTH > 1) ? $clog2(DEPTH) : 1
) (
    input  logic             clk_i,
    input  logic             en_i,     // access this cycle
    input  logic             we_i,     // 1 = write, 0 = read (mutually exclusive)
    input  logic [AW-1:0]    addr_i,
    input  logic [WIDTH-1:0] wdata_i,
    input  logic [WIDTH-1:0] wmask_i,  // bit mask: mask bit 1 = write that bit
    output logic [WIDTH-1:0] rdata_o
);

`ifdef SXRV_SRAM_IHP

  generate
    if (DEPTH == 128 && WIDTH == 128) begin : gen_ihp_1rw_128x128
      // 4 x RM_IHPSG13_1P_64x64: addr[6] is the depth half, {hi,lo} are the two
      // 64-bit slices of the 128-bit word.  A_DLY must be tied high in the vendor
      // model; the BIST pins are idle.
      logic hi_q;
      logic [63:0] d00, d01, d10, d11;

      always_ff @(posedge clk_i)
        if (en_i && !we_i) hi_q <= addr_i[6];

      RM_IHPSG13_1P_64x64_c2_bm_bist u_d0_s0 (
          .A_CLK(clk_i), .A_MEN(en_i && (addr_i[6] == 1'b0)),
          .A_WEN(we_i), .A_REN(!we_i), .A_ADDR(addr_i[5:0]),
          .A_DIN(wdata_i[63:0]), .A_DLY(1'b1), .A_DOUT(d00),
          .A_BM(wmask_i[63:0]),
          .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
          .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(6'd0),
          .A_BIST_DIN(64'd0), .A_BIST_BM(64'd0)
      );
      RM_IHPSG13_1P_64x64_c2_bm_bist u_d0_s1 (
          .A_CLK(clk_i), .A_MEN(en_i && (addr_i[6] == 1'b0)),
          .A_WEN(we_i), .A_REN(!we_i), .A_ADDR(addr_i[5:0]),
          .A_DIN(wdata_i[127:64]), .A_DLY(1'b1), .A_DOUT(d01),
          .A_BM(wmask_i[127:64]),
          .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
          .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(6'd0),
          .A_BIST_DIN(64'd0), .A_BIST_BM(64'd0)
      );
      RM_IHPSG13_1P_64x64_c2_bm_bist u_d1_s0 (
          .A_CLK(clk_i), .A_MEN(en_i && (addr_i[6] == 1'b1)),
          .A_WEN(we_i), .A_REN(!we_i), .A_ADDR(addr_i[5:0]),
          .A_DIN(wdata_i[63:0]), .A_DLY(1'b1), .A_DOUT(d10),
          .A_BM(wmask_i[63:0]),
          .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
          .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(6'd0),
          .A_BIST_DIN(64'd0), .A_BIST_BM(64'd0)
      );
      RM_IHPSG13_1P_64x64_c2_bm_bist u_d1_s1 (
          .A_CLK(clk_i), .A_MEN(en_i && (addr_i[6] == 1'b1)),
          .A_WEN(we_i), .A_REN(!we_i), .A_ADDR(addr_i[5:0]),
          .A_DIN(wdata_i[127:64]), .A_DLY(1'b1), .A_DOUT(d11),
          .A_BM(wmask_i[127:64]),
          .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
          .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(6'd0),
          .A_BIST_DIN(64'd0), .A_BIST_BM(64'd0)
      );

      assign rdata_o = hi_q ? {d11, d10} : {d01, d00};
    end else begin : gen_unsupported
      initial $fatal(1, "sxrv_sram_1rw: no IHP macro mapping for %0d x %0d",
                     DEPTH, WIDTH);
    end
  endgenerate

`else

  logic [WIDTH-1:0] mem [DEPTH];

  always_ff @(posedge clk_i) begin
    if (en_i && we_i)
      mem[addr_i] <= (mem[addr_i] & ~wmask_i) | (wdata_i & wmask_i);
    else if (en_i)
      rdata_o <= mem[addr_i];
  end

`endif

endmodule

module sxrv_sram_1r1w #(
    parameter int unsigned DEPTH = 256,
    parameter int unsigned WIDTH = 128,
    parameter int unsigned AW    = (DEPTH > 1) ? $clog2(DEPTH) : 1
) (
    input  logic             clk_i,
    input  logic             rd_en_i,
    input  logic [AW-1:0]    rd_addr_i,
    output logic [WIDTH-1:0] rd_data_o,
    input  logic             wr_en_i,
    input  logic [AW-1:0]    wr_addr_i,
    input  logic [WIDTH-1:0] wr_data_i,
    input  logic [WIDTH-1:0] wr_mask_i
);

`ifdef SXRV_SRAM_IHP

  generate
    if (DEPTH == 256 && WIDTH == 128) begin : gen_ihp_1r1w_256x128
      // 4 x RM_IHPSG13_2P_256x32: A is the write port, B the read port, 32-bit
      // slices form the 128-bit word.  Both ports have their own address; this is
      // the 1R1W geometry of the four-bank configuration.
      RM_IHPSG13_2P_256x32_c2_bm_bist u_s0 (
          .A_CLK(clk_i), .A_MEN(wr_en_i), .A_WEN(wr_en_i), .A_REN(1'b0),
          .A_ADDR(wr_addr_i), .A_DIN(wr_data_i[31:0]), .A_DLY(1'b1),
          .A_DOUT(), .A_BM(wr_mask_i[31:0]),
          .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
          .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0),
          .A_BIST_DIN(32'd0), .A_BIST_BM(32'd0),
          .B_CLK(clk_i), .B_MEN(rd_en_i), .B_WEN(1'b0), .B_REN(rd_en_i),
          .B_ADDR(rd_addr_i), .B_DIN(32'd0), .B_DLY(1'b1),
          .B_DOUT(rd_data_o[31:0]), .B_BM(32'd0),
          .B_BIST_CLK(1'b0), .B_BIST_EN(1'b0), .B_BIST_MEN(1'b0),
          .B_BIST_WEN(1'b0), .B_BIST_REN(1'b0), .B_BIST_ADDR(8'd0),
          .B_BIST_DIN(32'd0), .B_BIST_BM(32'd0)
      );
      RM_IHPSG13_2P_256x32_c2_bm_bist u_s1 (
          .A_CLK(clk_i), .A_MEN(wr_en_i), .A_WEN(wr_en_i), .A_REN(1'b0),
          .A_ADDR(wr_addr_i), .A_DIN(wr_data_i[63:32]), .A_DLY(1'b1),
          .A_DOUT(), .A_BM(wr_mask_i[63:32]),
          .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
          .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0),
          .A_BIST_DIN(32'd0), .A_BIST_BM(32'd0),
          .B_CLK(clk_i), .B_MEN(rd_en_i), .B_WEN(1'b0), .B_REN(rd_en_i),
          .B_ADDR(rd_addr_i), .B_DIN(32'd0), .B_DLY(1'b1),
          .B_DOUT(rd_data_o[63:32]), .B_BM(32'd0),
          .B_BIST_CLK(1'b0), .B_BIST_EN(1'b0), .B_BIST_MEN(1'b0),
          .B_BIST_WEN(1'b0), .B_BIST_REN(1'b0), .B_BIST_ADDR(8'd0),
          .B_BIST_DIN(32'd0), .B_BIST_BM(32'd0)
      );
      RM_IHPSG13_2P_256x32_c2_bm_bist u_s2 (
          .A_CLK(clk_i), .A_MEN(wr_en_i), .A_WEN(wr_en_i), .A_REN(1'b0),
          .A_ADDR(wr_addr_i), .A_DIN(wr_data_i[95:64]), .A_DLY(1'b1),
          .A_DOUT(), .A_BM(wr_mask_i[95:64]),
          .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
          .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0),
          .A_BIST_DIN(32'd0), .A_BIST_BM(32'd0),
          .B_CLK(clk_i), .B_MEN(rd_en_i), .B_WEN(1'b0), .B_REN(rd_en_i),
          .B_ADDR(rd_addr_i), .B_DIN(32'd0), .B_DLY(1'b1),
          .B_DOUT(rd_data_o[95:64]), .B_BM(32'd0),
          .B_BIST_CLK(1'b0), .B_BIST_EN(1'b0), .B_BIST_MEN(1'b0),
          .B_BIST_WEN(1'b0), .B_BIST_REN(1'b0), .B_BIST_ADDR(8'd0),
          .B_BIST_DIN(32'd0), .B_BIST_BM(32'd0)
      );
      RM_IHPSG13_2P_256x32_c2_bm_bist u_s3 (
          .A_CLK(clk_i), .A_MEN(wr_en_i), .A_WEN(wr_en_i), .A_REN(1'b0),
          .A_ADDR(wr_addr_i), .A_DIN(wr_data_i[127:96]), .A_DLY(1'b1),
          .A_DOUT(), .A_BM(wr_mask_i[127:96]),
          .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
          .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0),
          .A_BIST_DIN(32'd0), .A_BIST_BM(32'd0),
          .B_CLK(clk_i), .B_MEN(rd_en_i), .B_WEN(1'b0), .B_REN(rd_en_i),
          .B_ADDR(rd_addr_i), .B_DIN(32'd0), .B_DLY(1'b1),
          .B_DOUT(rd_data_o[127:96]), .B_BM(32'd0),
          .B_BIST_CLK(1'b0), .B_BIST_EN(1'b0), .B_BIST_MEN(1'b0),
          .B_BIST_WEN(1'b0), .B_BIST_REN(1'b0), .B_BIST_ADDR(8'd0),
          .B_BIST_DIN(32'd0), .B_BIST_BM(32'd0)
      );
    end else begin : gen_unsupported
      initial $fatal(1, "sxrv_sram_1r1w: no IHP macro mapping for %0d x %0d",
                     DEPTH, WIDTH);
    end
  endgenerate

`else

  logic [WIDTH-1:0] mem [DEPTH];

  always_ff @(posedge clk_i) begin
    if (wr_en_i)
      mem[wr_addr_i] <= (mem[wr_addr_i] & ~wr_mask_i) | (wr_data_i & wr_mask_i);
    if (rd_en_i)
      rd_data_o <= mem[rd_addr_i];
  end

`endif

endmodule

`endif
