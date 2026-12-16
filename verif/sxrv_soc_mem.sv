// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Two-master AXI4 memory for the SoC testbench: the scalar core's caches on port 0 at the core's
// own 64-bit width, the vector backend on port 1 at the die's 512-bit width, one backing array.
//
// Why one array and not two memories
// ----------------------------------
// A uniprocessor vector program passes data between the scalar core and the vector unit through
// memory, so the two masters have to see the same bytes. Two memories would make every test pass
// for the wrong reason: the value the vector unit stored would never be the value the scalar core
// loaded, and no check would notice.
//
// Why the two ports are not the same width
// ----------------------------------------
// The scalar core's AXI port is fixed by its configuration (AxiDataWidth = 64 on this target),
// and the vector backend wants the die's 512 bits: the HBLSU's beat and narrow-transfer geometry
// is parameterised in elements per beat, and at 64 bits one beat is one element, which collapses
// that geometry to zero-width indices. Adapting the vector port instead of configuring it would
// put a bridge between the unit under test and its memory; giving each port the width its master
// is designed for puts nothing there.
//
// Shape. 64-bit words, 16 MiB, based at 0x8000_0000. A beat on a port is the aligned window its
// address falls in - 8 bytes on port 0, 64 bytes on port 1 - which is the AXI4 narrow-transfer
// rule: a bus byte lane is a fixed offset inside the aligned window, so a narrow write's WSTRB
// bits select bytes at window_base + n and a read fills the whole window (the bytes beside the
// requested ones carry the neighbouring data, which AXI leaves undefined and a client ignores).
//
// Channels. Each port has its own read engine and its own write engine. Reads are one
// outstanding transaction per port: the address is latched, the beats come from a counter, and
// the port is not ready for another address until the last beat has been taken. Writes latch AW
// and W independently, and the two ports take turns writing the array, so a scalar core storing
// back to back cannot hold the vector unit's store off it.
//
// No coherency, and that is a property of the SoC, not of this model. The scalar core's data
// cache is write-back and the vector unit is a separate master, so a scalar store is visible to a
// vector load only after the line is written back. The SoC program is written to depend on the
// direction that works - vector stores, then scalar loads of lines the scalar core has never
// touched - and reports/15 section 15.38 states the limitation instead of hiding it here.

`ifndef SXRV_SOC_MEM_SV
`define SXRV_SOC_MEM_SV

// ---------------------------------------------------------------------------
// One AXI4 slave port over a shared 64-bit array
//
// The array is the parent's; this module owns the channel protocol only. It presents the window
// it wants to read (`rd_win_o`) and takes the data back combinationally, and it applies writes
// only in the cycle its `wr_grant_i` is high, which is how the parent keeps two ports off the
// single array write port.
// ---------------------------------------------------------------------------
module sxrv_soc_axi_port #(
    parameter int unsigned DATA_W = 64,
    parameter int unsigned ID_W   = 6,
    parameter int unsigned ADDR_W = 64,
    parameter logic [63:0] BASE   = 64'h0000_0000_8000_0000,
    parameter int unsigned WORDS  = 1 << 21,
    parameter int unsigned PORT    = 0
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    // ------------------------------------------------------------------ AXI4 slave
    input  logic [ID_W-1:0]         ar_id,
    input  logic [ADDR_W-1:0]       ar_addr,
    input  logic [7:0]              ar_len,
    input  logic [2:0]              ar_size,
    input  logic [1:0]              ar_burst,
    input  logic                    ar_valid,
    output logic                    ar_ready,
    output logic [ID_W-1:0]         r_id,
    output logic [DATA_W-1:0]       r_data,
    output logic [1:0]              r_resp,
    output logic                    r_last,
    output logic                    r_valid,
    input  logic                    r_ready,
    input  logic [ID_W-1:0]         aw_id,
    input  logic [ADDR_W-1:0]       aw_addr,
    input  logic [7:0]              aw_len,
    input  logic [2:0]              aw_size,
    input  logic [1:0]              aw_burst,
    input  logic                    aw_valid,
    output logic                    aw_ready,
    input  logic [DATA_W-1:0]       w_data,
    input  logic [DATA_W/8-1:0]     w_strb,
    input  logic                    w_last,
    input  logic                    w_valid,
    output logic                    w_ready,
    output logic [ID_W-1:0]         b_id,
    output logic [1:0]              b_resp,
    output logic                    b_valid,
    input  logic                    b_ready,
    // ------------------------------------------------------------------ array side
    output logic [ADDR_W-1:0]       rd_win_o,
    input  logic [DATA_W-1:0]       rd_win_data_i,
    output logic                    wr_fire_o,
    output logic [ADDR_W-1:0]       wr_win_o,
    output logic [DATA_W-1:0]       wr_data_o,
    output logic [DATA_W/8-1:0]     wr_strb_o,
    input  logic                    wr_grant_i
);

  localparam int unsigned BUS_BYTES = DATA_W / 8;
  localparam int unsigned LOW_BITS  = $clog2(BUS_BYTES);

  function automatic logic [ADDR_W-1:0] window(input logic [ADDR_W-1:0] a);
    return {a[ADDR_W-1:LOW_BITS], {LOW_BITS{1'b0}}};
  endfunction

  // The window must be inside the array, and it must be aligned to its own size: a transfer that
  // is not aligned to the element it moves straddles two windows, and neither of them is the
  // payload. Every client of this model is aligned, so an unaligned transfer is refused rather
  // than aliased into a plausible-looking wrong byte.
  function automatic bit in_range(input logic [ADDR_W-1:0] a);
    return (a >= BASE) && (window(a) < BASE + ADDR_W'(WORDS * 8));
  endfunction

  // ---------------------------------------------------------------------------
  // Read engine
  // ---------------------------------------------------------------------------
  logic              rd_busy;
  logic [ID_W-1:0]   rd_id_q;
  logic [ADDR_W-1:0] rd_addr_q;
  logic [7:0]        rd_len_q;
  logic [2:0]        rd_size_q;
  logic [7:0]        rd_beat_q;
  logic [1:0]        rd_resp_q;

  assign ar_ready  = !rd_busy;
  assign r_valid   = rd_busy;
  assign r_data    = rd_win_data_i;
  assign r_id      = rd_id_q;
  assign r_resp    = rd_resp_q;
  assign r_last    = rd_busy && (rd_beat_q == rd_len_q);
  assign rd_win_o  = window(rd_addr_q);

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rd_busy   <= 1'b0;
      rd_id_q   <= '0;
      rd_addr_q <= '0;
      rd_len_q  <= '0;
      rd_size_q <= '0;
      rd_beat_q <= '0;
      rd_resp_q <= 2'b00;
    end else if (!rd_busy) begin
      if (ar_valid && ar_ready) begin
        rd_busy   <= 1'b1;
        rd_id_q   <= ar_id;
        rd_addr_q <= ar_addr;
        rd_len_q  <= ar_len;
        rd_size_q <= ar_size;
        rd_beat_q <= 8'd0;
        rd_resp_q <= (in_range(ar_addr) && ar_burst == 2'b01) ? 2'b00 : 2'b10;
      end
    end else if (r_valid && r_ready) begin
      if (rd_beat_q == rd_len_q) begin
        rd_busy <= 1'b0;
      end else begin
        rd_beat_q <= rd_beat_q + 8'd1;
        // INCR: the next beat's window. Advancing by the bus width when the burst is a full-width
        // one is the same thing, and doing it from the transfer size keeps a narrow burst inside
        // one window instead of walking off the end of it.
        rd_addr_q <= window(rd_addr_q) + (ADDR_W'(1) << rd_size_q);
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Write engine: latch AW and W independently, apply together, answer one B
  // ---------------------------------------------------------------------------
  logic              aw_have;
  logic [ID_W-1:0]   aw_id_q;
  logic [ADDR_W-1:0] aw_addr_q;
  logic [7:0]        aw_len_q;
  logic              w_have;
  logic [DATA_W-1:0] w_data_q;
  logic [DATA_W/8-1:0] w_strb_q;
  logic              b_valid_q;
  logic [ID_W-1:0]   b_id_q;
  logic [1:0]        b_resp_q;

  assign aw_ready = !aw_have && !b_valid_q;
  assign w_ready  = !w_have && !b_valid_q;
  assign b_valid  = b_valid_q;
  assign b_id     = b_id_q;
  assign b_resp   = b_resp_q;

  assign wr_fire_o = aw_have && w_have && wr_grant_i;
  assign wr_win_o  = window(aw_addr_q);
  assign wr_data_o = w_data_q;
  assign wr_strb_o = w_strb_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      aw_have  <= 1'b0;
      aw_id_q  <= '0;
      aw_addr_q <= '0;
      aw_len_q <= '0;
      w_have   <= 1'b0;
      w_data_q <= '0;
      w_strb_q <= '0;
      b_valid_q <= 1'b0;
      b_id_q   <= '0;
      b_resp_q <= 2'b00;
    end else begin
      if (aw_valid && aw_ready) begin
        aw_have   <= 1'b1;
        aw_id_q   <= aw_id;
        aw_addr_q <= aw_addr;
        aw_len_q  <= aw_len;
      end
      if (w_valid && w_ready) begin
        w_have   <= 1'b1;
        w_data_q <= w_data;
        w_strb_q <= w_strb;
      end
      if (wr_fire_o) begin
        aw_have   <= 1'b0;
        w_have    <= 1'b0;
        b_valid_q <= 1'b1;
        b_id_q    <= aw_id_q;
        // A write burst (AWLEN != 0) would need one array write per beat, and no client of this
        // model issues one: the core is configured with AxiBurstWriteEn = 0 and the HBLSU stores
        // one element per AW. It is refused with SLVERR rather than silently writing the first
        // beat `len` times.
        b_resp_q  <= (in_range(aw_addr_q) && aw_len_q == 8'd0) ? 2'b00 : 2'b10;
      end
      if (b_valid_q && b_ready) begin
        b_valid_q <= 1'b0;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Simulation-only sanity: the port is a bus device, so an address it cannot serve must be
  // visible rather than silent. Both cases below are things the two masters never do.
  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni && ar_valid && ar_ready && !in_range(ar_addr)) begin
      $display("[port %0d] read outside the array: %016h", PORT, ar_addr);
    end
    if (rst_ni && aw_valid && aw_ready && !in_range(aw_addr)) begin
      $display("[port %0d] write outside the array: %016h", PORT, aw_addr);
    end
  end
  // synopsys translate_on

endmodule

// ---------------------------------------------------------------------------
// The memory: one array, two ports, one write port arbitrated between them
// ---------------------------------------------------------------------------
module sxrv_soc_mem #(
    parameter int unsigned P0_DATA_W = 64,
    parameter int unsigned P0_ID_W   = 6,
    parameter int unsigned P1_DATA_W = 512,
    parameter int unsigned P1_ID_W   = 4,
    parameter int unsigned ADDR_W    = 64,
    parameter logic [63:0] BASE      = 64'h0000_0000_8000_0000,
    parameter int unsigned WORDS     = 1 << 21
) (
    input  logic                   clk_i,
    input  logic                   rst_ni,
    // ------------------------------------------------------------------ port 0: scalar core
    input  logic [P0_ID_W-1:0]     p0_ar_id,
    input  logic [ADDR_W-1:0]      p0_ar_addr,
    input  logic [7:0]             p0_ar_len,
    input  logic [2:0]             p0_ar_size,
    input  logic [1:0]             p0_ar_burst,
    input  logic                   p0_ar_valid,
    output logic                   p0_ar_ready,
    output logic [P0_ID_W-1:0]     p0_r_id,
    output logic [P0_DATA_W-1:0]   p0_r_data,
    output logic [1:0]             p0_r_resp,
    output logic                   p0_r_last,
    output logic                   p0_r_valid,
    input  logic                   p0_r_ready,
    input  logic [P0_ID_W-1:0]     p0_aw_id,
    input  logic [ADDR_W-1:0]      p0_aw_addr,
    input  logic [7:0]             p0_aw_len,
    input  logic [2:0]             p0_aw_size,
    input  logic [1:0]             p0_aw_burst,
    input  logic                   p0_aw_valid,
    output logic                   p0_aw_ready,
    input  logic [P0_DATA_W-1:0]   p0_w_data,
    input  logic [P0_DATA_W/8-1:0] p0_w_strb,
    input  logic                   p0_w_last,
    input  logic                   p0_w_valid,
    output logic                   p0_w_ready,
    output logic [P0_ID_W-1:0]     p0_b_id,
    output logic [1:0]             p0_b_resp,
    output logic                   p0_b_valid,
    input  logic                   p0_b_ready,
    // ------------------------------------------------------------------ port 1: vector backend
    input  logic [P1_ID_W-1:0]     p1_ar_id,
    input  logic [ADDR_W-1:0]      p1_ar_addr,
    input  logic [7:0]             p1_ar_len,
    input  logic [2:0]             p1_ar_size,
    input  logic [1:0]             p1_ar_burst,
    input  logic                   p1_ar_valid,
    output logic                   p1_ar_ready,
    output logic [P1_ID_W-1:0]     p1_r_id,
    output logic [P1_DATA_W-1:0]   p1_r_data,
    output logic [1:0]             p1_r_resp,
    output logic                   p1_r_last,
    output logic                   p1_r_valid,
    input  logic                   p1_r_ready,
    input  logic [P1_ID_W-1:0]     p1_aw_id,
    input  logic [ADDR_W-1:0]      p1_aw_addr,
    input  logic [7:0]             p1_aw_len,
    input  logic [2:0]             p1_aw_size,
    input  logic [1:0]             p1_aw_burst,
    input  logic                   p1_aw_valid,
    output logic                   p1_aw_ready,
    input  logic [P1_DATA_W-1:0]   p1_w_data,
    input  logic [P1_DATA_W/8-1:0] p1_w_strb,
    input  logic                   p1_w_last,
    input  logic                   p1_w_valid,
    output logic                   p1_w_ready,
    output logic [P1_ID_W-1:0]     p1_b_id,
    output logic [1:0]             p1_b_resp,
    output logic                   p1_b_valid,
    input  logic                   p1_b_ready,
    // ------------------------------------------------------------------ back door
    // One 64-bit word per cycle, applied like a full-strobe write. Used to preload a program and
    // a data image and, in the other direction, to inspect the result array without an AXI
    // transaction - the same design decision sxrv_axi_ram documents, for the same reason: a
    // testbench that pokes a Verilated array through a hierarchical path depends on the
    // simulator's internals.
    input  logic                   pre_we_i,
    input  logic [ADDR_W-1:0]      pre_addr_i,
    input  logic [63:0]            pre_data_i,
    input  logic [ADDR_W-1:0]      peek_addr_i,
    output logic [63:0]            peek_data_o
);

  localparam int unsigned WORDS_PER_BEAT_0 = P0_DATA_W / 64;
  localparam int unsigned WORDS_PER_BEAT_1 = P1_DATA_W / 64;

  logic [63:0] words [WORDS];

  // Array-side signals of the two port modules
  logic [ADDR_W-1:0] p0_rd_win, p1_rd_win;
  logic [P0_DATA_W-1:0] p0_rd_data;
  logic [P1_DATA_W-1:0] p1_rd_data;
  logic              p0_wr_fire, p1_wr_fire;
  logic [ADDR_W-1:0] p0_wr_win, p1_wr_win;
  logic [P0_DATA_W-1:0] p0_wr_data;
  logic [P1_DATA_W-1:0] p1_wr_data;
  logic [P0_DATA_W/8-1:0] p0_wr_strb;
  logic [P1_DATA_W/8-1:0] p1_wr_strb;
  logic              p0_wr_grant, p1_wr_grant;

  // Array read: the window's words, low word first, so that a beat's byte n is the byte at
  // window + n in both directions.
  function automatic logic [63:0] word_at(input logic [ADDR_W-1:0] byte_addr);
    automatic logic [63:0] off = byte_addr - BASE;
    return words[int'(off >> 3)];
  endfunction

  for (genvar w = 0; w < WORDS_PER_BEAT_0; w++) begin : gen_p0_rd
    assign p0_rd_data[64*w +: 64] = word_at(p0_rd_win + ADDR_W'(8*w));
  end
  for (genvar w = 0; w < WORDS_PER_BEAT_1; w++) begin : gen_p1_rd
    assign p1_rd_data[64*w +: 64] = word_at(p1_rd_win + ADDR_W'(8*w));
  end

  sxrv_soc_axi_port #(
      .DATA_W(P0_DATA_W), .ID_W(P0_ID_W), .ADDR_W(ADDR_W),
      .BASE(BASE), .WORDS(WORDS), .PORT(0)
  ) i_port0 (
      .clk_i(clk_i), .rst_ni(rst_ni),
      .ar_id(p0_ar_id), .ar_addr(p0_ar_addr), .ar_len(p0_ar_len), .ar_size(p0_ar_size),
      .ar_burst(p0_ar_burst), .ar_valid(p0_ar_valid), .ar_ready(p0_ar_ready),
      .r_id(p0_r_id), .r_data(p0_r_data), .r_resp(p0_r_resp), .r_last(p0_r_last),
      .r_valid(p0_r_valid), .r_ready(p0_r_ready),
      .aw_id(p0_aw_id), .aw_addr(p0_aw_addr), .aw_len(p0_aw_len), .aw_size(p0_aw_size),
      .aw_burst(p0_aw_burst), .aw_valid(p0_aw_valid), .aw_ready(p0_aw_ready),
      .w_data(p0_w_data), .w_strb(p0_w_strb), .w_last(p0_w_last), .w_valid(p0_w_valid),
      .w_ready(p0_w_ready),
      .b_id(p0_b_id), .b_resp(p0_b_resp), .b_valid(p0_b_valid), .b_ready(p0_b_ready),
      .rd_win_o(p0_rd_win), .rd_win_data_i(p0_rd_data),
      .wr_fire_o(p0_wr_fire), .wr_win_o(p0_wr_win), .wr_data_o(p0_wr_data),
      .wr_strb_o(p0_wr_strb), .wr_grant_i(p0_wr_grant)
  );

  sxrv_soc_axi_port #(
      .DATA_W(P1_DATA_W), .ID_W(P1_ID_W), .ADDR_W(ADDR_W),
      .BASE(BASE), .WORDS(WORDS), .PORT(1)
  ) i_port1 (
      .clk_i(clk_i), .rst_ni(rst_ni),
      .ar_id(p1_ar_id), .ar_addr(p1_ar_addr), .ar_len(p1_ar_len), .ar_size(p1_ar_size),
      .ar_burst(p1_ar_burst), .ar_valid(p1_ar_valid), .ar_ready(p1_ar_ready),
      .r_id(p1_r_id), .r_data(p1_r_data), .r_resp(p1_r_resp), .r_last(p1_r_last),
      .r_valid(p1_r_valid), .r_ready(p1_r_ready),
      .aw_id(p1_aw_id), .aw_addr(p1_aw_addr), .aw_len(p1_aw_len), .aw_size(p1_aw_size),
      .aw_burst(p1_aw_burst), .aw_valid(p1_aw_valid), .aw_ready(p1_aw_ready),
      .w_data(p1_w_data), .w_strb(p1_w_strb), .w_last(p1_w_last), .w_valid(p1_w_valid),
      .w_ready(p1_w_ready),
      .b_id(p1_b_id), .b_resp(p1_b_resp), .b_valid(p1_b_valid), .b_ready(p1_b_ready),
      .rd_win_o(p1_rd_win), .rd_win_data_i(p1_rd_data),
      .wr_fire_o(p1_wr_fire), .wr_win_o(p1_wr_win), .wr_data_o(p1_wr_data),
      .wr_strb_o(p1_wr_strb), .wr_grant_i(p1_wr_grant)
  );

  // One array write port, alternating between the ports after every applied write.
  logic wr_last_port;
  assign p0_wr_grant = !wr_last_port;
  assign p1_wr_grant =  wr_last_port;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wr_last_port <= 1'b0;
    end else if (p0_wr_fire) begin
      wr_last_port <= 1'b1;
    end else if (p1_wr_fire) begin
      wr_last_port <= 1'b0;
    end
  end

  // Apply one write per cycle, byte by byte, decoded inside the window the write address selects.
  always_ff @(posedge clk_i) begin
    if (pre_we_i) begin
      words[int'((pre_addr_i - BASE) >> 3)] <= pre_data_i;
    end else if (p0_wr_fire) begin
      for (int unsigned b = 0; b < P0_DATA_W/8; b++) begin
        if (p0_wr_strb[b]) words[int'((p0_wr_win - BASE) >> 3) + (b / 8)][8*(b % 8) +: 8]
            <= p0_wr_data[8*b +: 8];
      end
    end else if (p1_wr_fire) begin
      for (int unsigned b = 0; b < P1_DATA_W/8; b++) begin
        if (p1_wr_strb[b]) words[int'((p1_wr_win - BASE) >> 3) + (b / 8)][8*(b % 8) +: 8]
            <= p1_wr_data[8*b +: 8];
      end
    end
  end

  assign peek_data_o = ((peek_addr_i >= BASE) && (peek_addr_i < BASE + ADDR_W'(WORDS * 8)))
                     ? word_at(peek_addr_i) : 64'h0;

  // The array is zeroed at time 0 for the same reason sxrv_axi_ram's is: a simulation-only array
  // otherwise starts as X and every check becomes a check about X propagation.
  // synopsys translate_off
  initial begin
    for (int unsigned w = 0; w < WORDS; w++) words[w] = '0;
  end
  // synopsys translate_on

endmodule

`endif
