// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// AXI4 slave used as the SX-RV wide memory model in simulation.
//
// Shape. One 8-bit byte-writable backing array, so WSTRB is honoured byte by byte and a
// full-width write costs no more than the strobes that are set. The bus side is
// DATA_W bits, which makes the model usable both under the HBLSU (512-bit beats of eight
// 64-bit elements) and under a narrow test driver.
//
// Channels. The read path and the write path are separate state machines over the shared
// array, so the slave never serialises a read behind a write: the HBLSU's dual-channel
// claim can be observed against this model instead of being masked by it.
//
// Latency. Every response is a counter, never a shift-register chain: LATENCY cycles
// from the address handshake to the first read beat, and from WLAST to B. Raising
// LATENCY to 28 or 110 therefore changes nothing but the counter width - which is the
// point, because the HBLSU has to be shown working at a memory latency that dominates
// its own pipeline rather than at a value that hides it.
//
// Bursts. INCR only, and the address advances by the transfer size, so an AXSIZE below
// the bus width does not break the model.
//
// Narrow transfers, and the rule this model now implements. A bus byte lane is a fixed
// address offset inside the aligned bus-width window: lane n of a beat is the byte at
// (beat address AND NOT (BUS_BYTES-1)) + n. That single sentence is the whole AXI4
// narrow-transfer rule for both directions. A write decodes WSTRB bit n as that byte, so
// a master must strobe the lanes its address selects - 8'hFF << (8*(A[5:3])) for one
// eight-byte element at 512 bits - and a read fills the whole window from the array, so
// the payload is on the lanes the address selected and the lanes beside it carry the
// neighbouring bytes. It used to decode strobe n as address+n and read the window starting
// at the beat address, which is a private convention that agrees with a master that does
// the same thing and with no AXI slave on earth. The Phase 1 HBLSU always issues AXSIZE =
// 6 with a 64-byte-aligned address, so its beats have window offset 0 and are unaffected.
//
// What this model still does not implement: a transfer that is not aligned to its own
// size. Its payload would straddle the end of one lane and the start of the next, and the
// bytes past the window boundary belong to the *next* window, so the model refuses such an
// address with $fatal instead of aliasing it into a plausible-looking wrong byte. Every
// client of this model is aligned, so the case has no user and gets no code.
//
// Preload and inspection port. tb_we_i/tb_addr_i/tb_data_i write one byte of the array
// on the rising clock edge, decoded exactly like a WSTRB byte and accepted in the same
// cycle, with the same priority: both write the array from the same always block and a
// preload byte presented in the same cycle as a WSTRB byte wins the collision, because
// every test that preloads keeps the machine side idle. tb_rdata_o is a combinational
// read of the byte at tb_addr_i, so a testbench can seed and check memory without any
// hierarchical access into this instance - which is what actually works from a
// core-level testbench, where the memory model sits several levels down.
//
// mem_poke/mem_peek/mem_fill are kept as documentation of the array layout and as a
// convenience for a testbench that already has hierarchical visibility.
//
// The array starts zeroed (simulation-only initial block below), so a testbench only has
// to preload the bytes it cares about.

`ifndef SXRV_AXI_RAM_SV
`define SXRV_AXI_RAM_SV

module sxrv_axi_ram #(
    parameter int unsigned DATA_W    = 512,
    parameter int unsigned ID_W      = 4,
    parameter int unsigned LATENCY   = 4,
    parameter int unsigned MEM_BYTES = 262144,
    parameter logic [31:0] BASE_ADDR = 32'h8000_0000,
    parameter int unsigned ADDR_W    = 32
) (
    input  logic                clk_i,
    input  logic                rst_ni,
    // read address channel
    input  logic [ID_W-1:0]     arid_i,
    input  logic [ADDR_W-1:0]   araddr_i,
    input  logic [7:0]          arlen_i,
    input  logic [2:0]          arsize_i,
    input  logic [1:0]          arburst_i,
    input  logic                arvalid_i,
    output logic                arready_o,
    // read data channel
    output logic [ID_W-1:0]     rid_o,
    output logic [DATA_W-1:0]   rdata_o,
    output logic [1:0]          rresp_o,
    output logic                rlast_o,
    output logic                rvalid_o,
    input  logic                rready_i,
    // write address channel
    input  logic [ID_W-1:0]     awid_i,
    input  logic [ADDR_W-1:0]   awaddr_i,
    input  logic [7:0]          awlen_i,
    input  logic [2:0]          awsize_i,
    input  logic [1:0]          awburst_i,
    input  logic                awvalid_i,
    output logic                awready_o,
    // write data channel
    input  logic [DATA_W-1:0]   wdata_i,
    input  logic [DATA_W/8-1:0] wstrb_i,
    input  logic                wlast_i,
    input  logic                wvalid_i,
    output logic                wready_o,
    // write response channel
    output logic [ID_W-1:0]     bid_o,
    output logic [1:0]          bresp_o,
    output logic                bvalid_o,
    input  logic                bready_i,
    // testbench preload/inspection port: synchronous byte write, combinational read
    input  logic                tb_we_i,
    input  logic [ADDR_W-1:0]   tb_addr_i,
    input  logic [7:0]          tb_data_i,
    output logic [7:0]          tb_rdata_o
);

  localparam int unsigned BUS_BYTES = DATA_W / 8;
  localparam int unsigned SIZE_MAX  = $clog2(BUS_BYTES);          // 6 for 512 bits
  localparam int unsigned ADDR_MASK = MEM_BYTES - 1;
  localparam int unsigned LAT_W     = $clog2(LATENCY + 1);

  // ---------------------------------------------------------------------------
  // Backing store: one byte per address, wrapping inside MEM_BYTES so that a model
  // smaller than the address space cannot be walked off its end by a long burst.
  // ---------------------------------------------------------------------------
  logic [7:0] mem [MEM_BYTES];

  typedef enum logic {RD_IDLE, RD_DATA} rd_state_e;
  typedef enum logic [1:0] {WR_IDLE, WR_WAIT, WR_RESP} wr_state_e;
  rd_state_e rd_state;
  wr_state_e wr_state;

  logic [ID_W-1:0]   rd_id_q, wr_id_q;
  logic [ADDR_W-1:0] rd_addr_q, wr_addr_q;
  logic [7:0]        rd_len_q, wr_len_q;
  logic [ADDR_W-1:0] rd_stride, wr_stride;
  logic [2:0]        wr_size_q;                 // AXSIZE of the write burst in progress
  logic [7:0]        rd_beat, wr_beat;
  logic [LAT_W-1:0]  r_lat, w_lat, b_lat;

  function automatic logic [ADDR_W-1:0] mask_addr(input logic [ADDR_W-1:0] a);
    return a & ADDR_W'(ADDR_MASK);
  endfunction

  // A beat advances by the transfer size, clamped at the bus width so an over-sized
  // AXSIZE cannot walk the burst by more than one beat.
  function automatic logic [ADDR_W-1:0] burst_stride(input logic [2:0] size);
    return (size >= 3'(SIZE_MAX)) ? ADDR_W'(BUS_BYTES) : (ADDR_W'(1) << size);
  endfunction

  // The bus window a beat addresses: the aligned BUS_BYTES block that contains it. Lane n
  // of the beat is byte (window + n) of the array, which is the address a WSTRB bit names
  // and the address a read beat's lane n carries. For a beat that is aligned to the bus
  // width - every beat the HBLSU issues - the window is the beat address itself.
  function automatic logic [ADDR_W-1:0] bus_window(input logic [ADDR_W-1:0] a);
    return mask_addr(a) & ~ADDR_W'(BUS_BYTES - 1);
  endfunction

  // A transfer whose address is not a multiple of its own size would straddle two lanes,
  // and the model does not implement that; see the header.
  function automatic bit size_aligned(input logic [ADDR_W-1:0] a, input logic [2:0] size);
    return ((64'(a) % (64'(1) << 64'(size))) == 0);
  endfunction

  // ---------------------------------------------------------------------------
  // Read path
  // ---------------------------------------------------------------------------
  assign arready_o = (rd_state == RD_IDLE);
  assign rvalid_o  = (rd_state == RD_DATA) && (r_lat == '0);
  assign rlast_o   = (rd_state == RD_DATA) && (rd_beat == rd_len_q);
  assign rid_o     = rd_id_q;
  assign rresp_o   = 2'b00;                                        // OKAY

  logic [ADDR_W-1:0] rd_beat_addr, wr_beat_addr;
  logic [ADDR_W-1:0] wr_beat_off;        // the beat's byte-lane offset in its window
  logic [ADDR_W-1:0] rd_byte_addr [BUS_BYTES];
  logic [ADDR_W-1:0] wr_byte_addr [BUS_BYTES];

  // The preload port decodes exactly like a WSTRB byte: below MEM_BYTES, wrapping.
  logic [ADDR_W-1:0] tb_byte_addr;
  always_comb tb_byte_addr = mask_addr(tb_addr_i);

  // No clock between the address and the data, so a testbench can drive tb_addr_i and
  // read tb_rdata_o in the same time step.
  assign tb_rdata_o = mem[tb_byte_addr];

  // Both beat addresses in one place, so the byte addresses below are derived from
  // signals this block also drives rather than from another always_comb that a reordering
  // of the file could put after it.
  always_comb begin
    rd_beat_addr = mask_addr(rd_addr_q + ADDR_W'(rd_beat) * rd_stride);
    wr_beat_addr = mask_addr(wr_addr_q + ADDR_W'(wr_beat) * wr_stride);
    for (int unsigned b = 0; b < BUS_BYTES; b++) begin
      rd_byte_addr[b] = mask_addr(bus_window(rd_beat_addr) + ADDR_W'(b));
      wr_byte_addr[b] = mask_addr(bus_window(wr_beat_addr) + ADDR_W'(b));
    end
  end

  // Byte-assembled so the model needs no wide-memory inference and every byte stays
  // individually addressable. The whole window is driven, so a narrow transfer's payload
  // lands on the lanes its address selected and the lanes beside it carry the neighbouring
  // bytes: AXI4 leaves those unspecified and a master must not read them, and filling them
  // keeps a wrong-lane read in the unit visible instead of silently zero.
  always_comb begin
    rdata_o = '0;
    for (int unsigned b = 0; b < BUS_BYTES; b++)
      rdata_o[b*8 +: 8] = mem[rd_byte_addr[b]];
  end

  // ---------------------------------------------------------------------------
  // Write path
  // ---------------------------------------------------------------------------
  assign awready_o = (wr_state == WR_IDLE);
  assign wready_o  = (wr_state == WR_WAIT) && (w_lat == '0);
  assign bvalid_o  = (wr_state == WR_RESP) && (b_lat == '0);
  assign bid_o     = wr_id_q;
  assign bresp_o   = 2'b00;                                        // OKAY

  always_comb wr_beat_off = ADDR_W'(wr_beat_addr & ADDR_W'(BUS_BYTES - 1));

  // ---------------------------------------------------------------------------
  // Sequential model
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rd_state  <= RD_IDLE;
      rd_id_q   <= '0;
      rd_addr_q <= '0;
      rd_len_q  <= '0;
      rd_stride <= ADDR_W'(BUS_BYTES);
      rd_beat   <= '0;
      r_lat     <= '0;
    end else begin
      case (rd_state)
        RD_IDLE: begin
          if (arvalid_i) begin
            rd_id_q   <= arid_i;
            rd_addr_q <= araddr_i;
            rd_len_q  <= arlen_i;
            rd_stride <= burst_stride(arsize_i);
            rd_beat   <= '0;
            r_lat     <= LAT_W'(LATENCY - 1);
            rd_state  <= RD_DATA;
          end
        end
        RD_DATA: begin
          if (r_lat != '0) r_lat <= r_lat - LAT_W'(1);
          if (rvalid_o && rready_i) begin
            if (rd_beat == rd_len_q) rd_state <= RD_IDLE;
            else                     rd_beat <= rd_beat + 8'(1);
          end
        end
        default: rd_state <= RD_IDLE;
      endcase
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wr_state  <= WR_IDLE;
      wr_id_q   <= '0;
      wr_addr_q <= '0;
      wr_len_q  <= '0;
      wr_stride <= ADDR_W'(BUS_BYTES);
      wr_size_q <= 3'(SIZE_MAX);
      wr_beat   <= '0;
      w_lat     <= '0;
      b_lat     <= '0;
    end else begin
      case (wr_state)
        WR_IDLE: begin
          if (awvalid_i) begin
            wr_id_q   <= awid_i;
            wr_addr_q <= awaddr_i;
            wr_len_q  <= awlen_i;
            wr_stride <= burst_stride(awsize_i);
            wr_size_q <= awsize_i;
            wr_beat   <= '0;
            w_lat     <= LAT_W'(LATENCY - 1);
            wr_state  <= WR_WAIT;
          end
        end
        WR_WAIT: begin
          if (w_lat != '0) w_lat <= w_lat - LAT_W'(1);
          if (wvalid_i && wready_o) begin
            for (int unsigned b = 0; b < BUS_BYTES; b++)
              if (wstrb_i[b]) mem[wr_byte_addr[b]] <= wdata_i[b*8 +: 8];
            if (wlast_i) begin
              b_lat    <= LAT_W'(LATENCY - 1);
              wr_state <= WR_RESP;
            end else begin
              wr_beat <= wr_beat + 8'(1);
            end
          end
        end
        WR_RESP: begin
          if (b_lat != '0) b_lat <= b_lat - LAT_W'(1);
          if (bvalid_o && bready_i) wr_state <= WR_IDLE;
        end
        default: wr_state <= WR_IDLE;
      endcase
      // Testbench preload, same priority and same decode rule as a WSTRB byte. It is
      // presented after the bus write, so if a test ever preloads the byte a WSTRB is
      // writing in the same cycle, the preload wins; the machine side is idle during
      // preload in every test that uses this port.
      if (tb_we_i) mem[tb_byte_addr] <= tb_data_i;
    end
  end

  // ---------------------------------------------------------------------------
  // Testbench preload hook
  // ---------------------------------------------------------------------------
  task automatic mem_poke(input int unsigned addr, input logic [7:0] data);
    mem[addr % MEM_BYTES] = data;
  endtask

  task automatic mem_peek(input int unsigned addr, output logic [7:0] data);
    data = mem[addr % MEM_BYTES];
  endtask

  task automatic mem_fill(input logic [7:0] data);
    for (int unsigned a = 0; a < MEM_BYTES; a++) mem[a] = data;
  endtask

  // ---------------------------------------------------------------------------
  // Simulation-only checks
  // ---------------------------------------------------------------------------
  // synopsys translate_off
  // Unwritten memory reads zero rather than X, so a testbench preloads only what it
  // inspects.
  initial begin
    for (int unsigned a = 0; a < MEM_BYTES; a++) mem[a] = 8'h00;
  end

  initial begin
    if (MEM_BYTES < 2 * BUS_BYTES)
      $fatal(1, "sxrv_axi_ram: MEM_BYTES must hold at least two beats");
    if ((MEM_BYTES & (MEM_BYTES - 1)) != 0)
      $fatal(1, "sxrv_axi_ram: MEM_BYTES must be a power of two");
    if (LATENCY < 1) $fatal(1, "sxrv_axi_ram: LATENCY must be at least one cycle");
  end

  // The counter, not a pipeline, defines the response latency: measure it and fail if
  // the model ever drifts, at any LATENCY.
  int unsigned r_wait_cnt, b_wait_cnt;
  logic        r_waiting, b_waiting;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      r_waiting  <= 1'b0;
      b_waiting  <= 1'b0;
      r_wait_cnt <= 0;
      b_wait_cnt <= 0;
    end else begin
      if (arready_o && arvalid_i) begin
        r_waiting  <= 1'b1;
        r_wait_cnt <= 1;
      end else if (r_waiting) begin
        if (rvalid_o) begin
          if (r_wait_cnt != LATENCY)
            $fatal(1, "sxrv_axi_ram: read latency %0d, expected %0d", r_wait_cnt, LATENCY);
          r_waiting <= 1'b0;
        end else begin
          r_wait_cnt <= r_wait_cnt + 1;
        end
      end
      if ((wr_state == WR_WAIT) && wvalid_i && wready_o && wlast_i) begin
        b_waiting  <= 1'b1;
        b_wait_cnt <= 1;
      end else if (b_waiting) begin
        if (bvalid_o) begin
          if (b_wait_cnt != LATENCY)
            $fatal(1, "sxrv_axi_ram: write response latency %0d, expected %0d", b_wait_cnt,
                   LATENCY);
          b_waiting <= 1'b0;
        end else begin
          b_wait_cnt <= b_wait_cnt + 1;
        end
      end
    end
  end

  always_ff @(posedge clk_i) begin
    if (arready_o && arvalid_i) begin
      if (arsize_i > 3'(SIZE_MAX))
        $fatal(1, "sxrv_axi_ram: ARSIZE %0d is wider than the %0d-byte bus", arsize_i,
               BUS_BYTES);
      if (arburst_i != 2'b01) $fatal(1, "sxrv_axi_ram: only INCR bursts are supported");
      if (!size_aligned(araddr_i, arsize_i))
        $fatal(1, "sxrv_axi_ram: read of %0d bytes at unaligned address %h is not modelled",
               (1 << arsize_i), araddr_i);
      // A note only when the address is outside the modelled window: an address inside it
      // is not aliasing anything, and printing for every absolute address made a 256 KB
      // model at 0x8000_0000 look like it was wrapping on every single beat.
      if ((araddr_i < BASE_ADDR) || (araddr_i >= (BASE_ADDR + MEM_BYTES)))
        $display("sxrv_axi_ram: note: read address %h is outside [%h, +%0d)",
                 araddr_i, BASE_ADDR, MEM_BYTES);
    end
    if (awready_o && awvalid_i) begin
      if (awsize_i > 3'(SIZE_MAX))
        $fatal(1, "sxrv_axi_ram: AWSIZE %0d is wider than the %0d-byte bus", awsize_i,
               BUS_BYTES);
      if (awburst_i != 2'b01) $fatal(1, "sxrv_axi_ram: only INCR bursts are supported");
      if (!size_aligned(awaddr_i, awsize_i))
        $fatal(1, "sxrv_axi_ram: write of %0d bytes at unaligned address %h is not modelled",
               (1 << awsize_i), awaddr_i);
      if ((awaddr_i < BASE_ADDR) || (awaddr_i >= (BASE_ADDR + MEM_BYTES)))
        $display("sxrv_axi_ram: note: write address %h is outside [%h, +%0d)",
                 awaddr_i, BASE_ADDR, MEM_BYTES);
    end
    // A beat may only appear on the bus while its own burst is open.
    if (rvalid_o && (rd_state != RD_DATA))
      $fatal(1, "sxrv_axi_ram: read beat without an accepted AR");
    if (wready_o && (wr_state != WR_WAIT))
      $fatal(1, "sxrv_axi_ram: write beat accepted without an accepted AW");
    // The narrow-transfer rule from the slave's side. Lane b of the bus is byte
    // (window + b) of the array, so the bytes this transfer may write are
    // (address mod BUS_BYTES) up to (1 << AXSIZE) above it, and a strobe outside that
    // window is a byte the AW never addressed. With the alignment rule this is exactly the
    // narrow-transfer rule, so a master that strobes lane 0 above lane 0 fails here instead
    // of quietly writing the wrong bytes.
    if (wvalid_i && wready_o)
      for (int unsigned b = 0; b < BUS_BYTES; b++)
        if (wstrb_i[b] && ((b < int'(wr_beat_off)) ||
                           (b >= (int'(wr_beat_off) + (1 << wr_size_q)))))
          $fatal(1, "sxrv_axi_ram: WSTRB byte %0d is outside the transfer window of %h", b,
                 wr_beat_addr);
  end
  // synopsys translate_on

endmodule

`endif
