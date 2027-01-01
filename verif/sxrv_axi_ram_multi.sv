// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// A multi-outstanding AXI4 write slave for the store-error/restart bench.
//
// The ordinary sxrv_axi_ram holds one burst from AW through B, so the HBLSU can never have more
// than one write burst outstanding against it. That shape hides the two things this model exists
// to expose:
//
//   * several AW bursts accepted while their B responses are still pending, so an error on an
//     intermediate burst arrives while later bursts have already written their data; and
//   * BRESP responses returned out of order across the independent lane IDs
//     (`b_reverse_i`), which AXI4 permits for different AWIDs.
//
// W data follows AW order (AXI4 has no WID), so the model applies W beats to the oldest accepted
// burst that has not yet seen its WLAST, while B responses may be released in acceptance order
// (FIFO, default) or reverse acceptance order (`b_reverse_i`). Same-ID responses are kept in
// acceptance order by picking the oldest matching slot - the reverse selector only reorders
// whole slots, and each slot here is one lane burst, so the same-ID AXI ordering rule holds.
//
// The model also counts every W beat whose beat address lies in the optional device window
// [DEV_BASE, DEV_LIMIT). A store to such a window is the non-idempotent case: the count is the
// side effect that a post-error restart may repeat, and the testbench compares it against the
// RAM case.

`ifndef SXRV_AXI_RAM_MULTI_SV
`define SXRV_AXI_RAM_MULTI_SV

module sxrv_axi_ram_multi #(
    parameter int unsigned DATA_W     = 512,
    parameter int unsigned ID_W       = 4,
    parameter int unsigned MEM_BYTES  = 65536,
    parameter logic [31:0] DEV_BASE   = 32'hFFFF_FFFF,
    parameter logic [31:0] DEV_LIMIT  = 32'h0000_0000
) (
    input  logic                 clk_i,
    input  logic                 rst_ni,
    // write address channel
    input  logic [ID_W-1:0]      awid_i,
    input  logic [31:0]          awaddr_i,
    input  logic [7:0]           awlen_i,
    input  logic [2:0]           awsize_i,
    input  logic [1:0]           awburst_i,
    input  logic                 awvalid_i,
    output logic                 awready_o,
    // write data channel
    input  logic [DATA_W-1:0]    wdata_i,
    input  logic [DATA_W/8-1:0]  wstrb_i,
    input  logic                 wlast_i,
    input  logic                 wvalid_i,
    output logic                 wready_o,
    // write response channel
    output logic [ID_W-1:0]      bid_o,
    output logic [1:0]           bresp_o,
    output logic                 bvalid_o,
    input  logic                 bready_i,
    // test controls
    input  logic                 b_hold_i,       // withhold every B response
    input  logic                 b_reverse_i,    // serve the newest completed burst first
    input  logic                 err_arm_i,      // inject err_code on one burst with err_id
    input  logic [ID_W-1:0]      err_id_i,
    input  logic [1:0]           err_code_i,
    input  logic                 stats_clr_i,    // pulse: zero the counters
    // testbench byte access port (same contract as sxrv_axi_ram)
    input  logic                 tb_we_i,
    input  logic [31:0]          tb_addr_i,
    input  logic [7:0]           tb_data_i,
    output logic [7:0]           tb_rdata_o,
    // measured counters
    output logic [15:0]          aw_count_o,
    output logic [15:0]          w_count_o,
    output logic [15:0]          b_count_o,
    output logic [15:0]          dev_writes_o,
    output logic [15:0]          max_pending_o,
    output logic [15:0]          pending_o,
    output logic [15:0]          ooo_b_count_o,
    output logic [15:0]          proto_err_o,
    output logic                 err_seen_o
);

  localparam int unsigned BUS_BYTES = DATA_W / 8;
  localparam int unsigned ADDR_MASK = MEM_BYTES - 1;
  localparam int unsigned ADDR_MASK_BITS = $clog2(MEM_BYTES);
  localparam int unsigned QD        = 16;
  localparam int unsigned SLOT_W    = $clog2(QD);

  logic [7:0] mem [MEM_BYTES];

  logic                 slot_vld  [QD];
  logic                 slot_done [QD];
  logic [ID_W-1:0]      slot_id   [QD];
  logic [31:0]          slot_addr [QD];
  logic [7:0]           slot_len  [QD];
  logic [7:0]           slot_beat [QD];
  logic [15:0]          slot_seq  [QD];
  logic [15:0]          seq_ctr;

  // ---------------------------------------------------------------------------
  // Slot allocation and the two selectors
  // ---------------------------------------------------------------------------
  logic              free_vld;
  logic [SLOT_W-1:0] free_idx;
  always_comb begin
    free_vld = 1'b0;
    free_idx = '0;
    for (int unsigned i = QD; i > 0; i--) begin
      if (!slot_vld[i-1]) begin
        free_vld = 1'b1;
        free_idx = SLOT_W'(i-1);
      end
    end
  end
  assign awready_o = free_vld;

  logic              w_vld;
  logic [SLOT_W-1:0] w_idx;
  logic [15:0]       w_min;
  always_comb begin
    w_vld = 1'b0;
    w_idx = '0;
    w_min = 16'hFFFF;
    for (int unsigned i = 0; i < QD; i++) begin
      if (slot_vld[i] && !slot_done[i] && (slot_seq[i] < w_min)) begin
        w_vld = 1'b1;
        w_idx = SLOT_W'(i);
        w_min = slot_seq[i];
      end
    end
  end
  assign wready_o = w_vld;

  logic              b_vld;
  logic [SLOT_W-1:0] b_idx;
  logic [15:0]       b_key;
  always_comb begin
    b_vld = 1'b0;
    b_idx = '0;
    b_key = b_reverse_i ? 16'h0000 : 16'hFFFF;
    for (int unsigned i = 0; i < QD; i++) begin
      if (slot_vld[i] && slot_done[i]) begin
        if (b_reverse_i) begin
          if (!b_vld || (slot_seq[i] > b_key)) begin
            b_vld = 1'b1;
            b_idx = SLOT_W'(i);
            b_key = slot_seq[i];
          end
        end else begin
          if (!b_vld || (slot_seq[i] < b_key)) begin
            b_vld = 1'b1;
            b_idx = SLOT_W'(i);
            b_key = slot_seq[i];
          end
        end
      end
    end
  end

  logic        err_fired_q;
  logic [ID_W-1:0] b_sel_id;
  assign b_sel_id = slot_id[b_idx];
  assign bid_o    = b_sel_id;
  assign bresp_o  = (err_arm_i && !err_fired_q && (b_sel_id == err_id_i)) ? err_code_i : 2'b00;
  assign bvalid_o = b_vld && !b_hold_i;

  // A device beat is one whose window start lies inside the configured side-effect range.
  logic [31:0] w_beat_addr;
  always_comb w_beat_addr = slot_addr[w_idx] + 32'(slot_beat[w_idx]) * 32'(BUS_BYTES);
  logic w_is_dev;
  always_comb
    w_is_dev = (DEV_LIMIT != 32'h0) && (w_beat_addr >= DEV_BASE) && (w_beat_addr < DEV_LIMIT);

  logic aw_hs, w_hs, b_hs;
  assign aw_hs = awvalid_i && awready_o;
  assign w_hs  = wvalid_i && wready_o;
  assign b_hs  = bvalid_o && bready_i;

  // A B response that passes over an older still-outstanding burst is proof that the slave
  // actually served responses out of order, so the test can show the out-of-order case happened
  // rather than only configuring it.
  logic b_ooo_c;
  always_comb begin
    b_ooo_c = 1'b0;
    for (int unsigned i = 0; i < QD; i++)
      if (slot_vld[i] && (slot_seq[i] < slot_seq[b_idx]))
        b_ooo_c = 1'b1;
  end

  logic [15:0] pending_c;
  always_comb pending_c = pending_o + 16'(aw_hs) - 16'(b_hs);

  // Preload/inspection port: same byte-window decode as sxrv_axi_ram.
  assign tb_rdata_o = mem[tb_addr_i[ADDR_MASK_BITS-1:0]];

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      seq_ctr        <= 16'd0;
      aw_count_o     <= 16'd0;
      w_count_o      <= 16'd0;
      b_count_o      <= 16'd0;
      dev_writes_o   <= 16'd0;
      max_pending_o  <= 16'd0;
      pending_o      <= 16'd0;
      ooo_b_count_o  <= 16'd0;
      proto_err_o    <= 16'd0;
      err_fired_q    <= 1'b0;
      for (int unsigned i = 0; i < QD; i++) begin
        slot_vld[i]  <= 1'b0;
        slot_done[i] <= 1'b0;
        slot_id[i]   <= '0;
        slot_addr[i] <= '0;
        slot_len[i]  <= '0;
        slot_beat[i] <= '0;
        slot_seq[i]  <= '0;
      end
    end else begin
      if (!err_arm_i) err_fired_q <= 1'b0;
      if (stats_clr_i) begin
        aw_count_o    <= 16'd0;
        w_count_o     <= 16'd0;
        b_count_o     <= 16'd0;
        dev_writes_o  <= 16'd0;
        max_pending_o <= 16'd0;
        ooo_b_count_o <= 16'd0;
      end

      // AW: park the burst in a free slot. Several may be parked at once.
      if (aw_hs) begin
        if (awsize_i != 3'd6) proto_err_o <= proto_err_o + 16'd1;
        slot_vld[free_idx]  <= 1'b1;
        slot_done[free_idx] <= 1'b0;
        slot_id[free_idx]   <= awid_i;
        slot_addr[free_idx] <= awaddr_i;
        slot_len[free_idx]  <= awlen_i;
        slot_beat[free_idx] <= 8'd0;
        slot_seq[free_idx]  <= seq_ctr;
        seq_ctr             <= seq_ctr + 16'd1;
        if (!stats_clr_i) aw_count_o <= aw_count_o + 16'd1;
      end

      // W: apply the beat to the oldest burst whose data is still open.
      if (w_hs) begin
        for (int unsigned b = 0; b < BUS_BYTES; b++)
          if (wstrb_i[b])
            mem[(w_beat_addr + 32'(b)) & 32'(ADDR_MASK)] <= wdata_i[b*8 +: 8];
        if (w_is_dev && !stats_clr_i) dev_writes_o <= dev_writes_o + 16'd1;
        if (wlast_i != (slot_beat[w_idx] == slot_len[w_idx]))
          proto_err_o <= proto_err_o + 16'd1;
        if (slot_beat[w_idx] == slot_len[w_idx]) slot_done[w_idx] <= 1'b1;
        else slot_beat[w_idx] <= slot_beat[w_idx] + 8'd1;
        if (!stats_clr_i) w_count_o <= w_count_o + 16'd1;
      end

      // B: retire the selected completed burst.
      if (b_hs) begin
        slot_vld[b_idx]  <= 1'b0;
        slot_done[b_idx] <= 1'b0;
        if (!stats_clr_i) b_count_o <= b_count_o + 16'd1;
        if (!stats_clr_i && b_ooo_c) ooo_b_count_o <= ooo_b_count_o + 16'd1;
        if (err_arm_i && !err_fired_q && (b_sel_id == err_id_i) && (bresp_o != 2'b00))
          err_fired_q <= 1'b1;
      end

      pending_o <= pending_c;
      if (pending_c > max_pending_o) max_pending_o <= pending_c;

      if (tb_we_i)
        mem[tb_addr_i[ADDR_MASK_BITS-1:0]] <= tb_data_i;
    end
  end

  assign err_seen_o = err_fired_q;

  // synopsys translate_off
  initial begin
    for (int unsigned a = 0; a < MEM_BYTES; a++) mem[a] = 8'h00;
  end
  // synopsys translate_on

endmodule

`endif
