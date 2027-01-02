// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// VMRB directed testbench: decode and the bridge gearbox at the 32 x 32 geometry.
//
// The bridge bench drives the row port and the per-lane fill/drain windows directly, so it
// exercises the exact 16 x 32 half-tile (512 words = one SEW-32 LMUL=1 register) without
// elaborating 1024 FEDPs. It checks:
//   * the four decode forms classify as bridge ops on FU_MXU, do not invent vs1/vs2 VRF
//     sources for matrix shapes, and only vmwrite reads vd (its VRF source);
//   * vmread returns the committed half in row-major order through the block-interleaved
//     lane/window layout, and fills the complete destination register;
//   * vmwrite overwrites only the selected half and preserves the other half from the
//     committed source, writing through the work slot;
//   * vmzero produces a fully zeroed working version;
//   * vmflush materializes every committed row to the SRAM write port (and is a no-op when
//     the committed version already lives in SRAM);
//   * fill and drain backpressure stall the transfer without dropping or duplicating data;
//   * a kill aborts an in-flight transfer with no completion and no flush notification.

`timescale 1ns/1ps

module tb_sxrv_vmrb;

  import sxrv_pkg::*;
  import sxrv_mx_pkg::*;

  localparam int unsigned RM    = 32;
  localparam int unsigned RN    = 32;
  localparam int unsigned LANES = 4;
  localparam int unsigned ELEMS = 64;
  localparam int unsigned REGS  = 64;
  localparam int unsigned NSLOT = 2;
  localparam int unsigned HALF_ROWS = RM / 2;
  localparam int unsigned HALF_WORDS = HALF_ROWS * RN;
  localparam int unsigned WORDS_PER_LANE = 2 * ELEMS;
  localparam int unsigned WINDOW_WORDS = 16;
  localparam int unsigned NWIN = WORDS_PER_LANE / WINDOW_WORDS;
  localparam int unsigned ROW_W = $clog2(RM);
  localparam int unsigned SW    = $clog2(NSLOT);
  localparam int unsigned REG_W = $clog2(REGS);
  localparam int unsigned ELEM_W = $clog2(ELEMS);

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #1 clk = ~clk;

  int unsigned checks = 0;
  int unsigned errors = 0;

  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL %0s", name);
    end
  endtask

  // ------------------------------------------------------------------ DUT signals
  logic               cmd_valid, cmd_ready;
  mx_br_op_e          cmd_op;
  logic [2:0]         cmd_acc;
  logic [2:0]         cmd_home;
  logic               cmd_half;
  mx_layout_e         cmd_layout;
  mx_layout_e         next_layout;
  logic [REG_W-1:0]   cmd_vreg;
  logic [IDX_W-1:0]   cmd_idx;
  logic [XID_W-1:0]   cmd_xid;
  logic               cmd_src_shadow;
  logic [SW-1:0]      cmd_dst_slot;

  logic               flush;
  logic               row_rd_en;
  logic [ROW_W-1:0]   row_rd_idx;
  logic [RN-1:0][31:0] row_rd_data;
  logic               row_wr_en, row_wr_sram;
  logic [SW-1:0]      row_wr_slot;
  logic [2:0]         row_wr_id;
  logic [ROW_W-1:0]   row_wr_idx;
  logic [RN-1:0][31:0] row_wr_data;

  logic [LANES-1:0]   fill_en;
  logic [REG_W-1:0]   fill_reg;
  logic [ELEM_W-1:0]  fill_elem;
  logic [LANES-1:0][511:0] fill_data;
  logic [LANES-1:0][63:0]  fill_be;
  logic [LANES-1:0]   fill_ready;
  logic [LANES-1:0]   drain_en;
  logic [REG_W-1:0]   drain_reg;
  logic [ELEM_W-1:0]  drain_elem;
  logic [LANES-1:0]   drain_valid;
  logic [LANES-1:0][511:0] drain_data;
  logic [LANES-1:0]   drain_ready;
  logic [LANES-1:0]   drain_win_ready;

  logic               flush_done_valid;
  logic [2:0]         flush_done_id;
  logic               busy, done_valid;
  logic [IDX_W-1:0]   done_idx;
  logic [XID_W-1:0]   done_xid;
  mx_br_op_e          done_op;
  logic [31:0]        perf_busy_cycles;
  logic [31:0]        perf_fill_stall;
  logic [31:0]        perf_drain_stall;
  logic [31:0]        perf_copy_cycles;
  logic [31:0]        perf_bytes;

  sxrv_mx_bridge #(
      .RM   (RM),
      .RN   (RN),
      .LANES(LANES),
      .ELEMS(ELEMS),
      .REGS (REGS),
      .NSLOT(NSLOT)
  ) i_dut (
      .clk_i             (clk),
      .rst_ni            (rst_n),
      .flush_i           (flush),
      .cmd_valid_i       (cmd_valid),
      .cmd_ready_o       (cmd_ready),
      .cmd_op_i          (cmd_op),
      .cmd_acc_id_i      (cmd_acc),
      .cmd_home_id_i     (cmd_home),
      .cmd_half_i        (cmd_half),
      .cmd_layout_i      (cmd_layout),
      .cmd_vreg_i        (cmd_vreg),
      .cmd_idx_i         (cmd_idx),
      .cmd_xid_i         (cmd_xid),
      .cmd_src_shadow_i  (cmd_src_shadow),
      .cmd_dst_slot_i    (cmd_dst_slot),
      .row_rd_en_o       (row_rd_en),
      .row_rd_idx_o      (row_rd_idx),
      .row_rd_data_i     (row_rd_data),
      .row_wr_en_o       (row_wr_en),
      .row_wr_sram_o     (row_wr_sram),
      .row_wr_slot_o     (row_wr_slot),
      .row_wr_id_o       (row_wr_id),
      .row_wr_idx_o      (row_wr_idx),
      .row_wr_data_o     (row_wr_data),
      .fill_en_o         (fill_en),
      .fill_reg_o        (fill_reg),
      .fill_elem_o       (fill_elem),
      .fill_data_o       (fill_data),
      .fill_be_o         (fill_be),
      .fill_ready_i      (fill_ready),
      .drain_en_o        (drain_en),
      .drain_reg_o       (drain_reg),
      .drain_elem_o      (drain_elem),
      .drain_valid_i     (drain_valid),
      .drain_data_i      (drain_data),
      .drain_ready_i     (drain_ready),
      .drain_win_ready_i (drain_win_ready),
      .flush_done_valid_o(flush_done_valid),
      .flush_done_id_o   (flush_done_id),
      .busy_o            (busy),
      .done_valid_o      (done_valid),
      .done_idx_o        (done_idx),
      .done_xid_o        (done_xid),
      .done_op_o         (done_op),
      .perf_busy_cycles_o(perf_busy_cycles),
      .perf_fill_stall_o (perf_fill_stall),
      .perf_drain_stall_o(perf_drain_stall),
      .perf_copy_cycles_o(perf_copy_cycles),
      .perf_bytes_o      (perf_bytes)
  );

  // ------------------------------------------------------------------ storage model
  logic [31:0] src_mem   [RM][RN];
  logic [31:0] shadow_mem[NSLOT][RM][RN];
  logic [31:0] sram_mem  [RM][RN];
  logic [31:0] vec_src   [HALF_WORDS];
  logic [31:0] vec_dst   [HALF_WORDS];

  int unsigned row_rd_count;
  int unsigned row_wr_count;
  int unsigned fill_beats;
  int unsigned fill_accept_total;
  int unsigned fill_accept_lane [LANES];
  int unsigned fill_hits [LANES][NWIN];
  int unsigned fill_partial_events;
  logic [LANES-1:0] fill_dup_seen_q;
  int unsigned drain_reqs;
  int unsigned done_count;
  int unsigned flush_done_count;
  logic [2:0]  last_flush_id;
  logic        sram_writes_seen, shadow_writes_seen;
  logic        flush_seen_after_done;
  logic        fill_mon_reset;

  function automatic int unsigned popcount(input logic [LANES-1:0] x);
    int unsigned c;
    c = 0;
    for (int unsigned l = 0; l < LANES; l++) if (x[l]) c++;
    return c;
  endfunction

  // One-cycle registered row read, matching the block's tile read path.
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) row_rd_data <= '0;
    else if (row_rd_en) begin
      for (int unsigned c = 0; c < RN; c++) row_rd_data[c] <= src_mem[row_rd_idx][c];
    end else row_rd_data <= '0;
  end

  // Row writes capture into the addressed shadow slot or the SRAM home.
  always_ff @(posedge clk) begin
    if (rst_n && row_wr_en) begin
      if (row_wr_sram) begin
        for (int unsigned c = 0; c < RN; c++) sram_mem[row_wr_idx][c] <= row_wr_data[c];
        if (!flush_seen_after_done) sram_writes_seen <= 1'b1;
      end else begin
        for (int unsigned c = 0; c < RN; c++)
          shadow_mem[row_wr_slot][row_wr_idx][c] <= row_wr_data[c];
        if (!flush_seen_after_done) shadow_writes_seen <= 1'b1;
      end
    end
  end

  // Fill handshake capture into the block-interleaved vector register word map.
  always_ff @(posedge clk) begin
    if (rst_n) begin
      for (int unsigned l = 0; l < LANES; l++) begin
        if (fill_en[l] && fill_ready[l]) begin
          for (int unsigned w = 0; w < WINDOW_WORDS; w++) begin
            automatic int unsigned idx;
            idx = l * WORDS_PER_LANE + int'(fill_elem / VRF_FILL_GRANS) * WINDOW_WORDS + w;
            if (idx < HALF_WORDS) vec_dst[idx] <= fill_data[l][w*32 +: 32];
          end
        end
      end
    end
  end

  // Drain model: emulate the lane/VRF one-cycle synchronous drain response.
  logic [LANES-1:0] drain_valid_q;
  logic [LANES-1:0][511:0] drain_data_q;
  logic [LANES-1:0] drain_en_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      drain_valid_q <= '0;
      drain_data_q  <= '0;
      drain_en_q    <= '0;
    end else begin
      drain_en_q <= '0;
      for (int unsigned l = 0; l < LANES; l++) begin
        if (drain_en[l]) begin
          automatic int unsigned win;
          win = int'(drain_elem / VRF_FILL_GRANS);
          drain_valid_q[l] <= 1'b1;
          for (int unsigned w = 0; w < WINDOW_WORDS; w++) begin
            automatic int unsigned idx;
            idx = l * WORDS_PER_LANE + win * WINDOW_WORDS + w;
            drain_data_q[l][w*32 +: 32] <= (idx < HALF_WORDS) ? vec_src[idx] : 32'd0;
          end
          drain_en_q[l] <= 1'b1;
        end else begin
          drain_valid_q[l] <= 1'b0;
        end
      end
    end
  end
  assign drain_valid = drain_valid_q;
  assign drain_data  = drain_data_q;

  // Monitors
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n || fill_mon_reset) begin
      if (!rst_n) begin
        row_rd_count   <= 0;
        row_wr_count   <= 0;
        drain_reqs     <= 0;
        done_count     <= 0;
        flush_done_count <= 0;
        last_flush_id  <= '0;
      end
      fill_beats     <= 0;
      fill_accept_total <= 0;
      fill_partial_events <= 0;
      fill_dup_seen_q <= '0;
      for (int unsigned l = 0; l < LANES; l++) begin
        fill_accept_lane[l] <= 0;
        for (int unsigned w = 0; w < NWIN; w++) fill_hits[l][w] <= 0;
      end
    end else begin
      if (row_rd_en) row_rd_count <= row_rd_count + 1;
      if (row_wr_en) row_wr_count <= row_wr_count + 1;
      if (|(fill_en & fill_ready)) begin
        fill_beats <= fill_beats + 1;
        fill_accept_total <= fill_accept_total + popcount(fill_en & fill_ready);
      end
      if (|(fill_en & fill_ready) && |(fill_en & ~fill_ready))
        fill_partial_events <= fill_partial_events + 1;
      for (int unsigned l = 0; l < LANES; l++) begin
        if (fill_en[l] && fill_ready[l]) begin
          automatic int unsigned win;
          win = int'(fill_elem / VRF_FILL_GRANS);
          if (win < NWIN) begin
            if (fill_hits[l][win] != 0) fill_dup_seen_q[l] <= 1'b1;
            fill_hits[l][win] <= fill_hits[l][win] + 1;
          end
          fill_accept_lane[l] <= fill_accept_lane[l] + 1;
        end
      end
      if (|drain_en) drain_reqs <= drain_reqs + 1;
      if (done_valid) done_count <= done_count + 1;
      if (flush_done_valid) begin
        flush_done_count <= flush_done_count + 1;
        last_flush_id <= flush_done_id;
      end
    end
  end

  // ------------------------------------------------------------------ helpers
  function automatic logic [31:0] enc_bridge(input logic [2:0] f3,
                                             input logic [4:0] vreg,
                                             input logic [4:0] acc,
                                             input logic half);
    // acc[4:3] in [19:18], acc[2:0] in [17:15]; zero for legacy 3-bit ids.
    return {6'd0, 1'b0, 3'd0, 1'b0, half, acc[4:3], acc[2:0], f3, vreg, 7'h2B};
  endfunction

  task automatic clear_fill_mon;
    begin
      @(negedge clk);
      fill_mon_reset = 1'b1;
      @(negedge clk);
      fill_mon_reset = 1'b0;
    end
  endtask

  task automatic reset_dut;
    begin
      fill_mon_reset = 1'b0;
      cmd_valid = 1'b0;
      cmd_op = MXBR_READ;
      cmd_acc = '0;
      cmd_home = '0;
      cmd_half = 1'b0;
      next_layout = MXLAY_NATIVE;
      cmd_layout = MXLAY_NATIVE;
      cmd_vreg = '0;
      cmd_idx = '0;
      cmd_xid = '0;
      cmd_src_shadow = 1'b0;
      cmd_dst_slot = '0;
      flush = 1'b0;
      fill_ready = '0;
      drain_ready = '0;
      drain_win_ready = '0;
      sram_writes_seen = 1'b0;
      shadow_writes_seen = 1'b0;
      flush_seen_after_done = 1'b0;
      rst_n = 1'b0;
      repeat (3) @(posedge clk);
      @(negedge clk);
      rst_n = 1'b1;
      fill_ready = {LANES{1'b1}};
      drain_ready = {LANES{1'b1}};
      drain_win_ready = {LANES{1'b1}};
      @(negedge clk);
    end
  endtask

  task automatic send_cmd(input mx_br_op_e op, input logic [2:0] acc,
                          input logic half, input logic [REG_W-1:0] vreg,
                          input logic src_shadow, input logic [SW-1:0] dst,
                          input logic [IDX_W-1:0] idx, input logic [XID_W-1:0] xid,
                          output int unsigned cycles);
    int unsigned gy;
    begin
      gy = 0;
      @(negedge clk);
      cmd_valid = 1'b1;
      cmd_op = op;
      cmd_acc = acc;
      cmd_home = acc;
      cmd_half = half;
      cmd_layout = next_layout;
      cmd_vreg = vreg;
      cmd_src_shadow = src_shadow;
      cmd_dst_slot = dst;
      cmd_idx = idx;
      cmd_xid = xid;
      while (!cmd_ready) begin
        @(negedge clk);
        gy++;
        if (gy > 100) $fatal(1, "tb_sxrv_vmrb: cmd never ready");
      end
      @(negedge clk);
      cmd_valid = 1'b0;
      gy = 0;
      while (!done_valid) begin
        @(negedge clk);
        gy++;
        if (gy > 2000) $fatal(1, "tb_sxrv_vmrb: bridge operation never completed");
      end
      check("cmd done echoes idx", done_idx === idx);
      check("cmd done echoes xid", done_xid === xid);
      check("cmd done echoes op", done_op === op);
      cycles = gy;
      @(negedge clk);
    end
  endtask

  // ------------------------------------------------------------------ tests
  initial begin
    // ---------------------------------------------------------------- decode checks
    begin
      decoded_t d;
      d = sxrv_decode(enc_bridge(C1_VMREAD, 5'd5, 3'd3, 1'b1));
      check("decode vmread valid/op/fu", d.valid && d.op == OP_VMREAD && d.fu == FU_MXU);
      check("decode vmread writes vd", d.writes_vreg && d.vd == 5'd5);
      check("decode vmread has no vs1/vs2", d.vs1 == '0 && d.vs2 == '0);
      check("vmread reads_vd is false under vta=0",
            !sxrv_reads_vd(enc_bridge(C1_VMREAD, 5'd5, 3'd3, 1'b0), 1'b0));
      d = sxrv_decode(enc_bridge(C1_VMWRITE, 5'd7, 3'd3, 1'b1));
      check("decode vmwrite valid/op/fu", d.valid && d.op == OP_VMWRITE && d.fu == FU_MXU);
      check("decode vmwrite keeps vreg field and no vreg write",
            !d.writes_vreg && d.vd == 5'd7 && d.vs1 == '0 && d.vs2 == '0);
      check("vmwrite reads vd under either tail policy",
            sxrv_reads_vd(enc_bridge(C1_VMWRITE, 5'd7, 3'd3, 1'b0), 1'b0) &&
            sxrv_reads_vd(enc_bridge(C1_VMWRITE, 5'd7, 3'd3, 1'b0), 1'b1));
      d = sxrv_decode(enc_bridge(C1_VMZERO, 5'd0, 3'd2, 1'b0));
      check("decode vmzero valid/op/fu", d.valid && d.op == OP_VMZERO && d.fu == FU_MXU);
      check("decode vmzero has no vreg operand", !d.writes_vreg && d.vd == '0 && !d.vs1 && !d.vs2);
      check("vmzero does not read vd", !sxrv_reads_vd(enc_bridge(C1_VMZERO, 5'd0, 3'd2, 1'b0), 1'b0));
      d = sxrv_decode(enc_bridge(C1_VMFLUSH, 5'd0, 3'd1, 1'b0));
      check("decode vmflush valid/op/fu", d.valid && d.op == OP_VMFLUSH && d.fu == FU_MXU);
      check("decode vmflush has no vreg operand", !d.writes_vreg && d.vd == '0 && !d.vs1 && !d.vs2);
      check("vmflush does not read vd", !sxrv_reads_vd(enc_bridge(C1_VMFLUSH, 5'd0, 3'd1, 1'b0), 1'b0));
      // vmmacc must not decode its k/fmt/tile fields as vector sources either.
      d = sxrv_decode({6'd0, 1'b1, 3'd4, 2'd0, 5'd8, 3'd0, 5'd3, 7'h2B});
      check("vmmacc decode has no vs1/vs2/vd source fields",
            d.valid && d.op == OP_VMMACC && d.vs1 == '0 && d.vs2 == '0 && d.vd == '0);
      check("vmmacc reads_vd is false", !sxrv_reads_vd({6'd0, 1'b1, 3'd4, 2'd0, 5'd8, 3'd0, 5'd3, 7'h2B}, 1'b0));
      check("is_bridge classifies all four",
            sxrv_is_bridge(OP_VMREAD) && sxrv_is_bridge(OP_VMWRITE) &&
            sxrv_is_bridge(OP_VMZERO) && sxrv_is_bridge(OP_VMFLUSH) &&
            !sxrv_is_bridge(OP_VMMACC));
      check("bridge ops are in the memory ordering class",
            sxrv_is_mem(OP_VMREAD) && sxrv_is_mem(OP_VMWRITE) &&
            sxrv_is_mem(OP_VMZERO) && sxrv_is_mem(OP_VMFLUSH));
      check("bridge COW writes publish at retire, reads do not",
            sxrv_commits_tile(OP_VMWRITE) && sxrv_commits_tile(OP_VMZERO) &&
            !sxrv_commits_tile(OP_VMREAD));
      check("bridge ops do not wait for a pre-retire store grant",
            !sxrv_needs_commit(OP_VMREAD) && !sxrv_needs_commit(OP_VMWRITE) &&
            !sxrv_needs_commit(OP_VMZERO) && !sxrv_needs_commit(OP_VMFLUSH) &&
            sxrv_needs_commit(OP_VMMACC));
    end

    // Initialize the memories with distinct patterns.
    for (int unsigned r = 0; r < RM; r++)
      for (int unsigned c = 0; c < RN; c++) begin
        src_mem[r][c]    = 32'h1000_0000 + (r * 100 + c);
        sram_mem[r][c]   = 32'h2000_0000 + (r * 100 + c);
        shadow_mem[0][r][c] = 32'h3000_0000 + (r * 100 + c);
        shadow_mem[1][r][c] = 32'h4000_0000 + (r * 100 + c);
      end
    for (int unsigned i = 0; i < HALF_WORDS; i++) begin
      vec_src[i] = 32'h5000_0000 + i;
      vec_dst[i] = 32'hDEAD_BEEF;
    end

    reset_dut;
    check("reset: bridge ready and idle", cmd_ready && !busy && !done_valid);
    check("reset: busy flag false", !busy);

    // ---------------------------------------------------------------- B1 vmread half 0
    begin
      int unsigned cyc;
      int unsigned rd0, wr0, fl0;
      logic [31:0] exp;
      bit ok;
      rd0 = row_rd_count; wr0 = row_wr_count; fl0 = fill_beats;
      // Make src_mem rows 0..15 uniquely identifiable.
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++)
          src_mem[r][c] = 32'hA000_0000 + (r * RN + c);
      for (int unsigned i = 0; i < HALF_WORDS; i++) vec_dst[i] = 32'hDEAD_BEEF;
      shadow_writes_seen = 1'b0;
      sram_writes_seen = 1'b0;
      send_cmd(MXBR_READ, 3'd0, 1'b0, 6'd5, 1'b1, 2'd0, 4'd1, 16'h0101, cyc);
      check("B1 vmread reads exactly the 16 selected rows",
            row_rd_count - rd0 == HALF_ROWS);
      check("B1 vmread writes no accumulator row", row_wr_count - wr0 == 0);
      check("B1 vmread fills the whole register in 8 windows", fill_beats - fl0 == NWIN);
      check("B1 vmread fill register is the renamed destination", fill_reg == 6'd5);
      ok = 1'b1;
      for (int unsigned i = 0; i < HALF_WORDS; i++) begin
        exp = 32'hA000_0000 + i;   // row-major half: row=i/32, col=i%32
        if (vec_dst[i] !== exp) begin
          ok = 1'b0;
          if (i < 4) $display("  B1 idx %0d got %h want %h", i, vec_dst[i], exp);
        end
      end
      check("B1 vmread gearbox word order matches row-major half-tile", ok);
      check("B1 vmread never writes shadow or SRAM", !shadow_writes_seen && !sram_writes_seen);
      check("B1 vmread emits no flush notification", flush_done_count == 0);
    end

    // ---------------------------------------------------------------- B1b 8 x 8 transpose layout
    begin
      int unsigned cyc, rd0, fl0;
      logic [31:0] exp;
      bit ok;
      int unsigned r, c, r2, c2;
      rd0 = row_rd_count; fl0 = fill_beats;
      for (int unsigned rr = 0; rr < RM; rr++)
        for (int unsigned cc = 0; cc < RN; cc++)
          src_mem[rr][cc] = 32'hA100_0000 + (rr * RN + cc);
      for (int unsigned i = 0; i < HALF_WORDS; i++) vec_dst[i] = 32'hDEAD_BEEF;
      next_layout = MXLAY_T8;
      send_cmd(MXBR_READ, 3'd0, 1'b0, 6'd6, 1'b1, 2'd0, 4'd7, 16'h0111, cyc);
      next_layout = MXLAY_NATIVE;
      check("B1b T8 reads exactly the selected 16 rows", row_rd_count - rd0 == HALF_ROWS);
      check("B1b T8 fills the whole register in 8 windows", fill_beats - fl0 == NWIN);
      ok = 1'b1;
      for (int unsigned i = 0; i < HALF_WORDS; i++) begin
        r = i / RN; c = i % RN;
        r2 = ((r / 8) * 8) + (c % 8);
        c2 = ((c / 8) * 8) + (r % 8);
        exp = 32'hA100_0000 + (r2 * RN + c2);
        if (vec_dst[i] !== exp) begin
          ok = 1'b0;
          if (i < 4) $display("  B1b idx %0d got %h want %h", i, vec_dst[i], exp);
        end
      end
      check("B1b T8 transposes every 8 x 8 block of the selected half", ok);
      // Half 1: rows 16..31, transposed within each 8 x 8 block too.
      for (int unsigned i = 0; i < HALF_WORDS; i++) vec_dst[i] = 32'hDEAD_BEEF;
      next_layout = MXLAY_T8;
      send_cmd(MXBR_READ, 3'd0, 1'b1, 6'd14, 1'b0, 2'd0, 4'd15, 16'h0112, cyc);
      next_layout = MXLAY_NATIVE;
      ok = 1'b1;
      for (int unsigned i = 0; i < HALF_WORDS; i++) begin
        r = i / RN; c = i % RN;
        r2 = ((r / 8) * 8) + (c % 8);
        c2 = ((c / 8) * 8) + (r % 8);
        exp = 32'hA100_0000 + ((HALF_ROWS + r2) * RN + c2);
        if (vec_dst[i] !== exp) begin
          ok = 1'b0;
          if (i < 4) $display("  B1b half1 idx %0d got %h want %h", i, vec_dst[i], exp);
        end
      end
      check("B1b T8 half 1 selects rows 16..31 and transposes blocks", ok);
      $display("B1b T8 cycles=%0d fill_beats=%0d", cyc, fill_beats - fl0);
    end

    // ---------------------------------------------------------------- B2 vmread half 1
    begin
      int unsigned cyc;
      logic [31:0] exp;
      bit ok;
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++)
          src_mem[r][c] = 32'hB100_0000 + (r * RN + c);
      for (int unsigned i = 0; i < HALF_WORDS; i++) vec_dst[i] = 32'hDEAD_BEEF;
      send_cmd(MXBR_READ, 3'd0, 1'b1, 6'd9, 1'b1, 2'd0, 4'd2, 16'h0102, cyc);
      ok = 1'b1;
      for (int unsigned i = 0; i < HALF_WORDS; i++) begin
        exp = 32'hB100_0000 + HALF_WORDS + i;   // rows 16..31
        if (vec_dst[i] !== exp) begin
          ok = 1'b0;
          if (i < 4) $display("  B2 idx %0d got %h want %h", i, vec_dst[i], exp);
        end
      end
      check("B2 vmread half 1 selects rows 16..31", ok);
      check("B2 vmread half 1 fill register is 9", fill_reg == 6'd9);
    end

    // ---------------------------------------------------------------- B3 vmwrite half 0
    begin
      int unsigned cyc;
      int unsigned w0, d0;
      logic [31:0] exp;
      bit ok;
      // Clear both shadow slots so stale data cannot pass.
      for (int unsigned s = 0; s < NSLOT; s++)
        for (int unsigned r = 0; r < RM; r++)
          for (int unsigned c = 0; c < RN; c++) shadow_mem[s][r][c] = 32'hEEEE_0000 + s*10000 + r*100 + c;
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++)
          src_mem[r][c] = 32'hC000_0000 + (r * RN + c);
      for (int unsigned i = 0; i < HALF_WORDS; i++) vec_src[i] = 32'hD000_0000 + i;
      w0 = row_wr_count; d0 = drain_reqs;
      send_cmd(MXBR_WRITE, 3'd2, 1'b0, 6'd7, 1'b1, 2'd1, 4'd3, 16'h0203, cyc);
      check("B3 vmwrite drains all 8 active windows", drain_reqs - d0 == NWIN);
      check("B3 vmwrite writes every row of the work slot (32 rows)", row_wr_count - w0 == RM);
      check("B3 vmwrite drain register is the source register", drain_reg == 6'd7);
      ok = 1'b1;
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++) begin
          if (r < HALF_ROWS)
            exp = vec_src[r * RN + c];
          else
            exp = src_mem[r][c];   // other half preserved from committed source
          if (shadow_mem[1][r][c] !== exp) begin
            ok = 1'b0;
            if (r < 2 && c < 3) $display("  B3 r%0d c%0d got %h want %h", r, c, shadow_mem[1][r][c], exp);
          end
        end
      check("B3 vmwrite selected half from VRF and preserved other half", ok);
      check("B3 vmwrite left the committed source and slot 0 alone",
            shadow_mem[0][0][0] === 32'hEEEE_0000 &&
            src_mem[0][0] === 32'hC000_0000);
    end

    // ---------------------------------------------------------------- B4 vmwrite half 1
    begin
      int unsigned cyc;
      logic [31:0] exp;
      bit ok;
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++)
          src_mem[r][c] = 32'hC100_0000 + (r * RN + c);
      for (int unsigned i = 0; i < HALF_WORDS; i++) vec_src[i] = 32'hD100_0000 + i;
      // destination slot 0 (the other working slot); source still committed in shadow
      send_cmd(MXBR_WRITE, 3'd2, 1'b1, 6'd12, 1'b1, 2'd0, 4'd4, 16'h0204, cyc);
      ok = 1'b1;
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++) begin
          if (r >= HALF_ROWS)
            exp = vec_src[(r - HALF_ROWS) * RN + c];
          else
            exp = src_mem[r][c];
          if (shadow_mem[0][r][c] !== exp) begin
            ok = 1'b0;
            if (r < 2 && c < 3) $display("  B4 r%0d c%0d got %h want %h", r, c, shadow_mem[0][r][c], exp);
          end
        end
      check("B4 vmwrite half 1 updates rows 16..31 and preserves rows 0..15", ok);
      check("B4 vmwrite drain register is 12", drain_reg == 6'd12);
    end

    // ---------------------------------------------------------------- B5 vmzero
    begin
      int unsigned cyc;
      int unsigned w0, r0;
      bit ok;
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++) shadow_mem[1][r][c] = 32'hFFFF_FFFF;
      w0 = row_wr_count; r0 = row_rd_count;
      send_cmd(MXBR_ZERO, 3'd4, 1'b0, 6'd0, 1'b0, 2'd1, 4'd5, 16'h0205, cyc);
      check("B5 vmzero reads no source rows", row_rd_count - r0 == 0);
      check("B5 vmzero writes all 32 zero rows", row_wr_count - w0 == RM);
      ok = 1'b1;
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++)
          if (shadow_mem[1][r][c] !== 32'd0) ok = 1'b0;
      check("B5 vmzero produced an all-zero working version", ok);
      check("B5 vmzero leaves the other slot untouched",
            shadow_mem[0][0][0] !== 32'd0);
    end

    // ---------------------------------------------------------------- B6 vmflush shadow -> SRAM
    begin
      int unsigned cyc;
      int unsigned w0, rd0, flc;
      logic [31:0] exp;
      bit ok;
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++) begin
          src_mem[r][c] = 32'hE000_0000 + (r * RN + c);
          sram_mem[r][c] = 32'hDEAD_0000 + (r * RN + c);
        end
      w0 = row_wr_count; rd0 = row_rd_count; flc = flush_done_count;
      shadow_writes_seen = 1'b0; sram_writes_seen = 1'b0;
      flush_seen_after_done = 1'b0;
      send_cmd(MXBR_FLUSH, 3'd5, 1'b0, 6'd0, 1'b1, 2'd0, 4'd6, 16'h0306, cyc);
      check("B6 vmflush reads all 32 committed rows", row_rd_count - rd0 == RM);
      check("B6 vmflush writes all 32 SRAM rows", row_wr_count - w0 == RM);
      check("B6 vmflush wrote the SRAM home, not a shadow", sram_writes_seen && !shadow_writes_seen);
      ok = 1'b1;
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++) begin
          exp = src_mem[r][c];
          if (sram_mem[r][c] !== exp) ok = 1'b0;
        end
      check("B6 vmflush materialized the committed version", ok);
      check("B6 vmflush sent one flush notification with the accumulator id",
            (flush_done_count - flc == 1) && (last_flush_id == 3'd5));
    end

    // ---------------------------------------------------------------- B7 vmflush already in SRAM
    begin
      int unsigned cyc;
      int unsigned w0, rd0, flc;
      w0 = row_wr_count; rd0 = row_rd_count; flc = flush_done_count;
      send_cmd(MXBR_FLUSH, 3'd5, 1'b0, 6'd0, 1'b0, 2'd0, 4'd7, 16'h0307, cyc);
      check("B7 vmflush on an SRAM accumulator reads no rows", row_rd_count == rd0);
      check("B7 vmflush on an SRAM accumulator writes no rows", row_wr_count == w0);
      check("B7 vmflush on SRAM still notifies the tile map",
            flush_done_count - flc == 1);
    end

    // ---------------------------------------------------------------- B8 backpressure
    begin
      int unsigned cyc;
      logic [31:0] exp;
      bit ok;
      // Hold fill_ready low for a few cycles while a read is running.
      @(negedge clk);
      fill_ready = '0;
      fork
        begin
          send_cmd(MXBR_READ, 3'd1, 1'b0, 6'd2, 1'b1, 2'd0, 4'd8, 16'h0408, cyc);
        end
        begin
          repeat (5) @(negedge clk);
          fill_ready = {LANES{1'b1}};
        end
      join
      ok = 1'b1;
      for (int unsigned i = 0; i < HALF_WORDS; i++) begin
        exp = 32'hE000_0000 + i;
        if (vec_dst[i] !== exp) ok = 1'b0;
      end
      check("B8 fill backpressure stalls without corrupting the transfer", ok);

      // Hold drain readiness low; the bridge must not issue a drain request until ready.
      @(negedge clk);
      drain_ready = '0;
      drain_win_ready = '0;
      begin
        int unsigned d0;
        d0 = drain_reqs;
        fork
          begin
            send_cmd(MXBR_WRITE, 3'd1, 1'b0, 6'd3, 1'b1, 2'd1, 4'd9, 16'h0409, cyc);
          end
          begin
            repeat (6) @(negedge clk);
            if (drain_reqs != d0) begin
              errors++;
              $display("FAIL B8 drain request issued while not ready");
            end
            drain_ready = {LANES{1'b1}};
            drain_win_ready = {LANES{1'b1}};
          end
        join
      end
      check("B8 drain waits for window readiness before requesting", drain_reqs > 0);
    end

    // ---------------------------------------------------------------- B8b per-lane ready
    // Independent per-lane readiness is the case the shared all-lanes-ready test cannot see:
    // a lane that accepts the correct window must not be written again while another lane is
    // still stalled. Every lane/window is expected to accept exactly once.
    begin
      int unsigned cyc, total0, part0, rng;
      logic [31:0] exp;
      bit ok;
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++)
          src_mem[r][c] = 32'hE100_0000 + (r * RN + c);
      for (int unsigned i = 0; i < HALF_WORDS; i++) vec_dst[i] = 32'hDEAD_BEEF;
      clear_fill_mon;
      total0 = fill_accept_total;
      part0  = fill_partial_events;
      rng = 32'h1357_9BDF;
      @(negedge clk);
      fill_ready = '0;
      fork
        begin
          send_cmd(MXBR_READ, 3'd1, 1'b0, 6'd2, 1'b1, 2'd0, 4'd8, 16'h0408, cyc);
        end
        begin
          while (!busy) @(negedge clk);
          while (!done_valid) begin
            @(negedge clk);
            rng = rng * 32'd1664525 + 32'd1013904223;
            fill_ready = rng[LANES-1:0];
          end
          fill_ready = {LANES{1'b1}};
        end
      join
      check("B8b random per-lane ready accepted every lane/window once",
            ((fill_accept_total - total0) == LANES * NWIN) && (fill_dup_seen_q == '0));
      check("B8b random ready exercised partial-window acceptance",
            fill_partial_events > part0);
      ok = 1'b1;
      for (int unsigned i = 0; i < HALF_WORDS; i++) begin
        exp = 32'hE100_0000 + i;
        if (vec_dst[i] !== exp) ok = 1'b0;
      end
      check("B8b random per-lane ready left the destination exact", ok);
      @(negedge clk);
      fill_ready = {LANES{1'b1}};
    end

    // ---------------------------------------------------------------- B8c one lane blocked
    begin
      int unsigned cyc, total0, b0, b1, b2, b3;
      logic [31:0] exp;
      bit ok;
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++)
          src_mem[r][c] = 32'hE200_0000 + (r * RN + c);
      for (int unsigned i = 0; i < HALF_WORDS; i++) vec_dst[i] = 32'hDEAD_BEEF;
      clear_fill_mon;
      total0 = fill_accept_total;
      b0 = fill_accept_lane[0]; b1 = fill_accept_lane[1];
      b2 = fill_accept_lane[2]; b3 = fill_accept_lane[3];
      @(negedge clk);
      fill_ready = 4'b1011;   // lane 2 blocked for twenty cycles
      fork
        begin
          send_cmd(MXBR_READ, 3'd1, 1'b0, 6'd2, 1'b1, 2'd0, 4'd8, 16'h0408, cyc);
        end
        begin
          while (fill_en == '0) @(negedge clk);
          repeat (20) @(negedge clk);
          check("B8c ready lanes accepted once and blocked lane none",
                ((fill_accept_lane[0] - b0) == 1) &&
                ((fill_accept_lane[1] - b1) == 1) &&
                ((fill_accept_lane[2] - b2) == 0) &&
                ((fill_accept_lane[3] - b3) == 1) &&
                (fill_dup_seen_q == '0));
          fill_ready = {LANES{1'b1}};
        end
      join
      check("B8c every lane eventually accepted all windows exactly once",
            ((fill_accept_lane[0] - b0) == NWIN) &&
            ((fill_accept_lane[1] - b1) == NWIN) &&
            ((fill_accept_lane[2] - b2) == NWIN) &&
            ((fill_accept_lane[3] - b3) == NWIN) &&
            ((fill_accept_total - total0) == LANES * NWIN) &&
            (fill_dup_seen_q == '0));
      ok = 1'b1;
      for (int unsigned i = 0; i < HALF_WORDS; i++) begin
        exp = 32'hE200_0000 + i;
        if (vec_dst[i] !== exp) ok = 1'b0;
      end
      check("B8c delayed lane did not corrupt the fill", ok);
    end

    // ---------------------------------------------------------------- B8d kill after partial accept
    begin
      int unsigned cyc, total0, done0, guard;
      logic [31:0] exp;
      bit ok;
      for (int unsigned r = 0; r < RM; r++)
        for (int unsigned c = 0; c < RN; c++)
          src_mem[r][c] = 32'hE300_0000 + (r * RN + c);
      for (int unsigned i = 0; i < HALF_WORDS; i++) vec_dst[i] = 32'hDEAD_BEEF;
      clear_fill_mon;
      done0 = done_count;
      @(negedge clk);
      fill_ready = 4'b1011;
      cmd_valid = 1'b1;
      cmd_op = MXBR_READ;
      cmd_acc = 3'd2;
      cmd_home = 3'd2;
      cmd_half = 1'b0;
      cmd_vreg = 6'd3;
      cmd_src_shadow = 1'b1;
      cmd_dst_slot = 2'd0;
      cmd_idx = 4'd13;
      cmd_xid = 16'h060D;
      guard = 0;
      while (!cmd_ready && (guard < 100)) begin @(negedge clk); guard++; end
      @(negedge clk);
      cmd_valid = 1'b0;
      guard = 0;
      while ((fill_en == '0) && (guard < 100)) begin @(negedge clk); guard++; end
      repeat (3) @(negedge clk);
      check("B8d partial acceptance happened before the kill", fill_accept_total > 0);
      total0 = fill_accept_total;
      flush = 1'b1;
      @(negedge clk);
      flush = 1'b0;
      repeat (6) @(negedge clk);
      check("B8d kill leaves the bridge idle", !busy);
      check("B8d kill emits no completion", done_count == done0);
      check("B8d kill stops further fills", fill_accept_total == total0);
      check("B8d kill left no duplicate acceptance", fill_dup_seen_q == '0);
      @(negedge clk);
      fill_ready = {LANES{1'b1}};
      send_cmd(MXBR_READ, 3'd2, 1'b0, 6'd3, 1'b1, 2'd0, 4'd14, 16'h060E, cyc);
      ok = 1'b1;
      for (int unsigned i = 0; i < HALF_WORDS; i++) begin
        exp = 32'hE300_0000 + i;
        if (vec_dst[i] !== exp) ok = 1'b0;
      end
      check("B8d bridge works after a partially-accepted kill", ok);
    end

    // ---------------------------------------------------------------- B9 kill aborts
    begin
      int unsigned cyc;
      int unsigned d0, f0, done0, flush0;
      d0 = fill_beats; f0 = row_wr_count; done0 = done_count; flush0 = flush_done_count;
      @(negedge clk);
      // Start a read and pulse flush a few cycles later, mid-transfer.
      cmd_valid = 1'b1;
      cmd_op = MXBR_READ;
      cmd_acc = 3'd6;
      cmd_home = 3'd6;
      cmd_half = 1'b0;
      cmd_vreg = 6'd4;
      cmd_src_shadow = 1'b1;
      cmd_dst_slot = 2'd0;
      cmd_idx = 4'd10;
      cmd_xid = 16'h050A;
      while (!cmd_ready) @(negedge clk);
      @(negedge clk);
      cmd_valid = 1'b0;
      repeat (4) @(negedge clk);
      flush = 1'b1;
      @(negedge clk);
      flush = 1'b0;
      repeat (8) @(negedge clk);
      check("B9 kill leaves the bridge idle", !busy);
      check("B9 kill emits no completion", done_count == done0);
      check("B9 kill emits no flush notification", flush_done_count == flush0);
      check("B9 kill wrote no accumulator rows", row_wr_count == f0);
      check("B9 killed read stopped filling", fill_beats == d0);
      @(negedge clk);
      // And the bridge is usable again after the kill.
      send_cmd(MXBR_READ, 3'd6, 1'b0, 6'd4, 1'b1, 2'd0, 4'd11, 16'h050B, cyc);
      check("B9 a new command runs after the kill", done_count > done0);
    end

    // ---------------------------------------------------------------- B10 performance counters
    // The counters are the terms a bridge throughput budget is made of. A clean vmread moves
    // the exact half-tile over the fill port with no stalls or row copies; per-lane fill
    // backpressure and drain-ready backpressure show up only in their own counters; the
    // preserve copy and flush row-write are copy cycles, and vmzero moves no VRF bytes.
    begin
      int unsigned cyc;
      int unsigned busy0, fill0, drain0, copy0, bytes0;
      // Clean vmread: 4 lanes x 8 windows x 64 bytes = 2048 bytes = HALF_WORDS * 4.
      busy0 = perf_busy_cycles; fill0 = perf_fill_stall; bytes0 = perf_bytes;
      drain0 = perf_drain_stall; copy0 = perf_copy_cycles;
      send_cmd(MXBR_READ, 3'd1, 1'b0, 6'd2, 1'b1, 2'd0, 4'd15, 16'h070F, cyc);
      check("B10 clean vmread counts busy cycles", perf_busy_cycles > busy0);
      check("B10 clean vmread moves exactly the half-tile bytes",
            (perf_bytes - bytes0) == 32'(HALF_WORDS * 4));
      check("B10 clean vmread has no fill/drain stall or copy cycles",
            (perf_fill_stall == fill0) && (perf_drain_stall == drain0) &&
            (perf_copy_cycles == copy0));

      // A lane held off for twenty cycles adds exactly its wait to fill_stall and no extra bytes.
      @(negedge clk);
      fill_ready = 4'b1011;
      fill0 = perf_fill_stall; bytes0 = perf_bytes;
      fork
        begin
          send_cmd(MXBR_READ, 3'd1, 1'b0, 6'd2, 1'b1, 2'd0, 4'd16, 16'h0710, cyc);
        end
        begin
          while (fill_en == '0) @(negedge clk);
          repeat (20) @(negedge clk);
          fill_ready = {LANES{1'b1}};
        end
      join
      check("B10 per-lane fill backpressure counts fill stall cycles",
            (perf_fill_stall - fill0) >= 32'd20);
      check("B10 per-lane fill backpressure still moves the half-tile once",
            (perf_bytes - bytes0) == 32'(HALF_WORDS * 4));

      // Drain readiness held off: no request is issued, and the wait is counted as drain stall.
      @(negedge clk);
      drain_ready = '0;
      drain_win_ready = '0;
      drain0 = perf_drain_stall; bytes0 = perf_bytes; copy0 = perf_copy_cycles;
      fork
        begin
          send_cmd(MXBR_WRITE, 3'd1, 1'b0, 6'd3, 1'b1, 2'd1, 4'd17, 16'h0711, cyc);
        end
        begin
          repeat (6) @(negedge clk);
          drain_ready = {LANES{1'b1}};
          drain_win_ready = {LANES{1'b1}};
        end
      join
      check("B10 drain backpressure counts drain stall cycles",
            (perf_drain_stall - drain0) >= 32'd3);
      check("B10 vmwrite drains the half-tile and counts the preserve copy",
            ((perf_bytes - bytes0) == 32'(HALF_WORDS * 4)) && (perf_copy_cycles > copy0));

      // vmflush shadow -> SRAM copies rows (copy cycles) but moves no VRF bytes.
      bytes0 = perf_bytes; copy0 = perf_copy_cycles; busy0 = perf_busy_cycles;
      send_cmd(MXBR_FLUSH, 3'd5, 1'b0, 6'd0, 1'b1, 2'd0, 4'd18, 16'h0712, cyc);
      check("B10 vmflush counts copy cycles and no VRF bytes",
            (perf_copy_cycles > copy0) && (perf_bytes == bytes0) &&
            (perf_busy_cycles > busy0));

      // vmzero writes rows only: busy, but neither copy cycles nor VRF bytes.
      bytes0 = perf_bytes; copy0 = perf_copy_cycles; busy0 = perf_busy_cycles;
      send_cmd(MXBR_ZERO, 3'd4, 1'b0, 6'd0, 1'b0, 2'd1, 4'd19, 16'h0713, cyc);
      check("B10 vmzero counts busy cycles and moves no VRF bytes or copies",
            (perf_busy_cycles > busy0) && (perf_bytes == bytes0) &&
            (perf_copy_cycles == copy0));
    end

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_vmrb: %0d errors", errors);
    $finish;
  end

endmodule
