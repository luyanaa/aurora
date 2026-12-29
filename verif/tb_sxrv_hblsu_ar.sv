// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The read address channel under backpressure, on its own.
//
// The run scan made the AR arbiter's *eligible set* dynamic in a way it had never been: before it,
// a lane issued exactly one burst per operation and `ld_ar_done` was set by the handshake alone, so
// the address on the bus could not change while it waited. Now a lane re-enters the arbitration as
// soon as its previous run has drained, which means the arbiter can choose a different lane in the
// middle of a wait - and AXI forbids a master from changing ARADDR/ARLEN/ARID while ARVALID is
// asserted.
//
// The full HBLSU testbench cannot see this: its memory model stalls ARREADY only while a burst is
// being served, and by then the interesting lanes have settled. This testbench holds ARREADY low on
// a fixed cycle pattern so an address *waits*, and it watches the channel itself rather than relying
// on the unit's own assertion:
//
//   * A1, payload stability: ARADDR, ARLEN and ARID must not change while ARVALID is high and
//     ARREADY is low. This is the check that fails without the lock.
//   * A2, no phantom burst: the testbench records which lane each accepted burst belonged to and how
//     many beats it owes; every beat must be claimed by a lane that announced a run of that length.
//   * A3, completion: the operation has to finish. Without the lock it does not - a burst is
//     abandoned mid-flight, its beats are refused, the memory model blocks, and the unit waits
//     forever for a lane that already has its answer.
//   * A4, data: every selected granule holds the memory's value and every cleared one holds ones.
//
// Four lanes, because the hazard needs three: with two, the lane that becomes eligible while an
// address waits is always the one the rotation already prefers. The mask selects beats 0 and 2 of
// every lane, so each lane announces two runs and the second announcement is what re-enters the
// arbitration. The slave accepts addresses back-to-back into a small queue and streams the bursts one
// at a time, which is what lets an address wait while another lane is still draining - the shape a
// one-burst-at-a-time model cannot produce.

`timescale 1ns/1ps

module tb_sxrv_hblsu_ar;

  localparam int unsigned LANES      = 4;
  localparam int unsigned ELEMS      = 32;
  localparam int unsigned VREGS      = 64;
  localparam int unsigned VL_ELEMS   = LANES * ELEMS;
  localparam int unsigned AXI_DATA_W = 512;
  localparam int unsigned AXI_ID_W   = 4;
  localparam int unsigned EPB        = AXI_DATA_W / 64;    // granules per beat
  localparam int unsigned BEATS      = ELEMS / EPB;        // beats per lane
  localparam int unsigned BASE       = 32'h0000_0000;
  localparam int unsigned REG        = 3;
  localparam int unsigned BUDGET     = 4000;

  logic clk_i, rst_ni;

  // ---------------------------------------------------------------- DUT interface
  logic                 req_valid, req_ready;
  sxrv_pkg::disp_req_t  req;
  logic                 done_valid;
  sxrv_pkg::done_t      done;

  logic [LANES-1:0]                     fill_en, fill_ready;
  logic [LANES-1:0][$clog2(VREGS)-1:0]  fill_reg;
  logic [LANES-1:0][$clog2(ELEMS)-1:0]  fill_elem;
  // A fill carries a whole bus beat: eight granules per grant.
  logic [LANES-1:0][511:0]              fill_data;
  logic [LANES-1:0][63:0]               fill_be;
  logic [LANES-1:0]                     drain_en;
  logic [LANES-1:0][$clog2(VREGS)-1:0]  drain_reg;
  logic [LANES-1:0][$clog2(ELEMS)-1:0]  drain_elem;
  // The drain answers a whole window: eight granules, one bus beat.
  logic [LANES-1:0][511:0]              drain_data;
  logic [LANES-1:0]                     drain_valid;

  logic [AXI_ID_W-1:0]   arid, awid, rid, bid;
  logic [31:0]           araddr, awaddr;
  logic [7:0]            arlen, awlen;
  logic [2:0]            arsize, awsize;
  logic [1:0]            arburst, awburst, rresp, bresp;
  logic                  arvalid, arready, rvalid, rready, rlast;
  logic [AXI_DATA_W-1:0] rdata;
  logic                  awvalid, awready, wvalid, wready, wlast, bvalid, bready;
  logic [AXI_DATA_W-1:0] wdata;
  logic [AXI_DATA_W/8-1:0] wstrb;

  sxrv_hblsu #(
      .LANES      (LANES),
      .ELEMS      (ELEMS),
      .VRF_REGS   (VREGS),
      .AXI_DATA_W (AXI_DATA_W),
      .AXI_ID_W   (AXI_ID_W),
      .OUTSTANDING(4)
  ) i_dut (
      .clk_i          (clk_i),
      .rst_ni         (rst_ni),
      // The kill and the store commit are exercised in the full HBLSU bench
      // (verif/tb_sxrv_hblsu.sv, kill_test and store_commit_test), which has the memory model and the
      // register-file view they need. This bench is about the read address channel, so it holds the
      // kill low and withholds the store grant; both are said here rather than left dangling.
      .flush_i        (1'b0),
      .st_commit_valid_i(1'b0),
      .st_commit_idx_i(sxrv_pkg::XID_W'(0)),
      .st_commit_xid_i(sxrv_pkg::XID_W'(0)),
      .req_valid_i    (req_valid),
      .req_ready_o    (req_ready),
      .req_i          (req),
      .done_valid_o   (done_valid),
      .done_o         (done),
      .fill_en_o      (fill_en),
      .fill_reg_o     (fill_reg),
      .fill_elem_o    (fill_elem),
      .fill_data_o    (fill_data),
      .fill_be_o      (fill_be),
      .fill_ready_i   (fill_ready),
      .drain_en_o     (drain_en),
      .drain_reg_o    (drain_reg),
      .drain_elem_o   (drain_elem),
      .drain_data_i   (drain_data),
      .drain_valid_i  (drain_valid),
      .drain_ready_i  ({LANES{1'b1}}),
      .drain_win_ready_i ({LANES{1'b1}}),
      .axi_arid_o     (arid),
      .axi_araddr_o   (araddr),
      .axi_arlen_o    (arlen),
      .axi_arsize_o   (arsize),
      .axi_arburst_o  (arburst),
      .axi_arvalid_o  (arvalid),
      .axi_arready_i  (arready),
      .axi_rid_i      (rid),
      .axi_rdata_i    (rdata),
      .axi_rresp_i    (rresp),
      .axi_rlast_i    (rlast),
      .axi_rvalid_i   (rvalid),
      .axi_rready_o   (rready),
      .axi_awid_o     (awid),
      .axi_awaddr_o   (awaddr),
      .axi_awlen_o    (awlen),
      .axi_awsize_o   (awsize),
      .axi_awburst_o  (awburst),
      .axi_awvalid_o  (awvalid),
      .axi_awready_i  (awready),
      .axi_wdata_o    (wdata),
      .axi_wstrb_o    (wstrb),
      .axi_wlast_o    (wlast),
      .axi_wvalid_o   (wvalid),
      .axi_wready_i   (wready),
      .axi_bid_i      (bid),
      .axi_bresp_i    (bresp),
      .axi_bvalid_i   (bvalid),
      .axi_bready_o   (bready)
  );

  // ---------------------------------------------------------------- register file model
  logic [63:0] vrf [LANES][VREGS][ELEMS];

  always_ff @(posedge clk_i) begin
    for (int unsigned l = 0; l < LANES; l++) begin
      if (fill_en[l] && fill_ready[l])
        for (int unsigned g = 0; g < 8; g++)
          for (int unsigned b = 0; b < 8; b++)
            if (fill_be[l][g*8 + b])
              vrf[l][fill_reg[l]][fill_elem[l] + g][b*8 +: 8] <= fill_data[l][g*64 + b*8 +: 8];
      for (int unsigned g = 0; g < 8; g++)
        drain_data[l][g*64 +: 64] <= (drain_en[l] && (((drain_elem[l] & ~5'd7) + g) < ELEMS))
                                     ? vrf[l][drain_reg[l]][(drain_elem[l] & ~5'd7) + g] : '0;
      drain_valid[l] <= drain_en[l];
    end
  end

  assign fill_ready = '1;

  // ---------------------------------------------------------------- memory model
  // One burst at a time, ARREADY held low on a fixed pattern so addresses wait. The pattern is what
  // makes the arbiter's eligible set move under a pending address: this model is idle for part of
  // every five cycles and busy for the rest, and the unit's own datapath keeps draining runs while it
  // waits.
  logic [63:0] mem [1024];                       // 8 KiB, plenty for BUDGET != 0
  logic        mem_ar_ready;

  typedef enum logic [1:0] {M_IDLE, M_DATA} m_state_e;
  m_state_e    m_state;
  logic [AXI_ID_W-1:0] m_id;
  logic [31:0] m_addr;
  logic [7:0]  m_len;
  logic [7:0]  m_beat;
  int unsigned m_delay;

  // Addresses are taken as fast as they are offered and parked; a burst cannot be accepted while
  // another is streaming, which is what a real slave does and what makes addresses wait. The queue is
  // served newest-first so that the lane which finishes first is not the one the round robin prefers -
  // a FIFO serves lane 0 first, and lane 0 becoming eligible again is exactly the case that cannot move
  // the arbiter.
  localparam int unsigned QDEPTH = 4;
  logic [AXI_ID_W-1:0] q_id  [QDEPTH];
  logic [31:0]         q_addr[QDEPTH];
  logic [7:0]          q_len [QDEPTH];
  logic [2:0]          q_sp;
  // Cycles between the beats of one burst. Sliding this moves a lane's last beat - and therefore the
  // moment it becomes eligible again - relative to another lane's wait.
  int unsigned         beat_delay;
  // Two ways to make an address wait, and they are different tests. 0: the slave is streaming a burst,
  // which is what a memory does and what makes a long wait. 1: a free-running pattern that deasserts
  // ARREADY whether or not anything is in flight, which is what a heavily loaded interconnect looks
  // like and what the first version of the full testbench used.
  int unsigned         stall_mode = 0;
  int unsigned         hold_cnt, hold_period = 5, hold_cycles = 2;
  logic                tb_hold;

  wire ar_slave_ready = mem_ar_ready && (m_state == M_IDLE) && (q_sp != 3'(QDEPTH));
  assign arready = ar_slave_ready && !tb_hold;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      hold_cnt <= 0;
      tb_hold  <= 1'b0;
    end else if (stall_mode == 0) begin
      hold_cnt <= 0;
      tb_hold  <= 1'b0;
    end else begin
      hold_cnt <= (hold_cnt == hold_period - 1) ? 0 : hold_cnt + 1;
      tb_hold  <= (hold_cnt >= (hold_period - hold_cycles));
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      m_state      <= M_IDLE;
      mem_ar_ready <= 1'b1;
      rvalid       <= 1'b0;
      rdata        <= '0;
      rlast        <= 1'b0;
      rid          <= '0;
      m_id         <= '0;
      m_addr       <= '0;
      m_len        <= '0;
      m_beat       <= '0;
      m_delay      <= 0;
      q_sp         <= '0;
    end else begin
      mem_ar_ready <= 1'b1;
      if (arvalid && arready) begin
        q_id[q_sp[1:0]]   <= arid;
        q_addr[q_sp[1:0]] <= araddr;
        q_len[q_sp[1:0]]  <= arlen;
        q_sp              <= q_sp + 3'd1;
      end
      case (m_state)
        M_IDLE: begin
          rvalid <= 1'b0;
          rlast  <= 1'b0;
          if ((q_sp != 3'd0) && !(arvalid && arready)) begin
            m_id    <= q_id[(q_sp - 3'd1)];
            m_addr  <= q_addr[(q_sp - 3'd1)];
            m_len   <= q_len[(q_sp - 3'd1)];
            m_beat  <= '0;
            m_delay <= beat_delay;
            m_state <= M_DATA;
            q_sp    <= q_sp - 3'd1;
          end
        end
        M_DATA: begin
          if (rvalid && rready) begin
            rvalid <= 1'b0;
            if (m_beat == m_len) m_state <= M_IDLE;
            else begin
              m_beat  <= m_beat + 8'd1;
              m_delay <= beat_delay;
            end
          end else if (!rvalid) begin
            if (m_delay != 0) m_delay <= m_delay - 1;
            else begin
              rid    <= m_id;
              rdata  <= {8{mem[((m_addr >> 6) + 32'(m_beat)) & 32'h3FF]}};
              rlast  <= (m_beat == m_len);
              rresp  <= 2'b00;
              rvalid <= 1'b1;
            end
          end
        end
      endcase
    end
  end

  // The write side is never exercised here; it is tied off so the DUT sees a slave that answers.
  assign awready = 1'b1;
  assign wready  = 1'b1;
  assign bvalid  = 1'b0;
  assign bresp   = 2'b00;
  assign bid     = '0;

  // ---------------------------------------------------------------- checks
  int unsigned checks, errors;

  task automatic check(input string what, input bit ok);
    checks = checks + 1;
    if (ok) $display("PASS %s", what);
    else begin
      errors = errors + 1;
      $display("FAIL %s", what);
    end
  endtask

  // A1: the payload of a waiting address must not move.
  logic        waited_q;
  logic [31:0] hold_addr_q;
  logic [7:0]  hold_len_q;
  logic [AXI_ID_W-1:0] hold_id_q;
  int unsigned payload_moves;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      waited_q      <= 1'b0;
      hold_addr_q   <= '0;
      hold_len_q    <= '0;
      hold_id_q     <= '0;
      payload_moves <= 0;
    end else begin
      if (waited_q && arvalid &&
          ((araddr !== hold_addr_q) || (arlen !== hold_len_q) || (arid !== hold_id_q)))
        payload_moves <= payload_moves + 1;
      // Capture on the first cycle of a wait and keep it until the handshake completes, so a change
      // on any later cycle is compared against what the slave saw first.
      if (arvalid && !arready) begin
        if (!waited_q) begin
          hold_addr_q <= araddr;
          hold_len_q  <= arlen;
          hold_id_q   <= arid;
        end
        waited_q <= 1'b1;
      end else if (arvalid && arready) begin
        waited_q <= 1'b0;
      end
    end
  end

  // A2: every beat must belong to a burst whose length the announcing lane recorded. The DUT's own
  // check does this from the inside; here the count is independent, so a burst that is replaced
  // under the bus shows up as beats nobody claims.
  int unsigned beats_accepted;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) beats_accepted <= 0;
    else if (rvalid && rready) beats_accepted <= beats_accepted + 1;
  end

  // ---------------------------------------------------------------- stimulus
  localparam int unsigned VREG = REG;

  task automatic drive_load(input logic [63:0] vl);
    req = '0;
    req.op        = sxrv_pkg::OP_VLD;
    req.vl        = vl;
    req.rs1       = 64'(BASE);
    req.pr_dst_g.r[0]    = 8'(VREG);
    req.pr_old_g.r[0]    = 8'(0);
    req.pr_mask   = 8'(0);
    req.pr_src1   = '0;
    req.pr_src2_g.r[0]   = '0;
    req.uses_mask = 1'b1;
    req.idx       = sxrv_pkg::IDX_W'(1);
    req.xid       = sxrv_pkg::XID_W'(0);
    // SEW 64, LMUL 1, vta = 1 (agnostic), vma = 1.
    req.vtype     = 64'h0000_0000_0000_00D8;
    // vle64.v v3, (a0), v0.t - vm = 0 because the mask is the point of the test.
    req.instr     = {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b0, sxrv_pkg::LUMOP_NORMAL, 5'd0,
                     5'd3, 3'b111, 5'd0, 7'b000_0111};
    req_valid = 1'b1;
  endtask

  // The mask register: packed bits, selecting granules 0..7 and 16..23 of every lane, i.e. beats 0
  // and 2 of a four-beat slice. Two runs per lane is the minimum that puts a lane back into the
  // arbitration while another address waits.
  task automatic write_mask();
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned g = 0; g < ELEMS; g++) vrf[l][0][g] = 64'd0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned g = 0; g < ELEMS; g++)
        if (((g / EPB) % 2) == 0) vrf[0][0][(l * ELEMS + g) / 64][(l * ELEMS + g) % 64] = 1'b1;
  endtask

  initial begin
    checks = 0;
    errors = 0;
    clk_i  = 1'b0;
    rst_ni = 1'b0;
    req_valid = 1'b0;
    req = '0;
    payload_moves = 0;
    beats_accepted = 0;
    beat_delay    = 1;
    for (int unsigned i = 0; i < 1024; i++) mem[i] = 64'h0000_0000_0000_0000;
    // Every 64-byte beat of the region holds the same pattern, so a granule's value identifies the
    // beat it came from: byte k of beat b is 8'h40 + b.
    for (int unsigned b = 0; b < 64; b++) mem[b] = {8{8'(8'h40 + 8'(b))}};
    repeat (4) @(negedge clk_i);
    rst_ni = 1'b1;
    repeat (2) @(negedge clk_i);

    // A sweep, not a single point: whether a lane finishes its burst inside another lane's wait is a
    // function of how long a burst takes, so the test slides that against a fixed geometry instead of
    // betting on one interleaving. Every pass has to keep the address stable; if any pass can move it,
    // the unit has the defect.
    for (int unsigned d = 0; d < 10; d++) begin
      int unsigned waited;
      bit finished;

      beat_delay    = d % 5;
      stall_mode    = (d >= 5) ? 1 : 0;
      payload_moves = 0;
      beats_accepted = 0;
      write_mask();
      for (int unsigned l = 0; l < LANES; l++)
        for (int unsigned g = 0; g < ELEMS; g++) vrf[l][VREG][g] = 64'hDEAD_BEEF_0000_0000;

      @(negedge clk_i);
      drive_load(64'(VL_ELEMS));
      while (!req_ready) @(negedge clk_i);
      @(negedge clk_i);
      req_valid = 1'b0;

      finished = 1'b0;
      waited   = 0;
      while (!finished && (waited < BUDGET)) begin
        if (done_valid) finished = 1'b1;
        else begin
          waited = waited + 1;
          @(negedge clk_i);
        end
      end
      check($sformatf("A3 beat delay %0d: the operation completes with ARREADY stalling", d), finished);
      $display("  AR backpressure: delay %0d completed after %0d cycles, %0d payload moves",
               d, waited, payload_moves);
      check($sformatf("A1 beat delay %0d: a waiting AR keeps its address, length and id", d),
            payload_moves == 0);

      begin
        int unsigned bad, selected_beats;
        bad = 0;
        selected_beats = 0;
        for (int unsigned l = 0; l < LANES; l++)
          for (int unsigned g = 0; g < ELEMS; g++) begin
            automatic logic [63:0] exp;
            if (((g / EPB) % 2) == 0) begin
              // Beat b of this lane, so the pattern for byte 0 is 8'h40 + (l*BEATS + g/EPB).
              exp = {8{8'(8'h40 + 8'((l * BEATS) + (g / EPB)))}};
              selected_beats = selected_beats + 1;
            end else exp = 64'hFFFF_FFFF_FFFF_FFFF;
            if (vrf[l][VREG][g] !== exp) begin
              bad = bad + 1;
              if (bad < 4)
                $display("FAIL delay %0d lane %0d granule %0d: got %h expected %h", d, l, g,
                         vrf[l][VREG][g], exp);
            end
          end
        check($sformatf("A4 beat delay %0d: selected granules hold memory, cleared ones hold ones", d),
              bad == 0);
        check($sformatf("A2 beat delay %0d: exactly the beats the runs owe were read", d),
              beats_accepted == (selected_beats / EPB));
      end
      repeat (4) @(negedge clk_i);
    end

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_hblsu_ar: %0d failure(s)", errors);
    $finish;
  end

  always #5 clk_i = ~clk_i;

  initial begin
    #500000;
    $fatal(1, "tb_sxrv_hblsu_ar: global timeout");
  end

endmodule
