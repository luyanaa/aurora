// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The DMA's bus port: `sxrv_dma` plus the legalizer and the AXI4 master.
//
// Why a second module and not more ports on the first. `sxrv_dma` is an address *generator* whose
// channel is a beat channel - one request in, one data beat back - because that is the contract a
// testbench can hold it to and the contract an internal SRAM will meet. A bus is not that contract:
// it carries bursts, it refuses a burst that crosses a 4 KiB page, its write responses arrive after
// the write and it can answer with an error. Those are properties of the *port*, not of the
// generator, and they are what this module is. The split is `deps/iDMA`'s: a frontend that reads
// descriptors, a midend that turns one n-dimensional request into 1D bursts, and a backend whose
// `idma_legalizer_page_splitter` produces what the bus will accept.
//
// What the port buys, measured. A beat channel moves one 32-byte beat per transaction, and an AXI
// transaction costs an address handshake even when the data is one cycle wide, so the array's
// operand feed would spend its time on `arvalid`. This module forms runs of consecutive beat
// addresses and issues them as one INCR burst, so a 128-byte panel row is one AR instead of four.
// The run length is bounded by the inner unit's elastic buffer and not by a constant: the buffer is
// what authorises a demand, so the generator cannot ask for more beats than the buffer can hold,
// and `MAXB` should be set to that depth (four for the default). It is a real relationship - a
// longer burst needs a deeper buffer, which is why they are the same number.
//
// Three rules the port has to obey, and where each is decided:
//
//   * a burst does not cross a 4 KiB page. Decided when the burst is formed, by comparing the
//     page of each queued address with the page of the first, so a run is truncated rather than
//     split after it has been issued. (iDMA splits a page-crossing request into two; ours never
//     forms one.)
//   * a burst is issued only when its length is known. Both channels therefore wait one cycle
//     after the last request: a run is complete when the queue is full or when the source has
//     stopped asking, and the second test is the one that costs a cycle at the end of every run.
//     The write side has no queue to look at - it has the same buffer, filled by beats that may
//     still arrive - so it uses the same rule on the beats it holds.
//   * the addresses are aligned to the beat. An INCR burst's first transfer must be aligned to
//     `arsize`, and a copy that started inside a beat would have to be realigned in a buffer. The
//     descriptor check in `sxrv_dma` enforces it because this module instantiates that unit with
//     `ALIGNW = BYTES`: the two agree by construction, not by convention.
//
// What it deliberately does not do, each with the reason it is a separate module:
//
//   * realignment. A descriptor whose address is inside a beat is rejected, not rotated. iDMA does
//     rotate, in `idma_otf_transpose`'s tile buffer, and the cost there is the buffer: a fill and a
//     drain that overlap need two banks, or one beat every two cycles. That is the next module if
//     a producer ever needs an unaligned panel; today the panel's row start is software's choice.
//   * more than one burst in flight per direction. The read side issues its next AR the cycle after
//     the previous `rlast`, so its latency is covered by the write side's work rather than by a
//     second AR; the write side counts unacknowledged bursts (`wb_cnt`) so a `bvalid` never has to
//     wait for its own address channel, but only one AW's worth of data is buffered. Deeper
//     pipelining is a second bank and a second queue, and it buys nothing until the inner buffer is
//     deeper than `MAXB`.
//   * PMP/PMA, cache attributes, QoS, ID interleaving. Those belong to the fabric the unit hangs
//     off, and this port presents the same signal set the project's existing master does
//     (`sxrv_backend`): no `arcache`/`arprot`/`arlock`/`arregion`, because no consumer of this
//     design has ever driven one.
//
// Completion. The inner unit's `mem_idle_i` is this module's word for "every beat I gave you is
// acknowledged", and its `mem_err_i` is "one of them was refused". Both are what turn the copy's
// end into a `done` or a `fault`, which is the same trap point as a descriptor that could not be
// honoured - so `dma.wait(tag)` is the only place a program has to look.

`ifndef SXRV_DMA_AXI_SV
`define SXRV_DMA_AXI_SV

module sxrv_dma_axi #(
    // Bytes per beat: the AXI data width, the inner unit's beat, and its alignment requirement.
    parameter int unsigned BYTES  = 32,
    parameter int unsigned NTAGS  = sxrv_pkg::DMA_TAGS,
    // The inner unit's elastic buffer. It is also the burst length, for the reason in the header.
    parameter int unsigned FIFO   = 4,
    parameter int unsigned ADDR_W = 64,
    parameter int unsigned AXI_ID_W = 4,
    // Burst cap. Equal to FIFO by default, and an assertion below refuses more than the AXI4 limit.
    parameter int unsigned MAXB   = FIFO,
    // Read bursts the bus may hold at once: the depth of the latency cover, and the one number in
    // this file that is a *bandwidth* decision rather than a correctness one. One outstanding burst
    // costs `latency + burst` cycles per `burst` beats, so the ceiling on a copy is
    // `burst/(latency + burst)` of the bus - 6.8% at 110 cycles and 8 beats. A second AR in flight
    // roughly doubles that and a fourth doubles it again, which is why this is a parameter and the
    // sweep in reports/16 section 16.17 is a loop over it. It is a power of two, because the
    // outstanding-length queue is addressed by a mask.
    parameter int unsigned OUTST  = 1,
    // Optional operand-panel destination window. With PANEL_DST = 1, write beats whose
    // destination falls in [PANEL_BASE, PANEL_BASE+PANEL_SPAN) leave through the panel tap below
    // instead of the AXI write queue; the read channel still fetches descriptor and source data.
    parameter bit          PANEL_DST  = 1'b0,
    parameter logic [63:0] PANEL_BASE = 64'h0000_0000_4000_0000,
    parameter logic [63:0] PANEL_SPAN = 64'h0000_0000_0000_2000,
    parameter int unsigned PANEL_WORDS = 8,
    parameter int unsigned PANEL_MAX_STEPS = 8
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    input  logic                    flush_i,
    // ------------------------------------------------------------------ dispatch
    // `disp_req_t.rs1` is the descriptor address.
    input  logic                    start_valid_i,
    output logic                    start_ready_o,
    input  logic [ADDR_W-1:0]       desc_addr_i,
    output logic                    busy_o,
    // ------------------------------------------------------------------ completion
    output logic [NTAGS-1:0]        dma_done_o,
    output logic [NTAGS-1:0]        dma_fault_o,
    output logic [NTAGS-1:0]        dma_kind_o,
    input  logic [NTAGS-1:0]        dma_ack_i,
    // ------------------------------------------------------------------ AXI4 master, read address
    output logic [AXI_ID_W-1:0]     axi_arid_o,
    output logic [ADDR_W-1:0]       axi_araddr_o,
    output logic [7:0]              axi_arlen_o,
    output logic [2:0]              axi_arsize_o,
    output logic [1:0]              axi_arburst_o,
    output logic                    axi_arvalid_o,
    input  logic                    axi_arready_i,
    // ------------------------------------------------------------------ read data
    input  logic [AXI_ID_W-1:0]     axi_rid_i,
    input  logic [BYTES*8-1:0]      axi_rdata_i,
    input  logic [1:0]              axi_rresp_i,
    input  logic                    axi_rlast_i,
    input  logic                    axi_rvalid_i,
    output logic                    axi_rready_o,
    // ------------------------------------------------------------------ write address
    output logic [AXI_ID_W-1:0]     axi_awid_o,
    output logic [ADDR_W-1:0]       axi_awaddr_o,
    output logic [7:0]              axi_awlen_o,
    output logic [2:0]              axi_awsize_o,
    output logic [1:0]              axi_awburst_o,
    output logic                    axi_awvalid_o,
    input  logic                    axi_awready_i,
    // ------------------------------------------------------------------ write data
    output logic [BYTES*8-1:0]      axi_wdata_o,
    output logic [BYTES-1:0]        axi_wstrb_o,
    output logic                    axi_wlast_o,
    output logic                    axi_wvalid_o,
    input  logic                    axi_wready_i,
    // ------------------------------------------------------------------ write response
    input  logic [AXI_ID_W-1:0]     axi_bid_i,
    input  logic [1:0]              axi_bresp_i,
    input  logic                    axi_bvalid_i,
    output logic                    axi_bready_o,
    // ------------------------------------------------------------------ operand-panel tap
    // A write beat inside the panel window is offered here instead of entering the AXI write
    // queue. The sink must hold `dst_panel_idle_i` low until any panel row it assembled has been
    // committed; a fault pulse tells it to drop an incomplete fill without publishing.
    output logic                    dst_panel_valid_o,
    input  logic                    dst_panel_ready_i,
    output logic [ADDR_W-1:0]       dst_panel_addr_o,
    output logic [BYTES*8-1:0]      dst_panel_data_o,
    output logic [BYTES-1:0]        dst_panel_strb_o,
    output logic                    dst_panel_last_o,
    output logic                    dst_panel_err_o,
    output logic                    dst_panel_fault_o,
    output logic                    dst_panel_eol_o,
    input  logic                    dst_panel_idle_i,
    // Write-side idle and early auxiliary completion: a stream pair fill is done from the DMA
    // port's point of view once all write beats have entered the feed, even while the feed's
    // unpack emitter is still turning them into operand steps.
    input  logic                    dst_panel_write_idle_i,
    // ------------------------------------------------------------------ observation
    output logic [31:0]             perf_bytes_o,
    output logic [31:0]             perf_ops_o,
    // Address-channel handshakes: what the port cost, which is the number the packing is measured
    // by. A copy of N beats should cost ceil(N / MAXB) of these, not N.
    output logic [31:0]             perf_tx_o,
    // ---------------------------------------------------------------- matrix-stream auxiliary port
    // Direct descriptor fetch and descriptor execution for the stream frontend. These never set
    // the software DMA tag bitmap; their completions are the dedicated pulses below.
    input  logic                    aux_valid_i,
    input  logic                    aux_exec_i,
    input  logic [ADDR_W-1:0]       aux_addr_i,
    input  logic [255:0]            aux_desc_i,
    output logic                    aux_ready_o,
    output logic                    aux_done_o,
    output logic                    aux_fault_o,
    output logic [255:0]            aux_desc_o,
    output logic                    aux_fault_row_o
);

  import sxrv_pkg::*;

  localparam int unsigned CNTW = $clog2(MAXB + 1);
  localparam int unsigned OUW  = (OUTST < 2) ? 1 : $clog2(OUTST + 1);
  localparam int unsigned OIW  = (OUTST < 2) ? 1 : $clog2(OUTST);
  // The ring's index wrap. Written as a mask rather than left to truncation, because truncation
  // keeps the low bits and what is wanted is a wrap: at OUTST = 1 every index must be 0, and
  // `ohead + 1` truncated to one bit is 1, which is outside the array.
  localparam int unsigned OMSK = OUTST - 1;
  localparam int unsigned RQW  = (MAXB > 1) ? $clog2(MAXB) : 1;
  localparam int unsigned SH   = (BYTES < 2) ? 0 : $clog2(BYTES);
  localparam int unsigned IDW  = AXI_ID_W;

  // ------------------------------------------------------------------ the inner unit
  // Its beat channels are internal to this module: nothing outside sees a beat, which is the point
  // of the split.
  logic                    d_rd_valid, d_rd_ready;
  logic                    d_rd_valid2, d_rd_ready2;
  logic                    d_rd_eol, d_rd_eol2;
  logic [ADDR_W-1:0]       d_rd_addr, d_rd_addr2;
  logic                    d_rd_dvalid;
  logic [BYTES*8-1:0]      d_rd_data;
  logic                    d_wr_valid, d_wr_ready;
  logic [ADDR_W-1:0]       d_wr_addr;
  logic [BYTES*8-1:0]      d_wr_data;
  logic [BYTES-1:0]        d_wr_strb;
  logic                    d_mem_idle, d_mem_err;
  logic                    d_wr_last, d_wr_eol, d_fault_pulse;
  logic                    d_panel_dst;
  logic                    d_fault_row;
  logic                    d_aux_exec_busy;
  logic                    d_start_ready;

  sxrv_dma #(
      .BYTES  (BYTES),
      .NTAGS  (NTAGS),
      .FIFO   (FIFO),
      .ADDR_W (ADDR_W),
      // The two agree by construction: the generator refuses a descriptor this port could not put
      // on the wire, and it refuses it before the first beat.
      .ALIGNW (BYTES),
      .PANEL_DST(PANEL_DST),
      .PANEL_BASE(PANEL_BASE),
      .PANEL_SPAN(PANEL_SPAN),
      .PANEL_WORDS(PANEL_WORDS),
      .PANEL_MAX_STEPS(PANEL_MAX_STEPS)
  ) u_dma (
      .clk_i          (clk_i),
      .rst_ni         (rst_ni),
      .flush_i        (flush_i),
      .start_valid_i  (start_valid_i && !aux_valid_i),
      .start_ready_o  (d_start_ready),
      .desc_addr_i    (desc_addr_i),
      .busy_o         (busy_o),
      .rd_valid_o     (d_rd_valid),
      .rd_ready_i     (d_rd_ready),
      .rd_addr_o      (d_rd_addr),
      .rd_valid2_o    (d_rd_valid2),
      .rd_ready2_i    (d_rd_ready2),
      .rd_addr2_o     (d_rd_addr2),
      .rd_eol_o       (d_rd_eol),
      .rd_eol2_o      (d_rd_eol2),
      .rd_data_valid_i(d_rd_dvalid),
      .rd_data_i      (d_rd_data),
      .wr_valid_o     (d_wr_valid),
      .wr_ready_i     (d_wr_ready),
      .wr_addr_o      (d_wr_addr),
      .wr_data_o      (d_wr_data),
      .wr_strb_o      (d_wr_strb),
      .mem_idle_i     (d_mem_idle),
      .mem_err_i      (d_mem_err),
      .dma_done_o     (dma_done_o),
      .dma_fault_o    (dma_fault_o),
      .dma_kind_o     (dma_kind_o),
      .dma_ack_i      (dma_ack_i),
      .perf_bytes_o   (perf_bytes_o),
      .perf_ops_o     (perf_ops_o),
      .wr_last_o      (d_wr_last),
      .wr_eol_o       (d_wr_eol),
      .fault_row_o    (d_fault_row),
      .aux_exec_busy_o(d_aux_exec_busy),
      .fault_pulse_o  (d_fault_pulse),
      .dst_panel_o    (d_panel_dst),
      .aux_valid_i    (aux_valid_i),
      .aux_exec_i     (aux_exec_i),
      .aux_addr_i     (aux_addr_i),
      .aux_desc_i     (aux_desc_i),
      .aux_ready_o    (aux_ready_o),
      .aux_done_o     (aux_done_o),
      .aux_fault_o    (aux_fault_o),
      .aux_desc_o     (aux_desc_o)
  );

  // The auxiliary stream frontend has priority on the descriptor/execution launch port; a normal
  // dma.2d launch is held until the engine is free again (the engine itself is serial anyway).
  assign start_ready_o = d_start_ready && !aux_valid_i;

  // ------------------------------------------------------------------ read side: the queue
  // Requests are addresses, not data, so the queue is a queue of addresses and the data path through
  // it is combinational: an accepted request is a beat the inner buffer has already made room for,
  // and the response goes straight back to it. That is why nothing here can overflow.
  logic [MAXB-1:0][ADDR_W-1:0] rq_addr_q;
  logic [MAXB-1:0]             rq_eol_q;
  logic [CNTW-1:0]             rq_cnt_q;
  logic [CNTW-1:0]             r_left_q;    // beats still owed by the *head* burst
  // The outstanding bursts' lengths, in the order the bus will return them. Reads carry one ID, and
  // one ID means the bus must answer in issue order, so a ring of lengths is the whole state a
  // deeper pipeline needs: the data path is unaffected, and `r_left_q` is the head of this ring.
  logic [OUTST-1:0][CNTW-1:0]  olen_q;
  logic [OUW-1:0]              ocnt_q;      // bursts issued and not yet answered
  logic [OIW-1:0]              ohead_q;     // the ring's head, i.e. the burst being read
  logic [OIW-1:0]              o_tail;      // where the next burst's length goes: head + outstanding
  logic [OIW-1:0]              o_next;      // the head after a pop
  assign o_tail = OIW'(OUW'(ohead_q) + OUW'(ocnt_q)) & OIW'(OMSK);
  assign o_next = OIW'(OUW'(ohead_q) + OUW'(1))      & OIW'(OMSK);
  // The length of the burst *behind* the head, or zero when there is none. Selected by the count
  // rather than written as `ocnt > 1 ? olen[o_next] : 0` so that the OUTST = 1 elaboration has no
  // comparison against a constant it cannot satisfy - `lint` refuses that shape, and it is right to:
  // the ring has one entry, so the second entry must come from a parameter-bounded loop.
  logic [CNTW-1:0] o_nlen;
  // The entry *behind the head*, which exists once two bursts are outstanding, and zero otherwise.
  // Built with a generate so that the OUTST = 1 elaboration contains no comparison against a range
  // it cannot reach - `lint` refuses that shape, and it is right to.
  if (OUTST > 1) begin : gen_nlen
    always_comb
      o_nlen = (OUW'(ocnt_q) > OUW'(1)) ? olen_q[(ohead_q + OIW'(1)) & OIW'(OMSK)] : '0;
  end else begin : gen_nlen_one
    assign o_nlen = '0;
  end

  logic                        r_acc, r_acc2; // this cycle accepts one or two requests
  assign r_acc      = d_rd_valid && d_rd_ready;
  assign r_acc2     = r_acc && d_rd_valid2 && d_rd_ready2;
  assign d_rd_ready = (rq_cnt_q < CNTW'(MAXB));
  if (MAXB >= 2) begin : gen_rd2_room
    assign d_rd_ready2 = (rq_cnt_q <= CNTW'(MAXB - 2));
  end else begin : gen_no_rd2_room
    assign d_rd_ready2 = 1'b0;
  end
  // The queue as it will look after this cycle's accepted requests, including requests accepted
  // now. The AR arbiter decides on this combined view, so a row whose EOL arrives on the second
  // beat can launch its burst in the same cycle instead of spending a cycle waiting for the
  // queue to register it.
  logic [MAXB-1:0][ADDR_W-1:0] rq_eff_addr, rq_next_addr;
  logic [MAXB-1:0]             rq_eff_eol,  rq_next_eol;
  logic [CNTW-1:0]             rq_eff_cnt,  rq_next_cnt;
  always_comb begin
    rq_eff_addr = rq_addr_q;
    rq_eff_eol  = rq_eol_q;
    for (int unsigned i = 0; i < MAXB; i++) begin
      if (r_acc && (int'(i) == int'(rq_cnt_q))) begin
        rq_eff_addr[i] = d_rd_addr;
        rq_eff_eol[i]  = d_rd_eol;
      end
      if (r_acc2 && (int'(i) == (int'(rq_cnt_q) + 1))) begin
        rq_eff_addr[i] = d_rd_addr2;
        rq_eff_eol[i]  = d_rd_eol2;
      end
    end
    rq_eff_cnt = rq_cnt_q + CNTW'(r_acc) + CNTW'(r_acc2);
  end

  // The run: the largest prefix of the queue that is consecutive beats inside one 4 KiB page.
  // Computed rather than assumed, because the generator's next request may belong to the next row
  // and there is no way for this side to know that in advance.
  function automatic logic [CNTW-1:0] run_f(input logic [MAXB-1:0][ADDR_W-1:0] a,
                                            input logic [CNTW-1:0]             n);
    logic [CNTW-1:0] r;
    logic            stop;
    r    = CNTW'(1);
    stop = 1'b0;
    for (int unsigned i = 1; i < MAXB; i++) begin
      if (!stop && (CNTW'(i) < n) && (a[i] == (a[0] + ADDR_W'(i * BYTES))) &&
          (a[i][ADDR_W-1:12] == a[0][ADDR_W-1:12]))
        r = CNTW'(i + 1);
      else
        stop = 1'b1;
    end
    return r;
  endfunction

  logic [CNTW-1:0] r_run, r_run_lim;
  logic            r_eol_closed;
  assign r_run = run_f(rq_eff_addr, rq_eff_cnt);
  always_comb begin
    r_run_lim    = r_run;
    r_eol_closed = 1'b0;
    for (int unsigned i = 0; i < MAXB; i++) begin
      if (!r_eol_closed && (CNTW'(i) < r_run) && rq_eff_eol[i]) begin
        r_run_lim    = CNTW'(i + 1);
        r_eol_closed = 1'b1;
      end
    end
  end

  // A run is finished when nothing more can join it: the queue is full, or the generator has stopped
  // asking. The second term is a cycle of latency at the end of every run and is the price of
  // knowing a length before naming it in `arlen`.
  logic             ar_settled, ar_go, ar_fire;
  // The hold flag is a register, not a function of `arvalid`: an arbiter that let `araddr` change
  // under a stalled handshake is the defect `reports/15` records against an earlier one, and a
  // combinational `arvalid` feedback would be that defect in a different place.
  logic             ar_hold_q;
  logic [ADDR_W-1:0] ar_addr_q;
  logic [CNTW-1:0]   ar_len_q;
  logic [CNTW-1:0]   ar_take;

  // A run is also closed as soon as the queue already contains a non-contiguous address after
  // it (the next row's first beat): waiting for the generator to stop or for MAXB entries would
  // hold the current row's AR behind the next row's request stream.
  assign ar_settled = (rq_eff_cnt == CNTW'(MAXB)) || (!r_acc && !r_acc2) || r_eol_closed ||
                      ((rq_eff_cnt != '0) && (r_run_lim < rq_eff_cnt));
  // Room for one more outstanding burst. A burst that completes this cycle frees its slot *and* its
  // length is read this cycle, so the test is netted against the pop rather than left one cycle
  // pessimistic - at OUTST = 1 that is the difference between a back-to-back and a two-cycle gap
  // between bursts, which is most of what the sweep measures.
  logic ar_room;
  assign ar_room    = (ocnt_q < OUW'(OUTST)) || (r_pop && (ocnt_q != '0));
  assign ar_go      = ar_room && !ar_hold_q && (rq_eff_cnt != '0) && ar_settled;
  assign ar_take    = ar_hold_q ? ar_len_q : r_run_lim;

  assign axi_arvalid_o = ar_go || ar_hold_q;
  assign axi_araddr_o  = ar_hold_q ? ar_addr_q : rq_eff_addr[0];
  assign axi_arlen_o   = 8'(ar_take - CNTW'(1));
  assign axi_arsize_o  = 3'(SH);
  assign axi_arburst_o = 2'b01;    // INCR: address increments, which is what a run of beats is
  assign axi_arid_o    = '0;

  assign ar_fire = axi_arvalid_o && axi_arready_i;

  // Queue next state: the effective queue minus an accepted AR run. Both a run built from queued
  // entries and one built directly from this cycle's accepted requests fall out of the same shift,
  // and a held AR consumes its frozen prefix while new requests still append at the tail.
  always_comb begin
    rq_next_addr = rq_eff_addr;
    rq_next_eol  = rq_eff_eol;
    rq_next_cnt  = rq_eff_cnt;
    if (ar_fire) begin
      for (int unsigned i = 0; i < MAXB; i++) begin
        if ((int'(i) + int'(ar_take)) < int'(rq_eff_cnt)) begin
          rq_next_addr[i] = rq_eff_addr[i + int'(ar_take)];
          rq_next_eol[i]  = rq_eff_eol[i + int'(ar_take)];
        end else begin
          rq_next_addr[i] = '0;
          rq_next_eol[i]  = 1'b0;
        end
      end
      rq_next_cnt = rq_eff_cnt - ar_take;
    end
  end

  // Read data. The inner unit pushes what it is given, so this side never has to hold a beat: the
  // beats of a burst are exactly the requests it made, in the order it made them.
  logic r_got, r_pop;
  assign axi_rready_o = (r_left_q != '0);
  assign r_got        = axi_rvalid_i && axi_rready_o;
  // The last beat of the head burst: the ring advances and `r_left_q` becomes the next burst's
  // length, which is what lets an answer arrive the cycle after the previous burst's `rlast`.
  assign r_pop        = r_got && (r_left_q == CNTW'(1));
  assign d_rd_dvalid  = r_got;
  assign d_rd_data    = axi_rdata_i;

  // ------------------------------------------------------------------ write side: the buffer
  // The beats have to be *held* here, unlike the read side, because `awlen` is part of the address
  // channel and an AXI burst's length cannot be corrected once its first data beat is out.
  logic [MAXB-1:0][ADDR_W-1:0]  wq_addr_q;
  logic [MAXB-1:0][BYTES*8-1:0] wq_data_q;
  logic [MAXB-1:0][BYTES-1:0]   wq_strb_q;
  logic [CNTW-1:0]              wq_cnt_q;
  logic                         aw_busy_q;  // a burst's data is being drained
  logic [CNTW-1:0]              w_left_q;   // beats still to present
  logic [CNTW-1:0]              wb_cnt_q;   // bursts accepted by the bus, not yet answered
  logic                         w_acc;

  // Destination window decode. The DUT's internal write beat is either a normal AXI write or a
  // panel row beat; the two never interleave because a descriptor chooses one destination space.
  localparam logic [ADDR_W-1:0] P_BASE = PANEL_BASE[ADDR_W-1:0];
  localparam logic [ADDR_W-1:0] P_SPAN = PANEL_SPAN[ADDR_W-1:0];
  logic        wr_panel_sel;
  assign wr_panel_sel = PANEL_DST &&
                        (d_wr_addr >= P_BASE) &&
                        (d_wr_addr < (P_BASE + P_SPAN));

  assign dst_panel_valid_o = d_wr_valid && wr_panel_sel;
  assign dst_panel_addr_o  = d_wr_addr;
  assign dst_panel_data_o  = d_wr_data;
  assign dst_panel_strb_o  = d_wr_strb;
  assign dst_panel_last_o  = d_wr_last;
  // Error and fault sideband are scoped to a transfer whose descriptor selected the panel
  // destination. An ordinary memory copy's AXI error is consumed by sxrv_dma's own sticky error
  // and must not leave the panel feed waiting for a beat that will never come.
  assign dst_panel_err_o   = PANEL_DST && d_panel_dst && d_mem_err;
  assign dst_panel_fault_o = PANEL_DST && d_panel_dst && d_fault_pulse;
  assign dst_panel_eol_o   = PANEL_DST && d_panel_dst && d_wr_eol;

  assign d_wr_ready = wr_panel_sel ? dst_panel_ready_i : (wq_cnt_q < CNTW'(MAXB));
  assign w_acc      = d_wr_valid && d_wr_ready && !wr_panel_sel;

  logic [CNTW-1:0] w_run;
  logic            aw_settled, aw_go, aw_fire;
  logic            aw_hold_q;
  logic [ADDR_W-1:0] aw_addr_q;
  logic [CNTW-1:0]   aw_len_q;
  logic [CNTW-1:0]   aw_take;

  assign w_run = run_f(wq_addr_q, wq_cnt_q);

  assign aw_settled   = (wq_cnt_q == CNTW'(MAXB)) || !w_acc;
  assign aw_go        = !aw_busy_q && !aw_hold_q && (wq_cnt_q != '0) && aw_settled;
  assign aw_take      = aw_hold_q ? aw_len_q : w_run;

  assign axi_awvalid_o = aw_go || aw_hold_q;
  assign axi_awaddr_o  = aw_hold_q ? aw_addr_q : wq_addr_q[0];
  assign axi_awlen_o   = 8'(aw_take - CNTW'(1));
  assign axi_awsize_o  = 3'(SH);
  assign axi_awburst_o = 2'b01;
  assign axi_awid_o    = '0;

  assign aw_fire = axi_awvalid_o && axi_awready_i;

  assign axi_wvalid_o = aw_busy_q && (w_left_q != '0);
  assign axi_wdata_o  = wq_data_q[0];
  assign axi_wstrb_o  = wq_strb_q[0];
  assign axi_wlast_o  = aw_busy_q && (w_left_q == CNTW'(1));

  logic w_sent;
  assign w_sent = axi_wvalid_o && axi_wready_i;

  logic b_got;
  assign axi_bready_o = 1'b1;
  assign b_got        = axi_bvalid_i && axi_bready_o;

  // ------------------------------------------------------------------ the interlock
  // "Nothing of mine is still in the memory": no request queued or unanswered on the read side, no
  // beat buffered or undrained on the write side, no burst the bus has not answered. The read side
  // counts a final beat being taken on this edge as already drained, so a panel last beat can
  // finish its transfer on the same cycle it lands instead of spending a cycle seeing `r_left` fall.
  logic r_drain_now;
  assign r_drain_now = (rq_cnt_q == '0) && !ar_hold_q && !ar_fire &&
                       ((ocnt_q == '0) || (r_pop && (ocnt_q == OUW'(1)))) &&
                       ((r_left_q == '0) || (r_got && (r_left_q == CNTW'(1))));
  assign d_mem_idle = r_drain_now &&
                      (wq_cnt_q == '0) && !aw_busy_q && !aw_hold_q && (wb_cnt_q == '0) &&
                      (!PANEL_DST || !d_panel_dst ||
                       (d_aux_exec_busy ? dst_panel_write_idle_i : dst_panel_idle_i));
  assign aux_fault_row_o = d_fault_row;
  // Errors are pulses. The unit latches one into its own transfer and reports it at the end, so a
  // port that met an error does not have to keep a per-transfer flag of its own.
  assign d_mem_err  = (axi_rvalid_i && axi_rready_o && (axi_rresp_i != 2'b00)) ||
                      (b_got && (axi_bresp_i != 2'b00));

  // ------------------------------------------------------------------ state
  logic [31:0] tx_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rq_addr_q  <= '0;
      rq_eol_q   <= '0;
      rq_cnt_q   <= '0;
      olen_q     <= '0;
      ocnt_q     <= '0;
      ohead_q    <= '0;
      r_left_q   <= '0;
      ar_addr_q  <= '0;
      ar_len_q   <= '0;
      ar_hold_q  <= 1'b0;
      aw_hold_q  <= 1'b0;
      wq_addr_q  <= '0;
      wq_data_q  <= '0;
      wq_strb_q  <= '0;
      wq_cnt_q   <= '0;
      aw_busy_q  <= 1'b0;
      w_left_q   <= '0;
      wb_cnt_q   <= '0;
      aw_addr_q  <= '0;
      aw_len_q   <= '0;
      tx_q       <= '0;
    end else begin
      // Both queues move in the same cycle they are filled, so every update is written as a net:
      // a beat accepted on a cycle that also shifts the queue belongs at the new tail, and the
      // occupation is one add of two deltas. Writing them as two statements in one block is the
      // defect `reports/15` records twice and this file's own bench found a third time - the
      // second assignment simply wins, and a beat disappears while the counter disagrees.

      // ---- read
      if (ar_fire) begin
        ar_hold_q <= 1'b0;
        // The burst joins the ring at the tail. Its length is *not* loaded into `r_left_q` here
        // unless nothing is outstanding: a later burst's beats are owed when the one in front of it
        // pops.
        olen_q[o_tail] <= ar_take;
      end
      // The read queue moves once from the effective view that already appended this cycle's
      // accepted requests; an AR run can consume old entries, the incoming ones, or both.
      rq_addr_q <= rq_next_addr;
      rq_eol_q  <= rq_next_eol;
      rq_cnt_q  <= rq_next_cnt;
      // The head's remaining count. Three cases, and the bypass is the one that matters: a pop on
      // the same cycle as a push must load the burst that is being pushed, because a register read
      // of `olen_q` cannot see a write from the same cycle. Without it the ring advances to a length
      // of zero, the next burst's beats are never counted down, and the copy hangs - which is
      // exactly what the first version of this did at OUTST = 2.
      if (r_got) begin
        if (r_pop) begin
          if (ar_fire && (o_tail == o_next))
            r_left_q <= ar_take;      // the burst issued this cycle is next in line
          else
            r_left_q <= o_nlen;       // the next burst's length, or zero if the ring is empty
        end else begin
          r_left_q <= r_left_q - CNTW'(1);
        end
      end else if (ar_fire && (ocnt_q == '0)) begin
        r_left_q <= ar_take;
      end
      if (r_pop) ohead_q <= o_next;
      if (r_pop && !ar_fire)      ocnt_q <= ocnt_q - OUW'(1);
      else if (ar_fire && !r_pop) ocnt_q <= ocnt_q + OUW'(1);
      if (ar_go && !axi_arready_i) begin
        ar_hold_q <= 1'b1;
        // The payload is frozen where it was: `arvalid` stays high and `araddr`/`arlen` stop
        // depending on a queue that the next accepted request would move. A master that let its
        // address change under a stalled handshake is the defect `reports/15` records against an
        // earlier arbiter, so it is written out here instead of emergent.
        ar_addr_q <= rq_eff_addr[0];
        ar_len_q  <= r_run_lim;
      end

      // ---- write
      if (aw_go && !axi_awready_i) begin
        aw_hold_q <= 1'b1;
        aw_addr_q <= wq_addr_q[0];
        aw_len_q  <= w_run;
      end
      if (aw_fire) begin
        aw_hold_q <= 1'b0;
        aw_busy_q <= 1'b1;
        w_left_q  <= aw_take;
      end
      // One transaction counter for both channels. The old pair of separate increments lost one
      // whenever a read and a write burst launched on the same cycle, which the earlier request
      // pipeline made rare and a same-cycle AR launch can now expose.
      if (ar_fire || aw_fire)
        tx_q <= tx_q + 32'(ar_fire) + 32'(aw_fire);
      // One beat leaves per cycle, in order, so the buffer is a shift and the tail is where the
      // next accepted beat belongs.
      if (w_sent) begin
        for (int unsigned i = 0; i < MAXB; i++) begin
          if ((i + 1) < MAXB) begin
            wq_addr_q[i] <= wq_addr_q[i + 1];
            wq_data_q[i] <= wq_data_q[i + 1];
            wq_strb_q[i] <= wq_strb_q[i + 1];
          end else begin
            wq_addr_q[i] <= '0;
            wq_data_q[i] <= '0;
            wq_strb_q[i] <= '0;
          end
        end
        w_left_q <= w_left_q - CNTW'(1);
        if (w_left_q == CNTW'(1)) aw_busy_q <= 1'b0;
      end
      if (w_acc) begin
        wq_addr_q[wq_cnt_q - (w_sent ? CNTW'(1) : '0)] <= d_wr_addr;
        wq_data_q[wq_cnt_q - (w_sent ? CNTW'(1) : '0)] <= d_wr_data;
        wq_strb_q[wq_cnt_q - (w_sent ? CNTW'(1) : '0)] <= d_wr_strb;
      end
      if (w_sent)
        wq_cnt_q <= wq_cnt_q - CNTW'(1) + (w_acc ? CNTW'(1) : '0);
      else if (w_acc)
        wq_cnt_q <= wq_cnt_q + CNTW'(1);
      // The third place the same mistake can hide: an address accepted on the cycle its
      // predecessor's response arrives. Netted, because a burst that is both starting and being
      // answered is neither outstanding nor owed - and because a counter that drifts here does not
      // lose a beat, it loses the *end of the copy*: `mem_idle` never rises and the unit sits in its
      // drain forever, which is exactly how the bench found it.
      if (b_got && aw_fire)
        wb_cnt_q <= wb_cnt_q;
      else if (aw_fire)
        wb_cnt_q <= wb_cnt_q + CNTW'(1);
      else if (b_got && (wb_cnt_q != '0))
        wb_cnt_q <= wb_cnt_q - CNTW'(1);
    end
  end

  assign perf_tx_o = tx_q;

  // ------------------------------------------------------------------ checks
  // synopsys translate_off
  initial begin
    if ((BYTES < 2) || ((BYTES & (BYTES - 1)) != 0))
      $fatal(1, "sxrv_dma_axi: BYTES = %0d is not a power of two", BYTES);
    if ((MAXB < 1) || (MAXB > 256))
      $fatal(1, "sxrv_dma_axi: MAXB = %0d is outside 1..256, the AXI4 burst limit", MAXB);
    if (AXI_ID_W < 1)
      $fatal(1, "sxrv_dma_axi: AXI_ID_W must be at least one");
  end

  // The properties no bench can see from the outside, asserted where they are decided.
  always_ff @(posedge clk_i) begin
    if (rst_ni) begin
      if (r_got && (axi_rlast_i != (r_left_q == CNTW'(1))))
        $error("sxrv_dma_axi: rlast %0b with %0d beat(s) owed", axi_rlast_i, r_left_q);
      if (d_wr_valid && (wr_panel_sel != d_panel_dst))
        $error("sxrv_dma_axi: write beat destination domain %0b differs from descriptor %0b",
               wr_panel_sel, d_panel_dst);
      if (axi_arvalid_o && (axi_araddr_o[SH-1:0] != '0))
        $error("sxrv_dma_axi: unaligned AR address %h", axi_araddr_o);
      if (axi_awvalid_o && (axi_awaddr_o[SH-1:0] != '0))
        $error("sxrv_dma_axi: unaligned AW address %h", axi_awaddr_o);
      // A burst must not cross a 4 KiB page: its first and last beat have to be in the same one.
      if (axi_arvalid_o && (((64'(axi_araddr_o) & 64'hFFF) + 64'(axi_arlen_o) * 64'(BYTES)) >= 64'h1000))
        $error("sxrv_dma_axi: AR burst crosses a 4 KiB page at %h len %0d", axi_araddr_o, axi_arlen_o);
      if (axi_awvalid_o && (((64'(axi_awaddr_o) & 64'hFFF) + 64'(axi_awlen_o) * 64'(BYTES)) >= 64'h1000))
        $error("sxrv_dma_axi: AW burst crosses a 4 KiB page at %h len %0d", axi_awaddr_o, axi_awlen_o);
    end
  end
  // synopsys translate_on

endmodule

`endif // SXRV_DMA_AXI_SV
