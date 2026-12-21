// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The 2D DMA: a descriptor-driven copy engine for the matrix path.
//
// Why a unit of its own. The MXU's operands arrive as 128 B panels, and a row-major matrix does
// not contain them: A's panel for k-word s is `A[0..M-1][s]`, which is a stride-`K` gather. The
// project has measured what gathering costs (`reports/15`, the indexed path: narrow transactions,
// over-fetch, outstanding-credit exhaustion), and the conclusion there was that a stride belongs
// in an address *generator*, not in a load unit's response path. This module is that generator:
// software hands it a descriptor and it produces aligned beats, so the matrix unit never learns
// what a stride is.
//
// The descriptor is 32 bytes in memory, fetched by this unit through its own read channel:
//
//   byte  bits        field
//   0..7              src address
//   8..15             dst address
//   16..19            src stride   (bytes added per row)
//   20..23            dst stride
//   24..25            rows         (1..65535; 0 is a fault)
//   26..27            cols         (1..65535; 0 is a fault)
//   28                elem_fmt     0 = 1 B, 1 = 2 B, 2 = 4 B, 3 = 8 B, 4 = 16 B, 5 = 32 B
//   29                flags        reserved, must be 0
//   30                tag          the `dma.wait` tag this transfer completes
//   31                reserved     must be 0
//
// A transfer copies `rows` rows of `cols` elements, from `src + r*src_stride` to
// `dst + r*dst_stride`, in `BYTES`-byte beats with byte strobes for the last partial beat. That is
// the whole address model: two independent strides, which is what panel packing needs (a
// contiguous destination panel from a strided source), what a tile load needs (a strided tile from
// a contiguous row), and what `memcpy` needs (both strides equal to the row length).
//
// Descriptor layout provenance. The field set is `reports/16` section 16.8.4's `mx_dma_desc`
// (itself the review's), and the split between a descriptor and an instruction is `deps/iDMA`'s:
// that unit puts `{src, dst, length, options}` in a 64-byte request and adds an n-dimensional
// extension of `{reps, src_strides, dst_strides}` for 2D and 3D work. Ours is the 2D case with
// two strides and no options word, because `reps` beyond two dimensions and the cache/prot/QoS
// attributes belong to a bus this unit does not own yet.
//
// What this is *not*, and why each omission is a separate module rather than a flag:
//
//   * no transpose. iDMA's `idma_otf_transpose` is the reference for what it costs: a tile buffer
//     with two banks so that a fill and a drain overlap, one beat per cycle with both banks and
//     half that with one. A transposing copy is therefore a buffer-sized addition, not a mux, and
//     the panel-packing schedule that needs it (K-major A) can also be produced by descriptor
//     order for now - see reports/16 section 16.8.4.
// The two channels are asymmetric on purpose: the read side has an address handshake and a
// (possibly later) data return, because every memory this unit will talk to has read latency;
// the write side is a single beat-in-valid-and-ready, because a write is done when it is
// accepted. Modelling reads as combinational would have made the FIFO untestable and the unit
// unusable - the two-valid form is what an AXI read channel reduces to.
//
//   * no burst packing, no 4 KiB page splitting, no PMP/PMA. Those are the *legalizer* in iDMA
//     (`idma_legalizer_page_splitter`), and they belong to whichever bus master this unit ends up
//     behind: a beat channel now, an AXI4 burst engine when it has its own port (section 16.8.7
//     argues it should).
//   * no MX scale plane. The scale sidecar of section 16.8.5 is a second address generator with
//     one beat per 32 elements, so it is a second descriptor type and not a wider beat.
//
// Completion is a bitmap, not a completion queue, because that is what the instruction map
// already has: `dma.wait(tag)` exists in `sxrv_pkg` with a three-bit tag carved out of the rs1
// field, `sxrv_viq` gates the wait's issue on `dma_done_i[tag]`, and `sxrv_core` currently ties
// that input to zero - so today a `dma.wait` never passes. This unit exports the bitmap the core
// needs (`dma_done_o`), a matching fault bitmap (`dma_fault_o`, so that the *wait* is the trap
// point just as it is the synchronisation point), and a per-tag acknowledge (`dma_ack_i`) that the
// retiring wait is expected to pulse. Wiring those three into the sequencer is a separate change,
// because it also decides what a faulted transfer does to the instruction that waits on it.
//
// Completion is *acknowledgement*, not acceptance. A beat channel can call a write done the cycle
// it takes it; a bus cannot, because a write response arrives later and can be an error. So the
// descriptor ends in a drain that waits for `mem_idle_i`, and a response error anywhere in the
// transfer (`mem_err_i`) turns that completion into a fault instead of a `done`. The trap point
// stays `dma.wait` either way: a program never waits on a copy that went wrong and is not told.
//
// Kill rule. A kill is not a reason to stop a transfer that has started: writes already presented
// to a memory cannot be recalled, so abandoning the copy half way would leave a panel that is half
// old and half new - the same argument `sxrv_mx_block` makes for its store. The descriptor fetch is
// therefore *finished* rather than abandoned: it is one read, the beats are already in flight, and
// a fetch dropped mid-flight leaves a beat that the next descriptor would have to swallow. The
// fetch completes into the descriptor register and the transfer is dropped there, which is the
// first cycle in which dropping costs nothing - nothing has been written and no tag has been set.
// A kill after the body has started is recorded nowhere: the copy finishes and sets its tag, so a
// program that survives the trap can still wait for it.
//
// Tags are a completion bitmap, not a queue, which puts one rule on software: a tag must not be
// reused until its previous completion has been acknowledged, because a bit that is still set is
// indistinguishable from a bit that a new transfer set.

`ifndef SXRV_DMA_SV
`define SXRV_DMA_SV

module sxrv_dma #(
    // Bytes per data beat. 32 is a quarter of one accumulator panel; 64 is the die's AXI4 width
    // (reports/16 section 16.8.7). Power of two, and no larger than 64 so that a row's remainder
    // fits the strobe arithmetic below.
    parameter int unsigned BYTES  = 32,
    parameter int unsigned NTAGS  = sxrv_pkg::DMA_TAGS,
    // Beats of read-ahead. The depth is what decouples the two channels; two covers a memory's
    // read latency when the write side is the slower one, which is the usual case.
    parameter int unsigned FIFO   = 4,
    parameter int unsigned ADDR_W = 64,
    // Required alignment of the descriptor's two addresses, in bytes. One means "whatever the
    // element width allows", which is what a byte-addressable bench wants; a bus wants its beat
    // width, because an AXI burst's first beat must be aligned to the beat size and a copy that
    // started one byte into a beat would have to be realigned in a buffer rather than on the wire.
    // `sxrv_dma_axi` sets this to its own `BYTES`, so the requirement is a property of the port
    // rather than a rule the descriptor writer has to remember.
    parameter int unsigned ALIGNW = 1,
    // The descriptor is 32 bytes and is fetched in BYTES-wide beats.
    localparam int unsigned DBYTES = (BYTES > 32) ? 32 : BYTES
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    input  logic                    flush_i,
    // ------------------------------------------------------------------ dispatch
    // `disp_req_t.rs1` is the descriptor address: an operand, not a shape, so no field of the
    // instruction carries it.
    input  logic                    start_valid_i,
    output logic                    start_ready_o,
    input  logic [ADDR_W-1:0]       desc_addr_i,
    output logic                    busy_o,
    // ------------------------------------------------------------------ read channel
    output logic                    rd_valid_o,
    input  logic                    rd_ready_i,
    output logic [ADDR_W-1:0]       rd_addr_o,
    // The data return: `rd_data_i` belongs to an accepted read whenever this is high, and reads
    // return in the order they were accepted (which every bus this will sit behind guarantees,
    // and which is what lets one counter serve as the in-flight tally).
    input  logic                    rd_data_valid_i,
    input  logic [BYTES*8-1:0]      rd_data_i,
    // ------------------------------------------------------------------ write channel
    output logic                    wr_valid_o,
    input  logic                    wr_ready_i,
    output logic [ADDR_W-1:0]       wr_addr_o,
    output logic [BYTES*8-1:0]      wr_data_o,
    // Byte strobes: the last beat of a row is partial whenever the row length is not a multiple
    // of the beat, and a write that ignored that would corrupt the row after it.
    output logic [BYTES-1:0]        wr_strb_o,
    // ------------------------------------------------------------------ memory-side interlock
    // Every beat this transfer wrote has been acknowledged. A byte-channel memory has nothing to
    // acknowledge and ties this high; a bus cannot, because a write response arrives later than
    // the write it answers and can hold an error.
    input  logic                    mem_idle_i,
    // A response error somewhere in this transfer. It does not stop the copy - beats already
    // written cannot be recalled - but it makes the completion a fault.
    input  logic                    mem_err_i,
    // ------------------------------------------------------------------ completion
    output logic [NTAGS-1:0]        dma_done_o,
    output logic [NTAGS-1:0]        dma_fault_o,
    // What a fault was, for the instruction that waits on it. A descriptor that could not be
    // honoured is *not* a memory access: nothing was read and nothing was written, and reporting it
    // as an access fault would send software looking for a page that was never touched. One bit per
    // tag, meaningful only while `dma_fault_o` is set: 0 = the descriptor was refused, 1 = the
    // memory refused a beat of a transfer that had already started.
    output logic [NTAGS-1:0]        dma_kind_o,
    // One pulse per retiring `dma.wait(tag)`: the bit is a level and the wait is what consumes it.
    input  logic [NTAGS-1:0]        dma_ack_i,
    // ------------------------------------------------------------------ observation
    output logic [31:0]             perf_bytes_o,
    output logic [31:0]             perf_ops_o
);

  import sxrv_pkg::*;

  localparam int unsigned NDB = (DBYTES < 32) ? (32 / DBYTES) : 1;  // descriptor beats
  localparam int unsigned BW  = 17;                                 // beat counters, up to 64 Ki
  localparam int unsigned PTR = (FIFO > 1) ? $clog2(FIFO) : 1;      // FIFO index width
  localparam int unsigned CNT = PTR + 1;                            // FIFO occupancy
  localparam int unsigned SH  = (BYTES < 2) ? 0 : $clog2(BYTES);    // beat offset shift
  localparam int unsigned RBW = 6;                                  // remainder width

  typedef enum logic [1:0] {
    S_IDLE  = 2'd0,
    S_DESC  = 2'd1,   // fetch the 32-byte descriptor
    S_BODY  = 2'd2,   // the rows
    S_DRAIN = 2'd3    // every beat presented; wait for the memory to have taken them
  } state_e;

  state_e                       state_q;
  logic [255:0]                 desc_q;
  logic [1:0]                   dbeat_q;     // descriptor beat index
  logic [ADDR_W-1:0]            daddr_q;     // descriptor fetch address
  // The descriptor fetch issues one beat at a time: the address is accepted, the data returns
  // when the memory says so, and only then is the next address issued. Reads have latency, and a
  // fetch that assumed otherwise would assemble a descriptor out of zeros.
  logic                         dawait_q;

  // ---- the transfer being run
  logic [ADDR_W-1:0]            src_q, dst_q;
  logic [31:0]                  sstr_q, dstr_q;
  logic [15:0]                  rows_q;
  logic [2:0]                   tag_q;
  logic [BW-1:0]                beats_row_q; // beats per row
  logic [RBW-1:0]               rem_q;       // bytes in the last beat of a row (0 = full)
  logic [BW-1:0]                row_q, rbeat_q;
  logic [BW-1:0]                wrow_q, wbeat_q;

  // ---- the elastic buffer between the channels
  logic [FIFO-1:0][BYTES*8-1:0] fifo_data_q;
  logic [FIFO-1:0][BYTES-1:0]   fifo_strb_q;
  logic [CNT-1:0]               fifo_cnt_q;
  logic [CNT-1:0]               inflight_q;   // reads accepted and not yet returned
  logic [PTR-1:0]               rd_ptr_q, wr_ptr_q;

  logic [31:0]                  perf_b_q, perf_o_q;

  // ------------------------------------------------------------------ descriptor decode
  // The descriptor arrives in DBYTES-wide beats and is assembled low beat first, which is
  // little-endian byte order - the same order the field table in the header is written in.
  logic [255:0]                 desc_next;
  logic [DBYTES*8-1:0]          dbeat_data;

  assign dbeat_data = rd_data_i[DBYTES*8-1:0];

  always_comb begin
    desc_next = desc_q;
    for (int unsigned b = 0; b < NDB; b++)
      if (dbeat_q == 2'(b)) desc_next[b*DBYTES*8 +: DBYTES*8] = dbeat_data;
  end

  // Row length in bytes: `cols` elements of 2^elem bytes, up to 2 MiB.
  function automatic logic [16:0] row_bytes_f(input logic [255:0] d);
    return 17'(d[223:208]) << d[226:224];
  endfunction

  // Beats per row, rounded up.
  function automatic logic [BW-1:0] beats_f(input logic [16:0] rb);
    return BW'((rb + 17'(BYTES - 1)) >> SH);
  endfunction

  // Bytes in a row's last beat; zero means the row ends exactly on a beat boundary.
  function automatic logic [RBW-1:0] rem_f(input logic [16:0] rb);
    return RBW'(rb) & RBW'(BYTES - 1);
  endfunction

  // A descriptor that cannot be honoured is a fault before any traffic, so a bad one costs
  // nothing on the bus rather than a half-copied row:
  //   * no rows or no columns - a transfer of nothing is not a transfer;
  //   * a reserved field set - forward compatibility, not decoration: a future field that lands
  //     in `flags` must not be silently ignored by an old unit;
  //   * an element format past 32 bytes, or an address that is not element-aligned;
  //   * an address that is not aligned to `ALIGNW`, the port's alignment. It is stricter than the
  //     element's because a copy that starts inside a beat has to be realigned in a buffer rather
  //     than put on a wire, and a descriptor is rejected while that is still free;
  //   * whether the addresses are mapped is the bus's answer, not the generator's: this unit
  //     faults on what it can see, and a response error is the channel's business.
  function automatic logic desc_ok_f(input logic [255:0] d);
    logic [2:0]             e;
    logic [ADDR_W-1:0]      mask;
    logic [ADDR_W-1:0]      amask;
    e     = d[226:224];
    mask  = (ADDR_W'(1) << e) - ADDR_W'(1);
    amask = (ADDR_W'(1) << $clog2(ALIGNW)) - ADDR_W'(1);   // ALIGNW = 1 gives zero, i.e. no rule
    return (d[207:192] != 16'd0) && (d[223:208] != 16'd0) && (e <= 3'd5) &&
           (d[255:248] == '0) && (d[239:232] == '0) &&
           ((d[63:0] & 64'(mask)) == '0) && ((d[127:64] & 64'(mask)) == '0) &&
           ((d[63:0] & 64'(amask)) == '0) && ((d[127:64] & 64'(amask)) == '0);
  endfunction

  // ------------------------------------------------------------------ channel issue
  logic                       rd_issue, wr_pop, rd_return;
  logic [CNT:0]               occupancy;      // beats buffered plus beats still in flight
  // A parallel shift of the strobes, one entry per issued read, drained in the same order: the
  // write side has no other way to know which beat of which row it is draining.
  logic [FIFO-1:0][BYTES-1:0] spipe_q;
  logic [PTR-1:0]             sp_wr_q, sp_rd_q;
  logic [BW-1:0]              sh_beat;
  logic [BYTES-1:0]           strb_now;
  logic                       body_rd_ok, body_wr_ok;

  assign sh_beat = BW'(SH);

  // The read channel serves the descriptor fetch first, then the body. One channel, one owner.
  // Room is counted in *beats the buffer will have to hold*, so a read that has been accepted but
  // not returned already occupies a slot. Without that term a burst of accepts would overrun the
  // buffer by exactly the memory's read latency.
  assign body_rd_ok = (row_q < BW'(rows_q)) && (rbeat_q < beats_row_q) &&
                      (occupancy < (CNT + 1)'(FIFO));
  assign rd_valid_o = (state_q == S_DESC) ? !dawait_q
                    : (state_q == S_BODY) ? body_rd_ok
                    : 1'b0;
  assign rd_addr_o  = (state_q == S_DESC) ? daddr_q
                    : src_q + ADDR_W'(row_q * BW'(sstr_q)) + ADDR_W'(rbeat_q << sh_beat);
  assign rd_issue   = (state_q == S_BODY) && rd_valid_o && rd_ready_i;

  // The strobes travel with the beat in a pipe drained in issue order.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      spipe_q <= '1;
      sp_wr_q <= '0;
      sp_rd_q <= '0;
    end else begin
      if (rd_issue) spipe_q[sp_wr_q] <= strb_now;
      if (rd_issue) sp_wr_q <= sp_wr_q + PTR'(1);
      if (rd_return) sp_rd_q <= sp_rd_q + PTR'(1);
    end
  end

  assign body_wr_ok = (fifo_cnt_q != '0);
  assign wr_valid_o = (state_q == S_BODY) && body_wr_ok;
  assign wr_addr_o  = dst_q + ADDR_W'(wrow_q * BW'(dstr_q)) + ADDR_W'(wbeat_q << sh_beat);
  assign wr_data_o  = fifo_data_q[wr_ptr_q];
  assign wr_strb_o  = fifo_strb_q[wr_ptr_q];
  assign wr_pop     = wr_valid_o && wr_ready_i;
  assign rd_return  = rd_data_valid_i;
  assign occupancy  = {1'b0, fifo_cnt_q} + {1'b0, inflight_q};

  // The strobes belong to the beat when it is *read*, because the read side knows which beat of
  // which row it is; they travel through the buffer with the data so the write side cannot mix up
  // two rows that share a beat index.
  assign strb_now   = ((rbeat_q == (beats_row_q - BW'(1))) && (rem_q != '0))
                    ? (BYTES'(1) << rem_q) - BYTES'(1) : '1;

  assign busy_o        = (state_q != S_IDLE);
  assign start_ready_o = (state_q == S_IDLE);

  // ------------------------------------------------------------------ completion
  // One pulse per transfer, taken from the transition that ends it, and a per-tag level that a
  // retiring `dma.wait(tag)` clears. The tag was latched with the rest of the descriptor, so a
  // fault and a copy report the same way.
  logic done_pulse, fault_pulse, last_beat_of_row, last_row;

  // A response error is sticky for the transfer: the beats it refers to have already been written,
  // so the copy runs to the end and the error is what the completion reports.
  logic                          err_q, err_now, killed_q;

  assign err_now = err_q | mem_err_i;

  assign last_beat_of_row = (wbeat_q == (beats_row_q - BW'(1)));
  assign last_row         = (wrow_q == (BW'(rows_q) - BW'(1)));
  // The transfer ends in the drain, not on the last write: an accepted write is not a written one.
  assign done_pulse       = (state_q == S_DRAIN) && mem_idle_i && !err_now;
  assign fault_pulse      = ((state_q == S_DESC) && (dbeat_q == 2'(NDB - 1)) && rd_data_valid_i &&
                             (!desc_ok_f(desc_next) || err_now)) ||
                            ((state_q == S_DRAIN) && mem_idle_i && err_now);

  // Which tag a completion belongs to: a copy's from the latch, a fault's from the descriptor
  // still being assembled, because `tag_q` has not been written yet in the cycle the fault is
  // raised. Using the latched one there would charge the previous transfer's tag with this one's
  // fault, which is a program waiting on the wrong bit.
  logic [2:0]             done_tag;
  assign done_tag = (state_q == S_DESC) ? desc_next[242:240] : tag_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      dma_done_o  <= '0;
      dma_fault_o <= '0;
      dma_kind_o  <= '0;
    end else begin
      for (int unsigned t = 0; t < NTAGS; t++) begin
        if (done_pulse && (done_tag == 3'(t)))
          dma_done_o[t] <= 1'b1;
        else if (dma_ack_i[t])
          dma_done_o[t] <= 1'b0;
        if (fault_pulse && (done_tag == 3'(t))) begin
          dma_fault_o[t] <= 1'b1;
          // The drain is the only place a *bus* error becomes a fault: it is where the responses
          // land. A fault raised during the descriptor fetch, or on a descriptor that could not be
          // honoured, is the other kind and wrote nothing.
          dma_kind_o[t]  <= (state_q == S_DRAIN);
        end else if (dma_ack_i[t]) begin
          dma_fault_o[t] <= 1'b0;
          dma_kind_o[t]  <= 1'b0;
        end
      end
    end
  end

  // ------------------------------------------------------------------ the engine
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q     <= S_IDLE;
      desc_q      <= '0;
      dbeat_q     <= 2'd0;
      daddr_q     <= '0;
      dawait_q    <= 1'b0;
      src_q       <= '0;
      dst_q       <= '0;
      sstr_q      <= '0;
      dstr_q      <= '0;
      rows_q      <= '0;
      tag_q       <= '0;
      beats_row_q <= '0;
      rem_q       <= '0;
      row_q       <= '0;
      rbeat_q     <= '0;
      wrow_q      <= '0;
      wbeat_q     <= '0;
      fifo_data_q <= '0;
      fifo_strb_q <= '0;
      fifo_cnt_q  <= '0;
      rd_ptr_q    <= '0;
      wr_ptr_q    <= '0;
      inflight_q  <= '0;
      perf_b_q    <= '0;
      perf_o_q    <= '0;
      err_q       <= 1'b0;
      killed_q    <= 1'b0;
    end else begin
      // A kill during the fetch does not abandon it: the beats are already on the channel, and a
      // fetch dropped mid-flight would leave one for the next descriptor to swallow. It is
      // remembered instead, and the transfer is dropped where dropping is free - with the
      // descriptor in hand and nothing yet written.
      if (flush_i && (state_q == S_DESC)) killed_q <= 1'b1;
      if (mem_err_i) err_q <= 1'b1;
        case (state_q)
          S_IDLE: begin
            if (start_valid_i && start_ready_o) begin
              daddr_q  <= desc_addr_i;
              dbeat_q  <= 2'd0;
              dawait_q <= 1'b0;
              desc_q   <= '0;
              state_q  <= S_DESC;
            end
          end
          S_DESC: begin
            if (rd_valid_o && rd_ready_i) dawait_q <= 1'b1;
            // The beat lands when the memory returns it, not when the address is accepted.
            if (rd_data_valid_i) begin
              dawait_q <= 1'b0;
              desc_q <= desc_next;
              daddr_q <= daddr_q + ADDR_W'(DBYTES);
              if (dbeat_q == 2'(NDB - 1)) begin
                // The last beat completes the descriptor, so the whole transfer can be latched
                // and validated here rather than in a state of its own.
                src_q       <= ADDR_W'(desc_next[63:0]);
                dst_q       <= ADDR_W'(desc_next[127:64]);
                sstr_q      <= desc_next[159:128];
                dstr_q      <= desc_next[191:160];
                rows_q      <= desc_next[207:192];
                tag_q       <= desc_next[242:240];
                beats_row_q <= beats_f(row_bytes_f(desc_next));
                rem_q       <= rem_f(row_bytes_f(desc_next));
                row_q       <= '0;
                rbeat_q     <= '0;
                wrow_q      <= '0;
                wbeat_q     <= '0;
                fifo_cnt_q  <= '0;
                inflight_q  <= '0;
                rd_ptr_q    <= '0;
                wr_ptr_q    <= '0;
                desc_q      <= '0;
                // A killed fetch stops here: the descriptor is in hand and nothing has been
                // written, which is the last cycle in which dropping the transfer is free.
                state_q     <= (killed_q || err_now || !desc_ok_f(desc_next)) ? S_IDLE : S_BODY;
                // The two sticky flags belong to *this* descriptor, so they are dropped with it
                // when it is dropped - otherwise a descriptor that was rejected for one would
                // reject the next one for the same reason it no longer has.
                if (killed_q || err_now || !desc_ok_f(desc_next)) begin
                  killed_q <= 1'b0;
                  err_q    <= 1'b0;
                end
              end else begin
                dbeat_q <= dbeat_q + 2'd1;
              end
            end
          end
          S_BODY: begin
            // The two channels move independently: the read side runs ahead by up to FIFO beats
            // and the write side drains. Neither can stall the other for longer than the buffer.
            if (rd_issue) begin
              if (rbeat_q == (beats_row_q - BW'(1))) begin
                rbeat_q <= '0;
                row_q   <= row_q + BW'(1);
              end else begin
                rbeat_q <= rbeat_q + BW'(1);
              end
            end
            // The beat's strobes are computed when it is *issued*, which is the cycle the read
            // side knows which beat of which row it is, and carried through the buffer with the
            // data so the write side cannot mix up two rows that share a beat index.
            if (rd_return) begin
              fifo_data_q[rd_ptr_q] <= rd_data_i;
              fifo_strb_q[rd_ptr_q] <= spipe_q[sp_rd_q];
              rd_ptr_q   <= rd_ptr_q + PTR'(1);
            end
            // In-flight reads: one accept adds, one return removes, and a cycle that does both
            // must do neither. Written as one statement for exactly that reason - the first
            // version had them as two assignments in this block and the second silently won, so
            // the tally drifted up by the number of overlapping cycles until the read side
            // believed the buffer was full and the write side had nothing to drain.
            if (rd_issue && rd_return) begin
              inflight_q <= inflight_q;
            end else if (rd_issue) begin
              inflight_q <= inflight_q + CNT'(1);
            end else if (rd_return) begin
              inflight_q <= inflight_q - CNT'(1);
            end
            if (wr_pop) begin
              wr_ptr_q <= wr_ptr_q + PTR'(1);
              perf_b_q <= perf_b_q + 32'($countones(wr_strb_o));
              if (last_beat_of_row) begin
                wbeat_q <= '0;
                if (last_row) begin
                  perf_o_q <= perf_o_q + 32'd1;
                  state_q  <= S_DRAIN;
                end else begin
                  wrow_q <= wrow_q + BW'(1);
                end
              end else begin
                wbeat_q <= wbeat_q + BW'(1);
              end
            end
            // Occupancy: a return and a pop in the same cycle cancel.
            if (rd_return && !wr_pop)
              fifo_cnt_q <= fifo_cnt_q + CNT'(1);
            else if (wr_pop && !rd_return)
              fifo_cnt_q <= fifo_cnt_q - CNT'(1);
          end
          S_DRAIN: begin
            // Every beat has been presented; `mem_idle_i` is the memory saying it has taken them.
            // Nothing to fetch and nothing to present, so the only thing left is the wait - which
            // is what turns "the last write was accepted" into "the copy is done".
            if (mem_idle_i) begin
              state_q  <= S_IDLE;
              killed_q <= 1'b0;
              err_q    <= 1'b0;
            end
          end
          default: state_q <= S_IDLE;
        endcase
  end
end

  assign perf_bytes_o = perf_b_q;
  assign perf_ops_o   = perf_o_q;

  // synopsys translate_off
  initial begin
    if ((BYTES < 2) || ((BYTES & (BYTES - 1)) != 0) || (BYTES > 64))
      $fatal(1, "sxrv_dma: BYTES = %0d is not a power of two in 2..64", BYTES);
    if ((32 % DBYTES) != 0)
      $fatal(1, "sxrv_dma: a %0d-byte beat cannot assemble a 32-byte descriptor", BYTES);
    if (FIFO < 1)
      $fatal(1, "sxrv_dma: FIFO must be at least one beat");
    if ((ALIGNW == 0) || ((ALIGNW & (ALIGNW - 1)) != 0))
      $fatal(1, "sxrv_dma: ALIGNW = %0d is not a power of two", ALIGNW);
    if (NTAGS != 8)
      $fatal(1, "sxrv_dma: the tag field is three bits and NTAGS = %0d", NTAGS);
  end
  // synopsys translate_on

endmodule

`endif // SXRV_DMA_SV
