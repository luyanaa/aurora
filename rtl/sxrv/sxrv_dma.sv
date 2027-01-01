// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The 2D DMA: a descriptor-driven copy engine for the matrix path.
//
// Address policy (reports/21 section 21.69.5): descriptor and row addresses are physical.
// DMA traffic bypasses the scalar/vector translation fabric and takes no satp/ASID/sfence
// context; software supplies identity-mapped or explicit physical buffers. A future
// virtually addressed DMA consumer needs its own context register and the backend's idle
// translation port 0 rather than borrowing the scalar core's authority.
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
//   29                flags        bit 0 = transpose, other bits must be 0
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
// Transpose is the one mode the two-stride model cannot express, and it is *not* a flag on the
// address generator: `src(r, c) = src + r*Ss + c*4` and `dst(r, c) = dst + r*Sd + c*4` keep each row
// contiguous in both, so no field can say "read the columns". `flags[0]` therefore routes the write
// channel through `sxrv_dma_pack`, a separate module with a 1 KiB tile buffer in two banks, and the
// engine's own destination arithmetic is not used in that mode (which is why a nonzero destination
// stride is *refused* rather than ignored - the engine has no wire to honour it). The shape is a
// descriptor promise, so it is checked at the descriptor, before the first beat: the row must be
// exactly one tile row, the row count a whole number of tiles, and the destination contiguous. That
// is the same "fault while it is still free" rule the alignment check follows. iDMA's
// `idma_otf_transpose` is the reference for the cost: a two-bank tile buffer so a fill and a drain
// overlap, one beat per cycle with both banks.
//
// The two channels are asymmetric on purpose: the read side has an address handshake and a
// (possibly later) data return, because every memory this unit will talk to has read latency;
// the write side is a single beat-in-valid-and-ready, because a write is done when it is
// accepted. Modelling reads as combinational would have made the FIFO untestable and the unit
// unusable - the two-valid form is what an AXI read channel reduces to.
//
// What this is *not*, and why each omission is a separate module rather than a flag:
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
// This engine-level rule still treats a kill during the descriptor fetch as permission to drop the
// transfer, because a standalone caller may have launched without any pre-retire permission. Behind
// `sxrv_backend` the launch itself is gated by the queue's commit grant (the head entry, matched by
// idx and xid), so any kill arriving after the launch belongs to a younger redirect and must not
// cancel the copy; the backend therefore ties `flush_i` off rather than relying on this fetch rule.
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
    // Whether this engine can transpose a tile, and the tile's shape if so. A unit without a pack
    // must *refuse* `flags[0]` rather than silently ignore it, which is the whole reason the flags
    // field exists (reports/16 section 16.9.1) - so this is a parameter and not a tie-off.
    parameter bit          PACK    = 1'b0,
    parameter int unsigned PK_ROWS = 32,
    parameter int unsigned PK_WORDS = 8,
    // Operand-panel destination geometry for the streaming frontend. With PANEL_DST a descriptor
    // whose destination falls in the panel window must name a whole panel row: expanded rows are
    // 4*PANEL_WORDS bytes with a matching destination stride and 1..PANEL_MAX_STEPS rows at a buffer
    // base; packed rows are one contiguous byte transfer of PANEL_WORDS*steps bytes with elem = 1 B.
    parameter bit          PANEL_DST        = 1'b0,
    parameter logic [63:0] PANEL_BASE       = 64'h0000_0000_4000_0000,
    parameter logic [63:0] PANEL_SPAN       = 64'h0000_0000_0000_2000,
    parameter int unsigned PANEL_WORDS      = 8,
    parameter int unsigned PANEL_MAX_STEPS  = 8,
    // One source row of a tile, and that row in beats: the geometry `pack_ok_f` enforces and the
    // shape the sim-only check below compares the transposer's tally against.
    localparam int unsigned PK_ROW_BYTES = PK_WORDS * 4,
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
    // Second request channel: the engine can request two consecutive beats in one cycle when
    // the row has two beats left. The port still receives one read-data beat per cycle.
    output logic                    rd_valid2_o,
    input  logic                    rd_ready2_i,
    output logic [ADDR_W-1:0]       rd_addr2_o,
    // End-of-row hints let the port close a read burst at the row boundary without waiting for
    // the next row's first request to prove the address discontinuity.
    output logic                    rd_eol_o,
    output logic                    rd_eol2_o,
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
    output logic [31:0]             perf_ops_o,
    // A destination adapter that takes the write beats directly needs two side-band pulses: the
    // final beat of the transfer (to commit a panel atomically) and the transfer's fault pulse
    // (to drop any incomplete destination fill).
    output logic                    wr_last_o,
    output logic                    fault_pulse_o,
    // The destination domain of the current accepted transfer, latched with the descriptor and
    // cleared on a new launch. A bus port uses it to scope its panel error/idle sideband to the
    // panel destination, so an ordinary memory copy's AXI error can never reach the panel feed.
    output logic                    dst_panel_o,
    // End of one descriptor row (for the feed's packed-panel row commits) and the row of the
    // first read response error (for a stream pair descriptor's A/B fault operand).
    output logic                    wr_eol_o,
    output logic                    fault_row_o,
    output logic                    aux_exec_busy_o,
    // ---------------------------------------------------------------- matrix-stream auxiliary port
    // A stream frontend needs two operations that software DMA does not: fetch a 32-byte
    // descriptor without executing it, and execute a descriptor already held in a register.
    // Their completions are reported on aux_done_o / aux_fault_o and never touch the software
    // dma tag bitmap, which belongs to ordinary dma.2d descriptors.
    input  logic                    aux_valid_i,
    input  logic                    aux_exec_i,     // 1 = execute aux_desc_i, 0 = fetch aux_addr_i
    input  logic [ADDR_W-1:0]       aux_addr_i,
    input  logic [255:0]            aux_desc_i,
    output logic                    aux_ready_o,
    output logic                    aux_done_o,
    output logic                    aux_fault_o,
    output logic [255:0]            aux_desc_o
);

  import sxrv_pkg::*;

  localparam int unsigned NDB = (DBYTES < 32) ? (32 / DBYTES) : 1;  // descriptor beats
  localparam int unsigned BW  = 17;                                 // beat counters, up to 64 Ki
  localparam int unsigned PTR = (FIFO > 1) ? $clog2(FIFO) : 1;      // FIFO index width
  localparam int unsigned CNT = PTR + 1;                            // FIFO occupancy
  localparam int unsigned SH  = (BYTES < 2) ? 0 : $clog2(BYTES);    // beat offset shift
  localparam int unsigned RBW = 6;                                  // remainder width
  // Panel destination domain in the engine's address width. The bus port's write-beat decode
  // uses the same truncated window, so a descriptor can never be classified one way here and
  // another way on the wire.
  localparam logic [ADDR_W-1:0] P_BASE = ADDR_W'(PANEL_BASE);
  localparam logic [ADDR_W-1:0] P_END  = ADDR_W'(PANEL_BASE + PANEL_SPAN);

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
  //     faults on what it can see, and a response error is the channel's business;
  //   * a transfer that asks to be transposed by a unit that cannot, or in a geometry the tile
  //     cannot hold. `flags[0]` is the request and `pack_ok_f` is the answer.
  // Operand-panel destination legality. An expanded row is 4*PANEL_WORDS bytes, must be a
  // whole row with the destination stride equal to it, at one of the four 1 KiB buffer bases,
  // with 1..PANEL_MAX_STEPS rows that stay in that buffer. A packed descriptor (the +0x1000
  // window) is one contiguous transfer of PANEL_WORDS*steps one-byte elements, a multiple of
  // PANEL_WORDS bytes, rows = 1, dst stride 0 and at a buffer base. A descriptor outside the
  // panel window is unaffected.
  //
  // Destination domain is decided at admission, not per write beat. A descriptor that starts
  // outside the window but whose rows or contiguous extent enter it is refused, and one that
  // starts inside must satisfy the whole panel geometry and stay inside the window. This is what
  // stops an ordinary DMA from entering the panel tap through its stride.
  function automatic logic [ADDR_W-1:0] dst_addr_f(input logic [255:0] d);
    return ADDR_W'(d[127:64]);
  endfunction

  function automatic logic panel_dst_f(input logic [255:0] d);
    logic [ADDR_W-1:0] a;
    if (!PANEL_DST) return 1'b0;
    a = dst_addr_f(d);
    return (a >= P_BASE) && (a < P_END);
  endfunction

  function automatic logic panel_ok_f(input logic [255:0] d);
    logic [ADDR_W-1:0] a, off_a;
    logic [63:0] off;
    logic [31:0] dstr;
    logic [15:0] rows;
    logic [16:0] rb;
    logic [16:0] max_packed;
    if (!PANEL_DST) return 1'b1;
    a = dst_addr_f(d);
    if (!((a >= P_BASE) && (a < P_END))) return 1'b1;
    off_a = a - P_BASE;
    off   = 64'(off_a);
    dstr = d[191:160];
    rows = d[207:192];
    rb   = row_bytes_f(d);
    max_packed = 17'(PANEL_MAX_STEPS * PANEL_WORDS);
    if ((off & 64'h3FF) != 0) return 1'b0;
    if (off < 64'h1000) begin
      if (rb != 17'(PANEL_WORDS * 4)) return 1'b0;
      if (dstr != 32'(PANEL_WORDS * 4)) return 1'b0;
      if ((rows == 16'd0) || (rows > 16'(PANEL_MAX_STEPS))) return 1'b0;
      if ((64'(off_a[9:0]) + 64'(rows) * 64'(dstr)) > 64'h400) return 1'b0;
    end else begin
      // Packed delivery: one row into one panel buffer (rows=1, dst_stride=0), or the
      // matrix-stream pair (rows=2) writing A into the panel's A buffer and B into its B
      // buffer with the fixed +0x800 byte stride. Both rows fit the 1 KiB buffer.
      if (d[226:224] != 3'd0) return 1'b0;
      if (!((rows == 16'd1 && dstr == 32'd0) ||
            (rows == 16'd2 && dstr == 32'h0000_0800))) return 1'b0;
      if (rows == 16'd2 && (off_a[11] != 1'b0)) return 1'b0;
      if (rb < 17'(PANEL_WORDS)) return 1'b0;
      if (rb > max_packed) return 1'b0;
      if ((rb % 17'(PANEL_WORDS)) != 17'd0) return 1'b0;
      if ((64'(off_a[9:0]) + 64'(rb)) > 64'h400) return 1'b0;
    end
    return 1'b1;
  endfunction

  function automatic logic panel_dst_ok_f(input logic [255:0] d);
    logic [ADDR_W-1:0] a;
    logic [64:0] rows, dstr, rb, last_end, limit;
    if (!PANEL_DST) return 1'b1;
    a    = dst_addr_f(d);
    rows = 65'(d[207:192]);
    dstr = 65'(d[191:160]);
    rb   = 65'(row_bytes_f(d));
    limit = 65'd1 << ADDR_W;
    // Transpose mode writes a contiguous tiled output (rows * row_bytes), independent of dstr,
    // while an ordinary copy writes rows of row_bytes separated by dstr.
    if (d[232])
      last_end = 65'(a) + rows * rb;
    else
      last_end = 65'(a) + ((rows == 65'd0) ? 65'd0 : (rows - 65'd1) * dstr) + rb;
    if (last_end > limit) return 1'b0;
    if ((a >= P_BASE) && (a < P_END)) begin
      if (last_end > 65'(P_END)) return 1'b0;
      return panel_ok_f(d);
    end
    if ((a < P_BASE) && (last_end > 65'(P_BASE))) return 1'b0;
    return 1'b1;
  endfunction

  function automatic logic desc_ok_f(input logic [255:0] d);
    logic [2:0]             e;
    logic [ADDR_W-1:0]      mask;
    logic [ADDR_W-1:0]      amask;
    e     = d[226:224];
    mask  = (ADDR_W'(1) << e) - ADDR_W'(1);
    amask = (ADDR_W'(1) << $clog2(ALIGNW)) - ADDR_W'(1);   // ALIGNW = 1 gives zero, i.e. no rule
    return (d[207:192] != 16'd0) && (d[223:208] != 16'd0) && (e <= 3'd5) &&
           (d[255:248] == '0) &&
           ((d[239:232] == 8'd0) || ((d[239:232] == 8'd1) && pack_ok_f(d))) &&
           ((d[63:0] & 64'(mask)) == '0) && ((d[127:64] & 64'(mask)) == '0) &&
           ((d[63:0] & 64'(amask)) == '0) && ((d[127:64] & 64'(amask)) == '0) &&
           panel_dst_ok_f(d);
  endfunction

  // `flags[0]` asks the writes to be transposed, and a transpose is only meaningful if the tile is
  // exact: the row is exactly the tile's width, the rows are a whole number of tiles, and the
  // destination is contiguous - because the pack advances its destination by one tile and a stride
  // it cannot honour is a field this unit has no wire for. A descriptor that asks for a transpose
  // this unit cannot do is refused here, before the first beat, exactly like a misaligned address.
  function automatic logic pack_ok_f(input logic [255:0] d);
    logic [16:0] rb;
    rb = row_bytes_f(d);
    if (!PACK) return 1'b0;
    return (rb == 17'(PK_WORDS * 4)) &&
           ((d[207:192] % 16'(PK_ROWS)) == 16'd0) &&
           (d[191:160] == 32'd0);
  endfunction

  // ------------------------------------------------------------------ channel issue
  logic                       rd_issue, rd_issue2, wr_pop, rd_return;
  logic [1:0]                 rd_issue_n_c;
  logic [CNT:0]               occupancy;      // beats buffered plus beats still in flight
  // A parallel shift of the strobes, one entry per issued read, drained in the same order: the
  // write side has no other way to know which beat of which row it is draining.
  logic [FIFO-1:0][BYTES-1:0] spipe_q;
  logic [FIFO-1:0]            srow_q;
  logic [PTR-1:0]             sp_wr_q, sp_rd_q;
  logic                       err_row_q;
  logic [BW-1:0]              sh_beat;
  logic [BYTES-1:0]           strb_now, strb_now2;
  logic                       body_rd_ok, body_rd2_ok, body_wr_ok;
  logic [BW-1:0]              rbeat_next1_c, row_next1_c, rbeat_next2_c, row_next2_c;
  logic [ADDR_W-1:0]          rd_addr2_c;

  assign sh_beat = BW'(SH);

  // The read channel serves the descriptor fetch first, then the body. One channel, one owner.
  // Room is counted in *beats the buffer will have to hold*, so a read that has been accepted but
  // not returned already occupies a slot. Without that term a burst of accepts would overrun the
  // buffer by exactly the memory's read latency.
  assign body_rd_ok = (row_q < BW'(rows_q)) && (rbeat_q < beats_row_q) &&
                      (occupancy < (CNT + 1)'(FIFO));
  always_comb begin
    if (beats_row_q != '0) begin
      if (rbeat_q == (beats_row_q - BW'(1))) begin
        rbeat_next1_c = '0;
        row_next1_c   = row_q + BW'(1);
      end else begin
        rbeat_next1_c = rbeat_q + BW'(1);
        row_next1_c   = row_q;
      end
      if (rbeat_next1_c == (beats_row_q - BW'(1))) begin
        rbeat_next2_c = '0;
        row_next2_c   = row_next1_c + BW'(1);
      end else begin
        rbeat_next2_c = rbeat_next1_c + BW'(1);
        row_next2_c   = row_next1_c;
      end
    end else begin
      rbeat_next1_c = rbeat_q;
      row_next1_c   = row_q;
      rbeat_next2_c = rbeat_q;
      row_next2_c   = row_q;
    end
  end
  assign rd_addr2_c = src_q + (ADDR_W'(row_next1_c) * ADDR_W'(sstr_q)) +
                      ADDR_W'(rbeat_next1_c << sh_beat);
  assign body_rd2_ok = (state_q == S_BODY) && body_rd_ok &&
                       (row_next1_c < BW'(rows_q)) &&
                       (rbeat_next1_c < beats_row_q) &&
                       ((int'(occupancy) + 2) <= int'(FIFO));
  // A direct auxiliary descriptor executes immediately: its first row request (and the second
  // beat when it fits) can go on the read channel on the same cycle the descriptor is accepted,
  // removing the idle->body registration cycle from every stream block. Restricted to two-row,
  // full-beat panel descriptors (the stream's packed A/B pair shape), where the row strobes are
  // all ones and the first cursor arithmetic is fixed.
  logic                    la_ok_c, la_valid2_c, la_eol1_c, la_eol2_c;
  logic [BW-1:0]           la_beats_c, la_n1_rb_c, la_n1_row_c, la_n2_rb_c, la_n2_row_c;
  logic [ADDR_W-1:0]       la_addr1_c, la_addr2_c;
  always_comb begin
    la_beats_c   = beats_f(row_bytes_f(aux_desc_i));
    la_addr1_c   = ADDR_W'(aux_desc_i[63:0]);
    la_eol1_c    = (la_beats_c == BW'(1));
    la_n1_rb_c   = '0;
    la_n1_row_c  = '0;
    la_n2_rb_c   = '0;
    la_n2_row_c  = '0;
    if (la_beats_c != '0) begin
      if (la_beats_c == BW'(1)) begin
        la_n1_rb_c  = '0;
        la_n1_row_c = BW'(1);
      end else begin
        la_n1_rb_c  = BW'(1);
        la_n1_row_c = '0;
      end
      if (la_n1_rb_c == (la_beats_c - BW'(1))) begin
        la_n2_rb_c  = '0;
        la_n2_row_c = la_n1_row_c + BW'(1);
      end else begin
        la_n2_rb_c  = la_n1_rb_c + BW'(1);
        la_n2_row_c = la_n1_row_c;
      end
    end
    la_addr2_c = la_addr1_c + (ADDR_W'(la_n1_row_c) * ADDR_W'(aux_desc_i[159:128])) +
                 ADDR_W'(la_n1_rb_c << sh_beat);
    la_eol2_c  = (la_beats_c != '0) && (la_n1_rb_c == (la_beats_c - BW'(1)));
    la_valid2_c = (int'(FIFO) >= 2) && (la_n1_row_c < BW'(2)) &&
                  (la_n1_rb_c < la_beats_c);
  end
  assign la_ok_c = (state_q == S_IDLE) && aux_valid_i && aux_ready_o && aux_exec_i &&
                   desc_ok_f(aux_desc_i) && panel_dst_f(aux_desc_i) &&
                   !aux_desc_i[232] && (aux_desc_i[207:192] == 16'd2) &&
                   (rem_f(row_bytes_f(aux_desc_i)) == RBW'(0));

  assign rd_valid_o = la_ok_c ? 1'b1
                    : (state_q == S_DESC) ? !dawait_q
                    : (state_q == S_BODY) ? body_rd_ok
                    : 1'b0;
  assign rd_addr_o  = la_ok_c ? la_addr1_c
                    : (state_q == S_DESC) ? daddr_q
                    : src_q + (ADDR_W'(row_q) * ADDR_W'(sstr_q)) + ADDR_W'(rbeat_q << sh_beat);
  assign rd_valid2_o = la_ok_c ? la_valid2_c : body_rd2_ok;
  assign rd_addr2_o  = la_ok_c ? la_addr2_c : rd_addr2_c;
  assign rd_eol_o    = la_ok_c ? la_eol1_c
                    : (state_q == S_BODY) && (beats_row_q != '0) &&
                      (rbeat_q == (beats_row_q - BW'(1)));
  assign rd_eol2_o   = la_ok_c ? la_eol2_c
                    : (state_q == S_BODY) && (beats_row_q != '0) &&
                      (rbeat_next1_c == (beats_row_q - BW'(1)));
  assign rd_issue    = ((state_q == S_BODY) || la_ok_c) && rd_valid_o && rd_ready_i;
  assign rd_issue2   = rd_issue && rd_valid2_o && rd_ready2_i;
  assign rd_issue_n_c = {1'b0, rd_issue} + {1'b0, rd_issue2};

  // The strobes travel with the beat in a pipe drained in issue order.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      spipe_q <= '1;
      srow_q  <= '0;
      sp_wr_q <= '0;
      sp_rd_q <= '0;
    end else begin
      if (rd_issue) begin
        spipe_q[sp_wr_q] <= (state_q == S_BODY) ? strb_now : '1;
        srow_q[sp_wr_q]  <= (state_q == S_BODY) ? row_q[0] : 1'b0;
      end
      if (rd_issue2) begin
        spipe_q[PTR'(sp_wr_q + PTR'(1))] <= (state_q == S_BODY) ? strb_now2 : '1;
        srow_q[PTR'(sp_wr_q + PTR'(1))]  <= (state_q == S_BODY) ? row_next1_c[0] : la_n1_row_c[0];
      end
      if (rd_issue)
        sp_wr_q <= sp_wr_q + (rd_issue2 ? PTR'(2) : PTR'(1));
      // Descriptor fetch returns use the same read data channel but not the body strobe/row
      // pipe; only a body return pops the pipe head.
      if ((state_q == S_BODY) && rd_return) sp_rd_q <= sp_rd_q + PTR'(1);
    end
  end

  assign body_wr_ok = (fifo_cnt_q != '0);
  // Two paths for the write channel and one bit selecting between them, latched with the rest of the
  // descriptor. In pack mode the transposer owns the *addresses* as well as the data - its tiles are
  // contiguous and the engine's destination arithmetic is what it replaces - so the engine's write
  // address is not used and a nonzero destination stride was refused above.
  logic                 pk_idle, pk_in_valid, pk_in_ready, pk_out_valid;
  logic [31:0]          pk_tiles, pk_beats;   // what the transposer has drained and taken in
  logic [ADDR_W-1:0]    pk_out_addr;
  logic [BYTES*8-1:0]   pk_out_data;
  logic [BYTES-1:0]     pk_out_strb;
  logic                 pk_cfg;
  logic                 pack_q;     // this transfer transposes

  assign pk_in_valid = (state_q == S_BODY) && body_wr_ok;

  // A body read beat can go straight to the destination write port when the elastic buffer is
  // empty: the returned data and its issued strobe are already stable this cycle, and the write
  // cursors name the same beat. If the destination stalls, the beat falls back into the normal
  // FIFO entry path, so no beat can be lost. Packed transpose output keeps its own path.
  logic wr_bypass_c;
  assign wr_bypass_c = !pack_q && (state_q == S_BODY) && (fifo_cnt_q == '0) && rd_return;
  assign wr_valid_o = pack_q ? pk_out_valid
                    : (wr_bypass_c || body_wr_ok);
  assign wr_addr_o  = pack_q ? pk_out_addr
                    : dst_q + (ADDR_W'(wrow_q) * ADDR_W'(dstr_q)) + ADDR_W'(wbeat_q << sh_beat);
  assign wr_data_o  = pack_q ? pk_out_data
                    : (wr_bypass_c ? rd_data_i : fifo_data_q[wr_ptr_q]);
  assign wr_strb_o  = pack_q ? pk_out_strb
                    : (wr_bypass_c ? spipe_q[sp_rd_q] : fifo_strb_q[wr_ptr_q]);
  assign wr_pop     = pack_q ? (pk_in_valid && pk_in_ready) : (wr_valid_o && wr_ready_i);
  assign rd_return  = rd_data_valid_i;
  assign occupancy  = {1'b0, fifo_cnt_q} + {1'b0, inflight_q};

  // The strobes belong to the beat when it is *read*, because the read side knows which beat of
  // which row it is; they travel through the buffer with the data so the write side cannot mix up
  // two rows that share a beat index.
  assign strb_now   = ((rbeat_q == (beats_row_q - BW'(1))) && (rem_q != '0))
                    ? (BYTES'(1) << rem_q) - BYTES'(1) : '1;
  assign strb_now2  = ((rbeat_next1_c == (beats_row_q - BW'(1))) && (rem_q != '0))
                    ? (BYTES'(1) << rem_q) - BYTES'(1) : '1;

  // The configuration travels with the descriptor: the source base and pitch, the destination base,
  // and how many tiles `rows` comes to.
  assign pk_cfg = (state_q == S_DESC) && rd_data_valid_i && (dbeat_q == 2'(NDB - 1)) &&
                  desc_ok_f(desc_next) && desc_next[232] && !killed_q;

  generate
    if (PACK) begin : gen_pack
      sxrv_dma_pack #(
          .ROWS  (PK_ROWS),
          .WORDS (PK_WORDS),
          .BYTES (BYTES),
          .ADDR_W(ADDR_W)
      ) u_pack (
          .clk_i            (clk_i),
          .rst_ni           (rst_ni),
          // A kill can drop a tile, because a tile is invisible until it is drained.
          .flush_i          (flush_i),
          .cfg_valid_i      (pk_cfg),
          .cfg_src_i        (ADDR_W'(desc_next[63:0])),
          .cfg_dst_i        (ADDR_W'(desc_next[127:64])),
          .cfg_src_stride_i (desc_next[159:128]),
          .cfg_tiles_i      (16'(desc_next[207:192] / 16'(PK_ROWS))),
          .in_valid_i       (pk_in_valid),
          .in_ready_o       (pk_in_ready),
          .in_addr_i        (dst_q),
          .in_data_i        (fifo_data_q[wr_ptr_q]),
          .in_strb_i        (fifo_strb_q[wr_ptr_q]),
          .out_valid_o      (pk_out_valid),
          .out_ready_i      (wr_ready_i),
          .out_addr_o       (pk_out_addr),
          .out_data_o       (pk_out_data),
          .out_strb_o       (pk_out_strb),
          .idle_o           (pk_idle),
          .perf_tiles_o     (pk_tiles),
          .perf_beats_o     (pk_beats)
      );
    end else begin : no_pack
      assign pk_idle      = 1'b1;
      assign pk_in_ready  = 1'b0;
      assign pk_out_valid = 1'b0;
      assign pk_out_addr  = '0;
      assign pk_out_data  = '0;
      assign pk_out_strb  = '0;
      assign pk_tiles     = '0;
      assign pk_beats     = '0;
    end
  endgenerate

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
  logic                          dst_panel_q;
  logic                          aux_fetch_q, aux_exec_q;
  assign aux_ready_o = (state_q == S_IDLE);

  assign err_now = err_q | mem_err_i;

  // synopsys translate_off
  // The transposer reports how much it has actually moved, and a finished copy has to match the
  // geometry the descriptor asked for: one tile per `PK_ROWS` source rows and one beat per tile row.
  // A tile dropped inside the block would otherwise leave a copy that looks complete with up to a
  // whole tile of the destination never written, and nothing in the engine can see that. The block
  // is dropped by synthesis; the two wires are read here so they are not left dangling either.
  always_ff @(posedge clk_i) begin
    if (rst_ni && done_pulse && pack_q) begin
      if (longint'(pk_tiles) != longint'(rows_q) / longint'(PK_ROWS))
        $fatal(1, "sxrv_dma: the transposer drained %0d tiles, the descriptor asked for %0d",
               pk_tiles, longint'(rows_q) / longint'(PK_ROWS));
      if (longint'(pk_beats) !=
          longint'(rows_q) * (longint'(PK_ROW_BYTES) / longint'(BYTES)))
        $fatal(1, "sxrv_dma: the transposer took %0d beats, the geometry is %0d", pk_beats,
               longint'(rows_q) * (longint'(PK_ROW_BYTES) / longint'(BYTES)));
    end
  end
  // synopsys translate_on

  assign last_beat_of_row = (wbeat_q == (beats_row_q - BW'(1)));
  assign last_row         = (wrow_q == (BW'(rows_q) - BW'(1)));
  // The transfer ends in the drain, not on the last write: an accepted write is not a written one.
  // `pk_idle` is the second half of that statement in the transpose mode: every beat the engine's
  // own write channel took has been presented, but a tile still inside the transposer has not, so a
  // `done` that ignored it would retire a copy with up to a whole tile unwritten. The state machine
  // already waits for both; this is the same wait on the report path.
  assign done_pulse       = (state_q == S_DRAIN) && mem_idle_i && pk_idle && !err_now;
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
        if (done_pulse && !aux_fetch_q && !aux_exec_q && (done_tag == 3'(t)))
          dma_done_o[t] <= 1'b1;
        else if (dma_ack_i[t])
          dma_done_o[t] <= 1'b0;
        if (fault_pulse && !aux_fetch_q && !aux_exec_q && (done_tag == 3'(t))) begin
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
      pack_q      <= 1'b0;
      dst_panel_q <= 1'b0;
      aux_fetch_q <= 1'b0;
      aux_exec_q  <= 1'b0;
      aux_done_o  <= 1'b0;
      aux_fault_o <= 1'b0;
      aux_desc_o  <= '0;
      err_row_q   <= 1'b0;
    end else begin
      aux_done_o  <= 1'b0;
      aux_fault_o <= 1'b0;
      // A kill during the fetch does not abandon it: the beats are already on the channel, and a
      // fetch dropped mid-flight would leave one for the next descriptor to swallow. It is
      // remembered instead, and the transfer is dropped where dropping is free - with the
      // descriptor in hand and nothing yet written.
      if (flush_i && (state_q == S_DESC)) killed_q <= 1'b1;
      if (mem_err_i) err_q <= 1'b1;
      if (mem_err_i && rd_return && !err_q)
        err_row_q <= srow_q[sp_rd_q];
        case (state_q)
          S_IDLE: begin
            if (aux_valid_i && aux_ready_o) begin
              aux_fetch_q <= 1'b0;
              aux_exec_q  <= 1'b0;
              err_q       <= 1'b0;
              killed_q    <= 1'b0;
              err_row_q   <= 1'b0;
              if (aux_exec_i) begin
                if (desc_ok_f(aux_desc_i)) begin
                  src_q       <= ADDR_W'(aux_desc_i[63:0]);
                  dst_q       <= ADDR_W'(aux_desc_i[127:64]);
                  sstr_q      <= aux_desc_i[159:128];
                  dstr_q      <= aux_desc_i[191:160];
                  rows_q      <= aux_desc_i[207:192];
                  tag_q       <= aux_desc_i[242:240];
                  pack_q      <= aux_desc_i[232];
                  beats_row_q <= beats_f(row_bytes_f(aux_desc_i));
                  rem_q       <= rem_f(row_bytes_f(aux_desc_i));
                  row_q       <= '0;
                  rbeat_q     <= '0;
                  wrow_q      <= '0;
                  wbeat_q     <= '0;
                  fifo_cnt_q  <= '0;
                  inflight_q  <= '0;
                  rd_ptr_q    <= '0;
                  wr_ptr_q    <= '0;
                  desc_q      <= '0;
                  dst_panel_q <= panel_dst_f(aux_desc_i);
                  aux_exec_q  <= 1'b1;
                  state_q     <= S_BODY;
                  // Same-cycle launch request(s): start the body cursors after what already
                  // issued on this edge, and account for them in the in-flight occupancy.
                  if (la_ok_c) begin
                    if (rd_issue) begin
                      rbeat_q    <= rd_issue2 ? la_n2_rb_c : la_n1_rb_c;
                      row_q      <= rd_issue2 ? la_n2_row_c : la_n1_row_c;
                      inflight_q <= rd_issue2 ? CNT'(2) : CNT'(1);
                    end
                  end
                end else begin
                  dst_panel_q <= 1'b0;
                  aux_fault_o <= 1'b1;
                  state_q     <= S_IDLE;
                end
              end else begin
                daddr_q     <= aux_addr_i;
                dbeat_q     <= 2'd0;
                dawait_q    <= 1'b0;
                desc_q      <= '0;
                dst_panel_q <= 1'b0;
                aux_fetch_q <= 1'b1;
                state_q     <= S_DESC;
              end
            end else if (start_valid_i && start_ready_o) begin
              daddr_q     <= desc_addr_i;
              dbeat_q     <= 2'd0;
              dawait_q    <= 1'b0;
              desc_q      <= '0;
              dst_panel_q <= 1'b0;
              aux_fetch_q <= 1'b0;
              aux_exec_q  <= 1'b0;
              err_q       <= 1'b0;
              killed_q    <= 1'b0;
              err_row_q   <= 1'b0;
              state_q     <= S_DESC;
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
                if (aux_fetch_q) begin
                  // Descriptor-only fetch: return the raw 32 bytes to the stream frontend and
                  // drop the transfer without entering the body or touching the tag bitmap.
                  if (err_now || killed_q)
                    aux_fault_o <= 1'b1;
                  else begin
                    aux_done_o <= 1'b1;
                    aux_desc_o <= desc_next;
                  end
                  aux_fetch_q <= 1'b0;
                  dst_panel_q <= 1'b0;
                  killed_q    <= 1'b0;
                  err_q       <= 1'b0;
                  state_q     <= S_IDLE;
                end else begin
                  // The last beat completes the descriptor, so the whole transfer can be latched
                  // and validated here rather than in a state of its own.
                  src_q       <= ADDR_W'(desc_next[63:0]);
                  dst_q       <= ADDR_W'(desc_next[127:64]);
                  sstr_q      <= desc_next[159:128];
                  dstr_q      <= desc_next[191:160];
                  rows_q      <= desc_next[207:192];
                  tag_q       <= desc_next[242:240];
                  pack_q      <= desc_next[232];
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
                  // Latch the destination domain only for an accepted transfer. A rejected or
                  // errored descriptor must not expose a panel-side address to the port's error
                  // sideband.
                  dst_panel_q <= (!killed_q && !err_now && desc_ok_f(desc_next)) ?
                                 panel_dst_f(desc_next) : 1'b0;
                  // The two sticky flags belong to *this* descriptor, so they are dropped with it
                  // when it is dropped - otherwise a descriptor that was rejected for one would
                  // reject the next one for the same reason it no longer has.
                  if (killed_q || err_now || !desc_ok_f(desc_next)) begin
                    killed_q <= 1'b0;
                    err_q    <= 1'b0;
                  end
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
              rbeat_q <= rd_issue2 ? rbeat_next2_c : rbeat_next1_c;
              row_q   <= rd_issue2 ? row_next2_c  : row_next1_c;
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
            if (rd_return)
              inflight_q <= inflight_q + CNT'(rd_issue_n_c) - CNT'(1);
            else if (rd_issue)
              inflight_q <= inflight_q + CNT'(rd_issue_n_c);
            if (wr_pop) begin
              wr_ptr_q <= wr_ptr_q + PTR'(1);
              perf_b_q <= perf_b_q + 32'($countones(wr_strb_o));
              if (last_beat_of_row) begin
                wbeat_q <= '0;
                if (last_row) begin
                  perf_o_q <= perf_o_q + 32'd1;
                  // A stream auxiliary panel fill only needs its write beats handed to the feed;
                  // the feed unpacks completed rows in the background and reports panel READY
                  // separately to the group manager. Finish on the last beat when everything
                  // else is already drained instead of spending an extra S_DRAIN cycle.
                  if (aux_exec_q && dst_panel_q && !pack_q && !err_now && mem_idle_i) begin
                    state_q     <= S_IDLE;
                    aux_exec_q  <= 1'b0;
                    killed_q    <= 1'b0;
                    err_q       <= 1'b0;
                    aux_done_o  <= 1'b1;
                  end else begin
                    state_q <= S_DRAIN;
                  end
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
            if (mem_idle_i && pk_idle) begin
              state_q  <= S_IDLE;
              killed_q <= 1'b0;
              err_q    <= 1'b0;
              if (aux_exec_q) begin
                if (err_now) aux_fault_o <= 1'b1;
                else         aux_done_o  <= 1'b1;
                aux_exec_q <= 1'b0;
              end
            end
          end
          default: state_q <= S_IDLE;
        endcase
  end
end

  assign perf_bytes_o = perf_b_q;
  assign perf_ops_o   = perf_o_q;
  assign wr_last_o = wr_pop && last_beat_of_row && last_row;
  assign wr_eol_o  = wr_pop && last_beat_of_row;
  assign fault_pulse_o = fault_pulse;
  assign dst_panel_o   = dst_panel_q;
  assign fault_row_o   = err_row_q;
  assign aux_exec_busy_o = aux_exec_q;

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
