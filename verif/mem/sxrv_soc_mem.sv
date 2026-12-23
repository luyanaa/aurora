// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Layered-memory drop-in replacement for verif/sxrv_soc_mem.sv (design: verif/mem/DESIGN.md).
//
// Same module name, same port list, same back door: compile this file INSTEAD of the original
// and every existing testbench runs unmodified. What changes is underneath: the two ports no
// longer own independent fixed-latency engines. They submit bursts to one shared, strictly
// in-order completion pipe whose first-word latency, byte-per-cycle bandwidth, read/write
// turnaround penalty and outstanding depth are run-time plusargs - the T32/T33 sweep knobs.
//
// Why a shared pipe and not per-port engines
// ------------------------------------------
// The legacy model gives each port its own private memory: two 512-bit masters can each pull
// 64 B/cycle forever, which no single-channel DRAM controller can do. Everything the memory
// sweep exists to answer - how much latency can the DMA hide, how much bandwidth does the
// matrix actually need, when do the ports saturate - is invisible in that model because the
// resource the two masters fight over does not exist in it. Here the pipe is the resource:
// one data bus, shared by reads and writes of both ports, bytes accounted per cycle.
//
// Clocked-process ownership (every state element is written by exactly one process;
// everything crossing a boundary is a registered signal):
//
//   PENG   the shared pipe: admission queue q[] (head/tail pointers only, no counter),
//          per-burst ready time, byte-budget service with turnaround penalty, per-port read
//          completion watermarks rd_wm, write burst-done pulses, commit FIFO push side.
//   GPORT  one generate loop, per port: read ring (AR accept, R emission, per-ID ordering by
//          strict ring order), write ring (AW contexts, write-data buffering, W ingress
//          FIFO, B responses in ring order), context release after commit drain.
//   PCM    commit FIFO drain + preload: the only writer of the array.
//
// Data and time are separate, coupled by the rule DESIGN.md states: a write commits into the
// array only when the pipe retires its window, never when its W beat is accepted; a read
// fetches array data when the beat is emitted on R. Because the pipe is strictly in-order no
// hazard logic is needed: a read can never pass a write that precedes it.
//
// Ordering notes, stated precisely because they are the model's honesty:
//   * Reads: pipe admission is atomic with AR acceptance, so pipe order == AR order per
//     port. Window completion is tracked by monotonic per-port ordinals against rd_wm.
//   * Writes: a burst enters the pipe only when its last data beat has arrived (a controller
//     cannot schedule a write it does not have). Pipe order can therefore differ from AW
//     order; B responses are emitted in strict AW ring order regardless, which is always
//     legal (conservative for multi-ID write traffic).
//   * R emission is strict ring order too: a younger burst never passes an older one on the
//     channel even across IDs. The pipe makes the older burst's data available first anyway,
//     so this costs nothing but cross-ID drain overlap; documented, not hidden.
//
// Run-time configuration (plusargs; lat_i/osd_i/bslots_i are the defaults, so a testbench
// driving them keeps its meaning):
//
//   +mem_lat=<n>     cycles from pipe admission to first-byte eligibility   [lat_i]
//   +mem_osd=<n>     read bursts in flight per port                         [osd_i]
//   +mem_bslots=<n>  write bursts in flight per port                        [bslots_i]
//   +mem_bw=<n>      shared pipe bytes/cycle (1..512)                       [64]
//   +mem_turn=<n>    read/write turnaround penalty, cycles                  [0]
//   +mem_report      print pipe statistics at end of simulation
//   +mem_trace=<f>   per-burst-completion trace file
//
// Deliberate limitations, stated rather than buried (extending reports/15 section 15.75.4):
//   * strict in-order completion: no row-hit-first scheduling, no reordering;
//   * read data is sampled at beat emission (the legacy model did the same); with
//     synchronised traffic this is unobservable, and the in-order pipe makes it impossible
//     for a younger write to overtake an older read within the model itself;
//   * out-of-range accesses handshake and return SLVERR exactly like the legacy model;
//     out-of-range writes are dropped at commit (no out-of-bounds array aliasing);
//   * write pipe occupancy counts the full window bytes, not the strobed bytes (what a DRAM
//     burst does anyway);
//   * the commit byte logic assumes INCR addressing (or a single-beat burst), which is what
//     both masters emit; FIXED multi-beat writes handshake but are not a model of it;
//   * one clock domain: all timings are expressed in core cycles.

`ifndef SXRV_SOC_MEM_SV
`define SXRV_SOC_MEM_SV

// L2 timing oracle interface (verif/mem/dpi/sxrv_ramulator_dpi.cc). Only used in
// +mem_mode=ramu; in param mode none of these are ever called and the wrapper may be
// absent from the link.
import "DPI-C" function int  sxrv_ramu_init(input string config_path,
                                            input longint unsigned ratio_num,
                                            input longint unsigned ratio_den);
import "DPI-C" function void sxrv_ramu_tick();
import "DPI-C" function int  sxrv_ramu_send(input longint unsigned addr, input int req_type,
                                            input int unsigned tag);
import "DPI-C" function int  sxrv_ramu_poll(output int unsigned tag,
                                            output int unsigned is_write);
import "DPI-C" function void sxrv_ramu_stats(output longint unsigned n_rd,
                                             output longint unsigned n_wr,
                                             output longint unsigned n_ev,
                                             output longint unsigned avg_rd_lat_x100);
import "DPI-C" function void sxrv_ramu_finish();

module sxrv_soc_mem #(
    parameter int unsigned P0_DATA_W = 64,
    parameter int unsigned P0_ID_W   = 6,
    parameter int unsigned P1_DATA_W = 512,
    parameter int unsigned P1_ID_W   = 4,
    parameter int unsigned ADDR_W    = 64,
    parameter logic [63:0] BASE      = 64'h0000_0000_8000_0000,
    parameter int unsigned WORDS     = 1 << 21,
    // Kept for port-list compatibility; the tables below are sized for the worst case of the
    // run-time knobs instead.
    parameter int unsigned P0_RD_SLOTS = 1,
    parameter int unsigned P1_RD_SLOTS = 1
) (
    input  logic                   clk_i,
    input  logic                   rst_ni,
    input  logic [15:0]            lat_i,
    input  logic [4:0]             osd_i,
    input  logic [3:0]             bslots_i,
    // ------------------------------------------------------------------ port 0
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
    // ------------------------------------------------------------------ port 1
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
    input  logic                   pre_we_i,
    input  logic [ADDR_W-1:0]      pre_addr_i,
    input  logic [63:0]            pre_data_i,
    input  logic [ADDR_W-1:0]      peek_addr_i,
    output logic [63:0]            peek_data_o
);

  // ---------------------------------------------------------------------------
  // Configuration
  // ---------------------------------------------------------------------------
  localparam int unsigned RB_DEPTH  = 16;  // read bursts per port   (max +mem_osd)
  localparam int unsigned WC_DEPTH  = 8;   // write bursts per port  (max +mem_bslots)
  localparam int unsigned QD        = 48;  // shared pipe entries
  localparam int unsigned WFIFO     = 8;   // write-beat ingress FIFO depth per port
  localparam int unsigned CMF       = 8;   // commit FIFO entries (power of two)
  localparam int unsigned TXN       = 64;  // transaction window bytes
  localparam int unsigned TXN_SHIFT = 6;

  int unsigned cfg_lat, cfg_bw, cfg_turn, cfg_osd, cfg_bslots;
  bit          cfg_report;
  int          trace_fd;
  bit          cfg_ramu;          // +mem_mode=ramu: the Ramulator oracle times everything
  bit          cfg_spm;           // +mem_mode=spm: banked on-chip scratchpad timing
  int unsigned cfg_spm_lat = 2;   // +mem_spm_lat: fixed access latency, core cycles
  int unsigned cfg_spm_w   = 512; // +mem_spm_w:   bank width in bits (occupancy = 512/w cycles)
  int unsigned cfg_spm_nb  = 4;   // +mem_spm_nb:  bank count, windows interleave mod nb
  string       cfg_ramu_cfg;
  int unsigned cfg_ratio_num, cfg_ratio_den;

  initial begin
    int unsigned v;
    string       tf;
    cfg_lat    = int'(lat_i);
    cfg_osd    = int'(osd_i);
    cfg_bslots = int'(bslots_i);
    cfg_bw     = 64;
    cfg_turn   = 0;
    cfg_report = 1'b0;
    trace_fd   = 0;
    if ($value$plusargs("mem_lat=%d", v))    cfg_lat = v;
    if ($value$plusargs("mem_osd=%d", v))    cfg_osd = v;
    if ($value$plusargs("mem_bslots=%d", v)) cfg_bslots = v;
    if ($value$plusargs("mem_bw=%d", v))     cfg_bw = v;
    if ($value$plusargs("mem_turn=%d", v))   cfg_turn = v;
    if ($test$plusargs("mem_report"))        cfg_report = 1'b1;
    if ($value$plusargs("mem_trace=%s", tf)) trace_fd = $fopen(tf, "w");
    begin
      string mode, cfgfile;
      cfg_ramu = 1'b0;
      cfg_ramu_cfg = "";
      cfg_ratio_num = 2;
      cfg_ratio_den = 1;
      if ($value$plusargs("mem_mode=%s", mode) && (mode == "ramu")) cfg_ramu = 1'b1;
      if ($value$plusargs("mem_mode=%s", mode) && (mode == "spm"))  cfg_spm  = 1'b1;
      void'($value$plusargs("mem_spm_lat=%d", cfg_spm_lat));
      void'($value$plusargs("mem_spm_w=%d",   cfg_spm_w));
      void'($value$plusargs("mem_spm_nb=%d",  cfg_spm_nb));
      if (cfg_spm) begin
        if (cfg_spm_lat < 1 || cfg_spm_lat > 64)
          $fatal(1, "sxrv_soc_mem spm: mem_spm_lat %0d out of range 1..64", cfg_spm_lat);
        if (cfg_spm_nb < 1 || cfg_spm_nb > NBMAX)
          $fatal(1, "sxrv_soc_mem spm: mem_spm_nb %0d out of range 1..%0d", cfg_spm_nb, NBMAX);
        if (cfg_spm_w < 64)
          $fatal(1, "sxrv_soc_mem spm: mem_spm_w %0d below one word (64 bits)", cfg_spm_w);
      end
      if ($value$plusargs("mem_dram_cfg=%s", cfgfile)) cfg_ramu_cfg = cfgfile;
      if ($value$plusargs("mem_ratio_num=%d", v)) cfg_ratio_num = v;
      if ($value$plusargs("mem_ratio_den=%d", v)) cfg_ratio_den = v;
      if (cfg_ramu) begin
        if (cfg_ramu_cfg == "") cfg_ramu_cfg = "verif/mem/configs/ddr4_3200_1ch.yaml";
        if (sxrv_ramu_init(cfg_ramu_cfg, 64'(cfg_ratio_num), 64'(cfg_ratio_den)) != 0)
          $fatal(1, "sxrv_soc_mem: ramu init failed for config %0s", cfg_ramu_cfg);
      end
    end
    if (cfg_osd < 1)           cfg_osd = 1;
    if (cfg_osd > RB_DEPTH)    cfg_osd = RB_DEPTH;
    if (cfg_bslots < 1)        cfg_bslots = 1;
    if (cfg_bslots > WC_DEPTH) cfg_bslots = WC_DEPTH;
    if (cfg_bw < 1)            cfg_bw = 1;
    if (cfg_bw > 512)          cfg_bw = 512;
    if (cfg_ramu)
      $display("sxrv_soc_mem(layered): mode=ramu cfg=%0s ratio=%0d/%0d osd=%0d bslots=%0d",
               cfg_ramu_cfg, cfg_ratio_num, cfg_ratio_den, cfg_osd, cfg_bslots);
    else if (cfg_spm)
      $display("sxrv_soc_mem(layered): mode=spm lat=%0d width=%0d banks=%0d osd=%0d bslots=%0d",
               cfg_spm_lat, cfg_spm_w, cfg_spm_nb, cfg_osd, cfg_bslots);
    else
      $display("sxrv_soc_mem(layered): mode=param lat=%0d osd=%0d bslots=%0d bw=%0dB/cyc turn=%0d",
               cfg_lat, cfg_osd, cfg_bslots, cfg_bw, cfg_turn);
  end

  // ---------------------------------------------------------------------------
  // Shared data model
  // ---------------------------------------------------------------------------
  logic [63:0] words [WORDS];

  function automatic bit in_range(input logic [ADDR_W-1:0] a);
    return (a >= BASE) && (a < BASE + ADDR_W'(WORDS * 8));
  endfunction

  function automatic logic [63:0] word_at(input logic [ADDR_W-1:0] byte_addr);
    automatic logic [63:0] off = byte_addr - BASE;
    return words[int'(off >> 3)];
  endfunction

  logic [63:0] cyc_q;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) cyc_q <= 64'd0; else cyc_q <= cyc_q + 64'd1;
  end

  // Window count of a burst: the aligned TXN windows its byte range touches.
  function automatic logic [9:0] nwin_of(input logic [ADDR_W-1:0] base, input logic [7:0] len,
                                         input logic [2:0] size);
    automatic logic [63:0] nbytes, last;
    nbytes = (64'(len) + 64'd1) << size;
    last   = 64'(base) + nbytes - 64'd1;
    return 10'((last >> TXN_SHIFT) - (64'(base) >> TXN_SHIFT) + 64'd1);
  endfunction

  // ---------------------------------------------------------------------------
  // Pipe state (PENG owns). Ring is head/tail pointers only - no shared counter.
  // ---------------------------------------------------------------------------
  logic              q_valid  [QD];
  logic              q_port   [QD];
  logic              q_write  [QD];
  logic [ADDR_W-1:0] q_base   [QD];
  logic [7:0]        q_len    [QD];
  logic [2:0]        q_size   [QD];
  logic [9:0]        q_nwin   [QD];
  logic [9:0]        q_win    [QD];   // next window index within the burst
  logic [6:0]        q_prog   [QD];   // bytes already served in the current window
  logic [63:0]       q_ready  [QD];   // first eligible cycle
  logic [4:0]        q_slot   [QD];   // frontend ring position
  logic              q_turnpd [QD];   // turnaround penalty already charged
  int unsigned       q_head, q_tail;
  logic              pipe_dirwr;
  logic              pipe_virgin;
  int unsigned       turn_wait;
  logic [31:0]       rd_wm    [2];

  // write burst completion pulse: GPORT reads and latches per-context. In param mode the
  // pipe (PENG) produces it; in ramu mode the oracle driver does (all completion events
  // observed). Only one source is active per mode, so the mux is degenerate.
  logic              peng_wdone_valid, ora_wdone_valid;
  logic              peng_wdone_port,  ora_wdone_port;
  logic [4:0]        peng_wdone_slot,  ora_wdone_slot;
  logic              wdone_valid;
  logic              wdone_port;
  logic [4:0]        wdone_slot;
  // oracle-family modes (ramu, spm) share the out-of-order completion machinery:
  // per-window completion bitmaps, the c2 commit ring, level-based write release.
  wire cfg_oracle = cfg_ramu | cfg_spm;
  assign wdone_valid = cfg_oracle ? ora_wdone_valid : peng_wdone_valid;
  assign wdone_port  = cfg_oracle ? ora_wdone_port  : peng_wdone_port;
  assign wdone_slot  = cfg_oracle ? ora_wdone_slot  : peng_wdone_slot;

  // ---------------------------------------------------------------------------
  // Ramu-mode state (ORACLE owns). Reordering makes the L1 watermarks meaningless;
  // completion is tracked per window instead.
  // ---------------------------------------------------------------------------
  localparam int unsigned WMAX   = 64;    // max windows per burst (4 KiB, the page clip)
  localparam int unsigned CMF2   = 32;    // ramu commit ring entries (power of two)

  // SPM-mode state (the ORACLE process owns, alongside the ramu bookkeeping it reuses).
  // The scratchpad model: cfg_spm_nb banks interleaved at 64-byte window granularity,
  // each bank cfg_spm_w bits wide and pipelined. A window access occupies its bank for
  // occ = 512/width cycles (a narrower bank needs several cycles to stream one window)
  // and completes after cfg_spm_lat + occ - 1 cycles flat. In-order per bank by
  // construction (the next same-bank window cannot even be sent until the occupancy
  // clears); cross-bank send skews make completion order differ from emission order at
  // the burst level, which is what the shared oracle machinery exists for.
  localparam int unsigned NBMAX  = 32;    // maximum banks (+mem_spm_nb ceiling)
  localparam int unsigned SPX    = 64;    // in-flight window slots (never overflows: a
                                          // full array is send backpressure, not loss)
  logic              sp_valid [SPX];
  logic              sp_port  [SPX];
  logic              sp_wr    [SPX];
  logic [4:0]        sp_slot  [SPX];
  logic [7:0]        sp_win   [SPX];
  logic [6:0]        sp_tmr   [SPX];      // countdown to completion; 0 = mature
  int unsigned       spm_busy [NBMAX];    // bank occupied until this cycle count

  logic [63:0]       rb_wdone  [2][RB_DEPTH];  // per-window completion bitmap
  logic [9:0]        rb_sent   [2][RB_DEPTH];  // next window index to send to the oracle
  logic [7:0]        wc_sent   [2][WC_DEPTH];  // write windows sent (max 32)
  logic [7:0]        wc_cmpcnt [2][WC_DEPTH];  // write completion events observed
  logic              wc_allcmp [2][WC_DEPTH];  // all windows' events observed
  logic [9:0]        wc_nwin   [2][WC_DEPTH];  // window count, latched at AW accept
  logic [9:0]        wc_drcnt  [2][WC_DEPTH];  // windows drained into the array (PCM owns)
  // ramu commit ring: same payload as the L1 commit FIFO, produced in completion order
  logic              c2_port   [CMF2];
  logic [4:0]        c2_slot   [CMF2];
  logic [ADDR_W-1:0] c2_bbase  [CMF2];
  logic [7:0]        c2_len    [CMF2];
  logic [2:0]        c2_size   [CMF2];
  logic [ADDR_W-1:0] c2_wbase  [CMF2];
  logic [6:0]        c2_lo     [CMF2];
  logic [6:0]        c2_hi     [CMF2];
  int unsigned       c2_wr, c2_rd;
  logic              c2_wait   [CMF2];   // entry waits for its burst's nwin metadata

  function automatic int unsigned qcnt();
    return (q_tail >= q_head) ? (q_tail - q_head) : (QD - q_head + q_tail);
  endfunction

  // Commit FIFO: write windows retired by the pipe. Pointer-only ring; PENG owns cmf_wr and
  // the payload, PCM owns cmf_rd. Full/empty are computed from the two pointers.
  logic              cmf_valid  [CMF];
  logic              cmf_port   [CMF];
  logic [4:0]        cmf_slot   [CMF];
  logic [ADDR_W-1:0] cmf_bbase  [CMF];  // burst base address
  logic [7:0]        cmf_len    [CMF];
  logic [2:0]        cmf_size   [CMF];
  logic              cmf_err    [CMF];
  logic [ADDR_W-1:0] cmf_wbase  [CMF];  // window base address (TXN aligned)
  logic [6:0]        cmf_lo     [CMF];  // first byte within window
  logic [6:0]        cmf_hi     [CMF];  // last byte within window (inclusive)
  int unsigned       cmf_wr, cmf_rd;

  function automatic bit cmf_full();
    return ((cmf_wr + 1) % CMF) == cmf_rd;
  endfunction
  function automatic bit cmf_empty();
    return cmf_wr == cmf_rd;
  endfunction

  function automatic bit c2_empty();
    return c2_wr == c2_rd;
  endfunction
  function automatic bit c2_full();
    return ((c2_wr + 1) % CMF2) == c2_rd;
  endfunction

  // window geometry helper shared by both timing modes: [lo, hi] of window w within the
  // burst, TXN-aligned
  function automatic void win_bounds(input logic [63:0] bbase, input logic [7:0] len,
                                     input logic [2:0] size, input logic [9:0] w,
                                     output logic [63:0] wbase, output logic [6:0] lo,
                                     output logic [6:0] hi);
    automatic logic [63:0] bbytes, bend, wlo, whi;
    bbytes = (64'(len) + 64'd1) << size;
    bend   = bbase + bbytes - 64'd1;
    wbase  = ((bbase >> TXN_SHIFT) + 64'(w)) << TXN_SHIFT;
    wlo    = (bbase > wbase) ? bbase : wbase;
    whi    = ((wbase + TXN - 1) < bend) ? (wbase + TXN - 1) : bend;
    lo     = 7'(wlo - wbase);
    hi     = 7'(whi - wbase);
  endfunction

  // Statistics
  int unsigned stat_rd_txn, stat_wr_txn, stat_rd_bytes, stat_wr_bytes;
  int unsigned stat_pipe_busy, stat_pipe_latwait, stat_pipe_turn;
  int unsigned stat_cmbytes;

  // ---------------------------------------------------------------------------
  // Per-port state arrays (GPORT owns)
  // ---------------------------------------------------------------------------
  logic              rb_valid   [2][RB_DEPTH];
  logic [15:0]       rb_id      [2][RB_DEPTH];
  logic [ADDR_W-1:0] rb_addr    [2][RB_DEPTH];   // next beat address
  logic [7:0]        rb_len     [2][RB_DEPTH];
  logic              rb_done   [2][RB_DEPTH];  // emission finished, awaits ring-order retirement
  logic [2:0]        rb_size    [2][RB_DEPTH];
  logic [7:0]        rb_beat    [2][RB_DEPTH];
  logic              rb_err     [2][RB_DEPTH];
  logic [31:0]       rb_ordbase [2][RB_DEPTH];
  logic [9:0]        rb_nwin    [2][RB_DEPTH];
  int unsigned       rb_head    [2];
  int unsigned       rb_tail    [2];
  int unsigned       rb_cnt     [2];
  logic [31:0]       rd_ord_next [2];

  logic              wc_valid  [2][WC_DEPTH];
  logic [15:0]       wc_id     [2][WC_DEPTH];
  logic [ADDR_W-1:0] wc_base   [2][WC_DEPTH];
  logic [7:0]        wc_len    [2][WC_DEPTH];
  logic [2:0]        wc_size   [2][WC_DEPTH];
  logic              wc_err    [2][WC_DEPTH];
  logic [8:0]        wc_fill   [2][WC_DEPTH];    // beats received
  logic              wc_subreq [2][WC_DEPTH];    // data complete, wants pipe admission
  logic              wc_done   [2][WC_DEPTH];    // pipe completion observed
  logic              wc_bpush  [2][WC_DEPTH];    // B response queued
  int unsigned       wc_head   [2];
  int unsigned       wc_tail   [2];
  int unsigned       wc_cnt    [2];
  logic [511:0]      wd_data [2][WC_DEPTH][256];
  logic [63:0]       wd_strb [2][WC_DEPTH][256];
  logic [511:0]      wf_data [2][WFIFO];
  logic [63:0]       wf_strb [2][WFIFO];
  int unsigned       wf_wr   [2];
  int unsigned       wf_rd   [2];
  int unsigned       wf_cnt  [2];
  logic [15:0]       bq_id   [2][4];
  logic              bq_err  [2][4];
  int unsigned       bq_wr   [2];
  int unsigned       bq_rd   [2];
  int unsigned       bq_cnt  [2];

  // admission handshake pulse (PENG writes, GPORT reads)
  logic              wc_suback [2][WC_DEPTH];
  // Contexts release on level, not pulse: a burst is fully drained when its drain count
  // reaches its window count. This is exact under out-of-order completion (ramu mode) and
  // removes the pulse/latch same-edge race the one-shot wc_free mechanism had in param mode.

  // ---------------------------------------------------------------------------
  // Channel combinational outputs
  // ---------------------------------------------------------------------------
  logic [1:0]  ar_ready_c, aw_ready_c, w_ready_c;
  logic [1:0]  b_valid_c;
  logic        r_valid_c   [2];
  logic [15:0] r_id_c      [2];
  logic        r_last_c    [2];
  logic        r_err_c     [2];
  logic [4:0]  rslot_c     [2];

  always_comb begin
    for (int unsigned p = 0; p < 2; p++) begin
      ar_ready_c[p] = (rb_cnt[p] < cfg_osd) && (rb_cnt[p] < RB_DEPTH) &&
                      (cfg_oracle || (qcnt() < QD - 4));
      aw_ready_c[p] = (wc_cnt[p] < cfg_bslots) && (wc_cnt[p] < WC_DEPTH) && (bq_cnt[p] < 3);
      w_ready_c[p]  = (wf_cnt[p] < WFIFO - 1);
      b_valid_c[p]  = (bq_cnt[p] != 0);
    end
  end

  // R emission scan: the first slot in strict ring order whose next beat's window the pipe
  // has retired. Window completion is ordinal arithmetic against the per-port watermark.
  // Per-slot eligibility as continuous-assign-style dataflow, then a priority pick in ring
  // order. Factored this way because the monolithic scan showed stale-evaluation behaviour
  // under Verilator's static sensitivity analysis in the interleaved multi-burst case.
  logic        rb_elig  [2][RB_DEPTH];
  logic        commit_busy;
  assign commit_busy = cfg_oracle ? !c2_empty() : 1'b0;
  // Same-ID completion ordering. AXI requires that read data of same-ID transactions
  // return in AR order. A slot is blocked while any earlier slot in ring order with the
  // same ID is still active. In param mode this is a no-op: in-order completion already
  // makes eligibility monotone in ring order. In ramu mode it is the only thing standing
  // between FRFCFS reordering and a hard protocol violation.
  logic rb_idblk [2][RB_DEPTH];
  always_comb begin
    for (int unsigned p = 0; p < 2; p++) begin
      for (int unsigned i = 0; i < RB_DEPTH; i++) begin
        rb_idblk[p][i] = 1'b0;
        for (int unsigned k = 0; k < RB_DEPTH; k++) begin
          automatic int unsigned s;
          automatic bit earlier;
          s = (rb_head[p] + k) % RB_DEPTH;
          // positions strictly between the head and i in ring order, within the active count
          earlier = (int'(k) < rb_cnt[p]) && (s != i) &&
                    (((i + RB_DEPTH - rb_head[p]) % RB_DEPTH) >
                     ((s + RB_DEPTH - rb_head[p]) % RB_DEPTH));
          if (earlier && rb_valid[p][s] && (rb_id[p][s] == rb_id[p][i]))
            rb_idblk[p][i] = 1'b1;
        end
      end
    end
  end
  always_comb begin
    for (int unsigned p = 0; p < 2; p++) begin
      for (int unsigned i = 0; i < RB_DEPTH; i++) begin
        automatic logic [63:0] bbase, cur_win;
        automatic logic [31:0] done_in_burst;
        bbase = 64'(rb_addr[p][i]) - ((64'(rb_beat[p][i])) << rb_size[p][i]);
        cur_win = (64'(rb_addr[p][i]) >> TXN_SHIFT) - (bbase >> TXN_SHIFT);
        done_in_burst = rd_wm[p] - rb_ordbase[p][i];
        if (cfg_oracle)
          rb_elig[p][i] = rb_valid[p][i] && !rb_done[p][i] &&
                          rb_wdone[p][i][int'(cur_win[5:0])] &&
                          !commit_busy && !rb_idblk[p][i];
        else
          rb_elig[p][i] = rb_valid[p][i] && !rb_done[p][i] &&
                          (rd_wm[p] >= rb_ordbase[p][i]) &&
                          (cur_win < 64'(done_in_burst)) && !rb_idblk[p][i];
      end
    end
  end
  always_comb begin
    for (int unsigned p = 0; p < 2; p++) begin
      automatic bit found;
      found = 1'b0;
      r_valid_c[p] = 1'b0;
      rslot_c[p]   = '0;
      r_id_c[p]    = '0;
      r_last_c[p]  = 1'b0;
      r_err_c[p]   = 1'b0;
      for (int unsigned k = 0; k < RB_DEPTH; k++) begin
        automatic int unsigned s;
        s = (rb_head[p] + k) % RB_DEPTH;
        if (!found && (int'(k) < rb_cnt[p]) && rb_elig[p][s]) begin
          found        = 1'b1;
          r_valid_c[p] = 1'b1;
          rslot_c[p]   = 5'(s);
          r_id_c[p]    = rb_id[p][s];
          r_last_c[p]  = (rb_beat[p][s] == rb_len[p][s]);
          r_err_c[p]   = rb_err[p][s];
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // PENG: pipe admission and service
  // ---------------------------------------------------------------------------
  logic ar_fire [2];
  assign ar_fire[0] = p0_ar_valid && ar_ready_c[0];
  assign ar_fire[1] = p1_ar_valid && ar_ready_c[1];

  int unsigned adm_rr_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      q_head <= 0; q_tail <= 0;
      adm_rr_q <= 0;
      pipe_dirwr <= 1'b0; pipe_virgin <= 1'b1; turn_wait <= 0;
      for (int unsigned i = 0; i < QD; i++) begin
        q_valid[i] <= 1'b0; q_port[i] <= 1'b0; q_write[i] <= 1'b0; q_base[i] <= '0;
        q_len[i] <= '0; q_size[i] <= '0; q_nwin[i] <= '0; q_win[i] <= '0; q_prog[i] <= '0;
        q_ready[i] <= '0; q_slot[i] <= '0; q_turnpd[i] <= 1'b0;
      end
      rd_wm[0] <= '0; rd_wm[1] <= '0;
      cmf_wr <= 0;
      for (int unsigned i = 0; i < CMF; i++) cmf_valid[i] <= 1'b0;
      peng_wdone_valid <= 1'b0; peng_wdone_port <= 1'b0; peng_wdone_slot <= '0;
      for (int unsigned p = 0; p < 2; p++)
        for (int unsigned s = 0; s < WC_DEPTH; s++) wc_suback[p][s] <= 1'b0;
      stat_rd_txn <= 0; stat_wr_txn <= 0; stat_rd_bytes <= 0; stat_wr_bytes <= 0;
      stat_pipe_busy <= 0; stat_pipe_latwait <= 0; stat_pipe_turn <= 0;
    end else begin
      automatic logic [31:0] rdwm_d [2];
      automatic bit          head_pop, pushed;
      automatic int unsigned wt;
      automatic bit          wpush;
      automatic int unsigned wp, ws;
      rdwm_d[0] = 32'd0; rdwm_d[1] = 32'd0;
      head_pop  = 1'b0;
      pushed    = 1'b0;
      wt        = q_tail;

      peng_wdone_valid <= 1'b0;
      for (int unsigned p = 0; p < 2; p++)
        for (int unsigned s = 0; s < WC_DEPTH; s++) wc_suback[p][s] <= 1'b0;

      // ------------------------------------------------------------ service the head burst
      if (cfg_oracle) begin
        // the oracle owns all timing; the pipe sits empty
      end else if (turn_wait != 0) begin
        turn_wait      <= turn_wait - 1;
        stat_pipe_turn <= stat_pipe_turn + 1;
      end else if (q_valid[q_head]) begin
        if (cyc_q < q_ready[q_head]) begin
          stat_pipe_latwait <= stat_pipe_latwait + 1;
        end else if (!pipe_virgin && (pipe_dirwr != q_write[q_head]) && !q_turnpd[q_head]) begin
          if (cfg_turn == 0) begin
            q_turnpd[q_head] <= 1'b1;
          end else begin
            turn_wait        <= cfg_turn - 1;
            q_turnpd[q_head] <= 1'b1;
            stat_pipe_turn   <= stat_pipe_turn + 1;
          end
        end else if (q_write[q_head] && cmf_full()) begin
          // write window completions need a commit-FIFO entry; the pipe stalls rather than
          // dropping one. The FIFO drains one window per cycle and produces at most one per
          // cycle, so this is a correctness backstop, not an operating point.
        end else begin
          automatic int unsigned budget;
          automatic bit          burst_done;
          automatic logic [9:0]  cw;
          automatic logic [6:0]  cprog;
          budget     = int'(cfg_bw);
          burst_done = 1'b0;
          cw         = q_win[q_head];
          cprog      = q_prog[q_head];
          stat_pipe_busy <= stat_pipe_busy + 1;
          for (int unsigned it = 0; it < 8; it++) begin
            if ((budget != 0) && !burst_done) begin
              automatic logic [63:0]  bbytes, bstart, bend, wbase, wlo, whi;
              automatic int unsigned  need, take;
              bbytes = (64'(q_len[q_head]) + 64'd1) << q_size[q_head];
              bstart = 64'(q_base[q_head]);
              bend   = bstart + bbytes - 64'd1;
              wbase  = ((bstart >> TXN_SHIFT) + 64'(cw)) << TXN_SHIFT;
              wlo    = (bstart > wbase) ? bstart : wbase;
              whi    = ((wbase + TXN - 1) < bend) ? (wbase + TXN - 1) : bend;
              need   = int'(whi - wlo + 64'd1) - int'(cprog);
              take   = (need < budget) ? need : budget;
              budget = budget - take;
              if (take == need) begin
                if (q_write[q_head]) begin
                  stat_wr_bytes <= stat_wr_bytes + int'(whi - wlo + 64'd1);
                  if (!cmf_full()) begin
                    cmf_valid[cmf_wr]  <= 1'b1;
                    cmf_port[cmf_wr]   <= q_port[q_head];
                    cmf_slot[cmf_wr]   <= q_slot[q_head];
                    cmf_bbase[cmf_wr]  <= q_base[q_head];
                    cmf_len[cmf_wr]    <= q_len[q_head];
                    cmf_size[cmf_wr]   <= q_size[q_head];
                    cmf_err[cmf_wr]    <= 1'b0;  // commit drop is range-checked in PCM
                    cmf_wbase[cmf_wr]  <= ADDR_W'(wbase);
                    // the low offset is where the burst starts within the window,
                    // full stop. Progress bytes were already served - they are inside
                    // [lo, hi], not before it. (bw < TXN bug: the first bytes of every
                    // multi-cycle window were dropped at commit.)
                    cmf_lo[cmf_wr]     <= 7'(wlo - wbase);
                    cmf_hi[cmf_wr]     <= 7'(whi - wbase);
                    cmf_wr             <= (cmf_wr + 1) % CMF;
                  end
                  // one write window per cycle: keeps the commit FIFO and the array write
                  // port single-entry, at no cost to the measured bandwidth for bw <= 64.
                  budget = 0;
                end else begin
                  rdwm_d[q_port[q_head]] = rdwm_d[q_port[q_head]] + 32'd1;
                  stat_rd_bytes <= stat_rd_bytes + int'(whi - wlo + 64'd1);
                end
                cprog = 7'd0;
                if (cw == q_nwin[q_head] - 10'd1) begin
                  burst_done = 1'b1;
                end else begin
                  cw = cw + 10'd1;
                end
              end else begin
                cprog = 7'(int'(cprog) + take);
                budget = 0;
              end
            end
          end
          pipe_dirwr  <= q_write[q_head];
          pipe_virgin <= 1'b0;
          q_win[q_head]  <= cw;
          q_prog[q_head] <= cprog;
          if (burst_done) begin
            q_valid[q_head] <= 1'b0;
            head_pop = 1'b1;
            if (q_write[q_head]) begin
              stat_wr_txn <= stat_wr_txn + 1;
              peng_wdone_valid <= 1'b1;
              peng_wdone_port  <= q_port[q_head];
              peng_wdone_slot  <= q_slot[q_head];
            end else begin
              stat_rd_txn <= stat_rd_txn + 1;
            end
            if (trace_fd != 0)
              $fwrite(trace_fd, "%0d %0d %0s %h %0d\n", cyc_q, q_port[q_head],
                      q_write[q_head] ? "W" : "R", q_base[q_head], q_nwin[q_head]);
          end
        end
      end

      // ------------------------------------------------------------ admission, at most two
      // pushes: one write completion and one AR fire per cycle. The two cases are independent
      // because AR acceptance is what it is - a fired AR must be pushed this very edge, so
      // writes cannot crowd it out. Writes scan each port's ring in order for the oldest
      // data-complete unsubmitted context; a context acknowledged this same edge is excluded.
      wpush = 1'b0; wp = 0; ws = 0;
      for (int unsigned k = 0; k < 2 && !wpush && !cfg_oracle; k++) begin
        automatic int unsigned p;
        p = (adm_rr_q + k) % 2;
        for (int unsigned j = 0; j < WC_DEPTH && !wpush; j++) begin
          automatic int unsigned s;
          s = (wc_head[p] + j) % WC_DEPTH;
          if ((j < wc_cnt[p]) && wc_valid[p][s] && wc_subreq[p][s] && !wc_suback[p][s] &&
              (qcnt() < QD - 4)) begin
            wpush = 1'b1; wp = p; ws = s;
          end
        end
      end
      if (wpush) begin
        q_valid[wt]  <= 1'b1;
        q_port[wt]   <= logic'(wp);
        q_write[wt]  <= 1'b1;
        q_base[wt]   <= wc_base[wp][ws];
        q_len[wt]    <= wc_len[wp][ws];
        q_size[wt]   <= wc_size[wp][ws];
        q_nwin[wt]   <= nwin_of(wc_base[wp][ws], wc_len[wp][ws], wc_size[wp][ws]);
        q_win[wt]    <= 10'd0;
        q_prog[wt]   <= 7'd0;
        q_ready[wt]  <= cyc_q + 64'(cfg_lat);
        q_slot[wt]   <= 5'(ws);
        q_turnpd[wt] <= 1'b0;
        wc_suback[wp][ws] <= 1'b1;
        adm_rr_q <= (wp + 1) % 2;
        wt       = (wt + 1) % QD;
        pushed   = 1'b1;
      end
      // reads: a fired AR must be pushed this same edge or the burst is lost. Both ports can
      // fire in the same cycle, so each port pushes independently; the port order here is the
      // tie-break for same-cycle arrivals, arbitrary but consistent.
      for (int unsigned p = 0; p < 2; p++) begin
        if (ar_fire[p] && !cfg_oracle) begin
          automatic logic [ADDR_W-1:0] a;
          automatic logic [7:0]        l;
          automatic logic [2:0]        z;
          a  = (p == 0) ? p0_ar_addr  : p1_ar_addr;
          l  = (p == 0) ? p0_ar_len   : p1_ar_len;
          z  = (p == 0) ? p0_ar_size  : p1_ar_size;
          q_valid[wt]  <= 1'b1;
          q_port[wt]   <= logic'(p);
          q_write[wt]  <= 1'b0;
          q_base[wt]   <= a;
          q_len[wt]    <= l;
          q_size[wt]   <= z;
          q_nwin[wt]   <= nwin_of(a, l, z);
          q_win[wt]    <= 10'd0;
          q_prog[wt]   <= 7'd0;
          q_ready[wt]  <= cyc_q + 64'(cfg_lat);
          q_slot[wt]   <= 5'(rb_tail[p]);   // the slot GPORT fills this same edge
          q_turnpd[wt] <= 1'b0;
          wt     = (wt + 1) % QD;
          pushed = 1'b1;
        end
      end
      if (pushed) q_tail <= wt;
      if (head_pop) q_head <= (q_head + 1) % QD;

      rd_wm[0] <= rd_wm[0] + rdwm_d[0];
      rd_wm[1] <= rd_wm[1] + rdwm_d[1];
    end
  end

  // ---------------------------------------------------------------------------
  // ORACLE: the Ramulator DPI driver, active only in ramu mode. One process owns every
  // piece of oracle-facing state: send cursors, completion bitmaps, the commit ring
  // producer side, and the write burst-done pulses. Ordering inside the edge: tick the
  // oracle first, then poll the events the tick produced, then send new windows, so a
  // window can never complete before the edge after the one it was sent on.
  // ---------------------------------------------------------------------------
  logic [ADDR_W-1:0] ora_rb_base [2][RB_DEPTH];
  logic [7:0]        ora_rb_len  [2][RB_DEPTH];
  logic [2:0]        ora_rb_size [2][RB_DEPTH];
  logic [9:0]        ora_rb_nwin [2][RB_DEPTH];

  function automatic int unsigned ora_tag(input int unsigned port, input bit wr,
                                          input int unsigned slot, input int unsigned win);
    return (port << 31) | (int'(wr) << 30) | (slot << 8) | win;
  endfunction

  int unsigned ora_rr_q;
  int unsigned stat_ora_rd, stat_ora_wr, stat_ora_ev, stat_ora_retry;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ora_rr_q <= 0;
      c2_wr    <= 0;
      ora_wdone_valid <= 1'b0; ora_wdone_port <= 1'b0; ora_wdone_slot <= '0;
      stat_ora_rd <= 0; stat_ora_wr <= 0; stat_ora_ev <= 0; stat_ora_retry <= 0;
      for (int unsigned i = 0; i < SPX; i++) sp_valid[i] <= 1'b0;
      for (int unsigned b = 0; b < NBMAX; b++) spm_busy[b] <= 0;
      for (int unsigned pp = 0; pp < 2; pp++) begin
        for (int unsigned i = 0; i < RB_DEPTH; i++) begin
          rb_wdone[pp][i] <= '0;
          rb_sent[pp][i]  <= '0;
          ora_rb_base[pp][i] <= '0; ora_rb_len[pp][i] <= '0;
          ora_rb_size[pp][i] <= '0; ora_rb_nwin[pp][i] <= '0;
        end
        for (int unsigned i = 0; i < WC_DEPTH; i++) begin
          wc_sent[pp][i]   <= '0;
          wc_cmpcnt[pp][i] <= '0;
          wc_allcmp[pp][i] <= 1'b0;
        end
      end
    end else if (cfg_oracle) begin
      automatic int unsigned ev_tag, ev_wr;
      automatic int unsigned c2push;
      automatic bit          sent_rd, sent_wr;
      automatic int unsigned c2w_local;
      automatic int unsigned ev_cnt_local;
      automatic logic [9:0]  cmpcnt_d [2][WC_DEPTH];
      automatic bit          cmpcnt_upd [2][WC_DEPTH];
      // SPM transaction-locals: the send paths may take several decisions in one cycle
      // (write scan then read scan) that must see each other's bank allocations, so the
      // occupancy table is shadowed blocking-locally and committed once per edge.
      automatic int unsigned busyw [NBMAX];
      automatic bit          freefound;
      automatic int unsigned freeidx;
      automatic int unsigned bankno;
      automatic int unsigned occ;
      automatic bit          sok;
      automatic bit          spv [SPX];   // blocking shadow of sp_valid within the edge
      // unified per-event decode: both the ramu DPI poll and the SPM maturity scan feed
      // these, then share one processing body (commit-ring push, bitmap, cmpcnt).
      automatic int unsigned ep, eslot, ewin;
      automatic bit          ewr, evalid;

      ora_wdone_valid <= 1'b0;
      sent_rd = 1'b0; sent_wr = 1'b0;
      for (int unsigned b = 0; b < NBMAX; b++) busyw[b] = spm_busy[b];
      for (int unsigned i = 0; i < SPX; i++) spv[i] = sp_valid[i];
      occ = 1;
      if (cfg_spm_w != 0) begin
        occ = (512 + int'(cfg_spm_w) - 1) / int'(cfg_spm_w);
        if (occ < 1) occ = 1;
      end

      // ---- latch read burst geometry and clear completion state when an AR is accepted
      for (int unsigned pp = 0; pp < 2; pp++) begin
        if (ar_fire[pp]) begin
          automatic int unsigned sl;
          sl = rb_tail[pp];
          ora_rb_base[pp][sl] <= (pp == 0) ? p0_ar_addr : p1_ar_addr;
          ora_rb_len[pp][sl]  <= (pp == 0) ? p0_ar_len  : p1_ar_len;
          ora_rb_size[pp][sl] <= (pp == 0) ? p0_ar_size : p1_ar_size;
          ora_rb_nwin[pp][sl] <= nwin_of((pp == 0) ? p0_ar_addr : p1_ar_addr,
                                         (pp == 0) ? p0_ar_len  : p1_ar_len,
                                         (pp == 0) ? p0_ar_size : p1_ar_size);
          rb_wdone[pp][sl]    <= '0;
          rb_sent[pp][sl]     <= '0;
          if (nwin_of((pp == 0) ? p0_ar_addr : p1_ar_addr,
                      (pp == 0) ? p0_ar_len  : p1_ar_len,
                      (pp == 0) ? p0_ar_size : p1_ar_size) > 10'(WMAX))
            $fatal(1, "sxrv_soc_mem ramu: read burst of %0d windows exceeds WMAX=%0d",
                   int'(nwin_of((pp == 0) ? p0_ar_addr : p1_ar_addr,
                                (pp == 0) ? p0_ar_len  : p1_ar_len,
                                (pp == 0) ? p0_ar_size : p1_ar_size)), WMAX);
        end
      end
      // write contexts reset their send/completion cursors at AW accept
      for (int unsigned pp = 0; pp < 2; pp++) begin
        automatic bit awf;
        awf = (pp == 0) ? (p0_aw_valid && aw_ready_c[0]) : (p1_aw_valid && aw_ready_c[1]);
        if (awf) begin
          automatic int unsigned sl;
          sl = wc_tail[pp];
          wc_sent[pp][sl]   <= '0;
          wc_cmpcnt[pp][sl] <= '0;
          wc_allcmp[pp][sl] <= 1'b0;
          if (nwin_of((pp == 0) ? p0_aw_addr : p1_aw_addr,
                      (pp == 0) ? p0_aw_len  : p1_aw_len,
                      (pp == 0) ? p0_aw_size : p1_aw_size) > 10'(WMAX))
            $fatal(1, "sxrv_soc_mem ramu: write burst exceeds WMAX=%0d", WMAX);
        end
      end

      // ---- 1. tick the timing engine. Ramu: exact rate conversion lives in the
      // wrapper. SPM: every in-flight window counts down; entries mature in place and
      // wait for the scan below — a completion delayed by a full commit ring is the
      // same event one cycle later, which the reordering machinery already tolerates.
      if (cfg_ramu) sxrv_ramu_tick();
      if (cfg_spm) begin
        for (int unsigned i = 0; i < SPX; i++)
          if (sp_valid[i] && (sp_tmr[i] != 0)) sp_tmr[i] <= sp_tmr[i] - 7'd1;
      end

      // ---- 2. poll completion events; the wrapper holds its own queue, so events are
      // only consumed when the commit ring has room for a potential write entry. At most
      // two per cycle: the drain is one per cycle and the ring smooths the rest.
      // per-edge accumulators: several events in one cycle can target the same write
      // context (adjacent windows completing back-to-back), and each must count. Blocking
      // locals carry the running count through the loop; the state updates once per edge.
      c2w_local  = c2_wr;
      ev_cnt_local = 0;
      for (int unsigned pp = 0; pp < 2; pp++)
        for (int unsigned i = 0; i < WC_DEPTH; i++) begin
          cmpcnt_d[pp][i]   = {2'b00, wc_cmpcnt[pp][i]};
          cmpcnt_upd[pp][i] = 1'b0;
        end
      for (int unsigned it = 0; it < 2; it++) begin
        if (((c2w_local + 1) % CMF2) != c2_rd) begin
          // unified event source: ramu polls the DPI wrapper queue; spm scans its
          // in-flight array for a mature entry. An unconsumed SPM entry stays mature
          // and is retried next cycle — events are held state, not pulses, so a full
          // commit ring backpressures completion without loss and without any need
          // for send-side ring-space gating.
          evalid = 1'b0; ep = 0; eslot = 0; ewin = 0; ewr = 1'b0;
          if (cfg_ramu) begin
            if (sxrv_ramu_poll(ev_tag, ev_wr) != 0) begin
              evalid = 1'b1;
              ep    = (ev_tag >> 31) & 1;
              eslot = (ev_tag >> 8) & 31;
              ewin  = ev_tag & 255;
              ewr   = (ev_wr != 0);
            end
          end else begin
            for (int unsigned i = 0; i < SPX; i++) begin
              if (!evalid && spv[i] && (sp_tmr[i] == 0)) begin
                evalid = 1'b1;
                ep     = int'(sp_port[i]);
                eslot  = int'(sp_slot[i]);
                ewin   = int'(sp_win[i]);
                ewr    = sp_wr[i];
                spv[i]        = 1'b0;
                sp_valid[i] <= 1'b0;
              end
            end
          end
          if (evalid) begin
          ev_cnt_local = ev_cnt_local + 1;
          if (!ewr) begin
            rb_wdone[ep][eslot][ewin] <= 1'b1;
          end else begin
            automatic logic [63:0] wb;
            automatic logic [6:0]  lo, hi;
            win_bounds(64'(wc_base[ep][eslot]), wc_len[ep][eslot], wc_size[ep][eslot],
                       10'(ewin), wb, lo, hi);
            c2_port[c2w_local]  <= logic'(ep);
            c2_slot[c2w_local]  <= 5'(eslot);
            c2_bbase[c2w_local] <= wc_base[ep][eslot];
            c2_len[c2w_local]   <= wc_len[ep][eslot];
            c2_size[c2w_local]  <= wc_size[ep][eslot];
            c2_wbase[c2w_local] <= ADDR_W'(wb);
            c2_lo[c2w_local]    <= lo;
            c2_hi[c2w_local]    <= hi;
            c2w_local           = (c2w_local + 1) % CMF2;
            cmpcnt_d[ep][eslot]   = cmpcnt_d[ep][eslot] + 10'd1;
            cmpcnt_upd[ep][eslot] = 1'b1;
            if (cmpcnt_d[ep][eslot] == 10'(wc_nwin[ep][eslot])) begin
              wc_allcmp[ep][eslot] <= 1'b1;
              ora_wdone_valid <= 1'b1;
              ora_wdone_port  <= logic'(ep);
              ora_wdone_slot  <= 5'(eslot);
            end
          end
          if (trace_fd != 0) begin
            $fwrite(trace_fd, "%0d %0d %0s tag%0d win%0d\n", cyc_q, ep,
                    ewr ? "W" : "R", eslot, ewin);
            $fflush(trace_fd);
          end
          end
        end
      end
      c2_wr <= c2w_local;
      stat_ora_ev <= stat_ora_ev + ev_cnt_local;
      for (int unsigned pp = 0; pp < 2; pp++)
        for (int unsigned i = 0; i < WC_DEPTH; i++)
          if (cmpcnt_upd[pp][i]) wc_cmpcnt[pp][i] <= cmpcnt_d[pp][i][7:0];
      for (int unsigned b = 0; b < NBMAX; b++) spm_busy[b] <= busyw[b];

      // ---- 3. send new windows. One read and one write per cycle at most; the oracle's
      // own backpressure (send returning 0) holds the cursor, nothing is lost.
      // Writes first: they unblock B responses and context recycling.
      for (int unsigned k = 0; k < 2 && !sent_wr; k++) begin
        automatic int unsigned pp;
        pp = (ora_rr_q + k) % 2;
        for (int unsigned j = 0; j < WC_DEPTH && !sent_wr; j++) begin
          automatic int unsigned sl;
          sl = (wc_head[pp] + j) % WC_DEPTH;
          if ((j < wc_cnt[pp]) && wc_valid[pp][sl] &&
              (int'(wc_fill[pp][sl]) == int'(wc_len[pp][sl]) + 1) &&
              (int'(wc_sent[pp][sl]) < int'(wc_nwin[pp][sl]))) begin
            automatic logic [63:0] wb;
            automatic logic [6:0]  lo, hi;
            win_bounds(64'(wc_base[pp][sl]), wc_len[pp][sl], wc_size[pp][sl],
                       10'(int'(wc_sent[pp][sl])), wb, lo, hi);
            sok = 1'b0;
            if (cfg_ramu) begin
              sok = (sxrv_ramu_send(64'(wb), 1, ora_tag(pp, 1'b1, sl, int'(wc_sent[pp][sl]))) != 0);
            end else begin
              bankno = int'((wb >> TXN_SHIFT) % 64'(cfg_spm_nb));
              freefound = 1'b0; freeidx = 0;
              for (int unsigned i = 0; i < SPX; i++)
                if (!freefound && !spv[i]) begin freefound = 1'b1; freeidx = i; end
              if ((busyw[bankno] <= int'(cyc_q)) && freefound) begin
                sok = 1'b1;
                sp_valid[freeidx] <= 1'b1;
                spv[freeidx]      = 1'b1;
                sp_port[freeidx]  <= logic'(pp);
                sp_wr[freeidx]    <= 1'b1;
                sp_slot[freeidx]  <= 5'(sl);
                sp_win[freeidx]   <= 8'(int'(wc_sent[pp][sl]));
                sp_tmr[freeidx]   <= 7'(cfg_spm_lat + occ - 1);
                busyw[bankno]     = int'(cyc_q) + occ;
              end
            end
            if (sok) begin
              wc_sent[pp][sl] <= wc_sent[pp][sl] + 8'd1;
              stat_ora_wr     <= stat_ora_wr + 1;
              sent_wr         = 1'b1;
              ora_rr_q        <= (pp + 1) % 2;
              if (trace_fd != 0) begin
                $fwrite(trace_fd, "%0d %0d SEND-W s%0d win%0d addr=%h\n", cyc_q, pp, sl,
                        int'(wc_sent[pp][sl]), wb);
                $fflush(trace_fd);
              end
            end else begin
              stat_ora_retry <= stat_ora_retry + 1;
              sent_wr = 1'b1;   // buffer full: stop scanning, retry next cycle
            end
          end
        end
      end
      for (int unsigned k = 0; k < 2 && !sent_rd; k++) begin
        automatic int unsigned pp;
        pp = (ora_rr_q + k) % 2;
        for (int unsigned j = 0; j < RB_DEPTH && !sent_rd; j++) begin
          automatic int unsigned sl;
          sl = (rb_head[pp] + j) % RB_DEPTH;
          if ((j < rb_cnt[pp]) && rb_valid[pp][sl] &&
              (int'(rb_sent[pp][sl]) < int'(ora_rb_nwin[pp][sl]))) begin
            automatic logic [63:0] wb;
            automatic logic [6:0]  lo, hi;
            win_bounds(64'(ora_rb_base[pp][sl]), ora_rb_len[pp][sl], ora_rb_size[pp][sl],
                       10'(int'(rb_sent[pp][sl])), wb, lo, hi);
            sok = 1'b0;
            if (cfg_ramu) begin
              sok = (sxrv_ramu_send(64'(wb), 0, ora_tag(pp, 1'b0, sl, int'(rb_sent[pp][sl]))) != 0);
            end else begin
              bankno = int'((wb >> TXN_SHIFT) % 64'(cfg_spm_nb));
              freefound = 1'b0; freeidx = 0;
              for (int unsigned i = 0; i < SPX; i++)
                if (!freefound && !spv[i]) begin freefound = 1'b1; freeidx = i; end
              if ((busyw[bankno] <= int'(cyc_q)) && freefound) begin
                sok = 1'b1;
                sp_valid[freeidx] <= 1'b1;
                spv[freeidx]      = 1'b1;
                sp_port[freeidx]  <= logic'(pp);
                sp_wr[freeidx]    <= 1'b0;
                sp_slot[freeidx]  <= 5'(sl);
                sp_win[freeidx]   <= 8'(int'(rb_sent[pp][sl]));
                sp_tmr[freeidx]   <= 7'(cfg_spm_lat + occ - 1);
                busyw[bankno]     = int'(cyc_q) + occ;
              end
            end
            if (sok) begin
              rb_sent[pp][sl] <= rb_sent[pp][sl] + 10'd1;
              stat_ora_rd     <= stat_ora_rd + 1;
              sent_rd         = 1'b1;
              if (trace_fd != 0) begin
                $fwrite(trace_fd, "%0d %0d SEND-R s%0d win%0d addr=%h\n", cyc_q, pp, sl,
                        int'(rb_sent[pp][sl]), wb);
                $fflush(trace_fd);
              end
            end else begin
              stat_ora_retry <= stat_ora_retry + 1;
              sent_rd = 1'b1;
            end
          end
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // GPORT: per-port frontend
  // ---------------------------------------------------------------------------
  for (genvar gp = 0; gp < 2; gp++) begin : gport
    localparam int unsigned DW   = (gp == 0) ? P0_DATA_W : P1_DATA_W;
    localparam int unsigned IDW  = (gp == 0) ? P0_ID_W   : P1_ID_W;
    localparam int unsigned BB   = DW / 8;
    localparam int unsigned LOWB = $clog2(BB);

    logic [IDW-1:0]    ar_id_w, aw_id_w;
    logic [ADDR_W-1:0] ar_addr_w, aw_addr_w;
    logic [7:0]        ar_len_w, aw_len_w;
    logic [2:0]        ar_size_w, aw_size_w;
    logic [1:0]        ar_burst_w, aw_burst_w;
    logic              ar_valid_w, r_ready_w, aw_valid_w, w_valid_w, w_last_w, b_ready_w;
    logic [DW-1:0]     w_data_w;
    logic [DW/8-1:0]   w_strb_w;

    if (gp == 0) begin : gpt0
      assign ar_id_w = p0_ar_id;     assign ar_addr_w = p0_ar_addr;
      assign ar_len_w = p0_ar_len;   assign ar_size_w = p0_ar_size;
      assign ar_burst_w = p0_ar_burst; assign ar_valid_w = p0_ar_valid;
      assign p0_ar_ready = ar_ready_c[0];
      assign p0_r_id = IDW'(r_id_c[0]);
      assign p0_r_resp = r_err_c[0] ? 2'b10 : 2'b00;
      assign p0_r_last = r_last_c[0]; assign p0_r_valid = r_valid_c[0];
      assign r_ready_w = p0_r_ready;
      assign aw_id_w = p0_aw_id;     assign aw_addr_w = p0_aw_addr;
      assign aw_len_w = p0_aw_len;   assign aw_size_w = p0_aw_size;
      assign aw_burst_w = p0_aw_burst; assign aw_valid_w = p0_aw_valid;
      assign p0_aw_ready = aw_ready_c[0];
      assign w_data_w = p0_w_data;   assign w_strb_w = p0_w_strb;
      assign w_last_w = p0_w_last;   assign w_valid_w = p0_w_valid;
      assign p0_w_ready = w_ready_c[0];
      assign p0_b_id = IDW'(bq_id[0][bq_rd[0]]);
      assign p0_b_resp = bq_err[0][bq_rd[0]] ? 2'b10 : 2'b00;
      assign p0_b_valid = b_valid_c[0];
      assign b_ready_w = p0_b_ready;
    end else begin : gpt1
      assign ar_id_w = p1_ar_id;     assign ar_addr_w = p1_ar_addr;
      assign ar_len_w = p1_ar_len;   assign ar_size_w = p1_ar_size;
      assign ar_burst_w = p1_ar_burst; assign ar_valid_w = p1_ar_valid;
      assign p1_ar_ready = ar_ready_c[1];
      assign p1_r_id = IDW'(r_id_c[1]);
      assign p1_r_resp = r_err_c[1] ? 2'b10 : 2'b00;
      assign p1_r_last = r_last_c[1]; assign p1_r_valid = r_valid_c[1];
      assign r_ready_w = p1_r_ready;
      assign aw_id_w = p1_aw_id;     assign aw_addr_w = p1_aw_addr;
      assign aw_len_w = p1_aw_len;   assign aw_size_w = p1_aw_size;
      assign aw_burst_w = p1_aw_burst; assign aw_valid_w = p1_aw_valid;
      assign p1_aw_ready = aw_ready_c[1];
      assign w_data_w = p1_w_data;   assign w_strb_w = p1_w_strb;
      assign w_last_w = p1_w_last;   assign w_valid_w = p1_w_valid;
      assign p1_w_ready = w_ready_c[1];
      assign p1_b_id = IDW'(bq_id[1][bq_rd[1]]);
      assign p1_b_resp = bq_err[1][bq_rd[1]] ? 2'b10 : 2'b00;
      assign p1_b_valid = b_valid_c[1];
      assign b_ready_w = p1_b_ready;
    end

    // Beat data: the aligned bus window of the current beat address, straight out of the
    // array. Out-of-range beats return zero (the response is SLVERR either way).
    logic [ADDR_W-1:0] rbeat_addr, rbeat_win;
    assign rbeat_addr = rb_addr[gp][int'(rslot_c[gp])];
    assign rbeat_win  = (rbeat_addr >> LOWB) << LOWB;
    logic [DW-1:0]    r_data_w;
    for (genvar w = 0; w < DW/64; w++) begin : grd
      assign r_data_w[64*w +: 64] =
          in_range(rbeat_win + ADDR_W'(8*w)) ? word_at(rbeat_win + ADDR_W'(8*w)) : 64'h0;
    end
    if (gp == 0) assign p0_r_data = r_data_w;
    else         assign p1_r_data = r_data_w;

    logic r_fire, aw_fire_p, w_fire_p, b_fire_p;
    assign r_fire   = r_valid_c[gp] && r_ready_w;
    assign aw_fire_p = aw_valid_w && aw_ready_c[gp];
    assign w_fire_p  = w_valid_w  && w_ready_c[gp];
    assign b_fire_p  = b_valid_c[gp] && b_ready_w;

    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni) begin
        rb_head[gp] <= 0; rb_tail[gp] <= 0; rb_cnt[gp] <= 0;
        rd_ord_next[gp] <= '0;
        wc_head[gp] <= 0; wc_tail[gp] <= 0; wc_cnt[gp] <= 0;
        wf_wr[gp] <= 0; wf_rd[gp] <= 0; wf_cnt[gp] <= 0;
        bq_wr[gp] <= 0; bq_rd[gp] <= 0; bq_cnt[gp] <= 0;
        for (int unsigned i = 0; i < RB_DEPTH; i++) begin
          rb_valid[gp][i] <= 1'b0; rb_id[gp][i] <= '0; rb_addr[gp][i] <= '0;
          rb_done[gp][i]  <= 1'b0;
          rb_len[gp][i] <= '0; rb_size[gp][i] <= '0; rb_beat[gp][i] <= '0;
          rb_err[gp][i] <= 1'b0; rb_ordbase[gp][i] <= '0; rb_nwin[gp][i] <= '0;
        end
        for (int unsigned i = 0; i < WC_DEPTH; i++) begin
          wc_valid[gp][i] <= 1'b0; wc_id[gp][i] <= '0; wc_base[gp][i] <= '0;
          wc_len[gp][i] <= '0; wc_size[gp][i] <= '0; wc_err[gp][i] <= 1'b0;
          wc_fill[gp][i] <= '0; wc_subreq[gp][i] <= 1'b0; wc_done[gp][i] <= 1'b0;
          wc_bpush[gp][i] <= 1'b0;
        end
      end else begin
        // Counters are updated exactly once per cycle from coalesced deltas: several events
        // below can fire in the same cycle (accept + complete, push + pop).
        automatic int unsigned rb_cnt_d, wc_cnt_d, wf_cnt_d, bq_cnt_d;
        rb_cnt_d = 0; wc_cnt_d = 0; wf_cnt_d = 0; bq_cnt_d = 0;

        // ------------------------------------------------ AR acceptance
        if (ar_fire[gp]) begin
          automatic int unsigned s;
          automatic logic [9:0] nw;
          s  = rb_tail[gp];
          nw = nwin_of(ar_addr_w, ar_len_w, ar_size_w);
          rb_valid[gp][s]   <= 1'b1;
          rb_done[gp][s]    <= 1'b0;
          rb_id[gp][s]      <= 16'(ar_id_w);
          rb_addr[gp][s]    <= ar_addr_w;
          rb_len[gp][s]     <= ar_len_w;
          rb_size[gp][s]    <= ar_size_w;
          rb_beat[gp][s]    <= 8'd0;
          rb_err[gp][s]     <= !in_range(ar_addr_w) ||
                               ((ar_len_w != 8'd0) && (ar_burst_w != 2'b01));
          rb_ordbase[gp][s] <= rd_ord_next[gp];
          rb_nwin[gp][s]    <= nw;
          rd_ord_next[gp]   <= rd_ord_next[gp] + 32'(nw);
          rb_tail[gp]       <= (rb_tail[gp] + 1) % RB_DEPTH;
          rb_cnt_d          = rb_cnt_d + 1;
        end

        // ------------------------------------------------ R channel beats
        // The channel itself is the combinational scan: data/id/last are stable through
        // backpressure because the slot state advances only on a fire, and eligibility is
        // monotone in the watermark (windows never un-complete). Beat advance is the only
        // state the channel needs.
        if (r_fire) begin
          automatic int unsigned s;
          s = int'(rslot_c[gp]);
          if (rb_beat[gp][s] == rb_len[gp][s]) begin
            // A burst's emission is finished. In-order completion (param mode, and any
            // ramu-mode head completion) retires it in place; a completion ahead of the
            // ring order marks it done instead, and the retirement below frees it when
            // the position reaches the head. Positions therefore stay contiguous and the
            // FIFO accounting is exact under reordering.
            if (s == int'(rb_head[gp])) begin
              rb_valid[gp][s] <= 1'b0;
              rb_done[gp][s]  <= 1'b0;
              rb_head[gp]     <= (rb_head[gp] + 1) % RB_DEPTH;
              rb_cnt_d        = rb_cnt_d - 1;
            end else begin
              rb_done[gp][s] <= 1'b1;
            end
          end else begin
            rb_beat[gp][s] <= rb_beat[gp][s] + 8'd1;
            rb_addr[gp][s] <= rb_addr[gp][s] + ADDR_W'(64'd1 << rb_size[gp][s]);
          end
        end
        // ring-order retirement of bursts whose emission finished ahead of the head. At
        // most one per cycle; completions are rarer than beats, so this never binds.
        if (!(r_fire && (int'(rslot_c[gp]) == int'(rb_head[gp])) &&
              (rb_beat[gp][int'(rslot_c[gp])] == rb_len[gp][int'(rslot_c[gp])])) &&
            rb_valid[gp][rb_head[gp]] && rb_done[gp][rb_head[gp]]) begin
          rb_valid[gp][rb_head[gp]] <= 1'b0;
          rb_done[gp][rb_head[gp]]  <= 1'b0;
          rb_head[gp]               <= (rb_head[gp] + 1) % RB_DEPTH;
          rb_cnt_d                  = rb_cnt_d - 1;
        end

        // ------------------------------------------------ AW acceptance
        if (aw_fire_p) begin
          automatic int unsigned s;
          s = wc_tail[gp];
          wc_valid[gp][s]  <= 1'b1;
          wc_id[gp][s]     <= 16'(aw_id_w);
          wc_base[gp][s]   <= aw_addr_w;
          wc_len[gp][s]    <= aw_len_w;
          wc_size[gp][s]   <= aw_size_w;
          wc_err[gp][s]    <= !in_range(aw_addr_w) ||
                              ((aw_len_w != 8'd0) && (aw_burst_w != 2'b01));
          wc_fill[gp][s]   <= 9'd0;
          wc_subreq[gp][s] <= 1'b0;
          wc_done[gp][s]   <= 1'b0;
          wc_bpush[gp][s]  <= 1'b0;
          wc_nwin[gp][s]   <= nwin_of(aw_addr_w, aw_len_w, aw_size_w);
          wc_tail[gp]      <= (wc_tail[gp] + 1) % WC_DEPTH;
          wc_cnt_d         = wc_cnt_d + 1;
        end

        // ------------------------------------------------ W ingress FIFO push
        if (w_fire_p) begin
          wf_data[gp][wf_wr[gp]] <= 512'(w_data_w);
          wf_strb[gp][wf_wr[gp]] <= 64'(w_strb_w);
          wf_wr[gp]              <= (wf_wr[gp] + 1) % WFIFO;
          wf_cnt_d               = wf_cnt_d + 1;
        end

        // ------------------------------------------------ FIFO -> context transfer
        // One beat per cycle into the oldest not-yet-full context. Write data within a port
        // is strictly ordered across bursts, so the oldest unfilled context is the owner.
        if (wf_cnt[gp] != 0) begin
          automatic int unsigned s;
          automatic bit          found;
          found = 1'b0;
          s     = 0;
          for (int unsigned j = 0; j < WC_DEPTH; j++) begin
            automatic int unsigned idx;
            idx = (wc_head[gp] + j) % WC_DEPTH;
            if (!found && (j < wc_cnt[gp]) && wc_valid[gp][idx] &&
                (wc_fill[gp][idx] < 9'(wc_len[gp][idx]) + 9'd1)) begin
              s     = idx;
              found = 1'b1;
            end
          end
          if (found) begin
            automatic logic [8:0] fb;
            fb = 9'(wc_fill[gp][s]);
            wd_data[gp][s][fb] <= wf_data[gp][wf_rd[gp]];
            wd_strb[gp][s][fb] <= wf_strb[gp][wf_rd[gp]];
            wf_rd[gp]  <= (wf_rd[gp] + 1) % WFIFO;
            wf_cnt_d   = wf_cnt_d - 1;
            if (fb == 9'(wc_len[gp][s])) wc_subreq[gp][s] <= 1'b1;
            wc_fill[gp][s] <= fb + 9'd1;
          end
        end

        // ------------------------------------------------ pipe admission ack
        for (int unsigned s = 0; s < WC_DEPTH; s++)
          if (wc_suback[gp][s]) wc_subreq[gp][s] <= 1'b0;

        // ------------------------------------------------ pipe completion pulse
        if (wdone_valid && (wdone_port == logic'(gp))) begin
          wc_done[gp][int'(wdone_slot)] <= 1'b1;
        end

        // ------------------------------------------------ B response, strict ring order
        // The head context's burst is pipe-done: queue its response once. Responses are
        // emitted in AW order, which is always legal; the context itself is released only
        // when the commit FIFO has drained its last window (wc_free below), so the write
        // data the drain needs is never recycled early.
        if ((wc_cnt[gp] != 0) && wc_valid[gp][wc_head[gp]] && wc_done[gp][wc_head[gp]] &&
            !wc_bpush[gp][wc_head[gp]]) begin
          automatic int unsigned s;
          s = wc_head[gp];
          if (bq_cnt[gp] < 4) begin
            bq_id[gp][bq_wr[gp]]  <= wc_id[gp][s];
            bq_err[gp][bq_wr[gp]] <= wc_err[gp][s];
            bq_wr[gp]             <= (bq_wr[gp] + 1) % 4;
            bq_cnt_d              = bq_cnt_d + 1;
            wc_bpush[gp][s]       <= 1'b1;
          end
        end

        // ------------------------------------------------ context release
        // Level-based: the context retires when its B response is queued and every one of
        // its windows has drained into the array. Under out-of-order completion the last
        // window in burst order can drain first, so a positional test is wrong; the count
        // is exact in both modes. Correctness consequence: write data is never recycled
        // before the array holds it.
        if ((wc_cnt[gp] != 0) && wc_valid[gp][wc_head[gp]] && wc_bpush[gp][wc_head[gp]] &&
            (wc_drcnt[gp][wc_head[gp]] == wc_nwin[gp][wc_head[gp]]) &&
            (wc_nwin[gp][wc_head[gp]] != 0)) begin
          wc_valid[gp][wc_head[gp]] <= 1'b0;
          wc_head[gp]               <= (wc_head[gp] + 1) % WC_DEPTH;
          wc_cnt_d                  = wc_cnt_d - 1;
        end

        // ------------------------------------------------ B channel pop
        if (b_fire_p) begin
          bq_rd[gp]  <= (bq_rd[gp] + 1) % 4;
          bq_cnt_d   = bq_cnt_d - 1;
        end

        rb_cnt[gp] <= int'(rb_cnt[gp]) + rb_cnt_d;
        wc_cnt[gp] <= int'(wc_cnt[gp]) + wc_cnt_d;
        wf_cnt[gp] <= int'(wf_cnt[gp]) + wf_cnt_d;
        bq_cnt[gp] <= int'(bq_cnt[gp]) + bq_cnt_d;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // PCM/PPRE: the only writer of the array
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      cmf_rd <= 0;
      c2_rd  <= 0;
      stat_cmbytes <= 0;
      for (int unsigned p = 0; p < 2; p++)
        for (int unsigned s = 0; s < WC_DEPTH; s++) wc_drcnt[p][s] <= '0;
    end else begin
      // The back door and the commit drain are independent and fire in parallel. Serialising
      // them would let a burst of preloads starve the drain, and the write-before-read rule
      // of this model depends on the drain lag staying exactly one cycle: a write window
      // retires in the pipe at edge T, commits here at T+1, and the earliest read beat that
      // could observe it samples no earlier than the cycle after T+1. Any longer lag is
      // silently wrong, so the drain is unconditional. In ramu mode the same rule holds
      // against the oracle event ring, with the conservative commit_busy block on read
      // beats covering the incompletion window (see rb_elig).
      if (pre_we_i) begin
        words[int'((64'(pre_addr_i) - 64'(BASE)) >> 3)] <= pre_data_i;
      end
      // drain bookkeeping: reset the counter of a freshly accepted context. aw acceptance
      // is observable here through the same handshakes GPORT uses; the accepted slot is
      // the tail before increment.
      for (int unsigned pp = 0; pp < 2; pp++) begin
        automatic bit awf;
        awf = (pp == 0) ? (p0_aw_valid && aw_ready_c[0]) : (p1_aw_valid && aw_ready_c[1]);
        if (awf) wc_drcnt[pp][wc_tail[pp]] <= '0;
      end
      // the drain: one window per cycle, from whichever ring the mode feeds. The two rings
      // share payload shape exactly, so the loop selects once and the byte walk is common.
      begin
        automatic bit          dv;
        automatic int unsigned p, s;
        automatic logic [63:0] bbase, wbase;
        automatic logic [7:0]  dlen;
        automatic logic [2:0]  dsize;
        automatic logic [6:0]  dlo, dhi;
        dv = 1'b0; p = 0; s = 0;
        bbase = '0; wbase = '0; dlen = '0; dsize = '0; dlo = '0; dhi = '0;
        if (cfg_oracle) begin
          if (!c2_empty()) begin
            dv = 1'b1;
            p     = int'(c2_port[c2_rd]);
            s     = int'(c2_slot[c2_rd]);
            bbase = 64'(c2_bbase[c2_rd]);
            wbase = 64'(c2_wbase[c2_rd]);
            dlen  = c2_len[c2_rd];
            dsize = c2_size[c2_rd];
            dlo   = c2_lo[c2_rd];
            dhi   = c2_hi[c2_rd];
          end
        end else begin
          if (!cmf_empty() && cmf_valid[cmf_rd]) begin
            dv = 1'b1;
            p     = int'(cmf_port[cmf_rd]);
            s     = int'(cmf_slot[cmf_rd]);
            bbase = 64'(cmf_bbase[cmf_rd]);
            wbase = 64'(cmf_wbase[cmf_rd]);
            dlen  = cmf_len[cmf_rd];
            dsize = cmf_size[cmf_rd];
            dlo   = cmf_lo[cmf_rd];
            dhi   = cmf_hi[cmf_rd];
          end
        end
        if (dv) begin
          // byte loop over the committed window range; INCR addressing assumed (see header)
          automatic int unsigned busb;
          busb = (p == 0) ? (P0_DATA_W/8) : (P1_DATA_W/8);
          for (int unsigned bb = 0; bb < 64; bb++) begin
            if ((bb >= int'(dlo)) && (bb <= int'(dhi))) begin
              automatic logic [63:0] addr, rel, beat_base;
              automatic int unsigned bidx, pos, lsb;
              addr      = wbase + 64'(bb);
              rel       = addr - bbase;
              bidx      = int'(rel >> dsize);
              beat_base = bbase + (64'(bidx) << dsize);
              // the byte's position inside the bus lane the beat was carried on: narrow
              // beats sit at their aligned offset inside the bus window and never straddle
              pos  = int'((beat_base & 64'(busb - 1)) + (addr - beat_base));
              lsb  = pos % 8;
              if ((bidx < 256) && (pos < busb) && in_range(ADDR_W'(addr))) begin
                if (wd_strb[p][s][bidx][pos])
                  words[int'((addr - 64'(BASE)) >> 3)][8*lsb +: 8] <= wd_data[p][s][bidx][8*pos +: 8];
              end
            end
          end
          // one more window of this burst is in the array. The context releases itself
          // when the count reaches the burst's window count (GPORT, level-based).
          if (wc_drcnt[p][s] < 10'd1023) wc_drcnt[p][s] <= wc_drcnt[p][s] + 10'd1;
          if (cfg_oracle) c2_rd  <= (c2_rd + 1) % CMF2;
          else            cmf_rd <= (cmf_rd + 1) % CMF;
          stat_cmbytes <= stat_cmbytes + (int'(dhi) - int'(dlo) + 1);
        end
      end
    end
  end

  assign peek_data_o = in_range(peek_addr_i) ? word_at(peek_addr_i) : 64'h0;

  // synopsys translate_off
  initial begin
    for (int unsigned w = 0; w < WORDS; w++) words[w] = '0;
  end

  bit cfg_debug;
  initial cfg_debug = $test$plusargs("mem_debug");
  always_ff @(posedge clk_i) begin
    if (cfg_debug && (cyc_q % 64'd20000 == 64'd10000) && cfg_oracle) begin
      $display("memdbg cyc=%0d rb_cnt=%0d/%0d wc_cnt=%0d/%0d c2wr=%0d c2rd=%0d",
               cyc_q, rb_cnt[0], rb_cnt[1], wc_cnt[0], wc_cnt[1], c2_wr, c2_rd);
      for (int unsigned pp = 0; pp < 2; pp++) begin
        for (int unsigned i = 0; i < RB_DEPTH; i++) begin
          if (rb_valid[pp][i])
            $display("  rb p%0d s%0d id%0d beat%0d/%0d done%0d sent%0d/%0d wdone=%h elig%0d idblk%0d",
                     pp, i, rb_id[pp][i], rb_beat[pp][i], rb_len[pp][i], rb_done[pp][i],
                     rb_sent[pp][i], ora_rb_nwin[pp][i], rb_wdone[pp][i], rb_elig[pp][i],
                     rb_idblk[pp][i]);
        end
        for (int unsigned i = 0; i < WC_DEPTH; i++) begin
          if (wc_valid[pp][i])
            $display("  wc p%0d s%0d id%0d fill%0d/%0d done%0d bpush%0d sent%0d cmp%0d/%0d dr%0d base=%h len%0d sz%0d",
                     pp, i, wc_id[pp][i], wc_fill[pp][i], wc_len[pp][i], wc_done[pp][i],
                     wc_bpush[pp][i], wc_sent[pp][i], wc_cmpcnt[pp][i], wc_nwin[pp][i],
                     wc_drcnt[pp][i], wc_base[pp][i], wc_len[pp][i], wc_size[pp][i]);
        end
      end
    end
  end

  final begin
    if (cfg_report) begin
      $display("sxrv_soc_mem(layered) report: rd_txn=%0d wr_txn=%0d rd_bytes=%0d wr_bytes=%0d",
               stat_rd_txn, stat_wr_txn, stat_rd_bytes, stat_wr_bytes);
      $display("  pipe: busy=%0d latwait=%0d turn=%0d committed_bytes=%0d",
               stat_pipe_busy, stat_pipe_latwait, stat_pipe_turn, stat_cmbytes);
      if (cfg_ramu) begin
        automatic longint unsigned nrd, nwr, nev, avglat;
        sxrv_ramu_stats(nrd, nwr, nev, avglat);
        $display("  oracle: rd=%0d wr=%0d events=%0d retries=%0d avg_rd_lat=%0d.%02d dram-cyc",
                 nrd, nwr, nev, stat_ora_retry, avglat / 100, avglat % 100);
      end
      if (cfg_spm)
        $display("  spm: rd=%0d wr=%0d events=%0d send-stalls=%0d (bank busy or array full)",
                 stat_ora_rd, stat_ora_wr, stat_ora_ev, stat_ora_retry);
    end
    if (cfg_ramu) sxrv_ramu_finish();
    if (trace_fd != 0) $fclose(trace_fd);
  end
  // synopsys translate_on

endmodule

`endif
