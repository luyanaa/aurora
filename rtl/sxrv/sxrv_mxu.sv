// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The matrix unit: `vmmacc.k32` decoded onto `sxrv_mx_block`.
//
// What this closes. Since Phase 1 the MXU port has been answered by `sxrv_fu_null`: every
// `vmmacc` reached the dispatcher, was accepted, and came back as an illegal-instruction fault.
// That is the right answer for a unit that is not in silicon and the wrong one for a unit that
// is: this module is the FU contract on one side and the block on the other, so the enumeration,
// the queue, the scoreboard and the completion protocol are exercised by an operation that
// actually computes. Nothing outside this file changes: `sxrv_backend` names `sxrv_mxu` on the
// `FU_MXU` port and the sequencer cannot tell the difference except by the result.
//
// ---------------------------------------------------------------------------------------
// The encoding, as decoded here
//
//   bits   field   meaning
//   31:26  funct6  000000          (custom-1, funct3 = 000, opcode 0x2B: in `sxrv_pkg`)
//   25     vm       1 only          there is no masked form yet (a mask over an accumulator
//                                  tile is a schedule, not a predicate: see reports/16)
//   24:22  fmt      MXF_*          0 tf32, 1 bf16, 2 fp16, 3 fp8, 4 int8; 5..7 reserved
//   19:15  k        words per pass 1..8 (0 and 9..31 are not operations)
//   14:13  reserved  must be 0
//   12     zero     acquire the tile *zeroed* instead of reading it; needs bit 0 of `tile`
//   11:7   tile     bit 0 = load the tile, bit 1 = store it, bits 4:2 = which accumulator
//   6:0    opcode   0x2B (custom-1, funct3 = 000): the encodings are in `sxrv_pkg`
//
// k is the number of 32-bit operand words the pass runs, i.e. the depth of the inner loop, and
// it is *words*, not elements: one word is four FP8 products at one rounding (`sxrv_mx_pe`), so
// k = 8 with FP8 is a 32-deep dot product at eight roundings. The accumulator's M and N come
// from the tile shape and from `vl`, not from the instruction: A's rows are the tile's rows,
// B's columns are `vl` of them. That is the deliberate asymmetry with the Zvt descriptor that
// reports/16 argues for - the tile is a machine state, the M/N window is per-instruction - and
// the M tail is the piece this decoder does not carry yet (see "what is not here").
//
// ---------------------------------------------------------------------------------------
// Faults
//
// Every condition above that is not an operation completes with fault = 1, cause = 2 (illegal
// instruction) and the instruction word in tval, which is exactly what `sxrv_fu_null` reports
// and what makes `tb_sxrv_core`'s T5 still pass without a line of its own changing: that test's
// `vmmacc` encodes k = 32, which the 5-bit field truncates to 0, and 0 words is not a pass.
//
//   k == 0, k > 8            no operation to run
//   fmt > 4                  reserved format
//   vm == 0                  no masked form
//   zero without load        no base to replace; a bare clear is not a mode
//   op != OP_VMMACC          a misrouted dispatch; the assert in `sxrv_backend` covers it too
//
// `vl == 0` is *not* a fault and *not* the block's "tail = 0 means all". vl = 0 is a legal
// configuration with nothing to do, so the unit completes at once with fault = 0 - and it must
// never reach the block, because `sxrv_mx_block` reads n_tail = 0 as "every column" and a
// vl = 0 that got through would overwrite the whole tile. That collision is the reason the
// decode has a no-op path at all, and it is the trap this comment is here to keep visible.
//
// ---------------------------------------------------------------------------------------
// Residency: the `tile` field is a mode, and the accumulator is the unit's state
//
// One `vmmacc` that loads, computes and stores is 64 cycles of tile movement for 8 cycles of
// arithmetic at N = 32, k = 8 - 455 products per cycle against a peak of 4 096. The fix is not a
// wider array; it is to stop moving the tile between the instructions of one GEMM. So the tile
// field selects which halves of the pass touch the banked tile:
//
//   tile = 3   load, compute, store     one-shot: what a lone vmmacc has to do
//   tile = 1   load, compute            acquire, then keep the tile resident
//   tile = 0   compute                  a K-block of a GEMM that keeps accumulating
//   tile = 2   compute, then store      the last K-block, or a drain
//
// A GEMM of N K-blocks then costs RM + N*k + RM instead of N*(RM + k + RM), and at k = 8 the
// array is ~90% busy instead of 11%.
//
// `tile[4:2]` is `acc_id`, and it names one of eight accumulator tiles in the pool the block drives.
// The two low bits keep the meaning they had when `tile` was a four-value mode, so `acc_id = 0`
// encodes bit-identically to the first version of this decoder and no existing test vector moved.
//
// `instr[12]` is the zeroed acquire: with bit 0 of `tile` set, the pass starts from a cleared tile
// instead of reading one, so C = A.B costs k + RN rather than RM + k + RN. Without bit 0 it is an
// illegal instruction - there is no base to replace.
//
// The committed version of an accumulator and the working version of the pass in flight live in
// two PE-local shadow slots; `sxrv_mx_tilemap` owns which version is where (reports/16 section
// 16.19.3). The block reads the committed slot on the first k-step and writes the other, so a
// resident pass costs its k steps and no copy (§16.19.2). A pass that did not ask to acquire and
// finds its accumulator in SRAM is a reload (`auto_reload_o`), not an illegal instruction:
// legality must not depend on which shadow the microarchitecture happened to keep (§16.19.4).
// The unit reports done when the arithmetic completes and keeps the pending version alive until
// the sequencer's post-retire publication names it; it cannot wait for retirement to send done,
// because the queue cannot retire it first. A store pass still waits for the pre-retire grant
// before its first row, and a spill (the tile map's eviction write-back) is a committed version
// going home, so it needs no grant. `sxrv_mx_block`'s header has the storage argument.
//
// ---------------------------------------------------------------------------------------
// The operand feed is a handshake, and `sxrv_mx_operand` is what feeds it
//
// The array consumes A's column for step s and B's row for step s in the same cycle, one 32-bit
// word per element: 2 x N words = 256 B at N = 32, every cycle of the k loop. `sxrv_mx_block`
// takes those as two independent valid/ready beats tagged with the step, so a feed may be late
// on either and the array stalls rather than dropping a beat. This module answers them from two
// operand stores (one for A, one for B) which are always able to supply the step the block asks
// for, so nothing here ever stalls. That is deliberate: it keeps a `vmmacc` in the CPU from
// hanging while the streaming module does not exist, and it is what a real feed
// (`sxrv_mx_feed`, reports/16 section 16.8) will replace, driving the same handshake from an
// operand SRAM.
//
// The store is a *state machine over panels*, not a bag of steps. `op_wr_start_i` opens a panel,
// `op_wr_en_i` writes a beat of it, `op_wr_commit_i` says the panel is whole, and only then can a
// pass read it - `sxrv_mx_operand` owns the IDLE/FILL/READY transition, a length, and an epoch
// that tells two fills of the same panel apart. The register panels this replaces had none of
// that, and the difference is not bookkeeping: without a commit there is no way to distinguish a
// panel whose last beat arrived from one whose last beat is still coming, and without an epoch a
// pass that latched a panel can silently read the *next* contents of the same address.
//
// Which panel a pass reads is the last one committed, latched at dispatch with its epoch. That is
// the single-producer case, which is what this unit is until the feed exists: an operand set is
// written by one producer and read by one pass. A GEMM that wants two panels in flight needs the
// feed to name them (reports/16 section 8), and that is a decoded field on the instruction and a
// port here, not a change to the store.
//
// The store is never released by this unit. A panel is reusable - the 2 x 2 macroblock of
// reports/16 section 5.1 feeds four C tiles from one A panel - so "the pass that read it last" is
// not something this unit can know, and freeing a panel the next pass still needs would be a bug
// that only shows up under reuse. The release belongs to whoever filled the panel, and that is the
// feed. Until then a panel stays committed, which is why the port is usable but only two panels
// deep.
//
// In `sxrv_backend` the port is tied off, so nothing is ever committed and a legal `vmmacc` in the
// CPU computes C += 0 - a pass that leaves the tile exactly as it found it. That is not a stub that
// lies: the tile is unreachable (`vld.acc` still decodes to HBLSU), so there is no way for
// software to read a wrong answer out of it - and the zeros are now a *decision* (`pass_ok_q` is
// low, so the store presents zero) rather than whatever the flops powered up to, which is what the
// old panel store relied on. `verif/tb_sxrv_mxu.sv` group D1a is the check that says so.
//
//
// ---------------------------------------------------------------------------------------
// What is not here, and what each omission costs
//
//   * The M window. `m_tail_i` is tied to 0 ("all rows"), so a pass always covers every row of
//     the tile. M is the row count of the *tile*, not of the operation, which is legal but
//     wasteful for a 16-row right-hand side in a 32-row tile. The fix is a descriptor in rs1
//     (the Zvt answer) or a second immediate; both are one field and one port.
//   * The streaming operand feed. A real A/B panel feed replaces the placeholder panel store;
//     until then a CPU `vmmacc` runs over all-zero panels and leaves the tile unchanged.
//   * The VMRB bridge is the VRF side of the accumulator (reports/16 section 16.20): its
//     half-tile fill/drain port and bridge engine live in `sxrv_mx_bridge` inside this unit,
//     and `vmmacc`'s result still uses the accumulator pool as its architectural home. The
//     `.h`/`.v` `vld.acc`/`vst.acc` decode remains the HBLSU's separate path; the bridge does
//     not turn the accumulator pool into a vector register file.

`ifndef SXRV_MXU_SV
`define SXRV_MXU_SV

module sxrv_mxu #(
    // Accumulator rows and columns. Square, because the banked tile behind it is
    // (`sxrv_mx_acc` has one read port of one width for rows and columns alike, so a
    // rectangular tile would need a stride this module cannot supply), and a power of two,
    // because the bank is `r ^ c`. 8 is what the benches build; 32 is the die (reports/04)
    // and `make mx-elab` is what proves that shape.
    parameter int unsigned N   = 8,
    // Elements per word the array is built for. The format in flight may use fewer (tf32 uses
    // one of four): the unpack zeroes the slots a format does not use, so the parameter is the
    // array's width and not a constraint on `fmt`.
    parameter int unsigned EPW = 4,
    // VRF geometry for the VMRB bridge path: lanes, 64-bit granules per lane, and physical
    // registers. These default to the simulation shape (four lanes, 64 granules/lane) and are
    // overridden by `sxrv_backend` so the bridge writes the same elements the lanes read.
    parameter int unsigned LANES = sxrv_pkg::SIM_LANES,
    parameter int unsigned ELEMS = sxrv_pkg::VL_ELEMS / LANES,
    parameter int unsigned REGS  = sxrv_pkg::VRF_REGS,
    // Logical accumulator ids (architectural) and physical SRAM home tiles. Logical ids are
    // decoupled from the physical pool: the tile map maps each logical accumulator to a shadow
    // slot or one of PHYS_TILES homes. The defaults preserve the legacy 8-id identity layout.
    parameter int unsigned NTILES = 8,
    parameter int unsigned PHYS_TILES = 8
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    // The kill, shared with every other unit: a redirect, a fault recovery or an external
    // flush. It abandons the pass in flight and nothing else - the accumulator tile is
    // architectural state and survives it.
    input  logic                    flush_i,
    // ------------------------------------------------------------------ dispatch
    input  logic                    disp_valid_i,
    output logic                    disp_ready_o,
    input  sxrv_pkg::disp_req_t     disp_req_i,
    output logic                    done_valid_o,
    output sxrv_pkg::done_t         done_o,
    output logic [31:0]             perf_done_o,
    // ------------------------------------------------------------------ commit grant
    // The sequencer's grant that the operation this unit holds may produce its irreversible side
    // effect: `(idx, xid)` name the instruction, exactly as the memory units take it. A drain pass
    // does not begin until the grant names *this* instruction, so a `vmmacc` squashed by an older
    // instruction's fault never writes a row of its accumulator tile.
    //
    // Latched rather than read live, because the grant is allowed to drop: it is gated by the kill
    // and by the fault recovery in the sequencer, and a store that has begun must finish even if
    // the grant disappears underneath it (`sxrv_mx_block`, "Atomicity"). The latch is cleared by an
    // accept, so a pass can never inherit its predecessor's permission.
    input  logic                    commit_valid_i,
    input  logic [sxrv_pkg::IDX_W-1:0] commit_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0] commit_xid_i,
    // ------------------------------------------------------------------ retire commit
    // The sequencer's post-retire publication for the accumulator tile map: `vmmacc` completed
    // in program order and becomes architectural. The pre-retire grant above releases a store;
    // this is the later event that moves the map's committed location (reports/16 section
    // 16.19.3). Kept separate on purpose: the unit must not wait for retirement to report done.
    input  logic                    ret_commit_valid_i,
    input  logic [sxrv_pkg::IDX_W-1:0] ret_commit_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0] ret_commit_xid_i,
    // ------------------------------------------------------------------ operand feed
    // Two independent operand stores, one per operand, so A and B panels can be filled from
    // separate DMA streams and out of lockstep. Each write port follows `sxrv_mx_operand`'s
    // contract: `en` writes one row, `start` opens a panel, `commit` publishes it. `op_abort`
    // drops an in-progress fill without publishing it when the producing DMA transfer fails.
    input  logic                    op_abort_i,
    // Stream-abort cleanup of READY operand panels, matched by the feed's clear_ready level.
    input  logic                    op_clear_ready_i,
    // When set, the unit releases a claimed operand panel as soon as the pass's operand reads
    // finish (or the pass is killed). A standalone producer that wants to reuse one committed
    // panel across several passes leaves this low.
    input  logic                    op_release_auto_i,
    // Production policy: a vmmacc needs its explicitly named panel pair READY with at least k
    // valid steps. A standalone unit bench that supplies no committed panels leaves this low to
    // retain the legacy presented-zeros path. The explicit panel selector is instruction bit 20.
    input  logic                    op_strict_i,
    input  logic                    op_a_wr_en_i,
    input  logic                    op_a_wr_start_i,
    input  logic                    op_a_wr_commit_i,
    input  logic                    op_a_wr_panel_i,
    input  logic [2:0]              op_a_wr_step_i,
    input  logic [N-1:0][31:0]      op_a_wr_data_i,
    input  logic                    op_a_wr1_en_i,
    input  logic [2:0]              op_a_wr1_step_i,
    input  logic [N-1:0][31:0]      op_a_wr1_data_i,
    output logic                    op_a_wr_ready_o,
    input  logic                    op_b_wr_en_i,
    input  logic                    op_b_wr_start_i,
    input  logic                    op_b_wr_commit_i,
    input  logic                    op_b_wr_panel_i,
    input  logic [2:0]              op_b_wr_step_i,
    input  logic [N-1:0][31:0]      op_b_wr_data_i,
    input  logic                    op_b_wr1_en_i,
    input  logic [2:0]              op_b_wr1_step_i,
    input  logic [N-1:0][31:0]      op_b_wr1_data_i,
    output logic                    op_b_wr_ready_o,
    // ------------------------------------------------------------------ accumulator readback
    // The tile's `.h`/`.v` path, passed straight to the banked tile by the block while it is
    // idle. Not routed from anywhere yet (`vld.acc` is HBLSU's), which is why the backend ties
    // it off; a bench reads the tile through it.
    input  logic                    tile_rd_en_i,
    input  logic                    tile_rd_sel_i,
    input  logic [$clog2(N)-1:0]    tile_rd_idx_i,
    // Which logical accumulator tile the readback names. The logical id is decoupled from the
    // physical home pool; the `.h`/`.v` path of `vld.acc` carries the same field when routed.
    input  logic [((NTILES > 1) ? $clog2(NTILES) : 1)-1:0] tile_rd_id_i,
    output logic [N-1:0][31:0]      tile_rd_data_o,
    // ------------------------------------------------------------------ VMRB bridge VRF port
    // The bridge uses the same per-lane fill/drain windows as the load/store units. The
    // backend serialises these operations against HBLSU/HOLSU at dispatch, so one owner is
    // live on these ports at a time. `bridge_busy_o` reaches the backend's dispatch gate.
    output logic                    bridge_busy_o,
    output logic [LANES-1:0]        br_fill_en_o,
    output logic [$clog2(REGS)-1:0] br_fill_reg_o,
    output logic [$clog2(ELEMS)-1:0] br_fill_elem_o,
    output logic [LANES-1:0][sxrv_pkg::VRF_FILL_GRANS*sxrv_pkg::ELEN_BITS-1:0] br_fill_data_o,
    output logic [LANES-1:0][sxrv_pkg::VRF_FILL_GRANS*sxrv_pkg::ELEN_BITS/8-1:0] br_fill_be_o,
    input  logic [LANES-1:0]        br_fill_ready_i,
    output logic [LANES-1:0]        br_drain_en_o,
    output logic [$clog2(REGS)-1:0] br_drain_reg_o,
    output logic [$clog2(ELEMS)-1:0] br_drain_elem_o,
    input  logic [LANES-1:0]        br_drain_valid_i,
    input  logic [LANES-1:0][sxrv_pkg::VRF_FILL_GRANS*sxrv_pkg::ELEN_BITS-1:0] br_drain_data_i,
    input  logic [LANES-1:0]        br_drain_ready_i,
    input  logic [LANES-1:0]        br_drain_win_ready_i,
    // ------------------------------------------------------------------ VRF -> operand panel
    // The feed's four-buffer state map, indexed {operand, panel}: the MXU consults it at
    // dispatch to refuse a transfer into a panel that is not FREE, and the transfer engine
    // consults it again before opening the fill. The feed remains the only owner of state.
    input  logic [3:0][2:0]         panel_state_i,
    // Panel write channel to the feed's single write-port arbiter. The bypass never drives
    // the operand store directly; the feed grants `byp_ready_i` and muxes these beats onto
    // `op_a_wr_*` / `op_b_wr_*`.
    output logic                    byp_valid_o,
    input  logic                    byp_ready_i,
    output logic                    byp_operand_o,
    output logic                    byp_panel_o,
    output logic [2:0]              byp_step_o,
    output logic [N-1:0][31:0]      byp_data_o,
    output logic                    byp_start_o,
    output logic                    byp_commit_o,
    output logic                    byp1_valid_o,
    output logic [2:0]              byp1_step_o,
    output logic [N-1:0][31:0]      byp1_data_o,
    output logic                    byp_abort_o,
    // ------------------------------------------------------------------ observation
    output logic                    busy_o,
    // Finished arithmetic, waiting for the commit grant before the first tile row is written.
    // Reported because the wait is the one thing a cycle count cannot attribute: a pass that parked
    // for 40 cycles and a pass that was simply slow look the same from `perf_cycles_o`.
    output logic                    commit_wait_o,
    output logic [N-1:0][N-1:0][31:0] tile_o,   // the active shadow, for a bench
    output logic [31:0]             perf_cycles_o,
    // Tile map and block observation counters: auto-reloads, cycles parked for the retirement
    // wait, cycles with a fired FEDP step, and cycles stalled on an operand beat. These are the
    // terms a throughput budget is made of, reported together instead of reconstructed from
    // total pass length.
    output logic [31:0]             perf_reload_o,
    output logic [31:0]             perf_retire_wait_o,
    output logic [31:0]             perf_fedp_active_o,
    output logic [31:0]             perf_operand_stall_o,
    // VMRB bridge observation counters (the same terms measured in the bridge bench).
    output logic [31:0]             perf_bridge_busy_o,
    output logic [31:0]             perf_bridge_fill_stall_o,
    output logic [31:0]             perf_bridge_drain_stall_o,
    output logic [31:0]             perf_bridge_copy_cycles_o,
    output logic [31:0]             perf_bridge_bytes_o,
    // Attribution: MXU/VMRB transfer cycles waiting on VRF readiness or lane drain/fill
    // ports for vector data produced by RVV (bridge stalls plus the vmpanel drain wait).
    output logic [31:0]             perf_mxu_wait_rvv_o,
    // Operand-panel lifecycle sideband for the streaming frontend: a pass claims a READY panel
    // on accept and releases it when its operand reads are over (or the pass is killed).
    output logic                    op_claim_valid_o,
    output logic                    op_claim_panel_o,
    output logic                    op_release_valid_o,
    output logic                    op_release_panel_o,
    output logic                    op_cancel_valid_o,
    output logic                    op_cancel_panel_o
);

  import sxrv_pkg::*;
  import sxrv_mx_pkg::*;

  localparam int unsigned NB    = $clog2(N);
  localparam int unsigned TB    = $clog2(N + 1);   // the tail ports are 0..N
  // PE-local shadow slots shared by the block and the tile map: two is what makes a commit a
  // pointer update rather than a copy (reports/16 section 16.19.2).
  localparam int unsigned NSLOT = 2;
  localparam int unsigned SB    = $clog2(NSLOT);
  // Logical accumulator id width and physical home id width.
  localparam int unsigned AID_W = $clog2(NTILES);
  localparam int unsigned PID_W = $clog2(PHYS_TILES);
  localparam int unsigned REG_W = $clog2(REGS);
  localparam int unsigned ELEM_W = $clog2(ELEMS);
  localparam int unsigned FILL_BITS = sxrv_pkg::VRF_FILL_GRANS * sxrv_pkg::ELEN_BITS;
  // Words per pass. The k field is 5 bits and this is the range that is an operation; the block
  // clamps to the same number, which is why a decoder that let 9 through would still compute
  // 8 steps - and silently truncate a kernel instead of faulting on it.
  localparam int unsigned KMAX  = 8;

  typedef enum logic [3:0] {
    S_IDLE         = 4'd0,
    S_START        = 4'd1,   // ask the tile map where the base and destination are
    S_EVICT        = 4'd2,   // drain a committed victim, then acknowledge the tile map
    S_RUN          = 4'd3,   // load, k steps, store
    S_REPORT       = 4'd4,   // one completion, fault or not
    S_BRIDGE_START = 4'd5,   // VMRB allocation/map lookup before the bridge engine runs
    S_BRIDGE       = 4'd6,   // VMRB transfer in flight
    S_V2P          = 4'd7,   // VRF -> operand panel transfer in flight (vmpanel.v)
    S_RECALL       = 4'd8    // copy an SRAM home into a shadow slot to free a home
  } state_e;

  state_e              state_q;
  // Completion path: arithmetic passes publish their completion combinationally in the cycle the
  // block reports done (the field registers idx_q/xid_q/fault_q are already stable), so the VIQ
  // captures them on the same edge the unit returns to IDLE. Bridge and immediate-fault completions
  // still use S_REPORT and its registered completion fields.
  logic                done_valid_reg_q;
  sxrv_pkg::done_t     done_reg_q;
  logic                done_norm_valid_c;
  sxrv_pkg::done_t     done_norm_c;
  logic [IDX_W-1:0]    idx_q;
  logic [XID_W-1:0]    xid_q;
  logic [31:0]         instr_q;
  logic                fault_q;
  logic [3:0]          k_q;
  mx_fmt_e             fmt_q;
  logic [TB-1:0]       n_tail_q;
  logic                load_q;
  logic                store_q;
  logic [AID_W-1:0]    acc_id_q;
  logic                recall_ret_bridge_q;
  logic                zero_q;
  mx_layout_e          layout_q;
  op_e                 op_q;
  logic                half_q;
  logic [REG_W-1:0]    vreg_q;
  logic [31:0]         perf_q;
  // The grant, latched against the instruction this unit holds. Cleared at every accept and by the
  // kill; set only when the grant names the (idx, xid) that is in flight here.
  logic                committed_q;
  // A kill that lands while an eviction is draining. The spill must finish and be acknowledged even
  // so, because it writes a committed version back; this bit makes the waiting pass abort instead
  // of restarting once the write-back is done.
  logic                evict_abort_q;

  // ------------------------------------------------------------------ decode
  // Purely combinational on the incoming request: the accept cycle is the only cycle the
  // instruction word is guaranteed to be on the port.
  logic [4:0]  k_f;
  logic [2:0]  fmt_f;
  logic [4:0]  tile_f;
  logic        tile_load_f;
  logic        tile_store_f;
  logic [4:0]  acc_id5_f;
  logic [AID_W-1:0] acc_id_f;
  logic        zero_f;
  logic        vm_f;
  logic        illegal_f;
  logic        noop_f;
  logic [TB-1:0] n_tail_f;
  logic        is_br_f;
  logic        is_br_cow_f;
  logic [4:0]  br_acc5_f;
  logic [AID_W-1:0] br_acc_f;
  logic [1:0]  br_layout_f;
  mx_br_op_e   br_op_f;
  logic [REG_W-1:0] br_vreg_f;
  logic        is_v2p_f;
  logic        v2p_illegal_f;
  logic        v2p_refuse_f;
  logic        v2p_operand_f;
  logic        v2p_panel_f;
  logic [1:0]  v2p_buf_f;

  assign k_f    = disp_req_i.instr[19:15];
  assign fmt_f  = disp_req_i.instr[24:22];
  assign tile_f = disp_req_i.instr[11:7];
  assign vm_f   = disp_req_i.instr[25];

  // A predicate the decode cannot honour is an illegal instruction, not a silently different
  // operation: `uses_mask` is checked as well as vm, because the two come from different places
  // (the instruction and the decoder's idea of it) and they can only disagree by a bug.
  // The tile field is the residency mode in its low bits and the accumulator id above them, with
  // bit 12 the zeroed acquire. Residency is not a legality property (reports/16 section 16.19.4):
  // a pass with `load = 0` that finds its accumulator in SRAM is an auto-reload by the tile map,
  // not an illegal instruction. A zero bit with no acquire remains illegal - there is no base to
  // replace and a bare clear is not a mode anything asked for.
  assign tile_load_f  = tile_f[0];
  assign tile_store_f = tile_f[1];
  // Five-bit logical accumulator id: the low three bits stay in tile[4:2] (inst[11:9]) and the
  // upper two bits move into the free inst[27:26] field; the acquire-zero bit moves from inst[12]
  // (which is funct3 bit0, so a legacy zero there would turn vmmacc into dma.2d) to inst[21].
  // With acc < 8 and zero = 0 the encoding is bit-identical to the original.
  assign acc_id5_f    = {disp_req_i.instr[27], disp_req_i.instr[26], tile_f[4:2]};
  assign acc_id_f     = acc_id5_f[AID_W-1:0];
  assign zero_f       = disp_req_i.instr[21];

  assign is_br_f      = sxrv_pkg::sxrv_is_bridge(disp_req_i.op);
  assign is_br_cow_f  = (disp_req_i.op == OP_VMWRITE) || (disp_req_i.op == OP_VMZERO);
  assign br_acc5_f    = {disp_req_i.instr[19:18], disp_req_i.instr[17:15]};
  assign br_acc_f     = br_acc5_f[AID_W-1:0];
  assign br_layout_f  = disp_req_i.instr[22:21];
  // Fixed layout modes are a vmread.v option only. The native zero field is bit-identical
  // to the original encoding; unknown modes, modes outside the tile geometry, and a
  // query-major pack with half=1 are illegal instructions (cause 2) rather than silent
  // aliases. T8 is available when the half-tile holds 8 x 8 blocks (32 x 32 die
  // geometry); QPK8 is the 8 x 8 tile's full read.
  localparam bit BR_T8_OK  = (((N / 2) % 8) == 0) && ((N % 8) == 0);
  localparam bit BR_QPK8_OK = (N == 8);
  logic br_layout_illegal_f;
  // 6-bit comparison: a 5-bit literal of 32 truncates to 0 and would reject every id when the
  // logical map has all 32 entries.
  assign br_layout_illegal_f =
      ({1'b0, br_acc5_f} >= 6'(NTILES)) ||
      ((br_layout_f != 2'd0) && (disp_req_i.op != OP_VMREAD)) ||
      ((disp_req_i.op == OP_VMREAD) &&
       ((br_layout_f == 2'd3) ||
        ((br_layout_f == 2'd1) && !BR_T8_OK) ||
        ((br_layout_f == 2'd2) && (!BR_QPK8_OK || disp_req_i.instr[20]))));
  assign br_op_f      = (disp_req_i.op == OP_VMREAD)  ? MXBR_READ  :
                        (disp_req_i.op == OP_VMWRITE) ? MXBR_WRITE :
                        (disp_req_i.op == OP_VMZERO)  ? MXBR_ZERO  : MXBR_FLUSH;
  assign br_vreg_f    = (disp_req_i.op == OP_VMREAD)
                        ? disp_req_i.pr_dst_g.r[0][REG_W-1:0]
                        : (((disp_req_i.op == OP_VMWRITE) || is_v2p_f)
                           ? disp_req_i.pr_old_g.r[0][REG_W-1:0] : '0);

  // VRF -> operand panel transfer. Its fields follow vmmacc's real-estate convention: the
  // source register is the instruction's vd field (carried in pr_old_g because writes_vreg is
  // 0), the operand select is bit 21 and the panel select is bit 20 (the same bit vmmacc calls
  // its panel). Everything else is reserved and must be zero; a nonzero reserved bit is an
  // illegal instruction with cause 2, not a silent alias onto a different panel.
  assign is_v2p_f      = (disp_req_i.op == OP_VMPANEL);
  assign v2p_operand_f = disp_req_i.instr[21];
  assign v2p_panel_f   = disp_req_i.instr[20];
  assign v2p_buf_f     = {v2p_operand_f, v2p_panel_f};
  assign v2p_illegal_f = (disp_req_i.instr[31:22] != 10'd0) ||
                         (disp_req_i.instr[19:15] != 5'd0) ||
                         (disp_req_i.instr[14:12] != 3'd0) ||
                         disp_req_i.uses_mask;
  // One producer per panel: the transfer may only claim a buffer the feed reports FREE.
  // READY/ACTIVE/FILL means someone else owns or has delivered that panel; refusing here
  // (before the engine opens anything) keeps the instruction precise and cannot deadlock
  // the queue behind a panel only a younger consumer could release.
  assign v2p_refuse_f  = is_v2p_f && !v2p_illegal_f &&
                         (panel_state_i[v2p_buf_f] != sxrv_pkg::MX_PANEL_FREE);

  // A zero bit without an acquire is not an operation: there is no base to replace and a bare clear
  // would be a fifth mode. Residency itself is not a legality property (reports/16 section
  // 16.19.4): a pass that did not ask to acquire and finds its accumulator in SRAM is a reload,
  // which the tile map reports as `auto_reload_o`, not an illegal instruction.
  logic vmmacc_illegal_f;
  assign vmmacc_illegal_f = (k_f == 5'd0) || (k_f > 5'(KMAX)) ||
                            (fmt_f > 3'(MXF_INT8)) ||
                            !vm_f || (zero_f && !tile_load_f) ||
                            ({1'b0, acc_id5_f} >= 6'(NTILES)) ||
                            disp_req_i.uses_mask;
  assign illegal_f = is_v2p_f ? v2p_illegal_f :
                     is_br_f ? br_layout_illegal_f :
                     ((disp_req_i.op == OP_VMMACC) ? vmmacc_illegal_f : 1'b1);

  // vl is the column count of a matrix pass. A vl past the tile is the whole tile, and vl = 0 is the
  // no-op that must not reach the block (n_tail = 0 there means "all columns"). Bridge operations
  // transfer a fixed half-tile slice, independent of the vector configuration.
  assign noop_f   = (disp_req_i.op == OP_VMMACC) && (disp_req_i.vl == 64'd0);
  assign n_tail_f = (disp_req_i.vl >= 64'(N)) ? TB'(N) : TB'(disp_req_i.vl[TB-1:0]);

  // The block's side of the operand port. Declared here rather than with the rest of the block's
  // signals so that the store below can name the step it is being asked for (`mx_step`) - the two
  // directions of the same wire, and a store that is written before the step it serves is only
  // legible if the step is already a name.
  logic               mx_start;
  logic               mx_start_norm;
  logic               mx_start_spill;
  logic               mx_busy;
  logic               mx_done;
  logic [3:0]         mx_step;
  logic [N-1:0][31:0] mx_a;
  logic [N-1:0][31:0] mx_b;

  // ------------------------------------------------------------------ the operand store
  // Two `sxrv_mx_operand`s, one per operand, because they are two separate SRAMs in the design
  // (reports/16 section 7.2). Each has its own write port, epoch and release; a pass claims the
  // last panel that has both operands READY and releases it when its operand reads finish (or
  // the pass is killed). A panel is reusable: the owning feed decides when to refill it, and the
  // READY check plus epoch makes a stale claim safe.
  localparam int unsigned OPW = 2;      // panels: ping-pong, and the reason the epoch exists

  logic                 op_a_ready, op_b_ready;
  logic                 op_a_wr_valid, op_b_wr_valid;
  logic                 op_a_valid, op_b_valid;
  logic [N-1:0][31:0]   op_a_data, op_b_data;
  logic [OPW-1:0]       op_a_rdy, op_b_rdy;
  logic [OPW-1:0][3:0]  op_a_epoch, op_b_epoch;
  logic [OPW-1:0][$clog2(KMAX+1)-1:0] op_a_len, op_b_len;
  logic [OPW-1:0][31:0] op_a_fill_c, op_b_fill_c, op_a_read_c, op_b_read_c;
  logic                 last_panel_q;
  logic                 pass_panel_q;
  logic [3:0]           pass_epoch_a_q, pass_epoch_b_q;
  logic                 pass_ok_q;
  logic                 pass_claimed_q;
  logic                 op_release_now;
  logic                 op_cancel_now;
  logic                 op_a_flush, op_b_flush;
  logic                 a_commit_fire, b_commit_fire;
  logic                 panel_f;
  logic                 want_panel_f;
  logic                 strict_panel_fault_f;
  logic                 pass_fault_f;
  logic                 retire_match_c;
  // VRF -> panel transfer sideband between the command state machine and its engine.
  logic                 v2p_flush;
  logic                 v2p_cmd_valid, v2p_cmd_ready;
  logic                 v2p_drain_en_any;
  logic                 v2p_fill_open;
  logic                 v2p_done_valid, v2p_done_fault;
  logic                 v2p_busy;
  logic [LANES-1:0]     v2p_drain_en;
  logic [REG_W-1:0]     v2p_drain_reg;
  logic [ELEM_W-1:0]    v2p_drain_elem;

  // The producer owns the FILL lifecycle. A pipeline redirect cancels speculative Matrix
  // consumers only; it must not drop an in-flight DMA panel fill, so the store's fill-kill input
  // is the producer abort alone (`sxrv_dma` fault) and not the pipeline flush. The vmpanel fill
  // is different: it belongs to the instruction being killed, so a pipeline flush pulses THAT
  // operand store's flush (and only that one, and only if the engine had opened a fill), while
  // the feed returns only the buffer the transfer owned. A sibling DMA fill on the other
  // operand - or on the other panel, which the feed does not allow while a bypass fill is open -
  // is untouched.
  assign v2p_flush  = flush_i || op_clear_ready_i || op_abort_i;
  assign op_a_flush = op_abort_i || (flush_i && v2p_fill_open && !instr_q[21]);
  assign op_b_flush = op_abort_i || (flush_i && v2p_fill_open &&  instr_q[21]);
  assign panel_f = disp_req_i.instr[20];
  assign want_panel_f = op_strict_i ? panel_f : last_panel_q;
  assign strict_panel_fault_f = op_strict_i &&
      (disp_req_i.op == OP_VMMACC) && !illegal_f && !noop_f &&
      (!(op_a_rdy[want_panel_f] && op_b_rdy[want_panel_f]) ||
       (int'(k_f) > int'(op_a_len[want_panel_f])) ||
       (int'(k_f) > int'(op_b_len[want_panel_f])));
  assign pass_fault_f = illegal_f || strict_panel_fault_f || v2p_refuse_f;
  assign op_a_wr_valid  = op_a_wr_en_i;
  assign op_b_wr_valid  = op_b_wr_en_i;
  assign op_a_wr_ready_o = op_a_ready;
  assign op_b_wr_ready_o = op_b_ready;

  sxrv_mx_operand #(
      .N  (N),
      .PW (OPW),
      .KM (KMAX),
      .EPW(4)
  ) i_op_a (
      .clk_i       (clk_i),
      .rst_ni      (rst_ni),
      .flush_i     (op_a_flush),
      .clear_ready_i(op_clear_ready_i),
      .wr_valid_i  (op_a_wr_valid),
      .wr_ready_o  (op_a_ready),
      .wr_panel_i  (op_a_wr_panel_i),
      .wr_step_i   (op_a_wr_step_i),
      .wr_data_i   (op_a_wr_data_i),
      .wr_start_i  (op_a_wr_start_i),
      .wr_commit_i (op_a_wr_commit_i),
      .wr1_valid_i (op_a_wr1_en_i),
      .wr1_step_i  (op_a_wr1_step_i),
      .wr1_data_i  (op_a_wr1_data_i),
      .rd_panel_i  (pass_panel_q),
      .rd_epoch_i  (pass_epoch_a_q),
      .rd_step_i   (mx_step[$clog2(KMAX)-1:0]),
      .rd_valid_o  (op_a_valid),
      .rd_data_o   (op_a_data),
      .rd_release_i(op_release_now),
      .ready_o     (op_a_rdy),
      .epoch_o     (op_a_epoch),
      .len_o       (op_a_len),
      .perf_fill_o (op_a_fill_c),
      .perf_read_o (op_a_read_c)
  );

  sxrv_mx_operand #(
      .N  (N),
      .PW (OPW),
      .KM (KMAX),
      .EPW(4)
  ) i_op_b (
      .clk_i       (clk_i),
      .rst_ni      (rst_ni),
      .flush_i     (op_b_flush),
      .clear_ready_i(op_clear_ready_i),
      .wr_valid_i  (op_b_wr_valid),
      .wr_ready_o  (op_b_ready),
      .wr_panel_i  (op_b_wr_panel_i),
      .wr_step_i   (op_b_wr_step_i),
      .wr_data_i   (op_b_wr_data_i),
      .wr_start_i  (op_b_wr_start_i),
      .wr_commit_i (op_b_wr_commit_i),
      .wr1_valid_i (op_b_wr1_en_i),
      .wr1_step_i  (op_b_wr1_step_i),
      .wr1_data_i  (op_b_wr1_data_i),
      .rd_panel_i  (pass_panel_q),
      .rd_epoch_i  (pass_epoch_b_q),
      .rd_step_i   (mx_step[$clog2(KMAX)-1:0]),
      .rd_valid_o  (op_b_valid),
      .rd_data_o   (op_b_data),
      .rd_release_i(op_release_now),
      .ready_o     (op_b_rdy),
      .epoch_o     (op_b_epoch),
      .len_o       (op_b_len),
      .perf_fill_o (op_b_fill_c),
      .perf_read_o (op_b_read_c)
  );

  assign a_commit_fire = op_a_wr_en_i && op_a_ready && op_a_wr_commit_i;
  assign b_commit_fire = op_b_wr_en_i && op_b_ready && op_b_wr_commit_i;

  // The panel a pass reads is the last one whose A and B panels are both committed. A and B can
  // be written by separate DMA descriptors in either order, so a commit only moves the pointer
  // when the other operand for that panel is already READY.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)
      last_panel_q <= 1'b0;
    else begin
      if (a_commit_fire && b_commit_fire &&
          (op_a_wr_panel_i == op_b_wr_panel_i))
        last_panel_q <= op_a_wr_panel_i;
      else if (a_commit_fire && op_b_rdy[op_a_wr_panel_i])
        last_panel_q <= op_a_wr_panel_i;
      else if (b_commit_fire && op_a_rdy[op_b_wr_panel_i])
        last_panel_q <= op_b_wr_panel_i;
    end
  end

  // ------------------------------------------------------------------ the block and its tile
  logic               acc_wr_en;
  logic [PID_W-1:0]   acc_wr_id;
  logic [PID_W-1:0]   acc_rd_id;
  logic [NB-1:0]      acc_wr_row;
  logic [N-1:0][31:0] acc_wr_data;
  logic               acc_rd_en;
  logic               acc_rd_sel;
  logic [NB-1:0]      acc_rd_idx;
  logic [N-1:0][31:0] acc_rd_data;

  // The panel store answers every beat the block asks for, tagged with the step the block is on:
  // a written panel is what the feed last put there, an unwritten one is zero, and neither can
  // stall the array. That is the property that keeps a `vmmacc` in the CPU from hanging while
  // the feed is unconnected (`sxrv_backend` ties the write port off) and it is also why this is a
  // store and not a FIFO: the schedule, not the buffer, decides when a panel is ready.
  logic               mx_a_ready;
  logic               mx_b_ready;
  logic               mx_commit;
  logic               mx_commit_wait;
  logic [31:0]        mx_fedp_active;
  logic [31:0]        mx_operand_stall;
  logic [31:0]        mx_retire_wait;
  logic [31:0]        v2p_wait_cycles;

  // ------------------------------------------------------------------ the tile map
  // The accumulator state is two PE-local slots per block plus eight SRAM homes, and this is the
  // bookkeeping that says which version is where: the committed mapping, the pending version of
  // the pass in flight, and the eviction request when both slots hold committed versions
  // (reports/16 section 16.19.3). The block is storage and arithmetic; this module is what makes
  // the invariant hold - a squash can lose arithmetic, never state.
  logic                tm_start_valid;
  logic                tm_start_ready;
  logic                tm_evict_busy;
  logic                tm_base_shadow;
  logic [SB-1:0]       tm_base_slot;
  logic [SB-1:0]       tm_dst_slot;
  logic                tm_preserve_base;
  logic                tm_base_saved;
  logic                tm_auto_reload;
  logic                tm_evict_valid;
  logic [AID_W-1:0]    tm_evict_id;
  logic [PID_W-1:0]    tm_evict_home;
  logic [SB-1:0]       tm_evict_slot;
  logic                tm_evict_ack;
  logic                tm_done_valid;
  logic                tm_pending;
  logic                tm_pin_valid;
  logic [AID_W-1:0]    tm_q_id;
  logic [PID_W-1:0]    tm_q_home;
  logic                tm_q_home_valid;
  logic [PID_W-1:0]    tm_start_home;
  logic                tm_base_zero;
  logic                tm_start_store;
  logic                tm_recall_valid;
  logic                tm_recall_busy;
  logic [AID_W-1:0]    tm_recall_id;
  logic [PID_W-1:0]    tm_recall_home;
  logic [SB-1:0]       tm_recall_slot;
  logic                tm_recall_ack;
  logic                tm_flush_start_valid;
  logic                tm_flush_start_ready;
  logic [PID_W-1:0]    tm_flush_home;
  logic                mx_start_recall;
  logic                mx_recall_done;
  logic                tm_start_valid_i;
  logic                tm_start_load_i;
  logic                tm_start_store_i;
  logic                tm_start_zero_i;
  sxrv_mx_pkg::mx_tile_map_t tm_q_map;

  logic                is_br_op_q;
  logic                is_br_cow_op_q;
  logic                br_cmd_valid;
  logic                br_cmd_ready;
  mx_br_op_e           br_cmd_op;
  logic                br_cmd_src_shadow;
  logic                br_busy;
  logic                br_done_valid;
  logic [sxrv_pkg::IDX_W-1:0] br_done_idx;
  logic [sxrv_pkg::XID_W-1:0] br_done_xid;
  mx_br_op_e           br_done_op;
  logic                br_flush_done_valid;
  logic [AID_W-1:0]    br_flush_done_id;
  logic                br_row_rd_en;
  logic [NB-1:0]       br_row_rd_idx;
  logic                br_row_wr_en;
  logic                br_row_wr_sram;
  logic [SB-1:0]       br_row_wr_slot;
  logic [PID_W-1:0]    br_row_wr_id;
  logic [NB-1:0]       br_row_wr_idx;
  logic [N-1:0][31:0]  br_row_wr_data;
  logic [31:0]         br_perf_busy_cycles;
  logic [31:0]         br_perf_fill_stall;
  logic [31:0]         br_perf_drain_stall;
  logic [31:0]         br_perf_copy_cycles;
  logic [31:0]         br_perf_bytes;

  assign is_br_op_q     = sxrv_pkg::sxrv_is_bridge(op_q);
  assign is_br_cow_op_q = (op_q == OP_VMWRITE) || (op_q == OP_VMZERO);

  // Fast launch: a normal arithmetic pass tries to allocate and start its block in the dispatch
  // cycle. The tile-map candidate fields are the dispatch decode rather than the registers, so
  // the block enters S_STEP on the accept edge instead of spending a cycle in S_START.
  logic fast_start_c;
  assign fast_start_c = (state_q == S_IDLE) && disp_valid_i && disp_ready_o && !flush_i &&
                        !pass_fault_f && !noop_f && !is_br_f && !is_v2p_f;

  // Bookkeeping outputs without a consumer in the unit yet: the pending id/ready and the
  // publish/rollback/evict counters belong to the tile map's own bench. Declared as sinks rather
  // than left as open pins.
  /* verilator lint_off UNUSEDSIGNAL */
  logic                tm_pending_ready_sink;
  logic [AID_W-1:0]    tm_pending_id_sink;
  logic [31:0]         tm_publish_sink;
  logic [31:0]         tm_rollback_sink;
  logic [31:0]         tm_evict_sink;
  logic [31:0]         tm_reload_sink;
  logic [31:0]         tm_recall_sink;
  logic [31:0]         tm_alloc_stall_sink;
  logic [AID_W-1:0]    tm_recall_id_sink;
  logic [PID_W-1:0]    tm_evict_home_sink_ok; // evict_home is consumed below
  /* verilator lint_on UNUSEDSIGNAL */

  // A start is offered only while the pass is waiting for an allocation and not being killed.
  // Gating by state is what keeps the tile map from accepting a stale request and the block from
  // launching a second pass; gating by flush keeps a killed pass from ever reaching the map.
  // Bridge writes and zeroes use the same start protocol to allocate a COW working slot; the
  // command only launches on the edge the tile map accepts it, so the slot it names is held.
  assign tm_start_valid_i = !flush_i &&
      ((state_q == S_START) || fast_start_c ||
       ((state_q == S_BRIDGE_START) && is_br_cow_op_q && br_cmd_ready));
  assign tm_start_valid   = tm_start_valid_i;
  assign tm_start_load_i  = (state_q == S_START) ? load_q
                          : fast_start_c ? tile_load_f
                          : (state_q == S_BRIDGE_START) ? (op_q == OP_VMWRITE) : 1'b0;
  assign tm_start_store_i = (state_q == S_START) ? store_q
                          : fast_start_c ? tile_store_f : 1'b0;
  assign tm_start_zero_i  = (state_q == S_START) ? zero_q
                          : fast_start_c ? zero_f
                          : (state_q == S_BRIDGE_START) ? (op_q == OP_VMZERO) : 1'b0;
  // The normal pass launches on the tile map's acceptance; the eviction spill launches on the
  // tile map's request, and keeps `start_valid_i` asserted so the map latches the same victim on
  // this edge. The two are mutually exclusive: `start_ready_o` and `want_evict` disagree by
  // construction (`want_evict` requires `!start_ready_o`). Only the arithmetic pass starts the
  // block; a bridge COW start leaves the block idle for row-level writes.
  assign mx_start_norm  = ((state_q == S_START) || fast_start_c) &&
                          tm_start_valid && tm_start_ready;
  assign mx_start_spill = ((state_q == S_START) || fast_start_c ||
                           ((state_q == S_BRIDGE_START) && is_br_cow_op_q)) &&
                          tm_start_valid && !tm_start_ready && tm_evict_valid;
  // Recall runs the block copy engine with no arithmetic; the map has a committed SRAM home
  // that must move to a shadow so a waiting start or flush can allocate a home.
  assign mx_start_recall = !flush_i && tm_recall_valid && !tm_recall_busy && !mx_busy &&
                           ((state_q == S_START) ||
                            ((state_q == S_BRIDGE_START) && (op_q == OP_VMFLUSH)));
  assign mx_start       = mx_start_norm || mx_start_spill || mx_start_recall;
  // The eviction write-back is done when the block returns idle; hold the ack for exactly one
  // cycle in S_EVICT so the map clears its request and the FSM can retry the waiting pass.
  assign tm_evict_ack = (state_q == S_EVICT) && !mx_busy;
  // The working version is complete when the arithmetic block or the bridge reports done. Only in
  // the owning state, and never across a kill: a completion is for the pass this unit holds.
  assign tm_done_valid = ((state_q == S_RUN) && mx_done && !flush_i) ||
                         ((state_q == S_BRIDGE) && br_done_valid &&
                          ((op_q == OP_VMWRITE) || (op_q == OP_VMZERO)) && !flush_i);
  // The bridge lookup uses the same tile-map read port as a readback request; while a bridge
  // operation owns the unit, the accumulator id comes from that operation's instruction.
  always_comb begin
    tm_q_id = tile_rd_id_i;
    if ((state_q != S_IDLE) && is_br_op_q) tm_q_id = acc_id_q;
  end
  assign tm_pin_valid = is_br_op_q && !flush_i &&
                        ((state_q == S_BRIDGE_START) || (state_q == S_BRIDGE) ||
                         ((state_q == S_EVICT) && is_br_op_q));

  // Bridge command launch: COW start launches on the tile-map accept edge; a bridge read
  // launches as soon as the bridge engine is idle; a flush first asks the tile map to reserve
  // (or reuse) the physical SRAM home and launches on the accept edge. A flush of a shadow with
  // no free home is handed to the map's recall protocol before the bridge starts.
  assign tm_flush_start_valid = !flush_i && (state_q == S_BRIDGE_START) &&
                                (op_q == OP_VMFLUSH) && br_cmd_ready;
  logic [PID_W-1:0] br_cmd_home;
  always_comb begin
    br_cmd_valid      = 1'b0;
    br_cmd_op         = MXBR_READ;
    br_cmd_src_shadow = 1'b0;
    br_cmd_home       = '0;
    if (!flush_i && (state_q == S_BRIDGE_START)) begin
      case (op_q)
        OP_VMREAD: begin
          br_cmd_op         = MXBR_READ;
          br_cmd_valid      = br_cmd_ready;
          br_cmd_src_shadow = (tm_q_map.loc != MXLOC_SRAM);
          br_cmd_home       = tm_q_home;
        end
        OP_VMFLUSH: begin
          br_cmd_op         = MXBR_FLUSH;
          br_cmd_valid      = tm_flush_start_ready;
          br_cmd_src_shadow = (tm_q_map.loc != MXLOC_SRAM);
          br_cmd_home       = tm_flush_home;
        end
        OP_VMWRITE: begin
          br_cmd_op         = MXBR_WRITE;
          br_cmd_valid      = tm_start_valid && tm_start_ready;
          br_cmd_src_shadow = tm_base_shadow;
          br_cmd_home       = tm_start_home;
        end
        OP_VMZERO: begin
          br_cmd_op         = MXBR_ZERO;
          br_cmd_valid      = tm_start_valid && tm_start_ready;
          br_cmd_src_shadow = 1'b0;
          br_cmd_home       = tm_start_home;
        end
        default: ;
      endcase
    end
  end

  sxrv_mx_tilemap #(
      .NTILES    (NTILES),
      .PHYS_TILES(PHYS_TILES),
      .NSLOT     (NSLOT)
  ) i_tilemap (
      .clk_i           (clk_i),
      .rst_ni          (rst_ni),
      .kill_i          (flush_i),
      .pin_valid_i     (tm_pin_valid),
      .pin_id_i        (acc_id_q),
      .flush_done_i    (br_flush_done_valid && !flush_i),
      .flush_done_id_i (br_flush_done_id),
      .q_id_i          (tm_q_id),
      .q_map_o         (tm_q_map),
      .q_home_o        (tm_q_home),
      .q_home_valid_o  (tm_q_home_valid),
      .start_valid_i   (tm_start_valid),
      .start_ready_o   (tm_start_ready),
      .start_id_i      (fast_start_c ? acc_id_f : acc_id_q),
      .start_load_i    (tm_start_load_i),
      .start_store_i   (tm_start_store_i),
      .start_zero_i    (tm_start_zero_i),
      .start_idx_i     (fast_start_c ? disp_req_i.idx : idx_q),
      .start_xid_i     (fast_start_c ? disp_req_i.xid : xid_q),
      .base_shadow_o   (tm_base_shadow),
      .base_slot_o     (tm_base_slot),
      .dst_slot_o      (tm_dst_slot),
      .preserve_base_o (tm_preserve_base),
      .start_home_o    (tm_start_home),
      .base_saved_i    (tm_base_saved),
      .base_zero_o     (tm_base_zero),
      .auto_reload_o   (tm_auto_reload),
      .store_eff_o     (tm_start_store),
      .evict_valid_o   (tm_evict_valid),
      .evict_busy_o    (tm_evict_busy),
      .evict_id_o      (tm_evict_id),
      .evict_home_o    (tm_evict_home),
      .evict_slot_o    (tm_evict_slot),
      .evict_ack_i     (tm_evict_ack),
      .recall_valid_o  (tm_recall_valid),
      .recall_busy_o   (tm_recall_busy),
      .recall_id_o     (tm_recall_id),
      .recall_home_o   (tm_recall_home),
      .recall_slot_o   (tm_recall_slot),
      .recall_ack_i    (tm_recall_ack),
      .flush_start_valid_i(tm_flush_start_valid),
      .flush_start_ready_o(tm_flush_start_ready),
      .flush_start_id_i(acc_id_q),
      .flush_home_o    (tm_flush_home),
      .done_valid_i    (tm_done_valid),
      .done_idx_i      (idx_q),
      .done_xid_i      (xid_q),
      .commit_valid_i  (ret_commit_valid_i),
      .commit_idx_i    (ret_commit_idx_i),
      .commit_xid_i    (ret_commit_xid_i),
      .pending_o       (tm_pending),
      .pending_ready_o (tm_pending_ready_sink),
      .pending_id_o    (tm_pending_id_sink),
      .perf_publish_o  (tm_publish_sink),
      .perf_rollback_o (tm_rollback_sink),
      .perf_evict_o    (tm_evict_sink),
      .perf_reload_o   (tm_reload_sink),
      .perf_recall_o   (tm_recall_sink),
      .perf_alloc_stall_o(tm_alloc_stall_sink)
  );
  assign tm_recall_ack = (state_q == S_RECALL) && mx_recall_done && !mx_busy;
  // The block's control muxes. A normal pass takes its base/destination from the tile map and its
  // load from either the instruction or the map's auto-reload. A spill overrides every arithmetic
  // control: it writes the victim's committed slot back to its SRAM home and runs no k steps.
  logic               mx_load_c;
  logic               mx_store_c;
  logic               mx_zero_c;
  logic               mx_base_shadow_c;
  logic               mx_preserve_c;
  logic [PID_W-1:0]   mx_home_id_c;
  logic               mx_recall_c;
  logic               mx_base_zero_c;
  logic               mx_store_eff;
  logic               mx_spill_c;
  logic [SB-1:0]      mx_src_slot_c;
  logic [3:0]         mx_k_c;

  assign mx_load_c        = mx_start_spill ? 1'b0
                          : mx_start_recall ? 1'b0
                          : fast_start_c ? (tile_load_f || tm_auto_reload)
                          : (load_q || tm_auto_reload);
  // The tile map may downgrade a store over a shadow/invalid accumulator to a resident commit
  // when the physical home pool is full, so the block is told the effective store.
  assign mx_store_c       = (mx_start_spill || mx_start_recall) ? 1'b0 : tm_start_store;
  assign mx_zero_c        = (mx_start_spill || mx_start_recall) ? 1'b0
                          : fast_start_c ? zero_f : zero_q;
  assign mx_base_shadow_c = (mx_start_spill || mx_start_recall) ? 1'b0 : tm_base_shadow;
  assign mx_preserve_c    = (mx_start_spill || mx_start_recall) ? 1'b0 : tm_preserve_base;
  assign mx_home_id_c     = mx_start_spill ? tm_evict_home
                          : mx_start_recall ? tm_recall_home : tm_start_home;
  assign mx_base_zero_c   = (mx_start_spill || mx_start_recall) ? 1'b0 : tm_base_zero;
  assign mx_recall_c      = mx_start_recall;
  assign mx_src_slot_c    = mx_start_spill ? tm_evict_slot
                          : mx_start_recall ? tm_recall_slot : tm_base_slot;
  assign mx_spill_c       = mx_start_spill;
  assign mx_k_c           = mx_start_spill ? 4'd1
                          : mx_start_recall ? 4'd1
                          : fast_start_c ? 4'(k_f) : k_q;

  // Where a readback request's committed version lives, from the map lookup for its accumulator.
  // The block's shadow read and the banked tile's read are both registered on the request edge,
  // and the selection is registered with them so the mux belongs to the same request even if the
  // map moves on the next cycle.
  logic               mx_tile_rd_shadow;
  logic [SB-1:0]      mx_tile_rd_slot;
  logic               mx_rd_shadow_q;
  logic [N-1:0][31:0] mx_shadow_rd_data;

  assign mx_tile_rd_shadow = (tm_q_map.loc != MXLOC_SRAM);
  assign mx_tile_rd_slot   = (tm_q_map.loc == MXLOC_SHADOW1) ? SB'(1) : SB'(0);

  logic               blk_tile_rd_en;
  logic               blk_tile_rd_sel;
  logic [NB-1:0]      blk_tile_rd_idx;
  logic [PID_W-1:0]   blk_tile_rd_id;
  logic [N-1:0][31:0] mx_rd_data_int;
  logic               br_active_bus;

  assign br_active_bus = (state_q == S_BRIDGE) && is_br_op_q;
  assign blk_tile_rd_en  = br_active_bus ? br_row_rd_en  : tile_rd_en_i;
  assign blk_tile_rd_sel = br_active_bus ? 1'b0          : tile_rd_sel_i;
  assign blk_tile_rd_idx = br_active_bus ? NB'(br_row_rd_idx) : tile_rd_idx_i;
  assign blk_tile_rd_id  = tm_q_home;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)
      mx_rd_shadow_q <= 1'b0;
    else if (blk_tile_rd_en)
      mx_rd_shadow_q <= mx_tile_rd_shadow;
  end

  // Two terms, and both are necessary. The latch is what survives a grant that drops mid-drain (a
  // kill, a fault recovery) and what keeps a pass from reading a permission meant for another one.
  // The live term is what keeps the common case free: a lone `vmmacc` is the head of the queue the
  // cycle it is accepted, so its grant is already high when the last k-step fires and the pass goes
  // straight to S_STORE with no parked cycle at all. It is qualified by "this unit is holding an
  // instruction" so a grant that arrives while the unit is idle cannot be captured against the
  // previous instruction's index, which is still in `idx_q` until the next accept overwrites it.
  assign mx_commit = committed_q ||
                     (commit_valid_i && (state_q != S_IDLE) &&
                      (commit_idx_i == idx_q) && (commit_xid_i == xid_q));
  // The claim is frozen for the pass: an operand that is not there is presented as zero for *every*
  // step, so a pass is either fed from one panel or not fed at all. Presenting part of a panel and
  // then switching to zeros halfway would be arithmetic nobody asked for and the block cannot tell.
  assign mx_a     = pass_ok_q ? op_a_data : '0;
  assign mx_b     = pass_ok_q ? op_b_data : '0;

  sxrv_mx_block #(
      .RM (N),
      .RN (N),
      .EPW(EPW),
      .PHYS_TILES(PHYS_TILES)
  ) i_block (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .flush_i      (flush_i),
      .start_i      (mx_start),
      .fmt_i        (fast_start_c ? mx_fmt_e'(fmt_f) : fmt_q),
      .k_i          (mx_k_c),
      .load_i       (mx_load_c),
      .store_i      (mx_store_c),
      .home_id_i    (mx_home_id_c),
      .zero_i       (mx_zero_c),
      .base_zero_i  (mx_base_zero_c),
      .base_shadow_i(mx_base_shadow_c),
      .src_slot_i   (mx_src_slot_c),
      .dst_slot_i   (mx_start_recall ? tm_recall_slot : tm_dst_slot),
      .preserve_base_i(mx_preserve_c),
      .base_saved_o (tm_base_saved),
      .spill_i      (mx_spill_c),
      .recall_i     (mx_recall_c),
      .recall_done_o(mx_recall_done),
      // The M window is the whole tile until the descriptor lands; 0 is the block's "all".
      .m_tail_i     ('0),
      .n_tail_i     (fast_start_c ? n_tail_f : n_tail_q),
      .busy_o       (mx_busy),
      .done_o       (mx_done),
      .commit_i     (mx_commit),
      .commit_wait_o(mx_commit_wait),
      .step_o       (mx_step),
      // The panel store drives the two beats as always-valid, tagged with `mx_step`, and lets
      // the block's own ready decide. A real feed replaces these four assignments; the block's
      // handshake is already the one it will use (A and B independent, a tag per beat).
      .a_valid_i    (mx_busy),
      .a_ready_o    (mx_a_ready),
      .a_data_i     (mx_a),
      .a_tag_i      (mx_step),
      .b_valid_i    (mx_busy),
      .b_ready_o    (mx_b_ready),
      .b_data_i     (mx_b),
      .b_tag_i      (mx_step),
      .acc_wr_en_o  (acc_wr_en),
      .acc_wr_id_o  (acc_wr_id),
      .acc_wr_row_o (acc_wr_row),
      .acc_wr_data_o(acc_wr_data),
      .acc_rd_en_o  (acc_rd_en),
      .acc_rd_id_o  (acc_rd_id),
      .acc_rd_sel_o (acc_rd_sel),
      .acc_rd_idx_o (acc_rd_idx),
      .acc_row_i    (acc_rd_data),
      // The column data of a `.v` read is the same port: one read port, one width, because the
      // tile is square.
      .acc_col_i    (acc_rd_data),
      .tile_rd_en_i (blk_tile_rd_en),
      .tile_rd_sel_i(blk_tile_rd_sel),
      .tile_rd_idx_i(blk_tile_rd_idx),
      .tile_rd_id_i (blk_tile_rd_id),
      .tile_rd_shadow_i(mx_tile_rd_shadow),
      .tile_rd_slot_i(mx_tile_rd_slot),
      .br_wr_en_i   (br_row_wr_en),
      .br_wr_sram_i (br_row_wr_sram),
      .br_wr_slot_i (br_row_wr_slot),
      .br_wr_id_i   (br_row_wr_id),
      .br_wr_row_i  (br_row_wr_idx),
      .br_wr_data_i (br_row_wr_data),
      .shadow_rd_data_o(mx_shadow_rd_data),
      .tile_o       (tile_o),
      .perf_cycles_o(perf_cycles_o),
      .perf_fedp_active_o  (mx_fedp_active),
      .perf_operand_stall_o(mx_operand_stall),
      .perf_retire_wait_o  (mx_retire_wait)
  );

  // ------------------------------------------------------------------ VMRB bridge engine
  logic [LANES-1:0]    br_drain_en_int;
  logic [REG_W-1:0]    br_drain_reg_int;
  logic [ELEM_W-1:0]   br_drain_elem_int;
  sxrv_mx_bridge #(
      .RM   (N),
      .RN   (N),
      .LANES(LANES),
      .ELEMS(ELEMS),
      .REGS (REGS),
      .NSLOT(NSLOT),
      .NTILES(NTILES),
      .PHYS_TILES(PHYS_TILES)
  ) i_bridge (
      .clk_i             (clk_i),
      .rst_ni            (rst_ni),
      .flush_i           (flush_i),
      .cmd_valid_i       (br_cmd_valid),
      .cmd_ready_o       (br_cmd_ready),
      .cmd_op_i          (br_cmd_op),
      .cmd_acc_id_i      (acc_id_q),
      .cmd_home_id_i     (br_cmd_home),
      .cmd_half_i        (half_q),
      .cmd_layout_i      (layout_q),
      .cmd_vreg_i        (vreg_q),
      .cmd_idx_i         (idx_q),
      .cmd_xid_i         (xid_q),
      .cmd_src_shadow_i  (br_cmd_src_shadow),
      .cmd_dst_slot_i    (tm_dst_slot),
      .row_rd_en_o       (br_row_rd_en),
      .row_rd_idx_o      (br_row_rd_idx),
      .row_rd_data_i     (mx_rd_data_int),
      .row_wr_en_o       (br_row_wr_en),
      .row_wr_sram_o     (br_row_wr_sram),
      .row_wr_slot_o     (br_row_wr_slot),
      .row_wr_id_o       (br_row_wr_id),
      .row_wr_idx_o      (br_row_wr_idx),
      .row_wr_data_o     (br_row_wr_data),
      .fill_en_o         (br_fill_en_o),
      .fill_reg_o        (br_fill_reg_o),
      .fill_elem_o       (br_fill_elem_o),
      .fill_data_o       (br_fill_data_o),
      .fill_be_o         (br_fill_be_o),
      .fill_ready_i      (br_fill_ready_i),
      .drain_en_o        (br_drain_en_int),
      .drain_reg_o       (br_drain_reg_int),
      .drain_elem_o      (br_drain_elem_int),
      .drain_valid_i     (br_drain_valid_i),
      .drain_data_i      (br_drain_data_i),
      .drain_ready_i     (br_drain_ready_i),
      .drain_win_ready_i (br_drain_win_ready_i),
      .flush_done_valid_o(br_flush_done_valid),
      .flush_done_id_o   (br_flush_done_id),
      .busy_o            (br_busy),
      .done_valid_o      (br_done_valid),
      .done_idx_o        (br_done_idx),
      .done_xid_o        (br_done_xid),
      .done_op_o         (br_done_op),
      .perf_busy_cycles_o(br_perf_busy_cycles),
      .perf_fill_stall_o (br_perf_fill_stall),
      .perf_drain_stall_o(br_perf_drain_stall),
      .perf_copy_cycles_o(br_perf_copy_cycles),
      .perf_bytes_o      (br_perf_bytes)
  );

  // ------------------------------------------------------------------ VRF -> operand panel engine
  // The vmpanel.v command state machine issues exactly one command per accepted instruction;
  // the engine stays busy until it pulses done (fault if the target stopped being FREE while
  // staging). The drain port is muxed by state because the unit runs one of bridge or v2p at a
  // time, and the backend selects this unit's drain path only while `bridge_busy_o` is high.
  assign v2p_cmd_valid = (state_q == S_V2P) && !v2p_flush;
  sxrv_mx_v2p #(
      .N    (N),
      .KM   (KMAX),
      .LANES(LANES),
      .ELEMS(ELEMS),
      .REGS (REGS)
  ) i_v2p (
      .clk_i            (clk_i),
      .rst_ni           (rst_ni),
      .flush_i          (v2p_flush),
      .cmd_valid_i      (v2p_cmd_valid),
      .cmd_ready_o      (v2p_cmd_ready),
      .cmd_operand_i    (instr_q[21]),
      .cmd_panel_i      (instr_q[20]),
      .cmd_vreg_i       (vreg_q),
      .panel_state_i    (panel_state_i),
      .commit_ok_i      (mx_commit),
      .drain_en_o       (v2p_drain_en),
      .drain_reg_o      (v2p_drain_reg),
      .drain_elem_o     (v2p_drain_elem),
      .drain_valid_i    (br_drain_valid_i),
      .drain_data_i     (br_drain_data_i),
      .drain_ready_i    (br_drain_ready_i),
      .drain_win_ready_i(br_drain_win_ready_i),
      .byp_valid_o      (byp_valid_o),
      .byp_ready_i      (byp_ready_i),
      .byp_operand_o    (byp_operand_o),
      .byp_panel_o      (byp_panel_o),
      .byp_step_o       (byp_step_o),
      .byp_data_o       (byp_data_o),
      .byp_start_o      (byp_start_o),
      .byp_commit_o     (byp_commit_o),
      .byp1_valid_o     (byp1_valid_o),
      .byp1_step_o      (byp1_step_o),
      .byp1_data_o      (byp1_data_o),
      .byp_abort_o      (byp_abort_o),
      .fill_open_o      (v2p_fill_open),
      .busy_o           (v2p_busy),
      .done_valid_o     (v2p_done_valid),
      .done_fault_o     (v2p_done_fault),
      .wait_cycles_o    (v2p_wait_cycles)
  );
  assign br_drain_en_o   = (state_q == S_V2P) ? v2p_drain_en   : br_drain_en_int;
  assign br_drain_reg_o  = (state_q == S_V2P) ? v2p_drain_reg  : br_drain_reg_int;
  assign br_drain_elem_o = (state_q == S_V2P) ? v2p_drain_elem : br_drain_elem_int;

  assign perf_reload_o             = tm_reload_sink;
  assign perf_bridge_busy_o        = br_perf_busy_cycles;
  assign perf_bridge_fill_stall_o  = br_perf_fill_stall;
  assign perf_bridge_drain_stall_o = br_perf_drain_stall;
  assign perf_bridge_copy_cycles_o = br_perf_copy_cycles;
  assign perf_bridge_bytes_o       = br_perf_bytes;
  assign perf_mxu_wait_rvv_o       = br_perf_fill_stall + br_perf_drain_stall +
                                     v2p_wait_cycles;
  assign perf_fedp_active_o   = mx_fedp_active;
  assign perf_operand_stall_o = mx_operand_stall;
  assign perf_retire_wait_o   = mx_retire_wait;

  // `a_ready_o`/`b_ready_o` are the block's handshake and have no consumer here: the panel store
  // is always able to supply the beat it is asked for, so it never withholds one and never needs
  // to know that its beat was taken. A real feed uses them (they are what tells an SPM stream
  // when to advance); declared as sinks rather than left as open pins.
  /* verilator lint_off UNUSEDSIGNAL */
  logic mx_a_ready_sink;
  logic mx_b_ready_sink;
  /* verilator lint_on UNUSEDSIGNAL */
  assign mx_a_ready_sink = mx_a_ready;
  assign mx_b_ready_sink = mx_b_ready;

  // The bank-conflict view of the tile port is `sxrv_mx_acc`'s own observation output: the acc
  // bench reads it, nothing here does. Declared as a sink rather than left as an open pin, which
  // is what PINCONNECTEMPTY is right to complain about - an unconnected output is a signal
  // nobody is listening to, and saying so here is cheaper than suppressing the warning.
  /* verilator lint_off UNUSEDSIGNAL */
  logic [N-1:0][NB-1:0] acc_bank_sink;
  /* verilator lint_on UNUSEDSIGNAL */

  // Eight tiles, one port, `acc_id` selecting: 32 KiB at N = 32, which is the accumulator pool of
  // reports/16 section 16.8 rather than a new structure. The pool has no validity: the tile map
  // owns which accumulator's committed version lives in a shadow and where every other one lives.
  sxrv_mx_acc_pool #(
      .N    (N),
      .DW   (32),
      .TILES(PHYS_TILES)
  ) i_acc (
      .clk_i     (clk_i),
      .rst_ni    (rst_ni),
      .wr_en_i   (acc_wr_en),
      .wr_id_i   (acc_wr_id),
      .wr_row_i  (acc_wr_row),
      .wr_data_i (acc_wr_data),
      .rd_en_i   (acc_rd_en),
      .rd_id_i   (acc_rd_id),
      .rd_sel_i  (acc_rd_sel),
      .rd_idx_i  (acc_rd_idx),
      .rd_data_o (acc_rd_data),
      .rd_bank_o (acc_bank_sink)
  );

  assign mx_rd_data_int = mx_rd_shadow_q ? mx_shadow_rd_data : acc_rd_data;
  assign tile_rd_data_o = mx_rd_data_int;

  // ------------------------------------------------------------------ dispatch and completion
  // Ready needs the block to be idle, the unit's own sequencer idle and no pending version left in
  // the tile map: a kill that lands during the store leaves the block finishing its write-back (a
  // store cannot be recalled), and a pass whose version is still pending has not committed yet, so
  // a second pass would need a second pending record. Both are refused until they clear.
  // A legal vmmacc accepted with both operands READY takes ownership of the claimed panel for
  // the duration of its pass. It releases the panel on the completion cycle of the operand reads
  // (`mx_done` in S_RUN) or on a kill, whichever comes first; an accepted pass that found no
  // committed panel has nothing to release.
  assign retire_match_c = ret_commit_valid_i &&
                          (ret_commit_idx_i == idx_q) &&
                          (ret_commit_xid_i == xid_q);
  assign op_claim_valid_o = disp_valid_i && disp_ready_o && !flush_i &&
                            (disp_req_i.op == OP_VMMACC) && !pass_fault_f && !noop_f &&
                            op_a_rdy[want_panel_f] && op_b_rdy[want_panel_f];
  assign op_claim_panel_o = want_panel_f;
  // A successful pass consumes its panel pair only when it retires/publishes. A killed
  // speculative consumer does not release the producer's panel: the replay needs it, so the
  // feed is told to cancel ACTIVE back to READY instead.
  assign op_release_now = op_release_auto_i && pass_claimed_q && retire_match_c;
  assign op_release_valid_o = op_release_now;
  assign op_release_panel_o = pass_panel_q;
  assign op_cancel_now = flush_i && pass_claimed_q;
  assign op_cancel_valid_o = op_cancel_now;
  assign op_cancel_panel_o = pass_panel_q;

  assign disp_ready_o = (state_q == S_IDLE) && !mx_busy && !tm_pending && !tm_evict_busy &&
                        !br_busy && !v2p_busy;
  assign busy_o       = (state_q != S_IDLE) || mx_busy || tm_pending || tm_evict_valid ||
                        br_busy || v2p_busy;
  assign commit_wait_o = mx_commit_wait;
  // Bridge/v2p ownership for the backend's VRF fill/drain arbitration. It covers the
  // lookup/allocation states as well, so a memory unit cannot be accepted while a bridge op
  // reserves the ports, and it stays high through S_V2P so the lane drain mux selects this
  // unit's drain vector (which the mux above points at the v2p engine in that state).
  assign bridge_busy_o = (((state_q == S_BRIDGE_START) || (state_q == S_BRIDGE) ||
                           ((state_q == S_EVICT) && is_br_op_q)) && is_br_op_q) ||
                         (state_q == S_V2P);

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q      <= S_IDLE;
      idx_q        <= '0;
      xid_q        <= '0;
      instr_q      <= '0;
      fault_q      <= 1'b0;
      k_q          <= 4'd1;
      fmt_q        <= MXF_FP8;
      n_tail_q     <= '0;
      load_q       <= 1'b1;
      store_q      <= 1'b1;
      acc_id_q     <= '0;
      recall_ret_bridge_q <= 1'b0;
      zero_q       <= 1'b0;
      op_q         <= OP_NONE;
      half_q       <= 1'b0;
      layout_q     <= MXLAY_NATIVE;
      vreg_q       <= '0;
      perf_q       <= '0;
      committed_q  <= 1'b0;
      evict_abort_q <= 1'b0;
      pass_panel_q <= 1'b0;
      pass_epoch_a_q <= '0;
      pass_epoch_b_q <= '0;
      pass_ok_q    <= 1'b0;
      pass_claimed_q <= 1'b0;
      done_valid_reg_q <= 1'b0;
      done_reg_q       <= '0;
    end else begin
      done_valid_reg_q <= 1'b0;
      done_reg_q       <= '0;
      if (state_q == S_EVICT) begin
        // The spill has already begun and writes a committed version home: a kill must not recall
        // it. Keep draining until the block is idle, acknowledge the tile map for one cycle, and
        // then abort the pass that was waiting for the slot instead of letting it restart.
        if (flush_i) begin
          evict_abort_q <= 1'b1;
          pass_claimed_q <= 1'b0;
        end
        if (flush_i || evict_abort_q)
          committed_q <= 1'b0;
        else if (commit_valid_i && (commit_idx_i == idx_q) && (commit_xid_i == xid_q))
          committed_q <= 1'b1;
        if (!mx_busy) begin
          if (flush_i || evict_abort_q) begin
            state_q       <= S_IDLE;
            committed_q   <= 1'b0;
          end else begin
            state_q       <= is_br_cow_op_q ? S_BRIDGE_START : S_START;
          end
          evict_abort_q <= 1'b0;
        end
      end else if (state_q == S_RECALL) begin
        // A recall is committed state movement (SRAM home -> shadow) that frees a home for a
        // waiting flush. It is not cancelled by a kill; completion acknowledges the map and
        // returns either to the waiting bridge start or aborts if a kill arrived meanwhile.
        if (mx_recall_done) begin
          if (flush_i || evict_abort_q) begin
            state_q <= S_IDLE;
            committed_q <= 1'b0;
          end else begin
            state_q <= recall_ret_bridge_q ? S_BRIDGE_START : S_START;
          end
          evict_abort_q <= 1'b0;
        end else if (flush_i) begin
          evict_abort_q <= 1'b1;
        end
      end else if (flush_i) begin
        // The pass in flight is abandoned whole. The block returns to S_IDLE without storing,
        // so a killed `vmmacc` leaves the accumulator tile exactly as it was: half a dot product
        // is not an intermediate state, it is arithmetic nobody asked for. The completion is
        // suppressed with the state, because the entry this would have completed is the entry
        // the kill already removed.
        //
        // The grant latch goes with it. A permission that outlived the instruction it was granted
        // to would let the next pass write without one, which is the same defect as never having
        // had a gate.
        committed_q   <= 1'b0;
        evict_abort_q <= 1'b0;
        pass_claimed_q <= 1'b0;
        state_q       <= S_IDLE;
      end else begin
        // The grant latch, in every state, because the grant is a level that can arrive before the
        // pass reaches its store as easily as after. An accept clears it (below) so the permission
        // belongs to one instruction and not to a slot.
        if (commit_valid_i && (state_q != S_IDLE) &&
            (commit_idx_i == idx_q) && (commit_xid_i == xid_q))
          committed_q <= 1'b1;
        if (retire_match_c) pass_claimed_q <= 1'b0;
        case (state_q)
          S_IDLE: begin
            if (disp_valid_i && disp_ready_o) begin
              idx_q    <= disp_req_i.idx;
              xid_q    <= disp_req_i.xid;
              instr_q  <= disp_req_i.instr;
              fault_q  <= pass_fault_f;
              k_q      <= 4'(k_f);
              fmt_q    <= mx_fmt_e'(fmt_f);
              n_tail_q <= n_tail_f;
              load_q   <= tile_load_f;
              store_q  <= tile_store_f;
              acc_id_q <= is_br_f ? br_acc_f : acc_id_f;
              zero_q   <= zero_f;
              op_q     <= disp_req_i.op;
              half_q   <= disp_req_i.instr[20];
              layout_q <= mx_layout_e'(is_br_f ? br_layout_f : 2'd0);
              vreg_q   <= br_vreg_f;
              committed_q  <= 1'b0;
              evict_abort_q <= 1'b0;
              recall_ret_bridge_q <= 1'b0;
              // The pass's claim on its operands, taken once: which panel the producer committed
              // last, at which epoch, and whether it is there at all. A faulting or vl = 0 pass never
              // reaches the block, so its claim is irrelevant - but it is taken anyway, because the
              // panel is released on the same path and a claim of zero is the same as no claim.
              pass_panel_q <= want_panel_f;
              pass_epoch_a_q <= op_a_epoch[want_panel_f];
              pass_epoch_b_q <= op_b_epoch[want_panel_f];
              pass_ok_q    <= op_a_rdy[want_panel_f] && op_b_rdy[want_panel_f];
              pass_claimed_q <= (disp_req_i.op == OP_VMMACC) && !pass_fault_f && !noop_f &&
                                op_a_rdy[want_panel_f] && op_b_rdy[want_panel_f];
              state_q  <= (pass_fault_f || noop_f) ? S_REPORT :
                          is_v2p_f ? S_V2P :
                          is_br_f ? S_BRIDGE_START :
                          tm_start_ready ? S_RUN : S_EVICT;
            end
          end
          // One cycle between the accept and the block's start, because the block samples the
          // shape on the start cycle and the fields are registered here. The tile map answers on
          // this cycle: a free slot launches the pass, a full cache raises the victim and launches
          // the spill that drains it, and a pending version holds the request until it retires or
          // is killed.
          S_START: begin
            if (tm_start_ready) begin
              state_q <= S_RUN;
            end else if (tm_recall_valid && mx_start_recall) begin
              state_q <= S_RECALL;
              recall_ret_bridge_q <= 1'b0;
              evict_abort_q <= 1'b0;
            end else if (tm_evict_valid) begin
              state_q       <= S_EVICT;
              evict_abort_q <= 1'b0;
            end
          end
          S_RUN: begin
            if (mx_done) begin
              // The block's completion is the pass's completion; the combinational mux below
              // presents it this cycle and the VIQ samples it on the edge back to IDLE.
              perf_q       <= perf_q + 32'd1;
              state_q      <= S_IDLE;
            end
          end
          S_BRIDGE_START: begin
            if (is_br_cow_op_q) begin
              if (tm_start_valid && tm_start_ready)
                state_q <= S_BRIDGE;
              else if (tm_recall_valid && mx_start_recall) begin
                state_q <= S_RECALL;
                recall_ret_bridge_q <= 1'b1;
                evict_abort_q <= 1'b0;
              end else if (tm_start_valid && !tm_start_ready && tm_evict_valid) begin
                state_q       <= S_EVICT;
                evict_abort_q <= 1'b0;
              end
            end else if (br_cmd_valid) begin
              state_q <= S_BRIDGE;
            end else if (tm_recall_valid && mx_start_recall) begin
              state_q <= S_RECALL;
              recall_ret_bridge_q <= 1'b1;
              evict_abort_q <= 1'b0;
            end
          end
          S_BRIDGE: begin
            if (br_done_valid) state_q <= S_REPORT;
          end
          S_V2P: begin
            // The engine holds the command until it completes; a negative completion (the target
            // stopped being FREE, or the unit refused the encoding) comes back as a fault with
            // cause 2 and the instruction word in tval, like every other matrix illegal.
            // A feed abort/clear (v2p_flush) resets only the engine; the command is reissued on
            // the next idle cycle, so the instruction retries instead of wedging in S_V2P.
            if (v2p_done_valid && !v2p_flush) begin
              fault_q <= v2p_done_fault;
              state_q <= S_REPORT;
            end
          end
          S_REPORT: begin
            done_valid_reg_q <= 1'b1;
            done_reg_q.idx   <= idx_q;
            done_reg_q.xid   <= xid_q;
            done_reg_q.data  <= '0;
            done_reg_q.fault <= fault_q;
            // 2 = illegal instruction. A unit that reports a fault without a cause has it read
            // as an access fault at retirement, which is the one thing a decoder's fault must
            // never look like.
            done_reg_q.cause <= fault_q ? 4'd2 : 4'd0;
            // The matrix unit raises no FP flags: every rounding is RNE by construction and
            // overflow saturates rather than flagging (`sxrv_mx_pe`).
            done_reg_q.flags <= '0;
            done_reg_q.tval  <= fault_q ? {32'h0, instr_q} : '0;
            done_reg_q.vstart<= '0;
            perf_q           <= perf_q + 32'd1;
            state_q          <= S_IDLE;
          end
          default: state_q <= S_IDLE;
        endcase
      end
    end
  end

  assign done_norm_valid_c = (state_q == S_RUN) && mx_done && !flush_i;
  always_comb begin
    done_norm_c         = '0;
    done_norm_c.idx     = idx_q;
    done_norm_c.xid     = xid_q;
    done_norm_c.data    = '0;
    done_norm_c.fault   = fault_q;
    done_norm_c.cause   = fault_q ? 4'd2 : 4'd0;
    done_norm_c.flags   = '0;
    done_norm_c.tval    = fault_q ? {32'h0, instr_q} : '0;
    done_norm_c.vstart  = '0;
  end
  assign done_valid_o = done_norm_valid_c || done_valid_reg_q;
  assign done_o       = done_norm_valid_c ? done_norm_c : done_reg_q;
  // The normal completion is presented in the cycle before perf_q registers its increment, so
  // the observation count includes it on the same edge a registered completion would.
  assign perf_done_o  = perf_q + 32'(done_norm_valid_c);

  // synopsys translate_off
  initial begin
    if ((N < 2) || ((N & (N - 1)) != 0))
      $fatal(1, "sxrv_mxu: N = %0d is not a power of two, and the tile's bank is r ^ c", N);
    if (EPW < 1 || EPW > 8)
      $fatal(1, "sxrv_mxu: EPW = %0d is outside 1..8 (`sxrv_mx_pe`'s word)", EPW);
  end
  // A pass that claimed a panel must be fed by it at every step it runs. The two wires are the
  // store's own validity: the data is zero-masked by `pass_ok_q` above, so a store that stopped
  // presenting would leave a pass computing with zeros halfway through and nothing else would say
  // so. Read here rather than left dangling, and dropped by synthesis with the rest of the block.
  always_ff @(posedge clk_i) begin
    if (rst_ni && (state_q == S_RUN) && pass_ok_q) begin
      if (!op_a_valid)
        $fatal(1, "sxrv_mxu: A's panel stopped presenting at step %0d", mx_step);
      if (!op_b_valid)
        $fatal(1, "sxrv_mxu: B's panel stopped presenting at step %0d", mx_step);
    end
  end
  // synopsys translate_on

endmodule

`endif // SXRV_MXU_SV
