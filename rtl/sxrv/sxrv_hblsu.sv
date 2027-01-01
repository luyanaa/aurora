// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// HBLSU: the unit-stride wide vector load/store path (Phase 1, 64-bit elements).
//
// Element-to-lane mapping. Element e of a vector register lives in lane e / ELEMS at
// element index e % ELEMS (block interleaving). A lane therefore owns one contiguous
// LANE_BYTES window of the vector's memory footprint, so a unit-stride instruction is
// LANES independent AXI bursts of BEATS beats, and the address generator is
// base + lane * LANE_BYTES for the whole burst instead of a per-element adder. That is
// the point of the wide path: one address computation per burst, eight elements per
// beat, and the per-element work is only a lane-local offset.
//
// Length. req_i.vl is honoured at block-interleaved granularity: vector element
// l*ELEMS + i belongs to lane l, element i, so lane l owns the element window
// [l*ELEMS, (l+1)*ELEMS) and transfers clamp(vl - l*ELEMS, 0, ELEMS) of it. A lane with
// nothing to move issues no AR and no AW at all, a lane whose vl ends inside a beat bursts
// only the beats it needs, and that lane's final beat is strobed byte-exactly. A short
// store therefore cannot write past vl and a short load cannot fill past vl. vl = 0 emits
// no memory traffic on either channel and still completes, and an element at or past vl is
// never read from the memory nor written to it by the transfer itself.
//
// Tail and mask policy. Under renaming the destination of a load is a *fresh* physical register, so
// "a load does not write past vl" leaves the tail of that fresh register holding whatever it held.
// No policy allows that: tail-agnostic (vta = 1) permits the old architectural value or all ones,
// and tail-undisturbed (vta = 0) permits only the old value - stale data from some other register is
// neither. The same holds, elementwise, for the elements a mask clears under vma = 1. So the unit
// finishes every load by making the destination complete: an element the transfer did not write is
// filled with all ones when its policy is agnostic, and copied from the old mapping (pr_acc, which
// the sequencer keeps alive exactly when the policy is undisturbed) when it is not. The copy engine
// therefore runs on a per-lane *written bitmap* rather than on a tail range, which is what turns it
// from a tail copy into an arbitrary-pattern fill; it walks the missing granules with a priority
// encoder, one cycle per agnostic granule and two per copied granule, per lane, in parallel, and it
// starts for a lane as soon as that lane's transfer is done. A full-length vta = 1 load does no work
// at all.
//
// Masking. The mask is a packed bit vector (see sxrv_mask_unit): the predicate of element i is bit i
// of v0, so the fetch reads lane 0's granules and the unit instance re-slices them per lane. A
// masked store (vm = 0) gates the write strobes element by element: the beat is still issued, and
// only the bytes of the elements v0 selects are strobed. A masked *load* does not touch memory for
// the elements v0 clears: its bursts are the runs of consecutive beats that hold at least one
// selected granule. Inside a fetched beat the elements v0 clears are written with all ones, which is
// the agnostic value, and the run scan is what keeps a sparse mask from spending bus traffic on the
// gaps: with v0 all ones the scan degenerates to the single burst per lane that an unmasked load has
// always issued.
//
// What this unit is, and is not. It is a *fast path*: wide, mask-aware, and precise at the granule
// for ordinary cacheable memory. Granule precision is not element precision, and the difference is
// real in five places, which is why they are listed here rather than discovered later:
//
//   * page-granular mapping and protection - sufficient, because a 64-byte beat cannot straddle a
//     4 KiB page;
//   * PMP/PMA with sub-beat granularity - not sufficient: a denied 8-byte element inside a permitted
//     beat is still fetched;
//   * MMIO with read side effects - not sufficient: a byte the operation does not want is still read;
//   * a base address that is not bus-width aligned - not supported at all. The burst address is
//     required to be 64-byte aligned, which is stricter than RVV's element alignment, and an
//     unaligned base trips a check rather than being handled;
//   * AXI SLVERR/DECERR on a load R beat is converted to a precise load access fault
//     (cause 5) with `tval` = the beat's address and `vstart` at the first active
//     element of that beat; the unit quiesces the other outstanding bursts before
//     completing. A non-OKAY store B response is converted the same way to a precise
//     store access fault (cause 7) with `tval` = the burst's address and `vstart` at
//     the first active element of that burst, and the remaining outstanding store
//     bursts are quiesced before completion.
//   * `vstart` prestart is honoured for loads and stores: elements below vstart are
//     not fetched (load) or written (store), and the remaining elements resume normally.
//
// The strict path that serves those cases is a second engine, sharing address generation and access
// checks with the HOLSU rather than becoming a third LSU. Until it exists, a caller that needs
// element-exact access must not use this unit - and the sequencer does not yet know how to make that
// distinction, which is the open item reports/15 section 15.31.3 records.
//
// Two datapaths, one dispatch port. req_ready_o is high only while the unit is idle: an
// accepted operation is completed before the next one is accepted (Phase 1 contract).
// Inside the unit the load datapath owns AR/R and the store datapath owns AW/W/B; they
// share no channel, no buffer and no state machine, so the read and write channels are
// already concurrent - the reason there is no load/store arbitration to write. What is
// arbitrated is lane access within a datapath, and both arbiters are round-robin over the
// lanes (see ld_ar_gnt and w_gnt): a store lane has exactly one burst per operation, a load
// lane as many as its mask needs, and a fixed priority would make the last lane's fill the
// critical path of every instruction.
//
// VRF ports. The fill port is the VRF's second write port: fill_en_o is a request and
// fill_ready_i is the grant, so a stalled lane simply repeats the same element, same
// register, same index - no element can be lost or duplicated. The drain port is the
// VRF's synchronous read port: drain_en_o/drain_reg_o/drain_elem_o are presented in
// cycle T and drain_data_i is valid in cycle T+1 (the same element stays addressed if
// the request is held) and the window it answers is a beat, so the store's drain walks beats and
// never consumes data in the cycle it addresses one.

`ifndef SXRV_HBLSU_SV
`define SXRV_HBLSU_SV

module sxrv_hblsu #(
    parameter int unsigned LANES       = sxrv_pkg::SIM_LANES,
    parameter int unsigned ELEMS       = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned VRF_REGS    = sxrv_pkg::VRF_REGS,
    parameter int unsigned AXI_DATA_W  = 512,
    // Width of one element on the bus and in the register file. Every geometric quantity below
    // (elements per beat, bytes per lane window, transfer size, write strobes) is derived from
    // it, so a second element width changes this one number and nothing else here.
    parameter int unsigned ELEM_BITS   = sxrv_pkg::ELEN_BITS,
    // Width of the register file's fill port. A fill carries a whole word, which is two granules,
    // and that is what halves the port occupancy of a beat: a beat is AXI_DATA_W/ELEM_BITS granules
    // and therefore half as many words.
    parameter int unsigned WORD_BITS   = sxrv_pkg::VRF_WORD_BITS,
    parameter int unsigned AXI_ID_W    = 4,
    parameter int unsigned OUTSTANDING = 8,
    // ---------------------------------------------------------------------------
    // Geometry
    // ---------------------------------------------------------------------------
    parameter int unsigned BUS_BYTES  = AXI_DATA_W / 8,            // bytes per beat
    parameter int unsigned EPB        = AXI_DATA_W / ELEM_BITS,    // elements per beat
    parameter int unsigned GPW        = WORD_BITS / ELEM_BITS,     // granules per fill word (2)
    parameter int unsigned G_BE       = ELEM_BITS / 8,             // bytes in a granule
    parameter int unsigned BEATS      = ELEMS / EPB,               // beats per lane burst
    parameter int unsigned LANE_BYTES = ELEMS * (ELEM_BITS / 8),   // lane window
    parameter int unsigned REG_BYTES  = LANES * LANE_BYTES,        // one architectural register
    // Granule strobes. The full mask is every byte; the low mask is the lower element of a granule
    // and is what an operation with an odd element count writes in its last granule.
    parameter logic [ELEM_BITS/8-1:0] BE_FULL = '1,
    parameter logic [ELEM_BITS/8-1:0] BE_LOW  = {{(ELEM_BITS/16){1'b0}}, {(ELEM_BITS/16){1'b1}}},
    parameter int unsigned REG_W      = $clog2(VRF_REGS),
    parameter int unsigned ELEM_W     = $clog2(ELEMS),
    parameter int unsigned LANE_W     = $clog2(LANES),
    parameter int unsigned BEAT_W     = (BEATS > 1) ? $clog2(BEATS) : 1,
    parameter int unsigned CNT_W      = $clog2(BEATS + 1),         // 0 .. BEATS
    parameter int unsigned SUB_W      = $clog2(EPB),               // element in beat
    parameter int unsigned SIZE_LOG   = $clog2(BUS_BYTES),         // AXSIZE of a beat
    parameter int unsigned OUT_W      = 8,                         // outstanding counter
    parameter int unsigned SLOT_W     = (BEATS > 1) ? $clog2(BEATS) : 1,
    parameter int unsigned GRAN_BYTES = ELEM_BITS / 8,             // bytes of one granule
    // AXI4 forbids a burst from crossing a 4 KiB boundary, and a lane window is LANE_BYTES
    // wide, which is not a divisor of a page: a lane whose first beat sits at page offset
    // 0xC00 asked for 2 KiB that spans the page end. PAGE_BEATS is how many beats a page
    // holds, and the run the scan produces is clamped to what is left of the page.
    parameter int unsigned PAGE_BYTES = 4096,
    parameter int unsigned PAGE_BEATS = PAGE_BYTES / BUS_BYTES,
    // Mask geometry. The mask is one bit per element, packed, so one base register's mask is
    // LANES*MAX_EPG*ELEMS bits at the narrowest width (SEW 8). MASK_WORDS bounds the full LMUL=8
    // mask register, which spans physical lane slices when its word index passes ELEMS.
    parameter int unsigned MAX_EPG    = sxrv_pkg::MAX_EPG,
    parameter int unsigned MASK_BITS  = LANES * MAX_EPG * ELEMS,
    parameter int unsigned MASK_WORDS = (8 * MASK_BITS + 63) / 64,
    parameter int unsigned MK_W       = $clog2(MASK_WORDS + 1),
    // Depth of the write-side beat buffer, in beats. It used to have to be BEATS - a whole lane
    // burst - because the gate that admits a new beat did not count the beat arriving in the same
    // cycle, so occupancy could reach ST_FIFO+1 and wrap the write pointer onto the slot the W
    // channel was reading. That gate now counts the arriving beat (st_cap_vld), so occupancy is
    // bounded by ST_FIFO for any depth and the parameter is free. Reports/15 section 15.61 records
    // the correction and measures the depth: at 8 of 16 the unit is 78.3 kGE / 8 224 FF against
    // 183.9 kGE at a full burst's worth.
    parameter int unsigned ST_FIFO    = BEATS,
    parameter int unsigned ST_PTR_W   = $clog2(ST_FIFO),
    // Non-idempotent physical region (MMIO / device / FIFO), [NONIDEM_BASE, NONIDEM_LIMIT).
    // Disabled when NONIDEM_LIMIT == 0. A burst starting in this region is serialized: it may
    // be issued only when no B response is outstanding, and no later address phase begins
    // until its own B response has been accepted. That is the access restriction that keeps a
    // precise store fault's restart from re-writing bursts beyond the faulting one for a
    // device whose writes have side effects. Ordinary RAM keeps the multi-outstanding path.
    // This is a unit-level PMA attribute for now; the SoC/backend instantiation leaves it
    // disabled because the platform PMA map is not implemented.
    parameter logic [63:0] NONIDEM_BASE  = 64'h0,
    parameter logic [63:0] NONIDEM_LIMIT = 64'h0
) (
    input  logic clk_i,
    input  logic rst_ni,
    // Kill: the sequencer's one recovery/redirect signal. See the quiesce note below the
    // declaration of kill_q - a load cannot be recalled once its bursts are on the bus, so the
    // kill stops the writes and lets the bus finish.
    input  logic flush_i,
    // Store commit: this unit may write memory. A store's side effect cannot be undone, so the write
    // phase waits for the sequencer to say the operation is the oldest in the queue - at which point
    // no entry older than it can still fault or be squashed. The grant is latched against the
    // (idx, xid) of the operation this unit accepted, so a grant meant for another entry cannot
    // release this one. A load ignores it: a read may always be discarded.
    input  logic        st_commit_valid_i,
    input  logic [sxrv_pkg::IDX_W-1:0] st_commit_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0] st_commit_xid_i,
    // ------------------------------------------------------------------ address translation
    // The unit translates its own ranges and presents physical addresses; the lookup port is the
    // caller's, because the TLB is shared with the other LSU and with the fetch path. With
    // `xlat_en_i` low - M-mode, or `satp` in Bare - no lookup happens, no address is substituted and
    // the unit behaves exactly as it did before translation existed, which is what keeps every
    // earlier test a statement about the same RTL.
    input  logic                 xlat_en_i,
    input  logic [8:0]           xlat_asid_i,
    output logic                 xlk_valid_o,
    input  logic                 xlk_ready_i,
    output logic [63:0]          xlk_vaddr_o,
    output logic [8:0]           xlk_asid_o,
    output logic                 xlk_is_store_o,
    input  logic                 xlk_rsp_valid_i,
    output logic                 xlk_rsp_ack_o,
    input  logic [43:0]          xlk_rsp_ppn_i,
    input  logic [1:0]           xlk_rsp_size_i,
    input  logic [3:0]           xlk_rsp_cause_i,
    // dispatch from the sequencer: one operation at a time, ready when idle
    input  logic                 req_valid_i,
    output logic                 req_ready_o,
    input  sxrv_pkg::disp_req_t  req_i,
    output logic                 done_valid_o,
    output sxrv_pkg::done_t      done_o,
    // fill path into the per-lane VRF (load)
    output logic [LANES-1:0]                       fill_en_o,
    output logic [LANES-1:0][$clog2(VRF_REGS)-1:0] fill_reg_o,
    output logic [LANES-1:0][$clog2(ELEMS)-1:0]    fill_elem_o,
    // One whole bus beat per lane per cycle, addressed by its first granule. Reports/15 section 15.50
    // measured the alternative: a word-wide port absorbed a beat over four cycles while the bus
    // delivered one per cycle, and the fourth of the operation's latency that cost was the last
    // lane's backlog after the bus had gone quiet.
    output logic [LANES-1:0][EPB*ELEM_BITS-1:0]    fill_data_o,
    // Byte strobes for the fill, per byte of the beat: at SEW 32 the last granule of an odd-length
    // transfer carries one element and must not overwrite the other half, and at SEW 64 a masked-off
    // granule is strobed off while its neighbour is written.
    output logic [LANES-1:0][EPB*ELEM_BITS/8-1:0]  fill_be_o,
    input  logic [LANES-1:0]                       fill_ready_i,
    // drain path out of the per-lane VRF (store)
    output logic [LANES-1:0]                        drain_en_o,
    output logic [LANES-1:0][$clog2(VRF_REGS)-1:0]  drain_reg_o,
    output logic [LANES-1:0][$clog2(ELEMS)-1:0]     drain_elem_o,
    // The drain answers a whole window, one bus beat, in the cycle after it is addressed - the same
    // width the fill side writes. A consumer that wants one granule reads the window it lives in and
    // takes it at its offset: the mask fetch, the tail copy, and the store.
    input  logic [LANES-1:0][EPB*ELEM_BITS-1:0]     drain_data_i,
    // The requested window really arrived. A window the lane could not grant is retried rather than
    // assumed, which is what lets a compute sharing the lane take the ports for a cycle.
    input  logic [LANES-1:0]                        drain_valid_i,
    // The element the drain addresses has been written by its producer. A store that reads a granule
    // its producer has not filled yet would write the old contents of a freshly allocated register
    // to memory, and the drain port has no other back-pressure to say so.
    input  logic [LANES-1:0]                        drain_ready_i,
    // The whole window is present, not just the granule addressed. The store needs that (it writes
    // every granule of the beat); the tail copy and the mask fetch need only their own granule, and
    // holding them to the window would refuse reads the frontier allows - which is how a short
    // vector's tail copy first broke.
    input  logic [LANES-1:0]                        drain_win_ready_i,
    // AXI4 master: one 512-bit data bus, separate read and write channels
    output logic [AXI_ID_W-1:0]   axi_arid_o,
    output logic [31:0]           axi_araddr_o,
    output logic [7:0]            axi_arlen_o,
    output logic [2:0]            axi_arsize_o,
    output logic [1:0]            axi_arburst_o,
    output logic                  axi_arvalid_o,
    input  logic                  axi_arready_i,
    input  logic [AXI_ID_W-1:0]   axi_rid_i,
    input  logic [AXI_DATA_W-1:0] axi_rdata_i,
    input  logic [1:0]            axi_rresp_i,
    input  logic                  axi_rlast_i,
    input  logic                  axi_rvalid_i,
    output logic                  axi_rready_o,
    output logic [AXI_ID_W-1:0]   axi_awid_o,
    output logic [31:0]           axi_awaddr_o,
    output logic [7:0]            axi_awlen_o,
    output logic [2:0]            axi_awsize_o,
    output logic [1:0]            axi_awburst_o,
    output logic                  axi_awvalid_o,
    input  logic                  axi_awready_i,
    output logic [AXI_DATA_W-1:0] axi_wdata_o,
    output logic [AXI_DATA_W/8-1:0] axi_wstrb_o,
    output logic                  axi_wlast_o,
    output logic                  axi_wvalid_o,
    input  logic                  axi_wready_i,
    input  logic [AXI_ID_W-1:0]   axi_bid_i,
    input  logic [1:0]            axi_bresp_i,
    input  logic                  axi_bvalid_i,
    output logic                  axi_bready_o
);

  // ---------------------------------------------------------------------------
  // Length: vl, folded into a per-lane element count and a per-lane burst length
  // ---------------------------------------------------------------------------
  // vl maps to the lanes by the same block interleaving the address mapping uses, so the
  // whole contract is two numbers per lane: how many elements it owns and how many beats
  // of the bus that takes. Both are derived combinationally from op_n_q, which the accept
  // of an operation sets once, so the datapaths never see a vl-dependent compare against
  // a moving counter.
  // A lane owns op_n_e *elements*, which is op_n_q *granules*: one granule per element at SEW 64,
  // two elements per granule at SEW 32. Everything below - beats, the index inside a beat, the
  // buffer layout - keeps counting granules, because a granule is what the bus carries and what
  // the register file stores; only the strobes and the last-element arithmetic need the element
  // count. `op_odd` marks a lane whose final granule carries one element rather than two.
  localparam int unsigned NW = $clog2(MAX_EPG * ELEMS + 1);  // element counter: up to cap_e

  logic [LANES-1:0][3:0]       op_slots;     // valid slots in the last granule (0 = no elements)
  logic [LANES-1:0][ELEM_W:0]  op_n_q;       // granules this lane fills
  logic [LANES-1:0][CNT_W-1:0] op_beats;     // beats this lane bursts (0 .. BEATS)
  logic [LANES-1:0][SUB_W-1:0] op_last_sub;  // last valid granule of the final beat

  logic [1:0]                  epg_shift_q;  // log2(elements per granule): 0..3
  logic [31:0]                 epg;          // elements per granule: 1, 2, 4 or 8

  // clamp(vl - first, 0, cap). The clamp is what makes vl beyond the register geometry
  // and vl short of a lane's window both safe, and what keeps LANE_BYTES an upper bound.
  function automatic logic [NW-1:0] vl_lane_elems(input logic [63:0] vl,
                                                  input logic [63:0] first,
                                                  input int unsigned cap);
    logic [63:0] rem;
    rem = (vl > first) ? (vl - first) : 64'd0;
    return (rem > 64'(cap)) ? NW'(cap) : NW'(rem);
  endfunction

  // ceil(n / EPB). EPB is a power of two, so this is an add and a shift, not a divider,
  // and beats_of(0) is zero - a lane with nothing to move never becomes a burst.
  function automatic logic [CNT_W-1:0] beats_of(input logic [ELEM_W:0] n);
    return CNT_W'((int'(n) + (EPB - 1)) >> SUB_W);
  endfunction

  // Granules one lane writes for a given vl and width: ceil(elements / epg). The accept path and
  // the fill-expectation check both call this, so the copy engine cannot disagree with the
  // transfer about where the tail starts.
  function automatic logic [ELEM_W:0] lane_granules(input logic [63:0] vl, input logic [63:0] first,
                                                    input logic [1:0] shift);
    automatic int unsigned   cap = ELEMS << int'(shift);
    automatic int unsigned   epl = 1 << int'(shift);
    automatic logic [NW-1:0] ne  = vl_lane_elems(vl, first, cap);
    return (ELEM_W + 1)'((int'(ne) + epl - 1) >> int'(shift));
  endfunction

  // Number of valid slots in the lane's final granule: the element count modulo epg, with a
  // non-empty count ending exactly on a granule boundary reporting a whole granule.
  function automatic logic [3:0] lane_slots(input logic [63:0] vl, input logic [63:0] first,
                                            input logic [1:0] shift);
    automatic int unsigned   cap = ELEMS << int'(shift);
    automatic int unsigned   epl = 1 << int'(shift);
    automatic logic [NW-1:0] ne  = vl_lane_elems(vl, first, cap);
    if (ne == '0) return 4'd0;
    return 4'(((int'(ne) - 1) & (epl - 1)) + 1);
  endfunction

  // Index, inside its beat, of the last element this lane owns. Equal to EPB-1 whenever
  // the lane's element count is a whole number of beats, which is the full-width case.
  function automatic logic [SUB_W-1:0] last_sub_of(input logic [ELEM_W:0] n);
    return (n == '0) ? '0 : SUB_W'((int'(n) - 1) & (EPB - 1));
  endfunction

  always_comb begin
    epg = 32'd1 << int'(epg_shift_q);
    for (int unsigned l = 0; l < LANES; l++) begin
      op_beats[l]    = beats_of(op_n_q[l]);
      op_last_sub[l] = last_sub_of(op_n_q[l]);
    end
  end

  // ---------------------------------------------------------------------------
  // Dispatch: one accepted operation at a time
  // ---------------------------------------------------------------------------
  logic             busy_q;
  logic             ld_active_q;
  logic             st_active_q;
  // Mask phase: the packed mask bits are read out of lane 0's slice before the transfer
  logic             mk_active_q;
  logic             masked_q;                 // this operation is masked
  logic             vma_q;                    // ... and its masked-off elements are agnostic
  logic             op_ld_q;                  // ... and it is a load (for the phase hand-off)
  logic [REG_W-1:0] mask_reg_q;               // physical register v0 maps to
  logic [MK_W-1:0]  mk_cnt_q;                 // next physical packed word to read
  logic [MK_W-1:0]  mk_word_q;                // ... and the one whose data is arriving now
  logic             mk_cap_q;                 // a packed word arrives this cycle
  logic [LANE_W-1:0] mk_cap_lane_q;           // lane that served the arriving word
  // Ownership, since the software check cannot read intent: every register below is written by
  // exactly one always_ff. The mask phase owns mk_cnt_q/mk_word_q/mk_cap_q/packed_q (reset, accept
  // and its own capture), the completion engine owns cp_phase_q, and the written bitmap owns
  // wr_half. The main control FSM deliberately does not touch them - a second assignment of the
  // same value on reset is still a second driver, and Verilator does not report it.
  logic [8*MASK_BITS-1:0] packed_q;           // full mask register bits, positionally
  logic [MASK_BITS-1:0]   pass_packed_c;      // current pass's slice of the mask
  logic [31:0]            pass_mask_bits_c, pass_mask_shift_c;
  logic             mk_done;
  logic [LANES-1:0][MAX_EPG*ELEMS-1:0] mask_el; // per-element predicate, from sxrv_mask_unit
  logic [LANES-1:0][2*ELEMS-1:0] mask_el_legacy; // the unit's SEW 64/32-compatible view
  logic [LANES-1:0][ELEMS-1:0]   mask_gr;     // per-granule select
  // Completion engine: every granule of the destination ends up written (see the header note)
  logic             ta_q;      // tail-agnostic: the tail may be written with ones
  logic             tu_q;      // tail-undisturbed: the tail comes from the old mapping
  logic [REG_W-1:0] acc_q;
  logic [LANES-1:0][MAX_EPG*ELEMS-1:0] wr_half; // slots the destination already holds
  logic [LANES-1:0]           cp_phase_q;     // 0 = address the read, 1 = write the data back
  logic [sxrv_pkg::IDX_W-1:0] idx_q;
  logic [sxrv_pkg::XID_W-1:0] xid_q;
  logic [63:0]      base_q;
  logic [REG_W-1:0] reg_q;
  // Multi-pass register-group state: the original request base and total vl, the
  // captured destination/source group mappings, and the current/group pass index.
  logic [63:0]      base_orig_q;
  logic [63:0]      vl_total_q;
  logic [3:0]       lmul_regs_q;
  logic [2:0]       pass_q, last_pass_q;
  sxrv_pkg::pr_group_t dst_g_q, old_g_q;
  logic             op_mem_q;
  logic             accept;

  assign req_ready_o = !busy_q;
  assign accept      = req_valid_i && req_ready_o;

  // The width field of a vector load/store is funct3: 111/110/101/000 for 64/32/16/8-bit. vtype's
  // SEW is the configuration the instruction was issued under - the sequencer captures it into the
  // queue entry at accept, so this is a per-instruction comparison and not a level comparison
  // against whatever the last configuration happened to be.
  logic [1:0]       req_shift;
  logic             width_ok;
  logic [2:0]       width_f3;
  always_comb begin
    case (sxrv_pkg::sxrv_vtype_sew_impl(req_i.vtype))
      8:       width_f3 = sxrv_pkg::WIDTH_8;
      16:      width_f3 = sxrv_pkg::WIDTH_16;
      32:      width_f3 = sxrv_pkg::WIDTH_32;
      default: width_f3 = sxrv_pkg::WIDTH_64;
    endcase
    req_shift = sxrv_pkg::sxrv_vtype_epg_shift(req_i.vtype);
  end
  // LMUL=1 and fractional LMUL use one architectural register; LMUL=2/4/8 execute as
  // one internal pass per architectural register.  A masked multi-register operation
  // fetches its full mask once, then each pass consumes its slice through sxrv_mask_unit.
  logic lmul_ok;
  logic [6:0] lmul8;
  logic [3:0] lmul_regs_f;
  assign lmul8       = sxrv_pkg::sxrv_vtype_lmul8(req_i.vtype);
  assign lmul_regs_f = sxrv_pkg::sxrv_vtype_lmul_regs(req_i.vtype);
  assign lmul_ok     = (lmul8 != 7'd0) && (lmul_regs_f >= 4'd1) && (lmul_regs_f <= 4'd8);
  assign width_ok    = (req_i.instr[14:12] == width_f3) && lmul_ok;
  // vstart >= vl means the instruction updates nothing; treat it as zero length so
  // no burst, translation or fill is issued for the operation.  Otherwise the
  // per-pass prestart boundary below removes the elements below vstart from the
  // transfer and routes them through the old-destination completion path.
  logic [63:0] eff_vl;
  assign eff_vl = (64'(req_i.vstart) >= req_i.vl) ? 64'd0 : req_i.vl;

  // One architectural register holds VLEN/SEW elements at the current SEW.  Each pass
  // addresses the next REG_BYTES chunk of memory and is clamped by the pass-local vl.
  function automatic logic [63:0] pass_vl_of(input logic [63:0] total,
                                             input logic [2:0] p,
                                             input logic [63:0] epr);
    logic [63:0] base, rem;
    begin
      base = 64'(p) * epr;
      rem  = (total > base) ? (total - base) : 64'd0;
      return (rem > epr) ? epr : rem;
    end
  endfunction

  logic [1:0]  epg_shift_cur_c;
  logic [63:0] elem_per_reg_c;
  logic [63:0] pass0_vl_c, next_pass_vl_c, next_pass_base_c;
  logic [2:0]  pass_next_c;
  logic        pass_restart_c;
  logic        pass_xl_go_c, pass_xl_start;
  assign epg_shift_cur_c = accept ? req_shift : epg_shift_q;
  assign elem_per_reg_c  = 64'(LANES) * (64'(ELEMS) << int'(epg_shift_cur_c));
  assign pass0_vl_c      = (eff_vl > elem_per_reg_c) ? elem_per_reg_c : eff_vl;
  assign pass_next_c     = pass_q + 3'd1;
  assign next_pass_base_c = base_orig_q + 64'(pass_next_c) * 64'(REG_BYTES);
  assign next_pass_vl_c  = pass_vl_of(vl_total_q, pass_next_c, elem_per_reg_c);

  // Prestart state.  RVV leaves every element below the architectural vstart
  // undisturbed: a memory access must not touch those elements, and a load
  // destination must receive the old architectural value in them even when
  // vta/vma are agnostic.  vstart is global across a multi-pass group, so the
  // pass-local boundary is derived from the pass base; pre_q is the per-lane
  // element boundary within the current pass and op_e_q is the per-lane
  // element count up to the pass-local vl (the granule counters op_n_q stay
  // for the beat geometry).
  logic [15:0]       vstart_q;
  logic [LANES-1:0][NW-1:0] pre_q;
  logic [LANES-1:0][NW-1:0] op_e_q;

  function automatic logic [63:0] pass_prestart(input logic [15:0] vs,
                                                input logic [2:0] p,
                                                input logic [1:0] shift);
    automatic logic [63:0] epr, base, rem;
    begin
      epr  = 64'(LANES) * (64'(ELEMS) << int'(shift));
      base = 64'(p) * epr;
      rem  = (64'(vs) > base) ? (64'(vs) - base) : 64'd0;
      return (rem > epr) ? epr : rem;
    end
  endfunction

  function automatic logic [NW-1:0] lane_prestart(input logic [63:0] pass_pre,
                                                  input int unsigned lane,
                                                  input logic [1:0] shift);
    automatic int unsigned cap;
    automatic logic [63:0] first, off;
    begin
      cap   = ELEMS << int'(shift);
      first = 64'(lane) * 64'(cap);
      off   = (pass_pre > first) ? (pass_pre - first) : 64'd0;
      return (off > 64'(cap)) ? NW'(cap) : NW'(off);
    end
  endfunction

  // First beat of a lane that still has an active element: the beat containing the
  // prestart boundary, or the lane's beat count when every element is below it.  The
  // store side initialises its beat cursors to this so it neither drains, addresses nor
  // writes beats entirely below vstart; a partial beat is strobed off per element.
  function automatic logic [CNT_W-1:0] lane_start_beat(input logic [63:0] vl,
                                                       input logic [63:0] pass_pre,
                                                       input int unsigned lane,
                                                       input logic [1:0] shift);
    automatic int unsigned   cap = ELEMS << int'(shift);
    automatic int unsigned   epl = 1 << int'(shift);
    automatic logic [63:0]   first;
    automatic logic [NW-1:0] ne, pre;
    automatic logic [ELEM_W:0] ng;
    begin
      first = 64'(lane) * 64'(cap);
      ne    = vl_lane_elems(vl, first, cap);
      pre   = lane_prestart(pass_pre, lane, shift);
      ng    = (ELEM_W + 1)'((int'(ne) + epl - 1) >> int'(shift));
      if (int'(pre) >= int'(ne)) return beats_of(ng);
      return CNT_W'(int'(pre) >> (SUB_W + int'(shift)));
    end
  endfunction

  // A beat/read error is converted to a precise load access fault rather than
  // asserted: the bus model answers DECERR outside its array, and a vector load
  // that reaches that address has to trap at the element it was about to fetch.
  logic              err_q;
  logic              err_xlat_q;      // the latched fault came from the translator, not a bus error
  logic [3:0]        err_cause_q;
  logic [63:0]       err_tval_q;
  logic [15:0]       err_vstart_q;
  logic              err_now;
  logic [63:0]       pass_floor_global_c;
  logic [63:0]       pass0_pre_c, next_pass_pre_c, cur_pass_pre_c;

  // A masked load under vma = 0 leaves the masked-off elements holding their previous architectural
  // value. The completion engine already copies granules out of the old mapping for an undisturbed
  // tail, and a masked-off element is the same operation at a different place, so the two policies
  // share one rule: a half the transfer did not write is filled from the old mapping when its
  // policy says undisturbed, and with ones when it says agnostic. mask_ok therefore no longer
  // exists - vma = 0 is served rather than refused - and only the width agreement can refuse an
  // operation at accept.

  logic             op_is_ld;
  logic             op_is_st;
  assign op_is_ld = (req_i.op == sxrv_pkg::OP_VLD);
  assign op_is_st = (req_i.op == sxrv_pkg::OP_VST);

  // ---------------------------------------------------------------------------
  // Translation, and why the fault is not decided at accept
  //
  // The unit asks `sxrv_xlate` for the mapping of the range it is about to touch and presents
  // physical addresses from `paddr_o`, so both bus channels carry translated addresses and neither
  // datapath knows translation exists. The state that matters is one bit: `xl_map_q` says the
  // mapping in the translator's slots describes *this* operation, and until it is set the datapaths
  // do not start - which is the whole of the "wait for the mapping" logic.
  //
  // What a fault does **not** do is refuse the operation at accept. A unit-stride operation covers
  // at most LANES*LANE_BYTES bytes, which is less than a page at this geometry, so it touches at
  // most two pages - but *touching* is not the same as *accessing*: a mask can clear every element
  // in the second page, `vl` can end before it, and RVV says a masked-off or past-`vl` element must
  // not raise the fault its address would raise (reports/15 section 15.117, and the review's
  // section 4.3 for the general rule). So the second page is translated too, and its failure is
  // merely recorded: the operation proceeds and faults only if a burst is actually about to address
  // the unmapped page. The check that enforces it is one comparison per burst, `!xl_mapped` at the
  // address being offered, and it is in the issue path rather than in a state, so a masked-off page
  // cannot fault no matter which of the two pages it is.
  //
  // A fault here is a *late* fault on a store: the beats of the earlier pages have already been
  // written. That is allowed - RVV lets a store trap with some elements done, and `vstart` is
  // exactly the escape hatch - which is why the fault reports where it happened and not merely that
  // it happened.
  // ---------------------------------------------------------------------------
  logic             xlat_needed_q;  // this operation asked for a mapping
  logic             xl_map_q;       // the slots describe this operation and may be used
  logic             xl_busy;
  logic             xl_done;
  logic             xl_fault;
  logic             xl_mapped;      // the address presented on xl_addr is mapped
  logic [63:0]      xl_paddr;
  logic [63:0]      xl_fault_vaddr;
  logic [3:0]       xl_fault_cause;
  logic [31:0]      xl_span_err;
  logic [63:0]      xl_addr;
  logic [63:0]      xl_first_q;     // first active address of the operation being translated
  logic             xl_defer_q;     // masked pass waiting a cycle for its mask slice
  logic [63:0]      xl_mask_base_c; // first selected element's address in the current pass
  logic [63:0]      xl_mask_last_c; // last selected element's last byte in the current pass
  logic             xl_mask_has_c;  // the current pass has at least one selected element
  logic [63:0]      xl_mask_vstart_c;
  logic             xl_map_on;
  logic [63:0]      ld_ar_vaddr;    // the address the read datapath wants
  logic [63:0]      st_aw_vaddr;    // the address the write datapath wants
  logic [3:0]       xl_cause_q;     // what an unmapped page means for this operation

  // Before the mapping is ready the address presented to the translator is the operation's base:
  // that is what decides whether the operation can start at all. After it, it is the address a
  // datapath is about to use, which is what decides whether *that* burst may go out.
  // Before the mapping is ready the address presented to the translator is the first address the
  // operation will actually touch (prestart applied, so an untouched page below it cannot decide the
  // operation faults); after it, it is the address a datapath is about to use.
  assign xl_addr  = xl_map_q ? (op_ld_q ? ld_ar_vaddr : st_aw_vaddr) : xl_first_q;
  assign xl_map_on = xlat_en_i && xl_map_q;

  // The read datapath may offer this address: either translation is off, or the page it lands in
  // was mapped. `ar_lock_q` is excluded because a locked payload was checked when it was offered.
  logic ld_unmapped;
  logic st_unmapped;
  logic [15:0] ld_fault_elem;
  logic [15:0] st_fault_elem;

  // Which element a fault belongs to: the first element of the burst that could not be issued.
  // Block interleaving puts lane l's elements at l*(ELEMS<<shift) + [0, ELEMS<<shift), and each
  // beat carries EPB granules of (1<<shift) elements. A restart from the start of the offending
  // burst re-does nothing the operation had not already finished.  `pass` adds the
  // multi-register pass offset so vstart is the architectural element index.
  function automatic logic [15:0] burst_elem(input logic [LANE_W-1:0] lane, input int unsigned beat,
                                             input logic [1:0] shift,
                                             input logic [2:0] pass = 3'd0);
    automatic int unsigned base_first = ELEMS << int'(shift);
    automatic int unsigned per_beat  = EPB << int'(shift);
    return 16'(int'(pass) * LANES * base_first +
               int'(lane) * base_first + beat * per_beat);
  endfunction

  // First selected element inside one beat of one lane, after prestart/vl and the mask are
  // applied. Returns cap (no element) when the mask clears every element of that beat. This is
  // the precise restart point and fault address; `burst_elem` above only names the beat's first
  // element, which a masked operation may have cleared.
  function automatic int unsigned first_active_idx(input int unsigned lane,
                                                   input int unsigned beat);
    automatic int unsigned shift = int'(epg_shift_q);
    automatic int unsigned cap = ELEMS << shift;
    automatic int unsigned per_beat = EPB << shift;
    automatic int unsigned lo = beat * per_beat;
    automatic int unsigned hi = lo + per_beat;
    automatic int unsigned res = cap;
    for (int unsigned e = 0; e < MAX_EPG * ELEMS; e++) begin
      if ((e < cap) && (e >= lo) && (e < hi) &&
          (e >= int'(pre_q[lane])) && (e < int'(op_e_q[lane])) &&
          (!masked_q || mask_el[lane][e]) && (res == cap))
        res = e;
    end
    return res;
  endfunction

  // The first global element of the current pass that is not prestart.
  logic [63:0] cur_pass_vl_c;
  assign cur_pass_vl_c = pass_vl_of(vl_total_q, pass_q,
      64'(LANES) * (64'(ELEMS) << int'(epg_shift_q)));
  assign pass_floor_global_c = 64'(pass_q) * elem_per_reg_c + cur_pass_pre_c;

  // An accepted operation has to ask for a mapping: it moves elements, translation is on, and
  // `vl` is not zero. Everything else - `vl = 0`, a width mismatch, an operation this unit does not
  // perform - moves nothing, so it has nothing to translate and must not fault on a page it will
  // never touch.
  // Pass-local prestart: global vstart clamped into the pass's element window.
  assign pass0_pre_c     = pass_prestart(req_i.vstart, 3'd0, req_shift);
  assign next_pass_pre_c = pass_prestart(vstart_q, pass_next_c, epg_shift_q);
  assign cur_pass_pre_c  = pass_prestart(vstart_q, pass_q, epg_shift_q);

  logic xlat_go;
  assign xlat_go = xlat_en_i && width_ok && (op_is_ld || op_is_st) &&
                   (pass0_vl_c > pass0_pre_c);
  assign pass_xl_go_c = xlat_en_i && op_mem_q && (next_pass_vl_c > next_pass_pre_c);

  // The mapping is not in yet. The two datapaths are gated on this being low, and the mask phase
  // hands over to them only once it is.
  logic xlat_wait;
  assign xlat_wait = xlat_needed_q && !xl_map_q;

  // The translator answered: either the operation's first page is reachable and the datapaths may
  // start, or nothing is reachable and the operation faults where it would have started.
  // Gated on `busy_q` because a flush abandons the lookup and the translator can still answer for
  // it on the way out: without the gate the answer would start a datapath for an operation that no
  // longer exists.
  logic xl_ok_now;
  logic xl_fail_now;
  assign xl_ok_now   = busy_q && xl_done && xl_mapped;
  assign xl_fail_now = busy_q && xl_done && !xl_mapped;

  logic xl_start, xl_start_mk, xl_start_defer;
  assign xl_start_mk    = mk_done && masked_q && xlat_en_i && op_mem_q && xl_mask_has_c;
  assign xl_start_defer = xl_defer_q && busy_q && xlat_en_i && op_mem_q && xl_mask_has_c;
  assign xl_start = (accept && xlat_go && !req_i.uses_mask) || pass_xl_start ||
                    xl_start_mk || xl_start_defer;

  // ---------------------------------------------------------------------------
  // AXI handshakes, used by both datapaths and by the simulation checks
  // ---------------------------------------------------------------------------
  logic ar_fire, aw_fire, r_fire, w_fire, b_fire;

  // ---------------------------------------------------------------------------
  // Load datapath: run scan, AR arbitration, R accumulation, element fill
  // ---------------------------------------------------------------------------
  // A lane's beats are grouped into runs of consecutive selected beats and one burst is issued per
  // run, so a masked load never addresses a granule it does not fill. A lane has at most one run in
  // flight: its beats are received, drained and only then is the next run announced. That costs the
  // round trip between runs and buys an index that needs no ring - the beat slot inside a run is
  // `run first beat + beat in run`, which is unique because the beat buffers cover a whole lane
  // window. With v0 all ones the scan finds a single run covering the lane, which is exactly the
  // one-burst-per-lane shape an unmasked load has always had.
  logic [LANE_W-1:0]        ld_ar_rr;                        // round-robin base
  logic [LANES-1:0]         ld_run_vld;                      // a run is announced and not yet drained
  logic [LANES-1:0][SLOT_W-1:0] ld_run_b0;                   // its first beat, inside the lane
  logic [LANES-1:0][CNT_W-1:0]  ld_run_nb;                   // its beat count
  logic [LANES-1:0][CNT_W-1:0]  ld_scan;                     // next beat to scan for a run
  logic [LANES-1:0][CNT_W-1:0] ld_rx_num;                    // beats of the run received
  logic [LANES-1:0][CNT_W-1:0] ld_dr_num;                    // beats of the run drained
  logic [ELEM_BITS-1:0]     ld_buf [LANES][BEATS][EPB];
  logic [OUT_W-1:0]         rd_out;                          // bursts not yet closed

  // Beats that hold at least one selected granule, per lane. Granule g is the g-th 64-bit word a
  // lane owns; a granule past the operation's own count is not part of it however the mask bits
  // above vl happen to read.
  logic [LANES-1:0][BEATS-1:0] beat_sel;

  always_comb begin
    beat_sel = '0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned b = 0; b < BEATS; b++) begin
        // A beat is fetched only when at least one active element >= prestart
        // and < vl in it is selected.  Keeping this per-slot makes a partial
        // beat whose first elements are prestart behave exactly like a masked
        // one: the beat is fetched for the live slots, and the fill path keeps
        // its strobes off the prestart slots.
        for (int unsigned k = 0; k < EPB; k++) begin
          if ((int'(b) * EPB + int'(k)) < int'(op_n_q[l])) begin
            for (int unsigned s = 0; s < MAX_EPG; s++) begin
              if ((s < int'(epg)) &&
                  (((int'(b) * EPB + int'(k)) * int'(epg) + int'(s)) >= int'(pre_q[l])) &&
                  (((int'(b) * EPB + int'(k)) * int'(epg) + int'(s)) < int'(op_e_q[l])) &&
                  (!masked_q ||
                   mask_el[l][(int'(b) * EPB + int'(k)) * int'(epg) + int'(s)]))
                beat_sel[l][b] = 1'b1;
            end
          end
        end
      end
  end

  logic [LANES-1:0]         ld_ar_gnt_one;
  logic [LANE_W-1:0]        ld_ar_gnt;
  logic                     ld_ar_any;
  logic [LANES-1:0]         ld_fill_en;

  // Current pass slice of the full mask register for multi-pass masked memory movements.
  always_comb begin
    pass_mask_bits_c  = 32'(LANES) * (32'(ELEMS) << int'(epg_shift_q));
    pass_mask_shift_c = 32'(pass_q) * pass_mask_bits_c;
    pass_packed_c     = '0;
    for (int unsigned b = 0; b < MASK_BITS; b++)
      if ((int'(pass_mask_shift_c) + int'(b)) < (8 * MASK_BITS))
        pass_packed_c[b] = packed_q[int'(pass_mask_shift_c) + int'(b)];
  end

  // The mask unit: one owner of the packed layout, shared with HOLSU and (later) the lane's
  // arithmetic. It is a wire, not a register: epg_shift_q is fixed for the whole operation.
  sxrv_mask_unit #(
      .LANES    (LANES),
      .ELEMS    (ELEMS),
      .ELEM_BITS(ELEM_BITS),
      .MAX_EPG  (MAX_EPG)
  ) i_mask (
      .packed_i    (pass_packed_c),
      .epg_shift_i (epg_shift_q),
      .sew32_i     (1'b0),
      .elem_o      (mask_el_legacy),
      .elem_all_o  (mask_el),
      .gran_o      (mask_gr)
  );

  // The scan itself: the first run at or after the lane's cursor, clipped to the lane's beats.
  logic [LANES-1:0]             run_vld;
  logic [LANES-1:0][SLOT_W-1:0] run_b0;
  logic [LANES-1:0][CNT_W-1:0]  run_nb;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      automatic sxrv_pkg::sxrv_run_t r;
      automatic int unsigned run_off, page_left, beats;
      r = sxrv_pkg::sxrv_mask_run(64'(beat_sel[l]), 8'(ld_scan[l]), 8'(op_beats[l]));
      // Bytes into the page where this run would start, and the beats that fit before the
      // page ends. Clamping is a limit and not a merge: `ld_scan` advances past the run
      // that was issued, so the rest of the run is re-scanned and issued as its own burst
      // against the next page, which is exactly the split the boundary requires.
      run_off   = (int'(base_q[11:0]) + l * int'(LANE_BYTES)
                   + int'(r.first) * int'(BUS_BYTES)) % int'(PAGE_BYTES);
      page_left = (int'(PAGE_BYTES) - run_off) / int'(BUS_BYTES);
      beats     = int'(r.len);
      if (beats > page_left) beats = page_left;
      run_vld[l] = (beats != 0);
      run_b0[l]  = SLOT_W'(r.first);
      run_nb[l]  = CNT_W'(beats);
    end
  end

  // A lane is done with the bus when nothing is in flight and nothing is left to scan.
  logic [LANES-1:0] ld_lane_done;
  always_comb begin
    for (int unsigned l = 0; l < LANES; l++)
      ld_lane_done[l] = !ld_run_vld[l] && !run_vld[l];
  end

  // One AR per lane, rotating priority: lane l issues at most once per operation, so
  // the arbiter only has to pick the first lane still waiting, starting from the
  // rotating base. Iterating the lanes backwards lets the highest-priority pending lane
  // win with the last assignment instead of a nested if.
  always_comb begin
    ld_ar_gnt  = '0;
    ld_ar_any  = 1'b0;
    for (int unsigned i = LANES; i > 0; i--) begin
      int unsigned k;
      k = (int'(ld_ar_rr) + int'(i) - 1) % LANES;
      // A lane is eligible when it has a run to announce and none in flight. A lane with no beats -
      // past vl, or with nothing selected - is not, because AXI has no zero-length burst
      // (arlen = -1 wraps to 255).
      if (ld_active_q && !ld_run_vld[LANE_W'(k)] && run_vld[LANE_W'(k)]) begin
        ld_ar_any = 1'b1;
        ld_ar_gnt = LANE_W'(k);
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Kill: quiesce, not reset
  //
  // A load whose bursts the slave has accepted cannot be recalled - the beats are already on
  // their way, and a master that stops accepting them leaves the slave holding a beat nobody will
  // take, which is a deadlock rather than a rollback (verif/tb_sxrv_hblsu_ar.sv exists because
  // that shape is easy to write). So the kill does the two things that are actually possible:
  // it stops announcing new addresses and stops writing to the register file at once, and it
  // keeps absorbing the beats of the bursts already accepted. When the last of them has closed,
  // the operation retires with a completion the queue drops by its incarnation tag.
  //
  // A store is not killed here. Its AW may already be on the bus, and a store that has announced
  // an address has to finish its W beats or break the protocol; making a store undoable needs the
  // write phase to wait until the store is the oldest operation, which is a commit gate this unit
  // does not have yet (reports/15, section 15.30 item 2). Until then a killed store completes.
  // ---------------------------------------------------------------------------
  logic kill_q;
  logic ld_kill_done;

  // A presented address is not withdrawable: AXI requires ARVALID to stay high until ARREADY, so the
  // kill stops *new* announcements and lets the locked one complete. `ar_stop` therefore has no say
  // over a payload that is already on the wire, and the quiesce is only finished when nothing is
  // locked, nothing is outstanding and no beat is arriving.
  logic ar_stop;

  // A read error quiesces the load the same way a kill does: stop
  // announcing addresses and stop filling, while accepting the beats of the
  // bursts already on the wire.  The architectural fault is reported only
  // after the last outstanding burst closes, so the unit cannot accept a new
  // operation while a late R beat still belongs to the old one.
  assign ar_stop      = flush_i || kill_q || err_q || err_now;
  // Both bus channels convert an error response into a precise architectural fault.
  // A store's error is latched and reported the way a load's is; `st_stop` then blocks
  // new write address phases while the bursts already offered on the wire finish.
  assign err_now      = (r_fire && ld_active_q && op_ld_q && (axi_rresp_i != 2'b00)) ||
                        (b_fire && st_active_q && !op_ld_q && (axi_bresp_i != 2'b00));
  logic  st_stop;
  assign st_stop      = (err_q || err_now) && !op_ld_q;
  // The quiesce is a *load* path: it waits for the bursts already on the wire to close. A store is not
  // quiesced but finished - its W beats continue because the commit's permission survives the kill (see
  // st_go_q) - so a store that reached this path would report a second completion for one operation. The
  // gating on ld_active_q is what keeps the two paths disjoint; the store's own paths are `st_drop` and
  // `op_finish`.
  assign ld_kill_done = kill_q && ld_active_q && (rd_out == '0) && !axi_rvalid_i && !ar_lock_q;

  // A store that has announced nothing is dropped by the kill rather than quiesced (see the control FSM).
  // The two are alternatives, and a cycle in which both fired would complete one operation twice - which
  // is what happened the first time this was written: the store's drop cleared the unit, and on the next
  // cycle the *load* quiesce path, which was still armed, reported a second completion for it.
  logic st_drop;
  assign st_drop = busy_q && st_active_q && flush_i && !st_go_q;

  // Store commit latch. Set when the grant names the operation this unit holds, cleared by an accept
  // (a new operation starts ungranted) and by the kill. It is a latch rather than a wire because the
  // grant is a level in the sequencer and an edge here would be lost between the accept and the first
  // drain.
  logic st_go_q;

  // One owner for the pair. kill_q is the quiesce in progress and is cleared when the bus is quiet;
  // killed_q is the record that this operation was killed, and it survives to the completion cycle
  // so that the invariant checker can tell a dropped destination from a half-written one.
  logic killed_q;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      kill_q   <= 1'b0;
      killed_q <= 1'b0;
    end else if (accept) begin
      kill_q   <= 1'b0;
      killed_q <= 1'b0;
    end else begin
      if (ld_kill_done || st_drop) kill_q <= 1'b0;
      else if (flush_i && busy_q)  kill_q <= 1'b1;
      if (flush_i && busy_q) killed_q <= 1'b1;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)                st_go_q <= 1'b0;
    else if (accept)            st_go_q <= 1'b0;
    // A flush withdraws the permission only while nothing has been announced. Once an address has left
    // this unit the store has to finish its beats or break the protocol - the W channel is gated on
    // this same latch, so clearing it mid-burst stops the data in the middle of a write and leaves the
    // slave waiting for a beat that will never come. That was the shape of the kill path before this
    // section: the comment above said a store that has announced must finish, and the assignment here
    // said the opposite.
    else if (flush_i && (st_aw_done == '0)) st_go_q <= 1'b0;
    else if (st_commit_valid_i && (st_commit_idx_i == idx_q) &&
             (st_commit_xid_i == xid_q)) st_go_q <= 1'b1;
  end

  // ---------------------------------------------------------------------------
  // AR payload lock
  //
  // The arbiter is combinational over the run scan, and since the scan lets a lane announce a second
  // run as soon as its first has drained, the set of lanes waiting for the address channel is no
  // longer frozen by the handshake the way `ld_ar_done` used to freeze it. AXI requires the payload to
  // hold while ARVALID is high and ARREADY is low, so once an address is offered it is latched here
  // and no other lane can be preferred until it is taken.
  //
  // Whether the arbiter *could* have moved it is a separate question from whether it must be allowed
  // to: the focused testbench (verif/tb_sxrv_hblsu_ar.sv) holds ARREADY low across five beat-delay
  // sweep points and never sees the payload move, because the burst that blocks the address channel is
  // also the one whose completion could change the arbiter's mind. That is an argument about this
  // slave's shape, not about the design, so the lock is here rather than in a comment.
  // ---------------------------------------------------------------------------
  logic                    ar_lock_q;
  logic [LANE_W-1:0]       ar_h_lane_q;
  logic [31:0]             ar_h_addr_q;
  logic [7:0]              ar_h_len_q;
  logic [LANE_W-1:0]       ld_ar_eff;      // the lane that owns the presented address

  assign ld_ar_eff = ar_lock_q ? ar_h_lane_q : ld_ar_gnt;

  assign ld_ar_gnt_one = LANES'(1) << ld_ar_eff;

  assign axi_arid_o    = AXI_ID_W'(ld_ar_eff);
  // The virtual address the arbiter chose, and then the physical one the bus carries. Two
  // statements rather than one nested expression, because the second is a *substitution*: the beat
  // offsets are computed in virtual space - that is what the caller's base names - and the page
  // number is replaced, which is the only part of an address a translation changes.
  assign ld_ar_vaddr   = base_q + (64'(ld_ar_gnt) * 64'(LANE_BYTES)) +
                         (64'(run_b0[ld_ar_gnt]) * 64'(EPB) * 64'(GRAN_BYTES));
  assign axi_araddr_o  = ar_lock_q ? ar_h_addr_q
                                   : 32'(xl_map_on ? xl_paddr : ld_ar_vaddr);
  assign axi_arlen_o   = ar_lock_q ? ar_h_len_q : 8'(run_nb[ld_ar_gnt] - CNT_W'(1));
  assign axi_arsize_o  = 3'(SIZE_LOG);
  assign axi_arburst_o = 2'b01;                                     // INCR
  // A burst whose page was not mapped does not go out: it faults the operation instead, and the
  // element it would have started at becomes the restart point. `!ar_lock_q` because a locked
  // payload was checked when it was offered.
  assign ld_unmapped   = ld_active_q && xl_map_on && ld_ar_any && !ar_lock_q && !xl_mapped;
  // The first active element of a burst: its beat start is only the first element when the mask
  // has not cleared it; for masked loads the precise restart point is the first selected element
  // inside the beat, and the fault address follows that element.
  logic [63:0] ld_fault_tval;
  always_comb begin
    automatic int unsigned shift = int'(epg_shift_q);
    automatic int unsigned cap = ELEMS << shift;
    automatic int unsigned per_beat = EPB << shift;
    automatic int unsigned bpe = G_BE >> shift;
    automatic int unsigned l = int'(ld_ar_gnt);
    automatic int unsigned b = int'(run_b0[ld_ar_gnt]);
    automatic int unsigned e = first_active_idx(l, b);
    automatic logic [63:0] ec = 64'(burst_elem(ld_ar_gnt, b, epg_shift_q, pass_q));
    ld_fault_elem = (ec < pass_floor_global_c) ? 16'(pass_floor_global_c) : 16'(ec);
    ld_fault_tval = ld_ar_vaddr;
    if (e < cap) begin
      ld_fault_elem = 16'(int'(pass_q) * LANES * cap + l * cap + e);
      ld_fault_tval = base_q + 64'(l) * 64'(LANE_BYTES) +
                      64'(b) * 64'(BUS_BYTES) +
                      64'(e - b * per_beat) * 64'(bpe);
    end
  end
  // Read credit guard: the outstanding counter is what makes OUTSTANDING a real limit rather than a
  // comment, so raising the parameter later does not need a new arbiter. A locked address is past the
  // gate already - it was offered when the credit was available.
  assign axi_arvalid_o = ld_active_q && !ld_unmapped &&
                         (ar_lock_q || (!ar_stop && ld_ar_any && (rd_out < OUT_W'(OUTSTANDING))));

  assign ar_fire = axi_arvalid_o && axi_arready_i;

  // ---------------------------------------------------------------------------
  // R channel: beats are routed by RID, which the AR arbiter set to the lane index
  // ---------------------------------------------------------------------------
  logic [LANE_W-1:0] rx_lane;
  int unsigned       rx_slot;
  assign rx_lane = axi_rid_i[LANE_W-1:0];

  // The slot is the beat's own place in the lane window, which the run's first beat plus the beat
  // index inside the run names exactly - the buffers span a whole lane, so there is no ring to wrap.
  always_comb rx_slot = int'(ld_run_b0[rx_lane]) + int'(ld_rx_num[rx_lane]);

  // A beat is accepted only while that lane's run is open and still short of its beat count.
  assign axi_rready_o = axi_rvalid_i && ld_active_q && ld_run_vld[rx_lane] &&
                        (ld_rx_num[rx_lane] < ld_run_nb[rx_lane]);

  assign r_fire = axi_rvalid_i && axi_rready_o;

  // Address and architectural element a failing R beat represents. Attribution is to the first
  // selected element of that beat; a masked-off element before it must not name the trap point.
  logic [63:0] err_beat_elem_c, err_tval_c;
  logic [15:0] err_vstart_c;
  always_comb begin
    automatic int unsigned shift = int'(epg_shift_q);
    automatic int unsigned cap = ELEMS << shift;
    automatic int unsigned per_beat = EPB << shift;
    automatic int unsigned bpe = G_BE >> shift;
    automatic int unsigned l = int'(rx_lane);
    automatic int unsigned b = rx_slot;
    automatic int unsigned e = first_active_idx(l, b);
    err_beat_elem_c = 64'(burst_elem(rx_lane, b, epg_shift_q, pass_q));
    err_tval_c      = base_q + 64'(rx_lane) * 64'(LANE_BYTES) +
                      64'(b) * 64'(BUS_BYTES);
    err_vstart_c    = (err_beat_elem_c < pass_floor_global_c)
                      ? 16'(pass_floor_global_c) : 16'(err_beat_elem_c);
    if (e < cap) begin
      err_beat_elem_c = 64'(int'(pass_q) * LANES * cap + l * cap + e);
      err_tval_c      = base_q + 64'(l) * 64'(LANE_BYTES) +
                        64'(b) * 64'(BUS_BYTES) +
                        64'(e - b * per_beat) * 64'(bpe);
      err_vstart_c    = 16'(err_beat_elem_c);
    end
  end

  // ---------------------------------------------------------------------------
  // Fill path: one whole beat per lane per cycle straight out of the beat buffer
  // ---------------------------------------------------------------------------
  // The fill and drain outputs are muxed in one place further down, because three engines share
  // them: the load transfer, the store transfer, and the completion engine. Each produces its own
  // request set, and the mux picks per lane.
  //
  // A beat is eight granules and the port takes all of them at once. That is a *rate* statement and
  // it is the one reports/15 section 15.50 measured: the bus delivers a beat per cycle, so a port
  // that takes a word per cycle absorbs a beat over four, and since the arbiter gives one lane the
  // whole burst before the next lane's turn, the operation's last lane was still draining when the
  // bus had finished. The granules of a beat land in four consecutive banks of the register file
  // under its hash, so the array stays one write per bank per cycle.
  localparam int unsigned FILL_BITS = EPB * ELEM_BITS;
  localparam int unsigned FILL_BE_W = FILL_BITS / 8;

  logic [LANES-1:0][REG_W-1:0]    ld_fill_reg;
  logic [LANES-1:0][ELEM_W-1:0]   ld_fill_elem;
  logic [LANES-1:0][FILL_BITS-1:0] ld_fill_data;
  logic [LANES-1:0][FILL_BE_W-1:0] ld_fill_be;

  // Beat index inside the lane of the beat the fill path is retiring, and which of its granules the
  // operation really owns. Only the operation's own last beat can be short, and it can be short by
  // one granule - the odd-length SEW-32 transfer that ends in the middle of one. A granule past that
  // is tail, the completion engine owns it, and its strobes are zero so the port writes nothing.
  logic [LANES-1:0][CNT_W-1:0] ld_beat_ix;
  logic [LANES-1:0][EPB-1:0]   ld_gran_live;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      ld_beat_ix[l] = CNT_W'(int'(ld_run_b0[l]) + int'(ld_dr_num[l]));
      for (int unsigned k = 0; k < EPB; k++)
        ld_gran_live[l][k] = (ld_beat_ix[l] != (op_beats[l] - CNT_W'(1))) ||
                             (k <= int'(op_last_sub[l]));
    end
  end

  always_comb begin
    ld_fill_reg  = '0;
    ld_fill_elem = '0;
    ld_fill_data = '0;
    ld_fill_be   = '0;
    ld_fill_en   = '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      automatic int unsigned gi = (int'(ld_run_b0[l]) + int'(ld_dr_num[l])) * EPB;
      // A beat is available as soon as it has been received; it stays presented until the register
      // file grants it, so back-pressure repeats a write rather than skipping it.
      //
      // ar_stop is the kill, and it gates the fill in the cycle the kill *arrives* as well as after
      // it: a grant computed from state that the same edge is discarding would already have been
      // written. The core closes the port for the same cycle, and a unit that relies on that alone
      // is a unit that writes a beat whenever it is used without the core in between.
      ld_fill_en[l] = ld_active_q && !ar_stop && ld_run_vld[l] &&
                      (ld_rx_num[l] > ld_dr_num[l]);
      ld_fill_reg[l]  = reg_q;
      // The beat's first granule: beat-aligned by construction, and a beat is a fill window.
      ld_fill_elem[l] = ELEM_W'(gi);
      // Every granule of the beat decides its own strobes and its own value, because each has its
      // own mask bit and its own tail question: a beat is eight independent elements whose only
      // relationship is that they travel on one port.
      for (int unsigned k = 0; k < EPB; k++) begin
        automatic int unsigned gg = gi + k;
        automatic logic [ELEM_BITS-1:0] gran, dat;
        automatic logic [G_BE-1:0]      be;
        gran = ld_buf[l][int'(ld_beat_ix[l])][k];
        dat  = '0;
        be   = '0;
        // Every byte of the granule belongs to one slot: slot s spans G_BE/epg bytes and the
        // slot's element predicate is its own mask bit and its own tail question. The granule is
        // ELEM_BITS/8 bytes, so a byte-level walk is exact for all four widths.
        for (int unsigned b = 0; b < G_BE; b++) begin
          automatic int unsigned s   = int'(b) >> (3 - int'(epg_shift_q));
          automatic int unsigned idx = gg * int'(epg) + s;
          automatic logic        pre_slot, in_op, sel, w;
          automatic logic [7:0]  db;
          // Prestart slots are never written by the transfer: the destination
          // keeps the architectural value through the completion engine.
          // A slot at or past the operation's element count is tail, including
          // the slots of the operation's final granule beyond its valid count.
          pre_slot = (idx < int'(pre_q[l]));
          in_op = (idx < int'(op_e_q[l]));
          sel = masked_q ? mask_el[l][idx] : 1'b1;
          if (pre_slot) begin
            w  = 1'b0;
            db = 8'h00;
          end else if (!in_op) begin
            w  = ta_q;
            db = 8'hFF;
          end else begin
            w  = sel || vma_q;
            db = sel ? gran[b*8 +: 8] : 8'hFF;
          end
          be[b] = w;
          dat[b*8 +: 8] = db;
        end
        ld_fill_data[l][k*ELEM_BITS +: ELEM_BITS] = ld_gran_live[l][k] ? dat : '0;
        ld_fill_be[l][k*G_BE +: G_BE]             = ld_gran_live[l][k] ? be  : '0;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Mask phase: read v0 out of the register file, one granule per lane per cycle
  //
  // The drain port is free here - a load has not started and a store has not either - so the mask
  // arrives through the same port the store datapath and the completion engine use, one cycle after
  // each address. The bits are packed: bit i of the register is the predicate of element i, so the
  // fetch reads whole granules of lane 0's slice and hands them to sxrv_mask_unit, which re-slices
  // them per lane. Two granules at SEW 64 and four at SEW 32, on one lane's port, instead of the 32
  // cycles the first version took to walk every granule of every lane.
  // ---------------------------------------------------------------------------
  logic [LANES-1:0]                   mk_dr_en;
  logic [LANES-1:0][REG_W-1:0]        mk_dr_reg;
  logic [LANES-1:0][ELEM_W-1:0]       mk_dr_elem;
  logic [MK_W-1:0]                    mk_words;
  logic [LANE_W-1:0]                  mk_req_lane_c;
  logic [ELEM_W-1:0]                  mk_req_elem_c;

  // How many packed words this operation needs: all LMUL group elements, one bit per element.
  assign mk_words = MK_W'((int'(lmul_regs_q) * int'(LANES) * int'(ELEMS) * int'(epg) + 63) / 64);
  assign mk_req_lane_c = LANE_W'(int'(mk_cnt_q) / ELEMS);
  assign mk_req_elem_c = ELEM_W'(int'(mk_cnt_q) % ELEMS);

  always_comb begin
    mk_dr_en   = '0;
    mk_dr_reg  = {LANES{REG_W'(0)}};
    mk_dr_elem = '0;
    if (mk_active_q && (mk_cnt_q < mk_words) && (int'(mk_req_lane_c) < LANES)) begin
      mk_dr_en[mk_req_lane_c]   = drain_win_ready_i[mk_req_lane_c];
      mk_dr_reg[mk_req_lane_c]  = mask_reg_q;
      mk_dr_elem[mk_req_lane_c] = mk_req_elem_c;
    end
  end

  // The phase ends one cycle after its last request, because that is when the last packed word
  // arrives - hence the mk_cap_q test as well as the counter.
  assign mk_done = mk_active_q && (mk_cnt_q >= mk_words) && !mk_cap_q;

  // ---------------------------------------------------------------------------
  // Completion engine: whatever the transfer did not write, this writes
  //
  // A destination is complete when it leaves the unit, and no policy lets it skip that: agnostic
  // elements are all ones and undisturbed ones come from the old mapping, while "whatever the fresh
  // physical register happened to hold" is neither. The engine therefore walks the granules that
  // are still missing rather than a tail range, which is also what makes it exact for a masked load
  // - the granules inside a fetched beat that the mask cleared are written by the transfer, and the
  // ones in beats the mask kept off the bus are written here.
  //
  // The granule comes from a priority encoder over the written bitmap, so a complete destination
  // costs one cycle to discover and nothing more; a copied granule costs two (address the old
  // register, write what comes back) and an agnostic one costs one. Per lane, in parallel, and a
  // lane starts as soon as its own transfer is done: a lane past vl fills its tail while the lanes
  // below it are still moving data.
  // ---------------------------------------------------------------------------
  // vl = 0 owns no element, so it owns no granule either: RVV says the destination is not touched,
  // and a completion engine that keyed off the written bitmap alone would happily write 32 granules
  // of ones into a register the operation does not have.
  logic                              ld_touch;
  assign ld_touch = (vl_total_q != 64'd0);

  logic [LANES-1:0]                  cp_vld;        // a granule is still missing on this lane
  logic [LANES-1:0][ELEM_W-1:0]      cp_g;          // ... and this is the lowest one
  logic [LANES-1:0][ELEM_W-1:0]      cp_win;        // the window that granule lives in
  // Per granule of that window: is it missing (in whole or in half), and which halves of it have to
  // come from the old mapping rather than from ones. The engine writes the whole window in one
  // cycle, so these are EPB-wide rather than scalar - which is the whole point of the change.
  logic [LANES-1:0][EPB-1:0]           cp_gr_miss;
  logic [LANES-1:0][EPB*MAX_EPG-1:0]   cp_slot_old;  // one bit per slot: needs the old value
  logic [LANES-1:0]                    cp_read;      // some slot of the window needs the old mapping

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      cp_vld[l] = 1'b0;
      cp_g[l]   = '0;
      // Descending, so the last assignment is the lowest missing granule.
      for (int unsigned g = ELEMS; g > 0; g--) begin
        automatic logic miss_g;
        miss_g = 1'b0;
        for (int unsigned s = 0; s < MAX_EPG; s++)
          if (s < int'(epg))
            miss_g = miss_g || !wr_half[l][(g - 1) * MAX_EPG + s];
        if (miss_g) begin
          cp_vld[l] = 1'b1;
          cp_g[l]   = ELEM_W'(g - 1);
        end
      end
      // Which policy owns a missing slot: a slot in the operation's element range is masked-off and
      // uses the mask policy (vma); a slot past that range, including the unused slots of the last
      // granule, is tail and uses the tail policy (tu). The undisturbed choice copies the old
      // mapping and the agnostic choice writes ones.
      //
      // Measured against op_n_q, the per-lane granule count, and not against a lane's slice: a lane
      // past vl has op_n = 0 and every slot of it is tail. Compared one bit wider than a granule
      // index, because a full lane has ELEMS granules and ELEMS itself does not fit in ELEM_W bits.
      cp_win[l] = ELEM_W'((int'(cp_g[l]) / EPB) * EPB);
      cp_read[l] = 1'b0;
      cp_gr_miss[l] = '0;
      cp_slot_old[l] = '0;
      for (int unsigned k = 0; k < EPB; k++) begin
        automatic int unsigned g = int'(cp_win[l]) + k;
        for (int unsigned s = 0; s < MAX_EPG; s++) begin
          automatic logic valid_s, miss_s, pre_s, below_s, need_old;
          automatic int unsigned idx = g * int'(epg) + s;
          valid_s = (s < int'(epg)) && (g < ELEMS);
          miss_s  = valid_s && !wr_half[l][g * MAX_EPG + s];
          // Prestart elements are always undisturbed, regardless of vta/vma.
          // Within the operation the mask policy decides (vma), past it the
          // tail policy (tu_q) does; the prestart boundary wins over both.
          pre_s   = valid_s && (idx < int'(pre_q[l]));
          below_s = valid_s && (idx < int'(op_e_q[l]));
          need_old = miss_s && (pre_s || (below_s ? !vma_q : tu_q));
          cp_gr_miss[l][k] = cp_gr_miss[l][k] || miss_s;
          cp_slot_old[l][k * MAX_EPG + s] = need_old;
          cp_read[l] = cp_read[l] || need_old;
        end
      end
      cp_vld[l]  = cp_vld[l] && ld_touch;
    end
  end

  logic [LANES-1:0]                  cp_dr_en;
  logic [LANES-1:0][REG_W-1:0]       cp_dr_reg;
  logic [LANES-1:0][ELEM_W-1:0]      cp_dr_elem;
  logic [LANES-1:0]                  cp_fill_en;
  logic [LANES-1:0][REG_W-1:0]       cp_fill_reg;
  logic [LANES-1:0][ELEM_W-1:0]      cp_fill_elem;
  logic [LANES-1:0][FILL_BITS-1:0]   cp_old;         // the old mapping's window, out of the port
  logic [LANES-1:0][FILL_BITS-1:0]   cp_fill_data;
  logic [LANES-1:0][FILL_BE_W-1:0]   cp_fill_be;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) cp_old[l] = drain_data_i[l];
  end

  always_comb begin
    cp_dr_en     = '0;
    cp_dr_reg    = '0;
    cp_dr_elem   = '0;
    cp_fill_en   = '0;
    cp_fill_reg  = '0;
    cp_fill_elem = '0;
    cp_fill_data = '0;
    cp_fill_be   = '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      // A lane's completion starts only when its own transfer is over: until then the granules the
      // transfer is going to write (including the agnostic halves inside a fetched beat) are not
      // knowable, and writing them here would fill a granule twice - once with ones and once with
      // the memory's data.
      //
      // The address stays presented for both cycles - the register file's contract for reading one
      // granule - so a denied fill cannot lose the value.
      // The window the granule lives in, because that is what the port answers; the granule itself is
      // taken out of it one cycle later (cp_dat).
      cp_dr_en[l]     = ld_active_q && ld_lane_done[l] && cp_vld[l] && cp_read[l];
      cp_dr_reg[l]    = acc_q;
      cp_dr_elem[l]   = ELEM_W'((int'(cp_g[l]) / EPB) * EPB);
      cp_fill_en[l]   = ld_active_q && !ar_stop && ld_lane_done[l] && cp_vld[l] &&
                        (cp_read[l] ? cp_phase_q[l] : 1'b1);
      cp_fill_reg[l]  = reg_q;
      // The whole window in one write: every granule the window is missing gets its value and its
      // strobes, every granule already written by the transfer gets none. Two policies, per granule
      // and per half, and the encoder that chose the window is the same one as before - what changed
      // is that it no longer has to run once per granule, which is what a short vector was paying.
      //
      // The value of a half that needs the old mapping comes out of the window read; the value of one
      // that is agnostic is all ones, which is the only thing tail-agnostic permits.
      cp_fill_elem[l] = cp_win[l];
      cp_fill_data[l] = '0;
      cp_fill_be[l]   = '0;
      for (int unsigned k = 0; k < EPB; k++) begin
        automatic int unsigned g = int'(cp_win[l]) + k;
        automatic logic [ELEM_BITS-1:0] old_g = cp_old[l][k*ELEM_BITS +: ELEM_BITS];
        for (int unsigned b = 0; b < G_BE; b++) begin
          automatic int unsigned s = int'(b) >> (3 - int'(epg_shift_q));
          automatic logic o = cp_slot_old[l][k * MAX_EPG + s];
          automatic logic miss_s = (g < ELEMS) && (s < int'(epg)) &&
                                   !wr_half[l][g * MAX_EPG + s];
          cp_fill_data[l][k*ELEM_BITS + b*8 +: 8] = o ? old_g[b*8 +: 8] : 8'hFF;
          cp_fill_be[l][k*G_BE + b] = miss_s;
        end
      end
    end
  end

    // The one place the three engines reach the register file. The copy owns both ports while it
  // runs; otherwise the load owns the fill port and the store owns the drain port, and the two are
  // never active together because an operation is either a load or a store.
  always_comb begin
    fill_en_o   = '0;
    fill_reg_o  = '0;
    fill_elem_o = '0;
    fill_data_o = '0;
    fill_be_o   = '0;
    drain_en_o  = '0;
    drain_reg_o = '0;
    drain_elem_o= '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      if (mk_active_q) begin
        drain_en_o[l]  = mk_dr_en[l];
        drain_reg_o[l] = mk_dr_reg[l];
        drain_elem_o[l]= mk_dr_elem[l];
      end else if (ld_active_q) begin
        // A load owns both ports: the fill port for its beats and, per lane, for the granules the
        // transfer did not reach; the drain port for the old mapping when a missing granule has to
        // be copied rather than set to ones. The transfer wins the fill port because a lane can
        // only be in one of the two states at a time - the completion engine's request exists for a
        // granule the transfer will never write - and a lost cycle there costs progress, not data.
        if (ld_fill_en[l] || !cp_fill_en[l]) begin
          fill_en_o[l]   = ld_fill_en[l];
          fill_reg_o[l]  = ld_fill_reg[l];
          fill_elem_o[l] = ld_fill_elem[l];
          fill_data_o[l] = ld_fill_data[l];
          fill_be_o[l]   = ld_fill_be[l];
        end else begin
          fill_en_o[l]   = cp_fill_en[l];
          fill_reg_o[l]  = cp_fill_reg[l];
          fill_elem_o[l] = cp_fill_elem[l];
          fill_data_o[l] = cp_fill_data[l];
          fill_be_o[l]   = cp_fill_be[l];
        end
        drain_en_o[l]  = cp_dr_en[l];
        drain_reg_o[l] = cp_dr_reg[l];
        drain_elem_o[l]= cp_dr_elem[l];
      end else if (st_active_q) begin
        drain_en_o[l]  = st_dr_en[l];
        drain_reg_o[l] = st_dr_reg[l];
        drain_elem_o[l]= st_dr_elem[l];
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Store datapath: drain reads, beat assembly, AW/W arbitration, B collection
  // ---------------------------------------------------------------------------
  logic [LANES-1:0][CNT_W-1:0] st_end_beat;     // exclusive end beat of the lane (mask-trimmed)
  logic [LANES-1:0][CNT_W-1:0] st_lane_end_c;
  logic [LANES-1:0]            st_aw_done;      // the lane has issued its last address phase
  // A lane's window may straddle a page and an AXI burst may not, so one lane can owe more than
  // one address phase. `st_aw_beats` is how many beats the addresses issued so far cover: the
  // arbiter offers the lane again until it reaches `op_beats`. `w_chunk_q` is the beat count of
  // the chunk in flight, so the data phase knows where its own WLAST is without re-deriving it
  // from a cursor that has already moved.
  logic [LANES-1:0][CNT_W-1:0] st_aw_beats;
  logic [CNT_W-1:0]            w_chunk_q;
  // One B per address phase, so a split lane is owed two: a flag would let the second response
  // arrive after the operation had already been declared done.
  logic [LANES-1:0][CNT_W-1:0] st_b_pend;
  // First beat a lane still owes: the beat containing its prestart boundary, or its beat count
  // when every element is prestart.  `st_aw_beats` and `st_iss_beat` are absolute beat indices
  // starting there, and `st_rd_num` counts the beats drained from that point.
  logic [LANES-1:0][CNT_W-1:0] st_first_beat_q;
  logic [LANES-1:0][CNT_W-1:0] st_lane_start_c;
  logic [LANES-1:0][CNT_W-1:0] st_owed_beats;
  // Start beat of the oldest and next outstanding address phase on each lane, so a non-OKAY B
  // names the burst it answered: same-ID responses are in order, and a lane owes at most two
  // bursts (its window is 256 bytes at this geometry, so it spans at most two pages).
  logic [LANES-1:0][CNT_W-1:0] st_b_first;
  logic [LANES-1:0][CNT_W-1:0] st_b_second;
  logic [LANES-1:0][CNT_W-1:0] st_rd_num;                    // beats pushed to the fifo
  logic [LANES-1:0][CNT_W-1:0] st_iss_beat;                   // beat being addressed
  logic [LANES-1:0][CNT_W-1:0] st_cap_beat;                  // its beat
  logic [LANES-1:0]            st_cap_vld;                   // read issued last cycle
  logic [LANES-1:0]            st_dr_en;
  logic [LANES-1:0][CNT_W-1:0] st_cnt;                       // complete beats queued
  logic [LANES-1:0][ST_PTR_W-1:0] st_wr_ptr;
  logic [LANES-1:0][ST_PTR_W-1:0] st_rd_ptr;
  logic [ELEM_BITS-1:0]        st_buf [LANES][ST_FIFO][EPB];

  logic [LANE_W-1:0]           w_gnt;
  logic                        w_gnt_any;
  logic [LANE_W-1:0]           w_lane;
  logic [LANE_W-1:0]           w_rr;
  logic [BEAT_W-1:0]           w_beat;
  logic [LANE_W-1:0]           b_lane;
  // A non-idempotent burst has been accepted and its B response is still pending. While it
  // is set no new address phase starts, so no later burst can reach memory before the device
  // has answered the serialized one.
  logic                        nonidem_out_q;

  typedef enum logic [1:0] {W_IDLE, W_AW, W_DATA} w_state_e;
  w_state_e w_state;

  function automatic logic [ST_PTR_W-1:0] st_ptr_inc(input logic [ST_PTR_W-1:0] p);
    return ST_PTR_W'((int'(p) + 1) % ST_FIFO);
  endfunction

  function automatic logic addr_nonidem(input logic [63:0] a);
    return (NONIDEM_LIMIT != 64'h0) && (a >= NONIDEM_BASE) && (a < NONIDEM_LIMIT);
  endfunction

  // Beat cursors start at the prestart boundary and beat counts are measured from it; the
  // same rule the load run scan applies by making beat_sel all zero below the boundary.
  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      automatic int unsigned sh = accept ? int'(req_shift) : int'(epg_shift_q);
      automatic int unsigned cap = ELEMS << sh;
      if (accept) begin
        st_lane_start_c[l] = lane_start_beat(pass0_vl_c, pass0_pre_c, l, req_shift);
        st_lane_end_c[l]   = beats_of(lane_granules(pass0_vl_c, 64'(l) * 64'(cap), req_shift));
      end else begin
        st_lane_start_c[l] = lane_start_beat(next_pass_vl_c, next_pass_pre_c, l, epg_shift_q);
        st_lane_end_c[l]   = beats_of(lane_granules(next_pass_vl_c, 64'(l) * 64'(cap), epg_shift_q));
      end
      st_owed_beats[l]   = st_end_beat[l] - st_first_beat_q[l];
    end
  end

  // Mask-trimmed beat span per lane for a translated masked store: leading and trailing beats
  // the mask clears are not addressed. Interior cleared beats stay zero-strobed inside the
  // mapped active range. The default for a lane with no selected element is an empty span.
  logic [LANES-1:0][CNT_W-1:0] st_mask_first_c, st_mask_end_c;
  always_comb begin
    automatic int unsigned shift = int'(epg_shift_q);
    automatic int unsigned cap = ELEMS << shift;
    automatic int unsigned per_beat = EPB << shift;
    automatic int unsigned b = 0;
    automatic int unsigned first_b = 0;
    automatic int unsigned end_b = 0;
    automatic logic found = 1'b0;
    for (int unsigned l = 0; l < LANES; l++) begin
      first_b = int'(op_beats[l]);
      end_b = int'(op_beats[l]);
      found = 1'b0;
      b = 0;
      for (int unsigned e = 0; e < MAX_EPG * ELEMS; e++) begin
        if ((e < cap) && (e >= int'(pre_q[l])) && (e < int'(op_e_q[l])) &&
            mask_el[l][e]) begin
          b = e / per_beat;
          if (!found) first_b = b;
          end_b = b + 1;
          found = 1'b1;
        end
      end
      st_mask_first_c[l] = CNT_W'(first_b);
      st_mask_end_c[l]   = CNT_W'(end_b);
    end
  end

  // Drain address side. A beat is one request, so the only question is whether its buffer slot is
  // free and whether the register file can answer a window this cycle.
  logic [LANES-1:0][REG_W-1:0]  st_dr_reg;
  logic [LANES-1:0][ELEM_W-1:0] st_dr_elem;

  always_comb begin
    st_dr_reg  = '0;
    st_dr_elem = '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      // The address side counts the beats it has *started*, not the beats that have been pushed: a
      // push lands one cycle after the beat is addressed, so st_iss_beat is the walk and st_cnt is
      // the occupancy. The admission test therefore has to add the beat that is in flight:
      // st_cap_vld means one was addressed last cycle and is pushed at the end of this one, holding a
      // slot st_cnt cannot see yet. Counting only st_cnt let occupancy reach ST_FIFO+1, which is a
      // write pointer wrapped onto the slot the W channel was reading - the reason the depth used to
      // be a whole lane burst. With the arriving beat counted the bound is ST_FIFO for every depth
      // (reports/15 section 15.61).
      //
      // Nothing is drained before the commit: draining would fill the W fifo with data the operation
      // is not yet allowed to write.
      // The occupancy test is written in int, not in CNT_W: a depth deeper than a lane burst is a
      // legal configuration and CNT_W cannot hold it, so casting ST_FIFO down would fold the
      // comparison to zero and refuse every beat. That is how the first depth-8 run deadlocked.
      st_dr_en[l]   = st_active_q && st_go_q && (st_iss_beat[l] < st_end_beat[l]) &&
                      ((int'(st_cnt[l]) + int'(st_cap_vld[l])) < int'(ST_FIFO)) &&
                      drain_win_ready_i[l];
      st_dr_reg[l]  = reg_q;
      // The window's first granule: a beat is a window, so the walk is beats and not granules.
      st_dr_elem[l] = ELEM_W'(int'(st_iss_beat[l]) * EPB);
    end
  end

  // Whether the next burst of each lane would start inside the configured non-idempotent
  // region. The current address space here is the untranslated lane address; a platform PMA
  // map, when one exists, replaces this predicate with the physical attribute.
  // With translation on the physical address is the one the burst will carry, and it is only
  // known for the burst being presented (the xlate port answers one address at a time). The
  // candidate gate below therefore uses the virtual predicate only for the untranslated path;
  // on the translated path the exact physical check in W_AW holds the address until every older
  // B response has returned.
  logic [LANES-1:0] st_next_nonidem;
  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      st_next_nonidem[l] = !xl_map_on &&
                           addr_nonidem(base_q + 64'(l) * 64'(LANE_BYTES) +
                                       64'(st_aw_beats[l]) * 64'(BUS_BYTES));
    end
  end

  // AW arbitration, same rotating shape as the AR arbiter: every lane needs exactly
  // one AW per operation.
  always_comb begin
    w_gnt     = '0;
    w_gnt_any = 1'b0;
    for (int unsigned i = LANES; i > 0; i--) begin
      int unsigned k;
      k = (int'(w_rr) + int'(i) - 1) % LANES;
      // Same rule as the AR arbiter: a lane with zero beats has no address phase, so it
      // is not eligible and it also is not owed a B response (see st_lane_done). A bus
      // error stops new address phases; the offered one still completes on the wire.
      // A non-idempotent burst is admitted only with no B outstanding, and while one is
      // outstanding no later address phase (non-idempotent or not) may begin.
      if (st_active_q && st_go_q && !st_stop &&
          (st_aw_beats[LANE_W'(k)] < st_end_beat[LANE_W'(k)]) &&
          !nonidem_out_q &&
          (!st_next_nonidem[LANE_W'(k)] || (st_b_pend == '0))) begin
        w_gnt_any = 1'b1;
        w_gnt     = LANE_W'(k);
      end
    end
  end

  // The chunk the next address phase may carry: whatever the lane still owes, clipped to the
  // page it starts in. The same rule the read side applies to a run, and what makes a straddling
  // store two bursts instead of one illegal one.
  logic [CNT_W-1:0] w_chunk_c;
  always_comb begin
    automatic int unsigned off, left, beats;
    off   = (int'(base_q[11:0]) + int'(w_lane) * int'(LANE_BYTES)
             + int'(st_aw_beats[w_lane]) * int'(BUS_BYTES)) % int'(PAGE_BYTES);
    left  = (int'(PAGE_BYTES) - off) / int'(BUS_BYTES);
    beats = int'(st_end_beat[w_lane]) - int'(st_aw_beats[w_lane]);
    if (beats > left) beats = left;
    w_chunk_c = CNT_W'(beats);
  end

  assign axi_awid_o    = AXI_ID_W'(w_lane);
  assign st_aw_vaddr   = base_q + (64'(w_lane) * 64'(LANE_BYTES))
                         + 64'(st_aw_beats[w_lane]) * 64'(BUS_BYTES);
  // The predicate on the exact burst address: the physical one when translation is live, the
  // virtual one otherwise. While a non-idempotent burst is outstanding no later burst may reach
  // memory before it is answered, so the AW is held until all older B responses have returned.
  logic st_aw_nonidem;
  assign st_aw_nonidem = addr_nonidem(xl_map_on ? xl_paddr : st_aw_vaddr);
  assign axi_awaddr_o  = 32'(xl_map_on ? xl_paddr : st_aw_vaddr);
  assign axi_awlen_o   = 8'(w_chunk_c - CNT_W'(1));
  assign axi_awsize_o  = 3'(SIZE_LOG);
  assign axi_awburst_o = 2'b01;                                     // INCR
  // The same rule as the read side, and for the same reason: a page that was not mapped is not
  // written, it faults. A store that reaches this point having written earlier pages has written
  // them - that is what `vstart` is for.
  // `st_active_q` is not redundant with the state: a fault clears the operation but not the write
  // FSM's state, so a unit that tested the state alone would keep asking the translator about a
  // store that no longer exists and fault the *next* load with a store's address. That is exactly
  // how this line was found - by a load that faulted at an address it never computed.
  assign st_unmapped   = st_active_q && (w_state == W_AW) && xl_map_on && !xl_mapped;
  logic [63:0] st_fault_tval;
  always_comb begin
    automatic int unsigned shift = int'(epg_shift_q);
    automatic int unsigned cap = ELEMS << shift;
    automatic int unsigned per_beat = EPB << shift;
    automatic int unsigned bpe = G_BE >> shift;
    automatic int unsigned l = int'(w_lane);
    automatic int unsigned b = int'(st_aw_beats[w_lane]);
    automatic int unsigned e = first_active_idx(l, b);
    automatic logic [63:0] ec = 64'(burst_elem(w_lane, b, epg_shift_q, pass_q));
    st_fault_elem = (ec < pass_floor_global_c) ? 16'(pass_floor_global_c) : 16'(ec);
    st_fault_tval = st_aw_vaddr;
    if (e < cap) begin
      st_fault_elem = 16'(int'(pass_q) * LANES * cap + l * cap + e);
      st_fault_tval = base_q + 64'(l) * 64'(LANE_BYTES) +
                      64'(b) * 64'(BUS_BYTES) +
                      64'(e - b * per_beat) * 64'(bpe);
    end
  end
  // The grant is locked in w_lane for the whole burst, so the AW of the next lane
  // cannot appear until this lane's WLAST: W beats of one burst never interleave.
  // `st_active_q` also makes a cleared store stop presenting an address (the FSM state
  // survives a fault, as the note above records).
  assign axi_awvalid_o = st_active_q && (w_state == W_AW) && !st_unmapped &&
                         (!st_aw_nonidem || (st_b_pend == '0));

  // A non-OKAY B response names the burst whose oldest outstanding response it is: its
  // address is the burst's first beat and its element is that beat's first active element,
  // clamped up to the pass's prestart boundary exactly as the load-side error does.
  logic [63:0] st_err_beat_elem_c, st_err_tval_c;
  logic [15:0] st_err_vstart_c;
  always_comb begin
    automatic int unsigned shift = int'(epg_shift_q);
    automatic int unsigned cap = ELEMS << shift;
    automatic int unsigned per_beat = EPB << shift;
    automatic int unsigned bpe = G_BE >> shift;
    automatic int unsigned l = int'(b_lane);
    automatic int unsigned b = int'(st_b_first[b_lane]);
    automatic int unsigned e = first_active_idx(l, b);
    st_err_beat_elem_c = 64'(burst_elem(b_lane, b, epg_shift_q, pass_q));
    st_err_tval_c      = base_q + 64'(b_lane) * 64'(LANE_BYTES) +
                         64'(b) * 64'(BUS_BYTES);
    st_err_vstart_c    = (st_err_beat_elem_c < pass_floor_global_c)
                         ? 16'(pass_floor_global_c) : 16'(st_err_beat_elem_c);
    if (e < cap) begin
      st_err_beat_elem_c = 64'(int'(pass_q) * LANES * cap + l * cap + e);
      st_err_tval_c      = base_q + 64'(l) * 64'(LANE_BYTES) +
                           64'(b) * 64'(BUS_BYTES) +
                           64'(e - b * per_beat) * 64'(bpe);
      st_err_vstart_c    = 16'(st_err_beat_elem_c);
    end
  end

  // A store error quiesces once no B remains and the write FSM is not in the middle
  // of a burst; an address phase that was already presented is not withdrawable and is
  // allowed to complete (`w_state == W_AW` with AWVALID high waits for its handshake).
  logic st_err_done;
  assign st_err_done = (st_b_pend == '0) && (w_state != W_DATA) &&
                       ((w_state != W_AW) || !axi_awvalid_o);

  // W channel: one lane's burst at a time, so WLAST and the B it announces belong to
  // exactly one address.
  always_comb begin
    axi_wdata_o = '0;
    for (int unsigned k = 0; k < EPB; k++)
      axi_wdata_o[k*ELEM_BITS +: ELEM_BITS] = st_buf[w_lane][st_rd_ptr[w_lane]][k];
  end

  // Byte-exact strobes. Every beat but a short lane's last one carries the whole bus, so
  // the mask is a constant there and only the final beat of a lane whose element count is
  // not a multiple of EPB narrows to the elements it owns. That is what stops a short
  // store from writing past vl: the bytes of the discarded elements are not strobed, so
  // they are not written even though the beat is on the bus.
  logic [AXI_DATA_W/8-1:0] wstrb_full, wstrb_last;

  always_comb begin
    wstrb_full = {AXI_DATA_W/8{1'b1}};
    wstrb_last = '0;
    for (int unsigned k = 0; k < EPB; k++)
      // A granule inside the burst is full; the last one is full up to the byte of the operation's
      // last valid slot, so a partial final granule writes exactly the elements it owns.
      if (k < int'(op_last_sub[w_lane]))
        wstrb_last[k*8 +: 8] = BE_FULL;
      else if (k > int'(op_last_sub[w_lane]))
        wstrb_last[k*8 +: 8] = '0;
      else
        for (int unsigned b = 0; b < G_BE; b++)
          wstrb_last[k*8 + b] = (int'(b) <
              int'(op_slots[w_lane]) * (G_BE >> int'(epg_shift_q)));
  end

  // The element mask of the beat on the bus: each byte belongs to one slot of its granule, and
  // that slot's predicate is the element's own mask bit. Prestart slots are never written, the
  // same rule the load fill path applies to the destination.
  logic [CNT_W-1:0] w_abs_beat;
  assign w_abs_beat = st_aw_beats[w_lane] - w_chunk_q + CNT_W'(w_beat);
  logic [AXI_DATA_W/8-1:0] wstrb_m;

  always_comb begin
    for (int unsigned k = 0; k < EPB; k++) begin
      automatic int unsigned g = (int'(w_abs_beat) * EPB) + k;
      for (int unsigned b = 0; b < G_BE; b++) begin
        automatic int unsigned s = int'(b) >> (3 - int'(epg_shift_q));
        automatic int unsigned idx = g * int'(epg) + s;
        if (idx < int'(pre_q[w_lane]))
          wstrb_m[k*8 + b] = 1'b0;
        else if (!masked_q)
          wstrb_m[k*8 + b] = 1'b1;
        else
          wstrb_m[k*8 + b] = mask_el[w_lane][idx];
      end
    end
  end

  // A masked store still issues its beats; it just strobes the bytes v0 selects. That is what makes
  // masking a strobe question on the write side rather than a datapath question - and it is also
  // where the write side still differs from the read side, which no longer addresses a beat the mask
  // selects nothing in. Making AW run-based the way AR is would close that, and the machinery is the
  // same; until then a masked store announces its range and strobes zeros inside it, which is a
  // place where an inaccessible page under a cleared element would still fault.
  assign axi_wstrb_o = ((w_abs_beat == (op_beats[w_lane] - CNT_W'(1))) ?
                        wstrb_last : wstrb_full) & wstrb_m;
  assign axi_wvalid_o = (w_state == W_DATA) && (st_cnt[w_lane] != '0) && st_go_q;
  assign axi_wlast_o  = (w_state == W_DATA) && (w_beat == BEAT_W'(w_chunk_q - CNT_W'(1)));

  assign aw_fire = axi_awvalid_o && axi_awready_i;
  assign w_fire  = axi_wvalid_o && axi_wready_i;

  // B channel: one response per AW, so a response is only legal for a lane whose AW was
  // accepted and whose response is still missing.
  assign b_lane      = axi_bid_i[LANE_W-1:0];
  assign axi_bready_o = st_active_q && (|st_b_pend);
  assign b_fire      = axi_bvalid_i && axi_bready_o;

  // ---------------------------------------------------------------------------
  // Beat accounting shared by the datapaths' sequential logic
  // ---------------------------------------------------------------------------
  logic [LANES-1:0]  st_push;
  logic [LANES-1:0]  st_pop;
  logic [LANES-1:0]  st_b_push;
  logic [LANES-1:0]  st_b_pop;
  logic [OUT_W-1:0]  rd_out_nxt;

  // One beat is one push: what the drain side calls a beat and what the fifo holds are the same
  // thing now that a beat is one transfer, so the two counters that had to be kept a cycle apart
  // (st_iss_sub, st_cap_sub) are gone. st_cap_beat survives because the W channel needs to know which
  // beat it is looking at when it builds the strobes of a short one, and the capture side is the
  // last place that knows.
  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      st_push[l]   = st_cap_vld[l] && drain_valid_i[l];
      st_pop[l]    = w_fire && (w_lane == LANE_W'(l));
      st_b_push[l] = aw_fire && (w_lane == LANE_W'(l));
      st_b_pop[l]  = b_fire && (b_lane == LANE_W'(l));
    end
  end

  // One credit per burst, returned by RLAST: counting per beat instead of per burst
  // would wrap the counter and close the credit gate for the rest of the operation.
  always_comb begin
    rd_out_nxt = rd_out;
    if (ar_fire) rd_out_nxt = rd_out + OUT_W'(1);
    if (r_fire && axi_rlast_i) rd_out_nxt = rd_out_nxt - OUT_W'(1);
  end

  // ---------------------------------------------------------------------------
  // Dispatch bookkeeping and completion
  // ---------------------------------------------------------------------------
  logic        ld_clr, st_clr;
  logic [LANES-1:0] st_lane_done;
  logic        ld_finish, st_finish, op_finish, cp_finish;
  logic        err_quiet, st_err_finish;


  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      // A store lane is done when it has retired its own beats. A lane with zero owed beats is
      // done immediately, and it owes no B response because it never issued an AW, which is
      // what lets vl = 0 complete on the cycle after it is accepted. "Owed" counts from the
      // prestart beat, so a lane whose prestart is past its last element also owes nothing.
      st_lane_done[l] = (st_rd_num[l] == st_owed_beats[l]) && (st_cnt[l] == '0) &&
                        ((st_owed_beats[l] == '0) ||
                         (st_aw_done[l] && (st_b_pend[l] == '0)));
    end
  end

  // A load is finished when every lane has emptied its run scan *and* every lane's destination is
  // complete. The two are separate because the completion engine runs behind the transfer, per lane,
  // and a lane with nothing to transfer starts it at once.
  always_comb begin
    cp_finish = 1'b1;
    for (int unsigned l = 0; l < LANES; l++)
      cp_finish = cp_finish && !cp_vld[l];
  end

  assign ld_finish = ld_active_q && (&ld_lane_done) && cp_finish;
  assign st_finish = st_active_q && (&st_lane_done);
  assign op_finish = ld_finish || st_finish;
  // A pass does not advance while a bus error is being quiesced: the operation retires with the
  // fault, not with the next register member.
  assign pass_restart_c = op_finish && (pass_q < last_pass_q) && !flush_i && !kill_q &&
                          !err_q && !err_now;
  assign pass_xl_start  = pass_restart_c && pass_xl_go_c && !masked_q;
  assign ld_clr = (accept && op_is_ld) || (pass_restart_c && op_ld_q) || ld_kill_done;
  // The load and store quiesce conditions mirror each other: the load waits for every accepted
  // R burst to close (the store's `st_err_done` below is the same statement on the write side),
  // and a store error completion resets the write datapath on the same edge as the completion.
  assign err_quiet = op_ld_q ? ((rd_out == '0) && !ar_lock_q && !axi_rvalid_i) : st_err_done;
  assign st_err_finish = err_q && !op_ld_q && st_err_done;
  assign st_clr = (accept && op_is_st) || (pass_restart_c && !op_ld_q) || st_err_finish;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      busy_q       <= 1'b0;
      ld_active_q  <= 1'b0;
      st_active_q  <= 1'b0;
      idx_q        <= '0;
      xid_q        <= '0;
      base_q       <= '0;
      reg_q        <= '0;
      base_orig_q  <= '0;
      vl_total_q   <= '0;
      lmul_regs_q  <= 4'd1;
      pass_q       <= 3'd0;
      last_pass_q  <= 3'd0;
      dst_g_q      <= '0;
      old_g_q      <= '0;
      op_mem_q     <= 1'b0;
      epg_shift_q  <= 2'd0;
      op_n_q       <= '0;
      op_slots     <= '0;
      op_e_q       <= '0;
      pre_q        <= '0;
      vstart_q     <= 16'd0;
      err_q        <= 1'b0;
      err_xlat_q   <= 1'b0;
      err_cause_q  <= 4'd0;
      err_tval_q   <= 64'd0;
      err_vstart_q <= 16'd0;
      xl_first_q   <= 64'd0;
      xl_defer_q   <= 1'b0;
      mk_active_q  <= 1'b0;
      masked_q     <= 1'b0;
      op_ld_q      <= 1'b0;
      mask_reg_q   <= '0;
      vma_q        <= 1'b1;
      ta_q         <= 1'b0;
      tu_q         <= 1'b0;
      acc_q        <= '0;
      done_valid_o <= 1'b0;
      done_o       <= '0;
      xlat_needed_q <= 1'b0;
      xl_map_q      <= 1'b0;
      // `xl_cause_q` is not reset here: it has its own clock process, and a register with two
      // drivers is the defect `make drivers` exists to refuse (reports/15 section 15.117.5).
    end else begin
      // One pulse, one transaction: the pulse is the only completion this unit emits.
      done_valid_o   <= 1'b0;
      done_o.data    <= '0;
      done_o.fault   <= 1'b0;
      done_o.tval    <= '0;
      done_o.vstart  <= '0;
      if (accept && !width_ok) begin
        // Two reasons to refuse an operation at accept. The instruction says how wide its elements
        // are and vtype says what SEW is; RVV requires them to agree, and a unit that ignored the
        // disagreement would either move half an element or move two of them as one. Or the
        // operation is a masked load under vma = 0, which this unit cannot serve yet. Either way,
        // fault on the instruction word in the accept cycle, so the queue is never held behind an
        // operation the unit will not perform.
        busy_q       <= 1'b0;
        done_valid_o <= 1'b1;
        done_o.idx   <= req_i.idx;
        done_o.xid   <= req_i.xid;
        done_o.fault <= 1'b1;
        // Illegal instruction, not a page fault: the sequencer turns a fault with cause 0 into 13,
        // which would describe a mismatched element width as a missing page.
        done_o.cause <= 4'd2;
        done_o.tval  <= {32'h0, req_i.instr};
        // Nothing follows this operation into the datapath: it completes in this cycle.
      end else if (accept && flush_i) begin
        // A flush in the cycle an operation is accepted. The queue that issued it is dropping its whole
        // window at this edge, so this operation has no entry left to complete for: it must touch
        // neither memory nor the register file, and it must not leave the unit busy either. Completing
        // it at once does both, and the completion is dropped by the queue's tag matching because the
        // entry it names is gone.
        //
        // The hole this closes was found while investigating the store deadlock of reports/15 section
        // 15.46: the kill latch below gives `accept` priority over the flush, so a flush coinciding with
        // an accept was swallowed. The unit then started an operation whose queue entry was already
        // gone, and nothing would ever complete it - a store is the only operation that can be *in* the
        // unit without being committable, which is why the symptom looked like a store waiting for a
        // grant that named a different entry.
        busy_q       <= 1'b0;
        ld_active_q  <= 1'b0;
        st_active_q  <= 1'b0;
        mk_active_q  <= 1'b0;
        done_valid_o <= 1'b1;
        done_o.idx   <= req_i.idx;
        done_o.xid   <= req_i.xid;
        done_o.fault <= 1'b0;
      end else if (accept) begin
        busy_q      <= 1'b1;
        idx_q       <= req_i.idx;
        xid_q       <= req_i.xid;
        base_q      <= req_i.rs1;
        base_orig_q <= req_i.rs1;
        vl_total_q  <= eff_vl;
        lmul_regs_q <= lmul_regs_f;
        vstart_q    <= req_i.vstart;
        err_q       <= 1'b0;
        err_xlat_q  <= 1'b0;
        err_cause_q <= 4'd0;
        if (xlat_go) xl_first_q <= xl_base_c;
        pass_q      <= 3'd0;
        last_pass_q <= ((eff_vl != 64'd0) && (op_is_ld || op_is_st) &&
                        (lmul_regs_f > 4'd1)) ? 3'(lmul_regs_f - 4'd1) : 3'd0;
        dst_g_q     <= req_i.pr_dst_g;
        old_g_q     <= req_i.pr_old_g;
        op_mem_q    <= op_is_ld || op_is_st;
        // Register numbers are narrowed to the implemented VRF width. A load writes its
        // destination (vd, pr_dst). A store reads its data register from vs3, which in an
        // RVV store word is the *destination* field [11:7] - the vs2 field holds the store
        // sub-opcode (sumop), not a register. The renamed mapping of that field therefore
        // arrives on pr_acc, and reading pr_src2 here would drain whatever register the
        // field's bit pattern happens to name.
        reg_q       <= REG_W'((op_is_ld ? req_i.pr_dst_g.r[0] : req_i.pr_old_g.r[0]));
        // vl becomes the per-lane element count here, once, so every counter below compares
        // against a register instead of a vl-derived quantity. The granule count is derived from
        // it combinationally, because how many granules a lane's elements occupy depends on the
        // width the operation was issued at - which is settled on this same edge.
        // Both the element count and the granule count are settled on this edge, from the width
        // carried by the *request*: deriving one of them next cycle from a register this edge is
        // still writing gives the two counters different opinions of the operation's width, and a
        // 128-element load then arrives with a granule count that does not fit its counter.
        epg_shift_q <= req_shift;
        // The completion engine needs the old mapping of the destination, which the sequencer only
        // keeps alive for a tail-undisturbed destination - so pr_acc is valid exactly when tu_q is
        // set. vl = 0 never reaches it either: with no element to move the sequencer does not
        // allocate a destination at all, and pr_dst would name a register this operation does not
        // own.
        // vtype[6] is VTA (1 = agnostic) and vtype[7] is VMA. The two are kept as separate
        // registers rather than one inverted flag, because the first version of this unit carried
        // `vta_q = !vtype[6]` under a name that read as "agnostic" and every use inverted it.
        ta_q    <= req_i.vtype[6];
        tu_q    <= !req_i.vtype[6] && (eff_vl != 64'd0);
        vma_q   <= req_i.vtype[7];
        acc_q   <= REG_W'(req_i.pr_old_g.r[0]);
        for (int unsigned l = 0; l < LANES; l++) begin
          automatic logic [1:0]    shift;
          automatic int unsigned   cap;
          shift = req_shift;
          cap   = ELEMS << int'(shift);
          op_n_q[l]   <= lane_granules(pass0_vl_c, 64'(l) * 64'(cap), shift);
          op_slots[l] <= lane_slots(pass0_vl_c, 64'(l) * 64'(cap), shift);
          op_e_q[l]   <= vl_lane_elems(pass0_vl_c, 64'(l) * 64'(cap), cap);
          pre_q[l]    <= lane_prestart(pass0_pre_c, l, shift);
        end
        // A masked operation reads v0 first, and only then starts its transfer: the mask phase
        // owns the drain port for as long as it runs.
        masked_q    <= req_i.uses_mask;
        mask_reg_q  <= REG_W'(req_i.pr_mask);
        op_ld_q     <= op_is_ld;
        // The mapping is asked for here and the datapaths wait for it. `xlat_go` is the same test
        // the translator's start pulse uses, evaluated from the request in this cycle, so the two
        // cannot disagree about whether this operation needs a mapping.
        xlat_needed_q <= xlat_go && !req_i.uses_mask;
        xl_map_q      <= 1'b0;
        xl_defer_q    <= 1'b0;
        mk_active_q <= req_i.uses_mask && (op_is_ld || op_is_st);
        ld_active_q <= op_is_ld && !req_i.uses_mask && !xlat_go;
        st_active_q <= op_is_st && !req_i.uses_mask && !xlat_go;
        if (flush_i || !(op_is_ld || op_is_st)) begin
          // Nothing starts. Two cases, and the same answer for both: an operation that is not a
          // unit-stride move would never start here at all, and an operation accepted in the very
          // cycle its queue was flushed has no entry left to complete it. The second case is the
          // one that cost a wedged test: `accept` takes priority over the kill branch below, so a
          // store accepted while `flush_i` was high armed the store path and then never saw another
          // flush - no commit can arrive for an entry that no longer exists, and `st_drop` needs a
          // flush that has already gone. The unit then held a store for ever and answered every
          // later request with "not ready". The state to be in is idle, having touched neither
          // memory nor the register file, with a completion the queue drops because the entry it
          // names is gone.
          busy_q       <= 1'b0;
          ld_active_q  <= 1'b0;
          st_active_q  <= 1'b0;
          mk_active_q  <= 1'b0;
          done_valid_o <= 1'b1;
          done_o.idx   <= req_i.idx;
          done_o.xid   <= req_i.xid;
        end
      end else if (err_q || err_now) begin
        // A bus error was returned on the read or write channel. Latch the offending element and
        // address on the first error, then quiesce: stop announcing new addresses, accept the
        // remaining beats of every accepted burst (the load discards them while the store finishes
        // its W beats and collects every pending B), and complete with the precise access fault
        // once that side of the bus is quiet.
        if (!err_q) begin
          err_q        <= 1'b1;
          err_xlat_q   <= 1'b0;
          err_cause_q  <= op_ld_q ? 4'd5 : 4'd7;
          err_tval_q   <= op_ld_q ? err_tval_c : st_err_tval_c;
          err_vstart_q <= op_ld_q ? err_vstart_c : st_err_vstart_c;
        end else if (err_quiet) begin
          err_q        <= 1'b0;
          err_xlat_q   <= 1'b0;
          busy_q       <= 1'b0;
          ld_active_q  <= 1'b0;
          st_active_q  <= 1'b0;
          mk_active_q  <= 1'b0;
          xlat_needed_q <= 1'b0;
          xl_map_q     <= 1'b0;
          xl_defer_q   <= 1'b0;
          done_valid_o <= 1'b1;
          done_o.idx   <= idx_q;
          done_o.xid   <= xid_q;
          done_o.fault <= 1'b1;
          done_o.cause <= err_xlat_q ? err_cause_q : (op_ld_q ? 4'd5 : 4'd7);
          done_o.tval  <= err_tval_q;
          done_o.vstart <= err_vstart_q;
        end
      end else if (xl_fail_now) begin
        // The translator answered and the operation cannot start: its own first page is not
        // reachable. The mask phase, if it is running, has not moved anything yet, so the operation
        // is refused the way the width check refuses one - in the cycle the unit learns it cannot
        // proceed, with a completion the queue turns into a trap.
        busy_q       <= 1'b0;
        ld_active_q  <= 1'b0;
        st_active_q  <= 1'b0;
        mk_active_q  <= 1'b0;
        xl_map_q     <= 1'b0;
        xlat_needed_q <= 1'b0;
        xl_defer_q   <= 1'b0;
        done_valid_o <= 1'b1;
        done_o.idx   <= idx_q;
        done_o.xid   <= xid_q;
        done_o.fault <= 1'b1;
        done_o.cause <= xl_fault ? xl_fault_cause : xl_cause_q;
        done_o.tval  <= xl_fault ? xl_fault_vaddr :
                        ((masked_q && xl_mask_has_c) ? xl_mask_base_c : base_q);
        // The fault is at the first active element of this pass, not element zero of the register
        // (and not a masked-off element before it).
        done_o.vstart <= 16'((masked_q && xl_mask_has_c) ? xl_mask_vstart_c
                                                         : pass_floor_global_c);
      end else if (ld_unmapped || st_unmapped) begin
        // A burst would have addressed a page the operation never obtained. Everything before this
        // burst has been transferred - for a store, written - and `vstart` says where to resume.
        // The bursts already accepted on the bus are still flowing and are owed to the slave: latch
        // the precise fault and stop announcing new addresses, then complete only once that side of
        // the bus is quiet. Clearing `ld_active_q` here instead abandoned the outstanding R beats,
        // so the shared port never accepted them and its next transaction (a PTW PTE read) starved.
        err_q        <= 1'b1;
        err_xlat_q   <= 1'b1;
        err_cause_q  <= xl_cause_q;
        err_tval_q   <= op_ld_q ? ld_fault_tval : st_fault_tval;
        err_vstart_q <= op_ld_q ? ld_fault_elem : st_fault_elem;
      end else if (xl_ok_now) begin
        // The mapping is in and at least its first page is reachable. The datapaths start here
        // unless the mask phase is still running, in which case its completion starts them.
        xl_map_q    <= 1'b1;
        mk_active_q <= mk_active_q && !mk_done;
        ld_active_q <= op_ld_q && (!mk_active_q || mk_done);
        st_active_q <= !op_ld_q && (!mk_active_q || mk_done);
      end else if (flush_i && busy_q && xlat_wait) begin
        // A kill while the mapping is still on its way. Nothing has been announced and no byte has
        // moved, so the operation is dropped rather than quiesced - and it *must* be dropped: the
        // translator abandons its lookup on the same flush, so no answer will ever arrive, and the
        // quiesce path (`ld_kill_done`) is keyed on a datapath that never started. Without this
        // branch the unit stayed busy for ever, which is the one failure a kill must never cause.
        xlat_needed_q <= 1'b0;
        xl_map_q      <= 1'b0;
        xl_defer_q    <= 1'b0;
        busy_q        <= 1'b0;
        ld_active_q   <= 1'b0;
        st_active_q   <= 1'b0;
        mk_active_q   <= 1'b0;
        done_valid_o  <= 1'b1;
        done_o.idx    <= idx_q;
        done_o.xid    <= xid_q;
      end else if (mk_active_q && flush_i) begin
        // Killed during the mask phase: nothing has been transferred and no address has been
        // announced, so the operation can simply be dropped rather than quiesced.
        mk_active_q   <= 1'b0;
        busy_q        <= 1'b0;
        ld_active_q   <= 1'b0;
        st_active_q   <= 1'b0;
        done_valid_o  <= 1'b1;
        done_o.idx    <= idx_q;
        done_o.xid    <= xid_q;
      end else if (st_drop) begin
        // A store that has not been committed has announced nothing: no address has left this unit,
        // because the drain is gated on the commit (`st_go_q`). It is therefore undoable in the only
        // way that matters - it is dropped - and dropping it is required rather than optional: the
        // queue that would have committed it is being flushed, so no commit can ever arrive, and a
        // unit that waits for one holds the memory unit for ever. That is the second half of the
        // deadlock reports/15 section 15.46 describes; the dispatch rule in sxrv_viq is the first.
        st_active_q  <= 1'b0;
        busy_q       <= 1'b0;
        xl_defer_q   <= 1'b0;
        done_valid_o <= 1'b1;
        done_o.idx   <= idx_q;
        done_o.xid   <= xid_q;
      end else if (mk_done) begin
        // The mask is in. An unmasked operation started its translation at accept; a masked one
        // starts it here on the mask-selected range, or skips translation entirely when the mask
        // clears every element (no page is touched, so none may fault).
        mk_active_q <= 1'b0;
        xl_defer_q  <= 1'b0;
        if (masked_q && xlat_en_i && op_mem_q && xl_mask_has_c) begin
          xlat_needed_q <= 1'b1;
          xl_map_q      <= 1'b0;
          ld_active_q   <= 1'b0;
          st_active_q   <= 1'b0;
          xl_first_q    <= xl_mask_base_c;
        end else begin
          xlat_needed_q <= 1'b0;
          xl_map_q      <= 1'b0;
          ld_active_q   <= op_ld_q;
          st_active_q   <= !op_ld_q;
        end
      end else if (xl_defer_q && busy_q) begin
        // A masked pass waited one cycle for its mask slice to advance. Start its translation on
        // the selected range, or start the datapath directly when nothing is selected.
        xl_defer_q <= 1'b0;
        if (xlat_en_i && op_mem_q && xl_mask_has_c) begin
          xlat_needed_q <= 1'b1;
          xl_map_q      <= 1'b0;
          ld_active_q   <= 1'b0;
          st_active_q   <= 1'b0;
          xl_first_q    <= xl_mask_base_c;
        end else begin
          xlat_needed_q <= 1'b0;
          xl_map_q      <= 1'b0;
          ld_active_q   <= op_ld_q;
          st_active_q   <= !op_ld_q;
        end
      end else if (ld_kill_done) begin
        // The last accepted burst has closed: the operation retires without having written a
        // granule. The queue drops this completion by its incarnation tag.
        busy_q       <= 1'b0;
        ld_active_q  <= 1'b0;
        done_valid_o <= 1'b1;
        done_o.idx   <= idx_q;
        done_o.xid   <= xid_q;
      end else if (pass_restart_c) begin
        // Advance to the next architectural register member.  The datapath state was
        // cleared by ld_clr/st_clr on this same edge; re-latch the per-pass base, register,
        // old destination and pass-local element geometry.  Translation restarts for the new
        // pass range when enabled and non-empty.
        pass_q      <= pass_next_c;
        base_q      <= next_pass_base_c;
        if (pass_xl_start) xl_first_q <= xl_base_c;
        reg_q       <= REG_W'(op_ld_q ? dst_g_q.r[pass_next_c] : old_g_q.r[pass_next_c]);
        acc_q       <= REG_W'(old_g_q.r[pass_next_c]);
        err_q       <= 1'b0;
        for (int unsigned l = 0; l < LANES; l++) begin
          automatic logic [1:0]    shift;
          automatic int unsigned   cap;
          shift = epg_shift_q;
          cap   = ELEMS << int'(shift);
          op_n_q[l]   <= lane_granules(next_pass_vl_c, 64'(l) * 64'(cap), shift);
          op_slots[l] <= lane_slots(next_pass_vl_c, 64'(l) * 64'(cap), shift);
          op_e_q[l]   <= vl_lane_elems(next_pass_vl_c, 64'(l) * 64'(cap), cap);
          pre_q[l]    <= lane_prestart(next_pass_pre_c, l, shift);
        end
        if (pass_xl_go_c) begin
          xlat_needed_q <= 1'b1;
          xl_map_q      <= 1'b0;
          ld_active_q   <= 1'b0;
          st_active_q   <= 1'b0;
          // A masked pass has to wait for pass_q to advance so mask_el names the new slice; the
          // ordinary pass starts its walk immediately on next_pass_*.
          xl_defer_q    <= masked_q;
        end else begin
          xlat_needed_q <= 1'b0;
          xl_map_q      <= 1'b0;
          xl_defer_q    <= 1'b0;
          ld_active_q   <= op_ld_q;
          st_active_q   <= !op_ld_q;
        end
      end else if (op_finish) begin
        busy_q       <= 1'b0;
        ld_active_q  <= 1'b0;
        st_active_q  <= 1'b0;
        xl_defer_q   <= 1'b0;
        done_valid_o <= 1'b1;
        done_o.idx   <= idx_q;
        done_o.xid   <= xid_q;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // What an unmapped page means for this operation
  //
  // Decided once, when the translation answers: if the walk or the bus failed, the cache said which
  // way (5/7 page-walk access fault, 13/15 page fault) and that survives; if the answer was a plain
  // "no mapping", the operation's own direction decides, because that is the distinction the ISA
  // draws - a load page fault is 13 and a store page fault is 15.
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)                xl_cause_q <= 4'd0;
    else if (accept)            xl_cause_q <= op_is_st ? 4'(15) : 4'(13);
    else if (xl_done && xl_fault) xl_cause_q <= xl_fault_cause;
  end

  // ---------------------------------------------------------------------------
  // Mask capture: one packed word arrives per cycle, into its own place
  //
  // The bit vector is positional, so a word's place is its granule index in lane 0's slice: no
  // shifting, no per-lane routing, and a width change does not move a bit - only how many of them
  // are read does.
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      mk_cap_q <= 1'b0;
      mk_cap_lane_q <= '0;
      mk_cnt_q  <= '0;
      mk_word_q <= '0;
      packed_q <= 0;
    end else if (accept) begin
      mk_cap_q  <= 1'b0;
      mk_cap_lane_q <= '0;
      mk_cnt_q  <= '0;
      mk_word_q <= '0;
      packed_q  <= 0;
    end else if (mk_active_q) begin
      // The window that arrives now is the one addressed last cycle, not the one being addressed this
      // cycle: mk_word_q follows the address by one cycle so the capture lands in its place. A window
      // is EPB packed words and the address is its first one, so the capture is that many stores and
      // the phase is over in a cycle or two rather than one per word.
      if (mk_cap_q && drain_valid_i[mk_cap_lane_q])
        for (int unsigned w = 0; w < EPB; w++)
          if ((int'(mk_word_q) + w) < int'(mk_words))
            packed_q[(int'(mk_word_q) + w) * 64 +: 64] <=
                drain_data_i[mk_cap_lane_q][w*64 +: 64];
      if (|mk_dr_en) begin
        // The counter advances a window at a time and stops *at* the word count rather than past it.
        mk_cnt_q  <= (int'(mk_cnt_q) + EPB >= int'(mk_words)) ? mk_words
                                                             : MK_W'(int'(mk_cnt_q) + EPB);
        mk_word_q <= mk_cnt_q;
        mk_cap_lane_q <= mk_req_lane_c;
      end
      mk_cap_q <= |mk_dr_en;
    end
  end

  // ---------------------------------------------------------------------------
  // Completion engine state
  //
  // The written bitmap is the only state: the granule to work on is derived from it, so there is no
  // cursor to keep in step with the transfer. A copied granule holds its read for a cycle, which is
  // what cp_phase_q records.
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      cp_phase_q <= '0;
    end else if (accept || (pass_restart_c && op_ld_q)) begin
      cp_phase_q <= '0;
    end else if (ld_active_q) begin
      for (int unsigned l = 0; l < LANES; l++) begin
        // The grant the register file sees is the muxed one: if the transfer took the port this
        // cycle, the completion engine's request was not granted and its phase must not advance.
        if (cp_fill_en[l] && fill_ready_i[l] && !ld_fill_en[l]) cp_phase_q[l] <= 1'b0;
        else if (cp_dr_en[l] && (cp_phase_q[l] == 1'b0) && !ld_fill_en[l]) cp_phase_q[l] <= 1'b1;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Load datapath state
  //
  // One run in flight per lane: the scan cursor and the run's first beat and length are the whole
  // story, and the run is retired when its last beat has been drained rather than when it arrived,
  // because the beat buffers are the only place its data lives.
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ld_ar_rr   <= '0;
      ld_run_vld <= '0;
      ld_run_b0  <= '0;
      ld_run_nb  <= '0;
      ld_scan    <= '0;
      ld_rx_num  <= '0;
      ld_dr_num  <= '0;
      rd_out     <= '0;
      ar_lock_q  <= 1'b0;
      ar_h_lane_q <= '0;
      ar_h_addr_q <= '0;
      ar_h_len_q <= '0;
    end else if (ld_clr) begin
      ld_ar_rr   <= '0;
      ld_run_vld <= '0;
      ld_run_b0  <= '0;
      ld_run_nb  <= '0;
      ld_scan    <= '0;
      ld_rx_num  <= '0;
      ld_dr_num  <= '0;
      rd_out     <= '0;
      ar_lock_q  <= 1'b0;
      ar_h_lane_q <= '0;
      ar_h_addr_q <= '0;
      ar_h_len_q <= '0;
    end else if (ld_active_q) begin
      // AR lock: latch the presented payload for as long as the slave does not take it.
      if (ar_lock_q) begin
        if (axi_arready_i) ar_lock_q <= 1'b0;
      end else if (axi_arvalid_o && !axi_arready_i) begin
        ar_lock_q  <= 1'b1;
        ar_h_lane_q <= ld_ar_gnt;
        ar_h_addr_q <= axi_araddr_o;
        ar_h_len_q <= axi_arlen_o;
      end
      // AR: announce one run, rotating the base so lane 0 is not always first.
      if (ar_fire) begin
        ld_run_vld[ld_ar_eff] <= 1'b1;
        ld_run_b0[ld_ar_eff]  <= run_b0[ld_ar_eff];
        ld_run_nb[ld_ar_eff]  <= run_nb[ld_ar_eff];
        ld_scan[ld_ar_eff]    <= CNT_W'(int'(run_b0[ld_ar_eff]) + int'(run_nb[ld_ar_eff]));
        ld_rx_num[ld_ar_eff]  <= '0;
        ld_dr_num[ld_ar_eff]  <= '0;
        ld_ar_rr              <= LANE_W'((int'(ld_ar_eff) + 1) % LANES);
      end
      // R: accumulate the beat where the run says it lives, then the fill path retires it a word at a
      // time - two granules per cycle through the word-wide port.
      if (r_fire) begin
        for (int unsigned k = 0; k < EPB; k++)
          ld_buf[rx_lane][rx_slot][k] <= axi_rdata_i[k*ELEM_BITS +: ELEM_BITS];
        ld_rx_num[rx_lane] <= ld_rx_num[rx_lane] + CNT_W'(1);
        // On a quiesced error the fill path is off, so the run has no
        // consumer to release it when its last beat arrives; release it here.
        if ((err_q || err_now) &&
            ((ld_rx_num[rx_lane] + CNT_W'(1)) == ld_run_nb[rx_lane]))
          ld_run_vld[rx_lane] <= 1'b0;
      end
      // Fill: advance only on the VRF grant, so a stalled lane repeats the word instead of dropping
      // it. A granule the mask clears is written too - with ones, or left alone and completed later -
      // so nothing is skipped.
      //
      // The cursor counts the *first* granule of the word it is presenting, so it steps by GPW and
      // the beat ends when that word already contains the beat's last granule. The last word of a
      // short beat can have one granule past the end, and it is written with zero strobes for that
      // half rather than skipped, because skipping it would leave the cursor with nothing to present.
      // One granted fill retires a whole beat, so the cursor steps by one and the sub-word walk
      // that a word-wide port needed is gone with it.
      for (int unsigned l = 0; l < LANES; l++) begin
        if (ld_fill_en[l] && fill_ready_i[l]) begin
          ld_dr_num[l] <= ld_dr_num[l] + CNT_W'(1);
          // The run ends when its last beat is drained, which frees the lane for the next one.
          if ((ld_dr_num[l] + CNT_W'(1)) == ld_run_nb[l]) ld_run_vld[l] <= 1'b0;
        end
      end
      rd_out <= rd_out_nxt;
    end
  end

  // The written bitmap: set by every granted fill, both the transfer's and the completion engine's.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wr_half <= '0;
    end else if ((accept && op_is_ld) || (pass_restart_c && op_ld_q)) begin
      wr_half <= '0;
    end else begin
      // The byte's own position decides the slot: byte b of the window belongs to granule b/G_BE,
      // and inside that granule to slot (b%G_BE)/(G_BE/epg). The loop is over the window, the
      // port's own width, so a wider port cannot silently mark only its first granules.
      for (int unsigned l = 0; l < LANES; l++)
        if (fill_en_o[l] && fill_ready_i[l])
          for (int unsigned b = 0; b < FILL_BE_W; b++)
            if (fill_be_o[l][b]) begin
              automatic int unsigned granule = int'(fill_elem_o[l]) + int'(b / G_BE);
              automatic int unsigned slot =
                  int'(b % G_BE) >> (3 - int'(epg_shift_q));
              wr_half[l][granule * MAX_EPG + slot] <= 1'b1;
            end
    end
  end

  // ---------------------------------------------------------------------------
  // Store datapath state
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      st_aw_done  <= '0;
      st_aw_beats <= '0;
      st_first_beat_q <= '0;
      st_end_beat <= '0;
      st_b_pend   <= '0;
      st_b_first  <= '0;
      st_b_second <= '0;
      w_chunk_q   <= '0;
      st_rd_num  <= '0;
      st_iss_beat<= '0;
      st_cap_beat <= '0;
      st_cap_vld <= '0;
      st_cnt     <= '0;
      st_wr_ptr  <= '0;
      st_rd_ptr  <= '0;
      w_state    <= W_IDLE;
      w_lane     <= '0;
      w_rr       <= '0;
      w_beat     <= '0;
      nonidem_out_q <= 1'b0;
    end else if (st_clr) begin
      st_aw_done  <= '0;
      st_b_pend   <= '0;
      st_b_first  <= '0;
      st_b_second <= '0;
      w_chunk_q   <= '0;
      st_rd_num  <= '0;
      st_cap_beat <= '0;
      st_cap_vld <= '0;
      st_cnt     <= '0;
      st_wr_ptr  <= '0;
      st_rd_ptr  <= '0;
      w_state    <= W_IDLE;
      w_lane     <= '0;
      w_rr       <= '0;
      w_beat     <= '0;
      nonidem_out_q <= 1'b0;
      // A store starts its beat cursors at the prestart boundary; the prestart beats below it
      // are never drained, addressed or written. A reset for a bus error completion leaves zero.
      for (int unsigned l = 0; l < LANES; l++) begin
        if (accept || pass_restart_c) begin
          st_aw_beats[l]     <= st_lane_start_c[l];
          st_iss_beat[l]     <= st_lane_start_c[l];
          st_first_beat_q[l] <= st_lane_start_c[l];
          st_end_beat[l]     <= st_lane_end_c[l];
        end else begin
          st_aw_beats[l]     <= '0;
          st_iss_beat[l]     <= '0;
          st_first_beat_q[l] <= '0;
          st_end_beat[l]     <= '0;
        end
      end
    end else if (mk_done && xlat_en_i && masked_q && !op_ld_q) begin
      // The mask is in for a translated masked store: trim the beat span to the selected elements
      // so a cleared leading/trailing page is neither addressed nor translated.
      for (int unsigned l = 0; l < LANES; l++) begin
        st_aw_beats[l]     <= st_mask_first_c[l];
        st_iss_beat[l]     <= st_mask_first_c[l];
        st_first_beat_q[l] <= st_mask_first_c[l];
        st_end_beat[l]     <= st_mask_end_c[l];
      end
    end else if (xl_defer_q && busy_q && xlat_en_i && masked_q && !op_ld_q) begin
      for (int unsigned l = 0; l < LANES; l++) begin
        st_aw_beats[l]     <= st_mask_first_c[l];
        st_iss_beat[l]     <= st_mask_first_c[l];
        st_first_beat_q[l] <= st_mask_first_c[l];
        st_end_beat[l]     <= st_mask_end_c[l];
      end
    end else if (st_active_q) begin
      // Capture side: the element addressed last cycle returns now. Waiting one cycle
      // is what makes the drain a synchronous SRAM read rather than a combinational
      // path out of the register file.
      for (int unsigned l = 0; l < LANES; l++)
        st_cap_vld[l] <= st_dr_en[l];
      st_cap_beat <= st_iss_beat;
      for (int unsigned l = 0; l < LANES; l++) begin
        // A whole beat arrives at once. A window the lane did not grant is not stored and not
        // counted: st_iss_beat has not moved, so the same beat is requested again next cycle.
        if (st_cap_vld[l] && drain_valid_i[l])
          for (int unsigned k = 0; k < EPB; k++)
            st_buf[l][st_wr_ptr[l]][k] <= drain_data_i[l][k*ELEM_BITS +: ELEM_BITS];
        if (st_push[l]) begin
          st_wr_ptr[l] <= st_ptr_inc(st_wr_ptr[l]);
          st_rd_num[l] <= st_rd_num[l] + CNT_W'(1);
        end
        if (st_pop[l]) st_rd_ptr[l] <= st_ptr_inc(st_rd_ptr[l]);
        st_cnt[l] <= st_cnt[l] + CNT_W'(st_push[l]) - CNT_W'(st_pop[l]);
      end
      // Address side, one beat per lane per cycle (subject to buffer space).
      for (int unsigned l = 0; l < LANES; l++) begin
        if (st_dr_en[l]) st_iss_beat[l] <= st_iss_beat[l] + CNT_W'(1);
      end
      // Write channel: AW then that lane's beat stream, locked to one lane per burst.
      unique case (w_state)
        W_IDLE: begin
          if (w_gnt_any) begin
            w_lane  <= w_gnt;
            w_state <= W_AW;
          end
        end
        W_AW: begin
          // A fault or a drop can clear the operation while its address is still pending here.
          // Nothing has been announced, so the write FSM returns to idle rather than waiting for a
          // handshake that belongs to an operation nobody owns any more.
          if (!st_active_q) begin
            w_state <= W_IDLE;
          end else if (aw_fire) begin
            w_chunk_q           <= w_chunk_c;
            st_aw_beats[w_lane] <= st_aw_beats[w_lane] + w_chunk_c;
            if ((st_aw_beats[w_lane] + w_chunk_c) == st_end_beat[w_lane])
              st_aw_done[w_lane] <= 1'b1;
            w_rr                <= LANE_W'((int'(w_lane) + 1) % LANES);
            w_beat              <= '0;
            w_state             <= W_DATA;
          end
        end
        W_DATA: begin
          if (w_fire) begin
            if (w_beat == BEAT_W'(w_chunk_q - CNT_W'(1))) begin
              // Straight into the next address phase rather than through W_IDLE: the arbiter's
              // answer for the next lane is available here already, because w_gnt looks at
              // st_aw_done and op_beats and this lane's st_aw_done was set when its own address was
              // accepted. reports/15 section 15.79 measured it as neutral against the memory model
              // in use - what stalls the next address there is the slave's free context, not this
              // state - and keeps it because it costs a state that was already redundant and
              // because it leaves the core asking in the first cycle the slave is free.
              if (w_gnt_any) begin
                w_lane  <= w_gnt;
                w_state <= W_AW;
              end else begin
                w_state <= W_IDLE;
              end
            end else begin
              w_beat <= w_beat + BEAT_W'(1);
            end
          end
        end
        default: w_state <= W_IDLE;
      endcase
      // Non-idempotent serialization: set when a burst in the region is accepted, cleared when
      // its B response arrives. While set, the arbiter admits no new address phase.
      if (aw_fire && st_aw_nonidem)
        nonidem_out_q <= 1'b1;
      else if (b_fire && nonidem_out_q)
        nonidem_out_q <= 1'b0;
      // B bookkeeping: one response per AW, tagged by ID. Keeping the start beats of the two
      // bids a lane may have outstanding lets a non-OKAY response name its own burst, and the
      // combined push/pop update handles the same-cycle AW+B coincidence on one lane.
      for (int unsigned l = 0; l < LANES; l++) begin
        if (st_b_push[l] && st_b_pop[l]) begin
          if (st_b_pend[l] == CNT_W'(1)) begin
            st_b_first[l] <= st_aw_beats[l];
          end else begin
            st_b_first[l]  <= st_b_second[l];
            st_b_second[l] <= st_aw_beats[l];
          end
        end else if (st_b_push[l]) begin
          st_b_pend[l] <= st_b_pend[l] + CNT_W'(1);
          if (st_b_pend[l] == '0) st_b_first[l]  <= st_aw_beats[l];
          else                    st_b_second[l] <= st_aw_beats[l];
        end else if (st_b_pop[l]) begin
          st_b_pend[l]  <= st_b_pend[l] - CNT_W'(1);
          st_b_first[l] <= st_b_second[l];
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // The translator
  //
  // Instantiated here rather than shared at the core because the range it is asked about is this
  // unit's own range: the two LSUs translate independently and a translation in flight for one must
  // not be overwritten by the other. The lookup port leaves the unit so the *cache* can be shared,
  // which is the part that must be shared - two copies of a TLB would be two answers to one
  // question.
  //
  // The last address of the range is what `vl` says, not the lane geometry: a vector that ends in
  // the first page must not fault on the second. `has_access_i` carries `vl != 0` separately
  // because a zero-length operation translates nothing at all.
  // ---------------------------------------------------------------------------
  logic [63:0] xl_base_c, xl_last_c;
  logic        xl_is_store_c, xl_has_access_c;

  // Mask-selected span of the current pass: first and last element the mask leaves active after
  // prestart and vl. A cleared leading or trailing page is outside the span and is never looked
  // up, so it cannot fault. `mask_el` is fully populated whenever the mask phase is done or the
  // deferred pass cycle runs.
  always_comb begin
    automatic int unsigned shift = int'(epg_shift_q);
    automatic int unsigned cap = ELEMS << shift;
    automatic int unsigned bpe = G_BE >> shift;
    automatic int unsigned first_i = 0, last_i = 0, gi = 0;
    automatic logic found = 1'b0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned e = 0; e < MAX_EPG * ELEMS; e++) begin
        gi = l * cap + e;
        if ((e < cap) && (64'(gi) >= cur_pass_pre_c) &&
            (64'(gi) < cur_pass_vl_c) && mask_el[l][e]) begin
          if (!found) first_i = gi;
          last_i = gi;
          found = 1'b1;
        end
      end
    xl_mask_has_c = found;
    if (found) begin
      xl_mask_base_c   = base_q + 64'(first_i) * 64'(bpe);
      xl_mask_last_c   = base_q + 64'(last_i + 1) * 64'(bpe) - 64'd1;
      xl_mask_vstart_c = 64'(pass_q) * (64'(LANES) * 64'(cap)) + 64'(first_i);
    end else begin
      xl_mask_base_c   = base_q;
      xl_mask_last_c   = base_q;
      xl_mask_vstart_c = pass_floor_global_c;
    end
  end

  always_comb begin
    automatic int unsigned shift = accept ? int'(req_shift) : int'(epg_shift_q);
    automatic int unsigned bpe   = G_BE >> shift;
    automatic logic [63:0] b_v = '0, vl_v = '0, start_v = '0;
    if (accept) begin
      b_v     = req_i.rs1;
      vl_v    = pass0_vl_c;
      start_v = pass0_pre_c;
      // A prestart page is not touched, so it must not fault: translate only
      // [first active element, last element of the pass].
      xl_base_c       = b_v + start_v * 64'(bpe);
      xl_last_c       = (vl_v > start_v) ? (b_v + vl_v * 64'(bpe) - 64'd1) : b_v;
      xl_is_store_c   = op_is_st;
      xl_has_access_c = (vl_v > start_v);
    end else if (pass_xl_start) begin
      b_v     = next_pass_base_c;
      vl_v    = next_pass_vl_c;
      start_v = next_pass_pre_c;
      xl_base_c       = b_v + start_v * 64'(bpe);
      xl_last_c       = (vl_v > start_v) ? (b_v + vl_v * 64'(bpe) - 64'd1) : b_v;
      xl_is_store_c   = !op_ld_q;
      xl_has_access_c = (vl_v > start_v);
    end else begin
      xl_base_c       = xl_mask_base_c;
      xl_last_c       = xl_mask_last_c;
      xl_is_store_c   = !op_ld_q;
      xl_has_access_c = xl_mask_has_c;
    end
  end

  sxrv_xlate #(
      .PPN_W     (44),
      .ASID_W    (9),
      .PAGE_BYTES (PAGE_BYTES)
  ) i_xlate (
      .clk_i           (clk_i),
      .rst_ni          (rst_ni),
      .flush_i         (flush_i),
      .start_i         (xl_start),
      .base_i          (xl_base_c),
      .last_i          (xl_last_c),
      .has_access_i    (xl_has_access_c),
      .is_store_i      (xl_is_store_c),
      .asid_i          (xlat_asid_i),
      .busy_o          (xl_busy),
      .done_o          (xl_done),
      .fault_o         (xl_fault),
      .fault_vaddr_o   (xl_fault_vaddr),
      .fault_cause_o   (xl_fault_cause),
      .addr_i          (xl_addr),
      .paddr_o         (xl_paddr),
      .mapped_o        (xl_mapped),
      .span_err_o      (xl_span_err),
      .lk_valid_o      (xlk_valid_o),
      .lk_ready_i      (xlk_ready_i),
      .lk_vaddr_o      (xlk_vaddr_o),
      .lk_asid_o       (xlk_asid_o),
      .lk_is_store_o   (xlk_is_store_o),
      .rsp_valid_i     (xlk_rsp_valid_i),
      .rsp_ack_o       (xlk_rsp_ack_o),
      .rsp_ppn_i       (xlk_rsp_ppn_i),
      .rsp_size_i      (xlk_rsp_size_i),
      .rsp_cause_i     (xlk_rsp_cause_i)
  );

  // ---------------------------------------------------------------------------
  // Simulation-only contract checks
  // ---------------------------------------------------------------------------
  // synopsys translate_off
  // Bytes a request may touch and fills a load owes, both from its own vl rather than from
  // the register geometry: a short operation is allowed to sit where a full-width one would
  // run off the top of the address space, and it owes no fills past vl.
  function automatic logic [63:0] op_bytes(input logic [63:0] vl, input logic [1:0] shift);
    // A multi-register group touches vl contiguous elements across the whole register group, not
    // only one LANES*LANE_BYTES register window.  The shift comes from the request's vtype.
    automatic int unsigned epl = 1 << int'(shift);
    return vl * 64'(G_BE / epl);
  endfunction

  // The lane arbiter builds a one-hot grant by shifting a single bit, and the beat
  // buffers are indexed modulo BEATS: both need powers of two to stay exact.
  initial begin
    if ((LANES & (LANES - 1)) != 0) $fatal(1, "sxrv_hblsu: LANES must be a power of two");
    if ((ELEMS % EPB) != 0)
      $fatal(1, "sxrv_hblsu: ELEMS must be a multiple of the elements per beat");
    if ((AXI_DATA_W % ELEM_BITS) != 0)
      $fatal(1, "sxrv_hblsu: AXI_DATA_W must be a multiple of 64");
    if ((BEATS & (BEATS - 1)) != 0) $fatal(1, "sxrv_hblsu: BEATS must be a power of two");
    if (OUTSTANDING < 1) $fatal(1, "sxrv_hblsu: OUTSTANDING must be at least one");
    if (64'(LANES * LANE_BYTES) > 64'h1_0000_0000)
      $fatal(1, "sxrv_hblsu: one operation does not fit the 32-bit AXI address space");
    // The fill port pairs exactly two granules: the marshalling below places granule 0 in the low
    // half of the word and granule 1 in the high half, and the beat cursor steps by two.
    if (GPW != 2)
      $fatal(1, "sxrv_hblsu: the %0d-bit fill word holds %0d granules of %0d bits, not 2",
             WORD_BITS, GPW, ELEM_BITS);
    if ((EPB % GPW) != 0)
      $fatal(1, "sxrv_hblsu: a beat of %0d granules does not divide into words", EPB);
  end

  // Duplicate-fill detector, per slot of a granule: a tail copy legitimately writes the slots of a
  // granule a partial transfer ended in, so "one write per granule" is the wrong invariant. "No
  // slot written twice" is the right one.
  logic [LANES-1:0][ELEMS-1:0][MAX_EPG-1:0] fill_seen;
  logic                        req_owed;         // accepted, not yet completed
  int unsigned                 fills_this_op;
  int unsigned                 fills_now;        // fills granted in this cycle
  logic [LANES-1:0]            fill_fire;

  // Up to LANES fills can be granted in one cycle, so the total has to be added once
  // per cycle rather than once per lane.
  always_comb begin
    fills_now = 0;
    for (int unsigned l = 0; l < LANES; l++) begin
      fill_fire[l] = fill_en_o[l] && fill_ready_i[l];
      if (fill_fire[l]) fills_now = fills_now + 1;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fill_seen     <= '0;
      req_owed      <= 1'b0;
      fills_this_op <= 0;
    end else begin
      // Reset on every accept, not only on a load: a store that completes must not be measured
      // against the previous load's bitmaps.
      if (accept) begin
        fill_seen     <= '0;
        fills_this_op <= 0;
      end else if (pass_restart_c) begin
        fill_seen     <= '0;
      end
      // A completion and the accept of the next request may land in the same cycle: the
      // unit is idle for that whole cycle, so it is a legal hand-off and not a
      // double-accept.
      if (accept && req_owed && !done_valid_o)
        $fatal(1, "sxrv_hblsu: accepted a request before the previous one completed");
      if (done_valid_o) begin
        if (!req_owed) $fatal(1, "sxrv_hblsu: completion without an accepted request");
        // What a load owes is not a count any more, because a masked load writes elements it never
        // fetched: the invariant is that its destination ends up *complete*. Every granule half is
        // written - by the transfer where the mask selected it, by the transfer with ones where the
        // mask cleared it inside a fetched beat, and by the completion engine everywhere else - and
        // no half is written twice (fill_seen, below). That is stronger than the count it replaces:
        // it holds for every mask, every width and both policies, where the count only held while
        // masked-off elements were skipped outright.
        // A faulting operation owes no destination: the fault branch above never started a transfer,
        // so its written bitmap is empty by construction and asserting it here would be asserting
        // that a refused operation did the work anyway.
        // A killed load is the third case that owes no destination: it retires without writing a
        // granule on purpose, because its destination physical register is being recycled.
        if (!done_o.fault && !killed_q && op_ld_q && ld_touch) begin
          for (int unsigned l = 0; l < LANES; l++)
            for (int unsigned g = 0; g < ELEMS; g++) begin
              automatic logic complete_g = 1'b1;
              for (int unsigned s = 0; s < MAX_EPG; s++)
                if (s < int'(epg))
                  complete_g = complete_g && wr_half[l][g * MAX_EPG + s];
              if (!complete_g)
                $fatal(1, "sxrv_hblsu: load completed with lane %0d granule %0d missing a slot",
                       l, g);
            end
        end
        fills_this_op <= 0;
      end
      if (accept) req_owed <= 1'b1;
      else if (done_valid_o) req_owed <= 1'b0;
      if (fills_now != 0) fills_this_op <= fills_this_op + fills_now;
      // A fill carries a beat-wide window, so the detector walks its granules and each granule's
      // slots, marking one representative byte per slot (the slot's first byte) from its strobes.
      // The completion engine uses the same port, so "no slot written twice" holds across both.
      for (int unsigned l = 0; l < LANES; l++) begin
        if (fill_fire[l]) begin
          for (int unsigned k = 0; k < EPB; k++) begin
            automatic int unsigned granule = int'(fill_elem_o[l]) + k;
            for (int unsigned s = 0; s < MAX_EPG; s++) begin
              if (s < int'(epg)) begin
                automatic int unsigned b =
                    k * G_BE + (s << (3 - int'(epg_shift_q)));
                if (fill_be_o[l][b]) begin
                  if (fill_seen[l][granule][s])
                    $fatal(1, "sxrv_hblsu: fill of lane %0d granule %0d slot %0d repeated",
                           l, granule, s);
                  fill_seen[l][granule][s] <= 1'b1;
                end
              end
            end
          end
        end
      end
    end
  end

  // The bound the admission gate promises, checked directly: a lane's queue never holds more
  // beats than the buffer has slots. Before the gate counted the arriving beat this was violable
  // by one, and that single slot of overflow is what forced the depth to a whole lane burst.
  always_ff @(posedge clk_i) begin
    for (int unsigned l = 0; l < LANES; l++)
      // int, for the same reason the admission gate is: CNT_W cannot hold a depth deeper than a
      // lane burst, and folding the depth into it made this check fire on a queue of one.
      if (st_active_q && (int'(st_cnt[l]) > int'(ST_FIFO)))
        $fatal(1, "sxrv_hblsu: lane %0d beat queue holds %0d beats, the buffer holds %0d",
               l, st_cnt[l], ST_FIFO);
  end

  // The write-side buffer keeps one beat of slack at all times: a beat is only
  // assembled into a slot that holds no beat the W channel may still read.
  always_ff @(posedge clk_i) begin
    for (int unsigned l = 0; l < LANES; l++)
      if (st_cap_vld[l] && (st_cnt[l] != '0) && (st_wr_ptr[l] == st_rd_ptr[l]))
        $fatal(1, "sxrv_hblsu: store beat assembly overwrote a queued beat on lane %0d", l);
  end

  always_ff @(posedge clk_i) begin
    if (r_fire) begin
      if (!(ld_active_q && ld_run_vld[rx_lane] &&
            (ld_rx_num[rx_lane] < ld_run_nb[rx_lane])))
        $fatal(1, "sxrv_hblsu: R beat accepted without a matching AR");
      if (axi_rlast_i !== (ld_rx_num[rx_lane] == (ld_run_nb[rx_lane] - CNT_W'(1))))
        $fatal(1, "sxrv_hblsu: RLAST does not fall on the last beat of the burst");
      // A non-OKAY RRESP is an architectural load access fault in load_active
      // (err_now), not a simulation assertion: the SoC memory model answers
      // DECERR for an address outside its array and the trap path is what
      // reports it.
    end
    if (w_fire) begin
      // A beat is legal while the lane's *chunk* is open, which is a stricter condition than the
      // lane's last address phase having been issued: the whole point of the split is that the
      // lane is not done addressing when its first WLAST goes out.
      if (!(st_active_q && (st_b_pend[w_lane] != '0) && (st_cnt[w_lane] != '0)))
        $fatal(1, "sxrv_hblsu: W beat accepted without a matching AW");
      if (axi_wlast_o !== (w_beat == BEAT_W'(w_chunk_q - CNT_W'(1))))
        $fatal(1, "sxrv_hblsu: WLAST does not fall on the last beat of the chunk");
    end
    if (b_fire) begin
      if (!(st_active_q && (st_b_pend[b_lane] != '0)))
        $fatal(1, "sxrv_hblsu: B response without a matching AW");
      // A non-OKAY BRESP is an architectural store access fault handled in the control
      // FSM (err_now / st_err_done), mirroring the load-side RRESP path.
    end
    if (ar_fire) begin
      automatic logic [63:0] ar_v;
      ar_v = base_q + 64'(ld_ar_eff) * 64'(LANE_BYTES) +
             64'(run_b0[ld_ar_eff]) * 64'(EPB) * 64'(GRAN_BYTES);
      if ((axi_arsize_o !== 3'(SIZE_LOG)) || (axi_arburst_o !== 2'b01) ||
          (axi_arlen_o !== 8'(run_nb[ld_ar_eff] - CNT_W'(1))))
        $fatal(1, "sxrv_hblsu: AR payload is not the announced run's shape");
      if (xl_map_on) begin
        // A translation replaces the page number and nothing else: an address that moved inside its
        // page would be reading memory the datapath never computed.
        if (axi_araddr_o[11:0] !== ar_v[11:0])
          $fatal(1, "sxrv_hblsu: a translated AR address moved inside its page");
      end else if (64'(axi_araddr_o) != ar_v) begin
        $fatal(1, "sxrv_hblsu: AR address is not the announced run's address");
      end
      // The property the masked load exists for: every beat a burst touches holds at least one
      // granule the mask selects, so an element v0 clears is never the reason for an access. A mask
      // that selects nothing anywhere reaches here with no run at all, and then no AR is issued.
      for (int unsigned b = 0; b < BEATS; b++) begin
        automatic int unsigned lo = int'(run_b0[ld_ar_eff]);
        if ((b >= lo) && (b < lo + int'(run_nb[ld_ar_eff])) && !beat_sel[ld_ar_eff][b])
          $fatal(1, "sxrv_hblsu: AR covers beat %0d of lane %0d, which the mask clears",
                 b, ld_ar_eff);
      end
      if (masked_q && (beat_sel[ld_ar_eff] == '0))
        $fatal(1, "sxrv_hblsu: masked AR for a lane with nothing selected");
    end
    if (aw_fire) begin
      automatic logic [63:0] aw_v;
      aw_v = base_q + 64'(w_lane) * 64'(LANE_BYTES)
             + 64'(st_aw_beats[w_lane]) * 64'(BUS_BYTES);
      if ((axi_awsize_o !== 3'(SIZE_LOG)) || (axi_awburst_o !== 2'b01) ||
          (axi_awlen_o !== 8'(w_chunk_c - CNT_W'(1))))
        $fatal(1, "sxrv_hblsu: AW payload is not the chunk's shape");
      if (xl_map_on && (axi_awaddr_o[11:0] !== aw_v[11:0]))
        $fatal(1, "sxrv_hblsu: a translated AW address moved inside its page");
      if (!xl_map_on && (64'(axi_awaddr_o) != aw_v))
        $fatal(1, "sxrv_hblsu: AW address is not the chunk's start");
      if (st_end_beat[w_lane] <= st_first_beat_q[w_lane])
        $fatal(1, "sxrv_hblsu: AW issued for a lane with no elements");
    end
    if (ar_fire && (64'(axi_araddr_o) % 64'(BUS_BYTES) != 0))
      $fatal(1, "sxrv_hblsu: unaligned burst address %016h (bus %0d bytes)",
             {32'h0, axi_araddr_o}, BUS_BYTES);
    if (aw_fire && (64'(axi_awaddr_o) % 64'(BUS_BYTES) != 0))
      $fatal(1, "sxrv_hblsu: unaligned burst address");
  end

  // Payload must not change while a channel waits, and valid must not be withdrawn.
  logic          ar_wait_q, aw_wait_q, w_wait_q;
  logic [31:0]   ar_addr_q, aw_addr_q;
  logic [7:0]    ar_len_q, aw_len_q;
  logic [AXI_DATA_W-1:0] w_data_q;
  logic [AXI_DATA_W/8-1:0] w_strb_q;
  logic          w_last_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ar_wait_q <= 1'b0;
      aw_wait_q <= 1'b0;
      w_wait_q  <= 1'b0;
      ar_addr_q <= '0;
      aw_addr_q <= '0;
      ar_len_q  <= '0;
      aw_len_q  <= '0;
      w_data_q  <= '0;
      w_strb_q  <= '0;
      w_last_q  <= 1'b0;
    end else begin
      ar_wait_q <= axi_arvalid_o && !axi_arready_i;
      aw_wait_q <= axi_awvalid_o && !axi_awready_i;
      w_wait_q  <= axi_wvalid_o && !axi_wready_i;
      if (axi_arvalid_o && !axi_arready_i) begin
        ar_addr_q <= axi_araddr_o;
        ar_len_q  <= axi_arlen_o;
      end
      if (axi_awvalid_o && !axi_awready_i) begin
        aw_addr_q <= axi_awaddr_o;
        aw_len_q  <= axi_awlen_o;
      end
      if (axi_wvalid_o && !axi_wready_i) begin
        w_data_q <= axi_wdata_o;
        w_strb_q <= axi_wstrb_o;
        w_last_q <= axi_wlast_o;
      end
      if (ar_wait_q) begin
        if (!axi_arvalid_o) $fatal(1, "sxrv_hblsu: ARVALID withdrawn before ARREADY");
        if ((axi_araddr_o !== ar_addr_q) || (axi_arlen_o !== ar_len_q))
          $fatal(1, "sxrv_hblsu: AR payload changed while waiting");
      end
      if (aw_wait_q) begin
        if (!axi_awvalid_o) $fatal(1, "sxrv_hblsu: AWVALID withdrawn before AWREADY");
        if ((axi_awaddr_o !== aw_addr_q) || (axi_awlen_o !== aw_len_q))
          $fatal(1, "sxrv_hblsu: AW payload changed while waiting");
      end
      if (w_wait_q) begin
        if (!axi_wvalid_o) $fatal(1, "sxrv_hblsu: WVALID withdrawn before WREADY");
        if ((axi_wdata_o !== w_data_q) || (axi_wlast_o !== w_last_q) ||
            (axi_wstrb_o !== w_strb_q))
          $fatal(1, "sxrv_hblsu: W payload changed while waiting");
      end
      if (accept) begin
        // The footprint is the vl-bounded one, so a vl = 0 operation has none at all.
        if (64'(req_i.rs1) + op_bytes(eff_vl, req_shift) > 64'h1_0000_0000)
          $fatal(1, "sxrv_hblsu: request does not fit the 32-bit AXI address space");
        if ((op_is_ld || op_is_st) &&
            (eff_vl > 64'(LANES) * (64'(ELEMS) << int'(req_shift))))
          $display("sxrv_hblsu: note: vl=%0d is past the %0d-element register; clamping",
                   eff_vl, LANES * (ELEMS << int'(req_shift)));
        if (op_is_ld && (32'(req_i.pr_dst_g.r[0]) >= 32'(VRF_REGS)))
          $display("sxrv_hblsu: note: load destination %0d is outside the %0d-register VRF",
                   req_i.pr_dst_g.r[0], VRF_REGS);
        if (op_is_st && (32'(req_i.pr_old_g.r[0]) >= 32'(VRF_REGS)))
          $display("sxrv_hblsu: note: store source %0d is outside the %0d-register VRF",
                   req_i.pr_old_g.r[0], VRF_REGS);
      end
    end
  end
  // synopsys translate_on

endmodule

`endif
