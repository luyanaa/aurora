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
// Tail copy. Under renaming the destination of a load is a *fresh* physical register, so "a load
// does not write past vl" leaves the tail of that fresh register holding whatever it held. That is
// correct under the tail-agnostic policy (vta = 1: the tail is architected as unspecified) and
// wrong under tail-undisturbed (vta = 0: the tail must keep its previous architectural value). The
// unit therefore copies granules [written, ELEMS) of every lane from the old mapping (pr_acc, which
// the sequencer keeps alive exactly when vta = 0) into the new one, through the same drain and fill
// ports the store datapath uses. Two cycles per granule, per lane, in parallel; a full-length load
// and every vta = 1 load copy nothing.
//
// Masking. A masked store (vm = 0) gates the write strobes element by element: the beat is still
// issued, and only the bytes of the elements v0 selects are strobed. The mask is read out of the
// register file through the drain port before the transfer starts - one granule per lane per cycle,
// 32 cycles at SEW 64 - and kept as one bit per element, which is what the strobe needs. A masked
// *load* skips the elements v0 clears instead: the fill port is not addressed for them, and the beat
// retires on "element consumed" rather than on "fill granted", so a masked-off element costs a cycle
// and no register-file write. Mask-undisturbed (vma = 0) is refused at accept - the copy engine knows
// how to fill a *tail* from the old mapping, not an arbitrary per-element pattern, and a fault is a
// better answer than an unspecified one.
//
// Two datapaths, one dispatch port. req_ready_o is high only while the unit is idle: an
// accepted operation is completed before the next one is accepted (Phase 1 contract).
// Inside the unit the load datapath owns AR/R and the store datapath owns AW/W/B; they
// share no channel, no buffer and no state machine, so the read and write channels are
// already concurrent - the reason there is no load/store arbitration to write. What is
// arbitrated is lane access within a datapath, and both arbiters are round-robin over
// the lanes (see ld_ar_gnt and w_gnt) because every lane has exactly one burst of equal
// size per operation and a fixed priority would make the last lane's fill the critical
// path of every instruction.
//
// VRF ports. The fill port is the VRF's second write port: fill_en_o is a request and
// fill_ready_i is the grant, so a stalled lane simply repeats the same element, same
// register, same index - no element can be lost or duplicated. The drain port is the
// VRF's synchronous read port: drain_en_o/drain_reg_o/drain_elem_o are presented in
// cycle T and drain_data_i is valid in cycle T+1 (the same element stays addressed if
// the request is held), so the store datapath keeps the address side (st_iss_sub) and
// the capture side (st_cap_sub) in separate registers and never consumes data in the
// cycle it addresses an element.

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
    parameter int unsigned AXI_ID_W    = 4,
    parameter int unsigned OUTSTANDING = 8
) (
    input  logic clk_i,
    input  logic rst_ni,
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
    output logic [LANES-1:0][ELEM_BITS-1:0]        fill_data_o,
    // Byte strobes for the fill: at SEW 32 the last granule of an odd-length transfer carries one
    // element and must not overwrite the other half.
    output logic [LANES-1:0][ELEM_BITS/8-1:0]      fill_be_o,
    input  logic [LANES-1:0]                       fill_ready_i,
    // drain path out of the per-lane VRF (store)
    output logic [LANES-1:0]                        drain_en_o,
    output logic [LANES-1:0][$clog2(VRF_REGS)-1:0]  drain_reg_o,
    output logic [LANES-1:0][$clog2(ELEMS)-1:0]     drain_elem_o,
    input  logic [LANES-1:0][ELEM_BITS-1:0]         drain_data_i,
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
  // Geometry
  // ---------------------------------------------------------------------------
  localparam int unsigned BUS_BYTES  = AXI_DATA_W / 8;            // bytes per beat
  localparam int unsigned EPB        = AXI_DATA_W / ELEM_BITS;    // elements per beat
  localparam int unsigned BEATS      = ELEMS / EPB;               // beats per lane burst
  localparam int unsigned LANE_BYTES = ELEMS * (ELEM_BITS / 8);   // lane window
  // Granule strobes. The full mask is every byte; the low mask is the lower element of a granule
  // and is what an operation with an odd element count writes in its last granule.
  localparam logic [ELEM_BITS/8-1:0] BE_FULL = '1;
  // Bytes of one element *half*, i.e. of one binary32 when the granule holds two of them.
  localparam int unsigned HALF_BE = ELEM_BITS / 16;
  localparam logic [ELEM_BITS/8-1:0] BE_LOW  = {{(ELEM_BITS/16){1'b0}}, {(ELEM_BITS/16){1'b1}}};
  localparam int unsigned REG_W      = $clog2(VRF_REGS);
  localparam int unsigned ELEM_W     = $clog2(ELEMS);
  localparam int unsigned LANE_W     = $clog2(LANES);
  localparam int unsigned BEAT_W     = (BEATS > 1) ? $clog2(BEATS) : 1;
  localparam int unsigned CNT_W      = $clog2(BEATS + 1);         // 0 .. BEATS
  localparam int unsigned SUB_W      = $clog2(EPB);               // element in beat
  localparam int unsigned SIZE_LOG   = $clog2(BUS_BYTES);         // AXSIZE of a beat
  localparam int unsigned OUT_W      = 8;                         // outstanding counter
  // The write-side beat buffer holds a whole lane burst. It must not be shallower: the
  // gate that decides whether a new beat may be assembled is evaluated a cycle before
  // the previous beat is pushed, so a shallower fifo can wrap the write pointer onto the
  // slot the W channel is reading and corrupt a beat that is already being streamed.
  localparam int unsigned ST_FIFO    = BEATS;
  localparam int unsigned ST_PTR_W   = $clog2(ST_FIFO);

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
  localparam int unsigned NW = ELEM_W + 2;      // element counter: up to 2*ELEMS

  logic [LANES-1:0]            op_odd;       // ... and its last granule is half filled
  logic [LANES-1:0][ELEM_W:0]  op_n_q;       // granules this lane fills
  logic [LANES-1:0][CNT_W-1:0] op_beats;     // beats this lane bursts (0 .. BEATS)
  logic [LANES-1:0][SUB_W-1:0] op_last_sub;  // last valid granule of the final beat

  logic                        sew32_q;      // this operation moves 32-bit elements
  logic [31:0]                 epg;          // elements per granule: 1 or 2
  logic [31:0]                 cap_e;        // elements per lane: ELEMS or 2*ELEMS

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

  // Granules one lane writes for a given vl and width: one element per granule at SEW 64, and
  // ceil(elements / 2) at SEW 32. The accept path and the fill-expectation check both call this, so
  // the copy engine cannot disagree with the transfer about where the tail starts.
  function automatic logic [ELEM_W:0] lane_granules(input logic [63:0] vl, input logic [63:0] first,
                                                    input bit sew32);
    automatic int unsigned   cap = sew32 ? 2 * ELEMS : ELEMS;
    automatic logic [NW-1:0] ne  = vl_lane_elems(vl, first, cap);
    return sew32 ? (ELEM_W + 1)'((ne + 1'b1) >> 1) : (ELEM_W + 1)'(ne);
  endfunction

  // Granules of the whole register that a tail copy has to move: every granule no lane's transfer
  // reached. Zero for a full-length operation, which is why nothing changes on the common path.
  function automatic int unsigned tail_granules(input logic [63:0] vl, input bit sew32);
    automatic int unsigned t = 0;
    for (int unsigned l = 0; l < LANES; l++) begin
      automatic int unsigned   cap = sew32 ? 2 * ELEMS : ELEMS;
      automatic logic [NW-1:0] ne  = vl_lane_elems(vl, 64'(l) * 64'(cap), cap);
      automatic int unsigned   gr  = sew32 ? ((int'(ne) + 1) / 2) : int'(ne);
      // An odd-length SEW-32 lane also copies the upper half of the granule its transfer half
      // wrote, so that granule counts once more than the plain "granules left" number.
      t = t + (ELEMS - gr) + ((sew32 && ne[0]) ? 1 : 0);
    end
    return t;
  endfunction

  // Index, inside its beat, of the last element this lane owns. Equal to EPB-1 whenever
  // the lane's element count is a whole number of beats, which is the full-width case.
  function automatic logic [SUB_W-1:0] last_sub_of(input logic [ELEM_W:0] n);
    return (n == '0) ? '0 : SUB_W'((int'(n) - 1) & (EPB - 1));
  endfunction

  always_comb begin
    epg   = sew32_q ? 32'd2 : 32'd1;
    cap_e = sew32_q ? 32'(2*ELEMS) : 32'(ELEMS);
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
  // Mask phase: the mask granules are read out of the register file before the transfer
  logic             mk_active_q;
  logic             masked_q;                 // this operation is masked
  logic             op_ld_q;                  // ... and it is a load (for the phase hand-off)
  logic [REG_W-1:0] mask_reg_q;               // physical register v0 maps to
  logic [LANES-1:0][ELEM_W:0] mk_g_q;         // next mask granule to read
  logic [LANES-1:0] mk_cap_q;                 // a mask granule arrives this cycle
  logic [LANES-1:0][2*ELEMS-1:0] mask_q;      // one bit per element
  logic             mk_done;
  // Tail copy of a tail-undisturbed load (see the header note)
  logic             vta_q;
  logic [REG_W-1:0] acc_q;
  logic             cp_needed_q;
  logic             cp_active_q;
  logic [LANES-1:0][ELEM_W:0] cp_g_q;      // granule this lane is copying
  logic [LANES-1:0]           cp_phase_q;  // 0 = address the read, 1 = write the data back
  logic [LANES-1:0]           cp_done;
  logic [3:0]       idx_q;
  logic [3:0]       gen_q;
  logic [63:0]      base_q;
  logic [REG_W-1:0] reg_q;
  logic             accept;

  assign req_ready_o = !busy_q;
  assign accept      = req_valid_i && req_ready_o;

  // The width field of a vector load/store is funct3: 111 for 64-bit, 110 for 32-bit. vtype's SEW
  // is the configuration the instruction was issued under - the sequencer captures it into the
  // queue entry at accept, so this is a per-instruction comparison and not a level comparison
  // against whatever the last configuration happened to be.
  logic             width_ok;
  assign width_ok = (req_i.instr[14:12] == ((sxrv_pkg::sxrv_vtype_sew(req_i.vtype) == 32)
                                            ? sxrv_pkg::WIDTH_32 : sxrv_pkg::WIDTH_64));

  // A masked load under vma = 0 would have to leave the masked-off elements holding their previous
  // architectural value, which needs the copy engine generalised from a tail to a per-element
  // pattern. Until then the operation faults precisely, in the accept cycle, with its own
  // instruction word in tval.
  logic             mask_ok;

  logic             op_is_ld;
  logic             op_is_st;
  assign op_is_ld = (req_i.op == sxrv_pkg::OP_VLD);
  assign op_is_st = (req_i.op == sxrv_pkg::OP_VST);
  assign mask_ok  = !(req_i.uses_mask && op_is_ld && !req_i.vtype[7]);

  // ---------------------------------------------------------------------------
  // AXI handshakes, used by both datapaths and by the simulation checks
  // ---------------------------------------------------------------------------
  logic ar_fire, aw_fire, r_fire, w_fire, b_fire;

  // ---------------------------------------------------------------------------
  // Load datapath: AR arbitration, R accumulation, element fill
  // ---------------------------------------------------------------------------
  logic [LANE_W-1:0]        ld_ar_rr;                        // round-robin base
  logic [LANES-1:0]         ld_ar_done;                      // burst requested
  logic [LANES-1:0][CNT_W-1:0] ld_rx_num;                    // beats received
  logic [LANES-1:0][CNT_W-1:0] ld_dr_num;                    // beats drained
  logic [LANES-1:0][SUB_W-1:0] ld_sub;                       // element in drain beat
  logic [ELEM_BITS-1:0]     ld_buf [LANES][BEATS][EPB];
  logic [OUT_W-1:0]         rd_out;                          // bursts not yet closed

  logic [LANES-1:0]         ld_ar_gnt_one;
  logic [LANE_W-1:0]        ld_ar_gnt;
  logic                     ld_ar_any;
  logic [LANES-1:0]         ld_fill_en;
  logic [LANES-1:0]         ld_skip;      // masked off: consume the element, write nothing

  function automatic int unsigned ld_slot(input logic [CNT_W-1:0] num);
    return int'(num) % BEATS;
  endfunction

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
      // A lane whose slice is past vl has zero beats: it must not issue an address at
      // all, because AXI has no zero-length burst (arlen = -1 wraps to 255).
      if (ld_active_q && !ld_ar_done[LANE_W'(k)] && (op_beats[LANE_W'(k)] != '0)) begin
        ld_ar_any = 1'b1;
        ld_ar_gnt = LANE_W'(k);
      end
    end
  end

  assign ld_ar_gnt_one = LANES'(1) << ld_ar_gnt;

  assign axi_arid_o    = AXI_ID_W'(ld_ar_gnt);
  assign axi_araddr_o  = 32'(base_q + (64'(ld_ar_gnt) * 64'(LANE_BYTES)));
  // One burst per lane, as long as that lane has elements: a slice that ends inside the
  // lane's window turns into a shorter burst instead of a full one that is then thrown
  // away, and a slice that ends before the lane starts turns into no burst at all.
  assign axi_arlen_o   = 8'(op_beats[ld_ar_gnt] - CNT_W'(1));
  assign axi_arsize_o  = 3'(SIZE_LOG);
  assign axi_arburst_o = 2'b01;                                     // INCR
  // Read credit guard: the outstanding counter is what makes OUTSTANDING a real limit
  // rather than a comment, so raising the parameter later does not need a new arbiter.
  assign axi_arvalid_o = ld_active_q && ld_ar_any && (rd_out < OUT_W'(OUTSTANDING));

  assign ar_fire = axi_arvalid_o && axi_arready_i;

  // ---------------------------------------------------------------------------
  // R channel: beats are routed by RID, which the AR arbiter set to the lane index
  // ---------------------------------------------------------------------------
  logic [LANE_W-1:0] rx_lane;
  int unsigned       rx_slot;
  assign rx_lane = axi_rid_i[LANE_W-1:0];

  // Precomputed so the beat write is a plain indexed assignment; a function call inside
  // the index of a non-blocking assignment is not worth the tool risk.
  always_comb rx_slot = ld_slot(ld_rx_num[rx_lane]);

  // A beat is accepted only if that lane's burst is open and still short of BEATS
  // beats; the beat buffer holds a whole burst, so a lane never blocks the channel.
  assign axi_rready_o = axi_rvalid_i && ld_active_q && ld_ar_done[rx_lane] &&
                        (ld_rx_num[rx_lane] < op_beats[rx_lane]);

  assign r_fire = axi_rvalid_i && axi_rready_o;

  // ---------------------------------------------------------------------------
  // Fill path: one element per lane per cycle straight out of the beat buffer
  // ---------------------------------------------------------------------------
  // The fill and drain outputs are muxed in one place further down, because three engines share
  // them: the load transfer, the store transfer, and the tail copy. Each produces its own request
  // set and exactly one of them is active at a time.
  logic [LANES-1:0][REG_W-1:0]   ld_fill_reg;
  logic [LANES-1:0][ELEM_W-1:0]  ld_fill_elem;
  logic [LANES-1:0][ELEM_BITS-1:0] ld_fill_data;
  logic [LANES-1:0][ELEM_BITS/8-1:0] ld_fill_be;

  always_comb begin
    ld_fill_reg  = '0;
    ld_fill_elem = '0;
    ld_fill_data = '0;
    ld_fill_be   = '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      // The element stays presented until the VRF grants it, so back-pressure
      // repeats a write instead of skipping it. The last beat of a short lane retires
      // early, at op_last_sub, so an element at or past vl is never addressed by the
      // fill port at all: the tail of the destination keeps its previous value.
      automatic int unsigned gi = (int'(ld_dr_num[l]) * EPB) + int'(ld_sub[l]);
      automatic logic        m_lo, m_hi, base_en;
      base_en         = ld_active_q && (ld_rx_num[l] != ld_dr_num[l]) &&
                        (ld_dr_num[l] < op_beats[l]);
      // The element mask of the granule being filled. At SEW 64 the granule is one element, at
      // SEW 32 it carries two and each half is selected on its own.
      if (!masked_q) begin
        m_lo = 1'b1;
        m_hi = 1'b1;
      end else if (sew32_q) begin
        m_lo = mask_q[l][2*gi];
        m_hi = mask_q[l][2*gi + 1];
      end else begin
        m_lo = mask_q[l][gi];
        m_hi = m_lo;
      end
      ld_fill_reg[l]  = reg_q;
      ld_fill_elem[l] = ELEM_W'(gi);
      ld_fill_data[l] = ld_buf[l][ld_slot(ld_dr_num[l])][int'(ld_sub[l])];
      // The last granule of an odd-length transfer carries one element, so its upper half is not
      // part of the operation and must keep whatever the destination held - and that composes with
      // the mask: a half-selected granule writes only the half it was given.
      ld_fill_be[l]   = (op_odd[l] && (gi == (int'(op_n_q[l]) - 1))) ? BE_LOW : BE_FULL;
      ld_fill_be[l]   = ld_fill_be[l] & {(m_hi ? {HALF_BE{1'b1}} : {HALF_BE{1'b0}}),
                                         (m_lo ? {HALF_BE{1'b1}} : {HALF_BE{1'b0}})};
      // A masked-off element is *consumed*: no fill is issued, and the counter advances anyway, so
      // the beat retires instead of stalling on a register-file write that will never happen.
      ld_fill_en[l]   = base_en && (m_lo || m_hi);
      ld_skip[l]      = base_en && !(m_lo || m_hi);
    end
  end

  // ---------------------------------------------------------------------------
  // Mask phase: read v0 out of the register file, one granule per lane per cycle
  //
  // The drain port is free here - a load has not started and a store has not either - so the mask
  // arrives through the same port the store datapath and the tail copy use, one cycle after each
  // address. One bit per element is kept, because that is what the write strobe needs: the plain
  // RVV layout puts the mask bit of element i in bit 0 of element i of v0, so at SEW 32 a granule
  // carries two of them.
  // ---------------------------------------------------------------------------
  logic [LANES-1:0]                   mk_dr_en;
  logic [LANES-1:0][REG_W-1:0]        mk_dr_reg;
  logic [LANES-1:0][ELEM_W-1:0]       mk_dr_elem;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++)
      mk_dr_en[l] = mk_active_q && (mk_g_q[l] < (ELEM_W + 1)'(ELEMS));
    mk_dr_reg  = {LANES{REG_W'(0)}};
    mk_dr_elem = '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      mk_dr_reg[l]  = mask_reg_q;
      mk_dr_elem[l] = ELEM_W'(mk_g_q[l]);
    end
  end

  logic [LANES-1:0] mk_lane_done;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++)
      mk_lane_done[l] = (mk_g_q[l] == (ELEM_W + 1)'(ELEMS));
  end

  // The phase ends one cycle after its last request, because that is when the last mask granule
  // arrives - hence the mk_cap_q test as well as the counters.
  assign mk_done = mk_active_q && (&mk_lane_done) && (mk_cap_q == '0);

  // ---------------------------------------------------------------------------
  // Tail copy: granules [written, ELEMS) of each lane, old mapping -> new mapping
  //
  // Two cycles per granule: address the drain in one cycle, write what comes back in the next.
  // The drain request is held for both, which is the VRF's documented contract for reading one
  // element (the same address stays presented and the data stays valid), so the value cannot be
  // lost when the fill port is denied for a cycle.
  //
  // At SEW 32 the first copied granule of an odd-length transfer is the half one: the transfer
  // wrote its low element and the high element belongs to the tail, so that granule is written with
  // the high half only and every later granule with the whole strobe.
  // ---------------------------------------------------------------------------
  localparam logic [ELEM_BITS/8-1:0] BE_HIGH = {{(ELEM_BITS/16){1'b1}}, {(ELEM_BITS/16){1'b0}}};

  // A lane is done copying when its granule index reaches ELEMS, i.e. when it never had a tail at
  // all or has just written the last granule of it.
  always_comb begin
    for (int unsigned l = 0; l < LANES; l++)
      cp_done[l] = (cp_g_q[l] == (ELEM_W + 1)'(ELEMS));
  end

  logic [LANES-1:0]                  cp_dr_en;
  logic [LANES-1:0][REG_W-1:0]       cp_dr_reg;
  logic [LANES-1:0][ELEM_W-1:0]      cp_dr_elem;
  logic [LANES-1:0]                  cp_fill_en;
  logic [LANES-1:0][REG_W-1:0]       cp_fill_reg;
  logic [LANES-1:0][ELEM_W-1:0]      cp_fill_elem;
  logic [LANES-1:0][ELEM_BITS-1:0]   cp_fill_data;
  logic [LANES-1:0][ELEM_BITS/8-1:0] cp_fill_be;
  logic [LANES-1:0][ELEM_BITS/8-1:0] cp_be_q;    // strobe for the granule being copied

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
      cp_dr_en[l]     = cp_active_q && !cp_done[l];
      cp_dr_reg[l]    = acc_q;
      cp_dr_elem[l]   = ELEM_W'(cp_g_q[l]);
      cp_fill_en[l]   = cp_active_q && cp_phase_q[l] && !cp_done[l];
      cp_fill_reg[l]  = reg_q;
      cp_fill_elem[l] = ELEM_W'(cp_g_q[l]);
      cp_fill_data[l] = drain_data_i[l];        // valid one cycle after the addressed granule
      cp_fill_be[l]   = cp_be_q[l];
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
      end else if (cp_active_q) begin
        fill_en_o[l]   = cp_fill_en[l];
        fill_reg_o[l]  = cp_fill_reg[l];
        fill_elem_o[l] = cp_fill_elem[l];
        fill_data_o[l] = cp_fill_data[l];
        fill_be_o[l]   = cp_fill_be[l];
        drain_en_o[l]  = cp_dr_en[l];
        drain_reg_o[l] = cp_dr_reg[l];
        drain_elem_o[l]= cp_dr_elem[l];
      end else if (ld_active_q) begin
        fill_en_o[l]   = ld_fill_en[l];
        fill_reg_o[l]  = ld_fill_reg[l];
        fill_elem_o[l] = ld_fill_elem[l];
        fill_data_o[l] = ld_fill_data[l];
        fill_be_o[l]   = ld_fill_be[l];
      end else if (st_active_q) begin
        drain_en_o[l]  = st_dr_en[l];
        drain_reg_o[l] = st_dr_reg[l];
        drain_elem_o[l]= st_dr_elem[l];
      end
    end
  end

  // Last element of the beat the fill path is retiring. Derived from the drain counter,
  // which is the same beat here: a beat is filled element by element and only retired
  // when its last valid element is granted.
  logic [LANES-1:0][SUB_W-1:0] ld_sub_end;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++)
      ld_sub_end[l] = (ld_dr_num[l] == (op_beats[l] - CNT_W'(1))) ?
                      op_last_sub[l] : SUB_W'(EPB - 1);
  end

  // ---------------------------------------------------------------------------
  // Store datapath: drain reads, beat assembly, AW/W arbitration, B collection
  // ---------------------------------------------------------------------------
  logic [LANES-1:0]            st_aw_done;
  logic [LANES-1:0]            st_b_done;
  logic [LANES-1:0][CNT_W-1:0] st_rd_num;                    // beats pushed to the fifo
  logic [LANES-1:0][CNT_W-1:0] st_iss_beat;                   // beat being addressed
  logic [LANES-1:0][SUB_W-1:0] st_iss_sub;                   // element addressed now
  logic [LANES-1:0][SUB_W-1:0] st_cap_sub;                   // element returning now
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

  typedef enum logic [1:0] {W_IDLE, W_AW, W_DATA} w_state_e;
  w_state_e w_state;

  function automatic logic [ST_PTR_W-1:0] st_ptr_inc(input logic [ST_PTR_W-1:0] p);
    return ST_PTR_W'((int'(p) + 1) % ST_FIFO);
  endfunction

  // Drain address side. A new beat may only start if its buffer slot is free; once a
  // beat is under way (st_iss_sub != 0) the remaining EPB-1 elements are issued
  // unconditionally because nothing else can take the slot before the beat is pushed.
  logic [LANES-1:0][REG_W-1:0]  st_dr_reg;
  logic [LANES-1:0][ELEM_W-1:0] st_dr_elem;

  always_comb begin
    st_dr_reg  = '0;
    st_dr_elem = '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      // The address side counts the beats it has *started*, not the beats that have
      // been pushed: a push lands one cycle after the last element is addressed, and
      // gating on the push count would address one element past the end of the
      // operation and write it into the fifo slot the W channel is reading.
      st_dr_en[l]   = st_active_q && (st_iss_beat[l] < op_beats[l]) &&
                      ((st_iss_sub[l] != '0) || (st_cnt[l] < CNT_W'(ST_FIFO)));
      st_dr_reg[l]  = reg_q;
      st_dr_elem[l] = ELEM_W'((int'(st_iss_beat[l]) * EPB) + int'(st_iss_sub[l]));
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
      // is not eligible and it also is not owed a B response (see st_lane_done).
      if (st_active_q && !st_aw_done[LANE_W'(k)] && (op_beats[LANE_W'(k)] != '0)) begin
        w_gnt_any = 1'b1;
        w_gnt     = LANE_W'(k);
      end
    end
  end

  assign axi_awid_o    = AXI_ID_W'(w_lane);
  assign axi_awaddr_o  = 32'(base_q + (64'(w_lane) * 64'(LANE_BYTES)));
  assign axi_awlen_o   = 8'(op_beats[w_lane] - CNT_W'(1));
  assign axi_awsize_o  = 3'(SIZE_LOG);
  assign axi_awburst_o = 2'b01;                                     // INCR
  // The grant is locked in w_lane for the whole burst, so the AW of the next lane
  // cannot appear until this lane's WLAST: W beats of one burst never interleave.
  assign axi_awvalid_o = (w_state == W_AW);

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
      // A granule inside the burst is full; the last one is full unless the operation ends on an
      // odd element, in which case only its lower half is written.
      wstrb_last[k*8 +: 8] = (k < int'(op_last_sub[w_lane]))
                             ? BE_FULL
                             : ((k > int'(op_last_sub[w_lane]))
                                ? '0
                                : (op_odd[w_lane] ? BE_LOW : BE_FULL));
  end

  // The element mask of the beat on the bus: one granule per -- k, and at SEW 32 each granule
  // carries two elements, so each half of its eight bytes is gated on its own element.
  logic [AXI_DATA_W/8-1:0] wstrb_m;

  always_comb begin
    for (int unsigned k = 0; k < EPB; k++) begin
      automatic int unsigned g = (int'(w_beat) * EPB) + k;
      if (!masked_q) begin
        wstrb_m[k*8 +: 8] = 8'hFF;
      end else if (sew32_q) begin
        wstrb_m[k*8 +: 8] = {(mask_q[w_lane][2*g + 1] ? 4'hF : 4'h0),
                             (mask_q[w_lane][2*g + 0] ? 4'hF : 4'h0)};
      end else begin
        wstrb_m[k*8 +: 8] = mask_q[w_lane][g] ? 8'hFF : 8'h00;
      end
    end
  end

  // A masked store still issues its beats; it just strobes the bytes v0 selects. That is what
  // makes masking a strobe question on the write side rather than a datapath question.
  assign axi_wstrb_o = ((w_beat == BEAT_W'(op_beats[w_lane] - CNT_W'(1))) ?
                        wstrb_last : wstrb_full) & wstrb_m;
  assign axi_wvalid_o = (w_state == W_DATA) && (st_cnt[w_lane] != '0);
  assign axi_wlast_o  = (w_state == W_DATA) &&
                        (w_beat == BEAT_W'(op_beats[w_lane] - CNT_W'(1)));

  assign aw_fire = axi_awvalid_o && axi_awready_i;
  assign w_fire  = axi_wvalid_o && axi_wready_i;

  // B channel: one response per AW, so a response is only legal for a lane whose AW was
  // accepted and whose response is still missing.
  assign b_lane      = axi_bid_i[LANE_W-1:0];
  assign axi_bready_o = st_active_q && (|(st_aw_done & ~st_b_done));
  assign b_fire      = axi_bvalid_i && axi_bready_o;

  // ---------------------------------------------------------------------------
  // Beat accounting shared by the datapaths' sequential logic
  // ---------------------------------------------------------------------------
  logic [LANES-1:0]  st_push;
  logic [LANES-1:0]  st_pop;
  logic [OUT_W-1:0]  rd_out_nxt;

  // End of the beat being addressed, and of the beat being captured. They differ by one
  // cycle of drain latency, so the capture side needs its own beat index (st_cap_beat).
  logic [LANES-1:0][SUB_W-1:0] st_sub_end, st_cap_end;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      st_sub_end[l] = (st_iss_beat[l] == (op_beats[l] - CNT_W'(1))) ?
                      op_last_sub[l] : SUB_W'(EPB - 1);
      st_cap_end[l] = (st_cap_beat[l] == (op_beats[l] - CNT_W'(1))) ?
                      op_last_sub[l] : SUB_W'(EPB - 1);
      st_push[l] = st_cap_vld[l] && (st_cap_sub[l] == st_cap_end[l]);
      st_pop[l]  = w_fire && (w_lane == LANE_W'(l));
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
  logic [LANES-1:0] ld_lane_done, st_lane_done;
  logic        ld_finish, st_finish, op_finish, cp_start, cp_finish;

  assign ld_clr = accept && op_is_ld;
  assign st_clr = accept && op_is_st;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      // A lane is done when it has retired its own beats. A lane with zero beats is done
      // immediately, and it owes no B response because it never issued an AW, which is
      // what lets vl = 0 complete on the cycle after it is accepted.
      ld_lane_done[l] = (ld_dr_num[l] == op_beats[l]);
      st_lane_done[l] = (st_rd_num[l] == op_beats[l]) && (st_cnt[l] == '0) &&
                        ((op_beats[l] == '0) || st_b_done[l]);
    end
  end

  assign ld_finish = ld_active_q && (&ld_lane_done);
  assign st_finish = st_active_q && (&st_lane_done);
  // A tail-undisturbed load does not finish when its fills do: it enters the copy phase, which
  // holds the unit busy until every lane's tail has been moved.
  // Qualified by !cp_active_q: ld_finish stays true for as long as the copy runs (the load
  // datapath is finished, not cleared), and a start that did not clear itself would restart the
  // copy on every cycle and never complete.
  assign cp_start  = ld_finish && cp_needed_q && !cp_active_q;
  assign cp_finish = cp_active_q && (&cp_done);
  assign op_finish = (ld_finish && !cp_needed_q) || st_finish || cp_finish;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      busy_q       <= 1'b0;
      ld_active_q  <= 1'b0;
      st_active_q  <= 1'b0;
      idx_q        <= '0;
      gen_q        <= '0;
      base_q       <= '0;
      reg_q        <= '0;
      sew32_q      <= 1'b0;
      mk_active_q  <= 1'b0;
      masked_q     <= 1'b0;
      op_ld_q      <= 1'b0;
      mask_reg_q   <= '0;
      mk_g_q       <= '0;
      mk_cap_q     <= '0;
      mask_q       <= '0;
      vta_q        <= 1'b1;
      acc_q        <= '0;
      cp_needed_q  <= 1'b0;
      cp_active_q  <= 1'b0;
      cp_g_q       <= '0;
      cp_phase_q   <= '0;
      done_valid_o <= 1'b0;
      done_o       <= '0;
    end else begin
      // One pulse, one transaction: the pulse is the only completion this unit emits.
      done_valid_o   <= 1'b0;
      done_o.data    <= '0;
      done_o.fault   <= 1'b0;
      done_o.tval    <= '0;
      if (accept && (!width_ok || !mask_ok)) begin
        // Two reasons to refuse an operation at accept. The instruction says how wide its elements
        // are and vtype says what SEW is; RVV requires them to agree, and a unit that ignored the
        // disagreement would either move half an element or move two of them as one. Or the
        // operation is a masked load under vma = 0, which this unit cannot serve yet. Either way,
        // fault on the instruction word in the accept cycle, so the queue is never held behind an
        // operation the unit will not perform.
        busy_q       <= 1'b0;
        done_valid_o <= 1'b1;
        done_o.idx   <= req_i.idx;
        done_o.gen   <= req_i.gen;
        done_o.fault <= 1'b1;
        done_o.tval  <= {32'h0, req_i.instr};
        // The operation is accepted and completes in this cycle, and it owes no fills: the same
        // bookkeeping the datapath path does on its final cycle, so the next operation's
        // expectation is not compared against this one's.
        exp_fills_op <= 0;
      end else if (accept) begin
        busy_q      <= 1'b1;
        idx_q       <= req_i.idx;
        gen_q       <= req_i.gen;
        base_q      <= req_i.rs1;
        // Register numbers are narrowed to the implemented VRF width. A load writes its
        // destination (vd, pr_dst). A store reads its data register from vs3, which in an
        // RVV store word is the *destination* field [11:7] - the vs2 field holds the store
        // sub-opcode (sumop), not a register. The renamed mapping of that field therefore
        // arrives on pr_acc, and reading pr_src2 here would drain whatever register the
        // field's bit pattern happens to name.
        reg_q       <= REG_W'((op_is_ld ? req_i.pr_dst : req_i.pr_acc));
        // vl becomes the per-lane element count here, once, so every counter below compares
        // against a register instead of a vl-derived quantity. The granule count is derived from
        // it combinationally, because how many granules a lane's elements occupy depends on the
        // width the operation was issued at - which is settled on this same edge.
        // Both the element count and the granule count are settled on this edge, from the width
        // carried by the *request*: deriving one of them next cycle from a register this edge is
        // still writing gives the two counters different opinions of the operation's width, and a
        // 128-element load then arrives with a granule count that does not fit its counter.
        sew32_q <= (sxrv_pkg::sxrv_vtype_sew(req_i.vtype) == 32);
        // The tail copy needs the old mapping of the destination, which the sequencer only keeps
        // alive for a tail-undisturbed destination - so pr_acc is valid exactly when vta_q is 0.
        vta_q   <= !req_i.vtype[6];
        acc_q   <= REG_W'(req_i.pr_acc);
        // vl = 0 never reaches the copy: with no element to move the sequencer does not allocate a
        // destination at all, and pr_dst would name a register this operation does not own.
        cp_needed_q <= op_is_ld && !req_i.vtype[6] && (req_i.vl != 64'd0) &&
                       (tail_granules(req_i.vl, sxrv_pkg::sxrv_vtype_sew(req_i.vtype) == 32) != 0);
        for (int unsigned l = 0; l < LANES; l++) begin
          automatic int unsigned   cap;
          automatic logic [NW-1:0] ne;
          cap = (sxrv_pkg::sxrv_vtype_sew(req_i.vtype) == 32) ? 2*ELEMS : ELEMS;
          ne  = vl_lane_elems(req_i.vl, 64'(l) * 64'(cap), cap);
          op_n_q[l] <= lane_granules(req_i.vl, 64'(l) * 64'(cap),
                                     sxrv_pkg::sxrv_vtype_sew(req_i.vtype) == 32);
          op_odd[l] <= (sxrv_pkg::sxrv_vtype_sew(req_i.vtype) == 32) && ne[0];
        end
        // A masked operation reads v0 first, and only then starts its transfer: the mask phase
        // owns the drain port for as long as it runs.
        masked_q    <= req_i.uses_mask;
        mask_reg_q  <= REG_W'(req_i.pr_mask);
        op_ld_q     <= op_is_ld;
        mk_g_q      <= '0;
        mk_cap_q    <= '0;
        mk_active_q <= req_i.uses_mask && (op_is_ld || op_is_st);
        ld_active_q <= op_is_ld && !req_i.uses_mask;
        st_active_q <= op_is_st && !req_i.uses_mask;
        if (!(op_is_ld || op_is_st)) begin
          // Not a unit-stride move: complete at once rather than hold the issue queue
          // behind an operation this unit will never start.
          busy_q       <= 1'b0;
          ld_active_q  <= 1'b0;
          st_active_q  <= 1'b0;
          done_valid_o <= 1'b1;
          done_o.idx   <= req_i.idx;
          done_o.gen   <= req_i.gen;
        end
      end else if (mk_done) begin
        // The mask is in: the transfer this unit was accepted for starts now.
        mk_active_q <= 1'b0;
        ld_active_q <= op_ld_q;
        st_active_q <= !op_ld_q;
      end else if (op_finish) begin
        busy_q       <= 1'b0;
        ld_active_q  <= 1'b0;
        st_active_q  <= 1'b0;
        cp_active_q  <= 1'b0;
        done_valid_o <= 1'b1;
        done_o.idx   <= idx_q;
        done_o.gen   <= gen_q;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Mask capture: the granule addressed last cycle arrives now
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      mk_cap_q <= '0;
      mk_g_q   <= '0;
      mask_q   <= '0;
    end else if (accept) begin
      mk_cap_q <= '0;
      mk_g_q   <= '0;
      mask_q   <= '0;
    end else if (mk_active_q) begin
      for (int unsigned l = 0; l < LANES; l++) begin
        automatic int signed cg;
        cg = int'(mk_g_q[l]) - 1;
        if (mk_cap_q[l] && (cg >= 0) && (cg < int'(ELEMS))) begin
          // One bit per element, and the width decides where it lands: at SEW 64 the granule *is*
          // the element, at SEW 32 it carries two and one granule of v0 yields two bits. Writing
          // both layouts unconditionally corrupts the other one - bit cg of the element vector is
          // element cg, which at SEW 32 is the *high* half of granule cg/2.
          if (sew32_q) begin
            mask_q[l][2*cg]     <= drain_data_i[l][0];
            mask_q[l][2*cg + 1] <= drain_data_i[l][32];
          end else begin
            mask_q[l][cg]       <= drain_data_i[l][0];
          end
        end
        if (mk_dr_en[l]) mk_g_q[l] <= mk_g_q[l] + (ELEM_W + 1)'(1);
      end
      mk_cap_q <= mk_dr_en;
    end
  end

  // ---------------------------------------------------------------------------
  // Tail copy state
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      cp_active_q <= 1'b0;
      cp_g_q      <= '0;
      cp_phase_q  <= '0;
      cp_be_q     <= '0;
    end else if (cp_start) begin
      cp_active_q <= 1'b1;
      cp_phase_q  <= '0;
      for (int unsigned l = 0; l < LANES; l++) begin
        // An odd-length SEW-32 lane wrote the low element of granule op_n-1, so the copy starts one
        // granule earlier and writes that granule's upper half.
        cp_g_q[l]  <= op_odd[l] ? (op_n_q[l] - (ELEM_W + 1)'(1)) : op_n_q[l];
        cp_be_q[l] <= op_odd[l] ? BE_HIGH : BE_FULL;
      end
    end else if (cp_active_q && cp_finish) begin
      cp_active_q <= 1'b0;
    end else if (cp_active_q) begin
      for (int unsigned l = 0; l < LANES; l++) begin
        if (cp_fill_en[l] && fill_ready_i[l]) begin
          // The granule is written: next cycle addresses the following one, whole.
          cp_phase_q[l] <= 1'b0;
          cp_g_q[l]     <= cp_g_q[l] + (ELEM_W + 1)'(1);
          cp_be_q[l]    <= BE_FULL;
        end else if (cp_phase_q[l] == 1'b0) begin
          cp_phase_q[l] <= 1'b1;   // the read was addressed; its data arrives next cycle
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Load datapath state
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ld_ar_rr   <= '0;
      ld_ar_done <= '0;
      ld_rx_num  <= '0;
      ld_dr_num  <= '0;
      ld_sub     <= '0;
      rd_out     <= '0;
    end else if (ld_clr) begin
      ld_ar_rr   <= '0;
      ld_ar_done <= '0;
      ld_rx_num  <= '0;
      ld_dr_num  <= '0;
      ld_sub     <= '0;
      rd_out     <= '0;
    end else if (ld_active_q) begin
      // AR: one burst per lane, rotating base so lane 0 is not always first.
      if (ar_fire) begin
        ld_ar_done <= ld_ar_done | ld_ar_gnt_one;
        ld_ar_rr   <= LANE_W'((int'(ld_ar_gnt) + 1) % LANES);
      end
      // R: accumulate the beat, then the fill path retires it element by element.
      if (r_fire) begin
        for (int unsigned k = 0; k < EPB; k++)
          ld_buf[rx_lane][rx_slot][k] <= axi_rdata_i[k*ELEM_BITS +: ELEM_BITS];
        ld_rx_num[rx_lane] <= ld_rx_num[rx_lane] + CNT_W'(1);
      end
      // Fill: advance only on the VRF grant, so a stalled lane repeats the element.
      for (int unsigned l = 0; l < LANES; l++) begin
        if ((ld_fill_en[l] && fill_ready_i[l]) || ld_skip[l]) begin
          // The beat ends at EPB-1 unless it is this lane's last beat and the lane owns
          // fewer than EPB elements of it, in which case it ends at op_last_sub and the
          // elements at or past vl are never presented to the VRF at all.
          if (ld_sub[l] == ld_sub_end[l]) begin
            ld_sub[l]    <= '0;
            ld_dr_num[l] <= ld_dr_num[l] + CNT_W'(1);
          end else begin
            ld_sub[l] <= ld_sub[l] + SUB_W'(1);
          end
        end
      end
      rd_out <= rd_out_nxt;
    end
  end

  // ---------------------------------------------------------------------------
  // Store datapath state
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      st_aw_done <= '0;
      st_b_done  <= '0;
      st_rd_num  <= '0;
      st_iss_beat<= '0;
      st_iss_sub <= '0;
      st_cap_sub <= '0;
      st_cap_beat <= '0;
      st_cap_vld <= '0;
      st_cnt     <= '0;
      st_wr_ptr  <= '0;
      st_rd_ptr  <= '0;
      w_state    <= W_IDLE;
      w_lane     <= '0;
      w_rr       <= '0;
      w_beat     <= '0;
    end else if (st_clr) begin
      st_aw_done <= '0;
      st_b_done  <= '0;
      st_rd_num  <= '0;
      st_iss_beat<= '0;
      st_iss_sub <= '0;
      st_cap_sub <= '0;
      st_cap_beat <= '0;
      st_cap_vld <= '0;
      st_cnt     <= '0;
      st_wr_ptr  <= '0;
      st_rd_ptr  <= '0;
      w_state    <= W_IDLE;
      w_lane     <= '0;
      w_rr       <= '0;
      w_beat     <= '0;
    end else if (st_active_q) begin
      // Capture side: the element addressed last cycle returns now. Waiting one cycle
      // is what makes the drain a synchronous SRAM read rather than a combinational
      // path out of the register file.
      for (int unsigned l = 0; l < LANES; l++)
        st_cap_vld[l] <= st_dr_en[l];
      st_cap_sub <= st_iss_sub;
      st_cap_beat <= st_iss_beat;
      for (int unsigned l = 0; l < LANES; l++) begin
        if (st_cap_vld[l])
          st_buf[l][st_wr_ptr[l]][int'(st_cap_sub[l])] <= drain_data_i[l];
        if (st_push[l]) begin
          st_wr_ptr[l] <= st_ptr_inc(st_wr_ptr[l]);
          st_rd_num[l] <= st_rd_num[l] + CNT_W'(1);
        end
        if (st_pop[l]) st_rd_ptr[l] <= st_ptr_inc(st_rd_ptr[l]);
        st_cnt[l] <= st_cnt[l] + CNT_W'(st_push[l]) - CNT_W'(st_pop[l]);
      end
      // Address side, one element per lane per cycle (subject to buffer space). The
      // beat counter advances when its last element has been addressed, which is one
      // cycle before that element is captured.
      for (int unsigned l = 0; l < LANES; l++) begin
        if (st_dr_en[l]) begin
          if (st_iss_sub[l] == st_sub_end[l]) begin
            st_iss_sub[l]  <= '0;
            st_iss_beat[l] <= st_iss_beat[l] + CNT_W'(1);
          end else begin
            st_iss_sub[l] <= st_iss_sub[l] + SUB_W'(1);
          end
        end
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
          if (aw_fire) begin
            st_aw_done[w_lane] <= 1'b1;
            w_rr               <= LANE_W'((int'(w_lane) + 1) % LANES);
            w_beat             <= '0;
            w_state            <= W_DATA;
          end
        end
        W_DATA: begin
          if (w_fire) begin
            if (w_beat == BEAT_W'(op_beats[w_lane] - CNT_W'(1))) w_state <= W_IDLE;
            else w_beat <= w_beat + BEAT_W'(1);
          end
        end
        default: w_state <= W_IDLE;
      endcase
      // B channel: tag the response by ID so out-of-order responses would still land
      // on the right lane.
      if (b_fire) st_b_done[b_lane] <= 1'b1;
    end
  end

  // ---------------------------------------------------------------------------
  // Simulation-only contract checks
  // ---------------------------------------------------------------------------
  // synopsys translate_off
  // Bytes a request may touch and fills a load owes, both from its own vl rather than from
  // the register geometry: a short operation is allowed to sit where a full-width one would
  // run off the top of the address space, and it owes no fills past vl.
  function automatic logic [63:0] op_bytes(input logic [63:0] vl);
    // The lane window is a number of bytes and it does not change with the width: 32 elements of
    // 8 bytes and 64 elements of 4 bytes are the same 256 bytes per lane.
    return (vl > 64'(LANES * cap_e)) ? 64'(LANES * LANE_BYTES) :
                                       (vl * 64'(32'(ELEM_BITS / 8) / epg));
  endfunction

  // Fills are per granule: ceil(elements / 2) of them at SEW 32 for the same element count. The
  // width is an argument rather than the registered `sew32_q`, because the expectation is computed
  // on the accept cycle - the same edge that sets sew32_q - and reading the register there answers
  // for the *previous* operation.
  function automatic int unsigned op_fills(input logic [63:0] vl, input bit sew32);
    int unsigned e;
    e = sew32 ? 2 : 1;
    return (vl > 64'(sew32 ? (LANES * 2*ELEMS) : (LANES * ELEMS))) ? int'(LANES * ELEMS)
                                                         : int'((vl + 64'(e) - 64'd1) / 64'(e));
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
  end

  // Duplicate-fill detector, per *half* granule: a tail copy legitimately writes the upper half of
  // the half granule an odd-length SEW-32 transfer ended on, so "one write per granule" is the wrong
  // invariant. "No byte written twice" is the right one.
  logic [LANES-1:0][ELEMS-1:0][1:0] fill_seen;
  logic                        req_owed;         // accepted, not yet completed
  int unsigned                 fills_this_op;
  int unsigned                 exp_fills_op;     // fills this operation owes (= vl)
  int unsigned                 tail_fills_q;     // ... of which the tail copy contributes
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
      exp_fills_op  <= 0;
      tail_fills_q  <= 0;
    end else begin
      // Reset on every accept, not only on a load: a store that completes must find both
      // numbers at zero, because a store owes no fills and must not be measured against
      // the previous load's vl.
      if (accept) begin
        fill_seen     <= '0;
        fills_this_op <= 0;
        // A tail-undisturbed load owes its fills *plus* one per copied granule, and the two counts
        // come from the same helper the accept path uses, so a copy that disagrees with the
        // transfer shows up as a shortfall here instead of as silent architectural damage.
        tail_fills_q  <= (op_is_ld && !req_i.vtype[6] && (req_i.vl != 64'd0))
                         ? tail_granules(req_i.vl, sxrv_pkg::sxrv_vtype_sew(req_i.vtype) == 32)
                         : 0;
        exp_fills_op  <= op_is_ld
                         ? op_fills(req_i.vl, sxrv_pkg::sxrv_vtype_sew(req_i.vtype) == 32) +
                           ((!req_i.vtype[6] && (req_i.vl != 64'd0))
                            ? tail_granules(req_i.vl,
                                            sxrv_pkg::sxrv_vtype_sew(req_i.vtype) == 32)
                            : 0)
                         : 0;
      end
      // A completion and the accept of the next request may land in the same cycle: the
      // unit is idle for that whole cycle, so it is a legal hand-off and not a
      // double-accept.
      if (accept && req_owed && !done_valid_o)
        $fatal(1, "sxrv_hblsu: accepted a request before the previous one completed");
      if (done_valid_o) begin
        if (!req_owed) $fatal(1, "sxrv_hblsu: completion without an accepted request");
        // A masked load's fill count is only knowable once the mask has been read, so it is
        // computed here, at completion, where mask_q is certainly whole. What it asserts is the
        // invariant that matters: exactly one fill per selected granule, and none for the rest.
        if (fills_this_op != ((masked_q && op_ld_q) ? (masked_fills() + tail_fills_q)
                                                   : exp_fills_op))
          $fatal(1, "sxrv_hblsu: load completed with %0d fills, %0d expected", fills_this_op,
                 (masked_q && op_ld_q) ? (masked_fills() + tail_fills_q) : exp_fills_op);
        fills_this_op <= 0;
      end
      if (accept) req_owed <= 1'b1;
      else if (done_valid_o) req_owed <= 1'b0;
      if (fills_now != 0) fills_this_op <= fills_this_op + fills_now;
      for (int unsigned l = 0; l < LANES; l++) begin
        if (fill_fire[l]) begin
          for (int unsigned h = 0; h < 2; h++) begin
            if (fill_be_o[l][h*4]) begin
              if (fill_seen[l][fill_elem_o[l]][h])
                $fatal(1, "sxrv_hblsu: fill of lane %0d element %0d half %0d repeated", l,
                       fill_elem_o[l], h);
              fill_seen[l][fill_elem_o[l]][h] <= 1'b1;
            end
          end
        end
      end
    end
  end

  // Granules a masked load will actually fill: the ones the mask selects, out of the ones the
  // transfer reaches. An odd-length SEW-32 lane's last granule is only its low element, so it counts
  // when that element is selected - which is also what its write strobe says.
  function automatic int unsigned masked_fills();
    masked_fills = 0;
    for (int unsigned l = 0; l < LANES; l++)
      for (int unsigned g = 0; g < ELEMS; g++)
        if (g < int'(op_n_q[l])) begin
          automatic logic sel;
          if (op_odd[l] && (g == (int'(op_n_q[l]) - 1)))
            sel = mask_q[l][2*g];
          else
            sel = sew32_q ? (mask_q[l][2*g] | mask_q[l][2*g+1]) : mask_q[l][g];
          if (sel) masked_fills = masked_fills + 1;
        end
  endfunction

  // The write-side buffer keeps one beat of slack at all times: a beat is only
  // assembled into a slot that holds no beat the W channel may still read.
  always_ff @(posedge clk_i) begin
    for (int unsigned l = 0; l < LANES; l++)
      if (st_cap_vld[l] && (st_cnt[l] != '0) && (st_wr_ptr[l] == st_rd_ptr[l]))
        $fatal(1, "sxrv_hblsu: store beat assembly overwrote a queued beat on lane %0d", l);
  end

  always_ff @(posedge clk_i) begin
    if (r_fire) begin
      if (!(ld_active_q && ld_ar_done[rx_lane] &&
            (ld_rx_num[rx_lane] < op_beats[rx_lane])))
        $fatal(1, "sxrv_hblsu: R beat accepted without a matching AR");
      if (axi_rlast_i !== (ld_rx_num[rx_lane] == (op_beats[rx_lane] - CNT_W'(1))))
        $fatal(1, "sxrv_hblsu: RLAST does not fall on the last beat of the burst");
      if (axi_rresp_i !== 2'b00) $fatal(1, "sxrv_hblsu: read error response");
    end
    if (w_fire) begin
      if (!(st_active_q && st_aw_done[w_lane] && (st_cnt[w_lane] != '0)))
        $fatal(1, "sxrv_hblsu: W beat accepted without a matching AW");
      if (axi_wlast_o !== (w_beat == BEAT_W'(op_beats[w_lane] - CNT_W'(1))))
        $fatal(1, "sxrv_hblsu: WLAST does not fall on the last beat of the burst");
    end
    if (b_fire) begin
      if (!(st_active_q && st_aw_done[b_lane] && !st_b_done[b_lane]))
        $fatal(1, "sxrv_hblsu: B response without a matching AW");
      if (axi_bresp_i !== 2'b00) $fatal(1, "sxrv_hblsu: write error response");
    end
    if (ar_fire) begin
      if ((axi_arsize_o !== 3'(SIZE_LOG)) || (axi_arburst_o !== 2'b01) ||
          (axi_arlen_o !== 8'(op_beats[ld_ar_gnt] - CNT_W'(1))))
        $fatal(1, "sxrv_hblsu: AR payload is not this lane's burst shape");
      if (64'(axi_araddr_o) != (base_q + 64'(ld_ar_gnt) * 64'(LANE_BYTES)))
        $fatal(1, "sxrv_hblsu: AR address is not base + lane * LANE_BYTES");
      if (op_beats[ld_ar_gnt] == '0)
        $fatal(1, "sxrv_hblsu: AR issued for a lane with no elements");
    end
    if (aw_fire) begin
      if ((axi_awsize_o !== 3'(SIZE_LOG)) || (axi_awburst_o !== 2'b01) ||
          (axi_awlen_o !== 8'(op_beats[w_lane] - CNT_W'(1))))
        $fatal(1, "sxrv_hblsu: AW payload is not this lane's burst shape");
      if (64'(axi_awaddr_o) != (base_q + 64'(w_lane) * 64'(LANE_BYTES)))
        $fatal(1, "sxrv_hblsu: AW address is not base + lane * LANE_BYTES");
      if (op_beats[w_lane] == '0)
        $fatal(1, "sxrv_hblsu: AW issued for a lane with no elements");
    end
    if (ar_fire && (64'(axi_araddr_o) % 64'(BUS_BYTES) != 0))
      $fatal(1, "sxrv_hblsu: unaligned burst address");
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
        if (64'(req_i.rs1) + op_bytes(req_i.vl) > 64'h1_0000_0000)
          $fatal(1, "sxrv_hblsu: request does not fit the 32-bit AXI address space");
        if ((op_is_ld || op_is_st) && (req_i.vl > 64'(LANES * ELEMS)))
          $display("sxrv_hblsu: note: vl=%0d is past the %0d-element register; clamping",
                   req_i.vl, LANES * ELEMS);
        if (op_is_ld && (32'(req_i.pr_dst) >= 32'(VRF_REGS)))
          $display("sxrv_hblsu: note: load destination %0d is outside the %0d-register VRF",
                   req_i.pr_dst, VRF_REGS);
        if (op_is_st && (32'(req_i.pr_acc) >= 32'(VRF_REGS)))
          $display("sxrv_hblsu: note: store source %0d is outside the %0d-register VRF",
                   req_i.pr_acc, VRF_REGS);
      end
    end
  end
  // synopsys translate_on

endmodule

`endif
