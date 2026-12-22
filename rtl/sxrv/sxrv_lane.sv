// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// One SX-RV lane: its own slice of the vector register file, an operand collector, an
// integer ALU and the FP macro-cell.
//
// What changed from Phase 1, and why. The Phase 1 lane read one operand per cycle, because
// the file had a single read port, and it indexed the banks with the word index, which made
// every operand of one element land in the same bank. A three-operand instruction cost
// about five cycles per element. This lane reads all three operands in the same cycle -
// vs1, vs2 and vd's old mapping, which the fused multiply-add and the tail merge both need
// - and the file has four read ports with a register-rotated bank hash (sxrv_vrf).
//
// The collector. Three ports over eight banks is not a guarantee: two registers whose
// indices differ by a multiple of eight want the same bank, and a fixed priority would then
// deny one operand forever. The collector removes that failure mode instead of pretending
// it cannot happen: it requests only the operands it does not yet hold, captures whatever
// arrived, and retries the rest next cycle. A denied operand is therefore alone when it
// retries, so it always wins, and no reachable state livelocks. When the hash works - the
// common case - all three arrive together and the element is computed and written in the
// cycle the data lands, which is one element per cycle. perf_stall_o counts the cycles lost
// to the rare case, so the claim is measured rather than asserted.
//
// Tail merge, and why it became cheap. RVV's vta = 0 requires elements at or past vl to
// keep their previous value. Phase 1 wrote whole 32-element slices into a freshly renamed
// register and therefore had to declare the tail undefined. With vd's old mapping read
// every cycle anyway, the merge is one multiplexer: an element whose index is >= vl writes
// the accumulator instead of the result, and a lane whose whole slice is past vl
// degenerates into a copy - which is exactly what tail-undisturbed means. vta = 1
// (vtype bit 6) skips the copy and leaves the tail undefined, as the architecture allows.
//
// Floating point. The macro-cell is single-entry, so an FP operation holds the collector
// while it is in flight: the operands go to the cell, no new element is requested, and the
// result is written when the cell returns it. FP element throughput is therefore the cell's,
// not the lane's - an honest statement, because how many FMA units a lane gets is a Phase 3
// area decision. The cell samples its operands on the accept edge, so it is fed the operand
// selected this cycle rather than a registered copy; feeding registers shifted every result
// by one element, which is one of the defects reports/14 records.
//
// Draining for a store. The drain has its own read port and the highest bank priority,
// because its interface is "request now, data next cycle" with no retry. It therefore costs
// the datapath bank bandwidth rather than a port - the honest model of "a store costs
// register-file bandwidth", one level lower than Phase 1's port-level model.

`ifndef SXRV_LANE_SV
`define SXRV_LANE_SV

module sxrv_lane #(
    parameter int unsigned LANE_ID    = 0,
    parameter int unsigned REGS       = sxrv_pkg::VRF_REGS,
    parameter int unsigned ELEMS      = sxrv_pkg::ELEMS_PER_LANE,
    // Width of one element on the datapath, and hence the width of every operand, result
    // and parked value below. ELEMS and EBITS are the same slice of storage in two units,
    // so ELEMS*EBITS is sxrv_pkg::VRF_REG_BITS and neither may be moved alone.
    parameter int unsigned EBITS      = sxrv_pkg::ELEN_BITS,
    // The register file's word. A fill carries a whole word, so the lane has to know its width to
    // place two granules in it; EPW is therefore not a free parameter here but exactly two, and
    // the elaboration check at the bottom of the module refuses anything else rather than
    // silently writing one granule of a wider word.
    parameter int unsigned WORD_BITS  = sxrv_pkg::VRF_WORD_BITS,
    // Granules one loader fill carries: a whole bus beat. See sxrv_pkg::VRF_FILL_GRANS.
    parameter int unsigned FILL_GRANS = sxrv_pkg::VRF_FILL_GRANS,
    // FP results in flight. The pipe launches one element per cycle, so this has to cover the
    // macro-cell's latency *plus* the cycle a returned result waits before the write port takes
    // it - an entry occupies its slot for latency + 2 cycles. Eight covers the behavioural cell
    // (3) with room to spare; a longer macro wants a deeper queue, not a slower lane. Four was
    // measured at 1.59 cycles per element, eight at 1.12, for exactly this reason.
    parameter int unsigned FPQ_DEPTH  = 8,
    // SFU implementation option selected at elaboration/core level.
    parameter sxrv_sfu_pkg::sfu_impl_e SFU_MODE = sxrv_sfu_pkg::SFU_IMPL_PWL
) (
    input  logic                         clk_i,
    input  logic                         rst_ni,
    input  logic                         flush_i,
    // The committed map's image, sampled in the kill cycle by the readiness table: after a squash the
    // registers in this set still hold architectural contents, and every other register is undefined.
    input  logic [sxrv_pkg::VRF_PHYS_SIM-1:0] arch_bm_i,
    // ---------------------------------------------------------------- dispatch
    input  logic                         start_i,      // one pulse per operation
    // Whether this operation produces a vector register. A store does not, and its start must not
    // restart the readiness frontier of whatever happens to be in pr_dst_i.
    input  logic                         writes_vreg_i,
    // A memory unit has been dispatched to fill a register: see sxrv_groupscore's fill_start_i.
    input  logic                         fill_start_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] fill_start_pr_i,
    // A memory producer's completion: groupscore frees the destination even if its frontier never
    // reached the top of the register.
    input  logic                         fill_finish_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] fill_finish_pr_i,
    input  logic [31:0]                  instr_i,      // the vector instruction, decoded here
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_src1_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_src2_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_dst_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_acc_i,     // vd's value before this operation
    input  logic [$clog2(2*ELEMS+1)-1:0] elems_i,      // elements this lane computes
    input  logic                         sew32_i,      // vtype says 32-bit elements
    input  logic [2:0]                   frm_i,        // RISC-V rounding mode for FP operations
    input  logic                         vta_i,        // vtype[6]: 1 = tail agnostic
    // ---------------------------------------------------------------- SFU lane sideband
    input  logic                         sfu_start_i,
    input  sxrv_sfu_pkg::sfu_op_e        sfu_op_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] sfu_pr_src2_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] sfu_pr_dst_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] sfu_pr_acc_i,
    input  logic [$clog2(2*ELEMS+1)-1:0] sfu_elems_i,
    input  logic                         sfu_vta_i,
    output logic                         sfu_busy_o,
    output logic                         sfu_done_o,
    output logic [4:0]                   sfu_flags_o,
    output logic [1:0][3:0]              sfu_coeff_tbl_o,
    output logic [1:0][8:0]              sfu_coeff_seg_o,
    input  logic [1:0][63:0]             sfu_coeff_data_i,
    // The requested rounding mode cannot be honoured by the compiled macro-cell. Raised on the
    // start cycle so the VFU turns it into a precise fault instead of a silently rounded result.
    output logic                         fault_o,
    output logic                         busy_o,
    output logic                         done_o,       // one pulse, one operation
    // ---------------------------------------------------------------- loader fill
    input  logic                         fill_en_i,
    input  logic [$clog2(REGS)-1:0]      fill_reg_i,
    input  logic [$clog2(ELEMS)-1:0]     fill_elem_i,
    // A fill carries a whole bus beat, FILL_GRANS granules, and `fill_elem_i` is the first of them:
    // it is window-aligned, which the register file checks. The byte strobes are per byte of the
    // window, so any subset of its granules and half-granules can be written - the completion
    // engine's tail writes one granule, and a masked-off element of a load writes none.
    input  logic [FILL_GRANS*EBITS-1:0]      fill_data_i,
    input  logic [FILL_GRANS*EBITS/8-1:0]    fill_be_i,
    output logic                         fill_ready_o,
    // ---------------------------------------------------------------- store drain
    // Synchronous window read: request the beat's first granule with drain_en_i, all FILL_GRANS
    // granules of it are on drain_data_o one cycle later. A consumer that wants one granule reads the
    // window it lives in and takes it at its own offset, which is what keeps this one port rather
    // than a narrow one for the store and a wide one for the mask and the tail copy.
    input  logic                         drain_en_i,
    input  logic [$clog2(REGS)-1:0]      drain_reg_i,
    input  logic [$clog2(ELEMS)-1:0]     drain_elem_i,
    output logic                         drain_valid_o,
    output logic [FILL_GRANS*EBITS-1:0]  drain_data_o,
    // The whole window is present, not just the granule addressed: a store writes every granule of
    // the beat it drains, so it may not start on a producer that has only reached the first of them.
    output logic                         drain_win_ready_o,
    // Combinational, from the same address: the element the drain is asking for has been written by
    // its producer. The drain read has no other back-pressure - it owns its port - so this is what a
    // store uses to avoid reading a granule that is still being filled.
    output logic                         drain_ready_o,
    // ---------------------------------------------------------------- status
    output logic [4:0]                   flags_o,       // flags of the last finished operation
    output logic [31:0]                  perf_elem_o,   // elements written, tail copies included
    output logic [31:0]                  perf_compute_o,// elements actually computed
    output logic [31:0]                  perf_stall_o   // cycles lost to a denied bank read
);

  localparam int unsigned EW = $clog2(ELEMS);         // granule index in this lane's slice
  // The FPU's operand width. Not EBITS: see the note at fp_a.
  localparam int unsigned FP_BITS = 64;
  // The walk is counted in *elements*, and a granule holds up to two of them at SEW 32, so the
  // counters are one bit wider than the granule index. Keeping the two apart is what stops an
  // element count from being used as a granule address.
  localparam int unsigned CW = $clog2(2*ELEMS + 1);
  localparam int unsigned BE_W = EBITS / 8;
  localparam int unsigned NP = sxrv_pkg::VRF_RD_PORTS;
  localparam int unsigned NRD = NP + 1;             // dedicated SFU read port
  localparam int unsigned SFU_PORT = NP;
  // Elements per word is two by construction: the fill port carries a word and the lane places
  // exactly one pair of granules in it. WSUB_W indexes that pair.
  localparam int unsigned EPW = WORD_BITS / EBITS;
  localparam int unsigned WSUB_W = (EPW > 1) ? $clog2(EPW) : 1;

  localparam int unsigned P_VS1 = sxrv_pkg::RD_PORT_VS1;
  localparam int unsigned P_VS2 = sxrv_pkg::RD_PORT_VS2;
  localparam int unsigned P_ACC = sxrv_pkg::RD_PORT_ACC;
  localparam int unsigned P_DRN = sxrv_pkg::RD_PORT_DRAIN;
  // The collector owns three of the four ports; the drain owns the fourth.
  localparam int unsigned OP_PORTS = 3;

  // -----------------------------------------------------------------------------
  // Operation state
  // -----------------------------------------------------------------------------
  sxrv_pkg::lane_op_e op_q;
  logic [CW-1:0]      walk_q;        // elements to write: computed ones plus the tail
  logic [CW-1:0]      compute_q;     // elements below vl
  logic               epg2_q;        // 1 = two 32-bit elements per granule (SEW 32)

  // -----------------------------------------------------------------------------
  // Collector: the element being gathered
  // -----------------------------------------------------------------------------
  logic               collect_q;     // an element is being collected
  logic [EW-1:0]      elem_q;        // which one
  logic [OP_PORTS-1:0] opv_q;        // operands already captured
  logic [OP_PORTS-1:0][EBITS-1:0] opd_q;  // and their values

  // -----------------------------------------------------------------------------
  // FP results in flight: a FIFO that holds the result, not just its label
  //
  // The macro-cell is pipelined, so one element launches per cycle while results come back
  // LATENCY cycles behind. Each entry carries what the *write* needs - which element, whether it
  // was computed or is a tail copy, the accumulator in case it is a copy, and the result itself -
  // because the element index at result time belongs to a different element than elem_q.
  //
  // The result data is written into the entry when the macro returns it, and the entry leaves the
  // queue when it is *written*, not when it arrives. That distinction matters: an entry can sit at
  // the head for several cycles behind a loader fill, and a version that popped on arrival would
  // drop the value in the cycle the write port was busy.
  // -----------------------------------------------------------------------------
  localparam int unsigned FPQ = FPQ_DEPTH;
  localparam int unsigned FPQ_W = $clog2(FPQ);

  logic [FPQ-1:0]         fp_q_valid;   // entry occupied (launched, not yet written)
  logic [FPQ-1:0]         fp_q_rdy;     // the macro has returned this entry's result
  logic [FPQ-1:0][EW-1:0] fp_q_elem;
  logic [FPQ-1:0]         fp_q_en;
  logic [FPQ-1:0][EBITS-1:0] fp_q_c;
  logic [FPQ-1:0][EBITS-1:0] fp_q_data;
  logic [FPQ-1:0][BE_W-1:0] fp_q_be;    // which half of the granule the result belongs to
  logic [FPQ-1:0]         fp_q_hi;      // 1 = this granule computed both of its SEW-32 elements
  logic [FPQ-1:0][4:0]    fp_q_flags;   // {NV, DZ, OF, UF, NX} of that element's result
  // Three pointers, because results arrive in order but are written when the port allows:
  // wr = next launch slot, ret = next entry waiting for its result, rd = oldest entry not yet
  // written. A single read pointer would confuse "arrived" with "written" and drop a result
  // whenever the port was busy for two cycles.
  logic [FPQ_W-1:0]       fp_q_wr, fp_q_ret, fp_q_rd;
  logic [FPQ_W:0]         fp_q_cnt;
  logic                   fp_q_full;

  localparam logic [FPQ_W:0] FPQ_FULL = (FPQ_W + 1)'(FPQ);

  logic fp_head_ready;    // head entry can be written this cycle
  logic fp_head_write;    // ... and does

  assign fp_head_ready = (fp_q_cnt != '0) && fp_q_rdy[fp_q_rd];

  // -----------------------------------------------------------------------------
  // Write hold: one element waiting for a write port the loader is using
  // -----------------------------------------------------------------------------
  logic               hold_valid_q;
  logic               hold_en_q;     // the parked element is a computed one, not a copy
  logic [EBITS-1:0]   hold_data_q;
  logic [BE_W-1:0]    hold_be_q;     // a partial granule stays partial while it is parked
  logic [BE_W-1:0]    hold_be_d;
  logic [EW-1:0]      hold_elem_q;

  logic [31:0]        perf_q, comp_q, stall_q;

  // FP exception flags of the operation in progress, sticky across its elements, and the copy
  // that survives the operation for the completion packet. RVV accumulates into the scalar
  // `fflags` CSR; this lane exposes the accumulation and the core decides where it goes.
  logic [4:0]         flags_q;

  // Register-file ports
  logic [NRD-1:0]                       rd_en;
  logic [NRD-1:0][$clog2(REGS)-1:0]     rd_reg;
  logic [NRD-1:0][EW-1:0]               rd_elem;
  logic [NRD-1:0]                       rd_gnt, rd_valid;
  // The datapath's view of the read results. A window read uses all four ports and comes back on all
  // four, so a collector that latched whatever arrived would take the store's granule for its own
  // operand - which is exactly what it did the first time the drain went wide.
  logic [NP-1:0]                        rd_valid_vfu;
  // The port returns the whole word and, registered with it, the sub-word the address selected.
  logic [NRD-1:0][WORD_BITS-1:0]        rd_word;
  logic [NRD-1:0][WSUB_W-1:0]           rd_sub;
  logic [NRD-1:0][EBITS-1:0]            rd_data;

  logic          wr0_en, wr1_en;
  logic          wr0_ready, wr1_ready;
  logic [EBITS-1:0] wr0_data;
  logic [EW-1:0] wr0_elem;

  // ---------------------------------------------------------------- SFU lane engine
  localparam bit SFU_USES_FP = (SFU_MODE == sxrv_sfu_pkg::SFU_IMPL_MICRO);
  logic [sxrv_pkg::PR_BITS-1:0] sfu_dst_q, sfu_dst_cur;
  logic                         sfu_rd_en_req, sfu_rd_accept, sfu_rd_valid;
  logic [$clog2(REGS)-1:0]      sfu_rd_reg_req;
  logic [EW-1:0]                sfu_rd_elem_req;
  logic [EBITS-1:0]             sfu_rd_data;
  logic                         sfu_wr_en, sfu_wr_accept, sfu_wr_ready;
  logic [EW-1:0]                sfu_wr_elem;
  logic [EBITS-1:0]             sfu_wr_data;
  logic [BE_W-1:0]              sfu_wr_be;
  logic                         sfu_done_int, sfu_busy_int;
  logic [4:0]                   sfu_flags_int;
  logic                         sfu_src_ready;
  logic [1:0][3:0]              sfu_coeff_tbl;
  logic [1:0][8:0]              sfu_coeff_seg;
  logic                         sfu_fp_valid, sfu_fp_ready, sfu_fp_valid_res;
  logic [1:0]                   sfu_fp_op, sfu_fp_fmt;
  logic [63:0]                  sfu_fp_a, sfu_fp_b, sfu_fp_c;
  logic [63:0]                  sfu_fp_result_i;
  logic [4:0]                   sfu_fp_status_i;

  // -----------------------------------------------------------------------------
  // Flow control
  // -----------------------------------------------------------------------------
  logic               is_fp_op, dat_en, fp_done;
  logic               element_done;
  logic [CW-1:0]      elem_next;

  assign elem_next    = CW'(elem_q) + 1'b1;
  logic               all_here;      // every operand of this element is available
  logic               issue_next;    // start the next element in the cycle this one ends
  logic [OP_PORTS-1:0] opv_now;      // captured now or arriving now
  logic [OP_PORTS-1:0] req;          // operands this cycle's request covers
  logic [OP_PORTS-1:0] req_q;        // ... and the mask issued last cycle

  assign is_fp_op = sxrv_pkg::sxrv_lane_is_fp(op_q);
  // elem_q indexes the *granule*; compute_q and walk_q count *elements*. At SEW 64 the two are
  // the same number and epg = 1, so this collapses to the single-element case. At SEW 32 a granule
  // carries two elements and each is computed, merged or left alone on its own: that is the whole
  // difference between 32 elements and 64 elements in the same storage.
  logic [CW-1:0]    walk_g;      // granules to write
  logic [CW-1:0]    gap_e;       // index of this granule's first element
  logic             dat_lo, dat_hi;

  assign walk_g = epg2_q ? CW'((walk_q + 1'b1) >> 1) : walk_q;
  assign gap_e  = epg2_q ? CW'(elem_q) * 2 : CW'(elem_q);
  assign dat_lo = (gap_e < compute_q);
  assign dat_hi = epg2_q && ((gap_e + 1'b1) < compute_q);
  assign dat_en = dat_lo;
  assign fp_q_full = (fp_q_cnt == FPQ_FULL);
  // Arrival: the macro returns results in launch order, so the pulse belongs to the entry at the
  // arrival pointer, which is the oldest one still waiting for data. The write happens later.
  logic        fp_valid, fp_ready, fp_valid_o;
  assign fp_done   = fp_valid_o;
  logic [EW-1:0] req_elem;
  logic [BE_W-1:0]  wr0_be;

  // Ask only for what is neither held nor arriving. That is what makes the collector
  // deadlock-free: a denied operand retries alone and therefore wins its bank.
  // `issue_next` keeps the element rate at one per cycle: the request for element E+1 goes
  // out in the very cycle element E completes, so its data arrives as E retires instead of a
  // cycle later. Without it every element costs two cycles with the banks perfectly free -
  // the measured difference between 33 and 64 cycles for a 32-element add.
  assign issue_next = element_done && ((CW'(elem_next)) < walk_g);

  // The accumulator is asked for only when the element being requested will *use* it.
  //
  // It is read for two reasons and no others: an accumulating operation (`vfmacc`, where vd is an
  // addend), and a merge - an element at or past `vl` under `vta = 0` writes the old vd back, and at
  // SEW 32 a granule whose high half is past `vl` assembles that half from the old vd. An operation
  // with `vl == VLMAX` and `vta = 0` has an empty tail, so its accumulator is read for nothing.
  //
  // Reading it for nothing is not free: the port costs a bank access, and with three operands and
  // eight banks the third one is what makes a collision likely. Measured in the `stream` kernel
  // (reports/15 section 15.68), whole `vfadd` operations ran at 2.06 cycles per element instead of
  // 1.09 because one of their operands shared a bank with another - and the accumulator, whose
  // register is the *previous* mapping of the destination, is the one that collides.
  //
  // The condition is evaluated for `req_elem` - the element the request is for - and not for
  // `elem_q`, because `issue_next` asks for the next element in the cycle the current one retires.
  // `compute_q` is fixed for the operation, so the predicate is stable for a given element between
  // the cycle its request goes out and the cycle its data lands.
  // A function rather than an expression, because it is evaluated for two different elements in the
  // same cycle and the two must agree on the rule.
  function automatic logic acc_needed(input logic [CW-1:0] gran);
    logic [CW-1:0] gap;
    gap = epg2_q ? CW'(gran) * 2 : CW'(gran);
    // The low half needs it when the low element is a merge; so does the high half, at SEW 32.
    return (op_q == sxrv_pkg::LOP_FFMA) || (gap >= compute_q) ||
           (epg2_q && ((gap + 1'b1) >= compute_q));
  endfunction

  // Two predicates, and the split is what keeps the collector acyclic. `need_acc_req` decides
  // whether the request going out this cycle asks for the accumulator, and it names the element that
  // request is for. `need_acc_cur` answers the *readiness* question for the element being collected
  // now, and it names `elem_q` only - if readiness depended on `issue_next` it would close a loop
  // through `all_here`, `element_done` and back.
  logic             need_acc_req, need_acc_cur;
  assign need_acc_req = issue_next ? acc_needed(CW'(elem_next)) : acc_needed(CW'(elem_q));
  assign need_acc_cur = acc_needed(CW'(elem_q));

  // Requests cover either the operands still missing for this element, or all three for the
  // next one - less the accumulator, when this element has no use for it.
  logic [OP_PORTS-1:0] req_raw;
  assign req_raw   = issue_next ? {OP_PORTS{1'b1}}
                                : ({OP_PORTS{collect_q}} & ~opv_q & ~rd_valid_vfu[OP_PORTS-1:0]);
  // A port the operation does not need is not requested, and does not hold up the collector either.
  always_comb begin
    req           = req_raw;
    req[P_ACC]    = req_raw[P_ACC] && need_acc_req;
  end
  // The data arriving this cycle answers *last* cycle's request, so both the capture and
  // the operand select are qualified by req_q. Qualifying them by this cycle's req instead
  // drops the operands that arrived while the missing one retried, and the collector then
  // waits for data it has already received.
  // An operand the operation does not need is present by definition, or the collector would wait
  // forever for a port it deliberately never enabled.
  always_comb begin
    opv_now        = opv_q | (rd_valid_vfu[OP_PORTS-1:0] & req_q);
    opv_now[P_ACC] = opv_now[P_ACC] | ~need_acc_cur;
  end
  assign all_here = collect_q && (&opv_now);

  // -----------------------------------------------------------------------------
  // Register file
  // -----------------------------------------------------------------------------
  // -----------------------------------------------------------------------------
  // Element readiness
  //
  // The collector's requests and the drain's are gated by whether the element they address has
  // been written by its producer. A denied read is not an error: the request mask `req` is
  // unchanged, no data arrives, the operand stays missing, and the collector asks again next cycle -
  // the same retry path a denied bank read takes. That is what makes chaining work without adding a
  // stall state to the element walk.
  //
  // The query element is req_elem for the three operand ports because that is the granule rd_elem
  // addresses, and the drain's own address for the fourth.
  // -----------------------------------------------------------------------------
  logic [5:0]  src_ready;
  logic [5:0][sxrv_pkg::PR_BITS-1:0] gs_q_pr;
  logic [5:0][EW-1:0]                gs_q_elem;
  always_comb begin
    gs_q_pr[0] = pr_src1_i;
    gs_q_pr[1] = pr_src2_i;
    gs_q_pr[2] = pr_acc_i;
    gs_q_pr[3] = sxrv_pkg::PR_BITS'(drain_reg_i);
    gs_q_pr[4] = sxrv_pkg::PR_BITS'(drain_reg_i);
    gs_q_pr[5] = sxrv_pkg::PR_BITS'(sfu_rd_reg_req);
    gs_q_elem[0] = req_elem;
    gs_q_elem[1] = req_elem;
    gs_q_elem[2] = req_elem;
    gs_q_elem[3] = drain_elem_i;
    gs_q_elem[4] = EW'(int'(drain_elem_i) | (FILL_GRANS - 1));
    gs_q_elem[5] = sfu_rd_elem_req;
  end
  assign sfu_src_ready = src_ready[5];
  assign sfu_dst_cur   = sfu_start_i ? sfu_pr_dst_i : sfu_dst_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)          sfu_dst_q <= '0;
    else if (sfu_start_i) sfu_dst_q <= sfu_pr_dst_i;
  end
  // The per-register "written to at least its first element" vector. Nothing consumes it yet - the
  // queue gates chaining on `dispatched`, and the lanes gate it per element - so it is folded into
  // the lane's unused-signal sink rather than left as an open port (which is what PINCONNECTEMPTY
  // complains about, and rightly: an unconnected output is a signal nobody is listening to).
  logic [sxrv_pkg::VRF_PHYS_SIM-1:0] grp_started;
  logic        unused_grp;
  assign unused_grp = ^grp_started;

  // Which granules of the fill window are really written, from the byte strobes. At SEW 64 the
  // granule is the element, so this is the element predicate; at SEW 32 it is the OR of a granule's
  // two element halves, which is the same question one level up.
  logic [FILL_GRANS-1:0] fill_gran_vld;
  always_comb begin
    for (int unsigned g = 0; g < FILL_GRANS; g++)
      fill_gran_vld[g] = fill_en_i && fill_ready_o &&
                         (|fill_be_i[g*(EBITS/8) +: (EBITS/8)]);
  end

  sxrv_groupscore #(
      .PHYS    (sxrv_pkg::VRF_PHYS_SIM),
      .ARCH    (sxrv_pkg::ARCH_VREGS),
      .ELEMS   (ELEMS),
      .PR_BITS (sxrv_pkg::PR_BITS),
      .FILL_GRANS (FILL_GRANS),
      .NQ      (6),
      // The live set is sized from the queue, so a design point cannot pick a VIQ depth its
      // readiness table cannot track.
      .NSLOT   (sxrv_pkg::GRP_LIVE_SLOTS),
      .PRODUCERS_MAX (sxrv_pkg::VIQ_DEPTH)
  ) i_grp (
      .clk_i         (clk_i),
      .rst_ni        (rst_ni),
      .flush_i       (flush_i),
      .flush_map_i   (arch_bm_i),
      .start_i       (start_i),
      .fill_start_i  (fill_start_i),
      .fill_start_pr_i(fill_start_pr_i),
      .fill_finish_i (fill_finish_i),
      .fill_finish_pr_i(fill_finish_pr_i),
      .finish_i      (done_o),
      .writes_vreg_i (writes_vreg_i),
      .pr_dst_i      (pr_dst_i),
      .start_b_i     (sfu_start_i),
      .writes_vreg_b_i(1'b1),
      .pr_dst_b_i    (sfu_dst_cur),
      .finish_b_i    (sfu_done_int),
      .wr_b_valid_i  (sfu_wr_accept),
      .wr_b_pr_i     (sfu_dst_cur),
      .wr_b_elem_i   (sfu_wr_elem),
      .wr0_valid_i   (wr0_en),
      .wr0_pr_i      (pr_dst_i),
      .wr0_elem_i    ($clog2(ELEMS)'(wr0_elem)),
      // A fill writes a word; each of its two granules is its own frontier question, because
      // its byte strobes decide whether that granule was written at all.
      // One valid bit per granule of the window: a granule is present when any byte of it is
      // strobed, and the frontier advances only over the granules the fill really wrote.
      .wr1_valid_i   (fill_gran_vld),
      .wr1_pr_i      (sxrv_pkg::PR_BITS'(fill_reg_i)),
      .wr1_elem_i    (fill_elem_i),
      .q_pr_i        (gs_q_pr),
      // Two drain queries, for the two things a drain can mean: the granule addressed (the tail copy
      // and the mask fetch read one of them) and the whole window (a store writes all of them). The
      // frontier is ordered, so the window's *last* granule answers the second.
      .q_elem_i      (gs_q_elem),
      .q_ready_o     (src_ready),
      .started_o     (grp_started)
  );

  // The window is ready when its *last* granule is: the frontier counts what is present in order, so
  // "past the last granule" is the same statement as "every granule of the window" and one query
  // answers it.
  assign drain_ready_o     = src_ready[3];
  assign drain_win_ready_o = src_ready[4];
  // No bypasses: a port the instruction does not read never asks, because `req` is masked by the
  // decoded operand set, and a port it does read must be answered by the frontier. The alternative -
  // "the destination is never a source, so let it through" - is wrong in exactly the case that
  // matters: pr_acc is the *old* mapping of vd, which is somebody else's destination.
  logic [OP_PORTS-1:0] src_ok;
  assign src_ok = src_ready[OP_PORTS-1:0];

  assign req_elem = issue_next ? EW'(elem_next) : elem_q;

  // The window a drain request lives in, which is what the port answers.
  logic [EW-1:0] drain_base;
  assign drain_base = EW'(int'(drain_elem_i) & ~(FILL_GRANS - 1));

  // A window read is the four words of the beat, one per read port. Consecutive words are consecutive
  // banks under the register file's hash, so all four are granted in the same cycle and the array
  // stays one read per bank per cycle - which is why this needs no fifth port and no wider bank.
  //
  // While the drain is reading, the datapath's ports are not asked for. That is the same trade the
  // narrow drain made explicit - "the drain has no way to retry a single read, so it wins" - now paid
  // in one burst: a compute sharing the lane with a store loses those cycles' operands and collects
  // them on the next, because every operand a collector is missing is retried rather than dropped.
  always_comb begin
    rd_en   = '0;
    rd_reg  = '0;
    rd_elem = '0;
    if (drain_en_i) begin
      for (int unsigned p = 0; p < OP_PORTS + 1; p++) begin
        rd_en[p]   = drain_ready_o;
        rd_reg[p]  = $clog2(REGS)'(drain_reg_i);
        rd_elem[p] = EW'(drain_base + p * (WORD_BITS / EBITS));
      end
    end else begin
      rd_en[P_VS1]   = req[0] && src_ok[0];
      rd_reg[P_VS1]  = $clog2(REGS)'(pr_src1_i);
      rd_elem[P_VS1] = req_elem;
      rd_en[P_VS2]   = req[1] && src_ok[1];
      rd_reg[P_VS2]  = $clog2(REGS)'(pr_src2_i);
      rd_elem[P_VS2] = req_elem;
      rd_en[P_ACC]   = req[2] && src_ok[2];
      rd_reg[P_ACC]  = $clog2(REGS)'(pr_acc_i);
      rd_elem[P_ACC] = req_elem;
      rd_en[P_DRN]   = 1'b0;
      rd_reg[P_DRN]  = $clog2(REGS)'(drain_reg_i);
      rd_elem[P_DRN] = EW'(drain_base + (OP_PORTS) * (WORD_BITS / EBITS));
    end
    // Dedicated SFU read port: always presented (independent of drain/VFU).  The
    // groupscore query port 5 gates it by source readiness; the bank arbiter gives
    // drain first, then SFU, then the VFU ports, so a conflict simply retries.
    rd_en[SFU_PORT]   = sfu_rd_en_req && sfu_src_ready && !flush_i;
    rd_reg[SFU_PORT]  = sfu_rd_reg_req;
    rd_elem[SFU_PORT] = sfu_rd_elem_req;
  end

  sxrv_vrf #(
      .BANKS     (sxrv_pkg::VRF_BANKS),
      .REGS      (REGS),
      .ELEMS     (ELEMS),
      .ELEM_BITS (EBITS),
      .RD_PORTS  (NRD),
      .FILL_GRANS(FILL_GRANS),
      .SFU_PORT  (SFU_PORT)
  ) i_vrf (
      .clk_i       (clk_i),
      .rst_ni      (rst_ni),
      .rd_en_i     (rd_en),
      .rd_reg_i    (rd_reg),
      .rd_elem_i   (rd_elem),
      .rd_gnt_o    (rd_gnt),
      .rd_valid_o  (rd_valid),
      .rd_data_o   (rd_word),
      .rd_sub_o    (rd_sub),
      .wr0_en_i    (wr0_en),
      .wr0_reg_i   (pr_dst_i[$clog2(REGS)-1:0]),
      .wr0_elem_i  (wr0_elem),
      .wr0_data_i  (wr0_data),
      .wr0_be_i    (wr0_be),
      .wr0_ready_o (wr0_ready),
      .wr2_en_i    (sfu_wr_en && !flush_i),
      .wr2_reg_i   (sfu_dst_cur[$clog2(REGS)-1:0]),
      .wr2_elem_i  (sfu_wr_elem),
      .wr2_data_i  (sfu_wr_data),
      .wr2_be_i    (sfu_wr_be),
      .wr2_ready_o (sfu_wr_ready),
      .wr1_en_i    (fill_en_i),
      .wr1_reg_i   (fill_reg_i),
      .wr1_elem_i  (fill_elem_i),
      .wr1_data_i  (fill_data_i),
      // A loader fill at SEW 32 writes one element into half a granule, so the strobe comes from
      // the unit that knows how many elements the operation has - and a window is a beat, so the
      // strobes are per byte of a beat and not of a word.
      .wr1_be_i    (fill_be_i),
      .wr1_ready_o (fill_ready_o)
  );

  // The sub-word select, moved out of the register file and into the port. `rd_sub` is registered
  // beside the word it belongs to, so it names the granule of the data arriving this cycle even
  // when the collector has already advanced its element index - recomputing `elem % EPW` from the
  // address registers would select the neighbour element in exactly that cycle.
  always_comb
    for (int unsigned p = 0; p < NRD; p++)
      rd_data[p] = rd_word[p][rd_sub[p] * EBITS +: EBITS];

  // The window, word by word, in granule order: port p returned the word holding granules 2p and
  // 2p+1, low granule first.
  always_comb begin
    drain_data_o = '0;
    for (int unsigned p = 0; p < NP; p++)
      for (int unsigned g = 0; g < (WORD_BITS / EBITS); g++)
        drain_data_o[(p * (WORD_BITS / EBITS) + g) * EBITS +: EBITS] =
          rd_word[p][g * EBITS +: EBITS];
  end
  // Valid means "the window that was asked for came back": the request is registered beside the four
  // grants, because a lane that was not draining has its read ports answering the datapath and would
  // otherwise report a valid window it never asked for.
  logic drain_q;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) drain_q <= 1'b0;
    else         drain_q <= drain_en_i && drain_ready_o;
  end
  assign drain_valid_o = drain_q && (&rd_valid[NP-1:0]);
  assign rd_valid_vfu  = rd_valid[NP-1:0] & {NP{!drain_q}};

  // -----------------------------------------------------------------------------
  // Operand select: what arrived this cycle, else what was captured earlier. The two can
  // mix freely, which is what lets a partially served element finish without a full retry.
  // -----------------------------------------------------------------------------
  logic [EBITS-1:0] op_vs1, op_vs2, op_acc;
  assign op_vs1 = (rd_valid_vfu[P_VS1] && req_q[0]) ? rd_data[P_VS1] : opd_q[0];
  assign op_vs2 = (rd_valid_vfu[P_VS2] && req_q[1]) ? rd_data[P_VS2] : opd_q[1];
  assign op_acc = (rd_valid_vfu[P_ACC] && req_q[2]) ? rd_data[P_ACC] : opd_q[2];

  // -----------------------------------------------------------------------------
  // FP macro-cell
  // -----------------------------------------------------------------------------
  logic [1:0]  fp_op, vfu_fp_op;
  // The macro-cell's operands are 64 bits whatever this lane's element width is: a binary64
  // element, or two packed binary32 ones. `fp_fmt` tells it which, and at SEW 32 the answer is
  // always "packed" - the granule holds two elements and the cell computes both in the cycle the
  // lane reads one granule. One packed operation therefore retires two elements.
  logic [FP_BITS-1:0] fp_a, fp_b, fp_c, fp_result;
  logic [FP_BITS-1:0] vfu_fp_a, vfu_fp_b, vfu_fp_c;
  logic [1:0]  fp_fmt, vfu_fp_fmt;
  logic [4:0]  fp_status;
  logic        fp_macro_valid, fp_macro_ready, fp_macro_valid_o;
  logic [63:0] fp_macro_result;
  logic [4:0]  fp_macro_status;
  logic        sfu_fp_sel;
  logic        vfu_fp_ready;

  localparam logic [BE_W-1:0] BE_FULL = '1;

  assign vfu_fp_op = (op_q == sxrv_pkg::LOP_FSUB) ? 2'b01 :
                     (op_q == sxrv_pkg::LOP_FMUL) ? 2'b10 :
                     (op_q == sxrv_pkg::LOP_FFMA) ? 2'b11 : 2'b00;
  // Fed from the operand select, not from a capture register: the cell samples on the edge
  // that accepts the launch, so a registered copy would shift every result by one element.
  //
  // At SEW 32 a tail granule can have an inactive high half (or be entirely past vl when vta=1
  // walks the tail). The packed cell computes both halves and its status word covers both, so
  // feeding arbitrary VRF bits in an inactive half would leak NV/OF/UF/NX from a discarded
  // element into the operation's sticky flags. Zero every inactive half: 0*0+0 (and 0+0) is
  // exact and quiet, while any active half keeps its real operands. SEW 64 has one element and
  // only needs the whole-granule idle case masked.
  always_comb begin
    logic [63:0] va, vb, vc;
    va = 64'd0;
    vb = 64'd0;
    vc = 64'd0;
    if (dat_en) begin
      if (epg2_q) begin
        va[31:0] = op_vs2[31:0];
        vb[31:0] = op_vs1[31:0];
        vc[31:0] = op_acc[31:0];
        if (dat_hi) begin
          va[63:32] = op_vs2[63:32];
          vb[63:32] = op_vs1[63:32];
          vc[63:32] = op_acc[63:32];
        end
      end else begin
        va = op_vs2;
        vb = op_vs1;
        vc = op_acc;
      end
    end
    vfu_fp_a = va;     // a * b + c  ==  vs2 * vs1 + vd
    vfu_fp_b = vb;
    vfu_fp_c = vc;
  end
  // 0 = binary64, 2 = two packed binary32. The granule is one element wide at SEW 64 and two at
  // SEW 32, and the cell is asked for everything the granule can hold either way.
  assign vfu_fp_fmt = epg2_q ? 2'd2 : 2'd0;

  // Path A shares the lane FP macro with the SFU engine and is serialised at the
  // backend (one of VFU/SFU in flight), so the macro is owned by the SFU while
  // the lane's SFU engine is busy. Path B never touches the macro.
  assign sfu_fp_sel   = SFU_USES_FP && sfu_busy_int;
  assign vfu_fp_ready = sfu_fp_sel ? 1'b0 : fp_macro_ready;
  assign fp_ready     = vfu_fp_ready;
  assign sfu_fp_ready = sfu_fp_sel ? fp_macro_ready : 1'b0;

  always_comb begin
    if (sfu_fp_sel) begin
      fp_macro_valid = sfu_fp_valid;
      fp_op          = sfu_fp_op;
      fp_fmt         = sfu_fp_fmt;
      fp_a           = sfu_fp_a;
      fp_b           = sfu_fp_b;
      fp_c           = sfu_fp_c;
    end else begin
      fp_macro_valid = fp_valid;
      fp_op          = vfu_fp_op;
      fp_fmt         = vfu_fp_fmt;
      fp_a           = vfu_fp_a;
      fp_b           = vfu_fp_b;
      fp_c           = vfu_fp_c;
    end
  end

  sxrv_fp_macro u_fp (
      .clk_i    (clk_i),
      .rst_ni   (rst_ni),
      .flush_i  (flush_i),
      .valid_i  (fp_macro_valid),
      .ready_o  (fp_macro_ready),
      .op_i     (fp_op),
      .fmt_i    (fp_fmt),   // 0 binary64, 2 two packed binary32
      .rm_i     (frm_i),
      .a_i      (fp_a),
      .b_i      (fp_b),
      .c_i      (fp_c),
      .valid_o  (fp_macro_valid_o),
      .ready_i  (1'b1),
      .result_o (fp_macro_result),
      .status_o (fp_macro_status)
  );

  assign fp_result    = fp_macro_result[63:0];
  assign fp_status    = fp_macro_status;
  assign fp_valid_o   = sfu_fp_sel ? 1'b0 : fp_macro_valid_o;
  assign sfu_fp_valid_res = sfu_fp_sel ? fp_macro_valid_o : 1'b0;
  assign sfu_fp_result_i  = fp_macro_result;
  assign sfu_fp_status_i  = fp_macro_status;

  // Launch: one element per cycle as long as the macro accepts and there is a queue slot for the
  // result. This is the change that makes II = 1 possible; the old form waited for the previous
  // result to come back, which cost one cycle per element no matter how good the macro was.
  assign fp_valid = all_here && is_fp_op && vfu_fp_ready && !fp_q_full;

  // ---------------------------------------------------------------- SFU lane engine
  sxrv_sfu_lane #(
      .REGS      (REGS),
      .ELEMS     (ELEMS),
      .ELEM_BITS (EBITS),
      .SFU_MODE  (SFU_MODE)
  ) u_sfu (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .flush_i      (flush_i),
      .start_i      (sfu_start_i),
      .op_i         (sfu_op_i),
      .pr_src2_i    (sfu_pr_src2_i),
      .pr_dst_i     (sfu_pr_dst_i),
      .pr_acc_i     (sfu_pr_acc_i),
      .elems_i      (sfu_elems_i),
      .vta_i        (sfu_vta_i),
      .rd_en_o      (sfu_rd_en_req),
      .rd_reg_o     (sfu_rd_reg_req),
      .rd_elem_o    (sfu_rd_elem_req),
      .rd_accept_i  (sfu_rd_accept),
      .rd_valid_i   (sfu_rd_valid),
      .rd_data_i    (sfu_rd_data),
      .wr_en_o      (sfu_wr_en),
      .wr_elem_o    (sfu_wr_elem),
      .wr_data_o    (sfu_wr_data),
      .wr_be_o      (sfu_wr_be),
      .wr_accept_i  (sfu_wr_accept),
      .coeff_tbl_o  (sfu_coeff_tbl),
      .coeff_seg_o  (sfu_coeff_seg),
      .coeff_data_i (sfu_coeff_data_i),
      .fp_valid_o   (sfu_fp_valid),
      .fp_op_o      (sfu_fp_op),
      .fp_fmt_o     (sfu_fp_fmt),
      .fp_a_o       (sfu_fp_a),
      .fp_b_o       (sfu_fp_b),
      .fp_c_o       (sfu_fp_c),
      .fp_ready_i   (sfu_fp_ready),
      .fp_valid_i   (sfu_fp_valid_res),
      .fp_result_i  (sfu_fp_result_i),
      .fp_status_i  (sfu_fp_status_i),
      .busy_o       (sfu_busy_int),
      .done_o       (sfu_done_int),
      .flags_o      (sfu_flags_int)
  );

  assign sfu_busy_o      = sfu_busy_int;
  assign sfu_done_o      = sfu_done_int;
  assign sfu_flags_o     = sfu_flags_int;
  assign sfu_coeff_tbl_o = sfu_coeff_tbl;
  assign sfu_coeff_seg_o = sfu_coeff_seg;

  assign sfu_rd_accept = rd_gnt[SFU_PORT];
  assign sfu_rd_valid  = rd_valid[SFU_PORT];
  assign sfu_rd_data   = rd_data[SFU_PORT];
  assign sfu_wr_accept = sfu_wr_ready && sfu_wr_en && !flush_i;

  // Rounding mode support. `is_fp_op` reads the registered op and is therefore stale on the
  // start cycle, so this decodes the instruction the lane is being started with instead.
  // Deliberately not qualified by start_i: the VFU has to know this *before* deciding to start
  // the lanes, and a start-qualified signal would close a combinational loop through it.
  // One reason left for a lane to refuse an operation: a rounding mode the compiled macro cannot
  // honour. SEW 32 used to fault here as well, because the cell only did binary64; it now takes a
  // packed binary32 format, so a SEW-32 FP operation is a legal two-element operation and the
  // operation faults precisely only when the ISA asks for something the cell really cannot do.
  assign fault_o = sxrv_pkg::sxrv_lane_is_fp(sxrv_pkg::sxrv_lane_decode(instr_i)) &&
                   (!sxrv_pkg::FP_MACRO_ROUNDING && (frm_i != sxrv_pkg::FRM_RNE));

  // -----------------------------------------------------------------------------
  // Element ALU (integer)
  // -----------------------------------------------------------------------------
  function automatic logic [EBITS-1:0] int_alu(input sxrv_pkg::lane_op_e op,
                                               input logic [EBITS-1:0] a,
                                               input logic [EBITS-1:0] b);
    unique case (op)
      sxrv_pkg::LOP_ADD: int_alu = a + b;
      sxrv_pkg::LOP_SUB: int_alu = a - b;
      sxrv_pkg::LOP_AND: int_alu = a & b;
      sxrv_pkg::LOP_OR:  int_alu = a | b;
      sxrv_pkg::LOP_XOR: int_alu = a ^ b;
      sxrv_pkg::LOP_MUL: int_alu = a * b;
      default:           int_alu = a;
    endcase
  endfunction

  // -----------------------------------------------------------------------------
  // The accumulator is never the destination
  //
  // A read-modify-write operation reads the *old* mapping of vd and writes a fresh physical register;
  // the renamer looks the sources up before it allocates the destination, so the two are different
  // registers by construction. The readiness table depends on that: it clears the destination at the
  // dispatch, so an accumulator that *was* the destination would be waiting for a write the operation
  // cannot make until it has read it - a deadlock, not a slow path. Asserted rather than assumed,
  // because the property is invisible in the instruction encoding and a bench that has no renamer
  // will state it wrongly the first time it is written.
  // -----------------------------------------------------------------------------
  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni && start_i && writes_vreg_i)
      assert (pr_acc_i != pr_dst_i)
        else $error("sxrv_lane: accumulator and destination are the same physical register %0d",
                    pr_dst_i);
  end
  // synopsys translate_on

  // -----------------------------------------------------------------------------
  // Write arbitration: the hold register first, then a returning FP result, then the
  // element the collector just completed. The control keeps the three mutually exclusive.
  // -----------------------------------------------------------------------------
  logic [EBITS-1:0] el_val;
  logic [BE_W-1:0]  el_be;
  logic        wr_req;

  // An element below vl is computed; an element at or past vl keeps the accumulator, which is the
  // tail merge. A lane with no computed elements is therefore a pure copy.
  //
  // At SEW 32 the two halves are independent: the low element can be computed while the high one is
  // past vl, so the granule is assembled from the computed low half and the accumulator's high half.
  // The strobe stays *full*, and that is the correction a bench without a renamer could not see: the
  // earlier version strobed the low half only and left the high half to whatever the destination
  // already held, which was the old value for exactly as long as the destination and the accumulator
  // were the same register. A renamed destination is a fresh register - zero, or another operation's
  // leftovers - so the partial strobe turned every SEW-32 tail into a hole. Writing the assembled
  // granule is what the ISA asks for either way: the tail element below vl is the accumulator's, and
  // the one above vl may keep its old value, which is what the copy supplies.
  logic [31:0] lo, hi;

  always_comb begin
    lo = op_acc[31:0];
    hi = op_acc[63:32];
    el_val = op_acc;
    el_be  = {BE_W{1'b1}};
    if (epg2_q) begin
      lo = dat_lo ? int_alu(op_q, {32'b0, op_vs2[31:0]}, {32'b0, op_vs1[31:0]})[31:0] : op_acc[31:0];
      hi = dat_hi ? int_alu(op_q, {32'b0, op_vs2[63:32]}, {32'b0, op_vs1[63:32]})[31:0]
                  : op_acc[63:32];
      el_val = {hi, lo};
    end else begin
      el_val = dat_en ? int_alu(op_q, op_vs2, op_vs1) : op_acc;
      el_be  = {BE_W{1'b1}};
    end
  end

  always_comb begin
    wr_req  = 1'b1;
    wr0_elem= elem_q;
    wr0_data= el_val;
    wr0_be  = el_be;
    if (hold_valid_q) begin
      wr0_elem = hold_elem_q;
      wr0_data = hold_data_q;
      wr0_be   = hold_be_q;
    end else if (fp_head_ready) begin
      wr0_elem = fp_q_elem[fp_q_rd];
      if (!fp_q_en[fp_q_rd]) begin
        wr0_data = fp_q_c[fp_q_rd];
      end else if (epg2_q && !fp_q_hi[fp_q_rd]) begin
        // The packed cell computed only the active low element for this granule; preserve the
        // old destination high element in vta=0 tail merge (and in the high half for vta=1,
        // where the tail is undefined).  The write is a full granule because the renamed
        // destination is a fresh physical register and has no old high half of its own.
        wr0_data = {fp_q_c[fp_q_rd][63:32], fp_q_data[fp_q_rd][31:0]};
      end else begin
        wr0_data = fp_q_data[fp_q_rd];
      end
      wr0_be   = fp_q_be[fp_q_rd];
    end else if (all_here && !is_fp_op) begin
      wr0_elem = elem_q;
      wr0_data = el_val;
      wr0_be   = el_be;
    end else begin
      wr_req  = 1'b0;
      wr0_elem= '0;
      wr0_data= '0;
      wr0_be  = '0;
    end
  end

  // The kill closes the compute write port in the cycle it arrives, not only from the next one: the
  // element presented here was computed from state the flush is discarding, and the register bank
  // would take it on this edge. The loader's fill port is gated where it is muxed (sxrv_core and
  // sxrv_hblsu); this is the same rule for the port that has no mux in front of it.
  assign wr0_en = wr_req && wr0_ready && !flush_i;

`ifdef SXRV_TRACE
  // Per-cycle control view for lane 0. The useful signal is the pair (req, all_here): an
  // operation that launches with fewer operands than it needs shows up as a launch while
  // req is narrower than the instruction format.
  always_ff @(posedge clk_i) begin
    if ((LANE_ID == 0) && (busy_o || start_i))
      $display("TRACE %0t L0 elem=%0d req=%b reqq=%b rdy=%b all=%0b ld=%0b d=%0b wen=%0b a=%h b=%h c=%h res=%h qcnt=%0d welem=%0d wdat=%h", $time, elem_q, req, req_q, rd_valid[OP_PORTS-1:0], all_here, fp_valid, fp_done, wr0_en, fp_a, fp_b, fp_c, fp_result, fp_q_cnt, wr0_elem, wr0_data);
  end
`endif

  // The element is consumed in the cycle it completes: by its write for an integer op, by
  // the launch for an FP op. Nothing else may consume a completed element.
  assign element_done = all_here && ((!is_fp_op && wr0_en) || (is_fp_op && fp_valid));

`ifndef SXRV_SYNTH
  // ---------------------------------------------------------------------------------------------
  // Simulation-only: what happens between `start_i` and the first element
  //
  // Section 15.97 localised the seven cycles an operation costs above its datapath to the *head* -
  // the walk starts, and element 0 waits. This splits the head into the three states the lane can be
  // in: no register-file request asserted yet (`no_req`), a request outstanding with operands still
  // missing (`wait_rd`), and operands present but the element not launched (`ready`). Those three
  // have different fixes - request generation, register-file latency, and the launch condition - and
  // only the first two are expected to be non-zero.
  // ---------------------------------------------------------------------------------------------
  int unsigned sim_h_ops;      // operations whose head was measured
  int unsigned sim_h_tot;      // total head cycles
  int unsigned sim_h_noreq;    // of which: nothing requested
  int unsigned sim_h_wait;     // of which: requested, operands not here
  int unsigned sim_h_ready;    // of which: operands here, element not launched
  int unsigned sim_h_max;      // longest head
  int unsigned sim_h_cur, sim_h_cur_noreq, sim_h_cur_wait, sim_h_cur_ready;
  logic        sim_h_active;

  // Whole-operation accounting, not only the head: every busy cycle classified by the same predicate
  // the launch uses. `go` is an element launched, `blocked` is operands present and the launch gate
  // closed, `wait_rd` is an operand still missing.
  int unsigned sim_i_go, sim_i_wait, sim_i_blocked, sim_i_noreq;
  // Of the `noreq` cycles: how many had a port offering data that this lane had not asked for. That is
  // the one bit section 15.99 said would decide between the two candidate mechanisms.
  int unsigned sim_i_stray;
  int unsigned sim_i_nr_nocoll, sim_i_nr_part, sim_i_nr_acc, sim_i_nr_opv;
  // Of the `nocoll` cycles - busy, nothing left to collect - which of the three conditions that hold
  // `done_o` closed is the one that is open.
  int unsigned sim_i_nc_fpq, sim_i_nc_hold, sim_i_nc_other;
  // Of the `fp_queue` cycles: is the head ready and the write port refusing (`deny` - a bandwidth
  // cost), or is the oldest result simply not back yet (`late` - a latency cost)?
  int unsigned sim_i_nc_deny, sim_i_nc_late;
  int unsigned sim_i_tail_max;   // deepest queue seen when an operation's last element completed
  int unsigned sim_i_tail_sum;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      sim_h_ops      <= 0;
      sim_h_tot      <= 0;
      sim_h_noreq    <= 0;
      sim_h_wait     <= 0;
      sim_h_ready    <= 0;
      sim_h_max      <= 0;
      sim_h_cur      <= 0;
      sim_h_cur_noreq<= 0;
      sim_h_cur_wait <= 0;
      sim_h_cur_ready<= 0;
      sim_h_active   <= 1'b0;
    end else if (flush_i) begin
      sim_h_active   <= 1'b0;
    end else if (start_i) begin
      sim_h_active    <= 1'b1;
      sim_h_cur       <= 0;
      sim_h_cur_noreq <= 0;
      sim_h_cur_wait  <= 0;
      sim_h_cur_ready <= 0;
    end else if (sim_h_active) begin
      if (element_done) begin
        sim_h_active <= 1'b0;
        sim_h_ops    <= sim_h_ops + 1;
        sim_h_tot    <= sim_h_tot + sim_h_cur;
        sim_h_noreq  <= sim_h_noreq + sim_h_cur_noreq;
        sim_h_wait   <= sim_h_wait + sim_h_cur_wait;
        sim_h_ready  <= sim_h_ready + sim_h_cur_ready;
        if (sim_h_cur > sim_h_max) sim_h_max <= sim_h_cur;
      end else begin
        sim_h_cur <= sim_h_cur + 1;
        if ((req_q == '0) && (req == '0)) sim_h_cur_noreq <= sim_h_cur_noreq + 1;
        else if (!all_here)              sim_h_cur_wait   <= sim_h_cur_wait + 1;
        else                             sim_h_cur_ready  <= sim_h_cur_ready + 1;
      end
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      sim_i_go      <= 0;
      sim_i_wait    <= 0;
      sim_i_blocked <= 0;
      sim_i_noreq   <= 0;
      sim_i_stray   <= 0;
      sim_i_nr_nocoll <= 0;
      sim_i_nc_fpq    <= 0;
      sim_i_nc_hold   <= 0;
      sim_i_nc_other  <= 0;
      sim_i_nc_deny   <= 0;
      sim_i_nc_late   <= 0;
      sim_i_tail_max  <= 0;
      sim_i_tail_sum  <= 0;
      sim_i_nr_part   <= 0;
      sim_i_nr_acc    <= 0;
      sim_i_nr_opv    <= 0;
    end else if (flush_i) begin
      sim_i_go      <= 0;
      sim_i_wait    <= 0;
      sim_i_blocked <= 0;
      sim_i_noreq   <= 0;
      sim_i_stray   <= 0;
      sim_i_nr_nocoll <= 0;
      sim_i_nc_fpq    <= 0;
      sim_i_nc_hold   <= 0;
      sim_i_nc_other  <= 0;
      sim_i_nc_deny   <= 0;
      sim_i_nc_late   <= 0;
      sim_i_tail_max  <= 0;
      sim_i_tail_sum  <= 0;
      sim_i_nr_part   <= 0;
      sim_i_nr_acc    <= 0;
      sim_i_nr_opv    <= 0;
    end else if (busy_o && !start_i) begin
      // The last element of an operation is the one that completes without a successor, so the
      // queue depth recorded here is the work the operation still owes when its walk ends.
      if (element_done && !issue_next) begin
        sim_i_tail_sum <= sim_i_tail_sum + 32'(fp_q_cnt);
        if (32'(fp_q_cnt) > sim_i_tail_max) sim_i_tail_max <= 32'(fp_q_cnt);
      end
      if (element_done) sim_i_go      <= sim_i_go + 1;
      else if (all_here) sim_i_blocked <= sim_i_blocked + 1;
      // An operand is missing: either a request is outstanding and its data has not come back
      // (`wait_rd`), or nothing was asked this cycle at all (`noreq`) - which points at the request
      // generation rather than at the register file.
      else if (req_q == '0) begin
        sim_i_noreq <= sim_i_noreq + 1;
        if ((rd_valid_vfu[OP_PORTS-1:0] & ~req_q) != '0) sim_i_stray <= sim_i_stray + 1;
        if (!collect_q) begin
          sim_i_nr_nocoll <= sim_i_nr_nocoll + 1;
          if (fp_q_cnt != '0) begin
            sim_i_nc_fpq <= sim_i_nc_fpq + 1;
            if (!fp_head_ready)   sim_i_nc_late <= sim_i_nc_late + 1;
            else if (!wr0_ready)  sim_i_nc_deny <= sim_i_nc_deny + 1;
          end
          else if (hold_valid_q)    sim_i_nc_hold  <= sim_i_nc_hold + 1;
          else                      sim_i_nc_other <= sim_i_nc_other + 1;
        end else if (opv_q != '0)     sim_i_nr_opv    <= sim_i_nr_opv + 1;
        else if (req == '0)           sim_i_nr_acc    <= sim_i_nr_acc + 1;
        else                          sim_i_nr_part   <= sim_i_nr_part + 1;
      end
      else sim_i_wait    <= sim_i_wait + 1;
    end
  end
`endif

  // -----------------------------------------------------------------------------
  // Control
  // -----------------------------------------------------------------------------
  logic               collect_d;
  logic [OP_PORTS-1:0] req_d;
  logic [EW-1:0]      elem_d;
  logic [FPQ_W:0]     fp_q_cnt_d;
  logic               fp_q_push, fp_q_pop;
  logic [OP_PORTS-1:0] opv_d;
  logic [OP_PORTS-1:0][EBITS-1:0] opd_d;
  logic               hold_valid_d, hold_en_d;
  logic [EBITS-1:0]   hold_data_d;
  logic [EW-1:0]      hold_elem_d;
  logic [31:0]        perf_d, comp_d, stall_d;
  logic               busy_d, done_d;

  always_comb begin
    collect_d    = collect_q;
    elem_d       = elem_q;
    opv_d        = opv_q;
    opd_d        = opd_q;
    hold_valid_d = hold_valid_q;
    hold_be_d    = hold_be_q;
    hold_en_d    = hold_en_q;
    hold_data_d  = hold_data_q;
    hold_elem_d  = hold_elem_q;
    req_d        = req;
    perf_d       = perf_q;
    comp_d       = comp_q;
    stall_d      = stall_q;
    busy_d       = busy_o;
    done_d       = 1'b0;

    // The queue count follows the push/pop pair, not two independent assignments: a cycle that
    // launches one element and writes another would otherwise add one and subtract nothing.
    // (Same shape as the VIQ occupancy bug in report 15 section 3.1, and the same fix.)
    fp_head_write = fp_head_ready && wr0_ready && !hold_valid_q;
    fp_q_push     = fp_valid;
    fp_q_pop      = fp_head_write;
    unique case ({fp_q_push, fp_q_pop})
      2'b10:   fp_q_cnt_d = fp_q_cnt + 1'b1;
      2'b01:   fp_q_cnt_d = fp_q_cnt - 1'b1;
      default: fp_q_cnt_d = fp_q_cnt;
    endcase

    // A request that was denied costs a cycle and is counted. This is the number that says
    // how often the bank hash fails to serve three operands in one cycle.
    if (collect_q && |(req & ~rd_gnt[OP_PORTS-1:0])) stall_d = stall_q + 32'd1;

    // The write port retired one element.
    if (wr0_en) begin
      perf_d = perf_q + 32'd1;
      if (hold_valid_q) begin
        hold_valid_d = 1'b0;
        if (hold_en_q) comp_d = comp_q + (epg2_q ? 32'd2 : 32'd1);
      end else if (fp_head_write) begin
        if (fp_q_en[fp_q_rd]) comp_d = comp_q + (fp_q_hi[fp_q_rd] ? 32'd2 : 32'd1);
      end else if (all_here && !is_fp_op) begin
        // Two elements retired if the granule carried two computed ones.
        comp_d = comp_q + (dat_lo ? 32'd1 : 32'd0) + (dat_hi ? 32'd1 : 32'd0);
      end
    end

    // Capture whatever arrived, unless the element completes this cycle (then the data is
    // used where it stands and the registers are not needed).
    if (!all_here) begin
      for (int unsigned p = 0; p < OP_PORTS; p++)
        if (rd_valid_vfu[p] && req_q[p]) begin
          opv_d[p] = 1'b1;
          opd_d[p] = rd_data[p];
        end
    end

    // Element completion: advance the collector, or finish the operation. The comparison is
    // against the *granule* count: walking against the element count at SEW 32 lets the granule
    // index run one past the last granule, and the truncation to EW then wraps it to zero, which
    // restarts the whole operation and never completes.
    if (element_done) begin
      opv_d = '0;
      if (elem_next >= walk_g) begin
        collect_d = 1'b0;
      end else begin
        elem_d = EW'(elem_next);
      end
    end

    // An integer element that completed but could not write takes the hold register.
    if (all_here && !is_fp_op && !wr0_en && !wr0_ready && !hold_valid_q) begin
      hold_valid_d = 1'b1;
      hold_en_d    = dat_en;
      hold_data_d  = el_val;
      hold_be_d    = el_be;
      hold_elem_d  = elem_q;
    end

    // Completion: nothing collecting, no result in flight, nothing parked.
    if (!start_i && !collect_d && (fp_q_cnt_d == '0) && !hold_valid_d) done_d = busy_o;
    if (done_d) busy_d = 1'b0;
  end

  // -----------------------------------------------------------------------------
  // Sequential
  // -----------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      op_q         <= sxrv_pkg::LOP_NONE;
      walk_q       <= '0;
      compute_q    <= '0;
      collect_q    <= 1'b0;
      elem_q       <= '0;
      opv_q        <= '0;
      opd_q        <= '0;
      req_q        <= '0;
      fp_q_valid   <= '0;
      fp_q_rdy     <= '0;
      fp_q_en      <= '0;
      fp_q_be      <= '0;
      fp_q_hi      <= '0;
      fp_q_c       <= '0;
      fp_q_flags   <= '0;
      flags_q      <= '0;
      fp_q_wr      <= '0;
      fp_q_ret     <= '0;
      fp_q_rd      <= '0;
      fp_q_cnt     <= '0;
      hold_valid_q <= 1'b0;
      hold_en_q    <= 1'b0;
      hold_data_q  <= '0;
      hold_be_q    <= '0;
      hold_elem_q  <= '0;
      epg2_q       <= 1'b0;
      perf_q       <= '0;
      comp_q       <= '0;
      stall_q      <= '0;
      busy_o       <= 1'b0;
      done_o       <= 1'b0;
    end else if (flush_i) begin
      op_q         <= sxrv_pkg::LOP_NONE;
      collect_q    <= 1'b0;
      opv_q        <= '0;
      req_q        <= '0;
      // The macro-cell is flushed too, so its pending results are discarded with the queue.
      fp_q_valid   <= '0;
      fp_q_rdy     <= '0;
      fp_q_be      <= '0;
      fp_q_hi      <= '0;
      fp_q_wr      <= '0;
      fp_q_ret     <= '0;
      fp_q_rd      <= '0;
      fp_q_cnt     <= '0;
      hold_valid_q <= 1'b0;
      busy_o       <= 1'b0;
      done_o       <= 1'b0;
    end else begin
      done_o <= done_d;

      if (start_i) begin
        op_q         <= sxrv_pkg::sxrv_lane_decode(instr_i);
        // An element count and a granule count are different numbers at SEW 32, so the whole
        // slice is 2*ELEMS elements there and ELEMS granules.
        walk_q       <= vta_i ? CW'(elems_i) : (sew32_i ? CW'(2*ELEMS) : CW'(ELEMS));
        compute_q    <= CW'(elems_i);
        epg2_q       <= sew32_i;
        collect_q    <= (vta_i ? CW'(elems_i) : (sew32_i ? CW'(2*ELEMS) : CW'(ELEMS))) != '0;
        elem_q       <= '0;
        flags_q      <= '0;
        opv_q        <= '0;
        req_q        <= '0;
        hold_valid_q <= 1'b0;
        busy_o       <= 1'b1;
      end else begin
        collect_q    <= collect_d;
        elem_q       <= elem_d;
        opv_q        <= opv_d;
        opd_q        <= opd_d;
        req_q        <= req_d;
        fp_q_cnt     <= fp_q_cnt_d;
        if (fp_done) flags_q <= flags_q | fp_status;
        // Queue write and read pointers move independently: both can happen in one cycle, and
        // the entry written this cycle is never the one read (the count says it is full first).
        if (fp_q_push) begin
          fp_q_valid[fp_q_wr] <= 1'b1;
          fp_q_rdy[fp_q_wr]   <= 1'b0;
          fp_q_elem[fp_q_wr]  <= elem_q;
          fp_q_en[fp_q_wr]    <= dat_en;
          // Every launched granule writes the full 64-bit granule: the packed result has both
          // halves when the high element is active, and the write merge supplies the old high
          // element when it is not.  Writing only the low strobe would leave the fresh renamed
          // destination's high half stale instead of the old vd tail.
          fp_q_be[fp_q_wr]    <= BE_FULL;
          fp_q_hi[fp_q_wr]    <= epg2_q && dat_hi;
          fp_q_c[fp_q_wr]     <= op_acc;
          fp_q_wr             <= fp_q_wr + 1'b1;
        end
        if (fp_done) begin
          fp_q_rdy[fp_q_ret]   <= 1'b1;
          fp_q_data[fp_q_ret]  <= fp_result;
          fp_q_flags[fp_q_ret] <= fp_status;
          fp_q_ret             <= fp_q_ret + 1'b1;
        end
        if (fp_q_pop) begin
          fp_q_valid[fp_q_rd] <= 1'b0;
          fp_q_rdy[fp_q_rd]   <= 1'b0;
          fp_q_rd             <= fp_q_rd + 1'b1;
        end
        hold_valid_q <= hold_valid_d;
        hold_en_q    <= hold_en_d;
        hold_data_q  <= hold_data_d;
        hold_be_q    <= hold_be_d;
        hold_elem_q  <= hold_elem_d;
        perf_q       <= perf_d;
        comp_q       <= comp_d;
        stall_q      <= stall_d;
        busy_o       <= busy_d;
      end
    end
  end

  // Combinational view of the operation's accumulator, including a result arriving this cycle:
  // the VFU samples it in the cycle the last lane finishes, which is one cycle before a
  // registered copy would be valid.
  assign flags_o        = flags_q | (fp_done ? fp_status : 5'd0);
  assign perf_elem_o    = perf_q;
  assign perf_compute_o = comp_q;
  assign perf_stall_o   = stall_q;

  // -----------------------------------------------------------------------------
  // Simulation checks
  // -----------------------------------------------------------------------------
  initial begin
    if ((FPQ & (FPQ - 1)) != 0)
      $fatal(1, "sxrv_lane %0d: FPQ_DEPTH must be a power of two", LANE_ID);
    if (FPQ < 2)
      $fatal(1, "sxrv_lane %0d: FPQ_DEPTH must hold at least two results", LANE_ID);
    // An element has to fit in a word, and the FP path is binary64 whatever the element width
    // is, so a lane narrower than 64 bits would have to unpack the FP operands itself.
    if ((sxrv_pkg::VRF_WORD_BITS % EBITS) != 0)
      $fatal(1, "sxrv_lane %0d: EBITS %0d does not divide the %0d-bit word", LANE_ID, EBITS,
             sxrv_pkg::VRF_WORD_BITS);
    // Two granules, no more: the fill port pairs them and the readiness frontier asks about each
    // of the two. A word holding three would need a third granule port rather than a wider one,
    // so the geometry is refused here instead of being silently under-filled.
    if (EPW != 2)
      $fatal(1, "sxrv_lane %0d: the %0d-bit word holds %0d granules of %0d bits, not 2", LANE_ID,
             WORD_BITS, EPW, EBITS);
    if (EBITS > sxrv_pkg::ELEN_MAX)
      $fatal(1, "sxrv_lane %0d: EBITS %0d exceeds ELEN_MAX %0d", LANE_ID, EBITS,
             sxrv_pkg::ELEN_MAX);
  end

  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni && !flush_i) begin
      if (start_i && busy_o) $error("sxrv_lane %0d: start while busy", LANE_ID);
      if (wr0_en && 32'(wr0_elem) >= 32'(ELEMS))
        $error("sxrv_lane %0d: writing element %0d past the slice", LANE_ID, wr0_elem);
      if (start_i && sxrv_pkg::sxrv_lane_decode(instr_i) == sxrv_pkg::LOP_NONE)
        $error("sxrv_lane %0d: dispatched an instruction the lane cannot decode", LANE_ID);
      // One write source at a time, or the write port would silently lose an element.
      if (fp_valid && fp_q_full) $error("sxrv_lane %0d: FP launch with no queue slot", LANE_ID);
      if (fp_q_cnt > FPQ_FULL) $error("sxrv_lane %0d: FP queue overflow", LANE_ID);
      // A result can only belong to the head, and only once: two arrivals for one entry means a
      // launch was lost, and an arrival with no entry means a handshake inverted somewhere.
      if (fp_valid_o && (!fp_q_valid[fp_q_ret] || fp_q_rdy[fp_q_ret]))
        $error("sxrv_lane %0d: FP result with no entry to land in (count %0d)", LANE_ID,
               fp_q_cnt);
      // The write port takes one writer per cycle. The hold has priority over the queue so a
      // parked integer element cannot be starved; the FP head then waits, which is safe because
      // its data is already in the entry.
      if (fp_head_write && all_here && !is_fp_op)
        $error("sxrv_lane %0d: FP write and an integer element in the same cycle", LANE_ID);
      // The hold register is only for integer elements now: a parked FP result would mean the
      // queue lost its data path, not that the port was busy.
      if (hold_valid_q && hold_en_q && !(!is_fp_op))
        $error("sxrv_lane %0d: an FP result parked in the hold register", LANE_ID);
      // A granule must never complete twice: the collector clears its operand map and advances on
      // the same edge, so a completed granule that is still current next cycle means the advance
      // was lost. The bound is the granule count, not the element count - the element count is
      // larger at SEW 32 and using it here would fire on the last granule of every such operation.
      if (element_done && (elem_next < walk_g) && (elem_d == elem_q) && !start_i)
        $error("sxrv_lane %0d: collector did not advance", LANE_ID);
    end
  end
  // synopsys translate_on

endmodule

`endif
