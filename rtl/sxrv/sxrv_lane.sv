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
    parameter sxrv_sfu_pkg::sfu_impl_e SFU_MODE = sxrv_sfu_pkg::SFU_IMPL_PWL,
    // Width of an element count. Derived from the instance's own slice: a simulation lane
    // with 64 granules at ELEN=64 holds 512 SEW-8 elements, which does not fit the package's
    // design-point width (sized for 32 granules per lane).
    parameter int unsigned CW = $clog2(sxrv_pkg::MAX_EPG * ELEMS + 1)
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
    // The scalar operand of a .vx instruction: the value of x[rs1], captured by the scalar
    // core at issue and carried here unchanged. It is the *value*, not a register number:
    // the lane has no scalar register file, and the whole point of the .vx format is that
    // the second source is one value for the whole vector.
    input  logic [63:0]                  scalar_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_src1_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_src2_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_dst_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_acc_i,     // vd's value before this operation
    // How many elements of the lane this operation computes. The count is in *elements*, not
    // granules, so it is sized from the widest geometry: at SEW 8 a lane holds 256 elements in
    // the 32 granules it owns.
    input  logic [CW-1:0] elems_i,      // elements this lane computes
    input  logic [CW-1:0] vstart_i,     // prestart boundary, lane-local
    input  logic [1:0]                   epg_shift_i,  // log2(elements per granule): 0 = SEW 64 ... 3 = SEW 8
    input  logic [2:0]                   frm_i,        // RISC-V rounding mode for FP operations
    input  logic [1:0]                   vxrm_i,       // fixed-point rounding mode
    input  logic                         vta_i,        // vtype[6]: 1 = tail agnostic
    input  logic                         vma_i,        // vtype[7]: 1 = mask agnostic
    input  logic                         altfmt_i,     // vtype[8]: SEW16 uses BF16 when set
    // This lane's slice of v0's packed predicates, one bit per element of this lane (the
    // element layout of the lane, not the packed architectural bit positions of the register).
    input  logic [sxrv_pkg::MAX_EPG*ELEMS-1:0] mask_i,
    // ---------------------------------------------------------------- SFU lane sideband
    input  logic                         sfu_start_i,
    input  sxrv_sfu_pkg::sfu_op_e        sfu_op_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] sfu_pr_src2_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] sfu_pr_dst_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] sfu_pr_acc_i,
    input  logic [$clog2(2*ELEMS+1)-1:0] sfu_elems_i,
    input  logic                         sfu_vta_i,
    input  logic                         sfu_vma_i,
    input  logic [$clog2(2*ELEMS+1)-1:0] sfu_vstart_i,
    input  logic [2*ELEMS-1:0]           sfu_mask_i,
    output logic                         sfu_busy_o,
    output logic                         sfu_done_o,
    output logic [4:0]                   sfu_flags_o,
    output logic [1:0][3:0]              sfu_coeff_tbl_o,
    output logic [1:0][8:0]              sfu_coeff_seg_o,
    input  logic [1:0][63:0]             sfu_coeff_data_i,
    // ---------------------------------------------------------------- FP8 conversion engine
    // The conversion engine (in the VFU) is its own requester for the lane's dedicated SFU
    // read port and SFU write port. It is arbitrated per cycle against the cross-lane engine
    // channel and the in-lane SFU arithmetic engine, and owns its own groupscore producer slot.
    input  logic                         cvt_active_i,
    input  logic                         cvt_rd_en_i,
    input  logic [$clog2(REGS)-1:0]      cvt_rd_reg_i,
    input  logic [$clog2(ELEMS)-1:0]     cvt_rd_elem_i,
    output logic                         cvt_rd_accept_o,
    output logic                         cvt_rd_valid_o,
    output logic [EBITS-1:0]             cvt_rd_data_o,
    input  logic                         cvt_wr_en_i,
    input  logic [$clog2(ELEMS)-1:0]     cvt_wr_elem_i,
    input  logic [EBITS-1:0]             cvt_wr_data_i,
    input  logic [EBITS/8-1:0]           cvt_wr_be_i,
    output logic                         cvt_wr_accept_o,
    input  logic                         cvt_lane_done_i,
    // ---------------------------------------------------------------- cross-lane engine channel
    // The VFU's cross-lane engines (narrow / widen / permute) share the dedicated SFU read
    // port and wr2 write port with the conversion and the SFU engine, arbitrated per cycle.
    // This group mirrors the conversion's, one channel per concurrent operation.
    input  logic                         eng_rd_en_i,
    input  logic [$clog2(REGS)-1:0]      eng_rd_reg_i,
    input  logic [$clog2(ELEMS)-1:0]     eng_rd_elem_i,
    output logic                         eng_rd_accept_o,
    output logic                         eng_rd_valid_o,
    output logic [EBITS-1:0]             eng_rd_data_o,
    input  logic                         eng_wr_en_i,
    input  logic [$clog2(ELEMS)-1:0]     eng_wr_elem_i,
    input  logic [EBITS-1:0]             eng_wr_data_i,
    input  logic [EBITS/8-1:0]           eng_wr_be_i,
    output logic                         eng_wr_accept_o,
    // Narrowing engine sideband (VFU): uses the shared SFU read port and wr2 write
    // port, and owns its own destination lifetime.
    input  logic                         narrow_start_i,
    input  logic                         narrow_active_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] narrow_pr_dst_i,
    input  logic                         narrow_done_i,
    // Widening engine sideband (VFU): same shared SFU read port and wr2 write port, with an
    // EMUL=2 destination group whose low/high registers are selected by wr_hi_i.
    input  logic                         widen_start_i,
    input  logic                         widen_active_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] widen_pr_dst_hi_i,
    input  logic                         widen_wr_hi_i,
    input  logic                         widen_done_i,
    // Reduction/permutation engine sideband (VFU): shares the SFU read/wr2 write
    // port and selects one destination group member per engine pass.
    input  logic                         perm_start_i,
    input  logic                         perm_active_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] perm_pr_dst_i,
    input  logic                         perm_done_i,
    // The requested rounding mode cannot be honoured by the compiled macro-cell. Raised on the
    // start cycle so the VFU turns it into a precise fault instead of a silently rounded result.
    output logic                         fault_o,
    output logic                         busy_o,
    output logic                         done_o,       // one pulse, one operation
    output logic                         vxsat_o,      // fixed-point saturation occurred in active elements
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
    // ---------------------------------------------------------------- mask destination
    //
    // The compare group's result is one bit per element, and the mask's layout is the packed
    // one: the predicate of element i is bit i of the destination register, whatever the
    // element width is. That is not the layout a register has when it holds elements, and in
    // this machine it is not the lane's layout either - every mask bit of a register lives in
    // lane 0's slice, while the elements are spread over all of them. The result therefore
    // crosses the lanes, and this is the two ends of that crossing.
    //
    // The lane hands its own predicates to the VFU a byte at a time: a byte is eight
    // predicates, and the byte's index says where it belongs. Eight predicates is one byte
    // because the mask's unit is a bit, so a byte of the mask is the predicates of eight
    // consecutive elements - and a byte is the smallest piece of the mask a write can move,
    // which is what makes the assembly on the other side a placement rather than a
    // repacking. The VFU collects the bytes of all the lanes, assembles the packed mask out
    // of them and writes it into lane 0 through the port below.
    output logic                         mask_blk_valid_o,
    output logic [7:0]                   mask_blk_o,
    // Which byte of this lane's mask the block is: the lane's own count, from zero.
    output logic [$clog2(ELEMS)-1:0]     mask_blk_idx_o,
    // The mask's write into this lane's register file: one granule at a time, through the
    // lane's ordinary write port, so the readiness table sees the write exactly as it sees
    // any other write of the destination.  The VFU selects the physical lane that owns
    // each granule; an LMUL>1 mask register spans more than one lane's slice.
    input  logic                         mask_wr_en_i,
    input  logic [63:0]                  mask_wr_data_i,
    input  logic [$clog2(ELEMS)-1:0]     mask_wr_elem_i,
    // The last granule of the mask: the lane knows the mask is complete when it takes it,
    // and the operation may only finish then.
    input  logic                         mask_wr_last_i,
    // The lane took the mask's granule: the write port was free and the granule went in.
    // The pulse is combinational, so the unit that assembled the mask can offer the next
    // granule in the cycle after this one - the write itself happens at the clock edge
    // this pulse is high in.
    output logic                         mask_wr_done_o,
    // Global mask completion: all mask granules of a multi-register destination have
    // landed.
    input  logic                         mask_done_i,
    // Asserted on the final pass of a mask destination, so every lane holds its operation
    // open until the assembled mask has landed in all owning physical lanes.
    input  logic                         mask_target_i,
    // ---------------------------------------------------------------- status
    output logic [4:0]                   flags_o,       // flags of the last finished operation
    output logic [31:0]                  perf_elem_o,   // elements written, tail copies included
    output logic [31:0]                  perf_compute_o,// elements actually computed
    output logic [31:0]                  perf_stall_o,  // cycles lost to a denied bank read
    output logic [31:0]                  perf_gran_o,   // granules launched
    output logic [31:0]                  perf_masked_o, // masked-off elements walked
    output logic [31:0]                  perf_tail_o    // cycles spent on wholly-tail granules
);

  localparam int unsigned EW = $clog2(ELEMS);         // granule index in this lane's slice
  // The FPU's operand width. Not EBITS: see the note at fp_a.
  localparam int unsigned FP_BITS = 64;
  // The walk is counted in *elements*, and a granule holds as many of them as the width allows -
  // one at SEW 64, two at SEW 32, four at SEW 16, eight at SEW 8 - so the counters are sized from
  // the widest geometry rather than from the width the machine accepts today. Keeping the
  // element count and the granule index apart is what stops an element count from being used as
  // a granule address.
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
  // The control is the layered form: which datapath, which operation inside it, and where
  // the second source comes from. The three formats of the integer group share one control
  // and differ only in src_mode, so a .vx or .vi operation is not a new opcode - it is the
  // same opcode with a different source.
  sxrv_int_pkg::lane_ctrl_t ctrl_q;
  // The decode of the instruction that is on the port, computed once per cycle. The lane
  // registers it on the start cycle, but the start cycle's own decisions - how many
  // elements to walk - need to know what the operation is, and the registered control cannot
  // answer that: on the start cycle it still holds the *previous* operation. Calling the
  // decode twice would elaborate it twice, so it is called once and both users read it.
  sxrv_int_pkg::lane_ctrl_t ctrl_now;
  always_comb begin
    ctrl_now = sxrv_int_pkg::sxrv_lane_ctrl(instr_i);
  end
  // The operation being started is a mask destination.
  logic mask_now;
  assign mask_now = ctrl_now.mask_dest;
  // The operation in flight is a mask destination.
  logic mask_op;
  assign mask_op = ctrl_q.mask_dest;
  // The operation in flight is predicated by v0 (vm = 0).  The predicate bits are the lane's
  // slice of v0, reselected per granule below.
  logic mask_en;
  assign mask_en = ctrl_q.masked;
  // The scalar operand of a .vx operation and the immediate of a .vi operation, both
  // captured on the start cycle and then held for the whole walk: they are one value for
  // every element, so nothing reads them again.
  logic [63:0]      scalar_q;
  logic [4:0]       imm_q;
  logic [CW-1:0]      walk_q;        // elements to write: computed ones plus the tail
  logic [CW-1:0]      compute_q;     // elements below vl
  logic [CW-1:0]      vstart_q;      // prestart boundary for this lane
  // The element geometry of this operation: how many elements a granule holds and how wide each
  // of them is. The shift is the logarithm, so it is what goes into an index computation, and the
  // count and the width follow from it: one 64-bit element at shift 0, two 32-bit ones at
  // shift 1, four 16-bit ones at shift 2, eight 8-bit ones at shift 3.
  logic [1:0]         epg_shift_q;   // log2(elements per granule)
  logic               altfmt_q;      // vtype[8] captured at start: SEW16 BF16 select
  logic [3:0]         epg_q;         // elements per granule: 1, 2, 4 or 8
  logic [6:0]         elem_bits_q;   // the width of one element, in bits
  logic [2:0]         elem_vsew_q;   // the same width as an RVV vsew code, for the datapath

  // The geometry of the operation being started, before it is registered. The port carries the
  // logarithm of the elements per granule, so the count is one shift and the width is the other
  // half of the same division.
  logic [3:0]         epg_now;       // elements per granule of the incoming operation
  assign epg_now = 4'd1 << epg_shift_i;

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
  logic [FPQ-1:0][BE_W-1:0] fp_q_be;    // which bytes of the granule the result writes
  // The slots the FP cell computed for this granule. The mask is the geometry's form of the
  // old "both halves" bit: a granule can have any subset of its slots computed, and the write
  // merge needs to know which.
  logic [FPQ-1:0][sxrv_pkg::MAX_EPG-1:0] fp_q_done;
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
  logic [3:0]         hold_cnt_q;    // how many elements of the parked granule were computed
  logic [EBITS-1:0]   hold_data_q;
  logic [BE_W-1:0]    hold_be_q;     // a partial granule stays partial while it is parked
  logic [BE_W-1:0]    hold_be_d;
  logic [EW-1:0]      hold_elem_q;

  logic [31:0]        perf_q, comp_q, stall_q;
  logic [31:0]        gran_q, masked_q, tail_q;

  // FP exception flags of the operation in progress, sticky across its elements, and the copy
  // that survives the operation for the completion packet. RVV accumulates into the scalar
  // `fflags` CSR; this lane exposes the accumulation and the core decides where it goes.
  logic [4:0]         flags_q;
  logic               vxsat_q;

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
  // Muxed SFU/conversion port requests and status.
  logic                         sfu_cvt_op, eng_done_m;
  logic                         sfu_rd_en_m, sfu_wr_en_m;
  logic [$clog2(REGS)-1:0]      sfu_rd_reg_m;
  logic [EW-1:0]                sfu_rd_elem_m, sfu_wr_elem_m;
  logic [EBITS-1:0]             sfu_wr_data_m;
  logic [BE_W-1:0]              sfu_wr_be_m;
  logic                         sfu_src_ready, cvt_src_ready, eng_src_ready;
  logic                         eng_rd_req, cvt_rd_req, sfu_rd_req;
  logic                         eng_wr_req, cvt_wr_req, sfu_wr_req;
  logic                         rd_sel_eng, rd_sel_cvt, rd_sel_sfu;
  logic                         wr_sel_eng, wr_sel_cvt, wr_sel_sfu;
  logic [1:0]                   rd_turn_q, wr_turn_q, rd_owner_q;
  logic                         wr_accept_any;
  logic [1:0][3:0]              sfu_coeff_tbl;
  logic [1:0][8:0]              sfu_coeff_seg;
  logic                         sfu_fp_valid, sfu_fp_ready, sfu_fp_valid_res;
  logic [1:0]                   sfu_fp_op;
  logic [2:0]                   sfu_fp_fmt;
  logic [63:0]                  sfu_fp_a, sfu_fp_b, sfu_fp_c;
  logic [63:0]                  sfu_fp_result_i;
  logic [4:0]                   sfu_fp_status_i;

  // -----------------------------------------------------------------------------
  // Flow control
  // -----------------------------------------------------------------------------
  logic               is_fp_op, fp_done;
  logic               element_done;
  logic [CW-1:0]      elem_next;

  assign elem_next    = CW'(elem_q) + 1'b1;
  logic               all_here;      // every operand of this element is available
  logic               issue_next;    // start the next element in the cycle this one ends
  logic [OP_PORTS-1:0] opv_now;      // captured now or arriving now
  logic [OP_PORTS-1:0] req;          // operands this cycle's request covers
  logic [OP_PORTS-1:0] req_q;        // ... and the mask issued last cycle

  assign is_fp_op = sxrv_int_pkg::sxrv_lane_is_fp(ctrl_q);
  // elem_q indexes the *granule*; compute_q and walk_q count *elements*. The two are the same
  // number at SEW 64, where a granule is one element, and they part company as the element gets
  // narrower: a granule holds two 32-bit elements, four 16-bit ones or eight 8-bit ones, and each
  // of them is computed, merged or left alone on its own. That is the whole difference between
  // 32 elements and 256 elements in the same storage.
  logic [CW-1:0]    walk_g;      // granules to write
  logic [CW-1:0]    gap_e;       // index of this granule's first element
  logic [sxrv_pkg::MAX_EPG-1:0] slot_done; // per slot of this granule: the datapath computes the element
  logic             dat_en;      // at least one slot of this granule is computed

  // The walk is counted in elements and the collector in granules, so the granule count is the
  // element count rounded up to whole granules - the last granule of an operation can be half
  // computed at every width below 64 bits.
  assign walk_g = CW'((CW'(walk_q) + CW'(epg_q) - 1'b1) >> epg_shift_q);
  // The element index of this granule's first slot: the granule index shifted by the log2 of the
  // elements per granule. The compare against `compute_q` is what decides which slots are below
  // vl, and it has to be done in elements because that is the unit `compute_q` is counted in.
  assign gap_e  = CW'(elem_q) << epg_shift_q;
  assign dat_en = |slot_done;
  assign fp_q_full = (fp_q_cnt == FPQ_FULL);
  // Arrival: the macro returns results in launch order, so the pulse belongs to the entry at the
  // arrival pointer, which is the oldest one still waiting for data. The write happens later.
  logic        fp_valid, fp_valid_o;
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
  // True when this granule holds an *active* element the predicate clears and vma = 0 asks
  // for it to survive from the old destination.  The mask bit of element e is this lane's
  // per-element predicate, indexed by the same element number the policy uses: granule << shift
  // plus slot.
  function automatic logic mask_kept(input logic [CW-1:0] gran);
    automatic int unsigned base;
    automatic logic any;
    any = 1'b0;
    if (!mask_en || vma_i) return 1'b0;
    base = int'(gran) * int'(epg_q);
    for (int unsigned s = 0; s < sxrv_pkg::MAX_EPG; s++) begin
      if ((s < int'(epg_q)) && ((base + s) < (sxrv_pkg::MAX_EPG * ELEMS)) &&
          (CW'(base + s) < compute_q) && !mask_i[base + s])
        any = 1'b1;
    end
    return any;
  endfunction

  function automatic logic acc_needed(input logic [CW-1:0] gran);
    logic [CW-1:0] gap;
    gap = CW'(gran) << epg_shift_q;
    // The accumulator is needed when the granule holds an element that has to be *merged*: one
    // at or past vl that is written back from the old destination. The granule's *last* slot
    // decides it, because the slots are consecutive: if the last one is a merge, so is at least
    // one of them. Under the tail-agnostic policy the tail is not written at all, so there is
    // nothing to merge and nothing to read.
    //
    // The floating-point path is the exception. It writes the *whole* granule - the packed cell
    // returns two binary32 results and the queue holds them as one 64-bit word - so an element
    // it did not compute still has to be filled from somewhere, and the old destination is where
    // it comes from. That holds under `vta = 1` too, where the tail is agnostic and any value
    // would be allowed: the old destination's element is the one that keeps the renamed
    // register's tail meaningful, and it is the same rule the tail-undisturbed case uses. The
    // accumulator costs a bank access, so it is asked for only when a granule really has an
    // element the cell did not compute - which, at `vl == VLMAX`, is never.
    //
    // The third reason is the mask: under vma = 0 a masked-off active element keeps the old
    // destination even when the tail policy is agnostic.
    // A mask destination does not read the accumulator at all. Its result is the mask, and
    // the old destination contributes nothing to it - not even in the tail, because the
    // mask's tail is computed rather than merged (the specification makes the mask's tail
    // tail-agnostic whatever `vta` says, and allows it to hold the value the operation
    // would have produced with vl = VLMAX). Asking for the accumulator would cost a bank
    // access per element for a value that is never used, and it would make the operation
    // wait for a producer whose result it cannot use.
    return !mask_op &&
           ((ctrl_q.func == sxrv_int_pkg::AF_FFMA) ||
            (ctrl_q.func == sxrv_int_pkg::AF_MACC) ||
            (ctrl_q.func == sxrv_int_pkg::AF_NMSAC) ||
            (ctrl_q.func == sxrv_int_pkg::AF_MADD) ||
            (ctrl_q.func == sxrv_int_pkg::AF_NMSUB) ||
            (gap < vstart_q) ||
            (!is_fp_op && mask_kept(gran)) ||
            (((gap + CW'(epg_q) - 1'b1) >= compute_q) && (!vta_i || is_fp_op)));
  endfunction

  // Two predicates, and the split is what keeps the collector acyclic. `need_acc_req` decides
  // whether the request going out this cycle asks for the accumulator, and it names the element that
  // request is for. `need_acc_cur` answers the *readiness* question for the element being collected
  // now, and it names `elem_q` only - if readiness depended on `issue_next` it would close a loop
  // through `all_here`, `element_done` and back.
  logic             need_acc_req, need_acc_cur;
  assign need_acc_req = issue_next ? acc_needed(CW'(elem_next)) : acc_needed(CW'(elem_q));
  assign need_acc_cur = acc_needed(CW'(elem_q));

  // Which source registers this operation reads at all.
  //
  // A .vx or .vi operation does not read vs1 from the register file: its second source is
  // the broadcast scalar or the immediate. That is not only a mux - it is one *less bank
  // access* per element, and the register file is where the collisions of a three-operand
  // operation come from (reports/15 section 15.68). vmv.v.* does not read vs2 either.
  logic need_vs1, need_vs2;
  assign need_vs1 = (ctrl_q.src_mode == sxrv_int_pkg::SM_VV);
  assign need_vs2 = (ctrl_q.func != sxrv_int_pkg::AF_MOVE);

  // Requests cover either the operands still missing for this element, or all three for the
  // next one - less the accumulator, when this element has no use for it.
  logic [OP_PORTS-1:0] req_raw;
  assign req_raw   = issue_next ? {OP_PORTS{1'b1}}
                                : ({OP_PORTS{collect_q}} & ~opv_q & ~rd_valid_vfu[OP_PORTS-1:0]);
  // A port the operation does not need is not requested, and does not hold up the collector either.
  always_comb begin
    req           = req_raw;
    req[P_ACC]    = req_raw[P_ACC] && need_acc_req;
    req[P_VS1]    = req_raw[P_VS1] && need_vs1;
    req[P_VS2]    = req_raw[P_VS2] && need_vs2;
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
    opv_now[P_VS1] = opv_now[P_VS1] | ~need_vs1;
    opv_now[P_VS2] = opv_now[P_VS2] | ~need_vs2;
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
  // ---------------------------------------------------------------- shared SFU port arbitration
  // Three requesters share the one dedicated SFU read port and wr2 write port: the VFU
  // cross-lane engine channel (narrow/widen/perm), the FP8 conversion engine, and the
  // in-lane SFU arithmetic engine.  All three may be active concurrently - the backend
  // no longer serialises any pair - and each requester retries on rd_accept/wr_accept
  // denial.  The arbiter therefore interleaves per cycle with a rotating priority, and
  // remembers which requester owns the one-cycle read return.
  assign sfu_cvt_op    = sxrv_sfu_pkg::sfu_op_is_cvt(sfu_op_i);
  logic eng_active;
  assign eng_active    = narrow_active_i || widen_active_i || perm_active_i;
  assign eng_done_m    = perm_active_i ? perm_done_i :
                         widen_active_i ? widen_done_i :
                         narrow_active_i ? narrow_done_i :
                         1'b0;

  // Query slots: 5 = cross-lane engine source, 6 = conversion source, 7 = SFU engine source.
  logic [7:0]  src_ready;
  logic [7:0][sxrv_pkg::PR_BITS-1:0] gs_q_pr;
  logic [7:0][EW-1:0]                gs_q_elem;
  always_comb begin
    gs_q_pr[0] = pr_src1_i;
    gs_q_pr[1] = pr_src2_i;
    gs_q_pr[2] = pr_acc_i;
    gs_q_pr[3] = sxrv_pkg::PR_BITS'(drain_reg_i);
    gs_q_pr[4] = sxrv_pkg::PR_BITS'(drain_reg_i);
    gs_q_pr[5] = sxrv_pkg::PR_BITS'(eng_rd_reg_i);
    gs_q_pr[6] = sxrv_pkg::PR_BITS'(cvt_rd_reg_i);
    gs_q_pr[7] = sxrv_pkg::PR_BITS'(sfu_rd_reg_req);
    gs_q_elem[0] = req_elem;
    gs_q_elem[1] = req_elem;
    gs_q_elem[2] = req_elem;
    gs_q_elem[3] = drain_elem_i;
    gs_q_elem[4] = EW'(int'(drain_elem_i) | (FILL_GRANS - 1));
    gs_q_elem[5] = eng_rd_elem_i;
    gs_q_elem[6] = cvt_rd_elem_i;
    gs_q_elem[7] = sfu_rd_elem_req;
  end
  assign eng_src_ready = src_ready[5];
  assign cvt_src_ready = src_ready[6];
  assign sfu_src_ready = src_ready[7];
  assign eng_rd_req    = eng_active && eng_rd_en_i && eng_src_ready;
  assign cvt_rd_req    = cvt_active_i && cvt_rd_en_i && cvt_src_ready;
  assign sfu_rd_req    = sfu_busy_int && sfu_rd_en_req && sfu_src_ready;
  assign eng_wr_req    = eng_active && eng_wr_en_i;
  assign cvt_wr_req    = cvt_active_i && cvt_wr_en_i;
  assign sfu_wr_req    = sfu_busy_int && sfu_wr_en;

  // Requester ids for the read-return ownership and the rotating turn pointers.
  localparam logic [1:0] ARB_ENG = 2'd0;
  localparam logic [1:0] ARB_CVT = 2'd1;
  localparam logic [1:0] ARB_SFU = 2'd2;
  logic [1:0] rd_sel_id, wr_sel_id;

  always_comb begin
    rd_sel_eng = 1'b0;
    rd_sel_cvt = 1'b0;
    rd_sel_sfu = 1'b0;
    rd_sel_id  = 2'd3;
    case (rd_turn_q)
      ARB_ENG: begin
        if (eng_rd_req) begin rd_sel_eng = 1'b1; rd_sel_id = ARB_ENG; end
        else if (cvt_rd_req) begin rd_sel_cvt = 1'b1; rd_sel_id = ARB_CVT; end
        else if (sfu_rd_req) begin rd_sel_sfu = 1'b1; rd_sel_id = ARB_SFU; end
      end
      ARB_CVT: begin
        if (cvt_rd_req) begin rd_sel_cvt = 1'b1; rd_sel_id = ARB_CVT; end
        else if (sfu_rd_req) begin rd_sel_sfu = 1'b1; rd_sel_id = ARB_SFU; end
        else if (eng_rd_req) begin rd_sel_eng = 1'b1; rd_sel_id = ARB_ENG; end
      end
      default: begin
        if (sfu_rd_req) begin rd_sel_sfu = 1'b1; rd_sel_id = ARB_SFU; end
        else if (eng_rd_req) begin rd_sel_eng = 1'b1; rd_sel_id = ARB_ENG; end
        else if (cvt_rd_req) begin rd_sel_cvt = 1'b1; rd_sel_id = ARB_CVT; end
      end
    endcase
  end
  assign sfu_rd_en_m   = rd_sel_eng || rd_sel_cvt || rd_sel_sfu;
  assign sfu_rd_reg_m  = rd_sel_eng ? eng_rd_reg_i  :
                         rd_sel_cvt ? cvt_rd_reg_i  : sfu_rd_reg_req;
  assign sfu_rd_elem_m = rd_sel_eng ? eng_rd_elem_i :
                         rd_sel_cvt ? cvt_rd_elem_i : sfu_rd_elem_req;

  always_comb begin
    wr_sel_eng = 1'b0;
    wr_sel_cvt = 1'b0;
    wr_sel_sfu = 1'b0;
    wr_sel_id  = 2'd3;
    case (wr_turn_q)
      ARB_ENG: begin
        if (eng_wr_req) begin wr_sel_eng = 1'b1; wr_sel_id = ARB_ENG; end
        else if (cvt_wr_req) begin wr_sel_cvt = 1'b1; wr_sel_id = ARB_CVT; end
        else if (sfu_wr_req) begin wr_sel_sfu = 1'b1; wr_sel_id = ARB_SFU; end
      end
      ARB_CVT: begin
        if (cvt_wr_req) begin wr_sel_cvt = 1'b1; wr_sel_id = ARB_CVT; end
        else if (sfu_wr_req) begin wr_sel_sfu = 1'b1; wr_sel_id = ARB_SFU; end
        else if (eng_wr_req) begin wr_sel_eng = 1'b1; wr_sel_id = ARB_ENG; end
      end
      default: begin
        if (sfu_wr_req) begin wr_sel_sfu = 1'b1; wr_sel_id = ARB_SFU; end
        else if (eng_wr_req) begin wr_sel_eng = 1'b1; wr_sel_id = ARB_ENG; end
        else if (cvt_wr_req) begin wr_sel_cvt = 1'b1; wr_sel_id = ARB_CVT; end
      end
    endcase
  end
  assign sfu_wr_en_m   = wr_sel_eng || wr_sel_cvt || wr_sel_sfu;
  assign sfu_wr_elem_m = wr_sel_eng ? eng_wr_elem_i :
                         wr_sel_cvt ? cvt_wr_elem_i : sfu_wr_elem;
  assign sfu_wr_data_m = wr_sel_eng ? eng_wr_data_i :
                         wr_sel_cvt ? cvt_wr_data_i : sfu_wr_data;
  assign sfu_wr_be_m   = wr_sel_eng ? eng_wr_be_i   :
                         wr_sel_cvt ? cvt_wr_be_i   : sfu_wr_be;

  assign eng_rd_accept_o = rd_gnt[SFU_PORT] && rd_sel_eng;
  assign eng_rd_valid_o  = rd_valid[SFU_PORT] && (rd_owner_q == ARB_ENG);
  assign eng_rd_data_o   = rd_data[SFU_PORT];
  assign cvt_rd_accept_o = rd_gnt[SFU_PORT] && rd_sel_cvt;
  assign cvt_rd_valid_o  = rd_valid[SFU_PORT] && (rd_owner_q == ARB_CVT);
  assign cvt_rd_data_o   = rd_data[SFU_PORT];
  assign sfu_rd_accept   = rd_gnt[SFU_PORT] && rd_sel_sfu;
  assign sfu_rd_valid    = rd_valid[SFU_PORT] && (rd_owner_q == ARB_SFU);
  assign sfu_rd_data     = rd_data[SFU_PORT];

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rd_turn_q  <= ARB_ENG;
      wr_turn_q  <= ARB_ENG;
      rd_owner_q <= ARB_ENG;
    end else if (flush_i) begin
      rd_turn_q  <= ARB_ENG;
      wr_turn_q  <= ARB_ENG;
      rd_owner_q <= ARB_ENG;
    end else begin
      if (rd_en[SFU_PORT] && rd_gnt[SFU_PORT]) begin
        rd_owner_q <= rd_sel_id;
        rd_turn_q  <= (rd_sel_id == ARB_SFU) ? ARB_ENG : (rd_sel_id + 2'd1);
      end
      if (wr_accept_any)
        wr_turn_q  <= (wr_sel_id == ARB_SFU) ? ARB_ENG : (wr_sel_id + 2'd1);
    end
  end
  assign sfu_dst_cur   = sfu_start_i ? sfu_pr_dst_i : sfu_dst_q;
  logic [sxrv_pkg::PR_BITS-1:0] eng_dst_b;
  logic [sxrv_pkg::PR_BITS-1:0] eng_start_b_dst;
  // The cross-lane engine channel and the conversion no longer share a destination
  // selector: the cross-lane engines use perm/widen/narrow, while the conversion uses the
  // SFU operation's destination (`sfu_dst_cur`) on its own producer port.
  assign eng_dst_b     = (perm_active_i || perm_start_i) ? perm_pr_dst_i :
                         (widen_active_i ? (widen_wr_hi_i ? widen_pr_dst_hi_i : pr_dst_i) :
                          narrow_pr_dst_i);
  assign eng_start_b_dst = perm_start_i ? perm_pr_dst_i :
                           ((widen_start_i || widen_done_i) ? widen_pr_dst_hi_i : eng_dst_b);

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
      .NQ      (8),
      // The live set is sized from the queue, so a design point cannot pick a VIQ depth its
      // readiness table cannot track.
      .NSLOT   (sxrv_pkg::GRP_LIVE_SLOTS),
      .PRODUCERS_MAX (sxrv_pkg::VIQ_DEPTH)
  ) i_grp (
      .clk_i         (clk_i),
      .rst_ni        (rst_ni),
      .flush_i       (flush_i),
      .flush_map_i   (arch_bm_i),
      .start_i       (start_i || widen_start_i),
      .fill_start_i  (fill_start_i),
      .fill_start_pr_i(fill_start_pr_i),
      .fill_finish_i (fill_finish_i),
      .fill_finish_pr_i(fill_finish_pr_i),
      .finish_i      (done_o || widen_done_i),
      .writes_vreg_i (writes_vreg_i),
      .pr_dst_i      (pr_dst_i),
      // Port B: the VFU cross-lane engines (narrow / widen / permute).
      .start_b_i     (narrow_start_i || widen_start_i || perm_start_i),
      .writes_vreg_b_i(1'b1),
      .pr_dst_b_i    (eng_start_b_dst),
      .finish_b_i    (eng_done_m),
      .wr_b_valid_i  (eng_wr_accept_o),
      .wr_b_pr_i     (eng_dst_b),
      .wr_b_elem_i   (eng_wr_elem_i),
      // Port C: the in-lane SFU arithmetic engine.
      .start_c_i     (sfu_start_i && !sfu_cvt_op),
      .writes_vreg_c_i(1'b1),
      .pr_dst_c_i    (sfu_dst_cur),
      .finish_c_i    (sfu_done_int),
      .wr_c_valid_i  (sfu_wr_accept),
      .wr_c_pr_i     (sfu_dst_cur),
      .wr_c_elem_i   (sfu_wr_elem),
      // Port D: the FP8 conversion engine.
      .start_d_i     (sfu_start_i && sfu_cvt_op),
      .writes_vreg_d_i(1'b1),
      .pr_dst_d_i    (sfu_dst_cur),
      .finish_d_i    (cvt_lane_done_i),
      .wr_d_valid_i  (cvt_wr_accept_o),
      .wr_d_pr_i     (sfu_dst_cur),
      .wr_d_elem_i   (cvt_wr_elem_i),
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
    // Dedicated SFU read port: independent of the datapath, but held off while a drain owns the
    // four datapath ports.  A drain beat reads all four words in one shot and has no retry
    // handshake: if the SFU port were granted a bank that aliased one of those four words, that
    // word's read would be denied and the HBLSU would advance past a beat whose data never
    // arrived.  The SFU side has a retry handshake (accept is the grant), so yielding its
    // request for the drain cycle costs it a retry rather than the store its beat.
    rd_en[SFU_PORT]   = sfu_rd_en_m && !drain_en_i && !flush_i;
    rd_reg[SFU_PORT]  = sfu_rd_reg_m;
    rd_elem[SFU_PORT] = sfu_rd_elem_m;
  end

  sxrv_vrf #(
      .BANKS     (sxrv_pkg::VRF_BANKS),
      .MEM_IMPL  (sxrv_pkg::VRF_MEM_IMPL),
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
      .wr2_en_i    (sfu_wr_en_m && !flush_i),
      .wr2_reg_i   (wr_sel_eng ? eng_dst_b[$clog2(REGS)-1:0]
                               : sfu_dst_cur[$clog2(REGS)-1:0]),
      .wr2_elem_i  (sfu_wr_elem_m),
      .wr2_data_i  (sfu_wr_data_m),
      .wr2_be_i    (sfu_wr_be_m),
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
  // The second source: a vector register, a broadcast scalar, or an immediate
  // -----------------------------------------------------------------------------
  // The .vx and .vi formats replace the vector source with one value for the whole
  // vector, and the width of that value is the element width:
  //
  //   .vx  the *low SEW bits* of x[rs1]. The scalar is truncated, not sign-extended:
  //        x[rs1] = 0x1FF at SEW 32 is 0xFF, not -1.
  //   .vi  the 5-bit immediate of the rs1 field, sign-extended to SEW bits: 31 is -1 at
  //        every width.
  //
  // At SEW 32 the value is replicated into both halves of the granule, because the two
  // halves are two independent elements and each of them is an operation of its own.
  logic [63:0] scalar_bcast;
  logic [63:0] vs1_eff;

  // The immediates come in two kinds, and the difference is a silent wrong answer rather
  // than a fault. The arithmetic group (vadd, vsub, vrsub, the bitwise logicals, vmv)
  // takes a *signed* 5-bit immediate - the specification calls it `imm` - so 31 is -1.
  // The shift group takes an *unsigned* 5-bit immediate - the specification calls it
  // `uimm` - so 31 is 31 and 16 is 16. Only the low lg2(SEW) bits of the shift amount are
  // used, and the ALU masks them, so the shift amount never has to be pre-masked here.
  logic imm_unsigned;
  assign imm_unsigned = (ctrl_q.func == sxrv_int_pkg::AF_SLL) ||
                        (ctrl_q.func == sxrv_int_pkg::AF_SRL) ||
                        (ctrl_q.func == sxrv_int_pkg::AF_SRA) ||
                        (ctrl_q.func == sxrv_int_pkg::AF_SSRL) ||
                        (ctrl_q.func == sxrv_int_pkg::AF_SSRA);

  // The value of *one* element, right-justified in a 64-bit word: the .vx scalar truncated to
  // the element width, or the .vi immediate sign-extended (or zero-extended, for the shift
  // group) to the element width. Truncating a 64-bit sign-extended immediate to the element
  // width gives the same bits as sign-extending the 5-bit immediate to that width, so the
  // arithmetic and the bitwise formats share one path.
  logic [63:0] elem_mask;   // the element width as a mask
  logic [63:0] src_val;     // the value of one element
  logic [63:0] src_rep;     // the value in every slot of the granule

  assign elem_mask = 64'hFFFF_FFFF_FFFF_FFFF >> (64 - elem_bits_q);

  always_comb begin
    case (ctrl_q.src_mode)
      sxrv_int_pkg::SM_VX: src_val = scalar_q & elem_mask;
      sxrv_int_pkg::SM_VI: src_val = imm_unsigned ? ({59'b0, imm_q} & elem_mask)
                                              : ({{59{imm_q[4]}}, imm_q} & elem_mask);
      default:         src_val = '0;
    endcase
  end

  // The same value in every slot of the granule. The slots are a power of two, so the pattern
  // is a replication of the element-width value: one copy at SEW 64, two at SEW 32, four at
  // SEW 16 and eight at SEW 8. Each slot is an element of its own, and the value is the same
  // in all of them - that is what a broadcast is.
  always_comb begin
    case (epg_shift_q)
      2'd1:    src_rep = src_val | (src_val << 32);
      2'd2:    src_rep = src_val | (src_val << 16) | (src_val << 32) | (src_val << 48);
      2'd3:    src_rep = {8{src_val[7:0]}};
      default: src_rep = src_val;
    endcase
  end

  assign scalar_bcast = src_rep;

  assign vs1_eff = (ctrl_q.src_mode == sxrv_int_pkg::SM_VV) ? op_vs1 : scalar_bcast;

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
  logic [2:0]  fp_fmt, vfu_fp_fmt;
  logic [4:0]  fp_status;
  logic        fp_macro_valid, fp_macro_ready, fp_macro_valid_o;
  logic [63:0] fp_macro_result;
  logic [4:0]  fp_macro_status;

  // Per-cycle FP macro arbitration between the lane's own FP datapath and Path A
  // (the SFU lane engine). One requester is granted the macro each cycle; the loser
  // withdraws and retries. The lane's request (`lane_fp_req`) has no ready term, so
  // the grant can depend on it without forming a combinational loop.
  logic        lane_fp_req, sfu_fp_req;
  logic        fp_sel_lane, fp_sel_sfu;
  logic        fp_turn_q;
  logic        fp_launch;

  // Result-owner FIFO: the macro's latency is implementation-dependent, so the owner
  // cannot be carried by a shift register. Push the owner on every accepted launch,
  // pop on every returned result.
  //
  // Depth bound: the lane's own results in flight are bounded by its result queue
  // (FPQ_DEPTH = 8), because a launch requires !fp_q_full; Path A has at most one
  // launch in flight (its micro-sequencer waits in M_FMA_WAIT/M_ADD_WAIT for the
  // result before issuing the next). 8 + 1 = 9, so 16 entries are safe with margin,
  // and both requesters stall defensively if the FIFO is ever full.
  localparam int unsigned FP_OWN_DEPTH = 16;
  localparam int unsigned FP_OWN_W     = $clog2(FP_OWN_DEPTH);
  localparam logic        FP_OWN_LANE  = 1'b0;
  localparam logic        FP_OWN_SFU   = 1'b1;
  localparam logic [FP_OWN_W:0] FP_OWN_FULL = (FP_OWN_W + 1)'(FP_OWN_DEPTH);
  logic [FP_OWN_DEPTH-1:0] fp_own_owner_q;
  logic [FP_OWN_W-1:0]     fp_own_wr_q, fp_own_rd_q;
  logic [FP_OWN_W:0]       fp_own_cnt_q;
  logic                    fp_own_full, fp_own_empty;
  logic                    fp_own_push, fp_own_pop, fp_own_head;
  logic                    fp_ret_lane, fp_ret_sfu;

  localparam logic [BE_W-1:0] BE_FULL = '1;

  assign vfu_fp_op = (ctrl_q.func == sxrv_int_pkg::AF_FSUB) ? 2'b01 :
                     (ctrl_q.func == sxrv_int_pkg::AF_FMUL) ? 2'b10 :
                     (ctrl_q.func == sxrv_int_pkg::AF_FFMA) ? 2'b11 : 2'b00;
  // Fed from the operand select, not from a capture register: the cell samples on the edge
  // that accepts the launch, so a registered copy would shift every result by one element.
  // The FP operands are gated per slot, not per half of the granule.
  //
  // The packed cell computes every element the granule holds and its status word covers every
  // element, so an element that is *not* computed must not contribute to the operation: feeding
  // it real data would leak NV/OF/UF/NX from a discarded element into the operation's sticky
  // flags. Zeroing the operands of an uncomputed slot is enough, because 0*0+0 (and 0+0) is
  // exact and quiet, while a computed slot keeps its real operands.
  //
  // The slots are the geometry's: at SEW 32 a granule holds two binary32 elements (slot 0 in
  // the low half, slot 1 in the high half) and at SEW 64 it holds one binary64 element. The FP
  // formats are vector-vector only, so the second operand is vs1 whatever the integer formats
  // do with it.
  always_comb begin
    logic [63:0] va, vb, vc;
    va = 64'd0;
    vb = 64'd0;
    vc = 64'd0;
    if (dat_en) begin
      if (epg_q == 4'd2) begin
        if (slot_done[0]) begin
          va[31:0] = op_vs2[31:0];
          vb[31:0] = vs1_eff[31:0];
          vc[31:0] = op_acc[31:0];
        end
        if (slot_done[1]) begin
          va[63:32] = op_vs2[63:32];
          vb[63:32] = vs1_eff[63:32];
          vc[63:32] = op_acc[63:32];
        end
      end else if (epg_q == 4'd4) begin
        for (int unsigned k = 0; k < 4; k++) begin
          if (slot_done[k]) begin
            va[k*16 +: 16] = op_vs2[k*16 +: 16];
            vb[k*16 +: 16] = vs1_eff[k*16 +: 16];
            vc[k*16 +: 16] = op_acc[k*16 +: 16];
          end
        end
      end else begin
        if (slot_done[0]) begin
          va = op_vs2;
          vb = vs1_eff;
          vc = op_acc;
        end
      end
    end
    vfu_fp_a = va;     // a * b + c  ==  vs2 * vs1 + vd
    vfu_fp_b = vb;
    vfu_fp_c = vc;
  end
  // 0 = binary64, 2 = two packed binary32, 3 = four packed FP16, 4 = four packed BF16.
  // The granule is one element wide at SEW 64, two at SEW 32 and four at SEW 16; an FP
  // operation narrower than SEW 16 (epg 8) is refused by fault_o.
  always_comb begin
    unique case (epg_q)
      4'd1:    vfu_fp_fmt = 3'd0;
      4'd2:    vfu_fp_fmt = 3'd2;
      4'd4:    vfu_fp_fmt = altfmt_q ? 3'd4 : 3'd3;
      default: vfu_fp_fmt = 3'd0;
    endcase
  end

  // Path A and the lane's own FP datapath share the macro per cycle. Neither is held off
  // for the lifetime of the other: each requests, the round-robin turn picks one when both
  // ask, and the loser retries next cycle. Path B never touches the macro.
  assign lane_fp_req = all_here && is_fp_op && !fp_q_full && !fp_own_full;
  assign sfu_fp_req  = SFU_USES_FP && sfu_fp_valid && !fp_own_full;
  assign fp_own_full  = (fp_own_cnt_q == FP_OWN_FULL);
  assign fp_own_empty = (fp_own_cnt_q == '0);

  always_comb begin
    fp_sel_lane = 1'b0;
    fp_sel_sfu  = 1'b0;
    if (lane_fp_req && sfu_fp_req) begin
      fp_sel_lane = fp_turn_q;
      fp_sel_sfu  = !fp_turn_q;
    end else if (lane_fp_req) begin
      fp_sel_lane = 1'b1;
    end else if (sfu_fp_req) begin
      fp_sel_sfu = 1'b1;
    end
  end

  assign fp_macro_valid = (fp_sel_lane && lane_fp_req) || (fp_sel_sfu && sfu_fp_req);
  assign fp_launch      = fp_macro_valid && fp_macro_ready;
  assign sfu_fp_ready   = fp_sel_sfu && fp_macro_ready;

  always_comb begin
    if (fp_sel_sfu) begin
      fp_op          = sfu_fp_op;
      fp_fmt         = sfu_fp_fmt;
      fp_a           = sfu_fp_a;
      fp_b           = sfu_fp_b;
      fp_c           = sfu_fp_c;
    end else begin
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

  // An arriving result belongs to the owner pushed at its launch. Each consumer sees
  // only its own result and status; the other sees a quiet cycle.
  assign fp_own_head  = fp_own_owner_q[fp_own_rd_q];
  assign fp_ret_lane  = fp_macro_valid_o && !fp_own_empty && (fp_own_head == FP_OWN_LANE);
  assign fp_ret_sfu   = fp_macro_valid_o && !fp_own_empty && (fp_own_head == FP_OWN_SFU);
  assign fp_own_push  = fp_launch;
  assign fp_own_pop   = fp_macro_valid_o && !fp_own_empty;

  assign fp_result    = fp_ret_lane ? fp_macro_result[63:0] : 64'd0;
  assign fp_status    = fp_ret_lane ? fp_macro_status : 5'd0;
  assign fp_valid_o   = fp_ret_lane;
  assign sfu_fp_valid_res = fp_ret_sfu;
  assign sfu_fp_result_i  = fp_ret_sfu ? fp_macro_result : 64'd0;
  assign sfu_fp_status_i  = fp_ret_sfu ? fp_macro_status : 5'd0;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fp_turn_q <= 1'b0;
    end else if (flush_i) begin
      fp_turn_q <= 1'b0;
    end else if (fp_launch) begin
      fp_turn_q <= ~fp_sel_lane;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fp_own_owner_q <= '0;
      fp_own_wr_q    <= '0;
      fp_own_rd_q    <= '0;
      fp_own_cnt_q   <= '0;
    end else if (flush_i) begin
      fp_own_owner_q <= '0;
      fp_own_wr_q    <= '0;
      fp_own_rd_q    <= '0;
      fp_own_cnt_q   <= '0;
    end else begin
      if (fp_own_push) begin
        fp_own_owner_q[fp_own_wr_q] <= fp_sel_sfu ? FP_OWN_SFU : FP_OWN_LANE;
        fp_own_wr_q                 <= fp_own_wr_q + 1'b1;
      end
      if (fp_own_pop)
        fp_own_rd_q <= fp_own_rd_q + 1'b1;
      unique case ({fp_own_push, fp_own_pop})
        2'b10:   fp_own_cnt_q <= fp_own_cnt_q + 1'b1;
        2'b01:   fp_own_cnt_q <= fp_own_cnt_q - 1'b1;
        default: fp_own_cnt_q <= fp_own_cnt_q;
      endcase
    end
  end

  // Launch: one element per cycle as long as the macro accepts and there is a queue slot for the
  // result. This is the change that makes II = 1 possible; the old form waited for the previous
  // result to come back, which cost one cycle per element no matter how good the macro was.
  assign fp_valid = fp_sel_lane && lane_fp_req && fp_macro_ready;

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
      .start_i      (sfu_start_i && !sfu_cvt_op),
      .op_i         (sfu_op_i),
      .pr_src2_i    (sfu_pr_src2_i),
      .pr_dst_i     (sfu_pr_dst_i),
      .pr_acc_i     (sfu_pr_acc_i),
      .elems_i      (sfu_elems_i),
      .vta_i        (sfu_vta_i),
      .vma_i        (sfu_vma_i),
      .vstart_i     (sfu_vstart_i),
      .mask_i       (sfu_mask_i),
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

  assign sfu_busy_o      = sfu_busy_int || cvt_active_i;
  assign sfu_done_o      = cvt_active_i ? cvt_lane_done_i : sfu_done_int;
  assign sfu_flags_o     = sfu_flags_int;
  assign sfu_coeff_tbl_o = sfu_coeff_tbl;
  assign sfu_coeff_seg_o = sfu_coeff_seg;

  assign wr_accept_any    = sfu_wr_ready && sfu_wr_en_m && !flush_i;
  assign sfu_wr_accept    = wr_accept_any && wr_sel_sfu;
  assign eng_wr_accept_o  = wr_accept_any && wr_sel_eng;
  assign cvt_wr_accept_o  = wr_accept_any && wr_sel_cvt;

  // Rounding mode support. `is_fp_op` reads the registered op and is therefore stale on the
  // start cycle, so this decodes the instruction the lane is being started with instead.
  // Deliberately not qualified by start_i: the VFU has to know this *before* deciding to start
  // the lanes, and a start-qualified signal would close a combinational loop through it.
  // One reason left for a lane to refuse an operation: a rounding mode the compiled macro cannot
  // honour, and an element width/format the compiled macro cannot carry. The cell takes packed
  // binary32 (SEW 32) and packed binary16/bfloat16 (SEW 16, selected by altfmt_i); SEW 8 and an
  // altfmt request at any other width are refused precisely instead of computing at the wrong
  // width.
  assign fault_o = sxrv_int_pkg::sxrv_lane_is_fp(sxrv_int_pkg::sxrv_lane_ctrl(instr_i)) &&
                   ((epg_shift_i > 2'd2) ||
                    (altfmt_i && (epg_shift_i != 2'd2)) ||
                    (!sxrv_pkg::FP_MACRO_ROUNDING && (frm_i != sxrv_pkg::FRM_RNE)));

  // -----------------------------------------------------------------------------
  // Pipelined integer datapath
  // -----------------------------------------------------------------------------
  // The combinational ALU leaf remains the reference block; the lane instantiates the
  // two-stage integer pipe instead.  Stage 1 registers the adder/shifter/multiplier
  // results, stage 2 selects the fixed-point/MAC/result path, and the output is consumed
  // by a small fall-through result FIFO so the collector can launch one element per
  // cycle while a blocked write queues behind it.
  logic                         int_in_valid, int_in_ready, int_in_fire;
  logic                         int_out_valid, int_out_accept, int_out_fire, int_busy;
  logic [EBITS-1:0]             int_result;
  logic [sxrv_pkg::MAX_EPG-1:0] int_mask, int_sat;
  logic [sxrv_pkg::MAX_EPG-1:0] cmp_mask;

  // Metadata carried alongside the pipeline register for the element now leaving it.
  // The arithmetic result is combined with the element's policy maps only at the output
  // stage, so the lane's collector is free to accept the next element on the same edge.
  logic [63:0]                  m1_comp_bits_q, m1_ones_bits_q, m1_acc_q;
  logic [EW-1:0]                m1_elem_q;
  logic [BE_W-1:0]              m1_be_q;
  logic [3:0]                   m1_comp_cnt_q;

  // Result FIFO for pipelined integer writes.  It absorbs write-port denials (a loader
  // fill or an FP result has priority) without stalling the pipeline, and bypasses to
  // wr0 when empty and ready so the common path is one register + the output mux.
  localparam int unsigned IQ = 8;
  localparam int unsigned IQ_W = $clog2(IQ);
  localparam logic [IQ_W:0] IQ_FULL = (IQ_W + 1)'(IQ);
  logic [IQ-1:0][EBITS-1:0] iq_data;
  logic [IQ-1:0][EW-1:0]    iq_elem;
  logic [IQ-1:0][BE_W-1:0]  iq_be;
  logic [IQ-1:0][3:0]       iq_comp;
  logic [IQ_W-1:0]          iq_wr, iq_rd;
  logic [IQ_W:0]            iq_cnt, iq_cnt_d;
  logic                     iq_nonempty, iq_full, iq_push, iq_pop;
  logic                     int_direct_write;
  logic                     wr_src_hold, wr_src_fp, wr_src_iq, wr_src_direct;

  // -----------------------------------------------------------------------------
  // The mask's bytes
  //
  // The mask is a bit vector and its unit is a bit, so the piece of it that moves is a byte:
  // the predicates of eight consecutive elements. The lane's walk produces the predicates
  // of one granule at a time - one element at SEW 64, two at SEW 32 - and a byte fills up
  // every 8/epg granules, so the lane keeps the byte it is building and hands it over when
  // it is full.
  //
  // The byte's index is the lane's own count, and the VFU turns it into a place in the
  // mask: the lane's byte j is the mask's byte (bytes per lane)*lane + j. That mapping is
  // the mask's layout and nothing else - the predicate of element i is bit i of the mask
  // whatever the element width is - and it is why the lane does not have to know where in
  // the mask its own bytes end up.
  // -----------------------------------------------------------------------------
  logic [7:0]                mk_byte_q;   // the byte under construction
  logic [2:0]                mk_bit_q;    // how many of its bits are filled
  logic [$clog2(ELEMS)-1:0] mk_idx_q;    // which byte of this lane's mask it is
  logic [7:0]                mk_byte_d;
  logic [3:0]                mk_bit_d;
  logic [$clog2(ELEMS)-1:0] mk_idx_d;
  // The mask's write into this lane's register file took the write port this cycle.
  logic                      mask_wr_fire;

  // The predicates of this granule, appended to the byte under construction. The number of
  // bits is the number of elements in the granule, which is a power of two, so the append is
  // a case and not a variable-width part-select: the width of a part-select has to be a
  // constant in Verilog, and the element count is a runtime value.
  logic [7:0] mk_byte_app;
  always_comb begin
    mk_byte_app = mk_byte_q;
    case (epg_q)
      4'd1: mk_byte_app[mk_bit_q]      = cmp_mask[0];
      4'd2: mk_byte_app[mk_bit_q +: 2] = cmp_mask[1:0];
      4'd4: mk_byte_app[mk_bit_q +: 4] = cmp_mask[3:0];
      4'd8: mk_byte_app                 = cmp_mask[7:0];
      default: ;
    endcase
  end

  // The byte is handed over in the cycle its last bit arrives. The bit count is the number
  // of predicates in the granule, and the byte is full when the two add up to eight.
  logic [4:0] mk_bit_sum;
  assign mk_bit_sum = {2'b0, mk_bit_q} + {1'b0, epg_q};
  logic mask_byte_full;
  assign mask_byte_full = mk_bit_sum >= 5'd8;

  assign mask_blk_valid_o = mask_op && int_out_fire && mask_byte_full;
  assign mask_blk_o       = mk_byte_app;
  assign mask_blk_idx_o   = mk_idx_q;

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

  // -----------------------------------------------------------------------------
  // The element policy: one granule's worth of decisions
  //
  // Which slots of this granule are below vl, which of them are masked off, which of them the
  // datapath computes and which of them keep the old destination is one question with one
  // answer, and it is asked in one place: the policy module. The lane does not re-derive it,
  // because a second copy of the rule is a second chance to get it wrong - and the rule has
  // three parts (the element index is the granule index shifted plus the slot, a masked-off
  // element is preserved rather than computed, and a tail element under `vta = 1` is neither
  // preserved nor written).
  //
  // The mask predicates for this granule come from the lane's slice of v0, indexed in the
  // lane's own element order (granule << shift plus slot).  The policy applies vma to masked-off
  // active elements and vta to the tail, and never lets the mask touch a tail element.
  // -----------------------------------------------------------------------------
  logic [sxrv_pkg::MAX_EPG-1:0] mask_gran;
  always_comb begin
    mask_gran = '0;
    for (int unsigned s = 0; s < sxrv_pkg::MAX_EPG; s++) begin
      if ((s < int'(epg_q)) &&
          ((int'(elem_q) * int'(epg_q) + s) < (sxrv_pkg::MAX_EPG * ELEMS)))
        mask_gran[s] = mask_i[int'(elem_q) * int'(epg_q) + s];
    end
  end

  logic [sxrv_pkg::MAX_EPG-1:0] pol_prestart, pol_active, pol_tail, pol_masked;
  logic [3:0]                   n_slot_masked;
  logic [sxrv_pkg::MAX_EPG-1:0] pol_computed, pol_preserve, pol_agnostic, pol_write;
  logic [7:0]                   pol_byte_en, pol_comp_bytes, pol_agn_bytes;

  sxrv_elem_policy #(
      .MAX_EPG (sxrv_pkg::MAX_EPG),
      .GRAN_W  (EW),
      .COUNT_W (CW)
  ) u_policy (
      .epg_shift_i       (epg_shift_q),
      .gran_i            (elem_q),
      .compute_i         (compute_q),
      .vstart_i          (vstart_q),
      .vta_i             (vta_i),
      .vma_i             (vma_i),
      .mask_en_i         (mask_en),
      .mask_i            (mask_gran),
      .prestart_o        (pol_prestart),
      .active_o          (pol_active),
      .tail_o            (pol_tail),
      .masked_o          (pol_masked),
      .computed_o        (pol_computed),
      .preserve_o        (pol_preserve),
      .agnostic_o        (pol_agnostic),
      .write_o           (pol_write),
      .byte_en_o         (pol_byte_en),
      .computed_byte_en_o(pol_comp_bytes),
      .agnostic_byte_en_o(pol_agn_bytes)
  );

  assign slot_done = pol_computed;

  // How many elements the queued FP granule completed. It is the population count of the
  // slots the cell computed: the element width does not matter for the count, only the
  // number of elements does.
  logic [3:0] fp_q_ndone;
  always_comb begin
    fp_q_ndone = '0;
    for (int unsigned k = 0; k < sxrv_pkg::MAX_EPG; k++)
      fp_q_ndone = fp_q_ndone + {3'b0, fp_q_done[fp_q_rd][k]};
  end

  // How many elements of this granule the datapath computed. The counter is a sum of the
  // per-slot decisions rather than a pair of half-granule bits, because at SEW 8 a granule
  // holds eight elements and any subset of them can be computed.
  logic [3:0] n_slot_done;
  always_comb begin
    n_slot_done = '0;
    for (int unsigned k = 0; k < sxrv_pkg::MAX_EPG; k++)
      n_slot_done = n_slot_done + {3'b0, slot_done[k]};
  end
  always_comb begin
    n_slot_masked = '0;
    for (int unsigned k = 0; k < sxrv_pkg::MAX_EPG; k++)
      n_slot_masked = n_slot_masked + {3'b0, pol_masked[k]};
  end

  // The byte map is byte-granular: bit j of the map is the enable of *byte* j of the granule,
  // so it has to be expanded to the eight bits of that byte before it can select a data bit.
  // A 64-bit word carries eight bytes, and the expansion is the difference between a mask that
  // selects the low byte and one that selects the whole granule.
  logic [63:0] comp_bits, ones_bits;
  always_comb begin
    comp_bits = '0;
    ones_bits = '0;
    for (int j = 0; j < 8; j++) begin
      comp_bits[j*8 +: 8] = {8{pol_comp_bytes[j]}};
      ones_bits[j*8 +: 8] = {8{pol_agn_bytes[j]}};
    end
  end

  // The two-stage integer pipeline.  Stage 1 receives the collected operands while the
  // collector is free to start the next granule; stage 2's output is the arithmetic result
  // for the element launched one cycle earlier.  The metadata stage captured below carries
  // that element's policy maps and old destination, so the result merge happens at output
  // time without holding the collector.
  assign int_in_valid = all_here && !is_fp_op;
  assign int_in_fire  = int_in_valid && int_in_ready;
  assign int_out_fire = int_out_valid && int_out_accept;

  sxrv_int_pipe #(
      .MAX_EPG (sxrv_pkg::MAX_EPG)
  ) u_int_pipe (
      .clk_i      (clk_i),
      .rst_ni     (rst_ni),
      .flush_i    (flush_i),
      .valid_i    (int_in_valid),
      .a_i        (op_vs2),
      .b_i        (vs1_eff),
      .acc_i      (op_acc),
      .elem_bits_i(elem_vsew_q),
      .func_i     (ctrl_q.func),
      .signed_i   (ctrl_q.signed_op),
      .vxrm_i     (vxrm_i),
      .slot_en_i  (pol_computed),
      .ready_o    (int_in_ready),
      .valid_o    (int_out_valid),
      .busy_o     (int_busy),
      .accept_i   (int_out_accept),
      .result_o   (int_result),
      .sat_o      (int_sat),
      .mask_o     (int_mask)
  );

  assign cmp_mask = int_mask;

  // An element below vl is computed; an element at or past vl keeps the accumulator, which is the
  // tail merge. A lane with no computed elements is therefore a pure copy.
  //
  // The elements inside a granule are independent: each of them is either the datapath's result
  // or the accumulator's old value, and the byte map says which is which. The strobe is the
  // policy's write map, so a slot that is neither computed nor preserved - a tail element under
  // `vta = 1` - is not written at all. Writing it would be allowed by the ISA, but it would put
  // a value into a byte that belongs to nobody, and the byte is part of a *renamed* register,
  // so what is there is whatever the register's previous owner left behind.
  always_comb begin
    // Computed bytes come from the pipelined result, masked-off agnostic bytes are all ones,
    // and preserved bytes (tail undisturbed or mask undisturbed) come from the old destination.
    el_val = (int_result & m1_comp_bits_q) | m1_ones_bits_q |
             (m1_acc_q & ~(m1_comp_bits_q | m1_ones_bits_q));
    el_be  = m1_be_q;
  end

  always_comb begin
    wr_req       = 1'b0;
    wr0_elem     = '0;
    wr0_data     = '0;
    wr0_be       = '0;
    wr_src_hold  = 1'b0;
    wr_src_fp    = 1'b0;
    wr_src_iq    = 1'b0;
    wr_src_direct= 1'b0;
    if (hold_valid_q) begin
      wr_req      = 1'b1;
      wr_src_hold = 1'b1;
      wr0_elem    = hold_elem_q;
      wr0_data    = hold_data_q;
      wr0_be      = hold_be_q;
    end else if (fp_head_ready) begin
      wr_req    = 1'b1;
      wr_src_fp = 1'b1;
      wr0_elem  = fp_q_elem[fp_q_rd];
      if (!fp_q_en[fp_q_rd]) begin
        // Nothing in this granule was computed: it is a copy of the old destination.
        wr0_data = fp_q_c[fp_q_rd];
      end else if (epg_q == 4'd2) begin
        // The cell computed the whole granule, but a slot that was not computed holds the
        // cell's arithmetic on zeroed operands rather than the old element.  Every such slot
        // takes the old destination's element back, which is the tail merge (and, under
        // vta = 1, the tail is architecturally undefined, so the old value is as good as
        // any).  The write is a full granule because the renamed destination is a fresh
        // physical register and has no old high half of its own.
        wr0_data = fp_q_data[fp_q_rd];
        if (!fp_q_done[fp_q_rd][0]) wr0_data[31:0]  = fp_q_c[fp_q_rd][31:0];
        if (!fp_q_done[fp_q_rd][1]) wr0_data[63:32] = fp_q_c[fp_q_rd][63:32];
      end else if (epg_q == 4'd4) begin
        wr0_data = fp_q_data[fp_q_rd];
        for (int unsigned k = 0; k < 4; k++)
          if (!fp_q_done[fp_q_rd][k])
            wr0_data[k*16 +: 16] = fp_q_c[fp_q_rd][k*16 +: 16];
      end else begin
        wr0_data = fp_q_data[fp_q_rd];
      end
      wr0_be   = fp_q_be[fp_q_rd];
    end else if (iq_nonempty) begin
      wr_req    = 1'b1;
      wr_src_iq = 1'b1;
      wr0_elem  = iq_elem[iq_rd];
      wr0_data  = iq_data[iq_rd];
      wr0_be    = iq_be[iq_rd];
    end else if (int_out_valid && !mask_op && (el_be != '0)) begin
      wr_req       = 1'b1;
      wr_src_direct= 1'b1;
      wr0_elem     = m1_elem_q;
      wr0_data     = el_val;
      wr0_be       = el_be;
    end
    // A mask destination writes no element: the result of a comparison is the mask, and the
    // mask is written by the unit that assembles it out of the lanes' predicates.
    if (mask_op) wr_req = 1'b0;
    // The mask's granule takes the port when it is offered one. The two cannot collide:
    // the mask is written after the walk, and the walk writes nothing at all for a mask
    // destination.
    //
    // The choice is made on the *request*, not on the write that follows it. The register
    // file's readiness is a function of the address it is given, so the address has to be
    // there before the readiness is known - choosing on the write would make the address
    // depend on the readiness that depends on the address.
    if (mask_op && mask_wr_en_i) begin
      wr0_elem = mask_wr_elem_i;
      wr0_data = mask_wr_data_i;
      wr0_be   = {BE_W{1'b1}};
    end
  end

  assign iq_nonempty = (iq_cnt != '0);
  assign iq_full     = (iq_cnt == IQ_FULL);
  assign iq_pop      = wr_src_iq && wr_req && wr0_ready && !flush_i;
  assign int_direct_write = wr_src_direct && wr_req && wr0_ready && !flush_i;
  // The pipeline output is consumed when the downstream can take it: a fall-through direct
  // write, a FIFO push (with room or freed by a same-cycle pop), a mask byte, or an
  // element that has no bytes to write.
  assign int_out_accept = mask_op ? 1'b1 :
                          (el_be == '0) ? 1'b1 :
                          !iq_nonempty ? 1'b1 :
                          (!iq_full || iq_pop);
  assign iq_push = int_out_valid && int_out_accept && !mask_op &&
                   (el_be != '0) && !int_direct_write;

  always_comb begin
    iq_cnt_d = iq_cnt;
    unique case ({iq_push, iq_pop})
      2'b10:   iq_cnt_d = iq_cnt + 1'b1;
      2'b01:   iq_cnt_d = iq_cnt - 1'b1;
      default: iq_cnt_d = iq_cnt;
    endcase
  end

  // The mask's write and the element's write share the lane's one write port, and the port's
  // readiness is the register file's: the mask is written like any other granule of the
  // destination, so the readiness table sees it exactly as it sees an element write.
  //
  // The lane does not ask whether the port is free; it takes the granule when the port
  // happens to be free and says so. Asking would mean the assembler waiting for the lane's
  // readiness and the lane waiting for the assembler - a loop through the register file's
  // address. Offering and taking keeps the two one-directional: the offer comes from the
  // assembler, the pulse goes back.
  assign mask_wr_fire   = mask_op && mask_wr_en_i && wr0_ready && !flush_i;
  assign mask_wr_done_o = mask_wr_fire;

  // The kill closes the compute write port in the cycle it arrives, not only from the next one: the
  // element presented here was computed from state the flush is discarding, and the register bank
  // would take it on this edge. The loader's fill port is gated where it is muxed (sxrv_core and
  // sxrv_hblsu); this is the same rule for the port that has no mux in front of it.
  assign wr0_en = (wr_req && wr0_ready && !flush_i) || mask_wr_fire;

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
  //
  // A mask destination writes no element - its result is the mask, and the mask is written
  // by the unit that assembles it - so its element is consumed as soon as its operands are
  // here.
  assign element_done = all_here && ((!is_fp_op && int_in_ready) ||
                                     (is_fp_op && fp_valid));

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
  logic [3:0]         hold_cnt_d;
  logic [EBITS-1:0]   hold_data_d;
  logic [EW-1:0]      hold_elem_d;
  logic [31:0]        perf_d, comp_d, stall_d, gran_d, masked_d, tail_d;
  logic               busy_d, done_d;
  // The last granule of the mask was taken through this lane's write port.  The global
  // mask_done_i covers the other physical lanes a multi-register destination spans.
  logic               mask_landed_q, mask_landed_d;

  always_comb begin
    collect_d    = collect_q;
    elem_d       = elem_q;
    opv_d        = opv_q;
    opd_d        = opd_q;
    hold_valid_d = hold_valid_q;
    hold_be_d    = hold_be_q;
    hold_en_d    = hold_en_q;
    hold_cnt_d   = hold_cnt_q;
    hold_data_d  = hold_data_q;
    hold_elem_d  = hold_elem_q;
    req_d        = req;
    perf_d       = perf_q;
    comp_d       = comp_q;
    stall_d      = stall_q;
    gran_d       = gran_q;
    masked_d     = masked_q;
    tail_d       = tail_q;
    busy_d       = busy_o;
    done_d       = 1'b0;
    mk_byte_d    = mk_byte_q;
    mk_bit_d     = {1'b0, mk_bit_q};
    mk_idx_d     = mk_idx_q;
    mask_landed_d = mask_landed_q | (mask_wr_fire && mask_wr_last_i);

    // The queue count follows the push/pop pair, not two independent assignments: a cycle that
    // launches one element and writes another would otherwise add one and subtract nothing.
    // (Same shape as the VIQ occupancy bug in report 15 section 3.1, and the same fix.)
    fp_head_write = wr_src_fp && wr_req && wr0_ready && !flush_i;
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

    // Issue-side attribution. A granule is launched on the cycle the lane consumes it
    // (`element_done`); the active/masked split comes from the same policy map the
    // datapath uses, so a masked-off element is counted but never as computed. A
    // wholly-tail granule on a `vta = 0` walk is the old-vd merge cost, and is counted
    // as a cycle (a mixed granule that computes something is charged to compute).
    if (element_done) begin
      gran_d   = gran_q + 32'd1;
      masked_d = masked_q + {28'd0, n_slot_masked};
    end
    if (busy_o && collect_q && (pol_tail != '0) && (pol_computed == '0))
      tail_d = tail_q + 32'd1;

    // The write port retired one element.
    //
    // A mask destination writes no element: the elements it produces are the mask's bits,
    // and they are counted when they are compared rather than when they are written.
    if (mask_op) begin
      if (int_out_fire) begin
        perf_d = perf_q + {28'd0, epg_q};
        comp_d = comp_q + {28'd0, epg_q};
      end
    end else if (wr0_en) begin
      perf_d = perf_q + 32'd1;
      if (hold_valid_q) begin
        hold_valid_d = 1'b0;
        if (hold_en_q) comp_d = comp_q + {28'd0, hold_cnt_q};
      end else if (fp_head_write) begin
        if (fp_q_en[fp_q_rd]) comp_d = comp_q + {28'd0, fp_q_ndone};
      end else if (wr_src_iq) begin
        comp_d = comp_q + {28'd0, iq_comp[iq_rd]};
      end else if (wr_src_direct) begin
        comp_d = comp_q + {28'd0, m1_comp_cnt_q};
      end
    end

    // The mask's byte: the predicates of this granule are appended to the byte under
    // construction, and the byte is handed over when it is full.
    if (mask_op && int_out_fire) begin
      mk_byte_d = mk_byte_app;
      mk_bit_d  = mk_bit_sum[3:0];
      if (mask_byte_full) begin
        mk_bit_d = '0;
        mk_idx_d = mk_idx_q + 1'b1;
      end
    end

    // Capture whatever arrived, unless the element completes this cycle (then the data is
    // used where it stands and the registers are not needed).
    if (!element_done) begin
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

    // Completion: nothing collecting, no result in flight, nothing parked.
    //
    // The lane that holds the mask waits for the mask to land: the operation is not
    // complete until its destination holds the result, and the destination of a mask
    // destination *is* the mask. The other lanes' slices are past the end of the mask, so
    // they have nothing to wait for and finish with their walk.
    if (!start_i && !collect_d && (fp_q_cnt_d == '0) && (iq_cnt_d == '0) &&
        !int_out_valid && !int_busy && !hold_valid_d)
      done_d = busy_o && (!mask_op || !mask_target_i || mask_landed_d || mask_done_i);
    if (done_d) busy_d = 1'b0;
  end

  // -----------------------------------------------------------------------------
  // Sequential
  // -----------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ctrl_q       <= '0;
      scalar_q     <= '0;
      imm_q        <= '0;
      walk_q       <= '0;
      compute_q    <= '0;
      vstart_q     <= '0;
      collect_q    <= 1'b0;
      elem_q       <= '0;
      opv_q        <= '0;
      opd_q        <= '0;
      req_q        <= '0;
      fp_q_valid   <= '0;
      fp_q_rdy     <= '0;
      fp_q_en      <= '0;
      fp_q_be      <= '0;
      fp_q_done    <= '0;
      fp_q_c       <= '0;
      fp_q_flags   <= '0;
      flags_q      <= '0;
      vxsat_q      <= 1'b0;
      fp_q_wr      <= '0;
      fp_q_ret     <= '0;
      fp_q_rd      <= '0;
      fp_q_cnt     <= '0;
      hold_valid_q <= 1'b0;
      hold_en_q    <= 1'b0;
      hold_cnt_q   <= '0;
      hold_data_q  <= '0;
      hold_be_q    <= '0;
      hold_elem_q  <= '0;
      epg_shift_q  <= 2'd0;
      altfmt_q     <= 1'b0;
      epg_q        <= 4'd1;
      elem_bits_q  <= 7'd64;
      elem_vsew_q  <= 3'd3;
      perf_q       <= '0;
      comp_q       <= '0;
      stall_q      <= '0;
      gran_q       <= '0;
      masked_q     <= '0;
      tail_q       <= '0;
      busy_o       <= 1'b0;
      done_o       <= 1'b0;
      mk_byte_q    <= '0;
      mk_bit_q     <= '0;
      mk_idx_q     <= '0;
      mask_landed_q<= 1'b0;
    end else if (flush_i) begin
      ctrl_q       <= '0;
      scalar_q     <= '0;
      imm_q        <= '0;
      collect_q    <= 1'b0;
      opv_q        <= '0;
      req_q        <= '0;
      mk_byte_q    <= '0;
      mk_bit_q     <= '0;
      mk_idx_q     <= '0;
      mask_landed_q<= 1'b0;
      // The macro-cell is flushed too, so its pending results are discarded with the queue.
      fp_q_valid   <= '0;
      fp_q_rdy     <= '0;
      fp_q_be      <= '0;
      fp_q_done    <= '0;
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
        // The control is decoded once, here: the lane does not decode the instruction again
        // while it walks, so a change to the instruction word mid-operation cannot change the
        // operation under way.
        ctrl_q       <= ctrl_now;
        // The scalar operand and the immediate are one value for the whole vector, so they are
        // captured with the control and then held. Nothing reads the instruction word again.
        scalar_q     <= scalar_i;
        imm_q        <= instr_i[19:15];
        // An element count and a granule count are different numbers at every width below 64
        // bits, so the whole slice is ELEMS*epg elements there and ELEMS granules.
        //
        // A mask destination walks the *whole* lane, not the elements below vl. The mask's
        // tail is tail-agnostic whatever `vta` says, and the specification allows the tail
        // of a mask result to hold the value the operation would have produced with
        // vl = VLMAX - so computing the whole lane is legal, and it is also what makes the
        // mask the size the architecture says it is: a mask has one bit per element of the
        // *vector*, not per element of the operation.
        walk_q       <= mask_now ? CW'(ELEMS * epg_now)
                                 : (vta_i ? CW'(elems_i) : CW'(ELEMS * epg_now));
        compute_q    <= mask_now ? CW'(ELEMS * epg_now) : CW'(elems_i);
        vstart_q     <= CW'(vstart_i);
        epg_shift_q  <= epg_shift_i;
        altfmt_q     <= altfmt_i;
        epg_q        <= epg_now;
        elem_bits_q  <= 7'(64 >> epg_shift_i);
        elem_vsew_q  <= 3'd3 - {1'b0, epg_shift_i};
        collect_q    <= (mask_now ? CW'(ELEMS * epg_now)
                                  : (vta_i ? CW'(elems_i) : CW'(ELEMS * epg_now))) != '0;
        elem_q       <= '0;
        flags_q      <= '0;
        vxsat_q      <= 1'b0;
        opv_q        <= '0;
        req_q        <= '0;
        hold_valid_q <= 1'b0;
        mk_byte_q    <= '0;
        mk_bit_q     <= '0;
        mk_idx_q     <= '0;
        mask_landed_q<= 1'b0;
        busy_o       <= 1'b1;
      end else begin
        collect_q    <= collect_d;
        elem_q       <= elem_d;
        opv_q        <= opv_d;
        opd_q        <= opd_d;
        req_q        <= req_d;
        mk_byte_q    <= mk_byte_d;
        mk_bit_q     <= mk_bit_d[2:0];
        mk_idx_q     <= mk_idx_d;
        mask_landed_q<= mask_landed_d;
        fp_q_cnt     <= fp_q_cnt_d;
        if (fp_done) flags_q <= flags_q | fp_status;
        if (int_out_fire)
          vxsat_q <= vxsat_q | (|int_sat);
        // Queue write and read pointers move independently: both can happen in one cycle, and
        // the entry written this cycle is never the one read (the count says it is full first).
        if (fp_q_push) begin
          fp_q_valid[fp_q_wr] <= 1'b1;
          fp_q_rdy[fp_q_wr]   <= 1'b0;
          fp_q_elem[fp_q_wr]  <= elem_q;
          fp_q_en[fp_q_wr]    <= dat_en;
          // Every launched granule writes the full 64-bit granule: the packed result has both
          // halves when the high element is active, and the write merge supplies the old
          // element for a slot that was not.  Writing only the low strobe would leave the fresh
          // renamed destination's high half stale instead of the old vd tail.
          fp_q_be[fp_q_wr]    <= BE_FULL;
          // The slots the cell computed, so that the write can tell a computed slot from one
          // that holds the cell's arithmetic on zeroed operands.
          fp_q_done[fp_q_wr]  <= slot_done;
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
        hold_cnt_q   <= hold_cnt_d;
        hold_data_q  <= hold_data_d;
        hold_be_q    <= hold_be_d;
        hold_elem_q  <= hold_elem_d;
        perf_q       <= perf_d;
        comp_q       <= comp_d;
        stall_q      <= stall_d;
        gran_q       <= gran_d;
        masked_q     <= masked_d;
        tail_q       <= tail_d;
        busy_o       <= busy_d;
      end
    end
  end

  // -----------------------------------------------------------------------------
  // Integer pipeline metadata and result FIFO
  // -----------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      m1_comp_bits_q <= '0;
      m1_ones_bits_q <= '0;
      m1_acc_q       <= '0;
      m1_elem_q      <= '0;
      m1_be_q        <= '0;
      m1_comp_cnt_q  <= '0;
      iq_wr          <= '0;
      iq_rd          <= '0;
      iq_cnt         <= '0;
    end else if (flush_i) begin
      iq_wr  <= '0;
      iq_rd  <= '0;
      iq_cnt <= '0;
    end else if (start_i) begin
      iq_wr  <= '0;
      iq_rd  <= '0;
      iq_cnt <= '0;
    end else begin
      if (int_in_fire) begin
        m1_comp_bits_q <= comp_bits;
        m1_ones_bits_q <= ones_bits;
        m1_acc_q       <= op_acc;
        m1_elem_q      <= elem_q;
        m1_be_q        <= pol_byte_en;
        m1_comp_cnt_q  <= n_slot_done;
      end
      if (iq_push) begin
        iq_data[iq_wr] <= el_val;
        iq_elem[iq_wr] <= m1_elem_q;
        iq_be[iq_wr]   <= el_be;
        iq_comp[iq_wr] <= m1_comp_cnt_q;
        iq_wr          <= iq_wr + 1'b1;
      end
      if (iq_pop)
        iq_rd <= iq_rd + 1'b1;
      iq_cnt <= iq_cnt_d;
    end
  end

  // Combinational view of the operation's accumulator, including a result arriving this cycle:
  // the VFU samples it in the cycle the last lane finishes, which is one cycle before a
  // registered copy would be valid.
  assign flags_o        = flags_q | (fp_done ? fp_status : 5'd0);
  assign vxsat_o        = vxsat_q;
  assign perf_elem_o    = perf_q;
  assign perf_compute_o = comp_q;
  assign perf_stall_o   = stall_q;
  assign perf_gran_o    = gran_q;
  assign perf_masked_o  = masked_q;
  assign perf_tail_o    = tail_q;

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
      if (start_i && !sxrv_int_pkg::sxrv_lane_supported(instr_i))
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
  // synopsys translate_off
  // ---------------------------------------------------------------------------------------------
  // Owner FIFO contract: assertions on the shared FP macro's result ordering
  //
  // The macro has no result tag of its own; a returned result is handed to the owner pushed at
  // its launch, at the head of the owner FIFO. That is sound only if the macro returns results
  // in launch order. The behavioural cell is a fixed-latency shift register (sxrv_fp_macro.sv:
  // vld_q / res_q, LATENCY = 3, ready_o = 1), so it is in order by construction; the real
  // cvfpu wrapper is not in this tree. These assertions pin the part of that contract visible
  // at the lane boundary and at the FIFO; tb_sxrv_fp_owner pins the result value and owner
  // transport end to end against mixed formats.
  //
  // The observation state below (shadow push/pop/count, launch sequence numbers) is
  // simulation-only (`ifndef SXRV_SYNTH`) and costs no gates in synthesis.
  // ---------------------------------------------------------------------------------------------
`ifndef SXRV_SYNTH
  logic                    sim_fp_push_q, sim_fp_pop_q;
  logic [FP_OWN_W:0]       sim_fp_cnt_q;
  logic                    sim_fp_flush_q;
  logic [31:0]             sim_fp_launch_seq, sim_fp_return_seq;
  logic [FP_OWN_DEPTH-1:0][31:0] sim_fp_seq_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      sim_fp_push_q     <= 1'b0;
      sim_fp_pop_q      <= 1'b0;
      sim_fp_cnt_q      <= '0;
      sim_fp_flush_q    <= 1'b0;
      sim_fp_launch_seq <= '0;
      sim_fp_return_seq <= '0;
      sim_fp_seq_q      <= '0;
    end else if (flush_i) begin
      sim_fp_push_q     <= 1'b0;
      sim_fp_pop_q      <= 1'b0;
      sim_fp_cnt_q      <= '0;
      sim_fp_flush_q    <= 1'b1;
      sim_fp_launch_seq <= '0;
      sim_fp_return_seq <= '0;
      sim_fp_seq_q      <= '0;
    end else begin
      sim_fp_push_q   <= fp_own_push;
      sim_fp_pop_q    <= fp_own_pop;
      sim_fp_cnt_q    <= fp_own_cnt_q;
      sim_fp_flush_q  <= 1'b0;
      if (fp_own_push) begin
        sim_fp_seq_q[fp_own_wr_q] <= sim_fp_launch_seq;
        sim_fp_launch_seq         <= sim_fp_launch_seq + 32'd1;
      end
      if (fp_own_pop)
        sim_fp_return_seq <= sim_fp_return_seq + 32'd1;
    end
  end

  always_ff @(posedge clk_i) begin
    if (rst_ni) begin
      // Count discipline. The occupancy is the pointer distance modulo the depth: 16 is
      // represented by equal pointers and a count of 16, so the low FP_OWN_W bits are the
      // difference and the top bit separates full from empty. The pointers wrap independently.
      assert (fp_own_cnt_q <= FP_OWN_FULL)
        else $error("sxrv_lane %0d: FP owner FIFO count %0d exceeds depth", LANE_ID, fp_own_cnt_q);
      assert (fp_own_cnt_q[FP_OWN_W-1:0] == FP_OWN_W'(fp_own_wr_q - fp_own_rd_q))
        else $error("sxrv_lane %0d: FP owner FIFO count %0d disagrees with pointers wr=%0d rd=%0d",
                    LANE_ID, fp_own_cnt_q, fp_own_wr_q, fp_own_rd_q);
      // Every accepted launch pushes one owner and every returned result pops one: the count
      // moves by exactly push - pop and for no other reason. Checked against the previous
      // cycle's sampled events, so this is not a restatement of the counter's own case arm.
      if (!sim_fp_flush_q)
        assert (fp_own_cnt_q ==
                (sim_fp_cnt_q + (FP_OWN_W+1)'(sim_fp_push_q) - (FP_OWN_W+1)'(sim_fp_pop_q)))
          else $error("sxrv_lane %0d: FP owner FIFO count jumped %0d -> %0d (push %0b pop %0b)",
                      LANE_ID, sim_fp_cnt_q, fp_own_cnt_q, sim_fp_push_q, sim_fp_pop_q);
      // Capacity. A full FIFO refuses the next launch instead of overwriting the oldest owner;
      // both requesters already include !fp_own_full, so a launch cannot coincide with full.
      assert (!(fp_own_full && fp_own_push))
        else $error("sxrv_lane %0d: FP macro launch accepted while owner FIFO is full", LANE_ID);
      // No orphan result and no underflow. A macro result with an empty owner FIFO has no
      // consumer to belong to - the signature of a duplicated return or a return past a kill.
      assert (!(fp_macro_valid_o && fp_own_empty))
        else $error("sxrv_lane %0d: FP macro result with empty owner FIFO", LANE_ID);
      assert (!(fp_own_pop && fp_own_empty))
        else $error("sxrv_lane %0d: FP owner FIFO pop while empty", LANE_ID);
      // Exactly one consumer. The head owner is one bit, so a result that is accepted is
      // delivered to the lane XOR to Path A, never to both and never to neither.
      assert (!(fp_ret_lane && fp_ret_sfu))
        else $error("sxrv_lane %0d: FP result delivered to both consumers", LANE_ID);
      assert (!(fp_macro_valid_o && !fp_own_empty) || (fp_ret_lane ^ fp_ret_sfu))
        else $error("sxrv_lane %0d: FP result delivered to neither consumer", LANE_ID);
      // Order. The head entry is always the next launch in sequence; the sequence number
      // advances only on an accepted launch and on an accepted return, so each launch has
      // exactly one return and the returned result is paired with the oldest launch. If the
      // macro ever returned out of order the value/owner scoreboard in tb_sxrv_fp_owner
      // fails; this asserts the FIFO side of that pairing.
      if (fp_macro_valid_o && !fp_own_empty)
        assert (sim_fp_seq_q[fp_own_rd_q] == sim_fp_return_seq)
          else $error("sxrv_lane %0d: FP result sequence %0d does not match FIFO head %0d",
                      LANE_ID, sim_fp_return_seq, sim_fp_seq_q[fp_own_rd_q]);
      assert (fp_own_cnt_q == (FP_OWN_W+1)'(sim_fp_launch_seq - sim_fp_return_seq))
        else $error("sxrv_lane %0d: owner FIFO occupancy %0d != launches %0d - returns %0d",
                    LANE_ID, fp_own_cnt_q, sim_fp_launch_seq, sim_fp_return_seq);
      // Flush. The macro's flush_i is the same net as the lane's, so its vld_q shift register
      // is cleared on the kill edge along with the owner FIFO. In the cycle after a flush there
      // is no owner, no macro result and no result delivered to either consumer.
      if (sim_fp_flush_q) begin
        assert (fp_own_cnt_q == '0)
          else $error("sxrv_lane %0d: owner FIFO not empty after flush", LANE_ID);
        assert (fp_own_wr_q == fp_own_rd_q)
          else $error("sxrv_lane %0d: owner FIFO pointers differ after flush", LANE_ID);
        assert (!fp_macro_valid_o)
          else $error("sxrv_lane %0d: macro result survived flush", LANE_ID);
        assert (!fp_valid_o && !sfu_fp_valid_res)
          else $error("sxrv_lane %0d: result delivered after flush", LANE_ID);
      end
      // In the flush cycle itself the raw macro valid_o / FIFO head may still be the pre-flush
      // launch (the kill is applied to the state at the clock edge), but no write or accept
      // reaches a consumer: wr0_en, fp_q_pop and sfu_wr_accept are qualified by !flush_i and
      // every state update has its flush branch first. Assert that effect, not the pulse.
      if (flush_i) begin
        assert (!wr0_en)
          else $error("sxrv_lane %0d: lane write in flush cycle", LANE_ID);
        assert (!sfu_wr_accept)
          else $error("sxrv_lane %0d: SFU write accept in flush cycle", LANE_ID);
        assert (!fp_head_write)
          else $error("sxrv_lane %0d: FP queue pop in flush cycle", LANE_ID);
      end
    end
  end
`endif
  // synopsys translate_on

endmodule

`endif
