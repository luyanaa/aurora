// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Special-function unit (FU_SFU): VIQ dispatch, legality/configuration checks,
// per-lane element partition, completion aggregation, flags and kill, plus the
// Path-B resident-table directory and its external descriptor fetch.
//
// One operation is in flight at a time.  Arithmetic and tbl_sel accept only
// OP_VSFU under SEW=32 with vm=1 and a supported sub-operation; non-conversion
// primitives and FP8 conversions run one destination-register pass at a time,
// so LMUL=2/4/8 and fractional LMUL execute as multi-pass groups over the
// renamed register group (conversions have distinct source/destination group
// sizes derived from the wide vtype SEW and the FP8 EEW=8).  All other encodings complete with a precise
// illegal-instruction fault (cause 2, tval = instruction word) without touching
// the lanes.  The Path-B tbl_load operation fetches one 64-bit descriptor word
// from memory over the backend's shared AXI master (a single 64-byte beat at a
// 64-byte-aligned rs1 address), validates it and binds a resident slot;
// descriptor/bus errors complete precisely (cause 2 for a malformed descriptor,
// cause 5 for a read error).  A kill drops the in-flight operation and waits for
// the lanes to clear (the backend-wide flush also clears each lane's state).
// The mask prefetch holds a granted drain window pending until its beat is
// actually captured (it never advances past an uncaptured window), and a kill
// with an outstanding descriptor read keeps the AXI read master busy until the
// orphaned beat has been drained.

`ifndef SXRV_SFU_SV
`define SXRV_SFU_SV

module sxrv_sfu #(
    parameter int unsigned N_LANES = sxrv_pkg::SIM_LANES,
    parameter int unsigned ELEMS   = sxrv_pkg::ELEMS_PER_LANE,
    parameter sxrv_sfu_pkg::sfu_impl_e SFU_MODE = sxrv_sfu_pkg::SFU_IMPL_PWL
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    input  logic                    flush_i,
    // Dispatch from the backend port router (FU_SFU)
    input  logic                    disp_valid_i,
    output logic                    disp_ready_o,
    input  sxrv_pkg::disp_req_t     disp_req_i,
    output logic                    done_valid_o,
    output sxrv_pkg::done_t         done_o,
    output logic                    busy_o,
    // Registered classification of the operation in flight: high only while a
    // FP8 conversion owns the VFU engine channel.  The backend uses this to keep
    // conversion serialised against cross-lane VFU engines without forming a
    // combinational path through the request decode.
    output logic                    busy_cvt_o,
    // Lane sideband routed through the lane array container
    output logic                    lane_start_o,
    output sxrv_sfu_pkg::sfu_op_e   lane_op_o,
    output logic [N_LANES-1:0][$clog2(2*ELEMS+1)-1:0] lane_elems_o,
    output logic                    lane_vta_o,
    output logic                    lane_vma_o,
    output logic [N_LANES-1:0][$clog2(2*ELEMS+1)-1:0] lane_vstart_o,
    output logic [N_LANES-1:0][2*ELEMS-1:0] lane_mask_o,
    output logic [32*N_LANES*ELEMS-1:0] lane_mask_bits_o,
    output logic                        lane_mask_en_o,
    output logic [15:0]                 lane_vstart_g_o,
    output logic [sxrv_pkg::PR_BITS-1:0] lane_src_o,
    output sxrv_pkg::pr_group_t          lane_src_g_o,
    output logic [2:0]                   lane_pass_o,
    output logic [sxrv_pkg::PR_BITS-1:0] lane_dst_o,
    output logic [sxrv_pkg::PR_BITS-1:0] lane_acc_o,
    output logic [63:0]                 lane_vl_o,
    output logic                        lane_altfmt_o,
    output logic [31:0]                 lane_scalar_o,
    input  logic [N_LANES-1:0]      lane_busy_i,
    input  logic [N_LANES-1:0]      lane_done_i,
    input  logic [N_LANES-1:0][4:0] lane_flags_i,
    input  logic [4:0]              cvt_flags_i,
    output logic [31:0]             perf_done_o,
    // Attribution: cycles an SFU operation is held in flight (waiting for its lanes,
    // mask prefetch, or pass completion).
    output logic [31:0]             perf_wait_cycles_o,
    // Mask prefetch through the shared lane drain window port.
    output logic                    mk_busy_o,
    output logic [N_LANES-1:0]      mk_drain_en_o,
    output logic [N_LANES-1:0][$clog2(sxrv_pkg::VRF_REGS)-1:0] mk_drain_reg_o,
    output logic [N_LANES-1:0][$clog2(ELEMS)-1:0] mk_drain_elem_o,
    input  logic                    mk_drain_gnt_i,
    input  logic [N_LANES-1:0]      drain_valid_i,
    input  logic [N_LANES-1:0][sxrv_pkg::VRF_FILL_GRANS*sxrv_pkg::ELEN_BITS-1:0] drain_data_i,
    // Mask-cache client port group: the one-entry cache lives in the backend and this is
    // the SFU's side, wired to cache port 1.  The mask view is fixed at the SEW-32 packing,
    // so the tag is always (pr_mask, 2'd1).
    output logic [sxrv_pkg::PR_BITS-1:0]        mc_req_pr_o,
    output logic [1:0]                          mc_req_epg_o,
    input  logic                                mc_hit_i,
    input  logic [N_LANES*2*ELEMS-1:0]          mc_data_i,
    output logic                                mc_fill_valid_o,
    output logic [sxrv_pkg::PR_BITS-1:0]        mc_fill_pr_o,
    output logic [1:0]                          mc_fill_epg_o,
    output logic [N_LANES*2*ELEMS-1:0]          mc_fill_data_o,
    // External table-load descriptor fetch (single AXI read beat; the low 64
    // bits of the 64-byte beat carry the descriptor word).  The backend muxes
    // this onto its shared AXI4 read master while tbl_busy_o is high.
    output logic                    tbl_busy_o,
    output logic                    desc_arvalid_o,
    input  logic                    desc_arready_i,
    output logic [31:0]             desc_araddr_o,
    input  logic                    desc_rvalid_i,
    input  logic [63:0]             desc_rdata_i,
    input  logic [1:0]              desc_rresp_i,
    input  logic                    desc_rlast_i,
    output logic                    desc_rready_o
);

  import sxrv_sfu_pkg::*;

  localparam int unsigned CW = $clog2(2*ELEMS + 1);
  localparam int unsigned REG_W_L  = $clog2(sxrv_pkg::VRF_REGS);
  localparam int unsigned ELEM_W_L = $clog2(ELEMS);
  localparam int unsigned LANE_W_L = (N_LANES > 1) ? $clog2(N_LANES) : 1;
  localparam int unsigned PASS_MASK_BITS  = N_LANES * 2 * ELEMS;
  localparam int unsigned PASS_MASK_WORDS = (PASS_MASK_BITS + 63) / 64;
  localparam int unsigned SFU_MASK_BITS   = 16 * PASS_MASK_BITS;
  localparam int unsigned SFU_MASK_WORDS  = (SFU_MASK_BITS + 63) / 64;
  localparam int unsigned SFU_MASK_PAD    = SFU_MASK_WORDS * 64;
  localparam int unsigned MK_W            = $clog2(SFU_MASK_WORDS + 1);
  localparam int unsigned MK_EPB          = sxrv_pkg::VRF_FILL_GRANS;
  localparam int unsigned CVT_REG_BYTES   = N_LANES * ELEMS * (sxrv_pkg::ELEN_BITS / 8);

  logic             busy_q;
  logic             noop_q;
  logic [sxrv_pkg::IDX_W-1:0] idx_q;
  logic [sxrv_pkg::XID_W-1:0] xid_q;
  logic [31:0]      instr_q;
  logic             fault_q;
  logic [N_LANES-1:0] lane_pending_q;
  logic [31:0]      perf_q;
  logic [31:0]      wait_cycles_q;
  sfu_op_e          op_q;
  logic [63:0]      vl_q;
  logic [63:0]      vtype_q;
  logic             vta_q;
  logic             altfmt_q;
  logic [31:0]      scalar_q;
  logic [sxrv_pkg::PR_BITS-1:0] src_q, dst_q, acc_q;
  logic [2:0] pass_q, last_pass_q;
  logic       restart_q;
  sxrv_pkg::pr_group_t grp_src_q, grp_dst_q, grp_old_q;
  logic [4:0] acc_flags_q;
  logic       lmul_valid_f;
  logic [3:0] lmul_regs_f;
  logic [3:0] lmul_regs_q;
  logic [3:0] conv_narrow_regs_f;
  logic [3:0] dst_regs_f;
  logic       is_cvt_sel;
  sfu_op_e    op_sel;
  logic [2:0] cvt_wout_c;
  int unsigned cvt_epr_c;
  logic [63:0] cvt_vl_cur_c, cvt_local_vl_c;
  logic [15:0] vstart_q;
  logic       vma_q;
  logic       mask_en_q;
  logic       sfu_start_next;
  // Mask prefetch state (flat packed v0 bit vector, one bit per global element).
  logic [SFU_MASK_PAD-1:0] mask_bits_q;
  logic [REG_W_L-1:0]      mask_reg_q;
  logic [sxrv_pkg::PR_BITS-1:0] mask_pr_full_q;
  logic                    mask_from_cache_q;
  logic                    mask_fetch_q;
  logic [MK_W-1:0]         mk_cnt_q, mk_word_q, mk_words_c;
  logic [MK_W-1:0]         mk_words_disp_c;
  logic                    cache_hit_now, cache_fill_valid_c;
  logic [PASS_MASK_BITS-1:0] cache_fill_data_c;
  logic                    mk_cap_q;
  logic [LANE_W_L-1:0]     mk_cap_lane_q;
  logic                    mk_capture_now;
  logic [MK_W-1:0]         mk_req_idx_c;
  logic [LANE_W_L-1:0]     mk_req_lane_c;
  logic                    mk_done;
  logic                    accept_masked_start, masked_start_now;
  logic                    mask_en_now_c;
  logic [PASS_MASK_BITS-1:0] pass_mask_c;
  logic [N_LANES-1:0][2*ELEMS-1:0] lane_mask_c;
  logic [N_LANES-1:0][2*ELEMS-1:0] lane_mask_all;
  logic [N_LANES-1:0][ELEMS-1:0]   lane_mask_gran;
  logic [N_LANES-1:0][2*ELEMS-1:0] lane_mask_o_int;
  logic unused_sfu_mask;

  // Resident-table directory (Path B only).  Slots 0..15 hold one of the 12
  // built-in coefficient tables.  tbl_load fetches an external descriptor word
  // from memory (rs1 is a 64-byte-aligned address) and binds its slot/table id;
  // tbl_sel activates a loaded slot from rs1[3:0].  The descriptor address is
  // retained per slot as metadata for the future coefficient-data transfer.
  logic [15:0][3:0]  tbl_slot_q;
  logic [15:0]       tbl_loaded_q;
  logic [3:0]        tbl_sel_q;
  logic [15:0][31:0] tbl_desc_addr_q;

  // External descriptor fetch state: IDLE -> AR -> R -> IDLE, plus DRAIN when a
  // kill arrives with an accepted read still outstanding (the orphaned beat must
  // be consumed before the shared read master may be handed back).
  localparam logic [1:0] TBL_IDLE  = 2'd0;
  localparam logic [1:0] TBL_AR    = 2'd1;
  localparam logic [1:0] TBL_R     = 2'd2;
  localparam logic [1:0] TBL_DRAIN = 2'd3;
  logic [1:0]        tbl_state_q;
  logic [31:0]       desc_addr_q;
  logic [3:0]        fault_cause_q;

  logic             accept;
  sfu_op_e          op_f;
  logic             legal_f;
  logic             sew_ok, lmul_ok, vm_ok, op_ok, mode_ok, tbl_desc_ok;
  logic             is_cvt_f, cvt_vs1_ok, cvt_cap_ok;
  logic [63:0]      cvt_cap;
  logic             is_tbl_admin_f;
  logic [3:0]       desc_slot_f, desc_tbl_f;
  logic             desc_ok_f;
  logic [N_LANES-1:0] done_now_vec;
  logic             fault_now;
  logic             all_done_now;
  logic [4:0]       flags_all;

  // Ready only when no operation and no lane is in flight; this also keeps a
  // faulting encoding from racing the previous operation's lane drain.
  assign disp_ready_o = !flush_i && !busy_q && (tbl_state_q == TBL_IDLE) &&
                        !(|lane_busy_i) && !mask_fetch_q;
  assign accept       = disp_valid_i && disp_ready_o;

  assign op_f      = sfu_op_from_instr(disp_req_i.instr);
  assign is_cvt_f  = sfu_op_is_cvt(op_f);
  // SEW legality.  Regular SFU primitives are SEW=32 only.  Conversion
  // instructions always describe the WIDE side in vtype: widening uses the
  // output width, narrowing uses the input width (16 for f16/bf16, 32 for f32).
  // vtype[8] is reinterpreted as the FP8 variant select (E5M2) for conversions.
  always_comb begin
    if (!is_cvt_f) begin
      sew_ok = (disp_req_i.vtype[5:3] == 3'b010); // SEW=32
    end else begin
      case (op_f)
        SFU_CVTW_F16, SFU_CVTW_BF16,
        SFU_CVTN_F16, SFU_CVTN_BF16:
          sew_ok = (disp_req_i.vtype[5:3] == 3'b001); // SEW=16
        default: // CVTW_F32, CVTN_F32
          sew_ok = (disp_req_i.vtype[5:3] == 3'b010); // SEW=32
      endcase
    end
  end
  assign lmul_valid_f = (sxrv_pkg::sxrv_vtype_lmul8(disp_req_i.vtype) != 7'd0);
  assign lmul_regs_f  = sxrv_pkg::sxrv_vtype_lmul_regs(disp_req_i.vtype);
  // All supported SFU operations, including the custom-2 FP8 conversion group,
  // execute over the full legal LMUL range; the sequencer has already applied the
  // per-width register-group alignment/range/overlap rules, and the conversion
  // pass loop below selects one destination register at a time.
  assign lmul_ok   = lmul_valid_f;
  // Arithmetic primitives and FP8 conversions accept masked and unmasked forms;
  // the table-directory operations keep the unmasked-only gate.
  assign vm_ok     = is_tbl_admin_f ? disp_req_i.instr[25] : 1'b1;
  assign cvt_vs1_ok = (disp_req_i.instr[19:15] == 5'd0);
  // Capacity of the conversion vector at the wide side is the architectural
  // VLMAX for this vtype; a direct sideband vl beyond it is refused precisely.
  always_comb begin
    cvt_cap = sxrv_pkg::sxrv_vtype_vlmax(disp_req_i.vtype,
                                         N_LANES * ELEMS * sxrv_pkg::ELEN_BITS);
    cvt_cap_ok = (disp_req_i.vl <= cvt_cap);
  end
  // Destination register count for the pass loop.  Non-conversion SFU
  // primitives use the LMUL group; FP8 widening has the wide destination group
  // at LMUL and FP8 narrowing has the narrow destination group at EMUL=LMUL*8/SEW.
  assign conv_narrow_regs_f = sxrv_pkg::sxrv_vtype_emul_regs(disp_req_i.vtype, 8);
  always_comb begin
    dst_regs_f = lmul_regs_f;
    if (is_cvt_f && !sxrv_pkg::sxrv_is_fp8cvt_widen(disp_req_i.instr))
      dst_regs_f = (conv_narrow_regs_f == 4'd0) ? 4'd1 : conv_narrow_regs_f;
    if (dst_regs_f == 4'd0) dst_regs_f = 4'd1;
  end
  assign is_tbl_admin_f = sfu_op_is_tbl_admin(op_f);
  assign op_ok     = sfu_op_supported(op_f) || is_tbl_admin_f;
  assign mode_ok   = !is_tbl_admin_f || (SFU_MODE == SFU_IMPL_PWL);
  always_comb begin
    tbl_desc_ok = 1'b1;
    if (op_f == SFU_TBL_LOAD) begin
      // rs1 is the 64-byte-aligned memory address of the external descriptor word.
      tbl_desc_ok = (disp_req_i.rs1[5:0] == 6'd0);
    end else if (op_f == SFU_TBL_SEL) begin
      tbl_desc_ok = tbl_loaded_q[disp_req_i.rs1[3:0]];
    end
  end
  always_comb begin
    desc_slot_f = desc_rdata_i[23:20];
    desc_tbl_f  = desc_rdata_i[19:16];
    desc_ok_f   = (desc_rdata_i[63:32] == SFU_TBL_DESC_MAGIC) &&
                  (desc_rdata_i[31:24] == SFU_TBL_DESC_VERSION) &&
                  (desc_rdata_i[15:0]  == 16'h0) &&
                  (desc_tbl_f <= 4'd11);
  end
  assign legal_f   = (disp_req_i.op == sxrv_pkg::OP_VSFU) && sew_ok && lmul_ok &&
                     vm_ok && op_ok && mode_ok && tbl_desc_ok && !disp_req_i.vtype[63] &&
                     (!is_cvt_f || (cvt_vs1_ok && cvt_cap_ok)) &&
                     // A masked vector destination may not overlap the mask register v0.
                     !(disp_req_i.uses_mask && (disp_req_i.instr[11:7] == 5'd0));

  // Per-lane element counts: lane L owns elements [L*2*ELEMS, (L+1)*2*ELEMS)
  // at SEW 32 within the current architectural-register pass, clamped by vl.
  // All lanes start even with zero work so the destination's readiness lifetime
  // begins and ends uniformly.
  logic [3:0] pass_sel_c;
  always_comb begin
    int unsigned cap;
    int unsigned pass_base;
    int unsigned base;
    int unsigned left;
    int unsigned vleft;
    logic [63:0] vl_cur;
    logic [15:0] vstart_cur;
    cap = 2 * ELEMS;
    pass_sel_c = accept ? 4'd0 : 4'(pass_q);
    vl_cur = accept ? disp_req_i.vl : vl_q;
    vstart_cur = accept ? disp_req_i.vstart : vstart_q;
    pass_base = int'(pass_sel_c) * N_LANES * cap;
    for (int unsigned l = 0; l < N_LANES; l++) begin
      base = pass_base + l * cap;
      if (vl_cur > 64'(base)) begin
        left = int'(vl_cur[31:0]) - base;
      end else begin
        left = 0;
      end
      lane_elems_o[l] = (left > cap) ? CW'(cap) : CW'(left);
      if (int'(vstart_cur) > base) begin
        vleft = int'(vstart_cur) - base;
      end else begin
        vleft = 0;
      end
      lane_vstart_o[l] = (vleft > cap) ? CW'(cap) : CW'(vleft);
    end
  end

  // Lane controls are the accepted request on the start cycle and the latched
  // copy for the rest of the operation.  The lanes themselves latch these on
  // start, so this is mostly a matter of keeping the wires well-defined while
  // the backend offers the next operation on the dispatch port.
  assign sfu_start_next = busy_q && !fault_q && restart_q && !(|lane_busy_i) &&
                          (tbl_state_q == TBL_IDLE) && !flush_i && !mask_fetch_q;
  assign op_sel      = accept ? op_f : op_q;
  assign is_cvt_sel  = sfu_op_is_cvt(op_sel);
  // For a conversion pass, the engine works on the element slice whose output
  // lands in the current destination register: epr = register bytes / output
  // element width bytes.  Pass local vl clamps the global vl into that slice.
  always_comb begin
    logic [63:0] base, rem;
    case (op_sel)
      SFU_CVTW_F16, SFU_CVTW_BF16: cvt_wout_c = 3'd2;
      SFU_CVTW_F32:                cvt_wout_c = 3'd4;
      default:                     cvt_wout_c = 3'd1;  // narrowing output is one FP8 byte
    endcase
    cvt_epr_c = CVT_REG_BYTES / int'(cvt_wout_c);
    cvt_vl_cur_c = accept ? disp_req_i.vl : vl_q;
    base = 64'(int'(pass_sel_c)) * 64'(cvt_epr_c);
    rem  = (cvt_vl_cur_c > base) ? (cvt_vl_cur_c - base) : 64'd0;
    cvt_local_vl_c = (rem > 64'(cvt_epr_c)) ? 64'(cvt_epr_c) : rem;
  end
  assign lane_start_o = (accept && legal_f && disp_req_i.writes_vreg &&
                         !disp_req_i.uses_mask) ||
                        masked_start_now || sfu_start_next;
  assign lane_op_o    = accept ? op_f : op_q;
  assign lane_vta_o   = accept ? disp_req_i.vtype[6] : vta_q;
  assign lane_src_o   = accept ? disp_req_i.pr_src2_g.r[0] : grp_src_q.r[pass_sel_c];
  assign lane_src_g_o = accept ? disp_req_i.pr_src2_g : grp_src_q;
  assign lane_pass_o  = 3'(pass_sel_c);
  assign lane_dst_o   = accept ? disp_req_i.pr_dst_g.r[0] : grp_dst_q.r[pass_sel_c];
  assign lane_acc_o   = accept ? disp_req_i.pr_old_g.r[0] : grp_old_q.r[pass_sel_c];
  assign lane_vl_o     = is_cvt_sel ? cvt_local_vl_c :
                         (accept ? disp_req_i.vl : vl_q);
  assign lane_vstart_g_o = accept ? disp_req_i.vstart : vstart_q;
  assign lane_altfmt_o = accept ? disp_req_i.vtype[8] : altfmt_q;
  assign lane_scalar_o = accept ? disp_req_i.rs1[31:0] : scalar_q;
  assign lane_vma_o    = accept ? disp_req_i.vtype[7] : vma_q;

  // Mask prefetch: full packed v0 bit vector for the LMUL group, fetched a
  // window at a time through the shared lane drain port before pass 0 starts.
  always_comb begin
    int unsigned bits;
    if (sfu_op_is_cvt(op_q))
      bits = int'(sxrv_pkg::sxrv_vtype_vlmax(vtype_q,
                                              N_LANES * ELEMS * sxrv_pkg::ELEN_BITS));
    else
      bits = int'(lmul_regs_q) * PASS_MASK_BITS;
    mk_words_c = MK_W'((bits + 63) / 64);
    if (mk_words_c == '0) mk_words_c = MK_W'(1);
  end
  // Mask-cache lookup: the SFU's mask view is the SEW-32 packing, so the tag is
  // always (pr_mask, 2'd1).  The cache is usable only when the operation needs
  // a single PASS_MASK_BITS pass (LMUL==1 and, for a conversion whose wide SEW
  // needs a wider mask, at most one pass of bits).  The lookup is combinational
  // at dispatch; a hit latches the cached bits and sets the word counter to the
  // new operation's end so the existing masked_start path fires next cycle.
  always_comb begin
    int unsigned bits_d;
    if (sfu_op_is_cvt(op_f))
      bits_d = int'(sxrv_pkg::sxrv_vtype_vlmax(disp_req_i.vtype,
                                               N_LANES * ELEMS * sxrv_pkg::ELEN_BITS));
    else
      bits_d = int'(lmul_regs_f) * PASS_MASK_BITS;
    mk_words_disp_c = MK_W'((bits_d + 63) / 64);
    if (mk_words_disp_c == '0) mk_words_disp_c = MK_W'(1);
  end
  assign cache_hit_now = accept_masked_start && (lmul_regs_f == 4'd1) &&
                         (int'(mk_words_disp_c) <= int'(PASS_MASK_WORDS)) &&
                         mc_hit_i;
  assign cache_fill_valid_c = mk_done && !mask_from_cache_q && !fault_q && !flush_i &&
                              (lmul_regs_q == 4'd1) &&
                              (int'(mk_words_c) <= int'(PASS_MASK_WORDS));
  assign cache_fill_data_c  = mask_bits_q[PASS_MASK_BITS-1:0];

  assign mc_req_pr_o     = disp_req_i.pr_mask;
  assign mc_req_epg_o    = 2'd1;
  assign mc_fill_valid_o = cache_fill_valid_c;
  assign mc_fill_pr_o    = mask_pr_full_q;
  assign mc_fill_epg_o   = 2'd1;
  assign mc_fill_data_o  = cache_fill_data_c;

  // A granted window is captured whenever its beat actually arrives.  The old
  // prefetch advanced mk_cnt_q on the grant and captured only in the single
  // cycle after it, clearing mk_cap_q unconditionally on the next cycle: if
  // drain_valid did not assert in that exact cycle the window was silently
  // dropped and the mask became all-zero/all-one with no retry.  Here mk_cnt_q
  // stays on the window until its beat is captured (it only advances on
  // mk_capture_now), mk_cap_q holds the pending window's metadata across a
  // delayed beat, and the following window may be requested in the same cycle
  // that the pending beat is captured without overwriting either.
  always_comb begin
    logic [MK_W-1:0] next_idx;
    logic [LANE_W_L-1:0] req_lane;
    logic [ELEM_W_L-1:0] req_elem;
    mk_capture_now = mk_cap_q && drain_valid_i[mk_cap_lane_q];
    next_idx = mk_cnt_q;
    if (mk_cap_q && mk_capture_now) begin
      if ((int'(mk_cnt_q) + MK_EPB) >= int'(mk_words_c))
        next_idx = mk_words_c;
      else
        next_idx = MK_W'(int'(mk_cnt_q) + MK_EPB);
    end
    mk_req_idx_c = next_idx;
    req_lane = LANE_W_L'(int'(next_idx) / ELEMS);
    req_elem = ELEM_W_L'(int'(next_idx) % ELEMS);
    mk_req_lane_c = req_lane;
    mk_drain_en_o   = '0;
    mk_drain_reg_o  = '0;
    mk_drain_elem_o = '0;
    if (mask_fetch_q && (!mk_cap_q || mk_capture_now) &&
        (int'(next_idx) < int'(mk_words_c)) &&
        (int'(req_lane) < int'(N_LANES))) begin
      mk_drain_en_o[req_lane]   = 1'b1;
      mk_drain_reg_o[req_lane]  = mask_reg_q;
      mk_drain_elem_o[req_lane] = req_elem;
    end
  end
  assign mk_busy_o = mask_fetch_q && !mask_from_cache_q;
  assign mk_done   = mask_fetch_q && (mk_cnt_q >= mk_words_c) && !mk_cap_q;
  assign accept_masked_start = accept && legal_f && disp_req_i.writes_vreg &&
                               disp_req_i.uses_mask;
  assign masked_start_now = mask_fetch_q && mk_done && !fault_q && !flush_i;
  assign mask_en_now_c = accept ? disp_req_i.uses_mask : mask_en_q;

  always_comb begin
    pass_mask_c = '0;
    for (int unsigned b = 0; b < PASS_MASK_BITS; b++) begin
      automatic int unsigned idx = int'(pass_sel_c) * PASS_MASK_BITS + b;
      if (idx < SFU_MASK_BITS) pass_mask_c[b] = mask_bits_q[idx];
    end
  end
  sxrv_mask_unit #(
      .LANES    (N_LANES),
      .ELEMS    (ELEMS),
      .ELEM_BITS(sxrv_pkg::ELEN_BITS),
      .MAX_EPG  (2),
      .MASK_BITS(PASS_MASK_BITS),
      .MASK_WORDS((PASS_MASK_BITS + 63) / 64)
  ) i_sfu_mask (
      .packed_i    (pass_mask_c),
      .epg_shift_i (2'd1),
      .sew32_i     (1'b0),
      .elem_o      (lane_mask_c),
      .elem_all_o  (lane_mask_all),
      .gran_o      (lane_mask_gran)
  );
  assign unused_sfu_mask = ^{lane_mask_all, lane_mask_gran};
  always_comb begin
    for (int unsigned l = 0; l < N_LANES; l++)
      lane_mask_o_int[l] = mask_en_now_c ? lane_mask_c[l] : {2*ELEMS{1'b1}};
  end
  assign lane_mask_o = lane_mask_o_int;
  assign lane_mask_bits_o = mask_bits_q[32*N_LANES*ELEMS-1:0];
  assign lane_mask_en_o   = mask_en_now_c;

  always_comb begin
    done_now_vec = lane_pending_q & ~lane_done_i;
    fault_now    = busy_q && fault_q;
    all_done_now = busy_q && !fault_q && !restart_q && !mask_fetch_q &&
                   (done_now_vec == '0) && (tbl_state_q == TBL_IDLE);
    flags_all    = '0;
    if (sfu_op_is_cvt(op_q)) begin
      // The conversion engine reports the element flags directly; the lane
      // SFU engines did not run and still hold the previous operation's word.
      flags_all = cvt_flags_i;
    end else begin
      for (int unsigned l = 0; l < N_LANES; l++)
        flags_all = flags_all | lane_flags_i[l];
    end
  end

  assign busy_o = busy_q || (|lane_busy_i) || (tbl_state_q != TBL_IDLE) || mask_fetch_q;
  assign busy_cvt_o = busy_q && sfu_op_is_cvt(op_q);

  // External descriptor fetch port: a single 64-byte AXI beat at desc_addr_q;
  // the descriptor word is in the low 64 bits of the returned beat.  TBL_DRAIN
  // keeps desc_rready asserted unconditionally (even under a held flush) so the
  // orphaned beat of a killed read is always consumed while tbl_busy_o keeps the
  // backend's AXI mux pointed at the SFU; without this the beat returns with no
  // owner and strands the shared read channel.
  assign tbl_busy_o    = (tbl_state_q != TBL_IDLE);
  assign desc_arvalid_o = (tbl_state_q == TBL_AR) && !flush_i;
  assign desc_araddr_o  = desc_addr_q;
  assign desc_rready_o  = ((tbl_state_q == TBL_R) && !flush_i) ||
                          (tbl_state_q == TBL_DRAIN);

  // Descriptor fetch FSM.  A kill while TBL_R has an accepted AR outstanding so
  // the returning beat cannot simply be abandoned: the FSM enters TBL_DRAIN
  // (holding tbl_busy_o and the shared read master) until the beat handshakes,
  // and only then returns to IDLE.  TBL_AR has not been accepted yet (arvalid
  // is gated off in the kill cycle), so a kill there has no beat to drain and
  // returns immediately.  AR is never re-issued after a kill.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      tbl_state_q <= TBL_IDLE;
    end else begin
      case (tbl_state_q)
        TBL_IDLE: begin
          if (accept && legal_f && (op_f == SFU_TBL_LOAD))
            tbl_state_q <= TBL_AR;
        end
        TBL_AR: begin
          if (flush_i)
            tbl_state_q <= TBL_IDLE;
          else if (desc_arready_i)
            tbl_state_q <= TBL_R;
        end
        TBL_R: begin
          if (flush_i)
            tbl_state_q <= TBL_DRAIN;
          else if (desc_rvalid_i && desc_rready_o)
            tbl_state_q <= TBL_IDLE;
        end
        TBL_DRAIN: begin
          if (desc_rvalid_i && desc_rready_o)
            tbl_state_q <= TBL_IDLE;
        end
        default: tbl_state_q <= TBL_IDLE;
      endcase
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      busy_q         <= 1'b0;
      noop_q         <= 1'b0;
      idx_q          <= '0;
      xid_q          <= '0;
      instr_q        <= '0;
      fault_q        <= 1'b0;
      lane_pending_q <= '0;
      done_valid_o   <= 1'b0;
      done_o         <= '0;
      perf_q         <= '0;
      wait_cycles_q  <= '0;
      op_q           <= SFU_NONE;
      vl_q           <= '0;
      vtype_q        <= '0;
      vta_q          <= 1'b0;
      altfmt_q       <= 1'b0;
      scalar_q       <= '0;
      src_q          <= '0;
      dst_q          <= '0;
      acc_q          <= '0;
      pass_q         <= 3'd0;
      last_pass_q    <= 3'd0;
      restart_q      <= 1'b0;
      grp_src_q      <= '0;
      grp_dst_q      <= '0;
      grp_old_q      <= '0;
      acc_flags_q    <= '0;
      tbl_slot_q     <= '0;
      tbl_loaded_q   <= '0;
      tbl_sel_q      <= '0;
      tbl_desc_addr_q <= '0;
      desc_addr_q    <= '0;
      fault_cause_q  <= 4'd0;
      lmul_regs_q    <= 4'd1;
      vstart_q       <= '0;
      vma_q          <= 1'b0;
      mask_en_q      <= 1'b0;
      mask_bits_q    <= '0;
      mask_reg_q     <= '0;
      mask_pr_full_q <= '0;
      mask_from_cache_q <= 1'b0;
      mask_fetch_q   <= 1'b0;
      mk_cnt_q       <= '0;
      mk_word_q      <= '0;
      mk_cap_q       <= 1'b0;
      mk_cap_lane_q  <= '0;
    end else begin
      done_valid_o <= 1'b0;
      done_o       <= '0;
      if (!flush_i && busy_q) wait_cycles_q <= wait_cycles_q + 32'd1;
      if (flush_i) begin
        busy_q         <= 1'b0;
        noop_q         <= 1'b0;
        fault_q        <= 1'b0;
        lane_pending_q <= '0;
        restart_q      <= 1'b0;
        pass_q         <= 3'd0;
        acc_flags_q    <= '0;
        mask_fetch_q   <= 1'b0;
        mk_cnt_q       <= '0;
        mk_word_q      <= '0;
        mk_cap_q       <= 1'b0;
        mask_en_q      <= 1'b0;
        mask_from_cache_q <= 1'b0;
      end else begin
        // Descriptor read response validation runs independently of the completion
        // FSM; a response validates the descriptor and either binds the slot or
        // latches a precise fault for the following completion cycle.  The fetch
        // state itself is advanced by the dedicated FSM above.
        if (tbl_state_q == TBL_R && desc_rvalid_i && desc_rready_o) begin
          if (desc_rresp_i != 2'b00 || !desc_rlast_i) begin
            fault_q       <= 1'b1;
            fault_cause_q <= 4'd5;
          end else if (desc_ok_f) begin
            tbl_slot_q[desc_slot_f]      <= desc_tbl_f;
            tbl_loaded_q[desc_slot_f]    <= 1'b1;
            tbl_desc_addr_q[desc_slot_f] <= desc_addr_q;
          end else begin
            fault_q       <= 1'b1;
            fault_cause_q <= 4'd2;
          end
        end
        if (accept) begin
          busy_q         <= 1'b1;
          idx_q          <= disp_req_i.idx;
          xid_q          <= disp_req_i.xid;
          instr_q        <= disp_req_i.instr;
          fault_q        <= !legal_f;
          fault_cause_q  <= 4'd2;
          noop_q         <= legal_f && !disp_req_i.writes_vreg &&
                            (op_f != SFU_TBL_LOAD);
          lane_pending_q <= (legal_f && disp_req_i.writes_vreg &&
                             !accept_masked_start) ? {N_LANES{1'b1}} : '0;
          op_q           <= op_f;
          vl_q           <= disp_req_i.vl;
          vtype_q        <= disp_req_i.vtype;
          vta_q          <= disp_req_i.vtype[6];
          vma_q          <= disp_req_i.vtype[7];
          altfmt_q       <= disp_req_i.vtype[8];
          scalar_q       <= disp_req_i.rs1[31:0];
          lmul_regs_q    <= lmul_regs_f;
          vstart_q       <= disp_req_i.vstart;
          mask_en_q      <= disp_req_i.uses_mask;
          mask_reg_q     <= REG_W_L'(disp_req_i.pr_mask);
          mask_pr_full_q <= disp_req_i.pr_mask;
          mask_from_cache_q <= cache_hit_now;
          if (cache_hit_now) begin
            mask_bits_q <= {{(SFU_MASK_PAD-PASS_MASK_BITS){1'b0}}, mc_data_i};
            mk_cnt_q    <= mk_words_disp_c;
          end else begin
            mask_bits_q <= '0;
            mk_cnt_q    <= '0;
          end
          mask_fetch_q   <= accept_masked_start;
          mk_word_q      <= '0;
          mk_cap_q       <= 1'b0;
          mk_cap_lane_q  <= '0;
          src_q          <= disp_req_i.pr_src2_g.r[0];
          dst_q          <= disp_req_i.pr_dst_g.r[0];
          acc_q          <= disp_req_i.pr_old_g.r[0];
          pass_q         <= 3'd0;
          last_pass_q    <= (legal_f && disp_req_i.writes_vreg &&
                             (dst_regs_f > 4'd1))
                            ? 3'(dst_regs_f - 4'd1) : 3'd0;
          restart_q      <= 1'b0;
          acc_flags_q    <= '0;
          grp_src_q      <= disp_req_i.pr_src2_g;
          grp_dst_q      <= disp_req_i.pr_dst_g;
          grp_old_q      <= disp_req_i.pr_old_g;
          if (legal_f && (op_f == SFU_TBL_LOAD)) begin
            desc_addr_q <= disp_req_i.rs1[31:0];
          end else if (legal_f && (op_f == SFU_TBL_SEL)) begin
            tbl_sel_q <= disp_req_i.rs1[3:0];
          end
        end else if (busy_q) begin
          if (fault_now) begin
            busy_q       <= 1'b0;
            noop_q       <= 1'b0;
            done_valid_o <= 1'b1;
            done_o.idx   <= idx_q;
            done_o.xid   <= xid_q;
            done_o.data  <= '0;
            done_o.fault <= 1'b1;
            done_o.cause <= fault_cause_q;
            done_o.tval  <= {32'h0, instr_q};
            done_o.flags <= 5'd0;
            perf_q       <= perf_q + 32'd1;
            restart_q    <= 1'b0;
            pass_q       <= 3'd0;
            acc_flags_q  <= '0;
          end else if (mask_fetch_q) begin
            if (mk_capture_now) begin
              for (int unsigned w = 0; w < MK_EPB; w++)
                if ((int'(mk_word_q) + int'(w)) < int'(mk_words_c))
                  mask_bits_q[(int'(mk_word_q) + int'(w)) * 64 +: 64] <=
                      drain_data_i[mk_cap_lane_q][w * 64 +: 64];
              if ((int'(mk_cnt_q) + MK_EPB) >= int'(mk_words_c))
                mk_cnt_q <= mk_words_c;
              else
                mk_cnt_q <= MK_W'(int'(mk_cnt_q) + MK_EPB);
            end
            if ((|mk_drain_en_o) && mk_drain_gnt_i) begin
              mk_cap_q      <= 1'b1;
              mk_word_q     <= mk_req_idx_c;
              mk_cap_lane_q <= mk_req_lane_c;
            end else if (mk_capture_now) begin
              mk_cap_q <= 1'b0;
            end
            if (mk_done) begin
              mask_fetch_q   <= 1'b0;
              mk_cap_q       <= 1'b0;
              mask_from_cache_q <= 1'b0;
              lane_pending_q <= {N_LANES{1'b1}};
            end
          end else if (sfu_start_next) begin
            lane_pending_q <= {N_LANES{1'b1}};
            restart_q      <= 1'b0;
          end else if (all_done_now) begin
            if (pass_q < last_pass_q) begin
              pass_q         <= pass_q + 3'd1;
              restart_q      <= 1'b1;
              acc_flags_q    <= acc_flags_q | flags_all;
              lane_pending_q <= '0;
            end else begin
              busy_q       <= 1'b0;
              noop_q       <= 1'b0;
              done_valid_o <= 1'b1;
              done_o.idx   <= idx_q;
              done_o.xid   <= xid_q;
              done_o.data  <= '0;
              done_o.fault <= 1'b0;
              done_o.cause <= 4'd0;
              done_o.tval  <= '0;
              done_o.flags <= noop_q ? 5'd0 : (acc_flags_q | flags_all);
              perf_q       <= perf_q + 32'd1;
              restart_q    <= 1'b0;
              pass_q       <= 3'd0;
            end
          end else begin
            lane_pending_q <= done_now_vec;
          end
        end
      end
    end
  end

  assign perf_done_o = perf_q;
  assign perf_wait_cycles_o = wait_cycles_q;

endmodule

`endif // SXRV_SFU_SV
