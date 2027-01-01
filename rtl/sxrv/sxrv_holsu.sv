// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// HOLSU: the indexed (gather and scatter) vector path, with its own L1 vTLB.
//
// Why this is not the HBLSU. A unit-stride access has one address per lane per burst, so
// the wide path spends its state on bytes: 64 B beats, a buffer that holds a whole burst,
// and no per-element bookkeeping at all. An indexed access has one address per element and
// no locality to exploit: eight useful bytes per transaction, an unrelated page for each,
// and a round-trip latency - not a bandwidth - in the way. The two shapes want opposite
// structures, so this unit keeps a per-lane outstanding queue, one-beat AXI transactions
// and no burst buffer, while the HBLSU keeps its bursts and its beat buffers. The split is
// by access pattern and not by direction, which is decision 2 of reports/00 and the
// argument of reports/03 chapter 6; the MMU consequence is reports/09 section 3.
//
// One element is one transaction. Element i of lane l is vector element l*ELEMS + i, the
// same block interleaving the HBLSU uses, so gather, compute and scatter compose without a
// permutation. The data element width is vtype SEW (8/16/32/64); each element is one AXI4
// transaction with ARLEN = 0, AXSIZE/AWSIZE = log2(SEW/8), INCR.
//
// The narrow-transfer rule. An element-sized transfer at address A occupies the bus byte
// lanes that start at A modulo the bus width, because a bus lane is a fixed address offset
// inside the aligned bus-width window and not a position relative to A. The helpers
// xfer_wstrb/xfer_wdata/xfer_rdata implement one expression of the address for any
// AXI_DATA_W that is a power-of-two multiple of the element, so it stays correct as SEW
// moves between 8 and 64. A scatter's W beat takes its lane from the address already in
// the write queue, so the strobes and the payload cannot disagree with the AW that opened
// the entry. A gather's beat arrives long after its AR, so each lane keeps the bus offset
// of its outstanding transactions in rl_off[]: one entry per credit in ld_out, pushed by the
// AR handshake and retired by the beat. What is deliberately not modelled is a transfer that
// straddles two bus lanes: an address that is not a multiple of the element width is refused
// as an architectural misaligned-address exception (cause 4 for a gather, 6 for a scatter,
// with the virtual address in tval and the faulting element in vstart), so its transfers are
// always aligned and always fit inside one bus lane.
//
// The outstanding bound. OUTSTANDING = 4 elements per lane, so LANES*OUTSTANDING = 16 per
// unit at four lanes, and the per-lane credit is the only thing that has to hold: one
// element in the address stage, one element in the gather beat buffer, and up to
// OUTSTANDING elements in a lane's gather counter or in its scatter write queue. A shared
// pool of credits would need a fair allocator and a head-of-line rule per lane to buy the
// same fairness this per-lane counter gets for free at this size, and the depth is a
// parameter rather than an assumption baked into the arbiter.
//
// The vTLB and the merge. Gather is the one access pattern where a per-element lookup has
// nowhere to hide: a 256-element stride-1 access spans 2 KB and validates with two
// lookups, while 256 gathered elements can touch 256 pages. The answer is not a deeper L2
// TLB but a small L1 vTLB in front of it plus one walk at a time, tagged with the page
// being walked: every lane whose miss is on that page is served by the fill instead of
// asking for its own walk. That single rule is the whole architectural argument, and it is
// the same rule sxrv_l2tlb applies to its three ports. Measured here at four lanes: 128
// elements in one page are one request, 128 elements spread over eight pages are eight, and
// the same two patterns with the page tag removed from the request are eight and 33 - the
// merge is the difference between one walk per page and one walk per stalling cycle. The
// vTLB is TLB_ENTRIES (16) entries, 4 KiB pages, fully associative with one lookup port per
// lane, round-robin victim, holding (vpn, ppn, valid, perms); perms come from WALK_PERMS
// because the walker response carries no permission bits, so a walk never grants more than
// the parameter allows.
//
// What is modelled and what is not. The page-table walker is an interface, not logic: this
// unit drives ptw_req_valid_o/ptw_req_vpn_o and consumes ptw_rsp_valid_i/
// ptw_rsp_ppn_i/ptw_rsp_fault_i, and the testbench answers with a parameterised latency.
// The real walker is CVA6's PTW behind sxrv_l2tlb port 2 (reports/09, boundary B4b); no
// Sv39/Sv48 PTE format, no multi-level walk, no A/D bits and no ASID are modelled here.
// Flush drops the translations as well as the operation, which is what sxrv_l2tlb does
// with the same signal, so an sfence can be built on top of one behaviour and not two.
//
// BYPASS. Phase 1 runs the scalar core physically addressed, so the default parameterisation
// treats every address as physical and skips the TLB entirely: the vTLB, the walker and the
// permission logic are not elaborated at all, and the core integration needs no walker to
// build. The unit's behaviour is identical in the two modes except for translation.
//
// Faults and tval. Two classes share the completion channel and tval means one thing in
// each: a translation or protection fault reports the *virtual byte address* of the element
// whose lookup failed (never the instruction word), while a dispatch whose instruction word
// this unit cannot classify reports the instruction word, matching sxrv_vfu's faulting-lane
// convention. A fault aborts the element stream and the completion is emitted when the unit
// is quiescent: the transactions already issued are still accepted, their responses consumed
// and the stores already queued are issued and retired, because a slave left holding R or W
// data would wedge the next operation. That is the non-precise-at-vector-boundaries behaviour
// reports/04 already claims for this unit, and it is precise about the operation itself -
// done.fault and done.tval describe one instruction, and nothing after it starts.
//
// Encodings. The operation lives in funct6 and the direction in the major opcode, which is
// how sxrv_pkg already encodes F6_VLD/F6_VST: funct3 = 111 with funct6 = F6_VGATHER is a
// gather at OPC_LOAD_FP (0x07) or at OPC_OP_V (0x57), and a scatter at OPC_STORE_FP (0x27).
// vm=0 is decoded as a masked gather/scatter and fetches v0's packed mask before the
// element stream. disp_req_i.op is still cross-checked against sxrv_decode. Register roles
// follow RVV: a gather reads offsets from vs2 (pr_src2) and writes vd (pr_dst group); a
// scatter reads offsets from vs2 and data from vs3, which is the word's [11:7] field and
// reaches the unit as the pr_old_g group, allocating no destination at all.
//
// VRF ports. The fill port is a write port of the file (request plus per-lane grant); the
// drain port is a synchronous read port with one cycle of latency, and drain_valid_o is that
// enable one cycle later, so a consumer never has to guess when the data is there. This unit
// arbitrates neither port against the HBLSU: a core in which both can be live at the same
// time has to own that arbitration, which is why the ports are passed out unchanged.
//
// Address semantics. An indexed element address is X[rs1] + offset[i] - the scalar base
// plus the zero-extended offset element, both 64 bits, no scaling (the offsets are byte
// offsets). The instruction width field selects the index EEW (8/16/32/64) while vtype
// SEW/LMUL selects the data element width and group; with index EEW differing from SEW the
// offset group has EMUL = (EEW/SEW)*LMUL and an offset may live in another physical lane
// than the data element it addresses, so L_A requests the owning port and L_I captures it
// into va_q. va_q freezes the *offset* so that a parked lane re-adds the same base instead
// of adding it twice.
//
// vl, LMUL and masks are obeyed. Block interleaving gives lane l the element
// window [l*ELEMS*EPG, (l+1)*ELEMS*EPG) inside an architectural-register pass, where EPG
// is the elements per 64-bit granule at the current SEW; LMUL=2/4/8 execute one pass per
// register-group member, with base constant and offsets/data/destination coming from the
// matching descriptor member. The pass-local vl cuts each window, and an unmasked element
// is fetched only when it is >= vstart, < vl and (for vm=0) selected by the packed mask
// prefetched across the lanes that hold the group mask. A gather's destination is a renamed
// register, so a completion pass fills unselected elements: old-destination values for
// prestart, masked undisturbed (vma=0) and tail-undisturbed (vta=0), or agnostic ones for
// masked/tail agnostic cases, for every lane of the pass including zero-active lanes. That
// keeps the readiness frontier complete across every group member.

`ifndef SXRV_HOLSU_SV
`define SXRV_HOLSU_SV

module sxrv_holsu #(
    parameter int unsigned LANES       = sxrv_pkg::SIM_LANES,
    parameter int unsigned ELEMS       = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned VRF_REGS    = sxrv_pkg::VRF_REGS,
    parameter int unsigned AXI_DATA_W  = 512,
    // Width of one element, and therefore of the byte lane a narrow transfer selects, the
    // AXSIZE field and the width of the fill/drain path. The gather address arithmetic is
    // independent of it.
    parameter int unsigned ELEM_BITS   = sxrv_pkg::ELEN_BITS,
    parameter int unsigned AXI_ID_W    = 4,
    parameter int unsigned OUTSTANDING = 4,
    parameter bit          BYPASS      = 1'b1,
    parameter int unsigned TLB_ENTRIES = 16,
    parameter int unsigned VPN_W       = 52,
    parameter int unsigned PPN_W       = 44,
    parameter logic [2:0]  WALK_PERMS  = 3'b011
) (
    input  logic clk_i,
    input  logic rst_ni,
    input  logic flush_i,
    // Store commit: a scatter may only put bytes on the bus when the sequencer says its instruction is
    // the oldest in the queue (see sxrv_hblsu's note; the rule is the same and the reason is the same).
    input  logic        st_commit_valid_i,
    input  logic [sxrv_pkg::IDX_W-1:0] st_commit_idx_i,
    input  logic [sxrv_pkg::XID_W-1:0] st_commit_xid_i,
    // dispatch from the sequencer: one operation at a time, ready when idle
    input  logic                 disp_valid_i,
    output logic                 disp_ready_o,
    input  sxrv_pkg::disp_req_t  disp_req_i,
    output logic                 done_valid_o,
    output sxrv_pkg::done_t      done_o,
    // fill path into the per-lane VRF (gather results)
    output logic [LANES-1:0]                       fill_en_o,
    output logic [LANES-1:0][$clog2(VRF_REGS)-1:0] fill_reg_o,
    output logic [LANES-1:0][$clog2(ELEMS)-1:0]    fill_elem_o,
    output logic [LANES-1:0][ELEM_BITS-1:0]        fill_data_o,
    // Byte write-enables for the element inside its 64-bit granule (all or a subset of
    // the eight bytes, selected by SEW and the element's slot).
    output logic [LANES-1:0][ELEM_BITS/8-1:0]      fill_be_o,
    input  logic [LANES-1:0]                       fill_ready_i,
    // drain path out of the per-lane VRF (address elements, and store data)
    output logic [LANES-1:0]                       drain_en_o,
    output logic [LANES-1:0][$clog2(VRF_REGS)-1:0] drain_reg_o,
    output logic [LANES-1:0][$clog2(ELEMS)-1:0]    drain_elem_o,
    output logic [LANES-1:0]                       drain_valid_o,
    input  logic [LANES-1:0][ELEM_BITS-1:0]        drain_data_i,
    // Readiness of the element the drain addresses, from sxrv_groupscore. Accepted and not yet
    // consumed: an indexed operation reads its index register through this port, and the queue
    // therefore does not chain into a HOLSU consumer yet (see the chainable term in sxrv_viq). The
    // port exists so the wiring does not have to change when it does.
    input  logic [LANES-1:0]                       drain_ready_i,
    // page-table walker: one request, one response, driven by whoever owns the PTW
    output logic                  ptw_req_valid_o,
    output logic [VPN_W-1:0]      ptw_req_vpn_o,
    input  logic                  ptw_req_ready_i,
    input  logic                  ptw_rsp_valid_i,
    input  logic [PPN_W-1:0]      ptw_rsp_ppn_i,
    input  logic [1:0]            ptw_rsp_size_i,
    input  logic                  ptw_rsp_fault_i,
    input  logic [3:0]            ptw_rsp_cause_i,
    // Translation context supplied by the shared L2 TLB's owner. `xlat_en_i` is the
    // CVA6-derived "this data access is translated" bit (already M-mode and MPRV
    // aware); when it is low the unit is in its physical/bypass behaviour even though
    // the vTLB logic is elaborated. `xlat_asid_i`, `xlat_priv_i`, `xlat_sum_i` and
    // `xlat_mxr_i` are part of the vTLB entry tag together with the operation
    // direction: a cached page only answers for the same ASID/privilege/SUM/MXR and
    // load-vs-store context the shared TLB checked it for. `tlb_flush_i` drops the
    // vTLB entries on an sfence or a satp root change without aborting an operation.
    input  logic                  xlat_en_i,
    input  logic [8:0]            xlat_asid_i,
    input  logic [1:0]            xlat_priv_i,
    input  logic                  xlat_sum_i,
    input  logic                  xlat_mxr_i,
    input  logic                  tlb_flush_i,
    output logic                  ptw_req_store_o,
    // AXI4 master, one SEW-sized transaction per element
    output logic [AXI_ID_W-1:0]     axi_arid_o,
    output logic [31:0]             axi_araddr_o,
    output logic [7:0]              axi_arlen_o,
    output logic [2:0]              axi_arsize_o,
    output logic [1:0]              axi_arburst_o,
    output logic                    axi_arvalid_o,
    input  logic                    axi_arready_i,
    input  logic [AXI_ID_W-1:0]     axi_rid_i,
    input  logic [AXI_DATA_W-1:0]   axi_rdata_i,
    input  logic [1:0]              axi_rresp_i,
    input  logic                    axi_rlast_i,
    input  logic                    axi_rvalid_i,
    output logic                    axi_rready_o,
    output logic [AXI_ID_W-1:0]     axi_awid_o,
    output logic [31:0]             axi_awaddr_o,
    output logic [7:0]              axi_awlen_o,
    output logic [2:0]              axi_awsize_o,
    output logic [1:0]              axi_awburst_o,
    output logic                    axi_awvalid_o,
    input  logic                    axi_awready_i,
    output logic [AXI_DATA_W-1:0]   axi_wdata_o,
    output logic [AXI_DATA_W/8-1:0] axi_wstrb_o,
    output logic                    axi_wlast_o,
    output logic                    axi_wvalid_o,
    input  logic                    axi_wready_i,
    input  logic [AXI_ID_W-1:0]     axi_bid_i,
    input  logic [1:0]              axi_bresp_i,
    input  logic                    axi_bvalid_i,
    output logic                    axi_bready_o
);

  // ---------------------------------------------------------------------------
  // Geometry
  // ---------------------------------------------------------------------------
  localparam int unsigned BUS_BYTES  = AXI_DATA_W / 8;
  localparam int unsigned REG_W      = $clog2(VRF_REGS);
  localparam int unsigned ELEM_W     = $clog2(ELEMS);
  localparam int unsigned LANE_W     = $clog2(LANES);
  localparam int unsigned CNT_W      = $clog2(OUTSTANDING + 1);   // 0 .. OUTSTANDING
  localparam int unsigned MAX_EPG    = ELEM_BITS / 8;             // 8 at ELEN 64
  localparam int unsigned MAX_LANE_ELEMS = ELEMS * MAX_EPG;
  localparam int unsigned ECNT_W     = $clog2(MAX_LANE_ELEMS + 1); // elements per lane
  localparam int unsigned LEL_W      = $clog2(MAX_LANE_ELEMS);
  localparam int unsigned PTR_W      = (OUTSTANDING > 1) ? $clog2(OUTSTANDING) : 1;
  localparam int unsigned TLB_IDX_W  = (TLB_ENTRIES > 1) ? $clog2(TLB_ENTRIES) : 1;
  localparam int unsigned BUS_IDX_W  = $clog2(BUS_BYTES);         // byte offset width
  localparam int unsigned BIT_IDX_W  = $clog2(AXI_DATA_W);        // bit offset width
  localparam int unsigned WAS_W      = AXI_DATA_W / 8;            // WSTRB width
  localparam int unsigned OP_ELEMS   = LANES * ELEMS;             // 64-bit granules per register
  // Packed mask storage reaches one whole architectural register: at LMUL=8/SEW=8
  // the group has 8*VLEN/8 = VLEN predicate bits = OP_ELEMS*ELEM_BITS.
  localparam int unsigned MASK_MAX_BITS = OP_ELEMS * ELEM_BITS;
  localparam int unsigned MASK_MAX_WORDS = (MASK_MAX_BITS + 63) / 64;
  localparam int unsigned MK_W = $clog2(MASK_MAX_WORDS + 1);
  localparam logic [2:0]  PERM_R     = 3'b001;
  localparam logic [2:0]  PERM_W     = 3'b010;

  // ---------------------------------------------------------------------------
  // Element width helpers and AXI4 narrow-transfer selection
  // ---------------------------------------------------------------------------
  function automatic logic [6:0] f3_eew_bits(input logic [2:0] f3);
    begin
      case (f3)
        sxrv_pkg::WIDTH_8:  return 7'd8;
        sxrv_pkg::WIDTH_16: return 7'd16;
        sxrv_pkg::WIDTH_32: return 7'd32;
        sxrv_pkg::WIDTH_64: return 7'd64;
        default:            return 7'd0;
      endcase
    end
  endfunction

  function automatic logic [1:0] bits_epg_shift(input logic [6:0] bits);
    begin
      case (bits)
        7'd64: return 2'd0;
        7'd32: return 2'd1;
        7'd16: return 2'd2;
        7'd8:  return 2'd3;
        default: return 2'd0;
      endcase
    end
  endfunction

  function automatic logic [2:0] bits_size_log(input logic [6:0] bits);
    begin
      case (bits)
        7'd64: return 3'd3;
        7'd32: return 3'd2;
        7'd16: return 3'd1;
        default: return 3'd0;
      endcase
    end
  endfunction

  function automatic logic [63:0] elem_mask_bits(input logic [6:0] bits);
    return (bits >= 7'd64) ? ~64'd0 : ((64'd1 << int'(bits)) - 64'd1);
  endfunction

  function automatic logic [63:0] get_elem(input logic [63:0] gran,
                                           input logic [2:0] slot,
                                           input logic [6:0] bits);
    return (gran >> (int'(slot) * int'(bits))) & elem_mask_bits(bits);
  endfunction

  function automatic logic [63:0] place_elem(input logic [63:0] data,
                                             input logic [2:0] slot,
                                             input logic [6:0] bits);
    return (data & elem_mask_bits(bits)) << (int'(slot) * int'(bits));
  endfunction

  function automatic logic [7:0] elem_be_mask(input logic [2:0] slot,
                                              input logic [6:0] bits);
    logic [7:0] m;
    int unsigned nb, base;
    begin
      nb   = int'(bits) / 8;
      base = int'(slot) * nb;
      m    = '0;
      for (int unsigned b = 0; b < 8; b++)
        if ((b >= base) && (b < base + nb)) m[b] = 1'b1;
      return m;
    end
  endfunction

  function automatic logic [ELEM_W-1:0] elem_gran_of(input logic [ECNT_W-1:0] e,
                                                     input logic [1:0] eshift);
    return ELEM_W'(int'(e) >> int'(eshift));
  endfunction

  function automatic logic [2:0] elem_slot_of(input logic [ECNT_W-1:0] e,
                                              input logic [1:0] eshift);
    return 3'(int'(e) & ((1 << int'(eshift)) - 1));
  endfunction

  function automatic logic [BUS_IDX_W-1:0] xfer_byte_off(input logic [31:0] addr);
    return addr[BUS_IDX_W-1:0];
  endfunction

  function automatic logic [BIT_IDX_W-1:0] xfer_bit_off(input logic [31:0] addr);
    return BIT_IDX_W'(int'(addr[BUS_IDX_W-1:0]) * 8);
  endfunction

  function automatic logic [WAS_W-1:0] xfer_wstrb(input logic [31:0] addr,
                                                  input logic [6:0] bits);
    logic [WAS_W-1:0] s;
    int unsigned off, nb;
    begin
      off = int'(addr[BUS_IDX_W-1:0]);
      nb  = int'(bits) / 8;
      s   = '0;
      for (int unsigned b = 0; b < WAS_W; b++)
        if ((b >= off) && (b < off + nb)) s[b] = 1'b1;
      return s;
    end
  endfunction

  function automatic logic [AXI_DATA_W-1:0] xfer_wdata(input logic [63:0] data,
                                                       input logic [31:0] addr,
                                                       input logic [6:0] bits);
    logic [AXI_DATA_W-1:0] d;
    begin
      d = AXI_DATA_W'(data & elem_mask_bits(bits));
      return d << xfer_bit_off(addr);
    end
  endfunction

  function automatic logic [63:0] xfer_rdata(input logic [AXI_DATA_W-1:0] bus,
                                             input logic [BIT_IDX_W-1:0] off,
                                             input logic [6:0] bits);
    logic [AXI_DATA_W-1:0] lane;
    begin
      lane = bus >> int'(off);
      return lane[63:0] & elem_mask_bits(bits);
    end
  endfunction

  // ---------------------------------------------------------------------------
  // Dispatch
  // ---------------------------------------------------------------------------
  logic             busy_q;        // an operation is accepted and not yet completed
  logic             abort_q;       // it stopped early: drain, then finish
  logic             fault_q;       // ... and the completion carries a fault
  logic [sxrv_pkg::IDX_W-1:0] idx_q;
  logic [sxrv_pkg::XID_W-1:0] xid_q;
  logic [63:0]      tval_q;
  logic [3:0]       cause_q;       // architectural cause latched with the fault
  logic [15:0]      fault_vstart_q; // faulting element index, reported as vstart
  logic             op_store_q;
  // The commit latch. Set when the grant names the operation this unit holds; cleared by an accept and
  // by the kill, like every other piece of per-operation state here.
  logic             st_go_q;
  // Renamed register groups.  An LMUL group owns one architectural register per member:
  // pass p reads offsets from src2_g[p], a gather writes dst_g[p] and preserves its old
  // mapping old_g[p], while a scatter reads its data from old_g[p] (vs3 arrives there).
  sxrv_pkg::pr_group_t areg_g_q, dreg_g_q, old_g_q;
  logic [3:0]      lmul_regs_q;
  logic [6:0]      sew_bits_q, idx_bits_q;
  logic [2:0]      pass_q, last_pass_q;
  logic [63:0]     vl_total_q;     // global operation vl
  logic [63:0]     vl_q;           // current pass's local vl (clamped to pass elements)
  logic [15:0]     vstart_q;
  logic [1:0]      epg_shift_q, idx_epg_shift_q;
  logic [2:0]      data_size_log_q, idx_size_log_q;
  logic [15:0]     pass_elems_q;
  logic [12:0]     lane_elems_q;
  logic            vta_q, vma_q, uses_mask_q, writes_vreg_q;
  logic [REG_W-1:0] mask_reg_q;    // physical register that holds v0's packed mask
  logic [MASK_MAX_BITS-1:0] mask_q;
  // Base and length, latched at dispatch. An indexed access is X[rs1] + index, not the
  // index alone: the register the offsets live in is a *vector*, and RVV defines the
  // element address as the scalar base plus the offset element. Reading the offsets as
  // addresses - which this unit did while the encoding was private - is only correct
  // when rs1 happens to be zero, and a compiler that leaves a live pointer in the base
  // register gets a silent wild access instead of a gather.
  logic [63:0]      base_q;
  logic             accept;

  assign disp_ready_o = !busy_q;
  assign accept       = disp_valid_i && disp_ready_o;

  // Direction from the major opcode, operation from funct6 - the convention sxrv_pkg uses
  // for F6_VLD/F6_VST. The indexed width field encodes the offset EEW (8/16/32/64)
  // while vtype SEW/LMUL gives the data group.
  logic [6:0] instr_opc;
  logic       instr_indexed;
  logic       instr_store;
  logic       disp_ok;
  logic [6:0] sew_bits_c, idx_bits_c;
  logic [1:0] epg_shift_c;
  logic       sew_ok, index_ok;
  logic       lmul_ok;
  logic [6:0] lmul8;
  logic [3:0] lmul_regs_now;
  logic [2:0] last_pass_now;

  assign instr_opc     = disp_req_i.instr[6:0];
  assign instr_indexed = ((disp_req_i.instr[14:12] == sxrv_pkg::WIDTH_8) ||
                          (disp_req_i.instr[14:12] == sxrv_pkg::WIDTH_16) ||
                          (disp_req_i.instr[14:12] == sxrv_pkg::WIDTH_32) ||
                          (disp_req_i.instr[14:12] == sxrv_pkg::WIDTH_64)) &&
                         (disp_req_i.instr[31:26] == sxrv_pkg::F6_VGATHER);
  assign instr_store   = (instr_opc == sxrv_pkg::OPC_STORE_FP);
  assign sew_bits_c    = 7'(sxrv_pkg::sxrv_vtype_sew_impl(disp_req_i.vtype));
  assign idx_bits_c    = f3_eew_bits(disp_req_i.instr[14:12]);
  assign epg_shift_c   = bits_epg_shift(sew_bits_c);
  assign sew_ok        = (sew_bits_c == 7'd8) || (sew_bits_c == 7'd16) ||
                         (sew_bits_c == 7'd32) || (sew_bits_c == 7'd64);
  assign lmul8         = sxrv_pkg::sxrv_vtype_lmul8(disp_req_i.vtype);
  assign lmul_regs_now = sxrv_pkg::sxrv_vtype_lmul_regs(disp_req_i.vtype);
  assign last_pass_now = (lmul_regs_now > 4'd1) ? 3'(lmul_regs_now - 4'd1) : 3'd0;
  assign lmul_ok       = (lmul8 != 7'd0);
  assign index_ok      = sxrv_pkg::sxrv_is_indexed_mem(disp_req_i.instr) &&
                         sxrv_pkg::sxrv_index_emul_ok(disp_req_i.instr, disp_req_i.vtype);
  assign disp_ok       = instr_indexed && sew_ok && lmul_ok && index_ok &&
                         ((instr_opc == sxrv_pkg::OPC_LOAD_FP) ||
                          (instr_opc == sxrv_pkg::OPC_STORE_FP));

  assign epg_shift_q      = bits_epg_shift(sew_bits_q);
  assign idx_epg_shift_q  = bits_epg_shift(idx_bits_q);
  assign data_size_log_q  = bits_size_log(sew_bits_q);
  assign idx_size_log_q   = bits_size_log(idx_bits_q);
  assign pass_elems_q     = 16'(OP_ELEMS << int'(epg_shift_q));
  assign lane_elems_q     = 13'(ELEMS << int'(epg_shift_q));

  // ---------------------------------------------------------------------------
  // Per-lane element sequencing
  //
  //   L_A     request the offset element on the physical lane that owns it
  //   L_I     offset returned: extract the index element into va_q
  //   L_T     translate the address and try to issue
  //   L_W     parked: the address is held in va_q and retried every cycle
  //   L_D     present the data element to the VRF read port (scatter only)
  //   L_P     the data is on the port: push {physical address, data} into the queue
  //   L_N     the element stream for this lane is finished
  // ---------------------------------------------------------------------------
  typedef enum logic [2:0] {L_A, L_I, L_T, L_W, L_D, L_P, L_N} lane_state_e;

  lane_state_e          lstate [LANES];
  lane_state_e          lstate_n [LANES];
  logic [LANES-1:0]     lane_run;
  logic [LANES-1:0]     drain_vld_q;
  logic [LANES-1:0][63:0]    va_q;          // the offset element being translated
  logic [LANES-1:0][31:0]    paddr_q;       // its physical address, once translated
  logic [LANES-1:0][ECNT_W-1:0] elem_q;     // the element this lane is on
  logic [LANES-1:0][LANE_W-1:0] idx_port_q; // physical lane serving this lane's index read
  logic [LANES-1:0][2:0]       idx_slot_q;  // index element slot inside its granule

  // Gather bookkeeping, per lane: transactions issued and not yet closed, the actual
  // element index of every outstanding transaction, and the one-element beat buffer.
  logic [LANES-1:0][CNT_W-1:0]  ld_out;
  logic [LANES-1:0]             g_buf_vld;
  logic [LANES-1:0][ECNT_W-1:0] g_buf_elem;
  logic [LANES-1:0][63:0]       g_buf_data;
  logic [LANES-1:0][OUTSTANDING-1:0][ECNT_W-1:0] rl_elem;
  logic [LANES-1:0][OUTSTANDING-1:0][63:0] rl_va;   // virtual address per outstanding AR

  // Scatter bookkeeping, per lane: a queue of {physical address, data} waiting to be
  // issued, a count of it, and the responses still owed by the slave.
  logic [LANES-1:0][CNT_W-1:0]  wq_cnt;
  logic [LANES-1:0][CNT_W-1:0]  st_b_out;
  logic [LANES-1:0][PTR_W-1:0]  wq_wr, wq_rd;
  logic [31:0]                  wq_addr [LANES][OUTSTANDING];
  logic [63:0]                  wq_data [LANES][OUTSTANDING];
  logic [63:0]                  wq_va   [LANES][OUTSTANDING]; // virtual address per write
  logic [ECNT_W-1:0]            wq_elem [LANES][OUTSTANDING]; // element index per write
  // B-response metadata: pushed at AW handshake (one transaction per entry) and popped at B,
  // because responses on one ID stay ordered. Needed to report the faulting element and its
  // virtual address when BRESP is not OKAY.
  logic [LANES-1:0][OUTSTANDING-1:0][ECNT_W-1:0] b_elem;
  logic [LANES-1:0][OUTSTANDING-1:0][63:0] b_va;
  logic [LANES-1:0][PTR_W-1:0] b_wr, b_rd;

  // Current pass's register members.  All eight members travel in the renamed group
  // descriptors; the active pass selects one offset member, one destination/data member
  // and (for a gather) the old destination member that supplies preserved elements.
  logic [REG_W-1:0] areg_cur, dreg_cur, olddst_cur;
  assign areg_cur   = REG_W'(areg_g_q.r[pass_q]);
  assign dreg_cur   = op_store_q ? REG_W'(old_g_q.r[pass_q]) : REG_W'(dreg_g_q.r[pass_q]);
  assign olddst_cur = REG_W'(old_g_q.r[pass_q]);

  // Packed-mask prefetch and tail/mask completion state.
  typedef enum logic [1:0] {MK_IDLE, MK_REQ, MK_CAP} mk_state_e;
  mk_state_e        mk_state_q;
  logic [MK_W-1:0]  mk_cnt_q, mk_words_c;
  logic             mk_busy, mk_finish;

  typedef enum logic [1:0] {CF_IDLE, CF_WALK, CF_CAPTURE, CF_FILL} cf_state_e;
  cf_state_e        cf_state_q;
  logic [ECNT_W-1:0] cf_elem_q;
  logic [LANES-1:0] cf_pend_q;
  logic [LANES-1:0][63:0] cf_data_q;
  logic             cf_done_q;
  logic             cf_active, cf_needed_cur, cf_launch;
  logic [LANES-1:0] sel_cur, elem_skip;
  logic [LANES-1:0] cf_sel_c, cf_pres_c, cf_copy_c, cf_ones_c, cf_action_c;

  logic [LANE_W-1:0] mk_lane_c;
  logic [ELEM_W-1:0] mk_elem_c;
  assign mk_lane_c = LANE_W'(int'(mk_cnt_q) / ELEMS);
  assign mk_elem_c = ELEM_W'(int'(mk_cnt_q) % ELEMS);
  assign mk_words_c = MK_W'((int'(lmul_regs_q) * int'(pass_elems_q) + 63) / 64);
  assign mk_busy    = (mk_state_q != MK_IDLE);
  assign mk_finish  = (mk_state_q == MK_CAP) && drain_valid_o[mk_lane_c] &&
                      ((int'(mk_cnt_q) + 1) >= int'(mk_words_c));
  assign cf_active  = (cf_state_q != CF_IDLE);

  function automatic logic [63:0] pass_vl_of(input logic [63:0] total,
                                             input logic [2:0] p,
                                             input logic [1:0] eshift);
    logic [63:0] base, pe;
    begin
      pe   = 64'(OP_ELEMS << int'(eshift));
      base = 64'(p) * pe;
      if (total <= base) return 64'd0;
      if ((total - base) > pe) return pe;
      return total - base;
    end
  endfunction

  function automatic logic [ECNT_W-1:0] lane_ecnt_for(input logic [63:0] total,
                                                      input int unsigned l,
                                                      input logic [1:0] eshift);
    logic [63:0] lo, hi;
    logic [63:0] le;
    begin
      le = 64'(ELEMS << int'(eshift));
      lo = 64'(l) * le;
      hi = lo + le;
      if (total >= hi)      return ECNT_W'(le);
      else if (total <= lo) return '0;
      else                  return ECNT_W'(total - lo);
    end
  endfunction

  // Packed mask layout: bit i is the predicate of vector element i.  At SEW=64 an
  // LMUL=8 group has at most 2048 mask bits (<= one physical lane slice), so the
  // prefetch reads packed granules from lane 0 into mask_q.
  function automatic logic elem_selected(input int unsigned g);
    logic mb;
    mb = uses_mask_q ? ((g < MASK_MAX_BITS) ? mask_q[g] : 1'b0) : 1'b1;
    return (64'(g) >= 64'(vstart_q)) && (64'(g) < vl_total_q) && mb;
  endfunction

  function automatic logic elem_preserve(input int unsigned g);
    logic mb;
    mb = (g < MASK_MAX_BITS) ? mask_q[g] : 1'b0;
    if (64'(vstart_q) >= vl_total_q) return 1'b1;  // whole operation is a no-op
    if (64'(g) < 64'(vstart_q))     return 1'b1;   // prestart is undisturbed
    if (64'(g) >= vl_total_q)   return !vta_q;     // tail undisturbed
    return uses_mask_q && !mb && !vma_q;           // masked-off active element
  endfunction

  assign lane_run = {LANES{busy_q && !abort_q && !mk_busy && !cf_active}};

  // Current element selection for each lane's active element stream.  Elements outside vl,
  // before vstart, or cleared by a masked operation are skipped by the stream; a gather's
  // skipped elements are filled by the completion pass below (old destination or ones).
  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      automatic int unsigned g = int'(pass_q) * int'(pass_elems_q) +
                                 l * int'(lane_elems_q) + int'(elem_q[l]);
      sel_cur[l] = elem_selected(g);
    end
  end

  // Completion pass actions for the current element: gather elements not fetched by the
  // stream are either copied from the old destination (prestart/masked-unit/tail) or filled
  // with agnostic ones.  The destination register is renamed, so even a preserved element
  // must be written unless the old and new mappings are the same register.
  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      automatic int unsigned g = int'(pass_q) * int'(pass_elems_q) +
                                 l * int'(lane_elems_q) + int'(cf_elem_q);
      cf_sel_c[l]   = elem_selected(g);
      cf_pres_c[l]  = elem_preserve(g);
      cf_copy_c[l]  = !op_store_q && writes_vreg_q && !cf_sel_c[l] && cf_pres_c[l] &&
                      (olddst_cur != dreg_cur);
      cf_ones_c[l]  = !op_store_q && writes_vreg_q && !cf_sel_c[l] && !cf_pres_c[l];
      cf_action_c[l]= cf_copy_c[l] || cf_ones_c[l];
    end
  end

  always_comb begin
    automatic logic [63:0] pb, pe;
    automatic logic active_possible, preserve_possible, agnostic_possible, noop;
    pb = 64'(pass_q) * 64'(pass_elems_q);
    pe = pb + 64'(pass_elems_q);
    noop = (64'(vstart_q) >= vl_total_q);
    active_possible = (vl_total_q > pb) && (64'(vstart_q) < vl_total_q) &&
                      (64'(vstart_q) < pe);
    if (noop) begin
      preserve_possible = 1'b1;
      agnostic_possible = 1'b0;
    end else begin
      preserve_possible = (64'(vstart_q) > pb) ||
                          ((vl_total_q < pe) && !vta_q) ||
                          (uses_mask_q && !vma_q && active_possible);
      agnostic_possible = ((vl_total_q < pe) && vta_q) ||
                          (uses_mask_q && vma_q && active_possible);
    end
    cf_needed_cur = !op_store_q && writes_vreg_q &&
                    (((olddst_cur != dreg_cur) && preserve_possible) || agnostic_possible);
  end

  // ---------------------------------------------------------------------------
  // Address presented to the translation stage and index-element mapping
  // ---------------------------------------------------------------------------
  // Offset element g (logical vector element index) resides in the index register
  // group at member g/(OP_ELEMS*EPG_idx), lane (g mod member_elems)/(ELEMS*EPG_idx),
  // granule and sub-element slot selected by idx_bits_q.  The logical lane is the
  // data-layout lane, so the index may live in a different physical lane for
  // mismatched index/data widths; the request crossbar below routes it.
  logic [LANES-1:0][63:0]      va_sel;
  logic [LANES-1:0][VPN_W-1:0] va_vpn;
  logic [LANES-1:0][2:0]       idx_member_c;
  logic [LANES-1:0][LANE_W-1:0] idx_port_c;
  logic [LANES-1:0][ELEM_W-1:0] idx_gran_c;
  logic [LANES-1:0][2:0]       idx_slot_c;
  logic [LANES-1:0][sxrv_pkg::PR_BITS-1:0] idx_reg_phys_c;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      automatic int unsigned g, ipr, ile, loc, member, port_i, le, gran_i, slot_i;
      g       = int'(pass_q) * int'(pass_elems_q) + l * int'(lane_elems_q) + int'(elem_q[l]);
      ipr     = int'(OP_ELEMS) << int'(idx_epg_shift_q);
      ile     = int'(ELEMS) << int'(idx_epg_shift_q);
      member  = g / ipr;
      loc     = g % ipr;
      port_i  = loc / ile;
      le      = loc % ile;
      gran_i  = le >> int'(idx_epg_shift_q);
      slot_i  = le & ((1 << int'(idx_epg_shift_q)) - 1);
      idx_member_c[l]  = 3'(member);
      idx_port_c[l]    = LANE_W'(port_i);
      idx_gran_c[l]    = ELEM_W'(gran_i);
      idx_slot_c[l]    = 3'(slot_i);
      idx_reg_phys_c[l]= (member < 8) ? areg_g_q.r[3'(member)] : '0;
      va_sel[l]  = base_q + va_q[l];
      va_vpn[l]  = va_sel[l][63:12];
    end
  end

  // Alignment: the unit handles only element-aligned addresses (one bus lane per transfer),
  // so a misaligned element is refused as a cause-4/6 exception before it can reach the bus.
  logic [63:0] align_mask_c;
  logic [LANES-1:0] mis_addr;
  logic [LANES-1:0][15:0] mis_elem_c;
  assign align_mask_c = (64'd1 << int'(data_size_log_q)) - 64'd1;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      mis_addr[l] = lane_run[l] &&
                    ((lstate[l] == L_T) || (lstate[l] == L_W)) &&
                    ((va_sel[l] & align_mask_c) != 64'd0);
      mis_elem_c[l] = 16'(int'(pass_q) * int'(pass_elems_q) +
                          int'(l) * int'(lane_elems_q) + int'(elem_q[l]));
    end
  end

  // ---------------------------------------------------------------------------
  // Translation: bypass, or one lookup port per lane into the L1 vTLB
  // ---------------------------------------------------------------------------
  logic [LANES-1:0]             xl_ok;       // usable translation for this direction
  logic [LANES-1:0][PPN_W-1:0]  xl_ppn;
  logic [LANES-1:0]             xl_wait;     // a miss is waiting for a walk
  logic [LANES-1:0]             xl_deny;     // a hit whose permissions forbid the access
  logic [LANES-1:0][63:0]       xl_deny_va;
  logic                         walk_fault;  // the walker answered with a page fault
  logic [3:0]                   walk_fault_cause;
  logic [63:0]                  walk_fault_va;
  logic [15:0]                  walk_fault_elem;
  logic                         abort_req;
  logic [63:0]                  abort_va;
  logic [15:0]                  abort_elem;

  // A miss asks for a walk; a hit whose permissions deny the access does not, or the unit
  // would walk a page it can already translate and then deny it again, forever.
  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      xl_wait[l] = lane_run[l] && ((lstate[l] == L_T) || (lstate[l] == L_W)) &&
                   !xl_ok[l] && !xl_deny[l];
    end
  end

  // A protection fault is not a miss: walking a page that is already translated would
  // request the same fill forever, so a denied hit aborts instead.
  always_comb begin
    abort_req = walk_fault;
    abort_va  = walk_fault_va;
    abort_elem = walk_fault_elem;
    for (int unsigned l = 0; l < LANES; l++) begin
      if (xl_deny[l] && !abort_req) begin
        abort_req = 1'b1;
        abort_va  = xl_deny_va[l];
        abort_elem = 16'(int'(pass_q) * int'(pass_elems_q) +
                         int'(l) * int'(lane_elems_q) + int'(elem_q[l]));
      end
    end
  end

  // Round-robin arbiter over a one-hot candidate set, shared shape with the HBLSU's two
  // lane arbiters: rotate the start point so no lane owns the channel.
  function automatic logic [LANES-1:0] rr_grant(input logic [LANES-1:0] cand,
                                                input logic [LANE_W-1:0] rr);
    logic [LANES-1:0] g;
    begin
      g = '0;
      for (int unsigned i = LANES; i > 0; i--) begin
        int unsigned k;
        k = (int'(rr) + int'(i) - 1) % LANES;
        if (cand[LANE_W'(k)]) g = LANES'(1) << LANE_W'(k);
      end
      return g;
    end
  endfunction

  // ---------------------------------------------------------------------------
  // Physical address of an element
  // ---------------------------------------------------------------------------
  // Bypass hands the virtual address straight through; a translated access replaces the
  // page number and keeps the offset. The master is 32 bits wide, so the 56-bit physical
  // address is truncated: the simulation check at the TLB fill fails loudly when a walker
  // returns a PPN this master could not carry, instead of aliasing it silently.
  function automatic logic [31:0] phys_addr(input logic [63:0] va, input logic [PPN_W-1:0] ppn);
    return (BYPASS || !xlat_en_i) ? 32'(va) : 32'({ppn, va[11:0]});
  endfunction

  assign ptw_req_store_o = BYPASS ? 1'b0 : op_store_q;

  logic [LANES-1:0][31:0] paddr_sel;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++)
      paddr_sel[l] = phys_addr(va_sel[l], xl_ppn[l]);
  end

  // ---------------------------------------------------------------------------
  // Gather issue arbitration: one AR per cycle, one transaction per element
  // ---------------------------------------------------------------------------
  logic [LANES-1:0]          ld_cand;
  logic [LANES-1:0]          ld_gnt;
  logic [LANE_W-1:0]         ar_rr;
  logic [LANE_W-1:0]         ar_gnt;
  logic                      ar_req;
  logic                      ar_pend_q;
  logic [31:0]               ar_addr_q;
  logic [AXI_ID_W-1:0]       ar_id_q;
  logic [LANE_W-1:0]         ar_lane_q;
  logic                      ar_valid;
  logic [31:0]               ar_addr;
  logic [AXI_ID_W-1:0]       ar_id;
  logic [LANE_W-1:0]         ar_lane;
  logic                      ar_fire;
  logic [LANES-1:0]          ar_take;     // this lane's AR was accepted

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      ld_cand[l] = lane_run[l] && !op_store_q &&
                   ((lstate[l] == L_T) || (lstate[l] == L_W)) &&
                   xl_ok[l] && !mis_addr[l] && (ld_out[l] != CNT_W'(OUTSTANDING));
    end
  end

  assign ld_gnt = rr_grant(ld_cand, ar_rr);
  assign ar_req = |ld_cand;

  always_comb begin
    ar_gnt = '0;
    for (int unsigned l = 0; l < LANES; l++)
      if (ld_gnt[l]) ar_gnt = LANE_W'(l);
  end

  // The payload is frozen while a channel waits, so ARVALID and ARADDR never change
  // between the request and its ARREADY: the lane the request belongs to cannot slip to
  // a different element while the arbiter keeps rotating.
  assign ar_valid = ar_pend_q || ar_req;
  assign ar_addr  = ar_pend_q ? ar_addr_q : paddr_sel[ar_gnt];
  assign ar_id    = ar_pend_q ? ar_id_q   : AXI_ID_W'(ar_gnt);
  assign ar_lane  = ar_pend_q ? ar_lane_q : ar_gnt;

  assign axi_arvalid_o = ar_valid;
  assign axi_araddr_o  = ar_addr;
  assign axi_arid_o    = ar_id;
  assign axi_arlen_o   = 8'd0;                              // one beat per element
  assign axi_arsize_o  = data_size_log_q;
  assign axi_arburst_o = 2'b01;                             // INCR

  assign ar_fire = ar_valid && axi_arready_i;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) ar_take[l] = ar_fire && (ar_lane == LANE_W'(l));
  end

  // ---------------------------------------------------------------------------
  // R channel: the RID names the lane, and one transaction per element means the beat is
  // the element. Responses on one ID stay ordered, so a lane's beats arrive in the same
  // order as its ARs; the issued element index travels in rl_elem with each credit.
  //
  // The lane a beat's payload arrives on is a function of the AR address, which is gone
  // from the bus by then, and a lane may have OUTSTANDING transactions in flight, so the
  // bus bit offset of each outstanding element is queued per lane: pushed by the AR
  // handshake and retired by the beat it belongs to, exactly like the write queue on the
  // scatter side. Depth OUTSTANDING because ld_out is the only credit that can fill it.
  // ---------------------------------------------------------------------------
  logic [LANE_W-1:0] rx_lane;
  logic              r_fire;
  logic [LANES-1:0]  r_take;
  logic [LANES-1:0][OUTSTANDING-1:0][BIT_IDX_W-1:0] rl_off;
  logic [LANES-1:0][PTR_W-1:0]                      rl_wr, rl_rd;
  logic [BIT_IDX_W-1:0]                             rx_off;

  assign rx_lane = axi_rid_i[LANE_W-1:0];
  assign rx_off  = rl_off[rx_lane][rl_rd[rx_lane]];

  // A beat is accepted only into a free buffer slot, so back-pressure from the VRF holds
  // the channel instead of dropping an element. An aborted operation still consumes its
  // beats - discarding them - because a slave left holding R data blocks the next
  // operation.
  assign axi_rready_o = axi_rvalid_i && busy_q &&
                        ((ld_out[rx_lane] != '0) &&
                         (!g_buf_vld[rx_lane] || abort_q));

  assign r_fire = axi_rvalid_i && axi_rready_o;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) r_take[l] = r_fire && (rx_lane == LANE_W'(l));
  end

  // ---------------------------------------------------------------------------
  // Fill path: the beat buffer is one element deep and empties on the VRF's grant, so a
  // stalled lane repeats the same element, same register, same index - no element can be
  // lost or duplicated. One element deep costs one cycle of fill rate per element: a lane
  // can hand the file an element every second cycle, which is half the HBLSU's rate and
  // the number to hold against it. A two-entry buffer is what it takes to match, and that
  // belongs with the operand collector rather than here.
  // ---------------------------------------------------------------------------
  logic [LANES-1:0] g_buf_take;
  logic             cf_fill_phase;
  assign cf_fill_phase = (cf_state_q == CF_FILL);

  always_comb begin
    fill_en_o   = '0;
    fill_reg_o  = '0;
    fill_elem_o = '0;
    fill_data_o = '0;
    fill_be_o   = '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      if (cf_fill_phase) begin
        fill_en_o[l]   = cf_pend_q[l];
        fill_reg_o[l]  = dreg_cur;
        fill_elem_o[l] = elem_gran_of(cf_elem_q, epg_shift_q);
        fill_data_o[l] = cf_data_q[l];
        fill_be_o[l]   = elem_be_mask(elem_slot_of(cf_elem_q, epg_shift_q), sew_bits_q);
      end else begin
        fill_en_o[l]   = g_buf_vld[l];
        fill_reg_o[l]  = dreg_cur;
        fill_elem_o[l] = elem_gran_of(g_buf_elem[l], epg_shift_q);
        fill_data_o[l] = place_elem(g_buf_data[l],
                                    elem_slot_of(g_buf_elem[l], epg_shift_q),
                                    sew_bits_q);
        fill_be_o[l]   = elem_be_mask(elem_slot_of(g_buf_elem[l], epg_shift_q),
                                      sew_bits_q);
      end
    end
  end

  // The buffer pop is the only part of the fill path that reads fill_ready_i.  Keep it out of
  // the fill-outputs block: those outputs do not depend on ready, and putting the read in the
  // same always_comb makes Verilator track a block-level dependency from the VRF's ready back
  // into the fill address decode (UNOPTFLAT on a 1RW VRF in sxrv_core).
  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      if (cf_fill_phase) g_buf_take[l] = 1'b0;
      else g_buf_take[l] = g_buf_vld[l] && fill_ready_i[l];
    end
  end

  // ---------------------------------------------------------------------------
  // Drain path: the address element, then (for a scatter) the data element of the same
  // index. One read port per lane, so an indexed store spends two reads per element; that
  // is the same one-operand-per-cycle limit the lanes already have. The port has no grant,
  // so drain_valid_o is the registered enable: data is on drain_data_i in exactly the
  // cycles it is high, which is what a testbench (or a VRF that exports rd_valid) needs to
  // line the two up.
  // ---------------------------------------------------------------------------
  assign drain_valid_o = drain_vld_q;

  logic [LANES-1:0] idx_req, idx_grant, data_req, data_gnt;
  logic [LANES-1:0] idx_resp_phys_c;
  always_comb begin
    idx_resp_phys_c = '0;
    for (int unsigned q = 0; q < LANES; q++)
      if (lstate[q] == L_I) idx_resp_phys_c[idx_port_q[q]] = 1'b1;
  end

  always_comb begin
    logic [LANES-1:0] port_used;
    for (int unsigned l = 0; l < LANES; l++) begin
      drain_en_o[l]   = 1'b0;
      drain_reg_o[l]  = '0;
      drain_elem_o[l] = '0;
      idx_req[l]      = 1'b0;
      idx_grant[l]    = 1'b0;
      data_req[l]     = 1'b0;
      data_gnt[l]     = 1'b0;
    end
    port_used = '0;
    if (mk_state_q == MK_REQ) begin
      drain_en_o[mk_lane_c]   = 1'b1;
      drain_reg_o[mk_lane_c]  = mask_reg_q;
      drain_elem_o[mk_lane_c] = mk_elem_c;
    end else if (cf_state_q == CF_WALK) begin
      for (int unsigned l = 0; l < LANES; l++) begin
        drain_en_o[l]   = cf_copy_c[l];
        drain_reg_o[l]  = olddst_cur;
        drain_elem_o[l] = elem_gran_of(cf_elem_q, epg_shift_q);
      end
    end else begin
      for (int unsigned l = 0; l < LANES; l++) begin
        idx_req[l]  = lane_run[l] && (lstate[l] == L_A) && sel_cur[l];
        data_req[l] = lane_run[l] && (lstate[l] == L_D);
      end
      // Scatter's own-lane data read has priority on its lane port.
      for (int unsigned l = 0; l < LANES; l++) begin
        if (data_req[l]) begin
          data_gnt[l]     = 1'b1;
          port_used[l]    = 1'b1;
          drain_en_o[l]   = 1'b1;
          drain_reg_o[l]  = REG_W'(dreg_cur);
          drain_elem_o[l] = elem_gran_of(elem_q[l], epg_shift_q);
        end
      end
      // Cross-lane offset reads: each physical port serves one request per cycle.
      for (int unsigned l = 0; l < LANES; l++) begin
        if (idx_req[l] && !port_used[idx_port_c[l]]) begin
          idx_grant[l]                  = 1'b1;
          port_used[idx_port_c[l]]      = 1'b1;
          drain_en_o[idx_port_c[l]]     = 1'b1;
          drain_reg_o[idx_port_c[l]]    = REG_W'(idx_reg_phys_c[l]);
          drain_elem_o[idx_port_c[l]]   = idx_gran_c[l];
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Scatter issue: the write queue, the AW/W/WLAST sequence and the B responses
  // ---------------------------------------------------------------------------
  logic [LANES-1:0]      st_cand;
  logic [LANE_W-1:0]     wq_rr;
  logic [LANES-1:0]      wq_any_gnt;
  logic [LANE_W-1:0]     wq_gnt;
  logic                  wq_pop_ev;
  logic [LANES-1:0]      wq_pop;
  logic [LANES-1:0]      wq_push;
  logic [LANE_W-1:0]     w_lane;
  logic [LANE_W-1:0]     b_lane;
  logic                  b_fire;
  logic                  aw_fire;
  logic [LANES-1:0]      b_take;

  typedef enum logic [1:0] {WQ_IDLE, WQ_AW, WQ_W} wq_state_e;
  wq_state_e wq_state;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      st_cand[l] = lane_run[l] && op_store_q &&
                   ((lstate[l] == L_T) || (lstate[l] == L_W)) &&
                   xl_ok[l] && !mis_addr[l] &&
                   ((int'(wq_cnt[l]) + int'(st_b_out[l])) < int'(OUTSTANDING));
    end
  end

  logic [LANES-1:0] wq_ready;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) wq_ready[l] = (wq_cnt[l] != '0);
  end

  assign wq_any_gnt = rr_grant({LANES{wq_state == WQ_IDLE}} & wq_ready, wq_rr);

  always_comb begin
    wq_gnt = '0;
    for (int unsigned l = 0; l < LANES; l++)
      if (wq_any_gnt[l]) wq_gnt = LANE_W'(l);
  end

  assign axi_awvalid_o = (wq_state == WQ_AW) && st_go_q;
  assign axi_awid_o    = AXI_ID_W'(w_lane);
  assign axi_awaddr_o  = wq_addr[w_lane][wq_rd[w_lane]];
  assign axi_awlen_o   = 8'd0;
  assign axi_awsize_o  = data_size_log_q;
  assign axi_awburst_o = 2'b01;                             // INCR

  // One beat per transaction, so WLAST is WVALID, and the payload comes from the queue
  // entry whose AW is already on the bus: no element can be reordered inside a lane. The
  // strobes and the payload lane both come from that same entry's address, so what the
  // master strobes and where it puts the bytes cannot drift apart from the address it
  // announced.
  assign axi_wvalid_o = (wq_state == WQ_W) && st_go_q;
  assign axi_wlast_o  = (wq_state == WQ_W);
  assign axi_wstrb_o  = xfer_wstrb(axi_awaddr_o, sew_bits_q);
  assign axi_wdata_o  = xfer_wdata(wq_data[w_lane][wq_rd[w_lane]],
                                   axi_awaddr_o, sew_bits_q);

  assign axi_bready_o = (|st_b_out);
  assign b_lane       = axi_bid_i[LANE_W-1:0];
  assign b_fire       = axi_bvalid_i && axi_bready_o;
  assign aw_fire      = axi_awvalid_o && axi_awready_i;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) b_take[l] = b_fire && (b_lane == LANE_W'(l));
  end

  assign wq_pop_ev = (wq_state == WQ_W) && axi_wready_i;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) wq_pop[l] = wq_pop_ev && (w_lane == LANE_W'(l));
  end

  // ---------------------------------------------------------------------------
  // Fault capture: translation/protection, bus error and misalignment all become one
  // precise architectural exception. The first fault wins; its cause, tval and faulting
  // element (vstart) are latched here and reported once the bus is quiescent.
  // ---------------------------------------------------------------------------
  logic             r_err_now, b_err_now;
  logic [15:0]      r_err_elem_c, b_err_elem_c;
  logic [63:0]      r_err_tval_c, b_err_tval_c;
  logic             fault_req;
  logic [3:0]       fault_cause_c;
  logic [63:0]      fault_tval_c;
  logic [15:0]      fault_vstart_c;

  assign r_err_now = r_fire && busy_q && !abort_q && !op_store_q &&
                     (axi_rresp_i != 2'b00);
  assign b_err_now = b_fire && busy_q && !abort_q && (axi_bresp_i != 2'b00);

  always_comb begin
    r_err_elem_c = 16'(int'(pass_q) * int'(pass_elems_q) +
                       int'(rx_lane) * int'(lane_elems_q) +
                       int'(rl_elem[rx_lane][rl_rd[rx_lane]]));
    r_err_tval_c = rl_va[rx_lane][rl_rd[rx_lane]];
    b_err_elem_c = 16'(int'(pass_q) * int'(pass_elems_q) +
                       int'(b_lane) * int'(lane_elems_q) +
                       int'(b_elem[b_lane][b_rd[b_lane]]));
    b_err_tval_c = b_va[b_lane][b_rd[b_lane]];
  end

  always_comb begin
    fault_req      = 1'b0;
    fault_cause_c  = 4'd0;
    fault_tval_c   = 64'd0;
    fault_vstart_c = 16'd0;
    if (abort_req) begin
      fault_req      = 1'b1;
      // A walker knows whether the page fault (13/15) or the PTE read erred (5/7);
      // re-deriving the cause from the operation direction would erase that distinction.
      fault_cause_c  = (walk_fault && (walk_fault_cause != 4'd0))
                       ? walk_fault_cause
                       : (op_store_q ? 4'd15 : 4'd13);
      fault_tval_c   = abort_va;
      fault_vstart_c = abort_elem;
    end else if (r_err_now) begin
      fault_req      = 1'b1;
      fault_cause_c  = 4'd5;
      fault_tval_c   = r_err_tval_c;
      fault_vstart_c = r_err_elem_c;
    end else if (b_err_now) begin
      fault_req      = 1'b1;
      fault_cause_c  = 4'd7;
      fault_tval_c   = b_err_tval_c;
      fault_vstart_c = b_err_elem_c;
    end else begin
      for (int unsigned l = 0; l < LANES; l++) begin
        if (mis_addr[l] && !fault_req) begin
          fault_req      = 1'b1;
          fault_cause_c  = op_store_q ? 4'd6 : 4'd4;
          fault_tval_c   = va_sel[l];
          fault_vstart_c = mis_elem_c[l];
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Lane control: what the element stream does next
  // ---------------------------------------------------------------------------
  // How many elements lane l owns: block interleaving gives it elements
  // [l*ELEMS, (l+1)*ELEMS), and vl cuts that window anywhere. A lane whose whole window
  // is above vl owns nothing and never leaves L_N, and vl = 0 leaves every lane there -
  // so an empty operation issues no transaction, fills no element and (with a renamed
  // destination) writes nothing the architectural state could observe.
  function automatic logic [ECNT_W-1:0] lane_ecnt(input int unsigned l);
    return lane_ecnt_for(vl_q, l, epg_shift_q);
  endfunction

  function automatic bit last_elem(input int unsigned l);
    return ((elem_q[l] + ECNT_W'(1)) >= lane_ecnt(l));
  endfunction

  always_comb begin
    lstate_n   = lstate;
    wq_push    = '0;
    elem_skip  = '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      if (!lane_run[l] || (lane_ecnt(l) == '0)) begin
        lstate_n[l] = L_N;        // abort, idle, or nothing of this lane is inside vl
      end else begin
        unique case (lstate[l])
          L_A: begin
            if (sel_cur[l]) begin
              if (idx_grant[l]) lstate_n[l] = L_I;
            end else begin
              // Masked-off / prestart / tail element: no transaction or offset read.
              // A gather's skipped element is completed from the old destination (or ones)
              // in the completion pass once the selected stream quiesces.
              elem_skip[l] = 1'b1;
              lstate_n[l]  = last_elem(l) ? L_N : L_A;
            end
          end
          L_I: lstate_n[l] = L_T;
          L_T, L_W: begin
            if (op_store_q) begin
              // The address is translated: read the data element next. Space in the queue
              // was checked by st_cand, and only this lane can fill that slot.
              if (st_cand[l]) lstate_n[l] = L_D;
              else if (lstate[l] == L_T) lstate_n[l] = L_W;
            end else begin
              if (ar_take[l]) lstate_n[l] = last_elem(l) ? L_N : L_A;
              else if (lstate[l] == L_T) lstate_n[l] = L_W;
            end
          end
          L_D: if (data_gnt[l]) lstate_n[l] = L_P;
          L_P: begin
            // The queue entry is written this edge and the stream walks on.
            wq_push[l]  = 1'b1;
            lstate_n[l] = last_elem(l) ? L_N : L_A;
          end
          L_N: lstate_n[l] = L_N;
          default: lstate_n[l] = L_N;
        endcase
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Completion: the element stream is finished and every transaction has been closed
  // ---------------------------------------------------------------------------
  logic [LANES-1:0] lane_n, ld_quiet, st_quiet;
  logic             op_finish, abort_done;
  logic             pass_ready, post_pass_ready, pass_advance;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      lane_n[l]   = (lstate[l] == L_N);
      ld_quiet[l] = (ld_out[l] == '0) && !g_buf_vld[l];
      st_quiet[l] = (wq_cnt[l] == '0) && (st_b_out[l] == '0);
    end
  end

  // A pass is ready for its next step when its selected element stream has finished and
  // every AXI transaction, queued write and beat buffer has closed.  A gather may still
  // need its completion pass to fill unselected (prestart/masked/tail) elements; only
  // once that has run is the pass itself finished and the next pass (or completion) due.
  assign pass_ready      = busy_q && !abort_q && !flush_i && !mk_busy && !cf_active &&
                           !abort_req && (&lane_n) && (&ld_quiet) && (&st_quiet);
  assign cf_launch       = pass_ready && cf_needed_cur && !cf_done_q;
  assign post_pass_ready = pass_ready && !cf_launch;
  assign pass_advance    = post_pass_ready && (pass_q < last_pass_q);
  assign op_finish       = post_pass_ready && (pass_q == last_pass_q);
  // A presented AR cannot be withdrawn before ARREADY, so a fault that arrives while one is
  // locked must wait for it to handshake and for its beat to drain before the operation
  // completes: ar_pend_q is part of the quiesce, not just ld_out and the beat buffer.
  assign abort_done      = abort_q && !mk_busy && !cf_active && !ar_pend_q &&
                           (&lane_n) && (&ld_quiet) && (&st_quiet);

  // ---------------------------------------------------------------------------
  // Dispatch, completion and abort
  // ---------------------------------------------------------------------------
  // One owner for the commit latch. A grant that names another entry - or another incarnation of this
  // slot - cannot release this operation, which is the whole reason the grant carries (idx, xid).
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni)                st_go_q <= 1'b0;
    else if (flush_i)           st_go_q <= 1'b0;
    else if (disp_valid_i && disp_ready_o) st_go_q <= 1'b0;
    else if (st_commit_valid_i && (st_commit_idx_i == idx_q) &&
             (st_commit_xid_i == xid_q)) st_go_q <= 1'b1;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      busy_q       <= 1'b0;
      abort_q      <= 1'b0;
      fault_q      <= 1'b0;
      idx_q        <= '0;
      xid_q        <= '0;
      tval_q       <= '0;
      cause_q      <= 4'd0;
      fault_vstart_q <= 16'd0;
      op_store_q   <= 1'b0;
      done_valid_o <= 1'b0;
      done_o       <= '0;
    end else begin
      // One pulse, one operation: the only completion this unit emits.
      done_valid_o <= 1'b0;
      done_o.data  <= '0;
      done_o.fault <= 1'b0;
      done_o.cause <= 4'd0;
      done_o.tval  <= '0;
      done_o.vstart <= 16'd0;

      if (flush_i) begin
        // The sequencer's kill: drop the element streams and translations, keep the
        // counters, and go idle without completing anything once the bus is quiet.
        abort_q <= busy_q;
        fault_q <= 1'b0;
      end else if (accept) begin
        busy_q     <= 1'b1;
        abort_q    <= 1'b0;
        fault_q    <= 1'b0;
        tval_q     <= '0;
        cause_q    <= 4'd0;
        fault_vstart_q <= 16'd0;
        idx_q      <= disp_req_i.idx;
        xid_q      <= disp_req_i.xid;
        op_store_q <= instr_store;
        if (!disp_ok) begin
          // Not an indexed access this unit can classify: complete at once with the
          // instruction word, like sxrv_vfu, rather than hold the queue behind it.
          busy_q       <= 1'b0;
          done_valid_o <= 1'b1;
          done_o.idx   <= disp_req_i.idx;
          done_o.xid   <= disp_req_i.xid;
          done_o.fault <= 1'b1;
          done_o.cause <= 4'd2;
          done_o.tval  <= {32'h0, disp_req_i.instr};
          done_o.vstart <= 16'd0;
        end
      end else if (op_finish) begin
        busy_q       <= 1'b0;
        done_valid_o <= 1'b1;
        done_o.idx   <= idx_q;
        done_o.xid   <= xid_q;
      end else if (fault_req && !abort_q) begin
        // A translation/protection, bus or alignment fault: stop the element stream and
        // report the cause, address and faulting element when the bus is quiet.
        abort_q           <= 1'b1;
        fault_q           <= 1'b1;
        tval_q            <= fault_tval_c;
        cause_q           <= fault_cause_c;
        fault_vstart_q    <= fault_vstart_c;
      end else if (abort_done) begin
        busy_q <= 1'b0;
        abort_q <= 1'b0;
        if (fault_q) begin
          done_valid_o  <= 1'b1;
          done_o.idx    <= idx_q;
          done_o.xid    <= xid_q;
          done_o.fault  <= 1'b1;
          done_o.cause  <= cause_q;
          done_o.tval   <= tval_q;
          done_o.vstart <= fault_vstart_q;
        end
        fault_q        <= 1'b0;
        cause_q        <= 4'd0;
        fault_vstart_q <= 16'd0;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Operation-level state: group descriptors, pass sequencing, mask prefetch and the
  // gather completion (tail / masked-element) pass
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      pass_q         <= '0;
      last_pass_q    <= '0;
      lmul_regs_q    <= 4'd1;
      sew_bits_q     <= 7'd64;
      idx_bits_q     <= 7'd64;
      vl_total_q     <= '0;
      vstart_q       <= '0;
      vta_q          <= 1'b0;
      vma_q          <= 1'b0;
      uses_mask_q    <= 1'b0;
      writes_vreg_q  <= 1'b0;
      mask_reg_q     <= '0;
      areg_g_q       <= '0;
      dreg_g_q       <= '0;
      old_g_q        <= '0;
      mask_q         <= 0;
      mk_state_q     <= MK_IDLE;
      mk_cnt_q       <= '0;
      cf_state_q     <= CF_IDLE;
      cf_elem_q      <= '0;
      cf_pend_q      <= '0;
      cf_data_q      <= '0;
      cf_done_q      <= 1'b0;
    end else if (flush_i) begin
      mk_state_q <= MK_IDLE;
      cf_state_q <= CF_IDLE;
      cf_pend_q  <= '0;
    end else if (accept) begin
      pass_q        <= 3'd0;
      last_pass_q   <= last_pass_now;
      lmul_regs_q   <= lmul_regs_now;
      sew_bits_q    <= sew_bits_c;
      idx_bits_q    <= idx_bits_c;
      vl_total_q    <= disp_req_i.vl;
      vstart_q      <= disp_req_i.vstart;
      vta_q         <= disp_req_i.vtype[6];
      vma_q         <= disp_req_i.vtype[7];
      uses_mask_q   <= disp_req_i.uses_mask;
      writes_vreg_q <= disp_req_i.writes_vreg;
      mask_reg_q    <= REG_W'(disp_req_i.pr_mask);
      areg_g_q      <= disp_req_i.pr_src2_g;
      dreg_g_q      <= disp_req_i.pr_dst_g;
      old_g_q       <= disp_req_i.pr_old_g;
      mask_q        <= 0;
      mk_state_q    <= (disp_ok && disp_req_i.uses_mask) ? MK_REQ : MK_IDLE;
      mk_cnt_q      <= '0;
      cf_state_q    <= CF_IDLE;
      cf_elem_q     <= '0;
      cf_pend_q     <= '0;
      cf_done_q     <= 1'b0;
    end else begin
      // Packed mask prefetch: one 64-bit mask word from the physical lane that
      // holds that word of the v0 register group, across all lanes as needed.
      unique case (mk_state_q)
        MK_REQ: begin
          if (drain_ready_i[mk_lane_c]) mk_state_q <= MK_CAP;
        end
        MK_CAP: begin
          if (drain_valid_o[mk_lane_c]) begin
            mask_q[int'(mk_cnt_q) * 64 +: 64] <= drain_data_i[mk_lane_c];
            if ((int'(mk_cnt_q) + 1) >= int'(mk_words_c)) begin
              mk_state_q <= MK_IDLE;
              mk_cnt_q   <= '0;
            end else begin
              mk_cnt_q   <= MK_W'(int'(mk_cnt_q) + 1);
              mk_state_q <= MK_REQ;
            end
          end else begin
            mk_state_q <= MK_REQ;
          end
        end
        default: ;
      endcase

      if (pass_advance) begin
        pass_q     <= pass_q + 3'd1;
        cf_state_q <= CF_IDLE;
        cf_elem_q  <= '0;
        cf_pend_q  <= '0;
        cf_done_q  <= 1'b0;
      end else if (cf_launch) begin
        cf_state_q <= CF_WALK;
        cf_elem_q  <= '0;
        cf_pend_q  <= '0;
        cf_done_q  <= 1'b0;
      end else begin
        unique case (cf_state_q)
          CF_WALK: begin
            if (|cf_action_c) begin
              cf_state_q <= CF_CAPTURE;
            end else if (int'(cf_elem_q) == (int'(lane_elems_q) - 1)) begin
              cf_state_q <= CF_IDLE;
              cf_done_q  <= 1'b1;
            end else begin
              cf_elem_q <= cf_elem_q + 1'b1;
            end
          end
          CF_CAPTURE: begin
            for (int unsigned l = 0; l < LANES; l++) begin
              cf_data_q[l] <= cf_copy_c[l] ? drain_data_i[l] : 64'hFFFF_FFFF_FFFF_FFFF;
              cf_pend_q[l] <= cf_action_c[l];
            end
            cf_state_q <= CF_FILL;
          end
          CF_FILL: begin
            if (&(~cf_pend_q | fill_ready_i)) begin
              cf_pend_q <= '0;
              if (int'(cf_elem_q) == (int'(lane_elems_q) - 1)) begin
                cf_state_q <= CF_IDLE;
                cf_done_q  <= 1'b1;
              end else begin
                cf_elem_q  <= cf_elem_q + 1'b1;
                cf_state_q <= CF_WALK;
              end
            end else begin
              cf_pend_q <= cf_pend_q & ~fill_ready_i;
            end
          end
          default: ;
        endcase
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Per-lane datapath state
  // ---------------------------------------------------------------------------
  function automatic logic [PTR_W-1:0] ptr_inc(input logic [PTR_W-1:0] p);
    return PTR_W'((int'(p) + 1) % OUTSTANDING);
  endfunction

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      va_q       <= '0;
      paddr_q    <= '0;
      base_q     <= '0;
      vl_q       <= '0;
      elem_q     <= '0;
      idx_port_q <= '0;
      idx_slot_q <= '0;
      ld_out     <= '0;
      g_buf_vld  <= '0;
      g_buf_elem <= '0;
      g_buf_data <= '0;
      rl_elem    <= '0;
      rl_va      <= '0;
      b_elem     <= '0;
      b_va       <= '0;
      b_wr       <= '0;
      b_rd       <= '0;
      wq_cnt     <= '0;
      st_b_out   <= '0;
      wq_wr      <= '0;
      wq_rd      <= '0;
      rl_off     <= '0;
      rl_wr      <= '0;
      rl_rd      <= '0;
      for (int unsigned l = 0; l < LANES; l++) lstate[l] <= L_N;
    end else if (accept && !flush_i) begin
      // Every lane starts at element 0 of its own slice, and the state that belongs to the
      // previous operation is cleared here rather than in a separate pipeline. The counters
      // are only cleared when the unit is quiescent, which is what disp_ready_o guarantees.
      va_q       <= '0;
      paddr_q    <= '0;
      elem_q     <= '0;
      idx_port_q <= '0;
      idx_slot_q <= '0;
      ld_out     <= '0;
      g_buf_vld  <= '0;
      g_buf_elem <= '0;
      rl_elem    <= '0;
      rl_va      <= '0;
      b_wr       <= '0;
      b_rd       <= '0;
      wq_cnt     <= '0;
      st_b_out   <= '0;
      wq_wr      <= '0;
      wq_rd      <= '0;
      rl_wr      <= '0;
      rl_rd      <= '0;
      base_q     <= disp_req_i.rs1;
      vl_q       <= pass_vl_of(disp_req_i.vl, 3'd0, epg_shift_c);
      for (int unsigned l = 0; l < LANES; l++)
        lstate[l] <= (disp_ok && !disp_req_i.uses_mask &&
                      (pass_vl_of(disp_req_i.vl, 3'd0, epg_shift_c) >
                       (64'(l) * 64'(ELEMS << int'(epg_shift_c))))) ? L_A : L_N;
    end else if (!flush_i && pass_advance) begin
      // Next architectural register member of the group: clear per-pass transaction state
      // and start the new member's element stream.  The invariant (base, vl total, group
      // descriptors and prefetched mask) stays live across passes.
      va_q       <= '0;
      paddr_q    <= '0;
      elem_q     <= '0;
      idx_port_q <= '0;
      idx_slot_q <= '0;
      ld_out     <= '0;
      g_buf_vld  <= '0;
      g_buf_elem <= '0;
      rl_elem    <= '0;
      rl_va      <= '0;
      b_wr       <= '0;
      b_rd       <= '0;
      wq_cnt     <= '0;
      st_b_out   <= '0;
      wq_wr      <= '0;
      wq_rd      <= '0;
      rl_wr      <= '0;
      rl_rd      <= '0;
      vl_q       <= pass_vl_of(vl_total_q, pass_q + 3'd1, epg_shift_q);
      for (int unsigned l = 0; l < LANES; l++)
        lstate[l] <= (pass_vl_of(vl_total_q, pass_q + 3'd1, epg_shift_q) >
                      (64'(l) * 64'(lane_elems_q))) ? L_A : L_N;
    end else if (!flush_i && mk_finish) begin
      // The packed mask prefetch completed; now the pass-0 element stream can start.
      for (int unsigned l = 0; l < LANES; l++)
        lstate[l] <= (vl_q > (64'(l) * 64'(lane_elems_q))) ? L_A : L_N;
    end else begin
      for (int unsigned l = 0; l < LANES; l++) begin
        // A flush stops the element stream and nothing else: the counters, the beat
        // buffer and the write queue must keep retiring, because a beat or a W beat that
        // is already on the bus has to be accepted by somebody or the slave wedges.
        if (flush_i) begin
          lstate[l] <= L_N;
        end else if (lstate[l] != lstate_n[l]) begin
          lstate[l] <= lstate_n[l];
          if ((lstate[l] == L_A) && (lstate_n[l] == L_I)) begin
            idx_port_q[l] <= idx_port_c[l];
            idx_slot_q[l] <= idx_slot_c[l];
          end
          if ((lstate[l] == L_I) && (lstate_n[l] == L_T))
            va_q[l] <= get_elem(drain_data_i[idx_port_q[l]], idx_slot_q[l], idx_bits_q);
          if (lstate_n[l] == L_D)
            paddr_q[l] <= paddr_sel[l];
        end

        // Element index: one per completed issue, queue push, or skipped (masked/tail)
        // element.  Skipped elements never touch the bus.
        if (elem_skip[l] || ar_take[l] || wq_push[l])
          elem_q[l] <= elem_q[l] + ECNT_W'(1);

        // Gather: one credit per element, returned by the beat, and the beat's element
        // index is queued with its bus lane so a masked stream's holes cannot shift it.
        ld_out[l] <= ld_out[l] + CNT_W'(ar_take[l]) - CNT_W'(r_take[l]);
        if (ar_take[l]) begin
          rl_off[l][rl_wr[l]] <= xfer_bit_off(ar_addr);
          rl_elem[l][rl_wr[l]] <= elem_q[l];
          rl_va[l][rl_wr[l]]   <= va_sel[l];
          rl_wr[l]            <= ptr_inc(rl_wr[l]);
        end
        if (r_take[l]) rl_rd[l] <= ptr_inc(rl_rd[l]);

        // The beat buffer refills on the beat and empties on the grant in the same edge.
        // An aborted operation still accepts its beats (discarding them) so that the
        // slave can close the transaction. The payload is read from the lane the element's
        // address selected, not from lane 0: the other lanes belong to other addresses.
        if (r_take[l] && !abort_q && !r_err_now) begin
          g_buf_vld[l]  <= 1'b1;
          g_buf_elem[l] <= rl_elem[l][rl_rd[l]];
          g_buf_data[l] <= xfer_rdata(axi_rdata_i, rx_off, sew_bits_q);
        end else if (g_buf_take[l]) begin
          g_buf_vld[l] <= 1'b0;
        end

        // Scatter: push into the write queue, pop when the element's W is accepted, and
        // count the responses still owed.
        if (wq_push[l]) begin
          wq_addr[l][wq_wr[l]] <= paddr_q[l];
          wq_data[l][wq_wr[l]] <= get_elem(drain_data_i[l],
                                           elem_slot_of(elem_q[l], epg_shift_q),
                                           sew_bits_q);
          wq_va[l][wq_wr[l]]   <= va_sel[l];
          wq_elem[l][wq_wr[l]] <= elem_q[l];
          wq_wr[l]             <= ptr_inc(wq_wr[l]);
        end
        if (wq_pop[l]) wq_rd[l] <= ptr_inc(wq_rd[l]);
        // B-response metadata follows the write through AW and B in the same lane order.
        if (aw_fire && (w_lane == LANE_W'(l))) begin
          b_elem[l][b_wr[l]] <= wq_elem[l][wq_rd[l]];
          b_va[l][b_wr[l]]   <= wq_va[l][wq_rd[l]];
          b_wr[l]            <= ptr_inc(b_wr[l]);
        end
        if (b_take[l]) b_rd[l] <= ptr_inc(b_rd[l]);
        wq_cnt[l]   <= wq_cnt[l] + CNT_W'(wq_push[l]) - CNT_W'(wq_pop[l]);
        st_b_out[l] <= st_b_out[l] + CNT_W'(wq_pop[l]) - CNT_W'(b_take[l]);
      end
    end
  end

  // drain_valid_o is the registered enable of the drain port: data is on drain_data_i in
  // exactly the cycles it is high.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) drain_vld_q <= '0;
    else         drain_vld_q <= drain_en_o;
  end

  // ---------------------------------------------------------------------------
  // AR freeze: one register stage, cleared by the handshake or by the flush
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ar_pend_q <= 1'b0;
      ar_addr_q <= '0;
      ar_id_q   <= '0;
      ar_lane_q <= '0;
      ar_rr     <= '0;
    end else if (accept || pass_advance) begin
      ar_pend_q <= 1'b0;
      ar_rr     <= '0;
    end else begin
      // A presented AR cannot be withdrawn before ARREADY, including on a flush: an
      // asserted-but-unaccepted request is held until the slave takes it and its R beat
      // is drained by the abort path.
      ar_pend_q <= (ar_pend_q || ar_req) && !axi_arready_i;
      if (flush_i) ar_rr <= '0;
      if (ar_req && !axi_arready_i && !ar_pend_q) begin
        ar_addr_q <= paddr_sel[ar_gnt];
        ar_id_q   <= AXI_ID_W'(ar_gnt);
        ar_lane_q <= ar_gnt;
      end
      if (ar_fire) ar_rr <= LANE_W'((int'(ar_lane) + 1) % LANES);
    end
  end

  // ---------------------------------------------------------------------------
  // Write FSM: AW, then that element's single W beat, then the next element
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wq_state <= WQ_IDLE;
      w_lane   <= '0;
      wq_rr    <= '0;
    end else if (accept || pass_advance) begin
      // A new operation (or the next register-group pass) cannot start with the write path
      // busy (completion requires an empty queue), so this only restores the reset state;
      // a flush, in contrast, must *not* drop an AW whose W beat is still owed - a slave
      // waiting for that beat would never see it and the next operation would never get its
      // turn.
      wq_state <= WQ_IDLE;
      w_lane   <= '0;
      wq_rr    <= '0;
    end else begin
      // A lane is granted only in the idle state and holds the channel until its W beat
      // is accepted, so an AW and its data cannot be separated by another lane's.
      unique case (wq_state)
        WQ_IDLE: begin
          if (|wq_any_gnt) begin
            w_lane   <= wq_gnt;
            wq_state <= WQ_AW;
          end
        end
        WQ_AW: begin
          if (axi_awready_i) wq_state <= WQ_W;
        end
        WQ_W: begin
          if (axi_wready_i) begin
            wq_rr    <= LANE_W'((int'(w_lane) + 1) % LANES);
            wq_state <= WQ_IDLE;
          end
        end
        default: wq_state <= WQ_IDLE;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // L1 vTLB and the merged page-table-walk request
  //
  // One walk is outstanding at a time and it is tagged with the page under service, so a
  // lane that misses on that page waits for the fill instead of asking for a walk of its
  // own. That is the merge; there is no separate merge table because the tag is the whole
  // mechanism. A miss on a different page waits for the current walk to finish and is
  // looked up again afterwards - at most one page is in flight per unit, the same rule
  // sxrv_l2tlb applies to its three ports.
  // ---------------------------------------------------------------------------
  generate
    if (BYPASS) begin : gen_bypass
      // Phase 1: the address is physical, the page table does not exist and neither does
      // the walker. Nothing here is elaborated, so the core pays for no TLB at all.
      assign xl_ok       = '1;
      assign xl_ppn      = '0;
      assign xl_deny     = '0;
      assign xl_deny_va  = '0;
      assign walk_fault    = 1'b0;
      assign walk_fault_cause = 4'd0;
      assign walk_fault_va = '0;
      assign walk_fault_elem = '0;
      assign ptw_req_valid_o = 1'b0;
      assign ptw_req_vpn_o   = '0;
    end else begin : gen_vtlb
      logic [TLB_ENTRIES-1:0]            tlb_valid;
      logic [TLB_ENTRIES-1:0][VPN_W-1:0] tlb_vpn;
      logic [TLB_ENTRIES-1:0][PPN_W-1:0] tlb_ppn;      // leaf base PPN, sub-page bits cleared
      logic [TLB_ENTRIES-1:0][1:0]       tlb_size;
      logic [TLB_ENTRIES-1:0][2:0]       tlb_perms;
      // The access context the shared L2 TLB validated the page for: ASID, effective data
      // privilege, SUM, MXR and the load/store direction. A hit must match all of it, or a
      // read-only page cached for a load would answer a later store without asking the
      // permission check again, and a U-mode access could reuse an S-mode fill.
      localparam int unsigned CTX_W = 9 + 2 + 1 + 1 + 1;
      logic [TLB_ENTRIES-1:0][CTX_W-1:0] tlb_ctx;
      logic [CTX_W-1:0]                  ctx_cur;
      logic [CTX_W-1:0]                  walk_ctx_q;
      logic                              tlb_flush_pend;
      assign ctx_cur = {xlat_asid_i, xlat_priv_i, xlat_sum_i, xlat_mxr_i, op_store_q};
      logic [TLB_IDX_W-1:0]              tlb_rr;

      logic [LANES-1:0]            hit;
      logic [LANES-1:0][PPN_W-1:0] hit_ppn;
      logic [LANES-1:0][2:0]       hit_perms;

      // Superpage handling mirrors sxrv_xlate: the leaf's PPN carries no sub-page index,
      // so a hit folds the address's own VPN bits into the physical page number. A 4 KiB
      // leaf uses all 52 VPN bits; a 2 MiB leaf ignores the low 9 VPN bits and supplies
      // those 9 PPN bits from the address; a 1 GiB leaf ignores the low 18 VPN bits.
      function automatic logic [VPN_W-1:0] vpn_leaf_mask(input logic [1:0] size);
        case (size)
          2'b01:   vpn_leaf_mask = {VPN_W{1'b1}} << 9;
          2'b10:   vpn_leaf_mask = {VPN_W{1'b1}} << 18;
          default: vpn_leaf_mask = {VPN_W{1'b1}};
        endcase
      endfunction
      function automatic logic [PPN_W-1:0] ppn_fold_mask(input logic [1:0] size);
        case (size)
          2'b01:   ppn_fold_mask = PPN_W'((1 << 9) - 1);
          2'b10:   ppn_fold_mask = PPN_W'((1 << 18) - 1);
          default: ppn_fold_mask = '0;
        endcase
      endfunction

      typedef enum logic [1:0] {P_IDLE, P_REQ, P_WAIT} ptw_state_e;
      ptw_state_e        ptw_state;
      logic [VPN_W-1:0]  walk_vpn_q;
      logic [63:0]       walk_va_q;
      logic [15:0]       walk_elem_q;
      logic              walk_start;
      logic [LANE_W-1:0] walk_lane;
      logic [TLB_IDX_W-1:0] fill_idx;

      logic [2:0] need_perm;
      assign need_perm = op_store_q ? PERM_W : PERM_R;

      always_comb begin
        hit       = '0;
        hit_ppn   = '0;
        hit_perms = '0;
        for (int unsigned l = 0; l < LANES; l++) begin
          for (int unsigned e = 0; e < TLB_ENTRIES; e++) begin
            if (tlb_valid[e] &&
                (((va_vpn[l] ^ tlb_vpn[e]) & vpn_leaf_mask(tlb_size[e])) == '0) &&
                (tlb_ctx[e] == ctx_cur)) begin
              hit[l]       = 1'b1;
              hit_ppn[l]   = tlb_ppn[e] |
                             (PPN_W'(va_vpn[l]) & ppn_fold_mask(tlb_size[e]));
              hit_perms[l] = tlb_perms[e];
            end
          end
        end
      end

      always_comb begin
        for (int unsigned l = 0; l < LANES; l++) begin
          xl_ok[l]         = !xlat_en_i ||
                             (hit[l] && ((hit_perms[l] & need_perm) == need_perm));
          xl_ppn[l]        = hit_ppn[l];
          xl_deny[l]       = xlat_en_i && lane_run[l] && hit[l] &&
                             ((hit_perms[l] & need_perm) != need_perm) &&
                             ((lstate[l] == L_T) || (lstate[l] == L_W));
          xl_deny_va[l]    = va_sel[l];
        end
      end

      // Start a walk for the lowest-numbered lane waiting on a miss. A lane waiting on the
      // page already under service is not waiting *for a walk*, it is waiting for that
      // walk, and the state machine will not start a second one.
      always_comb begin
        walk_start = 1'b0;
        walk_lane  = '0;
        for (int unsigned l = 0; l < LANES; l++)
          if (xl_wait[l]) walk_start = 1'b1;
        for (int unsigned i = LANES; i > 0; i--) begin
          int unsigned k;
          k = int'(i) - 1;
          if (xl_wait[LANE_W'(k)]) walk_lane = LANE_W'(k);
        end
        if (!xlat_en_i) walk_start = 1'b0;
      end

      assign ptw_req_valid_o = (ptw_state == P_REQ);
      assign ptw_req_vpn_o   = walk_vpn_q;
      assign walk_fault      = (ptw_state == P_WAIT) && ptw_rsp_valid_i && ptw_rsp_fault_i;
      assign walk_fault_cause = ptw_rsp_cause_i;
      assign walk_fault_va   = walk_va_q;
      assign walk_fault_elem = walk_elem_q;

      assign fill_idx = tlb_rr;

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          ptw_state  <= P_IDLE;
          walk_vpn_q <= '0;
          walk_va_q  <= '0;
          walk_elem_q <= '0;
          tlb_valid  <= '0;
          tlb_vpn    <= '0;
          tlb_ppn    <= '0;
          tlb_size   <= '0;
          tlb_perms  <= '0;
          tlb_ctx    <= '0;
          walk_ctx_q <= '0;
          tlb_flush_pend <= 1'b0;
          tlb_rr     <= '0;
        end else begin
          unique case (ptw_state)
            P_IDLE: begin
              if (walk_start) begin
                // The address of the element that opens the walk is the one this unit
                // reports if the walk faults: a byte address inside the failing page.
                walk_vpn_q <= va_vpn[walk_lane];
                walk_ctx_q <= ctx_cur;
                walk_va_q  <= va_sel[walk_lane];
                walk_elem_q <= 16'(int'(pass_q) * int'(pass_elems_q) +
                                   int'(walk_lane) * int'(lane_elems_q) +
                                   int'(elem_q[walk_lane]));
                ptw_state  <= P_REQ;
              end
            end
            P_REQ: begin
              if (ptw_req_ready_i) ptw_state <= P_WAIT;
            end
            P_WAIT: begin
              if (ptw_rsp_valid_i) begin
                ptw_state <= P_IDLE;
                if (!ptw_rsp_fault_i && !tlb_flush_pend) begin
                  tlb_valid[fill_idx] <= 1'b1;
                  tlb_vpn[fill_idx]   <= walk_vpn_q;
                  // The walker folds the walked address's sub-page bits into its PPN; the
                  // base stored here clears them so the hit path can fold the *access's*
                  // own bits for a superpage leaf.
                  tlb_ppn[fill_idx]   <= ptw_rsp_ppn_i & ~ppn_fold_mask(ptw_rsp_size_i);
                  tlb_size[fill_idx]  <= ptw_rsp_size_i;
                  tlb_perms[fill_idx] <= WALK_PERMS;
                  tlb_ctx[fill_idx]   <= walk_ctx_q;
                  tlb_rr              <= TLB_IDX_W'((int'(fill_idx) + 1) % TLB_ENTRIES);
                end
              end
            end
            default: ptw_state <= P_IDLE;
          endcase

          // Flush drops translations as well as the walk, so an sfence on this unit and an
          // sfence on sxrv_l2tlb mean the same thing. `tlb_flush_i` is the sfence/satp event
          // from the shared translation context: it clears the vTLB without aborting an
          // operation, deferring the clear until the unit is idle if one is in flight.
          if (flush_i) begin
            ptw_state <= P_IDLE;
            tlb_valid <= '0;
            tlb_flush_pend <= 1'b0;
          end else if (tlb_flush_i) begin
            if (!busy_q) tlb_valid <= '0;
            else         tlb_flush_pend <= 1'b1;
          end else if (tlb_flush_pend && !busy_q) begin
            tlb_valid <= '0;
            tlb_flush_pend <= 1'b0;
          end
        end
      end
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // Simulation-only contract checks
  // ---------------------------------------------------------------------------
  // synopsys translate_off
  initial begin
    if ((LANES & (LANES - 1)) != 0) $fatal(1, "sxrv_holsu: LANES must be a power of two");
    if (AXI_DATA_W < ELEM_BITS)
      $fatal(1, "sxrv_holsu: AXI_DATA_W must carry one element");
    if ((AXI_DATA_W % 8) != 0) $fatal(1, "sxrv_holsu: AXI_DATA_W must be a byte multiple");
    if (OUTSTANDING < 1) $fatal(1, "sxrv_holsu: OUTSTANDING must be at least one");
    if ((OUTSTANDING & (OUTSTANDING - 1)) != 0)
      $fatal(1, "sxrv_holsu: OUTSTANDING must be a power of two");
    if (ELEMS < 2) $fatal(1, "sxrv_holsu: ELEMS must be at least two");
    if (!BYPASS && ((TLB_ENTRIES & (TLB_ENTRIES - 1)) != 0))
      $fatal(1, "sxrv_holsu: TLB_ENTRIES must be a power of two");
    if (!BYPASS && (TLB_ENTRIES < 8)) $fatal(1, "sxrv_holsu: the vTLB needs at least 8 entries");
  end

  logic [LANES-1:0][MAX_LANE_ELEMS-1:0] fill_seen;      // per-pass duplicate-fill detector
  logic [LANES-1:0][ECNT_W-1:0]         fill_loc_elem_c;
  logic [LANES-1:0]                     fill_any;
  logic                                 req_owed;       // accepted, not yet completed

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      int unsigned first_b, slot_i;
      logic found;
      fill_any[l] = fill_en_o[l] && fill_ready_i[l];
      first_b = 0;
      found   = 1'b0;
      for (int unsigned b = 0; b < 8; b++) begin
        if (fill_be_o[l][b] && !found) begin
          first_b = b;
          found   = 1'b1;
        end
      end
      slot_i = first_b >> int'(data_size_log_q);
      fill_loc_elem_c[l] = ECNT_W'((int'(fill_elem_o[l]) << int'(epg_shift_q)) + slot_i);
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fill_seen <= '0;
      req_owed  <= 1'b0;
    end else if (accept) begin
      // A completion and the accept of the next request may land in the same cycle: the
      // unit is idle for that whole cycle, so it is a legal hand-off. A fill presented in
      // that cycle belongs to the operation being replaced - it is the last beat of a
      // drained abort - and is not counted against the new one, which cannot have produced
      // a fill of its own in its first cycle.
      if (req_owed && !done_valid_o)
        $fatal(1, "sxrv_holsu: accepted a request before the previous one completed");
      fill_seen <= '0;
      req_owed  <= 1'b1;
    end else begin
      if (done_valid_o) begin
        if (!req_owed) $fatal(1, "sxrv_holsu: completion without an accepted request");
        req_owed <= 1'b0;
      end
      // A flush withdraws the operation without completing it, so nothing is owed.
      if (flush_i) req_owed <= 1'b0;

      for (int unsigned l = 0; l < LANES; l++) begin
        if (fill_any[l]) begin
          if (fill_loc_elem_c[l] >= ECNT_W'(MAX_LANE_ELEMS) ||
              fill_seen[l][LEL_W'(fill_loc_elem_c[l])])
            $fatal(1, "sxrv_holsu: fill of lane %0d element %0d repeated/out of range", l,
                   fill_loc_elem_c[l]);
          fill_seen[l][LEL_W'(fill_loc_elem_c[l])] <= 1'b1;
        end
      end

      // At each pass boundary every destination element the policy requires must have been
      // written exactly once: selected active elements by the beat path, prestart/masked/
      // tail elements by the completion pass (ones for agnostic, old value for undisturbed).
      // A scatter writes no destination, so no fill is expected.
      if (pass_advance || op_finish) begin
        for (int unsigned l = 0; l < LANES; l++) begin
          for (int unsigned e = 0; e < MAX_LANE_ELEMS; e++) begin
            automatic int unsigned g = int'(pass_q) * int'(pass_elems_q) +
                                       l * int'(lane_elems_q) + e;
            automatic logic sel, pres, exp_fill;
            if (e < int'(lane_elems_q)) begin
              sel = elem_selected(g);
              pres = elem_preserve(g);
              exp_fill = !op_store_q && writes_vreg_q &&
                         (sel || !pres || (olddst_cur != dreg_cur));
            end else begin
              exp_fill = 1'b0;
            end
            if (fill_seen[l][e] !== exp_fill)
              $fatal(1, "sxrv_holsu: pass %0d lane %0d element %0d fill=%0b expected=%0b",
                     pass_q, l, e, fill_seen[l][e], exp_fill);
          end
        end
        if (pass_advance) fill_seen <= '0;
      end
    end
  end

  // Payload shape and handshake discipline of the AXI channels we drive.
  logic [31:0] ar_wait_addr_q;
  logic        ar_wait_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ar_wait_q      <= 1'b0;
      ar_wait_addr_q <= '0;
    end else begin
      ar_wait_q <= axi_arvalid_o && !axi_arready_i;
      if (axi_arvalid_o && !axi_arready_i) ar_wait_addr_q <= axi_araddr_o;
      if (ar_wait_q) begin
        if (!axi_arvalid_o) $fatal(1, "sxrv_holsu: ARVALID withdrawn before ARREADY");
        if (axi_araddr_o !== ar_wait_addr_q)
          $fatal(1, "sxrv_holsu: AR payload changed while waiting");
      end
    end
  end

  always_ff @(posedge clk_i) begin
    if (r_fire) begin
      if (ld_out[rx_lane] == '0)
        $fatal(1, "sxrv_holsu: R beat for lane %0d with no transaction open", rx_lane);
      if (axi_rlast_i !== 1'b1) $fatal(1, "sxrv_holsu: RLAST low on a one-beat burst");
    end
    if (axi_awvalid_o && axi_awready_i) begin
      if ((axi_awlen_o !== 8'd0) || (axi_awsize_o !== data_size_log_q) ||
          (axi_awburst_o !== 2'b01))
        $fatal(1, "sxrv_holsu: AW payload is not one element-sized INCR beat");
      if (wq_cnt[w_lane] == '0)
        $fatal(1, "sxrv_holsu: AW for lane %0d with an empty write queue", w_lane);
    end
    if (axi_wvalid_o && axi_wready_i) begin
      // The narrow-transfer rule on the write side, as properties rather than by
      // recomputing the assignment: one element's worth of strobes, all of them under the
      // lane of the address this entry announced, the payload inside that lane, and no
      // data outside a strobe.
      if ($countones(axi_wstrb_o) != (1 << int'(data_size_log_q)))
        $fatal(1, "sxrv_holsu: %0d byte strobes on a %0d-byte beat", $countones(axi_wstrb_o),
               1 << int'(data_size_log_q));
      if (axi_wstrb_o !== xfer_wstrb(axi_awaddr_o, sew_bits_q))
        $fatal(1, "sxrv_holsu: WSTRB %h is not the lane of address %h", axi_wstrb_o,
               axi_awaddr_o);
      if (xfer_rdata(axi_wdata_o, xfer_bit_off(axi_awaddr_o), sew_bits_q) !==
          (wq_data[w_lane][wq_rd[w_lane]] & elem_mask_bits(sew_bits_q)))
        $fatal(1, "sxrv_holsu: WDATA does not carry the payload on the strobed lane");
      for (int unsigned b = 0; b < WAS_W; b++)
        if (!axi_wstrb_o[b] && (axi_wdata_o[b*8 +: 8] !== 8'h00))
          $fatal(1, "sxrv_holsu: WDATA byte %0d is driven outside WSTRB", b);
      if (axi_wlast_o !== 1'b1) $fatal(1, "sxrv_holsu: WLAST low on a one-beat burst");
    end
    if (b_fire) begin
      if (st_b_out[b_lane] == '0)
        $fatal(1, "sxrv_holsu: B response for lane %0d with no write outstanding", b_lane);
    end
    if (ar_fire) begin
      if (ld_out[ar_lane] == CNT_W'(OUTSTANDING))
        $fatal(1, "sxrv_holsu: lane %0d issued beyond the outstanding bound", ar_lane);
      if (axi_arsize_o !== data_size_log_q)
        $fatal(1, "sxrv_holsu: AR size does not match the element width");
    end
    for (int unsigned l = 0; l < LANES; l++)
      if (wq_push[l] && (wq_cnt[l] == CNT_W'(OUTSTANDING)))
        $fatal(1, "sxrv_holsu: lane %0d pushed past the write queue depth", l);
    // The capture side of the drain port must line up with the address side it belongs to.
    for (int unsigned l = 0; l < LANES; l++)
      if (drain_valid_o[l] &&
          !(lstate[l] == L_P || idx_resp_phys_c[l] || mk_busy ||
            (cf_state_q == CF_CAPTURE)))
        $fatal(1, "sxrv_holsu: drain data returned for lane %0d outside a capture cycle", l);
  end

  always_ff @(posedge clk_i) begin
    if (accept) begin
      if (disp_req_i.op !== sxrv_pkg::sxrv_decode(disp_req_i.instr).op)
        $fatal(1, "sxrv_holsu: dispatch op %0d does not match the instruction word's %0d",
               disp_req_i.op, sxrv_pkg::sxrv_decode(disp_req_i.instr).op);
      // vl is obeyed, so a shorter operation is a shorter transaction stream rather than
      // a note in the log.  The architectural limit is LMUL*VLEN/SEW = LMUL group members
      // times the per-register element count.
      if (disp_ok && (disp_req_i.vl > (64'(lmul_regs_now) *
                                       (64'(OP_ELEMS) << int'(epg_shift_c)))))
        $fatal(1, "sxrv_holsu: vl=%0d is longer than the %0d elements of the LMUL group",
               disp_req_i.vl, 64'(lmul_regs_now) * (64'(OP_ELEMS) << int'(epg_shift_c)));
    end
    if (accept && !disp_ok)
      $display("sxrv_holsu: faulting dispatch that is not an indexed access (instr=%h)",
               disp_req_i.instr);
    if (!BYPASS) begin
      if ((walk_fault || (|xl_deny)) && !busy_q)
        $fatal(1, "sxrv_holsu: translation fault with no operation in flight");
      // The 32-bit master can carry twenty bits of PPN and no more: a walker that answers
      // above that would have its address silently aliased by the truncation in phys_addr.
      if (ptw_rsp_valid_i && !ptw_rsp_fault_i &&
          (64'(ptw_rsp_ppn_i) > 64'h0000_0000_000F_FFFF))
        $fatal(1, "sxrv_holsu: the walker returned PPN %h, above the master's reach",
               ptw_rsp_ppn_i);
    end
  end
  // synopsys translate_on

endmodule

`endif
