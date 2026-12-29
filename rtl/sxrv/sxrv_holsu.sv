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
// permutation. Each element is one AXI4 transaction: ARLEN = 0, AXSIZE = log2(8) = 3, INCR.
//
// The narrow-transfer rule. An eight-byte transfer at address A occupies the eight bus byte
// lanes that start at A modulo the bus width, because a bus lane is a fixed address offset
// inside the aligned bus-width window and not a position relative to A. At 512 bits that is
// byte lane 8*(A[5:3]), so the master drives WSTRB = 8'hFF << (8*A[5:3]) with the payload on
// those lanes and no other, and the slave returns a read on the same lanes, which the unit
// extracts. elem_lane() is the entire rule - (A / ELEM_BYTES) mod the number of element
// lanes in the bus - so it is one expression of the address and stays correct for any
// AXI_DATA_W that is a power-of-two multiple of the element. A scatter's W beat takes its
// lane from the address already in the write queue, so the strobes and the payload cannot
// disagree with the AW that opened the entry. A gather's beat arrives long after its AR, so
// each lane keeps the bus offset of its outstanding transactions in rl_off[]: one entry per
// credit in ld_out, pushed by the AR handshake and retired by the beat. What is deliberately
// not modelled is a transfer that straddles two lanes: the unit $fatals on any address that
// is not an eight-byte multiple, so its transfers are always aligned and always fit inside
// one lane, and the "split the first beat of an unaligned burst" half of the rule has no
// case to describe here.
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
// gather at OPC_LOAD_FP (0x07) or at OPC_OP_V (0x57, the form sxrv_decode turns into
// OP_VGATHER today), and a scatter at OPC_STORE_FP (0x27). sxrv_pkg has no OP_VSCATTER and
// its op_e has no free encoding, so the direction is read from the instruction word and
// disp_req_i.op is only cross-checked against sxrv_decode. Register roles follow RVV:
// standard RVV roles: a gather reads its offsets from the vs2 field (pr_src2) and writes vd
// (pr_dst); a scatter reads its offsets from the same field and its data from vs3, which is
// the word's [11:7] field and reaches the unit on pr_acc, allocating no destination at all.
//
// VRF ports. The fill port is a write port of the file (request plus per-lane grant); the
// drain port is a synchronous read port with one cycle of latency, and drain_valid_o is that
// enable one cycle later, so a consumer never has to guess when the data is there. This unit
// arbitrates neither port against the HBLSU: a core in which both can be live at the same
// time has to own that arbitration, which is why the ports are passed out unchanged.
//
// Address semantics. An indexed element address is X[rs1] + offset[i] - the scalar base
// plus the offset element, both 64 bits, no scaling (the offsets are byte offsets, and
// with SEW = 64 the index element is already the widest the ISA defines). The base is
// latched from the dispatch packet, the offset comes from the vector register on the drain
// port, and va_q freezes the *offset* so that a parked lane re-adds the same base instead
// of adding it twice. While the encoding was private this unit read the offsets as
// addresses, which is right only for a zero base register; that is now a bug fix and not
// a Phase 2 feature.
//
// vl is obeyed. Block interleaving gives lane l the element window [l*ELEMS, (l+1)*ELEMS),
// and vl cuts each window somewhere: lane l issues exactly clamp(vl - l*ELEMS, 0, ELEMS)
// transactions, so a short operation is a short transaction stream, an element above vl is
// never fetched and never filled, and vl = 0 issues nothing at all. What is still missing is
// the mask - vm = 0 does not decode - so an element is either inside vl or not present.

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
    // Whole granules: this unit refuses SEW 32 until the gather address arithmetic carries the
    // element width, so a fill is always both halves of a granule.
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
    input  logic                  ptw_rsp_fault_i,
    // AXI4 master, one 8-byte transaction per element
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
  localparam int unsigned ECNT_W     = $clog2(ELEMS + 1);         // 0 .. ELEMS
  localparam int unsigned PTR_W      = (OUTSTANDING > 1) ? $clog2(OUTSTANDING) : 1;
  localparam int unsigned TLB_IDX_W  = (TLB_ENTRIES > 1) ? $clog2(TLB_ENTRIES) : 1;
  localparam int unsigned SIZE_LOG   = $clog2(ELEM_BITS / 8);     // AXSIZE of one element
  localparam int unsigned ELEM_BYTES = ELEM_BITS / 8;             // 8
  localparam int unsigned BUS_IDX_W  = $clog2(BUS_BYTES);         // byte offset width
  localparam int unsigned BIT_IDX_W  = $clog2(AXI_DATA_W);        // bit offset width
  localparam int unsigned NARROW_W   = BUS_IDX_W - SIZE_LOG;      // element lanes in the bus
  localparam int unsigned WAS_W      = AXI_DATA_W / 8;            // WSTRB width
  localparam int unsigned OP_ELEMS   = LANES * ELEMS;
  localparam logic [2:0]  PERM_R     = 3'b001;
  localparam logic [2:0]  PERM_W     = 3'b010;

  // ---------------------------------------------------------------------------
  // AXI4 narrow-transfer lane selection
  //
  // A bus byte lane is a fixed address offset inside the aligned bus-width window, not a
  // position measured from the transaction's address, so an element at address a occupies
  // the lanes that start at (a mod BUS_BYTES). The address is aligned to the element size
  // (the AXI4 alignment rule, and an assertion below), which makes that offset a whole
  // number of element lanes and keeps the payload inside one lane. At 512 bits this is
  // byte lane 8*(a[5:3]); written against the parameters so a different AXI_DATA_W needs
  // no edit here.
  // ---------------------------------------------------------------------------
  // The byte lane index, 0 .. (BUS_BYTES / ELEM_BYTES) - 1: which element lane of the bus.
  function automatic logic [NARROW_W-1:0] elem_lane(input logic [31:0] addr);
    return addr[SIZE_LOG +: NARROW_W];
  endfunction

  // The byte offset of that lane inside the bus, which is where its WSTRB bits are: 0, 8,
  // ... 56 at 512 bits. A strobe vector has one bit per byte lane, so this is also the bit
  // index into WSTRB - and it is *not* the bit index into the data bus.
  function automatic logic [BUS_IDX_W-1:0] elem_lane_byte(input logic [31:0] addr);
    return BUS_IDX_W'(elem_lane(addr)) * BUS_IDX_W'(ELEM_BYTES);
  endfunction

  // ... and the bit offset of the same lane in the data bus, which is eight times that and
  // therefore needs a wider index than a byte offset: 448 does not fit in the six bits a
  // 64-byte bus needs for a byte. The two are separate functions because confusing them
  // shifts a payload by a factor of eight, and a narrow return type here silently turns
  // every lane above lane 0 into lane 0.
  function automatic logic [BIT_IDX_W-1:0] elem_lane_bit(input logic [31:0] addr);
    return BIT_IDX_W'(elem_lane_byte(addr)) << SIZE_LOG;
  endfunction

  // The write strobes of that transfer: the eight element lanes it covers and no others.
  function automatic logic [WAS_W-1:0] elem_wstrb(input logic [31:0] addr);
    logic [WAS_W-1:0] strb;
    strb = '0;
    strb[elem_lane_byte(addr) +: ELEM_BYTES] = '1;
    return strb;
  endfunction

  // The same selection on the write data bus: the payload on the lane of its address, and
  // zero on the lanes the strobes do not cover.
  function automatic logic [AXI_DATA_W-1:0] elem_wdata(input logic [ELEM_BITS-1:0] data,
                                                       input logic [31:0] addr);
    return AXI_DATA_W'(data) << elem_lane_bit(addr);
  endfunction

  // ... and on the read data bus: the payload taken from the lane its address selected,
  // which is the whole of what the master is allowed to read back from a narrow beat.
  function automatic logic [ELEM_BITS-1:0] elem_rdata(input logic [AXI_DATA_W-1:0] bus,
                                                      input logic [BIT_IDX_W-1:0] off);
    logic [AXI_DATA_W-1:0] lane;
    lane = bus >> off;
    return lane[ELEM_BITS-1:0];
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
  logic             op_store_q;
  // The commit latch. Set when the grant names the operation this unit holds; cleared by an accept and
  // by the kill, like every other piece of per-operation state here.
  logic             st_go_q;
  logic [REG_W-1:0] areg_q;        // register that holds the element addresses
  logic [REG_W-1:0] dreg_q;        // gather destination
  // Base and length, latched at dispatch. An indexed access is X[rs1] + index, not the
  // index alone: the register the offsets live in is a *vector*, and RVV defines the
  // element address as the scalar base plus the offset element. Reading the offsets as
  // addresses - which this unit did while the encoding was private - is only correct
  // when rs1 happens to be zero, and a compiler that leaves a live pointer in the base
  // register gets a silent wild access instead of a gather.
  logic [63:0]      base_q;
  logic [63:0]      vl_q;          // elements the operation may touch
  logic             accept;

  assign disp_ready_o = !busy_q;
  assign accept       = disp_valid_i && disp_ready_o;

  // Direction from the major opcode, operation from funct6 - the convention sxrv_pkg uses
  // for F6_VLD/F6_VST. The OP-V form is accepted because that is what sxrv_decode turns
  // into OP_VGATHER today, and OPC_LOAD_FP because RVV will encode indexed loads there.
  logic [6:0] instr_opc;
  logic       instr_indexed;
  logic       instr_store;
  logic       disp_ok;

  assign instr_opc     = disp_req_i.instr[6:0];
  assign instr_indexed = (disp_req_i.instr[14:12] == sxrv_pkg::F3_VECTOR) &&
                         (disp_req_i.instr[31:26] == sxrv_pkg::F6_VGATHER);
  assign instr_store   = (instr_opc == sxrv_pkg::OPC_STORE_FP);
  // The unit moves 8-byte elements, so a 32-bit element vtype is a transfer it would get exactly
  // wrong. It is classified as unsupported here and faults precisely on the instruction word,
  // the same path an unclassified form takes, rather than moving eight bytes per four-byte
  // element. The gate comes off when the element width reaches the address arithmetic.
  //
  // The width asked about is the *implemented* one, not the architectural one: the narrow
  // widths are not accepted by the resolver, so they never reach the unit through the machine,
  // and an unset vtype field reads as zero - which is SEW 8 architecturally and 64 by the
  // machine's own set of widths.
  logic       sew_ok;
  // vstart >= vl makes the operation update nothing; treat it as zero length.
  logic [63:0] eff_vl;
  assign eff_vl = (64'(disp_req_i.vstart) >= disp_req_i.vl) ? 64'd0 : disp_req_i.vl;
  assign sew_ok        = (sxrv_pkg::sxrv_vtype_sew_impl(disp_req_i.vtype) == sxrv_pkg::ELEN_MAX);
  logic lmul_ok;
  logic [6:0] lmul8;
  assign lmul8   = sxrv_pkg::sxrv_vtype_lmul8(disp_req_i.vtype);
  assign lmul_ok = (lmul8 != 7'd0) && (lmul8 <= 7'd8);
  assign disp_ok       = instr_indexed && sew_ok && lmul_ok &&
                         ((instr_opc == sxrv_pkg::OPC_LOAD_FP) ||
                          (instr_opc == sxrv_pkg::OPC_STORE_FP) ||
                          (instr_opc == sxrv_pkg::OPC_OP_V));

  // ---------------------------------------------------------------------------
  // Per-lane element sequencing
  //
  //   L_A     present the address element to the VRF read port
  //   L_T     the address is on the port: translate it and try to issue
  //   L_W     parked: the address is held in va_q and retried every cycle
  //   L_D     present the data element to the VRF read port (scatter only)
  //   L_P     the data is on the port: push {physical address, data} into the queue
  //   L_N     the element stream for this lane is finished
  //
  // L_T and L_W are one state split in two so that the address can be used in the cycle
  // the read port returns it: in L_T the value is still on drain_data_i, from L_W on it is
  // in va_q. That split is a whole cycle per element and costs one 64-bit register.
  // ---------------------------------------------------------------------------
  typedef enum logic [2:0] {L_A, L_T, L_W, L_D, L_P, L_N} lane_state_e;

  lane_state_e          lstate [LANES];
  lane_state_e          lstate_n [LANES];
  logic [LANES-1:0]     lane_run;
  logic [LANES-1:0]     drain_vld_q;
  logic [LANES-1:0][63:0]    va_q;          // the element address being translated
  logic [LANES-1:0][31:0]    paddr_q;       // its physical address, once translated
  logic [LANES-1:0][ECNT_W-1:0] elem_q;     // the element this lane is on

  // Gather bookkeeping, per lane: transactions issued and not yet closed, the element the
  // next returning beat belongs to, and the one-element beat buffer.
  logic [LANES-1:0][CNT_W-1:0]  ld_out;
  logic [LANES-1:0][ECNT_W-1:0] g_elem;
  logic [LANES-1:0]             g_buf_vld;
  logic [LANES-1:0][ECNT_W-1:0] g_buf_elem;
  logic [LANES-1:0][63:0]       g_buf_data;

  // Scatter bookkeeping, per lane: a queue of {physical address, data} waiting to be
  // issued, a count of it, and the responses still owed by the slave.
  logic [LANES-1:0][CNT_W-1:0]  wq_cnt;
  logic [LANES-1:0][CNT_W-1:0]  st_b_out;
  logic [LANES-1:0][PTR_W-1:0]  wq_wr, wq_rd;
  logic [31:0]                  wq_addr [LANES][OUTSTANDING];
  logic [63:0]                  wq_data [LANES][OUTSTANDING];

  assign lane_run = {LANES{busy_q && !abort_q}};

  // ---------------------------------------------------------------------------
  // Address presented to the translation stage
  // ---------------------------------------------------------------------------
  logic [LANES-1:0][63:0]      idx_sel;    // the offset element, before the base
  logic [LANES-1:0][63:0]      va_sel;     // base + offset: the element's virtual address
  logic [LANES-1:0][VPN_W-1:0] va_vpn;

  // The offset sits on the drain port in L_T and in va_q afterwards, so keeping the
  // *offset* frozen and adding the base on the way out means a parked lane cannot add the
  // base twice. va_q therefore holds what the state machine froze - an offset - and the
  // address is one sum in front of the translation stage.
  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      idx_sel[l] = (lstate[l] == L_T) ? drain_data_i[l] : va_q[l];
      va_sel[l]  = base_q + idx_sel[l];
      va_vpn[l]  = va_sel[l][63:12];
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
  logic [63:0]                  walk_fault_va;
  logic                         abort_req;
  logic [63:0]                  abort_va;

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
    for (int unsigned l = 0; l < LANES; l++) begin
      if (xl_deny[l] && !abort_req) begin
        abort_req = 1'b1;
        abort_va  = xl_deny_va[l];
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
    return BYPASS ? 32'(va) : 32'({ppn, va[11:0]});
  endfunction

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
                   xl_ok[l] && (ld_out[l] != CNT_W'(OUTSTANDING));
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
  assign axi_arsize_o  = 3'(SIZE_LOG);                      // eight bytes
  assign axi_arburst_o = 2'b01;                             // INCR

  assign ar_fire = ar_valid && axi_arready_i;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) ar_take[l] = ar_fire && (ar_lane == LANE_W'(l));
  end

  // ---------------------------------------------------------------------------
  // R channel: the RID names the lane, and one transaction per element means the beat is
  // the element. Responses on one ID stay ordered, so a lane's beats arrive in element
  // order and g_elem is the only index the unit needs.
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
  logic [LANES-1:0] fill_take;

  always_comb begin
    fill_en_o   = '0;
    fill_reg_o  = '0;
    fill_elem_o = '0;
    fill_data_o = '0;
    fill_be_o   = '1;
    for (int unsigned l = 0; l < LANES; l++) begin
      fill_en_o[l]   = g_buf_vld[l];
      fill_reg_o[l]  = dreg_q;
      fill_elem_o[l] = ELEM_W'(g_buf_elem[l]);
      fill_data_o[l] = g_buf_data[l];
      fill_take[l]   = g_buf_vld[l] && fill_ready_i[l];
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

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      drain_en_o[l]   = lane_run[l] && ((lstate[l] == L_A) || (lstate[l] == L_D));
      drain_reg_o[l]  = (lstate[l] == L_D) ? dreg_q : areg_q;
      drain_elem_o[l] = ELEM_W'(elem_q[l]);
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
  logic [LANES-1:0]      b_take;

  typedef enum logic [1:0] {WQ_IDLE, WQ_AW, WQ_W} wq_state_e;
  wq_state_e wq_state;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      st_cand[l] = lane_run[l] && op_store_q &&
                   ((lstate[l] == L_T) || (lstate[l] == L_W)) &&
                   xl_ok[l] &&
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
  assign axi_awsize_o  = 3'(SIZE_LOG);
  assign axi_awburst_o = 2'b01;                             // INCR

  // One beat per transaction, so WLAST is WVALID, and the payload comes from the queue
  // entry whose AW is already on the bus: no element can be reordered inside a lane. The
  // strobes and the payload lane both come from that same entry's address, so what the
  // master strobes and where it puts the bytes cannot drift apart from the address it
  // announced.
  assign axi_wvalid_o = (wq_state == WQ_W) && st_go_q;
  assign axi_wlast_o  = (wq_state == WQ_W);
  assign axi_wstrb_o  = elem_wstrb(axi_awaddr_o);
  assign axi_wdata_o  = elem_wdata(wq_data[w_lane][wq_rd[w_lane]], axi_awaddr_o);

  assign axi_bready_o = (|st_b_out);
  assign b_lane       = axi_bid_i[LANE_W-1:0];
  assign b_fire       = axi_bvalid_i && axi_bready_o;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) b_take[l] = b_fire && (b_lane == LANE_W'(l));
  end

  assign wq_pop_ev = (wq_state == WQ_W) && axi_wready_i;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) wq_pop[l] = wq_pop_ev && (w_lane == LANE_W'(l));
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
    logic [63:0] lo;
    logic [63:0] hi;
    begin
      lo = 64'(l) * 64'(ELEMS);
      hi = lo + 64'(ELEMS);
      if (vl_q >= hi)       return ECNT_W'(ELEMS);
      else if (vl_q <= lo)  return '0;
      else                  return ECNT_W'(vl_q - lo);
    end
  endfunction

  function automatic bit last_elem(input int unsigned l);
    return ((elem_q[l] + ECNT_W'(1)) >= lane_ecnt(l));
  endfunction

  always_comb begin
    lstate_n   = lstate;
    wq_push    = '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      if (!lane_run[l] || (lane_ecnt(l) == '0)) begin
        lstate_n[l] = L_N;        // abort, idle, or nothing of this lane is inside vl
      end else begin
        unique case (lstate[l])
          L_A: lstate_n[l] = L_T;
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
          L_D: lstate_n[l] = L_P;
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

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      lane_n[l]   = (lstate[l] == L_N);
      ld_quiet[l] = (ld_out[l] == '0) && !g_buf_vld[l];
      st_quiet[l] = (wq_cnt[l] == '0) && (st_b_out[l] == '0);
    end
  end

  assign op_finish  = busy_q && !abort_q && (&lane_n) && (&ld_quiet) && (&st_quiet);
  assign abort_done = abort_q && (&lane_n) && (&ld_quiet) && (&st_quiet);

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
      op_store_q   <= 1'b0;
      areg_q       <= '0;
      dreg_q       <= '0;
      done_valid_o <= 1'b0;
      done_o       <= '0;
    end else begin
      // One pulse, one operation: the only completion this unit emits.
      done_valid_o <= 1'b0;
      done_o.data  <= '0;
      done_o.fault <= 1'b0;
      done_o.tval  <= '0;

      if (flush_i) begin
        // The sequencer's kill: drop the element streams and translations, keep the
        // counters, and go idle without completing anything once the bus is quiet.
        abort_q <= busy_q;
        fault_q <= 1'b0;
      end else if (accept) begin
        busy_q     <= 1'b1;
        abort_q    <= 1'b0;
        fault_q    <= 1'b0;
        idx_q      <= disp_req_i.idx;
        xid_q      <= disp_req_i.xid;
        op_store_q <= instr_store;
        // Standard RVV roles, identical for gather and scatter: the offsets are the vs2
        // field (pr_src2) and a store's data register is vs3, which is the *destination*
        // field [11:7] of the word and therefore arrives on pr_acc, not on a source port.
        // A store allocates no destination, so pr_dst means nothing to a scatter and
        // reading it here would drain whatever the allocator last handed out.
        areg_q     <= REG_W'(disp_req_i.pr_src2_g.r[0]);
        dreg_q     <= REG_W'(instr_store ? disp_req_i.pr_old_g.r[0] : disp_req_i.pr_dst_g.r[0]);
        if (!disp_ok) begin
          // Not an indexed access this unit can classify: complete at once with the
          // instruction word, like sxrv_vfu, rather than hold the queue behind it.
          busy_q       <= 1'b0;
          done_valid_o <= 1'b1;
          done_o.idx   <= disp_req_i.idx;
          done_o.xid   <= disp_req_i.xid;
          done_o.fault <= 1'b1;
          done_o.tval  <= {32'h0, disp_req_i.instr};
        end
      end else if (op_finish) begin
        busy_q       <= 1'b0;
        done_valid_o <= 1'b1;
        done_o.idx   <= idx_q;
        done_o.xid   <= xid_q;
      end else if (abort_req) begin
        // A translation or protection fault: stop the element stream, report when quiet.
        abort_q <= 1'b1;
        fault_q <= 1'b1;
        tval_q  <= abort_va;
      end else if (abort_done) begin
        busy_q <= 1'b0;
        abort_q <= 1'b0;
        if (fault_q) begin
          done_valid_o <= 1'b1;
          done_o.idx   <= idx_q;
          done_o.xid   <= xid_q;
          done_o.fault <= 1'b1;
          done_o.tval  <= tval_q;
        end
        fault_q <= 1'b0;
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
      ld_out     <= '0;
      g_elem     <= '0;
      g_buf_vld  <= '0;
      g_buf_elem <= '0;
      g_buf_data <= '0;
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
      ld_out     <= '0;
      g_elem     <= '0;
      g_buf_vld  <= '0;
      g_buf_elem <= '0;
      wq_cnt     <= '0;
      st_b_out   <= '0;
      wq_wr      <= '0;
      wq_rd      <= '0;
      rl_wr      <= '0;
      rl_rd      <= '0;
      base_q     <= disp_req_i.rs1;
      vl_q       <= eff_vl;
      for (int unsigned l = 0; l < LANES; l++)
        lstate[l] <= (disp_ok && (eff_vl > (64'(l) * 64'(ELEMS)))) ? L_A : L_N;
    end else begin
      for (int unsigned l = 0; l < LANES; l++) begin
        // A flush stops the element stream and nothing else: the counters, the beat
        // buffer and the write queue must keep retiring, because a beat or a W beat that
        // is already on the bus has to be accepted by somebody or the slave wedges.
        if (flush_i) begin
          lstate[l] <= L_N;
        end else if (lstate[l] != lstate_n[l]) begin
          lstate[l] <= lstate_n[l];
          if (lstate_n[l] == L_W || lstate_n[l] == L_D)
            va_q[l] <= idx_sel[l];       // freeze the offset the arbiter did not take
          if (lstate_n[l] == L_D)
            paddr_q[l] <= paddr_sel[l];
        end

        // Element index: one per completed issue or queue push.
        if (ar_take[l] || wq_push[l])
          elem_q[l] <= elem_q[l] + ECNT_W'(1);

        // Gather: one credit per element, returned by the beat, and the beat's element
        // index is the one the stream handed out. The lane offset travels with the credit:
        // the AR handshake pushes the offset of the address it announced, and the beat
        // pops the oldest one, which is its own because a lane's beats stay in order.
        ld_out[l] <= ld_out[l] + CNT_W'(ar_take[l]) - CNT_W'(r_take[l]);
        if (ar_take[l]) begin
          rl_off[l][rl_wr[l]] <= elem_lane_bit(ar_addr);
          rl_wr[l]            <= ptr_inc(rl_wr[l]);
        end
        if (r_take[l]) rl_rd[l] <= ptr_inc(rl_rd[l]);
        if (r_take[l]) g_elem[l] <= g_elem[l] + ECNT_W'(1);

        // The beat buffer refills on the beat and empties on the grant in the same edge.
        // An aborted operation still accepts its beats (discarding them) so that the
        // slave can close the transaction. The payload is read from the lane the element's
        // address selected, not from lane 0: the other lanes belong to other addresses.
        if (r_take[l] && !abort_q) begin
          g_buf_vld[l]  <= 1'b1;
          g_buf_elem[l] <= g_elem[l];
          g_buf_data[l] <= elem_rdata(axi_rdata_i, rx_off);
        end else if (fill_take[l]) begin
          g_buf_vld[l] <= 1'b0;
        end

        // Scatter: push into the write queue, pop when the element's W is accepted, and
        // count the responses still owed.
        if (wq_push[l]) begin
          wq_addr[l][wq_wr[l]] <= paddr_q[l];
          wq_data[l][wq_wr[l]] <= drain_data_i[l];
          wq_wr[l]             <= ptr_inc(wq_wr[l]);
        end
        if (wq_pop[l]) wq_rd[l] <= ptr_inc(wq_rd[l]);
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
    end else if (flush_i || accept) begin
      ar_pend_q <= 1'b0;
      ar_rr     <= '0;
    end else begin
      ar_pend_q <= ar_req && !axi_arready_i;
      if (ar_req && !axi_arready_i) begin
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
    end else if (accept) begin
      // A new operation cannot start with the write path busy (its completion requires an
      // empty queue), so this only restores the reset state; a flush, in contrast, must
      // *not* drop an AW whose W beat is still owed - a slave waiting for that beat would
      // never see it and the next operation would never get its turn.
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
      assign walk_fault_va = '0;
      assign ptw_req_valid_o = 1'b0;
      assign ptw_req_vpn_o   = '0;
    end else begin : gen_vtlb
      logic [TLB_ENTRIES-1:0]            tlb_valid;
      logic [TLB_ENTRIES-1:0][VPN_W-1:0] tlb_vpn;
      logic [TLB_ENTRIES-1:0][PPN_W-1:0] tlb_ppn;
      logic [TLB_ENTRIES-1:0][2:0]       tlb_perms;
      logic [TLB_IDX_W-1:0]              tlb_rr;

      logic [LANES-1:0]            hit;
      logic [LANES-1:0][PPN_W-1:0] hit_ppn;
      logic [LANES-1:0][2:0]       hit_perms;

      typedef enum logic [1:0] {P_IDLE, P_REQ, P_WAIT} ptw_state_e;
      ptw_state_e        ptw_state;
      logic [VPN_W-1:0]  walk_vpn_q;
      logic [63:0]       walk_va_q;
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
            if (tlb_valid[e] && (tlb_vpn[e] == va_vpn[l])) begin
              hit[l]       = 1'b1;
              hit_ppn[l]   = tlb_ppn[e];
              hit_perms[l] = tlb_perms[e];
            end
          end
        end
      end

      always_comb begin
        for (int unsigned l = 0; l < LANES; l++) begin
          xl_ok[l]         = hit[l] && ((hit_perms[l] & need_perm) == need_perm);
          xl_ppn[l]        = hit_ppn[l];
          xl_deny[l]       = lane_run[l] && hit[l] &&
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
      end

      assign ptw_req_valid_o = (ptw_state == P_REQ);
      assign ptw_req_vpn_o   = walk_vpn_q;
      assign walk_fault      = (ptw_state == P_WAIT) && ptw_rsp_valid_i && ptw_rsp_fault_i;
      assign walk_fault_va   = walk_va_q;

      assign fill_idx = tlb_rr;

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          ptw_state  <= P_IDLE;
          walk_vpn_q <= '0;
          walk_va_q  <= '0;
          tlb_valid  <= '0;
          tlb_vpn    <= '0;
          tlb_ppn    <= '0;
          tlb_perms  <= '0;
          tlb_rr     <= '0;
        end else begin
          unique case (ptw_state)
            P_IDLE: begin
              if (walk_start) begin
                // The address of the element that opens the walk is the one this unit
                // reports if the walk faults: a byte address inside the failing page.
                walk_vpn_q <= va_vpn[walk_lane];
                walk_va_q  <= va_sel[walk_lane];
                ptw_state  <= P_REQ;
              end
            end
            P_REQ: begin
              if (ptw_req_ready_i) ptw_state <= P_WAIT;
            end
            P_WAIT: begin
              if (ptw_rsp_valid_i) begin
                ptw_state <= P_IDLE;
                if (!ptw_rsp_fault_i) begin
                  tlb_valid[fill_idx] <= 1'b1;
                  tlb_vpn[fill_idx]   <= walk_vpn_q;
                  tlb_ppn[fill_idx]   <= ptw_rsp_ppn_i;
                  tlb_perms[fill_idx] <= WALK_PERMS;
                  tlb_rr              <= TLB_IDX_W'((int'(fill_idx) + 1) % TLB_ENTRIES);
                end
              end
            end
            default: ptw_state <= P_IDLE;
          endcase

          // Flush drops translations as well as the walk, so an sfence on this unit and an
          // sfence on sxrv_l2tlb mean the same thing.
          if (flush_i) begin
            ptw_state <= P_IDLE;
            tlb_valid <= '0;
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

  logic [LANES-1:0][ELEMS-1:0] fill_seen;      // duplicate-fill detector
  logic [LANES-1:0][ECNT_W-1:0] fill_count;     // fills per lane, must follow element order
  logic                         req_owed;       // accepted, not yet completed
  int unsigned                  fills_this_op;
  int unsigned                  fills_now;
  // The operation now fills as many elements as vl allows, not the whole register, so the
  // expected count is a property of the dispatch and not a constant. FW is the width of the
  // *operation's* element count; ECNT_W is the width of a lane's, and one bit more than
  // ECNT_W is still too narrow - 128 needs eight bits, and the first attempt at this
  // register held LANES*ELEMS modulo 128, which is zero.
  localparam int unsigned FW = $clog2(OP_ELEMS + 1);
  logic [FW-1:0]                exp_fills_q;

  always_comb begin
    fills_now = 0;
    for (int unsigned l = 0; l < LANES; l++) if (fill_take[l]) fills_now = fills_now + 1;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fill_seen     <= '0;
      fill_count    <= '0;
      req_owed      <= 1'b0;
      fills_this_op <= 0;
    end else if (accept) begin
      // A completion and the accept of the next request may land in the same cycle: the
      // unit is idle for that whole cycle, so it is a legal hand-off. A fill presented in
      // that cycle belongs to the operation being replaced - it is the last beat of a
      // drained abort - and is not counted against the new one, which cannot have produced
      // a fill of its own in its first cycle.
      if (req_owed && !done_valid_o)
        $fatal(1, "sxrv_holsu: accepted a request before the previous one completed");
      fill_seen     <= '0;
      fill_count    <= '0;
      fills_this_op <= 0;
      exp_fills_q   <= (eff_vl >= 64'(OP_ELEMS)) ? FW'(OP_ELEMS)
                                                       : FW'(eff_vl);
      req_owed      <= 1'b1;
    end else begin
      if (done_valid_o) begin
        if (!req_owed) $fatal(1, "sxrv_holsu: completion without an accepted request");
        req_owed <= 1'b0;
        if ((fills_this_op != 0) && (fills_this_op != int'(exp_fills_q)))
          $fatal(1, "sxrv_holsu: gather completed with %0d of %0d fills", fills_this_op,
                 int'(exp_fills_q));
        fills_this_op <= 0;
      end
      // A flush withdraws the operation without completing it, so nothing is owed.
      if (flush_i) req_owed <= 1'b0;
      if (fills_now != 0) fills_this_op <= fills_this_op + fills_now;
      for (int unsigned l = 0; l < LANES; l++) begin
        if (fill_take[l]) begin
          if (fill_seen[l][fill_elem_o[l]])
            $fatal(1, "sxrv_holsu: fill of lane %0d element %0d repeated", l,
                   fill_elem_o[l]);
          // The beats of one lane close in element order, so the n-th fill of a lane must
          // be element n; a shifted element index shows up here and nowhere else.
          if (fill_elem_o[l] != ELEM_W'(fill_count[l]))
            $fatal(1, "sxrv_holsu: lane %0d filled element %0d out of order, expected %0d",
                   l, fill_elem_o[l], fill_count[l]);
          fill_seen[l][fill_elem_o[l]] <= 1'b1;
          fill_count[l] <= fill_count[l] + ECNT_W'(1);
        end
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
      if (axi_rresp_i !== 2'b00) $fatal(1, "sxrv_holsu: read error response");
    end
    if (axi_awvalid_o && axi_awready_i) begin
      if ((axi_awlen_o !== 8'd0) || (axi_awsize_o !== 3'(SIZE_LOG)) ||
          (axi_awburst_o !== 2'b01))
        $fatal(1, "sxrv_holsu: AW payload is not one 8-byte INCR beat");
      if ((64'(axi_awaddr_o) % 64'(ELEM_BITS / 8)) != 0)
        $fatal(1, "sxrv_holsu: unaligned scatter address");
      if (wq_cnt[w_lane] == '0)
        $fatal(1, "sxrv_holsu: AW for lane %0d with an empty write queue", w_lane);
    end
    if (axi_wvalid_o && axi_wready_i) begin
      // The narrow-transfer rule on the write side, as properties rather than by
      // recomputing the assignment: one element's worth of strobes, all of them under the
      // lane of the address this entry announced, the payload inside that lane, and no
      // data outside a strobe.
      if ($countones(axi_wstrb_o) != ELEM_BYTES)
        $fatal(1, "sxrv_holsu: %0d byte strobes on an 8-byte beat", $countones(axi_wstrb_o));
      if (axi_wstrb_o !== elem_wstrb(axi_awaddr_o))
        $fatal(1, "sxrv_holsu: WSTRB %h is not the lane of address %h", axi_wstrb_o,
               axi_awaddr_o);
      if (elem_rdata(axi_wdata_o, elem_lane_bit(axi_awaddr_o)) !==
          wq_data[w_lane][wq_rd[w_lane]])
        $fatal(1, "sxrv_holsu: WDATA does not carry the payload on the strobed lane");
      for (int unsigned b = 0; b < WAS_W; b++)
        if (!axi_wstrb_o[b] && (axi_wdata_o[b*8 +: 8] !== 8'h00))
          $fatal(1, "sxrv_holsu: WDATA byte %0d is driven outside WSTRB", b);
      if (axi_wlast_o !== 1'b1) $fatal(1, "sxrv_holsu: WLAST low on a one-beat burst");
    end
    if (b_fire) begin
      if (st_b_out[b_lane] == '0)
        $fatal(1, "sxrv_holsu: B response for lane %0d with no write outstanding", b_lane);
      if (axi_bresp_i !== 2'b00) $fatal(1, "sxrv_holsu: write error response");
    end
    if (ar_fire) begin
      if (ld_out[ar_lane] == CNT_W'(OUTSTANDING))
        $fatal(1, "sxrv_holsu: lane %0d issued beyond the outstanding bound", ar_lane);
      if ((64'(axi_araddr_o) % 64'(ELEM_BITS / 8)) != 0)
        $fatal(1, "sxrv_holsu: unaligned gather address");
    end
    for (int unsigned l = 0; l < LANES; l++)
      if (wq_push[l] && (wq_cnt[l] == CNT_W'(OUTSTANDING)))
        $fatal(1, "sxrv_holsu: lane %0d pushed past the write queue depth", l);
    // The capture side of the drain port must line up with the address side it belongs to.
    for (int unsigned l = 0; l < LANES; l++)
      if (drain_valid_o[l] && !(lstate[l] == L_T || lstate[l] == L_P))
        $fatal(1, "sxrv_holsu: drain data returned for lane %0d outside a capture cycle", l);
  end

  always_ff @(posedge clk_i) begin
    if (accept) begin
      if (disp_req_i.op !== sxrv_pkg::sxrv_decode(disp_req_i.instr).op)
        $fatal(1, "sxrv_holsu: dispatch op %0d does not match the instruction word's %0d",
               disp_req_i.op, sxrv_pkg::sxrv_decode(disp_req_i.instr).op);
      // vl is obeyed, so a shorter operation is a shorter transaction stream rather than
      // a note in the log. What is still missing is the mask: vm = 0 does not decode, so
      // an element is either inside vl or not present at all.
      if (disp_ok && (eff_vl > 64'(OP_ELEMS)))
        $fatal(1, "sxrv_holsu: vl=%0d is longer than the %0d elements of a register",
               eff_vl, OP_ELEMS);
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
