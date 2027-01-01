// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The one page-table walker. Reports/15 section 15.105 fixed the ownership of translation
// for the whole core: `sxrv_l2tlb` answers a lookup, this module fills it on a miss, and
// both vector LSUs read the cache rather than walking a table themselves. A second walker
// would mean a second Sv39 implementation, and two implementations of a page-table format
// disagree the first time one of them is changed.
//
// It walks Sv39 and only Sv39, because that is what this core's `satp.MODE` can be (the
// configuration pins `MODE_SV` to Sv39, and the 2024 privileged specification is the one the
// project follows; reports/15 section 15.106.1 records that choice). A request that arrives
// while the mode is not Sv39 is refused and counted rather than walked with the wrong
// geometry, so the mistake shows up as a number instead of as a wrong address.
//
// What it does not do
// -------------------
// It decides nothing about the access. The permission check lives in the cache, because it is
// per *access* and not per page - a page can be readable and not writable - and because one
// check in one place is the only way the two consumers cannot disagree. So the walker returns
// exactly what the PTE says: PPN, R/W/X, U, G, A, D and the page size, plus a structural fault
// for a PTE that cannot be used at all. Assigning cause 13 or 15 to that fault is the cache's
// job, since only the cache is told whether the access is a load or a store.
//
// It does not set A or D. The 2024 specification requires Svade unless Svadu is implemented,
// and the scalar core this table is shared with raises a page fault instead of updating the
// bits - report 15 section 15.102.1 measured that. A walker that set them would be more
// permissive than the core beside it and would need a PTE write-back path, which is a second
// writer to memory with its own coherence and fault story.
//
// One walk at a time, one PTE read outstanding. Deliberate for this stage: the HBLSU asks
// once per page and prefetches the next, the HOLSU will ask once per gather page through its
// own queue (stage D), and a walker that handles several requests at once is a design-space
// question to be answered by measurement rather than by starting with the expensive answer.
//
// The timing of one PTE is four cycles: S_REQ drives the address, S_WAIT holds it until the
// memory answers, S_DECIDE reads the latched PTE, and then either S_NEXT (descend) or S_RESP.
// Dividing S_WAIT into wait and decide is not padding - it is what lets the PTE be a register
// owned by one process, so a table read and its interpretation cannot disagree about which
// PTE is meant.

`ifndef SXRV_PTW_SV
`define SXRV_PTW_SV

module sxrv_ptw #(
    parameter int unsigned PPN_W  = 44,
    parameter int unsigned ASID_W = 9,
    parameter int unsigned CNT_W  = 32
) (
    input  logic              clk_i,
    input  logic              rst_ni,
    // Any trap, flush or mispredict: the walk in flight is abandoned and its answer dropped.
    // The cache is cleared by the same event on its own side.
    input  logic              flush_i,
    // satp. `mode_sv39_i` is `satp.MODE == 8`; the core has already decided the access is
    // translated at all before it asks, so this walker never sees an untranslated access.
    input  logic [PPN_W-1:0]  satp_ppn_i,
    input  logic              mode_sv39_i,
    // ---------------------------------------------------------------- request
    input  logic              req_valid_i,
    output logic              req_ready_o,
    input  logic [63:0]       req_vaddr_i,
    input  logic [ASID_W-1:0] req_asid_i,
    // ---------------------------------------------------------------- response
    output logic              rsp_valid_o,
    input  logic              rsp_ready_i,
    output logic [PPN_W-1:0]  rsp_ppn_o,
    output logic [2:0]        rsp_perm_o,      // {X, W, R} (bit0 R, bit1 W, bit2 X)
    output logic              rsp_u_o,
    output logic              rsp_g_o,
    output logic              rsp_a_o,
    output logic              rsp_d_o,
    output logic [1:0]        rsp_size_o,      // 00 4 KiB, 01 2 MiB, 10 1 GiB
    output logic              rsp_fault_o,
    // Why it faulted. A PTE read that came back an error is an *access* fault (5/7): the walk never
    // saw a PTE, so there is no mapping for the access to disagree with. Everything else this
    // module refuses is a page fault (13/15) - see sxrv_pkg::sxrv_fault_cause.
    output sxrv_pkg::sxrv_fclass_t rsp_fclass_o,
    // The address the walk was for. For a fault this is the faulting virtual address, which is
    // what the sequencer puts in the fault channel's `tval`.
    output logic [63:0]       rsp_vaddr_o,
    output logic [ASID_W-1:0] rsp_asid_o,
    // ---------------------------------------------------------------- PTE read port
    output logic              mem_valid_o,
    input  logic              mem_ready_i,
    output logic [63:0]       mem_addr_o,
    input  logic              mem_rvalid_i,
    input  logic [63:0]       mem_rdata_i,
    input  logic [1:0]        mem_rresp_i,     // 00 OKAY, anything else is a bus error
    // ---------------------------------------------------------------- status
    output logic              busy_o,
    output logic [CNT_W-1:0]  perf_walks_o,
    output logic [CNT_W-1:0]  perf_pte_o,
    output logic [CNT_W-1:0]  perf_faults_o,
    output logic [CNT_W-1:0]  perf_refused_o, // asked while satp.MODE != Sv39
    output logic [CNT_W-1:0]  perf_flush_o
);

  // Sv39 from the 2024 privileged specification: 9 bits of VPN per level, three levels, 4 KiB
  // granule. Written out rather than derived because a parameterised page format is a
  // different design, not a bigger one.
  typedef enum logic [2:0] {
    S_IDLE,
    S_REQ,     // drive the PTE address
    S_WAIT,    // hold it until the memory answers
    S_DECIDE,  // interpret the latched PTE
    S_NEXT,    // descend to the next level
    S_RESP,    // hold the answer until the cache takes it
    // A flush does not cancel a PTE read the memory has already accepted: an AXI read has no
    // recall, so the response is coming whether or not this module still wants it. Returning to
    // S_IDLE immediately would let a *new* walk start and then be answered by the old read's
    // data, which is a translation of the address space the flush just abandoned. The drain
    // state exists so that "I have an accepted read outstanding" is a state and not a comment.
    S_KILL_DR
  } state_e;

  state_e state, state_n;

  // ---------------------------------------------------------------------------
  // The request in flight
  // ---------------------------------------------------------------------------
  logic [63:0]       vaddr_q;
  logic [ASID_W-1:0] asid_q;
  logic [1:0]        level_q;     // 2 = GiB leaf level, 0 = 4 KiB
  logic [PPN_W-1:0]  table_q;     // physical base of the table being read
  logic [63:0]       pte_q;

  // The answer
  logic [PPN_W-1:0]  rsp_ppn_q;
  logic [2:0]        rsp_perm_q;
  logic              rsp_u_q, rsp_g_q, rsp_a_q, rsp_d_q;
  // G accumulates on the way down: a non-leaf PTE with G set makes every page below it global,
  // which is what a kernel's global direct map relies on. Reading only the leaf's own bit would
  // leave those pages non-global, and an ASID-specific sfence would then evict them.
  logic              g_acc_q;
  logic [1:0]        rsp_size_q;
  logic                     rsp_fault_q;
  sxrv_pkg::sxrv_fclass_t   rsp_fclass_q;

  logic [CNT_W-1:0]  walks_q, ptes_q, faults_q, refused_q, flushed_q;
  logic              refuse_seen_q;

  // {VPN2, VPN1, VPN0}, nine bits each.
  function automatic logic [8:0] vpn_of(input logic [63:0] vaddr, input logic [1:0] level);
    case (level)
      2'd2:    vpn_of = vaddr[38:30];
      2'd1:    vpn_of = vaddr[29:21];
      default: vpn_of = vaddr[20:12];
    endcase
  endfunction

  // The table base is a PPN, so the low twelve bits come from the page granule and the top
  // bits are zero: `PPN_W + 12` is the width, and the constant zero-fill is what makes it 64.
  localparam int unsigned PTE_PAD = 64 - (PPN_W + 12);

  logic [63:0] pte_addr;
  assign pte_addr = {{PTE_PAD{1'b0}}, table_q, 12'b0} +
                    {52'b0, vpn_of(vaddr_q, level_q), 3'b000};

  // ---------------------------------------------------------------------------
  // PTE fields, read from the latched word only
  // ---------------------------------------------------------------------------
  logic             p_v, p_r, p_w, p_x, p_u, p_g, p_a, p_d;
  logic [PPN_W-1:0] p_ppn;
  assign p_v   = pte_q[0];
  assign p_r   = pte_q[1];
  assign p_w   = pte_q[2];
  assign p_x   = pte_q[3];
  assign p_u   = pte_q[4];
  assign p_g   = pte_q[5];
  assign p_a   = pte_q[6];
  assign p_d   = pte_q[7];
  assign p_ppn = pte_q[10 +: PPN_W];

  logic is_leaf, is_pointer, leaf_bad, misaligned, pte_bad;

  // R or X set means a leaf. W without R is a reserved encoding: the specification says to
  // fault, and accepting it would hand up a writable page with R clear.
  assign is_leaf    = p_r | p_x;
  assign is_pointer = (p_r == 1'b0) & (p_w == 1'b0) & (p_x == 1'b0);
  assign leaf_bad   = p_w & ~p_r;
  // A superpage's low PPN bits must be zero - the hardware supplies them from the virtual
  // address. A non-zero field is a malformed table, not a page: fault rather than guess.
  assign misaligned = ((level_q == 2'd1) && (p_ppn[8:0]  != '0)) ||
                      ((level_q == 2'd2) && (p_ppn[17:0] != '0));
  // ---------------------------------------------------------------------------
  // The extension bits this core does not implement
  // ---------------------------------------------------------------------------
  // A PTE may carry Svnapot's N, Svpbmt's PBMT, or a bit a future extension will define. An
  // implementation that does not implement the extension must treat *its* encodings as reserved
  // and fault, not ignore them: silently ignoring N would map one 4 KiB page where the process
  // asked for a 64 KiB napot page, and ignoring a non-zero PBMT would ignore a cache-attribute
  // request whose effect the process may be relying on. This core implements neither (section
  // 15.106.1: 2024 privileged, Svade, no Svvptc, and the two cache-extension decisions are the
  // same kind of "not implemented, therefore reserved"), so both fault.
  logic p_n, pbmt_nz, rsv_nz;
  assign p_n        = pte_q[63];
  assign pbmt_nz    = |pte_q[62:61];
  assign rsv_nz     = |pte_q[60:54];
  // A non-leaf PTE's U, A and D are reserved and must be zero; only a leaf defines them.
  logic nonleaf_rsv;
  assign nonleaf_rsv = is_pointer & (p_u | p_a | p_d);

  // Everything that is decided from the PTE alone, in one place so the bench can be read
  // against the specification rather than against the state machine.
  assign pte_bad    = (p_v == 1'b0) | leaf_bad | (is_leaf & misaligned) |
                      p_n | pbmt_nz | rsv_nz | nonleaf_rsv;

  // Sv39 canonical form: bits 63:39 must repeat bit 38. A non-canonical address must fault - and
  // fault as a page fault of the access's own kind - because the alternative is that it aliases
  // onto whatever the upper bits happen to be truncated to. The TLB checks this before its own
  // lookup (section 15.114); this copy exists because the walker is also reachable on its own and
  // a check that only one of the two does is a check that will be forgotten.
  logic va_noncanonical;
  assign va_noncanonical = (vaddr_q[63:39] != {25{vaddr_q[38]}});
  // The same test on the *incoming* request, because a non-canonical address must be refused
  // before the first PTE is fetched: reading memory for an address the ISA says cannot exist is a
  // bus transaction nobody needs, and it delays the fault by a walk's worth of latency.
  logic req_noncanonical;
  assign req_noncanonical = (req_vaddr_i[63:39] != {25{req_vaddr_i[38]}});

  // The physical page, with the sub-page bits taken from the virtual address for a superpage.
  logic [PPN_W-1:0] ppn_leaf;
  always_comb begin
    unique case (level_q)
      2'd0:    ppn_leaf = p_ppn;
      2'd1:    ppn_leaf = {p_ppn[PPN_W-1:9],  vaddr_q[20:12]};
      default: ppn_leaf = {p_ppn[PPN_W-1:18], vaddr_q[29:12]};
    endcase
  end

  logic [1:0] size_of_level;
  always_comb begin
    unique case (level_q)
      2'd0:    size_of_level = 2'b00;
      2'd1:    size_of_level = 2'b01;
      default: size_of_level = 2'b10;
    endcase
  end

  // ---------------------------------------------------------------------------
  // Control
  // ---------------------------------------------------------------------------
  // One flush signal, one meaning: a flush abandons whatever the walker is doing, including a
  // response it is already holding, because the cache on the other side is being cleared for
  // the same reason and filling it from the old address space is the one outcome that must not
  // happen. The exception is the cycle a request is accepted - the requester and the flush
  // cannot be the same instruction, and cancelling there would lose a request the cache
  // believes it has made.
  logic flush_now, take_req, leaf_taken, descend, walk_bad, bus_error_q;
  // A PTE read the memory accepted and has not yet answered. Set by the address handshake and
  // cleared by the data, so it is the one fact that decides whether a flush can return straight
  // to S_IDLE or has to wait.
  logic mem_out_q;

  assign flush_now  = flush_i && !take_req;
  // The handshake and the flush in the same cycle: the read is accepted, so the flush is a drain
  // and not a cancel. `mem_out_q` is set at that edge, which is what makes the ordering explicit
  // rather than accidental.
  logic mem_accept;
  assign mem_accept = (state == S_REQ) && mem_ready_i;
  assign take_req   = (state == S_IDLE) && req_valid_i && mode_sv39_i;
  assign leaf_taken = (state == S_DECIDE) && !pte_bad && is_leaf && !bus_error_q;
  assign descend    = (state == S_DECIDE) && !pte_bad && is_pointer && (level_q != 2'd0);
  // A trunk PTE at the last level is neither a leaf nor a next table: there is nowhere to go.
  // A pointer PTE at the last level has nowhere to descend to and is not a leaf either: it is
  // a truncated tree, and the run that produced it wrote a pointer where a page belonged. It
  // must fault rather than return a PPN nobody asked for.
  assign walk_bad   = (state == S_DECIDE) &&
                      (pte_bad | bus_error_q | va_noncanonical | (is_pointer && (level_q == 2'd0)));

  // The bus error arrives with the read, so it is latched and interpreted one cycle later with
  // the PTE - a response that carried an error is not a valid entry whatever its data says.
  always_ff @(posedge clk_i) begin
    if (!rst_ni) bus_error_q <= 1'b0;
    else if (state == S_REQ) bus_error_q <= 1'b0;
    else if ((state == S_WAIT) && mem_rvalid_i && (mem_rresp_i != 2'b00)) bus_error_q <= 1'b1;
  end

  always_comb begin
    state_n = state;
    // `mem_accept` and not just `mem_out_q`: a flush that lands in the very cycle the PTE address
    // is accepted is the case this arm has to get right, and `mem_out_q` is still clear at that
    // edge because the handshake it is set by happens at the same edge. Using the register alone
    // made the walker go idle with a read in flight, which is precisely the hole the drain state
    // exists to close - the bench hit it on the first run.
    if (flush_now && (state != S_IDLE) && (state != S_KILL_DR))
      state_n = (mem_out_q || mem_accept) ? S_KILL_DR : S_IDLE;
    else unique case (state)
      S_IDLE:   if (take_req)     state_n = req_noncanonical ? S_RESP : S_REQ;
      S_REQ:    if (mem_ready_i)  state_n = S_WAIT;
      S_WAIT:   if (mem_rvalid_i) state_n = S_DECIDE;
      S_DECIDE: begin
        if (flush_now)        state_n = S_IDLE;
        else if (leaf_taken)  state_n = S_RESP;
        else if (walk_bad)    state_n = S_RESP;
        else if (descend)     state_n = S_NEXT;
        else                  state_n = S_RESP;
      end
      S_NEXT:   state_n = S_REQ;
      S_RESP:   if (rsp_ready_i || flush_now) state_n = S_IDLE;
      S_KILL_DR: state_n = mem_rvalid_i ? S_IDLE : S_KILL_DR;
      default:  state_n = S_IDLE;
    endcase
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      state       <= S_IDLE;
      vaddr_q     <= '0;
      asid_q      <= '0;
      level_q     <= 2'd2;
      table_q     <= '0;
      pte_q       <= '0;
      rsp_ppn_q   <= '0;
      rsp_perm_q  <= '0;
      rsp_u_q     <= 1'b0;
      rsp_g_q     <= 1'b0;
      g_acc_q     <= 1'b0;
      rsp_a_q     <= 1'b0;
      rsp_d_q     <= 1'b0;
      rsp_size_q  <= 2'b00;
      rsp_fault_q <= 1'b0;
      rsp_fclass_q <= sxrv_pkg::SXRV_FC_NONE;
      mem_out_q   <= 1'b0;
      walks_q     <= '0;
      ptes_q      <= '0;
      faults_q    <= '0;
      refused_q   <= '0;
      flushed_q   <= '0;
      refuse_seen_q <= 1'b0;
    end else begin
      state <= state_n;

      // The outstanding-read flag, in one place: set by an accepted address, cleared by the data
      // or by the end of the drain.
      if (mem_accept) mem_out_q <= 1'b1;
      else if (((state == S_WAIT) && mem_rvalid_i) || ((state == S_KILL_DR) && mem_rvalid_i))
        mem_out_q <= 1'b0;

      if (flush_now && (state != S_IDLE) && (state != S_KILL_DR))
        flushed_q <= flushed_q + 1'b1;
      // One increment per presented request, not per cycle it is held: a caller that holds
      // valid for three cycles has made one request, and a counter that says three would be
      // read as three refused walks.
      if (!req_valid_i) refuse_seen_q <= 1'b0;
      else if (!mode_sv39_i && !refuse_seen_q) begin
        refused_q     <= refused_q + 1'b1;
        refuse_seen_q <= 1'b1;
      end

      unique case (state)
        S_IDLE: begin
          if (take_req) begin
            if ($test$plusargs("xlat_trace"))
              $display("PTW start va=%016h asid=%0d satp_ppn=%0h mode=%0d",
                       req_vaddr_i, req_asid_i, satp_ppn_i, mode_sv39_i);
            vaddr_q     <= req_vaddr_i;
            asid_q      <= req_asid_i;
            level_q     <= 2'd2;
            table_q     <= satp_ppn_i;
            g_acc_q     <= 1'b0;
            walks_q     <= walks_q + 1'b1;
            // A non-canonical request is answered with a fault and no memory traffic; a
            // canonical one starts with a clean fault flag.
            rsp_fault_q <= req_noncanonical;
            rsp_fclass_q <= req_noncanonical ? sxrv_pkg::SXRV_FC_PAGE : sxrv_pkg::SXRV_FC_NONE;
            if (req_noncanonical) faults_q <= faults_q + 1'b1;
          end
        end
        S_REQ: begin
          if (mem_ready_i) ptes_q <= ptes_q + 1'b1;
        end
        S_WAIT: begin
          if (mem_rvalid_i) pte_q <= mem_rdata_i;
        end
        S_DECIDE: begin
          if (!flush_now) begin
            if (leaf_taken) begin
              rsp_ppn_q   <= ppn_leaf;
              rsp_perm_q  <= {p_x, p_w, p_r};
              rsp_u_q     <= p_u;
              rsp_g_q     <= p_g | g_acc_q;
              rsp_a_q     <= p_a;
              rsp_d_q     <= p_d;
              rsp_size_q  <= size_of_level;
              rsp_fault_q <= 1'b0;
            end else if (walk_bad) begin
              rsp_fault_q  <= 1'b1;
              // A read that errored never produced a PTE, so this is an access fault; a PTE that
              // is present and unusable is a page fault.
              rsp_fclass_q <= bus_error_q ? sxrv_pkg::SXRV_FC_ACCESS : sxrv_pkg::SXRV_FC_PAGE;
              faults_q     <= faults_q + 1'b1;
            end
          end
        end
        S_NEXT: begin
          level_q <= level_q - 1'b1;
          table_q <= p_ppn;
          g_acc_q <= g_acc_q | p_g;
        end
        default: ;
      endcase
    end
  end

  assign rsp_valid_o = (state == S_RESP);
  assign rsp_ppn_o   = rsp_ppn_q;
  assign rsp_perm_o  = rsp_perm_q;
  assign rsp_u_o     = rsp_u_q;
  assign rsp_g_o     = rsp_g_q;
  assign rsp_a_o     = rsp_a_q;
  assign rsp_d_o     = rsp_d_q;
  assign rsp_size_o  = rsp_size_q;
  assign rsp_fault_o = rsp_fault_q;
  assign rsp_fclass_o = rsp_fclass_q;
  assign rsp_asid_o  = asid_q;
  assign rsp_vaddr_o = vaddr_q;

  // No new walk while a killed read is outstanding: the read's data would be interpreted as the
  // new walk's first PTE.
  assign req_ready_o = (state == S_IDLE) & mode_sv39_i;
  assign mem_valid_o = (state == S_REQ);
  assign mem_addr_o  = pte_addr;
  always_ff @(posedge clk_i) begin
    if (mem_valid_o && mem_ready_i && $test$plusargs("xlat_trace"))
      $display("PTW REQ addr=%016h level=%0d", pte_addr, level_q);
    if (state == S_WAIT && mem_rvalid_i && $test$plusargs("xlat_trace"))
      $display("PTW RSP data=%016h resp=%0d", mem_rdata_i, mem_rresp_i);
    if (state == S_DECIDE && $test$plusargs("xlat_trace"))
      $display("PTW DEC level=%0d pte=%016h bad=%0d leaf=%0d ptr=%0d ppn=%0h",
               level_q, pte_q, pte_bad, is_leaf, is_pointer, p_ppn);
  end
  // A drain is not busy in the sense the caller cares about (it will produce no answer), but it
  // is not idle either: a second request must not be accepted until the old read is gone.
  assign busy_o      = (state != S_IDLE);

  assign perf_walks_o   = walks_q;
  assign perf_pte_o     = ptes_q;
  assign perf_faults_o  = faults_q;
  assign perf_refused_o = refused_q;
  assign perf_flush_o   = flushed_q;

endmodule

`endif
