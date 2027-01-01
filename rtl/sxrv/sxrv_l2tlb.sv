// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Shared L2 TLB with three request ports, a permission check and a three-way PTW
// arbiter. The owner of translation for the whole core, as reports/15 section 15.105
// fixes it: the scalar core is the authority on what an access means, this cache
// answers it, one walker fills it, and the two vector LSUs consume it.
//
// Port 0  scalar core (ITLB/DTLB miss, highest priority: a precise trap must never
//         wait behind a vector fill)
// Port 1  HBLSU head/tail double lookup: the two addresses of a unit-stride access are
//         presented as consecutive lookups, never one per element
// Port 2  HOLSU vector TLB miss
//
// One page fill is outstanding at a time. Ports that miss on the page, ASID and size
// currently being filled are merged onto that fill, which is what keeps a gather with
// 16 elements per cycle from generating 16 page walks. The ASID is part of the merge
// condition and not only of the tag: two processes share a virtual address and must
// get two different fills.
//
// An entry carries what a *decision* needs, not only what an address needs: the
// permissions, U, G, A and D from the PTE, and the page size, because a caller that
// does not know the size cannot split a burst at the page boundary. The check is
// RISC-V's, applied per lookup (a page can be readable and not writable, so it cannot
// be folded into the fill), and it follows the 2024 privileged specification with
// Svade rather than Svadu: an entry with A clear faults on any access and one with D
// clear faults on a store. That is not an arbitrary choice - the scalar core this
// cache shares a page table with raises a page fault instead of setting A, which
// report 15 section 15.102.1 measured - and Svade is mandatory unless Svadu is
// implemented, so this core implements Svade and does not claim Svadu. It also does
// not claim Svvptc: a PTE made valid is not observed without an SFENCE.VMA.
//
// SFENCE.VMA's selectivity is honoured rather than reduced to a full flush: an
// ASID-specific fence leaves global entries alone, which is what the specification
// requires and what a kernel with a global direct map depends on. Flushing more than
// required would be legal, so a wrong implementation of the *matching* is silent,
// which is why the bench checks that a global entry survives an ASID fence.

`ifndef SXRV_L2TLB_SV
`define SXRV_L2TLB_SV

module sxrv_l2tlb #(
    parameter int unsigned ENTRIES = sxrv_pkg::TLB_ENTRIES,
    parameter int unsigned WAYS    = sxrv_pkg::TLB_WAYS,
    parameter int unsigned PPN_W   = 44,
    parameter int unsigned ASID_W  = 9
) (
    input  logic                  clk_i,
    input  logic                  rst_ni,
    input  logic                  flush_i,
    // ---------------------------------------------------------------- request ports
    input  logic [2:0]            req_valid_i,
    output logic [2:0]            req_ready_o,
    input  logic [2:0][63:0]      req_vaddr_i,
    input  logic [2:0][ASID_W-1:0] req_asid_i,
    // Effective privilege after MPRV/MPP have been resolved by the core: 00 U, 01 S,
    // 11 M. An M-mode request must not arrive - the caller bypasses translation - and
    // one that does is counted in perf_m_req_o rather than translated as if it were S.
    input  logic [2:0][1:0]       req_priv_i,
    input  logic [2:0]            req_is_store_i,
    input  logic [2:0]            req_sum_i,
    input  logic [2:0]            req_mxr_i,
    output logic [2:0]            rsp_valid_o,
    input  logic [2:0]            rsp_ack_i,
    output logic [2:0][PPN_W-1:0] rsp_ppn_o,
    output logic [2:0][1:0]       rsp_size_o,   // 00 4 KiB, 01 2 MiB, 10 1 GiB
    output logic [2:0]            rsp_fault_o,
    output logic [2:0][3:0]       rsp_cause_o,  // 0 none, 5/13 load, 7/15 store
    // ---------------------------------------------------------------- PTW
    output logic                  ptw_valid_o,
    input  logic                  ptw_ready_i,
    output logic [63:0]           ptw_vaddr_o,
    output logic [ASID_W-1:0]     ptw_asid_o,
    input  logic                  ptw_rsp_valid_i,
    input  logic [PPN_W-1:0]      ptw_rsp_ppn_i,
    input  logic [2:0]            ptw_rsp_perm_i,   // bit0 R, bit1 W, bit2 X
    input  logic                  ptw_rsp_u_i,
    input  logic                  ptw_rsp_g_i,
    input  logic                  ptw_rsp_a_i,
    input  logic                  ptw_rsp_d_i,
    input  logic [1:0]            ptw_rsp_size_i,
    input  logic                  ptw_rsp_fault_i,
    // Why the walk failed: page fault (13/15) or access fault (5/7). The cache forms the cause
    // from this and the caller's is_store, so the two kinds cannot be conflated here.
    input  sxrv_pkg::sxrv_fclass_t ptw_rsp_fclass_i,
    // ---------------------------------------------------------------- SFENCE.VMA
    input  logic                  sfence_valid_i,
    input  logic [ASID_W-1:0]     sfence_asid_i,
    input  logic                  sfence_all_asids_i,  // rs2 == x0
    input  logic                  sfence_vaddr_i,      // rs1 != x0
    input  logic [63:0]           sfence_page_i,       // page base of rs1
    // ---------------------------------------------------------------- status
    output logic [2:0]            pending_o,
    output logic [31:0]           perf_hit_o,
    output logic [31:0]           perf_miss_o,
    output logic [31:0]           perf_fill_o,
    output logic [31:0]           perf_fault_o,
    output logic [31:0]           perf_sfence_o,
    output logic [31:0]           perf_m_req_o
);

  // Fully associative on purpose. A set index computed from vaddr[12 +: IDX_W] is
  // correct for 4 KiB pages and wrong for every larger one: the 16 sub-indices a 2 MiB
  // leaf covers land in different sets, so an address in the same megapage misses the
  // entry its own page filled - the bench caught exactly that. Replicating a large entry
  // into all the sets it covers costs one copy per set, which is the same comparator
  // count as the fully associative form; and CVA6's own TLB is fully set-associative for
  // the same reason. WAYS therefore selects how many entries are compared per lookup and
  // no longer partitions the array, so ENTRIES is the whole story.
  localparam int unsigned WAY_W = $clog2(WAYS);

  typedef enum logic [1:0] {S_IDLE, S_REQ, S_WAIT} state_e;
  state_e state, state_n;

  // ---------------------------------------------------------------------------
  // Storage
  // ---------------------------------------------------------------------------
  logic [WAYS-1:0]            ent_valid;
  logic [WAYS-1:0][63:0]      ent_base;   // page base, so the offset bits are zero
  logic [WAYS-1:0][PPN_W-1:0] ent_ppn;
  logic [WAYS-1:0][ASID_W-1:0] ent_asid;
  logic [WAYS-1:0][2:0]       ent_perm;
  logic [WAYS-1:0]            ent_u, ent_g, ent_a, ent_d;
  logic [WAYS-1:0][1:0]       ent_size;
  logic [WAY_W-1:0]           rr;

  // ---------------------------------------------------------------------------
  // Ports
  // ---------------------------------------------------------------------------
  logic [2:0]            pend;
  logic [2:0][63:0]      pend_vaddr;
  logic [2:0][ASID_W-1:0] pend_asid;
  logic [2:0]            pend_is_store;
  logic [2:0][1:0]       pend_priv;
  logic [2:0]            pend_sum, pend_mxr;
  logic [2:0]            rsp_valid;
  // An all-ASID fence cancels the page currently under service as well as clearing the
  // entries: the walker is flushed on the same event, so a page in flight must not leave
  // the cache waiting for a response that was dropped. A selective fence keeps the walk.
  logic                  clear_all;
  logic                  cancel_work;
  assign clear_all   = flush_i || (sfence_valid_i && sfence_all_asids_i);
  // Any fence cancels a walk under service: a page filled after the fence's page-table stores
  // could otherwise leave a pre-fence translation in the cache. A selective fence still only
  // removes the entries it names.
  assign cancel_work = flush_i || sfence_valid_i;
  logic [2:0][PPN_W-1:0] rsp_ppn;
  logic [2:0][1:0]       rsp_size;
  logic [2:0][3:0]       rsp_cause;

  logic [63:0]           page_vaddr;
  logic [ASID_W-1:0]     page_asid;

  // ---------------------------------------------------------------------------
  // Page arithmetic and the check
  // ---------------------------------------------------------------------------
  function automatic int unsigned page_shift(input logic [1:0] size);
    return (size == 2'd2) ? 30 : ((size == 2'd1) ? 21 : 12);
  endfunction

  // Two addresses are on the same page when everything above the page offset is equal.
  function automatic logic same_page(input logic [63:0] a, input logic [63:0] b,
                                     input logic [1:0] size);
    return ((a ^ b) >> page_shift(size)) == 64'd0;
  endfunction

  // 2024 privileged specification, Svade, no hypervisor. RISC-V exception codes.
  function automatic logic [3:0] perm_check(
      input logic [2:0] perm, input logic u_bit, input logic a_bit, input logic d_bit,
      input logic [1:0] priv, input logic is_store, input logic sum_bit, input logic mxr_bit);
    logic allowed;
    allowed = 1'b0;
    if (priv == 2'b00) allowed = u_bit;                      // U may only use U pages
    else               allowed = !u_bit | sum_bit;           // S: U pages need SUM
    if (!a_bit) begin
      perm_check = is_store ? 4'd15 : 4'd13;                 // Svade: A clear faults
    end else if (is_store) begin
      perm_check = (allowed && perm[1] && d_bit) ? 4'd0 : 4'd15;
    end else begin
      perm_check = (allowed && (perm[0] || (mxr_bit && perm[2]))) ? 4'd0 : 4'd13;
    end
  endfunction

  // ---------------------------------------------------------------------------
  // Lookup
  // ---------------------------------------------------------------------------
  logic [2:0]            hit;
  logic [2:0][PPN_W-1:0] hit_ppn;
  logic [2:0][1:0]       hit_size;
  logic [2:0][3:0]       hit_cause;

  always_comb begin
    for (int unsigned p = 0; p < 3; p++) begin
      hit[p]       = 1'b0;
      hit_ppn[p]   = '0;
      hit_size[p]  = '0;
      hit_cause[p] = (req_priv_i[p] == 2'b11) ? (req_is_store_i[p] ? 4'd15 : 4'd13)
                                              : 4'd13;      // a miss before the walk answers
      for (int unsigned w = 0; w < WAYS; w++) begin
        if (ent_valid[w]
            && ((ent_asid[w] == req_asid_i[p]) || ent_g[w])
            && same_page(req_vaddr_i[p], ent_base[w], ent_size[w])) begin
          hit[p]       = 1'b1;
          hit_ppn[p]   = ent_ppn[w];
          hit_size[p]  = ent_size[w];
          hit_cause[p] = perm_check(ent_perm[w], ent_u[w], ent_a[w], ent_d[w],
                                    req_priv_i[p], req_is_store_i[p],
                                    req_sum_i[p], req_mxr_i[p]);
        end
      end
    end
  end

  // No lookup is accepted in the cycle a fence or flush is applied: a hit produced in that
  // cycle would be a translation the caller just asked to forget. Gating the ready output (and
  // not only the state register) keeps the unit waiting instead of believing it was accepted.
  logic fence_any;
  assign fence_any   = sfence_valid_i || flush_i;
  assign req_ready_o = ~pend & ~rsp_valid & {3{~fence_any}};

  // ---------------------------------------------------------------------------
  // Sv39 canonical form, checked before the lookup
  // ---------------------------------------------------------------------------
  // Bits 63:39 must repeat bit 38. This has to be decided *before* the array is consulted, and
  // that is the whole point of putting it here rather than in the walker: a non-canonical address
  // whose low 39 bits happen to match a cached translation would otherwise hit, and the process
  // would read or write a page it never named. The walker checks the same thing on the address it
  // is given (reports/15 section 15.114), so a caller that bypasses the cache is covered too; the
  // duplication is deliberate because a security check in one of two paths is not a check.
  logic [2:0] noncanonical;
  always_comb begin
    for (int unsigned p = 0; p < 3; p++)
      noncanonical[p] = (req_vaddr_i[p][63:39] != {25{req_vaddr_i[p][38]}});
  end

  // ---------------------------------------------------------------------------
  // Acceptance
  // ---------------------------------------------------------------------------
  logic [2:0] accept;
  always_comb begin
    for (int unsigned p = 0; p < 3; p++) accept[p] = req_valid_i[p] && req_ready_o[p];
  end

  // ---------------------------------------------------------------------------
  // PTW arbitration: fixed priority, one page outstanding
  // ---------------------------------------------------------------------------
  logic        ptw_valid;
  logic [1:0]  ptw_port;

  always_comb begin
    ptw_valid = 1'b0;
    ptw_port  = 2'd0;
    if (state == S_REQ) begin
      ptw_valid = 1'b1;
      if (pend[0])      ptw_port = 2'd0;
      else if (pend[1]) ptw_port = 2'd1;
      else              ptw_port = 2'd2;
    end
  end

  assign ptw_valid_o = ptw_valid;
  assign ptw_vaddr_o = page_vaddr;
  assign ptw_asid_o  = page_asid;

  // ---------------------------------------------------------------------------
  // FSM
  // ---------------------------------------------------------------------------
  always_comb begin
    state_n = state;
    unique case (state)
      S_IDLE: if (|pend) state_n = S_REQ;
      S_REQ:  if (ptw_ready_i) state_n = S_WAIT;
      S_WAIT: if (ptw_rsp_valid_i) state_n = S_IDLE;
      default: state_n = S_IDLE;
    endcase
    if (cancel_work) state_n = S_IDLE;
  end

  // ---------------------------------------------------------------------------
  // State
  // ---------------------------------------------------------------------------
  logic [31:0] perf_hit, perf_miss, perf_fill, perf_fault, perf_sfence, perf_m_req;

  always_ff @(posedge clk_i or negedge rst_ni) begin : state_regs
    logic [WAY_W-1:0] fill_way;
    int unsigned      page_port;
    if (!rst_ni) begin
      state     <= S_IDLE;
      ent_valid <= '0;
      ent_base  <= '0;
      ent_ppn   <= '0;
      ent_asid  <= '0;
      ent_perm  <= '0;
      ent_u     <= '0;
      ent_g     <= '0;
      ent_a     <= '0;
      ent_d     <= '0;
      ent_size  <= '0;
      rr        <= '0;
      pend      <= '0;
      rsp_valid <= '0;
      rsp_cause <= '0;
      page_vaddr <= '0;
      page_asid  <= '0;
      perf_hit   <= '0;
      perf_miss  <= '0;
      perf_fill  <= '0;
      perf_fault <= '0;
      perf_sfence <= '0;
      perf_m_req <= '0;
      for (int unsigned p = 0; p < 3; p++) begin
        pend_vaddr[p]    <= '0;
        pend_asid[p]     <= '0;
        pend_is_store[p] <= 1'b0;
        pend_priv[p]     <= '0;
        pend_sum[p]      <= 1'b0;
        pend_mxr[p]      <= 1'b0;
        rsp_ppn[p]       <= '0;
        rsp_size[p]      <= '0;
      end
    end else begin
      state <= state_n;

      // Responses leave when acknowledged.
      for (int unsigned p = 0; p < 3; p++) begin
        if (rsp_valid[p] && rsp_ack_i[p]) rsp_valid[p] <= 1'b0;
      end

      // Accept new lookups.
      for (int unsigned p = 0; p < 3; p++) begin
        if (accept[p]) begin
          if ($test$plusargs("xlat_trace"))
            $display("L2TLB accept p=%0d va=%016h asid=%0d priv=%0d st=%0d hit=%0d hc=%0d",
                     p, req_vaddr_i[p], req_asid_i[p], req_priv_i[p], req_is_store_i[p],
                     hit[p], hit_cause[p]);
          if (req_priv_i[p] == 2'b11) perf_m_req <= perf_m_req + 32'd1;
          if (noncanonical[p]) begin
            // A page fault of the access's own kind, and nothing is filled: the cache must not
            // learn a translation for an address the ISA says cannot exist.
            rsp_valid[p] <= 1'b1;
            rsp_cause[p] <= req_is_store_i[p] ? 4'd15 : 4'd13;
            perf_fault   <= perf_fault + 32'd1;
          end else if (hit[p]) begin
            rsp_valid[p] <= 1'b1;
            rsp_ppn[p]   <= hit_ppn[p];
            rsp_size[p]  <= hit_size[p];
            rsp_cause[p] <= req_priv_i[p] == 2'b11 ? 4'd0 : hit_cause[p];
            if ((req_priv_i[p] != 2'b11) && (hit_cause[p] != 4'd0)) begin
              perf_fault <= perf_fault + 32'd1;
            end else begin
              perf_hit <= perf_hit + 32'd1;
            end
          end else begin
            pend[p]          <= 1'b1;
            pend_vaddr[p]    <= req_vaddr_i[p];
            pend_asid[p]     <= req_asid_i[p];
            pend_is_store[p] <= req_is_store_i[p];
            pend_priv[p]     <= req_priv_i[p];
            pend_sum[p]      <= req_sum_i[p];
            pend_mxr[p]      <= req_mxr_i[p];
            perf_miss        <= perf_miss + 32'd1;
          end
        end
      end

      // Latch the page and its ASID under service when the request is issued.
      if (state == S_IDLE && state_n == S_REQ) begin
        page_port  = pend[0] ? 0 : (pend[1] ? 1 : 2);
        page_vaddr <= pend_vaddr[page_port];
        page_asid  <= pend_asid[page_port];
      end

      // Fill and answer every port waiting on this page (the merge path).
      if ((state == S_WAIT) && ptw_rsp_valid_i) begin
        fill_way = rr;
        if ($test$plusargs("xlat_trace"))
          $display("L2TLB fill pvaddr=%016h pasid=%0d fault=%0d ppn=%0h perl=%0d size=%0d",
                   page_vaddr, page_asid, ptw_rsp_fault_i, ptw_rsp_ppn_i,
                   ptw_rsp_perm_i, ptw_rsp_size_i);
        // A walk that *failed* fills nothing. It answers the ports waiting on the page - they are
        // owed their fault - but the entry must not be learned: a page with no valid PTE, or one
        // whose PTE the bus could not deliver, would otherwise become a cache hit for the next
        // access to the same page, and the second access would succeed where the first faulted.
        // The bench caught this on the store half of the page-versus-access-fault test (L39),
        // which is the whole reason the cause and the fill had to be separated
        // (reports/15 section 15.115).
        if (!ptw_rsp_fault_i) begin
          ent_valid[fill_way] <= 1'b1;
          ent_base[fill_way]  <= {page_vaddr[63:12], 12'b0};
          ent_ppn[fill_way]   <= ptw_rsp_ppn_i;
          ent_asid[fill_way]  <= page_asid;
          ent_perm[fill_way]  <= ptw_rsp_perm_i;
          ent_u[fill_way]     <= ptw_rsp_u_i;
          ent_g[fill_way]     <= ptw_rsp_g_i;
          ent_a[fill_way]     <= ptw_rsp_a_i;
          ent_d[fill_way]     <= ptw_rsp_d_i;
          ent_size[fill_way]  <= ptw_rsp_size_i;
          rr                  <= WAY_W'(fill_way + 1'b1);
          perf_fill           <= perf_fill + 32'd1;
        end
        for (int unsigned p = 0; p < 3; p++) begin
          if (pend[p] && (pend_asid[p] == page_asid)
              && same_page(pend_vaddr[p], page_vaddr, ptw_rsp_size_i)) begin
            pend[p]      <= 1'b0;
            rsp_valid[p] <= 1'b1;
            rsp_ppn[p]   <= ptw_rsp_ppn_i;
            rsp_size[p]  <= ptw_rsp_size_i;
            // A walk that faulted, or a PTE that does not authorise this access, both
            // answer with the calling access's own cause.
            rsp_cause[p] <= ptw_rsp_fault_i
                            ? sxrv_pkg::sxrv_fault_cause(ptw_rsp_fclass_i, pend_is_store[p])
                            : perm_check(ptw_rsp_perm_i, ptw_rsp_u_i, ptw_rsp_a_i,
                                         ptw_rsp_d_i, pend_priv[p], pend_is_store[p],
                                         pend_sum[p], pend_mxr[p]);
          end
        end
      end

      // SFENCE.VMA. An ASID-specific fence leaves global entries alone; an all-ASID
      // fence takes everything. A walk in flight is abandoned by any fence (its page may
      // have been remapped while the walker was running), but a port that was waiting on
      // that walk is still owed an answer or its LSU waits forever. The answer is the
      // access's own page fault: its translation is no longer valid and the caller retries
      // against the post-fence tables. A hard flush (trap/kill) abandons everything because
      // the caller is being flushed by the same event and no answer is wanted.
      if (flush_i) begin
        ent_valid <= '0;
        pend      <= '0;
        rsp_valid <= '0;
        perf_sfence <= perf_sfence + 32'd1;
      end else if (sfence_valid_i) begin
        for (int unsigned p = 0; p < 3; p++) begin
          if (pend[p]) begin
            rsp_valid[p] <= 1'b1;
            rsp_ppn[p]   <= '0;
            rsp_size[p]  <= 2'd0;
            rsp_cause[p] <= pend_is_store[p] ? 4'd15 : 4'd13;
          end
        end
        pend <= '0;
        if (clear_all) begin
          ent_valid <= '0;
        end else begin
          for (int unsigned w = 0; w < WAYS; w++) begin
            if (!ent_g[w] && (ent_asid[w] == sfence_asid_i)
                && (!sfence_vaddr_i || same_page(ent_base[w], sfence_page_i,
                                                 ent_size[w]))) begin
              ent_valid[w] <= 1'b0;
            end
          end
        end
        perf_sfence <= perf_sfence + 32'd1;
      end
    end
  end

  assign rsp_valid_o = rsp_valid;
  assign rsp_ppn_o   = rsp_ppn;
  assign rsp_size_o  = rsp_size;
  assign rsp_cause_o = rsp_cause;
  always_comb begin
    for (int unsigned p = 0; p < 3; p++) rsp_fault_o[p] = (rsp_cause[p] != 4'd0);
  end
  assign pending_o   = pend;
  assign perf_hit_o  = perf_hit;
  assign perf_miss_o = perf_miss;
  assign perf_fill_o = perf_fill;
  assign perf_fault_o = perf_fault;
  assign perf_sfence_o = perf_sfence;
  assign perf_m_req_o = perf_m_req;

endmodule

`endif
