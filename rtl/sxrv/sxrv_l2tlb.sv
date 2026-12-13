// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Shared L2 TLB with three request ports and a three-way PTW arbiter.
//
// Port 0  scalar core (ITLB/DTLB miss, highest priority: a precise trap must never
//         wait behind a vector fill)
// Port 1  HBLSU head/tail double lookup: the two addresses of a unit-stride access are
//         presented as consecutive lookups, never one per element
// Port 2  HOLSU vector TLB miss
//
// One page fill is outstanding at a time. Ports that miss on the page currently being
// filled are merged onto that fill, which is what keeps a gather with 16 elements per
// cycle from generating 16 page walks.

`ifndef SXRV_L2TLB_SV
`define SXRV_L2TLB_SV

module sxrv_l2tlb #(
    parameter int unsigned ENTRIES = sxrv_pkg::TLB_ENTRIES,
    parameter int unsigned WAYS    = sxrv_pkg::TLB_WAYS,
    parameter int unsigned PPN_W   = 44
) (
    input  logic                  clk_i,
    input  logic                  rst_ni,
    input  logic                  flush_i,
    // ---------------------------------------------------------------- request ports
    input  logic [2:0]            req_valid_i,
    output logic [2:0]            req_ready_o,
    input  logic [2:0][63:0]      req_vaddr_i,
    input  logic [2:0]            req_is_2m_i,
    output logic [2:0]            rsp_valid_o,
    input  logic [2:0]            rsp_ack_i,
    output logic [2:0][PPN_W-1:0] rsp_ppn_o,
    output logic [2:0]            rsp_fault_o,
    // ---------------------------------------------------------------- PTW
    output logic                  ptw_valid_o,
    input  logic                  ptw_ready_i,
    output logic [63:0]           ptw_vaddr_o,
    output logic                  ptw_is_2m_o,
    input  logic                  ptw_rsp_valid_i,
    input  logic [PPN_W-1:0]      ptw_rsp_ppn_i,
    input  logic                  ptw_rsp_fault_i,
    // ---------------------------------------------------------------- status
    output logic [2:0]            pending_o,
    output logic [31:0]           perf_hit_o,
    output logic [31:0]           perf_miss_o,
    output logic [31:0]           perf_fill_o
);

  localparam int unsigned SETS  = ENTRIES / WAYS;
  localparam int unsigned IDX_W = $clog2(SETS);
  localparam int unsigned WAY_W = $clog2(WAYS);

  typedef enum logic [1:0] {S_IDLE, S_REQ, S_WAIT} state_e;
  state_e state, state_n;

  // ---------------------------------------------------------------------------
  // Storage
  // ---------------------------------------------------------------------------
  logic [SETS-1:0][WAYS-1:0]            ent_valid;
  logic [SETS-1:0][WAYS-1:0][39:0]      ent_tag;
  logic [SETS-1:0][WAYS-1:0][PPN_W-1:0] ent_ppn;
  logic [SETS-1:0][WAY_W-1:0]           rr;

  // ---------------------------------------------------------------------------
  // Ports
  // ---------------------------------------------------------------------------
  logic [2:0]            pend;
  logic [2:0][63:0]      pend_vaddr;
  logic [2:0]            pend_is_2m;
  logic [2:0]            rsp_valid;
  logic [2:0][PPN_W-1:0] rsp_ppn;
  logic [2:0]            rsp_fault;

  logic [63:0]           page_vaddr;
  logic                  page_is_2m;

  // ---------------------------------------------------------------------------
  // Lookup
  // ---------------------------------------------------------------------------
  function automatic logic [IDX_W-1:0] set_index(input logic [63:0] va, input logic is_2m);
    return is_2m ? IDX_W'(va[21 +: IDX_W]) : IDX_W'(va[12 +: IDX_W]);
  endfunction

  function automatic logic [39:0] va_tag(input logic [63:0] va, input logic is_2m);
    return {is_2m ? 28'(va[63:22]) : 28'(va[63:12]), is_2m, 11'b0};
  endfunction

  logic [2:0]            hit;
  logic [2:0][PPN_W-1:0] hit_ppn;
  logic [2:0][IDX_W-1:0] req_set;
  logic [2:0][39:0]      req_tag;

  always_comb begin
    for (int unsigned p = 0; p < 3; p++) begin
      req_set[p] = set_index(req_vaddr_i[p], req_is_2m_i[p]);
      req_tag[p] = va_tag(req_vaddr_i[p], req_is_2m_i[p]);
      hit[p]     = 1'b0;
      hit_ppn[p] = '0;
      for (int unsigned w = 0; w < WAYS; w++) begin
        if (ent_valid[req_set[p]][w] && (ent_tag[req_set[p]][w] == req_tag[p])) begin
          hit[p]     = 1'b1;
          hit_ppn[p] = ent_ppn[req_set[p]][w];
        end
      end
    end
  end

  assign req_ready_o = ~pend & ~rsp_valid;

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
  assign ptw_is_2m_o = page_is_2m;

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
    if (flush_i) state_n = S_IDLE;
  end

  // ---------------------------------------------------------------------------
  // State
  // ---------------------------------------------------------------------------
  logic [31:0] perf_hit, perf_miss, perf_fill;

  always_ff @(posedge clk_i or negedge rst_ni) begin : state_regs
    logic [IDX_W-1:0] fill_set;
    logic [WAY_W-1:0] fill_way;
    if (!rst_ni) begin
      state     <= S_IDLE;
      ent_valid <= '0;
      ent_tag   <= '0;
      ent_ppn   <= '0;
      rr        <= '0;
      pend      <= '0;
      rsp_valid <= '0;
      rsp_fault <= '0;
      page_vaddr <= '0;
      page_is_2m <= 1'b0;
      perf_hit   <= '0;
      perf_miss  <= '0;
      perf_fill  <= '0;
      for (int unsigned p = 0; p < 3; p++) begin
        pend_vaddr[p] <= '0;
        pend_is_2m[p] <= 1'b0;
        rsp_ppn[p]    <= '0;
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
          if (hit[p]) begin
            rsp_valid[p] <= 1'b1;
            rsp_ppn[p]   <= hit_ppn[p];
            rsp_fault[p] <= 1'b0;
            perf_hit     <= perf_hit + 32'd1;
          end else begin
            pend[p]       <= 1'b1;
            pend_vaddr[p] <= req_vaddr_i[p];
            pend_is_2m[p] <= req_is_2m_i[p];
            perf_miss     <= perf_miss + 32'd1;
          end
        end
      end

      // Latch the page under service when the request is issued.
      if (state == S_IDLE && state_n == S_REQ) begin
        page_vaddr <= pend_vaddr[pend[0] ? 2'd0 : (pend[1] ? 2'd1 : 2'd2)];
        page_is_2m <= pend_is_2m[pend[0] ? 2'd0 : (pend[1] ? 2'd1 : 2'd2)];
      end

      // Fill and answer every port waiting on this page (the merge path).
      if ((state == S_WAIT) && ptw_rsp_valid_i) begin
        fill_set = set_index(page_vaddr, page_is_2m);
        fill_way = rr[fill_set];
        ent_valid[fill_set][fill_way] <= 1'b1;
        ent_tag[fill_set][fill_way]   <= va_tag(page_vaddr, page_is_2m);
        ent_ppn[fill_set][fill_way]   <= ptw_rsp_ppn_i;
        rr[fill_set]                  <= WAY_W'(fill_way + 1'b1);
        perf_fill                     <= perf_fill + 32'd1;
        for (int unsigned p = 0; p < 3; p++) begin
          if (pend[p] && (pend_vaddr[p] == page_vaddr) && (pend_is_2m[p] == page_is_2m)) begin
            pend[p]      <= 1'b0;
            rsp_valid[p] <= 1'b1;
            rsp_ppn[p]   <= ptw_rsp_ppn_i;
            rsp_fault[p] <= ptw_rsp_fault_i;
          end
        end
      end

      // Flush drops translations and pending fills, but not the PTW handshake itself.
      if (flush_i) begin
        ent_valid <= '0;
        pend      <= '0;
        rsp_valid <= '0;
      end
    end
  end

  assign rsp_valid_o = rsp_valid;
  assign rsp_ppn_o   = rsp_ppn;
  assign rsp_fault_o = rsp_fault;
  assign pending_o   = pend;
  assign perf_hit_o  = perf_hit;
  assign perf_miss_o = perf_miss;
  assign perf_fill_o = perf_fill;

endmodule

`endif
