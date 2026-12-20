// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The page translator an LSU talks to: "this operation covers [base, base+SPAN); give me the
// physical address of any address inside it, or tell me which page faulted".
//
// Reports/15 section 15.111 put the PPN substitution in the LSU, and this is the part of it that
// is the same for both LSUs and worth writing once. What it adds over a bare lookup is the
// observation that makes the problem small: a unit-stride operation covers LANES*LANE_BYTES
// bytes plus at most one element, which is far less than a page, so it touches **at most two**
// 4 KiB pages however long the vector is. Two lookups answer the whole operation - and the
// second is usually skipped, because a 2 MiB or 1 GiB leaf answers for both.
//
// A mapping is stored as (tag, mask, base) with the mask taken from the leaf's own size, so the
// hit test is `(vaddr & ~mask) == tag` and the physical address is `base | (vaddr & mask)`. That
// pair is the standard formula and it is the reason the mask cannot be a constant 0xFFF: for a
// 2 MiB leaf the virtual bits [20:12] are part of the physical page offset, and a translator that
// concatenated the PPN with only the low twelve bits would hand the LSU a wrong address for every
// megapage in the system - silently, because the low bits would look plausible.
//
// It checks no permissions and walks nothing: the check is per access and lives in `sxrv_l2tlb`,
// the walk in `sxrv_ptw`. What this module decides is the two things a translator owes its
// caller - which pages to translate, and whether the operation may start at all.

`ifndef SXRV_XLATE_SV
`define SXRV_XLATE_SV

module sxrv_xlate #(
    parameter int unsigned PPN_W  = 44,
    parameter int unsigned ASID_W = 9,
    parameter int unsigned PAGE_BYTES = 4096
) (
    input  logic              clk_i,
    input  logic              rst_ni,
    // A trap, flush or mispredict: the translation in flight is abandoned and no answer follows.
    // The caller is being flushed by the same event.
    input  logic              flush_i,
    // ---------------------------------------------------------------- the operation
    input  logic              start_i,       // one pulse; the three fields below are valid
    // The *actual* range this operation will touch, not a fixed window: `base_i` is its first
    // address, `last_i` the last one, and `has_access_i` says whether it touches memory at all.
    // A fixed span is a bug with a schedule - `vl = 0` must fault nothing, a short `vl` must not
    // fault on bytes past its end, and a masked-off tail must not fault on a page it never
    // reaches (reports/15 section 15.113).
    input  logic [63:0]       base_i,
    input  logic [63:0]       last_i,
    input  logic              has_access_i,
    input  logic              is_store_i,    // decides the fault cause and nothing else
    input  logic [ASID_W-1:0] asid_i,
    output logic              busy_o,
    output logic              done_o,        // one pulse: translated, or faulted
    output logic              fault_o,       // valid with done_o
    output logic [63:0]       fault_vaddr_o,
    output logic [3:0]        fault_cause_o, // 13 load page fault, 15 store page fault
    // ---------------------------------------------------------------- the mapping
    // Any address inside the operation's span, once done_o has been seen with fault_o clear.
    input  logic [63:0]       addr_i,
    output logic [63:0]       paddr_o,
    output logic              mapped_o,
    // Operations whose range was longer than one page. Two slots cannot cover those, so a
    // caller that presents a whole `LMUL = 8` vector instead of a lane window would get a hole in
    // the middle - `mapped_o` catches it at the address, this counter catches it at the source.
    output logic [31:0]       span_err_o,
    // ---------------------------------------------------------------- lookup port
    output logic              lk_valid_o,
    input  logic              lk_ready_i,
    output logic [63:0]       lk_vaddr_o,
    output logic [ASID_W-1:0] lk_asid_o,
    // The direction of the access, because the cache is the only side that can decide whether a
    // write-less leaf is a permission failure, and the cause it reports depends on it (a load page
    // fault is 13 and a store page fault is 15). Without this the port is unusable for a real
    // translation cache: it would have to guess the direction from the address it was given.
    output logic              lk_is_store_o,
    input  logic              rsp_valid_i,
    output logic              rsp_ack_o,
    input  logic [PPN_W-1:0]  rsp_ppn_i,
    input  logic [1:0]        rsp_size_i,    // 00 4 KiB, 01 2 MiB, 10 1 GiB
    // The exact cause, not a fault bit: the cache is the only side that knows whether the failure
    // was a page fault (13/15) or an access fault (5/7), and re-deriving it here from `is_store`
    // would erase that distinction at the last hop before retirement (reports/15 section 15.115).
    input  logic [3:0]        rsp_cause_i
);

  localparam int unsigned SLOTS = 2;

  // One page offset mask per page size, as a function so the two uses (fill and hit) cannot
  // disagree about which size maps to which mask.
  function automatic logic [63:0] off_mask(input logic [1:0] size);
    case (size)
      2'b00:   off_mask = 64'h0000_0000_0000_0FFF;
      2'b01:   off_mask = 64'h0000_0000_001F_FFFF;
      default: off_mask = 64'h0000_0000_3FFF_FFFF;
    endcase
  endfunction

  typedef enum logic [2:0] {
    S_IDLE,
    S_REQ0,   // asking for the page of base_i
    S_WAIT0,
    S_REQ1,   // asking for the page of base_i + SPAN
    S_WAIT1,
    S_DONE   // answer latched, the caller may start
  } state_e;

  state_e state, state_n;

  logic [63:0]       base_q;
  logic [63:0]       last_q;      // the last address the operation will touch
  logic              has_q;
  logic [63:0]       span_err_q;  // operations whose range is longer than a page
  logic              is_store_q;
  logic [ASID_W-1:0] asid_q;
  logic [63:0]       want_q;      // the address the lookup in flight is for
  logic [63:0]       fault_vaddr_q;
  logic              fault_q;
  logic [3:0]        cause_q;

  logic [SLOTS-1:0][63:0]      tag;
  logic [SLOTS-1:0][63:0]      mask;
  logic [SLOTS-1:0][63:0]      pbase;   // {ppn, 12'b0}
  logic [SLOTS-1:0]            vld;

  // ---------------------------------------------------------------------------
  // The mapping, combinationally
  // ---------------------------------------------------------------------------
  logic        hit0, hit1, mapped;
  logic [63:0] paddr_hit;

  assign hit0 = vld[0] && ((addr_i & ~mask[0]) == tag[0]);
  assign hit1 = vld[1] && ((addr_i & ~mask[1]) == tag[1]);
  assign mapped  = has_q && (hit0 || hit1);
  assign mapped_o = mapped;
  // A superpage's virtual page-index bits are part of the physical offset, which is what the
  // mask supplies. Concatenating the PPN with addr_i[11:0] alone is the classic bug here.
  assign paddr_hit = hit1 ? (pbase[1] | (addr_i & mask[1])) : (pbase[0] | (addr_i & mask[0]));
  assign paddr_o   = paddr_hit;

  // The far end of the operation, covered either by a slot already filled or by the answer
  // arriving this cycle. The second half matters: a 2 MiB leaf answers for both pages of a
  // straddling access, and asking again for a page the answer already covers is a walk's worth of
  // latency for nothing.
  logic last_hit, last_hit_fill, covered;
  assign last_hit      = (vld[0] && ((last_q & ~mask[0]) == tag[0])) ||
                         (vld[1] && ((last_q & ~mask[1]) == tag[1]));
  assign last_hit_fill = rsp_valid_i && (rsp_cause_i == 4'd0) &&
                         ((last_q & ~off_mask(rsp_size_i)) == (want_q & ~off_mask(rsp_size_i)));
  assign covered       = last_hit || ((state == S_WAIT0) && last_hit_fill);

  // ---------------------------------------------------------------------------
  // Lookup
  // ---------------------------------------------------------------------------
  assign lk_valid_o = (state == S_REQ0) || (state == S_REQ1);
  assign lk_vaddr_o = want_q;
  assign lk_asid_o  = asid_q;
  assign lk_is_store_o = is_store_q;
  assign rsp_ack_o  = ((state == S_WAIT0) || (state == S_WAIT1)) && rsp_valid_i;

  logic fill_slot;   // which slot a response lands in
  assign fill_slot = (state == S_WAIT1);

  always_comb begin
    state_n = state;
    case (state)
      S_IDLE:  if (start_i)         state_n = has_access_i ? S_REQ0 : S_DONE;
      S_REQ0:  if (lk_ready_i)      state_n = S_WAIT0;
      // A fault ends the translation where it happened: asking for the far end of an operation
      // whose first page is not mapped would report the second address as the faulting one.
      S_WAIT0: if (rsp_valid_i)     state_n = ((rsp_cause_i != 4'd0) || covered) ? S_DONE : S_REQ1;
      S_REQ1:  if (lk_ready_i)      state_n = S_WAIT1;
      S_WAIT1: if (rsp_valid_i)     state_n = S_DONE;
      S_DONE:                       state_n = S_IDLE;
      default:                      state_n = S_IDLE;
    endcase
    // A flush abandons the translation wherever it is: the caller is being cleared for the same
    // reason and a mapping of the old address space must not survive it.
    if (flush_i && (state != S_IDLE) && !(start_i && (state == S_IDLE))) state_n = S_IDLE;
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      state         <= S_IDLE;
      base_q        <= '0;
      last_q        <= '0;
      is_store_q    <= 1'b0;
      has_q         <= 1'b0;
      span_err_q    <= '0;
      asid_q        <= '0;
      want_q        <= '0;
      fault_q       <= 1'b0;
      cause_q       <= 4'd0;
      fault_vaddr_q <= '0;
      tag           <= '0;
      mask          <= '0;
      pbase         <= '0;
      vld           <= '0;
    end else begin
      state <= state_n;

      // A new operation invalidates both slots: they describe the previous span, and a hit
      // against them would be a mapping nobody asked for this time.
      if (start_i && (state == S_IDLE)) begin
        base_q        <= base_i;
        last_q        <= last_i;
        has_q         <= has_access_i;
        // A range longer than a page cannot be covered by two slots, and the ways to get that
        // wrong are a silent hole (an address in the middle maps to nothing) and a silent
        // over-translation. The hole is what the counter watches; `mapped_o` is what stops a
        // caller from using an address that was never translated.
        if ((last_i - base_i) >= 64'(PAGE_BYTES)) span_err_q <= span_err_q + 1'b1;
        is_store_q    <= is_store_i;
        asid_q        <= asid_i;
        want_q        <= base_i;
        fault_q       <= 1'b0;
        fault_vaddr_q <= '0;
        vld           <= '0;
      end

      if (rsp_ack_o) begin
        // The next lookup, if the answer did not cover the span, is for the far end. Setting it
        // here and not in S_REQ1 is what keeps the address stable while the request is offered.
        want_q <= last_q;
        if (rsp_cause_i != 4'd0) begin
          fault_q       <= 1'b1;
          cause_q       <= rsp_cause_i;
          fault_vaddr_q <= want_q;
        end
        if (rsp_cause_i == 4'd0) begin
          tag[fill_slot]   <= want_q & ~off_mask(rsp_size_i);
          mask[fill_slot]  <= off_mask(rsp_size_i);
          pbase[fill_slot] <= {{(64 - PPN_W - 12){1'b0}}, rsp_ppn_i, 12'b0};
          vld[fill_slot]   <= 1'b1;
        end
      end
    end
  end

  // Nothing was translated, so nothing maps: a caller that starts an operation with no accesses
  // and then uses `paddr_o` gets a zero address and `mapped_o` low, not a stale page from the
  // previous operation.
  assign busy_o             = (state == S_REQ0) || (state == S_WAIT0) ||
                              (state == S_REQ1) || (state == S_WAIT1);
  assign done_o             = (state == S_DONE) && !flush_i;
  assign fault_o            = (state == S_DONE) && fault_q;
  assign fault_vaddr_o      = fault_vaddr_q;
  assign fault_cause_o      = cause_q;
  assign span_err_o         = 32'(span_err_q[31:0]);

endmodule

`endif
