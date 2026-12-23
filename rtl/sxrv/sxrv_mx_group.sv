// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Matrix-stream group manager.
//
// A group is one matrix-stream descriptor's complete logical transaction: a sequence of operand
// blocks, alternating over the two physical A/B panel pairs, plus the consumer retirements that
// drain them. This module owns the software-visible 3-bit group tag slot and the internal
// generation that keeps a reused tag from matching late panel metadata. It deliberately keeps
// producer completion (all blocks published) separate from consumer completion (all blocks
// retired), and only reports `wait_complete` when both hold.
//
// The first version keeps one active stream at a time in practice, but the storage is already a
// table of DMA_TAGS slots with per-slot generation, counters, error record, and status. The VIQ
// reads `status_o` to hold a `vmmacc.s` until the logical block pair named by `consume_seq` is
// READY, and to fault precisely when the stream has failed or the consumer would overrun the
// stream's total block count.

`ifndef SXRV_MX_GROUP_SV
`define SXRV_MX_GROUP_SV

module sxrv_mx_group #(
    parameter int unsigned TAGS = sxrv_pkg::DMA_TAGS
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    // ------------------------------------------------------------------ allocation at stream start
    input  logic                    alloc_valid_i,
    input  logic [2:0]              alloc_tag_i,
    output logic [TAGS-1:0]         tag_busy_o,
    output logic                    group_any_o,
    output logic [TAGS-1:0][7:0]    gen_table_o,
    // ------------------------------------------------------------------ descriptor result
    input  logic                    desc_valid_i,
    input  logic [2:0]              desc_tag_i,
    input  sxrv_pkg::mxstream_desc_t desc_i,
    input  logic                    desc_bad_i,
    input  logic [2:0]              desc_bad_tag_i,
    input  logic [3:0]              desc_bad_cause_i,
    // ------------------------------------------------------------------ producer progress / fault
    input  logic                    prod_block_valid_i,
    input  logic [2:0]              prod_block_tag_i,
    input  logic [15:0]             prod_block_seq_i,
    input  logic                    producer_done_valid_i,
    input  logic [2:0]              producer_done_tag_i,
    input  logic                    prod_fault_valid_i,
    input  logic [2:0]              prod_fault_tag_i,
    input  logic [15:0]             prod_fault_seq_i,
    input  logic                    prod_fault_operand_i,
    input  logic [3:0]              prod_fault_cause_i,
    input  logic [31:0]             prod_fault_addr_i,
    // ------------------------------------------------------------------ consumer retirement / wait ack
    input  logic                    consume_valid_i,
    input  logic [2:0]              consume_tag_i,
    input  logic [TAGS-1:0]         wait_ack_i,
    // A precise stream-consumer fault or an mxstream.wait fault aborts/clears the group slot so
    // the first version does not require a separate software mxstream.abort instruction.
    input  logic                    abort_valid_i,
    input  logic [2:0]              abort_tag_i,
    // ------------------------------------------------------------------ feed panel state and metadata
    input  logic [3:0][2:0]         panel_state_i,
    input  sxrv_pkg::mxstream_panel_meta_t panel_meta_i [4],
    input  logic                    producer_busy_i,
    // ------------------------------------------------------------------ status and cleanup
    output sxrv_pkg::mxstream_status_t status_o [TAGS],
    output logic                    clear_ready_o
);

  localparam logic [2:0] FS_READY = 3'd2;

  logic [TAGS-1:0]             allocated_q, desc_ok_q, failed_q, producer_done_q;
  logic [7:0]                  generation_q [TAGS];
  logic [15:0]                 total_q [TAGS];
  logic [15:0]                 consume_q [TAGS];
  logic [15:0]                 produced_q [TAGS];
  logic [15:0]                 fault_seq_q [TAGS];
  logic [3:0]                  k_steps_q [TAGS];
  logic [3:0]                  k_last_q [TAGS];
  logic [2:0]                  format_q [TAGS];
  logic                        first_panel_q [TAGS];
  logic                        fault_operand_q [TAGS];
  logic [3:0]                  fault_cause_q [TAGS];
  logic [31:0]                 fault_addr_q [TAGS];
  // Cleanup stays asserted after a wait acknowledgement or an abort until the producer has no
  // transfer left in flight and every physical panel has returned to FREE. It is a level rather
  // than a one-cycle pulse because an aborted stream may still have an A or B fill in the DMA
  // engine; clearing READY state only once would leave that fill to publish a stale panel after
  // the group slot had already gone away.
  logic                        cleanup_q;
  logic [TAGS-1:0]             slot_clear_c;
  logic                        all_panels_free_c;
  logic                        clear_any_c;

  always_comb begin
    for (int unsigned t = 0; t < TAGS; t++)
      slot_clear_c[t] = allocated_q[t] &&
                        (wait_ack_i[t] || (abort_valid_i && (abort_tag_i == 3'(t))));
    clear_any_c      = |slot_clear_c;
    all_panels_free_c = (panel_state_i[0] == 3'd0) && (panel_state_i[1] == 3'd0) &&
                        (panel_state_i[2] == 3'd0) && (panel_state_i[3] == 3'd0);
  end

  assign tag_busy_o   = allocated_q;
  // The slot being cleared is already gone from the active-stream view on the clear edge, which
  // lets the producer see the group disappear on the same clock edge as the wait/fault retirement
  // and return to IDLE in time for a back-to-back start on the very next cycle.
  assign group_any_o  = |(allocated_q & ~slot_clear_c);
  // Wait for the producer to finish any auxiliary DMA transfer before clearing feed/operand
  // state, so an in-flight fill is not torn out from under its beat handshakes.
  assign clear_ready_o = cleanup_q && !producer_busy_i;
  for (genvar g = 0; g < TAGS; g++) begin : gen_gen_table
    assign gen_table_o[g] = generation_q[g];
  end

  // Combinational status for the VIQ and the observation surface. The expected K is the
  // descriptor's k_steps for ordinary blocks and k_last (when non-zero) for the final block.
  // Pair readiness compares tag, generation, logical sequence and K against the feed metadata on
  // both operands of the expected physical panel. A READY buffer whose metadata does not match the
  // expected identity is a precise consumer fault rather than a readiness wait: the producer will
  // never refill a buffer that is already READY, so waiting for the matching pair would deadlock.
  always_comb begin
    for (int unsigned t = 0; t < TAGS; t++) begin
      sxrv_pkg::mxstream_status_t st;
      logic [15:0] seq, total;
      logic [3:0]  exp_k;
      logic        panel, pair;
      logic [1:0]  pidx, bidx;
      logic        a_ready, b_ready, a_match, b_match, mismatch_c;

      st = '0;
      seq = 16'd0; total = 16'd0; exp_k = 4'd0; panel = 1'b0; pair = 1'b0;
      pidx = 2'd0; bidx = 2'd0;
      a_ready = 1'b0; b_ready = 1'b0; a_match = 1'b0; b_match = 1'b0; mismatch_c = 1'b0;
      st.valid           = allocated_q[t];
      st.desc_valid      = desc_ok_q[t];
      st.failed          = failed_q[t];
      st.producer_done   = producer_done_q[t];
      st.consume_seq     = consume_q[t];
      st.produced_blocks = produced_q[t];
      st.total_blocks    = total_q[t];
      st.fault_seq       = fault_seq_q[t];
      st.fault_operand   = fault_operand_q[t];
      st.fault_cause     = failed_q[t] ? fault_cause_q[t] : 4'd2;
      st.format          = format_q[t];

      if (allocated_q[t]) begin
        seq   = consume_q[t];
        total = total_q[t];
        if (desc_ok_q[t] && (total != 16'd0)) begin
          if ((seq == (total - 16'd1)) && (k_last_q[t] != 4'd0))
            exp_k = k_last_q[t];
          else
            exp_k = k_steps_q[t];
          st.k_len      = exp_k;
          st.exhausted  = (seq >= total);
          panel         = first_panel_q[t] ^ seq[0];
          st.panel_id   = panel;
          pidx = {1'b0, panel};
          bidx = {1'b1, panel};
          a_ready = (panel_state_i[pidx] == FS_READY);
          b_ready = (panel_state_i[bidx] == FS_READY);
          a_match = a_ready &&
                    panel_meta_i[pidx].valid &&
                    (panel_meta_i[pidx].tag == 3'(t)) &&
                    (panel_meta_i[pidx].gen == generation_q[t]) &&
                    (panel_meta_i[pidx].seq == seq) &&
                    (panel_meta_i[pidx].k == exp_k);
          b_match = b_ready &&
                    panel_meta_i[bidx].valid &&
                    (panel_meta_i[bidx].tag == 3'(t)) &&
                    (panel_meta_i[bidx].gen == generation_q[t]) &&
                    (panel_meta_i[bidx].seq == seq) &&
                    (panel_meta_i[bidx].k == exp_k);
          pair = (seq < total) && a_match && b_match;
          mismatch_c = (seq < total) &&
                       ((a_ready && !a_match) || (b_ready && !b_match));
          st.pair_ready = pair;
          st.consumer_fault = (failed_q[t] && (seq >= fault_seq_q[t])) ||
                              (seq >= total) || mismatch_c;
          if (failed_q[t] && (seq >= fault_seq_q[t]))
            st.fault_cause = fault_cause_q[t];
          else if (mismatch_c) begin
            st.fault_seq     = seq;
            st.fault_operand = a_ready && !a_match ? 1'b0 : 1'b1;
            st.fault_cause   = 4'd2;
          end
          st.wait_complete   = !failed_q[t] && desc_ok_q[t] &&
                               producer_done_q[t] && (seq == total);
          st.wait_incomplete = !failed_q[t] && desc_ok_q[t] && (seq < total);
        end else if (failed_q[t]) begin
          // Descriptor fetch/validation failed before a valid total existed.
          st.consumer_fault = (seq >= fault_seq_q[t]);
        end
      end
      status_o[t] = st;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      allocated_q     <= '0;
      desc_ok_q       <= '0;
      failed_q        <= '0;
      producer_done_q <= '0;
      cleanup_q       <= 1'b0;
      for (int unsigned t = 0; t < TAGS; t++) begin
        generation_q[t]    <= 8'd0;
        total_q[t]         <= 16'd0;
        consume_q[t]       <= 16'd0;
        produced_q[t]      <= 16'd0;
        fault_seq_q[t]     <= 16'd0;
        k_steps_q[t]       <= 4'd0;
        k_last_q[t]        <= 4'd0;
        format_q[t]        <= 3'd0;
        first_panel_q[t]   <= 1'b0;
        fault_operand_q[t] <= 1'b0;
        fault_cause_q[t]   <= 4'd0;
        fault_addr_q[t]    <= 32'd0;
      end
    end else begin
      // Cleanup level: triggered by the edge that clears the slot, held until the producer is
      // idle and every panel is FREE.
      if (clear_any_c)
        cleanup_q <= 1'b1;
      else if (cleanup_q && !producer_busy_i && all_panels_free_c)
        cleanup_q <= 1'b0;
      if (alloc_valid_i && !allocated_q[alloc_tag_i]) begin
        allocated_q[alloc_tag_i]     <= 1'b1;
        desc_ok_q[alloc_tag_i]       <= 1'b0;
        failed_q[alloc_tag_i]        <= 1'b0;
        producer_done_q[alloc_tag_i] <= 1'b0;
        generation_q[alloc_tag_i]    <= generation_q[alloc_tag_i] + 8'd1;
        total_q[alloc_tag_i]         <= 16'd0;
        consume_q[alloc_tag_i]       <= 16'd0;
        produced_q[alloc_tag_i]      <= 16'd0;
        fault_seq_q[alloc_tag_i]     <= 16'd0;
        k_steps_q[alloc_tag_i]       <= 4'd0;
        k_last_q[alloc_tag_i]        <= 4'd0;
        format_q[alloc_tag_i]        <= 3'd0;
        first_panel_q[alloc_tag_i]   <= 1'b0;
        fault_operand_q[alloc_tag_i] <= 1'b0;
        fault_cause_q[alloc_tag_i]   <= 4'd0;
        fault_addr_q[alloc_tag_i]    <= 32'd0;
      end
      if (desc_valid_i && allocated_q[desc_tag_i] && !failed_q[desc_tag_i]) begin
        desc_ok_q[desc_tag_i]       <= 1'b1;
        total_q[desc_tag_i]         <= desc_i.blocks;
        consume_q[desc_tag_i]       <= 16'd0;
        produced_q[desc_tag_i]      <= 16'd0;
        producer_done_q[desc_tag_i] <= 1'b0;
        k_steps_q[desc_tag_i]       <= desc_i.k_steps;
        k_last_q[desc_tag_i]        <= desc_i.k_last;
        format_q[desc_tag_i]        <= desc_i.format;
        first_panel_q[desc_tag_i]   <= desc_i.first_panel;
      end
      if (desc_bad_i && allocated_q[desc_bad_tag_i] && !failed_q[desc_bad_tag_i]) begin
        failed_q[desc_bad_tag_i]        <= 1'b1;
        fault_seq_q[desc_bad_tag_i]     <= 16'd0;
        fault_operand_q[desc_bad_tag_i] <= 1'b0;
        fault_cause_q[desc_bad_tag_i]   <= desc_bad_cause_i;
        fault_addr_q[desc_bad_tag_i]    <= 32'd0;
      end
      if (prod_fault_valid_i && allocated_q[prod_fault_tag_i] &&
          !failed_q[prod_fault_tag_i]) begin
        failed_q[prod_fault_tag_i]        <= 1'b1;
        fault_seq_q[prod_fault_tag_i]     <= prod_fault_seq_i;
        fault_operand_q[prod_fault_tag_i] <= prod_fault_operand_i;
        fault_cause_q[prod_fault_tag_i]   <= prod_fault_cause_i;
        fault_addr_q[prod_fault_tag_i]    <= prod_fault_addr_i;
      end
      if (prod_block_valid_i && allocated_q[prod_block_tag_i] &&
          !failed_q[prod_block_tag_i])
        produced_q[prod_block_tag_i] <= 16'(prod_block_seq_i + 16'd1);
      if (producer_done_valid_i && allocated_q[producer_done_tag_i] &&
          !failed_q[producer_done_tag_i])
        producer_done_q[producer_done_tag_i] <= 1'b1;
      if (consume_valid_i && allocated_q[consume_tag_i] && desc_ok_q[consume_tag_i] &&
          (consume_q[consume_tag_i] < total_q[consume_tag_i]))
        consume_q[consume_tag_i] <= consume_q[consume_tag_i] + 16'd1;

      for (int unsigned t = 0; t < TAGS; t++) begin
        if (slot_clear_c[t]) begin
          allocated_q[t]     <= 1'b0;
          desc_ok_q[t]       <= 1'b0;
          failed_q[t]        <= 1'b0;
          producer_done_q[t] <= 1'b0;
          total_q[t]         <= 16'd0;
          consume_q[t]       <= 16'd0;
          produced_q[t]      <= 16'd0;
          fault_seq_q[t]     <= 16'd0;
          k_steps_q[t]       <= 4'd0;
          k_last_q[t]        <= 4'd0;
          format_q[t]        <= 3'd0;
          first_panel_q[t]   <= 1'b0;
          fault_operand_q[t] <= 1'b0;
          fault_cause_q[t]   <= 4'd0;
          fault_addr_q[t]    <= 32'd0;
        end
      end
    end
  end

endmodule

`endif // SXRV_MX_GROUP_SV
