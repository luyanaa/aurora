// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Matrix-stream producer.
//
// A stream descriptor names a contiguous sequence of packed INT8 operand blocks:
//
//   a_base, b_base                 first A/B block base pointers (64-bit, low ADDR_W used)
//   a_stride, b_stride             bytes between successive A/B blocks
//   blocks                         number of logical K-blocks (1..65535)
//   k_steps, k_last                K words per ordinary block and for the final block (1..8;
//                                  k_last = 0 repeats k_steps)
//   format                         MXF_INT8 (4) or MXF_FP8 (3)
//   flags                          must be zero in this first version
//   completion tag                 must equal the tag carried by mxstream.start
//   first_panel                    starting physical panel (alternates each block)
//
// Each block is delivered as one synthetic packed-pair descriptor with two rows: row 0 is A and
// row 1 is B, targeting the packed A/B buffers of the same physical panel (the B destination is
// 0x800 bytes after the A destination in the panel window). The source row stride carries the
// difference between the B and A block pointers, so one auxiliary DMA execution streams both
// operands, lets the DMA port issue the two row bursts back-to-back, and lets the feed unpack A
// while B is still arriving. The producer advances as soon as the DMA has accepted all write
// beats (the DMA's auxiliary path is released from feed-unpack drain) and waits only for the next
// target panel pair to be FREE. The VIQ's `vmmacc.s` still consumes at its own pace; no software
// wait/fence is needed per block.

`ifndef SXRV_MX_STREAM_SV
`define SXRV_MX_STREAM_SV

module sxrv_mx_stream #(
    parameter int unsigned N      = 8,
    parameter int unsigned BYTES  = 64,
    parameter int unsigned ADDR_W = 32,
    parameter int unsigned TAGS   = sxrv_pkg::DMA_TAGS
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // ------------------------------------------------------------------ mxstream.start
    input  logic                        start_valid_i,
    output logic                        start_ready_o,
    input  logic [ADDR_W-1:0]           start_desc_addr_i,
    input  logic [2:0]                  start_tag_i,
    output logic                        start_fault_o,
    output logic                        alloc_valid_o,
    output logic [2:0]                  alloc_tag_o,
    input  logic [TAGS-1:0]             group_tag_busy_i,
    input  logic                        group_any_i,
    input  logic [TAGS-1:0][7:0]        group_gen_i,
    // ------------------------------------------------------------------ auxiliary DMA engine port
    output logic                        aux_valid_o,
    output logic                        aux_exec_o,
    output logic [ADDR_W-1:0]           aux_addr_o,
    output logic [255:0]                aux_desc_o,
    input  logic                        aux_ready_i,
    input  logic                        aux_done_i,
    input  logic                        aux_fault_i,
    input  logic [255:0]                aux_desc_data_i,
    input  logic                        aux_fault_row_i,
    // ------------------------------------------------------------------ group manager events
    output logic                        desc_valid_o,
    output logic [2:0]                  desc_tag_o,
    output sxrv_pkg::mxstream_desc_t    desc_o,
    output logic                        desc_bad_o,
    output logic [2:0]                  desc_bad_tag_o,
    output logic [3:0]                  desc_bad_cause_o,
    output logic                        prod_block_valid_o,
    output logic [2:0]                  prod_block_tag_o,
    output logic [15:0]                 prod_block_seq_o,
    output logic                        producer_done_valid_o,
    output logic [2:0]                  producer_done_tag_o,
    output logic                        prod_fault_valid_o,
    output logic [2:0]                  prod_fault_tag_o,
    output logic [15:0]                 prod_fault_seq_o,
    output logic                        prod_fault_operand_o,
    output logic [3:0]                  prod_fault_cause_o,
    output logic [31:0]                 prod_fault_addr_o,
    // ------------------------------------------------------------------ feed metadata sideband
    output sxrv_pkg::mxstream_panel_meta_t fill_meta_o,
    input  logic [3:0][2:0]             panel_state_i,
    output logic                        busy_o
);

  localparam int unsigned LOG_BYTES = (BYTES > 1) ? $clog2(BYTES) : 1;
  localparam logic [31:0] PACK_A0 = 32'h4000_1000;
  localparam logic [31:0] PACK_PANEL_STEP = 32'h0000_0400;
  localparam logic [31:0] PACK_PAIR_STRIDE = 32'h0000_0800;
  localparam logic [2:0]  FS_FREE = 3'd0;

  typedef enum logic [3:0] {
    S_IDLE          = 4'd0,
    S_FETCH_REQ     = 4'd1,
    S_FETCH_WAIT    = 4'd2,
    S_BLOCK_WAIT    = 4'd3,
    S_FILL_WAIT     = 4'd4,
    S_PRODUCER_DONE = 4'd8,
    S_FAILED        = 4'd9
  } state_e;

  state_e state_q;
  logic [2:0]          tag_q;
  logic [ADDR_W-1:0]   desc_addr_q;
  logic [31:0]         a_base_q, b_base_q, a_stride_q, b_stride_q;
  logic [15:0]         blocks_q, prod_seq_q;
  logic [3:0]          k_steps_q, k_last_q;
  logic [2:0]          format_q;
  logic                first_panel_q;

  // ------------------------------------------------------------------ descriptor parse/validate
  logic [63:0] p_a_base64, p_b_base64;
  logic [31:0] p_a_base, p_b_base, p_a_stride, p_b_stride;
  logic [15:0] p_blocks;
  logic [7:0]  p_k_steps8, p_k_last8, p_flags;
  logic [3:0]  p_k_steps, p_k_last;
  logic [2:0]  p_format;
  logic        p_first;
  logic [31:0] p_max_bytes;
  logic [63:0] p_last_off_a, p_last_off_b, p_end_a, p_end_b;
  logic        p_ok;
  sxrv_pkg::mxstream_desc_t p_desc;

  always_comb begin
    p_a_base64 = aux_desc_data_i[63:0];
    p_b_base64 = aux_desc_data_i[127:64];
    p_a_base   = p_a_base64[31:0];
    p_b_base   = p_b_base64[31:0];
    p_a_stride = aux_desc_data_i[159:128];
    p_b_stride = aux_desc_data_i[191:160];
    p_blocks   = aux_desc_data_i[207:192];
    p_k_steps8 = aux_desc_data_i[215:208];
    p_k_last8  = aux_desc_data_i[223:216];
    p_format   = aux_desc_data_i[226:224];
    p_flags    = aux_desc_data_i[239:232];
    p_first    = aux_desc_data_i[248];
    p_k_steps  = (p_k_steps8 >= 8'd1 && p_k_steps8 < 8'd9) ? p_k_steps8[3:0] : 4'd0;
    p_k_last   = (p_k_last8 == 8'd0) ? 4'd0 :
                 ((p_k_last8 >= 8'd1 && p_k_last8 < 8'd9) ? p_k_last8[3:0] : 4'd0);
    p_max_bytes = 32'((p_k_last8 > p_k_steps8 ? p_k_last8 : p_k_steps8)) * 32'(N);
    p_last_off_a = (p_blocks != 16'd0) ? (64'(p_blocks) - 64'd1) * 64'(p_a_stride) : 64'd0;
    p_last_off_b = (p_blocks != 16'd0) ? (64'(p_blocks) - 64'd1) * 64'(p_b_stride) : 64'd0;
    p_end_a = 64'(p_a_base) + p_last_off_a + 64'(p_max_bytes);
    p_end_b = 64'(p_b_base) + p_last_off_b + 64'(p_max_bytes);

    p_ok = (p_blocks != 16'd0) &&
           (p_k_steps8 >= 8'd1) && (p_k_steps8 < 8'd9) &&
           ((p_k_last8 == 8'd0) || ((p_k_last8 >= 8'd1) && (p_k_last8 < 8'd9))) &&
           ((p_format == 3'(sxrv_mx_pkg::MXF_INT8)) ||
            (p_format == 3'(sxrv_mx_pkg::MXF_FP8))) &&
           (p_flags == 8'd0) &&
           (aux_desc_data_i[231:227] == 5'd0) &&
           (aux_desc_data_i[247:243] == 5'd0) &&
           (aux_desc_data_i[255:249] == 7'd0) &&
           (aux_desc_data_i[242:240] == 3'(tag_q)) &&
           (p_a_base64[63:32] == 32'd0) && (p_b_base64[63:32] == 32'd0) &&
           (p_a_base[LOG_BYTES-1:0] == '0) && (p_b_base[LOG_BYTES-1:0] == '0) &&
           (p_end_a < ((64'd1 << ADDR_W) + 64'd1)) &&
           (p_end_b < ((64'd1 << ADDR_W) + 64'd1)) &&
           ((p_blocks == 16'd1) ||
            ((p_a_stride[LOG_BYTES-1:0] == '0) &&
             (p_b_stride[LOG_BYTES-1:0] == '0) &&
             (p_a_stride >= p_max_bytes) && (p_b_stride >= p_max_bytes)));

    p_desc          = '0;
    p_desc.blocks   = p_blocks;
    p_desc.k_steps  = p_k_steps;
    p_desc.k_last   = p_k_last;
    p_desc.format   = p_format;
    p_desc.first_panel = p_first;
  end

  // ------------------------------------------------------------------ logical block coordinates
  logic [3:0]  blk_k;
  logic [31:0] blk_bytes;
  logic        blk_panel;
  logic [31:0] blk_src_a, blk_src_b;
  logic [15:0] issue_seq_c;
  logic [3:0]  issue_k_c;
  logic [31:0] issue_bytes_c;
  logic        issue_panel_c;
  logic [31:0] issue_src_a_c, issue_src_b_c, issue_dst_a_c;
  logic        issue_pair_free_c;

  // Current block metadata/fault address.
  always_comb begin
    if ((blocks_q != 16'd0) && (prod_seq_q == (blocks_q - 16'd1)) && (k_last_q != 4'd0))
      blk_k = k_last_q;
    else
      blk_k = k_steps_q;
    blk_bytes = 32'(blk_k) * 32'(N);
    blk_panel = first_panel_q ^ prod_seq_q[0];
    blk_src_a = a_base_q + (32'(prod_seq_q) * a_stride_q);
    blk_src_b = b_base_q + (32'(prod_seq_q) * b_stride_q);
  end

  // The descriptor being issued, which is the next block on the same cycle the previous
  // transfer reports completion, so the DMA engine can accept it without an idle cycle.
  always_comb begin
    if ((state_q == S_FILL_WAIT) && aux_done_i && !aux_fault_i &&
        (blocks_q != 16'd0) && (prod_seq_q != (blocks_q - 16'd1)))
      issue_seq_c = prod_seq_q + 16'd1;
    else
      issue_seq_c = prod_seq_q;
    if ((blocks_q != 16'd0) && (issue_seq_c == (blocks_q - 16'd1)) && (k_last_q != 4'd0))
      issue_k_c = k_last_q;
    else
      issue_k_c = k_steps_q;
    issue_bytes_c = 32'(issue_k_c) * 32'(N);
    issue_panel_c = first_panel_q ^ issue_seq_c[0];
    issue_src_a_c = a_base_q + (32'(issue_seq_c) * a_stride_q);
    issue_src_b_c = b_base_q + (32'(issue_seq_c) * b_stride_q);
    issue_dst_a_c = PACK_A0 + (32'(issue_panel_c) * PACK_PANEL_STEP);
    issue_pair_free_c = (panel_state_i[issue_panel_c] == FS_FREE) &&
                        (panel_state_i[2 + issue_panel_c] == FS_FREE);
  end

  // A two-row packed-panel descriptor: row 0 reads A and writes the panel's packed A buffer;
  // row 1 reads B (source stride = B pointer - A pointer, modulo ADDR_W) and writes the packed B
  // buffer (destination stride = the fixed +0x800 panel-pair offset).
  function automatic logic [255:0] mk_packed_pair(input logic [31:0] src_a,
                                                  input logic [31:0] src_b,
                                                  input logic [31:0] dst_a,
                                                  input logic [15:0] bytes);
    logic [255:0] d;
    begin
      d = '0;
      d[63:0]    = {32'd0, src_a};
      d[127:64]  = {32'd0, dst_a};
      d[159:128] = src_b - src_a;
      d[191:160] = PACK_PAIR_STRIDE;
      d[207:192] = 16'd2;
      d[223:208] = bytes;
      return d;
    end
  endfunction

  // ------------------------------------------------------------------ start / allocation
  // An occupied tag or an already-active stream faults immediately instead of making software
  // wait; an unaligned descriptor pointer is refused for the same reason.
  assign start_ready_o  = 1'b1;
  assign start_fault_o  = group_any_i || group_tag_busy_i[start_tag_i] ||
                          (state_q != S_IDLE) ||
                          (start_desc_addr_i[LOG_BYTES-1:0] != '0);
  assign alloc_valid_o  = start_valid_i && start_ready_o && !start_fault_o;
  assign alloc_tag_o    = start_tag_i;

  // ------------------------------------------------------------------ auxiliary handshakes
  always_comb begin
    aux_valid_o = 1'b0;
    aux_exec_o  = 1'b0;
    aux_addr_o  = '0;
    aux_desc_o  = '0;
    case (state_q)
      S_FETCH_REQ: begin
        aux_valid_o = group_any_i;
        aux_addr_o  = desc_addr_q;
      end
      S_BLOCK_WAIT: begin
        aux_valid_o = group_any_i && issue_pair_free_c;
        aux_exec_o  = 1'b1;
        aux_desc_o  = mk_packed_pair(issue_src_a_c, issue_src_b_c, issue_dst_a_c,
                                     16'(issue_bytes_c));
      end
      S_FILL_WAIT: begin
        // Back-to-back handoff: when the current transfer completes and the next block's panel
        // pair is already FREE, present the next pair descriptor in the same cycle. The DMA
        // engine is idle at this point and accepts it on the completion edge without a bubble.
        aux_valid_o = group_any_i && aux_done_i && !aux_fault_i &&
                      (blocks_q != 16'd0) && (prod_seq_q != (blocks_q - 16'd1)) &&
                      issue_pair_free_c;
        aux_exec_o  = 1'b1;
        aux_desc_o  = mk_packed_pair(issue_src_a_c, issue_src_b_c, issue_dst_a_c,
                                     16'(issue_bytes_c));
      end
      default: ;
    endcase
  end

  // ------------------------------------------------------------------ group event pulses
  assign desc_valid_o     = group_any_i && (state_q == S_FETCH_WAIT) &&
                            aux_done_i && !aux_fault_i && p_ok;
  assign desc_tag_o       = tag_q;
  assign desc_o           = p_desc;
  assign desc_bad_o       = group_any_i && (state_q == S_FETCH_WAIT) &&
                            (aux_fault_i || (aux_done_i && !p_ok));
  assign desc_bad_tag_o   = tag_q;
  assign desc_bad_cause_o = ((state_q == S_FETCH_WAIT) && aux_fault_i && !aux_done_i)
                            ? 4'd7 : 4'd2;

  assign prod_fault_valid_o   = group_any_i && (state_q == S_FILL_WAIT) && aux_fault_i;
  assign prod_fault_tag_o     = tag_q;
  assign prod_fault_seq_o     = prod_seq_q;
  assign prod_fault_operand_o = aux_fault_row_i;
  assign prod_fault_cause_o   = 4'd7;
  assign prod_fault_addr_o    = aux_fault_row_i ? blk_src_b : blk_src_a;

  assign prod_block_valid_o   = group_any_i && (state_q == S_FILL_WAIT) &&
                                aux_done_i && !aux_fault_i;
  assign prod_block_tag_o     = tag_q;
  assign prod_block_seq_o     = prod_seq_q;
  assign producer_done_valid_o = prod_block_valid_o &&
                                 (prod_seq_q == (blocks_q - 16'd1));
  assign producer_done_tag_o  = tag_q;

  // ------------------------------------------------------------------ feed metadata sideband
  always_comb begin
    fill_meta_o = '0;
    if ((state_q == S_BLOCK_WAIT) || (state_q == S_FILL_WAIT)) begin
      fill_meta_o.valid = 1'b1;
      fill_meta_o.tag   = tag_q;
      fill_meta_o.gen   = group_gen_i[tag_q];
      fill_meta_o.seq   = prod_seq_q;
      fill_meta_o.k     = blk_k;
    end
  end

  assign busy_o = (state_q != S_IDLE);

  // ------------------------------------------------------------------ producer FSM
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q       <= S_IDLE;
      tag_q         <= 3'd0;
      desc_addr_q   <= '0;
      a_base_q      <= 32'd0;
      b_base_q      <= 32'd0;
      a_stride_q    <= 32'd0;
      b_stride_q    <= 32'd0;
      blocks_q      <= 16'd0;
      prod_seq_q    <= 16'd0;
      k_steps_q     <= 4'd0;
      k_last_q      <= 4'd0;
      format_q      <= 3'd0;
      first_panel_q <= 1'b0;
    end else begin
      case (state_q)
        S_IDLE: begin
          if (alloc_valid_o) begin
            tag_q       <= start_tag_i;
            desc_addr_q <= start_desc_addr_i;
            prod_seq_q  <= 16'd0;
            state_q     <= S_FETCH_REQ;
          end
        end
        S_FETCH_REQ: begin
          if (!group_any_i)
            state_q <= S_IDLE;
          else if (aux_ready_i)
            state_q <= S_FETCH_WAIT;
        end
        S_FETCH_WAIT: begin
          if (!group_any_i) begin
            if (aux_done_i || aux_fault_i) state_q <= S_IDLE;
          end else if (aux_fault_i) begin
            state_q <= S_FAILED;
          end else if (aux_done_i) begin
            if (p_ok) begin
              a_base_q      <= p_a_base;
              b_base_q      <= p_b_base;
              a_stride_q    <= p_a_stride;
              b_stride_q    <= p_b_stride;
              blocks_q      <= p_blocks;
              prod_seq_q    <= 16'd0;
              k_steps_q     <= p_k_steps;
              k_last_q      <= p_k_last;
              format_q      <= p_format;
              first_panel_q <= p_first;
              state_q       <= S_BLOCK_WAIT;
            end else begin
              state_q <= S_FAILED;
            end
          end
        end
        S_BLOCK_WAIT: begin
          if (!group_any_i)
            state_q <= S_IDLE;
          else if (issue_pair_free_c && aux_ready_i)
            state_q <= S_FILL_WAIT;
        end
        S_FILL_WAIT: begin
          if (!group_any_i) begin
            if (aux_done_i || aux_fault_i) state_q <= S_IDLE;
          end else if (aux_fault_i) begin
            state_q <= S_FAILED;
          end else if (aux_done_i) begin
            if (prod_seq_q == (blocks_q - 16'd1))
              state_q <= S_PRODUCER_DONE;
            else begin
              prod_seq_q <= prod_seq_q + 16'd1;
              if (issue_pair_free_c && aux_ready_i)
                state_q <= S_FILL_WAIT;
              else
                state_q <= S_BLOCK_WAIT;
            end
          end
        end
        S_PRODUCER_DONE, S_FAILED: begin
          if (!group_any_i) state_q <= S_IDLE;
        end
        default: state_q <= S_IDLE;
      endcase
    end
  end

  // synopsys translate_off
  initial begin
    if ((N < 1) || (N > 32) || ((N & (N - 1)) != 0))
      $fatal(1, "sxrv_mx_stream: N = %0d is outside the power-of-two stream tile width 1..32", N);
    if ((BYTES < 1) || ((BYTES & (BYTES - 1)) != 0))
      $fatal(1, "sxrv_mx_stream: BYTES = %0d is not a power of two", BYTES);
  end
  // synopsys translate_on

endmodule

`endif // SXRV_MX_STREAM_SV
