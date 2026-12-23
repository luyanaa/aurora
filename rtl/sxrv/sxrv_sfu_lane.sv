// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// One distributed SFU lane engine.
//
// Two implementation options share the same VRF read/write contract and the
// same range/classification data:
//   * SFU_IMPL_PWL (path B): per-lane fixed-point PWL table arithmetic with two
//     elements (one 64-bit SEW-32 granule) per cycle.  One extra VRF read port
//     and one extra VRF write port let it run concurrently with VFU.
//   * SFU_IMPL_MICRO (path A): a per-lane micro-sequenced execution of the same
//     range split through the lane's shared FP32 FMA cell; the lane wrapper
//     serialises VFU and SFU for this option because the FMA/macro is shared.
//
// Geometry is one 64-bit granule per cycle: two SEW-32 elements per lane, or
// 16 FP32 elements/cycle over eight lanes in the PWL option.  Tail policy:
// vta=1 writes only the computed granules (and zero in the high half of an odd
// vl granule); vta=0 reads the old vd and copies every tail granule.  The
// shared coefficient ROM is queried through the two coeff ports.

`ifndef SXRV_SFU_LANE_SV
`define SXRV_SFU_LANE_SV


module sxrv_sfu_lane #(
    parameter int unsigned REGS       = sxrv_pkg::VRF_REGS,
    parameter int unsigned ELEMS      = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned ELEM_BITS  = sxrv_pkg::ELEN_BITS,
    parameter sxrv_sfu_pkg::sfu_impl_e SFU_MODE = sxrv_sfu_pkg::SFU_IMPL_PWL
) (
    input  logic                         clk_i,
    input  logic                         rst_ni,
    input  logic                         flush_i,
    // Session start (one cycle) and descriptors
    input  logic                         start_i,
    input  sxrv_sfu_pkg::sfu_op_e        op_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_src2_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_dst_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_acc_i,
    input  logic [$clog2(2*ELEMS+1)-1:0] elems_i,
    input  logic                         vta_i,
    // Dedicated VRF read port (granule-addressed; data returns next cycle)
    output logic                         rd_en_o,
    output logic [$clog2(REGS)-1:0]      rd_reg_o,
    output logic [$clog2(ELEMS)-1:0]     rd_elem_o,
    input  logic                         rd_accept_i,
    input  logic                         rd_valid_i,
    input  logic [ELEM_BITS-1:0]         rd_data_i,
    // Dedicated VRF write port
    output logic                         wr_en_o,
    output logic [$clog2(ELEMS)-1:0]     wr_elem_o,
    output logic [ELEM_BITS-1:0]         wr_data_o,
    output logic [ELEM_BITS/8-1:0]       wr_be_o,
    input  logic                         wr_accept_i,
    // Shared coefficient ROM query (two halves per lane)
    output logic [1:0][3:0]              coeff_tbl_o,
    output logic [1:0][8:0]              coeff_seg_o,
    input  logic [1:0][63:0]             coeff_data_i,
    // Shared lane FP macro ports (used by path A; tied idle by path B)
    output logic                         fp_valid_o,
    output logic [1:0]                   fp_op_o,
    output logic [1:0]                   fp_fmt_o,
    output logic [63:0]                  fp_a_o,
    output logic [63:0]                  fp_b_o,
    output logic [63:0]                  fp_c_o,
    input  logic                         fp_ready_i,
    input  logic                         fp_valid_i,
    input  logic [63:0]                  fp_result_i,
    input  logic [4:0]                   fp_status_i,
    // Status
    output logic                         busy_o,
    output logic                         done_o,
    output logic [4:0]                   flags_o
);


  import sxrv_sfu_pkg::*;

  generate
    if (SFU_MODE == SFU_IMPL_PWL) begin : gen_pwl
      sxrv_sfu_lane_pwl #(
          .REGS     (REGS),
          .ELEMS    (ELEMS),
          .ELEM_BITS(ELEM_BITS)
      ) u_impl (.*);
    end else begin : gen_micro
      sxrv_sfu_lane_micro #(
          .REGS     (REGS),
          .ELEMS    (ELEMS),
          .ELEM_BITS(ELEM_BITS)
      ) u_impl (.*);
    end
  endgenerate

endmodule

module sxrv_sfu_lane_pwl #(
    parameter int unsigned REGS       = sxrv_pkg::VRF_REGS,
    parameter int unsigned ELEMS      = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned ELEM_BITS  = sxrv_pkg::ELEN_BITS
) (
    input  logic                         clk_i,
    input  logic                         rst_ni,
    input  logic                         flush_i,
    // Session start (one cycle) and descriptors
    input  logic                         start_i,
    input  sxrv_sfu_pkg::sfu_op_e        op_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_src2_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_dst_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_acc_i,
    input  logic [$clog2(2*ELEMS+1)-1:0] elems_i,
    input  logic                         vta_i,
    // Dedicated VRF read port (granule-addressed; data returns next cycle)
    output logic                         rd_en_o,
    output logic [$clog2(REGS)-1:0]      rd_reg_o,
    output logic [$clog2(ELEMS)-1:0]     rd_elem_o,
    input  logic                         rd_accept_i,
    input  logic                         rd_valid_i,
    input  logic [ELEM_BITS-1:0]         rd_data_i,
    // Dedicated VRF write port
    output logic                         wr_en_o,
    output logic [$clog2(ELEMS)-1:0]     wr_elem_o,
    output logic [ELEM_BITS-1:0]         wr_data_o,
    output logic [ELEM_BITS/8-1:0]       wr_be_o,
    input  logic                         wr_accept_i,
    // Shared coefficient ROM query (two halves per lane)
    output logic [1:0][3:0]              coeff_tbl_o,
    output logic [1:0][8:0]              coeff_seg_o,
    input  logic [1:0][63:0]             coeff_data_i,
    // Shared lane FP macro ports (used by path A; tied idle by path B)
    output logic                         fp_valid_o,
    output logic [1:0]                   fp_op_o,
    output logic [1:0]                   fp_fmt_o,
    output logic [63:0]                  fp_a_o,
    output logic [63:0]                  fp_b_o,
    output logic [63:0]                  fp_c_o,
    input  logic                         fp_ready_i,
    input  logic                         fp_valid_i,
    input  logic [63:0]                  fp_result_i,
    input  logic [4:0]                   fp_status_i,
    // Status
    output logic                         busy_o,
    output logic                         done_o,
    output logic [4:0]                   flags_o
);

  import sxrv_sfu_pkg::*;

  localparam int unsigned EW = $clog2(ELEMS);          // granule index width
  localparam int unsigned CW = $clog2(2*ELEMS + 1);    // element count width
  localparam int unsigned RW = $clog2(REGS);
  localparam int unsigned GCW = EW + 1;

  function automatic logic [3:0] gran_mode(
      input logic [EW-1:0] gg, input logic [CW-1:0] elems, input logic vta);
    logic low_c, high_c, need_src, need_old;
    int unsigned li, hi;
    begin
      li = 2 * int'(gg);
      hi = li + 1;
      low_c    = (li < int'(elems));
      high_c   = (hi < int'(elems));
      need_src = low_c || high_c;
      need_old = !vta && (!low_c || !high_c);
      gran_mode = {need_old, need_src, high_c, low_c};
    end
  endfunction

  function automatic logic [GCW-1:0] active_granules(
      input logic [CW-1:0] elems, input logic vta);
    begin
      if (vta) active_granules = GCW'((int'(elems) + 1) >> 1);
      else     active_granules = GCW'(ELEMS);
    end
  endfunction


      typedef enum logic [2:0] {
        S_IDLE = 3'd0,
        S_FETCH = 3'd1,
        S_FETCH_OLD = 3'd2,
        S_DATA_FIRST = 3'd3,
        S_DATA_OLD = 3'd4,
        S_WRITE = 3'd5,
        S_DONE = 3'd6
      } state_e;

      state_e              state_q;
      sfu_op_e             op_q;
      logic [sxrv_pkg::PR_BITS-1:0] src_pr_q, dst_pr_q, acc_pr_q;
      logic [CW-1:0]       elems_q;
      logic                vta_q;
      logic [EW-1:0]       g_q;
      logic [ELEM_BITS-1:0] src_q;
      logic [ELEM_BITS-1:0] res_q;
      logic [4:0]          flags_q;
      logic [EW:0]         active_q;

      // Granule mode signals for current and next granule
      logic [3:0]          cur_m, nxt_m;
      logic [EW:0]         last_g_w;
      logic [EW-1:0]       last_g;
      logic                has_next;
      logic [EW-1:0]       nxt_g;

      assign active_q = active_granules(elems_q, vta_q);
      assign last_g_w = active_q - 1'b1;
      assign last_g   = last_g_w[EW-1:0];
      assign cur_m    = gran_mode(g_q, elems_q, vta_q);
      assign has_next = (g_q < last_g);
      assign nxt_g    = g_q + 1'b1;
      assign nxt_m    = gran_mode(nxt_g, elems_q, vta_q);

      // PWL execution pair: source data arriving or the latched source for a
      // partial granule whose old-vd read is arriving now.
      logic [ELEM_BITS-1:0] exec_pair;
      assign exec_pair = (state_q == S_DATA_OLD) ? src_q : rd_data_i;

      logic                 special0, special1;
      logic [31:0]          special_val0, special_val1;
      logic [4:0]           range_flags0, range_flags1;
      sfu_tbl_e             tbl0, tbl1;
      logic [8:0]           seg0, seg1;
      logic [15:0]          residual0, residual1;
      logic [31:0]          t0_unused, t1_unused;
      logic signed [9:0]    exp_adj0, exp_adj1;
      logic                 sign0, sign1;
      logic                 active0_unused, active1_unused;
      logic [31:0]          pwl_res0, pwl_res1;
      logic [4:0]           pwl_flags0, pwl_flags1;

      sxrv_sfu_range u_range0 (
          .op_i(op_q), .x_i(exec_pair[31:0]),
          .special_o(special0), .special_val_o(special_val0), .flags_o(range_flags0),
          .tbl_o(tbl0), .seg_o(seg0), .residual_o(residual0), .t_fp32_o(t0_unused),
          .exp_adj_o(exp_adj0), .sign_o(sign0), .active_o(active0_unused));
      sxrv_sfu_range u_range1 (
          .op_i(op_q), .x_i(exec_pair[63:32]),
          .special_o(special1), .special_val_o(special_val1), .flags_o(range_flags1),
          .tbl_o(tbl1), .seg_o(seg1), .residual_o(residual1), .t_fp32_o(t1_unused),
          .exp_adj_o(exp_adj1), .sign_o(sign1), .active_o(active1_unused));

      assign coeff_tbl_o[0] = 4'(tbl0);
      assign coeff_tbl_o[1] = 4'(tbl1);
      assign coeff_seg_o[0] = seg0;
      assign coeff_seg_o[1] = seg1;

      sxrv_sfu_pwl u_pwl0 (
          .op_i(op_q), .special_i(special0), .special_val_i(special_val0),
          .range_flags_i(range_flags0), .coeff_i(coeff_data_i[0]), .residual_i(residual0),
          .exp_adj_i(exp_adj0), .sign_i(sign0), .result_o(pwl_res0), .flags_o(pwl_flags0));
      sxrv_sfu_pwl u_pwl1 (
          .op_i(op_q), .special_i(special1), .special_val_i(special_val1),
          .range_flags_i(range_flags1), .coeff_i(coeff_data_i[1]), .residual_i(residual1),
          .exp_adj_i(exp_adj1), .sign_i(sign1), .result_o(pwl_res1), .flags_o(pwl_flags1));

      logic cur_partial;
      assign cur_partial = cur_m[2] && cur_m[3]; // need_src && need_old

      // Combinational output formation for the granule being completed.
      logic [31:0] low_out, high_out;
      logic [4:0]  gran_flags;
      always_comb begin
        low_out  = 32'd0;
        high_out = 32'd0;
        if ((state_q == S_DATA_FIRST) && !cur_partial) begin
          if (cur_m[2]) begin // source path
            low_out  = cur_m[0] ? pwl_res0 : 32'd0;
            high_out = cur_m[1] ? pwl_res1 : 32'd0;
          end else begin      // old-vd copy path
            low_out  = rd_data_i[31:0];
            high_out = rd_data_i[63:32];
          end
        end else if (state_q == S_DATA_OLD) begin
          low_out  = cur_m[0] ? pwl_res0 : rd_data_i[31:0];
          high_out = cur_m[1] ? pwl_res1 : rd_data_i[63:32];
        end
        gran_flags = (cur_m[0] ? pwl_flags0 : 5'd0) |
                     (cur_m[1] ? pwl_flags1 : 5'd0);
      end

      // Write request: data granule or held result.
      always_comb begin
        wr_en_o   = 1'b0;
        wr_elem_o = g_q;
        wr_be_o   = {ELEM_BITS/8{1'b1}};
        wr_data_o = {high_out, low_out};
        if (!flush_i) begin
          if (((state_q == S_DATA_FIRST) && !cur_partial) || (state_q == S_DATA_OLD)) begin
            wr_en_o   = 1'b1;
            wr_elem_o = g_q;
            wr_data_o = {high_out, low_out};
          end else if (state_q == S_WRITE) begin
            wr_en_o   = 1'b1;
            wr_elem_o = g_q;
            wr_data_o = res_q;
          end
        end
      end

      // Read request generation, including the one-granule look-ahead.
      logic next_rd_fire;
      always_comb begin
        rd_en_o   = 1'b0;
        rd_reg_o  = RW'(src_pr_q);
        rd_elem_o = g_q;
        if (!flush_i) begin
          if (state_q == S_FETCH) begin
            rd_en_o   = 1'b1;
            rd_reg_o  = cur_m[2] ? RW'(src_pr_q) : RW'(acc_pr_q);
            rd_elem_o = g_q;
          end else if (state_q == S_FETCH_OLD) begin
            rd_en_o   = 1'b1;
            rd_reg_o  = RW'(acc_pr_q);
            rd_elem_o = g_q;
          end else if ((state_q == S_DATA_FIRST) && cur_partial) begin
            rd_en_o   = 1'b1;
            rd_reg_o  = RW'(acc_pr_q);
            rd_elem_o = g_q;
          end else if (((state_q == S_DATA_FIRST) && !cur_partial && wr_accept_i) ||
                       ((state_q == S_DATA_OLD) && wr_accept_i) ||
                       ((state_q == S_WRITE) && wr_accept_i)) begin
            if (has_next) begin
              rd_en_o   = 1'b1;
              rd_reg_o  = nxt_m[2] ? RW'(src_pr_q) : RW'(acc_pr_q);
              rd_elem_o = nxt_g;
            end
          end
        end
      end

      assign next_rd_fire = rd_en_o && rd_accept_i;

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          state_q <= S_IDLE;
          op_q    <= SFU_EXP;
          src_pr_q <= '0;
          dst_pr_q <= '0;
          acc_pr_q <= '0;
          elems_q <= '0;
          vta_q   <= 1'b0;
          g_q     <= '0;
          src_q   <= '0;
          res_q   <= '0;
          flags_q <= '0;
        end else if (flush_i) begin
          state_q <= S_IDLE;
          flags_q <= '0;
        end else begin
          case (state_q)
            S_IDLE: begin
              if (start_i) begin
                op_q     <= op_i;
                src_pr_q <= pr_src2_i;
                dst_pr_q <= pr_dst_i;
                acc_pr_q <= pr_acc_i;
                elems_q  <= elems_i;
                vta_q    <= vta_i;
                g_q      <= '0;
                flags_q  <= '0;
                if ((vta_i && (elems_i == '0)))
                  state_q <= S_DONE;
                else
                  state_q <= S_FETCH;
              end
            end
            S_FETCH: begin
              if (rd_accept_i) state_q <= S_DATA_FIRST;
            end
            S_FETCH_OLD: begin
              if (rd_accept_i) state_q <= S_DATA_OLD;
            end
            S_DATA_FIRST: begin
              if (cur_partial) begin
                src_q <= rd_data_i;
                if (rd_accept_i) state_q <= S_DATA_OLD;
                else             state_q <= S_FETCH_OLD;
              end else begin
                flags_q <= flags_q | gran_flags;
                if (!wr_accept_i) begin
                  res_q   <= {high_out, low_out};
                  state_q <= S_WRITE;
                end else if (!has_next) begin
                  state_q <= S_DONE;
                end else begin
                  g_q <= nxt_g;
                  state_q <= next_rd_fire ? S_DATA_FIRST : S_FETCH;
                end
              end
            end
            S_DATA_OLD: begin
              flags_q <= flags_q | gran_flags;
              if (!wr_accept_i) begin
                res_q   <= {high_out, low_out};
                state_q <= S_WRITE;
              end else if (!has_next) begin
                state_q <= S_DONE;
              end else begin
                g_q <= nxt_g;
                state_q <= next_rd_fire ? S_DATA_FIRST : S_FETCH;
              end
            end
            S_WRITE: begin
              if (wr_accept_i) begin
                if (!has_next) begin
                  state_q <= S_DONE;
                end else begin
                  g_q <= nxt_g;
                  state_q <= next_rd_fire ? S_DATA_FIRST : S_FETCH;
                end
              end
            end
            S_DONE: begin
              state_q <= S_IDLE;
            end
            default: state_q <= S_IDLE;
          endcase
        end
      end

      assign busy_o  = (state_q != S_IDLE);
      assign done_o  = (state_q == S_DONE) && !flush_i;
      assign flags_o = flags_q;

      // Path A control ports are unused in PWL mode.
      assign fp_valid_o = 1'b0;
      assign fp_op_o    = 2'b00;
      assign fp_fmt_o   = 2'd2;
      assign fp_a_o     = 64'd0;
      assign fp_b_o     = 64'd0;
      assign fp_c_o     = 64'd0;

endmodule

module sxrv_sfu_lane_micro #(
    parameter int unsigned REGS       = sxrv_pkg::VRF_REGS,
    parameter int unsigned ELEMS      = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned ELEM_BITS  = sxrv_pkg::ELEN_BITS
) (
    input  logic                         clk_i,
    input  logic                         rst_ni,
    input  logic                         flush_i,
    // Session start (one cycle) and descriptors
    input  logic                         start_i,
    input  sxrv_sfu_pkg::sfu_op_e        op_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_src2_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_dst_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_acc_i,
    input  logic [$clog2(2*ELEMS+1)-1:0] elems_i,
    input  logic                         vta_i,
    // Dedicated VRF read port (granule-addressed; data returns next cycle)
    output logic                         rd_en_o,
    output logic [$clog2(REGS)-1:0]      rd_reg_o,
    output logic [$clog2(ELEMS)-1:0]     rd_elem_o,
    input  logic                         rd_accept_i,
    input  logic                         rd_valid_i,
    input  logic [ELEM_BITS-1:0]         rd_data_i,
    // Dedicated VRF write port
    output logic                         wr_en_o,
    output logic [$clog2(ELEMS)-1:0]     wr_elem_o,
    output logic [ELEM_BITS-1:0]         wr_data_o,
    output logic [ELEM_BITS/8-1:0]       wr_be_o,
    input  logic                         wr_accept_i,
    // Shared coefficient ROM query (two halves per lane)
    output logic [1:0][3:0]              coeff_tbl_o,
    output logic [1:0][8:0]              coeff_seg_o,
    input  logic [1:0][63:0]             coeff_data_i,
    // Shared lane FP macro ports (used by path A; tied idle by path B)
    output logic                         fp_valid_o,
    output logic [1:0]                   fp_op_o,
    output logic [1:0]                   fp_fmt_o,
    output logic [63:0]                  fp_a_o,
    output logic [63:0]                  fp_b_o,
    output logic [63:0]                  fp_c_o,
    input  logic                         fp_ready_i,
    input  logic                         fp_valid_i,
    input  logic [63:0]                  fp_result_i,
    input  logic [4:0]                   fp_status_i,
    // Status
    output logic                         busy_o,
    output logic                         done_o,
    output logic [4:0]                   flags_o
);

  import sxrv_sfu_pkg::*;

  localparam int unsigned EW = $clog2(ELEMS);          // granule index width
  localparam int unsigned CW = $clog2(2*ELEMS + 1);    // element count width
  localparam int unsigned RW = $clog2(REGS);
  localparam int unsigned GCW = EW + 1;

  function automatic logic [3:0] gran_mode(
      input logic [EW-1:0] gg, input logic [CW-1:0] elems, input logic vta);
    logic low_c, high_c, need_src, need_old;
    int unsigned li, hi;
    begin
      li = 2 * int'(gg);
      hi = li + 1;
      low_c    = (li < int'(elems));
      high_c   = (hi < int'(elems));
      need_src = low_c || high_c;
      need_old = !vta && (!low_c || !high_c);
      gran_mode = {need_old, need_src, high_c, low_c};
    end
  endfunction

  function automatic logic [GCW-1:0] active_granules(
      input logic [CW-1:0] elems, input logic vta);
    begin
      if (vta) active_granules = GCW'((int'(elems) + 1) >> 1);
      else     active_granules = GCW'(ELEMS);
    end
  endfunction


      typedef enum logic [3:0] {
        M_IDLE = 4'd0,
        M_FETCH = 4'd1,
        M_WAIT_FIRST = 4'd2,
        M_FETCH_OLD = 4'd3,
        M_WAIT_OLD = 4'd4,
        M_EXEC = 4'd5,
        M_FMA_WAIT = 4'd6,
        M_ADD_LAUNCH = 4'd7,
        M_ADD_WAIT = 4'd8,
        M_RECON = 4'd9,
        M_WRITE = 4'd10,
        M_DONE = 4'd11
      } mstate_e;

      mstate_e             state_q;
      sfu_op_e             op_q;
      logic [sxrv_pkg::PR_BITS-1:0] src_pr_q, dst_pr_q, acc_pr_q;
      logic [CW-1:0]       elems_q;
      logic                vta_q;
      logic [EW-1:0]       g_q;
      logic                phase_q;
      logic [ELEM_BITS-1:0] src_q, old_q;
      logic [31:0]         low_res_q, high_res_q;
      logic [31:0]         fp_res_q;
      logic [4:0]          fp_stat_q;
      logic [4:0]          flags_q;
      logic [EW:0]         active_q;
      logic [GCW-1:0]      last_g_w;
      logic [EW-1:0]       last_g;
      logic                has_next;
      logic [EW-1:0]       nxt_g;
      logic [3:0]          cur_m;

      assign active_q = active_granules(elems_q, vta_q);
      assign last_g_w = active_q - 1'b1;
      assign last_g   = last_g_w[EW-1:0];
      assign cur_m    = gran_mode(g_q, elems_q, vta_q);
      assign has_next = (g_q < last_g);
      assign nxt_g    = g_q + 1'b1;

      logic cur_comp;
      logic [31:0] range_x;
      assign cur_comp = phase_q ? cur_m[1] : cur_m[0];
      assign range_x  = phase_q ? src_q[63:32] : src_q[31:0];

      logic        special;
      logic [31:0] special_val;
      logic [4:0]  range_flags;
      sfu_tbl_e    tbl;
      logic [8:0]  seg;
      logic [15:0] residual;
      logic [31:0] t_fp32;
      logic signed [9:0] exp_adj;
      logic        sign_v;
      logic        active_r;

      sxrv_sfu_range u_range (
          .op_i(op_q), .x_i(range_x),
          .special_o(special), .special_val_o(special_val), .flags_o(range_flags),
          .tbl_o(tbl), .seg_o(seg), .residual_o(residual), .t_fp32_o(t_fp32),
          .exp_adj_o(exp_adj), .sign_o(sign_v), .active_o(active_r));

      // Only channel 0 is used by the micro-sequenced option.
      assign coeff_tbl_o[0] = 4'(tbl);
      assign coeff_tbl_o[1] = 4'd0;
      assign coeff_seg_o[0] = seg;
      assign coeff_seg_o[1] = 9'd0;

      // Micro-sequenced FMA/ADD requests through the lane's FP macro.
      logic fp_launch_fma, fp_launch_add;
      logic fp_fire;
      always_comb begin
        fp_launch_fma = (state_q == M_EXEC) && cur_comp && !special && !flush_i;
        fp_launch_add = (state_q == M_ADD_LAUNCH) && !flush_i;
        fp_valid_o = (fp_launch_fma || fp_launch_add) && !flush_i;
        fp_fmt_o   = 2'd2;
        fp_op_o    = fp_launch_add ? 2'b00 : 2'b11;
        fp_a_o     = 64'd0;
        fp_b_o     = 64'd0;
        fp_c_o     = 64'd0;
        if (fp_launch_fma) begin
          fp_a_o = {32'h0, t_fp32};
          fp_b_o = {32'h0, coeff_data_i[0][31:0]};
          fp_c_o = {32'h0, coeff_data_i[0][63:32]};
        end else if (fp_launch_add) begin
          fp_a_o = {32'h0, fp_res_q};
          fp_b_o = {32'h0, sfu_int_to_f32(exp_adj)};
        end
      end
      assign fp_fire = fp_valid_o && fp_ready_i;

      // Read request management (no look-ahead in the path A micro-engine).
      always_comb begin
        rd_en_o   = 1'b0;
        rd_reg_o  = RW'(src_pr_q);
        rd_elem_o = g_q;
        if (!flush_i) begin
          if (state_q == M_FETCH) begin
            rd_en_o   = 1'b1;
            rd_reg_o  = cur_m[2] ? RW'(src_pr_q) : RW'(acc_pr_q);
            rd_elem_o = g_q;
          end else if (state_q == M_FETCH_OLD) begin
            rd_en_o   = 1'b1;
            rd_reg_o  = RW'(acc_pr_q);
            rd_elem_o = g_q;
          end
        end
      end

      // Write request.
      always_comb begin
        wr_en_o   = 1'b0;
        wr_elem_o = g_q;
        wr_be_o   = {ELEM_BITS/8{1'b1}};
        wr_data_o = {high_res_q, low_res_q};
        if (!flush_i && (state_q == M_WRITE)) wr_en_o = 1'b1;
      end

      // Reconstruction combinational result for M_RECON.
      logic [31:0] recon_res;
      logic [4:0]  recon_fl;
      always_comb begin
        logic [36:0] rr;
        logic [31:0] pin;
        recon_res = fp_res_q;
        recon_fl  = 5'd0;
        rr = '0;
        pin = fp_res_q;
        case (op_q)
          SFU_EXP2, SFU_EXP: begin
            rr = sfu_f32_scale_exp(fp_res_q, exp_adj);
            recon_res = rr[31:0];
            recon_fl  = rr[36:32];
          end
          SFU_LOG2: begin
            recon_res = fp_res_q; // the ADD micro-op already added e
          end
          SFU_RCP: begin
            pin = sign_v ? {1'b1, fp_res_q[30:0]} : fp_res_q;
            rr = sfu_f32_scale_exp(pin, exp_adj);
            recon_res = rr[31:0];
            recon_fl  = rr[36:32];
          end
          SFU_RSQRT: begin
            rr = sfu_f32_scale_exp(fp_res_q, exp_adj);
            recon_res = rr[31:0];
            recon_fl  = rr[36:32];
          end
          SFU_SIN, SFU_COS: begin
            recon_res = fp_res_q ^ {sign_v, 31'b0};
          end
          SFU_COSH: begin
            if (exp_adj != 10'sd0) begin
              rr = sfu_f32_scale_exp(fp_res_q, exp_adj);
              recon_res = rr[31:0];
              recon_fl  = rr[36:32];
            end else begin
              recon_res = fp_res_q;
            end
          end
          default: begin // activations: FMA output is the result
            recon_res = fp_res_q;
          end
        endcase
      end

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          state_q <= M_IDLE;
          op_q    <= SFU_EXP;
          src_pr_q <= '0;
          dst_pr_q <= '0;
          acc_pr_q <= '0;
          elems_q <= '0;
          vta_q   <= 1'b0;
          g_q     <= '0;
          phase_q <= 1'b0;
          src_q   <= '0;
          old_q   <= '0;
          low_res_q <= '0;
          high_res_q <= '0;
          fp_res_q <= '0;
          fp_stat_q <= '0;
          flags_q <= '0;
        end else if (flush_i) begin
          state_q <= M_IDLE;
          flags_q <= '0;
        end else begin
          case (state_q)
            M_IDLE: begin
              if (start_i) begin
                op_q     <= op_i;
                src_pr_q <= pr_src2_i;
                dst_pr_q <= pr_dst_i;
                acc_pr_q <= pr_acc_i;
                elems_q  <= elems_i;
                vta_q    <= vta_i;
                g_q      <= '0;
                phase_q  <= 1'b0;
                flags_q  <= '0;
                fp_stat_q <= '0;
                low_res_q <= '0;
                high_res_q <= '0;
                if (vta_i && (elems_i == '0))
                  state_q <= M_DONE;
                else
                  state_q <= M_FETCH;
              end
            end
            M_FETCH: begin
              if (rd_accept_i) state_q <= M_WAIT_FIRST;
            end
            M_WAIT_FIRST: begin
              if (rd_valid_i) begin
                if (cur_m[2]) begin
                  src_q <= rd_data_i;
                  if (cur_m[3]) state_q <= M_FETCH_OLD;
                  else          state_q <= M_EXEC;
                end else begin
                  old_q <= rd_data_i;
                  state_q <= M_EXEC;
                end
              end
            end
            M_FETCH_OLD: begin
              if (rd_accept_i) state_q <= M_WAIT_OLD;
            end
            M_WAIT_OLD: begin
              if (rd_valid_i) begin
                old_q   <= rd_data_i;
                state_q <= M_EXEC;
              end
            end
            M_EXEC: begin
              if (!cur_comp) begin
                if (phase_q) begin
                  high_res_q <= vta_q ? 32'h0 : old_q[63:32];
                  state_q <= M_WRITE;
                end else begin
                  low_res_q <= vta_q ? 32'h0 : old_q[31:0];
                  phase_q <= 1'b1;
                end
              end else if (special) begin
                flags_q <= flags_q | range_flags;
                if (phase_q) begin
                  high_res_q <= special_val;
                  state_q <= M_WRITE;
                end else begin
                  low_res_q <= special_val;
                  phase_q <= 1'b1;
                end
              end else if (fp_fire) begin
                state_q <= M_FMA_WAIT;
              end
            end
            M_FMA_WAIT: begin
              if (fp_valid_i) begin
                fp_res_q  <= fp_result_i[31:0];
                fp_stat_q <= fp_stat_q | fp_status_i;
                state_q   <= (op_q == SFU_LOG2) ? M_ADD_LAUNCH : M_RECON;
              end
            end
            M_ADD_LAUNCH: begin
              if (fp_fire) state_q <= M_ADD_WAIT;
            end
            M_ADD_WAIT: begin
              if (fp_valid_i) begin
                fp_res_q  <= fp_result_i[31:0];
                fp_stat_q <= fp_stat_q | fp_status_i;
                state_q   <= M_RECON;
              end
            end
            M_RECON: begin
              flags_q <= flags_q | range_flags | recon_fl | fp_stat_q;
              if (phase_q) begin
                high_res_q <= recon_res;
                state_q <= M_WRITE;
              end else begin
                low_res_q <= recon_res;
                phase_q <= 1'b1;
                state_q <= M_EXEC;
              end
            end
            M_WRITE: begin
              if (wr_accept_i) begin
                if (!has_next) begin
                  state_q <= M_DONE;
                end else begin
                  g_q <= nxt_g;
                  phase_q <= 1'b0;
                  state_q <= M_FETCH;
                end
              end
            end
            M_DONE: begin
              state_q <= M_IDLE;
            end
            default: state_q <= M_IDLE;
          endcase
        end
      end

      assign busy_o  = (state_q != M_IDLE);
      assign done_o  = (state_q == M_DONE) && !flush_i;
      assign flags_o = flags_q;
endmodule


`endif // SXRV_SFU_LANE_SV
