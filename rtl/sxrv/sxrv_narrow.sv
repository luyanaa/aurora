// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Cross-lane narrowing engine for the VFU (vnsrl/vnsra/vnclipu/vnclip).
//
// The EMUL=2 source group occupies two architectural vector registers: the low physical
// register src2 and the high physical register src2_hi.  Its flat bitstream is the two
// register bitstreams concatenated, and destination granule k uses the two consecutive
// 64-bit source granules 2k and 2k+1 of that flat stream.  Because ELEMS is even, those
// two granules always lie in one source lane, so one lane-local pair produces exactly one
// 64-bit destination granule at any supported SEW (8/16/32).  The engine walks the
// destination granules in order and reuses the lane SFU read port and wr2 write port,
// which also keeps the per-lane readiness frontier and the write ordering intact.
//
// Every destination granule is handled by the same element policy the lanes use
// (prestart, active/inactive, tail, vma/vta), so masked narrow operations and nonzero
// vstart behave exactly like the single-width integer path.

`ifndef SXRV_NARROW_SV
`define SXRV_NARROW_SV

module sxrv_narrow #(
    parameter int unsigned N_LANES = sxrv_pkg::SIM_LANES,
    parameter int unsigned REGS    = sxrv_pkg::VRF_REGS,
    parameter int unsigned ELEMS   = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned EBITS   = sxrv_pkg::ELEN_BITS,
    parameter int unsigned MAX_EPG = sxrv_pkg::MAX_EPG
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    input  logic                    flush_i,
    input  logic                    start_i,
    input  logic [31:0]             instr_i,
    input  logic [63:0]             vl_i,
    input  logic [15:0]             vstart_i,
    input  logic [63:0]             vtype_i,
    input  logic [1:0]              vxrm_i,
    input  logic [63:0]             scalar_i,
    input  logic [$clog2(REGS)-1:0] src1_i,
    input  logic [$clog2(REGS)-1:0] src2_i,
    input  logic [$clog2(REGS)-1:0] src2_hi_i,
    input  logic [$clog2(REGS)-1:0] acc_i,
    input  logic [N_LANES-1:0][MAX_EPG*ELEMS-1:0] mask_el_i,
    output logic [N_LANES-1:0]                    rd_en_o,
    output logic [N_LANES-1:0][$clog2(REGS)-1:0]  rd_reg_o,
    output logic [N_LANES-1:0][$clog2(ELEMS)-1:0] rd_elem_o,
    input  logic [N_LANES-1:0]                    rd_accept_i,
    input  logic [N_LANES-1:0]                    rd_valid_i,
    input  logic [N_LANES-1:0][EBITS-1:0]         rd_data_i,
    output logic [N_LANES-1:0]                    wr_en_o,
    output logic [N_LANES-1:0][$clog2(ELEMS)-1:0] wr_elem_o,
    output logic [N_LANES-1:0][EBITS-1:0]         wr_data_o,
    output logic [N_LANES-1:0][EBITS/8-1:0]       wr_be_o,
    input  logic [N_LANES-1:0]                    wr_accept_i,
    output logic                                  busy_o,
    output logic                                  done_o,
    output logic                                  vxsat_o
);

  localparam int unsigned NG   = N_LANES * ELEMS;
  localparam int unsigned KW   = $clog2(NG + 1);
  localparam int unsigned LW   = (N_LANES > 1) ? $clog2(N_LANES) : 1;
  localparam int unsigned EW   = (ELEMS > 1) ? $clog2(ELEMS) : 1;
  localparam int unsigned CW   = $clog2(MAX_EPG * ELEMS + 1);
  localparam int unsigned RW   = (REGS > 1) ? $clog2(REGS) : 1;
  localparam int unsigned HALF = NG / 2;

  localparam logic [1:0] NOP_NSRL   = 2'd0;
  localparam logic [1:0] NOP_NSRA   = 2'd1;
  localparam logic [1:0] NOP_NCLIPU = 2'd2;
  localparam logic [1:0] NOP_NCLIP  = 2'd3;
  localparam logic [1:0] SM_WV      = 2'd0;
  localparam logic [1:0] SM_WX      = 2'd1;
  localparam logic [1:0] SM_WI      = 2'd2;

  typedef enum logic [3:0] {
    N_IDLE       = 4'd0,
    N_NEXT       = 4'd1,
    N_SRC0_REQ   = 4'd2,
    N_SRC0_WAIT  = 4'd3,
    N_SRC1_REQ   = 4'd4,
    N_SRC1_WAIT  = 4'd5,
    N_SHIFT_REQ  = 4'd6,
    N_SHIFT_WAIT = 4'd7,
    N_OLD_REQ    = 4'd8,
    N_OLD_WAIT   = 4'd9,
    N_WRITE      = 4'd10,
    N_DONE       = 4'd11
  } state_e;

  state_e state_q;

  logic [31:0] instr_q;
  logic [63:0] vl_q;
  logic [63:0] vstart_q;
  logic [63:0] vtype_q;
  logic [1:0]  vxrm_q;
  logic [63:0] scalar_q;
  logic [RW-1:0] src1_q, src2_q, src2_hi_q, acc_q;
  logic [1:0]  op_q, smode_q;
  logic [1:0]  epg_shift_q;
  logic [3:0]  epg_q;
  logic        vta_q, vma_q, masked_q;
  logic [KW-1:0] k_q;
  logic [63:0] src_lo_q, src_hi_q, shift_q, old_g_q;
  logic        vxsat_q;

  initial begin
    if ((N_LANES < 2) || (N_LANES % 2 != 0))
      $fatal(1, "sxrv_narrow: N_LANES must be even and >= 2");
    if ((ELEMS % 2 != 0) || (ELEMS < 4))
      $fatal(1, "sxrv_narrow: ELEMS must be even and >= 4");
    if (MAX_EPG * ELEMS < 8)
      $fatal(1, "sxrv_narrow: mask element view too narrow");
  end

  logic [1:0] op_c, smode_c;
  logic [1:0] shift_c;
  always_comb begin
    case (instr_i[31:26])
      sxrv_pkg::F6_VNSRL:   op_c = NOP_NSRL;
      sxrv_pkg::F6_VNSRA:   op_c = NOP_NSRA;
      sxrv_pkg::F6_VNCLIPU: op_c = NOP_NCLIPU;
      sxrv_pkg::F6_VNCLIP:  op_c = NOP_NCLIP;
      default:              op_c = NOP_NSRL;
    endcase
    if (instr_i[14:12] == sxrv_pkg::F3_OPIVX) smode_c = SM_WX;
    else if (instr_i[14:12] == sxrv_pkg::F3_OPIVI) smode_c = SM_WI;
    else smode_c = SM_WV;
    case (vtype_i[5:3])
      3'b000: shift_c = 2'd3;
      3'b001: shift_c = 2'd2;
      default: shift_c = 2'd1;
    endcase
  end

  logic [KW-1:0] k_eff;
  logic [LW-1:0] dl_c;
  logic [EW-1:0] dg_c;
  logic [KW-1:0] k_rel_c;
  logic          src_hi_c;
  logic [KW-1:0] q_base_c;
  logic [LW-1:0] sl_c;
  logic [EW-1:0] sg0_c, sg1_c;

  always_comb begin
    k_eff    = (k_q < KW'(NG)) ? k_q : '0;
    dl_c     = LW'(int'(k_eff) / ELEMS);
    dg_c     = EW'(int'(k_eff) % ELEMS);
    src_hi_c = (int'(k_eff) >= HALF);
    k_rel_c  = src_hi_c ? KW'(int'(k_eff) - HALF) : k_eff;
    q_base_c = KW'(2 * int'(k_rel_c));
    sl_c     = LW'(int'(q_base_c) / ELEMS);
    sg0_c    = EW'(int'(q_base_c) % ELEMS);
    sg1_c    = EW'(int'(q_base_c) % ELEMS + 1);
  end

  logic [RW-1:0] src_reg_c;
  assign src_reg_c = src_hi_c ? src2_hi_q : src2_q;

  logic [31:0] cap_elems_c;
  logic [CW-1:0] compute_lane_c, vstart_lane_c;
  logic [MAX_EPG-1:0] mask_gran_c;
  logic [MAX_EPG-1:0] pol_prestart, pol_active, pol_tail, pol_masked;
  logic [MAX_EPG-1:0] pol_computed, pol_preserve, pol_agnostic, pol_write;
  logic [7:0] pol_byte_en, pol_comp_bytes, pol_agn_bytes;
  logic need_computed_c, need_preserve_c, write_any_c;

  always_comb begin
    int unsigned base, idx;
    logic [63:0] left_vl, left_vs;
    left_vl = 64'd0;
    left_vs = 64'd0;
    idx = 0;
    cap_elems_c = 32'(ELEMS) << int'(epg_shift_q);
    base = int'(dl_c) * int'(cap_elems_c);
    if (vl_q > 64'(base)) begin
      left_vl = vl_q - 64'(base);
      compute_lane_c = (left_vl > 64'(cap_elems_c)) ? CW'(cap_elems_c) : CW'(left_vl);
    end else begin
      compute_lane_c = '0;
    end
    if (vstart_q > 64'(base)) begin
      left_vs = vstart_q - 64'(base);
      vstart_lane_c = (left_vs > 64'(cap_elems_c)) ? CW'(cap_elems_c) : CW'(left_vs);
    end else begin
      vstart_lane_c = '0;
    end
    mask_gran_c = '0;
    for (int unsigned s = 0; s < MAX_EPG; s++) begin
      idx = int'(dg_c) * int'(epg_q) + s;
      if ((s < int'(epg_q)) && masked_q && (idx < MAX_EPG * ELEMS))
        mask_gran_c[s] = mask_el_i[dl_c][idx];
    end
  end

  sxrv_elem_policy #(
      .MAX_EPG (MAX_EPG),
      .GRAN_W  (EW),
      .COUNT_W (CW)
  ) u_policy (
      .epg_shift_i       (epg_shift_q),
      .gran_i            (dg_c),
      .compute_i         (compute_lane_c),
      .vstart_i          (vstart_lane_c),
      .vta_i             (vta_q),
      .vma_i             (vma_q),
      .mask_en_i         (masked_q),
      .mask_i            (mask_gran_c),
      .prestart_o        (pol_prestart),
      .active_o          (pol_active),
      .tail_o            (pol_tail),
      .masked_o          (pol_masked),
      .computed_o        (pol_computed),
      .preserve_o        (pol_preserve),
      .agnostic_o        (pol_agnostic),
      .write_o           (pol_write),
      .byte_en_o         (pol_byte_en),
      .computed_byte_en_o(pol_comp_bytes),
      .agnostic_byte_en_o(pol_agn_bytes)
  );

  assign need_computed_c = |pol_computed;
  assign need_preserve_c = |pol_preserve;
  assign write_any_c     = |pol_write;

  logic [63:0] shift_g_c;
  logic [63:0] narrow_res_c;
  logic [MAX_EPG-1:0] narrow_sat_c;
  logic [63:0] out_gran_c;

  always_comb begin
    logic [63:0] raw;
    if (smode_q == SM_WV) begin
      shift_g_c = shift_q;
    end else begin
      raw = (smode_q == SM_WI) ? {59'd0, instr_q[19:15]} : scalar_q;
      case (epg_shift_q)
        2'd1:    shift_g_c = {2{raw[31:0]}};
        2'd2:    shift_g_c = {4{raw[15:0]}};
        default: shift_g_c = {8{raw[7:0]}};
      endcase
    end
  end

  sxrv_int_narrow #(
      .MAX_EPG (MAX_EPG)
  ) u_narrow (
      .src_i       ({src_hi_q, src_lo_q}),
      .shift_i     (shift_g_c),
      .elem_bits_i (3'd3 - {1'b0, epg_shift_q}),
      .op_i        (op_q),
      .vxrm_i      (vxrm_q),
      .result_o    (narrow_res_c),
      .sat_o       (narrow_sat_c)
  );

  always_comb begin
    out_gran_c = 64'd0;
    for (int unsigned j = 0; j < 8; j++) begin
      int unsigned slot;
      slot = j >> (3 - int'(epg_shift_q));
      if (slot < int'(epg_q)) begin
        if (pol_computed[slot])
          out_gran_c[j*8 +: 8] = narrow_res_c[j*8 +: 8];
        else if (pol_preserve[slot])
          out_gran_c[j*8 +: 8] = old_g_q[j*8 +: 8];
        else if (pol_agnostic[slot])
          out_gran_c[j*8 +: 8] = 8'hFF;
      end
    end
  end

  always_comb begin
    rd_en_o   = '0;
    rd_reg_o  = '0;
    rd_elem_o = '0;
    wr_en_o   = '0;
    wr_elem_o = '0;
    wr_data_o = '0;
    wr_be_o   = '0;
    if (!flush_i) begin
      unique case (state_q)
        N_SRC0_REQ: begin
          rd_en_o[sl_c]   = 1'b1;
          rd_reg_o[sl_c]  = src_reg_c;
          rd_elem_o[sl_c] = sg0_c;
        end
        N_SRC1_REQ: begin
          rd_en_o[sl_c]   = 1'b1;
          rd_reg_o[sl_c]  = src_reg_c;
          rd_elem_o[sl_c] = sg1_c;
        end
        N_SHIFT_REQ: begin
          rd_en_o[dl_c]   = 1'b1;
          rd_reg_o[dl_c]  = src1_q;
          rd_elem_o[dl_c] = dg_c;
        end
        N_OLD_REQ: begin
          rd_en_o[dl_c]   = 1'b1;
          rd_reg_o[dl_c]  = acc_q;
          rd_elem_o[dl_c] = dg_c;
        end
        N_WRITE: begin
          wr_en_o[dl_c]   = 1'b1;
          wr_elem_o[dl_c] = dg_c;
          wr_data_o[dl_c] = out_gran_c;
          wr_be_o[dl_c]   = pol_byte_en;
        end
        default: ;
      endcase
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q     <= N_IDLE;
      instr_q     <= '0;
      vl_q        <= '0;
      vstart_q    <= '0;
      vtype_q     <= '0;
      vxrm_q      <= '0;
      scalar_q    <= '0;
      src1_q      <= '0;
      src2_q      <= '0;
      src2_hi_q   <= '0;
      acc_q       <= '0;
      op_q        <= NOP_NSRL;
      smode_q     <= SM_WV;
      epg_shift_q <= 2'd1;
      epg_q       <= 4'd2;
      vta_q       <= 1'b0;
      vma_q       <= 1'b0;
      masked_q    <= 1'b0;
      k_q         <= '0;
      src_lo_q    <= '0;
      src_hi_q    <= '0;
      shift_q     <= '0;
      old_g_q     <= '0;
      vxsat_q     <= 1'b0;
    end else if (flush_i) begin
      state_q <= N_IDLE;
      vxsat_q <= 1'b0;
      k_q     <= '0;
    end else begin
      unique case (state_q)
        N_IDLE: begin
          if (start_i) begin
            instr_q     <= instr_i;
            vl_q        <= vl_i;
            vstart_q    <= {48'd0, vstart_i};
            vtype_q     <= vtype_i;
            vxrm_q      <= vxrm_i;
            scalar_q    <= scalar_i;
            src1_q      <= src1_i;
            src2_q      <= src2_i;
            src2_hi_q   <= src2_hi_i;
            acc_q       <= acc_i;
            op_q        <= op_c;
            smode_q     <= smode_c;
            epg_shift_q <= shift_c;
            epg_q       <= 4'd1 << shift_c;
            vta_q       <= vtype_i[6];
            vma_q       <= vtype_i[7];
            masked_q    <= !instr_i[25];
            k_q         <= '0;
            src_lo_q    <= '0;
            src_hi_q    <= '0;
            shift_q     <= '0;
            old_g_q     <= '0;
            vxsat_q     <= 1'b0;
            state_q     <= N_NEXT;
          end
        end
        N_NEXT: begin
          if (k_q >= KW'(NG)) begin
            state_q <= N_DONE;
          end else if (!write_any_c) begin
            if (int'(k_q) + 1 >= NG) state_q <= N_DONE;
            else                     k_q <= k_q + 1'b1;
          end else if (need_computed_c) begin
            state_q <= N_SRC0_REQ;
          end else if (need_preserve_c) begin
            state_q <= N_OLD_REQ;
          end else begin
            state_q <= N_WRITE;
          end
        end
        N_SRC0_REQ: begin
          if (rd_accept_i[sl_c]) state_q <= N_SRC0_WAIT;
        end
        N_SRC0_WAIT: begin
          if (rd_valid_i[sl_c]) begin
            src_lo_q <= rd_data_i[sl_c];
            state_q  <= N_SRC1_REQ;
          end
        end
        N_SRC1_REQ: begin
          if (rd_accept_i[sl_c]) state_q <= N_SRC1_WAIT;
        end
        N_SRC1_WAIT: begin
          if (rd_valid_i[sl_c]) begin
            src_hi_q <= rd_data_i[sl_c];
            if (need_computed_c && (smode_q == SM_WV))
              state_q <= N_SHIFT_REQ;
            else if (need_preserve_c)
              state_q <= N_OLD_REQ;
            else
              state_q <= N_WRITE;
          end
        end
        N_SHIFT_REQ: begin
          if (rd_accept_i[dl_c]) state_q <= N_SHIFT_WAIT;
        end
        N_SHIFT_WAIT: begin
          if (rd_valid_i[dl_c]) begin
            shift_q <= rd_data_i[dl_c];
            if (need_preserve_c) state_q <= N_OLD_REQ;
            else                 state_q <= N_WRITE;
          end
        end
        N_OLD_REQ: begin
          if (rd_accept_i[dl_c]) state_q <= N_OLD_WAIT;
        end
        N_OLD_WAIT: begin
          if (rd_valid_i[dl_c]) begin
            old_g_q <= rd_data_i[dl_c];
            state_q <= N_WRITE;
          end
        end
        N_WRITE: begin
          if (wr_accept_i[dl_c]) begin
            vxsat_q <= vxsat_q | (|(narrow_sat_c & pol_computed));
            if (int'(k_q) + 1 >= NG) begin
              state_q <= N_DONE;
            end else begin
              k_q     <= k_q + 1'b1;
              state_q <= N_NEXT;
            end
          end
        end
        N_DONE: begin
          state_q <= N_IDLE;
        end
        default: state_q <= N_IDLE;
      endcase
    end
  end

  assign busy_o  = (state_q != N_IDLE);
  assign done_o  = (state_q == N_DONE);
  assign vxsat_o = vxsat_q;

  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_ok;
  assign unused_ok = &{1'b0, vtype_q, pol_prestart, pol_active, pol_tail, pol_masked,
                       pol_comp_bytes, pol_agn_bytes};
  /* verilator lint_on UNUSEDSIGNAL */

endmodule

`endif
