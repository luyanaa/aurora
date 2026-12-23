// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Special-function unit (FU_SFU): VIQ dispatch, legality/configuration checks,
// per-lane element partition, completion aggregation, flags and kill.
//
// One operation is in flight at a time (one lane engine per lane, all started
// together).  The unit accepts only OP_VSFU under SEW=32/LMUL=1 with vm=1 and
// a supported sub-operation; all other encodings complete with a precise
// illegal-instruction fault (cause 2, tval = instruction word) without touching
// the lanes.  A kill drops the in-flight operation and waits for the lanes to
// clear (the backend-wide flush also clears each lane's state).

`ifndef SXRV_SFU_SV
`define SXRV_SFU_SV

module sxrv_sfu #(
    parameter int unsigned N_LANES = sxrv_pkg::SIM_LANES,
    parameter int unsigned ELEMS   = sxrv_pkg::ELEMS_PER_LANE,
    parameter sxrv_sfu_pkg::sfu_impl_e SFU_MODE = sxrv_sfu_pkg::SFU_IMPL_PWL
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    input  logic                    flush_i,
    // Dispatch from the backend port router (FU_SFU)
    input  logic                    disp_valid_i,
    output logic                    disp_ready_o,
    input  sxrv_pkg::disp_req_t     disp_req_i,
    output logic                    done_valid_o,
    output sxrv_pkg::done_t         done_o,
    output logic                    busy_o,
    // Lane sideband routed through the lane array container
    output logic                    lane_start_o,
    output sxrv_sfu_pkg::sfu_op_e   lane_op_o,
    output logic [N_LANES-1:0][$clog2(2*ELEMS+1)-1:0] lane_elems_o,
    output logic                    lane_vta_o,
    output logic [sxrv_pkg::PR_BITS-1:0] lane_src_o,
    output logic [sxrv_pkg::PR_BITS-1:0] lane_dst_o,
    output logic [sxrv_pkg::PR_BITS-1:0] lane_acc_o,
    input  logic [N_LANES-1:0]      lane_busy_i,
    input  logic [N_LANES-1:0]      lane_done_i,
    input  logic [N_LANES-1:0][4:0] lane_flags_i,
    output logic [31:0]             perf_done_o
);

  import sxrv_sfu_pkg::*;

  localparam int unsigned CW = $clog2(2*ELEMS + 1);

  logic             busy_q;
  logic             noop_q;
  logic [sxrv_pkg::IDX_W-1:0] idx_q;
  logic [sxrv_pkg::XID_W-1:0] xid_q;
  logic [31:0]      instr_q;
  logic             fault_q;
  logic [N_LANES-1:0] lane_pending_q;
  logic [31:0]      perf_q;
  sfu_op_e          op_q;
  logic [63:0]      vl_q;
  logic             vta_q;
  logic [sxrv_pkg::PR_BITS-1:0] src_q, dst_q, acc_q;

  // First-pass resident-table directory (Path B only).  Slots 0..15 hold one of
  // the 12 built-in coefficient tables; tbl_load binds a slot to an embedded table
  // id from rs1[3:0] (slot = rs1[7:4]); tbl_sel activates a loaded slot from
  // rs1[3:0].  Arithmetic operations keep using their own built-in tables; external
  // memory descriptor transfer through DMA is the next integration step.
  logic [15:0][3:0] tbl_slot_q;
  logic [15:0]      tbl_loaded_q;
  logic [3:0]       tbl_sel_q;

  logic             accept;
  sfu_op_e          op_f;
  logic             legal_f;
  logic             sew_ok, lmul_ok, vm_ok, op_ok, mode_ok, tbl_desc_ok;
  logic             is_tbl_admin_f;
  logic [N_LANES-1:0] done_now_vec;
  logic             fault_now;
  logic             all_done_now;
  logic [4:0]       flags_all;

  // Ready only when no operation and no lane is in flight; this also keeps a
  // faulting encoding from racing the previous operation's lane drain.
  assign disp_ready_o = !flush_i && !busy_q && !(|lane_busy_i);
  assign accept       = disp_valid_i && disp_ready_o;

  assign op_f      = sfu_op_from_instr(disp_req_i.instr);
  assign sew_ok    = (disp_req_i.vtype[5:3] == 3'b010); // SEW=32
  assign lmul_ok   = (disp_req_i.vtype[2:0] == 3'b000); // LMUL=1
  assign vm_ok     = disp_req_i.instr[25];              // unmasked only
  assign is_tbl_admin_f = sfu_op_is_tbl_admin(op_f);
  assign op_ok     = sfu_op_supported(op_f) || is_tbl_admin_f;
  assign mode_ok   = !is_tbl_admin_f || (SFU_MODE == SFU_IMPL_PWL);
  always_comb begin
    tbl_desc_ok = 1'b1;
    if (op_f == SFU_TBL_LOAD) begin
      // built-in table ids 0..11 are loadable; descriptor slot in rs1[7:4].
      tbl_desc_ok = (disp_req_i.rs1[3:0] <= 4'd11);
    end else if (op_f == SFU_TBL_SEL) begin
      tbl_desc_ok = tbl_loaded_q[disp_req_i.rs1[3:0]];
    end
  end
  assign legal_f   = (disp_req_i.op == sxrv_pkg::OP_VSFU) && sew_ok && lmul_ok &&
                     vm_ok && op_ok && mode_ok && tbl_desc_ok && !disp_req_i.vtype[63];

  // Per-lane element counts: lane L owns elements [L*2*ELEMS, (L+1)*2*ELEMS)
  // at SEW 32, clamped by vl.  All lanes start even with zero work so the
  // destination's readiness lifetime begins and ends uniformly.
  always_comb begin
    int unsigned cap;
    int unsigned base;
    int unsigned left;
    logic [63:0] vl_cur;
    cap = 2 * ELEMS;
    vl_cur = accept ? disp_req_i.vl : vl_q;
    for (int unsigned l = 0; l < N_LANES; l++) begin
      base = l * cap;
      if (vl_cur > 64'(base)) begin
        left = int'(vl_cur[31:0]) - base;
      end else begin
        left = 0;
      end
      lane_elems_o[l] = (left > cap) ? CW'(cap) : CW'(left);
    end
  end

  // Lane controls are the accepted request on the start cycle and the latched
  // copy for the rest of the operation.  The lanes themselves latch these on
  // start, so this is mostly a matter of keeping the wires well-defined while
  // the backend offers the next operation on the dispatch port.
  assign lane_start_o = accept && legal_f && disp_req_i.writes_vreg;
  assign lane_op_o    = accept ? op_f : op_q;
  assign lane_vta_o   = accept ? disp_req_i.vtype[6] : vta_q;
  assign lane_src_o   = accept ? disp_req_i.pr_src2 : src_q;
  assign lane_dst_o   = accept ? disp_req_i.pr_dst : dst_q;
  assign lane_acc_o   = accept ? disp_req_i.pr_acc : acc_q;

  always_comb begin
    done_now_vec = lane_pending_q & ~lane_done_i;
    fault_now    = busy_q && fault_q;
    all_done_now = busy_q && !fault_q && (done_now_vec == '0);
    flags_all    = '0;
    for (int unsigned l = 0; l < N_LANES; l++)
      flags_all = flags_all | lane_flags_i[l];
  end

  assign busy_o = busy_q || (|lane_busy_i);

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      busy_q         <= 1'b0;
      noop_q         <= 1'b0;
      idx_q          <= '0;
      xid_q          <= '0;
      instr_q        <= '0;
      fault_q        <= 1'b0;
      lane_pending_q <= '0;
      done_valid_o   <= 1'b0;
      done_o         <= '0;
      perf_q         <= '0;
      op_q           <= SFU_NONE;
      vl_q           <= '0;
      vta_q          <= 1'b0;
      src_q          <= '0;
      dst_q          <= '0;
      acc_q          <= '0;
      tbl_slot_q     <= '0;
      tbl_loaded_q   <= '0;
      tbl_sel_q      <= '0;
    end else begin
      done_valid_o <= 1'b0;
      done_o       <= '0;
      if (flush_i) begin
        busy_q         <= 1'b0;
        noop_q         <= 1'b0;
        fault_q        <= 1'b0;
        lane_pending_q <= '0;
      end else begin
        if (accept) begin
          busy_q         <= 1'b1;
          idx_q          <= disp_req_i.idx;
          xid_q          <= disp_req_i.xid;
          instr_q        <= disp_req_i.instr;
          fault_q        <= !legal_f;
          noop_q         <= legal_f && !disp_req_i.writes_vreg;
          lane_pending_q <= (legal_f && disp_req_i.writes_vreg) ? {N_LANES{1'b1}} : '0;
          op_q           <= op_f;
          vl_q           <= disp_req_i.vl;
          vta_q          <= disp_req_i.vtype[6];
          src_q          <= disp_req_i.pr_src2;
          dst_q          <= disp_req_i.pr_dst;
          acc_q          <= disp_req_i.pr_acc;
          if (legal_f && (op_f == SFU_TBL_LOAD)) begin
            tbl_slot_q[disp_req_i.rs1[7:4]]   <= disp_req_i.rs1[3:0];
            tbl_loaded_q[disp_req_i.rs1[7:4]] <= 1'b1;
          end else if (legal_f && (op_f == SFU_TBL_SEL)) begin
            tbl_sel_q <= disp_req_i.rs1[3:0];
          end
        end else if (busy_q) begin
          if (fault_now) begin
            busy_q       <= 1'b0;
            noop_q       <= 1'b0;
            done_valid_o <= 1'b1;
            done_o.idx   <= idx_q;
            done_o.xid   <= xid_q;
            done_o.data  <= '0;
            done_o.fault <= 1'b1;
            done_o.cause <= 4'd2;
            done_o.tval  <= {32'h0, instr_q};
            done_o.flags <= 5'd0;
            perf_q       <= perf_q + 32'd1;
          end else if (all_done_now) begin
            busy_q       <= 1'b0;
            noop_q       <= 1'b0;
            done_valid_o <= 1'b1;
            done_o.idx   <= idx_q;
            done_o.xid   <= xid_q;
            done_o.data  <= '0;
            done_o.fault <= 1'b0;
            done_o.cause <= 4'd0;
            done_o.tval  <= '0;
            done_o.flags <= noop_q ? 5'd0 : flags_all;
            perf_q       <= perf_q + 32'd1;
          end else begin
            lane_pending_q <= done_now_vec;
          end
        end
      end
    end
  end

  assign perf_done_o = perf_q;

endmodule

`endif // SXRV_SFU_SV
