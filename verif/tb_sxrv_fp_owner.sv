// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Focused ordering bench for the shared FP macro's owner FIFO in sxrv_lane.
//
// The lane's FP datapath and Path A (the micro-sequenced SFU) share one sxrv_fp_macro.
// The lane arbitrates the macro per cycle and records the winner of each accepted launch
// in a 16-entry owner FIFO; a returned result is delivered to the owner at the FIFO head.
// That is correct only if the macro returns results in launch order.
//
// The tree carries the real cvfpu (deps/cva6/core/cvfpu) as well as the behavioural model
// in rtl/sxrv/sxrv_fp_macro.sv (a fixed-latency shift register, LATENCY = 3, ready_o = 1).
// `make sim-fp-owner` runs the behavioural model; `make sim-fp-owner-fpu` defines
// SXRV_USE_CVFPU and runs the cvfpu/FPnew wrapper. The owner FIFO and the scoreboard are
// the same in both builds.  If the macro ever returned a later launch's result first
// (different operation group, precision or latency), the owner FIFO head would hand it to
// the wrong consumer: the lane's result or Path A's micro-sequencer half would be
// numerically wrong and its flags wrong, and a duplicated or dropped return would leave the
// FIFO head misaligned against later launches. The scoreboard below compares every macro
// return against the operands captured at the oldest accepted launch, so that failure
// would be caught here.
//
// Option (a): the real sxrv_lane is instantiated in SFU_IMPL_MICRO mode so both consumers
// exist in the same instance and share the real macro and owner FIFO. Mixed lane vector
// operations (all four macro formats, add/sub/mul/fma) run concurrently with Path A SFU
// operations (RCP and LOG2), with random fill/drain traffic causing result-queue and write-
// port backpressure, including a directed period that fills the lane's 8-entry result queue.
//
// Run: make sim-fp-owner

`ifndef TB_SXRV_FP_OWNER_SV
`define TB_SXRV_FP_OWNER_SV

module tb_sxrv_fp_owner;

  localparam int unsigned REGS  = sxrv_pkg::VRF_REGS;
  localparam int unsigned ELEMS = sxrv_pkg::ELEMS_PER_LANE;
  localparam int unsigned EW    = $clog2(ELEMS);
  localparam int unsigned RW    = $clog2(REGS);

  localparam logic [sxrv_pkg::PR_BITS-1:0] P_SRC1  = sxrv_pkg::PR_BITS'(1);
  localparam logic [sxrv_pkg::PR_BITS-1:0] P_SRC2  = sxrv_pkg::PR_BITS'(2);
  localparam logic [sxrv_pkg::PR_BITS-1:0] P_ACC   = sxrv_pkg::PR_BITS'(3);
  localparam logic [sxrv_pkg::PR_BITS-1:0] P_LDST  = sxrv_pkg::PR_BITS'(4);
  localparam logic [sxrv_pkg::PR_BITS-1:0] P_SFDST = sxrv_pkg::PR_BITS'(5);
  localparam logic [sxrv_pkg::PR_BITS-1:0] P_SFSRC = sxrv_pkg::PR_BITS'(6);
  localparam logic [sxrv_pkg::PR_BITS-1:0] P_SFACC = sxrv_pkg::PR_BITS'(7);

  localparam logic [sxrv_pkg::VRF_PHYS_SIM-1:0] ARCH_BM =
      (sxrv_pkg::VRF_PHYS_SIM'($unsigned(64'h1) << sxrv_pkg::ARCH_VREGS)) - 1'b1;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  logic flush = 1'b0;
  always #1 clk = ~clk;

  logic                         start = 1'b0;
  logic [31:0]                  instr = '0;
  logic [63:0]                  scalar = '0;
  logic [sxrv_pkg::PR_BITS-1:0] pr_src1 = '0, pr_src2 = '0, pr_dst = '0, pr_acc = '0;
  logic [sxrv_pkg::ELEM_COUNT_W-1:0] elems = '0;
  logic [1:0]                   epg_shift = 2'd0;
  logic [2:0]                   frm = 3'b000;
  logic [1:0]                   vxrm = 2'b00;
  logic                         vta = 1'b0;
  logic                         vma = 1'b0;
  logic                         altfmt = 1'b0;
  logic [sxrv_pkg::MAX_EPG*sxrv_pkg::ELEMS_PER_LANE-1:0] mask = '1;

  logic                         sfu_start = 1'b0;
  sxrv_sfu_pkg::sfu_op_e        sfu_op = sxrv_sfu_pkg::SFU_NONE;
  logic [sxrv_pkg::PR_BITS-1:0] sfu_pr_src2 = '0;
  logic [sxrv_pkg::PR_BITS-1:0] sfu_pr_dst = '0;
  logic [sxrv_pkg::PR_BITS-1:0] sfu_pr_acc = '0;
  logic [$clog2(2*ELEMS+1)-1:0] sfu_elems = '0;
  logic                         sfu_vta = 1'b0;
  logic                         sfu_vma = 1'b0;
  logic [$clog2(2*ELEMS+1)-1:0] sfu_vstart = '0;
  logic [2*ELEMS-1:0]           sfu_mask = '1;
  logic                         sfu_busy, sfu_done;
  logic [4:0]                   sfu_flags;
  logic [1:0][3:0]              sfu_coeff_tbl;
  logic [1:0][8:0]              sfu_coeff_seg;
  logic [1:0][63:0]             sfu_coeff_data;

  logic                         fill_en = 1'b0;
  logic [sxrv_pkg::PR_BITS-1:0] fill_reg = '0;
  logic [$clog2(ELEMS)-1:0]     fill_elem = '0;
  logic [511:0]                 fill_data = '0;
  logic [63:0]                  fill_be = '0;
  logic                         fill_ready;
  logic                         drain_en = 1'b0;
  logic [sxrv_pkg::PR_BITS-1:0] drain_reg = '0;
  logic [$clog2(ELEMS)-1:0]     drain_elem = '0;
  logic                         drain_valid;
  logic [511:0]                 drain_data;
  logic                         drain_win_ready;
  logic                         drain_ready;

  logic                         busy, done, lane_fault, vxsat;
  logic [4:0]                   op_flags;
  logic [31:0]                  perf_elem, perf_compute, perf_stall;

  int unsigned checks = 0;
  int unsigned errors = 0;

  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL %0s", name);
    end else begin
      $display("PASS %0s", name);
    end
  endtask

  // ---------------------------------------------------------------------------------
  // Macro reference model: only used to scoreboard the behavioural sxrv_fp_macro
  // (host-double arithmetic). This is the same arithmetic the model implements.
  // ---------------------------------------------------------------------------------
  function automatic real mac_to_real(input logic [2:0] fmt, input logic [63:0] bits);
    if (fmt == 3'd0) return $bitstoreal(bits);
    else             return sxrv_pkg::sxrv_f32_to_real(bits[31:0]);
  endfunction

  function automatic logic [63:0] mac_from_real(input logic [2:0] fmt, input real value);
    if (fmt != 3'd0) return {32'h0, sxrv_pkg::sxrv_real_to_f32(value)};
    else             return $realtobits(value);
  endfunction

  function automatic logic [63:0] mac_compute(input logic [1:0] op, input logic [2:0] fmt,
                                              input logic [63:0] a, input logic [63:0] b,
                                              input logic [63:0] c);
    unique case (op)
      2'b00:   return mac_from_real(fmt, mac_to_real(fmt, a) + mac_to_real(fmt, b));
      2'b01:   return mac_from_real(fmt, mac_to_real(fmt, a) - mac_to_real(fmt, b));
      2'b10:   return mac_from_real(fmt, mac_to_real(fmt, a) * mac_to_real(fmt, b));
      default: return mac_from_real(fmt, mac_to_real(fmt, a) * mac_to_real(fmt, b)
                                         + mac_to_real(fmt, c));
    endcase
  endfunction

  function automatic logic [63:0] mac_compute_packed(input logic [1:0] op,
                                                     input logic [63:0] a,
                                                     input logic [63:0] b,
                                                     input logic [63:0] c);
    logic [63:0] lo, hi;
    lo = mac_compute(op, 3'd2, a, b, c);
    hi = mac_compute(op, 3'd2, {32'h0, a[63:32]}, {32'h0, b[63:32]},
                     {32'h0, c[63:32]});
    return {hi[31:0], lo[31:0]};
  endfunction

  function automatic logic [15:0] mac_eval_half(input logic [1:0] op, input logic is_bf16,
                                                input logic [15:0] a, input logic [15:0] b,
                                                input logic [15:0] c);
    real ra, rb, rc, ry;
    ra = is_bf16 ? sxrv_pkg::sxrv_bf16_to_real(a) : sxrv_pkg::sxrv_f16_to_real(a);
    rb = is_bf16 ? sxrv_pkg::sxrv_bf16_to_real(b) : sxrv_pkg::sxrv_f16_to_real(b);
    rc = is_bf16 ? sxrv_pkg::sxrv_bf16_to_real(c) : sxrv_pkg::sxrv_f16_to_real(c);
    unique case (op)
      2'b00:   ry = ra + rb;
      2'b01:   ry = ra - rb;
      2'b10:   ry = ra * rb;
      default: ry = (ra * rb) + rc;
    endcase
    return is_bf16 ? sxrv_pkg::sxrv_real_to_bf16(ry) : sxrv_pkg::sxrv_real_to_f16(ry);
  endfunction

  function automatic logic [63:0] mac_compute_packed16(input logic [1:0] op,
                                                       input logic is_bf16,
                                                       input logic [63:0] a,
                                                       input logic [63:0] b,
                                                       input logic [63:0] c);
    logic [63:0] r;
    r = 64'd0;
    for (int unsigned k = 0; k < 4; k++)
      r[k*16 +: 16] = mac_eval_half(op, is_bf16, a[k*16 +: 16], b[k*16 +: 16],
                                    c[k*16 +: 16]);
    return r;
  endfunction

  function automatic logic [63:0] mac_eval(input logic [1:0] op, input logic [2:0] fmt,
                                           input logic [63:0] a, input logic [63:0] b,
                                           input logic [63:0] c);
    unique case (fmt)
      3'd2:    return mac_compute_packed(op, a, b, c);
      3'd3:    return mac_compute_packed16(op, 1'b0, a, b, c);
      3'd4:    return mac_compute_packed16(op, 1'b1, a, b, c);
      default: return mac_compute(op, fmt, a, b, c);
    endcase
  endfunction

  function automatic logic [31:0] fp32_pow2(input logic sg, input int ee);
    return {sg, 8'(127 + ee), 23'h0};
  endfunction

  // Bank of the VRF write port for a register/element pair (EPW=2 word per two granules).
  // Used by the directed backpressure phase to choose a fill window that lands in the same
  // bank as the lane's next FP result write, denying wr0 and filling the lane result queue.
  function automatic int unsigned bank_of(input int unsigned reg_i, input int unsigned elem_i);
    int unsigned eword;
    eword = elem_i / 2;
    return (reg_i + (reg_i / 8) + eword) % 8;
  endfunction

  sxrv_sfu_coeff #(.NQ(2), .MICRO_MODE(1'b1)) u_coeff (
      .tbl_i   (sfu_coeff_tbl),
      .seg_i   (sfu_coeff_seg),
      .coeff_o (sfu_coeff_data)
  );

  sxrv_lane #(
      .LANE_ID (0),
      .REGS    (REGS),
      .ELEMS   (ELEMS),
      .SFU_MODE(sxrv_sfu_pkg::SFU_IMPL_MICRO)
  ) dut (
      .clk_i        (clk),
      .rst_ni       (rst_n),
      .flush_i      (flush),
      .arch_bm_i    (ARCH_BM),
      .start_i      (start),
      .writes_vreg_i(1'b1),
      .fill_start_i (1'b0),
      .fill_start_pr_i('0),
      .fill_finish_i(1'b0),
      .fill_finish_pr_i('0),
      .instr_i      (instr),
      .scalar_i     (scalar),
      .pr_src1_i    (pr_src1),
      .pr_src2_i    (pr_src2),
      .pr_dst_i     (pr_dst),
      .pr_acc_i     (pr_acc),
      .elems_i      (elems),
      .vstart_i     ('0),
      .epg_shift_i  (epg_shift),
      .frm_i        (frm),
      .vxrm_i       (vxrm),
      .vta_i        (vta),
      .vma_i        (vma),
      .altfmt_i     (altfmt),
      .mask_i       (mask),
      .sfu_start_i  (sfu_start),
      .sfu_op_i     (sfu_op),
      .sfu_pr_src2_i(sfu_pr_src2),
      .sfu_pr_dst_i (sfu_pr_dst),
      .sfu_pr_acc_i (sfu_pr_acc),
      .sfu_elems_i  (sfu_elems),
      .sfu_vta_i    (sfu_vta),
      .sfu_vma_i    (sfu_vma),
      .sfu_vstart_i (sfu_vstart),
      .sfu_mask_i   (sfu_mask),
      .sfu_busy_o   (sfu_busy),
      .sfu_done_o   (sfu_done),
      .sfu_flags_o  (sfu_flags),
      .sfu_coeff_tbl_o(sfu_coeff_tbl),
      .sfu_coeff_seg_o(sfu_coeff_seg),
      .sfu_coeff_data_i(sfu_coeff_data),
      .cvt_active_i (1'b0),
      .cvt_rd_en_i  (1'b0),
      .cvt_rd_reg_i ('0),
      .cvt_rd_elem_i('0),
      .cvt_rd_accept_o(),
      .cvt_rd_valid_o(),
      .cvt_rd_data_o(),
      .cvt_wr_en_i  (1'b0),
      .cvt_wr_elem_i('0),
      .cvt_wr_data_i('0),
      .cvt_wr_be_i  ('0),
      .cvt_wr_accept_o(),
      .cvt_lane_done_i(1'b0),
      .eng_rd_en_i  (1'b0),
      .eng_rd_reg_i ('0),
      .eng_rd_elem_i('0),
      .eng_rd_accept_o(),
      .eng_rd_valid_o(),
      .eng_rd_data_o(),
      .eng_wr_en_i  (1'b0),
      .eng_wr_elem_i('0),
      .eng_wr_data_i('0),
      .eng_wr_be_i  ('0),
      .eng_wr_accept_o(),
      .narrow_start_i(1'b0),
      .narrow_active_i(1'b0),
      .narrow_pr_dst_i('0),
      .narrow_done_i(1'b0),
      .widen_start_i(1'b0),
      .widen_active_i(1'b0),
      .widen_pr_dst_hi_i('0),
      .widen_wr_hi_i(1'b0),
      .widen_done_i (1'b0),
      .perm_start_i (1'b0),
      .perm_active_i(1'b0),
      .perm_pr_dst_i('0),
      .perm_done_i  (1'b0),
      .fault_o      (lane_fault),
      .busy_o       (busy),
      .done_o       (done),
      .vxsat_o      (vxsat),
      .fill_en_i    (fill_en),
      .fill_reg_i   (fill_reg),
      .fill_elem_i  (fill_elem),
      .fill_data_i  (fill_data),
      .fill_be_i    (fill_be),
      .fill_ready_o (fill_ready),
      .drain_en_i   (drain_en),
      .drain_reg_i  (drain_reg),
      .drain_elem_i (drain_elem),
      .drain_valid_o(drain_valid),
      .drain_data_o (drain_data),
      .drain_win_ready_o(drain_win_ready),
      .drain_ready_o(drain_ready),
      .mask_blk_valid_o(),
      .mask_blk_o   (),
      .mask_blk_idx_o(),
      .mask_wr_en_i (1'b0),
      .mask_wr_data_i('0),
      .mask_wr_elem_i('0),
      .mask_wr_last_i(1'b0),
      .mask_wr_done_o(),
      .mask_done_i  (1'b0),
      .mask_target_i(1'b0),
      .flags_o      (op_flags),
      .perf_elem_o  (perf_elem),
      .perf_compute_o(perf_compute),
      .perf_stall_o (perf_stall),
      .perf_gran_o  (),
      .perf_masked_o(),
      .perf_tail_o  ()
  );

  // ---------------------------------------------------------------------------------
  // Register file helpers
  // ---------------------------------------------------------------------------------
  task automatic fill_granule(input logic [sxrv_pkg::PR_BITS-1:0] reg_i,
                              input int unsigned elem,
                              input logic [63:0] data);
    begin
      @(negedge clk);
      fill_en   = 1'b1;
      fill_reg  = reg_i;
      fill_elem = EW'(elem) & ~(EW'(7));
      fill_data = '0;
      fill_be   = '0;
      fill_data[(elem % 8) * 64 +: 64] = data;
      fill_be[(elem % 8) * 8 +: 8]    = 8'hFF;
      @(posedge clk);
      while (!fill_ready) @(posedge clk);
      @(negedge clk);
      fill_en = 1'b0;
      fill_be = '0;
    end
  endtask

  task automatic drain_granule(input logic [sxrv_pkg::PR_BITS-1:0] reg_i,
                               input int unsigned elem,
                               output logic [63:0] data);
    logic [63:0] sampled;
    int unsigned guard;
    begin
      @(negedge clk);
      drain_en   = 1'b1;
      drain_reg  = reg_i;
      drain_elem = EW'(elem);
      @(negedge clk);
      drain_en   = 1'b0;
      guard = 0;
      while (!drain_valid && guard < 200) begin @(negedge clk); guard++; end
      if (guard >= 200) begin
        errors++;
        $display("FAIL drain timeout reg=%0d elem=%0d", reg_i, elem);
      end
      sampled = drain_data[(elem % 8) * 64 +: 64];
      data    = sampled;
    end
  endtask

  function automatic logic [31:0] enc(input logic [5:0] f6, input logic [2:0] f3,
                                      input int unsigned vd, input int unsigned vs1,
                                      input int unsigned vs2);
    enc = {f6, 1'b1, 5'(vs2), 5'(vs1), f3, 5'(vd), 7'(sxrv_pkg::OPC_OP_V)};
  endfunction

  // ---------------------------------------------------------------------------------
  // Backpressure: random fill/drain traffic, with a directed phase that targets the
  // lane's current wr0 bank so wr0 is denied and the 8-entry FP result queue fills.
  // ---------------------------------------------------------------------------------
  bit bp_active = 1'b0;
  bit bp_force  = 1'b0;

  always @(negedge clk) begin
    if (bp_active) begin
      if ($urandom_range(0, 99) < 35) begin
        drain_en   = 1'b1;
        drain_reg  = sxrv_pkg::PR_BITS'(8 + $urandom_range(0, 3));
        drain_elem = '0;
      end else begin
        drain_en = 1'b0;
      end

      if (bp_force) begin
        int unsigned target, rr, bb, startb;
        bit found;
        target = bank_of(int'(pr_dst), int'(dut.wr0_elem));
        rr = 8; bb = 0; found = 1'b0;
        for (int r = 8; r < 16; r++) begin
          for (int b = 0; b < 32; b += 8) begin
            startb = (r + (r / 8) + (b / 2)) % 8;
            if (!found && (((target - startb + 8) % 8) < 4)) begin
              rr = r; bb = b; found = 1'b1;
            end
          end
        end
        fill_en   = 1'b1;
        fill_reg  = sxrv_pkg::PR_BITS'(rr);
        fill_elem = EW'(bb);
        fill_data = {8{64'h0123_4567_89AB_CDEF}};
        fill_be   = '1;
      end else if ($urandom_range(0, 99) < 65) begin
        fill_en   = 1'b1;
        fill_reg  = sxrv_pkg::PR_BITS'(8 + $urandom_range(0, 7));
        fill_elem = EW'($urandom_range(0, 3) * 8);
        fill_data = {8{64'h0123_4567_89AB_CDEF}};
        fill_be   = '1;
      end else begin
        fill_en = 1'b0;
        fill_be = '0;
      end
    end
  end

  task automatic bp_stop;
    begin
      bp_active = 1'b0;
      bp_force  = 1'b0;
      @(negedge clk);
      @(negedge clk);
      fill_en  = 1'b0;
      fill_be  = '0;
      drain_en = 1'b0;
    end
  endtask

  // ---------------------------------------------------------------------------------
  // Monitors, counters, scoreboard
  // ---------------------------------------------------------------------------------
  int unsigned lane_launch_cnt = 0, sfu_launch_cnt = 0;
  int unsigned lane_ret_cnt = 0, sfu_ret_cnt = 0;
  int unsigned macro_launch_cnt = 0, macro_result_cnt = 0;
  int unsigned lane_done_cnt = 0, sfu_done_cnt = 0;
  int unsigned max_fp_q_cnt = 0, max_fp_own_cnt = 0;
  bit saw_fp_q_full = 1'b0, saw_both_req = 1'b0;

  int unsigned orphan_err = 0, both_ret_err = 0, neither_ret_err = 0;
  int unsigned flush_write_err = 0, post_flush_err = 0;
  int unsigned macro_val_err = 0, macro_owner_err = 0;

  bit watch_post_flush = 1'b0;

  logic [63:0] sb_val [0:31];
  logic        sb_own [0:31];
  logic [4:0]  sb_wr = '0, sb_rd = '0;
  logic [5:0]  sb_cnt = '0;

  always @(posedge clk) begin
    if (!rst_n) begin
      lane_launch_cnt <= 0; sfu_launch_cnt <= 0;
      lane_ret_cnt <= 0;    sfu_ret_cnt <= 0;
      macro_launch_cnt <= 0; macro_result_cnt <= 0;
      lane_done_cnt <= 0;   sfu_done_cnt <= 0;
      max_fp_q_cnt <= 0;    max_fp_own_cnt <= 0;
      saw_fp_q_full <= 1'b0; saw_both_req <= 1'b0;
      orphan_err <= 0; both_ret_err <= 0; neither_ret_err <= 0;
      flush_write_err <= 0; post_flush_err <= 0;
      macro_val_err <= 0; macro_owner_err <= 0;
      sb_wr <= '0; sb_rd <= '0; sb_cnt <= '0;
    end else begin
      bit push_ev, pop_ev;
      logic [5:0] cnt_before;

      if (done)     lane_done_cnt <= lane_done_cnt + 1;
      if (sfu_done) sfu_done_cnt  <= sfu_done_cnt + 1;

      if (32'(dut.fp_q_cnt) > max_fp_q_cnt) max_fp_q_cnt <= 32'(dut.fp_q_cnt);
      if (32'(dut.fp_own_cnt_q) > max_fp_own_cnt)
        max_fp_own_cnt <= 32'(dut.fp_own_cnt_q);
      if (dut.fp_q_full) saw_fp_q_full <= 1'b1;
      if (dut.lane_fp_req && dut.sfu_fp_req) saw_both_req <= 1'b1;

      // Orphan: a macro result with no owner, even in a flush cycle.
      if (dut.fp_macro_valid_o && dut.fp_own_empty)
        orphan_err <= orphan_err + 1;
      // Exactly one consumer on every result that has an owner.
      if (dut.fp_macro_valid_o && !dut.fp_own_empty) begin
        if (dut.fp_ret_lane && dut.fp_ret_sfu) both_ret_err <= both_ret_err + 1;
        if (!dut.fp_ret_lane && !dut.fp_ret_sfu) neither_ret_err <= neither_ret_err + 1;
      end
      // No consumer write/accept in a flush cycle; no late write/completion after one.
      if (flush && (dut.wr0_en || dut.sfu_wr_accept))
        flush_write_err <= flush_write_err + 1;
      if (watch_post_flush && (dut.wr0_en || dut.sfu_wr_en_m || done || sfu_done))
        post_flush_err <= post_flush_err + 1;

      // Scoreboard the behavioural macro: every return must match the oldest launch's
      // operands and owner. This is the direct check of the in-order assumption.
      push_ev = !flush && dut.fp_launch;
      pop_ev  = !flush && dut.fp_macro_valid_o;
      cnt_before = sb_cnt;
      if (flush) begin
        sb_wr <= '0;
        sb_rd <= '0;
        sb_cnt <= '0;
      end else begin
        if (push_ev) begin
          macro_launch_cnt <= macro_launch_cnt + 1;
          if (dut.fp_sel_sfu) sfu_launch_cnt <= sfu_launch_cnt + 1;
          else                lane_launch_cnt <= lane_launch_cnt + 1;
          sb_val[sb_wr] <= mac_eval(dut.fp_op, dut.fp_fmt, dut.fp_a, dut.fp_b, dut.fp_c);
          sb_own[sb_wr] <= dut.fp_sel_sfu;
          sb_wr <= sb_wr + 1'b1;
        end
        if (pop_ev) begin
          macro_result_cnt <= macro_result_cnt + 1;
          if (dut.fp_ret_lane) lane_ret_cnt <= lane_ret_cnt + 1;
          if (dut.fp_ret_sfu)  sfu_ret_cnt <= sfu_ret_cnt + 1;
          if (cnt_before == '0) begin
            macro_owner_err <= macro_owner_err + 1;
          end else begin
            if (dut.fp_macro_result !== sb_val[sb_rd]) begin
              macro_val_err <= macro_val_err + 1;
              $display("FAIL macro scoreboard: result %h expected %h (op=%b fmt=%0d)",
                       dut.fp_macro_result, sb_val[sb_rd], dut.fp_op, dut.fp_fmt);
            end
            if ((dut.fp_ret_sfu !== sb_own[sb_rd]) ||
                (dut.fp_ret_lane !== !sb_own[sb_rd])) begin
              macro_owner_err <= macro_owner_err + 1;
              $display("FAIL macro scoreboard: owner mismatch ret_lane=%0b ret_sfu=%0b expect sfu=%0b",
                       dut.fp_ret_lane, dut.fp_ret_sfu, sb_own[sb_rd]);
            end
            sb_rd <= sb_rd + 1'b1;
          end
        end
        unique case ({push_ev, pop_ev})
          2'b10:   sb_cnt <= cnt_before + 1'b1;
          2'b01:   sb_cnt <= (cnt_before == '0) ? '0 : cnt_before - 1'b1;
          default: sb_cnt <= cnt_before;
        endcase
      end
    end
  end

  // ---------------------------------------------------------------------------------
  // One mixed round: lane FP op and Path A SFU op concurrently, under backpressure
  // ---------------------------------------------------------------------------------
  logic [63:0] exp_lane [0:31];
  logic [63:0] exp_sfu  [0:31];

  task automatic run_round(input string name,
                           input logic [1:0] sh,
                           input bit alt,
                           input logic [5:0] f6,
                           input int unsigned ng,
                           input bit sfu_log2,
                           input int unsigned nsg,
                           input bit force_full);
    int unsigned E, W;
    int unsigned bad_lane, bad_sfu;
    int unsigned l0, r0, ll0, sl0, lr0, sr0;
    int unsigned done_l0, done_s0;
    int unsigned guard;
    logic [63:0] got;
    begin
      E = 1 << sh;
      W = 64 >> sh;

      // Expected and input operands for the lane operation.
      for (int unsigned g = 0; g < ng; g++) begin
        logic [63:0] ga, gb, gc, ge;
        ga = '0; gb = '0; gc = '0; ge = '0;
        for (int unsigned k = 0; k < E; k++) begin
          real ra, rb, rc, ry;
          logic [63:0] ba, bb, bc, be;
          ra = real'((int'(g % 5) + 1));
          rb = real'((int'(k % 3) + 2));
          rc = real'(int'(g % 4)) + 0.5;
          if (f6 == sxrv_pkg::F6_VFADD)      ry = ra + rb;
          else if (f6 == sxrv_pkg::F6_VFSUB) ry = ra - rb;
          else if (f6 == sxrv_pkg::F6_VFMUL) ry = ra * rb;
          else                               ry = ra * rb + rc;
          if (sh == 0) begin
            ba = $realtobits(ra); bb = $realtobits(rb);
            bc = $realtobits(rc); be = $realtobits(ry);
          end else if (sh == 1) begin
            ba = {32'h0, sxrv_pkg::sxrv_real_to_f32(ra)};
            bb = {32'h0, sxrv_pkg::sxrv_real_to_f32(rb)};
            bc = {32'h0, sxrv_pkg::sxrv_real_to_f32(rc)};
            be = {32'h0, sxrv_pkg::sxrv_real_to_f32(ry)};
          end else begin
            logic [15:0] ha, hb, hc, he;
            ha = alt ? sxrv_pkg::sxrv_real_to_bf16(ra) : sxrv_pkg::sxrv_real_to_f16(ra);
            hb = alt ? sxrv_pkg::sxrv_real_to_bf16(rb) : sxrv_pkg::sxrv_real_to_f16(rb);
            hc = alt ? sxrv_pkg::sxrv_real_to_bf16(rc) : sxrv_pkg::sxrv_real_to_f16(rc);
            he = alt ? sxrv_pkg::sxrv_real_to_bf16(ry) : sxrv_pkg::sxrv_real_to_f16(ry);
            ba = {48'h0, ha}; bb = {48'h0, hb};
            bc = {48'h0, hc}; be = {48'h0, he};
          end
          ga = ga | (ba << (k * W));
          gb = gb | (bb << (k * W));
          gc = gc | (bc << (k * W));
          ge = ge | (be << (k * W));
        end
        fill_granule(P_SRC1, g, gb);   // vs1
        fill_granule(P_SRC2, g, ga);   // vs2
        fill_granule(P_ACC,  g, gc);   // old vd / addend
        exp_lane[g] = ge;
      end

      // Path A source and expected values: FP32 powers of two, exact results.
      for (int unsigned g = 0; g < nsg; g++) begin
        logic [63:0] gs, ge;
        gs = '0; ge = '0;
        for (int unsigned k = 0; k < 2; k++) begin
          int ee;
          logic [31:0] sv, ev;
          ee = int'((2 * g + k) % 8) - 3;
          sv = fp32_pow2(1'b0, ee);
          ev = sfu_log2 ? sxrv_pkg::sxrv_real_to_f32(real'(ee))
                        : fp32_pow2(1'b0, -ee);
          gs = gs | (64'(sv) << (k * 32));
          ge = ge | (64'(ev) << (k * 32));
        end
        fill_granule(P_SFSRC, g, gs);
        exp_sfu[g] = ge;
      end

      l0 = macro_launch_cnt; r0 = macro_result_cnt;
      ll0 = lane_launch_cnt; sl0 = sfu_launch_cnt;
      lr0 = lane_ret_cnt;    sr0 = sfu_ret_cnt;
      done_l0 = lane_done_cnt; done_s0 = sfu_done_cnt;

      // Start both consumers in the same cycle. Backpressure is active from the start.
      @(negedge clk);
      start       = 1'b1;
      instr       = enc(f6, sxrv_pkg::F3_OPFVV, 0, 1, 2);
      pr_src1     = P_SRC1;
      pr_src2     = P_SRC2;
      pr_acc      = P_ACC;
      pr_dst      = P_LDST;
      elems       = sxrv_pkg::ELEM_COUNT_W'(ng * E);
      epg_shift   = sh;
      altfmt      = alt;
      vta         = 1'b1;
      vma         = 1'b0;
      mask        = '1;
      sfu_start   = 1'b1;
      sfu_op      = sfu_log2 ? sxrv_sfu_pkg::SFU_LOG2 : sxrv_sfu_pkg::SFU_RCP;
      sfu_pr_src2 = P_SFSRC;
      sfu_pr_dst  = P_SFDST;
      sfu_pr_acc  = P_SFACC;
      sfu_elems   = ($clog2(2*ELEMS+1))'(2 * nsg);
      sfu_vta     = 1'b1;
      sfu_vma     = 1'b0;
      sfu_vstart  = '0;
      sfu_mask    = '1;
      bp_active   = 1'b1;
      bp_force    = force_full;
      @(negedge clk);
      start     = 1'b0;
      sfu_start = 1'b0;

      guard = 0;
      while (((lane_done_cnt == done_l0) || (sfu_done_cnt == done_s0)) &&
             (guard < 4000)) begin
        @(negedge clk);
        guard++;
        if (bp_force && dut.fp_q_full) bp_force = 1'b0;
      end
      if (guard >= 4000) begin
        errors++;
        $display("FAIL %0s: timeout lane_done=%0d sfu_done=%0d line=%0b sfu_busy=%0b fp_q_cnt=%0d owner=%0d",
                 name, lane_done_cnt - done_l0, sfu_done_cnt - done_s0,
                 dut.busy_o, dut.sfu_busy_int, dut.fp_q_cnt, dut.fp_own_cnt_q);
      end
      bp_stop();

      // Read back both destinations and check every granule numerically.
      bad_lane = 0;
      for (int unsigned g = 0; g < ng; g++) begin
        drain_granule(P_LDST, g, got);
        if (got !== exp_lane[g]) begin
          bad_lane++;
          if (bad_lane < 4)
            $display("  %0s lane g=%0d got=%h expected=%h", name, g, got, exp_lane[g]);
        end
      end
      bad_sfu = 0;
      for (int unsigned g = 0; g < nsg; g++) begin
        drain_granule(P_SFDST, g, got);
        if (got !== exp_sfu[g]) begin
          bad_sfu++;
          if (bad_sfu < 4)
            $display("  %0s sfu g=%0d got=%h expected=%h", name, g, got, exp_sfu[g]);
        end
      end

      check($sformatf("%0s: lane results are correct", name), bad_lane == 0);
      check($sformatf("%0s: Path A results are correct", name), bad_sfu == 0);
      check($sformatf("%0s: both consumers launched and returned results", name),
            (lane_launch_cnt > ll0) && (sfu_launch_cnt > sl0) &&
            (lane_ret_cnt > lr0) && (sfu_ret_cnt > sr0));
      check($sformatf("%0s: every accepted launch returned exactly once in the window", name),
            ((macro_launch_cnt - l0) == (macro_result_cnt - r0)) &&
            ((macro_launch_cnt - l0) > 0));
      check($sformatf("%0s: owner FIFO and scoreboard drain empty", name),
            dut.fp_own_empty && (sb_cnt == '0));
      if (force_full)
        check($sformatf("%0s: lane FP result queue reached full under backpressure", name),
              saw_fp_q_full);
    end
  endtask

  // ---------------------------------------------------------------------------------
  // Flush with a result in flight: case A kills before the macro returns; case B
  // kills in the cycle the macro result is valid (result arrives during flush).
  // ---------------------------------------------------------------------------------
  task automatic flush_case(input string name, input bit hit_in_cycle);
    int unsigned done_l0, done_s0, fw0, pf0;
    int unsigned guard;
    bit saw;
    begin
      // Prepare a lane FP64 add and a Path A RCP, both with sentinel destinations.
      for (int unsigned g = 0; g < 8; g++) begin
        fill_granule(P_SRC1, g, $realtobits(real'((int'(g % 3) + 2))));
        fill_granule(P_SRC2, g, $realtobits(real'((int'(g % 5) + 1))));
        fill_granule(P_ACC,  g, 64'd0);
        fill_granule(P_LDST, g, 64'hDEAD_BEEF_CAFE_0000 + 64'(g));
      end
      for (int unsigned g = 0; g < 4; g++) begin
        logic [63:0] gs;
        gs = '0;
        for (int unsigned k = 0; k < 2; k++)
          gs = gs | (64'(fp32_pow2(1'b0, int'((2 * g + k) % 8) - 3)) << (k * 32));
        fill_granule(P_SFSRC, g, gs);
        fill_granule(P_SFDST, g, 64'h1234_5678_9ABC_DEF0 + 64'(g));
      end

      done_l0 = lane_done_cnt; done_s0 = sfu_done_cnt;
      fw0 = flush_write_err; pf0 = post_flush_err;

      @(negedge clk);
      start       = 1'b1;
      instr       = enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, 0, 1, 2);
      pr_src1     = P_SRC1;
      pr_src2     = P_SRC2;
      pr_acc      = P_ACC;
      pr_dst      = P_LDST;
      elems       = sxrv_pkg::ELEM_COUNT_W'(8);
      epg_shift   = 2'd0;
      altfmt      = 1'b0;
      vta         = 1'b1;
      vma         = 1'b0;
      mask        = '1;
      sfu_start   = 1'b1;
      sfu_op      = sxrv_sfu_pkg::SFU_RCP;
      sfu_pr_src2 = P_SFSRC;
      sfu_pr_dst  = P_SFDST;
      sfu_pr_acc  = P_SFACC;
      sfu_elems   = ($clog2(2*ELEMS+1))'(8);
      sfu_vta     = 1'b1;
      sfu_vma     = 1'b0;
      sfu_vstart  = '0;
      sfu_mask    = '1;
      @(negedge clk);
      start     = 1'b0;
      sfu_start = 1'b0;

      saw = 1'b0;
      guard = 0;
      while (!saw && guard < 200) begin
        @(negedge clk);
        guard++;
        if (hit_in_cycle)
          saw = dut.fp_macro_valid_o && !dut.fp_own_empty;
        else
          // A queued owner is the in-flight condition.  With the behavioural
          // macro the latency is three cycles, so there is a window where the
          // owner is queued and the result is not valid yet; with the real
          // cvfpu wrapper the result is valid in the cycle after acceptance, so
          // that window does not exist and the flush lands on the valid result
          // (the same condition F2 exercises).  Requiring !valid here would
          // make the test unfireable on the real macro.
          saw = !dut.fp_own_empty;
      end
      if (!saw) begin
        errors++;
        $display("FAIL %0s: never saw a result in flight (owner=%0d valid=%0b)",
                 name, dut.fp_own_cnt_q, dut.fp_macro_valid_o);
      end

      // Kill here. In hit_in_cycle the macro result is valid in the same cycle as flush.
      flush = 1'b1;
      @(negedge clk);
      flush = 1'b0;

      check($sformatf("%0s: a macro result was in flight at the flush", name), saw);
      check($sformatf("%0s: owner FIFO empty and pointers equal after flush", name),
            (dut.fp_own_cnt_q == '0) && (dut.fp_own_wr_q == dut.fp_own_rd_q));
      check($sformatf("%0s: macro result did not survive the flush", name),
            !dut.fp_macro_valid_o && !dut.fp_valid_o && !dut.sfu_fp_valid_res);

      // No late write or completion from either consumer in the following cycles.
      // The monitor increments post_flush_err on any such event while watch_post_flush is set.
      watch_post_flush = 1'b1;
      repeat (6) @(negedge clk);
      watch_post_flush = 1'b0;

      check($sformatf("%0s: no consumer write accepted in the flush cycle", name),
            flush_write_err == fw0);
      check($sformatf("%0s: no late write or completion after the flush", name),
            post_flush_err == pf0);
      check($sformatf("%0s: neither consumer completed the killed operation", name),
            (lane_done_cnt == done_l0) && (sfu_done_cnt == done_s0));
      check($sformatf("%0s: lane and SFU are idle after the flush", name),
            !busy && !sfu_busy);
    end
  endtask

  // ---------------------------------------------------------------------------------
  // Stimulus
  // ---------------------------------------------------------------------------------
  initial begin
    $display("tb_sxrv_fp_owner: shared FP macro owner-ordering bench");
`ifdef SXRV_USE_CVFPU
    $display("FP macro-cell: cvfpu (scoreboard reference is host double; fused results may differ)");
`else
    $display("FP macro-cell: behavioural (in-order fixed-latency model, built without SXRV_USE_CVFPU)");
`endif

    repeat (4) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    // Scratch registers 8..11 for the drain side of the random backpressure; element 0 is
    // enough because the bench only cares about the port being occupied, not its data.
    for (int unsigned r = 8; r < 12; r++)
      fill_granule(sxrv_pkg::PR_BITS'(r), 0, 64'h1111_2222_3333_4444);

    // Mixed op types and all four macro formats, both consumers concurrently.
    run_round("R1 FP64 add / SFU RCP",       2'd0, 1'b0, sxrv_pkg::F6_VFADD, 12, 1'b0, 6, 1'b1);
    run_round("R2 FP64 sub / SFU RCP",       2'd0, 1'b0, sxrv_pkg::F6_VFSUB, 12, 1'b0, 6, 1'b1);
    run_round("R3 FP64 mul / SFU LOG2",      2'd0, 1'b0, sxrv_pkg::F6_VFMUL, 12, 1'b1, 6, 1'b1);
    run_round("R4 FP64 fma / SFU RCP",       2'd0, 1'b0, sxrv_pkg::F6_VFMA,  12, 1'b0, 6, 1'b1);
    run_round("R5 2xFP32 add / SFU LOG2",    2'd1, 1'b0, sxrv_pkg::F6_VFADD, 12, 1'b1, 6, 1'b1);
    run_round("R6 2xFP32 sub / SFU RCP",     2'd1, 1'b0, sxrv_pkg::F6_VFSUB, 12, 1'b0, 6, 1'b1);
    run_round("R7 2xFP32 fma / SFU RCP",     2'd1, 1'b0, sxrv_pkg::F6_VFMA,  12, 1'b0, 6, 1'b1);
    run_round("R8 4xFP16 add / SFU LOG2",    2'd2, 1'b0, sxrv_pkg::F6_VFADD, 12, 1'b1, 6, 1'b1);
    run_round("R9 4xBF16 mul / SFU RCP",     2'd2, 1'b1, sxrv_pkg::F6_VFMUL, 12, 1'b0, 6, 1'b1);
    run_round("R10 4xBF16 fma / SFU LOG2",   2'd2, 1'b1, sxrv_pkg::F6_VFMA,  12, 1'b1, 6, 1'b0);

    // Flush with a result in flight, both timings, then prove recovery with a fresh round.
    flush_case("F1 flush before macro return", 1'b0);
    run_round("R11 post-flush recovery mul / RCP", 2'd0, 1'b0, sxrv_pkg::F6_VFMUL,
              8, 1'b0, 4, 1'b0);
    flush_case("F2 flush while macro result is valid", 1'b1);
    run_round("R12 post-flush recovery add / LOG2", 2'd1, 1'b0, sxrv_pkg::F6_VFADD,
              8, 1'b1, 4, 1'b0);

    // Global invariants observed over the whole run.
    check("no orphan macro result (empty owner FIFO)", orphan_err == 0);
    check("no result delivered to both consumers", both_ret_err == 0);
    check("no result delivered to neither consumer", neither_ret_err == 0);
    check("macro returned every launch in order with its value and owner",
          (macro_val_err == 0) && (macro_owner_err == 0));
    check("no consumer write accepted in a flush cycle", flush_write_err == 0);
    check("no late write or completion after a flush", post_flush_err == 0);
    check("lane FP result queue reached full (macro back-pressured)", saw_fp_q_full);
    check("lane and Path A requested the macro in the same cycle", saw_both_req);
    check("both consumers launched and returned macro results",
          (lane_launch_cnt > 0) && (sfu_launch_cnt > 0) &&
          (lane_ret_cnt > 0) && (sfu_ret_cnt > 0));
    check("owner FIFO never exceeded depth and drained empty at the end",
          (max_fp_own_cnt <= 16) && dut.fp_own_empty && (sb_cnt == '0));

    $display("  macro launches lane=%0d sfu=%0d results lane=%0d sfu=%0d",
             lane_launch_cnt, sfu_launch_cnt, lane_ret_cnt, sfu_ret_cnt);
    $display("  max lane FP result queue=%0d, max owner FIFO=%0d",
             max_fp_q_cnt, max_fp_own_cnt);
    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_fp_owner: %0d failure(s)", errors);
    $finish;
  end

endmodule

`endif
