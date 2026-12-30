// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Standalone bench for one distributed SFU lane engine (path B / PWL).
`ifndef TB_SXRV_SFU_LANE_SV
`define TB_SXRV_SFU_LANE_SV
module tb_sxrv_sfu_lane;
  import sxrv_sfu_pkg::*;

  localparam int unsigned REGS = sxrv_pkg::VRF_REGS;
  localparam int unsigned ELEMS = 32;

  logic clk = 1'b0, rst_n = 1'b0;
  always #1 clk = ~clk;

  logic start = 1'b0;
  sfu_op_e op;
  logic [sxrv_pkg::PR_BITS-1:0] pr_src2 = '0, pr_dst = '0, pr_acc = '0;
  logic [$clog2(2*ELEMS+1)-1:0] elems = '0;
  logic vta = 1'b0;
  logic vma = 1'b0;
  logic [$clog2(2*ELEMS+1)-1:0] vstart = '0;
  logic [2*ELEMS-1:0] mask = '1;
  logic rd_en, rd_accept, rd_valid;
  logic [$clog2(REGS)-1:0] rd_reg;
  logic [$clog2(ELEMS)-1:0] rd_elem;
  logic [63:0] rd_data;
  logic wr_en, wr_accept;
  logic [$clog2(ELEMS)-1:0] wr_elem;
  logic [63:0] wr_data;
  logic [7:0] wr_be;
  logic [1:0][3:0] coeff_tbl;
  logic [1:0][8:0] coeff_seg;
  logic [1:0][63:0] coeff_data;
  logic fp_valid, fp_ready = 1'b1, fp_valid_i = 1'b0;
  logic [1:0] fp_op;
  logic [2:0] fp_fmt;
  logic [63:0] fp_a, fp_b, fp_c, fp_result = '0;
  logic [4:0] fp_status = '0;
  logic busy, done;
  logic [4:0] flags;

  always_comb begin
    rd_accept = rd_en;
    wr_accept = wr_en;
  end

  // Simple two-port VRF model: 64-bit granules, registered read response.
  logic [63:0] mem [0:REGS-1][0:ELEMS-1];
  logic [1:0][3:0] tbl_v;
  logic [1:0][8:0] seg_v;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_valid <= 1'b0;
      rd_data  <= '0;
    end else begin
      rd_valid <= rd_en;
      if (rd_en) rd_data <= mem[rd_reg][rd_elem];
      if (wr_en) mem[pr_dst][wr_elem] <= wr_data;
    end
  end

  sxrv_sfu_coeff #(.NQ(2), .MICRO_MODE(1'b0)) u_coeff (
      .tbl_i(coeff_tbl), .seg_i(coeff_seg), .coeff_o(coeff_data)
  );

  sxrv_sfu_lane #(
      .REGS(REGS), .ELEMS(ELEMS), .ELEM_BITS(64), .SFU_MODE(SFU_IMPL_PWL)
  ) dut (
      .clk_i(clk), .rst_ni(rst_n), .flush_i(1'b0),
      .start_i(start), .op_i(op), .pr_src2_i(pr_src2), .pr_dst_i(pr_dst),
      .pr_acc_i(pr_acc), .elems_i(elems), .vta_i(vta),
      .vma_i(vma), .vstart_i(vstart), .mask_i(mask),
      .rd_en_o(rd_en), .rd_reg_o(rd_reg), .rd_elem_o(rd_elem),
      .rd_accept_i(rd_accept), .rd_valid_i(rd_valid), .rd_data_i(rd_data),
      .wr_en_o(wr_en), .wr_elem_o(wr_elem), .wr_data_o(wr_data), .wr_be_o(wr_be),
      .wr_accept_i(wr_accept),
      .coeff_tbl_o(coeff_tbl), .coeff_seg_o(coeff_seg), .coeff_data_i(coeff_data),
      .fp_valid_o(fp_valid), .fp_op_o(fp_op), .fp_fmt_o(fp_fmt),
      .fp_a_o(fp_a), .fp_b_o(fp_b), .fp_c_o(fp_c),
      .fp_ready_i(fp_ready), .fp_valid_i(fp_valid_i), .fp_result_i(fp_result),
      .fp_status_i(fp_status),
      .busy_o(busy), .done_o(done), .flags_o(flags)
  );

`include "sfu_vectors.svh"

  int unsigned checks = 0, errors = 0;
  int unsigned bad_bound = 0, bad_exact = 0, bad_flags = 0;
  int unsigned cyc = 0;
  int unsigned last_cycles = 0;
  always_ff @(posedge clk) if (!rst_n) cyc <= 0; else cyc <= cyc + 1;
  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin errors++; $display("FAIL %0s", name); end
  endtask
  function automatic logic [31:0] fp32_pow2(input logic sg, input int ee);
    return {sg, 8'(127 + ee), 23'h0};
  endfunction
  task automatic launch_wait(input sfu_op_e o, input logic [$clog2(2*ELEMS+1)-1:0] el,
                             input logic vt);
    int unsigned n, t0;
    begin
      @(negedge clk);
      op = o; pr_src2 = 1; pr_dst = 3; pr_acc = 2; elems = el; vta = vt;
      vma = 1'b0; vstart = '0; mask = '1;
      start = 1'b1; t0 = cyc;
      @(negedge clk);
      start = 1'b0;
      n = 0;
      while (!done && n < 200) begin @(negedge clk); n++; end
      last_cycles = cyc - t0;
      if (n >= 200) begin errors++; $display("FAIL launch timeout op=%0d el=%0d vta=%0b state=%0d", o, el, vt, dut.gen_pwl.u_impl.state_q); end
      @(negedge clk);
    end
  endtask

  task automatic launch_policy_wait(input sfu_op_e o,
                                    input logic [$clog2(2*ELEMS+1)-1:0] el,
                                    input logic vt, input logic vm,
                                    input logic [$clog2(2*ELEMS+1)-1:0] vs,
                                    input logic [2*ELEMS-1:0] mb);
    int unsigned n, t0;
    begin
      @(negedge clk);
      op = o; pr_src2 = 1; pr_dst = 3; pr_acc = 2;
      elems = el; vta = vt; vma = vm; vstart = vs; mask = mb;
      start = 1'b1; t0 = cyc;
      @(negedge clk);
      start = 1'b0;
      n = 0;
      while (!done && n < 400) begin @(negedge clk); n++; end
      last_cycles = cyc - t0;
      if (n >= 400) begin
        errors++; $display("FAIL policy launch timeout op=%0d el=%0d vt=%0b vm=%0b vs=%0d state=%0d",
                           o, el, vt, vm, vs, dut.gen_pwl.u_impl.state_q);
      end
      @(negedge clk);
    end
  endtask

  task automatic run_one(input logic [3:0] o, input logic [31:0] xv,
                         output logic [63:0] got, output logic [4:0] fl);
    int unsigned guard;
    begin
      @(negedge clk);
      pr_src2 = 1; pr_dst = 3; pr_acc = 2;
      elems = 2; vta = 1'b1; vma = 1'b0; vstart = '0; mask = '1;
      op = sfu_op_e'(o);
      start = 1'b1;
      @(negedge clk);
      start = 1'b0;
      guard = 0;
      while (!done && guard < 200) begin @(negedge clk); guard++; end
      if (guard >= 200) begin
        errors++; $display("FAIL timeout op=%0d x=%08h state=%0d", o, xv, dut.gen_pwl.u_impl.state_q);
      end
      got = mem[3][0];
      fl = flags;
    end
  endtask

  initial begin
    load_sfu_vectors();
    for (int i = 0; i < REGS; i++)
      for (int g = 0; g < ELEMS; g++) mem[i][g] = 64'd0;
    repeat (3) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);
    for (int unsigned i = 0; i < SFU_NVEC; i++) begin
      logic [63:0] got;
      logic [4:0] fl;
      logic [31:0] result;
      logic is_act;
      real apx, refv, err, bound, rel_tol, abs_tol;
      op = sfu_op_e'(v_op[i]);
      // Fill granule 0 with the same operand in both halves.
      mem[1][0] = {v_x[i], v_x[i]};
      run_one(v_op[i], v_x[i], got, fl);
      result = got[31:0];
      if ((fl & v_mask[i]) !== (v_flags[i] & v_mask[i])) begin
        bad_flags++;
        if (bad_flags <= 12)
          $display("FLAGS op=%0d x=%08h got=%b want=%b", v_op[i], v_x[i], fl, v_flags[i]);
      end
      if (got[63:32] !== result) begin
        errors++;
        if (errors <= 8) $display("PAIR mismatch op=%0d x=%08h got=%h", v_op[i], v_x[i], got);
      end
      if (v_exact[i]) begin
        if (result !== v_ref[i]) begin
          bad_exact++;
          if (bad_exact <= 20)
            $display("EXACT op=%0d x=%08h got=%08h want=%08h", v_op[i], v_x[i], result, v_ref[i]);
        end
      end else begin
        is_act = sfu_op_is_activation(sfu_op_e'(v_op[i]));
        rel_tol = is_act ? (1.0 / 2048.0) : (1.0 / 4096.0);
        abs_tol = is_act ? (1.0 / 2048.0) : (1.0 / 32768.0);
        apx = sxrv_pkg::sxrv_f32_to_real(result);
        refv = sxrv_pkg::sxrv_f32_to_real(v_ref[i]);
        err = (apx > refv) ? (apx - refv) : (refv - apx);
        bound = rel_tol * ((refv < 0.0) ? -refv : refv) + abs_tol;
        if (!(err <= bound)) begin
          bad_bound++;
          if (bad_bound <= 20)
            $display("BOUND op=%0d x=%08h got=%08h ref=%08h err=%g bound=%g", v_op[i], v_x[i], result, v_ref[i], err, bound);
        end
      end
    end
    check("SFU lane: all PWL vector bounds met", bad_bound == 0);
    check("SFU lane: all exact results met", bad_exact == 0);
    check("SFU lane: flags match", bad_flags == 0);
    @(negedge clk);
    check("SFU lane: done pulses and idle after vectors", !busy && !done);

    // Directed test A: full 64-element vector (32 granules), power-of-two RCP
    // values; exercises the one-granule look-ahead read pipeline.
    begin
      logic ok;
      int signed elo, ehi;
      ok = 1'b1;
      for (int g = 0; g < ELEMS; g++) begin
        elo = (g % 16) - 8;
        ehi = elo + 1;
        mem[1][g] = {fp32_pow2(1'b0, ehi), fp32_pow2(1'b0, elo)};
        mem[2][g] = 64'hDEAD_BEEF_CAFE_0000 + 64'(g);
        mem[3][g] = 64'h0000_0000_0000_0000;
      end
      launch_wait(SFU_RCP, 64, 1'b0);
      for (int g = 0; g < ELEMS; g++) begin
        elo = (g % 16) - 8;
        ehi = elo + 1;
        if (mem[3][g] !== {fp32_pow2(1'b0, -ehi), fp32_pow2(1'b0, -elo)}) ok = 1'b0;
      end
      check("SFU lane: full 64-element granule pipeline produced exact RCP powers", ok);
      check("SFU lane: full-vector pipeline completed near one granule per cycle",
            last_cycles <= 40);
      $display("  SFU lane full-vector RCP: %0d cycles for 64 elements/lane", last_cycles);
    end

    // Directed test B: elems=5, vta=0 (low half of granule 2 computed, high half
    // and granules 3..31 copied from old vd).  This exercises the partial-granule
    // source+old read pair and the tail copy path.
    begin
      logic ok;
      ok = 1'b1;
      for (int g = 0; g < ELEMS; g++) begin
        mem[1][g] = 64'h0;
        mem[2][g] = {32'hA000_0000 + 32'(g), 32'h5000_0000 + 32'(g)};
        mem[3][g] = 64'hCAFE_BABE_1234_5678;
      end
      mem[1][0] = {32'h3F80_0000, 32'h0000_0000}; // elems 0,1 -> x=0,1
      mem[1][1] = {32'h4040_0000, 32'h4000_0000}; // elems 2,3 -> x=2,3
      mem[1][2] = {32'h0000_0000, 32'h4080_0000}; // elem 4 -> x=4
      launch_wait(SFU_EXP2, 5, 1'b0);
      if (mem[3][0] !== {32'h4000_0000, 32'h3F80_0000}) ok = 1'b0;
      if (mem[3][1] !== {32'h4100_0000, 32'h4080_0000}) ok = 1'b0;
      if (mem[3][2] !== {mem[2][2][63:32], 32'h4180_0000}) ok = 1'b0;
      for (int g = 3; g < ELEMS; g++)
        if (mem[3][g] !== mem[2][g]) ok = 1'b0;
      check("SFU lane: vta=0 partial granule + tail copy exact", ok);
    end

    // Directed test C: elems=5, vta=1 (tail agnostic).  Only granules 0..2 are
    // written; granule 2 high half is an agnostic all-ones slot and granules 3..31
    // stay untouched.
    begin
      logic ok;
      ok = 1'b1;
      for (int g = 0; g < ELEMS; g++) begin
        mem[1][g] = 64'h0;
        mem[2][g] = {32'hA000_0000 + 32'(g), 32'h5000_0000 + 32'(g)};
        mem[3][g] = 64'hCAFE_BABE_1234_5678;
      end
      mem[1][0] = {32'h3F80_0000, 32'h0000_0000};
      mem[1][1] = {32'h4040_0000, 32'h4000_0000};
      mem[1][2] = {32'h0000_0000, 32'h4080_0000};
      launch_wait(SFU_EXP2, 5, 1'b1);
      if (mem[3][0] !== {32'h4000_0000, 32'h3F80_0000}) ok = 1'b0;
      if (mem[3][1] !== {32'h4100_0000, 32'h4080_0000}) ok = 1'b0;
      if (mem[3][2] !== {32'hFFFF_FFFF, 32'h4180_0000}) ok = 1'b0;
      for (int g = 3; g < ELEMS; g++)
        if (mem[3][g] !== 64'hCAFE_BABE_1234_5678) ok = 1'b0;
      check("SFU lane: vta=1 partial granule writes computed half + agnostic ones", ok);
    end

    // Directed test D: elems=0 vta=1 completes without writes; elems=0 vta=0
    // copies the entire old vd.
    begin
      logic ok;
      ok = 1'b1;
      for (int g = 0; g < ELEMS; g++) begin
        mem[2][g] = {32'hB000_0000 + 32'(g), 32'h6000_0000 + 32'(g)};
        mem[3][g] = 64'h1111_2222_3333_4444;
      end
      launch_wait(SFU_SILU, 0, 1'b1);
      for (int g = 0; g < ELEMS; g++)
        if (mem[3][g] !== 64'h1111_2222_3333_4444) ok = 1'b0;
      check("SFU lane: elems=0 vta=1 completes without writes", ok && last_cycles <= 3);
      launch_wait(SFU_SILU, 0, 1'b0);
      ok = 1'b1;
      for (int g = 0; g < ELEMS; g++)
        if (mem[3][g] !== mem[2][g]) ok = 1'b0;
      check("SFU lane: elems=0 vta=0 copies old vd completely", ok);
    end

    // Directed test E: masked RCP with prestart, vma=0, vta=0.
    // elems=8, vstart=2, mask bits set at 0,1,2,3,5,7 and all tail bits;
    // bits 4 and 6 clear.
    begin
      logic ok;
      logic [2*ELEMS-1:0] mb;
      int unsigned e, g;
      logic [31:0] want;
      ok = 1'b1;
      mb = '0;
      for (e = 0; e < 2*ELEMS; e++)
        mb[e] = (e == 0) || (e == 1) || (e == 2) || (e == 3) ||
                (e == 5) || (e == 7) || (e >= 8);
      for (g = 0; g < ELEMS; g++) begin
        mem[1][g] = {fp32_pow2(1'b0, (g % 8) - 3), fp32_pow2(1'b0, (g % 8) - 4)};
        mem[2][g] = {32'hA100_0000 + 32'(g), 32'hA000_0000 + 32'(g)};
        mem[3][g] = 64'hCAFE_BABE_1234_5678;
      end
      launch_policy_wait(SFU_RCP, 8, 1'b0, 1'b0, 2, mb);
      for (g = 0; g < ELEMS; g++) begin
        for (int h = 0; h < 2; h++) begin
          e = 2*g + h;
          if ((e >= 2) && (e < 8) && mb[e])
            want = fp32_pow2(1'b0, -(((g % 8) - 4) + h));
          else
            want = mem[2][g][32*h +: 32];
          if (mem[3][g][32*h +: 32] !== want) begin
            ok = 1'b0;
            if (errors < 8)
              $display("  masked-vma0 elem %0d got %08h want %08h", e,
                       mem[3][g][32*h +: 32], want);
          end
        end
      end
      check("SFU lane: masked vma=0/vta=0 preserves prestart, holes and tail", ok);
    end

    // Directed test F: masked RCP with vma=1 and vta=1: inactive body and
    // tail slots become agnostic ones; only granules 0..2 are written.
    begin
      logic ok;
      logic [2*ELEMS-1:0] mb;
      int unsigned e, g;
      logic [31:0] want;
      ok = 1'b1;
      mb = '0;
      mb[0] = 1'b1;
      mb[2] = 1'b1;
      for (g = 0; g < ELEMS; g++) begin
        mem[1][g] = {fp32_pow2(1'b0, (g % 8) - 3), fp32_pow2(1'b0, (g % 8) - 4)};
        mem[2][g] = {32'hB100_0000 + 32'(g), 32'hB000_0000 + 32'(g)};
        mem[3][g] = 64'hCAFE_BABE_1234_5678;
      end
      launch_policy_wait(SFU_RCP, 5, 1'b1, 1'b1, 0, mb);
      for (g = 0; g < 3; g++) begin
        for (int h = 0; h < 2; h++) begin
          e = 2*g + h;
          if ((e < 5) && mb[e])
            want = fp32_pow2(1'b0, -(((g % 8) - 4) + h));
          else
            want = 32'hFFFF_FFFF;
          if (mem[3][g][32*h +: 32] !== want) begin
            ok = 1'b0;
            if (errors < 8)
              $display("  masked-vma1 elem %0d got %08h want %08h", e,
                       mem[3][g][32*h +: 32], want);
          end
        end
      end
      for (g = 3; g < ELEMS; g++)
        if (mem[3][g] !== 64'hCAFE_BABE_1234_5678) ok = 1'b0;
      check("SFU lane: masked vma=1/vta=1 writes agnostic ones and skips tail granules", ok);
    end

    $display("SFU lane: vectors=%0d checks=%0d errors=%0d (bound=%0d exact=%0d flags=%0d)",
             SFU_NVEC, checks, errors, bad_bound, bad_exact, bad_flags);
    if (errors != 0) $fatal(1, "tb_sxrv_sfu_lane: %0d failure(s)", errors);
    $finish;
  end
endmodule
`endif // TB_SXRV_SFU_LANE_SV
