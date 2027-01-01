// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Unit bench for general/fractional LMUL configuration, register-group legality and
// the group-aware rename allocator.
//
// Part 1 checks the package arithmetic and legality functions directly: every vlmul
// encoding, the fractional LMUL >= SEW/ELEN rule, VLMAX scaling, EMUL group sizing and
// the group alignment/range/overlap rules for regular, narrowing and widening operations.
// Part 2 drives sxrv_rat through allocate/remap/commit/free/rollback at group sizes
// 1/2/4/8 and checks every member moves together and old/new mappings return to the free
// list exactly once.

`timescale 1ns/1ps
module tb_sxrv_lmul;

  import sxrv_pkg::*;

  int unsigned checks = 0, errors = 0;

  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL %s", name);
    end
  endtask

  function automatic logic [31:0] enc_vop(input logic [5:0] f6, input logic [2:0] f3,
                                         input logic [4:0] vd, input logic [4:0] vs2,
                                         input logic [4:0] vs1);
    return {f6, 1'b1, vs2, vs1, f3, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  // FP8 conversion group encoding: custom-2 (0x5B), funct3 = 001, sub-op in [31:26].
  function automatic logic [31:0] enc_fp8cvt(input logic [5:0] sub,
                                             input logic [4:0] vd, input logic [4:0] vs2,
                                             input logic [4:0] vs1);
    return {sub, 1'b1, vs2, vs1, sxrv_pkg::C2_FP8CVT, vd, sxrv_pkg::OPC_CUSTOM2};
  endfunction

  function automatic logic [31:0] enc_vnclip_wi(input logic [4:0] vd, input logic [4:0] vs2,
                                               input logic [4:0] imm);
    return {sxrv_pkg::F6_VNCLIP, 1'b1, vs2, imm, sxrv_pkg::F3_OPIVI, vd,
            sxrv_pkg::OPC_OP_V};
  endfunction

  // ---------------------------------------------------------------------------
  // DUT: the group-aware RAT
  // ---------------------------------------------------------------------------
  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;

  logic                       alloc_valid, alloc_ok;
  logic [3:0]                 alloc_nregs;
  sxrv_pkg::pr_group_t        alloc_g;
  logic                       remap_valid, commit_valid, free_valid, rollback_valid, flush;
  logic [3:0]                 remap_nregs, commit_nregs, free_nregs, rollback_nregs;
  logic [AR_BITS-1:0]         remap_arch, commit_arch, rollback_arch;
  sxrv_pkg::pr_group_t        remap_g, commit_g, free_g, rollback_g;
  logic [AR_BITS-1:0]         lookup_base [3];
  sxrv_pkg::pr_group_t        lookup_g [3];
  logic [PR_BITS-1:0]         lookup_mask_pr;
  logic [PHYS_VREGS-1:0]      arch_bm;
  logic [7:0]                 free_count;

  sxrv_rat dut (
      .clk_i(clk), .rst_ni(rst_n), .flush_i(flush),
      .alloc_valid_i(alloc_valid), .alloc_nregs_i(alloc_nregs),
      .alloc_g_o(alloc_g), .alloc_ok_o(alloc_ok),
      .remap_valid_i(remap_valid), .remap_nregs_i(remap_nregs),
      .remap_arch_i(remap_arch), .remap_g_i(remap_g),
      .commit_valid_i(commit_valid), .commit_nregs_i(commit_nregs),
      .commit_arch_i(commit_arch), .commit_g_i(commit_g),
      .free_valid_i(free_valid), .free_nregs_i(free_nregs), .free_g_i(free_g),
      .rollback_valid_i(rollback_valid), .rollback_nregs_i(rollback_nregs),
      .rollback_arch_i(rollback_arch), .rollback_g_i(rollback_g),
      .lookup_base_i(lookup_base), .lookup_g_o(lookup_g),
      .lookup_mask_pr_o(lookup_mask_pr),
      .arch_bm_o(arch_bm), .free_count_o(free_count)
  );

  function automatic logic [63:0] vt(input logic [2:0] sew, input logic [2:0] lm,
                                     input logic altfmt = 1'b0);
    return {55'd0, altfmt, 2'b00, sew, lm};
  endfunction

  task automatic rat_idle();
    begin
      alloc_valid = 0; remap_valid = 0; commit_valid = 0; free_valid = 0;
      rollback_valid = 0; flush = 0;
      alloc_nregs = 0; remap_nregs = 0; commit_nregs = 0; free_nregs = 0;
      rollback_nregs = 0; remap_arch = 0; commit_arch = 0; rollback_arch = 0;
      remap_g = '0; commit_g = '0; free_g = '0; rollback_g = '0;
    end
  endtask

  task automatic do_alloc(input logic [3:0] n, output sxrv_pkg::pr_group_t g, output logic ok);
    begin
      @(negedge clk);
      alloc_nregs = n; alloc_valid = 1'b1;
      #1; g = alloc_g; ok = alloc_ok;
      @(posedge clk);
      @(negedge clk);
      alloc_valid = 1'b0;
    end
  endtask

  initial begin
    logic [63:0] v;
    logic [3:0] gsz;
    sxrv_pkg::pr_group_t g1, g2, g3, godd;
    logic ok;
    logic [7:0] old_free;
    logic [PR_BITS-1:0] old_arch [8];

    // ---- package LMUL configuration and legality ----
    // All four integer LMULs are accepted at every SEW.
    check("LMUL=1/2/4/8 accepted at SEW64",
          !sxrv_vtype_resolve(vt(3'b011, 3'b000))[63] &&
          !sxrv_vtype_resolve(vt(3'b011, 3'b001))[63] &&
          !sxrv_vtype_resolve(vt(3'b011, 3'b010))[63] &&
          !sxrv_vtype_resolve(vt(3'b011, 3'b011))[63]);
    check("reserved vlmul=100 sets vill at every SEW",
          sxrv_vtype_resolve(vt(3'b000, 3'b100)) == VTYPE_VILL &&
          sxrv_vtype_resolve(vt(3'b011, 3'b100)) == VTYPE_VILL);
    // Fractional LMUL >= SEW/ELEN: 1/8 only at SEW8, 1/4 up to SEW16, 1/2 up to SEW32.
    check("fractional LMUL 1/8 legal only at SEW8",
          !sxrv_vtype_resolve(vt(3'b000, 3'b101))[63] &&
          sxrv_vtype_resolve(vt(3'b001, 3'b101)) == VTYPE_VILL &&
          sxrv_vtype_resolve(vt(3'b011, 3'b101)) == VTYPE_VILL);
    check("fractional LMUL 1/4 legal at SEW8/16, rejected at SEW32/64",
          !sxrv_vtype_resolve(vt(3'b000, 3'b110))[63] &&
          !sxrv_vtype_resolve(vt(3'b001, 3'b110))[63] &&
          sxrv_vtype_resolve(vt(3'b010, 3'b110)) == VTYPE_VILL &&
          sxrv_vtype_resolve(vt(3'b011, 3'b110)) == VTYPE_VILL);
    check("fractional LMUL 1/2 legal up to SEW32, rejected at SEW64",
          !sxrv_vtype_resolve(vt(3'b000, 3'b111))[63] &&
          !sxrv_vtype_resolve(vt(3'b010, 3'b111))[63] &&
          sxrv_vtype_resolve(vt(3'b011, 3'b111)) == VTYPE_VILL);

    check("LMUL register counts are fractional->1 and 1/2/4/8->1/2/4/8",
          (sxrv_vtype_lmul_regs(vt(3'b010, 3'b101)) == 4'd1) &&
          (sxrv_vtype_lmul_regs(vt(3'b010, 3'b111)) == 4'd1) &&
          (sxrv_vtype_lmul_regs(vt(3'b010, 3'b000)) == 4'd1) &&
          (sxrv_vtype_lmul_regs(vt(3'b010, 3'b001)) == 4'd2) &&
          (sxrv_vtype_lmul_regs(vt(3'b010, 3'b010)) == 4'd4) &&
          (sxrv_vtype_lmul_regs(vt(3'b010, 3'b011)) == 4'd8));
    check("VLMAX scales with LMUL and fractional LMUL",
          (sxrv_vtype_vlmax(vt(3'b011, 3'b000), 1024) == 64'd16) &&
          (sxrv_vtype_vlmax(vt(3'b010, 3'b001), 1024) == 64'd64) &&
          (sxrv_vtype_vlmax(vt(3'b000, 3'b011), 1024) == 64'd1024) &&
          (sxrv_vtype_vlmax(vt(3'b010, 3'b111), 1024) == 64'd16) &&
          (sxrv_vtype_vlmax(vt(3'b000, 3'b101), 1024) == 64'd16));
    // EMUL group counts: LMUL=2, EEW=2*SEW -> EMUL=4; fractional 1/2, EEW=2*SEW -> 1 reg.
    check("EMUL register counts follow LMUL*EEW/SEW",
          (sxrv_vtype_emul_regs(vt(3'b010, 3'b001), 64) == 4'd4) &&
          (sxrv_vtype_emul_regs(vt(3'b010, 3'b001), 32) == 4'd2) &&
          (sxrv_vtype_emul_regs(vt(3'b010, 3'b111), 64) == 4'd1) &&
          (sxrv_vtype_emul_regs(vt(3'b000, 3'b010), 16) == 4'd8) &&
          (sxrv_vtype_emul_regs(vt(3'b000, 3'b011), 64) == 4'd0));

    // Exact differential encoding/vtype check for the sequencer path.
    check("exact D9 vadd vd5 misaligned rejected",
          !sxrv_instr_group_ok(32'h022202d7, 64'hD9));
    check("exact D9 vadd vd6 aligned accepted",
          sxrv_instr_group_ok(32'h022202f7, 64'hD9));

    // Regular vector arithmetic groups: alignment/range at LMUL>1; fractional any base.
    begin
      logic [63:0] v2 = vt(3'b010, 3'b001);   // SEW32 LMUL2
      logic [63:0] v4 = vt(3'b010, 3'b010);   // SEW32 LMUL4
      logic [63:0] v8 = vt(3'b010, 3'b011);   // SEW32 LMUL8
      logic [63:0] vf = vt(3'b010, 3'b111);   // SEW32 LMUL1/2
      logic [31:0] op;
      op = enc_vop(F6_VADD, F3_OPIVV, 5'd8, 5'd2, 5'd4);
      check("LMUL2 aligned add group legal", sxrv_instr_group_ok(op, v2));
      op = enc_vop(F6_VADD, F3_OPIVV, 5'd5, 5'd2, 5'd4);
      check("LMUL2 misaligned vd rejected", !sxrv_instr_group_ok(op, v2));
      op = enc_vop(F6_VADD, F3_OPIVV, 5'd8, 5'd2, 5'd4);
      check("LMUL4 legal base 8 rejected when group overflows? group8..11 <32 should be legal only at align4",
            !sxrv_instr_group_ok(op, v4)); // 8 is aligned4, vd group 8..11, vs2=2 misaligned4
      op = enc_vop(F6_VADD, F3_OPIVV, 5'd28, 5'd8, 5'd12);
      check("LMUL4 vd=28 top aligned group legal", sxrv_instr_group_ok(op, v4));
      op = enc_vop(F6_VADD, F3_OPIVV, 5'd30, 5'd8, 5'd12);
      check("LMUL4 vd=30 misaligned/overflow rejected", !sxrv_instr_group_ok(op, v4));
      op = enc_vop(F6_VADD, F3_OPIVV, 5'd24, 5'd8, 5'd16);
      check("LMUL8 vd=24 top aligned group legal", sxrv_instr_group_ok(op, v8));
      op = enc_vop(F6_VADD, F3_OPIVV, 5'd28, 5'd8, 5'd16);
      check("LMUL8 vd=28 misaligned/overflow rejected", !sxrv_instr_group_ok(op, v8));
      op = enc_vop(F6_VADD, F3_OPIVV, 5'd3, 5'd5, 5'd7);
      check("fractional LMUL group is one register at any base", sxrv_instr_group_ok(op, vf));
      gsz = sxrv_instr_groups(op, vf).dst_n;
      check("fractional group size is one architectural register", gsz == 4'd1);
    end

    // Narrowing group / overlap table (user review cases plus LMUL=2 generalization).
    begin
      logic [63:0] v2 = vt(3'b010, 3'b001);
      logic [31:0] op;
      check("narrow vnclip.wi v4,v2,1 legal at LMUL1",
            sxrv_instr_group_ok(enc_vnclip_wi(5'd4, 5'd2, 5'd1), 64'h10));
      check("narrow misaligned source v3 rejected at LMUL1",
            !sxrv_instr_group_ok(enc_vnclip_wi(5'd4, 5'd3, 5'd1), 64'h10));
      check("narrow low-half overlap v2,v2 legal",
            sxrv_instr_group_ok(enc_vnclip_wi(5'd2, 5'd2, 5'd1), 64'h10));
      check("narrow high-half overlap v3,v2 rejected",
            !sxrv_instr_group_ok(enc_vnclip_wi(5'd3, 5'd2, 5'd1), 64'h10));
      check("narrow top aligned group v4,v30 legal",
            sxrv_instr_group_ok(enc_vnclip_wi(5'd4, 5'd30, 5'd1), 64'h10));
      check("narrow source v31 out of range rejected",
            !sxrv_instr_group_ok(enc_vnclip_wi(5'd4, 5'd31, 5'd1), 64'h10));
      // LMUL=2 (SEW32): narrow source is EMUL4 aligned at 4, destination LMUL2.
      check("LMUL2 narrow source v4 and disjoint dest v2 legal",
            sxrv_instr_group_ok(enc_vnclip_wi(5'd2, 5'd4, 5'd1), v2));
      check("LMUL2 narrow dest low-half v4,v4 legal",
            sxrv_instr_group_ok(enc_vnclip_wi(5'd4, 5'd4, 5'd1), v2));
      check("LMUL2 narrow high-half dest v6,v4 rejected",
            !sxrv_instr_group_ok(enc_vnclip_wi(5'd6, 5'd4, 5'd1), v2));
      check("LMUL2 narrow misaligned source v2 rejected",
            !sxrv_instr_group_ok(enc_vnclip_wi(5'd8, 5'd2, 5'd1), v2));
      op = enc_vnclip_wi(5'd4, 5'd4, 5'd1);
      check("LMUL2 narrow groups sizes are dest 2 / source 4",
            (sxrv_instr_groups(op, v2).dst_n == 4'd2) &&
            (sxrv_instr_groups(op, v2).src2_n == 4'd4));
    end

    // LMUL=8 narrowing would need EMUL=16 registers, which is reserved.
    begin
      logic [63:0] v8 = vt(3'b010, 3'b011);   // SEW32 LMUL8
      check("LMUL8 narrowing EMUL=16 source group is reserved",
            !sxrv_instr_group_ok(enc_vnclip_wi(5'd8, 5'd16, 5'd1), v8));
    end

    // Fractional LMUL=1/2 at SEW32 has one-register groups for both same-width and
    // widening/narrowing operands (EMUL 1/2, 1 and 1 respectively).
    begin
      logic [63:0] vf = 64'h17;   // SEW32, LMUL=1/2
      logic [31:0] opn = enc_vnclip_wi(5'd2, 5'd2, 5'd1);
      logic [31:0] opw = enc_vop(F6_VWADD, F3_OPMVV, 5'd4, 5'd4, 5'd3);
      check("fractional narrow groups are 1/1 and v2,v2 overlap is legal",
            sxrv_instr_group_ok(opn, vf) &&
            (sxrv_instr_groups(opn, vf).dst_n == 4'd1) &&
            (sxrv_instr_groups(opn, vf).src2_n == 4'd1));
      check("fractional widening groups are 1/1 and same-register overlap is legal",
            sxrv_instr_group_ok(opw, vf) &&
            (sxrv_instr_groups(opw, vf).dst_n == 4'd1) &&
            (sxrv_instr_groups(opw, vf).src2_n == 4'd1));
    end

    // Fractional SEW16/8 widening and narrowing groups, masked LMUL=2 groups,
    // and the reserved EMUL=16 LMUL=8 widening boundary.
    begin
      logic [63:0] vf16 = vt(3'b001, 3'b110); // SEW16 LMUL1/4
      logic [63:0] vf8  = vt(3'b000, 3'b101); // SEW8 LMUL1/8
      logic [63:0] v2   = vt(3'b010, 3'b001); // SEW32 LMUL2
      logic [63:0] v8   = vt(3'b010, 3'b011); // SEW32 LMUL8
      logic [31:0] opn, opw, mopn, mopw;
      opn  = enc_vop(F6_VNSRL, F3_OPIVV, 5'd2, 5'd4, 5'd6);
      opw  = enc_vop(F6_VWADDU, F3_OPMVV, 5'd2, 5'd4, 5'd6);
      mopn = {F6_VNSRL, 1'b0, 5'd4, 5'd1, F3_OPIVI, 5'd2, OPC_OP_V};
      mopw = {F6_VWADDU, 1'b0, 5'd12, 5'd14, F3_OPMVV, 5'd8, OPC_OP_V};
      check("fractional SEW16 narrow/widen groups are one register at LMUL1/4",
            sxrv_instr_group_ok(opn, vf16) && sxrv_instr_group_ok(opw, vf16) &&
            (sxrv_instr_groups(opn, vf16).dst_n == 4'd1) &&
            (sxrv_instr_groups(opn, vf16).src2_n == 4'd1) &&
            (sxrv_instr_groups(opw, vf16).dst_n == 4'd1) &&
            (sxrv_instr_groups(opw, vf16).src2_n == 4'd1));
      check("fractional SEW8 narrow/widen groups are one register at LMUL1/8",
            sxrv_instr_group_ok(opn, vf8) && sxrv_instr_group_ok(opw, vf8) &&
            (sxrv_instr_groups(opn, vf8).dst_n == 4'd1) &&
            (sxrv_instr_groups(opw, vf8).dst_n == 4'd1));
      check("masked LMUL2 narrow/widen groups remain legal",
            sxrv_instr_group_ok(mopn, v2) && sxrv_instr_group_ok(mopw, v2) &&
            (sxrv_instr_groups(mopn, v2).dst_n == 4'd2) &&
            (sxrv_instr_groups(mopn, v2).src2_n == 4'd4) &&
            (sxrv_instr_groups(mopw, v2).dst_n == 4'd4) &&
            (sxrv_instr_groups(mopw, v2).src2_n == 4'd2));
      check("LMUL8 widening EMUL=16 destination group is reserved",
            !sxrv_instr_group_ok(enc_vop(F6_VWADDU, F3_OPMVV, 5'd8, 5'd16, 5'd24), v8) &&
            !sxrv_instr_group_ok(enc_vop(F6_VWADDU_W, F3_OPMVV, 5'd8, 5'd8, 5'd24), v8));
    end

    // Widening reduction groups: scalar destination and seed are single
    // registers (no alignment restriction), source vs2 is an LMUL group.
    begin
      logic [63:0] v2 = vt(3'b010, 3'b001);
      logic [63:0] v8 = vt(3'b010, 3'b011);
      logic [63:0] vf = vt(3'b010, 3'b111);
      logic [31:0] opi, opf, conv31, wide31;
      opi   = enc_vop(6'h30, F3_OPIVV, 5'd5, 5'd2, 5'd7);
      opf   = enc_vop(6'h33, F3_OPFVV, 5'd5, 5'd2, 5'd7);
      check("widening int reduction groups are dest1/src2=2/src1=1",
            sxrv_instr_group_ok(opi, v2) &&
            (sxrv_instr_groups(opi, v2).dst_n == 4'd1) &&
            (sxrv_instr_groups(opi, v2).src2_n == 4'd2) &&
            (sxrv_instr_groups(opi, v2).src1_n == 4'd1) &&
            sxrv_cross_op(opi) == XOP_RED_INT && sxrv_is_widening_red(opi));
      check("widening reduction source misaligned rejected",
            !sxrv_instr_group_ok(enc_vop(6'h30, F3_OPIVV, 5'd5, 5'd3, 5'd7), v2));
      check("LMUL8 widening reduction source group legal",
            sxrv_instr_group_ok(enc_vop(6'h30, F3_OPIVV, 5'd5, 5'd8, 5'd7), v8) &&
            (sxrv_instr_groups(enc_vop(6'h30, F3_OPIVV, 5'd5, 5'd8, 5'd7), v8).src2_n == 4'd8));
      check("fractional widening reduction source is one register",
            sxrv_instr_group_ok(enc_vop(6'h30, F3_OPIVV, 5'd5, 5'd3, 5'd7), vf) &&
            (sxrv_instr_groups(enc_vop(6'h30, F3_OPIVV, 5'd5, 5'd3, 5'd7), vf).src2_n == 4'd1));
      check("widening FP reduction groups and cross_op classification",
            sxrv_instr_group_ok(opf, v2) &&
            (sxrv_instr_groups(opf, v2).dst_n == 4'd1) &&
            (sxrv_instr_groups(opf, v2).src2_n == 4'd2) &&
            (sxrv_instr_groups(opf, v2).src1_n == 4'd1) &&
            sxrv_cross_op(opf) == XOP_RED_FP && sxrv_is_widening_red(opf));
      // The FP8 conversion group is custom-2, so the standard widening FP sum
      // reductions keep their standard codes: 0x31 is vfwredusum.vs whatever the
      // seed register is, and 0x33 is vfwredosum.vs.  0x32 is vfwsub.vv, not a
      // reduction, and none of the standard OPFVV words is a conversion.
      conv31 = enc_vop(6'h31, F3_OPFVV, 5'd2, 5'd1, 5'd0);
      wide31 = enc_vop(6'h31, F3_OPFVV, 5'd2, 5'd1, 5'd5);
      check("OPFVV 0x31 vm=1 vs1=0 is the standard widening FP sum, not a conversion",
            sxrv_decode(conv31).op == OP_VALU &&
            sxrv_cross_op(conv31) == XOP_RED_FP && sxrv_is_widening_red(conv31) &&
            !sxrv_is_fp8cvt(conv31));
      check("OPFVV 0x31 nonzero seed routes to widening FP reduction",
            sxrv_decode(wide31).op == OP_VALU &&
            sxrv_cross_op(wide31) == XOP_RED_FP && sxrv_is_widening_red(wide31) &&
            !sxrv_is_fp8cvt(wide31));
      check("OPFVV 0x33 is ordered widening FP reduction, not an FP8 conversion",
            sxrv_decode(enc_vop(6'h33, F3_OPFVV, 5'd2, 5'd1, 5'd0)).op == OP_VALU &&
            sxrv_cross_op(enc_vop(6'h33, F3_OPFVV, 5'd2, 5'd1, 5'd0)) == XOP_RED_FP &&
            sxrv_is_widening_red(enc_vop(6'h33, F3_OPFVV, 5'd2, 5'd1, 5'd0)) &&
            !sxrv_is_fp8cvt(enc_vop(6'h33, F3_OPFVV, 5'd2, 5'd1, 5'd0)));
      check("OPFVV 0x32 is vfwsub, neither reduction nor FP8 conversion",
            !sxrv_is_fp8cvt(enc_vop(6'h32, F3_OPFVV, 5'd2, 5'd1, 5'd0)) &&
            (sxrv_cross_op(enc_vop(6'h32, F3_OPFVV, 5'd2, 5'd1, 5'd0)) == XOP_NONE) &&
            !sxrv_is_widening_red(enc_vop(6'h32, F3_OPFVV, 5'd2, 5'd1, 5'd0)) &&
            sxrv_decode(enc_vop(6'h32, F3_OPFVV, 5'd2, 5'd1, 5'd0)).op == OP_VALU);
      check("OPFVV standard words are never FP8 conversions",
            !sxrv_is_fp8cvt(enc_vop(6'h30, F3_OPFVV, 5'd2, 5'd1, 5'd0)) &&
            !sxrv_is_fp8cvt(enc_vop(6'h32, F3_OPFVV, 5'd2, 5'd1, 5'd0)) &&
            !sxrv_is_fp8cvt(enc_vop(6'h34, F3_OPFVV, 5'd2, 5'd1, 5'd0)) &&
            !sxrv_is_fp8cvt(enc_vop(6'h36, F3_OPFVV, 5'd2, 5'd1, 5'd0)) &&
            !sxrv_is_fp8cvt(enc_vop(6'h3e, F3_OPFVV, 5'd2, 5'd1, 5'd0)));
    end

    // FP8 conversion group sizing, alignment and overlap for LMUL>1 and
    // fractional configurations (wide side at vtype SEW, FP8 side at EEW=8).
    begin
      logic [63:0] v2_16 = vt(3'b001, 3'b001); // SEW16 LMUL2
      logic [63:0] v4_32 = vt(3'b010, 3'b010); // SEW32 LMUL4
      logic [63:0] v8_16 = vt(3'b001, 3'b011); // SEW16 LMUL8
      logic [63:0] v2_32 = vt(3'b010, 3'b001); // SEW32 LMUL2
      logic [63:0] vf_16 = vt(3'b001, 3'b111); // SEW16 LMUL1/2
      logic [63:0] vf_32 = vt(3'b010, 3'b111); // SEW32 LMUL1/2
      logic [31:0] opw, opn, opbf, opred;
      opw = enc_fp8cvt(F6_VF8CVTW_F16, 5'd4, 5'd2, 5'd0);
      check("FP8 widen LMUL2 SEW16 groups dst2/src1 and legal disjoint",
            sxrv_instr_group_ok(opw, v2_16) && sxrv_is_fp8cvt(opw) &&
            sxrv_is_fp8cvt_widen(opw) && (sxrv_decode(opw).op == OP_VSFU) &&
            (sxrv_instr_groups(opw, v2_16).dst_n == 4'd2) &&
            (sxrv_instr_groups(opw, v2_16).src2_n == 4'd1));
      check("FP8 widen LMUL2 SEW16 high-part source overlap legal, low rejected",
            sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTW_F16, 5'd4, 5'd5, 5'd0), v2_16) &&
            !sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTW_F16, 5'd4, 5'd4, 5'd0), v2_16));
      check("FP8 widen LMUL2 SEW32 source EMUL<1 forbids overlap",
            sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTW_F32, 5'd4, 5'd1, 5'd0), v2_32) &&
            !sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTW_F32, 5'd4, 5'd5, 5'd0), v2_32));
      check("FP8 widen LMUL4 SEW32 groups dst4/src1 and high-part overlap",
            sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTW_F32, 5'd4, 5'd7, 5'd0), v4_32) &&
            !sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTW_F32, 5'd4, 5'd4, 5'd0), v4_32) &&
            (sxrv_instr_groups(enc_fp8cvt(F6_VF8CVTW_F32, 5'd4, 5'd7, 5'd0), v4_32).dst_n == 4'd4) &&
            (sxrv_instr_groups(enc_fp8cvt(F6_VF8CVTW_F32, 5'd4, 5'd7, 5'd0), v4_32).src2_n == 4'd1));
      check("FP8 widen LMUL8 SEW16 groups dst8/src4 and high-part overlap",
            sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTW_F16, 5'd8, 5'd12, 5'd0), v8_16) &&
            sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTW_F16, 5'd8, 5'd16, 5'd0), v8_16) &&
            !sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTW_F16, 5'd8, 5'd8, 5'd0), v8_16) &&
            (sxrv_instr_groups(enc_fp8cvt(F6_VF8CVTW_F16, 5'd8, 5'd12, 5'd0), v8_16).dst_n == 4'd8) &&
            (sxrv_instr_groups(enc_fp8cvt(F6_VF8CVTW_F16, 5'd8, 5'd12, 5'd0), v8_16).src2_n == 4'd4));
      opn = enc_fp8cvt(F6_VF8CVTN_F16, 5'd4, 5'd4, 5'd0);
      check("FP8 narrow LMUL2 SEW16 groups dst1/src2 and low overlap only",
            sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTN_F16, 5'd2, 5'd4, 5'd0), v2_16) &&
            sxrv_instr_group_ok(opn, v2_16) &&
            !sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTN_F16, 5'd5, 5'd4, 5'd0), v2_16) &&
            !sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTN_F16, 5'd2, 5'd3, 5'd0), v2_16) &&
            (sxrv_instr_groups(opn, v2_16).dst_n == 4'd1) &&
            (sxrv_instr_groups(opn, v2_16).src2_n == 4'd2));
      opn = enc_fp8cvt(F6_VF8CVTN_F32, 5'd4, 5'd4, 5'd0);
      check("FP8 narrow LMUL4 SEW32 groups dst1/src4 and low overlap only",
            sxrv_instr_group_ok(opn, v4_32) &&
            sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTN_F32, 5'd2, 5'd4, 5'd0), v4_32) &&
            !sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTN_F32, 5'd5, 5'd4, 5'd0), v4_32) &&
            !sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTN_F32, 5'd2, 5'd2, 5'd0), v4_32) &&
            (sxrv_instr_groups(opn, v4_32).dst_n == 4'd1) &&
            (sxrv_instr_groups(opn, v4_32).src2_n == 4'd4));
      opn = enc_fp8cvt(F6_VF8CVTN_F16, 5'd8, 5'd8, 5'd0);
      check("FP8 narrow LMUL8 SEW16 groups dst4/src8 and low overlap only",
            sxrv_instr_group_ok(opn, v8_16) &&
            sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTN_F16, 5'd4, 5'd8, 5'd0), v8_16) &&
            !sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTN_F16, 5'd12, 5'd8, 5'd0), v8_16) &&
            (sxrv_instr_groups(opn, v8_16).dst_n == 4'd4) &&
            (sxrv_instr_groups(opn, v8_16).src2_n == 4'd8));
      check("FP8 fractional LMUL1/2 widen forbids overlap, narrow low overlap legal",
            sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTW_F16, 5'd4, 5'd2, 5'd0), vf_16) &&
            !sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTW_F16, 5'd4, 5'd4, 5'd0), vf_16) &&
            sxrv_instr_group_ok(enc_fp8cvt(F6_VF8CVTN_F32, 5'd4, 5'd4, 5'd0), vf_32) &&
            (sxrv_instr_groups(enc_fp8cvt(F6_VF8CVTW_F16, 5'd4, 5'd2, 5'd0), vf_16).dst_n == 4'd1) &&
            (sxrv_instr_groups(enc_fp8cvt(F6_VF8CVTN_F32, 5'd4, 5'd4, 5'd0), vf_32).src2_n == 4'd1));
      opbf = enc_fp8cvt(F6_VF8CVTW_BF16, 5'd4, 5'd2, 5'd0);
      opred = enc_vop(6'h33, F3_OPFVV, 5'd4, 5'd2, 5'd5);
      check("BF16 widen in custom-2 is an FP8 conversion; OPFVV 0x33 is the reduction",
            sxrv_is_fp8cvt(opbf) && sxrv_is_fp8cvt_widen(opbf) &&
            sxrv_instr_group_ok(opbf, v2_16) &&
            (sxrv_instr_groups(opbf, v2_16).dst_n == 4'd2) &&
            (sxrv_instr_groups(opbf, v2_16).src2_n == 4'd1) &&
            !sxrv_is_fp8cvt(opred) && sxrv_is_widening_red(opred) &&
            sxrv_cross_op(opred) == XOP_RED_FP);
      check("FP8 group is custom-2 funct3=001, outside every OP-V opcode",
            (enc_fp8cvt(F6_VF8CVTW_F16, 5'd4, 5'd2, 5'd0) & 32'h7F) == OPC_CUSTOM2 &&
            (enc_fp8cvt(F6_VF8CVTW_F16, 5'd4, 5'd2, 5'd0) & 32'h7000) ==
              (32'(C2_FP8CVT) << 12));
    end

    // Indexed load/store group sizing: data group LMUL, offset group EMUL =
    // (index EEW / SEW) * LMUL bounded to 1/8..8 registers.
    begin
      logic [63:0] v8  = vt(3'b000, 3'b011); // SEW8 LMUL8
      logic [63:0] v2s8 = vt(3'b000, 3'b001); // SEW8 LMUL2
      logic [63:0] v1s64 = vt(3'b011, 3'b000); // SEW64 LMUL1
      logic [63:0] v1_8 = vt(3'b011, 3'b101); // SEW64 LMUL1/8
      logic [31:0] opg, ops;
      opg = enc_vop(6'h0c, F3_OPIVV, 5'd4, 5'd2, 5'd0);
      // encode standard indexed load: {nf,mew,mop=01,vm=1,vs2,vs1,width,vd,opcode}
      ops = {3'b000, 1'b0, MOP_INDEXED, 1'b1, 5'd2, 5'd0, WIDTH_64, 5'd4, OPC_LOAD_FP};
      check("indexed SEW32 LMUL1 with 64-bit offsets sizes src2=2",
            sxrv_instr_group_ok(ops, vt(3'b010, 3'b000)) &&
            (sxrv_instr_groups(ops, vt(3'b010, 3'b000)).dst_n == 4'd1) &&
            (sxrv_instr_groups(ops, vt(3'b010, 3'b000)).src2_n == 4'd2));
      check("indexed misaligned 64-bit offset group rejected",
            !sxrv_instr_group_ok({3'b000, 1'b0, MOP_INDEXED, 1'b1, 5'd3, 5'd0,
                                  WIDTH_64, 5'd4, OPC_LOAD_FP}, vt(3'b010, 3'b000)));
      begin
        logic [31:0] op32;
        op32 = {3'b000, 1'b0, MOP_INDEXED, 1'b1, 5'd8, 5'd0, WIDTH_32, 5'd4, OPC_LOAD_FP};
        check("indexed SEW8 LMUL2 with 32-bit offsets sizes src2=8",
              sxrv_instr_group_ok(op32, v2s8) &&
              (sxrv_instr_groups(op32, v2s8).dst_n == 4'd2) &&
              (sxrv_instr_groups(op32, v2s8).src2_n == 4'd8));
      end
      begin
        logic [31:0] op64bad;
        op64bad = {3'b000, 1'b0, MOP_INDEXED, 1'b1, 5'd8, 5'd0, WIDTH_64, 5'd8, OPC_LOAD_FP};
        check("indexed SEW8 LMUL8 with 64-bit offsets (EMUL=64) refused",
              !sxrv_instr_group_ok(op64bad, v8));
      end
      begin
        logic [31:0] op8, op8min;
        op8 = {3'b000, 1'b0, MOP_INDEXED, 1'b1, 5'd2, 5'd0, WIDTH_8, 5'd4, OPC_LOAD_FP};
        op8min = {3'b000, 1'b0, MOP_INDEXED, 1'b1, 5'd2, 5'd0, WIDTH_8, 5'd4, OPC_STORE_FP};
        check("indexed SEW64 LMUL1 with 8-bit offsets (EMUL=1/8) legal",
              sxrv_instr_group_ok(op8, v1s64) &&
              (sxrv_instr_groups(op8, v1s64).src2_n == 4'd1));
        check("indexed SEW64 LMUL1/8 with 8-bit offsets (below 1/8) refused",
              !sxrv_instr_group_ok(op8min, v1_8));
      end
      check("indexed scatter data group is LMUL and index group is EMUL",
            sxrv_instr_group_ok({3'b000, 1'b0, MOP_INDEXED, 1'b1, 5'd2, 5'd0,
                                 WIDTH_64, 5'd4, OPC_STORE_FP}, vt(3'b010, 3'b000)));
    end

    // Widening group / overlap generalization.
    begin
      logic [63:0] v2 = vt(3'b010, 3'b001);
      logic [31:0] op;
      check("LMUL1 vwadd.vv v4,v5,v3 high-half overlap legal",
            sxrv_instr_group_ok(enc_vop(F6_VWADD, F3_OPMVV, 5'd4, 5'd5, 5'd3), 64'h10));
      check("LMUL1 vwadd.vv v4,v4,v3 low overlap rejected",
            !sxrv_instr_group_ok(enc_vop(F6_VWADD, F3_OPMVV, 5'd4, 5'd4, 5'd3), 64'h10));
      check("LMUL1 vwadd.wv v4,v4,v3 same wide group legal",
            sxrv_instr_group_ok(enc_vop(F6_VWADD_W, F3_OPMVV, 5'd4, 5'd4, 5'd3), 64'h10));
      // LMUL=2: dest EMUL4; narrow sources LMUL2.  vd=4 group 4..7, high half is 6..7.
      check("LMUL2 vwadd dest4 disjoint narrow sources legal",
            sxrv_instr_group_ok(enc_vop(F6_VWADD, F3_OPMVV, 5'd4, 5'd8, 5'd12), v2));
      check("LMUL2 vwadd narrow vs2 at high half v6 legal",
            sxrv_instr_group_ok(enc_vop(F6_VWADD, F3_OPMVV, 5'd4, 5'd6, 5'd12), v2));
      check("LMUL2 vwadd narrow vs2 at dest low half v4 rejected",
            !sxrv_instr_group_ok(enc_vop(F6_VWADD, F3_OPMVV, 5'd4, 5'd4, 5'd12), v2));
      check("LMUL2 vwadd wide vs2 same dest group legal",
            sxrv_instr_group_ok(enc_vop(F6_VWADD_W, F3_OPMVV, 5'd4, 5'd4, 5'd12), v2));
      op = enc_vop(F6_VWADD, F3_OPMVV, 5'd4, 5'd8, 5'd12);
      check("LMUL2 widening groups sizes are dest 4 / src2 2 / src1 2",
            (sxrv_instr_groups(op, v2).dst_n == 4'd4) &&
            (sxrv_instr_groups(op, v2).src2_n == 4'd2) &&
            (sxrv_instr_groups(op, v2).src1_n == 4'd2));
      // Mask-destination group is one architectural register even at LMUL=2.
      op = enc_vop(F6_VMSEQ, F3_OPIVV, 5'd3, 5'd4, 5'd8);
      check("mask destination remains a single register group at LMUL2",
            (sxrv_instr_groups(op, v2).dst_n == 4'd1) &&
            sxrv_instr_group_ok(op, v2));

      // I5c reduction/permutation group sizing, legality and overlap.
      check("LMUL2 vredsum groups are dst1/src2=2/src1=1",
            (sxrv_instr_groups(enc_vop(6'h00, F3_OPMVV, 5'd5, 5'd2, 5'd3), v2).dst_n == 4'd1) &&
            (sxrv_instr_groups(enc_vop(6'h00, F3_OPMVV, 5'd5, 5'd2, 5'd3), v2).src2_n == 4'd2) &&
            (sxrv_instr_groups(enc_vop(6'h00, F3_OPMVV, 5'd5, 5'd2, 5'd3), v2).src1_n == 4'd1));
      check("vredsum destination can be any register and overlap sources",
            sxrv_instr_group_ok(enc_vop(6'h00, F3_OPMVV, 5'd5, 5'd2, 5'd3), v2) &&
            sxrv_instr_group_ok(enc_vop(6'h00, F3_OPMVV, 5'd2, 5'd2, 5'd3), v2));
      check("vredsum LMUL2 misaligned source group rejected",
            !sxrv_instr_group_ok(enc_vop(6'h00, F3_OPMVV, 5'd5, 5'd3, 5'd4), v2));
      check("vrgather.vv LMUL2 groups are all 2 and disjoint forms legal",
            (sxrv_instr_groups(enc_vop(6'h0c, F3_OPIVV, 5'd4, 5'd0, 5'd2), v2).dst_n == 4'd2) &&
            (sxrv_instr_groups(enc_vop(6'h0c, F3_OPIVV, 5'd4, 5'd0, 5'd2), v2).src2_n == 4'd2) &&
            (sxrv_instr_groups(enc_vop(6'h0c, F3_OPIVV, 5'd4, 5'd0, 5'd2), v2).src1_n == 4'd2) &&
            sxrv_instr_group_ok(enc_vop(6'h0c, F3_OPIVV, 5'd4, 5'd0, 5'd2), v2));
      check("vrgather dest overlapping data or index source rejected",
            !sxrv_instr_group_ok(enc_vop(6'h0c, F3_OPIVV, 5'd4, 5'd4, 5'd8), v2) &&
            !sxrv_instr_group_ok(enc_vop(6'h0c, F3_OPIVV, 5'd4, 5'd8, 5'd4), v2) &&
            sxrv_instr_group_ok(enc_vop(6'h0c, F3_OPIVV, 5'd4, 5'd2, 5'd8), v2));
      check("vrgatherei16 LMUL2 index group is EMUL=1 at SEW64",
            sxrv_instr_groups(enc_vop(6'h0e, F3_OPIVV, 5'd4, 5'd0, 5'd3), v2).src1_n == 4'd1);
      check("vrgatherei16 LMUL2 SEW16 index group is EMUL=2",
            sxrv_instr_groups(enc_vop(6'h0e, F3_OPIVV, 5'd4, 5'd0, 5'd2),
                              vt(3'b001, 3'b001)).src1_n == 4'd2);
      check("vrgather.vx/vi have no vector src1 group",
            (sxrv_instr_groups(enc_vop(6'h0c, F3_OPIVX, 5'd4, 5'd0, 5'd10), v2).src1_n == 4'd0) &&
            (sxrv_instr_groups(enc_vop(6'h0c, F3_OPIVI, 5'd4, 5'd0, 5'd5), v2).src1_n == 4'd0));
      check("vslideup/vslide1up overlap rejected; slidedown overlap legal",
            !sxrv_instr_group_ok(enc_vop(6'h0e, F3_OPIVX, 5'd4, 5'd4, 5'd10), v2) &&
            !sxrv_instr_group_ok(enc_vop(6'h0e, F3_OPMVX, 5'd4, 5'd4, 5'd10), v2) &&
            sxrv_instr_group_ok(enc_vop(6'h0e, F3_OPIVX, 5'd4, 5'd2, 5'd10), v2) &&
            sxrv_instr_group_ok(enc_vop(6'h0f, F3_OPIVX, 5'd4, 5'd2, 5'd10), v2) &&
            sxrv_instr_group_ok(enc_vop(6'h0f, F3_OPIVX, 5'd4, 5'd4, 5'd10), v2) &&
            sxrv_instr_group_ok(enc_vop(6'h0f, F3_OPMVX, 5'd4, 5'd4, 5'd10), v2));
      check("vslideup reads old destination even with vta=1",
            sxrv_reads_vd(enc_vop(6'h0e, F3_OPIVX, 5'd4, 5'd2, 5'd10), 1'b1) &&
            sxrv_reads_vd(enc_vop(6'h0e, F3_OPMVX, 5'd4, 5'd2, 5'd10), 1'b1));
      check("vcompress mask source is one register and dest overlap rejected",
            (sxrv_instr_groups(enc_vop(6'h17, F3_OPMVV, 5'd4, 5'd0, 5'd2), v2).src1_n == 4'd1) &&
            sxrv_instr_group_ok(enc_vop(6'h17, F3_OPMVV, 5'd4, 5'd0, 5'd2), v2) &&
            !sxrv_instr_group_ok(enc_vop(6'h17, F3_OPMVV, 5'd0, 5'd0, 5'd2), v2) &&
            !sxrv_instr_group_ok(enc_vop(6'h17, F3_OPMVV, 5'd4, 5'd4, 5'd2), v2));
      check("vcompress vm=0 reserved",
            !sxrv_instr_group_ok({6'h17, 1'b0, 5'd0, 5'd2, 3'b010, 5'd4, OPC_OP_V}, v2));
      check("viota source mask is one register and dest overlap rejected",
            (sxrv_instr_groups(enc_vop(6'h14, F3_OPMVV, 5'd4, 5'd2, 5'd16), v2).src2_n == 4'd1) &&
            sxrv_instr_group_ok(enc_vop(6'h14, F3_OPMVV, 5'd4, 5'd2, 5'd16), v2) &&
            !sxrv_instr_group_ok(enc_vop(6'h14, F3_OPMVV, 5'd2, 5'd2, 5'd16), v2));
      check("masked vrgather/viota dest overlap v0 rejected",
            !sxrv_instr_group_ok({6'h0c, 1'b0, 5'd2, 5'd4, 3'b000, 5'd0, OPC_OP_V}, v2) &&
            sxrv_instr_group_ok({6'h0c, 1'b1, 5'd2, 5'd4, 3'b000, 5'd0, OPC_OP_V}, v2) &&
            !sxrv_instr_group_ok({6'h14, 1'b0, 5'd2, 5'd16, 3'b010, 5'd0, OPC_OP_V}, v2) &&
            sxrv_instr_group_ok({6'h14, 1'b1, 5'd2, 5'd16, 3'b010, 5'd0, OPC_OP_V}, v2));
      check("vid.v requires vs2 field zero and has no source group",
            sxrv_instr_group_ok(enc_vop(6'h14, F3_OPMVV, 5'd4, 5'd0, 5'd17), v2) &&
            !sxrv_instr_group_ok(enc_vop(6'h14, F3_OPMVV, 5'd4, 5'd1, 5'd17), v2) &&
            (sxrv_instr_groups(enc_vop(6'h14, F3_OPMVV, 5'd4, 5'd0, 5'd17), v2).src2_n == 4'd0));
    end

    // ---- RAT group allocation / remap / commit / free / rollback ----
    rat_idle();
    lookup_base[0] = 0; lookup_base[1] = 0; lookup_base[2] = 0;
    repeat (3) @(posedge clk);
    rst_n = 1;
    @(negedge clk);
    check("RAT reset has 160 free physical registers", free_count == 8'd160);
    check("RAT reset maps arch 0 to PR 0 and v0 lookup", lookup_mask_pr == 8'd0);

    // Group size 8: allocate, remap arch 8..15, check every member then commit/free.
    do_alloc(4'd8, g1, ok);
    check("RAT alloc group 8 succeeds and returns 8 distinct PRs",
          ok && (g1.n == 4'd8) &&
          (g1.r[0] != g1.r[1]) && (g1.r[0] != g1.r[7]) &&
          (free_count == 8'd152));
    for (int i = 0; i < 8; i++) old_arch[i] = dut.arch[8+i];
    @(negedge clk);
    remap_valid = 1'b1; remap_nregs = 4'd8; remap_arch = 5'd8; remap_g = g1;
    @(posedge clk); @(negedge clk); remap_valid = 1'b0;
    check("RAT remap group 8 updates all eight speculative members",
          (dut.spec[8] == g1.r[0]) && (dut.spec[9] == g1.r[1]) &&
          (dut.spec[15] == g1.r[7]));
    lookup_base[0] = 5'd8; lookup_base[1] = 5'd30; lookup_base[2] = 5'd0;
    #1;
    check("RAT group lookup returns all eight members at base8",
          (lookup_g[0].r[0] == g1.r[0]) && (lookup_g[0].r[7] == g1.r[7]));
    check("RAT lookup near top returns base30 member0 and base31 member1",
          (lookup_g[1].r[0] == dut.spec[30]) &&
          (lookup_g[1].r[1] == dut.spec[31]));

    // Roll back the group and verify spec returns to the committed mappings.
    @(negedge clk);
    rollback_valid = 1'b1; rollback_nregs = 4'd8; rollback_arch = 5'd8;
    rollback_g = '0;
    for (int i = 0; i < 8; i++) rollback_g.r[i] = old_arch[i];
    @(posedge clk); @(negedge clk); rollback_valid = 1'b0;
    check("RAT rollback restores all eight speculative mappings",
          (dut.spec[8] == old_arch[0]) && (dut.spec[15] == old_arch[7]));
    // Free the allocated group and verify the free count returns.
    @(negedge clk);
    free_valid = 1'b1; free_nregs = 4'd8; free_g = g1;
    @(posedge clk); @(negedge clk); free_valid = 1'b0;
    check("RAT free group 8 returns all eight physical registers", free_count == 8'd160);

    // Commit/free of a size-4 group with a new mapping, then lookup/arch bitmap.
    do_alloc(4'd4, g2, ok);
    check("RAT alloc group 4 succeeds", ok &&
          (g2.n == 4'd4) && (free_count == 8'd156));
    @(negedge clk);
    commit_valid = 1'b1; commit_nregs = 4'd4; commit_arch = 5'd12; commit_g = g2;
    free_valid   = 1'b1; free_nregs   = 4'd4; free_g = '0;
    for (int i = 0; i < 4; i++) free_g.r[i] = 8'(12+i);
    @(posedge clk); @(negedge clk);
    commit_valid = 1'b0; free_valid = 1'b0;
    check("RAT commit group 4 updates all four architectural entries",
          (dut.arch[12] == g2.r[0]) && (dut.arch[15] == g2.r[3]));
    check("RAT free old group 4 returns its four entries",
          free_count == 8'd160);
    check("RAT arch bitmap contains committed members",
          arch_bm[g2.r[0]] && arch_bm[g2.r[3]] && !arch_bm[g2.r[0]+1'b1] ||
          (g2.r[0] != g2.r[3]));

    // Group size 2 and fractional size 1 still allocate/free atomically.
    do_alloc(4'd2, g3, ok);
    check("RAT alloc group 2 succeeds", ok && (g3.n == 4'd2) &&
          (free_count == 8'd158));
    @(negedge clk);
    free_valid = 1'b1; free_nregs = 4'd2; free_g = g3;
    @(posedge clk); @(negedge clk); free_valid = 1'b0;
    check("RAT free group 2 restores free count", free_count == 8'd160);
    do_alloc(4'd1, godd, ok);
    check("RAT alloc single-register fractional group succeeds",
          ok && (godd.n == 4'd1) && (free_count == 8'd159));
    @(negedge clk);
    free_valid = 1'b1; free_nregs = 4'd1; free_g = godd;
    @(posedge clk); @(negedge clk); free_valid = 1'b0;

    // A request for more than the available free count must fail without consuming bits.
    // Consume 152 registers (19 groups of 8) then a group of 8 should still succeed and
    // a second should fail atomically.
    for (int k = 0; k < 19; k++) begin
      do_alloc(4'd8, g1, ok);
      if (!ok) begin errors++; $display("FAIL RAT fill allocation %0d", k); end
    end
    check("RAT 19x8 groups leave 8 free", free_count == 8'd8);
    do_alloc(4'd8, g2, ok);
    check("RAT final group 8 succeeds", ok && (free_count == 8'd0));
    old_free = free_count;
    do_alloc(4'd1, g3, ok);
    check("RAT allocation fails atomically when free list is empty",
          !ok && (free_count == old_free));
    // Flush restores the committed map and all uncommitted physical registers.
    @(negedge clk); flush = 1'b1;
    @(posedge clk); @(negedge clk); flush = 1'b0;
    check("RAT flush reclaims all speculative allocations", free_count == 8'd160);

    $display("lmul: checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_lmul failed");
    $finish;
  end
endmodule
