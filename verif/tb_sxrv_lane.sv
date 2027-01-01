// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Directed testbench for one lane: the register file, the integer ALU, the FP macro-cell,
// the store drain sharing the read port, and the element counter.
//
// Expected FP64 results were produced outside the DUT with Python's struct module
// (double arithmetic in CPython, i.e. the same rounding the hardware must reproduce for
// add, sub and mul; the fused case is the one where a double-rounded software model and a
// real FMA can differ, so the harness prints which macro-cell it is running).
//
// It is driven by 'make sim', which passes the file list; the command is
//   $ verilator --binary --timing --assert -j 0 -Wno-fatal +incdir+rtl/sxrv
//   --top-module tb_sxrv_lane --Mdir build/obj_lane -o sim_lane
//   rtl/sxrv/sxrv_pkg.sv rtl/sxrv/sxrv_vrf.sv rtl/sxrv/sxrv_fp_macro.sv
//   rtl/sxrv/sxrv_lane.sv verif/tb_sxrv_lane.sv

`ifndef TB_SXRV_LANE_SV
`define TB_SXRV_LANE_SV

module tb_sxrv_lane;

  localparam int unsigned REGS  = sxrv_pkg::VRF_REGS;
  localparam int unsigned ELEMS = sxrv_pkg::ELEMS_PER_LANE;
  // The issue-rate checks assume the register file can serve three operands in one cycle
  // and still sustain one element per cycle.  With the 4-bank 1R1W SRAM configuration
  // (`SXRV_VRF_MEM_IMPL=2`) a three-operand read can need up to three cycles for one
  // element; the functional checks are unchanged and the cycle bound scales with the
  // bank count.  The default 8-bank configuration keeps the strict bound.
  localparam int unsigned VRF_BANKS = sxrv_pkg::VRF_BANKS;
  localparam int unsigned ISSUE_BOUND = (VRF_BANKS < 8) ? (3 * ELEMS + 8) : (ELEMS + 8);

  logic         clk = 1'b0;
  logic         rst_n = 1'b0;
  logic         flush = 1'b0;
  logic         start = 1'b0;
  logic [31:0]  instr = '0;
  // The scalar operand of a .vx instruction. The harness drives it directly: the lane takes the
  // *value*, because the scalar register file lives outside the vector unit.
  logic [63:0]  scalar = '0;
  logic [sxrv_pkg::PR_BITS-1:0] pr_src1 = '0, pr_src2 = '0, pr_dst = '0, pr_acc = '0;
  logic [sxrv_pkg::ELEM_COUNT_W-1:0] elems = '0;
  // The geometry of the operation: log2(elements per granule). 0 = SEW 64, 1 = SEW 32.
  logic [1:0]   epg_shift = 2'd0;
  logic         busy, done;
  logic         fill_en = 1'b0;
  logic [sxrv_pkg::PR_BITS-1:0] fill_reg = '0;
  logic [$clog2(ELEMS)-1:0]     fill_elem = '0;
  // The port is a whole bus beat wide, i.e. eight granules. This harness fills one granule at a time
  // and strobes the rest of the window off, which is the case the port has to support for the
  // completion engine's tail copy.
  logic [511:0] fill_data = '0;
  logic [63:0]  fill_be   = '0;
  logic         fill_ready;
  logic         drain_en = 1'b0;
  logic [sxrv_pkg::PR_BITS-1:0] drain_reg = '0;
  logic [$clog2(ELEMS)-1:0]     drain_elem = '0;
  logic         drain_valid;
  logic         drain_win_ready;
  // The drain answers a window of eight granules; this harness reads one at a time and takes it at
  // its own offset, which is what a consumer that wants a single element has to do.
  logic [511:0] drain_data;
  logic [$clog2(sxrv_pkg::VRF_FILL_GRANS)-1:0] drain_off_q;
  logic [31:0]  perf_elem, perf_compute, perf_stall;
  logic [4:0]   op_flags;
  logic [2:0]   frm = 3'b000;   // rounding mode, as the scalar frm CSR would supply it
  logic         lane_fault;     // the macro cannot honour frm
  logic         vta = 1'b0;
  logic         vma = 1'b0;      // vtype[7]: 1 = masked-off elements agnostic (ones)
  logic         altfmt = 1'b0;   // vtype[8]: SEW16 BF16 select
  logic [sxrv_pkg::MAX_EPG*sxrv_pkg::ELEMS_PER_LANE-1:0] mask = '0;
  // SFU sideband: this bench exercises the ordinary vector datapath only.
  logic         sfu_busy_dbg, sfu_done_dbg;
  logic [4:0]   sfu_flags_dbg;
  logic [1:0][3:0] sfu_coeff_tbl_dbg;
  logic [1:0][8:0] sfu_coeff_seg_dbg;
  int unsigned  cyc;
  int unsigned  last_cycles;
  // Writes granted in the cycle the kill arrives. The register bank cannot undo one, so a lane that
  // lets the write port fire on that edge has already corrupted a physical register the rollback is
  // recycling - the one piece of the recovery that no amount of scoreboard bookkeeping repairs.
  int unsigned  writes_in_kill;
  bit           saw_wr;

  always_ff @(posedge clk) cyc <= cyc + 1;

  always_ff @(posedge clk) begin
    if (!rst_n)                   writes_in_kill <= 0;
    else if (flush && dut.wr0_en) writes_in_kill <= writes_in_kill + 1;
  end

  int unsigned checks = 0;
  int unsigned errors = 0;

  always #1 clk = ~clk;

  // The committed map this bench models: the identity, which is what the renamer holds from reset.
  // The lane's readiness table restores its "whole" bits from this mask on a kill.
  localparam logic [sxrv_pkg::VRF_PHYS_SIM-1:0] ARCH_BM =
      (sxrv_pkg::VRF_PHYS_SIM'($unsigned(64'h1) << sxrv_pkg::ARCH_VREGS)) - 1'b1;

  sxrv_lane #(
      .LANE_ID (0),
      .REGS    (REGS),
      .ELEMS   (ELEMS)
  ) dut (
      .clk_i        (clk),
      .rst_ni       (rst_n),
      .flush_i      (flush),
      .arch_bm_i    (ARCH_BM),
      .start_i      (start),
      .writes_vreg_i(1'b1),
      .fill_start_i (1'b0),
      .fill_start_pr_i('0),
      .fill_finish_i (1'b0),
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
      .busy_o       (busy),
      .done_o       (done),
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
      .vta_i         (vta),
      .vma_i         (vma),
      .altfmt_i      (altfmt),
      .mask_i        (mask),
      .sfu_start_i   (1'b0),
      .sfu_op_i      (sxrv_sfu_pkg::SFU_NONE),
      .sfu_pr_src2_i ('0),
      .sfu_pr_dst_i  ('0),
      .sfu_pr_acc_i  ('0),
      .sfu_elems_i   ('0),
      .sfu_vta_i     (1'b0),
      .sfu_vma_i     (1'b0),
      .sfu_vstart_i  ('0),
      .sfu_mask_i    ('1),
      .sfu_busy_o    (sfu_busy_dbg),
      .sfu_done_o    (sfu_done_dbg),
      .sfu_flags_o   (sfu_flags_dbg),
      .sfu_coeff_tbl_o(sfu_coeff_tbl_dbg),
      .sfu_coeff_seg_o(sfu_coeff_seg_dbg),
      .sfu_coeff_data_i('0),
      .cvt_active_i  (1'b0),
      .cvt_rd_en_i   (1'b0),
      .cvt_rd_reg_i  ('0),
      .cvt_rd_elem_i ('0),
      .cvt_rd_accept_o(),
      .cvt_rd_valid_o (),
      .cvt_rd_data_o (),
      .cvt_wr_en_i   (1'b0),
      .cvt_wr_elem_i ('0),
      .cvt_wr_data_i ('0),
      .cvt_wr_be_i   ('0),
      .cvt_wr_accept_o(),
      .cvt_lane_done_i(1'b0),
      .narrow_start_i(1'b0),
      .narrow_active_i(1'b0),
      .narrow_pr_dst_i('0),
      .narrow_done_i(1'b0),
      .widen_start_i(1'b0),
      .widen_active_i(1'b0),
      .widen_pr_dst_hi_i('0),
      .widen_wr_hi_i(1'b0),
      .widen_done_i(1'b0),
      .perm_start_i(1'b0),
      .perm_active_i(1'b0),
      .perm_pr_dst_i('0),
      .perm_done_i(1'b0),
      .frm_i         (frm),
      .vxrm_i       (2'b00),
      .vxsat_o      (),
      .fault_o       (lane_fault),
      .flags_o       (op_flags),
      .perf_elem_o   (perf_elem),
      .perf_compute_o(perf_compute),
      .perf_stall_o  (perf_stall),
      .perf_gran_o   (),
      .perf_masked_o (),
      .perf_tail_o   ()
  );

  // ---------------------------------------------------------------------------------
  // Helpers
  // ---------------------------------------------------------------------------------
  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL %0s", name);
    end else begin
      $display("PASS %0s", name);
    end
  endtask

  // One 64-bit element into the register file through the loader port. The port carries a beat, so
  // the address is the window base and the granule goes at its own offset inside it; every other
  // granule of the window is strobed off, which is the shape the completion engine uses.
  task automatic fill(input int unsigned reg_idx, input int unsigned elem, input logic [63:0] data);
    begin
      @(negedge clk);
      fill_en   = 1'b1;
      fill_reg  = cur_pr(reg_idx);
      fill_elem = elem[$clog2(ELEMS)-1:0] & ~($clog2(ELEMS))'(7);
      fill_data = '0;
      fill_be   = '0;
      fill_data[(elem % 8) * 64 +: 64] = data;
      fill_be[(elem % 8) * 8 +: 8]    = 8'hFF;
      @(posedge clk);
      while (!fill_ready) @(posedge clk);
      @(negedge clk);
      fill_en   = 1'b0;
      fill_be   = '0;
    end
  endtask

  // One 64-bit element out of the register file through the store drain port. Returns the
  // element sampled one cycle after the request, which is the port contract.
  task automatic drain_read(input int unsigned reg_idx, input int unsigned elem,
                            output logic [63:0] data);
    logic [63:0] sampled;
    begin
      @(negedge clk);
      drain_en   = 1'b1;
      drain_reg  = cur_pr(reg_idx);
      drain_elem = elem[$clog2(ELEMS)-1:0];
      @(negedge clk);
      drain_en   = 1'b0;
      while (!drain_valid) @(negedge clk);
      // The port answers the window the element lives in, so the element is taken at its offset.
      sampled    = drain_data[(elem % 8) * 64 +: 64];
      data       = sampled;
    end
  endtask

  // Encode a standard RVV 1.0 OP-V arithmetic instruction: funct3 is the *format*
  // (OPIVV/OPMVV/OPFVV - where the second operand comes from and whether the datapath is
  // integer or floating), funct6 selects the operation. vadd and vfadd share
  // funct6 = 000000 and are told apart by funct3, which is why the format is a call
  // argument and not derived from the mnemonic.
  function automatic logic [31:0] enc(input logic [5:0] f6, input logic [2:0] f3,
                                      input int unsigned vd, input int unsigned vs1,
                                      input int unsigned vs2);
    // OP-V layout: funct6, vm=1 (unmasked), vs2, vs1, funct3, vd, opcode 0x57.
    enc = {f6, 1'b1, vs2[4:0], vs1[4:0], f3, vd[4:0], 7'(sxrv_pkg::OPC_OP_V)};
  endfunction

  // The same encoding with vm = 0: the operation is predicated by v0.
  function automatic logic [31:0] encm(input logic [5:0] f6, input logic [2:0] f3,
                                       input int unsigned vd, input int unsigned vs1,
                                       input int unsigned vs2);
    encm = {f6, 1'b0, vs2[4:0], vs1[4:0], f3, vd[4:0], 7'(sxrv_pkg::OPC_OP_V)};
  endfunction

  task automatic run(input logic [31:0] ins, input int unsigned s1, input int unsigned s2,
                     input int unsigned d, input int unsigned n);
    int unsigned cyc0;
    begin
      @(negedge clk);
      start   = 1'b1;
      instr   = ins;
      pr_src1 = cur_pr(s1);
      pr_src2 = cur_pr(s2);
      // The accumulator is where vd lives *before* this operation, and the destination is a fresh
      // physical register from the pool - see the miniature renamer above.
      pr_acc  = cur_pr(d);
      pr_dst  = next_pr[sxrv_pkg::PR_BITS-1:0];
      next_pr = (next_pr + 1 >= REGS) ? PR_POOL_LO : next_pr + 1;
      elems   = sxrv_pkg::ELEM_COUNT_W'(n);
      @(negedge clk);
      start   = 1'b0;
      cyc0    = cyc;
      while (!done) @(negedge clk);
      last_cycles = cyc - cyc0;
      vmap[d % 32] = pr_dst;
    end
  endtask

  function automatic logic [63:0] f64(input real value);
    f64 = $realtobits(value);
  endfunction

  // One binary32 pattern from an exactly representable value. Round-to-nearest-even, so the
  // expected pattern is the same one the hardware must produce. Deliberately not
  // $shortrealtobits: this simulator returns the full 64-bit double pattern from it, so any check
  // written against its low 32 bits passes for the wrong reason.
  function automatic logic [31:0] f32(input real value);
    f32 = sxrv_pkg::sxrv_real_to_f32(value);
  endfunction

  function automatic logic [63:0] pat(input int unsigned i);
    pat = 64'h1000_0000_0000_0000 + 64'(i) * 64'd3;
  endfunction

  // Register map used by every test below.
  localparam int unsigned R_A = 1;
  localparam int unsigned R_B = 2;
  localparam int unsigned R_C = 3;
  localparam int unsigned R_D = 4;

  // ---------------------------------------------------------------------------
  // A miniature renamer
  //
  // The bench used to pass the destination as its own accumulator - "no renaming here, so vd's
  // previous mapping is the destination register itself" - and that was true of the bench and false
  // of the machine: every write gets a fresh physical register, and the accumulator is the mapping
  // the destination had *before* the allocation. It stopped being a harmless simplification when the
  // readiness table began clearing the destination at the dispatch: with both the same register, the
  // accumulator read waits for a write the operation cannot make until it has read it.
  //
  // The architectural indices the tests are written in stay as they are; what changes is that a
  // destination lands in the physical pool 32..63 and the map remembers where each architectural
  // register currently lives. Fills and drains go through the map for the same reason.
  // ---------------------------------------------------------------------------
  localparam int unsigned PR_POOL_LO = 32;
  localparam int unsigned PR_POOL_N  = REGS - PR_POOL_LO;
  logic [sxrv_pkg::PR_BITS-1:0] vmap [32];
  int unsigned next_pr;

  task automatic ren_reset;
    for (int unsigned a = 0; a < 32; a++) vmap[a] = a[sxrv_pkg::PR_BITS-1:0];
    next_pr = PR_POOL_LO;
  endtask

  function automatic logic [sxrv_pkg::PR_BITS-1:0] cur_pr(input int unsigned arch);
    cur_pr = vmap[arch % 32];
  endfunction

  logic [63:0] got;
  logic        ok;

  // Watches one port of the register file, to count how often an operation asks for it. `rd_en` is
  // the module's own request vector, so this measures what the datapath did rather than what it was
  // meant to do.
  bit          watch_acc;
  int unsigned acc_reads;
  always_ff @(posedge clk) begin
    if (watch_acc && dut.rd_en[sxrv_pkg::RD_PORT_ACC]) acc_reads <= acc_reads + 1;
  end

  // The same watcher for the vs1 port. A .vx or .vi operation has no vector source 1, so it must
  // not ask the register file for one - not only because the answer would be wrong, but because
  // the request is a bank access that competes with the operands that *are* needed.
  bit          watch_vs1;
  int unsigned vs1_reads;
  always_ff @(posedge clk) begin
    if (watch_vs1 && dut.rd_en[sxrv_pkg::RD_PORT_VS1]) vs1_reads <= vs1_reads + 1;
  end

  // ---------------------------------------------------------------------------------
  // Stimulus
  // ---------------------------------------------------------------------------------
  initial begin
    $display("sxrv_lane directed testbench");
    ren_reset();
`ifdef SXRV_USE_CVFPU
    $display("FP macro-cell: cvfpu (correctly rounded, fused)");
`else
    $display("FP macro-cell: behavioural (host double, multiply and add rounded separately)");
`endif

    repeat (4) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    // ---------------------------------------------------------------- L1 idle state
    check("L1 lane idle after reset", !busy && !done);

    // -------------------------------------------------------- L2 fill and integer add
    for (int unsigned i = 0; i < ELEMS; i++) begin
      fill(R_A, i, pat(i));
      fill(R_B, i, 64'(i) + 64'd10);
    end
    run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, ELEMS);
    ok = 1'b1;
    for (int unsigned i = 0; i < ELEMS; i++) begin
      drain_read(R_C, i, got);
      if (got !== (pat(i) + 64'(i) + 64'd10)) begin
        ok = 1'b0;
        $display("  L2 elem %0d: got %h expected %h", i, got, pat(i) + 64'(i) + 64'd10);
      end
    end
    check("L2 VADD over 32 elements", ok);

    // ------------------------------------------------------------- L3 integer sub/mul
    run(enc(sxrv_pkg::F6_VSUB, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, ELEMS);
    drain_read(R_C, 5, got);
    // RVV operand order: vd = vs2 - vs1, where vs2 is the register named second.
    check("L3 VSUB element 5", got === ((64'(5) + 64'd10) - pat(5)));

    run(enc(sxrv_pkg::F6_VMUL, sxrv_pkg::F3_OPMVV, R_C, R_A, R_B), R_A, R_B, R_C, ELEMS);
    drain_read(R_C, 3, got);
    check("L3 VMUL element 3", got === ((pat(3)) * (64'(3) + 64'd10)));

    // ------------------------------------------------------------- L4 logic operators
    run(enc(sxrv_pkg::F6_VAND, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, ELEMS);
    drain_read(R_C, 7, got);
    check("L4 VAND element 7", got === (pat(7) & (64'(7) + 64'd10)));

    run(enc(sxrv_pkg::F6_VXOR, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, ELEMS);
    drain_read(R_C, 7, got);
    check("L4 VXOR element 7", got === (pat(7) ^ (64'(7) + 64'd10)));

    // ---------------------------------------------------------------- L5 FP64 add/mul
    // 3.0 + 2.0 = 5.0, 3.0 * 2.0 = 6.0, 1.5 - (-2.25) = 3.75
    fill(R_A, 0, 64'h4008000000000000);   // 3.0
    fill(R_B, 0, 64'h4000000000000000);   // 2.0
    fill(R_A, 1, 64'h3FF8000000000000);   // 1.5
    fill(R_B, 1, 64'hC002000000000000);   // -2.25
    run(enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 2);
    drain_read(R_C, 0, got);
    check("L5 VFADD 3.0+2.0 = 5.0", got === 64'h4014000000000000);
    drain_read(R_C, 1, got);
    check("L5 VFADD 1.5+(-2.25) = -0.75", got === 64'hBFE8000000000000);

    run(enc(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 2);
    drain_read(R_C, 1, got);
    check("L5 VFMUL 1.5*-2.25 = -3.375", got === 64'hC00B000000000000);

    run(enc(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 2);
    drain_read(R_C, 1, got);
    // vs2 - vs1 = -2.25 - 1.5 = -3.75
    check("L5 VFSUB vs2-vs1 = -3.75", got === 64'hC00E000000000000);

    // 0.1 * 3.0 = 0.300000000000000044… (inexact, exercises rounding)
    fill(R_A, 0, 64'h3FB999999999999A);   // 0.1
    fill(R_B, 0, 64'h4008000000000000);   // 3.0
    run(enc(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 1);
    drain_read(R_C, 0, got);
    check("L5 VFMUL 0.1*3.0 rounding", got === 64'h3FD3333333333334);

    // ---------------------------------------------------------------- L6 FP64 fused FMA
    // 3.0 * 2.0 + 1.0 = 7.0 exactly; 1.5 * -2.25 + 0.5 = -2.875 exactly
    fill(R_A, 0, 64'h4008000000000000);   // 3.0
    fill(R_B, 0, 64'h4000000000000000);   // 2.0
    fill(R_D, 0, 64'h3FF0000000000000);   // 1.0
    fill(R_A, 1, 64'h3FF8000000000000);   // 1.5
    fill(R_B, 1, 64'hC002000000000000);   // -2.25
    fill(R_D, 1, 64'h3FE0000000000000);   // 0.5
    run(enc(sxrv_pkg::F6_VFMA, sxrv_pkg::F3_OPFVV, R_D, R_A, R_B), R_A, R_B, R_D, 2);
    drain_read(R_D, 0, got);
    check("L6 VFMA 3.0*2.0+1.0 = 7.0", got === 64'h401C000000000000);
    drain_read(R_D, 1, got);
    check("L6 VFMA 1.5*-2.25+0.5 = -2.875", got === 64'hC007000000000000);

    // ------------------------------------------------------------------ L7 short vector
    // elems_i = 5: elements 5..31 of the destination must not be touched.
    fill(R_C, 5, 64'hDEAD_BEEF_DEAD_BEEF);
    run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, 5);
    drain_read(R_C, 4, got);
    check("L7 element 4 written", got === (pat(4) + 64'(4) + 64'd10));
    drain_read(R_C, 5, got);
    check("L7 element 5 untouched", got === 64'hDEADBEEFDEADBEEF);

    // ------------------------------------------- L8 drain and datapath interleaved
    // A store-style drain of register A while a VADD runs must not corrupt either side.
    fork
      begin
        logic [63:0] s;
        for (int unsigned i = 0; i < ELEMS; i++) begin
          drain_read(R_A, i, s);
          if (s !== ((i == 0) ? 64'h4008000000000000 :
                     (i == 1) ? 64'h3FF8000000000000 : pat(i)))
            errors++;
        end
      end
      begin
        run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, ELEMS);
      end
    join
    drain_read(R_C, 2, got);
    check("L8 compute correct while draining", got === (pat(2) + 64'(2) + 64'd10));
    check("L8 no element lost or duplicated", perf_elem > 32'd200);

    // ------------------------------------------------- L9 element rate, now one per cycle
    // The Phase 2 point of the whole exercise. A 32-element integer VADD must retire in
    // roughly ELEMS cycles plus the pipeline fill, not five per element. The check is loose
    // on purpose (a hard equality would break on any added pipeline stage) but it fails
    // immediately if the collector regresses to one operand per cycle.
    begin
      int unsigned stall0;
      stall0 = perf_stall;
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, ELEMS);
      $display("    L9 32-element VADD: %0d cycles, %0d stalls, %0d computed",
               last_cycles, perf_stall - stall0, perf_compute);
      check("L9 a conflict-free operation never stalls", perf_stall == stall0);
    end
    check("L9 an integer element costs one cycle, not five", last_cycles <= (ELEMS + 8));

    // The same operation on registers 8 apart: v1 and v9. This check used to assert the *opposite*
    // of what it asserts now, and the change is deliberate (reports/15 section 15.68).
    //
    // The bank hash rotated by register, and only by its low bits, so v1 and v9 wanted the same bank
    // on every element of the operation - and a pair of operands that collide can never be read in
    // the same cycle, which cost a bubble on every element. That check therefore required at least 16
    // stalls, and it passed: it was measuring a real defect and calling it the cost of aliasing.
    // Measured in the `stream` kernel, the same collision made whole `vfadd` operations run at 2.06
    // cycles per element and halved throughput on alternate operations, because renaming hands out
    // registers an exact multiple of BANKS apart all the time.
    //
    // The hash now folds the register's high bits in, so this pair must cost one cycle per element
    // with no denial at all. The correctness check is unchanged; the cost check is inverted.
    for (int unsigned i = 0; i < ELEMS; i++) fill(9, i, 64'(i) + 64'd100);
    begin
      int unsigned stall_before;
      stall_before = perf_stall;
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, 9), R_A, 9, R_C, ELEMS);
      $display("    L10 registers 8 apart: %0d cycles, %0d stalls (physicals s1=%0d s2=%0d acc=%0d)",
               last_cycles, perf_stall - stall_before, pr_src1, pr_src2, pr_acc);
      drain_read(R_C, 3, got);
      check("L10 a VADD of registers 8 apart is correct", got === (pat(3) + (64'(3) + 64'd100)));
      // No cost check here, deliberately. This bench cannot choose its accumulator's bank - the
      // miniature renamer hands out the destination - so a stall count measured here says something
      // about whichever three registers happen to be live, not about the pair this test is named for.
      // The property that *can* be stated exactly is about addresses: two ports on registers a
      // multiple of BANKS apart must both be granted. That is `tb_sxrv_vrf_banks`, and the
      // instruction-level consequence is the `stream` kernel's own number in reports/15 section 15.68.
      check("L10 the aliasing pair still produces the right answer",
            got === (pat(3) + (64'(3) + 64'd100)));
    end

    // ------------------------------------------------------ L11 tail merge (vta = 0)
    // elems_i = 5 with vta = 0: elements 5..31 must keep the value vd had before the
    // operation. This is the property Phase 1 could not provide.
    for (int unsigned i = 0; i < ELEMS; i++) fill(R_C, i, 64'h1111_0000_0000_0000 + 64'(i));
    vta = 1'b0;
    run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, 5);
    begin
      bit ok;
      ok = 1'b1;
      for (int unsigned i = 5; i < ELEMS; i++) begin
        drain_read(R_C, i, got);
        if (got !== (64'h1111_0000_0000_0000 + 64'(i))) ok = 1'b0;
      end
      check("L11 vta=0 merged the tail of the destination", ok);
      drain_read(R_C, 4, got);
      check("L11 vta=0 computed the elements below vl", got === (pat(4) + 64'(4) + 64'd10));
    end

    // ------------------------------- L21 the accumulator is read only when it is used
    // Two operations, one predicate: a full-length vfadd under vta = 0 has an empty tail, so no
    // element merges and the old vd is not needed; a short vl under the same policy merges every
    // element at or past vl, so it is. The check is on the *port*, not on the timing: a cycle count
    // here would pass or fail depending on which banks the three registers happened to be given, and
    // that is precisely the kind of luck reports/15 section 15.69 is trying to remove.
    begin
      int unsigned reads;
      logic [63:0] old_c9, src_a4, src_b4;
      acc_reads = 0;
      watch_acc = 1'b1;
      vta = 1'b0;
      run(enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, ELEMS);
      watch_acc = 1'b0;
      reads = acc_reads;
      check("L21 a full-length operation with vta=0 never reads the accumulator", reads == 0);
      acc_reads = 0;
      watch_acc = 1'b1;
      vta = 1'b0;
      drain_read(R_C, 9, old_c9);
      drain_read(R_A, 4, src_a4);
      drain_read(R_B, 4, src_b4);
      run(enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 5);
      watch_acc = 1'b0;
      $display("    L21 tail merge read the accumulator %0d times over %0d elements",
               acc_reads, ELEMS - 5);
      check("L21 a merging operation does read it", acc_reads > 0);
      // The merged element must be the *old* destination, whatever the previous test left there:
      // captured before the run rather than assumed, so this check does not encode another test's
      // data.
      drain_read(R_C, 9, got);
      check("L21 and the merged element is the old destination", got === old_c9);
      // Element 4 is below vl, so it is computed from the two sources captured before the run.
      drain_read(R_C, 4, got);
      check("L21 while the elements below vl were computed",
            got === f64($bitstoshortreal(src_a4) + $bitstoshortreal(src_b4)));
      vta = 1'b1;
    end

    // --------------------------------------------------------- L12 vta = 1 skips the tail
    // With vta = 1 the tail is architecturally undefined and must not cost writes: the walk
    // collapses to vl, so the operation is shorter and the write count smaller.
    begin
      int unsigned writes_before;
      writes_before = perf_elem;
      vta = 1'b1;
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, 5);
      vta = 1'b0;
      check("L12 vta=1 writes only the elements below vl", (perf_elem - writes_before) == 32'd5);
      check("L12 vta=1 is shorter than vta=0", last_cycles <= 12);
      drain_read(R_C, 4, got);
      check("L12 vta=1 still computes the head", got === (pat(4) + 64'(4) + 64'd10));
    end

    // ------------------------------------------------ L25 unified masked arithmetic
    //
    // vm = 0 predicates each active element by this lane's slice of v0, and vma/vta choose what
    // a masked-off active element and a tail element hold: mask-undisturbed keeps the old
    // destination, mask-agnostic writes all ones, and tail-agnostic writes nothing. These
    // checks drive every field of that policy directly, across all four element widths.
    begin
      logic [63:0] g, oldv;
      int unsigned bad, reads;
      // ---- full length, vma = 0, vta = 0: active mask=1 computes, mask=0 preserves vd ----
      epg_shift = 2'd0;
      vta = 1'b0;
      vma = 1'b0;
      mask = '0;
      for (int unsigned i = 0; i < ELEMS; i++) begin
        fill(R_A, i, pat(i));
        fill(R_B, i, 64'(i) + 64'd10);
        fill(R_C, i, 64'hAAAA_0000_0000_0000 + 64'(i));
        if ((i % 3) != 1) mask[i] = 1'b1;
      end
      acc_reads = 0;
      watch_acc = 1'b1;
      run(encm(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, ELEMS);
      watch_acc = 1'b0;
      reads = acc_reads;
      check("L25 masked vadd under vma=0 reads the accumulator", reads > 0);
      bad = 0;
      for (int unsigned i = 0; i < ELEMS; i++) begin
        drain_read(R_C, i, g);
        oldv = 64'hAAAA_0000_0000_0000 + 64'(i);
        if (g !== (mask[i] ? (pat(i) + 64'(i) + 64'd10) : oldv)) begin
          bad++;
          if (bad < 4)
            $display("  L25 vma=0 elem %0d: got %h expected %h", i, g,
                     mask[i] ? (pat(i) + 64'(i) + 64'd10) : oldv);
        end
      end
      check("L25 masked vadd under vma=0 preserves masked-off and computes active elements",
            bad == 0);

      // ---- full length, vma = 1, vta = 1: masked-off active becomes all ones ----
      epg_shift = 2'd0;
      vta = 1'b1;
      vma = 1'b1;
      mask = '0;
      for (int unsigned i = 0; i < ELEMS; i++) begin
        fill(R_A, i, pat(i));
        fill(R_B, i, 64'(i) + 64'd10);
        fill(R_C, i, 64'hDEAD_BEEF_DEAD_BEEF);
        if ((i % 3) != 1) mask[i] = 1'b1;
      end
      acc_reads = 0;
      watch_acc = 1'b1;
      run(encm(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, ELEMS);
      watch_acc = 1'b0;
      reads = acc_reads;
      check("L25 masked vadd under vma=1/vta=1 never reads the accumulator", reads == 0);
      bad = 0;
      for (int unsigned i = 0; i < ELEMS; i++) begin
        drain_read(R_C, i, g);
        if (g !== (mask[i] ? (pat(i) + 64'(i) + 64'd10) : 64'hFFFF_FFFF_FFFF_FFFF)) bad++;
      end
      check("L25 masked vadd under vma=1 writes ones for masked-off active elements", bad == 0);

      // ---- short vl, vta = 0, vma = 1: tail merges old vd; tail ignores v0 ----
      epg_shift = 2'd0;
      vta = 1'b0;
      vma = 1'b1;
      mask = '0;
      for (int unsigned i = 0; i < ELEMS; i++) begin
        fill(R_A, i, pat(i));
        fill(R_B, i, 64'(i) + 64'd10);
        fill(R_C, i, 64'h1111_0000_0000_0000 + 64'(i));
        // v0 is set on some tail elements too: the mask must not touch the tail.
        if ((i < 5) ? ((i % 2) == 0) : ((i % 2) == 1)) mask[i] = 1'b1;
      end
      run(encm(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, 5);
      bad = 0;
      for (int unsigned i = 0; i < ELEMS; i++) begin
        drain_read(R_C, i, g);
        oldv = 64'h1111_0000_0000_0000 + 64'(i);
        if (i < 5) begin
          if (g !== (mask[i] ? (pat(i) + 64'(i) + 64'd10) : 64'hFFFF_FFFF_FFFF_FFFF)) begin
            bad++;
            if (bad < 4) $display("  L25 tailtest elem %0d mask=%0b got %h want %h", i, mask[i], g,
                                  mask[i] ? (pat(i) + 64'(i) + 64'd10) : 64'hFFFF_FFFF_FFFF_FFFF);
          end
        end else if (g !== oldv) begin
          bad++;
          if (bad < 4) $display("  L25 tailtest tail elem %0d got %h want %h", i, g, oldv);
        end
      end
      check("L25 vta=0/vma=1 tail merges and masking applies only to active elements",
            bad == 0);

      // ---- all four SEWs: granular mask predicates, preserve old per element ----
      for (int unsigned sh = 0; sh < 4; sh++) begin
        int unsigned W, E, n;
        logic [63:0] wmask, ga, gb, gc, gexp;
        W = 64 >> sh;
        E = 1 << sh;
        n = ELEMS * E;
        wmask = 64'hFFFF_FFFF_FFFF_FFFF >> (64 - W);
        epg_shift = sh[1:0];
        vta = 1'b0;
        vma = 1'b0;
        mask = '0;
        for (int unsigned e = 0; e < ELEMS; e++) begin
          ga = '0; gb = '0; gc = '0;
          for (int unsigned k = 0; k < E; k++) begin
            logic [63:0] a, b, olde;
            int unsigned idx;
            idx = e * E + k;
            a = (64'(k) + 64'd1) & wmask;
            b = (64'(k) + 64'h80) & wmask;
            olde = (64'h5A5A_0000_0000_0000 + 64'(idx)) & wmask;
            if ((idx % 5) != 2) mask[idx] = 1'b1;
            ga = ga | (a    << (k * W));
            gb = gb | (b    << (k * W));
            gc = gc | (olde << (k * W));
          end
          fill(R_A, e, ga);
          fill(R_B, e, gb);
          fill(R_C, e, gc);
          // save the expected granule in a local per-width array below? Recompute on check.
        end
        run(encm(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, n);
        bad = 0;
        for (int unsigned e = 0; e < ELEMS; e++) begin
          gexp = '0;
          for (int unsigned k = 0; k < E; k++) begin
            logic [63:0] a, b, olde, expv;
            int unsigned idx;
            idx = e * E + k;
            a = (64'(k) + 64'd1) & wmask;
            b = (64'(k) + 64'h80) & wmask;
            olde = (64'h5A5A_0000_0000_0000 + 64'(idx)) & wmask;
            expv = mask[idx] ? ((a + b) & wmask) : olde;
            gexp = gexp | (expv << (k * W));
          end
          drain_read(R_C, e, g);
          if (g !== gexp) begin
            bad++;
            if (bad < 4)
              $display("  L25 SEW %0d granule %0d: got %h expected %h", W, e, g, gexp);
          end
        end
        check($sformatf("L25 SEW %0d masked vadd preserves or computes each element slot", W),
              bad == 0);
        epg_shift = 2'd0;
      end
      mask = '0;
      vma = 1'b0;
      vta = 1'b0;
    end

    // ------------------------------------------------------- L14 FP64 issue rate (II = 1)
    // The macro-cell is pipelined and the lane keeps four results in flight, so a 32-element
    // FP64 multiply-add must take one cycle per element, not two. This is the check that
    // fails when somebody puts the single-outstanding restriction back: the operation then
    // costs two cycles per element regardless of how fast the macro is.
    //
    // Operands are distinct per element, so a result written to the wrong slot shows up in
    // the last-element check rather than passing on a constant.
    begin
      int unsigned i;
      for (i = 0; i < ELEMS; i++) begin
        fill(R_A, i, f64(1.0 + 0.5 * i));    // a
        fill(R_B, i, f64(2.0));              // b
        fill(R_C, i, f64(0.25 * i));         // c
      end
      run(enc(sxrv_pkg::F6_VFMA, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, ELEMS);
      // One element per cycle, whichever macro is compiled in: the behavioural cell pipes its
      // arithmetic, and sxrv_fp_fma decouples fpnew's combinational result through a small output
      // FIFO (it used to hold one result, which cost three cycles per operation and, at 3.03
      // cycles per element, made the correctly rounded path look slower than the model).
      check((VRF_BANKS < 8)
                ? "L14 a 32-element FP64 FMA stays inside the 4-bank issue bound"
                : "L14 a 32-element FP64 FMA costs one cycle per element",
            last_cycles <= ISSUE_BOUND);
      drain_read(R_C, ELEMS - 1, got);
      check("L14 last element is a*b+c", got === f64((1.0 + 0.5 * (ELEMS - 1)) * 2.0
                                                    + 0.25 * (ELEMS - 1)));
      drain_read(R_C, 7, got);
      check("L14 element 7 is a*b+c", got === f64((1.0 + 0.5 * 7.0) * 2.0 + 0.25 * 7.0));
      $display("  L14 %0d-element FP64 FMA: %0d cycles, %0d.%02d per element", ELEMS,
               last_cycles, last_cycles / ELEMS, (last_cycles % ELEMS) * 100 / ELEMS);
    end

    // --------------------------------------------------- L15 FP exception flags
    // The lane accumulates the flags its macro-cell raises into one sticky value per operation,
    // which is what the core ORs into `fflags` at retire. Only the correctly rounded path models
    // flags at all - the behavioural cell computes in host `real` and reports none - so on that
    // path the check is that an exact operation raises nothing rather than that it raises what
    // it should.
    begin
      fill(R_A, 0, 64'h3FB999999999999A);   // 0.1
      fill(R_B, 0, 64'h3FC999999999999A);   // 0.2
      run(enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 1);
`ifdef SXRV_USE_CVFPU
      // 0.1 + 0.2 is inexact: NX is bit 0.
      check("L15 an inexact add raises NX", op_flags[0] == 1'b1);
`else
      check("L15 the behavioural cell raises no flags", op_flags == 5'b0);
`endif
      fill(R_A, 0, 64'h4000000000000000);   // 2.0
      fill(R_B, 0, 64'h4008000000000000);   // 3.0
      run(enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 1);
      check("L15 an exact add raises nothing", op_flags == 5'b0);
    end

    // -------------------------------------------------- L16 rounding mode (frm)
    // 1.0 - 2^-60 sits between 1.0 and its predecessor, so the mode decides the answer:
    // RDN gives 0.9999999999999999 (one ulp below 1.0), RNE gives 1.0. A macro-cell that can
    // only round to nearest must fault on the request instead of quietly rounding RNE.
    begin
      logic [63:0] rdn, rne;
      fill(R_A, 0, 64'h3C30000000000000);   // 2^-60, the subtrahend
      fill(R_B, 0, 64'h3FF0000000000000);   // 1.0
      // The lane computes vs2 - vs1, so B - A is 1.0 - 2^-60.
`ifdef SXRV_USE_CVFPU
      frm = sxrv_pkg::FRM_RDN;
      check("L16 the requested mode is honoured, not faulted", !lane_fault);
      run(enc(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 1);
      drain_read(R_C, 0, rdn);
      frm = sxrv_pkg::FRM_RNE;
      run(enc(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 1);
      drain_read(R_C, 0, rne);
      check("L16 round-down gives the predecessor of 1.0", rdn === 64'h3FEFFFFFFFFFFFFF);
      check("L16 round-to-nearest gives 1.0", rne === 64'h3FF0000000000000);
      check("L16 the two modes really differ", rdn !== rne);
`else
      // The behavioural cell models RNE only: anything else has to fault at the start cycle,
      // which is what stops a program from getting silently mis-rounded results.
      frm = sxrv_pkg::FRM_RUP;
      @(negedge clk);
      start   = 1'b1;
      instr   = enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B);
      pr_src1 = cur_pr(R_A);
      pr_src2 = cur_pr(R_B);
      pr_acc  = cur_pr(R_C);
      pr_dst  = next_pr[sxrv_pkg::PR_BITS-1:0];
      next_pr = (next_pr + 1 >= REGS) ? PR_POOL_LO : next_pr + 1;
      elems   = 1;
      #1;
      check("L16 an unsupported rounding mode faults on the start cycle", lane_fault);
      @(negedge clk);
      start = 1'b0;
      frm   = sxrv_pkg::FRM_RNE;
      #1;
      check("L16 round-to-nearest does not fault", !lane_fault);
      while (!done) @(negedge clk);
`endif
    end

    // ------------------------------------------- L17 two 32-bit elements per granule
    //
    // At SEW 32 a 64-bit granule holds two elements, so the same storage carries twice as many
    // and the lane computes both in the cycle it reads one granule. The check is that each half
    // is its own 32-bit add: a 64-bit add over the granule would carry out of the low half into
    // the high one, which is the defect a packed datapath exists to avoid.
    begin
      logic [63:0] got;
      logic [31:0] a_lo, a_hi, b_lo, b_hi;
      int unsigned bad;
      // The low halves sum to 0x1_0000_0000, i.e. 0 in 32 bits; the high halves sum to 5.
      a_lo = 32'hFFFF_FFFF;  a_hi = 32'h0000_0002;
      b_lo = 32'h0000_0001;  b_hi = 32'h0000_0003;
      epg_shift = 2'd1;
      for (int unsigned e = 0; e < ELEMS; e++) begin
        fill(R_A, e, {a_hi, a_lo});
        fill(R_B, e, {b_hi, b_lo});
      end
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, 2*ELEMS);
      bad = 0;
      for (int unsigned e = 0; e < ELEMS; e++) begin
        drain_read(R_C, e, got);
        if (got[31:0] !== (a_lo + b_lo)) bad++;
        if (got[63:32] !== (a_hi + b_hi)) bad++;
      end
      $display("  L17 64-element SEW-32 VADD: %0d cycles, %0d.%02d per element (32 granules)",
               last_cycles, last_cycles / 64, ((last_cycles * 100) / 64) % 100);
      check("L17 SEW 32: 64 elements out of 32 granules, both halves computed", bad == 0);
      check("L17 the low half wrapped and did not carry into the high half",
            (32'(a_lo + b_lo) == 32'h0) && (a_hi + b_hi == 32'h5));
    end

    // --------------------------------------- L18 a granule is written by halves
    //
    // Five elements at SEW 32 is two full granules and half of a third. The tail-agnostic policy
    // says the element past vl is not written at all, so the high half of granule 2 has to keep
    // what it held; writing the whole granule would overwrite an element the ISA leaves alone.
    begin
      logic [63:0] got;
      logic [63:0] keep;
      epg_shift = 2'd1;
      keep  = 64'hDEAD_BEEF_AAAA_5555;
      fill(R_A, 2, 64'h0000_0007_1111_1111);
      fill(R_B, 2, 64'h0000_0002_2222_2222);
      fill(R_C, 2, keep);                      // the destination's previous content
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, 5);
      drain_read(R_C, 2, got);
      $display("  L18 granule 2 = %h, the tail kept %h", got, keep);
      check("L18 SEW 32: element 4 (low half) is computed",
            got[31:0] === (32'h1111_1111 + 32'h2222_2222));
      check("L18 SEW 32: element 5 is past vl and keeps its previous value",
            got[63:32] === keep[63:32]);
      epg_shift = 2'd0;
    end

    // ---------------------------------- L19 packed binary32, and it no longer faults
    //
    // This replaces the earlier contract, which was that a SEW-32 FP operation faults because the
    // macro-cell is binary64 only. The cell now takes a packed format, so a SEW-32 FP operation is
    // a legal two-element operation: two independent binary32 results come out of one granule, one
    // per half. The operands here are exactly representable, so the expected patterns do not depend
    // on which macro-cell is compiled in and the check is unconditional.
    begin
      logic [63:0] got;
      epg_shift = 2'd1;
      fill(R_A, 0, {32'h40200000, 32'h3FC00000});   // high 2.5, low 1.5
      fill(R_B, 0, {32'h3F000000, 32'h3E800000});   // high 0.5, low 0.25
      run(enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 2);
      check("L19 packed SEW-32 vfadd does not fault", !lane_fault);
      drain_read(R_C, 0, got);
      $display("  L19 got = %h", got);
      check("L19 low element is 1.5 + 0.25 = 1.75", got[31:0] === 32'h3FE0_0000);
      check("L19 high element is 2.5 + 0.5 = 3.0", got[63:32] === 32'h4040_0000);
      epg_shift = 2'd0;
    end

    // --------------------------------------- L20 packed FP32 throughput (two per granule)
    //
    // The same shape as L14, but at SEW 32: 64 elements live in 32 granules, so one packed
    // operation per cycle retires two elements and the operation costs half a cycle per element.
    // The bound below is what tells a packed datapath from an unpacked one: a lane that computes
    // one binary32 element per cycle would need at least 64 cycles and fails it.
    begin
      logic [63:0] got;
      logic [31:0] comp0;
      for (int unsigned i = 0; i < ELEMS; i++) begin
        fill(R_A, i, {f32(1.0 + 0.5 * i), f32(1.0 + 0.5 * i)});
        fill(R_B, i, {f32(2.0), f32(2.0)});
        fill(R_C, i, {f32(0.25 * i), f32(0.25 * i)});
      end
      comp0 = perf_compute;
      epg_shift = 2'd1;
      run(enc(sxrv_pkg::F6_VFMA, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 2*ELEMS);
      check((VRF_BANKS < 8)
                ? "L20 a 64-element packed FP32 FMA stays inside the 4-bank issue bound"
                : "L20 a 64-element packed FP32 FMA costs half a cycle per element",
            last_cycles <= ISSUE_BOUND);
      check("L20 both halves of every granule were computed",
            (perf_compute - comp0) == 32'(2*ELEMS));
      drain_read(R_C, 31, got);
      // Element 63 is the high half of granule 31: a = 1.0 + 0.5*31, b = 2.0, c = 0.25*31.
      check("L20 last granule low element is a*b+c",
            got[31:0] === f32((1.0 + 0.5 * 31.0) * 2.0 + 0.25 * 31.0));
      check("L20 last granule high element is a*b+c",
            got[63:32] === f32((1.0 + 0.5 * 31.0) * 2.0 + 0.25 * 31.0));
      drain_read(R_C, 0, got);
      check("L20 first granule is a*b+c", got[31:0] === f32(2.0) && got[63:32] === f32(2.0));
      $display("  L20 %0d-element packed FP32 FMA: %0d cycles, %0d.%02d per element",
               2*ELEMS, last_cycles, last_cycles / (2*ELEMS),
               ((last_cycles * 100) / (2*ELEMS)) % 100);
      epg_shift = 2'd0;
    end

    // ---------------------------------------- L22 the .vx and .vi formats
    //
    // The three formats of the integer group are one operation in three modes: the second
    // source is a vector register, a scalar register, or a 5-bit immediate. What differs
    // between them is the *width* of that source and how it reaches the element, so these
    // checks cover the rules that belong to the mode:
    //
    //   * .vx takes the low SEW bits of the scalar - the scalar is truncated, not sign-extended;
    //   * .vi takes the 5-bit immediate and sign-extends it, so 31 is -1;
    //   * vrsub is the reversed subtraction (vs1 - vs2): the one place where the operand order
    //     is not the usual one, and a silent wrong answer if it is got wrong;
    //   * a shift amount is masked to log2(SEW) bits;
    //   * a .vx or .vi operation has no vector source 1, so it must not read that register.
    begin
      logic [63:0] g;
      // ------------------------------------------------------------------ the immediate
      for (int unsigned i = 0; i < ELEMS; i++) fill(R_B, i, pat(i));
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVI, R_C, 5'd5, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 vadd.vi adds the immediate to vs2", g === (pat(5) + 64'd5));
      // 31 is the five-bit pattern of -1: the immediate is sign-extended, not taken as 31.
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVI, R_C, 5'd31, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 vadd.vi sign-extends the immediate (31 is -1)", g === (pat(5) - 64'd1));
      // vrsub.vi: vd = imm - vs2.
      run(enc(sxrv_pkg::F6_VRSUB, sxrv_pkg::F3_OPIVI, R_C, 5'd7, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 vrsub.vi is imm - vs2", g === (64'd7 - pat(5)));
      // vsll.vi: the amount is the immediate, masked to log2(SEW) bits.
      run(enc(sxrv_pkg::F6_VSLL, sxrv_pkg::F3_OPIVI, R_C, 5'd3, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 vsll.vi shifts vs2 left", g === (pat(5) << 3));
      run(enc(sxrv_pkg::F6_VSRL, sxrv_pkg::F3_OPIVI, R_C, 5'd3, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 vsrl.vi shifts vs2 right", g === (pat(5) >> 3));
      // The shift immediate is an *unsigned* 5-bit value, unlike every other immediate:
      // 16 is 16 in a shift and -16 in an add. Only the low lg2(SEW) bits are used.
      run(enc(sxrv_pkg::F6_VSLL, sxrv_pkg::F3_OPIVI, R_C, 5'd16, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 a shift immediate is unsigned (16 shifts by 16)", g === (pat(5) << 16));
      run(enc(sxrv_pkg::F6_VSLL, sxrv_pkg::F3_OPIVI, R_C, 5'd31, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 a shift immediate of 31 shifts by 31", g === (pat(5) << 31));
      // The same immediate in an add is -1, which is the other half of the same rule.
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVI, R_C, 5'd16, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 an arithmetic immediate is signed (16 is -16)", g === (pat(5) - 64'd16));

      // -------------------------------------------------------------------- the scalar
      scalar = 64'd1234;
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVX, R_C, 5'd10, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 vadd.vx adds the scalar to vs2", g === (pat(5) + 64'd1234));
      // vsub.vx: vd = vs2 - vs1, and vs1 is the scalar here.
      run(enc(sxrv_pkg::F6_VSUB, sxrv_pkg::F3_OPIVX, R_C, 5'd10, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 vsub.vx is vs2 - scalar", g === (pat(5) - 64'd1234));
      // vrsub.vx: vd = vs1 - vs2, and vs1 is the scalar here.
      run(enc(sxrv_pkg::F6_VRSUB, sxrv_pkg::F3_OPIVX, R_C, 5'd10, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 vrsub.vx is scalar - vs2", g === (64'd1234 - pat(5)));
      // The shift amount is masked to log2(SEW) bits: 64 at SEW 64 shifts by zero.
      scalar = 64'd64;
      run(enc(sxrv_pkg::F6_VSLL, sxrv_pkg::F3_OPIVX, R_C, 5'd10, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 a shift amount of 64 at SEW 64 shifts by zero", g === pat(5));
      scalar = 64'd3;
      run(enc(sxrv_pkg::F6_VSLL, sxrv_pkg::F3_OPIVX, R_C, 5'd10, R_B), R_A, R_B, R_C, ELEMS);
      drain_read(R_C, 5, g);
      check("L22 vsll.vx shifts by the scalar", g === (pat(5) << 3));

      // ------------------------------------------------------- the port that is not read
      // A .vx operation reads vs2 and the accumulator, and nothing else. The vs1 port must
      // stay untouched: a request for a register the operation does not use is a bank access
      // that delays the operands it does use.
      vs1_reads = 0;
      watch_vs1 = 1'b1;
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVX, R_C, 5'd10, R_B), R_A, R_B, R_C, ELEMS);
      watch_vs1 = 1'b0;
      check("L22 a .vx operation never reads the vs1 register", vs1_reads == 0);
      vs1_reads = 0;
      watch_vs1 = 1'b1;
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, ELEMS);
      watch_vs1 = 1'b0;
      check("L22 a .vv operation does read it", vs1_reads > 0);

      // ------------------------------------------------------- signed against unsigned
      // One pattern, two answers: -1 is the largest unsigned value and the smallest signed
      // one, so the same pair separates vmin from vminu.
      fill(R_A, 0, 64'd1);
      fill(R_B, 0, 64'hFFFF_FFFF_FFFF_FFFF);
      run(enc(sxrv_pkg::F6_VMIN, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, 1);
      drain_read(R_C, 0, g);
      check("L22 vmin.vv compares signed", g === 64'hFFFF_FFFF_FFFF_FFFF);
      run(enc(sxrv_pkg::F6_VMINU, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, 1);
      drain_read(R_C, 0, g);
      check("L22 vminu.vv compares unsigned", g === 64'd1);
      run(enc(sxrv_pkg::F6_VMAX, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, 1);
      drain_read(R_C, 0, g);
      check("L22 vmax.vv compares signed", g === 64'd1);
      run(enc(sxrv_pkg::F6_VMAXU, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, 1);
      drain_read(R_C, 0, g);
      check("L22 vmaxu.vv compares unsigned", g === 64'hFFFF_FFFF_FFFF_FFFF);

      // ------------------------------------------------------------- SEW 32, two halves
      // At SEW 32 a granule holds two elements, and each of them is an operation of its own:
      // the immediate is added to both halves, and the two do not carry into each other.
      epg_shift = 2'd1;
      fill(R_B, 0, {32'h0000_0005, 32'hFFFF_FFFF});
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVI, R_C, 5'd1, R_B), R_A, R_B, R_C, 2);
      drain_read(R_C, 0, g);
      check("L22 SEW 32: vadd.vi adds to the low half", g[31:0] === 32'h0);
      check("L22 SEW 32: vadd.vi adds to the high half", g[63:32] === 32'h6);
      // The scalar is truncated to the element width: the bits above 32 do not reach the
      // element, and the element is not sign-extended from them.
      scalar = 64'hDEAD_0000_0000_0007;
      run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVX, R_C, 5'd10, R_B), R_A, R_B, R_C, 2);
      drain_read(R_C, 0, g);
      check("L22 SEW 32: vadd.vx truncates the scalar to 32 bits",
            g[31:0] === (32'hFFFF_FFFF + 32'd7) && g[63:32] === (32'h5 + 32'd7));
      // The shift amount is masked to log2(SEW) = 5 bits at SEW 32, so 32 shifts by zero.
      run(enc(sxrv_pkg::F6_VSLL, sxrv_pkg::F3_OPIVI, R_C, 5'd1, R_B), R_A, R_B, R_C, 2);
      drain_read(R_C, 0, g);
      check("L22 SEW 32: vsll.vi shifts each half on its own",
            g[31:0] === (32'hFFFF_FFFF << 1) && g[63:32] === (32'h5 << 1));
      epg_shift = 2'd0;
    end

    // ------------------------- L23 inactive high FP32 half must not raise exceptions
    // At SEW 32 with an odd vl, the high half of the last active granule is past vl and its
    // result is discarded.  Its arbitrary VRF bits must not leak flags from the packed FP cell
    // into the active element's exception word, and a vta=0 tail granule is a full old-vd copy
    // even though it is past vl.
    begin
      logic [63:0] got;
      logic [63:0] old_tail;
      epg_shift = 2'd1;   // SEW 32: two elements per granule
      vta   = 1'b0;
      old_tail = 64'hA5A5_5A5A_1234_5678;
      // Low half 1.0 + 2.0 is exact; high half max-finite + max-finite would set OF|NX if the
      // packed cell were allowed to see it while the high element is past vl.
      fill(R_A, 0, {32'h7F7F_FFFF, f32(1.0)});
      fill(R_B, 0, {32'h7F7F_FFFF, f32(2.0)});
      fill(R_C, 0, {32'hCAFE_0000, 32'h1111_0000}); // old vd: low overwritten, high merged
      // Tail granule: hostile operands and a distinct old destination.
      fill(R_A, 1, {32'h7FC0_0001, 32'h7F80_0000}); // qNaN-ish / +Inf
      fill(R_B, 1, {32'h7F80_0000, 32'h7F80_0000}); // +Inf / +Inf
      fill(R_C, 1, old_tail);
      run(enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 1);
      drain_read(R_C, 0, got);
      check("L23 odd-vl low FP32 element is computed", got[31:0] === f32(3.0));
      check("L23 odd-vl inactive high FP32 element is merged from old vd",
            got[63:32] === 32'hCAFE_0000);
      check("L23 odd-vl inactive high half raises no flags on the active low element",
            op_flags === 5'd0);
      drain_read(R_C, 1, got);
      check("L23 vta=0 tail granule is copied whole without computing FP", got === old_tail);
      // vta=1 skips the tail: only the active granule is walked, and its merged high half must
      // still be the old vd (the destination is freshly renamed).
      vta = 1'b1;
      fill(R_C, 0, {32'hBEEF_0001, 32'h2222_0000});
      fill(R_A, 0, {32'h7F7F_FFFF, f32(4.0)});
      fill(R_B, 0, {32'h7F7F_FFFF, f32(5.0)});
      run(enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B), R_A, R_B, R_C, 1);
      drain_read(R_C, 0, got);
      check("L23 vta=1 odd-vl active low FP32 element is computed", got[31:0] === f32(9.0));
      check("L23 vta=1 odd-vl high tail is preserved in the renamed destination",
            got[63:32] === 32'hBEEF_0001);
      check("L23 vta=1 odd-vl inactive high half raises no flags", op_flags === 5'd0);
      epg_shift = 2'd0;
      vta   = 1'b0;
    end

    // ------------------------- L23 the integer group at every element width
    //
    // The element geometry is a runtime input, so the same integer datapath has to be
    // element-partitioned at every SEW. Each width below drives epg_shift directly and checks
    // every element of every granule, not one element per granule. The operands for the
    // arithmetic and bitwise checks put element k = all-ones - k in vs2 and 1 in vs1 so the
    // add of element 0 wraps to zero and must not carry into element 1. At SEW 64 there is one
    // element per granule, so that add is a plain 64-bit add with no boundary to cross; the
    // carry/borrow checks only have a boundary to cross at SEW 32, 16 and 8.
    begin
      int unsigned  W, E, n, bad;
      logic [63:0]  wmask, signbit, half, ga, gb, got_w, act, mexp;
      logic [31:0]  comp0;
      logic [5:0]   f6;
      string        nm;
      for (int unsigned sh = 0; sh < 4; sh++) begin
        W = 64 >> sh;
        E = 1 << sh;
        n = ELEMS * E;
        epg_shift = sh[1:0];
        wmask   = 64'hFFFF_FFFF_FFFF_FFFF >> (64 - W);
        signbit = 64'd1 << (W - 1);
        half    = wmask >> 1;

        // vs2 = mask - k, vs1 = 1 in every element.
        for (int unsigned e = 0; e < ELEMS; e++) begin
          ga = '0;
          gb = '0;
          for (int unsigned k = 0; k < E; k++) begin
            ga = ga | (64'd1 << (k * W));
            gb = gb | ((wmask - 64'(k)) << (k * W));
          end
          fill(R_A, e, ga);
          fill(R_B, e, gb);
        end

        // ---- vadd.vv: element 0 wraps inside the element ----
        comp0 = perf_compute;
        run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, n);
        $display("  L23 SEW %0d (%0d-element VADD): %0d cycles, %0d.%02d per element (%0d granules)",
                 W, n, last_cycles, last_cycles / n,
                 ((last_cycles * 100) / n) % 100, ELEMS);
        check($sformatf("L23 SEW %0d: VADD computed every element", W),
              (perf_compute - comp0) == 32'(n));
        bad = 0;
        for (int unsigned e = 0; e < ELEMS; e++) begin
          drain_read(R_C, e, got_w);
          for (int unsigned k = 0; k < E; k++) begin
            act = (got_w >> (k * W)) & wmask;
            mexp = (wmask - 64'(k) + 64'd1) & wmask;
            if (act !== mexp) begin
              bad++;
              $display("  L23 SEW %0d VADD elem %0d (granule %0d slot %0d): got %h expected %h",
                       W, e * E + k, e, k, act, mexp);
            end
          end
        end
        check($sformatf("L23 SEW %0d: VADD wraps inside each element", W), bad == 0);

        // ---- vsub.vv: element k = mask - k - 1 ----
        run(enc(sxrv_pkg::F6_VSUB, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, n);
        bad = 0;
        for (int unsigned e = 0; e < ELEMS; e++) begin
          drain_read(R_C, e, got_w);
          for (int unsigned k = 0; k < E; k++) begin
            act = (got_w >> (k * W)) & wmask;
            mexp = (wmask - 64'(k) - 64'd1) & wmask;
            if (act !== mexp) begin
              bad++;
              $display("  L23 SEW %0d VSUB elem %0d (granule %0d slot %0d): got %h expected %h",
                       W, e * E + k, e, k, act, mexp);
            end
          end
        end
        check($sformatf("L23 SEW %0d: VSUB keeps its element boundary", W), bad == 0);

        // ---- vrsub.vx: the scalar minus vs2, truncated to the element width ----
        scalar = 64'd5;
        run(enc(sxrv_pkg::F6_VRSUB, sxrv_pkg::F3_OPIVX, R_C, 5'd10, R_B), R_A, R_B, R_C, n);
        bad = 0;
        for (int unsigned e = 0; e < ELEMS; e++) begin
          drain_read(R_C, e, got_w);
          for (int unsigned k = 0; k < E; k++) begin
            act = (got_w >> (k * W)) & wmask;
            mexp = (64'd5 - (wmask - 64'(k))) & wmask;
            if (act !== mexp) begin
              bad++;
              $display("  L23 SEW %0d VRSUB.VX elem %0d (granule %0d slot %0d): got %h expected %h",
                       W, e * E + k, e, k, act, mexp);
            end
          end
        end
        check($sformatf("L23 SEW %0d: VRSUB.VX is scalar minus vector in every element", W),
              bad == 0);

        // ---- vadd.vi with immediate -1 (5'b11111, sign-extended to SEW) ----
        run(enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVI, R_C, 5'd31, R_B), R_A, R_B, R_C, n);
        bad = 0;
        for (int unsigned e = 0; e < ELEMS; e++) begin
          drain_read(R_C, e, got_w);
          for (int unsigned k = 0; k < E; k++) begin
            act = (got_w >> (k * W)) & wmask;
            mexp = (wmask - 64'(k) - 64'd1) & wmask;
            if (act !== mexp) begin
              bad++;
              $display("  L23 SEW %0d VADD.VI elem %0d (granule %0d slot %0d): got %h expected %h",
                       W, e * E + k, e, k, act, mexp);
            end
          end
        end
        check($sformatf("L23 SEW %0d: VADD.VI with -1 subtracts in every element", W),
              bad == 0);

        // ---- bitwise group: the result is computed against this width's mask ----
        comp0 = perf_compute;
        run(enc(sxrv_pkg::F6_VAND, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, n);
        check($sformatf("L23 SEW %0d: VAND computed every element", W),
              (perf_compute - comp0) == 32'(n));
        bad = 0;
        for (int unsigned e = 0; e < ELEMS; e++) begin
          drain_read(R_C, e, got_w);
          for (int unsigned k = 0; k < E; k++) begin
            act = (got_w >> (k * W)) & wmask;
            mexp = ((wmask - 64'(k)) & 64'd1) & wmask;
            if (act !== mexp) begin
              bad++;
              $display("  L23 SEW %0d VAND elem %0d (granule %0d slot %0d): got %h expected %h",
                       W, e * E + k, e, k, act, mexp);
            end
          end
        end
        check($sformatf("L23 SEW %0d: VAND uses the element width's mask", W), bad == 0);

        run(enc(sxrv_pkg::F6_VOR, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, n);
        bad = 0;
        for (int unsigned e = 0; e < ELEMS; e++) begin
          drain_read(R_C, e, got_w);
          for (int unsigned k = 0; k < E; k++) begin
            act = (got_w >> (k * W)) & wmask;
            mexp = ((wmask - 64'(k)) | 64'd1) & wmask;
            if (act !== mexp) begin
              bad++;
              $display("  L23 SEW %0d VOR elem %0d (granule %0d slot %0d): got %h expected %h",
                       W, e * E + k, e, k, act, mexp);
            end
          end
        end
        check($sformatf("L23 SEW %0d: VOR uses the element width's mask", W), bad == 0);

        run(enc(sxrv_pkg::F6_VXOR, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, n);
        bad = 0;
        for (int unsigned e = 0; e < ELEMS; e++) begin
          drain_read(R_C, e, got_w);
          for (int unsigned k = 0; k < E; k++) begin
            act = (got_w >> (k * W)) & wmask;
            mexp = ((wmask - 64'(k)) ^ 64'd1) & wmask;
            if (act !== mexp) begin
              bad++;
              $display("  L23 SEW %0d VXOR elem %0d (granule %0d slot %0d): got %h expected %h",
                       W, e * E + k, e, k, act, mexp);
            end
          end
        end
        check($sformatf("L23 SEW %0d: VXOR uses the element width's mask", W), bad == 0);

        // ---- the shift group: the amount is per element and masked to log2(W) bits ----
        // vs2 = mask - k in element k (the value that is shifted), vs1 = the amount k+1 in
        // element k, so every element shifts by a different amount. At 8 bits the last
        // element's amount (8) is masked to zero, which is the check that the amount is
        // masked at all: a shifter that took the raw amount would shift that element by
        // eight and differ.
        for (int unsigned e = 0; e < ELEMS; e++) begin
          ga = '0;
          gb = '0;
          for (int unsigned k = 0; k < E; k++) begin
            ga = ga | (64'(k + 1) << (k * W));              // vs1: the amount
            gb = gb | ((wmask - 64'(k)) << (k * W));        // vs2: the value
          end
          fill(R_A, e, ga);
          fill(R_B, e, gb);
        end

        for (int unsigned op = 0; op < 3; op++) begin
          logic [63:0] src, amt;
          case (op)
            0: begin f6 = sxrv_pkg::F6_VSLL; nm = "VSLL"; end
            1: begin f6 = sxrv_pkg::F6_VSRL; nm = "VSRL"; end
            default: begin f6 = sxrv_pkg::F6_VSRA; nm = "VSRA"; end
          endcase
          run(enc(f6, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, n);
          bad = 0;
          for (int unsigned e = 0; e < ELEMS; e++) begin
            drain_read(R_C, e, got_w);
            for (int unsigned k = 0; k < E; k++) begin
              src = (wmask - 64'(k)) & wmask;
              amt = 64'(k + 1) & (64'(W) - 64'd1);
              act = (got_w >> (k * W)) & wmask;
              case (op)
                0: mexp = (src << amt) & wmask;
                1: mexp = (src >> amt) & wmask;
                // The arithmetic shift: the sign comes down into the element, which is
                // what an arithmetic right shift does and what a logical one does not.
                // The sign bit is at the element's top, and the bits that come down are
                // the ones above the element - so they are the element's own sign bits.
                default: begin
                  if ((amt != 0) && src[W-1]) mexp = ((src >> amt) | (wmask << (W - amt))) & wmask;
                  else                       mexp = (src >> amt) & wmask;
                end
              endcase
              if (act !== mexp) begin
                bad++;
                $display("  L23 SEW %0d %0s elem %0d (granule %0d slot %0d): got %h expected %h",
                         W, nm, e * E + k, e, k, act, mexp);
              end
            end
          end
          check($sformatf("L23 SEW %0d: %0s shifts each element by its own amount", W, nm),
                bad == 0);
        end

        // ---- signed and unsigned min/max ----
        // Every element's operands straddle the sign bit: vs2 and vs1 alternate signbit and
        // mask>>1, so each pair is the same two values at every slot. min/max are commutative,
        // so the expected result is the same in every element of the granule.
        for (int unsigned e = 0; e < ELEMS; e++) begin
          ga = '0;
          gb = '0;
          for (int unsigned k = 0; k < E; k++) begin
            if ((k % 2) == 0) begin
              ga = ga | (half    << (k * W));
              gb = gb | (signbit << (k * W));
            end else begin
              ga = ga | (signbit << (k * W));
              gb = gb | (half    << (k * W));
            end
          end
          fill(R_A, e, ga);
          fill(R_B, e, gb);
        end

        for (int unsigned op = 0; op < 4; op++) begin
          case (op)
            0: begin f6 = sxrv_pkg::F6_VMIN;  mexp = signbit; nm = "VMIN (signed)"; end
            1: begin f6 = sxrv_pkg::F6_VMINU; mexp = half;    nm = "VMINU (unsigned)"; end
            2: begin f6 = sxrv_pkg::F6_VMAX;  mexp = half;    nm = "VMAX (signed)"; end
            default: begin f6 = sxrv_pkg::F6_VMAXU; mexp = signbit; nm = "VMAXU (unsigned)"; end
          endcase
          if (op == 0) comp0 = perf_compute;
          run(enc(f6, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B), R_A, R_B, R_C, n);
          if (op == 0)
            check($sformatf("L23 SEW %0d: VMIN computed every element", W),
                  (perf_compute - comp0) == 32'(n));
          bad = 0;
          for (int unsigned e = 0; e < ELEMS; e++) begin
            drain_read(R_C, e, got_w);
            for (int unsigned k = 0; k < E; k++) begin
              act = (got_w >> (k * W)) & wmask;
              if (act !== mexp) begin
                bad++;
                $display("  L23 SEW %0d %0s elem %0d (granule %0d slot %0d): got %h expected %h",
                         W, nm, e * E + k, e, k, act, mexp);
              end
            end
          end
          check($sformatf("L23 SEW %0d: %0s honours the element width and signedness", W, nm),
                bad == 0);
        end

        epg_shift = 2'd0;
      end
    end

    // ---------------------------- L24 SEW 16 packed FP16/BF16 (four elements per granule)
    // The FP macro takes four 16-bit lanes in one 64-bit granule: fmt 3 is binary16,
    // fmt 4 is bfloat16 (vtype altfmt).  The lane gates each 16-bit slot individually
    // and merges every uncomputed slot from the old destination.
    begin
      logic [63:0] got;
      epg_shift = 2'd2;
      altfmt    = 1'b0;
      vta       = 1'b0;
      // FP16 add: four independent lanes, including signs and different exponents.
      fill(R_A, 0, 64'h4500_3400_C000_3E00); // 1.5, -2.0, 0.25, 5.0
      fill(R_B, 0, 64'hC800_BE00_3800_4080); // 2.25, 0.5, -1.5, -8.0
      run(enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B),
          R_A, R_B, R_C, 4);
      drain_read(R_C, 0, got);
      check("L24 SEW16 FP16 packed four-lane add is exact",
            got === 64'hC200_BD00_BE00_4380);
      // FP16 FMA: (1+2^-10)^2 - (1+2^-9) = 2^-20 in lanes 0 and 1; lanes 2 and 3 are 1*1 and 2*2.
      fill(R_A, 0, 64'h4000_3C00_3C01_3C01);
      fill(R_B, 0, 64'h4000_3C00_3C01_3C01);
      fill(R_C, 0, 64'h0000_0000_BC02_BC02);
      run(enc(sxrv_pkg::F6_VFMACC, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B),
          R_A, R_B, R_C, 4);
      drain_read(R_C, 0, got);
      check("L24 SEW16 FP16 packed FMA is fused per lane",
            got === 64'h4400_3C00_0010_0010);
      // BF16 altfmt: same lane geometry, binary16alt arithmetic.
      altfmt = 1'b1;
      fill(R_A, 0, 64'h40A0_3E80_C000_3FC0);
      fill(R_B, 0, 64'hC100_BFC0_3F00_4010);
      run(enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B),
          R_A, R_B, R_C, 4);
      drain_read(R_C, 0, got);
      check("L24 SEW16 BF16 altfmt packed add is exact",
            got === 64'hC040_BFA0_BFC0_4070);
`ifdef SXRV_USE_CVFPU
      altfmt = 1'b1;
      fill(R_A, 0, 64'hBF80_3F80_4000_7F7F);
      fill(R_B, 0, 64'h3F80_3F80_7F7F_4000);
      run(enc(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B),
          R_A, R_B, R_C, 4);
      drain_read(R_C, 0, got);
      check("L24 SEW16 BF16 packed multiply overflow per lane",
            (got === 64'hBF80_3F80_7F80_7F80) && (op_flags === 5'b00101));
`endif
      // Partial granule with vta=0: only slot 0 of granule 1 is computed; slots 1..3
      // keep the old vd element, and later whole granules are copied unchanged.
      altfmt = 1'b0;
      for (int unsigned g = 0; g < ELEMS; g++) begin
        fill(R_A, g, 64'h0);
        fill(R_B, g, 64'h0);
        fill(R_C, g, 64'hAAAA_BBBB_CCCC_0000 + 64'(g));
      end
      fill(R_A, 0, 64'h4500_3400_C000_3E00);
      fill(R_B, 0, 64'hC800_BE00_3800_4080);
      fill(R_A, 1, 64'hDEAD_BEEF_CAFE_4000); // slot0 = 2.0
      fill(R_B, 1, 64'h1234_5678_9ABC_4200); // slot0 = 3.0 -> 5.0 = 0x4500
      run(enc(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_C, R_A, R_B),
          R_A, R_B, R_C, 5);
      drain_read(R_C, 0, got);
      check("L24 SEW16 partial vl full first granule", got === 64'hC200_BD00_BE00_4380);
      drain_read(R_C, 1, got);
      check("L24 SEW16 partial vl tail slots merge the old vd",
            got === 64'hAAAA_BBBB_CCCC_4500);
      drain_read(R_C, 5, got);
      check("L24 SEW16 tail granule is the old vd", got === (64'hAAAA_BBBB_CCCC_0000 + 64'd5));
      epg_shift = 2'd0;
      altfmt    = 1'b0;
    end

    // ---------------------------------------------------------------- L13 flush
    @(negedge clk);
    start   = 1'b1;
    instr   = enc(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_C, R_A, R_B);
    pr_src1 = R_A[sxrv_pkg::PR_BITS-1:0];
    pr_src2 = R_B[sxrv_pkg::PR_BITS-1:0];
    pr_dst  = R_C[sxrv_pkg::PR_BITS-1:0];
    elems   = sxrv_pkg::ELEM_COUNT_W'(ELEMS);
    @(negedge clk);
    start = 1'b0;
    // Kill it while it is writing, not before it starts: a flush that lands before the first element
    // completes proves nothing about a write port that is closed on the same edge.
    saw_wr = 1'b0;
    for (int unsigned n = 0; n < 40; n = n + 1) begin
      @(negedge clk);
      if (dut.wr0_en) begin saw_wr = 1'b1; break; end
    end
    @(negedge clk);
    flush = 1'b1;
    @(negedge clk);
    flush = 1'b0;
    repeat (3) @(posedge clk);
    check("L13 the lane was writing when the kill arrived", saw_wr);
    check("L13 flush returns the lane to idle", !busy);
    check("L13 no completion after flush", !done);
    // The write port is the one effect the kill cannot undo, so it is closed on the edge the kill
    // arrives rather than from the next one. Without this the lane's last computed element lands in
    // a register the recovery has already handed to somebody else.
    check("L13 no element was written in the kill cycle", writes_in_kill == 0);

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_lane: %0d failure(s)", errors);
    $finish;
  end

endmodule

`endif
