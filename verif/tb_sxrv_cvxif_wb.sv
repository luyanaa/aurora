// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// CV-X-IF functional unit write-back collision bench.
//
// The patched CVA6 cvxif_fu merges two events onto its single X_WB port: a
// rejected CV-X-IF issue (x_illegal_i, which must reach the core as a precise
// ILLEGAL_INSTR exception carrying its own transaction id and tval) and a
// returning coprocessor result (result_valid_i/result_i, which must write back
// with its own id, data, we and rd).  Upstream lets them collide: the illegal
// id is delivered while the older result's data/we/rd ride on the same cycle,
// so the older write-back is lost and the illegal transaction is misattributed.
//
// This bench instantiates the patched module from the materialised overlay tree
// (build/cva6/tree_wb/core/cvxif_fu.sv) with CVA6's real packed result typedefs
// and the cv32a60x configuration, and drives the collision directly:
//   T1  a result alone is written back immediately with its id/data/we/rd;
//   T2  x_illegal_i and result_valid_i in the same cycle: the illegal
//       transaction wins the port with no write-back, its id and exception
//       (ILLEGAL_INSTR, tval = offending instruction) are delivered, and the
//       older result is not lost;
//   T3  back-to-back: the older result is written back on the next cycle with
//       its own id/data/we/rd intact while result_ready_o is low, so a second
//       result presented in that cycle is not consumed and is written back in
//       the cycle after it;
//   T4  recovery: normal one-result-per-cycle operation resumes after the hold,
//       and an idle cycle claims no write-back.
//
// Build and run from the repository root:
//
//   $VERILATOR --binary --timing --assert -j 0 -Wno-fatal -DSXRV_CVXIF
//     +incdir+rtl/sxrv +incdir+build/cva6/tree_wb/core/include
//     -Ideps/cva6/vendor/pulp-platform/obi/include
//     -Ideps/cva6/vendor/pulp-platform/common_cells/include
//     -Ideps/cva6/vendor/pulp-platform/axi/include
//     -Ideps/cva6/core/cvfpu/src
//     --top-module tb_sxrv_cvxif_wb --Mdir build/obj_cvxif_wb -o sim_cvxif_wb
//     deps/cva6/core/cvfpu/src/common_cells/src/cf_math_pkg.sv
//     deps/cva6/vendor/pulp-platform/obi/src/obi_pkg.sv
//     deps/cva6/core/include/config_pkg.sv
//     deps/cva6/config/target/cv32a60x/rtl_cfg_pkg.sv
//     deps/cva6/core/include/riscv_pkg.sv deps/cva6/core/cvfpu/src/fpnew_pkg.sv
//     deps/cva6/vendor/pulp-platform/axi/src/axi_pkg.sv
//     deps/cva6/core/include/ariane_pkg.sv
//     deps/cva6/core/include/build_config_pkg.sv
//     build/cva6/tree_wb/core/cvxif_fu.sv verif/tb_sxrv_cvxif_wb.sv
//
//   ./build/obj_cvxif_wb/sim_cvxif_wb

`ifndef TB_SXRV_CVXIF_WB_SV
`define TB_SXRV_CVXIF_WB_SV

`include "cvxif_types.svh"

module tb_sxrv_cvxif_wb;

  localparam config_pkg::cva6_cfg_t CVA6CfgDefault = build_config_pkg::build_config(
      cva6_config_pkg::cva6_cfg
  );
  // TvalEn is off in cv32a60x, but the illegal-instruction exception must carry
  // the offending instruction as tval when the core asks for it.  Turning it on
  // here proves that the exception fields are wired to x_off_instr_i rather than
  // only checking a constant zero.
  function automatic config_pkg::cva6_cfg_t cfg_tval_en(
      input config_pkg::cva6_cfg_t c
  );
    c.TvalEn = 1'b1;
    return c;
  endfunction

  localparam config_pkg::cva6_cfg_t CVA6Cfg = cfg_tval_en(CVA6CfgDefault);

  localparam type id_t = `ID_T(CVA6Cfg);
  localparam type hartid_t = `HARTID_T(CVA6Cfg);
  localparam type readregflags_t = `READREGFLAGS_T(CVA6Cfg);
  localparam type writeregflags_t = `WRITEREGFLAGS_T(CVA6Cfg);
  localparam type x_result_t = `X_RESULT_T(CVA6Cfg, hartid_t, id_t, writeregflags_t);

  // Same shape as the core's localparam exception_t in cva6_pipeline.sv.
  localparam type exception_t = struct packed {
    logic [CVA6Cfg.XLEN-1:0] cause;
    logic [CVA6Cfg.XLEN-1:0] tval;
    logic [CVA6Cfg.GPLEN-1:0] tval2;
    logic [31:0] tinst;
    logic gva;
    logic valid;
    logic timing;
  };

  localparam int unsigned IDW = CVA6Cfg.TRANS_ID_BITS;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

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

  // -----------------------------------------------------------------------------------
  // DUT: the patched cvxif_fu
  // -----------------------------------------------------------------------------------
  logic                  x_valid_i;
  logic [IDW-1:0]        x_trans_id_i;
  logic                  x_illegal_i;
  logic [31:0]           x_off_instr_i;
  logic                  x_ready_o;
  logic [IDW-1:0]        x_trans_id_o;
  exception_t            x_exception_o;
  logic [CVA6Cfg.XLEN-1:0] x_result_o;
  logic                  x_valid_o;
  logic                  x_we_o;
  logic [4:0]            x_rd_o;

  logic                  result_valid_i;
  x_result_t             result_i;
  logic                  result_ready_o;

  cvxif_fu #(
      .CVA6Cfg     (CVA6Cfg),
      .exception_t (exception_t),
      .x_result_t  (x_result_t)
  ) dut (
      .clk_i         (clk),
      .rst_ni        (rst_n),
      .x_valid_i     (x_valid_i),
      .x_trans_id_i  (x_trans_id_i),
      .x_illegal_i   (x_illegal_i),
      .x_off_instr_i (x_off_instr_i),
      .x_ready_o     (x_ready_o),
      .x_trans_id_o  (x_trans_id_o),
      .x_exception_o (x_exception_o),
      .x_result_o    (x_result_o),
      .x_valid_o     (x_valid_o),
      .x_we_o        (x_we_o),
      .x_rd_o        (x_rd_o),
      .result_valid_i(result_valid_i),
      .result_i      (result_i),
      .result_ready_o(result_ready_o)
  );

  function automatic x_result_t mk_result(
      input logic [IDW-1:0] id,
      input logic [CVA6Cfg.X_RFW_WIDTH-1:0] data,
      input logic [4:0] rd,
      input logic we
  );
    x_result_t r;
    r = '0;
    r.id    = id;
    r.data  = data;
    r.rd    = rd;
    r.we[0] = we;
    return r;
  endfunction

  // Present one cycle's inputs on the falling edge and settle the combinational
  // outputs before the next rising edge.  The caller checks the outputs and then
  // advances the clock edge with @(posedge clk) before driving the next cycle.
  task automatic drive_cycle(
      input logic illegal,
      input logic [IDW-1:0] illegal_id,
      input logic [31:0] off_instr,
      input logic rvalid,
      input x_result_t rdata
  );
    @(negedge clk);
    x_valid_i      = illegal || rvalid;
    x_trans_id_i   = illegal_id;
    x_illegal_i    = illegal;
    x_off_instr_i  = off_instr;
    result_valid_i = rvalid;
    result_i       = rdata;
    #1;
  endtask

  task automatic advance();
    @(posedge clk);
    #1;
  endtask

  localparam logic [4:0] RD1 = 5'd5;
  localparam logic [4:0] RD2 = 5'd6;
  localparam logic [4:0] RD3 = 5'd7;
  localparam logic [CVA6Cfg.X_RFW_WIDTH-1:0] D1 = 32'h1111_2222;
  localparam logic [CVA6Cfg.X_RFW_WIDTH-1:0] D2 = 32'h5555_6666;
  localparam logic [CVA6Cfg.X_RFW_WIDTH-1:0] D3 = 32'h9999_AAAA;

  logic [31:0] OFF1;
  x_result_t r1, r2, r3;

  initial begin
    $display("tb_sxrv_cvxif_wb: patched cvxif_fu write-back collision");
    $display("  XLEN=%0d TRANS_ID_BITS=%0d X_ID_WIDTH=%0d TvalEn=%0d",
             CVA6Cfg.XLEN, IDW, CVA6Cfg.X_ID_WIDTH, CVA6Cfg.TvalEn);

    OFF1 = 32'hDEAD_BEEF;
    r1   = mk_result(2'd1, D1, RD1, 1'b1);
    r2   = mk_result(2'd3, D2, RD2, 1'b1);
    r3   = mk_result(2'd0, D3, RD3, 1'b1);

    rst_n          = 1'b0;
    x_valid_i      = 1'b0;
    x_trans_id_i   = '0;
    x_illegal_i    = 1'b0;
    x_off_instr_i  = '0;
    result_valid_i = 1'b0;
    result_i       = '0;
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(negedge clk);

    // ---------------------------------------------------------------------------------
    // T1: baseline - a result alone is written back immediately
    // ---------------------------------------------------------------------------------
    drive_cycle(1'b0, '0, '0, 1'b1, r1);
    check("T1 result alone: x_valid_o is asserted", x_valid_o === 1'b1);
    check("T1 result alone: x_trans_id_o carries the result's id",
          x_trans_id_o === r1.id);
    check("T1 result alone: x_result_o carries the result's data",
          x_result_o === CVA6Cfg.XLEN'(r1.data));
    check("T1 result alone: x_we_o carries the result's we", x_we_o === 1'b1);
    check("T1 result alone: x_rd_o carries the result's rd",
          x_rd_o === RD1);
    check("T1 result alone: no exception is raised", x_exception_o.valid === 1'b0);
    check("T1 result alone: result_ready_o accepts the result immediately",
          result_ready_o === 1'b1);
    advance();

    // ---------------------------------------------------------------------------------
    // T2: collision - illegal issue and returning result in the same cycle
    // ---------------------------------------------------------------------------------
    drive_cycle(1'b1, 2'd2, OFF1, 1'b1, r1);
    check("T2 collision: the illegal transaction is delivered", x_valid_o === 1'b1);
    check("T2 collision: the illegal transaction's id is delivered",
          x_trans_id_o === 2'd2);
    check("T2 collision: x_exception_o is valid", x_exception_o.valid === 1'b1);
    check("T2 collision: exception cause is ILLEGAL_INSTR",
          x_exception_o.cause === CVA6Cfg.XLEN'(riscv::ILLEGAL_INSTR));
    check("T2 collision: exception tval is the offending instruction",
          x_exception_o.tval === CVA6Cfg.XLEN'(OFF1));
    check("T2 collision: no write-back is claimed for the illegal instruction",
          x_we_o === 1'b0 && x_rd_o === 5'd0);
    check("T2 collision: the older result's data is not attributed to the illegal id",
          x_result_o === '0);
    check("T2 collision: result_ready_o accepts the older result into the hold",
          result_ready_o === 1'b1);
    advance();

    // ---------------------------------------------------------------------------------
    // T3: back-to-back - older result written back next cycle with a second result
    //     presented in that same cycle; result_ready_o must protect the second one
    // ---------------------------------------------------------------------------------
    drive_cycle(1'b0, '0, '0, 1'b1, r2);
    check("T3 hold: the older result is delivered on the next cycle",
          x_valid_o === 1'b1);
    check("T3 hold: the older result keeps its own transaction id",
          x_trans_id_o === r1.id);
    check("T3 hold: the older result keeps its own data",
          x_result_o === CVA6Cfg.XLEN'(r1.data));
    check("T3 hold: the older result keeps its own we", x_we_o === 1'b1);
    check("T3 hold: the older result keeps its own rd", x_rd_o === RD1);
    check("T3 hold: the older result raises no exception",
          x_exception_o.valid === 1'b0);
    check("T3 hold: result_ready_o is low while the held result owns the port",
          result_ready_o === 1'b0);
    advance();

    // The second result was backpressured by ready low, so it is still presented.
    drive_cycle(1'b0, '0, '0, 1'b1, r2);
    check("T3 second result: it is written back in the following cycle",
          x_valid_o === 1'b1 && x_trans_id_o === r2.id);
    check("T3 second result: its data is intact",
          x_result_o === CVA6Cfg.XLEN'(r2.data));
    check("T3 second result: its we and rd are intact",
          x_we_o === 1'b1 && x_rd_o === RD2);
    check("T3 second result: no exception is raised", x_exception_o.valid === 1'b0);
    check("T3 second result: result_ready_o returns high after the hold",
          result_ready_o === 1'b1);
    advance();

    // ---------------------------------------------------------------------------------
    // T4: recovery - normal one-result-per-cycle operation resumes, then an idle cycle
    // ---------------------------------------------------------------------------------
    drive_cycle(1'b0, '0, '0, 1'b1, r3);
    check("T4 recovery: first normal result is written back immediately",
          x_valid_o === 1'b1 && x_trans_id_o === r3.id &&
          x_result_o === CVA6Cfg.XLEN'(r3.data) && x_we_o === 1'b1 &&
          x_rd_o === RD3 && result_ready_o === 1'b1);
    advance();

    drive_cycle(1'b0, '0, '0, 1'b1, r1);
    check("T4 recovery: next cycle's result is written back immediately",
          x_valid_o === 1'b1 && x_trans_id_o === r1.id &&
          x_result_o === CVA6Cfg.XLEN'(r1.data) && x_we_o === 1'b1 &&
          x_rd_o === RD1 && result_ready_o === 1'b1);
    advance();

    drive_cycle(1'b0, '0, '0, 1'b0, '0);
    check("T4 idle: no result and no illegal means no write-back",
          x_valid_o === 1'b0 && x_we_o === 1'b0 && x_exception_o.valid === 1'b0 &&
          result_ready_o === 1'b1);
    advance();

    $display("checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_cvxif_wb: %0d error(s)", errors);
    $finish;
  end

endmodule

`endif
