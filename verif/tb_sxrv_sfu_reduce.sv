// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Standalone verification of the distributed reduction unit: ordered vs unordered
// FP32 sum, max/min, integer reductions, eight-lane balanced tree and flags.
`ifndef TB_SXRV_SFU_REDUCE_SV
`define TB_SXRV_SFU_REDUCE_SV
module tb_sxrv_sfu_reduce;
  import sxrv_sfu_pkg::*;
  localparam int unsigned N = 8;
  localparam int unsigned E = 8;

  logic clk = 1'b0, rst_n = 1'b0;
  always #1 clk = ~clk;

  logic start, flush;
  sfu_red_op_e op;
  logic [31:0] seed;
  logic elem_valid, elem_last;
  logic [2:0] elem_lane;
  logic [31:0] elem_data;
  logic busy, done;
  logic [31:0] result;
  logic [4:0] flags;
  logic [N-1:0][31:0] lane_partial;
  logic [N-1:0] lane_valid;

  sxrv_sfu_reduce #(.N_LANES(N), .EW(32)) dut (
      .clk_i(clk), .rst_ni(rst_n), .flush_i(flush),
      .start_i(start), .op_i(op), .seed_i(seed),
      .elem_valid_i(elem_valid), .elem_lane_i(elem_lane),
      .elem_data_i(elem_data), .elem_last_i(elem_last),
      .busy_o(busy), .done_o(done), .result_o(result), .flags_o(flags),
      .lane_partial_o(lane_partial), .lane_valid_o(lane_valid)
  );

  // Parameter proof: the same integer reduction path at EW = 64.
  logic start64, elem_valid64, elem_last64;
  sfu_red_op_e op64;
  logic [63:0] seed64, elem_data64, result64;
  logic [2:0] elem_lane64;
  logic busy64, done64;
  logic [4:0] flags64;
  logic [N-1:0][63:0] lane_partial64;
  logic [N-1:0] lane_valid64;
  sxrv_sfu_reduce #(.N_LANES(N), .EW(64)) dut64 (
      .clk_i(clk), .rst_ni(rst_n), .flush_i(1'b0),
      .start_i(start64), .op_i(op64), .seed_i(seed64),
      .elem_valid_i(elem_valid64), .elem_lane_i(elem_lane64),
      .elem_data_i(elem_data64), .elem_last_i(elem_last64),
      .busy_o(busy64), .done_o(done64), .result_o(result64), .flags_o(flags64),
      .lane_partial_o(lane_partial64), .lane_valid_o(lane_valid64)
  );

  int unsigned checks = 0, errors = 0;
  task automatic chk(input string name, input bit cond);
    checks++;
    if (!cond) begin errors++; $display("FAIL %0s", name); end
    else $display("PASS %0s", name);
  endtask

  function automatic logic [31:0] fadd_ref(input logic [31:0] a, input logic [31:0] b);
    return sxrv_pkg::sxrv_real_to_f32(
        sxrv_pkg::sxrv_f32_to_real(a) + sxrv_pkg::sxrv_f32_to_real(b));
  endfunction

  task automatic begin_red(input sfu_red_op_e o, input logic [31:0] s, input bit last);
    begin
      @(negedge clk);
      op = o; seed = s; start = 1'b1;
      elem_valid = 1'b0; elem_last = last; elem_lane = '0; elem_data = '0;
      @(negedge clk);
      start = 1'b0;
    end
  endtask

  task automatic send(input logic [31:0] d, input int lane, input bit last);
    begin
      elem_valid = 1'b1;
      elem_data  = d;
      elem_lane  = 3'(lane);
      elem_last  = last;
      @(negedge clk);
    end
  endtask

  task automatic finish_feed();
    begin
      elem_valid = 1'b0;
      elem_last  = 1'b0;
      elem_lane  = '0;
      elem_data  = '0;
    end
  endtask

  task automatic begin_red64(input sfu_red_op_e o, input logic [63:0] s, input bit last);
    begin
      @(negedge clk);
      op64 = o; seed64 = s; start64 = 1'b1;
      elem_valid64 = 1'b0; elem_last64 = last; elem_lane64 = '0; elem_data64 = '0;
      @(negedge clk);
      start64 = 1'b0;
    end
  endtask
  task automatic send64(input logic [63:0] d, input int lane, input bit last);
    begin
      elem_valid64 = 1'b1; elem_data64 = d; elem_lane64 = 3'(lane); elem_last64 = last;
      @(negedge clk);
    end
  endtask
  task automatic finish_feed64();
    begin
      elem_valid64 = 1'b0; elem_last64 = 1'b0; elem_lane64 = '0; elem_data64 = '0;
    end
  endtask
  task automatic wait_done64(output logic [63:0] res, output logic [4:0] fl);
    int unsigned n;
    begin
      n = 0;
      while (!done64 && n < 200) begin @(negedge clk); n++; end
      if (n >= 200) begin errors++; $display("FAIL 64-bit reduction timeout"); end
      res = result64; fl = flags64;
      @(negedge clk);
    end
  endtask

  task automatic wait_done(output logic [31:0] res, output logic [4:0] fl);
    int unsigned n;
    begin
      n = 0;
      while (!done && n < 200) begin @(negedge clk); n++; end
      if (n >= 200) begin errors++; $display("FAIL reduction timeout"); end
      res = result;
      fl  = flags;
      @(negedge clk);
    end
  endtask

  // Values for the ordered vs unordered differential: all are exact in binary32,
  // but associativity of the cancellation changes the result (48 vs 46).
  function automatic logic [31:0] diff_val(input int i);
    real v;
    begin
      if (i < 8)        v = (i == 0) ? 1.0e7 : 1.0;
      else if (i < 16)  v = (i == 8) ? -1.0e7 : 1.0;
      else if (i < 32)  v = 1.0;
      else if (i < 40)  v = -1.0e7;
      else if (i < 48)  v = 1.0e7;
      else              v = 1.0;
      return sxrv_pkg::sxrv_real_to_f32(v);
    end
  endfunction

  initial begin
    start = 1'b0; flush = 1'b0; op = SFU_RED_FREDUSUM; seed = '0;
    elem_valid = 1'b0; elem_last = 1'b0; elem_lane = '0; elem_data = '0;
    start64 = 1'b0; op64 = SFU_RED_REDSUM; seed64 = '0;
    elem_valid64 = 1'b0; elem_last64 = 1'b0; elem_lane64 = '0; elem_data64 = '0;
    repeat (3) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    // ---------------------------------------------------------- ordered FP32 sum
    begin
      logic [31:0] ref_seq, ref_lanes [0:N-1], ref_part [0:N-1], ref_tree;
      logic [31:0] got, p;
      logic [4:0] fl;
      int lane;
      bit parts_ok;
      ref_seq = 32'd0;
      for (int l = 0; l < N; l++) ref_lanes[l] = 32'd0;
      for (int i = 0; i < 64; i++) begin
        p = diff_val(i);
        ref_seq = fadd_ref(ref_seq, p);
        lane = i / E;
        ref_lanes[lane] = fadd_ref(ref_lanes[lane], p);
      end
      for (int l = 0; l < N; l++) ref_part[l] = ref_lanes[l];
      // balanced tree over lanes
      for (int l = 0; l < 4; l++) ref_lanes[l] = fadd_ref(ref_lanes[2*l], ref_lanes[2*l+1]);
      for (int l = 0; l < 2; l++) ref_lanes[l] = fadd_ref(ref_lanes[2*l], ref_lanes[2*l+1]);
      ref_tree = fadd_ref(ref_lanes[0], ref_lanes[1]);

      begin_red(SFU_RED_FREDOSUM, 32'd0, 1'b0);
      for (int i = 0; i < 64; i++) send(diff_val(i), i / E, (i == 63));
      finish_feed();
      wait_done(got, fl);
      chk("ordered FP sum matches strict element-order reference", got === ref_seq);
      chk("ordered FP sum flags are only NX on inexact sequential adds",
          (fl[FF_NV] == 1'b0) && (fl[FF_DZ] == 1'b0) &&
          (fl[FF_OF] == 1'b0) && (fl[FF_UF] == 1'b0));

      begin_red(SFU_RED_FREDUSUM, 32'd0, 1'b0);
      for (int i = 0; i < 64; i++) send(diff_val(i), i / E, (i == 63));
      finish_feed();
      wait_done(got, fl);
      chk("unordered FP sum matches lane-partial + balanced-tree reference", got === ref_tree);
      chk("ordered and unordered FP sums are observably different", ref_seq !== ref_tree);
      parts_ok = 1'b1;
      for (int l = 0; l < N; l++)
        if (lane_partial[l] !== ref_part[l]) parts_ok = 1'b0;
      chk("unordered FP sum exposes per-lane partials", parts_ok);
    end

    // ---------------------------------------------------------- FP max and min
    begin
      logic [31:0] got;
      logic [4:0] fl;
      begin_red(SFU_RED_FREDMAX, sxrv_pkg::sxrv_real_to_f32(-2.0), 1'b0);
      send(32'h8000_0000, 0, 1'b0); // -0
      send(32'h0000_0000, 1, 1'b0); // +0
      send(sxrv_pkg::sxrv_real_to_f32(-3.0), 2, 1'b1);
      finish_feed(); wait_done(got, fl);
      chk("FP max over [-2, -0, +0, -3] is +0", got === 32'h0000_0000);

      begin_red(SFU_RED_FREDMIN, sxrv_pkg::sxrv_real_to_f32(2.0), 1'b0);
      send(32'h0000_0000, 0, 1'b0);
      send(32'h8000_0000, 1, 1'b0);
      send(sxrv_pkg::sxrv_real_to_f32(3.0), 2, 1'b1);
      finish_feed(); wait_done(got, fl);
      chk("FP min over [2, +0, -0, 3] is -0", got === 32'h8000_0000);

      begin_red(SFU_RED_FREDMAX, 32'd0, 1'b0);
      send(32'h7FC0_0001, 3, 1'b0);
      send(sxrv_pkg::sxrv_real_to_f32(1.5), 4, 1'b1);
      finish_feed(); wait_done(got, fl);
      chk("FP max propagates canonical qNaN", got === 32'h7FC0_0000);

      begin_red(SFU_RED_FREDMIN, 32'd0, 1'b0);
      send(32'hFF80_0000, 5, 1'b0); // -Inf
      send(sxrv_pkg::sxrv_real_to_f32(1.5), 6, 1'b1);
      finish_feed(); wait_done(got, fl);
      chk("FP min over [-Inf, 1.5] is -Inf", got === 32'hFF80_0000);

      begin_red(SFU_RED_FREDMAX, 32'h3F80_0000, 1'b1);
      // vl = 0: result is the seed untouched
      wait_done(got, fl);
      chk("FP max with no elements returns the seed", got === 32'h3F80_0000);
    end

    // ---------------------------------------------------------- FP flags
    begin
      logic [31:0] got;
      logic [4:0] fl;
      begin_red(SFU_RED_FREDOSUM, sxrv_pkg::sxrv_real_to_f32(3.0e38), 1'b0);
      send(sxrv_pkg::sxrv_real_to_f32(3.0e38), 0, 1'b0);
      send(sxrv_pkg::sxrv_real_to_f32(3.0e38), 0, 1'b1);
      finish_feed(); wait_done(got, fl);
      chk("FP sum overflow is +Inf with OF|NX",
          (got === 32'h7F80_0000) && fl[FF_OF] && fl[FF_NX]);

      begin_red(SFU_RED_FREDOSUM, 32'h7F80_0000, 1'b0);
      send(32'hFF80_0000, 0, 1'b1);
      finish_feed(); wait_done(got, fl);
      chk("FP sum of +Inf and -Inf is qNaN with NV",
          (got === 32'h7FC0_0000) && fl[FF_NV]);

      begin_red(SFU_RED_FREDOSUM, 32'd0, 1'b0);
      send(32'h0000_0001, 1, 1'b1); // subnormal input -> FTZ, NX
      finish_feed(); wait_done(got, fl);
      chk("FP sum flushes a subnormal input to zero with NX",
          (got === 32'h0000_0000) && fl[FF_NX]);
    end

    // ---------------------------------------------------------- integer reductions
    begin
      sfu_red_op_e ops [0:7];
      logic [31:0] seed_i, got, want, v;
      logic [4:0] fl;
      ops[0] = SFU_RED_REDSUM;  ops[1] = SFU_RED_REDAND;
      ops[2] = SFU_RED_REDOR;   ops[3] = SFU_RED_REDXOR;
      ops[4] = SFU_RED_REDMIN;  ops[5] = SFU_RED_REDMAX;
      ops[6] = SFU_RED_REDMINU; ops[7] = SFU_RED_REDMAXU;
      for (int oi = 0; oi < 8; oi++) begin
        seed_i = 32'h8000_0005;
        want = seed_i;
        begin_red(ops[oi], seed_i, 1'b0);
        for (int i = 0; i < 64; i++) begin
          v = 32'h1000_0000 + 32'(i * 32'h0101_0101) ^ (32'(i) << (i % 16));
          if (i == 10) v = 32'h8000_0001; // sign boundary
          if (i == 11) v = 32'h7FFF_FFFF;
          case (ops[oi])
            SFU_RED_REDSUM:  want = want + v;
            SFU_RED_REDAND:  want = want & v;
            SFU_RED_REDOR:   want = want | v;
            SFU_RED_REDXOR:  want = want ^ v;
            SFU_RED_REDMIN:  want = ($signed(want) < $signed(v)) ? want : v;
            SFU_RED_REDMAX:  want = ($signed(want) > $signed(v)) ? want : v;
            SFU_RED_REDMINU: want = (want < v) ? want : v;
            SFU_RED_REDMAXU: want = (want > v) ? want : v;
            default: ;
          endcase
          send(v, i / E, (i == 63));
        end
        finish_feed(); wait_done(got, fl);
        chk($sformatf("integer reduction op %0d matches reference", oi),
            (got === want) && (fl === 5'd0));
      end
    end

    // ---------------------------------------------------------- EW=64 integer path
    begin
      logic [63:0] got64, want64, v64, seed64_i;
      logic [4:0] fl64;
      seed64_i = 64'h8000_0000_0000_0005;
      want64 = seed64_i;
      begin_red64(SFU_RED_REDSUM, seed64_i, 1'b0);
      for (int i = 0; i < 64; i++) begin
        v64 = 64'h1234_5678_9ABC_DEF0 + 64'(i * 17) ^ (64'(i) << (i % 32));
        want64 = want64 + v64;
        send64(v64, i / E, (i == 63));
      end
      finish_feed64(); wait_done64(got64, fl64);
      chk("EW=64 integer sum matches 64-bit modular reference",
          (got64 === want64) && (fl64 === 5'd0));

      seed64_i = 64'hFFFF_FFFF_FFFF_FFFE;
      want64 = seed64_i;
      begin_red64(SFU_RED_REDMIN, seed64_i, 1'b0);
      for (int i = 0; i < 64; i++) begin
        v64 = (i == 5) ? 64'h8000_0000_0000_0001 :
              ((i % 2 != 0) ? (64'h0000_0000_7FFF_FFFF - 64'(i)) : (64'h7FFF_FFFF_FFFF_FFF0 + 64'(i)));
        want64 = ($signed(want64) < $signed(v64)) ? want64 : v64;
        send64(v64, i / E, (i == 63));
      end
      finish_feed64(); wait_done64(got64, fl64);
      chk("EW=64 signed integer min matches reference",
          (got64 === want64) && (fl64 === 5'd0));
    end

    $display("SFU reduce: checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_sfu_reduce: %0d failure(s)", errors);
    $finish;
  end
endmodule
`endif
