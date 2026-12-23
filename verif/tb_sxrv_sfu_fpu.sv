// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Real-cvfpu handshake and exception checks for the Path A FP macro wrapper.
// Complements tb_sxrv_sfu_micro (micro-FSM + 1586 vectors) and
// tb_sxrv_core -GSFU_MODE_MICRO=1 (backend serialisation / kill / ownership):
// this bench uses a two-stage cvfpu output wrapper to force multi-cycle
// results, backpressure, outstanding-FMA flush, non-default frm and fflags.
`ifndef TB_SXRV_SFU_FPU_SV
`define TB_SXRV_SFU_FPU_SV
module tb_sxrv_sfu_fpu;
  logic clk = 1'b0, rst_n = 1'b0;
  always #2 clk = ~clk;

  logic flush, valid, ready_i;
  logic [1:0] op;
  logic [2:0] fmt;
  logic [2:0] rm;
  logic [63:0] a, b, c, result;
  logic [4:0] status;
  logic ready, valid_o;

  sxrv_fp_macro #(
      .LATENCY       (4),
      .FP_PIPE_REGS  (0),
      .FP_OUT_STAGES (2)
  ) dut (
      .clk_i(clk), .rst_ni(rst_n), .flush_i(flush),
      .valid_i(valid), .ready_o(ready), .op_i(op), .fmt_i(fmt), .rm_i(rm),
      .a_i(a), .b_i(b), .c_i(c),
      .valid_o(valid_o), .ready_i(ready_i), .result_o(result), .status_o(status)
  );

  int unsigned checks = 0, errors = 0;
  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin errors++; $display("FAIL %0s", name); end
    else $display("PASS %0s", name);
  endtask

  task automatic idle_reset();
    begin
      @(negedge clk); rst_n = 1'b0; flush = 1'b0; valid = 1'b0;
      ready_i = 1'b1; op = 0; fmt = 0; rm = 0; a = 0; b = 0; c = 0;
      repeat (3) @(negedge clk);
      rst_n = 1'b1;
      repeat (2) @(negedge clk);
    end
  endtask

  // Push one operation while ready_i is low so result stays visible; return latency
  // from the acceptance edge to valid_o, the captured result/status.
  task automatic push_hold(input logic [1:0] o, input logic [2:0] f, input logic [2:0] r,
                           input logic [63:0] va, vb, vc,
                           output logic [63:0] res, output logic [4:0] st,
                           output int unsigned lat);
    int unsigned n;
    begin
      @(negedge clk);
      ready_i = 1'b0; valid = 1'b1; op = o; fmt = f; rm = r; a = va; b = vb; c = vc;
      do @(negedge clk); while (!ready);
      // The next posedge accepts; drop valid after it so only one op is issued.
      @(posedge clk);
      #0.5 valid = 1'b0;
      lat = 0;
      while (!valid_o && lat < 30) begin @(negedge clk); lat++; end
      res = result; st = status;
      @(negedge clk);
    end
  endtask

  task automatic drain_output();
    begin
      @(negedge clk); ready_i = 1'b1;
      @(posedge clk);
      @(negedge clk);
      while (valid_o) begin @(posedge clk); @(negedge clk); end
    end
  endtask

  initial begin
    idle_reset();

    // 1. Multi-cycle result (OUT_STAGES=2) and packed FP32 arithmetic.
    begin
      logic [63:0] res; logic [4:0] st; int unsigned lat;
      push_hold(2'b00, 2'd2, 3'b000,
                {32'h4000_0000, 32'h3F80_0000}, // 2.0, 1.0
                {32'h40C0_0000, 32'h4080_0000}, // 6.0, 4.0
                64'd0, res, st, lat);
      check("FPU macro: two-stage cvfpu output is multi-cycle", lat >= 2);
      check("FPU macro: packed FP32 add result exact",
            res === {32'h4100_0000, 32'h40A0_0000}); // 8.0, 5.0
      check("FPU macro: exact add status is zero", st === 5'd0);
      drain_output();
      check("FPU macro: output drains under ready_i", !valid_o);
    end

    // 2. Backpressure / credit: fill with ready_i low, ready_o must drop after the
    //    four-entry wrapper credit, valid_o must hold, then all accepted results drain.
    begin
      int unsigned accepted, returned, n;
      bit ok;
      accepted = 0; returned = 0; ok = 1'b1;
      @(negedge clk);
      ready_i = 1'b0; valid = 1'b1; op = 2'b00; fmt = 2'd0; rm = 3'b000;
      a = 64'h3FF0_0000_0000_0000; // 1.0
      b = 64'h4000_0000_0000_0000; // 2.0
      c = 64'd0;
      for (n = 0; n < 14; n++) begin
        @(posedge clk);
        if (valid && ready) accepted++;
        @(negedge clk);
      end
      check("FPU macro: backpressure accepts up to the credit depth", accepted == 4);
      check("FPU macro: ready_o deasserts under backpressure", !ready);
      check("FPU macro: valid_o held while backpressured", valid_o);
      valid = 1'b0;
      // Hold one more cycle to prove the head is stable.
      repeat (3) @(negedge clk);
      check("FPU macro: valid_o and result remain stable under backpressure",
            valid_o && (result === 64'h4008_0000_0000_0000)); // 3.0
      ready_i = 1'b1;
      for (n = 0; n < 40 && (valid_o || returned < accepted); n++) begin
        @(posedge clk);
        if (valid_o && ready_i) begin
          returned++;
          if (result !== 64'h4008_0000_0000_0000) ok = 1'b0;
        end
        @(negedge clk);
      end
      check("FPU macro: every accepted under-pressure result drains in order",
            (returned == accepted) && ok);
      check("FPU macro: ready_o recovers after drain", ready);
    end

    // 3. Flush while operations are outstanding in the cvfpu wrapper.
    begin
      int unsigned accepted, n;
      logic [63:0] res; logic [4:0] st; int unsigned lat;
      accepted = 0;
      @(negedge clk);
      ready_i = 1'b0; valid = 1'b1; op = 2'b00; fmt = 2'd0; rm = 3'b000;
      a = 64'h3FF0_0000_0000_0000; b = 64'h4000_0000_0000_0000; c = 64'd0;
      for (n = 0; n < 3; n++) begin
        @(posedge clk);
        if (valid && ready) accepted++;
        @(negedge clk);
      end
      check("FPU macro: operations are outstanding before flush", accepted == 3);
      @(negedge clk);
      valid = 1'b0; flush = 1'b1;
      @(posedge clk);
      @(negedge clk);
      flush = 1'b0; ready_i = 1'b1;
      @(negedge clk);
      check("FPU macro: flush drops all outstanding results", !valid_o);
      push_hold(2'b00, 2'd2, 3'b000, {32'h4000_0000, 32'h3F80_0000},
                {32'h4000_0000, 32'h3F80_0000}, 64'd0, res, st, lat);
      check("FPU macro: first operation after flush works",
            (res === {32'h4080_0000, 32'h4000_0000}) && (st === 5'd0)); // 4.0, 2.0
      drain_output();
    end

    // 3b. True fused multiply-add (single rounding) in packed FP32.  The product
    //     (1+2^-23)^2 is 1+2^-22+2^-46, which a non-fused multiply-add rounds to
    //     1+2^-22; adding -(1+2^-22) then loses the 2^-46.  A fused FMA keeps it
    //     as 2^-46 (0x2880_0000) in both packed halves.
    begin
      logic [63:0] res; logic [4:0] st; int unsigned lat;
      push_hold(2'b11, 2'd2, 3'b000,
                {32'h3F80_0001, 32'h3F80_0001}, // a = 1+2^-23
                {32'h3F80_0001, 32'h3F80_0001}, // b = 1+2^-23
                {32'hBF80_0002, 32'hBF80_0002}, // c = -(1+2^-22)
                res, st, lat);
      check("FPU macro: packed FP32 FMA is truly fused in both halves",
            res === {32'h2880_0000, 32'h2880_0000});
      drain_output();
    end

    // 3c. Fused FP32 FMA exception flags: an inexact fused result sets NX.
    begin
      logic [63:0] res; logic [4:0] st; int unsigned lat;
      push_hold(2'b11, 2'd2, 3'b000,
                {32'h3F80_0001, 32'h3F80_0001},
                {32'h3F80_0001, 32'h3F80_0001},
                {32'd0, 32'd0}, res, st, lat);
      check("FPU macro: packed FP32 FMA result is the rounded product",
            res === {32'h3F80_0002, 32'h3F80_0002});
      check("FPU macro: packed FP32 inexact FMA reports NX", st === 5'b00001);
      drain_output();
    end

    // 4. Exception flags from cvfpu propagate through the macro port.
    begin
      logic [63:0] res; logic [4:0] st; int unsigned lat;
      push_hold(2'b10, 2'd0, 3'b000, 64'h7FEF_FFFF_FFFF_FFFF,
                64'h4000_0000_0000_0000, 64'd0, res, st, lat);
      check("FPU macro: FP64 overflow sets +Inf with OF|NX",
            (res === 64'h7FF0_0000_0000_0000) && (st === 5'b00101));
      drain_output();
    end

    // 5. Non-default rounding mode (RUP) is honoured.
    begin
      logic [63:0] res; logic [4:0] st; int unsigned lat;
      push_hold(2'b00, 2'd0, 3'b011, 64'h3FF0_0000_0000_0000,
                64'h3CA0_0000_0000_0000, 64'd0, res, st, lat); // 1 + 2^-53
      check("FPU macro: RUP rounds 1+2^-53 upward with NX",
            (res === 64'h3FF0_0000_0000_0001) && (st === 5'b00001));
      drain_output();
    end

    $display("SFU FPU macro: checks=%0d errors=%0d", checks, errors);
    if (errors != 0) $fatal(1, "tb_sxrv_sfu_fpu: %0d failure(s)", errors);
    $finish;
  end
endmodule
`endif
