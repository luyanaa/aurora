// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Bench for sxrv_mask_cache: 256-byte data capacity, physical-register + width + version
// tag, reuse hit, free/alloc/flush invalidation and same-cycle hit suppression.
`timescale 1ns/1ps
module tb_sxrv_mask_cache;
  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  logic flush = 0;
  logic free_valid = 0, alloc_valid = 0;
  logic [7:0] free_pr = 0, alloc_pr = 0, req_pr = 0, fill_pr = 0;
  logic [1:0] req_epg = 0, fill_epg = 0;
  logic hit, inval;
  logic [2047:0] data, fill_data;
  logic fill_valid = 0;
  // Port 1: the SFU's lookup and fill on the same one-entry cache.
  logic [7:0] req2_pr = 0, fill2_pr = 0;
  logic [1:0] req2_epg = 0, fill2_epg = 0;
  logic hit2;
  logic [2047:0] data2, fill2_data;
  logic fill2_valid = 0;
  int checks = 0, errors = 0;
  task chk(input string what, input bit ok);
    checks++;
    if (!ok) begin errors++; $display("  FAIL %s", what); end
  endtask

  sxrv_mask_cache dut (
      .clk_i(clk), .rst_ni(rst_n), .flush_i(flush),
      .free_valid_i(free_valid), .free_pr_i(free_pr),
      .alloc_valid_i(alloc_valid), .alloc_pr_i(alloc_pr),
      .req_pr_i(req_pr), .req_epg_i(req_epg), .hit_o(hit), .data_o(data),
      .req2_pr_i(req2_pr), .req2_epg_i(req2_epg), .hit2_o(hit2), .data2_o(data2),
      .fill_valid_i(fill_valid), .fill_pr_i(fill_pr), .fill_epg_i(fill_epg),
      .fill_data_i(fill_data),
      .fill2_valid_i(fill2_valid), .fill2_pr_i(fill2_pr), .fill2_epg_i(fill2_epg),
      .fill2_data_i(fill2_data),
      .inval_o(inval)
  );

  task automatic fill(input logic [7:0] pr, input logic [1:0] epg, input logic [2047:0] d);
    begin
      @(negedge clk);
      fill_valid = 1'b1; fill_pr = pr; fill_epg = epg; fill_data = d;
      @(posedge clk);
      @(negedge clk);
      fill_valid = 1'b0;
    end
  endtask

  // The same fill, but through port 1: the SFU's side of the shared cache.
  task automatic fill2(input logic [7:0] pr, input logic [1:0] epg, input logic [2047:0] d);
    begin
      @(negedge clk);
      fill2_valid = 1'b1; fill2_pr = pr; fill2_epg = epg; fill2_data = d;
      @(posedge clk);
      @(negedge clk);
      fill2_valid = 1'b0;
    end
  endtask

  logic [2047:0] d1, d2;
  initial begin
    d1 = {2048{1'b0}};
    d1[63:0] = 64'hDEAD_BEEF_1234_5678;
    d1[2047:1984] = 64'hCAFE_BABE_F00D_0001;
    d2 = ~d1;
    fill_data = '0;
    repeat (2) @(posedge clk);
    rst_n = 1;
    @(negedge clk);
    chk("reset: no hit", !hit);

    fill(8'd5, 2'd3, d1);
    req_pr = 8'd5; req_epg = 2'd3; #1;
    chk("fill PR5 epg3 hits with stored data", hit && data == d1);
    req_epg = 2'd2; #1;
    chk("different SEW tag misses", !hit);
    req_pr = 8'd6; req_epg = 2'd3; #1;
    chk("different physical PR misses", !hit);

    // A free of another PR does not invalidate the cached entry.
    @(negedge clk); free_pr = 8'd6; free_valid = 1'b1; #1;
    chk("free other PR is no invalidation", !inval);
    @(negedge clk); free_valid = 1'b0;
    req_pr = 8'd5; req_epg = 2'd3; #1;
    chk("unrelated free leaves cached entry valid", hit);

    // Releasing the cached PR invalidates it, and a same-cycle lookup must not hit.
    @(negedge clk); free_pr = 8'd5; free_valid = 1'b1; #1;
    chk("free cached PR pulses invalidation", inval);
    req_pr = 8'd5; req_epg = 2'd3; #1;
    chk("same-cycle free suppresses the lookup hit", !hit);
    @(negedge clk); free_valid = 1'b0;
    req_pr = 8'd5; req_epg = 2'd3; #1;
    chk("freed cached PR misses afterwards", !hit);

    // Refill, then an alloc/reuse of the same PR invalidates it.
    fill(8'd5, 2'd3, d2);
    req_pr = 8'd5; req_epg = 2'd3; #1;
    chk("refill hits new data", hit && data == d2);
    @(negedge clk); alloc_pr = 8'd5; alloc_valid = 1'b1; #1;
    chk("reuse/alloc of cached PR pulses invalidation", inval);
    chk("same-cycle alloc suppresses the lookup hit", !hit);
    @(negedge clk); alloc_valid = 1'b0;
    req_pr = 8'd5; req_epg = 2'd3; #1;
    chk("reused cached PR misses afterwards", !hit);

    // A fill into a register allocated/released on the same edge is discarded.
    @(negedge clk);
    fill_pr = 8'd7; fill_epg = 2'd1; fill_data = d1; fill_valid = 1'b1;
    alloc_pr = 8'd7; alloc_valid = 1'b1; #1;
    chk("same-cycle alloc of the fill PR pulses invalidation", inval);
    @(posedge clk); @(negedge clk); fill_valid = 1'b0; alloc_valid = 1'b0;
    req_pr = 8'd7; req_epg = 2'd1; #1;
    chk("discarded fill does not leave a hit", !hit);

    // Exception recovery / kill invalidates, and is counted only when a valid entry is lost.
    fill(8'd5, 2'd1, d1);
    req_pr = 8'd5; req_epg = 2'd1; #1;
    chk("entry valid before flush", hit);
    @(negedge clk); flush = 1'b1; #1;
    chk("flush pulses invalidation", inval);
    chk("flush suppresses same-cycle lookup hit", !hit);
    @(negedge clk); flush = 1'b0;
    #1;
    chk("entry misses after flush", !hit);
    @(negedge clk); flush = 1'b1; #1;
    chk("flush with an invalid cache is not an invalidation event", !inval);
    @(negedge clk); flush = 1'b0;
    fill(8'd5, 2'd1, d2);
    req_pr = 8'd5; req_epg = 2'd1; #1;
    chk("entry works after post-flush refill", hit && data == d2);

    // ------------------------------------------------------------------
    // Port 1: the SFU's side of the shared cache.  One entry behind two
    // ports, so a fill on one port is what the other port finds.
    // ------------------------------------------------------------------
    fill2(8'd9, 2'd1, d1);
    req_pr = 8'd9; req_epg = 2'd1; #1;
    chk("port 1 fill is visible to port 0", hit && data == d1);
    req2_pr = 8'd9; req2_epg = 2'd1; #1;
    chk("port 1 sees its own fill", hit2 && data2 == d1);
    req2_epg = 2'd2; #1;
    chk("port 1 tag mismatch misses", !hit2);
    req2_epg = 2'd1; #1;
    req_pr = 8'd10; req_epg = 2'd1; #1;
    chk("port 0 miss does not disturb the port 1 hit", hit2 && !hit);
    req_pr = 8'd9; req_epg = 2'd1; #1;

    // A fill on port 0 is what port 1 finds.
    fill(8'd11, 2'd2, d2);
    req2_pr = 8'd11; req2_epg = 2'd2; #1;
    chk("port 0 fill is visible to port 1", hit2 && data2 == d2);
    req_pr = 8'd9; req_epg = 2'd1; #1;
    chk("the replaced entry is gone for port 0", !hit);

    // Releasing the cached PR drops the entry whichever port installed it.
    fill2(8'd9, 2'd1, d1);
    req2_pr = 8'd9; req2_epg = 2'd1; #1;
    chk("port 1 fill is live again", hit2);
    @(negedge clk); free_pr = 8'd9; free_valid = 1'b1; #1;
    chk("free of a port 1 entry pulses invalidation", inval);
    req2_pr = 8'd9; req2_epg = 2'd1; #1;
    chk("same-cycle free suppresses the port 1 hit", !hit2);
    @(negedge clk); free_valid = 1'b0;
    req2_pr = 8'd9; req2_epg = 2'd1; #1;
    chk("freed port 1 entry misses afterwards", !hit2);

    // A fill on port 1 into a register allocated on the same edge is discarded.
    @(negedge clk);
    fill2_pr = 8'd12; fill2_epg = 2'd1; fill2_data = d1; fill2_valid = 1'b1;
    alloc_pr = 8'd12; alloc_valid = 1'b1; #1;
    chk("same-cycle alloc of a port 1 fill pulses invalidation", inval);
    @(posedge clk); @(negedge clk); fill2_valid = 1'b0; alloc_valid = 1'b0;
    req2_pr = 8'd12; req2_epg = 2'd1; #1;
    chk("discarded port 1 fill leaves no hit", !hit2);

    // Two fills in the same cycle: port 0 wins, by definition rather than by
    // whichever order the assignments happened to be written in.
    @(negedge clk);
    fill_valid = 1'b1; fill_pr = 8'd13; fill_epg = 2'd0; fill_data = d1;
    fill2_valid = 1'b1; fill2_pr = 8'd14; fill2_epg = 2'd0; fill2_data = d2;
    @(posedge clk); @(negedge clk);
    fill_valid = 1'b0; fill2_valid = 1'b0;
    req_pr = 8'd13; req_epg = 2'd0; #1;
    chk("a same-cycle double fill keeps port 0's tag", hit && data == d1);
    req2_pr = 8'd14; req2_epg = 2'd0; #1;
    chk("the losing same-cycle fill is not installed", !hit2);
    req2_pr = 8'd13; req2_epg = 2'd0; #1;
    chk("port 1 sees the winning tag", hit2 && data2 == d1);

    // A flush drops the entry for both ports.
    @(negedge clk); flush = 1'b1; #1;
    req_pr = 8'd13; req_epg = 2'd0; #1;
    chk("flush suppresses the port 0 hit", !hit);
    req2_pr = 8'd13; req2_epg = 2'd0; #1;
    chk("flush suppresses the port 1 hit", !hit2);
    @(negedge clk); flush = 1'b0; #1;
    req2_pr = 8'd13; req2_epg = 2'd0; #1;
    chk("the entry is gone for both ports after a flush", !hit && !hit2);

    $display("");
    $display("mask-cache: checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_mask_cache");
    else             $display("FAIL tb_sxrv_mask_cache");
    $finish;
  end
endmodule
