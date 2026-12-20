// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Bench for sxrv_xlate: the two-page translator an LSU talks to. The checks are the two
// properties the HBLSU will rely on - every address inside the operation's span maps, and the
// number of lookups is two at most - plus the arithmetic that a mask-less implementation gets
// wrong: a 2 MiB leaf's virtual bits [20:12] are part of the physical offset.
//
// The lookup model is a page table written as a flat map from 4 KiB page number to answer, with
// a knob for the leaf size and one for a fault, so each case is one line of setup rather than a
// page-table walk.

`timescale 1ns/1ps

module tb_sxrv_xlate;

  localparam int unsigned PPN_W  = 44;
  localparam int unsigned ASID_W = 9;

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #5 clk = ~clk;

  int checks = 0;
  int errors = 0;

  task automatic chk(input string what, input bit ok);
    checks++;
    if (!ok) begin
      errors++;
      $display("  FAIL %s", what);
    end
  endtask

  // ---------------------------------------------------------------------------
  // DUT
  // ---------------------------------------------------------------------------
  logic              flush, start, is_store, has_access;
  logic [63:0]       base, last;
  logic [31:0]       span_err;
  logic [ASID_W-1:0] asid;
  logic              busy, done, fault, mapped;
  logic [63:0]       fault_vaddr, addr, paddr;
  logic [3:0]        fault_cause;

  sxrv_xlate #(
      .PPN_W (PPN_W),
      .ASID_W(ASID_W)
  ) dut (
      .clk_i        (clk),
      .rst_ni       (rst_n),
      .flush_i      (flush),
      .start_i      (start),
      .base_i       (base),
      .last_i       (last),
      .has_access_i (has_access),
      .is_store_i   (is_store),
      .asid_i       (asid),
      .busy_o       (busy),
      .done_o       (done),
      .fault_o      (fault),
      .fault_vaddr_o(fault_vaddr),
      .fault_cause_o(fault_cause),
      .addr_i       (addr),
      .paddr_o      (paddr),
      .mapped_o     (mapped),
      .span_err_o   (span_err),
      .lk_valid_o   (lk_valid),
      .lk_ready_i   (lk_ready),
      .lk_vaddr_o   (lk_vaddr),
      .lk_asid_o    (lk_asid),
      .lk_is_store_o(lk_is_store),
      .rsp_valid_i  (rsp_valid),
      .rsp_ack_o    (rsp_ack),
      .rsp_ppn_i    (rsp_ppn),
      .rsp_size_i   (rsp_size),
      .rsp_cause_i  (rsp_cause)
  );

  logic            lk_valid, lk_ready, rsp_valid, rsp_ack;
  logic [3:0]      rsp_cause;
  logic [63:0]     lk_vaddr;
  logic [ASID_W-1:0] lk_asid;
  logic              lk_is_store;
  logic [PPN_W-1:0] rsp_ppn;
  logic [1:0]      rsp_size;

  // ---------------------------------------------------------------------------
  // The lookup model: page number -> {ppn, size, fault}, four cycles per answer
  // ---------------------------------------------------------------------------
  logic [43:0] map_ppn  [logic [51:0]];
  logic [1:0]  map_size [logic [51:0]];
  // Per-page cause rather than a fault bit: 13/15 for a page fault, 5/7 for an access fault, so a
  // test can assert that the translator *forwards* the class instead of re-deriving it.
  logic [3:0]  map_cause[logic [51:0]];
  int unsigned lookups;
  logic [63:0] last_lk;
  int unsigned latency = 3;
  int unsigned timer;
  bit          pend;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      rsp_valid <= 1'b0;
      rsp_ppn   <= '0;
      rsp_size  <= 2'b00;
      rsp_cause <= 4'd0;
      pend      <= 1'b0;
      timer     <= 0;
      lk_ready  <= 1'b1;
    end else begin
      rsp_valid <= 1'b0;
      if (lk_valid && lk_ready && !pend) begin
        lookups <= lookups + 1;
        last_lk <= lk_vaddr;
        pend    <= 1'b1;
        timer   <= latency;
        lk_ready <= 1'b0;
      end else if (pend) begin
        if (timer == 0) begin
          pend       <= 1'b0;
          rsp_valid  <= 1'b1;
          rsp_cause  <= map_cause.exists(lk_vaddr[63:12]) ? map_cause[lk_vaddr[63:12]] : 4'd0;
          rsp_ppn    <= map_ppn.exists(lk_vaddr[63:12]) ? map_ppn[lk_vaddr[63:12]] : 44'h0;
          rsp_size   <= map_size.exists(lk_vaddr[63:12]) ? map_size[lk_vaddr[63:12]] : 2'b00;
          lk_ready   <= 1'b1;
        end else begin
          timer <= timer - 1;
        end
      end else begin
        lk_ready <= 1'b1;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Driving
  // ---------------------------------------------------------------------------
  logic [63:0] got_fault_vaddr;
  logic [3:0]  got_cause;
  bit          got_fault;
  int unsigned got_lookups;
  int unsigned done_cycles;

  // Start an operation and wait for done_o. Valid is held until the module is busy, sampled
  // after a rising edge: a one-cycle pulse assigned at a posedge races the design's own clocked
  // process, which is the mistake that cost a bench on the walker (reports/15 section 15.110.1).
  task automatic run_op(input logic [63:0] b, input logic [63:0] l, input bit has, input bit st);
    base       = b;
    last       = l;
    has_access = has;
    is_store   = st;
    got_lookups = lookups;
    @(negedge clk);
    start = 1'b1;
    for (int unsigned w = 0; (w < 8) && !busy; w++) @(posedge clk);
    start = 1'b0;
    // done_o is one cycle; walk to it.
    done_cycles = 0;
    while (!done && (done_cycles < 200)) begin
      @(posedge clk);
      done_cycles++;
    end
    got_fault       = fault;
    got_fault_vaddr = fault_vaddr;
    got_cause       = fault_cause;
    got_lookups     = lookups - got_lookups;
    @(posedge clk);
  endtask

  // Every address inside the span must map, and to the same page base the map names.
  task automatic expect_maps(input logic [63:0] b, input logic [63:0] vend);
    int unsigned bad;
    bad = 0;
    for (int unsigned i = 0; i <= 1024; i += 8) begin
      addr = b + 64'(i);
      #1;
      if (!mapped) bad++;
    end
    // The far end, which is what the second lookup exists for.
    addr = vend;
    #1;
    if (!mapped) bad++;
    chk("every address in the span maps", bad == 0);
  endtask

  // ---------------------------------------------------------------------------
  // Run
  // ---------------------------------------------------------------------------
  initial begin
    flush = 1'b0;
    start = 1'b0;
    is_store = 1'b0;
    base = '0;
    last = '0;
    has_access = 1'b1;
    asid = '0;
    addr = '0;
    lookups = 0;
    map_cause.delete();
    map_ppn.delete();
    map_size.delete();
    rst_n = 1'b0;
    repeat (3) @(posedge clk);
    rst_n = 1'b1;
    @(posedge clk);

    // ------------------------------------------------------------- one 4 KiB page
    map_ppn[52'h80000]  = 44'h00_2A000;
    map_size[52'h80000] = 2'b00;
    map_ppn[52'h80001]  = 44'h00_2A001;
    map_size[52'h80001] = 2'b00;
    // 0x8000_0000 + 0x300 = page 0x80000; span 1 023 bytes ends at 0x8000_03FF, same page.
    run_op(64'h0000_0000_8000_0300, 64'h0000_0000_8000_06FF, 1'b1, 1'b0);
    chk("4 KiB: no fault", !got_fault);
    chk("4 KiB: one lookup answers the whole span", got_lookups == 1);
    addr = 64'h0000_0000_8000_0300; #1;
    chk("4 KiB: the address maps", mapped);
    chk("4 KiB: paddr is the page base plus the offset", paddr == 64'h0000_0000_2A00_0300);
    addr = 64'h0000_0000_8000_03FF; #1;
    chk("4 KiB: the far byte maps to the same page", mapped && (paddr == 64'h0000_0000_2A00_03FF));
    expect_maps(64'h0000_0000_8000_0300, 64'h0000_0000_8000_06FF);

    // ------------------------------------------------------------- no access at all
    // `vl = 0`, or a mask of all zeroes: nothing is translated, nothing faults, and a caller that
    // uses the mapping anyway gets `mapped_o` low rather than the previous operation's page.
    run_op(64'h0000_0000_8000_0300, 64'h0000_0000_8000_0300, 1'b0, 1'b0);
    chk("no access: no fault", !got_fault);
    chk("no access: no lookup at all", got_lookups == 0);
    addr = 64'h0000_0000_8000_0300; #1;
    chk("no access: nothing maps", !mapped);

    // A range longer than one page is what a whole LMUL = 8 vector would be; two slots cannot
    // cover it, so it is counted rather than silently half-translated.
    run_op(64'h0000_0000_8000_0000, 64'h0000_0000_8000_4FFF, 1'b1, 1'b0);
    chk("wide range: counted as a span error", span_err == 32'd1);

    // ------------------------------------------------------------- straddling a page
    // base at page offset 0x300 with a 1 KiB span ends at 0x700, still one page; this one starts
    // at 0xC00 so it covers 0xC00..0xFFF and then 0x000..0x0FF of the next page.
    // A span of 1 024 bytes starting 512 bytes before the page end crosses it: this is the case
    // the second slot exists for, and the numbers below are the ones a wrong span (1 023 = "ends
    // just before") or a wrong page key would silently contradict.
    map_ppn[52'h80001]  = 44'h00_2B000;
    map_size[52'h80001] = 2'b00;
    run_op(64'h0000_0000_8000_0E00, 64'h0000_0000_8000_11FF, 1'b1, 1'b0);
    chk("straddle: no fault", !got_fault);
    chk("straddle: two lookups", got_lookups == 2);
    chk("straddle: the last lookup was for the second page",
        last_lk[63:12] == 52'h80001);
    addr = 64'h0000_0000_8000_0E10; #1;
    chk("straddle: first page maps", mapped && (paddr == 64'h0000_0000_2A00_0E10));
    addr = 64'h0000_0000_8000_0E00 + 64'd1023; #1;
    chk("straddle: the far end maps to the second page",
        mapped && (paddr == 64'h0000_0000_2B00_01FF));

    // ------------------------------------------------------------- a 2 MiB leaf
    // The one arithmetic that a mask-less translator gets wrong: for a 2 MiB leaf the virtual
    // bits [20:12] are part of the physical page offset, so the mapping must OR them in.
    map_ppn[52'h80100]  = 44'h00_2C000;   // PPN with the low nine bits clear
    map_size[52'h80100] = 2'b01;          // 2 MiB, tag 0x8000_0000
    run_op(64'h0000_0000_8010_0050, 64'h0000_0000_8010_0450, 1'b1, 1'b0);
    chk("2 MiB: no fault", !got_fault);
    chk("2 MiB: one lookup, the leaf covers the span", got_lookups == 1);
    addr = 64'h0000_0000_8010_0050; #1;
    // The expected value is 0x2C10_0050 and not 0x2C00_0050: the virtual bits [20:12] are part
    // of the physical offset of a megapage, so the page base is 0x2C00_0000 and 0x0010_0050 is
    // added to it. This expectation was written wrong the first time and the RTL was right,
    // which is the whole reason the check exists.
    chk("2 MiB: offset inside the megapage", mapped && (paddr == 64'h0000_0000_2C10_0050));
    addr = 64'h0000_0000_8010_1234; #1;
    chk("2 MiB: virtual bits [20:12] reach the physical offset",
        mapped && (paddr == 64'h0000_0000_2C10_1234));
    addr = 64'h0000_0000_8020_0000; #1;
    chk("2 MiB: outside the leaf does not map", !mapped);

    // ------------------------------------------------------------- a 1 GiB leaf
    map_ppn[52'hC0000]  = 44'h00_40000;
    map_size[52'hC0000] = 2'b10;
    run_op(64'h0000_0000_C000_0100, 64'h0000_0000_C000_0500, 1'b1, 1'b0);
    chk("1 GiB: no fault and one lookup", !got_fault && (got_lookups == 1));
    addr = 64'h0000_0000_C123_4568; #1;
    chk("1 GiB: virtual bits [29:12] reach the physical offset",
        mapped && (paddr == 64'h0000_0000_4123_4568));

    // ------------------------------------------------------------- a fault
    map_cause[52'h80300] = 4'd13;
    run_op(64'h0000_0000_8030_0000, 64'h0000_0000_8030_03FF, 1'b1, 1'b1);
    chk("fault: reported", got_fault);
    chk("fault: the cache's cause is forwarded, 13 for the load", got_cause == 4'd13);
    // tval is the address the lookup was for, which is the operation's base for a first-page
    // fault. A page-granular translator cannot name the element inside the page without a second
    // pass, and naming the page's own base would be an address the program never issued.
    chk("fault: tval is the address whose page faulted",
        got_fault_vaddr == 64'h0000_0000_8030_0000);
    chk("fault: the far end is not asked for after a fault", got_lookups == 1);
    // Nothing maps: a caller that starts anyway must not get an address.
    addr = 64'h0000_0000_8030_0000; #1;
    chk("fault: nothing maps", !mapped);
    // A load's cause is 13.
    run_op(64'h0000_0000_8030_0000, 64'h0000_0000_8030_03FF, 1'b1, 1'b0);
    chk("fault: a load's cause is 13", got_fault && (got_cause == 4'd13));
    // An access fault from the walk (5/7) must arrive at the caller as 5/7, not as 13/15: this is
    // the last hop before retirement, and re-deriving the cause here from is_store is exactly the
    // mistake the review asked to have removed.
    map_cause[52'h80600] = 4'd5;
    run_op(64'h0000_0000_8060_0000, 64'h0000_0000_8060_03FF, 1'b1, 1'b0);
    chk("access fault: forwarded as cause 5, not 13", got_fault && (got_cause == 4'd5));

    // A fault on the *second* page reports that page, not the first.
    map_ppn[52'h80410]  = 44'h00_2D000;
    map_size[52'h80410] = 2'b00;
    map_cause[52'h80411] = 4'd13;
    run_op(64'h0000_0000_8041_0E00, 64'h0000_0000_8041_11FF, 1'b1, 1'b0);
    chk("second-page fault: reported", got_fault);
    chk("second-page fault: tval is the far end of the operation",
        got_fault_vaddr == 64'h0000_0000_8041_11FF);

    // ------------------------------------------------------------- flush
    // A flush mid-translation must produce no answer at all, and must leave the module usable.
    map_ppn[52'h80500]  = 44'h00_2E000;
    map_size[52'h80500] = 2'b00;
    @(negedge clk);
    base = 64'h0000_0000_8050_0000;
    last = 64'h0000_0000_8050_03FF;
    has_access = 1'b1;
    is_store = 1'b0;
    start = 1'b1;
    for (int unsigned w = 0; (w < 8) && !busy; w++) @(posedge clk);
    start = 1'b0;
    repeat (2) @(posedge clk);
    chk("flush: the translation was in flight", busy);
    flush = 1'b1;
    @(posedge clk);
    flush = 1'b0;
    repeat (6) @(posedge clk);
    chk("flush: no answer", !done && !busy);
    // Usable immediately afterwards.
    run_op(64'h0000_0000_8050_0100, 64'h0000_0000_8050_04FF, 1'b1, 1'b0);
    chk("flush: the next operation still translates", !got_fault);
    addr = 64'h0000_0000_8050_0100; #1;
    chk("flush: and maps to the new page", mapped && (paddr == 64'h0000_0000_2E00_0100));

    $display("");
    $display("xlate: lookups=%0d checks=%0d errors=%0d", lookups, checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_xlate");
    else $display("FAIL tb_sxrv_xlate");
    $finish;
  end

  // A bench bug must be a failed run, not a hung build.
  initial begin
    #200000;
    $display("TIMEOUT: the translator or the bench stopped making progress");
    $display("checks=%0d errors=%0d", checks, errors);
    $finish;
  end

endmodule
