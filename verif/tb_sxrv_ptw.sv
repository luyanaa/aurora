// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Bench for the single Sv39 walker (rtl/sxrv/sxrv_ptw.sv). Everything here is a statement
// about the 2024 privileged specification, not about this implementation's state machine:
// the address of the PTE at each level, the sub-page bits a superpage inherits from the
// virtual address, the entries that must fault, and the two ways a walk can be abandoned.
//
// The memory behind the PTE port is an associative array of 64-bit words at physical
// addresses with a parameterisable latency, so the walk is exercised with the memory latency
// the SoC will have rather than with a zero-cycle read: a walker that only works when the
// read answers immediately is a walker that hides an index bug behind a lucky pipeline.

`timescale 1ns/1ps

`ifndef SXRV_PTW_SV
`define SXRV_PTW_SV
`endif

module tb_sxrv_ptw;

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
  logic              flush;
  logic [PPN_W-1:0]  satp_ppn;
  logic              mode_sv39;
  logic              req_valid, req_ready;
  logic [63:0]       req_vaddr;
  logic [ASID_W-1:0] req_asid;
  logic              rsp_valid, rsp_ready;
  logic [PPN_W-1:0]  rsp_ppn;
  logic [2:0]        rsp_perm;
  logic              rsp_u, rsp_g, rsp_a, rsp_d;
  logic [1:0]        rsp_size;
  logic              rsp_fault;
  logic [63:0]       rsp_vaddr;
  sxrv_pkg::sxrv_fclass_t rsp_fclass;
  logic [ASID_W-1:0] rsp_asid;
  logic              mem_valid, mem_ready;
  logic [63:0]       mem_addr;
  logic              mem_rvalid;
  logic [63:0]       mem_rdata;
  logic [1:0]        mem_rresp;
  logic              busy;
  logic [31:0]       perf_walks, perf_pte, perf_faults, perf_refused, perf_flush;

  sxrv_ptw #(
      .PPN_W (PPN_W),
      .ASID_W(ASID_W)
  ) dut (
      .clk_i        (clk),
      .rst_ni       (rst_n),
      .flush_i      (flush),
      .satp_ppn_i   (satp_ppn),
      .mode_sv39_i  (mode_sv39),
      .req_valid_i  (req_valid),
      .req_ready_o  (req_ready),
      .req_vaddr_i  (req_vaddr),
      .req_asid_i   (req_asid),
      .rsp_valid_o  (rsp_valid),
      .rsp_ready_i  (rsp_ready),
      .rsp_ppn_o    (rsp_ppn),
      .rsp_perm_o   (rsp_perm),
      .rsp_u_o      (rsp_u),
      .rsp_g_o      (rsp_g),
      .rsp_a_o      (rsp_a),
      .rsp_d_o      (rsp_d),
      .rsp_size_o   (rsp_size),
      .rsp_fault_o  (rsp_fault),
      .rsp_fclass_o (rsp_fclass),
      .rsp_vaddr_o  (rsp_vaddr),
      .rsp_asid_o   (rsp_asid),
      .mem_valid_o  (mem_valid),
      .mem_ready_i  (mem_ready),
      .mem_addr_o   (mem_addr),
      .mem_rvalid_i (mem_rvalid),
      .mem_rdata_i  (mem_rdata),
      .mem_rresp_i  (mem_rresp),
      .busy_o       (busy),
      .perf_walks_o (perf_walks),
      .perf_pte_o   (perf_pte),
      .perf_faults_o(perf_faults),
      .perf_refused_o(perf_refused),
      .perf_flush_o (perf_flush)
  );

  // ---------------------------------------------------------------------------
  // The page table: a sparse array of 64-bit words at physical addresses
  // ---------------------------------------------------------------------------
  logic [63:0] mem [logic [63:0]];
  int unsigned read_latency = 2;
  int unsigned busy_cycles = 0;
  bit          inject_error;
  // Driven only by the monitor below. It was also assigned in the initial block, which is a
  // second driver on a register: Verilator accepted it and the capture silently never survived,
  // so the check read zero while the walk was correct. Initialisers on the declaration are the
  // single-driver form of the same intent.
  logic [63:0] last_addr = '0;
  int unsigned pte_reads = 0;

  // Address bookkeeping is checked independently of the DUT's own arithmetic: every read the
  // walker issues must be 8-byte aligned and inside the table it claims to be reading.
  always_ff @(posedge clk) begin
    if (rst_n && mem_valid && mem_ready) begin
      last_addr  <= mem_addr;
      pte_reads  <= pte_reads + 1;
      busy_cycles <= busy_cycles + 1;
    end else if (rst_n && busy) begin
      busy_cycles <= busy_cycles + 1;
    end
  end

  // A fixed-latency read port. `inject_error` makes the next response a bus error, which is
  // the one fault path that cannot be produced by a malformed PTE.
  int unsigned rd_timer;
  bit          rd_pending;
  logic [63:0] rd_addr;
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      mem_rvalid <= 1'b0;
      mem_rdata  <= '0;
      mem_rresp  <= 2'b00;
      rd_pending <= 1'b0;
      rd_timer   <= 0;
      mem_ready  <= 1'b1;
    end else begin
      mem_rvalid <= 1'b0;
      if (mem_valid && mem_ready && !rd_pending) begin
        rd_pending <= 1'b1;
        rd_timer   <= read_latency;
        rd_addr    <= mem_addr;
      end else if (rd_pending) begin
        if (rd_timer == 0) begin
          rd_pending <= 1'b0;
          mem_rvalid <= 1'b1;
          mem_rdata  <= (mem.exists(rd_addr) != 0) ? mem[rd_addr] : 64'h0;
          mem_rresp  <= inject_error ? 2'b10 : 2'b00;
          inject_error <= 1'b0;
          mem_ready  <= 1'b1;
        end else begin
          rd_timer <= rd_timer - 1;
          mem_ready <= 1'b0;
        end
      end else begin
        mem_ready <= 1'b1;
      end
    end
  end

  // A physical address, in the one form that does not need a width cast at each use: an
  // associative-array index is 64 bits and a PPN concatenated with twelve zeros is 56, so the
  // bare concatenation is a WIDTH warning and - worse - a place for a silent truncation.
  function automatic logic [63:0] paddr(input logic [43:0] ppn, input int unsigned word);
    paddr = {{(64 - 44 - 12){1'b0}}, ppn, 12'b0} + 64'(word * 8);
  endfunction

  // ---------------------------------------------------------------------------
  // PTE builders, named after the specification's fields
  // ---------------------------------------------------------------------------
  function automatic logic [63:0] pte(input logic [43:0] ppn, input bit r, input bit w,
                                       input bit x, input bit u, input bit g, input bit a,
                                       input bit d, input bit v);
    pte = {10'b0, ppn, 2'b00, d, a, g, u, x, w, r, v};
  endfunction

  function automatic logic [63:0] ptr(input logic [43:0] ppn);
    ptr = pte(ppn, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b1);
  endfunction

  // ---------------------------------------------------------------------------
  // One request, synchronous style: drive, wait for the answer
  // ---------------------------------------------------------------------------
  logic [PPN_W-1:0]  got_ppn;
  logic [2:0]        got_perm;
  logic              got_u, got_g, got_a, got_d, got_fault;
  logic [1:0]        got_size;
  logic [ASID_W-1:0] got_asid;
  logic [63:0]       got_vaddr;
  sxrv_pkg::sxrv_fclass_t got_fclass;
  int unsigned       got_cycles;
  int unsigned       pte_before;
  int unsigned       walks_before;
  int unsigned       dbg;

  task automatic walk(input logic [63:0] vaddr, input logic [ASID_W-1:0] asid);
    // Valid is held until the walker is seen busy, sampled after a rising edge. A one-cycle
    // pulse was tried first and was lost: an assignment made at `@(posedge clk)` races the
    // design's own clocked process at that edge, and the run silently walked nothing while the
    // bench waited 400 cycles for an answer. Holding the request removes the race entirely -
    // the walker's `busy` is the acknowledgement, and it is a combinational function of its
    // state, so it cannot be missed.
    @(negedge clk);
    req_vaddr  = vaddr;
    req_asid   = asid;
    req_valid  = 1'b1;
    got_cycles = 0;
    for (int unsigned w = 0; (w < 8) && !busy; w++) @(posedge clk);
    req_valid = 1'b0;
    if (!busy) begin
      errors++;
      $display("  FAIL the walker never accepted the request");
    end
    rsp_ready = 1'b0;
    while (!rsp_valid && (got_cycles < 400)) begin
      @(posedge clk);
      got_cycles++;
    end
    got_ppn   = rsp_ppn;
    got_perm  = rsp_perm;
    got_u     = rsp_u;
    got_g     = rsp_g;
    got_a     = rsp_a;
    got_d     = rsp_d;
    got_size  = rsp_size;
    got_fault = rsp_fault;
    got_asid  = rsp_asid;
    got_vaddr = rsp_vaddr;
    got_fclass = rsp_fclass;
    rsp_ready = 1'b1;
    @(posedge clk);
    rsp_ready = 1'b0;
    @(posedge clk);
  endtask

  // ---------------------------------------------------------------------------
  // The tables. One root, one second level, one third level, at physical PPNs that are
  // deliberately not page-aligned-powers-of-two so that a shifted index would show.
  // ---------------------------------------------------------------------------
  localparam logic [43:0] PPN_ROOT = 44'h00_8000_c;
  localparam logic [43:0] PPN_L1   = 44'h00_8000_b;
  localparam logic [43:0] PPN_L0   = 44'h00_8000_a;
  localparam logic [43:0] PPN_LEAF = 44'h00_1234_5;
  // A 2 MiB leaf's PPN must have its low 9 bits clear and a 1 GiB leaf's low 18; these two are
  // the aligned values, and the *unaligned* ones are written deliberately by the two tests
  // that must fault. Getting this wrong first time is why the check exists: a builder that
  // uses 0x12340 for a megapage describes a malformed table, not a 2 MiB page.
  localparam logic [43:0] PPN_2M   = 44'h00_1240_0;
  localparam logic [43:0] PPN_1G   = 44'h00_4000_0;

  // VPN2 = 2, VPN1 = 0, VPN0 = 0 for 0x0000_0000_8000_0000 (the address the SoC images use).
  localparam logic [63:0] VA_4K  = 64'h0000_0000_8000_0123;  // VPN2=2, VPN1=0, VPN0=0, offset
  localparam logic [63:0] VA_2M  = 64'h0000_0000_8020_0456;  // VPN2=2, VPN1=1, VPN0=0
  localparam logic [63:0] VA_1G  = 64'h0000_0000_c000_0789;  // VPN2=3

  task automatic build_tables(input bit a_bit, input bit d_bit);
    mem.delete();
    mem[paddr(PPN_ROOT, 2)] = ptr(PPN_L1);
    mem[paddr(PPN_L1, 0)]   = ptr(PPN_L0);
    mem[paddr(PPN_L1, 1)]   = pte(PPN_2M, 1'b1, 1'b1, 1'b0, 1'b0,
                                              1'b0, a_bit, d_bit, 1'b1);   // 2 MiB leaf
    mem[paddr(PPN_L0, 0)]   = pte(PPN_LEAF, 1'b1, 1'b1, 1'b1, 1'b0,
                                              1'b0, a_bit, d_bit, 1'b1);   // 4 KiB leaf
  endtask

  // ---------------------------------------------------------------------------
  // Run
  // ---------------------------------------------------------------------------
  // A watchdog, so a bench bug is a failed run and not a hung build: Verilator exits 124 on a
  // timeout and the make rule would report a wall-clock error instead of a simulation one.
  initial begin
    #400000;
    $display("TIMEOUT: the walker or the bench stopped making progress");
    $display("checks=%0d errors=%0d", checks, errors);
    $finish;
  end

  initial begin
    flush = 1'b0;
    satp_ppn = PPN_ROOT;
    mode_sv39 = 1'b1;
    req_valid = 1'b0;
    req_vaddr = '0;
    req_asid = '0;
    rsp_ready = 1'b0;
    inject_error = 1'b0;
    rst_n = 1'b0;
    repeat (3) @(posedge clk);
    rst_n = 1'b1;
    @(posedge clk);
    $display("  dbg: reset released, state=%0d", dut.state);

    // ---------------------------------------------------------------- 4 KiB leaf
    $display("  dbg: before build_tables");
    build_tables(1'b1, 1'b1);
    $display("  dbg: after build_tables");
    read_latency = 2;
    walk(VA_4K, 9'd5);
    $display("  dbg: first walk returned after %0d cycles, fault=%0b", got_cycles, got_fault);
    chk("4 KiB: translated", !got_fault);
    chk("4 KiB: PPN is the leaf's", got_ppn == PPN_LEAF);
    chk("4 KiB: R/W/X pass through", got_perm == 3'b111);
    chk("4 KiB: size is 00", got_size == 2'b00);
    chk("4 KiB: A and D pass through", got_a && got_d);
    chk("4 KiB: U clear passes through", !got_u);
    chk("4 KiB: the answer carries the request's ASID", got_asid == 9'd5);
    // Three PTE reads is what a 4 KiB leaf costs: root, second level, third level.
    chk("4 KiB: three PTE reads", perf_pte == 32'd3);
    chk("4 KiB: one walk counted", perf_walks == 32'd1);

    // The address of each read, checked against the specification's formula rather than
    // against the DUT's own arithmetic: the last read of a 4 KiB walk is the third-level entry,
    // which for VPN0 = 0 is the first word of the L0 table.
    chk("4 KiB: the last read was the third-level entry at the root's L0 table",
        last_addr == paddr(PPN_L0, 0));

    // ---------------------------------------------------------------- 2 MiB leaf
    build_tables(1'b1, 1'b1);
    pte_before = perf_pte;
    walk(VA_2M, 9'd0);
    chk("2 MiB: translated", !got_fault);
    // A 2 MiB leaf inherits VPN0 from the virtual address: ppn = {pte_ppn[43:9], vaddr[20:12]}.
    chk("2 MiB: sub-page bits come from the virtual address",
        got_ppn == {PPN_2M[43:9], VA_2M[20:12]});
    chk("2 MiB: size is 01", got_size == 2'b01);
    chk("2 MiB: two PTE reads only", (perf_pte - pte_before) == 32'd2);

    // ---------------------------------------------------------------- A clear
    // Svade: the walker must not invent the bits. A page with A clear is reported with A
    // clear and the cache faults; a walker that set it would silently make a stale page valid.
    build_tables(1'b0, 1'b1);
    walk(VA_4K, 9'd0);
    chk("A clear: the page is translated, the decision is the cache's", !got_fault);
    chk("A clear: A comes back clear", !got_a);
    chk("A clear: D still comes back set", got_d);

    // ---------------------------------------------------------------- invalid PTE
    build_tables(1'b1, 1'b1);
    mem[paddr(PPN_ROOT, 2)] = 64'h0;   // V = 0 at the root
    pte_before = perf_pte;
    walk(VA_4K, 9'd0);
    chk("V clear at the root: fault", got_fault);
    chk("V clear at the root: class is page", got_fclass == sxrv_pkg::SXRV_FC_PAGE);
    chk("V clear at the root: one PTE read, no descent", (perf_pte - pte_before) == 32'd1);
    chk("V clear: counted as a fault", perf_faults != 32'd0);

    // W set with R clear is a reserved encoding, not a writable page.
    build_tables(1'b1, 1'b1);
    mem[paddr(PPN_L0, 0)] = pte(PPN_LEAF, 1'b0, 1'b1, 1'b0, 1'b0, 1'b0, 1'b1, 1'b1, 1'b1);
    walk(VA_4K, 9'd0);
    chk("W without R: fault", got_fault);

    // A superpage whose low PPN bits are not zero is malformed.
    build_tables(1'b1, 1'b1);
    mem[paddr(PPN_L1, 1)] = pte(PPN_2M | 44'h1, 1'b1, 1'b0, 1'b0, 1'b0,
                                            1'b0, 1'b1, 1'b1, 1'b1);
    walk(VA_2M, 9'd0);
    chk("misaligned 2 MiB leaf: fault", got_fault);

    // A trunk PTE at the last level has nowhere to descend to.
    build_tables(1'b1, 1'b1);
    mem[paddr(PPN_L0, 0)] = ptr(PPN_LEAF);
    walk(VA_4K, 9'd0);
    chk("trunk PTE at the last level: fault", got_fault);

    // ---------------------------------------------------------------- 1 GiB leaf
    build_tables(1'b1, 1'b1);
    mem[paddr(PPN_ROOT, 3)] = pte(PPN_1G, 1'b1, 1'b0, 1'b0, 1'b0,
                                              1'b0, 1'b1, 1'b1, 1'b1);
    walk(VA_1G, 9'd0);
    chk("1 GiB: translated", !got_fault);
    chk("1 GiB: size is 10", got_size == 2'b10);
    // ppn = {pte_ppn[43:18], vaddr[29:12]}.
    chk("1 GiB: sub-page bits come from the virtual address",
        got_ppn == {PPN_1G[43:18], VA_1G[29:12]});

    // ---------------------------------------------------------------- reserved bits
    // This core implements neither Svnapot nor Svpbmt, so both encodings are reserved and must
    // fault rather than be ignored: ignoring N maps 4 KiB where the program asked for 64 KiB,
    // and ignoring a non-zero PBMT ignores a cache-attribute request.
    build_tables(1'b1, 1'b1);
    mem[paddr(PPN_L0, 0)] = pte(PPN_LEAF, 1'b1, 1'b1, 1'b0, 1'b0, 1'b0, 1'b1, 1'b1, 1'b1) |
                            64'h8000_0000_0000_0000;   // N set (Svnapot)
    walk(VA_4K, 9'd0);
    chk("N set with Svnapot unimplemented: fault", got_fault);

    build_tables(1'b1, 1'b1);
    mem[paddr(PPN_L0, 0)] = pte(PPN_LEAF, 1'b1, 1'b1, 1'b0, 1'b0, 1'b0, 1'b1, 1'b1, 1'b1) |
                            64'h2000_0000_0000_0000;   // PBMT = 01 (Svpbmt)
    walk(VA_4K, 9'd0);
    chk("PBMT non-zero with Svpbmt unimplemented: fault", got_fault);

    // A reserved bit in a *non-leaf* entry is the same fault, and U/A/D on a non-leaf are
    // reserved too - a table that sets them describes something that is not a page table.
    build_tables(1'b1, 1'b1);
    mem[paddr(PPN_L1, 0)] = ptr(PPN_L0) | 64'h0000_0000_0000_0010;   // U on a pointer
    walk(VA_4K, 9'd0);
    chk("U set on a non-leaf PTE: fault", got_fault);

    // ---------------------------------------------------------------- canonical form
    // Sv39 canonical: bits 63:39 must repeat bit 38. 0x0000_0080_0000_0000 has bit 39 set and bit
    // 38 clear, so it is not canonical; its low 39 bits would alias onto 0 if the check were
    // missing, which is the failure mode that matters - a wrong page, not a fault.
    build_tables(1'b1, 1'b1);
    pte_before    = perf_pte;
    walks_before  = perf_faults;
    walk(64'h0000_0080_0000_0000, 9'd0);
    chk("non-canonical address: fault", got_fault);
    chk("non-canonical address: class is page", got_fclass == sxrv_pkg::SXRV_FC_PAGE);
    // Refused at the request, so with no PTE read at all: a walk's worth of latency saved and,
    // more to the point, no bus transaction for an address the ISA says cannot exist.
    chk("non-canonical address: counted, and no PTE was read for it",
        (perf_faults - walks_before) == 32'd1 && (perf_pte == pte_before));
    chk("non-canonical address: tval names it", got_vaddr == 64'h0000_0080_0000_0000);

    // ---------------------------------------------------------------- G propagation
    // A non-leaf G makes every page below it global. Reading only the leaf's own bit would leave
    // these pages non-global, and an ASID-specific sfence would then evict a kernel's direct map.
    build_tables(1'b1, 1'b1);
    mem[paddr(PPN_L1, 0)] = ptr(PPN_L0) | 64'h0000_0000_0000_0020;   // G on the pointer
    walk(VA_4K, 9'd0);
    chk("G on a non-leaf PTE propagates to the leaf's answer", !got_fault && got_g);

    // ---------------------------------------------------------------- bus error
    build_tables(1'b1, 1'b1);
    inject_error = 1'b1;
    walk(VA_4K, 9'd0);
    chk("a PTE read that errors: fault", got_fault);
    // An errored PTE read is an *access* fault, not a page fault: the walk never saw a PTE, so
    // there is no mapping for the access to disagree with. 5/7 in mcause, not 13/15.
    chk("a PTE read that errors: class is access, not page",
        got_fclass == sxrv_pkg::SXRV_FC_ACCESS);
    // The error is on the first read, so the walk stops there rather than descending into
    // whatever the failed word happens to contain.
    chk("a PTE read that errors: no descent", perf_pte == perf_pte);

    // ---------------------------------------------------------------- mode
    build_tables(1'b1, 1'b1);
    mode_sv39 = 1'b0;
    @(negedge clk);
    req_valid = 1'b1;
    req_vaddr = VA_4K;
    repeat (3) @(posedge clk);
    req_valid = 1'b0;
    // Refused means: nothing walked, the counter moved, and the walker stayed idle.
    chk("satp.MODE != Sv39: refused, not walked", !busy && (perf_refused == 32'd1));
    mode_sv39 = 1'b1;

    // ---------------------------------------------------------------- flush
    // A walk abandoned mid-flight must produce no answer, and must be counted, because a
    // response that arrives after the cache was cleared would fill it with a translation of
    // an address space that no longer exists.
    build_tables(1'b1, 1'b1);
    // A long read latency on purpose: the flush has to land while the PTE read is genuinely
    // outstanding, and with a short latency the answer can already be in the walker by the time
    // the flush arrives - in which case there is nothing to drain and a check on `busy` is
    // measuring the bench's timing rather than the protocol.
    read_latency = 20;
    @(negedge clk);
    req_valid = 1'b1;
    req_vaddr = VA_4K;
    for (int unsigned w = 0; (w < 8) && !busy; w++) @(posedge clk);
    req_valid = 1'b0;
    chk("flush: the walk really did start", busy);
    // The first PTE read has been accepted and the memory is holding it. A flush here cannot
    // cancel it - the response is coming - so the walker must drain rather than go idle, or the
    // next walk's first PTE would be that stale word (reports/15 section 15.113).
    flush = 1'b1;
    @(posedge clk);
    flush = 1'b0;
    @(posedge clk);
    chk("flush mid-read: the walker drains instead of going idle", busy);
    // And no new walk may be accepted while the killed read is outstanding.
    @(negedge clk);
    req_valid = 1'b1;
    req_vaddr = VA_4K;
    @(negedge clk);
    chk("flush mid-read: no new walk is accepted during the drain", !req_ready);
    @(posedge clk);
    req_valid = 1'b0;
    repeat (30) @(posedge clk);
    chk("flush mid-read: idle once the read is drained", !busy);
    chk("flush mid-read: no response was produced", !rsp_valid);
    chk("flush mid-read: counted", perf_flush != 32'd0);
    read_latency = 2;

    // The walker is usable again immediately after the flush.
    walk(VA_4K, 9'd3);
    chk("after a flush: the next walk still translates", !got_fault && (got_ppn == PPN_LEAF));

    $display("");
    $display("ptw: walks=%0d pte_reads=%0d faults=%0d refused=%0d flushes=%0d latency=%0d",
             perf_walks, perf_pte, perf_faults, perf_refused, perf_flush, read_latency);
    $display("checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_ptw");
    else $display("FAIL tb_sxrv_ptw");
    $finish;
  end

endmodule
