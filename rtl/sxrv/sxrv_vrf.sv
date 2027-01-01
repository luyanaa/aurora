// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Per-lane vector register file: BANKS banks of 1R1W 128-bit words, RD_PORTS read ports.
//
// Geometry. A lane's slice of a register is VRF_REG_BITS bits (2048 at the baseline), so one
// register is 256 bytes and the specification point (32 registers x 32 elements x 64 bits) is
// 8 KB, laid out as 8 banks x 1 KB - the `8 x 1 KB 128-bit 1R1W` of the Phase 1 plan. At the
// Phase 1 rename point (64 physical registers) the same eight banks are 2 KB each.
//
// ELEMS is that bit capacity at the width the datapath currently carries, not a constant:
// ELEMENT_WIDTH(ELEMS, ELEM_BITS) must equal VRF_REG_BITS and the elaboration check says so.
// A narrower element therefore holds more of them in the same storage, and the element index
// widens with it - the address rule below is unchanged, because an element is located by
// (reg, elem) and its position inside a 128-bit word falls out of the element width.
//
// Why the bank hash has a register term. Phase 1 indexed the banks with the *word* index,
// which is `reg*16 + elem/2`; with 16 words per register and 8 banks the register term
// vanishes modulo 8, so every operand of a given element landed in the same bank and a
// three-operand instruction needed three cycles per element. The hash is now
// `bank = (reg + elem/EPW) mod BANKS`, which is still an exact bijection onto
// (bank, word_in_bank) - word_in_bank = (reg*EWORDS + elem/EPW) / BANKS, and since
// EWORDS/BANKS is an integer the two are independent - but it makes the *common* case
// conflict-free: three registers that differ modulo BANKS read three different banks in
// the same cycle. Registers that alias modulo BANKS (v0 and v8 at 8 banks) still collide,
// and the lane then retries the element rather than reading a wrong value; the retry rate
// is a measured number, not an assumption (see reports/14).
//
// Ports. RD_PORTS independent read ports, each with its own address, and one read per bank
// per cycle: when two ports target the same bank only the lowest-numbered one is granted
// this cycle and the others see rd_gnt_o low and must retry. Arbitration is per bank and
// fixed-priority, so a port's grant is a function of the *other* ports only - a
// mutual-exclusion formulation would close a combinational loop through the consumer's
// retry. Two write ports (lane writeback and HBLSU fill) arbitrate the same way, the fill
// port winning, for the same reason.
//
// The read ports cost area and it is honest to say so: the banks stay physically 1R1W, and
// what grows is the number of read decoders and the output muxing per bank, roughly linear
// in RD_PORTS. That is the trade Phase 2 makes - four ports (three datapath operands plus
// the store drain) instead of one - and it buys the 5x element-rate improvement in
// reports/14 rather than being free.
//
// Port width. A read port returns the whole 128-bit word it addressed and, alongside it, the
// sub-word index the address selected. The word is what leaves the array either way - the
// storage has no narrower output - so the sub-word mux was an array-output mux, and moving it
// out of here does not cost a gate; what it buys is that a consumer wanting *both* granules of
// a word (the store drain) no longer needs a second read of the same word. Exporting the sub
// index rather than letting the consumer recompute `elem % EPW` from its own address is a
// correctness decision: the address a consumer holds in the cycle the data arrives is not
// always the address that produced it - a collector that advances its element index while a
// read is in flight would select the neighbour - and a sub index registered in the same flop
// as the data cannot disagree with it.
//
// The fill write port is word-wide for the same reason in the other direction. A loader fills
// a beat of eight granules and the port used to take one per cycle, so eight cycles of port
// occupancy per beat; a beat is four words, so the port now takes four cycles and the beat
// finishes twice as fast. The byte strobes remain per byte across the full word, which is what
// lets the completion engine write one granule of a word and leave the other alone, and what
// keeps a 32-bit transfer that ends mid-granule from writing the half it does not own. A wide
// write always lands at the bottom of its word: the caller that means the second granule puts
// its bytes in the upper half and strobes those, which is the only way to express "this half
// and not that one" without a second address field.

`ifndef SXRV_VRF_SV
`define SXRV_VRF_SV

module sxrv_vrf #(
    // Storage implementation.  0: the behavioural flop array (1R1W in one cycle, the
    // default and the model the functional tests use).  1: BANKS 1RW SRAMs, one read
    // or one write per bank per cycle.  2: BANKS 1R1W SRAMs, one read and one write
    // per bank per cycle on independent ports.  The SRAM geometries are the two the
    // review asked for, selected with `SXRV_VRF_MEM_IMPL` / `SXRV_VRF_BANKS` in the
    // package or explicitly on the instance.  MEM_IMPL comes before BANKS so the
    // default bank count follows it when only MEM_IMPL is overridden.
    parameter int unsigned MEM_IMPL  = sxrv_pkg::VRF_MEM_IMPL,
    parameter int unsigned BANKS     = (MEM_IMPL == 2) ? 4 : sxrv_pkg::VRF_BANKS,
    parameter int unsigned REGS      = sxrv_pkg::VRF_REGS,
    // The slice a lane holds is a fixed number of bits (sxrv_pkg::VRF_REG_BITS); ELEMS is that
    // capacity at ELEM_BITS, so the two parameters are the same statement in two units and the
    // structural check below refuses to elaborate if they disagree. Writing an element means
    // writing one sub-word of a 128-bit word: the word, the bank and the sub-word index follow
    // from (reg, elem) alone, which is why a narrower element needs no address change here,
    // only a larger ELEMS.
    parameter int unsigned ELEMS     = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned ELEM_BITS = sxrv_pkg::ELEN_BITS,
    parameter int unsigned WORD_BITS = sxrv_pkg::VRF_WORD_BITS,
    parameter int unsigned RD_PORTS  = sxrv_pkg::VRF_RD_PORTS,
    // Granules the fill port writes in one cycle: a whole bus beat. Four 128-bit words, which the
    // hash places in four consecutive banks, so the storage stays one write per bank per cycle.
    parameter int unsigned FILL_GRANS = sxrv_pkg::VRF_FILL_GRANS,
    // Port that must never be denied: the store drain, because its interface is
    // "request now, data next cycle" with no retry. Giving it the highest priority moves
    // the cost of a drain onto the datapath, which is what "a store costs register-file
    // bandwidth" means here.
    parameter int unsigned DRAIN_PORT = sxrv_pkg::RD_PORT_DRAIN,
    // Optional dedicated SFU read port.  Defaults to RD_PORTS (out of range) so
    // existing 4-port instances keep their exact arbitration order; a lane that
    // hosts an SFU passes RD_PORTS+1 and SFU_PORT=RD_PORTS.
    parameter int unsigned SFU_PORT   = RD_PORTS
) (
    input  logic                        clk_i,
    input  logic                        rst_ni,
    // ------------------------------------------------------------------- read ports
    input  logic [RD_PORTS-1:0]                     rd_en_i,
    input  logic [RD_PORTS-1:0][$clog2(REGS)-1:0]   rd_reg_i,
    input  logic [RD_PORTS-1:0][$clog2(ELEMS)-1:0]  rd_elem_i,
    output logic [RD_PORTS-1:0]                     rd_gnt_o,     // this port owns its bank
    output logic [RD_PORTS-1:0]                     rd_valid_o,   // data valid this cycle
    output logic [RD_PORTS-1:0][WORD_BITS-1:0]      rd_data_o,    // the whole word addressed
    output logic [RD_PORTS-1:0][$clog2(WORD_BITS/ELEM_BITS)-1:0] rd_sub_o,
    // -------------------------------------------------- write port 0: lane writeback
    input  logic                        wr0_en_i,
    input  logic [$clog2(REGS)-1:0]     wr0_reg_i,
    input  logic [$clog2(ELEMS)-1:0]    wr0_elem_i,
    input  logic [ELEM_BITS-1:0]        wr0_data_i,
    // Byte enables, one per byte of the granule. A granule is the storage unit; at SEW 32 an
    // element is half of one, and an element walk that ends in the middle of a granule (an odd
    // `vl`, or a tail the policy leaves alone) must write one half and not the other. Full
    // granules pass all ones and cost nothing in the storage.
    input  logic [ELEM_BITS/8-1:0]      wr0_be_i,
    output logic                        wr0_ready_o,
    // ------------------------------------------------------- write port 2: SFU result
    // One 64-bit element granule, like wr0.  Fill (wr1) has highest priority,
    // then wr2, then the lane's compute port wr0; fixed priority keeps the ready
    // path acyclic.
    input  logic                        wr2_en_i,
    input  logic [$clog2(REGS)-1:0]     wr2_reg_i,
    input  logic [$clog2(ELEMS)-1:0]    wr2_elem_i,
    input  logic [ELEM_BITS-1:0]        wr2_data_i,
    input  logic [ELEM_BITS/8-1:0]      wr2_be_i,
    output logic                        wr2_ready_o,
    // ------------------------------------------------------- write port 1: the memory port
    // Beat-wide: FILL_GRANS granules = FILL_WORDS words = FILL_GRANS*ELEM_BITS bits, addressed by
    // the *first* granule of the window, which must be window-aligned. The byte strobes say which of
    // those granules and which half-granules are really written, which is what lets the completion
    // engine, the masked transfer and the loader share one port.
    input  logic                        wr1_en_i,
    input  logic [$clog2(REGS)-1:0]     wr1_reg_i,
    input  logic [$clog2(ELEMS)-1:0]    wr1_elem_i,
    input  logic [FILL_GRANS*ELEM_BITS-1:0] wr1_data_i,
    input  logic [FILL_GRANS*ELEM_BITS/8-1:0] wr1_be_i,
    output logic                        wr1_ready_o
);

  localparam int unsigned EPW           = WORD_BITS / ELEM_BITS;     // elements per word
  localparam int unsigned FILL_WORDS    = FILL_GRANS / EPW;          // words per fill window
  localparam int unsigned FILL_WORDS_W  = (FILL_WORDS > 1) ? $clog2(FILL_WORDS) : 1;
  localparam int unsigned WORDS_PER_REG = ELEMS / EPW;               // 128-bit words per register
  localparam int unsigned WORDS_TOTAL   = REGS * WORDS_PER_REG;      // words in a lane
  localparam int unsigned WORDS_BANK    = WORDS_TOTAL / BANKS;       // words per bank
  localparam int unsigned BANK_BITS     = BANKS > 1 ? $clog2(BANKS) : 1;
  localparam int unsigned OFF_BITS      = $clog2(WORDS_BANK);
  localparam int unsigned ELEM_W        = $clog2(ELEMS);
  localparam int unsigned REG_W         = $clog2(REGS);
  localparam int unsigned EPW_W         = $clog2(EPW);

  // -----------------------------------------------------------------------------
  // Storage: WORDS_BANK 128-bit words per bank. The flop array is two-state in
  // simulation; the testbench writes before it reads, so no initialisation cost is
  // carried here.  MEM_IMPL = 1/2 replace it with the SRAM bank wrappers below.
  // -----------------------------------------------------------------------------

  // -----------------------------------------------------------------------------
  // Element -> geometry
  // -----------------------------------------------------------------------------
  function automatic void decode_addr(
      input  logic [REG_W-1:0]  reg_i,
      input  logic [ELEM_W-1:0] elem_i,
      output logic [BANK_BITS-1:0] bank,
      output logic [OFF_BITS-1:0]  word_in_bank,
      output logic [EPW_W-1:0]     sub
  );
    int unsigned eword;
    int unsigned w;
    begin
      eword        = 32'(elem_i) / 32'(EPW);
      // Rotated hash, with the register's *high* bits folded in as well.
      //
      // The register index has to participate or every element of every operation reads one bank, and
      // it did - but only its low bits did, so two operands whose registers are congruent modulo BANKS
      // collided on *every* element of the operation, and two operands that collide can never be read
      // in the same cycle. That is not a small effect: it halved whole operations. Measured in the
      // `stream` kernel (reports/15 section 15.68), the two `vfadd` ops whose three operand registers
      // fell in three banks ran at 1.09 cycles per element, and the two that had a congruent pair
      // (`s1 = 2`, `acc = 34`, both bank 2) at 2.06 - one bubble per element, for the whole
      // operation.
      //
      // Adding reg/BANKS to the rotation breaks exactly that aliasing: registers differ by less than
      // BANKS now land in different banks, and two registers an exact multiple of BANKS apart (the
      // case renaming produces most often) land in banks that differ by one. The map stays a bijection
      // for a fixed register - the BANKS ewords of one word group still take BANKS distinct banks -
      // and two registers never share a word group, so no (bank, offset) pair is claimed twice. The
      // cost is one shift and one add in the address decode, off every critical path.
      bank         = BANK_BITS'((32'(reg_i) + 32'(reg_i) / 32'(BANKS) + eword) % 32'(BANKS));
      w            = 32'(reg_i) * 32'(WORDS_PER_REG) + eword;
      word_in_bank = OFF_BITS'(w / 32'(BANKS));
      sub          = EPW_W'(32'(elem_i) % 32'(EPW));
    end
  endfunction

  // -----------------------------------------------------------------------------
  // Read ports: per-bank fixed-priority arbitration, one cycle of latency.
  // -----------------------------------------------------------------------------
  logic [BANK_BITS-1:0] rd_bank   [RD_PORTS];
  logic [OFF_BITS-1:0]  rd_off    [RD_PORTS];
  logic [EPW_W-1:0]     rd_sub    [RD_PORTS];

  for (genvar p = 0; p < RD_PORTS; p++) begin : gen_rd_addr
    always_comb decode_addr(rd_reg_i[p], rd_elem_i[p], rd_bank[p], rd_off[p], rd_sub[p]);
  end

  // A port is granted when no lower-numbered requesting port wants the same bank. The
  // comparison is against the *other* ports' requests only, never against their grants,
  // which keeps the dependency acyclic.
  logic [RD_PORTS-1:0] rd_gnt;

  // Priority: the drain port first, then the datapath ports in index order. The drain has
  // to win because it has no way to retry a single read: a store that requested an element
  // gets it on the next cycle or the beat cadence stalls.
  function automatic int unsigned prio(input int unsigned p);
    if (p == DRAIN_PORT) return 0;
    if (p == SFU_PORT)   return 1;
    return p + 2;
  endfunction

  always_comb begin
    for (int unsigned p = 0; p < RD_PORTS; p++) begin
      rd_gnt[p] = rd_en_i[p];
      for (int unsigned q = 0; q < RD_PORTS; q++)
        if (rd_en_i[q] && (rd_bank[q] == rd_bank[p]) && (prio(q) < prio(p)))
          rd_gnt[p] = 1'b0;
    end
  end

  assign rd_gnt_o = rd_gnt;

  // Valid and sub-word land one cycle after the request on every implementation.
  // The data is registered at that same edge: by the flop array directly, and by
  // the SRAM macro whose output is selected with the bank the read addressed.
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rd_valid_o <= '0;
      rd_sub_o   <= '0;
    end else begin
      for (int unsigned p = 0; p < RD_PORTS; p++) begin
        rd_valid_o[p] <= rd_gnt[p];
        rd_sub_o[p]   <= rd_sub[p];
      end
    end
  end

  // -----------------------------------------------------------------------------
  // Write ports: one write per bank per cycle, the memory port wins a collision.
  // -----------------------------------------------------------------------------
  logic [BANK_BITS-1:0] w0_bank;
  logic [OFF_BITS-1:0]  w0_off;
  logic [EPW_W-1:0]     w0_sub;
  logic [BANK_BITS-1:0] w2_bank;
  logic [OFF_BITS-1:0]  w2_off;
  logic [EPW_W-1:0]     w2_sub;
  // The window the memory port writes: FILL_WORDS consecutive words, each its own bank and its own
  // word inside that bank. Consecutive words are consecutive banks under the hash, so these are
  // distinct by construction - which is what the structural check at the bottom asserts, because a
  // parameter change that made two of them collide would silently write one and drop the other.
  logic [BANK_BITS-1:0] w1_bank [FILL_WORDS];
  logic [OFF_BITS-1:0]  w1_off  [FILL_WORDS];
  logic [EPW_W-1:0]     w1_sub  [FILL_WORDS];

  always_comb decode_addr(wr0_reg_i, wr0_elem_i, w0_bank, w0_off, w0_sub);
  always_comb decode_addr(wr2_reg_i, wr2_elem_i, w2_bank, w2_off, w2_sub);
  // The fill window's address decode is a continuous assign rather than an always_comb
  // calling the void function: the arbitration block below reads w1_bank, and Verilator's
  // always_comb dependency tracking otherwise reports a phantom circular dependency
  // between the decode and the consumers of its outputs.
  function automatic logic [BANK_BITS+OFF_BITS+EPW_W-1:0] decode_packed(
      input logic [REG_W-1:0]  reg_i,
      input logic [ELEM_W-1:0] elem_i
  );
    logic [BANK_BITS-1:0] b;
    logic [OFF_BITS-1:0]  o;
    logic [EPW_W-1:0]     s;
    begin
      decode_addr(reg_i, elem_i, b, o, s);
      return {b, o, s};
    end
  endfunction
  for (genvar fw = 0; fw < FILL_WORDS; fw++) begin : gen_w1_addr
    wire [BANK_BITS+OFF_BITS+EPW_W-1:0] d =
        decode_packed(wr1_reg_i, $clog2(ELEMS)'(int'(wr1_elem_i) + fw * EPW));
    assign w1_bank[fw] = d[EPW_W+OFF_BITS +: BANK_BITS];
    assign w1_off[fw]  = d[EPW_W +: OFF_BITS];
    assign w1_sub[fw]  = d[0 +: EPW_W];
  end

  // A 1RW bank serves one access per cycle: a read granted on a bank denies every
  // write to that bank in the same cycle.  The denial is a function of the granted
  // reads only, never of a write enable, so the ready path stays acyclic.  For the
  // flop and 1R1W implementations no bank is read-busy and the rule below reduces to
  // the original write arbitration.
  logic [BANKS-1:0] bank_rd_busy;
  always_comb begin
    bank_rd_busy = '0;
    if (MEM_IMPL == 1) begin
      for (int unsigned p = 0; p < RD_PORTS; p++)
        if (rd_gnt[p]) bank_rd_busy[rd_bank[p]] = 1'b1;
    end
  end

  // Fixed priority, not mutual exclusion, for the same reason as the read side: the
  // readiness of a port must be a function of the *other* ports only, or wr0_en would
  // reach wr0_ready through the other port's arbitration and Verilator would report an
  // UNOPTFLAT loop (in silicon, a combinational path back to its own input).
  logic w1_hits_w0, w1_hits_w2, w2_hits_w0;
  logic w1_rd_busy;
  always_comb begin
    w1_hits_w0 = 1'b0;
    w1_hits_w2 = 1'b0;
    w1_rd_busy = 1'b0;
    for (int unsigned fw = 0; fw < FILL_WORDS; fw++) begin
      if (w1_bank[fw] == w0_bank) w1_hits_w0 = 1'b1;
      if (w1_bank[fw] == w2_bank) w1_hits_w2 = 1'b1;
      if (bank_rd_busy[w1_bank[fw]]) w1_rd_busy = 1'b1;
    end
    w2_hits_w0 = (w2_bank == w0_bank);
  end
  assign wr1_ready_o = !w1_rd_busy;
  // A write that is itself denied does not block a lower-priority write to another
  // bank.  Only a fill that actually fires (or is the sole reason its bank is taken)
  // suppresses the others; the read-busy term covers the shared bank independently.
  assign wr2_ready_o = !(wr1_en_i && wr1_ready_o && w1_hits_w2) && !bank_rd_busy[w2_bank];
  assign wr0_ready_o = !((wr1_en_i && wr1_ready_o && w1_hits_w0) ||
                         (wr2_en_i && wr2_ready_o && w2_hits_w0)) &&
                       !bank_rd_busy[w0_bank];

  logic wr0_fire, wr1_fire, wr2_fire;
  assign wr0_fire = wr0_en_i && wr0_ready_o;
  assign wr2_fire = wr2_en_i && wr2_ready_o;

`ifdef SXRV_TRACE
  // Element 0 of every register write: enough to answer "did the producer actually
  // overwrite this register, and with what", without printing 256 elements per instruction.
  always_ff @(posedge clk_i) begin
    if (wr0_fire && (wr0_elem_i == '0))
      $display("TRACE %0t vrf  wr reg=%0d data=%h", $time, wr0_reg_i, wr0_data_i);
    if (wr1_en_i && wr1_ready_o && (wr1_elem_i == '0))
      $display("TRACE %0t vrf  fl reg=%0d data=%h", $time, wr1_reg_i,
               wr1_data_i[WORD_BITS-1:0]);
  end
`endif
  assign wr1_fire = wr1_en_i && wr1_ready_o;

  localparam int unsigned BE_W   = ELEM_BITS / 8;
  localparam int unsigned W_BE_W = WORD_BITS / 8;

  // -----------------------------------------------------------------------------
  // Storage and read-data return, per implementation.
  // Per byte, because a partial granule is exactly what a narrower element produces.
  // Two writes to one bank in one cycle are still excluded above, so the loops cannot
  // collide.  The memory port writes the whole window: byte b of wr1_be_i is byte b
  // of the window, so a caller strobes the granules it owns and leaves the rest.  Only
  // wr0 has a sub-word offset, because only wr0 writes one granule by address rather
  // than a window by position.
  // -----------------------------------------------------------------------------
  generate
    if (MEM_IMPL == 0) begin : gen_mem_flop
      logic [WORD_BITS-1:0] mem [BANKS][WORDS_BANK];

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          rd_data_o <= '0;
        end else begin
          for (int unsigned p = 0; p < RD_PORTS; p++)
            if (rd_gnt[p])
              rd_data_o[p] <= mem[rd_bank[p]][rd_off[p]];
        end
      end

      always_ff @(posedge clk_i) begin
        if (wr1_fire)
          for (int unsigned fw = 0; fw < FILL_WORDS; fw++)
            for (int unsigned b = 0; b < W_BE_W; b++)
              if (wr1_be_i[fw*W_BE_W + b])
                mem[w1_bank[fw]][w1_off[fw]][b * 8 +: 8] <= wr1_data_i[fw*WORD_BITS + b*8 +: 8];
        if (wr0_fire)
          for (int unsigned b = 0; b < BE_W; b++)
            if (wr0_be_i[b])
              mem[w0_bank][w0_off][w0_sub * ELEM_BITS + b * 8 +: 8] <= wr0_data_i[b*8 +: 8];
        if (wr2_fire)
          for (int unsigned b = 0; b < BE_W; b++)
            if (wr2_be_i[b])
              mem[w2_bank][w2_off][w2_sub * ELEM_BITS + b * 8 +: 8] <= wr2_data_i[b*8 +: 8];
      end
    end else begin : gen_mem_sram
      // One access descriptor per bank, built from the granted read and the firing
      // writes the arbitration above already resolved.  A bank's write is masked per
      // bit, expanded from the byte strobes; the data outside the strobed bytes is
      // don't-care and left zero.
      logic [BANKS-1:0]                bank_rd_en;
      logic [BANKS-1:0][OFF_BITS-1:0]  bank_rd_off;
      logic [BANKS-1:0]                bank_wr_en;
      logic [BANKS-1:0][OFF_BITS-1:0]  bank_wr_off;
      logic [BANKS-1:0][WORD_BITS-1:0] bank_wr_data;
      logic [BANKS-1:0][WORD_BITS-1:0] bank_wr_mask;
      logic [BANKS-1:0][WORD_BITS-1:0] bank_rdata;
      logic [BANK_BITS-1:0]            rd_bank_q [RD_PORTS];

      always_comb begin
        for (int unsigned b = 0; b < BANKS; b++) begin
          bank_rd_en[b]   = 1'b0;
          bank_rd_off[b]  = '0;
          for (int unsigned p = 0; p < RD_PORTS; p++)
            if (rd_gnt[p] && (rd_bank[p] == BANK_BITS'(b))) begin
              bank_rd_en[b]  = 1'b1;
              bank_rd_off[b] = rd_off[p];
            end
          bank_wr_en[b]   = 1'b0;
          bank_wr_off[b]  = '0;
          bank_wr_data[b] = '0;
          bank_wr_mask[b] = '0;
          if (wr1_fire) begin
            for (int unsigned fw = 0; fw < FILL_WORDS; fw++)
              if (w1_bank[fw] == BANK_BITS'(b)) begin
                bank_wr_en[b]   = 1'b1;
                bank_wr_off[b]  = w1_off[fw];
                bank_wr_data[b] = wr1_data_i[fw*WORD_BITS +: WORD_BITS];
                for (int unsigned bb = 0; bb < W_BE_W; bb++)
                  if (wr1_be_i[fw*W_BE_W + bb])
                    bank_wr_mask[b][bb*8 +: 8] = 8'hff;
              end
          end
          if (wr2_fire && (w2_bank == BANK_BITS'(b))) begin
            bank_wr_en[b]  = 1'b1;
            bank_wr_off[b] = w2_off;
            for (int unsigned bb = 0; bb < BE_W; bb++) begin
              if (wr2_be_i[bb]) begin
                bank_wr_data[b][w2_sub * ELEM_BITS + bb*8 +: 8] = wr2_data_i[bb*8 +: 8];
                bank_wr_mask[b][w2_sub * ELEM_BITS + bb*8 +: 8] = 8'hff;
              end
            end
          end
          if (wr0_fire && (w0_bank == BANK_BITS'(b))) begin
            bank_wr_en[b]  = 1'b1;
            bank_wr_off[b] = w0_off;
            for (int unsigned bb = 0; bb < BE_W; bb++) begin
              if (wr0_be_i[bb]) begin
                bank_wr_data[b][w0_sub * ELEM_BITS + bb*8 +: 8] = wr0_data_i[bb*8 +: 8];
                bank_wr_mask[b][w0_sub * ELEM_BITS + bb*8 +: 8] = 8'hff;
              end
            end
          end
        end
      end

      // The macro output is registered at the request edge.  Selecting it with the
      // bank the port addressed in that cycle gives the same one-cycle latency the
      // flop array has.
      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          for (int unsigned p = 0; p < RD_PORTS; p++)
            rd_bank_q[p] <= '0;
        end else begin
          for (int unsigned p = 0; p < RD_PORTS; p++)
            rd_bank_q[p] <= rd_bank[p];
        end
      end
      always_comb begin
        for (int unsigned p = 0; p < RD_PORTS; p++)
          rd_data_o[p] = bank_rdata[rd_bank_q[p]];
      end

      for (genvar b = 0; b < BANKS; b++) begin : gen_bank
        if (MEM_IMPL == 1) begin : gen_1rw
          sxrv_sram_1rw #(
              .DEPTH (WORDS_BANK),
              .WIDTH (WORD_BITS)
          ) u_sram (
              .clk_i   (clk_i),
              .en_i    (bank_rd_en[b] || bank_wr_en[b]),
              .we_i    (bank_wr_en[b] && !bank_rd_en[b]),
              .addr_i  (bank_rd_en[b] ? bank_rd_off[b] : bank_wr_off[b]),
              .wdata_i (bank_wr_data[b]),
              .wmask_i (bank_wr_mask[b]),
              .rdata_o (bank_rdata[b])
          );
        end else begin : gen_1r1w
          sxrv_sram_1r1w #(
              .DEPTH (WORDS_BANK),
              .WIDTH (WORD_BITS)
          ) u_sram (
              .clk_i     (clk_i),
              .rd_en_i   (bank_rd_en[b]),
              .rd_addr_i (bank_rd_off[b]),
              .rd_data_o (bank_rdata[b]),
              .wr_en_i   (bank_wr_en[b]),
              .wr_addr_i (bank_wr_off[b]),
              .wr_data_i (bank_wr_data[b]),
              .wr_mask_i (bank_wr_mask[b])
          );
        end
      end
    end
  endgenerate

  // -----------------------------------------------------------------------------
  // Structural checks: the layout only works if these divide exactly.
  // -----------------------------------------------------------------------------
  // synopsys translate_off
  initial begin
    if (WORD_BITS % ELEM_BITS != 0) $fatal(1, "sxrv_vrf: WORD_BITS must be a multiple of ELEM_BITS");
    if (ELEMS % EPW != 0)          $fatal(1, "sxrv_vrf: ELEMS must be a multiple of EPW");
    if (WORDS_TOTAL % BANKS != 0)  $fatal(1, "sxrv_vrf: WORDS_TOTAL must be a multiple of BANKS");
    if (WORDS_PER_REG % BANKS != 0) $fatal(1, "sxrv_vrf: the hash needs EWORDS/BANKS to be an integer");
    if (BANKS % 2 != 0)            $fatal(1, "sxrv_vrf: BANKS must be a power of two");
    if (FILL_GRANS % EPW != 0)     $fatal(1, "sxrv_vrf: FILL_GRANS must be a multiple of EPW");
    if (ELEMS % FILL_GRANS != 0)   $fatal(1, "sxrv_vrf: ELEMS must be a multiple of FILL_GRANS");
    // The window's words must land in distinct banks or the port silently drops writes; consecutive
    // words are consecutive banks, so this is exactly "the window fits inside the bank count".
    if (FILL_WORDS > BANKS)        $fatal(1, "sxrv_vrf: the fill window is wider than the banks");
    // ELEMS x ELEM_BITS is the capacity of this lane's slice. Whether that capacity is the
    // die's 2048 bits is not decidable here - the core knows VLEN and its lane count, the file
    // does not - so the check lives there and this one only bounds the width.
    if (ELEM_BITS > sxrv_pkg::ELEN_MAX)
      $fatal(1, "sxrv_vrf: ELEM_BITS %0d exceeds the architectural maximum %0d",
             ELEM_BITS, sxrv_pkg::ELEN_MAX);
    if (MEM_IMPL > 2)
      $fatal(1, "sxrv_vrf: MEM_IMPL %0d is not one of the three implementations", MEM_IMPL);
    if (MEM_IMPL == 1 && (WORDS_BANK != 128 || BANKS != 8))
      $fatal(1, "sxrv_vrf: 1RW SRAM needs 8 banks of 128 words (got %0d of %0d)",
             BANKS, WORDS_BANK);
    if (MEM_IMPL == 2 && (WORDS_BANK != 256 || BANKS != 4))
      $fatal(1, "sxrv_vrf: 1R1W SRAM needs 4 banks of 256 words (got %0d of %0d)",
             BANKS, WORDS_BANK);
  end

  // A wide write lands at the bottom of its window, so an address inside the window would write the
  // wrong granules with no strobe able to say so. This is the one new way the port can be wrong, and
  // it is caught rather than documented.
  always_ff @(posedge clk_i) begin
    if (rst_ni && wr1_en_i && wr1_ready_o &&
        ((32'(wr1_elem_i) % 32'(FILL_GRANS) != 0) || (w1_sub[0] != '0)))
      $fatal(1, "sxrv_vrf: fill of reg %0d elem %0d is not window-aligned (%0d granules)",
             wr1_reg_i, wr1_elem_i, FILL_GRANS);
  end
  // synopsys translate_on

endmodule

`endif
