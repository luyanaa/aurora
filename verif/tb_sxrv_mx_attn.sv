// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Tensor Milestone 4: online attention with a resident output accumulator, on the
// MXU + RVV core. Software only: no RTL change, no new instruction.
//
// What this bench proves, end to end and in one program:
//
//   * the explicit-panel DMA path delivers four different operand panels per key chunk -
//     A0 = K^T, B0 = Q^T, A1 = P and B1 = V - into the matrix unit's four panel buffers,
//     one descriptor each, and the unit consumes them with the panel bit of `vmmacc`;
//   * a *resident* output accumulator survives three key chunks: the 8 x 8 score tile
//     is computed by the MXU in TF32, read back through the VMRB bridge, reduced online
//     (running max m, running sum l) in the RVF, and the P x V product is accumulated
//     into a shadow-resident accumulator that is rescaled by exp(m_old - m_new) between
//     chunks;
//   * the online Softmax never materializes the full probability matrix: only the
//     running state (m, l) and the resident accumulator O are kept. The only probability
//     block that ever exists is the 8 x 8 chunk block, and it is consumed by the matrix
//     unit as soon as it is written;
//   * the DMA, the MXU and the RVV/SFU units overlap.
//
// Geometry: eight lanes, ELEMS = 32 (VL_ELEMS = 256, ELEN = 64), MX_N = 8 - the 8 x 8
// simulation tile. The attention is eight queries, 24 keys (three chunks of eight), head
// dimension 8 and value dimension 8, all in TF32.
//
// Memory image: a panel source holds binary32 *bit patterns*, not integers. The matrix unit
// reads a panel as binary32, so the integer 1 written as 0x00000001 is a denormal (flushed
// to zero) and the integer -2 written as 0xFFFFFFFE is a NaN - the score tile would then be
// a mix of zeros and saturated maxima instead of the exact dot products it is supposed to
// be. Each source row is 64 bytes apart with its eight elements in the first 32, because
// the copy engine reads whole 64-byte beats and refuses a row that starts inside one. The
// elements are 4 bytes apart inside that 32-byte window, so the image is written with a
// read-modify-write of the 64-bit memory word.
//
// Orientation: the score tile is *key major*. C[key][query], so a key's eight query
// probabilities are eight contiguous elements, and the P block needs no transpose before
// it becomes the A1 panel: the panel row of key k is exactly elements 8k..8k+7 of the
// chunk's probability block. The running maximum is kept per query, in the order-preserving
// unsigned key domain (there is no elementwise FP max in the ISA), reduced with the same
// slide butterfly the sum uses; the per-query maximum and the per-query alpha are broadcast
// into the key-major tile and the query-major accumulator with vrgather.vv.
//
// The checks are deliberately layered so that a failure says where it is:
//
//   1. the score tile that comes out of the MXU equals the exact integer reference - the
//      test data are small integers, so the TF32 dot product is exact. The tile holds
//      binary32, so the comparison is on the value, not on the bit pattern;
//   2. the P block the Softmax wrote equals the reference exponentials to within the
//      SFU's published 2^-12 relative error;
//   3. the normalized output equals the binary64 online-Softmax reference. The reference
//      truncates the probabilities to TF32 before the value product, because that is what
//      the matrix unit does when it unpacks the P panel: a 2^-11 relative error on the
//      probabilities, which is the price of the TF32 panel format.
//
// Kept outside `make check` like `sim-core32`: this bench builds the die lane geometry
// (N_LANES = 8), which is far heavier than the reduced 4-lane shape.

`ifndef TB_SXRV_MX_ATTN_SV
`define TB_SXRV_MX_ATTN_SV

module tb_sxrv_mx_attn #(
    // Accumulator map configuration, overridden on the Verilator command line.
    // 8/8 is the legacy identity map; 32/16 is the full Attention map (17 live values);
    // 16/8 is the small four-bit-id / eight-home map.
    parameter int unsigned MX_NTILES     = 8,
    parameter int unsigned MX_PHYS_TILES = 8
);

  localparam int unsigned LANES  = 8;
  localparam int unsigned ELEMS  = sxrv_pkg::VL_ELEMS / LANES;  // 32
  localparam int unsigned VL32   = 2 * LANES * ELEMS;           // 512 SEW-32 elements
  localparam int unsigned MX     = 8;                            // the tile is 8 x 8
  localparam int unsigned AXI_W  = 512;
  localparam int unsigned AXI_ID = 4;

  // Attention geometry.
  localparam int unsigned NQ      = 8;   // queries
  localparam int unsigned NKEY    = 24;  // keys, in three chunks of eight
  localparam int unsigned NCHUNK  = 8;   // keys per chunk
  // The sequence length is a run-time argument (`+NKEY=`), so the reference arrays and
  // the memory map are sized for the longest sequence the bench accepts and the loops
  // run over the run-time value.  2048 keys is 256 chunks of eight, which is the
  // sequence length the milestone asks for.
  localparam int unsigned NKEY_MAX = 2048;
  localparam int unsigned NCH_MAX  = NKEY_MAX / NCHUNK;
  // One accumulator tile is 8 x 8: eight queries and eight value columns.  The number
  // of independent value tiles is a run-time argument (`+NVT=`): each tile is its own
  // accumulator id (0..nvt-1), its own V panel and its own output block, and the score
  // accumulator uses id nvt.  Four tiles (NDV = 32) is the largest default this bench
  // accepts because the memory model carries 4 MiB and the acc_id field is three bits.
  localparam int unsigned VTILE   = 8;   // value columns in one accumulator tile
  // Five-bit logical accumulator ids: nvt value tiles 0..nvt-1 plus the score accumulator
  // nvt, so NVT_MAX = 16 needs ids 0..16 and a 32-slot logical map (17 live values).
  // NVT_MAX = 8 (NDV = 64) needs ids 0..8 and fits a 16-slot logical map.
  localparam int unsigned NVT_MAX = 16;
  localparam int unsigned NDV_MAX = NVT_MAX * VTILE;
  int unsigned nvt;                       // number of value tiles, from +NVT=
  int unsigned ndv;                       // nvt * VTILE
  int unsigned batch_size;                // value tiles processed per pass (from +BATCH= or auto)
  int unsigned nbatches;                  // nvt / batch_size
  int unsigned cur_batch_base;            // first global value tile of the active batch
  localparam int unsigned KMAX    = 8;   // the words one matrix pass consumes

  // The head dimension is a run-time parameter, because a matrix pass is eight words deep
  // and a longer head dimension has to be split into several passes that accumulate into
  // one accumulator. `hd` is the head dimension in elements and `nkb` is the number of
  // K blocks it is split into: a head dimension of 8 is one block, 32 is four, 128 is
  // sixteen. The bench takes it from +HD=..., and 8 is the default.
  int unsigned hd;
  int unsigned nkb;
  int unsigned nkey;
  int unsigned nch;
  int unsigned seg_mode;  // +SEG=1: query-major segmented reduce + broadcast softmax
  int unsigned pipe_mode; // +PIPE=1: drop redundant fences in pure-vector causal mask
  int unsigned lay_mode;  // +LAY=0/1 (default 1 with SEG): query-major vmread layout pack

  // The score pass's input formats, in the matrix unit's own order
  // (rtl/sxrv/sxrv_mx_pkg.sv:72-78).  A word holds `fmt_epw(f)` elements, and the
  // array sums the elements of a word into one accumulator, so a narrower format
  // contracts more of the head dimension per pass.
  localparam int unsigned FMT_N    = 4;
  localparam int unsigned FMT_TF32 = 0;
  localparam int unsigned FMT_BF16 = 1;
  localparam int unsigned FMT_FP16 = 2;
  localparam int unsigned FMT_FP8  = 3;

  function automatic int unsigned fmt_epw(input int unsigned f);
    case (f)
      FMT_TF32: return 1;
      FMT_BF16: return 2;
      FMT_FP16: return 2;
      default:  return 4;
    endcase
  endfunction

  function automatic string fmt_name(input int unsigned f);
    case (f)
      FMT_TF32: return "TF32";
      FMT_BF16: return "BF16";
      FMT_FP16: return "FP16";
      default:  return "FP8";
    endcase
  endfunction

  // How many passes a head dimension of `hd` takes in format f: a pass contracts
  // eight words, and a word holds `fmt_epw(f)` elements.
  function automatic int unsigned fmt_nkb(input int unsigned f);
    int unsigned per;
    begin
      per  = KMAX * fmt_epw(f);
      fmt_nkb = (hd + per - 1) / per;
    end
  endfunction

  // ------------------------------------------------------------------ vector registers
  // The whole program lives in v1..v29. The running state is two registers: the running
  // maximum is an eight-element vector (one element per query) held as an order-preserving
  // unsigned key, and the running sum is the same eight-element vector in binary32.
  localparam int unsigned R_M      = 5'd1;   // v1    the running maximum, float, 0..7
  localparam int unsigned R_MAX0   = 5'd2;   // v2    score-key half 0 / maximum temp
  localparam int unsigned R_MAX1   = 5'd3;   // v3    score-key half 1
  localparam int unsigned R_MNEW   = 5'd4;   // v4    the new maximum, per query, 0..7
  localparam int unsigned R_ALPHA  = 5'd5;   // v5    the rescale factor, per query, 0..7
  localparam int unsigned R_SC0    = 5'd6;   // v6    the score tile, keys 0..3
  localparam int unsigned R_SC1    = 5'd7;   // v7    the score tile, keys 4..7
  localparam int unsigned R_P0     = 5'd8;   // v8    the probabilities, keys 0..3
  localparam int unsigned R_P1     = 5'd9;   // v9    the probabilities, keys 4..7
  localparam int unsigned R_T0     = 5'd10;  // v10   butterfly temporary
  localparam int unsigned R_T1     = 5'd11;  // v11   butterfly temporary
  localparam int unsigned R_T2     = 5'd12;  // v12   butterfly temporary
  localparam int unsigned R_SUM    = 5'd13;  // v13   the chunk sum, one element per query
  localparam int unsigned R_SUM1   = 5'd14;  // v14   the second half's sum
  localparam int unsigned R_L      = 5'd15;  // v15   the running sum, one element per query
  localparam int unsigned R_ROW    = 5'd16;  // v16   free: it was the P row scratch
  localparam int unsigned R_O0     = 5'd17;  // v17   the accumulator, queries 0..3
  localparam int unsigned R_O1     = 5'd18;  // v18   the accumulator, queries 4..7
  localparam int unsigned R_F0     = 5'd19;  // v19   the final accumulator, queries 0..3
  localparam int unsigned R_F1     = 5'd20;  // v20   the final accumulator, queries 4..7
  localparam int unsigned R_INV    = 5'd21;  // v21   one over the running sum
  localparam int unsigned R_FROW   = 5'd22;  // v22   one query row of the output
  localparam int unsigned R_FACT   = 5'd23;  // v23   the row's normalization factor
  localparam int unsigned R_ZERO   = 5'd24;  // v24   zero
  localparam int unsigned R_SEED   = 5'd25;  // v25   the -inf seed
  // Per-query gather index vectors and the key-domain running maximum (v26..v29).
  localparam int unsigned R_IDX_PROB = 5'd26; // v26   i % 8, the key-major broadcast
  localparam int unsigned R_IDX_O0   = 5'd27; // v27   i / 8, accumulator queries 0..3
  localparam int unsigned R_IDX_O1   = 5'd28; // v28   4 + i / 8, accumulator queries 4..7
  localparam int unsigned R_KM       = 5'd29; // v29   running maximum, order-preserving key
  // v30 holds the whole P block of a chunk: the eight key rows in panel order, so the
  // operand panel can be filled from the vector register without a memory round trip.
  localparam int unsigned R_P        = 5'd30;
  // v31 holds the -inf broadcast the causal mask writes into the masked-out scores.
  localparam int unsigned R_NINF     = 5'd31;
  localparam logic [5:0] F6_VRGATHER_VV = 6'h0C; // OPIVV vd = vs2[vs1]
  localparam logic [5:0] F6_VSLIDEUP   = 6'h0E; // OPIVX/OPIVI vd = vs2 shifted up
  localparam logic [5:0] F6_VMV        = 6'h17; // OPIVV vmv.v.v, and with vm = 0 a masked move

  // Accumulator ids. Each output value tile owns one logical accumulator id (0..nvt-1); the
  // score tile uses id nvt.  The 5-bit logical map supports up to NVT_MAX = 16 value tiles
  // (NDV = 128) with score id 16; NDV = 64 uses ids 0..7 and score id 8.  The plain and
  // causal phases reuse the same ids: the end of each phase flushes every output tile to its
  // SRAM home, and every chunk zeroes the score accumulator before its first K block.  The
  // logical-id legality check is against the configured MX_NTILES (16 for the small map,
  // 32 for the full Attention map), not against the 3-bit legacy field.
  // Value tiles inside the active batch own logical ids 0..batch_size-1, and the score
  // accumulator uses id batch_size.  Without batching (batch_size == nvt) this is exactly the
  // old mapping (value tile t -> id t, score -> id nvt).  With batching the logical ids are
  // released by the batch flush and reused by the next batch, so a small map never has to
  // name or hold more than one batch's value tiles plus the score tile at once.
  function automatic logic [4:0] acc_out_id(input int unsigned t);
    return 5'(t - cur_batch_base);
  endfunction

  function automatic logic [4:0] acc_score_id();
    return 5'(batch_size);
  endfunction

  // Memory map. Every block is 64-byte aligned; every panel source row is 64 bytes apart,
  // because the copy engine reads whole beats and refuses a row that starts inside one.
  //
  // The map is computed at run time rather than declared, because the head dimension is:
  // a head dimension of 32 needs four times the rows that a head dimension of eight does,
  // and the map has to follow it. `build_map` lays the blocks out in the order the program
  // uses them.
  int unsigned Q_BASE;      // Q^T, one row per head dimension
  int unsigned K_BASE;      // K^T chunk p, at K_BASE + p*CHUNK_STR
  int unsigned V_BASE;      // V chunk p, at V_BASE + p*0x200
  int unsigned P_BASE;      // the region the probability block must never reach
  int unsigned NEG_BASE;    // the -inf seed
  int unsigned DESC_BASE;   // the descriptors
  int unsigned DBG_BASE;    // the score tiles, one 0x100 per chunk
  int unsigned OUT_BASE;    // the output, 8 rows x 64 B
  int unsigned GUARD_BASE;  // sentinel guards
  int unsigned L_BASE;      // the running sum l, 8 x 4 B
  int unsigned DIAG_BASE;   // directed vrgather.vv scratch
  int unsigned DBG2_BASE;   // the causal phase's score tiles
  int unsigned OUT2_BASE;   // the causal phase's output
  int unsigned L2_BASE;     // the causal phase's running sum
  int unsigned CHUNK_STR;   // the stride between the K blocks: one head dimension per row
  int unsigned V_STR;       // the stride between the V blocks: eight keys per chunk
  int unsigned FQ_BASE;     // the format phase's Q, one block per format
  int unsigned FK_BASE;     // the format phase's K, one block per format
  int unsigned FSTRIDE;     // the stride between the format phase's blocks
  int unsigned FDBG_BASE;   // the format phase's score tiles, one 0x100 per format
  int unsigned FDESC_BASE;  // the format phase's descriptors

  // The descriptor slots, laid out after the data blocks: one A0 slot per (chunk, K
  // block), one B0 slot per K block and one B1 slot per chunk. The A1 panel has no
  // descriptor at all: it is filled by the VRF -> operand bypass.
  int unsigned DESC_A0;
  int unsigned DESC_B0;
  int unsigned DESC_B1;

  // The format phase's descriptor slots: one A and one B slot per (format, K block).
  function automatic int unsigned fd_a0(input int unsigned f, input int unsigned b);
    return FDESC_BASE + (f * nkb + b) * 64;
  endfunction

  function automatic int unsigned fd_b0(input int unsigned f, input int unsigned b);
    return FDESC_BASE + (FMT_N * nkb + f * nkb + b) * 64;
  endfunction

  // One value descriptor per (chunk, value tile): B1 carries eight keys of V and the
  // tile's eight columns live in its own 0x200 source block.
  function automatic int unsigned db1(input int unsigned p, input int unsigned t);
    return DESC_B1 + (p * nvt + t) * 64;
  endfunction

  // The map, laid out in the order the program uses it. The head dimension decides how
  // much room the K region needs, and the K blocks decide how many descriptors there are:
  // one A descriptor per (chunk, K block), one B descriptor per K block, and one B
  // descriptor per chunk for the value panel.
  task automatic build_map();
    int unsigned desc_slots;
    begin
      hd  = 8;
      void'($value$plusargs("HD=%d", hd));
      nkey = NKEY;
      void'($value$plusargs("NKEY=%d", nkey));
      nvt = 1;
      void'($value$plusargs("NVT=%d", nvt));
      // Batching defaults to one pass when the configured logical map can name every value
      // tile plus the score accumulator.  On a map too narrow for nvt + 1 live values (the
      // small 16-slot map with 16 value tiles) pick the largest divisor of nvt that leaves
      // room for the score id; +BATCH= overrides it.
      batch_size = nvt;
      if ((nvt + 1) > MX_NTILES) begin
        batch_size = 1;
        for (int unsigned b = 1; b < nvt; b++)
          if (((nvt % b) == 0) && ((b + 1) <= MX_NTILES)) batch_size = b;
      end
      void'($value$plusargs("BATCH=%d", batch_size));
      if ((batch_size < 1) || (batch_size > nvt) || ((nvt % batch_size) != 0) ||
          ((batch_size + 1) > MX_NTILES))
        $fatal(1, "tb_sxrv_mx_attn: batch size %0d must divide nvt %0d and need %0d <= %0d logical ids",
               batch_size, nvt, batch_size + 1, MX_NTILES);
      nbatches = nvt / batch_size;
      cur_batch_base = 0;
      seg_mode = 0;
      void'($value$plusargs("SEG=%d", seg_mode));
      pipe_mode = 0;
      void'($value$plusargs("PIPE=%d", pipe_mode));
      lay_mode = 1;
      void'($value$plusargs("LAY=%d", lay_mode));
      if ((nvt < 1) || (nvt > NVT_MAX))
        $fatal(1, "tb_sxrv_mx_attn: the value tile count must be 1..%0d, got %0d",
               NVT_MAX, nvt);
      ndv = nvt * VTILE;
      if ((hd == 0) || ((hd % KMAX) != 0))
        $fatal(1, "tb_sxrv_mx_attn: the head dimension must be a positive multiple of %0d, got %0d",
               KMAX, hd);
      nkb = hd / KMAX;
      // The sequence length: a whole number of chunks, and at least three of them
      // because the checks about the later chunks (the rescale, the spread of the
      // per-query maxima) are about the second and the third.
      if ((nkey < 3 * NCHUNK) || ((nkey % NCHUNK) != 0) || (nkey > NKEY_MAX))
        $fatal(1, "tb_sxrv_mx_attn: the sequence length must be a multiple of %0d between %0d and %0d, got %0d",
               NCHUNK, 3 * NCHUNK, NKEY_MAX, nkey);
      nch = nkey / NCHUNK;
      desc_slots = nch * nkb + nkb + nch * nvt + 4;
      Q_BASE     = 32'h0000_0200;
      CHUNK_STR  = hd * 64;
      V_STR      = nvt * 32'h0000_0200;
      K_BASE     = Q_BASE + hd * 64;
      V_BASE     = K_BASE + nch * CHUNK_STR;
      P_BASE     = V_BASE + nch * V_STR;
      NEG_BASE   = P_BASE + nch * V_STR;
      DESC_BASE  = NEG_BASE + 32'h100;
      DESC_A0    = DESC_BASE;
      DESC_B0    = DESC_BASE + nch * nkb * 64;
      DESC_B1    = DESC_BASE + (nch * nkb + nkb) * 64;
      DBG_BASE   = DESC_BASE + desc_slots * 64;
      OUT_BASE   = DBG_BASE + nch * 32'h100;
      GUARD_BASE = OUT_BASE + nvt * 32'h200 + 32'h100;
      L_BASE     = GUARD_BASE + 32'h100;
      DIAG_BASE  = L_BASE + 32'h100;
      DBG2_BASE  = DIAG_BASE + 32'h200;
      OUT2_BASE  = DBG2_BASE + nch * 32'h100;
      L2_BASE    = OUT2_BASE + nvt * 32'h200 + 32'h100;
      // The format phase's blocks.  A format's block is as long as the widest
      // format's, which is the TF32 one: one row per head dimension.
      FSTRIDE    = hd * 64;
      FQ_BASE    = L2_BASE + 32'h400;
      FK_BASE    = FQ_BASE + FMT_N * FSTRIDE;
      FDBG_BASE  = FK_BASE + FMT_N * FSTRIDE;
      FDESC_BASE = FDBG_BASE + FMT_N * 32'h100;
      // The map has to fit in the memory model: a map that runs past the model's words
      // would wrap, and a wrapped map is a bench that passes for the wrong reason.
      // 128 head dimension x 2048 keys needs roughly 3 MiB for the K blocks and
      // descriptor tables, so the model carries 4 MiB (WORDS * 8 bytes).
      if ((FDESC_BASE + (FMT_N * nkb + nch * nkb + nkb + nch + 4) * 64) > 32'h0040_0000)
        $fatal(1, "tb_sxrv_mx_attn: the map for %0d keys needs more than the memory model's 4 MiB",
               nkey);
    end
  endtask

  // The four panel buffers, decoded from bits [11:10] of the destination offset, and the
  // panel state indices they correspond to.
  localparam logic [31:0] PAN_A0 = 32'h4000_0000;
  localparam logic [31:0] PAN_A1 = 32'h4000_0400;
  localparam logic [31:0] PAN_B0 = 32'h4000_0800;
  localparam logic [31:0] PAN_B1 = 32'h4000_0C00;
  localparam int unsigned PS_A0 = 0;
  localparam int unsigned PS_A1 = 1;
  localparam int unsigned PS_B0 = 2;
  localparam int unsigned PS_B1 = 3;

  localparam logic [63:0] VTYPE32 = 64'h10;  // SEW32, LMUL1, vta = 0, vma = 0
  localparam logic [63:0] VTYPE32_TA = 64'h50;  // SEW32, LMUL1, vta = 1 (segmented ops)

  logic clk = 1'b0;
  logic rst_n = 1'b0;
  always #1 clk = ~clk;

  int unsigned cyc;
  always_ff @(posedge clk) if (!rst_n) cyc <= 0; else cyc <= cyc + 1;

  int unsigned checks = 0;
  int unsigned errors = 0;

  // Optional liveness heartbeat (`+HB=<cycles>`): prints the queue and MXU state periodically
  // so a long Attention run can be distinguished from a stuck one without waiting for the
  // phase's final summary line.
  int unsigned hb_period;
  initial begin
    hb_period = 0;
    void'($value$plusargs("HB=%d", hb_period));
  end
  always @(posedge clk) begin
    if (rst_n && (hb_period != 0) && ((cyc % hb_period) == 0)) begin
      $display("HB cyc=%0d viq=%0d busy=%b empty=%b iv=%b ia=%b iqto=%0d mxu=%0d op=%0d acc=%0d evict=%b rec=%b fl=%b pend=%b free_h=%0d dispv=%b dispr=%b d0v=%b d0i=%0d head=%0d bar=%b/%0d",
               cyc, viq_count, busy, empty, i_valid, i_accept, issue_timeouts,
               dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.state_q,
               dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.op_q,
               dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.acc_id_q,
               dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.evict_q,
               dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.rec_q.valid,
               dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.fl_q.valid,
               dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.pend_q.valid,
               dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.free_home_count,
               dut.i_seq.i_viq.disp_valid_o, dut.i_seq.i_viq.disp_ready_i,
               dut.i_seq.i_viq.d0_valid_q[0], dut.i_seq.i_viq.d0_idx_q[0],
               dut.i_seq.i_viq.head,
               dut.i_seq.i_viq.barrier_valid, dut.i_seq.i_viq.barrier_idx);
      if (viq_count == 16) begin
        for (int unsigned k = 0; k < 16; k++) begin
          if (dut.i_seq.i_viq.ent[k].valid) begin
            $display("  Q[%0d] op=%0d fu=%0d done=%b disp=%b ready=%b age=%0d wait=%b retire=%b vd=%0d arch=%0d fence=%b",
                     k, dut.i_seq.i_viq.ent[k].op, dut.i_seq.i_viq.ent[k].fu,
                     dut.i_seq.i_viq.completed[k], dut.i_seq.i_viq.dispatched[k],
                     dut.i_seq.i_viq.ready_q[k], dut.i_seq.i_viq.age[k],
                     dut.i_seq.i_viq.wait_bm_q[k],
                     (dut.i_seq.i_viq.retire_valid_o && dut.i_seq.i_viq.retire_ack_i &&
                      (dut.i_seq.i_viq.head == k)),
                     dut.i_seq.i_viq.ent[k].vd_arch,
                     dut.i_seq.i_viq.ent[k].vd_arch,
                     dut.i_seq.i_viq.ent[k].is_fence);
          end
        end
      end
    end
  end

  task automatic check(input string name, input bit cond);
    checks++;
    if (!cond) begin
      errors++;
      $display("FAIL %0s", name);
    end else begin
      $display("PASS %0s", name);
    end
  endtask

  // ------------------------------------------------------------------ CV-X-IF issue port
  // The two memory ports' handshake signals, as the shared memory sees them.
  logic        m0_arvalid, m0_arready, m0_rvalid, m0_rready, m0_awvalid, m0_awready;
  logic        m0_wvalid, m0_wready, m0_bvalid, m0_bready;
  logic        m1_arvalid, m1_arready, m1_rvalid, m1_rready, m1_awvalid, m1_awready;
  logic        m1_wvalid, m1_wready, m1_bvalid, m1_bready;
  logic [AXI_ID-1:0] m0_rid, m0_bid, m1_rid, m1_bid;
  logic [AXI_W-1:0]  m0_rdata, m1_rdata;
  logic [1:0]        m0_rresp, m0_bresp, m1_rresp, m1_bresp;
  logic              m0_rlast, m1_rlast;

  logic             i_valid, i_ready, i_accept;
  logic [31:0]      i_instr;
  logic [7:0]       i_id;
  logic [63:0]      i_rs1, i_vl, i_vtype;
  logic             r_valid, r_ready, r_we;
  logic [7:0]       r_id;
  logic [63:0]      r_data;
  logic [4:0]       r_rd;
  logic             f_valid;
  logic [7:0]       f_id;
  logic [63:0]      f_tval;
  logic [3:0]       f_cause;
  logic [15:0]      f_vstart;

  logic             busy, empty, barrier, viq_full;
  logic [4:0]       viq_count;
  logic [7:0]       free_pr;
  logic [31:0]      perf_accept, perf_dispatch, perf_dual, perf_elem, perf_compute, perf_stall;
  logic [31:0]      perf_fence_stall;
  logic [31:0]      perf_bridge_busy, perf_bridge_fill_stall, perf_bridge_drain_stall;
  logic [31:0]      perf_bridge_copy_cycles, perf_bridge_lsu_conflict, perf_bridge_bytes;
  logic [31:0]      perf_issued_granules, perf_masked_elem, perf_tail_cycles;
  logic [31:0]      perf_reduce_cycles, perf_perm_cycles, perf_viq_raw_stall;
  logic [31:0]      perf_seg_reduce_cycles, perf_seg_broadcast_cycles;
  logic [31:0]      perf_layout_gather_cycles, perf_layout_slide_cycles;
  logic [31:0]      perf_old_vd_fetch_cycles, perf_perm_source_wait, perf_perm_writeback_wait;
  logic [31:0]      perf_sfu_wait_cycles, perf_mxu_wait_rvv;
  logic [sxrv_pkg::DMA_TAGS-1:0] dma_done, dma_fault;
  logic             tb_flush = 1'b0;
  logic             result_ready = 1'b1;
  logic [2:0]       frm = 3'b000;
  logic [4:0]       fflags;

  // ------------------------------------------------------------------ AXI masters
  logic [AXI_ID-1:0] arid, awid, rid, bid;
  logic [31:0]       araddr, awaddr;
  logic [7:0]        arlen, awlen;
  logic [2:0]        arsize, awsize;
  logic [1:0]        arburst, awburst, rresp, bresp;
  logic              arvalid, arready, rvalid, rready, rlast;
  logic [AXI_W-1:0]  rdata;
  logic              awvalid, awready, wvalid, wready, wlast, bvalid, bready;
  logic [AXI_W-1:0]  wdata;
  logic [AXI_W/8-1:0] wstrb;

  logic [AXI_ID-1:0] dma_arid, dma_awid, dma_rid, dma_bid;
  logic [31:0]       dma_araddr, dma_awaddr;
  logic [7:0]        dma_arlen, dma_awlen;
  logic [2:0]        dma_arsize, dma_awsize;
  logic [1:0]        dma_arburst, dma_awburst, dma_rresp, dma_bresp;
  logic              dma_arvalid, dma_arready, dma_rvalid, dma_rready, dma_rlast;
  logic              dma_awvalid, dma_awready, dma_wvalid, dma_wready, dma_wlast;
  logic              dma_bvalid, dma_bready;
  logic [AXI_W-1:0]  dma_rdata, dma_wdata;
  logic [AXI_W/8-1:0] dma_wstrb;

  sxrv_core #(
      .N_LANES    (LANES),
      .ELEMS      (ELEMS),
      .AXI_DATA_W (AXI_W),
      .AXI_ID_W   (AXI_ID),
      .MX_N       (MX),
      .MX_NTILES  (MX_NTILES),
      .MX_PHYS_TILES (MX_PHYS_TILES),
      .MX_EPW     (4)
  ) dut (
      .clk_i           (clk),
      .rst_ni          (rst_n),
      .xlat_en_i         (1'b0),
      .xlat_asid_i       (9'd0),
      .xlat_priv_i       (2'b01),
      .xlat_sum_i        (1'b0),
      .xlat_mxr_i        (1'b0),
      .xlat_satp_ppn_i   (44'd0),
      .xlat_mode_sv39_i  (1'b0),
      .sfence_valid_i    (1'b0),
      .sfence_asid_i     (9'd0),
      .sfence_all_asids_i(1'b0),
      .sfence_vaddr_i    (1'b0),
      .sfence_page_i     (64'd0),
      .issue_valid_i   (i_valid),
      .issue_ready_o   (i_ready),
      .issue_instr_i   (i_instr),
      .issue_id_i      (i_id),
      .issue_accept_o  (i_accept),
      .issue_rs1_i     (i_rs1),
      .issue_rs2_i     (64'd0),
      .vl_i            (i_vl),
      .vtype_i         (i_vtype),
      .vstart_i        (16'd0),
      .kill_valid_i    (1'b0),
      .kill_id_i       (8'h0),
      .flush_i         (tb_flush),
      .result_valid_o  (r_valid),
      .result_ready_i  (result_ready),
      .result_id_o     (r_id),
      .result_data_o   (r_data),
      .result_rd_o     (r_rd),
      .result_we_o     (r_we),
      .fault_valid_o   (f_valid),
      .fault_id_o      (f_id),
      .fault_tval_o    (f_tval),
      .fault_cause_o   (f_cause),
      .fault_vstart_o  (f_vstart),
      .axi_arid_o      (arid),
      .axi_araddr_o    (araddr),
      .axi_arlen_o     (arlen),
      .axi_arsize_o    (arsize),
      .axi_arburst_o   (arburst),
      .axi_arvalid_o   (arvalid),
      .axi_arready_i   (arready),
      .axi_rid_i       (rid),
      .axi_rdata_i     (rdata),
      .axi_rresp_i     (rresp),
      .axi_rlast_i     (rlast),
      .axi_rvalid_i    (rvalid),
      .axi_rready_o    (rready),
      .axi_awid_o      (awid),
      .axi_awaddr_o    (awaddr),
      .axi_awlen_o     (awlen),
      .axi_awsize_o    (awsize),
      .axi_awburst_o   (awburst),
      .axi_awvalid_o   (awvalid),
      .axi_awready_i   (awready),
      .axi_wdata_o     (wdata),
      .axi_wstrb_o     (wstrb),
      .axi_wlast_o     (wlast),
      .axi_wvalid_o    (wvalid),
      .axi_wready_i    (wready),
      .axi_bid_i       (bid),
      .axi_bresp_i     (bresp),
      .axi_bvalid_i    (bvalid),
      .axi_bready_o    (bready),
      .dma_arid_o      (dma_arid),
      .dma_araddr_o    (dma_araddr),
      .dma_arlen_o     (dma_arlen),
      .dma_arsize_o    (dma_arsize),
      .dma_arburst_o   (dma_arburst),
      .dma_arvalid_o   (dma_arvalid),
      .dma_arready_i   (dma_arready),
      .dma_rid_i       (dma_rid),
      .dma_rdata_i     (dma_rdata),
      .dma_rresp_i     (dma_rresp),
      .dma_rlast_i     (dma_rlast),
      .dma_rvalid_i    (dma_rvalid),
      .dma_rready_o    (dma_rready),
      .dma_awid_o      (dma_awid),
      .dma_awaddr_o    (dma_awaddr),
      .dma_awlen_o     (dma_awlen),
      .dma_awsize_o    (dma_awsize),
      .dma_awburst_o   (dma_awburst),
      .dma_awvalid_o   (dma_awvalid),
      .dma_awready_i   (dma_awready),
      .dma_wdata_o     (dma_wdata),
      .dma_wstrb_o     (dma_wstrb),
      .dma_wlast_o     (dma_wlast),
      .dma_wvalid_o    (dma_wvalid),
      .dma_wready_i    (dma_wready),
      .dma_bid_i       (dma_bid),
      .dma_bresp_i     (dma_bresp),
      .dma_bvalid_i    (dma_bvalid),
      .dma_bready_o    (dma_bready),
      .dma_done_o      (dma_done),
      .dma_fault_o     (dma_fault),
      .busy_o          (busy),
      .frm_i           (frm),
      .fflags_o        (fflags),
      .fflags_clear_i  (1'b0),
      .vxrm_i          (2'b00),
      .vxsat_o         (),
      .vxsat_clear_i   (1'b0),
      .empty_o         (empty),
      .viq_count_o     (viq_count),
      .free_pr_o       (free_pr),
      .barrier_o       (barrier),
      .viq_full_o      (viq_full),
      .perf_fence_stall_o(perf_fence_stall),
      .perf_accept_o   (perf_accept),
      .perf_dispatch_o (perf_dispatch),
      .perf_dual_o     (perf_dual),
      .perf_elem_o     (perf_elem),
      .perf_compute_o  (perf_compute),
      .perf_stall_o    (perf_stall),
      .perf_bridge_busy_o(perf_bridge_busy),
      .perf_bridge_fill_stall_o(perf_bridge_fill_stall),
      .perf_bridge_drain_stall_o(perf_bridge_drain_stall),
      .perf_bridge_copy_cycles_o(perf_bridge_copy_cycles),
      .perf_bridge_lsu_conflict_o(perf_bridge_lsu_conflict),
      .perf_bridge_bytes_o(perf_bridge_bytes),
      .perf_mask_ops_o           (),
      .perf_mask_hits_o          (),
      .perf_mask_windows_o       (),
      .perf_mask_busy_o          (),
      .perf_mask_inval_o         (),
      .perf_mask_drain_conflict_o     (),
      .perf_mask_drain_mem_conflict_o (),
      .perf_mask_dispatch_stall_o     (),
      .perf_engine_sfu_conflict_o     (),
      .perf_narrow_sfu_conflict_o     (),
      .perf_issued_granules_o(perf_issued_granules),
      .perf_masked_elem_o    (perf_masked_elem),
      .perf_tail_cycles_o    (perf_tail_cycles),
      .perf_reduce_cycles_o  (perf_reduce_cycles),
      .perf_perm_cycles_o    (perf_perm_cycles),
      .perf_seg_reduce_cycles_o(perf_seg_reduce_cycles),
      .perf_seg_broadcast_cycles_o(perf_seg_broadcast_cycles),
      .perf_layout_gather_cycles_o(perf_layout_gather_cycles),
      .perf_layout_slide_cycles_o(perf_layout_slide_cycles),
      .perf_old_vd_fetch_cycles_o(perf_old_vd_fetch_cycles),
      .perf_perm_source_wait_o(perf_perm_source_wait),
      .perf_perm_writeback_wait_o(perf_perm_writeback_wait),
      .perf_viq_raw_stall_o  (perf_viq_raw_stall),
      .perf_sfu_wait_cycles_o(perf_sfu_wait_cycles),
      .perf_mxu_wait_rvv_o   (perf_mxu_wait_rvv)
  );

  // ------------------------------------------------------------------ shared vector/DMA memory
  logic        ram_we;
  logic [31:0] ram_addr;
  logic [63:0] ram_wdata, ram_rdata;

  sxrv_soc_mem #(
      .P0_DATA_W(AXI_W),
      .P0_ID_W  (AXI_ID),
      .P1_DATA_W(AXI_W),
      .P1_ID_W  (AXI_ID),
      .ADDR_W   (32),
      .BASE     (64'h0),
      .WORDS    (524288),
      .P0_RD_SLOTS(4),
      .P1_RD_SLOTS(4)
  ) i_ram (
      .clk_i       (clk),
      .rst_ni      (rst_n),
      .lat_i       (16'd4),
      .osd_i       (5'd4),
      .bslots_i    (4'd4),
      .p0_ar_id    (arid),
      .p0_ar_addr  (araddr),
      .p0_ar_len   (arlen),
      .p0_ar_size  (arsize),
      .p0_ar_burst (arburst),
      .p0_ar_valid (m0_arvalid),
      .p0_ar_ready (m0_arready),
      .p0_r_id     (m0_rid),
      .p0_r_data   (m0_rdata),
      .p0_r_resp   (m0_rresp),
      .p0_r_last   (m0_rlast),
      .p0_r_valid  (m0_rvalid),
      .p0_r_ready  (m0_rready),
      .p0_aw_id    (awid),
      .p0_aw_addr  (awaddr),
      .p0_aw_len   (awlen),
      .p0_aw_size  (awsize),
      .p0_aw_burst (awburst),
      .p0_aw_valid (m0_awvalid),
      .p0_aw_ready (m0_awready),
      .p0_w_data   (wdata),
      .p0_w_strb   (wstrb),
      .p0_w_last   (wlast),
      .p0_w_valid  (wvalid),
      .p0_w_ready  (wready),
      .p0_b_id     (m0_bid),
      .p0_b_resp   (m0_bresp),
      .p0_b_valid  (m0_bvalid),
      .p0_b_ready  (m0_bready),
      .p1_ar_id    (dma_arid),
      .p1_ar_addr  (dma_araddr),
      .p1_ar_len   (dma_arlen),
      .p1_ar_size  (dma_arsize),
      .p1_ar_burst (dma_arburst),
      .p1_ar_valid (m1_arvalid),
      .p1_ar_ready (m1_arready),
      .p1_r_id     (m1_rid),
      .p1_r_data   (m1_rdata),
      .p1_r_resp   (m1_rresp),
      .p1_r_last   (m1_rlast),
      .p1_r_valid  (m1_rvalid),
      .p1_r_ready  (m1_rready),
      .p1_aw_id    (dma_awid),
      .p1_aw_addr  (dma_awaddr),
      .p1_aw_len   (dma_awlen),
      .p1_aw_size  (dma_awsize),
      .p1_aw_burst (dma_awburst),
      .p1_aw_valid (m1_awvalid),
      .p1_aw_ready (m1_awready),
      .p1_w_data   (dma_wdata),
      .p1_w_strb   (dma_wstrb),
      .p1_w_last   (dma_wlast),
      .p1_w_valid  (dma_wvalid),
      .p1_w_ready  (dma_wready),
      .p1_b_id     (dma_bid),
      .p1_b_resp   (dma_bresp),
      .p1_b_valid  (m1_bvalid),
      .p1_b_ready  (m1_bready),
      .pre_we_i    (ram_we),
      .pre_addr_i  (ram_addr),
      .pre_data_i  (ram_wdata),
      .peek_addr_i (ram_addr),
      .peek_data_o(ram_rdata)
  );

  // The handshakes are direct wires: this bench has no random backpressure, so that the
  // only thing it measures is the program.
  assign m0_arvalid = arvalid;
  assign arready    = m0_arready;
  assign m0_rready  = rready;
  assign rvalid     = m0_rvalid;
  assign rid        = m0_rid;
  assign rdata      = m0_rdata;
  assign rresp      = m0_rresp;
  assign rlast      = m0_rlast;
  assign m0_awvalid = awvalid;
  assign awready    = m0_awready;
  assign m0_wvalid  = wvalid;
  assign wready     = m0_wready;
  assign m0_bready  = bready;
  assign bvalid     = m0_bvalid;
  assign bid        = m0_bid;
  assign bresp      = m0_bresp;
  assign m1_arvalid = dma_arvalid;
  assign dma_arready= m1_arready;
  assign m1_rready  = dma_rready;
  assign dma_rvalid = m1_rvalid;
  assign dma_rid    = m1_rid;
  assign dma_rdata  = m1_rdata;
  assign dma_rresp  = m1_rresp;
  assign dma_rlast  = m1_rlast;
  assign m1_awvalid = dma_awvalid;
  assign dma_awready= m1_awready;
  assign m1_wvalid  = dma_wvalid;
  assign m1_wready  = dma_wready;
  assign m1_bready  = dma_bready;
  assign dma_bvalid = m1_bvalid;
  assign dma_bid    = m1_bid;
  assign dma_bresp  = m1_bresp;

  // ------------------------------------------------------------------ fault capture
  int unsigned fault_cnt;
  logic [7:0]  last_fault_id;
  logic [63:0] last_fault_tval;
  logic [3:0]  last_fault_cause;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fault_cnt       <= 0;
      last_fault_id   <= '0;
      last_fault_tval <= '0;
      last_fault_cause<= 4'd0;
    end else if (f_valid) begin
      fault_cnt        <= fault_cnt + 1;
      last_fault_id    <= f_id;
      last_fault_tval  <= f_tval;
      last_fault_cause <= f_cause;
    end
  end

  // ------------------------------------------------------------------ overlap monitors
  // The three engines of this bench are the copy engine, the matrix unit and the vector
  // units. The counters say whether they really ran at the same time.
  int unsigned dma_busy_cycles_q, mxu_busy_cycles_q, dma_mxu_overlap_q;
  int unsigned panel_commits_q, panel_aborts_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      dma_busy_cycles_q <= 0;
      mxu_busy_cycles_q <= 0;
      dma_mxu_overlap_q <= 0;
    end else begin
      if (dut.i_backend.gen_reserved[5].gen_dma.dma_busy)
        dma_busy_cycles_q <= dma_busy_cycles_q + 1;
      if (dut.i_backend.mxu_busy_sink)
        mxu_busy_cycles_q <= mxu_busy_cycles_q + 1;
      if (dut.i_backend.gen_reserved[5].gen_dma.dma_busy &&
          dut.i_backend.mxu_busy_sink)
        dma_mxu_overlap_q <= dma_mxu_overlap_q + 1;
    end
  end

  // ------------------------------------------------------------------ four-engine accounting
  // Four engines share the machine in this program: the copy engine (the DMA), the matrix
  // unit, the SFU (the exponentials and the reciprocal) and the vector unit (everything
  // else). The counters answer the question a throughput claim needs: how much of the run
  // each engine was busy, and how often two of them were busy at the same time.
  //
  // A single busy counter per engine would not say much - the vector unit is busy for most
  // of the program, so its number is nearly the cycle count. The pairwise overlaps are the
  // measurement: an engine that is never busy at the same time as another is an engine
  // that is not sharing the machine.
  localparam int unsigned UT_DM = 0;  // copy engine x matrix unit
  localparam int unsigned UT_DS = 1;  // copy engine x SFU
  localparam int unsigned UT_DR = 2;  // copy engine x vector unit
  localparam int unsigned UT_MS = 3;  // matrix unit x SFU
  localparam int unsigned UT_MR = 4;  // matrix unit x vector unit
  localparam int unsigned UT_SR = 5;  // SFU x vector unit

  int unsigned util_dma_q, util_mxu_q, util_sfu_q, util_rvv_q;
  int unsigned util_pair_q [0:5];
  int unsigned util_all_q;

  // The four levels, sampled once so that every counter in this block sees the same
  // cycle's answer.
  logic util_d_busy, util_m_busy, util_s_busy, util_r_busy;
  assign util_d_busy = dut.i_backend.gen_reserved[5].gen_dma.dma_busy;
  assign util_m_busy = dut.i_backend.mxu_busy_sink;
  assign util_s_busy = dut.i_backend.i_sfu.busy_o;
  assign util_r_busy = dut.i_backend.vfu_busy;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      util_dma_q <= 0;
      util_mxu_q <= 0;
      util_sfu_q <= 0;
      util_rvv_q <= 0;
      util_all_q <= 0;
      for (int unsigned u = 0; u < 6; u++) util_pair_q[u] <= 0;
    end else begin
      if (util_d_busy) util_dma_q <= util_dma_q + 1;
      if (util_m_busy) util_mxu_q <= util_mxu_q + 1;
      if (util_s_busy) util_sfu_q <= util_sfu_q + 1;
      if (util_r_busy) util_rvv_q <= util_rvv_q + 1;
      if (util_d_busy && util_m_busy) util_pair_q[UT_DM] <= util_pair_q[UT_DM] + 1;
      if (util_d_busy && util_s_busy) util_pair_q[UT_DS] <= util_pair_q[UT_DS] + 1;
      if (util_d_busy && util_r_busy) util_pair_q[UT_DR] <= util_pair_q[UT_DR] + 1;
      if (util_m_busy && util_s_busy) util_pair_q[UT_MS] <= util_pair_q[UT_MS] + 1;
      if (util_m_busy && util_r_busy) util_pair_q[UT_MR] <= util_pair_q[UT_MR] + 1;
      if (util_s_busy && util_r_busy) util_pair_q[UT_SR] <= util_pair_q[UT_SR] + 1;
      if (util_d_busy && util_m_busy && util_s_busy && util_r_busy)
        util_all_q <= util_all_q + 1;
    end
  end

  // ------------------------------------------------------------------ AXI monitor
  // The probability block must not travel through memory. The evidence is the count of
  // beats that touch the P region or the panel destination window: the copy engine
  // diverts panel-destination writes inside `sxrv_dma_axi`, so the panel window must
  // never appear on AXI either. The counters also prove the monitor is live, because
  // the score tiles and the output are written through the same buses.
  function automatic bit in_watched(input logic [31:0] a);
    return ((a >= P_BASE) && (a < (P_BASE + nch * V_STR))) ||
           ((a >= 32'h4000_0000) && (a < 32'h4000_2000));
  endfunction

  int unsigned axi_rd_all_q, axi_wr_all_q, axi_rd_watch_q, axi_wr_watch_q;
  logic rd0_watch_q, rd1_watch_q, wr0_watch_q, wr1_watch_q;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd0_watch_q  <= 1'b0;
      rd1_watch_q  <= 1'b0;
      wr0_watch_q  <= 1'b0;
      wr1_watch_q  <= 1'b0;
      axi_rd_all_q <= 0;
      axi_wr_all_q <= 0;
      axi_rd_watch_q <= 0;
      axi_wr_watch_q <= 0;
    end else begin
      if (arvalid && arready)              rd0_watch_q <= in_watched(araddr);
      else if (rvalid && rready && rlast)  rd0_watch_q <= 1'b0;
      if (dma_arvalid && dma_arready)              rd1_watch_q <= in_watched(dma_araddr);
      else if (dma_rvalid && dma_rready && dma_rlast) rd1_watch_q <= 1'b0;
      if (awvalid && awready)              wr0_watch_q <= in_watched(awaddr);
      else if (wvalid && wready && wlast)  wr0_watch_q <= 1'b0;
      if (dma_awvalid && dma_awready)              wr1_watch_q <= in_watched(dma_awaddr);
      else if (dma_wvalid && dma_wready && dma_wlast) wr1_watch_q <= 1'b0;

      axi_rd_all_q <= axi_rd_all_q +
                      32'(rvalid && rready) + 32'(dma_rvalid && dma_rready);
      axi_wr_all_q <= axi_wr_all_q +
                      32'(wvalid && wready) + 32'(dma_wvalid && dma_wready);
      axi_rd_watch_q <= axi_rd_watch_q +
                        32'(rvalid && rready && rd0_watch_q) +
                        32'(dma_rvalid && dma_rready && rd1_watch_q);
      axi_wr_watch_q <= axi_wr_watch_q +
                        32'(wvalid && wready && wr0_watch_q) +
                        32'(dma_wvalid && dma_wready && wr1_watch_q);
    end
  end

  // ------------------------------------------------------------------ instruction encoders
  // Every one of these is an encoding the core already decodes; none of them is new.
  //
  // `dma.2d` takes the descriptor address in the issue-port scalar sideband, and
  // `dma.wait` takes its tag in the instruction word.
  function automatic logic [31:0] enc_dma2d(input logic [4:0] rs1);
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'd0, rs1, sxrv_pkg::C1_DMA2D, 5'd0,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_dmawait(input logic [2:0] tag, input logic [4:0] rd);
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'd0, 2'd0, tag, sxrv_pkg::C1_DMA_WAIT, rd,
            sxrv_pkg::OPC_CUSTOM1};
  endfunction

  // `vmmacc`: k in [19:15], the format in [24:22], the panel in bit 20, the residency mode
  // {acc, store, load} in [11:7], and vm in bit 25. TF32 is format 0.
  function automatic logic [31:0] enc_mmacc(input logic [4:0] k, input logic [4:0] acc,
                                             input logic store, input logic load,
                                             input logic panel);
    return {sxrv_pkg::F6_CUSTOM[5:2], acc[4:3], 1'b1, 3'(sxrv_mx_pkg::MXF_TF32), 1'b0, panel, k,
            sxrv_pkg::C1_VMMACC, {acc[2:0], store, load}, sxrv_pkg::OPC_CUSTOM1};
  endfunction

  // The same pass in a named format.  The format field is bits [24:22] and it is
  // the format of *both* operands: a pass has one format for its A and its B.
  function automatic logic [31:0] enc_mmacc_fmt(input logic [4:0] k, input logic [4:0] acc,
                                                 input logic store, input logic load,
                                                 input logic panel, input logic [2:0] fmt);
    return {sxrv_pkg::F6_CUSTOM[5:2], acc[4:3], 1'b1, fmt, 1'b0, panel, k,
            sxrv_pkg::C1_VMMACC, {acc[2:0], store, load}, sxrv_pkg::OPC_CUSTOM1};
  endfunction

  function automatic logic [31:0] enc_fence();
    return {sxrv_pkg::F6_CUSTOM, 1'b0, 5'd0, 5'd0, sxrv_pkg::C0_FENCE_V, 5'd0,
            sxrv_pkg::OPC_CUSTOM0};
  endfunction

  // The VMRB bridge: funct3 in [14:12], the accumulator id in [17:15], the half-tile in
  // bit 20, the fixed layout mode in [22:21] (0 native, 1 8x8 block transpose, 2
  // query-major pack) and the vector register in [11:7].
  function automatic logic [31:0] enc_bridge_l(input logic [2:0] f3, input logic [4:0] vreg,
                                               input logic [4:0] acc, input logic half,
                                               input logic [1:0] layout);
    // acc[4:3] in [19:18], acc[2:0] in [17:15]; zero for legacy 3-bit ids.
    return {6'd0, 1'b0, 2'd0, layout, half, acc[4:3], acc[2:0], f3, vreg, 7'h2B};
  endfunction

  function automatic logic [31:0] enc_bridge(input logic [2:0] f3, input logic [4:0] vreg,
                                             input logic [4:0] acc, input logic half);
    return enc_bridge_l(f3, vreg, acc, half, 2'd0);
  endfunction

  function automatic logic [31:0] enc_vld32(input logic [4:0] vd, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_32, vd, sxrv_pkg::OPC_LOAD_FP};
  endfunction

  function automatic logic [31:0] enc_vst32(input logic [4:0] vs3, input logic [4:0] rs1);
    return {3'b000, 1'b0, sxrv_pkg::MOP_UNIT, 1'b1, sxrv_pkg::LUMOP_NORMAL, rs1,
            sxrv_pkg::WIDTH_32, vs3, sxrv_pkg::OPC_STORE_FP};
  endfunction

  // The VRF -> matrix operand panel transfer (custom-2): the source vector register is in
  // the vd field, the operand select is bit 21 and the panel select is bit 20.
  function automatic logic [31:0] enc_vmpanel(input logic [4:0] vreg, input logic operand,
                                              input logic panel);
    return {10'd0, operand, panel, 5'd0, sxrv_pkg::C2_VMPANEL, vreg, sxrv_pkg::OPC_CUSTOM2};
  endfunction

  // Segmented reduce + broadcast (custom-2, funct3 = C2_SEGRED): sub-op in [31:26],
  // vm = 1, source vs2, reserved-zero vs1, destination vd.
  function automatic logic [31:0] enc_seg(input logic [5:0] subop, input logic [4:0] vd,
                                          input logic [4:0] vs2);
    return {subop, 1'b1, vs2, 5'd0, sxrv_pkg::C2_SEGRED, vd, sxrv_pkg::OPC_CUSTOM2};
  endfunction

  // RVV elementwise: the result is `vs2 op vs1`, which is RVV's own operand order.
  function automatic logic [31:0] enc_vop(input logic [5:0] f6, input logic [2:0] f3,
                                           input logic [4:0] vd, input logic [4:0] vs2,
                                           input logic [4:0] vs1);
    return {f6, 1'b1, vs2, vs1, f3, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  // The same, with the mask bit cleared: the operation is predicated by v0. A masked
  // elementwise operation leaves the destination's masked-off elements alone (vma = 0),
  // which is what makes it a select: the destination keeps the old value where the
  // predicate is clear and takes the source where it is set.
  //
  // The source is in the vs1 field, which is where the toolchain puts it: `vmv.v.v vd, vsN`
  // assembles to funct6 0x17 with vs1 = vsN and vs2 = 0 (the assembler-verified encoding is
  // in verif/toolchain/rvv_encodings.S and is checked by `make tc-encodings`). The lane
  // reads vs1 for the move and does not read vs2 at all.
  function automatic logic [31:0] enc_vop_masked(input logic [5:0] f6, input logic [2:0] f3,
                                                  input logic [4:0] vd, input logic [4:0] vs1);
    return {f6, 1'b0, 5'd0, vs1, f3, vd, sxrv_pkg::OPC_OP_V};
  endfunction

  // The SFU's custom-0 form: funct6 is the sub-operation (0 = exp, 3 = rcp).
  function automatic logic [31:0] enc_vsfu(input logic [5:0] subop, input logic [4:0] vd,
                                            input logic [4:0] vs2);
    return {subop, 1'b1, vs2, 5'd0, sxrv_pkg::C0_VSFU, vd, sxrv_pkg::OPC_CUSTOM0};
  endfunction

  // ------------------------------------------------------------------ memory back door
  task automatic poke64(input int unsigned addr, input logic [63:0] data);
    begin
      @(negedge clk);
      ram_we    = 1'b1;
      ram_addr  = addr & 32'hFFFF_FFF8;
      ram_wdata = data;
      @(negedge clk);
      ram_we = 1'b0;
    end
  endtask

  task automatic pk32(input int unsigned addr, output logic [63:0] data);
    begin
      @(negedge clk);
      ram_addr = addr & 32'hFFFF_FFF8;
      @(negedge clk);
      data = {32'd0, ((addr & 32'h4) != 0) ? ram_rdata[63:32] : ram_rdata[31:0]};
    end
  endtask

  // The memory is 64 bits wide, so a 32-bit element at an arbitrary byte offset needs a
  // read-modify-write. The panel sources are exactly that case: their elements sit at four
  // bytes apart inside a 64-byte row, and a plain 64-bit write would put two of them in the
  // same word and lose one.
  task automatic pk64(input int unsigned addr, output logic [63:0] data);
    begin
      @(negedge clk);
      ram_addr = addr & 32'hFFFF_FFF8;
      @(negedge clk);
      data = ram_rdata;
    end
  endtask

  task automatic poke32(input int unsigned addr, input logic [31:0] val);
    logic [63:0] w;
    begin
      pk64(addr, w);
      if ((addr & 32'h4) != 0) w[63:32] = val; else w[31:0] = val;
      poke64(addr, w);
    end
  endtask

  // A panel element: the matrix unit reads the panel as binary32, so the value that goes
  // into memory is the *bit pattern* of the real, not an integer that happens to have the
  // same magnitude. The test data are small integers, and binary32 holds them exactly.
  function automatic logic [31:0] f32_of(input int signed v);
    return sxrv_pkg::sxrv_real_to_f32(real'(v));
  endfunction

  // A panel descriptor: eight rows of 32 bytes (eight TF32 words), a 64-byte source
  // stride, a 32-byte destination stride and one 4-byte element per word.
  task automatic make_desc(input int unsigned a, input logic [63:0] src,
                            input logic [31:0] dst, input logic [2:0] tag);
    poke64(a,      src);
    poke64(a + 8,  dst);
    poke64(a + 16, {32'd32, 32'd64});   // dstr = 32 B, sstr = 64 B
    poke64(a + 24, {8'd0, {5'd0, tag}, 8'd0, {5'd0, 3'd2}, 16'd8, 16'd8});
  endtask

  // The same descriptor with the element width and the column count of a format.
  // The row is still 32 bytes - eight words of the panel - so the panel's geometry
  // is the same in every format; only the way the bytes are read changes.
  task automatic make_desc_fmt(input int unsigned a, input logic [63:0] src,
                               input logic [31:0] dst, input logic [2:0] tag,
                               input logic [15:0] cols, input logic [2:0] elem);
    poke64(a,      src);
    poke64(a + 8,  dst);
    poke64(a + 16, {32'd32, 32'd64});   // dstr = 32 B, sstr = 64 B
    poke64(a + 24, {8'd0, {5'd0, tag}, 8'd0, {5'd0, elem}, cols, 16'd8});
  endtask

  // ------------------------------------------------------------------ issue and drain
  int unsigned id_ctr;
  int unsigned timeouts;
  int unsigned issue_timeouts;

  task automatic issue(input logic [31:0] instr, input logic [63:0] rs1,
                       input logic [63:0] vl = 64'd0, input logic [63:0] vtype = 64'h0);
    begin
      @(negedge clk);
      id_ctr = id_ctr + 1;
      i_valid = 1'b1;
      i_instr = instr;
      i_id    = id_ctr[7:0];
      i_rs1   = rs1;
      i_vl    = vl;
      i_vtype = vtype;
      timeouts = 0;
      do begin
        @(negedge clk);
        timeouts++;
      end while (!(i_accept && i_ready) && timeouts < 20000);
      if (timeouts >= 20000) begin
        issue_timeouts++;
        $display("  issue %h: not accepted in 20000 cycles", instr);
      end
      i_valid = 1'b0;
      i_vtype = 64'h0;
      @(negedge clk);
    end
  endtask

  task automatic wait_idle(input int unsigned limit);
    int unsigned n = 0;
    while ((!empty || busy) && n < limit) begin
      @(negedge clk);
      n++;
    end
    if (n >= limit)
      $display("  wait_idle: timed out after %0d cycles (busy=%b empty=%b)",
               limit, busy, empty);
  endtask

  // A fence retires only after every older instruction has retired, which is what makes
  // "the accumulator version is published" and "the store has reached memory" true.
  task automatic do_fence();
    issue(enc_fence(), 64'd0, 64'd0, 64'h0);
  endtask

  // The panel frontend publishes a panel a few cycles after the copy engine says the
  // transfer is done, and the matrix unit refuses to dispatch against a panel that is not
  // READY. So the program waits for the panel, not for the descriptor.
  task automatic wait_panel(input int unsigned idx, input logic [2:0] want);
    int unsigned n = 0;
    while ((dut.i_backend.mx_feed_panel_state[idx] != want) && n < 20000) begin
      @(negedge clk);
      n++;
    end
    if (n >= 20000)
      $display("  panel %0d never reached state %0d (it is %0d)", idx, want,
               dut.i_backend.mx_feed_panel_state[idx]);
  endtask

  // ------------------------------------------------------------------ test data
  // Q, K and V are small integers: exactly representable in TF32, so the score tile is an
  // exact integer dot product and the reference needs no tolerance at all.
  //
  // The last head dimension carries the chunk level, and the level rises by one per chunk.
  // That is what makes the running maximum really move: the chunk maximum rises with it,
  // so every chunk after the first rescales the accumulator by exp(-1).
  //
  // The last dimension of Q is a per-query offset instead of 1, so the score is
  //   base(q, g) + offset(q) * p
  // with p the chunk index: an exact integer whose per-query maxima span ~160 at chunk 1
  // and ~320 at chunk 2, far wider than the SFU's exp flush at -87.3. Chunk 0 has offset 0,
  // so the baseline path (all queries comparable) still runs unchanged.
  function automatic int signed q_offset(input int unsigned q);
    case (q)
      0: return  80;
      1: return  40;
      2: return  20;
      3: return   0;
      4: return -20;
      5: return -40;
      6: return -60;
      default: return -80;
    endcase
  endfunction

  function automatic int signed q_val(input int unsigned q, input int unsigned d);
    int unsigned t;
    // The per-query offset rides on the last head dimension, and it is scaled with the
    // head dimension: a longer head dimension sums more terms, so the offset has to grow
    // with them or the per-query spread the test is about would drown in the noise.
    if (d == hd - 1) return q_offset(q) * int'(hd / KMAX);
    t = ((q * 3 + d * 5) % 8) % 5;
    return int'(t) - 2;
  endfunction

  function automatic int signed k_val(input int unsigned g, input int unsigned d);
    int unsigned t;
    if (d == hd - 1) return int'(g / NCHUNK);
    t = ((g * 3 + d * 5 + (g / NCHUNK) * 3) % 8) % 5;
    return int'(t) - 2;
  endfunction

  // The format phase's operands.  They are deliberately *not* exactly representable
  // in the narrow formats: a value like k/97 has no finite binary expansion, so
  // every format has to round it and the error statistics measure that rounding.
  // The magnitudes stay above 2^-6 so that the eight-bit format's exponent is never
  // zero, because the matrix unit flushes a zero exponent to zero on the input and
  // that would measure the flush rather than the rounding.
  function automatic real qf_val(input int unsigned q, input int unsigned d);
    real m;
    begin
      m = 0.25 + 2.0 * (real'((q * 7 + d * 13) % 97) / 97.0);
      if (((q + d) % 2) == 0) m = -m;
      qf_val = m;
    end
  endfunction

  function automatic real kf_val(input int unsigned g, input int unsigned d);
    real m;
    begin
      m = 0.25 + 2.0 * (real'((g * 11 + d * 5 + 3) % 89) / 89.0);
      if (((g + d) % 2) == 0) m = -m;
      kf_val = m;
    end
  endfunction

  // One word of a packed panel row: the elements of one key (the A operand) or of
  // one query (the B operand).  The element order inside the word is the matrix
  // unit's own (rtl/sxrv/sxrv_mx_pkg.sv:157-199): element 0 is the low half of the
  // word for the sixteen-bit formats and its low byte for the eight-bit one, and
  // the TF32 element is the whole word with its low thirteen mantissa bits dropped.
  function automatic logic [31:0] fmt_word(input int unsigned f,
                                           input real e0, input real e1,
                                           input real e2, input real e3);
    logic [31:0] f32b;
    logic [9:0]  p8;
    logic [7:0]  b0, b1, b2, b3;
    begin
      case (f)
        FMT_TF32: begin
          f32b    = sxrv_pkg::sxrv_real_to_f32(e0);
          f32b[12:0] = 13'd0;
          fmt_word = f32b;
        end
        FMT_BF16: begin
          fmt_word = {sxrv_pkg::sxrv_real_to_bf16(e1), sxrv_pkg::sxrv_real_to_bf16(e0)};
        end
        FMT_FP16: begin
          fmt_word = {sxrv_pkg::sxrv_real_to_f16(e1), sxrv_pkg::sxrv_real_to_f16(e0)};
        end
        default: begin
          p8 = sxrv_pkg::sxrv_f32_to_fp8(sxrv_pkg::sxrv_real_to_f32(e0), 1'b0);
          b0 = p8[7:0];
          p8 = sxrv_pkg::sxrv_f32_to_fp8(sxrv_pkg::sxrv_real_to_f32(e1), 1'b0);
          b1 = p8[7:0];
          p8 = sxrv_pkg::sxrv_f32_to_fp8(sxrv_pkg::sxrv_real_to_f32(e2), 1'b0);
          b2 = p8[7:0];
          p8 = sxrv_pkg::sxrv_f32_to_fp8(sxrv_pkg::sxrv_real_to_f32(e3), 1'b0);
          b3 = p8[7:0];
          fmt_word = {b3, b2, b1, b0};
        end
      endcase
    end
  endfunction

  function automatic int signed v_val(input int unsigned g, input int unsigned dv);
    int unsigned t;
    t = (g * 3 + dv * 5) % 7;
    return int'(t) - 3;
  endfunction

  // The TF32 view of a real: the top ten mantissa bits, the low thirteen dropped.
  function automatic real tf32_trunc(input real r);
    logic [31:0] f;
    f = sxrv_pkg::sxrv_real_to_f32(r);
    f[12:0] = 13'd0;
    return sxrv_pkg::sxrv_f32_to_real(f);
  endfunction

  // ------------------------------------------------------------------ references
  real ref_score [0:NQ-1][0:NKEY_MAX-1];          // [query][key]
  bit  ref_masked [0:NQ-1][0:NKEY_MAX-1];         // the key is beyond the query's position
  real ref_p     [0:NCH_MAX-1][0:NCHUNK-1][0:NQ-1]; // [chunk][key][query]
  real ref_out   [0:NQ-1][0:NDV_MAX-1];
  real ref_l     [0:NQ-1];
  real ref_spread [0:NCH_MAX-1];                   // spread of per-query chunk maxima
  int unsigned ref_rescales;

  // The binary64 online-Softmax reference: the same algorithm the hardware runs, now with
  // one running maximum per query, one rescaling factor per query, and the same TF32
  // truncation of the probabilities in the matrix unit's product (the unit drops the low
  // thirteen mantissa bits when it unpacks a TF32 panel). The running sum is *not*
  // truncated: the Softmax accumulated the exponentials in the vector register, before the
  // matrix unit ever saw them.
  //
  // `causal` masks the scores whose key is beyond the query's own position, which is what
  // the hardware does with the -inf the mask writes: a masked score contributes nothing
  // to the maximum (its key is the smallest of all) and nothing to the sum (its
  // exponential is the SFU's flushed zero).
  task automatic build_reference(input bit causal);
    real sc, alpha, pm, nm, pv, e;
    real lo, hi;
    real m_q [0:NQ-1];
    real pm_q [0:NQ-1];
    real ov [0:NQ-1][0:NDV_MAX-1];
    begin
      ref_rescales = 0;
      for (int unsigned q = 0; q < NQ; q++) begin
        for (int unsigned g = 0; g < nkey; g++) begin
          sc = 0.0;
          for (int unsigned d = 0; d < hd; d++)
            sc = sc + real'(q_val(q, d)) * real'(k_val(g, d));
          ref_score[q][g] = sc;
          ref_masked[q][g] = 1'b0;
          // The causal mask: the queries are the last NQ positions of an nkey-long
          // sequence, so query q sits at position (nkey - NQ) + q and every key beyond
          // that position is not part of its attention.
          if (causal && (g > ((nkey - NQ) + q))) begin
            ref_score[q][g] = -1.0e30;
            ref_masked[q][g] = 1'b1;
          end
        end
        ref_l[q] = 0.0;
        m_q[q] = -1.0e30;
        for (int unsigned dv = 0; dv < ndv; dv++) ov[q][dv] = 0.0;
      end
      // One running maximum per query: the query's own maximum stays in its own lane.
      for (int unsigned p = 0; p < nch; p++) begin
        for (int unsigned q = 0; q < NQ; q++) begin
          pm_q[q] = -1.0e30;
          for (int unsigned kk = 0; kk < NCHUNK; kk++)
            if (!ref_masked[q][p * NCHUNK + kk])
              if (ref_score[q][p * NCHUNK + kk] > pm_q[q])
                pm_q[q] = ref_score[q][p * NCHUNK + kk];
        end
        lo = pm_q[0];
        hi = pm_q[0];
        for (int unsigned q = 1; q < NQ; q++) begin
          if (pm_q[q] < lo) lo = pm_q[q];
          if (pm_q[q] > hi) hi = pm_q[q];
        end
        ref_spread[p] = hi - lo;
        for (int unsigned q = 0; q < NQ; q++) begin
          nm = (m_q[q] > pm_q[q]) ? m_q[q] : pm_q[q];
          if (p != 0) begin
            alpha = $exp(m_q[q] - nm);
            if ((alpha < 0.999) || (alpha > 1.001)) ref_rescales++;
            for (int unsigned dv = 0; dv < ndv; dv++) ov[q][dv] = ov[q][dv] * alpha;
            ref_l[q] = ref_l[q] * alpha;
          end
          m_q[q] = nm;
          for (int unsigned kk = 0; kk < NCHUNK; kk++) begin
            e = $exp(ref_score[q][p * NCHUNK + kk] - m_q[q]);
            pv = tf32_trunc(e);
            ref_p[p][kk][q] = e;
            for (int unsigned dv = 0; dv < ndv; dv++)
              ov[q][dv] = ov[q][dv] + pv * real'(v_val(p * NCHUNK + kk, dv));
            ref_l[q] = ref_l[q] + e;
          end
        end
      end
      for (int unsigned q = 0; q < NQ; q++)
        for (int unsigned dv = 0; dv < ndv; dv++)
          ref_out[q][dv] = ov[q][dv] / ref_l[q];
    end
  endtask

  // ------------------------------------------------------------------ negative control
  // The old algorithm, recomputed on the same injected data with the hardware's own
  // arithmetic: one shared maximum for the whole tile, the SFU exp flush below -87.3365
  // (nval < -126 in sfu_range.sv), and binary32 rounding of the running sum and the
  // accumulator, because the vector register holds binary32. The negative control asserts
  // the shape that makes the new test meaningful: the low query's probabilities in the
  // injected chunks are all exactly zero, its denominator underflows to exactly zero, and
  // its output numerator is zero, so the old kernel would end at 0/0.
  function automatic real f32_round(input real r);
    return sxrv_pkg::sxrv_f32_to_real(sxrv_pkg::sxrv_real_to_f32(r));
  endfunction

  function automatic real hw_exp(input real x);
    if (x < -87.3365) return 0.0;
    return f32_round($exp(x));
  endfunction

  int unsigned nc_zero_denom;
  int unsigned nc_low_nonzero_p;
  int unsigned nc_low_chunk0_p;
  real nc_m [0:NCH_MAX-1];
  real nc_alpha [0:NCH_MAX-1];
  real nc_l_low;

  task automatic negative_control(output bit degenerate);
    real pm, nm, alpha, m, e, pv;
    real l_sh [0:NQ-1];
    real ov_sh [0:NQ-1][0:NDV_MAX-1];
    int unsigned low;
    begin
      low = NQ - 1;
      nc_zero_denom = 0;
      nc_low_nonzero_p = 0;
      nc_low_chunk0_p = 0;
      for (int unsigned q = 0; q < NQ; q++) begin
        l_sh[q] = 0.0;
        for (int unsigned dv = 0; dv < ndv; dv++) ov_sh[q][dv] = 0.0;
      end
      m = -1.0e30;
      for (int unsigned p = 0; p < nch; p++) begin
        pm = -1.0e30;
        for (int unsigned q = 0; q < NQ; q++)
          for (int unsigned kk = 0; kk < NCHUNK; kk++)
            if (ref_score[q][p * NCHUNK + kk] > pm)
              pm = ref_score[q][p * NCHUNK + kk];
        nm = (m > pm) ? m : pm;
        alpha = 1.0;
        if (p != 0) begin
          alpha = hw_exp(m - nm);
          for (int unsigned q = 0; q < NQ; q++) begin
            for (int unsigned dv = 0; dv < ndv; dv++)
              ov_sh[q][dv] = f32_round(ov_sh[q][dv] * alpha);
            l_sh[q] = f32_round(l_sh[q] * alpha);
          end
        end
        m = nm;
        nc_m[p] = m;
        nc_alpha[p] = alpha;
        for (int unsigned q = 0; q < NQ; q++) begin
          for (int unsigned kk = 0; kk < NCHUNK; kk++) begin
            e = hw_exp(ref_score[q][p * NCHUNK + kk] - m);
            if ((q == low) && (e != 0.0)) begin
              if (p == 0) nc_low_chunk0_p++;
              else nc_low_nonzero_p++;
            end
            pv = tf32_trunc(e);
            for (int unsigned dv = 0; dv < ndv; dv++)
              ov_sh[q][dv] = f32_round(ov_sh[q][dv] +
                                       f32_round(pv * real'(v_val(p * NCHUNK + kk, dv))));
            l_sh[q] = f32_round(l_sh[q] + e);
          end
        end
      end
      for (int unsigned q = 0; q < NQ; q++)
        if (l_sh[q] == 0.0) nc_zero_denom++;
      nc_l_low = l_sh[low];
      degenerate = (nc_low_nonzero_p == 0) && (nc_l_low == 0.0) &&
                   (nc_low_chunk0_p > 0) && (nc_zero_denom > 0);
      for (int unsigned dv = 0; dv < ndv; dv++)
        if (ov_sh[low][dv] != 0.0) degenerate = 1'b0;
      $display("  negative control: shared m = %0.1f, %0.1f, %0.1f; shared alpha = 1, %0.3e, %0.3e",
               nc_m[0], nc_m[1], nc_m[2], nc_alpha[1], nc_alpha[2]);
      $display("  negative control: low query l = %0.3e, zero denominators = %0d, nonzero low-query P in chunks 1..2 = %0d, in chunk 0 = %0d",
               nc_l_low, nc_zero_denom, nc_low_nonzero_p, nc_low_chunk0_p);
    end
  endtask

  // ------------------------------------------------------------------ the program
  // One key chunk: the score tile, the online Softmax, the P block, the value product.
  //
  // The slot discipline is the reason the sequence looks the way it does. There are two
  // shadow slots and eight accumulators, and a pass needs a free slot of its own:
  //   * the score accumulator is zeroed at the top of the chunk, so it is a *resident* id
  //     whose base is a zeroed working version, and the pass needs one free slot for its
  //     own version;
  //   * the output accumulator is resident, so it holds the other slot, and the score
  //     pass's start evicts it - the eviction writes the committed version home and the
  //     pass retries - so the output comes back from SRAM on the value pass;
  //   * after the score tile has been read back, the score accumulator is flushed back
  //     to SRAM, which frees its slot and leaves the output accumulator resident;
  //   * the two vmwrites of the rescaled accumulator need a free slot each, and the
  //     fence between them is what lets the first one publish its version;
  //   * the value pass then takes the slot the first vmwrite released.
  task automatic run_chunk(input int unsigned p, input int unsigned ph);
    logic [4:0] acc_sc;
    begin
      // One score accumulator per phase, reused by every chunk.  The accumulator's home
      // holds the previous chunk's tile, so a fresh chunk needs a zeroed base, and the
      // zeroed acquire is what provides it: `vmzero.m` publishes a zeroed working version
      // of the accumulator, and the pass that follows acquires that version instead of the
      // stale home.  Without it an accumulator id could be used once and never again -
      // eight ids would have capped the sequence at eight chunks - so the reuse is what
      // makes the sequence length a run-time argument rather than a local parameter.
      acc_sc = acc_score_id();

      // ---- 0. the zeroed base of this chunk's score tile.
      issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, acc_sc, 1'b0),
            64'd0, 64'(VL32), VTYPE32);
      do_fence();
      wait_idle(200000);

      // ---- 1. the score pass: C[key][query] = K . Q^T, in TF32, into a cold accumulator.
      //
      //          A matrix pass consumes eight words of the contraction dimension, so a
      //          head dimension longer than that is split into several K blocks, and the
      //          blocks accumulate into one accumulator: the first block acquires it
      //          (load = 1), the middle blocks continue in its shadow (load = 0, store = 0)
      //          and the last one drains it (load = 0, store = 1). Each block is a
      //          separate pair of panel fetches, because the operand store holds two
      //          panels per operand and a panel is released when the pass that claimed it
      //          retires.
      for (int unsigned b = 0; b < nkb; b++) begin
        issue(enc_dma2d(5'd0), 64'(DESC_A0 + (p * nkb + b) * 64), 64'd0, 64'h0);
        issue(enc_dmawait(3'd0, 5'd0), 64'd0, 64'd0, 64'h0);
        issue(enc_dma2d(5'd0), 64'(DESC_B0 + b * 64), 64'd0, 64'h0);
        issue(enc_dmawait(3'd1, 5'd0), 64'd0, 64'd0, 64'h0);
        wait_panel(PS_A0, 3'd2);
        wait_panel(PS_B0, 3'd2);
        issue(enc_mmacc(5'd8, acc_sc,
                        (nkb > 1) && (b == nkb - 1), (b == 0), 1'b0),
              64'd0, 64'(MX), VTYPE32);
        do_fence();
        wait_idle(200000);
      end

      // ---- 3. read the score tile back. In the layout path a single query-major pack
      //          read replaces the two key-major half reads, the slide that joined them
      //          and the gather that transposed them. The ordinary key-major path is the
      //          encoding-compatible native mode and stays unchanged.
      if ((seg_mode != 0) && (lay_mode != 0)) begin
        issue(enc_bridge_l(sxrv_pkg::C1_VMREAD, R_T0, acc_sc, 1'b0, 2'd2),
              64'd0, 64'(VL32), VTYPE32);
      end else begin
        issue(enc_bridge(sxrv_pkg::C1_VMREAD, R_SC0, acc_sc, 1'b0),
              64'd0, 64'(VL32), VTYPE32);
        issue(enc_bridge(sxrv_pkg::C1_VMREAD, R_SC1, acc_sc, 1'b1),
              64'd0, 64'(VL32), VTYPE32);
      end
      do_fence();
      wait_idle(200000);

      // ---- 3b. the causal mask. A score whose key is beyond the query's own position is
      //           not part of the attention, and the mask is built in hardware rather than
      //           in the data: the comparison writes the packed predicate into v0, and a
      //           masked move replaces the score with -inf where the predicate is set.
      //           -inf is the right sentinel for two reasons that the rest of the kernel
      //           depends on: the order-preserving key transform maps it to the smallest
      //           key of all, so the per-query maximum ignores it, and exp(-inf - m) is the
      //           SFU's flushed zero, so it contributes nothing to the denominator.
      //           The tile is key major, so the key of element i is p*NCHUNK + i/8 and the
      //           query is i % 8; the two index vectors are already in the register file.
      if ((ph != 0) && (seg_mode != 0) && (lay_mode != 0)) begin
        // Query-major mask: element 8q+k holds score[k][q], so key position is
        // p*NCHUNK + (i % 8) and query position is (nkey - NQ) + (i / 8).
        issue(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVX, R_T1, R_IDX_PROB, 5'd10),
              64'(p * NCHUNK), 64'd64, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVX, R_T2, R_IDX_O0, 5'd10),
              64'(nkey - NQ), 64'd64, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VMSLTU, sxrv_pkg::F3_OPIVV, 5'd0, R_T2, R_T1),
              64'd0, 64'd64, VTYPE32);
        if (pipe_mode == 0) begin
          do_fence();
          wait_idle(200000);
        end
        issue(enc_vop_masked(F6_VMV, sxrv_pkg::F3_OPIVV, R_T0, R_NINF),
              64'd0, 64'd64, VTYPE32);
        if (pipe_mode == 0) begin
          do_fence();
          wait_idle(200000);
        end
      end else if (ph != 0) begin
        // The key index of every element of the first half tile.
        issue(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVX, R_T0, R_IDX_O0, 5'd10),
              64'(p * NCHUNK), 64'd32, VTYPE32);
        // The position of every element's query in the sequence: the queries are the last
        // NQ positions of an nkey-long sequence.
        issue(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVX, R_T2, R_IDX_PROB, 5'd10),
              64'(nkey - NQ), 64'd32, VTYPE32);
        // v0 = (position < key): the elements the mask discards.
        issue(enc_vop(sxrv_pkg::F6_VMSLTU, sxrv_pkg::F3_OPIVV, 5'd0, R_T2, R_T0),
              64'd0, 64'd32, VTYPE32);
        if (pipe_mode == 0) begin
          do_fence();
          wait_idle(200000);
        end
        // The masked move: -inf where the predicate is set, the score everywhere else.
        issue(enc_vop_masked(F6_VMV, sxrv_pkg::F3_OPIVV, R_SC0, R_NINF),
              64'd0, 64'd32, VTYPE32);
        if (pipe_mode == 0) begin
          do_fence();
          wait_idle(200000);
        end
        // The second half tile holds the keys four to seven, so its key index is four
        // higher and the predicate has to be rebuilt. Under PIPE the VIQ's RAW and
        // renaming tracking replace the explicit barrier: the first move reads the old v0
        // physical register and the second compare writes a newly renamed one, so the two
        // halves can be issued back to back and overlap in the queue.
        issue(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVX, R_T0, R_IDX_O0, 5'd10),
              64'(p * NCHUNK + 4), 64'd32, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VMSLTU, sxrv_pkg::F3_OPIVV, 5'd0, R_T2, R_T0),
              64'd0, 64'd32, VTYPE32);
        if (pipe_mode == 0) begin
          do_fence();
          wait_idle(200000);
        end
        issue(enc_vop_masked(F6_VMV, sxrv_pkg::F3_OPIVV, R_SC1, R_NINF),
              64'd0, 64'd32, VTYPE32);
        if (pipe_mode == 0) begin
          do_fence();
          wait_idle(200000);
        end
      end

      // ---- 4. copy the score tile out, for the exactness check. The layout path stores
      //          the one query-major 64-element register; the native path stores the two
      //          key-major half registers at the same 256-byte chunk slot.
      if ((seg_mode != 0) && (lay_mode != 0)) begin
        issue(enc_vst32(R_T0, 5'd0), 64'(ph_dbg(ph) + p * 32'h100), 64'd64, VTYPE32);
      end else begin
        issue(enc_vst32(R_SC0, 5'd0), 64'(ph_dbg(ph) + p * 32'h100), 64'd32, VTYPE32);
        issue(enc_vst32(R_SC1, 5'd0), 64'(ph_dbg(ph) + p * 32'h100 + 32'h80),
              64'd32, VTYPE32);
      end
      do_fence();
      wait_idle(200000);

      // ---- 5. the score accumulator goes back to SRAM, so that the output accumulator
      //          keeps the shadow slot and the next chunk starts from a free one
      issue(enc_bridge(sxrv_pkg::C1_VMFLUSH, 5'd0, acc_sc, 1'b0),
            64'd0, 64'(VL32), VTYPE32);
      do_fence();
      wait_idle(200000);

      if (seg_mode) begin
        // ---- 6s. Query-major segmented Softmax. The two key-major score halves are
        //          joined into one 64-element tile (key k, query q at element 8k+q), then
        //          transposed by one vrgather so element 8q+k holds score[k][q]. Now a
        //          segment of eight contiguous elements is exactly one query's eight keys:
        //          vsegmaxu and vsegsumf reduce each segment and broadcast its result over
        //          the whole segment in one instruction each. The running maximum m and
        //          running sum l keep that broadcast layout, so exp(score - m) needs no
        //          gather, and the broadcast alpha is already in the output accumulator's
        //          query-major row layout. P is transposed back to key-major for the A1 panel.
        if ((seg_mode == 0) || (lay_mode == 0)) begin
          issue(enc_vop(F6_VSLIDEUP, sxrv_pkg::F3_OPIVX, R_SC0, R_SC1, 5'd10),
                64'd32, 64'd64, VTYPE32);
          issue(enc_vop(F6_VRGATHER_VV, sxrv_pkg::F3_OPIVV, R_T0, R_SC0, R_P),
                64'd0, 64'd64, VTYPE32);
        end
        // Order-preserving key transform of the query-major score tile (R_T1).
        issue(enc_vop(sxrv_pkg::F6_VSRA, sxrv_pkg::F3_OPIVX, R_T1, R_T0, 5'd10),
              64'd31, 64'd64, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VOR, sxrv_pkg::F3_OPIVX, R_T1, R_T1, 5'd10),
              64'h0000_0000_8000_0000, 64'd64, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VXOR, sxrv_pkg::F3_OPIVV, R_T1, R_T0, R_T1),
              64'd0, 64'd64, VTYPE32);
        // Per-query chunk maximum, broadcast over its eight key elements (R_T2).
        issue(enc_seg(sxrv_pkg::F6_SEGMAXU, R_T2, R_T1),
              64'd0, 64'd64, VTYPE32_TA);
        // Running maximum stays in the broadcast key domain.
        issue(enc_vop(sxrv_pkg::F6_VMAXU, sxrv_pkg::F3_OPIVV, R_KM, R_KM, R_T2),
              64'd0, 64'd64, VTYPE32);
        // Map the running maximum back to binary32 into R_MNEW (broadcast per query).
        issue(enc_vop(sxrv_pkg::F6_VSRA, sxrv_pkg::F3_OPIVX, R_MAX0, R_KM, 5'd10),
              64'd31, 64'd64, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VRSUB, sxrv_pkg::F3_OPIVX, R_MAX0, R_MAX0, 5'd10),
              64'h0000_0000_FFFF_FFFF, 64'd64, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VOR, sxrv_pkg::F3_OPIVX, R_MAX0, R_MAX0, 5'd10),
              64'h0000_0000_8000_0000, 64'd64, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VXOR, sxrv_pkg::F3_OPIVV, R_MNEW, R_KM, R_MAX0),
              64'd0, 64'd64, VTYPE32);
        // Rescale factor exp(old maximum - new maximum), broadcast per query. The second
        // half of alpha (queries 4..7) is shifted down once for rescaling O1.
        if (p != 0) begin
          issue(enc_vop(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV, R_ALPHA, R_M, R_MNEW),
                64'd0, 64'd64, VTYPE32);
          issue(enc_vsfu(6'd0, R_ALPHA, R_ALPHA), 64'd0, 64'd64, VTYPE32);
          issue(enc_vop(6'h0F, sxrv_pkg::F3_OPIVX, R_MAX1, R_ALPHA, 5'd10),
                64'd32, 64'd32, VTYPE32);
        end
        // Running maximum becomes the new one.
        issue(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_M, R_MNEW, R_ZERO),
              64'd0, 64'd64, VTYPE32);
        // Probabilities exp(score - maximum), query-major, over 64 elements.
        issue(enc_vop(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV, R_P0, R_T0, R_MNEW),
              64'd0, 64'd64, VTYPE32);
        issue(enc_vsfu(6'd0, R_P0, R_P0), 64'd0, 64'd64, VTYPE32);
        // Per-query chunk sum, broadcast over its eight key elements (R_SUM).
        issue(enc_seg(sxrv_pkg::F6_SEGSUMF, R_SUM, R_P0),
              64'd0, 64'd64, VTYPE32_TA);
        // Running sum in the broadcast layout.
        if (p != 0)
          issue(enc_vop(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV, R_L, R_L, R_ALPHA),
                64'd0, 64'd64, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_L, R_L, R_SUM),
              64'd0, 64'd64, VTYPE32);
        // Transpose P back to key-major (row key k = P[k][all queries]) into R_P1, the
        // layout the A1 panel consumes.
        issue(enc_vop(F6_VRGATHER_VV, sxrv_pkg::F3_OPIVV, R_P1, R_P0, R_P),
              64'd0, 64'd64, VTYPE32);
        issue(enc_vmpanel(R_P1, 1'b0, 1'b1), 64'd0, 64'd64, VTYPE32);
      end else begin
      // ---- 6. the per-query running maximum. There is no elementwise FP max in the ISA, so
      //         the scores are mapped to an order-preserving unsigned key,
      //           key = bits ^ ((bits >>>a 31) | 0x80000000),
      //         and the maximum is an unsigned integer max. Both score half-tiles are
      //         transformed, combined elementwise, and reduced over the four key rows with
      //         the same slide-by-8/16 butterfly the sum uses. The running maximum is kept
      //         in the key domain (one element per query); the new maximum is mapped back
      //         to binary32: the forward key transform is not an involution, so the inverse
      //         mask is ~(key >>>a 31) | 0x80000000, built with vrsub from -1.
      //         The key transform on SC0 -> R_MAX0.
      issue(enc_vop(sxrv_pkg::F6_VSRA, sxrv_pkg::F3_OPIVX, R_MAX0, R_SC0, 5'd10),
            64'd31, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VOR, sxrv_pkg::F3_OPIVX, R_MAX0, R_MAX0, 5'd10),
            64'h0000_0000_8000_0000, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VXOR, sxrv_pkg::F3_OPIVV, R_MAX0, R_SC0, R_MAX0),
            64'd0, 64'd32, VTYPE32);
      // The key transform on SC1 -> R_MAX1.
      issue(enc_vop(sxrv_pkg::F6_VSRA, sxrv_pkg::F3_OPIVX, R_MAX1, R_SC1, 5'd10),
            64'd31, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VOR, sxrv_pkg::F3_OPIVX, R_MAX1, R_MAX1, 5'd10),
            64'h0000_0000_8000_0000, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VXOR, sxrv_pkg::F3_OPIVV, R_MAX1, R_SC1, R_MAX1),
            64'd0, 64'd32, VTYPE32);
      // Combine the two halves elementwise in the key domain, then butterfly the four key
      // rows into elements 0..7: max over all eight keys, one element per query.
      issue(enc_vop(sxrv_pkg::F6_VMAXU, sxrv_pkg::F3_OPIVV, R_MAX0, R_MAX0, R_MAX1),
            64'd0, 64'd32, VTYPE32);
      issue(enc_vop(6'h0F, sxrv_pkg::F3_OPIVX, R_T0, R_MAX0, 5'd10),
            64'd8, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VMAXU, sxrv_pkg::F3_OPIVV, R_MAX0, R_MAX0, R_T0),
            64'd0, 64'd32, VTYPE32);
      issue(enc_vop(6'h0F, sxrv_pkg::F3_OPIVX, R_T0, R_MAX0, 5'd10),
            64'd16, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VMAXU, sxrv_pkg::F3_OPIVV, R_MAX0, R_MAX0, R_T0),
            64'd0, 64'd32, VTYPE32);
      // Running maximum, still in the key domain, one element per query.
      issue(enc_vop(sxrv_pkg::F6_VMAXU, sxrv_pkg::F3_OPIVV, R_KM, R_KM, R_MAX0),
            64'd0, 64'd8, VTYPE32);
      // Map the running maximum back to binary32 into R_MNEW.
      issue(enc_vop(sxrv_pkg::F6_VSRA, sxrv_pkg::F3_OPIVX, R_MAX0, R_KM, 5'd10),
            64'd31, 64'd8, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VRSUB, sxrv_pkg::F3_OPIVX, R_MAX0, R_MAX0, 5'd10),
            64'h0000_0000_FFFF_FFFF, 64'd8, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VOR, sxrv_pkg::F3_OPIVX, R_MAX0, R_MAX0, 5'd10),
            64'h0000_0000_8000_0000, 64'd8, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VXOR, sxrv_pkg::F3_OPIVV, R_MNEW, R_KM, R_MAX0),
            64'd0, 64'd8, VTYPE32);
      // The rescue factor of this chunk: exp(old maximum - new maximum), now eight values,
      // one per query. The first chunk has no old maximum to scale by.
      if (p != 0) begin
        issue(enc_vop(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV, R_ALPHA, R_M, R_MNEW),
              64'd0, 64'd8, VTYPE32);
        issue(enc_vsfu(6'd0, R_ALPHA, R_ALPHA), 64'd0, 64'd8, VTYPE32);
      end
      // The running maximum becomes the new one (integer add of zero copies the bits).
      issue(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVV, R_M, R_MNEW, R_ZERO),
            64'd0, 64'd8, VTYPE32);

      // ---- 7. the probabilities: exp(score - this query's maximum). The key-major tile
      //         needs [m0..m7] repeated four times, which is a gather with index i % 8.
      issue(enc_vop(F6_VRGATHER_VV, sxrv_pkg::F3_OPIVV, R_MAX0, R_MNEW, R_IDX_PROB),
            64'd0, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV, R_P0, R_SC0, R_MAX0),
            64'd0, 64'd32, VTYPE32);
      issue(enc_vsfu(6'd0, R_P0, R_P0), 64'd0, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VFSUB, sxrv_pkg::F3_OPFVV, R_P1, R_SC1, R_MAX0),
            64'd0, 64'd32, VTYPE32);
      issue(enc_vsfu(6'd0, R_P1, R_P1), 64'd0, 64'd32, VTYPE32);

      // ---- 8. the chunk sum, one number per query, out of a butterfly over the four
      //         keys of a half-tile. X1 = X + slide(X, 8) pairs the rows, and
      //         X2 = X1 + slide(X1, 16) adds the two pairs: X2[0..7] is the sum over the
      //         half-tile's four keys, one element per query. The zero padding above the
      //         tile is what makes the out-of-half term zero.
      issue(enc_vop(6'h0F, sxrv_pkg::F3_OPIVX, R_T0, R_P0, 5'd10),
            64'd8, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_T1, R_P0, R_T0),
            64'd0, 64'd32, VTYPE32);
      issue(enc_vop(6'h0F, sxrv_pkg::F3_OPIVX, R_T2, R_T1, 5'd10),
            64'd16, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_SUM, R_T1, R_T2),
            64'd0, 64'd32, VTYPE32);
      issue(enc_vop(6'h0F, sxrv_pkg::F3_OPIVX, R_T0, R_P1, 5'd10),
            64'd8, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_T1, R_P1, R_T0),
            64'd0, 64'd32, VTYPE32);
      issue(enc_vop(6'h0F, sxrv_pkg::F3_OPIVX, R_T2, R_T1, 5'd10),
            64'd16, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_SUM1, R_T1, R_T2),
            64'd0, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_SUM, R_SUM, R_SUM1),
            64'd0, 64'd8, VTYPE32);

      // ---- 9. the running sum: l = alpha * l + the chunk's sum
      if (p != 0)
        issue(enc_vop(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV, R_L, R_L, R_ALPHA),
              64'd0, 64'd8, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VFADD, sxrv_pkg::F3_OPFVV, R_L, R_L, R_SUM),
            64'd0, 64'd8, VTYPE32);

      // ---- 10. the P block, in the panel's own layout: the panel row of key k is the
      //          key's eight query probabilities, and they are eight contiguous elements
      //          of the chunk's probability block, so no transpose is needed.
      //
      //          The two halves of the chunk live in two registers - the accumulator
      //          bridge hands out one half-tile at a time - and the panel wants all eight
      //          rows in one register. vslideup.vx by 32 puts the second half above the
      //          first, so v8 holds the whole 8 x 8 block in panel order: row k at
      //          elements 8k..8k+7. The elements below the offset keep their old value,
      //          which is exactly the first half of the block.
      issue(enc_vop(F6_VSLIDEUP, sxrv_pkg::F3_OPIVX, R_P0, R_P1, 5'd10),
            64'd32, 64'd64, VTYPE32);

      // ---- 11. the P block goes into the A1 panel straight out of the register file.
      //          `vmpanel.v` writes the operand panel through the same panel lifecycle
      //          the copy engine uses, so the probabilities are never stored, never
      //          copied and never reach the AXI buses. The panel must be FREE, which it
      //          is: the previous chunk's value pass released it.
      issue(enc_vmpanel(R_P0, 1'b0, 1'b1), 64'd0, 64'd64, VTYPE32);
      end

      // ---- 12. the value panel: B1 = V of this chunk. The copy is launched before the
      //          vector side rescales the accumulator, so the copy engine and the matrix
      //          unit run at the same time.
      issue(enc_dma2d(5'd0), 64'(db1(p, cur_batch_base)), 64'd0, 64'h0);

      // ---- 12. rescale every resident output tile by the per-query factors. Each tile's
      //          accumulator is query major, so the alpha patterns are [a0 x8..a3 x8] for
      //          R_O0 and [a4 x8..a7 x8] for R_O1: gathers with i/8 and 4 + i/8. The
      //          tiles are read, multiplied and written one at a time so the same two
      //          vector registers serve every tile; the fences separate the reuse.
      if (p != 0) begin
        for (int unsigned j = 0; j < batch_size; j++) begin
          issue(enc_bridge(sxrv_pkg::C1_VMREAD, R_O0, acc_out_id(cur_batch_base + j), 1'b0),
                64'd0, 64'(VL32), VTYPE32);
          issue(enc_bridge(sxrv_pkg::C1_VMREAD, R_O1, acc_out_id(cur_batch_base + j), 1'b1),
                64'd0, 64'(VL32), VTYPE32);
          do_fence();
          if (seg_mode) begin
            // Alpha is already broadcast per query, matching each accumulator half row
            // layout; only the second half is shifted down by 32 elements.
            issue(enc_vop(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV, R_O0, R_O0, R_ALPHA),
                  64'd0, 64'd32, VTYPE32);
            issue(enc_vop(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV, R_O1, R_O1, R_MAX1),
                  64'd0, 64'd32, VTYPE32);
          end else begin
            issue(enc_vop(F6_VRGATHER_VV, sxrv_pkg::F3_OPIVV, R_T0, R_ALPHA, R_IDX_O0),
                  64'd0, 64'd32, VTYPE32);
            issue(enc_vop(F6_VRGATHER_VV, sxrv_pkg::F3_OPIVV, R_T1, R_ALPHA, R_IDX_O1),
                  64'd0, 64'd32, VTYPE32);
            issue(enc_vop(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV, R_O0, R_O0, R_T0),
                  64'd0, 64'd32, VTYPE32);
            issue(enc_vop(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV, R_O1, R_O1, R_T1),
                  64'd0, 64'd32, VTYPE32);
          end
          do_fence();
          issue(enc_bridge(sxrv_pkg::C1_VMWRITE, R_O0, acc_out_id(cur_batch_base + j), 1'b0),
                64'd0, 64'(VL32), VTYPE32);
          do_fence();
          issue(enc_bridge(sxrv_pkg::C1_VMWRITE, R_O1, acc_out_id(cur_batch_base + j), 1'b1),
                64'd0, 64'(VL32), VTYPE32);
          do_fence();
        end
      end
      wait_idle(200000);

      // ---- 13. the value passes, one per independent value tile. Each pass has its own
      //          accumulator id and its own B1 panel source, while A1 is refilled with the
      //          same probability block for each tile because a retired pass releases its
      //          panel pair. The first tile's A1/B1 fills were launched before the rescale
      //          so the copy engine overlaps that vector work; later tiles refill after the
      //          previous pass has released its panels.
      for (int unsigned j = 0; j < batch_size; j++) begin
        if (j != 0) begin
          issue(enc_vmpanel(seg_mode ? R_P1 : R_P0, 1'b0, 1'b1), 64'd0, 64'd64, VTYPE32);
          issue(enc_dma2d(5'd0), 64'(db1(p, cur_batch_base + j)), 64'd0, 64'h0);
        end
        issue(enc_dmawait(3'd3, 5'd0), 64'd0, 64'd0, 64'h0);
        wait_panel(PS_A1, 3'd2);
        wait_panel(PS_B1, 3'd2);

        if ((j == 0) && (cur_batch_base == 0)) begin
          // The probabilities are in the operand panel now, and nowhere else: they never
          // went to memory. The bench reads them out of the panel, which is the same
          // words the matrix unit is about to multiply with.
          for (int unsigned ss = 0; ss < NCHUNK; ss++)
            for (int unsigned rr = 0; rr < NQ; rr++)
              p_cap[p][ss * NQ + rr] =
                dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_op_a.mem_q[1][ss][rr];
        end

        // ---- 14. the value pass: O[query][tile columns] += P . V_tile, into tile t's
        //          accumulator. Every pass reads the same P and a different V panel.
        issue(enc_mmacc(5'd8, acc_out_id(cur_batch_base + j), 1'b0, 1'b1, 1'b1),
              64'd0, 64'(MX), VTYPE32);
        do_fence();
        wait_idle(200000);
      end
    end
  endtask

  // ------------------------------------------------------------------ the checks
  // A binary32 bit pattern is non-finite when its exponent field is all ones: the mantissa
  // separates NaN (non-zero payload) from Inf (zero payload). This deliberately works on
  // the raw bits: converting to a real loses the payload and every IEEE comparison against
  // NaN is false, so an error test that relies on the converted value goes silently clean.
  function automatic int f32_nonfinite(input logic [31:0] f);
    if (f[30:23] != 8'hFF) return 0;
    if (f[22:0] != 23'd0) return 1;  // NaN
    return 2;                        // +Inf or -Inf
  endfunction

  function automatic string f32_nonfinite_name(input int kind);
    if (kind == 1) return "NaN";
    if (kind == 2) return "Inf";
    return "finite";
  endfunction

  // Flag one non-finite element: count it as a comparison failure, count it in the
  // non-finite tally, and push the error statistic to a large finite sentinel so the
  // summary cannot still report a small max error when a NaN/Inf was seen.
  task automatic flag_nonfinite(
      input  logic [31:0] bits,
      input  int          kind,
      input  string       where,
      inout  int unsigned bad_cnt,
      inout  int unsigned nf_cnt,
      inout  real         max_err);
    begin
      bad_cnt = bad_cnt + 1;
      nf_cnt  = nf_cnt + 1;
      max_err = 1.0e30;
      $display("  non-finite %0s at %0s: bits 0x%08h",
               f32_nonfinite_name(kind), where, bits);
    end
  endtask

  int unsigned bad_score [0:1], bad_pt [0:1], bad_l [0:1], bad_out [0:1], bad_guard [0:1];
  int unsigned bad_l_min [0:1];
  int unsigned nf_score [0:1], nf_pt [0:1], nf_l [0:1], nf_out [0:1];
  // How many entries of the score tile the mask is expected to have replaced by -inf.
  int unsigned masked_seen [0:1];
  real max_err_score [0:1], max_err_pt [0:1], max_err_l [0:1], max_err_out [0:1];

  // The two programs write to different places: the plain run and the causal run are
  // separate programs, and the second one must not overwrite the first one's evidence.
  function automatic int unsigned ph_dbg(input int unsigned ph);
    return (ph == 0) ? DBG_BASE : DBG2_BASE;
  endfunction

  function automatic int unsigned ph_out(input int unsigned ph);
    return (ph == 0) ? OUT_BASE : OUT2_BASE;
  endfunction

  function automatic int unsigned ph_l(input int unsigned ph);
    return (ph == 0) ? L_BASE : L2_BASE;
  endfunction

  task automatic compare_scores(input int unsigned ph);
    logic [63:0] got;
    int unsigned addr;
    int kind;
    begin
      bad_score[ph] = 0;
      nf_score[ph] = 0;
      masked_seen[ph] = 0;
      max_err_score[ph] = 0.0;
      for (int unsigned p = 0; p < nch; p++)
        for (int unsigned k = 0; k < NCHUNK; k++) begin
          // The native tile is key major: a key's eight query scores are eight contiguous
          // elements, and the half-tile holds four keys. The layout-pack tile is
          // query-major: element 8q+k holds score[k][q], so query row q is contiguous.
          addr = ((seg_mode != 0) && (lay_mode != 0))
                 ? (ph_dbg(ph) + p * 32'h100 + k * 4)
                 : (ph_dbg(ph) + p * 32'h100 + ((k < 4) ? 32'h0 : 32'h80) + (k % 4) * 32);
          for (int unsigned q = 0; q < NQ; q++) begin
            int unsigned qaddr;
            qaddr = ((seg_mode != 0) && (lay_mode != 0)) ? addr + q * 32 : addr + q * 4;
            pk32(qaddr, got);
            if (ref_masked[q][p * NCHUNK + k]) begin
              // A masked score is -inf, and it has to be *exactly* -inf: the sentinel is
              // what the per-query maximum has to read as the smallest key, and what the
              // SFU has to flush to zero.
              masked_seen[ph]++;
              if (got[31:0] !== 32'hFF80_0000) begin
                bad_score[ph]++;
                max_err_score[ph] = 1.0e30;
                if (bad_score[ph] <= 4)
                  $display("  score chunk %0d key %0d query %0d at %h got %h want -inf",
                           p, k, q, addr + q * 4, got[31:0]);
              end
              continue;
            end
            kind = f32_nonfinite(got[31:0]);
            if (kind != 0) begin
              flag_nonfinite(got[31:0], kind,
                             $sformatf("score chunk %0d key %0d query %0d at %h",
                                       p, k, q, addr + q * 4),
                             bad_score[ph], nf_score[ph], max_err_score[ph]);
            end else if (sxrv_pkg::sxrv_f32_to_real(got[31:0]) !=
                         ref_score[q][p * NCHUNK + k]) begin
              // The tile holds binary32, so the comparison is on the value, not on the bits:
              // the reference is a real and the hardware's answer is a float.
              bad_score[ph]++;
              max_err_score[ph] = 1.0e30;
              if (bad_score[ph] <= 4)
                $display("  score chunk %0d key %0d query %0d at %h got %f want %f",
                         p, k, q, addr + q * 4, sxrv_pkg::sxrv_f32_to_real(got[31:0]),
                         ref_score[q][p * NCHUNK + k]);
            end
          end
        end
      if (max_err_score[ph] > 1.0e29)
        max_err_score[ph] = 1.0e30;
    end
  endtask

  // The probability block of each chunk, captured out of the operand panel it was
  // bypassed into. The block never reaches memory, so the panel is the only place the
  // probabilities exist, and reading them there is reading exactly what the matrix
  // unit multiplies with.
  logic [31:0] p_cap [NCH_MAX][NCHUNK*NQ];

  task automatic compare_pt(input int unsigned ph);
    logic [63:0] got;
    real gv, want, err;
    int kind;
    begin
      bad_pt[ph] = 0;
      nf_pt[ph] = 0;
      max_err_pt[ph] = 0.0;
      for (int unsigned p = 0; p < nch; p++)
        for (int unsigned k = 0; k < NCHUNK; k++)
          for (int unsigned q = 0; q < NQ; q++) begin
            got = {32'd0, p_cap[p][k * NQ + q]};
            kind = f32_nonfinite(got[31:0]);
            if (kind != 0) begin
              flag_nonfinite(got[31:0], kind,
                             $sformatf("P chunk %0d key %0d query %0d", p, k, q),
                             bad_pt[ph], nf_pt[ph], max_err_pt[ph]);
              continue;
            end
            gv   = sxrv_pkg::sxrv_f32_to_real(got[31:0]);
            want = ref_p[p][k][q];
            err  = gv - want;
            if (err < 0.0) err = -err;
            if (err > max_err_pt[ph]) max_err_pt[ph] = err;
            // The SFU's published contract is a 2^-12 relative error; the margin covers
            // the absolute error of the small probabilities as well.
            if ((err > 2.0e-3) && ((want < 1.0e-6) || (err > 1.0e-3 * want))) begin
              bad_pt[ph]++;
              if (bad_pt[ph] <= 4)
                $display("  P chunk %0d key %0d query %0d got %f want %f",
                         p, k, q, gv, want);
            end
          end
    end
  endtask

  task automatic compare_l(input int unsigned ph);
    logic [63:0] got;
    real gv, want, err;
    int kind;
    begin
      bad_l[ph] = 0;
      bad_l_min[ph] = 0;
      nf_l[ph] = 0;
      max_err_l[ph] = 0.0;
      for (int unsigned q = 0; q < NQ; q++) begin
        pk32(ph_l(ph) + q * 4, got);
        kind = f32_nonfinite(got[31:0]);
        if (kind != 0) begin
          flag_nonfinite(got[31:0], kind,
                         $sformatf("running sum l query %0d", q),
                         bad_l[ph], nf_l[ph], max_err_l[ph]);
          continue;
        end
        gv   = sxrv_pkg::sxrv_f32_to_real(got[31:0]);
        // With a per-query maximum each query's own best element contributes exp(0) = 1,
        // so its denominator is at least 1. A shared maximum cannot promise this.
        if (gv < 1.0) begin
          bad_l_min[ph]++;
          if (bad_l_min[ph] <= 4)
            $display("  l query %0d is %f, below 1", q, gv);
        end
        want = ref_l[q];
        err  = gv - want;
        if (err < 0.0) err = -err;
        if (err > max_err_l[ph]) max_err_l[ph] = err;
        if ((err > 5.0e-3) && ((want < 1.0e-6) || (err > 2.0e-3 * want))) begin
          bad_l[ph]++;
          if (bad_l[ph] <= 4)
            $display("  l query %0d got %f want %f", q, gv, want);
        end
      end
    end
  endtask

  task automatic compare_out(input int unsigned ph);
    logic [63:0] got;
    real gv, want, err;
    int kind;
    begin
      bad_out[ph] = 0;
      nf_out[ph] = 0;
      max_err_out[ph] = 0.0;
      for (int unsigned q = 0; q < NQ; q++)
        for (int unsigned dv = 0; dv < ndv; dv++) begin
          pk32(ph_out(ph) + (dv / VTILE) * 32'h200 + q * 64 + (dv % VTILE) * 4, got);
          kind = f32_nonfinite(got[31:0]);
          if (kind != 0) begin
            flag_nonfinite(got[31:0], kind,
                           $sformatf("out[%0d][%0d]", q, dv),
                           bad_out[ph], nf_out[ph], max_err_out[ph]);
            continue;
          end
          gv   = sxrv_pkg::sxrv_f32_to_real(got[31:0]);
          want = ref_out[q][dv];
          err  = gv - want;
          if (err < 0.0) err = -err;
          if (err > max_err_out[ph]) max_err_out[ph] = err;
          if ((err > 5.0e-3) && ((want < 1.0e-6) || (err > 2.0e-3 * want))) begin
            bad_out[ph]++;
            if (bad_out[ph] <= 4)
              $display("  out[%0d][%0d] got %f want %f", q, dv, gv, want);
          end
        end
    end
  endtask

  task automatic compare_guards(input int unsigned ph);
    logic [63:0] got;
    begin
      bad_guard[ph] = 0;
      // The padding of every output row, and the guard words around the output block.
      // `pk32` returns a 32-bit half in the low word, so the sentinel is compared there.
      for (int unsigned t = 0; t < nvt; t++)
        for (int unsigned q = 0; q < NQ; q++)
          for (int unsigned w = 8; w < 16; w++) begin
            pk32(ph_out(ph) + t * 32'h200 + q * 64 + w * 4, got);
            if (got[31:0] !== 32'hDEAD_BEEF) begin
              bad_guard[ph]++;
              if (bad_guard[ph] <= 4)
                $display("  guard tile %0d out row %0d word %0d at %h got %h", t, q, w,
                         ph_out(ph) + t * 32'h200 + q * 64 + w * 4, got);
            end
          end
      pk32(GUARD_BASE, got);
      if (got[31:0] !== 32'hDEAD_BEEF) begin
        bad_guard[ph]++;
        $display("  guard at %h got %h", GUARD_BASE, got);
      end
      pk32(ph_out(ph) + nvt * 32'h200, got);
      if (got[31:0] !== 32'hDEAD_BEEF) begin
        bad_guard[ph]++;
        $display("  guard at %h got %h", ph_out(ph) + nvt * 32'h200, got);
      end
    end
  endtask

  // ------------------------------------------------------------------ detector self-test
  // The detector itself has to be proven to fire. Poison a scratch copy of a few binary32
  // words - never the memory the kernel wrote - and run the same classification and
  // flagging path over it. Local state is reset at the end; the real comparison state is
  // untouched.
  task automatic selftest_nonfinite(output bit ok);
    logic [31:0] scratch [0:3];
    logic [63:0] raw;
    int unsigned local_bad, local_nf;
    int unsigned nan_cnt, inf_cnt;
    real local_max;
    int kind;
    begin
      pk32(P_BASE, raw);
      scratch[0] = 32'h7FC0_0000;  // quiet NaN, non-zero payload
      scratch[1] = 32'hFF80_0000;  // -Inf
      scratch[2] = raw[31:0];      // an untouched finite element from the P block
      scratch[3] = 32'h3F80_0000;  // 1.0, finite

      local_bad = 0;
      local_nf  = 0;
      local_max = 0.0;
      nan_cnt   = 0;
      inf_cnt   = 0;
      for (int unsigned i = 0; i < 4; i++) begin
        kind = f32_nonfinite(scratch[i]);
        if (kind == 1) nan_cnt++;
        if (kind == 2) inf_cnt++;
        if (kind != 0)
          flag_nonfinite(scratch[i], kind, $sformatf("scratch[%0d]", i),
                         local_bad, local_nf, local_max);
      end
      ok = (nan_cnt == 1) && (inf_cnt == 1) && (local_bad == 2) &&
           (local_nf == 2) && (local_max > 1.0e29);
      $display("  self-test scratch: NaN=%0d Inf=%0d flagged=%0d max=%0.3e",
               nan_cnt, inf_cnt, local_bad, local_max);
      // Reset the local detector state.
      local_bad = 0;
      local_nf  = 0;
      local_max = 0.0;
      nan_cnt   = 0;
      inf_cnt   = 0;
      for (int unsigned i = 0; i < 4; i++) scratch[i] = 32'd0;
    end
  endtask

  // ------------------------------------------------------------------ the two programs
  // The bench runs the attention twice: once over the whole key range, and once with the
  // causal mask, where a score whose key is beyond the query's own position is removed.
  // The two are separate programs, not one program with a switch: they use their own
  // accumulators (the first run's score homes hold the flushed tiles, and its output
  // home holds the finished accumulator) and their own memory.
  //
  // The setup is shared, and it is the setup the kernel needs at the start of every run:
  // a zero vector, the -inf seed, the running maximum in the key domain, the running sum
  // at zero, the three gather index vectors, and the -inf broadcast the causal mask
  // writes into the masked-out scores.
  task automatic setup_state(input int unsigned ph);
    begin
      int unsigned lvl;
      int unsigned idx_lvl;
      lvl = (seg_mode != 0) ? 64 : 32;
      // The query-major layout mask reads 64-element index vectors; the native path keeps
      // the 32-element index builds it has always used.
      idx_lvl = ((seg_mode != 0) && (lay_mode != 0)) ? 64 : 32;
      // A zero vector (vid minus vid), the -inf seed, and the running maximum as a
      // broadcast of the seed. The running sum starts at zero.
      issue(enc_vop(6'h14, sxrv_pkg::F3_OPMVV, R_ZERO, 5'd0, 5'd17),
            64'd0, 64'(lvl), VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VSUB, sxrv_pkg::F3_OPIVV, R_ZERO, R_ZERO, R_ZERO),
            64'd0, 64'(lvl), VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VSUB, sxrv_pkg::F3_OPIVV, R_L, R_ZERO, R_ZERO),
            64'd0, (seg_mode != 0) ? 64'd64 : 64'd8, VTYPE32);
      issue(enc_vld32(R_SEED, 5'd0), 64'(NEG_BASE), 64'd8, VTYPE32);
      // The broadcast of the seed's first element. The index vector is the zero vector
      // rather than a scratch register: the second run of the kernel finds the scratch
      // registers full of the first run's butterflies, and a gather with a stale index
      // would read the wrong element (or none at all).
      issue(enc_vop(6'h0C, sxrv_pkg::F3_OPIVV, R_M, R_SEED, R_ZERO),
            64'd0, 64'(lvl), VTYPE32);
      // The -inf broadcast the causal mask writes into the masked-out scores.
      issue(enc_vop(6'h0C, sxrv_pkg::F3_OPIVV, R_NINF, R_SEED, R_ZERO),
            64'd0, 64'(idx_lvl), VTYPE32);
      // The running maximum in the key domain starts at key(-inf), which is the transform of
      // the float -inf the broadcast carries.
      issue(enc_vop(sxrv_pkg::F6_VSRA, sxrv_pkg::F3_OPIVX, R_KM, R_M, 5'd10),
            64'd31, 64'(lvl), VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VOR, sxrv_pkg::F3_OPIVX, R_KM, R_KM, 5'd10),
            64'h0000_0000_8000_0000, 64'(lvl), VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VXOR, sxrv_pkg::F3_OPIVV, R_KM, R_M, R_KM),
            64'd0, 64'(lvl), VTYPE32);
      // Build the three gather index vectors once: i % 8, i / 8 and 4 + i / 8.
      issue(enc_vop(6'h14, sxrv_pkg::F3_OPMVV, R_IDX_PROB, 5'd0, 5'd17),
            64'd0, 64'(idx_lvl), VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VAND, sxrv_pkg::F3_OPIVX, R_IDX_PROB, R_IDX_PROB, 5'd10),
            64'd7, 64'(idx_lvl), VTYPE32);
      issue(enc_vop(6'h14, sxrv_pkg::F3_OPMVV, R_IDX_O0, 5'd0, 5'd17),
            64'd0, 64'(idx_lvl), VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VSRL, sxrv_pkg::F3_OPIVX, R_IDX_O0, R_IDX_O0, 5'd10),
            64'd3, 64'(idx_lvl), VTYPE32);
      issue(enc_vop(6'h14, sxrv_pkg::F3_OPMVV, R_IDX_O1, 5'd0, 5'd17),
            64'd0, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VSRL, sxrv_pkg::F3_OPIVX, R_IDX_O1, R_IDX_O1, 5'd10),
            64'd3, 64'd32, VTYPE32);
      issue(enc_vop(sxrv_pkg::F6_VADD, sxrv_pkg::F3_OPIVX, R_IDX_O1, R_IDX_O1, 5'd10),
            64'd4, 64'd32, VTYPE32);
      if (seg_mode) begin
        // Transpose index (in R_P): t(i) = (i % 8) * 8 + (i / 8), so an 8 x 8 key-major
        // tile maps to query-major (and back, since the transpose is an involution).
        issue(enc_vop(6'h14, sxrv_pkg::F3_OPMVV, R_P, 5'd0, 5'd17),
              64'd0, 64'd64, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VAND, sxrv_pkg::F3_OPIVX, R_P, R_P, 5'd10),
              64'd7, 64'd64, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VSLL, sxrv_pkg::F3_OPIVX, R_P, R_P, 5'd10),
              64'd3, 64'd64, VTYPE32);
        issue(enc_vop(6'h14, sxrv_pkg::F3_OPMVV, R_ROW, 5'd0, 5'd17),
              64'd0, 64'd64, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VSRL, sxrv_pkg::F3_OPIVX, R_ROW, R_ROW, 5'd10),
              64'd3, 64'd64, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VOR, sxrv_pkg::F3_OPIVV, R_P, R_P, R_ROW),
              64'd0, 64'd64, VTYPE32);
        // Compaction index (in R_ROW): 8 * i for i = 0..7, pulling the per-query value
        // out of its broadcast segment.
        issue(enc_vop(6'h14, sxrv_pkg::F3_OPMVV, R_ROW, 5'd0, 5'd17),
              64'd0, 64'd8, VTYPE32);
        issue(enc_vop(sxrv_pkg::F6_VSLL, sxrv_pkg::F3_OPIVX, R_ROW, R_ROW, 5'd10),
              64'd3, 64'd8, VTYPE32);
      end
      do_fence();
      wait_idle(200000);
    end
  endtask

  // One zeroed working version per value tile of the active batch, so each tile's first
  // value pass starts from zero and its accumulator stays resident through that batch.
  task automatic zero_batch(input int unsigned base);
    begin
      for (int unsigned j = 0; j < batch_size; j++) begin
        issue(enc_bridge(sxrv_pkg::C1_VMZERO, 5'd0, acc_out_id(base + j), 1'b0),
              64'd0, 64'(VL32), VTYPE32);
        do_fence();
        wait_idle(200000);
      end
    end
  endtask

  task automatic setup_phase(input int unsigned ph);
    begin
      cur_batch_base = 0;
      setup_state(ph);
      zero_batch(0);
    end
  endtask

  // One run of the attention: the chunks, the denominator and the normalization.
  task automatic run_phase(input int unsigned ph);
    begin
      // One pass per batch of value tiles.  batch_size == nvt is the ordinary full-width
      // run; a narrow logical map (or +BATCH=) splits the value dimension into passes that
      // each stay within one batch of value ids plus the score id.  Each pass reruns the
      // chunk score/softmax for its value tiles, then releases and reuses the logical ids.
      for (int unsigned bb = 0; bb < nbatches; bb++) begin
        cur_batch_base = bb * batch_size;
        if (bb != 0) begin
          setup_state(ph);
          zero_batch(cur_batch_base);
        end
        for (int unsigned p = 0; p < nch; p++)
          run_chunk(p, ph);

        // -------------------------------------------------------------- the denominator
        // Publish the running sum so the denominator is checked numerically, not only through
        // the final division.
        if (seg_mode)
          issue(enc_vop(F6_VRGATHER_VV, sxrv_pkg::F3_OPIVV, R_SUM, R_L, R_ROW),
                64'd0, 64'd8, VTYPE32);
        issue(enc_vst32(seg_mode ? R_SUM : R_L, 5'd0), 64'(ph_l(ph)), 64'd8, VTYPE32);
        do_fence();
        wait_idle(200000);

        // -------------------------------------------------------------- the normalization
        // Each output accumulator tile holds the unnormalized sum; the final division by the
        // running sum is the only place a division happens, and it is the only place a
        // per-query factor appears. Every value tile is normalized independently.
        issue(enc_vsfu(6'd3, R_INV, seg_mode ? R_SUM : R_L), 64'd0, 64'd8, VTYPE32);
        for (int unsigned j = 0; j < batch_size; j++) begin
          int unsigned t;
          t = cur_batch_base + j;
          issue(enc_bridge(sxrv_pkg::C1_VMREAD, R_F0, acc_out_id(t), 1'b0),
                64'd0, 64'(VL32), VTYPE32);
          issue(enc_bridge(sxrv_pkg::C1_VMREAD, R_F1, acc_out_id(t), 1'b1),
                64'd0, 64'(VL32), VTYPE32);
          do_fence();
          wait_idle(200000);

          // The eight output rows: each query's row of the accumulator, times its own factor.
          for (int unsigned q = 0; q < NQ; q++) begin
            issue(enc_vop(6'h0F, sxrv_pkg::F3_OPIVX, R_FROW, (q < 4) ? R_F0 : R_F1, 5'd10),
                  64'((q % 4) * 8), 64'd8, VTYPE32);
            issue(enc_vop(6'h0C, sxrv_pkg::F3_OPIVX, R_FACT, R_INV, 5'd10),
                  64'(q), 64'd8, VTYPE32);
            issue(enc_vop(sxrv_pkg::F6_VFMUL, sxrv_pkg::F3_OPFVV, R_FROW, R_FROW, R_FACT),
                  64'd0, 64'd8, VTYPE32);
            issue(enc_vst32(R_FROW, 5'd0),
                  64'(ph_out(ph) + t * 32'h200 + q * 64), 64'd8, VTYPE32);
          end
          do_fence();
          wait_idle(200000);
        end

        // Every output accumulator of this batch goes back to SRAM, which frees the shadow
        // slots and its independent homes before the next batch or phase reuses the ids.
        for (int unsigned j = 0; j < batch_size; j++) begin
          issue(enc_bridge(sxrv_pkg::C1_VMFLUSH, 5'd0, acc_out_id(cur_batch_base + j), 1'b0),
                64'd0, 64'(VL32), VTYPE32);
          do_fence();
          wait_idle(200000);
        end
      end
    end
  endtask

  // ------------------------------------------------------------------ the format phase
  // The score pass in each of the four input formats.  Only the score pass changes:
  // the tile it produces is binary32 in every format, so the tile is read the same
  // way in all four and the error that is measured is the data path's own.
  //
  // Each format gets its own accumulator id, and each id is used once.  A score
  // accumulator's base is its home in the accumulator SRAM, and the zeroed acquire
  // that would clear a home is not reachable through the instruction encoding - the
  // zero bit is the low bit of the funct3 the decoder routes the pass on - so a home
  // that has held a tile cannot be used again.  The format phase therefore has the
  // machine to itself, which is why it is a mode of its own.
  real    fmt_err_max [0:FMT_N-1];
  real    fmt_err_rms [0:FMT_N-1];
  real    fmt_ref_absmax;
  int unsigned fmt_bad [0:FMT_N-1];
  int unsigned fmt_nf  [0:FMT_N-1];
  int unsigned fmt_tiles;
  real    ref_fmt_score [0:NQ-1][0:NCHUNK-1];

  task automatic build_format_reference();
    begin
      for (int unsigned q = 0; q < NQ; q++)
        for (int unsigned g = 0; g < NCHUNK; g++) begin
          real sc;
          sc = 0.0;
          for (int unsigned d = 0; d < hd; d++)
            sc = sc + qf_val(q, d) * kf_val(g, d);
          ref_fmt_score[q][g] = sc;
        end
    end
  endtask

  task automatic run_format_phase();
    int unsigned nkb_f;
    begin
      fmt_tiles = 0;
      for (int unsigned f = 0; f < FMT_N; f++) begin
        nkb_f = fmt_nkb(f);
        for (int unsigned b = 0; b < nkb_f; b++) begin
          // The A panel is the keys of this chunk, the B panel is the queries.
          // A head dimension longer than one pass covers is split into K blocks,
          // and the blocks accumulate into one accumulator.
          issue(enc_dma2d(5'd0), 64'(fd_a0(f, b)), 64'd0, 64'h0);
          issue(enc_dmawait(3'd0, 5'd0), 64'd0, 64'd0, 64'h0);
          issue(enc_dma2d(5'd0), 64'(fd_b0(f, b)), 64'd0, 64'h0);
          issue(enc_dmawait(3'd1, 5'd0), 64'd0, 64'd0, 64'h0);
          wait_panel(PS_A0, 3'd2);
          wait_panel(PS_B0, 3'd2);
          issue(enc_mmacc_fmt(5'd8, 5'(f),
                              (nkb_f > 1) && (b == nkb_f - 1), (b == 0), 1'b0, 3'(f)),
                64'd0, 64'(MX), VTYPE32);
          do_fence();
          wait_idle(200000);
        end
        // The tile back, out of the accumulator.
        issue(enc_bridge(sxrv_pkg::C1_VMREAD, R_SC0, 5'(f), 1'b0),
              64'd0, 64'(VL32), VTYPE32);
        issue(enc_bridge(sxrv_pkg::C1_VMREAD, R_SC1, 5'(f), 1'b1),
              64'd0, 64'(VL32), VTYPE32);
        do_fence();
        wait_idle(200000);
        issue(enc_vst32(R_SC0, 5'd0), 64'(FDBG_BASE + f * 32'h100), 64'd32, VTYPE32);
        issue(enc_vst32(R_SC1, 5'd0), 64'(FDBG_BASE + f * 32'h100 + 32'h80),
              64'd32, VTYPE32);
        do_fence();
        wait_idle(200000);
        // The accumulator goes home, which frees the shadow slot it held.
        issue(enc_bridge(sxrv_pkg::C1_VMFLUSH, 5'd0, 5'(f), 1'b0),
              64'd0, 64'(VL32), VTYPE32);
        do_fence();
        wait_idle(200000);
        fmt_tiles = fmt_tiles + 1;
      end
    end
  endtask

  task automatic compare_format_scores();
    logic [63:0] got;
    real err;
    real sum_sq;
    int unsigned n;
    int unsigned addr;
    begin
      fmt_ref_absmax = 0.0;
      for (int unsigned q = 0; q < NQ; q++)
        for (int unsigned g = 0; g < NCHUNK; g++)
          if (ref_fmt_score[q][g] > fmt_ref_absmax)
            fmt_ref_absmax = ref_fmt_score[q][g];
      for (int unsigned f = 0; f < FMT_N; f++) begin
        fmt_err_max[f] = 0.0;
        fmt_err_rms[f] = 0.0;
        fmt_bad[f] = 0;
        fmt_nf[f] = 0;
        sum_sq = 0.0;
        n = 0;
        for (int unsigned k = 0; k < NCHUNK; k++) begin
          // The tile is key major: a key's eight query scores are eight contiguous
          // elements, and the half-tile holds four keys.
          addr = FDBG_BASE + f * 32'h100 + ((k < 4) ? 32'h0 : 32'h80) + (k % 4) * 32;
          for (int unsigned q = 0; q < NQ; q++) begin
            pk32(addr + q * 4, got);
            if (f32_nonfinite(got[31:0]) != 0) begin
              fmt_bad[f] = fmt_bad[f] + 1;
              fmt_nf[f] = fmt_nf[f] + 1;
              fmt_err_max[f] = 1.0e30;
              if (fmt_bad[f] <= 4)
                $display("  format %0s: non-finite score at %h", fmt_name(f),
                         addr + q * 4);
            end else begin
              err = sxrv_pkg::sxrv_f32_to_real(got[31:0]) - ref_fmt_score[q][k];
              if (err < 0.0) err = -err;
              if (err > fmt_err_max[f]) fmt_err_max[f] = err;
              sum_sq = sum_sq + err * err;
              n = n + 1;
            end
          end
        end
        if (n > 0) fmt_err_rms[f] = $sqrt(sum_sq / n);
      end
    end
  endtask

  // ------------------------------------------------------------------ main
  int unsigned fc0;
  logic [63:0] gotv;
  logic [63:0] gotw;
  int unsigned causal_differs;
  logic selftest_ok;
  logic gather_ok;
  logic neg_ok;
  int unsigned fmt_mode;

  initial begin
    // The map first: everything below it is placed by it, and the head dimension decides
    // how much of it there is.
    build_map();
    fmt_mode = 0;
    void'($value$plusargs("FMT=%d", fmt_mode));

    ram_we    = 1'b0;
    ram_addr  = 32'd0;
    ram_wdata = 64'd0;
    i_valid   = 1'b0;
    i_instr   = 32'd0;
    i_id      = 8'd0;
    i_rs1     = 64'd0;
    i_vl      = 64'd0;
    i_vtype   = 64'h0;
    id_ctr    = 0;
    timeouts  = 0;
    issue_timeouts = 0;

    // ---------------------------------------------------------------- memory image
    // The panels' sources. Q^T: eight rows of the head dimension, each holding the eight
    // queries. K^T: eight rows of the head dimension, each holding the eight keys of the
    // chunk. V: eight rows of the keys, each holding the eight value dimensions.
    for (int unsigned d = 0; d < hd; d++)
      for (int unsigned q = 0; q < NQ; q++)
        poke32(Q_BASE + d * 64 + q * 4, f32_of(q_val(q, d)));
    for (int unsigned p = 0; p < nch; p++)
      for (int unsigned d = 0; d < hd; d++)
        for (int unsigned k = 0; k < NCHUNK; k++)
          poke32(K_BASE + p * CHUNK_STR + d * 64 + k * 4,
                 f32_of(k_val(p * NCHUNK + k, d)));
    for (int unsigned p = 0; p < nch; p++)
      for (int unsigned k = 0; k < NCHUNK; k++)
        for (int unsigned dv = 0; dv < ndv; dv++)
          poke32(V_BASE + p * V_STR + (dv / VTILE) * 32'h200 + k * 64 +
                 (dv % VTILE) * 4,
                 f32_of(v_val(p * NCHUNK + k, dv)));

    // The -inf seed of the maximum reductions.
    poke32(NEG_BASE, 32'hFF80_0000);

    // The format phase's operands, packed the way each format's matrix unit reads
    // them: a word holds `fmt_epw(f)` elements, and a row of a panel is eight words -
    // eight keys for the A operand, eight queries for the B one.  A row therefore
    // covers `fmt_epw(f)` head dimensions, and the head dimensions past the end of
    // the head are zero, so a format that packs more elements into a word needs
    // fewer rows for the same head dimension.
    for (int unsigned f = 0; f < FMT_N; f++) begin
      int unsigned epw;
      real e0, e1, e2, e3;
      epw = fmt_epw(f);
      for (int unsigned r = 0; r < nkb * KMAX; r++) begin
        for (int unsigned k = 0; k < NCHUNK; k++) begin
          e0 = ((r * epw + 0) < hd) ? kf_val(k, r * epw + 0) : 0.0;
          e1 = ((r * epw + 1) < hd) ? kf_val(k, r * epw + 1) : 0.0;
          e2 = ((r * epw + 2) < hd) ? kf_val(k, r * epw + 2) : 0.0;
          e3 = ((r * epw + 3) < hd) ? kf_val(k, r * epw + 3) : 0.0;
          poke32(FK_BASE + f * FSTRIDE + r * 64 + k * 4,
                 fmt_word(f, e0, e1, e2, e3));
        end
        for (int unsigned q = 0; q < NQ; q++) begin
          e0 = ((r * epw + 0) < hd) ? qf_val(q, r * epw + 0) : 0.0;
          e1 = ((r * epw + 1) < hd) ? qf_val(q, r * epw + 1) : 0.0;
          e2 = ((r * epw + 2) < hd) ? qf_val(q, r * epw + 2) : 0.0;
          e3 = ((r * epw + 3) < hd) ? qf_val(q, r * epw + 3) : 0.0;
          poke32(FQ_BASE + f * FSTRIDE + r * 64 + q * 4,
                 fmt_word(f, e0, e1, e2, e3));
        end
      end
    end

    // The descriptors. A0 and B1 move with the chunk; B0 never changes. There is no
    // descriptor for the A1 panel: the probability block reaches it through the
    // VRF -> operand bypass, not through the copy engine.
    for (int unsigned p = 0; p < nch; p++) begin
      for (int unsigned b = 0; b < nkb; b++)
        make_desc(DESC_A0 + (p * nkb + b) * 64,
                  64'(K_BASE + p * CHUNK_STR + b * KMAX * 64), PAN_A0, 3'd0);
      for (int unsigned t = 0; t < nvt; t++)
        make_desc(db1(p, t), 64'(V_BASE + p * V_STR + t * 32'h200), PAN_B1, 3'd3);
    end
    for (int unsigned b = 0; b < nkb; b++)
      make_desc(DESC_B0 + b * 64, 64'(Q_BASE + b * KMAX * 64), PAN_B0, 3'd1);

    // The format phase's descriptors: one A (the keys) and one B (the queries) per
    // (format, K block).  The element width is the format's own, and the row stays
    // 32 bytes - eight words of the panel - in every format.
    for (int unsigned f = 0; f < FMT_N; f++) begin
      int unsigned nkb_f;
      logic [15:0] cols;
      logic [2:0]  elem;
      nkb_f = fmt_nkb(f);
      case (f)
        FMT_TF32: begin cols = 16'd8;  elem = 3'd2; end
        FMT_BF16: begin cols = 16'd16; elem = 3'd1; end
        FMT_FP16: begin cols = 16'd16; elem = 3'd1; end
        default:  begin cols = 16'd32; elem = 3'd0; end
      endcase
      for (int unsigned b = 0; b < nkb_f; b++) begin
        make_desc_fmt(fd_a0(f, b), 64'(FK_BASE + f * FSTRIDE + b * KMAX * 64),
                      PAN_A0, 3'd0, cols, elem);
        make_desc_fmt(fd_b0(f, b), 64'(FQ_BASE + f * FSTRIDE + b * KMAX * 64),
                      PAN_B0, 3'd1, cols, elem);
      end
    end

    // The guards: every output tile's block and the words around them.
    for (int unsigned w = 0; w < ((nvt * 32'h200 + 32'h100) / 8) + 1; w++)
      poke64(OUT_BASE + w * 8, 64'hDEAD_BEEF_DEAD_BEEF);
    for (int unsigned w = 0; w < ((nvt * 32'h200 + 32'h100) / 8) + 1; w++)
      poke64(OUT2_BASE + w * 8, 64'hDEAD_BEEF_DEAD_BEEF);
    poke64(GUARD_BASE, 64'hDEAD_BEEF_DEAD_BEEF);

    build_reference(1'b0);

    // ---------------------------------------------------------------- reset
    rst_n = 1'b0;
    repeat (8) @(negedge clk);
    rst_n = 1'b1;
    repeat (4) @(negedge clk);

    fc0 = fault_cnt;

    check("T4 the core is idle after reset", empty && !busy && (viq_count == 0));

    // ---------------------------------------------------------------- the format phase
    // With +FMT=1 the bench measures the score pass in each of the four input
    // formats instead of running the kernel.  It runs on its own because it needs
    // accumulator ids whose homes are still zero, and a home that has held a tile
    // cannot be zeroed again: the zeroed acquire is not reachable through the
    // instruction encoding.
    if (fmt_mode != 0) begin
      build_format_reference();
      run_format_phase();
      compare_format_scores();
      check("T4 the format phase produced four score tiles", fmt_tiles == FMT_N);
      check("T4 no format produced a non-finite score",
            (fmt_nf[0] + fmt_nf[1] + fmt_nf[2] + fmt_nf[3]) == 0);
      check("T4 the eight-bit path's error is far above the ten-bit path's",
            fmt_err_max[FMT_FP8] > 8.0 * fmt_err_max[FMT_TF32]);
      check("T4 the eight-bit mantissa path is worse than the ten-bit one",
            fmt_err_max[FMT_BF16] > fmt_err_max[FMT_TF32]);
      check("T4 the sixteen-bit path is at least as good as the eight-bit mantissa one",
            fmt_err_max[FMT_FP16] <= fmt_err_max[FMT_BF16]);
      check("T4 every format stayed inside a quarter of the score's scale",
            fmt_err_max[FMT_FP8] < 0.25 * fmt_ref_absmax);
      check("T4 the format phase ran without a fault", fault_cnt == fc0);
      check("T4 every instruction was accepted", issue_timeouts == 0);
      $display("  T4: format phase, the reference's largest score = %0.4f",
               fmt_ref_absmax);
      for (int unsigned f = 0; f < FMT_N; f++)
        $display("  T4: format %0s: max |score error| = %0.3e, RMS = %0.3e, relative = %0.3e",
                 fmt_name(f), fmt_err_max[f], fmt_err_rms[f],
                 fmt_err_max[f] / fmt_ref_absmax);
      $display("  T4: %0d checks, %0d errors", checks, errors);
      if (errors != 0) $fatal(1, "tb_sxrv_mx_attn: %0d failure(s)", errors);
      $finish;
    end

    // ---------------------------------------------------------------- the setup
    setup_phase(0);

    check("T4 the setup ran without a fault", fault_cnt == fc0);

    // ---------------------------------------------------------------- vrgather.vv proof
    // Directed check before anything relies on it: with data[i] = i, a vector-index gather
    // must return index[i] itself for all 32 elements. Each of the three index patterns the
    // kernel will use is exercised.
    issue(enc_vop(6'h14, sxrv_pkg::F3_OPMVV, R_MAX0, 5'd0, 5'd17),
          64'd0, 64'd32, VTYPE32);
    issue(enc_vop(F6_VRGATHER_VV, sxrv_pkg::F3_OPIVV, R_T0, R_MAX0, R_IDX_PROB),
          64'd0, 64'd32, VTYPE32);
    issue(enc_vop(F6_VRGATHER_VV, sxrv_pkg::F3_OPIVV, R_T1, R_MAX0, R_IDX_O0),
          64'd0, 64'd32, VTYPE32);
    issue(enc_vop(F6_VRGATHER_VV, sxrv_pkg::F3_OPIVV, R_T2, R_MAX0, R_IDX_O1),
          64'd0, 64'd32, VTYPE32);
    issue(enc_vst32(R_T0, 5'd0), 64'(DIAG_BASE), 64'd32, VTYPE32);
    issue(enc_vst32(R_T1, 5'd0), 64'(DIAG_BASE + 32'h80), 64'd32, VTYPE32);
    issue(enc_vst32(R_T2, 5'd0), 64'(DIAG_BASE + 32'h100), 64'd32, VTYPE32);
    do_fence();
    wait_idle(200000);
    gather_ok = 1'b1;
    for (int unsigned i = 0; i < 32; i++) begin
      pk32(DIAG_BASE + i * 4, gotv);
      if (gotv[31:0] !== 32'(i % 8)) gather_ok = 1'b0;
      pk32(DIAG_BASE + 32'h80 + i * 4, gotv);
      if (gotv[31:0] !== 32'(i / 8)) gather_ok = 1'b0;
      pk32(DIAG_BASE + 32'h100 + i * 4, gotv);
      if (gotv[31:0] !== 32'(4 + i / 8)) gather_ok = 1'b0;
    end
    check("T4 vrgather.vv with a vector index register works for SEW 32 and 32 elements",
          gather_ok);

    // ---------------------------------------------------------------- the plain run
    // The whole key range: every key is part of every query's attention.
    run_phase(0);

    // ---------------------------------------------------------------- the checks
    compare_scores(0);
    compare_pt(0);
    compare_l(0);
    compare_out(0);
    compare_guards(0);
    selftest_nonfinite(selftest_ok);
    negative_control(neg_ok);
    // ---------------------------------------------------------------- the plain-run checks
    check("T4 the score tile is the exact integer reference", bad_score[0] == 0);
    check("T4 the P block matches the reference exponentials", bad_pt[0] == 0);
    check("T4 the running sum matches the reference denominator", bad_l[0] == 0);
    check("T4 every query has a denominator of at least 1", bad_l_min[0] == 0);
    check("T4 the normalized output matches the online-Softmax reference", bad_out[0] == 0);
    check("T4 the output guards were not written", bad_guard[0] == 0);
    check("T4 the whole program ran without a fault", fault_cnt == fc0);
    check("T4 every instruction was accepted", issue_timeouts == 0);
    check("T4 the panel frontend aborted nothing",
          dut.i_backend.mx_feed_aborts == 32'd0);
    check("T4 the copy engine and the matrix unit overlapped",
          dma_mxu_overlap_q > 0);
    check("T4 the bridge moved bytes",
          perf_bridge_bytes > 32'd0);
    check("T4 the reference needed a rescale in later chunks",
          ref_rescales > 0);
    check("T4 the non-finite detector fires on a poisoned scratch NaN and Inf",
          selftest_ok);
    check("T4 no non-finite value reached any result",
          (nf_score[0] == 0) && (nf_pt[0] == 0) &&
          (nf_l[0] == 0) && (nf_out[0] == 0));
    check("T4 the injected chunk maxima have a wide per-query spread",
          (ref_spread[1] > 150.0) && (ref_spread[2] > 300.0));
    check("T4 the shared-maximum negative control is degenerate for the low query",
          neg_ok);
    check("T4 the probability block never travelled through memory",
          (axi_rd_watch_q == 0) && (axi_wr_watch_q == 0));
    check("T4 the AXI monitor was live while the probability block stayed off the bus",
          (axi_wr_all_q > 0) && (axi_rd_all_q > 0));
    check("T4 all four engines were busy during the run",
          (util_dma_q > 0) && (util_mxu_q > 0) && (util_sfu_q > 0) && (util_rvv_q > 0));
    check("T4 the vector unit overlapped the matrix unit", util_pair_q[UT_MR] > 0);
    check("T4 the vector unit overlapped the SFU", util_pair_q[UT_SR] > 0);
    // The copy engine and the vector unit do *not* overlap in this program, and that is
    // a scheduling fact rather than an accident: the panel fetch runs while the program
    // waits for the panel to be READY, and the wait is exactly the window in which the
    // vector unit has nothing to do.  The two engines that do share the machine with the
    // vector unit are the matrix unit and the SFU.

    // ---------------------------------------------------------------- the causal run
    // The same kernel over the same data, with the causal mask: a score whose key is
    // beyond the query's own position is replaced by -inf before the maximum, the
    // exponentials and the sum. The mask is built by the hardware (a comparison into v0
    // and a masked move), not by the data, so this is a test of the mask path as much as
    // of the attention.
    build_reference(1'b1);
    setup_phase(1);
    run_phase(1);

    compare_scores(1);
    compare_pt(1);
    compare_l(1);
    compare_out(1);
    compare_guards(1);

    check("T4 the causal score tile is -inf exactly where the mask says",
          bad_score[1] == 0);
    check("T4 the causal probability block matches the reference exponentials",
          bad_pt[1] == 0);
    check("T4 the causal running sum matches the reference denominator",
          bad_l[1] == 0);
    check("T4 every causal query has a denominator of at least 1",
          bad_l_min[1] == 0);
    check("T4 the causal output matches the online-Softmax reference",
          bad_out[1] == 0);
    check("T4 the causal output guards were not written", bad_guard[1] == 0);
    check("T4 no non-finite value reached the causal results",
          (nf_score[1] == 0) && (nf_pt[1] == 0) &&
          (nf_l[1] == 0) && (nf_out[1] == 0));
    check("T4 the causal run did not fault", fault_cnt == fc0);

    // The mask must have changed the answer: the two runs see the same data, and the only
    // difference between them is the mask. Without this the causal run could be a copy of
    // the plain one and every other causal check would still pass.
    causal_differs = 0;
    for (int unsigned q = 0; q < NQ; q++)
      for (int unsigned dv = 0; dv < ndv; dv++) begin
        pk32(OUT_BASE + (dv / VTILE) * 32'h200 + q * 64 + (dv % VTILE) * 4, gotv);
        pk32(OUT2_BASE + (dv / VTILE) * 32'h200 + q * 64 + (dv % VTILE) * 4, gotw);
        if (gotv[31:0] !== gotw[31:0]) causal_differs++;
      end
    check("T4 the causal mask changed the output", causal_differs > 0);
    check("T4 the plain run has no masked score", masked_seen[0] == 0);
    check("T4 the causal run masked exactly the scores beyond each query",
          masked_seen[1] == (NQ * (NQ - 1) / 2));
    check("T4 the panel frontend committed one panel pair per K block and value tile",
          dut.i_backend.mx_feed_commits ==
            32'(2 * nch * (nbatches * 2 * nkb + 2 * nvt)));

    $display("  T4: cycles=%0d, dma_busy=%0d, mxu_busy=%0d, overlap=%0d, bridge_bytes=%0d, commits=%0d",
             cyc, dma_busy_cycles_q, mxu_busy_cycles_q, dma_mxu_overlap_q,
             perf_bridge_bytes, dut.i_backend.mx_feed_commits);
    $display("  T4: engine busy cycles: dma=%0d mxu=%0d sfu=%0d rvv=%0d",
             util_dma_q, util_mxu_q, util_sfu_q, util_rvv_q);
    $display("  T4: pairwise overlap cycles: dma*mxu=%0d dma*sfu=%0d dma*rvv=%0d mxu*sfu=%0d mxu*rvv=%0d sfu*rvv=%0d, all four=%0d",
             util_pair_q[UT_DM], util_pair_q[UT_DS], util_pair_q[UT_DR],
             util_pair_q[UT_MS], util_pair_q[UT_MR], util_pair_q[UT_SR], util_all_q);
    $display("  T4: max |P error| = %0.3e, max |output error| = %0.3e",
             max_err_pt[0], max_err_out[0]);
    $display("  T4: causal max |P error| = %0.3e, max |output error| = %0.3e",
             max_err_pt[1], max_err_out[1]);
    $display("  T4: attribution: rvv_active_elem=%0d rvv_issued_granules=%0d rvv_masked_elem=%0d rvv_tail_cycles=%0d",
             perf_compute, perf_issued_granules, perf_masked_elem, perf_tail_cycles);
    $display("  T4: attribution: reduce_cycles=%0d perm_cycles=%0d vrf_bank_stall=%0d viq_raw_stall=%0d",
             perf_reduce_cycles, perf_perm_cycles, perf_stall, perf_viq_raw_stall);
    $display("  T4: attribution: sfu_wait_cycles=%0d mxu_wait_rvv=%0d",
             perf_sfu_wait_cycles, perf_mxu_wait_rvv);
    $display("  T4: attribution: seg_reduce_cycles=%0d seg_broadcast_cycles=%0d layout_gather_cycles=%0d layout_slide_cycles=%0d",
             perf_seg_reduce_cycles, perf_seg_broadcast_cycles,
             perf_layout_gather_cycles, perf_layout_slide_cycles);
    $display("  T4: attribution: old_vd_fetch_cycles=%0d perm_source_wait=%0d perm_writeback_wait=%0d",
             perf_old_vd_fetch_cycles, perf_perm_source_wait, perf_perm_writeback_wait);
    $display("  T4: tilemap: publish=%0d rollback=%0d evict=%0d reload=%0d recall=%0d alloc_stall=%0d",
             dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.perf_publish_o,
             dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.perf_rollback_o,
             dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.perf_evict_o,
             dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.perf_reload_o,
             dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.perf_recall_o,
             dut.i_backend.gen_reserved[1].gen_mxu.u_mxu.i_tilemap.perf_alloc_stall_o);
    $display("  T4: per-query chunk-max spread = %0.1f, %0.1f, %0.1f",
             ref_spread[0], ref_spread[1], ref_spread[2]);
    $display("  T4: the sequence is %0d keys in %0d chunks of %0d", nkey, nch, NCHUNK);
    $display("  T4: geometry: nvt=%0d ndv=%0d batch=%0d nbatches=%0d NQ=%0d hd=%0d",
             nvt, ndv, batch_size, nbatches, NQ, hd);
    $display("  T4: AXI beats read=%0d write=%0d, in the P/panel region read=%0d write=%0d",
             axi_rd_all_q, axi_wr_all_q, axi_rd_watch_q, axi_wr_watch_q);
    $display("  T4: %0d checks, %0d errors", checks, errors);

    if (errors != 0) $fatal(1, "tb_sxrv_mx_attn: %0d failure(s)", errors);
    $finish;
  end

endmodule

`endif
