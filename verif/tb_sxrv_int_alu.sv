// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Bench for sxrv_int_alu: the integer ALU that must compute 8-, 16-, 32- and 64-bit
// elements in the same 64-bit granule, each element independent of its neighbours.
//
// The checks are the properties that a plausible implementation gets wrong: a carry or
// borrow crossing an element boundary, a shift amount taken once for the whole granule
// instead of per element, an unmasked shift amount, an arithmetic shift that loses the
// sign at a narrow width, the vrsub operand order, and the low half of the multiply.
// The exhaustive 8-bit add is one check over all 65 536 operand pairs on all eight byte
// lanes; the random cross-check runs every operation at 16 and 32 bits against a plain
// per-element reference computed in this bench.
//
// `elem_bits_i` is the 3-bit RVV vsew code (the same encoding as sxrv_pkg's VSEW_*):
// a 3-bit port cannot hold the literal widths 8/16/32/64, so the bench drives codes.

`timescale 1ns/1ps

module tb_sxrv_int_alu;

  localparam logic [2:0] EW8  = 3'b000;
  localparam logic [2:0] EW16 = 3'b001;
  localparam logic [2:0] EW32 = 3'b010;
  localparam logic [2:0] EW64 = 3'b011;

  int checks = 0;
  int errors = 0;
  int unsigned vectors = 0;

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
  logic [63:0]         a, b;
  logic [2:0]          ew;
  sxrv_int_pkg::alu_func_e fn;
  logic                sgn;
  logic [63:0]         acc;
  logic [1:0]          vxrm;
  logic [63:0]         result;
  // The compare group's result: one bit per element slot. It comes out on its own port
  // and is checked against a per-element reference of its own.
  logic [7:0]          mask;
  logic [7:0]          sat;

  sxrv_int_alu dut (
      .a_i         (a),
      .b_i         (b),
      .elem_bits_i (ew),
      .func_i      (fn),
      .signed_i    (sgn),
      .acc_i       (acc),
      .vxrm_i      (vxrm),
      .result_o    (result),
      .sat_o       (sat),
      .mask_o      (mask)
  );

  // Combinational DUT: settle, then sample. Every drive is one vector.
  task automatic do_alu(input logic [63:0] av, input logic [63:0] bv,
                        input logic [2:0] code, input sxrv_int_pkg::alu_func_e f,
                        input logic s, input logic [63:0] accv = 64'd0,
                        input logic [1:0] rmv = 2'b00);
    a = av;
    b = bv;
    ew = code;
    fn = f;
    sgn = s;
    acc = accv;
    vxrm = rmv;
`ifdef VERILATOR_TIMING
    // Let the combinational DUT settle before sampling. The guard is only so a
    // lint-only pass without --timing does not reject the delay control.
    #1;
`endif
    vectors++;
  endtask

  function automatic sxrv_int_pkg::alu_func_e func_at(input int unsigned idx);
    case (idx)
      0:  func_at = sxrv_int_pkg::AF_ADD;
      1:  func_at = sxrv_int_pkg::AF_SUB;
      2:  func_at = sxrv_int_pkg::AF_RSUB;
      3:  func_at = sxrv_int_pkg::AF_AND;
      4:  func_at = sxrv_int_pkg::AF_OR;
      5:  func_at = sxrv_int_pkg::AF_XOR;
      6:  func_at = sxrv_int_pkg::AF_SLL;
      7:  func_at = sxrv_int_pkg::AF_SRL;
      8:  func_at = sxrv_int_pkg::AF_SRA;
      9:  func_at = sxrv_int_pkg::AF_MIN;
      10: func_at = sxrv_int_pkg::AF_MAX;
      11: func_at = sxrv_int_pkg::AF_MUL;
      default: func_at = sxrv_int_pkg::AF_MOVE;
    endcase
  endfunction

  // The six comparisons, in the order the checks use them.
  function automatic sxrv_int_pkg::alu_func_e cmp_at(input int unsigned idx);
    case (idx)
      0:  cmp_at = sxrv_int_pkg::AF_MSEQ;
      1:  cmp_at = sxrv_int_pkg::AF_MSNE;
      2:  cmp_at = sxrv_int_pkg::AF_MSLT;
      3:  cmp_at = sxrv_int_pkg::AF_MSLTU;
      4:  cmp_at = sxrv_int_pkg::AF_MSLE;
      default: cmp_at = sxrv_int_pkg::AF_MSLEU;
    endcase
  endfunction

  function automatic string func_name(input sxrv_int_pkg::alu_func_e f);
    case (f)
      sxrv_int_pkg::AF_ADD:  func_name = "add";
      sxrv_int_pkg::AF_SUB:  func_name = "sub";
      sxrv_int_pkg::AF_RSUB: func_name = "rsub";
      sxrv_int_pkg::AF_AND:  func_name = "and";
      sxrv_int_pkg::AF_OR:   func_name = "or";
      sxrv_int_pkg::AF_XOR:  func_name = "xor";
      sxrv_int_pkg::AF_SLL:  func_name = "sll";
      sxrv_int_pkg::AF_SRL:  func_name = "srl";
      sxrv_int_pkg::AF_SRA:  func_name = "sra";
      sxrv_int_pkg::AF_MIN:  func_name = "min";
      sxrv_int_pkg::AF_MAX:  func_name = "max";
      sxrv_int_pkg::AF_MUL:  func_name = "mul";
      sxrv_int_pkg::AF_MOVE: func_name = "move";
      sxrv_int_pkg::AF_MSEQ:  func_name = "mseq";
      sxrv_int_pkg::AF_MSNE:  func_name = "msne";
      sxrv_int_pkg::AF_MSLT:  func_name = "mslt";
      sxrv_int_pkg::AF_MSLTU: func_name = "msltu";
      sxrv_int_pkg::AF_MSLE:  func_name = "msle";
      sxrv_int_pkg::AF_MSLEU: func_name = "msleu";
      sxrv_int_pkg::AF_VSADDU: func_name = "vsaddu";
      sxrv_int_pkg::AF_VSADD:  func_name = "vsadd";
      sxrv_int_pkg::AF_VSSUBU: func_name = "vssubu";
      sxrv_int_pkg::AF_VSSUB:  func_name = "vssub";
      sxrv_int_pkg::AF_AADDU:  func_name = "vaaddu";
      sxrv_int_pkg::AF_AADD:   func_name = "vaadd";
      sxrv_int_pkg::AF_ASUBU:  func_name = "vasubu";
      sxrv_int_pkg::AF_ASUB:   func_name = "vasub";
      sxrv_int_pkg::AF_SSRL:   func_name = "vssrl";
      sxrv_int_pkg::AF_SSRA:   func_name = "vssra";
      sxrv_int_pkg::AF_SMUL:   func_name = "vsmul";
      sxrv_int_pkg::AF_MULHU:  func_name = "vmulhu";
      sxrv_int_pkg::AF_MULH:   func_name = "vmulh";
      sxrv_int_pkg::AF_MULHSU: func_name = "vmulhsu";
      sxrv_int_pkg::AF_MACC:   func_name = "vmacc";
      sxrv_int_pkg::AF_NMSAC:  func_name = "vnmsac";
      sxrv_int_pkg::AF_MADD:   func_name = "vmadd";
      sxrv_int_pkg::AF_NMSUB:  func_name = "vnmsub";
      default:           func_name = "other";
    endcase
  endfunction

  // The reference: a plain loop over the elements of the granule, with no packed trick
  // shared with the RTL. Used only for the random cross-checks.
  function automatic logic [63:0] ref_alu(
      input logic [63:0]         av,
      input logic [63:0]         bv,
      input int unsigned         ebits,
      input sxrv_int_pkg::alu_func_e f,
      input logic                s);
    logic [63:0]         res;
    logic [63:0]         emask;
    logic [63:0]         ea, eb, er, ea_ext, eb_ext;
    logic signed [63:0]  sa, sb;
    logic [6:0]          sh;
    int unsigned         n, i;
    begin
      n = 64 / ebits;
      emask = (ebits == 64) ? 64'hFFFF_FFFF_FFFF_FFFF
                            : ((64'd1 << ebits) - 64'd1);
      res = 64'd0;
      for (i = 0; i < 8; i++) begin
        if (i < n) begin
          ea = (av >> (i * ebits)) & emask;
          eb = (bv >> (i * ebits)) & emask;
          ea_ext = ea[ebits-1] ? (ea | ~emask) : ea;
          eb_ext = eb[ebits-1] ? (eb | ~emask) : eb;
          sa = $signed(ea_ext);
          sb = $signed(eb_ext);
          sh = 7'(eb & (64'(ebits) - 64'd1));   // amount masked to log2(SEW) bits
          er = 64'd0;
          case (f)
            sxrv_int_pkg::AF_ADD:  er = (ea + eb) & emask;
            sxrv_int_pkg::AF_SUB:  er = (ea - eb) & emask;
            sxrv_int_pkg::AF_RSUB: er = (eb - ea) & emask;
            sxrv_int_pkg::AF_AND:  er = (ea & eb) & emask;
            sxrv_int_pkg::AF_OR:   er = (ea | eb) & emask;
            sxrv_int_pkg::AF_XOR:  er = (ea ^ eb) & emask;
            sxrv_int_pkg::AF_SLL:  er = (ea << sh) & emask;
            sxrv_int_pkg::AF_SRL:  er = (ea >> sh) & emask;
            sxrv_int_pkg::AF_SRA:  er = 64'($signed(ea_ext) >>> sh) & emask;
            sxrv_int_pkg::AF_MIN:  er = (s ? (sa < sb) : (ea < eb)) ? ea : eb;
            sxrv_int_pkg::AF_MAX:  er = (s ? (sa > sb) : (ea > eb)) ? ea : eb;
            sxrv_int_pkg::AF_MUL:  er = (ea * eb) & emask;
            sxrv_int_pkg::AF_MOVE: er = eb;
            default:           er = ea;
          endcase
          res = res | ((er & emask) << (i * ebits));
        end
      end
      ref_alu = res;
    end
  endfunction

  // The predicate reference: one element's comparison, written as a plain comparison of the
  // two element values. The comparison is vs2 against vs1, so "less" means the *first*
  // operand is the smaller one - and the two orderings are separate references, because
  // the signed and the unsigned comparison of the same bit patterns differ.
  function automatic bit ref_pred(
      input logic [63:0]         av,
      input logic [63:0]         bv,
      input int unsigned         ebits,
      input sxrv_int_pkg::alu_func_e f);
    logic [63:0]         emask, ea, eb, ea_ext, eb_ext;
    logic signed [63:0]  sa, sb;
    begin
      emask = (ebits == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << ebits) - 64'd1);
      ea    = av & emask;
      eb    = bv & emask;
      ea_ext = ea[ebits-1] ? (ea | ~emask) : ea;
      eb_ext = eb[ebits-1] ? (eb | ~emask) : eb;
      sa = $signed(ea_ext);
      sb = $signed(eb_ext);
      case (f)
        sxrv_int_pkg::AF_MSEQ:  ref_pred = (ea == eb);
        sxrv_int_pkg::AF_MSNE:  ref_pred = (ea != eb);
        sxrv_int_pkg::AF_MSLT:  ref_pred = (sa < sb);
        sxrv_int_pkg::AF_MSLTU: ref_pred = (ea < eb);
        sxrv_int_pkg::AF_MSLE:  ref_pred = (sa <= sb);
        sxrv_int_pkg::AF_MSLEU: ref_pred = (ea <= eb);
        default:                ref_pred = 1'b0;
      endcase
    end
  endfunction

  function automatic logic fx_inc_ref(input logic g, input logic st,
                                      input logic lsb, input logic [1:0] rm);
    begin
      case (rm)
        2'b00:   fx_inc_ref = g;
        2'b01:   fx_inc_ref = g && (st || lsb);
        2'b10:   fx_inc_ref = 1'b0;
        default: fx_inc_ref = !lsb && (g || st);
      endcase
    end
  endfunction

  // Reference for the I3/I4 fixed-point and multiply functions: returns
  // {sat[7:0], result[63:0]}.
  function automatic logic [71:0] ref_fixed(
      input logic [63:0] av, input logic [63:0] bv, input logic [63:0] accv,
      input int unsigned ebits, input sxrv_int_pkg::alu_func_e f,
      input logic [1:0] rm);
    logic [63:0] mask, ea, eb, ec, ea_ext, eb_ext, er;
    logic [63:0] res;
    logic [7:0]  satv;
    logic [6:0]  sh;
    logic        is_signed;
    logic [64:0] sum65, diff65, sh65, rounded65;
    logic signed [64:0] ssum, sdiff, smax, smin, sval, srounded;
    logic signed [127:0] prod, p128a, p128b;
    logic [127:0] prodbits, sticky_mask128;
    logic [7:0]  n;
    logic        g, st, lsb, inc, ov;
    int unsigned i;
    begin
      n = 64 / ebits;
      mask = (ebits == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << ebits) - 64'd1);
      res = '0; satv = '0;
      for (i = 0; i < 8; i++) begin
        if (i < n) begin
          ea = (av >> (i * ebits)) & mask;
          eb = (bv >> (i * ebits)) & mask;
          ec = (accv >> (i * ebits)) & mask;
          ea_ext = ea[ebits-1] ? (ea | ~mask) : ea;
          eb_ext = eb[ebits-1] ? (eb | ~mask) : eb;
          er = 64'd0; ov = 1'b0;
          smax = $signed((65'd1 << (ebits - 1)) - 65'd1);
          smin = -$signed(65'd1 << (ebits - 1));
          case (f)
            sxrv_int_pkg::AF_VSADDU: begin
              sum65 = {1'b0, ea} + {1'b0, eb};
              if (sum65 > {1'b0, mask}) begin er = mask; ov = 1'b1; end
              else er = sum65[63:0] & mask;
            end
            sxrv_int_pkg::AF_VSADD: begin
              ssum = $signed({{1{ea[ebits-1]}}, ea_ext}) + $signed({{1{eb[ebits-1]}}, eb_ext});
              if (ssum > smax) begin er = 64'(smax) & mask; ov = 1'b1; end
              else if (ssum < smin) begin er = 64'(smin) & mask; ov = 1'b1; end
              else er = 64'(ssum) & mask;
            end
            sxrv_int_pkg::AF_VSSUBU: begin
              if (ea < eb) begin er = 64'd0; ov = 1'b1; end
              else er = (ea - eb) & mask;
            end
            sxrv_int_pkg::AF_VSSUB: begin
              sdiff = $signed({{1{ea[ebits-1]}}, ea_ext}) - $signed({{1{eb[ebits-1]}}, eb_ext});
              if (sdiff > smax) begin er = 64'(smax) & mask; ov = 1'b1; end
              else if (sdiff < smin) begin er = 64'(smin) & mask; ov = 1'b1; end
              else er = 64'(sdiff) & mask;
            end
            sxrv_int_pkg::AF_AADDU,
            sxrv_int_pkg::AF_ASUBU: begin
              if (f == sxrv_int_pkg::AF_AADDU) sum65 = {1'b0, ea} + {1'b0, eb};
              else                             sum65 = {1'b0, ea} - {1'b0, eb};
              g = sum65[0]; lsb = sum65[1];
              inc = fx_inc_ref(g, 1'b0, lsb, rm);
              rounded65 = (sum65 >> 1) + {64'd0, inc};
              er = rounded65[63:0] & mask;
            end
            sxrv_int_pkg::AF_AADD,
            sxrv_int_pkg::AF_ASUB: begin
              if (f == sxrv_int_pkg::AF_AADD)
                ssum = $signed({{1{ea[ebits-1]}}, ea_ext}) + $signed({{1{eb[ebits-1]}}, eb_ext});
              else
                ssum = $signed({{1{ea[ebits-1]}}, ea_ext}) - $signed({{1{eb[ebits-1]}}, eb_ext});
              g = ssum[0]; lsb = ssum[1];
              inc = fx_inc_ref(g, 1'b0, lsb, rm);
              srounded = ($signed(ssum) >>> 1) + $signed({64'd0, inc});
              er = 64'(srounded) & mask;
            end
            sxrv_int_pkg::AF_SSRL,
            sxrv_int_pkg::AF_SSRA: begin
              sh = 7'(eb & (64'(ebits) - 64'd1));
              if (sh == 0) begin
                er = ea;
              end else begin
                g = ea[sh-1];
                st = |(ea & ((64'd1 << (sh-1)) - 64'd1));
                if (f == sxrv_int_pkg::AF_SSRL) sum65 = {1'b0, (ea >> sh)};
                else sum65 = {1'b0, 64'($signed(ea_ext) >>> sh)};
                lsb = sum65[0];
                inc = fx_inc_ref(g, st, lsb, rm);
                er = (sum65[63:0] + {63'd0, inc}) & mask;
              end
            end
            sxrv_int_pkg::AF_SMUL: begin
              p128a = {{64{ea_ext[63]}}, ea_ext};
              p128b = {{64{eb_ext[63]}}, eb_ext};
              prod = p128a * p128b;
              prodbits = prod;
              g = prodbits[ebits-2];
              sticky_mask128 = (128'd1 << (ebits-2)) - 128'd1;
              st = |(prodbits & sticky_mask128);
              lsb = prodbits[ebits-1];
              inc = fx_inc_ref(g, st, lsb, rm);
              sval = $signed(prod >>> (ebits - 1));
              sval = sval + $signed({64'd0, inc});
              if (sval > smax) begin er = 64'(smax) & mask; ov = 1'b1; end
              else if (sval < smin) begin er = 64'(smin) & mask; ov = 1'b1; end
              else er = 64'(sval) & mask;
            end
            sxrv_int_pkg::AF_MUL: er = (ea * eb) & mask;
            sxrv_int_pkg::AF_MULHU: begin
              p128a = {{64{1'b0}}, ea};
              p128b = {{64{1'b0}}, eb};
              prod = p128a * p128b;
              prodbits = prod;
              er = (prodbits >> ebits) & mask;
            end
            sxrv_int_pkg::AF_MULH: begin
              p128a = {{64{ea_ext[63]}}, ea_ext};
              p128b = {{64{eb_ext[63]}}, eb_ext};
              prod = p128a * p128b;
              prodbits = prod;
              er = (prodbits >> ebits) & mask;
            end
            sxrv_int_pkg::AF_MULHSU: begin
              p128a = {{64{ea_ext[63]}}, ea_ext};
              p128b = {{64{1'b0}}, eb};
              prod = p128a * p128b;
              prodbits = prod;
              er = (prodbits >> ebits) & mask;
            end
            sxrv_int_pkg::AF_MACC: er = (ec + ((ea * eb) & mask)) & mask;
            sxrv_int_pkg::AF_NMSAC: er = (ec - ((ea * eb) & mask)) & mask;
            sxrv_int_pkg::AF_MADD: er = (ea + ((ec * eb) & mask)) & mask;
            sxrv_int_pkg::AF_NMSUB: er = (ea - ((ec * eb) & mask)) & mask;
            default: er = ea;
          endcase
          res = res | ((er & mask) << (i * ebits));
          satv[i] = ov;
        end
      end
      ref_fixed = {satv, res};
    end
  endfunction

  // ---------------------------------------------------------------------------
  // Run
  // ---------------------------------------------------------------------------
  initial begin
    int unsigned  bad;
    logic [63:0]  aa, bb, expv;
    logic [7:0]   xa, xb;
    int unsigned  ebits, n, opi, vi, l;
    logic [2:0]   code;
    logic [63:0]  emask, got_lane, exp_lane;
    sxrv_int_pkg::alu_func_e f;

    a = 64'd0;
    b = 64'd0;
    acc = 64'd0;
    vxrm = 2'b00;
    ew = EW64;
    fn = sxrv_int_pkg::AF_ADD;
    sgn = 1'b0;

    // ------------------------------------------------------------- 1. exhaustive 8-bit add
    // Every pair of byte values, on all eight byte lanes with lane-dependent operands so
    // a carry across a lane boundary cannot hide behind equal neighbouring elements.
    ew = EW8;
    fn = sxrv_int_pkg::AF_ADD;
    sgn = 1'b0;
    bad = 0;
    for (int unsigned x = 0; x < 256; x++) begin
      for (int unsigned y = 0; y < 256; y++) begin
        for (l = 0; l < 8; l++) begin
          xa = 8'(x + l * 17);
          xb = 8'(y + l * 29);
          aa[l*8 +: 8] = xa;
          bb[l*8 +: 8] = xb;
          expv[l*8 +: 8] = 8'(xa + xb);
        end
        do_alu(aa, bb, EW8, sxrv_int_pkg::AF_ADD, 1'b0);
        if (result != expv) bad++;
      end
    end
    chk("8-bit add: exhaustive 256x256 over all eight byte lanes", bad == 0);

    // ------------------------------------------------------------- 2. 8-bit isolation
    // 0xFF + 0x01 wraps to 0x00 in its byte and must not add 1 to the next byte (0xA7).
    do_alu(64'hA1A2_A3A4_A5A6_A7FF, 64'h0101_0101_0101_0101, EW8,
           sxrv_int_pkg::AF_ADD, 1'b0);
    chk("8-bit add: carry out of one byte does not reach its neighbour",
        result == 64'hA2A3_A4A5_A6A7_A800);
    chk("8-bit add: the neighbouring byte keeps its own sum",
        result[15:8] == 8'hA8);

    // ------------------------------------------------------------- 3. 16-bit isolation
    // 0xFFFF + 1 wraps to 0 in element 0; element 1 is 0x3333 + 1 = 0x3334, not 0x3335.
    do_alu(64'h1111_2222_3333_FFFF, 64'h0001_0001_0001_0001, EW16,
           sxrv_int_pkg::AF_ADD, 1'b0);
    chk("16-bit add: carry out of one halfword does not reach its neighbour",
        result == 64'h1112_2223_3334_0000);
    chk("16-bit add: the neighbouring halfword keeps its own sum",
        result[31:16] == 16'h3334);

    // The same boundary at 32 bits, where the two halves are the original SEW-32 path.
    do_alu(64'h0000_2222_FFFF_FFFF, 64'h0000_0001_0000_0001, EW32,
           sxrv_int_pkg::AF_ADD, 1'b0);
    chk("32-bit add: carry out of the low word does not reach the high word",
        result == 64'h0000_2223_0000_0000);

    // ------------------------------------------------------------- 4. signed vs unsigned min/max
    // -1 vs 1 on the same bit patterns: signed min is -1, unsigned min is 1.
    aa = 64'hFFFF_FFFF_FFFF_FFFF;
    bb = 64'h0101_0101_0101_0101;

    do_alu(aa, bb, EW8, sxrv_int_pkg::AF_MIN, 1'b1);
    chk("min/max: signed min(-1, 1) is -1 at 8 bits", result == 64'hFFFF_FFFF_FFFF_FFFF);
    do_alu(aa, bb, EW8, sxrv_int_pkg::AF_MIN, 1'b0);
    chk("min/max: unsigned min(0xFF, 1) is 1 at 8 bits", result == 64'h0101_0101_0101_0101);
    do_alu(aa, bb, EW8, sxrv_int_pkg::AF_MAX, 1'b1);
    chk("min/max: signed max(-1, 1) is 1 at 8 bits", result == 64'h0101_0101_0101_0101);
    do_alu(aa, bb, EW8, sxrv_int_pkg::AF_MAX, 1'b0);
    chk("min/max: unsigned max(0xFF, 1) is 0xFF at 8 bits",
        result == 64'hFFFF_FFFF_FFFF_FFFF);

    // The same pair at 32 bits checks the per-element signedness does not leak across.
    buf_check32_minmax:
    begin
      logic [63:0] am, bm;
      am = 64'hFFFF_FFFF_0000_0001;   // high element -1, low element 1
      bm = 64'h0000_0001_FFFF_FFFF;   // high element 1,  low element -1
      do_alu(am, bm, EW32, sxrv_int_pkg::AF_MIN, 1'b1);
      chk("min/max: signed min is per 32-bit element",
          result == 64'hFFFF_FFFF_FFFF_FFFF);
      do_alu(am, bm, EW32, sxrv_int_pkg::AF_MIN, 1'b0);
      chk("min/max: unsigned min is per 32-bit element",
          result == 64'h0000_0001_0000_0001);
    end

    // ------------------------------------------------------------- 5. shifts
    // Two (here four) different amounts in one granule at 16 bits: each element shifts by
    // its own element of b, not by one amount for the granule.
    do_alu(64'h0001_0001_0001_0001, 64'h000F_0003_0002_0001, EW16,
           sxrv_int_pkg::AF_SLL, 1'b0);
    chk("shift: the amount is taken per 16-bit element",
        result == 64'h8000_0008_0004_0002);
    chk("shift: the low 16-bit element shifts by its own amount",
        result[15:0] == 16'h0002);
    chk("shift: the next 16-bit element shifts by its own amount",
        result[31:16] == 16'h0004);

    // At 8 bits an amount of 9 masks to 1.
    do_alu(64'h0101_0101_0101_0101, 64'h0909_0909_0909_0909, EW8,
           sxrv_int_pkg::AF_SLL, 1'b0);
    chk("shift: at 8 bits an amount of 9 is masked to 1 (SLL)",
        result == 64'h0202_0202_0202_0202);
    do_alu(64'h8080_8080_8080_8080, 64'h0909_0909_0909_0909, EW8,
           sxrv_int_pkg::AF_SRL, 1'b0);
    chk("shift: at 8 bits an amount of 9 is masked to 1 (SRL)",
        result == 64'h4040_4040_4040_4040);

    // At 64 bits an amount of 64 masks to 0.
    do_alu(64'h0123_4567_89AB_CDEF, 64'h0000_0000_0000_0040, EW64,
           sxrv_int_pkg::AF_SLL, 1'b0);
    chk("shift: at 64 bits an amount of 64 shifts by zero (SLL)",
        result == 64'h0123_4567_89AB_CDEF);
    do_alu(64'h0123_4567_89AB_CDEF, 64'h0000_0000_0000_0040, EW64,
           sxrv_int_pkg::AF_SRL, 1'b0);
    chk("shift: at 64 bits an amount of 64 shifts by zero (SRL)",
        result == 64'h0123_4567_89AB_CDEF);

    // ------------------------------------------------------------- 6. arithmetic right shift sign
    do_alu(64'h8080_8080_8080_8080, 64'h0101_0101_0101_0101, EW8,
           sxrv_int_pkg::AF_SRA, 1'b0);
    chk("sra: sign is kept at 8 bits", result == 64'hC0C0_C0C0_C0C0_C0C0);
    do_alu(64'h8000_8000_8000_8000, 64'h0004_0004_0004_0004, EW16,
           sxrv_int_pkg::AF_SRA, 1'b0);
    chk("sra: sign is kept at 16 bits", result == 64'hF800_F800_F800_F800);
    do_alu(64'h8000_0000_8000_0000, 64'h0000_0004_0000_0004, EW32,
           sxrv_int_pkg::AF_SRA, 1'b0);
    chk("sra: sign is kept at 32 bits", result == 64'hF800_0000_F800_0000);
    do_alu(64'h8000_0000_0000_0000, 64'h0000_0000_0000_0004, EW64,
           sxrv_int_pkg::AF_SRA, 1'b0);
    chk("sra: sign is kept at 64 bits", result == 64'hF800_0000_0000_0000);

    // ------------------------------------------------------------- 7. sub vs rsub order
    // a = 5, b = 3: SUB is a - b = 2, RSUB is b - a = -2.
    do_alu(64'h0000_0000_0000_0005, 64'h0000_0000_0000_0003, EW8,
           sxrv_int_pkg::AF_SUB, 1'b0);
    chk("sub/rsub: AF_SUB is a - b at 8 bits", result == 64'h0000_0000_0000_0002);
    do_alu(64'h0000_0000_0000_0005, 64'h0000_0000_0000_0003, EW8,
           sxrv_int_pkg::AF_RSUB, 1'b0);
    chk("sub/rsub: AF_RSUB is b - a at 8 bits", result == 64'h0000_0000_0000_00FE);
    do_alu(64'h0000_0000_0000_000A, 64'h0000_0000_0000_0003, EW32,
           sxrv_int_pkg::AF_SUB, 1'b0);
    chk("sub/rsub: AF_SUB is a - b at 32 bits", result == 64'h0000_0000_0000_0007);
    do_alu(64'h0000_0000_0000_000A, 64'h0000_0000_0000_0003, EW32,
           sxrv_int_pkg::AF_RSUB, 1'b0);
    chk("sub/rsub: AF_RSUB is b - a at 32 bits",
        result == 64'h0000_0000_FFFF_FFF9);

    // ------------------------------------------------------------- 8. move and mul
    do_alu(64'h1122_3344_5566_7788, 64'hA1B2_C3D4_E5F6_0718, EW8,
           sxrv_int_pkg::AF_MOVE, 1'b0);
    chk("move: copies b at 8 bits", result == 64'hA1B2_C3D4_E5F6_0718);
    do_alu(64'h1122_3344_5566_7788, 64'hA1B2_C3D4_E5F6_0718, EW32,
           sxrv_int_pkg::AF_MOVE, 1'b0);
    chk("move: copies b at 32 bits", result == 64'hA1B2_C3D4_E5F6_0718);

    // 8-bit: 0x35 * 0x47 = 0x0EB3 -> low byte 0xB3; 0x10 * 0x10 = 0x0100 -> 0x00.
    do_alu(64'h0000_0000_0000_1035, 64'h0000_0000_0000_1047, EW8,
           sxrv_int_pkg::AF_MUL, 1'b0);
    chk("mul: keeps the low byte of each product", result == 64'h0000_0000_0000_00B3);
    chk("mul: an 8-bit product does not spill into the next byte",
        result[15:8] == 8'h00);

    // 32-bit: (-1)*(-1) low word = 1, 2*3 = 6; no cross terms between the two elements.
    do_alu(64'h0000_0002_FFFF_FFFF, 64'h0000_0003_FFFF_FFFF, EW32,
           sxrv_int_pkg::AF_MUL, 1'b0);
    chk("mul: keeps the low 32 bits of each product",
        result == 64'h0000_0006_0000_0001);

    // ------------------------------------------------------------- unknown SEW defaults to 64
    do_alu(64'h0000_0000_FFFF_FFFF, 64'h0000_0000_0000_0001, 3'b111,
           sxrv_int_pkg::AF_ADD, 1'b0);
    chk("unknown elem width: behaves as 64 bits rather than producing X",
        result == 64'h0000_0001_0000_0000);

    // ------------------------------------------------------------- 9. the compare group
    // The comparison is vs2 against vs1, so the predicate means "vs2 < vs1". A comparison
    // whose operands are the wrong way round is a silent wrong answer, so it is checked
    // with a pair that is unequal in both directions.
    do_alu(64'h0000_0000_0000_0005, 64'h0000_0000_0000_0003, EW8,
           sxrv_int_pkg::AF_MSLT, 1'b0);
    chk("compare: mslt is vs2 < vs1, not vs1 < vs2", mask == 8'h00);
    do_alu(64'h0000_0000_0000_0003, 64'h0000_0000_0000_0005, EW8,
           sxrv_int_pkg::AF_MSLT, 1'b0);
    // Only the low element differs; the other seven are equal, and equal is not less.
    chk("compare: mslt is vs2 < vs1", mask == 8'h01);

    // Signed against unsigned: -1 against 1 on the same bit patterns. The signedness is
    // the opcode's, not the modifier's, so the signed check is run with the modifier
    // clear - a decode that read the modifier would get this wrong.
    do_alu(64'hFFFF_FFFF_FFFF_FFFF, 64'h0101_0101_0101_0101, EW8,
           sxrv_int_pkg::AF_MSLT, 1'b0);
    chk("compare: mslt is signed even when the signedness modifier is clear",
        mask == 8'hFF);
    do_alu(64'hFFFF_FFFF_FFFF_FFFF, 64'h0101_0101_0101_0101, EW8,
           sxrv_int_pkg::AF_MSLTU, 1'b0);
    chk("compare: msltu is unsigned on the same bit patterns", mask == 8'h00);

    // Equal and not equal.
    do_alu(64'hA5A5_A5A5_A5A5_A5A5, 64'hA5A5_A5A5_A5A5_A5A5, EW8,
           sxrv_int_pkg::AF_MSEQ, 1'b0);
    chk("compare: mseq is true when the elements are equal", mask == 8'hFF);
    do_alu(64'hA5A5_A5A5_A5A5_A5A5, 64'h5A5A_5A5A_5A5A_5A5A, EW8,
           sxrv_int_pkg::AF_MSNE, 1'b0);
    chk("compare: msne is true when the elements differ", mask == 8'hFF);

    // "Less than or equal" is the order or the equality, not a third comparison.
    do_alu(64'h0000_0000_0000_0005, 64'h0000_0000_0000_0005, EW8,
           sxrv_int_pkg::AF_MSLE, 1'b0);
    chk("compare: msle is true when the elements are equal", mask == 8'hFF);
    do_alu(64'h0000_0000_0000_0003, 64'h0000_0000_0000_0005, EW8,
           sxrv_int_pkg::AF_MSLE, 1'b0);
    chk("compare: msle is true when the elements are ordered", mask == 8'hFF);
    do_alu(64'h0000_0000_0000_0005, 64'h0000_0000_0000_0003, EW8,
           sxrv_int_pkg::AF_MSLE, 1'b0);
    // The low element is the other way round; the other seven are equal, and equal is
    // less than or equal.
    chk("compare: msle is false when the elements are the other way round",
        mask == 8'hFE);

    // The slots that hold no element. At 64 bits only slot 0 holds one, and the other
    // seven are not elements: they must not be reported as "not equal" by the comparison
    // that inverts a flag.
    do_alu(64'h0000_0000_0000_0001, 64'h0000_0000_0000_0002, EW64,
           sxrv_int_pkg::AF_MSNE, 1'b0);
    chk("compare: at 64 bits only the one element is compared", mask == 8'h01);
    do_alu(64'h0000_0000_0000_0001, 64'h0000_0000_0000_0002, EW64,
           sxrv_int_pkg::AF_MSEQ, 1'b0);
    chk("compare: a slot with no element is not equal to anything", mask == 8'h00);
    do_alu(64'h0000_0000_0000_0001, 64'h0000_0000_0000_0002, EW32,
           sxrv_int_pkg::AF_MSNE, 1'b0);
    // The low element differs; the high one is equal, and equal is not "not equal".
    chk("compare: at 32 bits only the two elements are compared", mask == 8'h01);

    // ------------------------------------------------------------- 10. random cross-check
    // Every operation, at 16 and 32 bits, against the per-element reference. Each element's
    // result is its own check, so a single wrong lane is named and counted separately.
    for (int unsigned wi = 0; wi < 2; wi++) begin
      if (wi == 0) begin
        ebits = 16;
        code  = EW16;
      end else begin
        ebits = 32;
        code  = EW32;
      end
      n = 64 / ebits;
      emask = (64'd1 << ebits) - 64'd1;
      for (opi = 0; opi < 13; opi++) begin
        f = func_at(opi);
        for (vi = 0; vi < 8; vi++) begin
          aa = {$urandom, $urandom};
          bb = {$urandom, $urandom};
          do_alu(aa, bb, code, f, 1'(vi & 1));
          expv = ref_alu(aa, bb, ebits, f, 1'(vi & 1));
          for (l = 0; l < n; l++) begin
            got_lane = (result >> (l * ebits)) & emask;
            exp_lane = (expv   >> (l * ebits)) & emask;
            chk($sformatf("random %0d-bit %s lane %0d", ebits, func_name(f), l),
                got_lane == exp_lane);
          end
        end
      end
    end

    // The compare group against its own reference, at every width the datapath carries.
    // The predicate of each element is a check of its own, so a wrong slot is named.
    for (int unsigned wi = 0; wi < 4; wi++) begin
      case (wi)
        0: begin ebits = 8;  code = EW8;  end
        1: begin ebits = 16; code = EW16; end
        2: begin ebits = 32; code = EW32; end
        default: begin ebits = 64; code = EW64; end
      endcase
      n = 64 / ebits;
      for (opi = 0; opi < 6; opi++) begin
        f = cmp_at(opi);
        for (vi = 0; vi < 8; vi++) begin
          aa = {$urandom, $urandom};
          bb = {$urandom, $urandom};
          do_alu(aa, bb, code, f, 1'(vi & 1));
          for (l = 0; l < n; l++) begin
            got_lane = mask[l];
            exp_lane = ref_pred(aa >> (l * ebits), bb >> (l * ebits), ebits, f);
            chk($sformatf("random compare %0d-bit %s element %0d", ebits, func_name(f), l),
                got_lane == exp_lane);
          end
          // The slots past the width's element count are not elements and must stay clear.
          for (l = n; l < 8; l++)
            chk($sformatf("random compare %0d-bit %s slot %0d is not an element",
                          ebits, func_name(f), l), mask[l] == 1'b0);
        end
      end
    end

    // ------------------------------------------------------------- 11. fixed-point and multiply
    // All the I3/I4 operations at all four widths, random operands and all four vxrm modes,
    // against the per-element reference (including the saturation-event mask).
    begin
      logic [63:0] acc_r, exp_res;
      logic [7:0]  exp_sat;
      logic [71:0] refp;
      int unsigned fxk, wii, vii;
      sxrv_int_pkg::alu_func_e fxf;
      for (wii = 0; wii < 4; wii++) begin
        case (wii)
          0: begin ebits = 8;  code = EW8;  end
          1: begin ebits = 16; code = EW16; end
          2: begin ebits = 32; code = EW32; end
          default: begin ebits = 64; code = EW64; end
        endcase
        n = 64 / ebits;
        emask = (ebits == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << ebits) - 64'd1);
        for (fxk = 0; fxk < 19; fxk++) begin
          case (fxk)
            0: fxf = sxrv_int_pkg::AF_VSADDU;
            1: fxf = sxrv_int_pkg::AF_VSADD;
            2: fxf = sxrv_int_pkg::AF_VSSUBU;
            3: fxf = sxrv_int_pkg::AF_VSSUB;
            4: fxf = sxrv_int_pkg::AF_AADDU;
            5: fxf = sxrv_int_pkg::AF_AADD;
            6: fxf = sxrv_int_pkg::AF_ASUBU;
            7: fxf = sxrv_int_pkg::AF_ASUB;
            8: fxf = sxrv_int_pkg::AF_SSRL;
            9: fxf = sxrv_int_pkg::AF_SSRA;
            10: fxf = sxrv_int_pkg::AF_SMUL;
            11: fxf = sxrv_int_pkg::AF_MUL;
            12: fxf = sxrv_int_pkg::AF_MULHU;
            13: fxf = sxrv_int_pkg::AF_MULH;
            14: fxf = sxrv_int_pkg::AF_MULHSU;
            15: fxf = sxrv_int_pkg::AF_MACC;
            16: fxf = sxrv_int_pkg::AF_NMSAC;
            17: fxf = sxrv_int_pkg::AF_MADD;
            default: fxf = sxrv_int_pkg::AF_NMSUB;
          endcase
          for (vii = 0; vii < 8; vii++) begin
            aa = {$urandom, $urandom};
            bb = {$urandom, $urandom};
            acc_r = {$urandom, $urandom};
            // Bias some operands to extremes to hit saturation edges.
            if (vii == 0) begin aa = {8{8'h80}}; bb = {8{8'h7f}}; acc_r = {8{8'hff}}; end
            if (vii == 1) begin aa = {8{8'hff}}; bb = {8{8'h01}}; acc_r = {8{8'h7f}}; end
            do_alu(aa, bb, code, fxf, 1'b0, acc_r, 2'(vii & 3));
            refp = ref_fixed(aa, bb, acc_r, ebits, fxf, 2'(vii & 3));
            exp_res = refp[63:0];
            exp_sat = refp[71:64];
            for (l = 0; l < n; l++) begin
              got_lane = (result >> (l * ebits)) & emask;
              exp_lane = (exp_res >> (l * ebits)) & emask;
              chk($sformatf("fixed %0d-bit %s lane %0d res (vxrm %0d)",
                            ebits, func_name(fxf), l, vii & 3),
                  got_lane == exp_lane);
              chk($sformatf("fixed %0d-bit %s lane %0d sat (vxrm %0d)",
                            ebits, func_name(fxf), l, vii & 3),
                  sat[l] == exp_sat[l]);
            end
          end
        end
      end
    end

    $display("");
    $display("int_alu: vectors=%0d checks=%0d errors=%0d", vectors, checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_int_alu");
    else             $display("FAIL tb_sxrv_int_alu");
    $finish;
  end

  // A bench bug must be a failed run, not a hung build.
  initial begin
`ifdef VERILATOR_TIMING
    #5000000;
    $display("TIMEOUT: the integer ALU bench stopped making progress");
    $display("checks=%0d errors=%0d", checks, errors);
    $finish;
`endif
  end

endmodule
