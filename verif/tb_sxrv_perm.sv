// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Unit bench for sxrv_perm: reductions and cross-lane permutations driven
// directly over a small synthetic VRF/group geometry (2 lanes x 4 granules,
// VLEN = 512 bits) so every operation and tail/mask corner runs in a few
// hundred cycles.
`timescale 1ns/1ps
module tb_sxrv_perm;

  import sxrv_pkg::*;

  localparam int unsigned N       = 2;
  localparam int unsigned E       = 4;
  localparam int unsigned R       = 16;
  localparam int unsigned EB      = 64;
  localparam int unsigned MEPG    = 8;
  localparam int unsigned VLEN    = N * E * EB;   // 512 bits

  localparam int unsigned LW = (N > 1) ? $clog2(N) : 1;
  localparam int unsigned EW = (E > 1) ? $clog2(E) : 1;
  localparam int unsigned RW = (R > 1) ? $clog2(R) : 1;

  logic clk = 1'b0, rst_n = 1'b0, flush = 1'b0;
  always #5 clk = ~clk;

  logic start = 1'b0;
  logic [31:0] instr = '0;
  logic [63:0] vtype = '0, vl = '0, scalar = '0;
  logic [15:0] vstart = '0;
  logic [2:0]  pass = '0;
  pr_group_t src1_g = '0, src2_g = '0, dst_g = '0, old_g = '0;
  logic [N*E*EB-1:0] mask_bits = '0;

  logic [N-1:0] rd_en, rd_accept, rd_valid;
  logic [N-1:0][RW-1:0] rd_reg;
  logic [N-1:0][EW-1:0] rd_elem;
  logic [N-1:0][EB-1:0] rd_data;
  logic [N-1:0] wr_en, wr_accept;
  logic [N-1:0][EW-1:0] wr_elem;
  logic [N-1:0][EB-1:0] wr_data;
  logic [N-1:0][EB/8-1:0] wr_be;
  logic busy, done;
  logic [4:0] flags;
  logic [31:0] perf_seg_reduce, perf_seg_broadcast;
  logic [31:0] perf_layout_gather, perf_layout_slide;
  logic [31:0] perf_old_vd_fetch, perf_source_wait, perf_writeback_wait;
  logic [3:0] wr_delay = 4'd0;
  logic [31:0] m0, m1, m2, m3, m4;

  logic [63:0] mem [0:R-1][0:N-1][0:E-1];
  int unsigned cur_wr_reg;
  logic [N-1:0] rd_valid_q;
  logic [N-1:0][EB-1:0] rd_data_q;

  assign rd_accept = rd_en;
  assign wr_accept = wr_en & {N{wr_delay == 4'd0}};

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_valid_q <= '0;
      rd_data_q  <= '0;
      wr_delay   <= 4'd0;
    end else begin
      if ((|wr_en) && (wr_delay != 4'd0))
        wr_delay <= wr_delay - 4'd1;
      rd_valid_q <= rd_en;
      for (int unsigned l = 0; l < N; l++)
        if (rd_en[l]) rd_data_q[l] <= mem[rd_reg[l]][l][rd_elem[l]];
      if (!flush) begin
        for (int unsigned l = 0; l < N; l++)
          if (wr_en[l] && wr_accept[l])
            for (int unsigned b = 0; b < EB/8; b++)
              if (wr_be[l][b])
                mem[cur_wr_reg][l][wr_elem[l]][b*8 +: 8] <= wr_data[l][b*8 +: 8];
      end
    end
  end
  assign rd_valid = rd_valid_q;
  assign rd_data  = rd_data_q;

  sxrv_perm #(
      .N_LANES(N), .REGS(R), .ELEMS(E), .EBITS(EB), .MAX_EPG(MEPG)
  ) dut (
      .clk_i(clk), .rst_ni(rst_n), .flush_i(flush), .start_i(start),
      .instr_i(instr), .vtype_i(vtype), .vl_i(vl), .vstart_i(vstart),
      .scalar_i(scalar), .frm_i(3'b000), .pass_i(pass),
      .src1_g_i(src1_g), .src2_g_i(src2_g), .dst_g_i(dst_g), .old_g_i(old_g),
      .mask_bits_i(mask_bits),
      .rd_en_o(rd_en), .rd_reg_o(rd_reg), .rd_elem_o(rd_elem),
      .rd_accept_i(rd_accept), .rd_valid_i(rd_valid), .rd_data_i(rd_data),
      .wr_en_o(wr_en), .wr_elem_o(wr_elem), .wr_data_o(wr_data),
      .wr_be_o(wr_be), .wr_accept_i(wr_accept),
      .busy_o(busy), .done_o(done), .flags_o(flags),
      .perf_seg_reduce_o(perf_seg_reduce),
      .perf_seg_broadcast_o(perf_seg_broadcast),
      .perf_layout_gather_o(perf_layout_gather),
      .perf_layout_slide_o(perf_layout_slide),
      .perf_old_vd_fetch_o(perf_old_vd_fetch),
      .perf_source_wait_o(perf_source_wait),
      .perf_writeback_wait_o(perf_writeback_wait)
  );

  int unsigned checks = 0, errors = 0;
  task automatic chk(input string what, input bit ok);
    checks++;
    if (!ok) begin errors++; $display("FAIL %s", what); end
    else $display("PASS %s", what);
  endtask

  function automatic int unsigned ewrap(input int unsigned x, input int unsigned bits);
    if (bits == 64) return 32'(x);
    return x & ((1 << bits) - 1);
  endfunction

  function automatic logic [63:0] sext(input logic [63:0] v, input int unsigned bits);
    logic [63:0] r;
    r = '0;
    for (int unsigned i = 0; i < bits; i++) r[i] = v[i];
    for (int unsigned i = bits; i < 64; i++) r[i] = v[bits-1];
    return r;
  endfunction

  task automatic clear_mem();
    for (int unsigned r = 0; r < R; r++)
      for (int unsigned l = 0; l < N; l++)
        for (int unsigned g = 0; g < E; g++) mem[r][l][g] = 64'h0;
    mask_bits = '0;
  endtask

  // Element addressing matching sxrv_perm's group layout.
  task automatic gaddr(input pr_group_t g, input int unsigned shift,
                       input int unsigned gidx,
                       output int unsigned lane, output int unsigned gran,
                       output int unsigned sub, output int unsigned reg_i);
    int unsigned epg, cap, regsz, member, loc, le;
    epg = 1 << shift;
    cap = E * epg;
    regsz = N * cap;
    member = gidx / regsz;
    loc = gidx % regsz;
    lane = loc / cap;
    le = loc % cap;
    gran = le / epg;
    sub = le % epg;
    reg_i = int'(g.r[member]);
  endtask

  function automatic logic [63:0] get_slot(input logic [63:0] gran, input int unsigned shift,
                                           input int unsigned sub);
    logic [63:0] r;
    r = '0;
    case (shift)
      0: r = gran;
      1: r = {32'd0, gran[(sub % 2) * 32 +: 32]};
      2: r = {48'd0, gran[(sub % 4) * 16 +: 16]};
      default: r = {56'd0, gran[(sub % 8) * 8 +: 8]};
    endcase
    return r;
  endfunction

  function automatic logic [63:0] put_slot(input logic [63:0] gran, input int unsigned shift,
                                           input int unsigned sub, input logic [63:0] val);
    logic [63:0] r;
    r = gran;
    case (shift)
      0: r = val;
      1: r[sub * 32 +: 32] = val[31:0];
      2: r[sub * 16 +: 16] = val[15:0];
      default: r[sub * 8 +: 8] = val[7:0];
    endcase
    return r;
  endfunction

  task automatic set_elem(input pr_group_t g, input int unsigned shift,
                          input int unsigned gidx, input int unsigned bits,
                          input logic [63:0] val);
    int unsigned lane, gran, sub, reg_i;
    logic [63:0] v;
    begin
      gaddr(g, shift, gidx, lane, gran, sub, reg_i);
      v = val & ((bits == 64) ? 64'hFFFF_FFFF_FFFF_FFFF : ((64'd1 << bits) - 64'd1));
      mem[reg_i][lane][gran] = put_slot(mem[reg_i][lane][gran], shift, sub, v);
    end
  endtask

  function automatic logic [63:0] get_elem(input pr_group_t g, input int unsigned shift,
                                           input int unsigned gidx);
    int unsigned lane, gran, sub, reg_i, epg, cap, regsz, member, loc, le;
    logic [63:0] v;
    epg = 1 << shift;
    cap = E * epg;
    regsz = N * cap;
    member = gidx / regsz;
    loc = gidx % regsz;
    lane = loc / cap;
    le = loc % cap;
    gran = le / epg;
    sub = le % epg;
    reg_i = int'(g.r[member]);
    v = get_slot(mem[reg_i][lane][gran], shift, sub);
    return v;
  endfunction

  task automatic set_old_elem(input pr_group_t g, input int unsigned shift,
                              input int unsigned gidx, input int unsigned bits,
                              input logic [63:0] val);
    set_elem(g, shift, gidx, bits, val);
  endtask

  task automatic set_maskreg_bit(input int unsigned phys, input int unsigned bit_idx,
                                 input logic val);
    int unsigned word, lane, gran, b;
    word = bit_idx / 64;
    b = bit_idx % 64;
    lane = word / E;
    gran = word % E;
    if ((lane < N) && (gran < E)) mem[phys][lane][gran][b] = val;
  endtask

  task automatic set_v0_bit(input int unsigned shift, input int unsigned gidx, input logic val);
    // Flat packed mask: bit gidx is the predicate of element gidx; shift is kept in the
    // signature so existing calls document the SEW they were written for.
    if ((gidx < N*E*EB) && (shift < 32'd4)) mask_bits[gidx] = val;
  endtask

  task automatic make_group(output pr_group_t g, input int unsigned base, input int unsigned n);
    begin
      g = '0;
      g.n = 4'(n);
      for (int unsigned i = 0; i < n; i++) g.r[i] = 8'(base + i);
    end
  endtask

  task automatic run_engine(input logic [31:0] opword, input logic [63:0] vt,
                            input logic [63:0] len, input logic [15:0] vst,
                            input logic [63:0] sc, input int unsigned p);
    int unsigned guard;
    logic [63:0] scratch;
    begin
      // cur_wr_reg is the destination group member selected by this pass
      cur_wr_reg = int'(dst_g.r[p]);
      @(negedge clk);
      instr = opword; vtype = vt; vl = len; vstart = vst; scalar = sc; pass = 3'(p);
      start = 1'b1;
      @(negedge clk);
      start = 1'b0;
      guard = 0;
      while (!done && guard < 40000) begin
        @(negedge clk);
        guard++;
      end
      if (!done) begin
        errors++;
        $display("FAIL engine timeout instr=%h", opword);
      end
      scratch = 64'(guard);
      @(negedge clk);
    end
  endtask

  // Common encodings
  function automatic logic [31:0] enc_vop(input logic [5:0] f6, input logic [2:0] f3,
                                         input logic [4:0] vd, input logic [4:0] vs2,
                                         input logic [4:0] vs1);
    return {f6, 1'b1, vs2, vs1, f3, vd, OPC_OP_V};
  endfunction

  // Segmented reduce + broadcast: custom-2, funct3 = C2_SEGRED, sub-op in [31:26],
  // vm = 1, source vs2 [24:20], reserved vs1 [19:15] = 0, destination vd [11:7].
  function automatic logic [31:0] enc_seg(input logic [5:0] subop,
                                          input logic [4:0] vd,
                                          input logic [4:0] vs2);
    return {subop, 1'b1, vs2, 5'd0, C2_SEGRED, vd, OPC_CUSTOM2};
  endfunction

  // vtype helpers: bit layout [8]=altfmt [7]=vma [6]=vta [5:3]=vsew [2:0]=vlmul
  function automatic logic [63:0] vt_of(input logic [2:0] sew, input logic [2:0] lmul,
                                        input logic ta, input logic ma);
    return {55'd0, 1'b0, ma, ta, sew, lmul};
  endfunction

  localparam logic [2:0] LM1 = 3'b000;
  localparam logic [2:0] LM2 = 3'b001;
  localparam logic [2:0] SE64 = 3'b011;
  localparam logic [2:0] SE32 = 3'b010;
  localparam logic [2:0] SE16 = 3'b001;
  localparam logic [2:0] SE8  = 3'b000;

  pr_group_t g_s1, g_s2, g_dst, g_old;
  logic [31:0] w;
  logic [63:0] vt;
  int unsigned i, lane, gran, sub, rgi;

  initial begin
    repeat (3) @(posedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    // ---------------------------------------------------------- vid.v SEW32
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'hA5A5_0000 + i);
    // vid.v v2, vm=1 f3=OPMVV f6=0x14 sub=17
    w = {6'h14, 1'b1, 5'd0, 5'd17, 3'b010, 5'd2, OPC_OP_V};
    vt = vt_of(SE32, LM1, 1'b1, 1'b1); // ta, ma
    run_engine(w, vt, 64'd10, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 16; i++) begin
        logic [63:0] got = get_elem(g_dst, 1, i);
        if (i < 10) begin if (got !== 64'(i)) bad++; end
        else begin if (got !== ((i < 16) ? 64'h0000_0000_0000_00FF : 0)) bad++; end
      end
      // tail-agnostic writes all ones per byte of the 32-bit element => 0xFFFFFFFF
      bad = 0;
      for (i = 0; i < 16; i++) begin
        logic [63:0] got = get_elem(g_dst, 1, i);
        if (i < 10) begin if (got !== 64'(i)) bad++; end
        else begin if (got[31:0] !== 32'hFFFF_FFFF) bad++; end
      end
      chk("vid.v writes indices and tail-agnostic ones", bad == 0);
    end

    // Tail-undisturbed vid.v with mask
    clear_mem();
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'h1111_0000 + i);
    set_v0_bit(1, 0, 1); set_v0_bit(1, 1, 0); set_v0_bit(1, 2, 1); set_v0_bit(1, 3, 1);
    for (i = 4; i < 16; i++) set_v0_bit(1, i, 1);
    w = {6'h14, 1'b0, 5'd0, 5'd17, 3'b010, 5'd2, OPC_OP_V}; // vm=0
    vt = vt_of(SE32, LM1, 1'b0, 1'b0); // tu, mu
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 16; i++) begin
        logic [63:0] got = get_elem(g_dst, 1, i);
        if (i < 8) begin
          if (set_v0_bit_dummy(i)) ;
          if ((i == 1) ? (got !== (64'h1111_0000 + i)) : (got !== 64'(i))) bad++;
        end else if (got !== (64'h1111_0000 + i)) bad++;
      end
      chk("masked vid.v preserves inactive/prestart/tail with tu/mu", bad == 0);
    end

    // ---------------------------------------------------------- reductions
    clear_mem();
    make_group(g_s1, 0, 1); // seed register
    make_group(g_s2, 1, 1); // source vector
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    set_elem(g_s1, 1, 0, 32, 32'd100);
    for (i = 0; i < 16; i++) set_elem(g_s2, 1, i, 32, 32'(i + 1));
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'hDEAD_0000 + i);
    // vredsum.vs v2, v1, v0: vs2=v1, vs1=v0; OPMVV f6=0
    w = {6'h00, 1'b1, 5'd1, 5'd0, 3'b010, 5'd2, OPC_OP_V};
    vt = vt_of(SE32, LM1, 1'b1, 1'b1); // tail agnostic so untouched regs become ones
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    begin
      logic [63:0] got = get_elem(g_dst, 1, 0);
      int unsigned bad = 0;
      // 100 + sum(1..8) = 136
      if (got !== 64'd136) bad++;
      for (i = 1; i < 16; i++) if (get_elem(g_dst, 1, i) !== 64'h0000_0000_FFFF_FFFF) bad++;
      chk("vredsum.vs SEW32 with seed and tail agnostic", bad == 0);
    end

    // Integer min/max signed and unsigned
    clear_mem();
    set_elem(g_s1, 1, 0, 32, 32'hFFFF_FF00); // seed -256
    for (i = 0; i < 8; i++) begin
      logic signed [31:0] v;
      v = (i == 0) ? -32'sd100 : ((i == 1) ? 32'sd7 : (-32'sd50 + 32'(i)));
      set_elem(g_s2, 1, i, 32, v[31:0]);
    end
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'h0);
    // vredmin.vs: f6=5; signed, tail undisturbed
    w = {6'h05, 1'b1, 5'd1, 5'd0, 3'b010, 5'd2, OPC_OP_V};
    vt = vt_of(SE32, LM1, 1'b0, 1'b1);
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      if (get_elem(g_dst, 1, 0) !== 64'h0000_0000_FFFF_FF00) bad++; // seed -256 wins
      for (i = 1; i < 16; i++) if (get_elem(g_dst, 1, i) !== 64'd0) bad++;
      chk("vredmin.vs signed seed/elements and tail undisturbed", bad == 0);
    end
    // vredmaxu.vs f6=6: max unsigned of seed 0xFFFFFF00 vs values -> seed wins
    w = {6'h06, 1'b1, 5'd1, 5'd0, 3'b010, 5'd2, OPC_OP_V};
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    chk("vredmaxu.vs unsigned max includes seed", get_elem(g_dst, 1, 0) == 64'h0000_0000_FFFF_FFD5);

    // masked reduction: bit0 and bit2 active; seed always included
    clear_mem();
    set_elem(g_s1, 1, 0, 32, 32'd1);
    for (i = 0; i < 8; i++) set_elem(g_s2, 1, i, 32, 32'(i + 1));
    set_v0_bit(1, 0, 1); set_v0_bit(1, 1, 0); set_v0_bit(1, 2, 1);
    for (i = 3; i < 16; i++) set_v0_bit(1, i, 0);
    w = {6'h00, 1'b0, 5'd1, 5'd0, 3'b010, 5'd2, OPC_OP_V}; // vm=0
    vt = vt_of(SE32, LM1, 1'b1, 1'b1);
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    chk("masked vredsum.vs includes seed and only active elements",
        get_elem(g_dst, 1, 0) == 64'(1 + 1 + 3));

    // all masked off => seed alone, flags zero
    for (i = 0; i < 16; i++) set_v0_bit(1, i, 0);
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    chk("masked vredsum.vs with no active element returns the seed",
        get_elem(g_dst, 1, 0) == 64'd1 && flags == 5'd0);

    // LMUL2 integer reduction group (two-register source)
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 2, 2); // physical regs 2,3
    make_group(g_dst, 4, 1);
    make_group(g_old, 5, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    set_elem(g_s1, 1, 0, 32, 32'd5);
    for (i = 0; i < 32; i++) set_elem(g_s2, 1, i, 32, 32'(i + 1));
    w = {6'h00, 1'b1, 5'd2, 5'd0, 3'b010, 5'd4, OPC_OP_V};
    vt = vt_of(SE32, LM2, 1'b1, 1'b1);
    run_engine(w, vt, 64'd32, 16'd0, 64'd0, 0);
    // 5 + sum(1..32) = 5 + 528 = 533
    chk("LMUL2 vredsum.vs reads both source group members",
        get_elem(g_dst, 1, 0) == 64'd533);

    // ---------------------------------------------------------- FP32 reductions
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    set_elem(g_s1, 1, 0, 32, sxrv_pkg::sxrv_real_to_f32(1.0));
    for (i = 0; i < 8; i++) set_elem(g_s2, 1, i, 32, sxrv_pkg::sxrv_real_to_f32(real'(i+1)));
    // vfredusum.vs f6=1 f3=OPFVV, vm=1
    w = {6'h01, 1'b1, 5'd1, 5'd0, 3'b001, 5'd2, OPC_OP_V};
    vt = vt_of(SE32, LM1, 1'b1, 1'b1);
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    chk("vfredusum.vs FP32 sum matches reference",
        get_elem(g_dst, 1, 0) == {32'd0, sxrv_pkg::sxrv_real_to_f32(37.0)});
    // vfredmax.vs f6=7
    w = {6'h07, 1'b1, 5'd1, 5'd0, 3'b001, 5'd2, OPC_OP_V};
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    chk("vfredmax.vs FP32 max matches reference",
        get_elem(g_dst, 1, 0) == {32'd0, sxrv_pkg::sxrv_real_to_f32(8.0)});

    // ---------------------------------------------------------- viota / vcompress
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    // source mask bits 1,0,0,1,0,0,0,1 in v1
    set_maskreg_bit(1, 0, 1); set_maskreg_bit(1, 3, 1); set_maskreg_bit(1, 7, 1);
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'h2222_0000 + i);
    w = {6'h14, 1'b1, 5'd1, 5'd16, 3'b010, 5'd2, OPC_OP_V}; // viota.m v2, v1
    vt = vt_of(SE32, LM1, 1'b0, 1'b1);
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      logic [63:0] want [0:15];
      want[0]=0; want[1]=1; want[2]=1; want[3]=1; want[4]=2;
      want[5]=2; want[6]=2; want[7]=2; want[8]=3;
      for (i = 0; i < 8; i++) if (get_elem(g_dst, 1, i) !== want[i]) bad++;
      for (i = 8; i < 16; i++) if (get_elem(g_dst, 1, i) !== (64'h2222_0000 + i)) bad++;
      chk("viota.m prefix sum and tail undisturbed", bad == 0);
    end

    // vcompress.vm SEW32: select elements 0,3,7 of v1 into vd[0..2], tail old
    clear_mem();
    for (i = 0; i < 8; i++) set_elem(g_s2, 1, i, 32, 32'hC000_0000 + i);
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'h3333_0000 + i);
    set_maskreg_bit(0, 0, 1); set_maskreg_bit(0, 3, 1); set_maskreg_bit(0, 7, 1);
    // vcompress.vm v2, v1, v0 => vd=2, vs2=1(src2), vs1=0(src1) OPMVV f6=0x17
    w = {6'h17, 1'b1, 5'd1, 5'd0, 3'b010, 5'd2, OPC_OP_V};
    vt = vt_of(SE32, LM1, 1'b0, 1'b1);
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 8; i++) begin
        logic [63:0] got = get_elem(g_dst, 1, i);
        if (i < 3) begin if (got !== (64'hC000_0000 + (i==0?0:(i==1?3:7)))) bad++; end
        else if (got !== (64'h3333_0000 + i)) bad++;
      end
      chk("vcompress.vm packs selected elements and preserves tail", bad == 0);
    end

    // ---------------------------------------------------------- vrgather
    clear_mem();
    make_group(g_s1, 0, 1); // index vector
    make_group(g_s2, 1, 1); // data vector
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (i = 0; i < 8; i++) set_elem(g_s2, 1, i, 32, 32'hD000_0000 + i);
    begin
      int idxs [0:7] = '{7, 0, 3, 15, 16, 2, 1, 0};
      for (i = 0; i < 8; i++) set_elem(g_s1, 1, i, 32, 32'(idxs[i]));
    end
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'h7777_0000 + i);
    m0 = perf_layout_gather; m1 = perf_source_wait; m2 = perf_old_vd_fetch;
    w = enc_vop(6'h0c, F3_OPIVV, 5'd2, 5'd1, 5'd0); // vrgather.vv vd=v2, vs2=v1(src2=1), vs1=v0(src1=0)
    // Actual encoding uses bits24:20=vs2, bits19:15=vs1; our groups assign src2/ src1 manually
    vt = vt_of(SE32, LM1, 1'b0, 1'b1);
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      int idxs [0:7] = '{7, 0, 3, 15, 16, 2, 1, 0};
      for (i = 0; i < 8; i++) begin
        logic [63:0] want;
        if (idxs[i] < 16) want = (idxs[i] < 8) ? (64'hD000_0000 + idxs[i]) : 64'h0;
        else want = 64'h0;
        if (get_elem(g_dst, 1, i) !== want) bad++;
      end
      for (i = 8; i < 16; i++) if (get_elem(g_dst, 1, i) !== (64'h7777_0000 + i)) bad++;
      chk("vrgather.vv gathers, zeroes out-of-range and preserves tail", bad == 0);
      chk("gather and old-vd-fetch attribution counters increment",
          (perf_layout_gather > m0) && (perf_old_vd_fetch > m2) &&
          (perf_source_wait > m1));
    end

    // vrgather.vx scalar index
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'h8888_0000 + i);
    w = enc_vop(6'h0c, F3_OPIVX, 5'd2, 5'd1, 5'd0);
    vt = vt_of(SE32, LM1, 1'b1, 1'b1);
    run_engine(w, vt, 64'd4, 16'd0, 64'd5, 0);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 4; i++) if (get_elem(g_dst, 1, i) !== (64'hD000_0000 + 5)) bad++;
      for (i = 4; i < 16; i++) if (get_elem(g_dst, 1, i)[31:0] !== 32'hFFFF_FFFF) bad++;
      chk("vrgather.vx broadcasts scalar index and tail agnostic", bad == 0);
    end

    // ---------------------------------------------------------- slides
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (i = 0; i < 8; i++) set_elem(g_s2, 1, i, 32, 32'hE000_0000 + i);
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'h4444_0000 + i);
    // vslideup.vx v2, v1, a0 offset 3; vm=1 f3=OPIVX f6=0x0e
    m0 = perf_layout_slide; m1 = perf_source_wait; m2 = perf_old_vd_fetch;
    w = enc_vop(6'h0e, F3_OPIVX, 5'd2, 5'd1, 5'd0);
    vt = vt_of(SE32, LM1, 1'b0, 1'b1);
    run_engine(w, vt, 64'd9, 16'd0, 64'd3, 0);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 9; i++) begin
        logic [63:0] want = (i < 3) ? (64'h4444_0000 + i) : (64'hE000_0000 + (i - 3));
        if (get_elem(g_dst, 1, i) !== want) bad++;
      end
      for (i = 9; i < 16; i++) if (get_elem(g_dst, 1, i) !== (64'h4444_0000 + i)) bad++;
      chk("vslideup.vx unchanged below offset, computes above, preserves tail", bad == 0);
      chk("slide, source-wait and old-vd-fetch counters increment on vslideup",
          (perf_layout_slide > m0) && (perf_source_wait > m1) && (perf_old_vd_fetch > m2));
    end

    // vslidedown.vi offset 3
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'h5555_0000 + i);
    w = {6'h0f, 1'b1, 5'd1, 5'd3, 3'b011, 5'd2, OPC_OP_V}; // f3=OPIVI, uimm=3
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 8; i++) begin
        logic [63:0] want = (i + 3 < 8) ? (64'hE000_0000 + (i + 3)) : 64'd0;
        if (get_elem(g_dst, 1, i) !== want) bad++;
      end
      for (i = 8; i < 16; i++) if (get_elem(g_dst, 1, i) !== (64'h5555_0000 + i)) bad++;
      chk("vslidedown.vi shifts down, zero-fills and preserves tail", bad == 0);
    end

    // vslide1up.vx scalar at element 0, shift source up
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'h6666_0000 + i);
    w = enc_vop(6'h0e, F3_OPMVX, 5'd2, 5'd1, 5'd0); // f3=OPMVX
    run_engine(w, vt, 64'd6, 16'd0, 64'h1234_5678, 0);
    begin
      int unsigned bad = 0;
      if (get_elem(g_dst, 1, 0) !== 64'h1234_5678) bad++;
      for (i = 1; i < 6; i++) if (get_elem(g_dst, 1, i) !== (64'hE000_0000 + (i - 1))) bad++;
      for (i = 6; i < 16; i++) if (get_elem(g_dst, 1, i) !== (64'h6666_0000 + i)) bad++;
      chk("vslide1up.vx inserts scalar and shifts source", bad == 0);
    end

    // vslide1down.vx scalar at vl-1
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'h6767_0000 + i);
    w = enc_vop(6'h0f, F3_OPMVX, 5'd2, 5'd1, 5'd0);
    run_engine(w, vt, 64'd6, 16'd0, 64'h9ABC_DEF0, 0);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 5; i++) if (get_elem(g_dst, 1, i) !== (64'hE000_0000 + (i + 1))) bad++;
      if (get_elem(g_dst, 1, 5) !== 64'h9ABC_DEF0) bad++;
      for (i = 6; i < 16; i++) if (get_elem(g_dst, 1, i) !== (64'h6767_0000 + i)) bad++;
      chk("vslide1down.vx inserts scalar at vl-1 and shifts source down", bad == 0);
    end

    // ---------------------------------------------------------- vrgatherei16
    clear_mem();
    make_group(g_s1, 0, 1); // 16-bit index group
    make_group(g_s2, 1, 1); // 32-bit data group
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (i = 0; i < 8; i++) set_elem(g_s2, 1, i, 32, 32'hE100_0000 + i);
    begin
      int idxs [0:7] = '{8, 7, 0, 15, 16, 3, 2, 1};
      for (i = 0; i < 8; i++) set_elem(g_s1, 2, i, 16, 16'(idxs[i]));
    end
    for (i = 0; i < 16; i++) set_old_elem(g_old, 1, i, 32, 32'hAA00_0000 + i);
    w = enc_vop(6'h0e, F3_OPIVV, 5'd2, 5'd1, 5'd0);
    vt = vt_of(SE32, LM1, 1'b0, 1'b1);
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      int idxs [0:7] = '{8, 7, 0, 15, 16, 3, 2, 1};
      for (i = 0; i < 8; i++) begin
        logic [63:0] want;
        if (idxs[i] < 8) want = 64'hE100_0000 + idxs[i];
        else if (idxs[i] < 16) want = 64'd0; // valid index but unwritten data granule = 0
        else want = 64'd0;
        if (get_elem(g_dst, 1, i) !== want) bad++;
      end
      for (i = 8; i < 16; i++) if (get_elem(g_dst, 1, i) !== (64'hAA00_0000 + i)) bad++;
      chk("vrgatherei16.vv uses 16-bit index group", bad == 0);
    end

    // ---------------------------------------------------------- masked vrgather
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (i = 0; i < 8; i++) begin
      set_elem(g_s2, 1, i, 32, 32'hF000_0000 + i);
      set_elem(g_s1, 1, i, 32, 32'((i + 2) % 8));
    end
    for (i = 0; i < 16; i++) begin
      set_old_elem(g_old, 1, i, 32, 32'hB000_0000 + i);
      set_v0_bit(1, i, 0);
    end
    set_v0_bit(1, 0, 1); set_v0_bit(1, 2, 1); set_v0_bit(1, 4, 1); set_v0_bit(1, 6, 1);
    w = {6'h0c, 1'b0, 5'd1, 5'd0, 3'b000, 5'd2, OPC_OP_V}; // vm=0
    vt = vt_of(SE32, LM1, 1'b0, 1'b0); // tu, mu
    run_engine(w, vt, 64'd10, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 10; i++) begin
        logic [63:0] want;
        if ((i == 0) || (i == 2) || (i == 4) || (i == 6))
          want = 64'hF000_0000 + ((i + 2) % 8);
        else
          want = 64'hB000_0000 + i;
        if (get_elem(g_dst, 1, i) !== want) begin
          bad++;
          $display("  masked vrgather mismatch i=%0d got=%h want=%h", i, get_elem(g_dst,1,i), want);
        end
      end
      for (i = 10; i < 16; i++) if (get_elem(g_dst, 1, i) !== (64'hB000_0000 + i)) bad++;
      chk("masked vrgather.vv preserves inactive/prestart/tail (tu/mu)", bad == 0);
    end

    // ---------------------------------------------------------- LMUL2 vrgather passes
    clear_mem();
    make_group(g_s2, 0, 2);  // data group regs 0,1
    make_group(g_s1, 2, 2);  // index group regs 2,3
    make_group(g_dst, 4, 2);
    make_group(g_old, 6, 2);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (i = 0; i < 32; i++) begin
      set_elem(g_s2, 1, i, 32, 32'h1000_0000 + i);
      set_elem(g_s1, 1, i, 32, 32'((i * 5 + 3) % 32));
      set_old_elem(g_old, 1, i, 32, 32'h2000_0000 + i);
    end
    w = enc_vop(6'h0c, F3_OPIVV, 5'd4, 5'd0, 5'd2);
    vt = vt_of(SE32, LM2, 1'b0, 1'b1);
    run_engine(w, vt, 64'd24, 16'd0, 64'd0, 0);
    run_engine(w, vt, 64'd24, 16'd0, 64'd0, 1);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 24; i++) begin
        int idx = (i * 5 + 3) % 32;
        if (get_elem(g_dst, 1, i) !== (64'h1000_0000 + idx)) bad++;
      end
      for (i = 24; i < 32; i++) if (get_elem(g_dst, 1, i) !== (64'h2000_0000 + i)) bad++;
      chk("LMUL2 vrgather.vv across two destination passes", bad == 0);
    end

    // ---------------------------------------------------------- LMUL2 vcompress passes
    clear_mem();
    make_group(g_s2, 0, 2);  // data
    make_group(g_s1, 2, 1);  // mask source register
    make_group(g_dst, 4, 2);
    make_group(g_old, 6, 2);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (i = 0; i < 32; i++) begin
      set_elem(g_s2, 1, i, 32, 32'h5000_0000 + i);
      set_old_elem(g_old, 1, i, 32, 32'h6000_0000 + i);
    end
    for (i = 0; i < 24; i++) set_maskreg_bit(2, i, (i < 20));
    w = {6'h17, 1'b1, 5'd0, 5'd1, 3'b010, 5'd4, OPC_OP_V};
    vt = vt_of(SE32, LM2, 1'b0, 1'b1);
    run_engine(w, vt, 64'd24, 16'd0, 64'd0, 0);
    run_engine(w, vt, 64'd24, 16'd0, 64'd0, 1);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 20; i++) if (get_elem(g_dst, 1, i) !== (64'h5000_0000 + i)) bad++;
      for (i = 20; i < 32; i++) if (get_elem(g_dst, 1, i) !== (64'h6000_0000 + i)) bad++;
      chk("LMUL2 vcompress.vm spreads ranks across passes and preserves tail", bad == 0);
    end

    // ---------------------------------------------------------- LMUL2 viota passes
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 2, 1);  // source mask register
    make_group(g_dst, 4, 2);
    make_group(g_old, 6, 2);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (i = 0; i < 32; i++) set_old_elem(g_old, 1, i, 32, 32'h7000_0000 + i);
    set_maskreg_bit(2, 0, 1); set_maskreg_bit(2, 3, 1);
    set_maskreg_bit(2, 10, 1); set_maskreg_bit(2, 17, 1);
    w = {6'h14, 1'b1, 5'd2, 5'd16, 3'b010, 5'd4, OPC_OP_V};
    vt = vt_of(SE32, LM2, 1'b0, 1'b1);
    run_engine(w, vt, 64'd24, 16'd0, 64'd0, 0);
    run_engine(w, vt, 64'd24, 16'd0, 64'd0, 1);
    begin
      int unsigned bad = 0;
      int unsigned cnt;
      for (i = 0; i < 24; i++) begin
        cnt = 0;
        for (int unsigned j = 0; j < i; j++)
          if ((j == 0) || (j == 3) || (j == 10) || (j == 17)) cnt++;
        if (get_elem(g_dst, 1, i) !== 64'(cnt)) bad++;
      end
      for (i = 24; i < 32; i++) if (get_elem(g_dst, 1, i) !== (64'h7000_0000 + i)) bad++;
      chk("LMUL2 viota.m prefix continues across passes", bad == 0);
    end

    // ---------------------------------------------------------- SEW8 paths
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    // vid.v at SEW8: 64 elements per register, VL=12.
    for (i = 0; i < 64; i++) set_old_elem(g_old, 3, i, 8, 8'h80 + 8'(i));
    w = {6'h14, 1'b1, 5'd0, 5'd17, 3'b010, 5'd2, OPC_OP_V};
    vt = vt_of(SE8, LM1, 1'b0, 1'b1); // tu, ma
    run_engine(w, vt, 64'd12, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 64; i++) begin
        logic [63:0] got = get_elem(g_dst, 3, i);
        if (i < 12) begin if (got !== 64'(i)) bad++; end
        else if (got !== (64'h80 + i)) bad++; // tail undisturbed old bytes
      end
      chk("SEW8 vid.v byte slots and tail undisturbed", bad == 0);
    end

    // SEW8 vrgather.vv with index 64 (out of range) and 8-bit data.
    clear_mem();
    for (i = 0; i < 64; i++) begin
      set_elem(g_s2, 3, i, 8, 8'(8'h20 + i));
      set_elem(g_s1, 3, i, 8, 8'((i * 3 + 5) % 64));
    end
    set_elem(g_s1, 3, 0, 8, 8'd64); // out of range
    set_elem(g_s1, 3, 1, 8, 8'd5);
    for (i = 0; i < 64; i++) set_old_elem(g_old, 3, i, 8, 8'(i));
    w = enc_vop(6'h0c, F3_OPIVV, 5'd2, 5'd1, 5'd0);
    vt = vt_of(SE8, LM1, 1'b1, 1'b1);
    run_engine(w, vt, 64'd12, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 12; i++) begin
        logic [63:0] got = get_elem(g_dst, 3, i);
        logic [63:0] want;
        if (i == 0) want = 64'd0;
        else if (i == 1) want = 64'h25;
        else want = 64'h20 + ((i * 3 + 5) % 64);
        if (got !== want) bad++;
      end
      chk("SEW8 vrgather.vv uses byte element addressing", bad == 0);
    end

    // SEW8 reduction wraps modulo 256.
    clear_mem();
    set_elem(g_s1, 3, 0, 8, 8'd1);
    for (i = 0; i < 12; i++) set_elem(g_s2, 3, i, 8, 8'(i + 1));
    w = {6'h00, 1'b1, 5'd1, 5'd0, 3'b010, 5'd2, OPC_OP_V};
    run_engine(w, vt, 64'd12, 16'd0, 64'd0, 0);
    chk("SEW8 vredsum.vs accumulates in the byte width", get_elem(g_dst, 3, 0) == 64'd79);

    // SEW8 vcompress from a produced/mask-source byte mask.
    clear_mem();
    make_group(g_s1, 0, 1); // mask source reg 0
    make_group(g_s2, 1, 1); // data reg 1
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (i = 0; i < 12; i++) begin
      set_elem(g_s2, 3, i, 8, 8'h40 + 8'(i));
      set_old_elem(g_old, 3, i, 8, 8'hA0 + 8'(i));
    end
    set_maskreg_bit(0, 0, 1); set_maskreg_bit(0, 4, 1); set_maskreg_bit(0, 10, 1);
    w = {6'h17, 1'b1, 5'd1, 5'd0, 3'b010, 5'd2, OPC_OP_V};
    vt = vt_of(SE8, LM1, 1'b0, 1'b1);
    run_engine(w, vt, 64'd12, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 12; i++) begin
        logic [63:0] got = get_elem(g_dst, 3, i);
        logic [63:0] want;
        if (i == 0) want = 64'h40;
        else if (i == 1) want = 64'h44;
        else if (i == 2) want = 64'h4A;
        else want = 64'hA0 + i;
        if (got !== want) bad++;
      end
      chk("SEW8 vcompress.vm packs selected bytes and preserves tail", bad == 0);
    end

    // Fractional LMUL=1/2 at SEW32: architectural VLMAX is 8, so an index of 8
    // is out of range even though the physical register holds 16 32-bit elements.
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (i = 0; i < 16; i++) begin
      set_elem(g_s2, 1, i, 32, 32'h1100_0000 + i);
      set_elem(g_s1, 1, i, 32, 32'(i));
      set_old_elem(g_old, 1, i, 32, 32'h2200_0000 + i);
    end
    w = enc_vop(6'h0c, F3_OPIVV, 5'd2, 5'd1, 5'd0);
    vt = vt_of(SE32, 3'b111, 1'b0, 1'b1); // fractional 1/2, tu
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      // indices 0..7 gather the first 8 elements; the physical destination tail
      // 8..15 is preserved from old dest under vta=0.
      for (i = 0; i < 8; i++) begin
        if (get_elem(g_dst, 1, i) !== (64'h1100_0000 + i)) bad++;
        if (get_elem(g_dst, 1, 8 + i) !== (64'h2200_0000 + 8 + i)) bad++;
      end
      chk("fractional LMUL=1/2 vrgather uses VLMAX=8 and preserves tail", bad == 0);
    end

    // ------------------------------------- masked LMUL2 vrgather (v0 bits span passes)
    clear_mem();
    make_group(g_s2, 0, 2);  // data group
    make_group(g_s1, 2, 2);  // index group
    make_group(g_dst, 4, 2);
    make_group(g_old, 6, 2);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (i = 0; i < 32; i++) begin
      set_elem(g_s2, 1, i, 32, 32'h1000_0000 + i);
      set_elem(g_s1, 1, i, 32, 32'((i * 5 + 3) % 32));
      set_old_elem(g_old, 1, i, 32, 32'h2000_0000 + i);
      set_v0_bit(1, i, (i < 24) && ((i % 3) == 0));
    end
    // vm=0, vd=v4, vs2=v0 (data), vs1=v2 (index)
    w = {6'h0c, 1'b0, 5'd0, 5'd2, 3'b000, 5'd4, OPC_OP_V};
    vt = vt_of(SE32, LM2, 1'b0, 1'b0); // tu, mu
    run_engine(w, vt, 64'd24, 16'd0, 64'd0, 0);
    run_engine(w, vt, 64'd24, 16'd0, 64'd0, 1);
    begin
      int unsigned bad = 0;
      for (i = 0; i < 32; i++) begin
        logic [63:0] want;
        if ((i < 24) && ((i % 3) == 0))
          want = 64'h1000_0000 + ((i * 5 + 3) % 32);
        else
          want = 64'h2000_0000 + i;
        if (get_elem(g_dst, 1, i) !== want) bad++;
      end
      chk("masked LMUL2 vrgather uses flat v0 bits across both passes", bad == 0);
    end

    // ------------------------------------- masked LMUL2 reduction over the whole group
    clear_mem();
    make_group(g_s1, 0, 1);  // seed
    make_group(g_s2, 2, 2);  // LMUL2 source group
    make_group(g_dst, 4, 1);
    make_group(g_old, 5, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    set_elem(g_s1, 1, 0, 32, 32'd7);
    for (i = 0; i < 32; i++) begin
      set_elem(g_s2, 1, i, 32, 32'h1000 + i);
      set_v0_bit(1, i, (i == 0) || (i == 3) || (i == 10) || (i == 17) || (i == 23));
    end
    w = {6'h00, 1'b0, 5'd2, 5'd0, 3'b010, 5'd4, OPC_OP_V}; // vm=0 vredsum.vs
    vt = vt_of(SE32, LM2, 1'b1, 1'b1);
    run_engine(w, vt, 64'd24, 16'd0, 64'd0, 0);
    begin
      logic [63:0] expv;
      expv = 64'd7 + 64'h1000 + 64'h1003 + 64'h100A + 64'h1011 + 64'h1017;
      chk("masked LMUL2 vredsum uses mask bits from both source members",
          get_elem(g_dst, 1, 0) === expv);
    end

    // ------------------------------------- LMUL8 SEW8 viota: source mask crosses lane slices
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);  // source mask register
    make_group(g_dst, 4, 8); // eight destination members
    make_group(g_old, 12, 4);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    set_maskreg_bit(1, 0,   1);
    set_maskreg_bit(1, 4,   1);
    set_maskreg_bit(1, 255, 1); // last bit of lane 0's slice
    set_maskreg_bit(1, 256, 1); // first bit of lane 1's slice
    set_maskreg_bit(1, 260, 1);
    set_maskreg_bit(1, 299, 1);
    w = {6'h14, 1'b1, 5'd1, 5'd16, 3'b010, 5'd4, OPC_OP_V}; // viota.m v4, v1
    vt = vt_of(SE8, 3'b011, 1'b1, 1'b1); // LMUL8, ta/ma
    for (int unsigned p = 0; p < 8; p++)
      run_engine(w, vt, 64'd300, 16'd0, 64'd0, p);
    begin
      int unsigned bad = 0;
      for (int unsigned g = 0; g < 512; g++) begin
        logic [63:0] expv;
        int unsigned cnt;
        cnt = 0;
        for (int unsigned j = 0; j < g; j++)
          if ((j == 0) || (j == 4) || (j == 255) || (j == 256) ||
              (j == 260) || (j == 299)) cnt++;
        expv = (g < 300) ? 64'(cnt) : 64'hFF;
        if (get_elem(g_dst, 3, g) !== expv) begin
          bad++;
          if (bad < 4)
            $display("  LMUL8 viota g=%0d got=%h want=%h", g, get_elem(g_dst, 3, g), expv);
        end
      end
      chk("LMUL8 SEW8 viota reads source-mask bits across both lane slices", bad == 0);
    end

    // ---------------------------------------------------------- FP64 reductions
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    set_elem(g_s1, 0, 0, 64, 64'h3FE0_0000_0000_0000); // 0.5
    for (i = 0; i < 4; i++)
      set_elem(g_s2, 0, i, 64,
               (i == 0) ? 64'h3FF0_0000_0000_0000 : // 1.0
               (i == 1) ? 64'h4000_0000_0000_0000 : // 2.0
               (i == 2) ? 64'h4008_0000_0000_0000 : // 3.0
                          64'h4010_0000_0000_0000); // 4.0
    w = enc_vop(6'h03, F3_OPFVV, 5'd2, 5'd1, 5'd0); // vfredosum.vs
    vt = vt_of(SE64, LM1, 1'b1, 1'b1);
    run_engine(w, vt, 64'd4, 16'd0, 64'd0, 0);
    chk("FP64 vfredosum.vs sums with binary64 precision",
        get_elem(g_dst, 0, 0) == 64'h4025_0000_0000_0000); // 10.5
    w = enc_vop(6'h07, F3_OPFVV, 5'd2, 5'd1, 5'd0); // vfredmax.vs
    run_engine(w, vt, 64'd4, 16'd0, 64'd0, 0);
    chk("FP64 vfredmax.vs selects the maximum element",
        get_elem(g_dst, 0, 0) == 64'h4010_0000_0000_0000);

    // ------------------------------------- segmented reduce + broadcast, SEW32
    // Geometry here is 2 lanes x 4 granules x 2 elements = 16 elements, so an 8-element
    // segment is one whole lane slice and the register has two segments.
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (int unsigned e = 0; e < 16; e++) begin
      // Segment 0 (e 0..7) peaks at 0x305; segment 1 (e 8..15) peaks at 0x412.
      set_elem(g_s2, 1, e, 32,
               (e < 8) ? ((e == 5) ? 32'h305 : (32'h100 + e))
                       : ((e == 10) ? 32'h412 : (32'h200 + e - 8)));
    end
    m0 = perf_seg_reduce; m1 = perf_seg_broadcast; m2 = perf_source_wait;
    w = enc_seg(F6_SEGMAXU, 5'd2, 5'd1);
    vt = vt_of(SE32, LM1, 1'b1, 1'b1);
    run_engine(w, vt, 64'd16, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      logic [63:0] want;
      for (int unsigned e = 0; e < 16; e++) begin
        want = (e < 8) ? 64'h0000_0305 : 64'h0000_0412;
        if (get_elem(g_dst, 1, e) !== want) begin
          bad++;
          if (bad < 4)
            $display("  segmax e=%0d got=%h want=%h", e, get_elem(g_dst, 1, e), want);
        end
      end
      chk("segmented maxu broadcasts each segment maximum across its 8 elements", bad == 0);
      chk("segmented reduce/broadcast counters split the two phases",
          (perf_seg_reduce > m0) && (perf_seg_broadcast > m1) &&
          (perf_source_wait > m2) && (perf_seg_reduce != perf_seg_broadcast));
    end

    // Same op with VL = 8: the second segment is tail and must be agnostic ones.
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (int unsigned e = 0; e < 8; e++)
      set_elem(g_s2, 1, e, 32, (e == 6) ? 32'h7F : (32'h40 + e));
    w = enc_seg(F6_SEGMAXU, 5'd2, 5'd1);
    vt = vt_of(SE32, LM1, 1'b1, 1'b1);
    run_engine(w, vt, 64'd8, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      for (int unsigned e = 0; e < 8; e++)
        if (get_elem(g_dst, 1, e) !== 64'h0000_007F) bad++;
      for (int unsigned e = 8; e < 16; e++)
        if (get_elem(g_dst, 1, e) !== 64'hFFFF_FFFF) bad++;
      chk("segmented maxu applies tail-agnostic ones beyond VL", bad == 0);
    end

    // FP32 segment sum: exact integers, broadcast across each segment.
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (int unsigned e = 0; e < 16; e++)
      set_elem(g_s2, 1, e, 32,
               sxrv_pkg::sxrv_real_to_f32(real'((e < 8) ? (e + 1) : (e - 7))));
    w = enc_seg(F6_SEGSUMF, 5'd2, 5'd1);
    vt = vt_of(SE32, LM1, 1'b1, 1'b1);
    run_engine(w, vt, 64'd16, 16'd0, 64'd0, 0);
    begin
      int unsigned bad = 0;
      logic [63:0] want;
      want = {32'd0, sxrv_pkg::sxrv_real_to_f32(36.0)};
      for (int unsigned e = 0; e < 16; e++)
        if (get_elem(g_dst, 1, e) !== want) begin
          bad++;
          if (bad < 4)
            $display("  segsumf e=%0d got=%h want=%h", e, get_elem(g_dst, 1, e), want);
        end
      chk("segmented FP32 sum broadcasts 36.0 across each 8-element segment", bad == 0);
    end

    // Force write acceptance to slip by three cycles and verify the wait counter.
    clear_mem();
    make_group(g_s1, 0, 1);
    make_group(g_s2, 1, 1);
    make_group(g_dst, 2, 1);
    make_group(g_old, 3, 1);
    src1_g = g_s1; src2_g = g_s2; dst_g = g_dst; old_g = g_old;
    for (int unsigned e = 0; e < 16; e++) set_elem(g_s2, 1, e, 32, 32'(e + 1));
    m0 = perf_writeback_wait;
    wr_delay = 4'd3;
    w = enc_seg(F6_SEGMAXU, 5'd2, 5'd1);
    vt = vt_of(SE32, LM1, 1'b1, 1'b1);
    run_engine(w, vt, 64'd16, 16'd0, 64'd0, 0);
    chk("perm writeback wait counts three stalled write cycles",
        (perf_writeback_wait == (m0 + 32'd3)));

    $display("");
    $display("perm: checks=%0d errors=%0d", checks, errors);
    if (errors == 0) $display("PASS tb_sxrv_perm");
    else             $display("FAIL tb_sxrv_perm");
    $finish;
  end

  function automatic bit set_v0_bit_dummy(input int unsigned idx);
    return (idx == 1);
  endfunction

  initial begin
    #20000000;
    $display("FAIL tb_sxrv_perm timeout");
    $finish;
  end

endmodule
