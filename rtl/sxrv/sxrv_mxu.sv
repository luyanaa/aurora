// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The matrix unit: `vmmacc.k32` decoded onto `sxrv_mx_block`.
//
// What this closes. Since Phase 1 the MXU port has been answered by `sxrv_fu_null`: every
// `vmmacc` reached the dispatcher, was accepted, and came back as an illegal-instruction fault.
// That is the right answer for a unit that is not in silicon and the wrong one for a unit that
// is: this module is the FU contract on one side and the block on the other, so the enumeration,
// the queue, the scoreboard and the completion protocol are exercised by an operation that
// actually computes. Nothing outside this file changes: `sxrv_backend` names `sxrv_mxu` on the
// `FU_MXU` port and the sequencer cannot tell the difference except by the result.
//
// ---------------------------------------------------------------------------------------
// The encoding, as decoded here
//
//   bits   field   meaning
//   31:26  funct6  000000          (custom-1, funct3 = 000, opcode 0x2B: in `sxrv_pkg`)
//   25     vm       1 only          there is no masked form yet (a mask over an accumulator
//                                  tile is a schedule, not a predicate: see reports/16)
//   24:22  fmt      MXF_*          0 tf32, 1 bf16, 2 fp16, 3 fp8, 4 int8; 5..7 reserved
//   19:15  k        words per pass 1..8 (0 and 9..31 are not operations)
//   11:7   tile     tile index     0 only for now: one accumulator tile is in silicon
//
// k is the number of 32-bit operand words the pass runs, i.e. the depth of the inner loop, and
// it is *words*, not elements: one word is four FP8 products at one rounding (`sxrv_mx_pe`), so
// k = 8 with FP8 is a 32-deep dot product at eight roundings. The accumulator's M and N come
// from the tile shape and from `vl`, not from the instruction: A's rows are the tile's rows,
// B's columns are `vl` of them. That is the deliberate asymmetry with the Zvt descriptor that
// reports/16 argues for - the tile is a machine state, the M/N window is per-instruction - and
// the M tail is the piece this decoder does not carry yet (see "what is not here").
//
// ---------------------------------------------------------------------------------------
// Faults
//
// Every condition above that is not an operation completes with fault = 1, cause = 2 (illegal
// instruction) and the instruction word in tval, which is exactly what `sxrv_fu_null` reports
// and what makes `tb_sxrv_core`'s T5 still pass without a line of its own changing: that test's
// `vmmacc` encodes k = 32, which the 5-bit field truncates to 0, and 0 words is not a pass.
//
//   k == 0, k > 8            no operation to run
//   fmt > 4                  reserved format
//   vm == 0                  no masked form
//   tile != 0                one tile in silicon
//   op != OP_VMMACC          a misrouted dispatch; the assert in `sxrv_backend` covers it too
//
// `vl == 0` is *not* a fault and *not* the block's "tail = 0 means all". vl = 0 is a legal
// configuration with nothing to do, so the unit completes at once with fault = 0 - and it must
// never reach the block, because `sxrv_mx_block` reads n_tail = 0 as "every column" and a
// vl = 0 that got through would overwrite the whole tile. That collision is the reason the
// decode has a no-op path at all, and it is the trap this comment is here to keep visible.
//
// ---------------------------------------------------------------------------------------
// The operand feed is not the streaming interface
//
// The accumulator array consumes A's column for step s and B's row for step s in the same
// cycle, one 32-bit word per element: 2 x N words = 256 B at N = 32, every cycle of the pass,
// with no gap and no handshake - the block cannot stall, because a stall in the middle of a
// 32-deep k loop means the tile's shadow is held across it.
//
// Something has to buffer that, so this module owns a panel store: `a_panel_q[step]` and
// `b_panel_q[step]`, KMAX = 8 steps, written one whole panel beat at a time (an A column and a
// B row together) and read combinationally at `step_o`. At N = 32 that is 2 x 8 x 32 x 32 bits =
// 2 KiB of flops. It is a placeholder with a purpose: it is the *port* the streaming module has
// to drive, the rate it has to sustain (one beat per step, 128 B of A and 128 B of B), and the
// amount of slack the schedule currently has (a whole pass, which is why `vmmacc` is not yet
// limited by where its operands come from). Reports/16 section 16.7 does the arithmetic:
// 256 B/cycle from a K-major register layout is one SPM bank row of A and one of B, and the
// module that will drive `op_wr_*` is the one that reads them, not this one.
//
// In `sxrv_backend` the port is tied off (op_wr_en = 0), so the panels are zero and a legal
// `vmmacc` in the CPU today computes C += 0 - a pass that leaves the tile exactly as it found
// it. That is not a stub that lies: the tile is unreachable (`vld.acc` still decodes to HBLSU,
// see below), so there is no way for software to read a wrong answer out of it, and the moment
// the feed lands the tie-off is one assignment and this comment.
//
// ---------------------------------------------------------------------------------------
// What is not here, and what each omission costs
//
//   * The M window. `m_tail_i` is tied to 0 ("all rows"), so a pass always covers every row of
//     the tile. M is the row count of the *tile*, not of the operation, which is legal but
//     wasteful for a 16-row right-hand side in a 32-row tile. The fix is a descriptor in rs1
//     (the Zvt answer) or a second immediate; both are one field and one port.
//   * The accumulator readback is wired to `tile_rd_*` and not driven. `vld.acc` / `vst.acc`
//     decode to `FU_HBLSU` in `sxrv_pkg`, so the tile's `.h`/`.v` path belongs to the
//     load-store unit and not to this one. Until that is routed, the tile is write-only state:
//     arithmetic inside, nothing out. This is the largest hole in the matrix story and it is
//     the one reports/16 puts first.
//   * No VRF port. `writes_vreg` is 0 for `vmmacc` by decode: the result is the tile. The
//     operand side never reads the VRF either, which is what makes the panel store the honest
//     placeholder rather than a shortcut around arbitration the VFU already owns.

`ifndef SXRV_MXU_SV
`define SXRV_MXU_SV

module sxrv_mxu #(
    // Accumulator rows and columns. Square, because the banked tile behind it is
    // (`sxrv_mx_acc` has one read port of one width for rows and columns alike, so a
    // rectangular tile would need a stride this module cannot supply), and a power of two,
    // because the bank is `r ^ c`. 8 is what the benches build; 32 is the die (reports/04)
    // and `make mx-elab` is what proves that shape.
    parameter int unsigned N   = 8,
    // Elements per word the array is built for. The format in flight may use fewer (tf32 uses
    // one of four): the unpack zeroes the slots a format does not use, so the parameter is the
    // array's width and not a constraint on `fmt`.
    parameter int unsigned EPW = 4
) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    // The kill, shared with every other unit: a redirect, a fault recovery or an external
    // flush. It abandons the pass in flight and nothing else - the accumulator tile is
    // architectural state and survives it.
    input  logic                    flush_i,
    // ------------------------------------------------------------------ dispatch
    input  logic                    disp_valid_i,
    output logic                    disp_ready_o,
    input  sxrv_pkg::disp_req_t     disp_req_i,
    output logic                    done_valid_o,
    output sxrv_pkg::done_t         done_o,
    output logic [31:0]             perf_done_o,
    // ------------------------------------------------------------------ operand feed
    // One panel beat: A's column for step `op_wr_step_i` and B's row for the same step, one
    // 32-bit word per element. This is the streaming module's port; see the header for what it
    // has to sustain and why it is a buffer instead of a handshake.
    input  logic                    op_wr_en_i,
    input  logic [2:0]              op_wr_step_i,
    input  logic [N-1:0][31:0]      op_wr_a_i,
    input  logic [N-1:0][31:0]      op_wr_b_i,
    // ------------------------------------------------------------------ accumulator readback
    // The tile's `.h`/`.v` path, passed straight to the banked tile by the block while it is
    // idle. Not routed from anywhere yet (`vld.acc` is HBLSU's), which is why the backend ties
    // it off; a bench reads the tile through it.
    input  logic                    tile_rd_en_i,
    input  logic                    tile_rd_sel_i,
    input  logic [$clog2(N)-1:0]    tile_rd_idx_i,
    output logic [N-1:0][31:0]      tile_rd_data_o,
    // ------------------------------------------------------------------ observation
    output logic                    busy_o,
    output logic [N-1:0][N-1:0][31:0] tile_o,   // the active shadow, for a bench
    output logic [31:0]             perf_cycles_o
);

  import sxrv_pkg::*;
  import sxrv_mx_pkg::*;

  localparam int unsigned NB    = $clog2(N);
  localparam int unsigned TB    = $clog2(N + 1);   // the tail ports are 0..N
  // Words per pass. The k field is 5 bits and this is the range that is an operation; the block
  // clamps to the same number, which is why a decoder that let 9 through would still compute
  // 8 steps - and silently truncate a kernel instead of faulting on it.
  localparam int unsigned KMAX  = 8;

  typedef enum logic [1:0] {
    S_IDLE   = 2'd0,
    S_START  = 2'd1,   // hand the operation to the block
    S_RUN    = 2'd2,   // load, k steps, store
    S_REPORT = 2'd3    // one completion, fault or not
  } state_e;

  state_e              state_q;
  logic [IDX_W-1:0]    idx_q;
  logic [XID_W-1:0]    xid_q;
  logic [31:0]         instr_q;
  logic                fault_q;
  logic [3:0]          k_q;
  mx_fmt_e             fmt_q;
  logic [TB-1:0]       n_tail_q;
  logic [31:0]         perf_q;

  // ------------------------------------------------------------------ decode
  // Purely combinational on the incoming request: the accept cycle is the only cycle the
  // instruction word is guaranteed to be on the port.
  logic [4:0]  k_f;
  logic [2:0]  fmt_f;
  logic [4:0]  tile_f;
  logic        vm_f;
  logic        illegal_f;
  logic        noop_f;
  logic [TB-1:0] n_tail_f;

  assign k_f    = disp_req_i.instr[19:15];
  assign fmt_f  = disp_req_i.instr[24:22];
  assign tile_f = disp_req_i.instr[11:7];
  assign vm_f   = disp_req_i.instr[25];

  // A predicate the decode cannot honour is an illegal instruction, not a silently different
  // operation: `uses_mask` is checked as well as vm, because the two come from different places
  // (the instruction and the decoder's idea of it) and they can only disagree by a bug.
  assign illegal_f = (disp_req_i.op != OP_VMMACC) ||
                     (k_f == 5'd0) || (k_f > 5'(KMAX)) ||
                     (fmt_f > 3'(MXF_INT8)) ||
                     !vm_f || (tile_f != 5'd0) ||
                     disp_req_i.uses_mask;

  // vl is the column count of the pass. A vl past the tile is the whole tile, and vl = 0 is the
  // no-op that must not reach the block (n_tail = 0 there means "all columns").
  assign noop_f   = (disp_req_i.vl == 64'd0);
  assign n_tail_f = (disp_req_i.vl >= 64'(N)) ? TB'(N) : TB'(disp_req_i.vl[TB-1:0]);

  // ------------------------------------------------------------------ the panel store
  // No reset: an operand panel is data, not state, and 2 KiB of flops with a reset is 2 KiB of
  // extra fan-out on a signal that already reaches every PE. A pass that starts before its
  // panels are written computes with whatever the last pass left there, which is a schedule
  // property the streaming module has to respect - and the same property the tile has.
  logic [KMAX-1:0][N-1:0][31:0] a_panel_q;
  logic [KMAX-1:0][N-1:0][31:0] b_panel_q;

  always_ff @(posedge clk_i) begin
    if (op_wr_en_i) begin
      a_panel_q[op_wr_step_i] <= op_wr_a_i;
      b_panel_q[op_wr_step_i] <= op_wr_b_i;
    end
  end

  // ------------------------------------------------------------------ the block and its tile
  logic               mx_start;
  logic               mx_busy;
  logic               mx_done;
  logic [3:0]         mx_step;
  logic [N-1:0][31:0] mx_a;
  logic [N-1:0][31:0] mx_b;
  logic               acc_wr_en;
  logic [NB-1:0]      acc_wr_row;
  logic [N-1:0][31:0] acc_wr_data;
  logic               acc_rd_en;
  logic               acc_rd_sel;
  logic [NB-1:0]      acc_rd_idx;
  logic [N-1:0][31:0] acc_rd_data;

  assign mx_start = (state_q == S_START);
  assign mx_a     = a_panel_q[mx_step];
  assign mx_b     = b_panel_q[mx_step];

  sxrv_mx_block #(
      .RM (N),
      .RN (N),
      .EPW(EPW)
  ) i_block (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .flush_i      (flush_i),
      .start_i      (mx_start),
      .fmt_i        (fmt_q),
      .k_i          (k_q),
      // The M window is the whole tile until the descriptor lands; 0 is the block's "all".
      .m_tail_i     ('0),
      .n_tail_i     (n_tail_q),
      .busy_o       (mx_busy),
      .done_o       (mx_done),
      .step_o       (mx_step),
      .a_i          (mx_a),
      .b_i          (mx_b),
      .acc_wr_en_o  (acc_wr_en),
      .acc_wr_row_o (acc_wr_row),
      .acc_wr_data_o(acc_wr_data),
      .acc_rd_en_o  (acc_rd_en),
      .acc_rd_sel_o (acc_rd_sel),
      .acc_rd_idx_o (acc_rd_idx),
      .acc_row_i    (acc_rd_data),
      // The column data of a `.v` read is the same port: one read port, one width, because the
      // tile is square.
      .acc_col_i    (acc_rd_data),
      .tile_rd_en_i (tile_rd_en_i),
      .tile_rd_sel_i(tile_rd_sel_i),
      .tile_rd_idx_i(tile_rd_idx_i),
      .tile_o       (tile_o),
      .perf_cycles_o(perf_cycles_o)
  );

  // The bank-conflict view of the tile port is `sxrv_mx_acc`'s own observation output: the acc
  // bench reads it, nothing here does. Declared as a sink rather than left as an open pin, which
  // is what PINCONNECTEMPTY is right to complain about - an unconnected output is a signal
  // nobody is listening to, and saying so here is cheaper than suppressing the warning.
  /* verilator lint_off UNUSEDSIGNAL */
  logic [N-1:0][NB-1:0] acc_bank_sink;
  /* verilator lint_on UNUSEDSIGNAL */

  sxrv_mx_acc #(
      .N (N),
      .DW(32)
  ) i_acc (
      .clk_i     (clk_i),
      .rst_ni    (rst_ni),
      .wr_en_i   (acc_wr_en),
      .wr_row_i  (acc_wr_row),
      .wr_data_i (acc_wr_data),
      .rd_en_i   (acc_rd_en),
      .rd_sel_i  (acc_rd_sel),
      .rd_idx_i  (acc_rd_idx),
      .rd_data_o (acc_rd_data),
      .rd_bank_o (acc_bank_sink)
  );

  assign tile_rd_data_o = acc_rd_data;

  // ------------------------------------------------------------------ dispatch and completion
  assign disp_ready_o = (state_q == S_IDLE);
  assign busy_o       = (state_q != S_IDLE) || mx_busy;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q      <= S_IDLE;
      idx_q        <= '0;
      xid_q        <= '0;
      instr_q      <= '0;
      fault_q      <= 1'b0;
      k_q          <= 4'd1;
      fmt_q        <= MXF_FP8;
      n_tail_q     <= '0;
      perf_q       <= '0;
      done_valid_o <= 1'b0;
      done_o       <= '0;
    end else begin
      done_valid_o <= 1'b0;
      done_o       <= '0;
      if (flush_i) begin
        // The pass in flight is abandoned whole. The block returns to S_IDLE without storing,
        // so a killed `vmmacc` leaves the accumulator tile exactly as it was: half a dot product
        // is not an intermediate state, it is arithmetic nobody asked for. The completion is
        // suppressed with the state, because the entry this would have completed is the entry
        // the kill already removed.
        state_q <= S_IDLE;
      end else begin
        case (state_q)
          S_IDLE: begin
            if (disp_valid_i && disp_ready_o) begin
              idx_q    <= disp_req_i.idx;
              xid_q    <= disp_req_i.xid;
              instr_q  <= disp_req_i.instr;
              fault_q  <= illegal_f;
              k_q      <= 4'(k_f);
              fmt_q    <= mx_fmt_e'(fmt_f);
              n_tail_q <= n_tail_f;
              state_q  <= (illegal_f || noop_f) ? S_REPORT : S_START;
            end
          end
          // One cycle between the accept and the block's start, because the block samples the
          // shape on the start cycle and the fields are registered here.
          S_START: state_q <= S_RUN;
          S_RUN: begin
            if (mx_done) state_q <= S_REPORT;
          end
          S_REPORT: begin
            done_valid_o <= 1'b1;
            done_o.idx   <= idx_q;
            done_o.xid   <= xid_q;
            done_o.data  <= '0;
            done_o.fault <= fault_q;
            // 2 = illegal instruction. A unit that reports a fault without a cause has it read
            // as an access fault at retirement, which is the one thing a decoder's fault must
            // never look like.
            done_o.cause <= fault_q ? 4'd2 : 4'd0;
            // The matrix unit raises no FP flags: every rounding is RNE by construction and
            // overflow saturates rather than flagging (`sxrv_mx_pe`).
            done_o.flags <= '0;
            done_o.tval  <= fault_q ? {32'h0, instr_q} : '0;
            perf_q       <= perf_q + 32'd1;
            state_q      <= S_IDLE;
          end
          default: state_q <= S_IDLE;
        endcase
      end
    end
  end

  assign perf_done_o = perf_q;

  // synopsys translate_off
  initial begin
    if ((N < 2) || ((N & (N - 1)) != 0))
      $fatal(1, "sxrv_mxu: N = %0d is not a power of two, and the tile's bank is r ^ c", N);
    if (EPW < 1 || EPW > 8)
      $fatal(1, "sxrv_mxu: EPW = %0d is outside 1..8 (`sxrv_mx_pe`'s word)", EPW);
  end
  // synopsys translate_on

endmodule

`endif // SXRV_MXU_SV
