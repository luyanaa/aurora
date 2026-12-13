// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// One SX-RV lane: its own slice of the vector register file, an integer ALU and the FP
// macro-cell.
//
// What it executes. A dispatched OP_VALU names one destination and two sources; the lane
// decodes the raw instruction (sxrv_pkg::sxrv_lane_decode) and walks its own share of the
// elements, `elems_i` of them, at one element per five to six cycles. Phase 1 does not
// mask: a lane always executes every element of its slice.
//
// Why one element at a time. The register file is 1R1W per bank, so two source operands
// cannot both be read in one cycle unless they happen to land in different banks. Rather
// than build a bank-conflict resolver into the first datapath, the FSM reads one operand
// per cycle and keeps the earlier ones in registers: R1 reads vs1, R2 reads vs2, R3 reads
// vd (fused multiply-add only), R4 is the capture slot for vd. The operand collector that
// removes this cost is a Phase 2 item and is recorded as such in reports/13; the
// functional contract of the lane is what Phase 1 has to get right.
//
// Read port sharing. The loader fills the file through a second, independent write port,
// but the store path has to read the file through the *same* read port the datapath uses.
// The arbiter gives the drain request priority: a store in flight is a fixed cadence of
// AXI beats, while the datapath can hold its element for one cycle. That is the honest
// Phase 1 model of "a store steals register-file bandwidth from compute", and it keeps
// the storage at the specified 1R1W. A read state whose request was stolen does not
// advance, and the operand capture is qualified by the datapath grant rather than by the
// raw read-valid, because the latter is also high for a drain read.
//
// FP two-phase. The macro-cell is pipelined, so the FSM enters S_FPW until the cell
// returns a result. For the behavioural build that is one cycle, for the cvfpu build it
// is more; nothing else in the lane changes between the two.

`ifndef SXRV_LANE_SV
`define SXRV_LANE_SV

module sxrv_lane #(
    parameter int unsigned LANE_ID = 0,
    parameter int unsigned REGS    = sxrv_pkg::VRF_REGS,
    parameter int unsigned ELEMS   = sxrv_pkg::ELEMS_PER_LANE
) (
    input  logic                         clk_i,
    input  logic                         rst_ni,
    input  logic                         flush_i,
    // ---------------------------------------------------------------- dispatch
    input  logic                         start_i,      // one pulse per operation
    input  logic [31:0]                  instr_i,      // the vector instruction, decoded here
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_src1_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_src2_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_dst_i,
    input  logic [sxrv_pkg::PR_BITS-1:0] pr_acc_i,     // vd's value before this operation
    input  logic [$clog2(ELEMS+1)-1:0]   elems_i,      // elements this lane executes
    output logic                         busy_o,
    output logic                         done_o,       // one pulse, one operation
    // ---------------------------------------------------------------- loader fill
    input  logic                         fill_en_i,
    input  logic [$clog2(REGS)-1:0]      fill_reg_i,
    input  logic [$clog2(ELEMS)-1:0]     fill_elem_i,
    input  logic [63:0]                  fill_data_i,
    output logic                         fill_ready_o,
    // ---------------------------------------------------------------- store drain
    // Synchronous read: request with drain_en_i, data is on drain_data_o one cycle later.
    input  logic                         drain_en_i,
    input  logic [$clog2(REGS)-1:0]      drain_reg_i,
    input  logic [$clog2(ELEMS)-1:0]     drain_elem_i,
    output logic                         drain_valid_o,
    output logic [63:0]                  drain_data_o,
    // ---------------------------------------------------------------- status
    output logic [31:0]                  perf_elem_o   // elements written, for the report
);

  localparam int unsigned EW = $clog2(ELEMS);
  localparam int unsigned CW = $clog2(ELEMS + 1);

  typedef enum logic [3:0] {
    S_IDLE = 4'd0,
    S_R1   = 4'd1,   // read vs1
    S_R2   = 4'd2,   // capture vs1, read vs2
    S_R3   = 4'd3,   // capture vs2, read vd (fused multiply-add only)
    S_R4   = 4'd4,   // capture vd
    S_EXEC = 4'd5,   // compute, or hand to the FP macro-cell
    S_FPW  = 4'd6,   // wait for the FP macro-cell
    S_WB   = 4'd7,   // write the element back
    S_DONE = 4'd8
  } state_e;

  state_e                     state_q, state_d;
  sxrv_pkg::lane_op_e         op_q, op_d;
  logic [CW-1:0]              elem_q, elem_d;
  logic [CW-1:0]              elems_q;
  logic [EW-1:0]              idx_q;
  logic [63:0]                q1, q2, q3;
  logic [63:0]                res_q, res_d;
  logic                       busy_q, done_q;
  logic [31:0]                perf_q;

  // Register-file ports
  logic                       rd_en;
  logic [sxrv_pkg::PR_BITS-1:0] rd_reg;
  logic [EW-1:0]              rd_elem;
  logic [63:0]                rd_data;

  logic                       wr0_en;
  logic [63:0]                wr0_data;
  logic                       wr0_ready;

  logic                       drain_q;
  logic                       datapath_rd_q;
  logic                       vrf_rd_valid;   // the file's read-valid, used by a check only

  assign idx_q = EW'(elem_q);

  // -----------------------------------------------------------------------------
  // Register file
  // -----------------------------------------------------------------------------
  sxrv_vrf #(
      .BANKS (sxrv_pkg::VRF_BANKS),
      .REGS  (REGS),
      .ELEMS (ELEMS)
  ) i_vrf (
      .clk_i       (clk_i),
      .rst_ni      (rst_ni),
      .rd_en_i     (rd_en),
      .rd_reg_i    (rd_reg[$clog2(REGS)-1:0]),
      .rd_elem_i   (rd_elem),
      .rd_valid_o  (vrf_rd_valid),
      .rd_data_o   (rd_data),
      .wr0_en_i    (wr0_en),
      .wr0_reg_i   (pr_dst_i[$clog2(REGS)-1:0]),
      .wr0_elem_i  (idx_q),
      .wr0_data_i  (wr0_data),
      .wr0_ready_o (wr0_ready),
      .wr1_en_i    (fill_en_i),
      .wr1_reg_i   (fill_reg_i),
      .wr1_elem_i  (fill_elem_i),
      .wr1_data_i  (fill_data_i),
      .wr1_ready_o (fill_ready_o)
  );

  // -----------------------------------------------------------------------------
  // Read-port arbitration between the store drain and the datapath
  // -----------------------------------------------------------------------------
  always_comb begin
    rd_en   = 1'b0;
    rd_reg  = '0;
    rd_elem = '0;
    // The drain path owns the port whenever it asks for it.
    if (drain_en_i) begin
      rd_en   = 1'b1;
      rd_reg  = sxrv_pkg::PR_BITS'(drain_reg_i);
      rd_elem = drain_elem_i;
    end else begin
      unique case (state_q)
        S_R1:   begin rd_en = 1'b1; rd_reg = pr_src1_i; rd_elem = idx_q; end
        S_R2:   begin rd_en = 1'b1; rd_reg = pr_src2_i; rd_elem = idx_q; end
        S_R3:   begin
          if (op_q == sxrv_pkg::LOP_FFMA) begin
            rd_en  = 1'b1;
            rd_reg = pr_acc_i;   // the accumulator, not the freshly allocated destination
            rd_elem = idx_q;
          end
        end
        default: ;
      endcase
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      drain_q       <= 1'b0;
      datapath_rd_q <= 1'b0;
    end else begin
      // One cycle of latency, no skid buffer: the storage already registers the read, so
      // the drained element is on rd_data in the cycle after the request.
      drain_q       <= drain_en_i;
      datapath_rd_q <= rd_en && !drain_en_i;
    end
  end

  assign drain_valid_o = drain_q;
  assign drain_data_o  = rd_data;

  // -----------------------------------------------------------------------------
  // FP macro-cell
  // -----------------------------------------------------------------------------
  logic        fp_valid, fp_ready, fp_valid_o;
  logic [1:0]  fp_op;
  logic [63:0] fp_a, fp_b, fp_c, fp_result;
  logic [4:0]  fp_status;
  logic        fp_req_q;

  assign fp_op = (op_q == sxrv_pkg::LOP_FSUB) ? 2'b01 :
                 (op_q == sxrv_pkg::LOP_FMUL) ? 2'b10 :
                 (op_q == sxrv_pkg::LOP_FFMA) ? 2'b11 : 2'b00;
  assign fp_a  = q2;     // a * b + c  ==  vs2 * vs1 + vd
  assign fp_b  = q1;
  assign fp_c  = q3;

  sxrv_fp_macro u_fp (
      .clk_i    (clk_i),
      .rst_ni   (rst_ni),
      .flush_i  (flush_i),
      .valid_i  (fp_valid),
      .ready_o  (fp_ready),
      .op_i     (fp_op),
      .fmt_i    (1'b0),     // Phase 1 lane is binary64; binary32 is a Phase 2 widening
      .a_i      (fp_a),
      .b_i      (fp_b),
      .c_i      (fp_c),
      .valid_o  (fp_valid_o),
      .ready_i  (1'b1),
      .result_o (fp_result),
      .status_o (fp_status)
  );

  // -----------------------------------------------------------------------------
  // Element ALU (integer)
  // -----------------------------------------------------------------------------
  function automatic logic [63:0] int_alu(input sxrv_pkg::lane_op_e op,
                                          input logic [63:0] a,
                                          input logic [63:0] b);
    unique case (op)
      sxrv_pkg::LOP_ADD: int_alu = a + b;
      sxrv_pkg::LOP_SUB: int_alu = a - b;
      sxrv_pkg::LOP_AND: int_alu = a & b;
      sxrv_pkg::LOP_OR:  int_alu = a | b;
      sxrv_pkg::LOP_XOR: int_alu = a ^ b;
      sxrv_pkg::LOP_MUL: int_alu = a * b;
      default:           int_alu = a;
    endcase
  endfunction

  // -----------------------------------------------------------------------------
  // FSM: one operand per cycle, capture after each read, then compute
  // -----------------------------------------------------------------------------
  always_comb begin
    state_d  = state_q;
    elem_d   = elem_q;
    op_d     = op_q;
    res_d    = res_q;
    fp_valid = 1'b0;
    wr0_en   = 1'b0;
    wr0_data = res_q;
    done_q   = 1'b0;

    unique case (state_q)
      S_IDLE: begin
        if (start_i) state_d = S_R1;
      end

      // A read state advances only if the read was actually granted: when the store
      // drain owns the port this cycle, hold and retry.
      S_R1: if (!drain_en_i) state_d = S_R2;

      S_R2: if (!drain_en_i) state_d = S_R3;

      S_R3: if (!drain_en_i) state_d = (op_q == sxrv_pkg::LOP_FFMA) ? S_R4 : S_EXEC;

      S_R4: if (!drain_en_i) state_d = S_EXEC;

      S_EXEC: begin
        if (sxrv_pkg::sxrv_lane_is_fp(op_q)) begin
          if (!fp_req_q && fp_ready) begin
            fp_valid = 1'b1;
            state_d  = S_FPW;
          end else if (fp_req_q) begin
            state_d  = S_FPW;
          end
        end else begin
          // RVV operand order: the primary source is vs2, so sub is vs2 - vs1. The FP
          // macro-cell below is wired the same way (a_i = q2, b_i = q1); the two paths
          // must agree or the integer and floating-point suites would disagree about
          // which register is the minuend.
          res_d   = int_alu(op_q, q2, q1);
          state_d = S_WB;
        end
      end

      S_FPW: begin
        if (fp_valid_o) begin
          res_d   = fp_result;
          state_d = S_WB;
        end
      end

      S_WB: begin
        wr0_en = 1'b1;
        if (wr0_ready) begin
          if (elem_q + 1'b1 >= elems_q) state_d = S_DONE;
          else begin
            elem_d  = elem_q + 1'b1;
            state_d = S_R1;
          end
        end
      end

      S_DONE: begin
        done_q  = 1'b1;
        state_d = S_IDLE;
      end

      default: state_d = S_IDLE;
    endcase
  end

  // -----------------------------------------------------------------------------
  // Sequential: state, operand capture, counters
  // -----------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q  <= S_IDLE;
      elem_q   <= '0;
      elems_q  <= '0;
      op_q     <= sxrv_pkg::LOP_NONE;
      q1       <= '0;
      q2       <= '0;
      q3       <= '0;
      res_q    <= '0;
      busy_q   <= 1'b0;
      perf_q   <= '0;
      fp_req_q <= 1'b0;
      done_o   <= 1'b0;
    end else begin
      done_o <= done_q;
      if (flush_i) begin
        state_q  <= S_IDLE;
        busy_q   <= 1'b0;
        fp_req_q <= 1'b0;
        elem_q   <= '0;
      end else begin
        state_q <= state_d;
        elem_q  <= elem_d;
        op_q    <= op_d;
        res_q   <= res_d;

        // Capture the operand whose read was granted in the previous cycle. Qualified by
        // datapath_rd_q, not by the file's read-valid: that signal is also high when the
        // store drain performed the read.
        if (datapath_rd_q && state_q == S_R2) q1 <= rd_data;
        if (datapath_rd_q && state_q == S_R3) q2 <= rd_data;
        if (datapath_rd_q && state_q == S_R4) q3 <= rd_data;

        // Macro-cell handshake.
        if (state_q == S_EXEC && fp_valid) fp_req_q <= 1'b1;
        if (state_q == S_FPW && fp_valid_o) fp_req_q <= 1'b0;

        if (start_i && state_q == S_IDLE) begin
          elems_q <= elems_i;
          elem_q  <= '0;
          op_q    <= sxrv_pkg::sxrv_lane_decode(instr_i);
          busy_q  <= elems_i != '0;
        end

        if (wr0_en && wr0_ready) perf_q <= perf_q + 32'd1;
        if (state_q == S_DONE) busy_q <= 1'b0;
      end
    end
  end

  assign busy_o      = busy_q;
  assign perf_elem_o = perf_q;

  // -----------------------------------------------------------------------------
  // Simulation checks
  // -----------------------------------------------------------------------------
  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni && !flush_i) begin
      if (start_i && state_q != S_IDLE)
        $error("sxrv_lane %0d: start while busy", LANE_ID);
      if (state_q == S_WB && wr0_en && 6'(idx_q) >= elems_q)
        $error("sxrv_lane %0d: writing element %0d past elems %0d", LANE_ID, idx_q, elems_q);
      if (start_i && sxrv_pkg::sxrv_lane_decode(instr_i) == sxrv_pkg::LOP_NONE)
        $error("sxrv_lane %0d: dispatched an instruction the lane cannot decode", LANE_ID);
      // Every granted datapath read must produce a read-valid on the following cycle.
      if (datapath_rd_q && !vrf_rd_valid)
        $error("sxrv_lane %0d: granted read without read-valid", LANE_ID);
    end
  end
  // synopsys translate_on

endmodule

`endif
