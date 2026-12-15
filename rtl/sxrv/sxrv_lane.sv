// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// One SX-RV lane: its own slice of the vector register file, an operand collector, an
// integer ALU and the FP macro-cell.
//
// What changed from Phase 1, and why. The Phase 1 lane read one operand per cycle, because
// the file had a single read port, and it indexed the banks with the word index, which made
// every operand of one element land in the same bank. A three-operand instruction cost
// about five cycles per element. This lane reads all three operands in the same cycle -
// vs1, vs2 and vd's old mapping, which the fused multiply-add and the tail merge both need
// - and the file has four read ports with a register-rotated bank hash (sxrv_vrf).
//
// The collector. Three ports over eight banks is not a guarantee: two registers whose
// indices differ by a multiple of eight want the same bank, and a fixed priority would then
// deny one operand forever. The collector removes that failure mode instead of pretending
// it cannot happen: it requests only the operands it does not yet hold, captures whatever
// arrived, and retries the rest next cycle. A denied operand is therefore alone when it
// retries, so it always wins, and no reachable state livelocks. When the hash works - the
// common case - all three arrive together and the element is computed and written in the
// cycle the data lands, which is one element per cycle. perf_stall_o counts the cycles lost
// to the rare case, so the claim is measured rather than asserted.
//
// Tail merge, and why it became cheap. RVV's vta = 0 requires elements at or past vl to
// keep their previous value. Phase 1 wrote whole 32-element slices into a freshly renamed
// register and therefore had to declare the tail undefined. With vd's old mapping read
// every cycle anyway, the merge is one multiplexer: an element whose index is >= vl writes
// the accumulator instead of the result, and a lane whose whole slice is past vl
// degenerates into a copy - which is exactly what tail-undisturbed means. vta = 1
// (vtype bit 6) skips the copy and leaves the tail undefined, as the architecture allows.
//
// Floating point. The macro-cell is single-entry, so an FP operation holds the collector
// while it is in flight: the operands go to the cell, no new element is requested, and the
// result is written when the cell returns it. FP element throughput is therefore the cell's,
// not the lane's - an honest statement, because how many FMA units a lane gets is a Phase 3
// area decision. The cell samples its operands on the accept edge, so it is fed the operand
// selected this cycle rather than a registered copy; feeding registers shifted every result
// by one element, which is one of the defects reports/14 records.
//
// Draining for a store. The drain has its own read port and the highest bank priority,
// because its interface is "request now, data next cycle" with no retry. It therefore costs
// the datapath bank bandwidth rather than a port - the honest model of "a store costs
// register-file bandwidth", one level lower than Phase 1's port-level model.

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
    input  logic [$clog2(ELEMS+1)-1:0]   elems_i,      // elements this lane computes
    input  logic                         vta_i,        // vtype[6]: 1 = tail agnostic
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
    output logic [31:0]                  perf_elem_o,   // elements written, tail copies included
    output logic [31:0]                  perf_compute_o,// elements actually computed
    output logic [31:0]                  perf_stall_o   // cycles lost to a denied bank read
);

  localparam int unsigned EW = $clog2(ELEMS);
  localparam int unsigned CW = $clog2(ELEMS + 1);
  localparam int unsigned NP = sxrv_pkg::VRF_RD_PORTS;

  localparam int unsigned P_VS1 = sxrv_pkg::RD_PORT_VS1;
  localparam int unsigned P_VS2 = sxrv_pkg::RD_PORT_VS2;
  localparam int unsigned P_ACC = sxrv_pkg::RD_PORT_ACC;
  localparam int unsigned P_DRN = sxrv_pkg::RD_PORT_DRAIN;
  // The collector owns three of the four ports; the drain owns the fourth.
  localparam int unsigned OP_PORTS = 3;

  // -----------------------------------------------------------------------------
  // Operation state
  // -----------------------------------------------------------------------------
  sxrv_pkg::lane_op_e op_q;
  logic [CW-1:0]      walk_q;        // elements to write: computed ones plus the tail
  logic [CW-1:0]      compute_q;     // elements below vl

  // -----------------------------------------------------------------------------
  // Collector: the element being gathered
  // -----------------------------------------------------------------------------
  logic               collect_q;     // an element is being collected
  logic [EW-1:0]      elem_q;        // which one
  logic [OP_PORTS-1:0] opv_q;        // operands already captured
  logic [OP_PORTS-1:0][63:0] opd_q;  // and their values

  // -----------------------------------------------------------------------------
  // FP in flight
  // -----------------------------------------------------------------------------
  logic               fp_busy_q;
  logic               fp_en_q;
  logic [EW-1:0]      fp_elem_q;
  logic [63:0]        fp_c_q;

  // -----------------------------------------------------------------------------
  // Write hold: one element waiting for a write port the loader is using
  // -----------------------------------------------------------------------------
  logic               hold_valid_q;
  logic               hold_en_q;     // the parked element is a computed one, not a copy
  logic [63:0]        hold_data_q;
  logic [EW-1:0]      hold_elem_q;

  logic [31:0]        perf_q, comp_q, stall_q;

  // Register-file ports
  logic [NP-1:0]                        rd_en;
  logic [NP-1:0][$clog2(REGS)-1:0]      rd_reg;
  logic [NP-1:0][EW-1:0]                rd_elem;
  logic [NP-1:0]                        rd_gnt, rd_valid;
  logic [NP-1:0][63:0]                  rd_data;

  logic          wr0_en, wr1_en;
  logic          wr0_ready, wr1_ready;
  logic [63:0]   wr0_data;
  logic [EW-1:0] wr0_elem;

  // -----------------------------------------------------------------------------
  // Flow control
  // -----------------------------------------------------------------------------
  logic               is_fp_op, dat_en, fp_done;
  logic               element_done;
  logic [CW-1:0]      elem_next;

  assign elem_next    = CW'(elem_q) + 1'b1;
  logic               all_here;      // every operand of this element is available
  logic               issue_next;    // start the next element in the cycle this one ends
  logic [OP_PORTS-1:0] opv_now;      // captured now or arriving now
  logic [OP_PORTS-1:0] req;          // operands this cycle's request covers
  logic [OP_PORTS-1:0] req_q;        // ... and the mask issued last cycle

  assign is_fp_op = sxrv_pkg::sxrv_lane_is_fp(op_q);
  assign dat_en   = 32'(elem_q) < 32'(compute_q);
  assign fp_done  = fp_busy_q && fp_valid_o;

  // Ask only for what is neither held nor arriving. That is what makes the collector
  // deadlock-free: a denied operand retries alone and therefore wins its bank.
  // `issue_next` keeps the element rate at one per cycle: the request for element E+1 goes
  // out in the very cycle element E completes, so its data arrives as E retires instead of a
  // cycle later. Without it every element costs two cycles with the banks perfectly free -
  // the measured difference between 33 and 64 cycles for a 32-element add.
  assign issue_next = element_done && (elem_next < walk_q);

  // Requests cover either the operands still missing for this element, or all three for the
  // next one.
  assign req      = issue_next ? {OP_PORTS{1'b1}}
                               : ({OP_PORTS{collect_q}} & ~opv_q & ~rd_valid[OP_PORTS-1:0]);
  // The data arriving this cycle answers *last* cycle's request, so both the capture and
  // the operand select are qualified by req_q. Qualifying them by this cycle's req instead
  // drops the operands that arrived while the missing one retried, and the collector then
  // waits for data it has already received.
  assign opv_now  = opv_q | (rd_valid[OP_PORTS-1:0] & req_q);
  assign all_here = collect_q && (&opv_now);

  // -----------------------------------------------------------------------------
  // Register file
  // -----------------------------------------------------------------------------
  assign rd_en[P_DRN]   = drain_en_i;
  assign rd_reg[P_DRN]  = $clog2(REGS)'(drain_reg_i);
  assign rd_elem[P_DRN] = drain_elem_i;

  logic [EW-1:0] req_elem;
  assign req_elem = issue_next ? EW'(elem_next) : elem_q;

  assign rd_en[P_VS1]   = req[0];
  assign rd_reg[P_VS1]  = $clog2(REGS)'(pr_src1_i);
  assign rd_elem[P_VS1] = req_elem;
  assign rd_en[P_VS2]   = req[1];
  assign rd_reg[P_VS2]  = $clog2(REGS)'(pr_src2_i);
  assign rd_elem[P_VS2] = req_elem;
  assign rd_en[P_ACC]   = req[2];
  assign rd_reg[P_ACC]  = $clog2(REGS)'(pr_acc_i);
  assign rd_elem[P_ACC] = req_elem;

  sxrv_vrf #(
      .BANKS    (sxrv_pkg::VRF_BANKS),
      .REGS     (REGS),
      .ELEMS    (ELEMS),
      .RD_PORTS (NP)
  ) i_vrf (
      .clk_i       (clk_i),
      .rst_ni      (rst_ni),
      .rd_en_i     (rd_en),
      .rd_reg_i    (rd_reg),
      .rd_elem_i   (rd_elem),
      .rd_gnt_o    (rd_gnt),
      .rd_valid_o  (rd_valid),
      .rd_data_o   (rd_data),
      .wr0_en_i    (wr0_en),
      .wr0_reg_i   (pr_dst_i[$clog2(REGS)-1:0]),
      .wr0_elem_i  (wr0_elem),
      .wr0_data_i  (wr0_data),
      .wr0_ready_o (wr0_ready),
      .wr1_en_i    (fill_en_i),
      .wr1_reg_i   (fill_reg_i),
      .wr1_elem_i  (fill_elem_i),
      .wr1_data_i  (fill_data_i),
      .wr1_ready_o (fill_ready_o)
  );

  assign drain_valid_o = rd_valid[P_DRN];
  assign drain_data_o  = rd_data[P_DRN];

  // -----------------------------------------------------------------------------
  // Operand select: what arrived this cycle, else what was captured earlier. The two can
  // mix freely, which is what lets a partially served element finish without a full retry.
  // -----------------------------------------------------------------------------
  logic [63:0] op_vs1, op_vs2, op_acc;
  assign op_vs1 = (rd_valid[P_VS1] && req_q[0]) ? rd_data[P_VS1] : opd_q[0];
  assign op_vs2 = (rd_valid[P_VS2] && req_q[1]) ? rd_data[P_VS2] : opd_q[1];
  assign op_acc = (rd_valid[P_ACC] && req_q[2]) ? rd_data[P_ACC] : opd_q[2];

  // -----------------------------------------------------------------------------
  // FP macro-cell
  // -----------------------------------------------------------------------------
  logic        fp_valid, fp_ready, fp_valid_o;
  logic [1:0]  fp_op;
  logic [63:0] fp_a, fp_b, fp_c, fp_result;
  logic [4:0]  fp_status;

  assign fp_op = (op_q == sxrv_pkg::LOP_FSUB) ? 2'b01 :
                 (op_q == sxrv_pkg::LOP_FMUL) ? 2'b10 :
                 (op_q == sxrv_pkg::LOP_FFMA) ? 2'b11 : 2'b00;
  // Fed from the operand select, not from a capture register: the cell samples on the edge
  // that accepts the launch, so a registered copy would shift every result by one element.
  assign fp_a  = op_vs2;     // a * b + c  ==  vs2 * vs1 + vd
  assign fp_b  = op_vs1;
  assign fp_c  = op_acc;

  sxrv_fp_macro u_fp (
      .clk_i    (clk_i),
      .rst_ni   (rst_ni),
      .flush_i  (flush_i),
      .valid_i  (fp_valid),
      .ready_o  (fp_ready),
      .op_i     (fp_op),
      .fmt_i    (1'b0),     // the Phase 1/2 lane is binary64; binary32 is a Phase 3 widening
      .a_i      (fp_a),
      .b_i      (fp_b),
      .c_i      (fp_c),
      .valid_o  (fp_valid_o),
      .ready_i  (1'b1),
      .result_o (fp_result),
      .status_o (fp_status)
  );

  assign fp_valid = all_here && is_fp_op && fp_ready && !fp_busy_q;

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
  // Write arbitration: the hold register first, then a returning FP result, then the
  // element the collector just completed. The control keeps the three mutually exclusive.
  // -----------------------------------------------------------------------------
  logic [63:0] el_val;
  logic        wr_req;

  // An element below vl is computed; an element at or past vl keeps the accumulator, which
  // is the tail merge. A lane with no computed elements is therefore a pure copy.
  always_comb begin
    el_val = dat_en ? int_alu(op_q, op_vs2, op_vs1) : op_acc;
  end

  always_comb begin
    wr_req  = 1'b1;
    wr0_elem= elem_q;
    wr0_data= el_val;
    if (hold_valid_q) begin
      wr0_elem = hold_elem_q;
      wr0_data = hold_data_q;
    end else if (fp_done) begin
      wr0_elem = fp_elem_q;
      wr0_data = fp_en_q ? fp_result : fp_c_q;
    end else if (all_here && !is_fp_op) begin
      wr0_elem = elem_q;
      wr0_data = el_val;
    end else begin
      wr_req  = 1'b0;
      wr0_elem= '0;
      wr0_data= '0;
    end
  end

  assign wr0_en = wr_req && wr0_ready;

`ifdef SXRV_TRACE
  // Per-cycle control view for lane 0. The useful signal is the pair (req, all_here): an
  // operation that launches with fewer operands than it needs shows up as a launch while
  // req is narrower than the instruction format.
  always_ff @(posedge clk_i) begin
    if ((LANE_ID == 0) && (busy_o || start_i))
      $display("TRACE %0t L0 elem=%0d req=%b reqq=%b rdy=%b all=%0b ld=%0b d=%0b wen=%0b a=%h b=%h c=%h res=%h fen=%0b welem=%0d wdat=%h", $time, elem_q, req, req_q, rd_valid[OP_PORTS-1:0], all_here, fp_valid, fp_done, wr0_en, fp_a, fp_b, fp_c, fp_result, fp_en_q, wr0_elem, wr0_data);
  end
`endif

  // The element is consumed in the cycle it completes: by its write for an integer op, by
  // the launch for an FP op. Nothing else may consume a completed element.
  assign element_done = all_here && ((!is_fp_op && wr0_en) || (is_fp_op && fp_valid));

  // -----------------------------------------------------------------------------
  // Control
  // -----------------------------------------------------------------------------
  logic               collect_d, fp_busy_d, fp_en_d;
  logic [OP_PORTS-1:0] req_d;
  logic [EW-1:0]      elem_d, fp_elem_d;
  logic [OP_PORTS-1:0] opv_d;
  logic [OP_PORTS-1:0][63:0] opd_d;
  logic               hold_valid_d, hold_en_d;
  logic [63:0]        hold_data_d;
  logic [EW-1:0]      hold_elem_d;
  logic [31:0]        perf_d, comp_d, stall_d;
  logic               busy_d, done_d;

  always_comb begin
    collect_d    = collect_q;
    elem_d       = elem_q;
    opv_d        = opv_q;
    opd_d        = opd_q;
    fp_busy_d    = fp_busy_q;
    fp_en_d      = fp_en_q;
    fp_elem_d    = fp_elem_q;
    hold_valid_d = hold_valid_q;
    hold_en_d    = hold_en_q;
    hold_data_d  = hold_data_q;
    hold_elem_d  = hold_elem_q;
    req_d        = req;
    perf_d       = perf_q;
    comp_d       = comp_q;
    stall_d      = stall_q;
    busy_d       = busy_o;
    done_d       = 1'b0;

    // A request that was denied costs a cycle and is counted. This is the number that says
    // how often the bank hash fails to serve three operands in one cycle.
    if (collect_q && |(req & ~rd_gnt[OP_PORTS-1:0])) stall_d = stall_q + 32'd1;

    // The write port retired one element.
    if (wr0_en) begin
      perf_d = perf_q + 32'd1;
      if (hold_valid_q) begin
        hold_valid_d = 1'b0;
        if (hold_en_q) comp_d = comp_q + 32'd1;
      end else if (fp_done) begin
        if (fp_en_q) comp_d = comp_q + 32'd1;
      end else if (all_here && !is_fp_op) begin
        if (dat_en) comp_d = comp_q + 32'd1;
      end
    end

    // Capture whatever arrived, unless the element completes this cycle (then the data is
    // used where it stands and the registers are not needed).
    if (!all_here) begin
      for (int unsigned p = 0; p < OP_PORTS; p++)
        if (rd_valid[p] && req_q[p]) begin
          opv_d[p] = 1'b1;
          opd_d[p] = rd_data[p];
        end
    end

    // Element completion: advance the collector, or finish the operation.
    if (element_done) begin
      opv_d = '0;
      if (elem_next >= walk_q) begin
        collect_d = 1'b0;
      end else begin
        elem_d = EW'(elem_next);
      end
    end

    // FP launch and return.
    if (fp_valid) begin
      fp_busy_d = 1'b1;
      fp_en_d   = dat_en;
      fp_elem_d = elem_q;
    end
    if (fp_done) begin
      fp_busy_d = 1'b0;
      if (!wr0_ready) begin
        hold_valid_d = 1'b1;
        hold_en_d    = fp_en_q;
        hold_data_d  = fp_en_q ? fp_result : fp_c_q;
        hold_elem_d  = fp_elem_q;
      end
    end

    // An integer element that completed but could not write takes the hold register.
    if (all_here && !is_fp_op && !wr0_en && !wr0_ready && !hold_valid_q) begin
      hold_valid_d = 1'b1;
      hold_en_d    = dat_en;
      hold_data_d  = el_val;
      hold_elem_d  = elem_q;
    end

    // Completion: nothing collecting, no FP in flight, nothing parked.
    if (!start_i && !collect_d && !fp_busy_d && !hold_valid_d) done_d = busy_o;
    if (done_d) busy_d = 1'b0;
  end

  // -----------------------------------------------------------------------------
  // Sequential
  // -----------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      op_q         <= sxrv_pkg::LOP_NONE;
      walk_q       <= '0;
      compute_q    <= '0;
      collect_q    <= 1'b0;
      elem_q       <= '0;
      opv_q        <= '0;
      opd_q        <= '0;
      req_q        <= '0;
      fp_busy_q    <= 1'b0;
      fp_en_q      <= 1'b0;
      fp_elem_q    <= '0;
      fp_c_q       <= '0;
      hold_valid_q <= 1'b0;
      hold_en_q    <= 1'b0;
      hold_data_q  <= '0;
      hold_elem_q  <= '0;
      perf_q       <= '0;
      comp_q       <= '0;
      stall_q      <= '0;
      busy_o       <= 1'b0;
      done_o       <= 1'b0;
    end else if (flush_i) begin
      op_q         <= sxrv_pkg::LOP_NONE;
      collect_q    <= 1'b0;
      opv_q        <= '0;
      req_q        <= '0;
      fp_busy_q    <= 1'b0;
      hold_valid_q <= 1'b0;
      busy_o       <= 1'b0;
      done_o       <= 1'b0;
    end else begin
      done_o <= done_d;

      if (start_i) begin
        op_q         <= sxrv_pkg::sxrv_lane_decode(instr_i);
        walk_q       <= vta_i ? CW'(elems_i) : CW'(ELEMS);
        compute_q    <= CW'(elems_i);
        collect_q    <= (vta_i ? CW'(elems_i) : CW'(ELEMS)) != '0;
        elem_q       <= '0;
        opv_q        <= '0;
        req_q        <= '0;
        fp_busy_q    <= 1'b0;
        hold_valid_q <= 1'b0;
        busy_o       <= 1'b1;
      end else begin
        collect_q    <= collect_d;
        elem_q       <= elem_d;
        opv_q        <= opv_d;
        opd_q        <= opd_d;
        req_q        <= req_d;
        fp_busy_q    <= fp_busy_d;
        fp_en_q      <= fp_en_d;
        fp_elem_q    <= fp_elem_d;
        fp_c_q       <= op_acc;
        hold_valid_q <= hold_valid_d;
        hold_en_q    <= hold_en_d;
        hold_data_q  <= hold_data_d;
        hold_elem_q  <= hold_elem_d;
        perf_q       <= perf_d;
        comp_q       <= comp_d;
        stall_q      <= stall_d;
        busy_o       <= busy_d;
      end
    end
  end

  assign perf_elem_o    = perf_q;
  assign perf_compute_o = comp_q;
  assign perf_stall_o   = stall_q;

  // -----------------------------------------------------------------------------
  // Simulation checks
  // -----------------------------------------------------------------------------
  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni && !flush_i) begin
      if (start_i && busy_o) $error("sxrv_lane %0d: start while busy", LANE_ID);
      if (wr0_en && 32'(wr0_elem) >= 32'(ELEMS))
        $error("sxrv_lane %0d: writing element %0d past the slice", LANE_ID, wr0_elem);
      if (start_i && sxrv_pkg::sxrv_lane_decode(instr_i) == sxrv_pkg::LOP_NONE)
        $error("sxrv_lane %0d: dispatched an instruction the lane cannot decode", LANE_ID);
      // One write source at a time, or the write port would silently lose an element.
      if (hold_valid_q && fp_done) $error("sxrv_lane %0d: hold and FP result together", LANE_ID);
      if (hold_valid_q && all_here && !is_fp_op)
        $error("sxrv_lane %0d: hold and a completed integer element together", LANE_ID);
      if (fp_done && all_here && !is_fp_op)
        $error("sxrv_lane %0d: FP result and a completed integer element together", LANE_ID);
      // An element must never complete twice: the collector clears its operand map and
      // advances on the same edge, so a completed element that is still current next cycle
      // means the advance was lost.
      if (element_done && (elem_next < walk_q) && (elem_d == elem_q) && !start_i)
        $error("sxrv_lane %0d: collector did not advance", LANE_ID);
    end
  end
  // synopsys translate_on

endmodule

`endif
