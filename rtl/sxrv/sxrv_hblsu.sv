// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// HBLSU: the unit-stride wide vector load/store path (Phase 1, 64-bit elements).
//
// Element-to-lane mapping. Element e of a vector register lives in lane e / ELEMS at
// element index e % ELEMS (block interleaving). A lane therefore owns one contiguous
// LANE_BYTES window of the vector's memory footprint, so a unit-stride instruction is
// LANES independent AXI bursts of BEATS beats, and the address generator is
// base + lane * LANE_BYTES for the whole burst instead of a per-element adder. That is
// the point of the wide path: one address computation per burst, eight elements per
// beat, and the per-element work is only a lane-local offset.
//
// Length. Phase 1 runs VL = LANES * ELEMS, so one operation moves the whole register and
// req_i.vl is not consulted; the geometry is recovered from base + lane/beat indices. A
// later phase that allows tail lengths has to mask the last beat's fill and W beats
// rather than add an address path here.
//
// Two datapaths, one dispatch port. req_ready_o is high only while the unit is idle: an
// accepted operation is completed before the next one is accepted (Phase 1 contract).
// Inside the unit the load datapath owns AR/R and the store datapath owns AW/W/B; they
// share no channel, no buffer and no state machine, so the read and write channels are
// already concurrent - the reason there is no load/store arbitration to write. What is
// arbitrated is lane access within a datapath, and both arbiters are round-robin over
// the lanes (see ld_ar_gnt and w_gnt) because every lane has exactly one burst of equal
// size per operation and a fixed priority would make the last lane's fill the critical
// path of every instruction.
//
// VRF ports. The fill port is the VRF's second write port: fill_en_o is a request and
// fill_ready_i is the grant, so a stalled lane simply repeats the same element, same
// register, same index - no element can be lost or duplicated. The drain port is the
// VRF's synchronous read port: drain_en_o/drain_reg_o/drain_elem_o are presented in
// cycle T and drain_data_i is valid in cycle T+1 (the same element stays addressed if
// the request is held), so the store datapath keeps the address side (st_iss_sub) and
// the capture side (st_cap_sub) in separate registers and never consumes data in the
// cycle it addresses an element.

`ifndef SXRV_HBLSU_SV
`define SXRV_HBLSU_SV

module sxrv_hblsu #(
    parameter int unsigned LANES       = sxrv_pkg::SIM_LANES,
    parameter int unsigned ELEMS       = sxrv_pkg::ELEMS_PER_LANE,
    parameter int unsigned VRF_REGS    = sxrv_pkg::VRF_REGS,
    parameter int unsigned AXI_DATA_W  = 512,
    parameter int unsigned AXI_ID_W    = 4,
    parameter int unsigned OUTSTANDING = 8
) (
    input  logic clk_i,
    input  logic rst_ni,
    // dispatch from the sequencer: one operation at a time, ready when idle
    input  logic                 req_valid_i,
    output logic                 req_ready_o,
    input  sxrv_pkg::disp_req_t  req_i,
    output logic                 done_valid_o,
    output sxrv_pkg::done_t      done_o,
    // fill path into the per-lane VRF (load)
    output logic [LANES-1:0]                       fill_en_o,
    output logic [LANES-1:0][$clog2(VRF_REGS)-1:0] fill_reg_o,
    output logic [LANES-1:0][$clog2(ELEMS)-1:0]    fill_elem_o,
    output logic [LANES-1:0][63:0]                 fill_data_o,
    input  logic [LANES-1:0]                       fill_ready_i,
    // drain path out of the per-lane VRF (store)
    output logic [LANES-1:0]                        drain_en_o,
    output logic [LANES-1:0][$clog2(VRF_REGS)-1:0]  drain_reg_o,
    output logic [LANES-1:0][$clog2(ELEMS)-1:0]     drain_elem_o,
    input  logic [LANES-1:0][63:0]                  drain_data_i,
    // AXI4 master: one 512-bit data bus, separate read and write channels
    output logic [AXI_ID_W-1:0]   axi_arid_o,
    output logic [31:0]           axi_araddr_o,
    output logic [7:0]            axi_arlen_o,
    output logic [2:0]            axi_arsize_o,
    output logic [1:0]            axi_arburst_o,
    output logic                  axi_arvalid_o,
    input  logic                  axi_arready_i,
    input  logic [AXI_ID_W-1:0]   axi_rid_i,
    input  logic [AXI_DATA_W-1:0] axi_rdata_i,
    input  logic [1:0]            axi_rresp_i,
    input  logic                  axi_rlast_i,
    input  logic                  axi_rvalid_i,
    output logic                  axi_rready_o,
    output logic [AXI_ID_W-1:0]   axi_awid_o,
    output logic [31:0]           axi_awaddr_o,
    output logic [7:0]            axi_awlen_o,
    output logic [2:0]            axi_awsize_o,
    output logic [1:0]            axi_awburst_o,
    output logic                  axi_awvalid_o,
    input  logic                  axi_awready_i,
    output logic [AXI_DATA_W-1:0] axi_wdata_o,
    output logic [AXI_DATA_W/8-1:0] axi_wstrb_o,
    output logic                  axi_wlast_o,
    output logic                  axi_wvalid_o,
    input  logic                  axi_wready_i,
    input  logic [AXI_ID_W-1:0]   axi_bid_i,
    input  logic [1:0]            axi_bresp_i,
    input  logic                  axi_bvalid_i,
    output logic                  axi_bready_o
);

  // ---------------------------------------------------------------------------
  // Geometry
  // ---------------------------------------------------------------------------
  localparam int unsigned ELEM_BITS  = 64;
  localparam int unsigned BUS_BYTES  = AXI_DATA_W / 8;            // bytes per beat
  localparam int unsigned EPB        = AXI_DATA_W / ELEM_BITS;    // elements per beat
  localparam int unsigned BEATS      = ELEMS / EPB;               // beats per lane burst
  localparam int unsigned LANE_BYTES = ELEMS * (ELEM_BITS / 8);   // lane window
  localparam int unsigned REG_W      = $clog2(VRF_REGS);
  localparam int unsigned ELEM_W     = $clog2(ELEMS);
  localparam int unsigned LANE_W     = $clog2(LANES);
  localparam int unsigned BEAT_W     = (BEATS > 1) ? $clog2(BEATS) : 1;
  localparam int unsigned CNT_W      = $clog2(BEATS + 1);         // 0 .. BEATS
  localparam int unsigned SUB_W      = $clog2(EPB);               // element in beat
  localparam int unsigned SIZE_LOG   = $clog2(BUS_BYTES);         // AXSIZE of a beat
  localparam int unsigned OUT_W      = 8;                         // outstanding counter
  // The write-side beat buffer holds a whole lane burst. It must not be shallower: the
  // gate that decides whether a new beat may be assembled is evaluated a cycle before
  // the previous beat is pushed, so a shallower fifo can wrap the write pointer onto the
  // slot the W channel is reading and corrupt a beat that is already being streamed.
  localparam int unsigned ST_FIFO    = BEATS;
  localparam int unsigned ST_PTR_W   = $clog2(ST_FIFO);

  // ---------------------------------------------------------------------------
  // Dispatch: one accepted operation at a time
  // ---------------------------------------------------------------------------
  logic             busy_q;
  logic             ld_active_q;
  logic             st_active_q;
  logic [3:0]       idx_q;
  logic [3:0]       gen_q;
  logic [63:0]      base_q;
  logic [REG_W-1:0] reg_q;
  logic             accept;

  assign req_ready_o = !busy_q;
  assign accept      = req_valid_i && req_ready_o;

  logic             op_is_ld;
  logic             op_is_st;
  assign op_is_ld = (req_i.op == sxrv_pkg::OP_VLD);
  assign op_is_st = (req_i.op == sxrv_pkg::OP_VST);

  // ---------------------------------------------------------------------------
  // AXI handshakes, used by both datapaths and by the simulation checks
  // ---------------------------------------------------------------------------
  logic ar_fire, aw_fire, r_fire, w_fire, b_fire;

  // ---------------------------------------------------------------------------
  // Load datapath: AR arbitration, R accumulation, element fill
  // ---------------------------------------------------------------------------
  logic [LANE_W-1:0]        ld_ar_rr;                        // round-robin base
  logic [LANES-1:0]         ld_ar_done;                      // burst requested
  logic [LANES-1:0][CNT_W-1:0] ld_rx_num;                    // beats received
  logic [LANES-1:0][CNT_W-1:0] ld_dr_num;                    // beats drained
  logic [LANES-1:0][SUB_W-1:0] ld_sub;                       // element in drain beat
  logic [ELEM_BITS-1:0]     ld_buf [LANES][BEATS][EPB];
  logic [OUT_W-1:0]         rd_out;                          // bursts not yet closed

  logic [LANES-1:0]         ld_ar_gnt_one;
  logic [LANE_W-1:0]        ld_ar_gnt;
  logic                     ld_ar_any;
  logic [LANES-1:0]         ld_fill_en;

  function automatic int unsigned ld_slot(input logic [CNT_W-1:0] num);
    return int'(num) % BEATS;
  endfunction

  // One AR per lane, rotating priority: lane l issues at most once per operation, so
  // the arbiter only has to pick the first lane still waiting, starting from the
  // rotating base. Iterating the lanes backwards lets the highest-priority pending lane
  // win with the last assignment instead of a nested if.
  always_comb begin
    ld_ar_gnt  = '0;
    ld_ar_any  = 1'b0;
    for (int unsigned i = LANES; i > 0; i--) begin
      int unsigned k;
      k = (int'(ld_ar_rr) + int'(i) - 1) % LANES;
      if (ld_active_q && !ld_ar_done[LANE_W'(k)]) begin
        ld_ar_any = 1'b1;
        ld_ar_gnt = LANE_W'(k);
      end
    end
  end

  assign ld_ar_gnt_one = LANES'(1) << ld_ar_gnt;

  assign axi_arid_o    = AXI_ID_W'(ld_ar_gnt);
  assign axi_araddr_o  = 32'(base_q + (64'(ld_ar_gnt) * 64'(LANE_BYTES)));
  assign axi_arlen_o   = 8'(BEATS - 1);
  assign axi_arsize_o  = 3'(SIZE_LOG);
  assign axi_arburst_o = 2'b01;                                     // INCR
  // Read credit guard: the outstanding counter is what makes OUTSTANDING a real limit
  // rather than a comment, so raising the parameter later does not need a new arbiter.
  assign axi_arvalid_o = ld_active_q && ld_ar_any && (rd_out < OUT_W'(OUTSTANDING));

  assign ar_fire = axi_arvalid_o && axi_arready_i;

  // ---------------------------------------------------------------------------
  // R channel: beats are routed by RID, which the AR arbiter set to the lane index
  // ---------------------------------------------------------------------------
  logic [LANE_W-1:0] rx_lane;
  int unsigned       rx_slot;
  assign rx_lane = axi_rid_i[LANE_W-1:0];

  // Precomputed so the beat write is a plain indexed assignment; a function call inside
  // the index of a non-blocking assignment is not worth the tool risk.
  always_comb rx_slot = ld_slot(ld_rx_num[rx_lane]);

  // A beat is accepted only if that lane's burst is open and still short of BEATS
  // beats; the beat buffer holds a whole burst, so a lane never blocks the channel.
  assign axi_rready_o = axi_rvalid_i && ld_active_q && ld_ar_done[rx_lane] &&
                        (ld_rx_num[rx_lane] < CNT_W'(BEATS));

  assign r_fire = axi_rvalid_i && axi_rready_o;

  // ---------------------------------------------------------------------------
  // Fill path: one element per lane per cycle straight out of the beat buffer
  // ---------------------------------------------------------------------------
  always_comb begin
    fill_en_o   = '0;
    fill_reg_o  = '0;
    fill_elem_o = '0;
    fill_data_o = '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      // The element stays presented until the VRF grants it, so back-pressure
      // repeats a write instead of skipping it.
      ld_fill_en[l]  = ld_active_q && (ld_rx_num[l] != ld_dr_num[l]) &&
                       (ld_dr_num[l] < CNT_W'(BEATS));
      fill_en_o[l]   = ld_fill_en[l];
      fill_reg_o[l]  = reg_q;
      fill_elem_o[l] = ELEM_W'((int'(ld_dr_num[l]) * EPB) + int'(ld_sub[l]));
      fill_data_o[l] = ld_buf[l][ld_slot(ld_dr_num[l])][int'(ld_sub[l])];
    end
  end

  // ---------------------------------------------------------------------------
  // Store datapath: drain reads, beat assembly, AW/W arbitration, B collection
  // ---------------------------------------------------------------------------
  logic [LANES-1:0]            st_aw_done;
  logic [LANES-1:0]            st_b_done;
  logic [LANES-1:0][CNT_W-1:0] st_rd_num;                    // beats pushed to the fifo
  logic [LANES-1:0][CNT_W-1:0] st_iss_beat;                   // beat being addressed
  logic [LANES-1:0][SUB_W-1:0] st_iss_sub;                   // element addressed now
  logic [LANES-1:0][SUB_W-1:0] st_cap_sub;                   // element returning now
  logic [LANES-1:0]            st_cap_vld;                   // read issued last cycle
  logic [LANES-1:0]            st_dr_en;
  logic [LANES-1:0][CNT_W-1:0] st_cnt;                       // complete beats queued
  logic [LANES-1:0][ST_PTR_W-1:0] st_wr_ptr;
  logic [LANES-1:0][ST_PTR_W-1:0] st_rd_ptr;
  logic [ELEM_BITS-1:0]        st_buf [LANES][ST_FIFO][EPB];

  logic [LANE_W-1:0]           w_gnt;
  logic                        w_gnt_any;
  logic [LANE_W-1:0]           w_lane;
  logic [LANE_W-1:0]           w_rr;
  logic [BEAT_W-1:0]           w_beat;
  logic [LANE_W-1:0]           b_lane;

  typedef enum logic [1:0] {W_IDLE, W_AW, W_DATA} w_state_e;
  w_state_e w_state;

  function automatic logic [ST_PTR_W-1:0] st_ptr_inc(input logic [ST_PTR_W-1:0] p);
    return ST_PTR_W'((int'(p) + 1) % ST_FIFO);
  endfunction

  // Drain address side. A new beat may only start if its buffer slot is free; once a
  // beat is under way (st_iss_sub != 0) the remaining EPB-1 elements are issued
  // unconditionally because nothing else can take the slot before the beat is pushed.
  always_comb begin
    drain_en_o   = '0;
    drain_reg_o  = '0;
    drain_elem_o = '0;
    for (int unsigned l = 0; l < LANES; l++) begin
      // The address side counts the beats it has *started*, not the beats that have
      // been pushed: a push lands one cycle after the last element is addressed, and
      // gating on the push count would address one element past the end of the
      // operation and write it into the fifo slot the W channel is reading.
      st_dr_en[l] = st_active_q && (st_iss_beat[l] < CNT_W'(BEATS)) &&
                    ((st_iss_sub[l] != '0) || (st_cnt[l] < CNT_W'(ST_FIFO)));
      drain_en_o[l]   = st_dr_en[l];
      drain_reg_o[l]  = reg_q;
      drain_elem_o[l] = ELEM_W'((int'(st_iss_beat[l]) * EPB) + int'(st_iss_sub[l]));
    end
  end

  // AW arbitration, same rotating shape as the AR arbiter: every lane needs exactly
  // one AW per operation.
  always_comb begin
    w_gnt     = '0;
    w_gnt_any = 1'b0;
    for (int unsigned i = LANES; i > 0; i--) begin
      int unsigned k;
      k = (int'(w_rr) + int'(i) - 1) % LANES;
      if (st_active_q && !st_aw_done[LANE_W'(k)]) begin
        w_gnt_any = 1'b1;
        w_gnt     = LANE_W'(k);
      end
    end
  end

  assign axi_awid_o    = AXI_ID_W'(w_lane);
  assign axi_awaddr_o  = 32'(base_q + (64'(w_lane) * 64'(LANE_BYTES)));
  assign axi_awlen_o   = 8'(BEATS - 1);
  assign axi_awsize_o  = 3'(SIZE_LOG);
  assign axi_awburst_o = 2'b01;                                     // INCR
  // The grant is locked in w_lane for the whole burst, so the AW of the next lane
  // cannot appear until this lane's WLAST: W beats of one burst never interleave.
  assign axi_awvalid_o = (w_state == W_AW);

  // W channel: one lane's burst at a time, so WLAST and the B it announces belong to
  // exactly one address.
  always_comb begin
    axi_wdata_o = '0;
    for (int unsigned k = 0; k < EPB; k++)
      axi_wdata_o[k*ELEM_BITS +: ELEM_BITS] = st_buf[w_lane][st_rd_ptr[w_lane]][k];
  end

  assign axi_wstrb_o = {AXI_DATA_W/8{1'b1}};
  assign axi_wvalid_o = (w_state == W_DATA) && (st_cnt[w_lane] != '0);
  assign axi_wlast_o  = (w_state == W_DATA) && (w_beat == BEAT_W'(BEATS - 1));

  assign aw_fire = axi_awvalid_o && axi_awready_i;
  assign w_fire  = axi_wvalid_o && axi_wready_i;

  // B channel: one response per AW, so a response is only legal for a lane whose AW was
  // accepted and whose response is still missing.
  assign b_lane      = axi_bid_i[LANE_W-1:0];
  assign axi_bready_o = st_active_q && (|(st_aw_done & ~st_b_done));
  assign b_fire      = axi_bvalid_i && axi_bready_o;

  // ---------------------------------------------------------------------------
  // Beat accounting shared by the datapaths' sequential logic
  // ---------------------------------------------------------------------------
  logic [LANES-1:0]  st_push;
  logic [LANES-1:0]  st_pop;
  logic [OUT_W-1:0]  rd_out_nxt;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      st_push[l] = st_cap_vld[l] && (st_cap_sub[l] == SUB_W'(EPB - 1));
      st_pop[l]  = w_fire && (w_lane == LANE_W'(l));
    end
  end

  // One credit per burst, returned by RLAST: counting per beat instead of per burst
  // would wrap the counter and close the credit gate for the rest of the operation.
  always_comb begin
    rd_out_nxt = rd_out;
    if (ar_fire) rd_out_nxt = rd_out + OUT_W'(1);
    if (r_fire && axi_rlast_i) rd_out_nxt = rd_out_nxt - OUT_W'(1);
  end

  // ---------------------------------------------------------------------------
  // Dispatch bookkeeping and completion
  // ---------------------------------------------------------------------------
  logic        ld_clr, st_clr;
  logic [LANES-1:0] ld_lane_done, st_lane_done;
  logic        ld_finish, st_finish, op_finish;

  assign ld_clr = accept && op_is_ld;
  assign st_clr = accept && op_is_st;

  always_comb begin
    for (int unsigned l = 0; l < LANES; l++) begin
      ld_lane_done[l] = (ld_dr_num[l] == CNT_W'(BEATS));
      st_lane_done[l] = (st_rd_num[l] == CNT_W'(BEATS)) && (st_cnt[l] == '0) &&
                        st_b_done[l];
    end
  end

  assign ld_finish = ld_active_q && (&ld_lane_done);
  assign st_finish = st_active_q && (&st_lane_done);
  assign op_finish = ld_finish || st_finish;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      busy_q       <= 1'b0;
      ld_active_q  <= 1'b0;
      st_active_q  <= 1'b0;
      idx_q        <= '0;
      gen_q        <= '0;
      base_q       <= '0;
      reg_q        <= '0;
      done_valid_o <= 1'b0;
      done_o       <= '0;
    end else begin
      // One pulse, one transaction: the pulse is the only completion this unit emits.
      done_valid_o   <= 1'b0;
      done_o.data    <= '0;
      done_o.fault   <= 1'b0;
      done_o.tval    <= '0;
      if (accept) begin
        busy_q      <= 1'b1;
        idx_q       <= req_i.idx;
        gen_q       <= req_i.gen;
        base_q      <= req_i.rs1;
        // Register numbers are narrowed to the implemented VRF width. A load writes its
        // destination (vd, pr_dst); a store reads its data register, which RVV encodes in
        // the vs2 field (`vse64.v vs3,(rs1)` puts vs3 there), so the store takes
        // pr_src2 and vs1 stays unused by this unit.
        reg_q       <= REG_W'((op_is_ld ? req_i.pr_dst : req_i.pr_src2));
        ld_active_q <= op_is_ld;
        st_active_q <= op_is_st;
        if (!(op_is_ld || op_is_st)) begin
          // Not a unit-stride move: complete at once rather than hold the issue queue
          // behind an operation this unit will never start.
          busy_q       <= 1'b0;
          ld_active_q  <= 1'b0;
          st_active_q  <= 1'b0;
          done_valid_o <= 1'b1;
          done_o.idx   <= req_i.idx;
          done_o.gen   <= req_i.gen;
        end
      end else if (op_finish) begin
        busy_q       <= 1'b0;
        ld_active_q  <= 1'b0;
        st_active_q  <= 1'b0;
        done_valid_o <= 1'b1;
        done_o.idx   <= idx_q;
        done_o.gen   <= gen_q;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Load datapath state
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ld_ar_rr   <= '0;
      ld_ar_done <= '0;
      ld_rx_num  <= '0;
      ld_dr_num  <= '0;
      ld_sub     <= '0;
      rd_out     <= '0;
    end else if (ld_clr) begin
      ld_ar_rr   <= '0;
      ld_ar_done <= '0;
      ld_rx_num  <= '0;
      ld_dr_num  <= '0;
      ld_sub     <= '0;
      rd_out     <= '0;
    end else if (ld_active_q) begin
      // AR: one burst per lane, rotating base so lane 0 is not always first.
      if (ar_fire) begin
        ld_ar_done <= ld_ar_done | ld_ar_gnt_one;
        ld_ar_rr   <= LANE_W'((int'(ld_ar_gnt) + 1) % LANES);
      end
      // R: accumulate the beat, then the fill path retires it element by element.
      if (r_fire) begin
        for (int unsigned k = 0; k < EPB; k++)
          ld_buf[rx_lane][rx_slot][k] <= axi_rdata_i[k*ELEM_BITS +: ELEM_BITS];
        ld_rx_num[rx_lane] <= ld_rx_num[rx_lane] + CNT_W'(1);
      end
      // Fill: advance only on the VRF grant, so a stalled lane repeats the element.
      for (int unsigned l = 0; l < LANES; l++) begin
        if (ld_fill_en[l] && fill_ready_i[l]) begin
          if (ld_sub[l] == SUB_W'(EPB - 1)) begin
            ld_sub[l]    <= '0;
            ld_dr_num[l] <= ld_dr_num[l] + CNT_W'(1);
          end else begin
            ld_sub[l] <= ld_sub[l] + SUB_W'(1);
          end
        end
      end
      rd_out <= rd_out_nxt;
    end
  end

  // ---------------------------------------------------------------------------
  // Store datapath state
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      st_aw_done <= '0;
      st_b_done  <= '0;
      st_rd_num  <= '0;
      st_iss_beat<= '0;
      st_iss_sub <= '0;
      st_cap_sub <= '0;
      st_cap_vld <= '0;
      st_cnt     <= '0;
      st_wr_ptr  <= '0;
      st_rd_ptr  <= '0;
      w_state    <= W_IDLE;
      w_lane     <= '0;
      w_rr       <= '0;
      w_beat     <= '0;
    end else if (st_clr) begin
      st_aw_done <= '0;
      st_b_done  <= '0;
      st_rd_num  <= '0;
      st_iss_beat<= '0;
      st_iss_sub <= '0;
      st_cap_sub <= '0;
      st_cap_vld <= '0;
      st_cnt     <= '0;
      st_wr_ptr  <= '0;
      st_rd_ptr  <= '0;
      w_state    <= W_IDLE;
      w_lane     <= '0;
      w_rr       <= '0;
      w_beat     <= '0;
    end else if (st_active_q) begin
      // Capture side: the element addressed last cycle returns now. Waiting one cycle
      // is what makes the drain a synchronous SRAM read rather than a combinational
      // path out of the register file.
      for (int unsigned l = 0; l < LANES; l++)
        st_cap_vld[l] <= st_dr_en[l];
      st_cap_sub <= st_iss_sub;
      for (int unsigned l = 0; l < LANES; l++) begin
        if (st_cap_vld[l])
          st_buf[l][st_wr_ptr[l]][int'(st_cap_sub[l])] <= drain_data_i[l];
        if (st_push[l]) begin
          st_wr_ptr[l] <= st_ptr_inc(st_wr_ptr[l]);
          st_rd_num[l] <= st_rd_num[l] + CNT_W'(1);
        end
        if (st_pop[l]) st_rd_ptr[l] <= st_ptr_inc(st_rd_ptr[l]);
        st_cnt[l] <= st_cnt[l] + CNT_W'(st_push[l]) - CNT_W'(st_pop[l]);
      end
      // Address side, one element per lane per cycle (subject to buffer space). The
      // beat counter advances when its last element has been addressed, which is one
      // cycle before that element is captured.
      for (int unsigned l = 0; l < LANES; l++) begin
        if (st_dr_en[l]) begin
          if (st_iss_sub[l] == SUB_W'(EPB - 1)) begin
            st_iss_sub[l]  <= '0;
            st_iss_beat[l] <= st_iss_beat[l] + CNT_W'(1);
          end else begin
            st_iss_sub[l] <= st_iss_sub[l] + SUB_W'(1);
          end
        end
      end
      // Write channel: AW then that lane's beat stream, locked to one lane per burst.
      unique case (w_state)
        W_IDLE: begin
          if (w_gnt_any) begin
            w_lane  <= w_gnt;
            w_state <= W_AW;
          end
        end
        W_AW: begin
          if (aw_fire) begin
            st_aw_done[w_lane] <= 1'b1;
            w_rr               <= LANE_W'((int'(w_lane) + 1) % LANES);
            w_beat             <= '0;
            w_state            <= W_DATA;
          end
        end
        W_DATA: begin
          if (w_fire) begin
            if (w_beat == BEAT_W'(BEATS - 1)) w_state <= W_IDLE;
            else w_beat <= w_beat + BEAT_W'(1);
          end
        end
        default: w_state <= W_IDLE;
      endcase
      // B channel: tag the response by ID so out-of-order responses would still land
      // on the right lane.
      if (b_fire) st_b_done[b_lane] <= 1'b1;
    end
  end

  // ---------------------------------------------------------------------------
  // Simulation-only contract checks
  // ---------------------------------------------------------------------------
  // synopsys translate_off
  // The lane arbiter builds a one-hot grant by shifting a single bit, and the beat
  // buffers are indexed modulo BEATS: both need powers of two to stay exact.
  initial begin
    if ((LANES & (LANES - 1)) != 0) $fatal(1, "sxrv_hblsu: LANES must be a power of two");
    if ((ELEMS % EPB) != 0)
      $fatal(1, "sxrv_hblsu: ELEMS must be a multiple of the elements per beat");
    if ((AXI_DATA_W % ELEM_BITS) != 0)
      $fatal(1, "sxrv_hblsu: AXI_DATA_W must be a multiple of 64");
    if ((BEATS & (BEATS - 1)) != 0) $fatal(1, "sxrv_hblsu: BEATS must be a power of two");
    if (OUTSTANDING < 1) $fatal(1, "sxrv_hblsu: OUTSTANDING must be at least one");
    if (64'(LANES * LANE_BYTES) > 64'h1_0000_0000)
      $fatal(1, "sxrv_hblsu: one operation does not fit the 32-bit AXI address space");
  end

  logic [LANES-1:0][ELEMS-1:0] fill_seen;        // duplicate-fill detector
  logic                        req_owed;         // accepted, not yet completed
  int unsigned                 fills_this_op;
  int unsigned                 fills_now;        // fills granted in this cycle
  logic [LANES-1:0]            fill_fire;

  // Up to LANES fills can be granted in one cycle, so the total has to be added once
  // per cycle rather than once per lane.
  always_comb begin
    fills_now = 0;
    for (int unsigned l = 0; l < LANES; l++) begin
      fill_fire[l] = fill_en_o[l] && fill_ready_i[l];
      if (fill_fire[l]) fills_now = fills_now + 1;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      fill_seen     <= '0;
      req_owed      <= 1'b0;
      fills_this_op <= 0;
    end else begin
      if (ld_clr) begin
        fill_seen     <= '0;
        fills_this_op <= 0;
      end
      // A completion and the accept of the next request may land in the same cycle: the
      // unit is idle for that whole cycle, so it is a legal hand-off and not a
      // double-accept.
      if (accept && req_owed && !done_valid_o)
        $fatal(1, "sxrv_hblsu: accepted a request before the previous one completed");
      if (done_valid_o) begin
        if (!req_owed) $fatal(1, "sxrv_hblsu: completion without an accepted request");
        if (fills_this_op != 0) begin
          if (fills_this_op != LANES * ELEMS)
            $fatal(1, "sxrv_hblsu: load completed with %0d of %0d fills",
                   fills_this_op, LANES * ELEMS);
          fills_this_op <= 0;
        end
      end
      if (accept) req_owed <= 1'b1;
      else if (done_valid_o) req_owed <= 1'b0;
      if (fills_now != 0) fills_this_op <= fills_this_op + fills_now;
      for (int unsigned l = 0; l < LANES; l++) begin
        if (fill_fire[l]) begin
          if (fill_seen[l][fill_elem_o[l]])
            $fatal(1, "sxrv_hblsu: fill of lane %0d element %0d repeated", l,
                   fill_elem_o[l]);
          fill_seen[l][fill_elem_o[l]] <= 1'b1;
        end
      end
    end
  end

  // The write-side buffer keeps one beat of slack at all times: a beat is only
  // assembled into a slot that holds no beat the W channel may still read.
  always_ff @(posedge clk_i) begin
    for (int unsigned l = 0; l < LANES; l++)
      if (st_cap_vld[l] && (st_cnt[l] != '0) && (st_wr_ptr[l] == st_rd_ptr[l]))
        $fatal(1, "sxrv_hblsu: store beat assembly overwrote a queued beat on lane %0d", l);
  end

  always_ff @(posedge clk_i) begin
    if (r_fire) begin
      if (!(ld_active_q && ld_ar_done[rx_lane] && (ld_rx_num[rx_lane] < CNT_W'(BEATS))))
        $fatal(1, "sxrv_hblsu: R beat accepted without a matching AR");
      if (axi_rlast_i !== (ld_rx_num[rx_lane] == CNT_W'(BEATS - 1)))
        $fatal(1, "sxrv_hblsu: RLAST does not fall on the last beat of the burst");
      if (axi_rresp_i !== 2'b00) $fatal(1, "sxrv_hblsu: read error response");
    end
    if (w_fire) begin
      if (!(st_active_q && st_aw_done[w_lane] && (st_cnt[w_lane] != '0)))
        $fatal(1, "sxrv_hblsu: W beat accepted without a matching AW");
      if (axi_wlast_o !== (w_beat == BEAT_W'(BEATS - 1)))
        $fatal(1, "sxrv_hblsu: WLAST does not fall on the last beat of the burst");
    end
    if (b_fire) begin
      if (!(st_active_q && st_aw_done[b_lane] && !st_b_done[b_lane]))
        $fatal(1, "sxrv_hblsu: B response without a matching AW");
      if (axi_bresp_i !== 2'b00) $fatal(1, "sxrv_hblsu: write error response");
    end
    if (ar_fire) begin
      if ((axi_arsize_o !== 3'(SIZE_LOG)) || (axi_arburst_o !== 2'b01) ||
          (axi_arlen_o !== 8'(BEATS - 1)))
        $fatal(1, "sxrv_hblsu: AR payload is not the Phase 1 burst shape");
    end
    if (aw_fire) begin
      if ((axi_awsize_o !== 3'(SIZE_LOG)) || (axi_awburst_o !== 2'b01) ||
          (axi_awlen_o !== 8'(BEATS - 1)))
        $fatal(1, "sxrv_hblsu: AW payload is not the Phase 1 burst shape");
    end
    if (ar_fire && (64'(axi_araddr_o) % 64'(BUS_BYTES) != 0))
      $fatal(1, "sxrv_hblsu: unaligned burst address");
    if (aw_fire && (64'(axi_awaddr_o) % 64'(BUS_BYTES) != 0))
      $fatal(1, "sxrv_hblsu: unaligned burst address");
  end

  // Payload must not change while a channel waits, and valid must not be withdrawn.
  logic          ar_wait_q, aw_wait_q, w_wait_q;
  logic [31:0]   ar_addr_q, aw_addr_q;
  logic [7:0]    ar_len_q, aw_len_q;
  logic [AXI_DATA_W-1:0] w_data_q;
  logic          w_last_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ar_wait_q <= 1'b0;
      aw_wait_q <= 1'b0;
      w_wait_q  <= 1'b0;
      ar_addr_q <= '0;
      aw_addr_q <= '0;
      ar_len_q  <= '0;
      aw_len_q  <= '0;
      w_data_q  <= '0;
      w_last_q  <= 1'b0;
    end else begin
      ar_wait_q <= axi_arvalid_o && !axi_arready_i;
      aw_wait_q <= axi_awvalid_o && !axi_awready_i;
      w_wait_q  <= axi_wvalid_o && !axi_wready_i;
      if (axi_arvalid_o && !axi_arready_i) begin
        ar_addr_q <= axi_araddr_o;
        ar_len_q  <= axi_arlen_o;
      end
      if (axi_awvalid_o && !axi_awready_i) begin
        aw_addr_q <= axi_awaddr_o;
        aw_len_q  <= axi_awlen_o;
      end
      if (axi_wvalid_o && !axi_wready_i) begin
        w_data_q <= axi_wdata_o;
        w_last_q <= axi_wlast_o;
      end
      if (ar_wait_q) begin
        if (!axi_arvalid_o) $fatal(1, "sxrv_hblsu: ARVALID withdrawn before ARREADY");
        if ((axi_araddr_o !== ar_addr_q) || (axi_arlen_o !== ar_len_q))
          $fatal(1, "sxrv_hblsu: AR payload changed while waiting");
      end
      if (aw_wait_q) begin
        if (!axi_awvalid_o) $fatal(1, "sxrv_hblsu: AWVALID withdrawn before AWREADY");
        if ((axi_awaddr_o !== aw_addr_q) || (axi_awlen_o !== aw_len_q))
          $fatal(1, "sxrv_hblsu: AW payload changed while waiting");
      end
      if (w_wait_q) begin
        if (!axi_wvalid_o) $fatal(1, "sxrv_hblsu: WVALID withdrawn before WREADY");
        if ((axi_wdata_o !== w_data_q) || (axi_wlast_o !== w_last_q))
          $fatal(1, "sxrv_hblsu: W payload changed while waiting");
      end
      if (accept) begin
        if (64'(req_i.rs1) + 64'(LANES * LANE_BYTES) > 64'h1_0000_0000)
          $fatal(1, "sxrv_hblsu: request does not fit the 32-bit AXI address space");
        if ((op_is_ld || op_is_st) && (req_i.vl != 64'(LANES * ELEMS)))
          $display("sxrv_hblsu: note: vl=%0d is not the Phase 1 geometry of %0d elements; the unit moves the whole register",
                   req_i.vl, LANES * ELEMS);
        if (op_is_ld && (32'(req_i.pr_dst) >= 32'(VRF_REGS)))
          $display("sxrv_hblsu: note: load destination %0d is outside the %0d-register VRF",
                   req_i.pr_dst, VRF_REGS);
        if (op_is_st && (32'(req_i.pr_src2) >= 32'(VRF_REGS)))
          $display("sxrv_hblsu: note: store source %0d is outside the %0d-register VRF",
                   req_i.pr_src2, VRF_REGS);
      end
    end
  end
  // synopsys translate_on

endmodule

`endif
