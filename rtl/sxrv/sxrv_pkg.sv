// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// SX-RV package: parameters, the provisional custom-opcode map, decode, and the
// structures exchanged between the CV-X-IF front end and the vector sequencer.
//
// The opcode map below is *provisional* (v0) and lives in exactly one place so that
// freezing it before P1 is a one-file change. Forwarding this map into LLVM's
// TableGen is a P2 task; until then `v0` is what the assembler macros in
// docs/reports/09 assume.

`ifndef SXRV_PKG_SV
`define SXRV_PKG_SV

// Structural parameters are generated from the design point in
// generator/config/baseline.json so that the RTL and the analyzer cannot disagree
// about a size. Edit the JSON and run `make generator`; the header is checked in and
// `make check` fails when it is stale.
`include "sxrv_config.svh"

package sxrv_pkg;

  // ---------------------------------------------------------------------------
  // Sizing (generated: rtl/sxrv/sxrv_config.svh)
  // ---------------------------------------------------------------------------
  parameter int unsigned XLEN        = `SXRV_CFG_XLEN;
  parameter int unsigned CORES       = `SXRV_CFG_CORES;
  parameter int unsigned LANES       = `SXRV_CFG_LANES;
  parameter int unsigned VLEN_BITS   = `SXRV_CFG_VLEN_BITS;
  parameter int unsigned VL_ELEMS    = `SXRV_CFG_VL_ELEMS;
  parameter int unsigned ELEMS_PER_LANE = `SXRV_CFG_ELEMS_PER_LANE;
  parameter int unsigned VIQ_DEPTH   = `SXRV_CFG_VIQ_DEPTH;   // chaining/issue window
  parameter int unsigned DISP_PORTS  = `SXRV_CFG_DISP_PORTS;  // vector issue ports (1i-2p)
  parameter int unsigned SCALAR_ISSUE_WIDTH = `SXRV_CFG_SCALAR_ISSUE_WIDTH;  // CVA6 stays 1
  parameter int unsigned ARCH_VREGS  = `SXRV_CFG_ARCH_VREGS;
  parameter int unsigned PHYS_VREGS  = `SXRV_CFG_PHYS_VREGS;  // 6 x 32, one checkpoint per group
  parameter int unsigned AR_BITS     = $clog2(ARCH_VREGS);   // 5
  parameter int unsigned PR_BITS     = $clog2(PHYS_VREGS);   // 8
  parameter int unsigned ID_W        = `SXRV_CFG_ID_W;        // CV-X-IF transaction id
  parameter int unsigned DMA_TAGS    = `SXRV_CFG_DMA_TAGS;

  parameter int unsigned NUM_FU      = `SXRV_CFG_NUM_FU;

  // ---------------------------------------------------------------------------
  // Phase 1 execution geometry
  // ---------------------------------------------------------------------------
  // The die carries LANES (8) lanes per core; RTL simulation defaults to four of them
  // so that a full vector instruction retires in a testbench-sized number of cycles.
  // One parameter flips it: `sxrv_core #(.N_LANES(8))`, and the testbench runs the
  // same program on both.
  parameter int unsigned SIM_LANES   = 4;

  // Vector register file, per lane: BANKS x BANK_BYTES, one 128-bit word per address,
  // one read and one write per bank per cycle. At the specification geometry
  // (32 registers x 32 elements x 64 bits) that is 8 x 1 KB; at the Phase 1 rename
  // point (PHYS 64) it is the same eight banks at 2 KB each.
  parameter int unsigned VRF_BANKS      = 8;
  parameter int unsigned VRF_WORD_BITS  = 128;
  parameter int unsigned VRF_REGS       = 64;   // physical vector registers per lane
  parameter int unsigned VRF_PHYS_SIM   = 64;   // RAT allocation point in Phase 1
  // Read ports per lane: three datapath operands (vs1, vs2 and the vd accumulator that the
  // tail merge and the FMA both read) plus one for the store drain. Four is the number the
  // Phase 2 lane needs; the bank remains physically 1R1W and arbitration is per bank, so
  // this parameter sizes the read decoders and the output muxing, not the storage.
  parameter int unsigned VRF_RD_PORTS   = 4;
  // Read-port indices, so the lane and the register file cannot disagree about them.
  parameter int unsigned RD_PORT_VS1    = 0;
  parameter int unsigned RD_PORT_VS2    = 1;
  parameter int unsigned RD_PORT_ACC    = 2;
  parameter int unsigned RD_PORT_DRAIN  = 3;
  parameter int unsigned TLB_ENTRIES = `SXRV_CFG_TLB_ENTRIES; // 128 when the die allows
  parameter int unsigned TLB_WAYS    = `SXRV_CFG_TLB_WAYS;
  parameter int unsigned PTW_PORTS   = `SXRV_CFG_PTW_PORTS;    // scalar, hblsu, holsu

  // ---------------------------------------------------------------------------
  // Function units
  // ---------------------------------------------------------------------------
  typedef enum logic [2:0] {
    FU_VFU   = 3'd0,  // FMA / ALU / shift-permute / mask
    FU_MXU   = 3'd1,  // 32x32xk outer-product array, accumulator tiles
    FU_SFU   = 3'd2,  // exp2/log2/rcp/rsqrt/sin/cos, reductions
    FU_HBLSU = 3'd3,  // unit-stride wide path
    FU_HOLSU = 3'd4,  // stride + indexed, deep outstanding
    FU_DMA   = 3'd5,  // async 2D tile DMA
    // Reserved in Phase 1. The slot exists so that the dispatcher, the scoreboard and the
    // completion channels already carry a port for it: enabling the permutation unit in
    // Phase 2 is then a matter of driving disp_ready_i[FU_PERM] and done_valid_i[FU_PERM],
    // not of widening every struct and re-timing the queue.
    FU_PERM  = 3'd6,
    FU_TIE   = 3'd7   // deliberately unassigned; decode never produces it
  } fu_e;

  // ---------------------------------------------------------------------------
  // Operations
  // ---------------------------------------------------------------------------
  typedef enum logic [3:0] {
    OP_NONE       = 4'd0,
    OP_VALU       = 4'd1,  // ordinary RVV arithmetic (FMA/ALU/shift/mask)
    OP_VREC       = 4'd2,  // vrec.vv / vrec.vf
    OP_VSCAN      = 4'd3,  // vscan.vv
    OP_VEXPAND    = 4'd4,  // vexpand.vm
    OP_VBREV      = 4'd5,  // vbrev.v
    OP_VLD        = 4'd6,  // unit-stride / stride load
    OP_VST        = 4'd7,
    OP_VLD_ACC    = 4'd8,  // vld.acc.h/.v, vld.tile
    OP_VST_ACC    = 4'd9,  // vst.acc.h/.v (transpose + quantise in writeback)
    OP_VGATHER    = 4'd10, // vrgather.acc
    OP_VMMACC     = 4'd11, // vmmacc.k32
    OP_VSFU       = 4'd12, // vsfu.*
    OP_DMA2D      = 4'd13, // dma.2d.*
    OP_FENCE_V    = 4'd14, // fence.v
    OP_DMA_WAIT   = 4'd15  // dma.wait(tag)
  } op_e;

  // ---------------------------------------------------------------------------
  // Provisional custom-opcode map (v0)
  // ---------------------------------------------------------------------------
  // Every custom instruction sits in a reserved or standard-vector encoding so that
  // an unimplemented opcode traps as illegal rather than executing garbage.
  localparam logic [6:0] OPC_LOAD_FP  = 7'b0000111;
  localparam logic [6:0] OPC_STORE_FP = 7'b0100111;
  localparam logic [6:0] OPC_OP_V     = 7'b1010111;
  localparam logic [6:0] OPC_CUSTOM0  = 7'b0001011;
  localparam logic [2:0] F3_VECTOR    = 3'b111;

  // Phase 1 lane sub-encodings. The whole OP-V/funct3=111 space is ours (see the map
  // above), so the vector ALU and the FP64 FMA get their own funct6 codes here. They are
  // provisional in exactly the same sense as the map: one file to change before freeze.
  // Note that bit 31 of an OP-V word is 1 by construction (it is funct6[5]), so every
  // legal funct6 is >= 6'h20. The integer ALU therefore lives at 6'h25 and the FP64
  // operators at 6'h26..6'h29; 6'h20..6'h24 and 6'h30/6'h38/6'h3E/6'h3F were already
  // taken by the provisional map above. An earlier revision placed the ALU at 6'h00,
  // which cannot be encoded as OP-V at all.
  // One funct6 per operator. funct3 is *not* available to carry the operator: an OP-V
  // word must keep funct3 = 111 to stay inside the encoding this project owns, so the
  // operator has to live in funct6. An earlier revision put it in funct3 and the
  // sequencer, which checks funct3 = 111, silently dropped every ALU instruction.
  localparam logic [5:0] F6_VADD       = 6'h2A;   // integer operators, one code each
  localparam logic [5:0] F6_VSUB       = 6'h2B;
  localparam logic [5:0] F6_VAND       = 6'h2C;
  localparam logic [5:0] F6_VOR        = 6'h2D;
  localparam logic [5:0] F6_VXOR       = 6'h2E;
  localparam logic [5:0] F6_VMUL       = 6'h2F;
  localparam logic [5:0] F6_VFADD      = 6'h26;   // vd = vs2 + vs1, IEEE-754 binary64
  localparam logic [5:0] F6_VFSUB      = 6'h27;
  localparam logic [5:0] F6_VFMUL      = 6'h28;
  localparam logic [5:0] F6_VFMA       = 6'h29;   // vd = vs2 * vs1 + vd (fused)

  localparam logic [5:0] F6_VLD        = 6'h00;
  localparam logic [5:0] F6_VLD_ACC    = 6'h01;
  localparam logic [5:0] F6_VST        = 6'h00;
  localparam logic [5:0] F6_VST_ACC    = 6'h01;
  localparam logic [5:0] F6_VREC       = 6'h20;
  localparam logic [5:0] F6_VSCAN      = 6'h21;
  localparam logic [5:0] F6_VEXPAND    = 6'h22;
  localparam logic [5:0] F6_VBREV      = 6'h23;
  localparam logic [5:0] F6_VGATHER    = 6'h24;
  localparam logic [5:0] F6_VMMACC     = 6'h30;
  localparam logic [5:0] F6_VSFU       = 6'h38;
  localparam logic [5:0] F6_FENCE_V    = 6'h3E;
  localparam logic [5:0] F6_DMA_WAIT   = 6'h3F;

  // ---------------------------------------------------------------------------
  // Decode result
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic        valid;        // instruction belongs to SX-RV
    fu_e         fu;
    op_e         op;
    logic [4:0]  vd;           // architectural destination vector register
    logic [4:0]  vs1;
    logic [4:0]  vs2;
    logic [4:0]  rd;           // scalar destination (writeback ops only)
    logic        wb;           // writes a scalar GPR through the CV-X-IF result port
    logic        writes_vreg;  // allocates a physical vector register
    logic [2:0]  dma_tag;      // dma.wait(tag)
  } decoded_t;

  // ---------------------------------------------------------------------------
  // VIQ entry: everything needed to dispatch, complete and retire an operation
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic        valid;
    logic [31:0] instr;
    logic [ID_W-1:0]  id;      // CV-X-IF transaction id, copied into the result
    fu_e         fu;
    op_e         op;
    logic [AR_BITS-1:0] vd_arch;
    logic [AR_BITS-1:0] vs1_arch;
    logic [AR_BITS-1:0] vs2_arch;
    logic [PR_BITS-1:0] pr_dst;
    logic [PR_BITS-1:0] pr_old;
    logic [PR_BITS-1:0] pr_src1;
    logic [PR_BITS-1:0] pr_src2;
    logic        has_pr_dst;
    logic        wb;
    logic [4:0]  rd;
    logic        writes_vreg;
    // The operation reads vd as a third source (vfmacc-style read-modify-write), so it
    // depends on whoever produced the *old* mapping of vd. Renaming removes WAR, but this
    // is a genuine RAW and the queue has to track it: without the flag an FMA can dispatch
    // before the load that fills the accumulator retires, and reads whatever the physical
    // register happened to hold.
    logic        reads_vd;
    logic        is_fence;
    logic        is_dmawait;
    logic [2:0]  dma_tag;
    logic [63:0] rs1;
    logic [63:0] rs2;
    logic [63:0] vl;
    logic [63:0] vtype;
    logic [5:0]  seq;          // allocation order, monotonic, wraps at 64
    logic [3:0]  gen;          // incarnation tag, so a stale completion is dropped
  } viq_entry_t;

  // ---------------------------------------------------------------------------
  // Dispatch request handed to a function unit
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic [3:0]  idx;          // VIQ slot, returned on completion
    logic [31:0] instr;
    fu_e         fu;
    op_e         op;
    logic [ID_W-1:0] id;
    logic [AR_BITS-1:0] vd_arch;
    logic [AR_BITS-1:0] vs1_arch;
    logic [AR_BITS-1:0] vs2_arch;
    logic [PR_BITS-1:0] pr_dst;
    logic [PR_BITS-1:0] pr_src1;
    logic [PR_BITS-1:0] pr_src2;
    logic [63:0] rs1;
    logic [63:0] rs2;
    logic [63:0] vl;
    logic [63:0] vtype;
    logic        wb;
    logic [4:0]  rd;
    logic [3:0]  gen;
    // Old mapping of vd, i.e. the register the operation reads as an accumulator
    // (vfmacc-style read-modify-write). It is not pr_dst: pr_dst is the fresh physical
    // register the result is written to, and reading that one would read garbage.
    logic [PR_BITS-1:0] pr_acc;
  } disp_req_t;

  // Completion response from a function unit
  typedef struct packed {
    logic [3:0]  idx;
    logic [63:0] data;         // scalar writeback value when wb is set
    logic        fault;        // precise fault detected before commit
    logic [63:0] tval;
    logic [3:0]  gen;          // must match the slot's incarnation
  } done_t;

  // ---------------------------------------------------------------------------
  // Lane operation: what one lane executes for a dispatched OP_VALU
  // ---------------------------------------------------------------------------
  typedef enum logic [3:0] {
    LOP_NONE = 4'd0,
    LOP_ADD  = 4'd1,   // 64-bit integer
    LOP_SUB  = 4'd2,
    LOP_AND  = 4'd3,
    LOP_OR   = 4'd4,
    LOP_XOR  = 4'd5,
    LOP_MUL  = 4'd6,
    LOP_FADD = 4'd7,   // IEEE-754 binary64
    LOP_FSUB = 4'd8,
    LOP_FMUL = 4'd9,
    LOP_FFMA = 4'd10   // vd = vs2 * vs1 + vd, one rounding
  } lane_op_e;

  function automatic lane_op_e sxrv_lane_decode(input logic [31:0] instr);
    logic [5:0] f6;
    begin
      f6 = instr[31:26];
      sxrv_lane_decode = LOP_NONE;
      case (f6)
        F6_VADD:  sxrv_lane_decode = LOP_ADD;
        F6_VSUB:  sxrv_lane_decode = LOP_SUB;
        F6_VAND:  sxrv_lane_decode = LOP_AND;
        F6_VOR:   sxrv_lane_decode = LOP_OR;
        F6_VXOR:  sxrv_lane_decode = LOP_XOR;
        F6_VMUL:  sxrv_lane_decode = LOP_MUL;
        F6_VFADD: sxrv_lane_decode = LOP_FADD;
        F6_VFSUB: sxrv_lane_decode = LOP_FSUB;
        F6_VFMUL: sxrv_lane_decode = LOP_FMUL;
        F6_VFMA:  sxrv_lane_decode = LOP_FFMA;
        default:  sxrv_lane_decode = LOP_NONE;
      endcase
    end
  endfunction

  function automatic logic sxrv_lane_is_fp(input lane_op_e op);
    return (op == LOP_FADD) || (op == LOP_FSUB) || (op == LOP_FMUL) || (op == LOP_FFMA);
  endfunction

  // ---------------------------------------------------------------------------
  // Decode
  // ---------------------------------------------------------------------------
  function automatic decoded_t sxrv_decode(input logic [31:0] instr);
    decoded_t d;
    logic [6:0] opc;
    logic [2:0] f3;
    logic [5:0] f6;
    begin
      d          = '0;
      d.valid    = 1'b0;
      d.fu       = FU_VFU;
      d.op       = OP_NONE;
      opc        = instr[6:0];
      f3         = instr[14:12];
      f6         = instr[31:26];
      d.vd       = instr[11:7];
      d.vs1      = instr[19:15];
      d.vs2      = instr[24:20];
      d.rd       = instr[11:7];
      d.dma_tag  = instr[17:15];

      unique case (opc)
        OPC_LOAD_FP: begin
          if (f3 == F3_VECTOR) begin
            d.valid = 1'b1;
            d.fu    = FU_HBLSU;
            if (f6 == F6_VLD_ACC) begin
              d.op          = OP_VLD_ACC;
              d.writes_vreg = 1'b0;   // writes an accumulator tile, not the VRF
            end else begin
              d.op          = OP_VLD;
              d.writes_vreg = 1'b1;
            end
          end
        end
        OPC_STORE_FP: begin
          if (f3 == F3_VECTOR) begin
            d.valid = 1'b1;
            d.fu    = FU_HBLSU;
            d.op    = (f6 == F6_VST_ACC) ? OP_VST_ACC : OP_VST;
          end
        end
        OPC_OP_V: begin
          if (f3 == F3_VECTOR) begin
            d.valid       = 1'b1;
            d.writes_vreg = 1'b1;
            d.fu          = FU_VFU;
            unique case (f6)
              F6_VADD,
              F6_VSUB,
              F6_VAND,
              F6_VOR,
              F6_VXOR,
              F6_VMUL,
              F6_VFADD,
              F6_VFSUB,
              F6_VFMUL,
              F6_VFMA:     d.op = OP_VALU;
              F6_VREC:     d.op = OP_VREC;
              F6_VSCAN:    d.op = OP_VSCAN;
              F6_VEXPAND:  begin d.op = OP_VEXPAND; d.fu = FU_SFU; end
              F6_VBREV:    d.op = OP_VBREV;
              F6_VGATHER:  begin d.op = OP_VGATHER; d.fu = FU_HOLSU; end
              F6_VMMACC:   begin d.op = OP_VMMACC; d.fu = FU_MXU; d.writes_vreg = 1'b0; end
              F6_VSFU:     begin d.op = OP_VSFU;   d.fu = FU_SFU; end
              F6_FENCE_V:  begin d.op = OP_FENCE_V; d.writes_vreg = 1'b0; end
              F6_DMA_WAIT: begin d.op = OP_DMA_WAIT; d.writes_vreg = 1'b0; d.dma_tag = instr[17:15]; end
              default:     d.valid = 1'b0;
            endcase
          end
        end
        OPC_CUSTOM0: begin
          if (f3 == 3'b000) begin
            d.valid       = 1'b1;
            d.op          = OP_DMA2D;
            d.fu          = FU_DMA;
            d.writes_vreg = 1'b0;
          end
        end
        default: d.valid = 1'b0;
      endcase

      // Only dma.wait reports status in a scalar register in opcode map v0.
      d.wb = (d.op == OP_DMA_WAIT) && (d.rd != 5'd0);
      if (!d.valid) d.op = OP_NONE;
      return d;
    end
  endfunction

  // Does this operation touch memory? Used for in-order memory dispatch.
  function automatic logic sxrv_is_mem(input op_e op);
    return (op == OP_VLD) || (op == OP_VST) || (op == OP_VLD_ACC) ||
           (op == OP_VST_ACC) || (op == OP_VGATHER) || (op == OP_DMA2D);
  endfunction

  // Reads two vector source registers?
  function automatic logic sxrv_reads_two(input op_e op);
    return (op == OP_VALU) || (op == OP_VREC) || (op == OP_VSCAN);
  endfunction

endpackage

`endif
