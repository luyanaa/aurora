// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// SX-RV package: parameters, the instruction encoding map, decode, and the structures
// exchanged between the CV-X-IF front end and the vector sequencer.
//
// The map lives in exactly one place (here) so that a change is a one-file change.
// Forwarding it into LLVM's TableGen is a P2 task.
//
// ===========================================================================
// Instruction encoding map (v1) — three namespaces, no overlap
// ===========================================================================
//   1. the standard RVV 1.0 subset that the datapath executes, in the standard
//      encodings, with the SEW and LMUL ranges checked by the vtype resolver;
//   2. the standard vector-configuration encodings (OP-V funct3 = 111), decoded and
//      retired as a no-op until the vector CSR file exists;
//   3. the SX extensions, moved wholesale into custom-0 (0x0B), custom-1 (0x2B) and
//      custom-2 (0x5B, added for vmpanel.v once both earlier funct3 spaces were full;
//      the FP8 conversion group lives there too, funct3 = 001). No SX custom
//      instruction uses any bit position in OP-V, load-FP or store-FP.
//
// The previous revision used OP-V funct3 = 111 as a private space for vadd/vfadd/
// vfmacc. In RVV 1.0 that is the vector-configuration encoding (vsetvli/vsetivli/
// vsetvl), so the private map collided with the standard one. Two claims that used to
// be in this header were wrong and are deleted with the map: that "bit 31 of an OP-V
// word must be 1" (bit 31 is funct6[5] and is 0 for every funct6 below 0x20; vadd is
// funct6 = 000000) and that "funct3 is not available to carry the operator" (funct3 is
// the *format* — OPIVV/OPFVV/OPMVV/OPIVI/OPIVX/OPFVF/OPMVX — which is exactly how
// vadd.vv, vadd.vx and vadd.vi share funct6 = 000000 and how vadd/vfadd both use
// funct6 = 000000 while differing in funct3).
//
// ---------------------------------------------------------------------------
// Major opcode 0x07 (LOAD-FP) and 0x27 (STORE-FP): vector load / store
// ---------------------------------------------------------------------------
// Field positions, per RVV 1.0 §7.8 (verified against the assembler, not guessed):
//
//   [31:29] nf        3 bits, number of fields; 000 = a single field
//   [28]    mew       1 bit, 0 = SEW, 1 = reserved (wider-than-ELF memory element)
//   [27:26] mop       2 bits: 00 unit-stride, 01 indexed-unordered,
//                             10 strided, 11 indexed-ordered
//   [25]    vm        1 bit: 1 = unmasked, 0 = masked by v0
//   [24:20] rs2       index or stride register (mop = 01 / 10)
//           lumop     load sub-opcode  (mop = 00, loads)
//           sumop     store sub-opcode (mop = 00, stores)
//   [19:15] rs1       base address (scalar)
//   [14:12] width     000 = 8-bit, 101 = 16-bit, 110 = 32-bit, 111 = 64-bit
//   [11:7]  vd / vs3  destination (load) or data register (store)
//   [6:0]   opcode    0000111 = LOAD-FP, 0100111 = STORE-FP
//
// Note that mop is *not* bits [26:25] and vm is *not* bit [26]; the pair sits one
// position higher than a casual read of the diagram suggests. Evidence: vle64.v v1,(x2)
// assembles to 0x02017087 (mop = 00, vm = 1) and vluxei64.v v1,(x2),v3 to 0x06317087
// (mop = 01 in bits [27:26], vm = 1 in bit 25).
//
// ---------------------------------------------------------------------------
// The whole map
// ---------------------------------------------------------------------------
// | major          | funct3        | funct6 / other                | instruction  | op_e      | unit  |
// | 0x07 LOAD-FP   | 111 (width64) | mop=00 nf=0 mew=0 lumop=00000 | vle64.v      | OP_VLD    | HBLSU |
// | 0x07 LOAD-FP   | 111           | mop=10 (stride in rs2)        | vlse64.v     | OP_VLD    | HBLSU |
// | 0x07 LOAD-FP   | 111           | mop=01 (index in rs2)         | vluxei64.v   | OP_VGATHER| HOLSU |
// | 0x27 STORE-FP  | 111           | mop=00 nf=0 mew=0 sumop=00000 | vse64.v      | OP_VST    | HBLSU |
// | 0x27 STORE-FP  | 111           | mop=10 (stride in rs2)        | vsse64.v     | OP_VST    | HBLSU |
// | 0x27 STORE-FP  | 111           | mop=01 (index in rs2)         | vsuxei64.v   | OP_VSCATTER| HOLSU|
// | 0x57 OP-V      | 000 OPIVV     | 000000                        | vadd.vv      | OP_VALU   | VFU   |
// | 0x57 OP-V      | 000 OPIVV     | 000010                        | vsub.vv      | OP_VALU   | VFU   |
// | 0x57 OP-V      | 000 OPIVV     | 001001                        | vand.vv      | OP_VALU   | VFU   |
// | 0x57 OP-V      | 000 OPIVV     | 001010                        | vor.vv       | OP_VALU   | VFU   |
// | 0x57 OP-V      | 000 OPIVV     | 001011                        | vxor.vv      | OP_VALU   | VFU   |
// | 0x57 OP-V      | 010 OPMVV     | 100101                        | vmul.vv      | OP_VALU   | VFU   |
// | 0x57 OP-V      | 001 OPFVV     | 000000                        | vfadd.vv     | OP_VALU   | VFU   |
// | 0x57 OP-V      | 001 OPFVV     | 000010                        | vfsub.vv     | OP_VALU   | VFU   |
// | 0x57 OP-V      | 001 OPFVV     | 101100                        | vfmacc.vv    | OP_VALU   | VFU   |
// | 0x57 OP-V      | 001 OPFVV     | 100000                        | vfdiv.vv     | OP_VALU*  | VFU   |
// | 0x57 OP-V      | 001 OPFVV     | 110001                        | vfwredusum.vs| OP_VALU   | PERM  |
// | 0x57 OP-V      | 001 OPFVV     | 110011                        | vfwredosum.vs| OP_VALU   | PERM  |
// | 0x57 OP-V      | 111           | bit 31 = 0                    | vsetvli      | OP_VSETVL | -     |
// | 0x57 OP-V      | 111           | bits [31:30] = 11             | vsetivli     | OP_VSETVL | -     |
// | 0x57 OP-V      | 111           | bits [31:25] = 1000000        | vsetvl       | OP_VSETVL | -     |
// | 0x0B custom-0  | 000           | 000000 vv / 000001 vf         | vrec         | OP_VREC   | VFU   |
// | 0x0B custom-0  | 001           |                               | vscan        | OP_VSCAN  | VFU   |
// | 0x0B custom-0  | 010           |                               | vexpand      | OP_VEXPAND| PERM  |
// | 0x0B custom-0  | 011           |                               | vbrev        | OP_VBREV  | VFU   |
// | 0x0B custom-0  | 100           |                               | vsfu         | OP_VSFU   | SFU   |
// | 0x0B custom-0  | 101           |                               | vld.acc      | OP_VLD_ACC| HBLSU |
// | 0x0B custom-0  | 110           |                               | vst.acc      | OP_VST_ACC| HBLSU |
// | 0x0B custom-0  | 111           |                               | fence.v      | OP_FENCE_V| -     |
// | 0x2B custom-1  | 000           | k in [19:15], fmt in [24:22], vm in [25], tile in [11:7] | vmmacc.k32   | OP_VMMACC | MXU   |
// | 0x2B custom-1  | 001           |                               | dma.2d       | OP_DMA2D  | DMA   |
// | 0x2B custom-1  | 010           | tag = inst[17:15]             | dma.wait     | OP_DMA_WAIT|-    |
// | 0x2B custom-1  | 011           |                               | vrgather.acc | OP_VGATHER| HOLSU |
// | 0x2B custom-1  | 100           | vreg=[11:7], acc=[17:15], half=[20] | vmread.v  | OP_VMREAD | MXU/bridge |
// | 0x2B custom-1  | 101           | vreg=[11:7], acc=[17:15], half=[20] | vmwrite.v | OP_VMWRITE| MXU/bridge |
// | 0x2B custom-1  | 110           | acc=[17:15], half=[20] reserved 0| vmzero.m     | OP_VMZERO | MXU/bridge |
// | 0x2B custom-1  | 111           | acc=[17:15], half=[20] reserved 0| vmflush.m    | OP_VMFLUSH| MXU/bridge |
// | 0x5B custom-2  | 000           | vreg=[11:7], opnd=[21], panel=[20] | vmpanel.v | OP_VMPANEL| MXU/feed |
// | 0x5B custom-2  | 001           | subop=[31:26] 0..5, vm=[25], vs2=[24:20], vs1=0, vd=[11:7] | vf8cvtw/vf8cvtn | OP_VSFU | SFU |
// | 0x5B custom-2  | 001           | subop 000000                  | vf8cvtw.f16  | OP_VSFU   | SFU   |
// | 0x5B custom-2  | 001           | subop 000001                  | vf8cvtw.bf16 | OP_VSFU   | SFU   |
// | 0x5B custom-2  | 001           | subop 000010                  | vf8cvtw.f32  | OP_VSFU   | SFU   |
// | 0x5B custom-2  | 001           | subop 000011                  | vf8cvtn.f32  | OP_VSFU   | SFU   |
// | 0x5B custom-2  | 001           | subop 000100                  | vf8cvtn.f16  | OP_VSFU   | SFU   |
// | 0x5B custom-2  | 001           | subop 000101                  | vf8cvtn.bf16 | OP_VSFU   | SFU   |
//
//   * vfdiv decodes so that it is *recognised* (a legal RVV instruction, not an
//     illegal one) and faults at the VFU, which has no divide datapath.
//   * inside custom-0/custom-1, funct6 is a sub-opcode only where the map needs one
//     (vrec.vv = 000000, vrec.vf = 000001); everywhere else it is 000000 in the
//     encodings this project emits, and ignore-on-decode otherwise.
//   * dma.wait's tag is carved out of the rs1 field (inst[17:15]), so a tag is three
//     bits and rs1[4:3] are unused.
//   * vmmacc.k32's fields are carved out of the same real estate the R-type would use:
//     k is the rs1 field (inst[19:15]), fmt is the low three bits of rs2 (inst[24:22], so
//     rs2[1:0] are unused), vm is inst[25], the accumulator control is the rd field
//     (inst[11:7]) and the zeroed acquire is inst[12]. Within inst[11:7]: bit 0 = load,
//     bit 1 = store, bits 4:2 = `acc_id`, one of eight accumulator tiles. None of these is
//     a register operand: a matrix operation's shape is immediate, which is what lets it
//     be decided at dispatch instead of at issue. The two low bits keep the meaning they
//     had when the field was a four-value mode, so `acc_id = 0, zero = 0` is bit-identical
//     to the original encoding. The decode deliberately carries none of them - `sxrv_mxu` re-reads
//     `disp_req_t.instr`, because a shape that the queue does not need is a shape the
//     queue should not store (reports/16 section 16.5).
//   * vrgather.acc reuses OP_VGATHER because it is the same unit and the same memory
//     ordering class as an indexed load; decoded_t.writes_vreg tells the two apart
//     (a gather allocates a vector register, an accumulator gather does not).
//   * custom-0 and custom-1 have no free funct3 left, so the VRF -> operand-panel transfer
//     `vmpanel.v` takes a third major opcode: RISC-V custom-2 (0x5B), funct3 = 000, base
//     funct6 = 000000. Its fields reuse the real estate vmmacc already uses so a scheduler
//     reads one matrix field map: the source VRF register is the vd field (inst[11:7], like
//     vmwrite), the operand select is inst[21] (0 = A, 1 = B) and the panel select is
//     inst[20], the same bit vmmacc calls its panel. inst[19:15], inst[14:12] (funct3) and
//     inst[31:22] are reserved and must be zero; the MXU checks them and faults with cause 2
//     rather than computing a different panel than the one the instruction named.
//   * the FP8 conversion group also lives in custom-2 (0x5B), funct3 = 001: sub-op in
//     bits [31:26] (0..5), vm in bit 25, source vs2 in [24:20], reserved-zero vs1 in
//     [19:15], destination vd in [11:7]. It leaves OP-V entirely, so the standard OPFVV
//     instructions at 0x30..0x3F keep their standard meaning.
//
// ---------------------------------------------------------------------------
// Legal-with-fault versus illegal, and why
// ---------------------------------------------------------------------------
// The rule is: a *well-formed RVV 1.0 encoding* that this implementation does not
// execute decodes as valid and the unit faults (done.fault with the instruction word in
// tval, which the sequencer turns into a precise trap). An encoding that is not RVV at
// all, or that we cannot route to a unit that would reject it, is left valid = 0 and
// CV-X-IF reports it as an illegal instruction.
//
// Consequences, all deliberate:
//   * OP-V, funct3 = OPIVV/OPFVV/OPMVV/OPIVI/OPIVX/OPFVF/OPMVX: valid, op = OP_VALU.
//     The implemented subset is a (funct3, funct6) pair with vm = 1; the .vv, .vx and .vi
//     forms of the integer group share one execution operation and differ only in where
//     the second source comes from. The masked forms, vfdiv, vfmin, vrgather, the
//     reductions, the compare-to-mask group and the widening group are legal RVV that
//     faults at the VFU instead of being mis-reported as illegal. sxrv_int_pkg::sxrv_lane_ctrl() is the
//     single place that decides "implemented"; an OC_NONE answer is what makes the VFU fault.
//   * OP-V, funct3 = 111: the three configuration instructions decode; the remainder of
//     that encoding space (bit 31 = 1 with bits [29:25] != 00000, or bits [31:30] = 10)
//     is *not* an RVV instruction and stays valid = 0.
//   * the FP8 conversion group is *not* in OP-V at all. It is the SX extension in
//     custom-2 (0x5B), funct3 = 001, with its sub-opcode in bits [31:26]. OPFVV
//     keeps its standard RVV 1.0 map: 0x30 vfwadd.vv, 0x31 vfwredusum.vs,
//     0x32 vfwsub.vv, 0x33 vfwredosum.vs, 0x34 vfwadd.wv, 0x36 vfwsub.wv,
//     0x38 vfwmul.vv, 0x3c vfwmacc.vv, 0x3d vfwnmacc.vv, 0x3e vfwmsac.vv,
//     0x3f vfwnmsac.vv. The two widening FP sum reductions keep their standard
//     places (0x31 unordered, 0x33 ordered) and are executed by PERM; every other
//     OPFVV word is a legal RVV encoding that decodes valid and faults at the VFU
//     when this implementation does not execute it, exactly like vfdiv.vv does.
//   * load/store: only width = 111, nf = 000, mew = 0, vm = 1 and mop = 00/01 is
//     decoded. Segment forms (nf != 0), mew = 1, the other widths,
//     whole-register/mask/fault-only-first lumop values and mop = 11 (indexed-ordered)
//     stay valid = 0, because neither LSU tests those fields: they would silently execute
//     as the plain form. Rejecting them at decode is the only way to guarantee they never
//     execute; when the units learn to check, they move back to legal-with-fault.
//
//     Two of those rejections are load-bearing rather than tidiness, and both were
//     unilateral execution of a correct encoding with the wrong semantics:
//       - masked forms (vm = 0) used to decode, and no unit has a mask operand, so
//         vle64.v with vm = 0 executed as the *unmasked* load. Masking is a datapath
//         property, so this rejection is a decode-level choice made for a specific
//         reason: the encoding is legal, we do not implement it, and executing the wrong
//         thing is worse than an illegal instruction. It goes back to legal-with-fault
//         the moment an LSU can test vm.
//       - strided forms (mop = 10) used to decode to OP_VLD/OP_VST, and the HBLSU never
//         looked at rs2: vlse64.v v1,(x2),x3 read a unit-stride vector from x2. The
//         stride is not an optional refinement of the address, it *is* the address, so
//         the form stops decoding until the HBLSU's address generator consumes rs2
//         (M3 in the milestone table of reports/15).

// ===========================================================================
// Retirement of the configuration instructions
// ===========================================================================
// vsetvli/vsetivli/vsetvl write no vector register and touch no unit: they decode to
// OP_VSETVL, retire in the queue and *do* write rd, with the computed vl as the scalar
// result (d.wb = 1). The architectural state they update - vtype, vl, vstart, vlenb - lives
// in sxrv_vcsr, not here; this file only supplies the arithmetic (sxrv_vset_* below) and the
// decode. The one hook they need is outside this file: the sequencer must include OP_VSETVL
// in entry_in.is_fence, which is the VIQ's only completion path that does not wait for a
// done_i from a unit. Until that line lands, an OP_VSETVL entry is dispatched to FU_VFU
// like any other op and faults there.

`ifndef SXRV_PKG_SV
`define SXRV_PKG_SV

// Structural parameters are generated from the design point in
// generator/config/baseline.json so that the RTL and the analyzer cannot disagree
// about a size. Edit the JSON and run `make generator`; the header is checked in and
// `make check` fails when it is stale.
`include "sxrv_config.svh"

// Register-file implementation selection. 0 is the behavioural flop array that the
// functional tests use; 1 replaces each of the eight 128 x 128 banks with a single-port
// SRAM, and 2 replaces the four 256 x 128 banks with a 1R1W SRAM.  The bank count follows
// the geometry because the bank hash has to stay a bijection: eight banks of 128 words and
// four banks of 256 words hold the same 16 KiB per lane, and each bank is one macro.
// Override with `-DSXRV_VRF_MEM_IMPL=n` for the SRAM-bank runs; default stays 0.
`ifndef SXRV_VRF_MEM_IMPL
`define SXRV_VRF_MEM_IMPL 0
`endif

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

  // ---------------------------------------------------------------------------
  // Element width
  // ---------------------------------------------------------------------------
  // One number, ELEN, and everything that moves an element is sized from it: the register
  // file, the lane datapath, both load/store units and the burst geometry. The register is
  // a fixed number of *bits* per lane (VRF_REG_BITS), so the element count of a register is
  // a view of that capacity at the current width rather than an independent number:
  //
  //   elems_per_lane(64) = 2048 / 64 = 32      elems_per_lane(32) = 2048 / 32 = 64
  //
  // That relation is the reason this section exists. Stage 2 of the FP32 work makes SEW a
  // runtime field of vtype, and a datapath that treated 32 elements per lane as a constant
  // would write a packed element pair into one element slot and corrupt every subsequent
  // access. Keeping the count derived means the second width cannot be added without the
  // geometry moving with it.
  parameter int unsigned ELEN_BITS   = `SXRV_CFG_ELEN;         // widest element, bits
  parameter int unsigned ELEN_BYTES  = ELEN_BITS / 8;
  parameter int unsigned VRF_REG_BITS = `SXRV_CFG_VRF_REG_BITS; // per register, per lane
  parameter int unsigned ELEN_MAX    = 64;   // ELEN_BITS is the architectural maximum

  // How many elements of `bits` a lane's register slice holds. Integer division is exact for
  // the widths the ISA allows (8/16/32/64 divide 2048), and the VRF refuses to elaborate
  // otherwise rather than silently truncating an element.
  function automatic int unsigned sxrv_elems_at(input int unsigned bits);
    return VRF_REG_BITS / bits;
  endfunction

  // ---------------------------------------------------------------------------
  // The element geometry: how many elements a granule holds, and how many a lane holds
  // ---------------------------------------------------------------------------
  // The storage unit is a 64-bit granule and the element is a view of it, so the number of
  // elements in a granule is a *width-dependent* number: 1 at SEW 64, 2 at SEW 32, 4 at SEW 16,
  // 8 at SEW 8. A datapath that hard-codes "one or two" can only ever be extended by adding a
  // second boolean, and the third width would then need a third; the width-dependent count is
  // a number, and a number has one definition.
  //
  // Everything that counts elements is sized from MAX_EPG rather than from the widths the
  // machine happens to accept today, so that adding a width does not mean re-deriving a counter
  // width in every module that counts: the counters below already express a lane holding
  // 256 elements, which is what SEW 8 needs.
  parameter int unsigned MAX_EPG         = ELEN_BITS / 8;          // 8 at ELEN 64
  parameter int unsigned MAX_ELEMS_LANE  = MAX_EPG * ELEMS_PER_LANE;
  // The vsew field of vtype. Named here rather than next to the resolver because the geometry
  // below is expressed in terms of them.
  localparam logic [2:0]  VSEW_64   = 3'b011;
  localparam logic [2:0]  VSEW_32   = 3'b010;
  // The narrow widths the geometry knows how to describe. They are *not* accepted by the
  // resolver yet - SEW 16 and SEW 8 need the mask unit, the load/store units and the element
  // policy to agree on how many elements a granule holds - but naming them here means the
  // geometry is expressed once, and enabling a width is a decision about the resolver rather
  // than a new constant in every module that counts elements.
  localparam logic [2:0]  VSEW_16   = 3'b001;
  localparam logic [2:0]  VSEW_8    = 3'b000;
  // The width of a count of elements: it has to hold MAX_ELEMS_LANE, and one more so that
  // "all of them" is distinguishable from "one too many".
  localparam int unsigned ELEM_COUNT_W   = $clog2(MAX_ELEMS_LANE + 1);
  // The width of an element index: it addresses an element of the lane.
  localparam int unsigned ELEM_IDX_W     = $clog2(MAX_ELEMS_LANE);
  // The width of a granule index inside a lane: the granule count does not depend on the
  // width, so this one does not move when a narrower width arrives.
  localparam int unsigned GRAN_IDX_W     = $clog2(ELEMS_PER_LANE);
  // The element width of a vtype, in bits. This is the *architectural* width and it is
  // total: it answers for every width the geometry knows, including the ones the resolver
  // does not accept.
  //
  // A unit that moves the elements asks a different question - "is this configuration one I
  // can serve?", and the answer to that is the *implemented* width, sxrv_vtype_sew_impl().
  // The two differ for a narrow vtype, and the difference is not academic: a vtype field of
  // zero is SEW 8 by the architectural definition, and this machine has no SEW 8. A unit that
  // asked the architectural question would move one byte per element where the machine moves
  // eight, which is a wrong answer rather than a fault.
  function automatic int unsigned sxrv_vtype_sew(input logic [63:0] vtype);
    case (vtype[5:3])
      VSEW_8:    sxrv_vtype_sew = 8;
      VSEW_16:   sxrv_vtype_sew = 16;
      VSEW_32:   sxrv_vtype_sew = 32;
      default:   sxrv_vtype_sew = ELEN_BITS;
    endcase
  endfunction

  // The element width this machine *implements* for a vtype: 16, 32 or 64.
  //
  // The architectural width and the implemented one differ for a narrow vtype, and the
  // difference matters in a way that is easy to get wrong. A unit that moves 8-byte
  // elements, or a datapath that divides a granule into elements, has to ask "is this
  // configuration one I can serve?", and the answer is the implemented width rather than
  // the architectural one. A narrow vtype never reaches such a unit through the machine -
  // the resolver rejects it - but it does reach it from a bench, where an unset vtype
  // field reads as zero, and zero is SEW 8 by the architectural definition and 64 by the
  // machine's own set of widths.  SEW 16 is implemented for the FP16/BF16 (Zvfbfa altfmt)
  // vector FP operations, and SEW 8 is implemented as the integer element width the FP8
  // conversion group uses as its bit container.  Memory units serve all four widths.
  function automatic int unsigned sxrv_vtype_sew_impl(input logic [63:0] vtype);
    case (vtype[5:3])
      VSEW_8:  return 8;
      VSEW_16: return 16;
      VSEW_32: return 32;
      default: return ELEN_BITS;
    endcase
  endfunction

  // Zvfbfa altfmt: when SEW=16, vtype[8]=1 redefines vector FP operations to BF16
  // (fpnew FP16ALT) instead of binary16.  As an SX-RV extension, at SEW=8 it selects
  // the FP8 variant the conversion group operates on (0 = E4M3, 1 = E5M2); it is
  // reserved with SEW 32/64.
  function automatic logic sxrv_vtype_altfmt(input logic [63:0] vtype);
    return vtype[8];
  endfunction

  // The shift that divides a granule into elements: the log2 of the number of elements in
  // it. One element at SEW 64, two at SEW 32, four at SEW 16, eight at SEW 8 - the whole
  // table in one line, and the capacity of the geometry (MAX_EPG) is the narrow end of it.
  //
  // The width that decides the shift is the *implemented* one, so that the datapath's
  // geometry and the width of the arithmetic it performs cannot disagree. Enabling a
  // narrow width is then one change in sxrv_vtype_sew_impl() and one in the resolver,
  // rather than a second definition of the geometry elsewhere.
  function automatic logic [1:0] sxrv_vtype_epg_shift(input logic [63:0] vtype);
    case (sxrv_vtype_sew_impl(vtype))
      8:        sxrv_vtype_epg_shift = 2'd3;
      16:       sxrv_vtype_epg_shift = 2'd2;
      32:       sxrv_vtype_epg_shift = 2'd1;
      default:  sxrv_vtype_epg_shift = 2'd0;
    endcase
  endfunction

  // How many elements a 64-bit storage granule holds at this width. The register file's
  // addressing does not change with the width - the granule is the storage unit and the
  // element is a view of it - so this is the number that turns an element index into the
  // granule the lane actually reads and writes.
  function automatic int unsigned sxrv_vtype_epg(input logic [63:0] vtype);
    return 1 << int'(sxrv_vtype_epg_shift(vtype));
  endfunction

  parameter int unsigned VIQ_DEPTH   = `SXRV_CFG_VIQ_DEPTH;   // chaining/issue window
  // Size of each lane's live-set readiness table. Derived, not a second knob: a register needs an
  // entry only while a producer is writing it, and at most one producer per queue entry can be
  // live, so the queue's depth is the exact bound. It used to be a literal 24 next to a VIQ depth
  // of 16, which is safe but only by hand - a design point with VIQ 32 and the same literal would
  // have stopped tracking producers silently. Two extra entries cover a slot that is freed and
  // reallocated in the same cycle, once per allocate port.
  parameter int unsigned GRP_LIVE_SLOTS = VIQ_DEPTH + 2 * DISP_PORTS;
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
  // Transaction id
  // ---------------------------------------------------------------------------
  // Every dispatched operation carries a tag, and the memory units latch that tag so a commit
  // grant or a completion meant for one operation cannot be taken by another. The tag has to be
  // unique for as long as the operation can live, and an operation lives longer than the quarter
  // turn of a small counter suggests: a store sits in the memory unit until it is *committed*,
  // which is a whole strip later, and the queue may wrap several times meanwhile.
  //
  // A four-bit incarnation counter against a sixteen-slot queue repeats every sixteen pushes,
  // and that aliasing was not hypothetical (report 15, section 15.46): the same store was
  // accepted twice under idx=14, a foreign completion retired it - data never written - and the
  // slot was dispatched again. The tag is therefore the slot index plus twelve bits of
  // reincarnation: 4096 pushes to one slot before its namespace turns over, which is two orders
  // of magnitude more than the longest measured lifetime of an operation (section 15.47).
  //
  // The width is a margin, not the argument. What makes a misattributed completion impossible at
  // *any* width is the wrap guard in sxrv_viq: a push that would hand out the id of an entry
  // still in the queue is refused until that entry leaves. So the sizing decides only when the
  // guard is worth having, and the guard decides whether the sizing is safe.
  parameter int unsigned IDX_W  = $clog2(VIQ_DEPTH);   // VIQ slot index
  parameter int unsigned XID_W  = IDX_W + 12;          // 4096 incarnations per slot

  // ---------------------------------------------------------------------------
  // Rounding and FP macro-cell capability
  // ---------------------------------------------------------------------------
  // RISC-V `frm` encoding, the same three bits as the scalar CSR field.
  localparam logic [2:0] FRM_RNE = 3'b000;   // round to nearest, ties to even
  localparam logic [2:0] FRM_RTZ = 3'b001;   // toward zero
  localparam logic [2:0] FRM_RDN = 3'b010;   // down (toward -inf)
  localparam logic [2:0] FRM_RUP = 3'b011;   // up (toward +inf)
  localparam logic [2:0] FRM_RMM = 3'b100;   // nearest, ties to max magnitude

  // Which macro-cell is compiled in decides whether a rounding mode other than RNE can be
  // honoured. The correctly rounded wrapper passes `frm` to fpnew; the behavioural cell,
  // which computes in host double precision, models RNE and nothing else - and a lane that
  // cannot honour the requested mode must fault rather than round the wrong way in silence.
`ifdef SXRV_USE_CVFPU
  parameter bit FP_MACRO_ROUNDING = 1'b1;
`else
  parameter bit FP_MACRO_ROUNDING = 1'b0;
`endif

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
  parameter int unsigned VRF_MEM_IMPL   = `SXRV_VRF_MEM_IMPL;
  parameter int unsigned VRF_BANKS      = (VRF_MEM_IMPL == 2) ? 4 : 8;
  parameter int unsigned VRF_WORD_BITS  = 128;
  // Granules one write of the memory port carries: a whole bus beat, eight elements at SEW 64, four
  // 128-bit words. This is the number reports/15 section 15.50 measured the port against - the bus
  // delivers a beat per cycle and a lane absorbed it over four - and it is a *width* rather than a
  // burst length on purpose: the four words of a beat land in four consecutive banks under the hash
  // `bank = (reg + word) mod BANKS`, so the array stays one write per bank per cycle and the cost is
  // the input muxing, not a second port on the storage.
  parameter int unsigned VRF_FILL_GRANS = 8;
  parameter int unsigned VRF_REGS       = 64;   // physical vector registers per lane

  // Beats of store buffer per lane. Four is the measured knee of reports/15 section 15.82: on
  // stream / dual / pipe it is cycle-identical to eight (1 216 / 1 816 / 1 046) and 82.5 kGE
  // cheaper, while two costs 3-5% more time because the buffer can no longer be filled ahead of
  // the burst. Override with `-DSXRV_ST_FIFO=n` for the sweep.
`ifndef SXRV_ST_FIFO
`define SXRV_ST_FIFO 4
`endif
  parameter int unsigned ST_FIFO_BEATS = `SXRV_ST_FIFO;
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
  // Five bits, not four: the map this replaces was full (0-15 all assigned) and the
  // standard encoding space needs a scatter and a configuration op as well. Values 0-15
  // keep the numbers they had, so nothing that already quotes an op number (reports,
  // traces, the generator CSVs) shifts by one; the two new operations take the two values
  // the wider field freed.
  typedef enum logic [4:0] {
    OP_NONE       = 5'd0,
    OP_VALU       = 5'd1,  // ordinary RVV arithmetic, .vv forms (FMA/ALU/shift/mask)
    OP_VREC       = 5'd2,  // vrec.vv / vrec.vf            (custom-0, funct3 = 000)
    OP_VSCAN      = 5'd3,  // vscan                        (custom-0, funct3 = 001)
    OP_VEXPAND    = 5'd4,  // vexpand                      (custom-0, funct3 = 010)
    OP_VBREV      = 5'd5,  // vbrev                        (custom-0, funct3 = 011)
    OP_VLD        = 5'd6,  // unit-stride / strided load   (0x07, mop = 00 / 10)
    OP_VST        = 5'd7,  // unit-stride / strided store  (0x27, mop = 00 / 10)
    OP_VLD_ACC    = 5'd8,  // vld.acc                      (custom-0, funct3 = 101)
    OP_VST_ACC    = 5'd9,  // vst.acc                      (custom-0, funct3 = 110)
    OP_VGATHER    = 5'd10, // indexed load                 (0x07, mop = 01) and vrgather.acc
    OP_VMMACC     = 5'd11, // vmmacc.k32                   (custom-1, funct3 = 000)
    OP_VSFU       = 5'd12, // vsfu.*                       (custom-0, funct3 = 100)
    OP_DMA2D      = 5'd13, // dma.2d.*                     (custom-1, funct3 = 001)
    OP_FENCE_V    = 5'd14, // fence.v                      (custom-0, funct3 = 111)
    OP_DMA_WAIT   = 5'd15, // dma.wait(tag)                (custom-1, funct3 = 010)
    OP_VSCATTER   = 5'd16, // indexed store                (0x27, mop = 01)
    OP_VSETVL     = 5'd17, // vsetvli / vsetivli / vsetvl  (0x57, funct3 = 111)
    // Vector-Matrix Register Bridge (VMRB): explicit exchange between the VRF and the
    // accumulator pool without a memory round trip. The layout lives in the custom-1 map below.
    OP_VMREAD     = 5'd18, // vmread.v   committed accumulator half-tile -> VRF
    OP_VMWRITE    = 5'd19, // vmwrite.v  VRF half-tile -> COW accumulator working version
    OP_VMZERO     = 5'd20, // vmzero.m   allocate a zeroed accumulator working version
    OP_VMFLUSH    = 5'd21, // vmflush.m  materialize the committed accumulator to SRAM
    OP_VCSR       = 5'd22, // vector CSR access (vstart/vxsat/vxrm/vcsr/vl/vtype/vlenb)
    OP_VMPANEL    = 5'd23  // vmpanel.v  VRF image -> matrix operand panel (custom-2)
  } op_e;

  // Operand-panel lifecycle states, as the feed reports them on panel_state_o. The feed is
  // the single owner of the four buffers; naming the encoding here lets the MXU decide
  // whether the panel a VRF->panel transfer names is FREE without a second copy of the map.
  localparam logic [2:0] MX_PANEL_FREE    = 3'd0;
  localparam logic [2:0] MX_PANEL_FILL    = 3'd1;
  localparam logic [2:0] MX_PANEL_READY   = 3'd2;
  localparam logic [2:0] MX_PANEL_ACTIVE  = 3'd3;
  localparam logic [2:0] MX_PANEL_RELEASE = 3'd4;

  // ---------------------------------------------------------------------------
  // Instruction encoding map
  // ---------------------------------------------------------------------------
  // Major opcodes. 0x07/0x27/0x57 are the standard vector ones; 0x0B and 0x2B are
  // custom-0 and custom-1, the two major opcodes the ISA reserves for exactly this.
  localparam logic [6:0] OPC_LOAD_FP  = 7'b0000111;   // 0x07
  localparam logic [6:0] OPC_STORE_FP = 7'b0100111;   // 0x27
  localparam logic [6:0] OPC_OP_V     = 7'b1010111;   // 0x57
  localparam logic [6:0] OPC_CUSTOM0  = 7'b0001011;   // 0x0B: SX vector operations
  localparam logic [6:0] OPC_CUSTOM1  = 7'b0101011;   // 0x2B: matrix and DMA
  localparam logic [6:0] OPC_CUSTOM2  = 7'b1011011;   // 0x5B: vmpanel and the FP8 conversion group
  localparam logic [6:0] OPC_SYSTEM   = 7'b1110011;   // 0x73: CSR instructions (vector CSRs)

  // Vector CSR addresses (RVV 1.0).  The unprivileged group 0x008..0x00F and the
  // read-only configuration CSRs 0xC20..0xC22 are the complete vector CSR set.
  localparam logic [11:0] CSR_VSTART = 12'h008;
  localparam logic [11:0] CSR_VXSAT  = 12'h009;
  localparam logic [11:0] CSR_VXRM   = 12'h00A;
  localparam logic [11:0] CSR_VCSR   = 12'h00F;
  localparam logic [11:0] CSR_VL     = 12'hC20;
  localparam logic [11:0] CSR_VTYPE  = 12'hC21;
  localparam logic [11:0] CSR_VLENB  = 12'hC22;

  function automatic logic sxrv_is_vcsr_addr(input logic [11:0] addr);
    case (addr)
      CSR_VSTART, CSR_VXSAT, CSR_VXRM, CSR_VCSR,
      CSR_VL, CSR_VTYPE, CSR_VLENB: return 1'b1;
      default: return 1'b0;
    endcase
  endfunction

  // A SYSTEM CSR instruction targeting one of the vector CSRs.  funct3 = 000 is
  // ECALL/EBREAK and the remaining funct3 values are the six CSR read/modify/write forms.
  function automatic logic sxrv_is_vcsr_instr(input logic [31:0] instr);
    case (instr[14:12])
      3'b001, 3'b010, 3'b011, 3'b101, 3'b110, 3'b111:
        return (instr[6:0] == OPC_SYSTEM) && sxrv_is_vcsr_addr(instr[31:20]);
      default: return 1'b0;
    endcase
  endfunction

  // Operations whose successful retirement clears vstart architecturally.  A vector
  // instruction is allowed to be restarted at vstart and the architecture requires a
  // normally completing vector instruction to leave vstart at zero; scalar and CSR
  // instructions do not touch it.
  function automatic logic sxrv_resets_vstart(input op_e op);
    case (op)
      OP_VALU, OP_VREC, OP_VSCAN, OP_VEXPAND, OP_VBREV,
      OP_VLD, OP_VST, OP_VLD_ACC, OP_VST_ACC, OP_VGATHER, OP_VSCATTER,
      OP_VMMACC, OP_VSFU, OP_VSETVL, OP_VMREAD, OP_VMWRITE,
      OP_VMZERO, OP_VMFLUSH, OP_VMPANEL: return 1'b1;
      default: return 1'b0;
    endcase
  endfunction

  // OP-V funct3 is the *format*, not an operator: it says where the second source comes
  // from (vector, scalar, immediate) and whether the datapath is integer or floating.
  // funct3 = 111 is the vector-configuration encoding.
  localparam logic [2:0] F3_OPIVV     = 3'b000;       // vd, vs2, vs1
  localparam logic [2:0] F3_OPFVV     = 3'b001;       // vd, vs2, vs1 (FP)
  localparam logic [2:0] F3_OPMVV     = 3'b010;       // multiply group, vd, vs2, vs1
  localparam logic [2:0] F3_OPIVI     = 3'b011;       // vd, vs2, 5-bit immediate
  localparam logic [2:0] F3_OPIVX     = 3'b100;       // vd, vs2, scalar x-register
  localparam logic [2:0] F3_OPFVF     = 3'b101;       // vd, vs2, scalar f-register
  localparam logic [2:0] F3_OPMVX     = 3'b110;       // multiply group, vd, vs2, x-reg
  localparam logic [2:0] F3_CFG       = 3'b111;       // vsetvli / vsetivli / vsetvl

  // Load/store width field (bits [14:12] of a vector load/store, *not* funct3).
  localparam logic [2:0] WIDTH_8      = 3'b000;
  localparam logic [2:0] WIDTH_16     = 3'b101;
  localparam logic [2:0] WIDTH_32     = 3'b110;
  localparam logic [2:0] WIDTH_64     = 3'b111;

  // Load/store mop field, bits [27:26].
  localparam logic [1:0] MOP_UNIT     = 2'b00;        // unit-stride
  localparam logic [1:0] MOP_INDEXED  = 2'b01;        // indexed-unordered
  localparam logic [1:0] MOP_STRIDED  = 2'b10;        // strided
  localparam logic [1:0] MOP_ORDERED  = 2'b11;        // indexed-ordered (not decoded)
  localparam logic [4:0] LUMOP_NORMAL = 5'b00000;     // plain element access

  // Legacy spelling, kept because sxrv_holsu.sv (in flight, not modified here) compares
  // bits [14:12] against this name for the 64-bit width field. Same three bits as the
  // funct3 of the configuration encoding, different meaning.
  localparam logic [2:0] F3_VECTOR    = WIDTH_64;

  // funct6 of the standard subset. Note that these are *not* globally unique: vadd and
  // vfadd are both 000000, vsub and vfsub are both 000010, and only (funct3, funct6)
  // identifies an operation. That is the whole reason funct3 exists in OP-V.
  localparam logic [5:0] F6_VADD      = 6'h00;        // OPIVV: vd = vs2 + vs1
  localparam logic [5:0] F6_VSUB      = 6'h02;        // OPIVV: vd = vs2 - vs1
  localparam logic [5:0] F6_VRSUB     = 6'h03;        // OPIVX/OPIVI: vd = vs1 - vs2
  localparam logic [5:0] F6_VMINU     = 6'h04;        // OPIVV: vd = min(vs2, vs1), unsigned
  localparam logic [5:0] F6_VMIN      = 6'h05;        // OPIVV: vd = min(vs2, vs1), signed
  localparam logic [5:0] F6_VMAXU     = 6'h06;        // OPIVV: vd = max(vs2, vs1), unsigned
  localparam logic [5:0] F6_VMAX      = 6'h07;        // OPIVV: vd = max(vs2, vs1), signed
  localparam logic [5:0] F6_VAND      = 6'h09;        // OPIVV
  localparam logic [5:0] F6_VOR       = 6'h0A;        // OPIVV
  localparam logic [5:0] F6_VXOR      = 6'h0B;        // OPIVV
  localparam logic [5:0] F6_VMV       = 6'h17;        // OPIVV/OPIVX/OPIVI with vm = 1: vmv.v.*
  localparam logic [5:0] F6_VSLL      = 6'h25;        // OPIVV: vd = vs2 << (vs1 & (SEW-1))
  localparam logic [5:0] F6_VMUL      = 6'h25;        // OPMVV: vd = vs2 * vs1 (low)
  localparam logic [5:0] F6_VSRL      = 6'h28;        // OPIVV
  localparam logic [5:0] F6_VSRA      = 6'h29;        // OPIVV
  // Fixed-point group and integer multiply/multiply-add. The same funct6 numbers appear
  // in different formats: vssra and vnmsub are both 0x2B, vsmul and vmulh are both 0x27,
  // vsra/vssra and vmadd/vnmsub are told apart by the format (funct3) alone.
  localparam logic [5:0] F6_VSADDU    = 6'h20;        // OPIVV/OPIVX/OPIVI: saturating unsigned add
  localparam logic [5:0] F6_VSADD     = 6'h21;        // OPIVV/OPIVX/OPIVI: saturating signed add
  localparam logic [5:0] F6_VSSUBU    = 6'h22;        // OPIVV/OPIVX: saturating unsigned sub
  localparam logic [5:0] F6_VSSUB     = 6'h23;        // OPIVV/OPIVX: saturating signed sub
  localparam logic [5:0] F6_VSMUL     = 6'h27;        // OPIVV/OPIVX: fractional signed multiply
  localparam logic [5:0] F6_VSSRL     = 6'h2A;        // OPIVV/OPIVX/OPIVI: scaling rounding shift right logical
  localparam logic [5:0] F6_VSSRA     = 6'h2B;        // OPIVV/OPIVX/OPIVI: scaling rounding shift right arithmetic
  localparam logic [5:0] F6_VNSRL     = 6'h2C;        // narrowing right shift logical
  localparam logic [5:0] F6_VNSRA     = 6'h2D;        // narrowing right shift arithmetic
  localparam logic [5:0] F6_VNCLIPU   = 6'h2E;        // narrowing unsigned fixed-point clip
  localparam logic [5:0] F6_VNCLIP    = 6'h2F;        // narrowing signed fixed-point clip
  // Widening integer group (2*SEW destination, EMUL=2 destination register group).
  localparam logic [5:0] F6_VWADDU    = 6'h30;        // vwaddu.vv/vx
  localparam logic [5:0] F6_VWADD     = 6'h31;        // vwadd.vv/vx
  localparam logic [5:0] F6_VWSUBU    = 6'h32;        // vwsubu.vv/vx
  localparam logic [5:0] F6_VWSUB     = 6'h33;        // vwsub.vv/vx
  localparam logic [5:0] F6_VWADDU_W  = 6'h34;        // vwaddu.wv/wx
  localparam logic [5:0] F6_VWADD_W   = 6'h35;        // vwadd.wv/wx
  localparam logic [5:0] F6_VWSUBU_W  = 6'h36;        // vwsubu.wv/wx
  localparam logic [5:0] F6_VWSUB_W   = 6'h37;        // vwsub.wv/wx
  localparam logic [5:0] F6_VWMULU    = 6'h38;        // vwmulu.vv/vx
  localparam logic [5:0] F6_VWMULSU   = 6'h3A;        // vwmulsu.vv/vx (signed vs2)
  localparam logic [5:0] F6_VWMUL     = 6'h3B;        // vwmul.vv/vx
  localparam logic [5:0] F6_VWMACCU   = 6'h3C;        // vwmaccu.vv/vx
  localparam logic [5:0] F6_VWMACC    = 6'h3D;        // vwmacc.vv/vx
  localparam logic [5:0] F6_VWMACCUS  = 6'h3E;        // vwmaccus.vx
  localparam logic [5:0] F6_VWMACCSU  = 6'h3F;        // vwmaccsu.vv/vx
  localparam logic [5:0] F6_VAADDU    = 6'h08;        // OPMVV/OPMVX: unsigned averaging add
  localparam logic [5:0] F6_VAADD     = 6'h09;        // OPMVV/OPMVX: signed averaging add
  localparam logic [5:0] F6_VASUBU    = 6'h0A;        // OPMVV/OPMVX: unsigned averaging sub
  localparam logic [5:0] F6_VASUB     = 6'h0B;        // OPMVV/OPMVX: signed averaging sub
  localparam logic [5:0] F6_VDIVU     = 6'h20;        // OPMVV/OPMVX: unsigned divide
  localparam logic [5:0] F6_VDIV      = 6'h21;        // OPMVV/OPMVX: signed divide
  localparam logic [5:0] F6_VREMU     = 6'h22;        // OPMVV/OPMVX: unsigned remainder
  localparam logic [5:0] F6_VREM      = 6'h23;        // OPMVV/OPMVX: signed remainder
  localparam logic [5:0] F6_VMULHU    = 6'h24;        // OPMVV/OPMVX: unsigned multiply high
  localparam logic [5:0] F6_VMULHSU   = 6'h26;        // OPMVV/OPMVX: signed vs2 * unsigned vs1 high
  localparam logic [5:0] F6_VMULH     = 6'h27;        // OPMVV/OPMVX: signed multiply high
  localparam logic [5:0] F6_VMADD     = 6'h29;        // OPMVV/OPMVX: +vs1*vd + vs2
  localparam logic [5:0] F6_VNMSUB    = 6'h2B;        // OPMVV/OPMVX: -vs1*vd + vs2
  localparam logic [5:0] F6_VMACC     = 6'h2D;        // OPMVV/OPMVX: +vs1*vs2 + vd
  localparam logic [5:0] F6_VNMSAC    = 6'h2F;        // OPMVV/OPMVX: -vs1*vs2 + vd
  // The compare group. These six produce a *mask* - one bit per element - rather than a
  // vector of elements, so their destination's layout is the packed mask layout and not the
  // element layout: the predicate of element i is bit i of the destination, whatever the
  // element width is.
  //
  // The group has three forms, and the second operand of two of them is not a vector: every
  // member has a .vx form (against the low SEW bits of x[rs1]) and four of them have a .vi
  // form (vmseq, vmsne, vmsleu, vmsle). The immediate forms of vmslt and vmsltu are not
  // encodings - the assembler builds them out of vmsle and vmsleu with the immediate reduced
  // by one - so the two OPIVI codes that would carry them are left undecoded, which makes
  // them an illegal instruction rather than a wrong answer.
  //
  // The four order comparisons are not in the order their names suggest: the specification
  // numbers the group 011000 vmseq, 011001 vmsne, 011010 vmsltu, 011011 vmslt, 011100
  // vmsleu, 011101 vmsle - the unsigned form of each pair comes first. The group is still a
  // contiguous range of codes, but "from F6_VMSEQ to F6_VMSLEU" is not the whole of it, so
  // sxrv_is_mask_dest names the six members rather than testing a range.
  localparam logic [5:0] F6_VMSEQ     = 6'h18;        // OPIVV/OPIVX/OPIVI: vd[i] = (vs2[i] == vs1[i])
  localparam logic [5:0] F6_VMSNE     = 6'h19;        // OPIVV/OPIVX/OPIVI: vd[i] = (vs2[i] != vs1[i])
  localparam logic [5:0] F6_VMSLTU    = 6'h1A;        // OPIVV/OPIVX: vd[i] = (vs2[i] <  vs1[i]), unsigned
  localparam logic [5:0] F6_VMSLT     = 6'h1B;        // OPIVV/OPIVX: vd[i] = (vs2[i] <  vs1[i]), signed
  localparam logic [5:0] F6_VMSLEU    = 6'h1C;        // OPIVV/OPIVX/OPIVI: vd[i] = (vs2[i] <= vs1[i]), unsigned
  localparam logic [5:0] F6_VMSLE     = 6'h1D;        // OPIVV/OPIVX/OPIVI: vd[i] = (vs2[i] <= vs1[i]), signed
  localparam logic [5:0] F6_VFADD     = 6'h00;        // OPFVV: vd = vs2 + vs1, binary64
  localparam logic [5:0] F6_VFSUB     = 6'h02;        // OPFVV
  localparam logic [5:0] F6_VFMACC    = 6'h2C;        // OPFVV: vd = vs2 * vs1 + vd, fused
  localparam logic [5:0] F6_VFMUL     = 6'h24;        // OPFVV: vd = vs2 * vs1
  localparam logic [5:0] F6_VFDIV     = 6'h20;        // OPFVV: no datapath, faults
  // FP8 conversion group (SX-RV extension in custom-2 0x5B, funct3 = C2_FP8CVT).
  // The element width in vtype is the *wide* side: vf8cvtw widens FP8 bytes (SEW 8
  // container) into vtype's width, vf8cvtn narrows vtype's width into FP8 bytes.
  // vtype[8] (altfmt) selects the FP8 variant for both directions: 0 = E4M3,
  // 1 = E5M2; the instruction encoding selects the target 16-bit format (FP16 vs
  // BF16) where both exist. Positions are lane-wise flat-index: output element i
  // occupies the same flat position as input element i (measured in each width's
  // own granule layout), which the lane-blocked VRF represents exactly.
  //
  // Encoding space.  The whole group is a custom opcode, not an OP-V encoding:
  // opcode = custom-2 (0x5B), funct3 = 001, sub-op in bits [31:26], vm in bit 25,
  // source vs2 in [24:20], reserved-zero vs1 in [19:15], destination vd in [11:7].
  // No bit position of OP-V, load-FP or store-FP is used, so every standard RVV
  // encoding keeps its standard meaning.  The earlier placements broke that rule:
  // 0x33/0x34/0x36/0x3E are vfwredosum.vs/vfwadd.wv/vfwsub.wv/vfwmsac.vv in the
  // standard OPFVV map, and 0x32 is vfwsub.vv, not vfwredosum.vs.
  localparam logic [5:0] F6_VF8CVTW_F16  = 6'h00;     // FP8 -> FP16 (custom-2 sub-opcode)
  localparam logic [5:0] F6_VF8CVTW_BF16 = 6'h01;     // FP8 -> BF16
  localparam logic [5:0] F6_VF8CVTW_F32  = 6'h02;     // FP8 -> FP32
  localparam logic [5:0] F6_VF8CVTN_F32  = 6'h03;     // FP32 -> FP8, x*inv_scale rs1 + RNE + satfinite
  localparam logic [5:0] F6_VF8CVTN_F16  = 6'h04;     // FP16 -> FP8, same scaling contract
  localparam logic [5:0] F6_VF8CVTN_BF16 = 6'h05;     // BF16 -> FP8, same scaling contract
  // Standard widening floating-point sum reductions, in their standard places.
  localparam logic [5:0] F6_VFWREDUSUM   = 6'h31;     // OPFVV: vfwredusum.vs (unordered)
  localparam logic [5:0] F6_VFWREDOSUM   = 6'h33;     // OPFVV: vfwredosum.vs (ordered)

  // Segmented reduction group (SX-RV extension in custom-2 0x5B, funct3 = C2_SEGRED).
  // A segment is eight contiguous SEW-32 elements; the reduction result is written back
  // into every element of its own eight-element segment (broadcast within the segment).
  // Sub-opcode in bits [31:26], vm = 1 fixed, source vs2, reserved-zero vs1, destination vd.
  localparam logic [5:0] F6_SEGMAXU  = 6'h00;        // unsigned 32-bit max per segment
  localparam logic [5:0] F6_SEGSUMF  = 6'h01;        // ordered binary32 sum per segment

  // Sub-opcodes inside the custom spaces. funct6 is only a sub-opcode where the map
  // needs one; elsewhere the custom forms use 000000.
  localparam logic [5:0] F6_CUSTOM    = 6'h00;        // the base form in 0x0B / 0x2B
  localparam logic [5:0] F6_VREC_VV   = 6'h00;        // vrec.vv
  localparam logic [5:0] F6_VREC_VF   = 6'h01;        // vrec.vf

  localparam logic [2:0] C0_VREC      = 3'd0;         // custom-0 funct3
  localparam logic [2:0] C0_VSCAN     = 3'd1;
  localparam logic [2:0] C0_VEXPAND   = 3'd2;
  localparam logic [2:0] C0_VBREV     = 3'd3;
  localparam logic [2:0] C0_VSFU      = 3'd4;
  localparam logic [2:0] C0_VLD_ACC   = 3'd5;
  localparam logic [2:0] C0_VST_ACC   = 3'd6;
  localparam logic [2:0] C0_FENCE_V   = 3'd7;

  localparam logic [2:0] C1_VMMACC    = 3'd0;         // custom-1 funct3
  localparam logic [2:0] C1_DMA2D     = 3'd1;
  localparam logic [2:0] C1_DMA_WAIT  = 3'd2;
  localparam logic [2:0] C1_VRGACC    = 3'd3;
  // VMRB fields: [11:7] is the VRF register (vd), [17:15] the accumulator id, and bit 20
  // the half-tile selector (0 = rows 0..15, 1 = rows 16..31 for the 32-row tile). Bits [19:18],
  // [24:21] and [25] are reserved; bit 12 belongs to funct3 and is not a field.
  localparam logic [2:0] C1_VMREAD    = 3'd4;         // VMRB: committed accumulator slice -> VRF
  localparam logic [2:0] C1_VMWRITE   = 3'd5;         // VMRB: VRF slice -> COW accumulator
  localparam logic [2:0] C1_VMZERO    = 3'd6;         // VMRB: allocate a zeroed accumulator version
  localparam logic [2:0] C1_VMFLUSH   = 3'd7;         // VMRB: materialize the committed accumulator

  // custom-2 (0x5B) funct3. 000 is the VRF -> operand-panel transfer, 001 is the
  // SX FP8 conversion group. Other funct3 values stay undecoded so the core reports
  // them as illegal instead of routing them to a unit that would guess.
  localparam logic [2:0] C2_VMPANEL   = 3'd0;         // VRF image -> operand panel
  localparam logic [2:0] C2_FP8CVT    = 3'd1;         // FP8 conversion group
  localparam logic [2:0] C2_SEGRED    = 3'd2;         // segmented reduce + broadcast

  // ---------------------------------------------------------------------------
  // Names kept only for consumers that are in flight elsewhere
  // ---------------------------------------------------------------------------
  // These are *not* funct6 values and must not be used to encode anything new. They
  // exist because two files that are not part of this change reference them and would
  // otherwise stop compiling:
  //   sxrv_holsu.sv        compares bits [31:26] against F6_VGATHER to recognise an
  //                        indexed access. That comparison is right for the standard
  //                        encodings with this value: bits [31:26] are {nf, mew, mop},
  //                        so 000001 is exactly an indexed, single-field, mew = 0
  //                        access (vm is bit 25 and is not part of the compare). It is
  //                        replaced by a mop test when the HOLSU is reworked; then this
  //                        constant goes.
  //   tb_sxrv_holsu.sv     uses F6_VST for a unit-stride store word;
  //   tb_sxrv_core.sv      uses F6_VMMACC and F6_FENCE_V as the funct6 of a custom-1 /
  //                        custom-0 word, where the base form is 000000.
  localparam logic [5:0] F6_VGATHER   = {3'b000, 1'b0, MOP_INDEXED};  // 6'b000001
  localparam logic [5:0] F6_VST       = {3'b000, 1'b0, MOP_UNIT};     // 6'b000000
  localparam logic [5:0] F6_VMMACC    = F6_CUSTOM;
  localparam logic [5:0] F6_FENCE_V   = F6_CUSTOM;
  localparam logic [5:0] F6_VFMA      = F6_VFMACC;    // legacy spelling, tb_sxrv_core

  // ---------------------------------------------------------------------------
  // Physical-register group descriptor
  // ---------------------------------------------------------------------------
  // A vector register group up to LMUL=8 is described by its physical register list and
  // the number of valid entries (0 for an unused source, 1..8 for a real group).  Member
  // i is the mapping of architectural register base+i; a fractional LMUL group is one
  // architectural register (n=1), while LMUL 2/4/8 give n=2/4/8.  Keeping the whole list
  // in the entry lets rename, dependency, dispatch and free/rollback handle every group
  // size through one descriptor instead of a widening-only pair.
  typedef struct packed {
    logic [7:0][PR_BITS-1:0] r;
    logic [3:0]              n;
  } pr_group_t;

  // Architectural register counts for one instruction's renamed groups (dst/old share n).
  typedef struct packed {
    logic [3:0] dst_n;
    logic [3:0] src1_n;
    logic [3:0] src2_n;
  } instr_groups_t;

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
    logic        is_vsetvl;    // a configuration instruction: updates vtype/vl, writes rd
    logic [2:0]  dma_tag;      // dma.wait(tag)
    // vm = 0: the operation is masked by v0. The mask is always architectural register 0, so
    // the field says only *that* there is a mask; which physical register it lives in is the
    // renamer's answer, carried on pr_mask.
    logic        uses_mask;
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
    pr_group_t   pr_dst_g;    // physical registers of the renamed destination group
    pr_group_t   pr_old_g;    // old mappings displaced by this operation
    pr_group_t   pr_src2_g;   // vs2 source group (EMUL-dependent)
    pr_group_t   pr_src1_g;   // vs1 vector source group
    logic [PR_BITS-1:0] pr_src1; // low member of pr_src1_g, kept for existing probes
    logic        dst_pair;    // destination is an EMUL=2 group (widening)
    logic        src2_pair;   // vs2 is an EMUL=2 group (narrowing or widening .wv/.wx)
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
    // The operation reads v0 as a source (vm = 0). v0 is a vector register like any other, so
    // the queue has to order it against whoever writes v0 - which is why this is a dependency
    // and not a datapath detail.
    logic        uses_mask;
    logic [PR_BITS-1:0] pr_mask;
    logic        is_fence;
    // A configuration instruction, which is a fence-class entry (no unit) that additionally
    // writes the scalar rd with its own vl, and whose vtype/vl fields are the values it
    // commits rather than the ones it read.
    logic        is_vsetvl;
    logic        is_dmawait;
    logic        is_mxwait;     // mxstream.wait: handled at the head like dma.wait, but the
                                // completion comes from the stream group manager
    logic [2:0]  dma_tag;
    // The instruction is illegal in the configuration it was issued under - today that means a vector
    // operation under vill. It needs no unit: it completes at the head like a fence and retires with a
    // fault, which is the same shape a unit fault takes and the reason the retire path does not need a
    // second kind of exception.
    logic        fault_imm;
    logic [63:0] rs1;
    logic [63:0] rs2;
    logic [63:0] vl;
    // The same vl, narrowed to what a comparison needs. Derived at push from vl, never written or
    // read anywhere else: the units still get the full 64-bit field on the dispatch request.
    logic [11:0] vl_key;
    logic [63:0] vtype;
    logic [15:0] vstart;       // architectural vstart captured with the instruction
    logic [5:0]  seq;          // allocation order, monotonic, wraps at 64
    logic [XID_W-1:0] xid;     // transaction id, echoed by the unit and matched on completion
  } viq_entry_t;

  // ---------------------------------------------------------------------------
  // Dispatch request handed to a function unit
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic [IDX_W-1:0] idx;     // VIQ slot, returned on completion
    logic [31:0] instr;
    fu_e         fu;
    op_e         op;
    logic [ID_W-1:0] id;
    logic [AR_BITS-1:0] vd_arch;
    logic [AR_BITS-1:0] vs1_arch;
    logic [AR_BITS-1:0] vs2_arch;
    pr_group_t   pr_dst_g;    // destination group (r[0..n-1])
    pr_group_t   pr_src2_g;   // vs2 group
    pr_group_t   pr_old_g;    // old mapping of vd group
    pr_group_t   pr_src1_g;   // vs1 vector source group
    logic [PR_BITS-1:0] pr_src1; // low member of pr_src1_g
    logic        dst_pair;
    logic        src2_pair;
    logic [63:0] rs1;
    logic [63:0] rs2;
    logic [63:0] vl;
    logic [63:0] vtype;
    logic [15:0] vstart;
    logic        wb;
    logic [4:0]  rd;
    logic [XID_W-1:0] xid;
    // The mask operand of a masked operation (vm = 0): the physical register v0 currently maps
    // to. Meaningful only when uses_mask is set.
    logic [PR_BITS-1:0] pr_mask;
    logic        uses_mask;
    // The operation produces a register. A unit needs this for one thing: a store's pr_dst is not a
    // destination, and a start that treated it as one would restart the readiness frontier of an
    // unrelated register.
    logic        writes_vreg;
  } disp_req_t;

  // ---------------------------------------------------------------------------
  // Matrix-stream status and metadata (reports/16 section 16.21.4)
  // ---------------------------------------------------------------------------
  // The stream group manager owns the software-visible group slot. This packed status is the
  // small query surface the VIQ uses to gate `vmmacc.s` and `mxstream.wait` candidates without
  // occupying the MXU, and the feed uses the panel metadata to identify the logical block in a
  // physical panel (tag + generation + block_seq).
  typedef struct packed {
    logic        valid;          // group slot allocated
    logic        desc_valid;     // stream descriptor parsed and structurally valid
    logic        failed;         // sticky producer error
    logic        exhausted;      // consume_seq reached total_blocks
    logic        producer_done;  // every block has been published by the producer
    logic        pair_ready;     // expected A/B pair for consume_seq is READY in the feed
    logic        consumer_fault; // a vmmacc.s for this tag/seq must fault precisely
    logic        wait_complete;  // mxstream.wait may complete successfully
    logic        wait_incomplete;// mxstream.wait reached the head before all blocks were consumed
    logic [3:0]  fault_cause;
    logic [15:0] fault_seq;
    logic        fault_operand;
    logic [3:0]  k_len;          // expected K words for consume_seq
    logic [2:0]  format;
    logic        panel_id;
    logic [15:0] consume_seq;
    logic [15:0] produced_blocks;
    logic [15:0] total_blocks;
  } mxstream_status_t;

  // Per-buffer metadata carried from the stream producer through the panel feed. `seq` is the
  // logical block sequence, `gen` distinguishes a recycled 3-bit tag, and `k` is the K length
  // the producer wrote. The feed returns one of these for each of the four A/B panel buffers.
  typedef struct packed {
    logic        valid;
    logic [2:0]  tag;
    logic [7:0]  gen;
    logic [15:0] seq;
    logic [3:0]  k;
  } mxstream_panel_meta_t;

  // Parsed bytes of the 32-byte matrix-stream descriptor (same 32-byte memory layout as
  // mx_dma_desc, reinterpreted when launched by mxstream.start).
  typedef struct packed {
    logic [15:0] blocks;
    logic [3:0]  k_steps;
    logic [3:0]  k_last;
    logic [2:0]  format;
    logic        first_panel;
  } mxstream_desc_t;

  // Completion response from a function unit
  typedef struct packed {
    logic [IDX_W-1:0] idx;
    logic [63:0] data;         // scalar writeback value when wb is set
    logic        fault;        // precise fault detected before commit
    // What kind of fault, as an `mcause` value (0 none, 5/7 access, 13/15 page, 2 illegal,
    // 4/6 misaligned). A unit
    // that detects a fault is the only one that knows which, and the sequencer is the only one that
    // knows whether the instruction writes an x-register, so the two facts are carried separately
    // and combined at retirement rather than guessed at either end. Reports/15 section 15.116.
    logic [3:0]  cause;
    // {NV, DZ, OF, UF, NX} raised by the elements of this instruction. Sticky in the core's
    // accumulator until software clears it; a unit that raises none drives zeros.
    logic [4:0]  flags;
    // Fixed-point saturate flag (vxsat) raised by any active computed element.
    logic        vxsat;
    logic [63:0] tval;
    // The element a restart must resume at, which is what `vstart` will be set to when this fault
    // becomes a trap. A unit that faults before it has moved anything reports zero, and one that
    // faults mid-operation reports the first element it did *not* complete - reporting zero there
    // would re-execute every element the operation had already moved, and for a store that is a
    // second write to memory. Reports/15 section 15.117.
    logic [15:0] vstart;
    logic [XID_W-1:0] xid;     // must match the live entry's transaction id
  } done_t;


  // ---------------------------------------------------------------------------
  // Cross-lane operations: vector reductions and permutations
  // ---------------------------------------------------------------------------
  // These instructions live in the standard OP-V space but do not execute as a per-element
  // lane operation: a reduction folds an LMUL-group of elements into element 0 of a single
  // register, and a permutation reads indices/masks across the register group.  The engine
  // in sxrv_perm executes them over the lane VRF ports.  The classifier is kept in the
  // package so the sequencer (group legality), the backend (serialisation with the SFU) and
  // the VFU all agree on which encodings belong to this group.
  typedef enum logic [3:0] {
    XOP_NONE          = 4'd0,
    XOP_RED_INT       = 4'd1,
    XOP_RED_FP        = 4'd2,
    XOP_VRGATHER_VV   = 4'd3,
    XOP_VRGATHER_SCAL = 4'd4,
    XOP_VRGATHEREI16  = 4'd5,
    XOP_VSLIDEUP      = 4'd6,
    XOP_VSLIDEDOWN    = 4'd7,
    XOP_VSLIDE1UP     = 4'd8,
    XOP_VSLIDE1DOWN   = 4'd9,
    XOP_VCOMPRESS     = 4'd10,
    XOP_VIOTA         = 4'd11,
    XOP_VID           = 4'd12,
    XOP_SEGRED        = 4'd13
  } cross_op_e;

  // Widening integer reductions: OPIVV funct6 0x30 (unsigned) / 0x31 (signed).
  // Widening floating-point sum reductions: OPFVV 0x31 (unordered) / 0x33 (ordered),
  // which are the standard places for vfwredusum.vs and vfwredosum.vs.  The FP8
  // conversion group is in custom-2 (0x5B), not OP-V, so no standard encoding has
  // to be carved out for it.
  function automatic logic sxrv_is_widening_red(input logic [31:0] instr);
    logic [2:0] f3;
    logic [5:0] f6;
    begin
      if (instr[6:0] != OPC_OP_V) return 1'b0;
      f3 = instr[14:12];
      f6 = instr[31:26];
      if ((f3 == F3_OPIVV) && ((f6 == 6'h30) || (f6 == 6'h31))) return 1'b1;
      if (f3 == F3_OPFVV) begin
        if (f6 == F6_VFWREDOSUM) return 1'b1;
        if (f6 == F6_VFWREDUSUM) return 1'b1;
      end
      return 1'b0;
    end
  endfunction

  function automatic cross_op_e sxrv_cross_op(input logic [31:0] instr);
    logic [2:0] f3;
    logic [5:0] f6;
    logic [4:0] sub;
    begin
      sxrv_cross_op = XOP_NONE;
      // Segmented reduce + broadcast lives in custom-2, not OP-V.
      if (instr[6:0] == OPC_CUSTOM2) begin
        if ((instr[14:12] == C2_SEGRED) &&
            ((instr[31:26] == F6_SEGMAXU) || (instr[31:26] == F6_SEGSUMF)))
          return XOP_SEGRED;
        return XOP_NONE;
      end
      if (instr[6:0] != OPC_OP_V) return XOP_NONE;
      f3  = instr[14:12];
      f6  = instr[31:26];
      sub = instr[19:15];
      // Single-width integer reductions: OPMVV, funct6 0..7.
      if ((f3 == F3_OPMVV) && (f6 <= 6'h07)) return XOP_RED_INT;
      // Widening integer reductions live in OPIVV (funct6 0x30/0x31).
      if ((f3 == F3_OPIVV) && ((f6 == 6'h30) || (f6 == 6'h31))) return XOP_RED_INT;
      // Single-width floating-point reductions: OPFVV with ordered/unordered/max/min.
      if ((f3 == F3_OPFVV) && ((f6 == 6'h01) || (f6 == 6'h03) ||
                               (f6 == 6'h05) || (f6 == 6'h07)))
        return XOP_RED_FP;
      // Widening floating-point sum reductions, in their standard funct6 places.
      if ((f3 == F3_OPFVV) &&
          ((f6 == F6_VFWREDUSUM) || (f6 == F6_VFWREDOSUM)))
        return XOP_RED_FP;
      if ((f3 == F3_OPIVV) && (f6 == 6'h0c)) return XOP_VRGATHER_VV;
      if (((f3 == F3_OPIVX) || (f3 == F3_OPIVI)) && (f6 == 6'h0c))
        return XOP_VRGATHER_SCAL;
      if ((f3 == F3_OPIVV) && (f6 == 6'h0e)) return XOP_VRGATHEREI16;
      if (((f3 == F3_OPIVX) || (f3 == F3_OPIVI)) && (f6 == 6'h0e))
        return XOP_VSLIDEUP;
      if ((f3 == F3_OPMVX) && (f6 == 6'h0e)) return XOP_VSLIDE1UP;
      if (((f3 == F3_OPIVX) || (f3 == F3_OPIVI)) && (f6 == 6'h0f))
        return XOP_VSLIDEDOWN;
      if ((f3 == F3_OPMVX) && (f6 == 6'h0f)) return XOP_VSLIDE1DOWN;
      if ((f3 == F3_OPMVV) && (f6 == 6'h17)) return XOP_VCOMPRESS;
      if ((f3 == F3_OPMVV) && (f6 == 6'h14)) begin
        if (sub == 5'd16) return XOP_VIOTA;
        if (sub == 5'd17) return XOP_VID;
      end
      return XOP_NONE;
    end
  endfunction

  function automatic logic sxrv_is_reduction(input logic [31:0] instr);
    cross_op_e c;
    begin
      c = sxrv_cross_op(instr);
      return (c == XOP_RED_INT) || (c == XOP_RED_FP);
    end
  endfunction

  function automatic logic sxrv_is_permute(input logic [31:0] instr);
    cross_op_e c;
    begin
      c = sxrv_cross_op(instr);
      return (c != XOP_NONE) && (c != XOP_RED_INT) && (c != XOP_RED_FP);
    end
  endfunction

  function automatic logic sxrv_is_slideup(input logic [31:0] instr);
    cross_op_e c;
    begin
      c = sxrv_cross_op(instr);
      return (c == XOP_VSLIDEUP) || (c == XOP_VSLIDE1UP);
    end
  endfunction

  // ---------------------------------------------------------------------------
  // Decode
  // ---------------------------------------------------------------------------
  // Classifies an instruction into (op, unit, side effects). Whether the *datapath*
  // implements the operation is not decided here: see sxrv_int_pkg::sxrv_lane_ctrl and the
  // "legal-with-fault" rule in the header.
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
        // ---------------------------------------------------------------- vector load
        OPC_LOAD_FP: begin
          // width = 111 (64-bit) or 110 (32-bit), nf = 000 (one field), mew = 0. Anything else
          // in this major opcode is a different element width, a segment form or the scalar FP
          // load (funct3 = 010/011); none of them is ours. The width in the encoding and the SEW
          // in vtype have to agree - RVV forbids the mismatch, and the memory unit checks it -
          // but the decoder accepts both because which one is legal is a property of vtype.
          // vm (bit 25) either way: a masked unit-stride load skips the elements v0 clears, which
          // the fill path now does. vma = 0 (mask-undisturbed) is the case the unit cannot serve
          // yet, and it rejects that *precisely* at accept instead of decoding it and computing a
          // wrong answer - the fault is a property of the vtype the instruction was issued under,
          // which the decoder does not have.
          if (((f3 == WIDTH_64) || (f3 == WIDTH_32) || (f3 == WIDTH_16) || (f3 == WIDTH_8)) &&
              (instr[31:29] == 3'b000) && (instr[28] == 1'b0)) begin
            case (instr[27:26])
              MOP_UNIT: begin
                // lumop = 00000 is the plain element load. Whole-register, mask and
                // fault-only-first forms are legal RVV that the HBLSU does not
                // implement and would not reject, so they are not decoded.
                if (instr[24:20] == LUMOP_NORMAL) begin
                  d.valid       = 1'b1;
                  d.op          = OP_VLD;
                  d.fu          = FU_HBLSU;
                  d.writes_vreg = 1'b1;
                  d.uses_mask   = !instr[25];
                end
              end
              // Indexed-unordered load: base in rs1, offsets in vs2, vm=0 masks elements
              // with v0 (HOLSU now fetches the packed mask before the element stream).
              MOP_INDEXED: begin
                d.valid       = 1'b1;
                d.op          = OP_VGATHER;
                d.fu          = FU_HOLSU;
                d.writes_vreg = 1'b1;
                d.uses_mask   = !instr[25];
              end
              // MOP_STRIDED (mop = 10) is *not* decoded until the HBLSU consumes rs2:
              // it used to map onto OP_VLD and read a unit-stride vector instead. See
              // the header note.
              default: ;                      // MOP_STRIDED and MOP_ORDERED: not decoded
            endcase
          end
        end
        // ---------------------------------------------------------------- vector store
        // Note what bits [11:7] are here: vs3, the register the stored data comes from,
        // not a destination. Letting it through into d.vd is deliberate, because that is
        // the field the rest of the pipeline calls vd: with writes_vreg = 0 the renamer
        // allocates nothing, so the *old* mapping of that architectural register arrives
        // on disp_req_i.pr_old_g.r[0], which is the port a store has to read. sxrv_reads_vd
        // reports the store forms as readers of vd so the queue enforces the RAW on the
        // data register as well.
        OPC_STORE_FP: begin
          // vm (bit 25) may be 0 here: a masked unit-stride store is a real operation, and the
          // only thing masking changes is which bytes of the beat are strobed.
          if (((f3 == WIDTH_64) || (f3 == WIDTH_32) || (f3 == WIDTH_16) || (f3 == WIDTH_8)) &&
              (instr[31:29] == 3'b000) && (instr[28] == 1'b0)) begin
            case (instr[27:26])
              MOP_UNIT: begin
                if (instr[24:20] == LUMOP_NORMAL) begin
                  d.valid     = 1'b1;
                  d.op        = OP_VST;
                  d.fu        = FU_HBLSU;
                  d.uses_mask = !instr[25];
                end
              end
              MOP_INDEXED: begin
                d.valid      = 1'b1;
                d.op         = OP_VSCATTER; // indexed-unordered: base in rs1, offsets in vs2
                d.fu         = FU_HOLSU;
                d.uses_mask  = !instr[25];
              end
              default: ;                      // MOP_STRIDED and MOP_ORDERED: not decoded
            endcase
          end
        end
        // ---------------------------------------------------------------- OP-V
        OPC_OP_V: begin
          if (f3 == F3_CFG) begin
            // Vector configuration. vtypei occupies bits [30:20] for vsetvli and
            // [29:20] for vsetivli, positioned so that bit (20+k) carries vtype bit k:
            // vma = [27], vta = [26], vsew = [25:23], vlmul = [22:20]. The three forms
            // are told apart by the top bits only, which is all the decode needs:
            //   vsetvli   bit 31 = 0                      (vtypei in [30:20], avl = rs1)
            //   vsetivli  bits [31:30] = 11               (vtypei in [29:20], uimm = [19:15])
            //   vsetvl    bits [31:25] = 1000000          (vtype = rs2, avl = rs1)
            // Nothing else in funct3 = 111 is an RVV instruction.
            if (instr[31] == 1'b0) begin
              d.valid    = 1'b1;
              d.op       = OP_VSETVL;
              d.is_vsetvl = 1'b1;
              d.wb       = 1'b1;
            end else if (instr[31:30] == 2'b11) begin
              d.valid    = 1'b1;
              d.op       = OP_VSETVL;
              d.is_vsetvl = 1'b1;
              d.wb       = 1'b1;
            end else if (instr[31:25] == 7'b1000000) begin
              d.valid    = 1'b1;
              d.op       = OP_VSETVL;
              d.is_vsetvl = 1'b1;
              d.wb       = 1'b1;
            end
            // No unit: see the retirement note in the header. writes_vreg stays 0, so no
            // vector register is renamed; wb = 1 means the *scalar* rd is written with vl
            // when the instruction retires.
          end else begin
            // Arithmetic: the seven formats. Every funct6 in them is a well-formed RVV
            // 1.0 encoding and the VFU is the unit that knows which ones it can execute,
            // so this decode stays permissive and the unimplemented ones fault precisely
            // at the unit instead of being reported as illegal.
            d.valid       = 1'b1;
            d.op          = OP_VALU;
            d.fu          = FU_VFU;
            d.writes_vreg = 1'b1;
            // vm = 0 selects v0 as the per-element predicate.  The VFU prefetches v0 before
            // starting the lanes, so the queue has to order v0 as a real source.
            d.uses_mask   = !instr[25];
            // The vs1 field of the .vx and .vi formats does not name a vector register: it is
            // a scalar register number or a 5-bit immediate. Zeroing it says so here, so that
            // the renamer looks up a defined register instead of whatever vector register the
            // number happens to name. The lane does not read that field at all in those
            // formats - it uses the captured scalar value or the immediate - and the queue
            // does not treat it as a source (see sxrv_int_pkg::sxrv_src1_is_vreg).
            if ((f3 == F3_OPIVX) || (f3 == F3_OPIVI) || (f3 == F3_OPMVX))
              d.vs1 = 5'd0;
            // iota/vid use bits [19:15] as a fixed sub-opcode (16/17), not a vector
            // source; vid additionally requires the vs2 field to be zero.  Clearing
            // them keeps the renamer from inventing a dependency on architectural v16
            // or v17 and lets the group descriptor name the real mask source.
            if (sxrv_cross_op(instr) == XOP_VIOTA) begin
              d.vs1 = 5'd0;
            end else if (sxrv_cross_op(instr) == XOP_VID) begin
              d.vs1 = 5'd0;
              d.vs2 = 5'd0;
            end
          end
        end
        // ---------------------------------------------------------------- custom-0
        // SX vector extensions. funct6 is a sub-opcode only where the map needs one:
        // vrec.vv is 000000 and vrec.vf is 000001, everything else is the base form.
        OPC_CUSTOM0: begin
          case (f3)
            C0_VREC: begin
              if (f6 == F6_VREC_VV || f6 == F6_VREC_VF) begin
                d.valid       = 1'b1;
                d.op          = OP_VREC;
                d.fu          = FU_VFU;
                d.writes_vreg = 1'b1;
              end
            end
            C0_VSCAN: begin
              d.valid       = 1'b1;
              d.op          = OP_VSCAN;
              d.fu          = FU_VFU;
              d.writes_vreg = 1'b1;
            end
            C0_VEXPAND: begin
              // Kept separate from the SFU: vexpand has no non-linear datapath and
              // must not silently acquire one just because both were once routed to
              // FU_SFU.  The PERM slot faults until the permutation unit exists.
              d.valid       = 1'b1;
              d.op          = OP_VEXPAND;
              d.fu          = FU_PERM;
              d.writes_vreg = 1'b1;
            end
            C0_VBREV: begin
              d.valid       = 1'b1;
              d.op          = OP_VBREV;
              d.fu          = FU_VFU;
              d.writes_vreg = 1'b1;
            end
            C0_VSFU: begin
              // The sub-op is funct6 and is checked by the SFU unit (legal-with-fault);
              // the unary operand is vs2.  Alias vs1 to vs2 so the VIQ's source RAW
              // check sees the vector dependency without inventing one on v0.  The two
              // table-directory operations (funct6 12/13) write no VRF destination, so
              // they must not allocate a renamed register that no unit will fill.
              d.valid       = 1'b1;
              d.op          = OP_VSFU;
              d.fu          = FU_SFU;
              d.writes_vreg = !((f6 == 6'd12) || (f6 == 6'd13));
              // vm = 0 selects v0 as the per-element predicate for the arithmetic
              // primitives (funct6 0..11).  The table-directory operations (12/13)
              // still require vm = 1 and the SFU rejects a masked table access.
              d.uses_mask   = !instr[25] && d.writes_vreg;
              d.vs1         = instr[24:20];
            end
            C0_VLD_ACC: begin
              d.valid       = 1'b1;
              d.op          = OP_VLD_ACC;
              d.fu          = FU_HBLSU;
              d.writes_vreg = 1'b0;   // writes an accumulator tile, not the VRF
            end
            C0_VST_ACC: begin
              d.valid = 1'b1;
              d.op    = OP_VST_ACC;
              d.fu    = FU_HBLSU;
            end
            default: begin            // C0_FENCE_V
              d.valid = 1'b1;
              d.op    = OP_FENCE_V;   // retires in the VIQ, no unit
            end
          endcase
        end
        // ---------------------------------------------------------------- custom-1
        // Matrix and DMA.
        OPC_CUSTOM1: begin
          case (f3)
            C1_VMMACC: begin
              d.valid       = 1'b1;
              d.op          = OP_VMMACC;
              d.fu          = FU_MXU;
              d.writes_vreg = 1'b0;   // accumulates into a tile
              // The raw R-type fields are not vector operands for a matrix pass. Zeroing
              // vs1/vs2/vd here keeps the queue from inventing a VRF RAW dependency on the
              // k/fmt/tile bit patterns that happen to alias architectural registers.
              d.vd          = '0;
              d.vs1         = '0;
              d.vs2         = '0;
              // k (inst[19:15]), fmt (inst[24:22]), vm and the tile index (inst[11:7]) are
              // *not* decoded here: they are read by `sxrv_mxu` off `disp_req_t.instr`, and a
              // malformed one is that unit's illegal-instruction fault, not the decoder's. The
              // difference matters, because only the unit knows that k = 0 is not a pass.
            end
            C1_DMA2D: begin
              d.valid = 1'b1;
              d.op    = OP_DMA2D;
              d.fu    = FU_DMA;
            end
            C1_DMA_WAIT: begin
              d.valid   = 1'b1;
              d.op      = OP_DMA_WAIT;   // no unit: the VIQ waits on the DMA bitmap
              d.dma_tag = instr[17:15];
            end
            C1_VRGACC: begin
              d.valid       = 1'b1;
              d.op          = OP_VGATHER;   // see the map note on reusing OP_VGATHER
              d.fu          = FU_HOLSU;
              d.writes_vreg = 1'b0;
            end
            // VMRB. The vector register named by [11:7] is the only VRF operand, and it is
            // carried in vd so that the renamer allocates it for a read and the queue reads
            // the old mapping (via reads_vd) for a write. The accumulator id and half select
            // are read by sxrv_mxu off the instruction word, exactly as vmmacc's fields are.
            C1_VMREAD: begin
              d.valid       = 1'b1;
              d.op          = OP_VMREAD;
              d.fu          = FU_MXU;
              d.writes_vreg = 1'b1;
              d.vs1         = '0;
              d.vs2         = '0;
            end
            C1_VMWRITE: begin
              d.valid       = 1'b1;
              d.op          = OP_VMWRITE;
              d.fu          = FU_MXU;
              d.writes_vreg = 1'b0;
              d.vs1         = '0;
              d.vs2         = '0;
            end
            C1_VMZERO: begin
              d.valid       = 1'b1;
              d.op          = OP_VMZERO;
              d.fu          = FU_MXU;
              d.writes_vreg = 1'b0;
              d.vd          = '0;
              d.vs1         = '0;
              d.vs2         = '0;
            end
            C1_VMFLUSH: begin
              d.valid       = 1'b1;
              d.op          = OP_VMFLUSH;
              d.fu          = FU_MXU;
              d.writes_vreg = 1'b0;
              d.vd          = '0;
              d.vs1         = '0;
              d.vs2         = '0;
            end
            default: ;                      // funct3 = 4..7 in the old map: now VMRB
          endcase
        end
        // ---------------------------------------------------------------- custom-2
        // funct3 = 000 is the VRF -> operand-panel transfer; funct3 = 001 is the SX
        // FP8 conversion group.  vmpanel's operand, panel and vreg fields are re-read
        // from the instruction word by `sxrv_mxu` (like vmmacc's immediate shape), so
        // the decode carries none of them and zeroes vs1/vs2 to keep the queue from
        // inventing VRF dependencies on reserved bits. The source register stays in vd:
        // writes_vreg = 0 means it is a read, and sxrv_reads_vd makes the queue look up
        // its old mapping for pr_old_g.
        OPC_CUSTOM2: begin
          case (f3)
            C2_VMPANEL: begin
              d.valid       = 1'b1;
              d.op          = OP_VMPANEL;
              d.fu          = FU_MXU;
              d.writes_vreg = 1'b0;
              d.vs1         = '0;
              d.vs2         = '0;
            end
            C2_FP8CVT: begin
              // FP8 conversion group: custom-2 funct3 = 001, sub-op in [31:26],
              // vm in bit 25, source vs2, destination vd; vs1 is a reserved zero
              // field (checked by the SFU together with the sub-op, SEW pairing
              // and widening cap).  Alias vs1 to vs2 for the queue's RAW check,
              // the same way custom-0 vsfu does.
              d.valid       = 1'b1;
              d.op          = OP_VSFU;
              d.fu          = FU_SFU;
              d.writes_vreg = 1'b1;
              d.uses_mask   = !instr[25];
              d.vs1         = instr[24:20];
            end
            C2_SEGRED: begin
              // Segmented reduce + broadcast: custom-2 funct3 = 010, sub-op in [31:26],
              // vm in bit 25, source vs2, reserved-zero vs1, destination vd.  Only the
              // two defined sub-ops are classified as XOP_SEGRED; the unit checks SEW,
              // LMUL, vta, vm and reserved bits precisely and faults otherwise.
              d.valid       = 1'b1;
              d.op          = OP_VALU;
              d.fu          = FU_VFU;
              d.writes_vreg = 1'b1;
              d.uses_mask   = !instr[25];
              d.vs1         = 5'd0;
            end
            default: ;
          endcase
        end
        // ---------------------------------------------------------------- vector CSRs
        // CSR instructions naming the vector CSR group are claimed by the sequencer so
        // that reads/writes are ordered with in-flight vector instructions (the queue
        // serialises them).  Non-vector CSRs stay in the scalar core's CSR file.
        OPC_SYSTEM: begin
          if (sxrv_is_vcsr_instr(instr)) begin
            d.valid       = 1'b1;
            d.op          = OP_VCSR;
            d.writes_vreg = 1'b0;
            d.vs1         = '0;
            d.vs2         = '0;
          end
        end
        default: d.valid = 1'b0;
      endcase

      // Only dma.wait reports status in a scalar register. vsetvli architecturally
      // writes the new vl to rd, but there is no vector CSR file yet, so it must not
      // claim a writeback: a bogus vl would be worse than an untouched register, and
      // the retry path is the vtype cache, not this decoder.
      // The scalar result port has two producers: dma.wait's status and a configuration
      // instruction's vl. Writing x0 is not a write, which is what the rd test is for.
      // A vector CSR access always produces a CV-X-IF result (even when rd = x0) so the
      // core waits for its retirement; that keeps an illegal CSR write precise and keeps
      // scalar order with the vector queue.
      d.wb = (d.op == OP_VCSR) ||
             (((d.op == OP_DMA_WAIT) || d.is_vsetvl) && (d.rd != 5'd0));
      if (!d.valid) d.op = OP_NONE;
      return d;
    end
  endfunction

  // Does this instruction report into a scalar x-register, i.e. does it need a CV-X-IF result?
  //
  // One definition, two users, and they must agree. The sequencer uses it to decide whether to
  // send a result at all; the CV-X-IF shim (overlay/sxrv_cvxif_shim.sv) uses it to decide whether
  // to acknowledge the transaction immediately with we = 0. If the two disagree, CVA6 either
  // waits for a result that never comes - the scoreboard marks an entry valid only at writeback,
  // so the ROB head stalls forever - or receives two results for one transaction.
  function automatic logic sxrv_writes_scalar(input logic [31:0] instr);
    return sxrv_decode(instr).wb;
  endfunction

  // Is this one of the Vector-Matrix Register Bridge operations? They are the only
  // instructions that move accumulator words through the VRF without a memory address.
  function automatic logic sxrv_is_bridge(input op_e op);
    return (op == OP_VMREAD) || (op == OP_VMWRITE) ||
           (op == OP_VMZERO) || (op == OP_VMFLUSH);
  endfunction

  // Is this the VRF -> matrix operand-panel transfer? It is deliberately not a member of
  // sxrv_is_bridge: the bridge means the VMRB accumulator/VRF family and `sxrv_mxu` routes
  // those to its accumulator gearbox, while this operation writes an operand panel through
  // the feed. It shares the VRF drain port and the matrix unit, which is why the ordering
  // and port predicates below name it alongside the bridge.
  function automatic logic sxrv_is_v2p(input op_e op);
    return op == OP_VMPANEL;
  endfunction

  // Any instruction that owns the matrix accumulator state for its duration. The MXU is a
  // single context, and the queue also uses this to keep accumulator operations ordered with
  // respect to each other rather than only with memory operations. vmpanel writes an operand
  // panel the next vmmacc consumes, so it belongs to the same execution context even though
  // it touches no accumulator tile.
  function automatic logic sxrv_is_acc(input op_e op);
    return (op == OP_VMMACC) || sxrv_is_bridge(op) || sxrv_is_v2p(op);
  endfunction

  // Does a vector-register-writing operation have no architectural effect when vl = 0?
  //
  // At vl = 0 RVV updates no elements.  Without renaming that is simply an empty walk;
  // with a fresh physical destination it would allocate a register that no unit writes
  // (or, under vta=0, ask the lane to copy an old register into a fresh one only to produce
  // the same value).  The sequencer therefore suppresses the allocation for every such
  // instruction.  OP_VMREAD is deliberately excluded: its accumulator-to-VRF length is the
  // matrix half-tile, not vl, so it must still rename/write when vl = 0.
  function automatic logic sxrv_vl0_is_noop(input op_e op);
    return (op == OP_VLD) || (op == OP_VGATHER) || (op == OP_VALU) ||
           (op == OP_VREC) || (op == OP_VSCAN) || (op == OP_VEXPAND) ||
           (op == OP_VBREV) || (op == OP_VSFU);
  endfunction

  // Does this operation read the two R-type vector source fields (vs1/vs2)? Matrix operations
  // carry immediate shapes in those bits, and a bridge write names its VRF source in the vd
  // field instead (through reads_vd). The queue uses this to avoid inventing RAW dependencies
  // from a matrix opcode's immediate fields.
  function automatic logic sxrv_uses_vrf_sources(input op_e op);
    return !((op == OP_VMMACC) || (op == OP_VCSR) ||
             sxrv_is_bridge(op) || sxrv_is_v2p(op));
  endfunction

  // Does this operation touch memory? Used for in-order memory dispatch. The bridge is listed
  // with the memory class as well because it shares the VRF fill/drain ports that the load and
  // store units own; classifying it here keeps the backend's single-owner assumption intact.
  function automatic logic sxrv_is_mem(input op_e op);
    return (op == OP_VLD) || (op == OP_VST) || (op == OP_VLD_ACC) ||
           (op == OP_VST_ACC) || (op == OP_VGATHER) || (op == OP_VSCATTER) ||
           (op == OP_DMA2D) || sxrv_is_bridge(op) || sxrv_is_v2p(op);
  endfunction

  // Does the operation write memory? A store has a side effect the pipeline cannot undo, so the
  // distinction between "may read" and "may write" is the one the commit gate is built on: a read
  // can be discarded, a write cannot. Note that a gather is a load and a scatter is a store even
  // though both go through the same unit.
  function automatic logic sxrv_is_store(input op_e op);
    return (op == OP_VST) || (op == OP_VST_ACC) || (op == OP_VSCATTER);
  endfunction

  // Does the operation write state the *pipeline* cannot undo? This is the commit gate's question,
  // and it is not the same question as `sxrv_is_store`: a store writes memory, but the accumulator
  // tile is architectural state too, and it is not memory. `vmmacc` moves it (a drain pass writes
  // rows of it back), so a killed `vmmacc` that had already started its drain would leave the tile
  // half old and half new - exactly the outcome the store gate exists to prevent for memory.
  //
  // A verdict here does not mean the unit waits: it means the unit is *allowed to ask*. Only a pass
  // that actually stores (`store_i` in `sxrv_mx_block`) holds its write-back for the grant, because
  // a pass that keeps its sums in a shadow has no tile write to gate. A resident accumulator's
  // working version is still protected by the tile map's two slots and published only on its own
  // retire commit (reports/16 section 16.19.3), so the grant remains the pre-retire permission to
  // write and not the commit itself.
  function automatic logic sxrv_commits_tile(input op_e op);
    // vmmacc publishes its arithmetic version; vmwrite and vmzero publish a COW working
    // version at retirement too. vmflush has no pending version of its own (it moves the
    // already-committed version to SRAM and updates the map when the rows are complete), but
    // it is named here so the sequencer's publication wire is uniform for matrix ops.
    return (op == OP_VMMACC) || (op == OP_VMWRITE) ||
           (op == OP_VMZERO) || (op == OP_VMFLUSH);
  endfunction

  // Does the operation launch a copy engine that writes memory on its own? A `dma.2d` descriptor
  // acceptance is just as irreversible as a store: its instruction completes at the launch, while
  // the copy keeps writing after the queue has moved on, so a younger fault or redirect could not
  // recall it. The commit grant is therefore the launch permission - the engine must not leave
  // idle until this instruction is the head and the queue grants it.
  function automatic logic sxrv_launches_dma(input op_e op);
    return (op == OP_DMA2D);
  endfunction

  // The commit gate as the queue asks it, once, so that the units that consume the grant and the
  // one predicate that produces it cannot drift apart.
  function automatic logic sxrv_needs_commit(input op_e op);
    // Only irreversible side effects wait for the head pre-retire grant. A bridge COW write
    // lives in an unpublished working slot and a flush writes only a copy of the committed
    // version, so neither takes this grant; vmmacc's store still does. vmpanel's closing beat
    // publishes a READY operand panel, which is as unrecallable as a DMA destination: holding
    // it for the head grant means an older fault can still kill the transfer mid-fill and a
    // committed panel can only come from an instruction that was actually going to retire.
    return sxrv_is_store(op) || (op == OP_VMMACC) ||
           sxrv_launches_dma(op) || sxrv_is_v2p(op);
  endfunction

  // ---------------------------------------------------------------------------
  // vl as a comparison key
  // ---------------------------------------------------------------------------
  // Chaining asks one question about a producer and a consumer - "are these the same number of
  // elements?" - and asks it for every pair in the queue. Comparing the 64-bit architectural vl
  // answers it, at the cost of a 64-bit equality per pair: 16 x 16 pairs of 52-bit comparators was
  // the single largest item in the issue queue when it was measured (report 15, section 15.48),
  // for a quantity whose largest legal value is VLMAX = VLEN/SEW = 2048 at SEW 8.
  //
  // The key therefore saturates rather than truncates: everything above 2047 maps to one value.
  // That is faithful because every consumer clamps vl to what the register can hold - a vl of 5000
  // and a vl of 9000 move exactly the same elements - so two such operations *are* the same length
  // as far as chaining is concerned. Truncating instead would map 2049 onto 1 and hang a consumer
  // behind a producer it would run straight past.
  function automatic logic [11:0] sxrv_vl_key(input logic [63:0] vl);
    return (vl > 64'd2047) ? 12'hFFF : vl[11:0];
  endfunction

  // Reads two vector source registers?
  function automatic logic sxrv_reads_two(input op_e op);
    return (op == OP_VALU) || (op == OP_VREC) || (op == OP_VSCAN);
  endfunction

  // ---------------------------------------------------------------------------
  // Does the operation read the *old* vd?
  // ---------------------------------------------------------------------------
  // Two cases, and the queue needs both to enforce the real dependency:
  //
  //  1. read-modify-write forms: vfmacc.vv / vfmacc.vf accumulate into vd
  //     (vd += vs1 * vs2), so the old vd is a third source. Always a RAW on whoever
  //     produced the old mapping of vd, independent of vl and vtype.
  //
  //  2. tail-undisturbed merges: with vta = 0 (vtype bit 6 = 0) the elements at and
  //     past vl are copied from the old vd into the freshly renamed destination, so
  //     *every* operation that writes a vector register reads the old vd and must wait
  //     for its producer. With vta = 1 the tail policy is *agnostic* and nothing needs
  //     to be merged, so there is no dependency.
  //
  //     The polarity is RVV 1.0's, not an invention: vta = 1 is the tail-agnostic
  //     policy and vta = 0 is tail-undisturbed (vtypei bit 6, which the assembler sets
  //     for the "ta" modifier: vsetvli e64,m1,tu,ma assembles to 0x098170d7 and
  //     vsetvli e64,m1,ta,mu to 0x058170d7 — the only difference is bit 26). The tree
  //     already depends on that polarity in two other places, which is the second
  //     reason not to invert it here: sxrv_vfu computes walk = vtype[6] ? elems : ELEMS,
  //     i.e. it walks the whole register, merging the tail, exactly when vtype[6] = 0;
  //     and the sequencer's comment on the very line that calls this function says
  //     "under vta = 0, because the lane merges the tail".
  //
  //  3. store forms. A store names its *source* in the vs3 field, which is bits [11:7]
  //     — the same field a load uses for vd. It is a read, so the queue has to treat it
  //     as one; leaving it out lets a store dispatch before the instruction that
  //     produces the data it is about to write out. This case exists because the
  //     standard encoding puts vs3 where the old private map put nothing (that map kept
  //     the store's data register in the vs2 field, which was the unit's convention, not
  //     the ISA's).
  //
  // Renaming removes the WAR on vd but not this RAW; without the flag a short vadd can
  // dispatch while the load that owns the tail of its destination is still in flight and
  // merge a register that has not been written yet.
  //
  // vma (vtype bit 7, mask undisturbed) has the same effect for masked operations: an active
  // element the mask clears keeps the old destination under vma = 0, so the old mapping is a
  // source.  That is why vma is the fourth argument.
  //
  // The third argument lets a caller that has already decoded the instruction hand the
  // result in; it is optional so that sxrv_reads_vd(instr, vta) also works standalone.
  // ---------------------------------------------------------------------------
  // Vector configuration arithmetic
  // ---------------------------------------------------------------------------
  // Three rules, and the third is a choice that has to be stated because the ISA leaves it
  // open:
  //   1. vtype carries vill in the top bit of the XLEN-wide register (bit 63 here) and
  //      nothing above bit 8 otherwise: bits [62:9] are reserved and a vtype with any of
  //      them set is unsupported, not silently truncated. A vtype this datapath cannot
  //      honour - reserved bits [62:9], a reserved vsew or vlmul encoding, fractional LMUL
  //      below SEW/ELEN, altfmt at SEW 64 - sets vill, and vill forces vl = 0.  The legal
  //      fractional LMUL settings are 1/8 at SEW 8, 1/4 up to SEW 16, 1/2 up to SEW 32,
  //      and 1 only at SEW 64; integer LMUL 2/4/8 are accepted at every width and scale
  //      VLMAX and the architectural register group.  All four element widths are
  //      implemented: the register file stores 64-bit granules and a narrower element is a
  //      fraction of one, which is why SEW 32, 16 and 8 cost a granule split rather than a
  //      second register file.
  //   2. AVL <= vlmax sets vl = AVL; AVL above 2*vlmax sets vl = vlmax. Both are exact.
  //   3. vlmax < AVL <= 2*vlmax: the ISA permits any value in (AVL/2, vlmax], and this
  //      implementation takes vlmax. That maximises the elements moved per strip-mine
  //      iteration, which is the direction a long-vector machine wants, and it is what a
  //      caller that passes an enormous AVL (rs1 = x0, i.e. AVL = all ones) is asking for.
  localparam logic [2:0]  VLMUL_1   = 3'b000;
  localparam logic [63:0] VTYPE_VILL = 64'h8000_0000_0000_0000;
  localparam logic [63:0] VTYPE_MASK = 64'h0000_0000_0000_01FF;   // altfmt, vma, vta, vsew, vlmul

  typedef enum logic [1:0] {
    VSET_NONE = 2'd0,
    VSET_VLI  = 2'd1,   // vsetvli:  bit 31 = 0
    VSET_IVLI = 2'd2,   // vsetivli: bits [31:30] = 11
    VSET_VL   = 2'd3    // vsetvl:   bits [31:25] = 1000000
  } vset_kind_e;

  function automatic vset_kind_e sxrv_vset_kind(input logic [31:0] instr);
    begin
      if ((instr[6:0] != OPC_OP_V) || (instr[14:12] != F3_CFG)) return VSET_NONE;
      if (instr[31] == 1'b0) return VSET_VLI;
      if (instr[31:30] == 2'b11) return VSET_IVLI;
      if (instr[31:25] == 7'b1000000) return VSET_VL;
      return VSET_NONE;
    end
  endfunction

  // The vtype a configuration instruction asks for, before the datapath has its say.
  // vsetvl takes it from a scalar register, which is why the value is an argument.
  function automatic logic [63:0] sxrv_vset_vtypei(input logic [31:0] instr,
                                                   input logic [63:0] rs2);
    begin
      unique case (sxrv_vset_kind(instr))
        VSET_VLI:  return 64'(instr[30:20]);
        VSET_IVLI: return 64'(instr[29:20]);
        // vsetvl takes the XLEN-wide register value unchanged: its reserved high bits are
        // not truncated here, they are what tells the resolver to set vill.
        VSET_VL:   return rs2;
        default:   return 64'h0;
      endcase
    end
  endfunction

  // AVL. rs1 = x0 is not a register read: it encodes "the maximum", which is what a
  // strip-mining loop writes when it wants the whole register. vsetivli carries a 5-bit
  // unsigned immediate instead of a register.
  // The AVL rule, including the case that reads as a typo until it is written down: `vsetvli x0, x0, ...`
  // with *both* fields zero means "keep the current vl", not "set it to VLMAX". rd = x0 also means the
  // result is not written, which is why the same encoding is the idiomatic way to change vtype without
  // disturbing a vl that a strip-mining loop computed. rs1 = x0 with a real rd is the VLMAX case.
  function automatic logic [63:0] sxrv_vset_avl(input logic [31:0] instr,
                                                input logic [63:0] rs1,
                                                input logic [63:0] vl_cur = 64'h0);
    begin
      if ((instr[19:15] == 5'd0) && (instr[11:7] == 5'd0)) return vl_cur;
      unique case (sxrv_vset_kind(instr))
        VSET_VLI:  return (instr[19:15] == 5'd0) ? 64'hFFFF_FFFF_FFFF_FFFF : rs1;
        VSET_IVLI: return {59'h0, instr[19:15]};
        VSET_VL:   return (instr[19:15] == 5'd0) ? 64'hFFFF_FFFF_FFFF_FFFF : rs1;
        default:   return 64'h0;
      endcase
    end
  endfunction

  // LMUL encoding.  The architectural field is three bits:
  //   000=1, 001=2, 010=4, 011=8, 101=1/8, 110=1/4, 111=1/2, 100=reserved.
  // The helper returns LMUL*8 as an integer 1/2/4/8/16/32/64 so fractional and integer
  // values share one arithmetic representation (0 means reserved/invalid).
  function automatic logic [6:0] sxrv_vtype_lmul8(input logic [63:0] vtype);
    case (vtype[2:0])
      3'b000:  sxrv_vtype_lmul8 = 7'd8;
      3'b001:  sxrv_vtype_lmul8 = 7'd16;
      3'b010:  sxrv_vtype_lmul8 = 7'd32;
      3'b011:  sxrv_vtype_lmul8 = 7'd64;
      3'b101:  sxrv_vtype_lmul8 = 7'd1;
      3'b110:  sxrv_vtype_lmul8 = 7'd2;
      3'b111:  sxrv_vtype_lmul8 = 7'd4;
      default: sxrv_vtype_lmul8 = 7'd0;
    endcase
  endfunction

  // Number of architectural registers in a vector group at the base width: 1 for every
  // fractional LMUL and for LMUL=1, then 2/4/8 for LMUL=2/4/8.  Zero marks invalid LMUL.
  function automatic logic [3:0] sxrv_vtype_lmul_regs(input logic [63:0] vtype);
    logic [6:0] l8;
    begin
      l8 = sxrv_vtype_lmul8(vtype);
      if (l8 == 7'd0) return 4'd0;
      if (l8 < 7'd8)  return 4'd1;
      return 4'(l8 / 7'd8);
    end
  endfunction

  function automatic logic sxrv_vtype_lmul_fractional(input logic [63:0] vtype);
    logic [6:0] l8;
    begin
      l8 = sxrv_vtype_lmul8(vtype);
      return (l8 != 7'd0) && (l8 < 7'd8);
    end
  endfunction

  function automatic logic sxrv_vtype_lmul_multiple(input logic [63:0] vtype);
    logic [6:0] l8;
    begin
      l8 = sxrv_vtype_lmul8(vtype);
      return l8 > 7'd8;
    end
  endfunction

  // VLMAX = LMUL * VLEN / SEW.  lmul8 carries the LMUL in eighths, so the integer
  // rounding is done once here.  All legal configurations have an exact result.
  function automatic logic [63:0] sxrv_vtype_vlmax(input logic [63:0] vtype,
                                                    input int unsigned vlen_bits);
    logic [6:0] l8;
    int unsigned sew;
    begin
      if (vtype[63]) return 64'd0;
      l8 = sxrv_vtype_lmul8(vtype);
      if (l8 == 7'd0) return 64'd0;
      sew = sxrv_vtype_sew_impl(vtype);
      return (64'(vlen_bits) * 64'(l8)) / (64'(sew) * 64'd8);
    end
  endfunction

  // Architectural register count for an operand whose effective element width is EEW.
  // EMUL = LMUL * EEW / SEW; a fractional EMUL below one register still occupies one
  // architectural register, and an EMUL above eight registers is not representable.
  function automatic logic [3:0] sxrv_vtype_emul_regs(input logic [63:0] vtype,
                                                       input int unsigned eew);
    logic [6:0] l8;
    int unsigned sew, emul8;
    begin
      if (vtype[63]) return 4'd0;
      l8 = sxrv_vtype_lmul8(vtype);
      if ((l8 == 7'd0) || (eew == 0)) return 4'd0;
      sew = sxrv_vtype_sew_impl(vtype);
      emul8 = (int'(l8) * int'(eew)) / int'(sew);
      if (emul8 == 0) return 4'd1;
      if (emul8 > 64) return 4'd0;
      if (emul8 < 8)  return 4'd1;
      return 4'(emul8 / 8);
    end
  endfunction

  // The architectural vtype: the fields kept, vill computed, never trusted from software.
  function automatic logic [63:0] sxrv_vtype_resolve(input logic [63:0] vtypei);
    logic [63:0] t;
    begin
      logic high_bits;
      t = vtypei & VTYPE_MASK;
      // Anything outside bits [8:0] - the reserved [62:9] as well as an attempt to write
      // vill itself at bit 63 - is unsupported. It sets vill rather than disappearing.
      high_bits = |(vtypei & ~VTYPE_MASK);
      // Implemented widths and LMUL: SEW 64/32 (FP32/FP64 and integer), SEW 16
      // (FP16 with altfmt=0, BF16 with altfmt=1) and SEW 8 (integer elements and the
      // FP8 conversion bit container).  altfmt is legal at SEW 16 (BF16), SEW 8 and
      // SEW 32 (E5M2 vs E4M3 for the FP8 conversion group, an SX-RV extension -
      // the conversion's wide side is at SEW 16/32, so the variant select cannot
      // live only at SEW 8); it is reserved at SEW 64.  When vill is set, the
      // specification requires the remaining XLEN-1 bits to be zero (not just the
      // reserved input bits cleared), and the resolver therefore returns VTYPE_VILL
      // alone rather than ORing it onto the truncated fields.
      if (high_bits || (t[5:3] > VSEW_64) || (t[8] && (t[5:3] == VSEW_64)))
        return VTYPE_VILL;
      // Fractional LMUL is legal only when LMUL >= SEW/ELEN, i.e. every element fits
      // inside a fractional register group and the vector unit of the architecture has
      // at least one element of storage.  This rejects LMUL=1/2 at SEW64, LMUL=1/4 at
      // SEW32/64, etc., and the reserved vlmul=100 encoding.
      if (sxrv_vtype_lmul8(t) == 7'd0) return VTYPE_VILL;
      if ((int'(sxrv_vtype_lmul8(t)) * int'(ELEN_BITS)) <
          (int'(sxrv_vtype_sew(t)) * 8))
        return VTYPE_VILL;
      return t;
    end
  endfunction

  // A run of consecutive selected beats: first beat, and how many beats it covers. The memory units
  // turn a mask into bursts with it, so one definition of "what the mask allows the bus to touch"
  // serves both, and a test of the fuselage cannot disagree with the engine.
  typedef struct packed {
    logic [7:0] first;
    logic [7:0] len;      // 0 = nothing selected at or after `from`
  } sxrv_run_t;

  // ---------------------------------------------------------------------------
  // The class of a translation fault
  // ---------------------------------------------------------------------------
  // RISC-V separates two things that both stop an access, and they are not interchangeable in
  // `mcause`: a *page* fault (13 load, 15 store) is "the mapping says no", an *access* fault (5
  // load, 7 store) is "the machinery could not read the mapping". A page-walk PMP or PMA violation,
  // or a bus error on a PTE read, is the second kind: the walk never got to see a PTE, so no
  // permission decision exists to disagree with. The distinction has to be carried from wherever it
  // is decided (the walker, or the bus response) to wherever the cause is formed (retirement),
  // which is why it is a type here and not a bit in one module.
  typedef enum logic [1:0] {
    SXRV_FC_NONE   = 2'd0,   // no fault
    SXRV_FC_PAGE   = 2'd1,   // page fault: bad PTE, permission, Svade A/D
    SXRV_FC_ACCESS = 2'd2    // access fault: walk PMP/PMA violation, PTE read error
  } sxrv_fclass_t;

  function automatic logic [3:0] sxrv_fault_cause(input sxrv_fclass_t cls, input logic is_store);
    case (cls)
      SXRV_FC_PAGE:   sxrv_fault_cause = is_store ? 4'd15 : 4'd13;
      SXRV_FC_ACCESS: sxrv_fault_cause = is_store ? 4'd7  : 4'd5;
      default:        sxrv_fault_cause = 4'd0;
    endcase
  endfunction

  // The cause that reaches `mcause`. Loads are 5/13, stores 7/15: one bit apart in each case,
  // which is why the caller passes `is_store` rather than picking a number.
  // First run of set bits at or after `from`, over the first `nbeats` entries of the selection
  // bitmap. Reads at beat granularity on purpose: a beat is 64 bytes, so it cannot straddle a page,
  // and reading only the beats that hold a selected granule is what keeps a masked access from
  // touching memory for the elements it does not fill. `from` is the caller's cursor, so the same
  // function walks a lane's beats across several runs.
  function automatic sxrv_run_t sxrv_mask_run(input logic [63:0] sel,
                                              input logic [7:0]  from,
                                              input logic [7:0]  nbeats);
    sxrv_run_t r;
    logic found, stop;
    begin
      r = '{first: 8'd0, len: 8'd0};
      found = 1'b0;
      stop  = 1'b0;
      for (int unsigned b = 0; (b < 64) && !stop; b++) begin
        if (b >= int'(from)) begin
          if (!found) begin
            if ((b < int'(nbeats)) && sel[b]) begin
              found   = 1'b1;
              r.first = 8'(b);
              r.len   = 8'd1;
            end else if (b >= int'(nbeats)) begin
              stop = 1'b1;
            end
          end else if ((b < int'(nbeats)) && sel[b]) begin
            r.len = r.len + 8'd1;
          end else begin
            stop = 1'b1;
          end
        end
      end
      return r;
    end
  endfunction

  // VLMAX is a property of the instance, not a package constant: a core with fewer lanes than the
  // die holds fewer elements, and a VLMAX taken from the package would advertise elements the
  // lanes cannot address. Anything that clamps `vl` therefore says which machine it clamps for.
  //
  // It is also a property of the width the instruction asks for: VLEN is a number of bits, so a
  // 32-bit element doubles the element count a register holds. The limit is therefore derived
  // from the register width and the SEW, not stored.
  function automatic logic [63:0] sxrv_vset_vl(input logic [63:0] vtype,
                                               input logic [63:0] avl,
                                               input int unsigned vlen_bits = VLEN_BITS);
    logic [63:0] vlmax;
    begin
      if (vtype[63]) return 64'h0;                 // vill: no element is legal
      // VLMAX = LMUL * VLEN / SEW, with fractional LMUL carried in eighths by
      // sxrv_vtype_vlmax().  The width uses the implemented SEW so a malformed raw vtype
      // cannot claim elements the datapath does not carry.
      vlmax = sxrv_vtype_vlmax(vtype, vlen_bits);
      if (avl >= vlmax) return vlmax;
      return avl;
    end
  endfunction

  function automatic logic sxrv_vtype_vill(input logic [63:0] vtype);
    return vtype[63];
  endfunction

  // Does this instruction write a mask rather than a vector of elements?
  //
  // The compare group does, and the difference is not a detail of the encoding: a mask's
  // destination holds one bit per element, packed, and the bit of element i is bit i of the
  // register - the layout does not depend on the element width, and it is not the layout the
  // register has when it holds elements. So the group is identified here, once, and the two
  // places that care (the lane's decode and the dependency question below) ask this question
  // rather than each spelling out a range of funct6 codes.
  //
  // The group is named member by member rather than as a range: the specification numbers it
  // vmseq, vmsne, vmsltu, vmslt, vmsleu, vmsle, so the two members of each pair are the
  // other way round from their names and "from F6_VMSEQ to F6_VMSLEU" would leave vmsle out.
  //
  // The format does not matter: the destination of a comparison is a mask in the .vv, the
  // .vx and the .vi forms alike, and the mask's layout is the same in all three.
  function automatic logic sxrv_is_mask_dest(input logic [31:0] instr);
    logic [5:0] f6;
    logic [2:0] f3;
    begin
      if (instr[6:0] != OPC_OP_V) return 1'b0;
      f3 = instr[14:12];
      if ((f3 != F3_OPIVV) && (f3 != F3_OPIVX) && (f3 != F3_OPIVI)) return 1'b0;
      f6 = instr[31:26];
      case (f6)
        F6_VMSEQ, F6_VMSNE, F6_VMSLT, F6_VMSLTU, F6_VMSLE, F6_VMSLEU: return 1'b1;
        default: return 1'b0;
      endcase
    end
  endfunction

  // Is this a narrowing vector arithmetic instruction (vnsrl/vnsra/vnclipu/vnclip)?
  // Its vs2 operand is an EMUL=2 register group: the low register is the vs2 field and
  // the high register is the next architectural register.
  function automatic logic sxrv_is_narrowing(input logic [31:0] instr);
    logic [2:0] f3;
    logic [5:0] f6;
    begin
      if (instr[6:0] != OPC_OP_V) return 1'b0;
      f3 = instr[14:12];
      if ((f3 != F3_OPIVV) && (f3 != F3_OPIVX) && (f3 != F3_OPIVI)) return 1'b0;
      f6 = instr[31:26];
      case (f6)
        F6_VNSRL, F6_VNSRA, F6_VNCLIPU, F6_VNCLIP: return 1'b1;
        default: return 1'b0;
      endcase
    end
  endfunction

  // Is a vector register group legal for this base register and group size?
  // EMUL/LMUL register groups must start on an aligned register and stay inside v0..v31.
  // A fractional LMUL/EMUL group has one register and any base is aligned.
  function automatic logic sxrv_reg_group_ok(input logic [4:0] base,
                                             input int unsigned regs);
    begin
      if (regs == 0) return 1'b0;
      if ((int'(base) + int'(regs)) > 32) return 1'b0;
      if ((int'(base) & (int'(regs) - 1)) != 0) return 1'b0;
      return 1'b1;
    end
  endfunction

  // Do two architectural register groups share at least one register?
  function automatic logic sxrv_group_overlap(input logic [4:0] base_a,
                                              input int unsigned na,
                                              input logic [4:0] base_b,
                                              input int unsigned nb);
    begin
      for (int unsigned i = 0; i < 8; i++)
        for (int unsigned j = 0; j < 8; j++)
          if ((i < na) && (j < nb) && ((int'(base_a) + int'(i)) == (int'(base_b) + int'(j))))
            return 1'b1;
      return 1'b0;
    end
  endfunction

  // Is this a widening integer vector instruction (2*SEW result, EMUL=2*LMUL destination)?
  // Widening integer operations live in the OPMVV/OPMVX formats (funct3 010/110).
  function automatic logic sxrv_is_widening(input logic [31:0] instr);
    logic [2:0] f3;
    logic [5:0] f6;
    begin
      if (instr[6:0] != OPC_OP_V) return 1'b0;
      f3 = instr[14:12];
      if ((f3 != F3_OPMVV) && (f3 != F3_OPMVX)) return 1'b0;
      f6 = instr[31:26];
      case (f6)
        F6_VWADDU, F6_VWADD, F6_VWSUBU, F6_VWSUB,
        F6_VWADDU_W, F6_VWADD_W, F6_VWSUBU_W, F6_VWSUB_W,
        F6_VWMULU, F6_VWMULSU, F6_VWMUL,
        F6_VWMACCU, F6_VWMACC, F6_VWMACCUS, F6_VWMACCSU: return 1'b1;
        default: return 1'b0;
      endcase
    end
  endfunction

  // Do the .wv/.wx widening forms read their wide source from an EMUL=2*LMUL vs2 group?
  function automatic logic sxrv_widening_wide_vs2(input logic [31:0] instr);
    begin
      return sxrv_is_widening(instr) &&
             ((instr[31:26] == F6_VWADDU_W) || (instr[31:26] == F6_VWADD_W) ||
              (instr[31:26] == F6_VWSUBU_W) || (instr[31:26] == F6_VWSUB_W));
    end
  endfunction

  // Are these widening multiply-add forms (accumulator is the old EMUL=2*LMUL vd group)?
  function automatic logic sxrv_widening_macc(input logic [31:0] instr);
    begin
      return sxrv_is_widening(instr) &&
             ((instr[31:26] == F6_VWMACCU) || (instr[31:26] == F6_VWMACC) ||
              (instr[31:26] == F6_VWMACCUS) || (instr[31:26] == F6_VWMACCSU));
    end
  endfunction

  // Indexed vector load/store classification and index-EEW geometry.  The load/store
  // width field carries the offset EEW (8/16/32/64), while the data EEW is vtype SEW.
  function automatic logic sxrv_is_indexed_mem(input logic [31:0] instr);
    begin
      if ((instr[6:0] != OPC_LOAD_FP) && (instr[6:0] != OPC_STORE_FP)) return 1'b0;
      if (instr[31:26] != F6_VGATHER) return 1'b0;
      return (instr[14:12] == WIDTH_8) || (instr[14:12] == WIDTH_16) ||
             (instr[14:12] == WIDTH_32) || (instr[14:12] == WIDTH_64);
    end
  endfunction

  function automatic logic [6:0] sxrv_index_eew(input logic [31:0] instr);
    begin
      case (instr[14:12])
        WIDTH_8:  return 7'd8;
        WIDTH_16: return 7'd16;
        WIDTH_32: return 7'd32;
        WIDTH_64: return 7'd64;
        default:  return 7'd0;
      endcase
    end
  endfunction

  // Index EMUL = (index EEW / SEW) * LMUL must be between 1/8 and 8 (EMUL in
  // eighths is 1..64); narrower fractional EMUL or EMUL > 8 is reserved.
  function automatic logic sxrv_index_emul_ok(input logic [31:0] instr,
                                              input logic [63:0] vtype);
    logic [6:0] l8;
    int unsigned eew, sew, emul8;
    begin
      if (!sxrv_is_indexed_mem(instr)) return 1'b0;
      if (vtype[63]) return 1'b0;
      l8 = sxrv_vtype_lmul8(vtype);
      if (l8 == 7'd0) return 1'b0;
      eew = int'(sxrv_index_eew(instr));
      sew = sxrv_vtype_sew_impl(vtype);
      emul8 = (int'(l8) * eew) / sew;
      return (emul8 >= 1) && (emul8 <= 64);
    end
  endfunction

  // FP8 conversion group (SX-RV extension): custom-2 (0x5B), funct3 = 001,
  // sub-op in bits [31:26].  The whole group is recognised by opcode, funct3 and
  // sub-op alone now, so the encoding no longer depends on vm or on the vs1 field:
  // the vs1 == 0 and the SEW-pairing rules are checked by the SFU, which is the
  // unit that faults.
  function automatic logic sxrv_is_fp8cvt(input logic [31:0] instr);
    logic [5:0] sub;
    begin
      if ((instr[6:0] != OPC_CUSTOM2) || (instr[14:12] != C2_FP8CVT)) return 1'b0;
      sub = instr[31:26];
      case (sub)
        F6_VF8CVTW_F16, F6_VF8CVTW_BF16, F6_VF8CVTW_F32,
        F6_VF8CVTN_F32, F6_VF8CVTN_F16, F6_VF8CVTN_BF16: return 1'b1;
        default: return 1'b0;
      endcase
    end
  endfunction

  function automatic logic sxrv_is_fp8cvt_widen(input logic [31:0] instr);
    logic [5:0] sub;
    begin
      if (!sxrv_is_fp8cvt(instr)) return 1'b0;
      sub = instr[31:26];
      return (sub == F6_VF8CVTW_F16) || (sub == F6_VF8CVTW_BF16) ||
             (sub == F6_VF8CVTW_F32);
    end
  endfunction

  // For a widening conversion, the RVV overlap rule requires the source
  // EMUL to be at least 1 before the narrow source group may overlap the high
  // part of the wider destination group.  LMUL is carried in eighths, so
  // source EMUL = LMUL*EEW/SEW = l8/SEW with EEW=8.
  function automatic logic sxrv_fp8cvt_widen_emul_ge1(input logic [63:0] vtype);
    logic [6:0] l8;
    int unsigned sew;
    begin
      l8  = sxrv_vtype_lmul8(vtype);
      sew = sxrv_vtype_sew_impl(vtype);
      return (l8 != 7'd0) && (int'(l8) >= int'(sew));
    end
  endfunction

  // Narrowing register-group legality at the current LMUL.  The EMUL=2*LMUL source group
  // must be aligned and in range; the LMUL destination may overlap that wide source group
  // only when it occupies its lowest-numbered part (vd == vs2), matching the RVV narrowing
  // overlap rule.  For a fractional LMUL both physical groups are one register and that
  // same equality relation is the only overlap.  A vector vs1 shift source is also checked
  // at the base LMUL width.
  function automatic logic sxrv_narrow_group_ok(input logic [31:0] instr,
                                                input logic [63:0] vtype = 64'h18);
    logic [4:0] vd, vs2, vs1;
    logic [2:0] f3;
    logic [3:0] n_lmul, n_src2;
    begin
      vd  = instr[11:7];
      vs2 = instr[24:20];
      vs1 = instr[19:15];
      f3  = instr[14:12];
      n_lmul = sxrv_vtype_lmul_regs(vtype);
      n_src2 = sxrv_vtype_emul_regs(vtype, 2 * sxrv_vtype_sew_impl(vtype));
      if ((n_lmul == 0) || (n_src2 == 0) || (n_src2 > 4'd8)) return 1'b0;
      if (!sxrv_reg_group_ok(vd, int'(n_lmul))) return 1'b0;
      if (!sxrv_reg_group_ok(vs2, int'(n_src2))) return 1'b0;
      if (sxrv_group_overlap(vd, int'(n_lmul), vs2, int'(n_src2)) && (vd != vs2)) return 1'b0;
      // The .vv form reads a vector shift-amount group at the base LMUL width; .vx and
      // .vi carry a scalar/immediate in the same field.
      if ((f3 == F3_OPIVV) && !sxrv_reg_group_ok(vs1, int'(n_lmul))) return 1'b0;
      return 1'b1;
    end
  endfunction

  // Widening register-group legality at the current LMUL.  Destination and wide source are
  // EMUL=2*LMUL and must be aligned and inside v0..v31.  A narrow vector source (base LMUL)
  // may overlap the destination group only in its highest-numbered LMUL registers
  // (start == vd + LMUL); this specialises to the LMUL=1 rule that allows vd+1 and rejects
  // vd.  The wide `.wv/.wx` vs2 group may equal (or be disjoint from) the destination.
  function automatic logic sxrv_widening_group_ok(input logic [31:0] instr,
                                                  input logic [63:0] vtype = 64'h18);
    logic [4:0] vd, vs2, vs1;
    logic [2:0] f3;
    logic [3:0] n_lmul, n_dst;
    begin
      vd  = instr[11:7];
      vs2 = instr[24:20];
      vs1 = instr[19:15];
      f3  = instr[14:12];
      // vwmaccus exists only in the .vx form; the .vv encoding is reserved.
      if ((instr[31:26] == F6_VWMACCUS) && (f3 != F3_OPMVX)) return 1'b0;
      n_lmul = sxrv_vtype_lmul_regs(vtype);
      n_dst  = sxrv_vtype_emul_regs(vtype, 2 * sxrv_vtype_sew_impl(vtype));
      if ((n_lmul == 0) || (n_dst == 0) || (n_dst > 4'd8)) return 1'b0;
      if (!sxrv_reg_group_ok(vd, int'(n_dst))) return 1'b0;
      if (sxrv_widening_wide_vs2(instr)) begin
        if (!sxrv_reg_group_ok(vs2, int'(n_dst))) return 1'b0;
      end else begin
        if (!sxrv_reg_group_ok(vs2, int'(n_lmul))) return 1'b0;
        if (sxrv_group_overlap(vs2, int'(n_lmul), vd, int'(n_dst)) &&
            (int'(vs2) != int'(vd) + int'(n_dst) - int'(n_lmul)))
          return 1'b0;
      end
      if (f3 != F3_OPMVX) begin
        if (!sxrv_reg_group_ok(vs1, int'(n_lmul))) return 1'b0;
        if (sxrv_group_overlap(vs1, int'(n_lmul), vd, int'(n_dst)) &&
            (int'(vs1) != int'(vd) + int'(n_dst) - int'(n_lmul)))
          return 1'b0;
      end
      return 1'b1;
    end
  endfunction

  // Architectural group sizes for one instruction under vtype.  Only group sizes are
  // computed here; correctness of the overlap rules is sxrv_instr_group_ok below.
  function automatic instr_groups_t sxrv_instr_groups(input logic [31:0] instr,
                                                      input logic [63:0] vtype);
    instr_groups_t g;
    decoded_t d;
    logic [2:0] f3;
    logic [3:0] n_lmul, n_emul2;
    logic src1_vreg;
    begin
      d = sxrv_decode(instr);
      f3 = instr[14:12];
      n_lmul = sxrv_vtype_lmul_regs(vtype);
      if (n_lmul == 4'd0) n_lmul = 4'd1;
      n_emul2 = sxrv_vtype_emul_regs(vtype, 2 * sxrv_vtype_sew_impl(vtype));
      if (n_emul2 == 4'd0) n_emul2 = 4'd1;
      g.dst_n  = n_lmul;
      g.src1_n = 4'd0;
      g.src2_n = 4'd0;
      src1_vreg = !((f3 == F3_OPIVX) || (f3 == F3_OPIVI) ||
                    (f3 == F3_OPMVX) || (f3 == F3_OPFVF));
      if (!d.valid) begin
        g.dst_n = 4'd1; g.src1_n = 4'd1; g.src2_n = 4'd1;
      end else if (sxrv_cross_op(instr) != XOP_NONE) begin
        case (sxrv_cross_op(instr))
          XOP_RED_INT, XOP_RED_FP: begin
            // A reduction folds an LMUL-group of vs2 into element 0 of the single vd
            // register, using element 0 of the single vs1 register as the seed.
            g.dst_n  = 4'd1;
            g.src2_n = n_lmul;
            g.src1_n = 4'd1;
          end
          XOP_VRGATHER_VV: begin
            g.dst_n  = n_lmul;
            g.src2_n = n_lmul;
            g.src1_n = n_lmul;
          end
          XOP_VRGATHER_SCAL: begin
            g.dst_n  = n_lmul;
            g.src2_n = n_lmul;
            g.src1_n = 4'd0;
          end
          XOP_VRGATHEREI16: begin
            g.dst_n  = n_lmul;
            g.src2_n = n_lmul;
            g.src1_n = sxrv_vtype_emul_regs(vtype, 16);
          end
          XOP_VSLIDEUP, XOP_VSLIDEDOWN, XOP_VSLIDE1UP, XOP_VSLIDE1DOWN: begin
            g.dst_n  = n_lmul;
            g.src2_n = n_lmul;
            g.src1_n = 4'd0;
          end
          XOP_VCOMPRESS: begin
            g.dst_n  = n_lmul;
            g.src2_n = n_lmul;
            g.src1_n = 4'd1;       // mask source register, single register
          end
          XOP_VIOTA: begin
            g.dst_n  = n_lmul;
            g.src2_n = 4'd1;       // source mask register
            g.src1_n = 4'd0;
          end
          XOP_VID: begin
            g.dst_n  = n_lmul;
            g.src2_n = 4'd0;
            g.src1_n = 4'd0;
          end
          default: begin
            g.dst_n  = n_lmul;
            g.src2_n = n_lmul;
            g.src1_n = src1_vreg ? n_lmul : 4'd0;
          end
        endcase
      end else if (sxrv_is_indexed_mem(instr)) begin
        // Data group uses vtype SEW/LMUL; offset group uses the instruction's
        // index EEW with EMUL=(index EEW/SEW)*LMUL.
        g.dst_n  = n_lmul;
        g.src2_n = sxrv_vtype_emul_regs(vtype, int'(sxrv_index_eew(instr)));
        g.src1_n = 4'd0;
      end else if (sxrv_is_fp8cvt(instr)) begin
        // vtype describes the wide side: LMUL sizes the wide-side operand
        // (destination for widening, source for narrowing); the FP8 side has
        // EEW=8, so its EMUL is LMUL*8/SEW, clamped to one architectural
        // register for fractional EMUL.  The vs1 field is reserved and
        // aliases vs2 in the decoder, so its group mirrors src2.
        logic [3:0] n_narrow;
        n_narrow = sxrv_vtype_emul_regs(vtype, 8);
        if (n_narrow == 4'd0) n_narrow = 4'd1;
        if (sxrv_is_fp8cvt_widen(instr)) begin
          g.dst_n  = n_lmul;
          g.src2_n = n_narrow;
          g.src1_n = n_narrow;
        end else begin
          g.dst_n  = n_narrow;
          g.src2_n = n_lmul;
          g.src1_n = n_lmul;
        end
      end else if (sxrv_is_widening(instr)) begin
        g.dst_n  = n_emul2;
        g.src2_n = sxrv_widening_wide_vs2(instr) ? n_emul2 : n_lmul;
        g.src1_n = (f3 == F3_OPMVX) ? 4'd0 : n_lmul;
      end else if (sxrv_is_narrowing(instr)) begin
        g.dst_n  = n_lmul;
        g.src2_n = n_emul2;
        g.src1_n = (f3 == F3_OPIVV) ? n_lmul : 4'd0;
      end else begin
        case (d.op)
          OP_VLD: begin
            g.dst_n = n_lmul; g.src1_n = 4'd0; g.src2_n = 4'd0;
          end
          OP_VST: begin
            g.dst_n = n_lmul; g.src1_n = 4'd0; g.src2_n = 4'd0;
          end
          OP_VGATHER: begin
            g.dst_n = d.writes_vreg ? n_lmul : 4'd1;
            g.src1_n = 4'd0;
            g.src2_n = n_lmul;
          end
          OP_VSCATTER: begin
            g.dst_n = n_lmul;
            g.src1_n = 4'd0;
            g.src2_n = n_lmul;
          end
          OP_VALU, OP_VREC, OP_VSCAN, OP_VEXPAND, OP_VBREV, OP_VSFU: begin
            g.dst_n = sxrv_is_mask_dest(instr) ? 4'd1 : n_lmul;
            g.src2_n = n_lmul;
            g.src1_n = src1_vreg ? n_lmul : 4'd0;
          end
          default: begin
            g.dst_n = 4'd1; g.src1_n = 4'd0; g.src2_n = 4'd0;
          end
        endcase
      end
      return g;
    end
  endfunction

  // FP8 conversion register-group legality.  The wide side is sized by LMUL
  // and the FP8 side by EMUL = LMUL*8/SEW; both must be aligned and inside
  // v0..v31.  Widening conversions follow the general RVV rule that the narrow
  // source may overlap the high-numbered part of the wide destination group
  // only when its EMUL is at least 1; narrowing conversions may overlap only
  // in the lowest-numbered part of the wide source group (vd == vs2).
  function automatic logic sxrv_fp8cvt_group_ok(input logic [31:0] instr,
                                                input logic [63:0] vtype);
    logic [4:0] vd, vs2;
    logic [3:0] dst_n, src_n;
    instr_groups_t g;
    begin
      vd = instr[11:7];
      vs2 = instr[24:20];
      g = sxrv_instr_groups(instr, vtype);
      dst_n = g.dst_n;
      src_n = g.src2_n;
      if ((dst_n == 4'd0) || (dst_n > 4'd8) ||
          (src_n == 4'd0) || (src_n > 4'd8)) return 1'b0;
      if (!sxrv_reg_group_ok(vd, int'(dst_n))) return 1'b0;
      if (!sxrv_reg_group_ok(vs2, int'(src_n))) return 1'b0;
      if (sxrv_is_fp8cvt_widen(instr)) begin
        if (sxrv_group_overlap(vd, int'(dst_n), vs2, int'(src_n))) begin
          if (!sxrv_fp8cvt_widen_emul_ge1(vtype)) return 1'b0;
          if (int'(vs2) != (int'(vd) + int'(dst_n) - int'(src_n))) return 1'b0;
        end
      end else begin
        if (sxrv_group_overlap(vd, int'(dst_n), vs2, int'(src_n)) &&
            (vd != vs2))
          return 1'b0;
      end
      return 1'b1;
    end
  endfunction

  // Complete register-group legality and overlap check for an instruction under vtype.
  // This is the single definition used by the sequencer before renaming; a false answer
  // is a reserved register-group encoding (precise illegal instruction, not wrong data).
  function automatic logic sxrv_instr_group_ok(input logic [31:0] instr,
                                               input logic [63:0] vtype = 64'h18);
    decoded_t d;
    instr_groups_t g;
    logic [4:0] vd, vs1, vs2;
    logic [3:0] n_lmul;
    begin
      if (vtype[63]) return 1'b1; // vill is reported by the vtype path, not a group fault
      if (sxrv_vtype_lmul8(vtype) == 7'd0) return 1'b0;
      d = sxrv_decode(instr);
      if (!d.valid) return 1'b1;
      vd  = instr[11:7];
      vs1 = instr[19:15];
      vs2 = instr[24:20];
      n_lmul = sxrv_vtype_lmul_regs(vtype);
      if (sxrv_is_widening(instr)) return sxrv_widening_group_ok(instr, vtype);
      if (sxrv_is_narrowing(instr)) return sxrv_narrow_group_ok(instr, vtype);
      if (sxrv_cross_op(instr) != XOP_NONE) begin
        cross_op_e c;
        int unsigned dst_n, s1_n, s2_n;
        c = sxrv_cross_op(instr);
        g = sxrv_instr_groups(instr, vtype);
        dst_n = int'(g.dst_n);
        s1_n  = int'(g.src1_n);
        s2_n  = int'(g.src2_n);
        if ((dst_n == 0) || (dst_n > 8)) return 1'b0;
        if ((c == XOP_VRGATHEREI16) && (s1_n == 0)) return 1'b0;
        if ((s1_n > 8) || (s2_n > 8)) return 1'b0;
        if (!sxrv_reg_group_ok(vd, dst_n)) return 1'b0;
        if ((s2_n != 0) && !sxrv_reg_group_ok(vs2, s2_n)) return 1'b0;
        if ((s1_n != 0) && !sxrv_reg_group_ok(vs1, s1_n)) return 1'b0;
        // Masked vector instructions cannot have their destination group overlap v0,
        // because the mask register is read while the destination is written.  Reductions
        // are explicitly allowed to overlap the mask register (their destination is a
        // single scalar operand), and mask-destination instructions are not in this set.
        if ((instr[25] == 1'b0) && (c != XOP_RED_INT) && (c != XOP_RED_FP) &&
            sxrv_group_overlap(vd, dst_n, 5'd0, 1))
          return 1'b0;
        case (c)
          XOP_RED_INT, XOP_RED_FP: begin
            // Single register destination and seed; group/range already checked above.
          end
          XOP_VRGATHER_VV, XOP_VRGATHER_SCAL, XOP_VRGATHEREI16: begin
            if (sxrv_group_overlap(vd, dst_n, vs2, s2_n != 0 ? s2_n : 1)) return 1'b0;
            if ((s1_n != 0) && sxrv_group_overlap(vd, dst_n, vs1, s1_n)) return 1'b0;
          end
          XOP_VSLIDEUP, XOP_VSLIDE1UP: begin
            if (sxrv_group_overlap(vd, dst_n, vs2, s2_n != 0 ? s2_n : 1)) return 1'b0;
          end
          XOP_VSLIDEDOWN, XOP_VSLIDE1DOWN: ;
          XOP_VCOMPRESS: begin
            if (instr[25] != 1'b1) return 1'b0;          // vm=0 reserved
            if (sxrv_group_overlap(vd, dst_n, vs2, s2_n)) return 1'b0;
            if (sxrv_group_overlap(vd, dst_n, vs1, 1)) return 1'b0;
          end
          XOP_VIOTA: begin
            if (sxrv_group_overlap(vd, dst_n, vs2, 1)) return 1'b0;
          end
          XOP_VID: begin
            if (vs2 != 5'd0) return 1'b0;                // vs2 must encode v0/zero field
          end
          default: ;
        endcase
        return 1'b1;
      end
      g = sxrv_instr_groups(instr, vtype);
      case (d.op)
        OP_VLD, OP_VST: begin
          if (!sxrv_reg_group_ok(vd, int'(g.dst_n))) return 1'b0;
        end
        OP_VGATHER, OP_VSCATTER: begin
          if (sxrv_is_indexed_mem(instr) && !sxrv_index_emul_ok(instr, vtype))
            return 1'b0;
          if (d.writes_vreg && !sxrv_reg_group_ok(vd, int'(g.dst_n))) return 1'b0;
          if (!d.writes_vreg && (d.op == OP_VSCATTER) && !sxrv_reg_group_ok(vd, int'(g.dst_n)))
            return 1'b0;
          if (!sxrv_reg_group_ok(vs2, int'(g.src2_n))) return 1'b0;
        end
        OP_VALU, OP_VREC, OP_VSCAN, OP_VEXPAND, OP_VBREV: begin
          if (!sxrv_reg_group_ok(vd, int'(g.dst_n))) return 1'b0;
          if (!sxrv_reg_group_ok(vs2, int'(g.src2_n))) return 1'b0;
          if ((g.src1_n != 4'd0) && !sxrv_reg_group_ok(vs1, int'(g.src1_n))) return 1'b0;
        end
        OP_VSFU: begin
          if (sxrv_is_fp8cvt(instr)) return sxrv_fp8cvt_group_ok(instr, vtype);
          if (d.writes_vreg && !sxrv_reg_group_ok(vd, int'(g.dst_n))) return 1'b0;
          if (!sxrv_reg_group_ok(vs2, int'(g.src2_n))) return 1'b0;
        end
        default: ;
      endcase
      return 1'b1;
    end
  endfunction

  function automatic logic sxrv_reads_vd(input logic [31:0] instr,
                                         input logic vta,
                                         input decoded_t dec = '0,
                                         input logic vma = 1'b1,
                                         input logic vstart_nz = 1'b0);
    decoded_t d;
    begin
      d = dec;
      if (!d.valid) d = sxrv_decode(instr);
      // 0. a mask destination: the compare group's result is one bit per element, and the
      // specification makes the mask's tail tail-agnostic whatever `vta` says - so the tail
      // is *computed* rather than merged.  A masked comparison still has inactive body
      // elements, and under vma = 0 (mask undisturbed) their destination bits keep the old
      // mask value, so the old destination is a source in exactly that case.  Under vma = 1
      // the inactive bits are agnostic and this machine writes ones, so no dependency on the
      // old destination is needed.
      if (sxrv_is_mask_dest(instr))
        return vstart_nz || ((instr[25] == 1'b0) && !vma);
      // 1a. widening multiply-add writes the EMUL=2 destination group and consumes the old
      // vd group as its accumulator, so it always reads the old destination mapping.
      if (sxrv_widening_macc(instr)) return 1'b1;
      // vslideup/vslide1up preserve the destination elements below the slide offset
      // (and below vstart) from the old destination even under vta=1, so the old
      // mapping is always a source for these forms.
      if (sxrv_is_slideup(instr)) return 1'b1;
      // 1. read-modify-write: vfmacc, identified by its (funct3, funct6) pair so that
      // the answer does not depend on the mask or on whether the datapath exists.
      if ((instr[6:0] == OPC_OP_V) &&
          ((instr[14:12] == F3_OPFVV) || (instr[14:12] == F3_OPFVF)) &&
          (instr[31:26] == F6_VFMACC))
        return 1'b1;
      // The integer multiply-add group (vmacc/vnmsac overwrite the addend; vmadd/vnmsub
      // overwrite the multiplicand) all read the old vd.
      if ((instr[6:0] == OPC_OP_V) &&
          ((instr[14:12] == F3_OPMVV) || (instr[14:12] == F3_OPMVX)) &&
          ((instr[31:26] == F6_VMACC) || (instr[31:26] == F6_VNMSAC) ||
           (instr[31:26] == F6_VMADD) || (instr[31:26] == F6_VNMSUB)))
        return 1'b1;
      // 3. store forms read their data register from bits [11:7]. The VRF-to-accumulator
      //    bridge write uses the same field as its source register, and it is always a read
      //    of the old mapping regardless of tail policy.
      if ((d.op == OP_VST) || (d.op == OP_VSCATTER) || (d.op == OP_VST_ACC) ||
          (d.op == OP_VMWRITE) || (d.op == OP_VMPANEL))
        return 1'b1;
      // The other bridge forms either write a complete VRF slice (vmread) or do not touch the
      // VRF at all (vmzero/vmflush); none of them merges a tail from the old vd.
      if ((d.op == OP_VMREAD) || (d.op == OP_VMZERO) || (d.op == OP_VMFLUSH))
        return 1'b0;
      // 2a. mask-undisturbed: a masked load under vma = 0 copies the elements the mask clears out of
      // the old destination, so it reads vd for the same reason a tail merge does. It is the same
      // register lifetime and the same dependency; only which bit of vtype asks for it differs.
      if (((d.op == OP_VLD) || (d.op == OP_VGATHER)) && d.uses_mask && !vma) return 1'b1;
      // 2a'. the same rule for masked vector arithmetic: under vma = 0 an active element the
      // mask clears keeps the old destination, so the old mapping is a real source.  The
      // compare group has already returned above: its destination is the mask itself.
      if ((d.op == OP_VALU) && d.uses_mask && !vma) return 1'b1;
      // 2a'. the same rule for a masked SFU primitive: under vma = 0 an inactive
      // element keeps the old destination, so the old vd mapping is a real source.
      if ((d.op == OP_VSFU) && d.uses_mask && !vma) return 1'b1;
      // 2a''. a nonzero vstart leaves the prestart elements undisturbed, so a renaming
      // implementation copies them from the old destination even when vta/vma are agnostic.
      if (d.writes_vreg && vstart_nz) return 1'b1;
      // 2b. tail merge into the renamed destination: vta = 0 is tail-undisturbed.
      return (d.writes_vreg && !vta);
    end
  endfunction

  // ---------------------------------------------------------------------------
  // binary32 <-> binary64 bit-level conversions for the behavioural FP model.
  //
  // They live in the package because two modules need them - the macro-cell's `real` arithmetic
  // and the FP reference module - and two copies of a bit-level conversion drift apart silently.
  // Deliberately hand-written: this simulator's shortreal support is not usable ($shortrealtobits
  // hands back a 64-bit double pattern), so the conversion cannot be a cast.
  //
  // The widening is exact for every binary32 value including subnormals; the narrowing rounds to
  // nearest-even and models no exception flags.
  // ---------------------------------------------------------------------------
  // binary32 -> binary64: always exact.
  function automatic real sxrv_f32_to_real(input logic [31:0] f);
    logic        sign;
    logic [7:0]  exp32;
    logic [22:0] man32;
    logic [63:0] d;
    logic [63:0] shifted;
    int          msb;

    sign  = f[31];
    exp32 = f[30:23];
    man32 = f[22:0];

    if (exp32 == 8'hFF) begin
      // infinity (man == 0) or NaN -- the payload keeps its bit position (<<29),
      // so a signalling NaN stays signalling.
      d = {sign, 11'h7FF, man32, 29'h0};
    end else if (exp32 == 8'h0) begin
      if (man32 == 0) begin
        d = {sign, 63'h0};  // +-0
      end else begin
        // subnormal: value = 1.frac * 2^(msb-149)
        msb = 0;
        for (int i = 0; i < 23; i++) if (man32[i]) msb = i;
        shifted = {41'h0, man32} << (52 - msb);
        d = {sign, (11'(msb) + 11'd874), shifted[51:0]};
      end
    end else begin
      d = {sign, ({3'b0, exp32} + 11'd896), man32, 29'h0};
    end
    return $bitstoreal(d);
  endfunction

  // binary64 -> binary32 with round-to-nearest-even (no flags modelled).
  function automatic logic [31:0] sxrv_real_to_f32(input real r);
    logic [63:0] b;
    logic        sign;
    logic [10:0] exp64;
    logic [51:0] man64;
    logic [63:0] sig;       // 53-bit significand, right-aligned in a 64-bit holder
    logic [63:0] quot;      // significand in units of the result LSB
    logic [63:0] rem_mask;
    logic        round_bit;
    logic        sticky;
    int          ex;
    int          res_ex;    // exponent of the result (clamped to the subnormal range)
    int          sh;        // number of significand bits to drop

    b     = $realtobits(r);
    sign  = b[63];
    exp64 = b[62:52];
    man64 = b[51:0];

    if (exp64 == 11'h7FF) begin
      // infinity or NaN -> infinity / canonical binary32 quiet NaN (0x7FC00000)
      return {sign, 8'hFF, (man64 == 52'h0) ? 23'h0 : 23'h400000};
    end
    if (exp64 == 11'h0) begin
      // +-0, or a binary64 subnormal which is far below the binary32 range
      return {sign, 31'h0};
    end

    ex     = int'(exp64) - 1023;
    res_ex = (ex >= -126) ? ex : -126;
    sig    = {11'h0, 1'b1, man64};

    // Drop 29 bits in the normal range; drop more when the result must be encoded
    // as a binary32 subnormal (implicit bit moves below the subnormal LSB).
    sh = 29 + (((ex >= -126)) ? 0 : (-126 - ex));
    if (sh > 52) return {sign, 31'h0};  // at most half of the smallest subnormal

    quot      = sig >> sh;
    round_bit = sig[sh-1];
    rem_mask  = (64'h1 << (sh - 1)) - 64'h1;
    sticky    = ((sig & rem_mask) != 64'h0);
    // Round to nearest, ties to even.
    if (round_bit && (sticky || quot[0])) quot = quot + 64'h1;

    if (quot[24]) begin       // significand carried out of the 24-bit format
      quot = quot >> 1;
      res_ex = res_ex + 1;
    end

    if (quot[23]) begin       // normal result (implicit bit present)
      if (res_ex > 127) return {sign, 8'hFF, 23'h0};  // overflow to infinity
      return {sign, 8'(res_ex + 127), quot[22:0]};
    end
    // subnormal result: biased exponent 0, fraction in units of 2^-149
    return {sign, 8'h0, quot[22:0]};
  endfunction


  // ---------------------------------------------------------------------------
  // binary16 (FP16) and bfloat16 (BF16 / fpnew FP16ALT) <-> host real helpers.
  // They are used by the behavioural FP macro-cell and by the benches; the
  // correctly rounded cvfpu path is the sign-off implementation.
  // ---------------------------------------------------------------------------
  // FP16 -> binary64: expand to binary32 first (exact), then reuse the f32
  // widening.
  function automatic real sxrv_f16_to_real(input logic [15:0] h);
    logic        sign;
    logic [4:0]  e;
    logic [9:0]  m;
    logic [31:0] f;
    logic [22:0] frac;
    int          msb;
    begin
      sign = h[15];
      e    = h[14:10];
      m    = h[9:0];
      if (e == 5'h1F) begin
        // Infinity or NaN: keep the payload in the top mantissa bits.
        f = {sign, 8'hFF, m, 13'h0};
      end else if (e == 5'h00) begin
        if (m == 10'h0) begin
          f = {sign, 31'h0};
        end else begin
          // Subnormal binary16: value = m * 2^-24; normalise into binary32.
          msb = 0;
          for (int i = 0; i < 10; i++) if (m[i]) msb = i;
          frac = (23'(m) << (23 - msb)) & 23'h7F_FFFF;
          f = {sign, 8'(msb + 103), frac};
        end
      end else begin
        f = {sign, 8'(e + 112), m, 13'h0};
      end
      return sxrv_f32_to_real(f);
    end
  endfunction

  // BF16 is the top 16 bits of binary32, so widening is a shift.
  function automatic real sxrv_bf16_to_real(input logic [15:0] h);
    return sxrv_f32_to_real({h, 16'h0});
  endfunction

  // binary64 -> binary16, round-to-nearest-even (canonical qNaN 0x7E00).
  function automatic logic [15:0] sxrv_real_to_f16(input real r);
    logic [63:0] b, quot, mask;
    logic [52:0] sig;
    logic        sign, round_bit, sticky;
    int          ex, drop;
    begin
      b    = $realtobits(r);
      sign = b[63];
      if (b[62:52] == 11'h7FF) begin
        if (b[51:0] != 52'h0) return {sign, 5'h1F, 10'h200}; // canonical qNaN
        return {sign, 5'h1F, 10'h0};                         // infinity
      end
      if (b[62:52] == 11'h000) return {sign, 15'h0};
      ex  = int'(b[62:52]) - 1023;
      sig = {1'b1, b[51:0]};
      if (ex >= -14) begin
        drop = 42;
        quot = 64'(sig) >> drop;
        round_bit = sig[drop-1];
        mask = (64'h1 << (drop-1)) - 64'h1;
        sticky = ((64'(sig) & mask) != 64'h0);
        if (round_bit && (sticky || quot[0])) quot = quot + 64'h1;
        if (quot[11]) begin
          quot = quot >> 1;
          ex   = ex + 1;
        end
        if (ex > 15) return {sign, 5'h1F, 10'h0};
        return {sign, 5'(ex + 15), 10'(quot[9:0])};
      end else begin
        drop = 42 + (-14 - ex);
        if (drop >= 64) return {sign, 15'h0};
        quot = 64'(sig) >> drop;
        round_bit = sig[drop-1];
        mask = (64'h1 << (drop-1)) - 64'h1;
        sticky = ((64'(sig) & mask) != 64'h0);
        if (round_bit && (sticky || quot[0])) quot = quot + 64'h1;
        if (quot[10]) return {sign, 5'd1, 10'h0}; // rounded up to smallest normal
        return {sign, 5'd0, 10'(quot[9:0])};
      end
    end
  endfunction

  // binary64 -> bfloat16, round-to-nearest-even (canonical qNaN 0x7FC0).
  function automatic logic [15:0] sxrv_real_to_bf16(input real r);
    logic [63:0] b, quot, mask;
    logic [52:0] sig;
    logic        sign, round_bit, sticky;
    int          ex, drop;
    begin
      b    = $realtobits(r);
      sign = b[63];
      if (b[62:52] == 11'h7FF) begin
        if (b[51:0] != 52'h0) return {sign, 8'hFF, 7'h40};
        return {sign, 8'hFF, 7'h0};
      end
      if (b[62:52] == 11'h000) return {sign, 15'h0};
      ex  = int'(b[62:52]) - 1023;
      sig = {1'b1, b[51:0]};
      if (ex >= -126) begin
        drop = 45;
        quot = 64'(sig) >> drop;
        round_bit = sig[drop-1];
        mask = (64'h1 << (drop-1)) - 64'h1;
        sticky = ((64'(sig) & mask) != 64'h0);
        if (round_bit && (sticky || quot[0])) quot = quot + 64'h1;
        if (quot[8]) begin
          quot = quot >> 1;
          ex   = ex + 1;
        end
        if (ex > 127) return {sign, 8'hFF, 7'h0};
        return {sign, 8'(ex + 127), 7'(quot[6:0])};
      end else begin
        drop = 45 + (-126 - ex);
        if (drop >= 64) return {sign, 15'h0};
        quot = 64'(sig) >> drop;
        round_bit = sig[drop-1];
        mask = (64'h1 << (drop-1)) - 64'h1;
        sticky = ((64'(sig) & mask) != 64'h0);
        if (round_bit && (sticky || quot[0])) quot = quot + 64'h1;
        if (quot[7]) return {sign, 8'd1, 7'h0};
        return {sign, 8'd0, 7'(quot[6:0])};
      end
    end
  endfunction


  // ---------------------------------------------------------------------------
  // FP8 (OCP E4M3 / E5M2) conversion helpers, synthesizable bit-level logic.
  //
  // E4M3: 1+4+3, bias 7, no infinity - the all-ones exponent with a nonzero
  // mantissa is NaN (canonical qNaN 8'h7F); finite range +-448, subnormals are
  // M * 2^-9.  E5M2: 1+5+2, bias 15, binary16 exponent rules: infinity exists,
  // canonical qNaN 8'h7E, finite range +-57344, subnormals are M * 2^-16.
  //
  // The widening functions are exact bit expansions (no rounding, no flags
  // beyond NaN propagation).  The narrowing packer implements the PTX
  // cvt.rn.satfinite contract on an exact binary32 input: round-to-nearest-even
  // to the FP8 precision, then saturate out-of-range magnitudes to +-max-finite,
  // Inf to +-max-finite and NaN to the canonical FP8 NaN.  FP8 subnormal results
  // are produced (gradual underflow), which satfinite requires.
  // ---------------------------------------------------------------------------

  // FP8 -> binary32, exact.  Pure combinational logic.
  function automatic logic [31:0] sxrv_fp8_to_f32(input logic [7:0] h, input logic e5m2);
    logic       sgn;
    logic [4:0] e5;
    logic [3:0] e4;
    logic [1:0] m2;
    logic [2:0] m3;
    logic [7:0] exp;
    logic [22:0] man;
    begin
      sgn = h[7];
      e5  = h[6:2];
      m2  = h[1:0];
      e4  = h[6:3];
      m3  = h[2:0];
      exp = 8'd0;
      man = 23'd0;
      if (e5m2) begin
        if (e5 == 5'h1F) begin
          // Inf widens to Inf, NaN to the canonical binary32 qNaN.
          exp = 8'hFF;
          man = (m2 == 2'b00) ? 23'h0 : 23'h400000;
        end else if (e5 != 5'h00) begin
          exp = 8'(int'(e5) + (127 - 15));
          man = {m2, 21'h0};
        end else if (m2 == 2'b10) begin
          // Subnormal: value = m2 * 2^-16; hidden bit at m2[1] means 1.x * 2^-15.
          exp = 8'(127 - 15);
          man = {1'b0, 22'h0};
        end else if (m2 == 2'b11) begin
          exp = 8'(127 - 15);
          man = {1'b1, 22'h0};
        end else if (m2 == 2'b01) begin
          exp = 8'(127 - 16);           // hidden bit at m2[0]: 1.0 * 2^-16
          man = 23'h0;
        end
      end else begin
        if ((e4 == 4'hF) && (m3 == 3'b111)) begin
          exp = 8'hFF;
          man = 23'h400000;             // NaN -> canonical qNaN
        end else if (e4 != 4'h0) begin
          // Exponent 15 with mantissa 0..6 is finite here (256..448): E4M3 has
          // no infinity, so the all-ones exponent is finite except at m3 = 7.
          exp = 8'(int'(e4) + (127 - 7));
          man = {m3, 20'h0};
        end else if (m3[2]) begin
          // Subnormal: value = m3 * 2^-9; hidden bit at m3[2] means 1.x * 2^-7.
          exp = 8'(127 - 7);
          man = {m3[1:0], 21'h0};
        end else if (m3[1]) begin
          exp = 8'(127 - 8);            // hidden bit at m3[1]: 1.x * 2^-8
          man = {m3[0], 22'h0};
        end else if (m3[0]) begin
          exp = 8'(127 - 9);            // hidden bit at m3[0]: 1.0 * 2^-9
          man = 23'h0;
        end
      end
      return {sgn, exp, man};
    end
  endfunction

  // FP8 -> binary16, exact.  The binary32 expansion carries at most 3 mantissa
  // bits, and FP8 normals never fall below the binary16 normal range (E5M2 min
  // normal is 2^-14, exactly binary16's), so rebias plus truncation is exact.
  function automatic logic [15:0] sxrv_fp8_to_f16(input logic [7:0] h, input logic e5m2);
    logic [31:0] f;
    int          e16;
    begin
      f = sxrv_fp8_to_f32(h, e5m2);
      if (f[30:23] == 8'hFF)
        return {f[31], 5'h1F, f[22] ? 10'h200 : 10'h0};   // inf / canonical qNaN
      if ((f[30:23] == 8'h00) && (f[22:0] == 23'h0))
        return {f[31], 15'h0};
      // Rebias into binary16.  E5M2 subnormals (2^-16..2^-15 at the leading
      // bit) land *below* the binary16 normal range, so the result itself is a
      // binary16 subnormal: the significand shifted into units of 2^-24.  The
      // shift is exact because the FP8 significand is at most 3 bits.
      e16 = int'(f[30:23]) - 127 + 15;
      if (e16 >= 1)
        return {f[31], 5'(e16), f[22:13]};
      return {f[31], 5'h0, 10'(({1'b1, f[22:0]}) >> (14 - e16))};
    end
  endfunction

  // FP8 -> bfloat16, exact: the low 16 bits of the binary32 expansion of any
  // FP8 value are zero (the significand has at most 3 bits above bit 16), so
  // truncation is exact by construction.
  function automatic logic [15:0] sxrv_fp8_to_bf16(input logic [7:0] h, input logic e5m2);
    return sxrv_fp8_to_f32(h, e5m2)[31:16];
  endfunction

  // binary32 -> FP8, round-to-nearest-even with satfinite saturation.
  // Returns {nv, nx, fp8[7:0]}: nv on a NaN input (result is the canonical FP8
  // NaN), nx whenever the result is inexact - rounding dropped bits or the
  // magnitude saturated.  The scaling multiply is the caller's; this function
  // is the rounding/saturation half of the PTX cvt.rn.satfinite contract.
  function automatic logic [9:0] sxrv_f32_to_fp8(input logic [31:0] f, input logic e5m2);
    logic        sgn;
    logic [7:0]  e;
    logic [22:0] m;
    int          mbits, bias, emax8;
    logic [6:0]  maxf7;
    logic [7:0]  qnan;
    int          ex, ex8, drop;
    logic [23:0] sig, quot;
    logic        guard, sticky, round_up;
    logic [9:0]  r;
    begin
      mbits = e5m2 ? 2 : 3;
      bias  = e5m2 ? 15 : 7;
      emax8 = e5m2 ? 30 : 15;       // biased exponent of the largest finite value
      maxf7 = e5m2 ? 7'h7B : 7'h7E; // +-max-finite without the sign
      qnan  = e5m2 ? 8'h7E : 8'h7F;
      sgn   = f[31];
      e     = f[30:23];
      m     = f[22:0];
      r     = {2'b00, 8'h0};
      if (e == 8'hFF) begin
        if (m != 23'h0)
          return {2'b10, qnan};             // NaN: canonical, NV
        return {2'b01, {sgn, maxf7}};       // +-Inf saturates, inexact
      end
      if (e == 8'h00) begin
        // Zero or a binary32 subnormal: the latter is far below the FP8
        // subnormal quantum and rounds to signed zero, inexact unless zero.
        r = {1'b0, (m != 23'h0), {sgn, 7'h0}};
        return r;
      end
      ex  = int'(e) - 127;
      ex8 = ex + bias;
      if (ex8 > emax8)
        return {2'b01, {sgn, maxf7}};       // certainly saturates, inexact
      sig = {1'b1, m};
      // Bits to drop so the retained window is the leading 1 plus mbits
      // mantissa bits at the result's own exponent.  A subnormal result freezes
      // the exponent field at zero, so its quantum is 2^(1-bias-mbits) regardless
      // of the input exponent: value/sig-quantum = 2^(ex+mbits-23), and rounding
      // to the FP8 quantum scales by another 2^(bias+mbits-1), so the retained
      // count is 2^(ex8+mbits-24) and the drop is 24-mbits-ex8 - one more than
      // the normal path because the subnormal mantissa has no hidden leading bit
      // in the encoding.  Verified against an exact rational reference model on
      // 10^6 random inputs plus boundary sweeps (zero mismatches).
      drop = (ex8 < 1) ? (24 - mbits - ex8) : (23 - mbits);
      if (drop >= 25) begin
        // More than a factor of two below the smallest subnormal quantum:
        // rounds to signed zero even at the round-up boundary, inexact.
        return {2'b01, {sgn, 7'h0}};
      end
      quot    = sig >> drop;
      guard   = (drop > 0) ? sig[drop-1] : 1'b0;
      sticky  = (drop > 1) ? (((24'(sig) & ((24'h1 << (drop-1)) - 24'h1))) != 24'h0) : 1'b0;
      round_up = guard && (sticky || quot[0]);
      if (round_up) quot = quot + 24'h1;
      if (ex8 >= 1) begin
        // Normal-range candidate.  A rounding carry out of the significand
        // renormalises by one bit and bumps the exponent.
        if (quot[mbits+1]) begin
          quot = quot >> 1;
          ex8  = ex8 + 1;
        end
        if (ex8 > emax8)
          return {2'b01, {sgn, maxf7}};     // rounded over the top: saturate
        if (!e5m2 && (((ex8 << mbits) | (int'(quot) & ((1 << mbits) - 1))) >= 8'h7F))
          // E4M3 has no infinity: the all-ones exponent with a full mantissa is
          // the NaN encoding, so a value that rounds onto it must saturate to
          // max-finite instead - exactly what satfinite means there.
          return {2'b01, {sgn, maxf7}};
        return {1'b0, (guard | sticky), {sgn, 7'((ex8 << mbits) | (int'(quot) & ((1 << mbits) - 1)))}};
      end else begin
        // Subnormal result: the exponent field is zero and the value is
        // mantissa * quantum; a rounding carry past 2^mbits is the smallest
        // normal, whose exponent bit is exactly quot[mbits] - the folded
        // encode below places it correctly without a special case.
        return {1'b0, (guard | sticky), {sgn, 7'(int'(quot) & ((1 << (mbits+1)) - 1))}};
      end
    end
  endfunction

  // binary16 / bfloat16 -> binary32 expansion helpers for the quantize path.
  // Both are exact: binary16 renormalises subnormals, bfloat16 is a shift.
  function automatic logic [31:0] sxrv_f16_expand_f32(input logic [15:0] h);
    logic        sgn;
    logic [4:0]  e;
    logic [9:0]  m;
    logic [7:0]  exp;
    logic [22:0] man;
    int          msb;
    begin
      sgn = h[15];
      e   = h[14:10];
      m   = h[9:0];
      exp = 8'h0;
      man = 23'h0;
      if (e == 5'h1F) begin
        exp = 8'hFF;
        man = (m == 10'h0) ? 23'h0 : 23'h400000;
      end else if (e != 5'h00) begin
        exp = 8'(int'(e) + (127 - 15));
        man = {m, 13'h0};
      end else if (m != 10'h0) begin
        // Subnormal: normalise the 10-bit significand.
        msb = 0;
        for (int i = 0; i < 10; i++) if (m[i]) msb = i;
        exp = 8'(127 - 14 - (9 - msb) + (9 - 9));
        // value = m * 2^-24; leading bit at position msb: exponent = msb - 24,
        // rebased: biased exponent = 127 + msb - 24.
        exp = 8'(127 + msb - 24);
        man = 23'((23'(m) << (23 - msb)) & 23'h7FFFFF);
      end
      return {sgn, exp, man};
    end
  endfunction

  function automatic logic [31:0] sxrv_bf16_expand_f32(input logic [15:0] h);
    return {h, 16'h0};
  endfunction

endpackage

`endif
