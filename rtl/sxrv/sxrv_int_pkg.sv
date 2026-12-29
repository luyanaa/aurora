// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// The integer datapath's own vocabulary: what one lane executes, and the decode that
// says so.
//
// The machine's package (`sxrv_pkg`) holds the encoding map and the structures the vector
// sequencer and the CV-X-IF front end exchange. The integer datapath has a vocabulary of
// its own - which operation an instruction is, where its second source comes from, and
// the modifiers the specification attaches to an operation - and that vocabulary belongs
// with the leaves that implement it (`sxrv_int_alu`, `sxrv_int_adder`, `sxrv_int_shift`)
// rather than with the machine.
//
// The dependency runs one way: this package reads the encoding map from `sxrv_pkg`, and
// `sxrv_pkg` does not read this one. The machine's package therefore stays free of the
// integer group, and a unit that implements no vector arithmetic - the LSU, the mask unit,
// the sequencer's queue - does not have to know what a lane control is.
//
// The formal flow reads a generated shim of this package rather than the file itself:
// yosys cannot parse the machine package, and the ALU leaf needs exactly one thing from
// here - the `alu_func_e` type and its constants. `scripts/gen_alu_shim.py` takes them
// out of this file, so the proof cannot drift from what is built.

package sxrv_int_pkg;

  // The encoding map: the funct3 and funct6 constants and the opcode of the vector
  // group. The names are used unqualified below, which is why this is an import and not
  // a list of qualified references.
  import sxrv_pkg::*;

  // ---------------------------------------------------------------------------
  // Lane control: what one lane executes for a dispatched OP_VALU
  // ---------------------------------------------------------------------------
  // The control is layered rather than one flat enumeration, because the encoding space of a
  // flat enum is the encoding space of the *instruction set*, and the instruction set is
  // bigger than four bits. The layers are:
  //
  //   op_class   which datapath the operation needs: the integer ALU or the FP macro-cell
  //   func       which operation inside that datapath
  //   src_mode   where the second source operand comes from
  //
  // The three formats of the integer group - .vv, .vx and .vi - are one execution operation
  // in three modes, so a format costs two bits of control and no new datapath: .vx replaces
  // the vector source with a broadcast scalar and .vi replaces it with a sign-extended
  // immediate. That is the whole reason this is layered rather than a list of opcodes.
  //
  // The remaining fields are the modifiers the specification attaches to an *operation*
  // rather than to a format: signedness, widening, narrowing, saturation, rounding, and
  // whether the result is a mask rather than a vector of elements. They are carried here so
  // that the datapath has one place to read them from, and so that the groups that need
  // them - the compares, the carry group, the fixed-point group - do not each need a new
  // enumeration value. The fields are carried but not yet acted on: an operation that sets
  // one of them is not decoded.
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    OC_NONE = 2'd0,   // no datapath: the unit faults
    OC_INT  = 2'd1,   // the integer ALU
    OC_FP   = 2'd2    // the FP macro-cell
  } op_class_e;

  typedef enum logic [5:0] {
    AF_NONE = 6'd0,
    AF_ADD  = 6'd1,   // vd = vs2 + vs1
    AF_SUB  = 6'd2,   // vd = vs2 - vs1
    AF_RSUB = 6'd3,   // vd = vs1 - vs2
    AF_AND  = 6'd4,   // vd = vs2 & vs1
    AF_OR   = 6'd5,   // vd = vs2 | vs1
    AF_XOR  = 6'd6,   // vd = vs2 ^ vs1
    AF_SLL  = 6'd7,   // vd = vs2 << (vs1 & (SEW-1))
    AF_SRL  = 6'd8,   // vd = vs2 >> (vs1 & (SEW-1)), logical
    AF_SRA  = 6'd9,   // vd = vs2 >> (vs1 & (SEW-1)), arithmetic
    AF_MIN  = 6'd10,  // vd = min(vs2, vs1); signed when ctrl.signed_op
    AF_MAX  = 6'd11,  // vd = max(vs2, vs1); signed when ctrl.signed_op
    AF_MUL  = 6'd12,  // vd = vs2 * vs1 (the low half of the product)
    AF_MOVE = 6'd13,  // vd = vs1 (vmv.v.v / vmv.v.x / vmv.v.i)
    AF_FADD = 6'd14,  // IEEE-754 binary64
    AF_FSUB = 6'd15,
    AF_FMUL = 6'd16,
    AF_FFMA = 6'd17,  // vd = vs2 * vs1 + vd, one rounding
    // The compare group. These produce a mask - one bit per element - and not a vector of
    // elements, so the datapath carries them out of the ALU on the mask port. The six are
    // separate values rather than one value with a signedness bit, because the signedness
    // is part of the *operation* (vmslt against vmsltu) and not a modifier of it: the
    // specification attaches it to the opcode, and a decode that had to remember which
    // opcode it came from would be a decode with two sources of truth.
    AF_MSEQ  = 6'd18,  // vd[i] = (vs2[i] == vs1[i])
    AF_MSNE  = 6'd19,  // vd[i] = (vs2[i] != vs1[i])
    AF_MSLT  = 6'd20,  // vd[i] = (vs2[i] <  vs1[i]), signed
    AF_MSLTU = 6'd21,  // vd[i] = (vs2[i] <  vs1[i]), unsigned
    AF_MSLE  = 6'd22,  // vd[i] = (vs2[i] <= vs1[i]), signed
    AF_MSLEU = 6'd23,  // vd[i] = (vs2[i] <= vs1[i]), unsigned
    // Fixed-point and saturating groups (I3).
    AF_VSADDU = 6'd24, // saturating unsigned add
    AF_VSADD  = 6'd25, // saturating signed add
    AF_VSSUBU = 6'd26, // saturating unsigned subtract
    AF_VSSUB  = 6'd27, // saturating signed subtract
    AF_AADDU  = 6'd28, // unsigned averaging add: roundoff_unsigned(vs2 + vs1, 1)
    AF_AADD   = 6'd29, // signed averaging add: roundoff_signed(vs2 + vs1, 1)
    AF_ASUBU  = 6'd30, // unsigned averaging subtract
    AF_ASUB   = 6'd31, // signed averaging subtract
    AF_SSRL   = 6'd32, // scaling rounding shift right logical
    AF_SSRA   = 6'd33, // scaling rounding shift right arithmetic
    AF_SMUL   = 6'd34, // signed fractional multiply with rounding and saturation
    // Integer multiply/high/multiply-add groups (I4).
    AF_MULHU  = 6'd35, // unsigned multiply high
    AF_MULH   = 6'd36, // signed multiply high
    AF_MULHSU = 6'd37, // signed vs2 * unsigned vs1 high
    AF_MACC   = 6'd38, // +vs1*vs2 + vd
    AF_NMSAC  = 6'd39, // -vs1*vs2 + vd
    AF_MADD   = 6'd40, // +vs1*vd + vs2
    AF_NMSUB  = 6'd41, // -vs1*vd + vs2
    // Narrowing groups (executed by the cross-lane narrow engine).
    AF_NSRL   = 6'd42, // vnsrl: (2*SEW unsigned) >> uimm
    AF_NSRA   = 6'd43, // vnsra: (2*SEW signed) >>> uimm
    AF_NCLIPU = 6'd44, // vnclipu: roundoff_unsigned + unsigned clip
    AF_NCLIP  = 6'd45, // vnclip: roundoff_signed + signed clip
    // Integer divide/remainder group (I5b).
    AF_VDIVU  = 6'd46, // vdivu: unsigned quotient
    AF_VDIV   = 6'd47, // vdiv: signed quotient, truncates toward zero
    AF_VREMU  = 6'd48, // vremu: unsigned remainder
    AF_VREM   = 6'd49  // vrem: signed remainder, dividend sign
  } alu_func_e;

  typedef enum logic [1:0] {
    SM_VV = 2'd0,   // vs1 is a vector register
    SM_VX = 2'd1,   // vs1 is x[rs1], truncated to SEW bits
    SM_VI = 2'd2    // vs1 is the 5-bit immediate, sign-extended to SEW bits
  } src_mode_e;

  typedef struct packed {
    op_class_e op_class;
    alu_func_e func;
    src_mode_e src_mode;
    logic      signed_op;    // the comparison is signed rather than unsigned
    logic      widening;     // the result is twice the element width
    logic      narrowing;     // the result is half the element width
    logic      saturating;    // the result saturates instead of wrapping
    logic      rounding;      // the result rounds (the fixed-point group)
    logic      mask_dest;     // the result is a mask, not a vector of elements
    logic      masked;        // vm = 0: the operation is predicated by v0
  } lane_ctrl_t;

  // The compare group, as a decode step.
  //
  // The six members share one question - is this funct6 a comparison, and which one? - and
  // the question is asked in three formats, so it is asked once here. The answer is the
  // operation, and AF_NONE means the funct6 is not a comparison at all.
  //
  // The *format* decides which members exist. The architecture gives every member a .vx
  // form, and gives a .vi form to vmseq, vmsne, vmsleu and vmsle only: the immediate forms
  // of vmslt and vmsltu are not encodings, because the assembler builds them out of vmsle
  // and vmsleu with the immediate reduced by one. The two OPIVI encodings that would carry
  // them are left undecoded, which makes them illegal instructions rather than wrong
  // answers.
  function automatic alu_func_e sxrv_cmp_func(input logic [5:0] f6);
    case (f6)
      F6_VMSEQ:  sxrv_cmp_func = AF_MSEQ;
      F6_VMSNE:  sxrv_cmp_func = AF_MSNE;
      F6_VMSLT:  sxrv_cmp_func = AF_MSLT;
      F6_VMSLTU: sxrv_cmp_func = AF_MSLTU;
      F6_VMSLE:  sxrv_cmp_func = AF_MSLE;
      F6_VMSLEU: sxrv_cmp_func = AF_MSLEU;
      default:   sxrv_cmp_func = AF_NONE;
    endcase
  endfunction

  // The decode: one place that says "the datapath implements this".
  //
  // The table is per (funct3, funct6), because the funct6 space is not global: vadd and
  // vfadd are both 000000, vsll and vmul are both 100101, and the floating-point group's
  // scalar form (vfadd.vf) lives in the OPFVF format rather than beside its .vv form.
  // A format that a
  // given operation does not have - vmin and vmax have no .vx or .vi form, vsub has no
  // .vi form, vrsub has no .vv form - is left undecoded, which is the correct answer: the
  // encoding is not RVV, and the instruction is illegal rather than unimplemented.
  //
  // The masked forms (vm = 0) are a real operation now: the lane's element policy takes the
  // per-granule predicates from v0 and applies the mask-undisturbed/agnostic policy together
  // with the tail policy.  `masked` tells the lane (and the VFU's mask prefetch) that the
  // instruction carries a mask; the predicate bits themselves arrive on the lane's mask port.
  // The narrowing group's funct6 mapping, shared by the three source forms.
  function automatic lane_ctrl_t sxrv_narrow_ctrl(input logic [5:0] f6,
                                                  input logic [31:0] instr,
                                                  input src_mode_e src_mode);
    lane_ctrl_t c;
    begin
      c = '0;
      c.op_class = OC_INT;
      c.src_mode = src_mode;
      c.narrowing = 1'b1;
      case (f6)
        F6_VNSRL:   c.func = AF_NSRL;
        F6_VNSRA:   begin c.func = AF_NSRA; c.signed_op = 1'b1; end
        F6_VNCLIPU: begin c.func = AF_NCLIPU; c.rounding = 1'b1; c.saturating = 1'b1; end
        F6_VNCLIP:  begin c.func = AF_NCLIP; c.rounding = 1'b1; c.saturating = 1'b1;
                          c.signed_op = 1'b1; end
        default: begin c.op_class = OC_NONE; c.func = AF_NONE; c.narrowing = 1'b0; end
      endcase
      c.masked = !instr[25];
      sxrv_narrow_ctrl = c;
    end
  endfunction

  function automatic lane_ctrl_t sxrv_lane_ctrl(input logic [31:0] instr);
    lane_ctrl_t c;
    logic [2:0] f3;
    logic [5:0] f6;
    begin
      c            = '0;
      c.op_class   = OC_NONE;
      c.func       = AF_NONE;
      c.src_mode   = SM_VV;
      f3           = instr[14:12];
      f6           = instr[31:26];
      if (instr[6:0] != OPC_OP_V) return c;
      c.masked     = !instr[25];
      // Widening integer arithmetic (2*SEW destination group) is executed by the VFU
      // widening engine; the lane decoder only has to classify it as integer supported
      // so the VFU can recognise and dispatch it.
      if (sxrv_is_widening(instr)) begin
        c.op_class = OC_INT;
        c.widening = 1'b1;
        c.src_mode = (f3 == F3_OPMVX) ? SM_VX : SM_VV;
        sxrv_lane_ctrl = c;
        return c;
      end
      case (f3)
        // -------------------------------------------------- integer, vector-vector
        F3_OPIVV: begin
          case (f6)
            F6_VADD:  c.func = AF_ADD;
            F6_VSUB:  c.func = AF_SUB;
            F6_VMINU: begin c.func = AF_MIN; c.signed_op = 1'b0; end
            F6_VMIN:  begin c.func = AF_MIN; c.signed_op = 1'b1; end
            F6_VMAXU: begin c.func = AF_MAX; c.signed_op = 1'b0; end
            F6_VMAX:  begin c.func = AF_MAX; c.signed_op = 1'b1; end
            F6_VAND:  c.func = AF_AND;
            F6_VOR:   c.func = AF_OR;
            F6_VXOR:  c.func = AF_XOR;
            F6_VMV:   c.func = AF_MOVE;
            F6_VSLL:  c.func = AF_SLL;
            F6_VSRL:  c.func = AF_SRL;
            F6_VSRA:  c.func = AF_SRA;
            F6_VSADDU: begin c.func = AF_VSADDU; c.saturating = 1'b1; end
            F6_VSADD:  begin c.func = AF_VSADD;  c.signed_op = 1'b1; c.saturating = 1'b1; end
            F6_VSSUBU: begin c.func = AF_VSSUBU; c.saturating = 1'b1; end
            F6_VSSUB:  begin c.func = AF_VSSUB;  c.signed_op = 1'b1; c.saturating = 1'b1; end
            F6_VSSRL:  begin c.func = AF_SSRL; c.rounding = 1'b1; end
            F6_VSSRA:  begin c.func = AF_SSRA; c.rounding = 1'b1; c.signed_op = 1'b1; end
            F6_VSMUL:  begin c.func = AF_SMUL; c.signed_op = 1'b1;
                             c.rounding = 1'b1; c.saturating = 1'b1; end
            F6_VNSRL, F6_VNSRA, F6_VNCLIPU, F6_VNCLIP:
                       c = sxrv_narrow_ctrl(f6, instr, SM_VV);
            // The compare group. The destination is a mask, not a vector of elements, and
            // the datapath has to be told so: the mask's layout is the packed one, and the
            // result leaves the ALU on the mask port rather than the result port.
            F6_VMSEQ, F6_VMSNE, F6_VMSLT, F6_VMSLTU, F6_VMSLE, F6_VMSLEU: begin
              c.func      = sxrv_cmp_func(f6);
              c.mask_dest = 1'b1;
            end
            default: ;
          endcase
        end
        // -------------------------------------------------- integer, vector-scalar
        F3_OPIVX: begin
          c.src_mode = SM_VX;
          case (f6)
            F6_VADD:  c.func = AF_ADD;
            F6_VSUB:  c.func = AF_SUB;
            F6_VRSUB: c.func = AF_RSUB;
            F6_VAND:  c.func = AF_AND;
            F6_VOR:   c.func = AF_OR;
            F6_VXOR:  c.func = AF_XOR;
            F6_VMV:   c.func = AF_MOVE;
            F6_VSLL:  c.func = AF_SLL;
            F6_VSRL:  c.func = AF_SRL;
            F6_VSRA:  c.func = AF_SRA;
            F6_VSADDU: begin c.func = AF_VSADDU; c.saturating = 1'b1; end
            F6_VSADD:  begin c.func = AF_VSADD;  c.signed_op = 1'b1; c.saturating = 1'b1; end
            F6_VSSUBU: begin c.func = AF_VSSUBU; c.saturating = 1'b1; end
            F6_VSSUB:  begin c.func = AF_VSSUB;  c.signed_op = 1'b1; c.saturating = 1'b1; end
            F6_VSSRL:  begin c.func = AF_SSRL; c.rounding = 1'b1; end
            F6_VSSRA:  begin c.func = AF_SSRA; c.rounding = 1'b1; c.signed_op = 1'b1; end
            F6_VSMUL:  begin c.func = AF_SMUL; c.signed_op = 1'b1;
                             c.rounding = 1'b1; c.saturating = 1'b1; end
            F6_VNSRL, F6_VNSRA, F6_VNCLIPU, F6_VNCLIP:
                       c = sxrv_narrow_ctrl(f6, instr, SM_VX);
            // The compare group has a .vx form for every one of its six members: the
            // comparison is against the low SEW bits of x[rs1], which the lane broadcasts
            // into every element. The destination is still a mask.
            F6_VMSEQ, F6_VMSNE, F6_VMSLT, F6_VMSLTU, F6_VMSLE, F6_VMSLEU: begin
              c.func      = sxrv_cmp_func(f6);
              c.mask_dest = 1'b1;
            end
            default: ;
          endcase
        end
        // -------------------------------------------------- integer, vector-immediate
        F3_OPIVI: begin
          c.src_mode = SM_VI;
          case (f6)
            F6_VADD:  c.func = AF_ADD;
            F6_VRSUB: c.func = AF_RSUB;
            F6_VAND:  c.func = AF_AND;
            F6_VOR:   c.func = AF_OR;
            F6_VXOR:  c.func = AF_XOR;
            F6_VMV:   c.func = AF_MOVE;
            F6_VSLL:  c.func = AF_SLL;
            F6_VSRL:  c.func = AF_SRL;
            F6_VSRA:  c.func = AF_SRA;
            F6_VSADDU: begin c.func = AF_VSADDU; c.saturating = 1'b1; end
            F6_VSADD:  begin c.func = AF_VSADD;  c.signed_op = 1'b1; c.saturating = 1'b1; end
            F6_VSSRL:  begin c.func = AF_SSRL; c.rounding = 1'b1; end
            F6_VSSRA:  begin c.func = AF_SSRA; c.rounding = 1'b1; c.signed_op = 1'b1; end
            F6_VNSRL, F6_VNSRA, F6_VNCLIPU, F6_VNCLIP:
                       c = sxrv_narrow_ctrl(f6, instr, SM_VI);
            // The compare group has a .vi form for four of its six members: vmseq, vmsne,
            // vmsleu and vmsle. The immediate is the signed five-bit one the specification
            // gives every vector immediate, and vmsleu.vi reads it as an unsigned value -
            // which is how the form reaches the range 2^SEW-16 to 2^SEW-1.
            F6_VMSEQ, F6_VMSNE, F6_VMSLE, F6_VMSLEU: begin
              c.func      = sxrv_cmp_func(f6);
              c.mask_dest = 1'b1;
            end
            default: ;
          endcase
        end
        // -------------------------------------------------- integer multiply / fixed group
        F3_OPMVV: begin
          case (f6)
            F6_VMUL:   c.func = AF_MUL;
            F6_VMULHU: c.func = AF_MULHU;
            F6_VMULH:  c.func = AF_MULH;
            F6_VMULHSU: c.func = AF_MULHSU;
            F6_VMACC:  c.func = AF_MACC;
            F6_VNMSAC: c.func = AF_NMSAC;
            F6_VMADD:  c.func = AF_MADD;
            F6_VNMSUB: c.func = AF_NMSUB;
            F6_VAADDU: c.func = AF_AADDU;
            F6_VAADD:  begin c.func = AF_AADD; c.signed_op = 1'b1; end
            F6_VASUBU: c.func = AF_ASUBU;
            F6_VASUB:  begin c.func = AF_ASUB; c.signed_op = 1'b1; end
            F6_VDIVU:  c.func = AF_VDIVU;
            F6_VDIV:   begin c.func = AF_VDIV;  c.signed_op = 1'b1; end
            F6_VREMU:  c.func = AF_VREMU;
            F6_VREM:   begin c.func = AF_VREM;  c.signed_op = 1'b1; end
            default: ;
          endcase
        end
        // -------------------------------------------------- integer multiply/fixed vector-scalar
        F3_OPMVX: begin
          c.src_mode = SM_VX;
          case (f6)
            F6_VMUL:   c.func = AF_MUL;
            F6_VMULHU: c.func = AF_MULHU;
            F6_VMULH:  c.func = AF_MULH;
            F6_VMULHSU: c.func = AF_MULHSU;
            F6_VMACC:  c.func = AF_MACC;
            F6_VNMSAC: c.func = AF_NMSAC;
            F6_VMADD:  c.func = AF_MADD;
            F6_VNMSUB: c.func = AF_NMSUB;
            F6_VAADDU: c.func = AF_AADDU;
            F6_VAADD:  begin c.func = AF_AADD; c.signed_op = 1'b1; end
            F6_VASUBU: c.func = AF_ASUBU;
            F6_VASUB:  begin c.func = AF_ASUB; c.signed_op = 1'b1; end
            F6_VDIVU:  c.func = AF_VDIVU;
            F6_VDIV:   begin c.func = AF_VDIV;  c.signed_op = 1'b1; end
            F6_VREMU:  c.func = AF_VREMU;
            F6_VREM:   begin c.func = AF_VREM;  c.signed_op = 1'b1; end
            default: ;
          endcase
        end
        // -------------------------------------------------- floating point
        F3_OPFVV: begin
          case (f6)
            F6_VFADD:  c.func = AF_FADD;
            F6_VFSUB:  c.func = AF_FSUB;
            F6_VFMUL:  c.func = AF_FMUL;
            F6_VFMACC: c.func = AF_FFMA;
            default: ;
          endcase
        end
        default: ;
      endcase
      // The class follows the format, and an operation that decoded to nothing has no class.
      case (f3)
        F3_OPFVV:                     c.op_class = OC_FP;
        F3_OPIVV, F3_OPIVX, F3_OPIVI,
        F3_OPMVV, F3_OPMVX:           c.op_class = OC_INT;
        default: ;
      endcase
      if (c.func == AF_NONE) c.op_class = OC_NONE;
      sxrv_lane_ctrl = c;
    end
  endfunction

  // Does the datapath implement this instruction?
  //
  // Masked integer arithmetic and masked comparisons execute; masked floating-point is legal RVV
  // but has no masked datapath yet, so it is not supported and the VFU faults it precisely rather
  // than running it unmasked.
  function automatic logic sxrv_lane_supported(input logic [31:0] instr);
    automatic lane_ctrl_t c;
    c = sxrv_lane_ctrl(instr);
    if (c.op_class == OC_NONE) return 1'b0;
    if (c.masked && (c.op_class == OC_FP)) return 1'b0;
    // RVV reserves a masked non-mask-destination instruction whose destination is
    // v0: v0 carries the mask being read, so writing it would corrupt the predicate
    // mid-operation.  Mask-destination compares writing v0 remain legal.
    if (c.masked && !c.mask_dest && (instr[11:7] == 5'd0)) return 1'b0;
    if (c.widening) return sxrv_widening_group_ok(instr);
    if (c.narrowing && !sxrv_narrow_group_ok(instr)) return 1'b0;
    return 1'b1;
  endfunction

  function automatic logic sxrv_lane_is_fp(input lane_ctrl_t c);
    return (c.op_class == OC_FP);
  endfunction

  // Does the instruction's vs1 field name a vector register?
  //
  // In the .vx and .vi formats it does not: it is a scalar register number or a 5-bit
  // immediate. The lane does not read that field from the register file, so the queue must
  // not invent a dependency on whichever vector register the number happens to name - a
  // false RAW that would make a .vx add wait for an unrelated producer.
  function automatic logic sxrv_src1_is_vreg(input logic [31:0] instr);
    if (instr[6:0] != OPC_OP_V) return 1'b1;
    return !((instr[14:12] == F3_OPIVX) || (instr[14:12] == F3_OPIVI) ||
             (instr[14:12] == F3_OPMVX));
  endfunction

endpackage
