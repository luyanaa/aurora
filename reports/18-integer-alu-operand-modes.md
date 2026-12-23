# 18 — The integer ALU's operand modes: `.vx`, `.vi`, and the layered lane control

**Status.** Implemented and measured. The lane now executes the `.vx` and `.vi` forms of the
integer group on the same datapath as the `.vv` form, and the four-bit flat operation
enumeration it used to carry has become a layered control structure. The implemented set is
`vadd`, `vsub`, `vrsub`, `vmin`, `vminu`, `vmax`, `vmaxu`, `vand`, `vor`, `vxor`, `vmv`,
`vsll`, `vsrl`, `vsra` in the formats the specification gives them, plus the multiply and
the floating-point group that were already there. Every other legal RVV encoding of those
formats still faults precisely at the unit, as before. Measured: the lane bench grows from
53 to 76 checks, the sequencer bench from 200 to 230, and the toolchain cross-check from 13
to 29 assembler-verified encodings.

**Question.** The lane had one flat four-bit enumeration, `lane_op_e`, that named the
operation to execute. It held eleven values — ten operations and a "none" — which is enough
for the operations that existed and not enough for the ones that would. The obvious way to
grow it is to keep adding enumeration values, and the obvious wall is that four bits is
four bits: the seventeenth operation would have to displace the sixteenth. The integer
group of RVV 1.0 alone is several times that (min/max in four signednesses, the widening
and narrowing groups, the compares, the carry group, the fixed-point group), and most of
them exist in three formats, which is a hundred encodings for two datapaths. **How does
the control structure get room for them without running out of bits, and how does the `.vx`
and `.vi` format reach the datapath without one ALU per format?**

---

## 18.1 What the flat enumeration actually cost

The old `lane_op_e` was not merely small. It conflated three different things that happen
to have independent lifetimes:

| what it conflated | examples |
| --- | --- |
| *which datapath* | an integer add, a floating-point multiply-add |
| *which operation inside that datapath* | add, subtract, and, or, xor |
| *where the second source comes from* | a vector register — the only possibility then |

The third is the one that made the enumeration impossible to extend. `.vv`, `.vx` and `.vi`
are **one operation in three modes**: `vadd.vv`, `vadd.vx` and `vadd.vi` compute the same
thing, and the only difference is where the second operand comes from. In a flat encoding
that difference costs one enumeration value per operation per format — three values for one
add — and the encoding space is spent before any of the harder operations arrive.

## 18.2 The layered control

`sxrv_pkg::lane_ctrl_t` replaces the enumeration:

```systemverilog
typedef struct packed {
  op_class_e op_class;   // which datapath: none, the integer ALU, the FP macro-cell
  alu_func_e func;       // which operation inside that datapath
  src_mode_e src_mode;   // where the second source comes from: a register, a scalar, an immediate
  logic      signed_op;  // the comparison is signed rather than unsigned
  logic      widening;   // the result is twice the element width
  logic      narrowing;  // the result is half the element width
  logic      saturating; // the result saturates instead of wrapping
  logic      rounding;   // the result rounds (the fixed-point group)
  logic      mask_dest;  // the result is a mask, not a vector of elements
} lane_ctrl_t;
```

Three layers do the work, and the remaining six fields are the modifiers the specification
attaches to an *operation* rather than to a format:

- `op_class` — two bits, and the answer to "which unit of the lane is this". `OC_NONE` is
  the answer "no datapath", which is what makes the VFU raise a precise fault instead of
  executing something.
- `func` — five bits, thirty-two operations per datapath. The integer ALU uses thirteen of
  them today (`AF_ADD` … `AF_MOVE`); the FP macro-cell uses four.
- `src_mode` — two bits, and the whole of the `.vv`/`.vx`/`.vi` distinction. A format now
  costs two bits of control and **no new datapath**: `.vx` replaces the vector source with
  a broadcast scalar and `.vi` replaces it with an immediate, and the ALU below does not
  know the difference.

The six modifier fields are carried and **not yet acted on**: an operation that sets one of
them is not decoded. They exist so that the groups that need them — the compares
(`mask_dest`), the widening and narrowing groups (`widening`, `narrowing`), the carry group
(`signed_op` plus a carry bit), the fixed-point group (`rounding`, `saturating`) — do not
each need a new enumeration value. The point of the structure is that adding one of those
groups is now a matter of decoding into fields that already exist.

The price is honest and stated: the control is 15 bits where the old enumeration was 4.
It is captured once per operation into a lane register, and the decode still runs
combinationally in the fault path — as it did before — and once more at the start, so the
cost is a 15-bit register per lane and nothing else.

## 18.3 The decode table, and what "implemented" means

`sxrv_pkg::sxrv_lane_ctrl(instr)` is the single place that says "the datapath implements
this". It is per **(funct3, funct6)**, because the funct6 space is not global: `vadd` and
`vfadd` are both `000000`, `vsll` and `vmul` are both `100101`, and the floating-point
group's scalar form (`vfadd.vf`) lives in the OPFVF format rather than beside its `.vv`
form.

A format an operation does not have is left undecoded, which is the correct answer rather
than a convenient one:

| operation | `.vv` | `.vx` | `.vi` |
| --- | --- | --- | --- |
| `vadd` | ✓ | ✓ | ✓ |
| `vsub` | ✓ | ✓ | — (does not exist in RVV) |
| `vrsub` | — (does not exist in RVV) | ✓ | ✓ |
| `vmin`, `vminu`, `vmax`, `vmaxu` | ✓ | — (does not exist in RVV) | — (does not exist in RVV) |
| `vand`, `vor`, `vxor` | ✓ | ✓ | ✓ |
| `vmv` | ✓ | ✓ | ✓ |
| `vsll`, `vsrl`, `vsra` | ✓ | ✓ | ✓ |

`vsub.vi` and `vrsub.vv` are not RVV instructions at all. Leaving them undecoded is what
makes them *illegal* rather than *unimplemented*, which is the distinction the machine owes
software: a program that assembles `vsub.vi` has a bug in the program, while a program
that assembles `vfdiv.vv` — legal RVV that this datapath does not have — gets a fault that
says the machine is missing a feature.

The masked forms (`vm = 0`) are still not decoded. A masked operation needs the mask
register, and executing the unmasked form of a masked instruction is a wrong answer rather
than a missing feature, so the whole masked space still faults precisely.

`sxrv_lane_supported(instr)` is the question the VFU asks (`op_supported`), and it is
`op_class != OC_NONE`. The lane asks the same question of its own start cycle, so a
dispatched operation that the lane cannot execute faults there rather than executing
nothing.

## 18.4 The three operand modes and their width rules

The `.vx` and `.vi` forms replace the vector source with **one value for the whole
vector**, and the width of that value is the element width. The three rules are:

- **`.vx` takes the low SEW bits of `x[rs1]`.** The scalar is *truncated*, not
  sign-extended: `x[rs1] = 0x1FF` at SEW 32 is `0xFF`, not `-1`. The specification's rule
  is "the low SEW bits of the scalar register", and a scalar that was sign-extended into
  the element would make `vadd.vx` disagree with `vadd.vv` on the same bit pattern.
- **`.vi` takes the 5-bit immediate of the rs1 field, sign-extended to SEW bits.** So 31
  is `-1` in `vadd.vi`.
- **A shift immediate is not the same kind of immediate.** The shift group takes a *uimm*:
  an unsigned 5-bit value, zero-extended. So 31 is 31 in `vsll.vi` and `-1` in `vadd.vi`,
  and 16 is 16 in `vsll.vi` and `-16` in `vadd.vi`. This is not a detail one can leave to
  the reader: a decoder that sign-extends the shift immediate turns every shift by more
  than fifteen into a shift by a different amount, and every result is wrong rather than
  absent. The lane therefore chooses the extension from the operation, not from the format
  (`imm_unsigned`, set for `AF_SLL`/`AF_SRL`/`AF_SRA`).

The operand *order* is RVV's and not C's: the result is `vs2 op vs1`, and `vrsub` is the
one exception, `vs1 - vs2`. The ALU has one subtraction and the order is the difference
between `vsub` and `vrsub`, so the two cannot share a function and must not share an
operand assignment.

The shift *amount* is masked to `lg2(SEW)` bits, as the specification requires: `vsll.vv`
with a shift amount of 64 at SEW 64 shifts by zero, because 64 masked to six bits is zero.
The `.vx` form takes the amount from the scalar's low bits, and the `.vi` form from the
immediate's, and in both cases the mask is applied to the amount and not to the data.

## 18.5 The integer ALU

The arithmetic leaves the lane into `rtl/sxrv/sxrv_int_alu.sv`, a module of 64-bit
arithmetic on one granule:

```systemverilog
module sxrv_int_alu (
    input  logic [63:0]        a_i,   // vs2
    input  logic [63:0]        b_i,   // vs1, or the broadcast scalar/immediate
    input  logic                sew32_i,
    input  sxrv_pkg::alu_func_e func_i,
    input  logic                signed_i,
    output logic [63:0]         result_o);
```

Two properties of this datapath are worth stating, because both are places where a
plausible-looking implementation is wrong:

- **The element width is a property of the operation, not of the storage.** A 64-bit
  granule holds one binary64 element, two binary32 elements, or eight binary8 ones. At
  SEW 32 the two halves are two *independent* elements: each has its own add, its own shift
  amount and its own comparison, and neither carries into the other. A 64-bit add over the
  granule would carry out of the low half into the high one, which is exactly the defect a
  packed datapath exists to avoid. The module therefore has two widths of function — a
  64-bit one and a 32-bit one — and the 32-bit path is not the 64-bit path with a mask.
- **The comparison functions are signed or unsigned on the same bit pattern**, so the
  signedness is an *input* (`signed_i`) rather than a second set of functions. `vmin` and
  `vminu` are the same function with one bit different, and that bit comes from the
  decode.

## 18.6 The plumbing: the scalar value, the freed port, and the false dependency

Three things had to be connected for the `.vx` form to work at all, and one thing had to be
disconnected.

**The scalar value.** The lane has no scalar register file, so a `.vx` instruction cannot
name `x[rs1]` and expect the lane to find it. The value is captured by the scalar core at
issue and travels with the instruction: `issue_rs1_i` → the queue entry → `disp_req_t.rs1`
→ the VFU's `rs1_q` → the lane's `scalar_i`. Nothing in the vector unit reads a scalar
register; the vector unit is handed a *value*, which is also the right boundary for a unit
that may later be driven by a different front end.

**The read port.** In the `.vx` and `.vi` formats the vs1 field does not name a vector
register, so the lane does not read one. `need_vs1` gates the collector's request for the
vs1 port, and the port is idle for the whole operation. The lane bench counts the requests
on that port and checks that a `.vx` operation makes none and a `.vv` operation makes some,
because an unused request is not free: it is a bank access that competes with the
operands the operation *does* need.

**The false dependency.** The queue's chainable RAW check compares the instruction's source
1 against the producers still in flight. For a `.vx` or `.vi` instruction the vs1 field is a
scalar register number or an immediate, so comparing it against a vector producer invents
a dependency on whichever vector register the number happens to name — a `.vx` add would
wait for an unrelated producer. `sxrv_src1_is_vreg(instr)` is the guard: the check is
skipped for the two formats whose vs1 is not a vector register. The decode zeroes `d.vs1`
in the same two formats, so the renamer looks up a defined register rather than a number
that means nothing.

## 18.7 What still faults, and why that is the right answer

The implemented set is a small fraction of RVV, and the rest of the legal encodings still
raise a precise fault at the unit, with the instruction word in `tval`. That is the
design's standing rule: **legal RVV that the datapath does not implement faults at the
unit; it is not reported as an illegal instruction at decode.** The distinction matters to
software — an illegal instruction says the program is wrong, while a fault on a legal
encoding says the machine is missing a feature — and it is the reason the decode table and
the implementation table are the same table.

One honest detail about that fault: the VFU reports it with the instruction word in `tval`
and with no cause of its own, so the cause that reaches software is the sequencer's
default, 13. The SFU, which does set a cause, reports 2. Making the VFU report 2 is a
one-line change; it is left alone here because the VFU's fault behaviour predates this
work, and it belongs with the first operation whose absence software actually trips over.

Not implemented, and each with the reason:

| group | why not yet |
| --- | --- |
| the masked forms (`vm = 0`) | need the mask register in the datapath; the machine has a mask unit for memory, not for arithmetic |
| the compare group (`vmseq` … `vmsltu`) | needs `mask_dest`: the result is a mask, not a vector of elements |
| the widening and narrowing groups | need `widening` / `narrowing`: a second element width in the datapath, and a granule that holds two of the outputs |
| the carry group (`vadc`, `vmadc`, `vsbc`, `vmsbc`) | need a carry bit through the ALU |
| the fixed-point group (`vsadd`, `vssra`, `vnclip`, …) | need `rounding` and `saturating`, and the `vxrm` / `vxsat` CSRs |
| SEW 8 and 16 | the granule is 64 bits and the lane splits it in two; eight or sixteen elements per granule is a different splitter |
| LMUL > 1 | the register file and the collector are one register wide |

For the AI and quantisation workloads the report series has in mind, the order is
`vnclip` (the fixed-point clip), `vssra` (the fixed-point shift) and `vsadd` (the saturating
add) first — each of them is one function and one modifier on the structure that now
exists, rather than a new enumeration value.

## 18.8 The measurements

| bench | before | after | what grew |
| --- | --- | --- | --- |
| `tb_sxrv_lane` | 53 | **76** | 23 checks: the immediate rules, the scalar rules, the operand order, the shift mask, the port that is not read, the signed/unsigned pair, the SEW-32 halves |
| `tb_sxrv_sequencer` | 200 | **230** | 30 checks: the decode of every new format, the formats that do not exist, the signedness of the comparisons, the source-is-not-a-register rule |
| `make tc-encodings` | 13 | **29** | 16 assembler-verified encodings: the `.vx` and `.vi` forms of the integer group (`vadd.vx`, `vadd.vi`, `vsub.vx`, `vrsub.vx`, `vrsub.vi`, `vand.vx`, `vsll.vi`), the compare forms (`vmin.vv`, `vminu.vv`, `vmax.vv`, `vmaxu.vv`), the moves (`vmv.v.v`, `vmv.v.x`, `vmv.v.i`) and the two remaining shifts (`vsrl.vi`, `vsra.vx`) |

The 23 lane checks are written as *rules* rather than as examples, so each one names the
property it pins:

- the immediate is added to `vs2`, not the other way round;
- the immediate is sign-extended (`31` is `-1`) in the arithmetic group;
- the immediate is **unsigned** in the shift group (`16` shifts by 16, `31` by 31), and the
  same `16` is `-16` in the arithmetic group — the pair is what makes the rule visible;
- `vrsub.vi` is `imm - vs2` and `vrsub.vx` is `scalar - vs2`;
- a shift amount of 64 at SEW 64 shifts by zero;
- a `.vx` operation never reads the vs1 register, and a `.vv` operation does;
- `vmin` is signed and `vminu` is unsigned on the same pair of patterns — `-1` against `1`,
  which separates the two without a second pair of values;
- at SEW 32 the two halves of a granule are two operations: the immediate reaches both,
  the scalar is truncated to 32 bits, and the shift moves each half on its own.

The 29 encodings are not our own invention: `verif/toolchain/rvv_encodings.S` is assembled
by clang's RISC-V assembler and `make tc-encodings` fails if a word it emits is not in the
decode table of the sequencer bench. That is how the `funct6` values in §18.3 were
obtained — from the assembler, not from a table in this repository, which is also how the
absence of `vsub.vi` and `vrsub.vv` was confirmed rather than assumed.

## 18.9 The three defects this work found

**The shift immediate was sign-extended.** The first implementation broadcast the
immediate with one rule for every operation, and the rule was the arithmetic one. Every
shift by more than fifteen was then a shift by a different amount — `vsll.vi` by 16 was a
shift by 48. The check that found it is the pair: the same immediate in an add and in a
shift, with the two expected values written out. The lane now chooses the extension from
the operation.

**The `vrsub` operand order was one mux away from being wrong.** `vrsub` is `vs1 - vs2`,
the opposite of every other operation in the group. A datapath that computes `vs2 - vs1`
and a control bit that means "reverse" has to be *right*, and the cheapest way to be wrong
is to implement the reverse inside the ALU and forget which operation asked. The ALU
therefore has one subtraction, and `AF_RSUB` is a distinct function that takes the operands
the other way round; the lane bench checks `vrsub.vx` and `vrsub.vi` against their own
values rather than against the `vsub` result.

**The `<=` comparison in an `always_comb` was a false positive in the driver check.** Not
in the datapath: in `scripts/check_drivers.py`, whose rule is "one sequential owner per
state register". The matcher cannot tell `q <= d` (an assignment) from `a <= b` (a
comparison) inside an expression, and the two look identical to it. The block kind
separates them: a `<=` in a clocked block is a flop, and a `<=` in a combinational block is
a comparison by construction. The rules that speak of a flop now read only the clocked
blocks, and two further defects of the same tool were fixed at the same time — a
single-statement `always` block swallowed the block after it, so two consecutive
single-statement blocks were read as one and a real double driver in the second was not
reported, and a file whose last block was a single statement made the tool read past the
end of the file and crash. The tool now finds four violations in a file written to contain
four and finds none in the forty-eight RTL modules.

## 18.10 The boundaries

- The scalar operand is the **value** of `x[rs1]`, captured at issue. A `.vx` instruction
  therefore costs a scalar read at issue, which the scalar core already does for the
  instruction's other operands; the vector unit adds no scalar read of its own.
- The lane has three collector read ports: vs1, vs2 and the accumulator. A `.vx` operation
  needs the vs2 port and leaves the vs1 port idle; the accumulator port is read only when
  the operation reads the old destination — a tail merge or a read-modify-write — exactly
  as for a `.vv` operation.
- Only `vm = 1` is implemented. A masked arithmetic instruction is legal RVV and still
  faults.
- The immediate is 5 bits. The specification's shift amount is a 6-bit unsigned value at
  SEW 64, of which the `.vi` form can only carry five, so a shift by 32 to 63 at SEW 64 is
  not reachable through `vsll.vi` — a property of the format, not of this implementation.
- The `.vx` scalar is truncated to SEW. At SEW 64 that is the whole register; at SEW 32 it
  is the low half.

## 18.11 What is next

1. **The compare group**, because `mask_dest` is the one modifier that changes where the
   result goes, and it is the group the mask unit would have to feed.
2. **The fixed-point group** (`vsadd`, `vssra`, `vnclip`) with the `vxrm` / `vxsat` CSRs,
   which the quantisation workloads need first.
3. **SEW 8 and 16**, which changes the granule splitter rather than the ALU.
4. **The masked forms**, which need the mask register in the lane's operand path and are
   the last thing that makes a `.vx`/`.vi` operation identical to its `.vv` sibling in
   every respect.
