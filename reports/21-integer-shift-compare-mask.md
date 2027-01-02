# 21 — The shift, the comparison and the mask destination

*Milestone I2: the partitioned shifter in the lane, the compare-to-mask group, and the
mask destination — the register whose layout is not the layout of the elements it was
computed from.*

## 21.1 What this milestone is

Milestone I1 put the add, the subtract and the logic into the lane and left three groups
on the table: the shift, the comparison and the mask destination. This milestone puts all
three in.

| group | forms | where it happens |
| --- | --- | --- |
| `vsll`, `vsrl`, `vsra` | `.vv`, `.vx`, `.vi` | the shifter leaf `sxrv_int_shift`, inside the ALU leaf |
| `vmseq`, `vmsne`, `vmslt`, `vmsltu`, `vmsle`, `vmsleu` | `.vv`, `.vx`, `.vi` (four of the six have a `.vi`) | the adder's per-element flags, inside the ALU leaf |
| the mask destination | — | the lane assembles the predicates into bytes, the VFU collects them, lane 0 writes them |

Two things in this milestone are not "an operation in the ALU", and they are the reason it
is more than a decode table:

- **The shift amount is not another element.** It is a number, masked to `log2(SEW)` bits,
  and in the `.vi` form it is *unsigned* while every other vector immediate in the machine
  is signed. A shift by the wrong amount is a number, not a fault, so nothing about a wrong
  answer announces itself.
- **The comparison's result is not a vector.** It is one bit per element, packed, and the
  specification puts every bit of it in **lane 0's slice** of the destination register -
  while the elements it was computed from are spread over all of them. The result
  therefore crosses the lanes, and that crossing is the machine's own new question.

## 21.2 The shifter is a leaf, and its flags have no consumer yet

The shift group is the first group whose structure is not the adder's, so it became a leaf
of its own: `sxrv_int_shift.sv`. It is instantiated inside `sxrv_int_alu`, and the lane's
instantiation of the ALU did not change - the same arrangement as the adder in I1, for the
same reason: the *choice* between structures belongs to the operation, and the operation
is known at decode.

The leaf computes, per element, the result and three flags:

- the **guard** bit, the bit just below the result's LSB;
- the **sticky** bit, the OR of everything below the guard;
- the **retained LSB**, the result's LSB before any rounding.

All three exist for the fixed-point group, which comes next: `vssra`, `vsrn`, `vssrl` and
the narrowing shifts round on the guard and the sticky, and the retained LSB is what the
rounding increment acts on. Nothing consumes them in this milestone, so they are folded
into the ALU leaf's documented sink (`unused_flags`) rather than left as open ports - the
same treatment the adder's four unused flags got in I1 (§20.6).

The leaf's function returns a **packed** vector, `{guard, sticky, retained_lsb, result}`,
rather than a structure. That is not a style choice: the formal flow reads this file
through the yosys front end, and yosys does not give a struct returned from a function a
driver for its fields. The leaf's own bench and the machine are indifferent; the tool is
not.

The amount is masked to `log2(SEW)` bits, as the specification requires: `vsll.vv` with an
amount of 64 at SEW 64 shifts by zero. The amount comes from the corresponding element of
`vs1`, so a `.vv` shift has a *different* amount in every element, and the leaf's per-element
structure is what makes that natural.

The `.vi` immediate of the shift group is the **unsigned** five-bit one the specification
calls `uimm`, so 31 is 31 and not -1. This is the one place in the integer group where the
immediate's sign matters, and the lane already had the distinction from I1: `imm_unsigned`
in `sxrv_lane.sv` is true for exactly the three shift operations, and the arithmetic and
bitwise forms keep the signed immediate. The mask is applied inside the ALU, so the lane
does not pre-mask the amount and the immediate field keeps its architectural width.

## 21.3 The comparison is the adder's flags

The comparison group needs no hardware of its own. The adder already produces six
per-element flags, and four of them answer the group's six questions:

| operation | flag |
| --- | --- |
| `vmseq` | `equal` |
| `vmsne` | `not equal` |
| `vmslt` | `less_signed` |
| `vmsltu` | `less_unsigned` |
| `vmsle` | `less_signed or equal` |
| `vmsleu` | `less_unsigned or equal` |

This is the same argument as min/max in I1: the adder had already built the comparison, and
a second copy of it in the ALU would be a second copy of hardware that was already there.

The result leaves the ALU on a **separate port** (`mask_o`, one bit per element slot)
rather than on the result port, because it is not a vector of elements. `result_o` is zero
for the whole group, so a lane that merged the two would merge a zero.

The qualifier `slot_valid` travels with the mask. At SEW 64 a granule holds one element
and the other seven slots are not elements at all; at SEW 8 it holds eight. Without the
qualifier, "this slot holds an element that is not equal" and "this slot holds no element"
would be the same bit, and the mask would claim eight predicates where there is one. The
qualifier is a wire - the number of elements in a granule is `1 << epg` - and it is what
makes the mask's byte count come out right at every width.

### The funct6 trap

The specification numbers the group

```
vmseq  0x18      vmsltu 0x1A      vmsleu 0x1C
vmsne  0x19      vmslt  0x1B      vmsle  0x1D
```

and the *unsigned* member of each pair comes first - the opposite of the order the names
read in. Our first table had `vmslt` and `vmsltu` the other way round, and it had
`vmsle`/`vmsleu` the other way round as well. The symptom would have been a comparison
that answered the wrong question for four of the six members, which no unit bench can
see: the lane, the ALU and the formal proof would all have agreed with each other.

Two things caught it. The first is that the group was named **member by member** rather
than as a range, which turned a swap of two constants into a visible list. The second is
the toolchain: `verif/toolchain/rvv_encodings.S` is assembled with clang's RISC-V
assembler and every word it emits must appear in the sequencer bench's decode table, so
the table cannot be our own invention. The assembler's words are the ones above, and the
table now matches them.

## 21.4 The three forms of the comparison

The group asks *"vs2 against vs1"*, which is the architecture's order, and the other two
forms replace the vs1 side with something that is not a vector:

| form | the second operand |
| --- | --- |
| `.vv` | the element of `vs1` |
| `.vx` | the low SEW bits of `x[rs1]`, broadcast into every element |
| `.vi` | the sign-extended five-bit immediate, broadcast into every element |

The `.vx` and `.vi` forms need nothing new in the datapath. The lane already broadcasts a
scalar or an immediate into every slot of the granule for the arithmetic group (§20.2 of
report 18), and the comparison reads that broadcast as its second operand exactly as the
add does. What they need is a decode, and the decode is where the two forms differ in one
respect worth stating:

**The immediate forms are not the same six.** The architecture gives every member a `.vx`
form, and gives a `.vi` form to `vmseq`, `vmsne`, `vmsleu` and `vmsle` only. The immediate
forms of `vmslt` and `vmsltu` are *not encodings*: the assembler builds them out of
`vmsle` and `vmsleu` with the immediate reduced by one, because a five-bit immediate
cannot say "strictly less than" on its own. The two OPIVI encodings that would carry them
are therefore left undecoded, and an instruction the datapath cannot execute is an
illegal instruction rather than a wrong answer.

**The immediate is always sign-extended.** The specification's five-bit vector immediates
are signed, so 31 is -1 in every form. `vmsleu.vi` reads those same bits as an unsigned
value, which is how the form reaches the range `2^SEW-16` to `2^SEW-1`: an immediate of
-1 is the unsigned value `2^SEW-1`, and `vmsleu.vi` against it is true for every element.
Both readings of the field are in the bench.

## 21.5 The mask destination: a cross-lane question

The specification's rule is short: *"the mask bit for element i is located in bit i of the
mask register, independent of SEW or LMUL"*. Two consequences follow, and together they
are the whole problem.

The first is that the mask's **size** is not the size of a vector register of elements. A
mask is `VLMAX` bits - 128 bits at SEW 64 in the simulation's four-lane machine - and it
is a *bit vector*, so at SEW 8 the same register holds eight times as many predicates.

The second is that the mask's **place** is lane 0's slice, entirely, while the elements
the predicates came from are spread over all the lanes. So the comparison is computed in
parallel and the result is gathered in one place.

The machine's geometry makes the gather cheap, and this is the one place where the
geometry of I0 pays for itself directly. Each lane holds `ELEMS` granules of `2^epg`
elements, so a lane's element count is `ELEMS * epg`, and a byte of mask is eight
predicates - so a lane's share of the mask is `ELEMS * epg / 8` **bytes**, and every
byte belongs to exactly one lane. The mapping is arithmetic:

```
lane L's byte j  =  the mask's byte (bytes per lane) * L + j
```

and it holds at every width, because `epg` is a power of two and `ELEMS` is a multiple of
eight.

**Option C** is the arrangement the machine uses: each lane assembles its own predicates
into bytes, the VFU collects the bytes into a buffer indexed by their place in the mask,
and lane 0 writes the mask into its own slice through the write port it already has. The
alternatives were a new VRF port per lane (the register file's write bandwidth is the
scarce resource in this design), a second write port on lane 0, and a new crossbar between
the lanes. Option C needs none of them: the register file is unchanged, the backend is
unchanged, and the fill protocol is unchanged.

The write itself is a granule at a time. The mask is `VLMAX` bits, so it is four granules
of lane 0's slice at SEW 64, eight at SEW 32, sixteen at SEW 16 and thirty-two at SEW 8,
and a granule is written when all eight of its bytes are in the buffer. A granule whose
bytes are not all there is not written at all: a partial granule would leave the mask
with holes, and a hole is a bit of the mask that says nothing about any element.

Two details of the handshake are worth recording, because both were defects first:

- The lane's write address is driven by the **request**, not by the fire. Driving it from
  the fire is a combinational loop: the fire depends on the write port being ready, and
  the port's ready depends on the address.
- The lane's "I took it" pulse is a **combinational** signal rather than a registered
  ready, because the lane's write port has no back-pressure of its own on this path: the
  VFU offers the granule and the lane takes it.

**The tail is tail-agnostic.** The specification makes a mask destination's tail agnostic
whatever `vta` says, because a mask is not a vector of elements and there is no old tail
to preserve: the mask's bits past the end of the vector are simply not written. The
machine therefore *computes* the tail rather than merging it, and `sxrv_reads_vd` returns
false for a mask destination - reading it would be a false dependency on a producer whose
value the instruction cannot use.

**The narrow widths are open (P0).** At I2 the mask buffer held eight bytes per lane,
enough for SEW 64 and SEW 32, and `op_supported` refused SEW 16 and SEW 8 with a precise
illegal-instruction fault. The P0 rework sizes the buffer to `ELEMS` bytes per lane - the
SEW-8 count, thirty-two bytes - and widens the granule counter to `N_LANES*ELEMS/8`
granules, and removes the gate. All four widths reach the mask path: the lane's byte
assembler already handled `epg` 1, 2, 4 and 8 and the lane's write address already fit
`ELEMS` granules. `tb_sxrv_core` T46 checks the full packed mask at SEW 16 (64 bytes,
eight granules) and SEW 8 (128 bytes, sixteen granules) for all six comparisons against
the bench's own predicates, in addition to T42's SEW-64 check.

## 21.6 The shifter's depth, and the sticky bit

The shifter's sticky flag is the OR of the bits below the guard. The obvious
implementation accumulates it - one OR per bit position, in a chain - and the chain is
64 levels of logic deep at SEW 64, which makes the *flag* the deepest path in the leaf by
a factor of five over the shift itself.

The masked form computes the same value with one variable shift and one reduction:

```
sticky = |(x & ((1 << (s-1)) - 1))
```

and the leaf's depth becomes the depth of the shift rather than the depth of the bit count.
The measurement, with the same flow (`ppa/flows/int_alu_area.py`, yosys, generic gates,
one 64-bit granule):

| the shifter leaf | accumulating sticky | masked sticky |
| --- | --- | --- |
| SEW 8 | 4694 cells, 182 levels | 7694 cells, 51 levels |
| SEW 16 | 3422 cells, 184 levels | 4858 cells, 51 levels |
| SEW 32 | 4016 cells, 280 levels | 3494 cells, 53 levels |
| SEW 64 | 3202 cells, 282 levels | 2876 cells, 53 levels |
| the generic leaf | 62 180 cells, 676 levels | 58 564 cells, 382 levels |

At the two widths the machine accepts today the masked form is both **smaller** and five
times **shallower** - the accumulating form's cells are not free, because the chain's
input is a variable-width mask as well. At the two widths the machine does not accept yet
it is 30 to 60 % larger, and shallower by three times; those are the widths the mask
buffer and the fixed-point group will care about, and the trade is recorded rather than
hidden.

The generic leaf is the one the lane instantiates, and it fell from 62 180 cells and 676
levels to 58 564 cells and 382 levels.

**S0: the static element layout.** The masked sticky was not the shifter's only layout
cost. The leaf extracted each element with `a_i >> (k*w)` for a runtime width `w` and
repacked the result with `<< (k*W)`, so the synthesis built runtime extraction and
repacking around every one of the eight slots. That made the generic leaf 58 564 cells and
382 levels even though the width-fixed slices were 51-53 levels each. The rework builds
four fixed-width slices `sxrv_int_shift_w` (W = 8, 16, 32 and 64), each with constant
part-selects, constant masks and compile-time element count 64/W, and muxes the four
results by `elem_bits_i`. The synthesis flow flattens the width-fixed wrapper so the
constant width still reaches the slice and the other three slices fold away; the generic
rows keep all four. Measured with the same flow:

| the shifter leaf after S0 | cells per granule | logic levels |
| --- | --- | --- |
| SEW 8 | 2 674 | 36 |
| SEW 16 | 2 810 | 41 |
| SEW 32 | 2 936 | 48 |
| SEW 64 | 3 128 | 53 |
| the generic leaf | 10 920 | 54 |

The generic leaf fell from 58 564 cells and 382 levels to **10 920 cells and 54 levels**
(5.4× fewer cells, 7× shallower). The formal proof `fv_int_alu.sv` still proves the ALU
equal to the independent per-element reference for every input, all functions and all four
widths, and `tb_sxrv_int_shift.sv` still passes its 258 checks.

**S1: the shared six-stage barrel shifter.** The static slices removed the runtime-layout
bloat but left four width-specific barrel shifters in the width-generic leaf. S1 replaces
them with one six-stage barrel shifter over the granule whose per-stage control bits are
broadcast per element and whose boundary masks keep every element inside its own range.
The same stages collect the discarded bits: the stage adjacent to the surviving range is
the guard candidate, and every other discarded bit (plus an earlier stage's guard once a
later stage shifts further) accumulates into sticky. The rounding increment is then added
inside each element's own width so no carry crosses an edge. Measured with the same flow:

| the shifter leaf after S1 | cells per granule | logic levels |
| --- | --- | --- |
| SEW 8 | 1 518 | 28 |
| SEW 16 | 1 786 | 34 |
| SEW 32 | 2 068 | 40 |
| SEW 64 | 2 363 | 46 |
| the generic leaf | 6 145 | 66 |

Each fixed-width slice is 24-43 % smaller and 7-8 levels shallower than S0's (SEW 64:
3 128/53 -> 2 363/46), and the generic shrinks from 10 920 cells/54 levels to **6 145 / 66**
- 44 % fewer cells, at the cost of 12 more levels because the shared stage controls and the
sticky collection remain dynamic across all four widths. The formal proof and the 258-check
shifter bench still pass.

## 21.7 The area

Measured by `ppa/flows/int_alu_area.py` (yosys, generic gates, one 64-bit granule; the
lane has one ALU instance on its 64-bit granule datapath):

| leaf | SEW 8 | SEW 16 | SEW 32 | SEW 64 |
| --- | --- | --- | --- | --- |
| the adder, A0 per-element | 1163 (18) | 1203 (23) | 1233 (28) | 1253 (34) |
| the adder, A1 guard72 | 1246 (28) | 1247 (30) | 1250 (32) | 1253 (34) |
| the adder, A2 wide80 | 1163 (18) | 1203 (23) | 1233 (28) | 1253 (34) |
| the ALU leaf (composite) | 10966 (57) | 15574 (67) | 22699 (79) | 37783 (91) |
| the shifter leaf | 1554 (29) | 1806 (35) | 2080 (41) | 2371 (47) |

(parentheses: logic levels)

| the generic leaf | cells per granule | logic levels | cells per lane | cells per 8-lane machine |
| --- | --- | --- | --- | --- |
| A0 per-element | 81 099 | 140 | 81 099 | 648 792 |
| A1 guard72 (the default) | 83 900 | 166 | 83 900 | 671 200 |
| A2 wide80 | 78 835 | 140 | 78 835 | 630 680 |

**Area-accounting correction.** The earlier per-lane column multiplied the per-granule
count by 32, as if a lane held 32 ALU instances. `sxrv_lane` has one `u_int_alu`
instance, which contains one adder and one shifter, on a 64-bit granule datapath and walks
the lane's storage granules one per cycle; the multiplier is 1. The previous A0 generic
leaf (87 489 cells per granule) is therefore **87 489 per lane and 699 912 across 8
lanes**, not 2 799 648 and 22 397 184. The flow `ppa/flows/int_alu_area.py`, its CSV and
its generated table, report 19's note and report 20's table are corrected accordingly. The
figures are still independent-module generic-gate mapping estimates, not a PDK area and
not top-level synthesis; the lane's in-place total remains an estimate until the top-level
flow measures it.

Three notes on reading these numbers against report 20:

- **The ALU rows changed because the measurement changed, not because the ALU did.** The
  flow's source list for the ALU leaf was missing `sxrv_int_shift.sv`, so the shifter was
  read as a black box and its cells were not counted in the ALU's rows at all. The rows
  above are the first ones that include it. The comparison against report 20's table is
  therefore not a like-for-like, and report 20's numbers are left as they were (with only
  the per-lane accounting correction applied) rather than rewritten - the flow has changed
  since, and a report that is edited to agree with a later measurement is not a record.
- **S0 removed most of the dynamic-layout cost, and S1 shrank the shifter leaf further.**
  After S0 the generic ALU was 42 553 / 76 for A0 and 47 811 / 105 for A1; S1 brings it to
  41 206 / 76 for A0, 46 355 / 105 for A1 and 42 826 / 76 for A2, with the generic shifter
  at 6 145 / 66. The fixed composite barely moves (4930 -> 5052, 6869 -> 7149,
  10907 -> 10716, 16735 -> 17045) even though the shifter leaf drops 24-43 %, because the
  adder and multiply dominate the composite and flattening/opt is not additive.
- **The generic leaf is still dominated by what comes next.** It holds the multiply path
  in four width-specific copies, which I4 moves into `sxrv_int_mul.sv`, and the adder's
  runtime-shift element extraction, which is a known and deferred cost (a constant-layout
  expansion would remove it). At fixed width A2 synthesises to A0 cell for cell; in the
  runtime-width composite a residual of 1 620 cells (about 3.9 %, same 76 levels) survives
  from the 80-bit extension under the runtime element width.

After the I3/I4 leaves were added (`sxrv_int_mul.sv`, `sxrv_int_fixed.sv`), the composed ALU rows above grow to 10 966 (57), 15 574 (67), 22 699 (79) and 37 783 (91) cells for SEW 8/16/32/64, and the generic A0/A1/A2 rows to 81 099/83 900/78 835 cells (140/166/140 levels). The shifter rows in that re-measure are 1 554 (29), 1 806 (35), 2 080 (41), 2 371 (47) and 6 201 (66) generic. The growth is the multiplier leaf and the fixed-point leaf now included in the composed leaf rather than black boxes; the ALU wrapper still counts one lane instance, not 32 granules.

## 21.8 The verification

| check | what it proves |
| --- | --- |
| `verif/tb_sxrv_int_shift.sv` | 258 checks: the three shift operations at the four widths, the guard, the sticky and the retained LSB, and the element independence |
| `verif/tb_sxrv_int_alu.sv` | 2205 checks over 65 975 vectors, including the six predicates of the compare group |
| `verif/formal/fv_int_alu.sv` | the ALU equals an independent per-element reference - the vector result *and* the per-element predicate - for every function, both signednesses and all four widths |
| `verif/formal/fv_int_adder.sv` | the three adder structures agree **and** all three equal a reference written from the specification - the result and all six flags |
| `verif/tb_sxrv_lane.sv` (L23) | the shift group at SEW 8, 16, 32 and 64, every element of every granule |
| `verif/tb_sxrv_core.sv` (T42) | the six comparisons, end to end: the packed mask's sixteen bytes against the predicates the bench computed |
| `verif/tb_sxrv_core.sv` (T43) | the shift group end to end, in all three forms, 128 elements against the reference |
| `verif/tb_sxrv_core.sv` (T44) | the compare group's `.vx` and `.vi` forms, all six members against a scalar and the four that have an immediate against two immediates |
| `verif/tb_sxrv_core.sv` (T46) | the mask destination at SEW 16 and SEW 8: all six comparisons, the packed mask's 64 and 128 bytes against the bench's predicates |
| `verif/tb_sxrv_core.sv` (T47) | unified masked arithmetic: all four widths and all four `vma`/`vta` combinations, masked `.vx`, masked compare with old-destination preservation and `vma = 1` ones including `vd == v0`, v0 producer RAW/prefetch burst, precise masked-FP fault, and `vl = 0` no allocation |
| `verif/tb_sxrv_elem_policy.sv` | 38 checks: the policy's five decisions, byte maps, tails and the `vma` per-element split |
| `verif/tb_sxrv_sequencer.sv` | the decode table, whose encodings come from the assembler: 43 words now, 8 of them the compare group's new forms |
| `scripts/check_toolchain_encodings.sh` | every word clang emits for `verif/toolchain/rvv_encodings.S` appears in the decode table |

The machine-level tests are the ones that matter for this milestone, because both new
questions - the amount and the mask's place - are machine-level questions.

The three of them are numbered T42, T43 and T44, not T41, T42 and T43. T41 is the
FP16/BF16 block that arrived with the upstream merge, and two blocks of one bench with
the same number are two blocks that cannot be told apart in a log - so the integer tests
moved up rather than colliding with it.

The instruction id in the bench is eight bits wide - it is the CV-X-IF transaction id -
so the ids T44 uses, which are written as 330 and up, arrive as their low eight bits,
74 and up. The id attributes a fault to the instruction that raised it; it does not name
an operation, and no two of the integer tests' instructions are in flight at the same
time, so the numbers the earlier tests already used are harmless to reuse. The numbers
are written as expressions rather than as literals so that a reader can see the range a
test occupies.

**T43** drives the three shift forms. The `.vv` form uses a per-element amount, the `.vx`
form a scalar, and the `.vi` form an immediate of 31: at SEW 64 the amount is masked to six
bits, so an *unsigned* 31 is a shift by 31 and a *signed* 31 would be a shift by -1, which
the mask turns into 63. The two answers are not the same, so the test says which one the
machine gives.

**T44** drives the compare group's other two forms. The vector has one element with the
sign bit up, so the signed and the unsigned members disagree about it, and the immediate
form is tried with 15 and with -1 - the field's 31 - because the signed and the unsigned
readings of that field are different numbers.

Three defects were found, and all three were in the *bench*:

- The bench's `enc_opv` picks the instruction's format from its funct6, because the
  funct6 space is not global: **`vsll` and `vmul` have the same funct6** (100101) and are
  told apart by the format alone. A shift encoded through that helper came out as a
  multiply, and the first version of the shift test was comparing a product. The fix is a
  helper that states its format.
- The `.vi` encoder dropped the `vs2` field, so the machine read the source vector from a
  register the test had not meant to name.
- The mask checker counted its failures in a `bit`, which wrapped: a test that found 256
  mismatches reported none.

The two that mattered were found by the machine's *own* answer disagreeing with the
reference, and neither could have been found by a unit bench - the first because the unit
benches drive the shifter directly and never encode an instruction, the second because the
mask's layout is a property of the register and the lanes.

One defect was found in the machine: the VFU reported its faults with a **cause of zero**,
and the sequencer reads a zero cause as "the unit did not say", which it maps to a page
fault (13). An instruction the datapath cannot execute is an illegal instruction (2), and
the matrix unit already said so in its own completion. The VFU now reports cause 2, which
is what makes "not implemented" an illegal instruction rather than a page fault.

## 21.9 The boundaries

- **SEW 8 is still `vill`; SEW 16 is legal, and the datapath runs at it.** The resolver
  now accepts SEW 64, 32 and 16 - SEW 16 is what the FP16 and BF16 formats need - so the
  statement that the narrow widths are `vill` is no longer true of SEW 16, and the integer
  datapath is partitioned at all four widths anyway: an integer operation issued at SEW 16
  executes at SEW 16, four elements to a granule, rather than faulting. Two things do not
  follow it there. The mask destination is refused at SEW 16, because the mask buffer
  holds eight bytes per lane and a lane holds sixteen mask bytes at that width; the
  refusal is precise - the instruction is illegal, not wrong. And the memory units still
  decode 32- and 64-bit transfers, so a load issued at SEW 16 has no 16-bit transfer to
  name. **Post-merge (FP8 conversion pass):** SEW 8 is now legal too and the HBLSU/mask
  unit serve all four widths (exact width agreement, T45 in `tb_sxrv_core`). **P0:** the
  mask destination's buffer is widened to `ELEMS` bytes per lane and the `epg_shift <= 1`
  gate is removed, so the mask destination serves SEW 16 and SEW 8 as well; T46 checks
  both widths end to end.
- **The mask operand is wired into the policy (P0).** `vm = 0` integer arithmetic and
  comparisons now execute with the packed v0 mask fetched through lane 0's drain port,
  with `vma`/`vta` applied by the element policy; masked floating-point is refused
  precisely as an illegal instruction (report 21 §21.12).
- **The shift group's flags have no consumer.** The guard, the sticky and the retained LSB
  are computed and folded into the ALU's sink; the fixed-point group (I3) is what picks
  them up, along with `vxrm` and `vxsat`.
- **The adder still extracts its elements with a runtime shift.** The known fix is the
  constant-layout expansion, deferred to the milestone that re-measures the ALU's cost
  balance anyway.
- **The multiplier moved into `sxrv_int_mul.sv` in I4**, with a width-partitioned fixed-point
  leaf in `sxrv_int_fixed.sv`. Widening multiply (`vwmul/vwmacc*`), divide and LMUL/EMUL beyond
  the LMUL=1 narrowing group remain I5; narrowing clip and narrowing shifts landed in §21.16.
- **The mask destination does not go through the policy's byte map.** The policy's write map
  is element-granular, because a vector's elements are what it maps; a mask's granule is
  eight *bytes* of a bit vector, and the mask's write takes all the byte enables of the
  granule it writes. The two are different shapes, and the mask's is the simpler one - but
  it means the mask path is a second writer to the lane's write port that the policy does
  not describe. It is the same kind of difference as the floating-point path's own strobe.
- **The mask's write is serialised through lane 0.** Four granules at SEW 64, eight at
  SEW 32, sixteen at SEW 16, thirty-two at SEW 8, one per cycle. It is not a bottleneck
  today - the mask is at most 128 bytes at SEW 8 in the four-lane simulation machine - but
  it is the shape of the thing, and a design with more lanes would want the mask's write
  to be wider than one granule per cycle.
- **The indexed unit's fault still carries a cause of zero** (`sxrv_holsu.sv`), with the
  same page-fault reading that the VFU had. The VFU's half of that defect is fixed here;
  the HOLSU's is not, because that file belongs to the memory work.

## 21.10 The milestone table

| milestone | what it adds | state |
| --- | --- | --- |
| I0 | the geometry, the element policy and the leaves | done |
| I1 | the partitioned add/sub/logic in the lane, the adder's flags, min/max, and the `.vx`/`.vi` forms of the whole group | done |
| I2 | the shift, the compare-to-mask group, the mask destination | **done** |
| I3 | the fixed-point group: `vxrm`, `vxsat`, the rounding modes and the saturating forms | **done** |
| I4 | the partitioned multiply and the multiply-accumulate forms | **done** (single-width) |
| I5 | the divide, the widening forms with `LMUL`/`EMUL`, and the narrowing group | **narrowing done** (§21.16); widening multiply and divide next |

The compare group's `.vx` and `.vi` forms came out of I2's scope as the architecture
defines them, and they cost a decode: the datapath already broadcast a scalar or an
immediate for the arithmetic group, and the comparison reads that broadcast as its second
operand. The two forms the architecture does *not* define - the immediates of `vmslt` and
`vmsltu` - are left undecoded, and the machine says they are illegal instructions.

## 21.11 The merge

Two upstream commits were waiting on the remote when this milestone was finished: the cut
of the matrix-stream pipeline bubbles on the producer and consumer paths, and the SFU/FPU's
FP16 and BF16 packed formats with the external table-load descriptor. Both are in the
merge that carries this milestone.

The merge had one conflict, and it was in `verif/tb_sxrv_core.sv`: upstream's new T41 -
the FP16 and BF16 block at the core level - against this milestone's T41, the compare
group. Both sides were kept. The renumbering that made the merge possible was a commit
of its own, before the merge was attempted: this milestone's blocks became T42, T43 and
T44, and upstream's T41 kept its number. Two blocks of one bench with the same number are
two blocks that cannot be told apart in a log, and the number a reader searches for is
the number the log prints.

What the merge changed for this milestone is worth stating, because most of it is *not*
the milestone's:

- **The leaves did not move.** `sxrv_int_alu.sv`, `sxrv_int_adder.sv`,
  `sxrv_int_shift.sv`, `sxrv_int_pkg.sv` and `sxrv_elem_policy.sv` are byte-identical to
  the milestone's own commit.
- **Three of the machine's files did.** The lane, the package and the VFU are files this
  milestone touches as well, and upstream touched all three: the lane grew an `altfmt_i`
  input and a packing path for four elements to a granule, the package's resolver was
  rewritten, and the VFU drives the new input to the lanes. The mask path survived the
  merge intact - the lane's byte assembly, the VFU's buffer and its `op_supported` gate.
- **The resolver now accepts SEW 16**, which is what the FP16 and BF16 formats need, and
  that makes the narrow-width statements of reports 19 and 20 stale: SEW 16 is no longer
  `vill`. The datapath was already partitioned at that width, so the integer group runs at
  SEW 16 rather than faulting there; what does not follow it are the mask destination,
  which is refused, and the memory units' width decode, which still knows only 32 and 64
  bits. The three reports were corrected rather than left to be wrong.
  A later pass on top of this merge (the FP8 conversion group) legalises SEW 8 and
  generalises the HBLSU and the mask unit to 8/16/32/64-bit transfers, so the SEW-8
  `vill` and memory-width statements above are superseded. The P0 mask-buffer widening
  then removes the SEW 16/8 refusal and T46 checks the mask destination at those widths.

The gate was re-run on the merged tree rather than on the milestone's own tree, because
the merge touched three files the milestone's benches drive.

## 21.12 Post-milestone P0: unified masked arithmetic

This pass turns the masked integer path that had been present in the policy into the
machine's normal path. The mask is **v0**; clearing `vm` in the OP-V word sets
`uses_mask` in the decode, and the VFU moves the mask register's packed bits into the
lanes before the operation walks its elements.

**How the mask reaches the lanes.** The VFU prefetches v0 through **lane 0's drain port**,
because the packed mask lives in lane 0's register bytes at every SEW. It captures
`MK_EPB = VRF_FILL_GRANS = 8` 64-bit words per window across at most
`ceil(N_LANES * ELEMS * epg / 64)` words, then re-slices the packed bits in
`sxrv_mask_unit` into per-lane `elem_all`/`gran` mask inputs. The backend serialises the
mask fetch against memory/bridge activity: the mask fetch owns the lane drain port,
memory/bridge dispatch is gated on `vfu_mask_busy`/masked-VFU offer, and `sel_vfu_drain`
selects the drain mux owner with `mk_drain_gnt_i`. A v0 producer therefore orders its
consumer through the VIQ's `uses_mask`/`pr_mask` RAW dependency, including the
multi-window SEW 8 mask and the immediate v0 producer-to-consumer burst.

**What `vma` and `vta` now mean per element.** For an integer arithmetic destination the
lane computes active masked-on elements, preserves active masked-off elements under
`vma = 0` (reading the old destination), writes ones under `vma = 1`, merges the tail
from the old destination under `vta = 0` and leaves tail-agnostic elements unwritten
under `vta = 1`. The mask never touches the tail: tail classification comes from `vl`
alone. The rename reads the old destination only when the policy needs it (masked
`vma = 0`, merging tail or fused multiply-add), so `reads_vd` follows the same rules.

**Masked comparisons.** A masked compare uses `vma` for the destination mask register's
masked-off bits: `vma = 0` preserves old destination bits and needs a **second drain
phase** to fetch the old mask (`need_old_mask_q`/`old_fetch_q`), including the combine
case `vd == v0` where the old destination is the mask that masked the operation;
`vma = 1` writes ones. The compare walks the full lane so the packed mask result has the
full VLMAX width; a mask destination's tail is tail-agnostic, which makes the full walk
the architecture-legal choice.

**Faults and zero length.** Masked floating-point is not implemented. The VFU's
`op_supported` and `sxrv_lane_supported` reject it and the VFU completes with cause 2
(illegal instruction) and the instruction word in `tval`. A masked operation at `vl = 0`
is a no-op: it allocates nothing, commits nothing, and leaves the architectural map
where it was.

**Verification.** T47 in `tb_sxrv_core` covers SEW 64/32/16/8, all four `vma`/`vta`
combinations, partial and full `vl`, the masked `.vx` form, masked compare with
`vma = 0` old preservation and `vma = 1` ones (including `vd == v0`), a v0 producer RAW
burst that would see stale v0 if ordering failed, precise masked-FP faulting, and `vl = 0`
no allocation/allocation-preservation. The lane bench's L25 adds the same masked policy
cases at all four widths; `tb_sxrv_elem_policy` grew from 31 to 38 checks; the sequencer
bench's masked `reads_vd` expectations are updated. Two bench defects were found and
fixed in T47, both in the reference: the packed mask bytes were filled one byte per word
instead of 64 bits per 64-bit word, and the RAW reference compared a different predicate
than the producer instruction encoded. After those corrections, `make sim-int-core` is
lane 166/0, core 427/0, differential 17/0; `make sim-int-alu` is ALU 2 205/0 and policy
38/0; `make lint` is clean.

## 21.13 Post-milestone P1: vtype reserved bits and LMUL legality

`vtype` bits `[62:9]` are reserved (bit 63 is the read-only `vill` bit). The resolver
used to mask the input to `[8:0]`, which made a `vsetvl` register input with high bits
set silently look legal. `sxrv_vset_vtypei` now passes the whole `rs2` register value
for `VSET_VL`, and `sxrv_vtype_resolve` returns `VTYPE_VILL` **alone** - all XLEN-1
lower bits zero, as the specification requires - whenever any bit outside `[8:0]` is
set, as well as for LMUL other than 1, a reserved SEW encoding, or `altfmt` at SEW 64.
The sequencer checks the three reported cases (`0x001`, `0x210`, `0x118`) and reserved
bit 9/62/vill inputs, each resolving to exact `VTYPE_VILL` with `vl = 0`, plus a trapped
vector instruction under the reserved-bit configuration and restoration by a legal
`vsetvli`. `sxrv_vcsr` now asserts `!vtype[63] || (vtype[62:0] == 0 && vl == 0)`.
The P0 masked-arithmetic follow-up also rejects a masked non-mask-destination
instruction whose `vd` is `v0` (reserved by RVV) in `sxrv_lane_supported`; masked
compares writing `v0` and masked operations reading `v0` as a data source remain legal.
T47 adds the four directed cases. Sequencer bench: 305 checks / 0 errors; `make lint`
clean.

## 21.14 Post-milestone P1 vstart, I3 fixed-point and I4 multiply

**vstart.** The architectural `vstart` is carried from the scalar CSR sideband into
each VIQ entry and dispatch request (`vstart[15:0]`), clamped per lane; `sxrv_elem_policy`
now has `vstart_i` and `prestart_o`, with prestart elements preserved regardless of the
mask, `vma` or `vta`. `vstart >= vl` is a no-op at the sequencer for vector writes and in
the HBLSU/HOLSU for memory transfers. A mask destination with nonzero `vstart` fetches
the old destination mask (even when unmasked), preserves bits below `vstart`, and
computes predicates from `vstart` onward. Prestart and masked-off elements are excluded
from `vxsat` by gating the fixed-point saturation output with the policy's computed slots.
`vxrm` is a sideband input, `vxsat` is an OR over active lanes carried through
`done_t.vxsat` and the VIQ to a sticky retire-time accumulator with a software clear.
T48 covers `vstart >= vl`, prestart preservation, nonzero-`vstart` mask destinations and
`vstart >= vl` memory no-ops; T49 covers masked/inactive and prestart `vxsat` exclusion
and sticky clear; T51 kills a saturating operation mid-flight and checks that the
destination, `vxsat`, and the speculative/architectural vector CSRs recover.

**I3 fixed-point.** `sxrv_int_fixed.sv` holds width-partitioned saturating add/subtract
(`vsaddu/vsadd/vssubu/vssub`), averaging (`vaaddu/vaadd/vasubu/vasub`),
rounding scaling shifts (`vssrl/vssra` through the shifter with the fixed-point rounding
mapping) and signed fractional multiply (`vsmul`, using the multiplier leaf's full
product). `vxrm` maps 0 rnu / 1 rne / 2 rdn / 3 rod; `vxsat` is the per-element saturation
OR. A `vxsat` sticky flag and `vxrm` sideband are exposed at the core boundary. T49 runs
all 17 I3 forms at SEW 64/32/16/8 against a per-element reference and checks both result
and `vxsat`, with dedicated all-four-mode `vaaddu` checks and inactive/prestart `vxsat`
checks.

**I4 multiply.** `sxrv_int_mul.sv` is a width-partitioned leaf returning packed low and
high SEW-bit halves with independent signedness (`signed_a_i`, `signed_b_i` for
`vmulhsu`). The ALU composes it for `vmul/vmulh/vmulhu/vmulhsu` and the destructive
multiply-add forms `vmacc/vnmsac/vmadd/vnmsub` (the latter reusing the adder with the
appropriate product and addend), including `.vx` and the old-destination read in
`reads_vd`. T50 checks all 11 forms at all four widths against the reference, and
`tb_sxrv_int_mul` checks the leaf at all widths (784 checks). Widening multiply
(`vwmul/vwmacc*`) and divide remain in I5; narrowing clip (`vnclip/vnclipu`) and narrowing
shifts (`vnsrl/vnsra`) landed in §21.16 with an EMUL=2 source group at LMUL=1. Only LMUL=1
is implemented.

**Verification after these passes.** `make sim-int-core`: lane 166/0, core 692/0,
differential 17/0; `make sim-int-alu`: ALU 6 765/0 over 66 583 vectors, policy 43/0;
`make sim-int-mul`: 784/0; sequencer 305/0; `tb_sxrv_hblsu` 368/0; `tb_sxrv_holsu`
77/0; `make tc-encodings` 67/67; `make lint` clean. `make formal-int-alu` now runs
`scripts/run_formal_int_alu.py`, proving the independent reference per implemented
function code (41 proofs; `vsmul` per width); all SUCCESS.


## 21.15 Mask prefetch cache and performance counters

The mask prefetch path now has a one-entry 256-byte cache (`sxrv_mask_cache.sv`) in
front of the drain-port fetch. The cache holds 2048 bits of data (`256 B`), tagged by the
physical register ID of v0, the element-width shift (`epg_shift`, so masks of different
SEW are not confused), and an 8-bit version. A global epoch increments on every fill and
every invalidation; the stored version is the epoch at fill time, so a stale or recycled
tag cannot match. It is invalidated explicitly on physical-register release (RAT
`free_valid`/`free_pr`), on allocation/reuse (`alloc_valid`/`alloc_pr`), and on exception
recovery/redirect (`flush_i`). A lookup in the same cycle as an invalidation cannot hit,
and a fill whose physical register is released or reused on the same edge is discarded.
The sequencer exports the two register lifecycle events through the backend to the VFU;
the CV-X-IF shim/CVA6 boundary also exports them (plus the sequencer kill and its
committed-map image) so the SoC backend has the same invalidation and recovery path,
not a tie-off. A hit bypasses the drain-port
windows and starts from the cached packed mask; a miss fills the cache as the normal v0
phase completes. The old-destination phase of a masked comparison is unchanged: even on
a v0 cache hit it still fetches the old destination mask when `vma = 0` or `vstart != 0`.

The VFU exposes five 32-bit performance counters through the backend/core boundary:
`perf_mask_ops_o` (masked operations needing v0), `perf_mask_hits_o`, `perf_mask_windows_o`
(drain windows actually issued by the mask prefetch path, including the old-mask phase),
`perf_mask_busy_o` (cycles the mask fetch state is busy), and `perf_mask_inval_o` (valid
entries invalidated, including flush). T52 in `tb_sxrv_core` confirms: a cold masked add
misses and computes correctly; a second masked add with the same physical v0 hits, adds no
drain window, and spends fewer prefetch-busy cycles; replacing v0 raises the invalidation
counter, misses, refetches and applies the new predicate; a redirect/flush invalidates the
cache; and a precise fault's exception recovery also invalidates it while preserving the
committed v0 mapping, so the next masked add misses and is correct. `tb_sxrv_mask_cache`
adds 21 unit checks covering tag match/mismatch, unrelated free, cached-PR free, cached-PR
reuse/alloc, same-cycle hit suppression, same-cycle fill rejection, flush only when valid,
and post-flush refill.

At the time of §21.15 the narrowing fixed-point encodings (`vnclipu/vnclip` and
`vnsrl/vnsra`, funct6 `0x2C-0x2F`) were only refused as I5/EMUL=2 work.  §21.16 now
implements them for SEW 32/16/8 through the cross-lane EMUL=2 engine; SEW 64 remains an
ELEN violation (source EEW 128 > ELEN 64) and is still refused precisely with
illegal-instruction cause 2 and the instruction word in `tval` (T53).  The toolchain
encoding table now carries the `.wi`, `.wv` and `.wx` forms.

Updated focused evidence: `make sim-int-core` lane 166/0, core 703/0, differential 17/0;
`make sim-mask-cache` 21/0; sequencer 307/0; `make tc-encodings` 71/71; `make lint`
clean; `make sim-int-alu` 6 765/0 + policy 43/0; `make sim-int-mul` 784/0; `make sim-shim`
64/0; `make soc-elab` elaborates with the patched CVA6.


## 21.16 EMUL=2 source group and the narrowing group

The narrowing group is implemented for `vnsrl`, `vnsra`, `vnclipu` and `vnclip` at SEW
32, 16 and 8. SEW 64 is rejected as an illegal instruction: narrowing consumes EEW =
2*SEW = 128 bits, which exceeds this machine's ELEN=64. T53 keeps the precise SEW64
fault, while the new T54 exercises the legal widths end to end.

**Source register group.** At LMUL=1, narrowing reads an EMUL=2 group: architectural
`vs2` and `vs2+1`, mapped independently by the RAT. The rename file gained a fifth
lookup port; `viq_entry_t` and `disp_req_t` carry `pr_src2_hi`, and the VIQ RAW scan
compares both low and high physical registers (the field equals `pr_src2` for every
non-narrowing operation so no new dependency appears elsewhere). A group starting at
`v31` cannot hold two ascending registers and is refused in `sxrv_lane_supported`.
The normal VFU liveness rules still hold because the group registers are ordinary
physically renamed registers.

**Flat stream to lane-local pairs.** The source group is the concatenation of the low
and high register bitstreams. Destination granule `k` (64 bits) always converts a
128-bit block, namely source flat granules `2k` and `2k+1`. Because `ELEMS` is even,
those two consecutive 64-bit granules always lie in one source lane (`sl`), at local
granule pair `sg0/sg1`, so one lane-local read pair feeds one destination granule at
every supported width. The low source physical register supplies `k < GRANS/2`; the
high source physical register supplies the rest. No extra VRF read port is added:
`sxrv_narrow` reuses the dedicated SFU read port and the wr2 write port that the FP8
conversion engine already uses in each lane.

**Execution.** `sxrv_int_narrow.sv` is the combinational leaf: a 128-bit source block
and a 64-bit slot-shift vector narrow to a 64-bit destination granule through width-
partitioned W=8/16/32 slices. `vnsrl`/`vnsra` use logical/arithmetic shifting by the
low lg2(2*SEW) bits of the SEW-wide shift slot; `vnclipu`/`vnclip` add the `vxrm`
rounding increment (rnu/rne/rdn/rod) before unsigned/signed saturation to SEW and
produce a per-slot saturation event. The sop is routed to `vxsat` only for computed
slots. `sxrv_narrow.sv` walks destination granules in lane order: for each granule it
evaluates `sxrv_elem_policy` with the current mask/prestart/tail/vma/vta state, reads
the two source granules (and the vs1 shift granule for `.wv`, and the old destination
granule only when a slot is preserved), writes the assembled granule via wr2 with the
policy byte enables, and accumulates `vxsat`. All reads pass through the lane
groupscore query, so a narrowing operation chains against HBLSU producers; the engine
raises groupscore's `start_b`/`wr_b`/finish events for the destination frontend and
the backend serialises narrowing VFU dispatches against FU_SFU (the shared SFU port
owner) while preserving existing VFU/SFU concurrency for all other operations.

**Verification.** `tb_sxrv_int_narrow` checks the leaf over 7 936 directed and random
vectors covering all three widths, all four operations, all four vxrm modes, all shift
amounts and wrap/saturation boundaries. T54 in `tb_sxrv_core` runs 82 end-to-end cases
(83 checks): SEW 32/16/8 × four operations, `.wi` with all four vxrm modes, `.wx` with a
scalar shift masking bits above SEW, `.wv` with per-element shifts, masked vma=0/mask-
undisturbed and vma=1 mask-agnostic bodies, partial tail vta=0/vta=1, nonzero vstart
(preserved prestart elements and vxsat suppression), vstart>=vl no-op, and same-vl
back-to-back source-load/operation/store dependencies including `pr_src2_hi`. Every
written byte is compared against an independent flat-stream reference and vxsat is
checked per case; the test asserts both saturating and non-saturating clip cases ran.
`tb_sxrv_sequencer` grows to 309 checks (decode of all narrowing forms, source-group
dependency, v31 refusal); the toolchain encoding table grows to 78 words including
`.wv` and `.wx`. Final focused evidence: `make sim-int-core` lane 166/0, core 786/0,
differential 17/0; `make sim-int-narrow` 7 936/0; `make sim-int-alu` 6 765/0 +
policy 43/0; `make sim-int-mul` 784/0; `make sim-fp8cvt` 103/0; `make sim-core32`
152/0; `make sim-shim` 64/0; sequencer 309/0; `make tc-encodings` 78/78;
`make drivers` 58 modules; `make lint` clean; `make formal-int-adder` and
`make formal-int-alu` 41/41 SUCCESS; `make area`, `make gen-check`, `make anchors`,
`make overlay` and `make soc-elab` pass.

Remaining I5 scope: widening integer multiply (`vwmul/vwmacc*`) and divide, plus
LMUL>1/fractional LMUL groups. Narrowing operates at LMUL=1 only, as the rest of the
machine does.

## 21.17 Register-group legality and the CVA6 vector CSR path (P0 follow-up)

The review of §21.16 identified two P0 gaps: the narrowing legality check only rejected a
source group starting at `v31`, ignoring alignment and destination/source overlap, and the
CVA6 overlay still tied `vstart`, `vxrm`, `vxsat` and `vcsr` off.  Both are closed here.

### 21.17.1 A general register-group legality check

`sxrv_pkg` now has `sxrv_reg_group_ok(base, regs)` — a group must be power-of-two aligned
and stay inside `v0..v31` — and two operand checkers built on it:

* `sxrv_narrow_group_ok(instr)` requires the EMUL=2 `vs2` source group to be aligned and
  in range, and rejects a destination that overlaps the group's high half (`vd == vs2+1`).
  The low-half overlap `vd == vs2` remains legal, as the RVV overlap rule allows for a
  narrower destination.  The narrow source test table is:

  | instruction | encoding | disposition |
  |---|---|---|
  | `vnclip.wi v4,v2,1` | `be20b257` | legal |
  | `vnclip.wi v4,v3,1` | `be30b257` | reserved (odd `vs2`), refused |
  | `vnclip.wi v2,v2,1` | `be20b157` | legal (low-half overlap) |
  | `vnclip.wi v3,v2,1` | `be20b1d7` | reserved (high-half overlap), refused |
  | `vnclip.wi v4,v30,1` | `bfe0b257` | legal (top aligned group) |
  | `vnclip.wi v4,v31,1` | `bff0b257` | refused (out of range) |

* `sxrv_widening_group_ok(instr)` checks the EMUL=2 destination group, the EMUL=2 wide
  `vs2` group of `.wv/.wx`, and the RVV overlap rule for a destination wider than a source
  (a narrow source may overlap only the high half `vd+1`; `vd` is reserved).  Reserved
  encodings fault precisely with illegal-instruction cause 2 and the instruction word in
  `tval`; for widening groups the sequencer raises that fault as `fault_imm` before the
  renamer can touch an out-of-range pair.

The sequencer, RAT and VIQ carry a `pr_group_t {lo, hi}` descriptor with explicit pair
flags instead of adding one-off `pr_*_hi` fields; the RAT allocates, remaps, commits, frees
and rolls back two physical registers atomically for a group, and the VIQ RAW scan compares
both slots of a producer against both slots of a consumer.  This is the descriptor widening
(I5a) uses below.

### 21.17.2 Vector CSRs through the CVA6 overlay

The sequencer now decodes SYSTEM CSR instructions targeting the RVV vector CSR group
(`vstart 0x008`, `vxsat 0x009`, `vxrm 0x00A`, `vcsr 0x00F`, `vl 0xC20`, `vtype 0xC21`,
`vlenb 0xC22`) as `OP_VCSR`.  In `CSR_INTERNAL` mode (selected by the CV-X-IF shim) the
sequencer owns the state:

* `vxrm` is the 2-bit software rounding mode exported as `vxrm_o` to the backend;
* `vxsat` is the sticky flag, cleared/set through `vxsat`/`vcsr` writes, with the legacy
  clear pulse no longer able to swallow a same-cycle retirement saturation event;
* `vcsr` reads `{vxrm[1:0], vxsat}` in bits `[2:0]` and writes both fields;
* `vstart` has speculative and architectural copies: a successful vector completion clears
  it, a fault commits the reported restart element back into the CSR, and a flush restores
  the speculative copy from the architectural one;
* `vl/vtype/vlenb` are read-only; a write attempt raises illegal-instruction cause 2.

A `OP_VCSR` entry is ineligible for dispatch and blocks further issue (`vcsr_pending_o`)
until it reaches the head and retires, so a CSR read observes every older vector retirement
and a CSR write applies before any younger instruction is captured.  Reads return the old
value on the CV-X-IF result channel (even for `rd=x0`, so the core waits for retirement and
an illegal CSR write is a precise trap).

Overlay patch `0006-vector-csr-passthrough.patch` claims these SYSTEM instructions in CVA6
`id_stage` before its own CSR file and adds `sxrv_vxrm_o`/`sxrv_vxsat_o` outputs to `cva6`;
the new `tb_sxrv_shim` T21 block checks 19 DUT assertions (CSR read/write, `vcsr`
composition, `vlenb`, ordering behind an older vector op, `vstart` propagation/reset/fault
commit and the read-only `vtype` fault).  `soc_smoke.S` gained a stage-3 CSR sequence and
`make soc-sim` passes with 25 checks, 0 errors, including the CVA6 end-to-end path.
`make sim-shim` reports 83/0 checks, `make overlay` verifies all six patches, and
`make soc-elab` elaborates the patched core.

## 21.18 The widening integer group (I5a) and integer-datapath split measurement

The widening group at LMUL=1 is implemented for SEW 32, 16 and 8: `vwaddu`, `vwadd`,
`vwsubu`, `vwsub` (`.vv/.vx/.wv/.wx`), `vwmulu`, `vwmulsu`, `vwmul` (`.vv/.vx`) and
`vwmaccu`, `vwmacc`, `vwmaccsu` (`.vv/.vx`) plus `vwmaccus.vx`.  SEW 64 remains an ELEN
violation (2*SEW=128 > 64) and faults precisely with cause 2 before any destination state
is committed; the reserved `vwmaccus.vv` encoding is refused in the same way.

### 21.18.1 Register group, legality and the widening engines

* `sxrv_pkg` carries the general group descriptor `pr_group_t {lo, hi}` and the
  `sxrv_is_widening`, `sxrv_widening_wide_vs2`, `sxrv_widening_macc` and
  `sxrv_widening_group_ok` helpers.  A widening instruction has an aligned EMUL=2
  destination group; `.wv/.wx` additionally requires an aligned EMUL=2 `vs2` group.  The
  RVV overlap rule for a destination wider than a narrow source is enforced (the narrow
  source may only touch the high half `vd+1`; `vd` is reserved) and the same rule applies
  to the narrow `vs1` of `.wv`.  `.wv/.wx` wide `vs2` has the same EEW as the destination,
  so its exact group overlap is legal.
* The RAT allocates, remaps, commits, frees and rolls back a two-register group
  atomically; the sequencer marks `dst_pair`/`src2_pair` entries and looks up both halves
  through the descriptor; the VIQ compares both halves in its RAW scan and disables
  chaining for widening operations so every source/old group is complete before the
  engine starts.  A reserved group faults as `fault_imm` before the renamer can touch a
  misaligned or out-of-range pair.
* The arithmetic leaf `sxrv_int_widen.sv` is width-partitioned (W=8/16/32) with signed or
  unsigned extension per operand, full 2*SEW products, MACC accumulation and wide-source
  `.wv/.wx` add/sub.  The cross-lane `sxrv_widen.sv` engine walks the two destination
  granules per element width through the shared lane SFU read port and `wr2` write port,
  selects low/high destination registers with `wr_hi`, applies the same
  `sxrv_elem_policy` for mask, prestart, tail and vma/vta policy, and reads the old
  destination group for tail merge or MACC.  The backend serializes the engine with
  `FU_SFU`; SEW64 and reserved encodings fault in the VFU with `tval=instr`.

### 21.18.2 Split gate measurement

`ppa/flows/int_alu_area.py` now also measures the ALU without its multiplier
(`--param INCLUDE_MUL=0` in the flow), the multiplier and fixed-point leaves alone, the
narrowing and widening leaves, and a MUL+MAC composition (`verif/formal/int_mul_mac_wrap.sv`).
The generic-gate rows for the current tree are (cells per granule, logic levels;
`all` means the runtime-width composite and the machine column is 8 lanes):

| block | cells / levels | 8 lanes |
|---|---:|---:|
| ALU, generic A0 per-element | 78 835 / 140 | 630 680 |
| ALU, generic A1 guard72 (default) | 85 402 / 166 | 683 216 |
| ALU, generic A2 wide80 | 78 835 / 140 | 630 680 |
| ALU excluding MUL, A0 | 31 631 / 100 | 253 048 |
| ALU excluding MUL, A1 | 36 666 / 125 | 293 328 |
| ALU excluding MUL, A2 | 31 598 / 100 | 252 784 |
| multiplier leaf only | 43 769 / 55 | 350 152 |
| fixed-point leaf only | 6 465 / 38 | 51 720 |
| narrowing leaf only | 12 133 / 64 | 97 064 |
| widening leaf only | 19 538 / 66 | 156 304 |
| MUL + MAC path | 38 856 / 146 | 310 848 |
| generic shifter leaf | 6 201 / 66 | 49 608 |

The split says the ALU without MUL is 31.6-36.7 k cells (100-125 levels), while the
isolated multiplier is 43.8 k cells and 55 levels; the multiplier is therefore the single
largest integer leaf, and the MUL+MAC composition is 146 levels because product and
accumulate share one combinational path.  The widening leaf (19.5 k cells, 66 levels) is
comparable to the narrowing leaf (12.1 k, 64 levels) and both sit in the VFU side engines
rather than in the per-lane single-width ALU.  A0 and A2 are cell-for-cell identical in
this generic run (the 80-bit width lower bits are constant and fold), while A1 is 8.3 %
larger and 18.6 % deeper; the two candidates remain open until PDK tech mapping, and the
default stays A1 for its structural guard-bit arrangement.  The flow's source list and
`asic_ppa.py` block entries now include the split experiment tops; PDK mapping
(`make ppa-asic`) runs in the IIC container and is not part of `make check`.

### 21.18.3 Verification and boundaries

`verif/tb_sxrv_int_widen.sv` checks the width-partitioned leaf exhaustively over its
widths/operation/sign/accumulate vectors (6 912 checks, 0 errors), and `make sim-int-core`
passes lane 166/0, core 914/0 and differential 17/0.  The core T56 suite covers 108
end-to-end cases across SEW32/16/8: every add/sub/mul/macc encoding and format, masking,
tail/prestart/vma/vta policy, MACC accumulation, and legal overlap/alignment boundaries;
T57 adds the reserved-group/SEW64/reserved-`vwmaccus.vv` fault checks (all cause 2 and
`tval=instr`) plus legal boundary encodings.  The remaining integer scope is widening
divide and LMUL>1/fractional LMUL groups (I5b/I5c), plus the pipelined multiplier/MAC
datapath: the split numbers above price the combinational MUL+MAC path at 146 levels and
motivate the lane result queue / staged CSA work, while the current lane remains
op-serial and combinational for the next round.

## 21.19 Pipelined integer lane, targeted ISA differentials and sky130 split mapping

### 21.19.1 Two-stage integer pipe in the lane

`rtl/sxrv/sxrv_int_pipe.sv` replaces the combinational `sxrv_int_alu` inside
`sxrv_lane`.  It splits the 140-level generic combinational ALU into two registered
stages without duplicating the arithmetic leaves:

* **Stage 1** (from the collected operands to the `p1` register bank) computes the
  multiplier product (`sxrv_int_mul`), the shifter result (`sxrv_int_shift`) and the
  adder result/flags (`sxrv_int_adder`) for non-MAC operations, and registers the
  operands, control, element width, vxrm, and policy slot mask with them.
* **Stage 2** (from the `p1` registers to the output) computes `sxrv_int_fixed`, selects
  min/max/logic/shift/mul/fixed results, forms compare masks and saturation flags, and
  runs the multiply-add through the same adder instance.  The lane executes one
  instruction at a time, so the single adder is time-shared: non-MAC operations use it
  in stage 1, while MAC operations use it in stage 2 on the registered product and
  accumulator (they do not need it in stage 1).  Fixed-point multiply (`vsmul`) uses the
  stage-1 product and the stage-2 fixed leaf.

The module is a one-entry pipeline register with ready/accept handshake (`valid_i`,
`ready_o`, `valid_o`, `accept_i`); `tb_sxrv_int_pipe` measures latency 1 cycle after an
accepted input with II=1.  In the lane, the two-stage pipe is followed by an 8-entry
fall-through result FIFO (`iq_*`) that absorbs write-port denials without stalling the
collector; the common case writes directly to `wr0`, so the collector still accepts one
granule per cycle (L9 still reports 35 cycles for a 32-element vector add, zero stalls).
Element metadata (`m1_*`: element index, byte enable, computed/agnostic byte masks, old
destination, computed-slot count) travels beside the pipe register.  Mask destinations
assemble their bytes from the stage-2 mask output, `vxsat` accumulates from stage-2
masked saturation flags, and lane completion waits for both the pipe and the result FIFO
to drain.

Latency from operand collection to VRF write is two cycles (operand accept, stage-1
register, write edge) and initiation interval is one granule per cycle for every integer
group; the shared adder is still one leaf and the shifter/multiplier/fixed leaf instances
are not duplicated.  `tb_sxrv_int_pipe.sv` checks the pipe against the combinational
`sxrv_int_alu` across 500 operations × 8 elements (4 002 checks, random backpressure and
all integer functions/widths/sign/vxrm), including the latency-1/II-1 check.

### 21.19.2 Targeted ISA differentials (17 → 36 checks)

`tb_sxrv_diff.sv` now instantiates the standalone core with `CSR_INTERNAL=1` (the new
core parameter forwards the sequencer's `vxrm_o` and internal CSR state to the backend)
and adds 19 targeted differential checks using independent reference functions and
SV-computed expectations, on top of the 17 Spike-golden STREAM checks:

* **vstart**: `csrw vstart,5` then a 64-element `vadd.vv` verifies prestart preservation,
  body computation, and that the retiring vector operation clears the internal `vstart`;
  `vstart=64 >= vl` verifies the no-op leaves the destination unchanged.
* **RAW/WAW chains**: two loads, `vadd`, `vsub` writing `v4` again, `vadd` consuming `v4`
  and a store are issued without draining between instructions and check the final
  `((A+B)-A)+B = 2B` result (rename/VIQ dependency ordering).
* **Register-group overlap**: `vnclip.wi v2,v2,1` low-half overlap legal and its result
  matches the signed rounding/clipping reference; reserved high-half overlap
  `vnclip.wi v3,v2,1` faults cause 2 with the instruction word in `tval`; widening
  `vwadd.vv v4,v5,v3` (vs2 = vd+1) is legal and matches; reserved narrow low overlap
  `vwadd.vv v4,v4,v3` faults; same-EEW `vwadd.wv v4,v4,v3` is legal and matches.
* **CSR ordering**: saturating `vsaddu.vv` is queued before a `csrrs vxsat` read without
  draining; the CSR read observes the saturation set by the retiring vector instruction
  and the vector result is all ones.  `vxsat` clear/read, `vcsr` combined write/read, and
  `vxrm=rdn` vs `vxrm=rnu` on `vssrl.vv` verify the software-programmable rounding mode
  reaches the backend.

The three new files extend the verification surface from arithmetic correctness to the
register-group legality, restart and retirement-order interactions the review called
out; `make sim-int-core` reports core 914/0, lane 166/0 and differential 36/0.

### 21.19.3 Actual sky130 mapping of the split blocks

Host yosys/slang mapped the split tops to the `sky130_fd_sc_hd` library at the flow's
default 5 000 ps target (NAND2 = 3.7536 µm²; GE = cell area / NAND2 area).  Experiments
used `asic_ppa.py --toolchain host --pdk sky130 --no-merge`; the new parameter-tagged
experiment naming keeps candidate scripts and logs distinct so they can run side by
side.  The completed split mappings are:

| block / configuration | sky130 cells | FF | area (µm²) | GE | kGE |
|---|---:|---:|---:|---:|---:|
| ALU excluding MUL, `ADDER_MODE=0` | 14 278 | 0 | 41 738.8 | 11 120 | 11.1 |
| ALU excluding MUL, `ADDER_MODE=1` | 14 282 | 0 | 41 001.8 | 10 923 | 10.9 |
| ALU excluding MUL, `ADDER_MODE=2` | 14 296 | 0 | 41 662.5 | 11 099 | 11.1 |
| fixed-point leaf | 5 476 | 0 | 17 184.0 | 4 578 | 4.6 |
| multiplier leaf | 69 292 | 0 | 232 108.9 | 61 836 | 61.8 |
| narrowing leaf | 12 016 | 0 | 33 813.7 | 9 008 | 9.0 |
| widening leaf | 27 744 | 0 | 92 232.2 | 24 572 | 24.6 |
| MUL + MAC path | 31 476 | 0 | 102 184.3 | 27 223 | 27.2 |
| two-stage integer pipe (`sxrv_int_pipe`) | 89 436 | 517 | 296 459.3 | 78 980 | 79.0 |

The host mapping also caught a latent RTL multi-driver that Verilator had accepted:
`sxrv_int_shift.sv` assigned `sign_bits[gp]` inside every one of the six stage loops
(genvar `gj`), so Yosys saw the same signal driven several times even though the
expressions were identical.  The assignment is now guarded to `gj == 0`; the shift
leaf's 258 checks and the 41/41 formal ALU proof still pass.  `asic_ppa.py` also tags
experiment scripts and logs with the `--param` values so candidate mappings can run in
parallel without overwriting each other.

The split maps show why the multiplier remains the area focus: the multiplier leaf is
61.8 kGE (and the high/low product leaf keeps both halves), while all other split leaves
together are tens of kGE; the MAC-only path is 27.2 kGE because the high half is unused
and folds away, leaving product-low plus the shared adder.  The ALU without MUL is about
11 kGE across all three adder structures; A1 guard72 has the smallest mapped area in
this run (10.9 kGE against 11.1 kGE for A0/A2), though all three are within 2 % at this
130 nm target and the generic A0/A2 equivalence remains.  The pipelined ALU is 79.0 kGE
with 517 flip-flops; its two register stages remove the 140-level generic critical path
at the cost of registers and the result FIFO (the exact stage-1/stage-2 timing split is
the next STA gate; the combinational ALU rows are retained as the baseline).  These are
sky130 block-level mappings, not Aurora's target-node timing closure; the flow keeps
both adder candidates open.

## 21.20 Shared-CSA multiplier candidate and I5b integer divide/remainder

### 21.20.1 Shared-CSA multiplier candidate

`rtl/sxrv/sxrv_int_mul_csa.sv` (generated by `scripts/gen_int_mul_csa.py`) is a second
implementation of the integer multiplier / multiply-accumulate interface.  Where
`sxrv_int_mul.sv` uses four independent fixed-width multiply slices (the segmented
multiplier), the candidate forms each element from explicit partial-product rows and
reduces them with a balanced 3:2 carry-save tree.  The MAC accumulator is injected as one
more row in the same tree, and subtraction negates the multiplicand modulo `2^W` before
the rows are formed, so MAC needs no separate adder stage.  The leaf offers the same
packed 64-bit granule interface as `sxrv_int_mul` plus `acc_i`, `is_mac_i` and
`is_sub_i`; `low_o` is the product low half (or the fused MAC result), `high_o` is the
full-product high half.  `sxrv_int_pipe` exposes the choice as the parameter
`MUL_IMPL` (0 = segmented, the default; 1 = shared CSA): in CSA mode the MAC result is
already in the stage-1 product register and the stage-2 shared adder is not used for
MAC, which also removes the 64-bit `p1_acc_q` stage register (64 fewer flops in the
pipeline).

Equivalence is checked at two levels: `verif/tb_sxrv_int_mul_csa.sv` compares the
candidate against `sxrv_int_mul` for full low/high products and against an independent
remainder/quotient-free MAC-low reference over all widths, sign combinations and
directed/random vectors (`int-mul-csa: checks=8768 errors=0`); `tb_sxrv_int_pipe.sv`
now instantiates both `MUL_IMPL=0` and `MUL_IMPL=1` pipes side by side and checks both
against the same reference under random backpressure (`int-pipe: checks=8003 errors=0`).
`verif/formal/int_mul_csa_leaf_wrap.sv` and `int_mac_csa_wrap.sv` provide synthesis
wrappers matching the segmented MUL and MUL+MAC measurement tops.

Generic synthesis (`make ppa-int-alu`) shows the trade clearly:

| block / path | cells / granule | generic levels |
|---|---:|---:|
| segmented multiplier leaf | 43 769 | 55 |
| shared-CSA multiplier candidate | 57 232 | 55 |
| segmented MUL + MAC path | 38 856 | 146 |
| shared-CSA MUL + MAC path | 25 124 | 59 |

The full-product CSA candidate is larger in generic gates because it keeps explicit
partial-product rows for both product halves; the fused MAC mode folds the high half
away and removes the second adder, cutting the combined path by 35 % in cells and 87
logic levels.  Host sky130 mapping at the same 5 000 ps target gives:

| block / configuration | sky130 cells | FF | area (µm²) | GE | kGE |
|---|---:|---:|---:|---:|---:|
| segmented multiplier leaf | 69 292 | 0 | 232 108.9 | 61 836 | 61.8 |
| shared-CSA multiplier leaf | 77 510 | 0 | 230 040.6 | 61 285 | 61.3 |
| segmented MUL + MAC path | 31 476 | 0 | 102 184.3 | 27 223 | 27.2 |
| shared-CSA MUL + MAC path | 33 914 | 0 | 102 562.1 | 27 324 | 27.3 |
| two-stage pipe with divider, `MUL_IMPL=0` | 99 482 | 1 053 | 336 058.6 | 89 530 | 89.5 |
| two-stage pipe with divider, `MUL_IMPL=1` | 112 660 | 989 | 351 430.8 | 93 625 | 93.6 |

At this 130 nm target the two multiplier leaves are within 1 % in area (CSA slightly
smaller despite more cells), and the MAC compositions are within 0.4 % once the wrapper
difference is stated: the shared-CSA MAC wrapper exposes the fused low result only
(the lane does not consume an adder overflow flag for MAC), while the segmented wrapper
also carries the per-element overflow output.  The CSA pipe is 4.6 % larger in area but
has 64 fewer flops and a much shorter MAC logical path.  The segmented multiplier
therefore remains the default `MUL_IMPL=0` until target-node timing closure can price
the shorter path; the candidate and its parameter are kept for that evaluation.

### 21.20.2 I5b integer divide / remainder

`rtl/sxrv/sxrv_int_div.sv` is a shared restoring radix-2 divider / remainder leaf for
one granule.  It walks the elements serially through one 64-bit datapath: the latency is
`EPG * (W + 1)` cycles (`EPG * W == 64`), which is 72 / 68 / 66 / 65 cycles at
SEW 8 / 16 / 32 / 64.  One shared datapath keeps the leaf at 471 flops and 9.5 kGE on
sky130 instead of four parallel width engines.  The restoring loop naturally produces
the architectural corner cases: divide by zero yields an all-ones quotient and the
dividend as remainder; signed minimum / -1 wraps to minimum with remainder zero; signed
division truncates toward zero and the remainder carries the dividend sign.  The four
operations are selected by `rem_i` and `signed_i`, and the selected width is latched at
`start_i`.

`rtl/sxrv/sxrv_int_pkg.sv` and `rtl/sxrv/sxrv_pkg.sv` add the `vdivu / vdiv / vremu /
vrem` encodings (`F6 0x20..0x23`, OPMVV and OPMVX), the four `AF_VDIVU / AF_VDIV /
AF_VREMU / AF_VREM` operations, and the signed-op flags.  `sxrv_int_pipe` adds
`div_busy_q` / `p1_div_result_q` and the `busy_o` output: while a division is running
the pipe refuses new inputs; when the divider returns, the result enters the same
stage-2 result register and metadata path as the other integer operations.  `sxrv_lane`
waits for `!int_busy` in its completion condition, so the lane holds the operation open
while the divider runs and then writes through the existing policy, mask, tail-merge
and result-FIFO path.  Normal operations retain latency 2 / II=1; divide/remainder is
multi-cycle with II = 1 only after the operation drains (there is one divider per
lane).

Verification:

* `verif/tb_sxrv_int_div.sv`: 1 428 checks, 0 errors, covering all four widths,
  signed/unsigned quotient and remainder, zero divisor, signed overflow, sign cases,
  random vectors, the 72/68/66/65 latency and flush cancellation/recovery.
* `tb_sxrv_int_pipe.sv`: 8 003 checks, 0 errors, now includes `vdivu/vdiv/vremu/vrem`
  in both the segmented and shared-CSA pipe instances and covers all widths.
* `verif/tb_sxrv_diff.sv`: 46 checks, 0 errors (was 36), adding 10 targeted checks for
  the divide/remainder group: decode of `.vv/.vx`, `vdivu/vdiv/vremu/vrem` `.vv`,
  `vdiv/vrem/vdivu` `.vx`, divide-by-zero and signed-overflow corners against the SV
  reference, and a queued `vdivu -> vadd -> store` chain without an intervening drain.
* `verif/tb_sxrv_sequencer.sv`: 318 checks, 0 errors, with five new assembler-verified
  decode checks; `verif/toolchain/rvv_encodings.S` now assembles and matches 87
  encodings (was 79).
* `make sim-int-core`: lane 166/0, core 914/0, differential 46/0.
* `make sim-int-div`: 1 428/0; `make sim-int-mul-csa`: 8 768/0; `make sim-int-pipe`:
  8 003/0; `make sim-int-alu`: 6 765/0 plus 43/0 policy; `make sim-int-shift`: 258/0;
  `make drivers`: 63 modules; `make lint`: clean; `make formal-int-alu`: 41/41 SUCCESS.

Host sky130 mapping of the divider leaf is 9 524 cells, 471 FF, 35 484.0 µm² =
9 453 GE (9.5 kGE) at 5 000 ps.  The generic flow reports 5 937 cells for the same leaf;
its flattened longest-path figure (1 123 levels) combines the 65-bit trial compare/subtract
with the dynamic slot packer and is recorded as a caveat rather than a timing claim — no
STA was run, and static-width packing is the obvious follow-up if this leaf becomes a
critical path.  Remaining P2/I5c scope is general/fractional LMUL, reduction, permutation,
and real-kernel mask-cache/prefetch collision statistics; `sxrv_int_alu` remains the
pre-divide combinational reference, while `sxrv_int_pipe` executes the iterative divide.

## 21.21 General and fractional LMUL register groups

### 21.21.1 vtype, VLMAX and group legality

`rtl/sxrv/sxrv_pkg.sv` now accepts every architectural `vlmul` encoding except the
reserved `3'b100`: integer LMUL 2/4/8 at every element width and fractional LMUL
1/2, 1/4 and 1/8 subject to the RVV rule `LMUL >= SEW/ELEN` (so 1/8 is legal only at
SEW 8, 1/4 up to SEW 16, 1/2 up to SEW 32 and 1 only at SEW 64).  The helpers
`sxrv_vtype_lmul8`, `sxrv_vtype_lmul_regs`, `sxrv_vtype_emul_regs` and
`sxrv_vtype_vlmax` express LMUL in eighths and implement `VLMAX = LMUL * VLEN / SEW`;
`sxrv_vcsr` uses the same `vlmax` function for its assertions and `sxrv_vset_vl` uses
it for the clamp, so the CSR file and the configuration arithmetic cannot disagree.

Legality and overlap are centralized in `sxrv_instr_groups` and
`sxrv_instr_group_ok(instr, vtype)`.  The generic register-group check covers ordinary
same-width groups at LMUL 2/4/8 (power-of-two alignment and range inside `v0..v31`,
fractional groups are one-register groups with no alignment constraint), generalized
narrowing (EMUL=2*LMUL source, destination may overlap only at the low-numbered part
`vd == vs2`) and generalized widening (EMUL=2*LMUL destination, narrow sources may
overlap only in the highest-numbered LMUL registers, wide `.wv/.wx` vs2 may equal the
destination group).  For LMUL=1 the widening/narrowing checks reduce exactly to the
previous pair rules, while LMUL=2/4/8 move whole multi-register groups through the
same rules.

The physical-register descriptor `pr_group_t` now carries up to eight physical IDs
and a member count instead of a fixed low/high pair.  `sxrv_rat` allocates, remaps,
commits, frees and rolls back 1..8 members atomically, and exposes three group-base
lookups plus the single v0 mask lookup; a group's architectural members are
mapped to independent physical registers and move together through commit, free and
rollback.  The sequencer computes the destination/source1/source2 group sizes from
`sxrv_instr_groups`, builds the descriptors from the RAT lookups, marks reserved
group encodings as precise illegal instructions before allocation (`group_illegal`),
and passes full descriptors to the VIQ and units.  `sxrv_viq` now compares complete
groups for RAW and old-destination dependencies instead of a pair of slots.

### 21.21.2 Multi-pass VFU execution and precise boundaries

`rtl/sxrv/sxrv_vfu.sv` executes an ordinary unmasked `OP_VALU` group of LMUL 2/4/8
as N sequential register passes.  For pass p it uses `pr_*_g.r[p]` for all operands,
sets the VFU element base to `p * (N_LANES * ELEMS << epg_shift)` and clamps `vl`,
`vstart` and the per-lane counts against that window.  The collector and pipelined
integer ALU are unchanged; each pass writes one register member through the lane
write port and completes that member's readiness lifetime.  VFU flags and `vxsat`
are ORed across passes, and the pipe's result FIFO / policy handles tail-merge and
mask/tail policy without new datapath state.

Fractional LMUL uses the same single-register lane and memory paths with the smaller
VLMAX, so it requires no new execution engine; ordinary vector arithmetic and unit
stride memory work at fractional LMUL.  The explicit boundaries are:

* Unmasked ordinary `OP_VALU` (including integer multiply/divide and FP arithmetic)
  at LMUL 2/4/8 is executed by the multi-pass VFU.
* Masked `OP_VALU` and mask-destination compares above LMUL=1 are refused precisely
  in the VFU until the wider mask storage (up to VLEN mask bits at LMUL=8, SEW8) is
  added; fractional LMUL fits the existing mask path.
* Widening/narrowing cross-lane engines and the SFU remain LMUL=1 engines; any other
  LMUL reaches their precise illegal-instruction fault rather than computing a
  different layout.
* HBLSU/HOLSU accept fractional LMUL (single-register) and refuse LMUL>1 at accept
  with cause 2, because their unit-stride/indexed group datapaths are still
  one-register wide.  A faulting group operation has already been renamed by the
  sequencer, so the retire rollback/free path is what returns all of its members.

### 21.21.3 Verification

* New `verif/tb_sxrv_lmul.sv` (unit bench, `make sim-lmul`) checks 60 cases: every
  `vlmul` encoding, the fractional `LMUL >= SEW/ELEN` rule, VLMAX scaling, EMUL
  group counts, generic group alignment/range, the generalized narrowing/widening
  overlap tables (including all six instructions from the review), fractional
  one-register groups, and RAT allocate/remap/commit/free/rollback for group sizes
  1/2/4/8 including atomic failure at an empty free list and flush recovery.
* `tb_sxrv_sequencer` grows to 326 checks: the assembler/decoder TC table covers the
  new LMUL-configuration cases and T27 checks LMUL=2 misaligned replacement faults
  precisely without allocating, then a legal aligned LMUL=2 group commits both
  members and returns the free list.
* `verif/tb_sxrv_diff.sv` grows to 56 checks (was 46).  New targeted cases:
  fractional LMUL=1/2 SEW32 VLMAX clamp and vadd, fractional LMUL=1/2 at SEW64 vill,
  LMUL=2 vadd across a register boundary (300 elements), LMUL=2 vmacc using the old
  destination group, LMUL=4 and LMUL=8 group vadd (allocating/committing/freeing 4/8
  members with zero-work passes), the architectural vtype value reaching CSR, an
  LMUL=2 misaligned-destination precise fault, and a free-list balance check.
* `make sim-int-core`: lane 166/0, core 914/0, differential 56/0.  The direct
  `tb_sxrv_hblsu` (368/0) and `tb_sxrv_holsu` (77/0) benches also pass after the group
  field rename and the LMUL>1 unit gate; `sim-int-alu` 6 765/0 + policy 43/0,
  `sim-int-pipe` 8 003/0, `sim-int-div` 1 428/0 and `sim-int-shift` 258/0 remain
  green.
* `make lint` is clean, `make drivers` reports 63 modules, and `make tc-encodings`
  still matches 87 words.  No new PPA mapping is claimed for the wider group
  descriptor; the RAT/VIQ area impact is a follow-up measurement.

Remaining scope: reduction/permutation (and real-kernel mask-cache/prefetch/drain/
masked-VALU collision statistics), plus extending LMUL>1 through memory, masked VFU,
widening/narrowing and SFU datapaths.  The register-group infrastructure and
fractional/LMUL2-8 ordinary VFU path are in place for those next changes.

## 21.22 Vector reductions and permutation instructions (I5c)

### 21.22.1 Scope, decode and register-group legality

The `OP-V` reduction and permutation encodings are now routed to a dedicated
cross-lane engine instead of faulting in the per-lane ALU.  `sxrv_pkg::sxrv_cross_op`
classifies the instruction once, and the sequencer, backend and VFU all use that
classifier:

| group | instructions | encoding |
| --- | --- | --- |
| integer single-width reductions | `vredsum/and/or/xor/minu/min/maxu/max.vs` | `OPMVV`, funct6 `0x00..0x07` |
| FP32/FP64 single-width reductions | `vfredosum/usum/max/min.vs` | `OPFVV`, funct6 `0x01/0x03/0x05/0x07` |
| register gather | `vrgather.vv/vx/vi`, `vrgatherei16.vv` | funct6 `0x0C` / `0x0E` |
| slides | `vslideup.vx/vi`, `vslidedown.vx/vi`, `vslide1up.vx`, `vslide1down.vx` | funct6 `0x0E` / `0x0F` |
| compress and mask generation | `vcompress.vm`, `viota.m`, `vid.v` | `OPMVV` funct6 `0x14/0x17` with sub-op fields |

`sxrv_instr_groups` now computes the architectural group shapes for these
instructions: a reduction reads an LMUL-register `vs2` group and a single-register
`vs1` seed but writes element 0 of a **single** `vd` register; `vrgather` and the
slides use LMUL groups; `vrgatherei16.vv` sizes its index group by the EEW=16
EMUL; `vcompress` and `viota` read their mask source as a single register; and
`vid.v` has no vector source at all (its `vs2` field must be zero, otherwise the
encoding is reserved).  Decode clears the sub-op bit fields of `viota/vid` so the
queued dependency graph never invents a source on architectural `v16/v17`.

`sxrv_instr_group_ok` applies the architectural reserved-encoding rules before
renaming: alignment and range for every LMUL/EMUL group; no destination overlap
for `vrgather` with its data or index sources, for `vslideup/vslide1up` with
their source, or for `vcompress` with either its source or mask register; no
destination overlap with `v0` for masked vector permutations (reductions are
explicitly allowed to overlap sources, including the mask); `vcompress` requires
`vm=1`; and `vid.v` requires `vs2=0`.  `sxrv_reads_vd` treats
`vslideup/vslide1up` as always reading the old destination because elements below
the slide offset are unchanged even under tail-agnostic policy.

### 21.22.2 Execution: `sxrv_perm` and VFU multi-pass integration

`rtl/sxrv/sxrv_perm.sv` is a new sequential cross-lane engine that uses the
lanes' shared SFU read port and `wr2` write port.  It reads/writes one 64-bit
granule at a time through the existing lane/SFU path, preserving the readiness
frontier, bank arbitration, prestart/tail/mask policy, and VRF byte strobes.
The VFU invokes it **once per destination register member** of an LMUL group:

* the VFU's group loop already owns the destination group's readiness lifetime;
  each engine pass writes one member and pulses the lane B-producer finish, so
  the lane 0 mask write / register group lifetime bookkeeping is unchanged;
* `sxrv_vfu` serialises the engine against the SFU (backend `perm_offer` /
  `vfu_perm_busy` gates mirror the narrowing/widening engine), and uses the
  existing masked-operation v0 prefetch path for masked reductions and masked
  LMUL1/fractional permutations;
* old-destination granules are read only when at least one destination element
  needs preserving (`vta=0`, `vma=0`, nonzero `vstart`, or slideup lower
  elements); tail-agnostic and mask-agnostic elements are written as ones and
  fully computed registers are never read from the old mapping.  This keeps the
  sequencer's `reads_vd` dependency contract exact.

Element ordering is the architectural register-group order: register members
are concatenated in increasing physical group order, each register is block-
interleaved across the lanes by the same `(lane, granule, slot)` geometry as
the lane datapath, and `vrgatherei16` maps its 16-bit index group through the
EEW=16 geometry separately.  Reductions use a 64-bit integer reduction instance
(SEW sign/zero extension followed by low-SEW masking, so all four SEW widths
share one accumulator), the existing FP32 `sxrv_sfu_reduce` helper at SEW32,
or a shared `sxrv_fp_macro` binary64 serial accumulator at SEW64 (max/min on
binary64 use ordered bit comparisons with canonical qNaN propagation); the
scalar seed is always included and an all-masked-off reduction returns the seed
with zero flags.  `sxrv_sfu_reduce` was extended to accept an empty `elem_last`
termination (valid low, last high) for that all-inactive case.

`vcompress.vm`, `viota.m` and source mask reads preload the packed mask bits from
lane 0's slice of the source register, bounded by the 2048-bit lane-slice
capacity (`ELEMS*64` bits at baseline), and reject wider mask configurations at
the VFU.  `vcompress` scans source mask bits once per destination pass and
carries ranks across the register-group passes; `viota` carries its prefix count
across passes with an initial prefix scan.  For `viota`, only mask-enabled source
bits contribute and the masked-off destination elements follow the normal
`vma` policy.

### 21.22.3 Precise boundaries

* FP reductions are implemented for SEW32 (shared FP32 reduction leaf) and
  SEW64 (serial `sxrv_fp_macro` binary64 add for sums, ordered max/min compare);
  both require the RNE `frm` sideband.  Widening reductions
  (`vwredsum/vwredsumu`, `vfwredosum/vfwredusum`) remain unsupported and fault
  with illegal-instruction cause 2 and tval.
* Masked reductions/permutations above LMUL=1 remain refused by the existing
  single-register mask-storage boundary; LMUL>1 unmasked reductions,
  permutations and `vcompress`/`viota` (within the 2048-bit mask-source limit)
  use the multi-member group path.
* Nonzero `vstart` is refused precisely for reductions, `vcompress` and
  `viota` (architecturally illegal for those forms); the slides and gathers
  support nonzero `vstart` through the normal prestart-preserve policy.
* Mask-to-mask prefix instructions (`vmsbf/vmsif/vmsof`), mask scalar reductions
  (`vcpop/vfirst`) and scalar moves (`vmv.x.s/vmv.s.x/vfmv.*`) remain on their
  existing precise-fault path; they are separate from the vector reduction and
  permutation group implemented here.

### 21.22.4 Verification

* New `verif/tb_sxrv_perm.sv` (`make sim-perm`) checks **30 cases**: all eight
  integer reductions, signed/unsigned min/max, masked and all-inactive
  reductions, LMUL2 reduction, FP32 unordered/max and FP64 sum/max reductions,
  `vid.v` masked and tail policy, `viota.m`, `vcompress.vm`,
  `vrgather.vv/vx/vi/vrgatherei16.vv`, all slide forms with vstart/tail/mask
  policy, SEW8 byte-element paths, SEW8 compress, fractional LMUL=1/2 gather
  VLMAX/range behavior, and LMUL2 multi-pass gather/compress/iota.
* `verif/tb_sxrv_lmul.sv` grows from 60 to **75 checks**: cross-lane group
  sizes (reduction dst1/src2=LMUL/src1=1, EMUL=16 gather index groups, single
  mask source for compress/iota, zero sources for vid) and overlap/alignment
  legality for every new instruction, including masked `v0` overlap.
* `verif/tb_sxrv_diff.sv` grows from 56 to **90 checks**.  New end-to-end cases
  drive all eight integer reductions against a seed that separates signed from
  unsigned min/max, all four FP32 reductions, an FP64 `vfredosum`, masked
  reduction through a produced `v0` mask, `vrgather.vv/vx/vi`, masked
  `vrgather`, all slides, `viota` from a produced mask, `vid.v`, `vcompress.vm`,
  LMUL2 SEW64 `vrgather` over 300 elements (two destination passes and two-register
  source/index groups), LMUL2 SEW64 `vredsum` over a 300-element group, and
  precise fault checks for source overlap, misaligned LMUL2 groups, reserved
  `vid.v` fields, and nonzero `vstart` on reductions/compression.
* `tb_sxrv_sequencer` grows from 326 to **337 checks** after adding the
  toolchain-assembled reduction/permutation words and classifier checks;
  `verif/toolchain/rvv_encodings.S` grows to **103** instructions matched by
  `make tc-encodings`.  `make lint` is clean, `make drivers` reports 64
  modules, and `make sim-lmul` reports 75/0.

## 21.23 Real-kernel mask cache, drain and shared-port statistics

### 21.23.1 Backend counters and exposure

Five 32-bit cumulative-from-reset counters are implemented in `sxrv_backend` and
exported through `sxrv_core` to every core/SoC bench (the testbench connections
are either captured or explicitly tied empty):

| counter | condition counted |
| --- | --- |
| `perf_mask_drain_conflict_o` | cycles a v0 mask prefetch requests lane 0's drain port (`vfu_mk_drain_en[0]`) and is refused (`!vfu_mk_drain_gnt`) |
| `perf_mask_drain_mem_conflict_o` | subset of the above where a memory/bridge owner is also busy (`hblsu_busy`, `holsu_busy` or `mxu_bridge_busy`) |
| `perf_mask_dispatch_stall_o` | cycles a masked VALU offer is held by its VFU resource/port gate while the VFU itself is idle (a memory/bridge/mask-bank/SFU-engine collision, excluding ordinary VFU-busy serialisation) |
| `perf_engine_sfu_conflict_o` | cycles any narrowing/widening/permutation engine is offered or active while the SFU is offered or active |
| `perf_narrow_sfu_conflict_o` | the same restriction to the narrowing engine |

These are observability outputs; none feeds control. They complement the five
mask counters of §21.15 and let a real kernel answer the five questions that
motivated the cache: hit rate, prefetch windows/busy cycles, lane-0 drain
conflicts, masked-versus-unmasked VALU cost, and narrowing/SFU port contention.

### 21.23.2 T58 real-kernel measurements

`T58` in `verif/tb_sxrv_core.sv` loads a packed mask through the SEW8 load path
(128 valid elements), then runs three kernel-shaped instruction streams at
SEW64, LMUL=1, VL=128:

1. **Memory kernel**: eight strips, each `vle64` A, `vle64` B, `vadd` C,
   `vse64` C, over `0x2A000/0x2A800/0x2B000/0x2B800`; the unmasked and masked
   twins use the same instruction stream except for the `v0.t` bit.
2. **Compute-only kernel**: 32 back-to-back vector adds `v4 = v1 + v2`,
   unmasked and masked.
3. **Mixed narrow/SFU kernel**: eight pairs of `vnsrl.wi` and an SFU `vexp`
   instruction to exercise the shared SFU lane port.

The measured deltas (current RTL) are:

| measurement | value |
| --- | --- |
| memory kernel cycles, unmasked / masked / delta | 875 / 933 / +58 (6.6%) |
| compute-only 32 adds, unmasked / masked / delta | 1219 / 1251 / +32 (2.6%) |
| memory kernel masked ops / hits / windows / busy | 8 / 7 / 1 / 10 |
| all masked ops / hits / windows / busy cycles / invalidations | 40 / 39 / 1 / 42 / 0 |
| drain conflict / drain-memory conflict | 0 / 0 |
| masked VALU resource-gate stalls | 0 |
| narrowing/SFU conflict / all-engine/SFU conflict | 3844 / 3844 |

The single miss is the cold first masked add; the remaining 39 masked
operations hit the one-entry cache, so the 40-operation workload sees a 97.5%
hit rate with one prefetch window and no invalidation. The memory kernel's
masked cost is 58 cycles over eight strips (about 7.25 cycles per masked add),
while the compute-only loop pays 32 cycles for 32 adds (about 1.0 cycle per
operation; 2.6% on top of the 1219-cycle unmasked stream). This is the
expected shape of a one-entry cache: the cold prefetch is paid once, and
each masked operation then pays only the mask read path/control overhead. The
zero drain and drain-memory conflict counts confirm the existing dispatch gate
keeps memory/bridge work from starting while the v0 prefetch owns the drain
port; the counters are still exercised by the same path and would count a real
overlap if one occurred. Masked VALU resource-gate stalls are also zero: offers
are either accepted while the VFU is idle or wait behind the VFU's own busy
serialisation, which the cycle deltas above measure directly. In the mixed
kernel every narrowing op contends with
the SFU (3844 cycles each for the narrowing-specific and all-engine counters,
with the permutation engine idle), quantifying the shared-port serialisation
boundary recorded in §21.16/§21.22.

T58 adds four checks: both kernels retire without faults and produce the right
result, the masked runs reuse the cached v0 (at least 40 ops, hits bounded by
ops and at least `ops - 1`), the masked runs issued prefetch drain windows and
busy cycles, and the mixed narrow/SFU kernel recorded shared-port contention.
The counters are core-level observability; the CVA6 overlay still has no
architectural performance-CSR exposure for them. The one-entry cache capacity
is therefore unchanged: these numbers justify keeping the single entry and the
existing drain path rather than adding a second entry or a dedicated VRF read
port. At this point `make sim-int-core` reports lane 166/0, core 918/0 and
differential 90/0; `make sim-perm` 30/0, `sim-lmul` 75/0, `sim-mask-cache`
21/0, `sim-fp8cvt` 103/0, `sim-core32` 152/0, `sim-shim` 83/0, `make lint`
clean, `make drivers` 64 modules, `make tc-encodings` 103/103, and `make
soc-elab` clean.

## 21.24 Multi-pass LMUL>1 widening and narrowing

### 21.24.1 Group legality and pass schedule

The cross-lane integer narrow/widen engines previously ran only at LMUL=1; VFU
forced `last_pass_q = 0` for those forms.  They now execute LMUL=2 and LMUL=4
as multi-pass loops over the destination/source groups.  `sxrv_narrow_group_ok`
also rejects an EMUL>8 source group now (the widening check already did), which
makes SEW-any LMUL=8 narrowing with its EMUL=16 source register reserved rather
than truncating the 8-member `pr_group_t`.

For LMUL=L, pass p = 0..L-1 uses one base-LMUL slice:

* **Narrowing** (`vnsrl/vnsra/vnclipu/vnclip`): destination member `p`; the
  EMUL=2L source pair members `2p` and `2p+1`; old destination member `p` for
  tail/prestart preservation; and for `.vv` shift amounts vs1 member `p`.
  Within a pass the existing engine still consumes source granules `2k,2k+1`
  for destination granule `k` of its two-register source pair.
* **Widening** (add/sub/mul/macc): destination pair `2p,2p+1`; old accumulator
  pair `2p,2p+1` for `vwmacc*` or tail preservation; narrow operands at member
  `p`; and for `.wv/.wx` wide-vs2 forms the EMUL=2L wide source pair
  `2p,2p+1`.

The VFU clamps `vl` and `vstart` into the current pass window
`[p * reg_elems, (p+1) * reg_elems)` (with `reg_elems = N_LANES * ELEMS <<
epg_shift = VLEN/SEW`) before presenting them to the engine.  Every pass still
runs, including a pass whose local `vl` is zero, because its destination
members must complete their readiness lifetime and receive the architectural
tail policy (`vta=0` preserve from the old destination member, `vta=1` agnostic
ones).  The engine starts only at dispatch/mask-complete or after a
`narrow/widen_restart_q` pulse following the previous pass's `done`; the VFU
sets `last_pass_q = LMUL-1`, advances `pass_q` on each non-final engine done,
and reports overall completion only when the engine done pulse coincides with
`pass_q == last_pass_q`.  Sticky `vxsat` from `vnclip*` passes is accumulated in
`eng_vxsat_q` and returned at completion, so saturation in pass 0 survives a
pass 1 that does not saturate.

### 21.24.2 Implementation points

`rtl/sxrv/sxrv_vfu.sv` now selects engine register pointers per pass from the
captured `pr_group_t` descriptors rather than always taking members 0/1, and
adds the narrow/widen restart handshake.  No change was needed in
`sxrv_narrow.sv` or `sxrv_widen.sv` beyond their existing per-pass policy:
each pass is the same one-register-pair operation that LMUL=1 already used.
The tested forms are unmasked LMUL=2/4 widening/narrowing, including
`vnsrl.wi`, `vnclip.wi` (with sticky `vxsat`), `vwaddu.vv`, `vwmaccu.vv` and
`vwaddu.wv`; LMUL=1 masked behavior is unchanged.

### 21.24.3 Boundaries and verification

The following remain precise illegal-instruction refusals rather than silent
truncation: masked widening/narrowing at LMUL>1 (the mask path still has
single-register storage), fractional-LMUL widening/narrowing (EMUL below one
register is not passed through the cross-lane pair engines), LMUL=8
widening/narrowing (EMUL=16 reserved); LMUL>1 memory, mask-destination and SFU
operations; and widening reductions.  These are the next distinct subsystems
rather than consequences of the pass loop.

Verification:
* `make sim-lmul` grows from 75 to **76 checks** with the LMUL=8 narrowing
  EMUL=16 reserved-group rejection.
* `make sim-diff` grows from 90 to **98 checks** in the targeted differential
  block.  The eight new LMUL checks are:
  - LMUL=2 `vnsrl.wi` over VL=600 (two destination passes, 4-register source)
  - LMUL=2 `vnclip.wi` over VL=600 against `ref_vnclip_s32_shift1`
  - LMUL=2 multi-pass `vnclip.wi` sticky `vxsat` read back through the CSR path
  - LMUL=2 `vwaddu.vv` over VL=600 (4-register destination)
  - LMUL=2 `vwmaccu.vv` over VL=600 (old accumulator pair on each pass)
  - LMUL=2 `vwaddu.wv` over VL=600 (wide-vs2 pair on each pass)
  - LMUL=4 `vnsrl.wi` over VL=1100 (three active passes plus a zero-walk fourth)
  - LMUL=4 `vwaddu.vv` over VL=1100 (four-pass destination/source group)
  All sources/destinations are loaded and stored one register at a time with
  LMUL=1 memory operations because LMUL>1 memory is still a separate boundary.
* Focused regression at this point: `make sim-int-core` lane 166/0, core 918/0,
  differential 98/0; `sim-lmul` 76/0; `sim-fp8cvt` 103/0; `sim-core32` 152/0;
  `sim-perm` 30/0; `sim-mask-cache` 21/0; `sim-sfu` reduce/lane/math/micro
  23/10/3/17; `sim-int-alu` 6 765/0 + policy 43/0; `sim-int-narrow` 7 936/0;
  `sim-int-widen` 6 912/0; `sim-int-pipe` 8 003/0; `sim-int-mul` 784/0;
  `sim-int-mul-csa` 8 768/0; `sim-int-div` 1 428/0; `sim-int-shift` 258/0;
  `sim-int-adder` 52/0; `sim-shim` 83/0; formal ALU 41/41; `make lint` clean;
  `make drivers` 64 modules; `make tc-encodings` 103/103; `make gen-check` and
  `make soc-elab` pass.

## 21.25 Multi-pass SFU execution over LMUL groups

### 21.25.1 Controller and pass semantics

The SFU controller previously accepted only LMUL=1 (`vtype[2:0] == 3'b000`).
For non-conversion SFU primitives (`vexp`, `vexp2`, `vlog2`, `vrcp`,
`vrsqrt`, `vsin`, `vcos`, `vtanh`, `vcosh`, `vsigmoid`, `vsilu`, `vgelu`) it
now runs one architectural-register pass per member of the renamed destination/source
group.  The existing `pr_group_t` descriptors arriving in `disp_req_t`
(`pr_src2_g`, `pr_dst_g`, `pr_old_g`) are captured at accept; pass `p` drives
`lane_src_o = pr_src2_g.r[p]`, `lane_dst_o = pr_dst_g.r[p]` and
`lane_acc_o = pr_old_g.r[p]` to the distributed lane SFU engines.  All legal
LMUL values (fractional 1/2..1/8, 1, 2, 4, 8) are accepted for these
primitives; FP8 conversions retain the LMUL=1 gate because their source and
destination element widths differ and their group mapping is not a simple
same-width register loop.

The controller computes per-lane element counts relative to the current pass:
lane L owns `[p*N_LANES*2*ELEMS + L*2*ELEMS, +2*ELEMS)` elements at SEW=32,
clamped by `vl`.  A pass whose local `vl` is zero still starts all lanes so
that each destination member completes its readiness lifetime: under `vta=1`
the lane engine immediately finishes with no writes, while under `vta=0` it
copies the entire old destination register for that member.  On a non-final
pass completion, the controller latches the OR of all lane flags into
`acc_flags_q`, advances `pass_q`, sets `restart_q`, and waits for all lane
engines to return idle before pulsing `lane_start_o` for the next pass.  Only
the final pass asserts `done_valid_o`; `done_o.flags` is the accumulation over
all passes.  Fault, kill, and table-directory paths clear the new pass state.

### 21.25.2 Verification and boundaries

The differential bench grows from 98 to **103 checks** with five SFU LMUL
checks:
* LMUL=2 `vsfu.rcp` over VL=600 against exact powers-of-two reciprocals
  (two passes, 512 + 88 elements; source and destination groups loaded/stored
  one register at a time at LMUL=1 because LMUL>1 memory is still a separate
  boundary).
* LMUL=2 `vsfu.rcp` with `vta=0`: the second pass preserves the old destination
  elements 600..1023 (tail after the pass-local 88 elements).
* LMUL=4 `vsfu.rcp` over VL=600 across four passes, with passes 2 and 3 having
  zero active elements and preserving their old destination registers.
* Fractional LMUL=1/2 `vsfu.rcp` over VL=100, verifying the lane-count and
  VLMAX-clamped path with the multi-pass controller.
* The existing T33b LMUL conversion fault test now uses an LMUL=2 OPFVV
  conversion word, so the remaining conversion LMUL=1 boundary is still
  checked as a precise cause-2/tval fault.

Remaining boundaries are: LMUL>1 FP8 conversion (needs separate EEW group
sizing for source vs destination), masked SFU (`vm=0` remains refused), masked
LMUL>1 widening/narrowing and memory, LMUL>1 mask-destination storage, and
widening reductions.

Focused regression at this point: `make sim-int-core` lane 166/0, core 918/0,
differential 103/0; `sim-lmul` 76/0; `sim-fp8cvt` 103/0; `sim-core32` 152/0;
`sim-perm` 30/0; `sim-mask-cache` 21/0; `sim-sfu` reduce/lane/math/micro
23/10/3/17; `sim-shim` 83/0; formal ALU 41/41; `make lint` clean; `make
drivers` 64 modules; `make tc-encodings` 103/103; `make gen-check` and `make
soc-elab` pass.

## 21.26 Multi-pass LMUL>1 unit-stride memory in HBLSU

### 21.26.1 Pass geometry and datapath lifecycle

HBLSU previously accepted only LMUL=1 and fractional configurations (`lmul8 <= 8`),
refusing multi-register groups precisely.  It now accepts all legal LMUL=1/2/4/8
groups for unmasked unit-stride loads and stores and executes one internal pass
per architectural register member:

* **Address and group mapping**: the original request base and total `eff_vl`
  are captured at accept alongside `pr_dst_g` (load destination) and `pr_old_g`
  (load old destination / store source).  Pass `p` uses base
  `orig_base + p * REG_BYTES`, where `REG_BYTES = LANES * LANE_BYTES = VLEN/8`,
  destination/source register `group.r[p]`, and for loads the old destination
  member `pr_old_g.r[p]`.
* **Per-pass length**: one architectural register holds `EPR = LANES *
  (ELEMS << epg_shift) = VLEN/SEW` elements.  Pass `p` gets
  `pass_vl = clamp(eff_vl - p*EPR, 0, EPR)`, which is folded into the same
  per-lane `op_n_q/op_slots` geometry used by LMUL=1.  The last pass is
  `lmul_regs - 1` when the global operation is non-empty; a zero-length
  operation stays a single no-op pass.
* **Tail and zero-active passes**: load completion uses the global non-empty
  flag (`ld_touch = vl_total != 0`) rather than `|op_n_q`, so a pass whose
  local `vl` is zero still fills the whole destination member under the tail
  policy: `vta=1` writes agnostic ones, `vta=0` copies the old destination
  member.  Stores with a zero-active pass have zero beats and issue no AXI
  traffic.  The per-pass `wr_half`, completion phase, `ld`/`st` datapaths and
  filled-slot detector are cleared on each pass advance; the store commit
  latch `st_go_q` is deliberately retained across passes because one commit
  covers the whole instruction.
* **Per-pass translation**: the translator's range is the pass-local register
  window (`base_p`, `pass_vl` elements), not the whole LMUL group.  Each pass
  starts a fresh translation on `xl_start`; pass-local physical-address
  substitution and page-fault detection therefore remain two-page bounded.
  The differential and HBLSU unit tests verify LMUL=2 translation across two
  passes.
* **Precise boundary**: masked loads/stores with LMUL>1 remain refused at accept
  with illegal-instruction cause 2 (tval = instruction word), because mask
  storage is still single-register.

### 21.26.2 Verification

* `verif/tb_sxrv_hblsu.sv` grows from 368 to **389 checks** at each of the
  three memory latencies (7 new checks per environment), and the same 389/0
  passes at `ST_FIFO` depths 2 and 8: LMUL=2 translated
  store completes and performs one lookup per register pass, lands the full
  two-register payload at the physical page, leaves the virtual page untouched;
  the reverse LMUL=2 translated load completes, performs one lookup per pass,
  and fills both registers and the `vta=1` tail.  The bench's existing 368
  LMUL=1/masked/tail/kill/commit checks remain green.
* `verif/tb_sxrv_diff.sv` grows from 103 to **107 checks** with four
  end-to-end HBLSU paths through the core:
  - LMUL=2 `vle32.v`/`vse32.v` roundtrip at VL=600 with memory guard words;
  - LMUL=4 four-pass roundtrip at VL=1100 (three active passes plus a
    zero-active fourth and guard words);
  - LMUL=8 eight-pass roundtrip at VL=300 (seven zero-active passes and
    guard words);
  - LMUL=2 `vle32.v` with `vta=0` over VL=600, checking that the second pass
    preserves old destination elements 600..1023.
* Focused regression at this point: `make sim-int-core` lane 166/0, core 918/0,
  differential 107/0; `sim-lmul` 76/0; `sim-fp8cvt` 103/0; `sim-core32` 152/0;
  `sim-perm` 30/0; `sim-mask-cache` 21/0; `sim-sfu` reduce/lane/math/micro
  23/10/3/17; `sim-shim` 83/0; formal ALU 41/41; `make lint` clean; `make
  drivers` 64 modules; `make tc-encodings` 103/103; `make gen-check` and
  `make soc-elab` pass.

Remaining memory boundary: masked LMUL>1 load/store (shared mask storage), and
indexed gather/scatter LMUL>1 in HOLSU (which has per-element vTLB/queues and
has not been converted to group passes yet).

## 21.27 Multi-register mask storage and LMUL>1 masked operations

### 21.27.1 Mask layout across physical lanes

The mask register is a packed bit vector whose layout is independent of the physical
lane split: bit `i` belongs to physical lane `i / (64*ELEMS)` at bit offset
`i % (64*ELEMS)`, and a 64-bit mask granule `w` lives in physical lane `w / ELEMS` at
granule `w % ELEMS`.  At LMUL=1 the whole mask fits lane 0; at LMUL>1 (for example
SEW 8, LMUL=4 on the four-lane simulation geometry, 8192 mask bits) it spans two or
more physical lane slices, so the previous assumption that only lane 0 held the mask
was no longer sufficient.

VFU mask prefetch now captures the full register (`MASK_REG_BITS = N_LANES*64*ELEMS`
bits, matching VLEN) rather than one `MASK_BITS` pass slice.  `mk_words` scales by
`lmul_regs_q`, the drain request selects the physical lane and element for each packed
word (`mk_cnt_q / ELEMS`, `mk_cnt_q % ELEMS`), and the response captures the selected
lane's window.  The backend grant now accepts any lane's `drain_win_ready` that the
request targets.  Before each destination pass the VFU slices the stored mask at
`pass_q * N_LANES * (ELEMS << epg_shift)` and feeds that slice to `sxrv_mask_unit`, so
each lane sees the predicates for its own slice of the current register pass.  Both
the v0 fetch and the old-destination (vma=0 / nonzero-vstart) phase use the same
full-width storage.

The one-entry mask cache remains LMUL=1-only: fills and hits are gated by
`lmul_regs_q == 1` / `lmul_regs_now == 1`.  An LMUL>1 mask can exceed the 2048-bit
cache payload, so bypassing keeps the cache semantics exact instead of silently
truncating the upper member masks.

### 21.27.2 Mask destination and multi-pass completion

The mask-destination byte buffer is expanded to eight architectural registers'
worth of mask bytes (`8 * N_LANES * ELEMS`), and each byte is placed at the global
byte address `pass_q * mbytes_per_lane * N_LANES + lane * mbytes_per_lane + idx`.
The assembled granule is written through the ordinary write port of the physical
lane that owns it (`mgran_q / ELEMS`, element `mgran_q % ELEMS`), with a one-hot
`mask_wr_en_l` offer and a matching completion pulse.  The granule counter continues
across source-group passes and stops at
`lmul_regs_q * mbytes_per_lane * N_LANES / 8 - 1`.

Mask-destination dispatch now loops over `lmul_regs_now` passes while keeping the
destination and old-destination register mappings fixed at group index 0 and advancing
the compare source groups with `lane_pass`.  `mask_target_i` is asserted for all lanes
during the final pass and the lanes wait on the shared `mask_done_i` pulse (passed
through `sxrv_lane`); intermediate passes finish normally.  The VFU's completion
condition requires `mask_done_q` only for operations that actually write a register
(`writes_vreg_q`); this preserves the architectural no-op when `vstart >= vl` makes
the sequencer set `writes_vreg = 0` without starting lanes or a mask write.

Masked LMUL>1 operations in the VFU and HBLSU reuse the same storage: the refusal of
`lmul_regs_now > 1 && uses_mask` was removed from `sxrv_vfu::lane_op_supported` and
`sxrv_hblsu::width_ok`.  HBLSU fetches the full group mask once before pass 0 and
reslices it per pass with the same `pass_q` offset, while each pass keeps its existing
unmasked/masked tail and per-pass translation behavior.  Cross-lane permutation and
reduction instructions still refuse masked LMUL>1 in the VFU cross-op branch.

### 21.27.3 Geometry and verification fixes

Two defects surfaced while bringing up the new tests and were fixed in the same pass:

* **Per-instance element-count width**: the package's `ELEM_COUNT_W` was sized for the
  design-point 32-granule lane.  The four-lane simulation geometry has 64 granules per
  lane, so at SEW 8 a full pass has 512 elements and an 8-bit/9-bit package-width count
  truncated 512 to zero (making the mask destination skip its walk and hang on the
  final granule).  `sxrv_lane` now takes a `CW` parameter and the VFU computes
  `CW = $clog2(MAX_EPG * ELEMS + 1)` from the instance's own `ELEMS`; the design-point
  default resolves to the same width.
* **No-op mask destination completion**: requiring `mask_done_q` unconditionally for
  `mask_op_q` deadlocked `vstart >= vl` compares because the sequencer correctly sets
  `writes_vreg = 0` and starts no lanes.  The completion guard now includes
  `!writes_vreg_q`.

### 21.27.4 Verification

`verif/tb_sxrv_diff.sv` grows from 107 to **112 checks** with a five-check targeted
block that deliberately uses SEW 8, LMUL=4, VL=5000 so mask bits 4096..4999 cross into
physical lane 1:
* LMUL=4 mask destination (`vmseq.vv v0,v8,v12`) dumps packed bits through the normal
  register file and checks every mask byte across the lane boundary;
* masked LMUL=4 `vadd.vv` consumes cross-lane mask bits on each source-group pass;
* masked LMUL=4 `vse8.v` preserves guard bytes while selecting across-lane mask bits;
* masked LMUL=4 `vle8.v` under `vma=0` preserves a pre-seeded old destination on
  cleared elements (a distinct pattern, not agnostic ones) while loading selected bytes;
* masked LMUL=4 `vmsne.vv` with `vma=0` combines a cross-lane v0 predicate fetch, a
  second full-width old-destination mask fetch, and cross-lane destination mask writes.

Focused regression after the change: `make sim-int-core` lane 166/0, core 918/0,
differential 112/0; `make sim-lmul` 76/0; `make sim-perm` 30/0; `make sim-mask-cache`
21/0; the HBLSU bench 389/0 at latencies 4/28/110 and at `ST_FIFO=2` and `8`;
`make sim-fp8cvt` 103/0; `make sim-sfu` reduce/lane/math/micro 23/10/3/17; `make
sim-shim` 83/0; `make formal-int-alu` 41/41; `make lint` clean; `make drivers` 64
modules; `make tc-encodings` 103/103; `make gen-check` clean.  The existing LMUL1
mask-cache and masked-operation paths in `tb_sxrv_core` remain green.

Remaining mask/memory boundaries: masked LMUL>1 permutation/reduction cross operations
(still refused), HOLSU indexed gather/scatter at LMUL>1, conversion LMUL>1, masked SFU,
masked LMUL>1 widening/narrowing, fractional-LMUL widening/narrowing, LMUL=8
widening/narrowing (EMUL=16 reserved), and widening reductions.

## 21.28 HOLSU multi-pass LMUL indexed gather/scatter and masking

### 21.28.1 Group passes and register roles

HOLSU previously accepted only one architectural register (LMUL=1 or fractional) and
unmasked indexed forms.  It now executes integer LMUL=2/4/8 indexed-unordered
gather/scatter as one internal pass per architectural register member.  At dispatch it
captures the full renamed groups (`pr_src2_g` offsets, `pr_dst_g` gather destination,
`pr_old_g` gather old destination / scatter vs3 data), the base, global `vl`/`vstart`,
mask/agnostic policies and the raw vtype.  Pass `p` selects:
* offsets from `pr_src2_g.r[p]`,
* gather destination from `pr_dst_g.r[p]` and old destination from `pr_old_g.r[p]`,
* scatter data from `pr_old_g.r[p]`,
with the base constant across passes because an indexed address is base plus the
member's offset vector.  `pass_vl = clamp(vl - p*OP_ELEMS, 0, OP_ELEMS)` replaces the
single-register length for that pass; after all selected transactions, queued writes,
responses and beat buffers close, the next pass clears the per-pass lane/queue state and
starts the next member.  The commit latch (`st_go_q`) and the captured group descriptors
persist across passes, and a fault aborts every remaining member.

### 21.28.2 Masks, skipped elements and gather completion

Masked indexed load/store (`vm=0`) now decode as `OP_VGATHER` / `OP_VSCATTER` with
`uses_mask` set; `sxrv_reads_vd` marks a masked gather under `vma=0` as reading the old
destination mapping just like a masked load.  Before the element stream HOLSU prefetches
the packed mask for the whole group from v0 through the lane drain port.  At SEW=64 an
LMUL=8 mask is at most 2048 bits and fits one physical lane slice, so the prefetch reads
lane 0's granules into `mask_q` (up to 32 64-bit words) and tests the global element bit
`p*OP_ELEMS + lane*ELEMS + elem`.

Unselected elements never issue an index read, translation, memory transaction, fill or
scatter write:
* prestart (`g < vstart`), tail (`g >= vl`) or masked-off (`uses_mask && !mask_bit`)
  elements are skipped by the active stream; their indices therefore cannot fault and a
  masked-off scatter cannot touch memory;
* for a gather, the renamed destination must still be completed.  A completion pass
  walks each pass's destination elements after the selected stream quiesces, filling
  prestart/masked-undisturbed (`vma=0`)/tail-undisturbed (`vta=0`) elements from the old
  destination member and agnostic elements (`vma=1`/`vta=1`) with ones.  When the old and
  new mappings are the same register (the direct unit bench) preserved copies are skipped.
  Every element of every destination member is therefore accounted for exactly once,
  keeping the VRF readiness frontier complete for group consumers.
* Beats carry the actual issued element index through a per-lane `rl_elem` FIFO, so mask
  or vstart holes cannot shift a returning beat onto the wrong destination element.

`vstart >= vl` (`writes_vreg=0`) remains a no-op: no transactions, no completion fills and
no replacement of the destination.  Each pass performs its own translation range, while
the vTLB and merged walker state persist across passes; a translation or protection fault
reports the denied element's virtual address and aborts the whole instruction.

### 21.28.3 Verification and remaining boundaries

The HOLSU bench grows from **77 to 89 checks**:
* bypass LMUL4 unmasked gather VL=300 (full/full/partial/zero-active passes), checking
  all 512 destination elements, old destination preservation, agnostic tail ones and
  exactly 300 AR transactions;
* bypass LMUL2 masked gather with `vma=0`/`vta=1`, checking cross-pass mask prefetch,
  preserved old elements on masked-off holes, ones on the tail and 133 selected ARs;
* bypass LMUL2 masked scatter, checking group data, selected 133 writes and untouched
  holes/tail;
* translated LMUL2 gather across two pages (pass 0 page 0, pass 1 page 1) after a TLB
  flush: exactly two walks naming both pages, all returned data from the translated
  pages, followed by a 200-write LMUL2 scatter over the warm TLB whose second member is
  partially active and whose tail stays untouched.

`verif/tb_sxrv_diff.sv` grows from 112 to **116 checks** through the core with register
renaming: LMUL4 gather with `vta=0` tail copy, LMUL2 masked gather with `vma=0`/`vta=0`
old-destination preservation, LMUL4 unmasked scatter over four members with tail guard,
and LMUL2 masked scatter with masked-off guard.  `tb_sxrv_sequencer` grows from 337 to
**340 checks** for masked indexed decode and masked-gather `reads_vd` dependency rules.

Focused verification after this step: HOLSU bench 89/0; differential 116/0; core 918/0;
sequencer 340/0; `sim-shim` 83/0; `make lint` clean; `make drivers` 64 modules; `make
tc-encodings` 103/103; `make gen-check` clean.

Remaining boundaries after closing indexed LMUL>1: HOLSU indexed element widths below
SEW=64, masked LMUL>1 permutations/reductions, conversion LMUL>1, masked SFU, masked and
fractional LMUL widening/narrowing, LMUL=8 widening/narrowing (EMUL=16 reserved), widening
reductions, and the wider register-group legality/CSR integration items tracked in the
roadmap.

## 21.29 Masked LMUL>1 cross-lane permutations and reductions

### 21.29.1 Flat mask semantics and VFU dispatch

The cross-lane engine (`sxrv_perm`) previously indexed the mask through a
per-pass `mask_el_i` lane/element view.  That view is local to one register pass,
so masked LMUL>1 operations were refused in the VFU.  The engine now takes the
packed architectural mask bit vector (`mask_bits_i`, `VLEN` bits) directly: bit
`g` is the predicate of global element `g` across the whole LMUL group.  This is
the same positional packed representation the VFU already fetches for
`packed_q`, and it makes both per-pass permutation slots (`slot_gidx_c =
pass*reg_elems + local`) and single-pass reductions over the whole source group
(`red_d_q = 0..vl`) index the same mask bit without pass/lane arithmetic.

The VFU cross-op support check removes the LMUL>1 masked refusal and passes
`packed_q` to `sxrv_perm`.  Masked cross-lane operations still use the normal
VFU mask-prefetch path before pass 0: `mk_words` scales with the LMUL group, the
packed mask is fetched once from the physical lane slices, and the mask persists
across every destination pass while old-destination reads remain per group
member.  `v0` fetch/policy therefore works for masked LMUL=2/4/8 vrgather,
slides, vid, reductions and the existing LMUL1 forms.

### 21.29.2 Full-width mask source and VIOTA/compression passes

`viota.m` and `vcompress.vm` source their mask from a vector register operand
(vs2/vs1) rather than v0.  The engine's `src_mask_q` is widened from one lane
slice to the full `VLEN` register bit vector, and its mask loader walks 64-bit
words across physical lane slices (`lane = word/ELEMS`, `elem = word%ELEMS`)
instead of stopping at lane 0.  The VFU's VLMAX gate for these two operations is
likewise widened from one lane slice to `N_LANES*ELEMS*EBITS` bits, so LMUL>1 /
SEW8 mask source registers up to the full VLEN can be served.  VIOTA pre-start
counts and VCOMPRESS skip ranks remain global-element based and now read the
complete source mask across lanes and group passes.

### 21.29.3 Verification and remaining boundaries

* `verif/tb_sxrv_perm.sv` grows from 30 to **33 checks**:
  - masked LMUL2 SEW32 `vrgather.vv` across both destination passes with v0
    mask bits in pass 0 and pass 1, checking `vma=0` old-destination
    preservation on inactive elements and `vta=0` tail preservation;
  - masked LMUL2 SEW32 `vredsum.vs` across both source group members with mask
    bits in both halves and a seed, checking the exact sum;
  - LMUL8 SEW8 `viota.m` with source-mask bits spanning lane 0 and lane 1
    (bits 0..511), checking all 512 destination elements including agnostic
    tail ones.
* `verif/tb_sxrv_diff.sv` grows from 116 to **118 checks** through the full
  core/VFU path:
  - masked LMUL2 SEW32 `vrgather.vv` VL=600 under `vma=0`/`vta=0`, with v0
    loaded from memory and mask bits for both passes, checking selected data,
    masked-off old values and tail old values;
  - masked LMUL2 SEW32 `vredsum.vs` VL=600 over a two-register source group
    with a masked seed, checking the full sum across both group members.

Focused verification after this step: `sim-perm` 33/0; differential 118/0;
core 918/0; `sim-lmul` 76/0; `sim-mask-cache` 21/0; `sim-shim` 83/0;
`sim-sfu` reduce/lane/math/micro 23/10/3/17; `make lint` clean; `make drivers`
64 modules; `make tc-encodings` 103/103; `make gen-check` clean.

Remaining boundaries: conversion LMUL>1, masked SFU, masked/fractional LMUL
widening/narrowing, LMUL=8 widening/narrowing (EMUL=16 reserved), widening
reductions, HOLSU indexed widths below SEW64, and the wider register-group
legality/CSR integration items.

## 21.30 Masked SFU execution and prestart/tail policy

### 21.30.1 Decode, mask prefetch and dispatch arbitration

Masked SFU primitives have `vm = 0` in bit 25 of the custom-0 encoding.  The
decode now marks those arithmetic primitives (`funct6` 0..11) with
`uses_mask`, so the VIQ orders them against an older writer of architectural
`v0` and refuses chaining across the mask.  The FP8 conversion encodings and
the table-directory operations (`funct6` 12/13) keep the unmasked-only gate:
a masked conversion or table access still completes with a precise cause-2 /
`tval = instr` fault.  A masked SFU destination that overlaps the mask register
(`vd == v0`) is likewise refused precisely rather than writing v0 while reading
it.  `sxrv_reads_vd` also treats a masked SFU primitive with
`vma = 0` as a reader of the old destination, because mask-undisturbed
inactive elements are copied out of the old mapping.

The SFU controller (which is a separate dispatch unit from the VFU) gained
its own mask prefetch engine over the shared lane drain window port.  On
acceptance of a legal masked primitive it captures the physical `v0` mapping,
`lmul_regs`, `vstart`, `vta` and `vma`; before pass 0 it reads the packed v0
bit vector for the whole LMUL group a window at a time (word `w` maps to
physical lane `w/ELEMS`, granule `w%ELEMS`), then starts the lanes on the cycle
the last window is complete.  The mask storage is sized for the widest SFU
group (`8 * N_LANES * 2 * ELEMS` bits, SEW32 × LMUL=8) and persists across
all destination passes, so pass `p` selects bits
`p*N_LANES*2*ELEMS .. (p+1)*...-1` and a multi-pass masked operation fetches
once.  `sxrv_sfu` converts the pass slice to per-lane element predicates with
`sxrv_mask_unit` (`epg_shift = 1`), and drives `lane_mask_o`, `lane_vma_o`,
`lane_vstart_o` and `lane_elems_o` into the distributed lane SFU engines.
The SFU mask prefetch bypasses the VFU one-entry mask cache; the cache remains
VFU-only in this pass.

The backend drain arbitration now serialises an SFU mask prefetch against
VFU mask prefetch, memory units and the VMRB bridge: `sfu_mask_offer` and
`sfu_mk_busy` hold off HBLSU/HOLSU/bridge dispatch, a masked SFU dispatch
waits for the drain owners to be idle, and a masked VFU arbitration keeps
priority over a simultaneously offered masked SFU.  `sel_sfu_drain` takes the
lane drain mux only when no VFU/memory/bridge owner is active and the target
lane window is ready, with the same kill gate as every other drain owner.

### 21.30.2 Lane element policy and PWL/micro engines

Both `sxrv_sfu_lane_pwl` and `sxrv_sfu_lane_micro` now take per-lane mask
bits (2*ELEMS bits at SEW 32), a lane-local prestart count and `vma`.  For
each element `e` in a lane slice, `gran_mode` computes two independent
per-half decisions:

* body element (`vstart <= e < vl`) with mask bit 1: compute the SFU result;
* prestart element (`e < vstart`), masked-off body element under `vma = 0`, or
  tail element under `vta = 0`: preserve the old destination;
* otherwise (masked-off under `vma = 1`, or tail under `vta = 1`): agnostic,
  written as all ones (`32'hFFFF_FFFF`) per element.

A granule can therefore need source only, old only, both (partial granule pair
read), or neither (a fully agnostic granule is written as ones without reading
either VRF source).  The PWL look-ahead and micro-sequenced FSM both handle
the no-read granule path, and flags are gated to the computed halves only so
masked-off/prestart/tail slots cannot raise arithmetic exception flags.  This
also changes the pre-existing tail-agnostic high half of an odd SFU granule
from zero to all-ones and makes SFU agnostic slots agree with the integer lane
policy.  Non-zero `vstart` is now honoured by the SFU lane engines (prestart
preservation), whereas it was previously ignored.

### 21.30.3 Verification and remaining boundaries

* `verif/tb_sxrv_sfu_lane.sv`: 10 → **12 checks**.  Added a masked LMUL1
  RCP test with `vstart = 2`, `vma = 0`, `vta = 0`, mixed mask bits and
  prestart/hole/tail preservation, and a masked `vma = 1`/`vta = 1` test
  checking agnostic all-ones slots and untouched trailing granules.  Existing
  `vta = 1` partial-granule checks were updated from zero to all-ones.
* `verif/tb_sxrv_sfu_micro.sv`: 17 → **19 checks** with the same two policy
  cases on the micro-sequenced engine, and the same all-ones update.
* `verif/tb_sxrv_diff.sv`: 118 → **123 checks** through the full core/VFU/SFU
  path:
  - masked LMUL1 `vsfu.rcp` with `vstart = 5`, `vma = 0`/`vta = 0`, v0 loaded
    from memory and mixed mask bits, checking prestart, body and tail slots;
  - masked LMUL2 `vsfu.rcp` over VL=700 across both destination passes, with
    masks in both halves and old-destination preservation;
  - masked `vsfu.rcp` under `vma = 1`/`vta = 1`, checking agnostic all-ones
    slots in computed granules;
  - masked FP8 conversion (`vm = 0`) remains a precise cause-2 fault with
    `tval = instr`;
  - masked SFU with destination `vd = v0` is refused with the same precise
    cause-2 / `tval = instr` fault.
* `verif/tb_sxrv_sequencer.sv`: 340 → **345 checks** for masked SFU decode
  (`uses_mask`, unmasked conversion/table decoding) and `sxrv_reads_vd`
  (`vma = 0` reads vd, `vma = 1` does not).
* `verif/tb_sxrv_core.sv`: T33b's former "masked vsfu faults" check now tests
  masked FP8 conversion precisely, since masked non-conversion SFU primitives
  are legal.

Focused verification after this step: `sim-sfu` math 3/0, lane 12/0,
micro 19/0, reduce 23/0; differential 123/0; sequencer 345/0; lane 166/0;
`sim-lmul` 76/0; `sim-mask-cache` 21/0; `sim-fp8cvt` 103/0; `sim-shim` 83/0;
`make lint` clean; `make drivers` 64 modules; `make tc-encodings` 103/103;
`make gen-check` clean; core 918/0.

Remaining boundaries: conversion LMUL>1, masked FP8 conversions,
masked/fractional LMUL widening/narrowing, LMUL=8 widening/narrowing
(EMUL=16 reserved), widening reductions, HOLSU indexed widths below SEW64,
SFU mask prefetch bypassing the VFU mask cache, and the wider register-group
legality/CSR integration items tracked in the roadmap.

## 21.31 Masked multi-pass and fractional LMUL widening/narrowing

### 21.31.1 VFU dispatch and per-pass mask alignment

The widening and narrowing engines already had an element policy and per-engine
mask inputs, but the VFU refused every cross-lane widen/narrow form except
LMUL=1 and unmasked LMUL=2/4.  The extra dispatch restriction is removed:
LMUL=1/2/4 now run one/two/four base-LMUL passes for both masked and unmasked
forms, each pass consumes the corresponding slice of the full packed v0 mask
fetched once by the VFU (`pass_packed_c`), and the per-pass `vl`/`vstart`
clamping already present in the VFU is reused.  LMUL=8 remains refused by the
register-group legality check because its EMUL=16 destination/source group is
reserved.

Fractional LMUL widening/narrowing groups occupy one architectural register
(EMUL rounds up to one).  The VFU pointer selection now ties the high group
members (`src2_hi`, `dst_hi`, `acc_hi`) to the low member for fractional LMUL,
so the lane readiness table never starts an unallocated `r[1]` and the engines
always see a defined single-register group.  The narrow engine's existing
per-pass mask and element-policy paths work unchanged for a one-register
source/destination group because the active destination granules all fall in
the low-source half; tail granules only need the old destination or agnostic
write.

### 21.31.2 Fractional destination limit in the widen engine

The widen engine modeled every operation as a two-register entity
(`2*NG` destination granules) because LMUL>=1 widening has an EMUL=2*LMUL
destination.  For fractional LMUL the destination is one register, so the
engine now derives `one_dst_reg` from `vtype_q`: it walks only `NG` destination
granules, never asserts the high-register write select, and uses the low
destination/accumulator pointers for every pass.  The mask mapping is
unchanged and correct in this mode because `reg_hi` is forced to zero; the
per-element policy covers the full physical register capacity so `vta=0`
preserves tail lanes and `vta=1` leaves them unwritten as before.

### 21.31.3 Verification and remaining boundaries

* `verif/tb_sxrv_lmul.sv`: 76 → **80 checks**.  Added group-legality checks
  for fractional SEW16 LMUL=1/4 and SEW8 LMUL=1/8 narrow/widen one-register
  groups, masked LMUL=2 narrow/widen group sizes, and reserved LMUL=8
  widening (EMUL=16).
* `verif/tb_sxrv_diff.sv`: 123 → **129 checks** through the full core path:
  - masked LMUL2 SEW32 `vnsrl.wi` VL=700 with mask bits spanning both
    destination passes and `vma=0`/`vta=0` hole/tail preservation;
  - masked LMUL2 SEW32 `vwaddu.vv` VL=700 with per-pass v0 mask and old
    destination preservation;
  - fractional LMUL=1/2 SEW32 masked `vnsrl.wi` and `vwaddu.vv` VL=200,
    including 512-element physical destination tail preservation;
  - fractional LMUL=1/4 SEW16 masked `vwaddu.vv` VL=200 (source spans one
    16-bit register, destination spans two 32-bit lanes) and masked
    `vnsrl.wi` VL=200 (destination spans 1024 halfwords) with exact lane,
    mask and tail checks.
  The differential bench's timeout is raised from 4 ms to 10 ms because the
  added directed cases push the existing 4 ms guard; no simulation failure
  was involved in the change.
* `rtl/sxrv/sxrv_vfu.sv`: dispatch gate accept masked LMUL=2/4 and fractional
  LMUL widen/narrow; fractional high pointers tied low.
* `rtl/sxrv/sxrv_widen.sv`: fractional one-register destination walk limit.

Focused verification after this step: differential 129/0; `sim-lmul` 80/0;
`sim-sfu` math 3/0, lane 12/0, micro 19/0, reduce 23/0; sequencer 345/0;
lane 166/0; core 918/0; `sim-perm` 33/0; `sim-mask-cache` 21/0;
`sim-fp8cvt` 103/0; `sim-shim` 83/0; `make lint` clean; `make drivers`
64 modules; `make tc-encodings` 103/103; `make gen-check` clean.

Remaining boundaries: conversion LMUL>1, masked FP8 conversions, LMUL=8
widening/narrowing (EMUL=16 reserved), widening reductions, HOLSU indexed
widths below SEW64, SFU mask prefetch bypassing the VFU mask cache, and the
wider register-group legality/CSR integration items tracked in the roadmap.

## 21.32 Widening reductions (integer and FP)

### 21.32.1 Encoding classification and group semantics

Widening reductions are now classified as cross-lane reductions:

* `vwredsumu.vs` / `vwredsum.vs`: OPIVV (`funct3 = 000`), funct6 `0x30` / `0x31`.
* `vfwredusum.vs` / `vfwredosum.vs`: OPFVV (`funct3 = 001`), funct6 `0x31` /
  `0x33`.

`vwredsumu.vs` zero-extends source SEW elements and `vwredsum.vs` sign-extends
them before adding the 2*SEW-wide scalar seed; both wrap modulo 2^(2*SEW).
The FP forms promote SEW16 elements to binary32 and SEW32 elements to binary64
before accumulating into the double-width scalar.

Group semantics follow the reduction operand rules: the destination scalar `vd`
and seed scalar `vs1` are single registers with EEW=2*SEW (EMUL=1, any register
number, no alignment requirement), while the source `vs2` is an LMUL group with
the usual alignment/range checks (`sxrv_instr_groups` already models reductions
as dst 1 / src2 LMUL / src1 1).  Destination and seed may overlap sources or the
mask register as for other reductions.  This supports LMUL=1, 2, 4, 8 source
groups (including LMUL=8, where only the source is a group) and fractional LMUL
single-register groups.

The VFU support gate now accepts only valid widening configurations:
integer widening reductions require SEW 8/16/32 (`vtype[5:3] <= 010`, so SEW64
would need a 128-bit result and faults precisely), and FP widening reductions
require SEW16 (FP16/BF16 to FP32) or SEW32 (FP32 to FP64) with RNE `frm`.
Nonzero `vstart` remains a precise illegal-instruction fault for all reductions.

The custom FP8 BF16 conversion extension occupies OPFVV funct6 `0x31` with
`vm=1` and `vs1=0`.  That exact word retains conversion behavior; all other
`0x31` forms (masked or nonzero seed register) are classified as
`vfwredusum.vs`, and `0x33` (`vfwredosum.vs`) has no collision.  The unmasked
seed-`v0` `vfwredusum.vs` encoding therefore remains shadowed by the existing
FP8 extension.

### 21.32.2 Engine changes (`sxrv_perm`)

The reduction engine previously assumed destination and source element width
were both SEW, so its destination slot geometry, scalar seed extraction,
result masking and tail policy all used `sew_shift_c`.  It now derives
`red_wide_c` from the instruction and uses:

* source address/read at source SEW (`sew_shift_c`) for the vector loop;
* destination element shift `dst_sew_shift_c = sew_shift_c - 1` (2*SEW),
  `dst_epg_c`, slot indexing and `put_elem` placement for the destination scalar
  and its tail;
* seed read at the destination element width (`get_elem(..., dst_sew_shift_c,
  0)`), result masking with `dst_mask_c`, and tail fill at 2*SEW element
  granularity (`vta=0` preserves old destination bits, `vta=1` writes ones);
* integer widening still uses the existing 64-bit modular accumulator with
  source sign/zero extension and a 2*SEW result mask;
* FP widening SEW16→FP32 reads 16-bit source elements and promotes them with
  `sxrv_f16_expand_f32`/`sxrv_bf16_expand_f32` (selected by `altfmt`) before
  feeding the existing FP32 reduction helper, mapping `0x31/0x33` to
  unordered/ordered sum;
* FP widening SEW32→FP64 reads 32-bit source elements, promotes them exactly
  with a new bit-level `f32_to_f64_bits` helper, and reuses the existing FP64
  macro accumulator and flag fold;
* the source loop addresses now use `sew_shift_c` for the FP64 path as well,
  so the 2*SEW destination does not read the wrong source width.

### 21.32.3 Verification and remaining boundaries

* `verif/tb_sxrv_lmul.sv`: 80 → **87 checks**.  Added widening reduction group
  checks: dst1/src2=LMUL/src1=1 sizes, source alignment rejection, LMUL=8
  source group legal, fractional source single-register group legal, FP
  widening classification, and the OPFVV `0x31` conversion/reduction split.
* `verif/tb_sxrv_diff.sv`: 129 → **137 checks** through the full core path:
  - `vwredsumu.vs` SEW8 LMUL2 VL=2100 crossing both source registers, 16-bit
    scalar result and vta=0 old 16-bit tail;
  - masked `vwredsum.vs` SEW16 LMUL2 VL=1200 crossing source registers, signed
    source extension, 32-bit result and vta=1 all-ones tail;
  - `vwredsumu.vs` SEW32 LMUL2 VL=600 crossing source registers with 64-bit
    seed/result and old 64-bit tail;
  - `vfwredusum.vs` SEW16 LMUL2 VL=1100 promoting FP16 to FP32 and preserving
    the 32-bit tail;
  - `vfwredosum.vs` SEW32 LMUL2 VL=600 promoting FP32 to FP64 and preserving
    the 64-bit tail;
  - precise cause-2/`tval` refusals for SEW64 integer widening reduction,
    invalid-SEW FP widening reduction and nonzero `vstart`.
* `verif/tb_sxrv_fp8cvt.sv`: existing **103/0** FP8 conversion checks remain
  green after the OPFVV 0x31 disambiguation.

Focused verification after this step: differential 137/0; `sim-lmul` 87/0;
`sim-fp8cvt` 103/0; `sim-perm` 33/0; `sim-shim` 83/0; core 918/0;
`make lint` clean; `make drivers` 64 modules; `make tc-encodings` 103/103;
`make gen-check` clean.

Remaining boundaries: conversion LMUL>1, masked FP8 conversions, the unmasked
seed-`v0` `vfwredusum`/FP8 BF16 conversion encoding collision, LMUL=8
widening/narrowing arithmetic (EMUL=16 reserved), HOLSU indexed widths below
SEW64, SFU mask prefetch bypassing the VFU mask cache, and wider
register-group legality/CSR integration items.

## 21.33 FP8 conversion LMUL>1 groups

### 21.33.1 Group descriptors and register-group legality

The custom FP8 conversion group now participates in the general LMUL register
group machinery instead of being forced to one register per operand.  The
vtype configuration continues to describe the wide side of the conversion
(output for `vf8cvtw`, input for `vf8cvtn`), so the wide-side operand group is
sized by LMUL and the FP8 side has EEW=8, giving EMUL = LMUL*8/SEW clamped to
one architectural register when the EMUL is fractional:

* widening `vf8cvtw.f16/bf16` and `.f32`: destination group = LMUL registers,
  source FP8 group = `emul_regs(SEW, EEW=8)` (1/1/2/4 registers at
  LMUL=1/2/4/8 for SEW16, 1/1/1/2 at SEW32);
* narrowing `vf8cvtn.f16/bf16` and `.f32`: source group = LMUL registers,
  destination FP8 group = `emul_regs(SEW, EEW=8)` (1/1/2/4 or 1/1/1/2).

New package helpers `sxrv_is_fp8cvt`, `sxrv_is_fp8cvt_widen` and
`sxrv_fp8cvt_widen_emul_ge1` mirror the decoder classification (including the
unmasked `vm=1`, `vs1=0` OPFVV `0x31` BF16 conversion reservation) and let
`sxrv_instr_groups` report distinct `dst_n`/`src2_n` sizes for conversions;
the decoded `vs1` alias mirrors `src2`.

`sxrv_fp8cvt_group_ok` adds conversion-specific legality to
`sxrv_instr_group_ok`: both groups must be aligned and inside `v0..v31`, and
the source/destination overlap follows the general differing-EEW rules.  A
widening conversion may overlap only in the highest-numbered part of the
destination group and only when the source EMUL is at least 1 (so LMUL=1
widening and SEW32/LMUL=2 widening reject same-register/low overlap, while
LMUL=2 SEW16 or LMUL=4 SEW32 allow only the high-part overlap); a narrowing
conversion may overlap only in the lowest-numbered part of the source group
(`vd == vs2`).  All other overlap or misaligned group encodings remain precise
cause-2/`tval` illegal-instruction faults.  LMUL=8 is legal for conversions as
the largest wide-side group is 8 registers and the FP8 side is at most 4.

### 21.33.2 Multi-pass conversion dispatch and engine geometry

The SFU controller previously rejected conversion LMUL other than 1 and kept
one pass (`last_pass_q = 0`).  It now accepts the full legal LMUL range, uses
the architectural VLMAX for the conversion capacity check, computes the
destination register count from the conversion group sizing, and steps one
pass per destination register (`last_pass = dst_regs-1`).  It exports the full
source group descriptor (`lane_src_g_o`) and pass index (`lane_pass_o`) through
the backend to the VFU in addition to the existing per-pass destination and old
destination registers.  `lane_vl_o` carries a pass-local element count:
`epr = CVT_REG_BYTES / output_element_bytes` elements per destination register
and the global vl is clamped into the current pass.  Zero-active passes still
start so the destination member's groupscore lifetime completes; under
`vta=0` they copy the entire old destination register.

`sxrv_cvt` now reads the source group flat stream across passes.  Each pass
starts at flat granule `pass * NG * win_bytes / wout_bytes` in the source
group, maps `flat_g / NG` to the group member and `flat_g % NG` to the
lane/element, and fetches through the per-lane SFU port.  The input fetch and
granule-total counters are sized independently from one register (FW, up to
eight registers) because a SEW32 narrowing pass consumes up to four source
registers' worth of granules; the original single-register counter truncated
the total and was caught by the engine's underrun assertion during LMUL4
narrowing bring-up.  Each pass writes only its destination group member
through the lane SFU write port, applies the existing 2*SEW/FP8 partial-granule
merge and `vta` tail policy over that register's NG granules, and the SFU
controller OR-accumulates the per-pass conversion flags.  A pass with local
`vl == 0` and `vta == 0` now enters the tail-copy loop rather than completing
immediately, so zero-active destination-group members receive their old
contents instead of a freshly allocated uninitialised register.

### 21.33.3 Verification and remaining boundaries

* `verif/tb_sxrv_lmul.sv`: 87 → **97 checks**.  Added conversion group sizing
  fixes for SEW16/32 at LMUL=2/4/8 and fractional LMUL, widening high-part
  overlap acceptance and low/EMUL<1 rejection, narrowing low overlap versus
  high-half rejection and source-alignment rejection, and BF16 `0x31`
  conversion-versus-reduction classification.
* `verif/tb_sxrv_diff.sv`: 137 → **148 checks** through the full core path:
  - LMUL2 SEW16 `vf8cvtw.f16` VL=1499 crossing both destination passes with
    `vta=0` whole-group tail preservation;
  - LMUL2 SEW16 `vf8cvtw.bf16` VL=1050 confirming the `0x31` conversion route
    across passes;
  - LMUL2 SEW16 `vf8cvtn.f16` VL=1300 reading two source registers into one
    narrow destination with old-tail preservation;
  - LMUL4 SEW32 `vf8cvtw.f32` VL=1199 crossing four destination registers with
    a zero-active fourth pass under `vta=0`;
  - LMUL4 SEW32 `vf8cvtn.f32` VL=1399 reading four source registers into one
    destination and preserving the tail;
  - fractional LMUL1/2 SEW32 `vf8cvtw.f32` VL=99 with one-register groups and
    register tail preservation;
  - LMUL2 SEW16 legal high-half overlap (`vd=v4`, `vs2=v5`) computing active
    bytes with `vta=1`;
  - LMUL8 SEW16 `vf8cvtw.f16` VL=1500 spanning eight destination registers
    (four-register source group) with six zero-active passes preserving their
    old destination registers;
  - precise cause-2/`tval` refusals for LMUL2 widening low-half overlap,
    LMUL2 narrowing high-half overlap and (in `tb_sxrv_core` T33b) a
    misaligned LMUL2 conversion group.
* `verif/tb_sxrv_fp8cvt.sv`: existing **103/0** conversion checks remain
  unchanged and green.
* `verif/tb_sxrv_core.sv`: T33b's former LMUL!=1 conversion fault check now
  covers a misaligned LMUL2 conversion group, keeping the 918-check core
  baseline.

Focused verification after this step: differential 148/0; `sim-lmul` 97/0;
`sim-fp8cvt` 103/0; core 918/0; `sim-shim` 83/0; `make lint` clean;
`make drivers` 64 modules; `make tc-encodings` 103/103; `make gen-check`
clean.

Remaining boundaries: masked FP8 conversions, the unmasked seed-`v0`
`vfwredusum`/FP8 BF16 conversion encoding collision, LMUL=8 widening/narrowing
arithmetic (EMUL=16 reserved), HOLSU indexed widths below SEW64, SFU mask
prefetch bypassing the VFU mask cache, and wider register-group
legality/CSR integration items.

## 21.34 Masked FP8 conversions (vm=0)

### 21.34.1 Decode, mask prefetch and transport

The OP-V/OPFVV FP8 conversion branch of `sxrv_decode` now sets
`d.uses_mask = !instr[25]` like the custom-0 SFU branch, and the SFU controller
accepts masked conversions (`vm_ok` only requires `vm=1` for the table-directory
operations).  A masked conversion starts only after the same packed v0
prefetch used by masked SFU primitives completes; the VIQ orders v0 as a source
through `uses_mask` and `sxrv_reads_vd` now sees masked conversion as an old-vd
reader when `vma=0`, when the tail is undisturbed (`vta=0`), or when
`vstart != 0`.

Mask storage is enlarged to the widest masked conversion group
(`16 * PASS_MASK_BITS`: LMUL=8 SEW16 is 8192 bits in the 4-lane/64-granule
configuration) and the prefetch word count for a conversion is derived from the
vtype VLMAX rather than the SEW-32 `PASS_MASK_BITS` scale.  The SFU controller
exports the packed mask, mask enable and scalar global vstart beside the
existing per-pass sidebands; the backend routes them to the VFU and into
`sxrv_cvt`.  The shared drain arbitration already serialises SFU mask prefetch
against VFU/memory/bridge owners, so no new port arbitration was added.

### 21.34.2 Per-element conversion policy

`sxrv_cvt` instantiates the shared `sxrv_elem_policy` leaf for each output
granule, with `epg_shift` selected from the output element width (3 for FP8
narrowing, 2 for 16-bit widening, 1 for 32-bit widening).  The mask bit for slot
`s` of output granule `y` is read from the full packed group mask at global
element index `pass * cvt_epr + y * epg + s`; `cvt_epr = NG * epg` is the
number of output elements per destination register.  Prestart (`vstart`),
mask-undisturbed (`vma=0`) and tail-undisturbed (`vta=0`) slots preserve the old
destination bytes, masked-agnostic (`vma=1`) and tail-agnostic (`vta=1`) slots
write all ones, and computed slots carry the converted bytes.  Per-byte write
enables from the policy drive `wr_be_o`; a per-granule old-destination read is
issued whenever any preserve slot exists.

The original unmasked, `vstart=0` path is retained for the existing
`sim-fp8cvt` 103-check baseline (including its zero-filled partial granule under
`vta=1`).  Nonzero-vstart conversions use the same policy path with masking
disabled, so prestart elements are preserved.  Narrowing flags are gated to
policy-computed slots only, so masked-off or prestart elements cannot raise
`NV`/`NX`.  A masked conversion with destination `v0` is refused precisely in
the SFU controller, and table-directory operations remain unmasked-only.  The
unmasked seed-`v0` `vfwredusum`/BF16 conversion `0x31` collision is unchanged;
a masked `funct6=0x31` form is still classified as the widening FP sum
reduction, not the custom BF16 conversion.

### 21.34.3 Verification and remaining boundaries

* `verif/tb_sxrv_sequencer.sv`: 345 → **349 checks**.  Updated the masked
  conversion decode check to require `uses_mask`, and added `sxrv_reads_vd`
  checks for `vma=0`, `vta=0`, `vma=1/vta=1` and nonzero `vstart`.
* `verif/tb_sxrv_diff.sv`: 148 → **152 checks**.  Added four full-core masked
  conversion tests:
  - masked LMUL1 SEW32 `vf8cvtw.f32` VL=96 with `vstart=5`, vma=0/vta=0 and
    mask holes preserving prestart, holes and destination tail;
  - masked LMUL1 SEW16 `vf8cvtw.f16` VL=19 with vma=1/vta=1 writing all-ones
    agnostic body and last tail slot;
  - masked LMUL1 SEW32 `vf8cvtn.f32` VL=13 preserving holes and tail while
    converting set bits with `inv_scale=1.0`;
  - masked LMUL2 SEW16 `vf8cvtw.f16` VL=1500 across both destination passes
    with a 2048-bit packed v0 mask and old-destination preservation.
  The former masked-conversion fault check now tests the precise masked
  destination-`v0` refusal.
* `verif/tb_sxrv_fp8cvt.sv`: **103/0** checks preserved; the former vm=0 fault
  check now covers the masked destination-`v0` precise fault.
* `verif/tb_sxrv_core.sv`: T33b's masked conversion check now tests the
  destination-`v0` precise fault, keeping the **918/0** core baseline.

Focused verification after this step: differential 152/0; sequencer 349/0;
`sim-lmul` 97/0; `sim-fp8cvt` 103/0; core 918/0; `sim-shim` 83/0; `make lint`
clean; `make drivers` 64 modules; `make tc-encodings` 103/103; `make
gen-check` clean.

Remaining boundaries: the unmasked seed-`v0` `vfwredusum`/FP8 BF16 conversion
encoding collision (and its masked widening-reduction classification),
LMUL=8 widening/narrowing arithmetic (EMUL=16 reserved), HOLSU indexed widths
below SEW64, SFU mask prefetch bypassing the VFU mask cache, and wider
register-group legality/CSR integration items.

## 21.35 HOLSU indexed widths below SEW 64

### 21.35.1 Index EEW/EMUL geometry and group legality

Indexed loads and stores encode the *index* EEW in the instruction width field
(8/16/32/64), while vtype SEW/LMUL defines the data element width and group.  New
package helpers `sxrv_is_indexed_mem`, `sxrv_index_eew` and `sxrv_index_emul_ok`
classify the indexed forms and enforce the architectural pair
`EMUL = (index EEW / SEW) * LMUL` inside `[1/8, 8]`.  `sxrv_instr_groups` now reports
`dst_n = LMUL` for the gather destination or scatter `vs3` data group and
`src2_n = emul_regs(vtype, index EEW)` for the offset group.  `sxrv_instr_group_ok`
applies the existing alignment/range checks to both groups and refuses an out-of-range
EMUL or misaligned index group as a precise cause-2/`tval` illegal instruction.

### 21.35.2 HOLSU geometry, dynamic transfers and cross-lane index reads

`sxrv_holsu` now derives all element geometry from vtype SEW and the instruction's index
EEW instead of fixed 64-bit elements.  The data stream uses SEW/LMUL block interleaving;
offset element `g` maps to index group member `g/(OP_ELEMS*EPG_idx)`, physical lane
`(g mod member_elems)/(ELEMS*EPG_idx)`, then granule and slot by `idx_epg_shift`.  A
cross-lane index-read crossbar routes each lane's offset request to the physical VRF
port that owns it through `L_A -> L_I -> L_T`: `L_I` captures the extracted offset into
`va_q` and the translation/issue stage uses it.  Scatter's own-lane data read takes
priority over a cross-lane index read on the same physical port.  The AXI narrow-transfer
helpers now compute address-aligned WSTRB/WDATA/R extraction for 1/2/4/8-byte elements,
drive ARSIZE/AWSIZE from the element width, and assert alignment/strobe/payload rules
against that dynamic width.  The AR pending hold was also hardened so a presented AR
cannot be withdrawn before ARREADY, including across a flush.

Gather fill writes carry per-element byte enables (`fill_be_o`) and the granule index
(`fill_elem_o` names the 64-bit granule inside the lane).  Mask prefetch is generalized
across physical lanes (`lane = word/ELEMS`, `granule = word%ELEMS`) and mask storage is
sized for one full architectural register (`MASK_MAX_BITS = OP_ELEMS*ELEM_BITS`),
covering LMUL8/SEW8.  Duplicate-fill tracking is widened to `MAX_LANE_ELEMS`, and the
completion pass iterates all `lane_elems_q = ELEMS << epg_shift` elements per lane,
preserving `vta=0`/`vma=0` old-destination bytes or filling agnostic ones, including on
zero-active lanes.

### 21.35.3 Verification and remaining boundaries

* `verif/tb_sxrv_holsu.sv`: 89 -> **107 checks**.  The VRF model honors `fill_be` per
  byte (with per-byte duplicate tracking), the AXI monitor accepts dynamic transfer
  sizes and WSTRB lanes, and the new `run_sew_widths` cases cover:
  - SEW32 data with 32-bit offsets gather/scatter VL=100 crossing two lanes;
  - SEW16 data with 16-bit offsets gather/scatter VL=200 crossing two lanes;
  - SEW8 data with 8-bit offsets gather/scatter VL=300/200 crossing lane 0/1;
  - SEW32 data with 64-bit offsets (index EMUL=2, cross-lane index read) VL=40;
  - masked SEW8 LMUL4 gather with 4096-bit packed v0 mask prefetch spanning two
    physical lanes, holes preserved under `vma=0` and only selected transactions.
* `verif/tb_sxrv_lmul.sv`: 97 -> **104 checks**.  Added indexed group sizing/legality:
  SEW32 with 64-bit index sizes `src2=2`, misaligned index group refused, SEW8/LMUL2
  with 32-bit index sizes `src2=8`, SEW8/LMUL8 with 64-bit index (EMUL=64) refused,
  SEW64/LMUL1 with 8-bit index (EMUL=1/8) legal, SEW64/LMUL1/8 with 8-bit index
  (EMUL=1/16) refused, and scatter data/index group sizing.
* `verif/tb_sxrv_diff.sv`: 152 -> **175 checks**.  Added full-core tests through
  decode/rename/sequencer:
  - SEW32/SEW16/SEW8 gather+scatter with matching 32/16/8-bit offsets crossing
    physical lanes, checking exactly-VL AR/AW transactions and byte-exact data and
    untouched surrounding memory;
  - SEW16 data with a 64-bit offset group (EMUL=4, cross-lane index reads) gather and
    scatter byte-exact;
  - masked SEW8 gather VL=600 with mask holes at the lane boundary, checked over the
    full 2048-byte destination register (selected gather, masked-off old destination,
    tail and unprocessed lanes) and selected-only AR count 480;
  - masked SEW8 scatter with selected elements in lane 0 and lane 1 pointing at
    disjoint offsets, confirming lane1 data/index reads reach memory and only 256
    writes are issued; and
  - precise cause-2/`tval` refusals for index EMUL>8, index EMUL<1/8 and an EMUL=2
    misaligned index group.
* `verif/tb_sxrv_sequencer.sv`: existing **349/0** checks unchanged.

Focused verification after this step: differential 175/0; sequencer 349/0;
HOLSU bench 107/0; `sim-lmul` 104/0; `sim-fp8cvt` 103/0; `sim-shim` 83/0;
core 918/0; `make lint` clean; `make drivers` 64 modules; `make tc-encodings`
103/103; `make gen-check` clean.

Remaining boundaries: ordered and segment indexed load/store forms (mop=11 and
nf>1), SFU mask prefetch bypassing the VFU mask cache, and wider register-group
legality/CSR integration items.

## 21.36 OS-visible vector state: mstatus.VS, sstatus.VS and VS=Off traps

### 21.36.1 CVA6 integration and precise VS=gating

The CVA6 target now sets `RVV=1` in `soc/sxrv_c64a6/rtl_cfg_pkg.sv` (with
`XFVec=0`, so the datapath stays behind CV-X-IF) to make `mstatus.VS`,
`sstatus.VS`, `mstatus.SD` and `misa.V` architecturally visible.  A new overlay
patch `0007-vector-vs-state.patch` wires the field through the scalar core:

* `csr_regfile` exports `vs_o`, consumes `dirty_vs_state_i`, sets VS to Dirty on
  a retired vector operation and includes VS Dirty in `mstatus.SD`;
* `commit_stage` drives `dirty_vs_state_o` for a non-faulting `CVXIF` commit
  (faulting/illegal entries are excluded);
* `id_stage` receives `vs_i` and, when it is `riscv::Off`, turns any claimed
  OP-V instruction or vector-CSR SYSTEM instruction into a precise
  `ILLEGAL_INSTR` exception (`tval` = instruction word) instead of forwarding
  it to the sequencer.

The patch is guarded by `ifdef SXRV_CVXIF` and the default upstream CVA6 build
stays byte-identical.

### 21.36.2 SoC acceptance program

`verif/toolchain/soc/soc_vs.S` (`make soc-vs`, image `soc_vs.hex` + data image
`soc_vs_data.hex`) adds a 12-check SoC acceptance across the OS-visible state:

* reset `mstatus.VS` is Off;
* with VS Off a vector instruction and a vector CSR access each trap with cause 2;
* writing `mstatus.VS=Initial` is visible through both `mstatus` and `sstatus`;
* executing `vsetvli`/`vadd.vv` moves VS to Dirty and sets `mstatus.SD`;
* clearing VS again traps and leaves the destination vector register untouched;
* `sstatus.VS` is a legal write path;
* user mode: a vector operation and `csrr mstatus` trap with VS Off, while with
  VS On a user-mode vector CSR write/read and `vsetvli` execute; an `ecall`
  returns to M-mode through the trap handler;
* vector CSRs (`vstart`, `vxrm`, `vxsat`, `vcsr`) and vector registers survive a
  save/clobber/restore sequence;
* with `vstart=4` and VL=8, elements 0..3 keep the old destination and elements
  4..7 compute the body; the hardware reports `vstart=0` after normal retire.

The testbench (`verif/tb_sxrv_soc.sv` kernel `vs`) verifies the program status
word, the no-failure code, and all four output arrays through the memory back
door after the vector queue drains.  Existing SoC regressions remain green with
`RVV=1`: smoke 25/0, stream 11/0, gather 11/0.

## 21.37 Single-row Softmax in the VRF (GEMM+Softmax milestone 1)

Added one full-core differential check (`verif/tb_sxrv_diff.sv`, 175 -> **177
checks**) that keeps the whole Softmax chain in vector registers after loading
the row: `vfredmax.vs` with a `-inf` seed, `vrgather.vv` to broadcast the
maximum, `vfsub.vv`, `vsfu.exp`, `vfredosum.vs` with a zero seed,
`vrgather.vv` to broadcast the denominator, `vsfu.rcp` and `vfmul.vv`.  Only
the 16-element FP32 input row and final 16-element output touch memory.  Against
a binary64 reference over x_i = -2 + 0.25i, the measured maximum absolute error
is **2.980e-07** and the total mass is **1.000000705**; the checks require both
within 1e-4.  This is milestone 1 of the GEMM+Softmax plan; the matrix
accumulator-to-RVV and online-softmax double-buffer milestones remain follow-on
integration work.

## 21.38 RAT/VIQ group-rename synthesis breakdown and parallel group overlap

Generic-gate synthesis slices (`ppa/flows/rename_group_generic.py`, output
`ppa/results/rename_group_generic.csv`, host Yosys read_slang + ``techmap`` + LTP)
measure the LMUL=8 group structures separately from the full top:

| slice | cells | FFs | logic levels |
| --- | ---: | ---: | ---: |
| `sxrv_rat` full | 111 802 | 704 | 1 975 |
| `rat_lookup_alloc_wrap` (commit/free/flush tied off) | 51 020 | 448 | 1 938 |
| `rat_free_flush_wrap` (lookup/remap tied off) | 88 523 | 448 | 1 975 |
| `group_overlap_wrap` (one 8x8 group pair, before fix) | 3 511 | 0 | 967 |
| `group_overlap_wrap` (after parallel OR reduction) | 1 269 | 0 | 14 |

The RAT slices are overlap-inclusive (both retain the free-list priority chain),
so they are not additive; the full RAT row is the reference.  The serial RAT
allocation priority loop is now the obvious next timing target (1 938-1 975
generic levels).

The VIQ's `prg_overlaps` function used an early `return 1` inside the nested
8x8 loop; Yosys compiled that into a 64-term priority mux chain (967 levels for
one pair).  It now forms all 64 comparisons in parallel into a packed vector
and returns a single reduction OR: the leaf drops to **1 269 cells and 14
levels**, a 2.8x area reduction and 69x depth reduction with identical
behaviour.  The VIQ ready-scan slice (`viq_ready_wrap`, queue state live, dispatch outputs
observed) synthesises to 66 789 cells / 2 713 FFs / 179 levels at `DEPTH=4`
and 990 196 cells / 10 793 FFs / 808 levels at the shipped `DEPTH=16`; the
quadratic group scan dominates the queue, while the leaf's parallel-overlap fix
removes the serialized 64-term priority chain per pair.  This is the PPA
evidence for keeping the direct 8x8 compare for the leaf and considering a
stored destination bitmap only after target-node STA; the RAT allocator
prefix/tree change and a queue-ready scan with shared group bitmaps are the
larger timing opportunities.

Focused verification after this step: differential 177/0 (including the
single-row VRF Softmax error/mass checks); sequencer 349/0; `sim-lmul` 104/0;
`sim-fp8cvt` 103/0; `sim-shim` 83/0; `soc-vs` 12/0; SoC smoke 25/0, stream
11/0 and gather 11/0; `make overlay` verifies all 7 patches; `make anchors`
passes all 6 anchors; `make lint` clean; `make drivers` 64 modules;
`make tc-encodings` 103/103; `make gen-check` clean; `make ppa-check` clean;
`ppa/flows/rename_group_generic.py` reproduced all 6 slice rows.

Remaining boundaries after this step: the nonzero-vstart trap-handler
re-execution and precise ordering between vector faults and asynchronous
scalar interrupts still need the vector fault channel wired into CVA6's
commit-stage fault gate; the RAT serial priority allocator remains the largest
generic-depth item (1 938-1 975 levels) and a stored group-bitmap VIQ ready
scan is deferred until target-node STA; GEMM+Softmax milestones 2 and 3
(matrix accumulator directly into RVV Softmax, then online Softmax with
double-buffered matrix stream) remain follow-on integration.

## 21.39 Precise vector-fault commit gate, nonzero-vstart loading and SoC trap acceptance

The precise-fault half of the CVA6 commit boundary is now wired.  The sequencer exports
`retire_done_valid_o`/`retire_done_id_o` beside the fault channel, and overlay patch
`0008-vector-fault-gate.patch` carries the fault and done channels through the shim and
`cva6_pipeline` into `commit_stage`.  A CVXIF instruction is held at the commit head
until the sequencer retires it or reports a fault; per-transaction done/fault tables
keep a younger vector fault pending while an older scalar instruction commits, and when
the faulting entry reaches the head the gate suppresses `commit_ack_o` and raises
`exception_o` with the entry's own PC and the sequencer's `cause`/`tval`.  The sequencer
still commits the reported `vstart` in its architectural CSR, so a trap handler can read
it with `csrr vstart` and resume the instruction.  A full pipeline redirect
(`flush_ctrl_ex`) is exported and registered before killing the shim queue, avoiding a
combinational loop through the retire gate; `commit_stage` clears its per-id tables on
the same flush.

On the memory side, HBLSU now honours load `vstart`: per-pass/per-lane prestart
boundaries keep prestart elements out of the transfer, leave their fill strobes off and
force the completion engine to copy them from the old destination mapping regardless of
`vma`/`vta`; translation ranges and fault `vstart` include the pass and active-element
offset.  A read `RRESP` error (SLVERR/DECERR) is no longer a simulation assertion: the
unit latches the first failing beat's virtual address and restart element, quiesces all
outstanding bursts, and completes with a precise cause-5 load access fault.  Write-side
prestart and store bus-error conversion remain boundaries.

`verif/toolchain/soc/soc_trap.S` (`make soc-trap`) exercises the full path on the
patched CVA6 + Aurora SoC.  It runs a 256-element `vle64` from a base whose lanes 0/1
are inside the 16 MiB memory model and whose lane 2 starts at `0x8100_0000`; the read
error traps with cause 5, `tval = 0x8100_0000`, `vstart = 128`.  The handler changes the
base to make lanes 2/3 address valid NEW data, keeps `vstart` for the retry, and the
re-executed load preserves elements 0..127 from OLD while loading 128..255 from NEW.
The same program checks ordering in both directions: a younger illegal scalar behind
the vector load traps second (`cause` log `5,2`), and an older illegal scalar before a
second vector load traps first (`2,5`).  The testbench verifies the four-entry trap log,
the two vector-fault pulses, the final 256-element array through the memory back door
and no failure code: **21 checks, 0 errors, 1153 cycles** (`faults=2`).  Existing SoC
regressions remain green: `soc-sim` 25/0 (699 cycles), `soc-vs` 12/0 (1 321 cycles),
`soc-stream` 11/0 (1 366 cycles) and `soc-gather` 11/0 (5 263 cycles).  Holding scalar
commit behind CVXIF retirement costs these kernels some latency (the gate is the
correctness boundary; decoupled speculative scalar commit is a later optimisation).

## 21.40 GEMM+Softmax milestone 2: matrix accumulator through vmread into VRF Softmax

Added a full-core differential (`verif/tb_sxrv_diff.sv`, 177 -> **180 checks**) that
seeds matrix accumulator 3 half 0 from 32 FP32 words with `vmwrite.v`, reads the
committed accumulator back into VRF with `vmread.v` (verified to emit no AXI traffic),
and runs the single-row Softmax chain on the first eight elements of the destination
register entirely in the VRF.  No intermediate matrix writeback to memory occurs; only
the final normalized row is stored.  Against the eight-element FP32 reference the
measured maximum absolute error is **5.662e-07** and the total mass **1.000002194**
(checks require both within 1e-4).  This is milestone 2 of the GEMM+Softmax plan;
milestone 3 (online Softmax with a double-buffered matrix stream) remains follow-on
integration.

Focused verification after this step: differential 180/0; core 918/0, lane 166/0,
HBLSU 389/0 at three ST_FIFO depths, HOLSU 107/0, sequencer 349/0, peripherals 66/0,
PTW 46/0, xlate 35/0, mask unit 27/0, HBLSU AR 40/0; `sim-lmul` 104/0; `sim-fp8cvt`
103/0; `sim-shim` 83/0; `soc-trap` 21/0; `soc-vs` 12/0; `soc-sim` 25/0, `soc-stream`
11/0, `soc-gather` 11/0; `make overlay` verifies all 8 patches; `make anchors` passes
all 6 anchors; `make lint` clean; `make drivers` 64 modules; `make tc-encodings`
103/103; `make gen-check` clean; `make ppa-check` clean; `make area` passes.

Remaining boundaries after this step: precise ordering against asynchronous interrupts
(and branch-mispredict killing of speculative vector entries) still needs interrupt
integration beyond the scalar-exception ordering proven here; HBLSU store prestart and
write bus-error faults are not yet converted; the RAT serial allocator and a stored
group-bitmap VIQ ready scan remain the documented PPA timing targets; Softmax milestone
3 (online Softmax with double-buffered matrix stream) remains follow-on work.

## 21.41 Interrupt/fault ordering, same-cycle VIQ kill and mispredicted redirects

The prior step proved ordering between vector faults and scalar exceptions, but two gaps
remained: a pending external interrupt sampled on a vector instruction was silently
dropped, and a speculative VIQ entry could dispatch/retire on the same edge a non-vector
trap was taken.  Overlay patch `0009-interrupt-order-and-trap-kill.patch` closes both,
and `verif/toolchain/soc/soc_irq.S` (`make soc-irq`) exercises the whole path.

The interrupt loss was in the OP-V/vector-CSR passthrough: patch 0001 cleared
`decoded_instruction.ex.valid` unconditionally, erasing an interrupt (or fetch exception)
the decoder attached to the vector instruction itself.  Patch 0009 keeps any decoder-set
exception/cause/tval intact, applies the VS=Off illegal-instruction check only when no
decoder exception already owns the entry, and writes the vector-memory marker to
`ex.tval` only in the no-exception case.  A pending interrupt at a vector PC now traps on
that PC before the instruction reaches the sequencer; on `mret` the vector instruction
re-executes normally.

The speculative-VIQ race was exposed by the same-cycle flush experiment: a VIQ entry
could still present `disp_valid_o` during the cycle the queue was being flushed, so a
vector load accepted on a CSR-redirect/trap edge reached HBLSU and completed after its
queue entry was gone (tripping HBLSU's completion-invariant check on the synthetic kill
path).  `sxrv_viq` now gates `disp_valid_o`/`disp_fire_o` with `!flush_i`, so no entry
dispatches in a kill cycle.  On the CVA6 side, `commit_stage` exports `sxrv_trap_o`
(commit-head decoder/interrupt or CSR exception, excluding vector faults and
`SpeculativeSb`-dropped entries) and the pipeline exports `sxrv_redirect_o`
(fence/CSR side-effect/`eret`/debug), both sequencer-independent; `cva6.sv` ORs them
into the shim's flush in the same cycle.  Vector faults stay on the registered
`flush_ctrl_ex` path so a fault pulse cannot loop back through its own retire gate.
`exception_handling` also explicitly refuses to accept a trap while a CVXIF head is
waiting for its sequencer retirement/fault.  Branch-mispredict redirects deliberately do
not flush older VIQ entries: CV-X-IF cannot issue on issue port 1 and issue is
suppressed during the mispredict resolution cycle, so no speculative vector entry can
exist behind the mispredicted branch while older in-flight vectors must survive.

`soc_irq.S` has four sections and logs five traps at `0x8000_1040`:
1. MEIP is pending from reset when `mstatus.MIE` is set; the first vector load
   (`vec_irq1`, `vle64.v v1,(a0)`) is interrupted at decode (cause
   `0x800000000000000B`, mepc `vec_irq1`, vstart 0), then after the handler returns the
   load faults (cause 5, tval `0x8100_0000`, vstart 128) and resumes from vstart 128
   preserving prestart elements with the redirected base.
2. `vec_irq2` is accepted into the VIQ first; the bench asserts MEIP when the load is
   accepted.  The older vector fault wins (cause 5 logged first, vstart 128); after the
   handler's `mret` the pending interrupt traps on the same retry PC
   (`vec_irq2`, vstart still 128), then the bench drops MEIP on the interrupt trap and
   the second retry succeeds.
3. Four 256-element loads precede a scalar illegal (`.word 0`) with a
   `vadd.vv v5,v1,v2` behind it.  With `+lat=16` the older HBLSU load outlasts the VFU
   add, so the add is completed and ready at the VIQ head on the trap edge; the bench
   checks that a ready entry existed at the scalar-trap edge, that `retire_fire` was
   zero on that edge, and the handler stores the architectural `v5` to `0x8000_7000` to
   confirm the old sentinel mapping was committed rather than the speculative add.
4. A `jalr` (BTB cold) mispredicts while `vle64.v v4,(t1)` is in flight; the older
   vector result is stored to `0x8000_5000`, while a wrong-path `vse64.v v1,(t3)`
   immediately after the `jalr` never writes `0x8000_5C00`.  The bench also verifies a
   mispredicted branch was observed.

Trap log checks: `[interrupt@vec_irq1, cause5@vec_irq1(vstart 128),
cause5@vec_irq2(vstart 128), interrupt@vec_irq2(vstart 128), cause2@scalar_trap]`.
All three 256-element output arrays match their expected old/new values, the wrong-path
region is zero and the captured scratch array is the OLD sentinel.  Result:
**41 checks, 0 errors, 3191 cycles** (`accepts=33 dispatches=18 faults=2`, two interrupt
traps, one mispredicted redirect, one ready-at-trap-edge killed entry and zero
retired-at-trap entries).  Existing SoC regressions stay at their previous counts:
`soc-sim` 25/0 (699 cycles), `soc-vs` 12/0 (1321 cycles), `soc-stream` 11/0 (1366
cycles), `soc-gather` 11/0 (5263 cycles), `soc-trap` 21/0 (1153 cycles).
`scripts/build_soc_prog.sh` now passes `-fno-pic -fno-pie -no-pie -Wl,--build-id=none`
so a distro `riscv64-linux-gnu-gcc` produces a compact bare-metal image (otherwise the
build-id note at VMA 0x10000 makes `objcopy -O binary` emit a 2 GiB file).

Focused verification after this step: full `make sim` 918/0 (sequencer 349/0,
peripherals 66/0, lane 166/0, groupscore 56/0, PTW 46/0, xlate 35/0, mask unit 27/0,
HBLSU AR 40/0, HBLSU 389/0 at three ST_FIFO depths, HOLSU 107/0, core 703/0 and
918/0); `sim-diff` 180/0; `sim-lmul` 104/0; `sim-fp8cvt` 103/0; `sim-shim` 83/0;
`soc-irq` 41/0; `soc-sim` 25/0, `soc-vs` 12/0, `soc-stream` 11/0, `soc-gather` 11/0,
`soc-trap` 21/0; `make overlay` verifies all 9 patches; `make anchors` passes all 6
anchors; `make lint` clean; `make drivers` 64 modules; `make tc-encodings` 103/103;
`make gen-check` clean; `make ppa-check` clean; `make area` passes.

Remaining boundaries after this step: an older scalar fault that resolves only after
younger vector entries have already retired (for example a long scalar load/page fault)
is still not rolled back; only traps that reach commit before the speculative entry
retires are killed here.  HBLSU store prestart and write-bus-error faults remain
unconverted.  A CV-X-IF rejected-issue writeback can collide with a returning scalar
result on CVA6's single X writeback port (observed while building section 3; the test
schedules the illegal past the pending `vsetvli` result rather than fixing the upstream
collision).  The RAT serial allocator, stored group-bitmap VIQ ready scan and
target-node STA of the CSA multiplier, SFU/cross-lane shared-port optimization, and
GEMM+Softmax milestone 3 (online Softmax + double-buffered matrix stream) remain the
next performance/architecture items.


## 21.42 GEMM+Softmax milestone 3: online Softmax across a double-buffered FP8 matrix stream

`verif/tb_sxrv_diff.sv` now carries the three-panel acceptance (`180 -> 189 checks`),
and the matrix-stream descriptor validator in `rtl/sxrv/sxrv_mx_stream.sv` accepts
`MXF_FP8` (3) beside `MXF_INT8` (4).  The feed already expands each packed byte into the
low byte of a 32-bit operand word (the upper bytes decode as FP8 zero), so the existing
FP8 FEDP rail produces a binary32 accumulator and no new matrix datapath was required.

The differential bench attaches the DMA AXI master to a second 256 KiB AXI RAM holding
three stream descriptors and the packed E4M3 A/B panels (four K=4 blocks per panel, K=16
per panel).  Each panel is produced into accumulator 3 by
`mxstream.start -> 4 x vmmacc.s -> mxstream.wait`, read into the VRF with two `vmread`
half-tiles, and folded into an 8-row online Softmax whose running state stays in the
VRF: v1..v8 hold row maxima, v9..v16 row sums, v17..v24 24-column row outputs, v25/v26
the two half-tiles, v27..v29 temporaries, v30 `vid`, v31 zero, and v0 the current
8-column segment mask.  For each row the chain is `vfredmax` seeded with the running
maximum, `exp(old_m - new_m)` broadcast over 32 lanes to rescale the accumulated outputs
and sums, `exp(x - new_m)`, `vfredosum` into the running sum, then `vslideup` plus
vma=0 masked integer `vadd` to insert the eight new exponentials into the right column
segment while preserving every earlier panel.  After the third panel `vsfu.rcp` and
`vfmul` normalize each row in place.  The only vector-memory transaction in the whole
sequence is the final 8 x 24 store (one 96-byte row inside each 64-byte-aligned 128-byte
slot); the panel loop recorded zero vector AR/AW handshakes and the slot padding and
guard words retained their sentinels.

The reference decodes the identical FP8 bytes, forms each panel score in binary64, runs
the same online recurrence (max, rescale, sum) across all three panels and normalizes.
Measured: **max absolute error 1.661e-06**, **max row-mass error 5.801e-06**, scale
range `[0.0821, 1.0]` with 16 nontrivial updates (every row's two later panels), 12
logical stream blocks, 24 feed commits, 48 FEDP-active cycles and **54 cycles of
DMA/MXU busy overlap**.  The checks cover no fault, no intermediate vector memory
traffic, stream block/commit/FEDP counts, overlap > 0, nontrivial rescaling in the
reference, output accuracy, per-row mass, sentinel/padding preservation and final store
completion.

Two test-authoring faults were caught by the machine and are worth recording: a
`vrgather.vx` with `vd == vs2` is an illegal register-group encoding and faults precisely
(the first pass had tried to broadcast in place), and a 96-byte row stride put row 1 at
`...F460`, which fails the AXI model's beat-alignment assertion; the fixes use a distinct
temporary for the broadcast and a 128-byte aligned output stride.  Focused verification
after this step: `make sim-diff` **189/0** (the new block adds 9 checks and the full
differential run takes about 7m26s wall on the simulation core); `make lint` clean;
`make overlay` verifies all 9 patches; `make anchors` passes all 6 anchors;
`make gen-check` clean; `make sim` remains **918/0** (sequencer 349/0, peripherals
66/0, lane 166/0, groupscore 56/0, PTW 46/0, xlate 35/0, mask unit 27/0, HBLSU AR
40/0, HBLSU 389/0 at the three ST_FIFO depths, HOLSU 107/0, core 703/0 and 918/0) and
`make sim-mx` passes all eight matrix/DMA benches (its last feed bench is 43/0).

Remaining boundaries after this step: milestone 3 is verified as a software-visible
instruction sequence over the existing matrix-stream and VFU/SFU engines, not as a fused
background-epilogue hardware path: each panel's online update runs after the stream
wait, while the double-buffered overlap measured here is DMA versus MXU inside the
panel's K blocks.  The remaining roadmap items are target-process STA of `MUL_IMPL=0`
(segmented) versus `MUL_IMPL=1` (CSA) for WNS/TNS, power and reachable frequency at the
target SDC and register boundary before changing the default, and SFU/cross-lane
shared-port optimization (the VFU/SFU/permutation VRF read and write port arbitration).
Earlier boundaries still stand: an older scalar fault that resolves after younger vector
retirement is not rolled back, HBLSU store prestart/write-bus faults are not converted, a
rejected-issue CV-X-IF writeback can collide with a returning scalar result, and the RAT
serial allocator and stored group-bitmap VIQ ready scan await target-node timing.

## 21.43 SFU/cross-lane shared-port concurrency and dedicated groupscore slot

Before this section, the in-lane SFU and the VFU cross-lane engines
(`narrow`/`widen`/`perm`/FP8 conversion) shared each lane's dedicated SFU read
port and `wr2` write port, and the backend serialised the two whole operations
(`sxrv_backend`: an engine offer waited on every SFU busy and an SFU offer
waited on every engine busy).  T58 in `verif/tb_sxrv_core.sv` recorded that
boundary directly: the eight-pair mixed narrow/SFU kernel produced **3844**
narrow/SFU contention cycles and **3844** all-engine/SFU cycles.

The shared port is now arbitrated per cycle instead of owned by one
whole-operation gate.  In `rtl/sxrv/sxrv_lane.sv`:

* the engine channel (`eng_active = cvt || narrow || widen || perm`) and the
  in-lane SFU arithmetic engine (`sfu_busy_int`) present independent read and
  write requests, each already gated by its own groupscore source-readiness
  query (q5 for the engine, q6 for the SFU; `NQ` rises from 6 to 7);
* each port round-robins the two requesters (`rd_turn_q`, `wr_turn_q`); a
  denied or unready requester simply retries, matching the engines' existing
  `rd_accept`/`wr_accept` handshakes.  The `wr2` address is selected from the
  granted requester (`eng_dst_b` vs. the SFU destination);
* the one-cycle read return is tagged by `rd_owner_q`, so
  `cvt_rd_valid`/`sfu_rd_valid` and their data ports split the shared read
  response without adding a second read port; and
* flush resets the arbiter turn and ownership state.

Destination readiness needed one more lifetime producer at the same time.  The
VFU engine keeps groupscore producer port B (`start_b`/`wr_b`/`finish_b`),
while SFU arithmetic starts, writes and finishes on the new port C.  The first
implementation gave port C a full live-set column (7 allocators, extra
slot-matching counters): at sky130 host mapping that cost **37.1 kGE/lane**
(22 146 cells, 400 FF) against **26.8 kGE/lane** (15 583 cells, 400 FF) before
the change.  Because an in-lane SFU arithmetic engine has at most one operation
in flight, `rtl/sxrv/sxrv_groupscore.sv` instead keeps one dedicated
`{c_vld_q, c_tag_q, c_cnt_q}` slot outside the live-set slot array.  That slot
joins the query match/count mux, advances its own frontier with the existing
`step` function, participates in the write-without-dispatch fallback, and is
released on `finish_c` or frontier saturation; `started_q` observes C first
writes, clears and finishes.  No allocator is added (`NALLOC` remains 6) and
`SLOTS` is unchanged.  The resulting groupscore cost is **34.1 kGE/lane**
(20 221 cells, 414 FF), +7.3 kGE (+27.2%) and +14 FF over the pre-change row,
saving 3.0 kGE/lane versus the generic third column.  `ppa/results/asic_ppa.csv`
is updated; the remaining cost is the added query port and slot comparators.

In `rtl/sxrv/sxrv_backend.sv`, Path B (`SFU_MODE = PWL`) now:

* lets PWL arithmetic/table SFU offers overlap narrow/widen/permutation engine
  operation through the lane arbiter;
* keeps FP8 conversions serialised against narrow/widen/permutation in both
  directions because a conversion occupies both the SFU controller and the VFU
  engine channel, with the existing port-0 priority for a same-cycle offer;
  `rtl/sxrv/sxrv_sfu.sv` exports a registered `busy_cvt_o =
  busy_q && sfu_op_is_cvt(op_q)` so the backend gate does not form a
  combinational loop through the request decode (the first attempt failed
  lint with `UNOPTFLAT`); and
* leaves Path A (`MICRO`) on the old serialised gates, since Path A SFU and
  VFU share the lane's packed FP macro.  Table load/select still excludes
  engines and memory units as before.

**Verification.**  `verif/tb_sxrv_groupscore.sv` ties the new C inputs off and
stays at **56/0**.  T58 keeps the masked/unmasked kernel checks and the
prefetch-cache statistics unchanged (memory kernel 933 vs 875 cycles, 32-add
compute kernel 1251 vs 1219, 40 masked ops/39 hits/1 window, drain conflicts
0) and now uses a real FP32 SFU source plus a SEW64-loaded EMUL=2 narrowing
source.  It checks the concurrent narrow result row is all zero, the
concurrent `vsfu.exp` result meets the P=12/A=15 bound, and a second
widen/SFU kernel completes with a balanced free list (`free_pr == 32`) and
positive engine/SFU overlap.  Measured in that run: **narrow/SFU contention
382 cycles, all-engine/SFU contention 382 cycles** (down from 3844 each,
−90.1%), with `mixed_cycles = 3605` for the eight-pair narrow/SFU kernel.
Full `make sim` is **921/0** (three new T58 checks: core 703/0 and 921/0,
lane 166/0, groupscore 56/0, sequencer 349/0, HBLSU 389/0 at three ST_FIFO
depths, HOLSU 107/0); `sim-diff` 189/0; `sim-fp8cvt` 103/0; `make lint`
clean; `make drivers` 64 modules; `make ppa-check` 24 rows/0 failures;
`make overlay` 9 patches; `make anchors` 6; `make gen-check` clean.

**Tradeoff and remaining boundary.**  The +7.3 kGE/lane groupscore cost and
the per-lane 2:1 read/write port muxes are the PPA price of PWL SFU/VFU
concurrency; Path A remains serialised, and a conversion still blocks
cross-lane engines for its full lifetime.  The repository contains only open
PDKs (`sky130`, `gf180`, `ihp-sg13g2`) and the FPGA XDC
(`ppa/constraints/sxrv_fpga.xdc`); no target-process Liberty/SDC exists, so
target-node WNS/TNS, power and reachable frequency for the new shared-port
mux/arbitration path (and for `MUL_IMPL=0` versus CSA, which remains on the
default segmented multiplier) cannot be run here.  The sky130 host numbers
above are mapping evidence and a relative area cost, not target-stack STA.
The RAT serial allocator and stored group-bitmap VIQ ready scan likewise
remain target-node timing items.

## 21.44 Parallel RAT allocation and VIQ dependency bitmaps

Section 21.38 named two structural paths as the generic-depth outliers: the
RAT's serial first-free allocator (1 938-1 975 levels) and the VIQ's
quadratic group-overlap scan (808 levels at `DEPTH=16`).  Both are now
rebuilt.  The rule followed here is that a generic level count locates a
structural problem and is never a frequency number: the repository still has
no target-process Liberty/SDC, so the numbers below are host-mapping evidence
for *shape*, not timing.

### 21.44.1 The RAT allocates every member at once

`rtl/sxrv/sxrv_rat.sv` no longer walks the free list.  The old allocator was a
single serial priority scan over all `PHYS` bits, repeated for each requested
member, so an LMUL=8 group cost 8 x 192 chained compare/select steps.  The
replacement computes the *global rank* of every free bit in parallel and
selects by rank:

1. the free bitmap is padded to a multiple of 8 and split into 8-bit blocks;
2. each block's popcount and each bit's *local* rank (popcount of the bits
   below it inside the block) come from three-level 8-bit adder trees;
3. a Kogge-Stone inclusive prefix sum over the block counts gives each block's
   base offset;
4. `rank[p] = block_base[p/8] + local_rank[p/8][p%8]` is the position of bit
   `p` in the ascending order of free bits;
5. ranks 0..7 are each matched to a one-hot mask and OR-encoded into the
   physical-id field, so the eight members come out of one allocation.

The result is bit-identical to consuming the first *N* free positions in
ascending order, which is what the architecture requires (a group's members
must be ascending and contiguous in the free order), but the depth is now
logarithmic in `PHYS` instead of linear.  `free_count_o` reuses the same
popcount and prefix tree, so the PMU counter can no longer disagree with the
allocator.

The equivalence is not asserted by inspection: `verif/tb_sxrv_rat_alloc.sv`
(`make sim-rat`) drives the allocator directly against a reference model of the
free list and checks, for every allocation, the exact physical id of every
member, `alloc_ok_o` against the model's free count, `free_count_o` and
`arch_bm_o` against the model, the exhaustion case, a single high-index hole,
group frees, flush recovery and the remap/commit interaction.  **36 checks,
0 errors.**

### 21.44.2 The VIQ tracks dependencies in bitmaps

`rtl/sxrv/sxrv_viq.sv` no longer compares groups pairwise to decide whether a
consumer must wait.  Every entry now carries two `PHYS`-bit bitmaps:

* `dst_bm_q` - the physical registers that entry will produce;
* `wait_bm_q` - the physical registers that entry is still waiting for.

At push time the consumer's wait bitmap is captured once: the intersection of
its source bitmap with the destination bitmap of every older live producer,
plus the conservative architectural-v0 dependency of a masked operation whose
mask producer writes `v0`.  The release rules are then bitmap operations
rather than scans:

* a producer's completion contributes its `dst_bm_q` to a per-cycle
  `completed_bm_c`, which clears the matching bits of every consumer's
  `wait_bm_q`;
* a producer that has dispatched but has not completed can still *chain* to a
  consumer (same `vl` key, no mask, no widening, not the indexed unit), and the
  chain contributes the producer's `dst_bm_q` to that consumer's wake bitmap;
* a consumer is dispatchable when its `wait_bm_q` is empty.

The completion bitmap is forwarded in the cycle the completion arrives
(`done_valid_i` -> `completed_now_c`).  Without that forward the registered
wait bitmap would add a full cycle to *every* RAW release relative to the
dynamic scan it replaces: a completion at *t* would make the consumer eligible
at *t+2* instead of *t+1*.

`PHYS` is a parameter, defaulting to `sxrv_pkg::VRF_PHYS_SIM` (64, the Phase-1
rename width); `rtl/sxrv/sxrv_sequencer.sv` passes its own `PHYS` down, so the
die parameters raise the bitmap width with the RAT rather than silently
truncating it.  A physical id outside `PHYS` is dropped by the bitmap
conversion, which is safe only because the queue asserts that no two live
vector-producing entries share a physical destination bit; that assertion is
now part of the RTL.

The remaining serial scans in the queue (the age-min and fence searches) were
also structural outliers, and they are rewritten rather than left as
`DEPTH`-deep mux chains:

* `rot_mask` rotates the live window into age order and `first1` selects its
  first set bit.  `first1` uses a doubling prefix-OR (log2 depth) rather than a
  running `seen` accumulator (`DEPTH` depth);
* `enc1hot` is a bitwise-OR one-hot encoder instead of a priority chain;
* `age` is a barrel-rotated shift register instead of a comparator chain.

One real bug was found by this rewrite: the doubling prefix-OR's window
condition must be `k >= 2^s`, not `k >= 2^(s+1)`.  The wrong condition left
the middle of the window without a prefix and made the queue report that a
fence in slot 4 was not covered by the barrier.

### 21.44.3 Measured generic mapping

`ppa/flows/rename_group_generic.py` (host Yosys read_slang + `techmap` + LTP)
reproduces the same six slices as section 21.38:

| slice | cells | FFs | logic levels | before |
| --- | ---: | ---: | ---: | ---: |
| `sxrv_rat` full | 95 494 | 704 | **110** | 111 802 / 704 / 1 975 |
| `rat_lookup_alloc_wrap` | 37 902 | 448 | **73** | 51 020 / 448 / 1 938 |
| `rat_free_flush_wrap` | 72 215 | 448 | **110** | 88 523 / 448 / 1 975 |
| `group_overlap_wrap` | 1 269 | 0 | 14 | 3 511 / 0 / 967 (pre-fix) |
| `viq_ready_wrap_d4` | 40 649 | 3 221 | **102** | 66 789 / 2 713 / 179 |
| `viq_ready_wrap_d16` | 173 122 | 12 825 | **174** | 990 196 / 10 793 / 808 |
| `viq_ready_wrap_d16_p192` (die-scale `PHYS` = 192) | 306 914 | 16 921 | 174 | — |

The RAT depth falls by a factor of 18 (1 975 -> 110 levels) and the D16 queue
slice by a factor of 4.6 (808 -> 174), with the D16 area falling from 990 k to
173 k cells.  The queue's flip-flop count *rises* (10 793 -> 12 825): the
bitmaps are state, and at `D16` the two 64-bit-per-entry bitmaps cost more
registers than the priority mux they replace.  That is the honest trade: the
rewrite buys depth with area and state.

**The die-scale row.**  The queue's bitmaps are as wide as the rename file, so
the shipped `PHYS` is 192 and the default 64 is the Phase-1 width.  The last
row measures the wrapper with `PHYS = 192`: 306 914 cells, 16 921 FFs and
**the same 174 levels** as the 64-bit row.  The width therefore costs area and
registers (1.8x cells, 1.3x FFs over the 64-bit row) but no depth, which is
the point of making the dependency state a bitmap rather than a scan: the
scan's depth grew with the rename width, the bitmap's does not.

### 21.44.4 Verification

Focused benches: `make sim-rat` 36/0 (allocator against the reference free
list), `make sim-viq` 27/0 (RAW release latency, chaining, mask dependency,
memory issue order, matrix accumulator order, flush, store-at-head, no shared
physical destination), `make sim-lmul` 104/0 (grouping and rollback through the
sequencer-facing model) and `tb_sxrv_sequencer` 349/0 (the queue inside the
front end).  Full-core regressions: `make sim-int-core` (lane 166/0, core
921/0, differential 189/0) and `make sim-fp8cvt` 103/0.

**Remaining boundaries.**  The target-node timing question is open for the
same reason as everywhere else in this chapter: no target Liberty/SDC exists
here, so the level counts above are structure evidence only.  The `D16` row
uses the Phase-1 64-bit `PHYS` and the `D16_p192` row the die-scale 192-bit
one; neither is a target-stack timing number.  The VIQ's dependency bitmap
assumes one live producer per physical register, which the RTL now asserts;
a design that allowed two live producers of one register would need a
multi-writer bitmap and is out of scope here.

## 21.45 GEMM+Softmax milestone 4: attention with a resident output accumulator

`verif/tb_sxrv_mx_attn.sv` (new, built by `make sim-mx-attn`, kept out of `make check`
like `sim-core32` because it elaborates the eight-lane die geometry) runs a complete
attention kernel on the MXU and the RVV/SFU engines with **no RTL change and no new
instruction**: eight queries, twenty-four keys in three chunks of eight, head dimension
eight, value dimension eight, all in TF32.

### 21.45.1 What the program does

The kernel is the textbook online attention, written so that the probability matrix is
never materialized.  Only three things are kept: the running maximum `m`, the running
sum `l` (eight numbers, one per query) and a **resident output accumulator** `O` that
survives from the first chunk to the last.  The only probability block that ever exists
is the 8 x 8 block of the chunk in hand, and it is consumed by the matrix unit as soon
as it has been written.

Per key chunk:

1. **Four explicit panel descriptors.**  `dma.2d` moves `K^T` into the A0 panel buffer,
   `Q^T` into B0, the chunk's probability block into A1 and `V` into B1 - one descriptor
   each, 32-byte destination stride, 64-byte source stride, four-byte elements.  The
   panel window is decoded from bits [11:10] of the destination offset, so the four
   buffers are addressed by the descriptor itself.
2. **The score tile.**  `vmmacc.k8` with the panel bit selecting the buffer pair computes
   `C[key][query] = K . Q^T` in TF32 into a *cold* accumulator id, one per chunk, so each
   chunk's pass starts from the zeroed SRAM home.
3. **The readback and the online Softmax.**  Two `vmread`s bring the two half-tiles into
   the VRF.  `vfredmax` (seed = the running maximum) reduces the tile to one shared
   scalar, `vsfu.exp` produces the rescale factor `exp(m_old - m_new)` and the
   probabilities `exp(score - m_new)`, and a two-step slide/add butterfly over each
   half-tile reduces the eight rows to the eight per-query chunk sums, which are added
   into `l`.
4. **The value product.**  The probability block is written to memory as eight rows of
   eight elements - the panel row of key *k* is exactly elements `8k..8k+7`, so the A1
   panel needs no transpose - and the value pass `vmmacc.k8` accumulates
   `O[query][value] += P . V` into the **resident** accumulator.  Between chunks the
   accumulator is read back, multiplied by the shared rescale factor and written back
   with two copy-on-write `vmwrite`s, and the resident version is what the next chunk
   adds to.

The score tile is *key major* (`C[key][query]`).  That orientation is what makes the P
block a panel row for free; its cost is that the running maximum is one scalar for the
whole tile instead of one per query.  With a shared shift `exp(s - m)` is
mathematically identical for every query, so the chunk sum is eight numbers rather than
eight vectors and the accumulator rescale is a plain scalar multiply rather than a
per-row factor gather.

### 21.45.2 The slot discipline

There are two shadow slots and eight accumulators, and the schedule is what fits the
accumulator into them.  The cold score accumulator takes a free slot and is flushed back
to SRAM once its tile has been read (which frees the slot); the resident output
accumulator holds the other one; the two copy-on-write `vmwrite`s of the rescaled
accumulator each need a free slot of their own, and the `fence` between them is what
publishes the first version.  The value pass then takes the slot the first `vmwrite`
released.  The bench never has three live versions, and the tile map's
`start_ready_o` (one pending version at a time) is respected by construction.

### 21.45.3 The precision cost of the TF32 panel

The matrix unit reads a panel as binary32 with thirteen mantissa bits ignored, so the
probabilities that enter the value product are the TF32 truncation of the exponentials:
a relative error of 2^-11 on each probability.  The reference models exactly that
truncation - it is not a tolerance that hides the effect, it is the same operation the
hardware performs - and the running sum `l` is *not* truncated, because the Softmax
accumulated the exponentials in the vector register before the matrix unit ever saw
them.  Measured on the bench: **max |P error| 1.201e-06** against the binary64
reference exponentials (the SFU's published bound is 2^-12 relative) and **max |output
error| 2.689e-05** against the binary64 online-Softmax reference.

### 21.45.4 What the bench proves, and what it caught

Thirteen checks, zero errors: the score tile equals the exact integer reference (the
test data are small integers, so the TF32 dot product is exact), the probability block
matches the reference exponentials, the normalized output matches the online-Softmax
reference, the guard words around the output block were not written, the program ran
without a fault, every instruction was accepted, the panel frontend committed twelve
panels and aborted none, the copy engine and the matrix unit overlapped (52 cycles),
the bridge moved bytes, and the reference needed a rescale in the later chunks.  Total
143 999 cycles.

Two faults in the bench itself were worth recording, because both are silent and both
are easy to repeat:

* **The panel sources must hold binary32 bit patterns, not integers.**  The matrix unit
  reads a panel as binary32, so the integer 1 written as `0x00000001` is a denormal
  (flushed to zero) and the integer -2 written as `0xFFFFFFFE` is a NaN.  The score
  tile came back as a mixture of zeros and saturated maxima (`0x7F7FFFFF`) instead of
  the exact dot products it was supposed to be, while every panel, commit and overlap
  counter still looked healthy.
* **The memory word is 64 bits wide and the elements are 4 bytes apart.**  A 64-bit
  backdoor write of `{32'd0, value}` puts the value in the *high* half of the word, so
  two neighbouring elements collide and one of them is lost - the panel then carries a
  value every other element, which is a plausible-looking array of the right shape and
  the wrong numbers.  The image is written with a read-modify-write of the 64-bit word.

Two faults in the *checks* were of the same family: the score tile holds binary32, so
the comparison is on the value and not on the bit pattern, and `pk32` returns a 32-bit
half in the low word, so the sentinel comparison against a 64-bit constant could never
succeed.

### 21.45.5 Boundaries

The kernel is a software-visible instruction sequence over the existing matrix, DMA and
VFU/SFU engines: the Softmax runs between the two passes, so the chunk's probability
block goes to memory and comes back through the copy engine.  A fused epilogue - the
matrix unit publishing the exponentials into the VRF without the round trip - is still
roadmap.  The maximum is shared by the whole tile (a consequence of the key-major
orientation, and a deliberate choice rather than a limitation of the hardware).  The
head dimension is the K depth of one pass, so a head dimension larger than eight would
need the multi-block K loop the matrix stream already provides.  Target-node timing for
this path remains unavailable for the same reason as everywhere else in this chapter:
no target Liberty/SDC exists in this repository.

## 21.46 SFU concurrency: independent engines, per-cycle arbitration and one mask fetch

Five changes, in the order the priority list gave them: the FP8 conversion engine and the
cross-lane engines stop excluding each other, the SFU stops fetching the mask vector the
VFU already has, Path A stops owning the lane's FP macro for a whole operation, the SFU's
mask and descriptor paths stop losing work under backpressure, and the destination
lifetimes stop being able to have two owners at once.

The changes are not one mechanism.  They are a split of the shared resources into
per-cycle arbiters, one shared resource made shareable, two liveness holes closed, and one
ownership rule made symmetric.

### 21.46.1 One owner per physical register (item 5)

The groupscore's live-set table answers "who owns this register, and how far has it got".
Before this change two owners could name the same physical register in the same cycle: the
shared dispatch slot and the dedicated SFU slot (port C) each kept their own entry, and the
query mux took whichever matched last in the scan.  A register with two owners has two
frontiers, and only one of them is the truth.

The rule now is one entry per physical register, always, and it is enforced symmetrically:

* A dispatch to a register another owner already holds **supersedes** that owner in the
  same cycle.  The loser's frontier is *discarded* rather than left alive with a frontier
  that no port advances and no finish can reach - a superseded owner that merely lost its
  entry would still be able to report a finish later and retire a lifetime the winner had
  already replaced.
* A shared dispatch beats a dedicated one on the same register, and port C beats port D
  on a same-cycle C/D conflict.  That is the same order the query mux uses (shared, then
  C, then D), so the answer to "who owns this register" does not depend on whether the
  question is asked as a dispatch or as a readiness query.
* The write-without-dispatch fallbacks (one per write port, for a write whose dispatch was
  missed) are suppressed when a dedicated slot or a dedicated dispatch already names that
  register, so a fallback cannot create the second entry the rule forbids.
* The query mux is deterministic: the first match wins, in the priority order above.

On a kill the table returns to the committed state: `started_q` is restored from the flush
map, and the tags and counters are zeroed as well, so no stale tag survives to be compared
against a later write.  The restore is exact because **a write cannot land in the kill
cycle**: the lane closes its write ports in the cycle the kill arrives (`wr0_en` and
`mask_wr_fire` are qualified by `!flush_i` in `sxrv_lane.sv`), the shared engine and SFU
write is closed the same way (`wr_accept_any` and the VRF's `wr2_en_i`), and the fill port
is closed by the backend's `lane_fill_en && !kill` and by the HBLSU's `ar_stop`.  So the
register file takes nothing on that edge either: a write asserted during the flush cycle
describes a lifetime the kill discards, and this branch has absolute priority over it, over
every dispatch and over every finish.

Groupscore bench: **56 -> 101 checks, 0 errors**.

### 21.46.2 The conversion gets its own producer lifetime

The FP8 conversion engine writes a vector register like any other producer, so it needs a
lifetime of its own: a start, a destination, a write observation and a finish.  It gets
**port D** of the groupscore (`start_d_i`, `writes_vreg_d_i`, `pr_dst_d_i`, `finish_d_i`,
`wr_d_valid_i`, `wr_d_pr_i`, `wr_d_elem_i`), with a dedicated slot like port C, because at
most one conversion is in flight at a time.

A full fourth live-set column was measured at **37.1 kGE/lane** against **26.8 kGE/lane**
for the same function (§21.43), so the dedicated slot is what keeps `NALLOC` at 6 and `SLOTS`
unchanged: one register tag and one counter, not a second allocator table.

### 21.46.3 Liveness: the window is held until it is captured, and the orphan is drained (item 4)

Two holes in the SFU's own paths, both of which lose work rather than stall.

**The mask prefetch dropped a late window.**  The prefetch advanced its word counter on the
*grant* and captured the beat only in the single cycle after it, clearing the pending
window unconditionally on the next cycle.  If the beat did not arrive in that exact cycle -
and the drain port is shared with the memory units and the matrix bridge, so it does not -
the window was silently dropped and the operation ran with an all-zero (or all-one) mask.
That is a wrong answer, not a hang, and nothing in the counters noticed.

Now the counter advances only on capture, the pending window's metadata (`mk_cap_q`,
`mk_cap_lane_q`) is held across a delayed beat, and the next window may be requested in
the same cycle the pending one is captured.  The invariant that makes the hold safe is
that a granted window is always accepted: `drain_win_ready` implies `drain_ready`, because
the element frontier of a register is a single monotone counter and readiness never goes
backwards.

**A kill with an outstanding descriptor read stranded the AXI channel.**  The external
table fetch (`SFU_TBL_LOAD`) reads its descriptor over the shared AXI read master.  If a
kill arrived while that read was outstanding, the descriptor FSM was left in a state
nothing could leave, and the orphaned beat had no owner to accept it - the shared read
channel was blocked for everyone afterwards.

A kill in `TBL_R` now enters a new **`TBL_DRAIN`** state that holds `tbl_busy_o` and
`desc_rready_o` until the orphaned beat handshakes, and then drops to idle.  The address
phase is **not** re-issued: the descriptor read was accepted before the kill, so a second
AR would be a second descriptor read for one operation.

### 21.46.4 The conversion gets its own lane channel (item 1)

The VFU's engine channel multiplexed the cross-lane engines (permute, narrow, widen) *and*
the FP8 conversion, and the backend serialised the conversion against the cross-lane
engines for the whole operation.  The conversion is now a first-class lane channel:

* The VFU's `eng_*` mux is the cross-lane engines only, in the order perm > narrow > widen;
  the conversion goes straight through the lane's own `cvt_*` port group.  Each engine sees
  the cross-lane group gated by its own operation, so an engine never sees a grant meant
  for another.
* The lane arbitrates **three ways** on its shared SFU read port and its `wr2` write port:
  the cross-lane engine, the conversion and the SFU's own lane engine.  The arbiter is a
  2-bit rotating priority pointer that resets to the cross-lane engine; on a granted
  read or write the pointer advances to the successor of the winner, and a denied
  requester simply retries - the same `rd_accept`/`wr_accept` handshake the engines
  already used.
* The read return is tagged by its owner (`rd_owner_q`), so the read data port is split
  without adding a second read port.
* The groupscore has **eight** query slots (was seven): slot 5 is the cross-lane source,
  slot 6 the conversion source, slot 7 the SFU source.
* The backend's conversion-against-engine serialisation is gone; the table-descriptor gate,
  the mask gates and the port-0 priority are unchanged.

The core bench now *requires* the overlap instead of forbidding it (T34, and T38's Path-A
handoff), and a new monitor (T59) checks that a conversion and a widening operation are
in flight together, that neither faults, and that both destinations are numerically right
(256 E4M3 `1.0` -> binary32 `0x3F800000`, and 256 widening results equal `3000 + 2k`).

### 21.46.5 Path A arbitrates the FP macro per cycle (item 3)

Path A - the micro-sequenced SFU - and the lane's own FP datapath share one FP macro.  They
could not use it at the same time: the backend serialised whole operations and the lane
gave the macro to one of them for the operation's lifetime.  The macro is now arbitrated
**per cycle**:

* Two requesters: the lane's FP datapath (`lane_fp_req`, which has no ready term, so the
  grant cannot close a combinational loop through the macro) and Path A
  (`sfu_fp_req`).  A round-robin turn picks one when both ask; the loser withdraws and
  retries next cycle.  Neither is held off for the other's lifetime.
* The result's owner cannot ride a shift register, because the macro's latency is
  implementation-dependent, not a constant.  The owner is carried in a **16-entry FIFO**,
  pushed on every accepted launch and popped on every returned result, and the result and
  status are routed only to the popped owner; the other consumer sees a quiet cycle.  The
  bound that makes 16 enough: the lane's own results in flight are bounded by its result
  queue (`FPQ_DEPTH = 8`, a launch requires `!fp_q_full`) and Path A has at most one launch
  in flight (its micro-sequencer waits in `M_FMA_WAIT`/`M_ADD_WAIT`), so at most nine
  results are ever outstanding.
* The backend's whole-operation serialisation under `SFU_MODE_MICRO` is gone.  A same-cycle
  offer pair is still resolved by port-0 priority (the older entry wins), so an operation
  is never admitted twice, but an admitted VFU operation and an admitted SFU operation now
  run together.

### 21.46.6 One mask fetch serves two engines (item 2)

The SFU fetched the very same packed v0 vector the VFU already caches, one 512-bit drain
window at a time, through the shared lane drain port that the memory units and the matrix
bridge also want.  Two masked operations that wanted the same v0 paid for the fetch twice,
and the SFU's fetch competed with everyone else for the port.

The **one**-entry cache now lives in `sxrv_backend.sv` as a shared resource with **two
lookup ports and two fill ports** behind the single entry: port 0 is the VFU's, port 1 the
SFU's.

* The tag is the physical v0 register and the element-width shift that selected the packed
  mask.  The SFU reads masks at the SEW-32 packing, so its tag is `(pr_mask, 2'd1)`; a VFU
  fill at another width misses, which is conservative and correct.
* The layouts agree, which is what makes a hit usable: the VFU's `packed_q` and the SFU's
  `mask_bits_q` are both the *architectural positional* mask vector - bit *i* is the
  predicate of element *i* - filled from the same lane drain windows with the same word
  index.  The cache holds the first `PASS_MASK_BITS` bits of it, which is one SEW-32 pass.
* On a hit the SFU latches the cached bits at the accept edge, sets its word counter to
  the end, and starts on the next cycle: **no drain request is made at all**.  The count
  loaded at accept is the *new* operation's count (`mk_words_disp_c`), because `lmul_regs_q`
  at that edge still holds the previous operation's value - the trap the VFU's
  `mk_words_disp` was written for.
* On a miss the SFU prefetches exactly as before and fills the cache when the prefetch
  completes.  The fill is suppressed when the operation needs more than one pass
  (`LMUL > 1`) or a wider mask than one SEW-32 pass: the cache holds one pass, so it
  cannot answer those.
* The cache is therefore usable only for a single-pass operation.  With `LMUL > 1` the
  SFU needs several passes and must prefetch, and must not fill.

One entry is enough, and the reason has to stay true: the backend admits a masked VFU
operation only when the SFU's mask prefetch is idle, and a masked SFU operation only when
the VFU's mask prefetch is idle and no masked VFU operation is on offer.  The second term
was **missing on the VFU side** before this change, so an SFU masked offer and a VFU masked
offer in the same cycle could both have been admitted, and two mask vectors could have
been wanted at once; the gate now closes that.  With it closed, the two masked prefetches
are never in flight together, so there is never more than one mask vector wanted at a
time, and the two ports can share the entry instead of each having one.  A same-cycle
double fill is resolved in favour of port 0 (the VFU's fetch is the older of the two);
"last writer wins" is not a rule, and the case cannot arise.

### 21.46.7 What the new bench proves

`verif/tb_sxrv_sfu_unit.sv` (new, built by `make sim-sfu-unit`) instantiates `sxrv_sfu.sv`
directly with the lane interface, the drain port and the descriptor AXI port stubbed, so the
liveness boundaries the core bench cannot reach are reachable.  **25 checks, 0 errors**:

* T01-T07 - the descriptor fetch: AR valid and address, the handshake enters `TBL_R`,
  exactly one AR for the fetch, the response binds the slot and the table id, the FSM
  returns to idle and drops `tbl_busy`, and the operation completes without a fault.
* T08-T13 - the kill with an outstanding descriptor read: the kill enters the drain state,
  `tbl_busy` and `rready` stay asserted under a continued kill *and* after the kill ends,
  the orphaned beat's handshake drops both, and no second AR is issued.
* T14-T15 - the late drain beat: a beat four cycles after the grant is still captured, the
  mask reaches the lane mask outputs, and the late beat *delays* the start instead of
  losing the window.
* T16 - the SFU's prefetch fills the cache and port 0 sees the same vector.
* T17-T19 - the cache hit: no drain request is issued, the cached predicate is applied, and
  the operation completes without a fault.
* T20-T23 - the cache miss: one drain request for the v0 window, the predicate from v0, and
  the *same* operation afterwards hits with no request and the identical predicate.
* T24-T25 - a VFU-style (port 0) fill serves the SFU's port-1 hit with no drain request,
  and the cached predicate reaches the SFU's lane mask outputs.

### 21.46.8 What was measured

Every number below is measured on this tree, at the same geometry as everything else in
this chapter (eight lanes, 32 elements per lane, `ARCH_VREGS = 32`).

| bench / target | before | after | what it covers |
| --- | --- | --- | --- |
| `make sim` (core, path B) | 921 / 0 | **925 / 0** | T34/T38 now *require* the VFU/SFU overlap, T59 adds 4 checks for a conversion overlapping a widening operation |
| `make sim-sfu-core-micro` (core, path A) | 915 / 0 | **919 / 0** | the same core bench with `SFU_MODE_MICRO`; the MICRO build has six fewer checks than the path-B build (the pre-existing path-B-only table-directory checks) |
| `make sim-sfu` | 3 / 0, 12 / 0, 19 / 0, 23 / 0 | unchanged | `sfu_math`, `sfu_lane`, `sfu_micro`, `sfu_reduce` |
| `make sim-sfu-unit` | - | **25 / 0** | new bench for `sxrv_sfu.sv`: the descriptor fetch, the orphaned beat after a kill, the late drain beat, the cache hit and miss, a port-0 fill serving the port-1 hit |
| `make sim-groupscore` | 56 / 0 | **101 / 0** | one owner per register: the symmetric supersede, the deterministic query mux, the flush restore |
| `make sim-mask-cache` | 21 / 0 | **39 / 0** | the cache's second lookup port and second fill port behind the one entry |
| `make sim-fp8cvt` | 103 / 0 | 103 / 0 | the conversion engine itself |
| `make sim-perm` | 33 / 0 | 33 / 0 | the cross-lane permutation engine |
| `make sim-diff` | 189 / 0 | 189 / 0 | the differential against Spike's golden arrays |
| `make sim-mx-attn` | 13 / 0 | 13 / 0 | the milestone-4 attention kernel (§21.45) still passes on the new lane |
| `make lint` / `make drivers` / `make anchors` / `make gen-check` / `make ppa-check` | clean | clean | lint clean, 64 modules with one driver per signal, 6 anchors, generated files match |

The contention counters the core bench prints (T58) are the machine's own measurement of
what the per-cycle arbitration bought.  They are the same counters §21.43 used, so the
comparison is like for like:

| counter | path B before | path B after | path A before | path A after |
| --- | --- | --- | --- | --- |
| `narrow_sfu_conflict` | 382 | 382 | 5 405 | **3 471** (-35.8%) |
| `engine_sfu_conflict` | 382 | 382 | 5 405 | **3 471** (-35.8%) |
| `mixed_cycles` | 3 605 | 3 605 | 5 667 | **3 674** (-35.2%) |

Path B is unchanged, and that is the point rather than a disappointment: the PWL
arithmetic engine never touches the lane's FP macro, so removing the whole-operation
serialisation between the VFU and the SFU cannot change how often the two *engines* meet
on the shared lane ports.  Path A is where the serialisation lived, and 1 934 conflict
cycles of the 5 405 disappear: the SFU no longer holds the macro for a whole session while
the lane's own FP datapath waits for it.

The area row that matters is the groupscore's, because port D is a dedicated slot like
port C and the lane arbiter is the other structural cost:

| groupscore, sky130, ABC target 5 000 ps | cells | FF | kGE |
| --- | --- | --- | --- |
| before (port C only, host toolchain) | 20 221 | 414 | 34.1 |
| after (port D and the three-way arbiter, IIC container) | 21 294 | 428 | **36.7** |

**+2.6 kGE and +14 flops** for port D - the same order as port C's +7.3 kGE in §21.43,
which is what a dedicated slot (one register tag and one counter) is worth against a
full live-set column.  Both rows stay in `ppa/results/asic_ppa.csv`: the ledger keys a
row by block, PDK and toolchain, so the pre-change host measurement and the current
container measurement sit side by side and the report says which is which.  The container
row is the one to quote from now on.

### 21.46.9 Boundaries

Target-node timing for this path remains unavailable for the same reason as everywhere else
in this chapter: no target Liberty/SDC exists in this repository.  The local yosys has no
`read_slang` front end either, so the sky130 number above is a container measurement.

One thing had to be fixed in the flow to take it: the IIC image ships its Liberty files
compressed (`*.lib.gz`) while the flow's PDK table names plain `.lib` paths, so the docker
path failed with `cannot find area of sky130_fd_sc_hd__nand2_1 in ...lib` - which reads
like a broken PDK and is not one.  The flow now reads the repository's own extracted copy
under `build/pdk` (the same library; the repository is mounted at `/work` in the
container) when it is there, and falls back to the table's path otherwise.

The mask cache is still one entry, and the SFU still needs one pass to use it: an
`LMUL > 1` operation has several passes to fetch and the cache holds one.  Making the
cache two entries would let the two engines prefetch at the same time, at the cost of a
second 256-byte data budget for a case the dispatch rules cannot produce.

The path-A arbitration is per cycle, not per element: the macro is granted to one requester
for the cycle, and the other retries.  A macro whose latency is long enough to matter is
still bounded by the owner's FIFO, which is sized for the lane's result queue plus one
Path A result; a deeper queue would be needed if the lane ever had more than eight
outstanding results.
## 21.47 The scalar commit head: vector publication waits for it

The P0 list of the last review opened with one item that no unit bench could see, because it
is a property of the machine's *order* and not of any unit: an older scalar instruction that
faults late, followed by younger vector instructions that complete early.  The sequencer
published its architectural effects when the VIQ head completed — the RAT commit, the physical
register release, the result, fault and retire-done pulses, and the pre-retire store and DMA
grant.  Completing is not retiring.  A scalar load in the middle of an Sv39 page-table walk
is still unresolved when the vector unit has already retired a `vadd` and put a store's bytes
on the bus, and the trap handler then resumes at the scalar PC and finds the vector effect
already there.

### 21.47.1 Where the order was wrong

Three places published before the scalar order was known, and they are the three the review
named:

| What | Where | When it happened |
| --- | --- | --- |
| RAT commit and physical free | `sxrv_sequencer.sv` at `retire_fire` | the head completed |
| result / fault / retire-done pulses | `sxrv_sequencer.sv` at `retire_fire` | the head completed |
| pre-retire store and DMA grant | `st_commit_valid_o`, ungated | the head completed |

The store grant was the sharpest edge, because a store's bytes cannot be taken back: the
HBLSU latches the sequencer's grant into `st_go_q` and only then drives `axi_awvalid_o` and
`axi_wvalid_o`, so a grant given too early is a write that no later trap can undo.  The
HOLSU gates its AW and W the same way.

### 21.47.2 The fix: publish only at the scalar commit head

CVA6's commit stage is in order, so its commit head says exactly what has already committed.
Overlay patch `0011-order-retire-on-scalar-commit.patch` exports that head:
`sxrv_head_cvxif_o` is high when the oldest uncommitted instruction is a CVXIF entry with no
decode exception and no speculative drop, and `sxrv_head_id_o` is that entry's transaction
id.  The sequencer computes

```
publish_ok = !COMMIT_HEAD_GATE || (commit_head_cvxif_i && (commit_head_id_i == retire_entry.id));
```

and gates three things on it: `retire_ack`, `result_valid_o` and `st_commit_valid_o`.  Because
the RAT commit, the physical free, the rollback, the accumulator publication, the VCSR commit,
the `vstart` and flag updates and the fault recovery are all derived from `retire_fire`, one
gate covers every architectural effect.  The `COMMIT_HEAD_GATE` parameter is off in the
standalone core, which has no scalar pipeline, and on in the CVA6 shim.

The head export deliberately **omits** the entry's result-ready `valid` bit.  A writing vector
instruction (`vsetvl`, a vector CSR access, `dma.wait`) receives its result from the sequencer
itself, so requiring the result to be ready would deadlock the head against the very
retirement the gate is waiting for.  The scoreboard slot is populated at issue, so the
transaction id is known as soon as the entry reaches the head.

The new dependency is acyclic: `sxrv_head_cvxif_o` and `sxrv_head_id_o` are functions of the
commit head entry's `fu`, `trans_id`, `ex.valid`, `drop` and `halt` only — not of
`retire_done`, `fault`, `commit_ack`, `flush` or the head's own `valid`.  A vector entry that
is the commit head therefore matches immediately, a non-writing entry retires and delivers
`retire_done` in the same cycle, and a writing entry asserts its result at that point, which
CVA6 consumes and turns into a valid scoreboard entry on the next edge.

### 21.47.3 The reproducer, and what it failed on

Two bare-metal programs (`verif/toolchain/soc/soc_order.S` and `soc_order_store.S`) put the
defect in reach.  An older scalar load takes a late page fault on an unmapped Sv39 leaf — the
three-level walk is made slow with `+lat=128` — while a younger `vadd.vv` and a younger
`vse64.v` are already in the sequencer.  The supervisor trap handler records
`{scause, sepc, stval}`, witnesses the architectural `v9` with a vector store at trap entry,
and skips the two younger instructions so that they are never re-executed.

The bench (`verif/tb_sxrv_soc.sv`, kernel `order`) counts, before the cause-13 trap is seen,
how many vector entries retired and how many vector store beats reached the bus, and records
the cycle of the first of each.  The handler's own witness store is after the trap, so it is
outside the window.

On the unfixed tree the reproducer fails, and it fails in the two ways separately:

```
order: trap_cycle=4390 vadd_retired_before_trap=1 vst_retired_before_trap=1 wbeats_before_trap=1
       first_vadd_cycle=4146 first_wbeat_cycle=4151
  order WIT[0] = 0000000000002000, expected 0000000000001000
  order ST[0]  = 0000000000002000, expected 0
FAIL order: no younger vector instruction had retired before the scalar fault resolved
FAIL order: no vector store beat reached the bus before the scalar fault resolved
FAIL order: architectural v9 still holds the pre-vadd sentinel after the trap
FAIL order: the younger vector store never wrote memory before the trap
```

`checks=18 errors=4`, exit status 134.  The store-only program isolates the memory side and
fails on three checks with `vst_retired_before_trap=0` but `wbeats_before_trap=1`: the store
took the sequencer's pre-retire commit grant on its own and wrote its beat at cycle 4129, two
hundred and sixty cycles before the fault.

After the fix both programs are clean: `vadd_retired_before_trap=0`,
`vst_retired_before_trap=0`, `wbeats_before_trap=0`, `WIT` holds `0x1000+i` and `ST` is all
zero — `checks=18 errors=0` for each.  The kernel is reachable as `make soc-order`.

### 21.47.4 What it cost, and what it did not break

The gate only holds publication; execution and dispatch are untouched, so a vector instruction
can still execute and complete while an older scalar instruction is stalled.  The cost is that
the VIQ head and its destination physical registers are held until the scalar head advances,
which is the lifetime a precise in-order machine requires anyway.  On the `stream` kernel the
same inputs went from 1366 to 1372 cycles (+0.44 %) with the same `accepts` and `dispatches`;
the ordering kernel's own cycle count is unchanged because its fault walk dominates.

The SoC kernels all still pass: `soc-sim` 25/0, `soc-trap` 21/0, `soc-irq` 41/0, `soc-vs`
12/0, `soc-stream` 11/0, `soc-gather` 11/0, `soc-order` 18/0 for both programs.  The
sequencer bench is 352/0, the shim bench 83/0 and the core bench 925/0.

### 21.47.5 Boundaries

The ordering argument assumes that every accepted VIQ entry has a CVA6 scoreboard entry that
will reach the commit head.  That holds in this configuration because CVXIF never issues on
issue port 1 and issue is suppressed in the branch-resolution cycle, so a wrong-path VIQ entry
cannot exist.  If a future change allowed speculative CVXIF issue, the mispredict path would
have to kill the speculative VIQ suffix as well, or a wrong-path entry would never match the
head and would block the queue.

The held physical registers are bounded by the eight-entry scoreboard, but a deeper scoreboard
or a wider vector issue would turn that into a register-pressure term.

## 21.48 The CV-X-IF write-back collision

### 21.48.1 One port, two events

CVA6's `cvxif_fu` merges two events onto its single X_WB port: a *rejected* issue (the
`x_illegal_i` pulse, for an instruction the coprocessor refuses) and a *returning result* (for
an older accepted instruction).  Upstream drives `x_valid_o` and the illegal transaction's id
from the illegal event, but takes `x_result_o`, `x_we_o` and `x_rd_o` from `result_i`.  When
both land in the same cycle the older result is therefore written back **under the illegal
transaction's id**, and the illegal instruction is handed a write-back it never asked for.
`result_ready_o` is tied high, so the result is consumed either way and there is no second
write-back channel to recover it.

The consequence is architectural: a vector instruction that is refused has taken an unrelated
value into a scalar register, and the scoreboard entry named by the illegal transaction is
marked written when it must not be.

### 21.48.2 The hold

Overlay patch `0010-cvxif-writeback-collision.patch` adds a one-deep result hold inside
`ifdef SXRV_CVXIF`, so the tree without the define stays upstream:

* an illegal issue always wins the port in its own cycle, carrying its own transaction id for
  exception attribution and `x_we_o = 0` — no write-back;
* if a result coincides with it, that result is captured and written back on the next cycle
  with its own id, data, `we` and `rd`;
* `result_ready_o` is low while the hold is occupied, so a second result arriving behind the
  held one is not consumed and cannot be lost.

A one-cycle delay is not observable to the core: a CV-X-IF result carries its own transaction
id, and CVA6 matches every write-back against the scoreboard entry named by `trans_id_i`
(`scoreboard.sv`), not against the instruction currently in execute.  Out-of-order completion
by id is the interface's normal case.

### 21.48.3 The bench

`verif/tb_sxrv_cvxif_wb.sv` drives the collision deliberately: an illegal issue in the same
cycle as a returning result, with a second result arriving behind the held one.  It checks
that the illegal transaction receives no write-back, that the older result is written back
with its own id and data, that the third result is not consumed while the hold is occupied,
and that the exception still carries the offending instruction as `tval`.  **30 checks,
0 errors.**

The overlay stays verifiable: `make overlay` reports `PASS 11 patch(es) verified; deps/cva6
untouched` and `make anchors` reports `PASS all 6 anchors unique in deps/cva6`.

## 21.49 Precise exceptions in the two memory units

### 21.49.1 The indexed unit reported three of its four failure modes by killing the simulation

The HOLSU's failure modes were not architectural events.  A misaligned element address, a
non-OKAY `RRESP` on a gather and a non-OKAY `BRESP` on a scatter each ended the run with a
`$fatal`, and a machine that aborts the simulation on them cannot be said to take a precise
exception.  All four fault paths now converge on one latch — cause, `tval` and `vstart` — and
are reported on the completion:

| Event | Cause | `tval` | `vstart` |
| --- | --- | --- | --- |
| gather, misaligned element address | 4 (load misaligned) | the element address | the faulting element |
| scatter, misaligned element address | 6 (store misaligned) | the element address | the faulting element |
| gather, `RRESP` not OKAY | 5 (load access fault) | the faulting address | the faulting element |
| scatter, `BRESP` not OKAY | 7 (store access fault) | the faulting address | the faulting element |
| gather, translation/protection fault | 13 (load page fault) | the faulting address | the faulting element |
| scatter, translation/protection fault | 15 (store page fault) | the faulting address | the faulting element |
| refused dispatch | 2 (illegal instruction) | the instruction | — |

`vstart` is the architectural element index of the faulting element, computed from the element
stream (pass, lane and element within the lane) and carried through the outstanding-address
and B-response queues, so the handler resumes at the element that faulted rather than at the
start of the operation.

The unit's one-bus-lane invariant is the reason the misaligned cases are *refused* rather
than realigned: a transfer that straddles two bus lanes is not something the unit models, so
an unaligned element address is an architectural exception with the element address in `tval`.

One latch was added on the way: the abort path now also waits for a locked AR, because
otherwise an address phase that had not yet handshaken could complete after the operation
had, leaving an orphan read beat and no credits.

The bench grows from 107 to **132 checks**, with a directed injection for each case: a
misaligned gather (and that no misaligned AR reaches the bus), a misaligned scatter, a gather
`RRESP` SLVERR, a scatter `BRESP` DECERR, a translated gather fault, a translated scatter fault
and a refused dispatch.

### 21.49.2 The store side: prestart, and a bus error that is a fault

The HBLSU had two gaps of its own.

*Store prestart.*  The store side drained, addressed and wrote beats from the lane's first
beat, so an operation with `vstart > 0` wrote the elements below `vstart` as well.  The beat
cursors now start at the beat holding the prestart boundary, the strobe mask drops the prestart
slots, and the "beats owed" count is measured from that boundary, so a lane whose prestart is
past its last element owes nothing and completes immediately.

*Store bus errors.*  A non-OKAY `BRESP` was a `$fatal` in the testbench and had no
architectural form.  It is now a precise store access fault (cause 7) with `tval` at the
faulting burst's address and `vstart` at its first active element — the same shape the load
side already used for `RRESP`.  The unit stops presenting new address phases, lets the beats
already on the wire finish, collects the pending B responses and completes with the fault once
that side of the bus is quiet.

The bench grows from 389 to **407 checks**, and the same directed sequence now runs at three
write-buffer depths (2, 4 and 8), all at 407 checks and 0 errors.  The depth-2 case is the one
the unit used to forbid, where the buffer wraps before the operation ends.

Together with §21.47 the three fault families now have one shape: a cause, a `tval` and a
`vstart` that names the faulting element, delivered on the completion channel the sequencer
already understands.

### 21.49.3 What a store restart does to memory, and the non-idempotent case

The store error above is a *precise* fault, but precision of the reported state is not the
same as absence of side effects.  The ordinary bench's slave, `sxrv_axi_ram`, accepts one
write burst at a time from AW through B, so its B response always arrives before the next
AW can be issued; that shape cannot show what a restart does when later bursts are already
on the wire or already written.

`verif/sxrv_axi_ram_multi.sv` is a 16-slot write slave that accepts several AWs while
their B responses are withheld, applies W beats in AW order, and returns B in FIFO order or
newest-first (`b_reverse_i`) across the independent lane IDs.  It injects one error on a
chosen ID and counts AWs, W beats, Bs, device-window W beats and the maximum pending burst
count.  `verif/tb_sxrv_hblsu_restart.sv` puts two instances behind it: one with the unit's
non-idempotent window disabled, one with `NONIDEM_BASE/LIMIT = 0x8000/0x8400` declared to
both the unit and the slave.  The bench is **47 checks / 0 errors**, `make sim-hblsu-restart`,
rc 0 (`hblsu_restart.log`).

**RAM (idempotent), FIFO responses.**  Four lane bursts are accepted and all 16 W beats are
written before any B returns: `MEAS ram-first aw=4 w=16 b=4 max_pending=4`.  A SLVERR on
lane 1 completes as cause 7 with `tval = base + 256` and `vstart = 32`, and all four B
responses drain (`aw=4 w=16 b=4`).  Restarting the store at the reported `vstart = 32`
re-issues exactly `aw=3 w=12 b=3` — lanes 1..3, including lanes 2 and 3 whose data was
already in RAM — and rewrites them byte-exact while leaving lane 0 untouched.  That
repetition is harmless for RAM and is the measured restart cost.

**RAM, reverse-order responses.**  All four bursts complete before any B; the slave returns
them newest-first, with a DECERR on lane 2: `MEAS ram-ooo aw=4 w=16 b=4 ooo=3
max_pending=4 vstart=64`.  The fault names lane 2 (`tval = base + 512`, `vstart = 64`),
every burst quiesces, and a restart from `vstart = 64` sends `aw=2 w=8 b=2`.

**Non-idempotent region.**  Bursts whose start address lies in `[NONIDEM_BASE,
NONIDEM_LIMIT)` are serialized by the unit: a burst in the region may be admitted only with
no B outstanding, and while one is outstanding no later address phase may start.  With all
B responses withheld the slave sees `aw=1 w=4 max_pending=1` and, after 30 cycles, still
no second AW.  A SLVERR on lane 1 then leaves lanes 2 and 3 **never issued**: the first
attempt measures `aw=2 w=8 b=2 max_pending=1`, `dev_writes=8`, and memory at lanes 2..3 is
still the poison value.  Restarting from `vstart = 32` sends `aw=3 w=12 b=3`, still at
`max_pending=1`; the device window records `dev=12`, so the run's total device side effect
is `20 = 16 unique beats + 4 beats of the faulting burst repeated` — the faulting burst's
own W beats cannot be withheld (the error is only known at B), and no *later* burst is
ever repeated.  The same unit's store to a RAM range outside the window is checked to keep
`aw=4 max_pending=4` with `dev=0`, so the attribute is a real per-region restriction and
not a unit-wide freeze.

The limits of this evidence are part of the result:

* Retrying the faulting burst necessarily repeats its own side effects: the slave cannot
  know a beat is bad until it answers the burst, so the 4 repeated device beats above are
  the floor for software `vstart` restart.
* The region predicate currently tests the untranslated lane address; a per-lane translated
  physical PMA lookup is not implemented.  The attribute is therefore a unit-level
  parameter, and the backend/SoC instantiation leaves it disabled (`NONIDEM_LIMIT = 0`)
  because the platform PMA map does not exist yet.
* This closes the *write-ordering and side-effect* premise for a later Linux exception
  recovery check; it is not itself a Linux-grade recovery result, which still needs the
  privileged context, translated PMA attributes and a restarting handler.

## 21.50 The FP8 conversion group leaves OP-V for custom-2

### 21.50.1 What the first fix got wrong

The first revision of this section moved the FP8 conversions within OPFVV to funct6
`0x33..0x37` and `0x3E`, and described those positions as the space the standard leaves
reserved.  The table it relied on was itself wrong:

* `0x30` is **`vfwadd.vv`**, not `vfmaccbf16.vv`; the BF16 widening FMA is
  `vfwmaccbf16.vv` at funct6 `0x3B` (`rv_zvfbfwma`).
* `0x31` is `vfwredusum.vs` (this one was correct).
* `0x32` is **`vfwsub.vv`**, not `vfwredosum.vs`; the ordered widening sum reduction is
  `vfwredosum.vs` at `0x33`.
* `0x33` is `vfwredosum.vs`, `0x34` is `vfwadd.wv`, `0x36` is `vfwsub.wv`, and `0x3E` is
  `vfwmsac.vv`.
* Of the six codes the conversion group actually occupied (`0x33/0x34/0x35/0x36/0x37/0x3E`),
  only `0x35` (`vf8cvtw.f32`) and `0x37` (`vf8cvtn.f16`) were unallocated in the independent
  tables; the other four collided with standard instructions.

The decoder's OPFVV branch was keyed on those funct6 values before the SFU checked `vs1`, so
four standard words (`vfwredosum.vs`, `vfwadd.wv`, `vfwsub.wv`, `vfwmsac.vv`) were routed to
`OP_VSFU`/`FU_SFU` instead of the VFU, and the old `F6_VFWREDOSUM = 0x32` made ordered
reduction decode as `vfwsub.vv`.  The 103/0 result on `tb_sxrv_fp8cvt` was therefore only the
custom side agreeing with itself; it could not see the collision.

### 21.50.2 The encoding now

The conversion group has left OP-V entirely.  It is an SX instruction in custom-2 (`0x5B`),
funct3 `C2_FP8CVT = 3'b001`; the sub-op is in `[31:26]`, `vm` is bit 25, `vs2` is `[24:20]`,
`vs1` is a reserved-zero field `[19:15]`, and `vd` is `[11:7]`:

| opcode | funct3 | sub-op `[31:26]` | instruction |
| --- | --- | --- | --- |
| `0x5B` custom-2 | `001` | `000000` (`0x00`) | `vf8cvtw.f16` |
| `0x5B` custom-2 | `001` | `000001` (`0x01`) | `vf8cvtw.bf16` |
| `0x5B` custom-2 | `001` | `000010` (`0x02`) | `vf8cvtw.f32` |
| `0x5B` custom-2 | `001` | `000011` (`0x03`) | `vf8cvtn.f32` |
| `0x5B` custom-2 | `001` | `000100` (`0x04`) | `vf8cvtn.f16` |
| `0x5B` custom-2 | `001` | `000101` (`0x05`) | `vf8cvtn.bf16` |

The `F6_VF8C*` names are kept, with values `0x00..0x05`; bit positions of `vm`, `vs2`, `vs1`
and `vd` are unchanged from the old OP-V word, so the test encoders changed only their opcode
and funct3.  `sxrv_decode` has no OP-V/OPFVV conversion branch; `sxrv_is_fp8cvt` and
`sxrv_is_fp8cvt_widen` require opcode `0x5B`, funct3 `001` and sub-op `0..5`;
`sfu_op_from_instr` maps that custom-2 sub-op to the CVT operation and the SFU validates
`vs1 == 0`, SEW pairing and the widening cap.

OPFVV keeps the standard map, and `F6_VFWREDOSUM` is now `0x33` (`F6_VFWREDUSUM` remains
`0x31`).  `sxrv_perm` decodes ordered FP reduction at `6'h33`; `sxrv_cross_op` classifies
`0x31` and `0x33` as `XOP_RED_FP` and `0x32` as `XOP_NONE`; `sxrv_is_widening_red` tests
`0x31` or `0x33`.  The complete OPFVV funct6 map from the vendored standard tables is:

| funct6 | standard instruction | disposition in this core |
| --- | --- | --- |
| `0x30` | `vfwadd.vv` | legal, faults at VFU |
| `0x31` | `vfwredusum.vs` | PERM reduction (unordered widening) |
| `0x32` | `vfwsub.vv` | legal, faults at VFU |
| `0x33` | `vfwredosum.vs` | PERM reduction (ordered widening) |
| `0x34` | `vfwadd.wv` | legal, faults at VFU |
| `0x36` | `vfwsub.wv` | legal, faults at VFU |
| `0x38` | `vfwmul.vv` | legal, faults at VFU |
| `0x3B` | `vfwmaccbf16.vv` | legal, faults at VFU |
| `0x3C` | `vfwmacc.vv` | legal, faults at VFU |
| `0x3D` | `vfwnmacc.vv` | legal, faults at VFU |
| `0x3E` | `vfwmsac.vv` | legal, faults at VFU |
| `0x3F` | `vfwnmsac.vv` | legal, faults at VFU |

`0x35`, `0x37`, `0x39` and `0x3A` have no standard entry in the vendored tables; none of them
is used by this core either.

### 21.50.3 The independent manifest and conflict test

The standard mask/match data is not written by this project.  `verif/opcodes/` holds unmodified
copies of 28 extension tables from `riscv/riscv-opcodes` at commit
`a97ddb2afb310d34f681ef0e41845a4130b5decb` (provenance and SHA-256 in
`verif/opcodes/PROVENANCE.md` and `SHA256SUMS`, BSD-3-Clause licence copied alongside).  The
vendored set covers the scalar ISA the toolchain emits plus `rv_v` and the vector
sub-extensions (`rv_zvbb/bc/vfbfmin/vfbfwma/zvkg/zvkn/zvkned/zvknha/zvknhb/zvks/zvksed/zvksh`).

`verif/opcodes/sxrv_custom.opcodes` lists all 39 SX custom instructions in the three custom
major opcodes (`0x0B`, `0x2B`, `0x5B`) with their mask/match and the op/FU the decoder must
produce; the last two are the segmented reduce+broadcast group added in §21.67.  `scripts/gen_encoding_manifest.py` parses both sources and writes
`reports/generated/encoding_manifest.json` and the generated bench
`verif/tb_sxrv_encoding_manifest.sv`.

The manifest has **613 standard entries** and **39 SX custom entries**; the intersection of
every custom mask/match with every standard mask/match (23 907 pairs) is empty.  As a negative
control, the generator also replays the old OPFVV placement against the same independent data
and asserts that it finds the four collisions — `vf8cvtw.f16`/`vfwredosum.vs`,
`vf8cvtw.bf16`/`vfwadd.wv`, `vf8cvtn.f32`/`vfwsub.wv`, `vf8cvtn.bf16`/`vfwmsac.vv` — so a
checker that could not see the defect would fail the generator.

The generated bench (`tb_sxrv_encoding_manifest`, **670 checks, 0 errors**) closes five
assertions:

1. no intersection between any of the 39 custom and 613 standard mask/match pairs;
2. every one of the 39 custom entries decodes to the op/FU named in its source line;
3. for every standard entry, both representative words (all free bits 0 and all 1) never
   satisfy `sxrv_is_fp8cvt` and never decode to `OP_VSFU`;
4. no OP-V word over all `64 funct6 x 8 funct3` combinations (512 words) is an FP8 conversion
   or routes to `OP_VSFU`;
5. the twelve standard OPFVV positions above decode to `OP_VALU`, route
   `0x31/0x33` to `XOP_RED_FP` and the rest to `XOP_NONE`, and none of the four old collision
   positions is an FP8 conversion.

### 21.50.4 Verification

* `make enc-gen-check` — rc 0, generator matches the committed manifest and generated bench
  (`PASS encoding manifest and conflict test match their generator`).
* `make sim-enc-manifest` — rc 0, **670 / 0** (`/tmp/opencode/verify/enc_seg.log`).
* `make sim-fp8cvt` — rc 0, **103 / 0** (`sim-fp8cvt.log`).
* `make sim-lmul` — rc 0, **108 / 0** (`sim-lmul.log`); adds direct decode assertions that
  OPFVV `0x31` (masked or with a nonzero seed) and `0x33` are the standard widening FP
  reductions, `0x32` is `vfwsub.vv` and not a reduction, and `0x30/0x32/0x34/0x36/0x3E` are
  never FP8 conversions.
* `make sim-diff` — rc 0, **190 / 0** (`sim_diff.log`); its targeted `vfwredusum.vs`
  (including seed in `v0`) and `vfwredosum.vs` cases now use the standard funct6 `0x31/0x33`.
* regression after the change: sequencer **354 / 0** (the decode check moved when custom-2
  funct3 `001` became the SFU conversion group, then when funct3 `010` became the segmented
  reduce+broadcast group with a new positive decode check; unassigned funct3 `011` remains
  undecoded), **925 / 0** core,
  **407 / 0** HBLSU at each of the three store-FIFO depths; `make sim-sfu` clean,
  `make sim-sfu-core-micro` **919 / 0**; `make lint` rc 0; `make tc-encodings` 103/103;
  `make soc-build` rc 0 and `make soc-trap` 21/0, `make soc-irq` 41/0, `make soc-order`
  18/0 twice.

## 21.51 Non-finite detection in the attention bench

### 21.51.1 The gap

The attention bench compared the hardware's answers against a binary64 reference through
`sxrv_pkg::sxrv_f32_to_real()`, which preserves NaN.  Every IEEE comparison against NaN is
false, so a NaN in the score tile, in the probability block, in the normalisation denominator
or in the output made `err > threshold` false, never incremented the failure counter, and left
the reported maximum error clean.  The bench could not distinguish "correct" from "not a
number", and it reported `max |output error| = 2.689e-05` after a NaN had already been in the
data.

### 21.51.2 The detector

The detector now works on the raw bits — exponent all ones, with a non-zero payload for NaN
and a zero payload for Inf — and is applied to all four quantities: the score tile, the
probability block `P`, the running sum `l` and the final output.  Each hit increments that
comparison's own counter, prints the location and the bit pattern, and pushes the error
statistic to a large finite sentinel (`1.0e30`) so that the summary cannot still read as
clean after a non-finite value has been seen.

The negative self-test is the part that makes the detector credible: the bench injects a
non-finite value into a *local scratch copy* of the compared data, runs the same comparison
routine over it, and asserts that the detector fires and the comparison fails.  A detector
that has never been seen to fire is not a detector.

The attention bench goes from 13 to **15 checks, 0 errors**.

## 21.52 The FP owner FIFO's ordering discipline

### 21.52.1 What the design assumes

Path A arbitrates the FP macro per cycle, and each lane's results are returned through a
16-entry owner FIFO: the FIFO records which consumer asked for which result, and hands each
result to the consumer that asked for it.  That is only correct if the macro returns results
in acceptance order.  The assumption was about the *macro*, not about this RTL, and nothing
tested it: the FIFO's count, its pointer discipline, its capacity refusal and its behaviour
after a flush were all untested, and a macro that returned results out of order would deliver
a result to the wrong consumer with nothing to notice.

### 21.52.2 The assertions

The lane now carries simulation-only assertions for the FIFO's count and pointer discipline,
the count transitions, the capacity refusal, the absence of orphan and underflow events, the
single-consumer rule, the launch/return pairing, the post-flush state and the flush-cycle
gating.  They are assertions rather than checks because the property is local to the lane and
holds on every path, including the ones a directed test would not reach.

The new bench (`verif/tb_sxrv_fp_owner.sv`) drives the lane through mixed precisions and
back-pressure, checks that the assertions hold, and checks the late-result behaviour: a
result that arrives after a flush is dropped rather than delivered to a consumer that no
longer exists.  It is run twice, against the two implementations behind the same
`sxrv_fp_macro` port list:

* `make sim-fp-owner` — the behavioural `real` model, **93 checks, 0 errors**;
* `make sim-fp-owner-fpu` — the real cvfpu/FPnew wrapper (`SXRV_USE_CVFPU`), **93 checks,
  0 errors**; the scoreboard compares every returned result against the operands captured
  at the oldest accepted launch, and the real wrapper returned all 145 lane launches and
  100 Path A launches in acceptance order with the expected value and owner.

The one timing difference the bench carries is documented in `flush_case`: the behavioural
macro has latency 3, so there is a cycle with a queued owner and `valid_o` low; the cvfpu
wrapper's result is valid in the cycle after acceptance, so that window does not exist and
the "before return" flush lands on the valid result (the case F2 already exercises).  The
bench waits on the queued owner (`!fp_own_empty`) rather than requiring `!valid_o`, which
makes the flush kill the operation on both macros.

### 21.52.3 What the property is actually worth

The real cvfpu wrapper (`sxrv_fp_fma`) is built around one merged FPnew ADDMUL unit, so it
returns accepted operations in order in the mixed precision/format tests above — the owner
FIFO is verified against it and not only against the behavioural model.  The wrapper is not
architecturally guaranteed to be in order forever (a future configuration with separate
operation groups or internal pipelines could complete out of order), and the assertion
tripwire stays in `sxrv_lane` for that change: the FIFO would then need an owner tag on the
return path instead of relying on acceptance order.

## 21.53 A per-query maximum, and a probability block that never reaches memory

This section closes the three issues the review raised about the attention bench, and the
first two of them are numerical rather than structural.

### 21.53.1 The shared maximum was a numerical risk, not a shortcut

The bench used one running maximum for the whole score tile.  The maximum was therefore the
tile's *largest* score, and a query whose own scores were far below it computed
`exp(s - m)` below the SFU's flush at -87.3365 (`rtl/sxrv/sxrv_sfu_range.sv:196-216`), so
every one of its probabilities came out as exactly zero.  Its denominator was then exactly
zero and its output was 0/0 — the normalisation failed silently, and the failure is invisible
in a comparison that treats zero as "a small number".

The review's own table shows the shape of it:

| Query | largest score | relative to the tile maximum |
| --- | --- | --- |
| Q0 | 80 | 0 |
| Q1 | 20 | −60 |
| Q2 | −20 | −100 |
| Q3 | −80 | −160 |

The last row is 160 below the maximum, which is far beyond the flush threshold.

### 21.53.2 Per-query maximum, in the order-preserving key domain

The ISA has no elementwise floating-point maximum and no segmented reduction, so the per-query
maximum is built from what the machine does have.  The scores are mapped into an
order-preserving unsigned key,

```
key = bits ^ ((bits >>> 31) | 0x80000000)
```

which is monotone for binary32 (the sign is folded into the top bit and the exponent and
mantissa keep their order), combined elementwise across the two half-tiles with `vmaxu.vv`,
and reduced over the four key rows with the same slide-by-8 and slide-by-16 butterfly the sum
already used.  The running maximum is kept in the key domain, one element per query, and the
new maximum is mapped back to binary32 with the inverse mask
`~(key >>> 31) | 0x80000000`, built from `vrsub` against -1.  The forward transform is not an
involution, which is why the inverse is not the forward.

The per-query maximum has to reach two different layouts, and it does so with two gathers:

* the probability tile is **key major** — element `8k + q` is `score[key k][query q]` — so
  the maximum pattern is `[m0..m7]` repeated four times, a gather with index `i % 8`;
* the output accumulator is **query major** — element `8q + d` — so the rescale factor's
  pattern is `[a0 × 8, a1 × 8, …]`, a gather with index `i / 8` for the first half and
  `4 + i / 8` for the second.

The running sum was already per query; what changed is that the *maximum* is now per query
too, so the two agree and the rescale is a per-query factor rather than a shared scalar.

### 21.53.3 The test that makes it meaningful

The injected data now has a per-query score offset that spans 160 at chunk 1 and 320 at chunk
2 — far wider than the flush threshold — and the bench recomputes the *old* shared-maximum
algorithm with the hardware's own arithmetic (the same flush at -87.3365, binary32 rounding
of the running sum and of the accumulator) as a negative control.  The control asserts the
shape that makes the new test meaningful: the low query's probabilities in the injected chunks
are all exactly zero, its denominator underflows to exactly zero and its output numerator is
zero, so the old kernel would end at 0/0.  The measured per-query chunk-maximum spread is
**4.0, 163.0 and 323.0** across the three chunks, and every denominator is at least 1.000005.

### 21.53.4 The probability block no longer travels through memory

The P block of a chunk is 8 × 8 binary32 values: 256 bytes of payload in a 512-byte TF32
container.  It was written to memory by a `vse` and read back by a 2-D DMA, so each chunk cost
a store and a DMA read of the block, and three chunks cost 1 536 bytes of extra traffic before
any AXI overhead.

The block now goes from the register file into the matrix operand buffer directly.

*The instruction.*  `vmpanel.v` is a new operation on the third major opcode — RISC-V
custom-2 (`0x5B`), `funct3 = 000` — with the source register in `vd`, the operand select in
bit 21 and the panel select in bit 20.  The third opcode was needed because the two earlier
custom funct3 spaces were already full.

*The mechanism.*  The transfer reuses the panel lifecycle the copy engine uses, so the
panel's ownership, epoch and READY state are unchanged, and it writes through the operand
store's existing fill port — the same port the copy engine's DMA writes through, arbitrated
by the feed, which blocks the DMA while a bypass fill is in flight.  It does **not** give the
matrix registers a second port: the register file keeps its physical isolation, and the
transfer is an explicit, schedulable operation rather than a multi-ported RVV access to the
matrix registers.  On the register-file side it reads the existing lane drain port, so no
second VRF read port is added either.

*The layout.*  The chunk's block is naturally split: the accumulator bridge hands out one
half-tile at a time, so the first four key rows are in one register and the second four in
another.  The panel wants all eight rows in one register, and `vslideup.vx` by 32 puts the
second half above the first — the elements below the offset keep their old value, which is
exactly the first half of the block.  The result is one register holding the whole 8 × 8
block in panel order: row `k` at elements `8k .. 8k+7`.

*The evidence.*  The bench reads the probabilities out of the operand panel — the same words
the matrix unit multiplies with — and watches both AXI masters:

```
T4: cycles=120816, dma_busy=270, mxu_busy=6975, overlap=52, bridge_bytes=25088, commits=12
T4: max |P error| = 2.235e-08, max |output error| = 2.073e-05
T4: per-query chunk-max spread = 4.0, 163.0, 323.0
T4: AXI beats read=82 write=27, in the P/panel region read=0 write=0
T4: 22 checks, 0 errors
```

The monitor is live (82 read beats and 27 write beats on the buses, for the score tiles and the
output) and the P region and the panel destination window see **zero** beats.  The
probability block is not in memory at any point of the program.

*The bypass bench.*  `verif/tb_sxrv_mx_v2p.sv` isolates the transfer: it drives `vmpanel.v`,
watches the operand store and both AXI buses while the matrix unit multiplies the bypassed
panel, and checks the panel's words against the register file's.  **31 checks, 0 errors**;
36 read beats and 1 write beat on the buses, zero of them in the P/panel region, with 8 feed
commits and 80 cycles of `v2p_busy`.

### 21.53.5 Boundaries

The bypass is one producer per panel: the transfer takes the panel's owner, so a second
producer cannot claim a panel that is already being filled.

The feed has no retire signal, so a kill between the head-granted commit beat and the
instruction's retirement leaves a complete READY panel that a replayed `vmpanel.v` would be
refused for.  The window is narrow — the kill has to land between two adjacent beats — but it
is real, and closing it means the feed needs to learn about retirement.

The bench's geometry is still the small one: three chunks of eight keys, eight queries, a
head dimension of eight and a value dimension of eight.  The wider geometries (head dimension
32/64/128, sequence length 128/512/2048, more than one K block per query, a causal mask) are
not yet in the bench, and the numbers above are therefore a structural result and not a
throughput claim.

## 21.54 The causal mask, and what the four engines actually did

The bench runs the kernel twice over the same data: once with every key visible, once with
the causal mask.  The second run is not a copy of the first, and the bench checks that it is
not.

### 21.54.1 The mask is built by the hardware

The mask is not in the data.  A comparison writes the packed predicate into `v0` and a masked
move replaces the score with `-inf` where the predicate is set; the score tile therefore
carries the mask as a property of the run rather than as a property of the input.

`-inf` is the sentinel the kernel already depends on, and both of its properties are needed
here:

* the order-preserving key transform of `21.53.2` maps `0xFF800000` to `0x007FFFFF`, the
  smallest key of all, so a masked score cannot become a query's running maximum;
* `exp(-inf - m)` is the SFU's flushed zero (`rtl/sxrv/sxrv_sfu_range.sv:196-216`), so a
  masked score contributes nothing to the denominator.

The predicate is `position < key`, where the position is the query's place in the sequence.
The queries are the last eight positions of a 24-key sequence, so query *q* sits at position
`16 + q` and the masked keys are the ones beyond it: 7 + 6 + … + 0 = **28** of the 192 score
entries.

Two facts about this core had to be established before the mask could be written:

* the compare is `vmsltu.vv` (`funct6 = 0x1A`, `OPIVV`), which writes the packed predicate
  into the instruction's `vd`, and the sequencer tracks that destination as architectural `v0`
  (`rtl/sxrv/sxrv_sequencer.sv:554`), so the compare and the masked move have a real
  read-after-write dependency on the mask register;
* the masked move reads its source from **`vs1`**, not `vs2`: `vmv.v.v vd, vsN` assembles to
  `funct6 = 0x17` with `vs1 = vsN` and `vs2 = 0` (the encoding is checked against the
  assembler by `make tc-encodings`, `verif/toolchain/rvv_encodings.S`), the lane reads `vs1`
  for the move and does not read `vs2` at all (`rtl/sxrv/sxrv_int_alu.sv:457`,
  `rtl/sxrv/sxrv_lane.sv:609-610`).  This deviates from RVV 1.0, which puts the source of
  `vmv.v.v` in `vs2`, and it is the kind of deviation that a bench would silently get wrong.

The mask is rebuilt for the second half of the half-tile, whose keys are four higher, and a
fence separates the compare from the move and the two halves from each other.

### 21.54.2 The checks that make the second run worth something

A masked run that was accidentally a copy of the plain one would pass every numerical check.
Three checks close that hole:

* the plain run must have **no** masked score at all (`masked_seen[0] == 0`);
* the causal run must have exactly `NQ × (NQ − 1) / 2 = 28` of them, and each one must be
  *exactly* `0xFF800000` — not a large negative number, because the maximum reads it as a
  key and the SFU reads it as a zero;
* the two runs' outputs must differ.

The numerical checks are then run against a reference that masks the same entries the same
way, so the score tile, the probability block, the running sum and the output are all
compared in the causal phase as well.  The two phases write to different memory blocks, so
the second one cannot overwrite the first one's evidence.

### 21.54.3 The four engines, measured

One busy counter per engine would say little: the vector unit is busy for nearly the whole
program, so its number is nearly the cycle count.  The measurement is the six pairwise
overlaps and the all-four overlap.

```
T4: cycles=238376, dma_busy=540, mxu_busy=14008, overlap=104, bridge_bytes=50176, commits=24
T4: engine busy cycles: dma=540 mxu=14008 sfu=993 rvv=234364
T4: pairwise overlap cycles: dma*mxu=104 dma*sfu=0 dma*rvv=0 mxu*sfu=0 mxu*rvv=13186
    sfu*rvv=971, all four=0
T4: max |P error| = 2.235e-08, max |output error| = 2.073e-05
T4: causal max |P error| = 2.235e-08, max |output error| = 2.073e-05
T4: per-query chunk-max spread = 4.0, 163.0, 307.0
T4: AXI beats read=164 write=48, in the P/panel region read=0 write=0
T4: 36 checks, 0 errors
```

The result is a scheduling fact rather than an accident.  The panel fetch runs while the
program waits for the panel to be READY, and that wait is exactly the window in which the
vector unit has nothing to do — so the copy engine and the vector unit **never** overlap
(`dma*rvv = 0`), and the copy engine overlaps only the matrix unit (104 cycles), never the
SFU.  The two engines that do share the machine with the vector unit are the matrix unit
(13 186 cycles) and the SFU (971 cycles).  All four engines are never busy at once.

This is the honest answer to "four-engine utilisation": the machine does not run four
engines at once on this program, and the reason is the panel handshake, not the absence of
concurrency in the hardware.  A program that keeps the operand buffer fed from a different
source would have a different overlap map.

### 21.54.4 Boundaries

The bench's geometry is still the small one: 24 keys in three chunks of eight, eight queries,
a head dimension of eight and a value dimension of eight.  The causal phase doubles the
program, so it doubles the cycles; the 238 376 cycles above are for both phases.

The mask is applied to the score tile *after* the matrix unit has produced it, so the
masked entries have already been computed.  A masked score still costs its dot product.  That
is what the hardware can do without a masked matrix unit, and it is why the mask is a
correctness feature here and not a performance one.

### 21.54.5 What the vector unit's busy time is spent on

`perf_compute_o` said how many elements were computed and `perf_stall_o` said how often a
bank read was denied; neither says what the vector unit does for the other 98 % of the run.
The attribution counters below were added to the same path: the lane counts granules, masked
elements and wholly-tail cycles from its policy map; the VFU counts its busy cycles by the
cross-lane operation class; the VIQ counts cycles with an undispatched entry blocked by a RAW
wait bitmap; the SFU counts its busy cycles; and the matrix unit counts bridge fill/drain and
`vmpanel` drain cycles that wait on the VRF.  The two existing counters keep their meaning:
`rvv_active_elem` is `perf_compute_o` and `vrf_bank_stall` is `perf_stall_o`.

| counter | what one increment is | placement |
|---|---|---|
| `rvv_active_elem` | an element the lane actually computed (`pol_computed`, on `element_done`) | lane, summed over 8 lanes (existing `perf_compute_o`) |
| `rvv_issued_granules` | a lane accepting a granule (`element_done`) | lane, summed over 8 lanes |
| `rvv_masked_elem` | a slot the policy marked masked (`pol_masked`) on `element_done` | lane, summed over 8 lanes |
| `rvv_tail_cycles` | a lane busy cycle with `pol_tail` set and no computed slot (`vta = 0`) | lane, summed over 8 lanes |
| `reduce_cycles` | a VFU busy cycle whose instruction is `sxrv_is_reduction` | VFU |
| `perm_cycles` | a VFU busy cycle whose instruction is `sxrv_is_permute` (any other cross-lane op) | VFU |
| `vrf_bank_stall` | a lane cycle whose operand read was denied by the bank hash | lane, summed (existing `perf_stall_o`) |
| `viq_raw_stall` | a cycle in which at least one live, undispatched VIQ entry has a non-zero wait bitmap | VIQ |
| `sfu_wait_cycles` | an SFU busy cycle (operation in flight, lanes, mask fetch or table) | SFU |
| `mxu_wait_rvv` | a bridge fill/drain cycle waiting on lane VRF readiness, or a `vmpanel` `V_DRAIN` cycle waiting on `drain_ready` / response | MXU bridge + `sxrv_mx_v2p` |

The two sums across lanes are not divided by 8: `rvv_issued_granules` counts lane-granules,
so at `SEW = 32` with 8 lanes a full-width vector granule counts eight times.  `viq_raw_stall`
is a "cycles with at least one waiter" count and can overlap every other counter; it is not a
partition of the cycle count.

At the default 24-key, HD 8 run (both the plain and the causal phase, 238 518 cycles):

```
T4: attribution: rvv_active_elem=7628 rvv_issued_granules=53504 rvv_masked_elem=164 rvv_tail_cycles=85476
T4: attribution: reduce_cycles=0 perm_cycles=222034 vrf_bank_stall=34289 viq_raw_stall=231046
T4: attribution: sfu_wait_cycles=993 mxu_wait_rvv=2070
```

The numbers say where the vector busy time goes:

* the VFU is busy 234 364 of the 238 518 cycles (98.3 %), but it computes only **7 628
  elements**, 0.143 active elements per lane-granule and 0.0325 active elements per VFU busy
  cycle.  The program spends its vector time walking short granules, not doing dense element
  work;
* **`perm_cycles` is 222 034, 94.7 % of the VFU busy time, while `reduce_cycles` is 0.**
  The bench's per-query maximum and denominator reductions are not `vred*` instructions: they
  are built from gather, slide and cross-lane permute sequences, and those are what the VFU
  is doing.  This is the measured basis for the segmented reduction + broadcast proposal, which is
  now implemented and measured in §21.67: the cost it removes is the permute sequence, not
  a missing reduction opcode;
* **`rvv_tail_cycles` is 85 476 lane-cycles** (summed over lanes; this is a lane-cycle count
  and can exceed the program's cycles because eight lanes count in parallel) — the
  `vta = 0` old-`vd` merge path for tail granules.  `rvv_masked_elem` is 164, small here
  because the causal run masks 28 score entries and the remaining masked moves traverse
  only the active prefix;
* **`vrf_bank_stall` is 34 289 cycles (14.4 % of the program)** — the operand collector's
  bank hash loses that many cycles to denied reads, which is the number that will size the
  SRAM banking choice;
* **`viq_raw_stall` is 231 046 of 238 518 cycles (96.9 %)** — almost every cycle has an
  undispatched vector instruction waiting for an older producer.  That is the expected shape
  of a per-chunk chain of short vector operations, and it is a dependency-latency observation
  rather than an issue-bandwidth shortage;
* the SFU is busy for 993 cycles and all 993 are counted as `sfu_wait_cycles`; the matrix unit
  is busy 14 126 cycles and `mxu_wait_rvv` is 2 070 of them (14.7 %), the part of the matrix
  traffic that waits on vector results (the bridge relaying the score readback and `vmpanel`
  waiting for the drain port).

The HD 128, 24-key run has exactly the same attribution (`7628 / 53504 / 164 / 85476`,
`0 / 222034`, `34289 / 231046`, `993`, `mxu_wait_rvv = 2070`): a longer head dimension adds
copy-engine and matrix work, not vector Softmax work.  The vector attribution is a property
of the 8 × 8 per-chunk Softmax, not of the head dimension.  The joint HD 128 × NKEY 2048
stress (§21.61.2) is the same property at 256 chunks: `rvv_active_elem=606732`,
`rvv_issued_granules=4004352`, `rvv_masked_elem=16356`, `rvv_tail_cycles=6246659`,
`reduce_cycles=0`, `perm_cycles=11226522` (93.2 % of the 12 133 790 VFU busy cycles),
`vrf_bank_stall=2465421`, `viq_raw_stall=12104208`, `sfu_wait_cycles=84340`,
`mxu_wait_rvv=176640`; the 606 732 active elements over 12 133 790 busy cycles are 0.0500
active elements per busy cycle, and the permute share is the same shape as at 24 keys.
The same 256-chunk joint geometry with the segmented path (`+SEG=1`) changes the shape:
6 716 652 cycles, `rvv=5861611`, `rvv_active_elem=746668`, `rvv_issued_granules=2434048`,
`rvv_tail_cycles=3461897`, `perm_cycles=5312974`, `vrf_bank_stall=1371645`,
`viq_raw_stall=5812071`, `sfu_wait_cycles=51023`; the active-element rate rises to 0.1274
per busy cycle and the permute share is still 90.6 % of busy cycles (5 312 974 / 5 861 611),
so the segmented path is a shorter permute chain rather than a different kind of work
(§21.67.3).

## 21.55 A head dimension of more than eight, and what the narrow formats cost

The bench's head dimension was eight, and eight is what one matrix pass covers.  Two things
were needed to go further: the head dimension has to be split into several passes that
accumulate into one accumulator, and the score pass has to be able to run in a format other
than TF32.

### 21.55.1 One pass is eight words, and that is a hard limit

`vmmacc`'s `k` field is the number of 32-bit operand words the pass consumes, and it is
checked against `MX_KW_MAX = 8` (`rtl/sxrv/sxrv_mx_pkg.sv:80`, `rtl/sxrv/sxrv_mxu.sv:465`): a
pass with `k = 9` is an illegal instruction, not a clamped pass.  The operand store is eight
steps deep (`KM = 8`, `rtl/sxrv/sxrv_mx_operand.sv:69-71`), and the copy engine refuses a
descriptor with more than `PANEL_MAX_STEPS = 8` rows (`rtl/sxrv/sxrv_dma.sv:364`,
`rtl/sxrv/sxrv_backend.sv:1467`).

So a head dimension of 32 is four passes of eight words and not one pass of 32 words, and the
four passes have to accumulate into the same accumulator.

### 21.55.2 The K-block chain

The tile field's low two bits are the residency mode (`rtl/sxrv/sxrv_mxu.sv:420-427`): bit 0
is the acquire and bit 1 is the store.  A GEMM of *n* K blocks is

```
    vmmacc acc, load = 1, store = 0      acquire: read the base, keep the tile resident
    vmmacc acc, load = 0, store = 0      continue in the shadow
    ...
    vmmacc acc, load = 0, store = 1      drain: materialize into the accumulator SRAM
```

which is the sequence the tile map exists for (`rtl/sxrv/sxrv_mx_tilemap.sv:8-12`): the
committed version and the working version of the pass in flight are separate, so a kill
between two blocks cannot destroy the version the machine has already made architectural.

Two things follow that are not obvious:

* each block needs **its own pair of panel fetches**.  A panel is released when the pass
  that claimed it retires (`rtl/sxrv/sxrv_mxu.sv:1187-1203`), and the operand store holds
  two panels per operand, so a block cannot be fed from the panel the previous block has just
  used;
* the copy engine's traffic therefore grows with the number of blocks.  The measurement
  below shows it exactly: the copy engine's busy cycles go 540, 1 620, 3 060, 5 940 for
  1, 4, 8, 16 blocks.

### 21.55.3 The measurements

The head dimension is a run-time argument of the bench (`+HD=32`), and the map, the
descriptors and the reference follow it.  The score tile is checked against the exact
reference in every geometry, and the reference is a full `hd`-term dot product, so the check
at 128 is a real check and not a scaled-down one: the last head dimension carries the
per-query offset, scaled with the head dimension so that the spread the test is about does
not drown in the noise.

| head dimension | K blocks | panel commits | cycles | copy engine busy | matrix unit busy | checks |
|---|---|---|---|---|---|---|
| 8 | 1 | 24 | 238 518 | 540 | 14 126 | 36 / 0 |
| 32 | 4 | 60 | 239 953 | 1 620 | 14 300 | 36 / 0 |
| 64 | 8 | 108 | 241 872 | 3 060 | 14 540 | 36 / 0 |
| 128 | 16 | 204 | 245 712 | 5 940 | 15 020 | 36 / 0 |

(The table is the sequence-length bench of §21.56, so it carries that section's `vmzero`
per chunk: 142 cycles and 118 matrix-unit cycles above the numbers this section first
recorded, and the same in all four geometries.  "Panel commits" is the matrix operand
feed's commit counter, `mx_feed_commits`, and it is `2 * chunks * (2 * K blocks + 2)`.)

The matrix unit's time barely moves (14 126 → 15 020 cycles, six per cent) while the head
dimension grows sixteen-fold, because the passes are the same width and the same length and
only their number changes.  The copy engine's time grows seven-fold, because the operand
traffic is the head dimension.  That is the shape of the trade the mode was designed for: the
tile stays in the accumulator and the operands come in once per block.

### 21.55.4 The narrow formats

`vmmacc`'s format field is bits [24:22] and it is the format of *both* operands.  The array
sums the elements of a word into one accumulator (`rtl/sxrv/sxrv_mx_pe.sv:74-85,128-140`), and a
word holds `mx_epw(f)` elements: one for TF32, two for BF16 and FP16, four for FP8 and INT8
(`rtl/sxrv/sxrv_mx_pkg.sv:102-111`).  So a narrower format contracts *more* of the head
dimension per pass: at FP8 a head dimension of 32 is one pass of eight words, and at TF32 it
is four.

The bench measures each format's error against an exact binary32 reference, on data that is
deliberately not representable in the narrow formats (the values are k/97 and k/89, which
have no finite binary expansion), with the magnitudes held above 2^-6 so that the eight-bit
format's exponent is never zero.  A zero exponent is flushed to zero on the input, and that
would measure the flush rather than the rounding.

```
T4: format phase, the reference's largest score = 17.4183
T4: format TF32: max |score error| = 1.675e-02, RMS = 1.006e-02, relative = 9.618e-04
T4: format BF16: max |score error| = 3.046e-02, RMS = 9.541e-03, relative = 1.749e-03
T4: format FP16: max |score error| = 4.011e-03, RMS = 1.802e-03, relative = 2.303e-04
T4: format FP8:  max |score error| = 4.873e-01, RMS = 1.975e-01, relative = 2.798e-02
T4: 9 checks, 0 errors
```

The ordering is the one the formats predict, and it is worth reading carefully:

* **FP8 is the outlier**: 2.8 % of the score's scale, twenty-nine times the TF32 error.  The
  four-bit significand is the whole story;
* **BF16 is twice as bad as TF32**: eight significand bits against ten;
* **FP16 is the most accurate of the three**, four times better than TF32, and that is not a
  mistake.  TF32 *truncates* the low thirteen mantissa bits
  (`rtl/sxrv/sxrv_mx_pkg.sv:168-173`) while FP16 *rounds* them, so the same ten-bit
  significand is worth a factor of two.  The difference between a format that is a mask and a
  format that is a conversion is invisible in the format's name.

The RMS is below the maximum in every format, which is what a rounding error looks like: a
few entries dominate.

### 21.55.5 A finding: the zeroed acquire is unreachable

The `vmmacc` encoding has a zeroed-acquire bit, and the matrix unit reads it from
`instr[12]` (`rtl/sxrv/sxrv_mxu.sv:427`).  The decoder routes the instruction to the matrix
unit on `funct3 == C1_VMMACC`, and `C1_VMMACC` is `3'd0` (`rtl/sxrv/sxrv_pkg.sv:739`), while
`funct3` is `instr[14:12]` (`rtl/sxrv/sxrv_pkg.sv:1120`).  A dispatched pass therefore always
has `instr[12] == 0`: the zeroed acquire can never be requested, and the same bit's rule that
a zero without an acquire is illegal can never fire either.

The consequence is architectural and not cosmetic.  A score accumulator's base is its home in
the accumulator SRAM, and with no zeroed acquire there is no way to clear that home, so an
accumulator id whose home has held a tile can never be used for a fresh accumulation.  The
bench works around it by giving every chunk its own accumulator id - there are eight, and the
program needs four per phase - and the format phase needs four more, which is why it is a
mode of its own rather than a third phase of the same program.

The fix is one bit: move the zeroed acquire out of the funct3 and into a reserved bit of the
`vmmacc` encoding (`instr[21]` is reserved and zero in the current encoder), and move the
decoder's routing and the illegal-instruction rule with it.  It is recorded here rather than
done, because it changes an instruction encoding that other benches and the toolchain's
encoding table also read.

### 21.55.6 Boundaries

The **value dimension** is still eight.  The accumulator tile is `MX_N` square and `MX_N` is
8 on this build (`rtl/sxrv/sxrv_mxu.sv:158`), so the output accumulator has eight
columns, and the `vmmacc` instruction has no field that names a column offset: a second pass
with a different B panel adds into the *same* eight columns rather than widening them.  A
value dimension of 32 is therefore either a parameter change (`MX_N = 32`, which makes the
tile 32 x 32 and needs a 2 KiB panel buffer) or several accumulators, one per eight-value
slice, with the rescale and the normalization applied to each.

**What is and is not verified.**  The K-block chain in §21.55.2 is verified at HD 128 (16 K
blocks accumulating into one score accumulator) and the sequence-length chain in §21.56 is
verified to 2 048 keys, with the query count fixed at `NQ = 8`.  The value dimension is now a
run-time argument (`+NVT=`, default 1; §21.67), so separate resident output accumulators for
up to four eight-column slices (`NDV = 8..32`) were added after this section was written:
the measured rows are NVT=2 at NKEY 24, HD 8 (326 544 cycles, 36/0), HD 128 (333 738
cycles, 36/0) and the joint HD 128 × NKEY 2048 geometry (15 556 701 cycles, 36/0, 18 432
panel commits), and NVT=4 at NKEY 24, HD 8 (502 704 cycles, 36/0).  The 64/128-column cases
are outside the three-bit accumulator-id field (eight ids, one of which is the score
accumulator) and the four-MiB memory map bound used by the bench (`NVT_MAX = 4`); the joint
NVT=4 case is also not measured.  The ledger records both the K-block result and the
"multiple K blocks / multiple value tiles" row as **partial**: K direction is exercised up
to HD 128 with `NQ = 8, NDV = 8`; value direction is exercised at NKEY 24 for NVT 2 at HD 8
and HD 128 and NVT 4 at HD 8, plus the joint HD 128 × NKEY 2048 geometry for NVT 2, while
NDV 64/128 remain unsupported.  K-direction and value-direction residency are still
different questions and neither row claims the other.

The **sequence length** is a run-time argument of the bench (`+NKEY=`), and §21.56 takes it
from twenty-four keys to two thousand and forty-eight.  The mechanism is the bridge's own
`vmzero.m`: the zeroed acquire of `vmmacc` is unreachable (§21.55.5), but a zeroed
*working version* of an accumulator is one opcode away, and one score accumulator id can
therefore serve every chunk of a sequence instead of one id per chunk.

The **formats** are measured on the score pass only.  The tile the matrix unit produces is
binary32 in every format, so the Softmax above it is format-independent and its error is
the score's error propagated; the bench measures the score because that is where the format
is.

## 21.56 The sequence length is a run-time argument

§21.55.6 listed the sequence length as a boundary: the reference arrays were sized by local
parameters, and the program gave every chunk its own score accumulator, so the eight
accumulator ids capped the sequence at eight chunks.  Two things remove both limits, and
neither needs a new instruction.

### 21.56.1 The accumulator is reused, and its zeroed base comes from `vmzero`

§21.55.5 found that the zeroed acquire — the instruction-level way of saying "this
accumulation starts from zero" — is architecturally unreachable, because its bit sits inside
`funct3`.  What is reachable is the bridge's own `vmzero.m` (`C1_VMZERO = 3'd6`,
`rtl/sxrv/sxrv_pkg.sv:748`), which allocates a *zeroed working version* of an accumulator into
a shadow slot (`rtl/sxrv/sxrv_mx_bridge.sv:143`, `:434`, `:536`).  It does the job the
unreachable bit would have done, one opcode away, and it is the pattern `tb_sxrv_core32.sv`
already uses.

So a phase has one score accumulator, and every chunk begins with

```
    vmzero.m  acc            publish a zeroed working version of the accumulator
    vmmacc    acc, load=1    acquire that version instead of the stale home
```

Without the zeroed base an accumulator id could be used once and never again, because the
accumulator's home in the SRAM holds the previous chunk's tile and no instruction can clear
it.  Eight ids would then have capped the sequence at eight chunks of eight keys: sixty-four
keys.

The slot discipline this creates is the reason the program looks the way it does.  There are
two shadow slots and eight accumulators, and a pass needs a free slot of its own:

* the score accumulator is zeroed at the top of the chunk, so it is a *resident* id whose
  base is a zeroed working version, and the score pass needs one free slot for its own
  version;
* the output accumulator is resident and holds the other slot, so the score pass's start
  evicts it — the eviction writes the committed version home and the pass retries — and the
  output comes back from SRAM on the value pass;
* after the score tile has been read back, the score accumulator is flushed back to SRAM,
  which frees its slot and leaves the output accumulator resident;
* the two `vmwrite`s of the rescaled accumulator need a free slot each, and the fence
  between them is what lets the first one publish its version;
* the value pass then takes the slot the first `vmwrite` released.

### 21.56.2 The map and the reference follow the run-time length

`+NKEY=` is the sequence length: a whole number of chunks of eight, at least three chunks and
at most 2 048.  The reference arrays are sized for the longest sequence the bench accepts
(`NKEY_MAX = 2048`, `NCH_MAX = 256`) and the loops run over the run-time value, so the
reference is a real reference at every length and not a scaled-down one.

The memory map is computed at run time too (`build_map()`), because everything in it depends
on the length: the K region is one chunk per eight keys, the value region likewise, there is
one A descriptor per (chunk, K block), one B descriptor per K block and one per chunk for the
value panel, and the debug regions hold one 256-byte slot per chunk.  A map that ran past the
memory model's words would wrap, and a wrapped map is a bench that passes for the wrong
reason, so the bench refuses it:

```
      // 128 head dimension x 2048 keys needs roughly 3 MiB for the K blocks and
      // descriptor tables, so the model carries 4 MiB (WORDS * 8 bytes).
      if ((FDESC_BASE + (FMT_N * nkb + nch * nkb + nkb + nch + 4) * 64) > 32'h0040_0000)
        $fatal(1, "tb_sxrv_mx_attn: the map for %0d keys needs more than the memory model's 4 MiB",
               nkey);
```

The memory model was widened to 4 MiB (`WORDS = 524288`) for the same reason: the 2048-key
map with a head dimension of 8 needed less than 1 MiB, but the joint head-dimension 128 run
needs about 3 MiB for its K blocks and descriptor tables.  The check is on the *map*; the
data regions sit below it.

### 21.56.3 The measurements

The table is `NVT = 1` (`NDV = 8`, `NQ = 8`) at `HD = 8`; the `+NVT=` value-tile rows are in
§21.67.

| keys | chunks | panel commits | cycles | copy engine busy | matrix unit busy | vector unit busy | AXI read / write beats | P-region beats | checks |
|---|---|---|---|---|---|---|---|---|---|
| 24 | 3 | 24 | 238 518 | 540 | 14 126 | 234 364 | 164 / 48 | 0 / 0 | 36 / 0 |
| 128 | 16 | 128 | 862 809 | 2 880 | 74 004 | 846 030 | 866 / 152 | 0 / 0 | 36 / 0 |
| 512 | 64 | 512 | 3 167 216 | 11 520 | 295 060 | 3 103 823 | 3 458 / 536 | 0 / 0 | 36 / 0 |
| 2 048 | 256 | 2 048 | 12 383 639 | 46 080 | 1 179 444 | 12 133 790 | 13 826 / 2 072 | 0 / 0 | 36 / 0 |

The cost of a chunk is the same at every length.  The marginal cost is 48 022 cycles per chunk
from the first row to the second, 48 008 from the second to the third and 48 002 from the third
to the fourth, and a single line through all four rows — `cycles = 94 721 + 48 004 · chunks` —
predicts every measured point to within 250 cycles, which is 0.008 % of the longest run.
Six thousand cycles per key, and the intercept — about 94 700 cycles of fixed cost, which does
not grow with the length — is the program's own setup and teardown rather than anything per
key.

The traffic is linear in the length and nothing else: 6.83, 6.77, 6.75 and 6.75 read beats per
key at the four lengths, and 2.00, 1.19, 1.05 and 1.01 write beats per key — the write side is
the per-chunk score store plus a fixed set of bench stores, so it amortises towards one beat
per key.  The P region is empty at every length.  That last number is the §21.53.4 result
holding at an eighty-five-fold longer sequence — the probability block still never reaches
memory, and the assertion is a counting monitor on the AXI buses rather than a claim about the
program's shape.

The four engines' shares barely move with the length: at 2 048 keys the vector unit is 98.0 %
busy, the matrix unit 9.5 %, the copy engine 0.4 % and the SFU 0.7 %, against 98.3 %, 5.9 %,
0.2 % and 0.4 % at twenty-four keys.  The four-way overlap is zero throughout, but the pairwise
ones are not: the matrix unit and the vector unit are busy at the same time for 1 098 556
cycles of the 12 383 639 — 8.9 % of the run — and that overlap grows linearly with the
length (13 186 cycles at 24 keys), so the machine really does run the two engines together on
this program rather than serialising them.  §21.58.6 is about what that overlap means for
power, and it is the one input a power estimate needs that this repository can supply.

The 2 048-key run is the expensive one: 12 383 639 cycles, 95 minutes of wall clock on one
core, 520 MB of simulator memory.  It is a different binary from the other three rows
(`build/obj_mx_attn_long/sim_mx_attn`), because the memory model has to hold the 2048-key
reference arrays and the default one does not.

### 21.56.4 Boundaries

The **measured cost is an upper bound on a kernel's cost**, because the program stores the
score tile to memory after every chunk, twice, so that the bench can compare it against the
reference element by element.  A kernel that keeps the scores in the register file would not
pay that, and the store is also why the write beats per key are about one rather than zero.

The **value dimension** is a run-time argument too (`+NVT=1..4`, `NDV = 8 · NVT`, default 1;
§21.67) and the **head dimension** and the **sequence length** are independent run-time
arguments: the map accounts for all three, and a 128-dimensional head over 2 048 keys is a run
that costs both the K-block chain of §21.55.2 and the chunk chain of this section.  The rows
above are the one-tile (`NVT = 1`) measurements; NVT=2 is measured at NKEY 24 HD 8, NKEY 24
HD 128 and the joint HD 128 × NKEY 2048 geometry (15 556 701 cycles), and NVT=4 at NKEY 24,
HD 8 (§21.67).

The **zeroed acquire of `vmmacc` is still unreachable** (§21.55.5), and this section's
mechanism is the workaround rather than the fix.  The fix is one bit — move the zeroed
acquire out of `funct3` into a reserved bit of the `vmmacc` encoding — and it is recorded
rather than done because it changes an encoding that other benches and the toolchain's
encoding table read.  What this section shows is that the workaround is not a bench
special: `vmzero.m` is an architectural instruction with its own opcode, and a kernel that
wants a fresh accumulator base has one.

## 21.57 The geometry sweep on two open PDKs

The question a whole-machine PPA question asks is "how does this machine scale?", and the
parameter that answers it for the front end is `PHYS`, the number of physical vector
registers: the rename file allocates them, and the issue queue's dependency bitmaps are as
wide as they are.  This section measures that scaling on two open PDKs, which is what the
review asked for as the P2 reference point.

### 21.57.1 The method

A sweep point is the ordinary block flow with a parameter override (`-G PHYS=N`,
`ppa/flows/asic_ppa.py:185-190`), one point per (block, PDK, geometry), with `--no-merge` so
the committed default-geometry rows are untouched.  Each point writes its own log under
`ppa/logs/`, and `ppa/flows/asic_ppa_geometry.py` re-parses those logs into
`ppa/results/asic_ppa_geometry.csv` with the override in a `param` column.  The rows live in
their own file because a sweep is an experiment; the ledger keeps the default-geometry rows
that the rest of the repository quotes.

A row whose `status` is `failed` is a point that did not map: its zeros are not a
measurement, and they are left in the table rather than deleted, because the point that
does not map is the point the report has to talk about.

The host toolchain does the work because a geometry takes about a minute on it and about
twelve in the container.  The two toolchains are compared below on the current RTL, because
the comparison report 11 §11.4 measured was made on the previous one.

**A correction that applies to every cell count this repository has published.**  The cell
column of this sweep, of `ppa/results/asic_ppa.csv` and of every number quoted from either was
**twice the true instance count**, and the defect was in the flow rather than in the RTL.
`ppa/flows/asic_ppa.py` reads yosys's `stat -liberty` output with one regular expression
(`CELL_LINE`, `ppa/flows/asic_ppa.py:177`), and the summary row yosys prints above the cell
table has exactly the same shape as a cell-type row:

```
    17653 1.11E+05 cells
```

`parse_stat` counted that total as if it were another cell type and added it to the sum of the
table, so every count the flow produced was the table plus the table.  The parser now skips the
row whose name is `cells` (`ppa/flows/asic_ppa.py:309`), the two ledgers have been re-halved, and
the cell counts in this section, in report 11 §11.4, in report 15 §15.48 and §15.56 and
in report 16 §16 have been corrected with it.  What is *not* affected is everything the
correction does not touch: the chip area, the GE, the flip-flop count, every budget ratio and
every percentage came from other fields of the same output and were right before and are right
now.  The two other flows that count cells — `ppa/flows/rename_group_generic.py` and
`ppa/flows/int_alu_area.py` — read yosys's "Number of cells" block instead and were never
affected, which is why the generic cell counts quoted in report 21 §21.38 and §21.44 are
unchanged.

### 21.57.2 The two tables

sky130A (`sky130_fd_sc_hd`, ABC delay target 5 000 ps):

| `PHYS` | rename file: cells | flops | kGE | issue queue: cells | flops | kGE |
|---|---|---|---|---|---|---|
| 64 | 17 653 | 576 | 29.5 | 127 746 | 15 449 | 301.4 |
| 96 | 20 397 | 608 | 33.8 | 141 185 | 16 473 | 327.1 |
| 128 | 23 087 | 640 | 38.4 | 150 947 | 17 497 | 349.5 |
| 192 | **not mapped** | | | 161 621 | 19 545 | 395.6 |

IHP sg13g2 (ABC delay target 3 300 ps):

| `PHYS` | rename file: cells | flops | kGE | issue queue: cells | flops | kGE |
|---|---|---|---|---|---|---|
| 64 | 17 586 | 576 | 27.7 | 129 350 | 15 449 | 283.1 |
| 96 | 20 239 | 608 | 31.9 | 142 291 | 16 473 | 305.0 |
| 128 | 22 361 | 640 | 35.4 | 152 812 | 17 497 | 328.2 |
| 192 | **not mapped** | | | 173 107 | 19 545 | 369.4 |

### 21.57.3 What the trends say

**Both blocks are linear in the rename width, with a large fixed part.**  The rename file
fits `cells = 12 228 + 84.9 · PHYS` in sky130 and `12 900 + 74.6 · PHYS` in IHP; the issue
queue fits `105 158 + 362.5 · PHYS` and `106 291 + 366.6 · PHYS`.  Doubling the rename window
from 64 to 128 therefore costs the rename file 31 % more cells and the issue queue 18 %, not
twice as much.  The die's rename width is not the expensive part of either block; the fixed
part is.

**The linear model is good to about six per cent at a width it was not fitted to.**  A line
through the queue's 64, 96 and 128 points predicts 420.0 kGE at 192; the measured value is
395.6 kGE, six per cent lower.  The line is therefore good enough to bound a point and not
good enough to quote one, and §21.57.4 is about a point that cannot be measured at all: the
same line puts the rename file at 47.6 kGE at 192 in sky130 and 43.0 kGE in IHP — an
extrapolation, not a measurement.

**The flops are the physical registers, and the issue queue's are the bitmaps.**  The rename
file's flop count is `512 + PHYS` exactly: two 32-entry maps of eight-bit physical ids
(2 · 32 · 8 = 512) and the registered image of the committed map, one bit per physical
register.  The issue queue's is `13 401 + 32 · PHYS`: sixteen entries, two bitmaps
(`dst_bm_q`, `wait_bm_q`) of one bit per physical register each.  At the die's width the
queue would spend 6 144 flops on dependency bitmaps alone.  That is the part a target-node
implementation would move into a memory, and it is why this measurement is a statement about
*standard-cell* area and not about a die.

**The two PDKs agree in GE and not in µm².**  The same RTL is 6 % smaller in GE in IHP than
in sky130 (27.7 against 29.5 kGE for the rename file, 283.1 against 301.4 for the queue)
while it is 1.8 times larger in absolute area, because IHP's `nand2_1` is 1.93 times sky130's
(7.2576 against 3.7536 µm²).  This is the property the area budget relies on when it mixes
a measured 130 nm block with a 16 nm projection, and it is measured rather than assumed.

### 21.57.4 The rename file does not map at the die's rename width

The rename file's default `PHYS` is `SXRV_CFG_PHYS_VREGS = 192`
(`rtl/sxrv/sxrv_config.svh:30`), which is the die's rename width, and **ABC does not
converge on it**.  The 192-wide instance is 74 893 cells before mapping, against 56 098 at
128 and 46 710 at 96; the same script maps the 128-wide instance in about a minute.  Four
attempts were made: the container (yosys 0.68) on sky130, the host (yosys 0.70) on sky130
and on IHP, and a fourth on sky130 with a reduced ABC script (`strash; &get -n; &nf {D};
&put`, with the fraiging and the choice computation removed).  None finished: all four logs
end inside ABC.  The two host runs were stopped at 75 and 43 minutes, and the reduced script
was still inside ABC when its forty-minute budget expired.

The consequences are worth stating plainly, because they are a limit of the flow and not of
the RTL:

* the ledger's `sxrv_rat` row **cannot** be refreshed at the die's width.  A failed run is
  not a row: `ppa/tools/check_results.py` refuses a failed row in `results/asic_ppa.csv`,
  so the ledger would rather carry an old number than a zero.
* the ledger's `sxrv_sequencer` row cannot be refreshed either, because the sequencer
  instantiates the rename file.
* the area budget's `sxrv/rename_file` row (22 kGE, `rtl/area/area_budget.csv`) is therefore
  measured against a block that costs at least 38.4 kGE at *half* the die's rename width.
  The budget is wrong by a factor of about two, and the budget's own note says where its
  number came from: "192-bit free list, three read ports, priority encoder" — a description
  of the serial allocator that §21.44 replaced.

### 21.57.5 The ledger's front-end rows predate the front end

The ledger's rows for `sxrv_rat`, `sxrv_viq` and `sxrv_sequencer` were last measured at
commit `13b3b5b` (2026-12-13); §21.44 rewrote both blocks at `2eaced6` (2026-12-30) and did
not re-measure them.  The rows are stale, and the sweep is the replacement evidence:

| block | ledger (old RTL) | sweep (current RTL) | ratio |
|---|---|---|---|
| `sxrv_rat`, sky130, 192 wide | 20.5 kGE (container) | not mapped; 38.4 kGE at 128 wide | ≥ 1.87 |
| `sxrv_viq`, sky130, 64 wide | 183.1 kGE (container) | 301.4 kGE (host) | 1.65 |

The ratio is not all RTL: the container and the host are different yosys releases, and on
the *old* queue they differed by 27 % (78 515 against 57 249 cells).  On the *current*
rename file the two toolchains agree exactly — 17 653 cells and 110 851.3 µm² from the
container and from the host, at `PHYS = 64` — so the toolchain is not the explanation there.

On the *current* queue the container does not produce a number at all: the same 64-wide
instance that the host maps in about a minute reaches ABC in the container as 188 586
combinational cells and is still inside ABC when a forty-minute budget expires.  So the
ledger's container row for the queue has no current counterpart in either direction, and
the queue's current cost is known only from the host toolchain.

The rows are left in the ledger as they were measured, and the sweep is in its own file,
rather than a stale row being overwritten by a number whose scope is different.

### 21.57.6 Boundaries

**No target-node frequency, and no power.**  The `clock_mhz` column of the CSV is
`1 / (ABC's delay target)`: 200 MHz for sky130 and 303 MHz for IHP.  It is the period ABC
is asked to hit when it maps the design, and it is **not** a frequency the design achieves,
on these PDKs or on any other.  The repository has no target-node Liberty, no SRAM macro
models and no SDC, so there is no static timing analysis, no WNS, no TNS and no power
number, and this section does not estimate one.

**No power flow exists.**  There is no SAIF or VCD in `ppa/`, no `report_power` anywhere in
the flow, and no switching-activity extraction; the only numbers here are area and the
cell counts they come from.

**The numbers are standard-cell area.**  A register file, a descriptor queue and the SRAM
the accumulator lives in are all memories in a real implementation.  The queue's 6 144
dependency-bitmap flops at the die's width are the clearest example: they are a memory in
any design that is not this one.

**The GE unit is a pre-layout normalisation.**  It divides an area by one library's
`nand2_1`, so it is comparable across these two libraries and not across a 16 nm target,
whose gate areas and cell mixes are different enough that the comparison needs the
generator's own model (`rtl/area/area_budget.csv`) rather than this one.

## 21.58 What each implementation choice costs

The ledger in `ppa/results/asic_ppa.csv` answers "what does this block cost?".  The
geometry sweep in §21.57 answers "how does it scale?".  Neither answers the question a
reviewer asks when a design offers two ways to do the same thing: **what does the
alternative cost?**  The alternatives in this machine are the SFU's two datapaths, the
multiplier's two structures, the group-score block the cross-lane arbitration added, and
the register file, which is a memory wearing a flop's clothes.  This section measures the
first three and puts a bound on the fourth.

### 21.58.1 The method

A variant point is the ordinary block flow with a parameter override, one point per
(block, PDK, override), with `--no-merge` so the committed ledger's default-geometry rows
are untouched.  Each point writes its own log under `ppa/logs/`, and
`ppa/flows/asic_ppa_variants.py` re-parses those logs into
`ppa/results/asic_ppa_variants.csv` with the override in a `param` column, for the same
reason the geometry sweep has its own file: a sweep is an experiment, and the ledger keeps
the rows the rest of the repository quotes.

The points that do not map are rows too, with `status = failed` and zero cells: the
coefficient ROM, the register file at both geometries and the matrix unit all appear in
the table as failures.  "The mapper does not finish" is only a statement about a run that
was stopped, so the caps are part of the evidence and are recorded with it - 1 800 s for
the coefficient ROM and the reduced register file, 1 200 s for the full register file,
and 5 400 s for the matrix unit in sky130.  The rows are:

| block | what it is | point |
|---|---|---|
| `sxrv_sfu_lane_pwl` | path B of one lane's SFU: the PWL table arithmetic, the range checks, the address generation | default |
| `sxrv_sfu_lane_micro` | path A of one lane's SFU: the micro-sequencer and the shared-FP-macro interface | default |
| `sxrv_sfu_coeff` | the shared coefficient ROM, 3 456 entries of 64 bit | default |
| `sxrv_int_pipe` | the two-stage integer pipe, both multiplier structures | `MUL_IMPL=0`, `MUL_IMPL=1` |
| `sxrv_int_mul` | the dedicated multiplier leaf | default |
| `int_mul_csa_leaf_wrap` | the shared-CSA multiplier candidate leaf | default |
| `sxrv_groupscore` | the element-readiness frontier the cross-lane arbitration needed | default |
| `sxrv_vrf` | one lane's register file as standard cells | `REGS=8`, default |
| `sxrv_mxu` | the matrix unit: operand buffers, tile map, compute array, accumulator pool | default |

Two points of method are worth stating, because both are the result of a mistake rather
than a plan.

**A netlist on disk is not evidence until somebody says which point it belongs to.**
The area flow now writes a sidecar beside every netlist it produces
(`<netlist>.point.json`, `asic_ppa.write_point_meta()`) recording the block, the PDK, the
parameter point, the measured cell count and the RTL commit the netlist was mapped from.
The reason is concrete: the geometry sweep predates the per-point netlist names, so the
files it left behind were overwritten by whichever point mapped last, and a file called
`sxrv_viq_sky130_fd_sc_hd.v` turned out to hold the 192-wide queue while the ledger's row
for the default geometry is a different design.  A sidecar makes the question answerable
with data: the timing flow's `--reuse` reads it and refuses a netlist whose point or whose
RTL commit does not match.

**Two flows that map the same block must not write the same file.**  The netlist's name
is a function of the point and not of the run, so the timing flow passes `--netlist-dir`
and maps into `build/ppa/timing_nl/` while the area flow maps into `build/ppa/`.  The
timing sweep is run eight points at a time, because ABC is the whole cost of a point and
it is single-threaded; the fragments are merged by
`asic_ppa_timing.py --merge-fragments`.

### 21.58.2 The SFU: path B's PWL arithmetic against path A's micro-sequencer

The SFU lane has two implementations behind one interface (`rtl/sxrv/sxrv_sfu_lane.sv:83`):
`sxrv_sfu_lane_pwl` (path B) evaluates each primitive directly in piecewise-linear
arithmetic, and `sxrv_sfu_lane_micro` (path A) runs a micro-sequencer over a shared
coefficient table.  The selection is an enum parameter (`SFU_MODE`,
`rtl/sxrv/sxrv_sfu_lane.sv:29`), which cannot be overridden with `-G` because yosys
cannot take an enum's value as a number; the two implementation modules are therefore
mapped directly, as separate blocks.

| SFU lane | PDK | cells | flops | µm² | kGE |
|---|---|---|---|---|---|
| `sxrv_sfu_lane_pwl` (path B) | sky130 | 27 678 | 238 | 177 577.8 | 47.3 |
| `sxrv_sfu_lane_micro` (path A) | sky130 | 17 353 | 372 | 115 600.9 | 30.8 |
| `sxrv_sfu_lane_pwl` (path B) | IHP sg13g2 | 30 101 | 238 | 315 810.3 | 43.5 |
| `sxrv_sfu_lane_micro` (path A) | IHP sg13g2 | 18 814 | 372 | 204 678.5 | 28.2 |

**Path A is 35 % smaller in area, and it is not the same thing.**  The area difference is
the same in both libraries (30.8 against 47.3 kGE in sky130, 28.2 against 43.5 in IHP),
which says the difference is arithmetic and not a library artefact: path B's PWL
evaluation unrolls each primitive's piecewise-linear form into gates, and path A's
micro-sequencer replaces those gates with a small state machine and a table lookup.
Path A also has **more** state - 372 flops against path B's 238 - because the
micro-sequencer's position is state and the PWL form has none.

What path A buys with that table is the thing the area does not show: **path A's
coefficient table does not map as standard cells.**  `rtl/sxrv/sxrv_sfu_coeff.sv` holds
3 456 coefficients of 64 bits, and neither library's mapper finishes it: the sky130 and
the IHP runs both timed out at 1 800 s inside ABC, and the flow records them as points
that did not map rather than as numbers.  So the honest statement is a pair of
conditional numbers, not one number:

* as **standard-cell logic**, path A's lane is 16.5 kGE smaller per lane than path B's;
* as a **macro**, path A needs a 3 456 × 64-bit ROM on top of that lane, whose area this
  repository cannot state, and path B needs nothing.

Which one is smaller is therefore not answered by the table above, and the decision
belongs to the target process: a 16 nm or 18 nm flow has a ROM compiler and a 130 nm
flow does not.  §21.59 adds the other half of the comparison, and it points the same way:
path A's lane is also **much shallower** - 142 logic levels against path B's 247 in
sky130, three fifths the depth.

### 21.58.3 The multiplier: segmented against the shared CSA

The integer pipe has two multiplier structures behind one interface (`MUL_IMPL`,
`rtl/sxrv/sxrv_int_pipe.sv:37`): `0` keeps the partitioned `sxrv_int_mul`, and `1`
instantiates the shared carry-save tree `sxrv_int_mul_csa`.  Both are mapped here, and
the dedicated multiplier and the CSA leaf are mapped on their own as well, so that the
leaf's cost can be separated from the pipe's.

| block | PDK | cells | flops | µm² | kGE |
|---|---|---|---|---|---|
| `sxrv_int_pipe`, segmented | sky130 | 49 741 | 1 053 | 336 058.6 | 89.5 |
| `sxrv_int_pipe`, shared CSA | sky130 | 56 330 | 989 | 351 430.8 | 93.6 |
| `sxrv_int_pipe`, segmented | IHP sg13g2 | 54 210 | 1 053 | 599 450.5 | 82.6 |
| `sxrv_int_pipe`, shared CSA | IHP sg13g2 | 60 222 | 989 | 630 135.0 | 86.8 |
| `sxrv_int_mul` (dedicated leaf) | sky130 | 34 646 | 0 | 232 108.9 | 61.8 |
| `int_mul_csa_leaf_wrap` (CSA leaf) | sky130 | 38 755 | 0 | 230 040.6 | 61.3 |
| `sxrv_int_mul` (dedicated leaf) | IHP sg13g2 | 39 274 | 0 | 407 561.2 | 56.2 |
| `int_mul_csa_leaf_wrap` (CSA leaf) | IHP sg13g2 | 40 098 | 0 | 398 720.9 | 54.9 |

**The two leaves cost the same.**  The shared CSA leaf is 0.5 kGE *smaller* than the
dedicated multiplier in sky130 (61.3 against 61.8) and 1.3 kGE smaller in IHP (54.9
against 56.2), and the cell counts tell the same story from the other side: the CSA
leaf has 4 109 more cells (38 755 against 34 646) and 2 139 µm² *less* area.  The
per-type histogram says why - the tree's cells are cheaper.  The segmented array uses
2 951 majority cells (`maj3_1`, 10.0 µm² each, 29 500 µm² of its 232 029 µm²) and the
tree uses 973 of them (9 740 µm²); the difference is made up with two-input gates at
3.75 µm².  The mean cell is 5.93 µm² in the tree against 6.70 µm² in the array.  So the
choice between the two leaf structures is **not** an area decision at the leaf: it can
be made on depth (§21.20's generic measurement puts the shared-CSA MUL+MAC path at 59
levels against the segmented path's 146) or on how many times the multiplier is shared.

**The pipe is where the choice costs something.**  Instantiating the CSA tree inside the
two-stage pipe costs 4.4 % more area than the segmented multiplier (93.6 against 89.5
kGE in sky130, 86.8 against 82.6 in IHP) and 64 fewer flops (989 against 1 053), because
the CSA tree's partial products live in the pipeline registers instead of in the
multiplier's own array.  The segmented structure remains the default (`MUL_IMPL = 0`): the
pipe's area is smaller with it, and §21.59 shows the two structures are within a few
nanoseconds of each other on the mapped netlists.

### 21.58.4 The group-score block, and what the cross-lane arbitration bought

The round-robin arbitration of each lane's shared SFU read and write ports (§21.43)
needed one more port on the SFU's side: a one-entry slot for the group-score query.  The
block is `sxrv_groupscore`, and it is mapped on both PDKs:

| block | PDK | cells | flops | µm² | kGE |
|---|---|---|---|---|---|
| `sxrv_groupscore` | sky130 | 21 282 | 428 | 137 702.1 | 36.7 |
| `sxrv_groupscore` | IHP sg13g2 | 24 143 | 428 | 252 594.2 | 34.8 |

§21.43 published **34.1 kGE/lane (20 221 cells, 414 FF)** for this block, and that
number was right for the RTL of 30 December.  The block has grown since - the SFU
arbitration work (`b9f4f77`, `a748625`) added the query port and its slot comparators
to the lane - and the current RTL measures 36.7 kGE per lane at 21 282 cells and 428
flops, 2.6 kGE more than the earlier figure.  The IHP point is the current RTL's, and
its flop count (428) matches the sky130 one exactly, which is the check that the two
libraries are measuring the same design.

The arbitration itself is not separately measurable: it is a handful of gates inside the
lane, and the lane cannot be mapped at all (§21.58.7).  What the group-score block does
show is the cost of the *port* it occupies rather than the cost of the arithmetic: the
block carries 428 flops and 36.7 kGE per lane for a function the lane could have done in
its own ALU, and the price of that separation is the port arbitration.

### 21.58.5 The register file is a memory, and here is the bound

The vector register file is the largest single structure in the machine and the only one
the block flow cannot measure: at the baseline geometry one lane holds 64 registers of
32 elements of 64 bits - 128 kbit, 16 KiB - behind four read ports and an eight-way bank
hash (`rtl/sxrv/sxrv_pkg.sv:421-445`), and the mapper does not finish it.  Four attempts
are in the record and none of them reached the mapper's output: the default geometry
(128 kbit) capped at 1 200 s on sky130 and on IHP, and `REGS=8` (16 kbit) capped at
1 800 s on both.  All four are rows with `status = failed` in the variant table.  `ppa/flows/vrf_area.py` measures the same RTL at
geometries small enough to map and fits the result
(`ppa/results/vrf_area_sky130.csv`):

| point | regs × elements | banks | read ports | bits | flops | kGE | kGE per kbit |
|---|---|---|---|---|---|---|---|
| `r4e8b4p1` | 4 × 8 | 4 | 1 | 2 048 | 2 178 | 28.2 | 14.1 |
| `r4e8b4p2` | 4 × 8 | 4 | 2 | 2 048 | 2 308 | 33.2 | 16.6 |
| `r4e8b4p4` | 4 × 8 | 4 | 4 | 2 048 | 2 568 | 43.7 | 21.8 |
| `r4e8b2p4` | 4 × 8 | 2 | 4 | 2 048 | 2 568 | 43.6 | 21.8 |
| `r8e8b4p4` | 8 × 8 | 4 | 4 | 4 096 | 4 616 | 83.6 | 20.9 |
| `r4e16b4p4` | 4 × 16 | 4 | 4 | 4 096 | 4 616 | 82.6 | 20.7 |
| `r8e16b8p4` | 8 × 16 | 8 | 4 | 8 192 | 8 712 | 162.9 | 20.4 |
| `r16e16b8p4` | 16 × 16 | 8 | 4 | 16 384 | 16 904 | 325.7 | 20.4 |

Three things fall out of the sweep, and they are the whole answer to "VRF SRAM macro and
banking":

* **Banking is free in area.**  `r4e8b2p4` and `r4e8b4p4` are the same design with two
  banks and with four: 2 568 flops in both, 43.6 and 43.7 kGE.  The bank hash is a handful
  of gates, and the depth-dependent part of the word multiplexer - the part that does not
  map at this size - is what the extrapolation cannot price.
* **A read port is not free, and its cost is measured at one size only.**  At 2 kbit,
  going from one port to four costs 15.5 kGE (28.2 to 43.7) and 390 flops.  Whether that
  adder grows with the depth is *not* measured: every point above 2 kbit has four ports,
  so the line below is a storage line and not a storage-plus-ports line.
* **The storage line is 20.35 kGE per kbit**, fitted from the two largest points (8 kbit
  at 162.9 kGE and 16 kbit at 325.7 kGE, a slope of 20.35 kGE/kbit).  Applied to the
  baseline lane's 128 kbit that is about **2 600 kGE of flops per lane** - and it is an
  extrapolation eight times beyond the largest measured point, so it is a bound on the
  flop cost and not a measurement of it.

That last number is the one worth having, because it says what the register file is.
The area budget's row for it (`rtl/area/area_budget.csv`: `sxrv,vrf_per_lane,196,...`)
prices 16 KB of storage at 118 kGE plus 78 kGE of read decoders and output muxes - that
is, **it assumes an SRAM macro**, and on that assumption 196 kGE per lane is the right
order.  As flops the same storage is 2 600 kGE: **thirteen times the budget row**, and
8.6 times the 64-wide issue queue's 301 kGE in §21.57.  The budget and the flop cost are
not two measurements of the same thing; they are two different implementations, and the
register file has no area row in the ledger at all because neither of them is a
measurement the block flow can make.

This is why §21.57's queue numbers matter more than they look.  The queue's dependency
bitmaps and the register file's storage are the same question - "what does this structure
cost as memory?" - and the answer in both cases is "as a macro, almost nothing; as flops,
more than the rest of the front end".

### 21.58.6 The matrix engine and the vector engine at the same time

The review asks for a power estimate with the matrix and the vector engines running at
once.  Three ingredients are needed for one, and this repository has two of them.

**The per-engine switched capacitance** is measured: §21.59's `cap_ff` column is the sum
of the library's input-pin capacitances over a block's mapped instances, which is the
capacitance that would be switched if every node toggled every cycle (alpha = 1).  The
whole lane now maps (§21.60), with the register file and the FP arithmetic black-boxed,
so the per-lane figure is the lane's own: **718.9 fF** in sky130 and **979.3 fF** in IHP
sg13g2.  The three vector-side blocks that were measurable on their own - the SFU lane
(path B) at 182.3 fF, the integer pipe at 334.6 fF and the group-score block at 150.0 fF -
are 666.9 fF of that, 93 %, and the remaining 52.0 fF (7 %) is the lane's own logic: the
element policy, the control and the pipeline registers.  The two black boxes are outside
the number, so it is still a lower bound on the lane's load, by the register file's and
the FP unit's own capacitance.

**The concurrency itself is measured, as a duty cycle.**  The attention bench counts the
cycles each engine is busy and the cycles each *pair* is busy at the same time
(`verif/tb_sxrv_mx_attn.sv:2434`).  At 2 048 keys, of 12 383 639 cycles:

| engine | busy cycles | share |
|---|---|---|
| vector unit (RVV) | 12 133 790 | 98.0 % |
| matrix unit | 1 179 444 | 9.5 % |
| SFU | 84 340 | 0.7 % |
| copy engine (DMA) | 46 080 | 0.4 % |

and the pairwise overlaps are `mxu*rvv = 1 098 556`, `sfu*rvv = 82 800`,
`dma*mxu = 13 260`, `dma*rvv = 0`, `dma*sfu = 0`, `mxu*sfu = 0`, all four = 0.  Two
things follow.  The matrix unit's busy time is **93 % concurrent with the vector unit's**
(1 098 556 of 1 179 444), so this program really does run the two engines together
rather than serialising them.  And the copy engine never overlaps the vector unit at
all: the panel fetch happens in the windows where the vector unit has nothing to do.

**What follows from the two.**  While both engines are active the machine switches
`(C_matrix + C_vector) · V²` per second; over the attention kernel the average is the
duty-cycle-weighted version of the same sum, and the vector engine dominates it because
the matrix engine is idle for 90 % of the cycles.  In sky130 at the mapper's 200 MHz
target, the *measured* vector-side load alone gives an alpha = 1 bound of
718.9 fF × 1.8² × 200 MHz = **0.466 mW per lane** while the vector unit is busy; weighted
by its 98 % duty cycle that is 0.456 mW over the kernel, and the 8.9 % of the cycles in
which the matrix engine is also busy carry its load on top of it.  The same bound for the
IHP lane is 979.3 fF × 1.2² × 303 MHz = **0.427 mW** - a lower number at a higher clock,
because that library's supply is lower.

**The matrix engine's own capacitance is not in that number, and the reason is worth
stating.**  The matrix unit (`sxrv_mxu`: the operand buffers, the tile map, the compute
array and the accumulator pool) is one of the largest blocks in the machine.  Its sky130
run spent 5 400 s and reached yosys's SAT-based resource-sharing pass without producing a
netlist; its first IHP run was stopped in the checking pass after 1 800 s.  An IHP run
with `share` omitted and the structural ABC script (`FAST_ABC_BLOCKS`) completed in
2 472.87 s: 724 678 cells, 35 282 FFs (1 728 422.8 um2 sequential), 9 009 555.9 um2 =
1 241.4 kGE at 7.2576 um2/NAND2 (`ppa/results/asic_ppa.csv`).  The operand buffers and
accumulator pool are mapped as standard-cell registers in that run, not SRAM macros, and
no timing, repair, capacitance extraction or power analysis has been run on the
724 678-cell netlist.  So the concurrency estimate above is still the vector engine's
half, measured; the matrix engine's area is measured on IHP, its capacitance is not, and
§21.58.7 states what would be needed to close it.

### 21.58.7 Boundaries

**The lane is measured now, with two black boxes in it.**  `sxrv_lane` instantiates the
behavioural `sxrv_fp_macro`, whose arithmetic is written in `real` types, and the
register file, which is a memory; neither maps, and until now that meant the lane had no
netlist at all.  The flow now black-boxes them (§21.60): a stub generated from each
real module's header is handed to the mapper in place of the module, so the lane's
mapped logic - the integer pipe, the SFU lane, the group-score block, the element policy
and the lane's control - is measured, while a path that begins or ends at a macro pin is
not timed and the macros' own area and capacitance are not in the lane's.  The full-lane
critical path the review asks for is therefore measured *for the mapped logic*, and a
target-node implementation with a real FP macro and a real SRAM would have to be measured
again.

**The matrix engine's area is measured on IHP, its capacitance and timing are not.**
`sxrv_mxu` maps only with the explicit no-share/fast-ABC flow on IHP sg13g2 (724 678
cells, 35 282 FFs, 9 009 555.9 um2 = 1 241.4 kGE); sky130 did not map, and no timing,
repair, STA or capacitance extraction has been run on the mapped netlist.  The
accumulator pool and operand buffers are mapped as standard-cell registers in this run;
a target flow would implement them as macros.  The concurrency estimate is therefore
still the vector engine's half.

**No power flow exists.**  There is no SAIF or VCD in `ppa/`, no `report_power` anywhere
in the flow, and no switching-activity extraction.  The only power-shaped number this
repository can produce is the switched-capacitance bound of §21.59, which assumes every
node toggles every cycle (alpha = 1), counts the load capacitance only - the cells'
internal power and the leakage are not in it - and is therefore an upper bound on the
dynamic power of the cells rather than an estimate of it.

**The SFU's coefficient ROM is a macro, not a row.**  It does not map (§21.58.2), so no
area is claimed for it, and the comparison between the two SFU paths is a comparison of
their lanes.

**The GE unit is a pre-layout normalisation**, exactly as in §21.57.6: it divides an
area by one library's `nand2_1`, so it compares these two libraries with each other and
not with a 16 nm target.

## 21.59 The timing of the mapped netlists

The area flow's answer is an area.  The netlist it produces carries a timing answer as
well, and this section takes it: the slack of the worst register-to-register path at the
period the mapper was asked to hit, the length of that path in cells and in logic levels,
the largest load on it, and the switched capacitance of the whole block.

### 21.59.1 The method

For each point of §21.57 and §21.58 the block is mapped to a standard-cell netlist, the
netlist is rewritten with `write_verilog -simple-lhs` (OpenSTA's structural Verilog
reader cannot parse a concatenation on the left of an `assign`, and the mapper emits
several), and OpenSTA 2.0.17 is run on it with a synthetic SDC:

```
    read_liberty build/pdk/<pdk>.lib
    read_verilog <netlist>
    link_design <block>
    create_clock -name clk -period <period> [get_ports clk_i]
```

The period is **the ABC delay target of the library** - 5 000 ps for sky130 and 3 300 ps
for IHP sg13g2 - because that is the period the mapper was given, and that is what makes
the slack mean something: a positive slack would mean the mapper met its own target, a
negative one means it did not.

Four things are *not* in this model, and each of them changes the numbers:

* **no interconnect.**  Every delay is a cell delay at the load the netlist gives it, and
  a synthesis netlist is unbuffered, so a net that drives hundreds of inputs shows its
  driver at that load.  The path report makes this visible: the largest load on the
  issue queue's worst path is 12.9 pF in sky130 and 21.4 pF in IHP, and one driver at
  9.8 pF accounts for 646 ns of that path's 1 207 ns.
* **no input or output delays.**  Only the clock is constrained, so every reported path is
  register-to-register.
* **no derate, no uncertainty, no clock tree.**  The clock is ideal.
* **no place and route.**  The netlist is a synthesis result.

The switched-capacitance column is the one power-shaped number the flow can produce: the
sum of the library's input-pin capacitances over the netlist's instances is the
capacitance that would be switched if every node toggled every cycle, and
`P = alpha · C · V² · f` with alpha = 1 gives the bound per megahertz.  It counts the
*load* capacitance only - the cells' internal power and the leakage are not in it - and
it assumes an activity factor of one.

Two blocks have no register-to-register path at all: the two multiplier leaves are pure
combinational logic, and OpenSTA reports an infinite slack and no path for them.  They
are rows with `status = combinational` in the table, and their capacitance is still
measured.

### 21.59.2 The table

| block | PDK | point | period (ns) | WNS (ns) | path (ns) | cells / levels | largest load on the path (pF) | switched capacitance (fF) | mW/MHz at alpha = 1 |
|---|---|---|---|---|---|---|---|---|---|
| `int_mul_csa_leaf_wrap` | sky130 | default | 5.0 | - | - | - | - | 241.6 | 0.0008 |
| `sxrv_groupscore` | sky130 | default | 5.0 | -32.5386 | 37.5 | 153 / 150 | 0.05 | 150.0 | 0.0005 |
| `sxrv_int_mul` | sky130 | default | 5.0 | - | - | - | - | 234.0 | 0.0008 |
| `sxrv_int_pipe` | sky130 | `MUL_IMPL=0` | 5.0 | -29.1238 | 34.1 | 92 / 89 | 0.43 | 334.6 | 0.0011 |
| `sxrv_int_pipe` | sky130 | `MUL_IMPL=1` | 5.0 | -36.3496 | 41.3 | 61 / 58 | 0.54 | 360.7 | 0.0012 |
| `sxrv_lane` | sky130 | default | 5.0 | -67.4349 | 72.4 | 254 / 251 | 0.30 | 718.9 | 0.0023 |
| `sxrv_rat` | sky130 | `PHYS=64` | 5.0 | -5.4281 | 10.4 | 34 / 31 | 0.16 | 114.4 | 0.0004 |
| `sxrv_rat` | sky130 | `PHYS=96` | 5.0 | -5.5136 | 10.5 | 44 / 41 | 0.06 | 134.6 | 0.0004 |
| `sxrv_rat` | sky130 | `PHYS=128` | 5.0 | -8.4306 | 13.4 | 40 / 37 | 0.31 | 154.9 | 0.0005 |
| `sxrv_sfu_lane_micro` | sky130 | default | 5.0 | -28.5168 | 33.5 | 145 / 142 | 0.38 | 113.2 | 0.0004 |
| `sxrv_sfu_lane_pwl` | sky130 | default | 5.0 | -61.5447 | 66.5 | 250 / 247 | 0.36 | 182.3 | 0.0006 |
| `sxrv_viq` | sky130 | `PHYS=64` | 5.0 | -1 202.4167 | 1 207.4 | 69 / 66 | 12.85 | 900.7 | 0.0029 |
| `sxrv_viq` | sky130 | `PHYS=96` | 5.0 | -1 162.7601 | 1 167.8 | 75 / 72 | 12.86 | 1 019.8 | 0.0033 |
| `sxrv_viq` | sky130 | `PHYS=128` | 5.0 | -3 304.0938 | 3 309.1 | 85 / 82 | 12.85 | 1 085.1 | 0.0035 |
| `int_mul_csa_leaf_wrap` | IHP sg13g2 | default | 3.3 | - | - | - | - | 315.8 | 0.0005 |
| `sxrv_groupscore` | IHP sg13g2 | default | 3.3 | -34.3001 | 37.6 | 153 / 153 | 0.16 | 202.2 | 0.0003 |
| `sxrv_int_mul` | IHP sg13g2 | default | 3.3 | - | - | - | - | 311.6 | 0.0004 |
| `sxrv_int_pipe` | IHP sg13g2 | `MUL_IMPL=0` | 3.3 | -30.5475 | 33.8 | 106 / 106 | 1.05 | 447.2 | 0.0006 |
| `sxrv_int_pipe` | IHP sg13g2 | `MUL_IMPL=1` | 3.3 | -24.7575 | 28.1 | 144 / 144 | 0.46 | 482.9 | 0.0007 |
| `sxrv_lane` | IHP sg13g2 | default | 3.3 | -109.6284 | 112.9 | 31 / 31 | 2.25 | 979.3 | 0.0014 |
| `sxrv_rat` | IHP sg13g2 | `PHYS=64` | 3.3 | -6.5440 | 9.8 | 38 / 38 | 0.10 | 152.8 | 0.0002 |
| `sxrv_rat` | IHP sg13g2 | `PHYS=96` | 3.3 | -7.0693 | 10.4 | 48 / 48 | 0.11 | 181.3 | 0.0003 |
| `sxrv_rat` | IHP sg13g2 | `PHYS=128` | 3.3 | -10.6967 | 14.0 | 41 / 41 | 0.66 | 204.0 | 0.0003 |
| `sxrv_sfu_lane_micro` | IHP sg13g2 | default | 3.3 | -25.4392 | 28.7 | 144 / 144 | 0.61 | 152.0 | 0.0002 |
| `sxrv_sfu_lane_pwl` | IHP sg13g2 | default | 3.3 | -57.9615 | 61.3 | 284 / 284 | 0.72 | 243.4 | 0.0004 |
| `sxrv_viq` | IHP sg13g2 | `PHYS=64` | 3.3 | -1 300.6857 | 1 304.0 | 83 / 83 | 21.35 | 1 274.6 | 0.0018 |
| `sxrv_viq` | IHP sg13g2 | `PHYS=96` | 3.3 | -2 466.6990 | 2 470.0 | 75 / 75 | 21.41 | 1 394.1 | 0.0020 |
| `sxrv_viq` | IHP sg13g2 | `PHYS=128` | 3.3 | -2 041.0597 | 2 044.4 | 81 / 81 | 24.10 | 1 512.6 | 0.0022 |

The committed table is `ppa/results/asic_ppa_timing.csv`; the `period_ns` column is
reproduced there so that a reader cannot mistake it for a requirement.

### 21.59.3 What the numbers say

**Every block misses the mapper's own target, and by how much is the interesting part.**
The rename file is the closest: its worst path is 10.4 ns against the 5.0 ns the mapper
was asked for, so it misses by a factor of two.  The issue queue is two orders of
magnitude away - 1 207 ns against 5.0 ns - and the reason is not that the queue's logic
is two orders of magnitude deeper.  It is 69 cells against the rename file's 34.

**The delay is the load, not the logic.**  This is measurable rather than arguable,
because the path report prints the load on every net it walks.  On the queue's sky130
path (1 207.2 ns in total) four drivers account for 1 112.8 ns of it - 92 %:

| driver | load | its delay |
|---|---|---|
| `_207888_` (NOR2) | 8.48 pF | 104.1 ns |
| `_157235_` (XOR2) | 12.49 pF | 171.4 ns |
| `_157246_` (CLKINV) | 9.76 pF | 646.6 ns |
| `_172579_` (XNOR2) | 12.85 pF | 190.7 ns |

and the remaining 65 cells on the path share 94 ns between them.  A synthesis netlist
has no wire model and no buffering, so the driver of a net is charged with the full
capacitance of the input pins it feeds - and a cell delay at 10 pF is a hundred times its
delay at 0.1 pF.  Those loads are the queue's dependency bitmaps: one bit per physical
register, fanning out to every entry that watches that register, which is thousands of
input pins on one net.  The largest load is essentially constant across the three queue
widths (12.853, 12.860, 12.853 pF), because the bitmap's width is what sets it, not the
queue's depth.  **The durable numbers in this table are the cell counts and the logic
levels, not the nanoseconds**; the nanoseconds are the delay of this netlist at this
library with no interconnect model, and they would fall by an order of magnitude in a
design that buffers those nets.

**The rename file scales gently, and the queue does not.**  The rename file's path is 31
levels at 64 physical registers, 41 at 96 and 37 at 128 (sky130); its *area* grows 30 %
over that doubling (29.5 → 38.4 kGE, §21.57) while its depth does not.  The queue's path
is 66, 72 and 82 levels over the same widths, and its switched capacitance grows 20 %
(900.7 → 1 085.1 fF) on a 16 % area growth (301.4 → 349.5 kGE).  Neither block's depth
is what doubling the width costs; the area is.

**Path A of the SFU wins on both axes, and the ROM is the price.**  In sky130 path B's
lane is 247 levels and 66.5 ns, path A's is 142 levels and 33.5 ns; in IHP, 284 levels
and 61.3 ns against 144 and 28.7 ns.  With the area of §21.58.2 that is a coherent
picture: path A is 35 % smaller in area and three fifths as deep, and what it costs is
the coefficient ROM, which does not map as standard cells and would be a macro on a
target node.  The two numbers together are the whole of that decision; neither alone is.

**The two multiplier structures are within a few nanoseconds, and the level count does
not predict which one wins.**  In sky130 the CSA pipe has fewer levels on its path (58
against 89) and a longer path (41.3 ns against 34.1 ns), because the tree's cells are
the slower ones; in IHP the two swap places (144 levels and 28.1 ns for the CSA against
106 and 33.8 ns for the segmented).  A level count is not a delay, and the two libraries
do not even agree on which structure is the shorter path.

**The two libraries agree on the capacitance ordering and not on the delay.**  The IHP
netlists switch more capacitance for the same RTL (the queue: 1 274.6 fF against 900.7
fF) and their paths are not systematically shorter or longer.  The IHP library is a
faster library at a 1.93 times larger NAND2, so the same logic is more area and, in the
cells it uses, more capacitance.

### 21.59.4 The switched-capacitance bound

The last two columns are the only power-shaped numbers this repository can produce.  They
are an **alpha = 1 bound**: the sum of the library's input-pin capacitances over a
block's instances is the load that would be switched if every node toggled every cycle,
and `P = C · V² · f` turns that into the bound per megahertz.

The bound has three limits that belong next to it:

* **It counts the load capacitance only.**  A cell's internal power - the charging of
  its own parasitic capacitance - is typically a large fraction of its dynamic power and
  is not in the number.  The bound is therefore *below* the dynamic power of the cells,
  not above it; what it bounds is the part of the dynamic power that the interconnect
  and the following stage pay.
* **It assumes an activity factor of one.**  Nothing in this repository knows which
  nodes toggle: there is no SAIF, no VCD and no `report_power`.  Real switching activity
  on a datapath is far below one, and the bound would fall by the activity factor.
* **It says nothing about leakage**, which on these libraries is the larger term for a
  block that is mostly registers.

What it *is* good for is the comparison: the queue switches 7.9 times the rename file's
capacitance in sky130 (900.7 fF against 114.4 fF) and 8.3 times it in IHP, which is the
same ordering as the area and a different ordering from the logic depth.

### 21.59.5 Boundaries

**There is no target-node timing analysis in this repository.**  No target Liberty, no
SRAM macro models, no SDC and no wire model.  Everything here is sky130 and IHP
sg13g2, cell delays only, and the period is the mapper's target rather than a
requirement.  The slack numbers are **not** a frequency the design achieves, and no
frequency is claimed anywhere in this section.

**The slack is dominated by the load, not by the logic.**  This is the fact that has to
be read before any of the numbers: the worst path's largest load is an order of
magnitude above what a buffered net would carry, because the mapper does not buffer and
the model has no wire.  The structural numbers - the cells on the path and the logic
levels in it - are the durable part; the delays are the delay of this netlist and not of
a design.

**The queue's path is the deep one, and it is a fanout artefact as much as a logic
one.**  The issue queue's dependency bitmaps are one bit per physical register, so the
nets that carry them have thousands of loads; the rename file's structure is a priority
encoder over a free list and its path is an order of magnitude shallower.

**Two blocks have no path to time.**  The two multiplier leaves are combinational, so
OpenSTA reports no path and no slack for them; their switched capacitance is measured
and their timing is not, because there is nothing to time.

**No power number is a power number.**  §21.59.4 is a bound on the switched load
capacitance at alpha = 1, and §21.58.6 combines it with a measured duty cycle to give
an estimate of the *concurrency* between the matrix and the vector engines.  Neither is
a target-node power figure, and this repository has no flow that could produce one.

## 21.60 The whole lane, mapped

The review asks for "the full lane's critical path", and until now this repository could
not answer it: `sxrv_lane` instantiates a behavioural FP macro and a register file, and
the mapper can do neither, so the lane had no netlist at all.  The way out is not to
leave the two out - that is what "no netlist" means - but to put a box around them and
measure everything around the box, and then to say exactly what the box hides.

### 21.60.1 Two black boxes, not two omissions

`ppa/flows/asic_ppa.py` has a black-box path now.  For a block whose sources name a
module the mapper cannot handle, the flow writes a stub for that module into a library
directory and hands yosys that directory (`read_slang --libdir`).  The stub is generated
at run time from the *real* module's header - its parameter list and its ports - so a
change to the port list breaks the mapping instead of silently changing the netlist,
and it carries `(* blackbox *)`, so the mapper keeps the instance and invents no logic
for it.

For the lane the two boxes are `sxrv_fp_macro` - the FP arithmetic, written in `real`
types - and `sxrv_vrf`, the register file.  Everything else in the lane maps: the
integer pipe, the SFU lane, the group-score block, the element policy, the lane's own
control and its pipeline registers.

Two consequences, and both are boundaries rather than results:

* **A path that begins or ends at a macro pin is not timed.**  OpenSTA's structural
  Verilog reader cannot parse a parameterised instance, and it creates `-INF` endpoints
  for a module it does not know, so the timing flow now deletes the instances whose
  cell type is not in the Liberty file before it writes the netlist for OpenSTA.  The
  reported path is the worst path *in the mapped logic*, and a path through the FP unit
  or through the register file is not in the set at all.
* **The macros' area and capacitance are not in the lane's.**  200.2 kGE is the lane's
  mapped logic; the FP arithmetic and the 128 kbit register file are outside it.

### 21.60.2 The area

| PDK | cells | FFs | area (µm²) | NAND2 (µm²) | kGE |
|---|---|---|---|---|---|
| sky130 fd_sc_hd | 107 345 | 4 102 | 751 330.6 | 3.7536 | **200.2** |
| IHP sg13g2 | 118 222 | 4 102 | 1 365 504.5 | 7.2576 | **188.1** |

The lane's geometry is the machine's: 64 registers of 32 elements of 64 bits, an SFU
lane in path B (the PWL arithmetic), the segmented multiplier (`MUL_IMPL=0`), and the
group-score block with the cross-lane arbitration.

The three leaves §21.58 measured on their own are 92 % of it: the integer pipe at
49 741 cells, the SFU's path-B lane at 27 678 and the group-score block at 21 282 are
98 701 of the lane's 107 345.  The 8 644 cells in between (8 %) are the lane's own
logic - the element policy, the control, the mask assembly and the pipeline registers
- or the difference between mapping a leaf alone and mapping it in context, where ABC
can merge logic across the boundary.  The split is not measured, so 8 644 cells is an
upper bound on the lane's own logic, and it is the first honest statement of what the
lane costs *over* the sum of its parts.  In registers the gap is larger: the three
leaves have 1 719 FFs (1 053 + 238 + 428) against the lane's 4 102, so the lane itself
owns 2 383 registers - its pipeline, its eight-entry FP queue and its control state.

### 21.60.3 The timing, and the two paths

| PDK | period (ns) | WNS (ns) | path (ns) | cells / levels | largest load (pF) | switched capacitance (fF) |
|---|---|---|---|---|---|---|
| sky130 fd_sc_hd | 5.0 | -67.4349 | 72.4349 | 254 / 251 | 0.3026 | 718.9 |
| IHP sg13g2 | 3.3 | -109.6284 | 112.9284 | 31 / 31 | 2.2514 | 979.3 |

Both rows are reproducible: two independent runs of the timing flow on each library
returned the same worst slack, the same path and the same capacitance to the last
digit.

**The two libraries' worst paths are different structures, and the difference is the
point.**  In sky130 the worst path is the SFU's PWL divider: from
`u_sfu.gen_pwl.u_impl.state_q[0]` to `u_sfu.gen_pwl.u_impl.res_q[21]`, 251 logic
levels, the restoring-division residue network carried from the divider's state
register to the residue bit 21, 72.4 ns.  It is a *logic* path: the largest single
delay on it is 4.2 ns and the other 250 cells share the rest, which is what a deep
chain looks like.

In IHP the worst path is 33 levels and 112.9 ns, and it is a *load* path.  Two drivers
carry 94.2 ns of the 112.8 - 83 % - because the nets they drive have 393 and 399 loads:
the lane's control and select words, fanned out to every element of the SFU's 64 lanes
with no buffering.  The same netlist's `flush_i` alone has 330 loads and `fp_q_rd[0]`
331, and the three largest fanouts in the whole lane are 399, 393 and 365.

So the same RTL, in two libraries, produces two different critical paths: one deep and
logic-bound, one shallow and fanout-bound.  A design that buffers its control fanout
would move the IHP number by an order of magnitude and leave the sky130 number nearly
where it is.  This is the same lesson as the issue queue's path in §21.59.3, and it is
why the cells and the levels are the durable part of this table and the nanoseconds are
not.

### 21.60.4 What the lane's capacitance says about §21.58.6

The concurrency estimate in §21.58.6 was built from three leaves plus a statement that
the lane itself was missing.  The lane's own number is measured now: 718.9 fF in sky130
against the leaves' 666.9 fF - the 7.8 % that is the lane's own logic - and 979.3 fF
in IHP.  At the two libraries' mapper targets the alpha = 1 bound of §21.59.4 is
therefore **0.466 mW per lane** in sky130 at 200 MHz and **0.427 mW** in IHP at 303 MHz,
and the duty-cycle-weighted vector-side figure over the attention kernel is 0.456 mW
at the measured 98 % vector duty.

The matrix engine's half of that sum is still missing: `sxrv_mxu`'s IHP area is measured
now (1 241.4 kGE, §21.58.6/§21.61.3), but its capacitance is not (no timing or parasitic
run on the 724 678-cell netlist), so the concurrency estimate still has one measured
term and one bounded one.

### 21.60.5 Boundaries

**The two black boxes are outside every number in this section.**  No path through the
FP macro or the register file is timed, and neither one's area nor its capacitance is in
the lane's 200.2 kGE or 718.9 fF.  On a target node the FP arithmetic would be a hard
macro or a synthesised unit and the register file a compiled SRAM, and both would change
the lane's critical path - the register file's most of all, because it sits between the
lane's write and read ports.

**This is still not a target-node timing analysis.**  No target Liberty, no SRAM
models, no SDC and no wire model; the period is the mapper's target and the slack is
not a frequency the design achieves (§21.59.5).

**This is one lane of eight.**  A core has eight lanes and the die has four cores, so
the die's vector-side load is 32 times this, and the register file's share is per lane.

## 21.61 The acceptance ledger

The review's P0 and P1 lists are this round's acceptance criteria.  This section is the
ledger: for every criterion, the command that ran it, the exit status, the check count
and where the log is.  It ends with the criteria that are **not** evidenced, and that
last list is the part a reader should not skip.

Every row is reproducible from a clean checkout with the command in the second column:
`make <target>` rebuilds the bench and runs it, and `scripts/run_sim.sh` turns a
self-reported `FAIL` or a non-zero error count into a non-zero exit, so `rc = 0` is the
bench's own verdict and not the wrapper's.  This round's logs are under
`/tmp/opencode/verify/` (one file per row, and `summary.txt` as the roll-up); they are
not committed, because they are large and because the benches and the goldens they
compare against are committed, so every number here can be re-derived from the command.

### 21.61.1 P0: system correctness

| criterion | command | rc | checks | log |
|---|---|---|---|---|
| an older scalar's page fault may not be overtaken by a younger vector's retire or store | `make soc-order` | 0 | 18 / 0 (twice) | `soc-order.log` |
| CV-X-IF reject and result write-back in the same cycle | `make sim-cvxif-wb` | 0 | 30 / 0 | `sim-cvxif-wb.log` |
| HBLSU store prestart, and a non-OKAY BRESP | `make sim` (tb_sxrv_hblsu at ST_FIFO 4, 2 and 8) | 0 | 407 / 0 at each depth | `sim.log` |
| HBLSU store restart: multi-outstanding, out-of-order BRESP, post-restart counts, non-idempotent serialization | `make sim-hblsu-restart` | 0 | 47 / 0 | `hblsu_restart.log` |
| HOLSU misalignment, bus error and fault restart | `make sim` (tb_sxrv_holsu) | 0 | 132 / 0 | `sim.log` |
| FP8 conversion in custom-2; manifest disjoint from the independent standard tables | `make enc-gen-check; make sim-enc-manifest` | 0 | 670 / 0 (39 custom x 613 standard, 0 intersections) | `enc_seg.log` |
| FP8 conversion group end-to-end on the custom-2 encoding | `make sim-fp8cvt` | 0 | 103 / 0 | `sim-fp8cvt.log` |
| Attention NaN detection | `make sim-mx-attn` | 0 | 36 / 0 | `sim-mx-attn.log` |
| FP owner ordering, mixed precision, back-pressure, and a late result after a flush | `make sim-fp-owner` | 0 | 93 / 0 | `sim-fp-owner.log` |
| the same owner-FIFO bench against the real cvfpu/FPnew wrapper (`SXRV_USE_CVFPU`) | `make sim-fp-owner-fpu` | 0 | 93 / 0; 145 lane + 100 Path A launches returned in acceptance order | `sim-fp-owner-fpu.log` |
| the real cvfpu through the lane, the core and the SFU path A | `make sim-fpu`, `make sim-sfu-core-micro-fpu`, `make sim-sfu-micro-fpu` | 0 | `make sim-fpu`: 62 / 0 (FPU macro), 169 / 0 (lane), 925 / 0 (core); `make sim-sfu-core-micro-fpu`: 919 / 0; `make sim-sfu-micro-fpu`: 19 / 0 (SFU micro) and 18 / 0 (FPU macro) | `sim_fpu_real.log`, `sfu_core_micro_fpu.log`, `sfu_micro_fpu.log` |

Four of these carry a negative control, which is what makes the positive result worth
something:

* **The encoding conflict checker.**  `make enc-gen-check` replays the old OPFVV placement
  (`0x33/0x34/0x35/0x36/0x37/0x3E`) against the same vendored `riscv-opcodes` data and
  requires it to find four standard collisions — `vfwredosum.vs`, `vfwadd.wv`,
  `vfwsub.wv`, `vfwmsac.vv` — before accepting the empty intersection of the current custom
  list (§21.50.3).  The old placement failed the actual decoder on those four codes; a
  checker that did not report them would not be a conflict test.
* **The commit ordering.**  On the unfixed tree the same bench fails with 4 errors and
  exit 134; on the fixed tree it is 18 / 0 (§21.47).  The bench's own evidence is a
  counter, not a comment: `order: trap_cycle=4390 vadd_retired_before_trap=0
  vst_retired_before_trap=0 wbeats_before_trap=0` - no younger vector instruction
  retired and no vector store beat reached the bus before the older scalar's fault
  resolved.
* **The NaN detector.**  The bench poisons its own scratch with a NaN and an Inf and
  checks that the detector fires: `self-test scratch: NaN=1 Inf=1 flagged=2
  max=1.000e+30` and `PASS T4 the non-finite detector fires on a poisoned scratch NaN
  and Inf`.  Without that self-test the run's "no non-finite value reached any result"
  would also pass on a detector that never fires, which is exactly the hole §21.51
  closed.
* **The shared maximum.**  The bench recomputes the *old* algorithm with the
  hardware's own arithmetic and shows it degenerating: `negative control: low query
  l = 0.000e+00, zero denominators = 6` (§21.53).

The same round's regression, so that the eight rows above are read against a machine
that is otherwise quiet: `make sim` gives the sequencer 353 / 0, the peripheral unit
66 / 0, the lane 166 / 0, the group-score block 101 / 0, the page-table walker 46 / 0,
the translator 35 / 0, the mask unit 27 / 0, the address-range unit 40 / 0, the HBLSU
407 / 0 at each of `st_fifo = 4 / 2 / 8`, the HOLSU 132 / 0, and the core 703 / 0 and
925 / 0; `make sim-lmul` 108 / 0; `make sim-diff` 190 / 0 against Spike's committed
goldens over two iterations at VLMAX 256; `make sim-sfu` clean (SFU math 3 / 0, lane
12 / 0, micro 19 / 0, reduce 23 / 0); `make sim-sfu-core-micro` 919 / 0; `make sim-shim`
83 / 0; `make lint` rc 0; `make tc-encodings` 103 / 103; `make soc-build` rc 0 (after
the RTL edit, so the `sim_soc` binary is current with `soc-trap`/`soc-irq`/`soc-order`);
and, on the SoC side, `make soc-trap` 21 / 0, `make soc-irq` 41 / 0, `make soc-order`
18 / 0 twice and `make soc-ctx` 12 / 0 (9 510 cycles, 633 accepts, 424 dispatches).

### 21.61.2 P1: tensor milestone 5

| criterion | command | rc | checks | log |
|---|---|---|---|---|
| per-query maximum and denominator | `make sim-mx-attn` | 0 | 36 / 0 | `sim-mx-attn.log` |
| a wide dynamic range between queries | the same run | 0 | the per-query chunk-max spread is 4.0 / 163.0 / 307.0 | the same |
| VRF → Matrix operand bypass | `make sim-mx-v2p` | 0 | 31 / 0 | `sim-mx-v2p.log` |
| QK^T over several K blocks — **partial** | `make sim-mx-attn SIM_ARGS="+HD=128"` | 0 | 36 / 0; 16 K blocks, 204 panel-pair commits at HD 128; **only `NQ = 8`, `NDV = 8`** | `attn_hd128.log` |
| multiple value tiles / multiple resident output accumulators — **partial** | `make sim-mx-attn SIM_ARGS="+NKEY=24 +NVT=2"`; `SIM_ARGS="+NKEY=24 +NVT=4"`; `SIM_ARGS="+HD=128 +NKEY=2048 +NVT=2"` | 0 | 36 / 0 at each; NVT=2 `nvt=2 ndv=16`, 326 544 cycles, 36 panel commits (24 at NVT=1), AXI `read=218 write=64`; NVT=4 `nvt=4 ndv=32`, 502 704 cycles, 60 commits, AXI `read=326 write=96`; P/panel region beats 0 / 0; max P error 2.235e-08 and max output error 2.073e-05 identical to NVT=1; NVT=2 also at HD 128 / NKEY 24: 36 / 0, 333 738 cycles (216 commits), AXI `read=1838 write=64`, vector attribution identical to HD 8; joint HD 128 × NKEY 2048 NVT=2: 36 / 0, 15 556 701 cycles (18 432 commits), `dma=522240 mxu=1318658 sfu=90528 rvv=14598483`, AXI `read=156674 write=2088`, P/panel region 0 / 0, max P / output errors identical to the joint NVT=1 baseline (1.384e-87 / 1.353e-19, 0 / 6.077e-09), attribution `active=639500 granules=4269568 masked=16356 tail=7031149 perm=13579730 bank=2988856 raw=14613073 sfu_wait=90528 mxu_wait_rvv=176640`; still **partial** because NVT=4 joint is not measured and value dimension 64/128 is not supported (`NVT_MAX=4`) | `attn_mvt2_n24.log`, `attn_mvt4_n24.log`, `attn_mvt2_hd128_n24.log`, `attn_mvt2_hd128_nkey2048.log` |
| segmented reduce + broadcast in custom-2 (`vsegmaxu.v`, `vsegsumf.v`) | `make sim-perm`; `make enc-gen-check; make sim-enc-manifest` | 0 | `sim-perm`: 40 / 0 (32 engine cases including segment maximum broadcast 0x305 / 0x412, VL=8 tail agnostic ones, FP32 sum 36.0 broadcast, plus the 8 split-counter cases); manifest 670 / 0, 39 custom x 613 standard, 0 intersections | `sim_perm_counters.log`, `enc_seg.log` |
| segmented Softmax on the query-major `+SEG=1` path — **partial** | `make sim-mx-attn SIM_ARGS="+NKEY=24 +SEG=1"`; `SIM_ARGS="+NKEY=24 +HD=128 +SEG=1"`; `SIM_ARGS="+NKEY=128 +SEG=1"`; `SIM_ARGS="+HD=128 +NKEY=2048 +SEG=1"` | 0 | 36 / 0 at all four; 186 935 cycles vs 238 567 baseline (HD 8), 194 129 vs 245 712 (HD 128), 490 846 vs 862 809 (128 keys); joint HD 128 × NKEY 2048: 6 716 652 vs 12 997 495 cycles (-48.3 %), `dma=506880 mxu=1402866 sfu=51023 rvv=5861611`, 17 408 commits, AXI `read=152066 write=2072` with P/panel 0 / 0, max errors identical to baseline, attribution `active=746668 granules=2434048 masked=16356 tail=3461897 reduce=0 perm=5312974 bank=1371645 raw=5812071 sfu_wait=51023 mxu_wait_rvv=324096`; still `NQ = 8, NDV = 8`; 512-key segmented and segmented+NVT=2 joint not measured; layout conversion inside `perm_cycles`, `reduce_cycles=0` | `attn_seg_nkey24.log`, `attn_seg_hd128_n24.log`, `attn_seg_nkey128.log`, `attn_seg_hd128_nkey2048.log` |
| fence-removal pipelining probe — **partial** | `make sim-mx-attn SIM_ARGS="+NKEY=24 +SEG=1 +PIPE=1"` | 0 | 36 / 0; 187 046 cycles vs 186 935 with the explicit fences, `perm_cycles=174038` unchanged, `viq_raw_stall=167656` vs `166669`, `sfu_wait_cycles=620` vs `538`; no gain, so the fences stay the default and no cross-chunk pipeline schedule is claimed | `attn_seg_pipe_nkey24.log` |
| head dimension 32 / 64 / 128 | `make sim-mx-attn SIM_ARGS="+HD=32"` / `"+HD=64"` / `"+HD=128"` | 0 | 36 / 0 at each | `attn_hd32.log`, `attn_hd64.log`, `attn_hd128.log` |
| sequence length 128 / 512 / 2 048 | `make sim-mx-attn SIM_ARGS="+NKEY=128"` / `"+NKEY=512"` / `"+NKEY=2048"` | 0 | 36 / 0 at each | `attn_nkey128.log`, `attn_nkey512.log`, `attn_nkey2048.log` |
| the joint HD 128 × NKEY 2048 stress | `make sim-mx-attn SIM_ARGS="+HD=128 +NKEY=2048"` | 0 | 36 / 0; 12 997 495 cycles, `dma=506880 mxu=1255732 sfu=84340 rvv=12133790`, AXI `read=152066 write=2072` with zero in the P/panel region, max P error 1.384e-87 (plain) / 1.353e-19 (causal), max output error 0 (plain) / 6.077e-09 (causal); attribution `rvv_active_elem=606732 rvv_issued_granules=4004352 rvv_masked_elem=16356 rvv_tail_cycles=6246659 reduce_cycles=0 perm_cycles=11226522 vrf_bank_stall=2465421 viq_raw_stall=12104208 sfu_wait_cycles=84340 mxu_wait_rvv=176640`; still `NQ = 8`, `NDV = 8` | `attn_hd128_nkey2048.log` |
| RVV busy-cycle attribution (split counters, §21.68) | `make sim-mx-attn` | 0 | 36 / 0; `rvv_active_elem=7628 rvv_issued_granules=53504 rvv_masked_elem=164 rvv_tail_cycles=85476 reduce_cycles=0 perm_cycles=222034 vrf_bank_stall=34289 viq_raw_stall=231046 sfu_wait_cycles=993 mxu_wait_rvv=2070 seg_reduce_cycles=0 seg_broadcast_cycles=0 layout_gather_cycles=80266 layout_slide_cycles=123316 old_vd_fetch_cycles=53250 perm_source_wait=5888 perm_writeback_wait=0` | `attn_base_counters_n24.log` |
| the causal mask | `make sim-mx-attn` | 0 | 36 / 0 - the -inf sentinel exactly where the mask says, and exactly NQ(NQ-1)/2 masked scores | `sim-mx-attn.log` |
| FP8, TF32 and BF16 score-error statistics (**score pass only; not full FP8/BF16 attention**) | `make sim-mx-attn SIM_ARGS="+FMT=1"` | 0 | 9 / 0 | `attn_fmt.log` |
| zero AXI traffic for the intermediate P block | `make sim-mx-attn` and `make sim-mx-v2p` | 0 | `read=164 write=48` on the buses, `in the P/panel region read=0 write=0` | both |
| DMA / MXU / RVV / SFU utilisation counters | `make sim-mx-attn` | 0 | `dma=540 mxu=14126 sfu=993 rvv=234364`, with the six pairwise overlaps | `sim-mx-attn.log` |

The partial rows are deliberately marked, and the distinction is the review's own:

* **K direction and value direction are different register-residency questions.**  The K
  blocks stream through one resident score accumulator; that is exercised from HD 8 to
  HD 128.  The output side now has a run-time value-tile count (`+NVT=1..4`, `NDV = 8·NVT`,
  each output tile its own accumulator id and each value pass its own B1 panel) and NVT=2
  is measured at NKEY 24 HD 8, NKEY 24 HD 128 and the joint HD 128 × NKEY 2048 geometry
  (15 556 701 cycles, 36/0, §21.67), with NVT=4 at NKEY 24 HD 8.  The K-block and
  value-tile dimensions are independent, joint NVT=4 is not measured, and the value
  dimension is capped at 32 by the three-bit accumulator id and the four-MiB memory map
  (`NVT_MAX = 4`; 64/128 columns are not covered).  The K-block result alone is therefore
  not evidence for a multiple-value-tile resident accumulator at every geometry.
* **The segmented mode is measured on 24, 128 and the joint 2 048-key geometry.**  The
  segmented group is implemented and unit-checked (§21.67), and the `+SEG=1` Attention path
  passes 36 / 0 at NKEY 24 (HD 8 and HD 128), NKEY 128 (HD 8) and the joint HD 128 × NKEY
  2048 geometry (6 716 652 cycles); a split layout/segmented attribution now exists (§21.68:
  NKEY 24 `seg_reduce=2208 seg_broadcast=3744 layout_gather=82666 layout_slide=54644`), while
  the 512-key segmented row and a joint segmented + NVT=2 run are not in this evidence.
* **`+FMT=1` is a separate score-pass measurement, not full FP8/BF16 attention.**  It runs
  the matrix score pass in each format and measures the score error; the Softmax and P×V
  pass above it remain the binary32 path.  A full mixed-precision attention chain has not
  been run.
* **VLEN utilisation is not throughput.**  A complete SEW-32 vector register holds 512
  elements (`VLEN = 16 384` bit) and an 8-element per-query row is 1.56 % of it; per-chunk
  Softmax is a sequence of short vector operations (reductions, broadcasts, gathers,
  slides, mask updates, rescales, one per query, layout conversion).  The measured
  utilisation is the attribution table of §21.54.5 — 7 628 active elements over 234 364 VFU
  busy cycles, 0.0325 active elements per busy cycle — not a capacity ratio.

What the rows rest on, in the runs' own numbers:

* **The P block never travels through memory.**  `PASS T4 the probability block never
  travelled through memory` and `PASS T4 the AXI monitor was live while the
  probability block stayed off the bus`, with the monitor seeing 164 reads and 48
  writes on the buses and none of them in the P or panel region; the bypass bench
  agrees: `zero AXI beats touched the P/panel region over the whole run`.
* **The narrow formats are measured, not asserted equal.**  Against the exact
  reference: TF32 1.675e-02 max / 1.006e-02 RMS, BF16 3.046e-02 / 9.541e-03, FP16
  4.011e-03 / 1.802e-03, FP8 4.873e-01 / 1.975e-01 - FP8's worst error is
  twenty-nine times TF32's, which is the number that says the format's precision and
  not the test's.
* **The head dimension is the matrix unit's work.**  At HD 32 / 64 / 128 the copy
  engine is busy 1 620 / 3 060 / 5 940 cycles and the matrix unit 14 300 / 14 540 /
  15 020, while the vector unit's 234 364 does not move at all.
* **The sequence length moves the copy engine and the matrix unit together.**  At 24 /
  128 / 512 / 2 048 keys the copy engine is busy 540 / 2 880 / 11 520 / 46 080 cycles
  and the matrix unit 14 126 / 74 004 / 295 060 / 1 179 444, and the vector unit
  overlaps the matrix unit for 13 186 / 68 956 / 274 844 / 1 098 556 cycles - 93 % of
  the matrix unit's busy time at the longest length.
* **The longest run reproduces the committed numbers exactly.**  12 383 639 cycles,
  `dma=46080 mxu=1179444 sfu=84340 rvv=12133790`, AXI `read=13826 write=2072` with
  zero in the P/panel region, `max |P error| = 2.235e-08`, 36 / 0, 5 591 s.  The joint
  HD 128 × NKEY 2 048 stress stretches that to 12 997 495 cycles: the head dimension
  raises the copy engine to 506 880 and the matrix unit to 1 255 732 busy cycles while
  the vector unit stays at 12 133 790 (the 8 × 8 per-chunk Softmax does not depend on
  HD), AXI reads rise from 13 826 to 152 066 with still zero in the P/panel region, and
  the attribution scales with the 256 chunks: `rvv_active_elem=606732`,
  `perm_cycles=11226522`, `vrf_bank_stall=2465421`, `viq_raw_stall=12104208`,
  `mxu_wait_rvv=176640`.  That baseline row is still one query tile (`NQ = 8`) and one
  value tile (`NDV = 8`), and it ran 7 049 s.  The same geometry with NVT=2 is
  15 556 701 cycles (18 432 commits, `mxu=1318658`, `rvv=14598483`, AXI `read=156674
  write=2088`), and with `+SEG=1` is 6 716 652 cycles (`mxu=1402866`, `rvv=5861611`, same
  AXI beats and errors); both pass 36 / 0.

### 21.61.3 What is not evidenced

This is the list the review should read as the open items.  None of them is a defect a
bench could have caught; they are measurements this repository has no flow for, and
each one is named with the reason.

1. **Target-node frequency and power.**  There is no target Liberty, no SRAM macro
   model, no SDC and no wire model in this repository.  §21.57 to §21.60 are sky130
   and IHP sg13g2 with the *mapper's own delay target* as the period: the slack numbers
   are not a frequency the design achieves, and the switched-capacitance numbers are an
   alpha = 1 bound on the load capacitance, not a power figure.
2. **The matrix engine's area, capacitance and power.**  `sxrv_mxu` maps on IHP SG13G2
   only with the explicit no-share/fast-ABC flow: 724 678 cells, 35 282 FFs
   (1 728 422.8 um2 sequential), 9 009 555.9 um2 = 1 241.4 kGE (7.2576 um2/NAND2), with
   the operand buffers and accumulator pool mapped as standard-cell registers; the
   sky130 run still does not finish mapping (5 400 s at the SAT share pass).  No timing,
   repair, STA or capacitance extraction has been run on the 724 678-cell netlist and
   there is no power model, so the matrix half of the concurrency estimate in §21.58.6
   is a bound and no timing or power number is claimed for the matrix unit.
3. **The real floating-point unit's out-of-order possibility.**  The tree carries the
   real `cvfpu` (`deps/cva6/core/cvfpu`), and the owner FIFO is verified against the
   cvfpu/FPnew wrapper (`make sim-fp-owner-fpu`, 93 / 0): the wrapper is built around
   one merged FPnew ADDMUL unit and returned all 145 lane launches and 100 Path A
   launches in acceptance order.  The wrapper is not architecturally guaranteed to
   stay in order if a future configuration splits operation groups or adds internal
   pipelines; the assertions in `sxrv_lane` are the tripwire for that change, and the
   FIFO would then need an owner tag on the return path instead of relying on
   acceptance order (§21.52).
4. **The vector functional unit.**  `sxrv_vfu` elaborates now, with the three macro
   boundaries black-boxed (`sxrv_fp_macro`, `sxrv_vrf`, `sxrv_sfu_coeff`): the
   `sxrv_sfu_reduce.sv` loops are bounded and the debug `$error` blocks in
   `sxrv_cvt.sv` / `sxrv_vfu.sv` are guarded by `ifndef SXRV_SYNTH`, and slang +
   `hierarchy` completes in 55.5 s (`vfu_elab_test3.log`).  Full standard-cell
   synthesis of the unit is still pending: a no-share/fast-ABC probe on IHP sg13g2
   completed the pass list down to `opt_expr` but was stopped by its 3 600 s guard
   (`rc = 124`, peak 37 GB RSS, `vfu_ihp_fastabc.log`), so the execution unit's own
   area and timing are not measured and the lane's row is not the whole unit's.
5. **The register file.**  The flop-array geometry does not map in the flow (128
   kbit and REGS=8 both time out on both libraries), which is the reason the SRAM
   path exists.  Both SRAM-bank configurations now pass the functional bench and
   map as standard-cell wrappers with the macro boundary black-boxed, and the
   8-bank 1RW geometry is selected on measured read-conflict and lane-issue
   numbers (§21.62).  What remains open is target-node macro timing, a timable path
   through the macro pins, and the macro Verilog simulation.
6. **The SFU's coefficient ROM.**  `sxrv_sfu_coeff` - 3 456 x 64 bits - does not map in
   1 800 s on either library, so path A's area is path A's *lane*, not path A.
7. **Any path through the lane's black boxes.**  The FP macro and the register file are
   black boxes (§21.60), so a path that begins or ends at a macro pin is not timed.
8. **The review's wider judgement.**  The eight P0 rows close the review's P0 list and
   the eleven P1 rows close its P1 list, but the review's own table - "Linux 可用的精确
   异常" (Linux-usable precise exceptions), "完整 RVV ISA 合规" (full RVV ISA
   compliance) and "ASIC PPA 收敛" (ASIC PPA convergence) - is not closed by them.
   The trap and interrupt benches (21 / 0 and 41 / 0) touch the SoC's ordering, and
   the PPA work above is two open PDKs with the target node still unmeasured; §21.63
   now measures high-fanout ranking, `repair_design` buffering/sizing and
   placement-parasitic STA on two IHP sg13g2 points, but neither meets the mapper
   period and no target Liberty/SDC/wire model exists.  The random RVV differential
   (§21.64) exercises eight generated programs across four element families against
   Spike, which narrows the differential gap to a random subset; it does not close full
   RVV ISA compliance.  The remaining RVV ISA gaps are listed in their own sections and
   are not in this round's scope.


### 21.61.4 P1: the random RVV differential

| criterion | command | rc | checks | log |
|---|---|---|---|---|
| generated RVV programs across four element families against Spike | `CROSS=/usr/bin/riscv64-linux-gnu- SPIKE=/tmp/opencode/spike/spike make sim-diff-random RAND_SEEDS="0 1 2 3 4 5 6 7"` | 0 | 4 / 0 per seed, 8 seeds; every word of `C` matches Spike byte for byte | `rand_seed0.log` … `rand_seed7.log` |

The generator, the four families, the strip-mining and the exactness of the floating
comparison are described in §21.64.  The directed `make sim-diff` was re-run on the same
tree and still passes 190 / 0.



## 21.62 SRAM-backed register file: two bank geometries measured and one selected

The P0 physical request was a P64 register file backed by SRAM macros with two
synthesizable configurations - 8 lanes x 8 banks x 1RW and 8 lanes x 4 banks x 1R1W if
the target macro supports it - selected from operand-collector, bank-conflict and
writeback measurements rather than from a capacity ratio.  The RTL now carries both
behind one port list: `sxrv_vrf` has a `MEM_IMPL` parameter (0 flop array, 1 1RW SRAM,
2 1R1W SRAM), with package selection through `SXRV_VRF_MEM_IMPL` / `VRF_BANKS`, and
the memory wrappers live in `rtl/sxrv/sxrv_sram.sv`.  `sxrv_sram_1rw` is one 128 x 128
bit bank (8 banks per lane, one read or one write per bank per cycle);
`sxrv_sram_1r1w` is one 256 x 128 bit bank (4 banks per lane, independent read and
write ports per bank).

### 21.62.1 Functional checks across the three memories

`make sim-vrf-config` (rc 0, **208 / 0**, `vrf_config_sim.log`) puts the flop array,
the 8-bank 1RW SRAM and the 4-bank 1R1W SRAM behind the same ports and runs the same
checks on all three before measuring any conflicts:

* writes of two granules of one 128-bit word with full byte strobes, then full-word
  readback: catches a byte-strobe or sub-word-address mistake in either SRAM mapping;
* a fill window with per-granule strobes (full granule, low four bytes, upper two bytes)
  and a readback of the expected merged words: the fill port's 8-granule window is the
  one place where the window width and bank count interact;
* a same-cycle read and write to one bank: on the flop array and the 1R1W memory both
  are accepted and the read returns the old word; the 1RW memory denies the write
  (`rd_gnt = 1`, `wr0_ready = 0`), the bench retries the write, and the final read
  sees the new word on every configuration;
* `make sim-geo` still passes at the three element widths (6 / 0 geometry) and the
  read-port hash bench passes 6 / 0 `tb_sxrv_vrf_banks`.

The lane itself was run under each configuration: `tb_sxrv_lane` is 166 / 0 with the
default flop array, 166 / 0 with `-DSXRV_VRF_MEM_IMPL=1` and 166 / 0 with
`-DSXRV_VRF_MEM_IMPL=2`.  The two issue-rate checks are bounded by the bank count:
the 8-bank configuration keeps the original one-element-per-cycle bound, while the
4-bank configuration admits up to the three cycles per element that its read
arbitration can need; all result-correctness checks are unchanged.

### 21.62.2 Conflict, writeback and fill-denial measurements

The same three-operand read stream walks eight register triples x 32 elements (256
elements, 768 granted reads) through each memory.  Mode 0 is read-only; mode 1 adds a
continuous writeback request every cycle; mode 2 additionally adds a continuous fill
window every cycle.  The stream holds a port's request until granted, as the lane's
operand collector does, so fixed-priority arbitration cannot starve a port across
elements.

| memory | mode | cycles | read-conflict cycles | read grants | wr0 denied | wr1 denied |
|---|---|---|---|---|---|---|
| flop, 8 banks | 0 | 256 | 0 | 768 | 0 | 0 |
| flop, 8 banks | 1 | 256 | 0 | 768 | 0 | 0 |
| flop, 8 banks | 2 | 256 | 0 | 768 | 120 | 0 |
| 1RW, 8 banks | 0 | 256 | 0 | 768 | 0 | 0 |
| 1RW, 8 banks | 1 | 256 | 0 | 768 | 4 | 0 |
| 1RW, 8 banks | 2 | 256 | 0 | 768 | 19 | 230 |
| 1R1W, 4 banks | 0 | 480 | 224 | 768 | 0 | 0 |
| 1R1W, 4 banks | 1 | 480 | 224 | 768 | 0 | 0 |
| 1R1W, 4 banks | 2 | 480 | 224 | 768 | 480 | 0 |

The table separates the three effects the review named:

* **Read conflicts.**  The 8-bank 1RW serves all three operands in one cycle on every
  element of the stream (0 conflict cycles, 256 cycles).  The 4-bank 1R1W cannot:
  224 of its 480 cycles have at least one ungranted read port and the stream takes
  480 cycles instead of 256.  Banks, not port direction, decide the element rate.
* **Writeback under read pressure.**  With no fill, the 1RW denies a writeback in 4 of
  256 cycles on a read bank; with a fill competing too, 19 cycles.  The flop array
  denies 120 cycles under the same continuous fill (fill has priority) and the 4-bank
  1R1W denies 480/480 because a 4-word fill window spans all four banks on every cycle.
* **Fill under read pressure.**  The 1RW fill is denied in 230 of 256 cycles when a
  read owns its bank; the 1R1W fill is never denied because its write port is
  independent, but its fill also consumes a bank in the write-arbitration comparison.

The lane-level cost matches the stream: with the 8-bank flop the 32-element FP64 FMA
is 37 cycles (1.15 per element) and the 64-element packed FP32 FMA is also 37 cycles
(0.57 per element); with the 8-bank 1RW they are 37 cycles (1.15) and 40 cycles
(0.62).  With the 4-bank 1R1W both are 69 cycles (2.15 and 1.07 per element) - the
three-operand conflict roughly doubles the issue cost.  The selection is therefore
the **8-bank 1RW SRAM**.  It costs a slightly larger macro area than 1R1W and 16.2
kGE versus 7.5 kGE of surrounding standard-cell logic, and its packed FP32 FMA costs
3 extra cycles (40 versus 37 on flops), but it preserves the one-element-per-cycle
issue rate and has no read conflicts on the measured streams.

### 21.62.3 Area of the two SRAM-backed configurations

The IHP sg13g2 macro library reports:

| macro | LEF / Liberty area (um2) | macros per lane | per-lane macro area | macro kGE at 7.2576 um2/NAND2 |
|---|---|---|---|---|
| `RM_IHPSG13_1P_64x64_c2_bm_bist` | 50 489.1328 | 32 (8 banks x 4) | 1 615 652.2 um2 (1.616 mm2) | 222.6 |
| `RM_IHPSG13_2P_256x32_c2_bm_bist` | 96 266.6251 | 16 (4 banks x 4) | 1 540 266.0 um2 (1.540 mm2) | 212.2 |

`asic_ppa.py` maps `sxrv_vrf` with the SRAM wrappers black-boxed (their real module
headers are read from `sxrv_sram.sv`, the file is dropped from the read), so the
standard-cell part is a measurement and the array area is the macro row above, not a
silent omission:

| configuration | cells | FFs | std-cell area (um2) | std-cell kGE | total per lane incl. macros | total area per lane |
|---|---|---|---|---|---|---|
| 1RW, 8 banks | 8 712 | 20 | 117 319.1 | 16.2 | 238.8 kGE | 1.733 mm2 |
| 1R1W, 4 banks | 4 208 | 16 | 54 664.2 | 7.5 | 219.8 kGE | 1.595 mm2 |

Both are below the 2 600 kGE per lane bounded from the flop-array fit (20.35 kGE/kbit
x 128 kbit).  The experiment rows are in `ppa/results/asic_ppa_vrf_sram.csv` (mapped
at `efeac25` with the macro wrappers black-boxed; the `caveat` column says the row is
the surrounding standard-cell logic only).  The macro area is the IHP library's area
and the standard-cell area is an IHP mapper-target number; neither is a target-node
sign-off number, and no timing through the SRAM macro pins is claimed (§21.59.5).

### 21.62.4 Boundaries

* The macro instances under `SXRV_SRAM_IHP` wire the same ports to the IHP 1P/2P
  macros, but the functional and conflict runs above use the behavioural wrappers;
  macro-model simulation and macro-pin timing remain open.
* The SRAM wrappers are black boxes in the standard-cell mapping, so the 16.2 / 7.5
  kGE is the register file's arbitration, address decode and byte-strobe logic only.
* The 1R1W configuration is kept, tested and mapped; it is not selected for the P64
  default.  It remains the configuration for a target macro that cannot provide a
  1RW bank depth/width pair.


## 21.63 High-fanout ranking, repair and placed timing on IHP sg13g2

The review's PPA list asked for the path from a mapped netlist to a placement-aware timing
number: rank high-fanout nets, check the transition and capacitance limits, insert buffers
and resize gates (`repair_design`), estimate parasitics after an initial placement, and
compare timing before and after the repair.  `ppa/flows/asic_ppa_repair.py` (target
`make ppa-repair`, table `ppa/results/asic_ppa_repair.csv`, logs under `ppa/logs/repair/`)
runs that sequence for one (block, PDK, parameter) point.

### 21.63.1 The sequence, and what each stage measures

* **Mapping and netlist.**  The point is mapped by the host Yosys with the same
  `read_slang` + `synth -flatten` + ABC `-D <mapper target>` sequence as `asic_ppa.py`.  An
  existing mapped point is reused only when its `.point.json` sidecar agrees on block, PDK,
  parameter and `rtl_commit`; otherwise it is re-mapped.  The `simple_lhs` transform writes
  a structural Verilog netlist whose instances the fanout ranker can parse.
* **High-fanout ranking.**  Every net is ranked by load pin count and the sum of its loads'
  Liberty input-pin capacitance (`<stem>.fanout.txt`).  A net whose driver is an instance
  output is also flagged as internal, so a primary-input clock (`clk_i`) and an internal
  logic net can be read separately.
* **Pre-repair STA.**  OpenROAD (IIC image, 26Q4) reads the IHP sg13g2 LEF/Liberty and the
  structural netlist, creates the `clk_i` clock at `3.3 ns` (the IHP mapper's ABC target),
  sets `set_wire_load_model -name Zero`, and reports the worst slack, the worst path with
  level/capacitance/fanout fields, `report_check_types -max_capacitance -violators`, and
  `report_check_types -max_slew -violators`.  The stage is bracketed by
  `STAGE_PRE_BEGIN/END` in the log.
* **Repair.**  `repair_design -max_utilization 0.55` inserts buffer trees and resizes
  gates on the violating nets.  Its own log lines give buffers inserted / nets touched and
  instances resized.  A post-repair STA repeats the same checks (`STAGE_POST_*`).
* **Placement and parasitics.**  `initialize_floorplan -utilization 55 -aspect_ratio 1.0`,
  `make_tracks`, `place_pins` on Metal3/Metal4, `global_placement -density 0.65`,
  `detailed_placement`, then `set_wire_rc` on the signal/clock layers and
  `estimate_parasitics -placement`.  The placed STA (`STAGE_PLACED_*`) is therefore a
  placement-parasitic estimate, not routed extraction.  Every open item here is IHP
  sg13g2 with the mapper's target period; none of these numbers is a target-node frequency.

### 21.63.2 The first repaired point: `sxrv_groupscore`

| measure | pre-repair | post-repair | placed (parasitics estimated) |
|---|---|---|---|
| WNS (ns) | -22.239 | -21.852 | -27.553 |
| max-capacitance violators | 4 | 2 | 39 |
| max-slew violators | 118 | 0 | 351 |
| worst capacitance (pF) | 0.542 | 0.542 | 0.852 |
| worst slew (ns) | 2.796 | - | 3.420 |
| reported path levels | 154 | 175 | 156 |
| reported path arrival (ns) | 25.539 | 25.152 | 30.853 |

The high-fanout ranker put `clk_i` first (428 loads, 1.185 pF) and the internal net
`_02060_` next among internal nets (100 loads).  Repair inserted **272 buffers in 927
nets** and resized **1 instance**.  The climb in reported path-level count after repair
(154 -> 175) is the inserted buffer levels appearing in the reported path; the WNS moved
only 0.387 ns, so for this block the repair reduced slews and capacitance violations but
did not remove the logic-depth bottleneck.  Placement then added estimated wire load
(0.852 pF / 3.42 ns slew, 39 cap and 351 slew violators) and made WNS 5.31 ns worse than
the pre-repair number.  Floorplan: 684.43 x 684.43 um (468 444.4 um2), detailed-placement
utilization 55.4 %.  Like the VIQ point below, this netlist was mapped from the tree
just before `efeac25`; the uncommitted files (the VRF/lane/HOLSU edits) are not
instances in `sxrv_groupscore`.

### 21.63.3 The VIQ P128 point, and what the high fanout was hiding

`sxrv_viq` at `PHYS=128` was the path the review singled out: 17 529 sequential
elements, a long combinational depth, and a load far beyond an ordinary standard-cell
driver.  The point maps to 152 993 cells (17 529 FFs, 2 398 335.7 um2 = 330.5 kGE at
7.2576 um2/NAND2).  Its netlist sidecar records `rtl_commit =
5271a7c...-dirty`: the dirty files at mapping time were the VRF/lane/HOLSU work
committed in `efeac25`, none of which is an instance inside `sxrv_viq` (only the
package's unrelated VRF parameters changed).

| measure | pre-repair | post-repair | placed (parasitics estimated) |
|---|---|---|---|
| WNS (ns) | -1 129.436 | -122.461 | -221.455 |
| max-capacitance violators | 640 | 303 | 1 097 |
| max-slew violators | 151 730 | 76 143 | 133 297 |
| worst capacitance (pF) | 20.428 | 10.329 | 13.796 |
| worst slew (ns) | 222.675 | 83.525 | 112.554 |
| reported path levels | 75 | 99 | 86 |
| reported path arrival (ns) | 1 132.736 | 125.761 | 224.755 |

The high-fanout ranker (top five, then the internal logic nets):

| rank | loads | load pF | driver | net |
|---|---|---|---|---|
| 1 | 17 529 | 48.551 | primary input | `clk_i` |
| 2 | 10 848 | 55.182 | constant | `1'h1` |
| 3 | 6 683 | 33.990 | primary input | `rst_ni` |
| 4 | 6 338 | 18.327 | primary input | `flush_i` |
| 5 | 3 040 | 13.762 | flop Q | `commit_idx_o[0]` |
| 8 | 1 735 | 5.369 | internal gate | `_087550_` |
| 9 | 1 731 | 5.258 | internal gate | `_087585_` |
| 10 | 1 727 | 5.288 | internal gate | `_087560_` |

`repair_design -max_utilization 0.55` inserted **4 834 buffers in 5 142 nets** and
resized **481 instances**.  The effect on the two review measurements is large and
specific:

* the worst pin capacitance on the reported path falls from **20.428 pF to 10.329 pF**
  and the worst slew from **222.675 ns to 83.525 ns**, and slew violators drop from
  151 730 to 76 143 while capacitance violators drop from 640 to 303.  This is the
  high-fanout network the review suspected: buffering and sizing does move it;
* the WNS moves from **-1 129.436 ns to -122.461 ns**, about 1 007 ns, and the reported
  path arrival from 1 132.736 ns to 125.761 ns, while the reported level count rises
  from 75 to 99 because the inserted buffers add levels.  The block is still far
  from meeting the 3.3 ns mapper period - this is a mapper-target STA on IHP sg13g2,
  not a frequency claim - and the remaining delay is no longer just the single
  20 pF load;
* after floorplan (2 109.285 x 2 109.285 um = 4 449 083.2 um2, 55.1 % detailed
  placement utilization), `set_wire_rc` + `estimate_parasitics -placement` adds
  estimated wire load: WNS -221.455 ns, worst cap 13.796 pF and worst slew 112.554 ns,
  with 1 097 cap and 133 297 slew violators.  The placement estimate is therefore
  worse than the post-repair zero-wire estimate by about 99 ns; the pre-repair number
  was taken with `set_wire_load_model -name Zero` to match the mapper's zero-wire
  target, so these three columns are not mixed wire models.

The number that answers "how much was high fanout?" is the pre-repair 20.428 pF on the
reported path with 640 cap / 151 730 slew violations versus the pre-repair WNS: the
path runs through 75 reported levels and 1 132.736 ns, and even after buffer insertion
the post-repair zero-wire arrival is still 125.761 ns (224.755 ns with the placement
parasitic estimate).  Buffering removed the extreme load, not the logic depth; further
PPA work has to attack the logic, not only nets.


### 21.63.4 The SFU lane PWL point: short path, long logic depth

`sxrv_sfu_lane_pwl` is the smallest mapped point repaired so far (30 101 cells, 238 FF,
315 810.3 um2 = 43.5 kGE).  Its top fanout is the clock (238 loads, 0.659 pF) followed by
reset (238 loads, 1.211 pF); the highest internal net is `_01378_` with 173 loads (0.582 pF),
an OR2 tree feeding a 173-pin control cone.

| measure | pre-repair | post-repair | placed (parasitics estimated) |
|---|---|---|---|
| WNS (ns) | -39.840 | -37.351 | -47.541 |
| max-capacitance violators | 7 | 4 | 9 |
| max-slew violators | 588 | 89 | 290 |
| worst capacitance (pF) | 0.705 | 0.425 | 0.876 |
| worst slew (ns) | 3.435 | 2.533 | 3.076 |
| reported path levels | 278 | 281 | 287 |
| reported path arrival (ns) | 43.140 | 40.652 | 50.842 |

`repair_design -max_utilization 0.55` inserted **533 buffers in 779 nets** and resized
**3 instances**.  The fanout repair cuts slew violators from 588 to 89 and the worst pin
capacitance roughly in half (0.705 -> 0.425 pF), and the WNS moves only 2.49 ns because
the path is 278 logic levels deep rather than load-limited - the same shape as
`sxrv_groupscore`, where the bottleneck is the combinational chain.  Placement adds its
estimated wire load (0.876 pF / 3.076 ns, 9 cap and 290 slew violators) and makes WNS
7.70 ns worse than pre-repair.  Floorplan 766.42 x 766.42 um (587 399.6 um2), detailed
placement utilization 55.2 %.



### 21.63.5 The segmented integer pipeline point

`sxrv_int_pipe` (segmented multiplier, 54 210 cells, 1 053 FF, 599 450.5 um2 = 82.6 kGE)
has the clock as its largest load (1 053 loads, 2.917 pF) and its highest internal net
`_034997_` at 384 loads (1.124 pF), a NOR3 reaching the multiplier/MAC control.

| measure | pre-repair | post-repair | placed (parasitics estimated) |
|---|---|---|---|
| WNS (ns) | -19.731 | -16.974 | -20.253 |
| max-capacitance violators | 39 | 15 | 244 |
| max-slew violators | 9 682 | 930 | 6 182 |
| worst capacitance (pF) | 1.339 | 0.756 | 1.213 |
| worst slew (ns) | 15.899 | 5.525 | 7.458 |
| reported path levels | 103 | 128 | 128 |
| reported path arrival (ns) | 23.031 | 20.274 | 23.553 |

`repair_design` inserted **859 buffers in 728 nets** and resized **10 instances**:
slew violators fall from 9 682 to 930 (90 %) and worst capacitance from 1.339 to
0.756 pF, while WNS moves 2.76 ns and the reported path arrival 2.76 ns.  Placement adds
estimated wire load again: WNS -20.253 ns with 244 cap and 6 182 slew violators, 0.52 ns
worse than the pre-repair zero-wire point.  Floorplan 1 053.5 x 1 053.5 um
(1 109 872.8 um2), detailed placement utilization 55.2 %.

### 21.63.6 The full lane point

`sxrv_lane` is the block with the register file and FP arithmetic black-boxed (§21.60):
after the SRAM-backed VRF geometry was selected (§21.62), the lane's mapped logic is
118 654 cells, 4 198 FFs, 1 374 569.9 um2 = 189.4 kGE, mapped at `e3369ed`.  `clk_i` is
again the largest load (4 198 loads, 11.627 pF); the highest internal net is `_030404_`
with 398 loads (1.359 pF), followed by `_030409_` (377 loads, 1.140 pF) and `_030372_`
(366 loads, 1.078 pF); the ranking is in
`ppa/logs/repair/sxrv_lane_ihp-sg13g2.fanout.txt`.

| measure | pre-repair | post-repair | placed (parasitics estimated) |
|---|---|---|---|
| WNS (ns) | -42.071 | -38.448 | -49.607 |
| max-capacitance violators | 102 | 99 | 346 |
| max-slew violators | 16 962 | 3 103 | 14 335 |
| worst capacitance (pF) | 1.810 | 1.810 | 2.154 |
| worst slew (ns) | 15.641 | 7.888 | 10.032 |
| reported path levels | 289 | 291 | 296 |
| reported path arrival (ns) | 45.371 | 41.748 | 52.907 |

`repair_design` inserted **2 389 buffers in 2 888 nets** and resized **35 instances**:
slew violators fall from 16 962 to 3 103 (82 %) and worst slew from 15.641 to 7.888 ns,
while the worst capacitance on the reported path stays 1.810 pF and WNS moves 3.62 ns.
Placement adds estimated wire load again: WNS -49.607 ns with 346 cap and 14 335 slew
violators, 11.16 ns worse than pre-repair.  Floorplan 1 595.010 x 1 595.010 um
(2 544 056.9 um2), detailed placement utilization 55.1 %.  The FP macro and VRF remain
black boxes, so no path through them is timed (§21.60.5).

The sixth point, `sxrv_rat`, is not in the table: remapping it in this flow entered the
standard ABC pass and had not returned after 50 minutes (the `--timeout` guard bounds
OpenROAD, not synthesis), so the default block list now names only the five measured
points and no row or timing claim is written for `sxrv_rat`.




## 21.64 The random RVV differential against Spike

`make sim-diff` proves the two committed kernels (SEW-64 STREAM triad and SEW-32 integer add)
against Spike's answers, but two fixed programs do not exercise a random instruction
sequence.  `scripts/gen_random_diff.py` fills that gap with a generated program per seed:

1. The seed selects one of four element families: `e32` integer, `e32` binary32, `e64`
   integer and `e64` binary64.  The data array values are arbitrary 32/64-bit integers for
   the integer families, and small nonzero integers in `[-7, 7]` for the floating families
   so every sum and product of the two-to-four-operation sequence is exact in binary32 and
   binary64 and the comparison needs no tolerance.
2. It emits an `m1` strip-mined loop whose fixed pointer registers are `a1/A`, `a2/B`,
   `a3/C` at `0x80010000`, `0x80020000`, `0x80030000`; the loop loads all three arrays,
   applies two to four randomly chosen supported lane operations (integer `vadd`, `vsub`,
   `vand`, `vor`, `vxor`, `vmul`; FP `vfadd`, `vfsub`, `vfmul`, `vfmacc`, all `.vv`
   unmasked), stores `v3`, and advances the pointers by `vl * element-size`.  The element
   count is above Aurora's `vlmax` (256 at e64, 512 at e32) and not a multiple of 64, so
   the RTL strip-mines at least two strips with a partial last strip while Spike's smaller
   `vlmax` strip-mines differently.  The toolchain is the RISC-V GNU compiler, the
   reference is Spike running the linked ELF and dumping `C` after it reaches `done`.
3. The loop body's vector words (the `vsetvli`, three loads, the operations and the store)
   are extracted from `objdump`; the testbench preloads the same bytes `A/B/C` through its
   back door, issues those exact compiler encodings through `sxrv_core` with the program's
   own scalar pointer bookkeeping, and compares every word of `C` in memory against
   Spike's dump byte for byte.  Nothing in the expected array is computed in the bench.
4. `scripts/run_sim.sh ./build/obj_diff/sim_diff +rand_only ...` skips the directed bench
   and runs only this section; four checks cover the loop shape, completion, queue drain
   and byte comparison.

Measured at `e3369ed`, which added the random-diff generator and testbench, with
`CROSS=/usr/bin/riscv64-linux-gnu-` and
`SPIKE=/tmp/opencode/spike/spike` (the generator writes `build/rand_diff/seedN/`):

| seed | family | N | element bytes | operations (`v3` stored last) | strips (RTL) | checks | log |
|---|---|---|---|---|---|---|---|
| 0 | e32 int | 562 | 4 | `vmul.vv`, `vxor.vv`, `vor.vv` | 2 | 4 / 0 | `rand_seed0.log` |
| 1 | e32 FP | 528 | 4 | `vfsub.vv`, `vfmacc.vv` | 2 | 4 / 0 | `rand_seed1.log` |
| 2 | e64 int | 266 | 8 | `vxor.vv`, `vadd.vv`, `vxor.vv` | 2 | 4 / 0 | `rand_seed2.log` |
| 3 | e64 FP | 273 | 8 | `vfsub.vv`, `vfsub.vv` | 2 | 4 / 0 | `rand_seed3.log` |
| 4 | e32 int | 556 | 4 | `vand.vv`, `vxor.vv` | 2 | 4 / 0 | `rand_seed4.log` |
| 5 | e32 FP | 588 | 4 | `vfsub.vv`, `vfmacc.vv`, `vfsub.vv`, `vfadd.vv` | 2 | 4 / 0 | `rand_seed5.log` |
| 6 | e64 int | 274 | 8 | `vor.vv`, `vsub.vv`, `vor.vv`, `vxor.vv` | 2 | 4 / 0 | `rand_seed6.log` |
| 7 | e64 FP | 317 | 8 | `vfmacc.vv`, `vfsub.vv`, `vfsub.vv` | 2 | 4 / 0 | `rand_seed7.log` |

Every seed printed `bad_words=0` and matched every 64-bit image word of `C` (281, 264, 266,
273, 278, 294, 274 and 317 words respectively); the generated assembly and linker map are
in each `build/rand_diff/seedN/rand.S` and `rand.elf`, and the regenerable driver is
`make sim-diff-random RAND_SEEDS="0 1 2 3 4 5 6 7"` (with `CROSS`/`SPIKE` set; it needs
`dtc` on `PATH` because Spike shells out to it).  The directed `make sim-diff` suite was
re-run on the same tree and still passes its 190 / 0 checks.

This is a differential over the supported lane operations and exact values, not a full
RVV ISA compliance test: it is masked-free, `m1`, e32/e64 only, two to four operations per
strip, no `vsetvl` variants beyond `ta,ma`, no strided/gather or segment loads, and no FP16
or BF16 lane.  The minimum RTL execution sequence for a seed ran two strips at both
element widths, so the strip-mining pointer bookkeeping is exercised on both.


## 21.65 P2 status: Linux recovery and the segmented tensor mode

The review's P2 rows are next-round work, not closed by this round's P0/P1 evidence.
What exists and what does not:

| P2 item | what is evidenced today | what is not |
|---|---|---|
| Linux context switch | `soc-vs` (359 lines) proves mstatus.VS/sstatus.VS ownership, VS=Off trapping, user-mode vector CSR access, vector register/CSR save-and-restore across a context-shaped sequence, and nonzero `vstart`; `soc-smode` reaches S-mode with Sv39 translation and `sfence.vma`; `soc-ctx` 12 / 0 runs two U-mode tasks (A vl=8, 16 iterations; B vl=4, 24 iterations) that yield through ecall, with an M-mode handler saving scalar a0..a5, resume PC, vl/vtype and v1..v4 and mrets to the other task; the stored arrays (A 16×A / 16×B over 8 elements; B 24×B / 24×A over 4 elements with words 4..7 untouched) prove per-task vector state and vl across the repeated switches; 9 510 cycles, 633 accepts, 424 dispatches, no faults | no OS scheduler or Linux kernel, no S-mode/sret task switch, no independent vtype restoration (the handler saves vtype but reissues a fixed e64,m1 `vsetvli`), no FP/CSR full-context switch, and no claim of a task switch under a real thread library |
| exception recovery | `soc-trap` 21 / 0 and `soc-irq` 41 / 0 check precise traps with nonzero `vstart` re-execution through a handler and ordering against older/younger scalar exceptions; `soc-order` 18 / 0 checks that a younger vector retire/store cannot overtake an older scalar page fault; `soc-ctx` adds ecall trap handling that saves/restores vector state and scalar context and returns with `mret`; `sim-hblsu-restart` 47 / 0 covers store restart against idempotent RAM, out-of-order BRESP, intermediate errors and serialization of non-idempotent bursts; `soc-urecov` 31 / 0 adds a U-mode Sv39 demand-paging test where delegated scalar load/store page faults reach an S-mode handler that writes the leaf PTE, flushes the write-back D$, issues `sfence.vma` and re-executes, plus a U-mode vector load access fault recovered at `vstart=128` (§21.66) | the store-restart non-idempotent policy is unit-level and disabled in the backend/SoC; the vector backend remains an untranslated physical-address master, so the vector fault in `soc-urecov` is a bus end-of-memory access fault rather than a translated PTE fault; no Linux kernel, process model or user-level re-execution of arbitrary page mappings; no claim of Linux recovery |
| user-mode long program | user-mode vector accesses exist in `soc-vs`; `soc-ctx` runs U-mode vector work across 40 task slices (16+24 iterations, 9 510 cycles, 633 accepts, 12 / 0) with ecall traps to a handler; `soc-len` runs 1K..64K elements in M-mode; `soc-ulen` 11 / 0 runs the same strip-mined kernel in U-mode (M-mode sets PMP, `mret` to the loop, `mstatus.MPP=U`), 1K elements at 1 418 cycles and 64K elements at 55 744 cycles, with the authority log `priv M -> U translate=0`, `auth_priv_log == "U"` (§21.66) | no OS preemption/time-slice test, no S-mode/sret user return, no user-mode Sv39 page-table fault recovery inside the long stream (the `soc-ulen` image runs Bare), and no claim of a Linux user program |
| segmented reduction + broadcast | implemented in custom-2 (`C2_SEGRED`, `vsegmaxu.v` / `vsegsumf.v`), `sxrv_perm` FSM + FP macro, 670 / 0 manifest and 36 / 0 unit bench; query-major `+SEG=1` Attention Softmax passes 36 / 0 at NKEY 24 HD 8 and HD 128, NKEY 128 HD 8 and joint HD 128 × NKEY 2048, the last at 6 716 652 cycles against 12 997 495 baseline (-48.3 %) with `perm_cycles` 5 312 974 against 11 226 522, granules 2 434 048 against 4 004 352 (§21.67) | no 512-key segmented row and no segmented + NVT=2 joint run at a long geometry; the layout-conversion `vrgather`/slide operations are inside the same `perm_cycles` aggregate with no separate counter; active elements per VFU busy cycle are 0.054 at 24 keys, 0.101 at 128 keys and 0.127 at the joint 2048-key geometry (still far below the 64 segments of a 512-element SEW-32 register), and `reduce_cycles` stays 0 because segmented ops classify under `XOP_SEGRED`/permute |
| pipelined tensor scheduling | `+PIPE=1` removes the four explicit fences around the causal-mask compare/masked-move pairs, relying on the VIQ RAW bitmap and renaming, and still passes 36 / 0 at NKEY 24 HD 8: 187 046 cycles against 186 935 with fences, `perm_cycles=174038` unchanged, `viq_raw_stall` 167 656 against 166 669 | no gain from removing those fences (111 cycles worse), so they remain the default; no cross-chunk pipeline schedule (the tile map's two shadow slots and one score accumulator id still serialise the chunk boundary), so matrix/vector overlap remains the frame's busy-cycle counters, not a schedule for the segmented mode |

The next-round implementation for the tensor row is deliberately not half-built here:
an 8 x 8 tile in the query-major layout has eight contiguous eight-element segments, so a
segment reduce can run max and sum per segment across the 64 elements in one register
and a segment broadcast can repeat each result across its own eight elements.  That
replaces the per-query gather/slide chain whose 94.7 % permute share is the measurement
above.  The layout conversion from the key-major panel order is part of that design and
must be measured separately; no throughput number is claimed before it is built and
benchmarked.


## 21.66 P2 Linux-shaped tests: U-mode long stream and page-table-walking recovery

Both kernels are new assembly images under `verif/toolchain/soc/`, built by
`scripts/build_soc_prog.sh` and driven by new `Makefile` targets.  The bench gains
`run_urecov_kernel`, `fill_urecov_inputs`, and the `ulen` / `urecov` whitelist and
dispatch entries in `verif/tb_sxrv_soc.sv`.

**Long user-mode stream (`soc-ulen`).**  `soc_len.S` gains a `UMODE` preprocessor path:
the M-mode prologue sets `pmpaddr0 = -1`, `pmpcfg0 = 0x0F`, points `mtvec` at a
non-delegated-trap recorder, loads `mepc = umode_start`, clears `mstatus.MPP` and does
`mret`.  With `-DUMODE` unset the image is still byte-identical to `soc_stream.hex`
(checked by `make soc-prog-len`).  Two images are built: `soc_ulen1k` (1K elements,
addresses `0x8000_2000/0x8000_4000/0x8000_6000`) and `soc_ulen64k` (`-DNSTRIP=256` over
`0x8010_0000/0x8020_0000/0x8030_0000`).

| program | elements | cycles | elements/cycle | checks | authority log | log |
|---|---|---|---|---|---|---|
| `soc_ulen1k` | 1 024 | 1 418 | 0.722 | 11 / 0 | `M -> U`, `translate=0`, `priv=U` | `/tmp/opencode/verify/soc_ulen1k.log` |
| `soc_ulen64k` | 65 536 | 55 744 | 1.175 | 11 / 0 | `M -> U`, `translate=0`, `priv=U` | `/tmp/opencode/verify/soc_ulen64k.log` |

Commands (`build/obj_soc/sim_soc` built by `make soc-build`, rc=0, Verilator 75.9 s):

```
./build/obj_soc/sim_soc +prog=verif/toolchain/golden/soc_ulen1k.hex +kernel=ulen +n=1024 +osd=4 \
  +abase=0x80002000 +bbase=0x80004000 +cbase=0x80006000          # rc=0, checks=11 errors=0
./build/obj_soc/sim_soc +prog=verif/toolchain/golden/soc_ulen64k.hex +kernel=ulen +n=65536 +osd=4 \
  +abase=0x80100000 +bbase=0x80200000 +cbase=0x80300000 +max_cycles=8000000  # rc=0, checks=11 errors=0
```

The bench checks every C[i] == 3i in binary64, the trap-loop termination, vector-queue
drain, `auth_priv_log == "U"` and `auth_translate_cycles == 0`.  This is a single long
U-mode strip-mined program, not a Linux process: it runs in Bare translation, has no
page table, no preemption and no scheduler.

**Page-table-walking exception recovery (`soc-urecov`).**  `soc_urecov.S` builds Sv39
identity page tables in M-mode (`PT_ROOT=0x8000_C000`, `PT_L1=0x8000_B000`,
`PT_L0=0x8000_A000`), maps the user text page (0x8000_0000, U|R|W|X|A|D) and data/flag
pages U=1, leaves pages 4 and 6 invalid, maps page 5 (trap log), page 8 (the S-mode
handler, U=0) and page 10 (the L0 page itself, U=0) for S-mode access, delegates
instruction/load/store access faults and all page faults (`medeleg` bits 1,5,7,12,13,15)
to S-mode, sets `stvec` to `urecov_handler`, enables Sv39 in `satp`, sets `mstatus.SUM`,
and `mret`s to U-mode.  Three U-mode faults then exercise the handler:

1. scalar load from unmapped VA `0x8000_4000` (cause 13, load page fault): handler
   computes VPN0 from `stval`, writes leaf `(PPN<<10)|0xD7` into `PT_L0`, flushes the D$
   (`fence rw, rw` + `fence.i`), issues `sfence.vma` and `sret`; the retried load reads
   the sentinel `0x1234_5678_9ABC_DEF0`;
2. scalar store to unmapped VA `0x8000_6F00` (cause 15, store page fault): same path,
   and the probe store lands `0x55AA_55AA_55AA_55AA` in the freshly mapped page;
3. vector load with base `0x80FF_FC00` (VL=256, e64): its beat at element 128 is
   `0x8100_0000`, one byte past the SoC memory, giving load access fault cause 5 with
   `vstart=128`.  The S-mode handler records the trap, sets `a0 = 0x8000_2400` and
   `sret`s; hardware resumes at element 128, so elements 0..127 keep the preloaded OLD
   values `0x1000+e` and 128..255 read NEW `0x2000+e`.

Measured (`./build/obj_soc/sim_soc +prog=verif/toolchain/golden/soc_urecov.hex
+kernel=urecov +osd=4 +max_cycles=4000000`, rc=0, log
`/tmp/opencode/verify/soc_urecov.log`): `checks=31 errors=0`, 17 901 cycles, 12 accepts,
4 dispatches, 1 fault.  Authority trace:

```
[13029] authority: satp.PPN=00008000c mprv=0 mpp=U sum=1 mxr=0
[13068] authority: priv M -> U, translate=0 asid=0
[13109] authority: priv U -> S, translate=1 asid=0
...
authority: priv=USUSUSU translate_cycles=4831 sfence=3 satp_ppn=00008000c mprv=0
```

The bench checks all three trap log entries (cause, mepc in the user text page, tval,
vstart), the two demand-written PTEs, the probe store, the sentinel read, the 256-element
merged vector array, the U-mode status word `0x5552_4543_4F56_5F4B` and the empty
failure word.  The authority transition string is `USUSUSU` with 4 831 translated cycles
and 3 `sfence.vma` pulses.  Honest limitation: the vector backend is an untranslated
physical-address master (§15, `soc-smode`), so the vector fault here is an end-of-memory
bus access fault recovered at `vstart=128` from the scalar base register, **not** a vector
Sv39 page fault; and this is a hand-built kernel, not Linux.

## 21.67 Segmented reduce + broadcast and multiple value tiles

The P2 tensor row asked for a segmented reduction + broadcast execution mode and a
pipelined schedule; the P1 rows asked for multiple independent value tiles and the RVV
busy-cycle attribution.  This section records the two pieces now built and measured.  The
attribution that motivated the segmented design is §21.54.5.

### 21.67.1 Encoding and legality of the segmented group

The segmented group lives in custom-2 (`0x5B`), funct3 = `C2_SEGRED` (`010`), not in the
OP-V space.  Its two manifest entries are `vsegmaxu.v` and `vsegsumf.v` in
`verif/opcodes/sxrv_custom.opcodes`; with them the manifest has **39 custom entries against
613 standard entries, 0 intersections**, and the generated bench is **670 / 0**
(`enc_seg.log`).  The sub-op is bits [31:26]: `F6_SEGMAXU = 6'h00` (unsigned 32-bit
maximum per segment) and `F6_SEGSUMF = 6'h01` (ordered binary32 sum per segment).  Bit 25
is fixed `vm = 1` (unmasked), source `vs2` is [24:20], reserved-zero `vs1` is [19:15], and
`vd` is [11:7].  A segment is eight contiguous SEW-32 elements, and the reduced value is
broadcast into every element of its own segment.

`sxrv_cross_op` classifies only those two sub-ops as `XOP_SEGRED` (`OP_VALU` / `FU_VFU`).
`sxrv_vfu` accepts the operation only for `vstart = 0`, SEW 32, LMUL 1, `vta = 1`,
`vm = 1`, `vs1 = 0`, `vl` a multiple of 8 and `vl <= VLEN / SEW`; anything else faults
precisely in the unit instead of running the engine on geometry it does not own.

### 21.67.2 Execution in `sxrv_perm`

`sxrv_perm` adds an FSM (`ST_SEG_START`, `ST_SEG_FP_REQ`, `ST_SEG_FP_WAIT`,
`ST_SEG_WR`), a read kind `RK_SEG_GRAN`, and one shared `sxrv_fp_macro` instance `u_seg_fp`
with `LATENCY = 3`.  One segment is four SEW-32 granules of two elements.  The maximum path
compares the two 32-bit halves of each granule against a per-segment accumulator; the sum
path issues one packed binary32 (`fmt = 2`) macro add per granule and then one scalar
(`fmt = 1`) horizontal add of the two packed partial sums.  The result is written as
`{r, r}` across all four granules, which is the broadcast over the segment's eight
elements.  Segments whose start `seg * 8 >= vl` are tail segments and write the agnostic
ones pattern into every remaining granule.  Macro status flags are ORed into `flags_o`.

`make sim-perm` checks it on the unit bench's 2-lane x 4-granule x 2-element geometry
(16 elements, two segments): segment 0 maximum `0x305` and segment 1 maximum `0x412` are
broadcast across their eight elements, VL = 8 writes agnostic ones into the tail segment,
and the FP32 sum of 1..8 is broadcast as 36.0.  Result: rc 0, **36 / 0**
(`/tmp/opencode/verify/sim_perm_seg.log`).

### 21.67.3 Segmented Softmax in the Attention bench

`verif/tb_sxrv_mx_attn.sv` gains a query-major runtime path (`+SEG=1`).  The two key-major
score halves `SC0` / `SC1` are joined with `vslideup.vx` offset 32 into one 64-element tile
(element `8k + q` holds score `[k][q]`), then transposed once with `vrgather.vv` using
`T(i) = (i % 8) * 8 + (i / 8)` so element `8q + k` holds score `[q][k]`.  That map is its
own inverse, so the same index register transposes P back.  An order-preserving key
transform (`vsra` / `vor` / `vxor`) feeds `vsegmaxu.v` and `vsegsumf.v` at VL = 64, SEW 32,
`vta = 1`: each query is one 8-element segment, so one instruction produces each query's
chunk maximum or chunk sum broadcast over its own eight elements.

The running maximum and running sum stay in that broadcast layout, so `exp(score - m)`
needs no per-query gather, and the broadcast alpha matches the output accumulator's
query-major row layout directly (`vslidedown` by 32 for the second accumulator half).
P is transposed back to key-major into `R_P1` for the `vmpanel` A1 path.  The denominator
is compacted for storage with one gather at VL = 8 using index `8i`.  The layout work is
therefore one slide up, one transpose in and one transpose out per chunk, plus the
denominator gather in `run_phase`; all three gather/slide operations are inside the
`perm_cycles` aggregate.  There is no separate layout-conversion counter in this build, so
the measured net change below includes the layout work and does not isolate it.

Measured at the default 24-key, HD 8 geometry (plain and causal phases together, 36 / 0):

| path | cycles | VFU busy | `perm_cycles` | issued granules | active elements | tail cycles | bank stall | raw stall | SFU wait | max \|P error\| / output error |
|---|---|---|---|---|---|---|---|---|---|---|
| baseline (butterfly softmax) | 238 567 | 234 396 | 222 034 | 53 504 | 7 628 | 85 716 | 34 529 | 231 078 | 1 010 | 2.235e-08 / 2.073e-05 |
| `+SEG=1` segmented softmax | 186 935 | 182 843 | 174 038 | 37 632 | 9 932 | 57 719 | 24 468 | 166 669 | 538 | 2.235e-08 / 2.073e-05 |
| `+SEG=1 +PIPE=1` fence probe | 187 046 | 183 017 | 174 038 | 37 632 | 9 932 | 58 407 | 25 396 | 167 656 | 620 | 2.235e-08 / 2.073e-05 |

The segmented path removes 21 632 cycles (-9.1 %) at this geometry, with a larger fall in
the permute share: `perm_cycles` falls 47 996 (-21.6 %), issued granules 15 872 (-29.7 %),
tail cycles 27 997 (-32.7 %), bank stalls 10 061 (-29.1 %) and raw waits 64 409 (-27.9 %).
The active-element count rises from 7 628 to 9 932 because the segmented instructions walk
their eight-element segments as active work; active elements per VFU busy cycle rises from
0.0325 to 0.0543, still far from the vector register's capacity (a 512-element SEW-32
register holds 64 such 8-element segments).  `reduce_cycles` stays 0 in both rows:
`sxrv_is_reduction` classifies only `XOP_RED_INT` / `XOP_RED_FP`, so `XOP_SEGRED` is
counted under `perm_cycles`; the 47 996-cycle drop in `perm_cycles` is the measured
removal of the old butterfly permutes, not a new reduction counter reading.

At HD 128, NKEY 24 the same path gives **194 129 cycles** against the 245 712 baseline
(-21.0 %), `dma_busy = 5940`, `mxu_busy = 16426`, `sfu = 538`, `rvv = 182 843`, and the
vector attribution is identical to the HD 8 segmented row (`9932 / 37632 / 164 / 57719`,
`0 / 174038`, `24468 / 166669`, `538`, `mxu_wait_rvv = 3798`): the head dimension adds
copy-engine and matrix work, while the per-chunk segmented Softmax work is unchanged.
The maximum errors are identical to the HD 128 baseline: P 1.384e-87 plain / 4.876e-26
causal, output 2.384e-07.  Logs: `attn_seg_nkey24.log`, `attn_seg_hd128_n24.log`.

At 128 keys (HD 8) the segmented path is **490 846 cycles** against the 862 809 baseline
(-43.1 %), with `dma_busy = 2880`, `mxu_busy = 82898`, `sfu = 3183`, `rvv = 474 571`
against 846 030 baseline VFU busy (-43.9 %), 128 panel commits, AXI `read=866 write=152`
with zero in the P/panel region, `rvv_active_elem=47788`, `rvv_issued_granules=160768`,
`rvv_masked_elem=996`, `rvv_tail_cycles=232057`, `reduce_cycles=0`,
`perm_cycles=438094`, `vrf_bank_stall=92845`, `viq_raw_stall=456711`,
`sfu_wait_cycles=3183`, `mxu_wait_rvv=20256`, and the same maximum errors as the 128-key
baseline (P 2.235e-08 / 1.201e-06, output 2.073e-05 / 3.936e-05).  Log:
`attn_seg_nkey128.log`.  The marginal cost falls from 48 019 cycles per chunk in the
24-to-128-key baseline to 23 378 cycles per chunk in the segmented path.

At the joint HD 128 × NKEY 2048 geometry (NQ 8, NDV 8, 17 408 panel commits) the segmented
path is **6 716 652 cycles** against the 12 997 495 baseline (-6 280 843, -48.3 %), with
`dma_busy = 506880` (unchanged), `mxu_busy = 1402866` (against 1 255 732, +11.7 % because
the value pass is re-formed from the transposed P and the same B1), `sfu = 51023` (against
84 340), `rvv = 5861611` (against 12 133 790, -51.7 %), 17 408 commits, AXI `read=152066
write=2072` with zero in the P/panel region, and the same maximum errors as the baseline
(P 1.384e-87 plain / 1.353e-19 causal, output 0 / 6.077e-09).  Attribution:
`rvv_active_elem=746668`, `rvv_issued_granules=2434048` (against 4 004 352, -39.2 %),
`rvv_masked_elem=16356`, `rvv_tail_cycles=3461897` (against 6 246 659, -44.6 %),
`reduce_cycles=0`, `perm_cycles=5312974` (against 11 226 522, -52.7 %),
`vrf_bank_stall=1371645`, `viq_raw_stall=5812071`, `sfu_wait_cycles=51023`,
`mxu_wait_rvv=324096` (against 176 640, +147 456).  The run took 3 481.7 s and passed
36 / 0 (`attn_seg_hd128_nkey2048.log`).  The per-chunk cost is 26 237 cycles against
50 771 in the baseline; the active-element rate is 746 668 / 5 861 611 = 0.1274 per VFU
busy cycle, still up from 0.0500 in the baseline but far below the 64 segments a full
512-element SEW-32 register could hold.  The permute share is still 90.6 % of VFU busy
time; the layout conversion is not separately counted.

### 21.67.4 Multiple value tiles

The bench previously fixed `NDV = 8` and used one resident output accumulator.  It now
takes a run-time `+NVT=` (default 1, range 1..4, `NDV = 8 * NVT`).  Each output value tile
owns accumulator id `t` (`0..NVT-1`), its own `0x200`-byte V source block and output block
and its own B1 descriptor per (chunk, tile); the score accumulator owns id `NVT`.
`setup_phase` zeroes every output accumulator, `run_chunk` rescales, reads back and writes
every tile in turn and runs one value pass per tile (refilling A1 from the same B1 because
a retired pass releases its panel pair), and `run_phase` normalises and flushes each tile
separately.  `NVT_MAX = 4` is the bench's four-MiB-memory-map and run-time bound; the 3-bit `acc_id`
has eight ids and one is the score accumulator, so 64 columns (eight value tiles plus the
score id) cannot be addressed without reworking the id layout.  The tile map's `NSLOT = 2`
only keeps two shadow accumulators resident at once; larger tile sets evict and reload
through the SRAM homes.

Measured at NKEY 24, HD 8 (plain and causal, 36 / 0 at each):

| NVT | NDV | cycles | panel commits | DMA busy | MXU busy | RVV busy | `perm_cycles` | granules | active | tail | bank stall | raw stall | AXI read / write | max P / output error |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 8 | 238 567 | 24 | 540 | 14 126 | 234 396 | 222 034 | 53 504 | 7 628 | 85 716 | 34 529 | 231 078 | 164 / 48 | 2.235e-08 / 2.073e-05 |
| 2 | 16 | 326 544 | 36 | 720 | 14 814 | 320 474 | 306 338 | 59 648 | 8 012 | 98 351 | 41 069 | 317 406 | 218 / 64 | 2.235e-08 / 2.073e-05 |
| 4 | 32 | 502 704 | 60 | 1 080 | 16 194 | 492 838 | 474 946 | 71 936 | 8 780 | 125 267 | 55 981 | 490 290 | 326 / 96 | 2.235e-08 / 2.073e-05 |

The extra cost per value tile is linear: NVT 1 to 2 adds 87 977 cycles for 12 extra panel
commits (7 331 cycles per commit), NVT 2 to 4 adds 176 160 for 24 commits (7 340 per
commit).  The P/panel region is still empty on AXI at every NVT (`read=0 write=0` within
the region in every row), every row checks the guard words 8..15 of each output row and
the region after the last tile, and the maximum errors match the single-tile reference.
The segmented and multi-tile paths also compose: `+NKEY=24 +SEG=1 +NVT=2` is 36 / 0 at
**256 991 cycles**, 36 panel commits, `rvv_active_elem=10316`,
`perm_cycles=240406`, `rvv_issued_granules=43776`, max errors 2.235e-08 / 2.073e-05
(`attn_seg_nvt2_n24.log`).  Logs: `attn_mvt_default.log`, `attn_mvt2_n24.log`,
`attn_mvt4_n24.log`.

At HD 128, NKEY 24 the NVT=2 path gives **333 738 cycles**, 216 panel commits,
`dma_busy = 6120`, `mxu_busy = 15708`, `sfu = 983`, `rvv = 320 474`, with the same vector
attribution as the NVT=2 HD 8 row (`8012 / 59648 / 164 / 98351`, `0 / 306338`,
`41069 / 317406`, `983`, `mxu_wait_rvv = 2070`), AXI `read=1838 write=64`, the same maximum
errors (P 1.384e-87 / 4.876e-26, output 2.384e-07) and 36 / 0 (`attn_mvt2_hd128_n24.log`).
The head dimension adds 7 194 cycles and 60 AXI reads to the HD 8 NVT=2 row, while the
per-chunk vector work is unchanged.

At the joint HD 128 × NKEY 2048 geometry (`+HD=128 +NKEY=2048 +NVT=2`) the bench passes
36 / 0 at **15 556 701 cycles**, 18 432 panel commits (17 408 for NVT=1 at the same
geometry), `dma_busy = 522240`, `mxu_busy = 1318658`, `sfu = 90528`, `rvv = 14598483`,
AXI `read=156674 write=2088` with zero in the P/panel region, per-query chunk-max spread
4 / 2563 / 5123, and the same maximum errors as the joint NVT=1 baseline
(P 1.384e-87 / 1.353e-19, output 0 / 6.077e-09).  Attribution: `rvv_active_elem=639500`,
`rvv_issued_granules=4269568`, `rvv_masked_elem=16356`, `rvv_tail_cycles=7031149`,
`reduce_cycles=0`, `perm_cycles=13579730`, `vrf_bank_stall=2988856`,
`viq_raw_stall=14613073`, `sfu_wait_cycles=90528`, `mxu_wait_rvv=176640`.  Against the
joint NVT=1 row the second value tile adds 2 559 206 cycles (19.7 %), 1 024 commits (four
per chunk), 2 464 693 VFU busy cycles of which 2 353 208 are `perm_cycles`, and 4 608 AXI
reads / 16 writes; the matrix unit rises by 62 926 and the SFU by 6 188, matching the extra
value pass per chunk.  The run took 7 572.8 s and logged
`attn_mvt2_hd128_nkey2048.log`.  The score accumulator owns id `NVT = 2`, so the score path
is unchanged; the second value tile still costs a full rescale/read/write and value pass
per chunk at this 256-chunk geometry.

### 21.67.5 The fence-removal pipeline probe

The bench serialises groups with explicit `do_fence()` / `wait_idle()` barriers.  One
candidate for pipelining is to drop the barriers between the dependent pure-vector causal
mask operations and rely on the VIQ's RAW dependency bitmap and renaming.  `+PIPE=1`
removes the four barriers around the causal-mask compare/masked-move pairs and still
passes 36 / 0, so the VIQ tracking is functionally sufficient there.  It does not improve
performance: 187 046 cycles against 186 935 with the barriers, `perm_cycles` unchanged at
174 038, `viq_raw_stall` 167 656 against 166 669, and SFU wait 620 against 538.  The
default therefore keeps those barriers.  No cross-chunk pipeline schedule was implemented:
the tile map's two shadow slots and the single score accumulator id still serialise the
chunk boundary, so the matrix/vector overlap reported in §21.54.3 and §21.61.2 remains the
measured busy-cycle overlap of the frame rather than a pipelined schedule for this mode.

### 21.67.6 Boundaries

* **Value-tile joint geometry is measured only for NVT=2, and value columns stop at 32.**
  The joint HD 128 × NKEY 2048 row above is NVT=2; NVT=4 at that geometry is not measured.
  The 64/128-column cases are outside `NVT_MAX = 4`; with `NSLOT = 2` more than two
  resident accumulators are evicted to and reloaded from their SRAM homes, and 64 columns
  needs eight value ids plus the score id, which exceeds the 3-bit `acc_id` field (eight
  ids).  The segmented and multi-tile paths are composed only at NKEY 24 HD 8; no long
  segmented + NVT=2 row is measured.
* **Segmented geometry is measured at 24 keys (HD 8 and HD 128), 128 keys (HD 8) and the
  joint HD 128 × NKEY 2048 geometry.**  The 512-key segmented row and a joint segmented +
  NVT=2 run are not in this section.  §21.68 adds split counters so layout gathers, slides,
  old-vd fetches, segmented reduce and broadcast no longer hide inside one `perm_cycles`
  aggregate.  The segmented format is SEW 32, LMUL 1, `vta = 1`,
  unmasked and whole 8-element segments only; other configurations fault in the unit.
* **`reduce_cycles` does not count the segmented op; the split counters do (§21.68).**
  `XOP_SEGRED` still classifies in the permute group, so `reduce_cycles = 0` and
  `perm_cycles` remains the inclusive engine-active total; `seg_reduce_cycles` and
  `seg_broadcast_cycles` now report the segmented work separately (2 208 / 3 744 at
  NKEY 24).
* **Active elements are not throughput.**  The segmented path does 0.0543 active elements
  per VFU busy cycle at 24 keys, 0.1007 at 128 keys and 0.1274 at the joint 2048-key
  geometry; a 512-element SEW-32 register still holds 64 segments, and this measurement
  does not claim VLEN utilisation as throughput.
* **No cross-chunk pipeline.**  Removing four explicit causal-mask barriers gave no gain
  and is disabled by default; overlapping the next chunk's matrix pass with the current
  segment reduction would need the tile-map/slot discipline changed, and is not done here.

## 21.68 Split permute, layout and segmented cycle counters

The §21.67 boundary listed one aggregate, `perm_cycles`, as the whole attribution of the
permute engine: segmented reduce/broadcast, layout gathers, slides and the old-value fetch
all incremented the same number, so a change to the layout conversion could not be told
from a change to the reduction. `sxrv_perm` now exports seven state-cycle counters beside
`perm_cycles` (reset only by `rst_ni`, suppressed in the cycles where `flush_i` is high):

| counter | engine state(s) charged |
|---|---|
| `seg_reduce_cycles` | segmented reduce sub-op (`XOP_SEGRED` / `F6_SEGMAXU`, `F6_SEGSUMF`) |
| `seg_broadcast_cycles` | segmented broadcast sub-op |
| `layout_gather_cycles` | gather/permute state of the layout conversion (`vrgather` class) |
| `layout_slide_cycles` | slide state (`vslideup`/`vslidedown`) |
| `old_vd_fetch_cycles` | old-destination VRF fetch inside the read states |
| `perm_source_wait` | cycles the engine waits for a VRF source operand |
| `perm_writeback_wait` | cycles the engine waits for a VRF write-back window |

The counters are state-cycle attribution, not a partition: `old_vd_fetch_cycles` and
`perm_source_wait` are subsets of the read states already charged to gather/slide/segmented
cycles, so their sum can exceed `perm_cycles`.  The port comments in `sxrv_perm.sv` record
that overlap; the bench (`verif/tb_sxrv_perm.sv`, now **40 / 0**, `make sim-perm`) checks
each counter advances in its own state, stays suppressed on flush, and that the
write-back-wait counter responds to an injected write window stall.

**Measured split attribution** (Attention, `NKEY=24`, `HD=8`, 36 / 0 at each):

| counter | baseline (`+SEG=0`) | query-major `+SEG=1` | log |
|---|---:|---:|---|
| total cycles | 238 567 | 186 935 | `attn_base_counters_n24.log`, `attn_seg_counters_n24.log` |
| `reduce_cycles` | 0 | 0 | |
| `perm_cycles` (inclusive) | 222 034 | 174 038 | |
| `seg_reduce_cycles` | 0 | 2 208 | |
| `seg_broadcast_cycles` | 0 | 3 744 | |
| `layout_gather_cycles` | 80 266 | 82 666 | |
| `layout_slide_cycles` | 123 316 | 54 644 | |
| `old_vd_fetch_cycles` | 53 250 | 39 938 | |
| `perm_source_wait` | 5 888 | 6 208 | |
| `perm_writeback_wait` | 0 | 0 | |
| `vrf_bank_stall` | 34 529 | 24 468 | |
| `viq_raw_stall` | 231 078 | 166 669 | |

The split confirms the §21.67 reading: the query-major segmented path removes 68 672 slide
cycles (`layout_slide` 123 316 -> 54 644) and adds 5 952 segmented cycles
(`seg_reduce + seg_broadcast`), for a net permute-engine change of 48 996 cycles; the
gather counter is 2 400 cycles higher (82 666 vs 80 266) rather than lower, so the
remaining layout gather work is now a separately observable target for the Tile Layout
Unit rather than being folded into the segmented result.  `make lint` is rc 0
(`lint_counters.log`); the segmented/unsegmented U-mode check and focused unit benches are
unchanged by the plumbing.

## 21.69 Vector address translation, masked translation and non-idempotent stores

Until this section the vector backend was an AXI master that used physical addresses:
the scalar core translated, the vector and indexed units did not, and the U-mode vector
recovery test in §21.66 recovered from a bus access error after the fact.  This section
attaches HBLSU and HOLSU to a shared translation fabric inside `sxrv_backend` and enables
the non-idempotent store rule that the HBLSU unit bench already checked.

### 21.69.1 The shared fabric

`sxrv_l2tlb` and `sxrv_ptw` are elaborated once in `sxrv_backend`, behind `XLAT_EN`
(default `0`, so standalone vector benches keep their physical behaviour and elaborate no
fabric).  The fabric has three request ports: port 0 is tied off for a future DMA
consumer, port 1 is the HBLSU `xlk_*` request (VA, ASID, direction), and port 2 is the
HOLSU request through a bridge adapter that reconstructs the full VA from HOLSU's 52-bit
VPN request and supplies direction/context.  `XLAT_EN = 1` also sets HOLSU `BYPASS = 0`
and connects the authority ports.  The SoC wires the authority from CVA6 overlay patch
0005: `xlat_en_i = auth_translate`, `xlat_priv_i = auth_data_priv`, `xlat_sum_i =
auth_sum`, `xlat_mxr_i = auth_mxr`, `xlat_satp_ppn_i = auth_satp_ppn`,
`xlat_asid_i = auth_asid[8:0]`, `xlat_mode_sv39_i = auth_translate`, and
`sfence_valid_i` from CVA6's global `sfence.vma` pulse.  Privilege/SUM/MXR/satp come from
the scalar core's effective data-access view (MPRV/MPP applied); the vector units supply
VA, ASID and load/store direction.  The permission packing is one convention at every
consumer: bit 0 = R, bit 1 = W, bit 2 = X; `sxrv_ptw` drives `rsp_perm_o = {X, W, R}`.

Two CVA6 overlay fixes were needed for the integration tests, both test-only:
`0012-tlb-mmode-multi-hit.patch` gates the iTLB one-hit assertion while translation is
off (`!s_st_enbl_i`, M-mode matching makes the ASID field don't-care so two legal
ASID-tagged entries can both match); `0013-translate-export-mmode-gate.patch` gates the
exported `sxrv_translate_o` with `ld_st_priv_lvl_csr_ex != M`, because the CSR file's
registered translation enable lags one cycle behind the privilege change into an M-mode
trap.  Both are applied by `soc-target`, and `scripts/apply_overlay.py --check` verifies
all 13 patches with `deps/cva6` untouched.

The backend AXI channels carry the PTW.  `PTW_RID` is all ones; AR is an arbiter with a
lock and PTW priority when selected, with per-source `arready`; the R channel filters on
RID so vector units never see a PTW beat, and the PTW selects its PTE word from the full
bus window at `pte_addr[5:3]`.  A `flush_i` hard-clears TLB entries, pending requests and
responses.  Any `sfence_valid_i` cancels an in-flight walk, stops new acceptance during
the fence, preserves selective/global entry rules, and converts waiting `pend[p]` ports
into load/store page-fault responses (13/15).  The backend also flushes the PTW on
`kill || sfence_valid_i`.

### 21.69.2 Masked-off elements and late translation faults

The HBLSU now defers `xlat_start` until the predicate/mask has been resolved (`mk_done`,
plus one defer cycle for a masked multi-pass restart), and translates only the
mask-selected `[first_i, last_i]` span through `xl_mask_base_c` / `xl_mask_last_c` /
`xl_mask_has_c`.  When the mask selects no element the translation is skipped entirely;
a masked store trims its beat span to `st_mask_first_c` / `st_mask_end_c`; a fault is
attributed to the first active element (`first_active_idx` / `first_active`), so an
unmapped page beyond the last selected element cannot raise a translation exception.
Unmasked/baseline traffic is unchanged.  A late translation fault (after some beats
were issued) sets `err_xlat_q` / `err_cause_q` / `err_tval_q` / `err_vstart_q`, stops new
AR/AW, waits for outstanding bursts to close, then completes cause 13/15; the existing
prestart/`xl_first_q` and `pass_floor_global_c` vstart behaviour is retained.

The focused HBLSU bench grew from 407 to **512 / 0** checks (`hblsu_run_m3.log`,
`make sim-hblsu-restart` 47 / 0 in `hblsu_restart_final1.log`): masked leading page no
fault, masked store trimming leading/trailing unmapped pages and physical bytes, selected
missing page load/store cause 13/15 with precise tval/vstart, empty mask skips
translation, and the LMUL2 masked second pass is empty and skipped.  Holsu translation
context, flush, superpage folding and cause/size propagation are unit-checked at
**133 / 0** (`holsu_run_m.log`), the peripheral bench at **66 / 0**
(`per_run_m.log`), and `make lint` rc 0 (`lint_final1.log`).

### 21.69.3 Non-idempotent stores in the backend and SoC

Backend and core expose `NONIDEM_BASE` / `NONIDEM_LIMIT` to HBLSU; the HBLSU predicate
tests the translated physical address when translation is on
(`st_aw_nonidem = addr_nonidem(xl_map_on ? xl_paddr : st_aw_vaddr)`), holds
`axi_awvalid_o` while a non-idempotent store has a B pending (`st_b_pend != 0`), and
latches `nonidem_out_q` on `aw_fire`; the untranslated candidate gate stays as before.
`sxrv_soc_mem` gained a device window (`DEV_BASE = 0x7000_0000`, `DEV_LIMIT =
0x7000_1000`): device writes do not store into the RAM array, and the model counts
`dev_beats_o` / `dev_bursts_o` (per port and aggregate).  `tb_sxrv_soc` defines the
window, passes `NONIDEM_BASE`/`NONIDEM_LIMIT` to `i_vec` and `i_mem`, and monitors
`i_vec.i_hblsu.aw_fire`, `st_aw_nonidem`, `st_b_pend` and `nonidem_out_q`
hierarchically.

### 21.69.4 The first-phase integration test

`verif/toolchain/soc/soc_xlate.S` is a U-mode program under M-mode trap control.  Its
Sv39 roots map a U code page and test result pages; two roots (`ASID 1` and `ASID 2`)
map the same VA `0x8002_0000` to different PAs (`0x8001_2000` / `0x8001_3000`); a
supervisor-only leaf covers VA `0x8002_8000` / `0x8002_9000`; two non-contiguous
destination page pairs cover the cross-page store; pages `0x8006_0000`/`0x8006_2000`/
`0x8006_3000` cover a masked load whose second page `0x8006_1000` is unmapped; page
`0x8006_4000` is remapped by the handler's leaf rewrite plus `sfence.vma`; and VA
`0x8006_8000` aliases the physical device window `0x7000_0000`.  The handler logs
`{cause, epc, tval, vstart}` per trap and returns to U-mode.  The testbench fills the
source pages at the physical addresses and checks results, trap log, authority and the
device counters.

| first-phase row | test | measured result |
|---|---|---|
| same VA, different ASID, different PA | U load A (ASID 1), switch root B (ASID 2) without sfence, load B, switch back to A, load A | A/B/A read `0xAAAA_...` / `0xBBBB_...` / `0xAAAA_...` from `0x8001_2000` / `0x8001_3000`; authority log `priv=UMUMUMUMUMU asid 1->2->1`, `sfence=2`, `satp_ppn=0x80070` |
| U-mode access to a supervisor page | U loads VA `0x8002_8000`, stores VA `0x8002_9000` | trap log `cause=13 epc=0x80000324 tval=0x80028000 vstart=0` and `cause=15 epc=0x80000334 tval=0x80029000 vstart=0`; faulting store left `0x1122_3344_5566_7788` untouched |
| cross-page vector load/store | 16×e64 load from VA `0x8004_0FC0` mapped to `0x8004_0000`/`0x8004_8000`; store to VA `0x8004_2FC0` mapped to `0x8005_0000`/`0x8005_8000` | both destination physical pages hold `0xC000_...` elements 0..7 at `+0xFC0` and 8..15 at tail page; page head/pre-beat/tail sentinels untouched |
| mid-vector page-fault recovery | the aligned unmapped-tail recovery in `soc-urecov` (§21.66) plus `soc-xlate`'s mapped cross-page and masked-tail checks | `soc-urecov` 31 / 0: vector fault `id=3 tval=81000000`, `priv=USUSUSU translate_cycles=4917 sfence=3`, pre-start + body recovery checked.  `soc-xlate` records no third trap (only the two supervisor faults). |
| masked-off elements must not fault | 16×e64 masked load from VA `0x8006_0FC0` with `vmsleu.vx` selecting values 0..7; page `0x8006_1000` unmapped | no translation exception; output elements 0..7 = `0xD000_...` + index, masked ones = agnostic all-ones; trap log entry 2 is cause 0 |
| `sfence.vma` invalidates old translation | handler rewrites leaf of VA `0x8006_4000` (`PA 0x8006_4000 -> 0x8006_5000`) and executes `sfence.vma`; U re-reads via vector and scalar | vector reads OLD before / NEW after (`0x0A00+e` / `0x0B00+e`); scalar witness at `+0x100` also OLD then NEW |
| prestart does not duplicate device side effects | U 256-element e64 translated device store to VA `0x8006_8000` with `vstart=8` (alias of `0x7000_0000`); 8 elements per 512-bit beat, four lanes | device model counted `dev_wr_beats=31`, `dev_wr_bursts=4` (first lane beat 0 wholly below vstart trimmed), HBLSU classified all four bursts by translated PA (`nonidem_aw=4`), `nonidem_out` active 39 cycles, `pend_bad=0`, `while_out=0` |

`make soc-xlate` passes **37 / 0** (`soc_xlate_final1.log`): kernel completion
`0x584C4154455F4F4B`, no unexpected trap (`FAIL_ADDR = 0`), exactly two trap entries
(cause 13/15 supervisor pages, epcs in U text, tvals equal to the source addresses,
vstart 0, entry 2 cause 0), all data checks, the authority summary, and the four
device/non-idempotent checks.  Other
SoC kernels were re-run on the same `soc-build` after the translation changes:
`soc-sim` 25 / 0, `soc-stream` 11 / 0, `soc-satp` 11 / 0, `soc-smode` 13 / 0,
`soc-urecov` 31 / 0 (4132-word golden; authority `priv=USUSUSU`,
`translate_cycles=4917`, `sfence=3`, `satp_ppn=0x80000c`), `soc-order` 18 / 0
(unmapped scalar page 4 stays a fault while mapped pages 2/3/5 let the vector path
translate; trap_cycle 4959, no younger vector retire or beat before the trap),
`soc-trap` 21 / 0, `soc-irq` 41 / 0, `soc-ctx` 12 / 0, `soc-vs` 12 / 0,
`soc-dual` 12 / 0, `soc-pipe` 11 / 0, `soc-chain` 9 / 0, `soc-indep` 9 / 0,
`soc-gather` 11 / 0, `soc-len` 9 / 0, `soc-ulen` 11 / 0.  `soc_order.S` and
`soc_order_store.S` gained identity leaves for pages 2/3/5 (page 4 stays unmapped) and
their goldens were regenerated; `soc_stream.S` -DSMODE and `soc_urecov.S` goldens were
regenerated for the mapped-leaf changes.  `make soc-build` rc 0 (`soc_build_clean1.log`).

### 21.69.5 DMA and Matrix virtual-address policy (defined separately)

The DMA descriptor address (`dma.2d`/matrix-stream descriptor and its row bases) and the
matrix unit's operand/destination addresses remain **physical** path addresses.  They are
not attached to the scalar/vector translation fabric and do not consume `satp`/ASID/
`sfence.vma`; the fabric's port 0 is explicitly tied off, and the DMA and matrix AXI
masters bypass the TLB.  The policy is therefore: HBLSU loads/stores and HOLSU indexed
transfers translate through the shared `sxrv_l2tlb`/`sxrv_ptw` under the scalar core's
effective data privilege; DMA/Matrix traffic is issued with physical addresses chosen by
software (identity-mapped buffers or explicit physical placement), and a future
virtually-addressed DMA or matrix stream will need its own context register/port,
which is the reason port 0 exists.  This is a defined policy, not an accidental
omission: the translation diagram's four consumers are satisfied as scalar LSU (CVA6's
own DTLB), HBLSU and HOLSU (shared L2 TLB/PTW), and DMA/Matrix (explicit physical
context, tied off).

### 21.69.6 Boundaries

* **CVA6's `sfence.vma` is a global pulse**, not selective, so any fence clears all
  entries in `sxrv_l2tlb` (coarser than the ISA, never wrong); the ASID isolation test
  therefore switches roots without a fence and relies on the ASID tag match, not on
  selective fence behaviour.
* **ASID width**: CVA6 exports a 16-bit ASID, the shared TLB/HOLSU take the low 9 bits
  (`xlat_asid_i = auth_asid[8:0]`).  Two distinct 16-bit ASIDs that share the low 9 bits
  would alias; the bench uses ASID 1 and 2.
* **Privilege changes and M-mode**: the one-cycle lag in the registered translation
  enable is masked by overlay patch 0013; without it the export can be 1 for the first
  M-mode cycle.  The patch is a CSR-export gate, not a vector-memory change.
* **Superpages, MPRV, SUM/MXR** are wired through the context; only the four root/leaf
  shapes above are exercised at SoC level.  The 512-key/long Linux context switch is
  covered by `soc-ctx`/`soc-stream`/`soc-urecov` in their existing shapes, not by a real
  Linux kernel.
* **Device side effects**: the SoC device model counts AW bursts and W beats and
  refuses RAM storage for the device window; it is not a model of a real peripheral's
  non-idempotent state.  The HBLSU serialization check is hierarchical (`pend_bad=0`,
  `while_out=0`) on the same cycles where `nonidem_aw=4`.
* **No target-level timing/power** is claimed for the translation fabric; it is
  elaborated and verified functionally, and the standalone benches elaborate it only
  under `XLAT_EN`.

## 21.70 Tile Layout Unit: optional fixed `vmread` layouts

The VMRB bridge now has an optional fixed layout conversion on `vmread.v`.  Instruction bits
`[22:21]` (inside the existing custom-1 word, zero in the previous encoding) select the mode;
the accumulator id, half selector and destination register keep their positions, so a zero
layout field is bit-identical to the native operation and ordinary matrix traffic pays no
new cost.  Values:

| mode | field | operation | legality |
|---|---|---|---|
| native | 0 | existing half-tile row-major fill, zero-padded reduced geometry | all geometries |
| 8 x 8 transpose | 1 | transpose every 8 x 8 block of the selected 16 x 32 half-tile in place | selected half divisible into 8 x 8 blocks (die 32 x 32 geometry) |
| query-major pack | 2 | read the full 8 x 8 tile (both halves) and pack element `8q+k = C[k][q]` | 8 x 8 tile geometry, `half = 0` |
| reserved | 3 | illegal instruction (cause 2) | — |

The non-zero field is illegal on `vmwrite`, `vmzero` and `vmflush`; a geometry that cannot
hold the requested layout is also a unit-level cause 2 fault with the instruction word as
tval.  The implementation is static wiring in the bridge's fill stage: `layout_src()` maps
the output linear word index to the staging-buffer source word (identity native, blocked
transpose for mode 1, `c*RN+r` for mode 2), and the staging buffer is sized to the full tile
only at the 8 x 8 geometry.  The query-major read raises the row-read limit from the half
tile to all `RM` rows, fills 64 words into one destination register (one 8-window transfer
instead of two half-tile transfers) and zero-pads the rest of the reduced register exactly
as native does.  There is no generic `vrgather` or `vslide` in the path.

`verif/tb_sxrv_vmrb.sv` adds B1b at the 32 x 32 geometry: half-0 and half-1 8 x 8 block
transposes are checked word-for-word (and select the correct rows) with the same 16 row
reads and 8 fill windows as native, `142 / 0`.  `verif/tb_sxrv_mxu.sv` adds the six
legality cases (reserved mode, transpose pack at the 4 x 4 geometry, query-major with the
wrong half, layout bits on the three non-read bridge forms) and passes `7 988 / 0`.
`make enc-manifest` reports 613 standard entries, 39 SX custom entries, 0 intersections;
`make sim-enc-manifest` passes `670 / 0`.  `make sim-mx` re-runs the bridge, tilemap, MXU
and 32 x 32 benches (`142 / 0` for vmrb, `7 988 / 0` for mxu).  `make lint` is rc 0.

### 21.70.1 Attention Softmax with query-major pack

`verif/tb_sxrv_mx_attn.sv` gains `+LAY=0/1` (default 1 with `+SEG=1`).  At `+SEG=1 +LAY=1`
the score read is one `vmread.v` layout-2 instruction into a single query-major register;
the two half reads, the `vslideup` that joined them and the `vrgather` that transposed the
key-major tile are removed, and the causal mask is built directly in the query-major index
layout (element `8q+k` has key `k` and query `q`) before the same segmented Softmax and
the value pass.  `+LAY=0` keeps the old path and reproduces the previous numbers exactly
(186 935 cycles at NKEY 24, 490 846 at NKEY 128), which isolates the layout change.

Measured (plain + causal phases together, 36 / 0 at each):

| NKEY | path | cycles | `perm_cycles` | `layout_gather_cycles` | `layout_slide_cycles` | `seg_reduce` / `seg_broadcast` | bridge bytes | max P / output error |
|---:|---|---:|---:|---:|---:|---:|---:|---|
| 24 | `+SEG=1 +LAY=0` | 186 935 | 174 038 | 82 666 | 54 644 | 2 208 / 3 744 | 50 176 | 2.235e-08 / 2.073e-05 |
| 24 | `+SEG=1 +LAY=1` | 159 685 | 146 942 | 68 446 | 41 768 | 2 208 / 3 744 | 37 888 | 2.235e-08 / 2.073e-05 |
| 128 | `+SEG=1 +LAY=0` | 490 846 | 438 094 | 209 234 | 166 236 | 11 776 / 19 968 | 269 824 | 2.235e-08 / 2.073e-05 |
| 128 | `+SEG=1 +LAY=1` | 342 627 | 291 918 | 131 730 | 97 564 | 11 776 / 19 968 | 204 288 | 2.235e-08 / 2.073e-05 |

At NKEY 24 the layout pack removes 27 250 cycles (-14.6 %), 27 096 `perm_cycles` (-15.6 %),
14 220 gather cycles (-17.2 %), 12 876 slide cycles (-23.6 %) and 12 288 bridge bytes
(-24.5 %); the segmented reduce/broadcast attribution is unchanged.  At NKEY 128 it removes
148 219 cycles (-30.2 %), 146 176 `perm_cycles` (-33.4 %), 77 504 gather cycles (-37.0 %),
68 672 slide cycles (-41.3 %) and 65 536 bridge bytes (-24.3 %).  The remaining transpose
of P back to key-major for the A1 panel is still a `vrgather` on the VRF-to-panel path and
remains visible in `layout_gather_cycles`; a panel-side fixed transpose would be a separate
layout mode and is not claimed here.  Both rows report the same maximum errors as the
baseline and the same segmented counters, so the savings are layout work, not arithmetic.
Logs: `attn_lay0b_n24.log`, `attn_lay1b_n24.log`, `attn_lay0_n128.log`,
`attn_lay1_n128.log`.

## 21.71 VIQ selection pipeline: W1 ready registration, grouped local oldest and D0 dispatch

Section 21.44 replaced the quadratic group scan with dependency bitmaps, but ready selection and
the dispatch output were still one combinational cone from the live queue state.  The queue now
groups entries in blocks of `GROUP = 4` (`NGRP = DEPTH/GROUP`; four groups at `DEPTH = 16`) and
puts two register boundaries in the wakeup/selection loop:

* **W0 --- dependency bitmap.**  Completion/chain wakeups update the registered wait bitmap and
  the next-wait bitmap (`wait_next_c`).  Eligibility is evaluated against the *next* bitmap and
  the structural rules (fence/barrier, store/DMA head-only, memory issue order, matrix
  accumulator order, mask/mxstream hold) in one combinational pass.
* **W1 --- ready registration.**  Per-entry `ready_q` captures that eligibility at the edge.  A
  wakeup therefore becomes visible to selection in the following cycle, and no completion or
  chain path reaches dispatch combinationally.
* **S0 --- local oldest per group.**  Each group of `GROUP = 4` entries picks the oldest ready
  entry from registered `ready_q` for port 0 (`grp_*`) and the oldest ready entry in a different
  function unit for port 1 (`grp1_*`).  Keeping the second local winner lets two ready operations
  sitting in the same four-entry group occupy both ports.  S0 excludes only entries already
  reserved by the registered D0 state (`d0_reserved_c`); it does not depend on the current-cycle
  S1 result.  The winners, their ages and their WAR flags are captured in the `s0_*_q` register
  at the edge, which is the S0/S1 boundary.
* **S1 --- global select.**  S1 reads the registered local winners (`s0_*_q`) and first
  revalidates each candidate: it must still hold `ready_q`, `ent.valid`, not be completed,
  dispatched or reserved by registered D0.  A candidate that entered D0 at the preceding edge
  is therefore dropped, and the registered second local winner stands in for its group.  S1 then
  picks port 0 (oldest group winner avoiding the function unit of a held port-1 request) and
  port 1 (oldest group winner in a different function unit, excluding a held port-0 function
  unit, the port-0 winner, and a writeback-WAR-blocked entry).  It compares the ages and WAR
  flags captured with the S0 snapshot, which are still valid in S1: relative age order is
  invariant as the head retires, and WAR blocks only clear as older memory operations retire.
  S1 builds `sel_new_req` from the winning entries.
* **D0 --- dispatch register.**  `d0_valid_q`, `d0_idx_q` and `d0_req_q` are registers; the
  unit-facing `disp_valid_o`, `disp_req_o` and `disp_fire_o` come from them.  Cancel is computed
  in its own combinational block from the entry state, `held`/`can` separately, so a cancelled
  D0 slot cannot feed back into its own selection; flush/kill clears W1, S0 and D0.

S0 and S1 now have an independent register boundary: `ready_q` (W1) feeds S0, `s0_*_q` is the
registered S0 result, S1 is combinational between `s0_*_q` and `d0_req_q`, and `d0_*_q` is the
D0 output.  There is no S1-to-S0 combinational path (the earlier version fed S0/D0 current-cycle
state back into S0 and pushed the generic path to 307 levels); the only same-edge overlap is a
candidate chosen into D0 while S0 had also captured it, resolved by S1 revalidation and the
second local winner.  No superscalar wakeup bypass is added in this pass.  The extra dispatch
stage costs the short-vector program 20 cycles (below); the attention baseline is measured in
the same bench below.

### 21.71.1 Verification and measured latency

`tb_sxrv_viq` is **27 / 0** after changing its expectations from same-cycle dispatch to an explicit
budget: a completion releases the consumer through W1, S0, S1 and D0 within **4 cycles** (the bench
waits for the offer and then the dispatched bit), and a chainable consumer reaches the unit within
**6 cycles** without the producer completing.  `tb_sxrv_sequencer` is **354 checks, 0 errors,
3 331 cycles** on the current RTL; the same bench with the previous VIQ (`ebeb323` selection,
`/tmp/opencode/viq_ebeb323.sv`, all other RTL and the bench unchanged) is **354 / 0, 3 311
cycles**, so the independent S0 register boundary costs **+20 cycles (+0.60 %)** on the
short-vector suite.  Its T3 dual-issue case waits for the D0 registers to fill and still sees a
dual-dispatch cycle, and T6 checks the chain's dispatch-time spacing against the HBLSU latency.
The T3 wait budget is 5 cycles in the current bench, which matches the extra registered S0
stage.  `make lint` is rc 0.

### 21.71.2 Generic mapping of the selection slice

`python3 ppa/flows/rename_group_generic.py` re-measured the host generic mapping after the
pipeline change (same read_slang/techmap/ltp flow as §21.44.3; logs
`ppa/logs/rename_group_viq_ready_wrap_d4.log`, `..._d16.log`, `..._d16_p192.log`; table
`ppa/results/rename_group_generic.csv`):

| slice | pre-VIQ cells / FFs / levels | first pipeline (shared S0/S1) | final (independent S0 boundary) |
|---|---:|---:|---:|
| `viq_ready_wrap_d4` | 40 649 / 3 221 / 102 | 51 412 / 4 535 / 143 | 51 530 / 4 543 / **98** |
| `viq_ready_wrap_d16` | 173 122 / 12 825 / 174 | 185 577 / 14 157 / 266 | 186 608 / 14 229 / **198** |
| `viq_ready_wrap_d16_p192` | 306 914 / 16 921 / 174 | 319 369 / 18 253 / 266 | 320 400 / 18 325 / **198** |

The RAT rows are unchanged (`sxrv_rat` 95 494 / 704 / 110).  An intermediate S0-registered
version that still let current-cycle D0/S1 state feed S0 reached **307 levels** at D16 (logging
in `/tmp/opencode/rename_group_s0reg.log`); removing that combinational feedback alone took it to
229, and also registering the S0 candidate ages and WAR flags took it to the **198** listed here
(logs `ppa/logs/rename_group_viq_ready_wrap_d4.log`, `..._d16.log`, `..._d16_p192.log`; table
`ppa/results/rename_group_generic.csv`).  The D4 wrapper is now 4 levels below the pre-VIQ
baseline; D16 recovered 68 of the 92 levels it rose above the 174-level baseline and remains
24 levels above it.  The critical path at D16 runs from `mxstream_status_i` through `mx_ready_c`,
`d0_cancel_c` and `disp_valid_o`/`disp_fire_o` into the cross-port function-unit exclusion and
the selected-request payload at `d0_req_q`.  It no longer includes the old S1-to-S0 feedback nor
a head-to-age rescan in S1.  This is a structural host-mapping number, not a frequency claim (no
target Liberty/SDC exists here).

### 21.71.3 Measured program impact

Both program measurements now use the same bench and the same fixed lane RTL (`sxrv_lane`
drain/SFU port gating), with only `sxrv_viq.sv` swapped between `ebeb323` and the current RTL:

* **Short vectors.**  `tb_sxrv_sequencer` is **354 / 0, 3 331 cycles** on the current RTL against
  **354 / 0, 3 311 cycles** with the previous VIQ, **+20 cycles (+0.60 %)**.  This includes the
  T3/T6 dispatch checks above and is the same-bench before/after baseline that the earlier
  3 309-cycle entry lacked.
* **Attention, small 16/8 map, NKEY 24, HD 8, NQ 8, NVT 8 (NDV 64, plain + causal).**  The
  previous-VIQ binary runs **36 / 0, 855 530 cycles** with `mxu_busy=19 914`,
  `bridge_bytes=229 376`, `commits=108`, `publish=140 evict=92 recall=8 alloc_stall=92`; the
  current RTL runs **36 / 0, 856 126 cycles** with the same `mxu_busy`, bridge bytes, commits
  and tile-map counters.  The delta is **+596 cycles (+0.070 %)**, and the unchanged MXU busy
  count and identical engine/transition counts (`rvv_active_elem=10 316`,
  `rvv_issued_granules=96 512`, `rvv_masked_elem=164`, `rvv_tail_cycles=174 265`) show it is
  dispatch timing, not matrix work.  The vector-side attribution moves slightly with the extra
  dispatch stage: `viq_raw_stall` 835 976 -> 836 296, `layout_gather_cycles` 438 106 -> 438 170,
  `layout_slide_cycles` 355 604 -> 355 652, `perm_source_wait` 16 640 -> 16 752, `sfu_wait_cycles`
  1 025 -> 1 009, `mxu_wait_rvv` 2 064 -> 2 058.  Both logs are the same bench shape:
  `attn_baseline_oldviq_small_nvt8.log` and `attn_final_small_nvt8.log`.
* The earlier `NVT=2` comparison against `0234aaa` in this section was made with the
  pre-batching bench and without the fixed lane; it is superseded by the same-bench NVT8
  baseline above.

Accumulator logical/physical decoupling, NDV64/NDV128 and the tile-map spill/batching measurements
are in [`16`](16-nonlinear-and-matrix.md) §16.26.  Current validation logs:
`viq_final.log`, `seq_oldviq_bench_build.log`, `seq_oldviq_bench_run.log`, `seq_final_build.log`,
`seq_final_run.log`, `attn_baseline_oldviq_small_nvt8.log`, `attn_final_small_nvt8.log`,
`attn_final_full_nvt16.log`, `attn_final_small_nvt16.log`, `rename_group_s0reg2.log`.
