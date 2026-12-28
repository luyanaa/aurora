# 20 — The integer add and subtract, and the four widths

*Milestone I1: the partitioned add, subtract and logic in the lane, the adder's flags,
and the `.vx`/`.vi` forms of the whole integer group.*

## 20.1 What this milestone is

The previous milestone gave the integer datapath a geometry - one 64-bit granule, four
element widths, a policy that decides which elements are computed - and four leaves that
nothing in the machine used yet. This milestone puts the arithmetic into the lane and
proves it at all four widths.

What is in the lane now:

| operation | form | where it happens |
| --- | --- | --- |
| `vadd`, `vsub`, `vrsub` | `.vv`, `.vx`, `.vi` | the adder inside the ALU leaf |
| `vand`, `vor`, `vxor`, `vmv` | `.vv`, `.vx`, `.vi` | one granule-wide gate |
| `vmin`, `vminu`, `vmax`, `vmaxu` | `.vv` | the adder's comparison and a select |

What is *not* in the lane yet: the compare-to-mask group, the carry group, the
fixed-point group, the multiply and the divide. Their leaves are either ready
(the shifter, the policy) or not written yet (`sxrv_int_fixed.sv`, `sxrv_int_mul.sv`,
`sxrv_int_div.sv`).

## 20.2 The ALU is a composition, not a structure

The integer datapath has three structures of its own - the adder, the shifter and the
multiplier - and each carries an internal choice: the adder has three candidate
structures (per-element, guard-bit, wide), the shifter a partitioning choice, the
multiplier a width choice. A choice needs a leaf that can be measured on its own, so each
structure is a leaf of its own.

The *selection* between them is not a structure: it is a function of the operation, and
the operation is known when the instruction is decoded. Putting that selection in the
lane would put a mux and a decode in the lane, and the lane's job is the policy - which
elements are computed, which are preserved, which are written. So the lane instantiates
one leaf, `sxrv_int_alu`, and that leaf instantiates the structures it needs.

The adder is therefore *inside* the ALU leaf, with `parameter ADDER_MODE` selecting the
structure (0 = A0 per-element, 1 = A1 guard72, 2 = A2 wide80; the default is 1). The
lane's instantiation did not change at all - same ports, same signals, same cycles - and
the machine's behaviour is bit-identical to before this milestone, which is why the lane
and core benches needed no semantic change to stay green.

There is a precedent for a sink inside a leaf in this design: `sxrv_lane.sv` folds the
group-start flag it has no use for into `unused_grp` rather than leaving a port open.
The same treatment is used here for the flags that have no consumer yet (§20.6).

## 20.3 The operand order is the thing that is easy to get wrong

RVV's order is `vs2 op vs1`, with one exception: `vrsub` computes `vs1 - vs2`. A single
subtraction therefore serves both `vsub` and `vrsub`, and the only thing that
distinguishes them is which way round the operands enter the adder. The ALU swaps them
for `vrsub` and sets the adder's `op_i`, and the difference is silent: an implementation
that forgets the swap turns `vrsub` into `vsub`, which is a wrong answer and not a fault.

The other rule is that elements are independent. A carry out of element *k* is reported
in flag *k* and must not enter element *k+1*; a comparison in element *k* must not see
element *k+1*. That is the property the adder's three structures exist to provide, and
it is the property the four-width bench checks.

The shift amount is masked to `log2(SEW)` bits, as the specification requires: `vsll.vv`
with an amount of 64 at SEW 64 shifts by zero, because 64 masked to six bits is zero. The
amount comes from the corresponding element of `vs1`, not one amount for the granule.

## 20.4 min and max are the adder's comparison

The adder already produces a per-element "less" flag, signed and unsigned. `vmin` and
`vmax` are therefore a mux on that flag, and the ALU's own comparators - which were a
second copy of hardware the adder had already built - are gone.

The first implementation extracted the elements and put them back:

```
av = (a_i >> (k * width)) & mask;
bv = (b_i >> (k * width)) & mask;
```

That is a barrel shifter per element slot, over a 64-bit granule, for a comparison that
only needs one bit per element. The width is a runtime value, so the shift is a runtime
shift. Replacing the extraction with a mask - the adder's per-element flag expanded to
the element's width at a *constant* position, which is a wire and not a shifter - made the
generic leaf 16 % smaller:

| the generic ALU leaf | cells per granule | logic levels |
| --- | --- | --- |
| extract-and-replace | 55 056 | 104 |
| mask-and-select | 46 363 | 104 |

This is the round's one structural saving, and it came from an implementation choice that
looked free. It is the kind of cost that a functional test cannot see: the bench passed
before and after, with the same 657 checks.

## 20.5 The bitwise group is granule-wide

`vand`, `vor`, `vxor` and the move are one 64-bit gate each, at every width. A bit of an
element is a bit of the granule, and no bitwise operation moves a bit from one element to
another, so one 64-bit gate *is* the partitioned operation at every width. The group needs
no width case at all, which is why it is the cheapest part of the leaf.

The multiply is *not* element-local in that sense, and the difference is worth stating
because the same argument that makes the bitwise group granule-wide would make the
multiplier granule-wide too, and would be wrong: a 64-bit product's bits above the low
half of an element carry into the next element, so the low half of an element's product
is not the low half of the granule's product. The multiplier stays per element, and it
moves out to `sxrv_int_mul.sv` in I4.

## 20.6 The flags, and the sink they land in

The adder produces six per-element flags: `carry`, `borrow`, `overflow`, `equal`,
`less_signed`, `less_unsigned`. Two of them are live in this milestone - the two "less"
flags feed min and max. The other four belong to the groups that have not been built:
the carry and the borrow to the carry group (`vadc`, `vsbc`), the overflow to the
saturating group, the equality to the compare-to-mask group.

They are computed, and they are folded into a documented sink inside the ALU leaf rather
than left as open ports. That is a deliberate choice: the flags are the interface to the
next three milestones, and the sink is where they are picked up. It also means the port
list of the leaf stays honest - a flag that is computed and discarded is still better
than a port that the machine has to tie off.

## 20.7 The area

Measured by `ppa/flows/int_alu_area.py` (yosys, generic gates, one 64-bit granule; the
lane has one ALU instance on its 64-bit granule datapath):

| leaf | SEW 8 | SEW 16 | SEW 32 | SEW 64 |
| --- | --- | --- | --- | --- |
| the adder, A0 per-element | 1163 (18) | 1203 (23) | 1233 (28) | 1253 (34) |
| the adder, A1 guard72 | 1246 (28) | 1247 (30) | 1250 (32) | 1253 (34) |
| the adder, A2 wide80 | 1163 (18) | 1203 (23) | 1233 (28) | 1253 (34) |
| the ALU leaf (composite) | 4725 (36) | 6552 (39) | 9926 (41) | 16369 (51) |

(parentheses: logic levels)

The generic leaf, which is the one the lane instantiates - all four widths and the
selection between them:

| the generic ALU leaf | cells per granule | logic levels | cells per lane | cells per 8-lane machine |
| --- | --- | --- | --- | --- |
| A0 per-element | 41 109 | 75 | 41 109 | 328 872 |
| A1 guard72 (the default) | 46 363 | 104 | 46 363 | 370 904 |
| A2 wide80 | 41 109 | 75 | 41 109 | 328 872 |

The per-lane column is the per-granule count itself: the lane instantiates one
`sxrv_int_alu` on a 64-bit granule datapath and walks its granules one per cycle, not 32
ALU instances. The earlier table multiplied by 32 and is corrected in report 21 §21.7;
these numbers are the pre-I2 measurement, kept as the record of this milestone.

Three things follow from these numbers, and none of them is a decision:

- **A2 is still not a structure.** Its upper bits are constant zero, so it synthesises
  to A0 cell for cell - now exactly, in the composite leaf as well as in the standalone
  adder. The "80-bit per element" candidate does not exist as a hardware option.
- **A1 costs 13 % more cells and 39 % more levels than A0.** The guard-bit expanded
  adder buys the independence of the elements with the extraction muxing, and at a
  runtime width that muxing is not free. A1 stays the default for its structural
  reasons, and the number is recorded as what it is.
- **The generic leaf is dominated by the four copies of the shift and multiply paths**,
  which the ALU still holds in four width-specific versions. I2 replaces the shift path
  with the partitioned shifter and I4 moves the multiply into its own leaf; the generic
  number has to be re-measured after both, and it will fall.

One measurement is *not* in the table and should be: the adder extracts its elements
with a runtime shift, so the generic adder pays for a barrel shifter per element slot.
The fix - building the expanded word at constant positions, one case per width, which is
wiring rather than a shifter - is known and is not in this milestone, because the
adder's area will be re-measured anyway when the shift and multiply leaves move out of
the ALU and the leaf's cost balance changes.

## 20.8 The verification

| check | what it proves |
| --- | --- |
| `verif/formal/fv_int_adder.sv` | the three adder structures agree **and** all three equal a reference written from the specification - the result and all six flags - for every input, every width, both operations and any carry-in |
| `verif/formal/fv_int_alu.sv` | the ALU equals an independent per-element reference for all fourteen functions, both signednesses and all four widths |
| `verif/tb_sxrv_lane.sv` (L23) | the integer group at SEW 8, 16, 32 and 64, every element of every granule |
| `verif/tb_sxrv_int_alu.sv` | 657 checks over 65 771 vectors |

The adder's proof is the one that changed in substance. It used to show that the three
structures agree with each other. That is not enough: three structures that agree can all
three be wrong in the same way, and "they agree" only becomes "they are right" when there
is a reference they are all compared against. The reference is now written from the
specification - one element at a time, the operands masked to the element width, the
carry-in applied to the lowest element only.

The first version of that reference was wrong, and the way it was wrong is worth
recording. It computed a subtract as `a - (b + cin)` and derived the borrow from that
comparison, while the adder computes the two's-complement form `a + ~b + 1 - cin` and
takes the borrow as the complement of the carry. The two agree on the *result* and
disagree on every flag, which is why the proof failed on the flags first. The bench's
model - which had passed two exhaustive 8-bit sweeps - was the correct one, and the
harness now uses the same convention.

The lane bench grew from 83 to 139 checks. The new block drives `epg_shift` directly -
the geometry is a runtime input, so the same datapath can be exercised at all four
widths without the machine's `vtype` machinery - and checks every element of every
granule: an add whose lowest element wraps (the carry must not cross into the next
element), a subtract, `vrsub.vx` with a scalar, `vadd.vi` with the sign-extended
immediate, the bitwise group against the width's own mask, and the four min/max forms
with operands that straddle the sign bit so that a wrong signedness cannot pass.

Two of the expectations in that block were wrong as written, and both were corrected
rather than weakened: min and max are commutative, so the expected value is the same in
every element of the granule, and the AND of an all-ones element with 1 is parity
dependent rather than always zero.

## 20.9 The boundaries

- **SEW 8 is still `vill`; SEW 16 is legal, and the group runs at it.** The resolver now
  accepts SEW 64, 32 and 16, so a narrow vtype is no longer refused outright, and the
  datapath is partitioned at all four widths - the lane bench proves it - so an add or a
  subtract issued at SEW 16 computes at SEW 16 rather than faulting. What is *not* finished
  at that width is the machinery around the datapath: the mask unit reads the element
  width with a single bit, so it knows SEW 64 and SEW 32 and not SEW 16, and the LSU still
  decodes only 32- and 64-bit transfers. **Post-merge (FP8 conversion pass):** SEW 8 is now
  legal too, and the HBLSU and the mask unit are generalised to 8/16/32/64-bit transfers;
  the LSU-width boundary above is historical, not current.
- **The mask operand is wired into the policy (P0).** `vm = 0` integer arithmetic now
  takes the packed v0 mask through the VFU and policy, applying `vma` to active masked-off
  elements and `vta` to the tail; masked floating-point is refused precisely. See report
  21 §21.12.
- **The compare-to-mask and carry groups are not implemented.** The adder's flags are
  ready for them - `equal` for `vmseq`/`vmne`, the signedness flags for `vmslt`, and the
  carry and borrow for `vadc`/`vsbc` - but the mask destination and the carry operand
  have no path yet.
- **The shift group is still per width inside the ALU**, with four copies of the shift
  path. The partitioned shifter exists as a leaf (`sxrv_int_shift.sv`, with the guard,
  the sticky and the retained LSB that the fixed-point group needs) and is not in the
  lane.
- **The multiply is still in the ALU**, in the same four copies. I4 moves it out.
- **The floating-point path keeps its own strobe.** The integer path is the policy's;
  the FP path is not, and the difference is a difference of shape rather than of
  correctness.
- **The lane bench's four-width block is a lane-level result.** The machine cannot yet
  issue a narrow-width vector operation, so the block drives the geometry directly.

## 20.10 The milestone table

| milestone | what it adds | state |
| --- | --- | --- |
| I0 | the geometry, the element policy and the leaves | done |
| I1 | the partitioned add/sub/logic in the lane, the adder's flags, min/max, and the `.vx`/`.vi` forms of the whole group | **done** |
| I2 | the shift, the compare-to-mask group, the mask destination | next |
| I3 | the fixed-point group: `vxrm`, `vxsat`, the rounding modes and the saturating forms | |
| I4 | the partitioned multiply and the multiply-accumulate forms | |
| I5 | the divide, and the widening and narrowing forms with `LMUL`/`EMUL` | |

Min and max moved from I2 to I1: they need nothing but the adder's comparison, and the
adder is in the lane from I1 onwards, so leaving them for I2 would have meant the
comparison flags were computed and thrown away for a milestone.

I2 has since landed - the shift, the compare-to-mask group and the mask destination - and
its report is [`21-integer-shift-compare-mask.md`](21-integer-shift-compare-mask.md). The
row above is left as it was written, because a milestone table that is edited to agree
with a later milestone is not a record.
