# 19 — The integer datapath's geometry: one granule, four widths, and the leaves that will fill it

**Status.** The geometry is in place and the leaves exist; the lane has not yet adopted
them. The 64-bit granule is now described by a *shift* rather than by a single "SEW 32"
flag, so a granule holds one 64-bit element, two 32-bit ones, four 16-bit ones or eight
8-bit ones from the same expression, and the element counters are sized from the widest
case instead of from the two widths the machine accepts today. The integer datapath's
vocabulary has moved out of the machine's package into one of its own, so that the
machine's package does not know what a lane control is. Four leaves exist: the element
policy that says which element of a granule is written, the width-generic integer ALU,
the partitioned adder with per-element flags, and the partitioned shifter with guard and
sticky bits. The adder and the shifter are *leaves*: nothing in the core instantiates
them yet, so the lane still computes its integer results with the ALU leaf, and the
adder's and the shifter's correctness rests on their own benches and their own formal
proofs.

The measurement that decided the adder's structure is in [19.6](#196-the-adder-three-structures-and-what-the-measurement-said),
and it is not the answer the requirement expected: the three candidate structures are
within 8 % of each other, and one of the three is indistinguishable from another.

## 19.1 The question the geometry has to answer

The lane stores a vector as 64-bit granules. A granule is not an element: it is a
*container* whose element count is decided by the element width. At SEW 64 a granule holds
one element, at SEW 32 two, at SEW 16 four, at SEW 8 eight. Everything downstream of that
fact - how many elements a lane holds, where an element sits inside a granule, how wide
the element counters are, how the tail falls - follows from it, and the previous code had
the special case written out (`epg2_q`, "two elements per granule") with the width
beside it (`sew32_q`) and the two kept in step by hand.

The new form is one shift:

```systemverilog
function automatic logic [1:0] sxrv_vtype_epg_shift(input logic [63:0] vtype);
  case (sxrv_vtype_sew_impl(vtype))
    8:        sxrv_vtype_epg_shift = 2'd3;
    16:       sxrv_vtype_epg_shift = 2'd2;
    32:       sxrv_vtype_epg_shift = 2'd1;
    default:  sxrv_vtype_epg_shift = 2'd0;
  endcase
endfunction
```

and the count and the width are the two halves of the same division:

| quantity | value | where it comes from |
| --- | --- | --- |
| `MAX_EPG` | 8 | `ELEN_BITS / 8`: the elements in a granule at the narrowest width |
| `MAX_ELEMS_LANE` | 256 | `MAX_EPG * ELEMS_PER_LANE` |
| `ELEM_COUNT_W` | 9 | `clog2(MAX_ELEMS_LANE + 1)`: a count of elements, plus one |
| `epg_shift` | 0…3 | the log2 of the elements per granule |

The counter width is the part that is easy to miss. The old counter was
`clog2(2*ELEMS + 1)` = 7 bits, which holds 64 elements plus one - enough for the two
widths the machine accepted. The geometry's narrow end holds 256 elements in the same
storage, and a 7-bit counter cannot address it: 256 elements plus one needs 9 bits, and a
lane that walked 256 elements with a 7-bit counter would wrap and write element 0 again.
The counter is now sized from the widest geometry rather than from the widths that
happen to work today, so enabling SEW 8 is not a change to a counter.

## 19.2 Two questions about the element width, and the defect that made them different

There are two questions a module can ask about a vtype's element width, and they have
different answers:

- *What does the architecture say?* The vtype field encodes SEW 8, 16, 32 or 64, and the
  architectural answer is always one of them. `sxrv_vtype_sew()` answers that, and it is
  total: it answers for every field value, including the ones the machine refuses.
- *What does this machine implement?* This machine implements SEW 32, SEW 64, SEW 16 (since
  the FP16/BF16 work) and SEW 8 (since the FP8 conversion pass); SEW 8 was `vill` when
  this defect was found, and `sxrv_vtype_sew_impl()` answers that.

The two differ exactly where it hurts: a vtype field of zero is SEW 8 by the
architectural definition and SEW 64 by this machine's. A unit that asks the
architectural question where it meant the implemented one does not fault - it computes a
plausible answer at the wrong width, which is worse.

That is not hypothetical. Making `sxrv_vtype_sew()` total was a two-line change, and the
*whole* vector path went quiet: the core bench's "C = A + B over 128 elements" wrote 16
elements and left the other 112 at zero, and the debug counters said the loads had read
32 beats where they should have read 128. The cause was in the HBLSU, the unit-stride
load/store engine, which asks the vtype for the width of the elements it moves: it was
asking the architectural question, so an unset vtype field made it move **one byte per
element** where the machine moves eight. The store then wrote what the load had read,
which was the right data at the wrong length.

The fix is seven call sites in `sxrv_hblsu.sv` and one in `sxrv_vset_vl()`'s `vlmax`,
all of them switched to the implemented width, and a comment on each function saying
which question it answers and why. The rule that came out of it is the one the rest of
this round follows:

> A unit inside the machine asks the *implemented* width. The architectural width is a
> description of the field, not an instruction to the datapath.

The `vlmax` case is the one worth naming separately: `VLMAX = VLEN / SEW` is
architectural, and with the architectural width an unset vtype claimed 8192 elements of
capacity where the machine holds 256. A `vl` above the real capacity would have been
accepted and then silently truncated.

## 19.3 The element policy: one place that says which element is written

The lane had to answer, for every element of every granule, five questions: is it below
`vl` (active), is it at or past `vl` (tail), is it masked off, is it computed by the
datapath, and does it keep the old destination. It answered them with a pair of bits
(`dat_lo`, `dat_hi`) that meant "the low half" and "the high half", which is a question
about SEW 64 and SEW 32 and nothing else. A granule with eight 8-bit elements has eight
answers, and a pair of bits cannot hold them.

`sxrv_elem_policy` holds the rule:

| output | meaning |
| --- | --- |
| `active_o` | the element is below `vl` |
| `tail_o` | the element is at or past `vl` |
| `masked_o` | the element is masked off |
| `computed_o` | the datapath computes the element |
| `preserve_o` | the element keeps the old destination |
| `write_o` | the element is written |
| `byte_en_o` | the bytes of the granule that are written |
| `computed_byte_en_o` | the bytes that carry a *computed* element |

The last two are different questions and the difference matters. A preserved tail element
is written but not computed, so a consumer that assembles a result granule from a
datapath result and a merge source needs to know which bytes come from where, and that is
not the same map as "which bytes are written".

The rule itself has three parts, and each of them is a way to be wrong:

- the element's global index is `(granule << epg_shift) + slot`, not the granule index, so
  the boundary between computed and tail can fall *inside* a granule;
- a masked-off element is *preserved*, not computed: the merge source keeps it;
- a tail element under `vta = 1` is neither preserved nor written - it is architecturally
  undefined, and writing it would put a value into a byte that belongs to nobody.

The byte map is byte-granular because the register file's write port is byte-granular,
and that has a consequence that cost a bench run: an 8-bit map cannot select data bits
directly. It has to be expanded to the granule's 64 bits - `comp_bits[j*8 +: 8] =
{8{pol_comp_bytes[j]}}` - before it can be used as a mask. Using the raw map as the mask
selects the low *byte* of the granule, and the symptom is a lane that computes the first
element of every granule correctly and the other seven wrongly.

## 19.4 The three leaves

### The package (`sxrv_int_pkg`)

The integer datapath's vocabulary moved out of the machine's package into one of its
own: the operation enumeration (`alu_func_e`), the source mode (`src_mode_e`), the
datapath class (`op_class_e`), the lane control (`lane_ctrl_t`) and the decode that
produces it (`sxrv_lane_ctrl`, `sxrv_lane_supported`, `sxrv_lane_is_fp`,
`sxrv_src1_is_vreg`).

The dependency runs one way: `sxrv_int_pkg` imports `sxrv_pkg` for the encoding map,
and `sxrv_pkg` does not read the integer package. The machine's package therefore stays
free of the integer group, and a unit that implements no vector arithmetic - the LSU,
the mask unit, the sequencer's queue - does not have to know what a lane control is.
The moved names are used in four RTL files (the lane, the VFU, the queue's RAW check
and the ALU leaf), in the two formal harnesses, and in two benches; nothing else in the
tree changed, and the four comment references left behind in `sxrv_pkg.sv` were
qualified so that they still name the function they mean.

The formal flow reads a generated shim of the new package rather than the file itself,
because yosys cannot parse a package that imports another one. The shim is the same
enumeration, taken out of the real file by `scripts/gen_alu_shim.py`.

### The ALU (`sxrv_int_alu`)

Width-generic: it takes two 64-bit granule operands, a 3-bit element width and an
operation, and produces a 64-bit granule of results. The element width is the RVV `vsew`
code (000 = 8, 001 = 16, 010 = 32, 011 = 64), because a 3-bit port cannot carry the
literal widths and the lane already has the code in hand.

Its bench is 657 checks over 65 771 vectors, and the checks are the properties a
plausible implementation gets wrong: a carry or borrow crossing an element boundary, a
shift amount taken once for the granule instead of per element, an unmasked shift amount,
an arithmetic shift that loses the sign at a narrow width, the `vrsub` operand order and
the low half of the multiply. The exhaustive 8-bit add is one check over all 65 536
operand pairs on all eight byte lanes; the rest is a random cross-check of every
operation at 16 and 32 bits against a per-element reference computed in the bench.

### The adder (`sxrv_int_adder`)

Element-wise add or subtract with the per-element flags the rest of the lane needs:
carry, borrow, signed overflow, equality, less-signed and less-unsigned. Each flag is one
bit per element slot, recompressed from the byte boundaries the arithmetic works at.

The bench runs two exhaustive 8-bit sweeps - an exhaustive add and an exhaustive subtract,
65 536 operand pairs each - and then checks that the three candidate structures agree
element for element, which is what makes the structure comparison below a comparison of
*equivalent* things.

### The shifter (`sxrv_int_shift`)

A partitioned barrel shifter over the granule: logical right, arithmetic right, left
(through an intra-element bit reversal), a narrowing shift and a rounding shift, with the
guard, sticky and retained-LSB bits as separate outputs. The rounding shift is what the
fixed-point group needs, and its three outputs are what the specification's `vnclip`
rounding rules are written in terms of, so they are outputs of the leaf rather than
something the consumer has to recompute.

## 19.5 The formal proofs

Two proofs, both with yosys' SAT solver rather than SymbiYosys (`sby` is not installed
here, and a combinational equivalence between two structures is a single unbounded proof,
which `sat -prove-asserts` does directly). The harnesses are combinational with free
inputs, so "proved" means "for every input" and not "for the inputs the bench chose".

| proof | statement | result |
| --- | --- | --- |
| `fv_int_adder.sv` | the three adder structures produce identical results and identical flags, for every input | SAT SUCCESS, ~7 s |
| `fv_int_alu.sv` | the ALU equals an independent per-element reference model, for every input | SAT SUCCESS, ~17 s |

The ALU proof needs the package, and yosys cannot read `sxrv_pkg.sv` (it is a package with
enumerations and functions that the front end does not take). `scripts/gen_alu_shim.py`
extracts the real `alu_func_e` enumeration into a package named `sxrv_pkg` - the same
enumeration, read by a tool that cannot read the original - and the proof reads the shim.
Generating the shim from the source rather than writing it by hand is what keeps the two
from drifting apart.

## 19.6 The adder: three structures, and what the measurement said

The requirement named three candidates, after three different reference implementations:

| mode | structure | after |
| --- | --- | --- |
| A0 | one local adder per element (Ara) | `sxrv_int_adder` MODE 0 |
| A1 | one expanded adder with one guard bit per element (CV32E40P) | MODE 1, the default |
| A2 | one 80-bit adder per element (XiangShan YunSuan) | MODE 2 |

All three are in the module, selected by a parameter, and the formal proof says they are
equivalent. The area flow (`ppa/flows/int_alu_area.py`, host yosys, no PDK) measures them
by generic-gate count and by the length of the longest topological path:

| structure | SEW 8 | SEW 16 | SEW 32 | SEW 64 |
| --- | --- | --- | --- | --- |
| A0 per-element | 1163 / 18 | 1203 / 23 | 1233 / 28 | 1253 / 34 |
| A1 guard72 | 1246 / 28 | 1247 / 30 | 1250 / 32 | 1253 / 34 |
| A2 wide80 | 1163 / 18 | 1203 / 23 | 1233 / 28 | 1253 / 34 |

(cells per granule / logic levels. A lane has one ALU instance (which contains one adder)
on its 64-bit granule datapath, so per lane is the per-granule number and the machine-wide
figure is that times 8 lanes. An earlier note multiplied by 32 granules of storage per
lane, which counted storage rather than logic; report 21 §21.7 records the correction.)

Three things come out of that table.

**A2 is not a structure.** Its numbers are A0's numbers, cell for cell and level for
level, at every width. The reason is that A2's extra width is *constant zero*: an 80-bit
adder whose upper sixteen bits are zero-extended operands is, after constant
propagation, a 64-bit adder. The structure the requirement asked to compare does not
exist as a distinct structure - the width it adds is provably removable, and a synthesis
tool removes it. A2 is kept in the module because the comparison is worth recording, and
its row is the evidence for that finding rather than a candidate.

**A1 is not smaller than A0.** The expectation was that one expanded adder with a guard
bit per element would beat eight local adders, because the local form pays for the
extraction muxing around each element. It does not: A1 is 7 % larger at SEW 8 (1246
against 1163 cells), equal at SEW 64, and *deeper* everywhere below SEW 64, because the
extraction of the eight fields from one 72-bit sum is a mux per field that the local form
does not need. What A1 buys is structural rather than numerical: one adder instance
rather than eight, one carry chain rather than eight, and the isolation between elements
by construction rather than by construction of the extraction.

**The decision is therefore A1 as the default, for the structural reasons, with the area
number recorded as what it is.** The three structures are within 8 % of each other in
generic gates, which is not a margin that decides a microarchitecture on its own; and the
generic-gate mapping is not a PDK area anyway. The flow that would settle it in square
microns is `ppa/flows/asic_ppa.py`, which needs docker and the open PDKs.

## 19.7 The measurements

| bench | checks | what it covers |
| --- | --- | --- |
| `tb_sxrv_elem_policy` | 38 | the five per-element decisions, the byte map, the tail under `vta = 0` and `vta = 1`, the masked case and the `vma` agnostic/preserve split |
| `tb_sxrv_int_alu` | 657 (65 771 vectors) | the width-generic ALU at 8, 16, 32 and 64 bits, including the exhaustive 8-bit add |
| `tb_sxrv_int_adder` | 52 (132 375 pairs) | an exhaustive 8-bit add and an exhaustive 8-bit subtract, and the agreement of the three structures |
| `tb_sxrv_int_shift` | 258 | the four shift forms at four widths, the rounding modes, the guard/sticky/retained-LSB outputs |
| `tb_sxrv_lane` | 76 | the lane under the policy, unchanged in count from the last round: the new leaves carry their own benches |

The area flow's own table, with the width-generic ALU the lane actually instantiates:

| module | variant | SEW | cells per granule | logic levels |
| --- | --- | --- | --- | --- |
| `sxrv_int_alu` | the ALU leaf | 8 | 4752 | 23 |
| `sxrv_int_alu` | the ALU leaf | 16 | 6688 | 33 |
| `sxrv_int_alu` | the ALU leaf | 32 | 10142 | 42 |
| `sxrv_int_alu` | the ALU leaf | 64 | 16658 | 52 |
| `sxrv_int_alu` | the width-generic leaf | all | 27805 | 53 |

The width-generic leaf is 53 levels deep against 52 for the SEW-64 leaf, which is the
useful number here: the width multiplexing is nearly free in delay, because the mux is
after the arithmetic and the arithmetic dominates the path. Its cost is area - 67 % more
than the SEW-64 leaf - and it is the price of one datapath that serves four widths
instead of four datapaths.

The whole gate is green on this tree: `make check` runs the lint over every module, the
one-driver check, the directed benches, the element-width and differential benches, the
matrix and DMA benches, the area budget, the anchors, the overlay, the generator's drift
check and the toolchain's encoding check, and it now also runs the four new integer
targets and the two formal proofs. The core bench is the one that caught the width
defect of [19.2](#192-two-questions-about-the-element-width-and-the-defect-that-made-them-different),
and it is the reason that defect is a section rather than a footnote.

## 19.8 The four defects this work found

1. **The architectural width asked where the implemented width was meant.** The HBLSU and
   `sxrv_vset_vl` read the element width from a function that had become architectural,
   so an unset vtype field moved one byte per element and a `vl` above the machine's
   capacity was accepted. Fixed in seven sites and one; described in
   [19.2](#192-two-questions-about-the-element-width-and-the-defect-that-made-them-different).
2. **The byte map used as a data mask.** The policy's map is byte-granular and the
   register file's write port is byte-granular, so the map is the right shape for a
   strobe and the wrong shape for a mask. Used directly, it selected the low byte of the
   granule. Fixed by expanding it to the granule's 64 bits before use.
3. **Three drivers for one signal.** The three adder structures were three mutually
   exclusive `generate` branches, and each of them assigned `sum_data` and `carry_bits` -
   a violation of this repository's one-driver rule, which the checker finds textually and
   cannot see that the branches are exclusive. Merged into one block with a `case` on the
   parameter; the case folds away at synthesis, so the area measurement is unchanged
   (the numbers above were re-measured after the merge and are identical).
4. **A measurement that measured the wrong thing.** The first version of the area flow
   reported identical numbers for all four element widths, which was not a property of the
   design: without a flattening step the tied width never reaches the body of the leaf,
   so every row measured the width-multiplexed structure. The flow now flattens before the
   mapping, and the four widths differ as they should.

## 19.9 The merge with the upstream work

The local branch was two commits behind `origin/main`, and the two commits were the SFU
(trig/cosh/table ops, the cvfpu validation path, the PPA comparison) and the matrix-stream
rework. Merging them was not a merge of two different designs: the local tree turned out to
be an *older snapshot* of both, because the same work had been left uncommitted here while
it was committed elsewhere. The reconciliation was therefore mostly "take upstream's" - with
three things that were not.

**The FP fix had to be re-expressed.** Upstream's fix to the lane's floating-point path
(arriving with the SFU commit) zeroes the operands of an inactive half of the granule, so
that a discarded element cannot leak NV/OF/UF/NX into the operation's sticky flags, and it
writes the whole granule with the old destination's element merged back into the half that
was not computed. Both halves of that are written against the old two-halves geometry
(`epg2_q`, `dat_hi`), which this round replaced. The port is per slot: the queue carries
the mask of the slots the macro-cell computed, an uncomputed slot's operands are zeroed,
and the write merge takes each uncomputed slot back from the old destination. The result is
the same property as upstream's, expressed in the geometry the tree now has - and it closes
the FP tail-merge gap this report listed a moment earlier as a boundary.

**The matrix area had to be un-oldered.** The local snapshot had removed three things that
upstream's rework depends on: the matrix wait's separate acknowledgement (`mxwait_ack_o`,
a different namespace from the DMA completion bitmap), the operand store's `clear_ready`
path, and the producer's `busy` input to the group manager. Those deletions were an
in-progress state of work that upstream has since finished and validated; keeping them would
have left the tree with upstream's group manager and upstream's operand store wired to a
backend and a sequencer from before the rework. They are restored.

**The Makefile needed both sides.** Upstream added the SFU targets and the SFU package to
the SoC file list; this round added the integer targets and the integer package. Both lists
are kept.

What the merge did *not* touch is the integer work: the geometry, the element policy, the
four leaves and the integer package are the same files with the same content as before the
merge, except for the FP hunks in the lane. The one thing to watch in the merged tree is
that the SFU and matrix benches now run upstream's code, so a green gate after the merge is
a statement about upstream's state as much as about this round's.

### 19.9.1 What the merged gate found

The gate failed, and the failure was worth having.

**The lane bench's SEW-32 tests had been dead on both sides.** Upstream renamed the lane's
geometry port from `sew32_i` to `epg_shift_i` when it generalised the granule, but the bench
kept driving the old name. Verilator reports a connection to a port that does not exist as
`PINNOTFOUND`, which is a *warning*, so the bench still compiled - with the pin dangling.
The consequence is worse than a build error: every check that wanted SEW 32 ran against a
lane that was told SEW 64. Checked directly, in a worktree at upstream's tip (`73a01d3`),
the lane bench reports `checks=60 errors=0` - and its floating-point block, which asks for
SEW 32, passes at SEW 64, where there is no second element in the granule to be inactive in
the first place. The check is green and it is checking nothing.

This side had the same dangling name, for the same reason and with the same cause: the
geometry port replaced the flag, and the bench was ported with it - except for one block,
the L23 floating-point test, whose two `sew32 = ...` assignments were left behind. Here the
declaration went away with the port, so Verilator stopped with `Can't find definition of
variable: 'sew32'` and the merged gate stopped at `sim`. The pre-merge gate had been green
because it ran *before* the last bench edit; the commit that carried the geometry outran its
own gate. That is the cost of a gate that is run once at the end of a long session instead
of once per change.

**Porting L23 onto the geometry found a real gap.** The block is now driven by
`epg_shift = 2'd1`, so it runs at SEW 32 for the first time, and at SEW 32 the test says
something the lane was not saying: under `vta = 1` the inactive high element of the last
granule must still hold the old destination's element in the renamed destination. The lane
wrote the cell's arithmetic on zeroed operands there instead, because the old destination
was never read: the accumulator - which *is* the old destination - was only requested when
the tail had to be written back, and under `vta = 1` the tail is not written back. The
floating-point path writes the whole granule, so it always needs the old destination when it
did not compute every element of that granule, and the request rule now says so: the
accumulator is read when the granule's last element is past `vl` and the operation is either
tail-undisturbed or floating-point. The cost is one bank access, and only for a granule
that really has an element the cell did not compute - never at `vl == VLMAX`, where every
element is computed.

The value the test now sees is the old destination's element, which is stronger than the
architecture requires (under `vta = 1` the tail is agnostic) and consistent with what the
tail-undisturbed case does. The alternative - letting the floating-point path write the
policy's byte map, so that the agnostic tail is not written at all - is the shape the
floating-point path will take when the mask arrives; it is a larger change than this
round's, and it would make the renamed destination's tail hold whatever the register's
previous owner left there.

## 19.10 The boundaries

- **Three of the eight files in the intended layout do not exist yet.**
  `sxrv_int_fixed.sv`, `sxrv_int_mul.sv` and `sxrv_int_div.sv` belong to the
  fixed-point, the multiply and the divide milestones. An empty file is worse than a
  missing one: it is a place where a leaf looks as if it exists. `sxrv_int_pkg.sv`,
  `sxrv_int_alu.sv`, `sxrv_int_adder.sv`, `sxrv_int_shift.sv` and
  `sxrv_elem_policy.sv` do exist.
- **SEW 8 is still `vill`; SEW 16 was legalised after this round, and the geometry
  carries it.** The geometry knows the widths - the shift, the count, the element width and
  the flags all have the right shape for them - and when the resolver was widened to
  accept SEW 16 (for the FP16 and BF16 formats) the datapath was already partitioned at
  that width, so an operation issued at SEW 16 runs at SEW 16. What the widening did *not*
  do is finish the units outside the datapath: the mask unit reads the element width with
  a single bit, so it knows SEW 64 and SEW 32 and not SEW 16; the LSU decodes only 32- and
  64-bit transfers; and the mask destination group refuses SEW 16 outright, because the
  mask buffer holds eight bytes per lane and a lane holds sixteen mask bytes at that
  width. Enabling SEW 8 is still a change in the resolver plus those three.
  **Post-merge (FP8 conversion pass):** the resolver now accepts SEW 8 as well, and the
  HBLSU and the mask unit are generalised to 8/16/32/64-bit transfers with exact width
  agreement. **P0:** the VFU mask buffer is widened to 32 bytes per lane and the SEW 16/8
  refusal is removed, so the mask-destination group serves all four widths (T46 in
  `tb_sxrv_core`). The SEW-8 `vill` and LSU-decode statements above are therefore
  historical, not current.
- **The adder and the shifter are not in the lane.** The lane still computes its integer
  results with `sxrv_int_alu`. The adder arrives with the compare and carry group
  (vadc/vsbc and the mask forms), because those are the operations that need its flags;
  the shifter arrives with the fixed-point group, because that is what needs its guard and
  sticky outputs.
- **The mask operand is wired into the policy (P0).** The VFU prefetches v0 through
  lane 0's drain port, the mask unit re-slices the packed bits per lane and granule, and
  `sxrv_elem_policy` now applies `vma` to active masked-off elements and `vta` to the
  tail. Integer arithmetic and comparisons execute masked; masked floating-point is
  refused precisely as an illegal instruction. The policy bench grew from 31 to 38
  checks with the `vma = 0`/`vma = 1` split (report 21 §21.12).
- **The floating-point path still keeps its own strobe.** The FP result queue does not use
  the policy's byte map, because the macro-cell returns two packed binary32 results and the
  queue holds them in their own format. What it *does* do now is the right thing per slot:
  an uncomputed slot's operands are zeroed, so a discarded element cannot leak NV/OF/UF/NX
  into the operation's sticky flags, and the write merge takes every uncomputed slot back
  from the old destination instead of writing only the low half. The integer path is the
  policy's; the FP path is not, and the difference is now a difference of *shape* rather
  than of correctness.
- **The rename story has moved by one case.** A masked-off or tail element takes its value
  from the old destination mapping, and the accumulator read is issued only when a slot of
  the granule has to be merged. The floating-point path is now part of that rule: it writes
  the whole granule, so it reads the old destination whenever the cell did not compute every
  element of the granule - which under `vta = 1` means the agnostic tail as well.

## 19.11 What is next

The milestones that follow this one, in the order they were set out:

| milestone | what it adds |
| --- | --- |
| I1 | the partitioned add/sub/logic in the lane, with the adder's flags, and the `.vx`/`.vi` forms of the whole group |
| I2 | the shift, the compare, the min/max and the mask destination |
| I3 | the fixed-point group: `vxrm`, `vxsat`, the rounding modes and the saturating forms |
| I4 | the partitioned multiply and the multiply-accumulate forms |
| I5 | the divide, and the widening and narrowing forms with `LMUL`/`EMUL` |

Each of them moves a leaf into the lane and turns the lane's own bench from a check of
one width into a check of four.

## 19.12 An update, after milestone I1

Two things in the table above moved, and the boundaries in §19.10 that named them are
now out of date:

- **I1 has landed.** The adder is in the lane - inside the ALU leaf, as a composition
  rather than as a second instantiation in the lane - and so are the add, the subtract,
  the bitwise group and min/max. The statement in §19.10 that "the adder and the shifter
  are not in the lane" was true when it was written and is not true now.
- **min/max moved from I2 to I1.** They need nothing but the adder's comparison, and the
  adder is present from I1 onwards, so leaving them for I2 would have meant the
  comparison flags were computed and thrown away for a milestone.

The current milestone table, the measurements and the current boundaries are in
[`20-integer-add-sub.md`](20-integer-add-sub.md).

## 19.13 An update, after milestone I2

Three more things in the table above moved, and the boundary in §19.10 that named two of
them is now out of date:

- **The shifter is in the lane**, inside the ALU leaf, as a composition like the adder -
  and it came a milestone earlier than §19.10 expected, because the shift group does not
  need the fixed-point group to be executed, only to be *rounded*. The guard, the sticky
  and the retained LSB are computed now and land in the ALU's documented sink until I3
  picks them up.
- **The compare group is in the lane**, and its result is not a vector of elements: it is
  one bit per element, packed, and every bit of it lives in lane 0's slice of the
  destination register while the elements it was computed from are spread over all of
  them. The specification's rule - bit *i* is element *i*, independent of SEW or LMUL -
  makes the mask's gather arithmetic rather than a copy, because the geometry says how
  many predicates a lane owns.
- **The adder's flags now have two consumers** instead of none: min/max in I1 and the
  compare group in I2. The equality flag and the two "less" flags answer all six members
  of the group, and the flags that remain without a consumer are the carry, the borrow
  and the overflow - which belong to the carry and the saturating groups.

The current milestone table, the measurements and the current boundaries are in
[`21-integer-shift-compare-mask.md`](21-integer-shift-compare-mask.md).
