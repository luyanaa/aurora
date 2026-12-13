# 07 — Open-PDK calibration and the flip-flop correction (Chapters 14–15)

*Part IV is the physical evidence loop. Seven open standard-cell libraries and one historical
teardown pin down the two coefficients that had been guesses since the first model: the routing
overhead and the flip-flop share. Nothing in the formula changes; only inputs do.*

## Chapter 14 — Seven PDKs, the SX-4 teardown, and back-solving the routing coefficient

### Where the density numbers come from: seven libraries, three rules

The node table was not looked up; it was assembled from seven forensic passes spread over six
process generations and three cell families. The rules matter more than the numbers:

- **Density is taken from LEF `SIZE` only.** That is the width a cell actually occupies in a
  row; Liberty `area` counts only the logic region. The two agree bit-for-bit on IHP, GF180,
  sky130 and ICsprout, and split by 33% only on ASAP7.
- **Falsify Liberty before trusting its electrical data.** FreePDK45's `index_1` runs out to
  5 ns, `rise_transition` reaches 14.1 ns at 3 ns, and leakage works out to 1.24 mW/mm² — three
  out-of-bounds results, so only its geometry is used.
- **Do not borrow across libraries at the same node.** sky130 and IHP differ by 1.93× at
  0.13 μm; either is usable, mixing them is not.

| Library | Node μm | Tracks | NAND2 μm² | Density kGE/mm² | DFF/NAND2 | Evidence |
| --- | --- | --- | --- | --- | --- | --- |
| NSPL 05CMOS | 0.500 | 12 | 345.600 | 2.9 | 3.67 | geometry + electrical + model card |
| sky130 HD | 0.130 | 8 | 3.754 | 266 | 5.33 | complete geometry, no physical Liberty for timing |
| IHP sg13g2 | 0.130 | — | 7.258 | 138 | 7.25 | geometry + electrical complete |
| GF180 5 V 7T | 0.180 | 7 | 10.976 | 91 | 5.80 | geometry complete, electrical lacks units |
| FreePDK45 | 0.045 | 13 | 1.877 | 533 | — | hard geometry, placeholder electrical |
| ICsprout55 7T | 0.055 | 7 | 1.680 | 595 | 6.00 | geometry + electrical complete |
| ICsprout55 9T | 0.055 | 9 | 1.800 | 556 | 7.60 | geometry + electrical complete |
| ASAP7 (LEF) | 0.007 | 7.5 | 0.116 64 | 8 573 | 2.50 | geometry + electrical complete |
| ASAP7 (Liberty) | 0.007 | 7.5 | 0.087 48 | 11 431 | 3.33 | same library, logic-region accounting |

### 0.5 μm: NSPL supplies a physical lower bound

NSPL 0.5 μm 2P3M 5 V is a teaching and analogue process: 5 V supply, 0.6 μm contacts, three
metal layers, 3.0 / 3.2 / 3.0 μm pitches, 12-track cells, 1.6 μm site. It ships BSIM3 models, a
technical LEF, cell LEFs and a complete `.lib`, so FO4, single-gate energy, leakage and cell area
are all directly measurable.

Model-card highlights: TOX 10.5 nm, VTH0 0.6854 V, U0 503 cm²/V·s, VSAT 8.51 × 10⁴ m/s, XJ
0.27 μm, WINT 0.1513 μm. WINT and the layout rule's NMOS 2ΔW = 0.35 ± 0.10 μm agree to 0.05 μm
from two independent files.

Geometry is clean: every cell area is an integer multiple of 57.6 μm² — NAND2 345.6, INV 230.4,
DFF 1 267.2 — giving 2.9 kGE/mm², FO4 455 ps and leakage 0.15 μW/mm².

But this is not "the 0.5 μm truth". Keeping metal at 3 μm pitch and contacts at 0.6 μm is the
limit of *how sparse this generation could be*; no real process was worse. It is therefore a
lower bound only — used as a density truth it would turn the generation into an absurdly sparse
one.

### 130 nm: two libraries, 1.93× apart

sky130's `nand2_1` is 1.38 × 2.72 = 3.754 μm²; IHP's `sg13g2_nand2_1` is 1.92 × 3.78 = 7.258.
The entire difference is geometric: cell height 2.72 versus 3.78, 8 tracks versus a looser track
and thicker metal set.

2.72 = 8 × 0.34, where 0.34 is the MET1 pitch — the same rule as NSPL's 36 = 12 × 3.0: **cell
height = track count × metal pitch**, independent of gate length. Between 130 nm and 500 nm that
one term differs by 8.8×.

On the electrical side only IHP is complete: FO4 51 ps, 4.2 fJ per gate, 8.7 μW/mm² leakage.
sky130's physical Liberty is not distributed on GitHub — only a 2.7 KB `.lib.json` index — so
timing requires local generation through open_pdks.

The model writes 300 at 0.13 μm: 1.13× sky130, 2.18× IHP. One model number, two verdicts — the
origin of "do not borrow across libraries".

### 180 nm: GF180's 5 V library

GF180 distributes per cell: `cells/<cell>/<cell>__tt_025C_5v00.lib`, 9–19 KB each. The 7-track
`nand2_1` is 2.80 × 3.92 = 10.976 μm², `inv_1` 8.780 8, `dffq_1` 63.660 8; the 9-track versions
are 14.112, 11.289 6 and 79.027 2. All nine match LEF bit-for-bit.

Density is 91.1 (7-track) and 70.9 (9-track). This cannot be compared with the model's 215 at
0.18 μm: GF180's standard cells are 5 V thick-oxide devices, two to three times the area of
1.8 V logic. It provides the **lower bound for a 5 V library**, not the logic density of 0.18 μm.

DFF/NAND2 is 5.80 (7-track) and 5.60 (9-track), in the same band as sky130's 5.33 and ICsprout's
6.00 — three independent libraries now support that band at old nodes.

One defect: per-cell libs carry no `units` section, so leakage is a bare number (five-state mean
9.685 × 10⁻⁵ for NAND2) and cannot be scaled. Only area is used.

### 45/90 nm: saturation holds only within one family

FreePDK45's rules give poly 0.050, poly-over-active 0.140, hence 0.190 pitch; the core site is
0.38 × 2.47 = 2 × 0.19 by 13 × 0.19, NAND2 is 0.76 × 2.47 = 1.877 2 μm², density 532.7. Liberty
`area` matches LEF exactly.

The same PDK's electrical side is a placeholder: `index_1` to 5 ns, `rise_transition` 14.1 ns at
3 ns (4.7× the input), leakage 1.24 mW/mm². All three out of bounds, so geometry only.

Fitting the low-track / many-track family (NSPL 12 tracks 2.9; sky130 8 tracks 266.4; FreePDK45
13 tracks 532.7) with a saturating form yields D_max = 542, L_c = 0.129 μm, residuals within 3%,
with L_c landing exactly at 130 nm and 45 nm reaching 98% of the family ceiling. Within this
family, scaling does stop after 45 nm.

But the family is not the whole story: ICsprout55's 7-track library at 595 is 12% *denser* than
FreePDK45's 13-track at 45 nm. Compare across families and "saturation" collapses immediately.

### 55 nm: two libraries at one node, flip-flops 36% apart

ICsprout55 ships 7T and 9T. NAND2 is 1.68 and 1.80 (9T/7T = 1.07), INV 1.12 and 1.08 (0.96), DFF
10.08 and 13.68 (1.36). Going from 7 to 9 tracks barely changes NAND2 because 7T occupies
6 × 7 = 42 sites and 9T occupies 5 × 9 = 45 — height and width cancel.

Flip-flops do not: a DFF must carry scan, reset and clock distribution, so width cannot shrink,
and 9T is 36% larger than 7T. **A density normalised on NAND2 therefore does not represent a whole
design — and a vector processor's area is dominated by registers.**

The Liberty here is genuinely characterised: 1 ns time unit, input slew 0.5–48 ps, load
12 fF–0.8 pF, INVD1 at 0.5 ps and 12 fF giving 14.49 ps delay, 65 pW leakage, `area` matching LEF
exactly.

### 7 nm: one cell, two areas

ASAP7's NAND2x1 is 0.432 × 0.27 = 0.116 64 μm² in LEF and 0.087 48 in Liberty. The first rounds
to 8 CPP (two CPP), the second is the 6 CPP logic region — a 33.3% difference.

LEF gives 8 573 kGE/mm² (placeable density), Liberty 11 431 (logic-region density). The model
writes 11 500 at 7 nm, i.e. 1.006 against the same accounting — essentially coincident. The DFF
ratio here is 3.33, the only low point outside the 5.3–5.8 band at old nodes.

### Three families, three steps

| Family | Nodes μm | Tracks | Pitch μm | Sites | Density kGE/mm² |
| --- | --- | --- | --- | --- | --- |
| low-track / many-track | 0.500 / 0.130 / 0.045 | 12 / 8 / 13 | 3.0 / 0.34 / 0.19 | 38.4 / 32.5 / 52 | 2.9 / 266 / 533 |
| 7-track | 0.055 | 7 | 0.19 | 42 | 595 (9-track 556) |
| 7.5-track | 0.007 | 7.5 | 0.036 | 90 | 11 431 (LEF 8 573) |

Three multipliers: 0.13 → 0.045 is 1.58 per generation within a family; 0.045 → 0.055 is 1.12
across families (and gets denser); 0.055 → 0.007 is 2.73 across families. There is no single
slope — the node is only an indirect variable for "tracks × pitch".

### Structural finding: one SX-4 CPU was eight chips

The model once treated SX-4 as "0.35 μm, monolithic, 8 lanes" and concluded it had overestimated.
The source says otherwise. MIT's SX-4 analysis states the vector unit was eight vector pipeline
processor VLSI chips, each with 32 elements of registers, crossbarred into 32 pipes (eight each
of add/shift, multiply, divide, logical); the scalar unit was a separate superscalar RISC with
64 KB D-cache, 64 KB I-cache, an 8 KB instruction buffer and 2-issue out-of-order execution. A
complete CPU module was 37 chips at 0.35 μm, about 4 M transistors per chip, 8 ns = 125 MHz, and
a vector register file of 256 words × 40 = 80 KB.

So "2 GFLOPS" is a board's performance, not a die's. The model's 656 mm² has no historical machine
behind it — it is the model's own assumption.

There is a second layer: one SX-4 chip was not one lane but four fixed-purpose pipes (add/shift,
multiply, divide, logical) sharing one register port. The model's "one 2 048-bit lane plus 40
256-element registers" is 352 kGE, while a chip at 4 M transistors is about 2 000 kGE — 5.7×
apart. What is missing is not an area coefficient but the four pipes themselves.

### Robustness: 0.5 μm does not move, 0.35 μm grazes the line

0.5 μm is a structural conclusion; no density discount changes it. In 1990s configuration
(8 lanes, 40 registers, no LLC, SDRAM-100 ×4):

| Logic density | Die mm² | Relative to reticle | Accounting |
| --- | --- | --- | --- |
| 63 | 1 201 | 1.40× | model extrapolation (most optimistic) |
| 25 | 2 211 | 2.58× | commercial lower estimate |
| 2.89 | 15 005 | 17.5× | PDK measurement (physical lower bound) |

Density spans 22×, area spans 12.5×, and the 858 mm² threshold is always more than a factor away;
storage is only 40 mm², so the conclusion does not even depend on the SRAM assumption. At PDK
density, "one scalar core plus one 64-bit path plus 40 registers" needs 4 630 mm² — an inverter
alone is 230 μm². That explains a historical fact: in the 0.5–1 μm era a vector machine was
necessarily multi-chip and multi-board. SX-2 and SX-3 were cabinets, not chips.

0.35 μm is the opposite — a boundary conclusion:

| Logic density | 8-lane die mm² | Reticle 858 |
| --- | --- | --- |
| 95 (model) | 656 | ✓ 0.76× |
| 65 (discounted upper) | 834 | ✓ 0.97× |
| 45 (discounted lower) | 1 085 | ✗ 1.26× |

834 leaves 2.8% of headroom against 858. That is not "feasible", it is "barely inside". The
conclusion must read: a 0.35 μm monolithic die is feasible **if and only if** density is at least
65.

### Routing coefficient: 4.4 back-solves to 2.27

The area model is `die = module area × utilisation 1.6 × overhead × DIE_OVERHEAD`. The 4.4 had
never been verified. Two measured points solve it:

| Machine | Measured die | Module area | ovh | Implied DIE |
| --- | --- | --- | --- | --- |
| SX-6 | 432 mm² | 165.2 | 1.15 | 2.274 |
| SX-4 (eight chips summed) | 1 600 mm² | 511.5 | 1.40 | 2.234 |

The two differ by 1.8%; take 2.27 (geometric mean 2.254). Feeding it back: SX-6 computes 431
against 432 measured (0.2%), SX-4 203.3 per chip against ~200 (1.7%). The old 4.4 gives 836 and
394 — nearly twice too large. It was never a physical coefficient; it was a constant tuned to make
one number come out.

DIE varies with node: 2.23 / 2.25 / 2.27 at 0.35 / 0.25 / 0.15 μm, 2.94 at 0.045 μm, with 4.4
retained at 7 nm. The power exponent is 0.216.

The same pass reinterpreted an older multiplier: 0.38 is not an area discount but a **density**
discount — 0.38 × 95 = 36.1 against the 36.7 extrapolated from 45 nm measurement, 1.6% apart, two
independent paths agreeing. The three-generation area margin therefore tightens from 1.65 / 1.67 /
3.1 to 2.07 / 2.30 / 2.05 and becomes uniform — the hardest evidence for 2.27.

### SRAM density: between 43 and 57.6

sky130 supplies two hard points: 1 KB (32 × 256) with `SIZE` 479.78 × 397.50 = 0.190 7 mm² and
8 192 bits → 43.0 kbit/mm²; 2 KB (32 × 512) 683.10 × 416.54 = 0.284 5 mm² and 16 384 bits → 57.6.
The capacity law is D = 43.0 × cap^0.42.

The model writes 49 at 0.13 μm, right between the two: 14.1% above the 1 KB figure and 14.9% below
the 2 KB. For the first time in the study, a model value lands inside a measured interval. Across
nodes the model/extrapolation ratios are 0.70 / 0.82 / 0.96 / 1.09 / 1.14 at 0.35 / 0.25 / 0.18 /
0.15 / 0.13 μm — within ±30%.

Extrapolating to an 80 KB vector register file gives 274, 5.6× the model value; but the multi-port
penalty (3R3W against 1R1W, about 3.3×) cancels it, leaving a real range of 62–205 mm², i.e. 13–33%
of the die. Conclusion: **SRAM is not the error source.**

### The final form of the parameters

- Density by three families, log-log interpolation inside a family, never across; ±40% interval
  per point.
- Flip-flops anchored separately: logic area uses NAND2 density, register area uses DFF density,
  each per track count, then summed — no fixed ratio.
- Routing coefficient 2.27 (2.23–2.27 at old nodes, 2.94 at 45 nm, 4.4 at 7 nm).
- SRAM by the capacity law 43 × cap^0.42, × 3.3 for multi-port.
- "0.35 μm monolithic feasible" annotated as "holds when density ≥ 65".

## Chapter 15 — Re-running the model with the flip-flop accounting

This chapter changes no formula; it substitutes two inputs — the eight measured NAND2 densities
and a quantity the model had never carried, the **area premium of flip-flops** — and then asks
whether the earlier judgements survive. It also fills a missing node: the table had 65 and 45 nm
but no 55 nm, and ICsprout55 is the only library with both hard geometry and hard electrical data.

### Three accountings

- **M**: the `logic_kge_mm2` in the NODES table — what every earlier chapter used.
- **N**: measured NAND2 density (0.5 μm 2.9; sky130 266.4; IHP 137.8; 55 nm 7T 595.2 / 9T 555.6;
  45 nm 532.7; 7 nm 11 431).
- **N+f**: N weighted by *f*, the fraction of logic area occupied by flip-flops.

The weighting is needed because the units are inconsistent. `logic_kge_mm2` is calibrated on NAND2
alone: 1 GE is "the area of one NAND2". But a D flip-flop counts as about 6 GE in that unit while
occupying six NAND2s of real area — the two diverge exactly at *f*. So if a fraction *f* of logic
area is flip-flops, the effective density is not D_nand:

```
1/D_eff = (1 − f)/D_nand + f/D_dff
```

Each library's D_dff comes from its own DFF/NAND2 ratio, never borrowed: 55 nm 7T is 99 (ratio
6.00), 55 nm 9T 73 (7.60), 45 nm 89 (FreePDK45 has no DFF, so 6.0 assumed), sky130 50 (5.33),
7 nm 3 433 (3.33).

### The flip-flop penalty: 9% of GE, 38% of area

*f* is not a guess — it follows from pipeline depth. One lane is 33 kGE (`K_LANE_W = 33.0`), and a
64-bit-wide pipeline stage stores 64 flip-flops at 6 GE each:

| Pipeline depth | Flip-flop GE share | Area share f | Effective density kGE/mm² |
| --- | --- | --- | --- |
| 4 stages | 4.7% | 23% | 279 |
| 6 stages | 7.0% | 31% | 233 |
| 8 stages | 9.3% | 38% | 205 |
| 12 stages | 14.0% | 49% | 172 |
| 16 stages | 18.6% | 58% | 153 |

At eight stages flip-flops consume 9.3% of the GE but 38% of the area, because each GE of flip-flop
costs 6×:

```
f = 0.093 × 6 / (0.907 + 0.558) = 38%
```

That is the entire mechanism by which GE accounting underestimates area: GE counts gates, not the
area premium of sequential elements. The model interpolates 1 296 kGE/mm² at 55 nm — a pure NAND2
figure, equivalent to assuming f = 0, which no real vector lane can.

At eight stages and f = 38%, 55 nm yields three effective densities: 595.2 (pure NAND2), 264.5
(f = 25%), 205.2 (f = 38%). The same arithmetic at 7 nm gives 11 431 → 6 063 (f = 38%), because its
flip-flops are relatively cheap (3.33).

### 55 nm tops out at 16 lanes

Filling 55 nm's remaining fields from the geometric mean of 65 and 45 nm, one die, one core,
starting at 8 lanes:

| Lanes | 595 (pure NAND2) | 265 (f = 25%) | 205 (f = 38%) |
| --- | --- | --- | --- |
| 4 | 56.3 | 112.1 | 141 |
| 8 | 93.8 | 196.4 | 250 |
| 16 | 191.7 | 416.7 | 535 |
| 32 | 431.1 | 955.3 | 1 230 |

Under pure NAND2, 32 lanes needs only 431 mm² and looks buildable. With flip-flops it falls out of
the reticle: 955 mm² at f = 25%, 1 230 mm² at f = 38%. Sixteen lanes is 191.7 / 416.7 / 535 — all
three inside the line.

This tightens the earlier "55 nm can hold 32 lanes" by one step, because that claim rested on
f = 0. The same correction applies at 45 nm: 32 lanes goes from 340.9 mm² to over the line, and
only 16 lanes is safe.

### The error is not V-shaped: anchored at both ends, adrift in the middle

Eight measured points, sorted by node, with model ÷ measured:

| Node | Library / tracks | Measured density | Model | Model ÷ measured |
| --- | --- | --- | --- | --- |
| 0.13 μm | sky130 8-track | 266.4 | 300 | 1.13 |
| 0.13 μm | IHP 11-track | 137.8 | 300 | 2.18 |
| 0.055 μm | ICsprout 7-track | 595.2 | 1 296 | 2.18 |
| 0.055 μm | ICsprout 9-track | 555.6 | 1 296 | 2.33 |
| 0.045 μm | FreePDK45 13-track | 532.7 | 1 575 | 2.96 |
| 0.007 μm | ASAP7 (Liberty) | 11 431 | 11 500 | 1.01 |

Low at both ends, bulging in the middle. The 0.13 μm pair — 1.13 and 2.18 — shows how hard an
anchor is: one model number, 300, sits between sky130's 266 and IHP's 138, accurate for the first
and 2.18× off for the second. That is not model drift; it is two libraries at one node differing by
1.93×.

The mechanism is also visible: the model's own per-generation slope is 1.36, while measurement
gives 1.58 (within the 0.13 → 0.045 family) and 2.73 (across families 0.055 → 0.007). Too shallow a
slope makes interpolated mid-nodes sit high; the ends are pinned by measurement, so they are
accurate.

> "The model is optimistic by N×" must therefore be qualified: optimism occurs at mid nodes only,
> and the multiple should be written as "2–3× the measured density at that node", never as a global
> constant.

### Disposition

- `Node` gains `dff_kge_mm2` (nullable; derived from NAND2 density × ratio when absent) and
  `f_dff`, default 0.38.
- Area output becomes dual-accounting: `N_min` (pure NAND2, lower bound) and `N_max` (with f, upper
  bound), a 2–3× spread, instead of a single value.
- The node table gains 55 nm; density is per family, with 7 nm on the Liberty accounting.
- The "32 lanes" claim at 55 nm and the "45 nm, 32 lanes, 340.9 mm²" claim are annotated as f = 0
  lower bounds.

Three uncertainties remain, in order of importance:

- **The true value of f.** 38% is derived from pipeline depth, not measured; SX-6's 60 M
  transistors in 432 mm² is the only external constraint available.
- **7 nm's DFF/NAND2 has been corrected from 2.50 to 3.33** (Liberty accounting), which raises the
  flip-flop penalty from 1.48 to 1.64.
- **FreePDK45 has no DFF area**, so the 45 nm ratio borrows 55 nm's 6.0 — assumption, not
  measurement.
