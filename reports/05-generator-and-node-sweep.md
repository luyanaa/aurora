# 05 — The `sxrv` generator and the node sweep (Chapters 10–11)

*Part III turns the argument into a program. Once a parameter can be changed, the
consequences of the earlier chapters stop being opinions: the generator reproduces SX-6 and
VE10 die area to within 2%, and then sweeps fifteen process nodes under a fixed power budget.*

## Chapter 10 — Generator architecture, coefficients, anchor backtests

Every earlier conclusion is a number scattered through prose: the supply ratio, the Ara2 area
anchors, GDDR7 pin counts, the two scalar-core criteria, the PPA methodology. They are
quantitatively coupled — lane count depends on bandwidth, bandwidth on controller count, core
count on area — but a reader cannot change one and see the rest move. `sxrv` makes "change one
number, see the whole curve" a single command.

> **What this revision delivers**
>
> 1. A fully parameterised generator: fifteen process nodes from 0.5 μm (1991) to 5 nm (2020),
>    fourteen memory generations from SDRAM-100 to DDR5-6400 and GDDR7-32000, and scalar core,
>    vector unit and on-chip interconnect all expressed as dataclass fields.
> 2. The Pareto front itself is modelled: four objectives (area, power, cost minimised;
>    achieved performance maximised), non-dominated sorting, reticle constraint and
>    iso-budget curves.
> 3. Scalar-core resourcing: Chapter 7's ρ and f_s criteria are wired into the generator so
>    the area and power share come out as numbers.
>
> **Not in scope:** PCIe PHY/controller modelling. On-chip interconnect exists as
> `NoCConfig` with `enabled = False` by default and appears in no default result.

### Why a generator and not a big table

A single table over 15 nodes × 14 memories × 4 lane counts × 5 core counts × 2 scalar cores is
8 400 rows, and every anchor change would force a full recalculation. The generator buys three
things a table cannot:

- **Provenance.** Every value carries a source and a confidence label (`measured`,
  `published`, `interpolated`, `extrapolated`, `assumed`), so the hardness of the ground under
  a conclusion is visible at the point of use.
- **Anchor priority.** Where measurement exists, an anchor table plus log-log interpolation
  reproduces it exactly; explicit formulas are used only outside the anchor range and are
  labelled as extrapolation. This is more honest than a global power-law fit — and the
  16-lane point is exactly where a power law underestimates by 9%.
- **Verifiability.** The generator ships a backtest that reports residuals against SX-4/5/6/8/9,
  VE10, Ara2 and XiangShan Nanhu. Break the model and the residuals grow immediately.

### Six modules and the data flow

| Module | Responsibility | Key anchors |
| --- | --- | --- |
| `params` | `Param` (value / source / confidence), log-log interpolation, power-law fits | — |
| `nodes` | fifteen nodes: logic density, SRAM density, FO4, fmax, pad pitch, Vdd, cost per mm² | 65 nm 900 kGate/mm², 90 nm 400 kGate/mm², Intel/TSMC bitcells, SX-6/8/9 and VE10 clocks |
| `memory` | fourteen generations: rate, width, banks, prefetch, energy per bit, unit cost | DDR3 70 pJ/bit full channel, GDDR7 32 Gb/s ×32 = 128 GB/s, DDR5-6400 51.2 GB/s |
| `blocks` | vector unit, scalar core, on-chip interconnect area and power models | Ara2's 22 nm kGE decomposition, Nanhu at 14 nm, CVA6 |
| `system` | assembly and evaluation: area breakdown, power breakdown, peak and achieved performance, supply ratio ρ | — |
| `pareto` | grid sweep, constraint filtering, non-dominated sorting, iso-budget curves | — |

The data flow is one-directional: `nodes` and `memory` supply conversion factors, `blocks`
turns kGE and bits into mm² and watts, `system` assembles die-level figures, `pareto` sweeps
outside. No module depends backwards, so replacing any anchor table cannot disturb the rest.

### The global implementation coefficients

Library density does not equal a product die. VE10 has 4.8 G transistors in 494 mm², i.e. 9.7 M
transistors per mm², while peak 16 nm standard-cell density is about 21.8 M per mm². The gap is
not a modelling error — "library density" and "product die" are different quantities. The
generator makes the gap explicit as five coefficients:

| Coefficient | Default | Meaning | Calibration |
| --- | --- | --- | --- |
| `UTILIZATION` | 1.6 | module level: cell utilisation, wide cells, SRAM keep-out, DFM margin | assumed (no public data) |
| `die_overhead` | 2.00–2.27, node-dependent | die level: clock and power grid, analogue and SerDes, test logic, non-core blocks (the old global 4.4 is replaced by this field plus effective DFF density) | back-solved from PDK data and jointly calibrated on SX-6 and VE10; area residuals −1.9% and +0.1% |
| `dff_area_fraction` | 0.38 | sequential share, combined with per-node `dff_ratio` (3.33–5.80) to derive effective logic density | open PDK measurement (ASAP7 Liberty 3.33, older nodes 5.33–5.80) |
| `SRAM_REALIZATION` | 0.70 | SRAM macro fragmentation and multi-port loss | Nanhu's 261 macros measure 1.70 mm² against 1.20 mm² from library density at 14 nm |
| `POWER_REALIZATION` | 2.0 | research core → product die dynamic power | VE10 DGEMM measures 210 W per card |

Splitting this into two levels rather than one 7× number avoids charging die-level overhead to
every module. A Nanhu core is 5.97 mm² at library density and 9.6 mm² after `UTILIZATION` —
a number usable for core-to-core comparison — while the node-dependent die overhead (2.00–2.27×)
appears only in total die area.

> **The honest boundary, now closed.** With the node-dependent `die_overhead` and
> `dff_area_fraction = 0.38`, VE10 decomposes into 186 mm² of vector logic, 4 mm² of vector
> register file, 17 mm² of scalar core, 21 mm² of LLC, 40 mm² of memory PHY and **227 mm² of
> wiring and top level**. The explainable share rose from 28% to **54%**, and per-core vector
> logic from 10.1 mm² to 23.3 mm², narrowing the gap to the 37 mm² inferred from the die
> photograph from 3.5× to 1.59×.

### Anchor backtest: where the model holds

`python3 -m sxrv.validate_anchors` is the credibility evidence of this revision.

| Anchor | Quantity | Model | Measured | Residual |
| --- | --- | --- | --- | --- |
| Ara2, 2/4/8/16 lanes | vector + CVA6 total kGE | 2 291 / 3 688 / 6 768 / 14 773 | identical | 0.00% |
| Nanhu 14 nm | standard cells / SRAM / core mm² | 4.27 / 1.70 / 9.55 | 4.27 / 1.70 / — | 0.0% / +1.0% / — |
| Nanhu 14 nm | frequency / power | 1.32 GHz / 5.0 W | 1.30 GHz / 5.0 W | +1.5% / +0.3% |
| SX-4 (0.35 μm) | per-core peak | 2.0 GF | 2.0 GF | 0.0% |
| SX-6 (0.15 μm) | peak / die area / memory bandwidth | 8.0 GF / 424.0 mm² / 34.0 GB/s | 8.0 GF / 432.0 mm² / 32 GB/s | 0.0% / −1.9% / +6.4% |
| SX-8 (90 nm) | per-core peak | 16.0 GF | 16.0 GF | 0.0% |
| SX-9 (65 nm) | per-core peak | 102.4 GF | 102.4 GF | 0.0% |
| VE10 (16 nm) | peak / bandwidth / die area / card power | 2 150.4 GF / 1 213.4 GB/s / 494.6 mm² / 175.0 W | 2 150 GF / 1 220 GB/s / 494 mm² / 210 W | 0.0% / −0.5% / +0.1% / −16.6% |

Peak and bandwidth residuals are zero because they are reverse-engineered from published
specifications (SX-6 is eight FMA units at 500 MHz; VE10 is 32 lanes × 3 FMA at 1.4 GHz) — that
step only proves the generator does arithmetic. The informative rows are area and power: **with
the node-dependent `die_overhead` and `f_dff = 0.38`, SX-6 and VE10 — seventeen years and eleven
process generations apart — land at −1.9% and +0.1%.** The −16.6% power residual is the largest
of the four and comes from VE10's 210 W being a whole-card figure including six HBM2 stacks and
card power delivery, while the model counts only die plus memory devices.

Ara2's four zero residuals are constructed: the vector kGE decomposition is anchor table plus
log-log interpolation, so it is exact at the anchors by definition. That is not "verification
passed" but "the model is faithful inside the anchored interval"; the extrapolation risk starts
above 16 lanes and is discussed in Chapter 12.

### Known weaknesses

- **No public logic or SRAM density for 0.5–0.18 μm.** Those rows are extrapolated backwards
  from 90 nm and 65 nm at 1.8–1.9× per generation; the SRAM bitcell areas (19.4 / 10.8 / 6.0 /
  3.3 μm²) are extrapolations, not measurements.
- **Cost per mm² is the weakest data set in the model.** The only anchors are ~0.035 USD/mm² at
  28 nm and ~0.30 USD/mm² at 5 nm, with 1.6× per generation in between. It indicates trend,
  never a quotation.
- **DRAM energy per bit is convention-inconsistent in the literature.** Malladi's 70 pJ/bit for
  DDR3 is full-channel; NVIDIA's 14.0 pJ/bit for GDDR5 and 3.97 pJ/bit for HBM2 are device-level.
  The model uses full-channel throughout and anchors on DDR3, so those two numbers are **not**
  used as anchors; HBM is entered separately at device level plus 40% channel overhead. Mixing
  the conventions is wrong, as Chapter 12 repeats.
- **Vector kGE above 16 lanes is uncertain.** Ara2 stops at 16; VE10 is 32 lanes × 3 FMA, and
  the model gives 10.1 mm² of vector logic per core against ~37 mm² inferred from the die
  photograph. The 3.5× gap says multi-port VRF partitioning and eight-read register files — the
  cost of productisation — are not covered by the kGE model.

### Using it

```bash
python3 -m sxrv.cli nodes            # process-node table
python3 -m sxrv.cli memory           # memory-generation table
python3 -m sxrv.cli validate         # anchor backtest, residual table
python3 -m sxrv.cli eval --node 16/14nm --cores 8 --lanes 32 \
        --mem GDDR7-32000 --units 8  # single-point evaluation
python3 -m sxrv.cli scan --budget-power 200   # full sweep + Pareto front + iso-budget curves
```

The core is pure standard library (`dataclasses`, `math`, `itertools`) and runs on any Python
3.10+; only the plotting script `make_figs6.py` needs matplotlib.

## Chapter 11 — Node sweep 0.5 μm → 5 nm, and the frequency-derate migration

### The node table

Fifteen nodes spanning 1991 to 2020. Logic and SRAM density are anchored at 65 nm
(900 kGate/mm²) and 90 nm (400 kGate/mm²) plus Intel 45/32/14 nm bitcells, TSMC 16FF+ and 2 nm;
the rest scale at 1.35–1.9× per generation.

| Node | Year | Feature μm | Vdd | Logic kGE/mm² | SRAM KB/mm² | FO4 ps | fmax GHz | Pad pitch μm | USD/mm² |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0.5 μm | 1991 | 0.500 | 5.00 | 63 | 4.6 | 400 | 0.15 | 200 | 0.0004 |
| 0.35 μm | 1994 | 0.350 | 3.30 | 95 | 8.3 | 280 | 0.25 | 180 | 0.0007 |
| 0.25 μm | 1997 | 0.250 | 2.50 | 143 | 15 | 190 | 0.45 | 160 | 0.0012 |
| 0.18 μm | 1999 | 0.180 | 1.80 | 215 | 27 | 130 | 0.80 | 150 | 0.0020 |
| 0.15 μm | 2001 | 0.150 | 1.50 | 280 | 39 | 105 | 1.10 | 140 | 0.0028 |
| 0.13 μm | 2002 | 0.130 | 1.50 | 300 | 49 | 90 | 1.50 | 135 | 0.0040 |
| 90 nm | 2004 | 0.090 | 1.20 | 450 | 87 | 62 | 2.40 | 130 | 0.0070 |
| 65 nm | 2006 | 0.065 | 1.10 | 900 | 158 | 45 | 3.40 | 125 | 0.0110 |
| 45 nm | 2008 | 0.045 | 1.00 | 1 575 | 260 | 32 | 3.80 | 120 | 0.0180 |
| 32/28 nm | 2011 | 0.032 | 0.95 | 2 520 | 600 | 24 | 4.00 | 110 | 0.0350 |
| 22 nm | 2012 | 0.022 | 0.90 | 3 400 | 900 | 18 | 4.20 | 105 | 0.0550 |
| 16/14 nm | 2015 | 0.016 | 0.85 | 5 450 | 1 812 | 14 | 4.40 | 100 | 0.0900 |
| 10 nm | 2017 | 0.010 | 0.80 | 8 200 | 2 575 | 11 | 4.60 | 95 | 0.1400 |
| 7 nm | 2019 | 0.007 | 0.75 | 11 500 | 3 500 | 9 | 4.90 | 90 | 0.2000 |
| 5 nm | 2020 | 0.005 | 0.70 | 15 500 | 4 325 | 7 | 5.20 | 85 | 0.3000 |

### Frequency derate: the most explanatory quantity in the table

Divide each machine's actual clock by its node's fmax:

| Machine | Node | Measured GHz | Node fmax GHz | Derate |
| --- | --- | --- | --- | --- |
| SX-4 | 0.35 μm | 0.125 | 0.25 | 0.50 |
| SX-6 | 0.15 μm | 0.500 | 1.10 | 0.45 |
| SX-8 | 90 nm | 2.000 | 2.40 | 0.83 |
| SX-9 | 65 nm | 3.200 | 3.40 | 0.94 |
| Ara2 | 22 nm | 1.350 | 4.20 | 0.32 |
| XiangShan Nanhu | 16/14 nm | 1.300 | 4.40 | 0.30 |
| VE10 | 16/14 nm | 1.400 | 4.40 | 0.32 |

> **The derate falling from 0.94 to 0.30 is not a process regression; it is a collective shift
> in design trade-offs.** SX-9 (2007) ran 3.2 GHz at 94% of its node's capability and paid with
> 102.4 GF single-core power; VE10 (2018) ran at 32% and spent the freed area and power on 32
> lanes × 3 FMA. Ara2 and Nanhu also land at 0.30–0.32, so this is not an NEC preference — it
> is what vector machines do after 22 nm.
>
> Consequence for the generator: **a node sweep must not hold the derate fixed.** Using one
> derate from 0.5 μm to 5 nm conflates process capability with design choice. `freq_derate` is a
> first-class parameter, default 0.32 (the modern vector value); sweeping old nodes requires
> setting it explicitly to 0.5–0.9.

### Sweep under a 200 W budget and the reticle limit

The real question is not "which node is faster" but "at a fixed budget, does an advanced node
buy back cost with fewer cores, or become unaffordable". The generator sweeps 15 nodes × 5 core
counts × 4 lane counts × 2 scalar cores × 58 memory configurations = 37 200 points, filters at
200 W and 858 mm², and takes the highest achieved performance per node.

| Node | Cores × lanes | Memory | Area mm² | Power W | Achieved GFLOPS | Cost USD | B/FLOP |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 45 nm | 1 × 32 | DDR-400 × 16 | 857.1 | 89.1 | 77.8 | 15.43 | 0.56 |
| 32/28 nm | 4 × 32 | DDR3-1600 × 16 | 743.2 | 144.2 | 327.7 | 26.01 | 0.53 |
| 22 nm | 8 × 32 | DDR4-3200 × 16 | 851.1 | 159.0 | 688.1 | 46.81 | 0.51 |
| 16/14 nm | 8 × 32 | DDR4-3200 × 24 | 528.6 | 188.3 | 720.9 | 47.57 | 0.72 |
| 10 nm | 16 × 32 | DDR5-6400 × 24 | 626.8 | 186.0 | 1 507.3 | 87.75 | 0.69 |
| 7 nm | 16 × 32 | DDR5-6400 × 24 | 457.0 | 170.9 | 1 605.6 | 91.40 | 0.65 |
| 5 nm | 16 × 32 | DDR5-6400 × 24 | 349.4 | 160.7 | 1 703.9 | 104.83 | 0.61 |

### Three conclusions

1. **0.5–0.18 μm are infeasible at this budget.** Not for lack of performance but for area: to
   deliver a meaningful vector processor inside 200 W, these dice exceed the 858 mm² reticle by
   a wide margin. On a 1990–1993 node at this scale of demand the answer is not "slow", it is
   "unmanufacturable".
2. **The 16/14 nm gain over 22 nm is area, not performance.** Both at 200 W: 22 nm needs
   851 mm² to reach 688 GF, 16/14 nm needs 529 mm² to reach 721 GF — 5% more performance, 38%
   less area, nearly identical cost. What is bought in this range is yield and packaging
   headroom, not FLOPs.
3. **The steepest step is 16/14 nm → 10 nm, and it is memory, not process.** The 16/14 nm
   optimum is pinned at 0.72 B/FLOP by DDR4-3200 ×24 (370 GB/s), while 10 nm fits DDR5-6400
   ×24. And at a 0.5 B/FLOP ratio the 5 nm gain over 10 nm is only 13% (1 704 vs 1 507 GF)
   because the bottleneck has moved to bandwidth. **Advanced nodes buy area and cost, not
   performance.**
