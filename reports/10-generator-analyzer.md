# 10 — The generator analyzer: from a draft script to a checked source of truth

> **Scope.** This report describes the `generator/` tree: what was vendored, what was
> written new, how the studies are defined, what the generator emits into the RTL and
> into `reports/generated/`, and which checks keep the three from drifting apart. It is
> the engineering companion to `05-generator-and-node-sweep.md` and
> `06-memory-pareto-and-multidie.md`: those documents argue the numbers, this one
> describes the software that produces them.

## 10.1 The problem: three copies of the same number

Before this change the repository held the same quantities in three places that had no
mechanical relationship to each other:

| Layer | Where it lived | Failure mode |
| --- | --- | --- |
| Quantitative model | the `sxrv` draft outside the repository (`../sxrv`) | not reproducible from a clone; anchors could not run in CI |
| RTL parameters | literals in `rtl/sxrv/sxrv_pkg.sv` (`VIQ_DEPTH = 16`, `PHYS_VREGS = 192`, …) | an architecture change updates the report but not the package |
| Report tables | hand-copied markdown in `reports/05`, `06`, `09` | silently stale after any coefficient change |

Three copies means three chances to disagree, and the disagreement is invisible: nothing
in `make check` compared them. Two numbers in the repository were already of this kind —
`reports/09` quotes 89.60 mm² and 60.30 W for the baseline, and the model, when finally
run in-tree, returned 89.6 mm² and 59.33 W. The area agreed because the same formula had
been transcribed by hand; the power did not, because the scalar activity factor had not.

## 10.2 The split: an engine that computes, an analyzer that decides

The tree now has two layers, and the dependency runs one way only.

```
generator/
├── engine/          # vendored quantitative model — pure stdlib, no formatting
│   ├── params.py       Param, P (value + confidence label + source)
│   ├── nodes.py        15 process nodes, 3 density families, die_overhead per node
│   ├── memory.py       16 DRAM generations
│   ├── blocks.py       VectorConfig, ScalarConfig, NoCConfig, PrefillAccelConfig
│   ├── interconnect.py DieLinkConfig, memory_sharing
│   ├── system.py       SystemConfig, evaluate() -> Metrics
│   └── pareto.py       filter_constraints, best_under_budget, pareto_front
└── sxrvgen/         # the analyzer — schema, studies, tables, emit, CLI
    ├── schema.py       DesignPoint: the single source of truth (JSON)
    ├── studies.py      anchors, baseline, node sweep, memory sweep, Pareto, sensitivity
    ├── tables.py       Table -> markdown / CSV
    ├── emit.py         RTL header, reports/generated/*, drift check
    └── cli.py          python -m sxrvgen <command>
```

The rule that makes the split worth having: **`engine` never imports `sxrvgen`**. It has
no opinion about which configuration is interesting, so a study bug cannot corrupt a
coefficient. Conversely `sxrvgen` may not hard-code a process density, a DRAM energy or
a routing factor — those belong to the engine and carry their own evidence labels. The
vendored files are byte-identical to the draft that produced the published anchors, and
`generator/engine/PROVENANCE.md` records exactly that, together with the known
limitations inherited with the code.

## 10.3 The design point: one JSON file, twenty-five fields

`DesignPoint` is a frozen dataclass that serialises to `generator/config/baseline.json`.
It holds only fields that change a decision:

| Group | Fields |
| --- | --- |
| Process and clock | `node`, `freq_derate` |
| Vector core | `cores`, `lanes`, `vlen_bits`, `fma_per_lane`, `arch_vreg`, `phys_vreg` |
| Memory | `mem_gen`, `mem_units`, `mem_efficiency`, `llc_mb` |
| Scalar core and dispatch | `scalar_kind`, `issue_width`, `vec_ports`, `viq_depth` |
| Workload assumptions | `b_per_flop_req`, `s_and_v`, `vl_typical`, `scalar_time_fraction` |
| Physical and packaging | `dff_area_fraction`, `link_kind`, `dies`, `memory_sharing` |

`validate()` rejects a lane count that is not a power of two, a `vlen_bits` that is not a
multiple of `lanes × 64`, a `viq_depth` outside {8, 16, 32}, and a `freq_derate` outside
(0.05, 1.0]. These are the mistakes that produce a plausible-looking number from an
impossible machine; the draft script would have computed them silently.

The baseline is the configuration `reports/00-baseline.md` and `09` settled on:

| Quantity | Value | Note |
| --- | --- | --- |
| Node | 16/14 nm | |
| Cores × lanes | 4 × 8 | 32 lanes per die in total |
| VLEN | 16 384 bit = 256 × 64 bit | SX's vector length, RVV's programming model |
| Registers | 32 architectural, 192 physical | 6 checkpoints per retire group |
| Issue | 1 scalar issue + 2 vector ports, VIQ 16 | the 1i-2p decision |
| Memory | GDDR7-32000 × 4, 16 MB LLC | no HBM |
| Frequency | 1.41 GHz derated | 16/14 nm `fmax` × 0.32 |
| Die | 89.6 mm², 59.3 W, 90.1 GF peak | area matches `reports/09` exactly |

## 10.4 The six studies

Each study is a pure function returning `Table` objects — no printing, no file writes.
That is what lets the tests call them and the emitters reuse them.

| Study | Command | What it establishes |
| --- | --- | --- |
| Anchors | `anchors` | The model still reproduces the published machines. 18 rows, 0 failures. |
| Baseline | `baseline` | The design point in full, with area and power decomposition and the model's own notes. |
| Node sweep | `sweep-nodes` | The best configuration per process node under a 200 W system budget and the 858 mm² reticle. 21 000 points. |
| Memory sweep | `sweep-memory` | Device count, PHY area and memory power needed to hit 0.5 B/FLOP at the baseline peak. |
| Pareto | `pareto` | Non-dominated set over area, power, cost and achieved GFLOPS after the reticle and B/FLOP filters. |
| Sensitivity | `sensitivity` | How far area, power and performance move when the dominant coefficients move. |

### Anchors

The backtest is the contract with the published record. Tolerance is 3% for area and
frequency, 10% for bandwidth, 20% for whole-card power, and 0.1% for the Ara2 lane model,
which is an arithmetic identity rather than a prediction.

| Anchor | Quantity | Model | Measured | Residual |
| --- | --- | --- | --- | --- |
| Ara2, 2/4/8/16 lanes | vector + CVA6, kGE | 2 291 / 3 688 / 6 768 / 14 773 | identical | 0.0% |
| Nanhu, 14 nm | standard cells | 4.27 mm² | 4.27 mm² | 0.0% |
| Nanhu, 14 nm | SRAM | 1.72 mm² | 1.70 mm² | +1.0% |
| Nanhu, 14 nm | frequency | 1.32 GHz | 1.30 GHz | +1.5% |
| SX-6 | die area | 424 mm² | 432 mm² | −1.9% |
| SX-6 | memory bandwidth | 34.0 GB/s | 32.0 GB/s | +6.4% |
| VE10 | die area | 494.6 mm² | 494 mm² | +0.1% |
| VE10 | effective bandwidth | 1 213 GB/s | 1 220 GB/s | −0.5% |
| VE10 | card power | 175 W | 210 W | −16.6% |

Two rows deserve a comment rather than a tighter tolerance. The SX-6 bandwidth is 6.4%
high because the memory generation table rounds a 266 MT/s part to a whole number of
16-bit devices; the VE10 card power is 16.6% low because the measured figure includes six
HBM2 stacks and card delivery, which the die-level model does not. Both are documented in
the table note, not hidden by a widened bound.

The VE10 decomposition table is the second half of that anchor: it reports how much of the
494 mm² the model can actually account for. That share — 54% — is the honest statement of
what the model knows, and it is why the reports put a 2–3× confidence interval on vector
area predictions above 16 lanes.

### What the sweeps now show that the reports asserted

The node sweep is the interesting one because it reports the *binding constraint* rather
than a blank when a node has no feasible point (excerpt; the generated file has all fifteen
nodes):

| Node | Best configuration | Die mm² | System W | GFLOPS | Binding constraint |
| --- | --- | --- | --- | --- | --- |
| 0.5 µm | — | — | — | infeasible | reticle: smallest die 30 947 mm² (36.1×) |
| 0.13 µm | — | — | — | infeasible | reticle: smallest die 2 096 mm² (2.4×) |
| 90 nm | — | — | — | infeasible | reticle: smallest die 1 121 mm² (1.3×) |
| 65 nm | 1 × 16, SDRAM-133 × 24 | 768 | 68.4 | 34.8 | — |
| 45 nm | 2 × 32, DDR2-800 × 16 | 818 | 131 | 156 | — |
| 32/28 nm | 4 × 32, DDR3-1600 × 16 | 698 | 145 | 328 | — |
| 16/14 nm | 16 × 32, GDDR7-32000 × 8 | 841 | 191 | 1 442 | power |
| 7 nm | 16 × 32, DDR5-6400 × 24 | 372 | 169 | 1 606 | — |
| 5 nm | 16 × 32, DDR5-6400 × 24 | 284 | 159 | 1 704 | — |

Three readings. The old nodes fail on the reticle, not on power — the same conclusion
`07-pdk-calibration.md` reaches from the PDK side, now produced mechanically. The 90 nm
entry is the tightest: 1 121 mm² is only 1.3× over the exposure field, which is why that
node is the historical boundary rather than a comfortable starting point. And the modern
nodes are power-bound at 16 cores × 32 lanes, which is a different regime from the
area-bound old ones — the crossover is exactly what the report's "budget scissors" claim
describes.

## 10.5 What the generator emits

Two products, both functions of the design point alone.

### The RTL header

`rtl/sxrv/sxrv_config.svh` carries 20 macros with a banner, the design-point fingerprint,
and a comment on each value:

```systemverilog
`define SXRV_CFG_LANES              8        // lanes per core
`define SXRV_CFG_VIQ_DEPTH          16       // vector issue queue entries
`define SXRV_CFG_DISP_PORTS         2        // vector issue ports (1i-2p)
`define SXRV_CFG_SCALAR_ISSUE_WIDTH 1        // CVA6 stays single issue
```

`sxrv_pkg.sv` includes it and turns each macro into the package parameter it already had:

```systemverilog
`include "sxrv_config.svh"

parameter int unsigned VIQ_DEPTH   = `SXRV_CFG_VIQ_DEPTH;
parameter int unsigned DISP_PORTS  = `SXRV_CFG_DISP_PORTS;
```

The parameters keep their names and their values, so every module, testbench and check
compiles unchanged — the 56 directed checks still pass — but the number now has exactly
one definition. `rtl/sxrv` joins the include path (`+incdir+rtl/sxrv`) in both the lint
and sim flags, which is the only build change.

### The report tables

`reports/generated/` holds one markdown file per study, a CSV per table, a `README.md`
index and a `summary.json` with the metrics and the design point. These are for reading
and for diffing: a coefficient change shows up as a reviewable diff in generated files
rather than as a silent disagreement between a chapter and the code.

## 10.6 The drift check

`make check` now ends with `gen-check`, which recomputes everything and compares it to
what is checked in:

* header: byte comparison, reporting the first differing line;
* each report and CSV: byte comparison against the regenerated text;
* anchors: a non-empty failure list is itself a drift error.

The emitters are deliberately deterministic — no timestamps, no dictionary ordering
leaks, sorted JSON — so byte equality is a legitimate test rather than a heuristic.
`make generator` rewrites the files; `make gen-check` refuses a stale tree; `make
gen-test` runs the 15 unit tests, which cover the anchor contract, the baseline against
`reports/09`, JSON round-trip, rejection of impossible design points, header determinism
and syntax, and both drift directions.

## 10.7 What is generated and what is not

| Artefact | Status | Why |
| --- | --- | --- |
| `rtl/sxrv/sxrv_config.svh` | generated | sizes that both the RTL and the model depend on |
| `reports/generated/*` | generated | every table the model can produce |
| `reports/00`–`09` | hand-written | the argument, the history, the trade-offs; a table is not an argument |
| `generator/config/baseline.json` | hand-edited | the decision, recorded once |
| `rtl/sxrv/*.sv` except the header | hand-written | logic, not parameters |
| `rtl/area/area_budget.csv` | hand-written | measured or published kGE per block, with labels |

The line is intentional: the generator owns *quantities*, the reports own *reasoning*.
A generated number can be wrong, and the report is where that gets argued — which is why
`10` exists rather than the generator writing a chapter.

## 10.8 Known limitations

1. **The engine inherits its draft's gaps.** PCIe PHY and controller modelling is still
   absent, VE10 per-core vector area is still 3.5× below the die-photo estimate, and the
   memory energy model still has one full-channel anchor (DDR3) with the rest extrapolated.
   See `generator/engine/PROVENANCE.md`.
2. **The sensitivity study patches module globals.** `UTILIZATION`,
   `SRAM_REALIZATION`, `POWER_REALIZATION` and the node resolver are replaced inside a
   context manager that restores them in a `finally` block. It is contained, but it is
   still mutation of shared state; if the engine ever gains a coefficient-object API the
   patch should be replaced by an argument.
3. **`check` compares text, not semantics.** A reordered column list fails the check even
   if the numbers are right. That is the deliberate trade: strict is cheap to explain.
4. **The sweeps are a grid, not an optimiser.** 21 000 points at 32-lane resolution will
   miss a configuration that is better only at 24 lanes. The Pareto front is consequently
   a lower bound on what the design space contains.

## 10.9 Next

* Add a `--budget` and `--b_per_flop` flag pass-through so the two sweeps can be re-run
  for a 150 W card or a 1.0 B/FLOP target without editing code.
* Emit the custom-opcode map from `reports/09` the same way, so the encoder table in
  `sxrv_pkg.sv` gains a single definition before it is frozen for P1.
* Feed `rtl/area/area_budget.csv` into the engine as a delta so the integration budget and
  the die model are compared instead of merely co-existing.
