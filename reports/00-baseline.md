# 00 — Baseline parameters, decisions, open items

This file is the contract between the prose and the decision record. If a chapter quotes a
*parameter* that disagrees with this page, this page is right and the chapter is stale; if a
*computed* number disagrees with [`generated/`](generated/README.md), the generated table is
right and this page needs the correction.

Revision note: the values below are the final calibrated set. They were produced by the
`sxrv` generator once the routing coefficient, the flip-flop share and the DRAM energy
convention were reconciled against open PDKs and two silicon anchors (SX-6, VE10). Early
figures that still appear in the narrative for continuity are marked *superseded* at first
mention.

> **Where the numbers now live.** This page is the human record of the decisions; the
> machine copy is `generator/config/baseline.json`, and the tables recomputed from it are
> in [`generated/`](generated/README.md). The RTL sizes come from the same design point
> via the generated `rtl/sxrv/sxrv_config.svh`. If this page and the generated tables
> disagree, the generated tables are right — and `make gen-check` fails until this page is
> corrected. See [`10-generator-analyzer.md`](10-generator-analyzer.md).

## 1. Calibrated parameter table

| Topic | Early figure | Calibrated figure | Settled in | Nature |
| --- | --- | --- | --- | --- |
| Routing coefficient `die_overhead` | global 4.4 | node-dependent: 2.23–2.27 for 0.5–0.13 μm, 2.20–2.04 for 90–22 nm, 2.00 for 16/14–5 nm, used together with `f_dff = 0.38` | ch. 42 + `sxrv` code | back-solved and implemented |
| The 0.38 multiplier | area discount | **density** discount: 0.38 × 95 = 36.1 against 36.7 measured, 1.6% apart | ch. 42 | reinterpretation |
| Density ratio per generation | 2.47× | 1.91× (0.13 → 0.055 μm), 2.73× (0.055 → 0.007 μm) | ch. 44 | measured |
| 7 nm model error | 1.34× too large | 1.006× (ASAP7 Liberty 11 431 vs model 11 500 kGE/mm²) | ch. 44 | corrected |
| Error shape | V-shaped | anchored at both ends, floating in the middle: 1.13 (0.13 μm), 2.18 (0.055), 2.96 (0.045), 1.01 (0.007) | ch. 44 | reinterpretation |
| Flip-flop area share `f` | not modelled | 38% — `dff_area_fraction = 0.38`, combined with per-node DFF/NAND2 to get effective logic density | ch. 41 + `sxrv` code | new, implemented |
| 7 nm DFF/NAND2 | 2.50 (LEF) | 3.33 (Liberty); 5.33–5.80 at older nodes, written into `nodes.py` | ch. 44, 45 | corrected, implemented |
| SRAM density | suspected underestimate | model value 49 sits between measured 43.0 and 57.6 — **not** an error source | ch. 43 | falsified |
| Three-generation area margin | 1.65 / 1.67 / 3.1 | 2.07 / 2.30 / 2.05 | ch. 42 | numbers |
| SX-6 / VE10 die backtest | SX-6 −17.4%, VE10 +9.1% (at `DIE = 4.4`) | SX-6 424.0 mm² (432 measured, −1.9%); VE10 494.6 mm² (494 measured, +0.1%, 54% of the die explained) | ch. 26, 42 | calibrated, implemented |
| Vector unit scale | 32-lane single core | 8 lane × 4 cores default; 32-lane single core as the long-vector option | ch. 13 | structure |
| Chaining granularity | group of 8 elements | group of **L** elements — one cycle of production | ch. 13 | structure |
| Scalar core | 2-issue, or 4–6-wide out-of-order | 1 issue + 2 vector issue ports; upgrade only when measured f_s > 3% or ρ exceeds the issue width | ch. 13, 24, 30 | structure |
| Address generation | one AGU per lane | 16 elements/cycle of addresses + 32 elements/cycle of data; gather counted at half rate | ch. 13 | structure |
| Interconnect hierarchy | above 16 lanes | above **8** lanes; a flat 32-lane crossbar costs 27.6% more | ch. 13 | structure |
| Forwarding and WAR | group forwarding; release on commit | dual-source forwarding from VFU exit into the operand queue; WAR released when the operand **leaves** the queue | ch. 23 | microarchitecture |
| Chaining window | 2 entries | 8 entries (+0.12 mm² at N28) | ch. 23 | microarchitecture |
| LSU partition | by read/write | by **access pattern** — unit-stride and indexed each get a path | ch. 23 | microarchitecture |
| Cross-lane exchange | scattered across lanes | its own central Permutation Unit level | ch. 23 | microarchitecture |
| 0.5 μm feasibility | infeasible on that budget | infeasible under **both** conventions (1 201 mm²): one core plus its storage already exceeds the reticle | ch. 34 | strengthened |
| 0.35 μm feasibility | infeasible | minimum-unit equivalent single core 715 mm² fits the reticle (the real SX-4 used 8 vector chips per CPU, 37 chips per CPU module) | ch. 27.8, 32 | corrected |
| Object of the reticle constraint | whole machine | single die; the system constraints are board footprint and system power | ch. 34 | definition |
| Multi-die cost | linear equal-area split, 5.8–8.1% dearer | with inter-die SerDes PHY silicon, seal ring, negative-binomial yield and communication overhead (92% efficiency at 8 dies): die-split is **14.9–45.0% cheaper** at 32/28 and 16/14 nm, only 7/5 nm is 8.0–13.5% dearer; shared memory is cut to 36% | ch. 32–34 + code | conclusion changed |
| Out-of-order core area share | 3% → 34% | 81% at 8 lanes, 48% at 32 lanes (including 2 MB private L2) | ch. 31 | numbers |
| Memory power | constraint had been bandwidth | constraint shifts to power: GDDR7 ×4 draws 51.2 W, six times the 8 W vector dynamic power of the same configuration | ch. 31 | numbers |
| Ara2 lane convention | counted as a total | counted as a **per-lane increment** (612 / 617 / 626 / 573 kGE), interpolated, then multiplied by the lane count | ch. 31 | convention |
| Old-node lane complexity | no such parameter | `lane_complexity` is a first-class parameter: default 1.0, 0.5 for 1990s designs (omitting it overestimates by 30–60%) | ch. 34 | parameter |
| GF180 5 V density | none | 91.1 (7-track) / 70.9 (9-track); DFF/NAND2 = 5.80 / 5.60 | ch. 45 | measured |
| ASAP7 area convention | LEF and Liberty mixed | LEF is 33.3% larger than Liberty; only this library splits. IHP, GF180, sky130 and ICsprout agree bit-for-bit | ch. 44, 45 | measured |

Chapter numbers in the last two columns follow the original study. Chapters 41–45 of that
numbering are folded into [`07-pdk-calibration.md`](07-pdk-calibration.md); chapters 24–34
into [`03`](03-memory-isolation-and-scalar-core.md) and
[`06`](06-memory-pareto-and-multidie.md).

## 2. Design decision record

Six choices below are not number corrections. They were argued into place and they constrain
everything downstream.

1. **Chaining window 2 → 8 entries.** Cost is negligible (+0.12 mm² at N28, VLEN = DLEN =
   1024); the benefit is chained-execution hit rate, which is exactly the failure mode of a
    narrow window.
2. **Split memory access by pattern, not by direction.** Indexed and unit-stride are already
   different opcodes, so the split is free at the ISA level; constant-stride and unit-stride
   share a datapath, so they need an extra distinction — not read/write.
3. **MMU, coherence and address-generation rate cannot all hold.** Resolved by pattern:
   HBLSU drops per-element TLB but keeps segment/large-page IOMMU protection, HOLSU relies
   on explicit fences and scalar synchronisation. This preserves the Chapter 1 boundary —
   the AP is a first-class execution environment, not a kernel-offload device.
4. **Gather area grows super-linearly with lane count.** Keep VLDU/VSTU under a separate
   constraint in every sweep; never carry the FMA per-lane increment across to them.
5. **Stride coalescing is the differentiation point.** No open RVV implementation does it
   (Ara, XiangShan, T1 and Saturn all rely on a segment buffer); it stays on the roadmap as
   a named capability gap to close.
6. **T1's area and frequency results must always be qualified.** Their artifact depends on a
   non-public PDK; the numbers are not reproducible by a third party.

## 3. Open items

| # | Item | Why it is open | What closes it |
| --- | --- | --- | --- |
| 1 | First-silicon lane count | 8 cores × 32 lanes (179 mm² / 66.5 W) and 16 cores × 16 lanes (170 mm² / 67.5 W) are near-equivalent on the Pareto front | The measured VL histogram from the simulator; the two differ only in short-vector behaviour |
| 2 | Background vector register window | 32 architectural registers against Aurora's 64 is a real gap; LMUL = 8 does not add capacity | Spill-counter measurement (ANALYZER-style); add only above threshold |
| 3 | Cross-lane forwarding wire cost | Ara-Opt forwards only within a lane; a cross-lane network has not been costed | A placed-and-routed experiment at 8 and 16 lanes |
| 4 | PCIe PHY / controller model | Explicitly out of scope for this revision | An x8/x16 SerDes generation table |

## 4. How to change a number

1. Change it in the generator, not in prose.
2. Re-run the anchor backtest; any movement in the SX-6 (−1.9%) or VE10 (+0.1%) residual
   invalidates the change until explained.
3. Update this table first, then the chapter that quotes it.
4. If the change touches `die_overhead`, `f_dff` or the DRAM energy convention, the
   sensitivity table in [`06`](06-memory-pareto-and-multidie.md) must be regenerated —
   those three parameters dominate area, power and performance respectively.
