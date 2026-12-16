# SX-RV design reports

This directory holds the English edition of the SX-RV architecture study: five parts,
seventeen chapters, plus nine engineering reports, redistributed into fifteen files —
fifteen chapter reports plus a parameter baseline. The text is a top-down argument, not a chronological log — each part supplies the
quantitative constraints the next part spends.

The set was reorganised from the Chinese working document of the same revision. Repetition
introduced during the original iterative study has been removed; where an early figure is
kept for its historical thread (the old global routing factor 4.4, the 2.47× generation
ratio, the "V-shaped" error claim, 32-lane single-core sizing), it is labelled as superseded
and the calibrated value is cross-referenced.

## Index

| File | Chapters | What it answers |
| --- | --- | --- |
| [`00-baseline.md`](00-baseline.md) | — | The calibrated parameter table, six design decisions, four open questions, confidence rules. The authoritative numbers. |
| [`01-lineage-and-isa.md`](01-lineage-and-isa.md) | 1–3 | Which SX invariants survive thirty-five years; how RVV 1.0 carries them; what Aurora teaches about write policy, bandwidth ladders and register organisation. |
| [`02-microarchitecture.md`](02-microarchitecture.md) | 4–5 | Why the default tile is 8 lane × 4 cores; the Ara2-calibrated area model and iso-area scan; chaining, dual-source group forwarding, early WAR release, the T1 reference. |
| [`03-memory-isolation-and-scalar-core.md`](03-memory-isolation-and-scalar-core.md) | 6–7 | HBLSU/HOLSU split by access pattern; the MMU–coherence–address-rate trilemma and how the AP stays a first-class execution environment; why one issue plus two vector ports is enough, and what an out-of-order core actually costs. |
| [`04-memory-matrix-and-prefill.md`](04-memory-matrix-and-prefill.md) | 8–9 | Dropping HBM: DDR5, LPDDR5X, GDDR7 trade-offs; three target configurations; matrix and low-precision datapaths; the Transformer Prefill increments and their measured cost and benefit. |
| [`05-generator-and-node-sweep.md`](05-generator-and-node-sweep.md) | 10–11 | The `sxrv` generator's structure and coefficients; anchor backtests on SX-6 and VE10; the fifteen-node sweep and the frequency-derate migration. |
| [`06-memory-pareto-and-multidie.md`](06-memory-pareto-and-multidie.md) | 12–13 | Memory-generation sweep, PHY area and power, four-objective Pareto front, and what multi-die really costs once yield, SerDes PHY silicon and communication overhead are counted. |
| [`07-pdk-calibration.md`](07-pdk-calibration.md) | 14–15 | Seven open PDKs, the SX-4 eight-chip teardown, reverse-solving the routing coefficient to 2.00–2.27, and the 38% flip-flop penalty that pulls 32 lanes back to 16. |
| [`08-roadmap-risks-and-open-items.md`](08-roadmap-risks-and-open-items.md) | 16–17 | Target-configuration estimate, P0–P4 gates, three-layer verification, risk list and the three measurements that must happen next. |
| [`09-cva6-1i2p-integration.md`](09-cva6-1i2p-integration.md) | 18 | The 1i-2p CVA6 integration: five boundaries and six anchors, the CV-X-IF contract, rename/VIQ/dispatch rules, the commit and fault model, the area budget and what the 56 directed checks prove. |
| [`10-generator-analyzer.md`](10-generator-analyzer.md) | 19 | The `generator/` tree: vendored model vs analyzer, the six studies, the emitted RTL header and report tables, and the drift check that keeps them consistent. |
| [`11-ppa-infrastructure.md`](11-ppa-infrastructure.md) | 20 | The `ppa/` tree: the two container images, the ASIC and FPGA flows, the measured kGE of every RTL block, the RISC-V core registry, and the two RTL defects the flows found. |
| [`12-cva6-regression.md`](12-cva6-regression.md) | 21 | The `regression/` tree: nine stages against the pinned CVA6 commit, why lint and simulation use different targets, the Verilator 5.032 vs 5.050 drift, the newlib `ecall` trap behind `hello-original_0`, and what the CV-X-IF-carrying configurations do and do not prove. |
| [`13-phase1-rtl.md`](13-phase1-rtl.md) | 22 | The Phase 1 RTL: the banked VRF, the lane and both FP datapaths, the VFU, the unit-stride HBLSU with its latency-injectable memory model, the FU-agnostic core, the measured 146 checks and two honest cycle numbers, the twelve defects that only building it could find, the area ledger split into integration and execution, and the list of what Phase 1 deliberately does not do. |
| [`14-operand-collector-and-tail.md`](14-operand-collector-and-tail.md) | 23 | The Phase 2 lane and the indexed path: the register-rotated bank hash, the four read ports, the operand collector that captures partial operands and cannot livelock, the tail merge that turned a documented limitation into an enforced check, the measured 0.56 cycles per element of the vector, what 312 kGE of read ports bought, the gather/scatter unit whose page-tagged walk merges by construction (1 request for 128 elements in one page, 8 for eight pages), the AXI master it now shares with the unit-stride unit, the ten defects of the rewrite and the eight corrections the indexed unit forced on the earlier reports. |
| [`15-correctness-audit-and-m0.md`](15-correctness-audit-and-m0.md) | 24–37 | The correctness audit and M0 closure: the ten defects verified against the RTL (register leak under backpressure, tail-merge RAW, a faulting commit, the `funct3 = 111` collision, missing `vl`, non-standard AXI byte lanes, a wrapping barrier), what each fix changed, the standard RVV subset that replaced the private encoding space, the milestones, research questions, benchmark set and generator work that follow. Section 15.10 closes the next four items and reports the regression that pass found in its own predecessor: the barrier is now derived from queue age instead of latched (so any number of `fence.v` in flight is correct), fault recovery is one whole-queue transaction, strided and masked memory forms reject at decode until the units implement them, and the HOLSU grew `X[rs1] + offset` and a `vl` bound — 381 checks, with the defect-injection runs that show each new check fails against the old RTL. Sections 15.16–15.18 measure the FP path: one element per lane-cycle, exception flags at the core boundary, and a rounding-mode side band that faults where the macro cannot honour the request. Sections 15.20–15.25 make the element width a parameter and land SEW 32 end to end — 493 checks, an SEW-32 program agreed with Spike element for element, and two packed binary32 results per lane-cycle measured against one binary64 result, plus the two latent conversion defects (in the macro-cell and in its own testbench) that the packed path exposed. Sections 15.26–15.29 finish masking: the tail copy under renaming, masked stores, masked loads, and then the correction the review forced — the mask register is a *packed bit vector* at every SEW (bit i is element i, not a flag in the low bit of a SEW-wide element), a masked load's bursts are the runs of beats the mask actually selects so a cleared element is never the reason for an access, and agnostic elements are written as ones rather than left holding whatever the fresh physical register had — 553 checks, including 27 that probe the layout bit by bit. Sections 15.31–15.32 answer the review of that work: one sequential owner per register (a new `make drivers` check, because Verilator accepts two `always_ff` on the same signal), an AR payload lock for an arbiter whose run set can now re-enter, and the honest boundary of beat-granular masking — then a deadlock that turned out to be in the testbench, where a masked ARREADY let the memory model accept a burst the unit had been told was never taken. Section 15.33 closes §15.30's first item: the sequencer exports the one kill (its own fault recovery included), the core closes both lane ports on the edge it arrives, the lane closes its compute write port, and the HBLSU quiesces instead of resetting — a presented address is not withdrawable, so a killed load keeps absorbing its accepted bursts and retires without writing a granule. Then §15.34 closes item 2: a store writes only when nothing older can take it back, expressed as a grant that names the queue head and latched against `(idx, gen)` in both memory units, with the deadlock argument stated and an injection that fails exactly the six gate checks. Section 15.35 then implements mask-undisturbed (item 3) rather than refusing it: the completion engine that already copied an undisturbed tail now selects between vta and vma per half, `mask_ok` disappears, and `sxrv_reads_vd` learns that a `vma = 0` masked load reads its destination — a control case with `vma = 1` promptly caught the testbench reading the wrong register. Section 15.36 closes the two CSR gaps that are arithmetic in this datapath: a vector instruction under vill is now an illegal instruction with the instruction word in tval (raised through the queue's own immediate-fault path, so it looks exactly like a unit fault), and `vsetvli x0, x0` keeps vl instead of taking VLMAX. Section 15.37 closes item 5: FMA admission became a credit (`queued + in flight <= depth`) with `PIPE_REGS` a parameter, exercised by a second instance in the FPU bench under a 40-cycle burst — and the honest note that this fpnew configuration stays latency-0 even with `PipeRegs = 2`, so the overrun branch is implemented but not yet demanded. Section 15.38 then closes M1.3, the last open item of §15.30: the vector core stops being driven by a SystemVerilog instruction stream and runs a program built by `riscv64-unknown-elf-gcc -march=rv64gcv` on the *patched CVA6* with the sequencer inside it — a new `soc/sxrv_c64a6` target, the backend extracted from `sxrv_core` into `sxrv_backend` so both builds run the same units, a two-master AXI memory (64-bit for the core, the die's 512-bit for the vector unit, one array), and `make soc-sim`, which passes 20 checks including the two result arrays, one cycle of same-cycle dual dispatch, and a drained queue. The section is mostly about the four defects the first run found and no unit bench could: a non-writing coprocessor operation never becomes valid in CVA6's scoreboard (fixed at the protocol layer with an immediate `we = 0` acknowledgement, and the commit-stage hack it replaced removed), the operand side band captured while the source read was still stalled (the HBLSU's own alignment assertion caught it), `use_pc` used as a spare bit when it selects the PC as operand A, and a linker that put `.text` 176 bytes above the load address. Two open defects are recorded, not worked around: a two-register leak in the RAT retirement path, and the absence of coherency between a write-back D$ and a separate vector master — including the regression that marking the data area uncached through the PMA hangs the core's load unit after eleven commits. 635 checks in `make check`, plus 40 / 51 / 41 in `make sim-fpu`, 59 in `make sim-shim` and 20 in `make soc-sim`. |
| [`generated/README.md`](generated/README.md) | — | Generated tables, CSV and `summary.json`; produced by `make generator`, never edited by hand. |
| [`figures/README.md`](figures/README.md) | — | Figure inventory and the data each figure needs. |

## How to read the numbers

Every quantitative claim carries one of five confidence labels — `measured`, `published`,
`interpolated`, `extrapolated`, `assumed`. The classification is not decoration: the
sensitivity study in `06` shows that the area prediction is dominated by the routing
coefficient, the power prediction by DRAM energy per bit, and the performance prediction by
the frequency derate, and those three have very different evidence quality.

Two rules apply without exception:

1. **Anchor beats formula.** Where a measured point exists (Ara2 kGE per lane, VE10 die
   area, SX-6 die area, ASAP7 density), the model reproduces the anchor exactly and only
   interpolates between anchors.
2. **A cross-standard comparison is wrong by construction.** DRAM energy per bit is quoted
   either per chip or per full channel; the two differ by roughly 40% for HBM and by more
   for GDDR. The model uses the full-channel convention throughout and does not mix.

## Superseded figures still visible in the text

| Early figure | Status | Calibrated value | Where settled |
| --- | --- | --- | --- |
| Global `DIE_OVERHEAD = 4.4` | superseded | 2.00–2.27 node-dependent, with `f_dff = 0.38` | `07-pdk-calibration.md` |
| `0.38` as an area multiplier | reinterpreted | density multiplier: 0.38 × 95 = 36.1 vs 36.7 measured | `07-pdk-calibration.md` |
| 2.47× density per generation | superseded | 1.91× (0.13→0.055), 2.73× (0.055→0.007) | `07-pdk-calibration.md` |
| 7 nm model error "1.34× high" | corrected | 1.006× (ASAP7 Liberty 11 431 vs model 11 500) | `07-pdk-calibration.md` |
| "V-shaped" error curve | corrected | anchored at both ends, 2–3× adrift in the middle | `07-pdk-calibration.md` |
| DFF/NAND2 = 2.50 at 7 nm | corrected | 3.33 (Liberty); 5.33–5.80 at older nodes | `07-pdk-calibration.md` |
| 32-lane single core as the default | superseded | 8 lane × 4 cores default, 32-lane single core as an option | `02-microarchitecture.md` |
| 2-issue or 4–6-wide out-of-order scalar core | superseded | 1 issue + 2 vector issue ports; upgrade only if measured f_s > 3% | `03-memory-isolation-and-scalar-core.md` |
| Multi-die "linear area, 5.8–8.1% cost premium" | superseded | die-split is 14.9–45.0% *cheaper* at 32/28 and 16/14 nm, 8.0–13.5% dearer at 7/5 nm | `06-memory-pareto-and-multidie.md` |
| SX-6 −17.4% / VE10 +9.1% die-area residual | calibrated | −1.9% and +0.1% (54% of the VE10 die now explained) | `05-generator-and-node-sweep.md` |

## Figures

The source revision referenced fifteen figures. None of the assets exist in this tree yet;
[`figures/README.md`](figures/README.md) lists each one with the caption it must carry and
the data series it needs. Prose in the reports does not depend on the images.
