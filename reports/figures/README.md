# Figure inventory

No figure assets exist in this tree yet. The reports are written to stand without them; this page
records what each figure must show, so that producing them later is mechanical rather than
archaeological.

Conventions for whoever draws them: vector output (SVG plus a 2× PNG), 16:9 or 3:2, one idea per
figure, every axis labelled with units, and the data series listed below — no decorative series.
Where a caption states a ratio, the figure must annotate the two numbers that produce it.

| # | File | Caption | Data the figure needs | Report |
| --- | --- | --- | --- | --- |
| 1 | `f01_system.svg` | SX-RV system structure: the CP domain reproduces the control processor's duties, the AP domain does the vector work | block diagram: 4 × RV64GC + Linux/LLVM on the CP side; AP scalar core + 8-lane unit + vector L2 + 4 MB SPM + memory controllers; CXL.mem link, doorbell and descriptor ring | 02 |
| 2 | `f02_vector_unit.svg` | Vector unit microarchitecture (16-lane example): the instruction queue tracks dependencies per element group, four pipes advance different instructions at once | block diagram with 8-entry VIQ, group-valid bitmap, operand collectors, four pipe classes, VRF banks, permutation unit | 02 |
| 3 | `f03_evolution.svg` | Thirty-five years in two curves: peak per CPU rises ~240×, main-memory bandwidth per FLOP falls to about 1/16 | two series over 10 generations: peak GFLOPS/CPU, B/FLOP; data in the Chapter 1 table | 01 |
| 4 | `f04_issuerate.svg` | Issue rate and start-up cost determine FPU utilisation | U against VL for L = 4/8/16/32 at w = 1 and 2, with s = 0 and s = 4; mark the knees VL\* = 16…256 | 02 |
| 5 | `f05_isofpu.svg` | The same 32 FPUs, distributed differently | achieved throughput against area for (32,1), (16,2), (8,4), (4,8), (2,16); annotate 88% and 100% utilisation points | 02 |
| 6 | `f06_memory.svg` | After HBM: bandwidth and balance for DDR5, LPDDR5X and GDDR7 | peak and effective GB/s, data pins, GB/s per pin, capacity, cost per GB for the five options plus HBM2 | 04 |
| 7 | `f07_chaining.svg` | Chain slot, flexible chaining, and the Cray-2 penalty | three timeline diagrams: Cray-1 `VL + LCST + ACST + MD`, X-MP flexible start, Cray-2 `3·VL + LD + AD + MD` | 02 |
| 8 | `f08_supply.svg` | Supply ratio ρ = (S+V)·L/VL: what sets the scalar core's required width | ρ isolines over VL ∈ [16, 256] and L ∈ [4, 64] at S+V = 7; shade w = 1 and w = 2 regions | 03 |
| 9 | `f09_feasible.svg` | Configurations A/B/C against Aurora in the compute–bandwidth plane | peak FLOPS against effective bandwidth with 0.5/1.0/2.0 B/FLOP isolines; Aurora at 2.15 TF / 1.22 TB/s | 06 |
| 10 | `f10_node_sweep.svg` | Fixed 200 W and 858 mm²: the best achievable configuration per node | achieved GFLOPS, area, cost and B/FLOP per node, 45 nm → 5 nm | 05 |
| 11 | `f11_memory_generation.svg` | Same bandwidth, different device counts: PHY area and memory power | devices needed, PHY mm², memory W, die W for the eight generations at 0.5 B/FLOP | 06 |
| 12 | `f12_pareto.svg` | Four-objective Pareto front, 32/28 nm to 5 nm | area, power, cost and achieved GFLOPS for the 74 front points; annotate 852 GF (16×16 and 8×32) and the memory-generation steps at 426/852/1704 GF | 06 |
| 13 | `f13_scalar.svg` | Scalar resources: what ρ demands, and what an out-of-order core costs | left: ρ table; right: area and power share of CVA6 versus Nanhu-class at 8 and 32 lanes | 06 |
| 14 | `f14_min_unit.svg` | Pareto front under the minimum-unit accounting | (a) per-node fronts of die area against achieved GFLOPS; (b) lane-complexity sensitivity 1.0 → 0.35 at 0.35 and 0.5 μm; (c) minimum unit against monolithic 8-core per node | 06 |
| 15 | `f15_multidie.svg` | What multi-die really costs: scaling efficiency, the crossbar square law, board footprint | (a) private vs shared efficiency to 32 dies; (b) interconnect/silicon ratio to 128 dies on log axes; (c) board cm² per node | 06 |
| 16 | `f16_libraries.svg` | Seven libraries, re-sorted: ASAP7 matches the model on the Liberty accounting, mid-nodes float 2–3× | measured density per library with model density overlaid; annotate 1.13 / 2.18 / 2.96 / 1.01 | 07 |
| 17 | `f17_recheck.svg` | Re-validation: the flip-flop accounting pulls 55 nm back to 130 nm and 32 lanes back to 16 | die area against lanes at densities 595 / 265 / 205, with the 858 mm² reticle line drawn | 07 |

Figures 16 and 17 were numbered 18 and 21 in the original study; figure numbering elsewhere follows
this table.

## Data sources

Everything above is reproducible from the tables in the reports — no external data set is needed
except the published SX and Aurora specifications already transcribed. When the `sxrv` package
lands, `make_figs6.py` should generate 10–15 directly; 3, 7 and 1 are diagrams and stay hand-drawn.
