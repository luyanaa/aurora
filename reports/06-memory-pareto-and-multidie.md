# 06 — Memory sweep, Pareto front, and the true cost of multi-die (Chapters 12–13)

*Two chapters that connect the models. The first wires memory controllers and PHY area into the
area model, then asks what the four-objective front looks like. The second drops the assumption
that eight cores share one die — which is the assumption that made 0.5 μm look impossible.*

## Chapter 12 — Memory generations, four-objective Pareto, scalar-core resources

### Methodology: activity counts times reference energy

Odajima, Kodama and Sato (RIKEN, COOL Chips 21 and Arm Research Summit 2018) evaluated Arm SVE
vector length with a workflow worth borrowing: gem5 for instruction-level simulation emitting
FPU access counts, cache hit rates and the hardware configuration; McPAT converting process
rules and ITRS data into energy per operation, multiplied by the activity counts, with area as a
by-product.

Two details matter. McPAT supports scalar instructions only, so they added SVE: energy is
`{FPU accesses} × {vector elements} × {reference energy}` — an activity-times-unit-energy
decomposition that reflects workload differences far better than a single per-lane wattage. And
their configuration was explicit: 45 nm, 2 GHz, single core, 32 KB L1, 2 MB L2, two integer and
two floating-point pipes, one load and one store, fetch width 3, out-of-order resources IQ 64,
ROB 64, LQ 16, SQ 16, 96 physical vector registers, leakage ignored, area compared
proportionally.

Our equivalent is Verilator or Spike plus an area/energy model: Spike for activity counts first,
Verilator to add cycle-level stalls later.

### The useful trick: control hardware with throughput, not register width

They built three configurations: LEN=4 (512-bit registers, 512-bit datapath), LEN=8 (1024-bit
both) and **LEN=8 half** — 1024-bit registers with a 512-bit datapath, issuing a 1024-bit
instruction every other cycle (a one-cycle delay inserted in gem5). Peak throughput and hardware
resources then vary independently.

|  | LEN=4 | LEN=8 half | LEN=8 |
| --- | --- | --- | --- |
| Register width | 512-bit | 1024-bit | 1024-bit |
| FPU throughput | 512-bit/cycle | 1024-bit / 2 cycles | 1024-bit/cycle |
| Peak performance ratio | 1 | 1 | 2 |
| FPU + register area ratio | 1.00 | 1.10 (COOL Chips) / 1.25 (Arm Summit) | 1.95 |
| Whole-core area | baseline | +10% | +38% (FPU + registers +95%) |

> **Register capacity is cheap; datapath width is expensive.** Doubling register capacity costs
> 10–25% of area; doubling the datapath costs 95%. In our terms, VLEN is "how many elements one
> instruction covers" and DLEN is "how many elements per cycle"; the two must be decoupled, and
> VLEN should be raised first.

But there is a counter-constraint: physical register count cannot be skimped. In the same work,
96 versus 192 physical vector registers widened the gap between LEN=8 half and LEN=8 from 14.8%
to 31.5% — the same point as Aurora's 64 architectural / 192 physical. **Widening VLEN requires
renaming depth to match.**

### The area model is affine, not proportional

Their FPU area formula is `{8.47 + 8.47 × 0.8 × (VL − 2)} / 2 / 10⁶ × α` against McPAT's
predefined `8.47 / 2 / 10⁶ × α`. Area is therefore **affine** in vector width: a fixed term plus
a marginal cost of about 0.8× the baseline per unit of VL.

Two consequences for sweeping. Narrow configurations always look bad per element — that is the
fixed term, not a design flaw. And going from 2 to 4 units is cheaper at the margin than 4 to 8.
This is the same phenomenon as Ara2's "scalar core constant at ~900 kGE, lane constant at
~600 kGE" — two independent data sets agreeing.

### Two benchmarks, two different verdicts

- **N-body (N=512, TIME_STEP=1, latency-bound).** LEN=4 caps FPU utilisation at 43.9% — the pipe
  is not fed. LEN=8 half is 43% faster than LEN=4 at 20% lower energy. Vector length pays here.
- **Stream Triad (N=25600, bandwidth-bound).** Vector length has no effect on performance at
  all, and LEN=8 half's energy matches LEN=8. Vector length does not pay here.

The conclusion is procedural: **do not use STREAM to argue about VLEN, and do not use N-body to
argue about bandwidth.** The verification matrix needs one of each — a latency-bound kernel for
vector length and out-of-order resources, a bandwidth-bound kernel for memory and LLC.

### Memory-side area anchors

Public data is far thinner than on the vector side:

| Component | Area | Note |
| --- | --- | --- |
| One DDR5 PHY | ~2–4 mm² (Intel 4 / 7 nm class) | a full DDR5 channel contains two 32-bit subchannels, so two PHY instances |
| HBM2 PHY | ~7.2 mm² (6 × 1.2 mm) | from a Samsung generation comparison; identical pin count on both sides |
| HBM3 PHY | ~24 mm² (8 × 3 mm) | same source |
| Standard HBM4 PHY | ~32 mm² (8 × 4 mm) | data I/O doubling from 1 024 to 2 048 pins drives the 4×+ growth |
| Custom HBM4 D2D interface | ~12.75 mm² (8.5 × 1.5 mm) | ~60% smaller than a standard HBM4 PHY |
| x8 PCIe controller + PHY | ~54% of one DDR controller + PHY | inferred from AMD Rome and Intel Golden Cove die shots |

Two readings. **Memory PHY area grows faster than vector area**: HBM2 to standard HBM4 is over
4×, while vector area is linear in lanes — so at the high end memory eats the area budget.
**DDR5 PHY area is manageable at advanced nodes**: 4–8 mm² per channel, 32–64 mm² for eight
channels, the same order as configuration C's 92 mm² of vector datapath but not dominant —
consistent with GDDR7 reaching 83% of HBM2 bandwidth on a quarter of the pins.

### A real vector chip as the PPA anchor

VE Type 10B is the only vector chip with complete public data: 16 nm FinFET, 4.8 G transistors,
14.96 × 33.00 mm ≈ 494 mm², 8 cores, 1.4 GHz, 2.15 TFLOPS double precision, 1.22 TB/s, 16 MB
LLC, six HBM2 stacks, 3.0 TB/s aggregate LLC bandwidth. Measured card power: DGEMM ≈ 210 W,
STREAM ≈ 200 W, HPCG ≈ 215 W, all under 300 W.

Three density figures follow: **4.35 GFLOPS/mm², 2.47 GB/s per mm², about 10 GFLOPS/W** (the
last two already include six HBM2 PHYs and 16 MB of LLC). These are the reference for the three
configurations: if our estimates land in the same order or better, the model is credible.

### The feasible region of compute and bandwidth

Placing configurations A/B/C and Aurora on the same plot — peak FLOPS against effective
bandwidth, with B/FLOP isolines — shows all three landing at 1.6–2.1 B/FLOP while Aurora
measures 0.50–0.57. **Once GDDR7 is chosen, memory stops being the constraint and area and power
become it.** At 0.5 B/FLOP, config C's 1 306 GB/s could support 2 612 GF — 3.2× the 819 GF it
has.

That changes the optimisation target. Chapter 8's "memory decides lane count" holds on DDR5,
where 32 lanes × 8 cores gives 0.42 B/FLOP; on GDDR7 ×12 the pressure moves to area and power,
so the Pareto sweep should focus on how lane count, core count and the scalar core divide a fixed
area budget.

### Four-step Pareto flow

1. **Calibrate single-core vector PPA.** Activity counts from the simulator (FPU accesses, VRF
   reads/writes, LSU transactions), energy as activity × elements × unit energy, area from Ara2's
   kGE model plus the affine VLEN term.
2. **Add memory controllers and PHY.** Use the anchors above; PHY power per GB/s is not
   publicly reliable — ask the vendor.
3. **Three-axis grid sweep** over (cores n, lanes L, channels C), computing area, power, peak
   FLOPS, sustained STREAM bandwidth and B/FLOP. Drop anything below 0.5 B/FLOP, then take the
   area-performance and power-performance fronts.
4. **Validate with two benchmarks** — latency-bound (N-body class) for VLEN and out-of-order
   resources, bandwidth-bound (Stream Triad class) for memory and LLC.

The objective must be sustained performance, not peak FLOPS. Stream Triad already shows that
bandwidth-bound kernels are insensitive to vector length; optimising peak FLOPS drives the front
straight toward more lanes while real workloads (STREAM, HPCG, sparse) are decided by bandwidth.

### Numbers you must obtain yourself

- GDDR7 PHY area and energy per GB/s at the target node (only DDR5 and HBM anchors exist).
- The kGE-to-mm² factor at the target node (this chapter uses 2 430 kGE/mm² reverse-engineered
  from VE10 at 16 nm).
- Vector register file density and dynamic energy at the target node (whether Ara2's kGE
  includes VRF SRAM must be confirmed).
- Out-of-order scalar core area and power at the target node (whether Nanhu's 5 W includes L2
  must be confirmed, and 14 nm must be converted).

### Generation table and the energy convention

Fourteen generations from SDRAM-100 (1993) to DDR5-6400 (2022) and GDDR7-32000 (2024). Energy
per bit splits into a DRAM core term and a channel I/O term:

```
e_bit = e_core,ref · (f_DRAM / f_ref) + 0.25 · C_bus · Vdd² · k_io
```

with `e_core,ref` anchored at 64 pJ/bit on DDR3 (f_ref = 0.065 μm); adding 5.6 pJ of I/O
reproduces Malladi's measured 70 pJ/bit.

| Generation | Year | MT/s | Device width | Device GB/s | Vdd | Banks | Prefetch | DRAM μm | e_core pJ/b | e_io pJ/b | e_bit pJ/b |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| SDRAM-100 | 1993 | 100 | 64 | 0.8 | 3.3 | 4 | 1n | 0.350 | 344.6 | 54.4 | 399.1 |
| SDRAM-133 | 1998 | 133 | 64 | 1.1 | 3.3 | 4 | 1n | 0.250 | 246.2 | 54.4 | 300.6 |
| DDR-266 | 2000 | 266 | 64 | 2.1 | 2.5 | 4 | 2n | 0.220 | 216.6 | 25.0 | 241.6 |
| DDR-400 | 2002 | 400 | 64 | 3.2 | 2.5 | 4 | 2n | 0.180 | 177.2 | 25.0 | 202.2 |
| DDR2-800 | 2005 | 800 | 64 | 6.4 | 1.8 | 8 | 4n | 0.130 | 128.0 | 9.7 | 137.7 |
| DDR3-1600 | 2008 | 1 600 | 64 | 12.8 | 1.5 | 8 | 8n | 0.065 | 64.0 | 5.6 | 69.6 |
| DDR4-3200 | 2016 | 3 200 | 64 | 25.6 | 1.2 | 16 | 8n | 0.032 | 31.5 | 2.9 | 34.4 |
| DDR5-6400 | 2022 | 6 400 | 64 | 51.2 | 1.1 | 32 | 16n | 0.014 | 13.8 | 1.8 | 15.6 |
| GDDR3-1600 | 2004 | 1 600 | 32 | 6.4 | 1.8 | 8 | 4n | 0.130 | 128.0 | 6.5 | 134.5 |
| GDDR4-2400 | 2006 | 2 400 | 32 | 9.6 | 1.8 | 8 | 8n | 0.090 | 88.6 | 6.5 | 95.1 |
| GDDR5-6000 | 2009 | 6 000 | 32 | 24.0 | 1.5 | 16 | 8n | 0.045 | 44.3 | 2.8 | 47.1 |
| GDDR5X-11000 | 2016 | 11 000 | 32 | 44.0 | 1.35 | 16 | 8n | 0.032 | 31.5 | 2.3 | 33.8 |
| GDDR6-16000 | 2018 | 16 000 | 32 | 64.0 | 1.35 | 16 | 16n | 0.022 | 21.7 | 1.8 | 23.5 |
| GDDR7-32000 | 2024 | 32 000 | 32 | 128.0 | 1.1 | 32 | 16n | 0.014 | 13.8 | 0.9 | 14.7 |
| HBM2-2000 (reference) | 2017 | 2 000 | 1 024 | 256.0 | 1.2 | 16 | 8n | 0.020 | 5.6 | 0.4 | 6.0 |
| HBM3-6400 (reference) | 2023 | 6 400 | 1 024 | 819.2 | 1.1 | 32 | 16n | 0.014 | 4.5 | 0.2 | 4.7 |

> **Convention warning.** NVIDIA (MICRO'17) reports GDDR5 at 14.0 pJ/bit and HBM2 at
> 3.97 pJ/bit at **DRAM device** level, while Malladi's DDR3 70 pJ/bit is a **full channel**
> figure. This model uses full-channel throughout and therefore does **not** anchor on the
> first two — doing so produces the false conclusion that GDDR5 is five times more efficient
> than DDR3. The HBM rows are device level plus ~40% channel overhead and are reference only.

### Same bandwidth, different device counts, PHY area and memory power

Fixed at 16/14 nm, 8 cores × 32 lanes (721 GF peak), each generation provisioned to 0.5 B/FLOP:

| Generation | Devices needed | Effective GB/s | PHY / pad mm² | Memory W | Die W |
| --- | --- | --- | --- | --- | --- |
| DDR3-1600 | 34 | 370 | 68.0 | 206.0 | 251.0 |
| DDR4-3200 | 17 | 370 | 34.0 | 101.8 | 146.3 |
| DDR5-6400 | 9 | 392 | 18.0 | 48.9 | 93.2 |
| GDDR4-2400 | 45 | 367 | 40.5 | 279.4 | 323.9 |
| GDDR5-6000 | 18 | 367 | 16.2 | 138.4 | 182.7 |
| GDDR5X-11000 | 10 | 374 | 9.0 | 101.1 | 145.3 |
| GDDR6-16000 | 7 | 381 | 6.3 | 71.5 | 115.7 |
| GDDR7-32000 | 4 | 435 | 3.6 | 51.2 | 95.3 |

### DDR5 versus GDDR7

1. **Power is a draw; area favours GDDR7 by 5×.** DDR5-6400 ×9 gives 392 GB/s, 18.0 mm² of PHY
   and 93.2 W; GDDR7-32000 ×4 gives 435 GB/s, 3.6 mm² and 95.3 W. GDDR7's advantage is not
   energy per bit (15.6 vs 14.7 pJ/bit, same 0.014 μm DRAM) but **per-pin rate**: 32 vs
   6.4 Gb/s.
2. **The generational power gap comes from DRAM process, not the interface.** At ~370 GB/s,
   DDR3 needs 206 W and DDR5 49 W — 4.2× — while e_io only falls from 5.6 to 1.8 pJ/bit. What
   matters is e_core dropping from 64.0 to 13.8 pJ/bit as DRAM moves 0.065 → 0.014 μm. Changing
   the interface standard buys far less than changing the DRAM process.
3. **GDDR4 is the worst row in the table**: 45 devices, 40.5 mm² of PHY, 279 W — 32-bit width,
   2.4 Gb/s, and 1.8 V. It was replaced by GDDR5 in 2006 for good reason.
4. **At 0.5 B/FLOP, memory power exceeds the vector datapath.** GDDR7 ×4 draws 51.2 W against
   roughly 8 W of vector dynamic power in the same configuration — six times more. "Once GDDR7
   is chosen the constraint moves from bandwidth to area and power" is confirmed quantitatively.

### Four objectives, and why cost is mandatory

| Objective | Direction | Definition |
| --- | --- | --- |
| Area, mm² | minimise | sum of module areas including die overhead and PHY |
| Power, W | minimise | vector + scalar + LLC + memory + interconnect + static |
| Cost, USD | minimise | area × cost per mm² × yield penalty (negative binomial `Y = (1 + D₀A/α)^−α`, α = 3, relative to a 100 mm² reference die) |
| Achieved GFLOPS | maximise | min(peak, reachable bandwidth / target B/FLOP) |

> **Without cost the front degenerates.** A new node strictly dominates an old one on area and
> power — the same configuration at 5 nm is always smaller and cooler. Sorting on area, power
> and performance alone leaves only the newest node, which answers "use the newest node". Cost
> lets old nodes re-enter via cheap area per mm², and only then do real trade-offs appear.

### Non-dominated sorting and two hard constraints

The space is 15 nodes × 5 core counts × 4 lane counts × 2 scalar cores × 58 memory
configurations = 37 200 points. Pairwise domination is O(n²) and unusable at this size; the
generator sorts by the first objective and compares only against the current front, reducing to
O(n·|front|·k) — 0.8 s for the full sweep.

Filtered before sorting:

- **Reticle limit 858 mm²** (26 × 33 mm exposure field). Without it the front contains
  physically impossible points such as a 9 506 mm² "four cores × 32 lanes at 0.15 μm".
- **B/FLOP floor 0.5**, aligned with Aurora's measured 0.50–0.57. Below that the achieved
  performance is pinned by bandwidth and the number is meaningless.

### What the front looks like

Over the 32/28 nm to 5 nm subspace, 9 068 feasible points yield 74 front points:

- **Two near-equivalent configurations at the same performance.** At 852 GF, 5 nm with 16 cores
  × 16 lanes (170 mm², 67.5 W, 51 USD) and 5 nm with 8 cores × 32 lanes (179 mm², 66.5 W,
  54 USD) are both non-dominated — the two endpoints of Chapter 4's iso-area scan, reappearing
  in a larger space.
- **The front steps between memory generations** near 426 GF: 426 GF uses GDDR6-16000 ×4,
  852 GF uses GDDR7-32000 ×4, 1 704 GF uses GDDR7-32000 ×8. Memory generations are not
  continuous variables; they are stairs on the front.
- **32/28 nm appears only at 327 GF**, where its 686 mm² is already near the reticle limit;
  above 400 GF it cannot compete.

### Iso-budget curves: the real form of a node scan

More useful than the front: fix an area or power budget and ask what each node delivers. The
200 W version is Chapter 11's table. The area version (300 mm²) ranks 5 nm at 852 GF, 7 nm at
803, 10 nm at 377, 16/14 nm at 360, 22 nm at 86, 32/28 nm at 10 — **22 nm is 4× behind 16/14 nm
on area**, a far steeper curve than the power version, because area is where advanced nodes gain
most.

### On-chip interconnect: modelled but off by default

| Field | Default | Effect |
| --- | --- | --- |
| `enabled` | `False` | master switch; when off, area, power and bandwidth limit are 0 / infinite |
| `topology` | `mesh` | label only (no area difference modelled) |
| `flit_bits` / `avg_hops` / `link_len_mm` | 128 / 4.0 / 1.0 | set the bandwidth ceiling `f · flit/8` and link energy |
| `router_kge` / `buffer_entries` | 180 / 8 | router area |
| `link_pj_per_bit_per_mm` | 0.15 | link energy |

When enabled it contributes area and power, adds `max_bw_gbs` as a new constraint and appears as
another candidate in the bottleneck test. **Off by default on purpose**: AraXL reports the
network at 3% of area, so including it in a first sweep only adds noise; turn it on when
on-chip bandwidth becomes the bottleneck.

### Sensitivity: which parameter to measure first

Baseline: 16/14 nm, 8 cores × 32 lanes, GDDR7 ×8 — 487.8 mm², 146.5 W, 720.9 GF. Perturbing one
parameter at a time:

| Parameter | Perturbation | Area | Power | Achieved performance |
| --- | --- | --- | --- | --- |
| `DIE_OVERHEAD` | 4.4 → 3.0 / 6.0 | −31.3% / +35.8% | −1.3% / +1.4% | unchanged |
| `UTILIZATION` | 1.6 → 1.2 / 2.0 | −24.6% / +24.6% | −1.0% / +1.0% | unchanged |
| 16 nm logic density | ×0.7 / ×1.3 | +32.5% / −17.5% | +1.3% / −0.7% | unchanged |
| 16 nm SRAM density | ×0.7 / ×1.3 | +9.7% / −5.2% | +0.4% / −0.2% | unchanged |
| `SRAM_REALIZATION` | 0.70 → 0.50 / 1.00 | +9.1% / −6.8% | ≈0 | unchanged |
| memory `e_core` | ×0.7 / ×1.3 | unchanged | −19.7% / +19.7% | unchanged |
| `POWER_REALIZATION` | 2.0 → 1.0 / 3.0 | unchanged | −13.1% / +13.1% | unchanged |
| frequency derate | 0.32 → 0.20 / 0.45 | unchanged | −9.8% / +10.6% | 450.6 / 1 013.8 GF |

**Area is dominated by `DIE_OVERHEAD`, power by memory `e_core`, achieved performance only by
the frequency derate.** Three completely different next actions follow:

- To tighten area, measure the non-core area share of a same-generation product — not logic
  density.
- To tighten power, measure target DRAM process energy per bit at full bandwidth (the model
  extrapolates 64 pJ × process ratio with no second measured anchor).
- To tighten performance, the only effective action is the simulator work of Chapter 7: measure
  the VL distribution and f_s, then revisit derate and lane count.

### Supply ratio ρ and the issue-width criterion

`w ≥ ρ = (S+V)·L / VL`. The generator emits ρ in `evaluate` and warns when it exceeds the width.
With S+V = 7:

| Typical VL | 4 lanes | 8 lanes | 16 lanes | 32 lanes | 64 lanes |
| --- | --- | --- | --- | --- | --- |
| 32 | 0.88 | 1.75 | 3.50 | 7.00 | 14.00 |
| 64 | 0.44 | 0.88 | 1.75 | 3.50 | 7.00 |
| 128 | 0.22 | 0.44 | 0.88 | 1.75 | 3.50 |
| 256 | 0.11 | 0.22 | 0.44 | 0.88 | 1.75 |

This bounds "one issue is enough" precisely: it holds at **VL = 256 with ≤ 32 lanes**. Drop to
VL = 64 and 32 lanes needs four issues. The median VL distribution decides scalar width; the
tail decides vector issue-port count.

### Area and power share: the real cost of an out-of-order core

16/14 nm, single core, no LLC:

| Scalar core | Lanes | Scalar mm² | Vector mm² | Scalar share of compute area | Scalar / vector dynamic power |
| --- | --- | --- | --- | --- | --- |
| in-order (CVA6) | 8 | 0.44 | 2.26 | 16.3% | 55.1% |
| in-order (CVA6) | 32 | 0.44 | 10.63 | 4.0% | 13.8% |
| OoO (Nanhu class) | 8 | 9.67 | 2.26 | 81.1% | 1 062% |
| OoO (Nanhu class) | 32 | 9.67 | 10.63 | 47.6% | 265% |

> **Swapping in a Nanhu-class core at 8 lanes takes the scalar side to 81% of compute area with
> ten times the vector datapath's power.** Even at 32 lanes it is 48% of area and 2.7× the
> vector power. This is worse than Chapter 7's 1 mm² ≈ 2 430 kGE estimate of "3% to 34%" because
> here Nanhu's 2 MB private L2 is charged to the scalar core and Chapter 7's rough estimate was
> not.
>
> The conclusion is unchanged but stronger: **"replace it with a 4–6-wide out-of-order core at
> ASIC time" must carry a condition** — only when measured f_s exceeds 1/(S_v+1) = 3.0%. Writing
> it into the roadmap before that measurement prepays 48% of compute area for an unmeasured
> quantity.

### Three design conclusions

1. **Add vector issue ports before widening the scalar core.** Going from one to two ports costs
   60 kGE, under 7% of CVA6 and 0.3% of a Nanhu-class core. Replacing CVA6 with Nanhu is 9.67
   mm² against 0.44 mm² — 22×.
2. **The scalar area budget should be derived from lane count, not from "how strong a core we
   want".** At 8 lanes it cannot exceed about 1 mm² or it outgrows the vector datapath; at 32
   lanes it can relax to about 5 mm² and still be a third. The generator exposes this as
   `scalar_area_share`, usable as a hard Pareto filter.
3. **Nanhu's 2 MB private L2 belongs on its own line in the area account.** It is about 2.1 mm²
   of the 9.67 mm², but more importantly it binds the concept of "scalar core" to a cache
   hierarchy. If first silicon follows "scalar core + shared LLC" rather than "scalar core with
   its own L2", that area belongs to the LLC — which is exactly Aurora's two-level write policy.

## Chapter 13 — Minimum-unit accounting and the cost of multi-die

The previous node sweep had an implicit premise: eight cores share one die. That premise is
reasonable after the 2010s and exactly wrong for SX's era — SX-2 connected processors to shared
memory through a 512-way crossbar, and SX-4/32 was 32 processor chips on a board network; there
was never an "eight-core die". So "0.5–0.18 μm infeasible" was really measuring "can 0.5 μm build
an eight-core die", not "can 0.5 μm build SX-RV". This chapter changes the accounting unit: find
the front on one core per die, hand multi-core to multiple dies, and charge the interconnect.

> **The conclusion first.** With the new accounting unit plus wafer yield, inter-die SerDes PHY
> silicon and multi-die communication overhead: (1) **0.5 μm remains infeasible**, but the
> reason changes from "eight cores do not fit" to "one core plus its storage does not fit" — a
> judgement that depends on no modelling assumption; (2) **0.35 μm fits the reticle** (715 mm²
> against 858; note the real SX-4 built each CPU from eight vector chips, 37 chips per CPU
> module, because of contemporaneous packaging and I/O limits); (3) **die-splitting is cheaper at
> the large-die nodes** — at 16/14 nm, eight dies cost 42.5 mm² more silicon (SerDes PHY and
> seal ring), 8.7 W more power and run at 92% scaling efficiency, yet total system cost is
> 14.9% lower because yield rises from 67.4% to 94.5% (45.0% lower at 32/28 nm). Only at 7/5 nm,
> where a monolithic die falls below 200 mm², does the single die win again.

### Two accounting units, differing in yield, PHY area and communication overhead

| Accounting (16/14 nm, 32 lanes, DDR5-6400) | Total silicon mm² | Die yield | Power W | Achieved GFLOPS | Cost USD | Board footprint mm² |
| --- | --- | --- | --- | --- | --- | --- |
| Monolithic 8 cores (16 memory devices) | 467.6 | 67.4% | 130.8 | 720.9 | 57.09 | 0 |
| 8 dies × 1 core (2 devices each) | 510.1 (63.8 per die) | 94.5% | 139.5 | 661.4 (92% efficiency) | 48.60 | 1 275 |
| Difference | +42.5 (+9.1%) | +27.1 pp | +8.7 | −59.5 (−8.3%) | −8.49 (−14.9%) | +1 275 |

Each difference maps to physical cost. The 42.5 mm² is the inter-die SerDes PHY pad area and
scribe seal ring of eight small dice (a fixed 2.0 mm² per die). The 8.7 W is SerDes dynamic power
(8 pJ/bit at 16 GB/s per die). Achieved performance drops from 720.9 to 661.4 GF at 92% scaling
efficiency, reflecting coordination and synchronisation overhead. And system cost falls by
8.49 USD (−14.9%) because a 467.6 mm² die yields 67.4% while a 63.8 mm² die yields 94.5% —
the saved effective silicon outweighs eight packages and a board.

Across nodes the cost scissors cross near 10 nm:

| Node | Monolithic 8 cores mm² (yield) | 8 dies total mm² (per-die yield) | Mono W | 8-die system W | Mono USD | 8-die USD | Cost delta | Board mm² |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 32/28 nm | 1 221.3 (42.9%) | 1 269.4 (88.3%) | 180.1 | 188.5 | 92.03 | 50.62 | −45.0% | 3 174 |
| 16/14 nm | 467.6 (67.4%) | 510.1 (94.5%) | 130.8 | 139.5 | 57.09 | 48.60 | −14.9% | 1 275 |
| 10 nm | 294.9 (75.5%) | 334.8 (95.9%) | 114.4 | 123.3 | 49.57 | 48.42 | −2.3% | 837 |
| 7 nm | 202.2 (80.7%) | 239.7 (96.8%) | 106.5 | 115.6 | 44.98 | 48.59 | +8.0% | 599 |
| 5 nm | 155.6 (83.4%) | 190.8 (97.2%) | 101.5 | 110.8 | 49.75 | 56.49 | +13.5% | 477 |

### The SX-4/32 anchor: multi-die is history, not an approximation

The first use of multi-die accounting is a backtest on SX-4/32. The historical caveat is
essential: the real SX-4 (1994, 0.35 μm) built each CPU from eight vector VLSI chips, 37 chips
per CPU module, not one die; SX-4/32 had 32 logical CPUs (2 GF each, 64 GF total). Folding each
logical CPU into one equivalent 8-lane die and running 32 dies over a board network, the model
gives 2.0 GF per core (measured 2.0), 64 GF system (measured 64), 715 mm² per die (71% yield),
36.7 W, 0.67 USD per die; the system is 1 207 W, 37.86 USD, 572 cm² of board and 87% scaling
efficiency.

| Quantity | Model | Note |
| --- | --- | --- |
| Die area | 715 mm² | 8 lanes, 40 × 16 Kbit registers, 700 kGE scalar core, SDRAM-100 ×4 including inter-die PHY and seal ring; inside the 858 mm² reticle, 71% yield |
| Die power | 36.7 W | vector dynamic 16.3 W, scalar 9.6, LLC 2.2, memory 8.7 |
| Interconnect cost | 16.51 USD | 32 dies × (0.37 package + 0.15 board); board links 8 × 16 bit at 1 GT/s, 16 GB/s per die |
| Silicon cost | 21.35 USD | 32 × 0.67 at 71% yield |
| Interconnect / silicon | 0.77× | at old nodes packaging and board approach the price of silicon itself — the true cost structure of a 1990s system |

That last line deserves emphasis. At 0.35 μm silicon is 0.46 USD per die, while every die needs a
package, a socket and board area. The system's money is not in the chips but in connecting them —
which is also why the SX line cared so much about memory channels per die: private memory means
not paying for a central crossbar.

### Old nodes: the blocker is SRAM, not vector logic

The previous round applied a modern RVV lane to 1990s nodes, which contains two anachronisms.
The first is **lane complexity**: Ara2's 612 kGE per-lane increment includes a permutation unit,
a mask unit, two separate LSUs and full RVV semantics, none of which SX had — 0.5 is more
faithful. The second is worse: **register file size**. A modern configuration is 192 physical
registers × 16 Kbit = 3.1 Mbit, while SX had 40 × 16 Kbit = 0.65 Mbit, 4.8× less, and 1990s SRAM
density is a hundredth of 16/14 nm.

| Node | A: modern RVV (lane complexity 1.0, 192 registers, 4 MB LLC) | B: 1990s style (0.5, 40 registers, no LLC) |
| --- | --- | --- |
| 0.5 μm | 17 132 ✗ | 1 201 ✗ |
| 0.35 μm | 8 433 ✗ | 656 ✓ |
| 0.25 μm | 4 243 ✗ | 370 ✓ |
| 0.18 μm | 2 218 ✗ | 220 ✓ |
| 0.15 μm | 1 558 ✗ | 166 ✓ |
| 0.13 μm | 1 214 ✗ | 143 ✓ |
| 90 nm | 676 ✓ | 92 ✓ |
| 65 nm | 354 ✓ | 51 ✓ |
| 45 nm | 217 ✓ | 34 ✓ |

Column A at 0.25 μm breaks down as vector logic 67.5, vector register file 58.5, scalar core
17.6, **LLC 624.2**, memory PHY 20.5, wiring and top level 3 455.1 mm². What occupies the die is
not computation but 4 MB of LLC at 624 mm² raw, times a 7.04 implementation factor. Column B at
the same node is vector logic 50.8, register file 22.0, scalar core 29.5, PHY 25.9, wiring
528.0 — **vector logic falls only from 67.5 to 50.8, a tenth of the change; nine tenths is the
SRAM accounting.**

This changes the nature of the conclusion. "0.5–0.18 μm are not slow, they are unbuildable" holds
only for the modern configuration; at 1990s SRAM scale, 0.35 through 0.13 μm all fit the reticle.
**Confusing the two turns a configuration choice into a process limit.** Hence
`lane_complexity` is a first-class generator parameter, set explicitly for historical backtests,
with 1.0 meaning only "modern RVV".

### Recomputing the earliest feasible node

The two conventions differ by five generations: 90 nm for modern RVV, 0.35 μm for 1990s style. But
**0.5 μm exceeds the limit under both** (1 201 and 17 132 mm² against 858), and 1 201 is already
with the LLC removed entirely and the register file cut to 40 — there is nothing left to
compress. So "0.5 μm is effectively unmanufacturable" survives, and it depends on neither lane
complexity nor LLC assumptions. It is the most robust conclusion in the model.

> **A change of accounting, not a reversal.** 0.5 μm is infeasible because one core plus its
> required storage does not fit an 858 mm² exposure field, not because eight cores do not fit.
> The former is a process question; the latter a configuration question. 0.35 μm, in 1990s
> configuration, fits at 715 mm² (historically SX-4 split each CPU into eight vector chips, 37
> chips per module); a 0.35 μm SX-RV does not have to wait for 90 nm.

At the minimum-unit accounting the per-node fronts do not cross: nine curves, each the
non-dominated set over lanes and memory for one node, with the right end pressed against the
reticle. **A single core can use a whole die**: 32 lanes with GDDR5-6000 ×4 at 45 nm is
341 mm² / 78 GF. The lane-complexity sensitivity is what makes 0.35 μm marginal: at complexity
1.0 it is 969 mm², at 0.35 it is 562 mm², crossing the reticle line, while 0.5 μm is still
1 039 mm² at 0.35 and never crosses. The comparison with monolithic eight-core dice is not
subtle: at 0.35 μm a monolithic eight-core die is 91 390 mm² — over a hundred reticles, i.e.
physically nonexistent.

Inter-die interconnect lives in its own module, `interconnect.py`, separate from the on-chip NoC:
the NoC stays off by default, the inter-die link defaults to `none`, and it opens only when
`n_dies > 1`. Single-die results therefore carry zero extra cost and no default parameter
pollutes earlier conclusions.

### Four kinds of cost

Per die: link pins, package, board footprint, and — if memory is shared — a central crossbar. The
first two scale linearly with pins, the third linearly with die area, and the fourth with the
**square** of port count, which is what caps old shared-memory systems.

| Type | Link width | Links per die | GT/s | GB/s per die | Pins per die | Package + board USD | SerDes pJ/b | Hop latency ns |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| none | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| board (PCB traces) | 16 | 8 | 1 | 16 | 166 | 0.52 | 8 | 40 |
| mcm (silicon interposer) | 64 | 8 | 10 | 640 | 666 | 2.18 | 1.5 | 2 |

The board row is the 1990s answer: 16-bit parallel, 1 GT/s, eight links giving 16 GB/s per die,
166 pins, 8 pJ/bit, 40 ns per hop. The interposer row is modern: 64-bit, 10 GT/s, 640 GB/s per
die, 666 pins, 1.5 pJ/bit, 2 ns. Forty times the bandwidth for four times the pins and four times
the package cost.

PCIe is not modelled here: PHY and controller are out of scope for this revision, and inter-die
links are treated as generic SerDes plus a parallel bus with no protocol binding. Adding PCIe
later means replacing `DieLinkConfig` parameters, not the interface.

### Private versus shared memory: SX-2's 512-way crossbar as the square-law extreme

A multi-die system must answer whether memory is per-die or shared. SX-4 through SX-9 chose
private (each processor had its own channels; the board network only carried inter-processor
traffic); SX-2 and SX-3 chose shared (a 512-way crossbar with central scheduling). The model
exposes `memory_sharing` as `private` or `shared`.

| Dies | Private: system GFLOPS | Shared: system GFLOPS | Private efficiency | Shared efficiency | Interconnect USD | Silicon USD |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | 90 | 90 | 100% | 100% | 0 | 6.75 |
| 2 | 180 | 64 | 100% | 36% | 1.03 | 13.51 |
| 4 | 360 | 128 | 100% | 36% | 2.06 | 27.01 |
| 8 | 721 | 256 | 100% | 36% | 4.13 | 54.03 |
| 16 | 1 442 | 512 | 100% | 36% | 8.26 | 108.05 |
| 32 | 2 884 | 1 024 | 100% | 36% | 16.51 | 216.10 |

Shared efficiency is pinned at 36% because each die has only 16 GB/s of link while it needs
45 GB/s to be saturated. The two-die row is the striking one: 64 GF is *less* than a single die's
90 GF, because two dies each get 8 GB/s where one die had 16. **On a low-bandwidth link the
network effect of shared memory is negative** — which is why every generation after SX-4 went
private.

As for SX-2's 512-way crossbar: under this square law, 512 ports cost `0.05 × 512²` ≈ 13 000 USD,
more than the chips. That is not a model error but a category error — SX-2's crossbar was not
built from board parts; the 1983 512×512 network was the machine's most expensive subsystem, of
a piece with the 11 GB/s main memory. The board-level shared-memory model applies to port counts
in the tens.

### The square law and the crossing point

| Dies | Crossbar USD | Package + board USD | Interconnect total | Silicon total | Interconnect / silicon |
| --- | --- | --- | --- | --- | --- |
| 2 | 0.20 | 1.03 | 1.23 | 13.51 | 0.09× |
| 4 | 0.80 | 2.06 | 2.86 | 27.01 | 0.11× |
| 8 | 3.20 | 4.13 | 7.33 | 54.03 | 0.14× |
| 16 | 12.80 | 8.26 | 21.06 | 108.05 | 0.19× |
| 32 | 51.20 | 16.51 | 67.71 | 216.10 | 0.31× |
| 64 | 204.80 | 33.02 | 237.82 | 432.21 | 0.55× |
| 128 | 819.20 | 66.04 | 885.24 | 864.42 | 1.02× |

At 32 dies the interconnect is 31% of silicon cost, 55% at 64, and **at 128 it exceeds the
silicon**. That puts a number on "how far multi-die can go": with shared memory the ceiling is a
few hundred dies; with private memory the crossbar term vanishes and only linear package and
board costs remain (16.51 USD at 32 dies, 7.6% of silicon), so the ceiling becomes board area and
power.

This also explains why "replace a large die with several small ones" is viable today: private
memory plus board links are both linear and do not explode with scale.

### 32-die iso-budget: the performance ceiling and board footprint

| Node | Lanes | Memory | Die mm² | System GFLOPS | System W | System USD | Board cm² |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 45 nm | 32 | GDDR5-6000 ×4 | 341 | 2 490 | 1 565 | 212.86 | 273 |
| 32/28 nm | 32 | GDDR5-6000 ×4 | 181 | 2 621 | 1 394 | 218.64 | 144 |
| 22 nm | 32 | GDDR5-6000 ×4 | 129 | 2 753 | 1 276 | 243.25 | 103 |
| 16/14 nm | 32 | GDDR5-6000 ×4 | 75 | 2 884 | 1 199 | 232.62 | 60 |
| 10 nm | 32 | GDDR5-6000 ×4 | 52 | 3 015 | 1 136 | 248.19 | 41 |
| 7 nm | 32 | GDDR5-6000 ×4 | 38 | 3 211 | 1 106 | 258.91 | 30 |
| 5 nm | 32 | GDDR5-6000 ×4 | 29 | 3 408 | 1 086 | 298.92 | 24 |

Three readings. **45 nm to 5 nm buys 37% more performance for 40% more money** (212.86 →
298.92 USD) and 11× less board footprint — density, not speed. **16/14 nm is the cost local
minimum** (232.62 USD: 4% below 22 nm, 6% below 10 nm) because its cost per mm² sits at the knee
relative to area. And every row shows 100% scaling efficiency — with private memory multi-die
loses no performance, a result the memory sweep could not produce.

At a 200 W system budget, comparable directly with Chapter 11's monolithic eight-core rows:

| Node | Dies | Configuration | Die mm² | System W | System GFLOPS | System USD | Board mm² |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 5 nm | 8 | 32 lanes, DDR5-6400 ×2 | 30 | 112.3 | 852.0 | 75.42 | 594 |
| 7 nm | 8 | 32 lanes, DDR5-6400 ×2 | 38 | 117.3 | 802.8 | 65.25 | 764 |
| 10 nm | 8 | 32 lanes, DDR5-6400 ×2 | 52 | 124.8 | 753.7 | 62.45 | 1 041 |
| 16/14 nm | 8 | 32 lanes, DDR5-6400 ×2 | 75 | 140.7 | 720.9 | 58.44 | 1 509 |
| 32/28 nm | 8 | 32 lanes, DDR5-6400 ×2 | 181 | 189.4 | 655.4 | 54.80 | 3 619 |
| 45 nm | 4 | 32 lanes, GDDR5-6000 ×4 | 341 | 195.7 | 311.3 | 26.61 | 3 409 |

The comparable point is 16/14 nm: Chapter 11's monolithic eight-core gives 720.9 GF / 188.3 W /
528.6 mm² / 47.57 USD; eight dies give **the same 720.9 GF** / 140.7 W / 603 mm² total / 58.44
USD / 1 509 mm² of board. Identical performance, 25% less power (DDR5-6400 replacing DDR4-3200
×24), 23% higher cost (packages and board), at the price of 1 509 mm² of board. That is the real
difference between the two accountings, with no process judgement involved.

The 45 nm row marks another knee: **200 W fits only four dies**; eight would need 391 W. At old
nodes the ceiling is neither area nor money but power density per die — the reverse of modern
nodes, where area and money bind and power has headroom.
