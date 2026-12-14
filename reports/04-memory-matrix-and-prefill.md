# 04 — Memory technology, matrix acceleration, and the Prefill increments (Chapters 8–9)

*Part II closes by removing HBM from the default bill of materials, letting memory decide the
lane count instead of the reverse, and then adding the pieces a Transformer Prefill workload
needs — with the area and power of every increment accounted for.*

## Chapter 8 — Dropping HBM: DDR5, LPDDR5X, GDDR7

HBM's process complexity and cost are real constraints: TSVs double area per bit, 8–12 layers
must be thinned, aligned and bonded with zero tolerance for a single bad layer, and the stack
only connects through advanced packaging such as CoWoS. This chapter puts numbers on the
alternatives, and the conclusion changes the lane-count decision of Chapters 11–12.

### Five options

Effective bandwidth is peak × 0.85; data pins count DQ only, excluding command and address.

| Option | Peak GB/s | Effective GB/s | Data pins | GB/s per pin | Capacity | Cost per GB |
| --- | --- | --- | --- | --- | --- | --- |
| DDR5-6400 × 4 channels | 204.8 | 174 | 256 | 0.68 | 256 GB | 3–5 USD |
| DDR5-6400 × 8 channels | 409.6 | 348 | 512 | 0.68 | 512 GB to 1 TB | 3–5 USD |
| LPDDR5X-9600 × 12 devices | 461 | 392 | 384 | 1.02 | ~48 GB | in between |
| GDDR7 × 8 devices (32 Gb/s) | 1 024 | 870 | 256 | 3.40 | 24 GB | 3–5× below HBM |
| GDDR7 × 12 devices | 1 536 | 1 306 | 384 | 3.40 | 36 GB | 3–5× below HBM |
| HBM2 × 6 stacks (reference) | 1 228 | 1 044 | 6 144 | 0.17 | 48 GB | 30–45 USD |

### One twenty-fourth of the pins for 83% of HBM2's bandwidth

GDDR7 delivers 3.4 GB/s per pin — 20× HBM2 and 5× DDR5. Eight 32 Gb/s devices with 256 data
pins reach 870 GB/s effective, which is 83% of six HBM2 stacks' 1 044 GB/s from 6 144 pins and
a silicon interposer. Each GDDR7 device is x32 organised as four 8-bit channels, uses PAM3 at
1.2 V, and carries on-die ECC, command/address parity and 9-bit CRC; density is 16 or 24 Gb.

Three things must be held together:

- **The cost premium comes from manufacturing, not scarcity.** SemiAnalysis (Sept 2024) puts
  HBM above three times DDR5's cost per GB, over half of H100's manufacturing cost and over
  60% of Blackwell's; TrendForce puts Q2 2025 HBM3E at more than four times DDR5.
- **The premium is not stable.** TrendForce (Oct 2025) expects DDR5 margins to exceed HBM3E
  from Q1 2026, because HBM3E has three qualified suppliers while commodity DRAM is short.
  "Pick GDDR to save money" must therefore be re-checked in 2026 and not frozen into the
  architecture.
- **Energy and capacity are GDDR's real price.** HBM is 2–5× lower energy per bit than DDR5
  or GDDR; at 1 TB/s that is a gap of some tens of watts. And eight 24 Gb GDDR7 devices hold
  24 GB — under half an HBM stack.

### A capacity tier: bringing back the 1987 "extended storage"

Watanabe's 1987 configuration had 2 GB of extended storage at 1.3 GB/s alongside 11 GB/s of
main memory — about one eighth of main-memory bandwidth. Today's equivalent is a **GDDR7
bandwidth tier plus a DDR5 capacity tier**.

Recommendation: GDDR7 (24–48 GB) as bandwidth, DDR5 (512 GB to 1 TB, direct or over CXL) as
capacity, managed explicitly in software: large arrays live in the capacity tier, and only the
working window of the inner loop is staged into the bandwidth tier. This matches SX's job flow
— CP schedules and does I/O, AP computes, the compiler decides placement.

Note that GDDR7 offers only on-die ECC, C/A parity and CRC, not full ECC. For scientific
computing the capacity tier should carry ECC duties, and bandwidth-tier data should be
periodically scrubbed.

### Memory technology decides the lane count, not the other way round

Put B/FLOP on the table (effective bandwidth ÷ peak compute) with a balance line at 1.0:

| Compute configuration (1.6 GHz) | DDR5 ×8 | LPDDR5X ×12 | GDDR7 ×8 | HBM2 ×6 |
| --- | --- | --- | --- | --- |
| 8 lane × 4 cores (102.4 GF) | 3.40 | 3.83 | 8.50 | 10.20 |
| 16 lane × 8 cores (409.6 GF) | 0.85 | 0.96 | 2.12 | 2.55 |
| 32 lane × 8 cores (819.2 GF) | 0.42 | 0.48 | 1.06 | 1.27 |

> **32 lanes is not "the better choice"; it requires GDDR7 or HBM to exist.** Stacking 32 lanes
> on a DDR5 machine produces a peak that can never be fed. DDR5 ×8 with 32 lanes × 8 cores is
> 0.42 B/FLOP — below Aurora's measured 0.50–0.57.

Hence three tiers: entry 8 lane × 4 cores with DDR5 ×4 (1.70 B/FLOP); mainstream 16 lane × 8
cores with GDDR7 ×8 or DDR5 ×8 (0.85–2.12); flagship 32 lane × 8 cores with GDDR7 ×8 or ×12
(1.06–1.59). Details in the configuration table at the end of the chapter.

### Four levers against the bandwidth gap

Ordered from "must do" to "largest payoff".

**1. Two-level readiness granularity.** Chapter 2 sets the element group to *L* elements —
one cycle of production — which is right for pipe-to-pipe chaining. But memory arrives in
cache lines: 64 B is exactly eight double-precision elements. DDR and GDDR latency is 40 and
30 ns, i.e. 64 and 48 cycles; waiting for a whole group to arrive means chaining has already
failed.

The fix is two readiness bitmaps: **coarse (L elements) between functional units, fine
(eight elements, one line) from memory into computation.** A line that arrives can start its
own arithmetic — "compute at the edge of arrival". At 8 lanes a line is exactly one cycle of
production and aligns naturally; at 16 and 32 lanes it is half and a quarter cycle, so the
lane needs a four-line rotating buffer.

**2. Register and scratchpad upgrades, three tiers.**

| Tier | Mechanism | Capacity change | ISA change | Cost and fit |
| --- | --- | --- | --- | --- |
| 1 | VLEN 16384 → 32768 | 64 KB → 128 KB; vector length cap 256 → 512 | none | VRF area doubles; VRF is ~18% of lane area, so lane area grows ~18%. Start-up amortisation doubles and more intermediates stay resident |
| 2 | background vector register window | +64 KB | small: a custom CSR selects the base | +64 KB register area and context-switch cost; for spill-heavy workloads |
| 3 | 1 MB software-managed scratchpad per core | +1 MB | medium: needs load/store | area to be confirmed by synthesis, on the order of several lanes; plays the SX-9/SX-ACE ADB role |

Upgrade criterion: measure spill and refill rates on the 14 Livermore kernels; above 20%,
move up a tier. **In a DDR machine tier 3 has the best ratio** — the bottleneck is bandwidth,
and SRAM is the only on-chip resource that adds bandwidth.

**3. Prefetch depth from Little's law, not intuition.** Required outstanding requests per core
= per-core bandwidth × latency ÷ line size:

| Memory option (8 cores) | Per-core bandwidth | Latency | Cycles | Outstanding lines |
| --- | --- | --- | --- | --- |
| DDR5 ×8 channels | 43.5 GB/s | 40 ns | 64 | 27 |
| LPDDR5X ×12 devices | 49.0 GB/s | 40 ns | 64 | 31 |
| GDDR7 ×8 devices | 108.8 GB/s | 30 ns | 48 | 51 |
| HBM2 ×6 stacks | 130.5 GB/s | 20 ns | 32 | 41 |

In units of a 256-element register, two cases — compute-bound (vector unit saturated, L
elements per cycle) and memory-bound:

| Memory option | Lanes | Compute-bound distance | Memory-bound distance |
| --- | --- | --- | --- |
| DDR5 ×8 | 16 | 4.0 registers | 0.85 registers |
| GDDR7 ×8 | 32 | 6.0 registers | 1.6 registers |
| HBM2 ×6 | 32 | 4.0 registers | 1.3 registers |

Hence: **on DDR the vector unit cannot be saturated anyway and one register of distance
suffices — bandwidth is the binding constraint; on GDDR and HBM the distance must be 4–6
registers, and outstanding requests are the constraint.** Add a custom prefetch instruction
(or encode the hint in a custom CSR on an existing vector load) with the distance computed by
the compiler, plus a hardware stride detector for gather.

**4. Cache line size, sectors, streaming bypass.**

- **Line size and sectors.** Each GDDR7 device is four 8-bit channels at 32 GB/s each. For
  random access, a 128 B line fetches a 64 B sector that is half useless. Prefer 64 B lines,
  or 128 B lines with 64 B sector valid bits. HBM keeps 128 B.
- **Streaming bypass.** Long unit-stride vector loads bypass the private cache; gather uses
  it. This is precisely Aurora's assignable data buffer and SX-ACE's per-instruction bypass.
- **Write policy** as in Chapter 3: private tier write-through and bypassable, shared LLC
  write-back.
- **LLC banks** sized per cycle: eight cores at 64 B/cycle is eight lines per cycle, so 16–32
  banks avoid conflicts. Capacity follows the amplification factor (2–2.5×), not hit rate.

**Ranking:**

| Lever | Effective bandwidth gain | Area cost | Note |
| --- | --- | --- | --- |
| Shared LLC amplification | 2–2.5× | medium | Aurora's answer; mandatory |
| Register and scratchpad upgrades | depends on spill rate | medium | bounded by algorithmic reuse |
| Chaining and prefetch | no gain in bandwidth; converts latency to throughput | small | mandatory, or the two above are discounted |
| Mixed precision | 8× | small | the strongest lever; see the matrix section |

### Matrix unit: not more FLOPs, more arithmetic intensity

Vector arithmetic runs at roughly 1 flop/byte (one multiply-add reads two operands). An outer
product `C += a ⊗ b` has intensity `2MN / (8(M+N))`: 8×8 gives 1.0, 16×16 gives 2.0, 32×32
gives 4.0, 64×64 gives 8.0 flop/byte.

On DDR, LPDDR and GDDR machines the matrix unit's value is not peak FLOPs but **raising
intensity to a level memory can feed**. A 16×16 block at 2.0 flop/byte is compute-bound on
GDDR7 ×8 (which can supply 0.8 flop/byte) and comfortably fed on DDR5 ×8 (1.18). In one
sentence: on a cheap-memory machine, a matrix unit is the cheapest way to turn bandwidth into
FLOPs.

### Four RISC-V routes, and the choice

| Route | New architectural state | Operands and accumulator | Character |
| --- | --- | --- | --- |
| BDP (block dot product) | none | all in vector registers | 1×VL×8 vector-by-matrix per instruction, zero ISA change, but a low ceiling on large matmul |
| IME (integrated matrix) | minimal (control bits) | all in vector registers as tiles | cleaner abstraction than BDP, but accumulator and operands fight for the same registers |
| VME (vector-matrix) | dedicated accumulator registers | operands in vector registers, accumulator separate | larger output tiles, higher intensity, one engine shareable between cores |
| AME (attached matrix) | matrix registers and accumulators | all dedicated | an independent subsystem, need not couple to the vector extension |

The routes are not exclusive. **VME is recommended**, for three reasons: a 64×64 double-
precision accumulator needs 32 KB — sixteen vector registers, half the file, starving the
vector unit; accumulators are live across outer-product iterations, a different lifetime from
vector temporaries; and the relationship to the vector unit stays clean — vector registers
remain the operand supply mechanism, with no second fetch path.

References: Intel AMX has eight 1 KB tile registers plus a TMUL engine, BF16 and INT8; Arm SME
uses a ZA two-dimensional array with outer-product instructions and a streaming vector mode;
IBM MMA uses vector registers directly as accumulators.

### Concrete design

Instruction forms: **outer-product multiply-add** (`C += a ⊗ b`, operands from vector
registers with optional slices, `C` an accumulator tile); **accumulator transfer** (tile to
and from vector registers or memory); **shape and precision configuration** analogous to
RISC-V matrix-extension `msettile`-style instructions and an `mtype` register carrying element
width and the quadruple-width accumulator flag.

Sizing: a K×K outer-product array with K² MAC/cycle — K = 8 for double precision (64 MAC/cycle,
8× an 8-lane vector unit), K = 16 for single, K = 32 for INT8 and FP8. **One multiplier array
sliced by precision over time keeps area fixed while throughput scales 1:4:16**, the same idea
as multi-precision lane slicing.

Coordination: operands come from vector registers, so no second load/store path is needed
(less area, less coherence complexity); results return to vector registers, after which
element-wise work (activation, masking, compression, reduction) uses the vector pipes. The
unit accelerates one shape — the outer product — preserving SX's "few and orthogonal" rule
rather than becoming a general AI accelerator.

Costs: accumulator state must join context switching (64×64 single precision is ~16 KB per
core); the compiler needs a new blocking strategy; verification grows (tile boundaries, mixed
precision, exception behaviour); and area must be confirmed by synthesis — at roughly a
quarter of lane area per FPU-class unit, 64 double-precision MACs is on the order of several
lanes.

### FP8 and INT8 as general capabilities

**What is missing.** RVV 1.0 supports SEW = 8, so element-wise INT8 already works. Three things
are absent: **wide-accumulate dot product** (INT8 × INT8 into INT32), **FP8 formats** (E4M3,
E5M2), and **block scaling**.

OCP's Microscaling specification supplies the formats: block size 32, one shared 8-bit
exponent per block (E8M0); variants MXFP8 (E5M2, E4M3), MXFP6 (E3M2, E2M3), MXFP4 (E2M1) and
MXINT8. Block floating point trades each element's own exponent for one per block; dynamic
range comes back through inter-block scaling, data volume falls, and the precision loss is
bounded.

**Datapath: precision slicing.** Turn the 64-bit MAC into a sliceable array — 1×64, 2×32,
4×16, 8×8. Throughput at 8 lanes and 1.6 GHz:

| Precision | MACs per lane per cycle | 8-lane peak |
| --- | --- | --- |
| FP64 | 1 | 25.6 GOPS |
| FP32 | 2 | 51.2 GOPS |
| FP16 and BF16 | 4 | 102.4 GOPS |
| INT8 and FP8 | 8 | 204.8 GOPS |

**Instructions and scaling registers.** Two block-scaled dot products are needed: INT8 × INT8
into INT32, and FP8 × FP8 into FP32, with block size configured in software. A 2 KB vector
register at SEW = 8 holds 2 048 elements — exactly 64 MX blocks, i.e. 64 E8M0 bytes, 3% extra
storage. Eight 64 B scaling registers, or a shared side file with the `v0` mask shadow.

Existing implementations to reference: VMXDOTP reaches 125 GFLOPS MXFP8 and 250 GFLOPS MXFP4 at
12 nm with 843 and 1 632 GFLOPS/W, 7.2% cluster-level and 12.6% core-level area overhead, 97%
matmul utilisation, 7× faster than software emulation and 4.9× more efficient; MXDOTP packs
eight 8-bit operands into a 64-bit input on a Snitch core and uses a streaming-semantics
register to supply four operands per cycle including scale, reaching 2 TFLOPS/W.

**One rule that must not be broken: accumulator width follows the target precision, not the
input precision.** INT8 input with INT32 accumulation; FP8 input with FP32 accumulation. Size
the accumulator at FP32/INT32 regardless of whether inputs are 8-bit or 64-bit, so register and
accumulator capacity is fixed once and does not get redesigned when a low-precision mode is
added.

**Meaning and positioning.** FP8 and INT8 cut bytes per element by 8× — the strongest lever on
a DDR machine, where the shared LLC gives only 2–2.5×, and it is nearly free in area. But for
SX-lineage scientific computing (CFD, weather, seismic), FP8 matters only through mixed-
precision iterative refinement. So **FP8 and INT8 are an AI/deep-learning add-on, not a core
selling point**, while keeping a configurable "FP64 accumulate with FP8 input" path for
refinement. Two risks: numerical regression testing needs its own tooling, and compiler
support for automatic block-scaled vectorisation is immature.

### Three configurations

| Configuration | Memory | Compute (1.6 GHz) | B/FLOP | Matrix unit | Precision focus |
| --- | --- | --- | --- | --- | --- |
| A — low cost | DDR5 ×4 channels, 174 GB/s | 8 lane × 4 cores, 102.4 GF | 1.70 | optional 8×8 DP outer product | FP64 |
| B — mainstream | GDDR7 ×8, 870 GB/s, plus a DDR5 capacity tier | 16 lane × 8 cores, 409.6 GF | 2.12 | 16×16 DP or 32×32 INT8 | FP64, FP32, INT8 |
| C — flagship | GDDR7 ×12, 1 306 GB/s | 32 lane × 8 cores, 819.2 GF | 1.59 | 16×16 DP plus 32×32 FP8 | all |

An HBM variant survives only where more than 48 GB on-package and minimum energy matter; it is
a variant of C, not a product line.

All three obey the same skeleton: 1 issue plus 2 vector issue ports, hierarchical interconnect
above 8 lanes, 16 elements/cycle of address generation, private tier write-through and
bypassable, shared LLC write-back. (The *implemented* Phase 2 unit issues one element per
cycle per unit — report `14` section 14.11 — because eight per cycle needs eight AXI channels,
not a parameter; the requirement below stands and the gap is scheduled, not forgotten.) The matrix unit and low-precision datapath are increments
for B and C; A can skip them.

Three uncertainties must be labelled: GDDR7's cost advantage may narrow in 2026; array and
accumulator areas are estimates; FP8 numerical tooling is immature. All three should be
confirmed by small experiments in P1 before freezing.

## Chapter 9 — Transformer Prefill increments and engineering landing

Chapters 1–8 fixed the HPC core: 8 lane × 4 cores, VLEN = 16384, dual-source group forwarding,
HBLSU/HOLSU, HBM-free storage. This chapter settles three things that bound how far the design
can be engineered: the scalar-core base (CVA6 versus OpenC906) with the three-level MMU and a
decision against hardware zero-overhead loops; five core-level increments aimed at the Prefill
phase (high-intensity GEMM plus long-context non-linear operators — Decode is inherently
bandwidth-bound on non-HBM memory and is not forced); and a quantified area, power and
multi-precision ceiling from `PrefillAccelConfig`.

### Scalar-core base: CVA6 with CV-X-IF beats OpenC906

Chapter 7 showed that a Nanhu-class 6-issue out-of-order core at 8 lanes eats 81% of compute
area, so the scalar core must stay within 10–15% of per-core compute area (below 1 mm² at 8
lanes) and act as a decoupled issue front end. Among open 64-bit in-order cores, **CVA6 is
clearly the better unique code base**:

| Dimension | CVA6 (OpenHW) | OpenC906 (T-Head open release) | Engineering impact |
| --- | --- | --- | --- |
| Decoupled vector interface | native **CV-X-IF**; Ara, Ara2 and AraXL attach to it and have taped out | no general decoupled wide-vector interface; internally coupled to old **RVV 0.7.1** | CVA6 extends smoothly to 2 vector issue ports plus a VType Cache; C906 needs its decode and issue stages rewritten |
| Microarchitecture and area | 6-stage in-order, out-of-order writeback; 1.35 GHz and ~900 kGE at 22 nm (~0.44 mm² at 16 nm) | 5-stage in-order; slightly tighter commercial PPA and scalar IPC | at f_s ≤ 3% the scalar IPC difference is invisible; CVA6 already meets area and frequency |
| MMU and extensibility | clean SystemVerilog module boundaries, standard Sv39 with Sv48 evolution | Verilog-2001, macro-dense, bound to T-Head private extensions, slowing upstream | SX-RV needs deep LSU/MMU boundary changes plus four custom-instruction classes (custom-0); CVA6 costs an order of magnitude less to modify |
| Verification and evolution | native RISCV-DV, Spike and Verilator; community dual-issue CVA6 on the roadmap | depends on custom toolchains; upgrading means switching to a completely different C910 code base | if f_s > 3% is measured, CVA6 can go dual-issue while keeping CV-X-IF |

**Engineering decision:** CVA6 + CV-X-IF as the base, borrowing two C906 microarchitectural
ideas — post-increment memory access (lowering *k*) and a compact branch/loop predictor — and
**no ISA-level hardware zero-overhead loop**. At 8 lanes and VL = 256 a vector instruction
occupies 32 cycles and a loop body 64–128 cycles, so scalar control is 2–4% of the time and
already hidden by the 8-entry queue; ZOL adds architectural state that pollutes exceptions and
context switching and has no upstream LLVM support. For short vectors (VL = 16–32) the answer
is `addi`+`bne` macro-fusion, a loop predictor, 2–4× software unrolling and a 60 kGE dual
vector issue port.

### Three-level MMU: keeping the AP first-class without a per-element TLB explosion

The three levels resolve the tension between Chapter 6 (HBLSU drops the per-element MMU) and
Chapter 1 (the AP runs a complete process): control plane precise, data plane graded.

| Path | Translation and protection | Exception model | Why |
| --- | --- | --- | --- |
| Scalar core (CVA6) | full Sv39/Sv48 MMU (L1 ITLB/DTLB + shared L2 TLB + PTW) | precise | complete processes, system-call proxying, debug, page protection |
| HBLSU (unit-stride wide path) | **first-and-last lookup plus segment/large-page TLB** (no per-element TLB) | instruction-precise, checked before issue | a 256 × 64-bit unit-stride access spans only 2 KB — at most two 4 KB pages, essentially never a page at 2 MB — so two lookups validate the whole vector instruction and handle the crossing split: no port explosion, and multi-process virtual-memory isolation preserved |
| HOLSU (gather, scatter) | small L1 vTLB + shared L2 TLB + merged-request PTW | non-precise at vector boundaries (`issue-as-commit`) | one element per cycle per unit today (8–16 is the Phase 3 target, Aurora's half-rate policy the reference); explicit fences when one array is shared with scalar or HBLSU |

### Five core-level increments for Prefill

1. **Fixed 32 × 32 × k inner/outer-product matrix array (MXU) with a two-level hybrid
   accumulator.** Beside each 8-lane core sits a 32 × 32 × k-deep dot-product array (k = 4 at
   FP8: 4 096 MAC/cycle = 8 192 FLOP, 13.11 TF per core at 1.60 GHz, **52.43 TFLOPS across
   four cores**; k = 8 at MXFP4: **104.86 TFLOPS across four cores**), with eight 4 KB logical
   accumulator tiles (32 KB of swizzled 2D-banked 1R1W SRAM plus a 4 KB active DFF shadow).
   It does not consume the 64 KB VRF, and it overlaps a 2×2 macroblock computation with a
   background epilogue (softmax, RMSNorm, quantisation) 100%.
2. **Microscaling support (OCP MXFP8 / MXFP6 / MXFP4) on its own rail.** Vector length 256 is
   exactly 8 × 32 — eight complete MX blocks — and the 32 × 32 accumulator row width aligns
   with the 32-element block, so a 128-byte E8M0 scale register file sits beside the MXU/VFU:
   one 64-bit scalar load fills all eight block scales for a 256-element vector. The array
   input does narrow-mantissa dot products, aligns exponents every 32 elements, and accumulates
   into FP32; the writeback path performs 32-element-window max-abs dynamic quantisation inside
   `vst.acc`, removing the software two-pass scan.
3. **Scalar core writes descriptors; a cluster-level Async 2D Tile DMA moves data.** CVA6
   computes tile coordinates, base address, strides and clip bounds (3–5 scalar instructions
   into a descriptor queue); the DMA engine moves data over a **direct LLC/GDDR7 ↔ 4 MB SPM
   path that bypasses both VRF and vector LSU**, doing 2D strided transfers, automatic
   out-of-bounds zero fill and XOR swizzle against bank conflicts, synchronised by
   `dma.wait(tag)`. This removes the vector LSU from the critical path.
4. **Low-precision SFU and tree reduction.** Following Aurora's dedicated complex pipe, each
   8-lane core gets **four BF16/FP32 SFUs** (10–12-bit LUT plus piecewise quadratic,
   covering `exp2`, `log2`, `rcp`, `rsqrt`, `sin/cos`), about 1/5–1/4 the area of an FP64 FMA
   and 8–12× the throughput of a software polynomial; the central Permutation Unit gains tree
   reduction and a single-pass online-softmax path.
5. **Tile-based (Triton / TileIR / MLIR) interfaces.** Four minimal interfaces let the compiler
   treat a 2D tile as a first-class object: (a) expose the 4 MB SPM as an explicit scratchpad
   address space with 2D DMA primitives; (b) let dedicated accumulators support orthogonal
   row/column access through XOR swizzle (zero-cost transpose in hardware) with extended
   `vld.acc` / `vst.acc` / `vrgather.acc` semantics; (c) rely on dual-source group forwarding,
   early WAR release and the 8-entry window for back-to-back short tiles with no bubbles;
   (d) keep the MLIR/Triton backend to four primitive groups — `tile.dma_load/store`,
   `tile.mma`, `vec.sfu`, `vec.reduce` — while retaining `vrec`/`vscan` for HPC and
   Mamba/SSM sequence models.

### Accumulator physical design: defeating the "half the precision, four times the capacity" trap

At DLEN = 64 B/cycle with a pure k = 1 outer product and a full FP32/FP64 accumulator, tile
capacity quadruples as precision halves (FP64 0.50 KB → FP32 1.00 KB → BF16 4.00 KB → FP8
16.00 KB → MXFP4 64.00 KB; eight tiles would be 512 KB). SX-RV fixes the **physical tile
geometry at 32 × 32 × FP32 (4 KB per tile, with FP64 reusing half a tile as 16 × 16)** and
absorbs the element doubling into the MAC reduction tree's inner depth k (1 → 2 → 4 → 8),
locking total accumulator capacity at eight tiles = **32 KB**.

Physically it is a two-level hybrid rather than a flip-flop heap: (a) the **32 KB main pool**
is 32 banks of 1 KB (256 × 32-bit) 1R1W SRAM, XOR-interleaved by `bank_id(r,c) = (r ⊕ c) mod
32`, so any full row and any full column (128 B each) are single-cycle, conflict-free; (b) a
**4 KB active shadow register** (one tile, 196.6 kGE) holds the hot tile and connects straight
to the reduction tree's tail, removing per-cycle SRAM port contention. The 32 KB swizzled SRAM
is 0.040 mm² at 16/14 nm and 0.021 mm² at 7 nm — 35–50× denser than a pure DFF implementation
at 2.03 mm² and 0.73 mm².

### Three-layer VRF supply decoupling: no multi-port SRAM

At 32 × 32 × k, the raw A + B read demand is a constant **256 B/cycle** at every precision.
Three mechanisms remove the port bottleneck:

- **Super-wide banked VRF.** The 64 KB VRF spreads over 8 lanes (8 KB each); each lane is
  **eight 1 KB, 128-bit-wide 1R1W SRAM banks**. Each lane reads two staggered banks per cycle
  for 32 B, so eight lanes deliver **256 B/cycle** of raw read bandwidth with no expensive
  2R1W/3R1W SRAM.
- **2×2 macroblock broadcast latch.** Scheduling four logical tiles (`C00, C01, C10, C11`) to
  reuse the same A/B slices twice halves external read demand to **128 B/cycle** (96 B/cycle
  when expanded to a 2×4 eight-tile macroblock), leaving half the VRF bandwidth for concurrent
  vector/SFU epilogue work.
- **SPM → MXU B-port bypass.** Weights prefetched by the 2D tile DMA into the 4 MB SPM stream
  straight into the MXU broadcast bus over a dedicated B port, bypassing the VRF entirely;
  the VRF then only supplies activations (64–128 B/cycle).

### Extending `vld` / `vst` / `vrgather` to the matrix accumulator

Each 4 KB tile is exposed to the ISA as 32 row slices (`.h`) or column slices (`.v`) of 128 B,
with XOR swizzle giving single-cycle access in both directions: (a) `vld.acc.h/.v` and a
whole-tile `vld.tile` let HBLSU or the 2D DMA load bias and residual directly into the
accumulator, bypassing the VRF write port; (b) `vst.acc.h/.v` supports a **zero-cost 32×32
transpose** through `.v` reads and performs FP32→BF16 rounding or 32-element-aligned MXFP8/MXFP4
online quantisation with E8M0 scale packing in the writeback pipeline; (c) `vrgather.acc` reads
across banks into the central Permutation Unit, allowing indexed rearrangement between
accumulator slices and the VRF (attention-mask compression, top-K extraction, RoPE
interleaving) without spilling a 4 KB tile, and lets HOLSU gather embeddings straight into
accumulator rows.

### Multi-precision GEMM ceiling at 1.60 GHz

| Precision | Array M×N×k | MAC/cycle/core | Per core | 4 cores | 8 cores | 2×2 read bandwidth | 2×2 intensity |
| --- | --- | --- | --- | --- | --- | --- | --- |
| FP64 | 16 × 16 × 1 | 256 | 0.82 TF | 3.28 TF | 6.55 TF | 128 B/c | 4.0 FLOP/B |
| FP32 | 32 × 32 × 1 | 1 024 | 3.28 TF | 13.11 TF | 26.21 TF | 128 B/c | 16.0 FLOP/B |
| BF16 | 32 × 32 × 2 | 2 048 | 6.55 TF | 26.21 TF | 52.43 TF | 128 B/c | 32.0 FLOP/B |
| FP8 | 32 × 32 × 4 | 4 096 | 13.11 TF | **52.43 TF** | **104.86 TF** | 128 B/c | 64.0 FLOP/B |
| MXFP4 | 32 × 32 × 8 | 8 192 | 26.21 TF | **104.86 TF** | **209.72 TF** | 128 B/c | 128.0 FLOP/B |

### Cycle-accurate validation (`sxrv/sim.py`)

A cycle-accurate simulator with 192 physical registers and renaming, a decoupled vector
instruction queue, dual-source group chaining, multi-level memory latency and per-bank
conflict modelling produced four results that fixed the design.

1. **1 issue + 2 vector ports is a strict sweet spot; a third port adds 0.0%.** For VL ≥ 32
   (≥ 4 beats) on DAXPY/Stencil and for 32-element-block MX GEMM (`vmmacc.k32`), `1i-2p`
   saturates the main units at **95.5–99.4%** and clears `1i-1p`'s port conflicts (up to 2 903
   cycles) to zero. Going to `1i-3p` gains 0.0% on all twelve workloads. Only at VL = 16 does
   the front end starve (48.1%), and 4× unrolling with post-increment restores **74.2%**,
   level with un-unrolled dual-issue `2i-3p` at 75.1%.
2. **Memory latency forces the window from 8 to 16.** Sweeping five levels — SPM 4 cycles,
   LLC 28, GDDR7 110, DDR4-3200 128, DDR3-1600 145 — `VIQ = 8` saturates only on SPM. At LLC
   latency and VL = 32 it falls to 76.1%, and `VIQ = 16` restores **92.8%**; at GDDR7/DDR4/DDR3
   latency and VL = 64, 8 → 16 moves 51.5/45.0/40.2% up to **89.4 / 82.8 / 74.6%**, for
   +0.42 mm² at 7 nm.
3. **Three levels of bank conflict, and XOR hashing.** VRF bank conflicts cost 0.0% with eight
   128-bit 1R1W banks per lane; column-direction accumulator writeback (`vst.acc.v`) without
   swizzle bursts 1 792 conflict cycles and drags the MXU to 88.8%, while `(r^c)%32` XOR
   swizzle zeroes it and yields **98.3%**; a hypothetical HOLSU at 16 elements/cycle against 32-bank
   LLC/SPM achieves only **41.6%** effective throughput randomly and **6.2%** at
   `stride = 32`, so LLC/SPM address decoding must include XOR bank hashing.
4. **Dual Q-tile ping-pong FlashAttention, and the memory boundary.** Two Q-tiles (32×128 each)
   ping-ponging over one shared SPM KV block lift MXU utilisation from 66.1% to **87.9%**
   (+21.8%), with `1i-2p` indistinguishable from `1i-3p`/`2i-3p` at 88.0%. Counting the
   effective off-chip bandwidth of four cores at 1.60 GHz:

| Off-chip memory (4 cores @ 1.60 GHz) | Per-core bandwidth / latency | DAXPY ceiling | GEMM (M=64) | GEMM (M=256) | Dual-Q FlashAttn (MXU) |
| --- | --- | --- | --- | --- | --- |
| DDR3-1600 (4 ch, 43.5 GB/s) | 6.8 B/c / 145 c | 10.6% | 5.3% | 8.5% | 10.6% |
| DDR4-3200 (4 ch, 87.0 GB/s) | 13.6 B/c / 128 c | 21.2% | 10.6% | 17.0% | 21.2% |
| **GDDR7-32000 (4 dev, 435.2 GB/s)** | **68.0 B/c / 110 c** | **100.0%** | **53.1%** | **85.0%** | **87.9%** |

The boundary is stark: saturating a four-core 52.43 TF FP8 MXU needs an arithmetic intensity
of **1 205 FLOP/B** on DDR3-1600 and **602 FLOP/B** on DDR4-3200 (only reachable by very large
macroblocks inside the 4 MB SPM, or by reusing one KV block across 8–10 Q-tiles), whereas
**four GDDR7-32000 devices (68.0 B/c per core)** cross the 64 B/c HBLSU threshold and put
DAXPY, large GEMM and dual-Q FlashAttention simultaneously in the compute-bound regime.

### `sxrv` quantification: incremental area, power and compute

The full specification is implemented as an optional `PrefillAccelConfig` (default
`enabled = False`, so every existing HPC anchor backtest is unaffected;
`ScalarConfig.vec_iq_depth` has been raised to 16 per the simulation). Against the default
target — **4 cores × 8 lanes + CVA6 + 2 vector issue ports + 16-entry VIQ + GDDR7-32000 ×4 +
16 MB LLC at 1.60 GHz** — before and after:

| Node (@ 1.60 GHz) | Configuration | Die mm² | Power W | Wafer yield | Die cost USD | FP64 / FP8 / MXFP4 peak |
| --- | --- | --- | --- | --- | --- | --- |
| 16/14 nm | 4×8 baseline (HPC only, VIQ=16) | 89.60 | 60.30 | 92.4% | 7.99 | 102.4 GF / — / — |
| 16/14 nm | 4×8 + Prefill increment (32×32×k) | 123.84 (+38.2%) | 68.61 (+13.8%) | 89.6% | 11.38 | 102.4 GF / **52.43 TF** / **104.86 TF** |
| 7 nm | 4×8 baseline (HPC only, VIQ=16) | 42.31 | 54.96 | 95.5% | 7.95 | 102.4 GF / — / — |
| 7 nm | 4×8 + Prefill increment (32×32×k) | 57.02 (+34.8%) | 58.02 (+5.6%) | 94.0% | 10.89 | 102.4 GF / **52.43 TF** / **104.86 TF** |

Module-level area, before the die-level coefficients: at 16/14 nm the new compute and control
blocks total **11.95 mm²** (four MXUs plus 4 KB active DFF plus 32 KB swizzled SRAM = 11.13;
SFU and reduction 0.48; MMU extension 0.23; 2D DMA 0.11) and the 4 MB explicit SPM is
**5.17 mm²**. At 7 nm the same blocks total **4.68 mm²** (MXU and accumulator 4.36, SFU 0.19,
MMU 0.09, DMA 0.04) with SPM at **2.67 mm²**.

In one sentence: **at 7 nm, +14.7 mm² of die (+34.8%) and +3.06 W (+5.6%) buys 52.43 TF of FP8
and 104.86 TF of MXFP4 Prefill throughput while retaining the full 102.4 GF FP64 HPC
capability, with a simulated 1i-2p / VIQ=16 front end and complete virtual-memory protection.**
