# 01 — SX lineage, ISA choice, and the Aurora lessons

*Chapters 1–3. Three questions: which SX invariants survive thirty-five years, how RVV 1.0
carries them, and what the modern SX-Aurora teaches about write policy, bandwidth ladders
and register organisation.*

## Chapter 1 — Invariants and generational trade-offs

The 1987 paper's parameters belong to 1985. Six properties do not, and they are the actual
design kernel.

1. **Register-to-register organisation.** All vector work happens between vector registers;
   memory is reachable only through load and store. SX-2 held intermediate results in 40
   registers of 256 words (80 KB).
2. **Parallelism hidden inside pipeline groups.** Four identical vector pipelines, each
   computing every fourth element of the same operation. Software sees one pipe; the
   unrolling is hardware's job.
3. **Functional heterogeneity.** Each group carried four independent pipes — add, multiply,
   logical, shift — so four instructions of different character could be in flight at once.
   This is what separated SX from its Cray contemporaries.
4. **Masks are first-class.** Eight 256-bit mask registers plus mask logic and
   compress/expand made an `IF`-carrying `DO` loop vectorisable as a whole.
5. **Full access-pattern coverage.** Unit stride, arbitrary constant stride (the paper is
   emphatic that odd strides barely slow down), gather and scatter.
6. **The scalar side does subtraction.** 128 × 64-bit registers, three-operand forms,
   load/store only, 64 KB split cache, 2 KB instruction buffer — simplicity bought cycles.

What must *not* be copied is equally clear: 6 ns bipolar clocking with liquid cooling,
512-way interleaved SRAM main memory, an 80 KB vector register file, and a host ACOS
machine running the operating system. CMOS, HBM-class memory, on-chip SRAM and a
multi-core SoC each replaced one of these.

Table 1 puts ten generations in one frame. Peak per CPU rises ~240×; usable main-memory
bandwidth per FLOP falls to roughly one sixteenth. That second curve is the key to every
trade-off later in this document.

| Generation | Process / clock | Peak per CPU | Vector organisation | Vector registers | Main-memory bandwidth | Landmark |
| --- | --- | --- | --- | --- | --- | --- |
| SX-1/2 (1983) | bipolar, 6 ns / 167 MHz | 0.285 / 1.3 GF | 4 groups × 4 pipes | 40 × 256 × 64 b = 80 KB | 11 GB/s, 8.2 B/Flop | first > 1 GF; CP/AP pair |
| SX-3 (1989) | bipolar, 2.9 ns / 340 MHz | 5.5 GF | 4 groups, 2 add + 2 multiply each | — | — | 5.5 GF single core; multiply-add chaining |
| SX-4 (1994) | CMOS 350 nm / 125 MHz | 2.0 GF | up to 8 groups | — | — | moves to CMOS, air cooled, clock regresses |
| SX-5 (1998) | 250 nm / 250 MHz | 8.0 GF | 8 groups | — | 64 GB/s, 8 B/Flop | back to 8 GF |
| SX-6 (2001) | 150 nm / 500 MHz scalar, 1 GHz vector | 8.0 GF | 8 lanes, vector clock 2× scalar | 72 × 256 × 64 b = 144 KB, 8 foreground + 64 background | 32 GB/s, 4 B/Flop | single chip; no vector data cache; 4-way OoO scalar |
| SX-8 (2004) | 90 nm / 1 GHz scalar, 2 GHz vector | 16 GF | 8 lanes | — | 64 GB/s, 4 B/Flop | first hardware SQRT |
| SX-9 (2007) | 65 nm / 3.2 GHz | 102.4 GF | 8 groups × 6 pipes, 2 multiply + 2 add + logical + mask | 144 KB | 256 GB/s, 2.5 B/Flop | 256 KB on-chip ADB |
| SX-ACE (2013) | 28 nm / 1 GHz | 64 GF/core, 4 cores/die | 4 cores, multiple pipes per core | 64 data + 8 arithmetic + 16 mask | 64 GB/s/core, 1 B/Flop | multi-core; memory network on die |
| Aurora (2018) | 16 nm / 1.6 GHz | 307 GF/core, 8 cores | 32-way SIMD × 3 FMA + 2 ALU + divide | 64 × 256 × 64 b = 128 KB | 1.22 TB/s, 0.5 B/Flop | x86 host + PCIe; out-of-order VPU |
| Gen2 (2020) | 16 nm / 1.6 GHz | 307 GF/core, 8–10 cores | same | 64 vector registers | 1.53 TB/s | 10 cores, 3.07 TF |

### Parallelism: from pipeline groups to lanes to cores

SX-2 used four groups of one-element-wide pipes. SX-3 stayed at four groups but doubled to
two add and two multiply pipes each, 16 pipes reaching 5.5 GF. SX-4 went to eight groups.
SX-6 put eight replicated pipes on one die and ran the vector clock at twice the scalar
clock. SX-9 reached 8 groups × 6 pipes at 3.2 GHz. Aurora switched to 32-way SIMD × 3 FMA
and stacked eight cores to 2.45 TF.

What changes is where the parallelism is placed; what does not change is that the ISA
exposes one vector instruction. **Design consequence:** lane count is a parameter (prototype
4, target 16–32); the same RVV binary runs on all three with different performance and
identical results — the thing SX wanted and could not fully have with a proprietary ISA.

### Vector length and register file: 256 never moved

From 1983 to 2020 the vector length stayed at 256 elements of 64 bits. What moved was the
register count and total capacity: 40 registers on SX-2 (80 KB), 72 on SX-6 (144 KB, 8
foreground + 64 background), 144 KB on SX-9, 64 registers on Aurora (128 KB). SX-6's
background registers were effectively a vector cache hiding memory latency.

**Design consequence:** the SX-class configuration takes VLEN = 16384, so one vector
register holds exactly 256 double-precision elements and one instruction covers one whole
SX vector. The price is that RVV exposes 32 architectural registers, 64 KB total — less than
half of SX-9. LMUL = 8 gives four large vectors and compiler blocking fills the rest. If
measured spill rates justify it, a software-managed background register region reintroduces
SX-6's two-level register file.

### Memory hierarchy: from cacheless to a large cache

SX-2 offered 8.2 bytes of main-memory bandwidth per FLOP; SX-6 dropped to 4 and stated
explicitly that the vector unit had no data cache, relying on deep pipelining to overlap
accesses; SX-9 added a 256 KB on-chip ADB; Aurora gave each core 256 KB of L2 and the chip
16 MB of LLC, leaving 0.5 bytes per FLOP.

**Design consequence:** pure cacheless is not an option. Per core: 256 KB–1 MB vector L2,
8–16 MB LLC, and 4 MB of software-managed SPM used as an ADB — absorbing gather/scatter and
holding blocks that are reused. At the target 102.4 GF and 512 GB/s the ratio is about
5 B/FLOP, between SX-6 and SX-9 and therefore achievable.

### Scalar side and system: three deformations of the CP/AP split

SX-2's CP was an ACOS host doing OS, compilation, scheduling and all I/O; the AP only
computed. SX-6 and SX-9 put scalar and vector units on the same die and ran the OS on the
scalar side, dissolving the pair. Aurora reintroduced a host — x86 over PCIe — but runs the
whole application on the VE, forwarding system calls to the host through VEOS.

**Design consequence:** the CP does not have to be a special machine; four commodity RV64GC
application cores running Linux, LLVM and I/O are enough. The AP must be able to execute a
complete process, otherwise the design degenerates into GPU-style kernel offload and loses
SX's "vectorise the whole program" advantage. The interconnect is CXL.mem with doorbells and
descriptor rings, not a DMA-copy model.

### Clock and efficiency: 3.2 GHz was the end

Frequency climbed from 167 MHz to 3.2 GHz, then Aurora retreated to 1.6 GHz. SX-9 drew about
1 875 W per CPU; SX-ACE reached 256 GF at 469 W with four 1 GHz cores. The direction is
plain: stop chasing frequency, go wide and multi-core. **Design consequence:** 1.6 GHz,
16–32 lanes, four cores per die, 60–100 W per core.

### Compatibility: a fixed-length ISA is VLEN-independent

SX kept binary compatibility across generations because the vector length was fixed at 256 —
and paid for it by forcing software to assume that length forever. RVV solves the same
problem with a VLEN-agnostic programming model: one binary runs on a 4-lane FPGA and a
32-lane ASIC. **Design consequence:** use only standard RVV plus four custom opcode classes,
and give every custom instruction a software fallback so implementation changes never touch
the program.

## Chapter 2 — ISA route: RVV 1.0 plus four custom classes

### Four routes compared

| Route | What it buys | What it costs | Verdict |
| --- | --- | --- | --- |
| Pure RVV 1.0 | complete ecosystem, well verified; masks, compress, gather/scatter all present | no recurrence or expand; bit reversal takes two instructions; multi-pipe concurrency left to the compiler | the baseline |
| RVV + three custom classes | adds the SX-specific operators while keeping toolchain and binary compatibility | LLVM extension and verification effort | **recommended** |
| Fully custom SX ISA | closest to the original, encodings free to optimise | no compiler, OS or test ecosystem — replaying 1987 | rejected |
| RoCC coprocessor | fast prototyping, reuses Rocket/CVA6 memory system | instruction carries only two scalar sources; cannot hold vector registers or vtype; state not in the context | auxiliary units only |

RoCC cannot be the main path for a concrete reason: RVV state is architectural
(`mstatus.VS`, `vtype`, `vl`, `vstart`) and must participate in context switching and signal
handling. A RoCC instruction encodes two scalar sources and one destination — not enough for
`vd/vs1/vs2` plus `vtype`. Hwacha could live on RoCC only because it defined its own vector
registers and instruction format; it is not RVV. Custom extensions belong in the two
custom major opcodes the ISA reserves for them (`0x0B` custom-0 for the SX vector
operators, `0x2B` custom-1 for matrix and DMA), sharing the vector register namespace and
`vtype`. They do *not* belong in OP-V `funct3 = 111`: that is the vector-configuration
encoding (`vsetvli`/`vsetivli`/`vsetvl`), and taking it for a private map is what report
`15` had to undo.

### Mapping SX capabilities onto RVV

| SX capability | RVV 1.0 | Gap and remedy |
| --- | --- | --- |
| contiguous load/store | `vle64.v` / `vse64.v` | direct, plus whole-register variants |
| constant stride, odd strides at full speed | `vlse64.v` / `vsse64.v` | ISA covers it; "full speed" is a microarchitectural promise delivered by bank hashing and SPM |
| list vector / indirect addressing | `vluxei64.v` / `vsuxei64.v` | direct; the hard part is TLB and out-of-order request queues |
| masks and mask logic | `v0.t` plus `vmand` / `vmor` / `vmnand` / `vmxor` | more flexible than eight dedicated mask registers, but masks consume vector registers |
| compress | `vcompress.vm` | direct |
| expand | none | three `vrgather` + `viota`, or a custom `vexpand.vm` |
| recurrence `A_i = B_i + A_(i-1)·C_i` | none | `vrec`; software needs slide plus mask expansion at O(VL log VL) |
| FFT bit-reversal addressing | Zvkb `vbrev8` + `vrgather` | two instructions; add `vbrev.v` if FFT is a primary workload |
| length 256, 40 registers | VLEN, LMUL, 32 registers | VLEN = 16384 aligns to 256 elements; 8 registers fewer, covered by blocking |
| four parallel groups, chaining | not visible to the ISA | lane count plus element-group scoreboard — pure microarchitecture |

### The four custom classes

| Instruction | Semantics | Use | Encoding |
| --- | --- | --- | --- |
| `vrec.vv vd, vs1, vs2` | `vd[i] = vs2[i] + vs1[i] × vd[i-1]`, serial per element | first-order linear recurrence, IIR, iterative solvers | custom-0 `0x0B`, `funct3 = 000`, `funct6 = 000000` |
| `vrec.vf vd, vs2, rs1` | same with a scalar multiplier | scalar-coefficient recurrence | custom-0 `0x0B`, `funct3 = 000`, `funct6 = 000001` |
| `vscan.vv vd, vs1, vs2` | prefix from `vs1` over `vs2`; operator selected by `funct6` | compression, segmentation, sparse format conversion | custom-0 `0x0B`, `funct3 = 001` |
| `vexpand.vm vd, vs2` | expand source elements into mask-selected destination positions | SX expand | custom-0 `0x0B`, `funct3 = 010` |
| `vbrev.v vd, vs2` | bit-reverse each 64-bit element | FFT reordering | custom-0 `0x0B`, `funct3 = 011` |

Each custom instruction must be gated by a CSR, trap as illegal when unimplemented, and have
an equivalent software sequence. That is SX's own lesson: a dedicated instruction yields a
sharp local win, but without compiler support it becomes dead code.

## Chapter 3 — What Aurora actually teaches

### The hierarchy is two levels of division of labour, not three levels of cache

Calling VE10/VE20 "three-level cache" misleads design. The real split:

- **Scalar side (SPU):** two 32 KB L1s (instruction and operand) plus a 256 KB unified L2
  with hardware prefetch. Scalar accesses go here.
- **Vector side (VPU):** vector accesses **bypass L1/L2** and hit the shared on-chip LLC
  directly. 16 MB, 8 blocks × 2 MB, 2D-mesh NoC plus ring, 128 B lines, 128 banks (8 groups
  × 16), aggregate bandwidth above 3 TB/s.
- **LLC properties:** memory-side, write-back, inclusive of L1/L2, with ADB/MSHR function
  built in (merging identical in-flight requests), automatic data scrubbing, and an
  *assignable data buffer* — a vector access instruction can carry a flag steering
  replacement priority, turning SX-9/SX-ACE's software-controlled ADB into per-instruction
  programmability.
- **Memory:** six HBM2 controllers to six stacks (1.22 TB/s on VE10, 1.53 TB/s on VE20).

VE30 adds a fourth thing: 16 cores, 64 MB LLC (4×), HBM2E 96 GB at 2.45 TB/s, and **a
per-core private 2 MB unified L3 that is write-through and software-bypassable per
instruction**. The motive was cache-resident applications hurt by NoC congestion and LLC
contention. The LLC also gained compute capability (indirect vector accumulate inside the
LLC) and supports partitioning cores, LLC and HBM into two NUMA nodes.

### Write-back and write-through are not alternatives

This is the single most transferable finding. Aurora runs **write-back on the shared
memory-side LLC and write-through on the private L3, simultaneously, each for its own
reason.**

| Level | Policy | Why |
| --- | --- | --- |
| Shared LLC (memory-side) | write-back | NEC's stated reason: write-back makes coherence between cores, and between LLC and memory, easy to guarantee, and it suits shared-memory parallelism (auto-parallelisation, OpenMP). The harder constraint is bandwidth: vector stores alone are 409.6 GB/s per core; writing through to HBM every time, a 1.22–2.45 TB/s die cannot absorb it. The LLC must absorb writes. |
| Private L3 (VE30) | write-through | A private write-back layer would leave several cores holding dirty lines, and snoop traffic grows with the square of core count — the exact NoC congestion VE30's paper names. Write-through gives dirty data a single home (the shared LLC) and leaves the private layer as a read bandwidth/latency filter; with bypass, streaming vector data skips it entirely and never pollutes it. |

> **Transferable rule: private tier write-through and bypassable, shared tier write-back.**
> One structure solves three problems at once — write bandwidth absorption, coherence
> traffic, and streaming data not polluting caches. SX-RV copies this rather than choosing
> between "cache" and "no cache".

### From cacheless to a bypassable L3: four steps

| Machine | Vector data cache | Mechanism and measured effect |
| --- | --- | --- |
| SX-6 | none | pure main-memory bandwidth: 32 GB/s against 8.0 GF, about 4 B/FLOP. The end of the cacheless road. |
| SX-9 | 256 KB on-chip ADB, software controlled | with bypass. On an ADB hit the chip guarantees 4 B/FLOP (409.6 GB/s); off-chip it falls to 2.5 B/FLOP. Measured: Earthquake 1.7×, Land Mine +20%, Plasma (indirect) +35%. The cost is conflict with conventional optimisations such as loop unrolling. |
| SX-ACE | 1 MB per core, 4-way, 16 banks | load 256 GB/s, store 128 GB/s; **per-instruction bypass flag**; MSHR merges identical in-flight requests. |
| Aurora VE10/20 | shared 16 MB write-back LLC | memory-side, inclusive, 128 B lines, 128 banks, over 3 TB/s; ADB/MSHR built in; assignable data buffer makes replacement priority per-instruction programmable. |
| Aurora VE30 | 2 MB write-through L3 per core plus 64 MB LLC | L3 bypassable per instruction; LLC 4× capacity, 2.13× bandwidth, with compute capability. |

The quantitative driver: bytes of main-memory bandwidth per FLOP fell from 8.2 on SX-1 to
0.5 on Aurora. Whatever bandwidth is missing has to come from cache, so **cache size is a
function of the bandwidth gap, not "good enough hit rate"**.

### Single-core sizing: how 307 GF is assembled

The VE core has four vector pipes, each 32-way and 8 cycles deep: FMA0 and FMA1 (floating
multiply-add and integer multiply), ALU0/FMA2 (integer add/multiply, mask, floating
multiply-add) — 96 FMAs in total — plus one pipe for memory-related operations, 32 vector
processing units (VPP). A dedicated complex-arithmetic pipe handles vector sum, divide and
mask population count so the main pipes do not stall. Peak: 3 × 32 × 2 × 1.6 GHz = 307.2
GFLOPS double precision.

Per-core memory capability is 409.6 GB/s load plus 409.6 GB/s store. Three ratios together
explain the sizing:

| Supply level | Bytes per FLOP | Meaning |
| --- | --- | --- |
| per-core vector access | 1.33 B/FLOP | the core is sized to this: 409.6 GB/s ÷ 307.2 GF |
| die-level LLC aggregate | 1.22 B/FLOP | 3 TB/s ÷ 2.46 TF, essentially matching per-core demand |
| die-level HBM | 0.5 B/FLOP | 1.22 TB/s ÷ 2.46 TF, one third of demand |

> **The LLC is not a small cache that saves area; it is a bandwidth amplifier that multiplies
> HBM by 2.4×.** Cores are provisioned at 1.33 B/FLOP, HBM supplies 0.5, and the LLC covers
> the difference. That is why LLC capacity and bank count must be designed to the
> amplification factor rather than to a hit-rate target.

Consequence for SX-RV: a 32-lane single core (one FMA per lane) at 1.6 GHz is 102.4 GF; with
a 256 B/cycle datapath (409.6 GB/s) the per-core ratio is **4.0 B/FLOP** (not Aurora's 1.33,
which comes from three FMAs per lane at 307.2 GF). With 512 GB/s of HBM the core sees **5.0
B/FLOP**, and the four-core target die at 409.6 GF sees **1.25 B/FLOP**. Only when the
single-core configuration grows to three FMAs, or the die stacks 8–10 cores and pushes
die-level HBM supply toward 0.5 B/FLOP (the floor adopted in the Chapter 12 sweep), does the
LLC have to carry a 2.4× amplification role.

### Pipeline groups: wide SIMD with shallow pipes replaced many narrow groups

SX-2 had four functional groups, each handling every fourth element; eight load and four
store paths could **not** run simultaneously; main memory was 512-way interleaved. SX-9
reached 8 groups × 6 pipes (2 multiply-add) at 3.2 GHz for 102.4 GF. Aurora inverted the
structure: fewer, wider, shallower — 4 pipes × 32-way SIMD × 8 cycles deep, so one 256 ×
64-bit register completes in exactly 8 cycles.

Three reasons for the inversion:

1. **Area.** Control (sequencer, scoreboard, operand queue) is amortised over pipes; wide
   SIMD shrinks control area per element. Ara2's 22 nm data supports this: per-lane area is
   flat at ~600 kGE, while units needing full interconnection explode — MASKU from 38 kGE at
   2 lanes to 1 105 kGE at 16, VLDU from 15 to 1 286. AraXL's hierarchical interconnect
   brings the network to 3% of area and keeps 64 lanes linear.
2. **Clock.** 32-way × 8 deep is achievable at 1.6 GHz with simple control; SX-9's 3.2 GHz
   came from 8 narrow pipes and depth, at higher control cost per FLOP.
3. **Cost.** A 32-way instruction occupies a pipe for only 8 cycles, so start-up (fetch,
   decode, rename, operand collection, fill) becomes a large fraction and must be hidden by
   an out-of-order VPU, vector register renaming and a dedicated vector instruction pipe.
   That dedicated pipe is exactly why Aurora's SPU has one.

For SX-RV: 32 lanes over 256 elements is also 8 cycles, so the same start-up problem
applies. Without renaming, an 8-entry vector instruction queue plus an element-group
scoreboard is the partial substitute; if measurement shows start-up dominates, vector
register renaming (64 architectural to 192 physical) is the next step.

### Registers: 64 architectural, 192 physical, 376 KB

| Machine | Vector registers | Mask registers | Scalar registers |
| --- | --- | --- | --- |
| SX-2 | 40 × 256 × 64 b = 80 KB | 8 × 256 b | 128 × 64-bit |
| SX-6 | 72 (8 foreground + 64 background) | — | 128 |
| SX-ACE | 64 data + 8 arithmetic | 16 | — |
| Aurora | 64 architectural = 128 KB; 192 physical = 376 KB | 16 | 64 |

Three transferable judgements:

1. **Length 256 held for thirty-five years; register count went 40 → 72 → 64.** NEC tried the
   foreground/background split on SX-6 (background registers could not feed functional units
   directly) and abandoned it on Aurora for 64 fully functional registers plus renaming.
   Compilers found the background file hard to use; renaming is general.
2. **Masks went from 8 to 16**, confirming masks as first-class in modern vector code
   (predication, compression, gather control). RVV has only `v0`, a clear SX-RV shortfall.
3. **Aurora paid 2.9× register area for out-of-order** (376 KB physical against 128 KB
   architectural). The register file is the easiest place in a vector core to trade area for
   performance.

Applied to SX-RV: 32 architectural registers × 2 KB is 64 KB, half of Aurora's architectural
file. LMUL = 8 does not add capacity (four 16 KB registers is still 64 KB) — it only changes
naming granularity. The proposal is a **background vector register window** (32 × 2 KB =
64 KB, a CSR-selected base mapping `v0–v31` onto a backing heap) as a P3 extension, bringing
architectural state to Aurora's 128 KB; the cost is +64 KB of register area (only 17% above
Aurora's physical file) and 64 KB more to save on context switch. **Precondition: an
ANALYZER-style spill counter must show the spill rate first.** On the mask side there is a
cheaper win: a 256-bit shadow register behind `v0` so mask reads never occupy a VRF port —
pure microarchitecture, no ISA change.

### The hidden cost of address generation: 32 elements of data, 16 of addresses

VE20's specification contains an asymmetry that is easy to miss: **address generation and
translation run at 16 elements/cycle with at most 17 requests per cycle, while data
forwarding is 409.6 GB/s — 32 elements/cycle**. On unit stride a 128 B line holds 16
double-precision elements and needs one address, so 16 is not a bottleneck; but gather and
scatter need an independent address and TLB lookup per element, so **indirect access is
inherently half rate**. SX-9's ADB measurements agree: Plasma, an indirect-access
application, gained the most (35%).

For SX-RV: 32 lanes with 32 AGUs means 32 translations per cycle and real TLB pressure. The
recommendation is Aurora's arrangement — 16 elements/cycle of address generation with a
32-element/cycle datapath — and to write gather's half rate into the performance model and
the compiler documentation rather than stacking TLB area to chase gather peak.
