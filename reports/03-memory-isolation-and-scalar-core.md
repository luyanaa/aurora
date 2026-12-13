# 03 — Memory access, isolation, and the scalar core (Chapters 6–7)

*Two chapters that decide what the AP domain may assume. The first splits memory access by
pattern and resolves the MMU/coherence/address-rate trilemma without giving up process
isolation. The second replaces "the scalar core must be strong" with two measurable
quantities and a cost table.*

## Chapter 6 — Two LSUs, gather/scatter, and the isolation boundary

### Split by access pattern, not by direction

T1's arrangement is the reference:

|  | HBLSU (high bandwidth) | HOLSU (high outstanding) |
| --- | --- | --- |
| Access pattern | unit stride | constant stride and indexed |
| Datapath | DLEN wide | ELEN wide |
| Key structures | separate load/store paths; Conflict Region Table allows simultaneous activation; Segment Load/Store Regroup Unit realigns segmented accesses | many in-flight transactions plus an Inflight Tracker so independent younger instructions progress |
| Optimises | bandwidth | latency |

The reason is structural: unit-stride access is limited by bytes moved per cycle, indexed
access by round-trip latency per access. One path serving both fails both ways — which is
exactly where Aurora's "32 elements of data, 16 elements of address" asymmetry came from.

The recommendation: unit stride on the wide path, width matched to the lane width; indexed on
the narrow path with a deeper in-flight queue, following HOLSU's Inflight Tracker; the two
paths get separate MSHR budgets. **Constant stride goes with unit stride** — same address
arithmetic, sequential access, and the RTL settles it (`OP_VLD`/`OP_VST` with a stride field
in `sxrv_hblsu`); T1 bundles it into HOLSU because its narrow path has nothing better to do,
which is a fact about T1 and not a principle. T1 keeps only three MSHRs per
memory bank but records thousands of transaction states per instruction in FIFO order —
trading instruction-level ordering guarantees for a small MSHR array.

### Three upgrades the scalar core needs

Chapter 7 concludes the scalar core need not be 2-issue, but that conclusion prices address
computation as a given cost. Move part of it into the vector instruction and *k* falls, which
improves the whole issue-rate model. Three concrete items:

1. **Post-increment addressing.** A vector load uses base + offset and adds the stride to
   base on completion, so one instruction does "load and advance". The scalar core stops
   maintaining a separate `add` per array.
2. **Block address generation.** One instruction generates a whole segment of addresses
   (base + i×stride over VL elements), freeing the scalar loop from address arithmetic.
   SX-2's eight load and four store paths each had independent address generation for this
   reason.
3. **Indices that bypass the scalar core.** Gather indices live in vector registers; the
   scalar core supplies only a base. Aurora's real memory mode is the extreme form — vector
   operations have no precise exceptions, so indexed access needs no per-element
   restartability. The price is debugging difficulty, which belongs in the risk register.

The value of the first item is quantifiable: the model has *k* scalar instructions per vector
instruction, so removing one pointer `add` drops *k* by one; in `VL* = L·(k/w + s)` that is
equivalent to one step up in *w* — free, when *w* is area-constrained.

### Three bus constraints

From T1's documentation, the kind of thing you only learn by building it:

1. **Buses must be FIFO-ordered.** Otherwise TileLink `sourceId` and AXI `AWID/ARID/WID/RID`
   widths explode — one vector instruction can have a thousand in-flight transactions — and
   the reorder unit becomes enormous.
2. **High-bandwidth ports must be MMU-free.** In indexed mode a TLB lookup per element means
   DLEN/32 lookups per cycle and an unacceptable number of in-flight page faults. T1 does not
   support it at all.
3. **No coherence.** High-performance caches cannot absorb DLEN/32 probes per cycle.

> **Consequence: CXL.mem coherence, a per-element MMU, and 16 elements/cycle of address
> generation cannot all hold.** The earlier text asked for all three; it has to become a
> trade-off.

### Resolving the trilemma by pattern

| Path | MMU | Coherence | Why |
| --- | --- | --- | --- |
| Unit stride (HBLSU-like) | no per-element MMU; segment/large-page IOMMU plus physically contiguous regions | through the LLC | bandwidth first; a 256 × 64-bit unit-stride access spans 2 KB, so at 4 KB pages it crosses at most two pages, and at 2 MB pages almost never; two TLB lookups (first and last element) validate the whole instruction and handle the crossing split — no port explosion, no loss of isolation |
| Indexed only (HOLSU) — constant stride stays with the unit-stride unit | yes, small L1 vTLB + shared L2 TLB | explicit fences against scalar and HBLSU | latency first; indexed access is unpredictable and needs page protection; mixed use of one array across paths requires a runtime or compiler-inserted writeback/invalidate barrier |
| Scalar core | full | full | precise exceptions and debug capability |

The cost lands on the software stack and the system boundary: the compiler and runtime must
distinguish the two access classes. To avoid contradicting Chapter 1's "the AP is a
first-class execution environment", HBLSU gives up the *per-element TLB walk*, not process
isolation itself — cross-process protection is carried by the large-page segment table /
IOMMU or by runtime-pinned physical regions, and scalar-to-HOLSU visibility by explicit
compiler-inserted barriers.

### Where gather cost comes from

Four sources: one address per element (N times the address arithmetic of unit stride); one
TLB lookup per element; poor cache-line utilisation (a 128 B line may deliver 8 useful
bytes); and bank conflicts when several addresses in one cycle hit the same bank.

Historical coordinates: Cray-1 had **no** gather/scatter — indirect addressing went through
the scalar unit. CDC Star-100 and TI ASC were memory-to-memory machines where gather existed
naturally but with large start-up cost. SX-2 supported gather/scatter with eight load and
four store paths that could not operate simultaneously.

### Measured area and rate

Aurora generates and translates 16 addresses per cycle against a 32-element data path, so
gather is inherently half rate. On area, Ara2's 22 nm measurements (kGE, VLEN = 2 KiB):

| Unit | 2 lane | 4 lane | 8 lane | 16 lane |
| --- | --- | --- | --- | --- |
| MASKU | 38 | 97 | 300 | 1 105 |
| VLDU | 15 | 45 | 212 | 1 286 |
| VSTU | 8 | 21 | 64 | 332 |
| SLDU | 24 | 48 | 94 | 196 |

VLDU grows 6.1× from 8 to 16 lanes, VSTU 5.2×. **Gather/scatter area is super-linear in lane
count and cannot be solved by adding lanes**; every lane sweep must constrain VLDU/VSTU
separately instead of reusing the FMA per-lane increment.

### Four improvements

1. **Hierarchical shift network (EARTH's DROM).** Gather/scatter through a layered shift
   network with order-preserving and separation-preserving conflict freedom.
2. **Stride coalescing (EARTH's LSDO).** Merge several requests inside an aligned MLEN region
   into a single transaction — the constant-stride case. **No open RVV implementation does
   this**: Ara, XiangShan, T1 and Saturn all rely on a segment buffer. This is the
   differentiation point.
3. **Row- and column-accessible VRF (EARTH's RCVRF).** Shifted VRF plus a block cyclic
   shifter removes the segment buffer; Ara's barber's-pole VRF cannot be accessed by column,
   which limits transpose and partial reductions.
4. **High-bit XOR bank hashing**, already used against power-of-two stride conflicts.

EARTH's capability comparison (unit-stride coalescing / stride coalescing): Ara none /
per-element; XiangShan none / segment buffer; T1 none / segment buffer; Saturn segment
buffer; EARTH yes / buffer-free.

### Scatter write conflicts

`A[B[i]]++` translated naively is wrong: duplicate indices make scatters overwrite each
other, so the sequence must be gather, add, scatter, with conflict handling. Berkeley's
vector-processing notes make the point explicitly.

Aurora's answer is to move such work into the LLC, whose VE30 revision can compute, offering
an indirect vector-accumulate instruction — conflict detection can only happen where the data
lives, and doing it in-core means moving whole lines back and forth.

For SX-RV: in-core scatter guarantees only that same-cycle, same-address writes take effect
in order; across cycles no order is promised, matching RVV. Conflict-detecting accumulate
goes to the LLC-side compute path; gather stays modelled at half rate.

### Job flow, from the 1987 figure to a modern runtime

| SX job flow | SX-RV equivalent |
| --- | --- |
| submit, compile, link (CP) | submit on Linux, compile with `-march=rv64gcv` |
| ship the load module to AP memory | runtime allocates in SPM/memory, loads by DMA or CXL mapping |
| start execution | write the descriptor ring, ring the doorbell, AP scheduler picks it up |
| AP runs, I/O forwarded to CP | AP runtime traps with `ecall`, CP proxy handles it through virtio or shared queues |
| termination and accounting | MSI interrupt, cgroup accounting, SPM reclaimed |

Two product forms: a single-chip SoC (CP and AP on one die, SX-6/9 style coupling) and a CXL
accelerator card (Aurora style). Prototype on the SoC — shared memory and debug are simpler;
ship the card, because it inherits the RISC-V server ecosystem.

### Software stack

- **Compiler.** LLVM 19+ RVV backend, VLEN-agnostic; custom instructions exposed as
  intrinsics with TableGen patterns; `-Rpass=loop-vectorize` on by default in CI.
- **Libraries.** BLAS 1/2/3, FFT including bit reversal, STREAM, and the 14 Livermore kernels
  as the regression suite.
- **Performance tools.** A PMU event replicating SX ANALYZER's vector-operation ratio —
  vector element operations per cycle divided by total operations — plus lane utilisation,
  chaining stalls and gather conflicts. SX's sample output reported 98.4%; that is the
  tuning target.
- **Runtime and OS.** Linux on the CP; bare-metal runtime or a small RTOS on the AP; the
  driver exposes `alloc`, `launch`, `sync`; debug through OpenOCD plus a custom trace.

## Chapter 7 — Sizing the AP scalar core: ρ, f_s, and the issue width

Answer first: **a 2-issue out-of-order core is not required.** The reason is not that the
scalar core is unimportant, but that lane count, vector length and issue rate are tied by an
accountable equation, and the target configuration sits well inside it.

### The issue-rate model

One vector operation occupies VL/L cycles; it needs *k* scalar instructions (address
arithmetic, loop control, memory). The iteration period is

```
T = max(k/w, VL/L) + s
```

with *w* the scalar issue width and *s* the start-up cost the queue cannot hide. FPU
utilisation is `U = (VL/L) / T`.

Calibration: Ara2's text reports that a 16-lane core on 32×32×32 matrix multiply reaches "no
more than 16 DP-GFLOP/cycle" against a peak of 32 — 50% utilisation. With k = 4 and w = 1 the
model reproduces exactly that.

With s = 0 the supply and execution curves cross at `VL_cross = L·k/w`, after which the
vector unit is the limit and 100% is reachable. With s > 0, `U = (VL/L)/(max(k/w, VL/L) + s)`
is strictly below 100%, so the knee is marked heuristically at

```
VL* = L·(k/w + s)
```

At `VL = VL*` and s > 0 the utilisation is `(k/w + s)/(k/w + 2s)` — 67% for k/w = 4, s = 4,
the last column of the table.

| Lanes L | 1 issue, s = 0 | 2 issue, s = 0 | 1 issue, s = 4 exposed |
| --- | --- | --- | --- |
| 4 | 16 | 8 | 32 |
| 8 | 32 | 16 | 64 |
| 16 | 64 | 32 | 128 |
| 32 | 128 | 64 | 256 |

Three corollaries:

1. **32 lanes at 1 issue needs VL ≥ 128 to saturate.** VLEN = 16384 caps VL at 256, so the
   configuration fits, and Aurora's 256 sits exactly on the line — which is why SX kept 256
   for thirty-five years.
2. **32 lanes at 2 issue is equivalent to 16 lanes at 1 issue** (the curves coincide). Adding
   issue width and halving lanes are interchangeable in this model, and halving lanes removes
   the most expensive area.
3. **With 4 cycles of exposed start-up, 32 lanes reaches only 67% even at VL = 256.** Whether
   start-up can be hidden is worth more than scalar issue width — which is precisely the
   motive for renaming, out-of-order and a dedicated vector instruction pipe on Aurora.

### The criterion

Read the knee formula backwards: `L ≤ VL_typical × w / k`. Lane count is capped by typical
vector length and scalar issue rate together. At VL = 32, k = 4, one issue allows at most 8
lanes; at VL = 256, up to 64.

### Conclusion: 1 issue plus 2 vector issue ports

For 32 lanes and VL ≤ 256, one issue suffices: the vector unit needs about 3 FMA pipes ×
(1/8) ≈ 0.375 vector instructions per cycle, plus memory instructions, still under 1. Three
requirements survive:

- a **dedicated vector instruction pipe** (Aurora's arrangement), decoupled from the scalar
  pipe so vector instructions do not stall behind scalar dependencies;
- a **deep enough vector instruction queue** — at least 8 entries, matching Ara's lane
  sequencer tracking 8 concurrent instructions;
- a **PMU counter for "vector unit idle because no instruction was available"**, escalating
  only above 10–15%.

**The recommended default is 1 issue plus 2 vector issue ports.** It costs under 5% of the
scalar core's area while cutting k/w from 4 to 2 — moving the knee from VL = 128 to VL = 64.

The cheaper alternative to a second issue slot is **spending the area on more cores**: Ara2
measures 8 cores × 2 lanes at 23.6 DP-GFLOP/cycle on 32×32×32 (against a 16-lane single core's
ceiling of 16) with 1.5× better energy efficiency and, by the abstract, more than 3× wall-
clock (the 16-lane build drops to 1.08 GHz, the 8-lane to 1.35 GHz).

When a second issue slot does pay: typical VL below 64 (real loops are often a few tens of
iterations — Land Mine's loop is 50), or a large scalar fraction that makes Amdahl binding.
Reference ratios: SX-9's scalar side, 2-way at 3.2 GHz ≈ 6.4 GF against a 102.4 GF vector
unit, is 16:1; Aurora's 4-pipe, 8-level speculative scalar against 307 GF is about 50:1.
Ours — 102.4 GF at 32 lanes with a 1-issue 1.6 GHz core (≈3.2 GF with FMA) — is 32:1, between
the two.

### Three problems with the earlier wording

1. **Wrong attribution.** SX-6's scalar side was not weak: 500 MHz, 4-way superscalar with
   out-of-order and speculation, 128 general registers, 64 KB instruction and data caches,
   1 GFLOPS peak. The ACM evaluation says the vector unit was "far more powerful than the
   scalar processor, so the vector operation ratio must be raised by compiler or manual
   restructuring" — the lesson is **vectorisation rate**, not issue width. Citing SX-6 to
   argue for a wider scalar core is a misreading.
2. **Unquantified requirement, and a contradiction.** "Enough to run Linux and a compiler" is
   a functional requirement; "does not starve the vector unit" is a performance requirement,
   and they were written in one sentence. The model says 1 issue is enough and 2-issue OoO is
   a P3 fallback; the earlier text demanded 4–6-issue OoO at ASIC time with no stated gain.
3. **Uncosted.** The area and power of the swap were never computed; the answer is that it can
   consume a third of compute area.

### Functional and supply requirements must stay separate

"AP is a first-class execution environment" is a **functional** requirement: full RV64GC and
vector context, MMU and TLB, precise exceptions at instruction boundaries, context-switchable,
able to run a complete Linux and a compiler. None of that touches issue width or
out-of-order — CVA6 satisfies all four. A RoCC coprocessor fails it because its state is not
in the context and its instruction carries only two scalar sources, not because it is
in-order.

"The scalar core must not starve the vector unit" is a **supply** requirement: vector
instructions delivered per cycle, set by the number of vector issue ports and queue depth,
not by out-of-order capability.

> Mixing the two produces the non-sequitur "to be a first-class environment we need an
> out-of-order core". Do it properly: check the functional requirement once at selection time
> and never revisit it; let the supply requirement be decided by the two numbers below.

### Supply ratio ρ

A strip (one VL-length iteration) contains S scalar and V vector instructions; the vector
unit needs VL/L cycles. The scalar side must deliver

```
ρ = (S + V)·L / VL
```

and the only criterion is **w ≥ ρ**. Below 1, one issue suffices; between 1 and 2, add a
vector issue port; only well above 2 is a wider scalar core warranted.

The important reading: **demand is set by VL/L, not by lane count.** 32 lanes at VL = 256
gives ρ = 0.88 and one issue suffices; the same 32 lanes at VL = 64 gives ρ = 3.5 and needs
four issues. So "how strong must the scalar core be" is unanswerable before the VL
distribution is measured — which is why it belongs to the simulator phase.

Two ways to lower ρ, both cheaper than an out-of-order core: post-increment addressing and
block address generation cut S; a vector instruction queue turns a per-cycle requirement into
an average, so the vector unit does not starve while the queue is non-empty. Memory-bound
cores have lower ρ still, because strip time is set by memory rather than VL/L.

### Scalar time share f_s: Amdahl is the real argument

The real reason to consider an out-of-order core is not supply but Amdahl. Let f_s be the
fraction of scalar time that cannot be vectorised and S_v the vector speedup:

```
T = f_s + (1 - f_s)/S_v,     scalar share = f_s / T
```

The scalar part stays under half the total time iff `f_s ≤ 1/(S_v + 1)`. A 32-lane core
against a 1-issue scalar core is 102.4 GF against 3.2 GF, S_v = 32, so **f_s ≤ 3.0%**.

| Non-vectorisable f_s | Vectorised total time | Scalar share | Meaning |
| --- | --- | --- | --- |
| 1% | 0.041 | 24% | improving the scalar core can address at most a quarter |
| 3% | 0.060 | 50% | the critical point, f_s = 1/(S_v+1) |
| 5% | 0.080 | 63% | the scalar part is now the main problem |
| 10% | 0.128 | 78% | the vector unit owns only a fifth of the time |
| 20% | 0.225 | 89% | vectorising has little meaning left |

> This is exactly why the 1987 paper reports ANALYZER's vector operation ratio, and why the
> SX-6 evaluation insists the ratio be raised. **The old P3 gate "vector operation ratio ≥
> 90%" is far too loose**: 90% corresponds to f_s = 10%, which at S_v = 32 leaves the scalar
> part at 78% of runtime. It should be "scalar time share ≤ 3%" (ratio ≥ 97%).

A useful counterpoint: RIKEN, evaluating Arm SVE, states that exploiting wide SIMD needs
enough out-of-order resources — but what they added was IQ (32→64), ROB (48→64) and physical
vector registers (96→192), **never scalar issue width**. Reducing physical vector registers
from 192 to 96 widened the gap between "LEN=8 half" and "LEN=8" from 14.8% to 31.5%. "More
out-of-order resources" cannot be read as "a wider scalar core".

### What the swap actually costs

Three anchors: CVA6 is about 904 kGE in Ara2's 22 nm measurement; XiangShan Nanhu measures
4.27 mm² of standard cells plus 1.70 mm² of SRAM (261 macros) at 14 nm, 66% density, 1.3 GHz,
5 W — about 6 mm² per core; Kunhu V2R2 is 13-stage, 6-issue, 2.1 GHz, 1 MB private L2. Area
conversion: VE Type 10B is 4.8 G transistors in 494 mm², i.e. 1 mm² ≈ 2 430 kGE at 1 GE = 4
transistors, so CVA6's 904 kGE is ≈0.37 mm².

At configuration C (32 lanes × 8 cores, 256 lanes):

| Option | Scalar area per core | 8 cores | Share of compute area |
| --- | --- | --- | --- |
| CVA6 (in-order, single issue) | ≈0.37 mm² | ≈3 mm² | ≈3% |
| Nanhu-class OoO (14 nm, with cache) | ≈6 mm² | ≈48 mm² | ≈34% |
| 256 lanes of vector datapath | — | ≈92 mm² | baseline |

The 92 mm² comes from Ara2's 16-lane total of 14 773 kGE minus the 904 kGE scalar core,
≈868 kGE marginal per lane including the super-linear VLDU/VSTU/MASKU, so 256 lanes ≈ 222k
kGE ≈ 92 mm². Power is inverted too: extrapolating Ara2's 30.3 DP-GFLOPS/W, 819 GF at 22 nm is
≈27 W, ≈12–15 W at 16 nm; eight Nanhu-class cores at 5 W each are 40 W (whether that figure
includes L2 must be confirmed), and even at 2 W each it is 16 W, the same order as the entire
vector datapath.

> At 8 cores, **swapping in an out-of-order scalar core takes the scalar side from ~3% to
> ~34% of compute area, with power on the same order as the whole vector datapath.** For a
> vector machine that is upside down. These numbers span 14/16/22 nm with inconsistent cache
> accounting and are order-of-magnitude only; the decision must be recomputed at one node, but
> the magnitude will not change.

### Five quantities to measure in the simulator

All five are directly countable in Spike or Verilator and should be collected during P1
alongside functional verification.

| # | Quantity | How | Gate |
| --- | --- | --- | --- |
| 1 | S and V per strip | static count of the inner loop plus dynamic count from the simulator | — |
| 2 | actual VL distribution | histogram of `vsetvli` return values, grouped by kernel | highest priority: it decides ρ |
| 3 | supply ratio ρ | from 1 and 2, ρ = (S+V)·L/VL, take the per-kernel maximum | max ρ ≤ 1 → one issue; 1–2 → add a vector issue port |
| 4 | vector-unit starvation | cycles with pending vector work but an empty vector queue | above 10–15% consider widening |
| 5 | scalar time share f_s | fraction of cycles with no vector instruction in flight (the complement of ANALYZER's ratio) | f_s ≤ 3% is healthy; above it the scalar core becomes the binding constraint |

The intervention order is fixed: ρ over budget → add a vector issue port (1→2→4, under 5% of
scalar area) → deepen the vector queue; only when ports are maxed and the queue is deep does
widening the scalar core make sense. f_s over budget is a separate path pointing at raw
scalar *performance*, where the trade is between a wider core and more cores — Ara2's 8 cores
× 2 lanes reaching 23.6 DP-GFLOP/cycle against a 16-lane single core's 16.
