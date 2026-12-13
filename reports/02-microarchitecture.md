# 02 — Microarchitecture and chaining (Chapters 4–5)

*Part II opens by fixing the tile shape under an area constraint, then fixes the mechanism
that keeps a vector pipeline busy: chaining with forwarding, a wide-enough window, and
WAR released as early as the hardware allows.*

## Chapter 4 — Default 8 lane × 4 cores, hierarchical interconnect

> **Freeze note.** The first draft assumed a 32-lane single core sized after SX-9's per-CPU
> peak. Ara2's 22 nm measurements and an iso-area sweep moved the default to **8 lane × 4
> cores** — better short-vector utilisation, linear area scaling — with the 32-lane single
> core retained for long-vector, single-thread priority. Hierarchical switching starts at
> **8** lanes, and the chaining granularity is one cycle of production, *L* elements.

### Overall structure

Two domains. The **CP domain** is four RV64GC application cores running Linux, LLVM,
scheduling and I/O. The **AP domain** is one AP scalar core plus the SX-RV vector unit with
vector L2, SPM and memory controllers. The domains share memory through CXL.mem and talk
through doorbells, descriptor rings and completion interrupts.

### The vector unit: lanes and four pipe classes

Each lane owns 1/16 or 1/32 of the vector register file and four pipes: FMA (add, multiply,
fused multiply-add), ALU (integer, logical, compare), shift/permute, and mask/reduction. The
VRF is 8 banks per lane, one read and one write per bank, with operand collectors absorbing
multi-port pressure. A 256-element instruction takes 16 cycles per lane at 16 lanes and 8 at
32 lanes.

Element mapping is **blocked**: lane 0 takes the first 16 elements, lane 1 the next 16, and
so on. SX used cyclic mapping (each group takes every fourth element) because its 512-way
interleaved memory delivered elements to the right group for free; HBM bursts prefer
contiguous addresses, so blocked mapping is what keeps each lane's load contiguous. RVV 1.0
mandates SLEN = VLEN, which constrains the architecturally visible layout, not physical
banking.

### Concurrency and chaining

SX's 16 pipes ran full because four instructions of different character advanced in
different pipes at the same time. In SX-RV the vector instruction queue holds 8 entries and
dispatches out of order **by pipe class**: an FMA, an ALU and a shift instruction can all be
in flight.

Dependence checking is per element group, and a group is the number of elements one cycle
produces. Each vector register keeps a 32-bit group-valid bitmap (32 groups at VL = 256);
the producer sets bit *g* when group *g* is written and the consumer compares bitmaps during
operand collection. A younger instruction therefore does not wait for the whole predecessor,
it chains group by group — Cray/SX chaining with granularity refined from instruction to
group. The cost is comparators linear in source operands; the benefit is that a three-
operator chain's fill and drain falls from 3·VL to about VL.

### Masks, compression, expansion

The mask unit processes 8–16 bits per lane; `vcpop` and `vfirst` use a tree reduction.
Compression is three steps: intra-lane prefix popcount for the local destination index, a
cross-lane sum of lower-lane popcounts as the base, then a write through the intra-lane
permutation network. Expansion is its inverse: destination indices come from the mask
prefix sum, source indices are element ranks, and a cross-lane exchange network is required.
Without a custom `vexpand`, `vrgather` plus `viota` takes three instructions and roughly
one third of the throughput.

### Recurrence: two-pass affine scan

The key property of `y_i = b_i + a_i·y_(i-1)` is affine composability: composing two
segments yields another affine transform. So each lane first computes its local summary
(A_l, B_l) serially, the 16 or 32 summaries are scanned, and each element is corrected by
`y_i' = A_p·y_i + B_p`. Total latency is about `2·VL/L + L` cycles — 48 at VL = 256, L = 32,
five times faster than 256 cycles fully serial; even at L = 4 it is ~132 cycles, still a
gain.

### Memory and the scalar core

Each lane has an address generator supporting unit, stride and indexed modes, 32 outstanding
requests, and a TLB shared with the CP. The datapath is 512 bits wide into a 1 MB per-core
vector L2, then 4 MB of SPM, then memory at 512 GB/s per engine. Bank mapping XORs high
address bits so power-of-two strides do not collapse onto a few banks.

The prototype scalar core is CVA6 (6-stage in-order, single issue) — enough for Linux and a
compiler. The ASIC baseline keeps **1 issue plus 2 vector issue ports** and only upgrades to
2-issue or 4–6-wide out-of-order when the simulator measures scalar time share f_s above
1/(S_v+1) ≈ 3%, or supply ratio ρ = (S+V)·L/VL above the issue width. Swapping in a Nanhu-
class out-of-order core before that measurement exists consumes 48–81% of compute area
(Chapter 7 quantifies it). Architecturally the core keeps 32 integer registers; if it goes
out-of-order, physical renaming to 96–128 matches SX's 128 scalar registers.

### Design space and objective

- **Parallelism:** lanes L ∈ {2, 4, 8, 16, 32}, cores n ∈ {1, 2, 4, 8}
- **Vector length:** VLEN ∈ {4096, 8192, 16384}, affecting VRF area and start-up amortisation
- **Pipes:** one or two FMAs per lane
- **Registers:** 32 or 64 vector registers
- **Scalar side:** issue width {1, 2} × vector issue ports {1, 2}
- **Per-core cache:** {256 KB, 512 KB, 1 MB, 2 MB} × {write-through, write-back} × {bypassable, not}
- **Shared LLC:** {8, 16, 32, 64} MB × {128, 256} banks
- **Address generation:** {16, 32} elements/cycle

Three objectives to minimise — execution time, area, energy — under area budget, power
budget and a 1.6 GHz floor. A point *s* is dominated by *s\** when no objective is worse and
at least one is better; the front is the set of undominated points.

### Four-stage flow

1. **Analytic pruning (minutes).** Utilisation model plus the bandwidth ladder removes
   obvious losers: a knee VL\* above typical VL is out; HBM below 0.25 B/FLOP with no cache
   compensation is out.
2. **Cycle-level sweep (hours).** Fixed kernel set: 14 Livermore kernels, STREAM triad,
   FFT (bit reversal plus recurrence), matrix multiply at short/medium/long vectors,
   gather-dense (Plasma-like), mask/compress-dense. **Two axes move at a time**, everything
   else pinned — Lee and Brooks' lesson is that constraint-sensitivity studies do not
   generalise, so several parameters must move together.
3. **Iso-area comparison (the decisive step).** Never compare equal lane counts; compare
   equal area or equal power by converting (n, L) through the area model.
4. **PPA regression (days).** Synthesise and place 8–16 points near the front, replace
   predictions with measured values, recompute. This stage eliminates "good on the model,
   drops frequency in silicon" — which is exactly Ara2's 16-lane configuration: linear on
   the model, 20% frequency loss and 2.4× super-linear area in reality.

### Area model calibrated on Ara2 at 22 nm

| Unit | 2 lane | 4 lane | 8 lane | 16 lane | Growth |
| --- | --- | --- | --- | --- | --- |
| Scalar core CVA6 | 894 | 896 | 906 | 904 | flat, independent of lanes |
| Per-lane unit | 612 | 617 | 626 | 573 | flat, ~600 kGE/lane |
| Mask unit MASKU | 38 | 97 | 300 | 1 105 | super-linear |
| Vector load VLDU | 15 | 45 | 212 | 1 286 | 6.1× from 8 to 16 lanes |
| Vector store VSTU | 8 | 21 | 64 | 332 | 5.2× from 8 to 16 lanes |
| Slide unit SLDU | 24 | 48 | 94 | 196 | near-linear |
| Total unit area | 2 291 | 3 688 | 6 768 | 14 773 | 8× lanes, 6.4× area |
| Frequency (typical corner) | 1.35 GHz | 1.35 GHz | 1.35 GHz | 1.08 GHz | 16 lanes loses 20% |
| Efficiency (DP-GFLOPS/W) | 34.1 | 37.8 | 35.7 | 30.3 | best at 4 lanes |

Three usable conclusions:

1. **Scalar-core area is independent of lane count**, so the scalar overhead of a
   many-core/small-lane configuration is linear and controllable — this is what supports the
   8 lane × 4 core default.
2. **Units needing full interconnection (MASKU, VLDU, VSTU) are the super-linear
   offenders; above 8 lanes the interconnect must be hierarchical.** AraXL reduces the
   network to 3% of area and keeps 64 lanes linear; at 16 lanes it saves 14% of area and
   restores 1.4 GHz from 1.08.
3. **The efficiency optimum is 4 lanes, not the widest configuration.**

Extrapolating one 32-lane core: ~32.6k kGE with a flat crossbar against ~23.6k kGE
hierarchical — **27.6% saved**; at 64 lanes, 92.9k against 46.3k, 50% saved. That alone kills
"flat crossbar plus 32 lanes".

> *Figure 5 (asset pending, see `figures/README.md`): the same 32 FPUs, distributed differently.*

The first iso-area pass is blunt: **two-dimensional, short-vector loads choose 4 cores × 8
lanes (88% of peak); one-dimensional, long-vector loads choose 1 core × 32 lanes (100%). The
2 core × 16 lane midpoint is dominated in both regimes and never reaches the front.**

### When to stop adding

- FPU utilisation plateaus (≥ 0.9): another lane buys under 10%.
- Area efficiency (throughput ÷ area) starts falling.
- Frequency starts falling (Ara2's 16-lane lesson).
- Energy efficiency starts falling (Ara2 turns at 4 lanes).
- Start-up overhead exceeds 30%.

### Seven traps

1. Sweeping only compute-bound kernels selects "32-lane single core", which runs short
   vectors at 25% utilisation. Include short-vector and indirect-access kernels.
2. Comparing equal lane counts instead of equal area makes "more cores always wins" look
   true.
3. Ignoring frequency loss: linear area is not linear performance.
4. Ignoring start-up cost *s* overstates wide lanes.
5. Optimising a single workload: the front is workload-dependent and must be weighted by
   the target mix.
6. Ignoring the scalar Amdahl ceiling: at 5% scalar, scalar-core speed sets the limit.
7. Full-factorial sweeps explode; use pairwise sweeps plus a regression model (Lee and
   Brooks sampled and inferred statistically across a 260k-point space).

### First sweep list

| ID | Variable | Levels | Criterion |
| --- | --- | --- | --- |
| A1 | L × n (iso-area) | (32,1) (16,2) (8,4) (4,8) (2,16) | short-vector throughput per area; long-vector throughput |
| A2 | scalar issue × vector ports | 1×1, 1×2, 2×2 | knee VL\*, short-vector utilisation |
| A3 | per-core cache policy | WT/WB × bypassable/not | gather and streaming hit rate, NoC traffic |
| A4 | LLC capacity × banks | 8/16/32/64 MB × 128/256 | B/FLOP ladder, area |
| A5 | address generation | 16 vs 32 elements/cycle | gather throughput against TLB area |
| A6 | vector registers | 32 vs 64 | spill rate, area |
| A7 | VLEN | 4096 / 8192 / 16384 | start-up amortisation, VRF area |

Order: A1 and A2 fix the skeleton; A3 and A4 fix the storage hierarchy; A5–A7 are tuning.

## Chapter 5 — The open out-of-order reference (T1) and real chaining

T1 is the most complete open RVV vector core available and the closest analogue to SX-RV's
goal — it also builds ILP and DLP into one core — but by a completely different route. Three
things matter: what it does, why it chose that, and what must not be copied.

### What it is, and how good

T1 (Titan-I, also Torrent-1) is inspired by Cray X1 and was built by Liu Jiuyang et al. at
HUST with ChipsAlliance, Tsinghua, CAS, Zhejiang University and Wuhan Xinxin, published at
MICRO-58 (2025) with all three artifact badges. Chisel, open at
`github.com/chipsalliance/t1`. It is an **out-of-order RVV architecture extending both ILP
and DLP**.

| Workload | Compared against | Result |
| --- | --- | --- |
| cryptography | GB202 (RTX 5090) | up to 1.85× |
| cryptography | GA102 (RTX 3090) | up to 2.41× using 40% of GA102's SM area |
| HPC | Kunpeng 920 / TaiShan V120 | comparable performance at 19% of the area |
| HPC, 4× datapath | same | 4.59× faster |
| pure-DDR mode | SpacemiT X60 (K1) | 8.05× faster |

Two cautions. The baselines are GPU SM area and ARM cores, not vector machines, so these are
not comparable to SX figures. And T1 supports only Zve32f/Zve32x — **32-bit elements maximum,
no FP64** — so "comparable HPC" means single-precision workloads.

### Six choices worth copying

| Choice | T1 | Meaning for SX-RV |
| --- | --- | --- |
| per-instruction scoreboard | scalar core at the top of the floorplan (fetch, ICache, IQ, scalar and vector pre-decode, EXEC, FP0/FP1, MEM, COMMIT); one scoreboard per instruction maximises concurrent scalar and vector pipes; configurable fusion and VType Cache | the AP scalar core needs a VType Cache so `vtype` is not rewritten before every vector instruction |
| multi-pipe per lane with linked-list scoreboards | one list scoreboard SB_n per pipe; FE_n does speculative zero-mask elimination; RF_n synchronises operands; EX_n hosts heterogeneous VFUs; CM_n commits within the lane; VRF with ECC | speculative zero-mask elimination is the hardware form of mask handling — a fully masked group is skipped whole |
| chaining validated on the VRF buses | a Chaining Record checked at every VRF read/write rather than once at issue | this is the crux of fine-grained chaining |
| central Permutation Unit | DLEN-wide crossbar plus a dedicated permutation FU and a mask shadow (`v0`); pipelined so timing survives DLEN growth | cross-lane work (gather, slide, mask popcount) deserves its own level, not a smear across lanes |
| two LSUs | HBLSU for unit stride, HOLSU for constant stride and indexed | split by access pattern, not by direction |
| issue-as-commit | a vector instruction commits at issue; exceptions deferred to the vector instruction boundary | the same semantics as Aurora's real memory mode: no precise exceptions for vector operations |

### Three DSE principles worth lifting

1. **Overall frequency is limited by the VRF memory.** VFU pipeline depth can be retimed
   against a frequency target: an efficiency core picks dense (slower) memories and fewer
   VFU stages; a performance core adds stages and uses the fastest SRAM. This is Chapter 3's
   "wide SIMD with shallow pipes" seen from the other end — frequency is set by VRF SRAM,
   then pipeline depth follows.
2. **Bandwidth is limited by VRF SRAM ports.** More banking is possible, but a banked VRF
   forces a full crossbar between VFU and banks, and that crossbar is a heavy physical cost.
   Trade exec bandwidth against VRF bandwidth rather than "just add banks".
3. **LSU bandwidth is limited by memory ports**, with three hard constraints covered below.

The tuning order matters: fix DLEN from the parallelism requirement → match VRF/VFU/LSU
bandwidth → pick VLEN from the workload (this sets VRF area) → pick the VRF memory type
(this sets frequency) → run T1Emulator and PnR.

Area scales linearly in four parameters (TSMC N28 SVT, 65% utilisation), read from paper
figure 4:

| Parameter | Range | Total area | Note |
| --- | --- | --- | --- |
| VLEN | 1024 → 16384 (DLEN fixed 128) | ~0.7 → 2.3 mm² | lanes ~0.3 → 1.4, permutation ~0.15 → 0.75 |
| DLEN | 128 → 1024 (VLEN = DLEN) | ~0.7 → 6.0 mm² | 8× DLEN, ~8.6× area |
| LaneScale | 1 → 4 (VLEN = DLEN = 1024) | ~6.0 → 3.7 mm² | total area falls while lane area rises |
| ChainingSize | 2 → 8 (VLEN = DLEN = 1024) | ~0.08 → 0.20 mm² | 4× window, ~2.5× area |

> **Widening DLEN is expensive; splitting into narrower lanes saves area.** At fixed
> VLEN = DLEN = 1024, cutting the datapath into more, narrower lanes takes total area from
> ~6.0 to ~3.7 mm² — consistent with Ara2's "hierarchical beats flat". The mechanism is not
> fully described in the retrieved text and citations must keep that caveat.

> **A chaining window is cheap.** Going from 2 to 8 entries costs about 0.12 mm² while
> removing most of the "missed chain slot" risk. Do not economise here.

### Known limits

1. **Zve32f / Zve32x only:** 32-bit elements maximum, 32-bit lanes by default, no FP64. The
   architecture can be borrowed; the ISA subset cannot.
2. **Area and frequency are not reproducible:** the paper states the artifact cannot publish
   the TSMC proprietary PDK, so figure 4's numbers cannot be independently checked.
3. **Three buses and hard system constraints:** FIFO-ordered buses, no MMU on high-bandwidth
   ports, no coherence — see Chapter 6.
4. **The scalar side is a Rocket fork and unsupported**; it can be replaced by any RISC-V
   scalar core. Bare-metal loading only, no Linux.
5. **Verification is differential:** T1Emulator uses Spike as reference plus verilated vector
   IP, comparing load/store and VRF writes online. That proves agreement with Spike, not
   correctness.
6. **Configuration names are Pokémon** — 13 steps from DLEN 32 (Grass) to 64K (Dragon). Only
   four are tested: Blastoise (DLEN256/VLEN512, FP), Machamp (512/1K, NOFP), Sandslash
   (1K/4K, NOFP), Alakazam (2K/16K, NOFP) — **the large configurations were never tested with
   floating point**.
7. Nineteen open issues: it runs and can be modified, but it is not a product.

### Transferable and not

| T1 practice | SX-RV | Reason |
| --- | --- | --- |
| per-instruction scoreboard + VType Cache | adopt | lowers the scalar co-instruction count *k* and improves issue rate directly |
| per-pipe linked-list scoreboard | adopt | equivalent in form to the two-level readiness bitmap |
| Chaining Record validated on VRF buses | adopt | see below |
| central Permutation Unit as its own stage | adopt | cross-lane timing and area deserve a separate budget |
| two LSUs by access pattern | adopt | see Chapter 6 |
| issue-as-commit / real memory mode | adopt | matches Aurora; the price is debugging difficulty, which must be logged as a risk |
| 32-bit lanes, no FP64 | reject | SX-RV is FP64-first |
| no MMU, no coherence on the wide port | partially adopt | resolved by splitting per access pattern |
| forked Rocket scalar core | reject | use the AP-domain core |

### Chaining: definition, history, and the gap in this design

**Cray-1.** Two instructions chain when the second needs the first's result as input *and*
is ready at the cycle the first element leaves the relevant pipe — the **chain slot time**.
Missing the slot means waiting for the whole vector, because Cray-1 could write one element
per cycle to a vector register, or read one.

**Cray X-MP (flexible chaining).** The same register can be written at one element and read
at another, so a slightly late second instruction starts immediately and the fixed slot
disappears. Clock went from 12.5 ns (Cray-1) to 9.5, then 8.5 ns.

**Cray-2, the counter-example.** No inter-pipe chaining at all: two vector instructions run
concurrently only if they share no register. The cost is quantifiable — a load + multiply +
add chain takes about `VL + LCST + ACST + MD` cycles with chaining and about
`3·VL + LD + AD + MD` without. Cray-2 deepened pipes to reach 4.1 ns and thereby amplified
the dependency penalty; CFT77 could only unroll vector loops a fixed amount and overlap
adjacent strips (polycyclic scheduling).

Two supporting facts: start-up has two parts — functional-unit latency plus *dead time*
before the next vector instruction may enter — and Cray C90 with two lanes and 4 cycles of
dead time still reached 94% efficiency on 128-element vectors. The scalar/vector break-even
point is about 2–4 elements on Cray-1 and about 100 on CDC Star-100, which is why Chapter 16
notes compilers switching to scalar below five iterations.

### Four modern implementations

| Route | Example | Mechanism | Cost |
| --- | --- | --- | --- |
| lock-step throttling | original Ara | no forwarding; back-pressure equalises dependent instructions | long propagation delay, high VRF traffic |
| forwarding | Ara-Opt | operand requester snoops load/ALU/FPU/MUL/MASKU/SLDU result buses and, on a register+element match, bypasses the VRF into the operand queue; dual-source operand queue accepts both the VRF read path and the forwarding network | forwarding wire cost |
| scoreboard chaining | T1 | Chaining Record validated on VRF read/write buses, with per-pipe list scoreboards and fine-grained chaining | scoreboard area, measured as cheap |
| renaming plus out-of-order | Aurora | 64 architectural → 192 physical, dependencies removed by renaming, chaining implicit | 376 KB of registers |

Ara-Opt's measured gain deserves recording: scal utilisation 10.0% → 24.1%, axpy 9.9% →
15.9%, ger 10.0% → 15.2%, gemm 58.0% → 82.7%; simultaneously gemm's VRF bank-conflict rate
fell from 14.0% to 5.0%.

### Propagation delay and effective initiation interval

Two quantities from Ara-Opt transfer directly:

- **Δp** — the propagation delay between dependent instructions, from the producer's result
  to the consumer's ability to use it.
- **II_eff** — the effective initiation interval. Steady state means II_eff = 1, one new
  instruction per cycle.

Chaining exists to push Δp below one initiation interval. Once Δp exceeds II_eff the chain
degrades to "wait until finished", i.e. Cray-2's 3·VL.

> **The current design lacks forwarding.** Group-granular readiness decides *when* a consumer
> may start, but the result still goes to the VRF and is read back — the "produce, write,
> re-read" path Ara-Opt identifies. This is the most important fix in the whole
> microarchitecture.

The prescription is **group-level forwarding**:

1. Hang a forwarding network on each lane's VFU output, addressed not at "the next
   instruction" but at the operand queue.
2. Make the operand queue dual-source: VRF read path or forwarding network (Ara-Opt's
   arrangement).
3. Match on (register number, element-group position), not on instruction identity, so one
   forwarded value serves several consumers.
4. Keep the VRF write — architectural state must land — but do not make the consumer wait
   for it.

The benefit is double: Δp falls and VRF port pressure falls with it. Ara-Opt's 9-point drop
in gemm bank conflicts is precisely the "register and scratchpad pressure" problem that
motivates raising VRF capacity.

### The area cost of the window

T1's ChainingSize from 2 to 8 adds about 0.12 mm² at VLEN = DLEN = 1024 on N28. The vector
instruction queue is 8 entries, so ChainingSize = 8. Conclusion: a chaining window is far
cheaper than lanes, DLEN or VRF banks, and must not be trimmed.

### Early read release: nearly free

Ara-Opt's first optimisation is unrelated to forwarding: each lane's operand requester
returns read-done as soon as the sources are consumed, and the sequencer clears the read-list
occupancy (WAR), instead of waiting for the instruction to complete. Write lists (RAW/WAW)
still hold until completion.

Write this into the scoreboard design: **WAR is released when the operand leaves the queue,
not when the instruction commits.** No new hardware, only a release condition.
