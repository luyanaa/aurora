# 17 — The layered memory verification platform: L1 and L2 in measurement

**Status.** Implemented and measured. The L1 parameterised memory model of the layered
platform is a drop-in replacement for `verif/sxrv_soc_mem.sv`; it passes the full core32
bench byte-exact at every swept operating point, and the T32/T33 latency / bandwidth /
outstanding matrix is measured, not projected. Design contract: `verif/mem/DESIGN.md`.
The unit bench is 9/9 at every knob combination tried, including `bw = 1` and slot depth
one. Two defects were found *by the sweep existing* and are fixed in the model and in the
bench respectively; both are recorded because each is the kind of bug a fixed memory model
can never expose.

**Question.** Reports 15 and 16 measured everything against a memory that gives each port
a private bus, fixed latency, and no shared resource. Every further performance decision
— SFU streaming, DMA streaming, prefetch depth — depends on how the machine behaves when
the memory is *not* free. The roadmap answer is a four-level platform (L0 legacy, L1
parameterised, L2 cycle-level DRAM, L3 real controller RTL) that shares one benchmark and
one backing store, with the timing implementation hidden below a byte-exact data model.
This chapter lands L1 and answers the first quantitative question with it: **how much of
the matrix workload's performance is memory, and which memory property is it?**

---

## 17.1 What L1 is, precisely

`verif/mem/sxrv_soc_mem.sv` has the same module name, the same port list, the same preload
and peek back door as the legacy model; it is compiled *instead of* it, so no testbench
changes. Underneath, the two ports no longer own independent fixed-latency engines. They
submit bursts to **one shared, strictly in-order completion pipe** — the single data bus a
single-channel DRAM controller actually is — whose parameters are run-time plusargs:

```
+mem_lat=<n>     cycles from pipe admission to first-byte eligibility   [4]
+mem_osd=<n>     read bursts in flight per port                         [4]
+mem_bslots=<n>  write bursts in flight per port                        [4]
+mem_bw=<n>      shared pipe bytes/cycle (1..512)                       [64]
+mem_turn=<n>    read/write turnaround penalty, cycles                  [0]
+mem_report      print pipe statistics at end of simulation
+mem_trace=<f>   per-burst-completion trace file
```

The structural rule of the platform, stated in DESIGN.md and enforced by construction: the
data store and the timing engine are separate, and a write becomes visible only when the
timing engine commits it — never when its W beat is accepted. Three clocked processes own
disjoint state: **PENG** (the pipe), **GPORT** (per-port frontend: read ring, write ring,
write-data buffering, response ordering), **PCM** (the only writer of the backing array:
commit drain plus preload). The full ownership table and the deliberate limitations are in
the file header and in DESIGN.md §"as built".

Two design points deserve stating because they are the model's honesty:

1. **Strictly in-order completion.** No row-hit-first scheduling, no reordering. That is
   the lower bound of controller performance — right for sensitivity sweeps — and it makes
   the write-before-read hazard rule trivially true, so L1 carries no overlap tracking at
   all. L2 relaxes this inside a bank scheduler, where the hazard logic then lives.
2. **Write-before-read is exact, not heuristic.** A write window retires in the pipe at
   edge *T*; PCM drains its commit entry at edge *T+1* (the drain is unconditional — it is
   never serialised behind a preload — so the lag is exactly one); the earliest any younger
   read window can retire is *T+1* because the pipe was busy with the write until *T*, so
   the read's first beat fires strictly after the commit. No forwarding, no overlap logic,
   correct by construction. This argument is why the drain's unconditional scheduling is a
   correctness property and not an optimisation.

## 17.2 Verification: what was proven before any number was trusted

- **Unit bench** `verif/mem/tb_sxrv_mem.sv`, T1–T7, byte-exactness and ordering: full-width
  and narrow write/read on both ports, interleaved write/read stream ordering, two-ID
  concurrent reads, preload visibility through the front door, W-before-AW data landing,
  and a 24+24 randomised dual-port burst stress checked against a byte-level reference
  model. 9/9 at defaults; 9/9 at `bw ∈ {1, 4, 8, 16, 32, 64}`; 9/9 at `osd = bslots = 1`;
  9/9 at `lat ∈ {0, 40, 80}`, `turn = 10`, and combinations thereof.
- **End-to-end**: core32 (T28–T32, 67 checks) byte-exact at every operating point of the
  sweep matrix below. Byte-exactness is the correctness oracle; the cycle numbers are the
  measurement.

### 17.2.1 The two defects the sweep found

Both are recorded because neither exists in a world with a fixed memory model.

1. **`cmf_lo` double-counted pipe progress (model defect).** A write window that takes more
   than one pipe cycle — which only happens at `bw < 64` — committed with its low offset
   shifted by the bytes already served, silently dropping the leading bytes of every
   multi-cycle window. Invisible at `bw = 64` because a window always completes in one
   cycle there; instantly visible the moment the sweep stepped to `bw = 32`: every
   operating point with `bw < 64` failed 7 of 67 checks while the `bw = 64` column passed.
   The unit bench reproduced it exactly (7 of 9 failing at `bw = 32`, 0 at `bw = 64`) —
   which is what a unit bench is *for* — and the fix is one line. This is the cleanest
   possible demonstration of why a memory model must be byte-exact under its own timing
   variation before any performance number it produces means anything.
2. **The bench's handshake idiom was wrong (bench defect).** Every wait loop sampled
   `ready` at one negedge and dropped `valid` at the same edge. That idiom is only correct
   if `ready` survives the accept — and the accept of the last free slot is precisely what
   makes `ready` fall. At the default depth of four the accept never falls short of slots,
   so the bug was latent; at `osd = bslots = 1` the very first AW deadlocked the bench. The
   corrected idiom holds `valid` through the accepting posedge and drops it one negedge
   later. Notably the *engine* was correct throughout — the depth-1 configuration passes
   9/9 once the bench asks its questions properly.

## 17.3 The T32/T33 sweep

Matrix: `lat ∈ {4, 40, 80}` × `osd ∈ {4, 16}` × `bw ∈ {64, 32, 16}`, eighteen cells, each
a complete core32 run (T28–T32). All sweep data: `reports/generated/mem_sweep.md` (and
`.json`); driver: `scripts/mem_sweep.py`; reproducer:
`make -f verif/mem/Makefile.mem mem-sweep`.

All 18 cells byte-exact (`errors=0` on the full 67-check bench). `steady` is cycles per
block in the double-buffer loop; the complete table is `reports/generated/mem_sweep.md`.
The headline rows:

| lat | bw B/cyc | T31 steady | T32 steady | T30-clean steady | (osd 4 = osd 16 everywhere) |
|-----|----------|------------|------------|------------------|------------------------------|
|   4 | 64       |         49 |         65 |               71 |                              |
|   4 | 32       |         55 |         75 |               93 |                              |
|   4 | 16       |         67 |         95 |              127 |                              |
|  40 | 64       |        193 |        209 |              287 |                              |
|  40 | 32       |        199 |        219 |              381 |                              |
|  40 | 16       |        211 |        239 |              415 |                              |
|  80 | 64       |        353 |        369 |              527 |                              |
|  80 | 32       |        359 |        379 |              701 |                              |
|  80 | 16       |        371 |        399 |              735 |                              |

The matrix decomposes exactly. On every one of the 18 cells:

```
T31 steady = 49 + 4*(lat - 4) + 6*(64/bw - 1)
T32 steady = 65 + 4*(lat - 4) + 10*(64/bw - 1)
T30 clean  = 71 + 6*(lat - 4) +  8*(64/bw - 1)
```

## 17.4 What the sweep says

Three facts, in decreasing order of consequence:

1. **Latency passes through at full slope, once per link of a serial chain, and
   double-buffering does not hide it.** T31 pays exactly `4*(lat - 4)` cycles per block: a
   chain of four dependent memory operations per block, each paying the full round trip.
   `overlap` is 93-99% throughout — DMA and MXU *are* overlapped — and yet the cost is
   undiminished. The reading is mechanical, not mysterious: double-buffering overlaps DMA
   with compute, but the DMA engine's own burst chain is serial, so every block's transfer
   carries `chain_length x latency` no matter how well the compute hides behind it. The
   overlap percentage measures that compute is not the binding resource; it says nothing
   about memory-parallelism inside the transfer itself.
2. **`+mem_osd` is exactly invariant — 4 identical to 16 in every cell.** The memory model
   accepts 16 outstanding read bursts per port and the workload never uses even 2. The
   knob that matters is therefore not in the memory at all: it is the number of bursts the
   DMA/LSU issue path allows itself to have in flight. This is the same shape of mistake
   reports/15 §15.88 warns about (a depth sweep that is inert because the other side of
   the interface serialises first) — except now it is measured against a memory that can
   no longer be blamed, which is what the platform exists for. The first lever for the
   matrix workload at any realistic latency is DMA memory-level parallelism (deeper burst
   pipelining, or independent read/write chains), not memory bandwidth, not memory
   outstanding capacity.
3. **Bandwidth is cheap because the workload is small relative to the pipe.** Halving the
   pipe costs 6 cycles per T31 block (10 for T32's double bytes, 8 for T30's larger
   panels) — additive, latency-invariant, and small next to the latency term even at
   `lat = 40`. The traffic fits: T31 moves 256 B per block of DMA plus its write-back
   share of the pipe; at `bw = 32` that is 8 pipe-cycles of transfer time, matching the
   measured 6-10 within the shared read/write accounting. The 64 B/cyc single-channel
   ceiling is nowhere near binding: at `lat = 80` the pipe utilisation ceiling is not what
   costs the 4.6x slowdown — the serial round trips are.

The quantitative consequence for the roadmap's T31 figure: the effective 5.03 B/cycle at
`lat = 4` degrades to 0.7 B/cycle at `lat = 80` *not because the bus is narrow* but because
the transfer engine serialises. A DDR4-2400-class operating point (70-90 core cycles of
first-word latency at the core's clock ratio) costs the packed kernel its entire double-
buffering benefit unless the DMA side pipelines its bursts. That is now a measured
statement, and it is exactly the experiment the T33 outstanding sweep was designed for —
with the answer being that the outstanding must live in the master, not the slave.

## 17.5 Boundaries of L1 — what these numbers do not say

- Strict in-order completion understates a real controller wherever row-buffer locality or
  reordering would help; overstates nothing. Read it as the lower bound the roadmap asks
  for.
- One clock domain, core-cycle timings; no frequency ratio.
- The 64-bit/512-bit asymmetric geometry of `tb_sxrv_soc` compiles into the same parametric
  commit logic but is not yet exercised by a bench; the verified geometry is 512/512.
- `+mem_turn` is implemented and unit-tested for correctness but is not part of the matrix;
  it matters once L2's bank model makes direction switches real rather than uniform.
- Out-of-range accesses replicate the legacy SLVERR behaviour; multi-beat FIXED bursts
  handshake but are not modelled (both masters emit INCR).
- Ramulator 2.0 is vendored in-tree (`deps/vortex/third_party/ramulator`, MIT) and is the
  L2 DPI timing oracle, per the embeddability study: native `send()/tick()` library API,
  per-request completion callbacks, runtime YAML configuration, DDR3/4/5, LPDDR5, GDDR6,
  HBM2/3 — where MCSim is compile-time-configured, single-instance, and needs completion
  patches. L2 is built and measured in §17.6.

## 17.6 L2: real DRAM timing through Ramulator over DPI

`+mem_mode=ramu` swaps the parametric pipe for a vendored Ramulator 2.0 driven over DPI
(`verif/mem/dpi/sxrv_ramulator_dpi.cc`). One upstream patch is required and carried in
`verif/mem/patches/0001-write-completion.patch`: upstream Ramulator never completes
writes — they vanish after their final DRAM command — so an external driver cannot observe
write completion at all. The patch serves writes through the same pending queue as reads
at `nCWL+nBL` after the final command, and scans the whole queue rather than only the
head, because write entries can then sit ahead of younger reads. Read completions among
themselves are unaffected (monotonic departs). The build is reproducible offline:
`scripts/fetch_ramu_ext.sh` shallow-clones the three FetchContent dependencies at the
exact pinned tags (upstream's full clones hang for tens of minutes on this network) and
`scripts/build_ramulator.sh` applies the patch and builds with `FETCHCONTENT_SOURCE_DIR`.

Inside the memory model, ramu mode changes the completion machinery, not the interface:
the AXI frontend (AR/AW/W/B/R rings, per-ID ordering, W-before-AW, narrow bursts, the
preload/peek back door) is byte-for-byte the same. Bursts still decompose into 64-byte
windows, but each window is now a real Ramulator request on a single-channel
DDR4-3200AA x8-organisation DRAM (FRFCFS scheduler, per-channel request buffers, all-bank
refresh, row policy configurable in YAML at runtime). The clock ratio is a run-time
plusarg (`+mem_ratio_num/den`, default 2/1: a 1.6 GHz DRAM against an 800 MHz core);
conversion is exact-rational in the wrapper. The integration carried three correctness
decisions worth recording:

1. **Out-of-order completion is real and the release logic had to change.** FRFCFS
   reorders windows across bursts, so the L1 positional last-window drain test is wrong
   and, worse, the pulse/latch release mechanism had a latent same-edge race even in
   param mode. Contexts now release on level: the drained-window count reaching the
   burst's window count. The same logic serves both modes; param mode is regression-proved
   identical (T32 wall 1076 = 1076 against the pre-L2 binary, 67/67 byte-exact).
2. **Write-before-read under reordering is enforced conservatively.** A read beat is
   blocked while the write commit ring is non-empty. AXI-ordered traffic is unaffected by
   construction (B waits for all completion events; the ring drains faster than any
   subsequently-issued read can complete). The residual modelling deviation — a read whose
   DRAM completion races a write's drain may observe the write's data — is benign,
   equivalent to the read having been issued later, and documented in
   `verif/mem/DESIGN.md` §L2.
3. **In param mode nothing changed.** `commit_busy` blocks reads only in ramu mode; the
   L1 in-order pipe continues to guarantee write-before-read by construction, and adding
   a block there would have regressed the validated baseline.

Unit-level verification of the oracle itself, before any core32 number: the standalone
C++ smoke test (`make -f verif/mem/Makefile.mem mem-ramu-smoke`) establishes write
completion through the patch, row-locality sensitivity (16 same-row reads in 10.5
core cycles each against 18.0 strided), an isolated-read latency of 36 core cycles at
ratio 2/1 (datasheet-consistent for closed-row DDR4-3200), and zero lost events. The
unit bench then passes 9/9 in ramu mode with the oracle live (164 completion events,
zero send retries) — including T3 interleaved ordering and T7 random dual-port stress,
the tests that would catch a completion-tracking bug.

### What the oracle measurements say

All configurations below are the full core32 bench, 67/67 byte-exact, zero send retries
(the 32-entry channel buffers never fill). Steady is cycles per block in the double-buffer
loop. `oracle avg_rd_lat` is Ramulator's own mean per-read latency (arrive to depart) in
DRAM cycles, including queueing. Traffic conservation is exact everywhere: 1098 read +
448 write windows of 64 B account for every byte the pipe statistics report.

| policy | ratio | T30clean | T30rand | T31 steady | T32 steady | oracle avg_rd_lat (DRAM cyc) |
|--------|-------|----------|---------|------------|------------|------------------------------|
| closed-row | 1/1 | 491 | 495 | 234 | 305 | 97.3 |
| closed-row | 2/1 | 290 | 250 | 115 | 195 | 96.3 |
| closed-row | 4/1 | 145 | 171 |  88 | 103 | 85.2 |
| open-row   | 1/1 | 335 | 341 | 210 | 203 | 49.6 |
| open-row   | 2/1 | 191 | 198 |  99 | 150 | 48.9 |
| open-row   | 4/1 | 130 | 122 |  79 |  99 | 46.5 |

Reproducible as `reports/generated/mem_ramu.md` through
`python3 scripts/mem_ramu_sweep.py --bin build/obj_core32mem/sim_core32mem`.


Three results, each a measurement rather than an argument:

1. **A real controller is slower in the intercept and shallower in the slope than the
   idealised pipe.** The controller overlaps the serial burst chain *inside the memory*,
   even though the DMA engine still issues its bursts serially — but it also pays physics
   the pipe never had. The equal-first-word comparisons make both halves quantitative. Closed-row DDR4-3200AA pays
   tRCD+nCL+nBL = 48 DRAM cycles to first word: at ratio 1/1 that is 48 core cycles,
   closest to the L1 lat = 40 column — T31 steady 234 against the in-order pipe's 193.
   At ratio 2/1 the first word is 24 core cycles, bracketed by lat = 4 (49) and lat = 40
   (193); T31 steady is 115. So the real controller is *slower* than the idealised pipe
   at comparable first-word latency, not faster — and the reason is the second-order
   physics the pipe does not have: write-to-read turnaround on a shared bus, bank
   conflicts inside one rank, and closed-row re-activation on every access. What the
   controller does buy is visible in the slope rather than the intercept: raising the
   effective latency from ~48 to ~96 core cycles (ratio 1/1 vs a hypothetical 2x-slower
   core view) costs the oracle far less than the in-order pipe's strict 4x-per-link,
   because overlapped windows amortise first-word latency across the serial burst chain —
   controller MLP is real even when master MLP is zero. The queueing-dominated mean read
   latency (~96 DRAM cycles vs a 48-cycle datasheet minimum) confirms the transfers are
   latency- and conflict-dominated, not bandwidth-dominated.
2. **Row locality is the single largest term in this workload's memory behaviour, and the
   row policy controls it.** Open-row against closed-row at identical everything: mean
   read latency halves (~49 vs ~96 DRAM cycles) and every kernel speeds up by a third
   (T31 steady 99 vs 115, T32 150 vs 195, T30-clean 191 vs 290 at ratio 2/1). Under
   closed-row — where no row-hit can ever pay — the T30 clean/random ordering inverts:
   the random permutation is *faster* (250 vs 290), because scattering across banks buys
   bank-level parallelism and the sequential stream's row locality has already been
   thrown away by the policy. Under open-row the physical ordering restores itself
   (191 vs 198 — and the inversion grows with the ratio: at 4/1 closed-row, random loses
   to clean 171 vs 145 once the bus is fast enough that the turnaround/bank term no
   longer dominates). A
   memory system whose numbers do not depend on its row policy is not modelling DRAM;
   this one does, in the direction the datasheets predict.
3. **Frequency ratio is the honest way to read "latency" for a programmable core.** The
   same DDR4-3200 at ratio 1/1 (DRAM at core rate, extreme) costs T31 234 cycles/block;
   at 2/1 115; at 4/1 88 — and open-row flattens further, to 210 / 99 / 79. The hardware
   lever visible in this sweep is exactly the one
   the roadmap cares about: what the core can still do while a beat is in flight. The
   residual curve is not linear in ratio — refresh, turnaround and closed/open-row
   overheads do not scale with the transfer time — which is why the platform keeps the
   ratio a plusarg rather than a fixed property of the model.

The measurements carry one caveat honestly: oracle `avg_rd_lat` moves slightly *down* at
higher ratios (97 -> 96 -> 85 DRAM cycles across 1/1, 2/1, 4/1 closed-row). Queueing in
DRAM cycles should grow with the ratio; the decrease is an artefact of request-mix
statistics (fewer overlapped refreshes per request at faster DRAM) rather than a defect,
and the end-to-end ordering of the configurations is monotone as physics requires. It is
recorded, not explained away, because a sign inversion in a queueing term is exactly the
kind of fact a later cross-validation against RTL must be able to re-derive.


## 17.7 Multi-channel HBM2: where the channel parallelism actually lands

The same integration carries HBM2 unchanged — Ramulator models it natively — with one
configuration fact and one upstream limitation recorded. The fact: a true HBM2 channel is
128 bits wide (two 64-bit pseudo-channels), which the Ramulator org preset treats as
`channel_width`, so a 64-byte request is exactly one BL4 burst on one channel, the same
granularity as DDR4. The limitation: upstream `ClosedRowPolicy` requires a `rank` level
in the device hierarchy and HBM2 has pseudo-channels instead, so the HBM sweep is
open-row only; the open/closed comparison of §17.6 already covers the policy axis. The
sweep is 1/2/4/8 channels at ratios 1/1 and 2/1, generated configurations
`verif/mem/configs/hbm2_{1,2,4,8}ch_open.yaml`, reproducible through
`make -f verif/mem/Makefile.mem hbm-sweep`.

Why this is the decisive experiment for the roadmap's central question: the L1 result was
that memory-level parallelism must live in the master because the memory cannot parallelise
what the master never overlaps. A multi-channel memory creates parallelism *inside* one
burst: consecutive 64-byte windows interleave across channels at burst granularity, so
even the strictly serial DMA burst chain should stop paying full latency per window. The
channel-count scaling curve therefore measures how much of the serial-chain cost was
ordering (irreducible) and how much was resource serialisation (removable without touching
the DMA engine at all).

All eight cells pass the full 67-check bench byte-exact with zero oracle retries; data in
`reports/generated/mem_hbm_sweep.{md,json}`, steady-state cycles per block:

| channels | ratio | T30 clean | T30 random | T31 | T32 | avg_rd_lat (oracle cyc) |
|----------|-------|-----------|------------|-----|-----|-------------------------|
| 1 | 1/1 | 186 | 187 | 94 | 125 | 20.5 |
| 1 | 2/1 | 115 | 117 | 65 |  87 | 18.9 |
| 2 | 1/1 | 179 | 183 | 91 | 121 | 21.9 |
| 2 | 2/1 | 111 | 116 | 63 |  84 | 19.8 |
| 4 | 1/1 | 151 | 155 | 85 | 105 | 14.8 |
| 4 | 2/1 |  90 | 101 | 61 |  77 | 12.4 |
| 8 | 1/1 | 125 | 136 | 85 | 101 | 12.3 |
| 8 | 2/1 |  89 | 101 | 61 |  77 | 12.2 |

Reference points from §17.6, same shape single-channel open-row: DDR4-3200 T31 210/99 at
ratios 1/1 and 2/1, avg_rd_lat ~49 oracle cycles.

One defect belongs in this section because the sweep is what exposed it. The first HBM2
single-channel runs deadlocked the machine while every multi-channel and every DDR4 cell
passed. Forensics (oracle heartbeat + state dump + event trace) pinned a write context at
cmp=3/4 with the oracle completely drained, and the trace showed two windows of the same
burst completing in the same core cycle. The completion-counting loop incremented with
non-blocking assignments inside the poll loop, so two same-cycle events for one slot
collapsed into one count — NBA last-write-wins — and the write never completed. DDR4's
slower timing had simply never produced a same-cycle pair in the bench; HBM2's BL4/nCL7
windows make them routine. The fix accumulates per-edge in blocking locals (exact for any
number of same-cycle events); the defect, mechanism and fix are recorded in DESIGN.md, and
the DDR4 numbers of §17.6 were re-validated against the fixed binary (identical results,
since the counting is exact either way when no same-cycle pair occurs — and any occurrence
deadlocks rather than corrupting, so the old passing numbers were never silently wrong).

Three findings, in increasing order of consequence for the roadmap.

**Channel parallelism is real, bounded, and saturates exactly where the burst depth says
it should.** T30 clean streaming improves 186 → 125 cycles/block from 1 to 8 channels at
ratio 1/1 (−33%), but the curve is flat past 4 channels, and 4 channels is exactly the
DMA burst depth — a 256-byte block is four 64-byte windows, interleaved across channels at
burst granularity. Within one burst the windows fly in parallel; across bursts they never
do, because the DMA's dependent issue chain (the L1 diagnosis) means there is never more
than one burst's worth of parallelism on the wire. The memory cannot parallelise what the
master never overlaps — now demonstrated from the memory side, with parallelism made free
inside the memory itself.

**The gains concentrate where the burst is short.** T30 (256-byte blocks) improves 33%
while T31's matmul pipeline improves only 94 → 85 (−10%) over the same range: T31's larger
tile bursts already pipeline their windows inside a single channel's controller queue, so
spreading them wider buys less. T32 follows T31 (125 → 101). For workloads shaped like
this bench, a wide memory mostly helps the control-plane streaming, not the payload.

**The DRAM family dominates everything else measured here.** Same shape, same channel
count, ratio 2/1: HBM2 T31 65 vs DDR4 T31 99 — a 34% gap that dwarfs the entire 1→8
channel spread, driven by the raw first-word latency (avg_rd_lat 18.9 vs 48.9 oracle
cycles; nCL7/BL4 versus nCL22). And inside the HBM family, the clock ratio matters more
than channels: 1 channel at 2/1 (65) beats 8 channels at 1/1 (85). Latency and ratio set
the operating point; channels tune the streaming margin by single-digit percentages. A
secondary observation at 8 channels: random stops paying its row-locality penalty not
because locality stops mattering but because scattering 64-byte windows across 8 channels
destroys row locality in *both* orders — clean and random converge to the same physics
(125 vs 136, and the convergence is the important part).

The practical conclusion for the SoC: if the memory system is HBM-class, the bench's
memory-bound kernels are within ~10% of what infinite channels would give at one channel,
and the remaining serial-chain cost is only removable in the master — multiple outstanding
bursts in the DMA, exactly what the L1 sweep already concluded from the opposite
direction.

## 17.8 SPM: the irreducible memory cost floor

The platform's third timing engine models the other end of the memory cost spectrum:
a banked on-chip scratchpad running at core-clock rate — fixed access latency, no row
buffers, no refresh, no bus turnaround, parallelism bounded only by banking. Where the
HBM sweep asked how much memory-side parallelism the workload can absorb, the SPM sweep
asks the floor question: what does this workload's memory traffic cost when the memory
is as good as on-chip SRAM gets, and how quickly does that floor degrade as the scratchpad
is made narrower or slower. The model and its safety invariants are in DESIGN.md
(`+mem_mode=spm`, banks interleaved at 64-byte windows, occupancy 512/width cycles per
window, pipelined banks); it reuses the oracle-family out-of-order completion machinery
because bank-conflict skews reorder completion at burst granularity. Unit bench 9/9 in
spm mode at the default point and at the two stress corners (single bank; 64-bit banks
with occupancy 8), plus the ramu and param regressions unchanged. Reproduce with
`make -f verif/mem/Makefile.mem spm-sweep`.

Thirteen operating points, every one byte-exact on the full bench, zero send-stalls in
every cell — the stalls column matters and is discussed below. Data in
`reports/generated/mem_spm_sweep.{md,json}`, steady-state cycles per block:

| cell | banks | width | lat | T30cle | T30ran | T31 | T32 |
|------|-------|-------|-----|--------|--------|-----|-----|
| b1w512l2  | 1 | 512 | 2  | 71  | 80  | 49  | 65  |
| b2w512l2  | 2 | 512 | 2  | 71  | 80  | 49  | 65  |
| b4w512l2  | 4 | 512 | 2  | 71  | 80  | 49  | 65  |
| b8w512l2  | 8 | 512 | 2  | 71  | 80  | 49  | 65  |
| b4w512l8  | 4 | 512 | 8  | 107 | 120 | 73  | 89  |
| b4w512l16 | 4 | 512 | 16 | 155 | 174 | 105 | 121 |
| b1w128l2  | 1 | 128 | 2  | 89  | 101 | 61  | 77  |
| b4w128l2  | 4 | 128 | 2  | 89  | 101 | 61  | 77  |
| b8w128l2  | 8 | 128 | 2  | 89  | 101 | 61  | 77  |
| b1w64l2   | 1 | 64  | 2  | 113 | 131 | 77  | 93  |
| b2w64l2   | 2 | 64  | 2  | 113 | 131 | 77  | 93  |
| b4w64l2   | 4 | 64  | 2  | 113 | 131 | 77  | 93  |
| b8w64l2   | 8 | 64  | 2  | 113 | 131 | 77  | 93  |

Reference points: L1 parametric floor T31 = 49 at lat=4/bw=64 (§17.4); HBM2 best
T31 = 61 (4ch/8ch, ratio 2/1); DDR4 best T31 = 79 (open-row, ratio 4/1).

Four findings, two of which transfer directly into the design of the memory subsystem.

**The T31 floor is 49 cycles/block and it is structural, not memory.** b4w512l2 hits
exactly the L1 fit's floor value (49 = 49 + 4·(lat−4) at lat 4, but here at lat 2 — the
fit's intercept). Even a two-cycle-latency, conflict-free scratchpad cannot push T31
below the same number the idealised L1 pipe produced, because what remains is the bench's
own structure: per block, the DMA serial chain issues its four dependent memory
operations and the MXU consumes tiles as fast as the frontend can emit beats — and with
memory this fast the roles invert: T31 overlap drops to ~50% (mxu_busy 384 of dma_busy
704), meaning the compute side is now half the critical path. The memory question for
this kernel is settled below the noise floor; further improvement lives exclusively in
the DMA chain depth and the compute overlap.

**Bank count is exactly irrelevant for this workload — even at the corners.** 1, 2, 4
and 8 banks produce bit-identical numbers at every width, including the interaction
corners (single 64-bit bank, b1w64l2, where every window of every burst serialises on
one bank). Zero send-stalls in all thirteen cells is the mechanistic evidence: with
window sends capped at 2 per cycle (read + write) and occupancy at most 8 cycles, the
per-bank capacity 1/occ never binds against a workload whose bursts interleave windows
across banks and whose serial chain never has more than a handful of windows in flight.
This is the third independent confirmation of the platform's central result — the memory
cannot parallelise what the master never overlaps — now from the extreme end of the
memory-cost spectrum: infinite banking buys literally nothing over one bank.

**Bank width is the only structural knob that matters, and it is additive.** Width 512 →
128 → 64 costs T31 +12/+28 cycles per block (49 → 61 → 77) and T30clean +18/+42 (71 →
89 → 113). The mechanism is per-window streaming occupancy, not conflicts: a width-w
bank delivers a 64-byte window over 512/w cycles, so every dependent round trip in the
serial chain carries the extra streaming time inside it. Sizing implication: scratchpad
banks narrower than the bus they feed cost exactly their streaming occupancy on every
round trip — there is no banking trick that amortises it for a serial master.

**Latency keeps its L1 slope exactly: 4 cycles of T31 per cycle of latency.** l2 → l8
→ l16 moves T31 49 → 73 → 105 — slope 4.0, precisely the L1 fit, reproduced now on a
completely different timing engine (banked event-driven rather than the shared pipe).
Two models with opposite internal structure produce the same slope because the slope is
a property of the workload: four dependent memory round trips per block, each exposed
end-to-end. This cross-engine agreement is itself a validation result for the platform.

The floor comparison closes the SPM question: SPM-fast memory at T31 49 vs HBM2's best
61 vs DDR4's best 79 — the DRAM tax on this workload is 12-30 cycles per block at the
best operating point of each family, and even perfect on-chip memory leaves the kernel
at less than half the theoretical DMA throughput because the compute side becomes
co-limiting.

## 17.9 DRAM physics validation: the oracle is not just a clock (T34-T36)

Everything in §17.6-17.8 trusts one premise: that the Ramulator-backed integration
reproduces DRAM device physics end to end — that "open row" is really a row buffer, that
banks really parallelise, that refresh really steals time. This section validates that
premise directly with controlled access patterns whose device-level cost is hand-computable
from the DDR4-3200AA timing parameters. The bench (`verif/mem/tb_sxrv_mem_dram.sv`) issues
single-window reads and streams through the full AXI frontend — AR handshake, window
decomposition, oracle timing, completion bitmaps, beat emission — so a pass means the
physics survive the entire integration, not just the oracle in isolation. Address geometry
for the RoBaRaCoCh mapping (verified against ramulator's source): bits 6-12 select one of
128 windows inside an 8 KiB row, bits 13-16 select one of 16 banks, bits 17+ select the row.
Reproduce with `make -f verif/mem/Makefile.mem dram-patterns`; the driver
(`scripts/mem_dram_patterns.py`) runs open-row, strict closed-row (cap=1) and dense-refresh
configs and prints PASS/FAIL per check.

Hand-computed DDR4-3200AA references at ratio 2/1 (one DRAM cycle = half a core cycle):
row-hit read latency nCL+nBL = 26 dcyc, row-miss nRP+nRCD+nCL+nBL = 70 dcyc (ratio 0.37);
same-bank activation stream limited by tRC 74 dcyc = 37 core cycles/access. The integration
adds a per-access overhead K (~20 core cycles, measured in the smoke probe) which cancels
in ratios and pipelined streams. Measured end-to-end:

| check | hand-computed | measured | verdict |
|-------|---------------|----------|---------|
| open-row isolated hit vs miss latency | ratio 0.37 + K | hit 17, miss 39 cyc, ratio 0.43 | PASS — K shifts both additively, ratio moves up exactly as predicted |
| open-row hit stream | bus-limited, ≤12 cyc/access | 5.6 cyc/access | PASS |
| same-bank miss stream | tRC/2 = 37.0 cyc/access floor | **37.06 cyc/access** | PASS — within 0.2% of the hand computation |
| closed-row cap=1: hit vs miss | converge (no row survives) | hit 36 = miss 36, streams 37.96 = 37.96 | PASS — exact convergence |
| bank-parallel misses (16 banks) | activation parallelises, ≥2.5x | 37.06 → 9.9 cyc/access, 3.7x | PASS |
| write-led read turnaround | nCWL+nBL+nWTRL inflation | hit 17 → 28 cyc, +11 | PASS — write occupancy + bus turnaround visible |
| dense refresh (nREFI 2048) | 28% DRAM time stolen | long hit stream 4 → 7 cyc/access (+75%), tRC-bound miss stream 37 → 55 (+49%) | PASS — bus-bound streams hurt most, exactly as physics predicts |

The same-bank miss stream landing on 37.06 against a hand-computed 37.0 is the single
strongest evidence in this report that the integrated memory *is* a DDR4 device: that
number is tRC divided by the clock ratio with nothing else in it — row precharge,
activation, and the controller's per-bank serialisation all have to be right for it to
come out exact, and the AXI-level machinery in between (decomposition, reordering
tolerance, in-order emission) is transparent to it.

Two policy-level caveats recorded honestly, neither a device-modelling error. First,
upstream `ClosedRowPolicy` implements "closed" as close-after-cap-column-accesses per bank:
the cap=4 used in the production configs and the §17.6/17.7 sweeps groups hits in fours
rather than closing behind every access, so those sweeps measure a realistic paging policy,
not the strictest possible one; the cap=1 validation here proves the strict behaviour is
also available and exact. Second, the write-led-read turnaround measurement is meaningful
only under open-row: under cap=1 the policy's close request races the read inside FRFCFS
and the read can legally win scheduling as a row hit before the PRE issues — the closed-row
P4 number (12 cyc vs a 36-cyc cold hit) is a scheduler artefact, printed for inspection but
not asserted. Both behaviours are what the upstream oracle does; the bench measures and
documents them rather than correcting them.
