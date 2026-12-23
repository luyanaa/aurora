# Layered memory verification platform — design notes

Status: **L1 implemented and verified** (2026-12-22). Unit bench 9/9 PASS,
core32 67/67 byte-exact at the reference operating point. This file is the
design contract for the `verif/mem/` lane; the numbers it produces are
reported in the reports/ series. Sections below marked "as built" describe
the implementation; the rest is the original plan, kept because L2 builds on
it.

## Why

The 32x32 Matrix core-level workload (reports/16 T28–T31) is measured against
`verif/sxrv_soc_mem.sv`: fixed-latency, per-port independent read/write engines,
no shared data bus, no banks, no refresh. reports/15 section 15.75.4 states the
caveat explicitly: the knobs measure sensitivity, not a DRAM controller. With
the full end-to-end workload now passing, every further performance
optimisation (SFU streaming, DMA descriptor prefetch, panel reuse) needs a
memory model that can tell a real win from an artefact of an idealised memory.

## The four levels

| level | model | purpose |
| --- | --- | --- |
| L0 | existing `sxrv_soc_mem` semantics | fast functional correctness, reproduces every earlier number |
| L1 | parameterised AXI latency/bandwidth | latency / bandwidth / outstanding sweeps (T32, T33) |
| L2 | cycle-level DRAM timing | bank, row buffer, refresh, turnaround, reordering (T34–T36) |
| L3 | real MC RTL + PHY BFM (YuQuan Baiyang + TinyPHY) | protocol/controller/DFI correctness |

All four share the Core32 benchmark and the same backing store. L3 is out of
scope for this document except as an interface constraint.

## Decoupling: data model vs timing model

The one structural rule everything below obeys: **the data store and the timing
engine are separate, and a write becomes visible only when the timing engine
commits it** — never when its W beat is accepted. A read beat fetches its data
from the array at the moment the beat is delivered, so a read that correctly
orders behind a write sees the new data with no forwarding logic.

- Data model: dense 64-bit-word array (the current testbenches address a few
  hundred KiB), byte strobes, preload/peek back door, single physical address
  space shared by both ports.
- Timing model: decides when a transaction may complete. Owns bank state, row
  hits, turnaround, refresh (L2), or nothing but latency + a bandwidth pipe
  (L1). Never touches data.

Hazard rule: a read transaction may not complete before an earlier-accepted
write transaction whose address range overlaps it has committed. Everything
else may reorder. This is what real controllers do (they hazard-check or
forward), and without it a reordered read would observe a stale value that no
real memory system would produce — false test failures.

## Module structure — as built (L1)

The L1 implementation is one monolithic `sxrv_soc_mem.sv` rather than the
frontend/timing split sketched in the original plan. Inside it, the structure
is three clocked processes with strict single-writer ownership:

```
verif/mem/sxrv_soc_mem.sv   drop-in replacement for verif/sxrv_soc_mem.sv:
                            identical module name and port list, plusarg-
                            configured timing. Compile INSTEAD of the
                            original; no existing testbench changes.
  PENG                      the shared timing pipe: admission ring, per-burst
                            ready time, byte-budget service with read/write
                            turnaround penalty, read watermarks, commit-FIFO
                            producer.
  GPORT (x2, generate)      per-port frontend: read ring (AR accept, strict
                            ring-order R emission, per-ID ordering by ring
                            order), write ring (AW contexts, W ingress FIFO,
                            B responses in AW order), context release after
                            commit drain AND B push (both required).
  PCM                       commit-FIFO drain + preload: the only writer of
                            the backing array. Drain is unconditional every
                            cycle (never serialised behind preload) so its
                            lag behind pipe retirement is exactly one cycle —
                            see the write-before-read argument below.
verif/mem/tb_sxrv_mem.sv    unit bench: T1–T7 byte-exactness/ordering suite.
verif/mem/Makefile.mem      standalone make fragment (includes the root
                            Makefile read-only for CORE/SIM_FLAGS).
scripts/mem_sweep.py        T32/T33 sweep driver: parallel runs, markdown out.
```

## L1 timing semantics — as built

- One shared, strictly in-order completion pipe (the single data bus the two
  ports contend for). In-order completion is the controller-performance lower
  bound: right for sensitivity sweeps, and it makes the hazard rule trivially
  true, so L1 needs no overlap tracking at all.
- A burst occupies the pipe for ceil-windows of TXN=64 bytes; each window costs
  max(1, ceil(64/mem_bw)) cycles, up to 8 windows per cycle for a read burst.
  Write windows complete at most one per cycle (keeps the commit FIFO and the
  array write port single-entry; costs nothing at bw <= 64).
- First-byte eligibility is admission_cycle + mem_lat; a direction switch
  costs mem_turn idle cycles once.
- Write admission happens only when the burst's last W beat has arrived (a
  controller cannot schedule data it does not have). Write pipe order can
  therefore differ from AW order; B responses are emitted in strict AW ring
  order regardless — always legal, conservative for multi-ID writes.
- Write-before-read, exact argument: a write window retires in the pipe at
  edge T. PCM drains its commit entry at edge T+1 (lag exactly 1 because the
  drain is unconditional). The earliest any read window can retire is edge
  T+1 (the pipe was busy with the write until T), so the read's watermark is
  visible in the cycle after T+1 and its first R beat fires no earlier than
  the edge ending that cycle — strictly after the commit. No overlap tracking,
  no forwarding, correct by construction.
- R data is sampled combinationally at beat emission. With the pipe strictly
  in-order and the drain invariant above, a read can never observe a state
  older than every write that precedes it in pipe order.
- Deliberate limitations (unchanged from the plan): no reordering, no row-hit
  fast path; write pipe occupancy counts full window bytes (what a DRAM burst
  does anyway); commit assumes INCR bursts; one clock domain; out-of-range
  writes handshake + SLVERR and are dropped at commit, matching legacy.

Runtime knobs (plusargs, project convention per reports/15 §15.75):

```
+mem_mode=param|dram        timing engine mode (default param)
+mem_lat=<n>                first-word latency, core cycles (L1; default 4)
+mem_osd=<n>                read transactions in flight per port (default 4)
+mem_bslots=<n>             write responses in flight per port (default 4)
+mem_bw=<n>                 shared completion pipe bytes/cycle (default 64)
+mem_turn=<n>               read/write turnaround penalty cycles (default 0)
+mem_txn=<n>                transaction granularity bytes (default 64)
+mem_mode=dram knobs: +mem_banks +mem_rows_bits +mem_trc +mem_tras +mem_trp
                      +mem_trcd +mem_tccd +mem_tburst +mem_refi ... (TBD in L2 pass)
```

## L2 timing oracle — Ramulator 2.0 over DPI, as built

`+mem_mode=ramu` replaces the parametric pipe entirely: PENG never admits and every
window is timed by a vendored Ramulator 2.0 (`deps/vortex/third_party/ramulator`, MIT)
through a thin DPI wrapper (`verif/mem/dpi/sxrv_ramulator_dpi.cc`).

```
verif/mem/dpi/sxrv_ramulator_dpi.cc    C++ wrapper: init/tick/send/poll/stats/finish.
                                       Owns the rational clock-rate conversion
                                       (+mem_ratio_num/den oracle cycles per core
                                       cycle, default 2/1) and an internal event FIFO.
verif/mem/configs/ddr4_3200_1ch.yaml   operating point: DDR4-3200AA, 1 ch x 1 rank,
                                       FRFCFS, closed-row, all-bank refresh. Runtime
                                       YAML - latency/timing/org knobs are config text.
verif/mem/patches/0001-write-completion.patch
                                       upstream ramulator never completes writes; the
                                       patch serves them through the pending queue at
                                       nCWL+nBL and scans the whole queue (not just the
                                       head) because write entries can then sit ahead
                                       of younger reads. Reads still complete in issue
                                       order among themselves (monotonic departs).
scripts/fetch_ramu_ext.sh              shallow-clones yaml-cpp/spdlog/argparse at the
                                       exact tags ramulator pins, into deps/ramu_ext.
                                       Necessary because FetchContent performs full
                                       clones, which hang for tens of minutes here.
scripts/build_ramulator.sh             applies the patch if absent, configures with
                                       FETCHCONTENT_SOURCE_DIR (offline), builds.
```

Inside the SV model the oracle driver (ORACLE) is one more clocked process:

- Bursts decompose into 64-byte windows exactly as in param mode. Each window is one
  ramulator request; the tag carries port/write/slot/window. Sends go out in-order per
  burst, at most one read and one write window per cycle; oracle backpressure
  (32-entry channel buffers) holds the cursor, nothing is lost.
- Completion events may be OUT OF ORDER across windows and bursts (FRFCFS reorders).
  Per-window bitmaps (`rb_wdone`) gate read-beat emission; write windows push into a
  completion-ordered commit ring in the order their events arrive.
- Same-ID read ordering is enforced explicitly (`rb_idblk`): a slot is ineligible while
  any earlier ring slot with the same ID is still active. In param mode this is a no-op
  because in-order completion already makes eligibility monotone in ring order; in ramu
  mode it is the only thing between FRFCFS reordering and a hard AXI violation. (Caught
  in review before ever firing in the bench; different-ID reordering remains legal and
  is what the oracle is for.) Once the elder burst's emission is finished, the block
  lifts immediately (rb_done) rather than at ring retirement.
- Same-cycle completion events must each count: adjacent windows finish back-to-back in
  fast DRAM timing (HBM2 BL4/nCL7 at ratio 2/1 completes two windows of one burst in the
  same core cycle routinely), so the poll loop accumulates cmpcnt in blocking locals and
  commits once per edge per slot. Counting with non-blocking increments inside the loop
  resolves NBA last-write-wins, silently uncounts one event, wc_cmpcnt never reaches
  nwin, wdone never fires, and the write deadlocks the machine — the HBM2 single-channel
  hang. DDR4's slower timing had simply never produced a same-cycle pair in the bench;
  the bug was always there. (Caught by oracle-heartbeat + memdbg forensics: oracle fully
  drained, one write context pinned at cmp=3/4, trace showing win2/win1 landing in the
  same cycle.)
- Ring-order retirement: a burst whose emission finishes ahead of the ring order is
  marked rb_done and freed only when its position reaches the head. Retiring on
  completion with an unconditional head++ would retire the LIVE head slot — ring
  corruption under any cross-ID overtaking, silent because it requires a young burst to
  finish while the head is still emitting. Positions stay contiguous, so the FIFO
  accounting the AR accept logic uses is exact under reordering, at the price of a
  finished burst occupying capacity until its turn. In param mode completion is always
  at the head, so the mechanism is a strict no-op there.
- Context release is level-based counting: a write context retires when its B response
  is queued and its drained-window count reaches its window count. The positional
  last-window test of L1 is wrong under reordering, and the pulse/latch mechanism it
  used had a latent same-edge race even in param mode; both are gone. This change also
  hardened param mode — the same release logic serves both.
- Write-before-read under reordering: a read beat is blocked while the commit ring is
  non-empty (`commit_busy`), conservatively. Ordered-after-B reads are safe because B
  waits for ALL completion events, and any write event polled is in the ring until
  drained; the drain beats any subsequently-sent read's completion by the round-trip
  margin. In param mode no blocking is needed — the single in-order pipe makes the
  invariant true by construction, and blocking there would regress the L1 baseline.

Known modelling simplifications (deliberate, documented, neither affects the bench):

1. A beat is eligible when the window containing its FIRST byte completes. An unaligned
   full-width beat can straddle two windows; the tail bytes' window is not awaited.
   Param mode has the same semantics, so the modes are consistent.
2. A read whose oracle completion precedes a racing write's drain can sample the write's
   data (the block is on drain completion, not oracle order). Benign: equivalent to the
   read having been issued later. AXI-ordered correctness is unaffected.

## SPM mode — banked on-chip scratchpad, as built

`+mem_mode=spm` is the third timing engine and the floor of the platform's cost ladder:
an on-chip scratchpad at core-clock rate — fixed latency, banked parallelism, no row
buffers, no refresh, no turnaround. It answers the question the DRAM modes cannot: how
much of the measured cost is irreducible memory physics, and how much is DRAM-specific
overhead. It reuses the oracle-family completion machinery (per-window bitmaps, c2
commit ring, level-based write release) rather than the parametric pipe, because bank
conflict skews make completion order differ from emission order at burst granularity.

```
+mem_spm_lat=<n>   fixed access latency in core cycles (default 2)
+mem_spm_w=<n>     bank width in bits (default 512); occupancy occ = ceil(512/width)
                   cycles per 64-byte window — a narrow bank streams one window over
                   several cycles and is busy for all of them
+mem_spm_nb=<n>    bank count (default 4, max 32); windows interleave: bank = (addr/64) % nb
```

Semantics and the invariants that make it safe:

- Banks are pipelined single-ported arrays: a new same-bank access is accepted as soon
  as the previous occupancy clears, and every access completes after lat + occ − 1
  cycles flat. Completion order is therefore send order per bank and globally when
  occupancy is uniform, with cross-bank send skews reordering at burst granularity —
  exactly what rb_idblk and the commit ring already handle.
- The in-flight array (SPX=64 entries) is a hard capacity: a full array or a busy bank
  is send backpressure identical to the oracle's, the cursor holds and retries, nothing
  is ever dropped. Timers always decrement, so progress is guaranteed — no deadlock
  cycle exists: consumption frees entries, entries free the array, the array frees sends.
- Events are held state, not pulses: a mature entry whose commit ring has no room simply
  waits, which is the same event one cycle later and already tolerated by the reordering
  machinery. This removes any need for send-side ring-space gating.
- Same-edge bookkeeping uses blocking shadows (busyw for bank occupancy, spv for array
  validity) committed once per edge — the write scan, read scan, and two event iterations
  in one cycle must all see each other's allocations and consumptions. This is the same
  hazard class as the same-cycle cmpcnt defect the HBM sweep exposed, designed out up
  front rather than caught afterwards.
- One read and one write window are sent per cycle at most (the crossbar assumption);
  since completion latency is uniform, completions can never exceed sends in any cycle,
  so the existing two-events-per-cycle poll loop is exact for SPM.
- Runtime stats: `spm: rd/wr/events/send-stalls` in the +mem_report footer; send-stalls
  measures bank-conflict plus array-full pressure and is the direct evidence of whether
  the banking or the width is the binding constraint in a sweep cell.


1. Every burst is decomposed into fixed-size, aligned transactions of
   `mem_txn` bytes; a narrow beat shares its window transaction with its
   neighbours (DRAM fetches the whole burst regardless).
2. Same AXI ID responses stay in order — the frontend holds a per-ID assembly
   queue; out-of-order completion is visible only across IDs.
3. AW and W handshakes are independent; W may lead AW (the legacy model already
   accepts this and the core relies on it).
4. WSTRB is applied byte-wise at write commit; narrow writes merge into their
   window.
5. RLAST/BRESP/RRESP propagate; out-of-range accesses keep the legacy SLVERR
   behaviour so out-of-range testbench writes (e.g. the 0x4000_0000 panel
   window) behave exactly as before.
6. DMA and LSU share one physical address space and one backing array.
7. Core clock and "DRAM clock" are the same simulation clock for now; the
   engine's timing parameters are expressed in core cycles. Frequency-ratio
   support is a later refinement (rational-ratio gear-boxing inside the
   timing engine, interface unchanged).

## Verification plan

- V1: legacy-behaviour equivalence — **DONE**: default plusargs (lat=4,
  osd=4, bw=64) on core32 pass all 67 checks byte-exact (T28–T32; the bench
  grew T32 while this lane was in flight). T32 wall 1076 vs 1075 legacy,
  steady 65 = 65, overlap 94% = 94% — within one cycle because the workload
  never saturates a shared 64 B/cyc pipe at this operating point.
- V2: synthetic unit bench — **DONE**: `tb_sxrv_mem` T1–T7 PASS (full-width
  and narrow write/read byte-exactness both ports, interleaved write/read
  ordering stress, two-ID concurrent reads, preload visibility, W-before-AW,
  24+24 randomised dual-port burst stress against a byte-level reference
  model). Not yet covered: the 64-bit/512-bit asymmetric geometry of
  tb_sxrv_soc (commit byte logic is bus-width parametric by construction but
  only 512/512 is verified); turnaround exactness; SLVERR paths.
- V3: T32/T33 sweeps — **DONE**: the 18-point matrix lat {4,40,80} x osd {4,16} x
  bw {64,32,16} on the full core32 bench, all cells byte-exact. Data and analysis:
  reports/17-layered-memory.md §17.3-17.4, reports/generated/mem_sweep.md. Headline:
  latency passes through at full slope once per link of the DMA engine's serial burst
  chain (4 per T31 block) and double-buffering does not hide it; osd is exactly
  invariant (the memory is never the serialiser); bandwidth costs 6-10 additive cycles
  per block per halving. The measured lever is DMA memory-level parallelism.
- V4: L2 Ramulator integration — **DONE**: DPI wrapper + write-completion patch +
  DDR4-3200AA operating point; oracle smoke (write completion, row locality, isolated
  latency 36 core cycles at ratio 2/1, zero lost events), unit bench 9/9 in both modes,
  core32 67/67 byte-exact in all six sweep cells (closed/open row x ratio 1/2/4),
  traffic conservation exact, param-mode regression cycle-identical (T32 wall 1076
  before and after every integration step). Data and analysis:
  reports/17-layered-memory.md section 17.6, reports/generated/mem_ramu.md.
- V5: DRAM-physics pattern validation — **DONE** (T34-T36): `tb_sxrv_mem_dram` +
  `scripts/mem_dram_patterns.py` (`make -f verif/mem/Makefile.mem dram-patterns`).
  End-to-end through the AXI frontend, cross-checked against hand-computed DDR4-3200AA
  physics. Evidence: same-bank row-miss stream 37.06 cyc/access vs hand-computed
  tRC/2 = 37.0 exactly; open-row isolated hit/miss ratio 0.43 vs 26/70 = 0.37 plus
  integration overhead; closed-row cap=1 hit/miss convergence 36/36 exact; bank-parallel
  misses 3.7-4.6x over same-bank; write-led hit inflation +11 cyc (turnaround); dense
  refresh (nREFI 2048) slows long hit streams 4 -> 7 cyc/access and tRC-bound miss
  streams 37 -> 55. Geometry: RoBaRaCoCh bits 6-12 column (8 KiB rows), 13-16 bank,
  17+ row. Two honest caveats, both policy-level not device-level: upstream
  ClosedRowPolicy's cap counts column accesses per bank (cap=1 is strict closed-row,
  cap=4 groups hits in fours — used deliberately in §17.6/17.7 sweeps); and the
  write-led-read turnaround measurement is meaningful only under open-row because the
  cap=1 close request races the read in FRFCFS (the read can win as a row hit before
  the PRE issues).

## What this lane must not touch

`rtl/`, `Makefile`, `verif/tb_sxrv_core32.sv`, `verif/sxrv_soc_mem.sv`,
`verif/tb_sxrv_dma*.sv` — two other lanes (SFU, DMA/TCU streaming) are editing
in there concurrently. Integration with the Makefile is delivered as a
separate fragment + script under `verif/mem/` and `scripts/`; the maintainer
merges it when the other lanes settle.
