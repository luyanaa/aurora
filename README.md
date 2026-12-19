# Aurora — a RISC-V vector processor in the SX tradition

Aurora (design name **SX-RV**) is a vector processor for RISC-V that keeps what is worth
keeping from NEC's SX line — 256-element vector length, register-to-register execution,
first-class masks, full memory-access-pattern coverage, a deliberately thin scalar side —
and replaces what was an artifact of its time (bipolar clocks, liquid cooling, 512-way
interleaved SRAM, a proprietary ISA) with RVV 1.0, CMOS, GDDR7/DDR5 memory and a small
number of custom opcodes that all have software fallbacks.

The project is at the end of its documentation phase and the start of its RTL phase. What
exists: a calibrated design argument, the quantitative model behind it — vendored under
`generator/engine/`, driven by one JSON design point, and wired into both the RTL header
and the generated report tables — and a verified hardware scaffold for the issue boundary:
rename, 16-entry queue, two-port dispatch, sequencer, shared TLB, store-buffer gate and
frontend hooks, a unit-stride memory path whose masking is exact at the granule, all lint-clean and
passing 1 115 checks under Verilator - forty-five of which pin the element-readiness
frontier that makes chaining possible (including the two that say a word-wide fill of one granule and
of two are different questions), twenty-seven of which probe the mask register's layout bit by bit, seventeen of which compare a toolchain-built RVV program against Spike's own output element for
element, six of which exercise the register file at three element widths, and two of which measure two
packed binary32 results per lane-cycle against one binary64 result. The vector datapath exists and
runs: four lanes with a banked register file, a pipelined cvfpu FMA, unit-stride and indexed memory
units, and element-group chaining, all reached from a program built by the RISC-V toolchain and
executed on the patched CVA6. What does not exist: the matrix, special-function and 2-D DMA units
(reserved slots that fault), the permutation unit, two memory operations in flight, a cluster, and any
silicon.

```
Status        M1 closed (standard RVV on the patched CVA6); M2 under way (element chaining and
              the first strip-mined loop measured; memory concurrency next)
Baseline      docs + RTL, revision 1
ISA           RVV 1.0 + four custom opcode classes (custom-0/custom-1)
Default tile  8 lane × 4 cores, VLEN = 16384 (256 × 64-bit), 1.6 GHz
Issue model   1 scalar issue + 2 decoupled vector issue ports, 16-entry VIQ
Dependencies  deps/ (git submodules: cva6 in use; flex-sfu, fudian, coralnpu, vortex as
              pinned references for SFU, FP div/sqrt, Zvt matrix and multi-core, see deps/README.md),
              Verilator, Python 3.10+
```

## Why this shape

Three observations drive every decision in the design documents.

1. **Vector length 256 never changed** across thirty-five years and ten generations
   (1983–2020). It is the value that makes a 32-lane unit cost eight cycles per instruction
   and still keep start-up overhead amortised.
2. **Bytes per FLOP fell by ~16×** over the same period, from 8.2 B/FLOP on SX-2 to
   0.5 B/FLOP on Aurora. Every memory decision in this design is an answer to that curve:
   the cache hierarchy is a *bandwidth amplifier*, sized by the amplification factor and
   not by hit rate.
3. **The scalar core is a supply problem, not a prestige problem.** With `VL = 256` and
   32 lanes, a single-issue core plus two vector issue ports reaches ρ ≈ 0.88; a 6-wide
   out-of-order core would consume 48–81% of the compute area to fix a bottleneck that the
   measurement does not show.

## Repository layout

| Path | Contents |
| --- | --- |
| `README.md` | This file: project intent, baseline at a glance, conventions. |
| `reports/` | The design documents — fifteen English reports covering the five parts of the architecture plus the CVA6 integration, the generator, the PPA infrastructure, the dependency regression and the Phase 1 RTL. Start at [`reports/README.md`](reports/README.md). |
| `reports/00-baseline.md` | The single source of truth for parameters, the decision record, and the open items. |
| `reports/generated/` | Generated tables, CSV and `summary.json`. Written by `make generator`, never edited by hand. |
| `reports/figures/` | Figure inventory (assets not yet produced). |
| `rtl/sxrv/` | The SX-RV hardware. Integration: rename file, 16-entry issue queue, sequencer, dispatcher, shared L2 TLB, store gate, frontend hooks. Execution (Phase 1): banked vector register file, lane with integer ALU and the cvfpu FP64 / packed-FP32 FMA, vector function unit, unit-stride HBLSU and indexed HOLSU sharing one 512-bit AXI4 master, latency-injectable RAM model, and the core that routes dispatch ports to units. `sxrv_config.svh` is generated. |
| `rtl/area/` | Area budget, split into a fixed *integration* cost (checked against the 520 kGE planning figure) and a per-lane *execution* cost (checked against a 1 000 kGE ceiling at the default lane count). The CVA6 delta is checked against the 1.05 MGE red line. |
| `overlay/` | The CVA6 side: the CV-X-IF shim and the machine-checked integration anchors. Nothing here edits `deps/cva6`. |
| `verif/` | Twelve directed testbenches (sequencer, peripherals, lane, element-readiness frontier, mask unit, HBLSU, HBLSU address-channel stalls, HOLSU, core, CV-X-IF shim, VRF geometry, and the SoC) plus a function-unit stub, a two-master AXI memory model and the differential driver; `make sim` runs 663 checks, `make sim-geo` adds 6 at three element widths (1 792 element comparisons), `make sim-diff` adds 17 against Spike's golden arrays (SEW 64 and SEW 32), `make sim-shim` runs 63 more against CVA6's own CV-X-IF typedefs, `make soc-diff` compares every retired instruction of a SoC program against the same source in Spike (329 retires, 124 integer writeback values, §15.85; both sides now run the same image, §15.92), `make soc-sim` runs a toolchain-built RV64GCV program on the patched CVA6 with the vector backend attached (21 checks, see [`reports/15`](reports/15-correctness-audit-and-m0.md) §15.38 and the two defects that its rebuild found in §15.39), and `make soc-stream` runs the first *loop* on the same binary - four strip-mined passes of 256 binary64 elements at VLMAX, so every lane works, `C = A + B`, 1024 elements checked against an expectation the testbench computes, `free_pr` whole after 12 allocations (7 checks, 0.84 elements/cycle - 1 216 cycles, §15.43, §15.45, §15.49, §15.50, §15.51 and §15.52; the same run reports where a memory operation's cycles go, which is how §15.50 found 28 of a load's 62 in the register-file port and 56 of a store's 103 in its drain, and §15.51/§15.52 took them out by making both ports a bus beat wide, §15.53 by letting the completion engine write a window at a time (a short load is 11 cycles, not 65); the same kernel at a 64-element strip was 0.23 because it never left lane 0, and the same run now reports the **scalar share** milestone P3 is judged on - **0.41%** of the loop body on `stream` and **0.27%** on `dual`, against a 3% ceiling, while 326 of `stream`'s 329 idle cycles sit in the prologue's cold instruction fetch rather than in scalar supply (§15.54); §15.72 then measured that prologue on the integrated machine with four testbench-only probes and found that **259 of those 329 cycles pass before the core's first read burst reaches the bus** - the same 259 and the same cycle-268 first retirement in all four programs, with the front end asking at cycle 1, `itlb`/`rewind` zero and the port never once holding the core off - so the largest item in every kernel is a fixed property of the upstream core's boot path and the rest is fetch at 4.7 cycles per 16-byte request; it also corrects §15.71.1 by name, since the 432/544/509 `scalar` buckets are prologue *plus* tail (329/338/409 and 103/206/100); §15.73 then attributes the `dependent` bucket with a histogram of the commit stage's head PC and finds it is **not** an operand wait: 463 of `stream`'s 620 cycles are the scalar core parked on the loop's `vsetvli`, because the sequencer marks a `vsetvl` as a fence and the VIQ makes a fence both ineligible and the queue's barrier, so a strip cannot start until its predecessor has drained - `pipe`, which hoists that `vsetvli` by hand, has no such parking and is 14% faster; §15.74 then removes the fence rule and measures **zero** - 1 216 / 1 816 / 1 046 and `accepts` unchanged - because the loop's own `beqz t5` consumes the `vsetvli`'s scalar result, which is produced at in-order retirement); §15.75 then turns the memory model's read latency and read depth into run-time knobs (`+lat=`, `+osd=`), reproduces the old numbers exactly at the defaults, and sweeps 4/28/110/250 cycles against depth 1/2/4/8: the single-read model was itself a limit (**1 126 / 1 716 / 1 002** at zero latency with the four-deep path the HBLSU actually uses, `d1` figures 1 216 / 1 816 / 1 046), depth saturates at four in all twelve cells, and at 110-250 cycles the machine is latency-bound with the load's idle `wait` phase at 576-1 976 cycles - which is exactly what a second load context would recover, so §15.67's refusal is correct at zero latency and is now stated as a threshold between 4 and 28 cycles instead of as a design conclusion); §15.76 then splits that number into a fixed cost and a rate with the same loop at 1K/4K/16K/64K elements from one source (`make soc-prog-len`, `make soc-len`, the 1K image byte-identical to `soc_stream.hex`): **T(N) = 336.5 + 0.77179 N**, residuals under one cycle across a 64x range, i.e. a steady-state **1.296 elements/cycle** (32% of the four lanes) and a 337-cycle start-up that is 0.7% of a 64K kernel and 30% of a 1K one - so a strip costs 199 cycles of which 133 (67%) is the per-strip serialisation §15.74 isolated, 34 is the load-behind-load of §15.67 and 28 is the core between strips; at the 110-cycle latency of §15.75 the fitted rate falls to 0.614 and the start-up rises to 1 345, which is why latency stays a first-class parameter); §15.77 then answers the 259-cycle question the same way by elimination: the front end asks at cycle 1, the MMU's translation answers in the *same* cycle (0 cycles offered-unanswered), the I-cache is flushed for one cycle, and the I-cache itself does not accept a request until **cycle 256** - so the 259 is a 256-cycle cache initialisation gate plus 3 cycles of handshake, the same number in both programs, and of the 337-cycle start-up §15.76 fitted, 256 belongs to the core's cache and 81 to Aurora), and `make soc-pipe` runs the same arithmetic with the strip's store issued after the next strip's loads - **1 046 cycles** against `stream`'s 1 216 for byte-identical output, 128 cycles a strip, two elements per cycle in the steady state, and `dual` still zero with the dispatch trace that says why: the second port made a legal selection and the memory unit was still busy (§15.55, `+disptrace`), and `make soc-dual` runs a second loop with two independent output streams, `C = A + B` and `D = A - B`, both compared element by element (8 checks, 1.13 elements/cycle - 1 816 cycles, the first kernel this machine runs above one element per cycle, §15.44, §15.45 and §15.49 - and `dual` still 0 - not, as §15.44 guessed, because the memory side is strictly in order by rule: §15.46 removed the rule, kept the count, and found that one memory unit at a time is what forbids the pairing), and `make sim-fpu` re-runs three testbenches against the real cvfpu FMA, including a second `sxrv_fp_fma` instance with `PIPE_REGS = 2` that checks the admission credit under a 40-cycle burst. ; §15.78 then prices the two items the review left and changes no RTL: a store is **47.00** cycles at every kernel length (32 beats, 4 of AW, 4 of B, 1 of drain, 6 of setup - so 8 of the 15 overhead cycles are per-burst protocol and 1 is the commit-grant hold), a load **35.00**, and the overhead does not amortise: 15 x 256 = 3 840 cycles, **7.5%** of a 64K kernel, which reframes §15.67's store refusal (the 0.2-0.3% it measured was the grant hold alone, and the protocol overhead is a different module), and it settles the interleaving question against writing `INTERLEAVE_G`: the 36-cycle-per-lane arrival skew §15.70 blamed on block-interleaved fill is **8/12/16/20 (step 4)** on the four-deep read path, i.e. the arbiter's beat rotation and not the mapping, while the short-strip motive is real - the same 1 024 elements at a 64-element strip take **2 260** cycles instead of 1 126 (0.453 against 0.909 elements/cycle, three lanes dark) - but `G = 8` would turn four 8-beat bursts into thirty-two 1-beat ones, 880 cycles of latency at the 110-cycle point for a strip shape that is 1 of 256 strips, 0.4% of the kernel; so block interleaving stays, and the reopen condition is written down; §15.79 then asks the store where its 15 non-payload cycles actually are, with two new instruments - `+sttrace`, which prints one store's bucket one character per cycle, and `+bslots=`, which sets how many write responses `sxrv_soc_mem` may hold - and the answer overturns §15.78.1's attribution: the timeline is `.dAbbbbbbbb.RAbbbbbbbb.RAbbbbbbbb.RAbbbbbbbb.R.`, 32 beats + 4 addresses + 1 drain + 6 quiet + 4 responses, and with a buffered responder it is 44 (`.dAbbbbbbbb.Abbbbbbbb.Abbbbbbbb.Abbbbbbbb.R.`), so three of the fifteen were the model's single response register and four more are the model refusing a new address until the previous burst has reached the array - the core is ready at the burst's last beat, which removing the `W_IDLE` turn (a measured-neutral state, kept) proves by not changing the timeline by a cycle. `+bslots=1` reproduces 1 126 / 3 498 / 12 982 / 50 916 and 47.00 exactly, `+bslots=4` gives **1 117 / 3 453 / 12 793 / 50 151** and 44.00, and the corrected fit is **T(N) = 339.5 + 0.76007 N** - steady state **1.316 elements/cycle**, start-up 340 (256 of it the I-cache gate) - so what §15.78.1 priced at 7.5% of a 64K kernel is 1.5% recovered here, 2% left in the model's address coupling, and 4% structural (four lane bursts need four addresses) ; §15.80 then measures the one FMA claim that had only ever been written down - that a 1.6 GHz FP64 unit needs a real latency and that the wrapper's credit rule is ready for it - and finds the parameter meant to provide it inert: `PipeRegs: '{default: PIPE_REGS}` on fpnew's nested packed array is silently elided (**1 cycle for both** `PIPE_REGS` 0 and 2), and spelled out per operation group it does reach fpnew and then Verilator 5.032 refuses fpnew_fma_multi's input registers (`BLKANDNBLK`). So the latency moved to where it can be simulated: `OUT_STAGES` 0-3, a register chain between fpnew's result and the output FIFO, with the credit re-based on acceptance-to-FIFO so the stages sit inside the same *queued + in flight ≤ depth* rule. Measured accept-to-result **1 cycle at 0 stages, 3 at 2**, with 40 operations accepted in 40 cycles and worst outstanding 2 in both - latency bought without touching II, and for the first time a non-vacuous credit check. Two bench bugs had to be fixed to see it, both recorded: sampling after the clock edge reported 40 accepted / 41 returned (and had earlier produced the misleading "worst outstanding = 0"), and a stale result from the previous test sat in the two-stage chain when the burst began ; §15.81 then measures the one area row that was a formula, because the block flow cannot map it: `ppa/flows/vrf_area.py` sweeps 2 kbit to 16 kbit against 1/2/4 read ports and 2/4/8 banks, splitting a measured array into flops (one sky130 `dfxtp_1` is **5.33 GE/bit**) and everything that makes it a register file — a read port is **4.9 kGE** (1→2 = +5.0, 2→4 = +10.5), banks are **free** (43.7 at 4 banks vs 43.6 at 2), bits are linear at **20.3 kGE/kbit** and flat from 2 to 16 kbit, with a 1.9%-error fit `kGE = 20.295·kbit - 0.381·banks + 4.881·ports - 15.699`. Extrapolated on that floor the shipped per-lane file is **2 598 kGE in flops (20 784 kGE for 8 lanes)** against the ledger's 196 kGE SRAM row — 13.3×, and 8.7× the 300 kGE per lane the 1 200 kGE execution ceiling leaves — and the 192-entry renaming experiment is 7 794 kGE per lane, so it cannot be built in flops at any plausible budget and must be answered with macros or a smaller file; the word-mux term is a lower bound because a baseline bank holds 128 words where the mapped ones hold 8-16 ; §15.82 then sweeps the store buffer depth, which was parameterised but never measured on the machine: area at 2/4/8 beats per lane is **145.3 / 185.1 / 267.6 kGE** (sky130, the block flow with `--param ST_FIFO=n --no-merge`) and time is **1 264 / 1 912 / 1 082** at 2 against **1 216 / 1 816 / 1 046** at both 4 and 8, so **four is the knee** — cycle-identical to eight for 82.5 kGE less (6.9% of the execution ceiling) — and two loses 3-5% because the drain port is granted 52 times per store instead of once. Two corrections follow: the shipped default was 8, over-provisioned by 2x and now 4 (`sxrv_pkg::ST_FIFO_BEATS`, a guarded `SXRV_ST_FIFO`; the first attempt hand-edited the generated `sxrv_config.svh` and `make check` caught it), and the ledger's 183.7 kGE `hblsu` row turns out to measure a 4-beat buffer while the SoC was running 8 ; §15.83 then closes §15.79's open item by giving `sxrv_soc_mem` a second write-address context — the first attempt deadlocked (an address accepted on the cycle its predecessor finished leaves a stale held address, so every later burst's beats go to its predecessor's address and one response never arrives; the testbench symptom is `st_grant idx=4` forever) and the repair is a priority rule plus an assertion, with a second episode recorded where the ready equation became a combinational loop (`Active region did not converge`). Measured: a store drops from **47.00 to 41.00** cycles (32 beats + 4 now-free addresses + 1 drain + 1 response + 3 quiet), 64K from 50 916 to **49 386**, the fit to **T(N) = 342.5 + 0.74835 N** — steady state **1.336 elements/cycle** — and `stream` / `dual` / `pipe` to 1 204 / 1 792 / 1 037 ; §15.84 then runs down the 256-cycle start-up and refutes both candidates: CVA6's `icache_flush` is a 1-cycle pulse inside reset (the adapter's flush FSM is busy 14 cycles in the whole run, at cycle 952 — a `fence.i`), and every admission term in `hpdcache_ctrl_pe` measures zero while the fetch is refused, with the single blocker being `nop` — and inside it the **stage-1** half (`st1nop=1 st2nop=0 dirupdt=0 flushalloc=0 mshraloc=0`), i.e. a livelock in the upstream cache's stage-1 hazard bit, not a scan and not a flush. The terms are portless nets, so the reading came from a `$display` inside the build copy of the file (an artefact, not a source edit). Conclusion: the start-up Aurora should be judged on is **87 cycles, not 343** — 256 of it is CVA6's, for a reason that is not Aurora's to fix; naming the sub-branch needs one more probe and is left as the next step ; §15.85 then adds the differential the milestone asked for — the retired stream itself, instruction by instruction, against the same source run in Spike (`make soc-diff`, `make soc-diff-stream`): **326 retires and 122 integer writeback values** compared on a VL=64 program with 0 mismatches, and the **188 PCs** of the VLMAX stream program compared on their own, because Spike refuses a VLEN above 4096 bits (`zvl`) and so returns a different `vl` at 256 elements. Four mutations of the trace (a PC, a value, an `rd`, a dropped retire) are all caught. It also finds two things the audit had not: the trace's first version read only commit port 0 and lost **23 of 188** retires, and the SoC images run vector instructions with `mstatus.VS = 0`, which Spike traps on and CVA6 does not — the DUT has no vector-legality check at all ; §15.86 then answers the chaining-granularity question with a counter instead of a structure: `sim_lost_q` (a simulation-only model inside the scoreboard that records whether a refusal was for a granule its producer had already written) reads **0 against 202-591 frontier refusals** on smoke/stream/dual/pipe, the unit test's hole case proves the counter fires when a hole exists, so a per-granule bitmap - **4 096 bits, 87.3 kGE** at §15.81's flop cost - would have granted nothing and is not built ; the remaining kernel time is memory, not compute (304 load + 188 store occupancy in stream's 1 204 cycles) ; §15.87 then runs the first kernel that needs both memory units, `C[i] = A[idx[i]] + B[i]` (`make soc-gather`, `make soc-diff-gather`): all 1 024 elements correct and **346 retires / 126 integer writebacks** identical to Spike, at **4 629 cycles against `stream`'s 1 204** - 1 024 of its 1 280 read beats are the gather, one 8-byte transaction per 64-byte beat - with compute latency 102 -> 522 and 0 of 14 524 frontier refusals for an already-written granule, which bounds the dual-LSU arbiter at 5.5% and says the gather's transaction shape is the lever ; §15.88 then sweeps that gather's outstanding depth across six builds (1/2/4/8/16/32) and shows the sweep inert at the testbench's default memory model (`+osd=1` accepts one read at a time - the same shape of mistake as §15.80's `PipeRegs`), then meaningful at `+osd=8`: at 110 cycles of latency depth 1 is **31 422** cycles against depth 4's **17 102**, depth 2 already reaches the floor and 8/16/32 buy nothing, so **the knee is at two and the shipped four is past it** and H1's 32-128 credits are answered no. It also restates §15.87 on the canonical `+osd=4` model (3 846 against 1 117, 3.44x) and fixes the convention that a quoted kernel number carries its memory configuration ; §15.89 then measures per strip instead of per program, using the bench's store-completion intervals (169 cycles at 1K, 4K, 16K and 64K alike): `stream` **1.514 elements/cycle = 38% of its 64-beat read floor**, the gather **0.653 = 82% of its 320-beat floor** (beat-bound, not latency-bound - §15.87 retracted), `dual` 0.889, `pipe` 2.15-3.03 with four unrolled strips too few to settle it. It also quantifies the **closing window** the per-program average hides - 11-12% of the short kernels, 51% of the gather, 13% of the 64K run - and leaves it open with the candidates named; §15.90 then names it: the window is the end-of-program `fence.i` waiting on the D-cache flush acknowledge, 19 cycles in `stream`/`dual`/`pipe` and every `soc_len` length but 2 067 in `gather`, with identical write-back traffic (2 bursts, 4 beats) in all of them - and the bench's own back-door comparison costs 0.0997 cycles per element, so the length fit corrected for it is **0.66034 cycles per element = 1.514 elements/cycle**, matching the 169-cycle strip to four digits and making the earlier 1.316 twelve per cent pessimistic by construction; §15.91 then settles `pipe` with an eight-strip image (seven store-completion intervals): 119.75 cycles a strip = **2.14 elements/cycle, 1.41x `stream`**, and §15.89.2's 3.03 is retracted as the last strip of a pass averaged into the steady state; §15.92 puts `mstatus.FS = VS = Dirty` in every kernel's own prologue, so the differential deletes its four-instruction prelude and compares **byte-identical images** (329 retires / 124 writebacks on `soc-diff`, 193 PCs on `soc-diff-stream`, 349 / 128 on the gather), while the DUT still does not *check* either field - the images are legal now, the legality check is still missing - and the change moves every per-program constant by 6-11 cycles and no rate at all; §15.93 then counts the gather's *line* locality from the index alone (tb-only, printed on every gather run): 1 024 elements touch all 128 of `A`'s 64-byte lines, eight times each, so a strip of 256 elements touches 128 lines twice and a coalescer would spend **192 read beats instead of 320** (1.67x, 3.3x on bytes, 10% -> 17% useful), bounding the gather at 0.653 -> 1.09 elements/cycle and moving the whole of the cost into the scatter-back path; §15.94 then takes the MMU item with a witness rather than an opinion - `make soc-satp` runs the same stream with `satp` = Sv39 and no page table and the DUT **ignores it**: 855 cycles in Sv39, 32 vector read bursts, 0 faults, array correct (withdrawn by §15.100, replaced by §15.102) - and inventories the path (`sxrv_l2tlb` is instantiated only in a unit testbench, no LSU has a translation port, entries are tag+PPN with no ASID or permissions) before listing the four gaps a fix adds and why the first is an overlay patch; §15.95 then answers the chaining question with a controlled pair - `soc_chain` (8 dependent adds a strip) against `soc_indep` (the same 8 adds into 8 registers): **673 vs 716 cycles a strip, so the dependency costs 6.4%**, operators do overlap element-wise, and the whole of the cost appears as **192 VRF bank-denial cycles** the independent twin does not have, against a 512-cycle datapath floor both reach 71-76% of; §15.96 then fits the add strip from two points (8 and 16 adds: `T = 97 + 72K`) and finds the marginal cost per operation (72) equals its dispatch-to-completion latency (72.5), i.e. the lane is **op-serial** - and corrects §15.95's 24% to **10.5%** by charging the strip's fixed 97 cycles to the strip and not to the operation; §15.97 then localises the 8 cycles with two sim-only VFU counters - `drain = 0` on every kernel, so there is no tail to overlap, and a walk of **71.0 cycles for 64 elements** with the 7 surplus cycles at the operation's *head* (operands fetched only once the operation is accepted), which is what the four-to-eight-entry operand queue has to fill; §15.98 then measures the head at **1.25 cycles** and the loss as 180 cycles of `wait_rd` (5.6 an operation) scattered through the walk with `blocked = 0`, so the queue is a **read-ahead pipeline** in the operand path - issue element *i+d*'s read while *i* launches - worth 8.3% on `indep` and 15% on the chain, and a first version of the counters that reported `go = 0` is recorded too; §15.99 then splits those cycles by whether a request was outstanding - on `indep` **172 of 180 had nothing asked at all** and only 8 were a late read, while the chain has 200 genuine late reads - so the operand queue is justified by the chain and not by the independent kernel, and the section names the one-bit probe that would settle the `noreq` hole; §15.100 withdraws the `soc-satp` witness, which wrote `satp` and stayed in M-mode where `MPRV = 0` makes a physical access legal, and with it the corollary that vector memory should be refused whenever `satp.MODE != Bare` - the decision belongs on effective privilege and `MPRV`, not on the CSR; §15.101 answers §15.99's open question with a probe - `stray = 0` in six kernels, so there is **no request-scheduling hole**, and the 172 `noreq` cycles are 32 first-element reads plus 140 of result tail, exactly the results owed when the walk ends when the write port never refuses - which closes the operation budget at 64.00 + 1.00 + 4.375 + 0.25 + 1.375 = **71.00 cycles** for `indep`, makes the read-ahead queue worth 0.36% there, and promotes a second operation context (start the next walk while results drain) to the lane's largest recoverable term; §15.102 closes the MMU question with `make soc-smode`, an S-mode Sv39 image whose page table maps the text and the flag page but not the arrays - the scalar controls take **causes 13 and 15** while the vector path reads and writes the same unmapped pages and produces the correct 1 024-element array, which is the violation §15.94 could only infer; §15.103 separates the three quantities the phrase "over-fetch" had been covering - requested bytes, beat slots and DRAM bytes - and re-reads §15.87/§15.93 against them, so the gather's 8x is 1 024 beat slots for 8 KiB requested, the coalescer's 1.67x is on beat slots, and every DRAM figure in this report is withdrawn rather than converted; §15.104 turns the second load context into a measured design item with `make soc-lat` - a load exposes exactly 8.00 cycles per cycle of latency, the ready-load queue is 4.0/3.0/5.0 latencies plus a constant base, so a second context is bounded at 4 x latency (18.6% at 250, 14.7% at 110, 8.3% at 28) while a load waits behind a store for 0 cycles on stream/dual and a flat 88 on pipe; §15.105 then sets the translation contract the review's P0 asks for - CVA6 as the authority, one extended `sxrv_l2tlb`, one walker, HBLSU per page and HOLSU queued - with the six missing lookup fields, the permission table, the A/D policy that matches the core, and four stages whose last two flip `soc-smode` from pass to fail and back; §15.106 lands stage A - `sxrv_l2tlb` with ASID, permissions, page size, A/D and a 13/15 cause, Svade per the 2024 spec, selective `SFENCE.VMA`, fully associative because a 4 KiB set index cannot serve a 2 MiB leaf, and 55 checks in its bench against 43 |
| `soc/` | The SoC target: `sxrv_c64a6`, an RV64GC AXI4 profile with `CvxifEn = 1` (`config/target/` is where CVA6's own filelist looks for a target), the target's Verilator waivers, and nothing else. Installed into the CVA6 tree by `scripts/install_soc_target.py`. |
| `scripts/` | `check_area.py`, `check_anchors.py`, `apply_overlay.py`, `check_drivers.py`, `install_soc_target.py`, `build_soc_prog.sh`, the Spike golden runners. |
| `ppa/` | Measured area, timing and FPGA fit: two container images (IIC-OSIC-TOOLS, OpenXC7), the ASIC/FPGA/core flows, and the committed results. See [`ppa/README.md`](ppa/README.md). |
| `regression/` | Runs against the *dependencies*: the pinned CVA6 commit, the open toolchains, the PDKs. Nine stages from `env` to `sim-run`, results in `regression/results/`. See [`regression/README.md`](regression/README.md) and [`reports/12`](reports/12-cva6-regression.md). |
| `generator/` | The analyzer and config generator: vendored quantitative model (`engine/`), `DesignPoint`, six studies, emitters, drift check. See [`generator/README.md`](generator/README.md). |
| `deps/` | Pinned upstream submodules and [`deps/README.md`](deps/README.md): `cva6` in use, the rest read-only references for the SFU, the FP divider, the Zvt matrix extension and the multi-core cluster. |
| `.gitmodules` | Submodule definitions for `deps/`. |

## Baseline at a glance

| Dimension | Baseline |
| --- | --- |
| ISA | RVV 1.0 (VLEN-agnostic, SEW up to 64) + `vrec`, `vscan`, `vexpand`, `vbrev`, each CSR-gated with a software fallback |
| Vector unit | 8 lane × 4 cores default; 32-lane single core kept as the long-vector option; hierarchical interconnect above 8 lanes |
| Register file | 32 architectural × 2 KB = 64 KB per core (LMUL=8 gives four 16 KB "large vectors"); background register window is a P3 option |
| Issue | CVA6-class in-order core, 1 issue + 2 vector issue ports, 16-entry vector instruction queue, 8-entry chaining window |
| Data movement | HBLSU (unit stride, wide) / HOLSU (stride + indexed, deep) split by access pattern; 16 elements/cycle address generation, 32 elements/cycle data |
| Memory | GDDR7-32000 × 4–12 as the bandwidth tier, DDR5 as the capacity tier, HBM only as a C-tier variant; 4 MB SPM, 16 MB shared LLC |
| Write policy | private tier write-through and bypassable; shared LLC write-back |
| Physical | 1.6 GHz at 16/14 nm; 4-core × 8-lane baseline ≈ 89.6 mm² / 60.3 W before the Prefill increment |
| Verification gates | P3 exit: scalar time share f_s ≤ 3% (vector operation ratio ≥ 97%), not the older "≥ 90%" |

Exact numbers, their provenance and their confidence labels live in
[`reports/00-baseline.md`](reports/00-baseline.md). If a number in a chapter disagrees with
that file, the baseline file wins.

## Reading paths

- **Ten minutes.** `reports/00-baseline.md` — parameters, six design decisions, four open
  questions.
- **Architect.** `reports/01-lineage-and-isa.md` → `reports/02-microarchitecture.md` →
  `reports/03-memory-isolation-and-scalar-core.md`.
- **Quantitative.** `reports/05-generator-and-node-sweep.md` →
  `reports/06-memory-pareto-and-multidie.md`.
- **Physical / sceptical.** `reports/07-pdk-calibration.md` — the seven open PDKs, the
  eight-chip SX-4 teardown, and why the routing coefficient moved from 4.4 to 2.00–2.27.

## Getting the dependency, running the checks

```bash
git submodule update --init --recursive   # CVA6, needed by the anchor check
make check                                # lint + sim + area + anchors
```

`make check` runs Verilator lint over every SX-RV module (14 modules, zero warnings),
executes the eight directed testbenches the fast path covers - 612 checks: 1i-2p coverage, queue depth, rename,
RAW, `fence.v`, `dma.wait`, kill, TLB merge and priority, store-buffer gate, macro-fusion,
32-element lane sweeps with integer and FP64 arithmetic at one element per cycle, a packed FP32
sweep that retires two correctly rounded binary32 results per lane-cycle, byte-exact
load/store at 4, 28 and
110 cycles of injected latency - including masked and both tail policies - and eight whole programs
through the real AXI path on both a 4-lane and an 8-lane core, the mask register's packed layout bit
by bit at both element widths, an address channel held low for two cycles in five with the address
payload watched on every transfer, a load killed mid-transfer that must retire without touching a single
granule, a store whose commit grant is withheld and therefore writes nothing, a masked load under
mask-undisturbed (vma = 0) whose cleared elements must keep the destination's old value, and a vector
instruction under vill that must trap with its own instruction word in tval, a redirect landing while
the vector unit is sweeping - runs the register file at 64, 32 and 16 bit elements (six more
checks, and the only ones that can tell a width-parameterised address map from a 64-bit one),
runs the differential driver, seventeen checks whose last one
compares all 300 elements of a toolchain-built STREAM triad against Spike, and verifies the
area budget (CVA6 1 039 kGE against a 1 050 kGE
red line, SX-RV 552 kGE integration + 1 188 kGE execution at four lanes, the integration
figure measured rather than guessed since report 15 §15.48, and the execution figure still a
model - except its element-readiness frontier, which the PPA flow synthesises at 45.2 kGE per lane
against a 46 kGE whole-lane-datapath row: 0.98 - and then at 26.8 kGE once it tracks only the
registers a producer is actually writing and takes two dispatches a cycle, 0.705 kGE per tracked
register before that change,
which is the one row where the target 192-register machine is priced and does not fit (§15.62,
§15.63), and the unit-stride memory unit at 183.7 kGE against a 47 kGE row
- 3.91, 71% of it flip-flops, with a depth sweep of that unit's write-beat buffer costing it at
19.5 kGE per beat - which puts the measured execution side at 1 247.9 kGE against P3's
1 200 kGE ceiling, §15.57 and §15.61) and confirms that
all six CVA6 integration anchors still exist exactly once and that all four overlay patches
still apply to the pinned commit. `make sim-fpu` repeats the FP macro-cell, lane and core
testbenches against the correctly rounded cvfpu FMA, and `make sim-shim` compiles the shim with
CVA6's real packed CV-X-IF typedefs and runs 63 checks through the sequencer; both need
`make deps-fpu` once, because cvfpu is a submodule of the CVA6 submodule. `make soc-sim` is the
other kind of test: it needs the prepared CVA6 tree (`make regress-cva6-prepare`), builds the whole
SoC with Verilator for about five minutes, and runs one program on it. That program is the milestone -
CVA6 fetches, decodes and issues standard RVV, the sequencer inside it renames and dispatches, the
lanes and the HBLSU execute, and the testbench checks the result arrays the vector unit stored.

CVA6 is the scalar-core base (6-stage in-order, CV-X-IF decoupled vector interface). It is
never modified in place: `overlay/anchors.json` maps the six points where the overlay
attaches, and `scripts/check_anchors.py` fails when a submodule bump moves one.

## Conventions used throughout

- **Area** in kGE = two-input NAND-equivalent gates, or in mm² at a named node; the
  conversion is `1 mm² ≈ 2430 kGE` at 16/14 nm and is recomputed per node.
- **B/FLOP** is *bytes of effective off-chip bandwidth per FLOP of peak*; the design floor
  is 0.5, the design target 1.6–2.1.
- **Confidence labels**: `measured` (silicon or a real PDK), `published` (vendor or paper
  figure), `interpolated` (log-log between anchors), `extrapolated` (explicit formula
  outside the anchor range), `assumed` (no public data — trend only, never for a quote).
- **Numbers carry provenance.** A figure without a source is a bug; open an issue rather
  than rounding it.

## Roadmap gates

| Phase | Content | Exit criterion |
| --- | --- | --- |
| P0 | Spike functional model + custom opcode plugin | Semantics frozen, RVV compliance green |
| P1 | CVA6 + 4-lane VLEN=1024 unit, Verilator then FPGA — **RTL main line closed**; the CVA6 overlay elaborates *and runs*: `make soc-sim` executes a toolchain-built RV64GCV program end to end (reports/15 §15.38) | 250 MHz; STREAM, DAXPY, FFT correct; ≥ 1.5 GF |
| P2 | Masks, compress/expand, gather/scatter, recurrence, bit reversal; SPM + DDR; LLVM intrinsics | All 14 Livermore kernels run |
| P3 | 16–32 lane 16 nm implementation; CP/AP SoC | PPA report; f_s ≤ 3% |
| P4 | 4-core cluster and CXL card form factor | HPL/HPCG perf-per-watt benchmark |

## Known gaps in this tree

- The `sxrv` Python model is now vendored in `generator/engine/` and wrapped by the
  analyzer in `generator/sxrvgen/`; its gaps are inherited, not fixed — no PCIe PHY, a
  3.5× unexplained VE10 per-core area, and one full-channel DRAM energy anchor. See
  [`generator/engine/PROVENANCE.md`](generator/engine/PROVENANCE.md) and `reports/10`.
- The CVA6 overlay is **written but not elaborated**: the shim and the six anchor changes
  are frozen, the full `cva6_top` elaboration is a P1 exit criterion
  (see `reports/09`). The area figures are pre-layout estimates.
- The modular opcode map in `rtl/sxrv/sxrv_pkg.sv` is provisional v0, one file to change
  before freeze.
- The lane is **no longer tail-agnostic** and no longer spends one read per operand: Phase 2's
  collector and four read ports brought it to 0.56 cycles per element of the vector at four
  lanes, against a target of 32 elements per cycle per core. A short `vl` still pays a full
  lane slice because the tail is copied — 40 elements cost the same 72 cycles as 128 — which is
  what tail-undisturbed means at lane granularity. See `reports/13` and `reports/14`.
- Figure assets referenced by the source revision are not in the tree; see
  [`reports/figures/README.md`](reports/figures/README.md).
- PCIe PHY/controller modelling is explicitly out of scope for this revision.
