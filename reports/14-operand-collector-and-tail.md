# 14 — Phase 2: the operand collector, the tail merge, and what four read ports cost

> **Scope.** Report `13` closed the Phase 1 main line with one honest performance caveat: the
> lane spent one register read per operand, 1.31 cycles per element of the vector at four
> lanes, and elements at or past `vl` were undefined. This report removes both. It gives the
> collector's arbitration argument, the bank hash that makes the common case conflict-free,
> the tail-merge contract that is now enforced by a test instead of excused, the measured
> element rate before and after, the ten defects the rewrite found (two of them in the
> measurement itself), and the area the extra read ports cost. It also records the shim
> simulation that closes "the CV-X-IF overlay is in no compile". Section 14.11 adds the
> indexed path: the gather/scatter unit, the page-tagged walk that merges by construction, the
> AXI master it now shares with the unit-stride unit, and the eight things building it proved
> the reports had wrong.

## 14.1 The measurement that defined the work

Phase 1's two numbers were 168 cycles for a 40-element `vadd` and 168 cycles for a
128-element one — equal because the critical lane runs 32 elements either way, at about five
cycles each. The five cycles were not a scheduling choice: they were three operand reads, one
per cycle, because the register file had one read port, and the bank hash was
`bank = word_index mod 8` where `word_index = reg*16 + elem/2`. With 16 words per register and
8 banks the register term vanishes modulo 8, so **every operand of an element landed in the
same bank**. Three operands, three cycles of dead time, and a fourth for the accumulator.

So the work was two changes that only make sense together:

1. **A bank hash with a register term.** `bank = (reg + elem/EPW) mod BANKS`, with
   `word_in_bank = (reg*EWORDS + elem/EPW)/BANKS`. It is still an exact bijection onto
   (bank, word-in-bank) — `EWORDS/BANKS` is an integer, so the two are independent — but three
   registers that differ modulo `BANKS` now read three different banks in one cycle.
2. **Four read ports, one write port per bank, per-bank arbitration.** Three for the datapath
   (`vs1`, `vs2` and vd's old mapping) and one for the store drain. The banks stay physically
   1R1W; what grows is the read decoders and the output muxing, which is the honest way to say
   "more ports cost area" without pretending the storage got faster.

The hash alone would not have been enough, and that is the interesting part: **a hash cannot
guarantee conflict-freedom, so the lane has to survive a conflict correctly rather than assume
it away.** v0 and v8 differ by 8 and alias at 8 banks; so do v1 and v9. Any fixed-priority
arbiter would then deny one operand forever and deadlock the lane — which is exactly what the
first version of this rewrite did, and what the aliasing test in `tb_sxrv_lane` was written to
catch.

## 14.2 The collector, and why it cannot livelock

The collector asks for only what it does not already hold:

```
req[p]     = collect & ~opv[p] & ~rd_valid[p]     // ask for what is missing
opv_now    = opv | (rd_valid & req_q)             // captured now, or arriving now
all_here   = collect & (&opv_now)
```

Three properties follow, and each one is a defect the first draft had:

* **A denied operand retries alone.** When two ports want the same bank, one is granted and the
  other is denied; next cycle the granted one is neither requested (`opv` is set) nor
  re-requested, so the denied one requests **alone** and always wins. No reachable state
  livelocks, which a fixed-priority arbiter without capture cannot say.
* **The capture is qualified by the request that produced it (`req_q`), not by this cycle's
  request.** Qualifying it by the current request drops the operands that arrived while the
  missing one retried, and the collector then waits forever for data it already received. That
  was defect 2 of this rewrite and it looked exactly like a bank-conflict deadlock.
* **The next element is requested in the cycle the current one completes.** Without it the
  element rate halves even with the banks perfectly free — 64 cycles instead of 33 for a
  32-element add — because the request for E+1 waits until E has retired.

When the hash works, all three operands arrive together and the element is computed and written
in the cycle the data lands: one element per cycle. `perf_stall_o` counts the cycles lost to the
rare case, so "the hash usually works" is a measurement.

## 14.3 The tail merge, now a contract instead of an excuse

`vta = 0` requires elements at or past `vl` to keep their previous value. Phase 1 wrote whole
32-element slices into a freshly renamed register and had to declare the tail undefined; the
core testbench deliberately did not look at it, which report `13` argued was the right call.

With vd's old mapping read every cycle anyway — it is the FMA addend — the merge costs one
multiplexer: an element whose index is `>= vl` writes the accumulator instead of the result. A
lane whose whole slice is past `vl` degenerates into a copy, and `vta = 1` (vtype bit 6) skips
that copy and leaves the tail undefined, as the architecture permits.

The consequences are visible in the test suite and worth stating plainly:

* The core testbench's `T4` now asserts the tail is preserved (`vta=0 kept the tail of the
  destination`) *and* that exactly 40 of 128 elements were computed. Both checks exist because
  the design now claims both properties.
* A 40-element operation walks 32 elements in every lane, because the lanes past `vl` are
  copying. It therefore costs the same as a 128-element one — 72 cycles in the core testbench,
  for both. That is not a regression, it is what tail-undisturbed means at block-interleaved
  lane granularity, and `vta = 1` is the escape hatch a compiler has when it can promise the
  tail is dead.
* `perf_elem_o` and `perf_compute_o` are now separate counters. Reporting one number for
  "elements processed" would have hidden the copy work, and the first draft of `T4` would have
  passed for the wrong reason.

## 14.4 Measured

`make sim`, 207 checks in six testbenches, plus `make sim-shim` at 59, all green on this host:

| Testbench | Before | Now | What moved |
| --- | --- | --- | --- |
| `tb_sxrv_sequencer` | 34 | 34 | unchanged |
| `tb_sxrv_periph` | 22 | 22 | unchanged |
| `tb_sxrv_lane` | 19 | **28** | element rate, bank aliasing, tail merge, `vta=1`, flush |
| `tb_sxrv_hblsu` | 56 | 56 | unchanged |
| `tb_sxrv_holsu` | — | **50** | new unit: gather, scatter, vTLB, walk merge, fault, flush |
| `tb_sxrv_core` | 15 | **17** | the tail check restored, plus a 128-element permuted gather (§14.11) |
| `tb_sxrv_shim` | — | **59** | the CV-X-IF shim against CVA6's own typedefs (§14.6) |

Element rate, measured, not derived:

| Operation | Cycles | Per element of the vector | Notes |
| --- | --- | --- | --- |
| 32-element `vadd`, lane level | **33** | 1.03 | conflict-free registers, zero stalls counted |
| 32-element `vadd`, aliased operands (v1 + v9) | 65 | 2.03 | one stall per element, answer still correct |
| 128-element `vadd`, core level | **72** | **0.56** | was 168 cycles / 1.31 per element |
| 40-element `vadd`, core level | 72 | 1.80 | lane-bound: every lane walks 32 elements to merge the tail |

Two readings. The first is the headline: **0.56 cycles per element of the vector at four
lanes, 2.3× better than Phase 1**, and the remaining gap to one element per cycle per lane is
the lane count, not the collector. The second is the honest bound: an operation whose `vl` is
small still pays a full lane slice, so the collector fixed the *rate* and left the *startup and
granularity* costs where they were. A compiler that wants short vectors cheap needs `vta = 1`,
a narrower `ELEMS`, or both; this report does not pretend otherwise.

## 14.5 What the drain port cost, and what it bought

The store drain used to steal the datapath's single read port, and the lane FSM had to hold a
read state when it did. It now has its own port **and the highest bank priority**, because its
interface is "request now, data next cycle" with no retry: a denied drain would hang the
store's beat cadence, which is what the first version of the interleaved test found. The cost
landed where it belongs — the datapath is the one that retries — and the test that used to
check "the lane holds when the drain steals a cycle" now checks that a drain running
concurrently with a 32-element add corrupts neither side and loses no element.

## 14.6 The shim is in a compile now

Report `13` listed "`sxrv_cvxif_shim.sv` appears in no compile" as an open P1 item. It is
closed, in two steps that are worth separating:

* **Elaboration.** Patch `0004` instantiates the shim in `core/cva6.sv` at the B1 anchor and
  re-wires the pipeline's `cvxif_resp_i` through it, all inside `` `ifdef SXRV_CVXIF ``. The
  patched tree elaborates with slang on `cv32a60x` with the define on (0 errors, 32 warnings of
  which 20 are the new `cva6` ports being unconnected in that context) and off (0 errors, 12
  warnings, and the preprocessed `cva6.sv`, `id_stage.sv`, `commit_stage.sv` byte-identical to
  upstream).
* **Simulation against the real typedefs.** `verif/tb_sxrv_shim.sv` compiles nine CVA6 packages
  — the same call `cva6_example_obi` makes, including
  `CVA6Cfg = build_config_pkg::build_config(cva6_config_pkg::cva6_cfg)` — together with the
  shim, the sequencer, the RAT, the VIQ and two `sxrv_fu_null` instances, and drives the packed
  `cvxif_req_t` exactly as CVA6 does. 59 checks cover acceptance and queueing, dispatch and
  issue-as-commit, rejection, the `vl`/`vtype` sideband, the fault channel, scalar writeback,
  flush, `commit_kill` and a same-cycle dual dispatch.

The id round-trip is the one thing that came out of it as a *finding* rather than a fix: CVA6
derives `X_ID_WIDTH` from `NrScoreboardEntries`, and `cv32a60x` has four entries, so `id_t` is
**2 bits** against `sxrv_pkg::ID_W = 8`. An id round-trips (the shim truncates in and
zero-extends out), but only four transactions are distinguishable while the VIQ holds sixteen —
and issue-as-commit makes that worse, not better, because more transactions are in flight at
once. Either the scoreboard grows or the sequencer keys completions on its own tag. It is
recorded in `overlay/anchors.json` as an open item, and it is the kind of thing that only shows
up when the two typedef worlds finally meet in one compile.

## 14.7 Area: what the ports cost

| Block | kGE each | Count | Was | What changed |
| --- | --- | --- | --- | --- |
| `vrf_per_lane` | **196** | 4 | 118 | storage unchanged (118 kGE); three extra read decoders and output muxes per bank, ~26 kGE each |
| everything else | unchanged | — | — | the lane's own logic grew by less than the ledger's resolution |

Execution total at four lanes: **1 104 kGE**, up from 792. The ceiling in
`scripts/check_area.py` moved from 1 000 to 1 200 kGE, and the reason is written in the script
rather than left to a commit message: 312 kGE bought a 2.3× element rate. An 8-lane cluster is
now over 2 000 kGE, which is twice what a budget revision would want to absorb — the 8-lane
question is therefore an economic one, not a parameter flip, and that has been true since
report `13` said it first.

## 14.8 The defects this rewrite found

Ten, in the order they appeared. The last two are in the *measurement*, which is why the
numbers above can be trusted.

1. **The bank hash ignored the register.** Not a bug in new code — the Phase 1 layout, which
   made every operand of an element collide by construction. Fixing it is what turned three
   reads into one.
2. **A gate on `rd_busy_q` instead of on "the data stage will be free".** The file read an
   element whose data could not be accepted, and the element sitting in the data stage was
   silently overwritten: 31 of 32 elements arrived, no error, no fault. This is the worst class
   of bug in a vector unit, because the symptom is a wrong number in a register, not a hang.
3. **The FP macro-cell was fed from the capture registers instead of the live operands.** The
   cell samples on the accept edge, so every result was shifted by one element: element 0
   computed `0+0`, element 1 computed element 0's value. The fused checks failed for an
   off-by-one in *which* element was being computed, which is much harder to see than a wrong
   value.
4. **A fixed-priority read arbiter deadlocks on aliased banks.** With no capture, the denied
   port is denied forever. The aliasing test exists because of this.
5. **The capture was qualified by the current request instead of the previous one.** Same
   symptom as 4 (nothing progresses), different cause (the data is dropped, not the request).
6. **No request for the next element in the completion cycle.** Correct, and half speed: 64
   cycles instead of 33 with the banks perfectly free.
7. **The drain port could be denied.** Its interface has no retry, so the store's beat cadence
   hung. Fixed by giving it the highest bank priority; the cost moves to the datapath, where a
   retry exists.
8. **A sticky `perf_dispatch_o` incremented by two nonblocking assignments.** The second
   assignment wins, so a cycle with two dispatches counted once — a systematic undercount of
   exactly the event the 1i-2p argument is about. Found by the shim testbench, which pinned the
   buggy value with a labelled check; fixing the RTL flipped that check to the true value.
9. **Measuring "cycles per element" around the store as well as the compute.** The first `T4`
   figure (22 cycles/element) was mostly the drain. Fixed by bracketing the operation alone.
10. **Comparing 40-element and 128-element figures without asking why they were equal.** They
    are equal because the critical lane runs 32 elements in both cases, and that fact is the
    most useful thing in §14.4 — but only after the second figure was added and the coincidence
    was explained rather than dismissed.

## 14.11 The indexed path: one element, one transaction, one walk per page

The unit-stride unit spends its state on bytes — 64 B beats, a burst buffer, no per-element
bookkeeping. An indexed access is the opposite shape: one address per element, eight useful
bytes per transaction, an unrelated page per element, and a round-trip *latency* rather than a
bandwidth in the way. `sxrv_holsu` is therefore its own unit, not a mode of `sxrv_hblsu`, and
the split is by access pattern rather than by direction — decision 2 of report `00`, the
argument of report `03` chapter 6, and the MMU consequence in report `09` section 3.

What it is: `ARLEN = 0`, `AXSIZE = 3`, `INCR` — one AXI4 transaction per element — with the
payload on the byte lanes AXI4 selects for the element's address: `WSTRB = 8'hFF << (8*A[5:3])`
on the write path and the same lane read back on the gather path. Per lane, `OUTSTANDING = 4`
credits: one
element in the address stage, one in the gather beat buffer, up to four in the gather counter
or the scatter write queue. Sixteen per unit at four lanes.

The vTLB is where the architecture is, not the storage. A 256-element unit-stride access spans
2 KiB and validates with two lookups; 256 gathered elements can touch 256 pages. A deeper L2
TLB does not fix that, so the unit keeps a 16-entry fully associative L1 vTLB over 4 KiB pages
(one lookup port per lane, round-robin victim) and allows **exactly one walk outstanding, tagged
with the page being walked**. Every lane whose miss is on that page is served by the fill instead
of asking for a walk of its own: the retry *is* the merge, and no separate merge queue or
comparator array exists to get it. Measured at four lanes:

| Pattern | Page-table requests | What it proves |
| --- | --- | --- |
| 128 elements, one page | **1** | the first miss walks, the other 127 wait on it |
| 128 elements, eight pages | **8** | one walk per page, not per element |
| the same two patterns with the page tag removed (mutation) | **8 / 33** | the tag is the mechanism; without it the merge degrades to one walk per stalling cycle |

Permissions come from the `WALK_PERMS` parameter because the walker response carries none, so
a walk can never grant more than the parameter allows. `BYPASS = 1` is the default and the
Phase 2 configuration: every address is physical, and the vTLB, the walker and the permission
logic are not elaborated at all. Flush drops translations with the operation, the same contract
`sxrv_l2tlb` has, so an `sfence` can be built on one behaviour instead of two.

### The AXI master, shared rather than duplicated

The core has one AXI4 port. The first version of the integration tied the HOLSU's master off on
the argument that "a silent success on an unconnected bus is worse than a trap" — which was
true and useless: the unit accepted the dispatch and then waited for an `ARREADY` that could
never come, so a gather hung rather than trapping. **A tie-off is not a trap**, and a comment
that says it is, is worse than no comment.

The fix is the one the dispatch serialisation had already paid for. The two memory units are
serialised at dispatch, so at most one is live, so the core's master is a **mux, not an
arbiter**: `mem_sel_holsu = holsu_busy`, and ownership cannot change with beats in flight
because a unit is not ready again until it has consumed every response of its own operation.
The read and write data inputs fan out to both units, which costs nothing because the idle unit
never asserts a ready. 18 muxed outputs, one 1-bit select, no new state.

With that in place the gather is testable inside the core, and it is: `T9` builds a 128-entry
address list that is a permutation of a 1 KiB data region (`(i*37) mod 128`, 37 coprime with
128, so every slot is visited exactly once), gathers through it, stores the result and compares
against memory the testbench wrote. A unit that ignored the index and walked the list linearly
produces a different answer, so the check cannot pass by accident. Core checks: **16 → 17**.

### Eight things the unit proved the reports had wrong

1. **`sxrv_pkg` could not encode a scatter.** There was no `F6_VSCATTER` and no
   `OP_VSCATTER`; the direction was only expressible in the major opcode (gather at `0x57`,
   scatter at `0x27`). The unit therefore classified from the instruction word and only
   *cross-checked* `disp_req_i.op`, which was a workaround inside a unit that should have had
   an encoding. **Closed** by the v1 map (report `15` §15.3): a scatter is
   `vsuxei64.v` — `0x27`, `mop = 01` — and decodes to `OP_VSCATTER`, and `sxrv_is_mem`
   includes it so the in-order memory rule covers it.
2. **`op_e` was full.** Sixteen operations, `4'd0`–`4'd15`, all assigned, so adding
   `OP_VSCATTER` widened `op_e` to five bits (`5'd16`) together with `OP_VSETVL` (`5'd17`).
   Note what that did *not* need: `done_t` carries no op code at all (index, data, fault,
   tval, generation), so the completion protocol is untouched, and values `0`–`15` kept their
   numbers so that nothing already quoting an op number shifted. Every structure that does
   carry an op (`decoded_t`, `viq_entry_t`, `disp_req_t`) picks the wider enum up through
   `op_e` alone.
3. **Reports `03` and `04` claim 8–16 addresses per cycle.** The unit issues **one element per
   cycle per unit**, chosen from the lanes by arbitration. Eight per cycle is a Phase 3 target
   that needs eight AXI channels or a wider transaction, not a parameter.
4. **Reports `03` and `00` disagree about where constant-stride lives.** `00` puts stride in
   the HOLSU, `03` puts it in the HBLSU, and the RTL agrees with `03` (the HBLSU handles
   `OP_VLD`/`OP_VST` including stride). `00` is the one that is wrong.
5. **The L2-TLB port-2 adapter does not exist.** The unit drives `ptw_req_valid_o` /
   `ptw_req_vpn_o` and expects a pulse-plus-ack handshake; `sxrv_l2tlb` port 2 takes
   `{vpn, 12'b0}` with `is_2m = 0`. The glue is ~20 lines and it is not written, so `BYPASS = 0`
   cannot be turned on against the real TLB yet.
6. **The AXI narrow-transfer lane rotation was not implemented.** It is now, on both sides:
   the unit rotates from a function of the address, and `sxrv_axi_ram` decodes a strobe bit as
   an address inside the aligned bus window instead of an offset from the beat address. The
   lane the payload sits on is selected by `A[5:3]`, and the gather extracts the same lane. What
   is still unmodelled is a transfer that straddles two lanes, which an unaligned address would
   need; both sides refuse that case rather than approximate it.
7. **The outstanding depth is unverified, not verified.** `OUTSTANDING = 4` per lane is
   parameterised and reasoned about, but `sxrv_axi_ram` accepts one `AR` at a time, so the test
   never sees more than one transaction in flight. The depth is a design claim with a testbench
   that cannot refute it.
8. **The two memory units do not share a port-name convention** (`req_valid_i`/`req_ready_o`
   against `disp_valid_i`/`disp_ready_o`). Harmless today because the core instantiates both
   explicitly; a nuisance the moment a third memory unit appears.

Cost: **78 kGE**, logged in `rtl/area/area_budget.csv`, which takes the four-lane execution
total to 1 182 kGE against the 1 200 ceiling — the headroom is now 18 kGE, and the next unit
needs a decision rather than a parameter.

## 14.12 Reproducing it

```
make lint          # 13 modules, 0 warnings
make sim           # 207 checks: sequencer 34, peripherals 22, lane 28, HBLSU 56, HOLSU 50, core 17
make sim-shim      # 59 checks: the shim against CVA6's packed CV-X-IF typedefs (needs `make deps-fpu` once)
make sim-fpu       # FP macro-cell 36 + lane 28 + core 16 against the cvfpu FMA
make check         # lint + sim + area + anchors + overlay dry run + generated-header drift
```

The CVA6 patch set is four patches now, and the dry run is part of `make check`:

```
python3 scripts/apply_overlay.py --check
OK       0001-id-stage-opv-passthrough.patch          +71 -0 core/id_stage.sv
OK       0002-id-stage-vtype-cache.patch              +56 -0 core/id_stage.sv
OK       0003-commit-stage-issue-as-commit.patch      +61 -0 core/commit_stage.sv
OK       0004-cva6-shim-instantiation.patch          +160 -0 core/cva6.sv
PASS 4 patch(es) verified; deps/cva6 untouched
```

Elaborating the patched tree needs two nested submodules that `git archive` does not carry —
`core/cvfpu` and `core/cache_subsystem/hpdcache` — copied in at the SHAs the pinned commit
records, plus the three environment variables `CVA6_REPO_DIR`, `HPDCACHE_DIR` and `TARGET_CFG`.
Without them slang reports a missing command file whose path starts with a bare `/`, which reads
exactly like a broken patch; report `13` records that as a defect for this reason.

## 14.13 What is still open

* **The 20 flat ports patch `0004` adds to `cva6` are unconnected in every build so far.** Their
  unconnected-port warnings are the work list for the P1 exit criterion: attach the sequencer,
  a unit and a memory model, then boot software.
* **The id width** (§14.6): 2 bits against `ID_W = 8`.
* **Fault admission in `commit_stage`** (anchors B3, second half) still needs
  `fault_valid`/`fault_id`/`fault_tval` inputs; the shim side of that channel now exists and is
  proven.
* **The indexed path's remaining gaps** (§14.11): a scatter has no encoding (`op_e` needs a
  fifth bit), the L2-TLB port-2 adapter is not written, and `OUTSTANDING = 4` is a claim no test
  can refute with a one-deep RAM. The narrow-transfer lane rotation is no longer one of them:
  both sides implement the AXI4 rule and the testbench checks all eight lanes.
* **A scatter inside the core** is untestable for the same encoding reason: `T9` is a gather.
* **SPM, 2D DMA, the shared L2 TLB** are still Phase 2 items this report does not cover.
