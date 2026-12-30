# 09 — CVA6 at 1i-2p: the five integration boundaries, the RTL, and what is verified

*Chapter 18 of the study, and the first one that is about a tree of files rather than an
argument. It records what was built for the "single-issue scalar front end + two-port
decoupled vector issue" decision, what the hardware actually does when simulated, and what
still has to happen before the vector processor can attach.*

## 1. Status

| Item | State |
| --- | --- |
| SX-RV side RTL (rename, VIQ, sequencer, TLB, gate, frontend hooks) | written, lint-clean under `verilator -Wall`, 56 directed checks passing |
| CVA6 side | **unmodified.** Six integration anchors are mapped and machine-checked; no patch is applied to `deps/cva6` |
| Area budget | checked: CVA6 1 039 kGE against the 1 050 kGE red line, SX-RV 511 kGE against a 520 kGE plan |
| Vector processor | not started. The dispatch/completion interface is frozen in `sxrv_pkg` and stubbed in the testbench |
| CVA6 elaboration | **not done.** The overlay shim is written but never compiled inside CVA6, because a full CVA6 elaboration is a P1 task, not a documentation task |

The honest summary: everything on our side of the CV-X-IF boundary is executable and
tested; everything on CVA6's side of it is a reviewed, anchor-checked plan.

## 2. Why CVA6 stays single-issue

The decision was made on three independent numbers from `reports/03` and `reports/04`, and
none of them is a preference.

1. **Supply.** With `S+V = 7` per strip, a 32-lane core at `VL = 256` needs
   ρ = 7 × 32 / 256 = **0.88** instructions per cycle. One issue plus two vector issue
   ports covers it; a second scalar issue slot would raise the cost of the scalar core
   without changing ρ.
2. **Measured demand.** The cycle-accurate model saturates the main units at
   95.5–99.4% with `1i-2p` for `VL ≥ 32`, and a third port adds **0.0%**. The only
   starvation case is `VL = 16`, and it is fixed by unrolling plus post-increment
   (48.1% → 74.2%), not by issue width.
3. **Area.** Making the scalar core 2-wide touches the register file (2R1W → 4R2W), the
   wakeup network and the bypass tree. At 8 lanes the scalar side already costs 16.3% of
   compute area and 55% of the vector dynamic power with an in-order core; the red line for
   the whole integration is +135 kGE on a 904 kGE base.

So the split is: **CVA6 keeps `ISSUE_WIDTH = 1`, its 2R1W register file and its six-stage
trunk; the doubling lives downstream in the sequencer.**

## 3. The five boundaries

`overlay/anchors.json` is the machine-readable form of this table; `scripts/check_anchors.py`
fails if any anchor disappears from the submodule.

| ID | Boundary | CVA6 file and anchor | Change | Area |
| --- | --- | --- | --- | --- |
| B1 | Interface: one in, two out | `core/cva6.sv`, `.cvxif_req_o(cvxif_req_o),` | No edit. CV-X-IF already delivers one issue per cycle; the shim connects it to the sequencer | 0 |
| B2a | Instruction-queue hook for `addi+bne` | `core/frontend/frontend.sv`, `) i_instr_queue (` | Insert `sxrv_macrofusion` between queue output and the entry presented to `id_stage`, `ifdef`-guarded | 25 |
| B2b | Custom decode passthrough | `core/id_stage.sv`, `scoreboard_entry_t ... decoded_instruction;` | No ISA state added to CVA6: `vsetvli` is decoded on the SX-RV side, so the 4-entry shadow lives next to the sequencer, not in the CSR file | 0 |
| B3 | Commit gate and early release | `core/commit_stage.sv`, `assign pc_o = commit_instr_i[0].pc;` | Fault admission for vector memory operations; release the scoreboard slot of a non-writing CV-X-IF operation here instead of waiting for a result | 10 |
| B4a | Store-buffer drain gate | `core/load_store_unit.sv`, `.store_buffer_empty_i (store_buffer_empty),` | `sxrv_store_gate` in front of the vector port: drain at most 8 entries instead of a per-element CAM | 85 |
| B4b | Shared L2 TLB and PTW arbitration | `core/cva6_mmu/cva6_mmu.sv`, `assign new_ptw_req = ...` | `sxrv_l2tlb` between the shared-TLB/PTW request path and `cva6_ptw`: port 0 scalar, port 1 HBLSU head/tail, port 2 HOLSU merged misses. The existing PTW is reused, never duplicated | 0 |

Two boundaries deserve the reasoning written down.

**B2b is deliberately a non-change.** The instinct is to add vector CSRs to `csr_regfile`.
That would put RVV state in the scalar core's context-switch path, which is exactly the
RoCC failure mode described in `reports/01`. Instead `vsetvli` is an instruction the
sequencer decodes (opcode `0x57`, `funct3 = 111`), the four-entry shadow caches
`(vtype, AVL) → vl`, and the sideband rides to the sequencer with the next vector
instruction. CVA6 keeps a scalar context; the vector context belongs to us.

**B4b is where a per-element TLB would die.** A 256 × 64-bit unit-stride access spans 2 KB:
at most two 4 KB pages, and essentially never a 2 MB page boundary. Two lookups — head and
tail — validate the whole instruction, so the wide path never needs a port per element.
Gather has no such luck, which is why HOLSU gets its own small vTLB and merges same-page
misses into a single walk.

## 4. The CV-X-IF contract as implemented

CVA6's coprocessor interface carries four transactions: issue, register, commit, result.
The shim (`overlay/sxrv_cvxif_shim.sv`) assumes, and the integration must preserve:

- `X_ISSUE_REGISTER_SPLIT = 0` — the register transaction carries the same id as the issue
  transaction in the same cycle, so `rs1/rs2` are captured on accept. A split configuration
  would need a small operand buffer and is out of scope for v0.
- `X_NUM_RS = 2`, `X_DUALWRITE = 0` — two sources, one result word.
- `issue_ready` is **not** a function of decodability. An unknown encoding is *accepted*
  and rejected through `issue_resp.accept`, which CVA6 turns into an illegal instruction.
  A coprocessor that deasserts ready on an unknown opcode hangs the pipeline; that is a
  classic first-silicon bug and it is excluded by construction here.
- Ids are **2 bits** wide in our target configuration, not 8: CVA6 derives `X_ID_WIDTH`
  from `NrScoreboardEntries`, and `cv32a60x` has four, while `sxrv_pkg::ID_W` is 8. An id
  round-trips (the shim truncates in and zero-extends out) but only four transactions are
  distinguishable while the VIQ holds sixteen, which issue-as-commit makes worse rather than
  better. Either the scoreboard grows or the sequencer keys completions on its own tag;
  report `14` section 14.6 records the first compile in which the two typedef worlds met and
  this fell out. Ids are still allocated in issue order, which is what lets a kill be treated
  as "drop this id and everything younger".

Timing on the accept edge:

```
        cycle N                    cycle N+1
CVA6    issue_valid=1, id=k   ->  (waits for issue_ready)
seq     issue_ready=1, accept=1 -> entry written, RAT remapped, count++
```

A second instruction can arrive on the very next cycle; the queue, not the scalar core,
absorbs the burst. The testbench T10 holds `issue_valid` high for six consecutive cycles
with a changing payload and checks that every instruction is accepted.

## 5. Rename, queue and dispatch rules

`sxrv_rat`: 32 architectural → 192 physical, three read ports (`vs1`, `vs2`, `vd`) and one
allocate port. The free list is a 192-bit bitmap with a priority encoder; a single-incarnation
architectural map is enough because retire is in order. Flush rebuilds the free bitmap from
the committed map, so no physical register can leak.

`sxrv_viq`: 16 entries, in-order accept, out-of-order dispatch. Eligibility is the
conjunction of:

- not yet dispatched, not yet complete, inside the live window;
- no older uncompleted producer of `vs1` or `vs2` (RAW on architectural indices; WAW and WAR
  are handled by renaming);
- for a memory operation, no older memory operation still waiting to dispatch, so the LSU
  sees a program-ordered stream and may still complete out of order;
- no barrier ahead: `fence.v` blocks entry `i` while any entry with a smaller sequence
  number is live;
- for `dma.wait(tag)`, the corresponding bit of the 8-bit DMA completion bitmap.

Dispatch is two ports per cycle: the oldest eligible entry, then the oldest eligible entry
in a **different function unit**. A third port buys nothing, and same-unit double dispatch is
forbidden by construction. The dependency scan is O(DEPTH²) — 256 five-bit comparators —
which is the right trade at 16 entries against a wakeup CAM.

**Stale completions are dropped by incarnation tag, not by index.** Every slot carries a
4-bit generation; a unit echoes it with the completion. Without this, a flush followed by
slot reuse lets a late completion from the old instruction mark the new one done. The
first version of the testbench found exactly that, and the design was changed rather than
the test.

## 6. Commit, precise faults and kill

- **issue-as-commit.** A non-writing operation frees its scoreboard slot as soon as its
  unit completes; the vector side then advances independently of the scalar ROB. This is
  what keeps a 110-cycle GDDR7 load from wedging an 8-entry scoreboard.
- **Writing operations** (`dma.wait` with a destination, and future reductions) retire in
  order and present `result` with the original CV-X-IF id, so scalar writes stay
  program-ordered.
- **Precise faults** cannot ride the result channel — it has no trap encoding. The
  sequencer surfaces `fault_valid`/`fault_id`/`fault_tval` **in** the cycle the transaction
  retires — one pulse, concurrent with `commit_valid`, which is what the RTL does and what
  `tb_sxrv_core` checks — and the commit-stage gate (B3) raises the exception and kills the
  transaction in that cycle. A vector load is admitted only after the head/tail check returned
  `no_fault`, which is why the check has to happen at issue and not at completion. The gate
  is now implemented by overlay patch 0008 (`reports/21` §21.39): it also carries
  `fault_cause`/`retire_done` and holds a CVXIF entry at commit until retirement, so a
  younger scalar exception cannot overtake an older vector fault and vice versa.
- **Interrupt/trap ordering** is carried by overlay patch 0009 (`reports/21` §21.41):
  decoder-attached interrupts survive the vector passthrough, `sxrv_trap_o` and
  `sxrv_redirect_o` kill speculative VIQ entries on the trap/redirect edge, and trap
  acceptance is held while a CVXIF commit head still waits for its sequencer
  retirement/fault.  `soc-irq` verifies interrupt-before-fault, fault-before-interrupt,
  same-cycle VIQ kill of a completed speculative vector add, and older-vector survival
  across a mispredicted redirect.
- **Kill** is a conservative full flush: ids are allocated in issue order, so killing id
  `k` implies dropping `k` and everything younger. The price is paid only on traps and
  mispredicts; the alternative (per-entry id matching) buys little and complicates the
  free-list recovery.  Branch-mispredict flushes leave older VIQ entries intact; CVXIF
  cannot issue on issue port 1 and issue is suppressed in the resolution cycle, so no
  speculative vector entry can exist behind the branch.

## 7. MMU: three tiers, three ports, one page walk

`sxrv_l2tlb` is 64 entries, 4-way, LRU by round-robin per set, 2 MB pages hashed on
`vaddr[21+:]` so a large page does not collide with the 4 KB entries sharing its low bits.
One fill is outstanding at a time; every port that misses on the page under service is
merged onto that fill. That single rule is what keeps 16 gather elements per cycle from
generating 16 page walks.

Priority is scalar first — a precise trap must never queue behind a vector fill — then
HBLSU, then HOLSU. The testbench checks the ordering, the merge, and the hit path
independently (checks L1–L9).

## 8. Frontend increments

| Increment | What it does | Evidence |
| --- | --- | --- |
| `addi+bne` fusion | one micro-operation for "advance the induction variable and compare" | consumes one scalar issue slot per strip; no new architectural state |
| 4-entry `(vtype, AVL) → vl` shadow | `vsetvli` resolves in one cycle and rides the sideband | removes the CSR serialisation that stalls fetch in stock CVA6 |
| Post-increment base update | the scalar ALU is idle in the cycle a `vle.pi` issues, so it computes `rs1 + stride` in parallel | 4× unroll plus post-increment takes `VL = 16` from 48.1% to 74.2%, level with dual issue |

The third item is deliberately optional: it only pays where the compiler emits
post-increment accesses, which is a P2 code-generation decision.

## 9. Area budget

`rtl/area/area_budget.csv`, checked by `scripts/check_area.py`:

| Side | Block | kGE |
| --- | --- | --- |
| CVA6 | frontend fusion + vtype shadow | 25 |
| CVA6 | issue/scoreboard sideband | 15 |
| CVA6 | commit gate | 10 |
| CVA6 | MMU/LSU extension | 85 |
| **CVA6 total** | 904 base + 135 | **1 039** (limit 1 050) |
| SX-RV | rename file | 22 |
| SX-RV | 16-entry VIQ + dispatcher | 164 (measured, §15.48) |
| SX-RV | retire/commit/result | 12 |
| SX-RV | fence, dma.wait, CSR shadow | 14 |
| SX-RV | 64-entry shared L2 TLB + 3-way arbiter | 260 |
| SX-RV | 2D DMA descriptor queue (unfrozen) | 80 |
| **SX-RV total** | | **552** (plan 520) |

Eleven kGE of headroom on the red line is thin, and it is thin on purpose: it forces the
next feature to be justified rather than absorbed. All numbers are pre-layout estimates
labelled `extrapolated` except the DMA queue, which is `assumed` because its design is not
frozen, and the queue/dispatcher row, which is now `measured`: 163.6 kGE on sky130A against
the 123 the two estimates guessed, taking the integration total from 511 to 552 - inside the
525-572 band, but with no slack left. Section 15.48 records the measurement, the two
increments inside it (the transaction id +8.7, the 12-bit vl comparison -15.4) and the
reduction that should come next.

## 10. What the 56 checks do and do not prove

`make check` runs lint, two testbenches, the area check and the anchor check.

Covered by `tb_sxrv_sequencer` (34 checks): reset state and a 160-register free list; a
single operation's accept → dispatch → complete → retire path and the return of its physical
register; dual dispatch when two units are free; the queue filling to 16, asserting full and
deasserting `issue_ready`; flush restoring both the queue and the free list; RAW enforcing
a consumer's wait across a load's full latency; `fence.v` raising a barrier and blocking
younger entries until the older ones retire; `dma.wait` holding until its tag completes and
then producing a scalar result with the right id and destination; kill dropping the queue;
and a six-cycle back-to-back acceptance stream.

Covered by `tb_sxrv_periph` (22 checks): fusion of a real `addi`/`bne` pair and three
non-fusing near-misses; vtype cache fill/hit/miss on both keys and invalidation on flush;
the store gate draining before release and releasing immediately on an empty buffer; and
the TLB's cold miss, fill, hit without a second walk, port priority, and two-port merge
onto one walk.

**Not covered:** CVA6 elaboration, the real PTW handshake, cycle-level timing of the
commit gate inside the ROB, and any synthesis correlation for the area numbers. Those are
P1 exit criteria, listed below.

## 11. Running it

```bash
git submodule update --init --recursive   # CVA6, for the anchor check
make lint      # strict lint, every SX-RV module
make sim       # both testbenches, 56 checks
make area      # 1 039 / 1 050 kGE on the CVA6 side
make anchors   # six integration anchors still unique in deps/cva6
make check     # all four
```

Requires Verilator ≥ 5.020 (5.032 used here) and Python ≥ 3.10. No other dependency; the
RTL is plain SystemVerilog with no vendor primitives.

## 12. P1 exit criteria for the integration

1. **Elaborate the overlay.** Apply the six anchor changes in a branch of the submodule,
   elaborate `cva6_top` with the shim, and run the existing CVA6 regression. The area
   check will then be re-run against synthesis rather than estimates.
2. **Prove issue-as-commit does not break the ROB.** Add a scoreboard assertion that a
   released slot cannot be reused before its id is retired, and a directed test that mixes
   a long vector load with eight scalar instructions.
3. **Prove the fault gate is atomic.** Inject a page fault on the *second* page of a
   cross-page unit-stride load and confirm a single precise trap with the correct `tval`
   and no partial architectural effect.
4. **Attach the first vector unit.** A VFU stub with a real 8-lane FMA pipe and a VRF
   model, enough to run one `vadd.vv` end to end through the queue.
5. **Regenerate the area numbers** at the target node with a real synthesis run; the
   `extrapolated` labels in the CSV are placeholders for that.

## 13. File map

| Path | Contents |
| --- | --- |
| `rtl/sxrv/sxrv_pkg.sv` | parameters, provisional opcode map v0, decode, dispatch structures |
| `rtl/sxrv/sxrv_rat.sv` | 32 → 192 rename, free bitmap, flush recovery |
| `rtl/sxrv/sxrv_viq.sv` | 16-entry issue queue, dependency and barrier rules, two-port select |
| `rtl/sxrv/sxrv_sequencer.sv` | CV-X-IF coprocessor end, retire, result, fault surfacing |
| `rtl/sxrv/sxrv_l2tlb.sv` | shared TLB and three-way PTW arbitration |
| `rtl/sxrv/sxrv_store_gate.sv` | store-buffer drain gate |
| `rtl/sxrv/sxrv_macrofusion.sv` | `addi+bne` peephole |
| `rtl/sxrv/sxrv_vtype_cache.sv` | four-entry `(vtype, AVL)` shadow |
| `overlay/sxrv_cvxif_shim.sv` | CVA6-context shim, the only file that knows both type systems |
| `overlay/anchors.json` | the six anchors, machine-checked |
| `rtl/area/area_budget.csv` | the area table, checked against the red line |
| `verif/` | two directed testbenches and the FU stub |
