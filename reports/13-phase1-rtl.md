# 13 — Phase 1 RTL: what the first column of the integration table actually contains

> **Superseded in four places by [`14`](14-operand-collector-and-tail.md)**, and kept as the
> Phase 1 record. The operand collector and the tail merge (§13.2, §13.6, §13.8) landed in
> Phase 2: the lane is no longer tail-agnostic, the element rate is 0.56 rather than 1.31
> cycles per element of the vector, and the register file now has four read ports, which moved
> the `vrf_per_lane` area row from 118 to 196 kGE (§13.9). The CVA6 overlay also grew a fourth
> patch that puts the shim in a compile, so §13.8's "appears in no compile" is closed. The
> `HOLSU` slot also stopped being a null unit: §14.11 lands the indexed path and shares the
> core's single AXI4 master between the two memory units. Where a
> number below is superseded, report `14` states the current one and this report keeps the
> Phase 1 value for the thread.
>
> **Scope.** This report covers the Phase 1 RTL that now closes the main line end to end:
> the parameterised lane with a banked register file and both FP datapaths, the vector
> function unit, the unit-stride HBLSU with a 512-bit AXI4 master, the latency-injectable
> memory model, and the core that binds them to the sequencer. It gives the measured check
> counts and cycle numbers, the twelve defects that only building the thing could find, the
> corrections the patch work forced on the integration anchor map, the area row each new
> block adds to the ledger, and — at equal length — what Phase 1 does
> *not* do, because a bring-up milestone is defined as much by its holes as by its contents.

## 13.1 The rule that shaped the whole column

Phase 1 exists to prove the datapath, not to score. Two consequences follow, and almost
every decision below is one of them:

1. **Everything that touches data is real; everything that only needs to exist is a stub.**
   A lane, a register file, an FPU, an adder, an AXI master and a memory model that can be
   given 4, 28 or 110 cycles of latency are real. The MXU, SFU, HOLSU, DMA, PERM and one
   reserved unit are `sxrv_fu_null`: they accept a dispatch, complete with a precise fault,
   and exist so that the arbiter, the scoreboard and the enumeration have something to
   point at. Six of eight function-unit slots are therefore made of handshake, not logic.
2. **The functional contract is fixed now; the performance work is Phase 2.** One element
   per cycle per lane with one operand read per cycle is not a mistake to be excused, it is
   the point: it makes the register file a 1R1W banked array of the size the plan
   specifies, and it moves the whole throughput question into the operand collector, where
   it belongs and where it can be measured separately.

| Subsystem | Phase 1 RTL that exists | Phase 2/3 that is only an interface |
| --- | --- | --- |
| Scalar frontend (CVA6) | Overlay patches for OP-V passthrough, the 4-entry speculative `(vtype, vl)` shadow and commit-side issue-as-commit (see §13.8 and `overlay/`) | `addi`+`bne` fusion, `vle.pi` post-increment ALU update, shared L2 TLB with a 3-way PTW arbiter |
| Decoupled sequencer | 16-entry VIQ, RAT with a parameterised physical count (64 in simulation, 192 as specified), 1i-2p arbiter, dual-source chaining, early WAR release | multi-core coordination, power gating |
| Lane and VRF | `N_LANES` parameter (4 in simulation, 8 verified), 8 × 2 KB 128-bit 1R1W banks per lane, integer ALU, cvfpu FP64 FMA | FP8/MXFP packing, four low-precision SFU lanes, the operand collector |
| Memory (HBLSU) | Unit-stride load and store as two independent channels, 64 B/c aggregate, 512-bit AXI4, latency-injectable RAM model | HOLSU gather/scatter with a merged-PTW L1 vTLB, 2D tile DMA, 4 MB SPM, LLC XOR bank hash |
| Matrix and permutation | `FU_MXU` and `FU_PERM` enumerate and shake hands in the dispatcher and the scoreboard | 32×32×k MXU, swizzled accumulator, `vld/vst/vrgather.acc`, central permutation unit |

## 13.2 The lane: one operand per cycle, on purpose

`sxrv_lane` walks its slice of the vector at one element per five to six cycles. The
sequence is `R1` (read vs1), `R2` (read vs2), `R3` (read vd, and only for a
read-modify-write form), `R4` (capture vd), `EXEC`, then either `FPW` for the macro-cell or
straight to `WB`. Each read state holds if the store drain steals the port that cycle, and
the captured operand is qualified by the *datapath* grant rather than by the file's
read-valid — the latter is also high for a drain read, which cost a debug cycle to find.

The register file is the constraint, and the file is honest about it. Per lane: 8 banks of
1R1W 128-bit words, `REGS × ELEMS × 64` bits of storage, one synchronous read port, and two
write ports (lane writeback and HBLSU fill) that arbitrate *per bank* through dedicated
ready signals instead of adding a third physical port. When both writes hit the same bank,
one is stalled rather than duplicated. At the specification point (32 architectural
registers, 32 elements, 64-bit) the storage is 8 KB per lane — the `8 × 1 KB 128-bit 1R1W`
of the plan — and at the Phase 1 rename point of 64 physical registers it is 16 KB per lane,
laid out as 8 × 2 KB. Nothing in the file assumes either number.

The address map is what makes the pipeline work at all: a 128-bit word holds two elements,
so the word index of element `e` of register `r` is `r·(ELEMS/2) + e/2` and the bank is the
low bits of that index. A stride-1 sweep therefore walks the banks in order and never
conflicts with itself.

**Two FP datapaths, one FSM.** `sxrv_fp_macro` selects between `sxrv_fp_fma` (the real
cvfpu `fpnew_top`, when `SXRV_USE_CVFPU` is defined) and behavioural host-double arithmetic.
Both are pipelined and always-ready-to-accept, so the lane FSM is identical for the two and
there is no "works in the fast build only" failure mode. The behavioural path is what makes
`make sim` fast enough to run on every change; the cvfpu path is what makes a rounding
claim meaningful. `make sim-fpu` runs the FP macro-cell, the lane and the core
against the real unit, and refuses to start if `deps/cva6/core/cvfpu` is empty rather than
quietly testing the behavioural path under the FPU flag.

That guard matters because cvfpu is a submodule of a submodule: a top-level
`git submodule update --init` leaves `deps/cva6/core/cvfpu` empty, and the build then fails
with `Cannot find include file: 'common_cells/registers.svh'` unless
`-Ideps/cva6/core/cvfpu/src/common_cells/include` is passed — Verilator resolves `include`
against `-I` paths and the CWD, never against the directory of the including file. Both
facts are recorded in `rtl/sxrv/cvfpu_filelist.f`, which lists exactly the twelve files the
locked MERGED-FP64/32 ADDMUL configuration needs; DIVSQRT, NONCOMP, CONV and the PARALLEL
format-slice are disabled in the configuration, so Verilator prunes those generate branches
and the vendor trees are not listed at all.

## 13.3 The VFU and where an element count comes from

`sxrv_vfu` is a lane array plus a reducer for the element split. A dispatch carries `vl`
and `vtype`; the split gives lane *l* the elements `[l·ELEMS, min(vl, (l+1)·ELEMS))`, and a
lane with a zero count is not started at all — which is why `vl = 40` at four lanes starts
lane 0 with 32 elements and lane 1 with 8, and leaves lanes 2 and 3 idle. An instruction the
lane decoder cannot decode does not hang the unit: it completes with `fault = 1` and
`tval = instr`, which is the mechanism the reserved-unit test uses.

The fault channel is the one piece of the sequencer contract that Phase 1 exercises
end-to-end: `vmmacc.k32` reaches `sxrv_fu_null`, completes with a fault, and the fault
reaches the CV-X-IF result channel carrying the instruction word and the transaction id
(`T5` in the core testbench checks all three).

## 13.4 HBLSU: two channels, one outstanding operation, 64 B/c

`sxrv_hblsu` (747 lines) is a unit-stride loader and a unit-stride storer with independent
FSMs, sharing the dispatcher's single accept. Load: per-lane INCR bursts of `ARLEN = 3`
(4 beats), `AXISIZE = 6` (64 B), one `RID` per lane, so the returning beats are routed to
per-lane buffers and each beat is unpacked into 8 fills at one element per cycle. Store:
read the vector register through the lane's drain port — which steals the datapath's read
port and is why the lane arbiter gives the drain priority — and emit one beat per 8 elements
with exactly one cycle of latency.

Aggregate bandwidth is 64 B/c: 4 lanes × 8 B × 2 (load and store in parallel). That is the
Phase 1 number in the table, and it is 16× short of the 256 B/c per core that the plan's
GDDR7 configuration needs — deliberately: the 512-bit AXI4 master is already the width the
target needs, so the gap is in the lane count and the operand collector, not in the
interface.

The memory model, `sxrv_axi_ram`, is a counter-based slave: `LATENCY` is a parameter, and
the three settings the plan calls for (4, 28 and 110 cycles) are what the HBLSU testbench
sweeps. It exposes a byte-level testbench port rather than tasks, because Verilator resolves
hierarchical *signals* but not hierarchical task calls — a limitation, not a style choice.

## 13.5 The core: an FU-agnostic router

`sxrv_core` binds one sequencer to a dispatch-port array whose ports do not know which unit
they drive. `unit_valid[f]`/`unit_ready[f]` are OR-muxes over the ports, and
`disp_ready[p] = unit_ready[disp_req[p].fu]`, so adding a unit is a wiring change and never
a change to the arbiter. Units present: VFU, HBLSU, and six null units (MXU, SFU, HOLSU,
DMA, PERM, reserved). [Report `14` replaced the HOLSU null unit with the real thing and gave
it a share of the same AXI4 master; the other five are still null units.] AXI4 passes through untouched, which is what lets the testbench put
either a latency model or a real interconnect on the other side.

The core also exports the counters the report quotes: accept count, dispatch count,
same-cycle dual-dispatch count, elements written, VIQ occupancy, and a fence-stall flag.

## 13.6 What is measured, and what the numbers mean

Five testbenches, 146 checks, zero errors, on this host (Verilator 5.032, 2 threads):

| Testbench | Checks | What it covers |
| --- | --- | --- |
| `tb_sxrv_sequencer` | 34 | rename, VIQ ordering, RAW/memory ordering, barrier, `dma.wait`, flush and kill, 491 cycles |
| `tb_sxrv_periph` | 22 | the Phase-0 peripherals: L2 TLB, macro-fusion, vtype cache, store gate |
| `tb_sxrv_lane` | 19 | 32-element integer and FP64 sweeps, FMA, `elems` clamp, drain/datapath interleaving, flush |
| `tb_sxrv_hblsu` | 56 | byte-exact load and store at all three latencies, `vs1 ≠ vs2` store source, back-to-back operations |
| `tb_sxrv_core` | 15 | eight whole programs through the real AXI path, 4-lane and 8-lane cores |

`make sim-fpu` builds the real FMA and re-runs three testbenches against it:
`tb_sxrv_fp_fma` itself (36 directed checks plus 550 random operand triples compared against
a host-double reference, zero mismatches — the random set is what makes "correctly rounded"
a measurement rather than a hope), then the lane and the core with the same check counts as
above. The fused case differs from separately-rounded multiply-then-add, which is exactly
what a fused unit must do, so the two builds do not share expected values for FMA.

Two cycle numbers from `tb_sxrv_core` are worth stating precisely, because they are the
first honest performance figures this project has:

* **A 40-element `vadd` and a 128-element `vadd` both take 168 cycles.** That is not a
  measurement artefact. At four lanes, `vl = 40` gives lane 0 thirty-two elements and lane 1
  eight, so the critical lane still runs 32 elements at about five cycles each (one register
  read per operand, no collector). The operation is lane-bound, not width-bound.
* **136 elements per cycle would be the target; 0.76 elements per cycle is what the
  datapath does** (1.31 cycles per element of the vector at four lanes). The gap is one
  number: the operand collector. Until it exists, quoting a lane count as a throughput is
  dishonest, and this report does not.

The first figure also separates the fixed cost from the marginal one: 168 cycles includes
the dispatch and the retire path, so the element cost of ~5 cycles is an upper bound and
~0.3 cycles per element of the vector at four lanes is what the collector has to shrink.

## 13.7 Twelve defects, and what each one teaches

Ordered by the layer they lived in. Every one of them was found by running something, not by
reading.

1. **The operator lives in `funct6` and the format in `funct3`.** The first version of the
   private sub-map put the operator in `funct3` and kept `funct6` fixed, so the sequencer's
   `funct3` check dropped every ALU instruction: an FMA encoded with `funct3 = 0` was silently
   not accepted, the testbench's issue loop timed out, and the store that followed read the
   pre-FMA register. A test that reports a timeout as a failure is worth more than one that
   hangs. The repair at the time *inverted* the encoding (operator in `funct6`, `funct3` fixed
   at `111`) and justified it with two claims that are false: that `funct3` is `111` for every
   legal OP-V instruction, and that "bit 31 is always 1, so every legal `funct6` is ≥ `0x20`".
   Neither holds — `funct3` is the OP-V *format* (OPIVV/OPFVV/OPMVV/OPIVI/OPIVX/OPFVF/OPMVX),
   and `funct3 = 111` is the vector-configuration encoding, while standard `vadd` is
   `funct6 = 000000` with bit 31 clear. Report `15` §15.3 replaced the whole namespace: the
   standard RVV subset in its standard encodings, the configuration instructions retired as a
   no-op, and every SX operation moved to custom-0/custom-1.
2. **`issue_accept` must be gated by readiness.** Asserting accept because the instruction
   decoded drops instructions whenever the queue is full or a physical register cannot be
   allocated. Accept now equals `dec.valid && issue_ready`.
3. **Lanes must see the dispatch request on the start cycle.** The lane registers hold the
   *previous* operation, so reading `disp_req_i` combinationally on `start` is the whole
   contract; getting this wrong makes the first element of every operation use stale
   operands.
4. **The FMA accumulator is `pr_acc`, not `pr_dst`.** `pr_dst` is the freshly allocated
   destination; reading it yields garbage. This is the difference between renaming and
   read-modify-write, and it costs a `disp_req_t` field to express (`pr_acc` = vd's *old*
   mapping).
5. **The HBLSU store reads `pr_src2`.** RVV encodes the store's data register in the `vs2`
   field (`vse64.v vs3,(rs1)`), so the store's source is `pr_src2` and `pr_src1` is unused
   by the unit. The first version read `pr_src1` and stores drained register 0. The fix went
   in with a decoy: the testbench points `pr_src1` at a register filled with a `0xDEAD…`
   pattern, so every byte-exact store comparison is now also a `vs1` vs `vs2` regression
   (and restoring `pr_src1` in a scratch copy gives 88 failures, so the check bites).
6. **Renaming does not remove the RAW on a read-modify-write destination.** The VIQ's RAW
   rule compared producers against `vs1` and `vs2` only. An FMA therefore dispatched while
   the load that fills its accumulator was still in flight, and read whatever the physical
   register held: the symptom was `Z = X·Y + 0` on the *first elements of each lane*, with
   the count of wrong elements growing per lane because each lane started a little later.
   The entry now carries `reads_vd`, the sequencer sets it from the lane decode, and the
   queue treats vd's producer as a source. This is the single most interesting bug of the
   round: it is a class of hazard that renaming is often *said* to remove.
7. **A sticky flag with two drivers reads back as a race.** The fault monitor and the
   program both wrote `saw_fault`; Verilator resolved the initial-block write and the
   `always_ff` write differently in the same time step, so the check read 0 while the tval
   check right beside it read the correct value. Replaced with a counter plus a snapshot.
8. **`expect` is a SystemVerilog keyword.** A testbench variable called `expect` is a syntax
   error with a confusing message.
9. **The accumulator port was unconnected in the lane testbench.** `pr_acc_i` was missing
   from the instantiation, so the FMA tests computed `a·b + 0` and the "fused" checks failed
   for a reason that had nothing to do with the DUT. A testbench that does not drive a port
   the DUT reads is testing the DUT's floating-input behaviour.
10. **Verilator parses `// verilator` at the start of a comment as a meta-comment.** It
    expands to `/*verilator …*/` and produces a syntax error at the next token. Likewise a
    trailing backslash at the end of a `//` comment joins the next line. Both are invisible
    in a diff.
11. **`git apply`, run inside a subdirectory of a work tree, silently skips every path
    outside that directory and still exits 0.** The first overlay apply was a no-op that
    reported success. `apply_overlay.py` now lists every parent directory in
    `GIT_CEILING_DIRECTORIES` and re-checks each patch's target file after applying, so the
    failure cannot pass silently again. This is the most dangerous defect of the twelve: it
    fails towards "verified".
12. **CVA6's file list needs three environment variables, and an unset one looks like a
    broken patch.** Without `CVA6_REPO_DIR`, `HPDCACHE_DIR` and `TARGET_CFG`, slang reports a
    missing command file whose path starts with a bare `/` — which reads exactly like a patch
    that damaged the tree. The working command line is in §13.10 for that reason.

### 13.7.1 What the patch work corrected in the anchor map

The anchor map (`overlay/anchors.json`) is the checked description of the integration, and
writing the actual diffs falsified five statements in it. All five are fixed in the file and
marked `corrected:`; they are listed here because a map that is quietly wrong is worse than
no map.

| # | Anchor | What it said | What the code says |
| --- | --- | --- | --- |
| 1 | B2b | "OP-V must be forwarded, which CV-X-IF already does" | The decoder reports every unknown opcode illegal and the `CvxifEn` block already turns that into an `OFFLOAD`, so OP-V reached the coprocessor before the patch. The real hole is the scalar-FP overlap: `0x07 funct3=010` is `flw` and `0x27 funct3=010` is `fsw`, so the standard-width vector access decodes into the FPU and the LSU and never reaches CV-X-IF at all. |
| 2 | B2b | "0 kGE" | A 4-entry vtype/AVL CAM with comparators is 8 kGE. |
| 3 | B2a | guard called `SXRV_ENABLE` | `SXRV_CVXIF`, the define the other two patches use. Two names let a build switch on the decode half without the frontend half. |
| 4 | B3 | one boundary, one cost | Two changes with different port costs: early release needs no new port (implemented), fault admission needs `fault_valid`/`fault_id`/`fault_tval` as new `commit_stage` inputs (Phase 2). |
| 5 | B4a | the drain gate lives in `load_store_unit.sv` | Phase 1 puts it at the commit boundary, driven by the single `no_st_pending_i` bit; the per-port version is Phase 2, and when it lands the commit-side copy must be deleted, not kept. |

One more, recorded as an open item rather than a correction: the shim's `vl_i`/`vtype_i` are
64-bit (they match the sequencer's flat ports) while `sxrv_vtype_cache.vtype_o` is the 11
architectural bits. Patch 0002 zero-extends, which is correct — RVV's `vtype` is an
XLEN-wide CSR that only ever carries 11 defined bits — but one of the two sides should change
when the RVV CSR block lands, and the shim is the cheaper place.

## 13.8 What Phase 1 does not do

Stated as contracts, because each one is a Phase 2 exit criterion rather than an oversight:

* ~~**No masking, and the tail is agnostic.**~~ *Implemented in Phase 2 (report `14`): with
  `vta = 0` the lane now reads vd's old mapping every cycle and writes it back for elements at
  or past `vl`, so the tail is a contract the core testbench enforces. `vta = 1` still skips
  the copy. The Phase 1 position is kept here because it explains why the first version of
  `T4` did not look at the tail.* Phase 1:

  **No masking, and the tail is agnostic.** A lane executes its whole 32-element slice and
  lanes past `vl` are not started. Elements ≥ `vl` of the destination therefore hold
  whatever the freshly renamed physical register held. That is legal RVV only while `vsetvl`
  encodes `vta = 1`, which is the Phase 1 compiler contract; `vta = 0` (tail undisturbed)
  requires a merge of the old accumulator into the tail, which needs the operand collector.
  The core testbench checks the elements below `vl` and checks that *exactly* `vl` elements
  were executed, and deliberately does not check the tail — a test that asserts a contract
  the design does not claim is worse than no test.
* ~~**No operand collector, no bank-conflict resolution.**~~ *Implemented in Phase 2 (report
  `14`): four read ports, a register-rotated bank hash and a collector that captures partial
  operands and retries only the missing ones. Phase 1 spent one read per operand, which is the
  throughput number in §13.6 and the reason that number moved.*
* **One outstanding memory operation.** The HBLSU accepts one dispatch at a time, so the
  queue's memory ordering is trivially right; multiple outstanding loads need the MSHR-style
  merge path HOLSU introduces.
* **No gather/scatter, no SPM, no 2D DMA, no LLC.** Slot reservation only — except gather and
  scatter, which report `14` section 14.11 landed (a gather works end to end in the core; a
  scatter still has no encoding).
* **No L2 TLB or PTW wiring in RTL.** The Phase-1 memory path is physically addressed: the
  AXI master is driven with the base address as given. `sxrv_l2tlb` exists and passes its own
  testbench, and the MMU hookup is an overlay patch against `core/cva6_mmu` (Phase 2).
* **The CVA6 side is a patch set, not a chip.** The three changes live in `overlay/patches/`
  and are applied to a *copy* of the pinned commit by `scripts/apply_overlay.py`; nothing
  edits `deps/cva6`, and `git -C deps/cva6 status --porcelain` stays empty. What is verified
  is stronger than "the diff applies": the patched tree **elaborates** with slang on the
  `cv32a60x` OBI target, 0 errors, both with `SXRV_CVXIF` undefined and with it defined (the
  latter including `sxrv_vtype_cache` and `sxrv_store_gate`), and the *preprocessed* output
  with the define off is byte-identical to upstream for both touched files. What is **not**
  verified is behaviour: no simulation runs the patched core, so early release and the drain
  gate are elaborated, never exercised. *Phase 2 added patch `0004`, which instantiates the
  shim in `core/cva6.sv`, plus `verif/tb_sxrv_shim.sv`, which compiles CVA6's real CV-X-IF
  typedefs and runs 59 checks against the shim and the sequencer - the shim is now in both a
  compile and a simulation (report `14` §14.6). The 20 flat ports that patch adds to `cva6`
  are unconnected in every build so far, and that is the remaining P1 work.*
  Attaching the shim and the sequencer to a booting `cva6_top` remains the P1 exit criterion.

## 13.9 Area ledger

`rtl/area/area_budget.csv` now carries a `count` column and a `class` column, because Phase 1
made the ledger two different things at once: a **fixed integration cost** that does not
scale with the design, and an **execution cost** that scales with `N_LANES`. Mixing them was
what made the single 520 kGE figure meaningless the moment a lane existed.

| Block | kGE each | Count (4 lanes) | Class | Confidence | Basis |
| --- | --- | --- | --- | --- | --- |
| `vrf_per_lane` | 118 → **196** | 4 | execution | extrapolated | 16 KB of 1R1W storage at the 55 nm SRAM density model plus 8:1 banking overhead; the Phase 2 collector added three read decoders and output muxes per bank (~26 kGE each), which is the 196 in report `14` |
| `lane_datapath_per_lane` | 46 | 4 | execution | extrapolated | integer ALU, element muxing, the read-port FSM and its capture registers |
| `fp_fma_shared` | 72 | 1 | execution | published | cvfpu `fpnew_top`, MERGED FP64/FP32 ADDMUL, one instance per core |
| `vfu` | 12 | 1 | execution | extrapolated | per-lane element split, start masking, done reduction |
| `hblsu` | 41 | 1 | execution | extrapolated | two FSMs, four per-lane beat buffers, byte strobes, AXI4 channel logic |
| `fu_null_reserved_x6` | 2 | 1 | execution | extrapolated | accept/complete handshake for six reserved units |
| `core_router` | 9 | 1 | execution | extrapolated | FU-agnostic port muxing plus the counter block |

Sums: **integration 511 kGE** (unchanged, and still within 10 % of the 520 kGE planning
figure) and **execution 792 kGE at four lanes**, of which 656 is the lane array itself.
`scripts/check_area.py` now checks three things instead of one: the CVA6 delta against the
1.05 MGE red line, the integration total against the 520 kGE figure, and the execution total
at the default lane count against a 1.0 MGE ceiling.

Two readings that matter:

* **The per-lane 164 kGE is 3.7× smaller than the ~600 kGE/lane Ara2 increment in report
  `02`, and that is the expected direction.** Ara2 counts each lane's share of the vector
  LSU, the mask unit, the permutation network and the slide unit; Phase 1 has none of those.
  Those four are exactly the blocks report `02` shows growing superlinearly with lane count,
  which is why the number here must not be used to extrapolate a full core.
* **An 8-lane cluster is 1.45 MGE, not 792 kGE.** Doubling the lanes doubles the 656 kGE lane
  array; the shared blocks do not move. That crosses the 1.0 MGE ceiling, so the 8-lane
  configuration needs its own budget revision rather than a parameter flip — a finding that
  only appeared when the ledger stopped averaging a fixed and a scaling cost together.

## 13.10 Reproducing all of it

```
make lint          # 12 modules, 0 warnings
make sim           # 146 checks: sequencer 34, peripherals 22, lane 19, HBLSU 56, core 15
make sim-fpu       # FP macro-cell 36 + lane 19 + core 15 against the cvfpu FMA (needs `make deps-fpu` once)
make check         # lint + sim + area + anchors + overlay dry run + generated-header drift
make gen-check     # reports/generated matches the design point

# The CVA6 side, from the repository root. Nothing here writes into deps/cva6.
python3 scripts/apply_overlay.py --check      # all three patches apply cleanly (also in `make check`)
python3 scripts/apply_overlay.py              # materialise build/cva6-overlay at the pinned commit
cd build/cva6-overlay && CVA6_REPO_DIR=$PWD HPDCACHE_DIR=$PWD/core/cache_subsystem/hpdcache \
  TARGET_CFG=cv32a60x ~/oss-cad-suite/bin/slang -f $PWD/config/target/cv32a60x/Flist.cva6 \
  --top cva6_example_obi --timescale 1ns/1ps -DSXRV_CVXIF \
  $PWD/../../rtl/sxrv/sxrv_vtype_cache.sv $PWD/../../rtl/sxrv/sxrv_store_gate.sv
```

The three environment variables are not decoration: CVA6's file list is written against
`CVA6_REPO_DIR`, `HPDCACHE_DIR` and `TARGET_CFG`, and without them slang reports a missing
command file whose path starts with a bare `/` — which reads like a broken patch and is
actually an unset variable.

The core testbench is the one to read first: eight programs, each a whole `vld`/compute/`vst`
sequence through the real AXI path, with the 8-lane run at the end to show that `N_LANES` is
a parameter and not a rewrite.
