# CVA6 overlay

The scalar core is CVA6, pinned as a submodule and **never edited in place**. This
directory holds the piece that attaches SX-RV to it.

| File | Role | Compiled where |
| --- | --- | --- |
| `sxrv_cvxif_shim.sv` | The only module that knows both CVA6's packed CV-X-IF types and the sequencer's flat ports. Unpacks issue/register/commit, packs result, exports the fault channel. | Inside the CVA6 build only — it takes `x_issue_req_t` and friends as `parameter type`. |
| `anchors.json` | The six attachment points: file, exact anchor line, required change, area. Checked by `scripts/check_anchors.py`. | — |
| `patches/` | The eight overlay changes as unified diffs (id-stage, commit-stage, shim instantiation, translation authority, vector CSR passthrough, vector-VS state and the precise vector-fault commit gate). Applied to a **copy** of the pinned commit. | `git apply -p1`, from the root of that copy. |
| `../scripts/apply_overlay.py` | Extracts the pinned commit with `git archive` into `build/cva6-overlay` and applies `patches/` in order. `--check` is the dry run. | — |

## Why an anchor map instead of a patch

A patch against a submodule rots the moment the submodule moves, and a patch that applies
but no longer compiles is worse than no patch. The anchor map has three properties a patch
does not:

1. **It is checked, not assumed.** `make anchors` counts each anchor in the current
   submodule and fails on zero or on more than one hit.
2. **It states the change, not a diff hunk.** Each entry says what must happen at that
   point and why, which survives reformatting in the upstream file.
3. **It keeps the default build identical.** Every change is `ifdef`-guarded and off by
   default, so an unmodified CVA6 build is bit-identical to upstream until the integration
   is deliberately switched on.

The map says *where*; the patches say *what*, in the only form a compiler can answer for.
`apply_overlay.py --check` is the third check, next to `make anchors`: the map can still be
accurate while the diff has drifted, and only an apply catches that.

## The nine patches

Applied in order from the root of a tree at the pinned commit. Every added line of the
scalar-side patches sits inside `` `ifdef SXRV_CVXIF ``, which is off by default.

| Patch | File | Lines | What the hunk does |
| --- | --- | --- | --- |
| `0001-id-stage-opv-passthrough.patch` | `core/id_stage.sv` | +71 | Claims OP-V (`0x57`) and the vector widths of `0x07`/`0x27` for the sequencer and forwards them as `CVXIF`/`OFFLOAD` instead of an illegal instruction. Also clears `rd` for the operations that write no x-register, and sets the memory marker, which is what patch 0003 reads. |
| `0002-id-stage-vtype-cache.patch` | `core/id_stage.sv` | +56 | Instantiates `rtl/sxrv/sxrv_vtype_cache.sv` beside the decode path: lookup keyed on the vset* on the decode port, rollback on the front-end `flush_i`, and three sideband nets named after the shim's `vl_i` / `vtype_i` / `vl_valid_i`. |
| `0003-commit-stage-issue-as-commit.patch` | `core/commit_stage.sv` | +61 | Issue-as-commit: a non-writing coprocessor operation at the head of the ROB is acknowledged without waiting for a result. And `rtl/sxrv/sxrv_store_gate.sv` in front of the admission of a vector memory operation. |
| `0004-cva6-shim-instantiation.patch` | `core/cva6.sv` | +199 | Instantiates `sxrv_cvxif_shim.sv` with the core's own CV-X-IF typedefs, answers the pipeline from the shim's response net instead of the `cvxif_resp_i` port (B1), and exposes the shim's sequencer-facing ports as `sxrv_*` ports of `cva6`: the `(vl, vtype, vl_valid)` sideband, `flush`, two dispatch ports, eight completion channels, the DMA tag bitmap, the precise-fault channel, `empty`/`count`/`free_pr`, the physical-register free/alloc lifecycle, sequencer kill and committed-map image, and three performance counters. The sequencer is *not* instantiated; that is what makes `verif/tb_sxrv_shim.sv` the first compile the shim ever appears in. |
| `0005-sxrv-translation-authority.patch` | `core/csr_regfile.sv`, `core/cva6_pipeline.sv`, `core/cva6.sv` | +56 | Carries the scalar core's privilege state out to the vector memory path: `priv`, the *effective* data privilege after `MPRV`/`MPP`, the already-M-mode-aware `en_ld_st_translation`, `satp.PPN`, `ASID`, `SUM`, `MXR`, the raw `MPRV`/`MPP` bits and the `sfence.vma` pulse, as ten `sxrv_*` ports of `cva6`. No state and no logic: each line is an assign from a net that already existed, which is the point - `satp`, `MPRV`, `ASID` and `sfence.vma` stay implemented once, in the scalar core, and the vector side reads them instead of deriving a second copy that would have to agree forever. The `sfence` pulse is a whole-cache flush because `commit_stage` does not retain the fence's rs1/rs2. |
| `0006-vector-csr-passthrough.patch` | `core/id_stage.sv`, `core/cva6.sv` | +20 | Claims SYSTEM CSR instructions naming the RVV vector CSR group (`vstart/vxsat/vxrm/vcsr/vl/vtype/vlenb`) in the ID stage and forwards them through CV-X-IF to the sequencer, which owns the vector CSR file in `CSR_INTERNAL` mode and serialises each access with the vector queue. Also exports `sxrv_vxrm_o`/`sxrv_vxsat_o` so the backend's fixed-point rounding mode and sticky saturation flag are software-visible. |
| `0007-vector-vs-state.patch` | `core/id_stage.sv`, `core/commit_stage.sv`, `core/csr_regfile.sv`, `core/cva6_pipeline.sv` | +79 | Makes `mstatus.VS`/`sstatus.VS` and `SD` OS-visible: csr_regfile exports `vs_o`, consumes `dirty_vs_state_i`, marks VS Dirty and folds it into SD; commit_stage marks a non-faulting CVXIF vector commit dirty; id_stage takes `vs_i` and raises a precise illegal-instruction exception for any vector instruction or vector CSR access while VS=Off. The SoC target sets `RVV=1` in `rtl_cfg_pkg.sv` so the field is writable while the datapath remains behind CV-X-IF (`XFVec=0`). |
| `0008-vector-fault-gate.patch` | `core/cva6.sv`, `core/cva6_pipeline.sv`, `core/commit_stage.sv` | +165 -9 | Wires the sequencer's precise-fault channel (`fault_valid`/`fault_id`/`fault_tval`/`fault_cause`) and the matching successful-retire pulse into the commit stage. A CVXIF instruction is held at the commit head until the sequencer retires it; per-transaction-id fault/done state means a younger vector fault that arrives while an older scalar instruction is committing stays pending until its own head, where the gate suppresses `commit_ack` and raises `exception_o` with the entry's own PC and the sequencer's cause/tval. The sequencer still records `vstart` in its architectural CSR on the fault. A registered `flush_ctrl_ex` kills the vector queue one cycle after a full redirect, avoiding a combinational loop through the retire gate; commit_stage clears its per-id tables on the same flush. |
| `0009-interrupt-order-and-trap-kill.patch` | `core/id_stage.sv`, `core/commit_stage.sv`, `core/cva6_pipeline.sv`, `core/cva6.sv` | +63 -33 | Preserves a decoder exception/interrupt attached to a vector instruction instead of clearing `ex.valid` in the OP-V passthrough, so a pending interrupt sampled at the vector PC traps precisely before the instruction reaches the sequencer. Adds `sxrv_trap_o` (commit-head exception or CSR exception, excluding vector faults and cancelled entries) and `sxrv_redirect_o` (fence/CSR side effect/eret/debug) and ORs both into the shim flush in the same cycle, so a speculative VIQ entry younger than a scalar trap or redirect cannot dispatch or retire on that edge. Also gates trap acceptance while a CVXIF head still waits for its sequencer retirement/fault. Branch mispredicts keep the older VIQ intact (CVXIF cannot issue on issue port 1 and is suppressed in the resolution cycle). |

Why each hunk is this small:

- **0001** is three comparisons and one override of the decoded entry. It does not touch
  `decoder.sv`, because the decoder's job is unchanged: it still reports the encoding as
  illegal, and the `CvxifEn` block still turns that into an `OFFLOAD`. What the override
  adds is the guarantee that the opcode reaches the coprocessor whatever the width field
  says — the scalar FP widths (`flh`/`flw`/`fld`) are left alone.
- **0002** is one instance, three `assign`s and the sideband nets. No CVA6 state is added:
  the cache holds speculative copies, the committed `(vtype, vl)` stays in the sequencer's
  CSR shadow, and invalidation on flush is therefore a complete rollback.
- **0003** adds no ports. Two predicates and one instance of the gate, then two edits
  inside the existing commit process: widen the condition that opens a commit, and clear
  the acknowledge while the gate says the store buffer has not drained.

### Two scoreboard bits are borrowed, on purpose

`scoreboard_entry_t` has no field for "this is a vector memory operation" and the commit
stage never sees the instruction word. Rather than add ports to `id_stage`, `issue_stage`
and `cva6.sv` in this phase, the decode writes two bits the core already carries:

| Bit | Borrowed meaning | Why it is free |
| --- | --- | --- |
| `rd == 0` | no x-register result | the convention CVA6 itself uses for a CV-X-IF transaction that does not write back. |
| `use_pc` | touches memory | read only to force operand A from the PC; the coprocessor's operands come from the register transaction. |

Both belong in a proper sideband type at P1, at which point this table and the two
`assign`s in patch 0003 go away.

### What the patches do not do

- The three sideband nets stop at the `id_stage` boundary: patch `0002` keeps `vl`,
  `vtype` and `vl_valid` inside `id_stage`, so nothing reaches `core/cva6.sv` and the shim's
  `vl_i` / `vtype_i` / `vl_valid_i` are unconnected in the patched tree. Carrying them out
  costs ports on `id_stage` and a fourth file; patch `0004` shows what that edit looks like
  for the shim itself (34 flat ports on `cva6`, all inside `` `ifdef SXRV_CVXIF ``).
- The fill port of the shadow is tied off. The resolve comes from the sequencer; until the
  sideband exists there is nothing to fill from, so the lookup misses and the counters stay
  at zero. The `avl_imm_i` key also means a register-AVL `vsetvl` cannot hit by
  construction.
- The gate's occupancy input is one bit (`no_st_pending_i`), not a count, so it sees empty
  or not-empty rather than "≤ 8 entries". The drain loop releases on empty or after eight
  cycles either way.
- The fault channel is wired to `commit_stage` by patch 0008, so the precise-fault half of
  B3 is present. The scoreboard assertion from `reports/09-cva6-1i2p-integration.md` §12.2
  is still owed separately: a released slot must not be reused before its id is retired,
  otherwise a late result can land on a younger instruction. The CV-X-IF id width remains
  three bits on the eight-entry SoC target against the sequencer's eight-bit id; the
  low-bit match is safe because the commit gate holds every CVXIF entry until retirement.
- `dma.2d` lives in `CUSTOM0` and is not claimed by 0001; it still reaches the sequencer
  through the generic illegal-to-`OFFLOAD` path.

## Where the anchor map and the code disagree

Recorded here because `anchors.json` and `reports/09` are edited elsewhere and both need
the correction.

1. **B2b: "Only the OP-V `funct3 = 111` space must be forwarded, which CV-X-IF already
   does."** CV-X-IF already forwards *every* encoding the decoder rejects, so the sentence
   is right about the effect and wrong about the mechanism, and it is right only while the
   map keeps `funct3 = 111`. On the standard RVV widths, `0x07 funct3 = 010` is `flw`: a
   vector load would decode into the FPU and the LSU without ever reaching the coprocessor.
2. **B2b: "No edit" and "the 4-entry shadow lives beside the sequencer".** Phase 1
   instantiates the shadow in `id_stage.sv`, which is where it can see the decode port, and
   the anchor's area figure (0 kGE) does not describe a 4-entry CAM.
3. **B2a names the define `SXRV_ENABLE`; the patches use `SXRV_CVXIF`.** One name has to
   win, or a build will switch on the frontend half and not the decode half.
4. **B3 is one anchor for two changes with different costs.** The early release needs no
   new port and is in patch 0003; the fault-admission gate needs the sequencer's fault
   channel as a new `commit_stage` input and is not.
5. **The shim's `vtype_i` is 64 bits, the shadow's `vtype_o` is 11.** One of the two is
   wrong; the architectural `vtype` CSR is 64 bits wide and only its low bits are defined,
   so the adapter in 0002 zero-extends and the shim is the side to look at.

## The six points

| ID | File | What happens there |
| --- | --- | --- |
| B1 | `core/cva6.sv` | No edit: `cvxif_req_o`/`cvxif_resp_i` already carry one issue per cycle to the shim. |
| B2a | `core/frontend/frontend.sv` | `sxrv_macrofusion` between the instruction queue output and the entry handed to `id_stage`. |
| B2b | `core/id_stage.sv` | No new architectural state: `vsetvli` is decoded on the SX-RV side, the 4-entry shadow lives beside the sequencer. Patch 0002 puts a speculative copy of it in `id_stage`. |
| B3 | `core/commit_stage.sv` | Precise vector-fault admission (patch 0008), same-cycle trap/redirect VIQ kill and trap gating while a CVXIF head waits (patch 0009), and the Phase 1 early-release/store-gate pieces (patch 0003); a CVXIF entry commits only when the sequencer retires it successfully, or traps on its own PC with the sequencer's cause/tval. |
| B4a | `core/load_store_unit.sv` | `sxrv_store_gate` in front of the vector port: drain ≤ 8 entries, no per-element CAM. |
| B4b | `core/cva6_mmu/cva6_mmu.sv` | `sxrv_l2tlb` between the shared-TLB/PTW request path and `cva6_ptw`; the existing PTW is reused. |

## Running it

```
python3 scripts/apply_overlay.py --check        # every patch still applies, deps/cva6 untouched
python3 scripts/apply_overlay.py                # build/cva6-overlay: pinned commit + nine patches
python3 scripts/apply_overlay.py --dest /tmp/x  # somewhere else
```

The copy is a plain tree at the pinned commit with no `.git`, so `git -C deps/cva6 status`
stays empty and a submodule bump stays a one-line change. The `core/cvfpu`, `vendor/` and
`core/cache_subsystem/hpdcache` submodules are not part of `git archive`; a build of the
copy needs them copied in, plus `rtl/sxrv/*.sv` on the file list for the two instantiations.

## Status

All nine patches apply and elaborate; the CVA6 + shim + backend SoC image builds and
runs end to end (`make soc-sim`, `make soc-vs`, `make soc-trap` for the precise
vector-fault/nonzero-vstart trap path, and `make soc-irq` for interrupt/fault
ordering, speculative VIQ kill on a trap and older-vector survival across a
mispredicted redirect), and the shim is compiled against CVA6's own packed CV-X-IF
typedefs by `make sim-shim`. The area figures for these boundaries are
pre-layout estimates recorded in `rtl/area/area_budget.csv`.
