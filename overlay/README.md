# CVA6 overlay

The scalar core is CVA6, pinned as a submodule and **never edited in place**. This
directory holds the piece that attaches SX-RV to it.

| File | Role | Compiled where |
| --- | --- | --- |
| `sxrv_cvxif_shim.sv` | The only module that knows both CVA6's packed CV-X-IF types and the sequencer's flat ports. Unpacks issue/register/commit, packs result, exports the fault channel. | Inside the CVA6 build only — it takes `x_issue_req_t` and friends as `parameter type`. |
| `anchors.json` | The six attachment points: file, exact anchor line, required change, area. Checked by `scripts/check_anchors.py`. | — |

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

## The six points

| ID | File | What happens there |
| --- | --- | --- |
| B1 | `core/cva6.sv` | No edit: `cvxif_req_o`/`cvxif_resp_i` already carry one issue per cycle to the shim. |
| B2a | `core/frontend/frontend.sv` | `sxrv_macrofusion` between the instruction queue output and the entry handed to `id_stage`. |
| B2b | `core/id_stage.sv` | No new architectural state: `vsetvli` is decoded on the SX-RV side, the 4-entry shadow lives beside the sequencer. |
| B3 | `core/commit_stage.sv` | Fault admission for vector memory operations; early release of a non-writing coprocessor slot. |
| B4a | `core/load_store_unit.sv` | `sxrv_store_gate` in front of the vector port: drain ≤ 8 entries, no per-element CAM. |
| B4b | `core/cva6_mmu/cva6_mmu.sv` | `sxrv_l2tlb` between the shared-TLB/PTW request path and `cva6_ptw`; the existing PTW is reused. |

## Status

The shim is written and reviewed but **not elaborated**: a full `cva6_top` build is a P1
exit criterion (see `reports/09-cva6-1i2p-integration.md`). The area figures for these
boundaries are pre-layout estimates recorded in `rtl/area/area_budget.csv`.
