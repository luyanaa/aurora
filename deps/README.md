# `deps/` — pinned upstream dependencies, read only

Everything under `deps/` is a git submodule at a pinned commit. Nothing in this repository edits
them: the RTL that ships is `rtl/sxrv`, and where an upstream block has to be adapted, the adapter
lives on our side of the boundary. `deps/cva6` follows the same rule and is the reason the rule
exists — the CVA6 changes are `overlay/patches/0001..0004`, applied to a copy in `build/cva6/tree`,
and the submodule stays pristine so that `git submodule update` never conflicts with them.

```sh
git submodule update --init --recursive deps/<name>   # one of them, when you need it
```

Recursive matters for `deps/cva6`: the FPU the lanes use is `deps/cva6/core/cvfpu`, a nested
submodule, and `make deps-fpu` initialises it.

## What is pinned, and what each one is for

| Dependency | Upstream | Pinned commit | Licence | Why it is here |
| --- | --- | --- | --- | --- |
| `deps/cva6` | openhwfoundation/cva6 | `b5bb998` | SHL-2.0 / Apache-2.0 | The scalar core. In use today: `cvfpu` supplies the FP64/FP32 FMA of every lane (`make sim-fpu`), and the CV-X-IF boundary is what the sequencer sits behind. |
| `deps/flex-sfu` | huawei-csl/flex-sfu | `cb4c41b` | BSD-3-Clause-Clear | A special-function unit for the `vsfu.*` class: `hw/src/rtl/sfu_top.sv` over a composite-look-up-table datapath (`ltc_top.sv`, `adu_top.sv`, `control_unit.sv`, `sfu_pkg.sv`). Reference for `FU_SFU`, which today is a reserved slot that faults. |
| `deps/fudian` | OpenXiangShan/fudian | `e1bd469` | Mulan PSL v2 (XiangShan as a whole; per-file headers) | FP add/mul/fused-multiply-add, **divide, square root** and format conversion in Chisel (`src/main/scala/fudian/{FADD,FMUL,FCMA,FDIV,FPToFP,IntToFP}.scala`), with SoftFloat/TestFloat vendored for verification. The division and square-root and conversion paths are exactly what `cvfpu` does not give us. |
| `deps/coralnpu` | google-coral/coralnpu | `9847376` | Apache-2.0 | A small RISC-V core with an RVV backend (`hdl/verilog/rvv/`: ROB, dispatch, retire, decode units) and, at this commit, a **vector-matrix extension (Zvt)**. Read as an architectural comparison for the MXU and for a second opinion on how an RVV backend is partitioned — not as RTL to instantiate: that pipeline is narrow and in-order, ours is decoupled by design. |
| `deps/vortex` | vortexgpgpu/vortex | `7327493` | Apache-2.0 | A many-core GPU: `hw/rtl/core/VX_sfu_*`, `hw/rtl/fpu/`, an L2/memory subsystem and an AXI fabric. Reference for the multi-core cluster and for the memory side at the scale we plan for P4, and a cross-check on our AXI usage. |

## What "reference" means here

None of `flex-sfu`, `fudian`, `coralnpu` or `vortex` is read by `make lint`, `make check`,
`make soc-build` or the generator. They are sources to study and, for a specific block, to adapt.
When a block is adapted, three things are recorded in the same commit: which file it came from and
at which pinned commit, what was changed (widths, latency, the interface the unit is dispatched
through), and whether the result is covered by a differential test against the upstream algorithm.
That is the same standard `reports/15` holds the rest of the datapath to, and it is the only way the
provenance of a block stays answerable two years from now.

Two constraints that come with them:

* **Licence mixing.** BSD-3-Clause-Clear, Apache-2.0 and Mulan PSL v2 all permit what we want to
  do, but each requires its notice to travel with the derived file. A file that carries upstream code
  keeps its upstream header and says what it was derived from; a file that only reads upstream code
  carries no upstream text at all.
* **No build coupling.** A dependency whose build system is Chisel (`fudian`, and `coralnpu`'s
  `hdl/chisel`) cannot become part of `make check` without adding a JVM and a mill/sbt build to a
  repository that today needs Verilator and a RISC-V compiler. Such a unit gets its RTL generated
  once, committed as generated source with the generator's version recorded, and linted like
  everything else.

## Sizes

`deps/vortex` is 278 MB and `deps/cva6` 78 MB; a fresh `--recursive` clone is therefore a few hundred
megabytes before anything is built. None of it goes into an RTL build except `cvfpu`, and the
elaborated designs come from `rtl/sxrv`.
