# 11 — PPA infrastructure: measuring the scaffold instead of estimating it

> **Scope.** This report covers the `ppa/` tree: the two container images it runs in
> (`hpretl/iic-osic-tools`, `regymm/openxc7`), the flows built on top of them, the numbers
> they produced on the committed RTL, and the two RTL defects those numbers exposed. It is
> the third leg of a triangle: `reports/05`–`08` argue from a calibrated model,
> `reports/10` makes the model executable and single-sourced, and this report replaces
> model *predictions* with tool *measurements* wherever the RTL already exists.

## 11.1 Why measure now

Three numbers in this repository were, until now, pure estimates with no way to falsify
them: the CVA6 scalar core at 904 kGE, the vector issue queue at 95 kGE, and the shared L2
TLB at 260 kGE. All three carry the `extrapolated` label in `rtl/area/area_budget.csv`, and
all three have RTL behind them — 1 475 lines of SystemVerilog that pass 56 directed checks
but had never been through a synthesis tool.

The infrastructure does one thing: take a block of committed RTL, run it through an open
synthesis flow, map it onto a real standard-cell library, and report gate equivalents. GE
is the unit the budget and the generator already use, so the comparison is direct; the PDK
only fixes the area-per-gate.

## 11.2 Three toolchains: the host suite and the two images

The flows can run against `~/oss-cad-suite` (native aarch64, yosys 0.71 with the `slang`
plugin and `nextpnr-{ice40,ecp5,nexus,himbaechel}`) or against either container. `auto`
prefers the host suite because it needs no docker and is native; the containers cover what
it lacks — the PDKs and OpenSTA in IIC-OSIC-TOOLS, and `nextpnr-xilinx` in OpenXC7, which
the suite does not ship.

The host suite has no PDK, so `ppa/tools/fetch_pdks.sh` extracts three Liberty files out of
the IIC image once into `build/pdk/` (33 MB, git-ignored). Both toolchains then map against
the same libraries, which is what makes their numbers comparable.

The two images are ordinary Docker images with no licence key, and both were already
present on this host:

| Image | Digest (recorded) | Architecture | Role |
| --- | --- | --- | --- |
| `hpretl/iic-osic-tools:latest` | `sha256:3c371645b19c…` | aarch64, **native** here | yosys 0.68, slang, OpenROAD, OpenSTA 3.1.0, klayout, magic, netgen, ngspice, xschem, iverilog, verilator, sbt, JDK 21, ghdl, and the PDKs at `/foss/pdks` |
| `regymm/openxc7:latest` | `sha256:35c910739e3a…` | amd64 only, runs under **qemu** here | yosys 0.68, nextpnr-xilinx 0.8.2-81, bbasm, prjxray database, `xc7frames2bit` |

`ppa/tools/inventory.py` records the digests, tool versions, PDK list and (for OpenXC7)
the chip-database situation into `ppa/results/toolchain.json`, so a number that stops
reproducing can be traced to a tool change rather than argued about.

Three facts about these images shaped every flow below:

1. **Tools live on `PATH` only in a login shell.** `ppa/tools/run.sh` uses `bash -lc`
   inside the containers for that reason — `docker run image yosys` fails while
   `docker run image bash -lc yosys` works. For the host suite it does the opposite and uses
   `bash -c`, because a login shell would replace the `PATH` the wrapper just set.
2. **The OpenXC7 image ships no chip database.** `nextpnr-xilinx` needs a `--chipdb`; the
   image has `bbaexport.py`, `bbasm` and the prjxray database but no generated `.bin`.
3. **The OpenXC7 image is amd64 and this host is aarch64.** Everything in it runs under
   qemu: synthesis is tolerable, place-and-route is not.

## 11.3 The ASIC flow, and the frontend finding

```
read_slang -> synth -flatten -> memory_map -> dfflibmap -> abc -liberty -> stat -liberty
```

Per block and PDK, `ppa/flows/asic_ppa.py` reports cells, flops, µm², GE and kGE, where
kGE = area ÷ area of that library's `nand2_1` cell. Those NAND2 areas were read out of the
Liberty files and cross-check against `reports/07`: sky130 `nand2_1` = 3.7536 µm², GF180
7-track = 10.976 µm², IHP sg13g2 = 7.2576 µm².

**The first finding was that yosys cannot read the package.** Its native frontend
(`read_verilog -sv`) rejects three constructs in `sxrv_pkg.sv`:

| Construct | Verilator | slang | `read_verilog -sv` |
| --- | --- | --- | --- |
| `return` inside a package function | ok | ok | **syntax error** |
| write to a packed-struct member (`d.op = …`) | ok | ok | **syntax error** |
| concatenation assigned to the function name, struct return | ok | ok | ok |

So the RTL is legal SystemVerilog and only one of yosys's two frontends agrees. The flow
pins `read_slang`, which is shipped in the same image. This is worth recording because the
obvious conclusion — "the RTL is unsynthesizable, rewrite the decoder" — would have been
wrong and expensive.

The second adjustment is `memory_map` before mapping: without it a register file can
survive as a `$mem` cell that `stat -liberty` reports with *unknown* area, which
under-counts silently. `picorv32` demonstrated it: its 32 × 32 register file appeared as
1 248 `edfxtp` enable-flops only after the pass.

## 11.4 Measured area of the scaffold

sky130A, `sky130_fd_sc_hd`, typical corner, ABC target 5 ns (200 MHz). The clock is a
sanity clock: these PDKs are 130 and 180 nm and the architecture's baseline is 16/14 nm at
1.41 GHz. GE is technology-normalised, so the *ratio* to the budget is meaningful and the
absolute µm² is not.

| Block | Cells | Flops | mm² | kGE | Nearest budget row | Budget | Measured ÷ budget |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `sxrv_rat` | 10 271 | 704 | 0.077 | **20.5** | `sxrv/rename_file` | 22 | 0.93 |
| `sxrv_viq` | 59 748 | 8 100 | 0.547 | **145.8** | `sxrv/viq_array` | 95 | 1.53 |
| `sxrv_sequencer` (rat + viq + dispatch) | 62 031 | 8 474 | 0.559 | **148.8** | rename + viq + dispatcher | 145 | 1.03 |
| `sxrv_l2tlb` | 28 910 | 5 268 | 0.308 | **82.1** | `sxrv/shared_l2tlb` | 260 | 0.32 |
| `sxrv_vtype_cache` | 1 180 | 342 | 0.015 | **4.0** | integration row, not yet in RTL | — | — |
| `sxrv_macrofusion` | 42 | 0 | 0.0003 | **0.1** | integration row, not yet in RTL | — | — |
| `sxrv_store_gate` | 32 | 8 | 0.0004 | **0.1** | integration row, not yet in RTL | — | — |

**A correction to the cell column, and to nothing else in the table.**  The cell counts above
were **twice the true instance count**, and the reason was in the flow rather than in the RTL.
`ppa/flows/asic_ppa.py` reads yosys's `stat -liberty` output with one regular expression, and the
summary row yosys prints above the cell table has exactly the same shape as a cell-type row:

```
    17653 1.11E+05 cells
```

The parser counted that total as if it were another cell type and then added it to the sum of the
table, so every count the flow has ever written was the table plus the table.  The parser now
skips the row whose name is `cells` (`ppa/flows/asic_ppa.py:309`) and the ledger has been
re-halved.  The area, the flop count, the kGE and every ratio in the table came from other fields
of the same output and were never affected, so only the absolute instance counts move, and each of
them moves by exactly a factor of two.  The two other flows that count cells —
`ppa/flows/rename_group_generic.py` and `ppa/flows/int_alu_area.py` — read yosys's "Number of
cells" block instead and were never affected.

Four readings, in order of confidence:

**The rename file is right.** 20.5 kGE against a 22 kGE estimate, 7% apart, on a block whose
structure (two 32-entry maps, a 192-bit free list, three read ports, a priority encoder) is
fully written. This is the first independently *measured* row in the SX-RV budget.

**The issue queue is 1.5× over.** 145.8 kGE against 95. The estimate assumed "16 entries ×
~120 bits, 16 × 16 dependency comparators". Measurement says the 16 × 16 comparator matrix
over ~40-bit tags, plus the per-entry result and completion arrays and the 4-bit generation
tags, costs half again as much. This matters: the VIQ is the largest single SX-RV block, and
a 1.5× error there moves the integration total by ~50 kGE — half the CVA6 delta budget.

**The sequencer cross-check passes.** The sequencer instantiates the RAT and the VIQ, so its
area must be at least their sum and should be close: 148.8 measured against 145 predicted
from the parts (22 + 95 + 28). The 2.6% agreement is evidence that the per-block numbers are
not artefacts of how a block was cut.

**Two of these rows describe blocks that have since grown, and one of the readings above was right
for the wrong reason.** The rows are left as measured; report 15 §15.48 re-measures the queue and the
sequencer and states what changed. In short: the queue is 183.1 kGE standalone and 163.6 kGE inside its
parent, the sequencer is 184.1, and the *sum comparison* in the paragraph above — 148.8 measured against
145 predicted from the parts — is a coincidence rather than a cross-check, because `synth -flatten` lets
a parent cost less than the sum of its children measured alone. A standalone block number is an upper
bound.

**The shared TLB is 3× under budget, and the budget should move, not the RTL.** 82.1 kGE
against 260. The RTL stores 64 entries × 4 ways of VPN/PPN/ASID as flops (5 268 of them) and
compares tags directly; the budget row assumed a CAM-style lookup plus the full three-port
PTW arbiter and the merge path, which the current RTL implements only as a stub. The honest
reading is "the row was written for a more complete block than exists today": the number to
carry forward is the measured one for what is written, with the arbiter and merge logic
counted separately when it is built.

`macrofusion` and `store_gate` at ~0.1 kGE deserve a warning rather than a table row: 42 and
32 cells are the *matcher* and the *comparator*, not the integration. Their budget rows cover
the CVA6-side wiring that does not exist in this tree yet, so the flow deliberately reports no
ratio for them (`budget_row` is empty) instead of a number that looks like a 250× saving.
`ppa/tools/check_results.py` prints the same table and only flags a ratio when the comparison
is exact-scope, which is why the sequencer's 148.8 against 145 is not a warning.

### The same blocks in three PDKs, and why GE survives

If GE is a technology-neutral unit, the same RTL should cost roughly the same kGE in every
library. Four blocks were mapped in all three PDKs:

| Block | sky130A (130 nm) | GF180MCU 7T (180 nm) | IHP sg13g2 (130 nm) | spread |
| --- | --- | --- | --- | --- |
| `sxrv_rat` | 20.5 kGE | 21.3 kGE | 19.1 kGE | ±5.4% |
| `sxrv_viq` | 145.8 kGE | 140.5 kGE | 133.5 kGE | ±4.3% |
| `sxrv_l2tlb` | 82.1 kGE | 85.3 kGE | 76.9 kGE | ±5.6% |
| `sxrv_store_gate` | 95 GE | 99 GE | 92 GE | ±4.2% |

The absolute areas differ by 4× (sky130's 0.547 mm² VIQ against GF180's 1.542 mm²) while the
GE counts agree inside ±6%. That is the property the budget relies on when it mixes a
measured 130 nm block with a 16 nm projection, and it is now measured rather than assumed.
The residual spread is what one expects from differing cell mixes (sky130 has a richer
complex-gate library than the GF180 7-track set) and from three different ABC delay targets.

### Two toolchains, same answer

The flows run against either the container's yosys 0.68 or the host's oss-cad-suite 0.71
(`--toolchain host|docker|auto`, results keyed by toolchain). Mapping the same blocks in
both is a version-sensitivity check on the numbers above:

| Block | container 0.68 | host 0.71 | Δ |
| --- | --- | --- | --- |
| `sxrv_rat` | 20.5 kGE | 20.6 kGE | +0.5% |
| `sxrv_viq` | 145.8 kGE | 148.7 kGE | +2.0% |
| `sxrv_sequencer` | 148.8 kGE | 154.5 kGE | +3.8% |
| `sxrv_l2tlb` | 82.1 kGE | 80.8 kGE | −1.6% |
| `sxrv_vtype_cache` | 4.0 kGE | 4.1 kGE | +2.5% |
| `picorv32` | 20.2 kGE | 20.5 kGE | +1.5% |

Under 4% everywhere, and the sign is not consistent, which is what a re-mapping between
two yosys releases should look like. Two practical notes: the host suite has the `slang`
plugin but **no PDKs**, so `ppa/tools/fetch_pdks.sh` extracts the three Liberty files into
`build/pdk/` once; and the host run removes docker from the loop but not the runtime
bottleneck — the sequencer is still several minutes of ABC either way.

## 11.5 FPGA fit on Xilinx 7-series

Stage 1 is `synth_xilinx -family xc7`, run in both toolchains. Stage 2 would be
`nextpnr-xilinx` in the OpenXC7 image; it is implemented (`--pnr --chipdb`) but not run here,
because the image has no chip database and generating one is a multi-hour job under qemu
(§11.8).

| Block | LUT (container 0.68) | LUT (host 0.71) | FF (both) | CARRY4 | % of xc7a100t (host) | kGE (sky130) |
| --- | --- | --- | --- | --- | --- | --- |
| `sxrv_rat` | 7 709 | 6 430 | 704 | 2 | 10.1% | 20.5 |
| `sxrv_viq` | 23 421 | 23 217 | 8 100 | 11–27 | 36.6% | 145.8 |
| `sxrv_sequencer` | 29 784 | 26 292 | 8 554 | 47–63 | 41.5% | 148.8 |
| `sxrv_l2tlb` | 7 557 | 8 143 | 5 268 | 24 | 12.8% | 82.1 |
| `sxrv_vtype_cache` | 337 | 316 | 342 | 4 | 0.5% | 4.0 |
| `sxrv_macrofusion` | 21 | 27 | 0 | 0 | 0.0% | 0.1 |
| `sxrv_store_gate` | 13 | 12 | 8 | 1 | 0.0% | 0.1 |

The whole scaffold — sequencer plus the three peripherals, counting the RAT and VIQ once —
is **34 790 LUTs and 14 172 flops (55% of an Artix-7 100T)** on the host toolchain, or
37 712 LUTs (59%) on the container's. So the part that verifies the issue boundary in
simulation also fits on the FPGA that will run it. No block uses a DSP or a BRAM.

Two things are stable across the toolchains and worth trusting: the **flop counts are
identical to the digit** (704, 8 100, 8 554, 5 268, 342, 8 — and identical again to the
sky130 run), and the ordering of block sizes never changes. The LUT counts differ by up to
17% because yosys 0.71 runs `synth_xilinx` through **abc9** while 0.68 does not, and the two
merge wide LUTs differently. That is a mapping difference, not a design difference.

Two caveats belong with these numbers. Yosys's Xilinx mapping is not `vivado`'s: it leaves
1- and 2-input LUTs behind instead of folding them, so the LUT count is an upper bound — a
tuned flow would be maybe 20–30% smaller. And `synth_xilinx` has no timing-driven packing, so
"fits in the part" is the only claim worth making from stage 1.

## 11.6 The RISC-V core registry

`ppa/cores/cores.json` lists the candidate scalar cores with the *command that generates
them*, because the interesting ones are generators: VexRiscv (SpinalHDL/sbt), rocket-chip
(Chisel/sbt), Ibex (FuseSoC with `ibex_configs.yaml`), CVA6 (its config package). The
registry records what has actually been run:

| Core | Kind | Status | Why it is in the list |
| --- | --- | --- | --- |
| `picorv32` | fetched RTL | **synthesised: 20.2 kGE** | the low bound, and the proof that the core path works |
| `cva6` | in-tree submodule | present, not yet synthesised | the core the 1i-2p design assumes |
| `ibex` | FuseSoC generator | documented | the small-RV32IMC comparison point |
| `vexriscv` | sbt generator | documented | emits plain Verilog, easiest generator to try first |
| `rocket` | sbt generator (Chisel) | documented | the reference generator, heaviest |

`picorv32` at 200 MHz on sky130: 13 382 cells, 1 565 flops, 0.076 mm², **20.2 kGE**. That is
a useful calibration for the scalar side: a minimal in-order RV32I MCU with a 32 × 32 register
file, a barrel shifter and a 3-state FSM costs 20 kGE, so CVA6's 904 kGE is not an implausible
order of magnitude for a 6-stage, 64-bit, MMU-bearing core — but it remains an estimate until
CVA6 itself is mapped, which is the next run on this list.

## 11.7 Two defects the flow found

Neither was visible to Verilator, and both are real.

**An async-load flop that no library has.** `sxrv_viq.sv` reset the 4-bit generation counter
with `gen_ctr <= gen_ctr + 1`, i.e. an async reset that loads an *expression*. Yosys models
that as `$aldff` (async load), reported it as

```
Area for cell type $_ALDFFE_PNP_ is unknown!
```

and emitted eight "found logic loop" warnings around the same flops. No open standard-cell
library has an async-load flop, so the block could never be mapped. The intent was a free-
running tag counter, so the fix is a constant reset value:

```systemverilog
gen_ctr <= '0;   // was: 4'(gen_ctr + 1'b1)
```

The counter is still bumped on flush and on push, where the tag has meaning. All 56 directed
checks pass after the change.

**Register-file inference depends on the pass order.** `picorv32`'s register file only
appeared as 1 248 `edfxtp` enable-flops after `memory_map`; without it the flops were absent
from the area, which would have reported the core ~15 kGE light. This is a flow defect rather
than an RTL one, but it is the same class of error: a number that looks plausible and is
wrong.

## 11.8 What is blocked, and on what

| Item | Blocker | Workaround in the tree |
| --- | --- | --- |
| FPGA place-and-route / Fmax | no chip database in the image, and qemu for an amd64 binary | `--pnr --chipdb` implemented; recipe in `ppa/README.md`; run it on an x86 host or let `bbaexport.py` run overnight |
| CVA6 mapping | needs the file list plus include dirs, and tens of minutes | registry entry with the top and file list; next run |
| Generator cores (VexRiscv, rocket) | sbt download and Chisel compile inside the container | exact commands recorded in `cores.json` |
| Power | no switching activity, no SPEF | deliberately out of scope: the model's power numbers stay predictive, and this report does not pretend otherwise |
| Multi-PDK comparison | gf180 and IHP runs on the medium blocks | the flow is parameterised; `--pdk gf180` is a flag, not a port |

## 11.9 What changed in the tree

`ppa/` is new: `containers/` (image pins and their rationale), `tools/run.sh` (the
host/container dispatcher), `tools/fetch_pdks.sh`,
`tools/library_area.py`, `tools/inventory.py`, `tools/check_results.py`, `flows/asic_ppa.py`,
`flows/fpga_ppa.py`, `flows/riscv_core.py`, `cores/cores.json`,
`constraints/sxrv_fpga.xdc`, `results/` (committed) and `logs/` (git-ignored).
`make ppa-pdks`, `ppa-asic`, `ppa-fpga`, `ppa-cores`, `ppa-inventory` and `ppa-check` drive
them; none is part of `make check`, which must keep working on a machine with neither docker
nor the suite. Every results row carries the toolchain that produced it, so the CSVs hold
both and a regression in either is visible.

One RTL change: the generation counter reset in `sxrv_viq.sv` (§11.7). One flow change:
`make check` still passes, and `make ppa-check` cross-checks the committed CSVs against the
budget without needing a container.
