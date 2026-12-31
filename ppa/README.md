# ppa — measured area, timing and FPGA fit for the SX-RV scaffold

Everything under `ppa/` answers one question the reports could not: **what does the RTL
actually cost?** The reports estimate; `generator/` predicts from a calibrated model;
this directory runs open-source tools over the real RTL and reports what came out.

Three toolchains do the work. None needs a licence:

| Toolchain | When | Why |
| --- | --- | --- |
| `~/oss-cad-suite` (host) | default when present | native aarch64 yosys 0.71 with the `slang` plugin: fastest, no docker, no image pull |
| `hpretl/iic-osic-tools` (container) | PDKs, OpenSTA, everything the host suite lacks | supplies sky130A / GF180MCU / IHP sg13g2 and the 0.68 baseline |
| `regymm/openxc7` (container) | Xilinx 7-series place and route | the only one with `nextpnr-xilinx`, and it is amd64 → qemu here |

The host suite has no PDKs, so `ppa/tools/fetch_pdks.sh` extracts the three Liberty files
once into `build/pdk/` (33 MB, git-ignored) and both backends then share them.

| Image | Role | Architecture here |
| --- | --- | --- |
| `hpretl/iic-osic-tools:latest` | yosys 0.68, slang, OpenROAD, OpenSTA, klayout, magic, netgen, ngspice, xschem, sbt, and the PDKs under `/foss/pdks` (sky130A, gf180mcuD, ihp-sg13g2) | aarch64 — native |
| `regymm/openxc7:latest` | yosys, nextpnr-xilinx, prjxray, the open Xilinx 7-series flow | amd64 — runs under **qemu** here, so it is slow |

## Quick start

```
ppa/tools/run.sh host 'yosys -V'                # oss-cad-suite, native
ppa/tools/run.sh iic  'yosys -V'                # IIC-OSIC-TOOLS container
ppa/tools/run.sh xc7  'nextpnr-xilinx --version'

ppa/tools/fetch_pdks.sh                         # one-off, extracts Liberty into build/pdk

python3 ppa/flows/asic_ppa.py                   # --toolchain auto|host|docker
python3 ppa/flows/fpga_ppa.py                   # 7 blocks, xc7 synthesis
python3 ppa/flows/riscv_core.py --list          # the RISC-V core registry
python3 ppa/flows/riscv_core.py --synth picorv32
python3 ppa/flows/vrf_area.py                   # the register file at map-able geometries
```

`--toolchain auto` (the default) picks the host suite when it exists and falls back to the
container. Results are keyed by `(block, pdk, toolchain)`, so both backends can be recorded
in the same CSV and compared; the two agreeing is itself a check on the flow.

Or through make: `make ppa-inventory`, `make ppa-asic`, `make ppa-fpga`, `make ppa-check`,
`make ppa-pdks`.
They are **not** part of `make check`: that target must keep working on a machine with no
docker and no PDKs.

## The flows

### `flows/asic_ppa.py` — gate-level area in GE

```
read_slang -> synth -flatten -> memory_map -> dfflibmap -> abc -liberty -> stat -liberty
```

Per block and PDK it reports cells, flops, µm², and **kGE** = area ÷ area of that
library's `nand2_1`. GE is the unit `rtl/area/area_budget.csv` and the generator already
use, so the comparison is apples to apples; the PDK's absolute area is not.

Two decisions worth knowing:

* **`read_slang`, not `read_verilog -sv`.** Yosys 0.68's native frontend cannot parse
  `sxrv_pkg.sv`: it rejects `return` inside a package function and rejects writes to
  packed-struct members (`d.op = ...`). The slang frontend in the same image parses the
  file unchanged. This was the first real finding of the PPA work — the RTL is legal
  SystemVerilog, and only one of the two frontends agrees.
* **`memory_map` before mapping.** Without it a register file can survive as `$mem`,
  which `stat -liberty` reports with *unknown* area. Silent under-counting is worse than
  a failed run.
* **The Liberty file the container reads.** The IIC image ships its libraries compressed
  (`*.lib.gz`), while the PDK table names plain `.lib` paths that do not exist inside the
  image any more, so the flow reads the repository's own extracted copy under
  `build/pdk` (the same library, mounted at `/work` in the container) when it is present
  and falls back to the table's path otherwise. Without this the docker path fails on
  `cannot find area of ... in ...lib`, which reads like a broken PDK and is not one.

### `flows/fpga_ppa.py` — Xilinx 7-series fit

Stage 1 (`synth_xilinx`) runs in the native image and answers "how many LUTs and flops".
Stage 2 (`nextpnr-xilinx`) runs in the OpenXC7 image and answers "what Fmax". Stage 2 is
opt-in because the image ships **no chip database** and this host emulates its amd64
build. Generate a database once with the recipe below, then:

```
python3 ppa/flows/fpga_ppa.py --pnr --chipdb build/ppa/xc7a35t.bin
```

Chip database (one-off, inside the OpenXC7 container):

```
pypy3 /nextpnr-xilinx/xilinx/python/bbaexport.py --device xc7a35tcsg324-1 \
      --bba /work/build/ppa/xc7a35t.bba
/nextpnr-xilinx/bbasm --l /work/build/ppa/xc7a35t.bba /work/build/ppa/xc7a35t.bin
```

`bbaexport.py` is pure Python and the database for a 35T part is large; under qemu expect
hours, not minutes. That is why the repository records the recipe and the synthesis
numbers, and marks place-and-route as not yet run on this host.

### `flows/sfu_options.py` — SFU VRF ports and coefficient-ROM options

`make ppa-sfu` prints the V0–V4 compare for the SFU VRF interface from measured
sky130 small-geometry slices (`results/sfu_vrf_small_sky130.csv`), an exact
conflict/arbitration model of the shipped bank hash, and the coefficient-ROM
shared/replicated/FP16-BF16-width/single-lookup comparison extrapolated from
`results/sfu_rom_small_sky130.csv` (32–256-entry slices, 32/64-bit entries,
1/2/4 lookup ports).  The full 2688/3456-entry std-cell synthesis does not
finish in a sitting; that inability is itself the SRAM-mapping argument.  The
script needs no docker or PDK at run time.

### `flows/asic_ppa_geometry.py` — the geometry sweep

`asic_ppa.py` answers "what does this block cost?".  A geometry sweep answers a different
question: "how does the block scale when its geometry changes?", and for the rename file and
the issue queue that question is the parameter `PHYS`, the number of physical vector
registers.  The rows live in their own file, `results/asic_ppa_geometry.csv`, with the
override in a `param` column, because a sweep is an experiment and the committed ledger
keeps the default-geometry rows:

```
    for pdk in sky130 ihp-sg13g2; do
      for blk in sxrv_rat sxrv_viq; do
        for n in 64 96 128 192; do
          python3 ppa/flows/asic_ppa.py --pdk $pdk --block $blk --param PHYS=$n \
              --toolchain host --no-merge
        done
      done
    done
    python3 ppa/flows/asic_ppa_geometry.py --csv ppa/results/asic_ppa_geometry.csv
```

The second command re-parses `logs/` and writes the table without spending another hour of
synthesis.  `--measure` re-synthesises instead.  `--no-merge` is what keeps the sweep out
of `results/asic_ppa.csv`.  The logs are not in the repository - `.gitignore` keeps
`ppa/logs/*.log` out as it does for every other flow - so the committed CSV is the sweep's
evidence.

### `flows/vrf_area.py` — the vector register file, small enough to map

`asic_ppa.py` cannot measure `sxrv_vrf`: `synth` does not finish 8 kbit of it and ABC dies on
4 kbit with four ports, so the ledger's `vrf_per_lane` row has always been a formula. This flow
holds storage at 2 kbit and sweeps the read ports (1/2/4) and banks (2/4/8), which separates the
storage cost from the cost of being a register file: one `dfxtp_1` is 5.33 GE, a read port is
about 5.2 kGE at that size, banks are free in area, and the fitted line is 20.3 kGE/kbit. The
extrapolation to the baseline geometry is an *extrapolation* and the flow prints it as one - the
depth-dependent part of the word mux cannot be mapped, so the line is a lower bound. Reports 15
section 15.81 uses it to show the ledger's VRF row is only meaningful as an SRAM macro.

### `flows/riscv_core.py` — the RISC-V core registry

`ppa/cores/cores.json` lists the candidate scalar cores with their *generator command*,
not just a repository link: VexRiscv and rocket-chip are Scala/Chisel generators, Ibex is
configured by FuseSoC, CVA6 by its config package. The registry records what has actually
been run — today `picorv32` is synthesised (the low bound and the flow's proof), CVA6 is
present in `deps/cva6` but not yet mapped, and the generator cores are documented with
their exact commands.

The point is the number the budget is weakest on: CVA6 at 904 kGE is labelled
*extrapolated* in `rtl/area/area_budget.csv`. A measured `picorv32` in the same units is
the first real data point on that line.

## Results

| File | Contents |
| --- | --- |
| `results/asic_ppa.csv` | block × PDK × toolchain: cells, flops, µm², GE, kGE, budget rows |
| `results/asic_ppa_geometry.csv` | the geometry sweep: block × PDK × parameter (`PHYS`), with the override in its own column |
| `results/vrf_area_sky130.csv` | the register-file geometry sweep: regs, elems, banks, ports, bits, kGE |
| `results/fpga_ppa_xc7a100t.csv` | block × toolchain: LUT/FF/CARRY4/BRAM and utilisation |
| `results/riscv_cores.csv` | core × PDK: cells, flops, µm², kGE |
| `results/toolchain.json` | what the host suite and each image provide, with versions and digests |

`logs/` holds the raw yosys/nextpnr output for every run; `--from-logs` re-parses it
without re-synthesising, which is how the numbers in the report were regenerated after a
parser fix.

## Adding a block or a PDK

* A block: add it to `BLOCKS` in `flows/asic_ppa.py` (top, sources, nearest budget row)
  and in `flows/fpga_ppa.py` (top, sources).
* A PDK: add an entry to `PDKS` with the Liberty path, the `nand2_1` cell name and its
  area, and the ABC delay target. Keep the delay target honest and documented: area at
  200 MHz in 130 nm says nothing about 1.41 GHz in 16 nm.

## What this does not do

* No place and route, no extraction, no SPEF: these are synthesis numbers.
* No clock-tree, no IO ring, no power grid. Area is standard-cell area only.
* No multi-clock or CDC analysis; every block here is single-clock on purpose.
