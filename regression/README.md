# regression — running the things this repository depends on

`make check` verifies what this repository *contains*: lint, the two directed testbenches,
the area budget, the six CVA6 anchor points, and that `reports/generated/` matches the design
point. It cannot verify the things this repository *depends on*, and those are where a
silent breakage would hurt most: the pinned CVA6 submodule, the open toolchains, and the PDK
libraries.

This directory holds those runs. They are slower than `make check` by orders of magnitude and
need network access the first time, so none of them is in `check`.

| Run | What it proves | Time (cold) |
| --- | --- | --- |
| [`cva6/`](cva6/) | the pinned CVA6 commit still lints, compiles software, elaborates as an AXI SoC and passes the two-program TestHarness smoke | ~45 min, of which ~25 min is SPIKE |
| `make ppa-asic` (see [`ppa/`](../ppa/)) | the SX-RV RTL still maps to a real cell library, in GE | ~10 min |
| `make ppa-check` | the committed PPA results are consistent with the area budget | seconds |

## Conventions

* **Runs never touch what is checked in.** The CVA6 regression works on a copy at the same
  commit (`build/cva6/tree`) because CVA6's own flows patch their submodules and write
  `build/` inside the tree; the submodule itself stays pristine so the overlay anchors keep
  their line numbers.
* **Every run is dated and kept.** `results/<name>.json` plus a `.md` table, and the raw
  output of each stage in `logs/` (git-ignored, because it is large and machine-specific).
* **A skipped stage is not a pass.** The drivers record `skipped` with the reason (no venv,
  no toolchain, `--skip`), and the summary line only says PASS when nothing failed *and*
  nothing was skipped.
* **A `known` row asserts a cause, not an excuse.** One TestHarness run fails on this host for
  a reason outside the RTL (a newlib `ecall` the harness does not model). It is recorded as
  `known` only when the failure matches an exact signature — program name, `tohost = 1337`, and
  an `ecall` in the RVFI trace. A different tohost, a hang, or a missing `ecall` fails the
  stage. See [`reports/12`](../reports/12-cva6-regression.md) §12.5.

## Reproducing from a fresh clone

```
make regress-cva6-prepare     # 425 MB toolchain, Python venv, CVA6 submodules, SPIKE
make regress-cva6             # env, config, deps, self-check, spike, sw-hello,
                              # lint, sim-comp, sw-sim, sim-run, anchors
```

Two targets, on purpose: `cv32a60x` is the lint target (official, embedded, `hier: obi`), and
`profile_perf32_axi` is the simulation target (the Verilator TestHarness only exists for AXI,
and that is the one the tree's own CI smoke uses). `reports/12` explains the split and what the
`known` row of `hello-original_0` means.

`regress-cva6-prepare` is idempotent: it skips whatever is already there. The toolchain is
xpack `riscv-none-elf-gcc` 15.2.0-1 for linux-arm64; on another host, change `TOOLCHAIN_URL`
in `cva6/run.py`, or point `TOOLCHAIN` at an existing installation.

### Host packages the prepare step does not install

CVA6's own scripts assume these are already on the machine; `regress-cva6-prepare` reports
which one is missing and stops, rather than installing system packages behind your back.
On Debian/Ubuntu:

```
sudo apt-get install -y device-tree-compiler help2man \
                        libboost-system-dev libboost-regex-dev
```

* `device-tree-compiler` — SPIKE's `configure` refuses to run without `dtc`, even though the
  build then uses the in-tree `libfdt`. The failure is a `configure:` line, not a C error.
* `help2man` — SPIKE installs a man page.
* `libboost-system-dev`, `libboost-regex-dev` — SPIKE's interactive mode. Its `configure`
  reports "Could not find a version of the Boost::Asio library" when only the headers
  (`libboost-dev`) are present, which is the default on a lean image.
* `svdpi.h` comes from Verilator, not from a package of its own: SPIKE's fesvr DPI layer
  compiles against `$VERILATOR_INSTALL_DIR/share/verilator/include/vltstd/svdpi.h`. The
  driver derives that prefix from the `verilator` it will also use for the RTL, so the two
  halves cannot silently disagree.

One trap worth knowing: SPIKE's `install-spike.sh` skips `configure` whenever a `config.log`
is already in its build directory, so an interrupted run leaves the next run compiling
nothing. `prepare_spike()` deletes that directory when `tools/spike/lib/libspike.so` is
absent, which is the difference between one retry and a dead end.

