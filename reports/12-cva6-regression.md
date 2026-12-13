# 12 — Regressing the dependency: does the pinned CVA6 still build, elaborate and boot?

> **Scope.** This report covers `regression/`: the driver, the nine stages it runs against the
> pinned CVA6 commit, the numbers those stages produced on this host, and the three findings
> that only a real run could produce — a Verilator version skew that shows up as lint drift, a
> newlib whose `printf` traps on a TestHarness that models no M-mode syscall, and the reason
> the simulation target is not the target the overlay patches.

## 12.1 What `make check` cannot see

`make check` verifies what this repository *contains*: 56 directed checks, the two directed
testbenches, the area budget, six anchor points into the CVA6 overlay, and that
`reports/generated/` matches the design point. Every one of those checks reads this
repository's own files.

The CVA6 submodule is a different object. It is 75 MB of upstream RTL, pinned at
`b5bb9983a` ("Hold the shared TLB lookup in the cycle the walker writes it"), and the overlay
in `rtl/cva6/` binds to it at six anchor points — module names, port names, and line numbers.
A regression run answers three questions no static check can:

1. Does the pinned commit still exist, resolve, and pass its own toolchain checks?
2. Does it elaborate as a full AXI SoC, or does the RTL only *look* complete?
3. Does software start and terminate on it, i.e. is the tohost/HTIF path alive?

Question 3 is the important one. A vector unit that is fed by a core that cannot retire a
`printf`-free program is not a research vehicle; the failure surfaces weeks later as a
"vector bug".

## 12.2 Runs on a copy, never on `deps/`

CVA6's flows write inside their own tree: `cook.py git-dependencies` clones three external test
suites and applies patches to submodules, and every recipe writes `build/` at the tree root.
Two consequences settled the design:

* **The submodule stays pristine.** The regression copies `deps/cva6` to `build/cva6/tree` at
  the same commit and runs there. If the flows patched `deps/cva6`, the six overlay anchors —
  which are line numbers inside those files — would drift, and `make check` would report a
  broken overlay caused by an unrelated regression run. The driver asserts that the copy's
  `HEAD` equals the submodule's `HEAD` before anything else, so a stale copy is a red stage,
  not a silent one.
* **Everything the runs produce is git-ignored.** `build/` holds 3.0 GB after
  `git-dependencies`; `regression/logs/` holds the raw output of each stage. Only
  `regression/results/cva6-regression.{json,md}` is kept, because it is small, and because a
  result table with no log to back it is a claim, not evidence.

## 12.3 Two targets, because two questions have different answers

The Verilator TestHarness recipe refuses any target that is not `hier: axi`, and it says so
before building anything:

```
cv32a60x has hier 'obi' (cva6_example_obi) …: this recipe only supports ['axi']
```

That splits the regression in two, and the split is worth stating as a rule:

| Question | Target | Why that one |
| --- | --- | --- |
| Does the pinned core still parse and lint? | `cv32a60x` | the official embedded configuration; lint needs no testbench |
| Does it elaborate and boot? | `profile_perf32_axi` | the target the tree's own CI smoke uses — same target, same testlist, same two runs |

Matching CI matters more for the second row than matching the overlay's `cv32a60x`, because a
regression that disagrees with upstream's smoke cannot tell "we broke it" from "it was never
green". The eleven `summit_*` AXI configurations that do declare `Cvxif: X` — the closest
thing to what our overlay needs — are discussed in §12.7; they elaborate but do not pass this
smoke, so they sit in the fallback list rather than in the default path.

## 12.4 The stages, with the numbers this host produced

| Stage | Command | Status | Time | What would make it red |
| --- | --- | --- | --- | --- |
| `env` | `git rev-parse`, `verilator --version`, `gcc --version` | ok | 0 s | tree and submodule commits disagree; a tool missing |
| `config` | render `compiler.yml` / `techno.yml` from templates | ok | 0 s | template substitution fails |
| `deps` | `cook.py git-dependencies` | ok | 1 s warm, 207 s cold | a submodule patch cannot be applied |
| `self-check` | `cook.py self-check` | ok (informational) | 4 s | the open tools this run needs are absent |
| `spike` | `tools/spike/bin/spike --version` + four libraries | ok | 0 s | fesvr/riscv/disasm/yaml-cpp missing: the harness links all four |
| `sw-hello` | `cook.py hello-world -t cv32a60x -c gcc-15` | ok | 2 s | the xpack toolchain cannot link for `rv32imc` |
| `lint` | `cook.py rtl-lint -t cv32a60x` | ok | 8 s | slang or Verilator *errors*; deviations outside warnings |
| `sim-comp` | `cook.py verilator-testharness-comp -t profile_perf32_axi` | ok | 165 s | elaboration fails |
| `sw-sim` | `cook.py sw-compile-testlist -l testlist_verilator_testharness_smoke.yaml` | ok | 2 s | the two smoke programs do not link |
| `sim-run` | `cook.py verilator-testharness-run -n hello-{original,uart}_0` | ok, one known | 52 s | a run whose signature is not the expected one |
| `anchors` | `scripts/check_anchors.py` | ok | 0 s | an overlay anchor line moved |

Cold, on 2 cores: 425 MB toolchain download, a Python venv, 3.0 GB of submodules, a SPIKE
build (~25 min), the elaboration (~3 min). Warm, the whole run is under four minutes, which is
the reason it can be run on every change to the overlay rather than on releases.

The lint row is the first finding. `rtl-lint` compares the warnings of each rule against
`config/target/<target>/expected_lint.yml`, and the counts move with the Verilator version:
the tree was baselined with 5.050, this host has 5.032 (`Debian 5.032-1+b2`). Result: 0 slang
errors, 0 Verilator errors, 101 warnings, and exactly two rules off baseline — `ASCRANGE`
5 → 7 and `SELRANGE` 52 → 54. The driver therefore does not treat a non-zero exit as failure
when, and only when, the error counts are zero *and* every deviating row is severity
`warning`. The detail line carries the drift so it stays visible:

```
[lint] ok: 8s, 0 errors, 2 warning-count drifts vs baseline (host Verilator):
       ASCRANGE 7 (Count changed from 5 to 7), SELRANGE 54 (Count changed from 52 to 54)
```

If an error appeared, or a `severity: error` row drifted, the same code path reports `failed`.

## 12.5 The `sim-run` row: one pass, one documented trap

The TestHarness prints its verdict instead of returning it — the model exits 0 whatever the
program did — so the driver reads `*** SUCCESS ***` from the harness log and, for the UART
variant, the greeting from the run directory's own `testharness.log`:

| Run | Cycles | Verdict | Detail |
| --- | --- | --- | --- |
| `hello-uart_0` | 1 764 | pass | writes to the UART MMIO, prints `0: Hello World !`, exits with tohost 0 |
| `hello-original_0` | 2 176 | known | traps and exits with tohost 1337: `printf` → `malloc` → `_sbrk` → `ecall` |

The second row is a toolchain fact, not an RTL defect, and it took three runs to pin down:

1. The RVFI trace of the failing run ends at `handle_trap`, which is the *weak default* in
   `verif/tests/custom/common/syscalls.c:123` — `tohost_exit(1337)`. So the core did not
   crash; it took a trap.
2. Searching the same trace for the instruction `0x00000073` finds exactly one occurrence,
   one cycle before the trap entry: an `ecall`, with `mcause = 11` (environment call from
   M-mode).
3. `hello_world.c` only calls `printf`. On this toolchain (xpack GCC 15.2.0, `riscv-none-elf-`)
   the newlib `printf` reaches `malloc`, and libgloss answers `_sbrk` with an `ecall`. The
   TestHarness models the HTIF `tohost`/`fromhost` protocol and a JTAG debug module; it has no
   M-mode syscall handler, so the trap is correct behaviour for the RTL and wrong behaviour for
   the program.

Upstream CI passes the same test because its toolchain is
`riscv32-embecosm-ubuntu2204-gcc13.2.0`, whose newlib keeps `printf` inside its static buffer
and never asks for heap. That toolchain is **x86_64 only**, and this host is arm64, so the
difference cannot be removed without emulation. The driver therefore records the failure as
`known` — and asserts its exact signature: `hello-original*`, `tohost = 1337`, and an
`ecall` present in the trace. A different tohost, a hang, or a missing `ecall` fails the stage.
A `known` row is not a skipped row: a skip asserts nothing, this asserts the cause.

`hello-uart_0` is the row that makes the smoke worth running: it proves instruction fetch,
the ALU, load/store, the AXI SoC, the UART, and the tohost exit path all work on the pinned
commit, on this host, with the tools that are actually available here.

## 12.6 Three prerequisites the tree assumes and does not install

All three cost one failed run each, and all three are now in `regression/README.md`:

* **`device-tree-compiler`.** SPIKE's `configure` stops with `configure: error:
  device-tree-compiler not found`, although the build then uses the in-tree `libfdt` and never
  invokes `dtc`. The failure is a `configure:` line, not a compile error, which makes it look
  like a source problem.
* **`help2man`, `libboost-system-dev`, `libboost-regex-dev`.** SPIKE installs a man page and
  builds an interactive mode. With only `libboost-dev` (the default on a lean image),
  `configure` reports "Could not find a version of the Boost::Asio library" *after* printing
  that boost ≥ 1.53 was found — the two lines contradict each other, and the second one is the
  one that matters.
* **`svdpi.h`.** It comes from Verilator, not from a package: SPIKE's fesvr DPI object
  compiles against `$VERILATOR_INSTALL_DIR/share/verilator/include/vltstd/svdpi.h`. The driver
  derives that prefix from the `verilator` binary it will also use for the RTL, so the two
  halves of the flow cannot silently disagree; hard-coding `/usr` would break the moment the
  RTL side moved to `~/oss-cad-suite`.

There is also a trap in SPIKE's own install script: `install-spike.sh` skips `configure`
whenever a `config.log` is lying in its build directory. An interrupted run therefore leaves
the next run compiling nothing, failing on `No rule to make target 'yaml-cpp-static'` — a
message that has nothing to do with the real cause. `prepare_spike()` deletes that directory
when `tools/spike/lib/libspike.so` is absent, which is the difference between one retry and a
dead end.

## 12.7 The gap that matters for SX-RV, stated plainly

The overlay plugs into CVA6's CV-X-IF port; the smoke target, `profile_perf32_axi`, does not
declare `Cvxif: X`. The regression therefore proves that the pinned commit elaborates and
boots, but not that its CV-X-IF path is exercised. That gap was probed, and the probe is
recorded here rather than hidden:

* Eleven AXI targets do declare `Cvxif: X`. `summit_pizpalue` (RV32, C, M+U, no MMU) is the
  closest to `cv32a60x`; `summit_matterhorn` (RV64, MSUH, MMU+STLB) is the only AXI+Cvxif+MMU
  configuration.
* Both **elaborate** (165–199 s, same warnings as the profile target), so the port itself is
  structurally sound at this commit.
* Neither passes the bare-metal smoke: `summit_pizpalue` reproduces the same `tohost = 1337`
  trap of §12.5 — the failure follows the *software*, not the configuration — and
  `summit_matterhorn` traps at the first instruction of `main` under both the RTL **and** the
  vendored SPIKE. When reference model and RTL agree on a trap, the program is wrong for the
  model, not the other way round.

The honest conclusion: at this commit the CV-X-IF-carrying configurations are *elaboration
targets*, not *boot targets*. The place to prove the CV-X-IF path is our own overlay
testbench (`rtl/cva6/`, 56 directed checks) and, once the sequencer is wired, a directed test
that issues `x_issue_req` from real software. That is the next regression to add, and it does
not exist yet.

## 12.8 What is still not covered

| Not covered | Why | What it would cost |
| --- | --- | --- |
| UVM testbench (`uvmt_cva6_tb`) | needs Questa / VCS / Xcelium; 41 vendor tools absent by design | a licence |
| SPIKE tandem verification | off by default, needs a per-test `spike.yaml` ISA match | rewriting the target's ISA files for every test |
| `riscv-tests`, `riscv-compliance`, `riscv-arch-test` | cloned by `git-dependencies` but not driven | one more stage and ~1 h of simulation |
| Gate-level and synthesis of CVA6 | that is `ppa/` (`make ppa-cores`), not this run | — |
| Verilator 5.050 as the tree expects | building it needs cmake plus network, ~20 min | a cleaner lint baseline |

The last row is the one to fix first if the lint noise becomes annoying: with 5.050 installed,
the two drifting rules would return to baseline and the lint stage could go back to being a
plain exit-code check.

## 12.9 What the run changes in the plan

Three items move from "assumed" to "known":

1. **The pin is real.** `b5bb9983a` resolves, patches its submodules, elaborates as a full AXI
   SoC and boots a program on this host. The overlay's six anchors point into a commit that is
   still alive.
2. **The Verilator in this environment is one minor version behind the tree's expectation, and
   that is survivable.** It costs two warning-count drifts and nothing else — no elaboration
   failure, no functional difference in the two runs.
3. **The scalar-side software stack has one hole: M-mode syscalls.** Any future SX-RV test
   that uses `printf` through `malloc` will trap for the same reason `hello-original_0` does.
   Test programs must either stay inside the static buffers, use the UART directly, or bring
   their own `_sbrk`. This belongs in the verification chapter (`reports/08`), next to the
   P0 exit criterion, because it decides how test software is written — not as an
   afterthought when the first kernel fails.
