# CVA6 regression

Lint target `cv32a60x`, simulation target `profile_perf32_axi`, commit `b5bb9983a`.

| stage | status | detail |
|---|---|---|
| env | ok | cva6 b5bb9983a, Verilator 5.032 2025-01-01 rev (Debian 5.032-1+b2), riscv-none-elf-gcc (xPack GNU RISC-V Emb |
| config | ok | CONFIG_DIR=/home/debian/aurora/build/cva6/config |
| deps | ok | 1s, log cva6-deps.log |
| self-check | ok | 5 tools found, 37 absent (vendor EDA), rc=0; Verilator expects 5.050 |
| spike | ok | spike 1.1.1-dev b137fd2, fesvr/riscv/disasm/yaml-cpp present |
| sw-hello | ok | 1s, log cva6-sw-hello.log |
| lint | ok | 8s, 0 errors, 2 warning-count drifts vs baseline (host Verilator): ASCRANGE 7 (Count changed from 5 to 7), SELRANGE 54 (Count changed from 52 to 54); log cva6-lint.log |
| sim-comp | ok | profile_perf32_axi, 173s, log cva6-sim-comp.log |
| sw-sim | ok | profile_perf32_axi, 2s, 2 programs from testlist_verilator_testharness_smoke.yaml |
| sim-run | ok | profile_perf32_axi, 53s, hello-original_0: known; hello-uart_0: pass |
| anchors | ok | 0s, log cva6-anchors.log |

| TestHarness run | status | detail |
|---|---|---|
| hello-original_0 | known | 26s, known: printf -> _sbrk -> ecall, no M-mode syscall handler in the TestHarness (toolchain skew, see reports/12-cva6-regression.md) |
| hello-uart_0 | pass | 27s |

Overall: PASS (1 known toolchain skew: hello-original_0)
