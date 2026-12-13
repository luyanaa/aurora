# Coefficient sensitivity

> GENERATED FILE — DO NOT EDIT. Regenerate with `make generator`, which runs
> `generator/sxrvgen (python -m sxrvgen emit)` from `generator/config/baseline.json`
> (design point 'SX-RV baseline', fingerprint `dea6529a65083e73`).

Numbers come from the vendored quantitative model in `generator/engine`; see
`generator/engine/PROVENANCE.md` for its sources and known limitations.

## Sensitivity of the baseline to model coefficients and design knobs

| perturbation | area mm² | power W | achieved GFLOPS | Δarea | Δpower | Δachieved |
|---|---|---|---|---|---|---|
| UTILIZATION -25% | 68.1 | 59.1 | 90.1 | -24.0% | -0.4% | +0.0% |
| UTILIZATION +25% | 111 | 59.6 | 90.1 | +24.0% | +0.4% | +0.0% |
| SRAM_REALIZATION 0.70 → 0.50 | 108 | 59.5 | 90.1 | +20.5% | +0.4% | +0.0% |
| POWER_REALIZATION 2.0 → 1.0 | 89.6 | 55.8 | 90.1 | +0.0% | -6.0% | +0.0% |
| POWER_REALIZATION 2.0 → 3.0 | 89.6 | 62.9 | 90.1 | +0.0% | +6.0% | +0.0% |
| die_overhead ×0.8 | 72.4 | 59.1 | 90.1 | -19.2% | -0.3% | +0.0% |
| die_overhead ×1.2 | 107 | 59.5 | 90.1 | +19.2% | +0.3% | +0.0% |
| f_dff 0.38 → 0.30 | 84.8 | 59.3 | 90.1 | -5.3% | -0.1% | +0.0% |
| f_dff 0.38 → 0.46 | 94.4 | 59.4 | 90.1 | +5.3% | +0.1% | +0.0% |
| freq derate -0.10 | 89.6 | 57.1 | 62.0 | +0.0% | -3.7% | -31.2% |
| freq derate +0.10 | 89.6 | 61.5 | 118 | +0.0% | +3.7% | +31.3% |
| target B/FLOP ×4 (still compute-bound) | 89.6 | 59.3 | 90.1 | +0.0% | +0.0% | +0.0% |
| memory 4 → 1 unit at 2.0 B/FLOP | 86.9 | 20.9 | 54.4 | -3.0% | -64.7% | -39.6% |

_Two coefficients carry area (UTILIZATION, die_overhead), and two carry power (POWER_REALIZATION, memory). Performance moves only with the frequency derate: at 4.83 B/FLOP the baseline is compute-bound, so a higher bandwidth target is free until the memory is starved._
