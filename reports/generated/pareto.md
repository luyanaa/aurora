# Pareto front

> GENERATED FILE — DO NOT EDIT. Regenerate with `make generator`, which runs
> `generator/sxrvgen (python -m sxrvgen emit)` from `generator/config/baseline.json`
> (design point 'SX-RV baseline', fingerprint `ec52d469db516817`).

Numbers come from the vendored quantitative model in `generator/engine`; see
`generator/engine/PROVENANCE.md` for its sources and known limitations.

## Pareto front: area, power, cost minimised, achieved GFLOPS maximised

| node | cores × lanes | memory | die mm² | die W | GFLOPS | USD | B/FLOP |
|---|---|---|---|---|---|---|---|
| 5nm | 8×32 | GDDR7-32000×4 | 136 | 65.3 | 852 | 42.4 | 0.51 |
| 7nm | 8×32 | GDDR7-32000×4 | 180 | 70.5 | 803 | 39.1 | 0.54 |
| 5nm | 8×16 | GDDR7-32000×2 | 71.4 | 33.5 | 426 | 20.7 | 0.51 |
| 5nm | 4×32 | GDDR7-32000×2 | 76.5 | 32.9 | 426 | 22.3 | 0.51 |
| 7nm | 8×16 | GDDR7-32000×2 | 93.6 | 36.4 | 401 | 18.6 | 0.54 |
| 7nm | 4×32 | GDDR7-32000×2 | 101 | 35.5 | 401 | 20.1 | 0.54 |
| 5nm | 4×16 | GDDR6-16000×2 | 45.0 | 24.7 | 213 | 12.7 | 0.51 |
| 5nm | 2×32 | GDDR6-16000×2 | 47.6 | 24.4 | 213 | 13.4 | 0.51 |
| 7nm | 4×16 | GDDR6-16000×2 | 58.2 | 26.2 | 201 | 11.1 | 0.54 |
| 7nm | 2×32 | GDDR6-16000×2 | 61.8 | 25.7 | 201 | 11.9 | 0.54 |
| 5nm | 2×16 | GDDR5X-11000×2 | 31.8 | 22.6 | 106 | 8.81 | 0.70 |
| 5nm | 1×32 | GDDR5X-11000×2 | 33.1 | 22.5 | 106 | 9.18 | 0.70 |
| 5nm | 2×16 | DDR5-6400×2 | 33.4 | 13.3 | 106 | 9.27 | 0.82 |
| 5nm | 1×32 | DDR5-6400×2 | 34.7 | 13.2 | 106 | 9.64 | 0.82 |
| 7nm | 2×16 | GDDR5X-11000×2 | 40.5 | 23.4 | 100 | 7.61 | 0.75 |
| 7nm | 1×32 | GDDR5X-11000×2 | 42.3 | 23.1 | 100 | 7.96 | 0.75 |
| 7nm | 2×16 | DDR5-6400×2 | 42.3 | 14.1 | 100 | 7.96 | 0.87 |
| 7nm | 1×32 | DDR5-6400×2 | 44.1 | 13.8 | 100 | 8.31 | 0.87 |
| 5nm | 1×16 | GDDR5-6000×2 | 25.2 | 16.9 | 53.2 | 6.93 | 0.77 |
| 5nm | 1×16 | DDR5-6400×2 | 26.8 | 12.4 | 53.2 | 7.38 | 1.63 |
| 7nm | 1×16 | GDDR5-6000×2 | 31.7 | 17.2 | 50.2 | 5.89 | 0.81 |
| 7nm | 1×16 | DDR5-6400×2 | 33.5 | 12.8 | 50.2 | 6.23 | 1.73 |
| 10nm | 1×16 | GDDR5-6000×2 | 44.2 | 17.8 | 47.1 | 5.86 | 0.87 |
| 10nm | 1×16 | DDR5-6400×2 | 46.2 | 13.3 | 47.1 | 6.13 | 1.85 |

_5376 evaluated, 2809 feasible, 43 on the front._

## Front points per node

| node | front points | best GFLOPS |
|---|---|---|
| 32/28nm | 0 | 0 |
| 22nm | 1 | 10.8 |
| 16/14nm | 6 | 45.1 |
| 10nm | 6 | 47.1 |
| 7nm | 15 | 803 |
| 5nm | 15 | 852 |
