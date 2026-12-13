# Node sweep under a power budget

> GENERATED FILE — DO NOT EDIT. Regenerate with `make generator`, which runs
> `generator/sxrvgen (python -m sxrvgen emit)` from `generator/config/baseline.json`
> (design point 'SX-RV baseline', fingerprint `dea6529a65083e73`).

Numbers come from the vendored quantitative model in `generator/engine`; see
`generator/engine/PROVENANCE.md` for its sources and known limitations.

## Best configuration per node under 200 W and 858 mm² reticle

| node | cores × lanes | memory | die mm² | system W | achieved GFLOPS | system USD | B/FLOP | yield | binding constraint |
|---|---|---|---|---|---|---|---|---|---|
| 0.5um | — | — | — | — | infeasible | — | — | — | reticle: smallest die 30947 mm² (36.1×) |
| 0.35um | — | — | — | — | infeasible | — | — | — | reticle: smallest die 15114 mm² (17.6×) |
| 0.25um | — | — | — | — | infeasible | — | — | — | reticle: smallest die 7600 mm² (8.9×) |
| 0.18um | — | — | — | — | infeasible | — | — | — | reticle: smallest die 3942 mm² (4.6×) |
| 0.15um | — | — | — | — | infeasible | — | — | — | reticle: smallest die 2755 mm² (3.2×) |
| 0.13um | — | — | — | — | infeasible | — | — | — | reticle: smallest die 2096 mm² (2.4×) |
| 90nm | — | — | — | — | infeasible | — | — | — | reticle: smallest die 1121 mm² (1.3×) |
| 65nm | 1×16 | SDRAM-133×24 | 768 | 68.4 | 34.8 | 12.9 | 0.62 | 61% | — |
| 45nm | 2×32 | DDR2-800×16 | 818 | 131 | 156 | 23.2 | 0.56 | 59% | — |
| 32/28nm | 4×32 | DDR3-1600×16 | 698 | 145 | 328 | 37.7 | 0.53 | 60% | — |
| 22nm | 8×32 | DDR4-3200×16 | 835 | 160 | 688 | 77.6 | 0.51 | 55% | — |
| 16/14nm | 16×32 | GDDR7-32000×8 | 841 | 191 | 1442 | 136 | 0.60 | 51% | power |
| 10nm | 16×32 | DDR5-6400×24 | 549 | 186 | 1507 | 115 | 0.69 | 60% | power |
| 7nm | 16×32 | DDR5-6400×24 | 372 | 169 | 1606 | 97.9 | 0.65 | 68% | power |
| 5nm | 16×32 | DDR5-6400×24 | 284 | 159 | 1704 | 104 | 0.61 | 72% | — |

_21000 points evaluated. The power budget applies to the system (all dies); the reticle limit to one die. Rows marked 'reticle' have no die that fits the exposure field at any configuration tried, which is the old-node story the reports tell._
