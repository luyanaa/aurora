# Memory generations at a fixed arithmetic ratio

> GENERATED FILE — DO NOT EDIT. Regenerate with `make generator`, which runs
> `generator/sxrvgen (python -m sxrvgen emit)` from `generator/config/baseline.json`
> (design point 'SX-RV baseline', fingerprint `ec52d469db516817`).

Numbers come from the vendored quantitative model in `generator/engine`; see
`generator/engine/PROVENANCE.md` for its sources and known limitations.

## Memory generations sized to 0.5 B/FLOP at 90 GF peak

| generation | devices | effective GB/s | PHY mm² | memory W | die W | B/FLOP achieved |
|---|---|---|---|---|---|---|
| SDRAM-100 | 67 | 45.6 | 134 | 146 | 155 | 0.51 |
| SDRAM-133 | 50 | 45.2 | 100 | 109 | 118 | 0.50 |
| DDR-266 | 25 | 45.2 | 50.0 | 87.4 | 96.1 | 0.50 |
| DDR-400 | 17 | 46.2 | 34.0 | 74.8 | 83.3 | 0.51 |
| DDR2-800 | 9 | 49.0 | 18.0 | 53.9 | 62.3 | 0.54 |
| DDR3-1600 | 5 | 54.4 | 10.0 | 30.3 | 38.6 | 0.60 |
| DDR4-3200 | 3 | 65.3 | 6.00 | 18.0 | 26.2 | 0.72 |
| DDR5-6400 | 2 | 87.0 | 4.00 | 10.9 | 19.0 | 0.97 |
| GDDR3-1600 | 9 | 49.0 | 8.10 | 52.7 | 60.9 | 0.54 |
| GDDR4-2400 | 6 | 49.0 | 5.40 | 37.2 | 45.4 | 0.54 |
| GDDR5-6000 | 3 | 61.2 | 2.70 | 23.1 | 31.2 | 0.68 |
| GDDR5X-11000 | 2 | 74.8 | 1.80 | 20.2 | 28.4 | 0.83 |
| GDDR6-16000 | 1 | 54.4 | 0.90 | 10.2 | 18.4 | 0.60 |
| GDDR7-32000 | 1 | 109 | 0.90 | 12.8 | 20.9 | 1.21 |
| HBM2-2000 | 1 | 218 | 6.66 | 10.4 | 18.6 | 2.41 |
| HBM3-6400 | 1 | 696 | 6.66 | 26.4 | 34.6 | 7.73 |

_Device count = ceil(required bandwidth / per-device effective bandwidth); PHY area uses the pad-pitch model, not a catalogue value._
