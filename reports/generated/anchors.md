# Anchor backtest

> GENERATED FILE — DO NOT EDIT. Regenerate with `make generator`, which runs
> `generator/sxrvgen (python -m sxrvgen emit)` from `generator/config/baseline.json`
> (design point 'SX-RV baseline', fingerprint `ec52d469db516817`).

Numbers come from the vendored quantitative model in `generator/engine`; see
`generator/engine/PROVENANCE.md` for its sources and known limitations.

## Anchor backtest

| anchor | quantity | model | measured | unit | residual | tolerance | verdict |
|---|---|---|---|---|---|---|---|
| Ara2 2 lane | vector + CVA6, kGE | 2291 | 2291 | kGE | +0.0% | 0.1% | pass |
| Ara2 4 lane | vector + CVA6, kGE | 3688 | 3688 | kGE | +0.0% | 0.1% | pass |
| Ara2 8 lane | vector + CVA6, kGE | 6768 | 6768 | kGE | -0.0% | 0.1% | pass |
| Ara2 16 lane | vector + CVA6, kGE | 14773 | 14773 | kGE | -0.0% | 0.1% | pass |
| Nanhu 14 nm | standard cells, mm² | 4.27 | 4.27 | mm² | -0.0% | 3.0% | pass |
| Nanhu 14 nm | SRAM, mm² | 1.72 | 1.70 | mm² | +1.0% | 3.0% | pass |
| Nanhu 14 nm | frequency, GHz | 1.32 | 1.30 | GHz | +1.5% | 3.0% | pass |
| Nanhu 14 nm | power, W | 5.01 | 5.00 | W | +0.3% | 20.0% | pass |
| SX-4 | peak, GF | 2.00 | 2.00 | GF | +0.0% | 1.0% | pass |
| SX-6 | peak, GF | 8.00 | 8.00 | GF | +0.0% | 1.0% | pass |
| SX-6 | die area, mm² | 424 | 432 | mm² | -1.9% | 3.0% | pass |
| SX-6 | memory bandwidth, GB/s | 34.0 | 32.0 | GB/s | +6.4% | 10.0% | pass |
| SX-8 | peak, GF | 16.0 | 16.0 | GF | +0.0% | 1.0% | pass |
| SX-9 | peak, GF | 102 | 102 | GF | +0.0% | 1.0% | pass |
| VE10 | peak, GF | 2150 | 2150 | GF | +0.0% | 1.0% | pass |
| VE10 | effective bandwidth, GB/s | 1213 | 1220 | GB/s | -0.5% | 10.0% | pass |
| VE10 | die area, mm² | 495 | 494 | mm² | +0.1% | 1.0% | pass |
| VE10 | card power, W | 175 | 210 | W | -16.6% | 20.0% | pass |

_Residual = (model - measured) / measured. Peak and bandwidth are reverse-engineered from published specifications, so their job is to catch arithmetic errors; area and frequency carry the real evidence._

## VE10 die decomposition

| block | area mm² | power W |
|---|---|---|
| 向量逻辑 | 186 | 0 |
| 向量寄存器堆 | 3.88 | 0 |
| 标量核 | 16.8 | 0 |
| LLC | 20.7 | 0 |
| 内存 PHY | 39.9 | 0 |
| 布线与顶层 | 227 | 0 |

_Explainable share of the 494 mm² die: 54%_
