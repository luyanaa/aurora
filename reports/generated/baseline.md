# Baseline design point

> GENERATED FILE — DO NOT EDIT. Regenerate with `make generator`, which runs
> `generator/sxrvgen (python -m sxrvgen emit)` from `generator/config/baseline.json`
> (design point 'SX-RV baseline', fingerprint `ec52d469db516817`).

Numbers come from the vendored quantitative model in `generator/engine`; see
`generator/engine/PROVENANCE.md` for its sources and known limitations.

## Design point

| item | value |
|---|---|
| name | SX-RV baseline |
| node | 16/14nm |
| cores | 4 |
| lanes | 8 |
| vlen_bits | 16384 |
| fma_per_lane | 1 |
| arch_vreg | 32 |
| phys_vreg | 192 |
| llc_mb | 16.0 |
| mem_gen | GDDR7-32000 |
| mem_units | 4 |
| mem_efficiency | 0.85 |
| scalar_kind | inorder |
| vec_ports | 2 |
| issue_width | derived: 1 |
| viq_depth | 16 |
| freq_derate | 0.32 |
| b_per_flop_req | 0.50 |
| s_and_v | 7 |
| vl_typical | 256 |
| scalar_time_fraction | 0.03 |
| dff_area_fraction | 0.38 |
| link_kind | none |
| dies | 1 |
| memory_sharing | private |
| sfu_mode | pwl |
| frequency, GHz | 1.41 |
| die area, mm² | 89.6 |
| die power, W | 59.3 |
| peak, GF | 90.1 |
| achieved, GF | 90.1 |
| B/FLOP | 4.83 |
| rho | 0.22 |
| required issue width | 1 |
| die yield | 92.4% |
| die cost, USD | 7.99 |

_Area reproduces reports/09 (89.6 mm²) exactly; power is within 1.6% of the 60.3 W quoted there, the difference being the scalar activity factor._

## Die area breakdown

| block | mm² | share |
|---|---|---|
| 向量逻辑 | 16.2 | 18.1% |
| 向量寄存器堆 | 1.94 | 2.2% |
| 标量核 | 4.16 | 4.6% |
| LLC | 20.7 | 23.1% |
| 内存 PHY | 3.60 | 4.0% |
| 布线与顶层 | 43.0 | 48.0% |
| total | 89.6 | 100.0% |

## Die power breakdown

| block | W | share |
|---|---|---|
| 向量动态 | 4.15 | 7.0% |
| 标量动态 | 2.66 | 4.5% |
| LLC 动态 | 0.30 | 0.5% |
| 内存 | 51.1 | 86.2% |
| 互连 | 0 | 0.0% |
| 静态 | 1.08 | 1.8% |
| total | 59.3 | 100.0% |

## Model notes

| note |
|---|
| 片内互连建模未开启（NoCConfig.enabled=False） |
| 单片瓶颈在内存带宽 |
