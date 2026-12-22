# Generated reports

> GENERATED FILE — DO NOT EDIT. Regenerate with `make generator`, which runs
> `generator/sxrvgen (python -m sxrvgen emit)` from `generator/config/baseline.json`
> (design point 'SX-RV baseline', fingerprint `ec52d469db516817`).

Numbers come from the vendored quantitative model in `generator/engine`; see
`generator/engine/PROVENANCE.md` for its sources and known limitations.


## Anchor status

All anchors reproduce inside their tolerance.

## Files

| study | markdown | tables |
|---|---|---|
| anchors | [`anchors.md`](anchors.md) | `csv/anchors.csv`, `csv/ve10-breakdown.csv` |
| baseline | [`baseline.md`](baseline.md) | `csv/baseline.csv`, `csv/baseline-area.csv`, `csv/baseline-power.csv`, `csv/baseline-notes.csv` |
| node-sweep | [`node-sweep.md`](node-sweep.md) | `csv/node-sweep.csv` |
| memory-sweep | [`memory-sweep.md`](memory-sweep.md) | `csv/memory-sweep.csv` |
| pareto | [`pareto.md`](pareto.md) | `csv/pareto.csv`, `csv/pareto-by-node.csv` |
| sensitivity | [`sensitivity.md`](sensitivity.md) | `csv/sensitivity.csv` |

## Key figures

| quantity | value |
|---|---|
| die area | 89.6 mm² |
| die power | 59.3 W |
| peak | 90.1 GF |
| achieved | 90.1 GF |
| B/FLOP | 4.83 |
| frequency | 1.41 GHz |
