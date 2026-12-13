# Provenance of the vendored engine

Source: the SX-RV quantitative drafts (`sxrv` package, draft v0.6), supplied as
`../sxrv` alongside this repository. Seven modules are vendored unchanged:

| Module | Contents |
| --- | --- |
| `params.py` | `Param(value, src, conf)` and the confidence taxonomy, log-log interpolation, power-law fit |
| `nodes.py` | 15 process nodes, 0.5 μm → 5 nm: logic/SRAM density, FO4, fmax, pad pitch, Vdd, cost per mm², node-dependent `die_overhead` |
| `memory.py` | 16 memory generations, SDRAM-100 → DDR5-6400 and GDDR7-32000: rate, width, banks, energy per bit, PHY area |
| `blocks.py` | Vector lane, scalar core, NoC, Prefill increment: kGE, bits, area, power; Ara2 anchor table |
| `interconnect.py` | Inter-die links: pins, packaging, board, crossbar cost, scaling efficiency |
| `system.py` | `SystemConfig` → `Metrics`: die and system area, power, bandwidth, ρ, yield, cost |
| `pareto.py` | Non-dominated sort, sweeps, iso-budget tables, multi-die expansion |

Deliberately **not** vendored: the experimental scripts (`pdk*.py`, `recheck*.py`,
`sim.py`, `validate_anchors.py`, `cli.py`). They are studies and scratch pads; the
new analysis layer re-implements the anchor backtest declaratively so that the
expected values, tolerances and provenance are data rather than print statements.

## Rules

1. **Numbers live here, not in the analyzer.** A study may not hard-code a process or
   memory constant; it must read `NODES`, `MEMGENS` or `blocks`.
2. **No silent edits.** A change to a vendored table must come with a note here and a
   re-run of `python -m sxrvgen check`, which asserts the anchor residuals.
3. **Keep the names.** The draft's `Param`, `SystemConfig`, `Metrics`, `evaluate`,
   `scan_min_unit` and friends are the public surface the reports quote.
4. **The engine never imports the analyzer.** The dependency is one-way, so the model
   can be replaced without touching the studies.

## Known limitations carried over

- Cost per mm² is the weakest table: anchors only at 28 nm and 5 nm.
- Vector kGE above 16 lanes is extrapolated (VE10 per-core gap of 1.59×).
- Memory energy per bit uses the full-channel convention; device-level figures from
  NVIDIA are not comparable and are not used as anchors.
- 0.5–0.18 μm densities are back-extrapolated; the NSPL PDK gives a lower bound only.
