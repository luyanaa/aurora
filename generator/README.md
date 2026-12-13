# generator — the SX-RV analyzer and config generator

Two layers, one direction of dependency:

```
engine/     the vendored quantitative model: nodes, DRAM, blocks, interconnect,
            system evaluation, Pareto helpers. Pure standard library, no formatting,
            no knowledge of any study. Vendored unchanged from the draft that
            produced the published anchors — see engine/PROVENANCE.md.
sxrvgen/    the analyzer: DesignPoint (the source of truth), the six studies,
            table rendering, the emitters, the drift check, the CLI.
```

`engine` never imports `sxrvgen`. `sxrvgen` never hard-codes a process density, a DRAM
energy or a routing factor — those live in `engine` with their evidence labels.

## Run it

```
make generator     # rewrite rtl/sxrv/sxrv_config.svh and reports/generated/*
make gen-check     # fail if either is stale, or if an anchor drifts
make gen-test      # 15 unit tests: anchors, baseline, determinism, drift, round-trip
```

Directly, with the same effect:

```
PYTHONPATH=generator python3 -m sxrvgen all
PYTHONPATH=generator python3 -m sxrvgen anchors          # markdown to stdout
PYTHONPATH=generator python3 -m sxrvgen baseline
PYTHONPATH=generator python3 -m sxrvgen sweep-nodes --quick
PYTHONPATH=generator python3 -m sxrvgen sweep-memory
PYTHONPATH=generator python3 -m sxrvgen pareto --quick
PYTHONPATH=generator python3 -m sxrvgen sensitivity
PYTHONPATH=generator python3 -m sxrvgen emit --out /tmp/tables
PYTHONPATH=generator python3 -m sxrvgen check --config generator/config/baseline.json
```

`--config` accepts any design-point JSON; `--reports` and `--header` redirect the
outputs, which is how the tests exercise the emitters without touching the tree.

## Change the design, not the generated files

1. Edit `config/baseline.json` (or pass `--config`).
2. `make generator`.
3. Review the diff: the header, `reports/generated/*`, and the fingerprint banner.

The RTL includes the header from `rtl/sxrv/sxrv_config.svh`; `rtl/sxrv` is on the
Verilator include path in the Makefile. A stale header fails `make check` rather than
silently disagreeing with the model.

## Adding a study

Write a function in `sxrvgen/studies.py` that takes a `DesignPoint` and returns
`list[Table]`, register it in `sxrvgen/cli.py` (`STUDIES` and `STUDY_NAMES`), and add a
title to `emit.STUDY_TITLES` plus its place in `emit.STUDY_ORDER`. The drift check picks
it up automatically because it iterates the study registry rather than a hard-coded list.

## What lives where

| Path | Meaning |
| --- | --- |
| `config/baseline.json` | the design point: 25 fields, the one place a size is decided |
| `engine/` | numbers and their evidence; do not edit to make a result come out |
| `sxrvgen/schema.py` | `DesignPoint`, `validate()`, `to_config()`, `metrics()` |
| `sxrvgen/studies.py` | anchors, baseline, node sweep, memory sweep, Pareto, sensitivity |
| `sxrvgen/emit.py` | header and report writers, `check_header`, `check_reports` |
| `tests/test_generator.py` | the contract: anchors reproduce, emitters are deterministic |
