"""Command line: ``python -m sxrvgen <command>``.

    anchors        backtest the model against published machines
    baseline       the design point in full, with area/power breakdowns
    sweep-nodes    best configuration per node under a power budget
    sweep-memory   memory generations sized to a target B/FLOP
    pareto         the area/power/cost Pareto front
    sensitivity    how far the answer moves when coefficients move
    emit           write the RTL header and reports/generated/*
    check          fail if the checked-in generated files are stale
    all            emit, then check

Study commands print markdown to stdout; ``--out DIR`` also writes the table set.
"""
from __future__ import annotations

import argparse
import pathlib
import sys

from . import emit, studies
from .schema import DesignPoint

ROOT = pathlib.Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = ROOT / "generator" / "config" / "baseline.json"
DEFAULT_REPORTS = ROOT / emit.REPORT_DIR
DEFAULT_HEADER = ROOT / emit.HEADER_PATH

STUDIES = {
    "anchors": studies.anchor_study,
    "baseline": studies.baseline_study,
    "sweep-nodes": studies.node_sweep,
    "sweep-memory": studies.memory_sweep,
    "pareto": studies.pareto_study,
    "sensitivity": studies.sensitivity_study,
}

# Report file stems differ from command names where the command takes arguments.
STUDY_NAMES = {
    "anchors": "anchors",
    "baseline": "baseline",
    "sweep-nodes": "node-sweep",
    "sweep-memory": "memory-sweep",
    "pareto": "pareto",
    "sensitivity": "sensitivity",
}


def load(path: pathlib.Path) -> DesignPoint:
    if path.exists():
        return DesignPoint.load(path)
    return DesignPoint()


def run_studies(dp: DesignPoint, quick: bool) -> tuple[dict[str, list], list[str]]:
    out: dict[str, list] = {}
    failures: list[str] = []
    for cmd, fn in STUDIES.items():
        if cmd == "anchors":
            tables, fails = fn()
            failures.extend(fails)
        elif cmd == "sweep-nodes":
            tables = fn(dp, quick=quick)
        elif cmd == "sweep-memory":
            tables = fn(dp)
        elif cmd == "pareto":
            tables = fn(dp, quick=quick)
        else:
            tables = fn(dp)
        out[STUDY_NAMES[cmd]] = tables
    return out, failures


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="sxrvgen", description=__doc__.splitlines()[0])
    ap.add_argument("command", choices=list(STUDIES) + ["emit", "check", "all"])
    ap.add_argument("--config", type=pathlib.Path, default=DEFAULT_CONFIG,
                    help="design-point JSON (default: generator/config/baseline.json)")
    ap.add_argument("--reports", type=pathlib.Path, default=DEFAULT_REPORTS)
    ap.add_argument("--header", type=pathlib.Path, default=DEFAULT_HEADER)
    ap.add_argument("--out", type=pathlib.Path, default=None,
                    help="write the study tables here as well")
    ap.add_argument("--quick", action="store_true", help="coarser sweeps")
    args = ap.parse_args(argv)

    dp = load(args.config)

    if args.command in STUDIES:
        if args.command == "anchors":
            tables, failures = STUDIES[args.command]()
        elif args.command in ("sweep-nodes", "pareto"):
            tables = STUDIES[args.command](dp, quick=args.quick)
            failures = []
        else:
            tables = STUDIES[args.command](dp)
            failures = []
        print(emit.render_report(STUDY_NAMES[args.command], tables, dp))
        if args.out:
            for p in emit.write_study(args.out, STUDY_NAMES[args.command], tables, dp):
                print(f"wrote {p}", file=sys.stderr)
        for f in failures:
            print(f"ANCHOR FAILURE: {f}", file=sys.stderr)
        return 1 if failures else 0

    if args.command in ("emit", "all"):
        tables, failures = run_studies(dp, args.quick)
        args.header.parent.mkdir(parents=True, exist_ok=True)
        args.header.write_text(emit.config_header(dp))
        print(f"wrote {args.header}")
        for study, ts in tables.items():
            for p in emit.write_study(args.reports, study, ts, dp):
                print(f"wrote {p}")
        print(f"wrote {emit.write_index(args.reports, tables, failures, dp)}")
        print(f"wrote {emit.write_summary_json(args.reports, tables, failures, dp)}")
        for f in failures:
            print(f"ANCHOR FAILURE: {f}", file=sys.stderr)
        if failures:
            return 1

    if args.command in ("check", "all"):
        tables, failures = run_studies(dp, args.quick)
        problems = emit.check_header(args.header, dp)
        problems += emit.check_reports(args.reports, tables, dp, failures)
        if problems:
            print("generated files are out of date:", file=sys.stderr)
            for p in problems:
                print(f"  {p}", file=sys.stderr)
            print("run `make generator` to regenerate.", file=sys.stderr)
            return 1
        print(f"generated files match {dp.name!r}; anchors all pass")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
