#!/usr/bin/env python3
"""Verify every integration anchor still exists exactly once in the CVA6 submodule.

This is the cheap guard against documentation rot: the reports quote these files and
line anchors, so if a submodule bump moves them, this check fails before anyone trusts
the guide.
"""
from __future__ import annotations

import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
MAP = ROOT / "overlay" / "anchors.json"


def main() -> int:
    spec = json.loads(MAP.read_text())
    base = ROOT / spec["cva6_submodule"]
    if not base.is_dir():
        print(f"FAIL submodule missing: {base} (run: git submodule update --init --recursive)")
        return 1

    failures = 0
    print(f"{'id':4} {'file':34} {'status':10} change")
    for b in spec["boundaries"]:
        path = base / b["file"]
        if not path.is_file():
            print(f"{b['id']:4} {b['file']:34} {'MISSING':10} {b['change'][:48]}")
            failures += 1
            continue
        hits = path.read_text(errors="replace").count(b["anchor"])
        if hits == 1:
            status = "ok"
        elif hits == 0:
            status = "GONE"
            failures += 1
        else:
            status = f"x{hits}"
            failures += 1
        print(f"{b['id']:4} {b['file']:34} {status:10} {b['change'][:48]}")

    if failures:
        print(f"\nFAIL {failures} anchor(s) drifted; update overlay/anchors.json and reports/09")
        return 1
    print(f"\nPASS all {len(spec['boundaries'])} anchors unique in {spec['cva6_submodule']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
