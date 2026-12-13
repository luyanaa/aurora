#!/usr/bin/env python3
"""Print the area of one cell out of a Liberty file.

    python3 ppa/tools/library_area.py <lib> <cell>

Used by the flows to normalise gate equivalents, because GE is "area divided by the area
of one NAND2 in the same library" and that number has to come from the library actually
used for the mapping, not from a table.

A plain `grep -A` is not good enough: Liberty files disagree about whether cell names are
quoted and about the indentation of the closing brace, so a range-based extraction returns
nothing (or the wrong cell) without saying so.
"""
from __future__ import annotations

import re
import sys


def cell_area(path: str, cell: str) -> float:
    text = open(path, errors="ignore").read()
    m = re.search(r'cell\s*\(\s*"?' + re.escape(cell) + r'"?\s*\)\s*\{', text)
    if not m:
        raise SystemExit(f"{cell} not found in {path}")
    window = text[m.end():m.end() + 4000]
    a = re.search(r"\barea\s*:\s*([0-9.eE+-]+)", window)
    if not a:
        raise SystemExit(f"no area attribute in the first 4 kB of {cell}")
    return float(a.group(1))


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    print(cell_area(sys.argv[1], sys.argv[2]))
