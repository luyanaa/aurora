#!/usr/bin/env python3
"""Install the SX-RV SoC target into a CVA6 build tree.

`TARGET_CFG` selects `config/target/${TARGET_CFG}/rtl_cfg_pkg.sv` inside CVA6's own filelists
(`core/Flist.cva6` line 96 reads exactly that path), so a new target is a new directory and not
an edit to the core's manifest. This script copies `soc/sxrv_c64a6/` into a tree's
`config/target/` and leaves everything else alone.

Two reasons it is a script and not a `cp` in the Makefile:

  * the tree it writes into is a build artifact (`build/cva6/tree`) that some runs do not have,
    so the failure has to say "prepare the tree first" instead of "no such file";
  * it verifies that the one configuration delta it is responsible for is actually there -
    `CvxifEn: bit'(1)` - because a target that elaborates without CV-X-IF would look like a
    successful SoC run with a vector unit that never receives an instruction.

Modes: default install; --check only compares (exit 1 on a mismatch).
"""
from __future__ import annotations

import argparse
import pathlib
import shutil
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
SRC = ROOT / "soc" / "sxrv_c64a6"
TARGET = "sxrv_c64a6"
DEFAULT_TREE = ROOT / "build" / "cva6" / "tree"
FILES = ("rtl_cfg_pkg.sv", "Flist.cva6")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--tree", default=str(DEFAULT_TREE), help="CVA6 tree (default: build/cva6/tree)")
    ap.add_argument("--check", action="store_true", help="compare instead of writing")
    args = ap.parse_args()

    tree = pathlib.Path(args.tree)
    if not (tree / "core" / "Flist.cva6").is_file():
        print(f"FAIL no CVA6 tree at {tree}", file=sys.stderr)
        print("     run `make regress-cva6-prepare` first, or pass --tree", file=sys.stderr)
        return 2

    dest = tree / "config" / "target" / TARGET
    stale = []
    for name in FILES:
        s = SRC / name
        if not s.is_file():
            print(f"FAIL missing source {s}", file=sys.stderr)
            return 2
        d = dest / name
        if args.check:
            if not d.is_file() or d.read_bytes() != s.read_bytes():
                stale.append(name)
        else:
            dest.mkdir(parents=True, exist_ok=True)
            shutil.copy2(s, d)
            print(f"installed {dest / name}")

    if args.check:
        if stale:
            print(f"STALE {TARGET}: {', '.join(stale)}", file=sys.stderr)
            return 1
        print(f"OK    {TARGET} is installed and current in {tree}")
        return 0

    # The delta this target exists for. Checked after the copy, on the installed file.
    cfg = (dest / "rtl_cfg_pkg.sv").read_text()
    if "CvxifEn: bit'(1)" not in cfg:
        print("FAIL installed rtl_cfg_pkg.sv does not set CvxifEn = 1", file=sys.stderr)
        return 1
    print(f"OK    CvxifEn = 1 in {dest / 'rtl_cfg_pkg.sv'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
