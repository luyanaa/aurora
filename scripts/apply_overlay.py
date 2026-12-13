#!/usr/bin/env python3
"""Materialise the CVA6 overlay: a clean tree at the pinned commit plus three patches.

`deps/cva6` is a submodule at a fixed commit and is never edited in place: the
integration lives in `overlay/` and it attaches to the core through
`overlay/anchors.json`. That map is machine-checked for *drift*, but a map that
still matches says nothing about whether the change it describes can be written
down as a patch that applies. This script closes that gap: it takes the pinned
commit, extracts a pristine tree with `git archive` (no checkout of the
submodule, so nothing in `deps/cva6` can be touched by accident), and applies
`overlay/patches/*.patch` in order with `git apply -p1`.

Why a copy and not the submodule:

  * `deps/cva6 status --porcelain` stays empty, so the anchors keep being
    checkable and a submodule bump stays a one-line change;
  * the patched tree is reproducible from the commit hash plus these files, so
    "it built on my machine" has an answer;
  * the patches are `ifdef`-guarded and off by default, so a build of the
    patched tree without `SXRV_CVXIF` defined is the upstream build.

Modes:

    --check      dry run: extract into a temporary directory, check and apply
                 every patch in order, then throw the tree away; exit non-zero
                 on the first patch that does not apply.
    (default)    the same into --dest and keep the tree.
    --dest DIR   where the tree goes; default `build/cva6-overlay`.

One line per patch either way, so a failure names the file that rotted.
"""
from __future__ import annotations

import argparse
import io
import os
import pathlib
import shutil
import subprocess
import sys
import tarfile
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[1]
SUBMODULE = ROOT / "deps" / "cva6"
PATCHES = ROOT / "overlay" / "patches"
DEFAULT_DEST = ROOT / "build" / "cva6-overlay"


def git(*args: str, cwd: pathlib.Path | None = None, no_repo: bool = False) -> str:
    """Run git and return its stdout; raise with the command line on failure.

    `no_repo` stops git from discovering a work tree above the working
    directory. It is not cosmetic: the default destination `build/` sits inside
    the aurora work tree, and `git apply` run in a subdirectory of a work tree
    skips every patch path that is not under that subdirectory - and still exits
    0, which would make a no-op look like a success. Listing every parent as a
    ceiling is what keeps `git apply` treating the destination as plain files.
    """
    env = dict(os.environ)
    if no_repo and cwd is not None:
        env["GIT_CEILING_DIRECTORIES"] = ":".join(str(p) for p in cwd.resolve().parents)
    result = subprocess.run(
        ["git", *args], cwd=cwd, capture_output=True, text=True, env=env
    )
    if result.returncode != 0:
        raise RuntimeError(f"git {' '.join(args)}: {result.stderr.strip()}")
    return result.stdout


def pinned_commit() -> str:
    if not SUBMODULE.is_dir():
        raise RuntimeError(
            f"submodule missing: {SUBMODULE} (run: git submodule update --init --recursive)"
        )
    return git("-C", str(SUBMODULE), "rev-parse", "HEAD").strip()


def extract(commit: str, dest: pathlib.Path) -> int:
    """`git archive <commit> | tar -x` into dest; return the number of entries."""
    archive = subprocess.run(
        ["git", "-C", str(SUBMODULE), "archive", commit], capture_output=True
    )
    if archive.returncode != 0:
        raise RuntimeError(f"git archive {commit}: {archive.stderr.decode().strip()}")
    with tarfile.open(fileobj=io.BytesIO(archive.stdout)) as tar:
        entries = [m for m in tar.getmembers() if m.isfile()]
        # `filter="data"` is the 3.12 default and is rejected by 3.10/3.11 unless
        # asked for explicitly, so ask for it only where the stdlib knows it.
        if hasattr(tarfile, "data_filter"):
            tar.extractall(dest, filter="data")
        else:
            tar.extractall(dest)
    return len(entries)


def patch_files() -> list[pathlib.Path]:
    found = sorted(PATCHES.glob("*.patch"))
    if not found:
        raise RuntimeError(f"no patches in {PATCHES}")
    return found


def patch_stat(patch: pathlib.Path) -> str:
    """'added removed file' for the whole patch, read straight from the diff.

    Counting the lines is enough here and it keeps the summary independent of
    where the destination sits: the default `build/` is inside the aurora repo,
    and `git apply --numstat` behaves differently there.
    """
    added = removed = 0
    target = ""
    for line in patch.read_text().splitlines():
        if line.startswith("+++ "):
            target = line[4:].strip().removeprefix("b/")
        elif line.startswith("+"):
            added += 1
        elif line.startswith("-") and not line.startswith("--- "):
            removed += 1
    return f"+{added} -{removed} {target}"


def apply_one(dest: pathlib.Path, patch: pathlib.Path) -> str:
    """Check, apply and reverse-check one patch; return its one-line summary.

    The apply is real in both modes: the patches are ordered and the later ones
    sit next to context the earlier ones add, so a dry run that skipped the
    apply would be checking the second patch against the wrong tree. In --check
    mode the tree is a temporary directory and is discarded.
    """
    git("apply", "-p1", "--check", str(patch), cwd=dest, no_repo=True)
    git("apply", "-p1", str(patch), cwd=dest, no_repo=True)
    # a skipped patch also reports success, so prove the tree now holds it:
    # what applied cleanly must also reverse cleanly
    git("apply", "-p1", "--reverse", "--check", str(patch), cwd=dest, no_repo=True)
    return patch_stat(patch)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Extract the pinned CVA6 commit and apply the SX-RV overlay patches."
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="dry run: verify every patch applies, then discard the tree",
    )
    parser.add_argument(
        "--dest",
        type=pathlib.Path,
        default=DEFAULT_DEST,
        help=f"where to build the tree (default: {DEFAULT_DEST.relative_to(ROOT)})",
    )
    args = parser.parse_args(argv)

    try:
        commit = pinned_commit()
    except RuntimeError as exc:
        print(f"FAIL {exc}")
        return 1
    patches = patch_files()

    if args.check:
        dest = pathlib.Path(tempfile.mkdtemp(prefix="sxrv-overlay-"))
        keep = False
    else:
        dest = args.dest.resolve()
        keep = True
        if dest.exists() and any(dest.iterdir()):
            print(f"FAIL destination not empty: {dest} (remove it or pass --dest)")
            return 2
        dest.mkdir(parents=True, exist_ok=True)

    print(f"{'commit':8} {commit}  ({SUBMODULE.relative_to(ROOT)})")
    try:
        files = extract(commit, dest)
        print(f"{'tree':8} {dest}{'' if keep else '  (temporary)'}  ({files} files)")
    except (RuntimeError, OSError) as exc:
        print(f"FAIL extract: {exc}")
        return 1

    failures = 0
    try:
        for patch in patches:
            try:
                stat = apply_one(dest, patch)
                print(f"{'OK':8} {patch.name:44} {stat}")
            except RuntimeError as exc:
                print(f"{'FAIL':8} {patch.name:44} {exc}")
                failures += 1
    finally:
        if not keep:
            shutil.rmtree(dest, ignore_errors=True)

    if failures:
        print(f"\nFAIL {failures} patch(es) did not apply; overlay/patches needs a rebase")
        return 1
    where = "verified" if args.check else f"applied to {dest}"
    print(f"\nPASS {len(patches)} patch(es) {where}; deps/cva6 untouched")
    if not args.check:
        print("Build with -DSXRV_CVXIF to switch the overlay on; without it the tree is upstream.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
