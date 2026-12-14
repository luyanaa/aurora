#!/usr/bin/env bash
# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# Assemble verif/toolchain/rvv_encodings.S with the RISC-V assembler and confirm that every
# instruction word it emits appears in the decode table of verif/tb_sxrv_sequencer.sv. The point
# is that the table is not our own invention: if the toolchain changes an encoding, or the table
# is edited by hand, this fails.
#
# Skips (exit 0 with a note) when no RISC-V assembler is installed, because the repository must
# stay checkable on a machine without one.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/verif/toolchain/rvv_encodings.S"
TB="$ROOT/verif/tb_sxrv_sequencer.sv"
OBJ="$(mktemp -d)/rvv_encodings.o"

CLANG="${CLANG:-clang}"
if ! command -v "$CLANG" >/dev/null 2>&1; then
  echo "SKIP toolchain encodings: '$CLANG' not found"
  exit 0
fi
if ! "$CLANG" --print-targets 2>/dev/null | grep -q riscv; then
  echo "SKIP toolchain encodings: '$CLANG' has no RISC-V target"
  exit 0
fi

"$CLANG" --target=riscv64-unknown-elf -march=rv64gcv -mabi=lp64d -c "$SRC" -o "$OBJ"

# The dump is little-endian: reverse each group of four bytes to get the instruction word. The
# parsing is done in python rather than with sed because the dump interleaves the hex columns and
# an ASCII column, and getting that wrong silently yields zero words instead of failing.
mapfile -t WORDS < <(python3 - "$OBJ" <<'PY'
import re, subprocess, sys

dump = subprocess.run(["readelf", "-x", ".text", sys.argv[1]],
                      capture_output=True, text=True, check=True).stdout
for line in dump.splitlines():
    m = re.match(r"^\s*0x[0-9a-fA-F]+\s+((?:[0-9a-fA-F]{8}\s+)+)", line)
    if not m:
        continue
    for word in m.group(1).split():
        b = bytes.fromhex(word)
        print(b[::-1].hex())
PY
)

fail=0
for w in "${WORDS[@]}"; do
  if ! grep -qi "32'h$w" "$TB"; then
    echo "MISS 32'h$w assembled from $SRC but not present in the decode table"
    fail=1
  fi
done

count=${#WORDS[@]}
if [ "$count" -eq 0 ]; then
  echo "FAIL toolchain encodings: no words extracted from the object file"
  exit 1
fi
if [ "$fail" -ne 0 ]; then
  echo "FAIL toolchain encodings: the table and the assembler disagree"
  exit 1
fi
echo "PASS $count toolchain encodings match the decode table"
