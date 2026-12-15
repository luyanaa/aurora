#!/usr/bin/env bash
# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# Build verif/toolchain/rvv_add32.S with the RISC-V GNU toolchain, run it in Spike, and write the
# result to verif/toolchain/golden/add32_c.hex (64-bit words, two 32-bit elements each) and the
# loop body's instructions to verif/toolchain/golden/add32_loop.hex. Nothing in this repository
# computes those; they are what a second implementation of the ISA says the answer is.
#
# This is the SEW-32 twin of scripts/run_spike_golden.sh. It is a separate script because the
# element width decides how the answer is dumped: Spike's `mem` prints one 64-bit word per
# command, so 300 four-byte elements are 150 words here rather than 300.
#
# Skips (exit 0 with a note) when the toolchain or Spike is missing, so the tree stays buildable
# without them.
#
# Environment overrides: CROSS (default riscv64-unknown-elf-), SPIKE (default spike, and
# /opt/riscv-spike/bin/spike is looked for first), SPIKEFLAGS.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/verif/toolchain/rvv_add32.S"
OUTDIR="$ROOT/verif/toolchain/golden"
WORK="$(mktemp -d)"

CROSS="${CROSS:-riscv64-unknown-elf-}"
if [ -z "${SPIKE:-}" ]; then
  if [ -x /opt/riscv-spike/bin/spike ]; then SPIKE=/opt/riscv-spike/bin/spike; else SPIKE=spike; fi
fi
SPIKEFLAGS="${SPIKEFLAGS:---isa=rv64gcv}"

for tool in "${CROSS}gcc" "${CROSS}objdump" "${CROSS}nm"; do
  if ! command -v "$tool" >/dev/null 2>&1; then
    echo "SKIP spike golden32: '$tool' not found (set CROSS=... for a different toolchain prefix)"
    exit 0
  fi
done
if ! command -v "$SPIKE" >/dev/null 2>&1; then
  echo "SKIP spike golden32: '$SPIKE' not found (set SPIKE=... or build riscv-isa-sim)"
  exit 0
fi

ELF="$WORK/rvv_add32.elf"
"${CROSS}gcc" -march=rv64gcv -mabi=lp64d -nostdlib -nostartfiles -Wl,--no-warn-rwx-segments \
  -Wl,-Ttext-segment=0x80000000 -Wl,-e,_start -o "$ELF" "$SRC"

DONE_PC="$("${CROSS}nm" "$ELF" | awk '$3 == "done" { print $1 }')"
if [ -z "$DONE_PC" ]; then
  echo "FAIL spike golden32: label 'done' is not in the symbol table"
  exit 1
fi

# 300 four-byte elements are 150 eight-byte words.
C_BASE=$((0x80030000))
C_WORDS=$((300 * 4 / 8))
CMDS="$WORK/spike.cmds"
{
  echo "until pc 0 0x$DONE_PC"
  for ((i = 0; i < C_WORDS; i++)); do printf 'mem 0x%x\n' "$((C_BASE + 8 * i))"; done
  echo quit
} > "$CMDS"

"$SPIKE" $SPIKEFLAGS -d --debug-cmd="$CMDS" "$ELF" > "$WORK/spike.log" 2>&1 || true

mkdir -p "$OUTDIR"
grep -E '^0x[0-9a-f]{16}$' "$WORK/spike.log" | sed 's/^0x//' | tr 'A-F' 'a-f' \
  | head -n "$C_WORDS" > "$OUTDIR/add32_c.hex"

GOT=$(wc -l < "$OUTDIR/add32_c.hex")
if [ "$GOT" -ne "$C_WORDS" ]; then
  echo "FAIL spike golden32: expected $C_WORDS words of C, extracted $GOT"
  echo "---- spike log (tail) ----"
  tail -20 "$WORK/spike.log"
  exit 1
fi

# C[i] = i + 3 as int32, two elements per dumped word. Checked here rather than assumed: a golden
# file that is plausible but wrong is worse than a missing one.
python3 - "$OUTDIR/add32_c.hex" <<'PY1'
import sys
lines = [l.strip() for l in open(sys.argv[1]) if l.strip()]
def pair(i):
    a = i + 3
    b = (i + 1) + 3
    return "%08x%08x" % (b & 0xffffffff, a & 0xffffffff)
bad = []
for i in (0, 2, 298):
    if lines[i // 2] != pair(i):
        bad.append((i, lines[i // 2], pair(i)))
if bad:
    for i, got, want in bad:
        print("FAIL spike golden32: C[%d..%d] = %s, expected %s" % (i, i + 1, got, want))
    sys.exit(1)
PY1

LOOP_PC="$("${CROSS}nm" "$ELF" | awk '$3 == "loop" { print $1 }')"
if [ -z "$LOOP_PC" ]; then
  echo "FAIL spike golden32: label 'loop' is not in the symbol table"
  exit 1
fi
"${CROSS}objdump" -d --start-address=0x"$LOOP_PC" --stop-address=0x"$DONE_PC" "$ELF" \
  > "$WORK/loop.dis"
python3 - "$WORK/loop.dis" "$OUTDIR/add32_loop.hex" <<'PY2'
import re, sys
words = []
for line in open(sys.argv[1]):
    m = re.match(r"^\s*[0-9a-f]+:\s+([0-9a-f]{8})\s", line)
    if not m:
        continue
    w = int(m.group(1), 16)
    opcode = w & 0x7f
    funct3 = (w >> 12) & 0x7
    # OP-V, and the vector load/store space with either element width (funct3 = 110 or 111).
    if opcode == 0x57 or (opcode in (0x07, 0x27) and funct3 in (6, 7)):
        words.append(w)
with open(sys.argv[2], "w") as f:
    for w in words:
        f.write("%08x\n" % w)
if not words:
    sys.exit("no vector instructions extracted from the loop body")
PY2

echo "PASS spike golden32: $C_WORDS words of C in verif/toolchain/golden/add32_c.hex, $(wc -l < "$OUTDIR/add32_loop.hex") loop instructions in add32_loop.hex"
