#!/usr/bin/env bash
# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# Build verif/toolchain/rvv_triad.S with the RISC-V GNU toolchain, run it in Spike, and write the
# resulting C array to verif/toolchain/golden/triad_c.hex. That file is the reference the RTL run
# has to reproduce byte for byte; nothing in this repository computes it.
#
# Skips (exit 0 with a note) when the toolchain or Spike is missing, so `make check` stays runnable
# on a machine without them.
#
# Environment overrides: CROSS (default riscv64-unknown-elf-), SPIKE (default spike, and
# /opt/riscv-spike/bin/spike is looked for first), SPIKEFLAGS.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/verif/toolchain/rvv_triad.S"
OUTDIR="$ROOT/verif/toolchain/golden"
WORK="$(mktemp -d)"

CROSS="${CROSS:-riscv64-unknown-elf-}"
if [ -z "${SPIKE:-}" ]; then
  if [ -x /opt/riscv-spike/bin/spike ]; then SPIKE=/opt/riscv-spike/bin/spike; else SPIKE=spike; fi
fi
SPIKEFLAGS="${SPIKEFLAGS:---isa=rv64gcv}"

for tool in "${CROSS}gcc" "${CROSS}objdump" "${CROSS}nm"; do
  if ! command -v "$tool" >/dev/null 2>&1; then
    echo "SKIP spike golden: '$tool' not found (set CROSS=... for a different toolchain prefix)"
    exit 0
  fi
done
if ! command -v "$SPIKE" >/dev/null 2>&1; then
  echo "SKIP spike golden: '$SPIKE' not found (set SPIKE=... or build riscv-isa-sim)"
  exit 0
fi

ELF="$WORK/rvv_triad.elf"
"${CROSS}gcc" -march=rv64gcv -mabi=lp64d -nostdlib -nostartfiles -Wl,--no-warn-rwx-segments \
  -Wl,-Ttext-segment=0x80000000 -Wl,-e,_start -o "$ELF" "$SRC"

# Spike's interactive console advances to a numeric PC and dumps memory; the label comes from the
# symbol table so the script does not hardcode an address that moves when the program changes.
DONE_PC="$("${CROSS}nm" "$ELF" | awk '$3 == "done" { print $1 }')"
if [ -z "$DONE_PC" ]; then
  echo "FAIL spike golden: label 'done' is not in the symbol table"
  exit 1
fi

C_BASE=$((0x80030000))
C_BYTES=$((300 * 8))
CMDS="$WORK/spike.cmds"
# One `mem <addr>` per element. Spike's interactive `mem` prints a single 64-bit word and takes no
# count, so the dump is a generated command list rather than a range request. It is slow-looking but
# deterministic, and 300 commands is nothing.
{
  echo "until pc 0 0x$DONE_PC"
  for ((i = 0; i < C_BYTES / 8; i++)); do printf 'mem 0x%x\n' "$((C_BASE + 8 * i))"; done
  echo quit
} > "$CMDS"

"$SPIKE" $SPIKEFLAGS -d --debug-cmd="$CMDS" "$ELF" > "$WORK/spike.log" 2>&1 || true

# Each answer is a bare 16-hex-digit word on its own line. Anchor the match: an unanchored
# pattern would also pick up addresses and warning text.
mkdir -p "$OUTDIR"
grep -E '^0x[0-9a-f]{16}$' "$WORK/spike.log" | sed 's/^0x//' | tr 'A-F' 'a-f' \
  | head -n "$((C_BYTES / 8))" > "$OUTDIR/triad_c.hex"

GOT=$(wc -l < "$OUTDIR/triad_c.hex")
if [ "$GOT" -ne "$((C_BYTES / 8))" ]; then
  echo "FAIL spike golden: expected $((C_BYTES / 8)) words of C, extracted $GOT"
  echo "---- spike log (tail) ----"
  tail -20 "$WORK/spike.log"
  exit 1
fi

# The array is C[i] = 5i as binary64; check the first and last word here so a broken run fails
# loudly instead of producing a golden file that happens to be plausible. The expected patterns are
# computed rather than written out: an integer bit pattern here would be the same mistake that made
# the first RTL differential run look like a rename bug.
python3 - "$OUTDIR/triad_c.hex" <<'PY1'
import struct, sys
lines = [l.strip() for l in open(sys.argv[1]) if l.strip()]
def d(x):
    return struct.pack('>d', x).hex()
bad = []
for i, v in ((0, 0.0), (1, 5.0), (299, 5.0 * 299)):
    if lines[i] != d(v):
        bad.append((i, lines[i], d(v)))
if bad:
    for i, got, want in bad:
        print("FAIL spike golden: C[%d] = %s, expected %s" % (i, got, want))
    sys.exit(1)
PY1

# The loop body's instructions, address range [loop, done) from the symbol table, filtered to the
# vector/config encodings: the scalar bookkeeping between them is executed by the trace driver, not
# by the RTL, and dumping it here would invite the driver to depend on it.
LOOP_PC="$("${CROSS}nm" "$ELF" | awk '$3 == "loop" { print $1 }')"
if [ -z "$LOOP_PC" ]; then
  echo "FAIL spike golden: label 'loop' is not in the symbol table"
  exit 1
fi
"${CROSS}objdump" -d --start-address=0x"$LOOP_PC" --stop-address=0x"$DONE_PC" "$ELF" \
  > "$WORK/loop.dis"
python3 - "$WORK/loop.dis" "$OUTDIR/triad_loop.hex" <<'PY2'
import re, sys
words = []
for line in open(sys.argv[1]):
    m = re.match(r"^\s*[0-9a-f]+:\s+([0-9a-f]{8})\s", line)
    if not m:
        continue
    w = int(m.group(1), 16)
    opcode = w & 0x7f
    funct3 = (w >> 12) & 0x7
    # OP-V, and the 0x07/0x27 load/store space: the instructions the RTL executes.
    if opcode == 0x57 or (opcode in (0x07, 0x27) and funct3 == 7):
        words.append(w)
with open(sys.argv[2], "w") as f:
    for w in words:
        f.write("%08x\n" % w)
if not words:
    sys.exit("no vector instructions extracted from the loop body")
PY2

echo "PASS spike golden: 300 words of C in verif/toolchain/golden/triad_c.hex, $(wc -l < "$OUTDIR/triad_loop.hex") loop instructions in triad_loop.hex"
