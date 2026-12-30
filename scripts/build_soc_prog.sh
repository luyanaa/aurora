#!/usr/bin/env bash
# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# Build a bare-metal program for the SoC testbench and convert it into the two hex images the
# testbench preloads: the instruction words at 0x8000_0000 and the data words at 0x8000_2000.
#
#   scripts/build_soc_prog.sh [name]        default name: soc_smoke
#
# Inputs:  verif/toolchain/soc/<name>.S      program, assembled at 0x8000_0000
#          verif/toolchain/soc/<name>.data.hex   optional data image (committed, one 64-bit
#                                                word per line), copied into golden/
# Outputs: build/soc/<name>.elf, build/soc/<name>.bin, build/soc/<name>.dump
#          verif/toolchain/golden/<name>.hex         committed: 64-bit instruction words
#          verif/toolchain/golden/<name>_data.hex    committed data image (if the input exists)
#
# The hex files are committed for the same reason the Spike goldens are: `make soc-sim` has to
# run on a machine with neither the toolchain nor Spike, and a program image that only exists on
# the machine that built it is not a regression test.
#
# Skips (exit 0 with a note) when the toolchain is missing, so `make check` stays runnable.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAME="${1:-soc_smoke}"
# SRC_NAME and SOC_CFLAGS let one source build several images: the length sweep in reports/15
# section 15.76 is four images of verif/toolchain/soc/soc_len.S that differ only in -D values, and a
# name-per-source convention would have made four copies of the program.
SRC="$ROOT/verif/toolchain/soc/${SRC_NAME:-$NAME}.S"
DATA_SRC="$ROOT/verif/toolchain/soc/${NAME}.data.hex"
GOLD="$ROOT/verif/toolchain/golden"
WORK="$ROOT/build/soc"

CROSS="${CROSS:-riscv64-unknown-elf-}"
for tool in "${CROSS}gcc" "${CROSS}objcopy"; do
  if ! command -v "$tool" >/dev/null 2>&1; then
    echo "SKIP soc program: '$tool' not found (set CROSS=... for a different toolchain prefix)"
    exit 0
  fi
done
if [ ! -f "$SRC" ]; then
  echo "FAIL soc program: $SRC does not exist" >&2
  exit 1
fi

mkdir -p "$WORK" "$GOLD"
ELF="$WORK/${NAME}.elf"
BIN="$WORK/${NAME}.bin"

# -nostdlib -nostartfiles: the program is the whole of software here, and entry is _start.
# --no-warn-rwx-segments keeps binutils 2.39+ from failing the link on a bare-metal image whose
# text segment is naturally writable.
# shellcheck disable=SC2086
# -no-pie keeps a distro riscv64-linux-gnu-gcc from emitting dynamic/GOT sections, and
# --build-id=none drops the note section whose VMA at 0x10000 makes `objcopy -O binary`
# pad the image across a 2 GiB hole before the text at 0x80000000.
"${CROSS}gcc" -march=rv64gcv -mabi=lp64d -nostdlib -nostartfiles \
  -fno-pic -fno-pie -no-pie ${SOC_CFLAGS:-} \
  -Wl,--build-id=none -Wl,--no-warn-rwx-segments -Wl,-Ttext=0x80000000 -Wl,-e,_start \
  -o "$ELF" "$SRC"
"${CROSS}objcopy" -O binary "$ELF" "$BIN"
"${CROSS}objdump" -d "$ELF" > "$WORK/${NAME}.dump"

# The image is loaded at a fixed address by the testbench, so the link address is not a detail:
# with -Ttext-segment the linker put .text at 0x800000b0 and the whole program ran 176 bytes below
# where it was linked, which happens to work for PC-relative code and is invisible until it is not.
# The check below fails the build rather than the simulation.
TEXT_VMA="$("${CROSS}objdump" -h "$ELF" | awk '$2 == ".text" { print $4 }')"
if [ "$TEXT_VMA" != "0000000080000000" ]; then
  echo "FAIL .text is linked at 0x$TEXT_VMA, not 0x80000000: the image would load at the wrong place" >&2
  exit 1
fi

# Word conversion. One 64-bit word per line, little-endian byte order, which is what $readmemh
# expects to find in a file the memory model writes into a 64-bit array.
python3 - "$BIN" "$GOLD/${NAME}.hex" <<'PY'
import pathlib
import sys

binary = pathlib.Path(sys.argv[1]).read_bytes()
out = pathlib.Path(sys.argv[2])
if len(binary) % 8:
    # Pad with zero words so that the last word is whole. The padding is unreachable: the
    # program ends in an infinite loop and never runs past its own text.
    binary += b"\0" * (8 - len(binary) % 8)
with out.open("w") as f:
    for i in range(0, len(binary), 8):
        f.write(binary[i:i + 8][::-1].hex() + "\n")
print(f"wrote {out} ({len(binary)} bytes, {len(binary)//8} words)")
PY

if [ -f "$DATA_SRC" ]; then
  cp "$DATA_SRC" "$GOLD/${NAME}_data.hex"
  echo "installed $GOLD/${NAME}_data.hex"
fi

echo "built $NAME: $ELF, $BIN, $GOLD/${NAME}.hex"
