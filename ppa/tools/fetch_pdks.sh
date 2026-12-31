#!/usr/bin/env bash
# Copy the Liberty files the flows need out of the IIC-OSIC-TOOLS image into
# build/pdk/, so that the *native* oss-cad-suite yosys can map to a real library.
#
#   ppa/tools/fetch_pdks.sh
#
# The PDKs themselves are not vendored: they are tens of megabytes, they have their own
# licences, and they change with the image. build/ is ignored by git for that reason.
set -euo pipefail

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
dest="${SXRV_PDK_DIR:-$repo_root/build/pdk}"
image="hpretl/iic-osic-tools:latest"

mkdir -p "$dest"
fetch() {
  local src="$1" name="$2"
  if [ -s "$dest/$name" ]; then
    echo "have $name"
    return
  fi
  echo "extract $name"
  # The image ships its Liberty files compressed (`*.lib.gz`); older images shipped
  # them plain.  Take whichever the image has, so the flow does not depend on the
  # image's packing.
  #
  # `-c`, not `-lc`: a login shell prints the image's PATH banner to stdout and the
  # first two lines of the extracted Liberty would be [INFO] noise.
  #
  # The extract goes to a temporary file and is moved into place only once it is
  # non-empty: a half-written Liberty is worse than a missing one, because the
  # `[ -s ]` test above would accept it and the mapping would fail much later
  # with a message that points at the wrong thing.
  local tmp="$dest/$name.tmp"
  if ! docker run --rm --platform linux/arm64 --entrypoint bash "$image" -c \
      "if [ -f '$src' ]; then cat '$src'; else gzip -dc '$src.gz'; fi" > "$tmp"; then
    rm -f "$tmp"
    echo "extract $name: the image has neither $src nor $src.gz" >&2
    return 1
  fi
  if [ ! -s "$tmp" ]; then
    rm -f "$tmp"
    echo "extract $name: the image produced an empty library" >&2
    return 1
  fi
  mv "$tmp" "$dest/$name"
}

fetch /foss/pdks/sky130A/libs.ref/sky130_fd_sc_hd/lib/sky130_fd_sc_hd__tt_025C_1v80.lib sky130.lib
fetch /foss/pdks/gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/lib/gf180mcu_fd_sc_mcu7t5v0__tt_025C_5v00.lib gf180.lib
fetch /foss/pdks/ihp-sg13g2/libs.ref/sg13g2_stdcell/lib/sg13g2_stdcell_typ_1p20V_25C.lib ihp-sg13g2.lib
ls -la "$dest"
