#!/usr/bin/env bash
# Builds deps/vortex/third_party/ramulator/libramulator.so, applying the aurora
# write-completion patch if it is not yet applied. Dependencies must already be in
# deps/ramu_ext (scripts/fetch_ramu_ext.sh); they are handed to cmake through
# FETCHCONTENT_SOURCE_DIR, which makes the configure step offline and instant.
#
# The patch is required: upstream ramulator serves only read completions through the
# pending queue; write requests vanish silently after their final command. See
# verif/mem/patches/0001-write-completion.patch.
set -euo pipefail
cd "$(dirname "$0")/.."

RDIR=deps/vortex/third_party/ramulator
CTRL=$RDIR/src/dram_controller/impl/generic_dram_controller.cpp

if ! grep -q "aurora write-completion patch" "$CTRL"; then
  echo "applying write-completion patch"
  (cd deps/vortex && patch -p1 --forward < ../../verif/mem/patches/0001-write-completion.patch) \
    || (cd deps/vortex && patch -p1 -R --dry-run < ../../verif/mem/patches/0001-write-completion.patch >/dev/null \
        && echo "patch already applied in content, marker missing? check manually" && exit 1)
fi

[ -d deps/ramu_ext/yaml-cpp ] || { echo "run scripts/fetch_ramu_ext.sh first"; exit 1; }

mkdir -p "$RDIR/build"
cd "$RDIR/build"
cmake .. -DCMAKE_BUILD_TYPE=Release \
  -DFETCHCONTENT_SOURCE_DIR_YAML-CPP="$PWD/../../../ramu_ext/yaml-cpp" \
  -DFETCHCONTENT_SOURCE_DIR_SPDLOG="$PWD/../../../ramu_ext/spdlog" \
  -DFETCHCONTENT_SOURCE_DIR_ARGPARSE="$PWD/../../../ramu_ext/argparse" \
  > cmake.log 2>&1
make -j"$(nproc)" ramulator > make.log 2>&1
ls -la ../libramulator.so
echo "ramulator built"
