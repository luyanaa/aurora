#!/usr/bin/env bash
# Fetches the three header/library dependencies Ramulator needs at the exact tags its
# CMakeLists pins, as shallow clones, into deps/ramu_ext/. Ramulator's own FetchContent
# performs FULL clones of these repositories; on some networks that hangs for tens of
# minutes inside cmake. Shallow clones at the pinned tags complete in seconds, and
# pointing FETCHCONTENT_SOURCE_DIR at them makes the ramulator build entirely offline.
#
# Usage: scripts/fetch_ramu_ext.sh && scripts/build_ramulator.sh
set -euo pipefail
cd "$(dirname "$0")/.."

mkdir -p deps/ramu_ext
clone() { # url tag dir
  if [ ! -d "deps/ramu_ext/$3" ]; then
    git clone --depth 1 --branch "$2" "$1" "deps/ramu_ext/$3"
    rm -rf "deps/ramu_ext/$3/.git"
  fi
}
clone https://github.com/jbeder/yaml-cpp.git yaml-cpp-0.7.0 yaml-cpp
clone https://github.com/gabime/spdlog.git    v1.11.0        spdlog
clone https://github.com/p-ranav/argparse.git v2.9           argparse
echo "deps/ramu_ext ready"
