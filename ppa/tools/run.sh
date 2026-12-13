#!/usr/bin/env bash
# Run one command against a PPA toolchain.
#
#   ppa/tools/run.sh host 'yosys -V'          # ~/oss-cad-suite, native aarch64
#   ppa/tools/run.sh iic  'yosys -V'          # IIC-OSIC-TOOLS container (PDKs, OpenSTA)
#   ppa/tools/run.sh xc7  'nextpnr-xilinx -h' # OpenXC7 container (Xilinx 7-series P&R)
#
# The host toolchain is preferred when it has what the step needs: it is native, so a
# synthesis that takes minutes under the container takes seconds, and it needs no docker.
# What it does not have is the PDKs — those are extracted once by `fetch_pdks.sh` — or
# nextpnr-xilinx, which only exists in the OpenXC7 image.
set -euo pipefail

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
suite="${SXRV_OSS_CAD_SUITE:-$HOME/oss-cad-suite}"
pdk_dir="${SXRV_PDK_DIR:-$repo_root/build/pdk}"

case "${1:-}" in
  host)
    shift
    if [ ! -x "$suite/bin/yosys" ]; then
      echo "no oss-cad-suite at $suite (set SXRV_OSS_CAD_SUITE)" >&2
      exit 3
    fi
    # Not a login shell: /etc/profile would rewrite PATH and drop the suite again.
    exec env PATH="$suite/bin:$PATH" SXRV_PDK_DIR="$pdk_dir" \
         PDK_ROOT="$pdk_dir" bash -c "$*"
    ;;
  iic|asic)
    shift
    image="hpretl/iic-osic-tools:latest"; platform="linux/arm64"
    ;;
  xc7|fpga)
    shift
    image="regymm/openxc7:latest"; platform="linux/amd64"
    ;;
  *)
    echo "usage: $0 {host|iic|xc7} <command>" >&2
    exit 2
    ;;
esac

if ! command -v docker >/dev/null 2>&1; then
  echo "docker is not installed and the host toolchain cannot do this step" >&2
  exit 3
fi
if ! docker image inspect "$image" >/dev/null 2>&1; then
  echo "image $image is not present; docker pull --platform $platform $image" >&2
  exit 3
fi

exec docker run --rm \
  --platform "$platform" \
  -v "$repo_root":/work -w /work \
  -e "PDK_ROOT=${PDK_ROOT:-/foss/pdks}" \
  --entrypoint bash "$image" -lc "$*"
