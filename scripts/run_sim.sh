#!/usr/bin/env bash
# Run a simulation binary and turn a self-reported failure into a failed make step.
#
# Verilator testbenches in this tree generally `$finish` after printing their summary, so a
# non-zero `errors=` count (or a standalone FAIL line before an early exit) otherwise leaves the
# process exit status at zero and a regression target appears to pass. Run the binary, stream its
# output unchanged, and return its own exit status if it failed; otherwise return non-zero when
# the output reports a failure.
set -u

if [ "$#" -eq 0 ]; then
  echo "usage: $0 <sim-binary> [args...]" >&2
  exit 2
fi

log_dir=${TMPDIR:-/tmp}
log=$(mktemp "$log_dir/sxrv-sim.XXXXXX") || exit 2
trap 'rm -f "$log"' EXIT

"$@" >"$log" 2>&1
rc=$?
cat "$log"

if [ "$rc" -ne 0 ]; then
  exit "$rc"
fi

if grep -Eq '(^|[[:space:]])FAIL([[:space:]]|:|$)' "$log" || \
   grep -Eq '(^|[^[:alnum:]_])errors=([1-9][0-9]*)([^0-9]|$)' "$log"; then
  echo "run_sim: simulation reported failure: $*" >&2
  exit 1
fi
exit 0
