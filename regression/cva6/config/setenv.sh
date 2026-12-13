# Environment for the CVA6 regression run. Sourced by cook.py where it needs paths the
# yml files cannot express (simulator locations) and exported by run.py for the rest.
export CONFIG_DIR="${CONFIG_DIR:?run.py sets CONFIG_DIR}"
export NUM_JOBS="${NUM_JOBS:-2}"
# Verilator is taken from PATH by the recipes; no patched build is pinned here because
# the repository's own `make check` already runs the system Verilator.
