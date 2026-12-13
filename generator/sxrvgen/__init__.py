"""sxrvgen — the SX-RV generator analyzer.

Layers:

* ``engine``    — the vendored quantitative model (nodes, memory, blocks, system,
                  interconnect, Pareto). Numbers, no formatting.
* ``schema``    — :class:`DesignPoint`, the single source of truth, JSON loadable.
* ``studies``   — the studies: anchors, baseline, sweeps, Pareto, sensitivity.
* ``tables``    — table rendering to markdown/CSV.
* ``emit``      — writes ``rtl/sxrv/sxrv_config.svh`` and ``reports/generated/*``,
                  plus the drift check that keeps them honest.

The dependency direction is one-way: ``engine`` never imports ``sxrvgen``.
"""
from __future__ import annotations

from .schema import DesignPoint
from .tables import Table, render_document

__version__ = "0.7"

__all__ = ["DesignPoint", "Table", "render_document", "__version__"]
