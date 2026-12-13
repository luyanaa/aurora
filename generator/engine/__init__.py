"""Vendored SX-RV quantitative engine (draft v0.6).

The modules here are the numeric model described in ``reports/05`` and
``reports/06``: process nodes, memory generations, block area/power, assembly
and Pareto machinery. They are kept numerically identical to the draft so that
every figure in the reports remains reproducible; the new analysis layer lives
in ``generator/sxrvgen`` and never edits these tables.

Provenance and the rules for changing a number: see ``PROVENANCE.md``.
"""
from .params import Param, P, loglog_interp, fit_power_law, fmt_prov
from .nodes import NODES, NODE_ORDER, Node, node_by_name
from .memory import MEMGENS, MemGen, MemoryConfig, SCAN_GENS
from .blocks import (VectorConfig, ScalarConfig, NoCConfig, PrefillAccelConfig,
                     ARA2, ARA2_LANES, UTILIZATION, SRAM_REALIZATION,
                     POWER_REALIZATION, DIE_OVERHEAD)
from .interconnect import DieLinkConfig, link_of_kind, LINK_KINDS
from .system import SystemConfig, Metrics, evaluate, RETICLE_LIMIT_MM2
from .pareto import (pareto_front, dominates, scan, scan_min_unit,
                     expand_multidie, filter_constraints, best_under_budget,
                     budget_table, frontier_table, frontier_by_node,
                     DIE_OBJECTIVES, SYS_OBJECTIVES, Objective)

__all__ = [
    "Param", "P", "loglog_interp", "fit_power_law", "fmt_prov",
    "NODES", "NODE_ORDER", "Node", "node_by_name",
    "MEMGENS", "MemGen", "MemoryConfig", "SCAN_GENS",
    "VectorConfig", "ScalarConfig", "NoCConfig", "PrefillAccelConfig",
    "ARA2", "ARA2_LANES", "UTILIZATION", "SRAM_REALIZATION",
    "POWER_REALIZATION", "DIE_OVERHEAD",
    "DieLinkConfig", "link_of_kind", "LINK_KINDS",
    "SystemConfig", "Metrics", "evaluate", "RETICLE_LIMIT_MM2",
    "pareto_front", "dominates", "scan", "scan_min_unit", "expand_multidie",
    "filter_constraints", "best_under_budget", "budget_table",
    "frontier_table", "frontier_by_node",
    "DIE_OBJECTIVES", "SYS_OBJECTIVES", "Objective",
]
__version__ = "0.6-vendored"
