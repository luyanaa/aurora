"""The studies: anchors, baseline, node sweep, memory sweep, Pareto, sensitivity.

Each function is pure — it takes a ``DesignPoint`` (plus study parameters) and returns
``Table`` objects. No printing, no file writes: that belongs to ``emit``/``cli``, which
is what lets the tests compare studies without touching the filesystem.
"""
from __future__ import annotations

import contextlib
import dataclasses
import math
from dataclasses import replace

from engine import (ARA2, ARA2_LANES, MEMGENS, NODES, NODE_ORDER, SCAN_GENS,
                    MemoryConfig, ScalarConfig, SystemConfig, VectorConfig,
                    best_under_budget, evaluate, filter_constraints,
                    pareto_front, RETICLE_LIMIT_MM2)
from engine import system as engine_system

from .schema import DesignPoint
from .tables import Table

# ---------------------------------------------------------------------------
# Anchors: expected values, tolerances and the recipe that produces each number
# ---------------------------------------------------------------------------
ANCHOR_TOL = 0.03          # area / frequency / peak: 3 %
ANCHOR_TOL_BW = 0.10       # bandwidth: 10 %
ANCHOR_TOL_POWER = 0.20    # whole-card power is a different accounting; 20 %


def _sx4() -> float:
    cfg = SystemConfig(name="SX-4", node="0.35um", n_cores=1,
                       vector=VectorConfig(lanes=8, fma_per_lane=1, vlen_bits=16384,
                                           n_arch_vreg=40, n_phys_vreg=40,
                                           lane_complexity=0.5),
                       scalar=ScalarConfig(kind="inorder", kge_override=700.0,
                                           vec_issue_ports=0, vec_iq_depth=0),
                       memory=MemoryConfig("SDRAM-100", 4), llc_mb=0.0,
                       freq_derate=0.125 / NODES["0.35um"].fmax_ghz.value)
    return evaluate(cfg).peak_gflops


def _sx6():
    cfg = SystemConfig(name="SX-6", node="0.15um", n_cores=1,
                       vector=VectorConfig(lanes=8, fma_per_lane=1, vlen_bits=16384,
                                           n_arch_vreg=72, n_phys_vreg=72),
                       scalar=ScalarConfig(kind="ooo", kge_override=2000.0, l1i_kb=32,
                                           l1d_kb=32, l2_kb=0, issue_width=4,
                                           vec_issue_ports=0, vec_iq_depth=0),
                       memory=MemoryConfig("DDR-266", 16), llc_mb=0.0,
                       freq_derate=0.5 / NODES["0.15um"].fmax_ghz.value)
    return evaluate(cfg)


def _sx8() -> float:
    cfg = SystemConfig(name="SX-8", node="90nm", n_cores=1,
                       vector=VectorConfig(lanes=8, fma_per_lane=1, vlen_bits=16384,
                                           n_arch_vreg=72, n_phys_vreg=72),
                       scalar=ScalarConfig(kind="ooo", kge_override=2500.0, l1i_kb=32,
                                           l1d_kb=32, l2_kb=0, issue_width=4,
                                           vec_issue_ports=0, vec_iq_depth=0),
                       memory=MemoryConfig("DDR2-800", 8), llc_mb=0.0,
                       freq_derate=1.0 / NODES["90nm"].fmax_ghz.value)
    return evaluate(cfg).peak_gflops


def _sx9() -> float:
    cfg = SystemConfig(name="SX-9", node="65nm", n_cores=1,
                       vector=VectorConfig(lanes=8, fma_per_lane=2, vlen_bits=16384,
                                           n_arch_vreg=72, n_phys_vreg=72),
                       scalar=ScalarConfig(kind="ooo", kge_override=3000.0, l1i_kb=32,
                                           l1d_kb=32, l2_kb=0, issue_width=4,
                                           vec_issue_ports=0, vec_iq_depth=0),
                       memory=MemoryConfig("DDR2-800", 12), llc_mb=0.0,
                       freq_derate=3.2 / NODES["65nm"].fmax_ghz.value)
    return evaluate(cfg).peak_gflops


def _ve10():
    cfg = SystemConfig(name="VE Type 10B", node="16/14nm", n_cores=8,
                       vector=VectorConfig(lanes=32, fma_per_lane=3, vlen_bits=16384,
                                           n_arch_vreg=64, n_phys_vreg=192),
                       scalar=ScalarConfig(kind="ooo", kge_override=3000.0, l1i_kb=32,
                                           l1d_kb=32, l2_kb=0, issue_width=4,
                                           vec_issue_ports=0, vec_iq_depth=0),
                       memory=MemoryConfig("HBM2-2000", 6, efficiency=0.79),
                       llc_mb=16.0, llc_port_bits_per_cycle=4096,
                       freq_derate=1.4 / NODES["16/14nm"].fmax_ghz.value)
    return evaluate(cfg)


def _nanhu():
    n = NODES["16/14nm"]
    s = ScalarConfig(kind="ooo", vec_issue_ports=0, vec_iq_depth=0)
    from engine import SRAM_REALIZATION, UTILIZATION
    logic = n.logic_area(s.kge())
    sram = n.sram_area(s.sram_bits(), SRAM_REALIZATION.value)
    return logic, sram, n.freq_ghz(0.30), s.power_w(n, 1.30)


def anchor_study() -> tuple[list[Table], list[str]]:
    """Backtest the model against the eight anchors the reports quote.

    Returns the tables and a list of human-readable failures. ``check`` treats a
    non-empty failure list as an error, so a model regression cannot land silently.
    """
    t = Table("Anchor backtest", ["anchor", "quantity", "model", "measured", "unit",
                                  "residual", "tolerance", "verdict"],
              name="anchors",
              note="Residual = (model - measured) / measured. Peak and bandwidth are "
                   "reverse-engineered from published specifications, so their job is to "
                   "catch arithmetic errors; area and frequency carry the real evidence.")
    failures: list[str] = []

    def row(name, qty, model, measured, unit, tol, note=""):
        err = (model - measured) / measured if measured else 0.0
        ok = abs(err) <= tol
        t.add(name, qty, model, measured, unit, f"{err:+.1%}", f"{tol:.1%}",
              "pass" if ok else "FAIL")
        if not ok:
            failures.append(f"{name} {qty}: model {model:.3f} vs measured {measured:.3f} "
                            f"({err:+.1%} > {tol:.0%}){(' — ' + note) if note else ''}")

    for lanes, total, scalar in zip(ARA2_LANES, ARA2["total"], ARA2["scalar"]):
        v = VectorConfig(lanes=lanes, explicit_perm_unit=False)
        row(f"Ara2 {lanes} lane", "vector + CVA6, kGE", v.kge_total() + scalar,
            float(total), "kGE", 0.001)

    logic, sram, freq, power = _nanhu()
    row("Nanhu 14 nm", "standard cells, mm²", logic, 4.27, "mm²", ANCHOR_TOL)
    row("Nanhu 14 nm", "SRAM, mm²", sram, 1.70, "mm²", ANCHOR_TOL)
    row("Nanhu 14 nm", "frequency, GHz", freq, 1.30, "GHz", ANCHOR_TOL)
    row("Nanhu 14 nm", "power, W", power, 5.0, "W", ANCHOR_TOL_POWER)

    row("SX-4", "peak, GF", _sx4(), 2.0, "GF", 0.01)
    m6 = _sx6()
    row("SX-6", "peak, GF", m6.peak_gflops, 8.0, "GF", 0.01)
    row("SX-6", "die area, mm²", m6.area_total, 432.0, "mm²", ANCHOR_TOL,
        "old-node overhead is the dominant uncertainty")
    row("SX-6", "memory bandwidth, GB/s", m6.cfg.memory.peak_bw_gbs(), 32.0,
        "GB/s", ANCHOR_TOL_BW)
    row("SX-8", "peak, GF", _sx8(), 16.0, "GF", 0.01)
    row("SX-9", "peak, GF", _sx9(), 102.4, "GF", 0.01)
    mv = _ve10()
    row("VE10", "peak, GF", mv.peak_gflops, 2150.0, "GF", 0.01)
    row("VE10", "effective bandwidth, GB/s", mv.mem_bw_gbs, 1220.0, "GB/s", ANCHOR_TOL_BW)
    row("VE10", "die area, mm²", mv.area_total, 494.0, "mm²", 0.01)
    row("VE10", "card power, W", mv.power_total, 210.0, "W", ANCHOR_TOL_POWER,
        "measured figure includes six HBM2 stacks and card delivery")

    breakdown = Table("VE10 die decomposition", ["block", "area mm²", "power W"],
                      name="ve10-breakdown",
                      note=f"Explainable share of the 494 mm² die: "
                           f"{sum(v for k, v in mv.area.items() if k != '布线与顶层') / mv.area_total:.0%}")
    for k, v in mv.area.items():
        breakdown.add(k, v, mv.power.get(k, 0.0))
    return [t, breakdown], failures


# ---------------------------------------------------------------------------
# Baseline
# ---------------------------------------------------------------------------
def baseline_study(dp: DesignPoint) -> list[Table]:
    m = dp.metrics()
    summary = Table("Design point", ["item", "value"], name="baseline",
                    note="Area reproduces reports/09 (89.6 mm²) exactly; power is within "
                         "1.6% of the 60.3 W quoted there, the difference being the "
                         "scalar activity factor.")
    cfg = dp.to_config()
    for k, v in dp.to_dict().items():
        # None means "the model derives it"; show the derived value instead of "None".
        if v is None:
            v = f"derived: {cfg.scalar.eff_issue_width()}"
        summary.add(k, v)
    summary.add("frequency, GHz", round(m.freq_ghz, 3))
    summary.add("die area, mm²", round(m.area_total, 2))
    summary.add("die power, W", round(m.power_total, 2))
    summary.add("peak, GF", round(m.peak_gflops, 1))
    summary.add("achieved, GF", round(m.achieved_gflops, 1))
    summary.add("B/FLOP", round(m.b_per_flop, 2))
    summary.add("rho", round(m.rho, 2))
    summary.add("required issue width", m.required_issue_width)
    summary.add("die yield", f"{m.die_yield:.1%}")
    summary.add("die cost, USD", round(m.cost_usd, 2))

    area = Table("Die area breakdown", ["block", "mm²", "share"], name="baseline-area")
    for k, v in m.area.items():
        area.add(k, round(v, 2), f"{v / m.area_total:.1%}")
    area.add("total", round(m.area_total, 2), "100.0%")

    power = Table("Die power breakdown", ["block", "W", "share"], name="baseline-power")
    for k, v in m.power.items():
        power.add(k, round(v, 2), f"{v / m.power_total:.1%}")
    power.add("total", round(m.power_total, 2), "100.0%")

    notes = Table("Model notes", ["note"], name="baseline-notes")
    for n in m.notes:
        notes.add(n)
    return [summary, area, power, notes]


# ---------------------------------------------------------------------------
# Node sweep under a power budget
# ---------------------------------------------------------------------------
def node_sweep(dp: DesignPoint, budget_w: float = 200.0, quick: bool = False) -> list[Table]:
    base = dp.to_config()
    cores = [1, 4] if quick else [1, 2, 4, 8, 16]
    lanes = [8, 32] if quick else [4, 8, 16, 32]
    units = [4, 16] if quick else [2, 4, 8, 16, 24]
    gens = ["DDR3-1600", "DDR4-3200", "DDR5-6400", "GDDR6-16000", "GDDR7-32000"] \
        if quick else list(SCAN_GENS)
    points = []
    for node in NODE_ORDER:
        for c in cores:
            for l in lanes:
                for g in gens:
                    for u in units:
                        cfg = replace(base, node=node, n_cores=c,
                                      vector=replace(base.vector, lanes=l),
                                      memory=MemoryConfig(g, u))
                        points.append(evaluate(cfg))
    best = best_under_budget(points, budget_w, axis="power", reticle_limit=RETICLE_LIMIT_MM2)
    # A node with no feasible point is a result, not a blank: report whether the die
    # or the power budget is the binding constraint, using its smallest die.
    smallest: dict[str, object] = {}
    for m in points:
        cur = smallest.get(m.node.name)
        if cur is None or m.area_total < cur.area_total:
            smallest[m.node.name] = m

    t = Table(f"Best configuration per node under {budget_w:g} W and "
              f"{RETICLE_LIMIT_MM2:g} mm² reticle",
              ["node", "cores × lanes", "memory", "die mm²", "system W",
               "achieved GFLOPS", "system USD", "B/FLOP", "yield", "binding constraint"],
              name="node-sweep",
              note=f"{len(points)} points evaluated. The power budget applies to the "
                   f"system (all dies); the reticle limit to one die. Rows marked "
                   f"'reticle' have no die that fits the exposure field at any "
                   f"configuration tried, which is the old-node story the reports tell.")
    for name in NODE_ORDER:
        m = best.get(name)
        if m is None:
            sm = smallest[name]
            if sm.area_total > RETICLE_LIMIT_MM2:
                why = (f"reticle: smallest die {sm.area_total:.0f} mm² "
                       f"({sm.area_total / RETICLE_LIMIT_MM2:.1f}×)")
            else:
                why = f"power: smallest feasible die draws {sm.sys_power_w:.0f} W"
            t.add(name, "—", "—", "—", "—", "infeasible", "—", "—", "—", why)
            continue
        t.add(name, f"{m.cfg.n_cores}×{m.cfg.vector.lanes}",
              f"{m.cfg.memory.gen}×{m.cfg.memory.n_units}",
              round(m.area_total, 1), round(m.sys_power_w, 1),
              round(m.sys_achieved_gflops, 1), round(m.sys_cost_usd, 2),
              round(m.b_per_flop, 2), f"{m.die_yield:.0%}",
              "power" if m.sys_power_w > 0.8 * budget_w else "—")
    return [t]


# ---------------------------------------------------------------------------
# Memory sweep at a fixed arithmetic ratio
# ---------------------------------------------------------------------------
def memory_sweep(dp: DesignPoint, target_bpf: float = 0.5) -> list[Table]:
    """For each generation, how many devices are needed to reach target_bpf, and what
    that costs in PHY area and memory power."""
    peak = dp.metrics().peak_gflops
    need_bw = peak * target_bpf
    t = Table(f"Memory generations sized to {target_bpf:g} B/FLOP at {peak:.0f} GF peak",
              ["generation", "devices", "effective GB/s", "PHY mm²", "memory W",
               "die W", "B/FLOP achieved"],
              name="memory-sweep",
              note="Device count = ceil(required bandwidth / per-device effective "
                   "bandwidth); PHY area uses the pad-pitch model, not a catalogue value.")
    for name in list(MEMGENS):
        one = MemoryConfig(name, 1, efficiency=dp.mem_efficiency)
        units = max(1, math.ceil(need_bw / one.eff_bw_gbs()))
        mcfg = MemoryConfig(name, units, efficiency=dp.mem_efficiency)
        cfg = replace(dp.to_config(), memory=mcfg)
        m = evaluate(cfg)
        t.add(name, units, round(mcfg.eff_bw_gbs(), 1),
              round(mcfg.phy_area_mm2(m.node), 2), round(mcfg.power_w(), 1),
              round(m.power_total, 1), round(mcfg.eff_bw_gbs() / peak, 2))
    return [t]


# ---------------------------------------------------------------------------
# Pareto
# ---------------------------------------------------------------------------
def pareto_study(dp: DesignPoint, quick: bool = False) -> list[Table]:
    base = dp.to_config()
    nodes = ["32/28nm", "22nm", "16/14nm", "10nm", "7nm", "5nm"]
    cores = [1, 4] if quick else [1, 2, 4, 8]
    lanes = [8, 16, 32] if quick else [4, 8, 16, 32]
    gens = ["DDR4-3200", "DDR5-6400", "GDDR6-16000", "GDDR7-32000"] if quick else list(SCAN_GENS)
    units = [4, 8] if quick else [2, 4, 8, 16]
    pts = []
    for node in nodes:
        for c in cores:
            for l in lanes:
                for g in gens:
                    for u in units:
                        cfg = replace(base, node=node, n_cores=c,
                                      vector=replace(base.vector, lanes=l),
                                      memory=MemoryConfig(g, u))
                        pts.append(evaluate(cfg))
    kept = filter_constraints(pts, min_b_per_flop=0.5,
                              reticle_limit=RETICLE_LIMIT_MM2)
    front = pareto_front(kept)
    t = Table("Pareto front: area, power, cost minimised, achieved GFLOPS maximised",
              ["node", "cores × lanes", "memory", "die mm²", "die W", "GFLOPS",
               "USD", "B/FLOP"],
              name="pareto",
              note=f"{len(pts)} evaluated, {len(kept)} feasible, {len(front)} on the front.")
    for m in sorted(front, key=lambda x: -x.achieved_gflops)[:24]:
        t.add(m.node.name, f"{m.cfg.n_cores}×{m.cfg.vector.lanes}",
              f"{m.cfg.memory.gen}×{m.cfg.memory.n_units}",
              round(m.area_total, 1), round(m.power_total, 1),
              round(m.achieved_gflops, 1), round(m.cost_usd, 2), round(m.b_per_flop, 2))
    by_node = Table("Front points per node", ["node", "front points", "best GFLOPS"],
                    name="pareto-by-node")
    for node in nodes:
        sel = [m for m in front if m.node.name == node]
        best_g = max((m.achieved_gflops for m in sel), default=0.0)
        by_node.add(node, len(sel), round(best_g, 1))
    return [t, by_node]


# ---------------------------------------------------------------------------
# Sensitivity
# ---------------------------------------------------------------------------
@contextlib.contextmanager
def _patched(obj, **attrs):
    old = {k: getattr(obj, k) for k in attrs}
    try:
        for k, v in attrs.items():
            setattr(obj, k, v)
        yield
    finally:
        for k, v in old.items():
            setattr(obj, k, v)


def _delta(new: float, old: float) -> float:
    return (new - old) / old if old else 0.0


def sensitivity_study(dp: DesignPoint) -> list[Table]:
    """Perturb the coefficients that dominate area, power and performance.

    The engine reads its global coefficients from ``system``'s module namespace, so the
    patch is applied there and restored in a ``finally`` block — no monkey-patching of
    the engine modules themselves.
    """
    base = dp.metrics()
    rows = []

    def record(label, m):
        rows.append((label, m, _delta(m.area_total, base.area_total),
                     _delta(m.power_total, base.power_total),
                     _delta(m.achieved_gflops, base.achieved_gflops)))

    from engine import P, UTILIZATION, SRAM_REALIZATION, POWER_REALIZATION
    node0 = NODES[dp.node]

    with _patched(engine_system, UTILIZATION=P(UTILIZATION.value * 0.75)):
        record("UTILIZATION -25%", evaluate(dp.to_config()))
    with _patched(engine_system, UTILIZATION=P(UTILIZATION.value * 1.25)):
        record("UTILIZATION +25%", evaluate(dp.to_config()))
    with _patched(engine_system, SRAM_REALIZATION=P(0.5)):
        record("SRAM_REALIZATION 0.70 → 0.50", evaluate(dp.to_config()))
    with _patched(engine_system, POWER_REALIZATION=P(1.0)):
        record("POWER_REALIZATION 2.0 → 1.0", evaluate(dp.to_config()))
    with _patched(engine_system, POWER_REALIZATION=P(3.0)):
        record("POWER_REALIZATION 2.0 → 3.0", evaluate(dp.to_config()))

    # Node-level die overhead: rebuild the node rather than mutate the shared table,
    # and hand it to evaluate() through the resolver it actually calls.
    for factor, label in ((0.8, "die_overhead ×0.8"), (1.2, "die_overhead ×1.2")):
        patched_node = dataclasses.replace(
            node0, die_overhead=P(node0.die_overhead.value * factor))
        with _patched(engine_system, node_by_name=lambda _name: patched_node):
            record(label, evaluate(dp.to_config()))

    for df, label in ((-0.08, "f_dff 0.38 → 0.30"), (0.08, "f_dff 0.38 → 0.46")):
        cfg = replace(dp.to_config(), dff_area_fraction=dp.dff_area_fraction + df)
        record(label, evaluate(cfg))

    for dr, label in ((-0.10, "freq derate -0.10"), (0.10, "freq derate +0.10")):
        cfg = replace(dp.to_config(), freq_derate=dp.freq_derate + dr)
        record(label, evaluate(cfg))

    # Two memory rows, because one is only interesting next to the other: raising the
    # target changes nothing while the design is compute-bound, and the same target is
    # what makes a starved memory configuration bite.
    cfg = replace(dp.to_config(), b_per_flop_req=dp.b_per_flop_req * 4)
    record("target B/FLOP ×4 (still compute-bound)", evaluate(cfg))
    cfg = replace(dp.to_config(), memory=MemoryConfig("GDDR7-32000", 1),
                  b_per_flop_req=dp.b_per_flop_req * 4)
    record("memory 4 → 1 unit at 2.0 B/FLOP", evaluate(cfg))

    t = Table("Sensitivity of the baseline to model coefficients and design knobs",
              ["perturbation", "area mm²", "power W", "achieved GFLOPS",
               "Δarea", "Δpower", "Δachieved"],
              name="sensitivity",
              note="Two coefficients carry area (UTILIZATION, die_overhead), and two "
                   "carry power (POWER_REALIZATION, memory). Performance moves only with "
                   "the frequency derate: at 4.83 B/FLOP the baseline is compute-bound, "
                   "so a higher bandwidth target is free until the memory is starved.")
    for label, m, da, dp_, dg in rows:
        t.add(label, round(m.area_total, 1), round(m.power_total, 1),
              round(m.achieved_gflops, 1), f"{da:+.1%}", f"{dp_:+.1%}", f"{dg:+.1%}")
    return [t]
