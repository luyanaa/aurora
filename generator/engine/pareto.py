# -*- coding: utf-8 -*-
"""Pareto 前沿建模：最小单元扫描、多片扩展、约束过滤、非支配排序、等预算曲线。

两阶段流程
----------
1. ``scan_min_unit``：只扫**最小单元**（1 片 1 核），在 节点 × lane × 内存 × 标量核
   的空间上求前沿。光罩上限约束的就是这一层——单片放不下就是放不下。
2. ``expand_multidie``：把最小单元前沿上的每个点复制 n_dies 份，叠加片间互联的
   引脚、封装、板级与交叉开关代价，在系统口径上再求一次前沿。

这样做的理由：早期 SX 的多核是多片 + 板级交叉开关（SX-2 的 512 路、SX-4/32 的
32 片），不是把 8 个核塞进一片。把 n_cores 和 n_dies 混在一个网格里扫，
既会把老节点误判成"不可行"，也会把光罩约束错加到系统上。
"""
from __future__ import annotations
import itertools
from dataclasses import dataclass, replace
from typing import Iterable, Sequence, Callable
from .system import SystemConfig, Metrics, evaluate, RETICLE_LIMIT_MM2
from .interconnect import link_of_kind


@dataclass(frozen=True)
class Objective:
    """name、取值函数、方向（'min' 或 'max'）。"""
    name: str
    fn: Callable[[Metrics], float]
    direction: str = "min"

    def value(self, m: Metrics) -> float:
        return self.fn(m)

    def better(self, a: float, b: float) -> bool:
        return a < b if self.direction == "min" else a > b


# 最小单元口径：单片
DIE_OBJECTIVES = (
    Objective("单片面积 mm²", lambda m: m.area_total, "min"),
    Objective("单片功耗 W", lambda m: m.power_total, "min"),
    Objective("单片成本 USD", lambda m: m.cost_usd, "min"),
    Objective("单片达成 GFLOPS", lambda m: m.achieved_gflops, "max"),
)

# 系统口径：多片 + 互联
SYS_OBJECTIVES = (
    Objective("单片面积 mm²", lambda m: m.area_total, "min"),
    Objective("系统功耗 W", lambda m: m.sys_power_w, "min"),
    Objective("系统成本 USD", lambda m: m.sys_cost_usd, "min"),
    Objective("系统达成 GFLOPS", lambda m: m.sys_achieved_gflops, "max"),
)

# 兼容旧口径
DEFAULT_OBJECTIVES = DIE_OBJECTIVES
COST_OBJECTIVES = DIE_OBJECTIVES


def dominates(a: Metrics, b: Metrics, objs: Sequence[Objective]) -> bool:
    not_worse = all(
        (o.value(a) <= o.value(b)) if o.direction == "min" else (o.value(a) >= o.value(b))
        for o in objs)
    strictly = any(o.better(o.value(a), o.value(b)) for o in objs)
    return not_worse and strictly


def pareto_front(points: Sequence[Metrics], objs: Sequence[Objective] = DIE_OBJECTIVES
                 ) -> list[Metrics]:
    """非支配集。先按第一目标最优排序，再只与当前前沿比较，复杂度 O(n·|front|·k)。

    直接两两比较是 O(n²)，在数万点的扫描上不可用。
    """
    signs = [1.0 if o.direction == "min" else -1.0 for o in objs]
    vals = [(tuple(sign * o.value(p) for sign, o in zip(signs, objs)), p) for p in points]
    vals.sort(key=lambda t: t[0])
    front, front_vals = [], []
    for v, p in vals:
        dominated = False
        for fv in front_vals:
            if all(a <= b for a, b in zip(fv, v)) and any(a < b for a, b in zip(fv, v)):
                dominated = True
                break
        if not dominated:
            front.append(p)
            front_vals.append(v)
    return front


def filter_constraints(points: Iterable[Metrics],
                       min_b_per_flop: float = 0.5,
                       min_achieved_fraction: float = 0.0,
                       reticle_limit: float | None = RETICLE_LIMIT_MM2,
                       max_area: float | None = None,
                       max_power: float | None = None,
                       require_issue: bool = False) -> list[Metrics]:
    """约束过滤。reticle_limit 约束的是**单片**面积，不是系统。"""
    out = []
    for m in points:
        if m.b_per_flop < min_b_per_flop:
            continue
        if m.achieved_fraction < min_achieved_fraction:
            continue
        if reticle_limit is not None and m.area_total > reticle_limit:
            continue
        if max_area is not None and m.area_total > max_area:
            continue
        if max_power is not None and m.sys_power_w > max_power:
            continue
        if require_issue and m.required_issue_width > m.cfg.scalar.eff_issue_width():
            continue
        out.append(m)
    return out


def _apply(base: SystemConfig, over: dict) -> SystemConfig:
    cfg = replace(base)
    cfg.vector = replace(base.vector)
    cfg.scalar = replace(base.scalar)
    cfg.memory = replace(base.memory)
    cfg.noc = replace(base.noc)
    cfg.link = replace(base.link)
    for k, v in over.items():
        if "." in k:
            head, attr = k.split(".", 1)
            sub = getattr(cfg, head)
            if not hasattr(sub, attr):
                raise KeyError(f"{head} 没有字段 {attr}")
            setattr(sub, attr, v)
        else:
            if not hasattr(cfg, k):
                raise KeyError(f"SystemConfig 没有字段 {k}")
            setattr(cfg, k, v)
    return cfg


def scan(base: SystemConfig, grid: dict[str, Sequence], objs=DIE_OBJECTIVES,
         **constraints) -> tuple[list[Metrics], list[Metrics]]:
    """对 grid 里每个维度的取值做笛卡尔积扫描。返回 (全部点, Pareto 前沿)。"""
    keys = list(grid)
    all_points: list[Metrics] = []
    for combo in itertools.product(*(grid[k] for k in keys)):
        all_points.append(evaluate(_apply(base, dict(zip(keys, combo)))))
    kept = filter_constraints(all_points, **constraints)
    return all_points, pareto_front(kept, objs)


def scan_min_unit(base: SystemConfig, grid: dict[str, Sequence],
                  objs=DIE_OBJECTIVES, **constraints) -> tuple[list[Metrics], list[Metrics]]:
    """只扫最小单元（n_cores=1、n_dies=1），返回 (全部点, 最小单元前沿)。

    grid 里若出现 n_cores / n_dies 会被忽略——这一层的定义就是单片单核。
    """
    g = {k: v for k, v in grid.items() if k not in ("n_cores", "n_dies")}
    b = replace(base, n_cores=1, n_dies=1)
    return scan(b, g, objs, **constraints)


def expand_multidie(units: Sequence[Metrics], dies_list: Sequence[int] = (1, 2, 4, 8, 16, 32),
                    link_kinds: Sequence[str] = ("board", "mcm"),
                    sharing: Sequence[str] = ("private", "shared"),
                    objs=SYS_OBJECTIVES, **constraints) -> tuple[list[Metrics], list[Metrics]]:
    """把最小单元点扩展成多片系统，叠加片间互联代价，再求系统前沿。

    n_dies=1 的点不叠加任何互联代价（link 强制为 none）。
    """
    out: list[Metrics] = []
    for m in units:
        for nd in dies_list:
            if nd == 1:
                out.append(evaluate(replace(m.cfg, n_dies=1, link=link_of_kind("none"))))
                continue
            for kind in link_kinds:
                for sh in sharing:
                    out.append(evaluate(replace(m.cfg, n_dies=nd,
                                                link=link_of_kind(kind, sh))))
    kept = filter_constraints(out, **constraints)
    return out, pareto_front(kept, objs)


def frontier_by_node(points: Sequence[Metrics], objs=DIE_OBJECTIVES
                     ) -> dict[str, list[Metrics]]:
    groups: dict[str, list[Metrics]] = {}
    for m in points:
        groups.setdefault(m.node.name, []).append(m)
    return {k: pareto_front(v, objs) for k, v in groups.items()}


def best_under_budget(points: Sequence[Metrics], budget: float, axis: str = "area",
                      nodes: Sequence[str] | None = None,
                      reticle_limit: float = RETICLE_LIMIT_MM2) -> dict[str, Metrics]:
    """在给定预算下，每个节点能拿到的最高性能。

    axis: "area"（单片面积）/ "power"（系统功耗）/ "cost"（系统成本）/ "board"（板级占位）
    """
    keys = {"area": lambda m: m.area_total,
            "power": lambda m: m.sys_power_w,
            "cost": lambda m: m.sys_cost_usd,
            "board": lambda m: m.sys_board_area_mm2}
    key = keys[axis]
    out: dict[str, Metrics] = {}
    for m in points:
        if key(m) > budget or m.area_total > reticle_limit:
            continue
        if nodes is not None and m.node.name not in nodes:
            continue
        cur = out.get(m.node.name)
        if cur is None or m.sys_achieved_gflops > cur.sys_achieved_gflops:
            out[m.node.name] = m
    return out


def budget_table(best: dict[str, Metrics], budget: float, axis: str = "area") -> str:
    unit = {"area": "mm²（单片）", "power": "W（系统）",
            "cost": "USD（系统）", "board": "mm²（板级）"}[axis]
    rows = ["| 节点 | 片数 | 核×lane | 内存 | 单片 mm² | 系统 W | 系统 GFLOPS | 系统 USD | 板级 mm² | 扩展效率 |",
            "|---|---|---|---|---|---|---|---|---|---|"]
    for name, m in sorted(best.items(), key=lambda kv: -kv[1].sys_achieved_gflops):
        rows.append(f"| {name} | {m.cfg.n_dies} | {m.cfg.n_cores}×{m.cfg.vector.lanes} | "
                    f"{m.cfg.memory.gen}×{m.cfg.memory.n_units} | {m.area_total:.1f} | "
                    f"{m.sys_power_w:.1f} | {m.sys_achieved_gflops:.1f} | "
                    f"{m.sys_cost_usd:.2f} | {m.sys_board_area_mm2:.0f} | "
                    f"{m.scaling_efficiency*100:.0f}% |")
    return f"预算 {budget:g} {unit}（单片不超过光罩 {RETICLE_LIMIT_MM2:g} mm²）\n" + "\n".join(rows)


def frontier_table(front: Sequence[Metrics], objs=DIE_OBJECTIVES, system: bool = False) -> str:
    if system:
        head = ("| 节点 | 片数 | 核×lane | 内存 | 互联 | 单片 mm² | 系统 W | 系统 GFLOPS | "
                "系统 USD | 板级 mm² | 扩展效率 |")
        sep = "|" + "---|" * 11
    else:
        head = "| 节点 | 核×lane | 内存 | 单片 mm² | 单片 W | 单片 GFLOPS | 单片 USD | B/FLOP |"
        sep = "|" + "---|" * 8
    rows = [head, sep]
    for m in sorted(front, key=lambda m: -(m.sys_achieved_gflops if system else m.achieved_gflops)):
        if system:
            lk = f"{m.cfg.link.kind}/{m.cfg.link.memory_sharing}"
            rows.append(f"| {m.node.name} | {m.cfg.n_dies} | {m.cfg.n_cores}×{m.cfg.vector.lanes} | "
                        f"{m.cfg.memory.gen}×{m.cfg.memory.n_units} | {lk} | "
                        f"{m.area_total:.1f} | {m.sys_power_w:.1f} | {m.sys_achieved_gflops:.1f} | "
                        f"{m.sys_cost_usd:.2f} | {m.sys_board_area_mm2:.0f} | "
                        f"{m.scaling_efficiency*100:.0f}% |")
        else:
            rows.append(f"| {m.node.name} | {m.cfg.n_cores}×{m.cfg.vector.lanes} | "
                        f"{m.cfg.memory.gen}×{m.cfg.memory.n_units} | {m.area_total:.1f} | "
                        f"{m.power_total:.1f} | {m.achieved_gflops:.1f} | {m.cost_usd:.2f} | "
                        f"{m.b_per_flop:.2f} |")
    return "\n".join(rows)
