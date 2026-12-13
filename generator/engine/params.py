# -*- coding: utf-8 -*-
"""参数与溯源基础设施。

每个数值都是 Param(value, src, conf)。conf 取值：
  measured      来自实测算例或 die shot
  published     来自论文/厂商公开文档
  interpolated  在两个已知点之间插值
  extrapolated  超出已知范围按规律外推
  assumed       工程假设，无直接依据
"""
from __future__ import annotations
import math
from dataclasses import dataclass, field, replace
from typing import Any, Sequence

CONF_RANK = {"measured": 0, "published": 1, "interpolated": 2,
             "extrapolated": 3, "assumed": 4}


@dataclass(frozen=True)
class Param:
    value: float
    src: str = ""
    conf: str = "assumed"

    def __mul__(self, o): return Param(self.value * _v(o), self.src, self.conf)
    def __rmul__(self, o): return self.__mul__(o)
    def __truediv__(self, o): return Param(self.value / _v(o), self.src, self.conf)
    def __add__(self, o): return Param(self.value + _v(o), self.src, self.conf)
    def __radd__(self, o): return self.__add__(o)
    def __sub__(self, o): return Param(self.value - _v(o), self.src, self.conf)
    def __rsub__(self, o): return Param(_v(o) - self.value, self.src, self.conf)
    def __pow__(self, o): return Param(self.value ** _v(o), self.src, self.conf)
    def __neg__(self): return Param(-self.value, self.src, self.conf)
    def __float__(self): return float(self.value)
    def __repr__(self): return f"{self.value:g}"


def _v(x) -> float:
    return x.value if isinstance(x, Param) else float(x)


def P(value, src="", conf="assumed") -> Param:
    """简写构造器。"""
    return Param(float(value), src, conf)


def worst_conf(*ps: Param) -> str:
    return max((p.conf for p in ps), key=lambda c: CONF_RANK.get(c, 9))


def loglog_interp(x: float, xs: Sequence[float], ys: Sequence[float],
                  extrap_exp: float | None = None) -> float:
    """log-log 空间分段线性插值；超出范围时按给定指数外推（默认用端点斜率）。"""
    pts = sorted(zip(xs, ys))
    xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
    lx, ly = [math.log(v) for v in xs], [math.log(v) for v in ys]
    x = math.log(max(x, 1e-12))
    if x <= lx[0]:
        e = extrap_exp if extrap_exp is not None else (ly[1] - ly[0]) / (lx[1] - lx[0])
        return math.exp(ly[0] + e * (x - lx[0]))
    if x >= lx[-1]:
        e = extrap_exp if extrap_exp is not None else (ly[-1] - ly[-2]) / (lx[-1] - lx[-2])
        return math.exp(ly[-1] + e * (x - lx[-1]))
    for i in range(len(lx) - 1):
        if lx[i] <= x <= lx[i + 1]:
            t = (x - lx[i]) / (lx[i + 1] - lx[i])
            return math.exp(ly[i] + t * (ly[i + 1] - ly[i]))
    raise ValueError("unreachable")


def fit_power_law(xs: Sequence[float], ys: Sequence[float]) -> float:
    """最小二乘拟合 y = a·x^b 的指数 b。"""
    lx = [math.log(v) for v in xs]; ly = [math.log(v) for v in ys]
    n = len(lx); mx = sum(lx) / n; my = sum(ly) / n
    num = sum((a - mx) * (b - my) for a, b in zip(lx, ly))
    den = sum((a - mx) ** 2 for a in lx)
    return num / den if den else 1.0


def fmt_prov(params: dict[str, Param]) -> str:
    """把一组参数渲染成带置信度的 Markdown 表。"""
    rows = ["| 参数 | 值 | 置信度 | 来源 |", "|---|---|---|---|"]
    for k, p in params.items():
        rows.append(f"| {k} | {p.value:.4g} | {p.conf} | {p.src} |")
    return "\n".join(rows)


@dataclass
class Override:
    """从配置文件注入的覆盖值，键是 '模块.参数' 形式的点路径。"""
    items: dict[str, float] = field(default_factory=dict)

    def apply(self, table: dict[str, dict[str, Param]], prefix: str) -> list[str]:
        hit = []
        for key, val in self.items.items():
            if not key.startswith(prefix + "."):
                continue
            name = key.split(".", 1)[1]
            for _, d in table.items():
                if name in d:
                    old = d[name]
                    d[name] = Param(float(val), f"override:{key}", old.conf)
                    hit.append(key)
        return hit
