# -*- coding: utf-8 -*-
"""片间互联：多片方案的引脚、封装、板级与交叉开关代价。

为什么需要这个模块
------------------
第 27 章的节点扫描在"单片 8 核"的框架下得出"0.5 μm–0.18 μm 不可行"，理由是裸片
放不进光罩。但早期 SX 的多核根本不是把 8 个核放进一片，而是**多片 + 板级交叉开关**：
SX-2（1983）用 512 路交叉主存拿 11 GB/s，SX-4/32（1994）是 32 个 0.35 μm 处理器芯片。
光罩上限约束的是**单片**，不是系统；把多片建模进来，老节点的可行域会完全不同。

代价模型
--------
每片的互联代价 = 链路引脚 + 封装 + 板级占位；共享内存还要加一个交叉开关，
其代价随端口数**平方**增长（SX-2 的 512 路就是这条规律的极端情形）。

    bw_per_die  = link_width_bits · lanes_per_die · data_rate_gts / 8        [GB/s]
    pins_per_die= link_width_bits · lanes_per_die · pin_overhead
    pkg_usd     = pkg_fixed_usd + pkg_usd_per_pin · pins_per_die
    switch_usd  = switch_usd_per_port² · n_dies²      （仅 memory_sharing="shared"）
    power       = bw · 8 · serdes_pj_per_bit · 1e-12  （每片）

口径提醒
--------
板级占位与封装面积**不计入裸片面积**（裸片面积受光罩约束，板级占位不受）。
它们单独记在 Metrics.board_area_mm2 里。
"""
from __future__ import annotations
from dataclasses import dataclass, field
from .params import Param, P


@dataclass
class DieLinkConfig:
    """片间互联。kind="none" 时全部代价为 0，等价于单片方案。"""
    kind: str = "none"                 # none | board | mcm
    link_width_bits: int = 16          # 每条链路数据位宽
    lanes_per_die: int = 8             # 每片链路条数
    data_rate_gts: float = 1.0         # 每引脚 GT/s
    pin_overhead: float = 1.3          # CA / 时钟 / 电源引脚放大
    memory_sharing: str = "private"    # private：每片自带内存；shared：经交叉开关共享
    pkg_fixed_usd: float = 0.20        # 每片封装固定成本
    pkg_usd_per_pin: float = 0.001     # 每引脚封装成本
    board_usd_per_die: float = 0.15    # 每片板级占位（PCB、连接器、去耦）
    board_area_factor: float = 2.5     # 板级占位面积 / 裸片面积
    switch_usd_per_port2: float = 0.05  # 交叉开关每端口平方成本（仅 shared）
    serdes_pj_per_bit: float = 8.0     # 链路每比特能耗
    latency_ns: float = 0.0            # 单跳延迟（仅记录，本轮不参与性能）
    seal_ring_mm2: float = 2.0         # 多片时每片独立切割道/封边/Uncore 固定面积开销
    comm_overhead_per_doubling: float = 0.03  # 私有内存多片每翻倍一次片数的通信/同步开销（0 = 理想并行）

    # ---------------- 带宽与引脚 ----------------
    @property
    def enabled(self) -> bool:
        return self.kind != "none" and self.lanes_per_die > 0

    def bw_per_die_gbs(self) -> float:
        if not self.enabled:
            return float("inf")
        return self.link_width_bits * self.lanes_per_die * self.data_rate_gts / 8.0

    def pins_per_die(self) -> int:
        if not self.enabled:
            return 0
        return int(round(self.link_width_bits * self.lanes_per_die * self.pin_overhead))

    # ---------------- 片上 SerDes/I/O PHY 硅面积 ----------------
    def phy_area_mm2(self, node, n_dies: int = 1) -> float:
        """多片时每片片间互联 SerDes/I/O PHY 及独立封边的硅面积（mm²）。"""
        if not self.enabled or n_dies <= 1:
            return 0.0
        # 硅中介层（mcm/UCIe）焊盘密度高于板级封装，按 0.25 折算焊盘占位
        pitch_scale = 0.25 if self.kind == "mcm" else 1.0
        return node.pad_area_mm2(self.pins_per_die(), overhead=2.0 * pitch_scale) + self.seal_ring_mm2

    # ---------------- 私有内存多片扩展折损 ----------------
    def private_scaling_factor(self, n_dies: int) -> float:
        """私有内存多片耦合负载的并行扩展效率：1 / (1 + c · log2(n_dies))。"""
        if not self.enabled or n_dies <= 1 or self.memory_sharing != "private":
            return 1.0
        if self.comm_overhead_per_doubling <= 0.0:
            return 1.0
        import math
        return 1.0 / (1.0 + self.comm_overhead_per_doubling * math.log2(n_dies))

    # ---------------- 成本 ----------------
    def package_usd_per_die(self) -> float:
        if not self.enabled:
            return 0.0
        return self.pkg_fixed_usd + self.pkg_usd_per_pin * self.pins_per_die()

    def switch_usd(self, n_dies: int) -> float:
        if not self.enabled or self.memory_sharing != "shared" or n_dies <= 1:
            return 0.0
        return self.switch_usd_per_port2 * n_dies * n_dies

    def cost_usd(self, n_dies: int) -> float:
        if not self.enabled or n_dies <= 1:
            return 0.0
        return (n_dies * (self.package_usd_per_die() + self.board_usd_per_die)
                + self.switch_usd(n_dies))

    # ---------------- 面积（板级，不计入裸片）----------------
    def board_area_mm2(self, n_dies: int, die_area_mm2: float) -> float:
        if not self.enabled or n_dies <= 1:
            return 0.0
        return n_dies * die_area_mm2 * self.board_area_factor

    # ---------------- 功耗 ----------------
    def power_w(self, n_dies: int) -> float:
        if not self.enabled or n_dies <= 1:
            return 0.0
        return n_dies * self.bw_per_die_gbs() * 1e9 * 8.0 * self.serdes_pj_per_bit * 1e-12

    # ---------------- 系统带宽 ----------------
    def sys_mem_bw_gbs(self, n_dies: int, die_mem_bw_gbs: float) -> float:
        """系统内存带宽。

        private：每片自带内存通道，线性叠加，互联不构成约束（SX-4/32 的做法）。
        shared ：经交叉开关共享，互联带宽成为上限（SX-2 的 512 路交叉主存）。
        """
        if not self.enabled or n_dies <= 1:
            return die_mem_bw_gbs * n_dies
        if self.memory_sharing == "private":
            return die_mem_bw_gbs * n_dies
        return min(die_mem_bw_gbs * n_dies, self.bw_per_die_gbs() * n_dies)


# 典型取值。板级一档按 1990 年代 PGA + 板级走线标定，mcm 一档按 UCIe 级硅中介层标定。
LINK_KINDS: dict[str, dict] = {
    "none": dict(link_width_bits=0, lanes_per_die=0, data_rate_gts=0.0,
                 pkg_fixed_usd=0.0, pkg_usd_per_pin=0.0, board_usd_per_die=0.0,
                 serdes_pj_per_bit=0.0, switch_usd_per_port2=0.0, latency_ns=0.0),
    "board": dict(link_width_bits=16, lanes_per_die=8, data_rate_gts=1.0,
                  pkg_fixed_usd=0.20, pkg_usd_per_pin=0.001, board_usd_per_die=0.15,
                  serdes_pj_per_bit=8.0, switch_usd_per_port2=0.05, latency_ns=40.0),
    "mcm": dict(link_width_bits=64, lanes_per_die=8, data_rate_gts=10.0,
                pkg_fixed_usd=0.80, pkg_usd_per_pin=0.002, board_usd_per_die=0.05,
                serdes_pj_per_bit=1.5, switch_usd_per_port2=0.50, latency_ns=2.0),
}


def link_of_kind(kind: str, memory_sharing: str = "private", **over) -> DieLinkConfig:
    if kind not in LINK_KINDS:
        raise KeyError(f"未知互联类型 {kind!r}；可选：{', '.join(LINK_KINDS)}")
    kw = dict(LINK_KINDS[kind])
    kw["memory_sharing"] = memory_sharing
    kw.update(over)
    return DieLinkConfig(kind=kind, **kw)


def link_table() -> str:
    rows = ["| 类型 | 链路位宽 | 每片条数 | 速率 GT/s | 每片带宽 GB/s | 每片引脚 | 每片封装+板级 USD | SerDes pJ/b | 单跳延迟 ns |",
            "|---|---|---|---|---|---|---|---|---|"]
    for k, d in LINK_KINDS.items():
        c = link_of_kind(k)
        rows.append(f"| {k} | {c.link_width_bits} | {c.lanes_per_die} | {c.data_rate_gts:g} | "
                    f"{c.bw_per_die_gbs() if c.enabled else 0:.0f} | {c.pins_per_die()} | "
                    f"{c.package_usd_per_die() + c.board_usd_per_die:.2f} | "
                    f"{c.serdes_pj_per_bit:g} | {c.latency_ns:g} |")
    return "\n".join(rows)
