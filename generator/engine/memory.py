# -*- coding: utf-8 -*-
"""存储代际表：SDRAM（1993）→ DDR5（2022）、GDDR3（2004）→ GDDR7（2024）。

口径说明（重要）
----------------
每比特能耗 e_bit 采用**全通道口径**（DRAM 芯片 + 通道 I/O + 控制器侧），锚点是
DDR3 = 70 pJ/bit（Malladi 等 ISCA'12，100% 总线利用率，含约 40% 静态分量）。
NVIDIA MICRO'17 给出的 GDDR5 14.0 pJ/bit 与 HBM2 3.97 pJ/bit 是 **DRAM 芯片口径**，
不含板级通道，不能与全通道口径混用；本模型不采用它们做锚点，只在报告里列出差异。

模型
----
e_bit = e_core_ref · (dram_feature / dram_feature_ref) + 0.25 · c_bus · Vdd² · k_io

  e_core_ref        参考 DRAM 核每比特能耗，在 DDR3（dram_feature_ref = 0.065 um）上标定为 64 pJ
  c_bus             每引脚板级电容，pF（点对点的 GDDR 明显低于多负载的 DDR）
  k_io              驱动与接收开销系数，默认 2.0

带宽 = data_rate_mts · chan_width_bits · chans_per_device / 8 / 1000  [GB/s 每单元]
有效带宽 = 峰值 × efficiency（默认 0.85）
"""
from __future__ import annotations
from dataclasses import dataclass
from .params import Param, P
from .nodes import Node

E_CORE_REF_PJ = P(64.0, "Malladi ISCA'12：DDR3 全通道 70 pJ/bit 扣除 I/O 后反推", "measured")
DRAM_FEATURE_REF_UM = P(0.065, "DDR3 主流 DRAM 工艺", "assumed")
K_IO = P(2.0, "驱动与接收开销系数", "assumed")


@dataclass(frozen=True)
class MemGen:
    name: str
    year: int
    kind: str                    # sdram | ddr | gddr | hbm
    data_rate_mts: Param         # 每引脚 MT/s（GDDR 为 Gb/s）
    chan_width_bits: Param       # 每通道数据位宽
    chans_per_device: Param      # 每器件通道数
    vdd: Param
    banks: Param
    prefetch_n: Param
    device_gb: Param
    c_bus_pf: Param
    dram_feature_um: Param
    cost_usd_gb: Param
    pins_per_unit: Param         # 每通道/器件的信号引脚数（含 DQ 与 CA）
    in_scan: bool = True
    e_core_override_pj: Param | None = None  # 直接给定 DRAM 核每比特能耗（跨口径修正）

    @property
    def bw_per_unit_gbs(self) -> float:
        """每单元（DDR 为通道，GDDR 为器件）峰值带宽，GB/s。"""
        return (self.data_rate_mts.value * self.chan_width_bits.value
                * self.chans_per_device.value / 8.0 / 1000.0)

    def e_bit_pj(self) -> float:
        """全通道口径每比特能耗，pJ。"""
        return self.e_core_pj() + self.e_io_pj()

    def e_core_pj(self) -> float:
        if self.e_core_override_pj is not None:
            return self.e_core_override_pj.value
        return E_CORE_REF_PJ.value * (self.dram_feature_um.value / DRAM_FEATURE_REF_UM.value)

    def e_io_pj(self) -> float:
        return 0.25 * self.c_bus_pf.value * self.vdd.value ** 2 * K_IO.value


def _m(name, year, kind, rate, cw, cpd, vdd, banks, pref, dev_gb, cbus, dfeat, cost, pins,
       conf="published", in_scan=True, ecore=None):
    return MemGen(name, year, kind,
                  P(rate, f"{name} 每引脚速率", conf), P(cw, f"{name} 通道位宽", conf),
                  P(cpd, f"{name} 每器件通道数", conf), P(vdd, f"{name} 工作电压", conf),
                  P(banks, f"{name} bank 数", conf), P(pref, f"{name} 预取深度", conf),
                  P(dev_gb, f"{name} 单器件典型容量", "assumed"),
                  P(cbus, f"{name} 每引脚板级电容", "assumed"),
                  P(dfeat, f"{name} DRAM 工艺特征尺寸", "assumed"),
                  P(cost, f"{name} 每 GB 成本", "assumed"),
                  P(pins, f"{name} 每单元信号引脚数", "assumed"),
                  in_scan,
                  P(ecore, f"{name} DRAM 核每比特能耗（跨口径修正）", "measured")
                  if ecore is not None else None)


MEMGENS: dict[str, MemGen] = {m.name: m for m in [
    # ---- SDRAM ----
    _m("SDRAM-100", 1993, "sdram", 100, 64, 1, 3.3, 4, 1, 0.0625, 10.0, 0.350, 8.0, 100),
    _m("SDRAM-133", 1998, "sdram", 133, 64, 1, 3.3, 4, 1, 0.125, 10.0, 0.250, 6.0, 100),
    # ---- DDR ----
    _m("DDR-266", 2000, "ddr", 266, 64, 1, 2.5, 4, 2, 0.125, 8.0, 0.220, 5.0, 100),
    _m("DDR-400", 2002, "ddr", 400, 64, 1, 2.5, 4, 2, 0.25, 8.0, 0.180, 4.0, 100),
    _m("DDR2-800", 2005, "ddr", 800, 64, 1, 1.8, 8, 4, 0.5, 6.0, 0.130, 3.0, 100),
    _m("DDR3-1600", 2008, "ddr", 1600, 64, 1, 1.5, 8, 8, 1.0, 5.0, 0.065, 2.5, 100),
    _m("DDR4-3200", 2016, "ddr", 3200, 64, 1, 1.2, 16, 8, 4.0, 4.0, 0.032, 1.5, 100),
    _m("DDR5-6400", 2022, "ddr", 6400, 64, 1, 1.1, 32, 16, 16.0, 3.0, 0.014, 1.0, 100),
    # ---- GDDR ----
    _m("GDDR3-1600", 2004, "gddr", 1600, 32, 1, 1.8, 8, 4, 0.25, 4.0, 0.130, 4.0, 45),
    _m("GDDR4-2400", 2006, "gddr", 2400, 32, 1, 1.8, 8, 8, 0.5, 4.0, 0.090, 4.0, 45),
    _m("GDDR5-6000", 2009, "gddr", 6000, 32, 1, 1.5, 16, 8, 1.0, 2.5, 0.045, 3.0, 45),
    _m("GDDR5X-11000", 2016, "gddr", 11000, 32, 1, 1.35, 16, 8, 1.0, 2.5, 0.032, 3.0, 45),
    _m("GDDR6-16000", 2018, "gddr", 16000, 16, 2, 1.35, 16, 16, 2.0, 2.0, 0.022, 3.0, 45),
    _m("GDDR7-32000", 2024, "gddr", 32000, 8, 4, 1.1, 32, 16, 2.0, 1.5, 0.014, 3.5, 45),
    # ---- HBM（仅作参照，不进入本轮扫描）----
    _m("HBM2-2000", 2017, "hbm", 2000, 128, 8, 1.2, 16, 8, 8.0, 0.5, 0.020, 30.0, 1100,
       in_scan=False, ecore=5.6),
    _m("HBM3-6400", 2023, "hbm", 6400, 128, 8, 1.1, 32, 16, 24.0, 0.4, 0.014, 30.0, 1100,
       in_scan=False, ecore=4.5),
]}

SCAN_GENS = [m.name for m in MEMGENS.values() if m.in_scan]


@dataclass
class MemoryConfig:
    """一个具体的内存配置。"""
    gen: str
    n_units: int                 # DDR：通道数；GDDR：器件数；HBM：堆数
    devices_per_unit: int = 1    # 每单元器件数（只影响容量与静态功耗）
    efficiency: float = 0.85     # 有效带宽 / 峰值带宽

    @property
    def g(self) -> MemGen:
        return MEMGENS[self.gen]

    def peak_bw_gbs(self) -> float:
        return self.g.bw_per_unit_gbs * self.n_units

    def eff_bw_gbs(self) -> float:
        return self.peak_bw_gbs() * self.efficiency

    def capacity_gb(self) -> float:
        return self.g.device_gb.value * self.n_units * self.devices_per_unit

    def data_pins(self) -> int:
        return int(self.g.chan_width_bits.value * self.g.chans_per_device.value * self.n_units)

    def total_pins(self) -> int:
        return int(self.g.pins_per_unit.value * self.n_units)

    def phy_area_mm2(self, node: Node, pad_overhead: float = 2.0) -> float:
        """PHY / 焊盘面积，mm²。HBM 用微凸块（间距取节点的 0.55×）。"""
        if self.g.kind == "hbm":
            p_mm = node.pad_pitch_um.value * 0.55 * 1e-3
            return self.total_pins() * p_mm * p_mm * pad_overhead
        return node.pad_area_mm2(self.total_pins(), pad_overhead)

    def power_w(self, utilization: float = 1.0) -> float:
        """按给定带宽利用率估算内存功耗（含 DRAM 与通道 I/O，不含控制器逻辑）。"""
        bits_per_s = self.eff_bw_gbs() * 1e9 * 8.0 * utilization   # GB/s → bit/s
        dyn = bits_per_s * self.g.e_bit_pj() * 1e-12
        static = self.g.device_gb.value * 0  # 静态已含在 e_bit 的 40% 分量里
        return dyn + static

    def cost_usd(self) -> float:
        return self.capacity_gb() * self.g.cost_usd_gb.value


def memgen_table() -> str:
    rows = ["| 代际 | 年份 | 速率 MT/s | 单元位宽 | 单元峰值 GB/s | Vdd | bank | 预取 | "
            "DRAM 工艺 um | e_core pJ/b | e_io pJ/b | e_bit pJ/b |",
            "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for m in MEMGENS.values():
        tag = "" if m.in_scan else "（参照）"
        rows.append(f"| {m.name}{tag} | {m.year} | {m.data_rate_mts.value:g} | "
                    f"{int(m.chan_width_bits.value * m.chans_per_device.value)} | "
                    f"{m.bw_per_unit_gbs:.1f} | {m.vdd.value:g} | {int(m.banks.value)} | "
                    f"{int(m.prefetch_n.value)}n | {m.dram_feature_um.value:g} | "
                    f"{m.e_core_pj():.1f} | {m.e_io_pj():.1f} | {m.e_bit_pj():.1f} |")
    return "\n".join(rows)
