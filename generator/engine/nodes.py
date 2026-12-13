# -*- coding: utf-8 -*-
"""工艺节点表：0.5 um（1991）→ 5 nm（2020）。

字段与置信度
------------
feature_um        标称特征尺寸（DRAM 半间距 / 栅长口径混用，跨代比较时只看趋势）
vdd               核电压
logic_kge_mm2     标准单元 NAND2 等效密度（kGE/mm²，约 70% 利用率）
sram_kb_mm2       SRAM 宏有效密度（KB/mm²，已含外围，效率约 0.72）
fo4_ps            FO4 延迟
fmax_ghz          深度流水数据通路可达频率（不含降额）
pad_pitch_um      I/O 焊盘间距
overhead          布线 + 焊盘 + 模拟 + PLL 的面积放大系数
leak_mw_mm2       单位面积静态功耗

SRAM 密度用 bitcell 面积锚定：0.171(32nm)、0.346(45nm)、0.570(65nm)、0.0499(14nm HD)、
0.070(16nm FF+)、0.021(2nm) 为公开值，其余按每代约 1.8× 面积比外推。
逻辑密度锚点：65nm 900 kGate/mm²、90nm 400 kGate/mm² 为公开值，其余按每代 1.35–1.9× 缩放。
"""
from __future__ import annotations
from dataclasses import dataclass
from .params import Param, P


@dataclass(frozen=True)
class Node:
    name: str
    year: int
    feature_um: Param
    vdd: Param
    logic_kge_mm2: Param
    sram_kb_mm2: Param
    fo4_ps: Param
    fmax_ghz: Param
    pad_pitch_um: Param
    overhead: Param
    leak_mw_mm2: Param
    cost_usd_mm2: Param          # 基准面积（100 mm²）下的每平方毫米成本
    die_overhead: Param          # 节点相关整片级布线/顶层开销系数（第 27 章反解）
    dff_ratio: Param             # 同节点 DFF / NAND2 面积比（第 27 章 PDK 实测）
    defect_density_cm2: Param    # 晶圆缺陷密度 D0（个/cm²），用于负二项式良率模型

    # ---------- 面积换算 ----------
    @property
    def dff_kge_mm2(self) -> float:
        """触发器等效逻辑密度（kGE/mm²），等于 NAND2 密度除以 DFF/NAND2 面积比。"""
        return self.logic_kge_mm2.value / self.dff_ratio.value

    def effective_logic_kge(self, f_dff: float = 0.0) -> float:
        """含触发器面积占比 f_dff 时的有效逻辑密度（kGE/mm²）。

        f_dff=0 时退化为纯 NAND2 密度（用于已含真实混合比例的硅片锚点）。
        """
        d_nand = self.logic_kge_mm2.value
        if f_dff <= 0.0:
            return d_nand
        return 1.0 / ((1.0 - f_dff) / d_nand + f_dff / self.dff_kge_mm2)

    def logic_area(self, kge: float, f_dff: float = 0.0) -> float:
        """kGE → mm²（不含布线与焊盘开销）。"""
        return kge / self.effective_logic_kge(f_dff)

    def sram_area(self, bits: float, realization: float = 0.70) -> float:
        """bit → mm²。realization 为宏碎片化与多端口折损系数（默认 0.70）。"""
        return bits / 8.0 / 1024.0 / (self.sram_kb_mm2.value * realization)

    def total_area(self, kge: float, bits: float, f_dff: float = 0.0) -> float:
        """逻辑 + SRAM，再乘布线/焊盘开销系数。"""
        return (self.logic_area(kge, f_dff) + self.sram_area(bits)) * self.overhead.value

    # ---------- 良率与成本 ----------
    def yield_factor(self, area_mm2: float, alpha: float = 3.0) -> float:
        """负二项式良率模型 Y = (1 + D0 · A_cm2 / alpha)^(-alpha)。"""
        a_cm2 = max(area_mm2, 0.0) / 100.0
        return (1.0 + self.defect_density_cm2.value * a_cm2 / alpha) ** (-alpha)

    def die_cost_usd(self, area_mm2: float, ref_area_mm2: float = 100.0) -> float:
        """计入良率折损后的单颗合格裸片成本（USD）。

        在 ref_area_mm2（默认 100 mm²）处与线性基准 area × cost_usd_mm2 一致；
        裸片逼近光罩上限时，有效单价随良率下降而上升。
        """
        y_ref = self.yield_factor(ref_area_mm2)
        y_die = max(self.yield_factor(area_mm2), 1e-6)
        return area_mm2 * self.cost_usd_mm2.value * (y_ref / y_die)

    # ---------- 能耗换算 ----------
    def e_gate_pj(self, c0: float = 0.112) -> float:
        """单次 NAND2 翻转能耗（含局部布线负载），pJ。

        e = c0 · feature_um · Vdd²。c0 标定到 22 nm / 0.9 V 下约 2.0 fJ。
        """
        return c0 * self.feature_um.value * self.vdd.value ** 2

    def e_sram_pj_per_bit(self, c1: float = 1.11) -> float:
        """SRAM 每 bit 读/写能耗，pJ。c1 标定到 45 nm / 1.0 V 下约 0.05 pJ/bit。"""
        return c1 * self.feature_um.value * self.vdd.value ** 2

    # ---------- 频率 ----------
    def freq_ghz(self, derate: float = 0.55) -> float:
        """实际工作频率。向量机普遍跑在节点 fmax 的 0.4–0.6（VE10 约 0.35）。"""
        return self.fmax_ghz.value * derate

    # ---------- 焊盘 ----------
    def pad_area_mm2(self, n_pins: int, overhead: float = 2.0) -> float:
        """n_pins 个信号引脚占用的 PHY/焊盘面积，mm²。

        pad_area = n_pins · (pitch)² · overhead。overhead=2 覆盖 ESD、驱动、阻抗匹配。
        """
        p_mm = self.pad_pitch_um.value * 1e-3
        return n_pins * p_mm * p_mm * overhead


def _n(name, year, feat, vdd, logic, sram, fo4, fmax, pitch, ovh, leak,
       c_logic, c_sram, c_fo4, c_fmax, c_pitch, c_ovh, c_leak):
    cost = _COST_USD_MM2[name]
    die_ovh, die_src, die_conf = _DIE_OVERHEAD[name]
    dff_r, dff_src, dff_conf = _DFF_RATIO[name]
    d0 = _DEFECT_DENSITY_CM2[name]
    return Node(name, year,
                P(feat, f"{name} 标称特征尺寸", "published"),
                P(vdd, f"{name} 核电压", "published"),
                P(logic, c_logic[1], c_logic[0]),
                P(sram, c_sram[1], c_sram[0]),
                P(fo4, c_fo4[1], c_fo4[0]),
                P(fmax, c_fmax[1], c_fmax[0]),
                P(pitch, c_pitch[1], c_pitch[0]),
                P(ovh, c_ovh[1], c_ovh[0]),
                P(leak, c_leak[1], c_leak[0]),
                P(cost, "基准面积（100 mm²）下的每平方毫米成本，"
                        "按每代约 1.6× 增长外推，实际裸片另乘负二项式良率因子", "assumed"),
                P(die_ovh, die_src, die_conf),
                P(dff_r, dff_src, dff_conf),
                P(d0, f"{name} 成熟量产缺陷密度（个/cm²）", "assumed"))


# 每平方毫米量产成本（100 mm² 基准）。锚点：28 nm 约 0.035 USD/mm²、5 nm 约 0.30 USD/mm²，
# 其余按每代约 1.6× 增长插值/外推。这是全模型里最弱的一组数，只用于看趋势。
_COST_USD_MM2 = {'0.5um': 0.0004, '0.35um': 0.0007, '0.25um': 0.0012, '0.18um': 0.002, '0.15um': 0.0028, '0.13um': 0.004, '90nm': 0.007, '65nm': 0.011, '45nm': 0.018, '32/28nm': 0.035, '22nm': 0.055, '16/14nm': 0.09, '10nm': 0.14, '7nm': 0.2, '5nm': 0.3}

# 节点相关整片布线/顶层开销系数（计入 f_dff=0.38 触发器面积占比后，
# 老节点由 SX-4/SX-6 反解为 2.23–2.27，16/14 nm 由 VE10（494 mm²）反解为 2.00，
# 不再需要 4.4 倍黑盒常数，VE10 可解释模块占比从 28% 提升至 54%）。
_DIE_OVERHEAD = {
    '0.5um':   (2.23, "老节点段沿用 SX-4 反解值（含 f_dff=38%）", "extrapolated"),
    '0.35um':  (2.23, "由 SX-4（8 片合计 1600 mm²）反解", "measured"),
    '0.25um':  (2.25, "0.35 与 0.15 μm 几何插值", "interpolated"),
    '0.18um':  (2.26, "0.35 与 0.15 μm 几何插值", "interpolated"),
    '0.15um':  (2.27, "由 SX-6（432 mm²）反解", "measured"),
    '0.13um':  (2.25, "0.15 μm 与 16/14 nm 之间插值", "interpolated"),
    '90nm':    (2.20, "0.15 μm 与 16/14 nm 之间插值", "interpolated"),
    '65nm':    (2.15, "0.15 μm 与 16/14 nm 之间插值", "interpolated"),
    '45nm':    (2.12, "0.15 μm 与 16/14 nm 之间插值", "interpolated"),
    '32/28nm': (2.08, "0.15 μm 与 16/14 nm 之间插值", "interpolated"),
    '22nm':    (2.04, "0.15 μm 与 16/14 nm 之间插值", "interpolated"),
    '16/14nm': (2.00, "计入 f_dff=38% 后由 VE10（494 mm²）反解，残差 <0.2%", "measured"),
    '10nm':    (2.00, "沿用 16/14 nm 先进节点反解值", "extrapolated"),
    '7nm':     (2.00, "沿用 16/14 nm 先进节点反解值", "extrapolated"),
    '5nm':     (2.00, "沿用 16/14 nm 先进节点反解值", "extrapolated"),
}

# 同节点 DFF / NAND2 面积比（第 27 章七个开源 PDK 实测：老节点 5.33–6.00，7 nm Liberty 3.33）
_DFF_RATIO = {
    '0.5um':   (5.80, "沿用老节点实测带（NSPL 3.67 为 12 轨教学下界）", "assumed"),
    '0.35um':  (5.80, "沿用 GF180 7T 实测 5.80", "extrapolated"),
    '0.25um':  (5.80, "沿用 GF180 7T 实测 5.80", "extrapolated"),
    '0.18um':  (5.80, "GF180 5V 7T 实测 5.80（9T 5.60）", "measured"),
    '0.15um':  (5.60, "介于 GF180 5.80 与 sky130 5.33 之间", "interpolated"),
    '0.13um':  (5.33, "sky130 HD 实测 5.33（IHP 7.25）", "measured"),
    '90nm':    (5.60, "sky130 与 ICsprout55 之间插值", "interpolated"),
    '65nm':    (5.80, "sky130 与 ICsprout55 之间插值", "interpolated"),
    '45nm':    (6.00, "沿用 ICsprout55 7T 实测 6.00", "extrapolated"),
    '32/28nm': (5.50, "45 nm 与 7 nm 之间插值", "interpolated"),
    '22nm':    (5.00, "45 nm 与 7 nm 之间插值", "interpolated"),
    '16/14nm': (4.40, "45 nm 与 7 nm 之间插值", "interpolated"),
    '10nm':    (3.80, "16/14 nm 与 7 nm 之间插值", "interpolated"),
    '7nm':     (3.33, "ASAP7 Liberty 实测 3.33（LEF 2.50）", "measured"),
    '5nm':     (3.33, "沿用 ASAP7 Liberty 实测 3.33", "extrapolated"),
}

# 成熟量产晶圆缺陷密度 D0（个/cm²），用于负二项式良率模型
_DEFECT_DENSITY_CM2 = {
    '0.5um': 0.05, '0.35um': 0.05, '0.25um': 0.05, '0.18um': 0.05, '0.15um': 0.06,
    '0.13um': 0.06, '90nm': 0.06, '65nm': 0.07, '45nm': 0.07, '32/28nm': 0.08,
    '22nm': 0.08, '16/14nm': 0.09, '10nm': 0.10, '7nm': 0.11, '5nm': 0.12,
}

_NODES = [
    _n("0.5um", 1991, 0.500, 5.00, 63, 4.6, 455, 0.15, 200, 1.6, 0.000145,   ("extrapolated", "由 90nm 公开值按每代 1.9× 逐代回推；口径为商用逻辑工艺，NSPL 5V 教学 PDK 的 2.89 是它的密度下界"),       ("extrapolated", "bitcell 19.4 um²，按每代 1.8× 面积比回推"),
       ("measured", "NSPL 0.5um PDK：INVX1 延迟表，FO4 负载、0.35 ns 斜率"), ("extrapolated", "1990–93 年 5 V CMOS 处理器主频量级"),
       ("extrapolated", "引线键合时代焊盘间距"), ("assumed", "老节点布线与焊盘占比极高，待 SX-6 回标"),
       ("measured", "NSPL 0.5um PDK：INVX1 0.05 nW × 2 894 门/mm²，比原假设 20 μW/mm² 低 138 倍")),
    _n("0.35um", 1994, 0.350, 3.30, 95, 8.3, 280, 0.25, 180, 1.4, 0.03,       ("extrapolated", "同上"), ("extrapolated", "bitcell 10.8 um²"),       ("extrapolated", "同上"), ("extrapolated", "同上"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
    _n("0.25um", 1997, 0.250, 2.50, 143, 15, 190, 0.45, 160, 1.25, 0.05,       ("extrapolated", "同上"), ("extrapolated", "bitcell 6.0 um²"),       ("extrapolated", "同上"), ("extrapolated", "同上"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
    _n("0.18um", 1999, 0.180, 1.80, 215, 27, 130, 0.8, 150, 1.15, 0.10,       ("extrapolated", "同上"), ("extrapolated", "bitcell 3.3 um²"),       ("extrapolated", "同上"), ("extrapolated", "同上"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
    _n("0.15um", 2001, 0.150, 1.50, 280, 39, 105, 1.1, 140, 1.15, 0.20,       ("interpolated", "0.13um 与 0.18um 之间"), ("extrapolated", "bitcell 2.3 um²"),       ("extrapolated", "同上"),
       ("measured", "SX-6 标量 500 MHz、向量单元 500 MHz"),
       ("extrapolated", "同上"), ("assumed", "待 SX-6 的 432 mm² 回标"), ("assumed", "无公开数据")),
    _n("0.13um", 2002, 0.130, 1.50, 300, 49, 90, 1.5, 135, 1.1, 0.40,       ("extrapolated", "同上"), ("extrapolated", "bitcell 1.85 um²"),       ("extrapolated", "同上"), ("extrapolated", "同上"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
    _n("90nm", 2004, 0.090, 1.20, 450, 87, 62, 2.4, 130, 1.05, 0.90,       ("published", "剑桥 P35 讲义：90nm 标准单元库 400 kGate/mm²，取 450 兼顾 65nm 缩放"),       ("extrapolated", "bitcell 1.03 um²"),
       ("published", "剑桥 P35 讲义：FO4 51 ps，取 62 兼顾缩放"),
       ("measured", "SX-8（90nm）标量 1 GHz、向量 2 GHz"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
    _n("65nm", 2006, 0.065, 1.10, 900, 158, 45, 3.4, 125, 1.0, 1.80,       ("published", "65nm 移动/DSP 工艺论文：900 kGate/mm²"),       ("published", "同篇论文：1.4 Mb/mm²（0.49 um² bitcell）"),
       ("extrapolated", "按 FO4 缩放"), ("measured", "SX-9（65nm）向量 3.2 GHz"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
    _n("45nm", 2008, 0.045, 1.00, 1575, 260, 32, 3.8, 120, 1.0, 3.00,       ("extrapolated", "由 65nm 按 1.75× 外推"),       ("published", "Intel：45nm bitcell 0.346 um²"),
       ("extrapolated", "按 FO4 缩放"), ("extrapolated", "同上"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
    _n("32/28nm", 2011, 0.032, 0.95, 2520, 600, 24, 4.0, 110, 1.0, 5.00,       ("extrapolated", "由 45nm 按 1.6× 外推"),       ("published", "Intel 32nm 0.171 um² / TSMC 32nm 0.15 um² / UMC 28nm 0.124 um²"),
       ("extrapolated", "按 FO4 缩放"), ("extrapolated", "同上"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
    _n("22nm", 2012, 0.022, 0.90, 3400, 900, 18, 4.2, 105, 1.0, 8.00,       ("interpolated", "32/28nm 与 16/14nm 之间按 1.35× 取值"),       ("interpolated", "bitcell 约 0.10 um²，介于 28nm 0.124 与 16nm 0.070 之间"),
       ("extrapolated", "按 FO4 缩放"),
       ("measured", "Ara2（22nm）4/8 lane 达 1.35 GHz"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
    _n("16/14nm", 2015, 0.016, 0.85, 5450, 1812, 14, 4.4, 100, 1.0, 12.0,       ("extrapolated", "由 22nm 按 1.6× 外推"),       ("published", "Intel 14nm HD bitcell 0.0499 um²，128kb 宏 14.5 Mb/mm²；TSMC 16FF+ 0.070 um²"),
       ("extrapolated", "按 FO4 缩放"),
       ("measured", "VE10（16nm）1.4 GHz；香山南湖（14nm）1.3 GHz 实测、2.0 GHz 目标"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
    _n("10nm", 2017, 0.010, 0.80, 8200, 2575, 11, 4.6, 95, 1.0, 18.0,       ("extrapolated", "由 16/14nm 按 1.5× 外推"),       ("extrapolated", "bitcell 约 0.035 um²"),
       ("extrapolated", "按 FO4 缩放"), ("extrapolated", "同上"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
    _n("7nm", 2019, 0.007, 0.75, 11500, 3500, 9, 4.9, 90, 1.0, 25.0,       ("extrapolated", "由 10nm 按 1.4× 外推"),       ("extrapolated", "bitcell 约 0.027 um²"),
       ("extrapolated", "按 FO4 缩放"), ("extrapolated", "同上"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
    _n("5nm", 2020, 0.005, 0.70, 15500, 4325, 7, 5.2, 85, 1.0, 32.0,       ("published", "TSMC N5 138.2 MTr/mm²、5LPE 126.9 MTr/mm² 折算"),       ("published", "TSMC 2nm 0.021 um² bitcell 达 38.1 Mb/mm²，5nm 约 34.6 Mb/mm²"),
       ("extrapolated", "按 FO4 缩放"), ("extrapolated", "同上"),
       ("extrapolated", "同上"), ("assumed", "同上"), ("assumed", "无公开数据")),
]

NODES: dict[str, Node] = {n.name: n for n in _NODES}
NODE_ORDER = [n.name for n in _NODES]


def node_by_name(name: str) -> Node:
    if name not in NODES:
        raise KeyError(f"未知工艺节点 {name!r}；可选：{', '.join(NODE_ORDER)}")
    return NODES[name]


def node_table() -> str:
    """渲染节点表（Markdown）。"""
    rows = ["| 节点 | 年份 | 特征尺寸 um | Vdd | 逻辑 kGE/mm² | DFF/NAND2 | SRAM KB/mm² | FO4 ps | fmax GHz | 焊盘间距 um | DIE 系数 |",
            "|---|---|---|---|---|---|---|---|---|---|---|"]
    for n in _NODES:
        rows.append(f"| {n.name} | {n.year} | {n.feature_um.value:g} | {n.vdd.value:g} | "
                    f"{n.logic_kge_mm2.value:g} | {n.dff_ratio.value:g} | {n.sram_kb_mm2.value:g} | {n.fo4_ps.value:g} | "
                    f"{n.fmax_ghz.value:g} | {n.pad_pitch_um.value:g} | {n.die_overhead.value:g} |")
    return "\n".join(rows)
