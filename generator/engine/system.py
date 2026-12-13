# -*- coding: utf-8 -*-
"""把节点、向量单元、标量核、内存、互连组装成一个完整配置并求值。

口径
----
所有 area / power 字典都是**单片（die）**口径。多片方案的代价通过
``n_dies`` 与 ``link``（片间互联）叠加，系统级指标见 Metrics 的 sys_* 字段。
光罩上限约束的是单片面积，板级占位单独记在 sys_board_area_mm2。
"""
from __future__ import annotations
from dataclasses import dataclass, field
from .params import Param, P
from .nodes import Node, node_by_name
from .memory import MemoryConfig
from .blocks import (VectorConfig, ScalarConfig, NoCConfig, PrefillAccelConfig,
                     required_issue_width, UTILIZATION, DIE_OVERHEAD,
                     REALIZATION_FACTOR, POWER_REALIZATION, SRAM_REALIZATION)
from .interconnect import DieLinkConfig

RETICLE_LIMIT_MM2 = 858.0   # 26 mm × 33 mm 曝光场


@dataclass
class SystemConfig:
    name: str = "unnamed"
    node: str = "16/14nm"
    n_cores: int = 1                   # 单片内的核数（最小单元默认 1）
    n_dies: int = 1                    # 片数；多片靠 link 互联
    vector: VectorConfig = field(default_factory=VectorConfig)
    scalar: ScalarConfig = field(default_factory=ScalarConfig)
    memory: MemoryConfig = field(default_factory=lambda: MemoryConfig("GDDR7-32000", 4))
    llc_mb: float = 16.0
    llc_port_bits_per_cycle: int = 2048   # 每核到 LLC 的端口位宽（每拍）
    freq_derate: float = 0.32             # 实际频率 / 节点 fmax
    b_per_flop_req: float = 0.5           # 目标负载每 flop 需要的字节数
    noc: NoCConfig = field(default_factory=NoCConfig)          # 片内互连，默认关
    link: DieLinkConfig = field(default_factory=DieLinkConfig)  # 片间互联，默认 none
    s_and_v_per_strip: int = 7            # 第 24.3 节的 S+V
    vl_typical: int = 256                 # 典型向量长度
    scalar_time_fraction: float = 0.03    # 第 24.4 节的 f_s
    dff_area_fraction: float = 0.38       # 触发器面积占比（第 27 章最终口径：38%；设 0 可退回纯 NAND2）
    use_node_die_overhead: bool = True    # True = 用节点相关 die_overhead；False = 兼容旧全局 4.4
    prefill: PrefillAccelConfig = field(default_factory=PrefillAccelConfig)  # Transformer Prefill 增量，默认关


@dataclass
class Metrics:
    cfg: SystemConfig
    node: Node
    freq_ghz: float
    # ---- 单片口径 ----
    area: dict[str, float]          # 单片面积分解 mm²
    power: dict[str, float]         # 单片功耗分解 W
    peak_gflops: float              # 单片峰值
    llc_bw_gbs: float
    mem_bw_gbs: float               # 单片内存带宽
    achievable_bw_gbs: float        # 单片可达带宽
    achieved_gflops: float          # 单片达成
    achieved_fraction: float
    b_per_flop: float
    rho: float
    required_issue_width: int
    scalar_area_share: float
    cost_usd: float = 0.0           # 单片成本（含良率折损）
    die_yield: float = 1.0          # 单片负二项式良率
    mxu_peak_tflops: float = 0.0    # 启用 Prefill 增量时的 FP8/MXFP8 峰值（TFLOPS）
    # ---- 系统口径（n_dies 片 + 片间互联）----
    sys_peak_gflops: float = 0.0
    sys_achieved_gflops: float = 0.0
    sys_mem_bw_gbs: float = 0.0
    sys_power_w: float = 0.0
    sys_cost_usd: float = 0.0
    sys_board_area_mm2: float = 0.0
    link_bw_per_die_gbs: float = 0.0
    link_pins_per_die: int = 0
    link_cost_usd: float = 0.0
    link_power_w: float = 0.0
    scaling_efficiency: float = 1.0
    notes: list[str] = field(default_factory=list)

    # ---------------- 单片汇总 ----------------
    @property
    def area_total(self) -> float: return sum(self.area.values())
    @property
    def power_total(self) -> float: return sum(self.power.values())
    @property
    def die_fits_reticle(self) -> bool: return self.area_total <= RETICLE_LIMIT_MM2

    def summary(self) -> str:
        a, p = self.area, self.power
        lines = [
            f"配置 {self.cfg.name}　节点 {self.node.name}　"
            f"{self.cfg.n_dies} 片 × {self.cfg.n_cores} 核 × {self.cfg.vector.lanes} lane "
            f"@ {self.freq_ghz:.2f} GHz",
            f"  单片 面积 {self.area_total:8.1f} mm²   "
            + "  ".join(f"{k} {v:.1f}" for k, v in a.items() if v > 0.01),
            f"  单片 功耗 {self.power_total:8.1f} W     "
            + "  ".join(f"{k} {v:.1f}" for k, v in p.items() if v > 0.01),
            f"  单片 峰值 {self.peak_gflops:8.1f} GF  达成 {self.achieved_gflops:8.1f} GF "
            f"({self.achieved_fraction*100:.0f}%)  B/FLOP {self.b_per_flop:.2f}  "
            f"良率 {self.die_yield*100:.0f}%  成本 ${self.cost_usd:.2f}",
        ]
        if self.cfg.n_dies > 1:
            lines += [
                f"  系统 峰值 {self.sys_peak_gflops:8.1f} GF  达成 {self.sys_achieved_gflops:8.1f} GF "
                f"(扩展效率 {self.scaling_efficiency*100:.0f}%)  "
                f"带宽 {self.sys_mem_bw_gbs:.0f} GB/s",
                f"  系统 功耗 {self.sys_power_w:8.1f} W  成本 ${self.sys_cost_usd:.2f}  "
                f"板级占位 {self.sys_board_area_mm2:.0f} mm²",
                f"  互联 {self.cfg.link.kind}/{self.cfg.link.memory_sharing}  "
                f"每片 {self.link_bw_per_die_gbs:.0f} GB/s / {self.link_pins_per_die} 引脚  "
                f"成本 ${self.link_cost_usd:.2f}  功耗 {self.link_power_w:.1f} W",
            ]
        lines.append(f"  标量 ρ = {self.rho:.2f} → 需 {self.required_issue_width} 发射；"
                     f"标量核占计算面积 {self.scalar_area_share*100:.0f}%")
        lines += [f"  注：{n}" for n in self.notes]
        return "\n".join(lines)


def evaluate(cfg: SystemConfig) -> Metrics:
    node = node_by_name(cfg.node)
    f = node.freq_ghz(cfg.freq_derate)
    v, s, m, noc, link, pf_acc = (cfg.vector, cfg.scalar, cfg.memory,
                                  cfg.noc, cfg.link, cfg.prefill)
    notes: list[str] = []

    # ---------------- 单片面积 ----------------
    # 模块面积 = 库密度折算 × UTILIZATION（模块级）
    # 整片面积 = 模块面积 × node.overhead × node.die_overhead（整片级），差额记入"布线与顶层"
    # 内存 PHY 与片间 SerDes PHY 按焊盘间距单独估算，不参与这两个系数。
    rf = UTILIZATION.value
    sr = SRAM_REALIZATION.value
    f_dff = cfg.dff_area_fraction
    die_ovh = node.die_overhead.value if cfg.use_node_die_overhead else DIE_OVERHEAD.value
    nd = max(cfg.n_dies, 1)

    v_kge, v_bits = v.kge_total(), v.vrf_bits()
    s_kge, s_bits = s.kge(), s.sram_bits()
    llc_bits = cfg.llc_mb * 1024 * 1024 * 8
    noc_kge = noc.kge(cfg.n_cores)

    area = {
        "向量逻辑": node.logic_area(v_kge, f_dff) * cfg.n_cores * rf,
        "向量寄存器堆": node.sram_area(v_bits, sr) * cfg.n_cores * rf,
        "标量核": (node.logic_area(s_kge, f_dff) + node.sram_area(s_bits, sr)) * cfg.n_cores * rf,
        "LLC": node.sram_area(llc_bits, sr) * rf,
        "内存 PHY": m.phy_area_mm2(node),
    }
    if pf_acc.enabled:
        area["MXU+MXFP"] = (node.logic_area(pf_acc.mxu_kge_per_core(), f_dff)
                            + node.sram_area(pf_acc.acc_sram_bits_per_core(), sr)) * cfg.n_cores * rf
        area["SFU+规约"] = node.logic_area(pf_acc.sfu_kge_per_core(), f_dff) * cfg.n_cores * rf
        area["MMU扩展"] = node.logic_area(pf_acc.mmu_kge_per_core(), f_dff) * cfg.n_cores * rf
        area["2D-DMA"] = node.logic_area(pf_acc.dma_kge_die(), f_dff) * rf
        area["SPM"] = node.sram_area(pf_acc.spm_bits_die(), sr) * rf
    if noc.enabled:
        area["片内互连"] = node.logic_area(noc_kge, f_dff) * rf + noc.area_mm2(cfg.n_cores)
    if nd > 1 and link.enabled:
        area["片间 PHY"] = link.phy_area_mm2(node, nd)
    core_area = sum(v_ for k, v_ in area.items() if k not in ("内存 PHY", "片间 PHY"))
    area["布线与顶层"] = core_area * (node.overhead.value * die_ovh - 1.0)
    if not noc.enabled:
        notes.append("片内互连建模未开启（NoCConfig.enabled=False）")

    # ---------------- 单片功耗 ----------------
    v_dyn = v.power_w(node, f) * cfg.n_cores
    s_dyn = s.power_w(node, f) * cfg.n_cores
    llc_dyn = (cfg.llc_port_bits_per_cycle * cfg.n_cores * f * 1e9
               * node.e_sram_pj_per_bit() * 1e-12)
    pf = POWER_REALIZATION.value
    power = {
        "向量动态": v_dyn * pf,
        "标量动态": s_dyn * pf,
        "LLC 动态": llc_dyn * pf,
        "内存": m.power_w(utilization=1.0),
        "互连": noc.power_w(node, f, m.eff_bw_gbs()),
        "静态": sum(area.values()) * node.leak_mw_mm2.value * 1e-3,
    }
    if pf_acc.enabled:
        power["Prefill增量"] = pf_acc.power_w(node, f, cfg.n_cores) * pf

    # ---------------- 单片性能 ----------------
    peak = v.peak_flops_per_cycle() * f * cfg.n_cores
    llc_bw = cfg.llc_port_bits_per_cycle / 8.0 * f * cfg.n_cores
    mem_bw = m.eff_bw_gbs()
    noc_bw = noc.max_bw_gbs(f) * (cfg.n_cores if noc.enabled else 1)
    achievable = min(mem_bw, llc_bw, noc_bw)
    achieved = min(peak, achievable / cfg.b_per_flop_req)
    b_per_flop = achievable / peak if peak else 0.0

    if mem_bw <= llc_bw and mem_bw <= noc_bw:
        notes.append("单片瓶颈在内存带宽")
    elif llc_bw <= noc_bw:
        notes.append("单片瓶颈在 LLC 端口带宽")
    else:
        notes.append("单片瓶颈在片内互连")

    # ---------------- 标量核 ----------------
    rho = cfg.s_and_v_per_strip * v.lanes * (v.lane_width_bits / 64.0) / max(cfg.vl_typical, 1)
    req_w = required_issue_width(rho)
    compute_area = area["向量逻辑"] + area["向量寄存器堆"] + area["标量核"]
    s_share = area["标量核"] / compute_area if compute_area else 0.0
    if req_w > s.eff_issue_width():
        notes.append(f"标量发射宽度不足：需 {req_w}，现配 {s.eff_issue_width()}")
    if cfg.scalar_time_fraction > 1.0 / (32 + 1):
        notes.append(f"f_s={cfg.scalar_time_fraction:.0%} 超过 1/(S_v+1)=3.0%，标量核性能成为主要矛盾")

    die_area = sum(area.values())
    die_yield = node.yield_factor(die_area)
    die_cost = node.die_cost_usd(die_area)
    if die_area > RETICLE_LIMIT_MM2:
        notes.append(f"单片 {die_area:.0f} mm² 超过光罩上限 {RETICLE_LIMIT_MM2:.0f} mm²")

    # ---------------- 系统（多片）----------------
    sys_mem = link.sys_mem_bw_gbs(nd, mem_bw)
    sys_peak = peak * nd
    # 多片下每片可达带宽按系统带宽均分（shared 时互联成为上限）；private 时计入通信同步折损
    per_die_bw = sys_mem / nd
    per_die_achievable = min(per_die_bw, llc_bw, noc_bw)
    per_die_achieved = min(peak, per_die_achievable / cfg.b_per_flop_req)
    priv_scale = link.private_scaling_factor(nd)
    sys_achieved = per_die_achieved * nd * priv_scale
    scaling = sys_achieved / (achieved * nd) if achieved else 1.0

    link_cost = link.cost_usd(nd)
    link_power = link.power_w(nd)
    sys_power = power_total_of(power) * nd + link_power
    sys_cost = die_cost * nd + link_cost
    sys_board = link.board_area_mm2(nd, die_area)

    if nd > 1 and link.enabled:
        if link.memory_sharing == "shared" and sys_mem < mem_bw * nd:
            notes.append(f"共享内存：互联把系统带宽压到 {sys_mem:.0f} GB/s"
                         f"（线性叠加本应 {mem_bw*nd:.0f}）")
        if link_cost > die_cost * nd:
            notes.append("片间互联成本已超过芯片本身")

    return Metrics(cfg=cfg, node=node, freq_ghz=f, area=area, power=power,
                   peak_gflops=peak, llc_bw_gbs=llc_bw, mem_bw_gbs=mem_bw,
                   achievable_bw_gbs=achievable, achieved_gflops=achieved,
                   achieved_fraction=achieved / peak if peak else 0.0,
                   b_per_flop=b_per_flop, rho=rho, required_issue_width=req_w,
                   scalar_area_share=s_share, cost_usd=die_cost, die_yield=die_yield,
                   mxu_peak_tflops=pf_acc.mxu_peak_tflops(cfg.n_cores, f),
                   sys_peak_gflops=sys_peak, sys_achieved_gflops=sys_achieved,
                   sys_mem_bw_gbs=sys_mem, sys_power_w=sys_power,
                   sys_cost_usd=sys_cost, sys_board_area_mm2=sys_board,
                   link_bw_per_die_gbs=link.bw_per_die_gbs() if link.enabled else 0.0,
                   link_pins_per_die=link.pins_per_die(),
                   link_cost_usd=link_cost, link_power_w=link_power,
                   scaling_efficiency=scaling, notes=notes)


def power_total_of(power: dict[str, float]) -> float:
    return sum(power.values())
