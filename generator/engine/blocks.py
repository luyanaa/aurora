# -*- coding: utf-8 -*-
"""向量单元、标量核与片内互连的面积/功耗模型。

向量单元以 Ara2 的 22 nm 实测为锚点（VLEN=2 KiB，kGE）：

    lanes   2      4      8      16
    CVA6    894    896    906    904
    lane    612    617    626    573
    MASKU   38     97     300    1105
    VLDU    15     45     212    1286
    VSTU    8      21     64     332
    SLDU    24     48     94     196
    总计    2291   3688   6768   14773

MASKU/VLDU/VSTU 明显超线性（跨 lane 的掩码与地址网络），SLDU 近似线性。
模型对超线性部件用锚点表 + log-log 插值，保证在四个锚点上精确复现 Ara2，
在锚点之间平滑，在锚点之外按拟合指数外推。
"""
from __future__ import annotations
from dataclasses import dataclass, field
from functools import lru_cache
from .params import Param, P, loglog_interp, fit_power_law
from .nodes import Node

# ---------------- Ara2 锚点（22 nm，kGE）----------------
ARA2_LANES = [2, 4, 8, 16]
ARA2 = {
    "scalar": [894, 896, 906, 904],
    "lane": [612, 617, 626, 573],   # 每 lane 增量，非总计
    "masku": [38, 97, 300, 1105],
    "vldu": [15, 45, 212, 1286],
    "vstu": [8, 21, 64, 332],
    "sldu": [24, 48, 94, 196],
    "total": [2291, 3688, 6768, 14773],
}
ARA2_SRC = "Ara2 22 nm 实测（arXiv 2311.07493），VLEN=2 KiB"
_EXPS = {k: fit_power_law(ARA2_LANES, v) for k, v in ARA2.items() if k != "scalar"}
# lane 一栏是每 lane 增量，插值后再乘 lane 数
_LANE_TOTAL = [l * n for l, n in zip(ARA2["lane"], ARA2_LANES)]

# 标量核之外由 Ara2 推出 的 "其余" 部分（序列器、顶层互连等），用于精确复现总计
_OTHER = [t - (s + l + m + vl + vs + sl) for t, s, l, m, vl, vs, sl in zip(
    ARA2["total"], ARA2["scalar"], _LANE_TOTAL, ARA2["masku"],
    ARA2["vldu"], ARA2["vstu"], ARA2["sldu"])]

K_LANE_W = P(33.0, "由 Ara2 16 lane@1.08GHz、1.14 W（34.6 GF / 30.3 GF/W）标定", "measured")
K_SCALAR_W = P(0.128, "由香山南湖 14 nm 实测 5 W @1.3 GHz 标定", "measured")
K_SRAM_W = P(1.0, "SRAM 动态功耗系数", "assumed")
SRAM_REALIZATION = P(0.70, "SRAM 宏碎片化与多端口折损：南湖 261 个宏实测 1.70 mm²，"
                           "按 14 nm 库密度 1812 KB/mm² 折算仅 1.20 mm²", "measured")
# 面积实现系数拆成两级，避免把"整片开销"摊到单个模块上：
UTILIZATION = P(1.6, "模块级：单元利用率、宽单元、SRAM keep-out、DFM 裕量。"
                      "作用在每个模块上", "assumed")
DIE_OVERHEAD = P(4.4, "整片级：时钟与电源网格、模拟与 SerDes、测试逻辑、非核模块。"
                       "由 SX-6（2001）与 VE10（2018）联合标定，裸片残差分别为 -18% 与 +9%", "measured")
REALIZATION_FACTOR = P(7.04, "UTILIZATION × DIE_OVERHEAD，仅作汇总展示", "measured")
POWER_REALIZATION = P(2.0, "研究核 → 产品芯片的动态功耗实现系数。由 VE10 的 DGEMM 实测整卡功耗标定，"
                           "反映多端口 VRF 分体、时钟树与产品级裕量", "measured")


@lru_cache(maxsize=256)
def _interp(name: str, lanes: float) -> float:
    return loglog_interp(lanes, ARA2_LANES, ARA2[name], extrap_exp=_EXPS[name])


@lru_cache(maxsize=256)
def _lane_total(lanes: float) -> float:
    return loglog_interp(lanes, ARA2_LANES, _LANE_TOTAL,
                         extrap_exp=fit_power_law(ARA2_LANES, _LANE_TOTAL))


@lru_cache(maxsize=256)
def _other(lanes: float) -> float:
    return loglog_interp(lanes, ARA2_LANES, _OTHER, extrap_exp=fit_power_law(ARA2_LANES, _OTHER))


# =========================================================
# 向量单元
# =========================================================
@dataclass
class VectorConfig:
    lanes: int = 8
    lane_width_bits: int = 64
    vlen_bits: int = 16384          # 架构向量寄存器宽度
    n_arch_vreg: int = 32
    n_phys_vreg: int = 192          # 含重命名
    fma_per_lane: int = 1
    vfu_depth: int = 8              # 每指令流水深度（拍）
    addr_elems_per_cycle: int = 16  # 地址生成速率（gather 半速的来源）
    explicit_perm_unit: bool = True  # 跨 lane 交换独立成一级（第 19 章建议）
    perm_c_quad: float = 0.8        # 置换网络二次项系数（kGE / (DLEN/64)²）
    perm_c_lin: float = 15.0        # 置换网络一次项系数（kGE / (DLEN/64)）
    vrf_in_ara_kge: bool = False    # Ara2 的 kGE 是否已含 VRF SRAM（默认否）
    activity: float = 1.0           # 动态活动因子（1.0 = 峰值）
    lane_complexity: float = 1.0    # 相对 Ara2 现代 RVV lane 的复杂度系数。
    # 1.0 = 完整 RVV lane（含置换、掩码、访存）；1990 年代的向量单元没有这些机制，
    # SX-4 一档约 0.5。历史机器回测时必须显式设定，否则会系统性高估老芯片面积。

    @property
    def dlen_bits(self) -> int:
        return self.lanes * self.lane_width_bits

    def kge_breakdown(self) -> dict[str, float]:
        L = float(self.lanes)
        c = self.lane_complexity
        d = {
            "lane": _lane_total(L) * (self.lane_width_bits / 64.0) * c,
            "masku": _interp("masku", L) * c,
            "vldu": _interp("vldu", L) * c,
            "vstu": _interp("vstu", L) * c,
            "sldu": _interp("sldu", L) * c,
            "other": _other(L) * c,
        }
        if self.explicit_perm_unit:
            ports = self.dlen_bits / 64.0
            d["perm"] = (self.perm_c_quad * ports ** 2 + self.perm_c_lin * ports) * c
        return d

    def kge_total(self) -> float:
        return sum(self.kge_breakdown().values())

    def vrf_bits(self) -> float:
        return float(self.n_phys_vreg) * self.vlen_bits

    def peak_flops_per_cycle(self) -> float:
        """每拍双精度 flop 数（FMA 记 2 flop）。"""
        return self.lanes * self.fma_per_lane * self.lane_width_bits / 64.0 * 2.0

    def vrf_bits_per_cycle(self) -> float:
        """每拍 VRF 读写位宽：FMA 三读一写。"""
        return 4.0 * self.dlen_bits * self.fma_per_lane

    def power_w(self, node: Node, freq_ghz: float) -> float:
        e_g = node.e_gate_pj()
        e_s = node.e_sram_pj_per_bit()
        dyn = (K_LANE_W.value * self.lanes * self.fma_per_lane * self.lane_complexity
               * (self.lane_width_bits / 64.0) * freq_ghz * e_g * self.activity)
        # 每拍位宽 × 每比特能耗(pJ) × 频率(Hz)：freq 以 GHz 传入，故乘 1e-3
        dyn += K_SRAM_W.value * self.vrf_bits_per_cycle() * freq_ghz * e_s * 1e-3 * self.activity
        return dyn


# =========================================================
# 标量核
# =========================================================
SCALAR_KINDS = {
    "inorder": dict(kge=904.0, l1i_kb=32, l1d_kb=32, l2_kb=0, issue=1, stages=6,
                    n_phys_ireg=32,
                    src="CVA6：6 级顺序单发射，Ara2 22 nm 实测 894–906 kGE"),
    "ooo": dict(kge=23271.0, l1i_kb=64, l1d_kb=64, l2_kb=2048, issue=6, stages=13,
                n_phys_ireg=128,
                src="香山南湖 14 nm 实测 4.27 mm² 标准单元 + 1.7 mm² SRAM（含 2 MB L2），"
                    "按 5450 kGE/mm² 折算"),
}


@dataclass
class ScalarConfig:
    kind: str = "inorder"           # inorder | ooo
    vec_issue_ports: int = 2        # 专用向量发射端口（第 11.3 节建议 2；周期级仿真确认 2 端口最优、3 端口无增益）
    vec_iq_depth: int = 16          # 向量指令队列深度（经 LLC 28c / GDDR7 110c 仿真由 8 升级为 16）
    vec_port_kge: float = 60.0      # 每个向量发射端口的逻辑开销
    vec_iq_kge_per_entry: float = 25.0
    kge_override: float | None = None
    l1i_kb: int | None = None
    l1d_kb: int | None = None
    l2_kb: int | None = None
    issue_width: int | None = None
    activity: float = 1.0

    def spec(self) -> dict:
        s = dict(SCALAR_KINDS[self.kind])
        if self.kge_override is not None:
            s["kge"] = self.kge_override
        for k, v in (("l1i_kb", self.l1i_kb), ("l1d_kb", self.l1d_kb),
                     ("l2_kb", self.l2_kb), ("issue", self.issue_width)):
            if v is not None:
                s[k] = v
        return s

    def kge(self) -> float:
        s = self.spec()
        return (s["kge"] + self.vec_issue_ports * self.vec_port_kge
                + self.vec_iq_depth * self.vec_iq_kge_per_entry)

    def sram_bits(self) -> float:
        s = self.spec()
        kb = s["l1i_kb"] + s["l1d_kb"] + s["l2_kb"]
        kb += s["n_phys_ireg"] * 8 / 1024.0   # 重命名寄存器堆，KB
        return kb * 1024.0 * 8.0

    def eff_issue_width(self) -> int:
        """生效的标量发射宽度（override 优先）。"""
        return self.spec()["issue"]

    def power_w(self, node: Node, freq_ghz: float) -> float:
        return (K_SCALAR_W.value * self.kge() * freq_ghz
                * node.e_gate_pj() * self.activity)


def required_issue_width(rho: float) -> int:
    """第 24.3 节判据：w ≥ ρ，向上取整到 1/2/4/6/8。"""
    for w in (1, 2, 4, 6, 8):
        if rho <= w:
            return w
    return 16


# =========================================================
# 片内互连（预留，默认关闭）
# =========================================================
INTERCONNECT_ENABLED_DEFAULT = False


@dataclass
class NoCConfig:
    """片内互连。默认关闭；开启后贡献面积、功耗，并可限制核到 LLC 的带宽。

    本轮不做 PCIe PHY/控制器建模；这里只预留片内 NoC。
    """
    enabled: bool = INTERCONNECT_ENABLED_DEFAULT
    topology: str = "mesh"          # mesh | ring | crossbar
    flit_bits: int = 128
    link_len_mm: float = 1.0
    avg_hops: float = 4.0
    n_routers: int = 0              # 0 = 按核数自动
    router_kge: float = 180.0
    buffer_entries: int = 8
    buffer_kge_per_entry: float = 0.6
    link_pj_per_bit_per_mm: float = 0.15
    link_area_mm2_per_mm: float = 0.004

    def n_routers_for(self, n_cores: int) -> int:
        return self.n_routers or n_cores

    def kge(self, n_cores: int) -> float:
        if not self.enabled:
            return 0.0
        n = self.n_routers_for(n_cores)
        return n * (self.router_kge + self.buffer_entries * self.buffer_kge_per_entry
                    * self.flit_bits / 64.0)

    def area_mm2(self, n_cores: int) -> float:
        if not self.enabled:
            return 0.0
        return self.n_routers_for(n_cores) * self.avg_hops * self.link_len_mm * self.link_area_mm2_per_mm

    def power_w(self, node: Node, freq_ghz: float, bw_gbs: float) -> float:
        if not self.enabled:
            return 0.0
        bits_s = bw_gbs * 1e9
        e_link = self.link_pj_per_bit_per_mm * self.avg_hops * self.link_len_mm
        e_router = node.e_gate_pj() * self.router_kge / 64.0
        return bits_s * (e_link + e_router) * 1e-12

    def max_bw_gbs(self, freq_ghz: float) -> float:
        """互连能承载的单向带宽上限，GB/s。"""
        if not self.enabled:
            return float("inf")
        return freq_ghz * 1e9 * self.flit_bits / 8.0 / 1e9


# =========================================================
# Transformer Prefill 微架构增量（默认关闭，不影响既有 HPC 回测）
# =========================================================
@dataclass
class PrefillAccelConfig:
    """面向 Transformer Prefill 的核内/核簇微架构增量：
    1) 固定 32×32×FP32 物理 Tile 的深度-k 内外积矩阵主阵（MXU）+ 两级混合累加器
       （32 KB 8-Tile Swizzled 2D-Banked 1R1W SRAM + 4 KB 活跃 DFF 阴影）+ OCP MXFP4/6/8 分轨缩放；
    2) 128-bit 宽 Bank VRF + 2×2 宏块 256 B 广播锁存器 + SPM→MXU B-Port 直连旁路
       + vld.acc/vst.acc/vrgather.acc 扩展；
    3) 专用低精度 SFU（exp2/log2/rcp/rsqrt/sin-cos）+ 树形规约；
    4) 三级分治 MMU（HBLSU 首尾双查 + HOLSU 共享 L2 vTLB）；
    5) 核簇级 Async 2D Tile DMA Engine（直通 LLC/GDDR7 ↔ SPM，释放向量 LSU）+ 4 MB SPM。
    """
    enabled: bool = False
    mxu_m: int = 32                 # 固定物理输出 Tile M 维（FP64 下复用为 16×16×1）
    mxu_n: int = 32                 # 固定物理输出 Tile N 维
    mxu_k: int = 4                  # FP8 基准点积深度（FP32=1, BF16=2, FP8=4, MXFP4=8）
    acc_tiles: int = 8              # 主累加器池 Tile 数（8 × 4 KB = 32 KB Swizzled 1R1W SRAM）
    acc_active_dff_tiles: int = 1   # 紧耦合归约树的活跃 DFF 阴影 Tile 数（1 × 4 KB = 196.6 kGE）
    mx_scale_rf_bytes: int = 128    # 分轨 E8M0 Scale 寄存器堆（16 项 × 8 B）
    mx_logic_kge: float = 320.0     # MXFP4/6/8 解包、32 元素块级指数对齐与写回期在线量化逻辑
    acc_mux_kge: float = 180.0      # 32-bank XOR Swizzle 交叉开关 + 256 B 宏块锁存器 + vld/vst/vrgather.acc 通路
    sfu_lanes: int = 4              # BF16/FP32 SFU 路数（默认 1/2 向量 lane 数）
    sfu_kge_per_lane: float = 35.0  # 分段二次 LUT + 小乘法器
    tree_reduce_kge: float = 40.0   # 中央 Permutation Unit 树形规约 / Online-Softmax 逻辑
    mmu_ext_kge: float = 85.0       # HBLSU 首尾双查 + HOLSU L1 vTLB + PTW 合并逻辑
    dma_kge: float = 160.0          # 核簇级 Async 2D Tile DMA（描述符队列 + 补零 + Swizzle）
    spm_mb: float = 4.0             # 核簇显式软件可控 SPM（MB）
    activity: float = 0.85

    def acc_active_dff_kge_per_core(self) -> float:
        if not self.enabled:
            return 0.0
        # 每 bit 触发器按 6 GE 估算：1 × 32×32 × 32 bit × 6 GE/bit = 196.608 kGE
        return self.acc_active_dff_tiles * self.mxu_m * self.mxu_n * 32.0 * 6.0 / 1000.0

    def mxu_kge_per_core(self) -> float:
        if not self.enabled:
            return 0.0
        # 每输出元素 1 个 FP32 累加加法器（~1.8 kGE）+ 多精度归约树（~0.375 kGE × k）
        mac_array = self.mxu_m * self.mxu_n * (1.8 + 0.375 * self.mxu_k)
        return (mac_array + self.mx_logic_kge + self.acc_mux_kge
                + self.acc_active_dff_kge_per_core())

    def sfu_kge_per_core(self) -> float:
        if not self.enabled:
            return 0.0
        return self.sfu_lanes * self.sfu_kge_per_lane + self.tree_reduce_kge

    def mmu_kge_per_core(self) -> float:
        return self.mmu_ext_kge if self.enabled else 0.0

    def dma_kge_die(self) -> float:
        return self.dma_kge if self.enabled else 0.0

    def acc_sram_bits_per_core(self) -> float:
        if not self.enabled:
            return 0.0
        acc_bits = self.acc_tiles * self.mxu_m * self.mxu_n * 32.0
        return acc_bits + self.mx_scale_rf_bytes * 8.0

    def spm_bits_die(self) -> float:
        return self.spm_mb * 1024.0 * 1024.0 * 8.0 if self.enabled else 0.0

    def mxu_peak_tflops(self, n_cores: int, freq_ghz: float) -> float:
        """FP8/MXFP8 峰值算力（TFLOPS）。"""
        if not self.enabled:
            return 0.0
        flops_per_cycle = 2.0 * self.mxu_m * self.mxu_n * self.mxu_k
        return flops_per_cycle * freq_ghz * n_cores / 1000.0

    def mxu_peak_tflops_by_dtype(self, n_cores: int, freq_ghz: float) -> dict[str, float]:
        """各精度 GEMM 理论峰值（TFLOPS），按固定 32×32×k（FP64 复用 16×16×1）口径。"""
        if not self.enabled:
            return {}
        fp8 = self.mxu_peak_tflops(n_cores, freq_ghz)
        return {
            "FP64": fp8 / 16.0,
            "FP32": fp8 / 4.0,
            "BF16": fp8 / 2.0,
            "FP8": fp8,
            "MXFP4": fp8 * 2.0,
        }

    def power_w(self, node: Node, freq_ghz: float, n_cores: int) -> float:
        if not self.enabled:
            return 0.0
        total_kge = (self.mxu_kge_per_core() + self.sfu_kge_per_core()
                     + self.mmu_kge_per_core()) * n_cores + self.dma_kge_die()
        # 与 ScalarConfig 采用同口径的 K_SCALAR_W（W / (kGE·GHz·pJ)）
        return K_SCALAR_W.value * total_kge * freq_ghz * node.e_gate_pj() * self.activity

