"""The design point: one JSON-friendly source of truth.

Everything downstream — the studies, the emitted RTL header, the report tables — is a
function of a ``DesignPoint``. The default instance is the baseline frozen in
``reports/00-baseline.md`` and verified in ``reports/09``.

Only fields that actually change a decision live here. Model coefficients (process
density, DRAM energy per bit) belong to the vendored engine, and the rule in
``generator/engine/PROVENANCE.md`` says the analyzer may not hard-code them.
"""
from __future__ import annotations

import dataclasses
import json
from dataclasses import dataclass
from pathlib import Path

from engine import (MEMGENS, NODES, MemoryConfig, NoCConfig, ScalarConfig,
                    SystemConfig, VectorConfig, evaluate)

LANE_CHOICES = (1, 2, 4, 8, 16, 32, 64)
NODE_ORDER = tuple(NODES)
MEM_ORDER = tuple(MEMGENS)
SFU_MODE_CHOICES = ("pwl", "micro")


@dataclass(frozen=True)
class DesignPoint:
    name: str = "SX-RV baseline"
    node: str = "16/14nm"
    cores: int = 4
    lanes: int = 8
    vlen_bits: int = 16384
    fma_per_lane: int = 1
    arch_vreg: int = 32
    phys_vreg: int = 192
    llc_mb: float = 16.0
    mem_gen: str = "GDDR7-32000"
    mem_units: int = 4
    mem_efficiency: float = 0.85
    scalar_kind: str = "inorder"
    vec_ports: int = 2
    issue_width: int | None = None
    viq_depth: int = 16
    freq_derate: float = 0.32
    b_per_flop_req: float = 0.5
    s_and_v: int = 7
    vl_typical: int = 256
    scalar_time_fraction: float = 0.03
    dff_area_fraction: float = 0.38
    link_kind: str = "none"
    dies: int = 1
    memory_sharing: str = "private"
    # SFU implementation option: "pwl" = path B fixed-point table (concurrent with VFU),
    # "micro" = path A micro-sequenced through the lane FP macro (serialised with VFU).
    sfu_mode: str = "pwl"

    # ------------------------------------------------------------------ validation
    def validate(self) -> None:
        if self.node not in NODES:
            raise ValueError(f"unknown node {self.node!r}; expected one of {NODE_ORDER}")
        if self.mem_gen not in MEMGENS:
            raise ValueError(f"unknown memory generation {self.mem_gen!r}")
        if self.lanes not in LANE_CHOICES:
            raise ValueError(f"lanes must be one of {LANE_CHOICES}, got {self.lanes}")
        if self.cores < 1 or self.dies < 1:
            raise ValueError("cores and dies must be positive")
        if self.vlen_bits < 128 or (self.vlen_bits & (self.vlen_bits - 1)):
            raise ValueError("vlen_bits must be a power of two >= 128")
        if self.vlen_bits % (self.lanes * 64):
            raise ValueError("vlen_bits must be a multiple of lanes * 64")
        if not 1 <= self.vec_ports <= 4:
            raise ValueError("vec_ports must be 1..4")
        if self.viq_depth not in (8, 16, 32):
            raise ValueError("viq_depth must be 8, 16 or 32")
        if not 0.05 <= self.freq_derate <= 1.0:
            raise ValueError("freq_derate must be in (0.05, 1.0]")
        if not 0.0 <= self.dff_area_fraction <= 0.9:
            raise ValueError("dff_area_fraction must be in [0, 0.9]")
        if self.sfu_mode not in SFU_MODE_CHOICES:
            raise ValueError(f"sfu_mode must be one of {SFU_MODE_CHOICES}, got {self.sfu_mode!r}")

    # ------------------------------------------------------------------ conversion
    def to_config(self, **overrides) -> SystemConfig:
        """Build the engine's SystemConfig; keyword overrides patch the vector core."""
        self.validate()
        vec = VectorConfig(
            lanes=self.lanes,
            vlen_bits=self.vlen_bits,
            n_arch_vreg=self.arch_vreg,
            n_phys_vreg=self.phys_vreg,
            fma_per_lane=self.fma_per_lane,
        )
        for k, v in overrides.items():
            if not hasattr(vec, k):
                raise KeyError(f"VectorConfig has no field {k}")
            setattr(vec, k, v)
        cfg = SystemConfig(
            name=self.name,
            node=self.node,
            n_cores=self.cores,
            n_dies=self.dies,
            vector=vec,
            scalar=ScalarConfig(
                kind=self.scalar_kind,
                vec_issue_ports=self.vec_ports,
                vec_iq_depth=self.viq_depth,
                issue_width=self.issue_width,
            ),
            memory=MemoryConfig(self.mem_gen, self.mem_units, efficiency=self.mem_efficiency),
            llc_mb=self.llc_mb,
            freq_derate=self.freq_derate,
            b_per_flop_req=self.b_per_flop_req,
            s_and_v_per_strip=self.s_and_v,
            vl_typical=self.vl_typical,
            scalar_time_fraction=self.scalar_time_fraction,
            dff_area_fraction=self.dff_area_fraction,
            noc=NoCConfig(enabled=False),
        )
        return cfg

    def metrics(self, **overrides):
        return evaluate(self.to_config(**overrides))

    # ------------------------------------------------------------------ (de)serialise
    def to_dict(self) -> dict:
        return dataclasses.asdict(self)

    @classmethod
    def from_dict(cls, data: dict) -> "DesignPoint":
        known = {f.name for f in dataclasses.fields(cls)}
        unknown = set(data) - known
        if unknown:
            raise ValueError(f"unknown DesignPoint fields: {sorted(unknown)}")
        dp = cls(**data)
        dp.validate()
        return dp

    @classmethod
    def load(cls, path: str | Path) -> "DesignPoint":
        return cls.from_dict(json.loads(Path(path).read_text()))

    def dump(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps(self.to_dict(), indent=2, sort_keys=True) + "\n")


def load_baseline(path: str | Path | None = None) -> DesignPoint:
    if path is None:
        path = Path(__file__).resolve().parents[1] / "config" / "baseline.json"
    return DesignPoint.load(path)
