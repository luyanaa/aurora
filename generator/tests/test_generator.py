"""Tests for the generator analyzer.

Run with ``make gen-test`` (which sets ``PYTHONPATH=generator``). The tests are the
contract for the three things that can silently rot: the anchor backtest, the
determinism of the emitters, and the drift check that guards the checked-in header.
"""
from __future__ import annotations

import json
import pathlib
import re
import subprocess
import sys
import tempfile
import unittest

from sxrvgen import emit, studies
from sxrvgen.schema import DesignPoint

ROOT = pathlib.Path(__file__).resolve().parents[2]


class AnchorTest(unittest.TestCase):
    def test_all_anchors_pass(self):
        tables, failures = studies.anchor_study()
        self.assertEqual(failures, [], msg="; ".join(failures))
        rows = {r[0] + "/" + r[1]: r for r in tables[0].rows}
        self.assertTrue(all(r[-1] == "pass" for r in tables[0].rows))
        # Two numbers carry the strongest evidence; pin them explicitly so a tolerance
        # widening cannot hide a regression.
        self.assertLess(abs(float(rows["SX-6/die area, mm²"][5].rstrip("%"))) / 100, 0.03)
        self.assertLess(abs(float(rows["VE10/die area, mm²"][5].rstrip("%"))) / 100, 0.01)


class BaselineTest(unittest.TestCase):
    def test_baseline_matches_report_09(self):
        m = DesignPoint().metrics()
        self.assertAlmostEqual(m.area_total, 89.6, delta=0.1)
        self.assertAlmostEqual(m.peak_gflops, 90.1, delta=0.1)

    def test_baseline_is_reticle_clean_and_single_die(self):
        m = DesignPoint().metrics()
        self.assertLess(m.area_total, 858.0)
        self.assertEqual(DesignPoint().dies, 1)

    def test_round_trip_through_json(self):
        dp = DesignPoint(lanes=16, viq_depth=32, mem_units=2)
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "dp.json"
            dp.dump(path)
            self.assertEqual(DesignPoint.load(path), dp)

    def test_unknown_field_is_rejected(self):
        with self.assertRaises(ValueError):
            DesignPoint.from_dict({"name": "x", "not_a_field": 1})

    def test_invalid_lane_count_is_rejected(self):
        with self.assertRaises(ValueError):
            DesignPoint(lanes=3).validate()

    def test_vector_override_reaches_the_engine(self):
        cfg = DesignPoint().to_config(lanes=16, explicit_perm_unit=False)
        self.assertEqual(cfg.vector.lanes, 16)
        self.assertFalse(cfg.vector.explicit_perm_unit)


class EmitTest(unittest.TestCase):
    def test_header_is_deterministic(self):
        a = emit.config_header(DesignPoint())
        b = emit.config_header(DesignPoint())
        self.assertEqual(a, b)
        self.assertIn("`define SXRV_CFG_LANES", a)
        self.assertIn("GENERATED FILE", a)

    def test_header_tracks_the_design_point(self):
        a = emit.config_header(DesignPoint())
        b = emit.config_header(DesignPoint(lanes=16))
        self.assertNotEqual(a, b)
        self.assertIn("SXRV_CFG_LANES              16", b)

    def test_sfu_mode_emits_the_macro_and_validates(self):
        a = emit.config_header(DesignPoint())
        b = emit.config_header(DesignPoint(sfu_mode="micro"))
        self.assertRegex(a, r"`define SXRV_CFG_SFU_MODE\s+0\s+//")
        self.assertRegex(b, r"`define SXRV_CFG_SFU_MODE\s+1\s+//")
        with self.assertRaises(ValueError):
            DesignPoint(sfu_mode="bad").validate()

    def test_header_is_valid_verilog_macro_syntax(self):
        pattern = re.compile(r"^`define (SXRV_CFG_\w+)\s+(\d+)\s+// (\S.*)$")
        defines = [l for l in emit.config_header(DesignPoint()).splitlines()
                   if l.startswith("`define SXRV_CFG_")]
        self.assertTrue(defines)
        for line in defines:
            m = pattern.match(line)
            self.assertIsNotNone(m, msg=line)
            self.assertTrue(m.group(3), msg=line)   # every macro documents itself

    def test_check_header_detects_drift(self):
        dp = DesignPoint()
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "sxrv_config.svh"
            path.write_text(emit.config_header(dp))
            self.assertEqual(emit.check_header(path, dp), [])
            path.write_text(path.read_text().replace("LANES              8",
                                                     "LANES              4"))
            self.assertTrue(emit.check_header(path, dp))

    def test_reports_are_written_and_rechecked(self):
        dp = DesignPoint()
        tables, failures = {}, []
        for name, fn in (("anchors", None), ("baseline", studies.baseline_study),
                         ("sensitivity", studies.sensitivity_study)):
            if fn is None:
                t, failures = studies.anchor_study()
                tables[name] = t
            else:
                tables[name] = fn(dp)
        with tempfile.TemporaryDirectory() as tmp:
            out = pathlib.Path(tmp)
            for name, ts in tables.items():
                emit.write_study(out, name, ts, dp)
            emit.write_index(out, tables, failures, dp)
            self.assertEqual(emit.check_reports(out, tables, dp, failures), [])
            (out / "baseline.md").write_text("stale\n")
            self.assertTrue(emit.check_reports(out, tables, dp, failures))


class CheckedInStateTest(unittest.TestCase):
    """The tree as committed must agree with the generator."""

    def test_cli_check_passes(self):
        proc = subprocess.run([sys.executable, "-m", "sxrvgen", "check"],
                              cwd=ROOT, capture_output=True, text=True,
                              env={"PYTHONPATH": str(ROOT / "generator"),
                                   "PATH": "/usr/bin:/bin"})
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        self.assertIn("anchors all pass", proc.stdout)

    def test_rtl_package_uses_the_generated_header(self):
        pkg = (ROOT / "rtl/sxrv/sxrv_pkg.sv").read_text()
        self.assertIn('`include "sxrv_config.svh"', pkg)
        self.assertNotIn("parameter int unsigned VIQ_DEPTH   = 16;", pkg)

    def test_summary_records_no_anchor_failure(self):
        summary = json.loads((ROOT / "reports/generated/summary.json").read_text())
        self.assertTrue(summary["anchors_ok"])
        self.assertEqual(summary["anchor_failures"], [])


if __name__ == "__main__":
    unittest.main()
