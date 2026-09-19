"""greenfilter.py のテスト。実機もログも要らない。"""

import math
import re
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import greenfilter as gf  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]


class TestConstantsMatchFirmware(unittest.TestCase):
    """コースの寸法は SumoField.hpp / Sumo.cpp が正。写し間違いを見張る。"""

    def value(self, path, name):
        text = (ROOT / path).read_text(encoding="utf-8")
        m = re.search(r"constexpr double %s = ([0-9.]+)" % name, text)
        self.assertIsNotNone(m, f"{name} が {path} に無い")
        return float(m.group(1))

    def test_field_sizes(self):
        for name in ("kGreenAheadMm", "kGreenSideMm", "kLineEndAheadMm"):
            self.assertEqual(getattr(gf, name), self.value("src/Plans/SumoField.hpp", name), name)

    def test_mounting_sizes(self):
        for name in ("kColorSensorAheadMm", "kSonarAheadMm"):
            self.assertEqual(getattr(gf, name), self.value("src/Plans/Sumo.cpp", name), name)


class TestGreenEdge(unittest.TestCase):
    def test_straight_ahead(self):
        # 正面は「緑エリアまでの前方向の距離」から、ソナーの取付ぶんを引いたもの
        want = (gf.kGreenAheadMm - gf.kScanCenterAheadMm) - gf.kSonarAheadMm
        self.assertAlmostEqual(gf.green_edge_mm(0.0), want, places=6)

    def test_grows_with_bearing(self):
        # 横を向くほど境目は遠のく（横の境目に当たるまでは）
        self.assertLess(gf.green_edge_mm(0.0), gf.green_edge_mm(30.0))

    def test_behind_has_no_edge(self):
        self.assertEqual(gf.green_edge_mm(180.0), -1.0)


class TestSurfaceFormula(unittest.TestCase):
    def test_flat_part_before_tc(self):
        # θc より手前は、垂線の足がビームに入ったままなので読みが動かない
        self.assertEqual(gf.surface_mm(0.0, 400.0, 19.0), gf.surface_mm(19.0, 400.0, 19.0))

    def test_grows_after_tc(self):
        self.assertGreater(gf.surface_mm(40.0, 400.0, 19.0), gf.surface_mm(19.0, 400.0, 19.0))

    def test_fit_recovers_a_known_plane(self):
        near = {d: gf.surface_mm(d, 417.0, 19.0) for d in range(-4, 43)}
        p, tc, mean_err, worst = gf.fit_surface(near)
        self.assertAlmostEqual(p, 417.0, delta=1.0)
        self.assertAlmostEqual(tc, 19.0, delta=1.0)
        self.assertLess(mean_err, 1.0)
        self.assertLess(abs(worst), 1.0)


class TestReadLog(unittest.TestCase):
    def read(self, text, suffix=".txt"):
        with tempfile.NamedTemporaryFile("w", suffix=suffix, encoding="utf-8", delete=False) as f:
            f.write(text)
            path = Path(f.name)
        try:
            return gf.read_log(path, smooth_deg=0)
        finally:
            path.unlink()

    def test_probe_csv(self):
        near = self.read("deg,us,mm,pass\n0,994,335,1\n10,987,333,1\n")
        self.assertEqual(near, {0: 335.0, 10: 333.0})

    def test_noecho_is_dropped(self):
        self.assertEqual(self.read("0,32767,-1,2\n10,987,333,1\n"), {10: 333.0})

    def test_attractor_is_dropped(self):
        # 1563µs / 527mm は真距離を変えても出る偽距離
        self.assertEqual(self.read("0,1563,527,1\n10,987,333,1\n"), {10: 333.0})

    def test_telemetry_csv(self):
        near = self.read("t,distraw,refl,head,encA,encB,encC\n36219,174,83,0,105,14,118\n"
                         "36299,180,83,-24,105,14,118\n", suffix=".csv")
        # 探索の向きが負のログは正側へ揃える
        self.assertEqual(near, {0: 174.0, 24: 180.0})

    def test_telemetry_attractor_is_dropped(self):
        near = self.read("t,distraw,refl,head,encA,encB,encC\n1,174,83,0,1,1,1\n"
                         "2,268,83,-30,1,1,1\n", suffix=".csv")
        self.assertEqual(near, {0: 174.0})


if __name__ == "__main__":
    unittest.main(verbosity=0)
