"""greenfilter.py のテスト。実機もログも要らない。"""

import re
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import greenfilter as gf  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]


class TestConstantsMatchFirmware(unittest.TestCase):
    """取付寸法と方位の上限は Sumo.cpp が正。写し間違いを見張る。"""

    def value(self, name):
        text = (ROOT / "src/Plans/Sumo.cpp").read_text(encoding="utf-8")
        m = re.search(r"constexpr double %s = ([0-9.]+)" % name, text)
        self.assertIsNotNone(m, f"{name} が Sumo.cpp に無い")
        return float(m.group(1))

    def test_sonar_mounting(self):
        self.assertEqual(gf.kSonarAheadMm, self.value("kSonarAheadMm"))

    def test_obstacle_max_bearing(self):
        self.assertEqual(gf.kObstacleMaxBearingDeg, self.value("kObstacleMaxBearingDeg"))

    def test_cut_margin(self):
        # ツールが出す敷居と、ファームが使う敷居が同じであること
        self.assertEqual(gf.kCutMarginMm, self.value("kObstacleMarginMm"))


class TestSurfaceFormula(unittest.TestCase):
    def test_flat_part_before_tc(self):
        # θc より手前は、垂線の足がビームに入ったままなので読みが動かない
        self.assertEqual(gf.surface_mm(0.0, 400.0, 19.0), gf.surface_mm(19.0, 400.0, 19.0))

    def test_grows_after_tc(self):
        self.assertGreater(gf.surface_mm(40.0, 400.0, 19.0), gf.surface_mm(19.0, 400.0, 19.0))

    def test_sonar_offset_is_subtracted(self):
        self.assertAlmostEqual(gf.surface_mm(0.0, 400.0, 0.0), 400.0 - gf.kSonarAheadMm)

    def test_fit_recovers_a_known_plane(self):
        near = {d: gf.surface_mm(d, 417.0, 19.0) for d in range(0, 43)}
        p, tc, mean_err, worst = gf.fit_surface(near)
        self.assertAlmostEqual(p, 417.0, delta=1.0)
        self.assertAlmostEqual(tc, 19.0, delta=1.0)
        self.assertLess(mean_err, 1.0)
        self.assertLess(abs(worst), 1.0)


class TestCutoff(unittest.TestCase):
    P, TC = 417.0, 19.0

    def test_margin_is_in_front_of_the_surface(self):
        cut = gf.cutoff_mm(0.0, self.P, self.TC)
        self.assertAlmostEqual(cut, gf.surface_mm(0.0, self.P, self.TC) - gf.kCutMarginMm)

    def test_no_cutoff_past_the_scan_limit(self):
        # そこから先に障害物は無いので何も落とさない
        self.assertEqual(gf.cutoff_mm(gf.kObstacleMaxBearingDeg, self.P, self.TC), -1.0)
        self.assertFalse(gf.drops(gf.kObstacleMaxBearingDeg, 10.0, self.P, self.TC))

    def test_drops_the_surface_itself(self):
        for deg in (0, 12, 24, 36, 42):
            self.assertTrue(gf.drops(deg, gf.surface_mm(deg, self.P, self.TC), self.P, self.TC), deg)

    def test_keeps_what_is_nearer(self):
        for deg in (0, 12, 24, 36, 42):
            near = gf.surface_mm(deg, self.P, self.TC) - gf.kCutMarginMm - 1.0
            self.assertFalse(gf.drops(deg, near, self.P, self.TC), deg)

    def test_cutoff_grows_with_bearing(self):
        # 面が遠のくぶん、手前を探せる範囲が広がる
        self.assertGreater(gf.cutoff_mm(42.0, self.P, self.TC), gf.cutoff_mm(0.0, self.P, self.TC))


class TestReadLog(unittest.TestCase):
    def read(self, text):
        with tempfile.NamedTemporaryFile("w", suffix=".txt", encoding="utf-8", delete=False) as f:
            f.write(text)
            path = Path(f.name)
        try:
            return gf.read_log(path)
        finally:
            path.unlink()

    def test_probe_csv(self):
        self.assertEqual(self.read("deg,us,mm,pass\n0,994,335,1\n10,987,333,1\n"),
                         [(0, 335.0), (10, 333.0)])

    def test_noecho_is_dropped(self):
        self.assertEqual(self.read("0,32767,-1,2\n10,987,333,1\n"), [(10, 333.0)])

    def test_attractor_is_dropped(self):
        # 1563µs / 527mm は真距離を変えても出る偽距離
        self.assertEqual(self.read("0,1563,527,1\n10,987,333,1\n"), [(10, 333.0)])

    def test_nearest_by_deg_smooths(self):
        near = gf.nearest_by_deg([(0, 340.0), (2, 325.0), (10, 333.0)], smooth_deg=3)
        self.assertEqual(near[0], 325.0)   # ±3度の窓に 2度の 325 が入る
        self.assertEqual(near[10], 333.0)  # 窓の外なので影響しない


if __name__ == "__main__":
    unittest.main(verbosity=0)
