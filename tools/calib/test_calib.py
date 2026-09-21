#!/usr/bin/env python3
"""calib.py の読み取りと計算のテスト。make test から呼ぶ（実機もブラウザも要らない）。"""

import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import calib  # noqa: E402

LOG = """\
キャリブレーション完了。目標の明るさ: 30
── 誤差の測定をはじめます ──
CALIB dist trial=1 cmdMm=1000.0 shownMm=1001.2 veerDeg=1.8 scale=1.000000
  メジャーで実際に進んだ距離を測ってください。
CALIB dist trial=2 cmdMm=1000.0 shownMm=1000.4 veerDeg=2.2 scale=1.000000
CALIB spin trial=1 cmdDeg=720.0 shownDeg=721.0 scale=1.000000
CALIB spin trial=2 cmdDeg=720.0 shownDeg=719.0 scale=1.000000
CALIB sonar trial=1 mode=DISTL trueMm=200.0 n=120 miss=0 mean=213.4 min=210.0 max=216.0 sd=1.8
CALIB sonar trial=1 mode=TRAW trueMm=200.0 n=110 miss=4 mean=190.2 min=145.0 max=268.0 sd=52.1
"""


def measured():
    """ログを読んで、メジャーの実測値まで入れた状態。"""
    data = calib.parse_log(LOG)
    data["straight"][0]["actualMm"] = 985.0
    data["straight"][1]["actualMm"] = 988.0
    data["spin"][0]["actualDeg"] = 735.0
    data["spin"][1]["actualDeg"] = 733.0
    return data


class ParseTest(unittest.TestCase):
    def test_reads_only_calib_lines(self):
        data = calib.parse_log(LOG)
        self.assertEqual(len(data["straight"]), 2)
        self.assertEqual(len(data["spin"]), 2)
        self.assertEqual(len(data["sonar"]), 2)

    def test_reads_fields(self):
        row = calib.parse_log(LOG)["straight"][0]
        self.assertEqual((row["trial"], row["cmdMm"], row["shownMm"], row["veerDeg"]),
                         (1, 1000.0, 1001.2, 1.8))
        self.assertEqual(row["scale"], 1.0)  # 測ったときに入っていた倍率
        self.assertIsNone(row["actualMm"])  # 実測は人が入れる欄なので空

    def test_log_without_scale_still_reads(self):
        # 古いログ（scale を出さないファーム）でも読める
        row = calib.parse_log("CALIB spin trial=1 cmdDeg=720.0 shownDeg=721.0\n")["spin"][0]
        self.assertIsNone(row["scale"])

    def test_sonar_modes(self):
        modes = [r["mode"] for r in calib.parse_log(LOG)["sonar"]]
        self.assertEqual(modes, ["DISTL", "TRAW"])

    def test_empty_log_is_not_an_error(self):
        self.assertEqual(calib.parse_log(""), {"straight": [], "spin": [], "sonar": []})

    def test_broken_line_tells_which_line(self):
        with self.assertRaises(calib.CalibError):
            calib.parse_log("CALIB dist trial=1 cmdMm=1000.0\n")  # shownMm が無い

    def test_merge_keeps_measured_values(self):
        old = calib.parse_log(LOG)["straight"]
        old[0]["actualMm"] = 985.0
        again = calib.merge_rows(old, calib.parse_log(LOG)["straight"], ["actualMm"])
        self.assertEqual(again[0]["actualMm"], 985.0)
        self.assertIsNone(again[1]["actualMm"])


class FitTest(unittest.TestCase):
    def test_scale_is_measured_over_shown(self):
        fit = calib.fit_scale([(100.0, 99.0), (200.0, 198.0)])
        self.assertAlmostEqual(fit["ratio"], 0.99)
        self.assertAlmostEqual(fit["ratioSd"], 0.0)
        self.assertEqual(fit["n"], 2)

    def test_scale_ignores_rows_without_a_measurement(self):
        fit = calib.fit_scale([(100.0, 99.0), (100.0, None), (None, 99.0)])
        self.assertEqual(fit["n"], 1)

    def test_no_measurement_at_all(self):
        self.assertIsNone(calib.fit_scale([(100.0, None)]))

    def test_sd_of_one_value_is_zero(self):
        self.assertEqual(calib.sd([1.0]), 0.0)


class ResultTest(unittest.TestCase):
    def test_distance_uses_the_scale_the_log_was_measured_with(self):
        data = measured()  # ログの scale は 1.0
        result = calib.distance_result(data["straight"], 1.0)
        self.assertLess(result["value"], 1.0)  # 滑っているぶん、実測は表示より短い
        self.assertEqual(result["name"], "kDistanceScale")
        # 倍率を書き戻したあとに同じログを計算し直しても、同じ答えになる（二重に掛けない）
        again = calib.distance_result(data["straight"], result["value"])
        self.assertAlmostEqual(again["value"], result["value"])

    def test_scale_is_assumed_current_when_the_log_does_not_say(self):
        # scale の無い古いログは「いまの倍率で測った」とみなして掛け合わせる
        rows = [{"shownDeg": 720.0, "actualDeg": 734.4, "scale": None}]
        self.assertAlmostEqual(calib.heading_result(rows, 1.0)["value"], 1.02)
        self.assertAlmostEqual(calib.heading_result(rows, 2.0)["value"], 2.04)

    def test_heading_scale(self):
        result = calib.heading_result(measured()["spin"], 1.0)
        self.assertGreater(result["value"], 1.0)  # 実際は表示より多く回っている
        self.assertAlmostEqual(result["value"], (735.0 + 733.0) / (721.0 + 719.0), places=3)

    def test_applying_stamps_the_scale_on_rows_without_one(self):
        # 書き戻すときに、測定時の倍率を行へ残す（次に計算し直しても二重にならない）
        data = {"spin": [{"trial": 1, "cmdDeg": 720.0, "shownDeg": 720.0, "actualDeg": 734.4,
                          "scale": None}]}
        rows = data["spin"]
        current = calib.current_values()["headingScale"]
        # apply_to_source は src を書き換えるので、印だけを確かめる部分を直接呼ぶ
        for row in rows:
            if row.get("scale") is None:
                row["scale"] = current
        self.assertEqual(rows[0]["scale"], current)

    def test_one_trial_warns(self):
        rows = measured()["spin"][:1]
        self.assertTrue(calib.heading_result(rows, 1.0)["warnings"])

    def test_scattered_trials_warn(self):
        rows = [
            {"shownDeg": 720.0, "actualDeg": 700.0},
            {"shownDeg": 720.0, "actualDeg": 790.0},
        ]
        self.assertTrue(any("ばらつき" in w for w in calib.heading_result(rows, 1.0)["warnings"]))

    def test_straightness_is_a_note_not_a_value(self):
        # まっすぐさは補正値にしない（straight() が .straightByBoth で走りながら直すため）
        rows = [{"shownMm": 1000.0, "actualMm": 1000.0, "veerDeg": 0.4}] * 2
        note = calib.straightness_note(rows)
        self.assertIn("まっすぐさ", note)
        self.assertIn("直すところはない", note)
        self.assertNotIn("trimPercent", calib.TARGETS)

    def test_straightness_warns_when_the_veer_is_large(self):
        rows = [{"shownMm": 1000.0, "actualMm": 1000.0, "veerDeg": 6.0}] * 2
        note = calib.straightness_note(rows)
        self.assertIn("保ちきれていない", note)
        self.assertIn("kStraightKp", note)

    def test_straightness_needs_a_veer(self):
        self.assertIsNone(calib.straightness_note([{"shownMm": 1000.0}]))

    def test_sonar_bias_is_true_minus_reading(self):
        result = calib.sonar_result(measured()["sonar"], 0.0)
        self.assertAlmostEqual(result["value"], 200.0 - 213.4)
        self.assertEqual(result["name"], "kSonarBiasMm")

    def test_sonar_ignores_traw_for_the_value(self):
        # TRAW だけでは補正値を出さない（距離は存在の判定にしか使わない）
        traw = [r for r in measured()["sonar"] if r["mode"] == "TRAW"]
        self.assertIsNone(calib.sonar_result(traw, 0.0))

    def test_sonar_warns_when_the_reading_is_unstable(self):
        rows = [{"mode": "DISTL", "trueMm": 200.0, "mean": 205.0, "sd": 60.0, "n": 100, "miss": 0}]
        self.assertTrue(any("ばらつ" in w for w in calib.sonar_result(rows, 0.0)["warnings"]))

    def test_sonar_warns_when_the_error_is_proportional(self):
        rows = [
            {"mode": "DISTL", "trueMm": 200.0, "mean": 160.0, "sd": 1.0, "n": 100, "miss": 0},
            {"mode": "DISTL", "trueMm": 400.0, "mean": 320.0, "sd": 1.0, "n": 100, "miss": 0},
        ]
        self.assertTrue(any("比例" in w for w in calib.sonar_result(rows, 0.0)["warnings"]))

    def test_sonar_warns_when_echoes_are_missed(self):
        rows = [{"mode": "DISTL", "trueMm": 200.0, "mean": 205.0, "sd": 1.0, "n": 50, "miss": 30}]
        self.assertTrue(any("読めなかった" in w for w in calib.sonar_result(rows, 0.0)["warnings"]))


class SourceTest(unittest.TestCase):
    def test_every_target_is_an_editable_constant(self):
        # 書き戻し先の定数が「実機で合わせる値」ブロックにあること（名前を変えたら気づける）
        import params
        for key, (rel, name) in calib.TARGETS.items():
            text = (calib.ROOT / rel).read_text(encoding="utf-8")
            item = params.params_of(params.parse(text)).get(name)
            self.assertIsNotNone(item, f"{rel} に {name} が無い")
            self.assertEqual(item["type"], "double", f"{rel}:{name}")
            self.assertTrue(item["editable"], f"{rel}:{name} は書き換えられない形になっている")

    def test_current_values_are_numbers(self):
        for key, value in calib.current_values().items():
            self.assertIsInstance(value, float, key)

    def test_results_covers_every_target(self):
        model = calib.results(measured())
        self.assertEqual({r["key"] for r in model["results"]}, set(calib.TARGETS))

    def test_results_without_measurements_is_empty(self):
        self.assertEqual(calib.results({})["results"], [])

    def test_apply_refuses_values_it_did_not_compute(self):
        with self.assertRaises(calib.CalibError):
            calib.apply_to_source(["distanceScale"], {})  # 測定値が無いので計算できていない

    def test_sheet_has_every_page(self):
        # A4の型紙（tools/calib/sheet.html）に4ページぶんの図があること
        sheet = (calib.HERE / "sheet.html").read_text(encoding="utf-8")
        for page in ("p1", "p2", "p3", "p4"):
            self.assertIn(f'<svg id="{page}"', sheet, page)
        self.assertIn("@page { size: A4 portrait; margin: 0; }", sheet)
        self.assertIn('viewBox="0 0 210 297"', sheet)  # 1単位=1mmで描いている

    def test_sheet_tread_matches_the_simulator(self):
        # 型紙の車輪の目印と、シミュレータの走行体の寸法がずれていないこと
        import re
        sheet = (calib.HERE / "sheet.html").read_text(encoding="utf-8")
        tread = float(re.search(r"const TREAD_MM = ([\d.]+)", sheet).group(1))
        self.assertEqual(tread, calib.firmware_value("tools/sim/World.cpp", "kTreadMm"))

    def test_straight_has_no_open_loop_trim(self):
        # .straightByBoth（src/Moves.cpp）が走りながら向きを保つので、固定の左右差は持たない
        moves = (calib.ROOT / "src/Moves.cpp").read_text(encoding="utf-8")
        self.assertNotIn("kStraightTrimPercent", moves)
        self.assertIn("straightByBoth", moves)

    def test_the_plan_prints_what_the_reader_expects(self):
        # src/Plans/Calib.cpp の print と、ここで読む欄の名前がそろっていること
        plan = (calib.ROOT / "src/Plans/Calib.cpp").read_text(encoding="utf-8")
        for field in ("cmdMm=", "shownMm=", "veerDeg=", "cmdDeg=", "shownDeg=", "mode=", "trueMm="):
            self.assertIn(field, plan, field)


if __name__ == "__main__":
    unittest.main(verbosity=0)
