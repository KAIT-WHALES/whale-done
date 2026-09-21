#!/usr/bin/env python3
"""シミュレータのテスト。make test から呼ぶ（実機は要らないが、g++ でビルドする）。

実機のコード（app.cpp と src/）が偽SPIKE API（tools/sim/fake/）でビルドできることと、
値と区間の対応（tools/params/links.py）が崩れていないことを確かめる。
"""

import math
import re
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "params"))
import params  # noqa: E402
import sim  # noqa: E402


def app_with(plans):
    """app.cpp の写しで、指定した台本の呼び出しのコメントを外したもの。
    実機のデバッグ中は app.cpp で1つの台本だけ残していることが多いので、
    テストはそのときどきの app.cpp に左右されないようにする。"""
    text = (sim.ROOT / "app.cpp").read_text(encoding="utf-8")
    for name in plans:
        text = re.sub(rf"^(\s*)//\s*(kait::make{name}Plan\(plan\);)", r"\1\2", text, flags=re.M)
    return text


class SimTest(unittest.TestCase):
    def test_rally_reaches_the_dango(self):
        # ラリー場の右ラインから団子の青まで、L/Rどちらも最後まで走ること。
        # kStartGridY が実際の停止位置と大きくズレていると、近い側のゲート（黄=行2）の
        # 目標が印刷された格子の外（黒線の外）まで出てしまい、離脱直後に黒線を誤検知して
        # 即終了し、団子の青を見つけられず時間切れになる（このテストはそれを検知する）。
        for course in ("L", "R"):
            with self.subTest(course=course):
                result = sim.run(course=course, plans=["Rally"], start="rally", max_sec=90)
                steps = {s["name"]: s for s in sim.steps_of(result)}
                self.assertEqual(result["meta"]["end"], "台本を最後まで走った")
                self.assertEqual(steps["5_団子の青へ"]["reason"], "青を検知")
                # 団子の青の上（＝相撲の開始位置）で終わっていること。別の青線や別のラインで
                # 止まっていないかを見る。止まるのは機体の中心なので、カラーセンサぶん離れる。
                end = result["frames"][-1]
                blue = sim.start_pose("sumo", course)
                self.assertLess(math.hypot(end[1] - blue[0], end[2] - blue[1]), 150,
                                f"団子の青から遠い（{end[1]:.0f},{end[2]:.0f}）")
                # kMmPerSec が実際の速さより大きすぎると、長い区間で距離に届く前に
                # 保険（時間切れ）が働いて止まってしまう。全部の直進区間が「距離に到達」で
                # 終わっている（保険で打ち切られていない）ことを確かめる。
                for st in steps.values():
                    if st["name"].endswith("_直進") and st["name"].startswith("R"):
                        self.assertEqual(st["reason"], "距離に到達", st["name"])

    def test_sumo_runs_to_the_end(self):
        # 相撲とゴールだけ、団子の青から走らせる
        result = sim.run(plans=["Sumo", "Goal"], overrides={"app.cpp": app_with(["Sumo", "Goal"])})
        steps = sim.steps_of(result)
        self.assertEqual(result["meta"]["start"], "sumo")
        self.assertEqual(steps[0]["name"], "1_移動")
        self.assertEqual(steps[0]["reason"], "距離に到達")
        self.assertEqual(result["meta"]["end"], "台本を最後まで走った")

    def test_unsaved_value_is_used(self):
        # 保存前の値で走らせられる（ファイルは書き換えない）
        text = (sim.ROOT / "src/Plans/Sumo.cpp").read_text(encoding="utf-8")
        near = params.set_values(text, {"kMoveMm": "10"})
        result = sim.run(plans=["Sumo"], overrides={"src/Plans/Sumo.cpp": near,
                                                    "app.cpp": app_with(["Sumo"])})
        move = next(s for s in sim.steps_of(result) if s["name"] == "1_移動")
        self.assertEqual(move["reason"], "距離に到達")
        self.assertLess(move["end"] - move["start"], 1.0)
        self.assertEqual((sim.ROOT / "src/Plans/Sumo.cpp").read_text(encoding="utf-8"), text)

    def test_rally_goes_into_the_grid(self):
        # ラリー場の右ラインから始めて、ゲートへ向かう直進がラリー場の中で終わること
        # （向きの符号を間違えると、格子と反対側のドロップゾーンへ走り出す。RallyRoute.hpp の
        # clampToField が効いていないと、黒線に近い列/行のゲートで黒線の外まで出てしまう）。
        # 1周目だけ見る（2周目以降は前の周の終わりから近い側に入るため、どちらから入るかが
        # 当日の配置しだいで変わる）。走行の駆け引き（保険の距離で少し行き過ぎるなど）を
        # 見込んで、境界には車体ぶんの余裕を足す。
        for course in ("L", "R"):
            with self.subTest(course=course):
                result = sim.run(course=course, plans=["Rally"], start="rally", max_sec=120)
                lo, hi = sim.RALLY_X_RANGE
                if course == "R":
                    lo, hi = sim.mirror_x(hi), sim.mirror_x(lo)
                frames = result["frames"]
                runs = [s for s in sim.steps_of(result)
                        if s["name"].startswith("R1_") and s["name"].endswith("_直進") and not s.get("skipped")]
                self.assertTrue(runs)
                for s in runs:
                    end = min(frames, key=lambda f: abs(f[0] - s["end"]))
                    self.assertTrue(lo - 100 <= end[1] <= hi + 100,
                                    f"{s['name']} がラリー場の外（x={end[1]:.0f}）で終わった")

    def test_only_plans_keeps_other_lines(self):
        app = "  kait::makeLapPlan(plan);\n  // kait::makeSamplePlan(plan);\n  kait::makeSumoPlan(plan);\n"
        out = sim.only_plans(app, {"Sumo"})
        self.assertIn("// kait::makeLapPlan(plan);", out)
        self.assertEqual(sim.app_plans(out), ["Sumo"])


class LinksTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        model = params.load_model()
        cls.uses = {(f["path"], i["name"]): i["uses"] for f in model["files"] for g in f["groups"] for i in g
                    if i["kind"] == "param"}

    def methods(self, path, name):
        return {(u["step"], u["method"]) for u in self.uses[(path, name)]}

    def test_direct_use(self):
        self.assertIn(("4_接近", "untilClose"), self.methods("src/Plans/Sumo.cpp", "kApproachStopMm"))

    def test_through_local_variable(self):
        # const int scanPower = ... kScanPower ...; → .spin(scanPower)
        self.assertIn(("3_探索_往路", "spin"), self.methods("src/Plans/Sumo.cpp", "kScanPower"))

    def test_through_helper_function(self):
        # .until(touchedLine, ...) の中で使う値
        self.assertIn(("3_探索_往路", "until"), self.methods("src/Plans/Sumo.cpp", "kLineValidFromDeg"))

    def test_inside_step_method(self):
        # src/Moves.cpp の turnTo の中の値は、turnTo を使う区間につながる
        self.assertIn(("2_姿勢補正", "turnTo"), self.methods("src/Moves.cpp", "kTurnBrake"))
        self.assertIn(("8_直線_500mm", "untilColor"), self.methods("src/Color.hpp", "kBlueMinH"))

    def test_generated_step_names(self):
        # snprintf で作る区間名（ラリーの周回）も、値とつながっていること
        steps = {u["step"] for u in self.uses[("src/Plans/Rally.cpp", "kDrivePower")]}
        self.assertIn("R1_最適経路_%zu_直進", steps)

    def test_simulator_values_are_not_in_steps(self):
        for (path, _), uses in self.uses.items():
            if path.startswith("tools/"):
                self.assertEqual(uses, [])
        self.assertNotIn(("3_探索", "untilNear"), self.methods("src/Moves.cpp", "kColorHits"))


if __name__ == "__main__":
    unittest.main(verbosity=0)
