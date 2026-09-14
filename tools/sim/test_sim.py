#!/usr/bin/env python3
"""シミュレータのテスト。make test から呼ぶ（実機は要らないが、g++ でビルドする）。

実機のコード（app.cpp と src/）が偽SPIKE API（tools/sim/fake/）でビルドできることと、
値と区間の対応（tools/params/links.py）が崩れていないことを確かめる。
"""

import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "params"))
import params  # noqa: E402
import sim  # noqa: E402


class SimTest(unittest.TestCase):
    def test_sumo_runs_to_the_end(self):
        # 相撲とゴールだけ、団子の青から走らせる
        result = sim.run(plans=["Sumo", "Goal"])
        steps = sim.steps_of(result)
        self.assertEqual(result["meta"]["start"], "sumo")
        self.assertEqual(steps[0]["name"], "1_移動")
        self.assertEqual(steps[0]["reason"], "距離に到達")
        self.assertEqual(result["meta"]["end"], "台本を最後まで走った")

    def test_unsaved_value_is_used(self):
        # 保存前の値で走らせられる（ファイルは書き換えない）
        text = (sim.ROOT / "src/Plans/Sumo.cpp").read_text(encoding="utf-8")
        near = params.set_values(text, {"kBottleMm": "400"})
        result = sim.run(plans=["Sumo"], overrides={"src/Plans/Sumo.cpp": near})
        search = next(s for s in sim.steps_of(result) if s["name"] == "3_探索")
        self.assertEqual(search["reason"], "近くに物を検知")
        self.assertEqual((sim.ROOT / "src/Plans/Sumo.cpp").read_text(encoding="utf-8"), text)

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
        self.assertIn(("3_探索", "untilNear"), self.methods("src/Plans/Sumo.cpp", "kBottleMm"))

    def test_through_local_variable(self):
        # const int scanPower = ... kScanPower ...; → .spin(scanPower)
        self.assertIn(("3_探索", "spin"), self.methods("src/Plans/Sumo.cpp", "kScanPower"))

    def test_through_helper_function(self):
        # .until(touchedLine, ...) の中で使う値
        self.assertIn(("3_探索", "until"), self.methods("src/Plans/Sumo.cpp", "kIgnoreLineBelowDeg"))

    def test_inside_step_method(self):
        # src/Moves.cpp の turnTo の中の値は、turnTo を使う区間につながる
        self.assertIn(("2_姿勢補正", "turnTo"), self.methods("src/Moves.cpp", "kTurnBrake"))
        self.assertIn(("1_ライントレース", "untilColor"), self.methods("src/Color.hpp", "kBlueMinH"))

    def test_generated_step_names(self):
        steps = {u["step"] for u in self.uses[("src/Plans/Rally.cpp", "kStartGridX")]}
        self.assertIn("R%d_%d_%s_%s_直進", steps)

    def test_simulator_values_are_not_in_steps(self):
        for (path, _), uses in self.uses.items():
            if path.startswith("tools/"):
                self.assertEqual(uses, [])
        self.assertNotIn(("3_探索", "untilNear"), self.methods("src/Moves.cpp", "kColorHits"))


if __name__ == "__main__":
    unittest.main(verbosity=0)
