#!/usr/bin/env python3
"""シミュレータのテスト。make test から呼ぶ（実機は要らないが、g++ でビルドする）。

実機のコード（app.cpp と src/）が偽SPIKE API（tools/sim/fake/）でビルドできることと、
値と区間の対応（tools/params/links.py）が崩れていないことを確かめる。
"""

import sys
import re
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "params"))
import gen  # noqa: E402
import params  # noqa: E402
import sim  # noqa: E402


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
                # 離脱直後の黒線検知が、走った実感のある時間（実際に黒線まで走った）で成立すること
                self.assertGreater(steps["4_離脱_直進"]["end"] - steps["4_離脱_直進"]["start"], 0.5)
                self.assertEqual(steps["5_団子の青へ"]["reason"], "青を検知")
                # kMmPerSec が実際の速さより大きすぎると、長い区間で距離に届く前に
                # 保険（時間切れ）が働いて止まってしまう。全部の直進区間が「距離に到達」で
                # 終わっている（保険で打ち切られていない）ことを確かめる。
                for st in steps.values():
                    if st["name"].endswith("_直進") and st["name"].startswith("R"):
                        self.assertEqual(st["reason"], "距離に到達", st["name"])

    def test_sumo_runs_to_the_end(self):
        # 相撲とゴールだけ、団子の青から走らせる
        result = sim.run(plans=["Sumo", "Goal"])
        steps = sim.steps_of(result)
        self.assertEqual(result["meta"]["start"], "sumo")
        self.assertEqual(steps[0]["name"], "1_移動")
        self.assertEqual(steps[0]["reason"], "距離に到達")
        self.assertEqual(result["meta"]["end"], "台本を最後まで走った")

    def test_unsaved_value_is_used(self):
        # 保存前の値で走らせられる（params/*.yml は書き換えない）
        yml_path = sim.ROOT / "params/Sumo.yml"
        text = yml_path.read_text(encoding="utf-8")
        near = params.apply_changes([{"path": "params/Sumo.yml", "name": "kMoveMm", "value": "10"}])
        result = sim.run(plans=["Sumo"], overrides=gen.outputs(near))
        move = next(s for s in sim.steps_of(result) if s["name"] == "1_移動")
        self.assertEqual(move["reason"], "距離に到達")
        self.assertLess(move["end"] - move["start"], 1.0)
        self.assertEqual(yml_path.read_text(encoding="utf-8"), text)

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
                        if re.fullmatch(r"R\d+_直進", s["name"]) and not s.get("skipped")]
                self.assertTrue(runs)
                for s in runs:
                    end = min(frames, key=lambda f: abs(f[0] - s["end"]))
                    self.assertTrue(lo - 100 <= end[1] <= hi + 100,
                                    f"{s['name']} がラリー場の外（x={end[1]:.0f}）で終わった")

    def rally_right_angle(self, course):
        """直角だけで走るラリー（src/Plans/RallyRightAngle.cpp）を走らせる。
        app.cpp では Rally と二択なのでコメントにしてある。シミュレータの写しだけ外す。"""
        app = (sim.ROOT / "app.cpp").read_text(encoding="utf-8")
        app = app.replace("//kait::makeRallyRightAnglePlan", "kait::makeRallyRightAnglePlan")
        self.assertIn("  kait::makeRallyRightAnglePlan(plan);", app,
                      "app.cpp の makeRallyRightAnglePlan の行が変わった")
        return sim.run(course=course, plans=["RallyRightAngle"], start="rally", max_sec=120,
                       overrides={"app.cpp": app})

    def test_rally_right_angle_reaches_the_dango(self):
        # 直角だけで走る版も、ラリー場の右ラインから団子の青まで、L/Rどちらも走り切ること。
        # 経路は走る前に組み立てる（表を貼り替えない）ので、Rコースでも鏡像の座標で走る。
        for course in ("L", "R"):
            with self.subTest(course=course):
                result = self.rally_right_angle(course)
                steps = {s["name"]: s for s in sim.steps_of(result)}
                self.assertEqual(result["meta"]["end"], "台本を最後まで走った")
                self.assertEqual(steps["7_団子の青へ"]["reason"], "青を検知")
                # 直進はすべて「距離に到達」で終わる（時間切れの保険で打ち切られていない）
                for st in steps.values():
                    if st["name"].endswith("_直進") and st["name"].startswith("R"):
                        self.assertEqual(st["reason"], "距離に到達", st["name"])

    def test_rally_right_angle_turns_are_all_right_angles(self):
        # 向き直りが必ず90度であること（鋭角な旋回が無いこと）。
        # ログの「向き直り: 目標 N度」を拾って、基準方位からの差が90度の倍数か見る。
        for course in ("L", "R"):
            with self.subTest(course=course):
                result = self.rally_right_angle(course)
                targets = [float(m.group(1))
                           for _, line in result["log"]
                           for m in [re.search(r"向き直り: 目標 (-?[\d.]+)度", line)] if m]
                self.assertGreater(len(targets), 5)
                for deg in targets:
                    self.assertAlmostEqual(deg / 90.0, round(deg / 90.0), places=6,
                                           msg=f"90度の倍数でない目標角 {deg}")

    def test_rally_right_angle_stays_in_the_field(self):
        # 直進がラリー場（相撲の右ライン〜コース右端側のライン）の中で終わること。
        # 走行の駆け引き（保険の距離で少し行き過ぎるなど）を見込んで、境界には余裕を足す。
        for course in ("L", "R"):
            with self.subTest(course=course):
                result = self.rally_right_angle(course)
                lo, hi = sim.RALLY_X_RANGE
                if course == "R":
                    lo, hi = sim.mirror_x(hi), sim.mirror_x(lo)
                frames = result["frames"]
                runs = [s for s in sim.steps_of(result)
                        if re.fullmatch(r"R\d+_直進", s["name"]) and not s.get("skipped")]
                self.assertTrue(runs)
                for s in runs:
                    end = min(frames, key=lambda f: abs(f[0] - s["end"]))
                    self.assertTrue(lo - 100 <= end[1] <= hi + 100,
                                    f"{s['name']} がラリー場の外（x={end[1]:.0f}）で終わった")

    def test_plan_fits_in_the_hub_heap(self):
        # app.cpp の台本ぜんぶが、実機のヒープ（32KB）に収まること。
        #
        # 台本の組み立ては区間の名前・std::function・std::shared_ptr をヒープから取る。
        # SPIKE-RT のヒープは drivers/newlib_stub.c の `#define HEAP_AREA_SIZE 32*1024`
        # で固定されていて増やせない。足りなくなると組み立ての途中で落ちるので、
        # 症状は「キャリブレーションが終わった直後に落ちる」になる（doc/design/memory.md）。
        #
        # ここで測れるのはPC（64ビット）での使用量なので、実機（32ビットARM）に直す。
        #   ・ポインタが半分になるぶん、同じものが約0.55倍の大きさになる
        #     （sizeof(Step) が x86-64 で176、Cortex-M4 で96）
        #   ・確保1回ごとに、tlsfの管理領域と8バイト境界へのそろえで10バイトほど増える
        result = sim.run(max_sec=1)
        pc_bytes = result["meta"]["planHeapBytes"]
        blocks = result["meta"]["planHeapCount"]
        hub_bytes = 0.55 * pc_bytes + 10 * blocks
        # 32KBぎりぎりまで使うと、Bluetoothシリアルなど他がヒープを取れなくなる。
        # 区間を足していける余裕を残して、26KBを超えたらここで気づけるようにする。
        self.assertLess(hub_bytes, 26 * 1024,
                        f"台本の組み立てが実機のヒープ(32KB)に対して大きすぎる"
                        f"（PCで{pc_bytes}バイト/{blocks}回 → 実機で約{hub_bytes / 1024:.1f}KB）。"
                        f"doc/design/memory.md の減らし方を見ること")

    def test_only_plans_keeps_other_lines(self):
        app = "  kait::makeLapPlan(plan);\n  // kait::makeSamplePlan(plan);\n  kait::makeSumoPlan(plan);\n"
        out = sim.only_plans(app, {"Sumo"})
        self.assertIn("// kait::makeLapPlan(plan);", out)
        self.assertEqual(sim.app_plans(out), ["Sumo"])


class RallyRepeatTest(unittest.TestCase):
    """src/Plans/Rally.cpp の kRepeat* が、実際の経路表の繰り返しと合っていること。

    台本はここを信じて「1回ぶんだけ区間にして、あとは Plan.repeatFrom() にくり返してもらう」。
    make rally を実行し直して経路だけ貼り替えると、ここがずれて走る場所が変わってしまう。
    """

    @classmethod
    def setUpClass(cls):
        src = (HERE.parent.parent / "src/Plans/Rally.cpp").read_text(encoding="utf-8")
        body = re.search(r"kOptimizedRoute\[\] = \{\n(.*?)\n\};", src, re.S).group(1)
        cls.points = [tuple(map(float, re.findall(r"-?\d+\.?\d*", line)))
                      for line in body.split("\n") if line.strip()]
        def value(name):
            return int(re.search(rf"constexpr \w+[\w:]* {name} = (\d+)", src).group(1))
        cls.begin = value("kRepeatFromPoint")
        cls.count = value("kRepeatPointCount")
        cls.times = value("kRepeatTimes")

    def test_repeat_block_really_repeats(self):
        if self.times <= 1:
            return
        block = self.points[self.begin:self.begin + self.count]
        self.assertEqual(len(block), self.count, "kRepeatPointCount が経路表からはみ出している")
        for n in range(1, self.times):
            at = self.begin + n * self.count
            self.assertEqual(self.points[at:at + self.count], block,
                             f"{n + 1}回目の並び（点{at}〜）が1回目と違う。"
                             "make rally をやり直したら kRepeat* も書き換えること")

    def test_repeat_block_returns_to_where_it_started(self):
        # くり返す並びは同じ点に戻ってくること。戻ってこないと、続きの区間が別の場所から引かれる。
        if self.times <= 1:
            return
        self.assertGreater(self.begin, 0, "経路の先頭からはくり返せない")
        self.assertEqual(self.points[self.begin - 1], self.points[self.begin + self.count - 1],
                         "くり返す並びが同じ点に戻ってきていない")

    def test_repeat_block_is_not_followed_by_another_copy(self):
        # 数え落としがあると、くり返せるぶんを展開したまま残してしまう
        at = self.begin + self.times * self.count
        block = self.points[self.begin:self.begin + self.count]
        self.assertNotEqual(self.points[at:at + self.count], block,
                            "まだ同じ並びが続いている。kRepeatTimes を増やせる")


class LinksTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        model = params.load_model()
        # キーは値の正本（params/*.yml）。cls.source[yml] はその値を使う C++ のファイル。
        cls.uses = {(f["path"], i["name"]): i["uses"] for f in model["files"] for g in f["groups"] for i in g
                    if i["kind"] == "param"}
        cls.source = {f["path"]: f["source"] for f in model["files"]}

    def methods(self, path, name):
        return {(u["step"], u["method"]) for u in self.uses[(path, name)]}

    def test_direct_use(self):
        self.assertIn(("4_接近", "untilClose"), self.methods("params/Sumo.yml", "kApproachStopMm"))

    def test_through_local_variable(self):
        # const int scanPower = ... kScanPower ...; → .spin(scanPower)
        self.assertIn(("3_探索_往路", "spin"), self.methods("params/Sumo.yml", "kScanPower"))

    def test_through_helper_function(self):
        # .until(touchedLine, ...) の中で使う値
        self.assertIn(("3_探索_往路", "until"), self.methods("params/Sumo.yml", "kLineValidFromDeg"))

    def test_inside_step_method(self):
        # src/Moves.cpp の turnTo の中の値は、turnTo を使う区間につながる
        self.assertIn(("2_姿勢補正", "turnTo"), self.methods("params/Moves.yml", "kTurnBrake"))
        self.assertIn(("8_直線_500mm", "untilColor"), self.methods("params/Color.yml", "kBlueMinH"))

    def test_generated_step_names(self):
        steps = {u["step"] for u in self.uses[("params/Rally.yml", "kStartGridX")]}
        self.assertIn("R%d_%d_%s_%s_直進", steps)

    def test_simulator_values_are_not_in_steps(self):
        for (path, _), uses in self.uses.items():
            if self.source[path].startswith("tools/"):
                self.assertEqual(uses, [])
        self.assertNotIn(("3_探索", "untilNear"), self.methods("params/Moves.yml", "kColorHits"))


if __name__ == "__main__":
    unittest.main(verbosity=0)
