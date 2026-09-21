#!/usr/bin/env python3
"""gui.py の確かめと書き戻しのテスト。make test から呼ぶ（実機もブラウザも要らない）。"""

import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gui  # noqa: E402
import route  # noqa: E402

SAMPLE = """\
namespace kait {

// 当日公開されたLコースの配置に書き換える。
constexpr Gate kGates[3] = {
    /* 1番目 赤(横) */ {2, 5, 3, 5},  // 当日の値に差し替える
    /* 2番目 青(縦) */ {5, 3, 5, 4},
    /* 3番目 黄(横) */ {1, 2, 2, 2},
};

namespace {

constexpr Point kOptimizedRoute[] = {
  {375.0, 875.0},
  {125.0, 125.0},
};
constexpr std::size_t kOptimizedRouteCount = 2;
}  // namespace
}  // namespace kait
"""


def gates(*legs):
    return [{"name": gui.GATE_NAMES[i], "legs": [list(a), list(b)]} for i, (a, b) in enumerate(legs)]


class ReadTest(unittest.TestCase):
    def test_reads_three_gates_with_line_numbers(self):
        read = gui.read_gates(SAMPLE)
        self.assertEqual([g["legs"] for g in read],
                         [[[2, 5], [3, 5]], [[5, 3], [5, 4]], [[1, 2], [2, 2]]])
        self.assertEqual([g["name"] for g in read], ["赤", "青", "黄"])
        self.assertEqual([g["line"] for g in read], [5, 6, 7])

    def test_reads_the_real_rally_cpp(self):
        self.assertEqual(len(gui.read_gates(gui.read_source())), 3)

    def test_missing_block_says_where(self):
        with self.assertRaisesRegex(gui.GuiError, "kGates"):
            gui.read_gates("int main() { return 0; }\n")

    def test_orientation(self):
        self.assertEqual(gui.orientation_of([[2, 5], [3, 5]]), "横")
        self.assertEqual(gui.orientation_of([[5, 3], [5, 4]]), "縦")


class WriteTest(unittest.TestCase):
    def test_only_the_numbers_change(self):
        out = gui.set_gates(SAMPLE, gates(([1, 1], [1, 2]), ([5, 3], [5, 4]), ([1, 2], [2, 2])))
        self.assertIn("/* 1番目 赤(縦) */ {1, 1, 1, 2},  // 当日の値に差し替える\n", out)
        self.assertIn("/* 2番目 青(縦) */ {5, 3, 5, 4},\n", out)
        self.assertEqual(len(out.splitlines()), len(SAMPLE.splitlines()))

    def test_writing_the_same_gates_changes_nothing(self):
        same = gates(([2, 5], [3, 5]), ([5, 3], [5, 4]), ([1, 2], [2, 2]))
        self.assertEqual(gui.set_gates(SAMPLE, same), SAMPLE)

    def test_route_array_is_replaced(self):
        out = gui.set_route(SAMPLE, [(0.0, 12.5), (1180.0, 1232.0), (250.0, 250.0)])
        self.assertIn("constexpr Point kOptimizedRoute[] = {\n  {0.0, 12.5},\n"
                      "  {1180.0, 1232.0},\n  {250.0, 250.0},\n};\n", out)
        self.assertNotIn("375.0", out)
        self.assertIn("constexpr Gate kGates[3]", out)  # ほかの配列は触らない

    def test_keeps_crlf(self):
        crlf = SAMPLE.replace("\n", "\r\n")
        out = gui.set_route(gui.set_gates(crlf, gates(([1, 1], [2, 1]), ([5, 3], [5, 4]), ([1, 2], [2, 2]))),
                            [(0.0, 0.0)])
        self.assertIn("{1, 1, 2, 1},  // 当日の値に差し替える\r\n", out)
        self.assertIn("  {0.0, 0.0},\r\n", out)
        self.assertEqual(out.count("\r\n"), out.count("\n"))  # 素の \n を混ぜていない

    def test_refuses_gates_that_are_not_adjacent(self):
        with self.assertRaisesRegex(gui.GuiError, "隣り合う"):
            gui.set_gates(SAMPLE, gates(([1, 1], [3, 3]), ([5, 3], [5, 4]), ([1, 2], [2, 2])))


class ConfigTest(unittest.TestCase):
    def setUp(self):
        self.config = gui.normalize_config(json.loads(gui.GATES_JSON.read_text(encoding="utf-8")))

    def test_gates_json_is_valid(self):
        self.assertEqual(self.config["course"], "L")
        self.assertEqual(self.config["start"]["point_mm"], list(route.RALLY_START_MM))
        self.assertEqual(self.config["finish"]["point_mm"], list(route.RALLY_FINISH_MM))

    def test_rejects_bad_input(self):
        bad = [
            ({"course": "X"}, "コース"),
            ({"laps": 0}, "周回数"),
            ({"gate_clearance_mm": -1}, "安全余裕"),
            ({"run_out_mm": 0}, "ランアウト"),
            ({"start": {"point_mm": [3000, 0]}}, "開始位置"),
            ({"gates": [{"legs": [[1, 1], [1, 2]]}]}, "3つ"),
            ({"gates": [{"legs": [[1, 1], [3, 5]]}] * 3}, "隣り合う"),
            ({"gates": [{"legs": [[0, 1], [1, 1]]}] * 3}, "1〜5"),
        ]
        for patch, message in bad:
            with self.subTest(patch=patch), self.assertRaisesRegex(gui.GuiError, message):
                gui.normalize_config(dict(self.config, **patch))

    def test_writes_gates_json_the_way_it_is_written_now(self):
        # 書き戻しても書き方が変わらないこと（座標が1行ずつに散らばると差分が読めない）
        self.assertEqual(gui.dump_config(self.config), gui.GATES_JSON.read_text(encoding="utf-8"))

    def test_dumped_json_reads_back_the_same(self):
        config = gui.normalize_config(dict(self.config, gate_clearance_mm=12.5, laps=3))
        self.assertEqual(gui.normalize_config(json.loads(gui.dump_config(config))), config)

    def test_integers_stay_integers(self):
        out = gui.normalize_config(dict(self.config, run_out_mm=125.0, gate_clearance_mm=12.5))
        self.assertEqual(out["run_out_mm"], 125)
        self.assertEqual(out["gate_clearance_mm"], 12.5)

    def test_warns_when_orientation_differs_from_the_rules(self):
        # 赤は規約で横向き。縦に置いたら注意を出す（計算は通す）
        config = dict(self.config, gates=gates(([1, 1], [1, 2]), ([5, 3], [5, 4]), ([1, 2], [2, 2])))
        self.assertTrue(any("赤" in w for w in gui.warnings_of(config)))
        self.assertEqual(gui.warnings_of(self.config), [])


def gate_pillar(config, index):
    """ゲートの柱の位置[mm]（Lコース座標）。どの配置でもここは必ず通れない。"""
    legs = config["gates"][index]["legs"]
    a = route.grid_point(legs[0][0], legs[0][1], True)
    return [a.x, a.y]


class ComputeTest(unittest.TestCase):
    def setUp(self):
        self.config = gui.load_config()

    def test_matches_the_cli(self):
        data, cli_gates = route.read_config(gui.GATES_JSON)
        rows, _ = route.run_optimizer(data, cli_gates)
        self.assertEqual(gui.compute(self.config)["cpp"], route.format_cpp_route(rows))

    def test_cpp_is_always_the_left_course(self):
        left = gui.compute(self.config)
        right = gui.compute(dict(self.config, course="R"))
        self.assertEqual(left["cpp"], right["cpp"])
        # 画面に描く経路のほうは鏡像になっている（yは折り返さない）
        self.assertAlmostEqual(right["segments"][0]["from_mm"][0],
                               route.FIELD_WIDTH_MM - left["segments"][0]["from_mm"][0])
        self.assertAlmostEqual(right["segments"][0]["from_mm"][1],
                               left["segments"][0]["from_mm"][1])

    def test_unreachable_setting_says_why_in_japanese(self):
        # 柱の真上はどの配置でも必ず通れない。配置を変えてもこのテストが効くようにする。
        config = dict(self.config, start={"point_mm": gate_pillar(self.config, 0), "heading_deg": 0})
        with self.assertRaisesRegex(gui.GuiError, "開始位置"):
            gui.compute(config)

    def test_the_committed_route_matches_the_committed_gates(self):
        """Rally.cpp の kGates と kOptimizedRoute がずれていないこと。"""
        source = gui.read_source()
        # ずらし量(bias_mm)は gates.json 側にしか無いので、そこから持ってくる。
        config = dict(self.config,
                      gates=[{"name": g["name"], "legs": g["legs"],
                              "bias_mm": committed.get("bias_mm", 0)}
                             for g, committed in zip(gui.read_gates(source), self.config["gates"])])
        points = [row["to_mm"] for row in gui.optimize(config, "L")[0]]
        self.assertEqual(gui.set_route(source, points), source)


class OverlayTest(unittest.TestCase):
    def test_course_geometry_has_the_grid_origin(self):
        geometry = gui.load_course_geometry()
        self.assertEqual(geometry["gridOrigin"],
                         {"L": [0.0, 0.0], "R": [2730.0, 0.0]})

    def test_grid_origin_matches_the_course_markers(self):
        """格子原点がコースデータの薄灰円マーカー（5×5）と合っていること。"""
        data = json.loads(gui.COURSE_GEOMETRY_JSON.read_text(encoding="utf-8"))
        for side, origin in (("left", (1057.1, 2145.2)), ("right", (3402.9, 2145.2))):
            dots = [f for f in data["features"]
                    if f.get("w") == 22.5 and f.get("h") == 22.5 and f.get("side") == side
                    and f.get("edge") == "灰"]
            self.assertEqual(len(dots), 25)
            # 実250mmピッチ=ページ125単位の5×5であること
            self.assertAlmostEqual(max(f["cx"] for f in dots) - min(f["cx"] for f in dots),
                                   125.0 * 4, delta=1.0)
            self.assertAlmostEqual(max(f["cy"] for f in dots) - min(f["cy"] for f in dots),
                                   125.0 * 4, delta=1.0)
            # 左上（ページY上向きのいちばん上）が格子原点と合っていること
            self.assertAlmostEqual(min(f["cx"] for f in dots) * 2, origin[0], delta=0.1)
            grid_top = (data["page"]["height"] - max(f["cy"] for f in dots)) * 2
            self.assertAlmostEqual(grid_top, origin[1], delta=0.1)

    def test_course_point_matches_the_simulator_origin(self):
        """重ね表示の式が tools/sim と同じ実コース座標を指すこと。"""
        # 格子G1-1（ローカルY上向き）→ 画像の実座標。折り返しはページの高さ3640で行う
        # （マット高さ3630を使うと10mmずれる）。
        self.assertEqual(gui.course_point([1057.1, 1494.8], "L"), [1057.1, 2145.2])
        # Rコースは格子G5-1がいちばん左。ローカル672.9＋コース半分2730。
        self.assertEqual(gui.course_point([672.9, 1494.8], "R"), [3402.9, 2145.2])

    def test_spots_cover_lines_and_color_changes(self):
        geometry = gui.load_course_geometry()
        spots = geometry["spots"]
        kinds = {s["kind"] for s in spots}
        self.assertEqual(kinds, {"line", "marker"})
        sides = {s["side"] for s in spots}
        self.assertEqual(sides, {"left", "right"})
        # 線上の点は接線方位を持ち、ページ内に収まる
        lines = [s for s in spots if s["kind"] == "line"]
        self.assertGreater(len(lines), 100)
        for spot in lines:
            self.assertIsNotNone(spot["heading_deg"])
            self.assertTrue(0 <= spot["x"] <= geometry["width"])
            self.assertTrue(0 <= spot["y"] <= geometry["height"])
        # 色の変わる点に団子の青が入っていること
        blues = [s for s in spots if s["kind"] == "marker" and "青" in s["label"]]
        self.assertTrue(any("円" in s["label"] for s in blues))
        for spot in [s for s in spots if s["kind"] == "marker"]:
            self.assertIsNone(spot["heading_deg"])


class SaveTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp)
        self.cpp = self.tmp / "Rally.cpp"
        self.json = self.tmp / "gates.json"
        shutil.copyfile(gui.RALLY_CPP, self.cpp)
        shutil.copyfile(gui.GATES_JSON, self.json)
        for name, value in (("RALLY_CPP", self.cpp), ("GATES_JSON", self.json)):
            original = getattr(gui, name)
            setattr(gui, name, value)
            self.addCleanup(setattr, gui, name, original)
        self.config = gui.normalize_config(
            dict(gui.load_config(), finish=None,
                 gates=gates(([1, 5], [2, 5]), ([5, 3], [5, 4]), ([1, 2], [2, 2]))))

    def test_writes_both_files(self):
        saved = gui.save(self.config, ["json", "cpp"])
        self.assertEqual(saved, ["tools/rallyroute/gates.json", "src/Plans/Rally.cpp"])
        self.assertEqual(json.loads(self.json.read_text(encoding="utf-8"))["gates"][0]["legs"],
                         [[1, 5], [2, 5]])
        text = self.cpp.read_text(encoding="utf-8")
        self.assertEqual(gui.read_gates(text)[0]["legs"], [[1, 5], [2, 5]])
        expected = [row["to_mm"] for row in gui.optimize(self.config, "L")[0]]
        self.assertEqual(gui.set_route(text, expected), text)

    def test_json_only_leaves_the_source_alone(self):
        before = self.cpp.read_text(encoding="utf-8")
        gui.save(self.config, ["json"])
        self.assertEqual(self.cpp.read_text(encoding="utf-8"), before)

    def test_refuses_to_write_a_setting_with_no_route(self):
        before_cpp = self.cpp.read_text(encoding="utf-8")
        before_json = self.json.read_text(encoding="utf-8")
        broken = dict(self.config, start={"point_mm": gate_pillar(self.config, 0), "heading_deg": 0})
        with self.assertRaises(gui.GuiError):
            gui.save(broken, ["json", "cpp"])
        # 経路が出ないときは、どちらのファイルも書き換えない。
        self.assertEqual(self.cpp.read_text(encoding="utf-8"), before_cpp)
        self.assertEqual(self.json.read_text(encoding="utf-8"), before_json)

    def test_refuses_unknown_target(self):
        with self.assertRaises(gui.GuiError):
            gui.save(self.config, ["app.cpp"])


if __name__ == "__main__":
    unittest.main(verbosity=0)
