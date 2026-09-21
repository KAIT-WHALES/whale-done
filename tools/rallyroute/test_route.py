#!/usr/bin/env python3
import re
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import route  # noqa: E402


class RallyRouteTest(unittest.TestCase):
    def setUp(self):
        self.config, self.gates = route.read_config(HERE / "gates.json")

    def test_default_route_is_collision_free(self):
        rows, summary = route.run_optimizer(self.config, self.gates)
        self.assertGreater(summary["distance_mm"], 0)
        self.assertGreater(summary["turn_abs_deg"], 0)
        obstacles = [route.gate_rect(gate, self.config["gate_clearance_mm"]) for gate in self.gates]
        for row in rows:
            if row["phase"] == "finish_approach":
                continue
            start = route.Point(*row["from_mm"])
            end = route.Point(*row["to_mm"])
            if row["phase"] == "approach":
                self.assertTrue(route.segment_clear(start, end, obstacles))
            else:
                target = row["gate"] - 1
                other_obstacles = obstacles[:target] + obstacles[target + 1:]
                self.assertTrue(route.segment_clear(start, end, other_obstacles))

    def test_every_leg_turns_only_by_90_degrees(self):
        # 旋回はすべて90度（doc/rally.md「経路の決め方」）。区間はX・Yのどちらか一方向へ
        # 伸び、方位は0/±90/180のどれかになる。斜めの区間が1つでも混ざると、そこで
        # 90度以外の向き直りが入る。
        rows, summary = route.run_optimizer(self.config, self.gates)
        for row in rows:
            self.assertAlmostEqual(abs(row["heading_deg"]) % 90.0, 0.0, places=6, msg=str(row))
            self.assertAlmostEqual(abs(row["turn_deg"]) % 90.0, 0.0, places=6, msg=str(row))
            start = route.Point(*row["from_mm"])
            end = route.Point(*row["to_mm"])
            if row["distance_mm"] > 0:
                self.assertIsNotNone(route.direction_of(start, end), str(row))
        self.assertAlmostEqual(summary["turn_abs_deg"] % 90.0, 0.0, places=6)

    def test_axis_path_goes_around_a_gate(self):
        # 障害物をまたぐ経路でも、軸に沿ったまま迂回すること（斜めに逃げない）。
        obstacles = [route.Rect(100.0, 100.0, 200.0, 200.0)]
        bounds = route.Rect(0.0, 0.0, 300.0, 300.0)
        distance, turns, points = route.shortest_path(
            route.Point(150.0, 50.0), route.Point(150.0, 250.0), obstacles, bounds)
        self.assertGreater(distance, 200.0)  # まっすぐは通れないので遠回りになる
        self.assertGreater(turns, 0)
        for first, second in zip(points, points[1:]):
            self.assertIsNotNone(route.direction_of(first, second))

    def test_a_point_on_the_black_line_is_snapped_in(self):
        # 開始・終了位置は「黒線の上」に置く点なので、地図を押すと線の外へ数mm出ることがある。
        # そのたびに経路が出ないのでは使えないので、黒線の帯ぶんまでは縁へ寄せて受け付ける。
        data = dict(self.config)
        data["finish"] = {"point_mm": [890.0, 1369.8], "heading_deg": -90}  # 相撲の右ラインの18mm外
        rows, _ = route.run_optimizer(data, self.gates)
        self.assertEqual(rows[-1]["to_mm"], [route.RALLY_FIELD_MM[0], 1369.8])
        # 離れすぎているのは入力の間違いなので、そのままエラーにする。
        data["finish"] = {"point_mm": [300.0, 1369.8], "heading_deg": -90}
        with self.assertRaisesRegex(ValueError, "outside the field bounds"):
            route.run_optimizer(data, self.gates)

    def test_wide_clearance_still_has_a_route(self):
        # ゲートの部品（TSチーズ13）ぶん余白を大きく取っても経路が出ること。
        # くぐるゲート自身にまで gate_clearance_mm を効かせると、黒線に近いゲートで
        # 入口が自分の矩形の中に入ってしまい、経路が出なくなる。
        data = dict(self.config, gate_clearance_mm=100.0, run_out_mm=250.0)
        rows, summary = route.run_optimizer(data, self.gates)
        self.assertTrue(rows)
        self.assertGreater(summary["distance_mm"], 0)

    def test_corrected_start_points(self):
        self.assertEqual(self.config["start"]["point_mm"], list(route.RALLY_START_MM))
        rows, _ = route.run_optimizer(self.config, self.gates)
        self.assertEqual(rows[0]["from_mm"], list(route.RALLY_START_MM))

        # Rコースは鏡像。開始位置はLコースで書くので、xだけ折り返した点から始まる。
        data = dict(self.config)
        data["finish"] = None
        data["course"] = "R"
        rows, _ = route.run_optimizer(data, self.gates)
        self.assertAlmostEqual(rows[0]["from_mm"][0],
                               route.FIELD_WIDTH_MM - route.RALLY_START_MM[0])
        self.assertAlmostEqual(rows[0]["from_mm"][1], route.RALLY_START_MM[1])

    def test_start_matches_the_plan(self):
        # 開始位置がずれると、1区間目だけ別の場所から引かれて走行体がコースの外へ出る。
        # ツール（gates.json）と台本（Rally.cpp の kStartPointL）で同じ点を指すこと。
        text = (route.Path(__file__).resolve().parents[2] / "src/Plans/Rally.cpp").read_text(encoding="utf-8")
        match = re.search(r"kStartPointL\s*=\s*\{\s*([-\d.]+)\s*,\s*([-\d.]+)\s*\}", text)
        self.assertIsNotNone(match, "Rally.cpp に kStartPointL が見つからない")
        self.assertEqual((float(match.group(1)), float(match.group(2))), route.RALLY_START_MM)

    def test_mirrored_course_runs(self):
        mirrored = [route.Gate(gate.name,
                               route.Point(route.FIELD_WIDTH_MM - gate.first.x, gate.first.y),
                               route.Point(route.FIELD_WIDTH_MM - gate.second.x, gate.second.y))
                     for gate in self.gates]
        data = dict(self.config)
        data["start"] = {"point_mm": list(route.RALLY_START_MM), "heading_deg": 0}
        rows, summary = route.run_optimizer(data, mirrored)
        self.assertTrue(rows)
        self.assertGreater(summary["distance_mm"], 0)

    def test_mirrored_course_reflects_start_heading(self):
        left_data = dict(self.config)
        left_data["start"] = {"point_mm": list(route.RALLY_START_MM), "heading_deg": 90}
        left_rows, _ = route.run_optimizer(left_data, self.gates)
        data = dict(left_data, course="R")
        right_gates = [route.Gate(gate.name,
                                  route.Point(route.FIELD_WIDTH_MM - gate.first.x, gate.first.y),
                                  route.Point(route.FIELD_WIDTH_MM - gate.second.x, gate.second.y))
                       for gate in self.gates]
        rows, _ = route.run_optimizer(data, right_gates)
        # 開始位置はLコースで書くので、Rコースではxが折り返る（ゲート・ラリー場と同じ扱い）。
        self.assertAlmostEqual(rows[0]["from_mm"][0],
                               route.FIELD_WIDTH_MM - route.RALLY_START_MM[0])
        self.assertEqual(rows[0]["from_mm"][1], left_rows[0]["from_mm"][1])

    def test_start_inside_gate_has_actionable_error(self):
        # 柱の真上はどの配置でも必ず通れない（柱のあいだの帯だけ空いている）ので、
        # 配置を変えてもこのテストは効く。
        data = dict(self.config)
        pillar = self.gates[0].first
        data["start"] = {"point_mm": [pillar.x, pillar.y], "heading_deg": 0}
        with self.assertRaisesRegex(ValueError, "start is inside"):
            route.run_optimizer(data, self.gates)

    def test_grid_position_formats(self):
        self.assertEqual(route.parse_grid_position("G2-5"), (2.0, 5.0))
        self.assertEqual(route.parse_grid_position("2 5"), (2.0, 5.0))
        self.assertEqual(route.parse_grid_position("2,5"), (2.0, 5.0))

    def test_rally_field_is_mirrored_for_the_right_course(self):
        # ラリー場は黒線に挟まれた領域。Rコースはxだけ鏡像になる。
        left = route.rally_field("L")
        right = route.rally_field("R")
        self.assertEqual((left.xmin, left.ymin, left.xmax, left.ymax), route.RALLY_FIELD_MM)
        self.assertAlmostEqual(right.xmin, route.FIELD_WIDTH_MM - left.xmax)
        self.assertAlmostEqual(right.xmax, route.FIELD_WIDTH_MM - left.xmin)
        self.assertEqual((right.ymin, right.ymax), (left.ymin, left.ymax))

    def test_run_out_is_clamped_to_the_black_line(self):
        # 黒線に近い列のゲートは、run_out ぶん外へ出した点がラリー場の縁に収まる。
        data = dict(self.config, finish=None, run_out_mm=300)
        gates = [route.Gate("赤", route.grid_point(1, 1, True), route.grid_point(1, 2, True)),
                 route.Gate("青", route.grid_point(3, 3, True), route.grid_point(4, 3, True)),
                 route.Gate("黄", route.grid_point(5, 4, True), route.grid_point(5, 5, True))]
        rows, _ = route.run_optimizer(data, gates)
        field = route.rally_field("L")
        for row in rows:
            for x, y in (row["from_mm"], row["to_mm"]):
                self.assertGreaterEqual(x, field.xmin - 1e-6)
                self.assertLessEqual(x, field.xmax + 1e-6)
                self.assertGreaterEqual(y, field.ymin - 1e-6)
                self.assertLessEqual(y, field.ymax + 1e-6)

    def test_grid_origin_is_upper_left(self):
        # 格子番号は左上起点のまま。mm座標のYは上向き。
        self.assertAlmostEqual(route.grid_point(1, 1, True).x, 1057.1)
        self.assertAlmostEqual(route.grid_point(1, 1, True).y, 1494.8)
        self.assertAlmostEqual(route.grid_point(1, 5, True).x, 1057.1)
        self.assertAlmostEqual(route.grid_point(1, 5, True).y, 494.8)
        self.assertEqual(route.grid_point(2, 1, True).x - route.grid_point(1, 1, True).x, 250)
        self.assertEqual(route.grid_point(1, 1, True).y - route.grid_point(1, 2, True).y, 250)

    def test_parallel_segment_beside_a_gate_is_clear(self):
        # 矩形と同じ帯（x方向）に居るだけの縦線は、遠く離れていれば通れる。
        rect = route.Rect(-25.0, 225.0, 275.0, 275.0)
        self.assertTrue(route.segment_clear(route.Point(125, 875), route.Point(125, 1125), [rect]))
        self.assertFalse(route.segment_clear(route.Point(125, 0), route.Point(125, 500), [rect]))

    def test_gate_next_to_another_gate_column_has_a_route(self):
        # 赤(G1-5〜G2-5)と黄(G1-2〜G2-2)のように、同じ列に2つ並ぶ配置でも経路が出ること。
        data = dict(self.config)
        data["finish"] = None
        gates = [route.Gate("赤", route.grid_point(1, 5, True), route.grid_point(2, 5, True)),
                 route.Gate("青", route.grid_point(5, 3, True), route.grid_point(5, 4, True)),
                 route.Gate("黄", route.grid_point(1, 2, True), route.grid_point(2, 2, True))]
        rows, summary = route.run_optimizer(data, gates)
        self.assertTrue(rows)
        self.assertGreater(summary["distance_mm"], 0)

    def test_heading_zero_points_up(self):
        self.assertEqual(route.heading(route.Point(0, 0), route.Point(0, 100)), 0.0)
        self.assertEqual(route.heading(route.Point(0, 0), route.Point(100, 0)), -90.0)

    def test_optional_finish_point_and_heading(self):
        data = dict(self.config)
        data["finish"] = {"point_mm": [2237.3, 1617.3], "heading_deg": 90}
        rows, summary = route.run_optimizer(data, self.gates)
        self.assertEqual(rows[-2]["phase"], "finish_approach")
        self.assertEqual(rows[-1]["phase"], "finish_turn")
        self.assertEqual(rows[-1]["heading_deg"], 90.0)
        self.assertGreater(summary["finish_distance_mm"], 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
