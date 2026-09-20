#!/usr/bin/env python3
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
            start = route.Point(*row["from_mm"])
            end = route.Point(*row["to_mm"])
            if row["phase"] == "approach":
                self.assertTrue(route.segment_clear(start, end, obstacles))
            else:
                target = row["gate"] - 1
                other_obstacles = obstacles[:target] + obstacles[target + 1:]
                self.assertTrue(route.segment_clear(start, end, other_obstacles))

    def test_corrected_start_points(self):
        self.assertEqual(self.config["start"]["point_mm"], [1180, 145])
        rows, _ = route.run_optimizer(self.config, self.gates)
        self.assertEqual(rows[0]["from_mm"], [1180.0, 145.0])

        data = dict(self.config)
        data["course"] = "R"
        rows, _ = route.run_optimizer(data, self.gates)
        self.assertEqual(rows[0]["from_mm"], [0.0, 145.0])

    def test_mirrored_course_runs(self):
        mirrored = [route.Gate(gate.name,
                               route.Point(route.FIELD_WIDTH_MM - gate.first.x, gate.first.y),
                               route.Point(route.FIELD_WIDTH_MM - gate.second.x, gate.second.y))
                     for gate in self.gates]
        data = dict(self.config)
        data["start"] = {"point_mm": [0, 145], "heading_deg": 0}
        rows, summary = route.run_optimizer(data, mirrored)
        self.assertTrue(rows)
        self.assertGreater(summary["distance_mm"], 0)

    def test_start_inside_gate_has_actionable_error(self):
        data = dict(self.config)
        data["start"] = {"point_mm": [1000, 650], "heading_deg": 0}
        with self.assertRaisesRegex(ValueError, "start is inside"):
            route.run_optimizer(data, self.gates)

    def test_grid_position_formats(self):
        self.assertEqual(route.parse_grid_position("G2-5"), (2.0, 5.0))
        self.assertEqual(route.parse_grid_position("2 5"), (2.0, 5.0))
        self.assertEqual(route.parse_grid_position("2,5"), (2.0, 5.0))

    def test_grid_origin_is_upper_left(self):
        self.assertEqual(route.grid_point(1, 1, True), route.Point(0, 0))
        self.assertEqual(route.grid_point(1, 5, True), route.Point(0, 1000))

    def test_parallel_segment_beside_a_gate_is_clear(self):
        # 矩形と同じ帯（x方向）に居るだけの縦線は、遠く離れていれば通れる。
        rect = route.Rect(-25.0, 225.0, 275.0, 275.0)
        self.assertTrue(route.segment_clear(route.Point(125, 875), route.Point(125, 1125), [rect]))
        self.assertFalse(route.segment_clear(route.Point(125, 0), route.Point(125, 500), [rect]))

    def test_gate_next_to_another_gate_column_has_a_route(self):
        # 赤(G1-5〜G2-5)と黄(G1-2〜G2-2)のように、同じ列に2つ並ぶ配置でも経路が出ること。
        data = dict(self.config)
        gates = [route.Gate("赤", route.grid_point(1, 5, True), route.grid_point(2, 5, True)),
                 route.Gate("青", route.grid_point(5, 3, True), route.grid_point(5, 4, True)),
                 route.Gate("黄", route.grid_point(1, 2, True), route.grid_point(2, 2, True))]
        rows, summary = route.run_optimizer(data, gates)
        self.assertTrue(rows)
        self.assertGreater(summary["distance_mm"], 0)

    def test_heading_reverses_y_only(self):
        self.assertEqual(route.heading(route.Point(0, 0), route.Point(0, 100)), 180.0)
        self.assertEqual(route.heading(route.Point(0, 0), route.Point(100, 0)), 90.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
