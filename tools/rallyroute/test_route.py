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

    def test_mirrored_course_runs(self):
        mirrored = [route.Gate(gate.name,
                               route.Point(1000 - gate.first.x, gate.first.y),
                               route.Point(1000 - gate.second.x, gate.second.y))
                     for gate in self.gates]
        data = dict(self.config)
        data["start"] = {"point_mm": [1000 - 1180, 650], "heading_deg": 0}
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


if __name__ == "__main__":
    unittest.main(verbosity=2)
