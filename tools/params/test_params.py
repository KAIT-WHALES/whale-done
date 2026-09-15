#!/usr/bin/env python3
"""params.py の読み取りと書き戻しのテスト。make test から呼ぶ（実機もブラウザも要らない）。"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import params  # noqa: E402

SAMPLE = """\
// 見本の台本。
namespace {

constexpr int kOutside = 1;  // ブロックの外なので出ない

// ══ 実機で合わせる値 ═══════════════════════════════════
// 1. 移動
constexpr int kMovePower = 40;
constexpr double kMoveMm = 100.0;  // 進む距離

// ponytail: 暫定値。
constexpr double kNegative = -90.0;
constexpr double kDerived = kMoveMm * 2.0;
constexpr bool kInvert = false;
// ═════════════════════════════════════════════════════
}  // namespace
"""


class ParseTest(unittest.TestCase):
    def test_blank_lines_split_groups(self):
        groups = params.parse(SAMPLE)
        self.assertEqual(len(groups), 2)
        self.assertEqual([i["kind"] for i in groups[0]], ["text", "param", "param"])

    def test_outside_block_is_ignored(self):
        self.assertNotIn("kOutside", params.params_of(params.parse(SAMPLE)))

    def test_reads_type_value_comment_and_line(self):
        p = params.params_of(params.parse(SAMPLE))["kMoveMm"]
        self.assertEqual((p["type"], p["value"], p["comment"], p["line"]), ("double", "100.0", "進む距離", 9))
        self.assertTrue(p["editable"])

    def test_expression_is_read_only(self):
        p = params.params_of(params.parse(SAMPLE))
        self.assertFalse(p["kDerived"]["editable"])
        self.assertTrue(p["kNegative"]["editable"])
        self.assertTrue(p["kInvert"]["editable"])

    def test_title(self):
        self.assertEqual(params.title_of(SAMPLE, Path("Sample.cpp")), "見本の台本")
        self.assertEqual(params.title_of("#pragma once\n", Path("Color.hpp")), "Color.hpp")

    def test_every_source_block_parses(self):
        # 実際の src/ で、ブロックがあるのに値が1つも取れないファイルが無いこと
        model = params.load_model()
        self.assertTrue(model["files"])
        for f in model["files"]:
            self.assertTrue(any(i["kind"] == "param" for g in f["groups"] for i in g), f["path"])


class WriteTest(unittest.TestCase):
    def test_only_the_value_changes(self):
        out = params.set_values(SAMPLE, {"kMovePower": "45", "kMoveMm": "120"})
        self.assertIn("constexpr int kMovePower = 45;\n", out)
        self.assertIn("constexpr double kMoveMm = 120.0;  // 進む距離\n", out)
        self.assertEqual(len(out.splitlines()), len(SAMPLE.splitlines()))
        self.assertEqual(out.replace("45", "40").replace("120.0", "100.0"), SAMPLE)

    def test_normalize(self):
        self.assertEqual(params.normalize("double", "+3"), "3.0")
        self.assertEqual(params.normalize("double", "0.25"), "0.25")
        self.assertEqual(params.normalize("double", "-90"), "-90.0")
        self.assertEqual(params.normalize("int", "007"), "7")
        self.assertEqual(params.normalize("bool", " true "), "true")
        for type_, bad in [("int", "4.5"), ("double", "abc"), ("double", ""), ("bool", "1")]:
            with self.assertRaises(params.ParamError):
                params.normalize(type_, bad)

    def test_keeps_crlf(self):
        crlf = SAMPLE.replace("\n", "\r\n")
        out = params.set_values(crlf, {"kInvert": "true"})
        self.assertIn("constexpr bool kInvert = true;\r\n", out)
        self.assertEqual(out.count("\r\n"), crlf.count("\r\n"))

    def test_refuses_unknown_and_expression(self):
        with self.assertRaises(params.ParamError):
            params.set_values(SAMPLE, {"kOutside": "2"})
        with self.assertRaises(params.ParamError):
            params.set_values(SAMPLE, {"kDerived": "3.0"})

    def test_save_refuses_files_outside_src(self):
        with self.assertRaises(params.ParamError):
            params.save([{"path": "app.cpp", "name": "kMovePower", "value": "1"}])


if __name__ == "__main__":
    unittest.main(verbosity=0)
