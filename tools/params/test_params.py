#!/usr/bin/env python3
"""params/*.yml の読み取り・書き戻し・生成のテスト。make test から呼ぶ（実機もブラウザも要らない）。"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gen  # noqa: E402
import params  # noqa: E402
import yaml  # noqa: E402

SAMPLE = """\
# 見本の台本の値。
title: "見本の台本"
file: "src/Plans/Sample.cpp"
header: "src/generated/Sample.params.hpp"
groups:
  - params:
      - name: "kMovePower"
        note: |
          1. 移動
        value: 40
      - name: "kMoveMm"
        note: 進む距離
        value: 100.0
  - params:
      - name: "kNegative"
        note: 暫定値。
        value: -90.0
      - name: "kDerived"
        type: "double"
        expr: "kMoveMm * 2.0"
      - name: "kInvert"
        value: false
    note_after: |
      この下に足す。
"""

TYPES = {"kMovePower": "int", "kMoveMm": "double", "kNegative": "double", "kInvert": "bool"}


class YmlTest(unittest.TestCase):
    def test_reads_scalars(self):
        data = yaml.safe_load(SAMPLE)
        first = data["groups"][0]["params"]
        self.assertEqual(first[0]["value"], 40)
        self.assertEqual(first[1]["value"], 100.0)
        self.assertIs(data["groups"][1]["params"][2]["value"], False)
        self.assertEqual(first[0]["note"], "1. 移動\n")
        self.assertEqual(first[1]["note"], "進む距離")
        self.assertEqual(data["groups"][1]["note_after"], "この下に足す。\n")
        self.assertNotIn("type", first[0])  # value があれば type は省いてよい

    def test_every_yml_in_the_repo_is_readable(self):
        files = sorted((params.ROOT / "params").rglob("*.yml"))
        self.assertTrue(files)
        for path in files:
            with self.subTest(path=path.name):
                self.assertIsInstance(yaml.safe_load(path.read_text(encoding="utf-8")), dict)

    def test_dump_round_trip(self):
        data = {"note": "Lコース\n2周目", "values": {"Lap": {"kA": 520.0, "kB": 0, "kC": True}}}
        out = gen.dump_yaml(data)
        self.assertEqual(yaml.safe_load(out), data)
        self.assertIn("note: |-\n  Lコース\n  2周目\n", out)  # 複数行は | のブロックスカラ
        self.assertIn("Lコース", out)                          # 日本語をエスケープしない
        self.assertLess(out.index("kA"), out.index("kB"))      # 書いた順のまま


class GenTest(unittest.TestCase):
    def setUp(self):
        self.doc = gen.load_doc(Path("Sample.yml"), SAMPLE)

    def test_header_keeps_notes_and_order(self):
        text = gen.header_text(self.doc)
        self.assertIn("// 1. 移動\nconstexpr int kMovePower = 40;\n", text)
        self.assertIn("// 進む距離\nconstexpr double kMoveMm = 100.0;\n", text)
        self.assertIn("constexpr double kDerived = kMoveMm * 2.0;\n", text)
        self.assertIn("constexpr bool kInvert = false;\n", text)
        self.assertIn("// この下に足す。\n", text)
        self.assertNotIn("//\n", text)  # 説明の無い値に空のコメント行を作らない

    def test_type_is_inferred_from_value(self):
        params = gen.params_of(self.doc)
        self.assertEqual(params["kMovePower"]["type"], "int")
        self.assertEqual(params["kMoveMm"]["type"], "double")
        self.assertEqual(params["kInvert"]["type"], "bool")

    def test_explicit_type_must_match_the_inferred_one(self):
        with self.assertRaises(gen.GenError):
            gen.load_doc(Path("S.yml"), SAMPLE.replace(
                '- name: "kMovePower"', '- name: "kMovePower"\n        type: "double"'))
        # 一致していれば書いてもよい（value を省いた expr は必須のまま）
        doc = gen.load_doc(Path("S.yml"), SAMPLE.replace(
            '- name: "kMovePower"', '- name: "kMovePower"\n        type: "int"'))
        self.assertEqual(gen.params_of(doc)["kMovePower"]["type"], "int")

    def test_expr_still_needs_an_explicit_type(self):
        with self.assertRaises(gen.GenError):
            gen.load_doc(Path("S.yml"), SAMPLE.replace('        type: "double"\n        expr:', '        expr:'))

    def test_double_needs_a_decimal_point(self):
        # 小数点が無いと int と推定される。double にしたいなら 100.0 と書く（40 は書けない）
        doc = gen.load_doc(Path("S.yml"), SAMPLE.replace("value: 100.0", "value: 100"))
        self.assertEqual(gen.params_of(doc)["kMoveMm"]["type"], "int")
        self.assertIn("kMoveMm = 100;", gen.header_text(doc))

    def test_refuses_broken_yml(self):
        for bad in ('title: "x"\n',                                        # file / header が無い
                    SAMPLE.replace('header: "src/', 'header: "../../src/'),  # リポジトリの外へ書こうとする
                    SAMPLE.replace("value: 40", 'value: "yes"'),            # int に文字列（型が推定できない）
                    SAMPLE.replace('- name: "kInvert"\n        value: false',
                                   '- name: "kInvert"\n        type: "bool"\n        value: 0'),  # 明示した型と食い違う
                    SAMPLE.replace('expr: "kMoveMm * 2.0"', "value: 1.0\n        expr: \"x\""),
                    SAMPLE.replace('- name: "kInvert"', '- name: "kMoveMm"')):  # 同じ名前が二度
            with self.assertRaises(gen.GenError):
                gen.load_doc(Path("S.yml"), bad)

    def test_repo_is_up_to_date(self):
        # params/*.yml を直したのにヘッダを作り直し忘れていないこと
        gen.generate()
        self.assertEqual(gen.stale(), [])

    def test_every_yml_has_values(self):
        model = params.load_model()
        self.assertTrue(model["files"])
        for f in model["files"]:
            self.assertTrue(any(i["kind"] == "param" for g in f["groups"] for i in g), f["path"])
            self.assertTrue((params.ROOT / f["source"]).exists(), f["source"])

    def test_headers_are_included_by_their_source(self):
        for doc in gen.load_docs():
            source = (params.ROOT / doc["file"]).read_text(encoding="utf-8")
            self.assertIn(Path(doc["header"]).name, source, doc["path"])


class WriteTest(unittest.TestCase):
    def test_only_the_value_changes(self):
        out = params.set_values(SAMPLE, {"kMovePower": "45", "kMoveMm": "120"}, TYPES)
        self.assertIn("        value: 45\n", out)
        self.assertIn("        value: 120.0\n", out)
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
        out = params.set_values(crlf, {"kInvert": "true"}, TYPES)
        self.assertIn("        value: true\r\n", out)
        self.assertEqual(out.count("\r\n"), crlf.count("\r\n"))

    def test_double_is_always_a_yaml_number(self):
        # 小数点が無いと PyYAML は数と見なさない（1e-6 が文字列になる）
        for raw in ("1e-6", "1E3", "+3", "0.00", "40"):
            value = params.normalize("double", raw)
            self.assertIsInstance(yaml.safe_load(value), float, raw)

    def test_catches_a_value_that_does_not_take_effect(self):
        # value: の行が二重にあると、書く行と読む値がずれる。保存の前に止めること
        broken = SAMPLE.replace("        value: 40\n", "        value: 40\n        value: 41\n")
        with self.assertRaises(params.ParamError):
            params.check_written("params/Sample.yml",
                                 params.set_values(broken, {"kMovePower": "45"}, TYPES),
                                 {"kMovePower": "45"}, TYPES)

    def test_refuses_unknown_name(self):
        with self.assertRaises(params.ParamError):
            params.set_values(SAMPLE, {"kNothing": "2"}, {"kNothing": "int"})

    def test_refuses_expression_and_unknown_file(self):
        with self.assertRaises(params.ParamError):
            params.apply_changes([{"path": "params/Lap.yml", "name": "kSeg1Mm", "value": "1.0"}])
        with self.assertRaises(params.ParamError):
            params.apply_changes([{"path": "src/Plans/Lap.cpp", "name": "kLapEnd1Mm", "value": "1.0"}])
        with self.assertRaises(params.ParamError):
            params.apply_changes([{"path": "params/Lap.yml", "name": "kNothing", "value": "1.0"}])


class PresetTest(unittest.TestCase):
    def test_save_and_apply_round_trip(self):
        rel = None
        lap = params.ROOT / "params" / "Lap.yml"
        before = lap.read_text(encoding="utf-8")
        try:
            params.save([{"path": "params/Lap.yml", "name": "kLapEnd1Mm", "value": "555"}])
            rel = params.preset_save("zz_test_preset", "テスト用")
            self.assertIn({"name": "zz_test_preset", "note": "テスト用", "broken": False},
                          params.preset_list())
            params.save([{"path": "params/Lap.yml", "name": "kLapEnd1Mm", "value": "520"}])
            result = params.preset_apply("zz_test_preset")
            self.assertEqual(result["skipped"], [])
            self.assertIn("params/Lap.yml", result["saved"])
            self.assertIn("value: 555.0", lap.read_text(encoding="utf-8"))
        finally:
            lap.write_text(before, encoding="utf-8")
            if rel:
                (params.ROOT / rel).unlink(missing_ok=True)
            gen.generate()

    def test_refuses_empty_name(self):
        with self.assertRaises(params.ParamError):
            params.preset_path("  /  ")


if __name__ == "__main__":
    unittest.main(verbosity=0)
