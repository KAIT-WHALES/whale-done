#!/usr/bin/env python3
"""params/*.yml から C++ のヘッダを作り直す。

    python3 tools/params/gen.py           # 作り直す（変わっていなければ書かない）
    python3 tools/params/gen.py --check    # 作り直さず、ずれていたら終了コード1

実機は起動時にファイルを読めないので、値は constexpr のままコンパイルする。
作られたヘッダは、その値を使う C++ のファイルが include する（yml の file / header）。

    namespace {
    #include "generated/Lap.params.hpp"
    }  // namespace

ヘッダは生成物なので git には入れない（消えても make build / make test / make sim が作る）。
"""

import argparse
import sys
from pathlib import Path

try:
    import yaml
except ImportError:  # 入れ方を出して止める（traceback だけだと何をすればよいか分からない）
    raise SystemExit(
        "PyYAML が見つかりません（params/*.yml を読むのに要ります）。\n"
        "  Ubuntu/Debian: sudo apt install python3-yaml\n"
        "  それ以外:      pip install pyyaml\n"
        "  入れずに済ませるなら USE_DOCKER=1 make build（Docker の中には入っている）"
    ) from None

ROOT = Path(__file__).resolve().parents[2]

PARAMS_DIR = ROOT / "params"
PRESETS_DIR = PARAMS_DIR / "presets"

BANNER = """\
// 自動生成。ここを直しても make build / make test / make sim で上書きされる。
// 値の正本は {yml}（ブラウザで直すなら make params）。"""


class GenError(ValueError):
    pass


# ---------------------------------------------------------------- 読み取り --


def rel_of(path):
    """リポジトリからの相対パス（外にあるパスはそのまま。テストで使う）。"""
    if path.is_absolute() and path.is_relative_to(ROOT):
        return path.relative_to(ROOT).as_posix()
    return path.as_posix()


def yml_files():
    """params/*.yml（presets/ は除く）。名前順。"""
    return sorted(p for p in PARAMS_DIR.glob("*.yml"))


def infer_type(value):
    """value の YAML としての型から C++ の型を決める（bool は int を兼ねるので先に見る）。"""
    if isinstance(value, bool):
        return "bool"
    if isinstance(value, int):
        return "int"
    if isinstance(value, float):
        return "double"
    return None


def check_type(param, where):
    """value / expr と type の整合を確かめ、type が省かれていれば value から埋める。

    value があるときの type は書かなくてよい（YAML 自体が int/double/bool を区別できるため）。
    expr は値を持たないので、type は必ず書く。
    """
    if ("value" in param) == ("expr" in param):
        raise GenError(f"{where}: value か expr のどちらか一方を書いてください")
    if "expr" in param:
        type_ = param.get("type")
        if type_ not in ("int", "double", "bool"):
            raise GenError(f"{where}: expr の値は type（int / double / bool）が要ります")
        return
    value = param["value"]
    inferred = infer_type(value)
    if inferred is None:
        raise GenError(f"{where}: value は数か true/false で書いてください（{value!r}）")
    type_ = param.get("type")
    if type_ is not None and type_ != inferred:
        raise GenError(f"{where}: type（{type_}）が value の型（{inferred}）と違います。"
                        "type は省いてよい")
    param["type"] = inferred


def load_doc(path, text=None):
    """params/*.yml を1つ読む。壊れていれば GenError。"""
    rel = rel_of(path)
    try:
        doc = yaml.safe_load(text if text is not None else path.read_text(encoding="utf-8"))
    except yaml.YAMLError as e:
        raise GenError(f"{rel}: {e}") from None
    if not isinstance(doc, dict):
        raise GenError(f"{rel}: 中身が「キー: 値」になっていません")
    for key in ("file", "header"):
        if not doc.get(key):
            raise GenError(f"{rel}: {key} がありません")
        target = Path(str(doc[key]))
        if target.is_absolute() or ".." in target.parts:
            raise GenError(f"{rel}: {key} はリポジトリの中の相対パスで書いてください（{doc[key]}）")
    doc.setdefault("title", Path(doc["file"]).name)
    doc["path"] = rel
    doc["groups"] = doc.get("groups") or []
    seen = set()
    for i, group in enumerate(doc["groups"]):
        if not isinstance(group, dict):
            raise GenError(f"{rel}: groups の {i + 1} 個目が「キー: 値」になっていません")
        group["params"] = group.get("params") or []
        for param in group["params"]:
            name = param.get("name")
            if not name:
                raise GenError(f"{rel}: name のない値があります")
            if name in seen:
                raise GenError(f"{rel}: {name} が二重にあります")
            seen.add(name)
            check_type(param, f"{rel} の {name}")
    return doc


def load_docs(overrides=None):
    """params/*.yml を全部読む。overrides = {相対パス: 中身} ならファイルの代わりにそれを読む。"""
    overrides = overrides or {}
    docs = []
    for path in yml_files():
        docs.append(load_doc(path, overrides.get(rel_of(path))))
    headers = {}
    for doc in docs:
        if doc["header"] in headers:
            raise GenError(f"{doc['path']} と {headers[doc['header']]} の header が同じです")
        headers[doc["header"]] = doc["path"]
    return docs


def params_of(doc):
    """{名前: 値の定義} を、書いてある順で返す。"""
    return {p["name"]: p for g in doc["groups"] for p in g["params"]}


# ---------------------------------------------------------------- 書き出し --


def cpp_value(param):
    """C++ の定数として書ける文字列にする。"""
    if "expr" in param:
        return str(param["expr"])
    value = param["value"]
    if param["type"] == "bool":
        return "true" if value else "false"
    if param["type"] == "int":
        return str(value)
    # 40 と書かれても 40.0 にする（int と見分けがつくように）
    text = repr(float(value))
    return text if any(c in text for c in ".eE") else text + ".0"


def note_lines(note):
    """yml に書いた説明を // のコメント行にする。空なら1行も出さない。"""
    note = (note or "").rstrip("\n")
    return [f"// {line}".rstrip() for line in note.split("\n")] if note else []


def header_text(doc):
    """yml 1つぶんのヘッダの中身。空行で区切ったまとまりは yml の groups のまま。"""
    blocks = [BANNER.format(yml=doc["path"])]
    for group in doc["groups"]:
        body = []
        for param in group["params"]:
            body += note_lines(param.get("note"))
            body.append(f"constexpr {param['type']} {param['name']} = {cpp_value(param)};")
        body += note_lines(group.get("note_after"))
        if body:
            blocks.append("\n".join(body))
    return "\n\n".join(blocks).rstrip("\n") + "\n"


def outputs(overrides=None):
    """{ヘッダの相対パス: 中身}。ファイルには書かない。"""
    return {doc["header"]: header_text(doc) for doc in load_docs(overrides)}


def generate(overrides=None):
    """ヘッダを作り直す。書いたファイルの一覧を返す（中身が同じなら書かない）。"""
    written = []
    for rel, text in outputs(overrides).items():
        dest = ROOT / rel
        if dest.exists() and dest.read_text(encoding="utf-8") == text:
            continue
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(text, encoding="utf-8")
        written.append(rel)
    return sorted(written)


def stale():
    """作り直しが要るヘッダの一覧。"""
    out = []
    for rel, text in outputs().items():
        dest = ROOT / rel
        if not dest.exists() or dest.read_text(encoding="utf-8") != text:
            out.append(rel)
    return sorted(out)


# ---------------------------------------------------------------- プリセット --


class _Dumper(yaml.SafeDumper):
    """複数行の文字列を | のブロックスカラにする（note: が1行1コメントで読めるように）。"""


def _str_representer(dumper, data):
    style = "|" if "\n" in data else None
    return dumper.represent_scalar("tag:yaml.org,2002:str", data, style=style)


_Dumper.add_representer(str, _str_representer)


def dump_yaml(data):
    """プリセットの中身を yml の文字列にする。

    並びは書いた順のまま（sort_keys=False）、日本語はそのまま（allow_unicode=True）。
    """
    return yaml.dump(data, Dumper=_Dumper, allow_unicode=True, sort_keys=False,
                     default_flow_style=False)


def preset_files():
    return sorted(p for p in PRESETS_DIR.glob("*.yml")) if PRESETS_DIR.is_dir() else []


def load_preset(path):
    """プリセット（値ひとそろいを写した yml）を {yml の名前: {値の名前: 値}} にする。"""
    rel = rel_of(path)
    try:
        doc = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except yaml.YAMLError as e:
        raise GenError(f"{rel}: {e}") from None
    values = doc.get("values") if isinstance(doc, dict) else None
    if not isinstance(values, dict):
        raise GenError(f"{rel}: values がありません")
    out = {}
    for stem, pairs in values.items():
        if not isinstance(pairs, dict):
            raise GenError(f"{rel}: values の {stem} が「名前: 値」になっていません")
        out[str(stem)] = dict(pairs)
    return {"name": path.stem, "note": doc.get("note") or "", "values": out}


def main():
    parser = argparse.ArgumentParser(description="params/*.yml から C++ のヘッダを作る")
    parser.add_argument("--check", action="store_true", help="作り直さず、ずれていたら終了コード1")
    args = parser.parse_args()
    try:
        if args.check:
            bad = stale()
            if bad:
                print("作り直しが要ります: " + ", ".join(bad), file=sys.stderr)
                return 1
            return 0
        for rel in generate():
            print("生成: " + rel)
    except GenError as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
