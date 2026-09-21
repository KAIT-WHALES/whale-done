#!/usr/bin/env python3
"""パラメータ調整GUI。

params/*.yml にある「実機で合わせる値」をブラウザで編集して書き戻す。
値の正本は yml で、C++ のヘッダは make build / make test / make sim が作り直す
（tools/params/gen.py）。ファームは何も変わらない（保存したら make build → make upload）。

    make params               # これで起動する（python3 が無ければ Docker の中で起動する）
    python3 tools/params/params.py [--port 8765] [--no-browser]

yml の書き方は params/README.md にある。型は int / double / bool。
value の代わりに expr を書いた値（kA * 2 など）は表示だけして編集させない。
読み書きは PyYAML（Docker イメージに入っている）。ほかは Python の標準ライブラリだけ。

画面の「走行シミュレーション」は tools/sim/ を呼び、実機のコードをPCで走らせた軌跡を
コースの上に描く。値がどの区間で使われているかは tools/params/links.py がソースから調べる。

「プリセット」は、そのときの値ひとそろいを params/presets/<名前>.yml に写したもの。
試走会ごとに保存しておけば、あとから丸ごと戻せる。
"""

import argparse
import datetime
import json
import re
import secrets
import subprocess
import sys
import threading
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "tools" / "sim"))
import gen  # noqa: E402  PyYAML が無ければ、ここで入れ方を出して止まる
import links  # noqa: E402
import sim  # noqa: E402
import yaml  # noqa: E402

INT_LITERAL = re.compile(r"[+-]?\d+")
DOUBLE_LITERAL = re.compile(r"[+-]?(\d+\.\d*|\.\d+|\d+)([eE][+-]?\d+)?")
# yml の中の「name: kFoo」「value: 40.0」。桁だけ変えて書き戻すために行で見る。
YML_NAME = re.compile(r"^(?P<indent>\s*)(?:-\s+)?name\s*:\s*(?P<name>\S.*?)\s*(?:#.*)?$")
YML_VALUE = re.compile(r"^(?P<head>\s*value\s*:\s*)(?P<value>\S.*?)(?P<tail>\s*(?:#.*)?)$")
SAFE_NAME = re.compile(r"[^\w-]+", re.UNICODE)


class ParamError(ValueError):
    pass


# ---------------------------------------------------------------- 読み取り --


def plan_order():
    """app.cpp で組み立てている順（周回→デリバリー→…）。台本の並び順に使う。"""
    try:
        app = (ROOT / "app.cpp").read_text(encoding="utf-8")
    except OSError:
        return []
    return re.findall(r"^\s*kait::make(\w+)Plan\(plan\)", app, re.MULTILINE)


def section_of(source_rel):
    if source_rel.startswith("src/Plans/"):
        return "plan"
    return "sim" if source_rel.startswith("tools/") else "core"


def ordered_docs(overrides=None):
    """params/*.yml を画面に出す順（台本 → 全体に効く値 → シミュレータ）で返す。"""
    order = {name: i for i, name in enumerate(plan_order())}
    docs = gen.load_docs(overrides)

    def key(doc):
        source = Path(doc["file"])
        section = section_of(doc["file"])
        if section == "plan":
            return (0, order.get(source.stem, len(order)), doc["path"])
        return (1 if section == "core" else 2, 0, doc["path"])

    return sorted(docs, key=key)


def committed_text(rel):
    """HEAD に入っている中身。git が使えなければ None（比較を出さないだけ）。"""
    try:
        out = subprocess.run(
            ["git", "-c", "safe.directory=*", "show", f"HEAD:{rel}"],
            cwd=ROOT, capture_output=True, check=True,
        )
        return out.stdout.decode("utf-8")
    except (OSError, subprocess.CalledProcessError, UnicodeDecodeError):
        return None


def yml_name(fragment):
    """yml に書いた値の名前（"kFoo" でも kFoo でもよい）を取り出す。"""
    try:
        return yaml.safe_load(fragment)
    except yaml.YAMLError:
        return None


def value_lines(text):
    """{値の名前: yml の行番号}。画面に「Lap.yml:24」と出すのに使う。"""
    out = {}
    name = None
    for lineno, line in enumerate(text.splitlines(), 1):
        m = YML_NAME.match(line)
        if m:
            name = yml_name(m.group("name"))
            out[name] = lineno
    return out


def to_items(doc, lines):
    """yml の groups を、画面に出す並び（コメント行と値が書いた順に混ざったもの）にする。"""
    groups = []
    for group in doc["groups"]:
        items = []
        for param in group["params"]:
            for line in (param.get("note") or "").rstrip("\n").split("\n"):
                if line or param.get("note"):
                    items.append({"kind": "text", "text": line})
            items.append({
                "kind": "param",
                "name": param["name"],
                "type": param["type"],
                "value": gen.cpp_value(param),
                "editable": "value" in param,
                "comment": (param.get("comment") or "").strip(),
                "line": lines.get(param["name"], 0),
            })
        for line in (group.get("note_after") or "").rstrip("\n").split("\n"):
            if line or group.get("note_after"):
                items.append({"kind": "text", "text": line})
        if items:
            groups.append(items)
    return groups


def cpp_sources():
    """値がどの区間で使われているかを調べるために読む、実機のソース。"""
    out = {}
    for path in (ROOT / "src").rglob("*"):
        if path.suffix in (".cpp", ".hpp") and "Device" not in path.relative_to(ROOT).parts:
            out[path.relative_to(ROOT).as_posix()] = path.read_text(encoding="utf-8")
    world = ROOT / "tools" / "sim" / "World.cpp"
    if world.exists():
        out[world.relative_to(ROOT).as_posix()] = world.read_text(encoding="utf-8")
    return out


def load_model(overrides=None):
    """画面に出す中身。overrides = {相対パス: 中身} なら、yml の代わりにそれを読む。"""
    overrides = overrides or {}
    files = []
    for doc in ordered_docs(overrides):
        text = overrides.get(doc["path"]) or (ROOT / doc["path"]).read_text(encoding="utf-8")
        groups = to_items(doc, value_lines(text))
        if not groups:
            continue
        head = committed_text(doc["path"])
        head_params = {}
        if head is not None:
            try:
                head_params = gen.params_of(gen.load_doc(ROOT / doc["path"], head))
            except gen.GenError:
                head = None  # 前の形のままなら比較を出さない
        for items in groups:
            for item in items:
                if item["kind"] != "param":
                    continue
                before = head_params.get(item["name"])
                item["committed"] = gen.cpp_value(before) if before else None
        files.append({
            "path": doc["path"],
            "source": doc["file"],
            "title": doc["title"],
            "section": section_of(doc["file"]),
            "tracked": head is not None,  # False なら「コミット時の値」を出さない
            "groups": groups,
        })

    # 値がどの区間で使われているか（台本の区間の一覧も返す。画面の地図に描くのに使う）
    sources = cpp_sources()
    yml_of = {f["source"]: f["path"] for f in files}
    names = {}
    for f in files:
        names.setdefault(f["source"], []).extend(
            i["name"] for g in f["groups"] for i in g if i["kind"] == "param")
    found = links.find_links(sources, names)
    for f in files:
        for g in f["groups"]:
            for item in g:
                if item["kind"] == "param":
                    item["uses"] = found["params"].get((f["source"], item["name"]), [])
    for step in found["steps"]:
        for use in step["params"]:
            use["plan"] = section_of(use["path"]) == "plan"  # 画面で台本の値だけを並べるのに使う
            use["path"] = yml_of.get(use["path"], use["path"])
    return {"files": files, "steps": found["steps"], "presets": preset_list()}


# ---------------------------------------------------------------- 書き戻し --


def normalize(type_, raw):
    """入力を yml に書ける形にそろえる。書けない入力は ParamError。"""
    s = str(raw).strip()
    if type_ == "bool":
        if s in ("true", "false"):
            return s
        raise ParamError("true か false を入れてください")
    if type_ == "int":
        if INT_LITERAL.fullmatch(s):
            return str(int(s))
        raise ParamError("整数を入れてください")
    if DOUBLE_LITERAL.fullmatch(s):
        # 40 と書かれたら 40.0 にする。小数点が無いと YAML は数と見なさない
        # （1e-6 は文字列になってしまうので 1.0e-06 の形にそろえる）。
        text = repr(float(s))
        if "." in text:
            return text
        return text.replace("e", ".0e") if "e" in text else text + ".0"
    raise ParamError("数を入れてください")


def set_values(text, changes, types):
    """changes = {名前: 新しい値} を yml の value: へ書き戻した中身を返す。

    行を1つだけ差し替えるので、yml に書いたコメントや並びはそのまま残る。
    """
    lines = text.splitlines(keepends=True)
    remaining = dict(changes)
    name = None
    for index, raw in enumerate(lines):
        body = raw.rstrip("\r\n")
        m = YML_NAME.match(body)
        if m:
            name = yml_name(m.group("name"))
            continue
        if name not in remaining:
            continue
        m = YML_VALUE.match(body)
        if not m:
            continue
        value = normalize(types[name], remaining.pop(name))
        lines[index] = m.group("head") + value + m.group("tail") + raw[len(body):]
    if remaining:
        raise ParamError(
            "書き戻せませんでした（value のない値か、yml が書き換わった？）: "
            + ", ".join(sorted(remaining)))
    return "".join(lines)


def apply_changes(changes):
    """changes = [{"path", "name", "value"}] を当てた yml の中身 {相対パス: 中身} を返す（書かない）。"""
    docs = {doc["path"]: doc for doc in gen.load_docs()}
    by_file = {}
    for c in changes:
        path = c.get("path")
        if path not in docs:
            raise ParamError(f"{path} は編集できるファイルではありません")
        param = gen.params_of(docs[path]).get(c["name"])
        if param is None:
            raise ParamError(f"{path}: {c['name']} が見つかりません")
        if "value" not in param:
            raise ParamError(f"{path}: {c['name']} は式（expr）なので、ここでは書き換えられません")
        by_file.setdefault(path, {})[c["name"]] = c["value"]

    outputs = {}
    for rel, file_changes in by_file.items():
        with open(ROOT / rel, encoding="utf-8", newline="") as f:
            text = f.read()
        types = {name: gen.params_of(docs[rel])[name]["type"] for name in file_changes}
        try:
            outputs[rel] = set_values(text, file_changes, types)
        except ParamError as e:
            raise ParamError(f"{rel}: {e}") from None
        check_written(rel, outputs[rel], file_changes, types)
    return outputs


def check_written(rel, text, changes, types):
    """書き戻した中身を読み直して、狙った値になっているか確かめる。

    value: の行が二重にあるような yml だと、書く行（先頭）と読む値（末尾）がずれる。
    気づかないまま実機へ持っていかないよう、保存の前にここで止める。
    """
    try:
        after = gen.params_of(gen.load_doc(ROOT / rel, text))
    except gen.GenError as e:
        raise ParamError(f"{rel}: 書き戻すと読めなくなります（{e}）") from None
    for name in changes:
        got = after[name].get("value")
        want = normalize(types[name], changes[name])
        ok = (got is (want == "true")) if types[name] == "bool" else (
            isinstance(got, (int, float)) and not isinstance(got, bool)
            and float(got) == float(want))
        if not ok:
            raise ParamError(
                f"{rel}: {name} を書き戻せませんでした（value: の行が二重にある？）")


def write_files(outputs):
    """{相対パス: 中身} を書く。中身が同じファイルは触らない。"""
    written = []
    for rel, text in outputs.items():
        with open(ROOT / rel, encoding="utf-8", newline="") as f:
            if f.read() == text:
                continue
        # 置き換えではなく上書きする（Docker から書いてもファイルの持ち主が変わらない）
        with open(ROOT / rel, "w", encoding="utf-8", newline="") as f:
            f.write(text)
        written.append(rel)
    gen.generate()  # C++ のヘッダも作り直しておく（make build を待たなくてよい）
    return sorted(written)


def save(changes):
    """changes = [{"path", "name", "value"}]。全部確かめてから書く（途中で失敗したら何も書かない）。"""
    return write_files(apply_changes(changes))


# ---------------------------------------------------------------- プリセット --


def preset_path(name):
    safe = SAFE_NAME.sub("_", str(name).strip()).strip("_")
    if not safe:
        raise ParamError("プリセットの名前を入れてください")
    return gen.PRESETS_DIR / f"{safe}.yml"


def preset_list():
    """params/presets/*.yml の一覧（名前と覚え書き）。"""
    out = []
    for path in gen.preset_files():
        try:
            preset = gen.load_preset(path)
        except gen.GenError as e:
            out.append({"name": path.stem, "note": f"（読めません: {e}）", "broken": True})
            continue
        out.append({"name": preset["name"], "note": preset["note"].strip(), "broken": False})
    return out


def preset_save(name, note="", changes=None):
    """いまの値ひとそろいを params/presets/<名前>.yml に写す（保存前の変更も込み）。"""
    overrides = apply_changes(changes or [])
    values = {}
    for doc in ordered_docs(overrides):
        pairs = {p["name"]: p["value"] for p in gen.params_of(doc).values() if "value" in p}
        if pairs:
            values[Path(doc["path"]).stem] = pairs
    path = preset_path(name)
    path.parent.mkdir(parents=True, exist_ok=True)
    head = (f"# {path.stem} の値ひとそろい（{datetime.date.today().isoformat()} に make params から保存）。\n"
            "# 「読み込み」で params/*.yml へ書き戻せる。使い方は params/README.md。\n")
    body = gen.dump_yaml({"note": note.strip(), "values": values})
    path.write_text(head + body, encoding="utf-8")
    return path.relative_to(ROOT).as_posix()


def preset_apply(name):
    """プリセットの値を params/*.yml へ書き戻す。いまは無い値は飛ばして名前を返す。"""
    path = preset_path(name)
    if not path.exists():
        raise ParamError(f"{path.name} がありません")
    try:
        preset = gen.load_preset(path)
    except gen.GenError as e:
        raise ParamError(str(e)) from None
    known = {Path(doc["path"]).stem: (doc["path"], gen.params_of(doc)) for doc in gen.load_docs()}
    changes, skipped = [], []
    for stem, pairs in preset["values"].items():
        rel, by_name = known.get(stem, (None, {}))
        for param_name, value in pairs.items():
            param = by_name.get(param_name)
            if param is None or "value" not in param:
                skipped.append(f"{stem}.{param_name}")
                continue
            changes.append({"path": rel, "name": param_name,
                            "value": gen.cpp_value({**param, "value": value})})
    saved = write_files(apply_changes(changes))
    return {"saved": saved, "skipped": sorted(skipped)}


# ---------------------------------------------------------------- シミュレーション --

SIM_LOCK = threading.Lock()  # ビルド先（build/sim/）は1つなので、同時に走らせない


def sim_options():
    return {
        "plans": sim.app_plans(),
        "presets": {k: v["label"] for k, v in sim.PRESETS.items()},
        "firstPlanStart": sim.FIRST_PLAN_START,
        "bottles": {"L": sim.default_bottles("L"), "R": sim.default_bottles("R")},
        "rallyGates": sim.rally_gates(),  # {"L": [...], "R": [...]}。地図にゲートを描くのに使う
    }


def sim_run(body):
    """保存前の値（changes）も反映して走らせる。yml から C++ のヘッダを作って渡す。"""
    overrides = gen.outputs(apply_changes(body.get("changes", [])))
    with SIM_LOCK:
        result = sim.run(course=body.get("course", "L"), start=body.get("start") or None,
                         bottles=body.get("bottles"), max_sec=float(body.get("maxSec", 180)),
                         overrides=overrides, plans=body.get("plans"))
    result["steps"] = sim.steps_of(result)
    return result


# ---------------------------------------------------------------- サーバ --


class Handler(BaseHTTPRequestHandler):
    token = ""

    def log_message(self, fmt, *args):
        pass  # アクセスログは出さない（端末が埋まるため）

    def send_json(self, status, body):
        data = json.dumps(body, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def send_bytes(self, data, content_type):
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            html = (HERE / "index.html").read_text(encoding="utf-8").replace("__TOKEN__", self.token)
            self.send_bytes(html.encode("utf-8"), "text/html; charset=utf-8")
        elif self.path == "/sim.js":
            self.send_bytes((HERE / "sim.js").read_bytes(), "text/javascript; charset=utf-8")
        elif self.path == "/course.png":
            self.send_bytes((ROOT / "tools/sim/course/course.png").read_bytes(), "image/png")
        elif self.path == "/api/params":
            self.send_json(HTTPStatus.OK, load_model())
        elif self.path == "/api/sim/options":
            self.send_json(HTTPStatus.OK, sim_options())
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def do_POST(self):
        if self.path not in ("/api/save", "/api/sim/run", "/api/preset/save", "/api/preset/apply"):
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        # 他のサイトからファイルを書き換えたりビルドさせたりできないよう、このページに埋めた合言葉を確かめる
        if self.headers.get("X-Params-Token") != self.token:
            self.send_json(HTTPStatus.FORBIDDEN, {"error": "ページを開き直してください"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length).decode("utf-8"))
            if self.path == "/api/sim/run":
                self.send_json(HTTPStatus.OK, sim_run(body))
                return
            if self.path == "/api/preset/save":
                rel = preset_save(body.get("name", ""), body.get("note", ""), body.get("changes", []))
                print("プリセット保存: " + rel, flush=True)
                self.send_json(HTTPStatus.OK, {"preset": rel, "model": load_model()})
                return
            if self.path == "/api/preset/apply":
                result = preset_apply(body.get("name", ""))
                print("プリセット読み込み: " + ", ".join(result["saved"]), flush=True)
                self.send_json(HTTPStatus.OK, {**result, "model": load_model()})
                return
            saved = save(body.get("changes", []))
        except (ParamError, gen.GenError, ValueError, KeyError, OSError, sim.SimError) as e:
            self.send_json(HTTPStatus.BAD_REQUEST, {"error": str(e)})
            return
        print("保存: " + ", ".join(saved), flush=True)
        self.send_json(HTTPStatus.OK, {"saved": saved, "model": load_model()})


def main():
    parser = argparse.ArgumentParser(description="params/*.yml の「実機で合わせる値」をブラウザで編集する")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true", help="ブラウザを自動で開かない")
    args = parser.parse_args()

    try:
        gen.generate()
    except gen.GenError as e:
        sys.exit(f"params/*.yml が読めません: {e}")

    Handler.token = secrets.token_hex(16)
    try:
        server = ThreadingHTTPServer((args.host, args.port), Handler)
    except OSError as e:
        sys.exit(f"ポート {args.port} を使えません（{e}）。PARAMS_PORT=8766 make params のように変えてください")

    url = f"http://localhost:{args.port}/"
    print(f"パラメータ調整: {url} をブラウザで開いてください（終了は Ctrl+C）", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    main()
