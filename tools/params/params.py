#!/usr/bin/env python3
"""パラメータ調整GUI。

src/ の各ファイルにある「══ 実機で合わせる値 ══」ブロックを読み取り、ブラウザで編集して
constexpr の値だけを書き戻す。ファームは何も変わらない（書き戻したら make build → make upload）。

    make params               # これで起動する（python3 が無ければ Docker の中で起動する）
    python3 tools/params/params.py [--port 8765] [--no-browser]

GUIに出るのは、ブロックの中に次の形で書いた値だけ。

    // ══ 実機で合わせる値 ══════
    // 説明（上に書いたコメントはそのまま画面に出る）
    constexpr int kName = 40;  // 行末のコメントも出る
    // ═════════════════════════

型は int / double / bool。値が式（kA * 2 など）の行は表示だけして編集させない。
使うのは Python の標準ライブラリだけ。

画面の「走行シミュレーション」は tools/sim/ を呼び、実機のコードをPCで走らせた軌跡を
コースの上に描く。値がどの区間で使われているかは tools/params/links.py がソースから調べる。
"""

import argparse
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

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "tools" / "sim"))
import links  # noqa: E402
import sim  # noqa: E402

SIM_WORLD = ROOT / "tools" / "sim" / "World.cpp"  # シミュレータの走行体の寸法など（画面では別の欄に出す）

BLOCK_START = re.compile(r"^\s*//\s*══\s*実機で合わせる値\s*═+\s*$")
BLOCK_END = re.compile(r"^\s*//\s*═+\s*$")
CONST = re.compile(
    r"^(?P<head>\s*constexpr\s+(?P<type>int|double|bool)\s+(?P<name>\w+)\s*=\s*)"
    r"(?P<value>[^;]*?)(?P<tail>\s*;(?P<rest>.*))$"
)
COMMENT = re.compile(r"^\s*//\s?(?P<text>.*)$")

INT_LITERAL = re.compile(r"[+-]?\d+")
DOUBLE_LITERAL = re.compile(r"[+-]?(\d+\.\d*|\.\d+|\d+)([eE][+-]?\d+)?")


class ParamError(ValueError):
    pass


# ---------------------------------------------------------------- 読み取り --


def is_literal(type_, value):
    if type_ == "int":
        return INT_LITERAL.fullmatch(value) is not None
    if type_ == "double":
        return DOUBLE_LITERAL.fullmatch(value) is not None
    return value in ("true", "false")


def parse(text):
    """ブロックを読み、グループ（空行で区切ったまとまり）の並びを返す。

    グループは項目の並びで、項目はコメント行 {"kind": "text"} か値 {"kind": "param"}。
    画面ではファイルに書いてある順のまま並べるので、説明と値の位置関係が崩れない。
    """
    groups = []
    current = None
    inside = False
    for lineno, line in enumerate(text.splitlines()):
        if not inside:
            inside = BLOCK_START.match(line) is not None
            current = None
            continue
        if BLOCK_END.match(line):
            inside = False
            current = None
            continue
        if not line.strip():
            current = None
            continue
        if current is None:
            current = []
            groups.append(current)

        m = CONST.match(line)
        if m:
            value = m.group("value").strip()
            comment = COMMENT.match(m.group("rest"))
            current.append({
                "kind": "param",
                "name": m.group("name"),
                "type": m.group("type"),
                "value": value,
                "editable": is_literal(m.group("type"), value),
                "comment": comment.group("text").strip() if comment else "",
                "line": lineno + 1,
            })
            continue
        m = COMMENT.match(line)
        current.append({"kind": "text", "text": m.group("text").rstrip() if m else line.strip()})
    return [g for g in groups if g]


def params_of(groups):
    return {item["name"]: item for g in groups for item in g if item["kind"] == "param"}


def title_of(text, path):
    """ファイル先頭のコメント1行目の「。」までを見出しにする（長ければ括弧の前まで）。
    先頭がコメントでなければファイル名。"""
    first = text.splitlines()[0] if text else ""
    m = COMMENT.match(first)
    if not m or not m.group("text").strip():
        return path.name
    title = m.group("text").strip().split("。")[0]
    if len(title) > 16:
        title = re.split(r"[（(]", title)[0]
    return title or path.name


def plan_order():
    """app.cpp で組み立てている順（周回→デリバリー→…）。台本の並び順に使う。"""
    try:
        app = (ROOT / "app.cpp").read_text(encoding="utf-8")
    except OSError:
        return []
    return re.findall(r"^\s*kait::make(\w+)Plan\(plan\)", app, re.MULTILINE)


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


def source_files():
    order = {name: i for i, name in enumerate(plan_order())}

    def key(path):
        rel = path.relative_to(ROOT)
        if rel.parts[:2] == ("src", "Plans"):
            return (0, order.get(path.stem, len(order)), path.name)
        if path == SIM_WORLD:
            return (2, 0, path.name)
        return (1, 0, path.name)

    files = [
        p for p in (ROOT / "src").rglob("*")
        if p.suffix in (".cpp", ".hpp") and "Device" not in p.relative_to(ROOT).parts
    ]
    if SIM_WORLD.exists():
        files.append(SIM_WORLD)
    return sorted(files, key=key)


def section_of(rel):
    if rel.startswith("src/Plans/"):
        return "plan"
    return "sim" if rel.startswith("tools/sim/") else "core"


def load_model(overrides=None):
    """画面に出す中身。overrides = {相対パス: 中身} なら、ファイルの代わりにそれを読む。"""
    overrides = overrides or {}
    files = []
    sources = {}
    for path in source_files():
        rel = path.relative_to(ROOT).as_posix()
        text = overrides.get(rel) or path.read_text(encoding="utf-8")
        sources[rel] = text
        groups = parse(text)
        if not groups:
            continue
        head = committed_text(rel)
        head_params = params_of(parse(head)) if head is not None else {}
        for g in groups:
            for item in g:
                if item["kind"] == "param":
                    committed = head_params.get(item["name"])
                    item["committed"] = committed["value"] if committed else None
        files.append({
            "path": rel,
            "title": title_of(text, path),
            "section": section_of(rel),
            "tracked": head is not None,  # False なら「コミット時の値」を出さない
            "groups": groups,
        })

    # 値がどの区間で使われているか（台本の区間の一覧も返す。画面の地図に描くのに使う）
    names = {f["path"]: [i["name"] for g in f["groups"] for i in g if i["kind"] == "param"] for f in files}
    found = links.find_links(sources, names)
    for f in files:
        for g in f["groups"]:
            for item in g:
                if item["kind"] == "param":
                    item["uses"] = found["params"].get((f["path"], item["name"]), [])
    return {"files": files, "steps": found["steps"]}


# ---------------------------------------------------------------- 書き戻し --


def normalize(type_, raw):
    """入力を C++ の定数として書ける形にそろえる。書けない入力は ParamError。"""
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
        s = s.lstrip("+")
        # 40 と書かれたら 40.0 にする（int と見分けがつき、既存の書き方にもそろう）
        return f"{s}.0" if INT_LITERAL.fullmatch(s) else s
    raise ParamError("数を入れてください")


def set_values(text, changes):
    """changes = {名前: 新しい値} をブロックの中の constexpr へ書き戻した中身を返す。"""
    params = params_of(parse(text))
    # 改行コードはファイルのものを保つ（Windows で CRLF になっていても崩さない）
    lines = text.splitlines(keepends=True)
    for name, raw in changes.items():
        item = params.get(name)
        if item is None:
            raise ParamError(f"{name} がブロックの中に見つかりません（ファイルが書き換わった？）")
        if not item["editable"]:
            raise ParamError(f"{name} は式なので、ここでは書き換えられません")
        value = normalize(item["type"], raw)
        index = item["line"] - 1
        body = lines[index].rstrip("\r\n")
        ending = lines[index][len(body):]
        m = CONST.match(body)
        lines[index] = m.group("head") + value + m.group("tail") + ending
    return "".join(lines)


def apply_changes(changes):
    """changes = [{"path", "name", "value"}] を当てた中身 {相対パス: 中身} を返す（書かない）。"""
    known = {str(p.relative_to(ROOT).as_posix()) for p in source_files()}
    by_file = {}
    for c in changes:
        if c.get("path") not in known:
            raise ParamError(f"{c.get('path')} は編集できるファイルではありません")
        by_file.setdefault(c["path"], {})[c["name"]] = c["value"]

    outputs = {}
    for rel, file_changes in by_file.items():
        with open(ROOT / rel, encoding="utf-8", newline="") as f:
            text = f.read()
        try:
            outputs[rel] = set_values(text, file_changes)
        except ParamError as e:
            raise ParamError(f"{rel}: {e}") from None
    return outputs


def save(changes):
    """changes = [{"path", "name", "value"}]。全部確かめてから書く（途中で失敗したら何も書かない）。"""
    outputs = apply_changes(changes)
    for rel, text in outputs.items():
        # 置き換えではなく上書きする（Docker から書いてもファイルの持ち主が変わらない）
        with open(ROOT / rel, "w", encoding="utf-8", newline="") as f:
            f.write(text)
    return sorted(outputs)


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
    """保存前の値（changes）も反映して走らせる。"""
    overrides = apply_changes(body.get("changes", []))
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
        if self.path not in ("/api/save", "/api/sim/run"):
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
            saved = save(body.get("changes", []))
        except (ParamError, ValueError, KeyError, sim.SimError) as e:
            self.send_json(HTTPStatus.BAD_REQUEST, {"error": str(e)})
            return
        print("保存: " + ", ".join(saved), flush=True)
        self.send_json(HTTPStatus.OK, {"saved": saved, "model": load_model()})


def main():
    parser = argparse.ArgumentParser(description="src の「実機で合わせる値」をブラウザで編集する")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true", help="ブラウザを自動で開かない")
    args = parser.parse_args()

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
