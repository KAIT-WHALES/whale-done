#!/usr/bin/env python3
"""ETラリーのゲート配置GUI。

`route.py` の経路計算を、ブラウザの地図の上でゲートを置いて動かす。計算そのものは
`route.py` をそのまま呼ぶので、CLIと同じ経路が出る（このファイルは画面と書き戻しだけ）。

    make rally                # これで起動する（python3 が無ければ Docker の中で起動する）
    python3 tools/rallyroute/gui.py [--port 8766] [--no-browser]

画面でできること:

  * 5×5の格子を押して、ゲートを赤→青→黄の順に置く
  * コース・周回数・ランアウト距離・安全余裕・開始位置を変える
  * 経路と通過順を地図の上で見る
  * `tools/rallyroute/gates.json` と `src/Plans/Rally.cpp` へ書き戻す
    （Rally.cpp は `kGates` の3行と `kOptimizedRoute` の配列だけ）

ゲートの格子番号は Rally.cpp と同じく **Lコースの配置** で入力する。Rコースを選んだ
ときは鏡像にした経路を画面に出すだけで、書き戻す配列はLコースのままにする。

使うのは Python の標準ライブラリだけ。
"""

import argparse
import json
import math
import re
import secrets
import sys
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import route  # noqa: E402

RALLY_CPP = ROOT / "src" / "Plans" / "Rally.cpp"
GATES_JSON = HERE / "gates.json"
COURSE_GEOMETRY_JSON = HERE / "course_geometry.json"

GATE_NAMES = ("赤", "青", "黄")
# 規約で決まっている向き（doc/rally.md）。違っていても計算はするが、画面で注意を出す。
GATE_ORIENTATION = ("横", "縦", "横")

def course_point(point_mm, course):
    """コース内座標（左下原点・Y上向き）を画像の実座標へ直す。
    画像はページ全体（高さ PAGE_HEIGHT_MM）なので、マット高さで引くと10mmずれる。"""
    x, y = point_mm
    if course == "R":
        x += route.FIELD_WIDTH_MM
    return [x, route.PAGE_HEIGHT_MM - y]


def line_spots(path, per_path=50):
    """パスの等間隔サンプルを開始・終了位置の候補にする。接線方位つき。
    座標はページ座標（Y上向き）。方位はheadingDegと同じ規約（+X=-90度・下=+180度）で求める。"""
    points = path.get("points") or []
    if len(points) < 2:
        return []
    step = max(1, len(points) // per_path)
    spots = []
    for i in range(0, len(points), step):
        x, y = points[i]
        before = points[max(0, i - 1)]
        after = points[min(len(points) - 1, i + 1)]
        dx, dy = after[0] - before[0], after[1] - before[1]
        if abs(dx) + abs(dy) <= 1e-9:
            continue
        spots.append({
            "x": x, "y": y,
            "label": f"{path.get('name', '?')} {len(spots) + 1}",
            "kind": "line",
            "heading_deg": round(math.degrees(math.atan2(-dx, dy)), 1),
            "side": path.get("side", "both"),
        })
    return spots


def marker_spots(features):
    """色の変わる点（団子マーカー・DZ・青ラインの中心）を候補にする。方位は持たない。"""
    spots = []
    for item in features:
        label = str(item.get("label", ""))
        side = item.get("side", "both")
        if side not in ("left", "right"):
            continue
        is_dango = item.get("w") == 40.0 and item.get("h") == 40.0 and "円" in label
        is_dz = label.endswith("四角 100×100")
        is_blue = label.startswith("青ライン")
        if not (is_dango or is_dz or is_blue) or "cx" not in item or "cy" not in item:
            continue
        spots.append({
            "x": float(item["cx"]), "y": float(item["cy"]),
            "label": label, "kind": "marker", "heading_deg": None, "side": side,
        })
    return spots

DEFAULT_CONFIG = {
    "course": "L",
    "laps": 1,
    "run_out_mm": 125,
    "gate_clearance_mm": 25,
    "robot_radius_mm": route.ROBOT_RADIUS_MM,
    "start": {"point_mm": list(route.RALLY_START_MM), "heading_deg": 0},
    "finish": {"point_mm": list(route.RALLY_FINISH_MM), "heading_deg": -90},
    "gates": [
        {"name": "赤", "legs": [[2, 5], [3, 5]]},
        {"name": "青", "legs": [[5, 3], [5, 4]]},
        {"name": "黄", "legs": [[1, 2], [2, 2]]},
    ],
}

# Rally.cpp の書き戻し先。行ごと作り直さず、数字の部分だけ差し替える。
GATES_START = re.compile(r"^\s*constexpr\s+Gate\s+kGates\[3\]\s*=\s*\{\s*$")
ROUTE_START = re.compile(r"^\s*constexpr\s+Point\s+kOptimizedRoute\[\]\s*=\s*\{\s*$")
ARRAY_END = re.compile(r"^\s*\}\s*;\s*$")
GATE_ENTRY = re.compile(
    r"^(?P<head>[^{}]*\{)\s*(?P<x1>-?\d+)\s*,\s*(?P<y1>-?\d+)\s*,\s*"
    r"(?P<x2>-?\d+)\s*,\s*(?P<y2>-?\d+)\s*(?P<tail>\}.*)$"
)
ORIENTATION_IN_COMMENT = re.compile(r"(?<=[（(])[横縦](?=[）)])")

# route.py のエラーは英語なので、画面に出すぶんだけ日本語にする。
MESSAGES = {
    "start is inside a forbidden gate; move the start point outside the gate clearance":
        "開始位置がゲートの安全余裕の中にあります。開始位置をずらすか、安全余裕を小さくしてください",
    "goal is inside a forbidden gate; increase run_out_mm or reduce gate clearance":
        "ゲートの入口が別のゲートの安全余裕の中にあります。ランアウト距離か安全余裕を小さくしてください",
    "no collision-free path exists": "他のゲートを避けて通れる経路がありません",
    "start or goal is outside the field bounds": "開始位置か入口が走行領域（2730×3630mm）の外です",
}


class GuiError(ValueError):
    pass


def load_course_geometry():
    """コース全体の背景描画データをGUIへ渡す。"""
    data = json.loads(COURSE_GEOMETRY_JSON.read_text(encoding="utf-8"))
    page = data.get("page") or {}
    grouped = {}
    for item in data.get("draw") or []:
        if not item.get("d"):
            continue
        key = (item.get("fill"), item.get("stroke"), item.get("w", 0), item.get("eo", False))
        grouped.setdefault(key, []).append(item["d"])
    # ゲートポジション（5×5の薄灰円 Ø22.5）。片側25個。
    # 灰色の25mm角は「マスの中心に印刷された二次元コード」で、ゲートポジションではない
    # （ベーシックは二次元コードを使わない。doc/rally.md）ので拾わない。
    markers = [
        {"x": float(item["cx"]), "y": float(item["cy"]),
         "d": float(item.get("w", 22.5)),
         "label": item.get("label", "ゲートポジション"), "side": item.get("side", "both")}
        for item in data.get("features") or []
        if item.get("kind") == "circle" and item.get("edge") == "灰"
        and item.get("w") == 22.5 and item.get("h") == 22.5
        and "cx" in item and "cy" in item
    ]
    return {
        "width": float(page.get("width", 2730)),
        "height": float(page.get("height", 1820)),
        "scale_note": data.get("scale_note", ""),
        "markers": markers,
        # コース全体図に座標を重ねるための座標系。原点は各コースの左下。
        "gridOrigin": {"L": [0.0, 0.0], "R": [2730.0, 0.0]},
        # 開始・終了位置の候補。線上の点（接線方位つき）と色の変わる点。ページ座標（Y上向き）。
        "spots": (
            [spot for path in (data.get("paths") or []) for spot in line_spots(path)]
            + marker_spots(data.get("features") or [])
        ),
        "draw": [
            {"d": " ".join(paths), "fill": fill, "stroke": stroke, "w": width, "eo": even_odd}
            for (fill, stroke, width, even_odd), paths in grouped.items()
        ],
    }


def friendly(message):
    if message in MESSAGES:
        return MESSAGES[message]
    if message.endswith("no valid side/route combination"):
        name = message.split(":")[0]
        return f"{name}ゲート: 他のゲートを避けて通れる向きがありません。安全余裕を小さくしてください"
    return message


# ---------------------------------------------------------------- 設定の確かめ --


def number(value):
    """整数で書ける値は整数にする（gates.json の差分を小さく保つため）。"""
    return int(value) if float(value).is_integer() else float(value)


def as_float(value, label):
    try:
        return float(value)
    except (TypeError, ValueError):
        raise GuiError(f"{label}: 数を入れてください") from None


def check_legs(index, legs):
    """隣り合う2つのゲートポジションか確かめる。"""
    name = GATE_NAMES[index] if index < len(GATE_NAMES) else f"{index + 1}番目"
    if len(legs) != 2:
        raise GuiError(f"{name}ゲート: 位置を2つ選んでください")
    for x, y in legs:
        if not (1 <= x <= 5 and 1 <= y <= 5):
            raise GuiError(f"{name}ゲート: 格子番号は1〜5です")
    (x1, y1), (x2, y2) = legs
    if (abs(x1 - x2), abs(y1 - y2)) not in ((0, 1), (1, 0)):
        raise GuiError(f"{name}ゲート: 隣り合う2つのゲートポジションを選んでください")


def orientation_of(legs):
    """y が同じなら横ゲート（縦にくぐる）、x が同じなら縦ゲート。"""
    return "横" if legs[0][1] == legs[1][1] else "縦"


def normalize_config(raw):
    """画面から来た設定を確かめ、gates.json と同じ形にそろえる。"""
    if not isinstance(raw, dict):
        raise GuiError("設定の形が違います")
    course = str(raw.get("course", "L")).upper()
    if course not in ("L", "R"):
        raise GuiError("コースはLかRで選んでください")

    laps = as_float(raw.get("laps", 1), "周回数")
    if not laps.is_integer() or not 1 <= laps <= 9:
        raise GuiError("周回数は1〜9の整数です")
    run_out = as_float(raw.get("run_out_mm", 125), "ランアウト距離")
    if not 0 < run_out <= 500:
        raise GuiError("ランアウト距離は0より大きく500mm以下です")
    clearance = as_float(raw.get("gate_clearance_mm", 25), "安全余裕")
    if not 0 <= clearance <= 250:
        raise GuiError("安全余裕は0〜250mmです")
    robot_radius = as_float(raw.get("robot_radius_mm", route.ROBOT_RADIUS_MM), "機体半径")
    if not 0 <= robot_radius <= 500:
        raise GuiError("機体半径は0〜500mmです")

    start = raw.get("start") or {}
    point = start.get("point_mm") or DEFAULT_CONFIG["start"]["point_mm"]
    if len(point) != 2:
        raise GuiError("開始位置はXとYの2つです")
    start_x = as_float(point[0], "開始位置X")
    start_y = as_float(point[1], "開始位置Y")
    if not 0 <= start_x <= route.FIELD_WIDTH_MM or not 0 <= start_y <= route.FIELD_HEIGHT_MM:
        raise GuiError(f"開始位置は0〜{route.FIELD_WIDTH_MM:g}mm × 0〜{route.FIELD_HEIGHT_MM:g}mm の中です")
    heading = as_float(start.get("heading_deg", 0), "開始方位")

    finish = raw.get("finish")
    if finish is None:
        finish_config = None
    else:
        finish_config = finish
    if finish_config is None:
        finish_x = finish_y = finish_heading = None
    else:
        finish_point = finish_config.get("point_mm")
        if not isinstance(finish_point, (list, tuple)) or len(finish_point) != 2:
            raise GuiError("終了位置はXとYの2つです")
        finish_x = as_float(finish_point[0], "終了位置X")
        finish_y = as_float(finish_point[1], "終了位置Y")
        if not 0 <= finish_x <= route.FIELD_WIDTH_MM or not 0 <= finish_y <= route.FIELD_HEIGHT_MM:
            raise GuiError(f"終了位置は0〜{route.FIELD_WIDTH_MM:g}mm × 0〜{route.FIELD_HEIGHT_MM:g}mm の中です")
        finish_heading = as_float(finish_config.get("heading_deg", 0), "終了方位")

    raw_gates = raw.get("gates")
    if not isinstance(raw_gates, list) or len(raw_gates) != 3:
        raise GuiError("ゲートは赤・青・黄の3つです")
    gates = []
    for index, gate in enumerate(raw_gates):
        legs = gate.get("legs") if isinstance(gate, dict) else None
        if not isinstance(legs, list):
            raise GuiError(f"{GATE_NAMES[index]}ゲート: 位置がありません")
        try:
            legs = [[int(p[0]), int(p[1])] for p in legs]
        except (TypeError, ValueError, IndexError):
            raise GuiError(f"{GATE_NAMES[index]}ゲート: 格子番号は整数です") from None
        check_legs(index, legs)
        bias = as_float(gate.get("bias_mm", 0), f"{GATE_NAMES[index]}ゲートのずらし量")
        gates.append({"name": GATE_NAMES[index], "legs": legs, "bias_mm": bias})

    return {
        "course": course,
        "laps": int(laps),
        "run_out_mm": number(run_out),
        "gate_clearance_mm": number(clearance),
        "robot_radius_mm": number(robot_radius),
        # point_mm は選択中コースの左下原点。L/Rで同じコース内座標を使う。
        "start": {"point_mm": [number(start_x), number(start_y)], "heading_deg": number(heading)},
        "finish": None if finish_config is None else {
            "point_mm": [number(finish_x), number(finish_y)], "heading_deg": number(finish_heading)
        },
        "gates": gates,
    }


def warnings_of(config):
    """走れなくはないが、当日の配置としては怪しいところ。"""
    out = []
    for index, gate in enumerate(config["gates"]):
        actual = orientation_of(gate["legs"])
        if actual != GATE_ORIENTATION[index]:
            out.append(f"{GATE_NAMES[index]}ゲートは規約では{GATE_ORIENTATION[index]}向きですが、"
                       f"{actual}向きに置かれています")
    seen = {}
    for index, gate in enumerate(config["gates"]):
        for leg in gate["legs"]:
            key = tuple(leg)
            if key in seen and seen[key] != index:
                out.append(f"G{key[0]}-{key[1]} を{GATE_NAMES[seen[key]]}と{GATE_NAMES[index]}が"
                           f"共有しています。実際の配置か確かめてください")
            seen[key] = index
    return out


# ---------------------------------------------------------------- 経路の計算 --


def build_gates(config, course):
    left = course == "L"
    return [route.Gate(gate["name"],
                       route.grid_point(gate["legs"][0][0], gate["legs"][0][1], left),
                       route.grid_point(gate["legs"][1][0], gate["legs"][1][1], left),
                       float(gate.get("bias_mm", 0.0)))
            for gate in config["gates"]]


def optimize(config, course):
    data = dict(config, course=course)
    try:
        return route.run_optimizer(data, build_gates(config, course))
    except ValueError as error:
        raise GuiError(friendly(str(error))) from None


def compute(config):
    """画面に出すもの一式。C++の配列はいつもLコースで作る（Rally.cpp がそう書く決まり）。"""
    rows, summary = optimize(config, config["course"])
    cpp_rows = rows if config["course"] == "L" else optimize(config, "L")[0]
    return {
        "segments": rows,
        "summary": summary,
        "cpp": route.format_cpp_route(cpp_rows),
        "warnings": warnings_of(config),
    }


# ---------------------------------------------------------------- 書き戻し --


def line_ending(line):
    return line[len(line.rstrip("\r\n")):]


def find_block(lines, start_re, what):
    """`... = {` の行と、対応する `};` の行の番号を返す。"""
    for i, line in enumerate(lines):
        if start_re.match(line.rstrip("\r\n")):
            for j in range(i + 1, len(lines)):
                if ARRAY_END.match(lines[j].rstrip("\r\n")):
                    return i, j
            raise GuiError(f"{what} の終わり（}};）が見つかりません")
    raise GuiError(f"{what} が {RALLY_CPP.name} に見つかりません")


def read_gates(text):
    """Rally.cpp の kGates を [{"name", "legs", "line"}] で読む。"""
    lines = text.splitlines(keepends=True)
    start, end = find_block(lines, GATES_START, "kGates")
    gates = []
    for i in range(start + 1, end):
        m = GATE_ENTRY.match(lines[i].rstrip("\r\n"))
        if m is None:
            continue
        index = len(gates)
        gates.append({
            "name": GATE_NAMES[index] if index < len(GATE_NAMES) else f"{index + 1}番目",
            "legs": [[int(m["x1"]), int(m["y1"])], [int(m["x2"]), int(m["y2"])]],
            "line": i + 1,
        })
    if len(gates) != 3:
        raise GuiError(f"kGates から3つのゲートを読めませんでした（{RALLY_CPP.name} が書き換わった？）")
    return gates


def set_gates(text, gates):
    """kGates の数字だけを差し替えた中身を返す（コメントも行の並びもそのまま）。"""
    current = read_gates(text)
    lines = text.splitlines(keepends=True)
    for index, (old, new) in enumerate(zip(current, gates)):
        check_legs(index, new["legs"])
        i = old["line"] - 1
        body = lines[i].rstrip("\r\n")
        m = GATE_ENTRY.match(body)
        # 行末コメントの「(横)」「(縦)」も、置き直した向きに合わせる
        head = ORIENTATION_IN_COMMENT.sub(orientation_of(new["legs"]), m.group("head"))
        (x1, y1), (x2, y2) = new["legs"]
        lines[i] = f"{head}{x1}, {y1}, {x2}, {y2}{m.group('tail')}{line_ending(lines[i])}"
    return "".join(lines)


def set_route(text, points):
    """kOptimizedRoute の中身を差し替えた中身を返す（配列の行だけ作り直す）。"""
    lines = text.splitlines(keepends=True)
    start, end = find_block(lines, ROUTE_START, "kOptimizedRoute")
    ending = line_ending(lines[start]) or "\n"
    indent = "  "
    if end > start + 1:
        indent = re.match(r"^\s*", lines[start + 1]).group(0) or indent
    body = [f"{indent}{{{x:.1f}, {y:.1f}}},{ending}" for x, y in points]
    return "".join(lines[:start + 1] + body + lines[end:])


def dump_config(config):
    """gates.json を元の書き方（座標は1行にまとめる）で書く。差分を読める大きさに保つため、
    json.dumps(indent=2) の「1つの数で1行」にはしない。"""
    gates = ",\n".join(
        '    {{"name": {}, "legs": [[{}, {}], [{}, {}]], "bias_mm": {}}}'.format(
            json.dumps(gate["name"], ensure_ascii=False),
            gate["legs"][0][0], gate["legs"][0][1], gate["legs"][1][0], gate["legs"][1][1],
            json.dumps(number(gate.get("bias_mm", 0))))
        for gate in config["gates"])
    start = config["start"]
    # finish が無いときはキーごと書かない（今の gates.json と差分が出ないように）
    finish = config.get("finish")
    finish_block = ""
    if finish is not None:
        finish_block = (
            '  "finish": {\n'
            f'    "point_mm": [{json.dumps(finish["point_mm"][0])}, {json.dumps(finish["point_mm"][1])}],\n'
            f'    "heading_deg": {json.dumps(finish["heading_deg"])}\n'
            "  },\n"
        )
    return (
        "{\n"
        f'  "course": {json.dumps(config["course"])},\n'
        f'  "laps": {json.dumps(config["laps"])},\n'
        f'  "run_out_mm": {json.dumps(config["run_out_mm"])},\n'
        f'  "gate_clearance_mm": {json.dumps(config["gate_clearance_mm"])},\n'
        f'  "robot_radius_mm": {json.dumps(config["robot_radius_mm"])},\n'
        '  "start": {\n'
        f'    "point_mm": [{json.dumps(start["point_mm"][0])}, {json.dumps(start["point_mm"][1])}],\n'
        f'    "heading_deg": {json.dumps(start["heading_deg"])}\n'
        "  },\n"
        f"{finish_block}"
        '  "gates": [\n'
        f"{gates}\n"
        "  ]\n"
        "}\n"
    )


def read_source():
    with open(RALLY_CPP, encoding="utf-8", newline="") as f:
        return f.read()


def load_config():
    """gates.json。読めなければ既定値（画面は開ける）。"""
    try:
        return normalize_config(json.loads(GATES_JSON.read_text(encoding="utf-8")))
    except (OSError, ValueError):
        return dict(DEFAULT_CONFIG)


def load_state():
    config = load_config()
    state = {"config": config, "rallyCpp": "src/Plans/Rally.cpp", "gatesJson": "tools/rallyroute/gates.json"}
    try:
        state["sourceGates"] = [{"name": g["name"], "legs": g["legs"]} for g in read_gates(read_source())]
    except (OSError, GuiError) as error:
        state["sourceGates"] = None
        state["sourceError"] = str(error)
    try:
        state["result"] = compute(config)
    except GuiError as error:
        state["error"] = str(error)
    return state


def save(config, targets):
    """gates.json / Rally.cpp へ書く。確かめてから書くので、途中で失敗したら何も書かない。"""
    targets = [t for t in targets if t in ("json", "cpp")]
    if not targets:
        raise GuiError("保存先が選ばれていません")
    compute(config)  # 経路が出ない設定は保存しない
    points = [row["to_mm"] for row in optimize(config, "L")[0]]

    updated = None
    if "cpp" in targets:
        text = read_source()
        updated = set_route(set_gates(text, config["gates"]), points)

    saved = []
    if "json" in targets:
        GATES_JSON.write_text(dump_config(config), encoding="utf-8")
        saved.append("tools/rallyroute/gates.json")
    if updated is not None:
        # 置き換えではなく上書きする（Docker から書いてもファイルの持ち主が変わらない）
        with open(RALLY_CPP, "w", encoding="utf-8", newline="") as f:
            f.write(updated)
        saved.append("src/Plans/Rally.cpp")
    return saved


# ---------------------------------------------------------------- サーバ --


class Handler(BaseHTTPRequestHandler):
    token = ""

    def log_message(self, fmt, *args):
        pass  # アクセスログは出さない（端末が埋まるため）

    def send_nocache(self):
        # 画面のJSを直してもブラウザが古い写しを使い続けると、座標の式が食い違う。
        # 古い写しで開き直させないよう、キャッシュさせない。
        self.send_header("Cache-Control", "no-store")

    def send_json(self, status, body):
        data = json.dumps(body, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_nocache()
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            html = (HERE / "index.html").read_text(encoding="utf-8").replace("__TOKEN__", self.token)
            data = html.encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_nocache()
            self.end_headers()
            self.wfile.write(data)
        elif self.path == "/api/state":
            self.send_json(HTTPStatus.OK, load_state())
        elif self.path == "/api/course":
            self.send_json(HTTPStatus.OK, load_course_geometry())
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def do_POST(self):
        if self.path not in ("/api/route", "/api/save"):
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        # 他のサイトからファイルを書き換えられないよう、このページに埋めた合言葉を確かめる
        if self.headers.get("X-Rally-Token") != self.token:
            self.send_json(HTTPStatus.FORBIDDEN, {"error": "ページを開き直してください"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length).decode("utf-8"))
            config = normalize_config(body.get("config"))
            if self.path == "/api/route":
                self.send_json(HTTPStatus.OK, {"config": config, "result": compute(config)})
                return
            saved = save(config, body.get("targets") or [])
        except (GuiError, ValueError, KeyError, OSError) as error:
            self.send_json(HTTPStatus.BAD_REQUEST, {"error": str(error)})
            return
        print("保存: " + ", ".join(saved), flush=True)
        self.send_json(HTTPStatus.OK, {"saved": saved, **load_state()})


def main():
    parser = argparse.ArgumentParser(description="ETラリーのゲート配置をブラウザで決める")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--no-browser", action="store_true", help="ブラウザを自動で開かない")
    args = parser.parse_args()

    Handler.token = secrets.token_hex(16)
    try:
        server = ThreadingHTTPServer((args.host, args.port), Handler)
    except OSError as error:
        sys.exit(f"ポート {args.port} を使えません（{error}）。RALLY_PORT=8767 make rally のように変えてください")

    url = f"http://localhost:{args.port}/"
    print(f"ゲート配置: {url} をブラウザで開いてください（終了は Ctrl+C）", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    main()
