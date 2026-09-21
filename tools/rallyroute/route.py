#!/usr/bin/env python3
"""ET Rally route optimizer.

With no arguments, the three ordered gates are entered at the terminal. A JSON
file can also be supplied for repeatable runs. Other gates are treated as
forbidden rectangles and a visibility graph finds the shortest collision-free
approach to each gate before crossing the selected gate.
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path

EPS = 1e-7
INF = float("inf")
# コースXY座標はmm。左下を(0,0)、X右向き、Y上向きとする。
# 格子番号は規約どおり左上起点だが、計算後の点はこのコース座標へ展開する。
# course_geometry.jsonは1/2縮尺。
FIELD_WIDTH_MM = 2730.0
# 緑マットの高さ。マット下端＝ページ下端＝コース座標のY=0なので、そのままYの上限になる。
FIELD_HEIGHT_MM = 3630.0
# course_geometry.json のページ高さ(1820)×2。マット上端より10mm高い。
# 画像・PDFのページ座標へ直すときはこちらを使う（FIELD_HEIGHT_MM を使うと10mmずれる）。
PAGE_HEIGHT_MM = 3640.0
GRID_PITCH_MM = 250.0
ROBOT_RADIUS_MM = 70.0
# 格子G1-1のコース内座標（左下原点・Y上向き）。格子専用の原点ではなく、
# ゲートをコース座標へ展開するための測定値。
# course_geometry.json の「薄灰円 Ø22.5」＝ゲートポジションの実測で、L側の左上が
# (528.57, 747.39)。コース座標はページ下端原点なので、そのまま2倍して (1057.1, 1494.8)。
COURSE_GRID_ORIGIN_MM = {"L": (1057.1, 1494.8), "R": (1057.1, 1494.8)}
# ラリーの開始位置（デリバリーの終わり）。ラリー場の右ラインの「青エリアの前の青線」の上で、
# スタート側（+y）を向いている。src/Plans/Rally.cpp の kStartPointL と同じ値にすること。
RALLY_START_MM = (2237.3, 1051.8)
# ラリーの終了位置。ここから左（Rコースは右）へ向き直って黒線に復帰する（台本の「4.離脱」）ので、
# 相撲の右ライン(x=907.9)の手前に置く。カラーセンサは機体中心より70mm前にあるので、
# 線からはそれ以上離す（近すぎると、向き直った時点でセンサが線を越えていて黒を見つけられない）。
# 逆に離しすぎると置けない：ゲートを避ける矩形は格子の1列目-余裕=1031mmまで来るので、
# xは 907.9+70+α 〜 1031 の間しか無い。ここが狭いぶん、周回で積もった誤差がそのまま効く
# （試走会でオドメトリ誤差を測って、足りなければ doc/calibration.md の補正を入れる）。
# yは団子マーカー（青1369.8・赤1119.8・黄869.8・緑619.8、
# 直径80mm）に重ならない青と赤の中間にする。マーカーの上で線に乗ると黒を見つけられず、
# 線を跨いで走り抜けてしまう。xは格子の1列目(1057.1)より左なので、どの配置でもゲートに掛からない。
RALLY_FINISH_MM = (1020.0, 1244.8)
# ラリー場を囲む黒線（course_geometry.json のパスを実測）。値は黒線の中心で、線幅は実寸20mm。
# Lコースの値で、Rコースはxを鏡像にする（rally_field()）。経路はこの矩形の中に収める。
#   xmin  907.9  ET相撲の右ライン(L2)
#   xmax 2237.3  コース右端側のライン(L3)。ラリーの開始位置はこの線の上なので、境界に含める
#   ymin  250.0  ラリー場の下端の黒線(L3)
#   ymax 1617.3  L2の上端。ここから上は黒線が無く、ボトルデリバリー側へ開いている
RALLY_FIELD_MM = (907.9, 250.0, 2237.3, 1617.3)


@dataclass(frozen=True)
class Point:
    x: float
    y: float


@dataclass(frozen=True)
class Gate:
    name: str
    first: Point
    second: Point

    @property
    def center(self) -> Point:
        return Point((self.first.x + self.second.x) / 2, (self.first.y + self.second.y) / 2)

    @property
    def axis(self) -> Point:
        # A horizontal gate is crossed in the y direction, and vice versa.
        if abs(self.first.y - self.second.y) <= EPS:
            return Point(0, 1)
        if abs(self.first.x - self.second.x) <= EPS:
            return Point(1, 0)
        raise ValueError(f"{self.name}: gate legs must be horizontal or vertical")

    @property
    def length(self) -> float:
        return distance(self.first, self.second)


@dataclass(frozen=True)
class Rect:
    xmin: float
    ymin: float
    xmax: float
    ymax: float

    def corners(self) -> tuple[Point, ...]:
        return (
            Point(self.xmin, self.ymin),
            Point(self.xmin, self.ymax),
            Point(self.xmax, self.ymin),
            Point(self.xmax, self.ymax),
        )


@dataclass
class Leg:
    gate_index: int
    lap: int
    side: int
    entry: Point
    exit: Point
    approach: list[Point]
    approach_distance: float


def distance(a: Point, b: Point) -> float:
    return math.hypot(b.x - a.x, b.y - a.y)


def heading(a: Point, b: Point) -> float:
    # Yは上向き、headingDegは左まわりが正。+X（右）=-90度、+Y（上）=0度。
    # RallyRoute.hppと同じ式にする（Y反転しても同じ物理的向きは同じ値になる）。
    return math.degrees(math.atan2(a.x - b.x, b.y - a.y))


def signed_turn(previous: float, current: float) -> float:
    turn = (current - previous + 180.0) % 360.0 - 180.0
    return 180.0 if abs(turn + 180.0) <= EPS else turn


def mirror_for(course: str, x: float) -> float:
    """Lコースで書いた座標を、選んだコースの座標へ直す。Rコースはxが鏡像になる。"""
    return x if course == "L" else FIELD_WIDTH_MM - x


def rally_field(course: str) -> Rect:
    """ラリー場（黒線に挟まれた領域）。Rコースはxを鏡像にする。"""
    xmin, ymin, xmax, ymax = RALLY_FIELD_MM
    if course != "L":
        xmin, xmax = FIELD_WIDTH_MM - xmax, FIELD_WIDTH_MM - xmin
    return Rect(xmin, ymin, xmax, ymax)


def grid_point(gx: float, gy: float, left_course: bool) -> Point:
    # GX-Yをコース左下原点の実座標へ展開する。
    course = "L" if left_course else "R"
    ox, oy = COURSE_GRID_ORIGIN_MM[course]
    x = ox + (gx - 1.0) * GRID_PITCH_MM
    if course == "R":
        x = FIELD_WIDTH_MM - x
    return Point(x,
                 oy - (gy - 1.0) * GRID_PITCH_MM)


def read_config(path: Path) -> tuple[dict, list[Gate]]:
    data = json.loads(path.read_text(encoding="utf-8"))
    left_course = str(data.get("course", "L")).upper() == "L"
    gates = []
    raw_gates = data.get("gates")
    if not isinstance(raw_gates, list) or not raw_gates:
        raise ValueError("gates must be a non-empty array")
    for index, raw in enumerate(raw_gates, 1):
        legs = raw.get("legs")
        if not isinstance(legs, list) or len(legs) != 2:
            raise ValueError(f"gate {index}: legs must contain two GX-Y positions")
        points = [grid_point(float(p[0]), float(p[1]), left_course) for p in legs]
        gates.append(Gate(str(raw.get("name", f"gate-{index}")), points[0], points[1]))
    if len(gates) != 3:
        raise ValueError("ET Rally requires exactly three gates")
    return data, gates


def parse_grid_position(text: str, maximum: float = 5.0) -> tuple[float, float]:
    match = re.fullmatch(r"\s*G?\s*(\d+(?:\.\d+)?)\s*[-, ]\s*(\d+(?:\.\d+)?)\s*", text, re.IGNORECASE)
    if match is None:
        raise ValueError("座標は G2-5 / 2 5 / 2,5 の形式で入力してください")
    x, y = float(match.group(1)), float(match.group(2))
    if not 1.0 <= x <= maximum or not 1.0 <= y <= maximum:
        raise ValueError(f"格子座標は1〜{maximum:g}の範囲で入力してください")
    return x, y


def prompt_value(label: str, default: float, integer: bool = False) -> float:
    while True:
        print(f"{label} [{default:g}]: ", end="", file=sys.stderr, flush=True)
        text = input().strip()
        if not text:
            return int(default) if integer else default
        try:
            value = float(text)
            return int(value) if integer else value
        except ValueError:
            print("数値を入力してください")


def prompt_grid(label: str, default: str, maximum: float = 5.0) -> tuple[float, float]:
    while True:
        print(f"{label} [{default}]: ", end="", file=sys.stderr, flush=True)
        text = input().strip()
        try:
            return parse_grid_position(text or default, maximum)
        except ValueError as error:
            print(error)


def interactive_config() -> tuple[dict, list[Gate]]:
    print("ETラリー経路計算。座標はGX-Y、またはX Yで入力してください。", file=sys.stderr)
    print("コース L/R [L]: ", end="", file=sys.stderr, flush=True)
    course = input().strip().upper() or "L"
    if course not in ("L", "R"):
        raise ValueError("コースはLまたはRで入力してください")
    laps = int(prompt_value("周回数", 1, integer=True))
    run_out = prompt_value("ゲート中心から柱までの距離(mm、柱間は2倍)", 125)
    clearance = prompt_value("他ゲートを避ける安全余裕(mm)", 25)
    start_x = prompt_value("開始位置X(mm、L基準)", RALLY_START_MM[0])
    start_y = prompt_value("開始位置Y(mm、上向き)", RALLY_START_MM[1])
    start_heading = prompt_value("開始時の方位(上=0度)", 0)
    finish_x = prompt_value("終了位置X(mm、L基準)", RALLY_FINISH_MM[0])
    finish_y = prompt_value("終了位置Y(mm、上向き)", RALLY_FINISH_MM[1])
    finish_heading = prompt_value("終了時の方位(度)", -90)

    names = ("赤", "青", "黄")
    gates = []
    left_course = course == "L"
    for name in names:
        first = prompt_grid(f"{name}ゲート 1点目", "2 5")
        second = prompt_grid(f"{name}ゲート 2点目", "3 5")
        gates.append(Gate(name, grid_point(*first, left_course), grid_point(*second, left_course)))
    data = {
        "course": course,
        "laps": laps,
        "run_out_mm": run_out,
        "gate_clearance_mm": clearance,
        # point_mmは選択中コースの左下原点座標。
        "start": {"point_mm": [start_x, start_y], "heading_deg": start_heading},
        "finish": {"point_mm": [finish_x, finish_y], "heading_deg": finish_heading},
    }
    return data, gates


def gate_rect(gate: Gate, clearance: float) -> Rect:
    # 対象外ゲートは、柱と測位誤差を含む矩形として通過禁止にする。
    return Rect(
        min(gate.first.x, gate.second.x) - clearance,
        min(gate.first.y, gate.second.y) - clearance,
        max(gate.first.x, gate.second.x) + clearance,
        max(gate.first.y, gate.second.y) + clearance,
    )


def point_inside(rect: Rect, p: Point) -> bool:
    return rect.xmin + EPS < p.x < rect.xmax - EPS and rect.ymin + EPS < p.y < rect.ymax - EPS


def point_in_bounds(rect: Rect, p: Point) -> bool:
    return rect.xmin - EPS <= p.x <= rect.xmax + EPS and rect.ymin - EPS <= p.y <= rect.ymax + EPS


def segment_clear(a: Point, b: Point, obstacles: list[Rect]) -> bool:
    """Return true when the open segment does not enter any obstacle interior."""
    for rect in obstacles:
        if point_inside(rect, a) or point_inside(rect, b):
            return False
        dx = b.x - a.x
        dy = b.y - a.y
        t0, t1 = 0.0, 1.0
        misses = False
        for origin, delta, low, high in (
            (a.x, dx, rect.xmin, rect.xmax),
            (a.y, dy, rect.ymin, rect.ymax),
        ):
            if abs(delta) <= EPS:
                # この軸には動かない線分。矩形の帯の外に居るなら、もう一方の軸を見るまでもなく
                # 交わらない。帯の中に居るだけでは何も決まらないので、もう一方の軸へ進む。
                if not low + EPS < origin < high - EPS:
                    misses = True
                    break
                continue
            enter = (low - origin) / delta
            leave = (high - origin) / delta
            if enter > leave:
                enter, leave = leave, enter
            t0 = max(t0, enter)
            t1 = min(t1, leave)
            if t0 > t1 + EPS:
                misses = True
                break
        if misses:
            continue
        # Touching a corner or an edge is allowed; entering the interior is not.
        if t1 - t0 > EPS:
            midpoint = Point(a.x + dx * (t0 + t1) / 2, a.y + dy * (t0 + t1) / 2)
            if point_inside(rect, midpoint):
                return False
    return True


def shortest_path(start: Point, goal: Point, obstacles: list[Rect], bounds: Rect) -> tuple[float, list[Point]]:
    if not point_in_bounds(bounds, start) or not point_in_bounds(bounds, goal):
        raise ValueError("start or goal is outside the field bounds")
    if any(point_inside(rect, start) for rect in obstacles):
        raise ValueError("start is inside a forbidden gate; move the start point outside the gate clearance")
    if any(point_inside(rect, goal) for rect in obstacles):
        raise ValueError("goal is inside a forbidden gate; increase run_out_mm or reduce gate clearance")
    # 始点・終点と障害物の角を結ぶ可視グラフを作り、Dijkstra法で最短経路を探す。
    nodes = [start, goal]
    for rect in obstacles:
        nodes.extend(rect.corners())
    # The field boundary is also a usable detour route.
    nodes.extend(bounds.corners())

    graph: list[list[tuple[int, float]]] = [[] for _ in nodes]
    for i in range(len(nodes)):
        for j in range(i + 1, len(nodes)):
            if not segment_clear(nodes[i], nodes[j], obstacles):
                continue
            cost = distance(nodes[i], nodes[j])
            graph[i].append((j, cost))
            graph[j].append((i, cost))

    costs = [INF] * len(nodes)
    previous = [-1] * len(nodes)
    costs[0] = 0.0
    queue = [(0.0, 0)]
    while queue:
        cost, current = heapq.heappop(queue)
        if cost > costs[current] + EPS:
            continue
        if current == 1:
            break
        for neighbor, edge_cost in graph[current]:
            candidate = cost + edge_cost
            if candidate + EPS < costs[neighbor]:
                costs[neighbor] = candidate
                previous[neighbor] = current
                heapq.heappush(queue, (candidate, neighbor))
    if not math.isfinite(costs[1]):
        raise ValueError("no collision-free path exists")
    path_indices = []
    current = 1
    while current >= 0:
        path_indices.append(current)
        current = previous[current]
    path_indices.reverse()
    return costs[1], [nodes[i] for i in path_indices]


def run_optimizer(data: dict, gates: list[Gate]) -> tuple[list[dict], dict]:
    laps = int(data.get("laps", 1))
    run_out = float(data.get("run_out_mm", 125.0))
    clearance = float(data.get("gate_clearance_mm", 25.0))
    robot_radius = float(data.get("robot_radius_mm", ROBOT_RADIUS_MM))
    if laps < 1 or run_out <= 0 or clearance < 0 or robot_radius < 0:
        raise ValueError("laps must be positive; distances and robot radius must not be negative")

    course = str(data.get("course", "L")).upper()
    bounds = rally_field(course)
    # 機体中心がゲート柱に接触しないよう、機体半径ぶん障害物を広げる。
    obstacles = [gate_rect(gate, clearance + robot_radius) for gate in gates]
    start_raw = data.get("start", {"point_mm": list(RALLY_START_MM), "heading_deg": 0})
    if "point_mm" in start_raw:
        # 座標はゲートの格子番号と同じくLコースで書く（gates.json / Rally.cpp の決まり）。
        start = Point(mirror_for(course, float(start_raw["point_mm"][0])),
                      float(start_raw["point_mm"][1]))
        if not point_in_bounds(bounds, start):
            raise ValueError("start is outside the field bounds")
    else:
        start = grid_point(float(start_raw["grid"][0]), float(start_raw["grid"][1]), course == "L")
    initial_heading = float(start_raw.get("heading_deg", 0.0))
    finish_raw = data.get("finish")
    finish = None
    finish_heading = None
    if finish_raw is not None:
        finish_point = finish_raw.get("point_mm")
        if not isinstance(finish_point, (list, tuple)) or len(finish_point) != 2:
            raise ValueError("finish.point_mm must contain X and Y")
        finish = Point(mirror_for(course, float(finish_point[0])), float(finish_point[1]))
        finish_heading = float(finish_raw.get("heading_deg", 0.0))
        if not point_in_bounds(bounds, finish):
            raise ValueError("finish is outside the field bounds")

    # State is (current point, current heading, total distance, legs).
    states = [(start, initial_heading, 0.0, [])]
    for lap in range(1, laps + 1):
        for gate_index, gate in enumerate(gates):
            axis = gate.axis
            center = gate.center
            candidates = []
            # ゲート中心からrun_out_mm離れた2側を入口候補にする。
            # 候補間の距離はゲートの柱間で、現在は125*2=250mm。
            for side in (1, -1):
                entry = Point(center.x + axis.x * run_out * side, center.y + axis.y * run_out * side)
                exit = Point(center.x - axis.x * run_out * side, center.y - axis.y * run_out * side)
                entry = Point(min(bounds.xmax, max(bounds.xmin, entry.x)), min(bounds.ymax, max(bounds.ymin, entry.y)))
                exit = Point(min(bounds.xmax, max(bounds.xmin, exit.x)), min(bounds.ymax, max(bounds.ymin, exit.y)))
                candidates.append((side, entry, exit))

            next_states = []
            for current, current_heading, total, legs in states:
                for side, entry, exit in candidates:
                    approach_distance, approach = shortest_path(current, entry, obstacles, bounds)
                    pass_distance = distance(entry, exit)
                    if not segment_clear(entry, exit, obstacles[:gate_index] + obstacles[gate_index + 1:]):
                        continue
                    next_states.append((
                        exit,
                        heading(entry, exit),
                        total + approach_distance + pass_distance,
                        legs + [Leg(gate_index, lap, side, entry, exit, approach, approach_distance)],
                    ))
            if not next_states:
                raise ValueError(f"{gate.name}: no valid side/route combination")
            # Keep only the best state for each exit point. There are only two sides,
            # but this also makes repeated-lap inputs deterministic.
            best_by_point = {}
            for state in next_states:
                key = (round(state[0].x, 6), round(state[0].y, 6))
                if key not in best_by_point or state[2] < best_by_point[key][2]:
                    best_by_point[key] = state
            states = list(best_by_point.values())

    best = min(states, key=lambda state: state[2])
    rows = make_rows(start, initial_heading, best[3])
    finish_distance = 0.0
    if finish is not None:
        # 通過後もゴールへ戻る線分がゲート外周に接触し得るため、
        # 終了位置への経路でも全ゲートを機体半径込みで避ける。
        finish_distance, finish_path = shortest_path(best[0], finish, obstacles, bounds)
        rows.extend(make_point_rows(best[0], heading(best[0], finish_path[0]) if len(finish_path) > 1 else best[1],
                        finish_path, best[3][-1].lap if best[3] else laps, 0,
                        len(rows), sum(row["distance_mm"] for row in rows)))
        if finish_heading is not None:
            rows.append({
                "segment": len(rows) + 1,
                "lap": laps,
                "gate": 0,
                "phase": "finish_turn",
                "from_mm": [round(finish.x, 3), round(finish.y, 3)],
                "to_mm": [round(finish.x, 3), round(finish.y, 3)],
                "distance_mm": 0.0,
                "heading_deg": round(finish_heading, 3),
                "turn_deg": round(signed_turn(rows[-1]["heading_deg"] if rows else initial_heading, finish_heading), 3),
                "cumulative_distance_mm": round(sum(row["distance_mm"] for row in rows), 3),
                "cumulative_turn_abs_deg": round(sum(abs(row["turn_deg"]) for row in rows), 3),
            })
    summary = {
        "laps": laps,
        "distance_mm": best[2] + finish_distance,
        "turn_abs_deg": sum(abs(row["turn_deg"]) for row in rows),
        "turn_net_deg": sum(row["turn_deg"] for row in rows),
        "segments": len(rows),
        "finish_distance_mm": finish_distance,
        "finish_point_mm": [finish.x, finish.y] if finish is not None else None,
        "finish_heading_deg": finish_heading,
    }
    return rows, summary


def make_point_rows(start: Point, initial_heading: float, points: list[Point], lap: int, gate: int,
                    segment_start: int = 0, distance_start: float = 0.0) -> list[dict]:
    """最終地点への可視グラフ経路を通常の区間行へ変換する。"""
    rows = []
    previous = start
    previous_heading = initial_heading
    total = distance_start
    for target in points[1:]:
        segment_distance = distance(previous, target)
        if segment_distance <= EPS:
            continue
        current_heading = heading(previous, target)
        total += segment_distance
        rows.append({
            "segment": segment_start + len(rows) + 1, "lap": lap, "gate": gate, "phase": "finish_approach",
            "from_mm": [round(previous.x, 3), round(previous.y, 3)],
            "to_mm": [round(target.x, 3), round(target.y, 3)],
            "distance_mm": round(segment_distance, 3), "heading_deg": round(current_heading, 3),
            "turn_deg": round(signed_turn(previous_heading, current_heading), 3),
            "cumulative_distance_mm": round(total, 3),
            "cumulative_turn_abs_deg": round(sum(abs(r["turn_deg"]) for r in rows) + abs(signed_turn(previous_heading, current_heading)), 3),
        })
        previous, previous_heading = target, current_heading
    return rows


def make_rows(start: Point, initial_heading: float, legs: list[Leg]) -> list[dict]:
    rows = []
    previous = start
    previous_heading = initial_heading
    total_distance = 0.0
    total_turn = 0.0
    number = 0
    for leg in legs:
        points = leg.approach + [leg.exit]
        # The final approach point is the entry; the exit is intentionally crossed.
        for target in points:
            if distance(previous, target) <= EPS:
                continue
            current_heading = heading(previous, target)
            segment_distance = distance(previous, target)
            turn = signed_turn(previous_heading, current_heading)
            number += 1
            total_distance += segment_distance
            total_turn += turn
            rows.append({
                "segment": number,
                "lap": leg.lap,
                "gate": leg.gate_index + 1,
                "phase": "approach" if target != leg.exit else "pass",
                "from_mm": [round(previous.x, 3), round(previous.y, 3)],
                "to_mm": [round(target.x, 3), round(target.y, 3)],
                "distance_mm": round(segment_distance, 3),
                "heading_deg": round(current_heading, 3),
                "turn_deg": round(turn, 3),
                "cumulative_distance_mm": round(total_distance, 3),
                "cumulative_turn_abs_deg": round(sum(abs(r["turn_deg"]) for r in rows) + abs(turn), 3),
            })
            previous = target
            previous_heading = current_heading
    return rows


def print_text(rows: list[dict], summary: dict) -> None:
    print("segment lap gate phase from_mm -> to_mm distance_mm heading_deg turn_deg cumulative_mm")
    for row in rows:
        print(f"{row['segment']:7d} {row['lap']:3d} {row['gate']:4d} {row['phase']:8s} "
              f"({row['from_mm'][0]:g},{row['from_mm'][1]:g}) -> "
              f"({row['to_mm'][0]:g},{row['to_mm'][1]:g}) "
              f"{row['distance_mm']:11.1f} {row['heading_deg']:11.1f} {row['turn_deg']:9.1f} "
              f"{row['cumulative_distance_mm']:13.1f}")
    print()
    print(f"total distance: {summary['distance_mm']:.1f} mm")
    print(f"absolute turning: {summary['turn_abs_deg']:.1f} deg")
    print(f"net turning: {summary['turn_net_deg']:.1f} deg")
    print(f"segments: {summary['segments']}")


def format_cpp_route(rows: list[dict]) -> str:
    """Rally.cpp へ貼り付けるC++の点の配列。GUI(gui.py)も同じ文字列を出す。"""
    lines = ["constexpr Point kOptimizedRoute[] = {"]
    for row in rows:
        x, y = row["to_mm"]
        lines.append(f"    {{{x:.1f}, {y:.1f}}},")
    lines.append("};")
    return "\n".join(lines)


def print_cpp_route(rows: list[dict]) -> None:
    """Print only the C++ point array pasted into Rally.cpp."""
    print(format_cpp_route(rows))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", nargs="?", type=Path, help="JSON設定ファイル。省略すると対話入力")
    parser.add_argument("--interactive", action="store_true", help="ターミナルから座標を入力")
    parser.add_argument("--details", action="store_true", help="距離・方位・旋回量も表示")
    parser.add_argument("--json", action="store_true", help="emit machine-readable JSON")
    args = parser.parse_args()
    try:
        if args.interactive or args.config is None:
            data, gates = interactive_config()
        else:
            data, gates = read_config(args.config)
        rows, summary = run_optimizer(data, gates)
    except (EOFError, OSError, ValueError, json.JSONDecodeError) as error:
        print(f"rallyroute: {error}", file=sys.stderr)
        return 2
    if args.json:
        print(json.dumps({"summary": summary, "segments": rows}, ensure_ascii=False, indent=2))
    elif args.details:
        print_text(rows, summary)
    else:
        print_cpp_route(rows)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
