"""探索のログを、緑エリアの障害物よけの式と突き合わせる。

競技規約5.2.1により、緑エリアには実行委員会が装飾品を不定の置き方で設置する。
団子の先端から見渡すと、それが土俵のボトルより近く出ることがある（誤検知）。

ここでやること:

1. ログの中の「障害物の手前の面」を、方位ごとの最近点として取り出す
2. その面を **式1本** に当てはめる。角度ごとの表を持たずに済み、0.1度刻みでも引ける

       d(θ) = P / cos(max(0, θ − θc)) − kSonarAheadMm

   P  … 回転中心から面までの垂線の長さ[mm]
   θc … その垂線の向き[度]。ソナーのビームには幅があるので、垂線の足が
         ビームに入っているあいだは最近点が動かず、読みが平らになる。
         max(0, …) がその平らな部分をつくる

3. 当てはめた面を、コースの寸法から引いた緑エリアの境目と比べる
   （src/Plans/SumoField.hpp の greenEdgeMm と同じ式）

使い方:

    python3 tools/greenfilter/greenfilter.py <ログ> [...]

ログは2つの形式を読む。
  * `deg,us,mm,pass`          … SumoProbe（src/Plans/SumoProbe.cpp）が吐くCSV
  * `t,distraw,refl,head,...` … spike-telemetry のCSV
"""

from __future__ import annotations

import csv
import math
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

# ── src/Plans/SumoField.hpp と同じコースの実寸 ──────────────────────────
kGreenAheadMm = 538.9   # 青マーカーから緑エリアまで（前）
kGreenSideMm = 747.6    # 右ラインから緑エリアまで（横）
kLineEndAheadMm = 200.5  # 青マーカーから右ラインの終端まで（前）
# ── src/Plans/Sumo.cpp と同じ取付寸法 ──────────────────────────────────
kColorSensorAheadMm = 70.0  # 回転中心からカラーセンサまで
kSonarAheadMm = 90.0        # 回転中心からソナーまで
# 探索地点の回転中心は、青マーカーから何mm前か
kScanCenterAheadMm = kLineEndAheadMm - kColorSensorAheadMm

NOECHO_US = 32767  # SumoProbe が「エコー無し」に使う値
MAX_MM = 1000.0    # これより遠い読みはコースの外（Sumo.cpp の kDetectMaxMm と同じ）
# 真距離を変えても出る偽距離。sumo-probe-detect の detect_log.py が持っているものと同じ。
# 面の当てはめに混ぜると、遠い側へ数十mm引っぱられる。
ATTRACTOR_MM = (145, 268, 527)
ATTRACTOR_US = (846, 847, 1562, 1563, 1564)


def green_edge_mm(bearing_deg: float) -> float:
    """その方位で、白と緑の境目までソナーが何mmと読むか。当たらない方位は -1。

    SumoField.hpp の greenEdgeMm をそのまま写したもの。
    """
    rad = math.radians(bearing_deg)
    ahead = math.cos(rad)
    side = math.sin(rad)
    best = -1.0
    if ahead > 1e-9:
        best = (kGreenAheadMm - kScanCenterAheadMm) / ahead
    if side > 1e-9:
        d = kGreenSideMm / side
        if best < 0.0 or d < best:
            best = d
    return best - kSonarAheadMm if best > 0.0 else -1.0


def surface_mm(bearing_deg: float, p_mm: float, tc_deg: float) -> float:
    """平らな面1枚を、ソナーが何mmと読むか。上の式そのもの。"""
    return p_mm / math.cos(math.radians(max(0.0, bearing_deg - tc_deg))) - kSonarAheadMm


def fit_surface(near: Dict[int, float]) -> Tuple[float, float, float, float]:
    """方位ごとの最近点に面を当てはめる。返り値は (P, θc, 平均誤差, 最大の食い違い)。

    最大の食い違いは **式が実測より遠い側** の最大値。敷居を引くときは、
    この値ぶんは手前に倒さないと障害物のエコーが漏れる。
    """
    degs = sorted(near)
    ys = [near[d] + kSonarAheadMm for d in degs]

    def solve(tc: float) -> Tuple[float, float]:
        """θc を決めれば P は最小二乗で一撃で出る（P について線形なので）。"""
        cs = [1.0 / math.cos(math.radians(max(0.0, d - tc))) for d in degs]
        denom = sum(c * c for c in cs)
        p = sum(c * y for c, y in zip(cs, ys)) / denom if denom else 0.0
        return p, sum((p * c - y) ** 2 for c, y in zip(cs, ys))

    # θc だけ総当たり。粗く1度刻み → そのまわりを0.1度刻み
    tc = min((x for x in range(-20, 41)), key=lambda t: solve(float(t))[1])
    tc = min((tc * 10 + k for k in range(-10, 11)), key=lambda t: solve(t / 10.0)[1]) / 10.0
    p, _ = solve(tc)
    err = [p / math.cos(math.radians(max(0.0, d - tc))) - y for d, y in zip(degs, ys)]
    return p, tc, sum(abs(e) for e in err) / len(err), max(err)


def read_log(path: Path, smooth_deg: int = 3) -> Dict[int, float]:
    """ログから、方位ごとの最近点[mm]を取り出す。

    smooth_deg … その角度の前後何度まで見て最近点を取るか。1度ぶんのサンプルが
                 少ないとばらつくので、窓で均す。
    """
    raw: Dict[int, float] = {}

    def put(deg: int, mm: float, us: Optional[int] = None) -> None:
        if not (0.0 < mm <= MAX_MM):
            return
        if round(mm) in ATTRACTOR_MM or (us is not None and us in ATTRACTOR_US):
            return  # 偽距離
        raw[deg] = min(raw.get(deg, MAX_MM * 2), mm)

    text = path.read_text(encoding="utf-8", errors="replace")
    if "distraw" in text.splitlines()[0] if text.splitlines() else False:
        for row in csv.DictReader(text.splitlines()):
            try:
                put(int(round(float(row["head"]))), float(row["distraw"]))
            except (TypeError, ValueError):
                continue
    else:
        for line in text.splitlines():
            if not re.match(r"^-?\d+,-?\d+,-?\d+,\d+$", line.strip()):
                continue
            deg, us, mm, _ = (int(x) for x in line.split(","))
            if us != NOECHO_US:
                put(deg, float(mm), us)

    if not raw:
        return {}
    # 方位の符号はログによって逆（探索の向き）。正側に揃える
    if sum(1 for d in raw if d < 0) > sum(1 for d in raw if d > 0):
        raw = {-d: mm for d, mm in raw.items()}
    degs = sorted(raw)
    return {d: min(raw[e] for e in degs if abs(e - d) <= smooth_deg) for d in degs}


def report(path: Path) -> None:
    near = read_log(path)
    print(f"===== {path.name}")
    if len(near) < 4:
        print("  エコーが少なすぎて面を当てはめられない")
        return
    degs = sorted(near)
    p, tc, mean_err, worst = fit_surface(near)
    print(f"  エコーのある方位 {degs[0]}〜{degs[-1]}度  読み {min(near.values()):.0f}〜{max(near.values()):.0f}mm")
    print(f"  面の式  d(θ) = {p:.0f}/cos(max(0, θ-{tc:.0f}度)) - {kSonarAheadMm:.0f}")
    print(f"          平均誤差 {mean_err:.1f}mm / 式が遠すぎる側の最大 {worst:+.1f}mm（敷居はこのぶん手前に倒す）")
    print(f"  回転中心から面まで {p:.0f}mm。緑エリアの境目は {kGreenAheadMm - kScanCenterAheadMm:.0f}mm"
          f"（差 {p - (kGreenAheadMm - kScanCenterAheadMm):+.0f}mm）")
    print()
    print("   方位   実測   式   緑の境目(幾何)")
    for d in degs:
        if d % 6:
            continue
        ge = green_edge_mm(d)
        print(f"  {d:>5}° {near[d]:>6.0f} {surface_mm(d, p, tc):>6.0f} {ge:>10.0f}")


def main(argv: List[str]) -> int:
    paths = [Path(a) for a in argv]
    if not paths:
        print(__doc__)
        return 1
    for path in paths:
        if not path.is_file():
            print(f"{path} が無い", file=sys.stderr)
            return 1
        report(path)
        print()
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
