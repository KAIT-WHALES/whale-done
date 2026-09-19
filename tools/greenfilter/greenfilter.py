"""探索のログから、緑エリアの障害物よけの敷居を式で作る。

競技規約5.2.1により、緑エリアには実行委員会が装飾品を不定の置き方で設置する。
団子の先端から見渡すと、それが土俵のボトルより近く出ることがある（誤検知）。

見るのは **方位0〜46度だけ**。そこから先に障害物は無いので何も落とさない。

障害物は不透明なので、その手前の面より奥には「障害物そのもの」か「その陰」しか
無い。だから角度ごとに **「この距離以上は捨てる」片側の敷居** を1本引けばよく、
上下限の帯にする必要がない。

面は式1本に当てはめる。角度ごとの表を持たずに済み、0.1度刻みでも引ける。

    d(θ) = P / cos(max(0, θ − θc)) − kSonarAheadMm
    cut(θ) = d(θ) − kCutMarginMm

P  … 回転中心から面までの垂線の長さ[mm]
θc … その垂線の向き[度]。ソナーのビームには幅があるので、垂線の足がビームに
      入っているあいだは最近点が動かず、読みが平らになる。max(0, …) がその平らな部分

使い方:

    python3 tools/greenfilter/greenfilter.py <ログ> [...]

ログは SumoProbe（src/Plans/SumoProbe.cpp）が吐く `deg,us,mm,pass` のCSV。
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

# ── src/Plans/Sumo.cpp と同じ値 ────────────────────────────────────────
kSonarAheadMm = 90.0        # 回転中心からソナーまで（前が正）
kObstacleMaxBearingDeg = 46.0  # ここから先は障害物が無いので、敷居をかけない
# ── 敷居の安全代 ───────────────────────────────────────────────────────
# 当てはめた式は実測の面より数mm遠くへ出ることがある（report が実測値を出す）。
# そのぶんと、置き方のばらつきを見込んで手前に倒す。
kCutMarginMm = 15.0

NOECHO_US = 32767  # SumoProbe が「エコー無し」に使う値
MAX_MM = 1000.0    # これより遠い読みはコースの外（Sumo.cpp の kDetectMaxMm と同じ）
# 真距離を変えても出る偽距離。sumo-probe-detect の detect_log.py が持っているものと同じ。
# 面の当てはめに混ぜると、遠い側へ数十mm引っぱられる。
ATTRACTOR_MM = (145, 268, 527)
ATTRACTOR_US = (846, 847, 1562, 1563, 1564)


def surface_mm(bearing_deg: float, p_mm: float, tc_deg: float) -> float:
    """平らな面1枚を、ソナーが何mmと読むか。上の式そのもの。"""
    return p_mm / math.cos(math.radians(max(0.0, bearing_deg - tc_deg))) - kSonarAheadMm


def cutoff_mm(bearing_deg: float, p_mm: float, tc_deg: float) -> float:
    """その方位で「これ以上は緑エリアの障害物」とみなす距離。

    敷居をかけない方位（kObstacleMaxBearingDeg 以上）は -1 を返す。
    """
    if bearing_deg >= kObstacleMaxBearingDeg:
        return -1.0
    return surface_mm(bearing_deg, p_mm, tc_deg) - kCutMarginMm


def drops(bearing_deg: float, distance_mm: float, p_mm: float, tc_deg: float) -> bool:
    """このエコーを緑エリアの障害物として落とすか。"""
    cut = cutoff_mm(bearing_deg, p_mm, tc_deg)
    return cut >= 0.0 and distance_mm >= cut


def fit_surface(near: Dict[int, float]) -> Tuple[float, float, float, float]:
    """方位ごとの最近点に面を当てはめる。返り値は (P, θc, 平均誤差, 最大の食い違い)。

    最大の食い違いは **式が実測より遠い側** の最大値。敷居はこのぶんは
    手前に倒さないと、障害物のエコーが漏れる（kCutMarginMm がそれ）。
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


def read_log(path: Path) -> List[Tuple[int, float]]:
    """ログから (方位, 読み[mm]) を取り出す。エコー無しと偽距離は外す。"""
    out: List[Tuple[int, float]] = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not re.match(r"^-?\d+,-?\d+,-?\d+,\d+$", line.strip()):
            continue
        deg, us, mm, _ = (int(x) for x in line.split(","))
        if us == NOECHO_US or not (0.0 < mm <= MAX_MM):
            continue
        if mm in ATTRACTOR_MM or us in ATTRACTOR_US:
            continue  # 偽距離
        out.append((deg, float(mm)))
    return out


def nearest_by_deg(samples: List[Tuple[int, float]], smooth_deg: int = 3) -> Dict[int, float]:
    """方位ごとの最近点。1度ぶんのサンプルが少ないとばらつくので、窓で均す。"""
    raw: Dict[int, float] = {}
    for deg, mm in samples:
        raw[deg] = min(raw.get(deg, MAX_MM * 2), mm)
    degs = sorted(raw)
    return {d: min(raw[e] for e in degs if abs(e - d) <= smooth_deg) for d in degs}


def report(path: Path) -> None:
    samples = [(d, mm) for d, mm in read_log(path) if 0 <= d < kObstacleMaxBearingDeg]
    print(f"===== {path.name}")
    near = nearest_by_deg(samples)
    if len(near) < 4:
        print(f"  方位0〜{kObstacleMaxBearingDeg:.0f}度のエコーが少なすぎて面を当てはめられない")
        return

    degs = sorted(near)
    p, tc, mean_err, worst = fit_surface(near)
    dropped = sum(1 for d, mm in samples if drops(d, mm, p, tc))
    print(f"  方位0〜{kObstacleMaxBearingDeg:.0f}度のエコー {len(samples)}件"
          f"（方位 {degs[0]}〜{degs[-1]}度  読み {min(near.values()):.0f}〜{max(near.values()):.0f}mm）")
    print(f"  面の式  d(θ) = {p:.0f}/cos(max(0, θ-{tc:.0f}度)) - {kSonarAheadMm:.0f}")
    verdict = ("足りている" if worst < kCutMarginMm else "⚠ 足りない。kCutMarginMm を増やすこと")
    print(f"          平均誤差 {mean_err:.1f}mm / 式が遠すぎる側の最大 {worst:+.1f}mm"
          f"（安全代 {kCutMarginMm:.0f}mm で{verdict}）")
    print(f"  敷居    cut(θ) = d(θ) - {kCutMarginMm:.0f}")
    print(f"  この敷居で {dropped}/{len(samples)} 件を落とす（残り {len(samples) - dropped} 件）")
    print()
    print("   方位   実測   面   敷居")
    for d in degs:
        if d % 6:
            continue
        print(f"  {d:>5}° {near[d]:>6.0f} {surface_mm(d, p, tc):>5.0f} {cutoff_mm(d, p, tc):>6.0f}")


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
