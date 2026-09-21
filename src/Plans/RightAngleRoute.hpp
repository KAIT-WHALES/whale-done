#pragma once

// 直角だけで走るETラリーの経路計算（src/Plans/RallyRightAngle.cpp が使う）。
// ロボットに触らない純粋な幾何計算だけを置く（RallyRoute.hpp と同じ立て付け）。
//
// いまのラリー（RallyRoute.hpp の buildRoute）は点と点を斜めに結ぶので、区間ごとの
// 向き直りが半端な角度になる。こちらは縦か横にしか走らないので、向き直りは必ず90度で、
// 鋭角な旋回が出てこない。
//   ・目標の向きが4方向しかないので、向きのズレが積もりにくい
//   ・ゲートは必ず通過軸に沿って、真正面からくぐる
//   ・移動は「レーン」（格子の行と行・列と列のあいだ）の上で行うので、
//     ゲートの脚（格子点に立つコの字の柱）から必ず125mm離れている
// そのかわり、斜めに走らないぶん走る距離は伸びる。
#include <cmath>
#include <cstddef>

#include "RallyRoute.hpp"

namespace kait {

// これより短い動きは「同じ点」とみなして区間にしない[mm]
constexpr double kRightAngleEpsMm = 1.0;

// 経路えらびの重み。困りごと（ねらっていないゲートをくぐる・脚に近づく）は距離では
// 買えないので、けた違いに大きくする
constexpr double kRightAngleTroubleCost = 100000.0;
// ゲートの前後の直進が足りないぶん[mm]にかける重み。少し遠回りしてでも、
// 走行体全体が通り抜けられる（＝通過が成立する）ほうを選ぶ
constexpr double kRightAngleRunOutWeight = 10.0;

// レーンの数。格子は5行5列なので、そのあいだと外側で6本ずつ
constexpr int kLaneCount = 6;

// i番目(0〜5)の縦レーンのx / 横レーンのy[mm]。格子点から125mm（ピッチの半分）離れている
inline double laneX(int i, bool leftCourse) {
  const double x = kGridOriginLXMm - kGridPitchMm / 2.0 + kGridPitchMm * i;
  return leftCourse ? x : kFieldWidthMm - x;
}
inline double laneY(int i) {
  return kGridOriginLYMm + kGridPitchMm / 2.0 - kGridPitchMm * i;
}

// 軸に平行な線分どうしが交わるか。軸に平行な線分は「自分の外接矩形そのもの」なので、
// 外接矩形が重なるかどうかがそのまま交差判定になる（斜めの線分には使えない）。
inline bool axisSegmentsCross(const Point& a1, const Point& a2, const Point& b1, const Point& b2) {
  return std::min(a1.x, a2.x) <= std::max(b1.x, b2.x) &&
         std::min(b1.x, b2.x) <= std::max(a1.x, a2.x) &&
         std::min(a1.y, a2.y) <= std::max(b1.y, b2.y) &&
         std::min(b1.y, b2.y) <= std::max(a1.y, a2.y);
}

// 点から線分までの距離[mm]
inline double distanceToSegment(const Point& p, const Point& a, const Point& b) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  double t = 0.0;
  if (len2 > 0.0) {
    t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
    t = std::max(0.0, std::min(1.0, t));
  }
  return distanceTo(p, {a.x + t * dx, a.y + t * dy});
}

// 区間 from→to がそのゲートをくぐるか（2つの脚を結ぶ線分と交わるか）
inline bool passesGate(const Point& from, const Point& to, const Gate& g, bool leftCourse) {
  return axisSegmentsCross(from, to, gridToMm(g.x1, g.y1, leftCourse),
                           gridToMm(g.x2, g.y2, leftCourse));
}

// 区間 from→to がゲートの脚に clearanceMm より近づくか
inline bool touchesGateLeg(const Point& from, const Point& to, const Gate& g, bool leftCourse,
                           double clearanceMm) {
  return distanceToSegment(gridToMm(g.x1, g.y1, leftCourse), from, to) < clearanceMm ||
         distanceToSegment(gridToMm(g.x2, g.y2, leftCourse), from, to) < clearanceMm;
}

// 通過軸（ゲートをくぐる向き）に沿った座標の読み書き。横ゲート(y1==y2)は縦(Y)に、
// 縦ゲート(x1==x2)は横(X)にくぐる（RallyRoute.hpp の passAxis と同じ決まり）。
struct PassAxis {
  bool alongY;
  double along(const Point& p) const { return alongY ? p.y : p.x; }
  double cross(const Point& p) const { return alongY ? p.x : p.y; }
  Point point(double alongMm, double crossMm) const {
    return alongY ? Point{crossMm, alongMm} : Point{alongMm, crossMm};
  }
  // i番目のレーンの、通過軸に沿った座標
  double lane(int i, bool leftCourse) const { return alongY ? laneY(i) : laneX(i, leftCourse); }
};

inline PassAxis passAxisOf(const Gate& g) { return PassAxis{g.y1 == g.y2}; }

// 直角の経路を組み立てる入れもの。点を足すたびに
//   ・同じ点（長さ0の区間）は捨てる
//   ・直前の区間と同じ軸の動きなら、1つの区間にまとめる
// を行う。まとめないと、長さ0の区間や180度の向き直りが混ざる。
// ヒープを使わないよう、点を並べる配列は呼ぶ側が用意する
// （実機のヒープは32KBしかない。doc/design/memory.md）。
struct RightAngleRoute {
  Point* point;
  std::size_t capacity;
  Point start;
  std::size_t count;

  static bool samePoint(const Point& a, const Point& b) {
    return std::fabs(a.x - b.x) < kRightAngleEpsMm && std::fabs(a.y - b.y) < kRightAngleEpsMm;
  }
  // a→b と b→c が同じ軸の動きか
  static bool sameAxis(const Point& a, const Point& b, const Point& c) {
    return (std::fabs(b.y - a.y) < kRightAngleEpsMm) == (std::fabs(c.y - b.y) < kRightAngleEpsMm);
  }

  Point last() const { return count == 0 ? start : point[count - 1]; }
  Point beforeLast() const { return count <= 1 ? start : point[count - 2]; }

  void add(const Point& p) {
    const Point prev = last();
    if (samePoint(p, prev)) {
      return;
    }
    if (count > 0 && sameAxis(beforeLast(), prev, p)) {
      point[count - 1] = p;  // 1つの区間にまとめる
      if (samePoint(p, beforeLast())) {
        --count;  // 行って戻ってきたので、区間ごと消える
      }
      return;
    }
    if (count < capacity) {
      point[count++] = p;
    }
  }
};

// 候補の良し悪し（小さいほどよい）。from から way[0..n) へ順に走ったときの
//   ・ねらっていないゲートをくぐる／脚に近づく … 通過順が崩れる・ぶつかる
//   ・ねらったゲートの前後の直進の足りなさ … 走行体全体が通り抜けられない
//   ・走る距離
// を足したもの。target が負なら「くぐるゲートは無い」（離脱の起点への移動）。
inline double rightAngleCost(const Point& from, const Point* way, std::size_t n,
                             const Gate gates[3], int target, bool leftCourse, double runOutMm,
                             double clearanceMm) {
  double cost = 0.0;
  Point prev = from;
  for (std::size_t k = 0; k < n; ++k) {
    const Point p = way[k];
    cost += std::fabs(p.x - prev.x) + std::fabs(p.y - prev.y);
    for (int j = 0; j < 3; ++j) {
      // ねらったゲートを最後の区間でくぐるぶんだけが「予定どおり」
      const bool intended = (j == target && k + 1 == n);
      if (!intended && passesGate(prev, p, gates[j], leftCourse)) {
        cost += kRightAngleTroubleCost;
      }
      if (touchesGateLeg(prev, p, gates[j], leftCourse, clearanceMm)) {
        cost += kRightAngleTroubleCost;
      }
    }
    prev = p;
  }
  if (target >= 0 && n >= 2) {
    const PassAxis axis = passAxisOf(gates[target]);
    const Point center = gateCenter(gates[target], leftCourse);
    const double before = std::fabs(axis.along(center) - axis.along(way[n - 2]));
    const double after = std::fabs(axis.along(way[n - 1]) - axis.along(center));
    cost += kRightAngleRunOutWeight *
            (std::max(0.0, runOutMm - before) + std::max(0.0, runOutMm - after));
  }
  return cost;
}

// ゲート1つぶんの通り道を足す。
// 通過軸のレーンに乗ってから、そのまま真っ直ぐくぐる（縦→横→縦、または横→縦→横）。
// くぐる向き（どちら側から入るか）は規約で不問なので、両方の向きと、通過軸のどこで
// レーンに乗り換えるか（曲がる場所）の候補を全部作って、いちばん安いものを選ぶ。
inline void addGatePass(RightAngleRoute& route, const Gate gates[3], int target, bool leftCourse,
                        double runOutMm, double clearanceMm) {
  const Gate& g = gates[target];
  const PassAxis axis = passAxisOf(g);
  const Point center = gateCenter(g, leftCourse);
  const Point from = route.last();

  Point best[3];
  std::size_t bestCount = 0;
  double bestCost = 0.0;
  for (int side = 0; side < 2; ++side) {
    const double sign = (side == 0) ? 1.0 : -1.0;
    const Point entry =
        clampToField(axis.point(axis.along(center) - sign * runOutMm, axis.cross(center)), leftCourse);
    const Point exitPoint =
        clampToField(axis.point(axis.along(center) + sign * runOutMm, axis.cross(center)), leftCourse);
    // 曲がる場所の候補。同じ値段なら先に出てくるものが勝つので、脚からいちばん離れている
    // レーンを先に並べる（0〜5=レーンの上 / 6=ゲートの手前(entry) / 7=いまの位置のまま）。
    for (int i = 0; i < kLaneCount + 2; ++i) {
      const double turnAt = (i < kLaneCount)     ? axis.lane(i, leftCourse)
                            : (i == kLaneCount)  ? axis.along(entry)
                                                 : axis.along(from);
      // ゲートの手前側でなければ、そこから走り出してもくぐれない
      if (sign * (axis.along(center) - turnAt) < kRightAngleEpsMm) {
        continue;
      }
      Point way[3];
      way[0] = clampToField(axis.point(turnAt, axis.cross(from)), leftCourse);
      way[1] = clampToField(axis.point(turnAt, axis.cross(exitPoint)), leftCourse);
      way[2] = exitPoint;
      const double cost =
          rightAngleCost(from, way, 3, gates, target, leftCourse, runOutMm, clearanceMm);
      if (bestCount == 0 || cost < bestCost) {
        bestCost = cost;
        bestCount = 3;
        for (std::size_t k = 0; k < 3; ++k) {
          best[k] = way[k];
        }
      }
    }
  }
  for (std::size_t k = 0; k < bestCount; ++k) {
    route.add(best[k]);
  }
}

// ゲートを避けて to まで行く道を足す（離脱の起点へ移動するのに使う）。
// レーンを1本経由する縦→横→縦（または横→縦→横）で、曲がるのはやはり90度だけ。
inline void addDetour(RightAngleRoute& route, const Point& to, const Gate gates[3], bool leftCourse,
                      double clearanceMm) {
  const Point from = route.last();
  Point best[3];
  std::size_t bestCount = 0;
  double bestCost = 0.0;
  for (int vertical = 0; vertical < 2; ++vertical) {
    // 経由するところの候補。横と縦に分けて進むぶん、どう曲がっても走る距離は同じになる
    // （L1距離）ので、値段が並びやすい。脚からいちばん離れているレーンを先に並べる
    // （0〜5=レーンの上 / 6=行き先に合わせる（L字）/ 7=いまの位置のまま（L字））。
    for (int i = 0; i < kLaneCount + 2; ++i) {
      Point way[3];
      if (vertical != 0) {
        const double m = (i < kLaneCount)    ? laneX(i, leftCourse)
                         : (i == kLaneCount) ? to.x
                                             : from.x;
        way[0] = {m, from.y};
        way[1] = {m, to.y};
      } else {
        const double m = (i < kLaneCount)    ? laneY(i)
                         : (i == kLaneCount) ? to.y
                                             : from.y;
        way[0] = {from.x, m};
        way[1] = {to.x, m};
      }
      way[0] = clampToField(way[0], leftCourse);
      way[1] = clampToField(way[1], leftCourse);
      way[2] = to;
      const double cost = rightAngleCost(from, way, 3, gates, -1, leftCourse, 0.0, clearanceMm);
      if (bestCount == 0 || cost < bestCost) {
        bestCost = cost;
        bestCount = 3;
        for (std::size_t k = 0; k < 3; ++k) {
          best[k] = way[k];
        }
      }
    }
  }
  for (std::size_t k = 0; k < bestCount; ++k) {
    route.add(best[k]);
  }
}

// 経路を並べるのに要る配列の大きさ（1ゲートにつき3点、最後の離脱の起点までで3点）
constexpr std::size_t rightAngleRouteCapacity(int laps) {
  return static_cast<std::size_t>(laps) * 9 + 3;
}

// start から gates[0..2] を laps 周ぶん順にくぐり、最後に finish まで行く経路を out に書き、
// 書いた点の数を返す。点と点のあいだは必ず縦か横のどちらかで、斜めには走らない。
inline std::size_t buildRightAngleRoute(const Gate gates[3], int laps, const Point& start,
                                        const Point& finish, bool leftCourse, double runOutMm,
                                        double clearanceMm, Point* out, std::size_t capacity) {
  RightAngleRoute route{out, capacity, start, 0};
  for (int lap = 0; lap < laps; ++lap) {
    for (int i = 0; i < 3; ++i) {
      addGatePass(route, gates, i, leftCourse, runOutMm, clearanceMm);
    }
  }
  addDetour(route, finish, gates, leftCourse, clearanceMm);
  return route.count;
}

// ── 組み立てた経路を確かめる ────────────────────────────────────
// 当日の配置しだいでは、どう通っても他のゲートに引っかかることがある。そのときは
// doc/rally.md のとおり迂回点を手で足す。まずは気づけるように数えられるようにしておく。

// ゲートの脚に clearanceMm より近づく区間の数
inline int rightAngleLegHits(const Point& start, const Point* route, std::size_t count,
                             const Gate gates[3], bool leftCourse, double clearanceMm) {
  int hits = 0;
  Point prev = start;
  for (std::size_t k = 0; k < count; ++k) {
    for (int j = 0; j < 3; ++j) {
      if (touchesGateLeg(prev, route[k], gates[j], leftCourse, clearanceMm)) {
        ++hits;
      }
    }
    prev = route[k];
  }
  return hits;
}

// くぐる順番が 赤→青→黄 を laps 回くり返しているか。
// 同じゲートを続けてくぐるのは規約どおり1回と数える（「同色の連続通過は1回と見なす」）。
inline bool rightAnglePassOrderOk(const Point& start, const Point* route, std::size_t count,
                                  const Gate gates[3], int laps, bool leftCourse) {
  int expected = 0;  // 次にくぐるはずのゲート（0,1,2,0,1,2...）
  int previous = -1;
  Point prev = start;
  for (std::size_t k = 0; k < count; ++k) {
    for (int j = 0; j < 3; ++j) {
      if (!passesGate(prev, route[k], gates[j], leftCourse)) {
        continue;
      }
      if (j == previous) {
        continue;  // 続けて同じゲートをくぐった
      }
      if (j != expected % 3) {
        return false;
      }
      previous = j;
      ++expected;
    }
    prev = route[k];
  }
  return expected == laps * 3;
}

}  // namespace kait
