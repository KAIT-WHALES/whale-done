#pragma once

// ETラリー(doc/rally.md)の経路計算。ロボットに触らない純粋な幾何計算だけを置く
// （src/Color.hpp と同じ立て付け）。Robot.hpp は include しない。
#include <algorithm>
#include <cmath>
#include <vector>

namespace kait {

constexpr double kGridPitchMm = 250.0;  // 格子ピッチ（難所組立図より確定）
constexpr double kFieldWidthMm = 2730.0;
constexpr double kFieldHeightMm = 3630.0;

// XY座標の原点は左下の(0,0)。Y正方向は上向き。
// 格子番号は左上起点のまま（G1-1が左上）。実座標はコース左下原点。
// 目印を置く走行領域は、原点から横2730mm、縦3630mm。
constexpr double kFieldMinMm = 0.0;
constexpr double kFieldMaxXMm = kFieldWidthMm;
constexpr double kFieldMaxYMm = kFieldHeightMm;
// 格子G1-1のコース内座標（左下原点・Y上向き）。
constexpr double kGridOriginLXMm = 1056.0;
constexpr double kGridOriginLYMm = 1486.0;
constexpr double kGridOriginRXMm = 1056.0;

struct Gate { int x1, y1, x2, y2; };  // 隣り合う2つのゲートポジションの格子番号(1〜5)。Lコースで書く
struct Point { double x, y; };        // 左下原点の座標[mm]。x=右、y=上

// 格子番号 → コース左下原点のmm座標。番号は左上のG1-1起点のまま。
inline Point gridToMm(double gx, double gy, bool leftCourse) {
  const double originX = leftCourse ? kGridOriginLXMm : kGridOriginRXMm;
  const double x = leftCourse
                       ? originX + (gx - 1.0) * kGridPitchMm
                       : kFieldWidthMm - (originX + (gx - 1.0) * kGridPitchMm);
  return {x,
          kGridOriginLYMm - (gy - 1.0) * kGridPitchMm};
}

// ゲートの中心[mm]（2点の中点）
inline Point gateCenter(const Gate& g, bool leftCourse) {
  const Point p1 = gridToMm(g.x1, g.y1, leftCourse);
  const Point p2 = gridToMm(g.x2, g.y2, leftCourse);
  return {(p1.x + p2.x) / 2.0, (p1.y + p2.y) / 2.0};
}

// ゲートをくぐる向きの単位ベクトル。
// 横ゲート(y1==y2)は縦(y)方向に、縦ゲート(x1==x2)は横(x)方向にくぐる
inline Point passAxis(const Gate& g) {
  if (g.y1 == g.y2) {
    return {0.0, 1.0};
  }
  return {1.0, 0.0};
}

// from からtoへ向かうときの目標方位[度]。Yは上向きで、+X（右）は-90度、
// +Y（上）は0度、-Y（下）は180度になる。headingDegは左まわりが正。
inline double headingTo(const Point& from, const Point& to) {
  constexpr double kPi = 3.14159265358979323846;
  const double rad = std::atan2(from.x - to.x, to.y - from.y);
  return rad * 180.0 / kPi;
}

inline double distanceTo(const Point& from, const Point& to) {
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  return std::sqrt(dx * dx + dy * dy);
}

// x, yそれぞれを、目印を置く走行領域（0〜2730mm、0〜3630mm）へ収める。
inline Point clampToField(Point p) {
  const auto clampX = [](double v) { return std::max(kFieldMinMm, std::min(kFieldMaxXMm, v)); };
  const auto clampY = [](double v) { return std::max(kFieldMinMm, std::min(kFieldMaxYMm, v)); };
  return {clampX(p.x), clampY(p.y)};
}

// 曲がり角。from から to へ、通過軸に垂直な向き→通過軸の向き、の順に走るときの折れ点。
// こう回ると、入口に着いたときにはもう通過の向きを向いている（＝入口での向き直りが要らない）。
// from と一直線に並ぶときは同じ点になるので、呼ぶ側で捨てる。
inline Point cornerTo(const Point& from, const Point& to, const Point& axis) {
  return {axis.y != 0.0 ? to.x : from.x, axis.x != 0.0 ? to.y : from.y};
}

// 経路を組み立てる。start から gates[0..2] を laps 周ぶん順に通る通過点を返す。
// 各ゲートにつき「手前の点」「向こうの点」の2点（中心から通過軸に沿ってrunOutMm離れた点、
// ただし走行領域内に収める）を出す。入口は現在地から近いほうの側を選び、出口は反対側。
// 斜めには走らない（旋回はすべて90度。doc/rally.md「経路の決め方」）ので、入口へは
// 必要なら曲がり角を1つ挟んでX・Yの順に向かう。返る点の数はゲート1つにつき2〜3点。
inline std::vector<Point> buildRoute(const Gate gates[3], int laps, Point start, bool leftCourse,
                                      double runOutMm) {
  std::vector<Point> route;
  Point current = start;
  for (int lap = 0; lap < laps; ++lap) {
    for (int i = 0; i < 3; ++i) {
      const Gate& g = gates[i];
      const Point center = gateCenter(g, leftCourse);
      const Point axis = passAxis(g);
      const Point pointA = clampToField({center.x + axis.x * runOutMm, center.y + axis.y * runOutMm});
      const Point pointB = clampToField({center.x - axis.x * runOutMm, center.y - axis.y * runOutMm});
      const bool aIsNear = distanceTo(current, pointA) <= distanceTo(current, pointB);
      const Point entry = aIsNear ? pointA : pointB;
      const Point exit = aIsNear ? pointB : pointA;
      const Point corner = cornerTo(current, entry, axis);
      if (distanceTo(current, corner) > 0.0 && distanceTo(corner, entry) > 0.0) {
        route.push_back(corner);
      }
      route.push_back(entry);
      route.push_back(exit);
      current = exit;
    }
  }
  return route;
}

}  // namespace kait
