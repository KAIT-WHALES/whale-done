#pragma once

// ETラリー(doc/rally.md)の経路計算。ロボットに触らない純粋な幾何計算だけを置く
// （src/Color.hpp と同じ立て付け）。Robot.hpp は include しない。
#include <cmath>
#include <vector>

namespace kait {

constexpr double kGridPitchMm = 180.0;  // 格子ピッチ（コース寸法データより実測）

struct Gate { int x1, y1, x2, y2; };  // 隣り合う2つのゲートポジションの格子番号(1〜5)。Lコースで書く
struct Point { double x, y; };        // ラリー場の座標[mm]。G1-1が原点、x=横、y=縦

// 格子番号 → mm。Rコースは鏡像なので x を 6-x で反転する
inline Point gridToMm(double gx, double gy, bool leftCourse) {
  const double x = leftCourse ? gx : (6.0 - gx);
  return {(x - 1.0) * kGridPitchMm, (gy - 1.0) * kGridPitchMm};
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

// from から to へ向かうときの目標方位[度]。縦(+y)が0度、左まわりが正（robot().headingDeg と同じ規約）
inline double headingTo(const Point& from, const Point& to) {
  constexpr double kPi = 3.14159265358979323846;
  const double rad = std::atan2(-(to.x - from.x), to.y - from.y);
  return rad * 180.0 / kPi;
}

inline double distanceTo(const Point& from, const Point& to) {
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  return std::sqrt(dx * dx + dy * dy);
}

// 経路を組み立てる。start から gates[0..2] を laps 周ぶん順に通る通過点を返す。
// 各ゲートにつき「手前の点」「向こうの点」の2点（中心から通過軸に沿って runOutMm 離れた点）を出す。
// 入口は現在地から近いほうの側を選び、出口は反対側。返る点の数は laps*6。
inline std::vector<Point> buildRoute(const Gate gates[3], int laps, Point start, bool leftCourse,
                                      double runOutMm) {
  std::vector<Point> route;
  Point current = start;
  for (int lap = 0; lap < laps; ++lap) {
    for (int i = 0; i < 3; ++i) {
      const Gate& g = gates[i];
      const Point center = gateCenter(g, leftCourse);
      const Point axis = passAxis(g);
      const Point pointA = {center.x + axis.x * runOutMm, center.y + axis.y * runOutMm};
      const Point pointB = {center.x - axis.x * runOutMm, center.y - axis.y * runOutMm};
      const bool aIsNear = distanceTo(current, pointA) <= distanceTo(current, pointB);
      const Point entry = aIsNear ? pointA : pointB;
      const Point exit = aIsNear ? pointB : pointA;
      route.push_back(entry);
      route.push_back(exit);
      current = exit;
    }
  }
  return route;
}

}  // namespace kait
