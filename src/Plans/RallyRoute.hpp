#pragma once

// ETラリー(doc/rally.md)の経路計算。ロボットに触らない純粋な幾何計算だけを置く
// （src/Color.hpp と同じ立て付け）。Robot.hpp は include しない。
#include <algorithm>
#include <cmath>
#include <vector>

namespace kait {

constexpr double kGridPitchMm = 250.0;  // 格子ピッチ（難所組立図より確定）

// 格子(G1〜G5)の外側、黒線までの帯[mm]。X方向（黒線から格子1列目まで）はコース寸法データで
// 実測されている（doc/rally.md「座標系と原点」）。Y方向は未実測だが、同じ帯を仮定する
// （試走会で確認できたら差し替える）。
constexpr double kFieldMarginMm = 180.0;
// 格子1〜5列/行がとる範囲は 0〜(4×ピッチ)mm。ゲートの手前・向こうの点（中心からrunOutMm
// 離れた点）がこの範囲＋帯より外（黒線の向こう）に出ないよう、buildRoute でここへ収める。
constexpr double kFieldMinMm = -kFieldMarginMm;
constexpr double kFieldMaxMm = 4.0 * kGridPitchMm + kFieldMarginMm;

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

// from から to へ向かうときの目標方位[度]。縦(+y)が0度、左まわりが正（robot().headingDeg と同じ規約）。
// 格子はコース図と同じ向き（x=右へG1→G5、y=下へ1→5）なので、+y（下）を向いて立つと
// +x（右）は左手側になる。だから +x へ向かうのは左まわりの +90度。
inline double headingTo(const Point& from, const Point& to) {
  constexpr double kPi = 3.14159265358979323846;
  const double rad = std::atan2(to.x - from.x, to.y - from.y);
  return rad * 180.0 / kPi;
}

inline double distanceTo(const Point& from, const Point& to) {
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  return std::sqrt(dx * dx + dy * dy);
}

// x, y それぞれを格子＋帯の範囲（kFieldMinMm〜kFieldMaxMm）へ収める。
// 黒線に近い列/行（G1・G5）のゲートは、runOutMm ぶん外へ出した点が黒線の向こうまで
// はみ出すことがある（例: 規約の図5-26の青ゲートはG5列で、帯180mmよりrunOutMmが大きいと
// はみ出す）。それを防ぎ、格子＋帯の中に収める。
inline Point clampToField(Point p) {
  const auto clamp = [](double v) { return std::max(kFieldMinMm, std::min(kFieldMaxMm, v)); };
  return {clamp(p.x), clamp(p.y)};
}

// 経路を組み立てる。start から gates[0..2] を laps 周ぶん順に通る通過点を返す。
// 各ゲートにつき「手前の点」「向こうの点」の2点（中心から通過軸に沿って runOutMm 離れた点、
// ただし格子＋帯の中に収める）を出す。入口は現在地から近いほうの側を選び、出口は反対側。
// 返る点の数は laps*6。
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
      route.push_back(entry);
      route.push_back(exit);
      current = exit;
    }
  }
  return route;
}

}  // namespace kait
