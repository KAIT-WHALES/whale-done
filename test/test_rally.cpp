// ETラリー(doc/rally.md)の経路計算のテスト。実機もSPIKE-RTも要らない。
//
//   make test
//
// 格子座標→mm変換、方位の規約、buildRoute()の並びをここで固定する。
// 計算式を変えたらこのテストも一緒に直すこと。
#include "../src/Plans/RallyRoute.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace {
bool nearly(double a, double b, double eps = 1e-6) {
  return std::fabs(a - b) <= eps;
}
bool nearlyPoint(const kait::Point& a, const kait::Point& b, double eps = 1e-6) {
  return nearly(a.x, b.x, eps) && nearly(a.y, b.y, eps);
}
}  // namespace

int main() {
  using kait::Gate;
  using kait::Point;
  using kait::gridToMm;
  using kait::gateCenter;
  using kait::passAxis;
  using kait::headingTo;
  using kait::distanceTo;
  using kait::buildRoute;
  using kait::kFieldMaxXMm;
  using kait::kFieldMaxYMm;

  // 格子番号 → コース左下原点のmm座標（G1-1=(1056,1486)）。
  assert(nearlyPoint(gridToMm(1, 1, true), {1056, 1486}));
  assert(nearlyPoint(gridToMm(1, 5, true), {1056, 486}));
  assert(nearlyPoint(gridToMm(5, 5, true), {2056, 486}));

  // Rコースもコース左下原点（G1-1=(674,1486)）。
  assert(nearlyPoint(gridToMm(1, 1, false), {1674, 1486}));
  assert(nearlyPoint(gridToMm(5, 1, false), {674, 1486}));

  // 斜め隣は250√2 ≈ 353.55mm
  assert(nearly(distanceTo(gridToMm(1, 1, true), gridToMm(2, 2, true)), 353.55, 0.01));

  // headingTo: 方位0が上（+Y）、左まわりが正。右（+X）は-90度。
  assert(nearly(headingTo({0, 0}, {0, 100}), 0.0));
  assert(nearly(headingTo({0, 0}, {100, 0}), -90.0));
  assert(nearly(headingTo({0, 0}, {-100, 0}), 90.0));
  assert(nearly(headingTo({0, 0}, {0, -100}), 180.0));

  // passAxis: 横ゲート(y1==y2)は縦方向、縦ゲート(x1==x2)は横方向
  assert(nearlyPoint(passAxis({2, 5, 3, 5}), {0, 1}));
  assert(nearlyPoint(passAxis({5, 3, 5, 4}), {1, 0}));

  // ゲート中心
  assert(nearlyPoint(gateCenter({2, 5, 3, 5}, true), {1431, 486}));

  // clampToField: 走行領域（0〜2730, 0〜3630）の外は縁に収める
  using kait::clampToField;
  assert(nearlyPoint(clampToField({375, 800}), {375, 800}));
  assert(nearlyPoint(clampToField({375, 3700}), {375, 3630}));
  assert(nearlyPoint(clampToField({-300, 3700}), {0, 3630}));

  // buildRoute
  const Gate gates[3] = {
      {2, 5, 3, 5},
      {5, 3, 5, 4},
      {1, 2, 2, 2},
  };
  constexpr int kLaps = 3;
  constexpr double kRunOutMm = 200.0;

  // start を1番目のゲート(y=1000)から離れた下側(y=0)に置く
  const Point start = {0, 0};
  const std::vector<Point> route = buildRoute(gates, kLaps, start, /*leftCourse=*/true, kRunOutMm);
  // ゲート1つにつき「曲がり角・入口・出口」の3点。この配置ではどのゲートも曲がり角が要る。
  assert(static_cast<int>(route.size()) == kLaps * 9);

  // 斜めの区間は作らない（旋回はすべて90度。doc/rally.md「経路の決め方」）。
  Point previous = start;
  for (const Point& p : route) {
    assert(nearly(previous.x, p.x) || nearly(previous.y, p.y));
    previous = p;
  }

  // gates[0]{2,5,3,5}は中心{1431,486}で、y方向の通過軸なので候補は{1431,286}と{1431,686}。
  // 入口は現在地(start)から近い{1431,286}。まず横(x)へ走って曲がり角{1431,0}まで行き、
  // そこから通過と同じ向き(+y)で入口へ入る（入口では向き直らない）。
  assert(nearlyPoint(route[0], {1431, 0}));
  assert(nearlyPoint(route[1], {1431, 286}));
  assert(nearlyPoint(route[2], {1431, 686}));

  // 同じゲートの入口と出口の距離は、外側の点が走行領域に収まっていれば 2*runOutMm。
  // どちらも走行領域（0〜3630）の中なので、入口・出口の距離は 2*runOutMm のまま。
  assert(nearly(distanceTo(route[1], route[2]), 2 * kRunOutMm, 1e-6));
  // gates[2]{1,2,2,2}は中心{1181,1236}で、候補{1181,1036}と{1181,1436}はどちらも収まる。
  assert(nearly(distanceTo(route[7], route[8]), 2 * kRunOutMm, 1e-6));

  // Rコースは格子番号の原点をLと同じにして、xだけコース幅で折り返す（gridToMm）。
  // ゲート1の中心xは 1431 → 2730-1431 = 1299。yは折り返さないので入口は同じ286。
  const std::vector<Point> routeR = buildRoute(gates, kLaps, start, /*leftCourse=*/false, kRunOutMm);
  assert(nearlyPoint(routeR[1], {kait::kFieldWidthMm - 1431, 286}));

  std::printf("test_rally: OK\n");
  return 0;
}
