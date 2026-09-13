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

  // 格子番号 → mm。G1-1が原点
  assert(nearlyPoint(gridToMm(1, 1, true), {0, 0}));
  assert(nearlyPoint(gridToMm(5, 5, true), {1000, 1000}));

  // Rコースは鏡像（xを6-xで反転）
  assert(nearlyPoint(gridToMm(1, 1, false), {1000, 0}));
  assert(nearlyPoint(gridToMm(5, 1, false), {0, 0}));

  // 斜め隣は250√2 ≈ 353.55mm
  assert(nearly(distanceTo(gridToMm(1, 1, true), gridToMm(2, 2, true)), 353.55, 0.01));

  // headingTo: 縦(+y)が0度、左まわりが正
  assert(nearly(headingTo({0, 0}, {0, 100}), 0.0));
  assert(nearly(headingTo({0, 0}, {-100, 0}), 90.0));
  assert(nearly(headingTo({0, 0}, {100, 0}), -90.0));
  // 真後ろは+180/-180のどちらでもよい
  assert(nearly(std::fabs(headingTo({0, 0}, {0, -100})), 180.0));

  // passAxis: 横ゲート(y1==y2)は縦方向、縦ゲート(x1==x2)は横方向
  assert(nearlyPoint(passAxis({2, 5, 3, 5}), {0, 1}));
  assert(nearlyPoint(passAxis({5, 3, 5, 4}), {1, 0}));

  // ゲート中心
  assert(nearlyPoint(gateCenter({2, 5, 3, 5}, true), {375, 1000}));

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
  assert(static_cast<int>(route.size()) == kLaps * 6);

  // 同じゲートの入口と出口の距離は 2*runOutMm
  assert(nearly(distanceTo(route[0], route[1]), 2 * kRunOutMm, 1e-6));

  // 入口(route[0])は現在地(start)から近い側。中心{375,1000}に対しy方向の
  // 通過軸なので、候補は{375,800}と{375,1200}。startは(0,0)なので近いのは{375,800}。
  assert(nearlyPoint(route[0], {375, 800}));

  // LコースとRコースでxが鏡像になっている
  const std::vector<Point> routeR = buildRoute(gates, kLaps, start, /*leftCourse=*/false, kRunOutMm);
  // Rコースはxが反転する（6-x）。ゲート1中心のxは 375 → 1000-375=625
  assert(nearlyPoint(routeR[0], {625, 800}));

  std::printf("test_rally: OK\n");
  return 0;
}
