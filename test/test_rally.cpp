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
  using kait::kRallyFieldMinXMm;
  using kait::kRallyFieldMaxXMm;
  using kait::kRallyFieldMinYMm;
  using kait::kRallyFieldMaxYMm;

  // 格子番号 → コース左下原点のmm座標（G1-1=(1057.1,1494.8)。コース寸法データの実測値）。
  assert(nearlyPoint(gridToMm(1, 1, true), {1057.1, 1494.8}));
  assert(nearlyPoint(gridToMm(1, 5, true), {1057.1, 494.8}));
  assert(nearlyPoint(gridToMm(5, 5, true), {2057.1, 494.8}));

  // Rコースもコース左下原点（G1-1=(1672.9,1494.8)）。
  assert(nearlyPoint(gridToMm(1, 1, false), {1672.9, 1494.8}));
  assert(nearlyPoint(gridToMm(5, 1, false), {672.9, 1494.8}));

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
  assert(nearlyPoint(gateCenter({2, 5, 3, 5}, true), {1432.1, 494.8}));

  // clampToField: ラリー場（黒線に挟まれた領域）の外は縁に収める
  using kait::clampToField;
  assert(nearlyPoint(clampToField({1500, 800}, true), {1500, 800}));
  assert(nearlyPoint(clampToField({1500, 3700}, true), {1500, kRallyFieldMaxYMm}));
  assert(nearlyPoint(clampToField({-300, 3700}, true), {kRallyFieldMinXMm, kRallyFieldMaxYMm}));
  assert(nearlyPoint(clampToField({2500, 100}, true), {kRallyFieldMaxXMm, kRallyFieldMinYMm}));
  // Rコースはxが鏡像。相撲の右ラインは 2730-907.9、右端側のラインは 2730-2237.3。
  assert(nearlyPoint(clampToField({2500, 100}, false),
                     {kait::kFieldWidthMm - kRallyFieldMinXMm, kRallyFieldMinYMm}));
  assert(nearlyPoint(clampToField({100, 100}, false),
                     {kait::kFieldWidthMm - kRallyFieldMaxXMm, kRallyFieldMinYMm}));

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

  // gates[0]{2,5,3,5}は中心{1432.1,494.8}で、y方向の通過軸なので候補は
  // {1432.1,294.8}と{1432.1,694.8}。入口は現在地(start)から近い{1432.1,294.8}で、
  // まず横(x)へ走って曲がり角{1432.1,0}まで行き、そこから通過と同じ向き(+y)で入口へ入る
  // （入口では向き直らない）。startはラリー場の下なので、曲がり角のyもそのまま下のまま。
  assert(nearlyPoint(route[0], {1432.1, 0}));
  assert(nearlyPoint(route[1], {1432.1, 294.8}));
  assert(nearlyPoint(route[2], {1432.1, 694.8}));

  // 同じゲートの入口と出口の距離は、外側の点がラリー場に収まっていれば 2*runOutMm。
  // gates[0]の候補はどちらもラリー場（y 250〜1617.3）の中なので 2*runOutMm のまま。
  assert(nearly(distanceTo(route[1], route[2]), 2 * kRunOutMm, 1e-6));
  // gates[2]{1,2,2,2}は中心{1182.1,1244.8}で、候補{1182.1,1044.8}と{1182.1,1444.8}は
  // どちらも収まる（route[6]が曲がり角、route[7]が入口、route[8]が出口）。
  assert(nearly(distanceTo(route[7], route[8]), 2 * kRunOutMm, 1e-6));

  // 黒線に近い列のゲートは、runOutMm ぶん外へ出した点がラリー場の縁に収まる。
  // gates[1]{5,3,5,4}は中心{2057.1,1119.8}でx方向の通過軸。候補は{2257.1,1119.8}だが、
  // 右端側のライン(2237.3)を越えるので縁へ収める（route[4]が入口、route[5]が出口）。
  assert(nearly(std::max(route[4].x, route[5].x), kRallyFieldMaxXMm, 1e-6));

  // Rコースは格子番号の原点をLと同じにして、xだけコース幅で折り返す（gridToMm）。
  // ゲート1の中心xは 1432.1 → 2730-1432.1。yは折り返さないので入口は同じ294.8。
  const std::vector<Point> routeR = buildRoute(gates, kLaps, start, /*leftCourse=*/false, kRunOutMm);
  assert(nearlyPoint(routeR[1], {kait::kFieldWidthMm - 1432.1, 294.8}));

  std::printf("test_rally: OK\n");
  return 0;
}
