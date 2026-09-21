// 直角だけで走るラリー（src/Plans/RallyRightAngle.cpp）の経路計算のテスト。
// 実機もSPIKE-RTも要らない。
//
//   make test
//
// 見張っているのは次の4つ。
//   1. 幾何の小道具（交差判定・距離）が合っていること
//   2. どんなゲート配置でも「斜めに走らない・長さ0の区間を作らない・同じ軸を続けない
//      （＝向き直りは必ず90度）」が崩れないこと
//   3. いまの配置（Rally.cpp の表）と規約の例で、経路がラリー場の中に収まり、
//      赤→青→黄の順にくぐり、ゲートの脚に近づかないこと
//   4. 全部の配置（4872通り）を試して、うまく組み立てられない配置の数が増えていないこと
#include "../src/Plans/RightAngleRoute.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {

using kait::Gate;
using kait::Point;

constexpr double kRunOutMm = 375.0;       // params/RallyRightAngle.yml と同じ
constexpr double kClearanceMm = 110.0;    // 同上
const Point kStartL = {2237.3, 1051.8};   // 同上（Lコース）
const Point kFinishL = {1020.0, 1244.8};  // 同上（Lコース）

bool nearly(double a, double b, double eps = 1e-6) {
  return std::fabs(a - b) <= eps;
}

Point courseStart(bool leftCourse) {
  return {leftCourse ? kStartL.x : kait::kFieldWidthMm - kStartL.x, kStartL.y};
}
Point courseFinish(bool leftCourse) {
  return {leftCourse ? kFinishL.x : kait::kFieldWidthMm - kFinishL.x, kFinishL.y};
}

std::vector<Point> route(const Gate gates[3], int laps, bool leftCourse) {
  std::vector<Point> out(kait::rightAngleRouteCapacity(laps));
  const std::size_t count =
      kait::buildRightAngleRoute(gates, laps, courseStart(leftCourse), courseFinish(leftCourse),
                                 leftCourse, kRunOutMm, kClearanceMm, out.data(), out.size());
  out.resize(count);
  return out;
}

// 区間が縦か横のどちらかで、長さ0でなく、直前の区間と軸が違う（＝90度の向き直り）こと
void assertRightAngles(const std::vector<Point>& points, bool leftCourse) {
  Point prev = courseStart(leftCourse);
  bool prevHorizontal = false;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const Point p = points[i];
    const bool horizontal = nearly(p.y, prev.y, kait::kRightAngleEpsMm);
    const bool vertical = nearly(p.x, prev.x, kait::kRightAngleEpsMm);
    assert(horizontal != vertical);  // 斜めでもなく、長さ0でもない
    if (i > 0) {
      assert(horizontal != prevHorizontal);  // 同じ軸が続かない＝0度も180度も無い
    }
    // 方位は必ず4方向のどれか
    const double h = kait::headingTo(prev, p);
    assert(nearly(h, 0.0) || nearly(h, 90.0) || nearly(h, -90.0) || nearly(std::fabs(h), 180.0));
    prevHorizontal = horizontal;
    prev = p;
  }
}

void assertInsideField(const std::vector<Point>& points, bool leftCourse) {
  for (const Point& p : points) {
    const Point clamped = kait::clampToField(p, leftCourse);
    assert(nearly(p.x, clamped.x, 1e-6) && nearly(p.y, clamped.y, 1e-6));
  }
}

// 隣り合う格子点2つを結ぶゲートを全部並べる（横＝赤・黄、縦＝青）
std::vector<Gate> horizontalGates() {
  std::vector<Gate> out;
  for (int y = 1; y <= 5; ++y) {
    for (int x = 1; x <= 4; ++x) {
      out.push_back({x, y, x + 1, y});
    }
  }
  return out;
}
std::vector<Gate> verticalGates() {
  std::vector<Gate> out;
  for (int x = 1; x <= 5; ++x) {
    for (int y = 1; y <= 4; ++y) {
      out.push_back({x, y, x, y + 1});
    }
  }
  return out;
}

// 脚を共有する配置は実際には作れない（同じゲートポジションに2つ置けない）
bool legsAreDisjoint(const Gate gates[3]) {
  std::vector<std::pair<int, int>> legs;
  for (int i = 0; i < 3; ++i) {
    legs.push_back({gates[i].x1, gates[i].y1});
    legs.push_back({gates[i].x2, gates[i].y2});
  }
  for (std::size_t i = 0; i < legs.size(); ++i) {
    for (std::size_t j = i + 1; j < legs.size(); ++j) {
      if (legs[i] == legs[j]) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace

int main() {
  using kait::axisSegmentsCross;
  using kait::distanceToSegment;
  using kait::gridToMm;
  using kait::laneX;
  using kait::laneY;
  using kait::passesGate;
  using kait::touchesGateLeg;

  // ---- 1. 幾何の小道具 ----------------------------------------------------
  // 十字に交わる
  assert(axisSegmentsCross({0, 0}, {100, 0}, {50, -50}, {50, 50}));
  // 届かない
  assert(!axisSegmentsCross({0, 0}, {40, 0}, {50, -50}, {50, 50}));
  // 端で触れるのも「交わる」とみなす（ゲートの脚をかすめるのも困るので）
  assert(axisSegmentsCross({0, 0}, {50, 0}, {50, -50}, {50, 50}));
  // 平行で離れている
  assert(!axisSegmentsCross({0, 0}, {100, 0}, {0, 10}, {100, 10}));

  assert(nearly(distanceToSegment({50, 30}, {0, 0}, {100, 0}), 30.0));
  assert(nearly(distanceToSegment({-40, 0}, {0, 0}, {100, 0}), 40.0));  // 線分の外は端までの距離

  // レーンは格子点からピッチの半分（125mm）離れている
  assert(nearly(laneY(0) - gridToMm(1, 1, true).y, 125.0));
  assert(nearly(gridToMm(1, 1, true).y - laneY(1), 125.0));
  assert(nearly(gridToMm(1, 1, true).x - laneX(0, true), 125.0));
  assert(nearly(laneX(1, true) - gridToMm(1, 1, true).x, 125.0));

  // 横ゲートは縦にくぐる。レーンの上をまっすぐ行けば、脚には触れずに通過する
  const Gate red = {4, 1, 5, 1};
  const Point through1 = {kait::laneX(4, true), 1119.8};
  const Point through2 = {kait::laneX(4, true), 1617.3};
  assert(passesGate(through1, through2, red, true));
  assert(!touchesGateLeg(through1, through2, red, true, kClearanceMm));

  // ---- 2〜3. いまの配置と、規約の例 ---------------------------------------
  const Gate today[3] = {{4, 1, 5, 1}, {2, 2, 2, 3}, {3, 5, 4, 5}};      // Rally.cpp の表
  const Gate sample[3] = {{2, 5, 3, 5}, {5, 3, 5, 4}, {1, 2, 2, 2}};     // 規約の図5-26の例
  for (const Gate* gates : {today, sample}) {
    const bool clearOfLegs = (gates == today);
    for (bool leftCourse : {true, false}) {
      for (int laps = 1; laps <= 3; ++laps) {
        const std::vector<Point> points = route(gates, laps, leftCourse);
        assert(!points.empty());
        assertRightAngles(points, leftCourse);
        assertInsideField(points, leftCourse);
        // 最後は離脱の起点で終わる
        const Point finish = courseFinish(leftCourse);
        assert(nearly(points.back().x, finish.x, 1e-6) && nearly(points.back().y, finish.y, 1e-6));
        // 1周だけは、赤→青→黄の順にくぐり、脚にも近づかないこと
        // （2周目以降の「黄→赤の戻り」は配置によっては他のゲートに引っかかる）
        if (laps == 1) {
          assert(kait::rightAnglePassOrderOk(courseStart(leftCourse), points.data(), points.size(),
                                             gates, laps, leftCourse));
        }
        // 規約の例は黄ゲートが G1-2〜G2-2 にあり、離脱の起点(1020,1244.8)へ向かう道の
        // 上に脚が立つ。この隙間は50mmしかない（doc/rally.md 手順3）ので、この配置では
        // どう通っても近づく。当日その配置が来たら迂回点を手で足すしかない。
        if (laps == 1 && clearOfLegs) {
          assert(kait::rightAngleLegHits(courseStart(leftCourse), points.data(), points.size(),
                                         gates, leftCourse, kClearanceMm) == 0);
        }
      }
    }
  }

  // ---- 4. 全部の配置を試す ------------------------------------------------
  // 当日どんな配置が来ても、直角であることだけは崩れない。通過順と脚への接近は
  // 「どう通っても引っかかる」配置がわずかに残るので、その数が増えていないことを見る
  // （増えたら経路の選び方が悪くなっている。台本は走る前に気づけるよう画面に出す）。
  int total = 0;
  int orderNg = 0;
  int legNg = 0;
  for (const Gate& redGate : horizontalGates()) {
    for (const Gate& blueGate : verticalGates()) {
      for (const Gate& yellowGate : horizontalGates()) {
        const Gate gates[3] = {redGate, blueGate, yellowGate};
        if (!legsAreDisjoint(gates)) {
          continue;
        }
        ++total;
        const std::vector<Point> points = route(gates, 1, true);
        assertRightAngles(points, true);
        assertInsideField(points, true);
        if (!kait::rightAnglePassOrderOk(courseStart(true), points.data(), points.size(), gates, 1,
                                         true)) {
          ++orderNg;
        }
        if (kait::rightAngleLegHits(courseStart(true), points.data(), points.size(), gates, true,
                                    kClearanceMm) > 0) {
          ++legNg;
        }
      }
    }
  }
  std::printf("test_rightangle: 配置%d通り 通過順NG=%d 脚に接近=%d\n", total, orderNg, legNg);
  assert(total == 4872);
  assert(orderNg <= 97);    // 2%。どう通っても他のゲートをくぐってしまう配置
  assert(legNg <= 1036);  // 21%。ほとんどは離脱（格子1列目と黒線のあいだの50mmの隙間）

  std::printf("test_rightangle: OK\n");
  return 0;
}
