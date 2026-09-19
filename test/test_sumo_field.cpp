// ET相撲の「緑エリアに落ちるエコーを捨てる」判定のテスト。実機もSPIKE-RTも要らない。
//
//   make test
//
// 確かめるのは3つ。
//   1. 土俵のどこに置かれた力士ボトルでも通ること（TRAWが多少ずれても取りこぼさない）
//   2. 緑エリア（競技規約5.2.1の装飾品が置かれる場所）のエコーが落ちること
//   3. 緑エリアの障害物（実機のログに当てはめた「平らな面」）より奥が落ちること
//   4. 距離の上限（600mm）より遠いものは、どの方位でも落ちること
// 寸法（src/Plans/SumoField.hpp）は実機に合わせて動かすので、方位や距離の値は
// 決め打ちしない。成り立っていてほしい性質だけを見て、実際の値は最後に表示する。
#include "../src/Plans/SumoField.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace {

using kait::sumofield::RingView;
namespace field = kait::sumofield;

// src/Plans/Sumo.cpp と同じ立て付け（黒線の終端 − kColorSensorAheadMm / kSonarAheadMm）
constexpr double kCenterAheadMm = field::kLineEndAheadMm - 70.0;
constexpr double kSonarAheadMm = 90.0;
// Sumo.cpp が maybeBottle に渡している値。方位の丸ごと落としはもう使わない。
// 正面寄りは、下の「緑エリアの障害物」の面で落とす。
constexpr double kMinBearingDeg = 0.0;
// Sumo.cpp と同じ、当てはめた障害物の面（ソナーの読みの空間）
constexpr double kObstacleMaxBearingDeg = 46.0;
constexpr double kObstacleFaceMm = 417.0;
constexpr double kObstacleTiltDeg = 19.0;
constexpr double kObstacleMarginMm = 15.0;
constexpr double kFreeBearingDeg = 70.0;
constexpr double kGreenMarginMm = 25.0;
constexpr double kFarLimitMm = 600.0;

bool pass(double bearingDeg, double distanceMm) {
  return field::maybeBottle(kCenterAheadMm, kSonarAheadMm, bearingDeg, distanceMm,
                            kMinBearingDeg, kFreeBearingDeg, kGreenMarginMm, kFarLimitMm);
}

bool isObstacle(double bearingDeg, double rawDistanceMm) {
  return field::isGreenObstacle(kSonarAheadMm, bearingDeg, rawDistanceMm,
                                kObstacleMaxBearingDeg, kObstacleFaceMm, kObstacleTiltDeg,
                                kObstacleMarginMm);
}

// 探索地点から見た (side, ahead) の点を、方位[度]とソナーの読み[mm]に直す
void toBearing(double sideMm, double aheadMm, double& bearingDeg, double& distanceMm) {
  bearingDeg = std::atan2(sideMm, aheadMm) * 180.0 / M_PI;
  distanceMm = std::sqrt(sideMm * sideMm + aheadMm * aheadMm) - kSonarAheadMm;
}

}  // namespace

int main() {
  const RingView view = field::ringFrom(kCenterAheadMm);

  // 土俵の位置。doc/team/工夫点_ソナー検証地点.md と同じコースデータから出しているので、
  // 青マーカーから147.6mm前進した点（あちらのP）で測ると 308.5mm・左53.4度 になる。
  const RingView atProbeP = field::ringFrom(147.6);
  assert(std::abs(atProbeP.distanceMm - 308.5) < 1.0);
  assert(std::abs(atProbeP.centerDeg - 53.4) < 0.2);

  // 土俵が探索の範囲（0〜180度）から出ていないこと。
  assert(view.centerDeg + view.halfDeg <= 180.0);

  // ── 1. 土俵の中のボトルは、どこに置かれても通る ──
  const double reach = field::kRingRadiusMm - field::kBottleRadiusMm;  // ボトル中心が入りうる円
  int checked = 0;
  double worstBottleMm = 1e9;  // 通す上限までいちばん余裕が無かったボトル
  for (int deg = 0; deg < 360; deg += 5) {
    for (double r = 0.0; r <= reach + 1e-9; r += reach / 8.0) {
      const double rad = deg * M_PI / 180.0;
      const double side = field::kRingCenterSideMm + r * std::sin(rad);
      const double ahead = field::kRingCenterAheadMm - kCenterAheadMm + r * std::cos(rad);
      double bearingDeg = 0.0;
      double centerMm = 0.0;
      toBearing(side, ahead, bearingDeg, centerMm);
      const double surfaceMm = centerMm - field::kBottleRadiusMm;  // ソナーは手前の面を見る
      assert(pass(bearingDeg, surfaceMm));
      // TRAWが近く出たぶんは0mmまで詰まってよい
      // （doc/team/引き継ぎ_距離の信頼性判定.md §2.2 の実測は -57.5 / +65.5mm）。
      assert(pass(bearingDeg, (surfaceMm - 57.5 > 0.0) ? (surfaceMm - 57.5) : 0.0));
      // TRAWが遠めに読んだとき、どこまでなら落とさずに済むか（距離を見る方位だけ）
      if (bearingDeg < kFreeBearingDeg) {
        const double green = field::greenEdgeMm(kCenterAheadMm, kSonarAheadMm, bearingDeg);
        if (green > 0.0 && green - kGreenMarginMm - surfaceMm < worstBottleMm) {
          worstBottleMm = green - kGreenMarginMm - surfaceMm;
        }
      }
      ++checked;
    }
  }
  assert(checked > 500);
  // 土俵の向こう端のボトルでも、TRAWがこれだけ遠めに読むまでは落とさない。
  // 寸法を広げる（kRingRadiusMm を大きくする）ほど、緑エリアの境目に近づいて痩せていく。
  assert(worstBottleMm > 30.0);

  // ── 2. 緑エリアのエコーは落ちる（距離を見る方位で） ──
  // 装飾品は緑エリアのどこにでも置かれる。いちばん手前（白との境目）に置かれた場合でも
  // 落ちれば、その向こうはもっと遠いので当然落ちる。
  for (int deg = static_cast<int>(kMinBearingDeg); deg < static_cast<int>(kFreeBearingDeg);
       ++deg) {
    const double green = field::greenEdgeMm(kCenterAheadMm, kSonarAheadMm,
                                            static_cast<double>(deg));
    if (green < 0.0) {
      continue;
    }
    assert(!pass(static_cast<double>(deg), green));
  }

  // 緑エリアの境目を見ない方位（70度以降）では、そちら側の緑エリアが距離の上限より
  // 遠いところにしかないこと。ここが崩れると、その方位の装飾品が通ってしまう。
  double nearestFarGreenMm = 1e9;
  for (int deg = static_cast<int>(kFreeBearingDeg); deg <= 180; ++deg) {
    const double green = field::greenEdgeMm(kCenterAheadMm, kSonarAheadMm,
                                            static_cast<double>(deg));
    if (green > 0.0 && green < nearestFarGreenMm) {
      nearestFarGreenMm = green;
    }
  }
  assert(nearestFarGreenMm > kFarLimitMm);

  // ── 4. 距離の上限より遠いものは、どの方位でも落ちる ──
  for (int deg = 0; deg <= 180; ++deg) {
    assert(!pass(static_cast<double>(deg), kFarLimitMm + 1.0));
    assert(!pass(static_cast<double>(deg), 2000.0));
  }

  // ── 3. 緑エリアの障害物の面より奥は落ちる ──
  // 面そのもの、面より奥、そして安全代のぶん手前までが落ちること。
  for (int deg = 0; deg < static_cast<int>(kObstacleMaxBearingDeg); ++deg) {
    const double bearing = static_cast<double>(deg);
    const double face = field::obstacleFaceMm(kSonarAheadMm, bearing, kObstacleFaceMm,
                                              kObstacleTiltDeg);
    assert(isObstacle(bearing, face));
    assert(isObstacle(bearing, face + 100.0));
    assert(isObstacle(bearing, face - kObstacleMarginMm));
    // 敷居より手前は残る。ここが以前は方位ごと落ちていた
    assert(!isObstacle(bearing, face - kObstacleMarginMm - 1.0));
  }
  // 面は方位とともに奥へ逃げるので、探せる範囲が広がっていく
  const double nearFace = field::obstacleFaceMm(kSonarAheadMm, 0.0, kObstacleFaceMm,
                                                kObstacleTiltDeg);
  const double farFace = field::obstacleFaceMm(kSonarAheadMm, kObstacleMaxBearingDeg - 1.0,
                                               kObstacleFaceMm, kObstacleTiltDeg);
  assert(farFace > nearFace);
  // 障害物の見える方位より先では、どんなに遠くても落とさない
  for (int deg = static_cast<int>(kObstacleMaxBearingDeg); deg <= 180; ++deg) {
    assert(!isObstacle(static_cast<double>(deg), 10000.0));
  }
  // エコー無し(-1)は通さない
  assert(!pass(view.centerDeg, -1.0));

  std::printf(
      "test_sumo_field: OK（土俵 方位%.1f度±%.1f度 距離%.1fmm／ボトル %d 通り／"
      "障害物の面 方位0度で%.0fmm→%.0f度で%.0fmm（そのぶん手前を探せる）／"
      "TRAWが遠めに出ても落とさない幅 %.0fmm／70度以降の緑 最短 %.0fmm）\n",
      view.centerDeg, view.halfDeg, view.distanceMm, checked, nearFace,
      kObstacleMaxBearingDeg - 1.0, farFace, worstBottleMm, nearestFarGreenMm);
  return 0;
}
