// ET相撲の「緑エリアに落ちるエコーを捨てる」判定のテスト。実機もSPIKE-RTも要らない。
//
//   make test
//
// 確かめるのは3つ。
//   1. 土俵のどこに置かれた力士ボトルでも通ること（TRAWが多少ずれても取りこぼさない）
//   2. 緑エリア（競技規約5.2.1の装飾品が置かれる場所）のエコーが落ちること
//   3. 正面寄り（方位46度より手前。実機のログで「平らな面」しか返らない範囲）が落ちること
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
constexpr double kMinBearingDeg = 46.0;
constexpr double kFreeBearingDeg = 70.0;
constexpr double kGreenMarginMm = 25.0;
constexpr double kFarLimitMm = 600.0;

bool pass(double bearingDeg, double distanceMm) {
  return field::maybeBottle(kCenterAheadMm, kSonarAheadMm, bearingDeg, distanceMm,
                            kMinBearingDeg, kFreeBearingDeg, kGreenMarginMm, kFarLimitMm);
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

  // 土俵の手前側は、実機のログに合わせて丸ごと捨てている（Sumo.cpp の kScanMinBearingDeg）。
  // 全部が捨て側に入っていないこと、奥側が探索の範囲（0〜180度）から出ていないことだけ見る。
  const double blindDeg = kMinBearingDeg - (view.centerDeg - view.halfDeg);
  assert(view.centerDeg + view.halfDeg > kMinBearingDeg);
  assert(view.centerDeg + view.halfDeg <= 180.0);

  // ── 1. 土俵の中のボトルは、どこに置かれても通る ──
  const double reach = field::kRingRadiusMm - field::kBottleRadiusMm;  // ボトル中心が入りうる円
  int checked = 0;
  int blindBottles = 0;  // 手前側の方位なので落とすボトル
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
      if (bearingDeg < kMinBearingDeg) {
        ++blindBottles;  // 手前側なので落ちる。落ちることも確かめておく
        assert(!pass(bearingDeg, surfaceMm));
        ++checked;
        continue;
      }
      assert(pass(bearingDeg, surfaceMm));
      // 手前側は見ないので、TRAWが近く出たぶんは0mmまで詰まってよい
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

  // ── 3. 正面寄りは距離によらず落ちる ──
  for (int deg = 0; deg < static_cast<int>(kMinBearingDeg); ++deg) {
    assert(!pass(static_cast<double>(deg), 100.0));
    assert(!pass(static_cast<double>(deg), 300.0));
  }
  // エコー無し(-1)は通さない
  assert(!pass(view.centerDeg, -1.0));

  std::printf(
      "test_sumo_field: OK（土俵 方位%.1f度±%.1f度 距離%.1fmm／ボトル %d 通り／"
      "うち手前側で落とす %d 通り（土俵の手前側 %.0f度は見ない）／"
      "TRAWが遠めに出ても落とさない幅 %.0fmm／70度以降の緑 最短 %.0fmm）\n",
      view.centerDeg, view.halfDeg, view.distanceMm, checked, blindBottles, blindDeg,
      worstBottleMm, nearestFarGreenMm);
  return 0;
}
