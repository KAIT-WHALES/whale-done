// ET相撲の「土俵の中にありえないエコーを捨てる」判定のテスト。実機もSPIKE-RTも要らない。
//
//   make test
//
// 確かめるのは2つ。
//   1. 土俵のどこに置かれた力士ボトルでも通ること（取りこぼさない）
//   2. 緑エリア（競技規約5.2.1の装飾品が置かれる場所）のエコーは全部落ちること
// 寸法を変えたらこのテストも一緒に直すこと。
#include "../src/Plans/SumoField.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace {

using kait::sumofield::RingView;
namespace field = kait::sumofield;

// src/Plans/Sumo.cpp と同じ立て付け（黒線の終端 − kColorSensorAheadMm / kSonarAheadMm）。
// 寸法そのものは SumoField.hpp から取るので、実機に合わせて動かしてもこのテストは追随する。
constexpr double kCenterAheadMm = field::kLineEndAheadMm - 70.0;
constexpr double kSonarAheadMm = 90.0;
constexpr double kBearingMarginDeg = 20.0;
constexpr double kDistanceMarginMm = 80.0;

// 探索地点から見た (side, ahead) の点を、方位[度]とソナーの読み[mm]に直す
void toBearing(double sideMm, double aheadMm, double& bearingDeg, double& distanceMm) {
  bearingDeg = std::atan2(sideMm, aheadMm) * 180.0 / M_PI;
  distanceMm = std::sqrt(sideMm * sideMm + aheadMm * aheadMm) - kSonarAheadMm;
}

}  // namespace

int main() {
  const RingView view = field::ringFrom(kCenterAheadMm, kSonarAheadMm);

  // 土俵の位置。doc/team/工夫点_ソナー検証地点.md と同じコースデータから出しているので、
  // 青マーカーから147.6mm前進した点（あちらのP）で測ると 308.5mm・左53.4度 になる。
  const RingView atProbeP = field::ringFrom(147.6, 0.0);
  assert(std::abs(atProbeP.distanceMm - 308.5) < 1.0);
  assert(std::abs(atProbeP.centerDeg - 53.4) < 0.2);

  // 台本の探索地点（カラーセンサが黒線の終端に来る位置）から見た土俵。
  // 数値そのものは寸法しだいなので固定しない。土俵が前方180度の中に収まっていることだけ見る
  // （探索は0〜180度しか振らないので、はみ出したらその部分は永久に見えない）。
  assert(view.centerDeg - view.halfDeg - kBearingMarginDeg > 0.0);
  assert(view.centerDeg + view.halfDeg + kBearingMarginDeg < 180.0);

  // ── 1. 土俵の中のボトルは、どこに置かれても通る ──
  // ボトルの中心が入りうる円（土俵の半径 − ボトルの半径）を総当たりして、
  // その手前の面を見たエコーが全部通ることを確かめる。
  const double reach = field::kRingRadiusMm - field::kBottleRadiusMm;
  int checked = 0;
  for (int deg = 0; deg < 360; deg += 5) {
    for (double r = 0.0; r <= reach + 1e-9; r += reach / 8.0) {
      const double rad = deg * M_PI / 180.0;
      // 土俵の中心を基準にボトルの中心を置く
      const double side = field::kRingCenterSideMm + r * std::sin(rad);
      const double ahead = field::kRingCenterAheadMm - kCenterAheadMm + r * std::cos(rad);
      double bearingDeg = 0.0;
      double centerMm = 0.0;
      toBearing(side, ahead, bearingDeg, centerMm);
      const double surfaceMm = centerMm - field::kBottleRadiusMm;  // ソナーは手前の面を見る
      assert(field::maybeBottle(view, bearingDeg, surfaceMm, kBearingMarginDeg,
                                kDistanceMarginMm));
      // TRAWは実測で -57.5 / +65.5mm ずれる（doc/team/引き継ぎ_距離の信頼性判定.md §2.2）。
      // そのぶんずれても落とさないこと。
      assert(field::maybeBottle(view, bearingDeg, surfaceMm + 65.5, kBearingMarginDeg,
                                kDistanceMarginMm));
      // （手前側は見ないので、近く出たぶんは 0mm まで詰まっても通る）
      const double nearRead = (surfaceMm - 57.5 > 0.0) ? (surfaceMm - 57.5) : 0.0;
      assert(field::maybeBottle(view, bearingDeg, nearRead, kBearingMarginDeg,
                                kDistanceMarginMm));
      ++checked;
    }
  }
  assert(checked > 500);

  // ── 2. 緑エリアのエコーは全部落ちる ──
  // 装飾品は緑エリアのどこにでも置かれる。いちばん手前（白との境目）に置かれた場合でも
  // 落ちれば、その向こうはもっと遠いので当然落ちる。
  double worstMarginMm = 1e9;
  for (int deg = 0; deg <= 180; ++deg) {
    const double greenMm = field::greenEdgeMm(view, kCenterAheadMm, static_cast<double>(deg));
    if (greenMm < 0.0) {
      continue;  // その方位に緑エリアは無い（真後ろ側）
    }
    assert(!field::maybeBottle(view, static_cast<double>(deg), greenMm, kBearingMarginDeg,
                               kDistanceMarginMm));
    // 方位が土俵から外れていれば距離によらず落ちる。そうでない方位だけ余裕を測る。
    if (std::abs(deg - view.centerDeg) <= view.halfDeg + kBearingMarginDeg) {
      const double margin =
          greenMm - (field::bottleMaxMm(view, static_cast<double>(deg)) + kDistanceMarginMm);
      if (margin < worstMarginMm) {
        worstMarginMm = margin;
      }
    }
  }
  // いちばんきわどい方位でも、緑エリアまで余裕が残っていること。
  // 余裕が何mmあるかは寸法と余裕の設定しだいなので、正であることだけを見て、
  // 実際の値は下に表示する（狭くなったら分かるように）。
  assert(worstMarginMm > 0.0);

  // ── 代表例 ──
  // まっすぐ前（方位0度）は土俵から外れているので、距離によらず落ちる
  assert(!field::maybeBottle(view, 0.0, 300.0, kBearingMarginDeg, kDistanceMarginMm));
  // 土俵の中心方向でも、土俵の向こう側は落ちる
  const double beyond = field::bottleMaxMm(view, view.centerDeg) + kDistanceMarginMm + 1.0;
  assert(!field::maybeBottle(view, view.centerDeg, beyond, kBearingMarginDeg,
                             kDistanceMarginMm));
  // エコー無し(-1)は通さない
  assert(!field::maybeBottle(view, view.centerDeg, -1.0, kBearingMarginDeg, kDistanceMarginMm));

  std::printf(
      "test_sumo_field: OK（土俵 方位%.1f度±%.1f度 距離%.1fmm／ボトル %d 通り／"
      "緑エリアの余裕 最小 %.0fmm）\n",
      view.centerDeg, view.halfDeg, view.distanceMm, checked, worstMarginMm);
  return 0;
}
