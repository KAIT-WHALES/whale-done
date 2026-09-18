#pragma once

// ET相撲(doc/sumo.md)のフィールド実寸と、「そのエコーは力士ボトルでありうるか」の判定。
// ロボットに触らない純粋な幾何計算だけを置く（src/Plans/RallyRoute.hpp と同じ立て付け）。
// Robot.hpp も Device/ も include しない（PCで make test から直に動かせるように）。
//
// ── なぜ要るか ────────────────────────────────────────────────
// 競技規約 5.2.1「コースの装飾」により、**コース上の緑色のエリアには実行委員会が装飾品
// （名産品やスポンサー看板など）を複数個所に設置する**。置かれ方は不定で、参加チームが
// リクエストすることはできない。団子の先端でその場旋回して見渡すと、ソナーは土俵の向こうの
// 緑エリアまで見通すので、この装飾品を「いちばん近い凹み」として拾ってしまうことがある
// （土俵の向こう端のボトルより、まっすぐ前の装飾品のほうが近い）。
// 土俵の位置はコースデータから分かっているので、**土俵の中にありえないエコーは捨てる**。
//
// ── 寸法の出どころ ──────────────────────────────────────────
// `_原典/コース/2026_competition_course_50pct_v0.3.pdf` のベクタデータを実測し、
// ファイル名の「50pct」表記から2倍したもの。doc/team/工夫点_ソナー検証地点.md が
// 土俵の直径を出したのと同じやり方・同じ値で、tools/sim/course/course.png（1画素=2mm）
// のコース座標とも一致する。**推定値**なので、難所組立図か本番コースデータが届いたら要校正。
//
// L/Rコースはフィールドが線対称なので、「探索でまわる向き」を正とすれば同じ値が使える
// （src/Plans/Sumo.cpp の scanBearing() が返す方位がその向き）。

#include <cmath>

namespace kait {
namespace sumofield {

// ══ コースの実寸（動かさない。コースデータが変わったときだけ直す） ══════════
// 基準は「団子の青マーカーの中心」。前＝黒ラインに沿って土俵側、横＝探索でまわる向き。
constexpr double kRingCenterSideMm = 248.1;   // 青マーカーから土俵の中心まで（横）
constexpr double kRingCenterAheadMm = 331.4;  // 青マーカーから土俵の中心まで（前）
constexpr double kRingRadiusMm = 183.8;       // 土俵の半径（直径367.5mm）
constexpr double kBottleRadiusMm = 32.5;      // 力士ボトルの半径（φ65mm。500mlペットボトル想定）
constexpr double kLineEndAheadMm = 247.5;     // 青マーカーから右ラインの終端まで（前）
// 白エリアと緑エリアの境目。この向こうに装飾品が置かれる。
constexpr double kGreenAheadMm = 538.9;  // 青マーカーから緑エリアまで（前）
constexpr double kGreenSideMm = 747.6;   // 右ラインから緑エリアまで（横）
// ═══════════════════════════════════════════════════════════

// 探索地点（その場旋回の回転中心）から見た土俵。
// 見るのは「力士ボトルの中心が入りうる円」＝土俵より ボトル半径ぶん 小さい円。
// 規約5.15.1 のとおりボトルは土俵の任意の位置に置かれるが、土俵からはみ出せないので
// 中心は縁から ボトル半径 だけ内側までしか来ない。
struct RingView {
  double distanceMm;    // 回転中心から土俵の中心まで
  double centerDeg;     // 土俵の中心の方位（前が0度、探索でまわる向きが正）
  double halfDeg;       // ボトル中心が入りうる方位の半角
  double radiusMm;      // ボトル中心が入りうる円の半径
  double sonarAheadMm;  // 回転中心からソナーまで（前が正）
};

// centerAheadMm: 探索地点の回転中心が、青マーカーから何mm前にあるか
// sonarAheadMm : 回転中心からソナーまでの距離[mm]
//
// その場旋回ではソナーは回転中心のまわりを半径 sonarAheadMm で回るが、向きも一緒に回るので
// 「回転中心から方位 θ へ伸ばした半直線」の上にソナーが乗り続ける。だから
// 回転中心からの距離 = ソナーの読み + sonarAheadMm として扱える。
inline RingView ringFrom(double centerAheadMm, double sonarAheadMm) {
  const double side = kRingCenterSideMm;
  const double ahead = kRingCenterAheadMm - centerAheadMm;
  const double distanceMm = std::sqrt(side * side + ahead * ahead);
  const double radiusMm = kRingRadiusMm - kBottleRadiusMm;
  return {distanceMm, std::atan2(side, ahead) * 180.0 / M_PI,
          std::asin(radiusMm / distanceMm) * 180.0 / M_PI, radiusMm, sonarAheadMm};
}

// その方位で、力士ボトルが返しうるソナーの読みの最大[mm]。
// ＝ ボトル中心が入りうる円を突き抜ける点まで － ボトル半径（手前の面を見るので）
//    － ソナーの前出し。方位が円から外れているときは接線の足（＝その方位でいちばん近づく点）で測る。
inline double bottleMaxMm(const RingView& view, double bearingDeg) {
  const double phi = (bearingDeg - view.centerDeg) * M_PI / 180.0;
  const double along = view.distanceMm * std::cos(phi);
  const double across = view.distanceMm * std::sin(phi);
  const double half2 = view.radiusMm * view.radiusMm - across * across;
  const double half = (half2 > 0.0) ? std::sqrt(half2) : 0.0;
  return along + half - kBottleRadiusMm - view.sonarAheadMm;
}

// このエコーは力士ボトルでありうるか。
//
// bearingDeg   : 探索で振った角度[度]（前が0度、探索でまわる向きが正）
// distanceMm   : ソナーの読み[mm]。**コースと同じ実寸**に直してから渡すこと
// bearingMarginDeg / distanceMarginMm : 実機のずれを見込む余裕（呼ぶ側で決める）
//
// 手前側は見ない。土俵より手前には何も置かれていないので、切っても得るものが無く、
// ソナーが近めに読んだときにボトルを捨ててしまうだけになる。
inline bool maybeBottle(const RingView& view, double bearingDeg, double distanceMm,
                        double bearingMarginDeg, double distanceMarginMm) {
  if (distanceMm < 0.0) {
    return false;
  }
  if (std::abs(bearingDeg - view.centerDeg) > view.halfDeg + bearingMarginDeg) {
    return false;  // その方位に土俵は無い
  }
  return distanceMm <= bottleMaxMm(view, bearingDeg) + distanceMarginMm;
}

// 参考：その方位で緑エリア（白との境目）までソナーが何mmと読むか。
// 当たらない方位は -1。テストと見積もりに使う（台本は使わない）。
inline double greenEdgeMm(const RingView& view, double centerAheadMm, double bearingDeg) {
  const double rad = bearingDeg * M_PI / 180.0;
  const double ahead = std::cos(rad);
  const double side = std::sin(rad);
  double best = -1.0;
  if (ahead > 1e-9) {
    best = (kGreenAheadMm - centerAheadMm) / ahead;
  }
  if (side > 1e-9) {
    const double d = kGreenSideMm / side;
    if (best < 0.0 || d < best) {
      best = d;
    }
  }
  return (best > 0.0) ? (best - view.sonarAheadMm) : -1.0;
}

}  // namespace sumofield
}  // namespace kait
