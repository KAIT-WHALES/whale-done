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
// 白エリアと緑エリアの境目はコースデータから分かっているので、**緑エリアに落ちるエコーは捨てる**。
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
// 土俵の半径。コースPDFの実測は 183.8（直径367.5mm）だが、実機に合わせて広げてある。
// ⚠️ この値は判定には効かない（maybeBottle は緑エリアだけを見る）。効くのは
//    ログの表示と、test_sumo_field が「ボトルがありうる範囲」として総当たりする広さ。
constexpr double kRingRadiusMm = 200.8;
constexpr double kBottleRadiusMm = 32.5;      // 力士ボトルの半径（φ65mm。500mlペットボトル想定）
// 青マーカーから右ラインの終端まで（前）。ここがそのまま探索地点になるので、判定に直に効く。
// コースPDFと doc/team/工夫点_ソナー検証地点.md の実測は 247.5（＝147.6＋99.9）。
constexpr double kLineEndAheadMm = 200.5;
// 白エリアと緑エリアの境目。この向こうに装飾品が置かれる。
constexpr double kGreenAheadMm = 538.9;  // 青マーカーから緑エリアまで（前）
constexpr double kGreenSideMm = 747.6;   // 右ラインから緑エリアまで（横）
// ═══════════════════════════════════════════════════════════

// 探索地点（その場旋回の回転中心）から見た土俵。**判定には使わない**（下の maybeBottle は
// 緑エリアだけを見る）。ログと、コースデータが狂っていないかの確認（test_sumo_field）に使う。
struct RingView {
  double distanceMm;  // 回転中心から土俵の中心まで
  double centerDeg;   // 土俵の中心の方位（前が0度、探索でまわる向きが正）
  // ボトルの中心が入りうる方位の半角。規約5.15.1のボトルは土俵の任意の位置に置かれるが、
  // 土俵からはみ出せないので、中心は縁から ボトル半径 だけ内側までしか来ない。
  double halfDeg;
};

// centerAheadMm: 探索地点の回転中心が、青マーカーから何mm前にあるか
inline RingView ringFrom(double centerAheadMm) {
  const double side = kRingCenterSideMm;
  const double ahead = kRingCenterAheadMm - centerAheadMm;
  const double distanceMm = std::sqrt(side * side + ahead * ahead);
  return {distanceMm, std::atan2(side, ahead) * 180.0 / M_PI,
          std::asin((kRingRadiusMm - kBottleRadiusMm) / distanceMm) * 180.0 / M_PI};
}

// その方位で、白エリアと緑エリアの境目までソナーが何mmと読むか。当たらない方位は -1。
//
// その場旋回ではソナーは回転中心のまわりを半径 sonarAheadMm で回るが、向きも一緒に回るので
// 「回転中心から方位 θ へ伸ばした半直線」の上にソナーが乗り続ける。だから
// 回転中心からの距離 = ソナーの読み + sonarAheadMm として扱える。
inline double greenEdgeMm(double centerAheadMm, double sonarAheadMm, double bearingDeg) {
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
  return (best > 0.0) ? (best - sonarAheadMm) : -1.0;
}

// このエコーは力士ボトルでありうるか。**落とすのは緑エリアのものだけ**で、
// 白エリアの中に落ちるエコーは土俵の外でもそのまま通す（土俵の中だけに絞ると、
// 寸法や距離のわずかなずれで本物のボトルまで落ちてしまうため）。
//
//   farLimitMm より遠い    … どの方位でも落とす
//   方位 < minBearingDeg   … 落とす。そちらに土俵は無く、正面は白と緑の境目しか無い
//   方位 >= freeBearingDeg … 上の距離の上限だけ見る（緑エリアの境目は見ない）
//   その間                 … 緑エリアの境目の greenMarginMm 手前までなら通す
//
// bearingDeg : 探索で振った角度[度]（前が0度、探索でまわる向きが正）
// distanceMm : ソナーの読み[mm]。**コースと同じ実寸**に直してから渡すこと
inline bool maybeBottle(double centerAheadMm, double sonarAheadMm, double bearingDeg,
                        double distanceMm, double minBearingDeg, double freeBearingDeg,
                        double greenMarginMm, double farLimitMm) {
  if (distanceMm < 0.0 || distanceMm > farLimitMm) {
    return false;
  }
  if (bearingDeg < minBearingDeg) {
    return false;
  }
  if (bearingDeg >= freeBearingDeg) {
    return true;
  }
  const double green = greenEdgeMm(centerAheadMm, sonarAheadMm, bearingDeg);
  if (green < 0.0) {
    return true;  // その方位に緑エリアは無い
  }
  return distanceMm < green - greenMarginMm;
}

// ══ 緑エリアの障害物の面 ══════════════════════════════════════════════
// 上の maybeBottle と違い、ここは **コースの寸法を使わない**。障害物は不透明なので、
// その手前の面より奥には「障害物そのもの」か「その陰」しかない。面の位置は実機の
// ログが直に教えてくれるので、境目の寸法を持ち出す必要がない。
//
// ⚠️ ここに渡す距離は **ソナーの読みそのまま**（kRawToFieldMm を掛けない）。
//    面の値を実機のログから当てはめていて、そのログが読みの空間だから。
//    上の maybeBottle はコースの実寸で受け取る。混ぜないこと。
//
// 面は平ら1枚として、回転中心からの垂線 faceMm と、その垂線の向き tiltDeg で表す。
// ソナーのビームには幅があるので、垂線の足がビームに入っているあいだは最近点が
// 動かず、読みが平らになる。fmax(0, …) がその平らな部分をつくる。
//
// 当てはめは tools/greenfilter/greenfilter.py が出す。

// その方位で、障害物の手前の面をソナーが何mmと読むか。
inline double obstacleFaceMm(double sonarAheadMm, double bearingDeg, double faceMm,
                             double tiltDeg) {
  const double offRad = std::fmax(0.0, bearingDeg - tiltDeg) * M_PI / 180.0;
  return faceMm / std::cos(offRad) - sonarAheadMm;
}

// このエコーは緑エリアの障害物か。面の marginMm 手前より奥なら、そうとみなす。
// maxBearingDeg 以降には障害物が無いので、そこから先は何も落とさない。
inline bool isGreenObstacle(double sonarAheadMm, double bearingDeg, double rawDistanceMm,
                            double maxBearingDeg, double faceMm, double tiltDeg,
                            double marginMm) {
  if (bearingDeg >= maxBearingDeg) {
    return false;
  }
  return rawDistanceMm >= obstacleFaceMm(sonarAheadMm, bearingDeg, faceMm, tiltDeg) - marginMm;
}

}  // namespace sumofield
}  // namespace kait
