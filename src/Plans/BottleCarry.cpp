// ボトルデリバリーの台本。doc/delivery.md の動作シーケンスと1対1に対応する。
//
// 走る順番・調整値はこのファイルを上から読めば分かる。
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include <memory>

#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせるのはここだけ ═══════════════════════════════════════
// doc/delivery.md 冒頭の警告どおり、以下は動画から読み取った暫定値であり
// 実測値ではない。試走会で実測して差し替える前提。

// 1. アーム上げ
constexpr double kArmRaisedDeg = 60.0;
constexpr int kArmPower = 40;
constexpr double kArmRaiseTimeoutSec = 3.0;

// 2. ボトル色識別（アームを上げたまま直進する。ライントレースは不可）
constexpr int kPickupPower = 40;
constexpr int kArmHoldPower = 25;  // 直進中も上げ姿勢を保つための最低出力
constexpr double kPickupMaxMm = 400.0;
// 何tick続けて同じ色を見たら確定するかは src/Moves.cpp の kColorHits（青線の検知も同じ）

// 3. アーム下げ（機械的な0より少し押し込んでセンサを確実にコース面へ戻す）
constexpr double kArmLoweredDeg = -15.0;
constexpr double kArmLowerTimeoutSec = 4.0;

// 4. 運搬（青線を数えながらライントレースし、ボトルの色に応じた本数目で曲がる）
constexpr int kCarryPower = 40;
constexpr int kYellowLineCount = 2;
constexpr int kBlueLineCount = 3;
constexpr int kRedLineCount = 4;
constexpr int kFallbackLineCount = 2;  // 判別失敗時（デリバリー1点狙い）

// 4. ゾーンへ旋回・進入
constexpr double kZoneTurnDeg = 90.0;
constexpr int kZoneTurnPower = 40;
constexpr int kZoneEntryPower = 40;
constexpr double kZoneEntryMm = 150.0;

// 5. リリース後退
constexpr int kReleasePower = 40;
constexpr double kIgnoreLineBelowMm = 30.0;  // 後退直後はまだゾーン上にいるので黒線判定を無視する
constexpr double kMaxReleaseBackMm = 400.0;

// 6・7. 姿勢復帰・終了姿勢
constexpr int kFinishTurnPower = 40;

// 8. 停止
constexpr double kStopSec = 0.5;
// ═════════════════════════════════════════════════════════════════════

// 手順2で確定したボトルの色。確定しなければ None のまま（手順4はフォールバックの本数で曲がる）。
Color bottleColor = Color::None;

// ボトルの色から、曲がるべき青線の本数目を決める。
// 判別失敗（None・黒・白・緑）はデリバリー1点狙いで黄と同じ2本目に倒す。
int targetBlueLineCount(Color color) {
  switch (color) {
    case Color::Yellow: return kYellowLineCount;
    case Color::Blue:   return kBlueLineCount;
    case Color::Red:    return kRedLineCount;
    default:            return kFallbackLineCount;
  }
}

bool onBlackLine() {
  return robot().color.getReflection() <= robot().targetBrightness;
}

}  // namespace

// ET相撲がお団子へ戻る際に、同じ本数だけ青線を数えて戻るのに使う
// （Sumo.cpp 側の実装は今回のスコープ外）。
int deliveryBlueLineCount() {
  return targetBlueLineCount(bottleColor);
}

void makeBottleCarryPlan(Plan& plan) {
  // Lコース=+1 / Rコース=-1。ドロップゾーンへ曲がる向きに掛ける。
  const double side = robot().leftCourse ? 1.0 : -1.0;

  // ゾーンへ旋回する直前の向き。姿勢復帰(6)で戻す先として使う。
  auto preTurnDeg = std::make_shared<double>(0.0);

  // 1. アームを上げる。カラーセンサが前方（ボトル側）を向く。
  plan.step("1_アーム上げ")
      .armTo(kArmRaisedDeg, kArmPower)
      .untilSec(kArmRaiseTimeoutSec);

  // 2. アームを上げたまま直進し、前方のボトルの色を読む。
  //    アームが上がっている間はライントレースできないため直進で進む。
  //    armTo() は目標到達後に出力を止めてしまうので、ここでは使わず、
  //    駆動とアーム保持を1つの move() にまとめて書く。
  //    赤・青・黄のどれかが確定したら、その色を bottleColor に残して止まる。
  plan.step("2_ボトル色識別")
      .move([] {
        robot().motor.setPower(kPickupPower, kPickupPower);
        robot().motor.setArmPower(kArmHoldPower);
      })
      .untilColor({Color::Red, Color::Yellow, Color::Blue}, bottleColor)
      .untilMm(kPickupMaxMm);

  // 3. アームを下げてボトルを掴む。センサがコース面に戻る。
  plan.step("3_アーム下げ")
      .armTo(kArmLoweredDeg, kArmPower)
      .untilSec(kArmLowerTimeoutSec);

  // 4. 青線を数えながらライントレースし、ボトルの色に応じた本数目で止まる。
  plan.step("4_運搬")
      .lineTrace(kCarryPower)
      .untilColorCount(Color::Blue, [] { return targetBlueLineCount(bottleColor); });

  // 5. ドロップゾーンの方へ旋回する（L/Rコースで向きが反転する）。
  plan.step("5_ゾーンへ旋回")
      .onStart([preTurnDeg] { *preTurnDeg = robot().headingDeg; })
      .turnTo(side * kZoneTurnDeg, kZoneTurnPower);

  // 6. ボトルを置く位置まで前進する。
  plan.step("6_ゾーンへ前進")
      .straight(kZoneEntryPower)
      .untilMm(kZoneEntryMm);

  // 7. ボトルはその場に置いたまま、後退するだけで離れる。
  //    絶対制約：判定はリザルトポイント提示時なので、置いた後に触れて
  //    倒すと不成立になる。アームは動かさない。
  //    開始直後はまだゾーン上（黒線の外）にいるため、一定距離下がるまでは
  //    黒線判定を無視する（Sumo.cpp の kIgnoreLineBelowDeg と同じ考え方）。
  plan.step("7_リリース後退")
      .straight(-kReleasePower)
      .until([] { return robot().stepMm >= kIgnoreLineBelowMm && onBlackLine(); }, "黒線を再検知")
      .untilMm(kMaxReleaseBackMm);

  // 8. 後退で向いた向きと逆へその場旋回し、ライントレースへ復帰できる姿勢に戻す。
  plan.step("8_姿勢復帰")
      .turnTo([preTurnDeg] { return *preTurnDeg; }, kFinishTurnPower);

  // 9. 来た向きと逆（ガレージ側）へ180度その場旋回して向く。
  plan.step("9_終了姿勢")
      .turnTo([preTurnDeg] { return normalizeDeg(*preTurnDeg + 180.0); }, kFinishTurnPower);

  // 10. 結果を確認できるよう、その場で完全停止する。
  plan.step("10_停止")
      .stay()
      .untilSec(kStopSec);
}

}  // namespace kait
