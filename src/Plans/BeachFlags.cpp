// 書き方の一覧は src/Plan.hpp の先頭にある。
#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
constexpr int kStraightPower = 70; //進むときのパワー
constexpr double kStraightMaxSec = 60.0;  // ②の直進する秒数の最大
constexpr double kStraightMaxMm = 4000.0;  // ②の直進する距離の最大
constexpr double kTurnDeg = 180.0;    // 180度振り返るときの角度
constexpr int kScanPower = 40;
constexpr double kMaxScanDeg = 180.0;
constexpr int kApproachPower = 40;
constexpr double kApproachStopMm = 50.0;
constexpr double kApproachMaxMm = 200.0;
constexpr double kIgnoreLineBelowDeg = 20.0;  // 開始直後は黒線を無視する（まだ右ラインの上）
constexpr double kLineMarginDeg = 10.0;       // 回りきる直前も黒線を無視する
// ═════════════════════════════════════════════════════════════════
}  // namespace
auto touchedLine = [] {
    const double turned = std::abs(robot().stepDeg);
    return turned >= kIgnoreLineBelowDeg && turned <= kMaxScanDeg - kLineMarginDeg &&
           robot().onBlackLine();
  };
bool bottleFound = false;
void makeBeachFlagsPlan(Plan& plan) {
  const double side = robot().courseSign();  // Lコース=-1 / Rコース=+1。線対称なので符号を掛けるだけで両コースに対応できる。

  plan.step("1_逆転旋回する")
      .turnTo(kTurnDeg, 35, 9.0) 
      .untilDeg(kTurnDeg);
  plan.step("2_自律走行")
      .straight(kStraightPower)
      .untilMm(kStraightMaxMm)
      .untilSec(kStraightMaxSec);
  plan.step("3_超音波センサで計測する")
      .spin(kScanPower)
      .until(touchedLine, "黒線を踏んだ（未発見）")
      .untilNear(bottleFound)
      .untilDeg(kMaxScanDeg)
      .watch([] {
        robot().print("探索ログ: %s\n", robot().sonar.getRawPresence() ? "あり" : "なし");
      });
  plan.step("4_接近")
      .straight(kApproachPower)
      .untilClose(kApproachStopMm)
      .untilMm(kApproachMaxMm);
}

}  // namespace kait
