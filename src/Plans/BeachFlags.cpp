// 書き方の一覧は src/Plan.hpp の先頭にある。
#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
constexpr int kStraightPower = 30; //進むときのパワー
constexpr double kStraightMaxSec = 60.0;  // ②の直進する秒数の最大
constexpr double kStraightMaxMm = 300.0;  // ②の直進する距離の最大
constexpr double kTurnDeg = 180.0;    // 180度振り返るときの角度
constexpr int kScanPower = 25;
constexpr double kMaxScanDeg = 180.0;
constexpr int kApproachPower = 40;
constexpr double kApproachStopMm = 50.0;
constexpr double kApproachMaxMm = 200.0;
// ═════════════════════════════════════════════════════════════════
}  // namespace

void makeBeachFlagsPlan(Plan& plan) {
  const double side = robot().courseSign();  // Lコース=-1 / Rコース=+1。線対称なので符号を掛けるだけで両コースに対応できる。

  plan.step("1_逆転旋回する")
      .turnTo(kTurnDeg, 35, 9.0) 
      .untilDeg(kTurnDeg);
  plan.step("2_自律走行")
      .straight(kStraightPower)
      .untilSec(kStraightMaxSec)
      .untilMm(kStraightMaxMm);
  plan.step("2_止まる")
      .stay()
      .untilSec(1.0);
  plan.step("3_超音波センサで計測する")
      .spin(kMaxScanDeg, 35, 9.0)  
      .untilNear()
      .untilDeg(kMaxScanDeg);
  plan.step("4_接近")
      .skipIf(notFound)
      .straight(kApproachPower)
      .untilClose(kApproachStopMm)
      .untilMm(kApproachMaxMm);
}

}  // namespace kait
