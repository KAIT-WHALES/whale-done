// 周回の台本。黒線をなぞって走り、最初の青マーカーで止まる。
//
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
constexpr int kTracePower = 30;
constexpr double kLapMaxSec = 60.0;  // 青マーカーが見つからなくても、ここで止まる保険
constexpr double kDigDeg = -90.0;    // 逆転旋回の角度。実測値
// ═════════════════════════════════════════════════════════════════
}  // namespace

void makeLapPlan(Plan& plan) {
  const double side = robot().courseSign();  // Lコース=-1 / Rコース=+1。線対称なので符号を掛けるだけで両コースに対応できる。

  plan.step("1_ライントレース")
      .lineTrace(kTracePower, side == -1.0 ? Edge::Left : Edge::Right)  // Lコースは左エッジ、Rコースは右エッジをなぞる
      .untilColor(Color::Blue)  // 本命：青マーカーを見つけたら止まる
      .untilSec(kLapMaxSec)     // 保険：見つからなくても止まる
      .watch([] {
        // 黒線を誤検知して止まる場合があるため、常にHSV値をログに出す。
        ColorSensor::HSV hsv;
        robot().color.getHSV(hsv);
        robot().print("h: %d, s: %d, v: %d\n", hsv.h, hsv.s, hsv.v);
      });
  plan.step("2_止まる")
      .stay()
      .untilSec(1.0);
  plan.step("3_逆転旋回する")
      .turnTo(kDigDeg, 35, 9.0) 
      .untilDeg(kDigDeg);
  plan.step("4_止まる")
      .stay()
      .untilSec(1.0);
  plan.step("5_自律走行")
      .straight(kTracePower)
      .untilSec(3.0);
}

}  // namespace kait
