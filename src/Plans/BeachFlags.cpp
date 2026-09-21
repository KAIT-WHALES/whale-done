// 書き方の一覧は src/Plan.hpp の先頭にある。
#include "Plans.hpp"

namespace kait {

namespace {

// 実機で合わせる値は params/BeachFlags.yml にある。
// 編集は make params（ブラウザ）か params/BeachFlags.yml を直接。下のヘッダは make build が作り直す。
#include "generated/BeachFlags.params.hpp"

}  // namespace

double bottleHeadingDeg = 0.0;  // 検知した瞬間の向き（次のstepで向き直るのに使う）
double stringMm = 0.0;  // 紐を離れた瞬間の travelledMm（ゴールまでの残り距離をここから測る）
void makeBeachFlagsPlan(Plan& plan) {
  // turnTo() は既定の許容誤差9度の内側に入った時点で終わるので、そのままだと最大9度
  // 向きがズレて終わる。あとの直進で寄せてもすぐには収まらないので、この旋回自体は
  // Rally.cppのkTurnToleranceDegと同じ考え方で許容誤差を絞り、着地で180度に近づける。
  plan.step("1_逆転旋回する")
      .turnTo(kReverseTurnDeg, kReverseTurnPower, kReverseTurnToleranceDeg)
      .untilDeg(kReverseTurnDeg);
  // turnTo は許容誤差（既定9度）の内側に入った時点で終わるため、そのまま直進が走り出しの
  // 向きを保つだけだと最大9度分のズレを引き継ぐ（doc/design/plan-guide.md）。turnTo と同じ
  // 目標角を渡し、.straightByBoth() で走行中もその向きへ寄せ続ける。
  plan.step("2_紐までの走行")
      .straightByBoth(kStraightPower, kReverseTurnDeg)
      .untilMm(kToStringMm);  // 紐の位置を記入
  plan.step("3_紐からの走行")
      .onStart([]{ stringMm = robot().travelledMm; })  // 紐からの走行距離を保持
      .straight(kSearchPower)
      .until([]{ return robot().travelledMm - stringMm >= kMaxFromStringMm; }, "紐からゴールまでの距離を走った")
      .untilNear()
      .watch([]{
        const bool present = robot().sonar.getRawPresence();
        if (present) {
          bottleHeadingDeg = robot().headingDeg;  // 検知している間の向きを保持し続ける
        }
      });
  plan.step("4_ボトルの方向に向き直る")
      .turnTo([] { return bottleHeadingDeg; });
  plan.step("5_ボトルに進む")
      .straight(kStraightPower)
      .until([]{ return robot().travelledMm - stringMm >= kMaxFromStringMm; },
              "紐からゴールまでの距離を走った");
  plan.step("6_ゴールする")
      .straight(kGoalApproachPower)
      .untilClose(kGoalStopMm)  // ボトルから指定距離で止まる
      .until([]{ return robot().travelledMm - stringMm >= kMaxFromStringMm; },
              "紐からゴールまでの距離を走った");
}

}  // namespace kait
