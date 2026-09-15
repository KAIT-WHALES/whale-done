// ゴール（ガレージ）の台本。
//
// 始まり：ET相撲の左ライン（ラップの終わりの青がある線）の上で、下流（ガレージ側）を向いている。
//         センサはLコースなら右エッジ側（Rコースは左エッジ側）にある（makeSumoPlan の終わり）。
// 終わり：ガレージの中で止まっている。フィニッシュは「走行体の一部がガレージ内で3秒完全停止」で、
//         成立と同時に競技が終わる（doc/detail/02_競技規約.md 5.14）。だから必ず最後に走らせる。
//
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
constexpr int kTracePower = 40;
// ponytail: 相撲で左ラインに着く位置から、ラップの終わりの青までの距離が未実測のための保険。
// 試走会で実測して差し替える。
constexpr double kToBlueMaxMm = 1000.0;
// ラップの終わりの青からガレージまで（およそ700mm）。
// ponytail: 線がガレージの手前で終わっていて、なぞり続けると曲がってしまうなら、
// 線の終わりまでのライントレースと、残りの直進の2区間に分ける。
constexpr double kBlueToGarageMm = 700.0;
constexpr double kFinishHoldSec = 5.0;  // 3秒完全停止＋余裕
// ═════════════════════════════════════════════════════════════════

}  // namespace

void makeGoalPlan(Plan& plan) {
  // Lコースは右エッジ、Rコースは左エッジをなぞる。下る途中で左ラインは
  // ET相撲の中央側（Lコースなら右下）へ分岐する（doc/sumo.md）ので、その反対側の縁を走る。
  const double side = robot().courseSign();  // Lコース=-1 / Rコース=+1

  // 1. ラップの終わりの青まで下る。ガレージまでの距離はここから測る。
  plan.step("G1_青まで")
      .lineTrace(kTracePower, side == -1.0 ? Edge::Right : Edge::Left)  // Lコースは右エッジ、Rコースは左エッジをなぞる
      .untilColor(Color::Blue)
      .untilMm(kToBlueMaxMm);

  // 2. 青からガレージまで進む。
  plan.step("G2_ガレージへ")
      .lineTrace(kTracePower, side == -1.0 ? Edge::Right : Edge::Left)  // Lコースは右エッジ、Rコースは左エッジをなぞる
      .untilMm(kBlueToGarageMm);

  // 3. ガレージの中で止まる。この区間が終わっても走行体は止まったままなので、
  //    ここは「3秒以上止まった」ことをログで確かめるためにある。
  plan.step("G3_停止")
      .stay()
      .untilSec(kFinishHoldSec);
}

}  // namespace kait
