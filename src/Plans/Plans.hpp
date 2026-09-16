#pragma once

#include <vector>

#include "../Plan.hpp"
#include "../Robot.hpp"  // 台本から robot() を使えるように

namespace kait {

// 難所ごとの台本。app.cpp が組み立てて走らせる。
// 同じ plan に続けて呼べば、区間が後ろに足されて難所をつなげて走る（ラリー→相撲など）。
void makeSamplePlan(Plan& plan);      // 書き方の見本
void makeArmTestPlan(Plan& plan);     // アームの動作確認
void makeBottleCarryPlan(Plan& plan); // ボトルデリバリー（doc/delivery.md）
void makeLapPlan(Plan& plan);         // 周回
void makeRallyPlan(Plan& plan);       // ETラリー（doc/rally.md）。団子の青で終わる
void makeSumoPlan(Plan& plan);        // ET相撲（doc/sumo.md）。団子の青から始まり、左ラインで下流を向いて終わる
void makeSonarProbePlan(Plan& plan);  // ET相撲の3_探索だけを確かめる検証用（doc/sonar-probe.md）。単体で走らせる
void makeSonarWatchPlan(Plan& plan);  // 旋回しながら getRawPresence() だけを出し続ける。単体で走らせる
void makeGoalPlan(Plan& plan);        // ゴール（ガレージ）。相撲の終わりから始まる。必ず最後に足す

// makeBottleCarryPlan が確定させた、曲がった青線の本数。
// ET相撲がお団子へ戻る際に同じ本数だけ青線を数えて戻るのに使う想定（doc/delivery.md）。
int deliveryBlueLineCount();

// ETラリーの当日のゲート配置（src/Plans/Rally.cpp の kGates）。
// tools/sim が地図にゲートを描くためだけに使う（台本自体はこれを使わない）。
// 脚の位置は gridToMm() と同じ、G1-1原点のラリー場ローカル座標[mm]（0〜1000）。
// 走らせていなくても分かる値（実機・シミュレータの状態に依存しない）なので、
// tools/sim/sim.py が既知の格子キャリブレーション（コース画像上の実座標）を足して地図に描く。
struct RallyGateView {
  double leg1X, leg1Y;    // ゲート（コの字）の脚の位置1（格子の1点）[mm]
  double leg2X, leg2Y;    // 脚の位置2（隣の格子点）[mm]
  int order;              // 通過順（1〜3）
  const char* colorName;  // "赤" 等
};
std::vector<RallyGateView> rallyGateViews(bool leftCourse);

}  // namespace kait
