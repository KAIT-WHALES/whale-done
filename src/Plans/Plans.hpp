#pragma once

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
void makeGoalPlan(Plan& plan);        // ゴール（ガレージ）。相撲の終わりから始まる。必ず最後に足す

// makeBottleCarryPlan が確定させた、曲がった青線の本数。
// ET相撲がお団子へ戻る際に同じ本数だけ青線を数えて戻るのに使う想定（doc/delivery.md）。
int deliveryBlueLineCount();

}  // namespace kait
