#pragma once

#include "../Plan.hpp"
#include "../Robot.hpp"  // 台本から robot() を使えるように

namespace kait {

// 難所ごとの台本。app.cpp がどれか1つを組み立てて走らせる。
void makeSamplePlan(Plan& plan);      // 書き方の見本
void makeArmTestPlan(Plan& plan);     // アームの動作確認
void makeBottleCarryPlan(Plan& plan); // ボトルデリバリー（doc/delivery.md）
void makeLapPlan(Plan& plan);         // 周回
void makeRallyPlan(Plan& plan);       // ETラリー（doc/rally.md）

// makeBottleCarryPlan が確定させた、曲がった青線の本数。
// ET相撲がお団子へ戻る際に同じ本数だけ青線を数えて戻るのに使う想定（doc/delivery.md）。
int deliveryBlueLineCount();

}  // namespace kait
