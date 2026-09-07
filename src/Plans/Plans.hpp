#pragma once

#include "../Plan.hpp"
#include "../Robot.hpp"  // 台本から robot() を使えるように

namespace kait {

// 難所ごとの台本。app.cpp がどれか1つを組み立てて走らせる。
void makeSamplePlan(Plan& plan);      // 書き方の見本
void makeArmTestPlan(Plan& plan);     // アームの動作確認
void makeRallyPlan(Plan& plan);       // ETラリー（doc/rally.md）

}  // namespace kait
