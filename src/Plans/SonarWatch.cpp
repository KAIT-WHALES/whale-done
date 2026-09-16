// 旋回し続けながら、getRawPresence() の結果だけを出し続ける台本。
//
// 相撲の3_探索が実際に何を見ているかを、いちばん小さい形で確かめるためのもの。
// 止まる条件はエコーではなく時間だけなので、**検知しても止まらずに回り続ける**。
// 「ずっと あり のまま」なのか「ボトルの方向だけ あり」なのかが、そのまま目で見える。
//
// 使い方は doc/sonar-probe.md と同じ（app.cpp でこの台本だけを有効にして書き込む）。
// 角度や距離まで見たいときは src/Plans/SonarProbe.cpp のほうを使う。
#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// 旋回パワー。本番（src/Plans/Sumo.cpp の kScanPower）と同じ25にしてある。
// 回り出さないときはここを上げる（その場旋回は25あたりが動き出しの境目）
constexpr int kWatchSpinPower = 25;

// 回し続ける時間。これを過ぎたら止まる
constexpr double kWatchSec = 60.0;

// 何周期に1回出すか。8ms周期なので1だと毎秒125行。Bluetoothが詰まるなら増やす
constexpr int kPrintEvery = 1;
// ═════════════════════════════════════════════════════════════════

int g_tick = 0;

}  // namespace

void makeSonarWatchPlan(Plan& plan) {
  // 探索の向きは本番と同じ（Lコースなら左まわり、Rコースなら右まわり）
  const int spinPower = robot().leftCourse ? -kWatchSpinPower : kWatchSpinPower;

  plan.step("旋回してTRAWを見続ける")
      .onStart([] { g_tick = 0; })
      .spin(spinPower)
      .watch([] {
        if (++g_tick < kPrintEvery) {
          return;
        }
        g_tick = 0;
        robot().print("%s\n", robot().sonar.getRawPresence() ? "あり" : "なし");
      })
      .untilSec(kWatchSec);
}

}  // namespace kait
