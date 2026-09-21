// アプリの入口。
//
//   main_task     … 起動時に1回だけ。準備をして、スタートを待つ
//   solution_task … 周期タスク。8msごとに呼ばれ、台本を1周期ぶん進める
//
// 走らせ方を変えたいときは src/Plans/ の台本を編集する。ここは触らなくてよい。
#include "Calibration.hpp"
#include "Plan.hpp"
#include "Plans/Plans.hpp"
#include "Robot.hpp"

#include "app.h"
#include "kernel_cfg.h"

#include <libcpp/spike/ForceSensor.h>

// デストラクタを持つオブジェクトをstaticで生成すると、SPIKEが__dso_handleの参照を
// 解決できずリンクエラーになる。下の定義で回避する。
// fyi: https://github.com/ETrobocon/etroboEV3/wiki/problem_and_coping
extern "C" {
void __attribute__((weak)) _fini() {}
void* __dso_handle __attribute__((weak)) = (void*)-1;
}

kait::Plan plan;

void main_task(intptr_t unused) {
  (void)unused;

  // スタートボタンがわりのフォースセンサ
  spikeapi::ForceSensor forceSensor(EPort::PORT_D);

  // 走行体。main_taskが終わったあとも生き続けるようstaticで持つ。
  static kait::Robot theRobot;
  kait::setRobot(theRobot);

  // 明るさの測定とコース選択
  kait::calibrate();

  // 台本の組み立てはヒープ（実機は32KBしかない）を使う。足りなくなるとここで落ちるので、
  // 組み立ての前後の残りをログに出しておく（doc/design/memory.md）。
  // 「前」だけ出て「後」が出ないまま止まったら、ヒープ不足で落ちている。
  const int heapBeforePlan = kait::freeHeapBytes();
  kait::robot().print("ヒープ残り（台本の組み立て前）: %dバイト\n", heapBeforePlan);

  // 走らせる台本を組み立てる。別の難所を走らせたいならここを差し替える。
  // 続けて呼ぶと区間が後ろに足され、難所をつなげて走る。
  //  kait::makeSamplePlan(plan);
  //kait::makeLapPlan(plan);    // 団子の青で終わる
  //kait::makeBottleCarryPlan(plan); // ボトルの色のDZの本数目で止まる。
  kait::makeRallyPlan(plan);  // 団子の青で終わる
  //kait::makeRallyRightAnglePlan(plan);  // ラリーを直角だけで走る版（Rallyとどちらか一方だけ）
  //kait::makeSumoPlan(plan);   // 団子の青から始まり、左ラインで下流を向いて終わる
  //kait::makeGoalPlan(plan);   // 相撲の終わりからガレージへ。止まると競技が終わるので必ず最後
  //kait::makeCalibPlan(plan);  // 誤差の測定だけをする（doc/calibration.md）。ほかの台本と混ぜない

  const int heapAfterPlan = kait::freeHeapBytes();
  kait::robot().print("ヒープ残り（台本の組み立て後）: %dバイト（組み立てに%dバイト使った）\n",
                      heapAfterPlan, heapBeforePlan - heapAfterPlan);

  // フォースセンサが押されるまで待つ
  while (!forceSensor.isPressed(0.5f)) {
    dly_tsk(10);
  }

  // 周期ハンドラ起動
  sta_cyc(SOLUTION_TASK_CYC);

  theRobot.clock.reset();          // 経過時間をリセットする
  theRobot.gyro.setTilt(51.0f);    // ジャイロの傾きを調整する

  ext_tsk();
}

void solution_task(intptr_t unused) {
  (void)unused;

  if (plan.finished()) {
    ext_tsk();
    return;
  }

  kait::robot().update();  // センサを読んで計測値を更新する
  plan.tick();             // 台本を1周期ぶん進める

  ext_tsk();
}
