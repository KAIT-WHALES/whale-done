#include "Orchestrator.hpp"
#include "Context.hpp"

#include "app.h"
#include "kernel_cfg.h"

#include <libcpp/spike/ForceSensor.h>

// どうやらデストラクタを持つオブジェクトをstaticで生成すると、
// SPIKEが__dso__handleの参照を解決できないためリンクエラーが発生してしまうらしい
// なので、下のように__dso__handleを定義することで回避する。
// fyi:https://github.com/ETrobocon/etroboEV3/wiki/problem_and_coping
extern "C" {
  void __attribute__((weak)) _fini() {}
  void* __dso_handle __attribute__((weak)) = (void*)-1;
}

kait::Orchestrator orchestrator;

// センサインスタンスや競技情報を保持する構造体
kait::RobotContext* g_context = nullptr;

void main_task(intptr_t unused) {
  (void)unused;

  // スターター
  spikeapi::ForceSensor forceSensor(EPort::PORT_D);

  // デバイスのインスタンスを作成してRobotContextに入れる。
  kait::ColorSensor colorSensor;
  kait::GyroSensor gyroSensor;
  kait::MotorController motor;
  kait::Display hubDisplay;
  kait::Button hubButton;
  kait::UltrasonicSensor ultrasonicSensor;
  kait::Clock clock;

  // ボトルデリバリーでボトルを掴むアーム。
  // ⚠️ 接続ポートが未確定なので既定では生成していない。
  //    生成すると存在しないポートを触る可能性があり、起動時の挙動が不定になるため。
  //    実機のポートを確認したら次の2行を有効にする（既定は PORT_C）。
  //      static kait::ArmMotor armMotor(EPort::PORT_C);
  //      context.device.armMotor = &armMotor;
  //    armMotor は main_task 終了後も参照されるので static にすること。

  // 静的に確保することで main_task が終了した後も、コンテキストを保持できるようにする。
  // Device構造体に各デバイスの参照を格納し、RobotContextを初期化する。
  static kait::RobotContext context {
    0.008,
    0.0,
    { colorSensor, gyroSensor, motor, hubDisplay, hubButton, ultrasonicSensor, clock, nullptr }
  };
  // ポインタなので、contextのアドレスを渡してあげる(直接インスタンスは渡せない。)
  g_context = &context;

  // 輝度やコース選択などのキャリブレーション
  orchestrator.prepare(*g_context);
  // シナリオを組み立てる
  orchestrator.setUpScenario(*g_context);

  // フォースセンサーが押されるまで待機
  while (!forceSensor.isPressed(0.5f)) {
    dly_tsk(10);
  }

  // 周期ハンドラ起動
  sta_cyc(SOLUTION_TASK_CYC);

  // 経過時間をリセットする。
  context.device.clock.reset();
  // ジャイロの傾きを調整する
  context.device.gyroSensor.setTilt(51.0f);

  // main_taskを終了
  ext_tsk();
}

void solution_task(intptr_t unused) {
  (void)unused;

  // 競技終了(モーター等のデバイスの開放はisFinished()で行いたい。)
  if (orchestrator.isFinished()) {
    ext_tsk();
    return;
  }

  orchestrator.update(*g_context);

  ext_tsk();
}
