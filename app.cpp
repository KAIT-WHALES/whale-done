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

  // 静的に確保することで main_task が終了した後も、コンテキストを保持できるようにする。
  static kait::RobotContext context = { colorSensor, gyroSensor, motor, hubDisplay, hubButton, ultrasonicSensor, clock };
  // ポインタなので、contextのアドレスを渡してあげる(直接インスタンスは渡せない。)
  g_context = &context;

  // 輝度やコース選択などのキャリブレーション
  orchestrator.prepare(*g_context);

  // フォースセンサーが押されるまで待機
  while (!forceSensor.isPressed(0.5f)) {
    dly_tsk(10);
  }

  // 周期ハンドラ起動
  sta_cyc(SOLUTION_TASK_CYC);
  context.clock.reset();

  // main_taskを終了
  ext_tsk();
}

void solution_task(intptr_t unused) {
  (void)unused;

  // 競技終了(モーター等のデバイスの開放はisFinished()で行いたい。)
  if (orchestrator.isFinished()) {
    ext_tsk();
  }

  orchestrator.update(*g_context);

  ext_tsk();
}
