#include "app.h"
#include "Orchestrator.hpp"

#include "kernel_cfg.h"
#include <libcpp/spike/ForceSensor.h>

kait::Orchestrator orchestrator;
bool isInitial = true;

void main_task(intptr_t unused) {
  (void)unused;

  // スターター
  spikeapi::ForceSensor forceSensor(EPort::PORT_D);

  // 輝度やコース選択などのキャリブレーション
  orchestrator.prepare();

  // フォースセンサーが押されるまで待機
  while (!forceSensor.isPressed(0.5f)) {
    dly_tsk(10);
  }

  // 周期ハンドラ起動
  sta_cyc(SOLUTION_TASK_CYC);

  // main_taskを終了
  ext_tsk();
}

void solution_task(intptr_t unused) {
  (void)unused;

  // 競技終了(モーター等のデバイスの開放はisFinished()で行いたい。)
  if (orchestrator.isFinished()) {
    ext_tsk();
  }

  orchestrator.run();

  ext_tsk();
}
