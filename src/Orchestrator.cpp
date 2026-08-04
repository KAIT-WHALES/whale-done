#include "Orchestrator.hpp"
#include "RobotContext.hpp"
#include "Control/SampleScenario.hpp"

#include <memory>

namespace kait {

Orchestrator::Orchestrator() {}

void Orchestrator::prepare(RobotContext& context) {
  // シリアル通信の準備
  context.hubDisplay.showChar('S'); // Serial
  while (1){
    if (serial_opn_por(SIO_BLUETOOTH_PORTID) == E_OK &&
        serial_open_newlib_file(SIO_BLUETOOTH_PORTID) != nullptr) 
    {
      context.fp = serial_open_newlib_file(SIO_BLUETOOTH_PORTID);
      break;
    }
  }
  context.hubDisplay.showChar('C'); // Connected

    // コース選択
  fprintf(context.fp, "コースを選択してください。\n");
  while (1) {
    if (context.hubButton.isLeftPressed()) {
      context.isLeftCourse = true;
      fprintf(context.fp, "左コースを選択しました。\n");
      context.hubDisplay.showChar('L'); // Left
    }
    if (context.hubButton.isRightPressed()) {
      context.isLeftCourse = false;
      fprintf(context.fp, "右コースを選択しました。\n");
      context.hubDisplay.showChar('R'); // Right
    }
    if (context.hubButton.isCenterPressed()) {
      fprintf(context.fp, "コース選択を確定しました。\n");
      context.hubDisplay.showChar(context.isLeftCourse ? 'L' : 'R'); // 確定したコースを表示
      break;
    }
    dly_tsk(10);
  }

  // 目標輝度の計算
  bool blackCalibrated = false;
  bool whiteCalibrated = false;
  context.hubDisplay.scrollText("MS", 100); // Mesuring Start
  fprintf(context.fp, "輝度測定を開始します。\n");

  // 黒ラインの輝度測定
  context.hubDisplay.showChar('B');
  fprintf(context.fp, "黒ラインの上にセンサを配置してください。\n");
  fprintf(context.fp, "左ボタンで黒の輝度を測定します(右ボタンで黒輝度を確定します)。\n");

  // 測定ループ
  while (1) {
    // 左ボタン押下待ち(測定開始待ち)
    if (context.hubButton.isLeftPressed() && !blackCalibrated) {
      blackCalibrated = true;
      fprintf(context.fp, "黒の輝度を測定中...\n");
    }

    // 左ボタンが押下されることで発火する
    if (blackCalibrated) {
      context.BlackBrightness = context.colorSensor.getReflection();
      context.hubDisplay.showNumber(context.BlackBrightness);
    }

    // 右ボタン押下待ち(測定終了待ち)
    if (context.hubButton.isRightPressed() && blackCalibrated) {
      fprintf(context.fp, "黒の輝度測定が終了しました。\n");
      fprintf(context.fp, "黒の輝度: %d\n", context.BlackBrightness);
      break;
    }

    dly_tsk(10);
  }

  // 白ラインの輝度測定
  context.hubDisplay.showChar('W');
  fprintf(context.fp, "白ラインの上にセンサを配置してください。\n");
  fprintf(context.fp, "左ボタンで白の輝度を測定します(右ボタンで白輝度を確定します)。\n");

  // 測定ループ
  while (1) {
    // 左ボタン押下待ち(測定開始待ち)
    if (context.hubButton.isLeftPressed() && !whiteCalibrated) {
      whiteCalibrated = true;
      fprintf(context.fp, "白の輝度を測定中...\n");
    }

    // 左ボタンが押下されることで発火する
    if (whiteCalibrated) {
      context.WhiteBrightness = context.colorSensor.getReflection();
      context.hubDisplay.showNumber(context.WhiteBrightness);
    }

    // 右ボタン押下待ち(測定終了待ち)
    if (context.hubButton.isRightPressed() && whiteCalibrated) {
      fprintf(context.fp, "白の輝度測定が終了しました。\n");
      fprintf(context.fp, "白の輝度: %d\n", context.WhiteBrightness);
      break;
    }

    dly_tsk(10);
  }

  context.calcThreshold(context.BlackBrightness, context.WhiteBrightness);
  fprintf(context.fp, "輝度のキャリブレーションが完了しました。\n");
  fprintf(context.fp, "目標輝度: %d\n", context.targetBrightness);
  context.hubDisplay.scrollText("ME", 100); // Mesuring End

  // シナリオの組み立て
  scenarioRunner_.addScenario(std::make_unique<SampleScenario>());
  scenarioRunner_.start(context);

  fprintf(context.fp, "シナリオの準備が完了しました。\n");
}

void Orchestrator::update(RobotContext& context) {
  scenarioRunner_.tick(context);
}

bool Orchestrator::isFinished() {
  return scenarioRunner_.finished();
}

} // namespace kait
