#include "Orchestrator.hpp"

namespace kait {

// デバイスのインスタンスをここでもつ
Orchestrator::Orchestrator() 
  : gyroSensor_(),
    // motor_(),
    colorSensor_(EPort::PORT_E),
    hubDisplay_(),
    hubButton_(),
    clock_(),
    fp_()
{}

void Orchestrator::prepare() {
  // シリアル通信の準備
  hubDisplay_.showChar('S'); // Serial
  while (1){
    ER err = serial_opn_por(SIO_BLUETOOTH_PORTID);
    fp_ = serial_open_newlib_file(SIO_BLUETOOTH_PORTID);
    if (err == E_OK && fp_ != nullptr) break;
  }
  hubDisplay_.showChar('C'); // Connected

  // 目標輝度の計算
  int BlackBrightness = -1;
  int WhiteBrightness = -1;
  bool blackCalibrated = false;
  bool whiteCalibrated = false;
  hubDisplay_.scrollText("MS", 100); // Mesuring Start
  fprintf(fp_, "輝度測定を開始します。\n");

  // 黒ラインの輝度測定
  hubDisplay_.showChar('B');
  fprintf(fp_, "黒ラインの上にセンサを配置してください。\n");
  fprintf(fp_, "左ボタンで黒の輝度を測定します(右ボタンで黒輝度を確定します)。\n");

  // 測定ループ
  while (1) {
    // 左ボタン押下待ち(測定開始待ち)
    if (hubButton_.isLeftPressed() && !blackCalibrated) {
      blackCalibrated = true;
      fprintf(fp_, "黒の輝度を測定中...\n");
    }

    // 左ボタンが押下されることで発火する
    if (blackCalibrated) {
      BlackBrightness = colorSensor_.getReflection();
      hubDisplay_.showNumber(BlackBrightness);
    }

    // 右ボタン押下待ち(測定終了待ち)
    if (hubButton_.isRightPressed() && blackCalibrated) {
      fprintf(fp_, "黒の輝度測定が終了しました。\n");
      fprintf(fp_, "黒の輝度: %d\n", BlackBrightness);
      break;
    }

    dly_tsk(10);
  }

  // 白ラインの輝度測定
  hubDisplay_.showChar('W');
  fprintf(fp_, "白ラインの上にセンサを配置してください。\n");
  fprintf(fp_, "左ボタンで白の輝度を測定します(右ボタンで白輝度を確定します)。\n");

  // 測定ループ
  while (1) {
    // 左ボタン押下待ち(測定開始待ち)
    if (hubButton_.isLeftPressed() && !whiteCalibrated) {
      whiteCalibrated = true;
      fprintf(fp_, "白の輝度を測定中...\n");
    }

    // 左ボタンが押下されることで発火する
    if (whiteCalibrated) {
      WhiteBrightness = colorSensor_.getReflection();
      hubDisplay_.showNumber(WhiteBrightness);
    }

    // 右ボタン押下待ち(測定終了待ち)
    if (hubButton_.isRightPressed() && whiteCalibrated) {
      fprintf(fp_, "白の輝度測定が終了しました。\n");
      fprintf(fp_, "白の輝度: %d\n", WhiteBrightness);
      break;
    }

    dly_tsk(10);
  }

  targetBrightness = (BlackBrightness + WhiteBrightness) / 2;
  fprintf(fp_, "輝度のキャリブレーションが完了しました。\n");
  fprintf(fp_, "目標輝度: %d\n", targetBrightness);
  hubDisplay_.scrollText("ME", 100); // Mesuring End
}

void Orchestrator::run() { }

bool Orchestrator::isFinished() {  }

} // namespace kait
