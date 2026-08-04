#pragma once

#include <string>

#include "Device/ColorSensor.hpp"
#include "Device/GyroSensor.hpp"
#include "Device/MotorController.hpp"
#include "Device/Display.hpp"
#include "Device/UltrasonicSensor.hpp"
#include "Device/Clock.hpp"
#include "Device/Button.hpp" // キャリブレーションでのみ使用するため、いるかどうか検討。

namespace kait {

struct RobotContext {
  ColorSensor& colorSensor;
  GyroSensor& gyroSensor;
  MotorController& motor;
  Display& hubDisplay;
  Button& hubButton;
  UltrasonicSensor& ultrasonicSensor;
  Clock& clock;
  FILE* fp;
  double deltaSec {0.008};

  // キャリブレーションで得られたパラメタ
  // 輝度値
  int BlackBrightness {0};
  int WhiteBrightness {60};
  int targetBrightness {30};
  
  // コース情報
  bool isLeftCourse {true};

  // シナリオ実行時の共有状態
  double elapsedSec {0.0};          // 競技開始からの経過時間（秒）
  std::string activeScenario;       // 現在実行中のシナリオ名（デバッグ・ログ用）
  std::string activeScene;          // 現在実行中のシーン名（デバッグ・ログ用）

  void calcThreshold(int blackBrightness, int whiteBrightness) {
    targetBrightness = (blackBrightness + whiteBrightness) / 2;
  }
};

}

