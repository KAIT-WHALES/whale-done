#pragma once

#include <string>

#include "ColorSensor.hpp"
#include "GyroSensor.hpp"
#include "MotorController.hpp"
#include "Display.hpp"
#include "UltrasonicSensor.hpp"
#include "Clock.hpp"
#include "Button.hpp" // キャリブレーションでのみ使用するため、いるかどうか検討。

using namespace kait;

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
  std::string activeScene;          // 現在実行中のシーン名（デバッグ・ログ用）
  std::string activePhase;          // 現在実行中のフェーズ名（デバッグ・ログ用）

  void calcThreshold(int blackBrightness, int whiteBrightness) {
    targetBrightness = (blackBrightness + whiteBrightness) / 2;
  }
};
