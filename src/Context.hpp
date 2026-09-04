#pragma once

#include <string>

#include "Calculation/Odometry.hpp"

#include "Device/ColorSensor.hpp"
#include "Device/GyroSensor.hpp"
#include "Device/MotorController.hpp"
#include "Device/Display.hpp"
#include "Device/UltrasonicSensor.hpp"
#include "Device/Clock.hpp"
#include "Device/Button.hpp" // キャリブレーションでのみ使用するため、いるかどうか検討。

// SPIKE-RT (TOPPERS/ASP3) のヘッダで alignof マクロが定義されると
// C++標準ライブラリのテンプレートインスタンス化時にエラーになるため解除する
#ifdef alignof
#undef alignof
#endif
namespace kait {

struct Device {
  ColorSensor& colorSensor;
  GyroSensor& gyroSensor;
  MotorController& motor;
  Display& hubDisplay;
  Button& hubButton;
  UltrasonicSensor& ultrasonicSensor;
  Clock& clock;
  FILE* fp;
};

struct Calibration {
  int blackBrightness {0};
  int whiteBrightness {60};
  int targetBrightness {30};
  bool isLeftCourse {true};

  // 実測して埋めるHSVしきい値。ColorSensor::HSV { h, s, v } の3値のみ。
  // h: 0-359 [deg]（色相）, s: 0-100 [%]（彩度）, v: 0-100 [%]（明度）
  ColorSensor::HSV targetHsv {0, 0, 0};
};

struct Debug {
  std::string activeScenario;
  std::string activeScene;
  std::string activePhase;
};

struct RobotContext {
  double deltaSec {0.008};       // 周期タスクの実行間隔（秒）
  double elapsedSec {0.0};       // 競技開始からの経過時間（秒）
  Device device;
  Calibration calibration;
  Debug debug;
  Odometry odometry;             // 自己位置推定
};

}
