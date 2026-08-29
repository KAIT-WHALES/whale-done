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
  // ジャイロの方位角の符号を反転するか（heading増加=左旋回(CCW)が前提）。
  // 実機でその場左旋回時に heading が増えることを確認してから決める。既定は反転なし。
  bool invertGyroHeading {false};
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
