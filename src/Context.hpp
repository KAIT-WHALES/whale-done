#pragma once

#include <string>

#include "Calculation/Odometry.hpp"
#include "Calculation/ColorClassifier.hpp"

#include "Device/ColorSensor.hpp"
#include "Device/GyroSensor.hpp"
#include "Device/MotorController.hpp"
#include "Device/Display.hpp"
#include "Device/UltrasonicSensor.hpp"
#include "Device/Clock.hpp"
#include "Device/Button.hpp" // キャリブレーションでのみ使用するため、いるかどうか検討。
#include "Device/ArmMotor.hpp"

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
  // アームは載っていない走行体もあるので、参照ではなくポインタで持つ。
  // nullptr のときアーム関連のシーンは自分をスキップする。
  // 使う場合は app.cpp でインスタンスを生成してここへアドレスを入れる。
  ArmMotor* armMotor {nullptr};
};

struct Calibration {
  int blackBrightness {0};
  int whiteBrightness {60};
  int targetBrightness {30};
  bool isLeftCourse {true};

  // 色判別のしきい値。青マーカーの実測値でここを更新する。
  // 色の検知がシナリオの区切りそのものなので、
  // 会場照明に合っていないと切り替えが起きない。
  ColorThresholds colorThresholds {};
  bool blueCalibrated {false};
  int32_t measuredBlueHue {0};
  int32_t measuredBlueSaturation {0};

  // 実測して埋めるHSVのしきい値。h/s/vをそれぞれ min〜max の範囲で持つ
  // （CalibratedColor、ColorClassifier.hpp参照）。
  // h: 0-359 [deg]（色相）, s: 0-100 [%]（彩度）, v: 0-100 [%]（明度）
  CalibratedColor targetHsv {};
};

// シナリオをまたいで引き継ぐ走行中の情報。
// ScenarioRunner はシナリオ間で何もリセットしないので、
// 前のシナリオが残した結果はここに置いて次へ渡す。
struct Mission {
  // デリバリーで何本目の青線まで行ってドロップしたか。
  // ET相撲が同じ本数だけ戻るために使う。
  int deliveryBlueLineCount {0};
  // 読み取ったキャリーボトルの色（ログと確認用）
  CourseColor bottleColor {CourseColor::Unknown};
};

struct Debug {
  std::string activeScenario;
  std::string activeScene;
  std::string activePhase;
  // シーンが Failed を返して走行を止めたときの理由。
  // 空でなければ「どこで何が起きて止まったか」を表す。
  std::string failureReason;
};

struct RobotContext {
  double deltaSec {0.008};       // 周期タスクの実行間隔（秒）
  double elapsedSec {0.0};       // 競技開始からの経過時間（秒）
  Device device;
  Calibration calibration;
  Mission mission;
  Debug debug;
  Odometry odometry;             // 自己位置推定
};

}
