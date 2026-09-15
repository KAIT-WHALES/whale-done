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

// 実際にライントレースしながら青マーカーを通過して観測した H/S/V の範囲。
// 中央に置いて静止測定する従来のキャリブレーションと違い、
// PIDが線の端を追いかける動きも含めて実測するための実験用フィールド。
//
// 青だけでなく、同じパスで見えた黒ラインの範囲も持つ。
// 「黒線の上か青線の上か」を分けるには、青がどこにいるかだけでは足りず、
// 黒がどこにいるかを知って、そのあいだに境界を引く必要があるため。
// （`src/Experiment/BlueEdgeCalibration.hpp` 参照）
struct BlueEdgeSample {
  bool valid {false};
  CalibratedColor blue {};   // 青マーカーの実測範囲（余裕を足す前）
  CalibratedColor black {};  // 同じパスで見えた黒ラインの実測範囲
  long blueSampleCount {0};
  long blackSampleCount {0};
  int passCount {0};  // 通過回数（複数回クロスした結果をまとめて1つにする）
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
  // 実測した青の生の範囲（余裕を足す前）。h/s/vそれぞれ min〜max を持つ。
  // 余裕込みの判定窓は colorThresholds.blue 側を見ること。
  CalibratedColor measuredBlue {};

  // 走行しながら実測した青のHSV（実験用）。
  BlueEdgeSample blueEdgeSample {};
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
