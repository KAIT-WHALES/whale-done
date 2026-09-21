// テストから差し替えられるよう、#pragma once ではなくガード名で守る
// （test/fake/Robot.hpp がこのガード名を先に定義して、偽物と入れ替わる）。
#ifndef KAIT_ROBOT_HPP
#define KAIT_ROBOT_HPP

#include <cstdint>
#include <cstdio>

#include "Color.hpp"
#include "Device/Button.hpp"
#include "Device/Clock.hpp"
#include "Device/ColorSensor.hpp"
#include "Device/Display.hpp"
#include "Device/GyroSensor.hpp"
#include "Device/MotorController.hpp"
#include "Device/UltrasonicSensor.hpp"

// SPIKE-RT (TOPPERS/ASP3) のヘッダが alignof をマクロとして定義すると
// C++標準ライブラリのテンプレートが壊れるため、ここで解除する。
#ifdef alignof
#undef alignof
#endif

// TOPPERS の t_stddef.h は true/false を int の 1/0 としてマクロ定義する（C++ ではキーワードなので
// #ifndef true をすり抜ける）。残すと「return false; と return a < b;」が混ざったラムダの
// 戻り値の型が int と bool で食い違い、台本の自作条件がビルドできなくなるので解除する。
#ifdef true
#undef true
#endif
#ifdef false
#undef false
#endif

namespace kait {

// 走行体そのもの。センサ・モータと、毎周期更新される計測値を持つ。
// 実機は1台しかないので、どこからでも robot() で触る。
struct Robot {
  // ── 部品 ───────────────────────────────────────────────
  ColorSensor color;
  GyroSensor gyro;
  MotorController motor;
  Display display;
  Button button;
  UltrasonicSensor sonar;
  Clock clock;
  FILE* log {nullptr};  // Bluetoothシリアル。ログは print() から出す

  // ── キャリブレーションで決まる値（src/Calibration.cpp が入れる） ──
  // 固定値を選んだ項目はCalibration.cppのkFixed...を使う。
  int blackBrightness {0};
  int whiteBrightness {60};
  int targetBrightness {30};  // 黒と白の中間。ライントレースと黒線検知の境目
  bool leftCourse {true};
  BlueWindow blueWindow {};  // 実機で測った青の判定窓（測るまでは無効）

  // ── 毎周期更新される計測値（台本からは読むだけ） ──────────
  double deltaSec {0.008};   // 周期タスクの間隔 [秒]
  double elapsedSec {0.0};   // 競技開始からの経過 [秒]
  double headingDeg {0.0};   // いまの向き [度]。前方が0度、左を向くと増える（-180〜180）
  double travelledMm {0.0};  // 起動からの走行距離 [mm]（バックしても減らない）
  // 起動からの前後の移動量 [mm]（前が+、後ろが-。左右の車輪の進んだ量の平均＝機体中心の動き）。
  // その場旋回では左右が打ち消し合って動かないはずの値なので、その場旋回中にこれが
  // 動いた量が「回転中心のズレ」そのものになる（src/Moves.cpp の spin / turnTo が見る）。
  double forwardMm {0.0};
  double rotatedDeg {0.0};   // 起動からの回転量 [度]（符号つき。180度を超えても積算する）

  // ── いまの区間が始まってからの進み具合（終了条件はここを見る） ──
  double stepMm {0.0};
  double stepDeg {0.0};
  double stepSec {0.0};

  // ── 台本から使う判定 ────────────────────────────────────
  bool onBlackLine();  // 黒線の上にいるか（黒と白の中間 targetBrightness より暗い）
  // Lコース=-1 / Rコース=+1。フィールドはLとRで線対称なので、向きにこの符号を掛けるだけで
  // 両コースに対応できる。
  // 戻り値が float なのは、台本が `const float side = robot().courseSign();` として
  // ラムダに捕まえるため。±1 は float で厳密だが、double のまま捕まえると実機の
  // std::function に収まらない（src/Plan.hpp の CaptureLimit）。
  float courseSign() const { return leftCourse ? -1.0f : 1.0f; }

  // いま入っている誤差の補正倍率（params/Robot.yml の kDistanceScale / kHeadingScale）。
  // 誤差の測定（src/Plans/Calib.cpp）が「どの倍率で測ったログか」を残すのに使う。
  double distanceScale() const;
  double headingScale() const;

  void update();     // 周期タスクから毎回呼ぶ。上の計測値を今の値にする
  // 最初のPlan更新前にアームを低出力で下限へ送り、0度にする。
  // 成功するまで一度だけ実行される。
  bool prepareForRun();
  void startStep();  // 区間の始まりで呼ぶ。step... を0に戻す
  void stop();       // 区間の終わりに呼ぶ。走行モータを止め、アームはいまの角度で保持する
  void print(const char* format, ...);  // Bluetoothシリアルへログを出す

 private:
  // update() が差分を取るために覚えておく値
  double prevHeadingDeg_ {0.0};  // ジャイロの生の値（headingDeg は補正後なので別に持つ）
  int32_t prevLeftCount_ {0};
  int32_t prevRightCount_ {0};
  bool initialized_ {false};
  double stepStartMm_ {0.0};
  double stepStartDeg_ {0.0};
  double stepStartSec_ {0.0};

  enum class PreparationState {
    NotStarted,
    Ready,
    Failed
  };
  PreparationState preparationState_ {PreparationState::NotStarted};
};

// 走行体は1台だけ。app.cpp が起動時に setRobot() で登録する。
Robot& robot();
void setRobot(Robot& r);

// 角度を -180〜180 に丸める
double normalizeDeg(double deg);

// いま一度に取れるいちばん大きい塊の大きさ [バイト]（256バイト刻みの概算）。
// 実機のヒープは32KBしかなく、台本の組み立て（std::function や文字列）はそこから取る。
// 足りなくなるとその場で落ちるので、組み立ての前後で残りを見られるようにしてある
// （doc/design/memory.md）。細切れになっているぶんは数に入らないので、残りは
// これ以上あることはあっても、これより少ないことはない。
int freeHeapBytes();

}  // namespace kait

#endif  // KAIT_ROBOT_HPP
