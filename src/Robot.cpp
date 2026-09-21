#include "Robot.hpp"

#include <cstdarg>
#include <cmath>
#include <cstdlib>

extern "C" {
#include <kernel.h>
}

namespace kait {

namespace {

// ギアを傷めないよう、アーム原点合わせは低出力で行う。
constexpr int kArmHomingPower = 15;
constexpr int kArmHomingSampleMs = 20;
constexpr int kArmHomingStableMs = 200;
constexpr int kArmHomingTimeoutMs = 3000;
constexpr int kArmHomingMovementThresholdDeg = 1;

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
constexpr double kWheelDiameterMm = 56.0;  // 車輪の直径 [mm]
// エンコーダ1カウントあたりの進む距離 [mm]（SPIKEのモータは1回転=360カウント）
constexpr double kMmPerCount = kWheelDiameterMm * 3.14159265358979 / 360.0;

// ジャイロの符号。「その場で左に回すと headingDeg が増える」が前提。
// 実機で逆になっていたら true にする。
constexpr bool kInvertHeading = false;

// 実機の誤差の補正倍率（1.0 で無補正）。会場・タイヤの摩耗・床の摩擦で変わるので、
// 試走会のたびに測り直す。測り方と計算は `make calib`（doc/calibration.md）。
// 車輪が滑る・空転するぶん、同じカウント数でも実際に進む距離は毎回少しずれる。
// メジャーの実測距離 ÷ 走行体が表示した距離 を入れる（滑っていれば1.0未満になる）。
constexpr double kDistanceScale = 0.979092;
// ジャイロの角度も同じようにずれる。実測の回転角 ÷ 走行体が表示した回転量 を入れる。
constexpr double kHeadingScale =  1.018577;
// ═════════════════════════════════════════════════════════════════

Robot* g_robot = nullptr;

}  // namespace

Robot& robot() {
  // app.cpp が main_task の最初に setRobot() を呼ぶ。呼ぶ前に触ることはない。
  return *g_robot;
}

void setRobot(Robot& r) {
  g_robot = &r;
}

double normalizeDeg(double deg) {
  while (deg >= 180.0) deg -= 360.0;
  while (deg < -180.0) deg += 360.0;
  return deg;
}

double Robot::distanceScale() const {
  return kDistanceScale;
}

double Robot::headingScale() const {
  return kHeadingScale;
}

void Robot::update() {
  elapsedSec = clock.now();

  const float rawHeading = gyro.getHeading();
  const double heading = normalizeDeg(kInvertHeading ? -rawHeading : rawHeading);
  const int32_t leftCount = motor.getLeftEncoder();
  const int32_t rightCount = motor.getRightEncoder();

  if (!initialized_) {
    // 1回目は基準を覚えるだけ（前回値がないので差分が取れない）
    headingDeg = heading;
    prevHeadingDeg_ = heading;
    prevLeftCount_ = leftCount;
    prevRightCount_ = rightCount;
    initialized_ = true;
  } else {
    // 180度の折り返しをまたいでも正しく積算できるよう、前回との差分を丸めてから足す。
    // ジャイロの値そのものではなく差分の積み上げを向きにするのは、kHeadingScale で
    // 補正した角度を headingDeg（turnTo が見る向き）にも効かせるため。
    const double turnedDeg = normalizeDeg(heading - prevHeadingDeg_) * kHeadingScale;
    prevHeadingDeg_ = heading;
    rotatedDeg += turnedDeg;
    headingDeg = normalizeDeg(headingDeg + turnedDeg);

    const double movedMm =
        ((leftCount - prevLeftCount_) + (rightCount - prevRightCount_)) * 0.5 * kMmPerCount;
    travelledMm += std::abs(movedMm) * kDistanceScale;
    forwardMm += movedMm * kDistanceScale;
    prevLeftCount_ = leftCount;
    prevRightCount_ = rightCount;
  }

  stepMm = travelledMm - stepStartMm_;
  stepDeg = rotatedDeg - stepStartDeg_;
  stepSec = elapsedSec - stepStartSec_;
}

bool Robot::prepareForRun() {
  if (preparationState_ == PreparationState::Ready) {
    return true;
  }
  if (preparationState_ == PreparationState::Failed) {
    return false;
  }

  print(
      "アーム原点合わせ開始: 出力=-%d、最大時間=%dms\n",
      kArmHomingPower,
      kArmHomingTimeoutMs);

  int previousEncoder = motor.getArmEncoder();
  int stableMs = 0;
  motor.setArmPower(-kArmHomingPower);

  for (int elapsedMs = 0;
       elapsedMs < kArmHomingTimeoutMs;
       elapsedMs += kArmHomingSampleMs) {
    dly_tsk(kArmHomingSampleMs * 1000);

    const int currentEncoder = motor.getArmEncoder();
    const int movement = std::abs(currentEncoder - previousEncoder);
    if (movement <= kArmHomingMovementThresholdDeg) {
      stableMs += kArmHomingSampleMs;
    } else {
      stableMs = 0;
    }

    if (stableMs >= kArmHomingStableMs) {
      motor.setArmPower(0);
      motor.resetArmEncoder();
      preparationState_ = PreparationState::Ready;
      print(
          "アーム原点合わせ完了: 到達前=%d度、リセット後=0度\n",
          currentEncoder);
      return true;
    }
    previousEncoder = currentEncoder;
  }

  motor.setArmPower(0);
  preparationState_ = PreparationState::Failed;
  print("アーム原点合わせ失敗: 下限を検出できず走行を中止します。\n");
  return false;
}

void Robot::startStep() {
  stepStartMm_ = travelledMm;
  stepStartDeg_ = rotatedDeg;
  stepStartSec_ = elapsedSec;
  stepMm = 0.0;
  stepDeg = 0.0;
  stepSec = 0.0;
}

bool Robot::onBlackLine() {
  return color.getReflection() <= targetBrightness;
}

void Robot::stop() {
  motor.setPower(0, 0);
  motor.holdArm();
}

// いま一度に取れるいちばん大きい塊を二分探索で探す。
// 「取れるだけ取って数える」やり方にしないのは、数えている間だけヒープが空になり、
// その隙に他のタスク（Bluetoothシリアル）が取れなくなるため。1つ試しては返すだけなので、
// ヒープはほぼふさがらない。
int freeHeapBytes() {
  constexpr int kProbeMaxBytes = 64 * 1024;  // 実機のヒープ(32KB)より十分大きい
  constexpr int kStepBytes = 256;            // この刻みまで詰める
  int gotten = 0;                            // ここまでは取れた
  int failed = kProbeMaxBytes + kStepBytes;  // ここからは取れなかった
  while (failed - gotten > kStepBytes) {
    const int mid = gotten + (failed - gotten) / 2;
    void* block = std::malloc(static_cast<std::size_t>(mid));
    if (block != nullptr) {
      std::free(block);
      gotten = mid;
    } else {
      failed = mid;
    }
  }
  return gotten;
}

void Robot::print(const char* format, ...) {
  if (log == nullptr) {
    return;
  }
  va_list args;
  va_start(args, format);
  vfprintf(log, format, args);
  va_end(args);
}

}  // namespace kait
