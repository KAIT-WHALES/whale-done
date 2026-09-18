#include "Robot.hpp"

#include <cstdarg>
#include <cmath>

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
constexpr double kWheelDiameterMm = 56.0;  // 車輪の直径 [mm]
// エンコーダ1カウントあたりの進む距離 [mm]（SPIKEのモータは1回転=360カウント）
constexpr double kMmPerCount = kWheelDiameterMm * 3.14159265358979 / 360.0;

// ジャイロの符号。「その場で左に回すと headingDeg が増える」が前提。
// 実機で逆になっていたら true にする。
constexpr bool kInvertHeading = false;

// 黒線とみなす明るさの余裕。キャリブレーションで測った黒（blackBrightness）から
// この値ぶん明るいところまでを黒線とする。
// 黒と白の中点（targetBrightness）を境目にすると緩すぎて、色マーカー・灰色の円の輪郭・
// 影でも成立してしまう（彩度の高い色は反射光では暗く出る）。中点はライントレースの
// 目標値としてそのまま使い、黒線検知だけをこの余裕で絞る。
// 黒線を踏んでも止まらないなら上げ、線でない所で止まるなら下げる。
constexpr int kBlackLineMargin = 10;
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

void Robot::update() {
  elapsedSec = clock.now();

  const float rawHeading = gyro.getHeading();
  const double heading = normalizeDeg(kInvertHeading ? -rawHeading : rawHeading);
  const int32_t leftCount = motor.getLeftEncoder();
  const int32_t rightCount = motor.getRightEncoder();

  if (!initialized_) {
    // 1回目は基準を覚えるだけ（前回値がないので差分が取れない）
    headingDeg = heading;
    prevLeftCount_ = leftCount;
    prevRightCount_ = rightCount;
    initialized_ = true;
  } else {
    // 180度の折り返しをまたいでも正しく積算できるよう、前回との差分を丸めてから足す
    rotatedDeg += normalizeDeg(heading - headingDeg);
    headingDeg = heading;

    const double movedMm =
        ((leftCount - prevLeftCount_) + (rightCount - prevRightCount_)) * 0.5 * kMmPerCount;
    travelledMm += std::abs(movedMm);
    prevLeftCount_ = leftCount;
    prevRightCount_ = rightCount;
  }

  stepMm = travelledMm - stepStartMm_;
  stepDeg = rotatedDeg - stepStartDeg_;
  stepSec = elapsedSec - stepStartSec_;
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
  return color.getReflection() <= blackBrightness + kBlackLineMargin;
}

void Robot::stop() {
  motor.setPower(0, 0);
  motor.holdArm();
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
