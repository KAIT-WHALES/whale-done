#include "Odometry.hpp"
#include "utility.hpp"
#include <cmath>

namespace kait {

Odometry::Odometry()
    : position_{0.0, 0.0, 0.0},
      prevLeftEncoder_(0),
      prevRightEncoder_(0),
      initialized_(false) {}

void Odometry::update(int32_t leftEncoder, int32_t rightEncoder, double gyroHeadingRad) {
    if (!initialized_) {
        // 初回呼び出し時はエンコーダの初期値を記録するのみ
        prevLeftEncoder_ = leftEncoder;
        prevRightEncoder_ = rightEncoder;
        initialized_ = true;
        return;
    }

    // エンコーダのカウント差分から移動距離を計算する
    // (モーターの回転角 / 360) * 車輪の円周
    double leftDelta = (leftEncoder - prevLeftEncoder_) * kMmPerCount;
    double rightDelta = (rightEncoder - prevRightEncoder_) * kMmPerCount;

    // 直進距離と旋回角度を計算する
    double distance = (leftDelta + rightDelta) / 2.0;
    // double dTheta = (rightDelta - leftDelta) / kTreadWidthMm;

    // 位置を更新する（移動中の方位変化を中間角度で近似）
    // double midHeading = position_.heading + dTheta / 2.0;
    // position_.x += distance * std::cos(midHeading);
    // position_.y += distance * std::sin(midHeading);
    // position_.heading += dTheta;

    // ジャイロだけ信用する
    gyroHeadingRad = utility::normalizeAngle(gyroHeadingRad);
    position_.x += distance * std::cos(gyroHeadingRad);
    position_.y += distance * std::sin(gyroHeadingRad);
    position_.heading = gyroHeadingRad;

    // エンコーダ値を保存する
    prevLeftEncoder_ = leftEncoder;
    prevRightEncoder_ = rightEncoder;
}

const Position& Odometry::getPosition() const {
    return position_;
}

void Odometry::reset() {
    position_ = {0.0, 0.0, 0.0};
    prevLeftEncoder_ = 0;
    prevRightEncoder_ = 0;
    initialized_ = false;
}

}  // namespace kait
