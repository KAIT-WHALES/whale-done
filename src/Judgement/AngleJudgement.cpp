#include "AngleJudgement.hpp"
#include <cmath>

namespace kait {

AngleJudgement::AngleJudgement(double targetAngleRad)
    : targetAngleRad_(targetAngleRad),
      startHeading_(0.0),
      initialized_(false) {}

bool AngleJudgement::judge(RobotContext& ctx) {
    double currentHeading = ctx.odometry.getPosition().heading;

    if (!initialized_) {
        // 判定開始時のheadingを記録する
        startHeading_ = currentHeading;
        initialized_ = true;
        return false;
    }

    // 開始時からの回転量が目標角度に達したか判定する
    double rotated = std::abs(currentHeading - startHeading_);
    return rotated >= std::abs(targetAngleRad_);
}

void AngleJudgement::reset() {
    initialized_ = false;
    startHeading_ = 0.0;
}

void AngleJudgement::setTargetAngle(double targetAngleRad) {
    targetAngleRad_ = targetAngleRad;
}

}  // namespace kait
