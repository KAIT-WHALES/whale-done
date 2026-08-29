#include "AngleJudgement.hpp"
#include "../Calculation/utility.hpp"
#include <cmath>

namespace kait {

AngleJudgement::AngleJudgement(double targetAngleRad)
    : targetAngleRad_(targetAngleRad),
      prevHeading_(0.0),
      accumulatedRad_(0.0),
      initialized_(false) {}

bool AngleJudgement::judge(RobotContext& ctx) {
    double currentHeading = ctx.odometry.getPosition().heading;

    if (!initialized_) {
        prevHeading_ = currentHeading;
        accumulatedRad_ = 0.0;
        initialized_ = true;
        return false;
    }

    // 最短角差分を積算する（±π境界を跨いでも 2π と誤検出しない）
    accumulatedRad_ += utility::normalizeAngle(currentHeading - prevHeading_);
    prevHeading_ = currentHeading;
    return std::abs(accumulatedRad_) >= std::abs(targetAngleRad_);
}

void AngleJudgement::reset() {
    initialized_ = false;
    prevHeading_ = 0.0;
    accumulatedRad_ = 0.0;
}

void AngleJudgement::setTargetAngle(double targetAngleRad) {
    targetAngleRad_ = targetAngleRad;
}

}  // namespace kait
