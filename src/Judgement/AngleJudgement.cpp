#include "AngleJudgement.hpp"
#include <cmath>

namespace kait {

AngleJudgement::AngleJudgement(const AngleTarget& target)
    : target_(target), startRotationRad_(0.0), initialized_(false) {}

bool AngleJudgement::judge(RobotContext& ctx) {
    if (!initialized_) {
        startRotationRad_ = ctx.odometry.totalRotationRad();
        initialized_ = true;
        return false;
    }

    double rotated = ctx.odometry.totalRotationRad() - startRotationRad_;
    return std::abs(rotated) >= std::abs(target_.angleRad);
}

void AngleJudgement::reset() {
    initialized_ = false;
    startRotationRad_ = 0.0;
}

}  // namespace kait
