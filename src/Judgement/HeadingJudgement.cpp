#include "HeadingJudgement.hpp"
#include "../Calculation/utility.hpp"
#include <cmath>

namespace kait {

HeadingJudgement::HeadingJudgement(double targetHeadingRad, double toleranceRad)
    : targetHeadingRad_(targetHeadingRad), toleranceRad_(toleranceRad) {}

bool HeadingJudgement::judge(RobotContext& ctx) {
    double current = ctx.odometry.getPosition().heading;
    double diff = utility::normalizeAngle(targetHeadingRad_ - current);
    return std::abs(diff) <= toleranceRad_;
}

void HeadingJudgement::setTargetHeading(double targetHeadingRad) {
    targetHeadingRad_ = targetHeadingRad;
}

}  // namespace kait
