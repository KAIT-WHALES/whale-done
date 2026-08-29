#include "HeadingJudgement.hpp"
#include "../Calculation/utility.hpp"
#include <cmath>

namespace kait {

HeadingJudgement::HeadingJudgement(const HeadingTarget& target) : target_(target) {}

bool HeadingJudgement::judge(RobotContext& ctx) {
    double current = ctx.odometry.getPosition().heading;
    double diff = utility::normalizeAngle(target_.headingRad - current);
    return std::abs(diff) <= target_.toleranceRad;
}

}  // namespace kait
