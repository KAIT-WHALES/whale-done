#include "ElapsedTimeJudgement.hpp"

namespace kait {

ElapsedTimeJudgement::ElapsedTimeJudgement(const DurationTarget& target)
    : target_(target), startSec_(0.0), initialized_(false) {}

bool ElapsedTimeJudgement::judge(RobotContext& ctx) {
    if (!initialized_) {
        startSec_ = ctx.elapsedSec;
        initialized_ = true;
        return false;
    }
    return (ctx.elapsedSec - startSec_) >= target_.seconds;
}

void ElapsedTimeJudgement::reset() {
    initialized_ = false;
    startSec_ = 0.0;
}

}  // namespace kait
