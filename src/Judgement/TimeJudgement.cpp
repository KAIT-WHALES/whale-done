#include "TimeJudgement.hpp"

namespace kait {

TimeJudgement::TimeJudgement(double targetSec)
    : targetSec_(targetSec),
      startSec_(0.0),
      initialized_(false) {}

bool TimeJudgement::judge(RobotContext& ctx) {
    if (!initialized_) {
        // 初回呼び出し時の経過時間を起点として記録する
        startSec_ = ctx.elapsedSec;
        initialized_ = true;
        return false;
    }

    return (ctx.elapsedSec - startSec_) >= targetSec_;
}

void TimeJudgement::reset() {
    initialized_ = false;
    startSec_ = 0.0;
}

void TimeJudgement::setTargetSec(double targetSec) {
    targetSec_ = targetSec;
}

}  // namespace kait
