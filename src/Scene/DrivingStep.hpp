#pragma once

#include "../Driving/IDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "../Judgement/IJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"

namespace kait {

// 判定が成立したら true。未成立なら走行して false。
inline bool driveUntil(IDriving& driving, IJudgement& judgement, RobotContext& ctx) {
    if (judgement.judge(ctx)) {
        return true;
    }
    driving.run(ctx);
    return false;
}

// 目標絶対角度を走行と判定の両方へ一度に設定する。
inline void setHeadingTarget(TurnToHeadingDriving& driving,
                             HeadingJudgement& judgement,
                             double targetHeadingRad) {
    driving.setTargetHeading(targetHeadingRad);
    judgement.setTargetHeading(targetHeadingRad);
}

}  // namespace kait
