#include "SonarJudgement.hpp"

namespace kait {

SonarJudgement::SonarJudgement(int32_t thresholdMm)
    : thresholdMm_(thresholdMm) {}

bool SonarJudgement::judge(RobotContext& ctx) {
    // ソナーの計測距離が閾値以下ならボトル検知と判定する
    return ctx.device.ultrasonicSensor.getDistance() <= thresholdMm_;
}

}  // namespace kait
