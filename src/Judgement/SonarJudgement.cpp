#include "SonarJudgement.hpp"

namespace kait {

SonarJudgement::SonarJudgement(int32_t thresholdMm)
    : thresholdMm_(thresholdMm) {}

bool SonarJudgement::judge(RobotContext& ctx) {
    // 負値は未計測/エラー（SPIKEは検知失敗時に-1を返す）なので無視する
    const int32_t distanceMm = ctx.device.ultrasonicSensor.getDistance();
    if (distanceMm <= 0) {
        return false;
    }
    return distanceMm <= thresholdMm_;
}

}  // namespace kait
