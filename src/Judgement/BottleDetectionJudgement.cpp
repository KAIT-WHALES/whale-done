#include "BottleDetectionJudgement.hpp"

namespace kait {

BottleDetectionJudgement::BottleDetectionJudgement(const BottleSampler& sampler, int32_t thresholdMm)
    : sampler_(sampler), thresholdMm_(thresholdMm) {}

bool BottleDetectionJudgement::judge(RobotContext&) {
    const int32_t distance = sampler_.latestDistanceMm();
    return distance > 0 && distance <= thresholdMm_;
}

}  // namespace kait
