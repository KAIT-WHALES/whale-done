#include "BottleDetectionJudgement.hpp"

namespace kait {

BottleDetectionJudgement::BottleDetectionJudgement(
    const IBottleObservationSource& source, int32_t thresholdMm)
    : source_(source), thresholdMm_(thresholdMm) {}

bool BottleDetectionJudgement::judge(RobotContext&) {
    const auto& observation = source_.latestObservation();

    // 同じ計測結果を複数回検知した扱いにしない
    if (observation.sequence == consumedSequence_) {
        return false;
    }
    consumedSequence_ = observation.sequence;

    return observation.valid &&
           observation.distanceMm > 0 &&
           observation.distanceMm <= thresholdMm_;
}

void BottleDetectionJudgement::reset() {
    consumedSequence_ = 0;
}

}  // namespace kait