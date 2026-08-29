#pragma once
#include "IJudgement.hpp"
#include "../Scene/BottleObservation.hpp"
#include <cstdint>

namespace kait {

// 最新の計測結果が閾値以内かを判定する IJudgement 実装。
// 超音波センサーには直接アクセスせず、IBottleObservationSource のみを参照する。
// シーケンス番号で「同一計測結果の再判定」を防止する。
class BottleDetectionJudgement : public IJudgement {
public:
    BottleDetectionJudgement(const IBottleObservationSource& source,
                             int32_t thresholdMm);
    bool judge(RobotContext& ctx) override;
    void reset() override;

private:
    const IBottleObservationSource& source_;
    int32_t thresholdMm_;
    uint64_t consumedSequence_ {0};
};

}  // namespace kait