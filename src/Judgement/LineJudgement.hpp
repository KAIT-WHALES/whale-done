#pragma once
#include "IJudgement.hpp"
#include <cstdint>

namespace kait {

// カラーセンサの反射光から黒ラインを検知したかを判定するクラス。
class LineJudgement : public IJudgement {
public:
    // thresholdOverrideが負の場合はCalibration.targetBrightnessを閾値として使用する
    explicit LineJudgement(int32_t thresholdOverride = -1);
    bool judge(RobotContext& ctx) override;

private:
    int32_t thresholdOverride_;
};

}  // namespace kait
