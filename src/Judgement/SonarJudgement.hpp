#pragma once
#include "IJudgement.hpp"
#include <cstdint>

namespace kait {

// 超音波センサの計測距離が閾値以下かを判定するクラス
class SonarJudgement : public IJudgement {
public:
    explicit SonarJudgement(int32_t thresholdMm);
    bool judge(RobotContext& ctx) override;

private:
    int32_t thresholdMm_;
};

}  // namespace kait
