#pragma once
#include "IJudgement.hpp"

namespace kait {

// オドメトリのheadingが目標回転量に達したかを判定するクラス。
// ±π の折り返しを跨いでも回転量を積算できるよう、tick間の最短差分を足し込む。
class AngleJudgement : public IJudgement {
public:
    explicit AngleJudgement(double targetAngleRad);
    bool judge(RobotContext& ctx) override;
    void reset() override;

    // 目標角度を動的に変更する
    void setTargetAngle(double targetAngleRad);

private:
    double targetAngleRad_;   // 目標回転量 [rad]
    double prevHeading_;      // 前回tickのheading [rad]
    double accumulatedRad_;   // 開始時からの積算回転量 [rad]
    bool initialized_;
};

}  // namespace kait
