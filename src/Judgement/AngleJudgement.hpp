#pragma once
#include "IJudgement.hpp"

namespace kait {

// オドメトリのheadingが目標回転量に達したかを判定するクラス
class AngleJudgement : public IJudgement {
public:
    explicit AngleJudgement(double targetAngleRad);
    bool judge(RobotContext& ctx) override;
    void reset() override;

    // 目標角度を動的に変更する
    void setTargetAngle(double targetAngleRad);

private:
    double targetAngleRad_;   // 目標回転量 [rad]
    double startHeading_;     // 判定開始時のheading [rad]
    bool initialized_;
};

}  // namespace kait
