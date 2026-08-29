#pragma once
#include "IJudgement.hpp"
#include "../Calculation/Target.hpp"

namespace kait {

// Odometry::totalRotationRad()（積算回転量）が目標回転量に達したかを判定するクラス。
// ±π の折り返しを跨ぐ積算は Odometry 側の唯一の実装に任せ、ここでは差分を見るだけにする
// （以前は角度の積算をこのクラス自身が judge() の中で行っていた）。
// reset() 後の最初の judge(ctx) 呼び出しで基準点を遅延取得する。
class AngleJudgement : public IJudgement {
public:
    explicit AngleJudgement(const AngleTarget& target);
    bool judge(RobotContext& ctx) override;
    void reset() override;

private:
    const AngleTarget& target_;
    double startRotationRad_;
    bool initialized_;
};

}  // namespace kait
