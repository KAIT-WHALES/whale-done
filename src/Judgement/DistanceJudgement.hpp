#pragma once
#include "IJudgement.hpp"
#include "../Calculation/Target.hpp"

namespace kait {

// 走行距離が目標距離に達したかを判定するクラス。
// Odometry::travelledMm()（積算走行距離）を見るだけで、車輪定数などの演算は持たない
// （以前は Odometry と同じ計算をここでも再定義していた）。
// reset() 後の最初の judge(ctx) 呼び出しで、そのときの travelledMm() を基準点として
// 遅延取得する（reset() 自体には RobotContext が渡らないため）。
class DistanceJudgement : public IJudgement {
public:
    explicit DistanceJudgement(const DistanceTarget& target);
    bool judge(RobotContext& ctx) override;
    void reset() override;

private:
    const DistanceTarget& target_;
    double startTravelledMm_;
    bool initialized_;
};

}  // namespace kait
