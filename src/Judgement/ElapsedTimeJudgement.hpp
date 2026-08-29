#pragma once
#include "IJudgement.hpp"
#include "../Calculation/Target.hpp"

namespace kait {

// 区間の開始地点から目標経過時間が過ぎたかを判定するクラス
// （例：探索の各停止区間でソナーを監視する時間）。
// reset() 後の最初の judge(ctx) 呼び出しで ctx.elapsedSec を基準点として遅延取得する。
class ElapsedTimeJudgement : public IJudgement {
public:
    explicit ElapsedTimeJudgement(const DurationTarget& target);
    bool judge(RobotContext& ctx) override;
    void reset() override;

private:
    const DurationTarget& target_;
    double startSec_;
    bool initialized_;
};

}  // namespace kait
