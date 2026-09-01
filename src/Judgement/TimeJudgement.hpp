#pragma once
#include "IJudgement.hpp"

namespace kait {

// 経過時間が目標秒数に達したかを判定するクラス。
// reset() を呼んだ時点（＝シーンの開始時）を起点として計測する。
class TimeJudgement : public IJudgement {
public:
    explicit TimeJudgement(double targetSec);
    bool judge(RobotContext& ctx) override;
    void reset() override;

    // 目標秒数を動的に変更する
    void setTargetSec(double targetSec);

private:
    double targetSec_;
    double startSec_;
    bool initialized_;
};

}  // namespace kait
