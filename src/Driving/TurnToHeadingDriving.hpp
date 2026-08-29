#pragma once
#include "IDriving.hpp"
#include "../Calculation/Target.hpp"

namespace kait {

// 目標の絶対角度に向けてその場旋回する走行クラス。
// PD制御で目標へ寄せる。目標から離れている間は最短方向へ旋回し続ける。
//
// target は判定（HeadingJudgement）と同じ実体を参照する。
// 「どこで止めるか」を走行クラス自身が判断すること（旧kCoastRadによる自己停止）は
// 廃止した。停止は Step が HeadingJudgement の成立を見て IDriving::stop() を呼ぶ、
// という1本の経路に統一する。
class TurnToHeadingDriving : public IDriving {
public:
    explicit TurnToHeadingDriving(const HeadingTarget& target, int turnPower = 20);
    void reset(RobotContext& ctx) override;
    void run(RobotContext& ctx) override;

private:
    void resetTurnState();

    const HeadingTarget& target_;
    int turnPower_;
    int turnSign_;
    double prevHeading_;
    bool havePrevHeading_;
};

}  // namespace kait
