#pragma once
#include "IDriving.hpp"

namespace kait {

// 目標の絶対角度に向けてその場旋回する走行クラス。
// PD制御で減速し、目標を通り過ぎたら逆旋回せず停止する。
// 終了判定はHeadingJudgementが行う。
class TurnToHeadingDriving : public IDriving {
public:
    explicit TurnToHeadingDriving(double targetHeadingRad = 0.0, int turnPower = 20);
    void inspection(RobotContext& ctx) override;
    void run(RobotContext& ctx) override;

    // 目標角度を動的に変更する
    void setTargetHeading(double targetHeadingRad);

private:
    void resetTurnState();

    double targetHeadingRad_;
    int turnPower_;
    int turnSign_;
    double prevHeading_;
    bool havePrevHeading_;
};

}  // namespace kait
