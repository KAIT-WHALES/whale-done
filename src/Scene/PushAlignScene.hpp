#pragma once

#include "StepScene.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Calculation/Target.hpp"

namespace kait {

// ET相撲 手順5：ボトルとの距離が接近距離に到達したあと、
// 押し出し方向が「コースの左側」になるようその場旋回する。
// 「左側」の絶対方位は L/R コースで反転するため、courseSign（L=+1, R=-1）を
// 掛けた courseSign * π/2 を目標にする。
class PushAlignScene : public StepScene {
public:
    struct Config {
        double toleranceRad;
        int turnPower;
        double courseSign;  // Lコース=+1.0, Rコース=-1.0
    };

    explicit PushAlignScene(const Config& config, const char* label = "Sumo5_PushAlign");

protected:
    void onSetup(RobotContext& ctx) override;
    void onOutcome(StepOutcome outcome, RobotContext& ctx) override;

private:
    enum Outcome : StepOutcome {
        kHeadingReached = 1,
    };

    Config config_;
    HeadingTarget target_;
    TurnToHeadingDriving driving_;
    HeadingJudgement guard_;
    Step step_;
};

}  // namespace kait
