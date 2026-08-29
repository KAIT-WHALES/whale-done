#pragma once

#include "StepScene.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Calculation/Target.hpp"

namespace kait {

// ET相撲 手順2：走行体の向きが黒ラインと完全に平行（heading=0）になるように角度を調整する。
// heading=0 は「前方（灰色の円の方向）」の定義そのものなので、コースの左右に関わらず
// 目標は常に0.0で変わらない。
class PostureAlignScene : public StepScene {
public:
    struct Config {
        double toleranceRad;
        int turnPower;
    };

    explicit PostureAlignScene(const Config& config, const char* label = "Sumo2_PostureAlign");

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
