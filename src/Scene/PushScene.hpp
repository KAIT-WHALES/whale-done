#pragma once

#include "StepScene.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Judgement/LineJudgement.hpp"

namespace kait {

// ET相撲 手順6：ボトルを左側の黒ライン方向へ直線的に押し出す。黒線検知で終了する。
class PushScene : public StepScene {
public:
    struct Config {
        int power;
    };

    explicit PushScene(const Config& config, const char* label = "Sumo6_Push");

protected:
    void onOutcome(StepOutcome outcome, RobotContext& ctx) override;

private:
    enum Outcome : StepOutcome {
        kLineDetected = 1,
    };

    Config config_;
    StraightDriving driving_;
    LineJudgement guard_;
    Step step_;
};

}  // namespace kait
