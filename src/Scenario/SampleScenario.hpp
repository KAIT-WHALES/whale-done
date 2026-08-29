#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"
#include "../Context.hpp"
#include "../Scene/BottleSearchScene.hpp"
#include "../Scene/BottlePositionCalculator.hpp"

namespace kait {

/// フレームワークの使い方を示すサンプルシナリオ。
/// SceneRunner を使って BottleSearchScene（判定パッケージ+走行パッケージを組み合わせた
/// 具象シーンの一例）を実行する。
class SampleScenario : public IScenario {
public:
    SampleScenario() = default;

    void onEnter(RobotContext& ctx) override;
    ScenarioStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    SceneRunner sceneRunner_;
    BottleDetection sampleDetection_;
    BottlePositionCalculator sampleCalculator_ {sampleDetection_};
};

}  // namespace kait
