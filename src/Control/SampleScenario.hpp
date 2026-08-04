#pragma once

#include "IScenario.hpp"
#include "SceneRunner.hpp"
#include "../Context.hpp"

namespace kait {

/// フレームワークの使い方を示すサンプルシナリオ。
/// SceneRunner を使って2つのスタブシーン（SceneA → SceneB）を順番に実行する。
/// 実際のモーター制御等は行わず、一定tick経過で Done を返すだけ。
class SampleScenario : public IScenario {
public:
    SampleScenario() = default;

    void onEnter(RobotContext& ctx) override;
    ScenarioStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    SceneRunner sceneRunner_;
};

}  // namespace kait
