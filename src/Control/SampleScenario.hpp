#pragma once

#include "scenario/IScene.hpp"
#include "scenario/PhaseRunner.hpp"

namespace kait {

/// フレームワークの使い方を示すサンプルシーン。
/// PhaseRunner を使って2つのスタブフェーズ（PhaseA → PhaseB）を順番に実行する。
/// 実際のモーター制御等は行わず、一定tick経過で Done を返すだけ。
class SampleScene : public IScene {
public:
    SampleScene() = default;

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    PhaseRunner phaseRunner_;
};

}  // namespace kait
