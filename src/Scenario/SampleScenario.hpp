#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"
#include "../Context.hpp"

namespace kait {

/// フレームワークの使い方を示すサンプルシナリオ。
/// SceneRunner にスタブシーンを何個か積んで、シナリオ→シーンの実行管理だけを
/// 最小構成で示す（ET相撲固有のクラスには依存しない）。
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
