#pragma once

#include "ScriptScenario.hpp"

namespace kait {

/// シナリオの書き方を示すサンプル。新しくシナリオを作るときはこれをコピーする。
/// ET相撲固有のクラスには依存しない。
class SampleScenario : public ScriptScenario {
public:
    SampleScenario();

protected:
    void compose(Script& script, RobotContext& ctx) override;
};

}  // namespace kait
