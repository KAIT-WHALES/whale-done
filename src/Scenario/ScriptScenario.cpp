#include "ScriptScenario.hpp"

#include <cstdio>

namespace kait {

ScriptScenario::ScriptScenario(const char* name) : name_(name) {}

void ScriptScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = name_;

    // 台本は毎回組み立て直す。同じシナリオへ再度入っても前回の状態が残らない。
    script_.clear();
    runner_.clear();

    compose(script_, ctx);

    for (auto& entry : script_.entries()) {
        runner_.addScene(entry->build(), entry->label(), entry->skipCondition());
    }
    runner_.start(ctx);

    fprintf(ctx.device.fp, "[%s] onEnter (シーン数=%d)\n", name_,
            static_cast<int>(script_.entries().size()));
}

ScenarioStatus ScriptScenario::tick(RobotContext& ctx) {
    runner_.tick(ctx);

    if (runner_.aborted()) {
        return ScenarioStatus::Failed;
    }
    if (runner_.finished()) {
        return ScenarioStatus::Success;
    }
    return ScenarioStatus::Running;
}

void ScriptScenario::onExit(RobotContext& ctx) {
    fprintf(ctx.device.fp, "[%s] onExit\n", name_);
    runner_.reset(ctx);
    script_.clear();
    ctx.debug.activeScenario.clear();
    ctx.debug.activeScene.clear();
}

void ScriptScenario::reset() {
    runner_.clear();
    script_.clear();
}

}  // namespace kait
