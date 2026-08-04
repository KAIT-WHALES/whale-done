#include "ScenarioRunner.hpp"
#include "../Context.hpp"

namespace kait {

ScenarioRunner::ScenarioRunner(const ScenarioRunnerPolicy& policy)
    : policy_(policy) {}

void ScenarioRunner::addScenario(std::unique_ptr<IScenario> scenario) {
    scenarios_.push_back(std::move(scenario));
}

void ScenarioRunner::start(RobotContext& ctx) {
    currentIndex_ = scenarios_.empty() ? -1 : 0;
    entered_ = false;
    if (currentIndex_ >= 0) {
        ctx.activeScenario = "Scenario[0]";
    } else {
        ctx.activeScenario.clear();
    }
}

void ScenarioRunner::tick(RobotContext& ctx) {
    if (currentIndex_ < 0 || currentIndex_ >= static_cast<int>(scenarios_.size())) {
        return;
    }

    auto& scenario = scenarios_[currentIndex_];

    if (!entered_) {
        scenario->onEnter(ctx);
        entered_ = true;
    }

    const auto status = scenario->tick(ctx);
    if (status == ScenarioStatus::Running) {
        return;
    }

    scenario->onExit(ctx);

    if (!shouldAdvance(status)) {
        // 遷移条件を満たさない場合はシナリオを中断する。
        // 現状だとこのまま走行を終了する。
        currentIndex_ = static_cast<int>(scenarios_.size());
        entered_ = false;
        return;
    }

    ++currentIndex_;
    entered_ = false;

    if (currentIndex_ >= 0 && currentIndex_ < static_cast<int>(scenarios_.size())) {
        ctx.activeScenario = "Scenario[" + std::to_string(currentIndex_) + "]";
    } else {
        ctx.activeScenario.clear();
    }
}

bool ScenarioRunner::shouldAdvance(ScenarioStatus status) const {
    if (status == ScenarioStatus::Success) {
        return true;
    }
    if (status == ScenarioStatus::Skipped) {
        return policy_.continueOnSkipped;
    }
    if (status == ScenarioStatus::Failed) {
        return policy_.continueOnFailed;
    }
    return false;
}

bool ScenarioRunner::finished() const {
    return currentIndex_ >= static_cast<int>(scenarios_.size());
}

void ScenarioRunner::clear() {
    scenarios_.clear();
    currentIndex_ = -1;
    entered_ = false;
}

void ScenarioRunner::reset(RobotContext& ctx) {
    clear();
    ctx.activeScenario.clear();
    ctx.activeScene.clear();
}

}  // namespace kait
