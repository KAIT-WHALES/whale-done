#include "scenario/ScenarioRunner.hpp"
#include "Context.hpp"

namespace kait {

ScenarioRunner::ScenarioRunner(const ScenarioRunnerPolicy& policy)
    : policy_(policy) {}

void ScenarioRunner::addScene(std::unique_ptr<IScene> scene) {
    scenes_.push_back(std::move(scene));
}

void ScenarioRunner::start(RobotContext& ctx) {
    currentIndex_ = scenes_.empty() ? -1 : 0;
    entered_ = false;
    if (currentIndex_ >= 0) {
        ctx.activeScene = "Scene[0]";
    } else {
        ctx.activeScene.clear();
    }
}

void ScenarioRunner::tick(RobotContext& ctx) {
    if (currentIndex_ < 0 || currentIndex_ >= static_cast<int>(scenes_.size())) {
        return;
    }

    auto& scene = scenes_[currentIndex_];

    if (!entered_) {
        scene->onEnter(ctx);
        entered_ = true;
    }

    const auto status = scene->tick(ctx);
    if (status == SceneStatus::Running) {
        return;
    }

    scene->onExit(ctx);

    if (!shouldAdvance(status)) {
        currentIndex_ = static_cast<int>(scenes_.size());
        entered_ = false;
        return;
    }

    ++currentIndex_;
    entered_ = false;

    if (currentIndex_ >= 0 && currentIndex_ < static_cast<int>(scenes_.size())) {
        ctx.activeScene = "Scene[" + std::to_string(currentIndex_) + "]";
    } else {
        ctx.activeScene.clear();
    }
}

bool ScenarioRunner::shouldAdvance(SceneStatus status) const {
    if (status == SceneStatus::Success) {
        return true;
    }
    if (status == SceneStatus::Skipped) {
        return policy_.continueOnSkipped;
    }
    if (status == SceneStatus::Failed) {
        return policy_.continueOnFailed;
    }
    return false;
}

bool ScenarioRunner::finished() const {
    return currentIndex_ >= static_cast<int>(scenes_.size());
}

void ScenarioRunner::clear() {
    scenes_.clear();
    currentIndex_ = -1;
    entered_ = false;
}

void ScenarioRunner::reset(RobotContext& ctx) {
    clear();
    ctx.activeScene.clear();
    ctx.activePhase.clear();
}

}  // namespace kait
