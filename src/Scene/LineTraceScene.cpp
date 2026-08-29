#include "LineTraceScene.hpp"

namespace kait {

LineTraceScene::LineTraceScene(const Config& config, const char* label)
    : StepScene(label),
      config_(config),
      driving_(config_.power),
      distanceGuard_(distanceTarget_),
      step_(driving_) {
    step_.addGuard(distanceGuard_, kDistanceReached);
    addStep(step_);
}

void LineTraceScene::onSetup(RobotContext& ctx) {
    (void)ctx;
    distanceTarget_.set(config_.distanceMm);
}

void LineTraceScene::onOutcome(StepOutcome outcome, RobotContext& ctx) {
    (void)ctx;
    switch (outcome) {
        case kDistanceReached:
            finish(SceneStatus::Done);
            return;
    }
    finish(SceneStatus::Failed);
}

}  // namespace kait
