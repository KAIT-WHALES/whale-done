#include "StepScene.hpp"
#include <cstdio>

namespace kait {

StepScene::StepScene(const char* label)
    : label_(label), stepCount_(0), currentStep_(0), pendingStatus_(SceneStatus::Running) {}

void StepScene::addStep(Step& step) {
    if (stepCount_ >= kMaxSteps) {
        return;
    }
    steps_[stepCount_] = &step;
    ++stepCount_;
}

void StepScene::goTo(int index, RobotContext& ctx) {
    if (index < 0 || index >= stepCount_) {
        return;
    }
    currentStep_ = index;
    steps_[currentStep_]->begin(ctx);
}

void StepScene::finish(SceneStatus status) {
    pendingStatus_ = status;
}

void StepScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    if (stepCount_ == 0) {
        // 実行できるStepが無い（実装ミス）。安全側に倒して即Failedにする。
        // ActionScene の場合は「終了条件(until...)の書き忘れ」がこの経路に来る。
        fprintf(ctx.device.fp,
                "[%s] onEnter: 実行できるStepがない（終了条件の書き忘れを確認する）\n", label_);
        return;
    }
    onSetup(ctx);
    goTo(0, ctx);
}

SceneStatus StepScene::tick(RobotContext& ctx) {
    if (stepCount_ == 0) {
        return SceneStatus::Failed;
    }

    const StepOutcome outcome = steps_[currentStep_]->tick(ctx);
    if (outcome == kStepRunning) {
        return SceneStatus::Running;
    }

    // onOutcome内で goTo()（続行）か finish()（終了）のどちらかが呼ばれる想定。
    // どちらも呼ばれなかった場合は Running のまま返し、シーンが停止し続ける
    // （呼び忘れは実装ミスだが、不定値を返すよりは安全側に倒す）。
    pendingStatus_ = SceneStatus::Running;
    onOutcome(outcome, ctx);
    return pendingStatus_;
}

void StepScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
    onCleanup(ctx);
}

void StepScene::reset() {
    // onEnter が毎回 onSetup()+goTo(0) で完全に再初期化するため、
    // ここでは軽い保険として次回のStepインデックスだけ0に戻しておく。
    currentStep_ = 0;
}

}  // namespace kait
