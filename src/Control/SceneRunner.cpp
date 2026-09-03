#include "SceneRunner.hpp"
#include "../Context.hpp"
#include <cstdio>

namespace kait {

void SceneRunner::addScene(std::unique_ptr<IScene> scene) {
    scenes_.push_back(std::move(scene));
}

void SceneRunner::start(RobotContext& ctx) {
    currentIndex_ = scenes_.empty() ? -1 : 0;
    entered_ = false;
    failed_ = false;
}

void SceneRunner::tick(RobotContext& ctx) {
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

    if (status == SceneStatus::Failed) {
        // その場で止めて、どこで失敗したかを伝えてから走行を終える。
        // 同じシーンへ戻すと延々とやり直して走り続けてしまうため、
        // ここで終了状態にする。
        ctx.device.motor.setPower(0, 0);
        ctx.debug.failureReason = ctx.debug.activeScene;
        fprintf(ctx.device.fp,
                "[失敗] シナリオ「%s」のシーン「%s」で停止しました。\n"
                "       このシーンが完了条件を満たせなかったため走行を打ち切ります。\n",
                ctx.debug.activeScenario.c_str(), ctx.debug.activeScene.c_str());
        ctx.device.hubDisplay.showChar('F');  // Failed
        failed_ = true;
        currentIndex_ = static_cast<int>(scenes_.size());
        entered_ = false;
        return;
    }

    // SceneStatus::Done → 次のシーンへ
    ++currentIndex_;
    entered_ = false;
}

bool SceneRunner::finished() const {
    return currentIndex_ >= static_cast<int>(scenes_.size());
}

// 相対的にインデックスを指定するようにしたい。
void SceneRunner::jumpTo(int index) {
    if (index < 0 || index >= static_cast<int>(scenes_.size())) {
        return;
    }
    currentIndex_ = index;
    entered_ = false;
}

void SceneRunner::goBack() {
    if (currentIndex_ > 0) {
        --currentIndex_;
        entered_ = false;
    }
}

int SceneRunner::currentIndex() const {
    return currentIndex_;
}

void SceneRunner::clear() {
    scenes_.clear();
    currentIndex_ = -1;
    entered_ = false;
    failed_ = false;
}

// デバッグ用
void SceneRunner::reset(RobotContext& ctx) {
    clear();
    ctx.debug.activeScene.clear();
}

}  // namespace kait
