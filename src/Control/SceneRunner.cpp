#include "SceneRunner.hpp"
#include "../Context.hpp"

namespace kait {

void SceneRunner::addScene(std::unique_ptr<IScene> scene) {
    scenes_.push_back(std::move(scene));
}

void SceneRunner::start(RobotContext& ctx) {
    currentIndex_ = scenes_.empty() ? -1 : 0;
    entered_ = false;
    if (currentIndex_ >= 0) {
        ctx.activeScene = "Scene[0]";
    } else {
        ctx.activeScene.clear();
    }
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
        // シーンが失敗した場合は全体を終了状態にする
        // currentIndex_ = static_cast<int>(scenes_.size());
        // entered_ = false;
        // 任意のシーンに戻る
        return;
    }

    // SceneStatus::Done → 次のシーンへ
    ++currentIndex_;
    entered_ = false;

    if (currentIndex_ >= 0 && currentIndex_ < static_cast<int>(scenes_.size())) {
        ctx.activeScene = "Scene[" + std::to_string(currentIndex_) + "]";
    } else {
        ctx.activeScene.clear();
    }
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
}

void SceneRunner::reset(RobotContext& ctx) {
    clear();
    ctx.activeScene.clear();
}

}  // namespace kait
