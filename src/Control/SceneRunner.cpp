#include "SceneRunner.hpp"
#include "../Context.hpp"
#include <cstdio>

namespace kait {

SceneRunner::SceneRunner(const SceneRunnerPolicy& policy) : policy_(policy) {}

void SceneRunner::addScene(std::unique_ptr<IScene> scene) {
    entries_.push_back(Entry{std::move(scene), std::string{}, nullptr});
}

void SceneRunner::addScene(std::unique_ptr<IScene> scene, const std::string& label,
                           std::function<bool(RobotContext&)> skipWhen) {
    entries_.push_back(Entry{std::move(scene), label, std::move(skipWhen)});
}

void SceneRunner::start(RobotContext& ctx) {
    (void)ctx;
    currentIndex_ = entries_.empty() ? -1 : 0;
    entered_ = false;
    aborted_ = false;
}

void SceneRunner::enterCurrentScene(RobotContext& ctx) {
    // 飛ばす条件が成立しているシーンは onEnter せずに読み飛ばす。
    // 連続して飛ばせるよう、入れるシーンが見つかるまで進める。
    while (currentIndex_ < static_cast<int>(entries_.size())) {
        Entry& entry = entries_[currentIndex_];
        if (entry.skipWhen && entry.skipWhen(ctx)) {
            fprintf(ctx.device.fp, "[%s] skipIfの条件が成立したので飛ばした\n",
                    entry.label.empty() ? "シーン" : entry.label.c_str());
            ++currentIndex_;
            continue;
        }
        entry.scene->onEnter(ctx);
        entered_ = true;
        return;
    }
}

void SceneRunner::tick(RobotContext& ctx) {
    if (currentIndex_ < 0 || currentIndex_ >= static_cast<int>(entries_.size())) {
        return;
    }

    if (!entered_) {
        enterCurrentScene(ctx);
        // 残り全部が飛ばされた場合はここで終了する。
        if (currentIndex_ >= static_cast<int>(entries_.size())) {
            return;
        }
    }

    const auto status = entries_[currentIndex_].scene->tick(ctx);
    if (status == SceneStatus::Running) {
        return;
    }

    entries_[currentIndex_].scene->onExit(ctx);
    entered_ = false;

    if (status == SceneStatus::Failed) {
        fprintf(ctx.device.fp, "[%s] シーンが失敗した\n",
                entries_[currentIndex_].label.empty() ? "シーン"
                                                      : entries_[currentIndex_].label.c_str());
        if (!policy_.continueOnFailed) {
            // 同じシーンへ永久に再入しないよう、ここで走行を打ち切る。
            aborted_ = true;
            currentIndex_ = static_cast<int>(entries_.size());
            return;
        }
    }

    // SceneStatus::Done（またはFailedを許容する設定）→ 次のシーンへ
    ++currentIndex_;
}

bool SceneRunner::finished() const {
    return currentIndex_ >= static_cast<int>(entries_.size());
}

bool SceneRunner::aborted() const {
    return aborted_;
}

// 相対的にインデックスを指定するようにしたい。
void SceneRunner::jumpTo(int index) {
    if (index < 0 || index >= static_cast<int>(entries_.size())) {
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
    entries_.clear();
    currentIndex_ = -1;
    entered_ = false;
    aborted_ = false;
}

// デバッグ用
void SceneRunner::reset(RobotContext& ctx) {
    clear();
    ctx.debug.activeScene.clear();
}

}  // namespace kait
