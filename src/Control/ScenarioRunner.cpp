#include "ScenarioRunner.hpp"
#include "../Context.hpp"
#include <cstdio>

namespace kait {

ScenarioRunner::ScenarioRunner(const ScenarioRunnerPolicy& policy)
    : policy_(policy) {}

void ScenarioRunner::addScenario(std::unique_ptr<IScenario> scenario) {
    // 配列にシナリオを追加
    scenarios_.push_back(std::move(scenario));
}

void ScenarioRunner::start(RobotContext& ctx) {
    // 何も入っていない場合は異常なので-1を入れてバリデートで弾くようにする
    // 入っている場合は、一番最初のシナリオから始める(0-index)
    currentIndex_ = scenarios_.empty() ? -1 : 0;
    entered_ = false;
}

void ScenarioRunner::tick(RobotContext& ctx) {
    // シナリオが異常、または全て終わっている場合はreturn
    if (currentIndex_ < 0 || currentIndex_ >= static_cast<int>(scenarios_.size())) {
        return;
    }

    // 現在のシナリオを取得
    auto& scenario = scenarios_[currentIndex_];

    // シナリオが開始されていない場合、onEnterを呼び出す
    if (!entered_) {
        scenario->onEnter(ctx);
        entered_ = true;
    }

    // シナリオを実行し、実行状態を取得する(scenario->tickの戻り値はScenarioStatusのいずれか)
    const auto status = scenario->tick(ctx);
    // 走行中ならばそのままreturn
    if (status == ScenarioStatus::Running) {
        return;
    }

    // 走行中でないなら、Success/Failed/Skippedのいずれかなので終了処理のonExit()を呼ぶ
    scenario->onExit(ctx);

    // シナリオの終了状態に応じて、次のシナリオに進むか判定する。
    // Successの場合は常にtrue、Failed/Skippedの場合はScenarioRunnerPolicyに従う
    if (!shouldAdvance(status)) {
        // 遷移条件を満たさない場合はシナリオを中断し、走行を終了する
        ctx.device.motor.setPower(0, 0);
        if (status == ScenarioStatus::Failed) {
            fprintf(ctx.device.fp,
                    "[中断] %d番目のシナリオが失敗したため走行を終了します。"
                    "（失敗したシーン: %s）\n",
                    currentIndex_ + 1,
                    ctx.debug.failureReason.empty() ? "不明"
                                                    : ctx.debug.failureReason.c_str());
        }
        currentIndex_ = static_cast<int>(scenarios_.size());
        entered_ = false;
        return;
    }

    // shouldAdvanceで遷移が許可されたら、次のシナリオに進むためにインクリ
    ++currentIndex_;
    // シナリオごとにかならずonEnter()を呼ぶのでフラグリセット
    entered_ = false;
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

// デバッグ用
void ScenarioRunner::reset(RobotContext& ctx) {
    clear();
    ctx.debug.activeScenario.clear();
    ctx.debug.activeScene.clear();
    ctx.debug.failureReason.clear();
}

}  // namespace kait
