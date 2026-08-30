#pragma once
#include "../Control/IScene.hpp"
#include "../Control/Step.hpp"

namespace kait {

// Step列でシーンを構成するための基底クラス。
// 具象シーンは自分のメンバとして Step（と、その材料となる走行・判定・観測）を持ち、
// コンストラクタで addStep() に登録し、onSetup()/onOutcome() の2つのフック
// だけを実装すればよい（テンプレートメソッドパターン）。
//
//   onEnter = ラベル設定 → onSetup(ctx) → goTo(0, ctx)
//   tick    = 現在のStepをtick → kStepRunning以外なら onOutcome(outcome, ctx)
//   onExit  = モータ停止 + ログ + onCleanup(ctx)
//
// onEnter は毎回すべて（onSetup→goTo(0)）をやり直すため、Failed等で同じシーンへ
// 再度入っても内部状態が残らない（1シーン内で2段の状態機械を持たない設計と対）。
class StepScene : public IScene {
public:
    explicit StepScene(const char* label);

    void onEnter(RobotContext& ctx) final;
    SceneStatus tick(RobotContext& ctx) final;
    void onExit(RobotContext& ctx) final;
    void reset() override;
    void setLabel(const char* label) final { label_ = label; }

protected:
    static constexpr int kMaxSteps = 4;

    // シーン開始時（onEnterのたび）に一度呼ばれる。目標値の設定など、
    // Stepの組み立てに必要な前準備をここで行う（既定は何もしない）。
    virtual void onSetup(RobotContext& ctx) { (void)ctx; }

    // 現在のStepがkStepRunning以外を返したときに呼ばれる。
    // 実装は goTo() で次のStepへ進むか、finish() でシーンを終えるかを
    // 必ずどちらか一方だけ行うこと（どちらも呼ばないとシーンが停止したままになる）。
    virtual void onOutcome(StepOutcome outcome, RobotContext& ctx) = 0;

    // onExit の最後に呼ばれる（モータ停止・ログの後）。追加の後始末が要る場合に使う。
    virtual void onCleanup(RobotContext& ctx) { (void)ctx; }

    // 具象シーンのコンストラクタから、保持している Step を順に登録する。
    void addStep(Step& step);

    // 指定した Step へ遷移する（begin() を呼ぶ）。呼び出したtick内はRunningを返す。
    void goTo(int index, RobotContext& ctx);

    // シーンを終える。status には SceneStatus::Done か SceneStatus::Failed を渡す。
    void finish(SceneStatus status);

    const char* label() const { return label_; }

private:
    const char* label_;
    Step* steps_[kMaxSteps];
    int stepCount_;
    int currentStep_;
    SceneStatus pendingStatus_;
};

}  // namespace kait
