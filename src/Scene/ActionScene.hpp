#pragma once
#include <memory>

#include "StepScene.hpp"
#include "ActionSpec.hpp"
#include "../Calculation/Target.hpp"
#include "../Driving/IDriving.hpp"
#include "../Judgement/IJudgement.hpp"

namespace kait {

// ActionSpec（走り方＋終了条件のただの値）から Step を組み立てて実行する汎用シーン。
//
// 具象シーンを1つ作るたびに .hpp/.cpp・Config構造体・Outcome列挙・onOutcomeのswitchを
// 書いていた分を、この1クラスに集約している。シナリオ側は Script のメソッドチェーンで
// ActionSpec を書くだけでよく、新しいクラスを作る必要がない。
//
// 目標値（HeadingTarget など）はこのクラス自身が持ち、走行と判定の両方へ
// 「同じ実体への参照」を渡す。目標値が2箇所に複製されてずれる問題
// （doc/design/flow-redesign.md §1.1 の永久ループ）が構造的に起きなくなる。
//
// 部品の生成はすべてコンストラクタ「本体」で行う。既存の具象シーンにあった
// 「メンバ宣言順に依存した初期化リスト」という暗黙の前提を持たない。
class ActionScene : public StepScene {
public:
    // label は呼び出し元（Script）が所有する文字列を指す。ActionScene より長生きすること。
    ActionScene(const char* label, const ActionSpec& spec);

protected:
    void onSetup(RobotContext& ctx) override;
    void onOutcome(StepOutcome outcome, RobotContext& ctx) override;

private:
    std::unique_ptr<IDriving> createDriving() const;
    std::unique_ptr<IJudgement> createJudgement(const UntilSpec& until);

    ActionSpec spec_;

    // 走行と判定が共有する目標値。使うのは spec_ が要求するものだけ。
    HeadingTarget headingTarget_;
    DistanceTarget distanceTarget_;
    AngleTarget angleTarget_;
    DurationTarget durationTarget_;

    std::unique_ptr<IDriving> driving_;
    std::unique_ptr<IJudgement> guards_[Step::kMaxGuards];
    std::unique_ptr<Step> step_;  // driving_ が決まってから構築する
};

}  // namespace kait
