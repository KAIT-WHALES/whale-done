#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"
#include "../Scene/Script.hpp"

namespace kait {

// シーンの並び（台本）を書くだけで済むシナリオの基底クラス。
//
// 具象シナリオは compose() を実装するだけでよい。onEnter/tick/onExit の
// お決まりの処理（ラベル設定・SceneRunnerの組み立てと開始・後始末）はここが持つ。
//
//   void SumoScenario::compose(Script& s, RobotContext& ctx) {
//       s.scene("1_移動")    .lineTrace(40).untilDistanceMm(100);
//       s.scene("2_姿勢補正").turnToDeg(0).power(25);
//   }
//
// 書き方のカタログは src/Scene/Script.hpp の先頭にまとめてある。
class ScriptScenario : public IScenario {
public:
    explicit ScriptScenario(const char* name);

    void onEnter(RobotContext& ctx) final;
    ScenarioStatus tick(RobotContext& ctx) final;
    void onExit(RobotContext& ctx) final;
    void reset() final;

protected:
    // 走らせたいシーンを上から順に script へ書く。onEnter のたびに呼ばれる。
    virtual void compose(Script& script, RobotContext& ctx) = 0;

    const char* name() const { return name_; }

private:
    const char* name_;
    // script_ が持つラベル文字列を runner_ のシーンが参照するため、
    // runner_ より先に宣言して後に破棄されるようにする。
    Script script_;
    SceneRunner runner_;
};

}  // namespace kait
