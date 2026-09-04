#pragma once

#include "../Control/IScene.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/BottleCatchJudgement.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "../Driving/StraightDriving.hpp"
#include "BottleDetection.hpp"

namespace kait {

struct BottleApproachSceneConfig {
    double headingToleranceRad;
    int turnPower;
    int approachPower;
    double catchDistanceMm;  // 超音波センサの実測値でボトルをキャッチしたとみなす距離（余裕込み）
};

// ボトル接近・キャッチシーン（ET相撲 手順5）。
// BottleSearchSceneが記録したボトルの絶対座標(BottleDetection)から方位だけを求め、
// その方向へ旋回してから超音波センサの実測値（DISTL優先、無効ならTRAWにフォールバック）を
// 見ながら直進し、距離がしきい値以下になった時点でボトルをキャッチしたとみなして停止する。
// キャッチ後は、押し出し方向を必ず「左側」にするという doc/sumo.md の絶対制約に従い、
// 左（heading=+π/2）へ向き直してから手順6（押し出し）に引き継ぐ。
class BottleApproachScene : public IScene {
public:
    BottleApproachScene(BottleDetection& detection,
                         const BottleApproachSceneConfig& config,
                         const char* label = "BottleApproachScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    enum class State {
        TurningToBottle,  // ボトルの方位へ旋回する
        Approaching,      // 超音波センサの実測値を見ながら直進し、キャッチを待つ
        TurningToPush,    // 押し出し方向（左）へ向き直す
        Completed,
        Skipped,   // フォーク走査シーンが処理を引き受けたため接近を実行しない
    };

    BottleDetection& detection_;
    const char* label_;
    BottleApproachSceneConfig config_;

    TurnToHeadingDriving turnDriving_;
    HeadingJudgement headingJudgement_;
    StraightDriving straightDriving_;
    BottleCatchJudgement catchJudgement_;

    State state_;
    double startHeadingRad_;  // onEnter時点の姿勢（ログ用）
};

}  // namespace kait
