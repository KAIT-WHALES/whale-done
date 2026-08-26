#pragma once

#include "../Control/IScene.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/DistanceJudgement.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "../Driving/StraightDriving.hpp"
#include "BottleDetection.hpp"

namespace kait {

struct BottleApproachSceneConfig {
    double headingToleranceRad;
    int turnPower;
    int approachPower;
    double minMoveDistanceMm;
};

// ボトル接近・回り込みシーン（ET相撲 手順5）。
// BottleSearchSceneが記録したボトルの絶対座標(BottleDetection)をもとに、
// マンハッタン距離の経路でボトルへ接近する。
// ボトルの押し出し方向を必ず「左側」にするため、
// 内部ステートマシンで「Y軸方向の移動 → X軸方向（左）の移動」の順序を固定する。
// heading=0を基準方向（Y軸）とするオドメトリ座標系のため、
// オドメトリのx成分がY軸（前後）、y成分がX軸（左右）の移動量に対応する。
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
        TurningToY,
        ApproachingY,
        TurningToX,
        ApproachingX,
        Completed,
        Skipped,   // フォーク走査シーンが処理を引き受けたため接近を実行しない
    };

    // X軸(左右)方向へ旋回する準備をし、状態をTurningToXへ遷移させる
    void beginTurnToX();

    BottleDetection& detection_;
    const char* label_;
    BottleApproachSceneConfig config_;

    TurnToHeadingDriving turnDriving_;
    HeadingJudgement headingJudgement_;
    StraightDriving straightDriving_;
    DistanceJudgement distanceJudgement_;

    State state_;
    double dSidewaysMm_;  // X軸方向（左右）の符号付き移動量
};

}  // namespace kait
