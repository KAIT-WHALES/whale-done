#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"
#include "../Scene/ColorReadScene.hpp"
#include "../Scene/DeliveryDropScene.hpp"
#include "../Scene/DeliveryPlan.hpp"

namespace kait {

// ボトルデリバリー（規約5.16）シナリオの調整可能パラメータ。
// ⚠️ 距離・角度は「難所組立図」が手元に無いため暫定値。試走会で実測して差し替えること。
struct BottleDeliveryScenarioConfig {
    // 手順1: ピックアップポジションまでのライントレース
    double lineTraceDistanceMm {600.0};
    int lineTracePower {40};

    // 手順2: 姿勢補正
    double headingToleranceRad {0.15};
    int postureTurnPower {25};

    // 手順3: キャリーボトルへの接近
    double pickupApproachMm {120.0};
    int pickupApproachPower {30};

    // 手順4: 色の読み取り
    double colorSamplingSec {1.0};
    int colorMinimumVoteCount {5};

    // 手順5: ドロップゾーンへの運搬
    DeliveryDropSceneConfig drop {};

    // 手順6: 走り終わったあとの停止時間
    double stopSec {1.0};
};

// ボトルデリバリー シナリオ（難所: 規約5.16）。
//
// 課題は「ピックアップポジションのキャリーボトル（赤・青・黄のいずれか）を
// 同じ色のドロップゾーンへ運ぶ」こと。色一致で5点、どこかのゾーンに置けば1点。
// ボトルの色はスタート準備時に決まり、リクエストできない（規約5.16.1）ため
// 走行中にカラーセンサで読み取る必要がある。
//
// シーン構成:
//   手順1 ライントレース   : DrivingScene(LineTrace, DistanceJudgement)
//   手順2 姿勢補正         : DrivingScene(TurnToHeadingDriving, HeadingJudgement)
//   手順3 ボトルへ接近     : DrivingScene(StraightDriving, DistanceJudgement)
//   手順4 色の読み取り     : ColorReadScene（結果を DeliveryPlan に記録）
//   手順5 ゾーンへ運搬     : DeliveryDropScene（DeliveryPlan の色から距離を決める）
//   手順6 停止             : DrivingScene(StopDriving, TimeJudgement)
class BottleDeliveryScenario : public IScenario {
public:
    explicit BottleDeliveryScenario(
        const BottleDeliveryScenarioConfig& config = BottleDeliveryScenarioConfig{});

    void onEnter(RobotContext& ctx) override;
    ScenarioStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    BottleDeliveryScenarioConfig config_;
    SceneRunner sceneRunner_;
    DeliveryPlan deliveryPlan_;
};

}  // namespace kait
