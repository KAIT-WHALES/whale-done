#include "BottleDeliveryScenario.hpp"

#include "../Scene/DrivingScene.hpp"

#include "../Driving/lineTrace.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Driving/StopDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"

#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/TimeJudgement.hpp"

#include <cstdio>

namespace kait {

BottleDeliveryScenario::BottleDeliveryScenario(const BottleDeliveryScenarioConfig& config)
    : config_(config) {}

void BottleDeliveryScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = "BottleDeliveryScenario";
    deliveryPlan_.reset();

    const ColorReadSceneConfig colorConfig {
        config_.colorSamplingSec,
        config_.colorMinimumVoteCount,
        ColorThresholds{},
    };

    // 手順1: ピックアップポジションまでライントレースする
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<LineTrace>(config_.lineTracePower),
        std::make_unique<DistanceJudgement>(config_.lineTraceDistanceMm),
        "Delivery1_LineTrace"));

    // 手順2: 黒ラインと平行になるように角度を調整する
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<TurnToHeadingDriving>(0.0, config_.postureTurnPower),
        std::make_unique<HeadingJudgement>(0.0, config_.headingToleranceRad),
        "Delivery2_PostureAlign"));

    // 手順3: キャリーボトルの色を読める位置まで前進する
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StraightDriving>(config_.pickupApproachPower),
        std::make_unique<DistanceJudgement>(config_.pickupApproachMm),
        "Delivery3_PickupApproach"));

    // 手順4: 停止して色を読み取り、DeliveryPlan に記録する
    sceneRunner_.addScene(std::make_unique<ColorReadScene>(
        deliveryPlan_, colorConfig, "Delivery4_ColorRead"));

    // 手順5: 読み取った色に対応するドロップゾーンへ運んで置く
    sceneRunner_.addScene(std::make_unique<DeliveryDropScene>(
        deliveryPlan_, config_.drop, "Delivery5_Drop"));

    // 手順6: 停止して結果を確認できるようにする
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StopDriving>(),
        std::make_unique<TimeJudgement>(config_.stopSec),
        "Delivery6_Stop"));

    sceneRunner_.start(ctx);
    fprintf(ctx.device.fp, "[BottleDeliveryScenario] onEnter\n");
}

ScenarioStatus BottleDeliveryScenario::tick(RobotContext& ctx) {
    sceneRunner_.tick(ctx);

    if (sceneRunner_.finished()) {
        return ScenarioStatus::Success;
    }
    return ScenarioStatus::Running;
}

void BottleDeliveryScenario::onExit(RobotContext& ctx) {
    fprintf(ctx.device.fp, "[BottleDeliveryScenario] onExit: 判別した色=%s\n",
            toColorName(deliveryPlan_.color()));
    sceneRunner_.reset(ctx);
    ctx.debug.activeScenario.clear();
    ctx.debug.activeScene.clear();
}

void BottleDeliveryScenario::reset() {
    sceneRunner_.clear();
    deliveryPlan_.reset();
}

}  // namespace kait
