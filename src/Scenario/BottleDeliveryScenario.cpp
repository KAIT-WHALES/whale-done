#include "BottleDeliveryScenario.hpp"

#include "../Scene/DrivingScene.hpp"

#include "../Driving/lineTrace.hpp"
#include "../Driving/StopDriving.hpp"

#include "../Judgement/ColorJudgement.hpp"
#include "../Judgement/TimeJudgement.hpp"

#include <cstdio>

namespace kait {

BottleDeliveryScenario::BottleDeliveryScenario(const BottleDeliveryScenarioConfig& config)
    : config_(config) {}

void BottleDeliveryScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = "BottleDeliveryScenario";
    deliveryPlan_.reset();

    // 1. 青マーカーを検知するまでライントレース（キャリー開始の境目）
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<LineTrace>(config_.lineTracePower),
        std::make_unique<ColorJudgement>(CourseColor::Blue, config_.blueConsecutiveCount),
        "Delivery1_ToPickupBlue"));

    // 2. アームを上げてボトルを掴む
    sceneRunner_.addScene(std::make_unique<ArmScene>(
        ArmSceneConfig{config_.armRaisedDeg, config_.armPower, 5, 2.0},
        "Delivery2_ArmRaise"));

    // 3. その場でボトルの色を読み取り、DeliveryPlan に記録する
    sceneRunner_.addScene(std::make_unique<ColorReadScene>(
        deliveryPlan_,
        ColorReadSceneConfig{config_.colorSamplingSec, config_.colorMinimumVoteCount,
                             ColorThresholds{}},
        "Delivery3_ColorRead"));

    // 4. 青線を数えながら走り、色に応じた本数で曲がってゾーンへ入る
    sceneRunner_.addScene(std::make_unique<DeliveryDropScene>(
        deliveryPlan_, config_.drop, "Delivery4_Drop"));

    // 5. アームを下げてボトルを置く
    sceneRunner_.addScene(std::make_unique<ArmScene>(
        ArmSceneConfig{config_.armLoweredDeg, config_.armPower, 5, 2.0},
        "Delivery5_ArmLower"));

    // 6. 停止して結果を確認できるようにする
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
