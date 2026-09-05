#include "BottleDeliveryScenario.hpp"

#include "../Scene/DrivingScene.hpp"

#include "../Driving/StopDriving.hpp"

#include "../Judgement/TimeJudgement.hpp"

#include <cstdio>

namespace kait {

BottleDeliveryScenario::BottleDeliveryScenario(const BottleDeliveryScenarioConfig& config)
    : config_(config) {}

void BottleDeliveryScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = "BottleDeliveryScenario";
    deliveryPlan_.reset();

    // 1. アームを上げる。カラーセンサも一緒に前を向き、コース面が見えなくなる
    sceneRunner_.addScene(std::make_unique<ArmScene>(
        ArmSceneConfig{config_.armRaisedDeg, config_.armPower, 5, 3.0, ArmControlConfig{}},
        "Delivery1_ArmRaise"));

    // 2. 直進しながら前方のボトルの色を読む（アームが上がっているので走査できない）
    sceneRunner_.addScene(std::make_unique<BottlePickupScene>(
        deliveryPlan_,
        BottlePickupSceneConfig{config_.pickupApproachPower,
                                config_.pickupMaxApproachMm,
                                config_.pickupRequiredConsecutive},
        "Delivery2_Pickup"));

    // 3. アームを下げてボトルを掴む。センサもコース面へ戻りライントレースが再開できる
    // 下げ切らないとセンサがコース面に戻らずライントレースできないので、
    // 上げより時間に余裕を持たせる
    sceneRunner_.addScene(std::make_unique<ArmScene>(
        ArmSceneConfig{config_.armLoweredDeg, config_.armPower, 5, 4.0, ArmControlConfig{}},
        "Delivery3_ArmLower"));

    // 4. 青線を数えながら走り、色に応じた本数で曲がってゾーンへ入れて置く。
    //    離脱後、来た向きと逆（ガレージ側）を向くところまでこのシーンが行う
    sceneRunner_.addScene(std::make_unique<DeliveryDropScene>(
        deliveryPlan_, config_.drop, "Delivery4_Drop"));

    // 5. 停止して結果を確認できるようにする
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StopDriving>(),
        std::make_unique<TimeJudgement>(config_.stopSec),
        "Delivery5_Stop"));

    sceneRunner_.start(ctx);
    fprintf(ctx.device.fp, "[BottleDeliveryScenario] onEnter\n");
}

ScenarioStatus BottleDeliveryScenario::tick(RobotContext& ctx) {
    sceneRunner_.tick(ctx);

    // シーンが失敗して止まったときは、シナリオも失敗として上へ伝える
    if (sceneRunner_.failed()) {
        return ScenarioStatus::Failed;
    }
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
