#include "BottleDeliveryScenario.hpp"

#include "../Scene/DrivingScene.hpp"

#include "../Driving/lineTrace.hpp"
#include "../Driving/StopDriving.hpp"

#include "../Judgement/ColorJudgement.hpp"
#include "../Judgement/NotColorJudgement.hpp"
#include "../Judgement/TimeJudgement.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Driving/TurnDriving.hpp"

#include <cstdio>

namespace kait {

BottleDeliveryScenario::BottleDeliveryScenario(const BottleDeliveryScenarioConfig& config)
    : config_(config) {}

void BottleDeliveryScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = "BottleDeliveryScenario";
    deliveryPlan_.reset();

    // 0. アームを機械的な下限まで下げて基準を取り直す。
    //    前回の試走でアームを上げたまま次の電源投入を迎えると、
    //    その位置が新しい0度になってしまい、以降のArmSceneの目標角度が
    //    ズレる。カラーセンサはアーム基部にあり、アームが上がっていると
    //    前方を向くため、この状態のままだとコース面の青マーカーが
    //    一切読めない。これがボトルデリバリーの起点でだけ青検知が
    //    失敗する原因になり得る（LineTraceScenarioはアームを操作しない
    //    ので影響を受けない）。
    sceneRunner_.addScene(std::make_unique<ArmHomingScene>(
        ArmHomingSceneConfig{}, "Delivery0_ArmHoming"));

    // 1a. まず「いま青線の上にいる」ことを確かめる。
     //     ここを飛ばすと、青の上にいるのにいきなり次へ進んでしまう
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<LineTrace>(config_.lineTracePower),
        std::make_unique<ColorJudgement>(CourseColor::Blue, config_.blueConsecutiveCount),
        "Delivery1a_ConfirmBlue"));

    // 1b. 青を抜けるまでライントレースする。
    //     抜けた先の色（黒でも白でも）を決め打ちせず、「もう青ではない」
    //     ことだけを見る。黒の閾値やキャリブレーションに依存せずに済む
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<LineTrace>(config_.lineTracePower),
        std::make_unique<NotColorJudgement>(CourseColor::Blue, config_.blueConsecutiveCount),
        "Delivery1b_LeaveBlue"));

    // 2. アームを上げる。カラーセンサも一緒に前を向き、コース面が見えなくなる
    sceneRunner_.addScene(std::make_unique<ArmScene>(
        ArmSceneConfig{config_.armRaisedDeg, config_.armPower, 5, 3.0, ArmControlConfig{}},
        "Delivery2_ArmRaise"));

    // 3. 直進しながら前方のボトルの色を読む（アームが上がっているので走査できない）
    sceneRunner_.addScene(std::make_unique<BottlePickupScene>(
        deliveryPlan_,
        BottlePickupSceneConfig{config_.pickupApproachPower,
                                config_.pickupMaxApproachMm,
                                config_.pickupRequiredConsecutive},
        "Delivery3_Pickup"));

    // 4. アームを下げてボトルを掴む。センサもコース面へ戻りライントレースが再開できる
    // 下げ切らないとセンサがコース面に戻らずライントレースできないので、
    // 上げより時間に余裕を持たせる
    sceneRunner_.addScene(std::make_unique<ArmScene>(
        ArmSceneConfig{config_.armLoweredDeg, config_.armPower, 5, 4.0, ArmControlConfig{}},
        "Delivery4_ArmLower"));

    // 5. 青線を数えながら走り、色に応じた本数で曲がってゾーンへ入れて置く
    sceneRunner_.addScene(std::make_unique<DeliveryDropScene>(
        deliveryPlan_, config_.drop, "Delivery5_Drop"));

    // 6. 来た向きと逆（ガレージ側）を向く。この向きのままET相撲へ渡す
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<TurnDriving>(config_.finishTurnPower),
        std::make_unique<AngleJudgement>(config_.finishTurnDeg * 3.14159265358979 / 180.0),
        "Delivery6_TurnToGarage"));

    // 7. 停止して結果を確認できるようにする
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StopDriving>(),
        std::make_unique<TimeJudgement>(config_.stopSec),
        "Delivery7_Stop"));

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
