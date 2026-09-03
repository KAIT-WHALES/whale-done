#include "GarageScenario.hpp"

#include "../Scene/DrivingScene.hpp"

#include "../Driving/lineTrace.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Driving/StopDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"

#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/TimeJudgement.hpp"
#include "../Judgement/ColorJudgement.hpp"

#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

GarageScenario::GarageScenario(const GarageScenarioConfig& config)
    : config_(config) {}

void GarageScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = "GarageScenario";

    const double entryHeadingRad = config_.entryHeadingDeg * kPi / 180.0;

    // ガレージへ向かう区間の入口となる青マーカーを検知する
    if (config_.enterFromBlueMarker) {
        sceneRunner_.addScene(std::make_unique<DrivingScene>(
            std::make_unique<LineTrace>(config_.lineTracePower),
            std::make_unique<ColorJudgement>(CourseColor::Blue, config_.blueConsecutiveCount),
            "Garage0_FindBlueMarker"));
    }

    // ガレージ手前までライントレースする
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<LineTrace>(config_.lineTracePower),
        std::make_unique<DistanceJudgement>(config_.approachDistanceMm),
        "Garage1_Approach"));

    // ガレージの方向を向く
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<TurnToHeadingDriving>(entryHeadingRad, config_.turnPower),
        std::make_unique<HeadingJudgement>(entryHeadingRad, config_.headingToleranceRad),
        "Garage2_TurnToEntry"));

    // ガレージエリア内へ進入する
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StraightDriving>(config_.entryPower),
        std::make_unique<DistanceJudgement>(config_.entryDistanceMm),
        "Garage3_Entry"));

    // 規定時間ぶん完全停止してフィニッシュを成立させる
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StopDriving>(),
        std::make_unique<TimeJudgement>(config_.holdSec),
        "Garage4_Hold"));

    sceneRunner_.start(ctx);
    fprintf(ctx.device.fp, "[GarageScenario] onEnter: %.1f秒 完全停止する\n", config_.holdSec);
}

ScenarioStatus GarageScenario::tick(RobotContext& ctx) {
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

void GarageScenario::onExit(RobotContext& ctx) {
    fprintf(ctx.device.fp, "[GarageScenario] onExit\n");
    sceneRunner_.reset(ctx);
    ctx.debug.activeScenario.clear();
    ctx.debug.activeScene.clear();
}

void GarageScenario::reset() {
    sceneRunner_.clear();
}

}  // namespace kait
